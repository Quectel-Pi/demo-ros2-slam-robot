# Translate vehicle motion into wheel duties while keeping feedback and stop logic testable.
"""Pure control logic using ROS REP-103 body axes and FL, FR, RL, RR order.

The installed rollers are FL/RR backslash and FR/RL slash as viewed from above.
The motor channel and polarity mapping remains configurable independently.
"""

from __future__ import annotations

from dataclasses import dataclass
import json
import math
from pathlib import Path

ZERO = (0.0, 0.0, 0.0, 0.0)


# Collect chassis geometry, motor wiring, duty limits and yaw tuning.
@dataclass(frozen=True)
class DriveConfig:
    wheelbase_x_m: float
    wheelbase_y_m: float
    max_vx_mps: float
    max_vy_mps: float
    max_wz_radps: float
    wheel_speed_at_full_duty_mps: float
    duty_limit_pct: float
    deadzone_pct: float
    command_timeout_s: float
    telemetry_timeout_s: float
    serial_device: str
    serial_baudrate: int
    motor_channels: tuple[int, int, int, int]
    motor_signs: tuple[int, int, int, int]
    hardware_enabled: bool
    yaw_feedforward: float = 1.0
    yaw_kp: float = 0.0
    yaw_ki: float = 0.0
    yaw_integral_limit: float = 1.0
    yaw_imu_timeout_s: float = 0.2
    yaw_breakaway_mix: float = 0.0
    yaw_breakaway_time_s: float = 0.0
    yaw_breakaway_rate: float = 0.05
    yaw_breakaway_hold_s: float = 0.0

    # Read drive settings from disk and validate them before use.
    @classmethod
    def load(cls, path: str | Path) -> "DriveConfig":
        data = json.loads(Path(path).read_text(encoding="utf-8"))
        data["motor_channels"] = tuple(data["motor_channels"])
        data["motor_signs"] = tuple(data["motor_signs"])
        config = cls(**data)
        config.validate()
        return config

    # Check physical limits and wiring so each wheel maps to a valid channel.
    def validate(self) -> None:
        positive = (
            self.wheelbase_x_m, self.wheelbase_y_m, self.max_vx_mps,
            self.max_vy_mps, self.max_wz_radps,
            self.wheel_speed_at_full_duty_mps, self.command_timeout_s,
            self.telemetry_timeout_s,
        )
        if any(not math.isfinite(value) or value <= 0 for value in positive):
            raise ValueError("Geometry, speed limits, and timeout must be positive finite values")
        if not (0 < self.duty_limit_pct <= 100):
            raise ValueError("duty_limit_pct must be in (0, 100]")
        if not (0 <= self.deadzone_pct < self.duty_limit_pct):
            raise ValueError("deadzone_pct must be below duty_limit_pct")
        if sorted(self.motor_channels) != [1, 2, 3, 4]:
            raise ValueError("motor_channels must be a permutation of 1, 2, 3, 4")
        if len(self.motor_signs) != 4 or any(sign not in (-1, 1) for sign in self.motor_signs):
            raise ValueError("motor_signs must contain four +1 or -1 values")
        if type(self.hardware_enabled) is not bool:
            raise ValueError("hardware_enabled must be a boolean")
        if self.serial_baudrate <= 0 or not self.serial_device:
            raise ValueError("serial port and baudrate are required")
        yaw_values = (self.yaw_feedforward, self.yaw_kp, self.yaw_ki,
                      self.yaw_integral_limit, self.yaw_breakaway_mix,
                      self.yaw_breakaway_time_s, self.yaw_breakaway_rate,
                      self.yaw_breakaway_hold_s)
        if any(not math.isfinite(value) or value < 0 for value in yaw_values):
            raise ValueError("yaw gains and integral limit must be finite and non-negative")
        if not math.isfinite(self.yaw_imu_timeout_s) or self.yaw_imu_timeout_s <= 0:
            raise ValueError("yaw_imu_timeout_s must be positive")


# Convert body translation and rotation into four bounded motor duties.
def mix_velocity(vx: float, vy: float, wz: float, config: DriveConfig) -> tuple[float, ...]:
    """Return four open-loop duty targets in wheel order FL, FR, RL, RR.

    Requested speeds are limits, not measured velocity. All wheels are scaled
    together when the duty ceiling is reached, preserving the motion direction.
    """
    if not all(math.isfinite(value) for value in (vx, vy, wz)):
        raise ValueError("cmd_vel must contain finite values")
    vx = max(-config.max_vx_mps, min(config.max_vx_mps, vx))
    vy = max(-config.max_vy_mps, min(config.max_vy_mps, vy))
    wz = max(-config.max_wz_radps, min(config.max_wz_radps, wz))
    arm = config.wheelbase_x_m + config.wheelbase_y_m
    # Wheel order is front left, front right, rear left, rear right. Lateral motion reverses each diagonal pair.
    wheel_mps = (vx - vy - arm * wz, vx + vy + arm * wz,
                 vx + vy - arm * wz, vx - vy + arm * wz)
    raw = tuple(100 * speed / config.wheel_speed_at_full_duty_mps for speed in wheel_mps)
    peak = max(abs(value) for value in raw)
    # Scale all four wheels together to preserve the ratio between translation and rotation.
    scale = min(1.0, config.duty_limit_pct / peak) if peak else 1.0
    duties = tuple(value * scale for value in raw)
    if config.deadzone_pct:
        deadzone = config.deadzone_pct
        duties = tuple(
            math.copysign(min(config.duty_limit_pct,
                              deadzone + abs(value) * (100.0 - deadzone) / 100.0), value)
            if value else 0.0
            for value in duties
        )
    return duties


# Use measured rotation to correct the requested turn rate.
class YawController:
    """Feedforward plus PI yaw-rate correction from the measured body yaw rate."""

    # Keep feedback gains and the accumulated yaw error between samples.
    def __init__(self, config: DriveConfig) -> None:
        self.config = config
        self._integral = 0.0
        self._last_at: float | None = None
        self._breakaway_until = 0.0
        self._last_motion_at = 0.0

    # Discard past error when a turn ends or changes direction.
    def reset(self) -> None:
        self._integral = 0.0
        self._last_at = None
        self._breakaway_until = 0.0
        self._last_motion_at = 0.0

    # Combine feedforward and measured yaw error within the configured limits.
    def update(self, target_wz: float, measured_wz: float, now: float) -> float:
        if not math.isfinite(target_wz) or not math.isfinite(measured_wz):
            raise ValueError("yaw targets and measurements must be finite")
        dt = 0.0 if self._last_at is None else min(max(now - self._last_at, 0.0), 0.1)
        self._last_at = now
        error = target_wz - measured_wz
        limit = self.config.yaw_integral_limit
        self._integral = max(-limit, min(limit, self._integral + error * dt))
        bound = self.config.max_wz_radps
        if abs(measured_wz) >= self.config.yaw_breakaway_rate:
            self._last_motion_at = now
        if (self.config.yaw_breakaway_mix > 0
                and abs(measured_wz) < self.config.yaw_breakaway_rate
                and abs(target_wz) > 1e-3
                and now >= self._breakaway_until
                and now - self._last_motion_at >= self.config.yaw_breakaway_hold_s):
            self._breakaway_until = now + self.config.yaw_breakaway_time_s
        if now < self._breakaway_until and abs(target_wz) > 1e-3:
            return math.copysign(min(self.config.yaw_breakaway_mix, bound), target_wz)
        mixed = (self.config.yaw_feedforward * target_wz
                 + self.config.yaw_kp * error
                 + self.config.yaw_ki * self._integral)
        return max(-bound, min(bound, mixed))


# Choose the yaw input to the wheel mixer according to feedback availability.
def yaw_command(vx: float, vy: float, wz: float, measured_wz: float | None,
                yaw: YawController, now: float) -> float:
    """Return the yaw command for the mixer.

    A fully zero motion command must stay exactly zero. Running the yaw PI on
    IMU bias while the robot is parked would otherwise wind up and command a
    slow spin through the motor deadzone.
    """
    if vx == 0.0 and vy == 0.0 and wz == 0.0:
        yaw.reset()
        return 0.0
    if measured_wz is None:
        yaw.reset()
        return wz
    return yaw.update(wz, measured_wz, now)


# Own the latest wheel target, command timeout and emergency latch.
class Controller:
    """Latched E-stop and monotonic command watchdog, independent of ROS."""

    # Start with no active wheel target.
    def __init__(self, config: DriveConfig) -> None:
        self.config = config
        self._target = ZERO
        self._last_command_at: float | None = None
        self.estopped = False

    # Convert an accepted velocity into a timed wheel target.
    def command(self, vx: float, vy: float, wz: float, now: float) -> None:
        if self.estopped:
            raise RuntimeError("Emergency stop is latched")
        if not math.isfinite(now):
            raise ValueError("Invalid timestamp")
        target = mix_velocity(vx, vy, wz, self.config)
        self._target = target
        self._last_command_at = now

    # Return zero when the stop latch or command timeout prevents motion.
    def output(self, now: float) -> tuple[float, ...]:
        if self.estopped or self._last_command_at is None:
            return ZERO
        if now < self._last_command_at or now - self._last_command_at >= self.config.command_timeout_s:
            return ZERO
        return self._target

    # Latch the stop so later velocity commands cannot restart motion.
    def emergency_stop(self) -> None:
        self.estopped = True
        self.stop()

    # Discard the target while leaving the emergency latch unchanged.
    def stop(self) -> None:
        self._target = ZERO
        self._last_command_at = None

    # Allow new commands after a reset without replaying an old target.
    def reset_emergency_stop(self) -> None:
        self.estopped = False
        self.stop()

# Isolate sensor register access and calibration from ROS message handling.
"""Minimal MPU6050 reader with SI unit conversion and gyro zero-bias handling."""

from __future__ import annotations

from dataclasses import dataclass
import math
import struct
import time

I2C_SLAVE = 0x0703
GRAVITY = 9.80665
POWER_CONFIG = bytes((0x01, 0x00))  # Gyro PLL clock, all axes enabled.
SAMPLE_CONFIG = bytes((0x09, 0x03, 0x08, 0x00))  # 100 Hz, DLPF, +/-500 deg/s, +/-2 g.


# Group acceleration and angular velocity from a single sensor read.
@dataclass(frozen=True)
class ImuSample:
    ax: float
    ay: float
    az: float
    gx: float
    gy: float
    gz: float


# Convert the signed sensor register values to physical units.
def decode_sample(payload: bytes) -> ImuSample:
    if len(payload) != 14:
        raise ValueError("MPU6050 sample must be 14 bytes")
    ax, ay, az, _temperature, gx, gy, gz = struct.unpack(">7h", payload)
    acceleration_scale = GRAVITY / 16384.0  # +/-2 g
    gyro_scale = math.pi / (180.0 * 65.5)  # +/-500 degrees/s
    return ImuSample(ax * acceleration_scale, ay * acceleration_scale,
                     az * acceleration_scale, gx * gyro_scale,
                     gy * gyro_scale, gz * gyro_scale)


# Access the inertial sensor and maintain the measured gyro bias.
class MPU6050:
    # Store bus settings and calibration parameters.
    def __init__(self, device: str = "/dev/i2c-3", address: int = 0x68,
                 accel_bias=(0.0, 0.0, 0.0), accel_scale=(1.0, 1.0, 1.0)) -> None:
        self.device = device
        self.address = address
        self._file = None
        self.bias = (0.0, 0.0, 0.0)
        if len(accel_bias) != 3 or len(accel_scale) != 3:
            raise ValueError("Accelerometer calibration needs three values")
        if any(not math.isfinite(value) or value <= 0 for value in accel_scale):
            raise ValueError("Accelerometer scale must be positive")
        self.accel_bias = tuple(accel_bias)
        self.accel_scale = tuple(accel_scale)

    # Open the bus and initialize the configured measurement ranges.
    def open(self, *, reuse_configuration: bool = False) -> None:
        import fcntl  # Linux i2c-dev only.
        self._file = open(self.device, "r+b", buffering=0)
        try:
            fcntl.ioctl(self._file.fileno(), I2C_SLAVE, self.address)
            identity = self._read(0x75, 1)[0]
            if identity not in (0x68, 0x69):
                raise OSError(f"Unexpected MPU6050 identity 0x{identity:02x}")
            if reuse_configuration and self.configuration_matches():
                return
            self._write(0x6B, POWER_CONFIG[0])
            time.sleep(0.05)
            self._write(0x6C, POWER_CONFIG[1])
            for register, value in enumerate(SAMPLE_CONFIG, 0x19):
                self._write(register, value)
            time.sleep(0.05)
            if not self.configuration_matches():
                raise OSError("MPU6050 configuration did not read back correctly")
        except Exception:
            self.close()
            raise

    # Verify the device registers against the expected setup.
    def configuration_matches(self) -> bool:
        return (self._read(0x6B, len(POWER_CONFIG)) == POWER_CONFIG
                and self._read(0x19, len(SAMPLE_CONFIG)) == SAMPLE_CONFIG)

    # Write one sensor configuration register.
    def _write(self, register: int, value: int) -> None:
        if self._file is None:
            raise RuntimeError("IMU is not open")
        self._file.write(bytes((register, value)))

    # Read a block of sensor registers.
    def _read(self, register: int, size: int) -> bytes:
        if self._file is None:
            raise RuntimeError("IMU is not open")
        self._file.write(bytes((register,)))
        payload = self._file.read(size)
        if len(payload) != size:
            raise IOError(f"Incomplete IMU read: {len(payload)}/{size} bytes")
        return payload

    # Decode a fresh measurement and compensate for gyro bias.
    def read(self) -> ImuSample:
        sample = decode_sample(self._read(0x3B, 14))
        return ImuSample(
            (sample.ax - self.accel_bias[0]) / self.accel_scale[0],
            (sample.ay - self.accel_bias[1]) / self.accel_scale[1],
            (sample.az - self.accel_bias[2]) / self.accel_scale[2],
            sample.gx - self.bias[0], sample.gy - self.bias[1],
            sample.gz - self.bias[2])

    # Estimate the zero-rate offset from stationary samples.
    def calibrate_gyro(self, samples: int = 200, interval_s: float = 0.01) -> None:
        if samples <= 0:
            raise ValueError("samples must be positive")
        total = [0.0, 0.0, 0.0]
        self.bias = (0.0, 0.0, 0.0)
        for _ in range(samples):
            sample = self.read()
            for index, value in enumerate((sample.gx, sample.gy, sample.gz)):
                total[index] += value
            time.sleep(interval_s)
        self.bias = tuple(value / samples for value in total)

    # Release the sensor bus.
    def close(self) -> None:
        if self._file is not None:
            self._file.close()
            self._file = None

"""Serial transport with explicit channel mapping and a dry-run alternative."""

from __future__ import annotations

import logging
import time

from .battery import BatteryTelemetry
from .control import DriveConfig, ZERO
from .protocol import FrameParser, battery_voltage, motor_duty_packet


def wheel_to_motor(wheels: tuple[float, ...], config: DriveConfig) -> tuple[float, ...]:
    if len(wheels) != 4:
        raise ValueError("Expected FL, FR, RL, RR wheel duties")
    motors = [0.0] * 4
    for wheel, channel, sign in zip(wheels, config.motor_channels, config.motor_signs):
        motors[channel - 1] = wheel * sign
    return tuple(motors)


class DryRunTransport:
    def __init__(self, config: DriveConfig) -> None:
        self.config = config
        self.last_motor_duties = ZERO
        self.battery = BatteryTelemetry(config.telemetry_timeout_s)

    def write(self, wheels: tuple[float, ...]) -> None:
        self.last_motor_duties = wheel_to_motor(wheels, self.config)

    def close(self) -> None:
        self.write(ZERO)


class SerialTelemetryReader:
    def __init__(self, config: DriveConfig) -> None:
        import serial  # Optional dependency, loaded only for real hardware.
        self.config = config
        self.port = serial.Serial(config.serial_device, config.serial_baudrate,
                                  timeout=0.05, write_timeout=0.1, exclusive=True)
        self.parser = FrameParser()
        self.last_telemetry_at: float | None = None
        self.battery = BatteryTelemetry(config.telemetry_timeout_s)

    def poll(self) -> None:
        available = self.port.in_waiting
        if not available:
            return
        data = self.port.read(available)
        for function, payload in self.parser.feed(data):
            if function == 0:  # SYS reports are emitted periodically by Model A.
                self.last_telemetry_at = time.monotonic()
                if payload and payload[0] == 4:
                    try:
                        self.battery.update(battery_voltage(payload))
                    except ValueError as exc:
                        self.battery.invalidate()
                        logging.getLogger(__name__).warning("Battery report rejected: %s", exc)

    def link_healthy(self) -> bool:
        return (self.last_telemetry_at is not None and
                time.monotonic() - self.last_telemetry_at < self.config.telemetry_timeout_s)

    def close(self) -> None:
        self.port.close()


class SerialTransport(SerialTelemetryReader):
    def __init__(self, config: DriveConfig) -> None:
        if not config.hardware_enabled:
            raise RuntimeError("Hardware output is disabled in config.json")
        super().__init__(config)

    def write(self, wheels: tuple[float, ...]) -> None:
        # Model A telemetry can pause while motors are active; a successful
        # command write is still valid and the caller's timeout handles stops.
        packet = motor_duty_packet(wheel_to_motor(wheels, self.config))
        if self.port.write(packet) != len(packet):
            raise IOError("Incomplete motor command write")

    def close(self) -> None:
        try:
            for attempt in range(4):
                self.write(ZERO)
                if attempt < 3:
                    time.sleep(0.03)
        finally:
            super().close()

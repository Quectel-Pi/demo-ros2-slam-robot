# Provide the launch supervisor with a separate motor stop path.
"""Send a zero-duty stop after the motor bridge exits unexpectedly."""

from __future__ import annotations

import argparse
from datetime import datetime, timezone
import json
import time
from pathlib import Path

from .protocol import motor_duty_packet

STOP_FRAMES = 4
STOP_INTERVAL_S = 0.03


# Send zero wheel duties through the configured transport during cleanup.
def stop_motor(config_path) -> bool:
    """Open the configured serial port and write four zero-duty frames.

    Returns False without touching the port when hardware output is disabled.
    Raises on invalid configuration or serial failures so the caller can log it.
    """
    config = json.loads(Path(config_path).read_text(encoding="utf-8"))
    if not config.get("hardware_enabled"):
        return False
    device = config.get("serial_device")
    baudrate = config.get("serial_baudrate")
    if not isinstance(device, str) or not device:
        raise ValueError("serial_device must be a non-empty path")
    if not isinstance(baudrate, int) or baudrate <= 0:
        raise ValueError("serial_baudrate must be a positive integer")

    import serial

    packet = motor_duty_packet((0.0, 0.0, 0.0, 0.0))
    port = serial.Serial(device, baudrate, write_timeout=0.1, exclusive=True)
    try:
        for index in range(STOP_FRAMES):
            if port.write(packet) != len(packet):
                raise IOError("Incomplete zero-duty write")
            if index + 1 < STOP_FRAMES:
                time.sleep(STOP_INTERVAL_S)
    finally:
        port.close()
    return True


# Load the drive configuration and run the stop helper.
def main() -> None:
    parser = argparse.ArgumentParser(description="Send a motor stop from the M2 host")
    parser.add_argument("config", type=Path)
    args = parser.parse_args()
    deadline = time.monotonic() + 2
    while True:
        try:
            written = stop_motor(args.config)
            break
        except OSError:
            if time.monotonic() >= deadline:
                raise
            time.sleep(.1)
    stamp = datetime.now(timezone.utc).isoformat(timespec="milliseconds")
    print(f"{stamp} host_motor_stop={'zero_frames_sent' if written else 'hardware_disabled'}", flush=True)


if __name__ == "__main__":
    main()

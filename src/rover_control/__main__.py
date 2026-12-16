# Inspect the output of the same wheel mixer used by the motor bridge.
"""Offline command preview. This entry point never opens the motor serial port."""

import argparse
import json
import time

from .control import Controller, DriveConfig
from .transport import DryRunTransport


# Preview the wheel duties for a body velocity without opening the serial port.
def main() -> None:
    parser = argparse.ArgumentParser(description="Preview a body velocity command")
    parser.add_argument("--config", required=True)
    parser.add_argument("--vx", type=float, default=0.0)
    parser.add_argument("--vy", type=float, default=0.0)
    parser.add_argument("--wz", type=float, default=0.0)
    args = parser.parse_args()
    config = DriveConfig.load(args.config)
    controller = Controller(config)
    transport = DryRunTransport(config)
    now = time.monotonic()
    controller.command(args.vx, args.vy, args.wz, now)
    transport.write(controller.output(now))
    print(json.dumps({"mode": "dry_run", "wheel_order": ["FL", "FR", "RL", "RR"],
                      "wheel_duty_pct": controller.output(now),
                      "motor_duty_pct": transport.last_motor_duties}))


if __name__ == "__main__":
    main()

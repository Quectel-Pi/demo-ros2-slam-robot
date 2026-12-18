# Coordinate manual and autonomous owners of the shared wheel controller.
"""Keep manual and autonomous velocity commands mutually exclusive."""

from __future__ import annotations

import math

from .control import Controller, ZERO


# Keep a single owner for manual and autonomous drive requests.
class CommandArbiter:
    """Claim autonomy only after task acceptance; release after its result or cancellation."""

    # Attach the wheel controller and start without an autonomous owner.
    def __init__(self, controller: Controller) -> None:
        self.controller = controller
        self.owner = "idle"
        self.pending_cancel_owner: str | None = None
        self._last_manual_at: float | None = None

    # Pass manual velocity only when autonomous control does not own the drive.
    def command_manual(self, vx: float, vy: float, wz: float, now: float) -> None:
        self.output(now)
        if self.owner not in ("idle", "manual"):
            raise RuntimeError("Manual control is unavailable while another owner is active")
        self.controller.command(vx, vy, wz, now)
        self.owner = "manual"
        self._last_manual_at = now

    # Stop a manual command without taking control from an autonomous task.
    def stop_manual(self, now: float) -> None:
        if self.owner != "manual":
            raise RuntimeError("Manual control does not own motion")
        self.controller.command(0.0, 0.0, 0.0, now)
        self.owner = "idle"
        self._last_manual_at = None

    # Reserve the drive for an accepted autonomous task.
    def claim_autonomy(self, owner: str, now: float) -> None:
        if owner not in ("navigation", "exploration"):
            raise ValueError("Autonomous owner must be navigation or exploration")
        self.output(now)
        if self.owner != "idle":
            raise RuntimeError("Motion is already owned")
        self.owner = owner

    # Forward velocity only for the task that owns the drive.
    def command_autonomy(self, owner: str, vx: float, vy: float, wz: float,
                         now: float) -> None:
        if self.owner != owner or owner not in ("navigation", "exploration"):
            raise RuntimeError("Autonomous command does not own motion")
        self.controller.command(vx, vy, wz, now)

    # End the matching task and stop its last command.
    def release_autonomy(self, owner: str, now: float) -> None:
        if self.owner == "emergency" and self.pending_cancel_owner == owner:
            self.pending_cancel_owner = None
            return
        if self.owner != owner or owner not in ("navigation", "exploration"):
            raise RuntimeError("Autonomous task does not own motion")
        self.controller.command(0.0, 0.0, 0.0, now)
        self.owner = "idle"

    # Withdraw control and latch the controller stop.
    def emergency_stop(self) -> None:
        if self.owner in ("navigation", "exploration"):
            self.pending_cancel_owner = self.owner
        self.controller.emergency_stop()
        self.owner = "emergency"
        self._last_manual_at = None

    # Clear the latch without restoring a previous drive command.
    def reset_emergency_stop(self) -> None:
        if self.owner != "emergency" or self.pending_cancel_owner is not None:
            raise RuntimeError("Wait for autonomous cancellation before reset")
        self.controller.reset_emergency_stop()
        self.owner = "idle"

    # Read the current wheel duties after the controller watchdog check.
    def output(self, now: float) -> tuple[float, ...]:
        if not math.isfinite(now):
            raise ValueError("Time must be finite")
        duties = self.controller.output(now)
        if (self.owner == "manual" and self._last_manual_at is not None and
                (now < self._last_manual_at or
                 now - self._last_manual_at >= self.controller.config.command_timeout_s)):
            self.owner = "idle"
            self._last_manual_at = None
        return duties if self.owner in ("manual", "navigation", "exploration") else ZERO

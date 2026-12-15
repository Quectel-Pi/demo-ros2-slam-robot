"""Keep manual and autonomous velocity commands mutually exclusive."""

from __future__ import annotations

import math

from .control import Controller, ZERO


class CommandArbiter:
    """Claim autonomy only after task acceptance; release after its result or cancellation."""

    def __init__(self, controller: Controller) -> None:
        self.controller = controller
        self.owner = "idle"
        self.pending_cancel_owner: str | None = None
        self._last_manual_at: float | None = None

    def command_manual(self, vx: float, vy: float, wz: float, now: float) -> None:
        self.output(now)
        if self.owner not in ("idle", "manual"):
            raise RuntimeError("Manual control is unavailable while another owner is active")
        self.controller.command(vx, vy, wz, now)
        self.owner = "manual"
        self._last_manual_at = now

    def stop_manual(self, now: float) -> None:
        if self.owner != "manual":
            raise RuntimeError("Manual control does not own motion")
        self.controller.command(0.0, 0.0, 0.0, now)
        self.owner = "idle"
        self._last_manual_at = None

    def claim_autonomy(self, owner: str, now: float) -> None:
        if owner not in ("navigation", "exploration"):
            raise ValueError("Autonomous owner must be navigation or exploration")
        self.output(now)
        if self.owner != "idle":
            raise RuntimeError("Motion is already owned")
        self.owner = owner

    def command_autonomy(self, owner: str, vx: float, vy: float, wz: float,
                         now: float) -> None:
        if self.owner != owner or owner not in ("navigation", "exploration"):
            raise RuntimeError("Autonomous command does not own motion")
        self.controller.command(vx, vy, wz, now)

    def release_autonomy(self, owner: str, now: float) -> None:
        if self.owner == "emergency" and self.pending_cancel_owner == owner:
            self.pending_cancel_owner = None
            return
        if self.owner != owner or owner not in ("navigation", "exploration"):
            raise RuntimeError("Autonomous task does not own motion")
        self.controller.command(0.0, 0.0, 0.0, now)
        self.owner = "idle"

    def emergency_stop(self) -> None:
        if self.owner in ("navigation", "exploration"):
            self.pending_cancel_owner = self.owner
        self.controller.emergency_stop()
        self.owner = "emergency"
        self._last_manual_at = None

    def reset_emergency_stop(self) -> None:
        if self.owner != "emergency" or self.pending_cancel_owner is not None:
            raise RuntimeError("Wait for autonomous cancellation before reset")
        self.controller.reset_emergency_stop()
        self.owner = "idle"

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

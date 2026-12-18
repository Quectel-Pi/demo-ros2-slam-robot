# Keep missing, invalid and stale battery readings distinguishable for the Web status.
"""Voltage availability and sample age, without a state-of-charge estimate."""

import math
import time


# Track the last voltage sample separately from its validity and age.
class BatteryTelemetry:
    # Set the freshness limit and start without a reading.
    def __init__(self, timeout_s: float = 2.0) -> None:
        if not math.isfinite(timeout_s) or timeout_s <= 0:
            raise ValueError("Battery timeout must be positive and finite")
        self.timeout_s = timeout_s
        self.voltage_v: float | None = None
        self.updated_at: float | None = None

    # Recover the sample time from the age reported by the producer.
    def _sample_time(self, age_s: float) -> float:
        if not math.isfinite(age_s) or age_s < 0:
            self.voltage_v = None
            self.updated_at = time.monotonic()
            raise ValueError("Battery sample age must be nonnegative and finite")
        return time.monotonic() - age_s

    # Record a voltage together with its original sampling time.
    def update(self, voltage_v: float, age_s: float = 0.0) -> None:
        self.updated_at = self._sample_time(age_s)
        if not math.isfinite(voltage_v) or voltage_v <= 0:
            self.voltage_v = None
            raise ValueError("Battery voltage must be positive and finite")
        self.voltage_v = voltage_v

    # Mark a received sample unusable while retaining its timing information.
    def invalidate(self, age_s: float = 0.0) -> None:
        self.voltage_v = None
        self.updated_at = self._sample_time(age_s)

    # Forget the reading when its source disappears.
    def clear(self) -> None:
        self.voltage_v = None
        self.updated_at = None

    # Report voltage availability and age to the caller.
    def snapshot(self) -> dict:
        age = None if self.updated_at is None else time.monotonic() - self.updated_at
        if age is None:
            status = "unavailable"
        elif age > self.timeout_s:
            status = "stale"
        else:
            status = "valid" if self.voltage_v is not None else "invalid"
        return {"voltage_v": self.voltage_v if status == "valid" else None,
                "status": status, "age_s": age}

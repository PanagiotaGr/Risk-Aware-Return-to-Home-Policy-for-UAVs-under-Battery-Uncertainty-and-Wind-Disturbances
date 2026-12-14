"""Monotonic receipt-age checks for the experimental SITL adapters."""

import math


def fresh_receipt(received_at: float | None, now: float, max_age: float) -> bool:
    """Missing, nonfinite, future and expired receipt times are not fresh."""
    if received_at is None or not all(math.isfinite(x) for x in (received_at, now, max_age)):
        return False
    return max_age > 0 and 0 <= now - received_at <= max_age


def usable_battery(connected: bool, soc: float, faults: int, powering_off: bool) -> bool:
    """Check the PX4 battery status fields without inventing a current or capacity."""
    return connected and math.isfinite(soc) and 0 <= soc <= 1 and faults == 0 and not powering_off

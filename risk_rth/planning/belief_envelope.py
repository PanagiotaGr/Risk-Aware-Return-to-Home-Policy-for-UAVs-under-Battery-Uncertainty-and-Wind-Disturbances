"""Conservative SoC evaluation margin for the experimental SITL route planner."""

import math


def conservative_belief(belief, soc_margin):
    """Evaluate the same risk model at a lower SoC, not at a relaxed threshold."""
    if len(belief) != 5 or not all(math.isfinite(v) for v in belief):
        raise ValueError("Invalid battery/wind belief")
    if not 0 <= belief[0] <= 1 or belief[1] < 0 or belief[4] < 0:
        raise ValueError("Invalid SoC or uncertainty")
    if not math.isfinite(soc_margin) or not 0 <= soc_margin <= 0.1:
        raise ValueError("SoC margin must be in [0, 0.1]")
    return (max(0.0, belief[0] - soc_margin), *belief[1:])


def belief_supported(assessed, current):
    """Keep an assessment only while the observed SoC covers its evaluated floor.

    This is monotonic for the repository's battery energy model at fixed noise.
    Existing wind and uncertainty consistency limits are retained; this does not
    establish a robust bound over those variables or certify physical flight.
    """
    if len(assessed) != 5 or len(current) != 5:
        return False
    if not all(math.isfinite(v) for v in (*assessed, *current)):
        return False
    if not 0 <= assessed[0] <= current[0] <= 1:
        return False
    if min(assessed[1], assessed[4], current[1], current[4]) < 0:
        return False
    return all(
        abs(a - b) <= limit
        for a, b, limit in zip(assessed[1:], current[1:], (0.01, 0.5, 0.5, 0.2))
    )

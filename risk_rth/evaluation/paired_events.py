"""Paired binary outcome evidence, including zero-discordance uncertainty."""

from __future__ import annotations

import math
from collections.abc import Sequence


def _binomial_cdf(k: int, n: int, p: float) -> float:
    if p == 0.0 or k >= n:
        return 1.0
    if p == 1.0:
        return 0.0
    logs = [
        math.lgamma(n + 1)
        - math.lgamma(j + 1)
        - math.lgamma(n - j + 1)
        + j * math.log(p)
        + (n - j) * math.log1p(-p)
        for j in range(k + 1)
    ]
    peak = max(logs)
    return min(1.0, math.exp(peak) * sum(math.exp(x - peak) for x in logs))


def discordance_upper_bound(discordant: int, n: int, alpha: float = 0.05) -> float:
    """One-sided exact binomial upper limit, by inversion of the lower tail."""
    if n <= 0 or not 0 <= discordant <= n or not 0 < alpha < 1:
        raise ValueError("invalid binomial inputs")
    if discordant == n:
        return 1.0
    if discordant == 0:
        return -math.expm1(math.log(alpha) / n)
    lo, hi = 0.0, 1.0
    for _ in range(64):
        mid = (lo + hi) / 2
        if _binomial_cdf(discordant, n, mid) > alpha:
            lo = mid
        else:
            hi = mid
    return hi


def paired_binary_events(candidate: Sequence[bool], baseline: Sequence[bool]) -> dict:
    """Exact McNemar test and conservative risk-difference confidence interval.

    For iid pairs, the absolute marginal risk difference cannot exceed the
    discordance probability. Invert its binomial tail even with zero events.
    """
    if len(candidate) != len(baseline) or not candidate:
        raise ValueError("nonempty aligned observations required")
    if any(not isinstance(value, bool) for value in (*candidate, *baseline)):
        raise ValueError("binary outcomes must be booleans")
    n = len(candidate)
    candidate_only = sum(a and not b for a, b in zip(candidate, baseline, strict=True))
    baseline_only = sum(b and not a for a, b in zip(candidate, baseline, strict=True))
    both = sum(a and b for a, b in zip(candidate, baseline, strict=True))
    discordant = candidate_only + baseline_only
    tail = min(candidate_only, baseline_only)
    p_value = min(
        1.0,
        2 * sum(math.comb(discordant, j) for j in range(tail + 1)) / 2**discordant,
    )
    bound = discordance_upper_bound(discordant, n)
    return {
        "n_pairs": n,
        "both_events": both,
        "neither_event": n - both - discordant,
        "candidate_only": candidate_only,
        "baseline_only": baseline_only,
        "mean_difference": (candidate_only - baseline_only) / n,
        "exact_mcnemar_p": p_value,
        "discordance_upper95": bound,
        "ci95_low": -bound,
        "ci95_high": bound,
        "interval_method": "conservative symmetric bound via exact discordance upper limit",
    }

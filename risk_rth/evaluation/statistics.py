"""Statistical utilities for reproducible policy evaluation.

These functions summarize simulation evidence. They do not establish external
validity or certify the underlying physical models.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass
from statistics import mean, median, stdev


@dataclass(frozen=True)
class SummaryStatistics:
    """Descriptive statistics and a normal-approximation mean interval."""

    n: int
    mean: float
    standard_deviation: float
    median: float
    q25: float
    q75: float
    minimum: float
    maximum: float
    ci95_low: float
    ci95_high: float


def _quantile(values: Sequence[float], probability: float) -> float:
    """Linearly interpolated empirical quantile without optional dependencies."""

    if not values:
        raise ValueError("At least one value is required")
    if not 0.0 <= probability <= 1.0:
        raise ValueError("probability must be in [0, 1]")
    ordered = sorted(float(value) for value in values)
    if len(ordered) == 1:
        return ordered[0]
    index = probability * (len(ordered) - 1)
    lower = math.floor(index)
    upper = math.ceil(index)
    if lower == upper:
        return ordered[lower]
    weight = index - lower
    return ordered[lower] * (1.0 - weight) + ordered[upper] * weight


def summarize(values: Sequence[float], z: float = 1.96) -> SummaryStatistics:
    """Return descriptive statistics for independent experimental repetitions."""

    if not values:
        raise ValueError("At least one value is required")
    samples = [float(value) for value in values]
    sample_mean = mean(samples)
    sample_std = stdev(samples) if len(samples) > 1 else 0.0
    half_width = z * sample_std / math.sqrt(len(samples)) if len(samples) > 1 else 0.0
    return SummaryStatistics(
        n=len(samples),
        mean=sample_mean,
        standard_deviation=sample_std,
        median=median(samples),
        q25=_quantile(samples, 0.25),
        q75=_quantile(samples, 0.75),
        minimum=min(samples),
        maximum=max(samples),
        ci95_low=sample_mean - half_width,
        ci95_high=sample_mean + half_width,
    )


def wilson_interval(successes: int, trials: int, z: float = 1.96) -> tuple[float, float]:
    """Wilson score interval for a binomial success probability."""

    if trials <= 0:
        raise ValueError("trials must be positive")
    if successes < 0 or successes > trials:
        raise ValueError("successes must be in [0, trials]")
    p_hat = successes / trials
    denominator = 1.0 + z**2 / trials
    centre = (p_hat + z**2 / (2.0 * trials)) / denominator
    half_width = (
        z
        * math.sqrt(p_hat * (1.0 - p_hat) / trials + z**2 / (4.0 * trials**2))
        / denominator
    )
    return max(0.0, centre - half_width), min(1.0, centre + half_width)


def paired_mean_difference(
    candidate: Sequence[float], baseline: Sequence[float], z: float = 1.96
) -> dict[str, float]:
    """Estimate a paired mean difference using identical ordered scenarios/seeds."""

    if len(candidate) != len(baseline):
        raise ValueError("candidate and baseline must have identical lengths")
    if not candidate:
        raise ValueError("At least one paired observation is required")
    differences = [float(a) - float(b) for a, b in zip(candidate, baseline, strict=True)]
    stats = summarize(differences, z=z)
    return {
        "n_pairs": float(stats.n),
        "mean_difference": stats.mean,
        "standard_deviation_difference": stats.standard_deviation,
        "ci95_low": stats.ci95_low,
        "ci95_high": stats.ci95_high,
    }

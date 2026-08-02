"""Calibration diagnostics for predicted safe-arrival probabilities."""

from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class CalibrationBin:
    """One reliability-diagram bin."""

    lower: float
    upper: float
    count: int
    mean_prediction: float
    empirical_frequency: float


def brier_score(probabilities: list[float], outcomes: list[bool]) -> float:
    """Mean squared probability error for binary safe-arrival outcomes."""

    _validate(probabilities, outcomes)
    return sum(
        (probability - float(outcome)) ** 2
        for probability, outcome in zip(probabilities, outcomes, strict=True)
    ) / len(probabilities)


def reliability_bins(
    probabilities: list[float], outcomes: list[bool], n_bins: int = 10
) -> list[CalibrationBin]:
    """Partition predictions into equal-width bins for a reliability diagram."""

    _validate(probabilities, outcomes)
    if n_bins <= 0:
        raise ValueError("n_bins must be positive")
    bins: list[CalibrationBin] = []
    for index in range(n_bins):
        lower = index / n_bins
        upper = (index + 1) / n_bins
        members = [
            (probability, outcome)
            for probability, outcome in zip(probabilities, outcomes, strict=True)
            if lower <= probability < upper or (index == n_bins - 1 and probability == 1.0)
        ]
        if not members:
            continue
        mean_prediction = sum(item[0] for item in members) / len(members)
        empirical_frequency = sum(float(item[1]) for item in members) / len(members)
        bins.append(
            CalibrationBin(
                lower=lower,
                upper=upper,
                count=len(members),
                mean_prediction=mean_prediction,
                empirical_frequency=empirical_frequency,
            )
        )
    return bins


def expected_calibration_error(
    probabilities: list[float], outcomes: list[bool], n_bins: int = 10
) -> float:
    """Weighted absolute reliability gap across equal-width bins."""

    bins = reliability_bins(probabilities, outcomes, n_bins=n_bins)
    total = len(probabilities)
    return sum(
        calibration_bin.count
        / total
        * abs(calibration_bin.mean_prediction - calibration_bin.empirical_frequency)
        for calibration_bin in bins
    )


def maximum_calibration_error(
    probabilities: list[float], outcomes: list[bool], n_bins: int = 10
) -> float:
    """Largest absolute reliability gap among populated bins."""

    bins = reliability_bins(probabilities, outcomes, n_bins=n_bins)
    return max(
        abs(calibration_bin.mean_prediction - calibration_bin.empirical_frequency)
        for calibration_bin in bins
    )


def _validate(probabilities: list[float], outcomes: list[bool]) -> None:
    if len(probabilities) != len(outcomes):
        raise ValueError("probabilities and outcomes must have identical lengths")
    if not probabilities:
        raise ValueError("At least one prediction is required")
    if any(probability < 0.0 or probability > 1.0 for probability in probabilities):
        raise ValueError("probabilities must lie in [0, 1]")

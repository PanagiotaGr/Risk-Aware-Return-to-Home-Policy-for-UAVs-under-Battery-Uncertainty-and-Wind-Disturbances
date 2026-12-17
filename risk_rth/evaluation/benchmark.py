"""Utilities for paired, long-form policy benchmark datasets."""

from __future__ import annotations

import math
from dataclasses import asdict, dataclass
from typing import Any

from risk_rth.models.state import SimulationResult


@dataclass(frozen=True)
class TrialRecord:
    """One policy outcome for one controlled scenario and random seed."""

    scenario: str
    seed: int
    policy: str
    success: bool
    unsafe_failure: bool
    early_return: bool
    remaining_soc: float
    distance_completed_m: float
    predicted_safe_probability: float | None
    rth_trigger_time_s: float | None
    termination_reason: str | None = None
    truth_sha256: str | None = None
    truth_consumed_steps: int | None = None
    target_reached: bool | None = None
    terminal_destination: str | None = None
    reserve_preserved: bool | None = None
    adaptive_soc_mae: float | None = None
    last_estimated_health: float | None = None
    last_estimated_soc_bias: float | None = None

    def as_csv_row(self) -> dict[str, Any]:
        row = asdict(self)
        if self.predicted_safe_probability is None:
            row["predicted_safe_probability"] = ""
        if self.rth_trigger_time_s is None:
            row["rth_trigger_time_s"] = ""
        return row


def last_pre_return_probability(result: SimulationResult) -> float | None:
    """Return the final finite risk estimate recorded before or at RTH triggering.

    This quantity is available only for probabilistic policies. It estimates the
    feasibility of returning from the last outbound decision state. Calibration
    against realized safe termination is therefore an intervention-conditioned
    diagnostic, not a counterfactual certification of model correctness.
    """

    estimates: list[float] = []
    for sample in result.history:
        value = float(sample.get("p_safe", float("nan")))
        if math.isfinite(value):
            estimates.append(value)
    return estimates[-1] if estimates else None


def make_trial_record(
    scenario: str,
    seed: int,
    result: SimulationResult,
    truth_sha256: str | None = None,
    truth_consumed_steps: int | None = None,
) -> TrialRecord:
    """Convert a simulator result into the repository's long-form schema."""

    adaptive = [row for row in result.history if "estimated_soc" in row]
    mae = (
        sum(abs(float(row["estimated_soc"]) - float(row["soc"])) for row in adaptive)
        / len(adaptive)
        if adaptive
        else None
    )
    return TrialRecord(
        scenario=scenario,
        seed=seed,
        policy=result.policy_name,
        success=result.success,
        unsafe_failure=result.unsafe_failure,
        early_return=result.early_return,
        remaining_soc=result.remaining_soc,
        distance_completed_m=result.distance_completed_m,
        predicted_safe_probability=last_pre_return_probability(result),
        rth_trigger_time_s=result.rth_trigger_time_s,
        termination_reason=result.termination_reason,
        truth_sha256=truth_sha256,
        truth_consumed_steps=truth_consumed_steps,
        target_reached=result.target_reached,
        terminal_destination=result.terminal_destination,
        reserve_preserved=result.reserve_preserved,
        adaptive_soc_mae=mae,
        last_estimated_health=float(adaptive[-1]["estimated_health"]) if adaptive else None,
        last_estimated_soc_bias=float(adaptive[-1]["estimated_soc_bias"]) if adaptive else None,
    )

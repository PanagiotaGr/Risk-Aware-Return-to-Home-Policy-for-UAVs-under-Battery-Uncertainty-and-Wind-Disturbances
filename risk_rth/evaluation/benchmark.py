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
    mission_completed: bool
    planned_recovery: bool
    controlled_emergency: bool
    recovery_destination: str | None
    remaining_soc: float
    distance_completed_m: float
    predicted_safe_probability: float | None
    rth_trigger_time_s: float | None

    def as_csv_row(self) -> dict[str, Any]:
        row = asdict(self)
        if self.predicted_safe_probability is None:
            row["predicted_safe_probability"] = ""
        if self.rth_trigger_time_s is None:
            row["rth_trigger_time_s"] = ""
        if self.recovery_destination is None:
            row["recovery_destination"] = ""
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


def recovery_destination(result: SimulationResult) -> str | None:
    """Infer the committed recovery destination from the recorded trajectory."""

    if not result.early_return:
        return None

    for sample in reversed(result.history):
        destination = sample.get("destination")
        if isinstance(destination, str):
            if destination == "emergency_site":
                return "emergency_site"
            if destination != "target":
                return destination

        alternate = sample.get("alternate_landing")
        if alternate is not None and float(alternate) == 1.0:
            return "alternate"

        returning_home = sample.get("returning_home")
        if returning_home is not None and float(returning_home) == 1.0:
            return "home"

    # Legacy binary RTH policies do not record an explicit destination name.
    if result.success:
        return "home"
    return None


def is_controlled_emergency(result: SimulationResult) -> bool:
    """Return whether termination was a controlled emergency rather than depletion."""

    if result.unsafe_failure or result.success or not result.early_return:
        return False
    return any(
        sample.get("destination") == "emergency_site"
        or sample.get("action") == "EMERGENCY_LAND"
        for sample in result.history
    )


def make_trial_record(scenario: str, seed: int, result: SimulationResult) -> TrialRecord:
    """Convert a simulator result into the repository's long-form schema."""

    destination = recovery_destination(result)
    controlled_emergency = is_controlled_emergency(result)
    mission_completed = result.success and not result.early_return
    planned_recovery = result.success and result.early_return

    return TrialRecord(
        scenario=scenario,
        seed=seed,
        policy=result.policy_name,
        success=result.success,
        unsafe_failure=result.unsafe_failure,
        early_return=result.early_return,
        mission_completed=mission_completed,
        planned_recovery=planned_recovery,
        controlled_emergency=controlled_emergency,
        recovery_destination=destination,
        remaining_soc=result.remaining_soc,
        distance_completed_m=result.distance_completed_m,
        predicted_safe_probability=last_pre_return_probability(result),
        rth_trigger_time_s=result.rth_trigger_time_s,
    )

"""2D UAV mission simulator for controlled RTH experiments."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from risk_rth.estimation.adaptive_battery import AdaptiveBatteryObserver
from risk_rth.models.battery import BatteryModel
from risk_rth.models.energy import EnergyModel
from risk_rth.models.state import SimulationResult
from risk_rth.models.wind import WindModel
from risk_rth.planning.adaptive_supervisor import AdaptiveMissionSupervisor
from risk_rth.planning.destination_selection import RiskAwareDestinationSelector
from risk_rth.planning.policies import RTHPolicy
from risk_rth.planning.sequential_policy import MissionAction
from risk_rth.planning.supervisor import RiskAwareMissionSupervisor
from risk_rth.simulation.battery_truth import BatteryTruth
from risk_rth.simulation.frozen_wind import FrozenWind


@dataclass(frozen=True)
class SimulatorConfig:
    dt_s: float = 1.0
    cruise_speed_mps: float = 8.0
    max_time_s: float = 300.0
    initial_soc: float = 1.0
    home_xy_m: tuple[float, float] = (0.0, 0.0)
    target_xy_m: tuple[float, float] = (600.0, 0.0)
    landing_radius_m: float = 5.0
    require_round_trip: bool = False


class MissionSimulator2D:
    """Deterministic integration loop with stochastic policy internals."""

    def __init__(
        self,
        config: SimulatorConfig,
        battery: BatteryModel,
        wind: WindModel,
        energy: EnergyModel,
        seed: int = 7,
        frozen_wind: FrozenWind | None = None,
        battery_truth: BatteryTruth | None = None,
        truth_energy: EnergyModel | None = None,
    ) -> None:
        self.config = config
        self.battery = battery
        self.battery_truth = battery_truth
        self.physical_battery = battery_truth.physical_model(battery) if battery_truth else battery
        self.wind = wind
        self.energy = energy
        self.truth_energy = truth_energy if truth_energy is not None else energy
        self.rng = np.random.default_rng(seed)
        self.frozen_wind = frozen_wind
        self.consumed_wind_steps: list[int] = []
        if frozen_wind is not None and (
            frozen_wind.dt_s != config.dt_s
            or len(frozen_wind.samples) != int(config.max_time_s / config.dt_s)
        ):
            raise ValueError("frozen wind grid must match simulation horizon")

    def _truth_wind(self, step: int) -> np.ndarray:
        if self.frozen_wind is None:
            return self.wind.deterministic(step * self.config.dt_s)
        self.consumed_wind_steps.append(step)
        return np.asarray(self.frozen_wind.samples[step], dtype=float)

    def run(self, policy: RTHPolicy) -> SimulationResult:
        """Run the legacy binary continue/return-home policy interface."""
        if self.battery_truth is not None:
            raise ValueError("battery truth mismatch supports supervised missions only")
        home = np.asarray(self.config.home_xy_m, dtype=float)
        target = np.asarray(self.config.target_xy_m, dtype=float)
        position = home.copy()
        soc = self.config.initial_soc
        returning_home = False
        rth_trigger_time_s: float | None = None
        history: list[dict[str, float | str]] = []
        distance_completed = 0.0

        for step in range(int(self.config.max_time_s / self.config.dt_s)):
            time_s = step * self.config.dt_s
            goal = home if returning_home else target
            delta = goal - position
            distance_to_goal = float(np.linalg.norm(delta))
            if distance_to_goal <= self.config.landing_radius_m:
                if returning_home or np.allclose(goal, home):
                    return SimulationResult(
                        policy_name=policy.name,
                        success=True,
                        unsafe_failure=False,
                        early_return=returning_home,
                        remaining_soc=soc,
                        distance_completed_m=distance_completed,
                        rth_trigger_time_s=rth_trigger_time_s,
                        history=history,
                        termination_reason="completed",
                    )
                returning_home = True
                rth_trigger_time_s = time_s
                goal = home
                delta = goal - position
                distance_to_goal = float(np.linalg.norm(delta))

            if not returning_home:
                trigger, estimate = policy.should_return(
                    position, home, soc, self.battery, self.wind, self.energy, self.rng, time_s
                )
                if trigger:
                    returning_home = True
                    rth_trigger_time_s = time_s
                    goal = home
                    delta = goal - position
                    distance_to_goal = float(np.linalg.norm(delta))
            else:
                estimate = None

            direction = delta / max(distance_to_goal, 1e-9)
            step_distance = min(self.config.cruise_speed_mps * self.config.dt_s, distance_to_goal)
            velocity = direction * (step_distance / self.config.dt_s)
            wind_xy = self._truth_wind(step)
            energy_used = self.truth_energy.step_energy_wh(velocity, wind_xy, self.config.dt_s)
            soc = self.battery.drain_soc(soc, energy_used)
            if soc <= 0.0:
                return SimulationResult(
                    policy.name,
                    False,
                    True,
                    returning_home,
                    0.0,
                    distance_completed,
                    rth_trigger_time_s,
                    history,
                    termination_reason="energy_depleted",
                )

            previous = position.copy()
            position = position + velocity * self.config.dt_s
            if not returning_home:
                distance_completed += float(np.linalg.norm(position - previous))

            history.append(
                {
                    "time_s": time_s,
                    "x_m": float(position[0]),
                    "y_m": float(position[1]),
                    "soc": float(soc),
                    "wind_x_mps": float(wind_xy[0]),
                    "wind_y_mps": float(wind_xy[1]),
                    "p_safe": float(estimate.p_safe) if estimate is not None else float("nan"),
                    "returning_home": float(returning_home),
                }
            )

        # Time limit is a censored/incomplete mission, not evidence of unsafe depletion.
        return SimulationResult(
            policy.name,
            False,
            False,
            returning_home,
            soc,
            distance_completed,
            rth_trigger_time_s,
            history,
            termination_reason="timeout",
        )

    def run_risk_aware_recovery(
        self,
        selector: RiskAwareDestinationSelector,
        alternate_sites: dict[str, tuple[float, float]] | None = None,
        decision_interval_steps: int = 1,
    ) -> SimulationResult:
        """Run a closed-loop mission with risk-aware recovery-destination choice."""
        if self.battery_truth is not None:
            raise ValueError("battery truth mismatch supports supervised missions only")
        if decision_interval_steps <= 0:
            raise ValueError("decision_interval_steps must be positive")

        home = np.asarray(self.config.home_xy_m, dtype=float)
        target = np.asarray(self.config.target_xy_m, dtype=float)
        destinations = {"home": home}
        for name, xy in (alternate_sites or {}).items():
            if name == "home":
                raise ValueError("alternate site name 'home' is reserved")
            destinations[name] = np.asarray(xy, dtype=float)

        position = home.copy()
        soc = self.config.initial_soc
        recovery_name: str | None = None
        recovery_goal: np.ndarray | None = None
        rth_trigger_time_s: float | None = None
        history: list[dict[str, float | str]] = []
        distance_completed = 0.0
        last_p_safe = float("nan")
        last_ci_low = float("nan")

        for step in range(int(self.config.max_time_s / self.config.dt_s)):
            time_s = step * self.config.dt_s
            if recovery_goal is None and step % decision_interval_steps == 0:
                assessments = selector.assess(
                    position=position,
                    destinations=destinations,
                    estimated_soc=soc,
                    battery=self.battery,
                    wind=self.wind,
                    energy=self.energy,
                    rng=self.rng,
                    time_s=time_s,
                )
                home_assessment = next(item for item in assessments if item.name == "home")
                last_p_safe = home_assessment.estimate.p_safe
                last_ci_low = home_assessment.estimate.ci_low
                if last_ci_low < selector.minimum_safe_probability:
                    selected = selector.select(assessments)
                    recovery_name = selected.name
                    recovery_goal = selected.position_xy_m.copy()
                    rth_trigger_time_s = time_s
                    last_p_safe = selected.estimate.p_safe
                    last_ci_low = selected.estimate.ci_low

            goal = recovery_goal if recovery_goal is not None else target
            delta = goal - position
            distance_to_goal = float(np.linalg.norm(delta))
            if distance_to_goal <= self.config.landing_radius_m:
                if recovery_goal is not None:
                    wind_xy = self.wind.deterministic(time_s)
                    history.append(
                        {
                            "time_s": time_s,
                            "x_m": float(position[0]),
                            "y_m": float(position[1]),
                            "soc": float(soc),
                            "wind_x_mps": float(wind_xy[0]),
                            "wind_y_mps": float(wind_xy[1]),
                            "p_safe": float(last_p_safe),
                            "p_safe_ci_low": float(last_ci_low),
                            "returning_home": float(recovery_name == "home"),
                            "recovering": 1.0,
                            "alternate_landing": float(recovery_name != "home"),
                        }
                    )
                    return SimulationResult(
                        policy_name="risk_aware_recovery",
                        success=True,
                        unsafe_failure=False,
                        early_return=True,
                        remaining_soc=soc,
                        distance_completed_m=distance_completed,
                        rth_trigger_time_s=rth_trigger_time_s,
                        history=history,
                        termination_reason="completed",
                    )
                return SimulationResult(
                    policy_name="risk_aware_recovery",
                    success=True,
                    unsafe_failure=False,
                    early_return=False,
                    remaining_soc=soc,
                    distance_completed_m=distance_completed,
                    rth_trigger_time_s=None,
                    history=history,
                    termination_reason="completed",
                )

            direction = delta / max(distance_to_goal, 1e-9)
            step_distance = min(
                self.config.cruise_speed_mps * self.config.dt_s,
                distance_to_goal,
            )
            velocity = direction * (step_distance / self.config.dt_s)
            wind_xy = self._truth_wind(step)
            energy_used = self.truth_energy.step_energy_wh(velocity, wind_xy, self.config.dt_s)
            soc = self.battery.drain_soc(soc, energy_used)
            if soc <= 0.0:
                return SimulationResult(
                    "risk_aware_recovery",
                    False,
                    True,
                    recovery_goal is not None,
                    0.0,
                    distance_completed,
                    rth_trigger_time_s,
                    history,
                    termination_reason="energy_depleted",
                )

            previous = position.copy()
            position = position + velocity * self.config.dt_s
            if recovery_goal is None:
                distance_completed += float(np.linalg.norm(position - previous))

            history.append(
                {
                    "time_s": time_s,
                    "x_m": float(position[0]),
                    "y_m": float(position[1]),
                    "soc": float(soc),
                    "wind_x_mps": float(wind_xy[0]),
                    "wind_y_mps": float(wind_xy[1]),
                    "p_safe": float(last_p_safe),
                    "p_safe_ci_low": float(last_ci_low),
                    "returning_home": float(recovery_name == "home"),
                    "recovering": float(recovery_goal is not None),
                    "alternate_landing": float(
                        recovery_name is not None and recovery_name != "home"
                    ),
                }
            )

        # Time limit is a censored/incomplete mission, not evidence of unsafe depletion.
        return SimulationResult(
            "risk_aware_recovery",
            False,
            False,
            recovery_goal is not None,
            soc,
            distance_completed,
            rth_trigger_time_s,
            history,
            termination_reason="timeout",
        )

    def run_supervised(
        self,
        supervisor: RiskAwareMissionSupervisor,
        alternate_sites: dict[str, tuple[float, float]] | None = None,
        decision_interval_steps: int = 1,
        reduced_speed_fraction: float = 0.5,
        battery_observer: AdaptiveBatteryObserver | None = None,
        adaptive_supervisor: AdaptiveMissionSupervisor | None = None,
    ) -> SimulationResult:
        """Execute sequential supervisor actions in the vehicle integration loop.

        Recovery actions are committed irreversibly once selected. HOLD and
        REDUCE_SPEED affect the actual velocity for the current decision epoch
        and can be reconsidered later. EMERGENCY_LAND is represented as a
        controlled terminal recovery, distinct from unsafe battery depletion.
        """
        if adaptive_supervisor is not None:
            if battery_observer is not None or adaptive_supervisor.supervisor is not supervisor:
                raise ValueError("Adaptive supervisor requires its own observers and shared policy")
            battery_observer = adaptive_supervisor.adaptive.battery
        if decision_interval_steps <= 0:
            raise ValueError("decision_interval_steps must be positive")
        if not 0.0 < reduced_speed_fraction < 1.0:
            raise ValueError("reduced_speed_fraction must lie in (0, 1)")

        home = np.asarray(self.config.home_xy_m, dtype=float)
        target = np.asarray(self.config.target_xy_m, dtype=float)
        destinations = {"home": home}
        for name, xy in (alternate_sites or {}).items():
            if name == "home":
                raise ValueError("alternate site name 'home' is reserved")
            destinations[name] = np.asarray(xy, dtype=float)

        initial_target_distance = max(float(np.linalg.norm(target - home)), 1e-9)
        position = home.copy()
        soc = self.config.initial_soc
        current_action = MissionAction.CONTINUE_MISSION
        committed_goal: np.ndarray | None = None
        committed_name: str | None = None
        rth_trigger_time_s: float | None = None
        history: list[dict[str, float | str]] = []
        distance_completed = 0.0
        last_p_safe = float("nan")
        last_score = float("nan")

        cumulative_wh = 0.0
        if battery_observer is not None:
            observation = self.battery_truth.observe(soc) if self.battery_truth else soc
            battery_observer.update(observation, cumulative_wh)

        round_trip = self.config.require_round_trip
        reached_target = False
        horizon = int(self.config.max_time_s / self.config.dt_s)

        def finish(reason: str, arrival: str | None = None) -> SimulationResult:
            early = not reached_target and (
                committed_goal is not None or reason == "emergency_landing"
            )
            return SimulationResult(
                policy_name="sequential_risk_supervisor",
                success=reason == "completed",
                unsafe_failure=reason == "energy_depleted",
                early_return=early,
                remaining_soc=soc,
                distance_completed_m=distance_completed,
                rth_trigger_time_s=rth_trigger_time_s,
                history=history,
                termination_reason=reason,
                target_reached=reached_target,
                terminal_destination=arrival,
                reserve_preserved=(soc >= self.battery.reserve_soc) if arrival else None,
            )

        for step in range(horizon + int(round_trip)):
            time_s = step * self.config.dt_s
            if round_trip:
                if committed_goal is None and np.linalg.norm(position - target) <= (
                    self.config.landing_radius_m
                ):
                    reached_target = True
                    committed_goal = home.copy()
                    committed_name = "home"
                    current_action = MissionAction.RETURN_HOME_DIRECT
                    rth_trigger_time_s = time_s
                    last_p_safe = float("nan")
                    last_score = float("nan")
                if committed_goal is not None and np.linalg.norm(position - committed_goal) <= (
                    self.config.landing_radius_m
                ):
                    return finish("completed", committed_name)
                if step == horizon:
                    break
            mission_progress = min(1.0, distance_completed / initial_target_distance)

            if committed_goal is None and step % decision_interval_steps == 0:
                observation = self.battery_truth.observe(soc) if self.battery_truth else soc
                if adaptive_supervisor is not None:
                    decision = adaptive_supervisor.decide(
                        position, destinations, observation, self.rng, mission_progress, time_s
                    )
                else:
                    decision = supervisor.decide(
                        position=position,
                        destinations=destinations,
                        estimated_soc=battery_observer.soc if battery_observer else observation,
                        battery=battery_observer.battery if battery_observer else self.battery,
                        wind=self.wind,
                        energy=self.energy,
                        rng=self.rng,
                        mission_progress=mission_progress,
                        time_s=time_s,
                    )
                current_action = decision.evaluation.action
                last_p_safe = decision.evaluation.probability_safe_return
                last_score = decision.evaluation.score

                if current_action in {
                    MissionAction.RETURN_HOME_DIRECT,
                    MissionAction.LAND_AT_ALTERNATE_SITE,
                }:
                    if decision.destination_xy_m is None or decision.destination_name is None:
                        raise RuntimeError("Recovery action requires an explicit destination")
                    committed_goal = decision.destination_xy_m.copy()
                    committed_name = decision.destination_name
                    rth_trigger_time_s = time_s
                elif current_action == MissionAction.EMERGENCY_LAND:
                    wind_xy = self.wind.deterministic(time_s)
                    history.append(
                        {
                            "time_s": time_s,
                            "x_m": float(position[0]),
                            "y_m": float(position[1]),
                            "soc": float(soc),
                            "wind_x_mps": float(wind_xy[0]),
                            "wind_y_mps": float(wind_xy[1]),
                            "p_safe": float(last_p_safe),
                            "action_score": float(last_score),
                            "action": current_action.value,
                            "destination": "emergency_site",
                            "speed_mps": 0.0,
                            "recovering": 1.0,
                        }
                    )
                    if round_trip:
                        rth_trigger_time_s = time_s
                        return finish("emergency_landing")
                    return SimulationResult(
                        policy_name="sequential_risk_supervisor",
                        success=False,
                        unsafe_failure=False,
                        early_return=True,
                        remaining_soc=soc,
                        distance_completed_m=distance_completed,
                        rth_trigger_time_s=time_s,
                        history=history,
                        termination_reason="emergency_landing",
                    )

            goal = committed_goal if committed_goal is not None else target
            delta = goal - position
            distance_to_goal = float(np.linalg.norm(delta))
            if distance_to_goal <= self.config.landing_radius_m:
                if round_trip:
                    return finish("completed", committed_name)
                return SimulationResult(
                    policy_name="sequential_risk_supervisor",
                    success=True,
                    unsafe_failure=False,
                    early_return=committed_goal is not None,
                    remaining_soc=soc,
                    distance_completed_m=distance_completed,
                    rth_trigger_time_s=rth_trigger_time_s,
                    history=history,
                    termination_reason="completed",
                )

            if current_action == MissionAction.HOLD_POSITION and committed_goal is None:
                velocity = np.zeros(2, dtype=float)
            else:
                direction = delta / max(distance_to_goal, 1e-9)
                speed = self.config.cruise_speed_mps
                if current_action == MissionAction.REDUCE_SPEED and committed_goal is None:
                    speed *= reduced_speed_fraction
                step_distance = min(speed * self.config.dt_s, distance_to_goal)
                velocity = direction * (step_distance / self.config.dt_s)

            wind_xy = self._truth_wind(step)
            energy_used = self.truth_energy.step_energy_wh(velocity, wind_xy, self.config.dt_s)
            soc = self.physical_battery.drain_soc(soc, energy_used)
            cumulative_wh += energy_used
            if adaptive_supervisor is not None:
                adaptive = adaptive_supervisor.adaptive
                # Ideal simulated telemetry from the completed integration interval.
                adaptive.wind.update(tuple(velocity), tuple(velocity - wind_xy), time_s)
                predicted = adaptive.energy.nominal.step_energy_wh(
                    velocity, wind_xy, self.config.dt_s
                )
                adaptive.energy.update(predicted, energy_used)
            if battery_observer is not None and energy_used > 0:
                observation = self.battery_truth.observe(soc) if self.battery_truth else soc
                battery_observer.update(observation, cumulative_wh)
            if soc <= 0.0:
                if round_trip:
                    return finish("energy_depleted")
                return SimulationResult(
                    "sequential_risk_supervisor",
                    False,
                    True,
                    committed_goal is not None,
                    0.0,
                    distance_completed,
                    rth_trigger_time_s,
                    history,
                    termination_reason="energy_depleted",
                )

            previous = position.copy()
            position = position + velocity * self.config.dt_s
            if committed_goal is None:
                distance_completed += float(np.linalg.norm(position - previous))

            history.append(
                {
                    "time_s": time_s,
                    "x_m": float(position[0]),
                    "y_m": float(position[1]),
                    "soc": float(soc),
                    "wind_x_mps": float(wind_xy[0]),
                    "wind_y_mps": float(wind_xy[1]),
                    "p_safe": float(last_p_safe),
                    "action_score": float(last_score),
                    "action": current_action.value,
                    "destination": committed_name or "target",
                    "speed_mps": float(np.linalg.norm(velocity)),
                    "recovering": float(committed_goal is not None),
                }
            )
            if adaptive_supervisor is not None:
                history[-1].update(
                    estimated_energy_scale=adaptive_supervisor.adaptive.energy.scale,
                    estimated_wind_bias_x=float(adaptive_supervisor.adaptive.wind.bias[0]),
                    estimated_wind_bias_y=float(adaptive_supervisor.adaptive.wind.bias[1]),
                )
            if battery_observer is not None:
                history[-1].update(
                    estimated_soc=battery_observer.soc,
                    estimated_health=battery_observer.health,
                    estimated_soc_bias=battery_observer.bias,
                    health_identified=float(battery_observer.ready),
                )

        # Time limit is a censored/incomplete mission, not evidence of unsafe depletion.
        if round_trip:
            return finish("timeout")
        return SimulationResult(
            "sequential_risk_supervisor",
            False,
            False,
            committed_goal is not None,
            soc,
            distance_completed,
            rth_trigger_time_s,
            history,
            termination_reason="timeout",
        )

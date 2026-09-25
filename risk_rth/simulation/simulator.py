"""2D UAV mission simulator for controlled RTH experiments."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from risk_rth.models.battery import BatteryModel
from risk_rth.models.energy import EnergyModel
from risk_rth.models.state import SimulationResult
from risk_rth.models.wind import WindModel
from risk_rth.planning.destination_selection import RiskAwareDestinationSelector
from risk_rth.planning.policies import RTHPolicy
from risk_rth.planning.sequential_policy import MissionAction
from risk_rth.planning.supervisor import RiskAwareMissionSupervisor


@dataclass(frozen=True)
class SimulatorConfig:
    dt_s: float = 1.0
    cruise_speed_mps: float = 8.0
    max_time_s: float = 300.0
    initial_soc: float = 1.0
    home_xy_m: tuple[float, float] = (0.0, 0.0)
    target_xy_m: tuple[float, float] = (600.0, 0.0)
    landing_radius_m: float = 5.0


class MissionSimulator2D:
    """Deterministic integration loop with stochastic policy internals."""

    def __init__(
        self,
        config: SimulatorConfig,
        battery: BatteryModel,
        wind: WindModel,
        energy: EnergyModel,
        seed: int = 7,
        belief_battery: BatteryModel | None = None,
        belief_wind: WindModel | None = None,
        belief_energy: EnergyModel | None = None,
    ) -> None:
        self.config = config

        # Truth models drive the simulated vehicle. Belief models are what the
        # decision policy assumes. Keeping them separate is essential for
        # model-mismatch experiments and prevents the controller from receiving
        # privileged access to the simulator's true physics.
        self.battery = battery
        self.wind = wind
        self.energy = energy
        self.belief_battery = belief_battery or battery
        self.belief_wind = belief_wind or wind
        self.belief_energy = belief_energy or energy

        # Keep environment randomness independent from Monte Carlo / policy
        # randomness. This guarantees that changing MC sample count or policy
        # internals does not silently change the truth disturbance sequence.
        truth_seed, belief_seed = np.random.SeedSequence(seed).spawn(2)
        self.truth_rng = np.random.default_rng(truth_seed)
        self.rng = np.random.default_rng(belief_seed)

    def _sample_truth_wind(self, time_s: float) -> np.ndarray:
        """Sample the simulator-truth wind at one execution step."""
        return self.wind.sample(1, self.truth_rng, time_s=time_s)[0]

    def run(self, policy: RTHPolicy) -> SimulationResult:
        """Run the legacy binary continue/return-home policy interface."""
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
                    )
                returning_home = True
                rth_trigger_time_s = time_s
                goal = home
                delta = goal - position
                distance_to_goal = float(np.linalg.norm(delta))

            if not returning_home:
                trigger, estimate = policy.should_return(
                    position,
                    home,
                    soc,
                    self.belief_battery,
                    self.belief_wind,
                    self.belief_energy,
                    self.rng,
                    time_s,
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
            velocity = direction * self.config.cruise_speed_mps
            wind_xy = self._sample_truth_wind(time_s)
            energy_used = self.energy.step_energy_wh(velocity, wind_xy, self.config.dt_s)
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

        return SimulationResult(
            policy.name,
            False,
            True,
            returning_home,
            soc,
            distance_completed,
            rth_trigger_time_s,
            history,
        )

    def run_risk_aware_recovery(
        self,
        selector: RiskAwareDestinationSelector,
        alternate_sites: dict[str, tuple[float, float]] | None = None,
        decision_interval_steps: int = 1,
    ) -> SimulationResult:
        """Run a closed-loop mission with risk-aware recovery-destination choice."""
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
                    battery=self.belief_battery,
                    wind=self.belief_wind,
                    energy=self.belief_energy,
                    rng=self.rng,
                    time_s=time_s,
                )
                home_assessment = next(item for item in assessments if item.name == "home")
                last_p_safe = home_assessment.estimate.p_safe
                last_ci_low = home_assessment.estimate.ci_low
                if last_ci_low < selector.minimum_safe_probability:
                    selected = selector.select(assessments, position=position)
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
                    wind_xy = self._sample_truth_wind(time_s)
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
                )

            direction = delta / max(distance_to_goal, 1e-9)
            step_distance = min(
                self.config.cruise_speed_mps * self.config.dt_s,
                distance_to_goal,
            )
            velocity = direction * (step_distance / self.config.dt_s)
            wind_xy = self._sample_truth_wind(time_s)
            energy_used = self.energy.step_energy_wh(velocity, wind_xy, self.config.dt_s)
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

        return SimulationResult(
            "risk_aware_recovery",
            False,
            True,
            recovery_goal is not None,
            soc,
            distance_completed,
            rth_trigger_time_s,
            history,
        )

    def run_supervised(
        self,
        supervisor: RiskAwareMissionSupervisor,
        alternate_sites: dict[str, tuple[float, float]] | None = None,
        decision_interval_steps: int = 1,
        reduced_speed_fraction: float = 0.5,
    ) -> SimulationResult:
        """Execute sequential supervisor actions in the vehicle integration loop.

        Recovery actions are committed irreversibly once selected. HOLD and
        REDUCE_SPEED affect the actual velocity for the current decision epoch
        and can be reconsidered later. EMERGENCY_LAND is represented as a
        controlled terminal recovery, distinct from unsafe battery depletion.
        """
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

        for step in range(int(self.config.max_time_s / self.config.dt_s)):
            time_s = step * self.config.dt_s
            mission_progress = min(1.0, distance_completed / initial_target_distance)

            if committed_goal is None and step % decision_interval_steps == 0:
                decision = supervisor.decide(
                    position=position,
                    destinations=destinations,
                    estimated_soc=soc,
                    battery=self.belief_battery,
                    wind=self.belief_wind,
                    energy=self.belief_energy,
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
                    wind_xy = self._sample_truth_wind(time_s)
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
                    return SimulationResult(
                        policy_name="sequential_risk_supervisor",
                        success=False,
                        unsafe_failure=False,
                        early_return=True,
                        remaining_soc=soc,
                        distance_completed_m=distance_completed,
                        rth_trigger_time_s=time_s,
                        history=history,
                    )

            goal = committed_goal if committed_goal is not None else target
            delta = goal - position
            distance_to_goal = float(np.linalg.norm(delta))
            if distance_to_goal <= self.config.landing_radius_m:
                return SimulationResult(
                    policy_name="sequential_risk_supervisor",
                    success=True,
                    unsafe_failure=False,
                    early_return=committed_goal is not None,
                    remaining_soc=soc,
                    distance_completed_m=distance_completed,
                    rth_trigger_time_s=rth_trigger_time_s,
                    history=history,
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

            wind_xy = self._sample_truth_wind(time_s)
            energy_used = self.energy.step_energy_wh(velocity, wind_xy, self.config.dt_s)
            soc = self.battery.drain_soc(soc, energy_used)
            if soc <= 0.0:
                return SimulationResult(
                    "sequential_risk_supervisor",
                    False,
                    True,
                    committed_goal is not None,
                    0.0,
                    distance_completed,
                    rth_trigger_time_s,
                    history,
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

        return SimulationResult(
            "sequential_risk_supervisor",
            False,
            True,
            committed_goal is not None,
            soc,
            distance_completed,
            rth_trigger_time_s,
            history,
        )

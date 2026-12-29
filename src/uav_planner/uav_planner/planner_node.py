#!/usr/bin/env python3

"""ROS 2 adapter for the repository's existing risk-aware mission supervisor."""

from __future__ import annotations

import math
import time

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from risk_rth.models.battery import BatteryModel
from risk_rth.models.energy import EnergyModel
from risk_rth.models.wind import WindModel
from risk_rth.planning.destination_selection import RiskAwareDestinationSelector
from risk_rth.planning.sequential_policy import MissionAction, SequentialRiskPolicy
from risk_rth.planning.supervisor import RiskAwareMissionSupervisor
from risk_rth.planning.telemetry_freshness import fresh_receipt
from risk_rth.uncertainty.monte_carlo import MonteCarloRiskEstimator
from uav_interfaces.msg import (BatteryState, MissionSupervisorDecision, RTHDecision, UavState,
                                WindState)

RECOVERY_ACTIONS = {
    MissionAction.RETURN_HOME_DIRECT,
    MissionAction.RETURN_HOME_ENERGY_OPTIMAL,
    MissionAction.REROUTE_AROUND_HEADWIND,
    MissionAction.LAND_AT_ALTERNATE_SITE,
    MissionAction.EMERGENCY_LAND,
    MissionAction.ABORT_MISSION,
}

# Vehicle sources whose inputs must stay fresh, and the battery source each expects.
SIMULATOR_BATTERY_SOURCES = {
    'px4_sitl': 'px4_battery_status',
    'gazebo': 'gazebo_battery_estimate',
    'px4_gazebo': 'gazebo_battery_estimate',
}

OUTBOUND_MODES = ('MISSION', 'HOLD')


class RiskAwarePlanner(Node):
    """
    Expose the core research supervisor through ROS 2 topics.

    No risk, battery, wind, or energy equation is reimplemented here. This node
    converts telemetry into the existing model classes, calls
    :class:`RiskAwareMissionSupervisor`, and serializes the resulting action.
    """

    def __init__(self) -> None:
        super().__init__('uav_planner')

        self.declare_parameter('decision_period_s', 0.5)
        self.declare_parameter('seed', 7)
        self.declare_parameter('safe_return_threshold', 0.95)
        self.declare_parameter('minimum_reserve_wh', 5.0)
        self.declare_parameter('mc_samples', 512)
        # Braking and turning cost distance and energy after a return is ordered.
        # Zero keeps the assessment at the current position.
        self.declare_parameter('turnaround_time_s', 0.0)
        self.declare_parameter('turnaround_energy_wh', 0.0)

        self.declare_parameter('home_x_m', 0.0)
        self.declare_parameter('home_y_m', 0.0)
        self.declare_parameter('alternate_sites', '')

        self.declare_parameter('battery.capacity_wh', 100.0)
        self.declare_parameter('battery.soc_noise_std_fallback', 0.03)
        self.declare_parameter('battery.health', 1.0)
        self.declare_parameter('battery.reserve_soc', 0.08)

        self.declare_parameter('wind.std_mps_fallback', 0.5)
        self.declare_parameter('wind.gust_amplitude_mps', 0.0)
        self.declare_parameter('wind.gust_period_s', 20.0)

        self.declare_parameter('energy.base_wh_per_m', 0.012)
        self.declare_parameter('energy.airspeed_mps', 8.0)
        self.declare_parameter('energy.headwind_gain', 0.08)
        self.declare_parameter('energy.crosswind_gain', 0.03)
        self.declare_parameter('energy.safety_factor', 1.15)

        self.threshold = float(self.get_parameter('safe_return_threshold').value)
        self.mc_samples = int(self.get_parameter('mc_samples').value)
        self.turnaround_time_s = float(self.get_parameter('turnaround_time_s').value)
        self.turnaround_energy_wh = float(self.get_parameter('turnaround_energy_wh').value)
        if self.turnaround_time_s < 0.0 or self.turnaround_energy_wh < 0.0:
            raise ValueError('turnaround allowances must be non-negative')
        self.home = np.array(
            [
                float(self.get_parameter('home_x_m').value),
                float(self.get_parameter('home_y_m').value),
            ],
            dtype=float,
        )
        self.destinations = {'home': self.home}
        self.destinations.update(
            self._parse_alternate_sites(str(self.get_parameter('alternate_sites').value))
        )

        estimator = MonteCarloRiskEstimator(n_samples=self.mc_samples)
        selector = RiskAwareDestinationSelector(
            minimum_safe_probability=self.threshold,
            estimator=estimator,
        )
        policy = SequentialRiskPolicy(
            safe_return_threshold=self.threshold,
            minimum_reserve_wh=float(self.get_parameter('minimum_reserve_wh').value),
        )
        self.supervisor = RiskAwareMissionSupervisor(selector=selector, policy=policy)

        self.energy = EnergyModel(
            base_wh_per_m=float(self.get_parameter('energy.base_wh_per_m').value),
            airspeed_mps=float(self.get_parameter('energy.airspeed_mps').value),
            headwind_gain=float(self.get_parameter('energy.headwind_gain').value),
            crosswind_gain=float(self.get_parameter('energy.crosswind_gain').value),
            safety_factor=float(self.get_parameter('energy.safety_factor').value),
        )

        self.battery_capacity_wh = float(self.get_parameter('battery.capacity_wh').value)
        self.battery_health = float(self.get_parameter('battery.health').value)
        self.battery_reserve_soc = float(self.get_parameter('battery.reserve_soc').value)
        self.battery_std_fallback = float(
            self.get_parameter('battery.soc_noise_std_fallback').value
        )
        self.wind_std_fallback = float(self.get_parameter('wind.std_mps_fallback').value)
        self.wind_gust_amplitude = float(
            self.get_parameter('wind.gust_amplitude_mps').value
        )
        self.wind_gust_period = float(self.get_parameter('wind.gust_period_s').value)

        self.state: UavState | None = None
        self.battery_state: BatteryState | None = None
        self.wind_state: WindState | None = None

        self.seed = int(self.get_parameter('seed').value)
        self.rng = np.random.default_rng(self.seed)
        self.decision_index = 0
        self.start_time_ns: int | None = None
        self.state_received_at = None
        self.battery_received_at = None
        self.wind_received_at = None
        self.sitl_abort_latched = False
        self.last_traced_action = None

        self.create_subscription(UavState, '/uav/state', self._state_callback, 10)
        self.create_subscription(
            BatteryState,
            '/uav/battery',
            self._battery_callback,
            10,
        )
        self.create_subscription(WindState, '/uav/wind', self._wind_callback, 10)

        self.supervisor_pub = self.create_publisher(
            MissionSupervisorDecision,
            '/uav/mission_supervisor/decision',
            10,
        )
        self.legacy_rth_pub = self.create_publisher(
            RTHDecision,
            '/uav/rth_decision',
            10,
        )

        period = float(self.get_parameter('decision_period_s').value)
        if period <= 0.0:
            raise ValueError('decision_period_s must be positive')
        self.create_timer(period, self._evaluate)

        self.get_logger().info(
            'Risk-aware ROS 2 supervisor started; core research models are used unchanged.'
        )

    @staticmethod
    def _parse_alternate_sites(specification: str) -> dict[str, np.ndarray]:
        sites: dict[str, np.ndarray] = {}
        if not specification.strip():
            return sites
        for item in specification.split(';'):
            parts = [part.strip() for part in item.split(':')]
            if len(parts) != 3 or not parts[0]:
                raise ValueError(
                    "alternate_sites must use 'name:x_m:y_m;name2:x_m:y_m' syntax"
                )
            name = parts[0]
            if name == 'home' or name in sites:
                raise ValueError(f'Invalid or duplicate alternate site name: {name}')
            sites[name] = np.array([float(parts[1]), float(parts[2])], dtype=float)
        return sites

    def _state_callback(self, msg: UavState) -> None:
        self.state = msg
        self.state_received_at = time.monotonic()

    def _battery_callback(self, msg: BatteryState) -> None:
        self.battery_state = msg
        self.battery_received_at = time.monotonic()

    def _wind_callback(self, msg: WindState) -> None:
        self.wind_state = msg
        self.wind_received_at = time.monotonic()

    def _battery_model(self) -> BatteryModel:
        assert self.battery_state is not None
        uncertainty = float(self.battery_state.soc_uncertainty)
        if not math.isfinite(uncertainty) or uncertainty < 0.0:
            uncertainty = self.battery_std_fallback
        return BatteryModel(
            capacity_wh=self.battery_capacity_wh,
            soc_noise_std=uncertainty,
            health=self.battery_health,
            reserve_soc=self.battery_reserve_soc,
        )

    def _wind_model(self) -> WindModel:
        assert self.wind_state is not None
        if self.wind_state.vector_valid:
            north = float(self.wind_state.north_mps)
            east = float(self.wind_state.east_mps)
        else:
            speed = max(0.0, float(self.wind_state.speed))
            direction_rad = math.radians(float(self.wind_state.direction))
            north = speed * math.cos(direction_rad)
            east = speed * math.sin(direction_rad)

        uncertainty = float(self.wind_state.std_mps)
        if not math.isfinite(uncertainty) or uncertainty < 0.0:
            uncertainty = self.wind_std_fallback

        return WindModel(
            mean_xy_mps=(north, east),
            std_mps=uncertainty,
            gust_amplitude_mps=self.wind_gust_amplitude,
            gust_period_s=self.wind_gust_period,
        )

    def _sitl_inputs_ready(self) -> bool:
        """For PX4 SITL and Gazebo: never evaluate energy risk using expired data."""
        if self.state is None or self.state.source not in SIMULATOR_BATTERY_SOURCES:
            return True
        now = time.monotonic()
        if not fresh_receipt(self.state_received_at, now, 0.5):
            return False
        battery_ok = (
            self.battery_state is not None
            and self.battery_state.source == SIMULATOR_BATTERY_SOURCES[self.state.source]
            and math.isfinite(self.battery_state.soc)
            and 0 <= self.battery_state.soc <= 1
            and fresh_receipt(self.battery_received_at, now, 3.0)
        )
        wind_ok = (
            self.wind_state is not None
            and fresh_receipt(self.wind_received_at, now, 3.0)
        )
        if battery_ok and wind_ok and not self.sitl_abort_latched:
            return True
        if self.state.source in ('gazebo', 'px4_gazebo'):
            # Stay silent: the mission manager returns home if decisions stop.
            self.get_logger().warning(
                'Skipping decision: simulator inputs are stale.', throttle_duration_sec=2.0
            )
            return False
        if self.state.armed and not self.sitl_abort_latched:
            self.sitl_abort_latched = True
            msg = MissionSupervisorDecision()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = 'rth_research_ned_xy'
            msg.action = MissionAction.ABORT_MISSION.value
            msg.recovery_action = True
            msg.safety_feasible = False
            msg.probability_safe_return = float('nan')
            msg.probability_safe_completion = float('nan')
            msg.safe_return_threshold = self.threshold
            msg.expected_energy_wh = float('nan')
            msg.residual_energy_mean_wh = float('nan')
            msg.residual_energy_variance_wh2 = float('nan')
            msg.action_score = float('nan')
            msg.decision_index = self.decision_index
            msg.reason = 'SITL telemetry invalid or expired; probability unknown'
            self.supervisor_pub.publish(msg)
            self.decision_index += 1
            self.get_logger().error(msg.reason)
        return False

    def _turnaround_state(self, soc: float) -> tuple[np.ndarray, float]:
        """Return the position and SoC from which a return ordered now would start."""
        position = np.array([self.state.x, self.state.y], dtype=float)
        if self.state.mission_mode not in OUTBOUND_MODES:
            return position, soc
        velocity = np.array([self.state.vx, self.state.vy], dtype=float)
        projected = position + velocity * self.turnaround_time_s
        used = self.turnaround_energy_wh / self.battery_capacity_wh
        return projected, max(0.0, soc - used)

    def _evaluate(self) -> None:
        if not self._sitl_inputs_ready():
            return
        if self.state is None or self.battery_state is None or self.wind_state is None:
            return

        soc = float(self.battery_state.soc)
        if not math.isfinite(soc):
            self.get_logger().warning('Skipping decision: battery SoC is not finite.')
            return
        position, soc = self._turnaround_state(min(1.0, max(0.0, soc)))

        now_ns = self.get_clock().now().nanoseconds
        if self.start_time_ns is None:
            self.start_time_ns = now_ns
        time_s = max(0.0, (now_ns - self.start_time_ns) * 1e-9)

        decision = self.supervisor.decide(
            position=position,
            destinations=self.destinations,
            estimated_soc=soc,
            battery=self._battery_model(),
            wind=self._wind_model(),
            energy=self.energy,
            rng=self.rng,
            mission_progress=min(1.0, max(0.0, float(self.state.mission_progress))),
            time_s=time_s,
        )

        evaluation = decision.evaluation
        action = evaluation.action
        if action != self.last_traced_action:
            self.last_traced_action = action
            distance = math.hypot(self.state.x - self.home[0], self.state.y - self.home[1])
            self.get_logger().info(
                f'Decision trace: index={self.decision_index} action={action.value} '
                f'soc={soc:.5f} distance_m={distance:.3f} '
                f'wind_ne=({self.wind_state.north_mps:.3f},{self.wind_state.east_mps:.3f}) '
                f'wind_source={self.wind_state.source}'
            )
            for assessment in decision.assessments:
                self.get_logger().info(
                    f'Decision trace: destination={assessment.name} '
                    f'p={assessment.estimate.p_safe:.5f} ci_low={assessment.estimate.ci_low:.5f} '
                    f'mean_required_wh={assessment.mean_required_energy_wh:.5f}'
                )
            for candidate in decision.candidates:
                self.get_logger().info(
                    f'Decision trace: candidate={candidate.action.value} '
                    f'destination={candidate.destination_name} '
                    f'feasible={candidate.safety_feasible} '
                    f'residual_wh={candidate.residual_energy_mean_wh:.5f} '
                    f'score={candidate.score:.5f}'
                )
        reason = (
            f'core supervisor selected {action.value}; '
            f'P_safe_return={evaluation.probability_safe_return:.3f}'
        )

        msg = MissionSupervisorDecision()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'rth_research_ned_xy'
        msg.action = action.value
        msg.probability_safe_completion = evaluation.probability_safe_completion
        msg.probability_safe_return = evaluation.probability_safe_return
        msg.safe_return_threshold = self.threshold
        msg.safety_feasible = evaluation.safety_feasible
        msg.recovery_action = action in RECOVERY_ACTIONS
        msg.destination_name = decision.destination_name or ''
        msg.has_destination = decision.destination_xy_m is not None
        if decision.destination_xy_m is not None:
            msg.destination_x = float(decision.destination_xy_m[0])
            msg.destination_y = float(decision.destination_xy_m[1])
        msg.expected_energy_wh = evaluation.expected_energy_wh
        msg.residual_energy_mean_wh = evaluation.residual_energy_mean_wh
        msg.residual_energy_variance_wh2 = evaluation.residual_energy_variance_wh2
        msg.action_score = evaluation.score
        msg.monte_carlo_samples = self.mc_samples
        msg.decision_index = self.decision_index
        msg.reason = reason
        self.supervisor_pub.publish(msg)

        legacy = RTHDecision()
        legacy.header = msg.header
        legacy.trigger_rth = action == MissionAction.RETURN_HOME_DIRECT
        legacy.safe_return_probability = evaluation.probability_safe_return
        legacy.risk_threshold = self.threshold
        legacy.reason = reason
        self.legacy_rth_pub.publish(legacy)

        self.get_logger().info(
            f'decision={self.decision_index} action={action.value} '
            f'P_safe_return={evaluation.probability_safe_return:.3f} '
            f'score={evaluation.score:.3f}'
        )
        self.decision_index += 1


def main(args=None) -> None:
    rclpy.init(args=args)
    node = RiskAwarePlanner()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

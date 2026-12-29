"""Record one simulated flight and exit when the mission is finished."""

from __future__ import annotations

import csv
import json
import math
from pathlib import Path

from geometry_msgs.msg import Vector3
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import BatteryState as RawBattery

from uav_interfaces.msg import BatteryState, MissionStatus, MissionSupervisorDecision, UavState
from uav_sim.runtime import run

FIELDS = [
    'time_s', 'north_m', 'east_m', 'up_m', 'v_north_mps', 'v_east_mps', 'v_up_mps',
    'phase', 'true_soc', 'estimated_soc', 'soc_std', 'power_w', 'energy_used_wh',
    'wind_north_mps', 'wind_east_mps', 'action', 'p_safe_return', 'expected_energy_wh',
]


class FlightRecorder(Node):
    """Write flight.csv, decisions.jsonl and summary.json from live topics."""

    def __init__(self) -> None:
        """Open the output files and subscribe to the flight topics."""
        super().__init__('flight_recorder')
        self.declare_parameter('output_dir', 'results/gazebo/latest')
        self.declare_parameter('scenario', '')
        self.declare_parameter('policy', '')
        self.declare_parameter('seed', 7)
        self.declare_parameter('max_duration_s', 600.0)
        self.declare_parameter('sample_period_s', 0.2)

        self.directory = Path(str(self.get_parameter('output_dir').value)).expanduser()
        self.directory.mkdir(parents=True, exist_ok=True)
        self.max_duration = float(self.get_parameter('max_duration_s').value)
        self.sample_period = float(self.get_parameter('sample_period_s').value)
        self.csv_file = (self.directory / 'flight.csv').open('w', newline='')
        self.writer = csv.DictWriter(self.csv_file, FIELDS)
        self.writer.writeheader()
        self.decision_file = (self.directory / 'decisions.jsonl').open('w')

        self.battery = None
        self.raw = None
        self.wind = None
        self.decision = None
        self.status = None
        self.start = None
        self.last_sample = None
        self.last_raw_time = None
        self.last_state = None
        self.energy_wh = 0.0
        self.max_distance = 0.0
        self.max_descent_mps = 0.0
        self.recovery = None
        self.phases = []
        self.finished = False

        self.create_subscription(UavState, '/uav/state', self._state, 50)
        self.create_subscription(BatteryState, '/uav/battery', self._battery, 50)
        self.create_subscription(
            RawBattery, '/uav/battery_raw', self._raw, qos_profile_sensor_data
        )
        self.create_subscription(Vector3, '/uav/wind_truth', self._wind, 50)
        self.create_subscription(MissionStatus, '/uav/mission/status', self._status, 50)
        self.create_subscription(
            MissionSupervisorDecision, '/uav/mission_supervisor/decision', self._decision, 50
        )

    def _wind(self, msg) -> None:
        self.wind = msg

    def _battery(self, msg) -> None:
        self.battery = msg

    def _raw(self, msg) -> None:
        now = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.last_raw_time is not None and now > self.last_raw_time:
            self.energy_wh += self._power(msg) * (now - self.last_raw_time) / 3600.0
        self.last_raw_time = now
        self.raw = msg

    @staticmethod
    def _power(msg) -> float:
        return max(0.0, -msg.current) * msg.voltage

    def _decision(self, msg) -> None:
        self.decision = msg
        record = {
            'time_s': msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9,
            'action': msg.action,
            'p_safe_return': _finite(msg.probability_safe_return),
            'expected_energy_wh': _finite(msg.expected_energy_wh),
            'residual_energy_mean_wh': _finite(msg.residual_energy_mean_wh),
            'destination': msg.destination_name,
            'reason': msg.reason,
        }
        self.decision_file.write(json.dumps(record) + '\n')

    def _status(self, msg) -> None:
        self.status = msg
        now = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if not self.phases or self.phases[-1]['phase'] != msg.phase:
            self.phases.append({'time_s': round(now, 3), 'phase': msg.phase})
        if self.recovery is None and msg.recovery_reason and self.last_state is not None:
            state = self.last_state
            self.recovery = {
                'reason': msg.recovery_reason,
                'time_s': round(now, 3),
                'distance_to_home_m': round(state.distance_to_home, 2),
                'true_soc': round(self.raw.percentage, 4) if self.raw else None,
                'p_safe_return': (
                    _finite(self.decision.probability_safe_return) if self.decision else None
                ),
            }
        if msg.finished:
            self._finish(msg.outcome)

    def _state(self, msg) -> None:
        now = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.start is None:
            self.start = now
        self.last_state = msg
        self.max_distance = max(self.max_distance, msg.distance_to_home)
        self.max_descent_mps = max(self.max_descent_mps, -msg.vz)
        if now - self.start > self.max_duration:
            self._finish('TIMEOUT')
            return
        if self.raw is None and now - self.start > 30.0:
            self.get_logger().error('No battery data: is the uav_plant_system plugin loaded?')
            self._finish('PLANT_UNAVAILABLE')
            return
        if self.raw is None or self.battery is None or self.wind is None:
            return
        if self.last_sample is not None and now - self.last_sample < self.sample_period:
            return
        self.last_sample = now
        decision = self.decision
        row = [
            now, msg.x, msg.y, msg.z, msg.vx, msg.vy, msg.vz, msg.mission_mode,
            self.raw.percentage, self.battery.soc, self.battery.soc_uncertainty,
            self._power(self.raw), self.energy_wh, self.wind.y, self.wind.x,
            decision.action if decision else '',
            decision.probability_safe_return if decision else math.nan,
            decision.expected_energy_wh if decision else math.nan,
        ]
        self.writer.writerow(
            {k: round(v, 5) if isinstance(v, float) else v for k, v in zip(FIELDS, row)}
        )

    def _finish(self, outcome) -> None:
        if self.finished:
            return
        self.finished = True
        state = self.last_state
        summary = {
            'simulator': state.source if state else 'gazebo',
            'scenario': str(self.get_parameter('scenario').value),
            'policy': str(self.get_parameter('policy').value),
            'seed': int(self.get_parameter('seed').value),
            'outcome': outcome,
            'safe_landing': outcome in ('HOME_LANDED', 'ALTERNATE_LANDED'),
            'mission_completed': bool(
                self.status and self.status.recovery_reason == 'mission_complete'
            ),
            'mission_progress': round(self.status.mission_progress, 4) if self.status else 0.0,
            'recovery': self.recovery,
            'final_true_soc': round(self.raw.percentage, 4) if self.raw else None,
            'energy_used_wh': round(self.energy_wh, 4),
            'max_distance_m': round(self.max_distance, 2),
            'max_descent_mps': round(self.max_descent_mps, 2),
            'final_distance_to_home_m': round(state.distance_to_home, 3) if state else None,
            'duration_s': round(self.last_time_s(), 2),
            'phases': self.phases,
        }
        (self.directory / 'summary.json').write_text(json.dumps(summary, indent=2) + '\n')
        self.csv_file.close()
        self.decision_file.close()
        self.get_logger().info(f'Flight finished: {outcome}; saved to {self.directory}')
        raise SystemExit

    def last_time_s(self) -> float:
        """Return the recorded flight duration in simulated seconds."""
        if self.last_state is None or self.start is None:
            return 0.0
        stamp = self.last_state.header.stamp
        return stamp.sec + stamp.nanosec * 1e-9 - self.start


def _finite(value):
    return round(value, 5) if math.isfinite(value) else None


def main(args=None) -> None:
    """Run the recorder until the mission finishes."""
    run(FlightRecorder, args)


if __name__ == '__main__':
    main()

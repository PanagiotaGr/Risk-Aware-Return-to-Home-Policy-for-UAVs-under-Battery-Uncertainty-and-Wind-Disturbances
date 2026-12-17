"""Record actual ROS 2 simulation telemetry as append-only JSON lines."""

import json
import math
import time
from pathlib import Path

import rclpy
from px4_msgs.msg import BatteryStatus, VehicleCommand, VehicleCommandAck, VehicleStatus
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, ReliabilityPolicy, QoSProfile

from uav_interfaces.msg import BatteryState, MissionSupervisorDecision, UavState, WindState
from uav_px4.qos import px4_qos_profile


def finite(value):
    """Preserve finite values and represent invalid measurements as null."""
    if isinstance(value, float) and not math.isfinite(value):
        return None
    return value


class EvidenceRecorder(Node):
    """Record read-only telemetry with monotonic receipt times and source stamps."""

    def __init__(self):
        super().__init__('uav_evidence_recorder')
        self.declare_parameter('evidence_dir', '')
        directory = Path(str(self.get_parameter('evidence_dir').value))
        directory.mkdir(parents=True, exist_ok=True)
        self.stream = (directory / 'telemetry.jsonl').open('x', encoding='utf-8')
        self.started = time.monotonic()
        self.create_subscription(UavState, '/uav/state', self._state, 10)
        self.create_subscription(BatteryState, '/uav/battery', self._battery, 10)
        self.create_subscription(WindState, '/uav/wind', self._wind, 10)
        self.create_subscription(
            MissionSupervisorDecision, '/uav/mission_supervisor/decision', self._decision, 10
        )
        self.create_subscription(
            VehicleStatus, '/fmu/out/vehicle_status_v1', self._status, px4_qos_profile()
        )
        self.create_subscription(
            BatteryStatus, '/fmu/out/battery_status_v1', self._raw_battery, px4_qos_profile()
        )
        # Volatile, best-effort observers do not request replay of old commands.
        command_qos = QoSProfile(
            depth=50,
            durability=DurabilityPolicy.VOLATILE,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )
        self.create_subscription(
            VehicleCommand, '/fmu/in/vehicle_command', self._command, command_qos
        )
        self.create_subscription(
            VehicleCommandAck, '/fmu/out/vehicle_command_ack', self._ack, command_qos
        )

    def _write(self, topic, msg, fields):
        row = dict(topic=topic, receipt_s=time.monotonic() - self.started)
        if hasattr(msg, 'header'):
            stamp = msg.header.stamp
            row['stamp_ns'] = int(stamp.sec) * 10**9 + int(stamp.nanosec)
        if hasattr(msg, 'timestamp'):
            row['px4_timestamp_us'] = int(msg.timestamp)
        row.update({name: finite(getattr(msg, name)) for name in fields})
        self.stream.write(json.dumps(row, allow_nan=False) + '\n')
        self.stream.flush()

    def _state(self, msg):
        self._write(
            'state', msg,
            ('x', 'y', 'z', 'armed', 'mission_mode', 'source', 'distance_to_home'),
        )

    def _battery(self, msg):
        self._write(
            'battery', msg,
            ('soc', 'soc_uncertainty', 'voltage_v', 'current_a',
             'estimated_remaining_energy', 'source'),
        )

    def _raw_battery(self, msg):
        self._write(
            'px4_battery_raw', msg,
            ('connected', 'remaining', 'voltage_v', 'current_a', 'faults', 'warning',
             'is_powering_off', 'source', 'id', 'remaining_capacity_wh'),
        )

    def _wind(self, msg):
        self._write('wind', msg, ('north_mps', 'east_mps', 'std_mps', 'source'))

    def _decision(self, msg):
        self._write(
            'decision', msg,
            ('action', 'probability_safe_return', 'safe_return_threshold', 'recovery_action', 'reason',
             'decision_index', 'safety_feasible', 'destination_name', 'has_destination',
             'expected_energy_wh', 'residual_energy_mean_wh', 'residual_energy_variance_wh2',
             'action_score', 'monte_carlo_samples'),
        )

    def _status(self, msg):
        self._write('px4_status', msg, ('nav_state', 'arming_state'))

    def _command(self, msg):
        self._write(
            'px4_command', msg,
            ('command', 'target_system', 'target_component', 'source_system',
             'source_component', 'from_external'),
        )

    def _ack(self, msg):
        self._write(
            'px4_command_ack', msg,
            ('command', 'result', 'result_param1', 'result_param2', 'target_system',
             'target_component', 'from_external'),
        )

    def destroy_node(self):
        """Close the evidence file before releasing the node."""
        self.stream.close()
        return super().destroy_node()


def main(args=None):
    """Run the read-only recorder."""
    rclpy.init(args=args)
    node = EvidenceRecorder()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

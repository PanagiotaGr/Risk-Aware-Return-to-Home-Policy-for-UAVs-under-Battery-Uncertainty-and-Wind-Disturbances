#!/usr/bin/env python3
"""Execute only supervisor actions with unambiguous PX4 semantics."""

from __future__ import annotations

import rclpy
from px4_msgs.msg import VehicleCommand
from rclpy.node import Node
from std_msgs.msg import String

from uav_interfaces.msg import MissionSupervisorDecision
from uav_px4.qos import px4_qos_profile


def px4_command_for_action(action: str) -> tuple[int, str] | None:
    """Return the explicit PX4 mapping for a supervisor recovery action."""
    if action == "RETURN_HOME_DIRECT":
        return VehicleCommand.VEHICLE_CMD_NAV_RETURN_TO_LAUNCH, "PX4 native RTL"
    if action in {"EMERGENCY_LAND", "ABORT_MISSION"}:
        return VehicleCommand.VEHICLE_CMD_NAV_LAND, "PX4 native land at current location"
    return None


class Px4MissionExecutor(Node):
    """Map validated recovery actions to PX4 vehicle commands.

    Direct return maps to PX4 RTL. Emergency/abort maps to PX4 land. Actions
    requiring an unimplemented local-route controller or global landing-site
    conversion are reported as unsupported rather than silently changed.
    """

    def __init__(self) -> None:
        super().__init__("uav_px4_executor")
        self.declare_parameter("execute_commands", False)
        self.declare_parameter("simulation_only", True)

        self.execute_commands = bool(self.get_parameter("execute_commands").value)
        simulation_only = bool(self.get_parameter("simulation_only").value)
        if self.execute_commands and not simulation_only:
            raise ValueError("PX4 command execution is restricted to simulation_only=true")

        qos = px4_qos_profile()
        self.command_pub = self.create_publisher(
            VehicleCommand,
            "/fmu/in/vehicle_command",
            qos,
        )
        self.status_pub = self.create_publisher(
            String,
            "/uav/mission_executor/status",
            10,
        )
        self.create_subscription(
            MissionSupervisorDecision,
            "/uav/mission_supervisor/decision",
            self._decision_callback,
            10,
        )
        self.last_executed_action = ""
        self.get_logger().info(
            f"PX4 SITL mission executor started; execute_commands={self.execute_commands}."
        )

    def _decision_callback(self, msg: MissionSupervisorDecision) -> None:
        if not msg.recovery_action or msg.action == self.last_executed_action:
            return

        mapping = px4_command_for_action(msg.action)
        if mapping is None:
            self._publish_status(
                f"unsupported:{msg.action}:decision published but no PX4 command was issued"
            )
            self.get_logger().warning(
                f"Supervisor selected {msg.action}; no validated PX4 mapping is implemented."
            )
            return

        command, description = mapping
        self._execute_or_report(msg.action, command, description)

    def _execute_or_report(self, action: str, command: int, description: str) -> None:
        if not self.execute_commands:
            self._publish_status(f"dry_run:{action}:{description}")
            return

        msg = VehicleCommand()
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        msg.command = int(command)
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.confirmation = 0
        msg.from_external = True
        self.command_pub.publish(msg)
        self.last_executed_action = action
        self._publish_status(f"published:{action}:{description}")
        self.get_logger().warning(f"Published SITL recovery command: {action} ({description}); PX4 acceptance unverified.")

    def _publish_status(self, text: str) -> None:
        msg = String()
        msg.data = text
        self.status_pub.publish(msg)


def main(args=None) -> None:
    """Run the simulation-only PX4 mission-executor node."""
    rclpy.init(args=args)
    node = Px4MissionExecutor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

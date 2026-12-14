"""Isolated simulation-only control fixture using a SYNTHETIC known-free map.

The recovery trigger and virtual forbidden region are deliberate test inputs.
This is not a SLAM map, not an obstacle collision experiment and not flight-ready code.
"""

from __future__ import annotations

import json
import math
import os
import time
from itertools import product
from pathlib import Path

import numpy as np
import rclpy
import yaml
from nav_msgs.msg import Path as RosPath
from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint, VehicleCommand
from px4_msgs.msg import VehicleLocalPosition, VehicleStatus
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header, String

from risk_rth.planning.route_tracking import MapToNed, cell_at, center
from uav_interfaces.msg import MissionSupervisorDecision
from uav_px4.qos import px4_qos_profile

PREFIX = "/uav_route_sitl/fmu"
RESOLUTION = 0.5
HOME = (0, 0, 5)
OUTBOUND = (8, 0, 5)
VIRTUAL_BLOCKED = frozenset(product(range(3, 6), range(-1, 2), range(1, 9)))
FREE = frozenset(product(range(-5, 14), range(-7, 8), range(1, 11))) - VIRTUAL_BLOCKED
OUTBOUND_POINTS = (HOME, (0, -4, 5), (8, -4, 5), OUTBOUND)


class RouteFixture(Node):
    def __init__(self):
        super().__init__("route_sitl_fixture")
        if (
            os.environ.get("GITHUB_ACTIONS") != "true"
            or os.environ.get("PX4_UXRCE_DDS_NS") != "uav_route_sitl"
            or os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST"
        ):
            raise RuntimeError("The fixture runs only in an isolated GitHub SITL runner")
        self.declare_parameter("evidence_dir", "")
        path = self.get_parameter("evidence_dir").value
        if not path:
            raise ValueError("evidence_dir is required")
        self.output = Path(path)
        self.output.mkdir(parents=True, exist_ok=True)
        self.qos = px4_qos_profile()
        self.command = self.create_publisher(VehicleCommand, PREFIX + "/in/vehicle_command", self.qos)
        self.heartbeat = self.create_publisher(
            OffboardControlMode, PREFIX + "/in/offboard_control_mode", self.qos
        )
        self.setpoint = self.create_publisher(
            TrajectorySetpoint, PREFIX + "/in/trajectory_setpoint", self.qos
        )
        self.map_pub = self.create_publisher(PointCloud2, "/uav/mapping/known_free", 1)
        self.decision_pub = self.create_publisher(
            MissionSupervisorDecision, "/uav/mission_supervisor/decision", 10
        )
        self.create_subscription(
            VehicleLocalPosition, PREFIX + "/out/vehicle_local_position_v1", self.position, self.qos
        )
        self.create_subscription(
            VehicleStatus, PREFIX + "/out/vehicle_status_v1", self.vehicle_status, self.qos
        )
        self.create_subscription(String, "/uav/mapping/risk_route_status", self.route_status, 10)
        self.create_subscription(RosPath, "/uav/mapping/risk_route", self.path, 10)
        self.pos = None
        self.status = None
        self.frame = None
        self.pos_at = 0.0
        self.status_at = 0.0
        self.start = time.monotonic()
        self.last_map = 0.0
        self.last_command = 0.0
        self.phase = "outbound"
        self.index = 0
        self.warmup = 0
        self.recovery_state = ""
        self.route_cells = None
        self.handover_seen = False
        self.offboard_route_seen = False
        self.invalid_path = False
        self.virtual_violation = False
        self.finished = False
        self.success = False
        self.telemetry = (self.output / "fixture-telemetry.jsonl").open("w")
        self.create_timer(0.1, self.tick)

    def position(self, msg):
        if msg.xy_valid and msg.z_valid and all(
            math.isfinite(v) for v in (msg.x, msg.y, msg.z)
        ):
            self.pos = np.array([msg.x, msg.y, msg.z])
            self.pos_at = time.monotonic()
            if self.frame is None:
                self.frame = MapToNed(0.0, tuple(float(v) for v in self.pos))
                self.write_config()

    def vehicle_status(self, msg):
        self.status = msg
        self.status_at = time.monotonic()

    def write_config(self):
        params = dict(
            execute_sitl=True,
            alignment_confirmed=True,
            alignment_yaw_rad=0.0,
            alignment_origin_ned=list(self.frame.origin_ned),
            goal_confirmed=True,
            goal_cell=list(HOME),
            resolution_m=RESOLUTION,
            clearance_cells=1,
            waypoint_tolerance_m=0.15,
            capacity_wh=100.0,
            battery_health=1.0,
            reserve_soc=0.08,
            # PX4 SITL's 60 s simulated depletion can step by 0.0167 per update.
            # Assess at a conservative 4 percentage-point lower fraction.
            soc_lookahead_margin=0.04,
            additional_reserve_wh=0.2,
            safe_return_threshold=0.95,
            allow_configured_wind=True,
        )
        config = {"risk_route_sitl": {"ros__parameters": params}}
        pending = self.output / "fixture-route.tmp"
        pending.write_text(yaml.safe_dump(config))
        pending.rename(self.output / "fixture-route.yaml")

    def route_status(self, msg):
        data = json.loads(msg.data)
        self.recovery_state = data.get("state", "")
        if self.phase == "waiting" and self.recovery_state == "waiting_for_exclusive_handover":
            if data.get("ci_low") is not None and data["ci_low"] >= 0.95:
                self.handover_seen = True
        if self.phase == "return" and self.recovery_state == "sitl_tracking":
            self.offboard_route_seen = True
        if self.phase == "return" and data.get("fault_latched"):
            self.finish(False, "route executor latched fault during return: " + self.recovery_state)

    def path(self, msg):
        if not msg.poses:
            return
        if msg.header.frame_id != "slam_map":
            self.invalid_path = True
            return
        cells = tuple(
            cell_at((p.pose.position.x, p.pose.position.y, p.pose.position.z), RESOLUTION)
            for p in msg.poses
        )
        if (
            cells[0] != OUTBOUND or cells[-1] != HOME or len(cells) <= 9
            or any(p not in FREE for p in cells)
            or any(sum(abs(a - b) for a, b in zip(p, q)) != 1 for p, q in zip(cells, cells[1:]))
        ):
            self.invalid_path = True
            return
        self.route_cells = cells
        (self.output / "fixture-path.json").write_text(json.dumps(cells, indent=2) + "\n")

    def send_command(self, command, p1=0.0, p2=0.0):
        msg = VehicleCommand()
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        msg.command = command
        msg.param1, msg.param2 = float(p1), float(p2)
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        self.command.publish(msg)

    def send_target(self, target):
        stamp = int(self.get_clock().now().nanoseconds / 1000)
        heartbeat = OffboardControlMode()
        heartbeat.timestamp = stamp
        heartbeat.position = True
        msg = TrajectorySetpoint()
        msg.timestamp = stamp
        msg.position = self.frame.to_ned(center(target, RESOLUTION)).tolist()
        msg.velocity = [float("nan")] * 3
        msg.acceleration = [float("nan")] * 3
        msg.jerk = [float("nan")] * 3
        msg.yaw = 0.0
        msg.yawspeed = float("nan")
        self.heartbeat.publish(heartbeat)
        self.setpoint.publish(msg)

    def publish_map_and_trigger(self):
        header = Header()
        header.stamp = self.get_clock().now().to_msg()
        header.frame_id = "slam_map"
        self.map_pub.publish(point_cloud2.create_cloud_xyz32(
            header, [center(p, RESOLUTION).tolist() for p in sorted(FREE)]
        ))
        if self.phase != "outbound":
            decision = MissionSupervisorDecision()
            decision.header = header
            decision.action = "RETURN_HOME_DIRECT"
            decision.recovery_action = True
            decision.has_destination = True
            decision.destination_name = "home"
            decision.safe_return_threshold = 0.95
            decision.reason = "SYNTHETIC_FIXTURE_TRIGGER_NOT_RESEARCH_SUPERVISOR"
            self.decision_pub.publish(decision)

    def tick(self):
        now = time.monotonic()
        if self.finished:
            return
        if now - self.start > 240:
            self.finish(False, "fixture timeout")
            return
        if self.frame is None or self.status is None or self.pos is None:
            return
        if now - self.pos_at > 0.5 or now - self.status_at > 1.0:
            if self.warmup:
                self.finish(False, "PX4 feedback stale")
            return
        point = self.frame.to_map(self.pos)
        armed = self.status.arming_state == VehicleStatus.ARMING_STATE_ARMED
        offboard = self.status.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD
        self.telemetry.write(json.dumps(dict(
            elapsed_s=now - self.start, phase=self.phase, point_map_m=point.tolist(),
            armed=armed, nav_state=int(self.status.nav_state), route_state=self.recovery_state,
            preflight_pass=bool(self.status.pre_flight_checks_pass),
            gcs_lost=bool(self.status.gcs_connection_lost),
        )) + "\n")
        self.telemetry.flush()
        if now - self.last_map >= 0.5:
            self.publish_map_and_trigger()
            self.last_map = now
        if self.phase in {"outbound", "waiting"}:
            target = OUTBOUND_POINTS[self.index]
            self.send_target(target)
            self.warmup += 1
            if self.warmup >= 20 and now - self.last_command > 1.0 and not (armed and offboard):
                if not offboard:
                    self.send_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1, 6)
                if offboard and not armed and self.status.pre_flight_checks_pass:
                    self.send_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1)
                self.last_command = now
            if armed and offboard and np.linalg.norm(point - center(target, RESOLUTION)) < 0.12:
                if self.index < len(OUTBOUND_POINTS) - 1:
                    self.index += 1
                else:
                    self.phase = "waiting"
            if self.phase == "waiting" and self.handover_seen and self.route_cells:
                if self.invalid_path:
                    self.finish(False, "invalid reference path")
                    return
                self.destroy_publisher(self.setpoint)
                self.destroy_publisher(self.heartbeat)
                self.destroy_publisher(self.command)
                self.setpoint = self.heartbeat = self.command = None
                self.phase = "return"
        elif self.phase == "return":
            if cell_at(point, RESOLUTION) in VIRTUAL_BLOCKED:
                self.virtual_violation = True
                self.finish(False, "actual position entered virtual forbidden region")
                return
            if not (armed and offboard):
                self.finish(False, "offboard or arm state lost during route")
                return
            if (
                self.recovery_state == "sitl_arrived"
                and self.offboard_route_seen
                and np.linalg.norm(point - center(HOME, RESOLUTION)) < 0.2
            ):
                self.command = self.create_publisher(
                    VehicleCommand, PREFIX + "/in/vehicle_command", self.qos
                )
                self.phase = "landing"
                self.last_command = 0.0
        elif self.phase == "landing":
            if not armed:
                near_home = np.linalg.norm(point[:2] - center(HOME, RESOLUTION)[:2]) < 0.5
                self.finish(bool(near_home and abs(point[2]) < 0.5), "near-home disarm")
                return
            if now - self.last_command > 0.5:
                self.send_command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
                self.last_command = now

    def finish(self, success, reason):
        self.finished = True
        self.success = bool(success and self.route_cells and self.handover_seen
                            and self.offboard_route_seen and not self.virtual_violation
                            and not self.invalid_path)
        self.telemetry.flush()
        self.telemetry.close()
        (self.output / "fixture-result.json").write_text(json.dumps(dict(
            passed=self.success, reason=reason, handover_seen=self.handover_seen,
            offboard_route_seen=self.offboard_route_seen,
            virtual_violation=self.virtual_violation, invalid_path=self.invalid_path,
            route_cells=len(self.route_cells or ()),
            scope="PX4 Gazebo execution with synthetic known-free map and injected trigger; not SLAM-guided flight",
        ), indent=2) + "\n")


def main():
    rclpy.init()
    node = RouteFixture()
    try:
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.2)
        return 0 if node.success else 1
    finally:
        node.destroy_node()
        rclpy.shutdown()

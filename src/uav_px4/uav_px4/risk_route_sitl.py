"""Live map/energy return planner and opt-in, isolated PX4 SITL waypoint follower.

Default is a read-only shadow experiment. No arm or flight-mode commands.
This experimental bridge is not a validated flight-safety controller.
"""

from __future__ import annotations

import json
import math
import os
import time
from concurrent.futures import ThreadPoolExecutor
from itertools import product

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint, VehicleLocalPosition, VehicleStatus
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import String

from risk_rth.models.battery import BatteryModel
from risk_rth.models.energy import EnergyModel
from risk_rth.models.wind import WindModel
from risk_rth.planning.belief_envelope import belief_supported, conservative_belief
from risk_rth.planning.route_tracking import MapToNed, RouteTracker, cell_at, route_valid
from risk_rth.planning.voxel_reference import (
    VoxelMap,
    assess_fixed_route,
    compare_routes,
    select_route,
)
from uav_interfaces.msg import BatteryState, MissionSupervisorDecision, WindState
from uav_px4.qos import px4_qos_profile

PREFIX = "/uav_route_sitl/fmu"
RETURN_ACTIONS = {"RETURN_HOME_DIRECT", "RETURN_HOME_ENERGY_OPTIMAL", "REROUTE_AROUND_HEADWIND"}


class RiskRouteSITL(Node):
    def __init__(self):
        super().__init__("risk_route_sitl")
        defaults = {
            "execute_sitl": False,
            "alignment_confirmed": False,
            "alignment_yaw_rad": 0.0,
            "alignment_origin_ned": [0.0, 0.0, 0.0],
            "goal_confirmed": False,
            "goal_cell": [0, 0, 0],
            "resolution_m": 0.5,
            "clearance_cells": 1,
            "waypoint_tolerance_m": 0.15,
            "safe_return_threshold": 0.95,
            "capacity_wh": 100.0,
            "battery_health": 1.0,
            "reserve_soc": 0.08,
            "additional_reserve_wh": 1.0,
            "base_wh_per_m": 0.012,
            "vertical_wh_per_m": 0.06,
            "soc_lookahead_margin": 0.01,
            "samples": 512,
            "seed": 7,
            "allow_configured_wind": False,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        cfg = {name: self.get_parameter(name).value for name in defaults}
        self.cfg = cfg
        self.execute = bool(cfg["execute_sitl"])
        if self.execute and (
            os.environ.get("GITHUB_ACTIONS") != "true"
            or os.environ.get("PX4_UXRCE_DDS_NS") != "uav_route_sitl"
            or os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST"
        ):
            raise RuntimeError("Command mode requires dedicated isolated GitHub SITL environment")
        if not cfg["alignment_confirmed"] or not cfg["goal_confirmed"]:
            raise ValueError("Explicit independently validated map alignment and hover goal required")
        self.resolution = float(cfg["resolution_m"])
        self.clearance = int(cfg["clearance_cells"])
        self.threshold = float(cfg["safe_return_threshold"])
        self.goal = tuple(cfg["goal_cell"])
        if (
            not 0.1 <= self.resolution <= 1.0
            or not 1 <= self.clearance <= 3
            or len(self.goal) != 3
            or not 0 < self.threshold < 1
            or not 0.0 <= float(cfg["soc_lookahead_margin"]) <= 0.1
            or not 128 <= int(cfg["samples"]) <= 4096
            or not math.isfinite(float(cfg["additional_reserve_wh"]))
            or cfg["additional_reserve_wh"] < 0
            or not math.isfinite(float(cfg["vertical_wh_per_m"]))
            or cfg["vertical_wh_per_m"] <= 0
        ):
            raise ValueError("invalid navigation configuration")
        if self.execute and self.resolution < 0.5:
            raise ValueError("Experimental command mode requires at least 0.5 m voxels")
        self.frame = MapToNed(cfg["alignment_yaw_rad"], tuple(cfg["alignment_origin_ned"]))
        self.tracker = RouteTracker(self.resolution, cfg["waypoint_tolerance_m"])
        self.offsets = tuple(product(range(-self.clearance, self.clearance + 1), repeat=3))
        self.energy = EnergyModel(base_wh_per_m=cfg["base_wh_per_m"])
        self.pool = ThreadPoolExecutor(max_workers=1)
        self.job = None
        self.generation = 0
        self.approved = None
        self.inputs = {}
        self.free = frozenset()
        self.map_header = None
        self.reset_counter = None
        self.alignment_invalid = False
        self.triggered = False
        self.started_commands = False
        self.fault = False
        self.last_state = ""
        self.last_status_at = 0.0
        self.last_request = 0.0
        self.path_pub = self.create_publisher(Path, "/uav/mapping/risk_route", 1)
        self.status_pub = self.create_publisher(String, "/uav/mapping/risk_route_status", 10)
        self.create_subscription(PointCloud2, "/uav/mapping/known_free", self.receive_map, 1)
        qos = px4_qos_profile()
        self.create_subscription(
            VehicleLocalPosition, PREFIX + "/out/vehicle_local_position_v1", self.position, qos
        )
        self.create_subscription(
            VehicleStatus, PREFIX + "/out/vehicle_status_v1",
            lambda m: self.save("status", m), qos,
        )
        self.create_subscription(BatteryState, "/uav/battery", lambda m: self.save("battery", m), 10)
        self.create_subscription(WindState, "/uav/wind", lambda m: self.save("wind", m), 10)
        self.create_subscription(
            MissionSupervisorDecision, "/uav/mission_supervisor/decision",
            lambda m: self.save("decision", m), 10,
        )
        if self.execute:
            self.heartbeat = self.create_publisher(
                OffboardControlMode, PREFIX + "/in/offboard_control_mode", qos
            )
            self.setpoint = self.create_publisher(
                TrajectorySetpoint, PREFIX + "/in/trajectory_setpoint", qos
            )
        self.create_timer(0.1, self.tick)

    def save(self, name, msg):
        self.inputs[name] = (time.monotonic(), msg)

    def position(self, msg):
        counters = (int(msg.xy_reset_counter), int(msg.z_reset_counter))
        if self.reset_counter is not None and counters != self.reset_counter:
            self.alignment_invalid = True
        self.reset_counter = counters
        self.save("position", msg)

    def receive_map(self, msg):
        self.free = frozenset()
        self.map_header = None
        self.inputs.pop("map", None)
        if msg.header.frame_id != "slam_map" or msg.width * msg.height > 250000:
            return
        try:
            values = point_cloud2.read_points_numpy(
                msg, field_names=("x", "y", "z"), skip_nans=True
            )
            values = np.asarray(values, dtype=float).reshape(-1, 3) / self.resolution
            indices = np.floor(values)
            if not np.all(np.isfinite(values)) or np.any(np.abs(values - indices - 0.5) > 0.01):
                return
            self.free = frozenset(tuple(map(int, row)) for row in indices)
        except (ValueError, AssertionError, TypeError):
            return
        self.map_header = msg.header
        self.save("map", msg.header)

    def status(self, reason):
        if reason == self.last_state and time.monotonic() - self.last_status_at < 1.0:
            return
        self.last_state = reason
        self.last_status_at = time.monotonic()
        out = String()
        out.data = json.dumps({
            "state": reason, "execution_enabled": self.execute,
            "fault_latched": self.fault,
            "p_safe": self.approved[2].risk.p_safe if self.approved else None,
            "ci_low": self.approved[2].risk.ci_low if self.approved else None,
            "route_cells": len(self.tracker.route),
            "assessed_soc_floor": self.approved[1][0] if self.approved else None,
            "soc_lookahead_margin": self.cfg["soc_lookahead_margin"],
            "scope": "experimental SITL route; energy probability is model-conditional",
        })
        self.status_pub.publish(out)

    def publish_path(self, route=()):
        msg = Path()
        if self.map_header is not None:
            msg.header = self.map_header
        else:
            msg.header.frame_id = "slam_map"
        for p in route:
            pose = PoseStamped()
            pose.header = msg.header
            pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = [
                (i + 0.5) * self.resolution for i in p
            ]
            pose.pose.orientation.w = 1.0
            msg.poses.append(pose)
        self.path_pub.publish(msg)

    def invalidate(self, reason):
        if self.started_commands:
            self.fault = True
        if self.tracker.route or self.approved is not None:
            self.generation += 1
            self.tracker.reset()
            self.approved = None
            self.publish_path()
        self.status(reason)

    def cleared_route_cells(self, route):
        return {
            p for p in route if all(
                tuple(a + b for a, b in zip(p, offset)) in self.free for offset in self.offsets
            )
        }

    def snapshot(self):
        now = time.monotonic()
        limits = {"position": 0.5, "status": 1.0, "battery": 3.0, "wind": 3.0,
                  "decision": 3.0, "map": 3.0}
        if self.alignment_invalid or any(
            key not in self.inputs or now - self.inputs[key][0] > limit
            for key, limit in limits.items()
        ):
            return None
        pos, status, battery, wind, decision = (
            self.inputs[key][1] for key in ("position", "status", "battery", "wind", "decision")
        )
        if not pos.xy_valid or not pos.z_valid or not self.free:
            return None
        if decision.recovery_action:
            if decision.action not in RETURN_ACTIONS or not decision.has_destination:
                self.triggered = False
                return None
            if decision.destination_name != "home":
                self.triggered = False
                return None
            self.triggered = True
        if not self.triggered:
            return None
        if battery.source != "px4_battery_status" or not wind.vector_valid or (
            wind.source not in {"px4_ekf2_wind", "configured_fallback"}
            or (wind.source == "configured_fallback" and not self.cfg["allow_configured_wind"])
        ):
            return None
        values = (pos.x, pos.y, pos.z, battery.soc, battery.soc_uncertainty,
                  wind.north_mps, wind.east_mps, wind.std_mps)
        if not all(math.isfinite(v) for v in values):
            return None
        if not 0 <= battery.soc <= 1 or battery.soc_uncertainty < 0 or wind.std_mps < 0:
            return None
        point = self.frame.to_map((pos.x, pos.y, pos.z))
        ne = self.frame.wind_to_map_ne(wind.north_mps, wind.east_mps)
        belief = (battery.soc, battery.soc_uncertainty, ne[0], ne[1], wind.std_mps)
        return now, point, status, belief

    def calculate(self, free, start, remaining, belief, stamp, generation):
        if remaining:
            cleared = frozenset(
                p for p in remaining if all(
                    tuple(a + b for a, b in zip(p, offset)) in free for offset in self.offsets
                )
            )
            grid = VoxelMap(cleared, self.resolution)
        else:
            grid = VoxelMap(free, self.resolution).with_clearance(self.clearance)
        soc, uncertainty, north, east, wind_std = belief
        args = dict(
            soc=soc,
            battery=BatteryModel(
                capacity_wh=self.cfg["capacity_wh"], soc_noise_std=uncertainty,
                health=self.cfg["battery_health"], reserve_soc=self.cfg["reserve_soc"],
            ),
            wind=WindModel(mean_xy_mps=(north, east), std_mps=wind_std),
            energy=self.energy, vertical_wh_per_m=self.cfg["vertical_wh_per_m"],
            seed=self.cfg["seed"], samples=self.cfg["samples"],
            extra_reserve_wh=self.cfg["additional_reserve_wh"],
        )
        if remaining:
            candidate = assess_fixed_route(grid, remaining, **args) if route_valid(
                remaining, grid.free
            ) else None
            if candidate is not None and candidate.risk.ci_low < self.threshold:
                candidate = None
        else:
            candidate = select_route(compare_routes(grid, start, self.goal, **args), self.threshold)
        return generation, stamp, belief, remaining, candidate

    def tick(self):
        if self.fault:
            return
        snap = self.snapshot()
        if snap is None:
            self.invalidate("waiting_for_fresh_aligned_map_and_home_recovery")
            return
        now, point, status, belief = snap
        if self.job is not None and self.job.done():
            try:
                generation, stamp, sampled_belief, remaining, candidate = self.job.result()
            except Exception as exc:
                self.job = None
                self.get_logger().error(f"Route assessment failed: {exc}")
                self.invalidate("assessment_error")
                return
            self.job = None
            if generation == self.generation and now - stamp <= 5.0 and belief_supported(
                sampled_belief, belief
            ):
                if candidate is None:
                    self.invalidate("no_energy_feasible_known_free_route")
                    return
                if not remaining:
                    try:
                        self.tracker.load(
                            candidate.voxels, point, self.cleared_route_cells(candidate.voxels)
                        )
                    except ValueError:
                        self.invalidate("route_anchor_or_map_changed")
                        return
                    self.publish_path(candidate.voxels)
                self.approved = (stamp, sampled_belief, candidate)
        if self.approved is not None:
            age = now - self.approved[0]
            close = belief_supported(self.approved[1], belief)
            if age > 5.0 or not close:
                self.get_logger().error(
                    f"Risk assessment invalidated: age_s={age:.3f}, "
                    f"belief_supported={close}, assessed_floor={self.approved[1]}, "
                    f"current={belief}, assessment_pending={self.job is not None}"
                )
                self.invalidate("risk_assessment_expired")
                return
        if self.job is None and now - self.last_request >= 1.0:
            self.last_request = now
            self.job = self.pool.submit(
                self.calculate, self.free, cell_at(point, self.resolution),
                self.tracker.remaining(),
                conservative_belief(belief, float(self.cfg["soc_lookahead_margin"])),
                now, self.generation,
            )
        if not self.tracker.route or self.approved is None:
            self.status("planning")
            return
        step = self.tracker.step(point, self.cleared_route_cells(self.tracker.remaining()))
        if step.target is None:
            self.invalidate(step.state)
            return
        if not self.execute:
            self.status("shadow_" + step.state)
            return
        if (
            status.arming_state != VehicleStatus.ARMING_STATE_ARMED
            or status.nav_state != VehicleStatus.NAVIGATION_STATE_OFFBOARD
        ):
            self.invalidate("requires_existing_armed_offboard_sitl_handover")
            return
        if (
            self.count_publishers(PREFIX + "/in/trajectory_setpoint") != 1
            or self.count_publishers(PREFIX + "/in/offboard_control_mode") != 1
            or self.count_publishers(PREFIX + "/in/vehicle_command") != 0
        ):
            if self.started_commands:
                self.invalidate("competing_command_authority")
            else:
                self.status("waiting_for_exclusive_handover")
            return
        stamp_us = int(self.get_clock().now().nanoseconds / 1000)
        heartbeat = OffboardControlMode()
        heartbeat.timestamp = stamp_us
        heartbeat.position = True
        msg = TrajectorySetpoint()
        msg.timestamp = stamp_us
        msg.position = self.frame.to_ned(step.target).tolist()
        msg.velocity = [float("nan")] * 3
        msg.acceleration = [float("nan")] * 3
        msg.jerk = [float("nan")] * 3
        msg.yaw = float("nan")
        msg.yawspeed = float("nan")
        self.heartbeat.publish(heartbeat)
        self.setpoint.publish(msg)
        self.started_commands = True
        self.status("sitl_" + step.state)

    def destroy_node(self):
        self.pool.shutdown(wait=False, cancel_futures=True)
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = RiskRouteSITL()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()

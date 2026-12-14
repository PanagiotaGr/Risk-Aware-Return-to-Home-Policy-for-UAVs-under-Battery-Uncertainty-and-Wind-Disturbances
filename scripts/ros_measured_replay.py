"""Replay one pinned physical UAV log into isolated, read-only ROS 2 topics."""

import argparse
import json
import math
import statistics
import time
from pathlib import Path

from scripts.evaluate_amovfly_battery_indicator import REF, read_pinned

SOURCE_PATH = "FAVS/FAVS/UavG_P200A40VarS6_2.csv"
SOURCE_SHA = "dcff219f79b2d3f8968bbbacc277b9d4ac148a6f"
TOPIC = "/uav/measured_replay/sample"
PATH_TOPIC = "/uav/measured_replay/recorded_path"
FIELDS = (
    "time",
    "battery_voltage",
    "battery_current",
    "battery_remain",
    "wind_speed",
    "wind_angle",
    "gps_x",
    "gps_y",
    "gps_z",
)
FRAME = "amovfly_logged_local"


def samples_from_rows(rows):
    """Preserve the logged values; select the existing documented altitude segment."""
    records = [tuple(float(row[key]) for key in FIELDS) for row in rows]
    if len(records) < 2 or any(not all(map(math.isfinite, row)) for row in records):
        raise ValueError("Missing or nonfinite measurements")
    if any(b[0] <= a[0] for a, b in zip(records, records[1:])):
        raise ValueError("Nonincreasing timestamps")
    ground = statistics.median(row[-1] for row in records if row[0] <= records[0][0] + 5)
    eligible = [i for i, row in enumerate(records) if row[-1] - ground >= 5]
    if len(eligible) < 2:
        raise ValueError("No eligible altitude segment")
    selected = records[eligible[0] : eligible[-1] + 1]
    result = []
    energy = 0.0
    for i, row in enumerate(selected):
        t, voltage, current, indicator, speed, angle, x, y, z = row
        if voltage <= 0 or current < 0 or not 0 <= indicator <= 1 or speed < 0:
            raise ValueError("Invalid measured sample")
        if i:
            prev = selected[i - 1]
            dt = t - prev[0]
            if not 0 < dt <= 2:
                raise ValueError("Invalid timestamp gap")
            energy += dt * (prev[1] * prev[2] + voltage * current) / 7200
        result.append(
            dict(
                index=i,
                source_time_s=t,
                elapsed_s=t - selected[0][0],
                voltage_v=voltage,
                current_a=current,
                logged_battery_indicator=indicator,
                relative_airflow_mps=speed,
                relative_airflow_angle_deg=angle,
                logged_position_m=[x, y, z],
                integrated_energy_wh=energy,
                source_blob=SOURCE_SHA,
            )
        )
    return result


def summary(samples):
    return dict(
        source_revision=REF,
        source_path=SOURCE_PATH,
        source_blob=SOURCE_SHA,
        samples=len(samples),
        duration_s=samples[-1]["elapsed_s"],
        energy_wh=samples[-1]["integrated_energy_wh"],
        relative_airflow_max_mps=max(row["relative_airflow_mps"] for row in samples),
        scope="Recorded physical flight replay; not live flight or Gazebo control.",
        battery_indicator="Logged fraction; not independently calibrated SoC.",
        airflow="Sensor-relative airflow; not an ambient NED wind vector.",
        frame="Logged local position axes; not aligned to PX4 or SLAM.",
    )


def publish(node, samples, rate):
    import rclpy
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Path as RosPath
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from std_msgs.msg import String

    pub = node.create_publisher(String, TOPIC, 100)
    path_pub = node.create_publisher(
        RosPath, PATH_TOPIC, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    )
    deadline = time.monotonic() + 30
    while pub.get_subscription_count() == 0:
        if time.monotonic() > deadline:
            raise TimeoutError("No independent measured-replay subscriber")
        rclpy.spin_once(node, timeout_sec=0.1)
    start = time.monotonic()
    path = RosPath()
    path.header.frame_id = FRAME
    for row in samples:
        due = start + row["elapsed_s"] / rate
        while time.monotonic() < due:
            rclpy.spin_once(node, timeout_sec=min(0.01, max(0.0, due - time.monotonic())))
        msg = String(data=json.dumps(row, allow_nan=False, sort_keys=True))
        pub.publish(msg)
        pose = PoseStamped()
        pose.header.frame_id = FRAME
        pose.header.stamp = node.get_clock().now().to_msg()
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = row[
            "logged_position_m"
        ]
        pose.pose.orientation.w = 1.0  # Position-only trace, not attitude.
        path.poses.append(pose)
        if row["index"] % 25 == 0 or row["index"] == len(samples) - 1:
            path.header.stamp = pose.header.stamp
            path_pub.publish(path)
        rclpy.spin_once(node, timeout_sec=0.0)
    # Reliable DDS delivery must complete before the publisher exits.
    from rclpy.duration import Duration

    if not pub.wait_for_all_acked(Duration(seconds=10)):
        raise TimeoutError("Measured sample acknowledgements did not complete")


def verify(node, samples, rate, output):
    import rclpy
    from std_msgs.msg import String

    received = 0
    error = None

    def callback(msg):
        nonlocal received, error
        if error is not None:
            return
        if received >= len(samples) or json.loads(msg.data) != samples[received]:
            error = f"Sample mismatch, duplicate or loss at index {received}"
            return
        received += 1

    subscription = node.create_subscription(String, TOPIC, callback, 100)
    deadline = time.monotonic() + 45 + samples[-1]["elapsed_s"] / rate
    while received < len(samples) and error is None and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_subscription(subscription)
    report = summary(samples)
    report.update(
        received=received,
        playback_rate=rate,
        passed=error is None and received == len(samples),
        error=error,
        transport="Independent ROS 2 publisher/subscriber; exact ordered JSON comparison.",
    )
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(report, indent=2) + "\n")
    if not report["passed"]:
        raise RuntimeError("Measured replay verification failed")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=("summary", "publish", "verify"))
    parser.add_argument("--data-dir", type=Path, default=Path("data/raw/amovfly_replay"))
    parser.add_argument("--download", action="store_true")
    parser.add_argument("--rate", type=float, default=1.0)
    parser.add_argument("--output", type=Path, default=Path("results/measured_ros2/report.json"))
    args = parser.parse_args()
    if not math.isfinite(args.rate) or not 0 < args.rate <= 20:
        raise ValueError("Replay rate must be in (0, 20]")
    samples = samples_from_rows(
        read_pinned(args.data_dir, SOURCE_PATH, SOURCE_SHA, args.download)
    )
    if args.mode == "summary":
        print(json.dumps(summary(samples), indent=2))
        return

    import rclpy

    rclpy.init()
    node = rclpy.create_node("measured_replay_" + args.mode)
    try:
        if args.mode == "publish":
            publish(node, samples, args.rate)
        else:
            verify(node, samples, args.rate, args.output)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

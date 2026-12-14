"""Publish a reviewed flight/SLAM capture as an inline README GIF, not a mock demo."""

from __future__ import annotations

import argparse
import hashlib
import json
import shutil
from pathlib import Path

START = "<!-- ROS2_MEDIA_START -->"
END = "<!-- ROS2_MEDIA_END -->"
GIF_LIMIT = 10 * 1024 * 1024
MP4_LIMIT = 90 * 1024 * 1024


def digest(path: Path) -> str:
    result = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            result.update(chunk)
    return result.hexdigest()


def publish(root: Path, capture: Path, *, reviewed: bool) -> None:
    """Copy only verified flight media after explicit human visual review."""
    if not reviewed:
        raise ValueError("Visual review is required")
    report = json.loads((capture / "media-manifest.json").read_text())
    if report.get("mode") != "flight":
        raise ValueError("Laboratory fixture cannot be published as flight")
    status = (capture / "evidence/status.txt").read_text().splitlines()
    if not {"flight=0", "perception=0"}.issubset(status):
        raise ValueError("Both runtime probes must pass")
    probe = json.loads((capture / "evidence/perception.json").read_text())
    if probe.get("passed") is not True or probe.get("max_cloud_points", 0) < 100:
        raise ValueError("Missing observed SLAM evidence")
    if not any(
        p.stat().st_size > 0 for p in (capture / "evidence/flight").rglob("telemetry.jsonl")
    ):
        raise ValueError("Missing flight telemetry")
    capture_status = (capture / "capture-status.txt").read_text().splitlines()
    if not {"experiment_exit=0", "capture_early=0"}.issubset(capture_status):
        raise ValueError("Incomplete capture")
    seconds = next(
        (int(v.split("=", 1)[1]) for v in capture_status if v.startswith("both_windows_seconds=")),
        0,
    )
    if seconds < 5:
        raise ValueError("No sustained two-window recording")
    revision = report.get("source_revision", "")
    if len(revision) != 40 or any(c not in "0123456789abcdef" for c in revision):
        raise ValueError("Missing source Git revision")
    if (capture / "revision.txt").read_text().strip() != revision:
        raise ValueError("Source revision mismatch")
    for name, limit in (("preview.gif", GIF_LIMIT), ("candidate.mp4", MP4_LIMIT)):
        path = capture / name
        if not 0 < path.stat().st_size <= limit or digest(path) != report["sha256"][name]:
            raise ValueError(f"Invalid media size or SHA256: {name}")
    if (capture / "preview.gif").read_bytes()[:6] not in (b"GIF87a", b"GIF89a"):
        raise ValueError("Not a GIF")
    with (capture / "candidate.mp4").open("rb") as stream:
        if stream.read(8)[4:] != b"ftyp":
            raise ValueError("Not an MP4")
    readme = root / "README.md"
    content = readme.read_text()
    if (
        content.count(START) != 1
        or content.count(END) != 1
        or content.index(START) > content.index(END)
    ):
        raise ValueError("README media markers missing or ambiguous")
    assets = root / "assets/readme"
    assets.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(capture / "preview.gif", assets / "ros2_slam_flight.gif")
    shutil.copyfile(capture / "candidate.mp4", assets / "ros2_slam_flight.mp4")
    shutil.copyfile(capture / "media-manifest.json", assets / "ros2_slam_flight_manifest.json")
    block = (
        f"{START}\n"
        "![Actual Gazebo and RViz2 recording](assets/readme/ros2_slam_flight.gif)\n\n"
        "[Full MP4 recording](assets/readme/ros2_slam_flight.mp4) · "
        "[Media provenance](assets/readme/ros2_slam_flight_manifest.json)\n\n"
        "Camera-equipped PX4 native RTL with concurrent SLAM observation; "
        "not evidence of SLAM-guided flight or localization accuracy. "
        f"Recorded from revision `{revision}`.\n"
        f"{END}"
    )
    readme.write_text(
        content[: content.index(START)] + block + content[content.index(END) + len(END) :]
    )


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--capture", required=True, type=Path)
    parser.add_argument("--root", type=Path, default=Path.cwd())
    parser.add_argument("--reviewed", action="store_true")
    args = parser.parse_args()
    publish(args.root, args.capture, reviewed=args.reviewed)


if __name__ == "__main__":
    main()

"""Prepare an idealized registered RGB-D camera in an isolated PX4 SITL checkout."""

import argparse
import hashlib
import json
import os
import random
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

MODELS_REVISION = "b6127f4ec20de867e215fb5f78ae88b80f371909"
CAMERA_BLOB = "15a418c913ed2fd4c58ce01df28e345c7e4884b4"
WORLD_BLOB = "584b51f228e7be9582b54c41dfe9da5ced941ec5"
TOPIC = "/uav/rgbd_registered"
WORLD_NAME = "registered_rgbd_lab"

SENSOR_XML = """<sensor name="registered_rgbd" type="rgbd_camera">
  <pose>0.08 -0.03 0.01878 0 0.9 0</pose>
  <always_on>true</always_on>
  <update_rate>15</update_rate>
  <topic>/uav/rgbd_registered</topic>
  <camera>
    <horizontal_fov>1.2</horizontal_fov>
    <image><width>640</width><height>480</height><format>R8G8B8</format></image>
    <clip><near>0.05</near><far>35</far></clip>
    <depth_camera><clip><near>0.05</near><far>35</far></clip></depth_camera>
    <camera_info_topic>/uav/rgbd_registered/camera_info</camera_info_topic>
  </camera>
</sensor>"""


def git_blob(data: bytes) -> str:
    return hashlib.sha1(f"blob {len(data)}\0".encode() + data).hexdigest()


def replace_camera(root: ET.Element) -> ET.Element:
    link = root.find("./model/link[@name='camera_link']")
    if link is None:
        raise ValueError("Expected OakD-Lite camera_link")
    sensors = link.findall("sensor")
    actual = {(sensor.attrib["name"], sensor.attrib["type"]) for sensor in sensors}
    if actual != {("IMX214", "camera"), ("StereoOV7251", "depth_camera")}:
        raise ValueError("Unexpected upstream camera geometry")
    for sensor in sensors:
        link.remove(sensor)
    link.append(ET.fromstring(SENSOR_XML))
    return root


def feature_layout() -> list[tuple[float, float, float]]:
    """Visual-only landmarks along the synthetic northbound inspection corridor."""
    return (
        [(x * 1.8, y * 1.8, 1.25) for x in range(-9, 10) for y in range(-10, 95)]
        + [(x * 0.045, y * 0.045, 0.034) for x in range(-13, 14) for y in range(-13, 14)]
        + [(x * 0.35, y * 0.35, 0.23) for x in range(-11, 12) for y in range(-11, 12)]
        + [(x * 2.4, y * 2.4, 1.55) for x in range(-7, 8) for y in range(71, 211)]
    )


def add_ground_features(root: ET.Element) -> ET.Element:
    world = root.find("./world[@name='default']")
    if world is None:
        raise ValueError("Expected pinned PX4 default world")
    world.set("name", WORLD_NAME)
    gui_path = Path(__file__).resolve().parents[2] / "sim/gui/flight_demo.gui.xml"
    world.append(ET.fromstring(gui_path.read_text()))
    site_path = gui_path.parents[1] / "worlds/inspection_demo.visuals.xml"
    world.append(ET.parse(site_path).getroot())
    ground = world.find("./model[@name='ground_plane']/link/visual")
    if ground is not None:
        ground.find("geometry/plane/size").text = "1000 1000"
        ground.find("material/ambient").text = "0.29 0.38 0.28 1"
        ground.find("material/diffuse").text = "0.38 0.47 0.33 1"
        ground.find("material/specular").text = "0.04 0.04 0.04 1"
    scene = world.find("scene")
    if scene is not None:
        scene.find("ambient").text = "0.57 0.59 0.63 1"
        scene.find("background").text = "0.63 0.76 0.88 1"
    model = ET.SubElement(world, "model", name="visual_calibration_pattern")
    ET.SubElement(model, "static").text = "true"
    link = ET.SubElement(model, "link", name="pattern")
    rng = random.Random(42)
    # Ground-only landmarks: no collision geometry or simulated flight barriers.
    for index, (x, y, scale) in enumerate(feature_layout()):
        visual = ET.SubElement(link, "visual", name=f"feature_{index}")
        z = 0.005 if scale > 1 else (0.034 if scale > 0.1 else 0.031)
        yaw = rng.uniform(-0.3, 0.3)
        ET.SubElement(visual, "pose").text = f"{x} {y} {z} 0 0 {yaw}"
        geometry = ET.SubElement(visual, "geometry")
        box = ET.SubElement(geometry, "box")
        width = scale * rng.uniform(0.55, 1.0)
        length = scale * rng.uniform(0.55, 1.0)
        ET.SubElement(box, "size").text = f"{width} {length} 0.004"
        material = ET.SubElement(visual, "material")
        color = rng.choice(("0.09 0.11 0.12 1", "0.28 0.31 0.33 1", "0.73 0.75 0.70 1"))
        if scale < 1:
            color = rng.choice(("0.025 0.025 0.025 1", "0.95 0.95 0.95 1"))
        ET.SubElement(material, "ambient").text = color
        ET.SubElement(material, "diffuse").text = color
    return root


def prepare(px4: Path, output: Path) -> None:
    models = px4 / "Tools/simulation/gz"
    revision = subprocess.check_output(
        ["git", "-C", str(models), "rev-parse", "HEAD"], text=True
    ).strip()
    if revision != MODELS_REVISION:
        raise ValueError("Unrecognized upstream Gazebo model revision")
    camera = models / "models/OakD-Lite/model.sdf"
    original_world = models / "worlds/default.sdf"
    world = models / f"worlds/{WORLD_NAME}.sdf"
    camera_bytes, world_bytes = camera.read_bytes(), original_world.read_bytes()
    if git_blob(camera_bytes) != CAMERA_BLOB or git_blob(world_bytes) != WORLD_BLOB:
        raise ValueError("Upstream sensor/world source differs from the reviewed blobs")
    if world.exists():
        raise ValueError("Use a fresh disposable PX4 checkout")
    patched = replace_camera(ET.fromstring(camera_bytes))
    textured = add_ground_features(ET.fromstring(world_bytes))
    output.mkdir(parents=True, exist_ok=True)
    (output / "original-camera.sdf").write_bytes(camera_bytes)
    ET.ElementTree(patched).write(camera, encoding="utf-8", xml_declaration=True)
    ET.ElementTree(textured).write(world, encoding="utf-8", xml_declaration=True)
    report = {
        "scope": "ideal registered RGB-D sensor in simulation only",
        "upstream_models_revision": revision,
        "original_camera_git_blob": CAMERA_BLOB,
        "original_world_git_blob": WORLD_BLOB,
        "camera_sha256": hashlib.sha256(camera.read_bytes()).hexdigest(),
        "world_sha256": hashlib.sha256(world.read_bytes()).hexdigest(),
        "rgb": TOPIC + "/image",
        "depth": TOPIC + "/depth_image",
        "camera_info": TOPIC + "/camera_info",
        "world": WORLD_NAME,
        "width": 640,
        "height": 480,
        "horizontal_fov_rad": 1.2,
        "visual_feature_count": len(feature_layout()),
        "visual_corridor_north_max_m": max(y for _, y, _ in feature_layout()),
        "presentation": "Synthetic inspection site, visual-only buildings and landscaping",
        "limitations": "Idealized downward-facing geometry; visual-only site, not obstacle tests.",
    }
    (output / "registered-camera.json").write_text(json.dumps(report, indent=2) + "\n")
    (output / "camera.sdf").write_bytes(camera.read_bytes())
    (output / "world.sdf").write_bytes(world.read_bytes())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--px4-dir", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    # The patch intentionally modifies only a disposable PX4 checkout. CI is
    # the default execution path, while local users may opt in explicitly.
    local_opt_in = os.environ.get("ALLOW_DISPOSABLE_PX4_MODIFICATION") == "true"
    if os.environ.get("GITHUB_ACTIONS") != "true" and not local_opt_in:
        raise RuntimeError(
            "Pass ALLOW_DISPOSABLE_PX4_MODIFICATION=true for an explicit local "
            "run against a disposable PX4 checkout"
        )
    if args.px4_dir.resolve() == Path.cwd().resolve():
        raise RuntimeError("Refusing to modify the repository checkout as PX4_DIR")
    prepare(args.px4_dir, args.output)


if __name__ == "__main__":
    main()

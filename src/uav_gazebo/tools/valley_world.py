"""Compose the Gazebo world: generated valley, PX4's x500, battery and wind, film camera."""

from __future__ import annotations

import argparse
from pathlib import Path

from generate_valley import ensure, scene_sdf

SYSTEMS = (
    ("physics", "Physics"), ("user-commands", "UserCommands"),
    ("scene-broadcaster", "SceneBroadcaster"), ("contact", "Contact"), ("imu", "Imu"),
    ("air-pressure", "AirPressure"), ("navsat", "NavSat"), ("magnetometer", "Magnetometer"),
)


def film_camera(width: int, height: int, rate: float) -> str:
    return f"""
    <model name="film_camera"><static>true</static><pose>7 -8 1.6 0 0 2.4</pose>
      <link name="l"><sensor name="camera" type="camera">
        <always_on>true</always_on><update_rate>{rate}</update_rate><topic>/film_camera</topic>
        <camera><horizontal_fov>1.15</horizontal_fov>
          <image><width>{width}</width><height>{height}</height><format>R8G8B8</format><anti_aliasing>2</anti_aliasing></image>
          <clip><near>0.1</near><far>4000</far></clip></camera>
      </sensor></link>
      <plugin filename="follow_camera_system" name="uav_gazebo::FollowCameraSystem"><target>x500_0</target></plugin>
    </model>"""


def world_sdf(scene: Path, capacity_wh=16.0, health=1.0, initial_soc=1.0, rtf=1.0,
              camera=False, size=(1280, 720), camera_rate=10.0) -> str:
    """Return the complete world as SDF text."""
    systems = "".join(
        f'<plugin filename="gz-sim-{name}-system" name="gz::sim::systems::{kind}"/>' for name, kind in SYSTEMS)
    if camera:
        systems += ('<plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">'
                    "<render_engine>ogre2</render_engine></plugin>")
    rotors = "".join(f"<rotor_joint>rotor_{k}_joint</rotor_joint>" for k in range(4))
    return f"""<?xml version="1.0"?>
<sdf version="1.9"><world name="valley">
  <physics name="p" type="ode"><max_step_size>0.004</max_step_size><real_time_factor>{rtf}</real_time_factor></physics>
  {systems}
  <gravity>0 0 -9.8</gravity><magnetic_field>6e-06 2.3e-05 -4.2e-05</magnetic_field><atmosphere type="adiabatic"/>
  <spherical_coordinates><surface_model>EARTH_WGS84</surface_model><world_frame_orientation>ENU</world_frame_orientation>
    <latitude_deg>47.397971057728974</latitude_deg><longitude_deg>8.546163739800146</longitude_deg><elevation>0</elevation></spherical_coordinates>
  <scene><ambient>0.52 0.57 0.66 1</ambient><background>0.74 0.82 0.88 1</background><shadows>true</shadows><grid>false</grid></scene>
  <light type="directional" name="sun"><cast_shadows>true</cast_shadows><pose>0 0 300 0 0 0</pose>
    <diffuse>1.0 0.94 0.83 1</diffuse><specular>0.35 0.33 0.3 1</specular><intensity>1.35</intensity>
    <direction>-0.50 0.42 -0.76</direction></light>
  {scene_sdf(scene)}
  <include><uri>model://x500</uri><name>x500_0</name><pose>0 0 0.27 0 0 1.5707963</pose>
    <plugin filename="uav_plant_system" name="uav_gazebo::UavPlantSystem">
      <link_name>base_link</link_name>{rotors}
      <torque_coefficient>1.3677728e-7</torque_coefficient><rotor_velocity_slowdown>10</rotor_velocity_slowdown>
      <capacity_wh>{capacity_wh}</capacity_wh><health>{health}</health><initial_soc>{initial_soc}</initial_soc>
      <efficiency>0.85</efficiency><avionics_w>10</avionics_w><drag_coefficient>0.03</drag_coefficient>
    </plugin></include>
  {film_camera(*size, camera_rate) if camera else ""}
</world></sdf>
"""


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--scene", type=Path, required=True)
    parser.add_argument("--camera", action="store_true")
    options = parser.parse_args()
    options.output.write_text(world_sdf(ensure(options.scene.resolve()), camera=options.camera))

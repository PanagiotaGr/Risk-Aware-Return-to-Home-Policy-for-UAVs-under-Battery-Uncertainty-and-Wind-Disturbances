# ROS 2-native closed-loop simulation

The `rth_simulation.launch.py` path is a controlled ROS 2 simulation that uses
the same topic contract as the PX4 adapter. It is intended for integration
testing, RViz2 visualization and deterministic demonstrations before running
PX4/Gazebo SITL.

## Runtime graph

```text
uav_sim  --/uav/state,/uav/battery,/uav/wind-->  uav_planner
   ^                                                   |
   +---------/uav/mission_supervisor/decision----------+
   |
   +--/uav/sim/odometry,/uav/sim/trail--> RViz2/navigation_view
```

`uav_sim` implements a takeoff → mission → recovery → landing state machine.
The supervisor decision is authoritative; `RTHDecision` remains subscribed only
for compatibility with older launch files. A recovery decision with a
destination is executed as a simulated divert, while a direct home decision is
executed as RTH.

## Run

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 launch uav_bringup rth_simulation.launch.py rviz:=true
```

The default configuration is `src/uav_bringup/config/ros2_simulation.yaml`.
Override it with `config:=...` to test different battery, wind, threshold and
mission settings.

## Boundary

The simulator uses ROS 2 nodes, timers, messages, topics, parameters, and RViz2
visualization exactly as an integration environment. The dynamics and battery
coefficients remain controlled research values. This does not claim calibrated
PX4, Gazebo or real-aircraft physics.

# Native Gazebo + ROS 2 simulation

A closed-loop return-to-home simulation in Gazebo Harmonic and ROS 2 Jazzy. It does not
need PX4. Gazebo simulates the rotors, the airframe, the wind drag and the battery; the
repository's `RiskAwareMissionSupervisor` decides when to turn back.

Everything here is simulation. The vehicle is generic, not an identified aircraft.

## Install

**Any Linux, without root (the tested path):**

```bash
micromamba create -f scripts/gazebo/environment.yml
micromamba activate uav-rth
```

**Ubuntu 24.04 with apt (not tested by the author of this integration):**

```bash
sudo apt install ros-jazzy-desktop ros-jazzy-ros-gz ros-jazzy-xacro python3-colcon-common-extensions
source /opt/ros/jazzy/setup.bash
```

## Build and fly

```bash
scripts/gazebo/build.sh                # RUN_TESTS=true also runs the ROS tests
source install/setup.bash
ros2 launch uav_gazebo rth.launch.py scenario:=headwind_return gui:=true rviz:=true
```

Each flight writes `flight.csv`, `decisions.jsonl` and `summary.json` to
`results/gazebo/<scenario>/<policy>_seed<n>/`, and the launch ends when the UAV has landed.

| Argument | Default | Meaning |
|---|---|---|
| `scenario` | `headwind_return` | Name in `src/uav_gazebo/config/scenarios`, or a YAML path |
| `policy` | `risk_aware` | `risk_aware`, `fixed_battery`, `distance`, `deterministic_energy`, `rl` |
| `seed` | `7` | Wind, gauge noise and Monte Carlo seed |
| `gui`, `rviz` | `false` | Open the Gazebo or RViz2 window |
| `lidar`, `camera` | `false` | Render the lidar or the chase camera |
| `rtf` | `1.0` | Target real-time factor |
| `auto_start` | `true` | If false, call the `/uav/mission/start` service |

Take over during a flight:

```bash
ros2 service call /uav/mission/return_home std_srvs/srv/Trigger
ros2 service call /uav/mission/land_now std_srvs/srv/Trigger
```

![RViz2 during an `alternate_site` flight, diverting to the orange landing site](../assets/readme/gazebo_rth_rviz.png)

## Architecture

```mermaid
flowchart LR
    W[wind_field] -->|wind_truth| G[Gazebo: rotors, drag, battery]
    G -->|odom| M[mission_manager]
    G -->|battery_raw| E[battery_estimator]
    W -->|noisy wind estimate| P[uav_planner / baseline / RL]
    E -->|SoC mean and std| P
    M -->|state| P
    P -->|decision| M
    M -->|cmd_vel, motors_enable| G
    L[lidar noise node] -->|speed_limit| M
```

| Node or plugin | Package | Role |
|---|---|---|
| `UavPlantSystem` (C++) | `uav_gazebo` | Battery drained by actual rotor speed; quadratic wind drag; cuts the motors when empty |
| `wind_field` | `uav_sim` | Mean wind, Ornstein-Uhlenbeck gusts, optional shift; noisy estimate for the planner |
| `battery_estimator` | `uav_sim` | `BayesianBatteryEstimator` on a noisy gauge; the planner never sees the true SoC |
| `mission_manager` | `uav_sim` | Takeoff, waypoints, return, diversion, landing; returns home if decisions stop |
| `flight_recorder`, `flight_view` | `uav_sim` | Recording; TF and RViz markers |
| `uav_planner`, `baseline_planner` | `uav_planner` | Risk-aware supervisor; existing baseline policies |
| `uav_agent` | `uav_reinflearning` | Tabular Q-learning policy; without `control` it only shadows on `/uav/rl/decision` |
| `noise_adaptive_node` | `lidar_noise_adaptive_planner` | Lowers the airspeed when the measured lidar noise grows |

Gazebo uses ENU. `mission_manager` converts to the research frame (x north, y east, z up).

## Models

- **Power:** `sum(k_Q * omega^3) / 0.85 + 10 W`, with the rotor constants of Gazebo's X3 example.
  Cruise draws about 195 W.
- **Drag:** `0.025 * |v_air| * v_air` newtons.
- **Guidance:** 8 m/s airspeed. The wind triangle sets the ground speed, so a headwind makes the
  way home longer in time and energy.
- **Planner energy model:** `base_wh_per_m` 0.0068 and `headwind_gain` 0.25 were set from the
  simulated power. At 3 m/s headwind it predicts 0.0119 Wh/m before the safety factor; a flight
  measured 0.0114 Wh/m. The linear gain underestimates strong headwinds: at 5.5 m/s it predicts
  0.0162 Wh/m and a flight measured 0.0212 Wh/m.
- **Turnaround allowance:** while outbound, the planner assesses the return from where the UAV will
  be after braking (`turnaround_time_s`) and with the energy that costs (`turnaround_energy_wh`).

## Scenarios

| Scenario | What it tests |
|---|---|
| `nominal` | Three waypoints in light wind; the mission should finish |
| `headwind_return` | 4 m/s tailwind out, headwind home |
| `alternate_site` | The same wind with an alternate landing site |
| `wind_shift` | Wind rises to 5.5 m/s while the UAV is far out |
| `aged_battery` | The pack holds 25 % less than the planner believes |

## Compare policies

```bash
python scripts/gazebo/run_experiments.py \
  --scenarios headwind_return nominal wind_shift \
  --policies risk_aware fixed_battery deterministic_energy rl --seeds 1 2 3
```

Results of that command, 36 flights ([report](../evidence/gazebo_simulation/report.json)):

| Scenario | Policy | Landed at home | Emergency landing | Battery empty in the air |
|---|---|---:|---:|---:|
| `headwind_return` | `risk_aware` | 3/3 | 0 | 0 |
| | `rl` | 3/3 | 0 | 0 |
| | `deterministic_energy` | 2/3 | 0 | 1 |
| | `fixed_battery` (30 %) | 0/3 | 0 | 3 |
| `nominal` | all four | 3/3 | 0 | 0 |
| `wind_shift` | `risk_aware` | 0/3 | 3 | 0 |
| | the other three | 0/3 | 0 | 3 |

Three seeds per cell show the behaviour but do not support a statistical claim. The scenarios were
designed to stress the return decision. Two differences favour `risk_aware`: only it has the
turnaround allowance, and only it can order an emergency landing. The planner was also tuned on
`headwind_return` with seed 7, which is not among these seeds.


## Retrain the RL policy

```bash
ros2 run uav_reinflearning train_q_policy --output src/uav_reinflearning/config/q_table.json
```

Training uses a fast point-mass surrogate with the power measured in Gazebo, not Gazebo itself.

## Record a video

```bash
python scripts/gazebo/record_video.py flight.mp4 &
ros2 launch uav_gazebo rth.launch.py camera:=true
```

## Finding: why the PX4 scenarios never returned home

`high_risk`, `headwind` and `flight_slam` set `minimum_reserve_wh` above the energy margin that is
left where the safe-return probability reaches 0.95. `RETURN_HOME_DIRECT` was therefore infeasible
at the moment `CONTINUE_MISSION` ended, and the supervisor went straight to `EMERGENCY_LAND`.
Evaluating those files with the core library reproduces this without PX4. The reserve is already in
`battery.reserve_soc`, so the extra value is now 0 and
`tests/test_gazebo_simulation_contract.py` checks that a return is selected first.
The PX4 flight itself has not been repeated.

## Limits

- No obstacle avoidance. Routes are chosen to stay clear of the buildings.
- Position comes from Gazebo odometry, not from GPS or SLAM.
- The planner cannot see an aged pack; `aged_battery` shows what that costs.
- Runs are seeded, but ROS message timing is not deterministic, so repeated flights differ slightly.
- A recovery ignores the lidar speed limit. Slowing down into a headwind can use up the battery
  before the UAV gets home.

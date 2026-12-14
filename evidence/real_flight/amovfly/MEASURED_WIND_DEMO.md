# Measured-wind replay demonstration

**Offline numerical energy replay — not a ROS 2/PX4/Gazebo flight.**

Selected after inspecting the 72-trial directional report to illustrate a policy trade-off. This is not an independent experiment or a representative success-rate estimate. It reuses the first 120-second window of `UavG_wind_10161428_20.csv`, pinned source `67069ed00ddbebd62b71aa9bb1272415e9b15ff8`, blob `358f4ab96b75024f7981fb19b57a5f18d5211b52`. The measured wind magnitude is aligned hypothetically with the outbound direction; the 14 Wh battery budget, 8 m/s ground speed, and 1 Wh reserve are simulated. The cross-platform CMU-calibrated power model is unchanged.

| Policy | Peak distance (m) | Final distance (m) | Remaining (Wh) | Outcome |
|---|---:|---:|---:|---|
| threshold | 480 | 168 | 0.084 | depleted |
| calm_margin | 384 | 8 | 0.127 | depleted |
| wind_margin | 336 | 0 | 1.586 | returned_with_reserve |

The [derived history JSON](measured_wind_demo.json) and [README figure](../../../assets/readme/measured_wind_demo.svg) were generated from the pinned source using equivalent JavaScript and checked against the existing committed trial outcomes; a separate local Python execution reproduced the same outcomes. History rows are `[elapsed_s, simulated_distance_m, remaining_wh]`. Each history stops at its terminal outcome; depletion means insufficient energy for the next step, not necessarily exactly zero. No raw CSV is redistributed.

Reproduce the model and render PNG/MP4 from the raw source (Python with matplotlib, and ffmpeg on PATH for video):

```bash
python -m scripts.replay_measured_wind --download
python -m scripts.render_directional_replay --video
```

The script verifies the raw Git blob hash via the existing loader and checks every selected terminal result against the committed directional replay JSON. Output in `results/measured_wind_demo/`: derived JSON, static PNG and optional MP4. The checked-in SVG is a separate visualization of the same histories. Full ROS 2 / PX4 / Gazebo runtime, RViz2 GUI, and actual flight telemetry remain unverified; this demo must not be used as evidence of those features.

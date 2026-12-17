# Adaptive battery observer (synthetic research)

A constant-capacity discharge model gives observed SoC = initial true
SoC + bias - cumulative measured energy / effective capacity. A causal
least-squares fit to unsaturated samples identifies slope (capacity) and
intercept (initial charge plus bias). An independently supplied initial
SoC anchor is necessary to distinguish bias from initial charge. Before
one Wh of unsaturated measurement span is observed, nominal health is
used. The original Monte Carlo SoC uncertainty is retained.

The new opt-in policy sequential_adaptive_step_energy differs from the
step-energy baseline by this observer. It consumes only already-integrated
energy and synthetic SoC readings; the simulator does not pass its actual
health or future wind. The assumed preflight anchor equals 0.85 and the
energy meter is ideal in this experiment. The baseline does not use this
extra information, so the comparison evaluates an estimator plus additional
measurement assumptions, not an isolated change to the risk algorithm.
No parameters are tuned against outcomes.

The three existing battery mismatch scenarios are replayed (60 pairs,
120 missions). Raw rows include adaptive SoC MAE and last health/bias fit
for completed integration steps, excluding a terminal depleted step.
Health uncertainty, anchor error, meter error, variable load capacity,
temperature, and realistic measurement noise are not modeled here.
This is online parameter identification in a simplified simulator,
not an electrochemical SoH model or validated onboard estimator.
No ROS/PX4 control path is changed.

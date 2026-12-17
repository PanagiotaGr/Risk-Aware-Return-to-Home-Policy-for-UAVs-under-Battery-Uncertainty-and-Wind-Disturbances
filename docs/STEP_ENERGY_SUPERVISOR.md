# Experimental step-energy supervisor

The step-energy estimator is now selectable as the benchmark policy
`sequential_step_energy`. It uses the existing destination selector and
sequential supervisor unchanged, with the simulator time step and cruise speed.
Shared wind trajectory prefixes and battery draws preserve dependence between
home and alternate sites. The previous supervisor remains the default baseline.
The calibration experiment retains its original random streams and calculations.

CI runs two scenarios, 20 seeds each, with both policy arms and frozen wind
truth (80 mission outcomes). This is a preliminary paired comparison, not
a powered publication study. Report all terminal outcomes, distance and
remaining SoC; terminal success may mean arrival at the mission target or a
recovery site, not necessarily return home. The forecast integrates to the
exact destination, whereas the simulator terminates within its landing radius.
The supervisor still uses its existing action scores and reserve rules, not a
full next-action lookahead. Existing hold/reduced-speed semantics are unchanged.
Synthetic SoC uncertainty is used in forecasting, not independently injected
into the simulator observation stream. No ROS/PX4 control path is changed.

    python scripts/run_policy_benchmark.py --config configs/experiments/step_energy_stress.yaml --policy sequential_risk_supervisor --policy sequential_step_energy --frozen-wind --analyze --candidate sequential_step_energy --baseline sequential_risk_supervisor

The benchmark's terminal probability/outcome association is not a matched
calibration metric. Use the separate matched-return experiment for that purpose.

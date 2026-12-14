# Factorial battery-health and wind stress on measured-energy trace replay

Exploratory simulation-only extension of the paired Monte Carlo benchmark. No production policy or simulator changes. The controller is deliberately not told the latent battery health or added wind. This is a robustness stress test of existing policies, not a jointly calibrated uncertainty estimator.

## Design

Reuse the same four previously inspected held-out AMOVFLY traces, 197 calibration residuals, fixed residual margin 0.03523227990163402 Wh, start/capacity draws and seed 20261210. Four thousand paired draws (1,000 per trace), three policies, four conditions: baseline, battery only, wind only, joint; 48,000 runs total, of which 12,000 are baseline repeats. The new stress RNG uses xorshift32 seed 20261211, drawing health H uniformly in [0.85,1) and constant longitudinal wind W uniformly in [-3,3) m/s independently, with the same H and W shared by every policy and relevant condition.

Nominal capacity C is uniform in [8,16) Wh. True usable capacity is C*H, while the controller estimates C minus observed cumulative energy. Thus the health shortfall is hidden and no SoC estimator noise is added. For each measured energy block, apply an additional hypothetical multiplier 1 + 0.08*max(0, -W) on outbound motion and 1 + 0.08*max(0,W) on return. No tailwind credit, crosswind, gust or wind forecast. This coefficient is borrowed from the repository's illustrative return energy model, not identified from AMOVFLY. The recorded energy already includes the original flight environment; the multiplier represents additional synthetic stress, not physical wind reconstruction. Warm-up block is unperturbed. Observations update the EWMA and residual history only after the step. The three policies are unchanged, with the same fixed/adaptive margin logic, zero reserve, straight 800 m target, 8 m/s ground speed, and 10 s steps.

The independent grid loop is research-only; its no-stress results reproduce the existing Monte Carlo aggregate and per-flight counts. A depletion at or before reaching home is counted as failure; full mission requires both target and completed return.

## Results

| Condition | Point completed | Fixed completed | Adaptive completed |
|---|---:|---:|---:|
| Baseline | 3652 | 3855 | 3932 |
| Battery only | 2223 | 2644 | 3187 |
| Wind only | 3271 | 3531 | 3716 |
| Joint | 2132 | 2498 | 3083 |

In the joint condition, adaptive vs fixed: +585 completed returns (+14.625 percentage points), 917 vs 1502 depletions (38.95% relative reduction), 463 vs 685 full successful missions and 610.56 vs 645.84 m mean outbound distance. Paired conditional Monte Carlo standard errors: 0.5501 percentage points for completion and 0.6849 m for outbound distance. These characterize simulation sampling variation conditional on four fixed traces, not uncertainty across independent flights. The adaptive policy still fails in 22.925% of joint scenarios. No safety guarantee, superiority at matched utility, or validated real-world probability claim.

## Reproduction

```bash
python -m scripts.evaluate_amovfly_joint_stress /path/to/AMOVFLY-Dataset evidence/real_flight/amovfly/screening_expanded.json
```

The numerical results were computed by a JavaScript implementation of the same discrete loop on pinned, blob-checked CSVs, with metadata and segment energy checks and agreement with the previous baseline counts. The Python real-data replay and new unit tests remain pending verification. The results are exploratory; assumed stress distributions, gain and zero reserve are not calibrated field parameters. The next comparison should explicitly account for both uncertainty sources and include an equally conservative fixed comparator before independent validation.

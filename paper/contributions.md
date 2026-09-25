# Contributions — Working Draft

The intended paper contribution is **not** a claim that wind-aware planning, Monte Carlo energy risk, chance constraints, battery estimation, or emergency landing are individually new. Those ideas have established prior art.

## Implemented methodological contributions

1. **Multi-destination return-to-safety formulation.** The controller evaluates home and alternate landing sites instead of assuming home is always the safest recovery destination.
2. **Shared uncertainty for destination comparison.** Candidate destinations are evaluated using common battery and wind samples, reducing comparison noise and preserving a common uncertain mission state.
3. **Finite-sample conservative decision logic.** Safe-arrival probability is accompanied by a Wilson confidence interval, enabling decisions based on a lower confidence bound rather than only a point estimate.
4. **Truth-versus-belief model separation.** The simulator's battery, wind, and energy models can differ from the models used by the policy. This makes model mismatch an explicit experimental factor rather than an accidental implementation detail.
5. **Sequential closed-loop supervision.** The implemented supervisor can execute mission continuation, reduced speed, hold, direct return, alternate landing, and emergency recovery within the current 2D simulator, subject to the documented model limits.
6. **Paired policy benchmark.** Competing policies run on identical scenario/seed pairs and export machine-readable long-form trial records.
7. **Probability-calibration evaluation.** The analysis layer supports Brier score, reliability bins, ECE, MCE, Wilson intervals, and paired outcome comparisons.

## Experimental contribution to be demonstrated

The paper will test whether risk-aware multi-destination recovery and sequential supervision improve the **safety–utility–calibration trade-off** relative to:

- fixed SoC return;
- distance-based return;
- deterministic energy-margin return;
- probabilistic home-only return;
- nearest-alternate contingency selection.

The main stress test is deliberate mismatch in battery capacity/health, wind mean/variance/gust assumptions, and low-order energy-model parameters.

## Claims that are explicitly not made

- certified or formally guaranteed UAV safety;
- real-flight calibration;
- electrochemical battery-model fidelity;
- platform-identified aerodynamics;
- novelty of Monte Carlo, CVaR, chance constraints, wind-aware planning, or emergency landing by themselves;
- superiority before the paired experiments and uncertainty analysis are complete.

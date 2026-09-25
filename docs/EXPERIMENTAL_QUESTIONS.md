# Experimental Questions — Paper-Oriented Protocol

Status: **Research Prototype / Simulation-Only Evidence**

The 2026 paper direction is **risk-calibrated multi-destination return-to-safety under battery/wind uncertainty and model mismatch**.

## Primary research questions

- **RQ1 — Calibration under mismatch:** How well do predicted safe-arrival probabilities match empirical safe-arrival outcomes when controller belief models match or differ from simulator truth?
- **RQ2 — Destination selection:** Does risk-aware selection among home and alternate landing sites reduce unsafe outcomes relative to home-only return and nearest-alternate contingency selection?
- **RQ3 — Sequential supervision:** Does closed-loop sequential supervision improve the safety–mission-utility trade-off relative to binary continue/return policies?
- **RQ4 — Conservative finite-sample decisions:** What is the effect of using the Monte Carlo point estimate versus a Wilson lower confidence bound?
- **RQ5 — Source of uncertainty:** Which sources dominate performance degradation: SoC uncertainty, capacity/health error, wind uncertainty/bias, energy-model error, or their combination?

## Secondary questions

- How sensitive are the conclusions to Monte Carlo sample count and risk threshold?
- How much mission utility is lost as conservatism increases?
- How frequently does an alternate site become preferable to home?
- Does common-random-number destination evaluation reduce decision instability?
- Does hysteresis reduce action chattering without delaying necessary recovery?

## Core comparisons

1. fixed battery threshold;
2. distance-based return;
3. deterministic energy-margin return;
4. probabilistic home-only return using the point estimate;
5. probabilistic home-only return using the Wilson lower bound;
6. nearest-alternate contingency;
7. risk-aware multi-destination recovery;
8. sequential risk supervisor.

## Evidence rules

All policies must use identical scenario and seed pairs. Matched-model and model-mismatch results must be reported separately. Numerical claims must be generated from preserved run artifacts containing configuration, seed, software environment, Git revision, command, and output paths.

Monte Carlo safe-arrival estimates are **model-conditional probabilities**, not certified real-world safety probabilities. Simulation evidence does not constitute flight validation.

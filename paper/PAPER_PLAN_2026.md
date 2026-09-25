# Paper Plan — Risk-Calibrated Return-to-Safety

Status: **paper-oriented research branch; claims remain provisional until experiments are executed.**

## Core thesis

The paper should not be framed as a new generic RTH algorithm. The stronger contribution is a **closed-loop return-to-safety supervisor** that decides whether to continue, return home, or divert to an alternate site under joint battery/wind uncertainty, and is evaluated under deliberate mismatch between the policy's belief model and the simulator truth model.

## Primary research questions

**RQ1 — Calibration under mismatch.** How well does the model-conditional safe-arrival probability predict realized safe arrival when the belief model matches or mismatches the simulator truth?

**RQ2 — Destination selection.** Does probability-based multi-destination selection reduce unsafe failures relative to home-only RTH and nearest-alternate contingency selection?

**RQ3 — Sequential supervision.** Does the sequential supervisor improve the safety/mission-progress trade-off relative to one-shot or binary continue/return policies?

**RQ4 — Conservatism.** What is the effect of using point probability versus Wilson lower confidence bound, and what is the cost in premature recovery?

**RQ5 — Uncertainty source.** Which uncertainty source matters most: SoC observation error, capacity/health error, wind uncertainty, wind forecast bias, or energy-model error?

## Policy suite

Use the same scenario/seed pairs for every policy.

1. **Fixed SoC threshold**.
2. **Distance-based RTH**.
3. **Deterministic energy-margin RTH**.
4. **Probabilistic home-only RTH (point estimate)** using Monte Carlo point probability.
5. **Probabilistic home-only RTH (LCB)** using the same Wilson lower-bound trigger as the multi-destination method.
6. **Nearest-alternate contingency**: when home becomes infeasible, choose the geometrically nearest alternate.
7. **Risk-aware multi-destination recovery**: shared battery/wind samples, destination-specific safe-arrival probability, Wilson lower bound.
8. **Sequential risk supervisor**: continue / reduce speed / hold / home / alternate / emergency actions that are physically implemented in the current simulator.
9. **Oracle analysis** only if a true-future-information upper bound is implemented; never present it as deployable.

## Truth-vs-belief mismatch matrix

The simulator truth and policy belief must be configured separately.

| Family | Truth perturbation | Belief error |
|---|---|---|
| Battery capacity | nominal / degraded | overestimate capacity by 5, 10, 20% |
| Battery health | nominal / degraded | optimistic health |
| SoC sensing | low / medium / high noise | underestimated observation noise |
| Wind mean | head/cross/tail | biased direction or speed |
| Wind variance | nominal / turbulent | underestimated variance |
| Gusts | sinusoidal / non-Gaussian stress | belief assumes Gaussian/static |
| Energy model | nominal coefficient | under/overestimate base energy and wind gains |
| Joint mismatch | combined degradation + wind bias | simultaneous optimistic model errors |

Report matched-model runs separately from mismatch runs.

## Main endpoints

### Safety
- unsafe battery-depletion rate;
- reserve-violation rate;
- successful recovery rate;
- alternate-landing rate;
- emergency-landing rate.

### Utility
- mission completion rate;
- mission progress before recovery;
- distance completed;
- remaining SoC;
- early-return rate;
- time to recovery decision.

### Decision quality
- false-return rate;
- missed-unsafe-event rate;
- decision switches/chattering;
- warning lead time;
- selected destination regret relative to the best destination under simulator truth, if an oracle diagnostic is implemented.

### Probability quality
- Brier score;
- reliability diagram;
- ECE and MCE;
- calibration slope/intercept if implemented;
- stratification by mismatch family;
- Wilson intervals for binary outcome rates.

## Mandatory ablations

1. no battery uncertainty;
2. no wind uncertainty;
3. no alternate sites;
4. point probability instead of lower confidence bound;
5. independent destination samples instead of common random numbers;
6. no hysteresis;
7. matched truth/belief models;
8. individual model-mismatch sources;
9. joint model mismatch;
10. Monte Carlo sample-count sensitivity.

## Statistical protocol

- Pair all policies by exact scenario and random seed.
- Predefine primary outcomes before inspecting final results.
- Use Wilson intervals for binary rates.
- Use paired bootstrap confidence intervals for effect sizes.
- Use a paired permutation or Wilcoxon test only as a secondary inferential tool.
- Report practical effect sizes, not only p-values.
- Never discard failed software runs silently.
- Keep a held-out scenario set for final reporting if thresholds are tuned.

## Minimum experiment scale

Pilot: 50 paired seeds per scenario to validate the pipeline.

Main study: choose the final repetition count from a target confidence-interval width. A practical starting point is **300–1000 paired trials per major scenario family**, depending on failure-rate rarity and compute cost.

## Figures for the paper

1. system diagram: truth environment vs belief model vs supervisor;
2. safety–utility Pareto curve across thresholds;
3. reliability diagrams under matched and mismatched models;
4. unsafe-failure rate with confidence intervals by policy;
5. alternate-site selection map for representative scenarios;
6. calibration degradation versus mismatch severity;
7. ablation plot for battery vs wind vs joint uncertainty;
8. decision timeline for one representative mission.

## Tables

**Table I:** Related-work capability matrix.

**Table II:** Simulator truth and belief parameters.

**Table III:** Main policy comparison.

**Table IV:** Model-mismatch robustness.

**Table V:** Ablations and sensitivity.

## Paper structure

1. Introduction
2. Related Work
3. Problem Formulation
4. Probabilistic Return-to-Safety Supervisor
5. Truth/Belief Model-Mismatch Benchmark
6. Experimental Protocol
7. Results
8. Discussion and Limitations
9. Conclusion

## Evidence required before submission

The repository is not paper-ready until it contains:

- machine-readable per-trial results;
- repeated paired experiments;
- calibration artifacts;
- model-mismatch experiments;
- final figures generated from raw results;
- exact configs and Git revision for every table;
- a cleaned, current README;
- a complete manuscript with citations;
- ideally at least software-in-the-loop or more realistic wind/energy replay validation.

Real-flight validation would substantially strengthen the paper but is not required for a simulation-focused conference/journal submission if the evidence boundary is explicit.

# Paper Readiness Audit — 2026-09-25

## Current assessment

The repository now has a defensible **paper question and experimental architecture**, but it does **not yet have paper evidence**. The distinction matters: a strong framework is necessary, but publication claims must come from frozen, reproducible results.

## What is already strong

- A scoped research question beyond generic battery/wind-aware RTH.
- Explicit home + alternate landing destinations.
- Risk-aware and nearest-alternate contingency baselines.
- Shared Monte Carlo samples across destination candidates.
- Wilson lower-confidence-bound logic.
- Explicit truth-versus-belief battery, wind, and energy models.
- Independent truth and belief random-number streams.
- Stochastic execution wind rather than belief-only stochasticity.
- Consistent low-order prediction/execution energy equations for the matched-model control condition.
- Common mission terminal semantics across benchmark policies.
- Dedicated calibration benchmark with fixed forecast/outcome semantics.
- Paired policy benchmark on identical scenario/seed pairs.
- Working manuscript, literature review, and pre-specified experiment plan.
- Clear simulation-only evidence boundary.

## Blocking evidence before submission

### 1. Execute the frozen benchmark

The paper cannot contain performance claims until the following are run and archived:

- matched-model policy comparison;
- wind-bias mismatch;
- battery-capacity/health mismatch;
- joint mismatch;
- threshold sensitivity;
- Monte Carlo sample-count sensitivity;
- no-battery-uncertainty / no-wind-uncertainty ablations;
- nearest-alternate versus risk-aware destination selection;
- sequential supervisor comparison.

Start with a pilot to detect degenerate scenarios, then choose the final repetition count from target confidence-interval width.

### 2. Validate calibration coverage

The calibration benchmark must produce probabilities across a useful range rather than only values near 0 or 1. Report:

- prediction histogram;
- reliability diagram;
- Brier score;
- ECE/MCE;
- empirical safe-arrival rate;
- calibration by destination;
- calibration by mismatch family and severity.

If probability coverage is poor, redesign the state-sampling distribution **before** the final benchmark and then freeze it.

### 3. Add realistic-model validation

The low-order energy model is useful for controlled causal experiments but is not sufficient for strong real-aircraft claims.

At least one of the following should be added:

- a second truth model using the repository's multirotor-inspired power/path-energy module while retaining a simpler controller belief;
- PX4/Gazebo software-in-the-loop replay with logged battery and wind variables;
- public or laboratory flight-log replay;
- small-scale real-flight measurements for parameter identification/validation.

A simulation-only ICUAS-style paper may be defensible without flight data if the methodology and experiments are rigorous, but journal ambitions become much stronger with external validation.

### 4. Stress-test non-Gaussian mismatch

Current belief uncertainty is primarily Gaussian. Add at least one truth disturbance not contained in the belief family, for example:

- heavy-tailed wind innovation;
- correlated/Gauss-Markov wind;
- abrupt wind regime change;
- biased SoC measurement;
- gradual battery-health drift.

This prevents the paper from evaluating only parameter mismatch inside the same model family.

### 5. Generate paper artifacts only from raw results

Required outputs:

- main policy table;
- mismatch robustness table;
- calibration table;
- ablation table;
- safety–utility curves;
- reliability diagrams;
- mismatch-severity plots;
- representative decision timeline;
- representative alternate-site selection map.

No figure or table should contain manually copied performance numbers.

### 6. Resolve CI execution

The paper branch currently triggers GitHub Actions jobs that fail before normal runner-step information is exposed. This must be resolved or independently validated before merging. The draft PR should remain unmerged until formatting, lint, tests, and smoke benchmarks are clean.

### 7. Final novelty screening

Before submission:

- expand the current targeted review using IEEE Xplore, Scopus/Web of Science, Google Scholar, and backward/forward citation chaining;
- search work published between the current screening date and submission;
- avoid absolute “first” claims unless the expanded search supports them;
- cite close contingency-management and energy-risk methods explicitly.

## Evidence tiers

### Minimum conference evidence

- clean reproducible code;
- paired benchmark;
- multiple mismatch families;
- meaningful calibration results;
- clear baseline comparison;
- statistically reported results;
- honest simulation-only limitations.

### Strong conference evidence

Everything above plus:

- second truth model or SIL;
- non-Gaussian/correlated mismatch;
- robust ablations;
- runtime measurements.

### Journal-level evidence

Everything above plus preferably:

- external/flight-log/SIL-HIL validation;
- stronger physical battery/energy model;
- broader scenario coverage;
- deeper comparison with close contemporary methods;
- substantially expanded statistical and failure-mode analysis.

## Recommended sequencing

1. Fix CI / run local validation.
2. Run 20–50-state calibration pilot per scenario.
3. Tune **scenario coverage**, not method thresholds, if the benchmark is degenerate.
4. Freeze configs.
5. Run full calibration benchmark.
6. Run full paired policy benchmark.
7. Generate figures/tables automatically.
8. Write Results and Discussion.
9. Perform final literature search.
10. Submit.

## Current paper readiness

**Methods/research design:** advanced prototype.

**Software architecture:** strong research prototype, pending clean CI validation.

**Evidence/results:** not yet sufficient for submission.

**Novelty statement:** defensible as a scoped hypothesis, not yet a proven contribution.

**Best next milestone:** produce the first frozen matched-vs-mismatch calibration and policy tables from canonical artifacts.

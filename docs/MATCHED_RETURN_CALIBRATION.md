# Matched direct-return probability validation

The original benchmark associates the last outbound prediction with terminal
mission success, potentially a different destination or action. The new
standalone experiment instead forecasts and evaluates the same immediate
direct-return event from a fixed decision state.

The binary event is required energy to the exact destination no greater than
the sampled usable battery energy above reserve. Every hypothetical route is
integrated to its destination without censoring; negative outcomes are kept.
There is no physical landing or obstacle model.

Compare the legacy constant-wind approximation with a step-energy Monte Carlo
predictor, using the same battery and wind belief. The independent truth
stream draws one battery realization and time-indexed wind sequence per
case; both predictions are evaluated against that single realization.
Changing the Monte Carlo sample count cannot change the realized outcome.
The route predictor intentionally shares the energy model and wind family
with synthetic truth: it is an in-model consistency comparator, not evidence
of superior performance under unmodelled physical disturbances.

The fixed grid consists of three wind regimes, three distances and four SoC
levels, each with 20 independent repeats by default (720 trials).
There is no fitting or parameter tuning on these outcomes.
The report provides Brier score, ECE and reliability bins overall and by
wind regime, with per-trial forecasts, destination, observed energy event,
seed and realized wind hash. These are point estimates on a designed stress
grid, not a population-wide flight failure rate. The hash identifies the
synthetic wind realization; the individual sequence is reproducible with
the recorded seed and model, but is not separately persisted by this CLI.

    python -m scripts.evaluate_matched_return --output results/matched_return/report.json
    pytest -q tests/test_matched_return.py

Future steps: evaluate decision-state distributions from closed-loop missions,
preserve time-correlated and measured disturbances, estimate uncertainty in
score differences, and validate against independent physical energy data.
Do not interpret simulated reserve feasibility as collision-free or safe flight.

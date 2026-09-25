# Mathematical Formulation — Risk-Calibrated Return-to-Safety

## Decision problem

At decision time (t), an autonomous UAV must decide whether to continue its mission or transition to a safe recovery action while battery state and wind-dependent energy demand are uncertain. The recovery set contains home and zero or more alternate landing sites:

[
mathcal{D}_t = \{d_H, d_1, \ldots, d_M\}.
]

The current paper studies a simulation-only 2D formulation; the architecture is designed so that richer battery, wind, and path-energy models can replace the low-order models later.

## Truth and belief models

A key experimental distinction is between the simulator truth and the controller belief:

[
	heta^{\mathrm{truth}} =
(	heta_B^{\mathrm{truth}},	heta_W^{\mathrm{truth}},	heta_E^{\mathrm{truth}})
]

and

[
	heta^{\mathrm{belief}} =
(	heta_B^{\mathrm{belief}},	heta_W^{\mathrm{belief}},	heta_E^{\mathrm{belief}}).
]

Matched-model experiments use equal parameterizations. Robustness experiments deliberately perturb capacity, health, SoC uncertainty, wind mean/variance/gust assumptions, and energy-model coefficients.

## Model-conditional safe-arrival probability

For candidate destination (d), define the safe-arrival event

[
A_d =
\left\{
E_{\mathrm{req}}(x_t,d,W;\theta_E)
\le
E_{\mathrm{avail}}(SoC,H,C;\theta_B)
\right\}.
]

The model-conditional probability is

[
p_d(t)
=
P(A_d\mid b_t,\theta^{\mathrm{belief}}),
]

where (b_t) denotes the current battery/wind belief.

With (N) Monte Carlo samples,

[
\widehat p_d(t)
=
\frac{1}{N}
\sum_{i=1}^{N}
\mathbf 1
\left[
E_{\mathrm{req},d}^{(i)}
\le
E_{\mathrm{avail}}^{(i)}
\right].
]

All destinations at a decision epoch use the **same sampled battery-energy and wind realizations** (common random numbers) so differences between candidates are not dominated by unrelated Monte Carlo noise.

## Finite-sample interval

For the Bernoulli success estimate, the implementation uses a **Wilson score interval**, not a Wald/normal interval. Its lower endpoint (L_d) is used as a conservative finite-sample quantity. The interval reflects Monte Carlo sampling uncertainty only; it does not account for structural model error.

A candidate satisfies the paper's conservative feasibility criterion when

[
L_d \ge \tau,
]

for configured risk threshold (	au).

## Destination selection

For risk-aware multi-destination recovery, candidates satisfying the threshold are ranked lexicographically by:

1. larger Wilson lower bound (L_d);
2. larger point estimate (widehat p_d);
3. lower mean predicted required energy.

If no candidate satisfies the threshold, the selector returns the least-risk candidate and leaves emergency handling to the mission supervisor.

The nearest-alternate baseline uses the same recovery trigger but, once diversion is required, chooses the geometrically nearest alternate site.

## Sequential supervision

The sequential policy evaluates executable action candidates using a utility of the form

[
J(a)
=
P_{\mathrm{mission}}(a)
-\lambda_E E(a)
-\lambda_R R(a)
-\lambda_U U(a)
+\lambda_M M(a)
+\lambda_Q Q(a),
]

where the implemented terms represent mission progress, expected energy, failure risk, uncertainty, residual energy, and recoverability. Explicit feasibility constraints restrict mission continuation when return-to-safety probability becomes too low. Emergency actions remain selectable when normal chance/reserve constraints are infeasible.

## Low-order energy-model consistency

For the controlled low-order simulator, route-energy prediction and step-wise execution use the same directional wind-cost model. With safety factor equal to one and matched parameters, the nominal prediction model is internally consistent with simulated motion. Deliberate mismatch is introduced through separate belief-model parameters.

This consistency is an experimental control, not a claim of aerodynamic fidelity. The repository also contains a richer multirotor-inspired power/path-energy research module that requires platform identification before real-flight interpretation.

## Calibration

A probabilistic controller should be evaluated not only by mission outcomes but also by whether predicted safe-arrival probabilities correspond to empirical frequencies. The paper therefore reports Brier score, reliability diagrams, ECE, and MCE, with matched-model and model-mismatch conditions separated.

## Interpretation boundary

Confidence intervals and calibration measured in simulation quantify behaviour under the configured simulator. They do not include unmodelled physics, sensor faults, software faults, regulatory constraints, or deployment distribution shift.

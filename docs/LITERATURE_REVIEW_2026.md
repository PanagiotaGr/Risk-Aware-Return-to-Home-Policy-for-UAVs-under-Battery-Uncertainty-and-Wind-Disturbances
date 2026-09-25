# Literature Review and Paper Gap — 2026

Last screened: **2026-09-25**

## Scope

This review focuses on UAV mission-level energy safety, return feasibility, battery-state uncertainty, wind-aware planning, contingency landing, risk measures, and calibrated decision-making. It is a targeted review for defining a defensible paper contribution; it is **not yet a PRISMA-style systematic review**.

The central question is:

> What remains scientifically useful after recent work on energy-aware routing, return feasibility, battery prediction, wind-risk planning, and contingency landing?

## Closest prior work

| Work | What it contributes | Boundary relative to this repository |
|---|---|---|
| Choudhry et al., ICRA 2021, **CVaR-based Flight Energy Risk Assessment for Multirotor UAVs using a Deep Energy Model**, DOI: 10.1109/ICRA48506.2021.9561658 | Data-driven flight-energy prediction and CVaR-based tail-risk assessment from Monte Carlo simulations. | Strong prior art for energy-risk/CVaR. It is primarily flight-energy risk assessment rather than a closed-loop multi-destination contingency supervisor. |
| Taye et al., DX 2025, **Safe to Fly? Real-Time Flight Mission Feasibility Assessment for Drone Package Delivery Operations**, DOI: 10.4230/OASIcs.DX.2025.8 | Online power/voltage prediction, mission-feasibility reassessment, and rerouting to a predefined emergency landing site. | Very close contingency-management prior art. Its reported decision rule is based on a predicted voltage threshold; the alternate site is selected by geometric proximity. This motivates comparing **nearest-site** against **risk-aware destination selection**. |
| Li et al., arXiv 2026, **Robust Energy-Aware Routing for Air-Ground Cooperative Multi-UAV Delivery in Wind-Uncertain Environments**, arXiv:2604.13441 | Online wind-sensitive energy routing with continuous return-feasibility checks in a truck-UAV delivery system. | Strong prior art for wind-uncertain online return feasibility. Different emphasis: delivery routing on a dynamic graph rather than probability-calibrated multi-destination contingency management under joint battery/wind belief error. Preprint status must be stated. |
| Gao et al., Aerospace Science and Technology 2026, **Safe path planning for fixed-wing UAVs in dynamic urban wind fields**, DOI: 10.1016/j.ast.2026.112920 | Dynamic wind-field switching and forward-looking risk-aware planning for fixed-wing UAVs. | Strong wind-risk planning prior art; not primarily battery-state uncertainty or return-to-safety probability calibration. |
| Wang et al., ISPRS Archives 2026, **Wind field risk aware Global Path Planning and Trajectory Optimization in Urban Low-altitude Environments**, DOI: 10.5194/isprs-archives-XLIX-B4-2026-453-2026 | CFD-derived wind-risk fields, risk-aware A*, Monte Carlo failure-rate evaluation. | Strong prior art for wind risk and Monte Carlo route evaluation; does not target battery-belief-driven contingency destination selection. |
| 2026 Aerospace Science and Technology, **Hybrid offline-online machine learning framework for real-time UAV battery voltage prediction**, DOI: 10.1016/j.ast.2026.112217 | Offline route-conditioned voltage prediction with discrepancy-triggered in-flight updates using CRPS. | Strong prior art for online battery/voltage forecasting and adaptation; it does not by itself solve joint battery-wind contingency destination selection. |
| Jastrzębska et al., Electric Power Systems Research 2026, **Prediction of energy consumption in unmanned aerial vehicles**, DOI: 10.1016/j.epsr.2026.113008 | Hybrid physics/data-driven remaining-energy prediction. | Relevant to future model upgrading and real-data validation; not a complete closed-loop contingency policy. |
| **State of charge estimation for a UAV battery via Adaptive Extended Kalman Filter and Deep Reinforcement Learning**, 2026, DOI: 10.1016/j.jestch.2026.102369 | AEKF/DRL battery SoC estimation under dynamic conditions. | Stronger battery-state estimator than the current Gaussian prototype; does not answer the mission-level return-to-safety decision problem alone. |
| **Accurate state of charge estimation for UAV-centric lithium-ion batteries using customized unscented Kalman filter**, Journal of Energy Storage 2025, DOI: 10.1016/j.est.2024.114955 | Experimentally validated nonlinear SoC estimation for UAV batteries. | Important future replacement for the simplified belief model. |
| **Uncertainty-Aware Robust UAV Trajectory Planning With Dynamic Collision Avoidance**, IEEE IoT Journal 2025, DOI: 10.1109/JIOT.2025.3582721 | Nonlinear chance-constrained trajectory planning under uncertainty. | Strong prior art for chance constraints and robust online planning; focuses on trajectory/obstacle uncertainty rather than battery-wind return feasibility. |
| Zhou et al., ACC 2024, **Safety-Critical Control with Uncertainty Quantification using Adaptive Conformal Prediction**, DOI: 10.23919/ACC60939.2024.10644391 | Adaptive conformal uncertainty quantification integrated with safety-critical control. | General robotics prior art suggesting a later route toward distribution-free calibration; not a UAV battery-return method. |
| **Conformal Decision Theory: Safe Autonomous Decisions from Imperfect Predictions**, ICRA 2024, DOI: 10.1109/ICRA57147.2024.10610041 | Calibrates autonomous decisions directly under imperfect predictions. | General methodological prior art for future calibration extensions; not specific to UAV energy-return decisions. |
| **A Survey of Risk-Calibrated Certifiably Safe and Resource-Aware (RCSR) Path Planning for UAVs**, Drones 2026, DOI: 10.3390/drones10050351 | Survey argues that uncertainty, safety assurance, regulation, and resource constraints are still often treated separately. | Supports the need for integrated evaluation but is not evidence that any specific proposed method is novel. |

## What is already crowded

A paper should **not** claim novelty merely for any of the following:

1. using wind in UAV path planning;
2. estimating battery SoC or voltage online;
3. checking whether enough energy remains to return;
4. using Monte Carlo for energy risk;
5. using CVaR for UAV energy risk;
6. rerouting to an emergency landing site;
7. using chance constraints for UAV planning.

All of these have clear prior art.

## Defensible paper gap

Within the screened literature above, the strongest unresolved combination is:

> **Closed-loop return-to-safety supervision that selects among home and alternate landing sites using a shared probabilistic belief over battery and wind, then evaluates whether its safe-arrival probabilities remain calibrated when the controller's belief model is wrong.**

The distinguishing experimental emphasis is the combination of:

- **joint battery + wind uncertainty** at each decision epoch;
- **multi-destination contingency selection**, not only home-return;
- **common-random-number comparison** of destinations under the same sampled mission state;
- **conservative finite-sample decision logic** using a lower confidence bound;
- **truth-vs-belief model separation** for deliberate wind, battery-capacity, health, and energy-model mismatch;
- **probability calibration** (Brier, reliability, ECE/MCE) as a first-class outcome;
- **paired safety-versus-utility evaluation** against fixed-SoC, deterministic-energy, home-only probabilistic, and nearest-alternate baselines;
- **sequential closed-loop supervision** with hysteresis and emergency fallback.

This is a **scoped gap**, not an absolute global novelty claim. Before submission, the search must be expanded through Scopus/Web of Science/IEEE Xplore/Google Scholar using backward and forward citation chaining.

## Proposed paper question

> When battery and wind models are uncertain or wrong, is a risk-aware multi-destination return-to-safety supervisor safer and better calibrated than fixed-threshold, deterministic, home-only probabilistic, and nearest-alternate contingency policies?

## Candidate title

**Risk-Calibrated Return-to-Safety for UAVs under Joint Battery and Wind Uncertainty**

Alternative:

**Beyond Return-to-Home: Calibrated Multi-Destination Contingency Management for UAVs under Battery and Wind Model Mismatch**

## Novelty discipline

The final paper should claim only what the experiments demonstrate. In particular:

- do not claim certified safety;
- do not call Monte Carlo probability a real-world calibrated probability unless calibration is shown on external/realistic data;
- do not claim CVaR, chance constraints, wind-aware planning, or alternate landing as new ideas;
- do not claim superiority without paired statistical analysis and effect sizes;
- distinguish in-distribution simulation from model-mismatch robustness.

## Search strings to continue before submission

- `UAV ("return to home" OR "return-to-safety" OR contingency) battery wind uncertainty`
- `UAV mission feasibility battery model mismatch alternate landing`
- `UAV safe-arrival probability calibration energy`
- `UAV contingency management battery wind probabilistic`
- `UAV return feasibility chance constraint battery wind`
- `UAV energy risk calibration Monte Carlo alternate landing`
- `drone battery wind model mismatch emergency landing planning`

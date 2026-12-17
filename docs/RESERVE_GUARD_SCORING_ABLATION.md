# Separate continuation eligibility from utility scoring

The two-arm experiment in run 50062202710 reduced depletion from 18/100
to 0/100 but also reduced full round trips from 82/100 to 0/100.
All guarded trials recovered at alternate sites. The initial intervention
changed both continuation eligibility and its utility score.

The third arm keeps the identical 1 Wh continuation buffer and existing
reserve and chance gates, but preserves the legacy continuation residual
term for utility scoring. This term is an available-energy proxy, not the
true post-return residual. Recovery scoring and eligibility are unchanged.
The flag defaults to the existing guard behavior; ROS/PX4 configuration
is not changed by this experiment.

The three-arm comparison reuses the same five strata and 100 seed pairs
(300 outcomes, 100 matched triplets). This is a diagnostic follow-up to
observed results, not held-out confirmation. Do not select a preferred
policy based only on depletion: inspect target completion, recovery
destination, reserve retention and distance. No real-flight claim.

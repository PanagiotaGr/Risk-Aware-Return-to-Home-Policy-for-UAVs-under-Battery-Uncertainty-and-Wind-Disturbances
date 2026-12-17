# Paired statistical evidence

The 80-mission benchmark observed zero energy-depletion events in both arms
but did not establish equivalence or zero risk. A normal approximation on
all-zero paired differences misleadingly gives a zero-width interval.

The new report separates outcomes by scenario. It includes the four matched
binary cells, exact two-sided McNemar p-value, observed marginal difference,
and a conservative symmetric confidence interval obtained by bounding the
discordance probability with a one-sided 95% exact binomial upper limit.
This bound applies to independent identically distributed pairs within a
scenario. The pooled designed mixture is descriptive only. Continuous
differences retain their existing approximate normal intervals within strata.

Zero discordances among 20 independent pairs imply an upper bound of
1 - 0.05^(1/20), about 13.9%, not zero. Do not equate no observed failures
with a proof of safety. No multiplicity adjustment or equivalence margin
is assumed. No physical population inference is claimed.

The frozen-wind CLI now checks that the paired hashes match and that the
corresponding files contain those hashes. Incomplete and duplicate pairs
are rejected rather than silently overwritten. File hashes alone do not
prove physical truth or simulator consumption; the benchmark retains its
separate consumption checks. Legacy non-frozen comparisons remain labeled
unverified by the pairing audit. The report schema for paired comparisons
now uses per_scenario and pooled_descriptive sections.

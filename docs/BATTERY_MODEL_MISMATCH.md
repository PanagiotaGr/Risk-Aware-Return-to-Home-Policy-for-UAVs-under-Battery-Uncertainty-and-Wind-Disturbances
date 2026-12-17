# Battery model mismatch

In optional supervised 2D experiments, actual effective capacity is nominal
capacity times actual health, while the estimator retains its nominal battery
model. The actual SoC is integrated with actual capacity. Its observation is
clipped actual SoC plus a fixed bias. This is separate from the forecast's
existing Gaussian uncertainty, and no new noise stream is injected.

Three fixed stress strata (20 independent wind seeds, two policy arms each)
test 75% actual health, +8 percentage point observation bias, and joint
battery and wind mismatch. Parameters are chosen as synthetic stress inputs,
not fitted estimates for an identified aircraft. Both policies see identical
fixed battery truth parameters and wind realizations. The wind hash covers
wind only; fixed battery truth is recorded in hashed configuration snapshots.
Reserve is evaluated on actual SoC at geometric arrival. The policy's nominal
reserve remains unchanged. Prior defaults are unchanged.

No real battery aging model, electrochemical validation, online SoH
estimator or physical flight capability is claimed.

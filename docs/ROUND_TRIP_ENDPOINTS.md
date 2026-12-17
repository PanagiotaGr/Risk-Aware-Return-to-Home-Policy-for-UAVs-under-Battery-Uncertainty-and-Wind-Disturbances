# Round-trip benchmark endpoints

The previous supervisor benchmark counted outbound target arrival and recovery
arrival under the same success flag. A new opt-in scenario requires a return
leg after reaching the outbound target. This is applied identically to both
sequential policies, without changing defaults or PX4 code.

The simulator records target reached, arrival destination and whether the
battery reserve remains at arrival. A planned return after the target is
not an early return. A successful early return or alternate arrival is a
recovery success, not full mission completion. Emergency landing is a model
termination, not a verified touchdown. The planned return is forced after
target arrival, not a fresh chance-constrained decision; this exposes the
consequences of proceeding too far. Arrival is geometric within the configured
radius, not physical landing. A timeout is kept as a non-success.

The CI comparison uses 20 paired seeds on one stress scenario. This is
diagnostic evidence, not a large-sample claim. Existing legacy benchmark
results are unchanged.

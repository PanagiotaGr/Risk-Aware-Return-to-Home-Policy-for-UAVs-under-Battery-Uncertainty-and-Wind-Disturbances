from scripts.evaluate_reserve_guard import BASELINE, CANDIDATE, GATE_ONLY, run_scenario


def test_ablation_uses_distinct_policies_and_shared_truth(tmp_path):
    cfg = {
        "name": "tiny",
        "seed": 12,
        "simulation": {
            "require_round_trip": True,
            "max_time_s": 30,
            "target_xy_m": (80, 0),
        },
        "battery": {"capacity_wh": 45},
        "wind": {"std_mps": 0.1},
        "policy": {"tau": 0.8, "mc_samples": 64},
    }
    rows = run_scenario(cfg, 2, tmp_path)
    assert len(rows) == 4
    for a, b in zip(rows[::2], rows[1::2], strict=True):
        assert (a.policy, b.policy) == (BASELINE, CANDIDATE)
        assert a.seed == b.seed
        assert a.truth_sha256 == b.truth_sha256
        assert a.truth_consumed_steps > 0
        assert b.truth_consumed_steps > 0


def test_three_arm_ablation_has_shared_truth(tmp_path):
    cfg = {
        "name": "tiny",
        "seed": 12,
        "simulation": {"require_round_trip": True, "max_time_s": 30, "target_xy_m": (80, 0)},
        "battery": {"capacity_wh": 45},
        "wind": {"std_mps": 0.1},
        "policy": {"tau": 0.8, "mc_samples": 64},
    }
    rows = run_scenario(cfg, 1, tmp_path, include_gate_only=True)
    assert [row.policy for row in rows] == [BASELINE, CANDIDATE, GATE_ONLY]
    assert len({row.truth_sha256 for row in rows}) == 1

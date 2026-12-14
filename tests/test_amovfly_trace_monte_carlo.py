"""Synthetic checks of paired sampling and conditional Monte Carlo summary."""

import pytest

from scripts import evaluate_amovfly_trace_monte_carlo as mc


def fixtures():
    return [
        {"path": "cal", "date": "2024-01-01", "blocks": [0.5] * 25},
        {"path": "b", "date": "2024-12-01", "blocks": [0.5] * 24},
        {"path": "a", "date": "2024-12-02", "blocks": [0.5] * 21},
        {"path": "short", "date": "2024-12-03", "blocks": [0.5] * 20},
    ]


def test_reproducibility_and_pairing():
    records = fixtures()
    result = mc.evaluate_records(records, draws=5, seed=7)
    assert result == mc.evaluate_records(list(reversed(records)), draws=5, seed=7)
    assert result["calibration_n"] == 24
    assert result["upper_error_wh"] == 0
    assert [r["path"] for r in result["per_flight"]] == ["a", "b"]
    assert [r["eligible_starts"] for r in result["per_flight"]] == [1, 4]
    for mode in ("point", "fixed", "adaptive"):
        assert result["overall"][mode]["n"] == 10
        assert result["overall"][mode]["completed"] == 10
        assert result["overall"][mode]["depleted"] == 0
    assert result["overall"]["point"] == result["overall"]["adaptive"]
    assert result["paired_adaptive_minus_fixed"]["completion"] == {
        "mean_difference": 0,
        "conditional_mcse": 0,
    }


def test_common_draws(monkeypatch):
    calls = []

    def fake(window, capacity, mode, margin):
        calls.append((tuple(window), capacity, mode, margin))
        return {"reason": "completed", "outbound_m": 800}

    monkeypatch.setattr(mc.pilot, "run_trial", fake)
    records = fixtures()
    records[1]["blocks"] = [0.5 + i * 0.001 for i in range(24)]
    mc.evaluate_records(records, draws=4, seed=11)
    assert len(calls) == 24
    for i in range(0, len(calls), 3):
        triple = calls[i : i + 3]
        assert [x[2] for x in triple] == list(mc.pilot.MODES)
        assert len({(x[0], x[1], x[3]) for x in triple}) == 1
        assert len(triple[0][0]) == 21
        assert 8 <= triple[0][1] < 16


def test_paired_difference_direction():
    good = {"reason": "completed", "outbound_m": 400}
    bad = {"reason": "energy_depleted", "outbound_m": 480}
    rows = [{"fixed": bad, "adaptive": good}, {"fixed": good, "adaptive": good}]
    result = mc.paired_differences([rows, rows])
    assert result["completion"]["mean_difference"] == 0.5
    assert result["completion"]["conditional_mcse"] == pytest.approx(0.3535533905932738)
    assert result["outbound_m"]["mean_difference"] == -40
    assert result["adaptive_only_completed"] == 2
    assert result["fixed_only_completed"] == 0


def test_generator_and_validation():
    assert next(mc.uniforms(1)) == 270369 / 2**32
    with pytest.raises(ValueError):
        next(mc.uniforms(0))
    with pytest.raises(ValueError):
        mc.evaluate_records(fixtures(), draws=1)
    with pytest.raises(ValueError):
        mc.evaluate_records(fixtures()[:1], draws=2)

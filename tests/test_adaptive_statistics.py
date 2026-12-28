from scripts.evaluate_adaptive_statistics import report


def test_paired_telemetry_reports():
    ideal = report(repeats=8, samples=32, bootstrap=20)
    noisy = report(repeats=8, samples=32, bootstrap=20, noise=True)
    assert ideal == report(repeats=8, samples=32, bootstrap=20)
    assert [r["event"] for r in ideal["trials"]] == [r["event"] for r in noisy["trials"]]
    for result in (ideal, noisy):
        assert result["metrics"]["baseline"]["pointwise_ci95"] == [0.0, 0.0]
        for metric in result["metrics"].values():
            assert 0 <= metric["brier"] <= 1
            assert 0 <= metric["ece"] <= 1
            assert sum(b["n"] for b in metric["bins"]) == 8

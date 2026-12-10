"""Check that adaptation uses only completed residuals and resets per flight."""

from scripts.evaluate_amovfly_online_residuals import interval_sequence, summarize


def test_cold_start_and_no_current_target_leakage():
    fixed = (-1.0, 1.0)
    a = list(interval_sequence([0.0] * 20 + [100.0, 100.0, 0.0], fixed, True))
    b = list(interval_sequence([0.0] * 23, fixed, True))
    assert a[:20] == [(-1.0, 1.0, False)] * 20
    assert a[20] == b[20] == (0.0, 0.0, True)
    assert a[21] == b[21]
    assert a[22] != b[22]


def test_short_flight_uses_fixed_bounds():
    fixed = (-1.0, 1.0)
    assert summarize([0.0, 2.0], fixed, True) == summarize([0.0, 2.0], fixed, False)


def test_fixed_tail_accounting():
    result = summarize([-2.0, 0.0, 2.0], (-1.0, 1.0), False)
    assert result["covered"] == result["above"] == result["below"] == 1
    assert result["updated_windows"] == 0

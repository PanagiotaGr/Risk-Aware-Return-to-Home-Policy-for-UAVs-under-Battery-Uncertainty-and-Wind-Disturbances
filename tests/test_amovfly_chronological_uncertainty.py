"""Check chronology and residual-tail accounting."""

from scripts.evaluate_amovfly_chronological_uncertainty import evaluate_residuals


def test_future_residuals_do_not_change_calibration():
    train = dict(path="a", date="2024-11-01", platform="Y", errors=[-1.0, 0.0, 1.0])
    test = dict(path="b", date="2024-11-22", platform="R", errors=[-2.0, 0.0, 2.0])
    result = evaluate_residuals([train, test])
    changed = evaluate_residuals([train, dict(test, errors=[100.0])])
    assert result["lower_error_wh"] == changed["lower_error_wh"] == -1.0
    assert result["upper_error_wh"] == changed["upper_error_wh"] == 1.0
    assert result["covered"] == result["above"] == result["below"] == 1
    assert result["coverage"] == 1 / 3

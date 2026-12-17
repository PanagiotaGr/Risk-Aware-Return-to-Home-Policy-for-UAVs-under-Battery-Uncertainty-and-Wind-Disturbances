import csv

import pytest

from scripts.evaluate_slam_trajectory import evaluate


def write_pairs(path, times):
    points = [(0, 0, 0), (1, 0, 0), (0, 1, 0), (2, 0, 0), (2, 1, 0), (3, 1, 0)]
    with path.open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["t_s", "slam_x", "slam_y", "slam_z", "ref_x", "ref_y", "ref_z"])
        for i, (t, (x, y, z)) in enumerate(zip(times, points)):
            drift = 0.5 if i >= 3 else 0.0
            writer.writerow([t, x, y, z, x + 2 + drift, y - 3, z + 1])


def test_heldout_drift_not_absorbed_by_fit(tmp_path):
    path = tmp_path / "pairs.csv"
    write_pairs(path, range(6))
    result = evaluate(path, 3)
    assert result["fit_rmse_m"] == pytest.approx(0.0, abs=1e-10)
    assert result["ate_rmse_m"] == pytest.approx(0.5)
    assert result["heldout_count"] == 3


def test_reject_duplicate_time_and_insufficient_holdout(tmp_path):
    path = tmp_path / "pairs.csv"
    write_pairs(path, [0, 1, 2, 3, 3, 5])
    with pytest.raises(ValueError, match="strictly time-ordered"):
        evaluate(path, 3)
    with pytest.raises(ValueError, match="held-out"):
        evaluate(path, 4)

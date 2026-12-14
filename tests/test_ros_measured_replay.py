import pytest

from scripts.ros_measured_replay import FIELDS, SOURCE_SHA, samples_from_rows, summary


def row(t, z):
    return dict(zip(FIELDS, (t, 12, 3, 0.8, 2.5, 180, 0, 1, z)))


def test_logged_samples_and_energy_are_preserved():
    rows = [row(t, 0) for t in range(6)] + [row(6, 6), row(7, 7), row(8, 8)]
    samples = samples_from_rows(rows)
    assert [s["source_time_s"] for s in samples] == [6, 7, 8]
    assert [s["elapsed_s"] for s in samples] == [0, 1, 2]
    assert samples[-1]["logged_position_m"] == [0, 1, 8]
    assert samples[-1]["source_blob"] == SOURCE_SHA
    assert samples[-1]["relative_airflow_mps"] == 2.5
    assert summary(samples)["energy_wh"] == pytest.approx(0.02)


def test_invalid_timestamps_are_rejected():
    with pytest.raises(ValueError, match="Nonincreasing"):
        samples_from_rows([row(0, 0), row(0, 0)])


def test_no_eligible_altitude_segment():
    with pytest.raises(ValueError, match="No eligible"):
        samples_from_rows([row(t, 0) for t in range(10)])


def test_invalid_measurement_in_selected_segment():
    rows = [row(t, 0) for t in range(6)] + [row(6, 6), row(7, 7)]
    rows[-1]["battery_current"] = -1
    with pytest.raises(ValueError, match="Invalid measured"):
        samples_from_rows(rows)

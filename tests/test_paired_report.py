import hashlib

import pytest

from scripts.analyze_policy_results import paired_report


def _rows(digest):
    return [
        {
            "scenario": "stress",
            "seed": "1",
            "policy": policy,
            "truth_sha256": digest,
            "success": "true",
            "unsafe_failure": "false",
            "early_return": "false",
            "distance_completed_m": "100",
            "remaining_soc": "0.5",
        }
        for policy in ("a", "b")
    ]


def test_verifies_truth_artifacts_and_scenario_summary(tmp_path):
    payload = b"synthetic wind"
    digest = hashlib.sha256(payload).hexdigest()
    path = tmp_path / (digest + ".json")
    path.write_bytes(payload)
    rows = _rows(digest)
    report = paired_report(rows, "a", "b", tmp_path)
    assert report["truth_artifacts_verified"]
    assert report["per_scenario"]["stress"]["n_pairs"] == 1
    path.write_bytes(b"modified")
    with pytest.raises(ValueError, match="hash mismatch"):
        paired_report(rows, "a", "b", tmp_path)


def test_refuses_duplicate_or_incomplete_pairs():
    rows = _rows("0" * 64)
    with pytest.raises(ValueError):
        paired_report(rows + [rows[0]], "a", "b", None)
    with pytest.raises(ValueError):
        paired_report(rows[:1], "a", "b", None)

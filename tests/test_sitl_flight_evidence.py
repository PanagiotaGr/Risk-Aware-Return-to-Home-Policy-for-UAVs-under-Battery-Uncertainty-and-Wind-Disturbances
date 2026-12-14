import json

import pytest

from scripts.sitl.render_flight_evidence import read_events


def test_read_empty_evidence(tmp_path):
    path = tmp_path / "telemetry.jsonl"
    path.touch()
    with pytest.raises(ValueError, match="No recorded"):
        read_events(path)


def test_read_recorded_events(tmp_path):
    path = tmp_path / "telemetry.jsonl"
    event = {"topic": "state", "receipt_s": 1.0, "source": "px4_sitl"}
    path.write_text(json.dumps(event) + "\n")
    assert read_events(path) == [event]

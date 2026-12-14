"""Synthetic filesystem contract tests; never used as flight evidence."""

import json

import pytest
from scripts.sitl.publish_readme_media import END, START, digest, publish


@pytest.fixture
def capture(tmp_path):
    root = tmp_path / "repo"
    root.mkdir()
    (root / "README.md").write_text(f"Before\n{START}\nPending\n{END}\nAfter\n")
    source = tmp_path / "recording"
    flight = source / "evidence/flight/run"
    flight.mkdir(parents=True)
    (flight / "telemetry.jsonl").write_text("test only")
    (source / "evidence/status.txt").write_text("flight=0\nperception=0\n")
    (source / "evidence/perception.json").write_text(
        json.dumps({"passed": True, "max_cloud_points": 100})
    )
    (source / "capture-status.txt").write_text(
        "experiment_exit=0\ncapture_early=0\nboth_windows_seconds=10\n"
    )
    (source / "revision.txt").write_text("a" * 40 + "\n")
    (source / "preview.gif").write_bytes(b"GIF89aTEST ONLY")
    (source / "candidate.mp4").write_bytes(b"\x00\x00\x00\x10ftypTEST ONLY")
    report = {
        "mode": "flight",
        "source_revision": "a" * 40,
        "sha256": {name: digest(source / name) for name in ("preview.gif", "candidate.mp4")},
    }
    (source / "media-manifest.json").write_text(json.dumps(report))
    return root, source


def test_publish_requires_review(capture):
    root, source = capture
    with pytest.raises(ValueError, match="review"):
        publish(root, source, reviewed=False)
    assert "Pending" in (root / "README.md").read_text()


def test_reject_lab(capture):
    root, source = capture
    path = source / "media-manifest.json"
    data = json.loads(path.read_text())
    data["mode"] = "lab"
    path.write_text(json.dumps(data))
    with pytest.raises(ValueError, match="Laboratory"):
        publish(root, source, reviewed=True)


def test_reject_tampering(capture):
    root, source = capture
    (source / "preview.gif").write_bytes(b"GIF89a changed")
    with pytest.raises(ValueError, match="SHA256"):
        publish(root, source, reviewed=True)


def test_preserve_other_readme_sections(capture):
    root, source = capture
    publish(root, source, reviewed=True)
    content = (root / "README.md").read_text()
    assert content.startswith("Before\n") and content.endswith("After\n")
    assert "![Actual Gazebo and RViz2 recording]" in content
    assert digest(root / "assets/readme/ros2_slam_flight.gif") == digest(source / "preview.gif")

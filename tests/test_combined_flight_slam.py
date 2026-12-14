"""Static combined-experiment contract (does not claim simulator execution)."""

import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def test_combined_experiment_is_explicit_and_preserves_both_gates():
    script = ROOT / "scripts/sitl/flight_slam_capture.sh"
    subprocess.run(["bash", "-n", str(script)], check=True)
    source = script.read_text()
    assert "REGISTERED_RGBD" in source
    assert "PX4_TARGET=gz_x500_depth" in source
    assert 'touch "$PERCEPTION_READY_FILE"' in source
    assert '[[ "$flight_status" == 0 && "$probe_status" == 0 ]]' in source

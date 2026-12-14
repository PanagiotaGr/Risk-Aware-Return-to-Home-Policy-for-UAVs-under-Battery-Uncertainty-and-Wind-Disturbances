"""Static launch-order contract and Bash syntax checks for the SITL verifier."""

import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SCRIPT = ROOT / "scripts/sitl/verify_scenario.sh"
PROBE = ROOT / "src/uav_px4/uav_px4/sitl_probe.py"


def test_verifier_shell_syntax():
    subprocess.run(["bash", "-n", str(SCRIPT)], check=True)


def test_observer_starts_before_scenario():
    source = SCRIPT.read_text()
    assert source.index("ros2 run uav_px4 sitl_probe") < source.index(
        "ros2 launch uav_bringup"
    )
    assert source.index('if [[ ! -f "$READY_FILE" ]]') < source.index(
        "ros2 launch uav_bringup"
    )
    assert 'wait "$probe_pid" || probe_status=$?' in source
    assert 'exit "$probe_status"' in source


def test_readiness_marker_follows_subscription_setup():
    source = PROBE.read_text()
    assert source.rindex("self.create_subscription(") < source.index(
        "Path(ready_file).touch(exist_ok=False)"
    )

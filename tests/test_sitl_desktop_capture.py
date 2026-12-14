"""Static contract for the real-desktop capture wrapper and strict verifier."""

import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def test_capture_scripts_have_valid_shell_syntax():
    for name in ("capture_scenario.sh", "verify_scenario.sh"):
        subprocess.run(["bash", "-n", str(ROOT / "scripts/sitl" / name)], check=True)


def test_capture_requires_strict_probe_and_telemetry():
    source = (ROOT / "scripts/sitl/capture_scenario.sh").read_text()
    assert "SITL_GUI=1 REQUIRE_HOME_DISARM=true" in source
    assert "if (( flight_status != 0 ))" in source
    assert '[[ -s "$directory/telemetry.jsonl" ]]' in source
    assert source.index("ffprobe -v error") < source.index('mv "$TEMP" "$VIDEO"')
    assert "gazebo-flight-candidate.mp4" in source


def test_verifier_preserves_headless_default_and_gui_option():
    source = (ROOT / "scripts/sitl/verify_scenario.sh").read_text()
    assert 'env -u HEADLESS PX4_GZ_WORLD="$PX4_WORLD" make px4_sitl "$PX4_TARGET"' in source
    assert 'HEADLESS=1 PX4_GZ_WORLD="$PX4_WORLD" make px4_sitl "$PX4_TARGET"' in source

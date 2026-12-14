"""Check the upstream Agent help exit-code contract without ROS."""

import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
SCRIPT = ROOT / "scripts/sitl/check_agent_help.sh"


@pytest.mark.parametrize(
    ("code", "output", "expected"),
    [
        (1, "Available arguments (per transport): udp4", 0),
        (0, "Available arguments (per transport): udp4", 0),
        (1, "shared library missing", 1),
        (1, "udp4", 1),
        (127, "Available arguments (per transport): udp4", 1),
        (139, "Available arguments (per transport): udp4", 1),
    ],
)
def test_agent_help_contract(tmp_path, code, output, expected):
    agent = tmp_path / "fake_agent"
    agent.write_text(f"#!/bin/bash\nprintf '%s\\n' '{output}'\nexit {code}\n")
    agent.chmod(0o755)
    log = tmp_path / "help.log"
    result = subprocess.run(
        ["bash", str(SCRIPT), str(agent), str(log)], capture_output=True, check=False
    )
    assert result.returncode == expected
    assert output in log.read_text()

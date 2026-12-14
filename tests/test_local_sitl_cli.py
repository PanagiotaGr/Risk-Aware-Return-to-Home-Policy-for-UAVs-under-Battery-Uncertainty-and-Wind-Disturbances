"""Host-independent CLI checks for the local SITL launcher."""

import subprocess
from pathlib import Path

import pytest

SCRIPT = Path(__file__).resolve().parents[1] / "scripts/sitl/local_sitl.sh"


def test_shell_syntax():
    subprocess.run(["bash", "-n", str(SCRIPT)], check=True)


def test_help_without_ros():
    result = subprocess.run(
        ["bash", str(SCRIPT), "--help"], capture_output=True, text=True, check=True
    )
    assert "check|setup|verify|gui" in result.stdout
    assert "Ubuntu 24.04" in result.stdout


@pytest.mark.parametrize(
    "arguments",
    [("invalid",), ("verify", "../unknown"), ("gui", "high_risk", "extra")],
)
def test_invalid_arguments_rejected_before_host_changes(arguments):
    result = subprocess.run(
        ["bash", str(SCRIPT), *arguments], capture_output=True, text=True, check=False
    )
    assert result.returncode == 2

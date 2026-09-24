from pathlib import Path

import yaml


ROOT = Path(__file__).resolve().parents[1]


def test_ros_planner_delegates_to_core_supervisor_without_toy_risk_model():
    source = (ROOT / "src/uav_planner/uav_planner/planner_node.py").read_text()
    assert "RiskAwareMissionSupervisor" in source
    assert "self.supervisor.decide(" in source
    assert "estimate_return_energy" not in source
    assert "monte_carlo_safe_return_probability" not in source
    assert "random.gauss" not in source


def test_px4_executor_is_explicitly_simulation_only_and_does_not_fake_alternate_land():
    source = (ROOT / "src/uav_px4/uav_px4/mission_executor.py").read_text()
    assert 'declare_parameter("simulation_only", True)' in source
    assert "VEHICLE_CMD_NAV_RETURN_TO_LAUNCH" in source
    assert "VEHICLE_CMD_NAV_LAND" in source
    assert "unsupported:" in source
    assert "LAND_AT_ALTERNATE_SITE" not in source


def test_sitl_scenarios_pin_deterministic_supervisor_seeds_and_sample_counts():
    config_dir = ROOT / "src/uav_bringup/config"
    for name in ("nominal.yaml", "high_risk.yaml", "headwind.yaml"):
        payload = yaml.safe_load((config_dir / name).read_text())
        planner = payload["uav_planner"]["ros__parameters"]
        assert isinstance(planner["seed"], int)
        assert planner["mc_samples"] == 512
        assert 0.0 <= planner["safe_return_threshold"] <= 1.0


def test_sitl_scripts_pin_external_release_versions():
    source = (ROOT / "scripts/sitl/prepare_dependencies.sh").read_text()
    assert 'PX4_TAG="${PX4_TAG:-v1.17.0}"' in source
    assert 'PX4_MSGS_TAG="${PX4_MSGS_TAG:-v1.17.0}"' in source
    assert 'AGENT_TAG="${AGENT_TAG:-v2.4.3}"' in source

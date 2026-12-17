import pytest

from risk_rth.models.battery import BatteryModel
from risk_rth.models.energy import EnergyModel
from risk_rth.models.wind import WindModel
from risk_rth.planning.sequential_policy import ActionEvaluation, MissionAction
from risk_rth.planning.supervisor import SupervisorDecision
from risk_rth.simulation.battery_truth import BatteryTruth
from risk_rth.simulation.simulator import MissionSimulator2D, SimulatorConfig
from scripts.run_policy_benchmark import run_config


class RecordingSupervisor:
    def __init__(self):
        self.observed = []

    def decide(self, **kwargs):
        self.observed.append((kwargs["estimated_soc"], kwargs["battery"].health))
        return SupervisorDecision(
            ActionEvaluation(MissionAction.CONTINUE_MISSION, 0, 0, 1, 1, 100, 0, 0, 0, True)
        )


def test_physical_health_and_observation_bias_are_separate():
    battery = BatteryModel(capacity_wh=20, health=1)
    truth = BatteryTruth(health=0.5, soc_bias=0.08)
    supervisor = RecordingSupervisor()
    sim = MissionSimulator2D(
        SimulatorConfig(initial_soc=0.6, max_time_s=2, target_xy_m=(100, 0)),
        battery,
        WindModel(std_mps=0),
        EnergyModel(base_wh_per_m=0.001),
        battery_truth=truth,
    )
    result = sim.run_supervised(supervisor)
    assert supervisor.observed[0] == pytest.approx((0.68, 1))
    first_soc = result.history[0]["soc"]
    assert supervisor.observed[1] == pytest.approx((first_soc + 0.08, 1))
    assert first_soc == pytest.approx(0.6 - 0.001 * 8 * (1 + 0.01 * 64) / 10)
    assert battery.health == 1
    assert truth.observe(0.99) == 1


def test_invalid_battery_truth():
    with pytest.raises(ValueError):
        BatteryTruth(health=0)
    with pytest.raises(ValueError):
        BatteryTruth(soc_bias=float("nan"))


def test_battery_mismatch_requires_shared_wind_mode(tmp_path):
    cfg = tmp_path / "test.yaml"
    cfg.write_text(
        "simulation: {max_time_s: 10, target_xy_m: [80, 0]}\n"
        "battery_truth: {health: 0.75, soc_bias: 0.08}\n"
        "policy: {mc_samples: 32, tau: 0.8}\n"
    )
    policies = ["sequential_risk_supervisor", "sequential_step_energy"]
    with pytest.raises(ValueError, match="requires frozen"):
        run_config(cfg, policies, 1)
    rows = run_config(cfg, policies, 1, tmp_path / "truth")
    assert len(rows) == 2
    assert rows[0].truth_sha256 == rows[1].truth_sha256

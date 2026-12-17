import pytest

from risk_rth.estimation.adaptive_battery import AdaptiveBatteryObserver
from risk_rth.models.battery import BatteryModel
from scripts.run_policy_benchmark import run_config


def test_identifies_health_and_bias_from_unsaturated_discharge():
    observer = AdaptiveBatteryObserver(BatteryModel(capacity_wh=40), 0.8)
    observer.update(0.88, 0)
    assert not observer.ready
    observer.update(0.88 - 0.5 / 30, 0.5)
    assert not observer.ready
    observer.update(0.88 - 2 / 30, 2)
    assert observer.ready
    assert observer.health == pytest.approx(0.75)
    assert observer.bias == pytest.approx(0.08)
    assert observer.soc == pytest.approx(0.8 - 2 / 30)
    assert observer.battery.soc_noise_std == observer.nominal.soc_noise_std


def test_clipped_samples_are_excluded():
    observer = AdaptiveBatteryObserver(BatteryModel(capacity_wh=40), 0.95)
    observer.update(1.0, 0)
    observer.update(0.98, 3)
    assert not observer.ready
    observer.update(0.88, 6)
    assert observer.ready
    assert observer.health == pytest.approx(0.75)
    assert observer.bias == pytest.approx(0.13)
    with pytest.raises(ValueError):
        observer.update(0.88, 6)


def test_adaptive_policy_uses_paired_truth(tmp_path):
    cfg = tmp_path / "test.yaml"
    cfg.write_text(
        "simulation: {max_time_s: 30, target_xy_m: [80, 0], initial_soc: 0.8}\n"
        "battery: {capacity_wh: 30}\n"
        "battery_truth: {health: 0.75, soc_bias: 0.08}\n"
        "policy: {mc_samples: 32, tau: 0.8, battery_anchor_soc: 0.8}\n"
    )
    policies = ["sequential_step_energy", "sequential_adaptive_step_energy"]
    rows = run_config(cfg, policies, 1, tmp_path / "truth")
    assert rows[0].truth_sha256 == rows[1].truth_sha256
    assert rows[0].adaptive_soc_mae is None
    assert rows[1].adaptive_soc_mae is not None
    assert rows[1].last_estimated_health == pytest.approx(0.75)

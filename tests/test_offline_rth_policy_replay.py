"""Verify the offline policy replay against committed numerical evidence."""

import csv
import json
from pathlib import Path

import numpy as np
import pytest

from risk_rth.planning.policies import RiskAwareMonteCarloPolicy
from scripts.replay_empirical_rth_policy import SegmentReplayEstimator, evaluate


def test_existing_policy_uses_empirical_adapter():
    estimator = SegmentReplayEstimator(
        n_samples=3, ratio_draws=np.array([0.9, 1.0, 1.1]), budget_multiplier=1.0
    )
    policy = RiskAwareMonteCarloPolicy(tau=0.95, estimator=estimator)
    trigger, estimate = policy.should_return(None, None, 0.0, None, None, None, None, 0.0)
    assert trigger
    assert estimate.p_safe == pytest.approx(2 / 3)


def test_reproduce_replay():
    root = Path(__file__).resolve().parents[1] / "evidence/real_flight/cmu_12683453"
    with (root / "flight_metrics.csv").open(newline="", encoding="utf-8") as source:
        result = evaluate(list(csv.DictReader(source)))
    expected = json.loads((root / "offline_rth_policy_replay.json").read_text(encoding="utf-8"))
    assert result == expected

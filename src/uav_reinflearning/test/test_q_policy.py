"""Tests for the Q policy and the committed table."""

from pathlib import Path

import numpy as np
import pytest

from uav_reinflearning.q_policy import (CONTINUE, Discretization, headwind_home, QPolicy, RETURN,
                                        save, train)

TABLE = Path(__file__).resolve().parents[1] / 'config' / 'q_table.json'


def test_committed_table_is_sensible():
    policy = QPolicy.load(TABLE)
    assert policy.action(0.95, 50.0, 0.0) == CONTINUE
    assert policy.action(0.95, 50.0, 4.0) == CONTINUE
    assert policy.action(0.30, 400.0, 3.0) == RETURN
    assert policy.action(0.60, 400.0, 4.0) == RETURN


def test_training_is_reproducible(tmp_path):
    first = train(300, seed=3)
    second = train(300, seed=3)
    assert np.array_equal(first[0], second[0])
    save(tmp_path / 'q.json', *first, 3)
    assert QPolicy.load(tmp_path / 'q.json').table.shape == first[0].shape


def test_wrong_shape_is_rejected():
    with pytest.raises(ValueError):
        QPolicy(np.zeros((2, 2)), Discretization())


def test_headwind_home():
    assert headwind_home((100.0, 0.0), (4.0, 0.0)) == pytest.approx(4.0)
    assert headwind_home((100.0, 0.0), (-4.0, 0.0)) == 0.0
    assert headwind_home((0.0, 0.0), (4.0, 0.0)) == 0.0

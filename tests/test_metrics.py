"""Metrics against values computed by hand."""

import math

import numpy as np
import pytest

from sbp.analysis.metrics import (clearance, cost_at, max_turn, path_length, smoothness,
                                  success_at, success_rate, turning_angles)
from sbp.core.types import Box, Problem


def _map(boxes):
    return Problem(name="hand", dim=2, lo=[0, 0], hi=[10, 10], start=[0, 0], goal=[10, 10],
                   goal_radius=1.0, obstacles=[Box(lo, hi) for lo, hi in boxes], seed=0)


def test_path_length_by_hand():
    assert path_length(np.array([[0, 0], [3, 4], [3, 10]])) == 11.0      # 5 + 6
    assert path_length(np.array([[1.0, 1.0]])) == 0.0
    assert path_length(np.zeros((0, 2))) == 0.0


def test_turning_angles_by_hand():
    # (3,4)/5 then (0,6)/6: cos = 4/5
    p = np.array([[0, 0], [3, 4], [3, 10]])
    assert math.isclose(smoothness(p), math.acos(0.8))
    sq = np.array([[0, 0], [1, 0], [1, 1], [0, 1]])                    # two right angles
    assert math.isclose(smoothness(sq), math.pi) and math.isclose(max_turn(sq), math.pi / 2)
    straight = np.array([[0, 0], [1, 1], [1, 1], [2, 2]])              # repeated point skipped
    assert smoothness(straight) == 0.0 and len(turning_angles(straight)) == 1
    back = np.array([[0, 0], [1, 0], [0, 0]])                         # U-turn
    assert math.isclose(max_turn(back), math.pi)


def test_clearance_by_hand():
    p = _map([([2, 2], [3, 3])])
    assert math.isclose(clearance(np.array([[0, 0], [5, 0]]), p), 2.0)
    assert math.isclose(clearance(np.array([[0, 3.5], [3.5, 0]]), p), 0.5 / math.sqrt(2))
    assert clearance(np.array([[0, 4], [4, 0]]), p) == 0.0            # touches the corner (2, 2)
    assert clearance(np.array([[0, 2.5], [5, 2.5]]), p) == 0.0        # crosses the box
    assert math.isclose(clearance(np.array([[1, 5], [9, 5]]), _map([]), bounds=True), 1.0)
    assert clearance(np.array([[1, 5], [9, 5]]), _map([])) == math.inf
    two = _map([([2, 2], [3, 3]), ([6, 0], [7, 1])])
    assert math.isclose(clearance(np.array([[0, 1.5], [10, 1.5]]), two), 0.5)


def test_success_rate_wilson_by_hand():
    p, lo, hi = success_rate([True] * 8 + [False] * 2)
    assert p == 0.8 and math.isclose(lo, 0.4902, abs_tol=1e-4) and math.isclose(hi, 0.9433, abs_tol=1e-4)
    p, lo, hi = success_rate([True] * 5)
    assert p == 1.0 and hi == 1.0 and math.isclose(lo, 0.5655, abs_tol=1e-4)   # 5/(5 + z^2)
    with pytest.raises(ValueError):
        success_rate([])


def test_success_at_and_cost_at():
    assert np.allclose(success_at([1.0, 2.0, math.inf], [0.5, 1.0, 2.5]), [0, 1 / 3, 2 / 3])
    trace = [(0.1, 10, 100, 9.0), (0.5, 50, 400, 7.0), (2.0, 300, 900, 6.5)]
    assert cost_at(trace, 0.05) == math.inf and cost_at(trace, 0.5) == 7.0
    assert cost_at(trace, 100, axis=1) == 7.0 and cost_at(trace, 1e9) == 6.5


def test_degenerate_paths_and_empty_trace():
    for pts in [np.zeros((0, 2)), np.array([[1.0, 2.0]]), np.array([[0.0, 0.0], [3.0, 4.0]])]:
        assert smoothness(pts) == 0.0 and max_turn(pts) == 0.0
    p3 = Problem(
        name="hand3d", dim=3, lo=[0, 0, 0], hi=[10, 10, 10],
        start=[0, 0, 0], goal=[10, 10, 10], goal_radius=1.0,
        obstacles=[Box([2, 2, 2], [4, 4, 4])], seed=0,
    )
    assert math.isclose(clearance(np.array([[0, 0, 0], [10, 0, 0]]), p3), math.sqrt(8.0))
    assert cost_at([], 10.0) == math.inf and cost_at([], 100, axis=1) == math.inf


def test_success_rate_all_failures():
    p, lo, hi = success_rate([False] * 5)
    assert p == 0.0 and lo == 0.0 and math.isclose(hi, 0.4345, abs_tol=1e-4)

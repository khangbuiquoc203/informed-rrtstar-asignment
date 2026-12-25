"""Visibility graph + Dijkstra against answers computed by hand and the closed forms of C1, C2."""

import math

import numpy as np
import pytest

from sbp.analysis.optimal import dijkstra, enters_interior, reference_cost, shortest_path
from sbp.core.types import Box, Problem
from sbp.env.cstar import closed_form_cstar
from sbp.env.generators import get_problem, list_problems


def _map(boxes, start=(2.0, 5.0), goal=(8.0, 5.0)):
    return Problem(name="hand", dim=2, lo=[0, 0], hi=[10, 10], start=start, goal=goal,
                   goal_radius=1.0, obstacles=[Box(lo, hi) for lo, hi in boxes], seed=0)


def test_map1_empty_is_straight_line():
    cost, path = shortest_path(_map([]))
    assert cost == 6.0 and len(path) == 2


def test_map2_square_by_hand():
    # around [4,6]^2 through (4,6) and (6,6): 2 sqrt(2^2 + 1^2) + 2
    cost, path = shortest_path(_map([([4, 4], [6, 6])]))
    assert math.isclose(cost, 2 * math.sqrt(5) + 2, rel_tol=1e-12)
    assert len(path) == 4 and abs(path[1][1] - 5) == 1


def test_map3_maze_by_hand():
    # corners (26,47) (30,47) (48,13) (52,13) (70,47) (74,47):
    # 2 sqrt(16^2 + 17^2) + 2 sqrt(18^2 + 34^2) + 3 * 4
    hand = 2 * math.sqrt(16**2 + 17**2) + 2 * math.sqrt(18**2 + 34**2) + 12
    cost, path = shortest_path(get_problem("maze2d"))
    assert math.isclose(cost, hand, rel_tol=1e-12) and math.isclose(cost, 135.632, abs_tol=1e-3)
    assert len(path) == 8


def test_two_boxes_choose_the_gap():
    # boxes leave a gap on y in [4, 6] at x in [4, 6]; straight line y = 5 passes through it
    cost, _ = shortest_path(_map([([4, 0], [6, 4]), ([4, 6], [6, 10])]))
    assert cost == 6.0
    # a wall with a gap off the line: through the nearest gap corner pair
    cost, _ = shortest_path(_map([([4, 0], [6, 7]), ([4, 8], [6, 10])]))
    assert math.isclose(cost, 2 * math.sqrt(2**2 + 2**2) + 2)


def test_matches_closed_form_on_every_2d_instance():
    names = {n for split in ("tune", "report") for n in list_problems(split) if n[:2] in ("C1", "C2")}
    assert len(names) == 150                                   # (4 gaps + 6 widths) * 15 seeds
    for name in sorted(names) + ["maze2d"]:
        p = get_problem(name)
        assert math.isclose(reference_cost(p)[0], closed_form_cstar(p), rel_tol=1e-12), name


def test_c3_falls_back_to_cmin_and_disconnected_is_inf():
    p = get_problem("C3_d3_s100")
    assert reference_cost(p) == (p.c_min, "cmin")
    wall = _map([([4, 0], [6, 10])])
    assert shortest_path(wall)[0] == math.inf
    assert dijkstra([[], []], 0, 1) == (math.inf, [])


def test_segment_interior_test_and_touching_boxes():
    lo, hi = np.array([0.0, 0.0]), np.array([1.0, 1.0])
    assert enters_interior(np.array([-1, 0.5]), np.array([2, 0.5]), lo, hi)
    assert not enters_interior(np.array([-1, 1.0]), np.array([2, 1.0]), lo, hi)    # along a face
    assert not enters_interior(np.array([0.0, 2.0]), np.array([2.0, 0.0]), lo, hi)  # corner (1,1)
    # two boxes sharing a face form one wall: no path between them
    assert shortest_path(_map([([4, 0], [6, 5]), ([4, 5], [6, 10])]))[0] == math.inf
    # a box on the border leaves no passage along the border
    assert math.isclose(shortest_path(_map([([4, 0], [6, 6])]))[0], 2 * math.sqrt(4 + 1) + 2)

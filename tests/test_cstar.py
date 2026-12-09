"""Tests for sbp.env.cstar: closed-form c* of C1, C2, maze2d and the paths reaching it."""

import heapq
import math

import numpy as np
import pytest

from sbp.env import generators as gen
from sbp.env.certificate import segment_free
from sbp.env.collision import CollisionChecker
from sbp.env.cstar import closed_form_cstar, witness_path

NAMES_2D = [n for n in gen.list_problems("tune") + gen.list_problems("report")
            if n.startswith(("C1", "C2"))] + ["maze2d"]
MARGIN = 1e-6


def _len(P):
    return float(np.linalg.norm(np.diff(P, axis=0), axis=1).sum())


@pytest.mark.parametrize("name", NAMES_2D)
def test_closed_form_matches_witness(name):
    p = gen.get_problem(name)
    c = closed_form_cstar(p)
    exact = witness_path(p)                       # the infimum path touches obstacle corners
    assert abs(_len(exact) - c) <= 1e-9 * c
    assert np.array_equal(exact[0], p.start) and np.array_equal(exact[-1], p.goal)
    free = witness_path(p, MARGIN)                # moved off the corners: collision-free
    assert c < _len(free) <= c + 20 * MARGIN
    chk = CollisionChecker(p, gen._load_config()["delta"][p.meta["cls"]])
    assert all(segment_free(p, free[i], free[i + 1]) for i in range(len(free) - 1))
    assert all(chk.is_motion_valid(free[i], free[i + 1]) for i in range(len(free) - 1))


def test_c2_independent_of_scale():
    cfg = gen._load_config()["C2"]
    for s in cfg["tune_seeds"][:3]:
        values = {closed_form_cstar(gen.center_block(r, s)) for r in cfg["width_ratios"]}
        assert len(values) == 1


def test_maze():
    p = gen.get_problem("maze2d")
    c = closed_form_cstar(p)
    assert c == pytest.approx(2 * math.hypot(16, 17) + 2 * math.hypot(18, 34) + 12, abs=1e-12)
    assert c == pytest.approx(135.632, abs=1e-3)
    xs, ys = np.meshgrid(np.linspace(p.lo[0], p.hi[0], 101), np.linspace(p.lo[1], p.hi[1], 101))
    X = np.column_stack([xs.ravel(), ys.ravel()])
    s = np.linalg.norm(X - p.start, axis=1) + np.linalg.norm(X - p.goal, axis=1)
    assert s.max() <= c                            # the whole map lies in the informed set E(c*)


def test_lower_bound_sanity():
    for name in NAMES_2D:
        p = gen.get_problem(name)
        c = closed_form_cstar(p)
        assert c > p.c_min                         # every class blocks the straight line
        if name.startswith("C1"):
            assert c >= 2 * math.hypot(28, 5) + 4 - 1e-12    # gap edge >= 5 from y = 50


def test_other_class_raises():
    with pytest.raises(ValueError):
        closed_form_cstar(gen.get_problem("C3_d3_s100"))
    with pytest.raises(ValueError):
        witness_path(gen.get_problem("C1_gap0.03_s100"), -1.0)


VG_EPS = 1e-7


def _visibility_graph_cost(p, eps=VG_EPS):
    """Independent oracle: shortest start-goal path through box corners pushed eps outward.

    Shares no code with sbp.env.cstar. Every edge is checked with the exact segment test, so the
    path found is collision-free (its length is >= c*), and its corners lie within eps*sqrt(2)
    of the corners of the optimal path. Corners outside X (walls that touch the map boundary)
    are dropped, so no edge can run along a box face lying on the boundary.
    """
    nodes = [np.asarray(p.start, dtype=float), np.asarray(p.goal, dtype=float)]
    for o in p.obstacles:
        for cx in (o.lo[0] - eps, o.hi[0] + eps):
            for cy in (o.lo[1] - eps, o.hi[1] + eps):
                x = np.array([cx, cy])
                if np.all(x > p.lo) and np.all(x < p.hi):
                    nodes.append(x)
    dist = [math.inf] * len(nodes)
    dist[0], heap = 0.0, [(0.0, 0)]
    while heap:
        d, u = heapq.heappop(heap)
        if d > dist[u]:
            continue
        for v in range(len(nodes)):
            if v != u and segment_free(p, nodes[u], nodes[v]):
                nd = d + float(np.linalg.norm(nodes[u] - nodes[v]))
                if nd < dist[v]:
                    dist[v] = nd
                    heapq.heappush(heap, (nd, v))
    return dist[1]


@pytest.mark.parametrize("name", NAMES_2D)
def test_closed_form_matches_independent_visibility_graph(name):
    p = gen.get_problem(name)
    c, vg = closed_form_cstar(p), _visibility_graph_cost(p)
    assert vg >= c - 1e-9            # a feasible path cannot beat c*: the formula is not too large
    assert vg <= c + 10 * VG_EPS     # and the formula is not too small

"""FCITLite: graph optimality against an independent Dijkstra, laziness, budgets, invariants."""

import math

import networkx as nx
import numpy as np
import pytest

from sbp.core.types import Box, Planner, Problem, check_result
from sbp.env.collision import CollisionChecker
from sbp.env.cstar import closed_form_cstar
from sbp.env.generators import get_problem
from sbp.extensions.fcit_lite import FCITLite

DELTA = {"C1": 0.5, "C2": 0.5, "C3": 1.0, "maze2d": 0.5}


def _planner(p, seed=0, delta=None, **kw):
    delta = DELTA.get(p.name.split("_")[0], 0.5) if delta is None else delta
    return FCITLite(p, CollisionChecker(p, delta), np.random.default_rng(seed), **kw)


def _empty(d=2):
    lo, hi = np.zeros(d), np.full(d, 100.0)
    return Problem("empty", d, lo, hi, np.full(d, 10.0), np.full(d, 90.0), 5.0, [], 0)


def _graph_optimum(p, X, delta):
    """Shortest start-goal cost over ALL valid edges of the complete graph (own checker)."""
    chk = CollisionChecker(p, delta)
    G = nx.Graph()
    G.add_nodes_from(range(len(X)))
    for i in range(len(X)):
        for j in range(i + 1, len(X)):
            if chk.is_motion_valid(X[i], X[j]):
                G.add_edge(i, j, weight=float(np.linalg.norm(X[i] - X[j])))
    try:
        return nx.dijkstra_path_length(G, 0, 1)
    except nx.NetworkXNoPath:
        return math.inf


def test_follows_planner_protocol():
    assert isinstance(_planner(_empty()), Planner)


@pytest.mark.parametrize("d", [2, 3, 4])
def test_empty_space_is_solved_exactly_without_samples(d):
    p = _empty(d)
    r = _planner(p).solve(max_samples=1000)
    assert r.success and r.cost == pytest.approx(p.c_min, rel=1e-12)
    assert r.n_samples == 0 and len(r.path) == 2 and r.extra["optimal"]
    assert check_result(r, p) == []


@pytest.mark.parametrize("name", ["C1_gap0.05_s0", "C2_w2_s1", "C2_w1_s3", "C3_d3_s0", "C3_d4_s2", "maze2d"])
@pytest.mark.parametrize("seed", [0, 1])
def test_cost_is_the_shortest_path_of_the_complete_graph(name, seed):
    p = get_problem(name)
    pl = _planner(p, seed, batch_size=25)
    r = pl.solve(max_samples=110)
    ref = _graph_optimum(p, pl.states, pl.checker.delta)
    assert check_result(r, p) == []
    if math.isinf(ref):
        assert not r.success
    else:
        assert r.cost == pytest.approx(ref, rel=1e-9)


@pytest.mark.parametrize("name", ["C1_gap0.05_s0", "C2_w2_s0", "C3_d3_s0", "C3_d4_s0"])
def test_solves_the_three_classes(name):
    p = get_problem(name)
    pl = _planner(p, 3)
    r = pl.solve(max_samples=600)
    assert r.success and check_result(r, p) == []
    fresh = CollisionChecker(p, pl.checker.delta)
    assert fresh.is_state_valid(r.path[0])
    assert all(fresh.is_motion_valid(a, b) for a, b in zip(r.path, r.path[1:]))


def test_cost_approaches_the_optimum():
    p = get_problem("C2_w2_s0")
    gap = [_planner(p, 5).solve(max_samples=n).cost / closed_form_cstar(p) - 1 for n in (100, 700)]
    assert gap[1] < gap[0] and gap[1] < 0.02


def test_every_edge_is_checked_at_most_once_and_lazily(monkeypatch):
    p = get_problem("C2_w2_s0")
    pl = _planner(p, 0, batch_size=30)
    seen = []
    orig = pl.checker.is_motion_valid
    monkeypatch.setattr(pl.checker, "is_motion_valid",
                        lambda a, b: (seen.append(frozenset((a.tobytes(), b.tobytes()))), orig(a, b))[1])
    r = pl.solve(max_samples=300)
    n = len(pl.states)
    assert len(seen) == len(set(seen)) == r.extra["edges_checked"] == r.n_motion_checks
    assert len(seen) < 0.2 * n * (n - 1) / 2


def test_n_samples_counts_rejected_states_and_budget_is_exact():
    p = get_problem("C3_d3_s0")
    pl = _planner(p, 0, batch_size=40)
    r = pl.solve(max_samples=130)
    assert r.n_samples == 130
    assert r.n_nodes == len(pl.states) < 132          # some samples fell in obstacles
    chk = CollisionChecker(p, 1.0)
    assert all(chk.is_state_valid(x) for x in pl.states)


def test_same_seed_same_result_and_solve_can_be_repeated():
    p = get_problem("C1_gap0.05_s0")
    a, b = (_planner(p, 7).solve(max_samples=300) for _ in range(2))
    assert np.array_equal(a.path, b.path) and a.n_state_checks == b.n_state_checks
    pl = _planner(p, 7)
    r1 = pl.solve(max_samples=300)
    r2 = pl.solve(max_samples=100)                     # state is reset, counters are differences
    assert check_result(r2, p) == [] and r2.n_samples == 100 and r2.n_nodes <= 102
    assert r1.n_state_checks + r2.n_state_checks == pl.checker.n_state_checks
    assert r1.n_motion_checks + r2.n_motion_checks == pl.checker.n_motion_checks


@pytest.mark.parametrize("batch_size", [100, 4000])    # 4000: the budget ends inside a search
def test_time_budget_stops_the_run(batch_size):
    p = get_problem("C1_gap0.02_s0")
    r = _planner(p, 0, batch_size=batch_size).solve(time_budget=0.3)
    assert 0.25 < r.time_total < 1.0 and check_result(r, p) == []


def test_unsolvable_problem_fails_cleanly():
    wall = Box([48.0, 0.0], [52.0, 100.0])
    p = Problem("blocked", 2, [0, 0], [100, 100], [20, 50], [80, 50], 5.0, [wall], 0)
    r = _planner(p).solve(max_samples=60)
    assert not r.success and r.trace == [] and check_result(r, p) == []


def test_invalid_start_fails_cleanly():
    p = Problem("bad", 2, [0, 0], [100, 100], [20, 50], [80, 50], 5.0, [Box([15, 45], [25, 55])], 0)
    r = _planner(p).solve(max_samples=60)
    assert not r.success and r.n_samples == 0


@pytest.mark.parametrize("kw", [{"batch_size": 0}, {"batch_size": 2.5}, {"mode": "nope"}])
def test_bad_parameters(kw):
    with pytest.raises(ValueError):
        _planner(_empty(), **kw)


@pytest.mark.parametrize("kw", [{}, {"time_budget": 0}, {"max_samples": 0}, {"time_budget": math.nan}])
def test_bad_budget(kw):
    with pytest.raises(ValueError):
        _planner(_empty()).solve(**kw)

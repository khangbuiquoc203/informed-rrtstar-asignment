"""RRT*: convergence on an empty map, Result invariants, tree invariants, RRT special case."""

import math

import numpy as np
import pytest

from sbp.core.types import Planner, Problem, check_result
from sbp.env.collision import CollisionChecker
from sbp.env.generators import get_problem
from sbp.planners.rrt_star import RRTStar, estimate_free_volume, gamma_threshold, unit_ball_volume

CASES = [("C1_gap0.05_s0", 0.5, 5.0), ("C2_w4_s0", 0.5, 5.0), ("C3_d3_s0", 1.0, 10.0),
         ("C3_d4_s0", 1.0, 10.0)]


def _empty(d=2):
    return Problem(name=f"empty{d}", dim=d, lo=[0.0] * d, hi=[100.0] * d,
                   start=[20.0] + [50.0] * (d - 1), goal=[80.0] + [50.0] * (d - 1),
                   goal_radius=5.0, obstacles=[], seed=0)


def _run(case, n, seed=0, **kw):
    name, delta, eta = case
    p = get_problem(name)
    chk = CollisionChecker(p, delta)
    pl = RRTStar(p, chk, np.random.default_rng(seed), eta=eta, **kw)
    return p, chk, pl, pl.solve(max_samples=n)


def test_empty_map_20000_samples_within_one_percent():
    """Done-criterion of HA2: empty map, 20 000 samples, cost <= 1.01 c_min."""
    p = _empty(2)
    r = RRTStar(p, CollisionChecker(p, 0.5), np.random.default_rng(0), eta=10.0).solve(
        max_samples=20_000)
    assert r.success and check_result(r, p) == []
    assert r.cost <= 1.01 * p.c_min


@pytest.mark.parametrize("case", CASES)
def test_result_and_tree_invariants(case):
    p, chk, pl, r = _run(case, 1500)
    assert r.success and check_result(r, p) == []
    assert pl.tree.check_invariants() == []
    assert r.n_samples == 1500 and r.n_nodes == len(pl.tree)
    assert r.n_state_checks == chk.n_state_checks and r.n_motion_checks == chk.n_motion_checks
    # every edge of the returned path passes the checker (counted on a fresh checker)
    fresh = CollisionChecker(p, chk.delta)
    assert all(fresh.is_motion_valid(a, b) for a, b in zip(r.path[:-1], r.path[1:]))
    # the trace starts at the first solution and records the sample at which it happened
    assert r.trace[0][2] == r.checks_first and 1 <= r.trace[0][1] <= r.n_samples


def test_vertices_stay_within_eta_and_in_bounds():
    p, _, pl, _ = _run(CASES[0], 800)
    P, par = pl.tree.points, pl.tree.parent
    assert np.all(P >= p.lo) and np.all(P <= p.hi)
    # a vertex is created at most eta from its nearest vertex; rewiring keeps edges <= r <= eta
    assert np.all(pl.tree.edge[1:] <= pl.eta + 1e-9)
    assert np.all(par[1:] >= 0)


def test_same_seed_same_run_and_kdtree_equals_brute():
    _, _, _, a = _run(CASES[1], 2000, seed=3)
    _, _, _, b = _run(CASES[1], 2000, seed=3)
    assert a.success and np.array_equal(a.path, b.path) and a.trace[0][1:] == b.trace[0][1:]
    _, _, _, c = _run(CASES[1], 2000, seed=3, nn="brute")
    assert np.array_equal(a.path, c.path) and a.n_state_checks == c.n_state_checks


def test_cost_never_increases_and_improves_with_samples():
    p, _, _, r = _run(CASES[1], 3000, seed=1)
    costs = [row[3] for row in r.trace]
    assert all(b < a for a, b in zip(costs, costs[1:]))
    assert r.cost <= costs[0]


def test_rrt_and_rrt_star_add_the_same_vertices():
    """Same seed: RRT* changes edges only, so its vertex sequence is RRT's (hence RRT*
    inherits RRT's probabilistic completeness, Karaman & Frazzoli 2011)."""
    _, _, a, _ = _run(CASES[2], 1200, seed=4)
    _, _, b, _ = _run(CASES[2], 1200, seed=4, rewire=False)
    assert np.array_equal(a.tree.points, b.tree.points)
    assert np.array_equal(a.goal_parents, b.goal_parents)
    assert a.n_near_total >= len(a.tree) - 1 and a.n_subtree_updates >= a.n_rewires > 0


def test_rrt_special_case():
    p, _, pl, r = _run(CASES[0], 1500, rewire=False)
    assert pl.name == "RRT" and r.planner == "RRT" and r.extra["n_rewires"] == 0
    assert check_result(r, p) == [] and pl.tree.check_invariants() == []
    # in RRT every vertex hangs from the vertex nearest to its sample: no rewiring at all
    _, _, pl2, r2 = _run(CASES[0], 1500)
    assert r2.extra["n_rewires"] > 0


def test_knn_mode_and_exponent():
    p, _, pl, r = _run(CASES[2], 1200, neighbours="knn")
    assert r.success and check_result(r, p) == [] and r.extra["k_final"] >= 1
    n = len(pl.tree) + 1
    assert r.extra["k_final"] == math.ceil(pl.k_rrt * math.log(n))
    _, _, pl3, r3 = _run(CASES[2], 400, radius_exponent=0.5)
    assert pl3.radius_exponent == 0.5 and r3.extra["radius_exponent"] == 0.5


def test_default_gamma_and_radius_formula():
    p = get_problem("C1_gap0.05_s0")
    pl = RRTStar(p, CollisionChecker(p, 0.5), np.random.default_rng(0))
    # (2 (1 + 1/2) 100^2 / pi)^(1/2) = 97.7205..., times the default factor 1.1
    assert math.isclose(pl.gamma, 1.1 * math.sqrt(3.0 * 1e4 / math.pi), rel_tol=1e-12)
    assert math.isclose(pl.eta, 0.2 * math.hypot(100.0, 100.0))
    r, _ = pl.near_count(1000)
    assert math.isclose(r, min(pl.gamma * math.sqrt(math.log(1000) / 1000), pl.eta))
    assert math.isclose(unit_ball_volume(3), 4.0 / 3.0 * math.pi)


def test_time_budget_and_errors():
    p = get_problem("C2_w4_s0")
    args = p, CollisionChecker(p, 0.5), np.random.default_rng(0)
    pl = RRTStar(*args, eta=5.0)
    assert isinstance(pl, Planner)
    r = pl.solve(time_budget=0.2)
    assert r.time_total >= 0.2 and check_result(r, p) == []
    for bad in ({}, {"max_samples": 0}, {"time_budget": -1.0}, {"max_samples": 1.5}):
        with pytest.raises(ValueError):
            pl.solve(**bad)
    for bad in ({"neighbours": "all"}, {"nn": "ball"}, {"eta": 0.0}, {"gamma": -1.0},
                {"rewire": 1}):
        with pytest.raises(ValueError):
            RRTStar(*args, **bad)


def test_stop_cost_ends_the_run_at_the_target():
    p, _, _, full = _run(CASES[1], 3000, seed=2)
    target = full.trace[len(full.trace) // 2][3]
    _, _, _, r = _run(CASES[1], 3000, seed=2, stop_cost=target)
    assert r.extra["reached_stop_cost"] and r.cost <= target and r.n_samples < 3000
    assert [x[1:] for x in r.trace] == [x[1:] for x in full.trace[: len(r.trace)]]
    assert check_result(r, p) == [] and not full.extra["reached_stop_cost"]


def test_failure_is_consistent():
    """Too few samples to reach the goal: success False and an empty trace."""
    p, _, _, r = _run(CASES[3], 5)
    assert not r.success and r.trace == [] and math.isinf(r.cost)
    assert check_result(r, p) == []


def test_on_iteration_sees_every_sample():
    seen = []
    p, _, pl, r = _run(CASES[0], 300, on_iteration=lambda pl: seen.append(pl.n_samples))
    assert seen == list(range(1, 301))


# ---------------------------------------------------------------- HA3: Theorem 38 threshold

@pytest.mark.parametrize("d, vol, hand", [
    (2, 1e4, 97.7205),    # sqrt(3 * 10^4 / pi) = sqrt(9549.297)
    (3, 1e6, 86.0254),    # (2 (4/3) 10^6 / (4 pi / 3))^(1/3) = (2 * 10^6 / pi)^(1/3) = 636619.8^(1/3)
    (4, 1e8, 84.3660),    # (2.5 * 10^8 / (pi^2 / 2))^(1/4) = (5.06606 * 10^7)^(1/4)
])
def test_gamma_threshold_matches_hand_values(d, vol, hand):
    assert math.isclose(gamma_threshold(d, vol), hand, rel_tol=1e-5)


def test_gamma_threshold_monotone_and_errors():
    assert gamma_threshold(2, 9620.0) < gamma_threshold(2, 1e4)
    for bad in ((0, 1.0), (2, 0.0), (2, -1.0), (True, 1.0), (2, math.inf)):
        with pytest.raises(ValueError):
            gamma_threshold(*bad)


def test_free_volume_estimate_matches_hand_values():
    rng = np.random.default_rng(0)
    p = get_problem("C1_gap0.05_s0")             # wall 4 wide, 100 - 5 high: 10^4 - 380
    est, se = estimate_free_volume(p, rng, 200_000)
    assert abs(est - 9620.0) < 4 * se and se < 20.0
    p = get_problem("C2_w4_s0")                  # L = 160, block w x 20
    w = p.meta["block_w"]
    est, se = estimate_free_volume(p, rng, 200_000)
    assert abs(est - (160.0 ** 2 - 20.0 * w)) < 4 * se
    est, se = estimate_free_volume(_empty(3), rng, 1000)
    assert est == 1e6 and se == 0.0


def test_free_volume_estimate_does_not_count_checks_and_feeds_gamma():
    p = get_problem("C3_d3_s0")
    chk = CollisionChecker(p, 1.0)
    est, se = estimate_free_volume(p, np.random.default_rng(1), 50_000)
    occ = p.meta["occupancy"]
    assert abs(est / 1e6 - (1.0 - occ)) < 4 * math.hypot(se / 1e6, p.meta["occupancy_se"])
    assert chk.n_state_checks == 0
    pl = RRTStar(p, chk, np.random.default_rng(0), free_volume=est, gamma_factor=1.0)
    assert math.isclose(pl.gamma, gamma_threshold(3, est))
    assert pl.gamma < RRTStar(p, chk, np.random.default_rng(0), gamma_factor=1.0).gamma


def test_goal_edge_is_collision_checked():
    """A thin wall inside the goal ball: a vertex in front of it is within goal_radius but does
    not see the goal, so the goal edge must be checked or the path crosses the wall."""
    from sbp.core.types import Box
    p = Problem(name="wall-at-goal", dim=2, lo=[0.0, 0.0], hi=[100.0, 100.0], start=[20.0, 50.0],
                goal=[80.0, 50.0], goal_radius=20.0,
                obstacles=[Box(lo=[74.0, 35.0], hi=[75.0, 65.0])], seed=0)
    for seed in range(5):
        r = RRTStar(p, CollisionChecker(p, 0.5), np.random.default_rng(seed), eta=5.0) \
            .solve(max_samples=1500)
        assert r.success and check_result(r, p) == []
        fresh = CollisionChecker(p, 0.5)
        assert all(fresh.is_motion_valid(a, b) for a, b in zip(r.path[:-1], r.path[1:]))

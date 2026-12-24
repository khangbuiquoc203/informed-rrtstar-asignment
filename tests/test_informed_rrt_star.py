"""Informed RRT*: same tree as RRT* until the first solution, informed samples afterwards."""

import math

import numpy as np
import pytest

pytest.importorskip("sbp.planners.rrt_star")

from sbp.core.types import Planner, check_result  # noqa: E402
from sbp.env.collision import CollisionChecker  # noqa: E402
from sbp.env.generators import get_problem  # noqa: E402
from sbp.planners.informed_rrt_star import InformedRRTStar  # noqa: E402
from sbp.planners.rrt_star import RRTStar  # noqa: E402
from sbp.sampling.informed import in_informed_set  # noqa: E402

CASES = [("C1_gap0.05_s0", 0.5, 5.0), ("C2_w4_s0", 0.5, 5.0), ("C3_d3_s0", 1.0, 10.0)]


def _run(cls, case, n, seed=0, **kw):
    name, delta, eta = case
    p = get_problem(name)
    pl = cls(p, CollisionChecker(p, delta), np.random.default_rng(seed), eta=eta, **kw)
    log, orig = [], pl._sample

    def spy():
        c = pl.best_cost
        x = orig()
        log.append((c, x))
        return x

    pl._sample = spy
    return p, pl.solve(max_samples=n), log


@pytest.mark.parametrize("case", CASES)
def test_uniform_mode_is_rrt_star(case):
    p, a, _ = _run(RRTStar, case, 1500)
    _, b, _ = _run(InformedRRTStar, case, 1500, mode="uniform")
    assert np.array_equal(a.path, b.path) and a.cost == b.cost
    assert (a.n_nodes, a.n_state_checks, a.n_motion_checks) == (b.n_nodes, b.n_state_checks, b.n_motion_checks)
    assert b.extra["sampler_draws"] == 0


@pytest.mark.parametrize("case", CASES)
@pytest.mark.parametrize("mode", ["direct", "rejection", "auto"])
def test_same_until_first_solution_then_informed(case, mode):
    p, a, la = _run(RRTStar, case, 2500)
    _, b, lb = _run(InformedRRTStar, case, 2500, mode=mode)
    assert b.success and check_result(b, p) == []
    assert a.checks_first == b.checks_first and a.trace[0][1:] == b.trace[0][1:]
    first = b.trace[0][1]
    assert all(np.array_equal(x, y) for (_, x), (_, y) in zip(la[:first], lb[:first]))
    after = [(c, x) for c, x in lb if math.isfinite(c)]
    assert len(after) == b.n_samples - first > 0
    assert all(in_informed_set(x, p.start, p.goal, c)[0] for c, x in after)
    assert b.extra["sampler_draws"] >= len(after)


def test_protocol_name_and_bad_mode():
    p = get_problem("C1_gap0.05_s0")
    args = p, CollisionChecker(p, 0.5), np.random.default_rng(0)
    pl = InformedRRTStar(*args)
    assert isinstance(pl, Planner) and pl.mode == "direct" and pl.name == "InformedRRTstar"
    with pytest.raises(ValueError):
        InformedRRTStar(*args, mode="nope")


def test_tree_is_not_pruned():
    """The class keeps every vertex (no pruning, unlike OMPL's default; see the module docstring):
    after the solution improves, vertices with |v - start| + |v - goal| > c stay in the tree."""
    name, delta, eta = CASES[1]
    p = get_problem(name)
    pl = InformedRRTStar(p, CollisionChecker(p, delta), np.random.default_rng(0), eta=eta)
    r = pl.solve(max_samples=2000)
    assert r.success and r.n_nodes == len(pl.tree)
    pts = pl.tree.points
    f = np.linalg.norm(pts - p.start, axis=1) + np.linalg.norm(pts - p.goal, axis=1)
    assert np.sum(f > r.cost) > 0


@pytest.mark.parametrize("mode", ["direct", "auto"])
def test_same_seed_same_result(mode):
    _, a, _ = _run(InformedRRTStar, CASES[1], 1500, seed=7, mode=mode)
    _, b, _ = _run(InformedRRTStar, CASES[1], 1500, seed=7, mode=mode)
    assert a.success and b.success
    assert np.array_equal(a.path, b.path) and a.cost == b.cost
    assert (a.n_nodes, a.n_state_checks, a.n_motion_checks) == (b.n_nodes, b.n_state_checks, b.n_motion_checks)
    assert a.extra["sampler_draws"] == b.extra["sampler_draws"]


def test_stop_cost_halts_early():
    name, delta, eta = CASES[1]
    p = get_problem(name)
    full = InformedRRTStar(p, CollisionChecker(p, delta), np.random.default_rng(3), eta=eta).solve(max_samples=2500)
    assert full.success
    target = full.cost * 1.05
    early = InformedRRTStar(
        p, CollisionChecker(p, delta), np.random.default_rng(3), eta=eta, stop_cost=target
    ).solve(max_samples=2500)
    assert early.success and check_result(early, p) == []
    assert early.cost <= target and early.n_samples < full.n_samples

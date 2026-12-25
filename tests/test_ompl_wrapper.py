"""Tests for the OMPL baseline (sbp.baselines.ompl_planners).

Skipped where OMPL is not installed (Windows, the main CI job). The OMPL CI job sets
SBP_REQUIRE_OMPL=1 so that a missing OMPL fails instead of silently skipping everything.
"""

import os

import numpy as np
import pytest
import yaml

if os.environ.get("SBP_REQUIRE_OMPL") == "1":
    import ompl  # noqa: F401  (must be importable in the OMPL job)
else:
    pytest.importorskip("ompl")

from sbp.baselines.ompl_planners import OMPLPlanner  # noqa: E402
from sbp.bench.runner import load_config, load_runs, run_config, strip_time  # noqa: E402
from sbp.core.types import Box, Problem, check_result  # noqa: E402
from sbp.env import generators as gen  # noqa: E402
from sbp.env.collision import CollisionChecker  # noqa: E402

PLANNERS = ["RRTConnect", "RRTstar", "InformedRRTstar"]


def _checker(problem):
    return CollisionChecker(problem, gen._load_config()["delta"][problem.meta.get("cls", "C1")])


def _first(prefix):
    return next(n for n in gen.list_problems("report") if n.startswith(prefix))


def _solve(name, problem, seed, checker=None, **kw):
    checker = checker or _checker(problem)
    planner = OMPLPlanner(problem, checker, np.random.default_rng(seed), name=name)
    return planner, planner.solve(**kw), checker


def _path_valid(problem, path):
    c = _checker(problem)
    return c.is_state_valid(path[0]) and all(
        c.is_motion_valid(path[j], path[j + 1]) for j in range(len(path) - 1))


def test_rrtconnect_solves_c1():
    p = gen.get_problem("C1_gap0.05_s100")
    _, res, _ = _solve("RRTConnect", p, 1, time_budget=5.0)
    assert res.success
    assert check_result(res, p) == []
    assert np.allclose(res.path[0], p.start, atol=1e-6) and np.allclose(res.path[-1], p.goal, atol=1e-6)
    assert _path_valid(p, res.path)
    assert res.n_samples == -1 and len(res.trace) == 1
    assert res.n_state_checks > 0 and res.n_motion_checks > 0


@pytest.mark.parametrize("prefix", ["C1_gap0.03", "C2_w1_", "C3_d3", "C3_d4"])
@pytest.mark.parametrize("name", PLANNERS)
def test_accounting_identity(prefix, name):
    """Every counted check comes from the state callback or from the shared motion check."""
    p = gen.get_problem(_first(prefix))
    chk = _checker(p)
    tally = {"state": 0, "motion": 0, "motion_checks": 0}
    state_fn, motion_fn = chk.is_state_valid, chk.is_motion_valid

    def state(x):
        tally["state"] += 1
        return state_fn(x)

    def motion(a, b):
        before = chk.n_state_checks
        ok = motion_fn(a, b)
        tally["motion"] += 1
        tally["motion_checks"] += chk.n_state_checks - before
        return ok

    chk.is_state_valid, chk.is_motion_valid = state, motion
    _, res, _ = _solve(name, p, 2, checker=chk, time_budget=0.5)
    assert res.n_state_checks == tally["state"] + tally["motion_checks"]
    assert res.n_motion_checks == tally["motion"] > 0
    assert check_result(res, p) == []


def test_same_seed_same_result():
    p = gen.get_problem("C1_gap0.03_s100")
    _, a, _ = _solve("RRTConnect", p, 11, time_budget=5.0)
    _, b, _ = _solve("RRTConnect", p, 11, time_budget=5.0)
    assert a.success and np.array_equal(a.path, b.path) and a.n_state_checks == b.n_state_checks
    _, a, _ = _solve("RRTstar", p, 11, max_samples=300)
    _, b, _ = _solve("RRTstar", p, 11, max_samples=300)
    assert a.cost == b.cost and a.n_state_checks == b.n_state_checks


def test_same_seed_same_result_in_another_process(tmp_path):
    """The runner starts one process per run, so equal rows mean that an OMPL run depends on its
    seed only and not on the process (Remark 2 of reports/ompl/theory.md)."""
    cfg = {"name": "t", "runs": 2, "budget": {"max_samples": 400, "time_budget": 60}, "timeout": 120,
           "workers": 2, "instances": ["C1_gap0.05_s100", "C2_w2_s100", "C3_d4_s100"],
           "planners": [{"label": "OMPL-RRTConnect", "budget": {"max_samples": None, "time_budget": 60}},
                        {"label": "OMPL-RRTstar"}, {"label": "OMPL-InformedRRTstar"}]}
    path = tmp_path / "cfg.yaml"
    path.write_text(yaml.safe_dump(cfg), encoding="utf-8")
    a, b = (load_runs(run_config(load_config(path), out=tmp_path / f"{k}.jsonl", quiet=True)) for k in "ab")
    assert len(a) == 3 * 3 * 2 and all(r["error"] is None and r["violations"] == [] for r in a + b)
    assert any(r["success"] for r in a if r["label"] == "OMPL-InformedRRTstar")
    assert [strip_time(r) for r in a] == [strip_time(r) for r in b]


@pytest.mark.parametrize("name", ["RRTstar", "InformedRRTstar"])
def test_rrtstar_trace_and_samples(name):
    p = gen.get_problem("C2_w1_s100")
    _, res, _ = _solve(name, p, 3, max_samples=500)
    assert res.success and res.n_samples == 500
    t = [r[0] for r in res.trace]
    c = [r[3] for r in res.trace]
    assert all(x <= y for x, y in zip(t, t[1:])) and all(x > y for x, y in zip(c, c[1:]))
    assert abs(c[-1] - res.cost) <= 1e-9 * res.cost
    assert (res.trace[0][0], res.trace[0][2]) == (res.t_first, res.checks_first)
    assert check_result(res, p) == []
    assert _path_valid(p, res.path)


def test_infeasible_reports_failure():
    p0 = gen.get_problem("C1_gap0.05_s100")
    closed = Problem(name="closed", dim=2, lo=p0.lo, hi=p0.hi, start=p0.start, goal=p0.goal,
                     goal_radius=p0.goal_radius, seed=0, meta={"cls": "C1"},
                     obstacles=(Box(np.array([45.0, 0.0]), np.array([55.0, 100.0])),))
    _, res, _ = _solve("RRTConnect", closed, 1, time_budget=0.5)
    assert not res.success and res.path.shape[0] == 0
    assert res.cost == float("inf") and res.checks_first == -1
    assert check_result(res, closed) == []


def test_bad_arguments():
    p = gen.get_problem("C1_gap0.05_s100")
    chk, rng = _checker(p), np.random.default_rng(0)
    with pytest.raises(ValueError):
        OMPLPlanner(p, chk, rng, name="PRM")
    with pytest.raises(ValueError):
        OMPLPlanner(p, chk, rng, name="RRTConnect").solve()
    with pytest.raises(ValueError):
        OMPLPlanner(p, chk, rng, name="RRTConnect").solve(max_samples=100)
    with pytest.raises(ValueError):
        OMPLPlanner(p, chk, rng, name="RRTConnect", step=3.0)


def test_last_valid_overload_raises():
    p = gen.get_problem("C1_gap0.05_s100")
    planner, res, _ = _solve("RRTConnect", p, 1, time_budget=1.0)
    with pytest.raises(NotImplementedError):
        planner._motion_validator.checkMotion(None, None, None)


@pytest.mark.parametrize("name", PLANNERS)
def test_n_nodes_positive(name):
    p = gen.get_problem("C2_w1_s100")
    kw = {"time_budget": 1.0} if name == "RRTConnect" else {"max_samples": 200}
    _, res, _ = _solve(name, p, 4, **kw)
    assert res.n_nodes > 0


def test_rrtconnect_t_first_is_solve_time():
    # t_first is taken when OMPL's solve returns, not after copying the path and the tree out.
    p = gen.get_problem("C1_gap0.03_s100")
    _, res, _ = _solve("RRTConnect", p, 2, time_budget=5.0)
    assert res.success
    assert res.trace[0][0] == res.t_first and res.trace[0][2] == res.checks_first
    assert 0 < res.t_first < res.time_total
    assert res.checks_first == res.n_state_checks

"""Tests for sbp.core.types: Box, Problem, Result (JSON round trip) and check_result (I1–I3)."""

from __future__ import annotations

import copy
import json
import math

import numpy as np
import pytest

from sbp.core.types import Box, Planner, Problem, Result, check_result


# --------------------------------------------------------------------------- helpers
def make_problem(dim: int = 2, obstacles: list[Box] | None = None) -> Problem:
    return Problem(name=f"test_d{dim}", dim=dim, lo=[0.0] * dim, hi=[100.0] * dim,
                   start=[10.0] * dim, goal=[90.0] * dim, goal_radius=5.0,
                   obstacles=obstacles or [], seed=0, meta={"cls": "test"})


def make_result(p: Problem, n_mid: int = 3, seed: int = 0) -> Result:
    """A consistent successful Result: polyline start -> random points -> goal, cost = length."""
    rng = np.random.default_rng(seed)
    path = np.vstack([p.start, rng.uniform(p.lo, p.hi, size=(n_mid, p.dim)), p.goal])
    cost = float(np.linalg.norm(np.diff(path, axis=0), axis=1).sum())
    trace = [(0.10, 50, 400, cost * 1.3), (0.25, 120, 900, cost * 1.1), (0.40, 200, 1500, cost)]
    return Result(planner="Fake", problem=p.name, seed=seed, success=True, t_first=0.10,
                  checks_first=400, cost=cost, path=path, n_nodes=180, n_samples=200,
                  n_state_checks=1500, n_motion_checks=300, time_total=1.0, trace=trace)


def make_failure(p: Problem) -> Result:
    return Result(planner="Fake", problem=p.name, seed=0, success=False, t_first=math.inf,
                  checks_first=-1, cost=math.inf, path=np.empty((0, p.dim)), n_nodes=10,
                  n_samples=10, n_state_checks=80, n_motion_checks=10, time_total=1.0)


# --------------------------------------------------------------------------- Box
def test_box_contains_inside_boundary_outside():
    b = Box([0.0, 0.0], [1.0, 2.0])
    assert b.contains([0.5, 1.0])                      # inside
    assert b.contains([0.0, 2.0])                      # corner: closed box
    assert b.contains([1.0, 0.7])                      # on an edge
    assert not b.contains([1.0 + 1e-9, 0.5])           # just outside
    assert not b.contains([-0.1, 3.0])
    assert b.dim == 2 and b.volume() == pytest.approx(2.0)


def test_box_equality_and_hash():  # D1: a plain dataclass over arrays raises on == and is unhashable
    a, b, c = Box([0, 0], [1, 1]), Box([0.0, 0.0], [1.0, 1.0]), Box([0, 0], [1, 2])
    assert a == b and a != c
    assert hash(a) == hash(b)
    assert len({a, b, c}) == 2


def test_box_arrays_are_read_only_copies():  # D2: frozen must mean immutable
    lo = np.array([0.0, 0.0])
    b = Box(lo, [1.0, 1.0])
    lo[0] = 5.0                                         # caller's array is not shared
    assert b.lo[0] == 0.0
    with pytest.raises(ValueError):
        b.lo[0] = 9.0


@pytest.mark.parametrize("lo, hi", [([0, 0], [1]), ([2, 0], [1, 1]), ([0, np.nan], [1, 1])])
def test_box_rejects_bad_input(lo, hi):
    with pytest.raises(ValueError):
        Box(lo, hi)


def test_box_contains_rejects_wrong_dimension():
    with pytest.raises(ValueError):
        Box([0, 0], [1, 1]).contains([0.5, 0.5, 0.5])


# --------------------------------------------------------------------------- Problem
def test_problem_c_min_and_conversion():
    p = make_problem(dim=3)
    assert p.c_min == pytest.approx(80.0 * math.sqrt(3))
    assert p.start.dtype == np.float64 and not p.start.flags.writeable


def test_obstacle_arrays_empty_and_nonempty():
    p0 = make_problem(dim=4)
    LO, HI = p0.obstacle_arrays()
    assert LO.shape == (0, 4) and HI.shape == (0, 4)
    boxes = [Box([40, 0], [45, 60]), Box([60, 30], [70, 100])]
    LO, HI = make_problem(dim=2, obstacles=boxes).obstacle_arrays()
    assert LO.shape == (2, 2) and np.array_equal(LO[1], [60, 30]) and np.array_equal(HI[0], [45, 60])
    assert not LO.flags.writeable


def test_problem_equality():  # QK3 relies on this: same parameters + seed -> equal Problem
    boxes = [Box([40, 0], [45, 60])]
    assert make_problem(obstacles=boxes) == make_problem(obstacles=[Box([40, 0], [45, 60])])
    assert make_problem(obstacles=boxes) != make_problem(obstacles=[Box([40, 0], [46, 60])])


@pytest.mark.parametrize("kw", [
    {"lo": [0, 0], "hi": [0, 100]},                    # empty space
    {"start": [-1.0, 10.0]},                           # start outside the space
    {"goal": [10.0, 10.0, 10.0]},                      # wrong dimension
    {"goal_radius": 0.0},
    {"obstacles": [Box([0, 0, 0], [1, 1, 1])]},        # obstacle of another dimension
])
def test_problem_rejects_bad_input(kw):
    base = dict(name="bad", dim=2, lo=[0, 0], hi=[100, 100], start=[10, 10], goal=[90, 90],
                goal_radius=5.0, obstacles=[], seed=0)
    base.update(kw)
    with pytest.raises(ValueError):
        Problem(**base)


# --------------------------------------------------------------------------- Result / JSON
@pytest.mark.parametrize("success", [True, False])
def test_result_json_round_trip(success):  # D3: inf -> null keeps the JSONL standard JSON
    p = make_problem()
    r = make_result(p) if success else make_failure(p)
    text = json.dumps(r.to_dict(), allow_nan=False)    # raises if any inf / nan slipped through
    back = Result.from_dict(json.loads(text))
    assert back.to_dict() == r.to_dict()
    assert math.isinf(back.t_first) == (not success) and math.isinf(back.cost) == (not success)


def test_failure_serialises_inf_as_null():
    d = make_failure(make_problem()).to_dict()
    assert d["t_first"] is None and d["cost"] is None and d["path"] == []


def test_from_dict_ignores_runner_keys():
    p = make_problem()
    d = make_result(p).to_dict() | {"config": {"name": "smoke"}, "peak_mem_mb": 12.5}
    assert Result.from_dict(d).cost == pytest.approx(make_result(p).cost)


def test_planner_protocol_runtime_check():
    class Good:
        name = "good"
        def solve(self, time_budget=None, max_samples=None): ...

    class NoSolve:
        name = "bad"

    assert isinstance(Good(), Planner) and not isinstance(NoSolve(), Planner)


# --------------------------------------------------------------------------- check_result
@pytest.mark.parametrize("dim", [2, 3, 4])
def test_check_result_accepts_consistent_results(dim):
    p = make_problem(dim)
    for seed in range(20):
        assert check_result(make_result(p, seed=seed), p) == []
    assert check_result(make_failure(p), p) == []


def _set(attr, value):
    def f(r):
        setattr(r, attr, value)
    return f


def _shift_path_start(r):
    r.path = r.path.copy(); r.path[0] += 1.0


def _shift_path_end(r):
    r.path = r.path.copy(); r.path[-1] += 1.0


FAULTS = {  # name -> (mutation, invariant that must be reported)
    "t_first inf while success": (_set("t_first", math.inf), "I1"),
    "checks_first -1 while success": (_set("checks_first", -1), "I1"),
    "cost inf while success": (_set("cost", math.inf), "I1"),
    "empty path while success": (lambda r: setattr(r, "path", np.empty((0, 2))), "I1"),
    "checks_first > n_state_checks": (_set("n_state_checks", 10), "I1"),
    "trace time decreases": (lambda r: r.trace.insert(1, (0.05, 60, 450, r.trace[0][3] * 0.99)), "I2"),
    "trace cost increases": (lambda r: r.trace.append((0.5, 210, 1600, r.cost * 1.05)), "I2"),
    "trace last != cost": (lambda r: r.trace.pop(), "I2"),
    "trace first != t_first": (_set("t_first", 0.2), "I2"),
    "path does not start at start": (_shift_path_start, "I3"),
    "path does not end at goal": (_shift_path_end, "I3"),
    "cost != path length": (lambda r: setattr(r, "cost", r.cost * 0.9), "I3"),
}


@pytest.mark.parametrize("name", list(FAULTS))
def test_check_result_detects_each_fault(name):
    p = make_problem(2)
    mutate, tag = FAULTS[name]
    r = copy.deepcopy(make_result(p))
    mutate(r)
    v = check_result(r, p)
    assert any(msg.startswith(tag) for msg in v), (name, v)


def test_check_result_cost_below_c_min():
    p = make_problem(2)
    r = make_result(p)
    r.path = np.vstack([p.start, p.goal])               # straight line: length = c_min
    r.cost = p.c_min * 0.9                              # claimed cost impossibly low
    r.trace = [(0.10, 50, 400, r.cost)]
    assert any("c_min" in m for m in check_result(r, p))


def test_check_result_failure_with_trace_or_path():
    p = make_problem(2)
    r = make_failure(p)
    r.trace = [(0.1, 10, 50, 120.0)]
    assert any(m.startswith("I2") for m in check_result(r, p))
    r = make_failure(p)
    r.path = np.vstack([p.start, p.goal])
    assert any(m.startswith("I1") for m in check_result(r, p))


def test_check_result_no_trace_flag_skips_i2():
    p = make_problem(2)
    r = make_result(p)
    r.trace, r.extra = [], {"no_trace": True}            # e.g. OMPL RRTstar without callback
    assert check_result(r, p) == []

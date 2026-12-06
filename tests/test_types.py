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


def test_box_equality_and_hash():  # a plain dataclass over arrays raises on == and is unhashable
    a, b, c = Box([0, 0], [1, 1]), Box([0.0, 0.0], [1.0, 1.0]), Box([0, 0], [1, 2])
    assert a == b and a != c
    assert hash(a) == hash(b)
    assert len({a, b, c}) == 2


def test_box_arrays_are_read_only_copies():  # frozen must mean immutable
    lo = np.array([0.0, 0.0])
    b = Box(lo, [1.0, 1.0])
    lo[0] = 5.0                                         # caller's array is not shared
    assert b.lo[0] == 0.0
    with pytest.raises(ValueError):
        b.lo[0] = 9.0


def test_box_fields_cannot_be_reassigned():
    b = Box([0.0, 0.0], [1.0, 1.0])
    with pytest.raises(AttributeError):                 # dataclasses.FrozenInstanceError
        b.lo = np.array([5.0, 5.0])


def test_read_only_flag_cannot_be_switched_back_on():  # setflags alone could be undone
    b = Box([0.0, 0.0], [1.0, 1.0])
    p = make_problem(obstacles=[b])
    LO, HI = p.obstacle_arrays()
    for a in (b.lo, b.hi, p.lo, p.hi, p.start, p.goal, LO, HI):
        with pytest.raises(ValueError):
            a.setflags(write=True)
        if isinstance(a.base, np.ndarray):              # nor through the base of a view
            with pytest.raises(ValueError):
                a.base.setflags(write=True)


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


def test_problem_is_frozen():  # the oracle reads the problem once; it must not change after
    p = make_problem(obstacles=[Box([40, 0], [45, 60])])
    assert isinstance(p.obstacles, tuple)
    with pytest.raises(AttributeError):                 # a tuple has no append
        p.obstacles.append(Box([0, 0], [1, 1]))
    for name, value in [("obstacles", []), ("start", np.array([5.0, 5.0])), ("dim", 3),
                        ("goal_radius", 1.0), ("_LO", np.empty((0, 2)))]:
        with pytest.raises(AttributeError):             # dataclasses.FrozenInstanceError
            setattr(p, name, value)


@pytest.mark.parametrize("how", ["deepcopy", "pickle"])
def test_copies_stay_frozen(how):  # e.g. a runner sending the problem to worker processes
    import pickle
    p = make_problem(obstacles=[Box([40, 0], [45, 60])])
    q = copy.deepcopy(p) if how == "deepcopy" else pickle.loads(pickle.dumps(p))
    assert q == p and q is not p and isinstance(q.obstacles, tuple)
    LO, HI = q.obstacle_arrays()
    for a in (q.lo, q.hi, q.start, q.goal, LO, HI, q.obstacles[0].lo, q.obstacles[0].hi):
        with pytest.raises(ValueError):
            a.setflags(write=True)
    with pytest.raises(AttributeError):
        q.start = np.zeros(2)


def test_problem_accepts_any_iterable_of_boxes_and_copies_meta():
    boxes = [Box([40, 0], [45, 60])]
    meta = {"cls": "test"}
    p = make_problem(obstacles=boxes)
    q = Problem(name=p.name, dim=2, lo=p.lo, hi=p.hi, start=p.start, goal=p.goal,
                goal_radius=p.goal_radius, obstacles=(b for b in boxes), seed=0, meta=meta)
    assert p == q
    meta["cls"] = "changed"                             # caller's dict is not shared
    assert q.meta == {"cls": "test"}


@pytest.mark.parametrize("meta, message", [
    ({"w": np.array([1.0, 2.0])}, "plain Python"), ({"n": np.int64(3)}, "plain Python"),
    ({1: "a"}, "non-str key"), ({"x": [1, {"y": object()}]}, "plain Python"),
    (["not", "a", "dict"], "meta must be a dict")])
def test_problem_meta_must_be_plain_python(meta, message):  # == and JSON must work on meta
    with pytest.raises(ValueError, match=message):
        Problem(name="m", dim=2, lo=[0, 0], hi=[1, 1], start=[0, 0], goal=[1, 1],
                goal_radius=0.1, obstacles=[], seed=0, meta=meta)


def test_problem_rejects_bool_dimension():  # True == 1, but a bool is not a dimension
    with pytest.raises(ValueError, match="dim must be a positive integer"):
        Problem(name="b", dim=True, lo=[0], hi=[1], start=[0], goal=[1], goal_radius=0.1,
                obstacles=[], seed=0)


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
def test_result_json_round_trip(success):  # inf -> null keeps the JSONL standard JSON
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


@pytest.mark.parametrize("key", ["t_first", "cost", "time_total", "n_samples"])
def test_from_dict_missing_field_raises(key):  # null means inf; a missing key is not inf
    d = make_result(make_problem()).to_dict()
    del d[key]
    with pytest.raises(TypeError):
        Result.from_dict(d)


@pytest.mark.parametrize("value", [5.7, "5", True, None])
def test_trace_counters_must_be_whole_numbers(value):  # int(5.7) would silently give 5
    p = make_problem()
    with pytest.raises(ValueError):
        Result(**{**make_result(p).__dict__, "trace": [(0.1, value, 400, 1.0)]})
    with pytest.raises(ValueError):
        Result(**{**make_result(p).__dict__, "trace": [(0.1, 50, value, 1.0)]})


def test_trace_counters_accept_whole_floats_and_numpy_ints():
    p = make_problem()
    r = Result(**{**make_result(p).__dict__, "trace": [(0.1, 50.0, np.int64(400), 1.0)]})
    assert r.trace == [(0.1, 50, 400, 1.0)] and all(type(x) is int for x in r.trace[0][1:3])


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


def _shift_vertex(i):
    """Move one end of the path and make cost and trace agree with the new length, so that
    only the start / goal check can report the fault."""
    def f(r):
        r.path = r.path.copy()
        r.path[i] += 1.0
        r.cost = float(np.linalg.norm(np.diff(r.path, axis=0), axis=1).sum())
        r.trace = [(r.t_first, r.trace[0][1], r.checks_first, r.cost)]
    return f


def _equal_best_cost(r):
    r.trace.append(r.trace[-1])                                 # same row, same cost, twice


def _cost_scaled(r):                                            # trace follows the claimed cost
    r.cost *= 0.9
    r.trace[-1] = (*r.trace[-1][:3], r.cost)


def _set_row(i, j, value):
    """Set column j of trace row i (0 = t, 1 = n_samples, 2 = checks, 3 = best_cost)."""
    def f(r):
        row = list(r.trace[i])
        row[j] = value(r) if callable(value) else value
        r.trace[i] = tuple(row)
    return f


def _shift_times(r):                                            # order and gaps kept
    r.t_first -= 1.0
    r.trace = [(t - 1.0, s, c, b) for t, s, c, b in r.trace]


def _failure_negative_time(r):
    r.success, r.t_first, r.checks_first, r.cost = False, math.inf, -1, math.inf
    r.path, r.trace, r.time_total = np.empty((0, r.path.shape[1])), [], -0.5


def _unknown_samples_with_row(value):
    """OMPL-style result (n_samples = -1 and every row -1), then one row set to ``value``."""
    def f(r):
        r.n_samples = -1
        r.trace = [(t, -1, c, b) for t, s, c, b in r.trace]
        r.trace[1] = (r.trace[1][0], value, r.trace[1][2], r.trace[1][3])
    return f


FAULTS = {  # name -> (mutation, text of the check that must report it)
    "t_first inf while success": (_set("t_first", math.inf), "I1: success=True but t_first < inf"),
    "checks_first -1 while success": (_set("checks_first", -1), "I1: success=True but checks_first >= 0"),
    "cost inf while success": (_set("cost", math.inf), "I1: success=True but cost < inf"),
    "empty path while success": (lambda r: setattr(r, "path", np.empty((0, 2))), "I1: success=True but len(path) >= 2"),
    "checks_first > n_state_checks": (_set("n_state_checks", 10), "I1: checks_first="),
    "trace time decreases": (lambda r: r.trace.insert(1, (0.05, 60, 450, r.trace[0][3] * 0.99)), "I2: trace times decrease"),
    "trace cost increases": (lambda r: r.trace.insert(1, (0.10, 50, 400, r.trace[0][3] * 1.05)), "I2: trace best_cost does not strictly decrease"),
    "trace cost repeats": (_equal_best_cost, "I2: trace best_cost does not strictly decrease"),
    "trace last != cost": (lambda r: r.trace.pop(), "I2: trace[-1].best_cost"),
    "trace check counts decrease": (lambda r: r.trace.__setitem__(1, (0.25, 120, 300, r.trace[1][3])), "I2: trace n_state_checks decrease"),
    "trace first checks != checks_first": (_set("checks_first", 401), "I2: trace[0].checks"),
    "negative counter": (_set("n_motion_checks", -1), "I1: n_motion_checks = -1 < 0"),
    "t_first > time_total": (_set("time_total", 0.05), "I1: t_first="),
    "trace first != t_first": (_set("t_first", 0.2), "I2: trace[0].t"),
    "path does not start at start": (_shift_vertex(0), "I3: path starts at"),
    "path does not end at goal": (_shift_vertex(-1), "I3: path ends at"),
    "cost != path length": (_cost_scaled, "I3: path length"),
    "trace last checks > n_state_checks": (_set_row(-1, 2, lambda r: r.n_state_checks + 500), "I2: trace[-1].checks="),
    "trace last t > time_total": (_set_row(-1, 0, lambda r: r.time_total + 5.0), "I2: trace[-1].t="),
    "trace last n_samples > n_samples": (_set_row(-1, 1, lambda r: r.n_samples + 500), "I2: trace[-1].n_samples="),
    "nan time, middle row": (_set_row(1, 0, math.nan), "I2: trace has a non-finite"),
    "nan best_cost, middle row": (_set_row(1, 3, math.nan), "I2: trace has a non-finite"),
    "nan time, first row": (_set_row(0, 0, math.nan), "I2: trace has a non-finite"),
    "inf best_cost, first row": (_set_row(0, 3, math.inf), "I2: trace has a non-finite"),
    "time_total nan": (_set("time_total", math.nan), "I1: time_total="),
    "time_total inf": (_set("time_total", math.inf), "I1: time_total="),
    "all times negative": (_shift_times, "I1: t_first is negative"),
    "time_total negative (failure)": (_failure_negative_time, "I1: time_total="),
    "n_samples < -1": (_set("n_samples", -7), "I1: n_samples = -7 < -1"),
    "trace n_samples decrease": (_set_row(1, 1, 30), "I2: trace n_samples decrease"),
    "trace n_samples -1 among known": (_set_row(1, 1, -1), "I2: trace has a negative n_samples"),
    "trace n_samples known, n_samples -1": (_set("n_samples", -1), "I2: n_samples = -1 (unknown)"),
    "trace n_samples known row, unknown result": (_unknown_samples_with_row(120), "I2: n_samples = -1 (unknown)"),
    "trace n_samples < -1, unknown result": (_unknown_samples_with_row(-5), "I2: n_samples = -1 (unknown)"),
}

# A fault whose definition forces another invariant: with a trace, checks_first = trace[0].checks
# <= trace[-1].checks and t_first = trace[0].t <= trace[-1].t, so these also break the last-row
# check. The I1 fields themselves (inf / -1 / empty path) also break the trace and path checks.
NOT_SINGLE = {"t_first inf while success", "checks_first -1 while success", "cost inf while success",
              "empty path while success", "checks_first > n_state_checks", "t_first > time_total",
              "trace first != t_first", "trace first checks != checks_first", "trace last != cost"}


@pytest.mark.parametrize("name", list(FAULTS))
def test_check_result_detects_each_fault(name):
    p = make_problem(2)
    mutate, expected = FAULTS[name]
    r = copy.deepcopy(make_result(p))
    mutate(r)
    v = check_result(r, p)
    assert any(msg.startswith(expected) for msg in v), (name, v)


@pytest.mark.parametrize("name", [n for n in FAULTS if n not in NOT_SINGLE])
def test_fault_is_the_only_violation(name):  # the fault does not hide behind another check
    p = make_problem(2)
    mutate, expected = FAULTS[name]
    r = copy.deepcopy(make_result(p))
    mutate(r)
    v = check_result(r, p)
    assert len(v) == 1 and v[0].startswith(expected), (name, v)


@pytest.mark.parametrize("name", list(FAULTS))
def test_json_round_trip_keeps_values_and_verdict(name):  # nan stays nan, -inf stays -inf
    p = make_problem(2)
    r = copy.deepcopy(make_result(p))
    FAULTS[name][0](r)
    back = Result.from_dict(json.loads(json.dumps(r.to_dict(), allow_nan=False)))
    for f in ("t_first", "cost", "time_total"):
        assert np.array_equal(getattr(back, f), getattr(r, f), equal_nan=True), f
    if r.path.size:                                             # [] carries no dimension: (0, 0)
        assert np.array_equal(back.path, r.path, equal_nan=True)
    else:
        assert back.path.size == 0
    assert np.array_equal(np.array(back.trace, dtype=float).reshape(-1, 4),
                          np.array(r.trace, dtype=float).reshape(-1, 4), equal_nan=True)
    assert check_result(back, p) == check_result(r, p)


NON_FINITE_FIELDS = {  # where a non-finite float can sit in a Result -> how to read it back
    "t_first": (lambda r, v: setattr(r, "t_first", v), lambda r: r.t_first),
    "cost": (lambda r, v: setattr(r, "cost", v), lambda r: r.cost),
    "time_total": (lambda r, v: setattr(r, "time_total", v), lambda r: r.time_total),
    "path": (lambda r, v: r.path.__setitem__((1, 0), v), lambda r: r.path[1, 0]),
    "trace time": (lambda r, v: r.trace.__setitem__(1, (v, *r.trace[1][1:])), lambda r: r.trace[1][0]),
    "trace best_cost": (lambda r, v: r.trace.__setitem__(1, (*r.trace[1][:3], v)), lambda r: r.trace[1][3]),
}


@pytest.mark.parametrize("value", [math.nan, math.inf, -math.inf])
@pytest.mark.parametrize("where", list(NON_FINITE_FIELDS))
def test_json_non_finite_floats(where, value):  # inf -> null, -inf / nan -> "-inf" / "nan"
    p = make_problem(2)
    r = copy.deepcopy(make_result(p))
    put, get = NON_FINITE_FIELDS[where]
    put(r, value)
    text = json.dumps(r.to_dict(), allow_nan=False)
    back = Result.from_dict(json.loads(text))
    assert np.array_equal(get(back), value, equal_nan=True), (where, get(back))
    assert check_result(back, p) == check_result(r, p)


@pytest.mark.parametrize("i", [0, -1])
def test_shifted_end_is_the_only_violation(i):
    p = make_problem(2)
    r = copy.deepcopy(make_result(p))
    _shift_vertex(i)(r)
    v = check_result(r, p)
    assert len(v) == 1 and v[0].startswith("I3: path " + ("starts" if i == 0 else "ends")), v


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


def test_check_result_last_row_boundaries():  # equality is allowed
    p = make_problem(2)
    r = make_result(p)
    r.time_total = r.trace[-1][0]
    assert r.trace[-1][1] == r.n_samples and r.trace[-1][2] == r.n_state_checks
    assert check_result(r, p) == []


def test_unknown_sample_count_everywhere_is_consistent():  # OMPL: -1 in the Result and in every row
    p = make_problem(2)
    r = make_result(p)
    r.n_samples = -1
    r.trace = [(t, -1, c, b) for t, s, c, b in r.trace]
    assert check_result(r, p) == []
    r.n_samples = 0                                     # known and zero: rows must be known too
    assert check_result(r, p) == ["I2: trace has a negative n_samples while n_samples is known"]


def test_check_result_no_trace_flag_skips_i2():
    p = make_problem(2)
    r = make_result(p)
    r.trace, r.extra = [], {"no_trace": True}            # e.g. OMPL RRTstar without callback
    assert check_result(r, p) == []

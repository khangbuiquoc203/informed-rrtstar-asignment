"""Core types: numerical checks of the statements in reports/core_env/theory.md.

Writes reports/core_env/tables/*.csv:

1. cmin_lower_bound.csv   Proposition 2: every polyline from start to goal is at least c_min long
                          (random polylines, d = 2, 3, 4).
2. gap_upper_bound.csv    Corollary of Prop. 2: the gap measured against c_min is never smaller
                          than the gap against the true optimum c* (random c_min <= c* <= c).
3. check_result_faults.csv  Proposition 4: check_result reports every injected fault by the
                          check written for it (not only under the right invariant I1, I2, I3)
                          and raises no false alarm on consistent results (d = 2, 3, 4).
4. json_roundtrip.csv     Result.to_dict -> strict JSON (allow_nan=False) -> from_dict returns
                          the same values (nan, inf, -inf included) and the same check_result
                          verdict, for successes, failures and results with non-finite fields.
4b. bookkeeping_faults.csv  Proposition 4, last trace row: a small two-segment planner that uses
                          the real CollisionChecker, run correctly and with realistic bookkeeping
                          bugs (two counters, two clocks, two meanings of n_samples); the share
                          of runs check_result flags, since the bound is only an inequality.

Collision checker (theory.md section 2.3):

5. state_reference.csv      Prop. 6: is_state_valid and the vectorised mask agree with a loop over
                            Box.contains, with many points exactly on faces, edges and corners.
6. endpoint_exact.csv       Lemma 1: (1 - t) a + t b at t = 1 equals b bit for bit; a + t (b - a)
                            often does not.
7. motion_count.csv         Prop. 9(a): result and counter of is_motion_valid equal a sequential
                            early-exit loop over is_state_valid.
8. batch_equivalence.csv    Prop. 9(b): is_motion_valid_batch equals sequential calls, with the
                            default group size and with tiny groups (many groups, huge pairs).
8b. length_consistency.csv  Prop. 9(b): edges whose length is a multiple of delta; k from the
                            single and the batch call agree (edge_lengths), and how often
                            np.linalg.norm on 1-D and 2-D input disagrees on this machine.
9. discretization_error.csv Prop. 7-8: against an exact segment-box test (slab method), no false
                            rejection; missed chords shorter than s; penetration at most half
                            the missed chord and at most s / 2.
10. wall_crossing.csv       Corollary 2(i): no motion crossing a wall of thickness w is accepted
                            when delta <= w; crossings appear when delta > w (w = 0 included).
11. motion_timing.csv       Seconds per state check, vectorised vs loop (machine dependent).

Environments (theory.md section 2.4):

13. envs_validity.csv       E1-E3: every instance listed in configs/envs.yaml (and the maze)
                            rebuilds from its name; start and goal are free with clearance
                            >= delta; obstacles are >= delta thick and inside the space; the
                            straight line start-goal is blocked (C1, C2, maze). Exact geometry.
14. envs_negative_controls.csv  The same checks on deliberately broken maps: each must be
                            flagged, and an unbroken instance must not.

15. run_info.csv            Python / numpy versions, platform, seed.

Usage:
    python scripts/check_core_env.py
"""

from __future__ import annotations

import copy
import csv
import json
import math
import platform
import time
from dataclasses import fields
from collections.abc import Callable

import numpy as np
from scipy import stats

from sbp import config
from sbp.core.types import Box, Problem, Result, check_result
from sbp.env import collision, generators
from sbp.env.collision import CollisionChecker, edge_lengths

PART = "core_env"
DIMS = (2, 3, 4)
N_PATHS = 20_000            # random polylines per dimension (Prop. 2)
K_RANGE = (2, 12)           # number of vertices of a polyline, inclusive range
N_GAP = 100_000             # random (c_min, c*, c) triples
N_FAULT_TRIALS = 200        # trials per (fault, dimension)
N_JSON = 300                # results per dimension for the JSON round trip
N_BOOK = 200                # runs per variant of the bookkeeping experiment
BOOK_SAMPLES = 300          # samples per run of the two-segment planner
BOOK_BUDGET = 0.05          # time budget (simulated seconds) of the clipped-time variant
BOOK_SETUPS = (0.001, 0.004, 0.02)      # simulated set-up time of the two-clock variant
BOOK_RUNS = 100             # runs per (planner, environment) in the benchmark

# collision checker
M_BOXES = 25                # random boxes in [0, 100]^d ...
BOX_SIDE = (5.0, 20.0)      # ... with side lengths U(BOX_SIDE)
N_STATE = 20_000            # points per dimension (Prop. 6)
BOUNDARY_SHARE = 0.3        # share of those points snapped onto a face / edge / corner
N_ENDPOINT = 100_000        # (a, b) pairs per dimension (Lemma 1)
N_MOTION = 5_000            # motions per dimension (Prop. 9)
MOTION_DELTA = 1.0
MAX_EDGE = 30.0             # edge length U(0, MAX_EDGE)
DELTAS = (0.25, 0.5, 1.0, 2.0)          # Prop. 8
N_DISC = 20_000             # edges per (delta, d)
SMALL_GROUP = 16            # batch group size forced in the second batch run
LENGTH_DELTAS = (0.3, 0.5, 1.0)         # Prop. 9(b): edges of length n * delta
N_LENGTH = 20_000
WALLS = (0.0, 1.0, 2.0, 4.0)            # Corollary 2(i): wall thickness ...
WALL_DELTAS = (0.5, 1.0, 2.0, 4.0)      # ... against delta
N_WALL = 20_000
N_TIMING = 1_000            # motions per (d, method)

TABLES, _ = config.part_dirs(PART)


Rows = list[dict]


def _fmt(v: object) -> object:
    return f"{v:.6g}" if isinstance(v, (float, np.floating)) else v


def save_table(rows: Rows, name: str) -> None:
    """Write a list of dicts as CSV (floats with 6 significant digits)."""
    path = TABLES / name
    with path.open("w", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0]), lineterminator="\n")
        w.writeheader()
        w.writerows({k: _fmt(v) for k, v in row.items()} for row in rows)
    print(f"  wrote {path.relative_to(config.ROOT)}")


def empty_problem(dim: int) -> Problem:
    """[0, 100]^d, start = 10·1, goal = 90·1, no obstacles (the C3 start/goal layout)."""
    return Problem(name=f"empty_d{dim}", dim=dim, lo=[0.0] * dim, hi=[100.0] * dim,
                   start=[10.0] * dim, goal=[90.0] * dim, goal_radius=10.0, obstacles=[],
                   seed=0)


def consistent_result(p: Problem, rng: np.random.Generator) -> Result:
    """Successful Result whose path is a random polyline start -> ... -> goal and whose trace
    is a strictly decreasing record ending at the path length."""
    k_mid = int(rng.integers(1, 8))
    path = np.vstack([p.start, rng.uniform(p.lo, p.hi, size=(k_mid, p.dim)), p.goal])
    cost = float(np.linalg.norm(np.diff(path, axis=0), axis=1).sum())
    n = int(rng.integers(1, 6))                                   # number of improvements
    t = np.sort(rng.uniform(0.01, 1.0, size=n))
    checks = np.sort(rng.integers(50, 5000, size=n))
    samples = np.sort(rng.integers(10, 1000, size=n))
    costs = cost * np.sort(1.0 + rng.uniform(0.0, 0.5, size=n))[::-1]
    costs[-1] = cost
    trace = [(float(t[i]), int(samples[i]), int(checks[i]), float(costs[i])) for i in range(n)]
    return Result(planner="Synthetic", problem=p.name, seed=0, success=True, t_first=float(t[0]),
                  checks_first=int(checks[0]), cost=cost, path=path, n_nodes=int(samples[-1]),
                  n_samples=int(samples[-1]), n_state_checks=int(checks[-1]) + 10,
                  n_motion_checks=int(samples[-1]), time_total=1.5, trace=trace)


def failure_result(p: Problem) -> Result:
    return Result(planner="Synthetic", problem=p.name, seed=0, success=False, t_first=math.inf,
                  checks_first=-1, cost=math.inf, path=np.empty((0, p.dim)), n_nodes=5,
                  n_samples=5, n_state_checks=40, n_motion_checks=5, time_total=1.5)


# --------------------------------------------------------------------------- 1. Prop. 2
def run_cmin_lower_bound(rng: np.random.Generator) -> Rows:
    print("[1] Proposition 2: polyline length >= c_min")
    rows = []
    for d in DIMS:
        excess, ratio = np.empty(N_PATHS), np.empty(N_PATHS)
        for i in range(N_PATHS):
            k = int(rng.integers(K_RANGE[0], K_RANGE[1] + 1))
            P = rng.uniform(0.0, 100.0, size=(k, d))
            length = float(np.linalg.norm(np.diff(P, axis=0), axis=1).sum())
            c_min = float(np.linalg.norm(P[-1] - P[0]))
            excess[i], ratio[i] = length - c_min, length / c_min
        rows.append({"dim": d, "n_paths": N_PATHS, "k_min": K_RANGE[0], "k_max": K_RANGE[1],
                     "min_length_minus_cmin": excess.min(), "min_length_over_cmin": ratio.min(),
                     "median_length_over_cmin": float(np.median(ratio)),
                     "n_violations": int(np.sum(excess < -1e-9 * np.maximum(1.0, ratio)))})
    return rows


# --------------------------------------------------------------------------- 2. gap bound
def run_gap_upper_bound(rng: np.random.Generator) -> Rows:
    print("[2] Corollary: gap vs c_min >= gap vs c*")
    c_min = rng.uniform(1.0, 200.0, size=N_GAP)
    c_star = c_min * (1.0 + rng.exponential(0.3, size=N_GAP))
    c = c_star * (1.0 + rng.exponential(0.1, size=N_GAP))
    gap_min, gap_star = (c - c_min) / c_min, (c - c_star) / c_star
    diff = gap_min - gap_star
    return [{"n_triples": N_GAP, "min_gap_cmin_minus_gap_cstar": diff.min(),
                          "median_gap_cmin": float(np.median(gap_min)),
                          "median_gap_cstar": float(np.median(gap_star)),
             "n_violations": int(np.sum(diff < -1e-12))}]


# --------------------------------------------------------------------------- 3. check_result
def _shift_vertex(i: int) -> Callable[[Result, np.random.Generator], None]:
    """Move one end of the path, then make cost and trace agree with the new length, so that
    only the start / goal check of I3 can report the fault."""
    def f(r: Result, rng: np.random.Generator) -> None:
        r.path = r.path.copy()
        r.path[i] += rng.uniform(0.5, 5.0) * rng.choice([-1.0, 1.0], size=r.path.shape[1])
        r.cost = float(np.linalg.norm(np.diff(r.path, axis=0), axis=1).sum())
        r.trace = [(r.t_first, r.trace[0][1], r.checks_first, r.cost)]
    return f


def _two_rows(r: Result) -> None:
    """Make the trace have >= 2 rows without breaking any invariant, so that a fault can be put
    in row 0 or in a middle row while the first row (t_first, checks_first) and the last row
    (cost, final counters) stay as they are: a one-row trace (t, s, c, cost) becomes
    (t, s, c, 1.1 cost), (t, s, c, cost)."""
    if len(r.trace) == 1:
        t, s, c, b = r.trace[0]
        r.trace = [(t, s, c, b * 1.1), (t, s, c, b)]


def _insert_after_first(r: Result, row: Callable[[tuple, tuple], tuple]) -> None:
    """Insert row(first, second) between the first two rows of a trace with >= 2 rows."""
    _two_rows(r)
    r.trace.insert(1, row(r.trace[0], r.trace[1]))


def _trace_cost_repeats(r: Result, rng: np.random.Generator) -> None:
    _insert_after_first(r, lambda a, b: a)


def _trace_checks_back(r: Result, rng: np.random.Generator) -> None:
    _insert_after_first(r, lambda a, b: (a[0], a[1], a[2] - int(rng.integers(1, 40)), (a[3] + b[3]) / 2))


def _trace_cost_up(r: Result, rng: np.random.Generator) -> None:
    _insert_after_first(r, lambda a, b: (a[0], a[1], a[2], a[3] * (1 + rng.uniform(0.01, 0.2))))


def _trace_time_back(r: Result, rng: np.random.Generator) -> None:
    _insert_after_first(r, lambda a, b: (a[0] * rng.uniform(0.1, 0.9), a[1], a[2], (a[3] + b[3]) / 2))


def _set_row(where: str, j: int, value: Callable[[Result, np.random.Generator], float]
             ) -> Callable[[Result, np.random.Generator], None]:
    """Set column j (0 = t, 1 = n_samples, 2 = checks, 3 = best_cost) of the first row, a
    random middle row (neither first nor last) or the last row of a trace with >= 2 rows."""
    def f(r: Result, rng: np.random.Generator) -> None:
        _two_rows(r)
        if where == "middle":
            r.trace.insert(1, (r.trace[0][0], r.trace[0][1], r.trace[0][2], (r.trace[0][3] + r.trace[1][3]) / 2))
            i = int(rng.integers(1, len(r.trace) - 1))
        else:
            i = {"first": 0, "last": -1}[where]
        row = list(r.trace[i])
        row[j] = value(r, rng)
        r.trace[i] = tuple(row)
    return f


def _shift_times(r: Result, rng: np.random.Generator) -> None:
    """Every time minus the same amount, so that t_first < 0 and order and gaps are kept."""
    u = r.trace[-1][0] + rng.uniform(0.01, 1.0)
    r.t_first -= u
    r.trace = [(t - u, s, c, b) for t, s, c, b in r.trace]


def _failure_negative_time(r: Result, rng: np.random.Generator) -> None:
    r.success, r.t_first, r.checks_first, r.cost = False, math.inf, -1, math.inf
    r.path, r.trace = np.empty((0, r.path.shape[1])), []
    r.time_total = -rng.uniform(0.01, 1.0)


def _drop_last_trace(r: Result, rng: np.random.Generator) -> None:
    if len(r.trace) == 1:                                     # keep the fault meaningful
        r.trace[0] = (r.trace[0][0], r.trace[0][1], r.trace[0][2], r.cost * 1.2)
    else:
        r.trace.pop()


def _cost_scaled(r: Result, rng: np.random.Generator) -> None:
    """Claimed cost below the path length; the trace follows the claim, so that only the
    length check of I3 can report it."""
    r.cost *= rng.uniform(0.5, 0.95)
    r.trace[-1] = (*r.trace[-1][:3], r.cost)


def _unknown_samples(r: Result) -> None:
    """OMPL style: the sample count is unknown, -1 in the Result and in every trace row."""
    r.n_samples = -1
    r.trace = [(t, -1, c, b) for t, s, c, b in r.trace]


def _unknown_samples_with_row(value: Callable[[np.random.Generator], int]
                              ) -> Callable[[Result, np.random.Generator], None]:
    """OMPL-style result, then a random middle row gets the sample count value(rng)."""
    def f(r: Result, rng: np.random.Generator) -> None:
        _two_rows(r)
        _unknown_samples(r)
        r.trace.insert(1, (r.trace[0][0], -1, r.trace[0][2], (r.trace[0][3] + r.trace[1][3]) / 2))
        i = int(rng.integers(1, len(r.trace) - 1))
        t, _, c, b = r.trace[i]
        r.trace[i] = (t, value(rng), c, b)
    return f


def _trace_samples_back(r: Result, rng: np.random.Generator) -> None:
    _insert_after_first(r, lambda a, b: (a[0], a[1] - int(rng.integers(1, 10)), a[2], (a[3] + b[3]) / 2))


def _cost_below_cmin(r: Result, rng: np.random.Generator) -> None:
    p_start, p_goal = r.path[0].copy(), r.path[-1].copy()
    c_min = float(np.linalg.norm(p_goal - p_start))
    r.path = np.vstack([p_start, p_goal])
    r.cost = c_min * rng.uniform(0.5, 0.99)
    r.trace = [(r.t_first, r.trace[0][1], r.checks_first, r.cost)]


# name -> (mutation, invariant, text that starts the message of the check that must report it)
FAULTS: dict[str, tuple[Callable[[Result, np.random.Generator], None], str, str]] = {
    "t_first = inf while success": (lambda r, g: setattr(r, "t_first", math.inf), "I1", "I1: success=True but t_first < inf"),
    "checks_first = -1 while success": (lambda r, g: setattr(r, "checks_first", -1), "I1", "I1: success=True but checks_first >= 0"),
    "cost = inf while success": (lambda r, g: setattr(r, "cost", math.inf), "I1", "I1: success=True but cost < inf"),
    "empty path while success": (lambda r, g: setattr(r, "path", np.empty((0, r.path.shape[1]))), "I1", "I1: success=True but len(path) >= 2"),
    "checks_first > n_state_checks": (lambda r, g: setattr(r, "n_state_checks", r.checks_first - 1), "I1", "I1: checks_first="),
    "negative counter": (lambda r, g: setattr(r, "n_motion_checks", -int(g.integers(1, 10))), "I1", "I1: n_motion_checks ="),
    "t_first > time_total": (lambda r, g: setattr(r, "time_total", r.t_first * g.uniform(0.1, 0.9)), "I1", "I1: t_first="),
    "trace time goes back": (_trace_time_back, "I2", "I2: trace times decrease"),
    "trace check count goes back": (_trace_checks_back, "I2", "I2: trace n_state_checks decrease"),
    "trace best_cost increases": (_trace_cost_up, "I2", "I2: trace best_cost does not strictly decrease"),
    "trace best_cost repeats": (_trace_cost_repeats, "I2", "I2: trace best_cost does not strictly decrease"),
    "trace last best_cost != cost": (_drop_last_trace, "I2", "I2: trace[-1].best_cost"),
    "trace[0] != (t_first, checks_first)": (lambda r, g: setattr(r, "checks_first", r.checks_first + 1), "I2", "I2: trace[0].checks"),
    "path does not start at start": (_shift_vertex(0), "I3", "I3: path starts at"),
    "path does not end at goal": (_shift_vertex(-1), "I3", "I3: path ends at"),
    "cost != path length": (_cost_scaled, "I3", "I3: path length"),
    "cost < c_min": (_cost_below_cmin, "I3", "I3: cost "),
    "time_total = nan": (lambda r, g: setattr(r, "time_total", math.nan), "I1", "I1: time_total="),
    "time_total = inf": (lambda r, g: setattr(r, "time_total", math.inf), "I1", "I1: time_total="),
    "time_total < 0 (failure)": (_failure_negative_time, "I1", "I1: time_total="),
    "all times negative": (_shift_times, "I1", "I1: t_first is negative"),
    "trace time = nan, first row": (_set_row("first", 0, lambda r, g: math.nan), "I2", "I2: trace has a non-finite"),
    "trace time = nan, middle row": (_set_row("middle", 0, lambda r, g: math.nan), "I2", "I2: trace has a non-finite"),
    "trace best_cost = nan, middle row": (_set_row("middle", 3, lambda r, g: math.nan), "I2", "I2: trace has a non-finite"),
    "trace best_cost = inf, first row": (_set_row("first", 3, lambda r, g: math.inf), "I2", "I2: trace has a non-finite"),
    "trace last t > time_total": (_set_row("last", 0, lambda r, g: r.time_total + g.uniform(0.01, 1.0)), "I2", "I2: trace[-1].t="),
    "trace last n_samples > n_samples": (_set_row("last", 1, lambda r, g: r.n_samples + int(g.integers(1, 100))), "I2", "I2: trace[-1].n_samples="),
    "trace last checks > n_state_checks": (_set_row("last", 2, lambda r, g: r.n_state_checks + int(g.integers(1, 100))), "I2", "I2: trace[-1].checks="),
    "n_samples < -1": (lambda r, g: setattr(r, "n_samples", -int(g.integers(2, 100))), "I1", "I1: n_samples ="),
    "trace n_samples goes back": (_trace_samples_back, "I2", "I2: trace n_samples decrease"),
    "trace n_samples = -1 in one row, known elsewhere": (_set_row("middle", 1, lambda r, g: -1), "I2", "I2: trace has a negative n_samples"),
    "trace n_samples known, Result n_samples = -1": (lambda r, g: setattr(r, "n_samples", -1), "I2", "I2: n_samples = -1 (unknown)"),
    "one known trace n_samples, rest -1": (_unknown_samples_with_row(lambda g: int(g.integers(0, 1000))), "I2", "I2: n_samples = -1 (unknown)"),
    "one trace n_samples < -1, rest -1": (_unknown_samples_with_row(lambda g: -int(g.integers(2, 100))), "I2", "I2: n_samples = -1 (unknown)"),
}


def run_check_result_faults(rng: np.random.Generator) -> Rows:
    print("[3] Proposition 4: check_result on consistent and faulty results")
    rows = []
    for d in DIMS:
        p = empty_problem(d)
        flagged = sum(bool(check_result(consistent_result(p, rng), p)) for _ in range(N_FAULT_TRIALS))
        flagged += sum(bool(check_result(failure_result(p), p)) for _ in range(N_FAULT_TRIALS))
        rows.append({"dim": d, "case": "consistent (no fault)", "expected": "-",
                     "n_trials": 2 * N_FAULT_TRIALS, "n_flagged": flagged, "n_right_invariant": 0,
                     "n_right_check": 0, "n_only_that_check": 0})
        for name, (mutate, tag, check) in FAULTS.items():
            n_flag = n_tag = n_check = n_only = 0
            for _ in range(N_FAULT_TRIALS):
                r = copy.deepcopy(consistent_result(p, rng))
                mutate(r, rng)
                v = check_result(r, p)
                n_flag += bool(v)
                n_tag += any(m.startswith(tag) for m in v)
                n_check += any(m.startswith(check) for m in v)
                n_only += bool(v) and all(m.startswith(check) for m in v)
            rows.append({"dim": d, "case": name, "expected": tag, "n_trials": N_FAULT_TRIALS,
                         "n_flagged": n_flag, "n_right_invariant": n_tag, "n_right_check": n_check,
                         "n_only_that_check": n_only})
    # drawn after every other row, so those rows keep their random numbers
    for d in DIMS:
        p = empty_problem(d)
        flagged = 0
        for _ in range(N_FAULT_TRIALS):
            r = consistent_result(p, rng)
            _unknown_samples(r)
            flagged += bool(check_result(r, p))
        rows.append({"dim": d, "case": "consistent, n_samples unknown (-1)", "expected": "-",
                     "n_trials": N_FAULT_TRIALS, "n_flagged": flagged, "n_right_invariant": 0,
                     "n_right_check": 0, "n_only_that_check": 0})
    return rows


# --------------------------------------------------------------------------- 4. JSON
def _non_finite(r: Result, rng: np.random.Generator) -> None:
    """Put nan, inf or -inf into one float field of a successful Result: a trace time or cost,
    time_total, t_first, cost, or one path coordinate."""
    v = [math.nan, math.inf, -math.inf][int(rng.integers(3))]
    where = int(rng.integers(5))
    if where == 0:
        i = int(rng.integers(len(r.trace)))
        j = int(rng.choice([0, 3]))
        row = list(r.trace[i]); row[j] = v; r.trace[i] = tuple(row)
    elif where == 1:
        r.time_total = v
    elif where == 2:
        r.t_first = v
    elif where == 3:
        r.cost = v
    else:
        r.path = r.path.copy()
        r.path[int(rng.integers(len(r.path))), int(rng.integers(r.path.shape[1]))] = v


def same_values(a: Result, b: Result) -> bool:
    """Every field equal, nan equal to nan (to_dict() == to_dict() would also call nan and inf
    equal, since both used to be written as null)."""
    ta = np.array(a.trace, dtype=float).reshape(-1, 4)
    tb = np.array(b.trace, dtype=float).reshape(-1, 4)
    path_ok = (a.path.size == b.path.size == 0) or np.array_equal(a.path, b.path, equal_nan=True)
    floats_ok = all(np.array_equal(getattr(a, f), getattr(b, f), equal_nan=True)
                    for f in ("t_first", "cost", "time_total"))
    others_ok = all(getattr(a, f.name) == getattr(b, f.name) for f in fields(Result)
                    if f.name not in ("t_first", "cost", "time_total", "path", "trace"))
    return path_ok and floats_ok and others_ok and np.array_equal(ta, tb, equal_nan=True)


def run_json_roundtrip(rng: np.random.Generator) -> Rows:
    print("[4] Result -> strict JSON -> Result")
    rows = []
    for d in DIMS:
        p = empty_problem(d)
        for kind in ("success", "failure", "non-finite"):
            n_strict = n_equal = n_verdict = 0
            for _ in range(N_JSON):
                r = consistent_result(p, rng) if kind != "failure" else failure_result(p)
                if kind == "non-finite":
                    _non_finite(r, rng)
                try:
                    text = json.dumps(r.to_dict(), allow_nan=False)
                except ValueError:
                    continue
                n_strict += 1
                back = Result.from_dict(json.loads(text))
                n_equal += same_values(back, r)
                n_verdict += check_result(back, p) == check_result(r, p)
            rows.append({"dim": d, "kind": kind, "n_results": N_JSON, "n_strict_json": n_strict,
                         "n_roundtrip_equal": n_equal, "n_same_verdict": n_verdict})
    return rows


# --------------------------------------------------------------------------- collision helpers
def box_problem(dim: int, rng: np.random.Generator, m: int = M_BOXES) -> Problem:
    """[0, 100]^d with m random axis-aligned boxes (sides U(BOX_SIDE))."""
    lo = rng.uniform(0.0, 100.0 - BOX_SIDE[1], size=(m, dim))
    boxes = [Box(l, l + rng.uniform(*BOX_SIDE, size=dim)) for l in lo]
    return Problem(name=f"boxes_d{dim}", dim=dim, lo=[0.0] * dim, hi=[100.0] * dim,
                   start=[0.0] * dim, goal=[100.0] * dim, goal_radius=1.0, obstacles=boxes, seed=0)


def free_points(cc: CollisionChecker, n: int, rng: np.random.Generator) -> np.ndarray:
    """n points uniform in X_free (rejection sampling, counters untouched)."""
    out = np.empty((0, cc.dim))
    while len(out) < n:
        P = rng.uniform(cc.problem.lo, cc.problem.hi, size=(2 * n, cc.dim))
        out = np.vstack([out, P[~cc._invalid_mask(P)]])
    return out[:n]


def random_edges(cc: CollisionChecker, n: int, max_len: float,
                 rng: np.random.Generator) -> tuple[np.ndarray, np.ndarray]:
    """n edges a -> b with a in X_free, random direction, length U(0, max_len), b in bounds."""
    A, B = np.empty((0, cc.dim)), np.empty((0, cc.dim))
    while len(A) < n:
        a = free_points(cc, 2 * n, rng)
        u = rng.normal(size=a.shape)
        b = a + u / np.linalg.norm(u, axis=1, keepdims=True) * rng.uniform(0, max_len, (len(a), 1))
        keep = np.all((b >= cc.problem.lo) & (b <= cc.problem.hi), axis=1)
        A, B = np.vstack([A, a[keep]]), np.vstack([B, b[keep]])
    return A[:n], B[:n]


def chord_intervals(A: np.ndarray, B: np.ndarray, LO: np.ndarray, HI: np.ndarray):
    """Exact {t in [0, 1] : a + t (b - a) in box} for every (edge, box), slab method
    [Liang & Barsky 1984]. Returns (t0, t1, hit), each (n, m); hit = interval non-empty."""
    a, dl = A[:, None, :], (B - A)[:, None, :]
    with np.errstate(divide="ignore", invalid="ignore"):
        u, v = (LO - a) / dl, (HI - a) / dl
    flat = dl == 0.0
    inside = (a >= LO) & (a <= HI)
    lo_t = np.where(flat, np.where(inside, -np.inf, np.inf), np.minimum(u, v))
    hi_t = np.where(flat, np.where(inside, np.inf, -np.inf), np.maximum(u, v))
    t0 = np.maximum(lo_t.max(axis=2), 0.0)
    t1 = np.minimum(hi_t.min(axis=2), 1.0)
    return t0, t1, t0 <= t1


def max_depth(a: np.ndarray, b: np.ndarray, lo: np.ndarray, hi: np.ndarray,
              t0: float, t1: float) -> float:
    """Exact max over t in [t0, t1] of the distance from a + t (b - a) to the outside of the
    box, min_l min(x_l - lo_l, hi_l - x_l). It is a minimum of 2d affine functions of t, hence
    concave and piecewise affine: the maximum is at t0, t1 or where two of them cross."""
    c = np.concatenate([a - lo, hi - a])
    g = np.concatenate([b - a, a - b])
    cand = [t0, t1]
    for i in range(len(c)):
        for j in range(i + 1, len(c)):
            if g[i] != g[j]:
                t = (c[j] - c[i]) / (g[i] - g[j])
                if t0 < t < t1:
                    cand.append(t)
    return max(float(np.min(c + g * t)) for t in cand)


# --------------------------------------------------------------------------- 5. Prop. 6
def run_state_reference(rng: np.random.Generator) -> Rows:
    print("[5] Proposition 6: state check vs Box.contains")
    rows = []
    for d in DIMS:
        p = box_problem(d, rng)
        cc = CollisionChecker(p, MOTION_DELTA)
        P = rng.uniform(0.0, 100.0, size=(N_STATE, d))
        n_b = int(BOUNDARY_SHARE * N_STATE)
        for r in range(n_b):                       # snap onto a face / edge / corner of a box
            box = p.obstacles[int(rng.integers(len(p.obstacles)))]
            x = rng.uniform(box.lo, box.hi)
            dims = rng.permutation(d)[: int(rng.integers(1, d + 1))]
            x[dims] = np.where(rng.random(len(dims)) < 0.5, box.lo[dims], box.hi[dims])
            P[r] = x
        ref = np.array([bool(np.all((x >= p.lo) & (x <= p.hi)))
                        and not any(bx.contains(x) for bx in p.obstacles) for x in P])
        state = np.array([cc.is_state_valid(x) for x in P])
        mask = ~cc._invalid_mask(P)
        rows.append({"dim": d, "n_boxes": M_BOXES, "n_points": N_STATE, "n_on_boundary": n_b,
                     "n_invalid_ref": int((~ref).sum()),
                     "n_invalid_on_boundary_ref": int((~ref[:n_b]).sum()),
                     "n_mismatch_is_state_valid": int((state != ref).sum()),
                     "n_mismatch_vectorised": int((mask != ref).sum()),
                     "n_state_checks": cc.n_state_checks})
    return rows


# --------------------------------------------------------------------------- 6. Lemma 1
def run_endpoint_exact(rng: np.random.Generator) -> Rows:
    print("[6] Lemma 1: exact last point")
    rows = []
    for d in DIMS:
        A, B = rng.uniform(0, 100, (N_ENDPOINT, d)), rng.uniform(0, 100, (N_ENDPOINT, d))
        t = np.ones((N_ENDPOINT, 1))
        naive = np.any(A + t * (B - A) != B, axis=1)
        convex = np.any((1.0 - t) * A + t * B != B, axis=1)
        rows.append({"dim": d, "n_pairs": N_ENDPOINT,
                     "n_differ_a_plus_t_b_minus_a": int(naive.sum()),
                     "n_differ_one_minus_t_a_plus_t_b": int(convex.sum())})
    return rows


# --------------------------------------------------------------------------- 7. Prop. 9(a)
def run_motion_count(rng: np.random.Generator) -> Rows:
    print("[7] Proposition 9(a): counting vs sequential loop")
    rows = []
    for d in DIMS:
        p = box_problem(d, rng)
        cc, ref = CollisionChecker(p, MOTION_DELTA), CollisionChecker(p, MOTION_DELTA)
        A, B = random_edges(cc, N_MOTION, MAX_EDGE, rng)
        n_valid = n_res = n_cnt = 0
        ks = []
        for a, b in zip(A, B):
            k = cc.n_points(a, b)
            ks.append(k)
            before_ref, before = ref.n_state_checks, cc.n_state_checks
            expected = True
            for i in range(1, k + 1):
                t = i / k
                if not ref.is_state_valid((1.0 - t) * a + t * b):
                    expected = False
                    break
            got = cc.is_motion_valid(a, b)
            n_valid += got
            n_res += got != expected
            n_cnt += (cc.n_state_checks - before) != (ref.n_state_checks - before_ref)
        rows.append({"dim": d, "delta": MOTION_DELTA, "n_motions": N_MOTION, "n_valid": n_valid,
                     "n_colliding": N_MOTION - n_valid, "mean_k": float(np.mean(ks)),
                     "n_state_checks": cc.n_state_checks, "n_motion_checks": cc.n_motion_checks,
                     "n_result_mismatch": n_res, "n_count_mismatch": n_cnt})
    return rows


# --------------------------------------------------------------------------- 8. Prop. 9(b)
def run_batch_equivalence(rng: np.random.Generator) -> Rows:
    print("[8] Proposition 9(b): batch vs sequential")
    rows = []
    default = collision.BATCH_POINTS
    for d in DIMS:
        p = box_problem(d, rng)
        seq = CollisionChecker(p, MOTION_DELTA)
        A, B = random_edges(seq, N_MOTION, MAX_EDGE, rng)
        expected = np.array([seq.is_motion_valid(a, b) for a, b in zip(A, B)])
        k = np.array([seq.n_points(a, b) for a, b in zip(A, B)])
        for group in (default, SMALL_GROUP):
            collision.BATCH_POINTS = group
            try:
                bat = CollisionChecker(p, MOTION_DELTA)
                got = bat.is_motion_valid_batch(A, B)
            finally:
                collision.BATCH_POINTS = default
            rows.append({"dim": d, "batch_points": group, "n_pairs": N_MOTION,
                         "n_pairs_longer_than_group": int((k > group).sum()),
                         "n_valid": int(expected.sum()),
                         "n_result_mismatch": int((got != expected).sum()),
                         "state_checks_sequential": seq.n_state_checks,
                         "state_checks_batch": bat.n_state_checks,
                         "motion_checks_sequential": seq.n_motion_checks,
                         "motion_checks_batch": bat.n_motion_checks})
    return rows


# --------------------------------------------------------------------------- 8b. lengths
def run_length_consistency(rng: np.random.Generator) -> Rows:
    print("[8b] Proposition 9(b): same k in single and batch calls")
    rows = []
    for d in DIMS:
        p = Problem(name=f"empty_big_d{d}", dim=d, lo=[0.0] * d, hi=[1000.0] * d,
                    start=[0.0] * d, goal=[1000.0] * d, goal_radius=1.0, obstacles=[], seed=0)
        for delta in LENGTH_DELTAS:
            u = rng.normal(size=(N_LENGTH, d))
            u /= np.linalg.norm(u, axis=1, keepdims=True)
            A = rng.uniform(100.0, 900.0, size=(N_LENGTH, d))
            B = A + u * (rng.integers(1, 100, size=(N_LENGTH, 1)) * delta)
            D = B - A
            np_2d = np.linalg.norm(D, axis=1)
            np_1d = np.array([np.linalg.norm(x) for x in D])
            el_2d = edge_lengths(D)
            el_1d = np.array([edge_lengths(x) for x in D])
            kk = lambda L: np.maximum(1, np.ceil(L / delta))
            cc = CollisionChecker(p, delta)
            k_single = np.array([cc.n_points(a, b) for a, b in zip(A, B)])
            k_batch = []
            for a, b in zip(A, B):                    # empty space: batch count of one pair = k
                before = cc.n_state_checks
                cc.is_motion_valid_batch(a[None], b[None])
                k_batch.append(cc.n_state_checks - before)
            ratio = el_2d / delta
            rows.append({"dim": d, "delta": delta, "n_edges": N_LENGTH,
                         "n_length_within_1e-9_of_multiple": int(np.sum(np.abs(ratio - np.round(ratio)) < 1e-9)),
                         "n_bits_differ_linalg_norm_1d_vs_2d": int(np.sum(np_1d != np_2d)),
                         "n_k_differ_linalg_norm_1d_vs_2d": int(np.sum(kk(np_1d) != kk(np_2d))),
                         "n_bits_differ_edge_lengths_1d_vs_2d": int(np.sum(el_1d != el_2d)),
                         "n_k_differ_single_vs_batch": int(np.sum(k_single != np.array(k_batch)))})
    return rows


# --------------------------------------------------------------------------- 9. Prop. 7-8
def run_discretization_error(rng: np.random.Generator) -> Rows:
    print("[9] Propositions 7-8: discrete check vs exact segment-box test")
    rows = []
    for d in DIMS:
        p = box_problem(d, rng)
        LO, HI = p.obstacle_arrays()
        for delta in DELTAS:
            cc = CollisionChecker(p, delta)
            A, B = random_edges(cc, N_DISC, MAX_EDGE, rng)
            accepted = cc.is_motion_valid_batch(A, B)
            t0, t1, hit = chord_intervals(A, B, LO, HI)
            L = np.linalg.norm(B - A, axis=1)
            k = np.maximum(1, np.ceil(L / delta))
            s = L / k
            colliding = hit.any(axis=1)
            false_acc = np.flatnonzero(colliding & accepted)
            chord_ratio, depth_ratio, depth_chord = 0.0, 0.0, 0.0
            for r in false_acc:
                for j in np.flatnonzero(hit[r]):
                    if s[r] > 0:
                        chord_ratio = max(chord_ratio, (t1[r, j] - t0[r, j]) * L[r] / s[r])
                        depth = max_depth(A[r], B[r], LO[j], HI[j], t0[r, j], t1[r, j])
                        depth_ratio = max(depth_ratio, depth / (s[r] / 2))
                        chord = (t1[r, j] - t0[r, j]) * L[r]
                        if chord > 0:
                            depth_chord = max(depth_chord, depth / (chord / 2))
            rows.append({"dim": d, "delta": delta, "n_edges": N_DISC,
                         "n_truly_free": int((~colliding).sum()),
                         "n_truly_colliding": int(colliding.sum()),
                         "n_false_reject": int((~colliding & ~accepted).sum()),
                         "n_false_accept": len(false_acc),
                         "false_accept_share_of_colliding": len(false_acc) / max(1, int(colliding.sum())),
                         "max_missed_chord_over_s": chord_ratio,
                         "max_depth_over_half_s": depth_ratio,
                         "max_depth_over_half_chord": depth_chord})
    return rows


# --------------------------------------------------------------------------- 10. Corollary 2(i)
def run_wall_crossing(rng: np.random.Generator) -> Rows:
    print("[10] Corollary 2(i): crossing a wall of thickness w")
    rows = []
    for w in WALLS:
        wall = Box([50.0, 0.0], [50.0 + w, 100.0])
        p = Problem(name=f"wall_w{w:g}", dim=2, lo=[0.0, 0.0], hi=[100.0, 100.0], start=[10.0, 50.0],
                    goal=[90.0, 50.0], goal_radius=1.0, obstacles=[wall], seed=0)
        for delta in WALL_DELTAS:
            cc = CollisionChecker(p, delta)
            A = np.column_stack([rng.uniform(35.0, 50.0, N_WALL), rng.uniform(10.0, 90.0, N_WALL)])
            B = np.column_stack([rng.uniform(50.0 + w, 65.0 + w, N_WALL), rng.uniform(10.0, 90.0, N_WALL)])
            ok = A[:, 0] < 50.0                    # a strictly before the wall face
            A, B = A[ok], B[ok]
            accepted = cc.is_motion_valid_batch(A, B)
            rows.append({"wall_thickness": w, "delta": delta, "delta_le_w": delta <= w,
                         "n_crossing_edges": len(A), "n_accepted": int(accepted.sum()),
                         "accepted_share": float(accepted.mean())})
    return rows


# --------------------------------------------------------------------------- 11. timing
def run_motion_timing(rng: np.random.Generator) -> Rows:
    print("[11] Seconds per state check (machine dependent)")
    rows = []
    for d in DIMS:
        p = box_problem(d, rng)
        probe = CollisionChecker(p, MOTION_DELTA)
        A, B = random_edges(probe, N_TIMING, MAX_EDGE, rng)

        def loop(cc: CollisionChecker) -> None:
            for a, b in zip(A, B):
                k = cc.n_points(a, b)
                for i in range(1, k + 1):
                    t = i / k
                    if not cc.is_state_valid((1.0 - t) * a + t * b):
                        break

        methods = {"sequential is_state_valid loop": loop,
                   "is_motion_valid": lambda cc: [cc.is_motion_valid(a, b) for a, b in zip(A, B)],
                   "is_motion_valid_batch": lambda cc: cc.is_motion_valid_batch(A, B)}
        for name, f in methods.items():
            cc = CollisionChecker(p, MOTION_DELTA)
            t = time.perf_counter()
            f(cc)
            sec = time.perf_counter() - t
            rows.append({"dim": d, "n_boxes": M_BOXES, "method": name, "n_motions": N_TIMING,
                         "n_state_checks": cc.n_state_checks, "seconds": sec,
                         "us_per_state_check": 1e6 * sec / cc.n_state_checks})
    return rows


def run_info() -> Rows:
    return [{"python": platform.python_version(), "numpy": np.__version__,
             "platform": platform.platform(), "seed": config.SEED}]


# --------------------------------------------------------------------------- 13-14. environments
def _box_distance(x: np.ndarray, LO: np.ndarray, HI: np.ndarray) -> float:
    """Exact Euclidean distance from x to the nearest closed box (inf without boxes)."""
    if len(LO) == 0:
        return math.inf
    gap = np.maximum(np.maximum(LO - x, x - HI), 0.0)
    return float(np.min(np.sqrt(np.sum(gap * gap, axis=1))))


def _clearance(p: Problem, x: np.ndarray) -> float:
    """Distance from x to the nearest obstacle or to the boundary of [lo, hi]."""
    LO, HI = p.obstacle_arrays()
    return min(_box_distance(x, LO, HI), float(np.min(x - p.lo)), float(np.min(p.hi - x)))


def env_checks(p: Problem, delta: float) -> dict:
    """The validity quantities of section 2.4 for one instance (exact geometry, no sampling).

    min_thickness is measured on the part of each box inside [lo, hi]; straight_line_blocked
    uses the exact segment-box test (chord_intervals), not the discretised motion check."""
    LO, HI = p.obstacle_arrays()
    if len(LO):
        thick = float(np.min(np.minimum(HI, p.hi) - np.maximum(LO, p.lo)))
        _, _, hit = chord_intervals(p.start[None, :], p.goal[None, :], LO, HI)
        blocked = bool(hit.any())
    else:
        thick, blocked = math.inf, False
    clear_s, clear_g = _clearance(p, p.start), _clearance(p, p.goal)
    box_dist = min(_box_distance(p.start, LO, HI), _box_distance(p.goal, LO, HI))
    return {
        "n_obstacles": len(LO), "min_thickness": thick, "thickness_over_delta": thick / delta,
        "boxes_inside": bool(np.all(LO >= p.lo) and np.all(HI <= p.hi)),
        "clear_start": clear_s, "clear_goal": clear_g, "goal_ball_free": clear_g >= delta,
        "box_dist_min": box_dist,
        "straight_line_blocked": blocked, "c_min": p.c_min,
    }


def env_violations(c: dict, cls: str, delta: float) -> list[str]:
    """Names of the section 2.4 requirements that the quantities ``c`` break."""
    bad = []
    if c["thickness_over_delta"] < 1.0:
        bad.append("thickness")
    if not c["boxes_inside"]:
        bad.append("inside")
    if c["clear_start"] < delta or not c["goal_ball_free"]:
        bad.append("clearance")
    if cls in ("C1", "C2", "maze2d") and not c["straight_line_blocked"]:
        bad.append("straight_line")
    if cls == "C3" and c["box_dist_min"] <= generators.C3_CLEARANCE:
        # the filter drops every box whose 3-enlargement (a box) holds start or goal, so a
        # kept box is more than 3 away in every norm, Euclidean included
        bad.append("c3_clearance")
    return bad


def _env_deltas() -> dict:
    return generators._load_config()["delta"]


def run_envs_validity(rng: np.random.Generator) -> Rows:
    """Section 2.4, E1-E3: every listed instance rebuilds from its name, has free start and
    goal with clearance >= delta, obstacles at least delta thick and inside the space, and (C1,
    C2, maze) a blocked straight line. ``rng`` is unused: the check is exact."""
    print("[13] Section 2.4: validity of every listed instance")
    deltas = _env_deltas()
    names = (generators.list_problems("tune") + generators.list_problems("report")
             + ["maze2d"])
    rows: Rows = []
    for name in names:
        p = generators.get_problem(name)
        cls = p.meta["cls"]
        delta = deltas[cls]
        c = env_checks(p, delta)
        rows.append({
            "name": name, "cls": cls, "split": ("tune" if name in generators.list_problems("tune")
                                                else "report" if cls != "maze2d" else "-"),
            "dim": p.dim, "delta": delta, **c,
            "gap_center": p.meta.get("gap_center", ""),
            "occupancy": p.meta.get("occupancy", ""),
            "occupancy_se": p.meta.get("occupancy_se", ""),
            "rebuild_equal": generators.get_problem(name) == p,
            "violations": ";".join(env_violations(c, cls, delta)) or "none",
        })
    return rows


def run_envs_negative_controls(rng: np.random.Generator) -> Rows:
    """The checks of run_envs_validity on deliberately broken maps: each must be flagged (and
    the unbroken control must not), otherwise "0 violations" above would prove nothing."""
    print("[14] Section 2.4: negative controls")
    sq = dict(dim=2, lo=[0.0, 0.0], hi=[100.0, 100.0], start=[20.0, 50.0], goal=[80.0, 50.0],
              goal_radius=5.0, seed=0)
    cube = dict(dim=3, lo=[0.0] * 3, hi=[100.0] * 3, start=[10.0] * 3, goal=[90.0] * 3,
                goal_radius=10.0, seed=0)
    good = generators.wall_gap(0.02, 100)
    controls = [
        ("unbroken C1 instance", "C1", 0.5, good, ""),
        ("wall 0.4 thick, delta 0.5", "C1", 0.5,
         Problem(name="thin", obstacles=[Box([49.8, 0.0], [50.2, 40.0]),
                                         Box([49.8, 45.0], [50.2, 100.0])], **sq), "thickness"),
        ("gap containing y = 50", "C1", 0.5,
         Problem(name="axis_gap", obstacles=[Box([48.0, 0.0], [52.0, 49.0]),
                                             Box([48.0, 51.0], [52.0, 100.0])], **sq),
         "straight_line"),
        ("C3 box next to start (filter skipped)", "C3", 1.0,
         Problem(name="unfiltered", obstacles=[Box([11.0] * 3, [30.0] * 3)], **cube),
         "c3_clearance"),
        ("C3 box sticking out of the space", "C3", 1.0,
         Problem(name="outside", obstacles=[Box([99.6, 40.0, 40.0], [115.0, 60.0, 60.0])],
                 **cube), "thickness;inside"),
        ("start inside an obstacle", "C2", 0.5,
         Problem(name="start_in", dim=2, lo=[-24.0, -24.0], hi=[24.0, 24.0], start=[-20.0, 0.0],
                 goal=[20.0, 0.0], goal_radius=5.0, seed=0,
                 obstacles=[Box([-21.0, -10.0], [21.0, 10.0])]), "clearance"),
    ]
    rows: Rows = []
    for label, cls, delta, p, expected in controls:
        found = ";".join(env_violations(env_checks(p, delta), cls, delta))
        rows.append({"control": label, "cls": cls, "delta": delta,
                     "expected_violations": expected or "none", "detected": found or "none",
                     "match": found == expected})
    return rows


# --------------------------------------------------------------------------- 4b. bookkeeping
BOOK_BUGS = {
    "correct": "trace and Result use the same counters and clock",
    "two counters": "Result.n_state_checks counts motion points only, trace counts every check",
    "time clipped to budget": "time_total = min(elapsed, budget), trace times unclipped",
    "two clocks": "trace timed from planner construction, time_total from the start of solve",
    "two meanings of n_samples": "Result.n_samples counts accepted samples, trace counts every draw",
}


def _two_segment_run(p: Problem, rng: np.random.Generator, bug: str, setup: float = 0.0,
                     budget: float | None = None, max_samples: int = BOOK_SAMPLES) -> Result:
    """Sample w, accept the path start -> w -> goal when both motions are valid; write a trace
    row each time the best cost decreases. Time is simulated and deterministic: 1e-5 s per state
    check plus 1e-6 s per sample. ``bug`` selects one bookkeeping mistake (BOOK_BUGS)."""
    ck = CollisionChecker(p, delta=1.0)
    draws = accepted = motion_points = 0
    clock = lambda: 1e-5 * ck.n_state_checks + 1e-6 * draws          # noqa: E731
    origin = clock() - (setup if bug == "two clocks" else 0.0)
    best, path, trace = math.inf, np.empty((0, p.dim)), []
    while draws < max_samples and (budget is None or clock() - origin < budget):
        w = rng.uniform(p.lo, p.hi)
        draws += 1
        if not ck.is_state_valid(w):
            continue
        accepted += 1
        before = ck.n_state_checks
        ok = ck.is_motion_valid(p.start, w) and ck.is_motion_valid(w, p.goal)
        motion_points += ck.n_state_checks - before
        if not ok:
            continue
        c = float(np.linalg.norm(w - p.start) + np.linalg.norm(p.goal - w))
        if c < best:
            best, path = c, np.vstack([p.start, w, p.goal])
            trace.append((clock() - origin, draws, ck.n_state_checks, best))
    elapsed = clock() - origin
    n_state, n_samples, time_total = ck.n_state_checks, draws, elapsed
    if bug == "two counters":
        n_state = motion_points
    elif bug == "time clipped to budget":
        time_total = min(elapsed, budget)
    elif bug == "two clocks":
        time_total = elapsed - setup
    elif bug == "two meanings of n_samples":
        n_samples = accepted
    ok = bool(trace)
    return Result(planner="TwoSegment", problem=p.name, seed=0, success=ok,
                  t_first=trace[0][0] if ok else math.inf, checks_first=trace[0][2] if ok else -1,
                  cost=best, path=path, n_nodes=accepted, n_samples=n_samples,
                  n_state_checks=n_state, n_motion_checks=ck.n_motion_checks,
                  time_total=time_total, trace=trace)


def _clopper_pearson(k: int, n: int, level: float = 0.95) -> tuple[float, float]:
    """Exact (Clopper-Pearson) confidence interval for a binomial share k / n."""
    a = (1.0 - level) / 2.0
    lo = 0.0 if k == 0 else float(stats.beta.ppf(a, k, n - k + 1))
    hi = 1.0 if k == n else float(stats.beta.ppf(1.0 - a, k + 1, n - k))
    return lo, hi


def run_bookkeeping_faults(rng: np.random.Generator) -> Rows:
    print("[4b] Proposition 4: bookkeeping bugs of a real planner run")
    boxes = []
    for _ in range(12):
        lo = rng.uniform(15.0, 80.0, size=2)
        boxes.append(Box(lo, lo + rng.uniform(5.0, 15.0, size=2)))
    p = Problem(name="two_segment", dim=2, lo=[0.0, 0.0], hi=[100.0, 100.0], start=[5.0, 5.0],
                goal=[95.0, 95.0], goal_radius=1.0, obstacles=boxes, seed=0)
    variants = [("correct", {}), ("two counters", {}),
                ("time clipped to budget", {"budget": BOOK_BUDGET, "max_samples": 10**9})]
    variants += [("two clocks", {"setup": s}) for s in BOOK_SETUPS]
    variants += [("two meanings of n_samples", {})]
    rows = []
    for bug, kw in variants:
        n_succ = n_flag = 0
        msgs: dict[str, int] = {}
        for _ in range(N_BOOK):
            r = _two_segment_run(p, rng, bug, **kw)
            n_succ += r.success
            v = check_result(r, p)
            n_flag += bool(v)
            for m in v:
                key = m.split("=")[0]
                msgs[key] = msgs.get(key, 0) + 1
        share = n_flag / N_BOOK
        lo, hi = _clopper_pearson(n_flag, N_BOOK)
        rows.append({"variant": bug, "setup_s": kw.get("setup", ""), "budget_s": kw.get("budget", ""),
                     "description": BOOK_BUGS[bug], "n_runs": N_BOOK, "n_success": n_succ,
                     "n_flagged": n_flag, "share_flagged": share, "share_ci95_low": lo,
                     "share_ci95_high": hi,
                     "p_flagged_at_least_once_in_runs": 1.0 - (1.0 - share) ** BOOK_RUNS,
                     "p_at_least_once_from_ci_low": 1.0 - (1.0 - lo) ** BOOK_RUNS,
                     "runs": BOOK_RUNS, "messages": "; ".join(f"{k} ({c})" for k, c in sorted(msgs.items()))})
    return rows


RUNS: list[tuple[Callable[[np.random.Generator], Rows], str]] = [
    (run_cmin_lower_bound, "cmin_lower_bound.csv"),
    (run_gap_upper_bound, "gap_upper_bound.csv"),
    (run_check_result_faults, "check_result_faults.csv"),
    (run_json_roundtrip, "json_roundtrip.csv"),
    (run_state_reference, "state_reference.csv"),
    (run_endpoint_exact, "endpoint_exact.csv"),
    (run_motion_count, "motion_count.csv"),
    (run_batch_equivalence, "batch_equivalence.csv"),
    (run_length_consistency, "length_consistency.csv"),
    (run_discretization_error, "discretization_error.csv"),
    (run_wall_crossing, "wall_crossing.csv"),
    (run_motion_timing, "motion_timing.csv"),
    (run_bookkeeping_faults, "bookkeeping_faults.csv"),        # appended: earlier streams unchanged
    (run_envs_validity, "envs_validity.csv"),                   # appended after the above
    (run_envs_negative_controls, "envs_negative_controls.csv"),
]


def main() -> None:
    # One random stream per table, seeded by (SEED, table index): changing one table (e.g.
    # adding a fault kind) leaves the numbers of every other table as they are.
    for i, (run, name) in enumerate(RUNS):
        save_table(run(np.random.default_rng([config.SEED, i])), name)
    save_table(run_info(), "run_info.csv")


if __name__ == "__main__":
    main()

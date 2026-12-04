"""Core types: numerical checks of the statements in reports/core_env/theory.md.

Writes reports/core_env/tables/*.csv:

1. cmin_lower_bound.csv   Proposition 2: every polyline from start to goal is at least c_min long
                          (random polylines, d = 2, 3, 4).
2. gap_upper_bound.csv    Corollary of Prop. 2: the gap measured against c_min is never smaller
                          than the gap against the true optimum c* (random c_min <= c* <= c).
3. check_result_faults.csv  Proposition 4: check_result reports every injected fault under the
                          right invariant (I1, I2, I3) and raises no false alarm on consistent
                          results (d = 2, 3, 4).
4. json_roundtrip.csv     Result.to_dict -> strict JSON (allow_nan=False) -> from_dict returns
                          the same record, for successes and failures.
5. run_info.csv           Python / numpy versions, platform, seed.

Usage:
    python scripts/check_core_env.py
"""

from __future__ import annotations

import copy
import csv
import json
import math
import platform
from collections.abc import Callable

import numpy as np

from sbp import config
from sbp.core.types import Problem, Result, check_result

PART = "core_env"
DIMS = (2, 3, 4)
N_PATHS = 20_000            # random polylines per dimension (Prop. 2)
K_RANGE = (2, 12)           # number of vertices of a polyline, inclusive range
N_GAP = 100_000             # random (c_min, c*, c) triples
N_FAULT_TRIALS = 200        # trials per (fault, dimension)
N_JSON = 300                # results per dimension for the JSON round trip

TABLES, _ = config.part_dirs(PART)


Rows = list[dict]


def _fmt(v: object) -> object:
    return f"{v:.6g}" if isinstance(v, (float, np.floating)) else v


def save_table(rows: Rows, name: str) -> None:
    """Write a list of dicts as CSV (floats with 6 significant digits)."""
    path = TABLES / name
    with path.open("w", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0]))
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
    def f(r: Result, rng: np.random.Generator) -> None:
        r.path = r.path.copy()
        r.path[i] += rng.uniform(0.5, 5.0) * rng.choice([-1.0, 1.0], size=r.path.shape[1])
    return f


def _trace_cost_up(r: Result, rng: np.random.Generator) -> None:
    last = r.trace[-1]
    r.trace.append((last[0] + 0.01, last[1] + 1, last[2] + 1, last[3] * (1 + rng.uniform(0.01, 0.2))))


def _trace_time_back(r: Result, rng: np.random.Generator) -> None:
    t0, s0, c0, b0 = r.trace[0]
    r.trace.insert(1, (t0 * rng.uniform(0.1, 0.9), s0 + 1, c0 + 1, b0 * 0.999))


def _drop_last_trace(r: Result, rng: np.random.Generator) -> None:
    if len(r.trace) == 1:                                     # keep the fault meaningful
        r.trace[0] = (r.trace[0][0], r.trace[0][1], r.trace[0][2], r.cost * 1.2)
    else:
        r.trace.pop()


def _cost_scaled(r: Result, rng: np.random.Generator) -> None:
    r.cost *= rng.uniform(0.5, 0.95)


def _cost_below_cmin(r: Result, rng: np.random.Generator) -> None:
    p_start, p_goal = r.path[0].copy(), r.path[-1].copy()
    c_min = float(np.linalg.norm(p_goal - p_start))
    r.path = np.vstack([p_start, p_goal])
    r.cost = c_min * rng.uniform(0.5, 0.99)
    r.trace = [(r.t_first, r.trace[0][1], r.checks_first, r.cost)]


# name -> (mutation, invariant that must be reported)
FAULTS: dict[str, tuple[Callable[[Result, np.random.Generator], None], str]] = {
    "t_first = inf while success": (lambda r, g: setattr(r, "t_first", math.inf), "I1"),
    "checks_first = -1 while success": (lambda r, g: setattr(r, "checks_first", -1), "I1"),
    "cost = inf while success": (lambda r, g: setattr(r, "cost", math.inf), "I1"),
    "empty path while success": (lambda r, g: setattr(r, "path", np.empty((0, r.path.shape[1]))), "I1"),
    "checks_first > n_state_checks": (lambda r, g: setattr(r, "n_state_checks", r.checks_first - 1), "I1"),
    "trace time goes back": (_trace_time_back, "I2"),
    "trace best_cost increases": (_trace_cost_up, "I2"),
    "trace last best_cost != cost": (_drop_last_trace, "I2"),
    "trace[0] != (t_first, checks_first)": (lambda r, g: setattr(r, "checks_first", r.checks_first + 1), "I2"),
    "path does not start at start": (_shift_vertex(0), "I3"),
    "path does not end at goal": (_shift_vertex(-1), "I3"),
    "cost != path length": (_cost_scaled, "I3"),
    "cost < c_min": (_cost_below_cmin, "I3"),
}


def run_check_result_faults(rng: np.random.Generator) -> Rows:
    print("[3] Proposition 4: check_result on consistent and faulty results")
    rows = []
    for d in DIMS:
        p = empty_problem(d)
        flagged = sum(bool(check_result(consistent_result(p, rng), p)) for _ in range(N_FAULT_TRIALS))
        flagged += sum(bool(check_result(failure_result(p), p)) for _ in range(N_FAULT_TRIALS))
        rows.append({"dim": d, "case": "consistent (no fault)", "expected": "-",
                     "n_trials": 2 * N_FAULT_TRIALS, "n_flagged": flagged, "n_right_invariant": 0})
        for name, (mutate, tag) in FAULTS.items():
            n_flag = n_tag = 0
            for _ in range(N_FAULT_TRIALS):
                r = copy.deepcopy(consistent_result(p, rng))
                mutate(r, rng)
                v = check_result(r, p)
                n_flag += bool(v)
                n_tag += any(m.startswith(tag) for m in v)
            rows.append({"dim": d, "case": name, "expected": tag, "n_trials": N_FAULT_TRIALS,
                         "n_flagged": n_flag, "n_right_invariant": n_tag})
    return rows


# --------------------------------------------------------------------------- 4. JSON
def run_json_roundtrip(rng: np.random.Generator) -> Rows:
    print("[4] Result -> strict JSON -> Result")
    rows = []
    for d in DIMS:
        p = empty_problem(d)
        for kind in ("success", "failure"):
            n_strict = n_equal = 0
            for _ in range(N_JSON):
                r = consistent_result(p, rng) if kind == "success" else failure_result(p)
                try:
                    text = json.dumps(r.to_dict(), allow_nan=False)
                except ValueError:
                    continue
                n_strict += 1
                n_equal += Result.from_dict(json.loads(text)).to_dict() == r.to_dict()
            rows.append({"dim": d, "kind": kind, "n_results": N_JSON, "n_strict_json": n_strict,
                         "n_roundtrip_equal": n_equal})
    return rows


def run_info() -> Rows:
    return [{"python": platform.python_version(), "numpy": np.__version__,
             "platform": platform.platform(), "seed": config.SEED}]


def main() -> None:
    rng = np.random.default_rng(config.SEED)
    save_table(run_cmin_lower_bound(rng), "cmin_lower_bound.csv")
    save_table(run_gap_upper_bound(rng), "gap_upper_bound.csv")
    save_table(run_check_result_faults(rng), "check_result_faults.csv")
    save_table(run_json_roundtrip(rng), "json_roundtrip.csv")
    save_table(run_info(), "run_info.csv")


if __name__ == "__main__":
    main()

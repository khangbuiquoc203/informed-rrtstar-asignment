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

Collision checker (theory.md section 2.3):

5. state_reference.csv      Prop. 6: is_state_valid and the vectorised mask agree with a loop over
                            Box.contains, with many points exactly on faces, edges and corners.
6. endpoint_exact.csv       Lemma 1: (1 - t) a + t b at t = 1 equals b bit for bit; a + t (b - a)
                            often does not.
7. motion_count.csv         Prop. 9(a): result and counter of is_motion_valid equal a sequential
                            early-exit loop over is_state_valid.
8. batch_equivalence.csv    Prop. 9(b): is_motion_valid_batch equals sequential calls.
9. discretization_error.csv Prop. 7-8: against an exact segment-box test (slab method), no false
                            rejection; missed chords shorter than s; penetration at most s / 2.
10. wall_crossing.csv       Corollary 2(i): no motion crossing a wall of thickness w is accepted
                            when delta <= w; crossings appear when delta > w.
11. motion_timing.csv       Seconds per state check, vectorised vs loop (machine dependent).

12. run_info.csv            Python / numpy versions, platform, seed.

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
from collections.abc import Callable

import numpy as np

from sbp import config
from sbp.core.types import Box, Problem, Result, check_result
from sbp.env.collision import CollisionChecker

PART = "core_env"
DIMS = (2, 3, 4)
N_PATHS = 20_000            # random polylines per dimension (Prop. 2)
K_RANGE = (2, 12)           # number of vertices of a polyline, inclusive range
N_GAP = 100_000             # random (c_min, c*, c) triples
N_FAULT_TRIALS = 200        # trials per (fault, dimension)
N_JSON = 300                # results per dimension for the JSON round trip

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
WALLS = (1.0, 2.0, 4.0)                 # Corollary 2(i): wall thickness ...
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
    for d in DIMS:
        p = box_problem(d, rng)
        seq, bat = CollisionChecker(p, MOTION_DELTA), CollisionChecker(p, MOTION_DELTA)
        A, B = random_edges(seq, N_MOTION, MAX_EDGE, rng)
        expected = np.array([seq.is_motion_valid(a, b) for a, b in zip(A, B)])
        got = bat.is_motion_valid_batch(A, B)
        rows.append({"dim": d, "n_pairs": N_MOTION, "n_valid": int(expected.sum()),
                     "n_result_mismatch": int((got != expected).sum()),
                     "state_checks_sequential": seq.n_state_checks,
                     "state_checks_batch": bat.n_state_checks,
                     "motion_checks_sequential": seq.n_motion_checks,
                     "motion_checks_batch": bat.n_motion_checks})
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
            chord_ratio, depth_ratio = 0.0, 0.0
            for r in false_acc:
                for j in np.flatnonzero(hit[r]):
                    if s[r] > 0:
                        chord_ratio = max(chord_ratio, (t1[r, j] - t0[r, j]) * L[r] / s[r])
                        depth = max_depth(A[r], B[r], LO[j], HI[j], t0[r, j], t1[r, j])
                        depth_ratio = max(depth_ratio, depth / (s[r] / 2))
            rows.append({"dim": d, "delta": delta, "n_edges": N_DISC,
                         "n_truly_free": int((~colliding).sum()),
                         "n_truly_colliding": int(colliding.sum()),
                         "n_false_reject": int((~colliding & ~accepted).sum()),
                         "n_false_accept": len(false_acc),
                         "false_accept_share_of_colliding": len(false_acc) / max(1, int(colliding.sum())),
                         "max_missed_chord_over_s": chord_ratio,
                         "max_depth_over_half_s": depth_ratio})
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


def main() -> None:
    rng = np.random.default_rng(config.SEED)
    save_table(run_cmin_lower_bound(rng), "cmin_lower_bound.csv")
    save_table(run_gap_upper_bound(rng), "gap_upper_bound.csv")
    save_table(run_check_result_faults(rng), "check_result_faults.csv")
    save_table(run_json_roundtrip(rng), "json_roundtrip.csv")
    save_table(run_state_reference(rng), "state_reference.csv")
    save_table(run_endpoint_exact(rng), "endpoint_exact.csv")
    save_table(run_motion_count(rng), "motion_count.csv")
    save_table(run_batch_equivalence(rng), "batch_equivalence.csv")
    save_table(run_discretization_error(rng), "discretization_error.csv")
    save_table(run_wall_crossing(rng), "wall_crossing.csv")
    save_table(run_motion_timing(rng), "motion_timing.csv")
    save_table(run_info(), "run_info.csv")


if __name__ == "__main__":
    main()

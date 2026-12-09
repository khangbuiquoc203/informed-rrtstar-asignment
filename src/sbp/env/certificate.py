"""Exact feasibility certificate for box worlds (used for C3) and an upper bound on c*.

``certify(problem)`` looks for a collision-free path with a deterministic grid search and
then checks every segment of it exactly, so a returned path is a proof that the instance is
feasible, independent of any sampling planner (filtering instances with a planner would keep
exactly the instances that planner solves). Its length is an upper bound U >= c*, which with
the lower bound c_min = ||goal - start|| brackets the optimality gap of a solution of cost c:
(c - U)/U <= (c - c*)/c* <= (c - c_min)/c_min.

Method:
1. Split X = [lo, hi] into ``n_cells`` cells per axis. A cell is free only if the closed cell
   does not meet any closed obstacle box (touching counts as blocked).
2. Breadth-first search over free cells with the 3^d - 1 neighbours (faces, edges, corners),
   vectorised as shifted boolean masks; the start and goal cells must be free.
3. Path = start, centres of the intermediate cells, goal. Every segment is checked exactly
   (``segment_free``); then a greedy shortcut joins each point to the farthest later point
   whose segment is still free, which only shortens the path (triangle inequality).

The certificate is one-sided: "not certified" does NOT mean infeasible (a passage narrower
than a cell is invisible to the grid; a finer grid may certify it). Cost: O(n_cells^d * 3^d)
for the search and O(k^2 * m * d) for the shortcut of a k-point path among m boxes.
Written for this project.
"""

from __future__ import annotations

import itertools
import math
from dataclasses import dataclass, field

import numpy as np

from sbp.core.types import Problem


def segment_hits_box(a: np.ndarray, b: np.ndarray, lo: np.ndarray, hi: np.ndarray) -> bool:
    """True iff the closed segment [a, b] meets the closed box [lo, hi] (touching included).

    Exact slab method: the segment a + t (b - a), t in [0, 1], is inside slab i for t in an
    interval; the segment meets the box iff the intersection of these intervals is non-empty.
    """
    t0, t1 = 0.0, 1.0
    for ai, bi, l, h in zip(a.tolist(), b.tolist(), lo.tolist(), hi.tolist()):
        di = bi - ai
        if di == 0.0:
            if ai < l or ai > h:
                return False
            continue
        u, v = (l - ai) / di, (h - ai) / di
        if u > v:
            u, v = v, u
        t0, t1 = max(t0, u), min(t1, v)
        if t0 > t1:
            return False
    return True


def segment_free(problem: Problem, a: np.ndarray, b: np.ndarray) -> bool:
    """True iff the closed segment [a, b] lies in X and meets no closed obstacle box."""
    a, b = np.asarray(a, dtype=float), np.asarray(b, dtype=float)
    inside = (np.all(a >= problem.lo) and np.all(a <= problem.hi)
              and np.all(b >= problem.lo) and np.all(b <= problem.hi))   # X is convex
    return bool(inside) and not any(segment_hits_box(a, b, o.lo, o.hi) for o in problem.obstacles)


def point_box_distance(x: np.ndarray, lo: np.ndarray, hi: np.ndarray) -> float:
    """Euclidean distance from point x to the closed box [lo, hi] (0 inside)."""
    return float(np.linalg.norm(np.maximum(0.0, np.maximum(lo - x, x - hi))))


def segment_box_distance(a: np.ndarray, b: np.ndarray, lo: np.ndarray, hi: np.ndarray) -> float:
    """Exact Euclidean distance between the segment [a, b] and the closed box [lo, hi].

    Along x(t) = a + t (b - a), each axis contributes max(0, lo_i - x_i, x_i - hi_i), which is
    affine in t between the breakpoints where x_i crosses lo_i or hi_i. So the squared distance
    is a quadratic on each piece; its minimum on a piece is at the clamped vertex or an end.
    """
    a, b = np.asarray(a, dtype=float), np.asarray(b, dtype=float)
    lo, hi = np.asarray(lo, dtype=float), np.asarray(hi, dtype=float)
    if segment_hits_box(a, b, lo, hi):            # exactly 0, consistent with the exact hit test
        return 0.0
    d = b - a
    ts = {0.0, 1.0}
    for i in range(len(a)):
        if d[i] != 0.0:
            ts.update(t for t in ((lo[i] - a[i]) / d[i], (hi[i] - a[i]) / d[i]) if 0.0 < t < 1.0)
    ts = sorted(ts)
    best = min(point_box_distance(a, lo, hi), point_box_distance(b, lo, hi))
    for t0, t1 in zip(ts[:-1], ts[1:]):
        xm = a + 0.5 * (t0 + t1) * d
        u = np.where(xm < lo, lo - a, np.where(xm > hi, a - hi, 0.0))      # piece: u + v t
        v = np.where(xm < lo, -d, np.where(xm > hi, d, 0.0))
        alpha, beta = float(v @ v), float(u @ v)
        t = min(max(-beta / alpha, t0), t1) if alpha > 0.0 else t0
        best = min(best, point_box_distance(a + t * d, lo, hi))
    return best


def path_clearance(problem: Problem, path: np.ndarray) -> float:
    """Smallest distance from the polyline ``path`` to any obstacle box (inf without boxes)."""
    return min((segment_box_distance(path[i], path[i + 1], o.lo, o.hi)
                for i in range(len(path) - 1) for o in problem.obstacles), default=math.inf)


def path_length(path: np.ndarray) -> float:
    return float(np.linalg.norm(np.diff(path, axis=0), axis=1).sum()) if len(path) > 1 else 0.0


@dataclass(frozen=True)
class Certificate:
    """Result of :func:`certify`. ``certified`` => ``path`` (k, d) goes from start to goal with
    every segment free and ``length`` = its length >= c*. Otherwise path is (0, d), length inf."""

    problem: str
    n_cells: int
    certified: bool
    path: np.ndarray = field(repr=False)
    length: float
    reason: str


def _free_cells(problem: Problem, n: int) -> tuple[np.ndarray, np.ndarray]:
    d = problem.dim
    h = (problem.hi - problem.lo) / n
    free = np.ones((n,) * d, dtype=bool)
    for o in problem.obstacles:
        # cell k on axis i spans [lo + k h, lo + (k+1) h]; it meets [o.lo, o.hi] (closed) iff
        # lo + k h <= o.hi and lo + (k+1) h >= o.lo
        sl = []
        for i in range(d):
            k0 = math.ceil((o.lo[i] - problem.lo[i]) / h[i]) - 1
            k1 = math.floor((o.hi[i] - problem.lo[i]) / h[i])
            sl.append(slice(max(k0, 0), min(k1, n - 1) + 1))
        free[tuple(sl)] = False
    return free, h


def _cell_of(problem: Problem, x: np.ndarray, h: np.ndarray, n: int) -> tuple[int, ...]:
    return tuple(np.clip(np.floor((x - problem.lo) / h).astype(int), 0, n - 1).tolist())


def _bfs(free: np.ndarray, s: tuple[int, ...], g: tuple[int, ...]) -> list[tuple[int, ...]] | None:
    n, d = free.shape[0], free.ndim
    dist = np.full(free.shape, -1, dtype=np.int32)
    dist[s] = 0
    frontier = np.zeros_like(free)
    frontier[s] = True
    shifts = [o for o in itertools.product((-1, 0, 1), repeat=d) if any(o)]
    k = 0
    while frontier.any() and dist[g] < 0:
        k += 1
        nxt = np.zeros_like(free)
        for o in shifts:
            src = tuple(slice(max(-c, 0), n - max(c, 0)) for c in o)
            dst = tuple(slice(max(c, 0), n - max(-c, 0)) for c in o)
            nxt[dst] |= frontier[src]
        nxt &= free & (dist < 0)
        dist[nxt] = k
        frontier = nxt
    if dist[g] < 0:
        return None
    path, cur = [g], g
    while dist[cur] > 0:                        # walk back along strictly decreasing distance
        for o in shifts:
            nb = tuple(c + oo for c, oo in zip(cur, o))
            if all(0 <= c < n for c in nb) and dist[nb] == dist[cur] - 1:
                cur = nb
                path.append(cur)
                break
    return path[::-1]


def _shortcut(problem: Problem, pts: list[np.ndarray]) -> list[np.ndarray]:
    out, i = [pts[0]], 0
    while i < len(pts) - 1:
        j = len(pts) - 1
        while j > i + 1 and not segment_free(problem, pts[i], pts[j]):
            j -= 1
        out.append(pts[j])
        i = j
    return out


def certify(problem: Problem, n_cells: int = 25) -> Certificate:
    """Deterministic feasibility certificate (see module docstring)."""
    if isinstance(n_cells, (bool, np.bool_)) or not isinstance(n_cells, (int, np.integer)) \
            or n_cells < 2:
        raise ValueError(f"n_cells must be an integer >= 2, got {n_cells!r}")
    n_cells, d = int(n_cells), problem.dim

    def fail(reason: str) -> Certificate:
        return Certificate(problem.name, n_cells, False, np.zeros((0, d)), math.inf, reason)

    free, h = _free_cells(problem, n_cells)
    s, g = _cell_of(problem, problem.start, h, n_cells), _cell_of(problem, problem.goal, h, n_cells)
    if not (free[s] and free[g]):
        return fail("start or goal cell blocked")
    cells = _bfs(free, s, g)
    if cells is None:
        return fail("no grid path")
    pts = [problem.start] + [problem.lo + (np.array(c) + 0.5) * h for c in cells[1:-1]] \
        + [problem.goal]
    if not all(segment_free(problem, pts[i], pts[i + 1]) for i in range(len(pts) - 1)):
        return fail("grid path failed the exact segment check")
    path = np.array(_shortcut(problem, pts), dtype=float)
    return Certificate(problem.name, n_cells, True, path, path_length(path), "ok")

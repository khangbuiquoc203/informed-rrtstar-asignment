"""Path and run metrics: length, clearance, smoothness, success rate (with a Wilson interval).

Definitions (path = polyline x_0, ..., x_k as a (k+1, d) array)
- ``path_length``  = sum_i |x_{i+1} - x_i|: the cost the planners minimise.
- ``clearance``    = min over segments and obstacle boxes of the exact segment–box distance
  (sbp.env.certificate.segment_box_distance, slab method). It is 0 when the path touches a box;
  a path accepted by the discretised checker can cut a box corner by at most delta/2
  (reports/core_env/theory.md, Proposition 8), so 0 is possible and is reported as such.
  ``bounds=True`` also counts the distance to the boundary of X.
- ``smoothness``   = sum of the turning angles theta_i in [0, pi] between consecutive non-zero
  segments (radians): 0 for a straight path, larger for a zig-zag. ``max_turn`` is the largest
  theta_i. Zero-length segments are skipped (they have no direction).
- ``success_rate`` = s / n with the Wilson score interval at level ``conf`` (good coverage for
  small n and for rates near 0 or 1, unlike the normal approximation).
- ``success_at``   = fraction of runs whose first solution came at or before each time t
  (the success-vs-time curve; a failed run counts as never).

Costs: path_length, smoothness O(k·d); clearance O(k·m·d) for m boxes.
"""

from __future__ import annotations

import math
from collections.abc import Iterable, Sequence

import numpy as np
from scipy import stats

from sbp.core.types import Problem
from sbp.env.certificate import segment_box_distance


def _path(path: np.ndarray) -> np.ndarray:
    P = np.asarray(path, dtype=float)
    if P.ndim != 2:
        raise ValueError(f"path must have shape (k, d), got {P.shape}")
    return P


def path_length(path: np.ndarray) -> float:
    """Euclidean length of the polyline (0 for fewer than two points)."""
    P = _path(path)
    if len(P) < 2:
        return 0.0
    return float(np.linalg.norm(np.diff(P, axis=0), axis=1).sum())


def clearance(path: np.ndarray, problem: Problem, *, bounds: bool = False) -> float:
    """Smallest distance from the path to an obstacle box (and to the boundary of X if
    ``bounds``); inf for a map without boxes when ``bounds`` is False."""
    P = _path(path)
    best = math.inf
    for a, b in zip(P[:-1], P[1:]):
        for o in problem.obstacles:
            best = min(best, segment_box_distance(a, b, o.lo, o.hi))
    if len(P) == 1:
        for o in problem.obstacles:
            best = min(best, segment_box_distance(P[0], P[0], o.lo, o.hi))
    if bounds:
        # X is a box and the segments lie in it: the distance to its boundary is attained at a
        # vertex of the path (it is concave along a segment)
        best = min(best, float(np.min(np.minimum(P - problem.lo, problem.hi - P))))
    return best


def turning_angles(path: np.ndarray) -> np.ndarray:
    """Angles in [0, pi] between consecutive non-zero segments."""
    P = _path(path)
    D = np.diff(P, axis=0)
    L = np.linalg.norm(D, axis=1)
    D = D[L > 0] / L[L > 0, None]
    if len(D) < 2:
        return np.zeros(0)
    # 2 atan2(|u - v|, |u + v|) for unit u, v: accurate near 0 and pi, where arccos of the dot
    # product loses half the digits (W. Kahan, "How futile are mindless assessments of
    # roundoff in floating-point computation?", 2006)
    u, v = D[:-1], D[1:]
    return 2.0 * np.arctan2(np.linalg.norm(u - v, axis=1), np.linalg.norm(u + v, axis=1))


def smoothness(path: np.ndarray) -> float:
    """Sum of the turning angles (radians); 0 for a straight path."""
    return float(turning_angles(path).sum())


def max_turn(path: np.ndarray) -> float:
    """Largest turning angle (radians); 0 for a straight path."""
    a = turning_angles(path)
    return float(a.max()) if len(a) else 0.0


def success_rate(flags: Iterable[bool], conf: float = 0.95) -> tuple[float, float, float]:
    """(rate, low, high): s/n and the Wilson score interval at level ``conf``."""
    f = [bool(x) for x in flags]
    n = len(f)
    if n == 0:
        raise ValueError("success_rate needs at least one run")
    s = sum(f)
    p = s / n
    z = float(stats.norm.ppf(0.5 + conf / 2))
    den = 1 + z * z / n
    mid = (p + z * z / (2 * n)) / den
    half = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / den
    return p, max(0.0, mid - half), min(1.0, mid + half)


def success_at(t_first: Sequence[float], times: Sequence[float]) -> np.ndarray:
    """Fraction of runs with t_first <= t for each t in ``times`` (inf = failed run)."""
    tf = np.sort(np.asarray(t_first, dtype=float))
    if len(tf) == 0:
        raise ValueError("success_at needs at least one run")
    return np.searchsorted(tf, np.asarray(times, dtype=float), side="right") / len(tf)


def cost_at(trace: Sequence[tuple], t: float, *, axis: int = 0) -> float:
    """Best cost of a run at time (axis 0) or sample count (axis 1) ``t``, from its trace rows
    (t, n_samples, n_state_checks, best_cost); inf before the first solution."""
    best = math.inf
    for row in trace:
        if row[axis] <= t:
            best = row[3]
        else:
            break
    return best

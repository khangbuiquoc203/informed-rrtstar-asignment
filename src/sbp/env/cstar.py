"""Closed-form optimal cost c* of the 2-D classes (C1, C2, maze2d) and the path reaching it.

Obstacles are closed boxes, so c* is an infimum: the shortest paths touch obstacle corners
and are not themselves collision-free. ``witness_path(problem, margin)`` returns that corner
path for ``margin = 0`` (its length is exactly c*) and, for ``margin > 0``, the same path with
every corner moved ``margin`` away from the obstacle into free space, which is collision-free
and longer than c* by O(margin). Proofs of optimality: reports/envs/theory.md.

- C1 (wall x in [48, 52] with a gap [y_g - h/2, y_g + h/2], start (20, 50), goal (80, 50)):
  c* = 2 * sqrt(28^2 + e^2) + 4, with e the distance from y = 50 to the gap edge nearest to it.
- C2 (block [-w/2, w/2] x [-10, 10], start (-20, 0), goal (20, 0)):
  c* = 2 * sqrt((20 - w/2)^2 + 10^2) + w, independent of the map size L.
- maze2d: the path through the six wall corners (26, 47), (30, 47), (48, 13), (52, 13),
  (70, 47), (74, 47); c* = 2*sqrt(16^2 + 17^2) + 2*sqrt(18^2 + 34^2) + 12 = 135.632...

Parameters are read from the problem (meta and obstacles), never copied by hand.
"""

from __future__ import annotations

import math

import numpy as np

from sbp.core.types import Problem


def _length(path: np.ndarray) -> float:
    return float(np.linalg.norm(np.diff(path, axis=0), axis=1).sum())


def _c1_corners(problem: Problem, margin: float) -> list[tuple[float, float]]:
    lower, upper = sorted(problem.obstacles, key=lambda b: float(b.lo[1]))
    x0, x1 = float(lower.lo[0]), float(lower.hi[0])
    gap_lo, gap_hi = float(lower.hi[1]), float(upper.lo[1])
    y_mid = float(problem.start[1])
    # the gap edge nearest to the start-goal line; move into the gap by `margin`
    e = gap_lo + margin if abs(gap_lo - y_mid) <= abs(gap_hi - y_mid) else gap_hi - margin
    return [(x0, e), (x1, e)]


def _c2_corners(problem: Problem, margin: float) -> list[tuple[float, float]]:
    (block,) = problem.obstacles
    y = float(block.hi[1]) + margin                # pass above (symmetric to below)
    return [(float(block.lo[0]), y), (float(block.hi[0]), y)]


def _maze_corners(problem: Problem, margin: float) -> list[tuple[float, float]]:
    pts = []
    for b in sorted(problem.obstacles, key=lambda b: float(b.lo[0])):
        from_bottom = float(b.lo[1]) <= float(problem.lo[1])
        y = float(b.hi[1]) + margin if from_bottom else float(b.lo[1]) - margin
        pts += [(float(b.lo[0]), y), (float(b.hi[0]), y)]
    return pts


_CORNERS = {"C1": _c1_corners, "C2": _c2_corners, "maze2d": _maze_corners}


def _cls(problem: Problem) -> str:
    cls = problem.meta.get("cls")
    if cls not in _CORNERS:
        raise ValueError(f"no closed form for class {cls!r} (only {sorted(_CORNERS)})")
    return cls


def witness_path(problem: Problem, margin: float = 0.0) -> np.ndarray:
    """Shortest path start -> corners -> goal; with ``margin > 0`` it avoids the closed boxes."""
    if not (math.isfinite(margin) and margin >= 0.0):
        raise ValueError(f"margin must be finite and >= 0, got {margin!r}")
    corners = _CORNERS[_cls(problem)](problem, margin)
    return np.array([problem.start, *corners, problem.goal], dtype=float)


def closed_form_cstar(problem: Problem) -> float:
    """c* of C1, C2 or maze2d by its formula (equal to the length of ``witness_path``)."""
    cls = _cls(problem)
    if cls == "C1":
        lower, upper = sorted(problem.obstacles, key=lambda b: float(b.lo[1]))
        y_mid = float(problem.start[1])
        e = min(abs(float(lower.hi[1]) - y_mid), abs(float(upper.lo[1]) - y_mid))
        half = float(lower.lo[0]) - float(problem.start[0])          # 28
        return 2.0 * math.hypot(half, e) + (float(lower.hi[0]) - float(lower.lo[0]))
    if cls == "C2":
        (block,) = problem.obstacles
        w = float(block.hi[0]) - float(block.lo[0])
        dx = float(problem.goal[0]) - float(block.hi[0])             # 20 - w/2
        dy = float(block.hi[1]) - float(problem.goal[1])             # 10
        return 2.0 * math.hypot(dx, dy) + w
    return _length(witness_path(problem))

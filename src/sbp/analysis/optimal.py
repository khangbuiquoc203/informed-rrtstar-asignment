"""Exact optimal cost of the 2-D maps (C1, C2, maze2d): visibility graph + Dijkstra.

In the plane with polygonal obstacles, a shortest path is a polyline whose interior vertices
are obstacle corners (Lozano-Pérez & Wesley 1979; de Berg et al., Computational Geometry,
ch. 15). Hence c* = the shortest start–goal path in the visibility graph whose nodes are start,
goal and the box corners, and whose edges are the segments that do not enter the interior of
any box. Boxes are closed, so the optimum touches corners and is an infimum, not attained by a
collision-free path (the same remark as sbp.env.cstar).

Used for the optimality gap of Section 5: ``gap = cost / c* - 1``. For C3 (d = 3, 4) shortest
paths are not on corners (they bend on edges of boxes) and no exact solver is used; the gap
there is reported against the lower bound c_min.

Degenerate contacts. A segment that runs along a face shared by two boxes, or along a face of
a box lying on the boundary of X, enters no box interior, yet no free path runs there (the
maze walls touch the map border, for example). The graph is therefore built on corners moved
diagonally away from their box by eps (eps = 1e-7 times the map size) and tested against the
boxes inflated by eps/2: such zero-width passages are closed, while every passage wider than
eps is kept. Moved corners outside X or inside an inflated box are dropped. Edge weights are
the distances between the ORIGINAL corners, so the returned cost is the exact length of the
optimal corner path (exact up to round-off as long as no passage is narrower than eps).

Segment test: the closed segment [a, b] is clipped to each closed box with the slab method;
the segment enters the box interior iff the clipped part has positive length and its midpoint
is strictly inside (for a convex set, if one point of a chord is interior then so is every
point of the chord except possibly its ends, in particular the midpoint).

Complexity: V = 4m + 2 nodes for m boxes; building the graph O(V^2 · m), Dijkstra with a binary
heap O(V^2 log V) on the dense graph. Written from scratch (no visibility-graph library).
"""

from __future__ import annotations

import heapq
import math
from itertools import product

import numpy as np

from sbp.core.types import Problem

EPS = 0.0              # default margin of the strict-interior test
INFLATE = 1e-7         # corner offset and box inflation (x2), relative to the map size


def _interval(a: np.ndarray, b: np.ndarray, lo: np.ndarray, hi: np.ndarray) -> tuple[float, float]:
    """Parameters [t0, t1] of the part of a + t (b - a), t in [0, 1], inside the closed box
    (t0 > t1 if the segment misses it)."""
    t0, t1 = 0.0, 1.0
    for ai, bi, l, h in zip(a, b, lo, hi):
        di = bi - ai
        if di == 0.0:
            if ai < l or ai > h:
                return 1.0, 0.0
            continue
        u, v = (l - ai) / di, (h - ai) / di
        if u > v:
            u, v = v, u
        t0, t1 = max(t0, u), min(t1, v)
        if t0 > t1:
            return 1.0, 0.0
    return t0, t1


def enters_interior(a: np.ndarray, b: np.ndarray, lo: np.ndarray, hi: np.ndarray,
                    eps: float = EPS) -> bool:
    """True iff the segment [a, b] has a point strictly inside the box (lo, hi)."""
    t0, t1 = _interval(a, b, lo, hi)
    if t1 - t0 <= 0.0:
        return False
    m = a + 0.5 * (t0 + t1) * (b - a)
    return bool(np.all(m > lo + eps) and np.all(m < hi - eps))


def visibility_graph(problem: Problem) -> tuple[np.ndarray, list[list[tuple[int, float]]]]:
    """(nodes, adjacency) of the visibility graph; node 0 = start, node 1 = goal.

    ``nodes`` are the original corner coordinates; visibility is decided on the moved corners
    and inflated boxes described in the module docstring.
    """
    if problem.dim != 2:
        raise ValueError(f"the visibility graph is exact in 2-D only, got d = {problem.dim}")
    eps = INFLATE * float(np.max(problem.hi - problem.lo))
    LO = [o.lo - eps / 2 for o in problem.obstacles]
    HI = [o.hi + eps / 2 for o in problem.obstacles]
    orig, moved = [problem.start, problem.goal], [problem.start, problem.goal]
    for o in problem.obstacles:
        for corner in product(*zip(o.lo, o.hi)):
            c = np.array(corner, dtype=float)
            out = np.where(c == o.lo, -1.0, 1.0)          # away from this box on each axis
            m = c + eps * out
            if np.any(m < problem.lo) or np.any(m > problem.hi):
                continue                                  # the box touches the border here
            if any(np.all(m > lo) and np.all(m < hi) for lo, hi in zip(LO, HI)):
                continue                                  # buried in another box
            orig.append(c)
            moved.append(m)
    nodes = np.array(orig)
    adj: list[list[tuple[int, float]]] = [[] for _ in nodes]
    for i in range(len(nodes)):
        for j in range(i + 1, len(nodes)):
            a, b = moved[i], moved[j]
            if any(enters_interior(a, b, lo, hi, 0.0) for lo, hi in zip(LO, HI)):
                continue
            w = float(np.linalg.norm(nodes[j] - nodes[i]))
            adj[i].append((j, w))
            adj[j].append((i, w))
    return nodes, adj


def dijkstra(adj: list[list[tuple[int, float]]], source: int, target: int) -> tuple[float, list[int]]:
    """Shortest path (cost, node list) from ``source`` to ``target``; (inf, []) if unreachable.

    Binary heap with lazy deletion: each node is settled once, O((V + E) log V)."""
    dist = [math.inf] * len(adj)
    prev = [-1] * len(adj)
    dist[source] = 0.0
    heap = [(0.0, source)]
    done = [False] * len(adj)
    while heap:
        d, u = heapq.heappop(heap)
        if done[u]:
            continue
        done[u] = True
        if u == target:
            break
        for v, w in adj[u]:
            nd = d + w
            if nd < dist[v]:
                dist[v], prev[v] = nd, u
                heapq.heappush(heap, (nd, v))
    if math.isinf(dist[target]):
        return math.inf, []
    path, v = [], target
    while v != -1:
        path.append(v)
        v = prev[v]
    return dist[target], path[::-1]


def shortest_path(problem: Problem) -> tuple[float, np.ndarray]:
    """(c*, corner path) of a 2-D box map; (inf, empty) if start and goal are disconnected."""
    nodes, adj = visibility_graph(problem)
    cost, idx = dijkstra(adj, 0, 1)
    return cost, nodes[idx] if idx else np.zeros((0, 2))


def reference_cost(problem: Problem) -> tuple[float, str]:
    """(reference, kind) for the optimality gap: (c*, "cstar") in 2-D, (c_min, "cmin") else."""
    if problem.dim == 2:
        return shortest_path(problem)[0], "cstar"
    return problem.c_min, "cmin"

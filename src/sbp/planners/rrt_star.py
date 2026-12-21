"""RRT* (Karaman & Frazzoli, IJRR 2011, arXiv:1105.1186), Algorithm 6, and RRT as a special case.

One iteration (one call of ``_sample``):

    x_rand  = _sample()                                   uniform in X (overridden by Informed RRT*)
    v_near  = Nearest(V, x_rand)
    x_new   = Steer(x_v_near, x_rand, eta)                at most eta from v_near
    if not CollisionFree(x_v_near, x_new): next iteration
    X_near  = Near(V, x_new, r_n) ∪ {v_near}              r_n = min(gamma (log n / n)^(1/d), eta)
                                                          or the k_n = ceil(k_rrt log n) nearest
    parent  = argmin_{v in X_near, CollisionFree(v, x_new)} cost(v) + |x_v - x_new|   (choose parent)
    for v in X_near:                                                                   (rewire)
        if cost(x_new) + |x_new - x_v| < cost(v) and CollisionFree(x_new, x_v): parent(v) = x_new
    if |x_new - goal| <= goal_radius and CollisionFree(x_new, goal): x_new is a goal parent

with n = |V| + 1. ``rewire=False`` skips Near, choose-parent and rewire: the parent is v_near,
which is RRT (LaValle & Kuffner 2001) with the same sampling, steering and goal connection.

Design choices (documented here because they change the number of collision checks)
- Choose-parent checks candidates in increasing order of cost(v) + |x_v - x_new| and stops at
  the first collision-free one (OMPL's sorted variant); candidates not cheaper than v_near are
  never checked, because the motion v_near -> x_new is already known to be free. The parent is
  the same as the exhaustive argmin of the paper, with fewer checks.
- X_near is processed in vertex order, so the kd-tree and the brute-force structure (which
  return neighbours in different orders) build the same tree for the same seed.
- A motion checked during choose-parent is not checked again in the rewire step of the same
  iteration (the two directions test the same points up to round-off; both ends are vertices).
- The goal is not a vertex: every vertex within ``goal_radius`` that sees the goal is stored as
  a goal parent, and the best cost is min over goal parents of cost(v) + |x_v - goal|. Paths
  end exactly at ``goal`` (Problem contract). The best cost is recomputed whenever a goal
  parent is added or a rewire happened, so improvements of a goal parent's cost-to-come are
  seen at once.

Invariants: the tree satisfies T1–T4 of :mod:`sbp.planners.tree` after every iteration;
``best_cost`` never increases; every trace row is (time, n_samples, n_state_checks, best_cost)
taken in the iteration where best_cost decreased (Result invariant I2); every tree edge and
goal edge passed the discretised motion check (so the path is valid for the checker).

Complexity per iteration, n vertices, kd-tree with random insertion order: Nearest O(log n)
expected, Near O(log n + |X_near|) with E|X_near| = O(log n) for the radius and k_n = O(log n)
by construction, choose-parent and rewire O(|X_near|) motion checks, each O(eta/delta · m · d)
for m boxes, plus the subtree updates of the rewired vertices. Hence O(n log n) expected time
for n iterations apart from subtree updates and collision checking (reports/rrt_star/theory.md),
O(n·d) memory.

Written from scratch for this project from the paper's pseudocode; no code from OMPL or other
libraries is used.
"""

from __future__ import annotations

import math
import time
from typing import Any, Callable

import numpy as np

from sbp.core.types import Problem, Result
from sbp.ds.kdtree import BruteForceNN, KDTree
from sbp.env.collision import CollisionChecker
from sbp.planners.tree import Tree

NEIGHBOURS = ("radius", "knn")
NN = {"kdtree": KDTree, "brute": BruteForceNN}


def unit_ball_volume(d: int) -> float:
    """zeta_d = pi^(d/2) / Gamma(d/2 + 1), the volume of the unit ball in R^d."""
    return math.pi ** (d / 2) / math.gamma(d / 2 + 1)


def _default_gamma(d: int, volume: float) -> float:
    """(2 (1 + 1/d) volume / zeta_d)^(1/d): the RRT* constant of Theorem 38 for ``volume``."""
    return (2.0 * (1.0 + 1.0 / d) * volume / unit_ball_volume(d)) ** (1.0 / d)


def _positive(v: Any, name: str) -> float:
    if isinstance(v, (bool, np.bool_)) or not isinstance(v, (int, float, np.integer, np.floating)):
        raise ValueError(f"{name} must be a real number, got {v!r}")
    v = float(v)
    if not (math.isfinite(v) and v > 0):
        raise ValueError(f"{name} must be finite and > 0, got {v!r}")
    return v


class RRTStar:
    """RRT* behind the project's Planner protocol.

    ``RRTStar(problem, checker, rng, *, eta=None, gamma=None, gamma_factor=1.1,
    neighbours="radius", k_factor=1.1, radius_exponent=None, rewire=True, nn="kdtree",
    leaf_size=32, on_iteration=None)``; ``solve(time_budget=None, max_samples=None) -> Result``.

    - ``eta``: steering range; default 0.2 · |hi - lo| (OMPL's default range).
    - ``gamma``: radius constant; default ``gamma_factor`` times the threshold of Theorem 38
      computed with lambda(X), the volume of the whole space (an upper bound on the free volume,
      so the default is above the threshold for every map; OMPL does the same).
    - ``neighbours``: ``"radius"`` (r_n above) or ``"knn"`` (k_n = ceil(k_rrt log n) with
      k_rrt = ``k_factor`` · e · (1 + 1/d), OMPL's constant).
    - ``radius_exponent``: exponent of (log n / n) in r_n; default 1/d (the paper's).
    - ``rewire=False``: plain RRT (``name`` becomes ``"RRT"``).
    - ``nn``: ``"kdtree"`` or ``"brute"`` (same answers, ties aside; see sbp.ds.kdtree).
    - ``on_iteration``: optional callable ``f(planner)`` called after every iteration (used by
      the animation script; it must not touch the planner's state).

    Randomness comes only from ``rng`` and only through ``_sample`` (one call per iteration),
    which subclasses override. ``n_samples`` counts the calls of ``_sample``. After ``solve``,
    ``tree`` holds the search tree, ``best_cost`` the best cost (inf if none) and
    ``goal_parents`` the vertices connected to the goal.
    """

    name = "RRTstar"

    def __init__(self, problem: Problem, checker: CollisionChecker, rng: np.random.Generator, *,
                 eta: float | None = None, gamma: float | None = None, gamma_factor: float = 1.1,
                 neighbours: str = "radius", k_factor: float = 1.1,
                 radius_exponent: float | None = None, rewire: bool = True, nn: str = "kdtree",
                 leaf_size: int = 32,
                 on_iteration: Callable[[RRTStar], None] | None = None) -> None:
        if neighbours not in NEIGHBOURS:
            raise ValueError(f"neighbours must be one of {NEIGHBOURS}, got {neighbours!r}")
        if nn not in NN:
            raise ValueError(f"nn must be one of {tuple(NN)}, got {nn!r}")
        if not isinstance(rewire, (bool, np.bool_)):
            raise ValueError(f"rewire must be a bool, got {rewire!r}")
        self.problem, self.checker, self.rng = problem, checker, rng
        d = problem.dim
        self.dim = d
        self.eta = 0.2 * float(np.linalg.norm(problem.hi - problem.lo)) if eta is None \
            else _positive(eta, "eta")
        self.gamma_factor = _positive(gamma_factor, "gamma_factor")
        space_volume = float(np.prod(problem.hi - problem.lo))
        self.gamma = self.gamma_factor * _default_gamma(d, space_volume) if gamma is None \
            else _positive(gamma, "gamma")
        self.neighbours = neighbours
        self.k_rrt = _positive(k_factor, "k_factor") * math.e * (1.0 + 1.0 / d)
        self.radius_exponent = 1.0 / d if radius_exponent is None \
            else _positive(radius_exponent, "radius_exponent")
        self.rewire = bool(rewire)
        self.nn_kind = nn
        self.leaf_size = leaf_size
        self.on_iteration = on_iteration
        if not self.rewire:
            base = type(self).name
            self.name = "RRT" if base == "RRTstar" else f"{base}-norewire"
        self._reset()

    # ------------------------------------------------------------------ state
    def _reset(self) -> None:
        p = self.problem
        self.tree = Tree(p.start)
        self.nn = NN[self.nn_kind](p.dim, self.leaf_size) if self.nn_kind == "kdtree" \
            else NN[self.nn_kind](p.dim)
        self.nn.insert(p.start)
        self.best_cost = math.inf
        self.best_vertex = -1
        self.n_samples = 0
        self.n_rewires = 0
        self.radius = 0.0
        self.k = 0
        self._gidx = np.empty(0, dtype=np.int64)     # goal parents
        self._gdist = np.empty(0, dtype=float)       # |x_v - goal|

    @property
    def goal_parents(self) -> np.ndarray:
        """Indices of the vertices connected to the goal by a checked motion."""
        return self._gidx.copy()

    def _sample(self) -> np.ndarray:
        """Uniform sample in X = [lo, hi]. Subclasses override this (and only this)."""
        return self.rng.uniform(self.problem.lo, self.problem.hi)

    def near_count(self, n: int) -> tuple[float, int]:
        """(r_n, k_n) for a tree that will have n vertices (only the one in use is meaningful)."""
        if n < 2:
            return 0.0, 1
        if self.neighbours == "radius":
            return min(self.gamma * (math.log(n) / n) ** self.radius_exponent, self.eta), 0
        return 0.0, max(1, math.ceil(self.k_rrt * math.log(n)))

    def _near(self, x: np.ndarray) -> list[int]:
        n = len(self.tree) + 1
        r, k = self.near_count(n)
        if self.neighbours == "radius":
            self.radius = r
            return self.nn.radius(x, r)
        self.k = k
        return [i for i, _ in self.nn.k_nearest(x, k)]

    # ------------------------------------------------------------------ one iteration
    def _iterate(self) -> bool:
        """One sample; returns True iff a goal parent was added or a cost changed."""
        x_rand = self._sample()
        self.n_samples += 1
        tree, chk = self.tree, self.checker
        i_near, d_near = self.nn.nearest(x_rand)
        if d_near == 0.0:                                   # sample equals a vertex
            return False
        x_near = tree.points[i_near]
        x_new = x_near + (self.eta / d_near) * (x_rand - x_near) if d_near > self.eta \
            else np.array(x_rand, dtype=float)
        if not chk.is_motion_valid(x_near, x_new):
            return False

        changed = False
        if not self.rewire:                                  # RRT
            i_new = tree.add(x_new, i_near)
        else:
            near = self._near(x_new)
            if i_near not in near:
                near.append(i_near)
            near.sort()                    # vertex order, so kd-tree and brute force agree
            idx = np.asarray(near, dtype=np.intp)
            D = tree.points[idx] - x_new
            dist = np.sqrt(np.einsum("ij,ij->i", D, D))
            c_idx = tree.cost[idx]                           # copy (fancy indexing)
            cand = c_idx + dist
            j_near = near.index(i_near)
            known = {i_near: True}
            parent, j_par = i_near, j_near
            bound = cand[j_near]
            for j in np.argsort(cand, kind="stable"):        # choose parent, sorted and lazy
                if cand[j] >= bound:
                    break
                v = int(idx[j])
                ok = chk.is_motion_valid(tree.points[v], x_new)
                known[v] = ok
                if ok:
                    parent, j_par = v, int(j)
                    break
            i_new = tree.add(x_new, parent, float(dist[j_par]))
            c_new = tree.cost[i_new]
            for j in np.flatnonzero(c_new + dist < c_idx):   # rewire candidates
                v = int(idx[j])
                if v == parent or not c_new + dist[j] < tree.cost[v]:   # cost may have dropped
                    continue
                ok = known.get(v)
                if ok is None:
                    ok = chk.is_motion_valid(x_new, tree.points[v])
                if ok:
                    tree.set_parent(v, i_new, float(dist[j]))
                    self.n_rewires += 1
                    changed = True
        self.nn.insert(x_new)

        g = self.problem.goal
        dg = math.dist(x_new, g)
        if dg <= self.problem.goal_radius and chk.is_motion_valid(x_new, g):
            self._gidx = np.append(self._gidx, i_new)
            self._gdist = np.append(self._gdist, dg)
            changed = True
        return changed

    def _update_best(self) -> bool:
        """Recompute the best cost over the goal parents; True iff it decreased."""
        if not len(self._gidx):
            return False
        vals = self.tree.cost[self._gidx] + self._gdist
        j = int(np.argmin(vals))
        if vals[j] < self.best_cost:
            self.best_cost, self.best_vertex = float(vals[j]), int(self._gidx[j])
            return True
        return False

    def _path(self) -> np.ndarray:
        path = self.tree.path_to(self.best_vertex)
        if not np.array_equal(path[-1], self.problem.goal):
            path = np.vstack([path, self.problem.goal])
        return path

    # ------------------------------------------------------------------ main loop
    def solve(self, time_budget: float | None = None,
              max_samples: int | None = None) -> Result:
        if time_budget is None and max_samples is None:
            raise ValueError("give time_budget, max_samples or both")
        if time_budget is not None and not (math.isfinite(time_budget) and time_budget > 0):
            raise ValueError(f"time_budget must be finite and > 0, got {time_budget!r}")
        if max_samples is not None and (isinstance(max_samples, bool)
                                        or not isinstance(max_samples, (int, np.integer))
                                        or max_samples < 1):
            raise ValueError(f"max_samples must be an integer >= 1, got {max_samples!r}")
        p, chk = self.problem, self.checker
        s0, m0 = chk.n_state_checks, chk.n_motion_checks
        t0 = time.perf_counter()
        self._reset()
        limit = math.inf if max_samples is None else int(max_samples)
        deadline = math.inf if time_budget is None else t0 + time_budget
        trace: list[tuple[float, int, int, float]] = []
        clock = time.perf_counter

        running = chk.is_state_valid(p.start)          # motions assume their first state is valid
        while running and self.n_samples < limit and clock() < deadline:
            if self._iterate() and self._update_best():
                trace.append((clock() - t0, self.n_samples, chk.n_state_checks - s0,
                              self.best_cost))
            if self.on_iteration is not None:
                self.on_iteration(self)

        success = bool(trace)
        path = self._path() if success else np.zeros((0, p.dim))
        r_final, k_final = self.near_count(len(self.tree) + 1)
        extra: dict[str, Any] = {
            "eta": self.eta, "gamma": self.gamma, "neighbours": self.neighbours,
            "radius_exponent": self.radius_exponent, "rewire": self.rewire, "nn": self.nn_kind,
            "radius_final": r_final if self.neighbours == "radius" else None,
            "k_final": k_final if self.neighbours == "knn" else None,
            "n_rewires": self.n_rewires, "n_goal_parents": int(len(self._gidx))}
        return Result(planner=self.name, problem=p.name, seed=-1, success=success,
                      t_first=trace[0][0] if success else math.inf,
                      checks_first=trace[0][2] if success else -1,
                      cost=self.best_cost, path=path, n_nodes=len(self.tree),
                      n_samples=self.n_samples, n_state_checks=chk.n_state_checks - s0,
                      n_motion_checks=chk.n_motion_checks - m0,
                      time_total=time.perf_counter() - t0, trace=trace, extra=extra)

"""FCITLite: a reduced FCIT* (Wilson et al., ICRA 2025, arXiv:2411.17902).

FCIT* samples states in batches and searches the COMPLETE graph on them: no nearest-neighbour
structure and no connection radius. The search is a best-first search over edges; an edge
(v, w) has the key

    f(v, w) = g(v) + |v - w| + h(w),      h(w) = |w - goal|,

and is collision-checked only when it reaches the front of the queue (lazy). Every expanded
vertex keeps its own queue of outgoing edges, sorted once; the global heap holds only the head
of each local queue, so it has at most one entry per vertex instead of one per edge.

What is kept and what is reduced
- kept: batches of informed samples, complete graph, local edge queues, lazy edge checks;
- reduced: each batch restarts the search from ``start`` and reuses the stored result of every
  edge already checked, whereas FCIT* repairs the tree of the previous batch; edges are checked
  one by one by the project's ``CollisionChecker``, without the SIMD kernels that make the
  complete graph cheap in FCIT*. Written from scratch from the paper; no author code used.

Invariants (reports/fcit_lite/theory.md)
- Prop. 1: keys leave the heap in non-decreasing order (h is consistent), so the first valid
  edge that reaches w gives the shortest graph path to w, and w is closed at once.
- Prop. 2: a search that is not interrupted leaves ``best_cost`` equal to the shortest
  start-goal path of the complete graph of valid edges. Edges with key >= best_cost are never
  checked, and no edge is checked twice in one ``solve``.
- Prop. 3: the graph contains every PRM* graph on the same states, hence the planner is
  asymptotically optimal (for the discretised motion check).

Cost for n states: a search takes O(n (n d + n log n)) time in the worst case (n expansions,
each one numpy pass and one sort) and O(n^2) memory for the local queues.
"""

from __future__ import annotations

import heapq
import math
import time
from typing import Any

import numpy as np

from sbp.core.types import Problem, Result
from sbp.env.collision import CollisionChecker
from sbp.sampling.informed import MODES, RTOL, InformedSampler

START, GOAL = 0, 1             # row numbers of the two terminal states


class _LocalQueue:
    """Outgoing edges of one expanded vertex, sorted once by key; ``i`` points at the head."""

    __slots__ = ("keys", "to", "i")

    def __init__(self, keys: np.ndarray, to: np.ndarray) -> None:
        order = np.argsort(keys, kind="stable")
        self.keys, self.to, self.i = keys[order].tolist(), to[order].tolist(), 0


class FCITLite:
    """Batch planner on the complete graph with lazy, distributed edge queues.

    ``FCITLite(problem, checker, rng, *, batch_size=100, mode="auto")``;
    ``solve(time_budget=None, max_samples=None) -> Result``.

    ``batch_size`` is the number of VALID states added per batch; ``mode`` is the
    :class:`InformedSampler` mode. ``n_samples`` counts every sampler call, states in collision
    included. ``max_samples`` is exact: the last batch is cut short and searched to the end.
    The run stops early once ``best_cost`` reaches the lower bound ``c_min``
    (``extra["optimal"]``). After ``solve``, ``states`` holds the graph's vertices
    (row 0 = start, row 1 = goal).
    """

    name = "FCITLite"

    def __init__(self, problem: Problem, checker: CollisionChecker, rng: np.random.Generator, *,
                 batch_size: int = 100, mode: str = "auto") -> None:
        if isinstance(batch_size, bool) or not isinstance(batch_size, (int, np.integer)) \
                or batch_size < 1:
            raise ValueError(f"batch_size must be an integer >= 1, got {batch_size!r}")
        if mode not in MODES:
            raise ValueError(f"mode must be one of {MODES}, got {mode!r}")
        self.problem, self.checker, self.rng = problem, checker, rng
        self.batch_size, self.mode = int(batch_size), mode
        self._reset()

    def _reset(self) -> None:
        p = self.problem
        self.sampler = InformedSampler(p.start, p.goal, p.lo, p.hi)
        self.states = np.array([p.start, p.goal])
        self.best_cost = math.inf
        self.path = np.zeros((0, p.dim))
        self.n_samples = 0
        self._edge_ok: dict[tuple[int, int], bool] = {}   # (min, max) -> result of the check
        self._deadline = math.inf

    # ------------------------------------------------------------------ graph search
    def _edge_valid(self, v: int, w: int) -> bool:
        """Collision check of an undirected edge, at most once per ``solve``."""
        e = (v, w) if v < w else (w, v)
        ok = self._edge_ok.get(e)
        if ok is None:
            ok = self._edge_ok[e] = self.checker.is_motion_valid(self.states[v], self.states[w])
        return ok

    def _search(self) -> bool:
        """Best-first search of the complete graph for a path cheaper than ``best_cost``.

        Returns False iff the time budget ran out. Closing w at its first valid edge is correct
        by Prop. 1; when the goal is closed its cost is the graph optimum and the search ends.
        """
        X = self.states
        h_all = np.linalg.norm(X - X[GOAL], axis=1)
        # a vertex with |start - x| + |x - goal| >= best_cost cannot lie on a better path
        active = np.flatnonzero(np.linalg.norm(X - X[START], axis=1) + h_all < self.best_cost)
        A, h = X[active], h_all[active]
        g = {START: 0.0}
        parent = {START: -1}
        closed = np.zeros(len(X), dtype=bool)
        queues: dict[int, _LocalQueue] = {}
        heap: list[tuple[float, int, int]] = []

        def push_head(v: int) -> None:
            """Move the best edge of v that still leads to an open vertex into the heap."""
            q = queues[v]
            while q.i < len(q.to):
                key, w = q.keys[q.i], q.to[q.i]
                q.i += 1
                if not closed[w]:
                    heapq.heappush(heap, (key, v, w))
                    return

        def expand(v: int) -> None:
            closed[v] = True
            keys = g[v] + np.linalg.norm(A - X[v], axis=1) + h
            keep = (keys < self.best_cost) & ~closed[active]
            queues[v] = _LocalQueue(keys[keep], active[keep])
            push_head(v)

        expand(START)
        while heap:
            if time.perf_counter() >= self._deadline:
                return False
            _, v, w = heapq.heappop(heap)
            if not closed[w] and self._edge_valid(v, w):
                g[w] = g[v] + float(np.linalg.norm(X[v] - X[w]))
                parent[w] = v
                if w == GOAL:
                    self._store_path(parent)
                    return True
                expand(w)
            push_head(v)
        return True

    def _store_path(self, parent: dict[int, int]) -> None:
        idx, v = [], GOAL
        while v != -1:
            idx.append(v)
            v = parent[v]
        path = self.states[idx[::-1]]
        cost = float(np.linalg.norm(np.diff(path, axis=0), axis=1).sum())
        if cost < self.best_cost:              # equal up to round-off when nothing improved
            self.best_cost, self.path = cost, path

    def _is_optimal(self) -> bool:
        """The path is the straight segment, up to round-off of its length."""
        return self.best_cost <= self.problem.c_min * (1.0 + RTOL)

    # ------------------------------------------------------------------ sampling
    def _add_batch(self, max_samples: float) -> bool:
        """Add up to ``batch_size`` valid states; False iff the time budget ran out."""
        new: list[np.ndarray] = []
        in_time = True
        while len(new) < self.batch_size and self.n_samples < max_samples:
            if time.perf_counter() >= self._deadline:
                in_time = False
                break
            x = self.sampler.sample(self.rng, self.best_cost, self.mode)
            self.n_samples += 1
            if self.checker.is_state_valid(x):
                new.append(x)
        if new:
            self.states = np.concatenate([self.states, np.array(new)])
        return in_time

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
        if time_budget is not None:
            self._deadline = t0 + time_budget
        limit = math.inf if max_samples is None else int(max_samples)
        trace: list[tuple[float, int, int, float]] = []
        batches = 0

        running = chk.is_state_valid(p.start)          # motions assume their first state is valid
        while running:
            running = self._search()
            if math.isfinite(self.best_cost) and (not trace or self.best_cost < trace[-1][3]):
                trace.append((time.perf_counter() - t0, self.n_samples,
                              chk.n_state_checks - s0, self.best_cost))
            if self._is_optimal() or self.n_samples >= limit:
                break
            running = running and self._add_batch(limit)
            batches += running

        success = bool(trace)
        extra: dict[str, Any] = {
            "batches": batches, "edges_checked": len(self._edge_ok),
            "sampler_draws": self.sampler.draws, "optimal": self._is_optimal()}
        return Result(planner=self.name, problem=p.name, seed=p.seed, success=success,
                      t_first=trace[0][0] if success else math.inf,
                      checks_first=trace[0][2] if success else -1,
                      cost=self.best_cost, path=self.path, n_nodes=len(self.states),
                      n_samples=self.n_samples, n_state_checks=chk.n_state_checks - s0,
                      n_motion_checks=chk.n_motion_checks - m0,
                      time_total=time.perf_counter() - t0, trace=trace, extra=extra)

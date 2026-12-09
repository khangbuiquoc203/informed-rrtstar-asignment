"""OMPL baselines (RRT-Connect; OMPL's RRT* and Informed RRT* for cross-checking).

OMPL is used only as a baseline, never inside the project's own planners. Every collision
query goes through the project's ``CollisionChecker`` so that checks are counted with one
definition for every planner (one check = one evaluation of one state):

- single states (start, goal, RRT-Connect's new states) through ``checker.is_state_valid``;
- every motion through a ``MotionValidator`` that calls ``checker.is_motion_valid``.

Why not OMPL's default motion validator with the same resolution: it checks the end state
first and then bisects, so a motion that is blocked in the middle is rejected after ~2 state
evaluations instead of the sequential scan the project's planners use. The number of checks,
the main metric, would then differ by the order of evaluation rather than by the algorithm.
With the shared validator, the identity n_state_checks = (state-callback checks) +
(checks inside motion checks) holds and every motion is counted once
(reports/ompl/theory.md).

Seeding: OMPL has one process-wide RNG seeder. ``solve`` draws a seed from the injected
``rng`` and calls ``ompl.util.RNG.setSeed`` right before building the planner, so a given
``rng`` state gives the same run within one process (RRT-Connect, or RRT* with
``max_samples``; a time budget makes RRT* runs depend on the machine's speed).

Cost-time trace: OMPL's intermediate-solution callback cannot be bound from Python (its
argument type is not converted), so the planner's termination condition, called once per
iteration, reads ``bestCost()`` and appends a trace row whenever it decreases. This Python
call per iteration slows OMPL down and is part of OMPL's measured time; its size is not part
of the reported tables (reports/ompl/summary.md, section 5).

OMPL is imported when a planner is built, so this module can be imported (and registered by
the runner) on machines without OMPL; OMPL's Python package exists for Linux only.
"""

from __future__ import annotations

import math
import time
from typing import Any

import numpy as np

from sbp.core.types import Problem, Result
from sbp.env.collision import CollisionChecker

NAMES = ("RRTConnect", "RRTstar", "InformedRRTstar")
PARAMS = ("range",)        # OMPL planner parameters accepted as keyword arguments


def _import_ompl():
    try:
        from ompl import base as ob, geometric as og, util as ou
    except ImportError as e:   # pragma: no cover - depends on the machine
        raise ImportError("OMPLPlanner needs OMPL's Python package (Linux/WSL: "
                          "pip install ompl).") from e
    return ob, og, ou


class OMPLPlanner:
    """OMPL planner behind the project's Planner protocol.

    ``OMPLPlanner(problem, checker, rng, *, name="RRTConnect", range=None)``;
    ``solve(time_budget=None, max_samples=None) -> Result``.

    - RRTConnect stops at its first solution: ``trace = [(t, -1, checks, cost)]`` with ``t``
      taken when OMPL's ``solve`` returns (before the path and tree are copied out), and
      ``n_samples = -1`` (OMPL's RRT-Connect exposes no iteration count), so it needs a
      ``time_budget``; ``max_samples`` is ignored for it.
    - RRTstar / InformedRRTstar run until the budget: one trace row per decrease of the best
      cost, ``n_samples`` = iterations (one sample each); ``max_samples`` stops after exactly
      that many iterations.
    - Success means an exact solution; the raw path is returned (no simplification), with
      ``cost`` its Euclidean length. Counters are the checker's increase during the call.
    - ``Result.seed`` is the seed handed to OMPL (drawn from ``rng``, also in
      ``extra['ompl_seed']``); the runner keeps its own run seed. ``Result.planner`` is
      ``'OMPL-' + name`` so OMPL's RRT* is never confused with the project's.
    - ``solve`` sets OMPL's log level to ``LOG_NONE``; the setting is process-wide.
    """

    def __init__(self, problem: Problem, checker: CollisionChecker,
                 rng: np.random.Generator, *, name: str = "RRTConnect", **params: Any) -> None:
        if name not in NAMES:
            raise ValueError(f"name must be one of {NAMES}, got {name!r}")
        unknown = set(params) - set(PARAMS)
        if unknown:
            raise ValueError(f"unknown OMPL parameters {sorted(unknown)}; accepted: {PARAMS}")
        self._ob, self._og, self._ou = _import_ompl()
        self.name = name
        self.problem, self.checker, self.rng = problem, checker, rng
        self.params = params
        self._motion_validator = None

    def _vec(self, s) -> np.ndarray:
        return np.array([s[i] for i in range(self.problem.dim)], dtype=float)

    def _make_validator(self, si):
        planner_self = self

        class _SharedMotionValidator(self._ob.MotionValidator):
            """Motion check through the project's CollisionChecker (counted there)."""

            def __init__(self, si_):
                super().__init__(si_)

            def checkMotion(self, s1, s2, *last_valid):
                if last_valid:   # the (s1, s2, lastValid) overload is not used by these planners
                    raise NotImplementedError("checkMotion with lastValid is not supported")
                return planner_self.checker.is_motion_valid(planner_self._vec(s1),
                                                            planner_self._vec(s2))

        return _SharedMotionValidator(si)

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
        if self.name == "RRTConnect" and time_budget is None:
            raise ValueError("OMPL's RRTConnect does not count samples: give a time_budget")
        ob, og, ou = self._ob, self._og, self._ou
        p, chk, d = self.problem, self.checker, self.problem.dim
        s0, m0 = chk.n_state_checks, chk.n_motion_checks
        t0 = time.perf_counter()

        ou.setLogLevel(ou.LogLevel.LOG_NONE)
        seed = int(self.rng.integers(1, 2**31))
        ou.RNG.setSeed(seed)                 # before any OMPL object that owns an RNG

        space = ob.RealVectorStateSpace(d)
        bounds = ob.RealVectorBounds(d)
        for i in range(d):
            bounds.setLow(i, float(p.lo[i]))
            bounds.setHigh(i, float(p.hi[i]))
        space.setBounds(bounds)
        ss = og.SimpleSetup(space)
        ss.setStateValidityChecker(lambda s: chk.is_state_valid(self._vec(s)))
        si = ss.getSpaceInformation()
        # informative only: motions are checked by the shared validator below
        si.setStateValidityCheckingResolution(chk.delta / space.getMaximumExtent())
        self._motion_validator = self._make_validator(si)
        si.setMotionValidator(self._motion_validator)
        start, goal = space.allocState(), space.allocState()
        for i in range(d):
            start[i], goal[i] = float(p.start[i]), float(p.goal[i])
        ss.setStartAndGoalStates(start, goal)
        planner = getattr(og, self.name)(si)
        if "range" in self.params:
            planner.setRange(float(self.params["range"]))
        optimizing = self.name != "RRTConnect"
        if optimizing:
            ss.getProblemDefinition().setOptimizationObjective(
                ob.PathLengthOptimizationObjective(si))
        ss.setPlanner(planner)

        trace: list[tuple[float, int, int, float]] = []

        def stop() -> bool:
            # called by OMPL once per iteration (and once before the first)
            if optimizing:
                c = float(planner.bestCost().value())
                if math.isfinite(c) and (not trace or c < trace[-1][3]):
                    trace.append((time.perf_counter() - t0, int(planner.numIterations()),
                                  chk.n_state_checks - s0, c))
                if max_samples is not None and planner.numIterations() >= max_samples:
                    return True
            return time_budget is not None and time.perf_counter() - t0 >= time_budget

        ss.solve(ob.PlannerTerminationCondition(stop))
        t_solved = time.perf_counter() - t0
        n_state_solved = chk.n_state_checks - s0
        success = bool(ss.haveExactSolutionPath())

        path = np.zeros((0, d))
        if success:
            sol = ss.getSolutionPath()
            path = np.array([self._vec(sol.getState(j)) for j in range(sol.getStateCount())])
            if np.allclose(path[0], p.start, atol=1e-6) and np.allclose(path[-1], p.goal, atol=1e-6):
                path[0], path[-1] = p.start, p.goal
        cost = float(np.linalg.norm(np.diff(path, axis=0), axis=1).sum()) if success else math.inf
        pd = ob.PlannerData(si)
        planner.getPlannerData(pd)
        n_nodes = int(pd.numVertices())
        n_samples = int(planner.numIterations()) if optimizing else -1
        n_state, n_motion = chk.n_state_checks - s0, chk.n_motion_checks - m0
        time_total = time.perf_counter() - t0

        if not success:
            trace = []
        elif not optimizing:
            trace = [(t_solved, -1, n_state_solved, cost)]
        elif not trace:      # not expected (the stop condition reads bestCost after every iteration)
            trace = [(t_solved, n_samples, n_state_solved, cost)]
        else:
            # the final path is the best solution; keep the last row equal to its length
            t_last, s_last, c_last, _ = trace[-1]
            trace[-1] = (t_last, s_last, c_last, cost)
            if len(trace) >= 2 and not trace[-1][3] < trace[-2][3]:
                trace.pop(-2)
        t_first = trace[0][0] if trace else math.inf
        checks_first = trace[0][2] if trace else -1
        rng_range = float(planner.getRange()) if hasattr(planner, "getRange") else math.nan
        return Result(planner=f"OMPL-{self.name}", problem=p.name, seed=seed, success=success,
                      t_first=t_first, checks_first=checks_first, cost=cost, path=path,
                      n_nodes=n_nodes, n_samples=n_samples, n_state_checks=n_state,
                      n_motion_checks=n_motion, time_total=time_total, trace=trace,
                      extra={"range": rng_range, "ompl_seed": seed})

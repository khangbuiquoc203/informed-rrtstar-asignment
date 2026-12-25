"""Informed RRT* (Gammell, Srinivasa & Barfoot, IROS 2014, arXiv:1404.2334).

RRT* with one change: once a solution of cost c is known, states are sampled uniformly in the
informed set E(c) = {x : |x - start| + |x - goal| <= c} instead of in the whole map. States
outside E(c) cannot lie on a path shorter than c, so no improving state is lost
(reports/informed_probability/theory.md, Proposition 1).

Everything else (steering, choice of parent, rewiring, radius) is inherited from
:class:`~sbp.planners.rrt_star.RRTStar`. Before the first solution, and always in mode
``uniform``, the parent's ``_sample`` is called, so with the same seed the tree is that of RRT*.

No tree pruning, as in Algorithm 1 of Gammell et al. (the paper mentions graph pruning only
as prior work, Section II-B). OMPL's InformedRRTstar does prune by default
(``getTreePruning() == True``, ``getPruneThreshold() == 0.05``): once c has dropped by more
than 5 % since the last prune, it removes the vertices v whose heuristic |v - start| +
|v - goal| exceeds c. Every path through such a vertex is longer than c, so
pruning drops no state that could improve the solution; it keeps the tree, and hence the
neighbour queries, smaller. This class keeps every vertex, one reason its time per sample
differs from OMPL's.

An iteration follows the same steps as RRT* but usually costs more: once the samples
concentrate in E(c), the ball of radius r_n holds more neighbours, and ``direct`` draws again
whenever a point of the ellipsoid falls outside the map. For the same number of samples it
therefore runs longer than RRT* (measured in Section 5.2 of the report).
"""

from __future__ import annotations

import math
from typing import Any

import numpy as np

from sbp.core.types import Problem, Result
from sbp.env.collision import CollisionChecker
from sbp.planners.rrt_star import RRTStar
from sbp.sampling.informed import MODES, InformedSampler


class InformedRRTStar(RRTStar):
    """``InformedRRTStar(problem, checker, rng, *, mode="direct", **rrt_star_params)``.

    ``mode``: ``direct`` (Alg. 2 of the paper), ``rejection``, ``uniform`` (plain RRT*) or
    ``auto``; the first two and ``auto`` give the same distribution and differ in cost only.
    ``extra["sampler_draws"]`` counts the sampler's internal draws, all of them made after the
    first solution; ``n_samples`` counts every call of ``_sample``.
    """

    name = "InformedRRTstar"

    def __init__(self, problem: Problem, checker: CollisionChecker, rng: np.random.Generator, *,
                 mode: str = "direct", **params: Any) -> None:
        if mode not in MODES:
            raise ValueError(f"mode must be one of {MODES}, got {mode!r}")
        super().__init__(problem, checker, rng, **params)
        self.mode = mode
        self.sampler = InformedSampler(problem.start, problem.goal, problem.lo, problem.hi)

    def _sample(self) -> np.ndarray:
        if self.mode == "uniform" or math.isinf(self.best_cost):
            return super()._sample()
        return self.sampler.sample(self.rng, self.best_cost, self.mode)

    def solve(self, time_budget: float | None = None, max_samples: int | None = None) -> Result:
        before = self.sampler.draws
        result = super().solve(time_budget=time_budget, max_samples=max_samples)
        result.extra.update(mode=self.mode, sampler_draws=self.sampler.draws - before)
        return result

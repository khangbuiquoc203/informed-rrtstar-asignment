"""Informed sampling for Informed RRT* (Gammell, Srinivasa & Barfoot, IROS 2014, arXiv:1404.2334).

Informed set. With start ``s``, goal ``g``, ``c_min = |g - s|`` and current best cost ``c``::

    E(c) = { x : |x - s| + |x - g| <= c }

is a prolate hyperspheroid with foci ``s, g``, transverse semi-axis ``a = c/2`` and conjugate
semi-axes ``b = sqrt(c^2 - c_min^2)/2``. Every path through ``x`` has length at least
``|x - s| + |x - g|`` (triangle inequality), so states outside ``E(c)`` cannot improve a solution
of cost ``c``. Its volume is ``zeta_d * a * b^(d-1)`` with ``zeta_d = pi^(d/2) / Gamma(d/2 + 1)``.

Direct sampling (Alg. 2 of the paper)::

    x = C L x_ball + (s + g)/2,   L = diag(a, b, ..., b),   x_ball ~ U(unit d-ball),

where ``C`` rotates ``e1`` onto ``(g - s)/c_min``. The map is affine with constant Jacobian
``|det(C L)|``, so uniform samples of the ball become uniform samples of ``E(c)``.

Cost. Building ``C`` (an SVD) costs ``O(d^3)`` once per problem; every draw costs ``O(d^2)``.
The expected number of draws per accepted sample is geometric:
``vol(E)/vol(E ∩ X)`` for direct sampling (retry when outside the map ``X``),
``vol(X)/vol(E ∩ X)`` for rejection sampling from ``X``. Mode ``auto`` picks the smaller of
the two, i.e. direct iff ``vol(E) < vol(X)`` (the rule used by OMPL's
``PathLengthDirectInfSampler``).

Map bounds are checked with numpy comparisons and are never counted as collision checks.
"""

from __future__ import annotations

import math

import numpy as np

# Relative tolerance of the membership test. At c ~ c_min the computed f(x) of a point drawn
# on the degenerate ellipse exceeds c by up to ~2 machine epsilons (4.2e-16 measured), so an
# exact test would reject correct samples; 1e-12 keeps a safety factor of ~2000.
RTOL: float = 1e-12

# Rejection sampling never terminates when c = c_min (E has zero volume). Instead of looping
# forever it raises after this many draws; real runs need at most a few hundred draws.
MAX_REJECTION_DRAWS: int = 10**6

# A cost below c_min is impossible for a real path (|x-s| + |x-g| >= c_min); floating-point path
# costs of collinear polylines fall below c_min by at most ~4.4e-16 (relative, measured), so any
# cost below c_min * (1 - COST_RTOL_BELOW) is a bookkeeping error and is rejected. Half of RTOL
# keeps the accepted band consistent with the membership test: for c >= c_min (1 - RTOL/2),
# c (1 + RTOL) >= c_min (1 + RTOL/2 - RTOL^2/2), far above f(x) = c_min (1 + a few ulps) of a
# point on the degenerate segment, so every direct sample passes in_informed_set(x, c).
COST_RTOL_BELOW: float = RTOL / 2

MODES: tuple[str, ...] = ("direct", "rejection", "uniform", "auto")


def _vector(x: np.ndarray, name: str, d: int | None = None) -> np.ndarray:
    v = np.asarray(x, dtype=float)
    if v.ndim != 1 or v.size == 0:
        raise ValueError(f"{name} must be a non-empty 1-D array, got shape {v.shape}")
    if d is not None and v.size != d:
        raise ValueError(f"{name} must have length {d}, got {v.size}")
    if not np.all(np.isfinite(v)):
        raise ValueError(f"{name} must be finite, got {v}")
    return v


def _cost(c_best: float) -> float:
    c = float(c_best)
    if math.isnan(c):
        raise ValueError("c_best must not be NaN")
    return c


def sample_unit_ball(rng: np.random.Generator, d: int, n: int | None = None) -> np.ndarray:
    """Uniform samples of the closed unit ball in R^d.

    Direction: a standard Gaussian vector normalised to length 1 (rotation invariant).
    Radius: ``U^(1/d)`` with ``U ~ U(0, 1)``, because ``P(|x| <= r) = r^d`` for the uniform ball.
    Consumes ``rng.standard_normal((m, d))`` then ``rng.random(m)``, ``m = 1 if n is None else n``.

    Returns shape ``(d,)`` when ``n is None``, else ``(n, d)``.
    """
    if int(d) < 1:
        raise ValueError(f"d must be >= 1, got {d}")
    if n is not None and int(n) < 0:
        raise ValueError(f"n must be >= 0, got {n}")
    d = int(d)
    m = 1 if n is None else int(n)
    g = rng.standard_normal((m, d))
    norm = np.linalg.norm(g, axis=1, keepdims=True)
    norm[norm == 0.0] = 1.0  # probability zero; avoids a division by zero
    x = (g / norm) * (rng.random(m) ** (1.0 / d))[:, None]
    return x[0] if n is None else x


def rotation_to_world(start: np.ndarray, goal: np.ndarray) -> np.ndarray:
    """Rotation ``C`` in SO(d) with ``C e1 = (goal - start) / |goal - start|``.

    Alg. 2 of Gammell et al.: ``M = a1 e1^T``, ``U S V^T = svd(M)``,
    ``C = U diag(1, ..., 1, det U det V) V^T``. The last factor makes ``det C = +1``.
    """
    s = _vector(start, "start")
    g = _vector(goal, "goal", s.size)
    c_min = float(np.linalg.norm(g - s))
    if c_min == 0.0:
        raise ValueError("start and goal must differ")
    d = s.size
    a1 = (g - s) / c_min
    if d == 1:
        return a1.reshape(1, 1).copy()  # SVD has no free sign to fix in 1-D
    e1 = np.zeros(d)
    e1[0] = 1.0
    U, _, Vt = np.linalg.svd(np.outer(a1, e1))
    D = np.ones(d)
    D[-1] = np.linalg.det(U) * np.linalg.det(Vt)
    return U @ np.diag(D) @ Vt


def in_informed_set(X: np.ndarray, start: np.ndarray, goal: np.ndarray,
                    c_best: float, rtol: float = RTOL) -> np.ndarray:
    """Row-wise test ``|x - start| + |x - goal| <= c_best * (1 + rtol)``.

    ``X`` has shape ``(d,)`` or ``(m, d)``; returns a boolean array of length ``m`` (1 for a
    single point). ``c_best = inf`` accepts every point.
    """
    c = _cost(c_best)
    s = np.asarray(start, dtype=float)
    g = np.asarray(goal, dtype=float)
    P = np.atleast_2d(np.asarray(X, dtype=float))
    if P.shape[1] != s.size or g.size != s.size:
        raise ValueError(f"dimension mismatch: X {P.shape}, start {s.shape}, goal {g.shape}")
    f = np.linalg.norm(P - s, axis=1) + np.linalg.norm(P - g, axis=1)
    return f <= c * (1.0 + rtol)


class InformedSampler:
    """Uniform samples of ``E(c_best) ∩ [lo, hi]`` for one planning problem.

    Modes:

    - ``direct``: Alg. 2 of the paper; draw in the ellipsoid, redraw while outside the map.
    - ``rejection``: draw uniformly in the map, redraw while outside ``E(c_best)``; raises
      ``RuntimeError`` after ``max_rejection_draws`` draws.
    - ``uniform``: ignore ``c_best`` (plain RRT* sampling).
    - ``auto``: ``direct`` if ``volume(c_best) < vol_X``, else ``rejection``.

    Invariants:

    - every mode except ``uniform`` returns uniform samples of ``E(c_best) ∩ [lo, hi]``;
    - with ``c_best = inf`` or mode ``uniform`` one call is exactly ``rng.uniform(lo, hi)``,
      so a planner using this sampler consumes the rng like plain RRT* until the first solution;
    - the sampler keeps no rng: the constructor draws nothing and every call takes the rng;
    - ``draws`` counts every internal draw (diagnostics, e.g. ``extra["sampler_draws"]``).

    Inputs: ``start`` and ``goal`` must lie in the closed map ``[lo, hi]`` (then ``E(c) ∩ X`` has
    positive volume for every ``c > c_min`` and direct sampling terminates). ``radii``, ``volume``,
    ``sample_ellipse``, ``resolve`` and ``sample`` reject NaN and costs below ``c_min`` beyond
    round-off; mode ``uniform`` ignores the cost (only NaN raises), and the membership test
    accepts any cost (``c < c_min`` gives the empty set).

    ``d = 1`` is accepted (the formulas hold) but lies outside the R^2-R^4 scope of the project.
    """

    MODES = MODES

    def __init__(self, start: np.ndarray, goal: np.ndarray, lo: np.ndarray, hi: np.ndarray, *,
                 max_rejection_draws: int = MAX_REJECTION_DRAWS) -> None:
        self.start = _vector(start, "start")
        self.d = self.start.size
        self.goal = _vector(goal, "goal", self.d)
        self.lo = _vector(lo, "lo", self.d)
        self.hi = _vector(hi, "hi", self.d)
        if not np.all(self.lo < self.hi):
            raise ValueError(f"lo must be < hi in every dimension, got lo={self.lo}, hi={self.hi}")
        for name, p in (("start", self.start), ("goal", self.goal)):
            if np.any(p < self.lo) or np.any(p > self.hi):
                raise ValueError(f"{name} {p} lies outside the map [{self.lo}, {self.hi}]")
        if int(max_rejection_draws) < 1:
            raise ValueError(f"max_rejection_draws must be >= 1, got {max_rejection_draws}")
        self.c_min = float(np.linalg.norm(self.goal - self.start))
        if self.c_min == 0.0:
            raise ValueError("start and goal must differ")
        self.centre = 0.5 * (self.start + self.goal)
        self.C = rotation_to_world(self.start, self.goal)
        self.zeta = math.pi ** (self.d / 2) / math.gamma(self.d / 2 + 1)
        self.vol_X = float(np.prod(self.hi - self.lo))
        self.max_rejection_draws = int(max_rejection_draws)
        self.draws = 0

    def _checked_cost(self, c_best: float) -> float:
        """``c_best`` as a float; NaN and costs below ``c_min * (1 - COST_RTOL_BELOW)`` raise."""
        c = _cost(c_best)
        if c < self.c_min * (1.0 - COST_RTOL_BELOW):
            raise ValueError(f"c_best={c!r} is below c_min={self.c_min!r}: no path is that short")
        return c

    def radii(self, c_best: float) -> tuple[float, float]:
        """``(a, b) = (c/2, sqrt(max(c^2 - c_min^2, 0))/2)``.

        Costs below ``c_min`` beyond round-off raise; the clamp only covers the round-off band
        ``[c_min * (1 - COST_RTOL_BELOW), c_min]`` (collinear paths).
        """
        c = self._checked_cost(c_best)
        return c / 2.0, math.sqrt(max(c * c - self.c_min * self.c_min, 0.0)) / 2.0

    def volume(self, c_best: float) -> float:
        """Lebesgue measure of ``E(c_best)``: ``zeta_d * a * b^(d-1)`` (``inf`` for ``c = inf``)."""
        c = self._checked_cost(c_best)
        if math.isinf(c):
            return math.inf
        a, b = self.radii(c)
        return self.zeta * a * b ** (self.d - 1)

    def in_informed_set(self, X: np.ndarray, c_best: float) -> np.ndarray:
        return in_informed_set(X, self.start, self.goal, c_best)

    def sample_ellipse(self, rng: np.random.Generator, c_best: float, n: int) -> np.ndarray:
        """``n`` uniform samples of ``E(c_best)`` (map bounds ignored), shape ``(n, d)``."""
        c = self._checked_cost(c_best)
        if not math.isfinite(c):
            raise ValueError("sample_ellipse needs a finite c_best")
        a, b = self.radii(c)
        L = np.array([a] + [b] * (self.d - 1))
        return (sample_unit_ball(rng, self.d, n) * L) @ self.C.T + self.centre

    def resolve(self, c_best: float, mode: str) -> str:
        """Mode actually used for ``(c_best, mode)``."""
        if mode not in MODES:
            raise ValueError(f"mode must be one of {MODES}, got {mode!r}")
        if mode == "uniform":
            _cost(c_best)  # uniform ignores the cost; only NaN is rejected
            return "uniform"
        c = self._checked_cost(c_best)
        if math.isinf(c):
            return "uniform"
        if mode == "auto":
            return "direct" if self.volume(c) < self.vol_X else "rejection"
        return mode

    def sample(self, rng: np.random.Generator, c_best: float, mode: str = "direct") -> np.ndarray:
        """One sample, shape ``(d,)``; see the class docstring for the modes."""
        m = self.resolve(c_best, mode)
        if m == "uniform":
            self.draws += 1
            return rng.uniform(self.lo, self.hi)
        if m == "direct":
            while True:
                self.draws += 1
                x = self.sample_ellipse(rng, c_best, 1)[0]
                if np.all(x >= self.lo) and np.all(x <= self.hi):
                    return x
        for _ in range(self.max_rejection_draws):
            self.draws += 1
            x = rng.uniform(self.lo, self.hi)
            if self.in_informed_set(x, c_best)[0]:
                return x
        raise RuntimeError(f"rejection sampling found no state in E(c_best={c_best!r}) "
                           f"after {self.max_rejection_draws} draws")

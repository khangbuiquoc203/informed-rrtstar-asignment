"""Shared data types: the contract between environments, planners, runner and analysis.

Problem (formal statement, see reports/core_env/theory.md, section 1)
    X       = [lo, hi] ⊂ R^d                      configuration space (axis-aligned box)
    X_obs   = ∪_j {x : lo_j <= x <= hi_j}         union of CLOSED boxes (touching = collision)
    X_free  = X \\ X_obs
    find a continuous path σ: [0, 1] -> X_free with σ(0) = start, σ(1) = goal,
    minimising its Euclidean length c(σ).
    c_min = ||goal - start|| is a lower bound on c(σ) for every feasible σ (Proposition 2).

Planners see X_obs only through ``CollisionChecker.is_state_valid`` (sbp.env.collision), which
reads ``lo``, ``hi`` and ``obstacles`` of a :class:`Problem`.

Conventions
-----------
* Points are float64 arrays of shape ``(d,)``; obstacle arrays have shape ``(m, d)``.
* Arrays stored in :class:`Box` and :class:`Problem` are copied and made read-only, so a
  problem cannot be changed silently between runs. Treat a Problem as immutable.
* :meth:`Result.to_dict` writes ``inf`` / ``nan`` as ``None`` (JSON ``null``), so every line
  of the runner's JSONL output is standard JSON; :meth:`Result.from_dict` maps ``null`` back
  to ``inf`` for ``t_first`` and ``cost``. ``success`` tells a failure apart.
* :func:`check_result` verifies the invariants I1–I3 of a Result (theory.md, Proposition 4);
  it returns the list of violations (empty = consistent).
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field, fields
from typing import TYPE_CHECKING, Any, Protocol, runtime_checkable

import numpy as np

if TYPE_CHECKING:  # pragma: no cover
    from sbp.env.collision import CollisionChecker


def _vector(x: Any, name: str, dim: int | None = None) -> np.ndarray:
    """Copy ``x`` into a finite, read-only float64 vector (optionally of length ``dim``)."""
    a = np.array(x, dtype=float)
    if a.ndim != 1:
        raise ValueError(f"{name} must be a 1-D array, got shape {a.shape}")
    if dim is not None and a.shape != (dim,):
        raise ValueError(f"{name} has shape {a.shape}, expected ({dim},)")
    if not np.all(np.isfinite(a)):
        raise ValueError(f"{name} has non-finite values: {a}")
    a.setflags(write=False)
    return a


# ---------------------------------------------------------------------------------------------
# Box
# ---------------------------------------------------------------------------------------------

@dataclass(frozen=True, eq=False)
class Box:
    """Closed axis-aligned box {x : lo <= x <= hi}.

    Equality and hashing compare the coordinates (a dataclass over numpy arrays would raise
    on ``==`` and be unhashable); the arrays are read-only, so the box really is immutable.
    """

    lo: np.ndarray  # shape (d,)
    hi: np.ndarray  # shape (d,)

    def __post_init__(self) -> None:
        lo = _vector(self.lo, "Box.lo")
        hi = _vector(self.hi, "Box.hi", dim=lo.shape[0])
        if np.any(lo > hi):
            raise ValueError(f"Box needs lo <= hi, got lo={lo}, hi={hi}")
        object.__setattr__(self, "lo", lo)
        object.__setattr__(self, "hi", hi)

    @property
    def dim(self) -> int:
        """Dimension d."""
        return int(self.lo.shape[0])

    def contains(self, x: np.ndarray) -> bool:
        """True iff lo <= x <= hi componentwise (closed: a point on the boundary is inside)."""
        x = np.asarray(x, dtype=float)
        if x.shape != self.lo.shape:
            raise ValueError(f"point has shape {x.shape}, expected {self.lo.shape}")
        return bool(np.all(x >= self.lo) and np.all(x <= self.hi))

    def volume(self) -> float:
        """Lebesgue measure Π_k (hi_k − lo_k)."""
        return float(np.prod(self.hi - self.lo))

    def __eq__(self, other: object) -> bool:
        if not isinstance(other, Box):
            return NotImplemented
        return np.array_equal(self.lo, other.lo) and np.array_equal(self.hi, other.hi)

    def __hash__(self) -> int:
        return hash((self.lo.tobytes(), self.hi.tobytes()))


# ---------------------------------------------------------------------------------------------
# Problem
# ---------------------------------------------------------------------------------------------

@dataclass(eq=False)
class Problem:
    """A planning instance: space bounds, start, goal point, obstacles and generation metadata.

    Solutions must end exactly at ``goal``; planners try to connect to it whenever a new vertex
    lies within ``goal_radius`` of it (theory.md, remark after Proposition 1).
    """

    name: str                    # e.g. "C1_gap0.03_s100"
    dim: int
    lo: np.ndarray               # (d,) lower bounds of X
    hi: np.ndarray               # (d,) upper bounds of X
    start: np.ndarray            # (d,)
    goal: np.ndarray             # (d,)
    goal_radius: float
    obstacles: list[Box]
    seed: int
    meta: dict = field(default_factory=dict)   # generation parameters: gap_ratio, width_ratio, ...

    def __post_init__(self) -> None:
        if not (isinstance(self.dim, (int, np.integer)) and self.dim >= 1):
            raise ValueError(f"dim must be a positive integer, got {self.dim!r}")
        self.dim = int(self.dim)
        d = self.dim
        self.lo = _vector(self.lo, "Problem.lo", d)
        self.hi = _vector(self.hi, "Problem.hi", d)
        if np.any(self.lo >= self.hi):
            raise ValueError(f"Problem needs lo < hi, got lo={self.lo}, hi={self.hi}")
        self.start = _vector(self.start, "Problem.start", d)
        self.goal = _vector(self.goal, "Problem.goal", d)
        for nm, p in (("start", self.start), ("goal", self.goal)):
            if np.any(p < self.lo) or np.any(p > self.hi):
                raise ValueError(f"{nm} {p} lies outside the space [{self.lo}, {self.hi}]")
        if not (math.isfinite(self.goal_radius) and self.goal_radius > 0):
            raise ValueError(f"goal_radius must be finite and > 0, got {self.goal_radius}")
        self.goal_radius = float(self.goal_radius)
        self.obstacles = list(self.obstacles)
        for j, b in enumerate(self.obstacles):
            if not isinstance(b, Box):
                raise ValueError(f"obstacles[{j}] is {type(b).__name__}, expected Box")
            if b.dim != d:
                raise ValueError(f"obstacles[{j}] has dim {b.dim}, expected {d}")
        self.seed = int(self.seed)
        if self.obstacles:
            LO = np.stack([b.lo for b in self.obstacles])
            HI = np.stack([b.hi for b in self.obstacles])
        else:
            LO, HI = np.empty((0, d)), np.empty((0, d))
        LO.setflags(write=False)
        HI.setflags(write=False)
        self._LO, self._HI = LO, HI

    @property
    def c_min(self) -> float:
        """||goal − start||: lower bound on the cost of every feasible path (Proposition 2)."""
        return float(np.linalg.norm(self.goal - self.start))

    def obstacle_arrays(self) -> tuple[np.ndarray, np.ndarray]:
        """Read-only (LO, HI) of shape (m, d) for vectorised tests; (0, d) when m = 0."""
        return self._LO, self._HI

    def __eq__(self, other: object) -> bool:
        if not isinstance(other, Problem):
            return NotImplemented
        return (
            self.name == other.name
            and self.dim == other.dim
            and self.seed == other.seed
            and self.goal_radius == other.goal_radius
            and all(np.array_equal(getattr(self, a), getattr(other, a))
                    for a in ("lo", "hi", "start", "goal"))
            and self.obstacles == other.obstacles
            and self.meta == other.meta
        )

    __hash__ = None  # mutable container (meta): not hashable


# ---------------------------------------------------------------------------------------------
# Result
# ---------------------------------------------------------------------------------------------

def _jsonable(v: Any) -> Any:
    """Convert numpy types / arrays / tuples to plain Python; inf and nan become None."""
    if isinstance(v, dict):
        return {str(k): _jsonable(x) for k, x in v.items()}
    if isinstance(v, np.ndarray):
        return _jsonable(v.tolist())
    if isinstance(v, (list, tuple)):
        return [_jsonable(x) for x in v]
    if isinstance(v, (bool, np.bool_)):
        return bool(v)
    if isinstance(v, (int, np.integer)):
        return int(v)
    if isinstance(v, (float, np.floating)):
        f = float(v)
        return f if math.isfinite(f) else None
    return v


def _inf_if_none(v: Any) -> float:
    return math.inf if v is None else float(v)


@dataclass(eq=False)
class Result:
    """Outcome of one ``Planner.solve`` call.

    ``trace`` gets one row (t seconds, n_samples, n_state_checks, best_cost) EACH TIME the best
    cost decreases; it is the source of the cost–time curve. Invariants: theory.md, Prop. 4.
    """

    planner: str
    problem: str
    seed: int
    success: bool
    t_first: float               # seconds to the first solution; inf if none
    checks_first: int            # state checks up to the first solution; -1 if none
    cost: float                  # best final cost; inf if none
    path: np.ndarray             # (k, d); empty (0, d) if none
    n_nodes: int
    n_samples: int
    n_state_checks: int
    n_motion_checks: int
    time_total: float
    trace: list[tuple[float, int, int, float]] = field(default_factory=list)
    extra: dict = field(default_factory=dict)  # planner-specific (final radius, rewires, no_trace, ...)

    def __post_init__(self) -> None:
        path = np.array(self.path, dtype=float)
        if path.size == 0:
            path = path.reshape(0, path.shape[-1] if path.ndim == 2 else 0)
        elif path.ndim != 2:
            raise ValueError(f"path must have shape (k, d), got {path.shape}")
        self.path = path
        self.trace = [(float(t), int(s), int(c), float(b)) for t, s, c, b in self.trace]

    def to_dict(self) -> dict:
        """Plain-Python, JSON-safe dict (path as nested lists; inf / nan -> None)."""
        return {f.name: _jsonable(getattr(self, f.name)) for f in fields(self)}

    @classmethod
    def from_dict(cls, d: dict) -> Result:
        """Inverse of :meth:`to_dict`. Keys that are not Result fields (config, host, ...) are ignored."""
        kw = {f.name: d[f.name] for f in fields(cls) if f.name in d}
        kw["t_first"] = _inf_if_none(kw.get("t_first"))
        kw["cost"] = _inf_if_none(kw.get("cost"))
        kw["time_total"] = _inf_if_none(kw.get("time_total"))
        kw["trace"] = [(t, s, c, _inf_if_none(b)) for t, s, c, b in kw.get("trace", [])]
        return cls(**kw)


def check_result(result: Result, problem: Problem, *, atol: float = 1e-6,
                 rtol: float = 1e-9) -> list[str]:
    """Return the violated invariants of ``result`` for ``problem`` (empty list = consistent).

    I1  success  <=>  t_first < inf  <=>  checks_first >= 0  <=>  cost < inf  <=>  len(path) >= 2
    I2  trace (skipped if extra["no_trace"]): times and check counts non-decreasing, best_cost
        strictly decreasing, first row = (t_first, checks_first), last best_cost = cost;
        empty when success is False
    I3  path has shape (k, d), starts at start and ends at goal (within atol), its length equals
        cost (within rtol), and cost >= c_min − atol (Proposition 2)

    atol defaults to 1e-6 because OMPL accepts the goal within that distance. Collision-freeness
    of the path needs a CollisionChecker and is checked separately.
    Cost: O(k·d + len(trace)).
    """
    v: list[str] = []
    r, p = result, problem

    # I1: the five ways of saying "a solution was found" agree.
    flags = {
        "t_first < inf": math.isfinite(r.t_first),
        "checks_first >= 0": r.checks_first >= 0,
        "cost < inf": math.isfinite(r.cost),
        "len(path) >= 2": r.path.shape[0] >= 2,
    }
    for name, ok in flags.items():
        if ok != bool(r.success):
            v.append(f"I1: success={r.success} but {name} is {ok}")
    for name in ("n_nodes", "n_state_checks", "n_motion_checks"):
        if getattr(r, name) < 0:
            v.append(f"I1: {name} = {getattr(r, name)} < 0")
    if r.success and r.checks_first > r.n_state_checks:
        v.append(f"I1: checks_first={r.checks_first} > n_state_checks={r.n_state_checks}")
    if r.success and r.t_first > r.time_total + atol:
        v.append(f"I1: t_first={r.t_first} > time_total={r.time_total}")

    # I2: the trace is a monotone record of improvements.
    if not r.extra.get("no_trace", False):
        tr = r.trace
        if not r.success and tr:
            v.append(f"I2: success=False but trace has {len(tr)} rows")
        if r.success and not tr:
            v.append("I2: success=True but trace is empty")
        if tr:
            t = np.array([row[0] for row in tr])
            s = np.array([row[1] for row in tr])
            c = np.array([row[2] for row in tr])
            b = np.array([row[3] for row in tr])
            if np.any(np.diff(t) < 0):
                v.append("I2: trace times decrease")
            if np.all(s >= 0) and np.any(np.diff(s) < 0):   # OMPL reports n_samples = -1
                v.append("I2: trace n_samples decrease")
            if np.any(np.diff(c) < 0):
                v.append("I2: trace n_state_checks decrease")
            if np.any(np.diff(b) >= 0):
                v.append("I2: trace best_cost does not strictly decrease")
            if r.success:
                if abs(t[0] - r.t_first) > atol:
                    v.append(f"I2: trace[0].t={t[0]} != t_first={r.t_first}")
                if c[0] != r.checks_first:
                    v.append(f"I2: trace[0].checks={c[0]} != checks_first={r.checks_first}")
                if not math.isclose(b[-1], r.cost, rel_tol=rtol, abs_tol=atol):
                    v.append(f"I2: trace[-1].best_cost={b[-1]} != cost={r.cost}")

    # I3: the reported path is a solution of this problem and its cost is its length.
    if r.success and r.path.shape[0] >= 2:
        if r.path.shape[1] != p.dim:
            v.append(f"I3: path has dimension {r.path.shape[1]}, problem has {p.dim}")
        else:
            if np.linalg.norm(r.path[0] - p.start) > atol:
                v.append(f"I3: path starts at {r.path[0]}, not at start {p.start}")
            if np.linalg.norm(r.path[-1] - p.goal) > atol:
                v.append(f"I3: path ends at {r.path[-1]}, not at goal {p.goal}")
            length = float(np.linalg.norm(np.diff(r.path, axis=0), axis=1).sum())
            if not math.isclose(length, r.cost, rel_tol=rtol, abs_tol=atol):
                v.append(f"I3: path length {length} != cost {r.cost}")
            if r.cost < p.c_min - atol:
                v.append(f"I3: cost {r.cost} < c_min {p.c_min} (impossible, Proposition 2)")
    return v


# ---------------------------------------------------------------------------------------------
# Planner protocol
# ---------------------------------------------------------------------------------------------

@runtime_checkable
class Planner(Protocol):
    """Every planner: ``__init__(problem, checker, rng, **params)`` and ``solve(...) -> Result``.

    At least one of ``time_budget`` (seconds, measured with time.perf_counter) and
    ``max_samples`` must be given. Randomness only through the injected ``rng``.
    """

    name: str

    def __init__(self, problem: Problem, checker: CollisionChecker,
                 rng: np.random.Generator, **params: Any) -> None: ...

    def solve(self, time_budget: float | None = None,
              max_samples: int | None = None) -> Result: ...

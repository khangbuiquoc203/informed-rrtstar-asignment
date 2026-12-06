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
* :class:`Box` and :class:`Problem` are frozen: fields cannot be reassigned, obstacles are
  stored as a tuple, and every stored array is a copy backed by an immutable ``bytes`` buffer,
  so its WRITEABLE flag cannot be switched back on. A problem therefore cannot change after a
  ``CollisionChecker`` has read it. Pickle and deepcopy rebuild through the constructor, so
  copies (e.g. in worker processes) are frozen too. ``Problem.meta`` holds plain Python values.
* :meth:`Result.to_dict` writes ``inf`` as ``None`` (JSON ``null``) and ``-inf`` / ``nan`` as
  the strings ``"-inf"`` / ``"nan"``, so every line of the runner's JSONL output is standard
  JSON; :meth:`Result.from_dict` restores every float field (``t_first``, ``cost``,
  ``time_total``, ``path``, trace times and costs) exactly. ``success`` tells a failure apart.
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


def _immutable(a: np.ndarray) -> np.ndarray:
    """Float64 copy of ``a`` whose memory is an immutable ``bytes`` object.

    ``setflags(write=False)`` alone can be undone with ``setflags(write=True)`` on an array that
    owns its memory (or on the base of a view); numpy refuses that for memory it does not own
    and that is read-only, which is the case for a ``bytes`` buffer.
    """
    a = np.ascontiguousarray(a, dtype=np.float64)
    return np.frombuffer(a.tobytes(), dtype=np.float64).reshape(a.shape)


def _vector(x: Any, name: str, dim: int | None = None) -> np.ndarray:
    """Copy ``x`` into a finite, immutable float64 vector (optionally of length ``dim``)."""
    a = np.array(x, dtype=float)
    if a.ndim != 1:
        raise ValueError(f"{name} must be a 1-D array, got shape {a.shape}")
    if dim is not None and a.shape != (dim,):
        raise ValueError(f"{name} has shape {a.shape}, expected ({dim},)")
    if not np.all(np.isfinite(a)):
        raise ValueError(f"{name} has non-finite values: {a}")
    return _immutable(a)


_PLAIN = (str, int, float, bool, type(None))


def _check_plain(v: Any, name: str) -> None:
    """Raise unless ``v`` is built from str / int / float / bool / None, lists, tuples and
    dicts with str keys (what JSON can hold and ``==`` compares without ambiguity)."""
    if isinstance(v, _PLAIN):
        return
    if isinstance(v, (list, tuple)):
        for i, x in enumerate(v):
            _check_plain(x, f"{name}[{i}]")
        return
    if isinstance(v, dict):
        for k, x in v.items():
            if not isinstance(k, str):
                raise ValueError(f"{name} has a non-str key {k!r}")
            _check_plain(x, f"{name}[{k!r}]")
        return
    raise ValueError(f"{name} is {type(v).__name__}; meta holds plain Python values only")


# ---------------------------------------------------------------------------------------------
# Box
# ---------------------------------------------------------------------------------------------

@dataclass(frozen=True, eq=False)
class Box:
    """Closed axis-aligned box {x : lo <= x <= hi}.

    Equality and hashing compare the coordinates (a dataclass over numpy arrays would raise
    on ``==`` and be unhashable); the arrays are immutable copies, so the box really is.
    """

    lo: np.ndarray  # shape (d,)
    hi: np.ndarray  # shape (d,)

    def __post_init__(self) -> None:
        lo = _vector(self.lo, "Box.lo")
        hi = _vector(self.hi, "Box.hi", dim=lo.shape[0])          # both immutable copies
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

    def __reduce__(self) -> tuple:
        # pickle / deepcopy rebuild through __init__: the default path would restore plain,
        # writeable arrays and skip validation
        return (Box, (np.array(self.lo), np.array(self.hi)))


# ---------------------------------------------------------------------------------------------
# Problem
# ---------------------------------------------------------------------------------------------

@dataclass(frozen=True, eq=False)
class Problem:
    """A planning instance: space bounds, start, goal point, obstacles and generation metadata.

    Solutions must end exactly at ``goal``; planners try to connect to it whenever a new vertex
    lies within ``goal_radius`` of it (theory.md, remark after Proposition 1).

    Frozen (theory.md, Proposition 1): fields cannot be reassigned, ``obstacles`` is a tuple
    (any iterable of Box is accepted), arrays are immutable. To change a problem, build a new
    one. ``meta`` is a dict of plain Python values (see :func:`_check_plain`); it is not read by
    the oracle.
    """

    name: str                    # e.g. "C1_gap0.03_s100"
    dim: int
    lo: np.ndarray               # (d,) lower bounds of X
    hi: np.ndarray               # (d,) upper bounds of X
    start: np.ndarray            # (d,)
    goal: np.ndarray             # (d,)
    goal_radius: float
    obstacles: tuple[Box, ...]   # any iterable of Box; stored as a tuple
    seed: int
    meta: dict = field(default_factory=dict)   # generation parameters: gap_ratio, width_ratio, ...

    def __post_init__(self) -> None:
        set_ = object.__setattr__        # frozen dataclass: fields are set once, here
        if isinstance(self.dim, (bool, np.bool_)) or not (
                isinstance(self.dim, (int, np.integer)) and self.dim >= 1):
            raise ValueError(f"dim must be a positive integer, got {self.dim!r}")
        d = int(self.dim)
        set_(self, "dim", d)
        lo = _vector(self.lo, "Problem.lo", d)
        hi = _vector(self.hi, "Problem.hi", d)
        if np.any(lo >= hi):
            raise ValueError(f"Problem needs lo < hi, got lo={lo}, hi={hi}")
        start = _vector(self.start, "Problem.start", d)
        goal = _vector(self.goal, "Problem.goal", d)
        for nm, pt in (("start", start), ("goal", goal)):
            if np.any(pt < lo) or np.any(pt > hi):
                raise ValueError(f"{nm} {pt} lies outside the space [{lo}, {hi}]")
        if not (math.isfinite(self.goal_radius) and self.goal_radius > 0):
            raise ValueError(f"goal_radius must be finite and > 0, got {self.goal_radius}")
        obstacles = tuple(self.obstacles)
        for j, b in enumerate(obstacles):
            if not isinstance(b, Box):
                raise ValueError(f"obstacles[{j}] is {type(b).__name__}, expected Box")
            if b.dim != d:
                raise ValueError(f"obstacles[{j}] has dim {b.dim}, expected {d}")
        _check_plain(self.meta, "meta")
        if not isinstance(self.meta, dict):
            raise ValueError(f"meta must be a dict, got {type(self.meta).__name__}")
        if obstacles:
            LO = _immutable(np.stack([b.lo for b in obstacles]))
            HI = _immutable(np.stack([b.hi for b in obstacles]))
        else:
            LO, HI = _immutable(np.empty((0, d))), _immutable(np.empty((0, d)))
        for nm, val in (("lo", lo), ("hi", hi), ("start", start), ("goal", goal),
                        ("goal_radius", float(self.goal_radius)), ("obstacles", obstacles),
                        ("seed", int(self.seed)), ("meta", dict(self.meta)),
                        ("_LO", LO), ("_HI", HI)):
            set_(self, nm, val)

    @property
    def c_min(self) -> float:
        """||goal − start||: lower bound on the cost of every feasible path (Proposition 2)."""
        return float(np.linalg.norm(self.goal - self.start))

    def obstacle_arrays(self) -> tuple[np.ndarray, np.ndarray]:
        """Immutable (LO, HI) of shape (m, d) for vectorised tests; (0, d) when m = 0."""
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

    __hash__ = None  # meta is a dict: not hashable

    def __reduce__(self) -> tuple:
        # pickle / deepcopy (e.g. sending a problem to worker processes) rebuild through
        # __init__, so the copy is validated and frozen again and _LO / _HI match its obstacles
        return (Problem, tuple(getattr(self, f.name) for f in fields(self)))


# ---------------------------------------------------------------------------------------------
# Result
# ---------------------------------------------------------------------------------------------

def _jsonable(v: Any) -> Any:
    """Convert numpy types / arrays / tuples to plain Python.

    Finite floats stay floats; inf becomes None (null), -inf and nan become "-inf" and "nan",
    so the output is strict JSON and :func:`_float_from_json` can undo every case.
    """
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
        if math.isfinite(f):
            return f
        if f == math.inf:
            return None
        return "-inf" if f < 0 else "nan"
    return v


def _count(x: Any, name: str) -> int:
    """``x`` as an int; a float is accepted only if it is a whole number (5.0, not 5.7)."""
    if isinstance(x, (bool, np.bool_)):
        raise ValueError(f"{name} must be an integer, got {x!r}")
    if isinstance(x, (int, np.integer)):
        return int(x)
    if isinstance(x, (float, np.floating)) and float(x).is_integer():
        return int(x)
    raise ValueError(f"{name} must be an integer, got {x!r}")


def _float_from_json(v: Any) -> float:
    """Inverse of :func:`_jsonable` for one float: None -> inf, "-inf" / "nan" -> -inf / nan."""
    return math.inf if v is None else float(v)


@dataclass(eq=False)
class Result:
    """Outcome of one ``Planner.solve`` call.

    All times are seconds on one clock whose origin is the start of ``solve``: ``t_first``,
    the trace times and ``time_total`` (the duration of the whole call). ``n_samples`` counts
    every sample drawn by the planner's main loop, rejected ones included; the counters are
    their values at the end of the call. ``trace`` gets one row (t, n_samples,
    n_state_checks, best_cost), the same quantities at that moment, EACH TIME the best cost
    decreases; it is the source of the cost–time curve. Invariants: theory.md, Prop. 4.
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
    n_samples: int               # samples drawn, rejected ones included; -1 if unknown (OMPL)
    n_state_checks: int
    n_motion_checks: int
    time_total: float            # seconds of the whole solve call
    trace: list[tuple[float, int, int, float]] = field(default_factory=list)
    extra: dict = field(default_factory=dict)  # planner-specific (final radius, rewires, no_trace, ...)

    def __post_init__(self) -> None:
        path = np.array(self.path, dtype=float)
        if path.size == 0:
            path = path.reshape(0, path.shape[-1] if path.ndim == 2 else 0)
        elif path.ndim != 2:
            raise ValueError(f"path must have shape (k, d), got {path.shape}")
        self.path = path
        self.trace = [(float(t), _count(s, "trace n_samples"), _count(c, "trace n_state_checks"),
                       float(b)) for t, s, c, b in self.trace]

    def to_dict(self) -> dict:
        """Plain-Python, strict-JSON dict (path as nested lists; inf -> None, -inf / nan -> str).

        An empty path is written as [] and comes back with shape (0, 0): [] has no dimension.
        """
        return {f.name: _jsonable(getattr(self, f.name)) for f in fields(self)}

    @classmethod
    def from_dict(cls, d: dict) -> Result:
        """Inverse of :meth:`to_dict`. Keys that are not Result fields (config, host, ...) are
        ignored; a missing required field raises TypeError (null stands for inf, so a missing
        float is not read as inf)."""
        kw = {f.name: d[f.name] for f in fields(cls) if f.name in d}
        f = _float_from_json
        for name in ("t_first", "cost", "time_total"):
            if name in kw:
                kw[name] = f(kw[name])
        if "path" in kw:
            kw["path"] = [[f(x) for x in row] for row in kw["path"]]
        kw["trace"] = [(f(t), s, c, f(b)) for t, s, c, b in kw.get("trace", [])]
        return cls(**kw)


def check_result(result: Result, problem: Problem, *, atol: float = 1e-6,
                 rtol: float = 1e-9) -> list[str]:
    """Return the violated invariants of ``result`` for ``problem`` (empty list = consistent).

    I1  success  <=>  t_first < inf  <=>  checks_first >= 0  <=>  cost < inf  <=>  len(path) >= 2
        time_total finite and >= 0, t_first >= 0, counters >= 0 except n_samples >= -1
    I2  trace (skipped if extra["no_trace"]): times and best_costs finite, times and check
        counts non-decreasing, best_cost strictly decreasing, first row = (t_first,
        checks_first), last best_cost = cost, last row within the final values (t <= time_total,
        checks <= n_state_checks); empty when success is False. Sample counts: n_samples = -1
        (unknown, OMPL) iff every row has -1; otherwise every row is >= 0, non-decreasing and
        the last row is <= n_samples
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
    if r.n_samples < -1:                                  # -1 alone means "unknown" (OMPL)
        v.append(f"I1: n_samples = {r.n_samples} < -1")
    if r.success and r.checks_first > r.n_state_checks:
        v.append(f"I1: checks_first={r.checks_first} > n_state_checks={r.n_state_checks}")
    if r.success and r.t_first > r.time_total + atol:
        v.append(f"I1: t_first={r.t_first} > time_total={r.time_total}")
    if not (math.isfinite(r.time_total) and r.time_total >= 0):
        v.append(f"I1: time_total={r.time_total} is not a finite value >= 0")
    if r.success and r.t_first < 0:
        v.append(f"I1: t_first is negative ({r.t_first})")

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
            # sample counts: unknown (-1) in the Result and in every row, or known everywhere
            if r.n_samples == -1:
                if np.any(s != -1):
                    v.append("I2: n_samples = -1 (unknown) but the trace has other sample counts")
            elif np.any(s < 0):
                v.append("I2: trace has a negative n_samples while n_samples is known")
            elif np.any(np.diff(s) < 0):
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
            # comparisons with nan are False, so the checks above cannot see a nan row
            if not (np.all(np.isfinite(t)) and np.all(np.isfinite(b))):
                v.append("I2: trace has a non-finite time or best_cost")
            # each row is a snapshot of quantities that only grow during the call
            if c[-1] > r.n_state_checks:
                v.append(f"I2: trace[-1].checks={c[-1]} > n_state_checks={r.n_state_checks}")
            if t[-1] > r.time_total + atol:
                v.append(f"I2: trace[-1].t={t[-1]} > time_total={r.time_total}")
            if r.n_samples >= 0 and s[-1] > r.n_samples:
                v.append(f"I2: trace[-1].n_samples={s[-1]} > n_samples={r.n_samples}")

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

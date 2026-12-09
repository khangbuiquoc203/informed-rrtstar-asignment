"""Experiment environments C1, C2, C3 and the illustrative maze.

Every generator is a pure function of (parameters, seed): all randomness comes from
``np.random.default_rng(seed)`` created inside the function, in a fixed draw order, so the same
name always gives the same :class:`~sbp.core.types.Problem` (reports/core_env/theory.md,
section 2.4). The name is the identifier of an instance: ``get_problem(p.name) == p``, and a
parameter that the name cannot represent exactly is refused.

Classes (all obstacles are closed axis-aligned boxes)
    C1  wall with a gap      [0,100]^2, wall x in [48,52] with a gap of height 100*gap_ratio;
                             the gap centre avoids (42.5, 57.5), so the gap never contains y = 50
                             and the straight line start-goal is always blocked
    C2  central block        square of side L = max(40*width_ratio, 48), block 20 high and
                             w ~ U[4,16] wide; w depends on the seed only
    C3  random boxes         [0,100]^d, d = 3 (30 boxes, sides U[10,30]) or d = 4 (40 boxes,
                             sides U[15,40]); boxes lie inside the space; boxes within 3 of
                             start or goal are dropped
    maze2d                   three staggered walls (illustration only)

Invariants (tested in tests/test_generators.py): start and goal are free with clearance at
least the class step delta of configs/envs.yaml; every box is at least delta thick, so an
accepted motion cannot pass through the thickness of an obstacle (theory.md, Corollary 2(i)),
although it can cut into a corner by at most delta/2 (Proposition 8).

The motion-check step delta of each class lives in ``configs/envs.yaml`` only.
"""

from __future__ import annotations

import copy
import functools
import math
import re
from typing import Any

import numpy as np
import yaml

from sbp import config
from sbp.core.types import Box, Problem

C1_MARGIN = 5.0                     # least distance from the gap edge to the line y = 50
C1_H_MAX = 5.0                      # largest gap height (gap_ratio <= 0.05)
C1_EXCLUSION = (50.0 - (C1_H_MAX / 2 + C1_MARGIN), 50.0 + (C1_H_MAX / 2 + C1_MARGIN))
C1_WALL = (48.0, 52.0)              # x-extent of the wall (thickness 4)
C2_D_GOAL = 40.0                    # distance start-goal of C2
C3_CLEARANCE = 3.0                  # boxes closer than this to start or goal are dropped
C3_SPEC = {3: (30, (10.0, 30.0)), 4: (40, (15.0, 40.0))}   # dim -> (boxes, side range)
OCCUPANCY_SAMPLES = 20_000          # Monte Carlo points for the occupied volume share
CHUNK = 4096                        # points tested together in the occupancy estimate
SPLITS = ("tune", "report")

_NAME_FORMS = ("C1_gap<r with 2 decimals>_s<seed>", "C2_w<r>_s<seed>",
               "C3_d<3|4>_s<seed>", "C3_d<3|4>_m<boxes>_s<seed>", "maze2d")
_RE_C1 = re.compile(r"C1_gap(\d+\.\d{2})_s(\d+)")
_RE_C2 = re.compile(r"C2_w(\d+(?:\.\d+)?(?:e[+-]?\d+)?)_s(\d+)")
_RE_C3 = re.compile(r"C3_d([34])(?:_m(\d+))?_s(\d+)")


# ---------------------------------------------------------------------------------------------
# helpers
# ---------------------------------------------------------------------------------------------

def _check_seed(seed: Any) -> int:
    """Return ``seed`` as int; only non-negative integers (not bool) are accepted."""
    if isinstance(seed, (bool, np.bool_)) or not isinstance(seed, (int, np.integer)) or seed < 0:
        raise ValueError(f"seed must be a non-negative integer, got {seed!r}")
    return int(seed)


def _ratio_text(value: Any, spec: str, what: str) -> tuple[float, str]:
    """Return ``(float(value), its text in the instance name)``; refuse a parameter that the
    text does not represent exactly (e.g. gap_ratio 0.025 would be named 0.03 and rebuilt as a
    different map). The value is turned into a Python float first, so a numpy float32 such as
    np.float32(0.03) = 0.029999999329... is refused too instead of being compared in float32."""
    v = float(value)
    text = format(v, spec)
    if float(text) != v:
        raise ValueError(f"{what} = {value!r} (= {v!r} as a float) is written {text!r} in the "
                         f"instance name, which reads back as {float(text)!r}; use a value the "
                         f"name represents exactly")
    return v, text


def _c1_name(gap_ratio: Any, seed: Any) -> tuple[float, int, str]:
    """Checked parameters and name of a C1 instance (shared by wall_gap and list_problems).
    The range is checked on the value as given, before it is turned into a float."""
    if not 0.0 < gap_ratio <= C1_H_MAX / 100.0:
        raise ValueError(f"gap_ratio must be in (0, 0.05], got {gap_ratio!r}")
    seed = _check_seed(seed)
    r, text = _ratio_text(gap_ratio, ".2f", "gap_ratio")
    return r, seed, f"C1_gap{text}_s{seed}"


def _c2_name(width_ratio: Any, seed: Any) -> tuple[float, int, str]:
    """Checked parameters and name of a C2 instance (shared by center_block and list_problems).
    The range is checked on the value as given, before it is turned into a float."""
    if not width_ratio > 0:
        raise ValueError(f"width_ratio must be > 0, got {width_ratio!r}")
    seed = _check_seed(seed)
    r, text = _ratio_text(width_ratio, "g", "width_ratio")
    return r, seed, f"C2_w{text}_s{seed}"


def _inside_any(P: np.ndarray, LO: np.ndarray, HI: np.ndarray) -> np.ndarray:
    """Boolean mask: row i of ``P`` (n, d) lies in at least one closed box [LO_j, HI_j].

    A plain box test for the occupancy estimate, deliberately not the CollisionChecker, so
    building an instance never touches any check counter. O(n * m * d) time, memory bounded
    by CHUNK * m * d booleans.
    """
    out = np.zeros(len(P), dtype=bool)
    if len(LO) == 0:
        return out
    for s in range(0, len(P), CHUNK):
        Q = P[s:s + CHUNK, None, :]
        out[s:s + CHUNK] = np.any(np.all((Q >= LO) & (Q <= HI), axis=2), axis=1)
    return out


@functools.lru_cache(maxsize=1)
def _read_config() -> dict:
    with open(config.CONFIG_DIR / "envs.yaml", encoding="utf-8") as f:
        return yaml.safe_load(f)


def _load_config() -> dict:
    """Contents of configs/envs.yaml (a deep copy: callers cannot alter the cached file)."""
    return copy.deepcopy(_read_config())


# ---------------------------------------------------------------------------------------------
# generators
# ---------------------------------------------------------------------------------------------

def wall_gap(gap_ratio: float, seed: int, *, delta_hint: float = 0.5) -> Problem:
    """C1: a wall x in [48, 52] across [0, 100]^2 with one gap of height h = 100 * gap_ratio.

    The gap centre y_g is drawn uniformly from [20, 80] and redrawn while it falls in the open
    interval (42.5, 57.5) = 50 +- (h_max/2 + margin), with h_max = 5 and margin = 5. The interval
    does not depend on gap_ratio, so y_g depends on the seed only (the same seed gives the same
    gap position for every gap ratio) and the gap edge nearest to y = 50 is at least
    7.5 - h/2 >= 5 away: the straight line start-goal is blocked and c* > c_min. A draw is
    rejected with probability 1/4 (15 of 60), so 4/3 draws are needed on average.

    ``delta_hint`` is the motion-check step meant for this map; it is only checked (it must
    not exceed the wall thickness 4, Corollary 2(i)) and changes nothing in the result.
    Raises ValueError for gap_ratio outside (0, 0.05].
    """
    r, seed, name = _c1_name(gap_ratio, seed)
    if not 0.0 < delta_hint <= C1_WALL[1] - C1_WALL[0]:
        raise ValueError(f"delta_hint must be in (0, 4] (the wall thickness), got {delta_hint!r}")
    rng = np.random.default_rng(seed)
    lo_ex, hi_ex = C1_EXCLUSION
    y = rng.uniform(20.0, 80.0)
    while lo_ex < y < hi_ex:
        y = rng.uniform(20.0, 80.0)
    y = float(y)
    h = 100.0 * r
    x0, x1 = C1_WALL
    walls = [Box([x0, 0.0], [x1, y - h / 2]), Box([x0, y + h / 2], [x1, 100.0])]
    return Problem(
        name=name, dim=2, lo=[0.0, 0.0], hi=[100.0, 100.0],
        start=[20.0, 50.0], goal=[80.0, 50.0], goal_radius=5.0, obstacles=walls, seed=seed,
        meta={"cls": "C1", "goal_radius": 5.0, "gap_ratio": r, "gap_height": h,
              "gap_center": y, "margin": C1_MARGIN, "h_max": C1_H_MAX,
              "exclusion": [lo_ex, hi_ex]})


def center_block(width_ratio: float, seed: int) -> Problem:
    """C2: start (-20, 0), goal (20, 0), one block [-w/2, w/2] x [-10, 10] in the square
    [-L/2, L/2]^2 with L = max(40 * width_ratio, 48).

    w ~ U[4, 16] is the first draw of the seed's generator, so it is the same for every
    width_ratio: along the width_ratio axis only the map size changes. L >= 48 keeps a free
    corridor of width >= 14 above and below the block. ``meta['actual_ratio'] = L / 40`` is the
    ratio really used (1.2 for width_ratio = 1).
    """
    r, seed, name = _c2_name(width_ratio, seed)
    w = float(np.random.default_rng(seed).uniform(4.0, 16.0))
    L = max(C2_D_GOAL * r, C2_D_GOAL + 8.0)
    return Problem(
        name=name, dim=2, lo=[-L / 2, -L / 2], hi=[L / 2, L / 2],
        start=[-20.0, 0.0], goal=[20.0, 0.0], goal_radius=5.0,
        obstacles=[Box([-w / 2, -10.0], [w / 2, 10.0])], seed=seed,
        meta={"cls": "C2", "goal_radius": 5.0, "width_ratio": r,
              "block_w": w, "L": L, "actual_ratio": L / C2_D_GOAL})


def random_boxes(dim: int, seed: int, n_boxes: int | None = None) -> Problem:
    """C3: boxes in [0, 100]^d, start 10*1, goal 90*1, goal_radius 10.

    For each of the m boxes, in a fixed order: sides ~ U[a, b]^d, then lower corner
    ~ U(0,1)^d * (100 - sides), so every box lies inside the space and is at least a >= 10
    thick. A box whose 3-enlargement contains start or goal is dropped; it still consumes its
    draws, so the boxes kept do not depend on the filter's outcome for earlier boxes.
    d = 3: m = 30, sides U[10, 30]; d = 4: m = 40, sides U[15, 40]. ``n_boxes`` overrides m
    (the name then reads C3_d<d>_m<n>_s<seed>).

    ``meta['occupancy']`` is the occupied share of the space, estimated from
    OCCUPANCY_SAMPLES uniform points of a separate stream ``default_rng([seed, 1])`` with a
    plain box test (no CollisionChecker, no counter touched); ``occupancy_se`` is its standard
    error. Time O(m * d + OCCUPANCY_SAMPLES * m * d).
    """
    if isinstance(dim, (bool, np.bool_)) or dim not in C3_SPEC:
        raise ValueError(f"dim must be one of {sorted(C3_SPEC)}, got {dim!r}")
    dim = int(dim)
    seed = _check_seed(seed)
    m_default, (a, b) = C3_SPEC[dim]
    if n_boxes is None:
        m = m_default
    elif isinstance(n_boxes, (bool, np.bool_)) or not isinstance(n_boxes, (int, np.integer)) \
            or n_boxes < 0:
        raise ValueError(f"n_boxes must be a non-negative integer, got {n_boxes!r}")
    else:
        m = int(n_boxes)
    start, goal = np.full(dim, 10.0), np.full(dim, 90.0)
    rng = np.random.default_rng(seed)
    kept: list[Box] = []
    for _ in range(m):
        side = rng.uniform(a, b, dim)
        lo = rng.uniform(0.0, 1.0, dim) * (100.0 - side)
        hi = lo + side
        near = any(np.all(x >= lo - C3_CLEARANCE) and np.all(x <= hi + C3_CLEARANCE)
                   for x in (start, goal))
        if not near:
            kept.append(Box(lo, hi))
    if kept:
        LO, HI = np.stack([k.lo for k in kept]), np.stack([k.hi for k in kept])
    else:
        LO = HI = np.empty((0, dim))
    P = np.random.default_rng([seed, 1]).uniform(0.0, 100.0, (OCCUPANCY_SAMPLES, dim))
    p = float(_inside_any(P, LO, HI).mean())
    se = math.sqrt(p * (1.0 - p) / OCCUPANCY_SAMPLES)
    name = f"C3_d{dim}_s{seed}" if n_boxes is None or m == m_default else f"C3_d{dim}_m{m}_s{seed}"
    return Problem(
        name=name, dim=dim, lo=[0.0] * dim, hi=[100.0] * dim, start=start, goal=goal,
        goal_radius=10.0, obstacles=kept, seed=seed,
        meta={"cls": "C3", "goal_radius": 10.0, "n_boxes_drawn": m, "n_boxes_kept": len(kept),
              "side_range": [a, b], "clearance": C3_CLEARANCE, "occupancy": round(p, 6),
              "occupancy_se": round(se, 6), "occupancy_samples": OCCUPANCY_SAMPLES})


def maze_2d() -> Problem:
    """Illustrative maze: [0,100] x [0,60], start (10,30), goal (90,30), three staggered walls
    [26,30]x[0,47], [48,52]x[13,60], [70,74]x[0,47] (thickness 4) that force a detour."""
    walls = [Box([26.0, 0.0], [30.0, 47.0]), Box([48.0, 13.0], [52.0, 60.0]),
             Box([70.0, 0.0], [74.0, 47.0])]
    return Problem(name="maze2d", dim=2, lo=[0.0, 0.0], hi=[100.0, 60.0], start=[10.0, 30.0],
                   goal=[90.0, 30.0], goal_radius=5.0, obstacles=walls, seed=0,
                   meta={"cls": "maze2d", "goal_radius": 5.0})


# ---------------------------------------------------------------------------------------------
# names and instance lists
# ---------------------------------------------------------------------------------------------

def get_problem(name: str) -> Problem:
    """Rebuild the instance called ``name`` (e.g. "C1_gap0.03_s100", "C2_w2_s100",
    "C3_d4_s100", "maze2d"). Raises ValueError for a name that is malformed or not in its
    canonical form (e.g. a seed written with leading zeros)."""
    if not isinstance(name, str):
        raise ValueError(f"instance name must be a str, got {type(name).__name__}")
    if name == "maze2d":
        return maze_2d()
    if mt := _RE_C1.fullmatch(name):
        p = wall_gap(float(mt[1]), int(mt[2]))
    elif mt := _RE_C2.fullmatch(name):
        p = center_block(float(mt[1]), int(mt[2]))
    elif mt := _RE_C3.fullmatch(name):
        p = random_boxes(int(mt[1]), int(mt[3]), None if mt[2] is None else int(mt[2]))
    else:
        raise ValueError(f"unknown instance name {name!r}; expected one of {_NAME_FORMS}")
    if p.name != name:
        raise ValueError(f"instance name {name!r} is not canonical; use {p.name!r}")
    return p


def list_problems(split: str) -> list[str]:
    """Instance names of ``split`` ("tune" or "report") from configs/envs.yaml, ordered by
    class, then ratio or dimension, then seed. For C3, a non-empty ``validated`` list of a
    dimension keeps only the seeds it contains.

    The config is checked, so an edited envs.yaml cannot silently list wrong names: names are
    made by the generators' own checks (a ratio the name cannot represent is refused), the
    tune and report seeds of a class must not overlap, C3 dims must be 3 or 4, ``validated``
    keys must be listed dims, and the result has no duplicate. Raises ValueError otherwise."""
    if split not in SPLITS:
        raise ValueError(f"split must be one of {SPLITS}, got {split!r}")
    cfg = _load_config()
    for cls in ("C1", "C2", "C3"):
        if set(cfg[cls]["tune_seeds"]) & set(cfg[cls]["report_seeds"]):
            raise ValueError(f"envs.yaml: {cls} tune_seeds and report_seeds overlap")
    key = f"{split}_seeds"
    names = [_c1_name(r, s)[2] for r in cfg["C1"]["gap_ratios"] for s in cfg["C1"][key]]
    names += [_c2_name(r, s)[2] for r in cfg["C2"]["width_ratios"] for s in cfg["C2"][key]]
    dims = cfg["C3"]["dims"]
    for d in dims:
        if isinstance(d, bool) or d not in C3_SPEC:
            raise ValueError(f"envs.yaml: C3 dim must be one of {sorted(C3_SPEC)}, got {d!r}")
    validated = cfg["C3"].get("validated") or {}
    for d in validated:
        if isinstance(d, bool) or not isinstance(d, int) or d not in dims:
            raise ValueError(f"envs.yaml: C3 validated key {d!r} is not one of the dims {dims}")
    for d in dims:
        keep = validated.get(d) or []
        names += [f"C3_d{d}_s{_check_seed(s)}" for s in cfg["C3"][key] if not keep or s in keep]
    if len(set(names)) != len(names):
        raise ValueError("envs.yaml lists the same instance twice")
    return names

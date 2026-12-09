"""Tests for sbp.env.generators (reports/core_env/theory.md, section 2.4)."""

from __future__ import annotations

import contextlib
import functools
import io
import json
import math
import os
import pathlib
import subprocess
import sys
import time

import numpy as np
import pytest
import yaml

from sbp import config
from sbp.core.types import Box, Problem
from sbp.env import collision, generators as gen
from sbp.env.collision import CollisionChecker
from sbp.env.generators import (center_block, get_problem, list_problems, maze_2d,
                                random_boxes, wall_gap)
from test_collision import segment_box_interval

GAP_RATIOS = (0.02, 0.03, 0.04, 0.05)
CONFIG_SEEDS = list(range(10)) + list(range(100, 105))
RANDOM_SEEDS = [int(s) for s in np.random.default_rng(2026).integers(0, 10**6, 200)]


def deltas() -> dict[str, float]:
    with open(config.CONFIG_DIR / "envs.yaml", encoding="utf-8") as f:
        return yaml.safe_load(f)["delta"]


def all_names() -> list[str]:
    return list_problems("tune") + list_problems("report") + ["maze2d"]


@functools.lru_cache(maxsize=1)
def all_problems() -> tuple:
    """Every listed instance, built once (Problem is immutable, so sharing is safe)."""
    return tuple(get_problem(n) for n in all_names())


def delta_of(p) -> float:
    return deltas()[p.meta["cls"]]


def segment_hits(p, a, b) -> bool:
    return any(segment_box_interval(np.asarray(a, float), np.asarray(b, float), o.lo, o.hi)
               is not None for o in p.obstacles)


def gap_edges(p) -> tuple[float, float]:
    """(lower, upper) edge of the C1 gap, read from the two walls."""
    low, high = sorted(p.obstacles, key=lambda b: b.lo[1])
    return float(low.hi[1]), float(high.lo[1])


# ------------------------------------------------------------------ reproducibility (E1)
@pytest.mark.parametrize("make", [lambda s: wall_gap(0.03, s), lambda s: center_block(3, s),
                                  lambda s: random_boxes(3, s), lambda s: random_boxes(4, s)])
@pytest.mark.parametrize("seed", [0, 7, 104])
def test_same_seed_same_problem(make, seed):
    assert make(seed) == make(seed)


def test_global_rng_state_is_irrelevant():
    makers = [lambda: wall_gap(0.02, 3), lambda: center_block(5, 3), lambda: random_boxes(4, 3)]
    for make in makers:
        np.random.seed(0)
        a = make()
        np.random.seed(123)
        np.random.uniform(size=1000)
        assert make() == a


def test_name_round_trip():
    names = all_names()
    for n in names:
        p = get_problem(n)
        assert p.name == n
        assert get_problem(p.name) == p


@pytest.mark.parametrize("name", ["C1_gap0.03", "C4_x_s1", "C1_gap0.03_s1x", "maze",
                                  "C1_gap0.030_s1", "C3_d5_s1", "C2_w2_s-1", " C2_w2_s1",
                                  "C2_w_s1", "C1_gap0.03_s007", "C2_w2.0_s1", "C2_w02_s1",
                                  "C3_d3_m30_s1"])
def test_bad_name_raises(name):
    with pytest.raises(ValueError, match="name"):
        get_problem(name)


def test_unrepresentable_ratio_raises():
    with pytest.raises(ValueError, match="name"):
        wall_gap(0.025, 0)
    with pytest.raises(ValueError, match="name"):
        center_block(1.2345678, 0)


def test_float32_ratio_refused():
    """np.float32(0.03) is 0.0299999993...: it would be named 0.03 and rebuilt as another map.
    Under numpy 2 a comparison with a Python float happens in float32, so the check must turn
    the value into a Python float first."""
    with pytest.raises(ValueError, match="name"):
        wall_gap(np.float32(0.03), 0)
    with pytest.raises(ValueError, match="name"):
        center_block(np.float32(1.1), 0)


def test_numpy_ratio_types_accepted():
    """Ratios the name represents exactly are accepted whatever their numeric type."""
    assert center_block(np.float32(1.5), 3) == center_block(1.5, 3)
    assert wall_gap(np.float64(0.03), 7) == wall_gap(0.03, 7)
    assert wall_gap(np.float64(0.03), 7).name == "C1_gap0.03_s7"
    assert center_block(2, 7) == center_block(2.0, 7)


@pytest.mark.parametrize("make, args, error, match", [
    (wall_gap, ("0.03", 0), TypeError, "not supported"),
    (wall_gap, (math.nan, 0), ValueError, r"\(0, 0\.05\]"),
    (wall_gap, (0.06, 0), ValueError, r"\(0, 0\.05\]"),
    (wall_gap, (0.0, 0), ValueError, r"\(0, 0\.05\]"),
    (wall_gap, (0.025, 0), ValueError, "name"),
    (wall_gap, (0.03, -1), ValueError, "seed"),
    (wall_gap, (0.03, True), ValueError, "seed"),
    (wall_gap, (0.03, 1.5), ValueError, "seed"),
    (center_block, (0, 0), ValueError, "> 0"),
    (center_block, (-1, 0), ValueError, "> 0"),
    (center_block, (math.nan, 0), ValueError, "> 0"),
    (center_block, ("2", 0), TypeError, "not supported"),
    (center_block, (1.2345678, 0), ValueError, "name"),
    (center_block, (2, "3"), ValueError, "seed"),
])
def test_bad_ratio_error_types(make, args, error, match):
    """Each bad input is refused with the same error, for the same reason, as before."""
    with pytest.raises(error, match=match):
        make(*args)


@pytest.mark.parametrize("seed", [-1, 1.5, True, "3"])
def test_bad_seed_raises(seed):
    with pytest.raises(ValueError, match="seed"):
        wall_gap(0.03, seed)


def test_splits_disjoint():
    tune, report = list_problems("tune"), list_problems("report")
    assert len(set(tune)) == len(tune) and len(set(report)) == len(report)
    assert not set(tune) & set(report)
    assert len(tune) + len(report) == 4 * 15 + 6 * 15 + 2 * 20
    with pytest.raises(ValueError, match="split"):
        list_problems("all")


def test_config_is_not_shared_mutable_state():
    cfg = gen._load_config()
    cfg["C1"]["gap_ratios"].append(0.5)
    assert 0.5 not in gen._load_config()["C1"]["gap_ratios"]


def _set(path: str, value):
    """Config edit: set cfg[a][b] = value for path "a.b"."""
    a, b = path.split(".")

    def edit(cfg):
        cfg[a][b] = value
    return edit


@pytest.mark.parametrize("edit", [
    _set("C1.gap_ratios", [0.025]),                 # named 0.03, rebuilt as another map
    _set("C1.gap_ratios", [0.025, 0.03]),           # same name twice
    _set("C1.gap_ratios", [0.03, 0.03]),            # listed twice
    _set("C2.report_seeds", [9, 100]),              # 9 is also a tune seed
    _set("C3.validated", {"3": [0], 4: []}),        # string key would be ignored
    _set("C3.validated", {True: [0]}),              # bool key
    _set("C1.tune_seeds", [1.0]),                   # not an integer seed
    _set("C1.gap_ratios", [0.5]),                   # outside (0, 0.05]
    _set("C3.dims", [5]),                           # no such C3 class
], ids=["ratio_rounded", "ratio_collides", "ratio_twice", "seed_overlap", "validated_str_key",
        "validated_bool_key", "seed_float", "ratio_out_of_range", "dim_5"])
def test_list_problems_rejects_bad_config(edit, monkeypatch):
    """A mistake in envs.yaml is reported when the instances are listed, not silently turned
    into a wrong or duplicated instance list."""
    cfg = gen._load_config()
    edit(cfg)
    monkeypatch.setattr(gen, "_read_config", lambda: cfg)
    with pytest.raises(ValueError):
        list_problems("tune") + list_problems("report")


def test_listed_names_rebuild_with_same_name():
    for name in list_problems("tune") + list_problems("report"):
        assert get_problem(name).name == name


# ------------------------------------------------------------------ C1 geometry
@pytest.mark.parametrize("r", GAP_RATIOS)
@pytest.mark.parametrize("seed", [0, 1, 6, 100])
def test_c1_gap_geometry(r, seed):
    p = wall_gap(r, seed)
    c = CollisionChecker(p, 0.5)
    y, h = p.meta["gap_center"], 100.0 * r
    lower, upper = gap_edges(p)
    assert upper - lower == pytest.approx(h, abs=1e-12)
    assert (lower + upper) / 2 == pytest.approx(y, abs=1e-12)
    assert c.is_state_valid(np.array([50.0, y]))
    assert not c.is_state_valid(np.array([50.0, y + h / 2 + 1]))
    assert not c.is_state_valid(np.array([50.0, y - h / 2 - 1]))
    assert len(p.obstacles) == 2
    for b in p.obstacles:
        assert (b.lo[0], b.hi[0]) == (48.0, 52.0)


@pytest.mark.parametrize("r", GAP_RATIOS)
@pytest.mark.parametrize("seed", CONFIG_SEEDS)
def test_c1_straight_line_blocked(r, seed):
    p = wall_gap(r, seed)
    assert segment_hits(p, p.start, p.goal)
    lower, upper = gap_edges(p)
    y_star = lower if lower > 50 else upper       # gap edge nearest to y = 50
    assert not lower <= 50 <= upper
    c_star = 2 * math.hypot(28.0, y_star - 50.0) + 4.0
    assert c_star > p.c_min
    assert c_star >= 2 * math.hypot(28.0, gen.C1_MARGIN) + 4.0 - 1e-12


@pytest.mark.parametrize("r", [0.06, 0.0, -0.01, math.nan])
def test_c1_ratio_out_of_range(r):
    with pytest.raises(ValueError, match=r"\(0, 0\.05\]"):
        wall_gap(r, 0)


def test_c1_delta_hint_thicker_than_wall_raises():
    with pytest.raises(ValueError, match="delta_hint"):
        wall_gap(0.03, 0, delta_hint=4.5)


# ------------------------------------------------------------------ controlled design (E6)
def _documented_gap_center(seed: int) -> float:
    rng = np.random.default_rng(seed)
    lo, hi = gen.C1_EXCLUSION
    while True:
        y = rng.uniform(20.0, 80.0)
        if not lo < y < hi:
            return y


def test_c1_exclusion_constants():
    assert gen.C1_EXCLUSION == (42.5, 57.5)


def test_c1_center_depends_on_seed_only():
    for s in RANDOM_SEEDS:
        centers = {wall_gap(r, s).meta["gap_center"] for r in GAP_RATIOS}
        assert len(centers) == 1
        assert centers.pop() == _documented_gap_center(s)


def test_c1_gap_edge_far_from_axis():
    for s in RANDOM_SEEDS:
        for r in GAP_RATIOS:
            lower, upper = gap_edges(wall_gap(r, s))
            assert not lower <= 50.0 <= upper
            assert min(abs(lower - 50.0), abs(upper - 50.0)) >= gen.C1_MARGIN


def test_c2_same_block_across_ratios():
    for s in RANDOM_SEEDS:
        ws = {center_block(r, s).meta["block_w"] for r in (1, 2, 3, 4, 5, 6)}
        assert len(ws) == 1
        assert ws.pop() == np.random.default_rng(s).uniform(4.0, 16.0)


# ------------------------------------------------------------------ C2 and C3 structure
@pytest.mark.parametrize("r", [1, 2, 3, 4, 5, 6, 0.5, 1.2])
def test_c2_geometry(r):
    p = center_block(r, 11)
    L = max(40.0 * r, 48.0)
    assert np.array_equal(p.hi, [L / 2, L / 2]) and np.array_equal(p.lo, -p.hi)
    assert p.meta["L"] == L and p.meta["actual_ratio"] == L / 40.0
    (b,) = p.obstacles
    w = p.meta["block_w"]
    assert 4.0 <= w <= 16.0
    assert np.array_equal(b.lo, [-w / 2, -10.0]) and np.array_equal(b.hi, [w / 2, 10.0])
    assert segment_hits(p, p.start, p.goal)


@pytest.mark.parametrize("r", [0, -1])
def test_c2_ratio_must_be_positive(r):
    with pytest.raises(ValueError, match="width_ratio"):
        center_block(r, 0)


@pytest.mark.parametrize("dim", [3, 4])
@pytest.mark.parametrize("seed", [0, 3, 100, 109])
def test_c3_filter_and_dim(dim, seed):
    p = random_boxes(dim, seed)
    assert p.dim == dim and np.array_equal(p.start, [10.0] * dim)
    assert np.array_equal(p.goal, [90.0] * dim)
    m, _ = gen.C3_SPEC[dim]
    assert p.meta["n_boxes_drawn"] == m and p.meta["n_boxes_kept"] == len(p.obstacles) <= m
    for b in p.obstacles:
        for x in (p.start, p.goal):
            assert not (np.all(x >= b.lo - gen.C3_CLEARANCE) and np.all(x <= b.hi + gen.C3_CLEARANCE))


@pytest.mark.parametrize("dim", [2, 5])
def test_c3_dim_without_spec_raises(dim):
    with pytest.raises(ValueError, match="dim"):
        random_boxes(dim, 0)


def test_c3_explicit_box_count():
    p = random_boxes(3, 0, n_boxes=5)
    assert p.meta["n_boxes_drawn"] == 5 and p.name == "C3_d3_m5_s0" and get_problem(p.name) == p
    assert random_boxes(3, 0, n_boxes=30) == random_boxes(3, 0)
    with pytest.raises(ValueError, match="n_boxes"):
        random_boxes(3, 0, n_boxes=-1)


@pytest.mark.parametrize("dim,seed", [(3, 7), (4, 101)])
def test_c3_matches_documented_sampling(dim, seed):
    """Boxes follow the documented draw order and the occupancy uses its own stream."""
    m, (a, b) = gen.C3_SPEC[dim]
    rng = np.random.default_rng(seed)
    kept = []
    for _ in range(m):
        side = rng.uniform(a, b, dim)
        lo = rng.uniform(0.0, 1.0, dim) * (100.0 - side)
        hi = lo + side
        if not any(np.all(x >= lo - 3.0) and np.all(x <= hi + 3.0)
                   for x in (np.full(dim, 10.0), np.full(dim, 90.0))):
            kept.append((lo, hi))
    p = random_boxes(dim, seed)
    assert len(p.obstacles) == len(kept)
    for o, (lo, hi) in zip(p.obstacles, kept):
        assert np.array_equal(o.lo, lo) and np.array_equal(o.hi, hi)
    P = np.random.default_rng([seed, 1]).uniform(0.0, 100.0, (gen.OCCUPANCY_SAMPLES, dim))
    LO, HI = np.array([k[0] for k in kept]), np.array([k[1] for k in kept])
    inside = np.any(np.all((P[:, None, :] >= LO) & (P[:, None, :] <= HI), axis=2), axis=1)
    assert p.meta["occupancy"] == round(float(inside.mean()), 6)


def test_meta_plain():
    for p in all_problems():
        json.dumps(p.meta, allow_nan=False)
        assert p.meta["cls"] in ("C1", "C2", "C3", "maze2d")
        assert type(p.meta["goal_radius"]) is float and p.meta["goal_radius"] == p.goal_radius
    assert type(wall_gap(0.03, 0).meta["gap_center"]) is float
    assert type(random_boxes(3, 0).meta["occupancy"]) is float


def test_maze_layout():
    p = maze_2d()
    assert p.name == "maze2d" and p.dim == 2 and np.array_equal(p.hi, [100.0, 60.0])
    assert [(tuple(b.lo), tuple(b.hi)) for b in p.obstacles] == [
        ((26.0, 0.0), (30.0, 47.0)), ((48.0, 13.0), (52.0, 60.0)), ((70.0, 0.0), (74.0, 47.0))]
    assert segment_hits(p, p.start, p.goal)


# ------------------------------------------------------------------ validity (E2, E3)
def _exact_clearance(p, x: np.ndarray) -> float:
    """Euclidean distance from x to the nearest obstacle or to the boundary of the space.
    The distance to a closed box is ||max(lo - x, 0, x - hi)||, so the check is exact: no
    sampled points around x that could miss a thin sliver of a box."""
    to_boxes = [float(np.linalg.norm(np.maximum(np.maximum(o.lo - x, 0.0), x - o.hi)))
                for o in p.obstacles]
    return min(to_boxes + [float(np.min(x - p.lo)), float(np.min(p.hi - x))])


def test_start_goal_exact_clearance():
    for p in all_problems():
        d = delta_of(p)
        c = CollisionChecker(p, d)
        assert c.is_state_valid(p.start) and c.is_state_valid(p.goal), p.name
        assert _exact_clearance(p, p.start) >= d, p.name
        assert _exact_clearance(p, p.goal) >= d, p.name


def test_exact_clearance_detects_near_box():
    """The check above catches a box closer than delta to start or goal, wherever it sits:
    one at 0.14 from the start, and one whose corner is 0.99 * delta from the goal (a corner
    that a few points sampled on the delta-sphere around the goal usually miss)."""
    base = wall_gap(0.03, 0)
    corner = base.goal + 0.99 * 0.5 / math.sqrt(2)
    for extra in (Box(base.start + 0.1, base.start + 5.0), Box(corner, corner + 5.0)):
        p = Problem(name="near_box", dim=2, lo=base.lo, hi=base.hi, start=base.start,
                    goal=base.goal, goal_radius=base.goal_radius,
                    obstacles=list(base.obstacles) + [extra], seed=0, meta=dict(base.meta))
        assert min(_exact_clearance(p, p.start), _exact_clearance(p, p.goal)) < 0.5


def test_min_thickness_at_least_delta():
    for p in all_problems():
        d = delta_of(p)
        for b in p.obstacles:
            assert float(np.min(b.hi - b.lo)) >= d, p.name


def test_c3_boxes_inside_space():
    for p in all_problems():
        if p.meta["cls"] == "C3":
            for b in p.obstacles:
                assert np.all(b.lo >= p.lo) and np.all(b.hi <= p.hi), p.name


def test_c3_occupancy_does_not_use_the_collision_checker(monkeypatch):
    def refuse(*args, **kwargs):
        raise AssertionError("generators must not build a CollisionChecker")
    monkeypatch.setattr(collision.CollisionChecker, "__init__", refuse)
    p = random_boxes(4, 5)
    assert 0.0 <= p.meta["occupancy"] <= 1.0
    assert 0.0 < p.meta["occupancy_se"] < 0.01


def test_c3_build_time():
    random_boxes(4, 0)                          # warm-up
    t = time.perf_counter()
    for s in range(5):
        random_boxes(4, s)
    # measured about 0.03 s; the bound leaves about 16x for slow CI runners and still catches
    # an order-of-magnitude slowdown
    assert (time.perf_counter() - t) / 5 < 0.5


def test_streams_are_pinned():
    """Values recorded with numpy 2.4.6. A numpy release that changes the default_rng stream
    changes every map; this test turns that into a failure instead of a silent change: record
    the new numpy version and update the values on purpose. The values cover the C1 redraw
    loop, the first C2 draw, and both C3 streams (boxes, and the occupancy stream [seed, 1])."""
    assert wall_gap(0.03, 100).meta["gap_center"] == 70.09889783012053
    assert center_block(1, 100).meta["block_w"] == 14.019779566024107
    p = random_boxes(3, 100)
    assert p.obstacles[0].lo.tolist() == [3.1483659118615273, 76.01214655404739,
                                          50.23647836555791]
    assert p.obstacles[0].hi.tolist() == [29.847998521901708, 97.94322709340514,
                                          66.01374319938198]
    assert p.meta["occupancy"] == 0.2553


# Prints one digest of every listed instance; run in this process and in fresh interpreters.
_DIGEST_CODE = """
import hashlib, json
from sbp.env.generators import get_problem, list_problems

def _canon(p):
    return json.dumps({"name": p.name, "dim": p.dim, "lo": p.lo.tolist(), "hi": p.hi.tolist(),
                       "start": p.start.tolist(), "goal": p.goal.tolist(),
                       "goal_radius": p.goal_radius, "seed": p.seed,
                       "obstacles": [[b.lo.tolist(), b.hi.tolist()] for b in p.obstacles],
                       "meta": p.meta}, sort_keys=True)

names = list_problems("tune") + list_problems("report") + ["maze2d"]
digest = hashlib.sha256("\\n".join(_canon(get_problem(n)) for n in names).encode()).hexdigest()
print(digest)
"""


def test_same_instances_in_two_processes():
    """Two fresh interpreters with different hash seeds build exactly the same instances as
    this process, so nothing depends on process state (str hashing, set order, ...)."""
    ns: dict = {}
    with contextlib.redirect_stdout(io.StringIO()):
        exec(_DIGEST_CODE, ns)
    src = str(pathlib.Path(__file__).resolve().parents[1] / "src")
    digests = []
    for hash_seed in ("0", "1"):
        env = {**os.environ, "PYTHONHASHSEED": hash_seed,
               "PYTHONPATH": src + os.pathsep + os.environ.get("PYTHONPATH", "")}
        out = subprocess.run([sys.executable, "-c", _DIGEST_CODE], env=env, capture_output=True,
                             text=True, check=True)
        digests.append(out.stdout.strip())
    assert digests == [ns["digest"], ns["digest"]]


def test_validated_list_keeps_only_its_c3_seeds(monkeypatch):
    cfg = gen._load_config()
    cfg["C3"]["validated"] = {3: [0, 100], 4: []}
    monkeypatch.setattr(gen, "_read_config", lambda: cfg)
    tune, report = list_problems("tune"), list_problems("report")
    assert [n for n in tune if n.startswith("C3_d3")] == ["C3_d3_s0"]
    assert [n for n in report if n.startswith("C3_d3")] == ["C3_d3_s100"]
    assert len([n for n in tune if n.startswith("C3_d4")]) == 10


def test_c1_exclusion_is_open(monkeypatch):
    """A draw exactly on the edge of (42.5, 57.5) is accepted: the gap edge is then exactly
    5 from y = 50 (theory.md, section 2.4)."""
    class Edge:
        def __init__(self, values):
            self.values = list(values)

        def uniform(self, lo, hi):
            return self.values.pop(0)

    for edge in gen.C1_EXCLUSION:
        monkeypatch.setattr(gen.np.random, "default_rng", lambda seed, v=edge: Edge([v]))
        p = wall_gap(0.05, 0)
        assert p.meta["gap_center"] == edge
        lower, upper = gap_edges(p)
        assert min(abs(lower - 50.0), abs(upper - 50.0)) == gen.C1_MARGIN
    monkeypatch.setattr(gen.np.random, "default_rng", lambda seed: Edge([50.0, 42.6, 20.0]))
    assert wall_gap(0.05, 0).meta["gap_center"] == 20.0      # 50 and 42.6 are redrawn

"""Tests for sbp.env.certificate: exact segment test, C3 certificates, negative controls."""

import csv
import math

import numpy as np
import pytest

from sbp.config import REPORTS_DIR, SEED
from sbp.core.types import Box, Problem
from sbp.env import generators as gen
from sbp.env.certificate import (certify, path_clearance, path_length, point_box_distance,
                                  segment_box_distance, segment_free, segment_hits_box)
from sbp.env.collision import CollisionChecker

A = np.array


def test_segment_hits_box_exact():
    lo, hi = A([0.0, 0.0]), A([1.0, 1.0])
    assert segment_hits_box(A([-1.0, 0.5]), A([2.0, 0.5]), lo, hi)          # crosses
    assert segment_hits_box(A([-1.0, 1.0]), A([2.0, 1.0]), lo, hi)          # runs along a face
    assert segment_hits_box(A([1.0, 2.0]), A([2.0, 1.0]), lo, hi) is False  # misses the corner
    assert segment_hits_box(A([0.0, 2.0]), A([2.0, 0.0]), lo, hi)           # touches corner (1,1)
    assert segment_hits_box(A([-1.0, 1.0 + 1e-9]), A([2.0, 1.0 + 1e-9]), lo, hi) is False
    assert segment_hits_box(A([0.5, 0.5]), A([0.5, 0.5]), lo, hi)           # a point inside
    assert segment_hits_box(A([1.5, 0.5]), A([1.5, 0.5]), lo, hi) is False  # a point outside
    assert segment_hits_box(A([2.0, 0.5]), A([1.0, 0.5]), lo, hi)           # ends on a face
    rng = np.random.default_rng(SEED)
    for d in (2, 3, 4):
        lo, hi = np.full(d, 0.4), np.full(d, 0.6)
        T = np.linspace(0.0, 1.0, 100_001)[:, None]
        for _ in range(70):
            a, b = rng.random(d), rng.random(d)
            X = (1 - T) * a + T * b
            sampled = bool(np.any(np.all((X >= lo) & (X <= hi), axis=1)))
            if sampled:                         # a sampled point inside => the exact test hits
                assert segment_hits_box(a, b, lo, hi)


CERT_NAMES = ["C3_d3_s100", "C3_d3_s0", "C3_d4_s100", "C3_d4_s0"]


@pytest.mark.parametrize("name", CERT_NAMES)
def test_certify_some_c3(name):
    p = gen.get_problem(name)
    c = certify(p)
    assert c.certified and c.reason == "ok"
    assert np.array_equal(c.path[0], p.start) and np.array_equal(c.path[-1], p.goal)
    assert all(segment_free(p, c.path[i], c.path[i + 1]) for i in range(len(c.path) - 1))
    chk = CollisionChecker(p, gen._load_config()["delta"]["C3"])
    assert all(chk.is_motion_valid(c.path[i], c.path[i + 1]) for i in range(len(c.path) - 1))
    assert c.length == pytest.approx(path_length(c.path)) and c.length >= p.c_min
    again = certify(p)
    assert np.array_equal(again.path, c.path) and again.length == c.length


def _wall_problem(hole):
    walls = [Box(A([45.0, 0.0]), A([55.0, 100.0]))] if hole is None else [
        Box(A([45.0, 0.0]), A([55.0, 50.0 - hole / 2])),
        Box(A([45.0, 50.0 + hole / 2]), A([55.0, 100.0]))]
    return Problem(name="wall", dim=2, lo=A([0.0, 0.0]), hi=A([100.0, 100.0]),
                   start=A([20.0, 50.0]), goal=A([80.0, 50.0]), goal_radius=5.0,
                   obstacles=tuple(walls), seed=0)


def test_negative_controls():
    closed = certify(_wall_problem(None))
    assert not closed.certified and closed.length == math.inf and closed.path.shape == (0, 2)
    narrow = _wall_problem(3.0)
    assert not certify(narrow, n_cells=25).certified    # hole narrower than a cell: unseen
    fine = certify(narrow, n_cells=100)                  # ... which does not mean infeasible
    assert fine.certified
    assert all(segment_free(narrow, fine.path[i], fine.path[i + 1])
               for i in range(len(fine.path) - 1))
    with pytest.raises(ValueError):
        certify(narrow, n_cells=1)


def test_validated_matches_certificates():
    rows = list(csv.DictReader(open(REPORTS_DIR / "envs" / "tables" / "c3_certificates.csv",
                                    encoding="utf-8")))
    assert len(rows) == 40
    validated = gen._load_config()["C3"]["validated"]
    for d in (3, 4):
        ok = sorted(int(r["seed"]) for r in rows if r["dim"] == str(d) and r["certified"] == "True")
        assert sorted(validated[d]) == ok
    cfg = gen._load_config()["C3"]
    expected = [f"C3_d{d}_s{s}" for d in (3, 4) for s in cfg["report_seeds"]]
    assert [n for n in gen.list_problems("report") if n.startswith("C3")] == expected


@pytest.mark.parametrize("d", [2, 3, 4])
def test_segment_box_distance_exact(d):
    rng = np.random.default_rng([SEED, 41, d])
    ts = np.linspace(0.0, 1.0, 20001)[:, None]
    for _ in range(300):
        lo = rng.uniform(-1, 1, d)
        hi = lo + rng.uniform(0.1, 1.5, d)
        a, b = rng.uniform(-3, 3, d), rng.uniform(-3, 3, d)
        if rng.random() < 0.2:                       # axis-parallel segment
            b[rng.integers(d)] = a[rng.integers(d)]
        exact = segment_box_distance(a, b, lo, hi)
        pts = a + ts * (b - a)
        sampled = np.linalg.norm(np.maximum(0, np.maximum(lo - pts, pts - hi)), axis=1).min()
        assert exact <= sampled + 1e-12                        # never above any sampled point
        assert exact >= sampled - np.linalg.norm(b - a) / 20000 - 1e-12   # sampling step bound
        assert (exact == 0.0) == segment_hits_box(a, b, lo, hi)
        assert segment_box_distance(b, a, lo, hi) == pytest.approx(exact, abs=1e-12)
    x = np.full(d, 3.0)
    assert segment_box_distance(x, x, np.zeros(d), np.ones(d)) == point_box_distance(x, np.zeros(d), np.ones(d))


def test_certified_paths_keep_clear_and_numpy_n_cells():
    p = gen.get_problem("C3_d3_s100")
    c = certify(p, np.int64(25))
    assert c.certified and c.n_cells == 25 and isinstance(c.n_cells, int)
    assert path_clearance(p, c.path) > 0.0
    with pytest.raises(ValueError):
        certify(p, np.bool_(True))

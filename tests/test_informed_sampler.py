"""Tests for sbp.sampling.informed (informed sampler of Informed RRT*).

Statistical tests use fixed seeds; every p-value threshold is 1e-3 divided by the number of
tests run inside the same test function, so a correct implementation fails a given test with
probability at most 1e-3 (and never, for the fixed seeds checked in CI).
"""

from __future__ import annotations

import inspect
import math

import numpy as np
import pytest
from scipy import stats

from sbp.config import SEED
from sbp.env.collision import CollisionChecker
from sbp.env.generators import get_problem
from sbp.sampling.informed import (
    COST_RTOL_BELOW,
    RTOL,
    InformedSampler,
    in_informed_set,
    rotation_to_world,
    sample_unit_ball,
)

DIMS = range(2, 9)


def _rng(*key: int) -> np.random.Generator:
    return np.random.default_rng([SEED, *key])


def _box(d: int) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """start = 5*1, goal = 95*1 in [0, 100]^d."""
    return np.full(d, 5.0), np.full(d, 95.0), np.zeros(d), np.full(d, 100.0)


def _f(X: np.ndarray, s: np.ndarray, g: np.ndarray) -> np.ndarray:
    return np.linalg.norm(X - s, axis=1) + np.linalg.norm(X - g, axis=1)


# ---------------------------------------------------------------- unit ball
def test_unit_ball_shapes() -> None:
    rng = _rng(1)
    assert sample_unit_ball(rng, 3).shape == (3,)
    assert sample_unit_ball(rng, 3, 7).shape == (7, 3)
    assert sample_unit_ball(rng, 3, 0).shape == (0, 3)


def test_unit_ball_inside() -> None:
    for d in DIMS:
        x = sample_unit_ball(_rng(2, d), d, 20000)
        assert np.all(np.linalg.norm(x, axis=1) <= 1.0)


def test_unit_ball_radius_law() -> None:
    """Uniform in the ball <=> ||x||^d ~ U(0, 1)."""
    for d in DIMS:
        x = sample_unit_ball(_rng(3, d), d, 20000)
        p = stats.kstest(np.linalg.norm(x, axis=1) ** d, "uniform").pvalue
        assert p > 1e-3 / len(DIMS), (d, p)


def test_unit_ball_second_moment() -> None:
    """E[x x^T] = I / (d + 2) for the uniform ball."""
    n = 50000
    for d in DIMS:
        x = sample_unit_ball(_rng(4, d), d, n)
        prods = x[:, :, None] * x[:, None, :]
        mean = prods.mean(axis=0)
        se = prods.std(axis=0) / math.sqrt(n)
        z = np.abs(mean - np.eye(d) / (d + 2)) / se
        assert z.max() < 5.0, (d, z.max())


# ---------------------------------------------------------------- rotation
def _directions(d: int, rng: np.random.Generator) -> list[np.ndarray]:
    dirs = []
    for i in range(d):
        for sgn in (1.0, -1.0):
            e = np.zeros(d)
            e[i] = sgn
            dirs.append(e)
    for sgn in (1.0, -1.0):
        e = np.zeros(d)
        e[0] = sgn
        dirs.append(e + 1e-9 * rng.standard_normal(d))
    dirs.extend(rng.standard_normal((50, d)))
    return dirs


def test_rotation_is_so_d() -> None:
    for d in DIMS:
        rng = _rng(5, d)
        for v in _directions(d, rng):
            start = rng.uniform(-10, 10, d)
            goal = start + 3.0 * v / np.linalg.norm(v)
            C = rotation_to_world(start, goal)
            a1 = (goal - start) / np.linalg.norm(goal - start)
            assert np.max(np.abs(C.T @ C - np.eye(d))) <= 1e-12
            assert abs(np.linalg.det(C) - 1.0) <= 1e-12
            assert np.max(np.abs(C[:, 0] - a1)) <= 1e-12


# ---------------------------------------------------------------- validation
def test_input_validation() -> None:
    s, g, lo, hi = _box(2)
    rng = _rng(6)
    with pytest.raises(ValueError):
        InformedSampler(s, s, lo, hi)
    with pytest.raises(ValueError):
        InformedSampler(s, g, lo, np.array([100.0, 0.0]))
    with pytest.raises(ValueError):
        InformedSampler(np.array([np.nan, 5.0]), g, lo, hi)
    with pytest.raises(ValueError):
        InformedSampler(np.array([np.inf, 5.0]), g, lo, hi)
    with pytest.raises(ValueError):
        InformedSampler(s, g[:1], lo, hi)
    with pytest.raises(ValueError):
        InformedSampler(s, g, lo, hi, max_rejection_draws=0)
    smp = InformedSampler(s, g, lo, hi)
    with pytest.raises(ValueError):
        smp.radii(math.nan)
    with pytest.raises(ValueError):
        smp.sample(rng, math.nan)
    with pytest.raises(ValueError):
        smp.in_informed_set(s, math.nan)
    with pytest.raises(ValueError):
        in_informed_set(s, s, g, math.nan)
    with pytest.raises(ValueError):
        smp.sample(rng, 200.0, "bogus")
    with pytest.raises(ValueError):
        smp.sample_ellipse(rng, math.inf, 3)
    with pytest.raises(ValueError):
        sample_unit_ball(rng, 0)
    with pytest.raises(ValueError):
        sample_unit_ball(rng, 2, -1)
    with pytest.raises(ValueError):
        rotation_to_world(s, s)


# ---------------------------------------------------------------- ellipse sampling
def test_direct_samples_inside_ellipse() -> None:
    """Includes c at and around c_min, where round-off pushes f(x) slightly above c."""
    for d in DIMS:
        rng = _rng(7, d)
        for _ in range(5):
            s, g = rng.uniform(0, 100, d), rng.uniform(0, 100, d)
            smp = InformedSampler(s, g, np.zeros(d), np.full(d, 100.0))
            for r in (1 - 1e-15, 1.0, 1 + 1e-15, 1.05, 2.0):
                c = smp.c_min * r
                X = smp.sample_ellipse(rng, c, 2000)
                assert np.all(smp.in_informed_set(X, c)), (d, r)
                x = smp.sample(rng, c, "direct")
                assert np.all(x >= smp.lo) and np.all(x <= smp.hi)


def test_direct_matches_bbox_rejection() -> None:
    """Direct samples have the law of rejection sampling from the ellipse's bounding box."""
    d, n = 3, 20000
    s, g, lo, hi = _box(d)
    smp = InformedSampler(s, g, np.full(d, -1e3), np.full(d, 1e3))
    c = 1.3 * smp.c_min
    X = smp.sample_ellipse(_rng(8), c, n)
    a, b = smp.radii(c)
    half = np.abs(smp.C) @ np.array([a] + [b] * (d - 1))
    rng = _rng(9)
    Y = np.empty((0, d))
    while len(Y) < n:
        P = rng.uniform(smp.centre - half, smp.centre + half, (n, d))
        Y = np.vstack([Y, P[_f(P, s, g) <= c]])
    Y = Y[:n]
    U, V = (X - smp.centre) @ smp.C, (Y - smp.centre) @ smp.C
    for k in range(d):
        p = stats.ks_2samp(U[:, k], V[:, k]).pvalue
        assert p > 1e-3 / d, (k, p)


def test_volume_formula() -> None:
    for d in range(2, 6):
        s, g, _, _ = _box(d)
        smp = InformedSampler(s, g, np.full(d, -1e3), np.full(d, 1e3))
        c = 1.3 * smp.c_min
        a, b = smp.radii(c)
        half = np.abs(smp.C) @ np.array([a] + [b] * (d - 1))
        n = 200000
        P = _rng(10, d).uniform(smp.centre - half, smp.centre + half, (n, d))
        frac = float(np.mean(_f(P, s, g) <= c))
        box = float(np.prod(2 * half))
        se = box * math.sqrt(frac * (1 - frac) / n)
        assert abs(frac * box - smp.volume(c)) < 5 * se, d


@pytest.mark.parametrize("name", ["maze2d", "C1_gap0.05_s100", "C2_w2_s100", "C3_d3_s100"])
def test_direct_equals_rejection_on_E_cap_X(name: str) -> None:
    """Both modes sample uniformly from E(c) ∩ X, also when E sticks out of the map."""
    p = get_problem(name)
    smp = InformedSampler(p.start, p.goal, p.lo, p.hi)
    c = 1.3 * smp.c_min
    k = 3000
    ra, rb = _rng(11, 2), _rng(11, 3)
    A = np.array([smp.sample(ra, c, "direct") for _ in range(k)])
    B = np.array([smp.sample(rb, c, "rejection") for _ in range(k)])
    for j in range(p.dim):
        pv = stats.ks_2samp(A[:, j], B[:, j]).pvalue
        assert pv > 1e-3 / p.dim, (name, j, pv)


# ---------------------------------------------------------------- rng rule
@pytest.mark.parametrize("mode,c", [("direct", math.inf), ("rejection", math.inf),
                                    ("auto", math.inf), ("uniform", 150.0)])
def test_infinite_cost_is_plain_uniform(mode: str, c: float) -> None:
    """Before the first solution the sampler uses the rng exactly like uniform sampling."""
    s, g, lo, hi = _box(3)
    smp = InformedSampler(s, g, lo, hi)
    r1, r2 = _rng(12), _rng(12)
    for _ in range(20):
        x = smp.sample(r1, c, mode)
        y = r2.uniform(lo, hi)
        assert np.array_equal(x, y)
    assert r1.bit_generator.state == r2.bit_generator.state


def test_constructor_does_not_use_rng() -> None:
    assert "rng" not in inspect.signature(InformedSampler.__init__).parameters
    s, g, lo, hi = _box(2)
    smp = InformedSampler(s, g, lo, hi)
    assert smp.draws == 0


# ---------------------------------------------------------------- degenerate costs, cap, auto
def test_degenerate_cost_returns_segment() -> None:
    for d in (2, 3):
        s, g, lo, hi = _box(d)
        smp = InformedSampler(s, g, lo, hi)
        rng = _rng(13, d)
        for _ in range(200):
            x = smp.sample(rng, smp.c_min, "direct")
            t = float((x - s) @ (g - s)) / smp.c_min ** 2
            dist = np.linalg.norm(x - (s + t * (g - s)))
            assert dist <= 1e-9 * smp.c_min and -1e-12 <= t <= 1 + 1e-12


def test_rejection_cap_raises() -> None:
    s, g, lo, hi = _box(2)
    smp = InformedSampler(s, g, lo, hi, max_rejection_draws=5000)
    with pytest.raises(RuntimeError, match="5000"):
        smp.sample(_rng(14), smp.c_min, "rejection")
    assert smp.draws == 5000


def test_auto_rule() -> None:
    s, g, lo, hi = _box(4)
    smp = InformedSampler(s, g, lo, hi)
    small, large = 1.01 * smp.c_min, 2.0 * smp.c_min
    assert smp.volume(small) < smp.vol_X < smp.volume(large)
    assert smp.resolve(small, "auto") == "direct"
    assert smp.resolve(large, "auto") == "rejection"
    assert smp.resolve(math.inf, "auto") == "uniform"
    assert smp.resolve(smp.c_min, "auto") == "direct"
    assert smp.resolve(small, "direct") == "direct"
    assert smp.resolve(large, "uniform") == "uniform"


@pytest.mark.parametrize("r", [1.02, 1.6])
def test_expected_draws(r: float) -> None:
    """Mean draws per accepted sample: vol(E)/vol(E∩X) (direct), vol(X)/vol(E∩X) (rejection)."""
    d = 3
    s, g, lo, hi = _box(d)
    smp = InformedSampler(s, g, lo, hi)
    c = r * smp.c_min
    P = _rng(15, int(r * 100)).uniform(lo, hi, (400000, d))
    v_cap = smp.vol_X * float(np.mean(_f(P, s, g) <= c))
    pred = {"direct": smp.volume(c) / v_cap, "rejection": smp.vol_X / v_cap}
    pred["auto"] = min(pred.values())
    rng = _rng(16, int(r * 100))
    for mode, want in pred.items():
        d0, k = smp.draws, 1500
        for _ in range(k):
            smp.sample(rng, c, mode)
        got = (smp.draws - d0) / k
        assert abs(got / want - 1) <= 0.10, (mode, got, want)


def test_bounds_check_not_counted() -> None:
    p = get_problem("C1_gap0.05_s100")
    chk = CollisionChecker(p, 0.5)
    smp = InformedSampler(p.start, p.goal, p.lo, p.hi)
    rng = _rng(17)
    for mode in ("direct", "rejection", "uniform", "auto"):
        for _ in range(500):
            smp.sample(rng, 1.3 * smp.c_min, mode)
    assert chk.n_state_checks == 0 and chk.n_motion_checks == 0


# ---------------------------------------------------------------- informed set (topic analysis 1)
def test_informed_set_contains_improving_paths() -> None:
    """Every point of a path of length L lies in E(L): f(x) <= L by the triangle inequality."""
    rng = _rng(18)
    for _ in range(2000):
        d = int(rng.integers(2, 9))
        s, g = rng.uniform(0, 100, d), rng.uniform(0, 100, d)
        P = np.vstack([s, rng.uniform(0, 100, (int(rng.integers(1, 8)), d)), g])
        L = float(np.linalg.norm(np.diff(P, axis=0), axis=1).sum())
        pts = [P]
        for i in range(len(P) - 1):
            t = rng.random((5, 1))
            pts.append(P[i] + t * (P[i + 1] - P[i]))
        assert np.all(in_informed_set(np.vstack(pts), s, g, L, rtol=0.0))


def test_informed_set_is_tight() -> None:
    """Without obstacles every x in E(c) lies on a path of cost <= c (s -> x -> g), and points
    outside E(c) are rejected."""
    d = 3
    s, g = np.zeros(d), np.array([10.0, 0.0, 0.0])
    smp = InformedSampler(s, g, np.full(d, -50.0), np.full(d, 50.0))
    c = 13.0
    X = smp.sample_ellipse(_rng(19), c, 5000)
    assert np.all(_f(X, s, g) <= c * (1 + 1e-12))
    Y = _rng(20).uniform(-50, 50, (50000, d))
    out = _f(Y, s, g) > c
    assert out.any() and not np.any(in_informed_set(Y[out], s, g, c, rtol=0.0))


# ---------------------------------------------------------------- invalid inputs
@pytest.mark.parametrize("factor", [0.5, 0.0, -1.0, -math.inf])
@pytest.mark.parametrize("call", ["resolve", "sample_direct", "sample_rejection", "sample_auto",
                                  "radii", "volume", "sample_ellipse"])
def test_cost_below_c_min_raises(call: str, factor: float) -> None:
    """A cost below c_min (beyond round-off) is a bookkeeping error: every cost path raises."""
    s, g, lo, hi = _box(2)
    smp = InformedSampler(s, g, lo, hi, max_rejection_draws=50)
    c = factor * smp.c_min if math.isfinite(factor) else -math.inf
    fn = {"resolve": lambda: smp.resolve(c, "auto"),
          "sample_direct": lambda: smp.sample(_rng(0), c, "direct"),
          "sample_rejection": lambda: smp.sample(_rng(0), c, "rejection"),
          "sample_auto": lambda: smp.sample(_rng(0), c, "auto"),
          "radii": lambda: smp.radii(c),
          "volume": lambda: smp.volume(c),
          "sample_ellipse": lambda: smp.sample_ellipse(_rng(0), c, 3)}[call]
    with pytest.raises(ValueError, match="below c_min"):
        fn()


@pytest.mark.parametrize("rel", [-1e-15, -4e-13, 0.0])
def test_round_off_cost_is_accepted(rel: float) -> None:
    """Costs within round-off below c_min still give samples on the start-goal segment."""
    s, g, lo, hi = _box(3)
    smp = InformedSampler(s, g, lo, hi)
    c = smp.c_min * (1.0 + rel)
    X = np.array([smp.sample(_rng(k), c, "direct") for k in range(50)])
    t = (X - s) @ (g - s) / smp.c_min ** 2
    assert np.allclose(X, s + t[:, None] * (g - s), atol=1e-4)


def test_cost_threshold() -> None:
    """The band is half the membership tolerance, 5e-13: just inside is accepted, just outside raises."""
    assert COST_RTOL_BELOW == RTOL / 2 == 5e-13
    s, g, lo, hi = _box(2)
    smp = InformedSampler(s, g, lo, hi)
    inside, outside = smp.c_min * (1 - 4e-13), smp.c_min * (1 - 6e-13)
    assert smp.resolve(inside, "direct") == "direct"
    smp.sample(_rng(0), inside, "direct")
    with pytest.raises(ValueError, match="below c_min"):
        smp.resolve(outside, "direct")


@pytest.mark.parametrize("d", [2, 3, 4])
def test_round_off_band_samples_pass_membership(d: int) -> None:
    """At the lowest accepted cost every direct sample passes in_informed_set with that cost."""
    s, g, lo, hi = _box(d)
    smp = InformedSampler(s, g, lo, hi)
    c = smp.c_min * (1.0 - COST_RTOL_BELOW)
    X = smp.sample_ellipse(_rng(200 + d), c, 70_000)
    assert np.all(smp.in_informed_set(X, c))
    assert all(smp.in_informed_set(smp.sample(_rng(300 + k), c, "direct"), c)[0] for k in range(20))


def test_uniform_mode_ignores_cost() -> None:
    """Mode uniform never looks at the cost (only NaN raises)."""
    s, g, lo, hi = _box(2)
    smp = InformedSampler(s, g, lo, hi)
    assert smp.resolve(0.5 * smp.c_min, "uniform") == "uniform"
    with pytest.raises(ValueError):
        smp.resolve(math.nan, "uniform")


@pytest.mark.parametrize("which", ["start", "goal"])
def test_endpoint_outside_map_raises(which: str) -> None:
    s, g, lo, hi = _box(2)
    pts = {"start": s, "goal": g}
    pts[which] = np.array([200.0, 50.0])
    with pytest.raises(ValueError, match="outside the map"):
        InformedSampler(pts["start"], pts["goal"], lo, hi)


def test_endpoint_on_boundary_is_accepted() -> None:
    """The map is a closed box, as in Problem."""
    smp = InformedSampler(np.array([0.0, 0.0]), np.array([100.0, 100.0]), np.zeros(2), np.full(2, 100.0))
    assert smp.in_informed_set(smp.sample(_rng(1), 1.1 * smp.c_min), 1.1 * smp.c_min)[0]


@pytest.mark.parametrize("start,goal", [(5.0, 1.0), (1.0, 5.0)])
def test_rotation_one_dimension(start: float, goal: float) -> None:
    C = rotation_to_world(np.array([start]), np.array([goal]))
    assert C.shape == (1, 1) and C[0, 0] == np.sign(goal - start)


@pytest.mark.parametrize("d", [2, 3, 4])
def test_direct_radial_law(d: int) -> None:
    """Joint uniformity: mapped back to the unit ball, |u|^d ~ U(0, 1).

    Per-coordinate KS tests miss radial distortions; a 3% distortion u -> u |u|^0.03 passes them
    but fails this test.
    """
    s, g, lo, hi = _box(d)
    smp = InformedSampler(s, g, lo, hi)
    c = 1.3 * smp.c_min
    a, b = smp.radii(c)
    X = smp.sample_ellipse(_rng(100 + d), c, 100_000)
    u = ((X - smp.centre) @ smp.C) / np.array([a] + [b] * (d - 1))
    r = np.linalg.norm(u, axis=1)
    assert np.all(r <= 1.0 + 1e-12)
    assert stats.kstest(r ** d, "uniform").pvalue > 1e-3

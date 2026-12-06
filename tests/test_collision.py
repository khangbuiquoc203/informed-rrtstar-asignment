"""Tests for sbp.env.collision.CollisionChecker (Prop. 6-9 of reports/core_env/theory.md)."""

from __future__ import annotations

import math

import numpy as np
import pytest

from sbp.core.types import Box, Problem
from sbp.env import collision
from sbp.env.collision import CollisionChecker, edge_lengths


def make_problem(dim: int = 2, obstacles: list[Box] | None = None, hi: float = 10.0) -> Problem:
    return Problem(name="t", dim=dim, lo=[0.0] * dim, hi=[hi] * dim, start=[0.0] * dim,
                   goal=[hi] * dim, goal_radius=1.0, obstacles=obstacles or [], seed=0)


def random_problem(dim: int, rng: np.random.Generator, m: int = 25) -> Problem:
    lo = rng.uniform(0.0, 90.0, size=(m, dim))
    boxes = [Box(l, l + rng.uniform(5.0, 20.0, size=dim)) for l in lo]
    return make_problem(dim, boxes, hi=100.0)


def segment_box_interval(a, b, lo, hi) -> tuple[float, float] | None:
    """Exact parameter interval {t in [0, 1] : a + t (b - a) in [lo, hi]} (slab method)."""
    t0, t1 = 0.0, 1.0
    for al, bl, l, h in zip(a, b, lo, hi):
        dl = bl - al
        if dl == 0.0:
            if al < l or al > h:
                return None
            continue
        u, v = sorted(((l - al) / dl, (h - al) / dl))
        t0, t1 = max(t0, u), min(t1, v)
        if t0 > t1:
            return None
    return t0, t1


def max_depth(a, b, lo, hi, t0: float, t1: float) -> float:
    """Exact max over t in [t0, t1] of min_l min(x_l - lo_l, hi_l - x_l), x = a + t (b - a):
    a concave piecewise-affine function, maximal at t0, t1 or where two pieces cross."""
    c = np.concatenate([a - lo, hi - a])
    g = np.concatenate([b - a, a - b])
    cand = [t0, t1] + [(c[j] - c[i]) / (g[i] - g[j]) for i in range(len(c))
                       for j in range(i + 1, len(c)) if g[i] != g[j]]
    return max(float(np.min(c + g * t)) for t in cand if t0 <= t <= t1)


ONE_BOX = [Box([4.0, 4.0], [6.0, 6.0])]


# --------------------------------------------------------------------------- states (Prop. 6)
@pytest.mark.parametrize("x", [(5.0, 5.0), (4.0, 5.0), (6.0, 5.5), (5.0, 4.0), (4.0, 4.0), (6.0, 6.0)])
def test_state_inside_face_corner_invalid(x):
    assert not CollisionChecker(make_problem(2, ONE_BOX), 0.5).is_state_valid(np.array(x))


def test_state_corner_invalid_in_3d():
    cc = CollisionChecker(make_problem(3, [Box([1.0, 2.0, 3.0], [4.0, 5.0, 6.0])]), 0.5)
    assert not cc.is_state_valid(np.array([4.0, 5.0, 6.0]))
    assert not cc.is_state_valid(np.array([1.0, 3.0, 3.0]))          # on an edge


@pytest.mark.parametrize("x", [(4.0 - 1e-9, 5.0), (6.0 + 1e-9, 5.0), (5.0, 3.999999999)])
def test_state_just_outside_valid(x):
    assert CollisionChecker(make_problem(2, ONE_BOX), 0.5).is_state_valid(np.array(x))


def test_state_bounds():
    cc = CollisionChecker(make_problem(2, ONE_BOX), 0.5)
    assert cc.is_state_valid(np.array([0.0, 0.0])) and cc.is_state_valid(np.array([10.0, 10.0]))
    assert not cc.is_state_valid(np.array([-1e-9, 5.0]))
    assert not cc.is_state_valid(np.array([5.0, 10.0 + 1e-9]))


def test_state_no_obstacles_and_counts_one_per_call():
    cc = CollisionChecker(make_problem(4), 0.5)
    for i in range(7):
        assert cc.is_state_valid(np.full(4, 3.0))
        assert cc.n_state_checks == i + 1
    assert cc.n_motion_checks == 0


# --------------------------------------------------------------------------- motions
C1_WALLS = [Box([48.0, 0.0], [52.0, 48.0]), Box([48.0, 52.0], [52.0, 100.0])]


def test_motion_through_gap_valid_into_wall_invalid():
    cc = CollisionChecker(make_problem(2, C1_WALLS, hi=100.0), 0.5)
    assert cc.is_motion_valid(np.array([40.0, 50.0]), np.array([60.0, 50.0]))
    assert not cc.is_motion_valid(np.array([40.0, 30.0]), np.array([60.0, 30.0]))
    assert not cc.is_motion_valid(np.array([40.0, 50.0]), np.array([49.0, 48.0]))


def test_motion_endpoint_on_box_face_is_rejected():
    """Lemma 1: 0.2 + (0.9 - 0.2) = 0.8999999999999999 misses the face x = 0.9;
    (1 - t) a + t b hits it exactly."""
    a, b = np.array([0.2, 0.5]), np.array([0.9, 0.5])
    assert (a + (b - a) * 1.0)[0] < 0.9                               # the naive form misses
    cc = CollisionChecker(make_problem(2, [Box([0.9, 0.4], [1.0, 0.6])], hi=1.0), 1.0)
    assert cc.n_points(a, b) == 1
    assert not cc.is_motion_valid(a, b)


def test_motion_corner_on_check_point_rejected_between_points_missed():
    """Prop. 8: the segment x + y = 10 meets the box [5, 6]^2 only at the corner (5, 5),
    a chord of length 0. It is caught when (5, 5) is a check point (k even) and missed
    otherwise; the miss penetrates by 0 <= delta / 2."""
    box = [Box([5.0, 5.0], [6.0, 6.0])]
    a, b = np.array([4.0, 6.0]), np.array([6.0, 4.0])
    cc = CollisionChecker(make_problem(2, box), 1.5)
    assert cc.n_points(a, b) == 2 and not cc.is_motion_valid(a, b)
    cc = CollisionChecker(make_problem(2, box), 1.0)
    assert cc.n_points(a, b) == 3 and cc.is_motion_valid(a, b)


def test_motion_never_checks_start():
    cc = CollisionChecker(make_problem(2, ONE_BOX), 0.5)
    assert cc.is_motion_valid(np.array([5.0, 5.0]), np.array([5.0, 9.0])) is False
    cc = CollisionChecker(make_problem(2, ONE_BOX), 0.5)
    assert cc.is_motion_valid(np.array([6.0, 5.0]), np.array([9.0, 5.0]))   # a on face, not checked


# --------------------------------------------------------------------------- counting (Prop. 9)
def test_count_valid_motion_is_ceil_length_over_delta():
    cc = CollisionChecker(make_problem(2), 0.5)
    assert cc.is_motion_valid(np.array([1.0, 1.0]), np.array([4.3, 1.0]))
    assert cc.n_state_checks == math.ceil(3.3 / 0.5) == 7
    assert cc.n_motion_checks == 1


def test_count_exact_multiple_has_no_extra_point():
    cc = CollisionChecker(make_problem(2), 0.5)
    assert cc.is_motion_valid(np.array([1.0, 1.0]), np.array([3.0, 1.0]))
    assert cc.n_state_checks == 4


def test_count_first_collision_at_j():
    # points at x = 1, 2, ..., 10; the box [3.5, 4.5] contains x = 4 only -> j = 4
    cc = CollisionChecker(make_problem(2, [Box([3.5, 0.0], [4.5, 10.0])]), 1.0)
    assert not cc.is_motion_valid(np.array([0.0, 5.0]), np.array([10.0, 5.0]))
    assert cc.n_state_checks == 4 and cc.n_motion_checks == 1


def test_count_zero_length_motion_checks_one_point():
    cc = CollisionChecker(make_problem(2, ONE_BOX), 0.5)
    assert cc.is_motion_valid(np.array([1.0, 1.0]), np.array([1.0, 1.0]))
    assert (cc.n_state_checks, cc.n_motion_checks) == (1, 1)
    assert not cc.is_motion_valid(np.array([5.0, 5.0]), np.array([5.0, 5.0]))


def test_count_matches_sequential_loop_on_random_motions():
    rng = np.random.default_rng(1)
    p = random_problem(3, rng)
    cc, ref = CollisionChecker(p, 1.0), CollisionChecker(p, 1.0)
    for _ in range(300):
        a, b = rng.uniform(0, 100, 3), rng.uniform(0, 100, 3)
        k = cc.n_points(a, b)
        expected = True
        for i in range(1, k + 1):
            t = i / k
            if not ref.is_state_valid((1.0 - t) * a + t * b):
                expected = False
                break
        assert cc.is_motion_valid(a, b) == expected
        assert cc.n_state_checks == ref.n_state_checks


def test_long_motion_spans_several_chunks():
    cc = CollisionChecker(make_problem(2, [Box([9.0, 0.0], [9.5, 10.0])]), 1e-3)
    assert not cc.is_motion_valid(np.array([0.0, 5.0]), np.array([10.0, 5.0]))
    assert cc.n_state_checks == 9000                                   # x = 9.000 is point 9000
    cc.reset_counters()
    assert cc.is_motion_valid(np.array([0.0, 5.0]), np.array([8.0, 5.0]))
    assert cc.n_state_checks == 8000


def test_zero_thickness_wall_is_crossed_when_points_straddle_it():
    """Corollary 2(i) needs delta <= w: a box with lo = hi (w = 0) is missed whenever no
    check point lands exactly on it."""
    cc = CollisionChecker(make_problem(2, [Box([5.0, 0.0], [5.0, 10.0])]), 1.0)
    a, b = np.array([4.3, 5.0]), np.array([5.8, 5.0])                  # k = 2: x = 5.05, 5.8
    assert cc.n_points(a, b) == 2 and cc.is_motion_valid(a, b)
    assert not cc.is_motion_valid(np.array([4.0, 5.0]), np.array([6.0, 5.0]))   # x = 5 is a point


# --------------------------------------------------------------------------- lengths
def test_edge_lengths_same_bits_for_one_and_many_rows():
    """Prop. 9(b) needs k identical in the single and batch calls; lengths near a multiple
    of delta are where a one-ulp difference would change k."""
    rng = np.random.default_rng(11)
    for dim in (2, 3, 4):
        u = rng.normal(size=(3000, dim))
        u /= np.linalg.norm(u, axis=1, keepdims=True)
        D = u * (rng.integers(1, 60, size=(3000, 1)) * 0.5)
        many = edge_lengths(D)
        assert all(edge_lengths(D[i]) == many[i] for i in range(len(D)))
        cc = CollisionChecker(make_problem(dim, hi=1000.0), 0.5)
        A = rng.uniform(100, 500, size=(3000, dim))                  # b = a + D stays in bounds
        ks = np.array([cc.n_points(a, a + dl) for a, dl in zip(A, D)])
        assert cc.is_motion_valid_batch(A, A + D).all()                # empty space: count = sum k
        assert cc.n_state_checks == ks.sum()


# --------------------------------------------------------------------------- batch
@pytest.mark.parametrize("dim", [2, 3, 4])
def test_batch_equals_sequential(dim):
    rng = np.random.default_rng(dim)
    p = random_problem(dim, rng)
    A, B = rng.uniform(0, 100, (500, dim)), rng.uniform(0, 100, (500, dim))
    B[:20] = A[:20]                                                    # zero-length motions
    seq, bat = CollisionChecker(p, 1.0), CollisionChecker(p, 1.0)
    expected = np.array([seq.is_motion_valid(a, b) for a, b in zip(A, B)])
    got = bat.is_motion_valid_batch(A, B)
    assert got.dtype == bool and np.array_equal(got, expected)
    assert 0 < expected.sum() < len(expected)                          # both outcomes occur
    assert (bat.n_state_checks, bat.n_motion_checks) == (seq.n_state_checks, seq.n_motion_checks)


def test_batch_groups_and_huge_pair_equal_sequential(monkeypatch):
    """With a tiny group size the batch splits into many groups and sends pairs with more
    points than a group through the single-motion path; results and counters stay equal."""
    monkeypatch.setattr(collision, "BATCH_POINTS", 40)
    monkeypatch.setattr(collision, "CHUNK", 7)
    rng = np.random.default_rng(3)
    p = random_problem(3, rng)
    A, B = rng.uniform(0, 100, (300, 3)), rng.uniform(0, 100, (300, 3))
    seq, bat = CollisionChecker(p, 1.0), CollisionChecker(p, 1.0)
    expected = np.array([seq.is_motion_valid(a, b) for a, b in zip(A, B)])
    k = np.array([seq.n_points(a, b) for a, b in zip(A, B)])
    assert (k > 40).any() and (k <= 40).any()                          # both paths are used
    assert np.array_equal(bat.is_motion_valid_batch(A, B), expected)
    assert (bat.n_state_checks, bat.n_motion_checks) == (seq.n_state_checks, seq.n_motion_checks)


def test_batch_endpoint_on_box_face_is_rejected():
    """Lemma 1 in the batch path: the last point of every pair is exactly B[r]."""
    cc = CollisionChecker(make_problem(2, [Box([0.9, 0.4], [1.0, 0.6])], hi=1.0), 1.0)
    A = np.array([[0.2, 0.5], [0.2, 0.1]])
    B = np.array([[0.9, 0.5], [0.9, 0.1]])                             # first ends on the face
    assert np.array_equal(cc.is_motion_valid_batch(A, B), [False, True])


def test_batch_groups_never_exceed_group_size(monkeypatch):
    sizes = []
    real = CollisionChecker._first_invalid_group

    def spy(self, A, B, k):
        sizes.append(int(k.sum()))
        return real(self, A, B, k)

    monkeypatch.setattr(collision, "BATCH_POINTS", 40)
    monkeypatch.setattr(CollisionChecker, "_first_invalid_group", spy)
    rng = np.random.default_rng(4)
    cc = CollisionChecker(random_problem(2, rng), 1.0)
    A, B = rng.uniform(0, 100, (200, 2)), rng.uniform(0, 100, (200, 2)) * 0.2 + 40
    cc.is_motion_valid_batch(A, B)
    assert sizes and max(sizes) <= 40
    assert sum(sizes) + sum(k for k in (cc.n_points(a, b) for a, b in zip(A, B)) if k > 40)         == sum(cc.n_points(a, b) for a, b in zip(A, B))                # every pair handled once


def test_batch_empty_and_bad_shapes():
    cc = CollisionChecker(make_problem(2, ONE_BOX), 0.5)
    out = cc.is_motion_valid_batch(np.empty((0, 2)), np.empty((0, 2)))
    assert out.shape == (0,) and (cc.n_state_checks, cc.n_motion_checks) == (0, 0)
    with pytest.raises(ValueError):
        cc.is_motion_valid_batch(np.zeros((3, 2)), np.zeros((4, 2)))
    with pytest.raises(ValueError):
        cc.is_motion_valid_batch(np.zeros((3, 3)), np.zeros((3, 3)))
    with pytest.raises(ValueError):
        cc.is_motion_valid_batch(np.full((1, 2), np.nan), np.zeros((1, 2)))


# --------------------------------------------------------------------------- input checks
@pytest.mark.parametrize("delta", [0.0, -1.0, math.inf, math.nan])
def test_bad_delta(delta):
    with pytest.raises(ValueError):
        CollisionChecker(make_problem(), delta)


@pytest.mark.parametrize("x", [np.zeros(3), np.array([1.0, np.nan]), np.zeros((1, 2)), np.array([np.inf, 1.0])])
def test_bad_state(x):
    cc = CollisionChecker(make_problem(), 0.5)
    with pytest.raises(ValueError):
        cc.is_state_valid(x)
    with pytest.raises(ValueError):
        cc.is_motion_valid(np.ones(2), x)
    assert cc.n_state_checks == 0 and cc.n_motion_checks == 0


def test_bad_state_message_names_the_real_problem():
    cc = CollisionChecker(make_problem(), 0.5)
    with pytest.raises(ValueError, match="must be finite"):
        cc.n_points(np.zeros(2), [np.nan, 1.0])
    with pytest.raises(ValueError, match="must be finite"):
        cc.is_state_valid([np.nan, 5.0])
    with pytest.raises(ValueError, match="must have shape"):
        cc.is_state_valid([1.0, 2.0, 3.0])


@pytest.mark.parametrize("delta", [1e-300, 1e-17])
def test_point_count_overflow_is_refused(delta):  # the int64 cast would give a negative k
    cc = CollisionChecker(make_problem(), delta)
    a, b = np.zeros(2), np.full(2, 10.0)
    for call in (lambda: cc.n_points(a, b), lambda: cc.is_motion_valid(a, b),
                 lambda: cc.is_motion_valid_batch(a[None], b[None])):
        with pytest.raises(ValueError, match="more than"):
            call()
    assert cc.n_state_checks == 0 and cc.n_motion_checks == 0


def test_point_count_limit_is_exact():  # k = MAX_POINTS is accepted, one more is refused
    m = collision.MAX_POINTS                   # every index up to m is an exact float, m + 1 is not
    assert float(m - 1) != float(m) and float(m + 1) == float(m)
    cc = CollisionChecker(make_problem(), 1.0)
    assert int(cc._n_points(np.array([float(collision.MAX_POINTS)]))[0]) == collision.MAX_POINTS
    with pytest.raises(ValueError):
        cc._n_points(np.array([float(collision.MAX_POINTS) * 2.0]))
    with pytest.raises(ValueError):
        cc._n_points(np.array([np.inf]))


def test_reset_counters():
    cc = CollisionChecker(make_problem(2, ONE_BOX), 0.5)
    cc.is_state_valid(np.ones(2))
    cc.is_motion_valid(np.ones(2), np.full(2, 3.0))
    cc.reset_counters()
    assert (cc.n_state_checks, cc.n_motion_checks) == (0, 0)


# --------------------------------------------------------------------------- Prop. 7 and 8
def test_no_false_rejection_chord_and_penetration_bounds():
    rng = np.random.default_rng(7)
    p = random_problem(2, rng, m=15)
    LO, HI = p.obstacle_arrays()
    delta = 2.0
    cc = CollisionChecker(p, delta)
    for _ in range(2000):
        a = rng.uniform(0, 100, 2)
        if not cc.is_state_valid(a):
            continue
        b = a + rng.uniform(-15, 15, 2)
        if np.any(b < 0) or np.any(b > 100):
            continue
        s = np.linalg.norm(b - a) / cc.n_points(a, b)
        hits = [iv for lo, hi in zip(LO, HI) if (iv := segment_box_interval(a, b, lo, hi))]
        accepted = cc.is_motion_valid(a, b)
        if not hits:
            assert accepted                                            # Prop. 7
        elif accepted:
            L = np.linalg.norm(b - a)
            for (t0, t1), lo, hi in [(iv, lo, hi) for lo, hi in zip(LO, HI)
                                     if (iv := segment_box_interval(a, b, lo, hi))]:
                chord = (t1 - t0) * L
                depth = max_depth(a, b, lo, hi, t0, t1)
                assert chord < s + 1e-9                                # Prop. 8 (a)
                assert depth <= chord / 2 + 1e-9                       # Prop. 8 (c)
                assert depth <= s / 2 + 1e-9                           # Prop. 8 (b)

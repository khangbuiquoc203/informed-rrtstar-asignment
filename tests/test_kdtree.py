"""Tests for sbp.ds.kdtree: KDTree and BruteForceNN share one API and one set of answers."""

import math

import numpy as np
import pytest

from sbp.config import SEED
from sbp.ds.kdtree import BruteForceNN, KDTree

CLASSES = [KDTree, BruteForceNN]


def _make(cls, dim, **kw):
    return cls(dim, **kw) if cls is KDTree else cls(dim)


def _fill(cls, P, **kw):
    s = _make(cls, P.shape[1], **kw)
    for x in P:
        s.insert(x)
    return s


def _dists(P, q):
    return np.sqrt(((P - q) ** 2).sum(axis=1))


@pytest.mark.parametrize("cls", CLASSES)
@pytest.mark.parametrize("d", [2, 4])
def test_matches_bruteforce(cls, d):
    rng = np.random.default_rng(SEED + d)
    P = rng.random((10_000, d))
    Q = rng.random((200, d))
    s = _fill(cls, P)
    # radius giving about 10 neighbours on average
    vol = math.pi ** (d / 2) / math.gamma(d / 2 + 1)
    r = (10 / (len(P) * vol)) ** (1 / d)
    for q in Q:
        D = _dists(P, q)
        i, dist = s.nearest(q)
        assert abs(dist - D.min()) <= 1e-12 and abs(D[i] - dist) <= 1e-12
        knn = s.k_nearest(q, 10)
        got = np.array([t[1] for t in knn])
        assert np.all(np.diff(got) >= 0)
        assert np.allclose(got, np.sort(D)[:10], atol=1e-12, rtol=0)
        assert all(abs(D[j] - dj) <= 1e-12 for j, dj in knn)
        assert set(s.radius(q, r)) == set(np.flatnonzero(D <= r).tolist())


@pytest.mark.parametrize("cls", CLASSES)
def test_interleaved_insert_query(cls):
    rng = np.random.default_rng(SEED)
    P = rng.random((500, 3))
    s = _make(cls, 3, leaf_size=4)
    for n, x in enumerate(P, start=1):
        s.insert(x)
        q = rng.random(3)
        D = _dists(P[:n], q)
        assert abs(s.nearest(q)[1] - D.min()) <= 1e-12
        k = min(5, n)
        assert np.allclose([t[1] for t in s.k_nearest(q, 5)], np.sort(D)[:k], atol=1e-12, rtol=0)
        assert set(s.radius(q, 0.2)) == set(np.flatnonzero(D <= 0.2).tolist())


@pytest.mark.parametrize("cls", CLASSES)
def test_insert_returns_insertion_index(cls):
    s = _make(cls, 2)
    assert [s.insert(np.array([float(i), 0.0])) for i in range(50)] == list(range(50))
    assert len(s) == 50
    assert np.array_equal(s.points, np.column_stack([np.arange(50.0), np.zeros(50)]))


@pytest.mark.parametrize("cls", CLASSES)
def test_points_readonly_copy(cls):
    s = _make(cls, 2)
    x = np.array([1.0, 2.0])
    s.insert(x)
    x[0] = 99.0
    assert s.points[0, 0] == 1.0
    with pytest.raises(ValueError):
        s.points[0, 0] = 5.0


def test_duplicates_do_not_degenerate():
    t = _fill(KDTree, np.tile([3.0, 4.0], (100, 1)), leaf_size=4)
    assert t._depth() <= 1
    assert t.nearest(np.array([3.0, 4.0]))[1] == 0.0
    assert sorted(t.radius(np.array([3.0, 4.0]), 0.0)) == list(range(100))
    rng = np.random.default_rng(SEED)
    P = np.column_stack([np.full(100, 7.0), rng.random(100)])
    t = _fill(KDTree, P, leaf_size=4)
    # random insertion order: depth is O(log n), not the chain of ~100/4 a stuck split gives
    assert t._depth() <= 2 * math.ceil(math.log2(100 / 4)) + 2
    for q in rng.random((20, 2)) * 10:
        assert abs(t.nearest(q)[1] - _dists(P, q).min()) <= 1e-12


def test_median_equals_max():
    # x values [0, 1, 1, 1]: the (lower) median equals the maximum, so "x <= median" would put
    # every point on one side; the split must cut below the maximum instead.
    t = _fill(KDTree, np.array([[0.0, 0.0], [1.0, 0.0], [1.0, 0.0], [1.0, 0.0]]), leaf_size=3)
    left, right = t._children(0)
    assert sorted(left) == [0] and sorted(right) == [1, 2, 3]
    assert t.nearest(np.array([1.0, 0.0]))[1] == 0.0
    assert t.nearest(np.array([0.0, 0.0])) == (0, 0.0)


@pytest.mark.parametrize("cls", CLASSES)
def test_edge_semantics(cls):
    s = _make(cls, 2)
    q = np.array([0.5, 0.5])
    with pytest.raises(ValueError):
        s.nearest(q)
    with pytest.raises(ValueError):
        s.k_nearest(q, 1)
    assert s.radius(q, 1.0) == []
    for x in ([0.5, 0.5], [0.5, 0.5], [0.9, 0.9]):
        s.insert(np.array(x))
    for k in (0, -1, 1.5, True):
        with pytest.raises(ValueError):
            s.k_nearest(q, k)
    assert len(s.k_nearest(q, 10)) == 3
    for r in (-1.0, float("nan"), float("inf")):
        with pytest.raises(ValueError):
            s.radius(q, r)
    assert sorted(s.radius(q, 0.0)) == [0, 1]
    for bad in ([1.0], [1.0, 2.0, 3.0], [float("nan"), 0.0], [float("inf"), 0.0]):
        with pytest.raises(ValueError):
            s.insert(np.array(bad))
        with pytest.raises(ValueError):
            s.nearest(np.array(bad))
    for dim in (0, True, 2.0):
        with pytest.raises(ValueError):
            cls(dim)
    if cls is KDTree:
        for leaf in (0, True, 2.0):
            with pytest.raises(ValueError):
                KDTree(2, leaf_size=leaf)


def test_sorted_insertion_still_correct():
    rng = np.random.default_rng(SEED)
    P = rng.random((2000, 2))
    P = P[np.argsort(P[:, 0])]
    t = _fill(KDTree, P, leaf_size=8)
    assert t._depth() < 2000 / 8
    for q in rng.random((50, 2)):
        assert abs(t.nearest(q)[1] - _dists(P, q).min()) <= 1e-12


@pytest.mark.parametrize("leaf_size", [1, 2, 4, 7, 32])
def test_sorted_insertion_depth_exact_in_1d(leaf_size):
    # Theory, Proposition 3(a): sorted distinct points in d = 1 give depth
    # floor((n - L - 1) / (floor(L/2) + 1)) + 1 for n > L, so no O(log n) worst-case bound.
    L = leaf_size
    t = KDTree(1, leaf_size=L)
    for n in range(1, 400):
        t.insert(np.array([float(n)]))
        expected = (n - L - 1) // (L // 2 + 1) + 1 if n > L else 0
        assert t._depth() == expected, (n, t._depth(), expected)

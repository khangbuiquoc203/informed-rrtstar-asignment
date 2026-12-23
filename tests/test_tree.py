"""Tree of the incremental planners: cost invariant, no cycle, children mirror parents."""

import math

import numpy as np
import pytest

from sbp.planners.tree import Tree, distance


def _chain(n=5):
    """Root at 0 and a chain 0 -> 1 -> ... -> n-1 along x, unit edges."""
    t = Tree(np.zeros(2))
    for i in range(1, n):
        t.add(np.array([float(i), 0.0]), i - 1)
    return t


def test_add_grows_past_capacity_and_keeps_costs():
    t = Tree(np.zeros(3), capacity=2)
    rng = np.random.default_rng(0)
    for _ in range(300):
        p = int(rng.integers(len(t)))
        t.add(rng.uniform(-1, 1, 3), p)
    assert len(t) == 301 and t.points.shape == (301, 3)
    assert t.check_invariants() == []
    for i in rng.integers(1, 301, 20):
        idx = t.path_indices(int(i))
        length = sum(distance(t.points[a], t.points[b]) for a, b in zip(idx, idx[1:]))
        assert math.isclose(t.cost[i], length, rel_tol=1e-12)


def test_views_are_read_only():
    t = _chain()
    for v in (t.points, t.cost, t.parent, t.edge):
        with pytest.raises(ValueError):
            v[0] = 1


def test_set_parent_propagates_to_whole_subtree():
    t = _chain(6)                       # costs 0..5
    t.add(np.array([0.0, 1.0]), 0)      # vertex 6 at (0, 1), cost 1
    t.add(np.array([3.0, 2.0]), 3)      # vertex 7 below 3
    t.set_parent(2, 6)                  # 2 = (2, 0) now hangs from (0, 1)
    assert t.parent[2] == 6 and 2 in t.children[6] and 2 not in t.children[1]
    c2 = 1.0 + math.sqrt(5.0)
    assert t.cost[2] == 1.0 + distance(t.points[6], t.points[2])
    assert math.isclose(t.cost[2], c2)
    for v, extra in ((3, 1.0), (4, 2.0), (5, 3.0)):
        assert math.isclose(t.cost[v], c2 + extra)
    assert t.cost[7] == t.cost[3] + 2.0
    assert t.cost[1] == 1.0             # outside the subtree: unchanged
    assert t.check_invariants() == []


def test_propagate_cost_counts_subtree():
    t = _chain(6)
    assert t.propagate_cost(2) == 4     # 2, 3, 4, 5


def test_cycle_is_refused_when_checked():
    t = _chain(5)
    with pytest.raises(ValueError, match="cycle"):
        t.set_parent(1, 3, check=True)
    with pytest.raises(ValueError):
        t.set_parent(0, 1)
    assert t.check_invariants() == []


def test_check_invariants_detects_faults():
    t = _chain(4)
    t._cost[2] += 1e-9                                  # T1 (exact equality)
    assert any(s.startswith("T1") for s in t.check_invariants())
    t = _chain(4)
    t._edge[3] = 2.0
    t._cost[3] = t._cost[2] + 2.0
    assert any(s.startswith("T2") for s in t.check_invariants())
    t = _chain(4)
    t._parent[1] = 3                                    # 1 -> 3 -> 2 -> 1: cycle
    assert any(s.startswith("T3") for s in t.check_invariants())
    t = _chain(4)
    t.children[0].append(3)
    assert any(s.startswith("T4") for s in t.check_invariants())


def test_path_to_and_depth():
    t = _chain(4)
    t.add(np.array([1.0, 1.0]), 1)
    assert t.path_indices(4) == [0, 1, 4]
    assert np.array_equal(t.path_to(4), np.array([[0.0, 0.0], [1.0, 0.0], [1.0, 1.0]]))
    assert t.depth(3) == 3 and t.depth(0) == 0
    with pytest.raises(IndexError):
        t.path_to(9)


def test_random_rewiring_keeps_invariants():
    """Rewire like RRT*: move a vertex only to a strictly cheaper parent outside its subtree."""
    rng = np.random.default_rng(1)
    t = Tree(np.zeros(2))
    for _ in range(400):
        x = rng.uniform(0, 10, 2)
        t.add(x, int(np.argmin(np.linalg.norm(t.points - x, axis=1))))
        i = int(rng.integers(1, len(t)))
        j = int(rng.integers(len(t)))
        d = distance(t.points[j], t.points[i])
        if t.cost[j] + d < t.cost[i]:
            assert not t.in_subtree(j, i)               # cheaper parent is never a descendant
            t.set_parent(i, j, d, check=True)
    assert t.check_invariants() == []

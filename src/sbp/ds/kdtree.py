"""Nearest-neighbour structures for incremental planners: a kd-tree and a brute-force baseline.

Both classes have the same API:

- ``insert(x) -> int``: add a point; its index is the insertion order (0, 1, 2, ...).
- ``nearest(q) -> (i, dist)``, ``k_nearest(q, k) -> [(i, dist), ...]`` sorted by distance,
  ``radius(q, r) -> [i, ...]`` (all points with distance <= r, order not specified).
- ``len(s)`` and ``s.points`` (read-only (n, d) view, rows in insertion order).

Edge semantics (identical in both classes): an empty structure raises ``ValueError`` for
``nearest`` / ``k_nearest`` and returns ``[]`` for ``radius``; ``k`` must be an integer >= 1
and ``k > n`` returns all n points; ``r`` must be finite and >= 0; points and queries must be
finite vectors of the right dimension. When two points are at exactly the same distance the
two structures may report different indices (ties have probability 0 for continuous samples,
so a planner's tree is the same with either structure almost surely, not bit for bit).

Written from scratch for this project (no code taken from other libraries); the course rules
forbid scipy.spatial / sklearn neighbours in the planners' core.
"""

from __future__ import annotations

import heapq
import math
from typing import Any

import numpy as np


def _check_int(v: Any, name: str) -> int:
    if isinstance(v, (bool, np.bool_)) or not isinstance(v, (int, np.integer)) or v < 1:
        raise ValueError(f"{name} must be an integer >= 1, got {v!r}")
    return int(v)


class _PointStore:
    """Growable (n, d) float array; index = insertion order. Shared by both structures."""

    def __init__(self, dim: Any) -> None:
        self.dim = _check_int(dim, "dim")
        self._buf = np.empty((16, self.dim), dtype=float)
        self._n = 0

    def __len__(self) -> int:
        return self._n

    @property
    def points(self) -> np.ndarray:
        """Read-only view of the inserted points, shape (n, d), in insertion order."""
        v = self._buf[: self._n]
        v.flags.writeable = False
        return v

    def _vec(self, x: Any, name: str) -> np.ndarray:
        a = np.asarray(x, dtype=float)
        if a.shape != (self.dim,):
            raise ValueError(f"{name} must have shape ({self.dim},), got {a.shape}")
        if not np.all(np.isfinite(a)):
            raise ValueError(f"{name} must be finite, got {a}")
        return a

    def _append(self, x: Any) -> int:
        a = self._vec(x, "x")
        if self._n == len(self._buf):                       # amortised O(1): double capacity
            self._buf = np.concatenate([self._buf, np.empty_like(self._buf)])
        self._buf[self._n] = a                              # stored as a copy
        self._n += 1
        return self._n - 1

    @staticmethod
    def _check_k(k: Any) -> int:
        return _check_int(k, "k")

    @staticmethod
    def _check_r(r: Any) -> float:
        if isinstance(r, (bool, np.bool_)) or not isinstance(r, (int, float, np.integer, np.floating)):
            raise ValueError(f"r must be a real number, got {r!r}")
        r = float(r)
        if not (math.isfinite(r) and r >= 0.0):
            raise ValueError(f"r must be finite and >= 0, got {r!r}")
        return r

    def _need_points(self) -> None:
        if self._n == 0:
            raise ValueError("the structure is empty")


class BruteForceNN(_PointStore):
    """Reference structure: every query scans all n points with one vectorised numpy pass.

    insert O(1) amortised; nearest / radius O(n·d); k_nearest O(n·d + k log k). In Python this
    is faster than a tree for small n because the scan runs in compiled numpy code (measured
    by the A1 ablation).
    """

    def insert(self, x: np.ndarray) -> int:
        """Add ``x`` (copied) and return its index."""
        return self._append(x)

    def _d2(self, q: np.ndarray) -> np.ndarray:
        diff = self._buf[: self._n] - q
        return (diff * diff).sum(axis=1)

    def nearest(self, q: np.ndarray) -> tuple[int, float]:
        """(index, distance) of the closest point. Raises ValueError if empty."""
        q = self._vec(q, "q")
        self._need_points()
        d2 = self._d2(q)
        i = int(np.argmin(d2))
        return i, math.sqrt(d2[i])

    def k_nearest(self, q: np.ndarray, k: int) -> list[tuple[int, float]]:
        """min(k, n) closest points as (index, distance), by increasing distance."""
        q = self._vec(q, "q")
        k = self._check_k(k)
        self._need_points()
        d2 = self._d2(q)
        k = min(k, self._n)
        part = np.argpartition(d2, k - 1)[:k] if k < self._n else np.arange(self._n)
        order = part[np.lexsort((part, d2[part]))]
        return [(int(i), math.sqrt(d2[i])) for i in order]

    def radius(self, q: np.ndarray, r: float) -> list[int]:
        """Indices of all points with distance <= r ([] if empty)."""
        q = self._vec(q, "q")
        r = self._check_r(r)
        if self._n == 0:
            return []
        return np.flatnonzero(self._d2(q) <= r * r).tolist()


class KDTree(_PointStore):
    """Incremental kd-tree with leaf buckets.

    Idea: internal nodes split space by one axis-aligned hyperplane ``x[dim] <= val`` (left) /
    ``> val`` (right); leaves keep up to ``leaf_size`` point indices, and distances inside a
    leaf are computed in one vectorised numpy pass. A leaf that overflows is split on the axis
    with the largest spread of its points, at their lower median.

    Invariants:
      (I1) every inserted index is in exactly one leaf;
      (I2) every point in the left subtree of a node has ``x[dim] <= val``, every point in the
           right subtree ``x[dim] > val``;
      (I3) a leaf holds more than ``leaf_size`` points only if all its points are identical
           (spread 0 on every axis), so duplicates never create a chain of empty splits.
    Safe split (keeps I3 and termination): no split when the spread is 0; if the lower median
    equals the maximum (many copies of the maximum), cut at the largest value below the
    maximum, so both sides are non-empty and every split strictly shrinks both children.

    Queries visit the child containing q first and skip the other child when its lower bound
    already exceeds the current answer: ``diff**2 >= best**2`` (nearest), ``>= k-th best**2``
    (k_nearest), ``diff**2 > r**2`` (radius), with ``diff = q[dim] - val``. The bound is valid by
    (I2): any point on the far side is at least ``|diff|`` away along ``dim``.

    Complexity (d fixed): with points inserted in random order (as a sampling planner does)
    the expected depth is O(log(n / leaf_size)) without rebalancing, so insert is O(log n)
    expected and nearest O(log n + leaf_size) expected; radius O(log n + m) for m results.
    Worst case (e.g. points inserted sorted along one axis) the depth grows like n/leaf_size
    and a query degrades to O(n). The pruning bound weakens as d grows (curse of
    dimensionality): in high d most leaves are visited and the tree is no better than a scan.
    """

    def __init__(self, dim: int, leaf_size: int = 32) -> None:
        super().__init__(dim)
        self.leaf_size = _check_int(leaf_size, "leaf_size")
        self._sdim: list[int] = [0]
        self._sval: list[float] = [0.0]
        self._left: list[int] = [-1]
        self._right: list[int] = [-1]
        self._bucket: list[list[int] | None] = [[]]

    # ---- construction ------------------------------------------------------------------
    def _new_leaf(self, idx: list[int]) -> int:
        self._sdim.append(0)
        self._sval.append(0.0)
        self._left.append(-1)
        self._right.append(-1)
        self._bucket.append(idx)
        return len(self._bucket) - 1

    def insert(self, x: np.ndarray) -> int:
        """Add ``x`` (copied) and return its index. O(depth) plus an occasional split."""
        i = self._append(x)
        a = self._buf[i]
        node = 0
        while self._bucket[node] is None:
            node = self._left[node] if a[self._sdim[node]] <= self._sval[node] else self._right[node]
        self._bucket[node].append(i)
        if len(self._bucket[node]) > self.leaf_size:
            self._split(node)
        return i

    def _split(self, node: int) -> None:
        idx = self._bucket[node]
        P = self._buf[idx]
        spread = P.max(axis=0) - P.min(axis=0)
        dim = int(np.argmax(spread))
        if spread[dim] == 0.0:                    # all points identical: keep one big leaf (I3)
            return
        vals = P[:, dim]
        s = np.sort(vals)
        val = s[(len(s) - 1) // 2]                 # lower median
        if val == s[-1]:                           # median == max: cut just below the max
            val = s[s < s[-1]][-1]
        go_left = vals <= val
        ia = np.asarray(idx)
        left = self._new_leaf(ia[go_left].tolist())
        right = self._new_leaf(ia[~go_left].tolist())
        self._sdim[node], self._sval[node] = dim, float(val)
        self._left[node], self._right[node] = left, right
        self._bucket[node] = None
        for child in (left, right):               # both children are strictly smaller
            if len(self._bucket[child]) > self.leaf_size:
                self._split(child)

    # ---- queries -----------------------------------------------------------------------
    def _leaf_d2(self, node: int, q: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        idx = np.asarray(self._bucket[node], dtype=np.intp)
        diff = self._buf[idx] - q
        return idx, (diff * diff).sum(axis=1)

    def _order(self, node: int, q: np.ndarray) -> tuple[int, int, float]:
        diff = q[self._sdim[node]] - self._sval[node]
        if diff <= 0.0:
            return self._left[node], self._right[node], diff
        return self._right[node], self._left[node], diff

    def nearest(self, q: np.ndarray) -> tuple[int, float]:
        """(index, distance) of the closest point. Raises ValueError if empty."""
        q = self._vec(q, "q")
        self._need_points()
        best_i, best = -1, math.inf
        stack = [(0, 0.0)]                         # (node, lower bound on squared distance)
        while stack:
            node, lb = stack.pop()
            if lb >= best:
                continue
            if self._bucket[node] is not None:
                if self._bucket[node]:
                    idx, d2 = self._leaf_d2(node, q)
                    j = int(np.argmin(d2))
                    if d2[j] < best:
                        best_i, best = int(idx[j]), float(d2[j])
                continue
            near, far, diff = self._order(node, q)
            stack.append((far, max(lb, diff * diff)))
            stack.append((near, lb))
        return best_i, math.sqrt(best)

    def k_nearest(self, q: np.ndarray, k: int) -> list[tuple[int, float]]:
        """min(k, n) closest points as (index, distance), by increasing distance."""
        q = self._vec(q, "q")
        k = self._check_k(k)
        self._need_points()
        heap: list[tuple[float, int]] = []         # max-heap of (-d2, -index), size <= k
        stack = [(0, 0.0)]
        while stack:
            node, lb = stack.pop()
            bound = -heap[0][0] if len(heap) == k else math.inf
            if lb >= bound:
                continue
            if self._bucket[node] is not None:
                if self._bucket[node]:
                    idx, d2 = self._leaf_d2(node, q)
                    for i, v in zip(idx.tolist(), d2.tolist()):
                        if len(heap) < k:
                            heapq.heappush(heap, (-v, -i))
                        elif v < -heap[0][0]:
                            heapq.heapreplace(heap, (-v, -i))
                continue
            near, far, diff = self._order(node, q)
            stack.append((far, max(lb, diff * diff)))
            stack.append((near, lb))
        out = sorted((-nv, -ni) for nv, ni in heap)
        return [(i, math.sqrt(v)) for v, i in out]

    def radius(self, q: np.ndarray, r: float) -> list[int]:
        """Indices of all points with distance <= r ([] if empty)."""
        q = self._vec(q, "q")
        r = self._check_r(r)
        if self._n == 0:
            return []
        r2, out, stack = r * r, [], [0]
        while stack:
            node = stack.pop()
            if self._bucket[node] is not None:
                if self._bucket[node]:
                    idx, d2 = self._leaf_d2(node, q)
                    out.extend(idx[d2 <= r2].tolist())
                continue
            near, far, diff = self._order(node, q)
            if diff * diff <= r2:                 # same squared test as the leaf filter
                stack.append(far)
            stack.append(near)
        return out

    # ---- inspection (tests, ablation) --------------------------------------------------
    def _depth(self) -> int:
        """Number of internal nodes on the longest root-to-leaf path (0 for a single leaf)."""
        best, stack = 0, [(0, 0)]
        while stack:
            node, d = stack.pop()
            if self._bucket[node] is None:
                stack.extend([(self._left[node], d + 1), (self._right[node], d + 1)])
            else:
                best = max(best, d)
        return best

    def _subtree(self, node: int) -> list[int]:
        out, stack = [], [node]
        while stack:
            n = stack.pop()
            if self._bucket[n] is None:
                stack.extend([self._left[n], self._right[n]])
            else:
                out.extend(self._bucket[n])
        return out

    def _children(self, node: int) -> tuple[list[int], list[int]]:
        """Point indices in the left and right subtree of an internal node."""
        return self._subtree(self._left[node]), self._subtree(self._right[node])

"""Search tree of the incremental planners (RRT*, Informed RRT*): growable arrays of vertices.

Vertex ``i`` (``i = 0`` is the root, the start state) is stored in parallel arrays:

    points[i]   its state, shape (d,)
    parent[i]   index of its parent (-1 for the root)
    edge[i]     length of the edge parent[i] -> i (0 for the root)
    cost[i]     cost-to-come: length of the tree path root -> i

and ``children[i]`` lists the vertices whose parent is ``i``. Arrays grow by doubling, so
``add`` is O(d) amortised. ``points``, ``cost`` and ``parent`` return read-only views of the
first ``n`` rows.

Invariants (checked by :meth:`Tree.check_invariants`, used by the unit tests)
  (T1) cost[0] = 0 and, for every i > 0, cost[i] == cost[parent[i]] + edge[i], computed with
       the same floating-point addition (exact equality, not a tolerance);
  (T2) edge[i] = |points[i] - points[parent[i]]| up to round-off (relative 1e-12: a planner
       may compute the lengths of many edges at once with numpy, whose summation order can
       differ from ``distance`` in the last bit);
  (T3) parent pointers form a tree rooted at 0: following them from any vertex reaches 0
       without repeating a vertex (no cycle), and parent[i] < n;
  (T4) j in children[i]  <=>  parent[j] == i, and children lists have no duplicates.

``set_parent`` keeps T1–T4: it moves ``i`` from its old parent's children to the new parent's,
stores the new edge length and calls ``propagate_cost(i)``, which rewrites the cost of every
vertex of the subtree of ``i`` in top-down order (a parent's cost is final before its children
read it), so T1 holds again for the whole subtree. A cycle can only appear if the new parent
lies in the subtree of ``i``; RRT* never asks for that (its new parent is strictly cheaper than
``i``, and every vertex of the subtree of ``i`` costs at least cost[i]), and ``check=True``
verifies it explicitly in O(depth).

Complexity: add O(d) amortised; set_parent O(deg(old parent) + |subtree(i)|); path_to O(depth·d);
check_invariants O(n·d). Memory O(n·d).

Written from scratch for this project.
"""

from __future__ import annotations

import math

import numpy as np


def distance(a: np.ndarray, b: np.ndarray) -> float:
    """Euclidean distance |b - a| (the edge cost of every planner of the project)."""
    diff = b - a
    return math.sqrt(float(np.dot(diff, diff)))


class Tree:
    """Rooted tree with cost-to-come; see the module docstring for the invariants."""

    def __init__(self, root: np.ndarray, capacity: int = 1024) -> None:
        root = np.asarray(root, dtype=float)
        if root.ndim != 1 or not np.all(np.isfinite(root)):
            raise ValueError(f"root must be a finite 1-D array, got {root!r}")
        self.dim = int(root.shape[0])
        cap = max(int(capacity), 1)
        self._points = np.empty((cap, self.dim), dtype=float)
        self._parent = np.empty(cap, dtype=np.int64)
        self._edge = np.empty(cap, dtype=float)
        self._cost = np.empty(cap, dtype=float)
        self.children: list[list[int]] = []
        self.n = 0
        self._append(root, -1, 0.0, 0.0)

    # ------------------------------------------------------------------ storage
    def __len__(self) -> int:
        return self.n

    def _grow(self) -> None:
        cap = 2 * len(self._parent)
        for name in ("_points", "_parent", "_edge", "_cost"):
            old = getattr(self, name)
            new = np.empty((cap,) + old.shape[1:], dtype=old.dtype)
            new[: self.n] = old[: self.n]
            setattr(self, name, new)

    def _append(self, x: np.ndarray, parent: int, edge: float, cost: float) -> int:
        if self.n == len(self._parent):
            self._grow()
        i = self.n
        self._points[i] = x
        self._parent[i] = parent
        self._edge[i] = edge
        self._cost[i] = cost
        self.children.append([])
        self.n += 1
        return i

    @property
    def points(self) -> np.ndarray:
        """Read-only view (n, d) of the vertices, in insertion order."""
        v = self._points[: self.n]
        v.flags.writeable = False
        return v

    @property
    def cost(self) -> np.ndarray:
        """Read-only view (n,) of the costs-to-come."""
        v = self._cost[: self.n]
        v.flags.writeable = False
        return v

    @property
    def parent(self) -> np.ndarray:
        """Read-only view (n,) of the parent indices (-1 for the root)."""
        v = self._parent[: self.n]
        v.flags.writeable = False
        return v

    @property
    def edge(self) -> np.ndarray:
        """Read-only view (n,) of the edge lengths parent -> vertex."""
        v = self._edge[: self.n]
        v.flags.writeable = False
        return v

    # ------------------------------------------------------------------ updates
    def add(self, x: np.ndarray, parent: int, edge: float | None = None) -> int:
        """Add vertex ``x`` as a child of ``parent``; return its index. O(d) amortised.

        ``edge`` is |x - points[parent]|; it is computed when not given (a planner that already
        has the distance passes it to avoid a second computation; T2 needs it to equal
        ``distance`` up to round-off).
        """
        if not 0 <= parent < self.n:
            raise IndexError(f"parent {parent} is not a vertex (n = {self.n})")
        x = np.asarray(x, dtype=float)
        if edge is None:
            edge = distance(self._points[parent], x)
        i = self._append(x, parent, float(edge), self._cost[parent] + float(edge))
        self.children[parent].append(i)
        return i

    def in_subtree(self, v: int, root: int) -> bool:
        """True iff ``v`` is ``root`` or a descendant of it (walk up from v: O(depth))."""
        while v != -1:
            if v == root:
                return True
            v = int(self._parent[v])
        return False

    def set_parent(self, i: int, new_parent: int, edge: float | None = None, *,
                   check: bool = False) -> int:
        """Make ``new_parent`` the parent of ``i`` and update the costs of the subtree of ``i``;
        returns |subtree(i)|, the number of costs rewritten.

        ``check=True`` raises ValueError if ``new_parent`` lies in the subtree of ``i`` (the
        move would create a cycle). O(deg(old parent) + |subtree(i)|), plus O(depth) if checked.
        """
        if i == 0:
            raise ValueError("the root has no parent")
        if not (0 <= i < self.n and 0 <= new_parent < self.n):
            raise IndexError(f"vertices must be in [0, {self.n}), got {i}, {new_parent}")
        if check and self.in_subtree(new_parent, i):
            raise ValueError(f"vertex {new_parent} lies in the subtree of {i}: cycle")
        if edge is None:
            edge = distance(self._points[new_parent], self._points[i])
        old = int(self._parent[i])
        if old != new_parent:
            self.children[old].remove(i)
            self.children[new_parent].append(i)
            self._parent[i] = new_parent
        self._edge[i] = float(edge)
        return self.propagate_cost(i)

    def propagate_cost(self, i: int) -> int:
        """Recompute cost[i] from its parent, then the costs of all descendants, top-down.

        Returns the number of vertices updated (|subtree(i)|). Each vertex is visited after
        its parent, so it reads its parent's final cost (T1). O(|subtree(i)|) time.
        """
        cost, edge, parent = self._cost, self._edge, self._parent
        cost[i] = cost[parent[i]] + edge[i] if i else 0.0
        stack, updated = [i], 0
        while stack:
            v = stack.pop()
            updated += 1
            cv = cost[v]
            for c in self.children[v]:
                cost[c] = cv + edge[c]
                stack.append(c)
        return updated

    # ------------------------------------------------------------------ queries
    def path_indices(self, i: int) -> list[int]:
        """Vertex indices root -> i. O(depth)."""
        if not 0 <= i < self.n:
            raise IndexError(f"vertex {i} is not in the tree (n = {self.n})")
        out = []
        while i != -1:
            out.append(i)
            i = int(self._parent[i])
        return out[::-1]

    def path_to(self, i: int) -> np.ndarray:
        """States of the tree path root -> i, shape (depth + 1, d). O(depth·d)."""
        return self._points[self.path_indices(i)].copy()

    def depth(self, i: int) -> int:
        """Number of edges between the root and ``i``."""
        return len(self.path_indices(i)) - 1

    def check_invariants(self) -> list[str]:
        """Return the violated invariants T1–T4 (empty list = consistent). O(n·d)."""
        v: list[str] = []
        n, P, par, E, C = self.n, self._points, self._parent, self._edge, self._cost
        if par[0] != -1 or C[0] != 0.0 or E[0] != 0.0:
            v.append("T1: root must have parent -1, cost 0 and edge 0")
        for i in range(1, n):
            p = int(par[i])
            if not 0 <= p < n:
                v.append(f"T3: parent[{i}] = {p} is not a vertex")
                continue
            if C[i] != C[p] + E[i]:
                v.append(f"T1: cost[{i}] = {C[i]!r} != cost[{p}] + edge[{i}] = {C[p] + E[i]!r}")
            if not math.isclose(E[i], distance(P[p], P[i]), rel_tol=1e-12, abs_tol=1e-12):
                v.append(f"T2: edge[{i}] = {E[i]!r} != |x_{i} - x_{p}|")
        # T3: every vertex reaches the root; colour vertices already known to reach it
        reaches = np.zeros(n, dtype=bool)
        reaches[0] = True
        for i in range(1, n):
            seen, j = [], i
            while not reaches[j]:
                if j in seen or not 0 <= par[j] < n:
                    v.append(f"T3: following parents from {i} does not reach the root")
                    break
                seen.append(j)
                j = int(par[j])
            else:
                reaches[seen] = True
                continue
            break
        # T4: children lists mirror the parent pointers
        expected: list[list[int]] = [[] for _ in range(n)]
        for i in range(1, n):
            if 0 <= par[i] < n:
                expected[int(par[i])].append(i)
        for i in range(n):
            if sorted(self.children[i]) != expected[i]:
                v.append(f"T4: children[{i}] = {sorted(self.children[i])} but parent pointers give "
                         f"{expected[i]}")
        return v

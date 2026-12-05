"""State and motion validity oracle with check counting.

Every planner (RRT*, Informed RRT*, FCITLite and the OMPL baselines) goes through one
``CollisionChecker``, so the number of collision checks is counted in the same way for all.

Counting model: one *state check* is one evaluation of "x in X_free". A motion a -> b is
checked at k = max(1, ceil(|b - a| / delta)) evenly spaced points

    p_i = (1 - t_i) a + t_i b,    t_i = i / k,    i = 1..k,

(a itself is assumed valid). The points are evaluated with numpy, but the counter grows as a
sequential loop that stops at the first invalid point would make it grow: j if the first
invalid point is p_j, k if the whole motion is valid.

Guarantees (reports/core_env/theory.md, section 3):
- Prop. 6: ``is_state_valid(x)`` is True iff lo <= x <= hi and x lies in no closed box.
- Lemma 1: the last point is exactly b (the form (1 - t) a + t b, not a + t (b - a)).
- Prop. 7: a motion whose segment lies in X_free is never rejected.
- Prop. 8: an accepted motion meets every box in a chord shorter than delta and stays
  within distance delta / 2 of X_free.
- Prop. 9: counters equal those of the sequential loop; the batch call equals
  sequential calls.
- Prop. 10: O(k * m * d) time per motion, m = number of boxes.
"""

from __future__ import annotations

import math

import numpy as np

from sbp.core.types import Problem

CHUNK = 4096   # points evaluated together; bounds the (CHUNK, m, d) boolean temporary


class CollisionChecker:
    """Validity oracle for a ``Problem`` with discretised motion checks of step ``delta``.

    Attributes:
        problem: the problem whose free space is tested.
        delta: maximal distance between consecutive checked points of a motion.
        n_state_checks: number of state evaluations so far (motion checks included).
        n_motion_checks: number of motion queries so far (single or batch, one per pair).
    """

    def __init__(self, problem: Problem, delta: float) -> None:
        delta = float(delta)
        if not (math.isfinite(delta) and delta > 0.0):
            raise ValueError(f"delta must be finite and > 0, got {delta}")
        self.problem = problem
        self.delta = delta
        self.dim = problem.dim
        self._lo = problem.lo
        self._hi = problem.hi
        self._LO, self._HI = problem.obstacle_arrays()      # (m, d) each, read-only
        self.n_state_checks = 0
        self.n_motion_checks = 0

    # ------------------------------------------------------------------ counters
    def reset_counters(self) -> None:
        """Set both counters to zero."""
        self.n_state_checks = 0
        self.n_motion_checks = 0

    # ------------------------------------------------------------------ core test
    def _invalid_mask(self, P: np.ndarray) -> np.ndarray:
        """Return a (n,) boolean array, True where the row of P (n, d) is NOT in X_free.

        Out of bounds:  any_l (P_l < lo_l or P_l > hi_l).
        In a box:       any_j all_l (LO_jl <= P_l <= HI_jl)   (closed boxes: the boundary is inside).
        Does not touch the counters. O(n * m * d) time, O(min(n, CHUNK) * m * d) extra memory.
        """
        out = np.any((P < self._lo) | (P > self._hi), axis=1)
        if len(self._LO):
            for s in range(0, len(P), CHUNK):
                Q = P[s:s + CHUNK, None, :]                                   # (c, 1, d)
                inside = np.all((Q >= self._LO) & (Q <= self._HI), axis=2)    # (c, m)
                out[s:s + CHUNK] |= inside.any(axis=1)
        return out

    def _state(self, x: np.ndarray, name: str) -> np.ndarray:
        arr = np.asarray(x, dtype=float)
        if arr.shape != (self.dim,) or not np.all(np.isfinite(arr)):
            raise ValueError(f"{name} must be a finite array of shape ({self.dim},), "
                             f"got shape {arr.shape}")
        return arr

    def n_points(self, a: np.ndarray, b: np.ndarray) -> int:
        """Number k of points checked for the motion a -> b: max(1, ceil(|b - a| / delta))."""
        return max(1, math.ceil(float(np.linalg.norm(np.subtract(b, a))) / self.delta))

    # ------------------------------------------------------------------ public API
    def is_state_valid(self, x: np.ndarray) -> bool:
        """True iff x is in X_free. Adds 1 to ``n_state_checks``."""
        x = self._state(x, "x")
        self.n_state_checks += 1
        return not bool(self._invalid_mask(x[None, :])[0])

    def is_motion_valid(self, a: np.ndarray, b: np.ndarray) -> bool:
        """True iff the k points (1 - i/k) a + (i/k) b, i = 1..k, are all in X_free.

        ``a`` is assumed valid and is not checked. Adds 1 to ``n_motion_checks`` and j (index
        of the first invalid point) or k (no invalid point) to ``n_state_checks``. Points are
        evaluated chunk by chunk and evaluation stops after the first chunk with a collision,
        so the counter is exact while the work is at most one chunk more than counted.
        """
        a, b = self._state(a, "a"), self._state(b, "b")
        k = self.n_points(a, b)
        self.n_motion_checks += 1
        for s in range(0, k, CHUNK):
            t = np.arange(s + 1, min(s + CHUNK, k) + 1)[:, None] / k        # (c, 1)
            bad = self._invalid_mask((1.0 - t) * a + t * b)
            if bad.any():
                self.n_state_checks += s + int(np.argmax(bad)) + 1
                return False
        self.n_state_checks += k
        return True

    def is_motion_valid_batch(self, A: np.ndarray, B: np.ndarray) -> np.ndarray:
        """Vectorised ``is_motion_valid`` for the pairs (A[r], B[r]); returns (n,) bool.

        Results and counter increments are identical to n sequential calls (Prop. 9): all
        N = sum_r k_r points are evaluated in one array, then the first invalid index of each
        pair is found with ``np.minimum.reduceat``. O(N * m * d) time, no Python loop over pairs.
        """
        A = np.asarray(A, dtype=float)
        B = np.asarray(B, dtype=float)
        if A.ndim != 2 or A.shape != B.shape or A.shape[1] != self.dim:
            raise ValueError(f"A and B must both have shape (n, {self.dim}), "
                             f"got {A.shape} and {B.shape}")
        if not (np.all(np.isfinite(A)) and np.all(np.isfinite(B))):
            raise ValueError("A and B must be finite")
        n = len(A)
        if n == 0:
            return np.zeros(0, dtype=bool)
        L = np.linalg.norm(B - A, axis=1)
        k = np.maximum(1, np.ceil(L / self.delta)).astype(np.int64)        # (n,)
        offsets = np.concatenate(([0], np.cumsum(k)[:-1]))
        pair = np.repeat(np.arange(n), k)                                    # (N,)
        idx = np.arange(int(k.sum())) - offsets[pair] + 1                    # 1..k_r per pair
        kp = k[pair]
        t = (idx / kp)[:, None]                                              # same bits as is_motion_valid
        bad = self._invalid_mask((1.0 - t) * A[pair] + t * B[pair])
        first = np.minimum.reduceat(np.where(bad, idx, kp + 1), offsets)     # (n,)
        self.n_motion_checks += n
        self.n_state_checks += int(np.minimum(first, k).sum())
        return first > k

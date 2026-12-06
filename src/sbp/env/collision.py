"""State and motion validity oracle with check counting.

Every planner (RRT*, Informed RRT*, FCITLite and the OMPL baselines) goes through one
``CollisionChecker``, so the number of collision checks is counted in the same way for all.

Counting model: one *state check* is one evaluation of "x in X_free". A motion a -> b is
checked at k = max(1, ceil(|b - a| / delta)) evenly spaced points

    p_i = (1 - t_i) a + t_i b,    t_i = i / k,    i = 1..k,

(a itself is assumed valid). The points are evaluated with numpy, but the counter grows as a
sequential loop that stops at the first invalid point would make it grow: j if the first
invalid point is p_j, k if the whole motion is valid.

Guarantees (reports/core_env/theory.md, section 2.3):
- Prop. 6: for finite x, ``is_state_valid(x)`` is True iff lo <= x <= hi and x lies in no
  closed box; non-finite x raises ValueError (every comparison with nan is False, so the
  mask alone would call a nan state valid).
- Lemma 1: the last point is exactly b (the form (1 - t) a + t b, not a + t (b - a)).
- Prop. 7: a motion whose segment lies in X_free is never rejected.
- Prop. 8: an accepted motion meets every box in a chord shorter than delta, and no point
  of it is deeper than half that chord inside a box (hence deeper than delta / 2).
- Prop. 9: counters equal those of the sequential loop; the batch call equals
  sequential calls bit for bit (same length formula, same point formula).
- Prop. 10: O(k * m * d) time per motion, m = number of boxes; bounded extra memory.
"""

from __future__ import annotations

import math

import numpy as np

from sbp.core.types import Problem

CHUNK = 4096              # points tested together; bounds the (CHUNK, m, d) boolean temporary
BATCH_POINTS = 1 << 20    # max points of one batch group; bounds the (N, d) arrays of a batch
MAX_POINTS = 1 << 53      # largest k accepted for one motion: every index i <= 2^53 is an exact
                          # float64, so the k points t_i = i / k are distinct and t_k = 1; past
                          # 2^53 neighbouring i share a float (points are skipped), and past 2^63
                          # the int64 cast breaks (k = -2^63 for delta = 1e-300)


def edge_lengths(D: np.ndarray) -> np.ndarray:
    """Euclidean norm over the last axis, summing the squares in coordinate order.

    Used for both single and batch motions so that k = ceil(L / delta) is identical bit for
    bit: elementwise multiply, add and sqrt are correctly rounded in IEEE 754, whereas
    ``np.linalg.norm`` uses a BLAS dot for 1-D input and a reduction for 2-D input, whose
    summation order depends on the library.
    """
    acc = D[..., 0] * D[..., 0]
    for l in range(1, D.shape[-1]):
        acc = acc + D[..., l] * D[..., l]
    return np.sqrt(acc)


class CollisionChecker:
    """Validity oracle for a ``Problem`` with discretised motion checks of step ``delta``.

    Attributes:
        problem: the problem whose free space is tested (treated as immutable).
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
        if arr.shape != (self.dim,):
            raise ValueError(f"{name} must have shape ({self.dim},), got shape {arr.shape}")
        if not np.all(np.isfinite(arr)):
            raise ValueError(f"{name} must be finite, got {arr}")
        return arr

    def _n_points(self, L: np.ndarray) -> np.ndarray:
        """k = max(1, ceil(L / delta)); ValueError if some k would exceed MAX_POINTS (see there;
        an infinite quotient, from b - a overflowing, is refused too)."""
        q = np.ceil(L / self.delta)
        if np.any(~(q <= MAX_POINTS)):                 # also catches inf and nan
            raise ValueError(f"a motion needs more than {MAX_POINTS} points at delta={self.delta}")
        return np.maximum(1, q).astype(np.int64)

    def n_points(self, a: np.ndarray, b: np.ndarray) -> int:
        """Number k of points checked for the motion a -> b: max(1, ceil(|b - a| / delta))."""
        D = self._state(b, "b") - self._state(a, "a")
        return int(self._n_points(edge_lengths(D)))

    def _first_invalid(self, a: np.ndarray, b: np.ndarray, k: int) -> int:
        """Index (1..k) of the first invalid point of a -> b, or k + 1 if none.

        Tests chunk by chunk and stops after the first chunk with a collision, so the work is
        at most one chunk more than the counted checks. O(k * m * d) time.
        """
        for s in range(0, k, CHUNK):
            t = np.arange(s + 1, min(s + CHUNK, k) + 1)[:, None] / k        # (c, 1)
            bad = self._invalid_mask((1.0 - t) * a + t * b)
            if bad.any():
                return s + int(np.argmax(bad)) + 1
        return k + 1

    def _first_invalid_group(self, A: np.ndarray, B: np.ndarray, k: np.ndarray) -> np.ndarray:
        """``_first_invalid`` for every pair of a group, all points in one array (no Python
        loop over pairs). The first invalid index of each pair is the minimum of
        (i if p_i is invalid else k + 1) over its points, found with ``np.minimum.reduceat``."""
        offsets = np.concatenate(([0], np.cumsum(k)[:-1]))
        pair = np.repeat(np.arange(len(k)), k)                               # (N,)
        idx = np.arange(int(k.sum())) - offsets[pair] + 1                    # 1..k_r per pair
        kp = k[pair]
        t = (idx / kp)[:, None]                                              # same bits as _first_invalid
        bad = self._invalid_mask((1.0 - t) * A[pair] + t * B[pair])
        return np.minimum.reduceat(np.where(bad, idx, kp + 1), offsets)

    # ------------------------------------------------------------------ public API
    def is_state_valid(self, x: np.ndarray) -> bool:
        """True iff x is in X_free. Adds 1 to ``n_state_checks``."""
        x = self._state(x, "x")
        self.n_state_checks += 1
        return not bool(self._invalid_mask(x[None, :])[0])

    def is_motion_valid(self, a: np.ndarray, b: np.ndarray) -> bool:
        """True iff the k points (1 - i/k) a + (i/k) b, i = 1..k, are all in X_free.

        ``a`` is assumed valid and is not checked. Adds 1 to ``n_motion_checks`` and j (index
        of the first invalid point) or k (no invalid point) to ``n_state_checks``.
        """
        a, b = self._state(a, "a"), self._state(b, "b")
        k = int(self._n_points(edge_lengths(b - a)))
        first = self._first_invalid(a, b, k)
        self.n_motion_checks += 1
        self.n_state_checks += min(first, k)
        return first > k

    def is_motion_valid_batch(self, A: np.ndarray, B: np.ndarray) -> np.ndarray:
        """Vectorised ``is_motion_valid`` for the pairs (A[r], B[r]); returns (n,) bool.

        Results and counter increments are identical to n sequential calls (Prop. 9). Pairs
        are processed in consecutive groups of at most ``BATCH_POINTS`` points; a single pair
        with more points goes through the chunked single-motion path. O(N * m * d) time for
        N = sum_r k_r points, O(min(N, BATCH_POINTS) * d + CHUNK * m * d) extra memory.
        """
        A = np.asarray(A, dtype=float)
        B = np.asarray(B, dtype=float)
        if A.ndim != 2 or A.shape != B.shape or A.shape[1] != self.dim:
            raise ValueError(f"A and B must both have shape (n, {self.dim}), "
                             f"got {A.shape} and {B.shape}")
        if not (np.all(np.isfinite(A)) and np.all(np.isfinite(B))):
            raise ValueError("A and B must be finite")
        n = len(A)
        k = self._n_points(edge_lengths(B - A))                              # (n,)
        first = np.empty(n, dtype=np.int64)
        cum = np.cumsum(k)                                                   # points up to pair r
        r = 0
        while r < n:
            if k[r] > BATCH_POINTS:                                          # one huge pair
                first[r] = self._first_invalid(A[r], B[r], int(k[r]))
                r += 1
                continue
            before = int(cum[r - 1]) if r else 0
            e = int(np.searchsorted(cum, before + BATCH_POINTS, side="right"))
            first[r:e] = self._first_invalid_group(A[r:e], B[r:e], k[r:e])
            r = e
        self.n_motion_checks += n
        self.n_state_checks += int(np.minimum(first, k).sum())
        return first > k

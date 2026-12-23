"""Statistics of Section 5: medians with IQR and exact CIs, Mann–Whitney tests with Holm.

Failed runs carry cost = inf. Every function here accepts inf and treats it as "worse than any
finite value": order statistics stay well defined (the median is inf when more than half of
the runs failed), and rank tests rank inf last. No function drops failures silently.

- ``median_iqr(x)``: (median, Q1, Q3) with numpy's default (linear) quantiles; quantiles that
  fall between a finite value and inf are inf.
- ``median_ci(x, conf)``: distribution-free CI of the median from order statistics
  [x_(k), x_(n+1-k)], with the largest k such that P(Bin(n, 1/2) <= k - 1) <= (1 - conf)/2;
  its coverage is >= conf for any continuous distribution (e.g. Hollander, Wolfe & Chicken,
  Nonparametric Statistical Methods, 3rd ed., §3.6). Exact, not asymptotic.
- ``mann_whitney(a, b)``: two-sided Mann–Whitney U test (scipy.stats.mannwhitneyu, exact
  p-value for small samples without ties, normal approximation with tie correction else)
  and the effect size A = P(a < b) + P(a = b)/2 (Vargha–Delaney), which is U / (n_a n_b).
- ``holm(p)``: Holm step-down adjusted p-values (controls the family-wise error rate).
- ``mann_whitney_holm(groups, reference)``: every group against the reference, Holm-adjusted
  over the family; this is how "A better than B" claims are tested in the report.

Complexity: O(n log n) per call (sorting / ranking).
"""

from __future__ import annotations

import math
from collections.abc import Mapping, Sequence

import numpy as np
from scipy import stats

def _arr(x: Sequence[float]) -> np.ndarray:
    a = np.asarray(x, dtype=float)
    if a.ndim != 1 or len(a) == 0:
        raise ValueError("need a non-empty 1-D sample")
    if np.any(np.isnan(a)):
        raise ValueError("sample contains nan")
    return a


def _quantiles(a: np.ndarray, qs: Sequence[float]) -> list[float]:
    """numpy's linear quantiles, with inf as a limit.

    The q-quantile of the sorted sample s sits at h = (n - 1) q and is
    s[lo] + (h - lo) (s[lo + 1] - s[lo]) with lo = floor(h). If the interpolation gives a
    positive weight to an infinite neighbour the result is that infinity, else it is the
    interpolation of finite values (identical to numpy). Replacing inf by a large finite stand-in
    instead would return a huge finite number whenever h lies between a finite value and inf.
    """
    s = np.sort(a)
    n, out = len(s), []
    fin = s[np.isfinite(s)]
    # infinities with weight 0 are clipped to the finite range (keeps the order, so numpy's
    # interpolation of the two finite neighbours is unchanged bit for bit; avoids 0 * inf)
    b = np.clip(s, fin[0], fin[-1]) if len(fin) else s
    for q in qs:
        h = (n - 1) * float(q)
        lo = int(math.floor(h))
        hi = min(lo + 1, n - 1)
        w = h - lo
        if s[lo] == -math.inf or (w > 0 and s[hi] == -math.inf):
            out.append(-math.inf)
        elif s[lo] == math.inf or (w > 0 and s[hi] == math.inf):
            out.append(math.inf)
        else:
            out.append(float(np.quantile(b, q)))
    return out


def median_iqr(x: Sequence[float]) -> tuple[float, float, float]:
    """(median, Q1, Q3) of the sample (inf allowed)."""
    m, q1, q3 = _quantiles(_arr(x), [0.5, 0.25, 0.75])
    return m, q1, q3


def median_ci_ranks(n: int, conf: float = 0.95) -> tuple[int, int, float]:
    """1-based ranks (k, n + 1 - k) of the median CI and its exact coverage; (0, 0, 0.0) when
    n is too small for the level (no order-statistic interval reaches it)."""
    if not 0.0 < conf < 1.0:
        raise ValueError(f"conf must be in (0, 1), got {conf}")
    alpha = (1.0 - conf) / 2
    k = 0
    while stats.binom.cdf(k, n, 0.5) <= alpha:       # largest k with P(X <= k - 1) <= alpha
        k += 1
    if k < 1:
        return 0, 0, 0.0
    coverage = 1.0 - 2.0 * float(stats.binom.cdf(k - 1, n, 0.5))
    return k, n + 1 - k, coverage


def median_ci(x: Sequence[float], conf: float = 0.95) -> tuple[float, float]:
    """Distribution-free confidence interval of the median; (-inf, inf) if n is too small."""
    a = np.sort(_arr(x))
    k, j, _ = median_ci_ranks(len(a), conf)
    if k == 0:
        return -math.inf, math.inf
    return float(a[k - 1]), float(a[j - 1])


def mann_whitney(a: Sequence[float], b: Sequence[float]) -> tuple[float, float]:
    """(two-sided p-value, A = P(a < b) + P(a = b)/2). A > 0.5: a tends to be smaller."""
    x, y = _arr(a), _arr(b)
    # rank inf last but keep ties among infs: replace by a common value above every finite one
    top = max(np.max(x[np.isfinite(x)], initial=0.0), np.max(y[np.isfinite(y)], initial=0.0))
    x = np.where(np.isinf(x), top + 1.0, x)
    y = np.where(np.isinf(y), top + 1.0, y)
    if np.all(x == x[0]) and np.all(y == x[0]):
        return 1.0, 0.5                               # all values equal: no evidence
    res = stats.mannwhitneyu(x, y, alternative="two-sided")
    u_less = float(stats.mannwhitneyu(y, x, alternative="two-sided").statistic)   # #(x < y) + ties/2
    return float(res.pvalue), u_less / (len(x) * len(y))


def holm(p: Sequence[float]) -> list[float]:
    """Holm step-down adjusted p-values, in the input order."""
    p = list(map(float, p))
    order = sorted(range(len(p)), key=lambda i: p[i])
    out, worst = [0.0] * len(p), 0.0
    for rank, i in enumerate(order):
        worst = max(worst, min(1.0, (len(p) - rank) * p[i]))
        out[i] = worst
    return out


def mann_whitney_holm(groups: Mapping[str, Sequence[float]], reference: str
                      ) -> dict[str, tuple[float, float, float]]:
    """{name: (p, p_holm, A)} for every group against ``reference`` (two-sided)."""
    if reference not in groups:
        raise ValueError(f"reference {reference!r} is not one of the groups {list(groups)}")
    names = [g for g in groups if g != reference]
    raw = [mann_whitney(groups[g], groups[reference]) for g in names]
    adj = holm([p for p, _ in raw])
    return {g: (p, pa, a) for g, (p, a), pa in zip(names, raw, adj)}

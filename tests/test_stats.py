"""Statistics against examples with known answers."""

import math

import numpy as np
import pytest
from scipy import stats

from sbp.analysis.stats import (holm, mann_whitney, mann_whitney_holm, median_ci, median_ci_ranks,
                                median_iqr)


def test_median_iqr_known_and_with_failures():
    assert median_iqr([1, 2, 3, 4, 5]) == (3.0, 2.0, 4.0)
    assert median_iqr([4, 1, 3, 2]) == (2.5, 1.75, 3.25)
    m, q1, q3 = median_iqr([1, 2, 3, math.inf, math.inf])
    assert (m, q1, q3) == (3.0, 2.0, math.inf)
    assert median_iqr([math.inf] * 3)[0] == math.inf
    with pytest.raises(ValueError):
        median_iqr([])


def test_median_ci_textbook_ranks():
    # n = 10: P(Bin(10, 1/2) <= 1) = 11/1024 <= 0.025 < P(<= 2) = 56/1024 -> [x(2), x(9)],
    # coverage 1 - 22/1024 = 0.978515625
    k, j, cov = median_ci_ranks(10)
    assert (k, j) == (2, 9) and math.isclose(cov, 1 - 22 / 1024)
    # n = 5: P(<= 0) = 1/32 > 0.025: no 95 % interval from order statistics
    assert median_ci_ranks(5) == (0, 0, 0.0)
    assert median_ci_ranks(6)[:2] == (1, 6)                   # 1/64 <= 0.025
    assert median_ci_ranks(50)[:2] == (18, 33)                # standard table value for n = 50
    x = np.arange(1.0, 11.0)[::-1]
    assert median_ci(x) == (2.0, 9.0)
    assert median_ci([1, 2, 3]) == (-math.inf, math.inf)


def test_median_ci_coverage_by_simulation():
    rng = np.random.default_rng(0)
    hits = sum(lo <= 0.0 <= hi for lo, hi in (median_ci(rng.standard_normal(30))
                                              for _ in range(2000)))
    assert hits / 2000 >= 0.94


def test_holm_known_example():
    assert holm([0.01, 0.04, 0.03]) == pytest.approx([0.03, 0.06, 0.06])
    assert holm([0.5, 0.9]) == pytest.approx([1.0, 1.0])
    assert holm([]) == []


def test_mann_whitney_matches_scipy_and_effect_size():
    a, b = [1.1, 2.0, 3.2, 4.0, 5.5], [6.0, 7.1, 8.0, 9.3, 10.2]
    p, A = mann_whitney(a, b)
    assert math.isclose(p, stats.mannwhitneyu(a, b).pvalue) and math.isclose(p, 2 / 252)
    assert A == 1.0                                            # every a below every b
    p, A = mann_whitney([1, 2, 3], [1, 2, 3])
    assert A == 0.5 and p > 0.5
    # failures (inf) rank last, ties between failures stay ties
    p, A = mann_whitney([1, 2, math.inf], [3, math.inf, math.inf])
    assert math.isclose(A, (3 + 3 + 0.5 * 2) / 9)                # 1 and 2 below all; inf ties two infs
    assert mann_whitney([math.inf] * 3, [math.inf] * 3) == (1.0, 0.5)


def test_mann_whitney_holm_family():
    rng = np.random.default_rng(1)
    g = {"ref": rng.normal(0, 1, 40), "same": rng.normal(0, 1, 40), "low": rng.normal(-2, 1, 40)}
    out = mann_whitney_holm(g, "ref")
    assert set(out) == {"same", "low"}
    assert out["low"][1] < 1e-6 and out["low"][2] > 0.9
    assert out["same"][1] >= out["same"][0]
    with pytest.raises(ValueError):
        mann_whitney_holm(g, "nope")

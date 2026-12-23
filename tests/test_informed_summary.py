"""Tests for the sensitivity statement of scripts/build_informed_probability_summary.py."""

from __future__ import annotations

import math
import sys

import pytest
from scipy import stats

from sbp.config import ROOT

sys.path.insert(0, str(ROOT / "scripts"))
import build_informed_probability_summary as B  # noqa: E402
import informed_probability as IP  # noqa: E402

# (p, n): a tight box (many hits), a mid cell, a cell with a few hundred hits, and the S2 d=8
# c/c_min=1.05 cell with 1.75 expected hits.
CELLS = [(math.pi / 4, IP.N), (0.0808, IP.N), (3.282e-4, IP.N), (1.75224491e-6, IP.N)]


def _rejected(k: int, n: int, p: float) -> bool:
    return not IP.binom_check(k, n, p, IP.alpha_cell())[1]


@pytest.mark.parametrize("p,n", CELLS)
def test_rejection_edges_are_the_edges_of_the_test(p: float, n: int) -> None:
    """k_hi is rejected and k_hi - 1 is not; likewise k_lo and k_lo + 1, or nothing below is."""
    k_lo, k_hi = B.rejection_edges(n, p, IP.alpha_cell())
    assert k_hi > n * p and _rejected(k_hi, n, p) and not _rejected(k_hi - 1, n, p)
    if k_lo is None:
        assert not _rejected(0, n, p)
    else:
        assert k_lo < n * p and _rejected(k_lo, n, p) and not _rejected(k_lo + 1, n, p)


def test_few_hit_cell_cannot_detect_a_decrease() -> None:
    """With 1.75 expected hits even 0 hits is accepted, so no decrease is detectable."""
    assert B.rejection_edges(IP.N, 1.75224491e-6, IP.alpha_cell())[0] is None


@pytest.mark.parametrize("p,n", CELLS)
def test_power_at_reported_delta_is_at_least_half(p: float, n: int) -> None:
    """A true mean on a rejection edge is an integer, hence the median: power >= 1/2."""
    k_lo, k_hi = B.rejection_edges(n, p, IP.alpha_cell())
    for edge in [k_hi] + ([k_lo] if k_lo is not None else []):
        q = edge / n
        power = stats.binom.sf(k_hi - 1, n, q) + (stats.binom.cdf(k_lo, n, q) if k_lo is not None else 0.0)
        assert power >= 0.5 - 1e-12, (p, edge, power)
        assert B.edge_power(n, k_lo, k_hi, edge) == pytest.approx(power, abs=1e-15)


def _row(setting: str, d: int, ratio: float, p: float) -> dict:
    return {"setting": setting, "d": str(d), "ratio": str(ratio), "n": str(IP.N), "p_eq3": repr(p),
            "alpha_cell": repr(IP.alpha_cell())}


def test_sensitivity_names_every_tied_cell_and_both_sides() -> None:
    rows = [_row("S1", 2, 1.05, math.pi / 4), _row("S1", 2, 1.2, math.pi / 4),
            _row("S2", 8, 1.05, 1.75224491e-6), _row("S3", 4, 1.5, 2.0)]
    text = B.sensitivity(rows)
    assert "S1, `d = 2`, `c/c_min = 1.05`; S1, `d = 2`, `c/c_min = 1.2`" in text   # tie, both named
    assert "`δ−` đi từ" in text and "S3" not in text
    assert "sai lệch giảm nào (không số lần trúng nào dưới `np` bị bác bỏ, kể cả 0): S2, `d = 8`" in text

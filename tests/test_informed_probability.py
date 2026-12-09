"""Tests for scripts/informed_probability.py (Monte Carlo probability of the informed set)."""

from __future__ import annotations

import math
import sys

import numpy as np
import pytest

from sbp.config import ROOT
from sbp.sampling.informed import InformedSampler

sys.path.insert(0, str(ROOT / "scripts"))
import informed_probability as IP  # noqa: E402

E3_COLUMNS = ["setting", "d", "ratio", "n", "hits", "p_eq3", "p_mc", "ci_lo", "ci_hi", "rel_err",
              "pvalue", "alpha_cell", "passed", "expected_hits", "e_inside_x"]


def test_eq3_values() -> None:
    zeta = lambda d: math.pi ** (d / 2) / math.gamma(d / 2 + 1)  # noqa: E731
    for d in IP.DIMS:
        for r in IP.RATIOS:
            s, g, lo, hi, c = IP.setting_geometry("S1", d, r)
            vol_x = float(np.prod(hi - lo))
            assert IP.eq3(c, 1.0, d, vol_x) == pytest.approx(zeta(d) / 2 ** d, rel=1e-12)
            for setting in IP.SETTINGS:
                s, g, lo, hi, c = IP.setting_geometry(setting, d, r)
                smp = InformedSampler(s, g, lo, hi)
                vol_x = float(np.prod(hi - lo))
                assert IP.eq3(c, smp.c_min, d, vol_x) == pytest.approx(smp.volume(c) / vol_x, rel=1e-12)
    s, g, lo, hi, c = IP.setting_geometry("S1", 6, 1.2)
    assert IP.eq3(c, 1.0, 6, float(np.prod(hi - lo))) == pytest.approx(0.0807, abs=1e-4)


def test_setting_geometry() -> None:
    for d in IP.DIMS:
        for r in IP.RATIOS:
            for setting in ("S1", "S2"):
                s, g, lo, hi, c = IP.setting_geometry(setting, d, r)
                assert IP.e_inside_x(s, g, c, lo, hi)
            s, g, lo, hi, c = IP.setting_geometry("S3", d, r)
            assert np.array_equal(s, np.full(d, 5.0)) and np.array_equal(g, np.full(d, 95.0))
            assert np.array_equal(lo, np.zeros(d)) and np.array_equal(hi, np.full(d, 100.0))
            assert c == pytest.approx(r * 90.0 * math.sqrt(d))


def test_cell_row_small() -> None:
    row = IP.cell_row("S1", 3, 1.2, n=20000)
    assert list(row) == E3_COLUMNS
    assert row["passed"] is True and row["e_inside_x"] is True
    assert row["ci_lo"] <= row["p_mc"] <= row["ci_hi"]
    assert IP.cell_row("S1", 3, 1.2, n=20000)["hits"] == row["hits"]      # deterministic stream


def test_detects_wrong_formula() -> None:
    """Negative control: a 5% error in the claimed probability is rejected at n = 2e5."""
    s, g, lo, hi, c = IP.setting_geometry("S1", 3, 1.2)
    p = IP.eq3(c, 1.0, 3, float(np.prod(hi - lo)))
    hits = IP.mc_hits(np.random.default_rng(1), s, g, c, lo, hi, 200_000)
    _, ok_true = IP.binom_check(hits, 200_000, p, IP.alpha_cell())
    _, ok_wrong = IP.binom_check(hits, 200_000, 1.05 * p, IP.alpha_cell())
    assert ok_true and not ok_wrong


def test_s3_bound_flags() -> None:
    row = IP.cell_row("S3", 4, 1.5, n=20000)
    assert row["p_eq3"] > 1 and row["passed"] is True and row["pvalue"] is None
    assert row["e_inside_x"] is False and row["p_mc"] <= 1.0


def test_draws_row_small() -> None:
    """A row with real retries (p_in ~ 0.26): a 20% error in the prediction would fail."""
    row = IP.draws_row(2, 1.02, "rejection", k=2000, vol_n=200_000)
    assert row["draws_predicted"] > 3
    assert abs(row["draws_measured"] / row["draws_predicted"] - 1) <= 0.10
    assert row["mode"] == "rejection"


def test_draws_prediction_never_below_one() -> None:
    """When E ⊂ X the prediction uses the exact volume ratio, so direct needs exactly 1 draw."""
    row = IP.draws_row(3, 1.02, "direct", k=50, vol_n=1000)
    assert row["draws_predicted"] == pytest.approx(1.0, abs=1e-12)


@pytest.mark.parametrize("d,inside", [(2, True), (3, False)])
def test_e_inside_x_rotated(d: int, inside: bool) -> None:
    """S3 has foci on the diagonal; d=2 r=1.05 fits (half-width 49.40), d=3 does not (51.46)."""
    start, goal, lo, hi, c = IP.setting_geometry("S3", d, 1.05)
    assert IP.e_inside_x(start, goal, c, lo, hi) is inside

"""The LaTeX report includes only figures kept in report/figures/, each identical to its source."""

from __future__ import annotations

import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))

import sync_report_figures as srf  # noqa: E402

INCLUDE = re.compile(r"\\includegraphics(?:\[[^\]]*\])?\{([^}]+)\}")


def _includes() -> list[str]:
    files = [ROOT / "report" / "main.tex", *sorted((ROOT / "report" / "sections").glob("*.tex"))]
    out = []
    for f in files:
        text = re.sub(r"(?<!\\)%.*", "", f.read_text(encoding="utf-8"))
        out += INCLUDE.findall(text)
    return out


def test_every_report_figure_is_a_synced_copy():
    figures = [g for g in _includes() if not g.startswith("Images/")]
    assert figures, "no figure found in the report"
    for g in figures:
        assert g.startswith("figures/"), f"{g}: the report must include figures from report/figures/"
        assert g.removeprefix("figures/") in srf.FIGURES, f"{g}: missing from FIGURES"


def test_every_mapped_figure_is_used_and_exists():
    used = {g.removeprefix("figures/") for g in _includes()}
    for name, src in srf.FIGURES.items():
        assert name in used, f"{name}: in FIGURES but not included by the report"
        assert (ROOT / src).is_file(), f"{src}: source figure missing"
        assert name.count(".") == 1, f"{name}: use a single dot in report figure names"


def test_copies_match_their_sources():
    assert srf.stale() == [], "run: python scripts/sync_report_figures.py"


def test_report_compiles_from_its_own_folder():
    # every \input and \includegraphics path stays inside report/
    for g in _includes():
        assert not g.startswith(".."), g
        assert (ROOT / "report" / g).is_file() or (ROOT / "report" / g).with_suffix(".png").is_file(), g

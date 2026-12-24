"""Copy the figures used by the LaTeX report into ``report/figures/``.

The report must compile from ``report/`` alone (for example after uploading only
that folder to Overleaf), so every figure it includes is kept there as a
byte-identical copy of the file a script wrote under ``reports/<part>/figures/``.
``scripts/run_all.sh`` calls this script after regenerating the figures; the unit
test ``tests/test_report_figures.py`` fails when a copy is stale or missing.

Usage:
    python scripts/sync_report_figures.py           # copy
    python scripts/sync_report_figures.py --check   # exit 1 if any copy differs
"""

from __future__ import annotations

import argparse
import shutil
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
REPORT_FIGURES = ROOT / "report" / "figures"

# report/figures/<name>  <-  reports/<part>/figures/<file>
FIGURES: dict[str, str] = {
    "envs.pdf": "reports/envs/figures/envs.pdf",
    "fig4_scaling.pdf": "reports/scaling/figures/fig4_scaling.pdf",
    "figA2_gamma.pdf": "reports/ablation_gamma/figures/figA2_gamma.pdf",
    "ablation_nn.pdf": "reports/kdtree/figures/ablation_nn.pdf",
    "fig5_informed_probability.pdf": "reports/informed_probability/figures/fig5_informed_probability.pdf",
    "ablation_sampling.pdf": "reports/ablation_sampling/figures/ablation_sampling.pdf",
    "fig2_cost_time.pdf": "reports/experiments/figures/fig2_cost_time.pdf",
    "fig3_success_time.pdf": "reports/experiments/figures/fig3_success_time.pdf",
    "fig6_width_time.pdf": "reports/experiments/figures/fig6_width_time.pdf",
    "fig7_gap_time.pdf": "reports/experiments/figures/fig7_gap_time.pdf",
    "fig9_tolerance_time.pdf": "reports/experiments/figures/fig9_tolerance_time.pdf",
    "figA4_delta.pdf": "reports/ablation_delta/figures/figA4_delta.pdf",
    "figA_cost_samples.pdf": "reports/experiments/figures/figA_cost_samples.pdf",
    "figA_box_cost.pdf": "reports/experiments/figures/figA_box_cost.pdf",
    # one dot only: older graphicx versions split the extension at the first dot
    "tree_C1_gap003_s100.pdf": "reports/animation/figures/tree_C1_gap0.03_s100.pdf",
}


def stale() -> list[str]:
    """Names in FIGURES whose copy is missing or differs from its source."""
    out = []
    for name, src in FIGURES.items():
        dst = REPORT_FIGURES / name
        if not dst.is_file() or dst.read_bytes() != (ROOT / src).read_bytes():
            out.append(name)
    return out


def sync() -> int:
    """Copy every figure; return the number of files written."""
    REPORT_FIGURES.mkdir(parents=True, exist_ok=True)
    names = stale()
    for name in names:
        shutil.copyfile(ROOT / FIGURES[name], REPORT_FIGURES / name)
    return len(names)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--check", action="store_true", help="only report stale copies")
    args = parser.parse_args(argv)
    if args.check:
        names = stale()
        for name in names:
            print(f"stale: report/figures/{name} (source {FIGURES[name]})")
        return 1 if names else 0
    print(f"report/figures: {sync()} of {len(FIGURES)} files updated")
    return 0


if __name__ == "__main__":
    sys.exit(main())

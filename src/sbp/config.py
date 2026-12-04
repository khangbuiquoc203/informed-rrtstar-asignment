"""Global configuration: seed and paths.

Scripts read their constants from here so that results are reproducible and paths do not
depend on the current working directory. Experiment parameters live in ``configs/*.yaml``.
"""

from pathlib import Path

# Reproducibility: create generators with np.random.default_rng(seed) and pass them in as `rng`.
SEED: int = 2026

# Paths (resolved relative to the repository root, not the CWD).
ROOT: Path = Path(__file__).resolve().parents[2]
CONFIG_DIR: Path = ROOT / "configs"
REPORTS_DIR: Path = ROOT / "reports"     # reports/<part>/{tables,figures,summary.md}
LATEX_DIR: Path = ROOT / "report"        # LaTeX report (main.tex, sections/, figures/)


def part_dirs(part: str) -> tuple[Path, Path]:
    """Return (tables_dir, figures_dir) of ``reports/<part>/``, creating them if needed."""
    tables, figures = REPORTS_DIR / part / "tables", REPORTS_DIR / part / "figures"
    tables.mkdir(parents=True, exist_ok=True)
    figures.mkdir(parents=True, exist_ok=True)
    return tables, figures

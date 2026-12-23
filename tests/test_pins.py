"""The OMPL version is pinned once: requirements.txt and the CI job must name the same release.

The OMPL baselines are reproduced run by run only with the release that made the committed
tables (reports/experiments/tables/run_info.csv, column ompl), so the pin must be exact.
"""

import csv
import re

from sbp import config


def _pins(text: str) -> list[str]:
    return re.findall(r"^\s*-?.*?\bompl\s*([=<>~!]=?)\s*([0-9][0-9.]*)", text, flags=re.M)


def test_requirements_and_ci_pin_the_same_ompl_release():
    req = _pins((config.ROOT / "requirements.txt").read_text(encoding="utf-8"))
    ci = _pins((config.ROOT / ".github" / "workflows" / "tests.yml").read_text(encoding="utf-8"))
    assert len(req) == 1 and len(ci) == 1, (req, ci)
    assert req[0][0] == "==" and ci[0][0] == "==", "pin an exact release, not a range"
    assert req[0][1] == ci[0][1]


def test_pinned_ompl_made_the_committed_experiment_tables():
    req = _pins((config.ROOT / "requirements.txt").read_text(encoding="utf-8"))
    path = config.ROOT / "reports" / "experiments" / "tables" / "run_info.csv"
    with path.open(encoding="utf-8") as fh:
        used = {row["ompl"] for row in csv.DictReader(fh)}
    assert used == {req[0][1]}

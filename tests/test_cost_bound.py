"""Every committed cost on the 2-D maps respects the lower bound of the discretised checker.

Corollary 2(ii) of reports/core_env/theory.md: a path whose edges were all accepted by
``is_motion_valid`` with step delta avoids every box shrunk by delta/2 on each side, so its cost
is at least c*_{delta/2}, the optimal cost of the map with the shrunk boxes. c* itself is not a
lower bound, because an accepted edge may cut a corner: some committed runs lie below it. A cost
below c*_{delta/2} would mean a bug in a planner, in the checker or in the reported cost.
"""

from __future__ import annotations

import csv
import math

import numpy as np
import pytest
import yaml

from sbp.analysis.optimal import shortest_path
from sbp.config import CONFIG_DIR, REPORTS_DIR
from sbp.core.types import Box, Problem
from sbp.env.generators import get_problem

DELTA = yaml.safe_load((CONFIG_DIR / "envs.yaml").read_text(encoding="utf-8"))["delta"]
TOL = 1e-6              # the absolute tolerance of check_result
RUNS = ["experiments/tables/main_runs.csv", "experiments/tables/paper_runs.csv",
        "ablation_delta/tables/runs.csv", "ablation_gamma/tables/runs.csv",
        "ablation_sampling/tables/runs.csv", "fcit_lite/tables/runs.csv",
        "scaling/tables/scaling.csv"]


def _shrunk(p: Problem, h: float) -> Problem:
    """The same map with every box shrunk by ``h`` on each side (vanished boxes dropped)."""
    boxes = [Box(b.lo + h, b.hi - h) for b in p.obstacles if np.all(b.hi - b.lo > 2 * h)]
    return Problem(p.name, p.dim, p.lo, p.hi, p.start, p.goal, p.goal_radius, boxes, p.seed)


def _costs(row: dict, c_star: float) -> list[float]:
    """Finite costs of one row: final cost, or cost at every checkpoint of an ablation."""
    out = [float(v) for k, v in row.items()
           if k in ("cost", "best_cost") or k.startswith("cost_")]
    out += [float(v) * c_star for k, v in row.items() if k.startswith("ratio_")]
    return [c for c in out if math.isfinite(c)]


@pytest.mark.parametrize("name", RUNS)
def test_no_cost_below_the_bound_of_the_shrunk_boxes(name):
    bounds: dict[tuple[str, float], tuple[float, float]] = {}
    checked = 0
    with open(REPORTS_DIR / name, encoding="utf-8", newline="") as fh:
        for row in csv.DictReader(fh):
            cls = row["instance"].split("_")[0]
            if cls == "C3":
                continue                              # exact c* is known in 2-D only
            key = (row["instance"], float(row.get("delta") or DELTA[cls]))
            if key not in bounds:
                p = get_problem(key[0])
                bounds[key] = shortest_path(_shrunk(p, key[1] / 2))[0], shortest_path(p)[0]
                assert bounds[key][0] < bounds[key][1]          # a weaker bound than c*
            low, c_star = bounds[key]
            for c in _costs(row, c_star):
                assert c >= low - TOL, f"{name}: {row['instance']} cost {c} < {low}"
                checked += 1
    assert checked > 0

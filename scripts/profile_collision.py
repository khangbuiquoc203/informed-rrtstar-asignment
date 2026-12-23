"""Where the time of a planner goes: collision checks, neighbour queries, tree, sampling, rest.

Each planner runs once per instance under cProfile with a fixed number of samples. A component
is a module of ``sbp``; its time is the cumulative time of the calls that ENTER the module from
outside it, so numpy work done on its behalf is included and nothing is counted twice inside
the module. The profiler slows short Python calls down, hence shares are indicative; the column
``wall_s`` is an unprofiled run with the same seed.

Planners whose module does not exist yet are skipped, and the script says so.

    python scripts/profile_collision.py          # writes reports/profiling/tables/profile.csv
"""

from __future__ import annotations

import cProfile
import csv
import importlib
import importlib.util
import pstats
from pathlib import Path

import numpy as np
import yaml

from sbp.config import CONFIG_DIR, SEED, part_dirs
from sbp.env.collision import CollisionChecker
from sbp.env.generators import get_problem

INSTANCES = ("C1_gap0.03_s100", "C2_w2_s100", "C3_d3_s100", "C3_d4_s100")
ETA = {"C1": 5.0, "C2": 5.0, "C3": 10.0}
# label -> (module, class, parameters, samples)
PLANNERS = {
    "RRTstar": ("sbp.planners.rrt_star", "RRTStar", lambda c: {"eta": ETA[c]}, 5000),
    "InformedRRTstar": ("sbp.planners.informed_rrt_star", "InformedRRTStar",
                        lambda c: {"eta": ETA[c]}, 5000),
    "FCITLite": ("sbp.extensions.fcit_lite", "FCITLite", lambda c: {}, 1000),
}
COMPONENTS = {"collision": "env/collision.py", "neighbours": "ds/kdtree.py",
              "tree": "planners/tree.py", "sampling": "sampling/informed.py"}


def entered(stats: pstats.Stats, module: str) -> float:
    """Seconds spent in calls from outside ``module`` (path suffix) to functions defined in it."""
    def inside(func: tuple) -> bool:
        return Path(func[0]).as_posix().endswith("sbp/" + module)

    return sum(edge[3] for func, (_, _, _, _, callers) in stats.stats.items() if inside(func)
               for caller, edge in callers.items() if not inside(caller))


def solve_time(stats: pstats.Stats) -> float:
    """Cumulative seconds of the outermost ``solve``.

    A subclass's ``solve`` may call its parent's (InformedRRTStar -> RRTStar); the cumulative
    time of the outer call already contains the inner one, so the largest is taken, not the sum.
    """
    return max(v[3] for f, v in stats.stats.items() if f[2] == "solve")


def profile(label: str, instance: str) -> dict:
    module, cls, params, n = PLANNERS[label]
    planner_cls = getattr(importlib.import_module(module), cls)
    c = instance.split("_")[0]
    delta = yaml.safe_load((CONFIG_DIR / "envs.yaml").read_text(encoding="utf-8"))["delta"][c]
    p = get_problem(instance)

    def build():
        return planner_cls(p, CollisionChecker(p, delta), np.random.default_rng(SEED), **params(c))

    wall = build().solve(max_samples=n)
    planner, prof = build(), cProfile.Profile()
    prof.enable()
    result = planner.solve(max_samples=n)
    prof.disable()
    stats = pstats.Stats(prof)
    total = solve_time(stats)
    row = {"planner": label, "instance": instance, "n_samples": result.n_samples,
           "n_nodes": result.n_nodes, "n_state_checks": result.n_state_checks,
           "wall_s": f"{wall.time_total:.3f}", "profiled_s": f"{total:.3f}"}
    shares = {k: entered(stats, m) / total for k, m in COMPONENTS.items()}
    shares["other"] = 1.0 - sum(shares.values())
    row.update({f"share_{k}": f"{v:.4f}" for k, v in shares.items()})
    return row


def main() -> None:
    rows = []
    for label, (module, *_) in PLANNERS.items():
        if importlib.util.find_spec(module) is None:
            print(f"skipped {label}: {module} does not exist yet")
            continue
        rows += [profile(label, name) for name in INSTANCES]
    tables, _ = part_dirs("profiling")
    with open(tables / "profile.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]), lineterminator="\n")
        w.writeheader()
        w.writerows(rows)
    for r in rows:
        print(r)


if __name__ == "__main__":
    main()

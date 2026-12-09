"""Feasibility certificates for every C3 instance (tune and report seeds, d = 3 and 4).

Writes reports/envs/tables/c3_certificates.csv (with ``min_clearance``, the exact smallest
distance from the certified path to any box) and prints the ``validated`` block to copy into
configs/envs.yaml. Deterministic except for the ``seconds`` column.

    python scripts/certify_c3.py
"""

from __future__ import annotations

import csv
import time

from sbp.config import part_dirs
from sbp.env import generators as gen
from sbp.env.certificate import certify, path_clearance

COLUMNS = ["problem", "dim", "seed", "certified", "n_cells", "upper_bound", "c_min", "ratio",
           "n_waypoints", "min_clearance", "seconds"]


def main() -> None:
    cfg = gen._load_config()["C3"]
    seeds = sorted(cfg["tune_seeds"]) + sorted(cfg["report_seeds"])
    rows, ok = [], {d: [] for d in cfg["dims"]}
    for d in cfg["dims"]:
        for s in seeds:
            p = gen.random_boxes(d, s)
            t = time.perf_counter()
            c = certify(p)
            sec = time.perf_counter() - t
            if c.certified:
                ok[d].append(s)
            rows.append({"problem": p.name, "dim": d, "seed": s, "certified": c.certified,
                         "n_cells": c.n_cells, "upper_bound": f"{c.length:.6f}",
                         "c_min": f"{p.c_min:.6f}", "ratio": f"{c.length / p.c_min:.6f}",
                         "n_waypoints": len(c.path),
                         "min_clearance": f"{path_clearance(p, c.path):.6f}" if c.certified else "",
                         "seconds": f"{sec:.3f}"})
    tables, _ = part_dirs("envs")
    with open(tables / "c3_certificates.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=COLUMNS, lineterminator="\n")
        w.writeheader()
        w.writerows(rows)
    n_ok = sum(len(v) for v in ok.values())
    print(f"certified {n_ok}/{len(rows)}")
    print("validated: {" + ", ".join(f"{d}: {v}" for d, v in ok.items()) + "}")


if __name__ == "__main__":
    main()

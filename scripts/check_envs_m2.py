"""Environment properties used in the report: closed-form c*, the C2 informed-set share and the
C3 obstacle density (prediction vs measurement).

Writes to reports/envs/tables/:
  cstar_closed_form.csv  every C1/C2 instance (tune + report) and maze2d: c*, length of the
                         corner path, and whether the path moved 1e-6 off the corners is valid
  c2_ellipse_share.csv   area of the informed ellipse E(c*) over the map area L^2
  c3_density.csv         occupied share predicted by an independent-box model vs meta.occupancy

    python scripts/check_envs_m2.py
"""

from __future__ import annotations

import csv
import math

import numpy as np

from sbp.config import part_dirs
from sbp.env import generators as gen
from sbp.env.certificate import segment_free
from sbp.env.collision import CollisionChecker
from sbp.env.cstar import closed_form_cstar, witness_path

MARGIN = 1e-6


def _write(path, rows):
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]), lineterminator="\n")
        w.writeheader()
        w.writerows(rows)


def _length(P):
    return float(np.linalg.norm(np.diff(P, axis=0), axis=1).sum())


def cstar_rows(names, delta):
    rows = []
    for n in names:
        p = gen.get_problem(n)
        c = closed_form_cstar(p)
        free = witness_path(p, MARGIN)
        chk = CollisionChecker(p, delta[p.meta["cls"]])
        valid = all(segment_free(p, free[i], free[i + 1]) and chk.is_motion_valid(free[i], free[i + 1])
                    for i in range(len(free) - 1))
        rows.append({"problem": n, "cls": p.meta["cls"], "cstar": f"{c:.9f}",
                     "corner_path_length": f"{_length(witness_path(p)):.9f}",
                     "c_min": f"{p.c_min:.6f}", "path_valid_with_margin": valid})
    return rows


def ellipse_rows(cfg):
    rows = []
    for s in sorted(cfg["tune_seeds"]) + sorted(cfg["report_seeds"]):
        for r in cfg["width_ratios"]:
            p = gen.center_block(r, s)
            c, L = closed_form_cstar(p), p.meta["L"]
            a, b = c / 2, math.sqrt(c * c - p.c_min ** 2) / 2
            rows.append({"seed": s, "width_ratio": r, "L": f"{L:.3f}", "block_w": f"{p.meta['block_w']:.6f}",
                         "cstar": f"{c:.6f}", "c_min": f"{p.c_min:.1f}",
                         "ellipse_area": f"{math.pi * a * b:.4f}", "share": f"{math.pi * a * b / L ** 2:.6f}"})
    return rows


def _p_cover_1d(x, a, b, n=4001):
    """P(a box side ~ U[a, b], lower corner ~ U[0, 100 - side] covers coordinate x)."""
    s = np.linspace(a, b, n)
    lo_min, lo_max = np.maximum(x - s, 0.0), np.minimum(x, 100.0 - s)
    return float(np.mean(np.clip(lo_max - lo_min, 0.0, None) / (100.0 - s)))


def density_rows(cfg):
    rows = []
    grid = np.linspace(0.0, 100.0, 201)
    for d in cfg["dims"]:
        m_boxes, (a, b) = gen.C3_SPEC[d]
        X = np.random.default_rng(0).uniform(0.0, 100.0, (4000, d))
        pc = np.array([_p_cover_1d(x, a, b) for x in grid])
        p_box = np.prod(np.interp(X, grid, pc), axis=1)   # sides drawn independently per axis
        probs = [gen.random_boxes(d, s) for s in sorted(cfg["tune_seeds"]) + sorted(cfg["report_seeds"])]
        kept = float(np.mean([p.meta["n_boxes_kept"] for p in probs]))
        occ = np.array([p.meta["occupancy"] for p in probs])
        rows.append({"dim": d, "boxes_drawn": m_boxes, "boxes_kept_mean": f"{kept:.2f}",
                     "predicted_all_boxes": f"{float(np.mean(1 - (1 - p_box) ** m_boxes)):.4f}",
                     "predicted_kept_boxes": f"{float(np.mean(1 - (1 - p_box) ** kept)):.4f}",
                     "measured_mean": f"{occ.mean():.4f}", "measured_min": f"{occ.min():.4f}",
                     "measured_max": f"{occ.max():.4f}"})
    return rows


def main() -> None:
    cfg = gen._load_config()
    names = [n for n in gen.list_problems("tune") + gen.list_problems("report")
             if n.startswith(("C1", "C2"))] + ["maze2d"]
    tables, _ = part_dirs("envs")
    cs = cstar_rows(names, cfg["delta"])
    _write(tables / "cstar_closed_form.csv", cs)
    _write(tables / "c2_ellipse_share.csv", ellipse_rows(cfg["C2"]))
    _write(tables / "c3_density.csv", density_rows(cfg["C3"]))
    print(f"closed-form c*: {sum(r['path_valid_with_margin'] for r in cs)}/{len(cs)} paths valid")


if __name__ == "__main__":
    main()

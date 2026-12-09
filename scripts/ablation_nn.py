"""Ablation A1: KDTree vs BruteForceNN (insert, nearest, radius) as n grows, d = 2 and 4.

Points are uniform in [0, 1]^d, inserted in random order (as a sampling planner does). The
radius query uses the RRT* shrinking-ball scale r = (log n / (n * V_d))^(1/d), so a query
returns about log n points (fewer near the boundary). Times are the median of REPEATS runs.

Writes reports/kdtree/tables/ablation_nn.csv and reports/kdtree/figures/ablation_nn.pdf.
With --depth it writes only reports/kdtree/tables/kdtree_depth.csv: the tree depth after
inserting n points in random order and sorted along x1 (no timing, deterministic).

    python scripts/ablation_nn.py            # timing table and figure
    python scripts/ablation_nn.py --depth    # depth table
"""

from __future__ import annotations

import csv
import math
import sys
import time

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

from sbp.config import SEED, part_dirs  # noqa: E402
from sbp.ds.kdtree import BruteForceNN, KDTree  # noqa: E402

NS = (1_000, 2_000, 3_000, 5_000, 10_000, 30_000, 100_000)
DIMS = (2, 4)
N_QUERIES = 1_000
REPEATS = 3
STRUCTURES = {"kdtree": KDTree, "brute": BruteForceNN}


def unit_ball_volume(d: int) -> float:
    return math.pi ** (d / 2) / math.gamma(d / 2 + 1)


def measure(cls, P: np.ndarray, Q: np.ndarray, r: float) -> dict:
    t = time.perf_counter()
    s = cls(P.shape[1])
    for x in P:
        s.insert(x)
    insert = (time.perf_counter() - t) / len(P)
    t = time.perf_counter()
    for q in Q:
        s.nearest(q)
    nearest = (time.perf_counter() - t) / len(Q)
    t = time.perf_counter()
    counts = [len(s.radius(q, r)) for q in Q]
    radius = (time.perf_counter() - t) / len(Q)
    return {"insert": insert, "nearest": nearest, "radius": radius, "neigh": float(np.mean(counts))}


def main() -> None:
    rows = []
    for d in DIMS:
        for n in NS:
            rng = np.random.default_rng([SEED, d, n])
            P, Q = rng.random((n, d)), rng.random((N_QUERIES, d))
            r = (math.log(n) / (n * unit_ball_volume(d))) ** (1 / d)
            for name, cls in STRUCTURES.items():
                runs = [measure(cls, P, Q, r) for _ in range(REPEATS)]
                med = {k: float(np.median([m[k] for m in runs])) for k in runs[0]}
                rows.append({"n": n, "d": d, "structure": name, "radius_r": f"{r:.6g}",
                             "log_n": f"{math.log(n):.3f}",
                             "insert_us_per_point": f"{med['insert'] * 1e6:.3f}",
                             "nearest_us": f"{med['nearest'] * 1e6:.3f}",
                             "radius_us": f"{med['radius'] * 1e6:.3f}",
                             "mean_neighbours": f"{med['neigh']:.3f}"})
                print(f"d={d} n={n:>6} {name:6s} nearest {med['nearest'] * 1e6:8.1f} us  "
                      f"radius {med['radius'] * 1e6:8.1f} us  insert {med['insert'] * 1e6:6.2f} us")
    tables, figures = part_dirs("kdtree")
    with open(tables / "ablation_nn.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]), lineterminator="\n")
        w.writeheader()
        w.writerows(rows)
    plot(rows, figures / "ablation_nn.pdf")


def depth_table() -> None:
    """Depth (internal nodes on the longest path) of KDTree(leaf_size=32): random insertion
    order vs points sorted along x1, the worst order for a split that always used x1."""
    rows = []
    for d in DIMS:
        for n in (1_000, 10_000, 20_000, 100_000):
            P = np.random.default_rng([SEED, d, n, 1]).random((n, d))
            for order, Q in (("random", P), ("sorted_x1", P[np.argsort(P[:, 0])])):
                t = KDTree(d)
                for x in Q:
                    t.insert(x)
                rows.append({"n": n, "d": d, "order": order, "leaf_size": t.leaf_size,
                             "depth": t._depth(), "log2_n_over_leaf": f"{math.log2(n / t.leaf_size):.2f}"})
    tables, _ = part_dirs("kdtree")
    with open(tables / "kdtree_depth.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]), lineterminator="\n")
        w.writeheader()
        w.writerows(rows)
    for r in rows:
        print(r)


def plot(rows: list[dict], path) -> None:
    fig, axes = plt.subplots(1, len(DIMS), figsize=(10, 4), sharey=True)
    styles = {"kdtree": "-o", "brute": "--s"}
    for ax, d in zip(axes, DIMS):
        for name in STRUCTURES:
            sel = [r for r in rows if r["d"] == d and r["structure"] == name]
            n = np.array([r["n"] for r in sel], dtype=float)
            ax.loglog(n, [float(r["nearest_us"]) for r in sel], styles[name], label=f"{name} nearest")
            ax.loglog(n, [float(r["radius_us"]) for r in sel], styles[name], alpha=0.5,
                      label=f"{name} radius")
        n = np.array(NS, dtype=float)
        ref = [float(r["nearest_us"]) for r in rows if r["d"] == d and r["structure"] == "brute"][0]
        ax.loglog(n, ref * n / n[0], ":", color="gray", label="∝ n")
        ax.loglog(n, ref * np.log(n) / np.log(n[0]) / 4, "-.", color="gray", label="∝ log n")
        ax.set_title(f"d = {d}")
        ax.set_xlabel("n (points in the structure)")
        ax.grid(True, which="both", alpha=0.3)
    axes[0].set_ylabel("time per query (µs)")
    axes[-1].legend(fontsize=7)
    fig.tight_layout()
    fig.savefig(path, metadata={"CreationDate": None})
    plt.close(fig)


if __name__ == "__main__":
    depth_table() if "--depth" in sys.argv[1:] else main()

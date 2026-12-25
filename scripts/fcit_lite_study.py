"""FCITLite on the three environment classes: anytime cost, laziness and time.

Instances are report instances (seed >= 100); batch_size is the planner's default, not tuned.

- runs.csv: RUNS runs per instance with MAX_SAMPLES sampler calls each; cost read from the
  trace at every checkpoint of CHECKPOINTS (inf before the first solution).
- anytime.csv: success rate, median and quartiles of cost / reference per checkpoint. The
  reference is c* (closed form) on C1, C2 and the lower bound c_min on C3.
- lazy.csv: on the same LAZY_SAMPLES states, motion and state checks of the lazy search and of
  checking every edge of the complete graph once.

    python scripts/fcit_lite_study.py [--workers N]
    python scripts/fcit_lite_study.py --plot      # only redraw the figure from anytime.csv

Everything except the columns named ``*_s`` is deterministic.
"""

from __future__ import annotations

import argparse
import csv
import math
from concurrent.futures import ProcessPoolExecutor

import numpy as np
import yaml

from sbp.analysis import figstyle as F
from sbp.analysis.stats import median_iqr
from sbp.analysis.tables import read_csv
from sbp.config import CONFIG_DIR, SEED, part_dirs
from sbp.core.types import Problem, check_result
from sbp.env.collision import CollisionChecker
from sbp.env.cstar import closed_form_cstar
from sbp.env.generators import get_problem
from sbp.extensions.fcit_lite import FCITLite

INSTANCES = ("C1_gap0.03_s100", "C2_w2_s100", "C3_d3_s100", "C3_d4_s100")
RUNS = 50
CHECKPOINTS = (200, 400, 700, 1000)     # the first batch needs more than 100 draws
MAX_SAMPLES = CHECKPOINTS[-1]
LAZY_SAMPLES = 300
DELTAS = yaml.safe_load((CONFIG_DIR / "envs.yaml").read_text(encoding="utf-8"))["delta"]


def make(name: str, run: int) -> FCITLite:
    p = get_problem(name)
    rng = np.random.default_rng([SEED, INSTANCES.index(name), run])
    return FCITLite(p, CollisionChecker(p, DELTAS[name.split("_")[0]]), rng)


def reference(p: Problem) -> tuple[float, str]:
    return (p.c_min, "c_min") if p.name.startswith("C3") else (closed_form_cstar(p), "c*")


def one_run(job: tuple[str, int]) -> dict:
    name, run = job
    pl = make(name, run)
    r = pl.solve(max_samples=MAX_SAMPLES)
    bad = check_result(r, pl.problem)
    if bad:
        raise RuntimeError(f"{name} run {run}: {bad}")
    row = {"instance": name, "run": run, "success": int(r.success), "checks_first": r.checks_first,
           "n_nodes": r.n_nodes, "edges_checked": r.extra["edges_checked"],
           "n_state_checks": r.n_state_checks, "t_first_s": f"{r.t_first:.4f}",
           "time_total_s": f"{r.time_total:.3f}"}
    for n in CHECKPOINTS:
        row[f"cost_{n}"] = repr(min((c for _, s, _, c in r.trace if s <= n), default=math.inf))
    return row


def anytime(rows: list[dict]) -> list[dict]:
    out = []
    for name in INSTANCES:
        ref, kind = reference(get_problem(name))
        sel = [r for r in rows if r["instance"] == name]
        for n in CHECKPOINTS:
            q = np.array([float(r[f"cost_{n}"]) for r in sel]) / ref
            med, q1, q3 = median_iqr(q)
            out.append({"instance": name, "reference": kind, "n_samples": n, "runs": len(sel),
                        "success": int(np.isfinite(q).sum()), "ratio_q1": f"{q1:.6f}",
                        "ratio_median": f"{med:.6f}", "ratio_q3": f"{q3:.6f}"})
    return out


def lazy(name: str) -> dict:
    pl = make(name, 0)
    r = pl.solve(max_samples=LAZY_SAMPLES)
    X, n = pl.states, len(pl.states)
    i, j = np.triu_indices(n, 1)
    chk = CollisionChecker(pl.problem, pl.checker.delta)
    chk.is_motion_valid_batch(X[i], X[j])
    return {"instance": name, "n_samples": r.n_samples, "vertices": n, "edges_graph": len(i),
            "edges_checked": r.extra["edges_checked"], "state_checks_lazy": r.n_state_checks,
            "state_checks_all_edges": chk.n_state_checks}


def write(path, rows: list[dict]) -> None:
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]), lineterminator="\n")
        w.writeheader()
        w.writerows(rows)


def plot(rows: list[dict], path) -> None:
    fig, axes = F.figure(2, 2, height=3.6, sharex=True)
    for ax, name in zip(axes.flat, INSTANCES):
        sel = [r for r in rows if r["instance"] == name]
        x = [r["n_samples"] for r in sel]
        q1, med, q3 = (np.array([r[k] for r in sel]) for k in ("ratio_q1", "ratio_median", "ratio_q3"))
        ax.plot(x, med, "-o", ms=3, color=F.INK, label=f"trung vị của {sel[0]['runs']} lần chạy")
        ax.fill_between(x, q1, q3, color=F.INK, alpha=0.15, lw=0, label="tứ phân vị 1 đến 3")
        ax.axhline(1.0, ls=":", lw=1, color=F.MUTED)
        ax.set(title=F.title(name),
               ylabel=F.cost_label("cstar" if sel[0]["reference"] == "c*" else "c_min"))
        F.comma(ax, "y")
    for ax in axes[-1]:
        ax.set_xlabel("số mẫu đã rút")
    F.legend_above(fig, axes[0, 0], ncol=2)
    F.save(fig, path)
    F.close(fig)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--workers", type=int, default=4)
    ap.add_argument("--plot", action="store_true", help="only redraw the figure from anytime.csv")
    args = ap.parse_args()
    tables, figures = part_dirs("fcit_lite")
    if args.plot:
        plot(read_csv(tables / "anytime.csv"), figures / "fcit_lite_anytime.pdf")
        return
    jobs = [(name, run) for name in INSTANCES for run in range(RUNS)]
    with ProcessPoolExecutor(args.workers) as ex:
        rows = list(ex.map(one_run, jobs))
    summary = anytime(rows)
    write(tables / "runs.csv", rows)
    write(tables / "anytime.csv", summary)
    write(tables / "lazy.csv", [lazy(name) for name in INSTANCES])
    plot(read_csv(tables / "anytime.csv"), figures / "fcit_lite_anytime.pdf")
    for r in summary:
        print(r)


if __name__ == "__main__":
    main()

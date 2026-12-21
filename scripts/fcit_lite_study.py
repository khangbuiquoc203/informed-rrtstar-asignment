"""FCITLite on the three environment classes: anytime cost, laziness and time.

Instances are report instances (seed >= 100); batch_size is the planner's default, not tuned.

- runs.csv: RUNS runs per instance with MAX_SAMPLES sampler calls each; cost read from the
  trace at every checkpoint of CHECKPOINTS (inf before the first solution).
- anytime.csv: success rate, median and quartiles of cost / reference per checkpoint. The
  reference is c* (closed form) on C1, C2 and the lower bound c_min on C3.
- lazy.csv: on the same LAZY_SAMPLES states, motion and state checks of the lazy search and of
  checking every edge of the complete graph once.

    python scripts/fcit_lite_study.py [--workers N]

Everything except the columns named ``*_s`` is deterministic.
"""

from __future__ import annotations

import argparse
import csv
import math
from concurrent.futures import ProcessPoolExecutor

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import yaml  # noqa: E402

from sbp.config import CONFIG_DIR, SEED, part_dirs  # noqa: E402
from sbp.core.types import Problem, check_result  # noqa: E402
from sbp.env.collision import CollisionChecker  # noqa: E402
from sbp.env.cstar import closed_form_cstar  # noqa: E402
from sbp.env.generators import get_problem  # noqa: E402
from sbp.extensions.fcit_lite import FCITLite  # noqa: E402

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
            q1, med, q3 = np.quantile(q, (0.25, 0.5, 0.75), method="higher")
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
    fig, axes = plt.subplots(1, len(INSTANCES), figsize=(12, 3.2))
    for ax, name in zip(axes, INSTANCES):
        sel = [r for r in rows if r["instance"] == name]
        x = [r["n_samples"] for r in sel]
        q1, med, q3 = (np.array([float(r[k]) for r in sel])
                       for k in ("ratio_q1", "ratio_median", "ratio_q3"))
        ax.plot(x, med, "-o", ms=3, color="tab:orange", label="median")
        ax.fill_between(x, q1, q3, color="tab:orange", alpha=0.3, label="IQR")
        ax.axhline(1.0, ls="--", lw=0.8, color="gray")
        ax.set_title(name, fontsize=9)
        ax.set_xlabel("samples drawn")
        ax.set_ylabel(f"cost / {sel[0]['reference']}")
        ax.grid(True, alpha=0.3)
    axes[0].legend(fontsize=7)
    fig.text(0.5, 0.005, f"FCITLite, {RUNS} runs per instance, base seed {SEED}", ha="center", fontsize=7)
    fig.tight_layout(rect=(0, 0.03, 1, 1))
    fig.savefig(path, metadata={"CreationDate": None})
    plt.close(fig)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--workers", type=int, default=4)
    args = ap.parse_args()
    jobs = [(name, run) for name in INSTANCES for run in range(RUNS)]
    with ProcessPoolExecutor(args.workers) as ex:
        rows = list(ex.map(one_run, jobs))
    tables, figures = part_dirs("fcit_lite")
    summary = anytime(rows)
    write(tables / "runs.csv", rows)
    write(tables / "anytime.csv", summary)
    write(tables / "lazy.csv", [lazy(name) for name in INSTANCES])
    plot(summary, figures / "fcit_lite_anytime.pdf")
    for r in summary:
        print(r)


if __name__ == "__main__":
    main()

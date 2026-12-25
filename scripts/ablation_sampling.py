"""Ablation A3: Informed RRT* with direct, rejection, auto and uniform sampling (= RRT*).

Every mode runs with the same seeds and number of samples on report instances of C2 and C3, so
the runs of one seed share the tree up to the first solution and are paired.

- runs.csv: one row per run: cost at every checkpoint, internal draws, checks, time.
- summary.csv: per instance and mode: median and quartiles of cost / reference, draws per
  informed sample, median time; Wilcoxon signed-rank test of the final cost against ``uniform``
  (two-sided, Holm-corrected over the rows of the table).

    python scripts/ablation_sampling.py [--workers N] [--runs R]
    python scripts/ablation_sampling.py --plot      # only redraw the figure from runs.csv

Everything except the columns named ``*_s`` is deterministic. Times are measured while
``workers`` processes run in parallel.
"""

from __future__ import annotations

import argparse
import csv
import math
from concurrent.futures import ProcessPoolExecutor

import numpy as np
import yaml
from scipy import stats

from sbp.analysis import figstyle as F
from sbp.analysis.stats import median_iqr
from sbp.analysis.tables import read_csv
from sbp.config import CONFIG_DIR, SEED, part_dirs
from sbp.core.types import check_result
from sbp.env.collision import CollisionChecker
from sbp.env.cstar import closed_form_cstar
from sbp.env.generators import get_problem
from sbp.planners.informed_rrt_star import InformedRRTStar

INSTANCES = ("C2_w2_s100", "C2_w6_s100", "C3_d3_s100", "C3_d4_s100")
MODES = ("uniform", "direct", "rejection", "auto")
ETA = {"C2": 5.0, "C3": 10.0}
RUNS = 50
CHECKPOINTS = (500, 1000, 2000, 3500, 5000)
DELTAS = yaml.safe_load((CONFIG_DIR / "envs.yaml").read_text(encoding="utf-8"))["delta"]
# mode -> (name, colour, line style): uniform sampling is RRT*
STYLE = {"uniform": ("uniform (RRT*)", F.BLUE, "-"), "direct": ("direct", F.ORANGE, "-"),
         "rejection": ("rejection", F.GREEN, "--"), "auto": ("auto", F.VIOLET, ":")}


def one_run(job: tuple[str, str, int]) -> dict:
    name, mode, run = job
    p, cls = get_problem(name), name.split("_")[0]
    rng = np.random.default_rng([SEED, INSTANCES.index(name), run])      # same for every mode
    r = InformedRRTStar(p, CollisionChecker(p, DELTAS[cls]), rng, mode=mode,
                        eta=ETA[cls]).solve(max_samples=CHECKPOINTS[-1])
    bad = check_result(r, p)
    if bad:
        raise RuntimeError(f"{name} {mode} run {run}: {bad}")
    first = r.trace[0][1] if r.success else r.n_samples
    row = {"instance": name, "mode": mode, "run": run, "success": int(r.success),
           "samples_first": first if r.success else -1, "informed_samples": r.n_samples - first,
           "sampler_draws": r.extra["sampler_draws"], "n_state_checks": r.n_state_checks,
           "time_total_s": f"{r.time_total:.3f}"}
    for n in CHECKPOINTS:
        row[f"cost_{n}"] = repr(min((c for _, s, _, c in r.trace if s <= n), default=math.inf))
    return row


def holm(p: list[float]) -> list[float]:
    """Holm step-down adjusted p-values."""
    order, out, worst = np.argsort(p), [0.0] * len(p), 0.0
    for rank, i in enumerate(order):
        worst = max(worst, min(1.0, (len(p) - rank) * p[i]))
        out[i] = worst
    return out


def paired_p(a: np.ndarray, b: np.ndarray) -> float:
    """Two-sided Wilcoxon signed-rank p-value; pairs that both failed count as ties."""
    both = np.isinf(a) & np.isinf(b)
    d = np.clip(np.where(both, 0.0, a) - np.where(both, 0.0, b), -1e300, 1e300)
    return 1.0 if not d.any() else float(stats.wilcoxon(d).pvalue)


def summarise(rows: list[dict]) -> list[dict]:
    out, final, tests = [], f"cost_{CHECKPOINTS[-1]}", []
    for name in INSTANCES:
        p = get_problem(name)
        ref = p.c_min if name.startswith("C3") else closed_form_cstar(p)
        cost = {m: np.array([float(r[final]) for r in rows if (r["instance"], r["mode"]) == (name, m)])
                for m in MODES}
        for m in MODES:
            sel = [r for r in rows if (r["instance"], r["mode"]) == (name, m)]
            informed = sum(int(r["informed_samples"]) for r in sel)
            draws = sum(int(r["sampler_draws"]) for r in sel)
            med, q1, q3 = median_iqr(cost[m] / ref)
            row = {"instance": name, "mode": m, "runs": len(sel),
                   "success": sum(int(r["success"]) for r in sel),
                   "ratio_median": f"{med:.6f}", "ratio_q1": f"{q1:.6f}", "ratio_q3": f"{q3:.6f}",
                   "draws_per_informed_sample": f"{draws / informed:.3f}" if m != "uniform" and informed else "",
                   "time_median_s": f"{np.median([float(r['time_total_s']) for r in sel]):.3f}",
                   "p_holm_vs_uniform": ""}
            if m != "uniform":
                tests.append((row, paired_p(cost[m], cost["uniform"])))
            out.append(row)
    for (row, _), p_adj in zip(tests, holm([p for _, p in tests])):
        row["p_holm_vs_uniform"] = f"{p_adj:.3g}"
    return out


def plot(rows: list[dict], path) -> None:
    fig, axes = F.figure(2, 2, height=3.7, sharex=True)
    for ax, name in zip(axes.flat, INSTANCES):
        p = get_problem(name)
        c3 = name.startswith("C3")
        ref = p.c_min if c3 else closed_form_cstar(p)
        for m in MODES:
            sel = [r for r in rows if (r["instance"], r["mode"]) == (name, m)]
            med = [median_iqr([float(r[f"cost_{n}"]) / ref for r in sel])[0] for n in CHECKPOINTS]
            text, col, ls = STYLE[m]
            ax.plot(CHECKPOINTS, med, ls, marker="o", ms=3, color=col, label=text)
        ax.set(title=F.title(name), ylabel=F.cost_label("c_min" if c3 else "cstar"))
        F.fixed_ticks(ax.xaxis, CHECKPOINTS)
        F.comma(ax, "y")
    for ax in axes[-1]:
        ax.set_xlabel("số mẫu")
    F.legend_above(fig, axes[0, 0], ncol=4)
    F.save(fig, path)
    F.close(fig)


def write(path, rows: list[dict]) -> None:
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]), lineterminator="\n")
        w.writeheader()
        w.writerows(rows)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--workers", type=int, default=4)
    ap.add_argument("--runs", type=int, default=RUNS)
    ap.add_argument("--plot", action="store_true", help="only redraw the figure from runs.csv")
    args = ap.parse_args()
    tables, figures = part_dirs("ablation_sampling")
    if args.plot:
        plot(read_csv(tables / "runs.csv"), figures / "ablation_sampling.pdf")
        return
    jobs = [(name, mode, run) for name in INSTANCES for mode in MODES for run in range(args.runs)]
    with ProcessPoolExecutor(args.workers) as ex:
        rows = list(ex.map(one_run, jobs))
    summary = summarise(rows)
    write(tables / "runs.csv", rows)
    write(tables / "summary.csv", summary)
    plot(rows, figures / "ablation_sampling.pdf")
    for r in summary:
        print(r)


if __name__ == "__main__":
    main()

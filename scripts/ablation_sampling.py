"""Ablation A3: Informed RRT* with direct, rejection, auto and uniform sampling (= RRT*).

Every mode runs with the same seeds and number of samples on report instances of C2 and C3, so
the runs of one seed share the tree up to the first solution and are paired.

- runs.csv: one row per run: cost at every checkpoint, internal draws, checks, time.
- summary.csv: per instance and mode: median cost / reference, draws per informed sample,
  median time; Wilcoxon signed-rank test of the final cost against ``uniform`` (two-sided,
  Holm-corrected over the rows of the table).

    python scripts/ablation_sampling.py [--workers N] [--runs R]

Everything except the columns named ``*_s`` is deterministic. Times are measured while
``workers`` processes run in parallel.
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
from scipy import stats  # noqa: E402

from sbp.config import CONFIG_DIR, SEED, part_dirs  # noqa: E402
from sbp.core.types import check_result  # noqa: E402
from sbp.env.collision import CollisionChecker  # noqa: E402
from sbp.env.cstar import closed_form_cstar  # noqa: E402
from sbp.env.generators import get_problem  # noqa: E402
from sbp.planners.informed_rrt_star import InformedRRTStar  # noqa: E402

INSTANCES = ("C2_w2_s100", "C2_w6_s100", "C3_d3_s100", "C3_d4_s100")
MODES = ("uniform", "direct", "rejection", "auto")
ETA = {"C2": 5.0, "C3": 10.0}
RUNS = 50
CHECKPOINTS = (500, 1000, 2000, 3500, 5000)
DELTAS = yaml.safe_load((CONFIG_DIR / "envs.yaml").read_text(encoding="utf-8"))["delta"]
STYLE = {"uniform": ("black", "-"), "direct": ("tab:blue", "-"), "rejection": ("tab:green", "--"),
         "auto": ("tab:purple", ":")}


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
            row = {"instance": name, "mode": m, "runs": len(sel),
                   "success": sum(int(r["success"]) for r in sel),
                   "ratio_median": f"{np.quantile(cost[m], 0.5, method='higher') / ref:.6f}",
                   "draws_per_informed_sample": f"{draws / informed:.3f}" if m != "uniform" and informed else "",
                   "time_median_s": f"{np.median([float(r['time_total_s']) for r in sel]):.3f}",
                   "p_holm_vs_uniform": ""}
            if m != "uniform":
                tests.append((row, paired_p(cost[m], cost["uniform"])))
            out.append(row)
    for (row, _), p_adj in zip(tests, holm([p for _, p in tests])):
        row["p_holm_vs_uniform"] = f"{p_adj:.3g}"
    return out


def plot(rows: list[dict], runs: int, path) -> None:
    fig, axes = plt.subplots(1, len(INSTANCES), figsize=(12, 3.2))
    for ax, name in zip(axes, INSTANCES):
        p = get_problem(name)
        c3 = name.startswith("C3")
        ref = p.c_min if c3 else closed_form_cstar(p)
        for m in MODES:
            sel = [r for r in rows if (r["instance"], r["mode"]) == (name, m)]
            med = [np.quantile([float(r[f"cost_{n}"]) for r in sel], 0.5, method="higher") / ref
                   for n in CHECKPOINTS]
            ax.plot(CHECKPOINTS, med, STYLE[m][1], color=STYLE[m][0], label=m)
        ax.set_title(name, fontsize=9)
        ax.set_xlabel("samples")
        ax.set_ylabel(f"median cost / {'c_min' if c3 else 'c*'}")
        ax.grid(True, alpha=0.3)
    axes[0].legend(fontsize=7)
    fig.text(0.5, 0.005, f"{runs} runs per instance and mode, base seed {SEED}", ha="center", fontsize=7)
    fig.tight_layout(rect=(0, 0.03, 1, 1))
    fig.savefig(path, metadata={"CreationDate": None})
    plt.close(fig)


def write(path, rows: list[dict]) -> None:
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]), lineterminator="\n")
        w.writeheader()
        w.writerows(rows)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--workers", type=int, default=4)
    ap.add_argument("--runs", type=int, default=RUNS)
    args = ap.parse_args()
    jobs = [(name, mode, run) for name in INSTANCES for mode in MODES for run in range(args.runs)]
    with ProcessPoolExecutor(args.workers) as ex:
        rows = list(ex.map(one_run, jobs))
    tables, figures = part_dirs("ablation_sampling")
    summary = summarise(rows)
    write(tables / "runs.csv", rows)
    write(tables / "summary.csv", summary)
    plot(rows, args.runs, figures / "ablation_sampling.pdf")
    for r in summary:
        print(r)


if __name__ == "__main__":
    main()

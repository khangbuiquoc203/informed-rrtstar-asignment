"""Ablation A2: the connection radius of RRT* (gamma, exponent of r_n, k-nearest, no rewiring).

The radius is r_n = min(gamma (log n / n)^e, eta). Theorem 38 of Karaman & Frazzoli asks for
gamma > gamma* = (2 (1 + 1/d) mu(X_free) / zeta_d)^(1/d) and e = 1/d. This script varies one
design choice at a time around the default (gamma = 1.1 gamma*, e = 1/d, radius mode, rewiring
on), with gamma* computed from a Monte Carlo estimate of mu(X_free) (estimate_free_volume,
2*10^5 points, fixed seed). eta is OMPL's default 0.2 |hi - lo| so that the cap rarely binds
and gamma really changes the radius (with eta = 5 the radius is capped for n <= 5000 on C2).

Configurations (all with 30 paired runs and 5 000 samples per instance)
    gamma factor 0.25, 0.5, 1.0, 1.1 (default), 2, 4      exponent 1/d
    exponent 1/(2d), 1/(d+1) (Solovey et al. 2020) and 2/d gamma = 1.1 gamma*
    k-nearest (k = ceil(1.1 e (1 + 1/d) log n))
    RRT (no choose-parent, no rewiring)

    python scripts/ablation_gamma.py [--workers N] [--runs R]
    python scripts/ablation_gamma.py --summary

Outputs reports/ablation_gamma/{tables/runs.csv, summary.csv, tests.csv,
figures/figA2_gamma.pdf, summary.md}. Every column except ``time_s`` is deterministic.
"""

from __future__ import annotations

import argparse
import math
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from _summary import Part, md_table
from sbp.analysis import figstyle as F
from sbp.analysis import tables as T
from sbp.analysis.metrics import cost_at  # noqa: E402
from sbp.analysis.optimal import reference_cost  # noqa: E402
from sbp.analysis.stats import holm, mann_whitney, median_ci, median_iqr  # noqa: E402
from sbp.bench.runner import run_seed  # noqa: E402
from sbp.config import LATEX_DIR, SEED, part_dirs  # noqa: E402
from sbp.env.collision import CollisionChecker  # noqa: E402
from sbp.env.generators import get_problem  # noqa: E402
from sbp.planners.rrt_star import RRTStar, estimate_free_volume, gamma_threshold  # noqa: E402

INSTANCES = {"C2_w4_s100": 0.5, "C3_d3_s100": 1.0}          # instance -> delta
RUNS = 30
SAMPLES = 5000
CHECKPOINTS = (250, 500, 1000, 2000, 5000)
DEFAULT = "γ = 1.1γ*"
# label -> function(d) -> RRTStar keyword arguments (gamma factor is applied to gamma*)
CONFIGS = {
    "γ = 0.25γ*": lambda d: {"factor": 0.25},
    "γ = 0.5γ*": lambda d: {"factor": 0.5},
    "γ = 1.0γ*": lambda d: {"factor": 1.0},
    DEFAULT: lambda d: {"factor": 1.1},
    "γ = 2γ*": lambda d: {"factor": 2.0},
    "γ = 4γ*": lambda d: {"factor": 4.0},
    "e = 1/(2d)": lambda d: {"factor": 1.1, "radius_exponent": 1.0 / (2 * d)},
    "e = 1/(d+1)": lambda d: {"factor": 1.1, "radius_exponent": 1.0 / (d + 1)},
    "e = 2/d": lambda d: {"factor": 1.1, "radius_exponent": 2.0 / d},
    "k-nearest": lambda d: {"factor": 1.1, "neighbours": "knn"},
    "RRT (no rewire)": lambda d: {"factor": 1.1, "rewire": False},
}
P = Part("ablation_gamma", "`scripts/ablation_gamma.py`")


def free_volume(name: str) -> tuple[float, float]:
    return estimate_free_volume(get_problem(name), np.random.default_rng([SEED, 7]), 200_000)


def one_run(job: tuple[str, str, int, float]) -> dict:
    name, label, run, mu = job
    p = get_problem(name)
    kw = CONFIGS[label](p.dim)
    factor = kw.pop("factor")
    gamma = factor * gamma_threshold(p.dim, mu)
    pl = RRTStar(p, CollisionChecker(p, INSTANCES[name]), np.random.default_rng(run_seed(name, run)),
                 gamma=gamma, **kw)
    r = pl.solve(max_samples=SAMPLES)
    ref = reference_cost(p)[0]
    row = {"instance": name, "config": label, "run": run, "success": int(r.success),
           "gamma": gamma, "eta": pl.eta, "n_state_checks": r.n_state_checks,
           "near_per_iter": pl.n_near_total / max(r.n_samples, 1), "rewires": r.extra["n_rewires"],
           "radius_final": r.extra["radius_final"] if r.extra["radius_final"] is not None else math.nan,
           "time_s": round(r.time_total, 4)}
    for n in CHECKPOINTS:
        row[f"ratio_{n}"] = cost_at(r.trace, n, axis=1) / ref
    return row


def summarise(rows: list[dict]) -> tuple[list[dict], list[dict]]:
    out, tests = [], []
    for name in INSTANCES:
        base = [r for r in rows if r["instance"] == name and r["config"] == DEFAULT]
        for label in CONFIGS:
            sel = [r for r in rows if r["instance"] == name and r["config"] == label]
            row = {"instance": name, "config": label, "runs": len(sel),
                   "success": sum(r["success"] for r in sel), "gamma": sel[0]["gamma"],
                   "eta": sel[0]["eta"], "radius_final_med": float(np.median([r["radius_final"] for r in sel])),
                   "near_per_iter_med": float(np.median([r["near_per_iter"] for r in sel])),
                   "checks_med": float(np.median([r["n_state_checks"] for r in sel])),
                   "time_med": float(np.median([r["time_s"] for r in sel]))}
            for n in CHECKPOINTS:
                vals = [r[f"ratio_{n}"] for r in sel]
                lo, hi = median_ci(vals)
                row.update({f"ratio_{n}_med": median_iqr(vals)[0], f"ratio_{n}_ci_lo": lo,
                            f"ratio_{n}_ci_hi": hi})
            out.append(row)
            if label != DEFAULT:
                for metric in (f"ratio_{SAMPLES}", "n_state_checks", "time_s"):
                    p, A = mann_whitney([r[metric] for r in sel], [r[metric] for r in base])
                    tests.append({"instance": name, "config": label, "metric": metric,
                                  "p": p, "A": A})
    for t, pa in zip(tests, holm([t["p"] for t in tests])):
        t["p_holm"] = pa
    return out, tests


def plot(summary: list[dict], path) -> None:
    """Shades of blue: gamma from small to large; other colours: one other choice each."""
    gammas = [c for c in CONFIGS if c.startswith("γ")]
    style = {c: {"color": col, "ls": "-", "marker": "o", "label": c.replace(".", ",")}
             for c, col in zip(gammas, F.BLUES, strict=True)}
    style[DEFAULT].update(lw=2.2)
    for c, col, marker, text in (
            ("e = 1/(2d)", F.GOLD, "s", r"$e = 1/(2d)$"),
            ("e = 1/(d+1)", F.GREEN, "s", r"$e = 1/(d+1)$"),
            ("e = 2/d", F.PINK, "s", r"$e = 2/d$"),
            ("k-nearest", F.AQUA, "^", r"$k$ láng giềng gần nhất"),
            ("RRT (no rewire)", F.ORANGE, "D", "RRT")):
        style[c] = {"color": col, "ls": "--", "marker": marker, "label": text}
    fig, axes = F.figure(1, len(INSTANCES), height=3.0)
    for ax, name in zip(axes[0], INSTANCES):
        for c in CONFIGS:
            (r,) = [r for r in summary if r["instance"] == name and r["config"] == c]
            y = [r[f"ratio_{n}_med"] for n in CHECKPOINTS]
            ax.plot(CHECKPOINTS, [np.nan if math.isinf(v) else v for v in y], ms=3, **style[c])
        ax.set(xscale="log", xlabel="số mẫu", title=F.title(name),
               ylabel=F.cost_label("cstar" if name.startswith("C2") else "c_min"))
        F.fixed_ticks(ax.xaxis, CHECKPOINTS)
        F.comma(ax, "y")
    F.legend_above(fig, axes[0, 0], ncol=4)
    F.save(fig, path)
    F.close(fig)


def write_tex(out: Path) -> None:
    """ablation_gamma_macros.tex: numbers quoted in Section 4 (A2) and Section 5."""
    s, tests = T.read_csv(P.tables / "summary.csv"), T.read_csv(P.tables / "tests.csv")
    vol = T.read_csv(P.tables / "free_volume.csv")
    codes = {"C2_w4_s100": "CTwo", "C3_d3_s100": "CThree"}
    names = {"γ = 0.25γ*": "Quarter", "γ = 0.5γ*": "Half", "γ = 1.0γ*": "One", DEFAULT: "Def",
             "γ = 2γ*": "Two", "γ = 4γ*": "Four", "e = 1/(2d)": "SlowExp",
             "e = 1/(d+1)": "SoloveyExp", "e = 2/d": "FastExp",
             "k-nearest": "Knn", "RRT (no rewire)": "RRT"}
    mac = {"GammaRuns": str(s[0]["runs"])}
    for r in s:
        k = names[r["config"]] + codes[r["instance"]]
        mac[f"GRatio{k}"] = T.vn(r[f"ratio_{SAMPLES}_med"], ".4f")
        mac[f"GChecks{k}"] = T.vn(r["checks_med"], ".0f")
        mac[f"GNear{k}"] = T.vn(r["near_per_iter_med"], ".1f")
        mac[f"GTime{k}"] = T.vn(r["time_med"], ".2f")
    for t in tests:
        k = names[t["config"]] + codes[t["instance"]]
        key = {f"ratio_{SAMPLES}": "GP", "n_state_checks": "GPc", "time_s": "GPt"}[t["metric"]]
        mac[f"{key}{k}"] = T.pval(t["p_holm"])
        mac[f"{key}A{k}"] = T.vn(t["A"], ".2f")
    for v in vol:
        c = codes[v["instance"]]
        mac[f"GammaStar{c}"] = T.vn(v["gamma_star"], ".1f")
        mac[f"GammaStarSpace{c}"] = T.vn(v["gamma_star_space"], ".1f")
    T.write_macros(out / "ablation_gamma_macros.tex", mac,
                   "scripts/ablation_gamma.py from reports/ablation_gamma/tables/*.csv")


def build_summary() -> None:
    s = T.read_csv(P.tables / "summary.csv")
    tests = T.read_csv(P.tables / "tests.csv")
    vol = T.read_csv(P.tables / "free_volume.csv")
    rows = [[r["instance"], r["config"], f"{r['success']}/{r['runs']}", T.num(r["gamma"], ".1f"),
             T.num(r["radius_final_med"], ".2f"), T.num(r["near_per_iter_med"], ".1f")]
            + [T.num(r[f"ratio_{n}_med"], ".4f") for n in CHECKPOINTS]
            + [f"[{T.num(r[f'ratio_{SAMPLES}_ci_lo'], '.4f')}, {T.num(r[f'ratio_{SAMPLES}_ci_hi'], '.4f')}]",
               T.num(r["checks_med"], ".0f"), T.num(r["time_med"], ".2f")] for r in s]
    table = md_table(["instance", "cấu hình", "thành công", "γ", "r cuối", "|X_near|/vòng"]
                     + [f"cost/ref @{n}" for n in CHECKPOINTS]
                     + [f"CI 95% @{SAMPLES}", "check", "thời gian [s]"], rows)
    trows = [[t["instance"], t["config"], t["metric"], f"{t['A']:.2f}", T.num(t["p_holm"], ".2g")]
             for t in tests]
    ttable = md_table(["instance", "cấu hình", "đại lượng", f"A = P(cấu hình < {DEFAULT})", "p Holm"], trows)
    sig = [f"{t['config']} ({t['instance']}, A = {t['A']:.2f})" for t in tests
           if t["metric"] == f"ratio_{SAMPLES}" and t["p_holm"] < 0.05]
    vrows = [[v["instance"], T.num(v["free_volume"], ".6g"), T.num(v["se"], ".3g"),
              T.num(v["space_volume"], ".6g"), T.num(v["gamma_star"], ".2f"),
              T.num(v["gamma_star_space"], ".2f")] for v in vol]
    write_tex(LATEX_DIR / "tables")
    P.write([P.header("Ablation A2 — bán kính nối của RRT\\*", "ablation_gamma.py", "0, 3", "1–2"),
             f"""## 0. Cấu hình

Nguồn: hằng số của `scripts/ablation_gamma.py`, `tables/free_volume.csv`. RRT\\* của nhóm, {SAMPLES} mẫu, {s[0]['runs']} lần chạy cặp mỗi cấu hình (seed `run_seed(instance, k)`); η = 0,2·‖hi − lo‖ (mặc định của OMPL) để giới hạn η ít khi chặn bán kính.

{md_table(["instance", "μ(X_free) ước lượng", "sai số chuẩn", "λ(X)", "γ* (μ ước lượng)", "γ* (λ(X))"], vrows)}""",
             P.theory(),
             f"""## 3. Kết quả

Nguồn: `tables/summary.csv`, `tables/tests.csv`; hình `figures/figA2_gamma.pdf`.

{table}

Kiểm định so với {DEFAULT} (Mann–Whitney hai phía, Holm trên toàn bảng):

{ttable}

- Cấu hình có cost cuối khác {DEFAULT} có ý nghĩa (p Holm < 0,05): {"; ".join(sig) if sig else "không có"}. A < 0,5 nghĩa là cấu hình đó cho cost lớn hơn mặc định."""])


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--workers", type=int, default=2)
    ap.add_argument("--runs", type=int, default=RUNS)
    ap.add_argument("--summary", action="store_true",
                    help="only redraw the figure and rebuild summary.md from the CSVs")
    args = ap.parse_args()
    if not args.summary:
        tables, _ = part_dirs("ablation_gamma")
        vols = {n: free_volume(n) for n in INSTANCES}
        T.write_csv(tables / "free_volume.csv", [
            {"instance": n, "free_volume": mu, "se": se,
             "space_volume": float(np.prod(get_problem(n).hi - get_problem(n).lo)),
             "gamma_star": gamma_threshold(get_problem(n).dim, mu),
             "gamma_star_space": gamma_threshold(get_problem(n).dim,
                                                 float(np.prod(get_problem(n).hi - get_problem(n).lo)))}
            for n, (mu, se) in vols.items()])
        jobs = [(n, c, k, vols[n][0]) for n in INSTANCES for c in CONFIGS for k in range(args.runs)]
        with ProcessPoolExecutor(args.workers) as ex:
            rows = list(ex.map(one_run, jobs, chunksize=4))
        summary, tests = summarise(rows)
        T.write_csv(tables / "runs.csv", rows)
        T.write_csv(tables / "summary.csv", summary)
        T.write_csv(tables / "tests.csv", tests)
    tables, figures = part_dirs("ablation_gamma")
    plot(T.read_csv(tables / "summary.csv"), figures / "figA2_gamma.pdf")
    build_summary()


if __name__ == "__main__":
    main()

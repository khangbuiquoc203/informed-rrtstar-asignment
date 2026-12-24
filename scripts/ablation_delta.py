"""Ablation A4: sensitivity of RRT* to the motion-check step delta and to the sample budget.

For each instance and each delta, RRT* runs with the same seeds (runs are paired across
delta) and 5 000 samples; the cost is read at several sample counts from the trace. Per run:
state checks, time, cost at each checkpoint, whether the final path is exactly free for the
closed boxes (``exact_valid``, slab test of sbp.env.certificate) and its deepest penetration
into a box (``depth``, sampled on 200 points of every chord a segment cuts in a box), to be
compared with the bound delta/2 of reports/core_env/theory.md, Proposition 8.

    python scripts/ablation_delta.py [--workers N] [--runs R]   # runs + tables + figure
    python scripts/ablation_delta.py --summary                  # summary.md from the tables

Outputs reports/ablation_delta/{tables/runs.csv, tables/summary.csv, tables/tests.csv,
figures/figA4_delta.pdf, summary.md}. Every column except ``time_s`` is deterministic.
"""

from __future__ import annotations

import argparse
import math
from concurrent.futures import ProcessPoolExecutor

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.ticker import FuncFormatter, LogLocator, NullFormatter  # noqa: E402
import numpy as np  # noqa: E402

from _summary import Part, md_table  # noqa: E402
from sbp.analysis import tables as T  # noqa: E402
from sbp.analysis.metrics import cost_at  # noqa: E402
from sbp.analysis.optimal import reference_cost  # noqa: E402
from sbp.analysis.stats import holm, mann_whitney, median_ci, median_iqr  # noqa: E402
from sbp.bench.runner import run_seed  # noqa: E402
from sbp.config import LATEX_DIR, part_dirs  # noqa: E402
from sbp.env.certificate import segment_free  # noqa: E402
from sbp.env.collision import CollisionChecker  # noqa: E402
from sbp.env.generators import get_problem  # noqa: E402
from sbp.planners.rrt_star import RRTStar  # noqa: E402

# instance -> (deltas, default delta of configs/envs.yaml, eta); the largest delta equals the
# thinnest obstacle of the class (C1 wall 4, C2 block >= 4, C3 sides >= 10): Corollary 2(i)
INSTANCES = {
    "C1_gap0.03_s100": ((0.25, 0.5, 1.0, 2.0, 4.0), 0.5, 5.0),
    "C2_w4_s100": ((0.25, 0.5, 1.0, 2.0, 4.0), 0.5, 5.0),
    "C3_d3_s100": ((0.5, 1.0, 2.0, 4.0, 8.0), 1.0, 10.0),
}
RUNS = 30
CHECKPOINTS = (500, 1000, 2000, 5000)
P = Part("ablation_delta", "`scripts/ablation_delta.py`")


def depth_in_boxes(problem, path: np.ndarray, n: int = 200) -> float:
    """Deepest point of the path inside a closed box (distance to the box boundary), sampled
    on ``n`` points of each chord; 0 if the path never enters a box."""
    best = 0.0
    for a, b in zip(path[:-1], path[1:]):
        for o in problem.obstacles:
            t = np.linspace(0.0, 1.0, n)[:, None]
            X = (1 - t) * a + t * b
            inside = np.all((X >= o.lo) & (X <= o.hi), axis=1)
            if inside.any():
                d = np.minimum(X[inside] - o.lo, o.hi - X[inside]).min(axis=1)
                best = max(best, float(d.max()))
    return best


def one_run(job: tuple[str, float, int]) -> dict:
    name, delta, run = job
    p = get_problem(name)
    eta = INSTANCES[name][2]
    rng = np.random.default_rng(run_seed(name, run))          # same seed for every delta
    r = RRTStar(p, CollisionChecker(p, delta), rng, eta=eta).solve(max_samples=CHECKPOINTS[-1])
    ref = reference_cost(p)[0]
    row = {"instance": name, "delta": delta, "run": run, "success": int(r.success),
           "n_state_checks": r.n_state_checks, "n_motion_checks": r.n_motion_checks,
           "checks_first": r.checks_first, "time_s": round(r.time_total, 4), "ref": ref}
    for n in CHECKPOINTS:
        row[f"ratio_{n}"] = cost_at(r.trace, n, axis=1) / ref
    if r.success:
        row["exact_valid"] = int(all(segment_free(p, a, b) for a, b in zip(r.path[:-1], r.path[1:])))
        row["depth"] = depth_in_boxes(p, r.path)
    else:
        row["exact_valid"], row["depth"] = "", math.nan
    return row


def summarise(rows: list[dict]) -> tuple[list[dict], list[dict]]:
    out, tests = [], []
    for name, (deltas, d0, _) in INSTANCES.items():
        base = [r for r in rows if r["instance"] == name and r["delta"] == d0]
        for d in deltas:
            sel = [r for r in rows if r["instance"] == name and r["delta"] == d]
            ok = [r for r in sel if r["success"]]
            row = {"instance": name, "delta": d, "default": int(d == d0), "runs": len(sel),
                   "success": len(ok)}
            m, q1, q3 = median_iqr([r["n_state_checks"] for r in sel])
            row.update(checks_med=m, checks_q1=q1, checks_q3=q3)
            for n in CHECKPOINTS:
                vals = [r[f"ratio_{n}"] for r in sel]
                lo, hi = median_ci(vals)
                row.update({f"ratio_{n}_med": median_iqr(vals)[0], f"ratio_{n}_ci_lo": lo,
                            f"ratio_{n}_ci_hi": hi})
            row["time_med"] = float(np.median([r["time_s"] for r in sel]))
            row["exact_invalid"] = sum(r["exact_valid"] == 0 for r in ok)
            row["depth_max"] = max((r["depth"] for r in ok), default=math.nan)
            row["depth_max_over_delta"] = row["depth_max"] / d if ok else math.nan
            out.append(row)
            if d != d0:
                for metric in ("n_state_checks", f"ratio_{CHECKPOINTS[-1]}"):
                    p, A = mann_whitney([r[metric] for r in sel], [r[metric] for r in base])
                    tests.append({"instance": name, "delta": d, "reference_delta": d0,
                                  "metric": metric, "p": p, "A": A})
    for t, pa in zip(tests, holm([t["p"] for t in tests])):
        t["p_holm"] = pa
    return out, tests


def plot(summary: list[dict], path) -> None:
    fig, axes = plt.subplots(1, 3, figsize=(12, 3.3))
    for name in INSTANCES:
        s = sorted((r for r in summary if r["instance"] == name), key=lambda r: r["delta"])
        d = [r["delta"] for r in s]
        axes[0].plot(d, [r["checks_med"] for r in s], "o-", label=name)
        axes[1].plot(d, [r[f"ratio_{CHECKPOINTS[-1]}_med"] for r in s], "o-", label=name)
        axes[2].plot(d, [r["depth_max_over_delta"] for r in s], "o-", label=name)
    axes[0].set(xscale="log", yscale="log", xlabel="delta", ylabel="median state checks (5000 samples)")
    axes[1].set(xscale="log", xlabel="delta", ylabel="median cost / ref at 5000 samples")
    axes[2].axhline(0.5, color="black", ls=":", lw=0.8)
    axes[2].set(xscale="log", xlabel="delta", ylabel="max depth in a box / delta")
    # Under two decades per log axis: matplotlib labels the minor ticks and the labels overlap.
    # Label the x axes at the tested deltas, the y axis of panel 0 at 1, 2, 5 x 10^k.
    deltas = sorted({d for ds, _, _ in INSTANCES.values() for d in ds})
    for ax in axes:
        ax.set_xticks(deltas, [f"{d:g}" for d in deltas])
        ax.xaxis.set_minor_formatter(NullFormatter())
        ax.grid(True, alpha=0.3, which="both")
    axes[0].yaxis.set_major_locator(LogLocator(subs=(1.0, 2.0, 5.0)))
    axes[0].yaxis.set_major_formatter(FuncFormatter(lambda v, _: f"{v:g}"))
    axes[0].yaxis.set_minor_formatter(NullFormatter())
    axes[0].legend(fontsize=7)
    fig.text(0.5, 0.005, "RRT*, 30 paired runs per delta; dotted line: bound delta/2 of Prop. 8",
             ha="center", fontsize=7)
    fig.tight_layout(rect=(0, 0.03, 1, 1))
    fig.savefig(path, metadata={"CreationDate": None})
    plt.close(fig)


def build_summary() -> None:
    s = T.read_csv(P.tables / "summary.csv")
    tests = T.read_csv(P.tables / "tests.csv")
    rows = [[r["instance"], T.num(r["delta"], "g") + (" (mặc định)" if r["default"] else ""),
             f"{r['success']}/{r['runs']}",
             f"{T.num(r['checks_med'], '.0f')} [{T.num(r['checks_q1'], '.0f')}, {T.num(r['checks_q3'], '.0f')}]"]
            + [f"{T.num(r[f'ratio_{n}_med'], '.4f')}" for n in CHECKPOINTS]
            + [f"[{T.num(r[f'ratio_{CHECKPOINTS[-1]}_ci_lo'], '.4f')}, {T.num(r[f'ratio_{CHECKPOINTS[-1]}_ci_hi'], '.4f')}]",
               r["exact_invalid"], T.num(r["depth_max_over_delta"], ".3f"), T.num(r["time_med"], ".2f")]
            for r in s]
    table = md_table(["instance", "δ", "thành công", "check trung vị [IQR]"]
                     + [f"cost/ref @{n}" for n in CHECKPOINTS]
                     + [f"CI 95% @{CHECKPOINTS[-1]}", "đường cắt hộp", "độ sâu max / δ", "thời gian [s]"], rows)
    trows = [[t["instance"], T.num(t["delta"], "g"), T.num(t["reference_delta"], "g"), t["metric"],
              f"{t['A']:.2f}", T.num(t["p_holm"], ".2g")] for t in tests]
    ttable = md_table(["instance", "δ", "so với δ", "đại lượng", "A = P(δ < δ mặc định)", "p Holm"], trows)
    worst = max(r["depth_max_over_delta"] for r in s if isinstance(r["depth_max_over_delta"], float)
                and not math.isnan(r["depth_max_over_delta"]))
    slopes, mac = [], {"DeltaDepthMax": T.vn(worst, ".2f"), "DeltaRuns": str(s[0]["runs"])}
    codes = {"C1_gap0.03_s100": "COne", "C2_w4_s100": "CTwo", "C3_d3_s100": "CThree"}
    for name in INSTANCES:
        g = sorted((r for r in s if r["instance"] == name), key=lambda r: r["delta"])
        x, y = np.log([r["delta"] for r in g]), np.log([r["checks_med"] for r in g])
        slope = np.polyfit(x, y, 1)[0]
        slopes.append(f"`{name}`: {slope:.2f}")
        c = codes[name]
        d0 = next(r for r in g if r["default"])
        mac.update({f"DeltaSlope{c}": T.vn(slope, ".2f"),
                    f"DeltaChecksMin{c}": T.num(g[0]["checks_med"], ".0f"),
                    f"DeltaChecksDef{c}": T.num(d0["checks_med"], ".0f"),
                    f"DeltaChecksMax{c}": T.num(g[-1]["checks_med"], ".0f"),
                    f"DeltaRatioDef{c}": T.vn(d0[f"ratio_{CHECKPOINTS[-1]}_med"], ".4f"),
                    f"DeltaRatioMax{c}": T.vn(g[-1][f"ratio_{CHECKPOINTS[-1]}_med"], ".4f"),
                    f"DeltaMax{c}": T.vn(g[-1]["delta"], "g"),
                    f"DeltaCutDef{c}": str(d0["exact_invalid"]),
                    f"DeltaCutMax{c}": str(g[-1]["exact_invalid"])})
        tmax = next(t for t in tests if t["instance"] == name and t["delta"] == g[-1]["delta"]
                    and t["metric"] == f"ratio_{CHECKPOINTS[-1]}")
        mac[f"DeltaPMax{c}"] = T.vn(tmax["p_holm"], ".2g")
    T.write_macros(LATEX_DIR / "tables" / "ablation_delta_macros.tex", mac,
                   "scripts/ablation_delta.py from reports/ablation_delta/tables/*.csv")
    P.write([P.header("Ablation A4 — độ nhạy theo δ và ngân sách", "ablation_delta.py", "0, 3", "1–2"),
             f"""## 0. Cấu hình

RRT\\* của nhóm, {CHECKPOINTS[-1]} mẫu, {s[0]['runs']} lần chạy cặp mỗi (instance, δ) (cùng seed `run_seed(instance, k)` cho mọi δ); cost đọc tại {", ".join(str(n) for n in CHECKPOINTS)} mẫu từ trace. η = 5 ở 2-D, 10 ở C3. δ lớn nhất bằng bề dày vật cản mỏng nhất của lớp (Hệ quả 2(i) của `reports/core_env/theory.md`).""",
             P.theory(),
             f"""## 3. Kết quả

Nguồn: `tables/summary.csv`, `tables/tests.csv`; hình `figures/figA4_delta.pdf`.

{table}

Kiểm định (Mann–Whitney hai phía, Holm trên toàn bảng):

{ttable}

- Hệ số góc log–log của số check theo δ (khớp bình phương tối thiểu trên trung vị): {"; ".join(slopes)}. Mỗi phép kiểm tra cạnh dài L tốn ⌈L/δ⌉ check, nên hệ số gần −1 khi phần lớn check nằm trong kiểm tra cạnh.
- Độ sâu lớn nhất của đường đi trong một hộp, chia cho δ, trên mọi lần chạy: {worst:.3f} (Mệnh đề 8 cho cận 0,5)."""])


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--workers", type=int, default=2)
    ap.add_argument("--runs", type=int, default=RUNS)
    ap.add_argument("--summary", action="store_true", help="only rebuild summary.md")
    args = ap.parse_args()
    if not args.summary:
        jobs = [(n, d, k) for n, (ds, _, _) in INSTANCES.items() for d in ds for k in range(args.runs)]
        with ProcessPoolExecutor(args.workers) as ex:
            rows = list(ex.map(one_run, jobs, chunksize=4))
        tables, figures = part_dirs("ablation_delta")
        summary, tests = summarise(rows)
        T.write_csv(tables / "runs.csv", rows)
        T.write_csv(tables / "summary.csv", summary)
        T.write_csv(tables / "tests.csv", tests)
        plot(summary, figures / "figA4_delta.pdf")
    build_summary()


if __name__ == "__main__":
    main()

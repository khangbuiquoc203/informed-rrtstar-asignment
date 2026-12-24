"""Scaling of RRT* with the number of samples n = 2^10 ... 2^16 (Figure 4) and where its time goes.

One run of 2^16 samples per (configuration, seed); the elapsed time, check counters, tree size
and neighbour counts are recorded when n reaches each power of two (``on_iteration`` hook,
whose own cost is a comparison per iteration). Configurations: RRT* with the kd-tree on C1
(d = 2), C3 (d = 3 and 4), and with the brute-force neighbour scan on C1 (to show the
O(n) query cost that the kd-tree removes). A least-squares fit of log T against log n gives
the empirical exponent, to be compared with the O(n log n) of reports/scaling/theory.md.
The profile (cProfile, 2^14 samples) splits the time between collision checking, neighbour
queries, the tree, and the rest of the planner.

    python scripts/scaling.py [--workers N] [--runs R] [--max-exp 16]
    python scripts/scaling.py --summary          # summary.md from the tables

Outputs reports/scaling/{tables/scaling.csv, tables/fit.csv, tables/profile.csv,
figures/fig4_scaling.pdf, summary.md}. Times depend on the machine; counters do not.
"""

from __future__ import annotations

import argparse
import cProfile
import math
import pstats
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from _summary import Part, md_table
from sbp.analysis import figstyle as F
from sbp.analysis import tables as T
from sbp.bench.runner import machine_info, run_seed  # noqa: E402
from sbp.config import LATEX_DIR, part_dirs  # noqa: E402
from sbp.env.collision import CollisionChecker  # noqa: E402
from sbp.env.generators import get_problem  # noqa: E402
from sbp.planners.rrt_star import RRTStar  # noqa: E402

# label -> (instance, delta, eta, nn)
CONFIGS = {
    "C1 d=2 kd-tree": ("C1_gap0.03_s100", 0.5, 5.0, "kdtree"),
    "C3 d=3 kd-tree": ("C3_d3_s100", 1.0, 10.0, "kdtree"),
    "C3 d=4 kd-tree": ("C3_d4_s100", 1.0, 10.0, "kdtree"),
    "C1 d=2 brute force": ("C1_gap0.03_s100", 0.5, 5.0, "brute"),
}
RUNS = 5
MAX_EXP = 16
PROFILE_N = 2 ** 14
NEAR_AVG_N = 2 ** 13          # mean |X_near| per iteration quoted for this tree size
COMPONENTS = {"collision": "env/collision.py", "neighbours": "ds/kdtree.py",
              "tree": "planners/tree.py"}
P = Part("scaling", "`scripts/scaling.py`")


def one_run(job: tuple[str, int, int]) -> list[dict]:
    label, run, max_exp = job
    name, delta, eta, nn = CONFIGS[label]
    p = get_problem(name)
    chk = CollisionChecker(p, delta)
    marks = {2 ** k for k in range(10, max_exp + 1)}
    rows: list[dict] = []
    t0 = [0.0]

    def hook(pl: RRTStar) -> None:
        if pl.n_samples in marks:
            rows.append({"config": label, "instance": name, "run": run, "n": pl.n_samples,
                         "time_s": time.perf_counter() - t0[0], "n_nodes": len(pl.tree),
                         "n_state_checks": chk.n_state_checks,
                         "n_motion_checks": chk.n_motion_checks,
                         "near_total": pl.n_near_total, "rewires": pl.n_rewires,
                         "subtree_updates": pl.n_subtree_updates,
                         "best_cost": pl.best_cost})

    pl = RRTStar(p, chk, np.random.default_rng(run_seed(name, run)), eta=eta, nn=nn,
                 on_iteration=hook)
    t0[0] = time.perf_counter()
    pl.solve(max_samples=2 ** max_exp)
    return rows


def entered(stats: pstats.Stats, module: str) -> float:
    """Seconds spent in calls from outside ``module`` into functions defined in it."""
    def inside(func: tuple) -> bool:
        return Path(func[0]).as_posix().endswith("sbp/" + module)
    return sum(edge[3] for func, (_, _, _, _, callers) in stats.stats.items() if inside(func)
               for caller, edge in callers.items() if not inside(caller))


def profile(label: str) -> dict:
    name, delta, eta, nn = CONFIGS[label]
    p = get_problem(name)
    pl = RRTStar(p, CollisionChecker(p, delta), np.random.default_rng(run_seed(name, 0)),
                 eta=eta, nn=nn)
    prof = cProfile.Profile()
    prof.enable()
    pl.solve(max_samples=PROFILE_N)
    prof.disable()
    st = pstats.Stats(prof)
    total = sum(v[3] for f, v in st.stats.items() if f[2] == "solve")
    shares = {k: entered(st, m) / total for k, m in COMPONENTS.items()}
    shares["planner_rest"] = 1.0 - sum(shares.values())
    return {"config": label, "n": PROFILE_N, "profiled_s": round(total, 3),
            **{f"share_{k}": round(v, 4) for k, v in shares.items()}}


def fit(rows: list[dict]) -> list[dict]:
    """Per configuration: slope of log(median time) on log n over n >= 2^12 (the start-up
    regime is excluded), and the same for state checks and neighbour counts."""
    out = []
    for label in CONFIGS:
        sel = [r for r in rows if r["config"] == label]
        ns = sorted({r["n"] for r in sel})
        med = {k: [float(np.median([r[k] for r in sel if r["n"] == n])) for n in ns]
               for k in ("time_s", "n_state_checks", "near_total", "subtree_updates")}
        keep = [i for i, n in enumerate(ns) if n >= 2 ** 12]
        x = np.log([ns[i] for i in keep])
        row = {"config": label, "n_from": ns[keep[0]], "n_to": ns[keep[-1]],
               "runs": len({r["run"] for r in sel})}
        for k, v in med.items():
            y = np.log([max(v[i], 1e-12) for i in keep])
            row[f"slope_{k}"] = round(float(np.polyfit(x, y, 1)[0]), 4)
        # neighbours per iteration against log n (Prop.: E|X_near| = O(log n))
        name, delta, eta, nn = CONFIGS[label]
        pl = RRTStar(get_problem(name), CollisionChecker(get_problem(name), delta),
                     np.random.default_rng(0), eta=eta)
        n_star = 2
        while pl.near_count(n_star)[0] >= eta and n_star < 10 ** 9:
            n_star = int(n_star * 1.01) + 1
        row["gamma"], row["eta"], row["n_star"] = pl.gamma, eta, n_star
        last = ns[-1]
        row["near_per_iter_at_max"] = med["near_total"][-1] / last
        row["log_n_at_max"] = math.log(last)
        row["time_per_sample_us_at_max"] = 1e6 * med["time_s"][-1] / last
        out.append(row)
    return out


def plot(rows: list[dict], path) -> None:
    """Colour and marker: instance; line style: kd-tree (solid) or brute force (dashed)."""
    fig, axes = F.figure(1, 3, height=2.55)
    axes = axes[0]
    for label, (name, _, _, nn) in CONFIGS.items():
        sel = [r for r in rows if r["config"] == label]
        ns = np.array(sorted({r["n"] for r in sel}))
        tm = np.array([np.median([r["time_s"] for r in sel if r["n"] == n]) for n in ns])
        nb = np.array([np.median([r["near_total"] for r in sel if r["n"] == n]) for n in ns])
        col, marker = F.instance(name)
        style = {"color": col, "marker": marker, "ms": 3, "ls": "-" if nn == "kdtree" else "--",
                 "label": T.tex_instance(name).split(",")[0] + f", $d = {get_problem(name).dim}$, "
                 + ("kd-tree" if nn == "kdtree" else "duyệt toàn bộ")}
        axes[0].plot(ns, tm, **style)
        # time of the iterations between two marks, per iteration
        dn = np.diff(np.concatenate([[0], ns]))
        axes[1].plot(ns, 1e6 * np.diff(np.concatenate([[0.0], tm])) / dn, **style)
        axes[2].plot(np.log(ns), np.diff(np.concatenate([[0.0], nb])) / dn, **style)
    n = np.array([2 ** 10, 2 ** MAX_EXP], dtype=float)
    t_ref = float(np.median([r["time_s"] for r in rows if r["config"] == "C1 d=2 kd-tree"
                             and r["n"] == 2 ** 10]))
    axes[0].plot(n, t_ref * n / n[0], ":", color=F.MUTED, lw=1, label=r"$\propto n$")
    axes[0].plot(n, t_ref * (n * np.log(n)) / (n[0] * np.log(n[0])), "-.", color=F.MUTED, lw=1,
                 label=r"$\propto n\,\log n$")
    axes[0].set(xscale="log", yscale="log", xlabel="số mẫu $n$", ylabel="thời gian [s]",
                title="(a) thời gian tích lũy")
    axes[1].set(xscale="log", xlabel="số mẫu $n$", ylabel="µs mỗi vòng lặp",
                title="(b) thời gian mỗi vòng lặp")
    axes[2].set(xlabel=r"$\log n$", ylabel=r"$|X_{\mathrm{near}}|$ mỗi vòng lặp",
                title="(c) số đỉnh lân cận")
    axes[1].set_ylim(bottom=0)
    axes[2].set_ylim(bottom=0)
    F.comma(axes[1], "y")
    F.comma(axes[2])
    F.legend_above(fig, axes[0], ncol=3)
    F.save(fig, path)
    F.close(fig)


def write_tex(out: Path) -> None:
    """scaling_macros.tex: numbers quoted in Sections 4 and 5."""
    f, prof = T.read_csv(P.tables / "fit.csv"), T.read_csv(P.tables / "profile.csv")
    runs = T.read_csv(P.tables / "scaling.csv")
    info = T.read_csv(P.tables / "machine.csv")[0]
    codes = {"C1 d=2 kd-tree": "COne", "C3 d=3 kd-tree": "CThree", "C3 d=4 kd-tree": "CFour",
             "C1 d=2 brute force": "Brute"}
    mac = {"ScalingRuns": str(f[0]["runs"]), "ProfileN": T.vn(prof[0]["n"]),
           # machine of Fig. 2 and of the profile (times depend on it, counters do not)
           "ScalingCPU": str(info["cpu"]).replace("_", r"\_"), "ScalingCores": str(info["cpu_count"]),
           "ScalingPython": str(info["python"]), "ScalingWorkers": str(info["workers"]),
           "NearAvgN": T.vn(NEAR_AVG_N)}
    for r in f:
        c = codes[r["config"]]
        near = [q["near_total"] / q["n"] for q in runs if (q["config"], q["n"]) == (r["config"], NEAR_AVG_N)]
        mac.update({f"Nstar{c}": T.vn(r["n_star"], ".0f"), f"Slope{c}": T.vn(r["slope_time_s"], ".2f"),
                    f"SlopeChecks{c}": T.vn(r["slope_n_state_checks"], ".2f"),
                    f"SlopeNear{c}": T.vn(r["slope_near_total"], ".2f"),
                    f"SlopeSubtree{c}": T.vn(r["slope_subtree_updates"], ".2f"),
                    f"NearMax{c}": T.vn(r["near_per_iter_at_max"], ".1f"),
                    # mean over the first NEAR_AVG_N iterations (median of the seeds)
                    f"NearAvg{c}": T.vn(float(np.median(near)), ".1f"),
                    f"UsMax{c}": T.vn(r["time_per_sample_us_at_max"], ".0f")})
    for r in prof:
        c = codes[r["config"]]
        for k in ("collision", "neighbours", "tree", "planner_rest"):
            mac[f"Share{k.replace('_', '').capitalize()}{c}"] = T.vn(100 * r[f"share_{k}"], ".0f") + r"\%"
    T.write_macros(out / "scaling_macros.tex", mac,
                   "scripts/scaling.py from reports/scaling/tables/*.csv")


def build_summary() -> None:
    f = T.read_csv(P.tables / "fit.csv")
    prof = T.read_csv(P.tables / "profile.csv")
    info = T.read_csv(P.tables / "machine.csv")[0]
    rows = [[r["config"], f"{r['n_from']}–{r['n_to']}", r["runs"], f"{r['slope_time_s']:.3f}",
             f"{r['slope_n_state_checks']:.3f}", f"{r['slope_near_total']:.3f}",
             f"{r['slope_subtree_updates']:.3f}", f"{r['near_per_iter_at_max']:.1f}",
             f"{r['log_n_at_max']:.1f}", f"{r['time_per_sample_us_at_max']:.0f}"] for r in f]
    prow = [[r["config"], r["n"], r["profiled_s"]] + [f"{100 * r[k]:.1f} %" for k in
            ("share_collision", "share_neighbours", "share_tree", "share_planner_rest")] for r in prof]
    kd = {r["config"]: r for r in f}
    lines = []
    for r in f:
        where = ("cả khoảng đo nằm trong chế độ r_n = η" if r["n_to"] <= r["n_star"] else
                 f"chế độ r_n = η kết thúc ở n* ≈ {r['n_star']}" if r["n_star"] > r["n_from"] else
                 "cả khoảng đo nằm trong chế độ r_n < η")
        lines.append(f"- `{r['config']}`: mũ thời gian {r['slope_time_s']:.2f}, mũ tổng |X_near| "
                     f"{r['slope_near_total']:.2f}; γ = {r['gamma']:.1f}, η = {r['eta']:g}, {where}.")
    lines.append("- Mũ 1 ứng với chi phí mỗi vòng không đổi; O(n log n) cho mũ cục bộ khoảng 1,1 "
                 "trên khoảng n này; mũ 2 ứng với chi phí mỗi vòng tỷ lệ với n (số láng giềng "
                 "tăng tuyến tính khi bán kính bị chặn ở η, hoặc truy vấn brute force O(n)).")
    regimes = "\n".join(lines)
    write_tex(LATEX_DIR / "tables")
    P.write([P.header("Độ phức tạp thực nghiệm của RRT\\* (log–log)", "scaling.py", "0, 3", "1–2"),
             f"""## 0. Cấu hình

Nguồn: hằng số của `scripts/scaling.py`, `tables/machine.csv`. Mỗi seed một lần chạy 2^16 mẫu, đọc số liệu khi n đạt 2^10, 2^11, …, 2^16; seed `run_seed(instance, k)`. Máy: {info['cpu']}, {info['cpu_count']} CPU, Python {info['python']}, numpy {info['numpy']}; các lần chạy song song {info['workers']} tiến trình.""",
             P.theory(),
             f"""## 3. Kết quả

Nguồn: `tables/scaling.csv`, `tables/fit.csv`, `tables/profile.csv`; hình `figures/fig4_scaling.pdf`.

### 3.1 Hệ số mũ (khớp log–log trên trung vị, n ≥ 2^12)

{md_table(["cấu hình", "n", "số seed", "mũ thời gian", "mũ số check", "mũ tổng |X_near|", "mũ cập nhật cây con", "|X_near|/vòng ở n max", "log n max", "µs/mẫu ở n max"], rows)}

{regimes}

### 3.2 Phân bổ thời gian (cProfile, {prof[0]['n']} mẫu)

{md_table(["cấu hình", "n", "thời gian có profiler [s]", "kiểm tra va chạm", "láng giềng (kd-tree)", "cây", "phần còn lại"], prow)}

- Profiler làm chậm các lời gọi Python ngắn, nên tỷ lệ chỉ mang tính chỉ dẫn; "phần còn lại" gồm vòng lặp chính, choose-parent, rewire và numpy gọi trực tiếp trong `rrt_star.py`."""])


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--workers", type=int, default=2)
    ap.add_argument("--runs", type=int, default=RUNS)
    ap.add_argument("--max-exp", type=int, default=MAX_EXP)
    ap.add_argument("--summary", action="store_true",
                    help="only redraw the figure and rebuild summary.md from the CSVs")
    args = ap.parse_args()
    if not args.summary:
        jobs = [(c, k, args.max_exp) for c in CONFIGS for k in range(args.runs)]
        with ProcessPoolExecutor(args.workers) as ex:
            rows = [r for chunk in ex.map(one_run, jobs) for r in chunk]
            prof = list(ex.map(profile, [c for c in CONFIGS if "brute" not in c]))
        tables, _ = part_dirs("scaling")
        T.write_csv(tables / "scaling.csv", rows)
        T.write_csv(tables / "fit.csv", fit(rows))
        T.write_csv(tables / "profile.csv", prof)
        m = machine_info()
        T.write_csv(tables / "machine.csv", [{"cpu": m["cpu"], "cpu_count": m["cpu_count"],
                                              "python": m["python"], "numpy": m["numpy"],
                                              "workers": args.workers}])
    tables, figures = part_dirs("scaling")
    plot(T.read_csv(tables / "scaling.csv"), figures / "fig4_scaling.pdf")
    build_summary()


if __name__ == "__main__":
    main()

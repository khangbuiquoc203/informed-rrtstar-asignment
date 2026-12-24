"""One command for every table and figure of Section 5 (main experiment + paper reproduction).

    python scripts/build_experiments_summary.py            # raw JSONL (if present) -> CSV -> all
    python scripts/build_experiments_summary.py --from-tables   # CSV -> figures, LaTeX, summary

Stage 1 (needs reports/experiments/raw/{main,paper_repro}.jsonl from scripts/run_experiments.py)
writes reports/experiments/tables/*.csv. Stage 2 reads only those CSVs and writes
reports/experiments/figures/*.pdf, report/tables/tab2_main.tex, tab4_paper.tex and
reports/experiments/summary.md (sections 1-2 copied from reports/experiments/theory.md).
The raw JSONL files are not committed; the CSVs are, so stage 2 runs on any clone.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import numpy as np

from _summary import Part, md_table
from sbp import config
from sbp.analysis import plots
from sbp.analysis import tables as T
from sbp.bench.runner import load_runs

P = Part("experiments", "`scripts/run_experiments.py configs/main.yaml` và "
         "`configs/paper_repro.yaml`, rồi stage 1 của `scripts/build_experiments_summary.py`")
RAW = P.dir / "raw"
TAB, FIG = P.dir / "tables", P.dir / "figures"
TEX = config.LATEX_DIR / "tables"
MAIN_LABELS = ["RRTstar", "InformedRRTstar", "OMPL-RRTConnect", "OMPL-RRTstar",
               "OMPL-InformedRRTstar"]
OURS = ["RRTstar", "InformedRRTstar"]
TARGETS = (1.03, 1.025, 1.02, 1.015, 1.01)
SAMPLE_GRID = [int(x) for x in np.unique(np.round(np.geomspace(50, 10_000, 40)))]


def time_grid(raw: list[dict]) -> list[float]:
    t_max = max(r.get("time_total", 1.0) for r in raw if r.get("time_total"))
    return [float(x) for x in np.geomspace(1e-3, t_max, 60)]


# ---------------------------------------------------------------------------------------------
# stage 1: raw -> CSV
# ---------------------------------------------------------------------------------------------

def stage1() -> None:
    info = []
    for name in ("main", "paper_repro"):
        meta = json.loads((RAW / f"{name}.jsonl.meta.json").read_text(encoding="utf-8"))
        m, g = meta["machine"], meta["git"]
        info.append({"config": name, "jobs": meta["jobs"], "wall_s": meta["wall_s"],
                     "workers": meta.get("workers", meta["config"]["workers"]), "commit": (g["commit"] or "")[:7],
                     "dirty": g["dirty"], "start": meta["start"], "cpu": m["cpu"],
                     "cpu_count": m["cpu_count"], "mem_total_gb": m["mem_total_gb"],
                     "platform": m["platform"], "python": m["python"], "numpy": m["numpy"],
                     "scipy": m["scipy"], "ompl": m["ompl"]})
    T.write_csv(TAB / "run_info.csv", info)

    raw = load_runs(RAW / "main.jsonl")
    runs = T.run_rows(raw)
    T.write_csv(TAB / "main_runs.csv", runs)
    T.write_csv(TAB / "main_summary.csv", T.summary_rows(runs))
    tests = []
    for metric in ("ratio", "checks_first", "t_first"):
        tests += T.compare_rows(runs, metric, "RRTstar", ["InformedRRTstar", "OMPL-RRTstar"])
    tests += T.compare_rows(runs, "ratio", "OMPL-InformedRRTstar", ["InformedRRTstar"])
    T.write_csv(TAB / "main_tests.csv", tests)
    T.write_csv(TAB / "main_curves_time.csv", T.curve_rows(raw, time_grid(raw), axis=0))
    T.write_csv(TAB / "main_curves_samples.csv", T.curve_rows(raw, SAMPLE_GRID, axis=1))

    raw = load_runs(RAW / "paper_repro.jsonl")
    runs = T.run_rows(raw, TARGETS)
    T.write_csv(TAB / "paper_runs.csv", runs)
    cols = [f"{k}_target_{T._target_key(t)}" for t in TARGETS for k in ("t", "s")]
    T.write_csv(TAB / "paper_summary.csv", T.summary_rows(runs, extra=cols))
    main = [r for r in runs if not r["label"].endswith("-tol")]
    tests = T.compare_rows(main, "t_target_20", "RRTstar", ["InformedRRTstar"])
    tests += T.compare_rows(main, "s_target_20", "RRTstar", ["InformedRRTstar"])
    tol = [r for r in runs if r["label"].endswith("-tol")]
    for t in TARGETS:
        tests += T.compare_rows(tol, f"t_target_{T._target_key(t)}", "RRTstar-tol",
                                ["InformedRRTstar-tol"])
    T.write_csv(TAB / "paper_tests.csv", tests)
    print("  stage 1: wrote reports/experiments/tables/*.csv")


# ---------------------------------------------------------------------------------------------
# stage 2: CSV -> figures, LaTeX, summary.md
# ---------------------------------------------------------------------------------------------

def short(lab: str) -> str:
    return (lab.replace("OMPL-", "OMPL ").replace("InformedRRTstar", "Informed RRT*")
            .replace("RRTstar", "RRT*").replace("RRTConnect", "RRT-Connect").replace("-tol", ""))


def ref_name(row: dict) -> str:
    return "c*" if row["ref_kind"] == "cstar" else "c_min"


def figures(info, summ, curves_t, curves_s, runs, psumm) -> None:
    insts = sorted({r["instance"] for r in summ}, key=lambda n: (n[:2], n))
    ylab = {r["instance"]: f"cost / {ref_name(r)}" for r in summ}
    host = f"{info[0]['cpu']}, {info[0]['workers']} parallel runs"
    plots.cost_curves(curves_t, insts, MAIN_LABELS, FIG / "fig2_cost_time.pdf",
                      xlabel="time [s]", ylabel=ylab,
                      note=f"median and IQR of 50 runs; {host}; OMPL times include the Python "
                           f"collision callbacks")
    plots.cost_curves(curves_s, insts, [x for x in MAIN_LABELS if x != "OMPL-RRTConnect"],
                      FIG / "figA_cost_samples.pdf", xlabel="samples", ylabel=ylab,
                      note="median and IQR of 50 runs")
    plots.success_curves(curves_t, insts, MAIN_LABELS, FIG / "fig3_success_time.pdf",
                         xlabel="time [s]", note=f"50 runs per planner; {host}")
    plots.boxplots(runs, insts, MAIN_LABELS, FIG / "figA_box_cost.pdf", ylabel=ylab,
                   note="final cost after 10 000 samples (RRT-Connect: first solution)")
    width = {r["instance"]: float(r["instance"].split("_w")[1].split("_")[0])
             for r in psumm if r["instance"].startswith("C2")}
    gap = {r["instance"]: 100 * float(r["instance"].split("gap")[1].split("_")[0])
           for r in psumm if r["instance"].startswith("C1")}
    for col, unit in (("t_target_20", "time [s]"), ("s_target_20", "samples")):
        tag = "time" if col.startswith("t") else "samples"
        plots.target_curves(psumm, width, OURS, col, FIG / f"fig6_width_{tag}.pdf",
                            xlabel="map width / start-goal distance (C2)",
                            ylabel=f"{unit} to cost <= 1.02 c*",
                            note="median and exact 95 % CI of 50 runs; arrow: CI open "
                                 "(target not reached in enough runs within 15 000 samples)")
        plots.target_curves(psumm, gap, OURS, col, FIG / f"fig7_gap_{tag}.pdf",
                            xlabel="gap height [% of the wall] (C1)",
                            ylabel=f"{unit} to cost <= 1.02 c*",
                            note="median and exact 95 % CI of 50 runs")
    tol = [r for r in psumm if r["label"].endswith("-tol")]
    rows = []
    for r in tol:
        for t in TARGETS:
            k = T._target_key(t)
            rows.append({"instance": f"{100 * (t - 1):.1f}", "label": r["label"],
                         "t_med": r[f"t_target_{k}_med"], "t_ci_lo": r[f"t_target_{k}_ci_lo"],
                         "t_ci_hi": r[f"t_target_{k}_ci_hi"]})
    x_of = {f"{100 * (t - 1):.1f}": 100 * (t - 1) for t in TARGETS}
    plots.target_curves([{"instance": q["instance"], "label": q["label"].removesuffix("-tol"),
                          "t_med": q["t_med"], "t_ci_lo": q["t_ci_lo"], "t_ci_hi": q["t_ci_hi"]}
                         for q in rows], x_of, OURS, "t", FIG / "fig9_tolerance_time.pdf",
                        xlabel="target: % above c* (C2_w2_s100)", ylabel="time to target [s]",
                        note="median and exact 95 % CI of 50 runs")


def order(rows: list[dict], labels: list[str]) -> list[dict]:
    """Rows sorted by instance, then by the position of the label in ``labels``."""
    pos = {lab: i for i, lab in enumerate(labels)}
    return sorted(rows, key=lambda r: (r["instance"], pos.get(r["label"], len(pos)), r["label"]))


def tex_tables(summ, tests, psumm, ptests) -> None:
    pv = {(t["instance"], t["label"], t["metric"]): t for t in tests if t["reference"] == "RRTstar"}
    rows = []
    for r in order(summ, MAIN_LABELS):
        if r["label"] not in MAIN_LABELS:
            continue
        t = pv.get((r["instance"], r["label"], "ratio"))
        rows.append([r["instance"].replace("_s100", ""), short(r["label"]),
                     f"{r['success']}/{r['runs']}", T.vn(r["t_first_med"], ".3f"),
                     T.vn(r["checks_first_med"], ".0f"),
                     f"{T.vn(r['ratio_med'], '.4f')} [{T.vn(r['ratio_ci_lo'], '.4f')}; {T.vn(r['ratio_ci_hi'], '.4f')}]",
                     "" if t is None else T.vn(t["p_holm"], ".2g")])
    T.latex_table(TEX / "tab2_main.tex",
                  ["Instance", "Planner", "Thành công", "t đầu [s]", "check đầu",
                   "cost / ref, trung vị [CI 95%]", "p vs RRT*"], rows, colspec="llrrrlr",
                  caption="Thí nghiệm chính: 50 lần chạy cặp mỗi planner, 10\\,000 mẫu "
                          "(RRT-Connect: tới lời giải đầu). t đầu, check đầu: trung vị của thời "
                          "gian và số state check tới lời giải đầu. ref = $c^*$ trên C1, C2 và "
                          "$c_{\\min}$ trên C3. p: Mann--Whitney hai phía của cost cuối so với "
                          "RRT\\textsuperscript{*} của nhóm, hiệu chỉnh Holm.",
                  label="tab:main", size="footnotesize",
                  note="Nguồn: reports/experiments/tables/main\\_summary.csv, main\\_tests.csv; "
                       "IQR, số mẫu, bộ nhớ: reports/experiments/summary.md.")
    pt = {(t["instance"], t["metric"]): t for t in ptests if t["reference"] == "RRTstar"}
    rows = []
    for r in order(psumm, OURS):
        if r["label"] not in OURS:
            continue
        t = pt.get((r["instance"], "t_target_20"))
        rows.append([r["instance"].replace("_s100", ""), short(r["label"]),
                     f"{r['t_target_20_reached']}/{r['runs']}",
                     f"{T.vn(r['t_target_20_med'], '.3f')} [{T.vn(r['t_target_20_ci_lo'], '.3f')}; {T.vn(r['t_target_20_ci_hi'], '.3f')}]",
                     f"{T.vn(r['s_target_20_med'], '.0f')} [{T.vn(r['s_target_20_ci_lo'], '.0f')}; {T.vn(r['s_target_20_ci_hi'], '.0f')}]",
                     "" if (t is None or r["label"] == "RRTstar") else T.vn(t["p_holm"], ".2g")])
    T.latex_table(TEX / "tab4_paper.tex",
                  ["Instance", "Planner", "Đạt", "thời gian tới 1,02 c* [s]",
                   "số mẫu tới 1,02 c*", "p Holm"], rows, colspec="llrllr",
                  caption="Tái hiện Informed RRT\\textsuperscript{*}: trung vị [CI 95\\%] của "
                          "thời gian và số mẫu tới $c \\le 1{,}02\\,c^*$, 50 lần chạy, tối đa "
                          "15\\,000 mẫu ($\\infty$: chưa đạt).",
                  label="tab:paper", size="footnotesize",
                  note="Nguồn: reports/experiments/tables/paper\\_summary.csv, paper\\_tests.csv.")


INST_CODE = {"C1_gap0.03_s100": "COne", "C2_w4_s100": "CTwo", "C3_d3_s100": "CThree",
             "C3_d4_s100": "CFour"}
LAB_CODE = {"RRTstar": "Rs", "InformedRRTstar": "Inf", "OMPL-RRTstar": "ORs",
            "OMPL-InformedRRTstar": "OInf", "OMPL-RRTConnect": "OCon"}
WORDS = {1: "One", 2: "Two", 3: "Three", 4: "Four", 5: "Five", 6: "Six"}


def macros(summ, tests, psumm, ptests, runs, pruns) -> None:
    """report/tables/exp_macros.tex: every number quoted in the text of Section 5."""
    m: dict[str, str] = {}
    for r in summ:
        if r["instance"] not in INST_CODE or r["label"] not in LAB_CODE:
            continue
        k = LAB_CODE[r["label"]] + INST_CODE[r["instance"]]
        m[f"ratio{k}"] = T.vn(r["ratio_med"], ".4f")
        m[f"ratioLo{k}"] = T.vn(r["ratio_ci_lo"], ".4f")
        m[f"ratioHi{k}"] = T.vn(r["ratio_ci_hi"], ".4f")
        m[f"tfirst{k}"] = T.vn(r["t_first_med"], ".3f")
        m[f"cfirst{k}"] = T.num(r["checks_first_med"], ".0f")
        m[f"succ{k}"] = f"{r['success']}/{r['runs']}"
        m[f"time{k}"] = T.vn(r["time_total_med"], ".2f")
    for t in tests:
        if t["instance"] in INST_CODE and t["label"] in LAB_CODE:
            ref = LAB_CODE.get(t["reference"], "X")
            key = {"ratio": "p", "checks_first": "pc", "t_first": "pt"}[t["metric"]]
            m[f"{key}{LAB_CODE[t['label']]}vs{ref}{INST_CODE[t['instance']]}"] = T.vn(t["p_holm"], ".2g")
            m[f"A{key}{LAB_CODE[t['label']]}vs{ref}{INST_CODE[t['instance']]}"] = T.vn(t["A"], ".2f")
    for r in psumm:
        if r["label"] not in OURS:
            continue
        inst = r["instance"]
        code = (f"W{WORDS[int(float(inst.split('_w')[1].split('_')[0]))]}" if inst.startswith("C2")
                else f"G{WORDS[round(100 * float(inst.split('gap')[1].split('_')[0]))]}")
        k = LAB_CODE[r["label"]] + code
        m[f"ptt{k}"] = T.vn(r["t_target_20_med"], ".3f")
        m[f"pts{k}"] = T.num(r["s_target_20_med"], ".0f")
        m[f"preach{k}"] = f"{r['t_target_20_reached']}/{r['runs']}"
    for t in ptests:
        if t["metric"] == "t_target_20" and t["label"] == "InformedRRTstar":
            inst = t["instance"]
            code = (f"W{WORDS[int(float(inst.split('_w')[1].split('_')[0]))]}" if inst.startswith("C2")
                    else f"G{WORDS[round(100 * float(inst.split('gap')[1].split('_')[0]))]}")
            m[f"ppt{code}"] = T.vn(t["p_holm"], ".2g")
    # largest Holm p of all time-to-target comparisons (gap, width and tolerance experiments)
    worst = max((t for t in ptests if t["metric"].startswith("t_target")), key=lambda t: t["p_holm"])
    winst = worst["instance"]
    m["pptMax"] = T.vn(worst["p_holm"], ".2g")
    m["pptMaxWhere"] = (f"C2 tỷ lệ {int(float(winst.split('_w')[1].split('_')[0]))}"
                        if winst.startswith("C2") else
                        f"C1 khe {round(100 * float(winst.split('gap')[1].split('_')[0]))}\\%")
    if worst["label"].endswith("-tol"):
        m["pptMaxWhere"] += (", mục tiêu $"
                             + T.vn(1 + int(worst["metric"].split("_")[-1]) / 1000, ".3g") + r"\,c^*$")
    tol = {r["label"]: r for r in psumm if r["label"].endswith("-tol")}
    for lab, code in (("RRTstar-tol", "Rs"), ("InformedRRTstar-tol", "Inf")):
        for t in TARGETS:
            key = T._target_key(t)
            whole, half = int(key) // 10, int(key) % 10 == 5          # "25" -> TwoHalf
            m[f"tol{code}{WORDS[whole]}{'Half' if half else ''}"] = \
                T.vn(tol[lab][f"t_target_{key}_med"], ".3f")
    info = T.read_csv(TAB / "run_info.csv")[0]
    m["MachineCPU"] = str(info["cpu"]).replace("_", r"\_")
    m["MachineCores"] = str(info["cpu_count"])
    m["MachinePython"] = str(info["python"])
    m["MachineNumpy"] = str(info["numpy"])
    m["MachineOMPL"] = str(info["ompl"])
    m["MachineCommit"] = r"\texttt{" + str(info["commit"]) + "}" + (
        " (kèm thay đổi chưa commit)" if str(info["dirty"]) in ("True", "1") else "")
    m["MainWorkers"] = str(info["workers"])
    allr = runs + pruns
    m["nRuns"] = str(len(allr))
    m["nViol"] = str(sum(r["violations"] > 0 for r in allr))
    m["nInvalid"] = str(sum(r["path_valid"] == 0 for r in allr))
    m["nBelowCstar"] = str(sum(1 for r in allr if r["success"] and r["ref_kind"] == "cstar"
                               and r["ratio"] < 1))
    m["minRatio"] = T.vn(min(r["ratio"] for r in allr if r["success"] and r["ref_kind"] == "cstar"), ".5f")
    T.write_macros(TEX / "exp_macros.tex", m, "scripts/build_experiments_summary.py from "
                   "reports/experiments/tables/*.csv")


def md_main(summ, tests) -> str:
    rows = []
    for r in order(summ, MAIN_LABELS):
        rows.append([r["instance"], short(r["label"]),
                     f"{r['success']}/{r['runs']} [{r['rate_lo']:.2f}, {r['rate_hi']:.2f}]",
                     f"{T.num(r['t_first_med'], '.3f')} [{T.num(r['t_first_q1'], '.3f')}, {T.num(r['t_first_q3'], '.3f')}]",
                     T.num(r["checks_first_med"], ".0f"), T.num(r["samples_first_med"], ".0f"),
                     f"{T.num(r['ratio_med'], '.4f')} [{T.num(r['ratio_ci_lo'], '.4f')}, {T.num(r['ratio_ci_hi'], '.4f')}]",
                     ref_name(r), T.num(r["n_state_checks_med"], ".0f"),
                     T.num(r["time_total_med"], ".2f"), T.num(r["peak_mem_mb_med"], ".1f"),
                     r["invalid"]])
    table = md_table(["instance", "planner", "thành công [Wilson 95%]", "t_first [s] trung vị [IQR]",
                      "check tới lời giải đầu", "mẫu tới lời giải đầu",
                      "cost/ref trung vị [CI 95%]", "ref", "check tổng", "thời gian [s]",
                      "bộ nhớ đỉnh [MB]", "lần chạy lỗi"], rows)
    trows = [[t["instance"], short(t["label"]), short(t["reference"]), t["metric"],
              T.num(t["median"], ".4g"), T.num(t["median_ref"], ".4g"), f"{t['A']:.2f}",
              T.num(t["p_holm"], ".2g")] for t in tests]
    ttable = md_table(["instance", "planner", "so với", "đại lượng", "trung vị", "trung vị đối chứng",
                       "A = P(planner < đối chứng)", "p (Holm)"], trows)
    better = [t for t in tests if t["metric"] == "ratio" and t["label"] == "InformedRRTstar"
              and t["reference"] == "RRTstar"]
    sig = [t["instance"] for t in better if t["p_holm"] < 0.05 and t["A"] > 0.5]
    worse = [t["instance"] for t in better if t["p_holm"] < 0.05 and t["A"] < 0.5]
    same_impl = [t for t in tests if t["label"] == "OMPL-RRTstar" and t["metric"] == "ratio"]
    diff_impl = [t["instance"] for t in same_impl if t["p_holm"] < 0.05]
    return f"""## 3. Thí nghiệm chính

Nguồn: `tables/main_summary.csv`, `tables/main_tests.csv`; hình `figures/fig2_cost_time.pdf`, `figures/fig3_success_time.pdf`, `figures/figA_cost_samples.pdf`, `figures/figA_box_cost.pdf`; bảng LaTeX `report/tables/tab2_main.tex`.

### 3.1 Bảng tổng hợp

{table}

### 3.2 Kiểm định (Mann–Whitney hai phía, Holm trên toàn bảng)

{ttable}

### 3.3 Đọc kết quả (tính từ bảng trên)

- Cost cuối của Informed RRT\\* nhỏ hơn RRT\\* có ý nghĩa (p Holm < 0,05, A > 0,5) ở: {", ".join(sig) if sig else "không instance nào"}; lớn hơn có ý nghĩa ở: {", ".join(worse) if worse else "không instance nào"}.
- RRT\\* của nhóm so với RRT\\* của OMPL (cùng 10 000 mẫu, cùng bộ kiểm tra va chạm): khác biệt cost cuối có ý nghĩa ở {", ".join(diff_impl) if diff_impl else "không instance nào"}. OMPL dùng goal bias 5 % mặc định nên thường có lời giải đầu sớm hơn; RRT\\* của nhóm lấy mẫu đều thuần túy như trong paper.
- Trước lời giải đầu hai planner của nhóm dựng cùng một cây (cùng seed), nên cột "check tới lời giải đầu" của RRT\\* và Informed RRT\\* trùng nhau từng lần chạy; khác biệt chỉ đến sau lời giải đầu."""


def md_paper(psumm, ptests, info) -> str:
    rows = []
    for r in order(psumm, OURS + ["RRTstar-tol", "InformedRRTstar-tol"]):
        rows.append([r["instance"], short(r["label"]) + (" (dừng ở 1 %)" if r["label"].endswith("-tol") else ""),
                     f"{r['t_target_20_reached']}/{r['runs']}",
                     f"{T.num(r['t_target_20_med'], '.3f')} [{T.num(r['t_target_20_ci_lo'], '.3f')}, {T.num(r['t_target_20_ci_hi'], '.3f')}]",
                     f"{T.num(r['s_target_20_med'], '.0f')} [{T.num(r['s_target_20_ci_lo'], '.0f')}, {T.num(r['s_target_20_ci_hi'], '.0f')}]"])
    table = md_table(["instance", "planner", "đạt 1,02 c*", "thời gian tới 1,02 c* [s] trung vị [CI 95%]",
                      "số mẫu tới 1,02 c* trung vị [CI 95%]"], rows)
    tol = [r for r in psumm if r["label"].endswith("-tol")]
    trow = []
    for t in TARGETS:
        k = T._target_key(t)
        trow.append([f"{100 * (t - 1):.1f} %"] + [
            f"{r[f't_target_{k}_reached']}/{r['runs']}: {T.num(r[f't_target_{k}_med'], '.3f')} [{T.num(r[f't_target_{k}_ci_lo'], '.3f')}, {T.num(r[f't_target_{k}_ci_hi'], '.3f')}]"
            for r in tol])
    ttable = md_table(["mục tiêu trên c*"] + [short(r["label"]) for r in tol], trow)
    prow = [[t["instance"], t["metric"], T.num(t["median"], ".4g"), T.num(t["median_ref"], ".4g"),
             f"{t['A']:.2f}", T.num(t["p_holm"], ".2g")] for t in ptests]
    ptable = md_table(["instance", "đại lượng", "trung vị Informed", "trung vị RRT*",
                       "A = P(Informed < RRT*)", "p (Holm)"], prow)
    med = {(r["instance"], r["label"]): r["t_target_20_med"] for r in psumm}
    c2 = sorted({r["instance"] for r in psumm if r["instance"].startswith("C2")},
                key=lambda n: float(n.split("_w")[1].split("_")[0]))
    lines = []
    for inst in (c2[0], c2[-1]):
        a, b = med[(inst, "RRTstar")], med[(inst, "InformedRRTstar")]
        ratio = "∞ (RRT\\* chưa đạt ở trung vị)" if math.isinf(a) else f"{a / b:.1f}"
        lines.append(f"`{inst}`: trung vị RRT\\* {T.num(a, '.3f')} s, Informed {T.num(b, '.3f')} s, tỷ số {ratio}")
    c1 = sorted({r["instance"] for r in psumm if r["instance"].startswith("C1")},
                key=lambda n: -float(n.split("gap")[1].split("_")[0]))
    gaps = [f"{100 * float(n.split('gap')[1].split('_')[0]):.0f} %" for n in (c1[0], c1[-1])]
    gap_lines = [f"{short(lab)} {T.num(med[(c1[0], lab)], '.3f')} s → {T.num(med[(c1[-1], lab)], '.3f')} s"
                 for lab in OURS]
    return f"""## 4. Tái hiện thí nghiệm của paper Informed RRT\\*

Nguồn: `tables/paper_summary.csv`, `tables/paper_tests.csv`; hình `figures/fig6_width_{{time,samples}}.pdf` (độ rộng bản đồ, C2), `figures/fig7_gap_{{time,samples}}.pdf` (khe hẹp, C1), `figures/fig9_tolerance_time.pdf` (độ chặt mục tiêu); bảng LaTeX `report/tables/tab4_paper.tex`.

### 4.1 Thời gian và số mẫu tới 1,02·c\\*

{table}

### 4.2 Độ chặt của mục tiêu (C2_w2_s100, dừng ở 1 %)

{ttable}

### 4.3 Kiểm định Informed RRT\\* so với RRT\\* (Mann–Whitney hai phía, Holm trên toàn bảng; chưa đạt = ∞)

{ptable}

### 4.4 Đối chiếu với paper

- Paper (Hình 8): thời gian của RRT\\* tăng theo độ rộng bản đồ, còn của Informed RRT\\* gần như không phụ thuộc độ rộng. Ở đây: {"; ".join(lines)}.
- Paper (Hình 10) thay đổi tỷ lệ khe, với mục tiêu là một đường rẻ hơn đường vòng qua vật cản. Tường của C1 chắn kín bản đồ nên không có đường vòng; ở đây mục tiêu vẫn là 1,02·c\\*. Trên C1, từ khe {gaps[0]} tới khe {gaps[-1]}: {"; ".join(gap_lines)}.
- Khác biệt với paper: mã Python (paper: C++), 50 thay vì 100 lần chạy, trần 15 000 mẫu, đo trên {info[1]['cpu']} với {info[1]['workers']} lần chạy song song; so sánh nên đọc theo xu hướng và theo số mẫu, không theo giá trị tuyệt đối của thời gian."""


def md_validity(runs, pruns) -> str:
    allr = runs + pruns
    n = len(allr)
    bad = sum(r["violations"] > 0 for r in allr)
    inval = sum(r["path_valid"] == 0 for r in allr)
    to = sum(r["timeout"] for r in allr)
    err = sum(r["error"] for r in allr)
    neg = [r for r in allr if r["success"] and r["ref_kind"] == "cstar" and r["ratio"] < 1]
    worst = min((r["ratio"] for r in neg), default=math.nan)
    return f"""## 5. Kiểm tra tính hợp lệ của mọi lần chạy

Nguồn: `tables/main_runs.csv`, `tables/paper_runs.csv` (một dòng mỗi lần chạy).

- Tổng {n} lần chạy; vi phạm bất biến `check_result`: {bad}; đường đi không qua được bộ kiểm tra mới (`path_valid = 0`): {inval}; quá hạn cứng (`timeout`): {to}; lỗi ngoại lệ: {err}.
- Lần chạy có cost < c\\* trên bản đồ 2-D: {len(neg)} (nhỏ nhất cost/c\\* = {T.num(worst, '.5f')}). Đây không phải lỗi: bộ kiểm tra rời rạc cho phép cắt góc hộp sâu tối đa δ/2 (`reports/core_env/theory.md`, Mệnh đề 8), còn c\\* tính cho hộp chính xác."""


def section0(info) -> str:
    rows = [[i["config"], i["jobs"], i["workers"], i["wall_s"], f"{i['commit']}{' (+ thay đổi chưa commit)' if str(i['dirty']) in ('True', '1') else ''}",
             i["start"]] for i in info]
    m = info[0]
    return f"""## 0. Cấu hình và máy chạy

Nguồn: `tables/run_info.csv` (chép từ `raw/*.jsonl.meta.json` của runner); cấu hình ở `configs/main.yaml`, `configs/paper_repro.yaml`.

{md_table(["config", "số lần chạy", "chạy song song", "thời gian [s]", "commit", "bắt đầu"], rows)}

- Máy: {m['cpu']}, {m['cpu_count']} CPU, {m['mem_total_gb']} GB RAM, {m['platform']}; Python {m['python']}, numpy {m['numpy']}, scipy {m['scipy']}, OMPL {m['ompl']}.
- Seed của lần chạy `k` trên instance `I` là `run_seed(I, k)` (`src/sbp/bench/runner.py`), như nhau cho mọi planner: các lần chạy được ghép cặp."""


def stage2() -> None:
    info = T.read_csv(TAB / "run_info.csv")
    summ = T.read_csv(TAB / "main_summary.csv")
    tests = T.read_csv(TAB / "main_tests.csv")
    runs = T.read_csv(TAB / "main_runs.csv")
    psumm = T.read_csv(TAB / "paper_summary.csv")
    ptests = T.read_csv(TAB / "paper_tests.csv")
    pruns = T.read_csv(TAB / "paper_runs.csv")
    figures(info, summ, T.read_csv(TAB / "main_curves_time.csv"),
            T.read_csv(TAB / "main_curves_samples.csv"), runs, psumm)
    tex_tables(summ, tests, psumm, ptests)
    macros(summ, tests, psumm, ptests, runs, pruns)
    P.write([P.header("Thực nghiệm chính và tái hiện paper", "build_experiments_summary.py",
                      "0, 3–5", "1–2"),
             section0(info), P.theory(), md_main(summ, tests), md_paper(psumm, ptests, info),
             md_validity(runs, pruns)])


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--from-tables", action="store_true", help="skip stage 1 (raw -> CSV)")
    args = ap.parse_args()
    if not args.from_tables:
        if (RAW / "main.jsonl").exists() and (RAW / "paper_repro.jsonl").exists():
            stage1()
        else:
            print("  raw JSONL missing: building from the committed CSVs only")
    stage2()


if __name__ == "__main__":
    main()

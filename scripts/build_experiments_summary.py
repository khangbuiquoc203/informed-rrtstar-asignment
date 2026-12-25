"""One command for every table and figure of Section 5 (main experiment + paper reproduction).

    python scripts/build_experiments_summary.py            # raw JSONL (if present) -> CSV -> all
    python scripts/build_experiments_summary.py --from-tables   # CSV -> figures, LaTeX, summary

Stage 1 (needs reports/experiments/raw/{main,paper_repro}.jsonl from scripts/run_experiments.py)
writes reports/experiments/tables/*.csv. Stage 2 reads only those CSVs: it recomputes the
statistical tests from the per-run CSVs and writes reports/experiments/figures/*.pdf,
report/tables/{tab2_main,tab3_quality,tab4_paper,exp_macros}.tex and
reports/experiments/summary.md (sections 1-2 copied from reports/experiments/theory.md).
The raw JSONL files are not committed; the CSVs are, so stage 2 runs on any clone.
"""

from __future__ import annotations

import argparse
import itertools
import json
import math
from pathlib import Path

import numpy as np

from _summary import Part, md_table
from sbp import config
from sbp.analysis import plots
from sbp.analysis import tables as T
from sbp.analysis.stats import holm
from sbp.bench.runner import load_runs
from sbp.env.generators import get_problem

P = Part("experiments", "`scripts/run_experiments.py configs/main.yaml` và "
         "`configs/paper_repro.yaml`, rồi stage 1 của `scripts/build_experiments_summary.py`")
ENVS = Part("envs", "`scripts/certify_c3.py`")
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
    T.write_csv(TAB / "main_curves_time.csv", T.curve_rows(raw, time_grid(raw), axis=0))
    T.write_csv(TAB / "main_curves_samples.csv", T.curve_rows(raw, SAMPLE_GRID, axis=1))

    raw = load_runs(RAW / "paper_repro.jsonl")
    runs = T.run_rows(raw, TARGETS)
    T.write_csv(TAB / "paper_runs.csv", runs)
    cols = [f"{k}_target_{T._target_key(t)}" for t in TARGETS for k in ("t", "s")]
    T.write_csv(TAB / "paper_summary.csv", T.summary_rows(runs, extra=cols))
    print("  stage 1: wrote reports/experiments/tables/*.csv")


# ---------------------------------------------------------------------------------------------
# stage 2: CSV -> tests, figures, LaTeX, summary.md
# ---------------------------------------------------------------------------------------------

def main_tests(runs: list[dict]) -> list[dict]:
    """Tests of the main experiment; one Holm family per (metric, reference). Every planner is
    compared with the project's RRT*, and the project's Informed RRT* also with OMPL's
    RRT-Connect (the baseline the topic asks for) and OMPL's Informed RRT*."""
    out = []
    for metric in ("ratio", "checks_first", "t_first"):
        out += T.compare_rows(runs, metric, "RRTstar",
                              ["InformedRRTstar", "OMPL-RRTConnect", "OMPL-RRTstar"])
    for ref in ("OMPL-InformedRRTstar", "OMPL-RRTConnect"):
        out += T.compare_rows(runs, "ratio", ref, ["InformedRRTstar"])
    return out


def paper_tests(runs: list[dict]) -> list[dict]:
    """Informed RRT* against RRT* on time / samples to each target of the paper reproduction."""
    main = [r for r in runs if not r["label"].endswith("-tol")]
    out = []
    for metric in ("t_target_20", "s_target_20"):
        out += T.compare_rows(main, metric, "RRTstar", ["InformedRRTstar"])
    tol = [r for r in runs if r["label"].endswith("-tol")]
    for t in TARGETS:
        out += T.compare_rows(tol, f"t_target_{T._target_key(t)}", "RRTstar-tol",
                              ["InformedRRTstar-tol"])
    return out


def short(lab: str) -> str:
    return (lab.replace("OMPL-", "OMPL ").replace("InformedRRTstar", "Informed RRT*")
            .replace("RRTstar", "RRT*").replace("RRTConnect", "RRT-Connect").replace("-tol", ""))


def tex_short(lab: str) -> str:
    return short(lab).replace("*", r"\textsuperscript{*}")


def cover_ratio(name: str) -> float:
    """Smallest c / c_min for which the informed set E(c) contains the whole map X.

    f(x) = |x - start| + |x - goal| is convex, so its maximum over the box X is attained at a
    vertex, and E(c) = {f <= c} contains X exactly when c >= max f. From that cost on, informed
    sampling is uniform sampling of X.
    """
    p = get_problem(name)
    far = max(np.linalg.norm(np.array(v) - p.start) + np.linalg.norm(np.array(v) - p.goal)
              for v in itertools.product(*zip(p.lo, p.hi)))
    return float(far / np.linalg.norm(p.goal - p.start))


def ref_name(row: dict) -> str:
    return "c*" if row["ref_kind"] == "cstar" else "c_min"


def figures(summ, curves_t, curves_s, runs, psumm) -> None:
    insts = sorted({r["instance"] for r in summ}, key=lambda n: (n[:2], n))
    kind = {r["instance"]: r["ref_kind"] for r in summ}
    plots.cost_curves(curves_t, insts, MAIN_LABELS, FIG / "fig2_cost_time.pdf",
                      xlabel="thời gian [s]", ref_kind=kind)
    plots.cost_curves(curves_s, insts, [x for x in MAIN_LABELS if x != "OMPL-RRTConnect"],
                      FIG / "figA_cost_samples.pdf", xlabel="số mẫu", ref_kind=kind)
    plots.success_curves(curves_t, insts, MAIN_LABELS, FIG / "fig3_success_time.pdf",
                         xlabel="thời gian [s]")
    plots.boxplots(runs, insts, MAIN_LABELS, FIG / "figA_box_cost.pdf", ref_kind=kind)
    width = {r["instance"]: float(r["instance"].split("_w")[1].split("_")[0])
             for r in psumm if r["instance"].startswith("C2")}
    gap = {r["instance"]: 100 * float(r["instance"].split("gap")[1].split("_")[0])
           for r in psumm if r["instance"].startswith("C1")}
    for col, unit in (("t_target_20", "thời gian [s]"), ("s_target_20", "số mẫu")):
        tag = "time" if col.startswith("t") else "samples"
        plots.target_curves(psumm, width, OURS, col, FIG / f"fig6_width_{tag}.pdf",
                            xlabel=r"tỷ lệ độ rộng bản đồ $\rho$ (C2)",
                            ylabel=unit + r" tới $c \leq 1{,}02\,c^*$")
        plots.target_curves(psumm, gap, OURS, col, FIG / f"fig7_gap_{tag}.pdf",
                            xlabel="độ cao khe [% chiều cao tường] (C1)",
                            ylabel=unit + r" tới $c \leq 1{,}02\,c^*$")
    rows, x_of = [], {}
    for r in (r for r in psumm if r["label"].endswith("-tol")):
        for t in TARGETS:
            k = T._target_key(t)
            x_of[k] = 100 * (t - 1)
            rows.append({"instance": k, "label": r["label"].removesuffix("-tol"),
                         "t_med": r[f"t_target_{k}_med"], "t_ci_lo": r[f"t_target_{k}_ci_lo"],
                         "t_ci_hi": r[f"t_target_{k}_ci_hi"]})
    plots.target_curves(rows, x_of, OURS, "t", FIG / "fig9_tolerance_time.pdf", width=0.6,
                        xlabel=r"mục tiêu: % trên $c^*$ (C2, $\rho = 2$)",
                        ylabel="thời gian tới mục tiêu [s]")


def order(rows: list[dict], labels: list[str]) -> list[dict]:
    """Rows sorted by instance, then by the position of the label in ``labels``."""
    pos = {lab: i for i, lab in enumerate(labels)}
    return sorted(rows, key=lambda r: (r["instance"], pos.get(r["label"], len(pos)), r["label"]))


def tex_tables(out: Path, summ, tests, psumm, ptests) -> None:
    pv = {(t["instance"], t["label"], t["metric"]): t for t in tests if t["reference"] == "RRTstar"}
    main = [r for r in order(summ, MAIN_LABELS) if r["label"] in MAIN_LABELS]
    # size of the Holm family behind the p column of each table (one metric, one reference)
    n_main = sum(t["metric"] == "ratio" and t["reference"] == "RRTstar" for t in tests)
    n_paper = sum(t["metric"] == "t_target_20" and t["reference"] == "RRTstar" for t in ptests)
    rows = []
    for r in main:
        t = pv.get((r["instance"], r["label"], "ratio"))
        rows.append([T.tex_instance(r["instance"]), tex_short(r["label"]),
                     f"{r['success']}/{r['runs']}",
                     f"{T.vn(r['t_first_med'], '.3f')} [{T.vn(r['t_first_q1'], '.3f')}; {T.vn(r['t_first_q3'], '.3f')}]",
                     T.vn(r["checks_first_med"], ".0f"),
                     f"{T.vn(r['ratio_med'], '.4f')} [{T.vn(r['ratio_ci_lo'], '.4f')}; {T.vn(r['ratio_ci_hi'], '.4f')}]",
                     "" if t is None else T.pval(t["p_holm"])])
    T.latex_table(out / "tab2_main.tex",
                  ["Instance", "Planner", "Thành công", "$t$ đầu [s]", "Check đầu",
                   "Cost/ref", "$p$ Holm"], rows, colspec="lllrrrr",
                  caption="Thí nghiệm chính: 50 lần chạy ghép cặp mỗi planner, 10\\,000 mẫu "
                          "(RRT-Connect: tới lời giải đầu). $t$ đầu, check đầu: thời gian (trung vị "
                          "[tứ phân vị]) và số state check (trung vị) tới lời giải đầu. Cost/ref: "
                          "trung vị [khoảng tin cậy 95\\%] của chi phí cuối chia cho $c^*$ (C1, C2) "
                          "hoặc $c_{\\min}$ (C3). $p$: Mann--Whitney hai phía của chi phí cuối so với "
                          f"RRT\\textsuperscript{{*}} của nhóm, hiệu chỉnh Holm trên {n_main} so sánh của bảng.",
                  label="tab:main", size="footnotesize", tabcolsep="4pt", group="rule",
                  note="Nguồn: reports/experiments/tables/main\\_summary.csv, main\\_tests.csv.")
    rows = [[T.tex_instance(r["instance"]), tex_short(r["label"]),
             T.vn(r["n_state_checks_med"], ".0f"), T.vn(r["n_nodes_med"], ".0f"),
             T.vn(r["time_total_med"], ".2f"), T.vn(r["peak_mem_mb_med"], ".1f"),
             T.vn(r["clearance_med"], ".3f"), T.vn(r["smoothness_med"], ".1f")] for r in main]
    T.latex_table(out / "tab3_quality.tex",
                  ["Instance", "Planner", "Tổng check", "Số đỉnh", "Thời gian [s]", "Bộ nhớ [MB]",
                   "Clearance", "Góc quay [rad]"], rows, colspec="llrrrrrr",
                  caption="Thí nghiệm chính: chi phí tính toán của cả lần chạy và chất lượng hình "
                          "học của đường đi cuối, trung vị của 50 lần chạy. Bộ nhớ: phần bộ nhớ "
                          "thường trú đỉnh (peak RSS) tăng thêm trong lần chạy. Clearance: khoảng "
                          "cách nhỏ nhất từ đường đi tới vật cản. Góc quay: tổng các góc đổi hướng "
                          "dọc đường đi, dùng để đo độ trơn (0 với đường thẳng). "
                          "Tứ phân vị (Q1, Q3) của mọi đại lượng được ghi đầy đủ trong "
                          "\\texttt{reports/experiments/tables/main\\_summary.csv}.",
                  label="tab:quality", size="footnotesize", tabcolsep="5pt", group="rule",
                  note="Nguồn: reports/experiments/tables/main\\_summary.csv.")
    pt = {(t["instance"], t["metric"]): t for t in ptests if t["reference"] == "RRTstar"}
    rows = []
    for r in order(psumm, OURS):
        if r["label"] not in OURS:
            continue
        t = pt.get((r["instance"], "t_target_20"))
        rows.append([T.tex_instance(r["instance"]), tex_short(r["label"]),
                     f"{r['t_target_20_reached']}/{r['runs']}",
                     f"{T.vn(r['t_target_20_med'], '.3f')} [{T.vn(r['t_target_20_ci_lo'], '.3f')}; {T.vn(r['t_target_20_ci_hi'], '.3f')}]",
                     f"{T.vn(r['s_target_20_med'], '.0f')} [{T.vn(r['s_target_20_ci_lo'], '.0f')}; {T.vn(r['s_target_20_ci_hi'], '.0f')}]",
                     "" if (t is None or r["label"] == "RRTstar") else T.pval(t["p_holm"])])
    T.latex_table(out / "tab4_paper.tex",
                  ["Instance", "Planner", "Đạt", "Thời gian tới mục tiêu [s]",
                   "Số mẫu tới mục tiêu", "$p$ Holm"],
                  rows, colspec="lllrrr",
                  caption="Tái hiện bài báo Informed RRT\\textsuperscript{*}: trung vị [khoảng tin cậy "
                          "95\\%] của thời gian và số mẫu tới mục tiêu $c \\le 1{,}02\\,c^*$, 50 lần "
                          "chạy ghép cặp, tối đa 15\\,000 mẫu. Đạt: số lần chạy tới được mục tiêu; "
                          "$\\infty$: quá nửa số lần chạy chưa tới. $p$: Mann--Whitney hai phía của "
                          f"thời gian, hiệu chỉnh Holm trên {n_paper} so sánh của bảng.",
                  label="tab:paper", size="footnotesize", group="blank",
                  note="Nguồn: reports/experiments/tables/paper\\_summary.csv, paper\\_tests.csv.")


INST_CODE = {"C1_gap0.03_s100": "COne", "C2_w4_s100": "CTwo", "C3_d3_s100": "CThree",
             "C3_d4_s100": "CFour"}
LAB_CODE = {"RRTstar": "Rs", "InformedRRTstar": "Inf", "OMPL-RRTstar": "ORs",
            "OMPL-InformedRRTstar": "OInf", "OMPL-RRTConnect": "OCon"}
WORDS = {1: "One", 2: "Two", 3: "Three", 4: "Four", 5: "Five", 6: "Six"}


def overtake(curves, instance: str) -> float:
    """First time of the grid from which Informed RRT*'s median cost stays below RRT*'s."""
    med = {lab: {r["x"]: r["median"] for r in curves if (r["instance"], r["label"]) == (instance, lab)}
           for lab in OURS}
    xs = sorted(med["RRTstar"])
    behind = [x for x in xs if not med["InformedRRTstar"][x] < med["RRTstar"][x]]
    return min(x for x in xs if not behind or x > max(behind))


def macros(out: Path, summ, tests, psumm, ptests, runs, pruns, curves) -> None:
    """exp_macros.tex: every number quoted in the text of Section 5."""
    m: dict[str, str] = {}
    for r in summ:
        if r["instance"] not in INST_CODE or r["label"] not in LAB_CODE:
            continue
        k = LAB_CODE[r["label"]] + INST_CODE[r["instance"]]
        m[f"ratio{k}"] = T.vn(r["ratio_med"], ".4f")
        m[f"ratioLo{k}"] = T.vn(r["ratio_ci_lo"], ".4f")
        m[f"ratioHi{k}"] = T.vn(r["ratio_ci_hi"], ".4f")
        m[f"tfirst{k}"] = T.vn(r["t_first_med"], ".3f")
        m[f"cfirst{k}"] = T.vn(r["checks_first_med"], ".0f")
        m[f"succ{k}"] = f"{r['success']}/{r['runs']}"
        m[f"time{k}"] = T.vn(r["time_total_med"], ".2f")
        m[f"checks{k}"] = T.vn(r["n_state_checks_med"], ".0f")
        m[f"clear{k}"] = T.vn(r["clearance_med"], ".3f")
        m[f"turn{k}"] = T.vn(r["smoothness_med"], ".1f")
    for t in tests:
        if t["instance"] in INST_CODE and t["label"] in LAB_CODE:
            ref = LAB_CODE.get(t["reference"], "X")
            key = {"ratio": "p", "checks_first": "pc", "t_first": "pt"}[t["metric"]]
            m[f"{key}{LAB_CODE[t['label']]}vs{ref}{INST_CODE[t['instance']]}"] = T.pval(t["p_holm"])
            m[f"A{key}{LAB_CODE[t['label']]}vs{ref}{INST_CODE[t['instance']]}"] = T.vn(t["A"], ".2f")
    for r in psumm:
        if r["label"] not in OURS:
            continue
        inst = r["instance"]
        code = (f"W{WORDS[int(float(inst.split('_w')[1].split('_')[0]))]}" if inst.startswith("C2")
                else f"G{WORDS[round(100 * float(inst.split('gap')[1].split('_')[0]))]}")
        k = LAB_CODE[r["label"]] + code
        m[f"ptt{k}"] = T.vn(r["t_target_20_med"], ".3f")
        m[f"pts{k}"] = T.vn(r["s_target_20_med"], ".0f")
        m[f"preach{k}"] = f"{r['t_target_20_reached']}/{r['runs']}"
    for t in ptests:
        if t["metric"] == "t_target_20" and t["label"] == "InformedRRTstar":
            inst = t["instance"]
            code = (f"W{WORDS[int(float(inst.split('_w')[1].split('_')[0]))]}" if inst.startswith("C2")
                    else f"G{WORDS[round(100 * float(inst.split('gap')[1].split('_')[0]))]}")
            m[f"ppt{code}"] = T.pval(t["p_holm"])
    # the same tests with one Holm family for all comparisons of the main experiment
    m["nTests"] = str(len(tests))
    for t, pa in zip(tests, holm([t["p"] for t in tests])):
        if t["metric"] == "ratio":
            m[f"pAll{LAB_CODE[t['label']]}vs{LAB_CODE[t['reference']]}{INST_CODE[t['instance']]}"] = \
                T.pval(pa)
    # largest Holm p of all time-to-target comparisons (gap, width and tolerance experiments)
    worst = max((t for t in ptests if t["metric"].startswith("t_target")), key=lambda t: t["p_holm"])
    m["pptMax"] = T.pval(worst["p_holm"])
    m["pptMaxWhere"] = T.tex_instance(worst["instance"])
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
        m[f"tol{code}Factor"] = T.vn(tol[lab]["t_target_10_med"] / tol[lab]["t_target_30_med"], ".1f")
    # median samples to the first solution (the same for both planners), then from there to the
    # target: per gap height on C1, per width ratio on C2
    def phases(name: str) -> tuple[float, dict[str, float]]:
        rs = {lab: [r for r in pruns if (r["instance"], r["label"]) == (name, lab)] for lab in OURS}
        first = {float(np.median([r["samples_first"] for r in v])) for v in rs.values()}
        return first.pop(), {lab: float(np.median([r["s_target_20"] - r["samples_first"] for r in v]))
                             for lab, v in rs.items()}

    after: dict[str, list[float]] = {lab: [] for lab in OURS}
    for g in (5, 4, 3, 2):
        first, rest = phases(f"C1_gap0.0{g}_s100")
        m[f"psFirstG{WORDS[g]}"] = T.vn(first, ".0f")
        for lab in OURS:
            after[lab].append(rest[lab])
    for lab, v in after.items():
        m[f"psAfterMin{LAB_CODE[lab]}"] = T.vn(min(v), ".0f")
        m[f"psAfterMax{LAB_CODE[lab]}"] = T.vn(max(v), ".0f")
    for w in range(1, 7):
        first, rest = phases(f"C2_w{w}_s100")
        m[f"psFirstW{WORDS[w]}"] = T.vn(first, ".0f")
        for lab in OURS:
            m[f"psAfter{LAB_CODE[lab]}W{WORDS[w]}"] = T.vn(rest[lab], ".0f")
    # C3: how far the final costs are from c* for sure (c* <= length of the feasibility
    # certificate, an exactly valid path) and when E(c) contains the whole map
    cert = {r["problem"]: float(r["ratio"]) for r in ENVS.read("c3_certificates.csv")}
    for name, code in (("C3_d3_s100", "CThree"), ("C3_d4_s100", "CFour")):
        med = next(r["ratio_med"] for r in summ if (r["instance"], r["label"]) == (name, "RRTstar"))
        m[f"cert{code}"] = T.vn(math.ceil(1000 * cert[name]) / 1000, ".3f")
        if med > cert[name]:                 # otherwise the certificate proves no gap
            m[f"gapMinRs{code}"] = T.vn(math.floor(100 * (med / cert[name] - 1)), ".0f") + r"\%"
        cover = cover_ratio(name)
        m[f"cover{code}"] = T.vn(math.ceil(1000 * cover) / 1000, ".3f")
        final = [r["ratio"] for r in runs if (r["instance"], r["label"]) == (name, "InformedRRTstar")]
        m[f"nCoverInf{code}"] = f"{sum(x >= cover for x in final)}/{len(final)}"
    # Informed RRT* against RRT* on wall time for the same number of samples, paired runs
    slower = []
    for name, code in INST_CODE.items():
        t = {lab: {r["run"]: r["time_total"] for r in runs if (r["instance"], r["label"]) == (name, lab)}
             for lab in OURS}
        rs, inf = t["RRTstar"], t["InformedRRTstar"]
        slower.append(sum(inf[k] > rs[k] for k in rs))
        m[f"slowInf{code}"] = T.vn(np.median(list(inf.values())) / np.median(list(rs.values())), ".1f")
    m["nSlowInfMin"] = f"{min(slower)}/{len(rs)}"
    m["crossInfCThree"] = T.vn(overtake(curves, "C3_d3_s100"), ".1f")
    lo = {r["rate_lo"] for r in summ if r["success"] == r["runs"] == 50}
    m["wilsonLo"] = T.vn(100 * lo.pop(), ".1f") + r"\%"
    info = T.read_csv(TAB / "run_info.csv")[0]
    m["MachineCPU"] = str(info["cpu"]).replace("_", r"\_")
    m["MachineCores"] = str(info["cpu_count"])
    m["MachinePython"] = str(info["python"])
    m["MachineNumpy"], m["MachineScipy"] = str(info["numpy"]), str(info["scipy"])
    m["MachineRAM"] = T.vn(info["mem_total_gb"], ".1f")
    for r, name in zip(T.read_csv(TAB / "run_info.csv"), ("Main", "Paper")):
        m[f"{name}Minutes"] = T.vn(r["wall_s"] / 60, ".0f")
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
    T.write_macros(out / "exp_macros.tex", m, "scripts/build_experiments_summary.py from "
                   "reports/experiments/tables/*.csv")


def write_tex(out: Path) -> None:
    """Tables 6-8 and exp_macros.tex from the committed CSVs."""
    summ, tests, psumm, ptests, runs, pruns, curves = (T.read_csv(TAB / f"{n}.csv") for n in (
        "main_summary", "main_tests", "paper_summary", "paper_tests", "main_runs", "paper_runs",
        "main_curves_time"))
    tex_tables(out, summ, tests, psumm, ptests)
    macros(out, summ, tests, psumm, ptests, runs, pruns, curves)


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
    qrows = [[r["instance"], short(r["label"]), T.num(r["n_state_checks_med"], ".0f"),
              T.num(r["n_nodes_med"], ".0f"), T.num(r["clearance_med"], ".4f"),
              T.num(r["smoothness_med"], ".3f")] for r in order(summ, MAIN_LABELS)]
    qtable = md_table(["instance", "planner", "check tổng", "số đỉnh", "clearance",
                       "tổng góc quay [rad]"], qrows)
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

### 3.2 Chất lượng đường đi và số đỉnh (trung vị)

Clearance là khoảng cách nhỏ nhất từ đường đi cuối tới một vật cản; tổng góc quay đo độ trơn (0 với đường thẳng).

{qtable}

### 3.3 Kiểm định (Mann–Whitney hai phía)

Hiệu chỉnh Holm theo từng họ: mỗi cặp (đại lượng, planner đối chứng) là một họ, gồm mọi instance và planner của cặp đó.

{ttable}

### 3.4 Đọc kết quả (tính từ bảng trên)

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

### 4.3 Kiểm định Informed RRT\\* so với RRT\\* (Mann–Whitney hai phía, Holm theo từng đại lượng; chưa đạt = ∞)

{ptable}

### 4.4 Đối chiếu với paper

- Paper (Hình 8): thời gian của RRT\\* tăng theo độ rộng bản đồ, còn của Informed RRT\\* gần như không phụ thuộc độ rộng. Ở đây: {"; ".join(lines)}.
- Paper (Hình 10) thay đổi tỷ lệ khe, với mục tiêu là một đường rẻ hơn đường vòng qua vật cản. Tường của C1 chắn kín bản đồ nên không có đường vòng; ở đây mục tiêu vẫn là 1,02·c\\*. Trên C1, từ khe {gaps[0]} tới khe {gaps[-1]}: {"; ".join(gap_lines)}.
- Khác biệt với paper: 50 thay vì 100 lần chạy, trần 15 000 mẫu; bước lái η = 5 cố định, trong khi paper đặt bước lái bằng bán kính nối ở mỗi vòng, và với Informed RRT\\* tính bán kính cho bài toán con trong E(c); đo trên {info[1]['cpu']} với {info[1]['workers']} lần chạy song song; so sánh nên đọc theo xu hướng và theo số mẫu, không theo giá trị tuyệt đối của thời gian."""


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
    runs = T.read_csv(TAB / "main_runs.csv")
    psumm = T.read_csv(TAB / "paper_summary.csv")
    pruns = T.read_csv(TAB / "paper_runs.csv")
    T.write_csv(TAB / "main_tests.csv", main_tests(runs))
    T.write_csv(TAB / "paper_tests.csv", paper_tests(pruns))
    tests, ptests = T.read_csv(TAB / "main_tests.csv"), T.read_csv(TAB / "paper_tests.csv")
    figures(summ, T.read_csv(TAB / "main_curves_time.csv"),
            T.read_csv(TAB / "main_curves_samples.csv"), runs, psumm)
    write_tex(TEX)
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

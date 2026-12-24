"""Build reports/fcit_lite/summary.md and the FCITLite tables of the report.

Sections 0 and 3 are generated from the CSV files and the constants of
scripts/fcit_lite_study.py; sections 1-2 are copied from reports/fcit_lite/theory.md.
The comparison with RRT* and Informed RRT* (tables/vs_rrtstar.csv) uses the runs of the main
experiment (reports/experiments/tables/main_runs.csv) on the instances that both studies share:
same maps, same delta, same CollisionChecker, so the numbers of state checks are comparable.
Also writes report/tables/{tabE2_fcit,tabE3_fcit_rrtstar,fcit_macros}.tex.

Usage:
    python scripts/build_fcit_lite_summary.py
"""

from __future__ import annotations

import statistics
from pathlib import Path

import fcit_lite_study as S
from _summary import Part, md_table
from sbp.analysis import tables as T
from sbp.analysis.stats import holm, mann_whitney, median_iqr
from sbp.config import LATEX_DIR

P = Part("fcit_lite", "`scripts/fcit_lite_study.py`")
MAIN = Part("experiments", "`scripts/build_experiments_summary.py`")
OTHERS = {"RRTstar": "RRT*", "InformedRRTstar": "Informed RRT*"}
SOURCE = "scripts/build_fcit_lite_summary.py"
TAG = {"C1_gap0.03_s100": "COne", "C2_w2_s100": "CTwo", "C3_d3_s100": "CThree",
       "C3_d4_s100": "CFour"}


def pct(x: float) -> str:
    return f"{100 * x:.1f}%"


def compare(runs: list[dict], main: list[dict]) -> list[dict]:
    """FCITLite (S.MAX_SAMPLES samples) against the project's RRT* and Informed RRT* (full budget
    of the main experiment) on the shared instances: final cost / reference and state checks.
    p: two-sided Mann–Whitney on the final cost, Holm over all rows of the table; A = P(FCITLite
    is cheaper)."""
    rows, tested = [], []
    for name in S.INSTANCES:
        others = {lab: [r for r in main if (r["instance"], r["label"]) == (name, lab)] for lab in OTHERS}
        if not all(others.values()):
            continue                                       # not an instance of the main experiment
        ref = float(others["RRTstar"][0]["ref_cost"])
        mine = [float(r[f"cost_{S.MAX_SAMPLES}"]) / ref for r in runs if r["instance"] == name]
        groups = {"FCITLite": (mine, [r["n_state_checks"] for r in runs if r["instance"] == name],
                               S.MAX_SAMPLES)}
        for lab, rs in others.items():
            groups[lab] = ([float(r["ratio"]) for r in rs], [r["n_state_checks"] for r in rs],
                           int(float(rs[0]["n_samples"])))
        for lab, (ratio, checks, n) in groups.items():
            med, q1, q3 = median_iqr(ratio)
            row = {"instance": name, "planner": lab, "n_samples": n, "runs": len(ratio),
                   "checks_med": statistics.median(map(float, checks)), "ratio_med": med,
                   "ratio_q1": q1, "ratio_q3": q3, "p": "", "A": "", "p_holm": ""}
            if lab != "FCITLite":
                row["p"], row["A"] = mann_whitney(mine, ratio)
                tested.append(row)
            rows.append(row)
    for row, pa in zip(tested, holm([r["p"] for r in tested])):
        row["p_holm"] = pa
    return rows


def write_tex(out: Path) -> None:
    """Tables E2 and E3 and fcit_macros.tex from the committed CSVs."""
    anytime, lazy = P.read("anytime.csv"), P.read("lazy.csv")
    vs = T.read_csv(P.tables / "vs_rrtstar.csv")
    shown = [n for n in S.CHECKPOINTS if n != 700]
    cell = {(r["instance"], int(r["n_samples"])):
            f"{T.vn(float(r['ratio_median']), '.3f')} [{T.vn(float(r['ratio_q1']), '.3f')}; "
            f"{T.vn(float(r['ratio_q3']), '.3f')}]" for r in anytime}
    T.latex_table(out / "tabE2_fcit.tex", ["Instance", *(f"{n} mẫu" for n in shown)],
                  [[T.tex_instance(i), *(cell[i, n] for n in shown)] for i in S.INSTANCES], colspec="lrrr",
                  caption=f"FCITLite: trung vị [tứ phân vị] của chi phí tốt nhất chia cho giá trị tham "
                          f"chiếu ($c^*$ với C1, C2 và $c_{{\\min}}$ với C3) theo số mẫu, {S.RUNS} "
                          "lần chạy mỗi instance (seed 100).",
                  label="tab:fcit", size="footnotesize", source=SOURCE)
    rows = [[T.tex_instance(r["instance"]),
             r["planner"].replace("InformedRRTstar", r"Informed RRT\textsuperscript{*}")
             .replace("RRTstar", r"RRT\textsuperscript{*}"),
             T.vn(int(r["n_samples"])), T.vn(r["checks_med"], ".0f"),
             f"{T.vn(r['ratio_med'], '.4f')} [{T.vn(r['ratio_q1'], '.4f')}; {T.vn(r['ratio_q3'], '.4f')}]",
             "" if r["planner"] == "FCITLite" else T.pval(r["p_holm"])] for r in vs]
    n_tests = sum(r["planner"] != "FCITLite" for r in vs)
    T.latex_table(out / "tabE3_fcit_rrtstar.tex",
                  ["Instance", "Planner", "Số mẫu", "State check", "Cost/ref", "$p$ Holm"],
                  rows, colspec="llrrrr",
                  caption=f"FCITLite so với RRT\\textsuperscript{{*}} và Informed RRT\\textsuperscript{{*}} "
                          f"của thí nghiệm chính trên cùng instance, {S.RUNS} lần chạy mỗi planner. State "
                          "check: trung vị của cả lần chạy. Cost/ref: trung vị [tứ phân vị] của chi phí "
                          "cuối. $p$: Mann--Whitney hai phía của chi phí cuối so với FCITLite, hiệu chỉnh "
                          f"Holm trên {n_tests} so sánh của bảng.",
                  label="tab:fcit-rrtstar", size="footnotesize", group="rule", source=SOURCE)
    share = [int(r["edges_checked"]) / int(r["edges_graph"]) for r in lazy]
    ratio = [int(r["state_checks_all_edges"]) / int(r["state_checks_lazy"]) for r in lazy]
    m = {"FcitRuns": str(S.RUNS), "FcitSamples": T.vn(S.MAX_SAMPLES),
         "FcitLazySamples": T.vn(S.LAZY_SAMPLES),
         "FcitLazyShareMin": T.vn(100 * min(share), ".1f") + r"\%",
         "FcitLazyShareMax": T.vn(100 * max(share), ".1f") + r"\%",
         "FcitLazyRatioMin": T.vn(min(ratio), ".0f"), "FcitLazyRatioMax": T.vn(max(ratio), ".0f")}
    for r in anytime:
        if int(r["n_samples"]) == S.MAX_SAMPLES:
            m[f"FcitGap{TAG[r['instance']]}"] = T.vn(100 * (float(r["ratio_median"]) - 1), ".1f") + r"\%"
    by = {(r["instance"], r["planner"]): r for r in vs}
    for (name, lab), r in by.items():
        c = TAG[name]
        if lab == "FCITLite":
            m[f"FcitRatio{c}"] = T.vn(r["ratio_med"], ".4f")
            m[f"FcitChecks{c}"] = T.vn(r["checks_med"], ".0f")
        else:
            code = {"RRTstar": "Rs", "InformedRRTstar": "Inf"}[lab]
            m[f"FcitPvs{code}{c}"] = T.pval(r["p_holm"])
            m[f"FcitMoreChecksvs{code}{c}"] = T.vn(by[name, "FCITLite"]["checks_med"] / r["checks_med"], ".2g")
    T.write_macros(out / "fcit_macros.tex", m, f"{SOURCE} from reports/fcit_lite/tables/*.csv")


def main() -> None:
    runs, anytime, lazy = (P.read(f"{t}.csv") for t in ("runs", "anytime", "lazy"))
    vs = compare(runs, MAIN.read("main_runs.csv"))
    T.write_csv(P.tables / "vs_rrtstar.csv", vs)
    write_tex(LATEX_DIR / "tables")
    names = {"FCITLite": "FCITLite", "RRTstar": "RRT\\*", "InformedRRTstar": "Informed RRT\\*"}
    vs_rows = [[r["instance"], names[r["planner"]], r["n_samples"], f"{r['checks_med']:.0f}",
                f"{r['ratio_med']:.4f} [{r['ratio_q1']:.4f}, {r['ratio_q3']:.4f}]",
                "" if r["p"] == "" else f"{r['A']:.2f}", "" if r["p"] == "" else f"{r['p_holm']:.2g}"]
               for r in vs]
    last = [r for r in anytime if int(r["n_samples"]) == S.MAX_SAMPLES]
    med = {n: {k: statistics.median(float(r[k]) for r in runs if r["instance"] == n)
               for k in ("checks_first", "t_first_s", "time_total_s", "edges_checked", "n_state_checks")}
           for n in S.INSTANCES}
    share = [int(r["edges_checked"]) / int(r["edges_graph"]) for r in lazy]
    ratio = [int(r["state_checks_all_edges"]) / int(r["state_checks_lazy"]) for r in lazy]
    solved = sum(int(r["success"]) for r in runs)
    gap = "; ".join(f"`{r['instance']}` {pct(float(r['ratio_median']) - 1)} so với "
                    f"{r['reference']}" for r in last)
    P.write([
        P.header("FCITLite: đồ thị nối đầy đủ, kiểm tra cạnh lười", "build_fcit_lite_summary.py",
                 "0 và 3", "1–2"),
        f"""## 0. Cấu hình

- Instance: {", ".join(f"`{n}`" for n in S.INSTANCES)} (seed báo cáo); {S.RUNS} lần chạy mỗi instance, tối đa {S.MAX_SAMPLES} mẫu mỗi lần; tham số mặc định, không chỉnh.
- Mỗi lần chạy được kiểm bằng `check_result`; script dừng nếu có vi phạm.
- Chi phí chia cho `c*` (công thức đóng) ở C1, C2 và cho cận dưới `c_min` ở C3, nên ở C3 tỷ số là cận trên của tỷ số thật.""",
        P.theory(),
        f"""## 3. Kết quả đo

### 3.1 Chi phí theo số mẫu

Nguồn: `tables/anytime.csv`; hình `figures/fcit_lite_anytime.pdf`. Trung vị [tứ phân vị] của chi phí / tham chiếu.

{md_table(["instance", "tham chiếu", "số mẫu", "có lời giải", "chi phí / tham chiếu"],
          [[r["instance"], r["reference"], r["n_samples"], f"{r['success']}/{r['runs']}",
            f"{float(r['ratio_median']):.4f} [{float(r['ratio_q1']):.4f}, {float(r['ratio_q3']):.4f}]"]
           for r in anytime])}

- Có lời giải ở {solved}/{len(runs)} lần chạy.
- Sau {S.MAX_SAMPLES} mẫu, chi phí trung vị cao hơn tham chiếu: {gap}.

### 3.2 Lời giải đầu và tổng chi phí tính toán

Nguồn: `tables/runs.csv`, trung vị trên {S.RUNS} lần chạy. Thời gian đo khi chạy song song, phụ thuộc máy.

{md_table(["instance", "check tới lời giải đầu", "giây tới lời giải đầu", "check tổng", "cạnh đã kiểm", "giây tổng"],
          [[n, f"{m['checks_first']:.0f}", f"{m['t_first_s']:.3f}", f"{m['n_state_checks']:.0f}",
            f"{m['edges_checked']:.0f}", f"{m['time_total_s']:.2f}"] for n, m in med.items()])}

### 3.3 Tác dụng của kiểm tra lười

Nguồn: `tables/lazy.csv`, một lần chạy {S.LAZY_SAMPLES} mẫu mỗi instance. Cột cuối là số state check nếu kiểm mọi cạnh của đồ thị cuối.

{md_table(["instance", "đỉnh", "cạnh của đồ thị", "cạnh đã kiểm", "state check (lười)", "state check (mọi cạnh)"],
          [[r["instance"], r["vertices"], r["edges_graph"], r["edges_checked"],
            r["state_checks_lazy"], r["state_checks_all_edges"]] for r in lazy])}

- Chỉ {pct(min(share))}–{pct(max(share))} số cạnh được kiểm; kiểm mọi cạnh tốn gấp {min(ratio):.0f}–{max(ratio):.0f} lần số state check.

### 3.4 So với RRT\\* và Informed RRT\\* trên cùng instance

Nguồn: `tables/vs_rrtstar.csv`, tính từ `tables/runs.csv` và `reports/experiments/tables/main_runs.csv` (cùng bản đồ, cùng `delta`, cùng `CollisionChecker`). Trung vị của số state check và trung vị [tứ phân vị] của chi phí cuối / tham chiếu; `A = P(FCITLite rẻ hơn)`; p Mann–Whitney hai phía, Holm trên cả bảng.

{md_table(["instance", "planner", "số mẫu", "state check", "chi phí / tham chiếu", "A", "p Holm"], vs_rows)}

- Số mẫu không so được giữa hai họ planner (FCITLite xét mọi cặp mẫu), số state check thì so được.
- RRT\\* và Informed RRT\\* dùng `eta` của thí nghiệm chính (10 trên C3), không được chỉnh.

## 4. Giới hạn

- Đây là bản rút gọn trên hộp trong ℝ²–ℝ⁴, viết bằng Python; không tái hiện các con số của bài báo (Panda 7 bậc tự do, SIMD, MotionBenchMaker).
- Số cạnh phải kiểm tăng nhanh theo số mẫu (Mệnh đề 4), nên với ngân sách dài FCITLite sẽ chậm dần.
- Mục 3.3 chỉ có một lần chạy mỗi instance.

## 5. Tài liệu tham khảo

- T. S. Wilson, W. Thomason, Z. Kingston, L. E. Kavraki, J. D. Gammell. *Nearest-Neighbourless Asymptotically Optimal Motion Planning with Fully Connected Informed Trees (FCIT\\*).* ICRA 2025, arXiv:2411.17902.
- S. Karaman, E. Frazzoli. *Sampling-based algorithms for optimal motion planning.* IJRR 2011, arXiv:1105.1186.
- J. D. Gammell, S. S. Srinivasa, T. D. Barfoot. *Batch Informed Trees (BIT\\*).* ICRA 2015, arXiv:1405.5848.""",
    ])


if __name__ == "__main__":
    main()

"""Build reports/fcit_lite/summary.md from reports/fcit_lite/tables/*.csv.

Sections 0 and 3 are generated from the CSV files and the constants of
scripts/fcit_lite_study.py; sections 1-2 are copied from reports/fcit_lite/theory.md.

Usage:
    python scripts/build_fcit_lite_summary.py
"""

from __future__ import annotations

import statistics

import fcit_lite_study as S
from _summary import Part, md_table

P = Part("fcit_lite", "`scripts/fcit_lite_study.py`")


def pct(x: float) -> str:
    return f"{100 * x:.1f}%"


def main() -> None:
    runs, anytime, lazy = (P.read(f"{t}.csv") for t in ("runs", "anytime", "lazy"))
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

## 4. Giới hạn

- Đây là bản rút gọn trên hộp trong ℝ²–ℝ⁴, viết bằng Python; không tái hiện các con số của bài báo (Panda 7 bậc tự do, SIMD, MotionBenchMaker).
- Mục này chưa so với RRT\\*, Informed RRT\\* hay RRT-Connect; phép so sánh cùng ngân sách thuộc phần thực nghiệm chung.
- Số cạnh phải kiểm tăng nhanh theo số mẫu (Mệnh đề 4), nên với ngân sách dài FCITLite sẽ chậm dần.
- Mục 3.3 chỉ có một lần chạy mỗi instance.

## 5. Tài liệu tham khảo

- T. S. Wilson, W. Thomason, Z. Kingston, L. E. Kavraki, J. D. Gammell. *Nearest-Neighbourless Asymptotically Optimal Motion Planning with Fully Connected Informed Trees (FCIT\\*).* ICRA 2025, arXiv:2411.17902.
- S. Karaman, E. Frazzoli. *Sampling-based algorithms for optimal motion planning.* IJRR 2011, arXiv:1105.1186.
- J. D. Gammell, S. S. Srinivasa, T. D. Barfoot. *Batch Informed Trees (BIT\\*).* ICRA 2015, arXiv:1405.5848.""",
    ])


if __name__ == "__main__":
    main()

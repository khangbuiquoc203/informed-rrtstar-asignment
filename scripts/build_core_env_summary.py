"""Build reports/core_env/summary.md from reports/core_env/tables/*.csv.

Every number in the generated sections (0, 3) is read from a CSV produced by
scripts/check_core_env.py. Sections 1–2 (theory, proofs) are copied verbatim from
reports/core_env/theory.md and sections 6–7 (proposals, references) from
reports/core_env/proposals.md; both are hand-written and never overwritten here.

Usage:
    python scripts/build_core_env_summary.py
"""

from __future__ import annotations

import csv
import datetime as dt
import subprocess
from pathlib import Path

from sbp import config

PART = "core_env"
DIR = config.REPORTS_DIR / PART
T = DIR / "tables"


def read(name: str) -> list[dict[str, str]]:
    path = T / name
    if not path.is_file():
        raise FileNotFoundError(f"{path} missing: run scripts/check_core_env.py first")
    with path.open(encoding="utf-8") as fh:
        return list(csv.DictReader(fh))


def num(x: str) -> float:
    return float(x)


def md_table(header: list[str], rows: list[list[object]]) -> str:
    esc = lambda v: str(v).replace("|", "\\|")
    lines = ["| " + " | ".join(esc(h) for h in header) + " |", "|" + "---|" * len(header)]
    lines += ["| " + " | ".join(esc(v) for v in row) + " |" for row in rows]
    return "\n".join(lines)


def git_hash() -> str:
    try:
        h = subprocess.run(["git", "rev-parse", "--short", "HEAD"], cwd=config.ROOT,
                           capture_output=True, text=True, check=True).stdout.strip()
        dirty = subprocess.run(["git", "status", "--porcelain", "--", ".",
                                f":(exclude)reports/{PART}/summary.md"], cwd=config.ROOT,
                               capture_output=True, text=True).stdout.strip()
        return h + (" (+ thay đổi chưa commit)" if dirty else "")
    except (OSError, subprocess.CalledProcessError):
        return "không rõ"


def section0() -> str:
    info = read("run_info.csv")[0]
    cm = read("cmin_lower_bound.csv")
    gap = read("gap_upper_bound.csv")[0]
    faults = read("check_result_faults.csv")
    js = read("json_roundtrip.csv")
    dims = ", ".join(r["dim"] for r in cm)
    n_fault_cases = len({r["case"] for r in faults if r["expected"] != "-"})
    return f"""## 0. Cấu hình

Nguồn: `tables/run_info.csv` và cột cấu hình của các bảng ở mục 3; mã trong `src/sbp/core/types.py`, `scripts/check_core_env.py`.

- Python {info['python']}, numpy {info['numpy']}, {info['platform']}; `SEED = {info['seed']}`.
- Mệnh đề 2: {cm[0]['n_paths']} đường gấp khúc ngẫu nhiên mỗi số chiều d ∈ {{{dims}}}, số đỉnh {cm[0]['k_min']}–{cm[0]['k_max']}, đỉnh đều trong [0, 100]^d.
- Hệ quả 1: {gap['n_triples']} bộ ngẫu nhiên c_min ≤ c* ≤ c.
- Mệnh đề 4: bài toán [0, 100]^d không vật cản, start = 10·1, goal = 90·1; {n_fault_cases} loại lỗi cài vào kết quả nhất quán, {faults[0]['n_trials'] if faults[0]['expected'] != '-' else faults[1]['n_trials']} lần mỗi (loại lỗi, d).
- JSON: {js[0]['n_results']} kết quả mỗi (d, loại).
- Dung sai của `check_result`: `atol = 1e-6` (điểm đầu/cuối, thời gian; khớp ngưỡng đích của OMPL), `rtol = 1e-9` (chi phí so với độ dài đường).
"""


def section3() -> str:
    cm = read("cmin_lower_bound.csv")
    gap = read("gap_upper_bound.csv")[0]
    faults = read("check_result_faults.csv")
    js = read("json_roundtrip.csv")

    t1 = md_table(["d", "Số đường", "min (độ dài − c_min)", "min (độ dài / c_min)",
                   "median (độ dài / c_min)", "Vi phạm"],
                  [[r["dim"], r["n_paths"], r["min_length_minus_cmin"], r["min_length_over_cmin"],
                    r["median_length_over_cmin"], r["n_violations"]] for r in cm])
    n_viol = sum(int(r["n_violations"]) for r in cm)
    n_tot = sum(int(r["n_paths"]) for r in cm)
    min_ex = min(num(r["min_length_minus_cmin"]) for r in cm)

    dims = sorted({r["dim"] for r in faults}, key=int)
    cases = list(dict.fromkeys(r["case"] for r in faults))
    by = {(r["case"], r["dim"]): r for r in faults}
    rows3 = []
    for c in cases:
        exp = by[(c, dims[0])]["expected"]
        cells = []
        for d in dims:
            r = by[(c, d)]
            if exp == "-":
                cells.append(f"{r['n_flagged']} / {r['n_trials']} báo động giả")
            else:
                cells.append(f"{r['n_right_invariant']} / {r['n_trials']}")
        rows3.append([c, exp] + cells)
    t3 = md_table(["Trường hợp", "Bất biến phải báo"] + [f"d = {d}" for d in dims], rows3)
    fault_rows = [r for r in faults if r["expected"] != "-"]
    det = sum(int(r["n_flagged"]) for r in fault_rows)
    right = sum(int(r["n_right_invariant"]) for r in fault_rows)
    tot = sum(int(r["n_trials"]) for r in fault_rows)
    ok_rows = [r for r in faults if r["expected"] == "-"]
    fa = sum(int(r["n_flagged"]) for r in ok_rows)
    fa_tot = sum(int(r["n_trials"]) for r in ok_rows)

    t4 = md_table(["d", "Loại", "Số kết quả", "JSON chuẩn (allow_nan=False)", "Đi một vòng giữ nguyên"],
                  [[r["dim"], "thành công" if r["kind"] == "success" else "thất bại", r["n_results"],
                    r["n_strict_json"], r["n_roundtrip_equal"]] for r in js])
    js_tot = sum(int(r["n_results"]) for r in js)
    js_ok = sum(int(r["n_roundtrip_equal"]) for r in js)
    js_strict = sum(int(r["n_strict_json"]) for r in js)

    return f"""## 3. Kiểm chứng số

Nguồn: `tables/cmin_lower_bound.csv`, `tables/gap_upper_bound.csv`, `tables/check_result_faults.csv`, `tables/json_roundtrip.csv`. Tất cả do `scripts/check_core_env.py` sinh ra. Unit test tương ứng: `tests/test_types.py`.

### 3.1 Mệnh đề 2: độ dài ≥ c_min

{t1}

Mô tả: trên {n_tot} đường gấp khúc, số vi phạm là {n_viol}; giá trị nhỏ nhất của `độ dài − c_min` là {min_ex:g}, đạt khi đường chỉ có một đoạn (dấu bằng của Mệnh đề 2). Median của `độ dài / c_min` cỡ {num(cm[0]['median_length_over_cmin']):.2f}, tức đường ngẫu nhiên dài hơn nhiều so với cận dưới; cận chỉ chặt với đường thẳng.

### 3.2 Hệ quả 1: gap theo c_min là cận trên

| Số bộ | min (gap theo c_min − gap theo c*) | median gap theo c_min | median gap theo c* | Vi phạm |
|---|---|---|---|---|
| {gap['n_triples']} | {gap['min_gap_cmin_minus_gap_cstar']} | {gap['median_gap_cmin']} | {gap['median_gap_cstar']} | {gap['n_violations']} |

Mô tả: số vi phạm là {gap['n_violations']} trên {gap['n_triples']} bộ. Với phân phối đã chọn, median gap theo c_min ({num(gap['median_gap_cmin']):.3f}) lớn gấp khoảng {num(gap['median_gap_cmin']) / num(gap['median_gap_cstar']):.1f} lần median gap thật ({num(gap['median_gap_cstar']):.3f}): cận trên có thể lỏng, nên trên C3 chỉ dùng nó để so sánh tương đối giữa các planner.

### 3.3 Mệnh đề 4: `check_result` phát hiện lỗi

Ô = số lần `check_result` báo đúng nhãn bất biến / số lần thử (dòng đầu: số lần báo nhầm trên kết quả nhất quán).

{t3}

Mô tả: trên {tot} kết quả bị cài lỗi, `check_result` báo vi phạm {det} lần, trong đó {right} lần có đúng nhãn bất biến; trên {fa_tot} kết quả nhất quán (thành công và thất bại) số lần báo nhầm là {fa}.

### 3.4 Lưu `Result` dạng JSON

{t4}

Mô tả: {js_strict} / {js_tot} bản ghi ghi được thành JSON chuẩn (không có `Infinity`/`NaN`), và {js_ok} / {js_tot} bản ghi đọc lại cho đúng dữ liệu ban đầu, kể cả lần thất bại (`t_first`, `cost` vô cực ghi là `null`).
"""


SECTION4 = """## 4. Bàn giao: kiểu dữ liệu chung

Code: `src/sbp/core/types.py` (chỉ dùng numpy). Mọi phần khác import từ đây.

```python
from sbp.core.types import Box, Problem, Result, Planner, check_result

b = Box([48, 0], [52, 40])                  # hộp đóng; ==, hash theo tọa độ; mảng chỉ đọc
p = Problem(name="demo", dim=2, lo=[0, 0], hi=[100, 100], start=[20, 50], goal=[80, 50],
            goal_radius=5.0, obstacles=[b], seed=0)
p.c_min                                     # 60.0: cận dưới của mọi chi phí
LO, HI = p.obstacle_arrays()                # (m, d), dùng cho kiểm tra va chạm vector hóa

d = result.to_dict()                        # JSON chuẩn: inf -> null
r = Result.from_dict(d)                     # bỏ qua khóa ngoài Result (config, host, ...)
violations = check_result(r, p)             # [] nếu nhất quán; mỗi phần tử có nhãn I1/I2/I3
```

- Planner: `__init__(problem, checker, rng, **params)`, `solve(time_budget=None, max_samples=None) -> Result`; thêm một dòng vào `trace` **mỗi khi** chi phí tốt nhất giảm.
- Baseline không có trace: đặt `extra["no_trace"] = True` để `check_result` bỏ qua I2.
- Chạy lại kiểm chứng: `python scripts/check_core_env.py` rồi `python scripts/build_core_env_summary.py`.
"""

SECTION5 = """## 5. Giới hạn

- **`check_result` không kiểm tra va chạm.** I3 bảo đảm đường nối đúng start với goal và chi phí đúng bằng độ dài, nhưng không bảo đảm từng cạnh nằm trong `X_free`; việc đó cần `CollisionChecker` (phần collision checker bổ sung kiểm tra này).
- **Kiểm chứng ở mục 3 dùng kết quả giả**, dựng để nhất quán rồi cài lỗi; nó cho thấy `check_result` phát hiện được các loại lỗi đã liệt kê, không chứng minh phát hiện mọi lỗi có thể có. Kiểm chứng trên kết quả thật đến khi runner gọi `check_result` cho mọi lần chạy (đề xuất P2).
- **Nhận xét 1 chỉ phác thảo** vì sao đích là điểm vẫn giữ completeness / optimality khi `x_goal` có khoảng trống; phát biểu đầy đủ thuộc phần từng planner.
- **Cận `c_min` có thể lỏng** khi phải đi vòng (mục 3.2), nên gap trên C3 là cận trên thô.
- **`Problem` không `frozen`** (giữ chữ ký đã thống nhất): mảng chỉ đọc nhưng trường vẫn gán lại được; dựa vào quy ước (đề xuất P5).
"""


def main() -> None:
    theory = (DIR / "theory.md").read_text(encoding="utf-8").strip()
    proposals = (DIR / "proposals.md").read_text(encoding="utf-8").strip()
    head = f"""# Nền chung: bài toán và kiểu dữ liệu — {dt.date.today().isoformat()}, commit {git_hash()}

> Mọi con số ở mục 0, 3 được sinh bởi `scripts/build_core_env_summary.py` từ `reports/core_env/tables/*.csv` (do `scripts/check_core_env.py` tạo ra). Mục 1–2 (lý thuyết, chứng minh) viết tay ở `reports/core_env/theory.md`; mục 6–7 (đề xuất chờ duyệt, tài liệu tham khảo) ở `reports/core_env/proposals.md`.
"""
    text = "\n\n".join([head.strip(), section0().strip(), theory, section3().strip(),
                        SECTION4.strip(), SECTION5.strip(), proposals]) + "\n"
    out = DIR / "summary.md"
    out.write_text(text, encoding="utf-8", newline="\n")
    print(f"  wrote {out.relative_to(config.ROOT)}")


if __name__ == "__main__":
    main()

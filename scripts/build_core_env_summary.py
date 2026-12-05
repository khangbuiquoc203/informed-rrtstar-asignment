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
{collision_config()}"""


def collision_config() -> str:
    st = read("state_reference.csv")
    ep = read("endpoint_exact.csv")[0]
    mc = read("motion_count.csv")
    de = read("discretization_error.csv")
    wc = read("wall_crossing.csv")
    deltas = ", ".join(dict.fromkeys(r["delta"] for r in de))
    walls = ", ".join(dict.fromkeys(r["wall_thickness"] for r in wc))
    wdeltas = ", ".join(dict.fromkeys(r["delta"] for r in wc))
    return f"""- Bộ kiểm tra va chạm: bài toán [0, 100]^d với {st[0]['n_boxes']} hộp ngẫu nhiên. Mệnh đề 6: {st[0]['n_points']} điểm mỗi d, trong đó {st[0]['n_on_boundary']} điểm đặt đúng lên mặt / cạnh / góc hộp. Bổ đề 1: {ep['n_pairs']} cặp mỗi d. Mệnh đề 9: {mc[0]['n_motions']} cạnh mỗi d, `δ = {mc[0]['delta']}`, độ dài đều trong [0, 30], đầu `a` trong X_free.
- Mệnh đề 7–8: {de[0]['n_edges']} cạnh mỗi (δ, d), δ ∈ {{{deltas}}}; lời giải chính xác bằng phương pháp slab [Liang & Barsky 1984]. Hệ quả 2(i): tường dày w ∈ {{{walls}}} chắn hết chiều cao, δ ∈ {{{wdeltas}}}.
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

{section3_collision()}"""


def section3_collision() -> str:
    st = read("state_reference.csv")
    ep = read("endpoint_exact.csv")
    mc = read("motion_count.csv")
    be = read("batch_equivalence.csv")
    de = read("discretization_error.csv")
    wc = read("wall_crossing.csv")
    tm = read("motion_timing.csv")
    I = lambda rows, k: sum(int(r[k]) for r in rows)

    t5 = md_table(["d", "Số điểm", "Trên mặt/cạnh/góc", "Không hợp lệ (tham chiếu)",
                   "Lệch: `is_state_valid`", "Lệch: bản vector hóa"],
                  [[r["dim"], r["n_points"], r["n_on_boundary"], r["n_invalid_ref"],
                    r["n_mismatch_is_state_valid"], r["n_mismatch_vectorised"]] for r in st])
    t6 = md_table(["d", "Số cặp", "Lệch khỏi b: `a + t·(b − a)`", "Lệch khỏi b: `(1 − t)·a + t·b`"],
                  [[r["dim"], r["n_pairs"], r["n_differ_a_plus_t_b_minus_a"],
                    r["n_differ_one_minus_t_a_plus_t_b"]] for r in ep])
    naive_share = I(ep, "n_differ_a_plus_t_b_minus_a") / I(ep, "n_pairs")
    t7 = md_table(["d", "Số cạnh", "Hợp lệ", "Va chạm", "k trung bình", "Tổng state check",
                   "Lệch kết quả", "Lệch bộ đếm"],
                  [[r["dim"], r["n_motions"], r["n_valid"], r["n_colliding"], f"{num(r['mean_k']):.1f}",
                    r["n_state_checks"], r["n_result_mismatch"], r["n_count_mismatch"]] for r in mc])
    t8 = md_table(["d", "Số cặp", "Hợp lệ", "Lệch kết quả", "State check (tuần tự / batch)",
                   "Motion check (tuần tự / batch)"],
                  [[r["dim"], r["n_pairs"], r["n_valid"], r["n_result_mismatch"],
                    f"{r['state_checks_sequential']} / {r['state_checks_batch']}",
                    f"{r['motion_checks_sequential']} / {r['motion_checks_batch']}"] for r in be])
    t9 = md_table(["d", "δ", "Va chạm thật", "Từ chối sai", "Chấp nhận sai (tỉ lệ trong số va chạm)",
                   "max dây cung bị sót / s", "max độ lấn / (s/2)"],
                  [[r["dim"], r["delta"], r["n_truly_colliding"], r["n_false_reject"],
                    f"{r['n_false_accept']} ({100 * num(r['false_accept_share_of_colliding']):.2f}%)",
                    f"{num(r['max_missed_chord_over_s']):.3f}", f"{num(r['max_depth_over_half_s']):.3f}"]
                   for r in de])
    max_chord = max(num(r["max_missed_chord_over_s"]) for r in de)
    max_depth = max(num(r["max_depth_over_half_s"]) for r in de)
    fr = I(de, "n_false_reject")
    shares = [100 * num(r["false_accept_share_of_colliding"]) for r in de]
    t10 = md_table(["w", "δ", "δ ≤ w", "Số cạnh xuyên tường", "Được chấp nhận"],
                   [[r["wall_thickness"], r["delta"], "có" if r["delta_le_w"] == "True" else "không",
                     r["n_crossing_edges"], f"{r['n_accepted']} ({100 * num(r['accepted_share']):.1f}%)"]
                    for r in wc])
    acc_le = sum(int(r["n_accepted"]) for r in wc if r["delta_le_w"] == "True")
    acc_gt = [r for r in wc if r["delta_le_w"] != "True"]
    acc_text = "; ".join(f"w = {r['wall_thickness']}, δ = {r['delta']}: {100 * num(r['accepted_share']):.1f}%"
                         for r in acc_gt)
    t11 = md_table(["d", "Cách gọi", "State check", "Giây", "µs / state check"],
                   [[r["dim"], r["method"], r["n_state_checks"], f"{num(r['seconds']):.3f}",
                     f"{num(r['us_per_state_check']):.2f}"] for r in tm])
    by = {(r["dim"], r["method"]): num(r["us_per_state_check"]) for r in tm}
    dims = list(dict.fromkeys(r["dim"] for r in tm))
    speed = [by[(d, "sequential is_state_valid loop")] / by[(d, "is_motion_valid_batch")] for d in dims]
    speed1 = [by[(d, "sequential is_state_valid loop")] / by[(d, "is_motion_valid")] for d in dims]

    return f"""Mục 3.5–3.11 kiểm bộ kiểm tra va chạm (`src/sbp/env/collision.py`, mục 2.3). Nguồn: `tables/state_reference.csv`, `endpoint_exact.csv`, `motion_count.csv`, `batch_equivalence.csv`, `discretization_error.csv`, `wall_crossing.csv`, `motion_timing.csv`. Unit test tương ứng: `tests/test_collision.py`.

### 3.5 Mệnh đề 6: kiểm tra trạng thái

{t5}

Mô tả: so với vòng lặp `Box.contains` (hộp đóng), số điểm lệch là {I(st, 'n_mismatch_is_state_valid')} với `is_state_valid` và {I(st, 'n_mismatch_vectorised')} với bản vector hóa, trên {I(st, 'n_points')} điểm, trong đó {I(st, 'n_on_boundary')} điểm nằm đúng trên mặt, cạnh hoặc góc hộp (đều được tính là không hợp lệ: {I(st, 'n_invalid_on_boundary_ref')} / {I(st, 'n_on_boundary')}).

### 3.6 Bổ đề 1: điểm cuối chính xác

{t6}

Mô tả: dạng `a + t·(b − a)` tại `t = 1` lệch khỏi `b` ở {100 * naive_share:.1f}% số cặp (tăng theo d vì có nhiều tọa độ hơn để lệch); dạng `(1 − t)·a + t·b` dùng trong mã lệch {I(ep, 'n_differ_one_minus_t_a_plus_t_b')} lần. Lỗi D4 của đặc tả cũ vì vậy là thật, không phải giả thuyết.

### 3.7 Mệnh đề 9(a): đếm như kiểm tra tuần tự

{t7}

Mô tả: so với vòng lặp tuần tự dừng ở va chạm đầu (gọi `is_state_valid` từng điểm), số lần lệch kết quả là {I(mc, 'n_result_mismatch')} và lệch bộ đếm là {I(mc, 'n_count_mismatch')} trên {I(mc, 'n_motions')} cạnh.

### 3.8 Mệnh đề 9(b): batch bằng tuần tự

{t8}

Mô tả: số cặp lệch kết quả là {I(be, 'n_result_mismatch')} / {I(be, 'n_pairs')}; hai bộ đếm của bản batch bằng đúng bản tuần tự ở mọi d.

### 3.9 Mệnh đề 7–8: so với lời giải chính xác

{t9}

Mô tả: số lần từ chối sai là {fr} (Mệnh đề 7). Chấp nhận sai có xảy ra, chiếm {min(shares):.2f}–{max(shares):.2f}% số cạnh va chạm thật, tăng theo δ. Đó là các cạnh cắt qua một góc hoặc một cạnh của hộp (dây cung đi vào và ra qua hai mặt kề nhau; đi qua hai mặt đối diện thì dây cung dài ít nhất bằng cạnh hộp ≥ 5 > s): dây cung bị sót dài nhất bằng {max_chord:.3f}·s (< s, Mệnh đề 8a) và độ lấn sâu nhất bằng {max_depth:.3f}·(s/2) (≤ s/2, Mệnh đề 8b). Cận `s/2` không bị vượt; với các mẫu này nó cũng không bị chạm tới.

### 3.10 Hệ quả 2(i): xuyên tường

{t10}

Mô tả: khi `δ ≤ w`, số cạnh xuyên tường được chấp nhận là {acc_le} (kể cả trường hợp `δ = w`). Khi `δ > w` đã có cạnh xuyên tường được chấp nhận ({acc_text}), nên điều kiện `δ ≤ w` là chặt. Với tham số môi trường theo thiết kế, C1, C2, maze (w ≥ 4, δ = 0.5) và C3 (w ≥ 10, δ = 1) thỏa điều kiện với dư ít nhất 8 lần; kiểm lại trên môi trường thật khi có bộ sinh môi trường.

### 3.11 Thời gian mỗi state check (phụ thuộc máy)

{t11}

Mô tả: đây là số đo thời gian trên máy ở mục 0, chỉ để tham khảo. Cùng số state check, `is_motion_valid` nhanh hơn vòng lặp gọi `is_state_valid` từng điểm khoảng {min(speed1):.0f}–{max(speed1):.0f} lần, và `is_motion_valid_batch` nhanh hơn khoảng {min(speed):.0f}–{max(speed):.0f} lần. Vì vậy thời gian và số check là hai thước đo khác nhau (Mệnh đề 10); bài so sánh planner theo cả hai.
"""


SECTION4 = """## 4. Bàn giao: kiểu dữ liệu chung và bộ kiểm tra va chạm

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

```python
from sbp.env.collision import CollisionChecker

cc = CollisionChecker(p, delta=0.5)         # δ ≤ độ dày vật cản nhỏ nhất (Hệ quả 2)
cc.is_state_valid(x)                        # +1 n_state_checks
cc.is_motion_valid(a, b)                    # a giả định hợp lệ; +1 n_motion_checks, +j hoặc +k state check
cc.is_motion_valid_batch(A, B)              # (n, d), (n, d) -> (n,) bool; bằng gọi tuần tự
cc.n_points(a, b)                           # k = max(1, ceil(|b − a| / δ))
cc.n_state_checks, cc.n_motion_checks       # đọc khi ghi Result; cc.reset_counters() giữa các lần chạy
```

- Mọi planner nhận `checker` từ ngoài vào (runner tạo, một checker mới cho mỗi lần chạy) và **chỉ** kiểm tra va chạm qua nó, để số check so được giữa các planner.
- Khi thêm đỉnh mới `b` qua `is_motion_valid(a, b)` thì không cần gọi riêng `is_state_valid(b)`: điểm cuối đã được kiểm tra chính xác (Bổ đề 1).
- Chạy lại kiểm chứng: `python scripts/check_core_env.py` rồi `python scripts/build_core_env_summary.py`.
"""

SECTION5 = """## 5. Giới hạn

- **`check_result` không kiểm tra va chạm.** I3 bảo đảm đường nối đúng start với goal và chi phí đúng bằng độ dài, nhưng không bảo đảm từng cạnh nằm trong `X_free`. Có thể kiểm lại từng cạnh bằng một `CollisionChecker` riêng (để không cộng vào bộ đếm của planner); việc này để runner quyết định.
- **Kiểm tra cạnh rời rạc có thể cắt góc hộp** (mục 3.9: một phần nhỏ số cạnh va chạm thật được chấp nhận, tăng theo δ), nhưng chỉ lấn sâu tối đa δ/2 (Mệnh đề 8). Không có δ nào loại hết được hiện tượng này; hệ quả là chi phí có thể nhỏ hơn `c*` một chút (Hệ quả 2(ii), đề xuất P7).
- **Thời gian chạy khác số check được đếm** (mục 3.11, Mệnh đề 10): bản vector hóa đánh giá cả những điểm sau va chạm đầu trong cùng một khối. Số check là thước đo của mô hình oracle; thời gian phụ thuộc cách cài và máy.
- **Mệnh đề 7–8 xét điểm kiểm tra chính xác**; điểm thật lệch cỡ `10⁻¹⁴` do làm tròn, nhỏ hơn δ hàng chục bậc. Các bảng ở mục 3.9 dùng số thực dấu phẩy động thật và vẫn khớp cận.
- **Kiểm chứng ở mục 3 dùng kết quả giả**, dựng để nhất quán rồi cài lỗi; nó cho thấy `check_result` phát hiện được các loại lỗi đã liệt kê, không chứng minh phát hiện mọi lỗi có thể có. Kiểm chứng trên kết quả thật đến khi runner gọi `check_result` cho mọi lần chạy (đề xuất P2).
- **Nhận xét 1 chỉ phác thảo** vì sao đích là điểm vẫn giữ completeness / optimality khi `x_goal` có khoảng trống; phát biểu đầy đủ thuộc phần từng planner.
- **Cận `c_min` có thể lỏng** khi phải đi vòng (mục 3.2), nên gap trên C3 là cận trên thô.
- **`Problem` không `frozen`** (giữ chữ ký đã thống nhất): mảng chỉ đọc nhưng trường vẫn gán lại được; dựa vào quy ước (đề xuất P5).
"""


def main() -> None:
    theory = (DIR / "theory.md").read_text(encoding="utf-8").strip()
    proposals = (DIR / "proposals.md").read_text(encoding="utf-8").strip()
    head = f"""# Nền chung: bài toán, kiểu dữ liệu và bộ kiểm tra va chạm — {dt.date.today().isoformat()}, commit {git_hash()}

> Mọi con số ở mục 0, 3 được sinh bởi `scripts/build_core_env_summary.py` từ `reports/core_env/tables/*.csv` (do `scripts/check_core_env.py` tạo ra). Mục 1–2 (lý thuyết, chứng minh) viết tay ở `reports/core_env/theory.md`; mục 6–7 (đề xuất chờ duyệt, tài liệu tham khảo) ở `reports/core_env/proposals.md`.
"""
    text = "\n\n".join([head.strip(), section0().strip(), theory, section3().strip(),
                        SECTION4.strip(), SECTION5.strip(), proposals]) + "\n"
    out = DIR / "summary.md"
    out.write_text(text, encoding="utf-8", newline="\n")
    print(f"  wrote {out.relative_to(config.ROOT)}")


if __name__ == "__main__":
    main()

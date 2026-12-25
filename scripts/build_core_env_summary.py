"""Build reports/core_env/summary.md from reports/core_env/tables/*.csv.

Every number in the generated sections (0, 3) is read from a CSV produced by
scripts/check_core_env.py. Sections 1–2 (theory, proofs) are copied verbatim from
reports/core_env/theory.md and sections 6–7 (design decisions, references) from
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
                                ":(exclude,glob)reports/*/summary.md"], cwd=config.ROOT,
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
- Mệnh đề 4: bài toán [0, 100]^d không vật cản, start = 10·1, goal = 90·1; {n_fault_cases} loại lỗi (mỗi phép kiểm của I1–I3 có ít nhất một) cài vào kết quả nhất quán, {faults[0]['n_trials'] if faults[0]['expected'] != '-' else faults[1]['n_trials']} lần mỗi (loại lỗi, d).
- JSON: {js[0]['n_results']} kết quả mỗi (d, loại); loại "không hữu hạn" là kết quả thành công có một trường số thực (thời gian hoặc chi phí trong trace, `time_total`, `t_first`, `cost`, một tọa độ của `path`) bị đặt thành nan, inf hoặc −inf.
- Mỗi bảng dùng một luồng ngẫu nhiên riêng, seed `(SEED, số thứ tự bảng)`: thêm hay bớt trường hợp trong một bảng không làm đổi số của bảng khác.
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
    be = read("batch_equivalence.csv")
    lc = read("length_consistency.csv")
    ldeltas = ", ".join(dict.fromkeys(r["delta"] for r in lc))
    return f"""- Bộ kiểm tra va chạm: bài toán [0, 100]^d với {st[0]['n_boxes']} hộp ngẫu nhiên. Mệnh đề 6: {st[0]['n_points']} điểm mỗi d, trong đó {st[0]['n_on_boundary']} điểm đặt đúng lên mặt / cạnh / góc hộp. Bổ đề 1: {ep['n_pairs']} cặp mỗi d. Mệnh đề 9: {mc[0]['n_motions']} cạnh mỗi d, `δ = {mc[0]['delta']}`, độ dài đều trong [0, 30], đầu `a` trong X_free.
- Mệnh đề 7–8: {de[0]['n_edges']} cạnh mỗi (δ, d), δ ∈ {{{deltas}}}; lời giải chính xác bằng phương pháp slab [Liang & Barsky 1984]. Hệ quả 2(i): tường dày w ∈ {{{walls}}} chắn hết chiều cao, δ ∈ {{{wdeltas}}}.
- Mệnh đề 9(b): batch chạy với nhóm mặc định {be[0]['batch_points']} điểm và nhóm ép nhỏ {be[1]['batch_points']} điểm; {lc[0]['n_edges']} cạnh mỗi (d, δ) có độ dài đúng bằng bội của δ (δ ∈ {{{ldeltas}}}).
"""


# Why a fault kind cannot be the only violation (explanation of the definitions, not a number).
WHY_NOT_SINGLE = {
    "t_first = inf while success": "dòng đầu của trace vẫn ghi thời điểm hữu hạn nên `trace[0].t ≠ t_first`, và `inf > time_total`.",
    "checks_first = -1 while success": "dòng đầu của trace vẫn ghi số check thật nên `trace[0].checks ≠ checks_first`.",
    "cost = inf while success": "dòng cuối của trace và độ dài đường vẫn hữu hạn nên cả hai phép so với `cost` đều báo.",
    "checks_first > n_state_checks": "khi có trace, `checks_first = trace[0].checks ≤ trace[-1].checks`, nên dòng cuối cũng vượt `n_state_checks`.",
    "t_first > time_total": "khi có trace, `t_first = trace[0].t ≤ trace[-1].t`, nên dòng cuối cũng vượt `time_total`.",
    "path does not start at start": "đường không xuất phát từ start có thể ngắn hơn c_min = ‖goal − start‖, khi đó phép kiểm `cost ≥ c_min` cũng báo.",
    "path does not end at goal": "đường không kết thúc ở goal có thể ngắn hơn c_min, khi đó phép kiểm `cost ≥ c_min` cũng báo.",
    "cost != path length": "chi phí bị nhân hệ số trong [0.5, 0.95] có thể xuống dưới c_min, khi đó phép kiểm `cost ≥ c_min` cũng báo.",
    "cost < c_min": "độ dài đường ≥ c_min > cost, nên `cost` luôn khác độ dài đường.",
}


def _pct(x: float) -> str:
    """Percentage without rounding a probability below 1 up to "100%"."""
    return "> 99%" if 0.99 < x < 1.0 else f"{100 * x:.0f}%"


def bookkeeping() -> str:
    bk = read("bookkeeping_faults.csv")
    rows = []
    for r in bk:
        name = r["variant"] + (f" (lệch {r['setup_s']} s)" if r["setup_s"] else "")
        rows.append([name, r["description"], f"{r['n_success']} / {r['n_runs']}",
                     f"{r['n_flagged']} / {r['n_runs']}",
                     f"{100 * num(r['share_ci95_low']):.1f}–{100 * num(r['share_ci95_high']):.1f}%",
                     _pct(num(r["p_flagged_at_least_once_in_runs"])),
                     r["messages"] or "–"])
    t = md_table(["Biến thể", "Lỗi ghi sổ", "Có lời giải", "Bị báo", "Khoảng tin cậy 95% của tỉ lệ bị báo",
                  f"P(≥ 1 lần bị báo trong {bk[0]['runs']} lần chạy)", "Phép kiểm báo"], rows)
    ok = next(r for r in bk if r["variant"] == "correct")
    bugs = [r for r in bk if r["variant"] != "correct"]
    lo_share = min(num(r["share_flagged"]) for r in bugs)
    hi_share = max(num(r["share_flagged"]) for r in bugs)
    weakest = min(bugs, key=lambda r: num(r["p_flagged_at_least_once_in_runs"]))
    wname = weakest["variant"] + (f" lệch {weakest['setup_s']} s" if weakest["setup_s"] else "")
    return f"""#### Độ nhạy của phép so dòng cuối của trace

Nguồn: `tables/bookkeeping_faults.csv`. Một planner hai đoạn (rút w, nhận đường start → w → goal nếu hai cạnh hợp lệ) dùng `CollisionChecker` thật trên một bài toán 2-D có 12 hộp; thời gian là mô phỏng và tất định (tỉ lệ với số check và số mẫu). Mỗi biến thể chạy {ok['n_runs']} seed; khoảng tin cậy chính xác Clopper–Pearson. Cột P giả định các lần chạy độc lập và dùng tỉ lệ đo được.

{t}

Mô tả: planner đúng bị báo {ok['n_flagged']} / {ok['n_runs']} lần. Mỗi lỗi ghi sổ có mặt ở **mọi** lần chạy nhưng chỉ {100 * lo_share:.1f}–{100 * hi_share:.1f}% số lần bị báo, vì dòng cuối chỉ bị chặn bởi bất đẳng thức: lỗi chỉ lộ khi lần cải thiện cuối xảy ra đủ muộn. Yếu nhất là `{wname}`: xác suất ít nhất một lần bị báo trong {bk[0]['runs']} lần chạy chỉ khoảng {100 * num(weakest['p_flagged_at_least_once_in_runs']):.0f}%. Vì vậy phép kiểm này là lưới an toàn trên cả tập lần chạy, không thay cho việc đọc lại mã ghi sổ của planner; tỉ lệ đo ở đây thuộc về planner thử, với RRT\\* thật cần đo lại."""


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
                cells.append(f"{r['n_right_check']} / {r['n_trials']}")
        if exp == "-":
            only = "–"
        else:
            n_only = sum(int(by[(c, d)]["n_only_that_check"]) for d in dims)
            n_all = sum(int(by[(c, d)]["n_trials"]) for d in dims)
            only = f"{n_only} / {n_all}"
        rows3.append([c, exp] + cells + [only])
    t3 = md_table(["Trường hợp", "Bất biến phải báo"] + [f"d = {d}" for d in dims]
                  + ["Chỉ phép kiểm đó báo (mọi d)"], rows3)
    not_single = [c for c in cases if by[(c, dims[0])]["expected"] != "-"
                  and any(int(by[(c, d)]["n_only_that_check"]) < int(by[(c, d)]["n_trials"]) for d in dims)]
    single = [c for c in cases if by[(c, dims[0])]["expected"] != "-" and c not in not_single]
    why = "\n".join(f"- `{c}`: {WHY_NOT_SINGLE.get(c, 'CHƯA GIẢI THÍCH')}" for c in not_single)
    fault_rows = [r for r in faults if r["expected"] != "-"]
    det = sum(int(r["n_flagged"]) for r in fault_rows)
    right = sum(int(r["n_right_invariant"]) for r in fault_rows)
    right_check = sum(int(r["n_right_check"]) for r in fault_rows)
    tot = sum(int(r["n_trials"]) for r in fault_rows)
    ok_rows = [r for r in faults if r["expected"] == "-"]
    fa = sum(int(r["n_flagged"]) for r in ok_rows)
    fa_tot = sum(int(r["n_trials"]) for r in ok_rows)

    kinds = {"success": "thành công", "failure": "thất bại", "non-finite": "không hữu hạn"}
    t4 = md_table(["d", "Loại", "Số kết quả", "JSON chuẩn (allow_nan=False)", "Đọc lại đúng từng giá trị",
                   "`check_result` cho cùng kết luận"],
                  [[r["dim"], kinds[r["kind"]], r["n_results"], r["n_strict_json"],
                    r["n_roundtrip_equal"], r["n_same_verdict"]] for r in js])
    js_tot = sum(int(r["n_results"]) for r in js)
    js_ok = sum(int(r["n_roundtrip_equal"]) for r in js)
    js_strict = sum(int(r["n_strict_json"]) for r in js)
    js_verdict = sum(int(r["n_same_verdict"]) for r in js)

    return f"""## 3. Kiểm chứng số

Nguồn: `tables/cmin_lower_bound.csv`, `tables/gap_upper_bound.csv`, `tables/check_result_faults.csv`, `tables/bookkeeping_faults.csv`, `tables/json_roundtrip.csv`. Tất cả do `scripts/check_core_env.py` sinh ra. Unit test tương ứng: `tests/test_types.py`.

### 3.1 Mệnh đề 2: độ dài ≥ c_min

{t1}

Mô tả: trên {n_tot} đường gấp khúc, số vi phạm là {n_viol}; giá trị nhỏ nhất của `độ dài − c_min` là {min_ex:g}, đạt khi đường chỉ có một đoạn (dấu bằng của Mệnh đề 2). Median của `độ dài / c_min` cỡ {num(cm[0]['median_length_over_cmin']):.2f}, tức đường ngẫu nhiên dài hơn nhiều so với cận dưới; cận chỉ chặt với đường thẳng.

### 3.2 Hệ quả 1: gap theo c_min là cận trên

| Số bộ | min (gap theo c_min − gap theo c*) | median gap theo c_min | median gap theo c* | Vi phạm |
|---|---|---|---|---|
| {gap['n_triples']} | {gap['min_gap_cmin_minus_gap_cstar']} | {gap['median_gap_cmin']} | {gap['median_gap_cstar']} | {gap['n_violations']} |

Mô tả: số vi phạm là {gap['n_violations']} trên {gap['n_triples']} bộ. Với phân phối đã chọn, median gap theo c_min ({num(gap['median_gap_cmin']):.3f}) lớn gấp khoảng {num(gap['median_gap_cmin']) / num(gap['median_gap_cstar']):.1f} lần median gap thật ({num(gap['median_gap_cstar']):.3f}): cận trên có thể lỏng, nên trên C3 chỉ dùng nó để so sánh tương đối giữa các planner.

### 3.3 Mệnh đề 4: `check_result` phát hiện lỗi

Ô = số lần lỗi được báo bởi **đúng phép kiểm viết cho nó** (khớp phần đầu thông báo, ví dụ `I3: path starts at`) / số lần thử; dòng đầu: số lần báo nhầm trên kết quả nhất quán. Cột cuối: số lần **chỉ** phép kiểm đó báo, tức lỗi không cần phép kiểm khác bắt thay. Lỗi được cài sao cho các phần còn lại vẫn nhất quán: dời đầu / cuối đường thì chi phí và trace tính lại theo độ dài mới; lỗi ở dòng đầu hay dòng giữa của trace thì giữ nguyên dòng cuối và bộ đếm cuối.

{t3}

Mô tả: trên {tot} kết quả bị cài lỗi ({len(single) + len(not_single)} loại), `check_result` báo vi phạm {det} lần, trong đó {right} lần có đúng nhãn bất biến và {right_check} lần do đúng phép kiểm viết cho lỗi đó báo; trên {fa_tot} kết quả nhất quán (thành công, thất bại, và thành công kiểu OMPL với `n_samples = -1` ở `Result` lẫn mọi dòng trace) số lần báo nhầm là {fa}. {len(single)} loại chỉ bị đúng phép kiểm của nó báo trong mọi lần thử. {len(not_single)} loại còn lại kéo theo vi phạm khác **do chính định nghĩa của lỗi**:

{why}

{bookkeeping()}

### 3.4 Lưu `Result` dạng JSON

{t4}

Mô tả: {js_strict} / {js_tot} bản ghi ghi được thành JSON chuẩn (không có `Infinity`/`NaN`); {js_ok} / {js_tot} bản ghi đọc lại đúng từng giá trị (so từng trường, nan bằng nan), và {js_verdict} / {js_tot} lần `check_result` cho cùng kết luận trước khi ghi và sau khi đọc lại. Quy ước: `inf` ghi là `null`, `-inf` và `nan` ghi là chuỗi `"-inf"`, `"nan"`. Phép so sánh dùng giá trị chứ không dùng `to_dict() == to_dict()`, vì cách sau coi `nan` và `inf` là như nhau nếu cả hai cùng được ghi thành `null`. Đường rỗng ghi là `[]` và đọc lại có shape (0, 0): `[]` không mang số chiều.

{section3_collision()}

{section3_envs()}"""


def section3_collision() -> str:
    st = read("state_reference.csv")
    ep = read("endpoint_exact.csv")
    mc = read("motion_count.csv")
    be = read("batch_equivalence.csv")
    lc = read("length_consistency.csv")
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
    t8 = md_table(["d", "Nhóm (điểm)", "Số cặp", "Cặp dài hơn nhóm", "Hợp lệ", "Lệch kết quả",
                   "State check (tuần tự / batch)", "Motion check (tuần tự / batch)"],
                  [[r["dim"], r["batch_points"], r["n_pairs"], r["n_pairs_longer_than_group"],
                    r["n_valid"], r["n_result_mismatch"],
                    f"{r['state_checks_sequential']} / {r['state_checks_batch']}",
                    f"{r['motion_checks_sequential']} / {r['motion_checks_batch']}"] for r in be])
    cnt_ok = all(r["state_checks_sequential"] == r["state_checks_batch"]
                 and r["motion_checks_sequential"] == r["motion_checks_batch"] for r in be)
    t8b = md_table(["d", "δ", "Số cạnh", "L/δ cách số nguyên < 1e-9", "`np.linalg.norm` 1-D ≠ 2-D (bit)",
                    "… làm k khác", "`edge_lengths` 1-D ≠ 2-D (bit)", "k đơn ≠ k batch"],
                   [[r["dim"], r["delta"], r["n_edges"], r["n_length_within_1e-9_of_multiple"],
                     r["n_bits_differ_linalg_norm_1d_vs_2d"], r["n_k_differ_linalg_norm_1d_vs_2d"],
                     r["n_bits_differ_edge_lengths_1d_vs_2d"], r["n_k_differ_single_vs_batch"]] for r in lc])
    np_diff = I(lc, "n_bits_differ_linalg_norm_1d_vs_2d")
    np_note = ("trên máy này hai cách gọi `np.linalg.norm` không lệch nhau lần nào, nên lỗi chỉ là khả năng phụ thuộc thư viện BLAS chứ chưa xảy ra ở đây; dùng `edge_lengths` là để chứng minh không phụ thuộc vào điều đó"
               if np_diff == 0 else f"trên máy này hai cách gọi `np.linalg.norm` lệch nhau {np_diff} lần, nên lỗi là thật")
    t9 = md_table(["d", "δ", "Va chạm thật", "Từ chối sai", "Chấp nhận sai (tỉ lệ trong số va chạm)",
                   "max dây cung bị sót / s", "max độ lấn / (s/2)", "max độ lấn / (dây cung/2)"],
                  [[r["dim"], r["delta"], r["n_truly_colliding"], r["n_false_reject"],
                    f"{r['n_false_accept']} ({100 * num(r['false_accept_share_of_colliding']):.2f}%)",
                    f"{num(r['max_missed_chord_over_s']):.3f}", f"{num(r['max_depth_over_half_s']):.3f}",
                    f"{num(r['max_depth_over_half_chord']):.4f}"]
                   for r in de])
    max_chord = max(num(r["max_missed_chord_over_s"]) for r in de)
    max_depth = max(num(r["max_depth_over_half_s"]) for r in de)
    max_dc = max(num(r["max_depth_over_half_chord"]) for r in de)
    by_d = {}
    for r in de:
        by_d.setdefault(r["dim"], []).append(num(r["false_accept_share_of_colliding"]))
    mono = all(all(x <= y for x, y in zip(v, v[1:])) for v in by_d.values())
    trend = "tăng theo δ ở mọi d" if mono else "nhìn chung tăng theo δ (không đơn điệu ở mọi d)"
    fr = I(de, "n_false_reject")
    shares = [100 * num(r["false_accept_share_of_colliding"]) for r in de]
    t10 = md_table(["w", "δ", "δ ≤ w", "Số cạnh xuyên tường", "Được chấp nhận"],
                   [[r["wall_thickness"], r["delta"], "có" if r["delta_le_w"] == "True" else "không",
                     r["n_crossing_edges"], f"{r['n_accepted']} ({100 * num(r['accepted_share']):.1f}%)"]
                    for r in wc])
    acc_le = sum(int(r["n_accepted"]) for r in wc if r["delta_le_w"] == "True")
    acc_gt = [r for r in wc if r["delta_le_w"] != "True"]
    acc_text = "; ".join(f"w = {r['wall_thickness']}, δ = {r['delta']}: {100 * num(r['accepted_share']):.1f}%"
                         for r in acc_gt if num(r["wall_thickness"]) > 0)
    zero = [r for r in wc if num(r["wall_thickness"]) == 0]
    zs = sorted({f"{100 * num(r['accepted_share']):.1f}" for r in zero}, key=float)
    zero_text = (f"Tường dày 0 (hộp có `lo = hi` trên một trục, `Box` cho phép) bị xuyên ở "
                 f"{zs[0] if len(zs) == 1 else zs[0] + '–' + zs[-1]}% số cạnh với mọi δ: "
                 "không δ nào thỏa `δ ≤ w`, nên bộ sinh môi trường không được tạo hộp như vậy." if zero else "")
    t11 = md_table(["d", "Cách gọi", "State check", "Giây", "µs / state check"],
                   [[r["dim"], r["method"], r["n_state_checks"], f"{num(r['seconds']):.3f}",
                     f"{num(r['us_per_state_check']):.2f}"] for r in tm])
    by = {(r["dim"], r["method"]): num(r["us_per_state_check"]) for r in tm}
    dims = list(dict.fromkeys(r["dim"] for r in tm))
    speed = [by[(d, "sequential is_state_valid loop")] / by[(d, "is_motion_valid_batch")] for d in dims]
    speed1 = [by[(d, "sequential is_state_valid loop")] / by[(d, "is_motion_valid")] for d in dims]

    return f"""Mục 3.5–3.11 kiểm bộ kiểm tra va chạm (`src/sbp/env/collision.py`, mục 2.3). Nguồn: `tables/state_reference.csv`, `endpoint_exact.csv`, `motion_count.csv`, `batch_equivalence.csv`, `length_consistency.csv`, `discretization_error.csv`, `wall_crossing.csv`, `motion_timing.csv`. Unit test tương ứng: `tests/test_collision.py`.

### 3.5 Mệnh đề 6: kiểm tra trạng thái

{t5}

Mô tả: so với vòng lặp `Box.contains` (hộp đóng), số điểm lệch là {I(st, 'n_mismatch_is_state_valid')} với `is_state_valid` và {I(st, 'n_mismatch_vectorised')} với bản vector hóa, trên {I(st, 'n_points')} điểm, trong đó {I(st, 'n_on_boundary')} điểm nằm đúng trên mặt, cạnh hoặc góc hộp (đều được tính là không hợp lệ: {I(st, 'n_invalid_on_boundary_ref')} / {I(st, 'n_on_boundary')}).

### 3.6 Bổ đề 1: điểm cuối chính xác

{t6}

Mô tả: dạng `a + t·(b − a)` tại `t = 1` lệch khỏi `b` ở {100 * naive_share:.1f}% số cặp (tăng theo d vì có nhiều tọa độ hơn để lệch); dạng `(1 − t)·a + t·b` dùng trong mã lệch {I(ep, 'n_differ_one_minus_t_a_plus_t_b')} lần. Vì vậy mã phải dùng dạng thứ hai; với dạng thứ nhất, điểm cuối được kiểm tra thường không phải `b`.

### 3.7 Mệnh đề 9(a): đếm như kiểm tra tuần tự

{t7}

Mô tả: so với vòng lặp tuần tự dừng ở va chạm đầu (gọi `is_state_valid` từng điểm), số lần lệch kết quả là {I(mc, 'n_result_mismatch')} và lệch bộ đếm là {I(mc, 'n_count_mismatch')} trên {I(mc, 'n_motions')} cạnh.

### 3.8 Mệnh đề 9(b): batch bằng tuần tự

{t8}

Mô tả: số cặp lệch kết quả là {I(be, 'n_result_mismatch')} / {I(be, 'n_pairs')}; hai bộ đếm của bản batch {'bằng đúng' if cnt_ok else 'KHÁC'} bản tuần tự ở mọi dòng, kể cả khi ép nhóm nhỏ để {I(be, 'n_pairs_longer_than_group')} cặp đi qua đường xử lý cặp dài.

Độ dài cạnh trong bản đơn và bản batch (bước đầu của chứng minh Mệnh đề 9(b)):

{t8b}

Mô tả: mọi cạnh được dựng để `L/δ` sát một số nguyên, chỗ mà lệch một ulp của `L` sẽ đổi `k`. `edge_lengths` cho cùng giá trị từng bit ở bản 1-D và 2-D ({I(lc, 'n_bits_differ_edge_lengths_1d_vs_2d')} lần lệch), và `k` của bản đơn và bản batch lệch {I(lc, 'n_k_differ_single_vs_batch')} lần. Về `np.linalg.norm`: {np_note}.

### 3.9 Mệnh đề 7–8: so với lời giải chính xác

{t9}

Mô tả: số lần từ chối sai là {fr} (Mệnh đề 7). Chấp nhận sai có xảy ra, chiếm {min(shares):.2f}–{max(shares):.2f}% số cạnh va chạm thật, {trend}. Đó là các cạnh cắt qua một góc hoặc một cạnh của hộp (dây cung đi vào và ra qua hai mặt kề nhau; đi qua hai mặt đối diện thì dây cung dài ít nhất bằng cạnh hộp ≥ 5 > s): dây cung bị sót dài nhất bằng {max_chord:.3f}·s (< s, Mệnh đề 8a), độ lấn sâu nhất bằng {max_depth:.3f}·(s/2) (≤ s/2, Mệnh đề 8b) và không vượt {max_dc:.4f} lần nửa dây cung bị sót (≤ 1, Mệnh đề 8c). Giá trị {max_dc:.4f} sát `1/√2 ≈ 0.7071`, đúng mức tính tay cho một dây cung cắt góc vuông giữa hai mặt kề nhau dưới góc 45° (docs, Nhận xét sau Mệnh đề 8).

### 3.10 Hệ quả 2(i): xuyên tường

{t10}

Mô tả: khi `δ ≤ w`, số cạnh xuyên tường được chấp nhận là {acc_le} (kể cả trường hợp `δ = w`). Khi `0 < w < δ` đã có cạnh xuyên tường được chấp nhận ({acc_text}), nên điều kiện `δ ≤ w` là chặt. {zero_text} Với tham số môi trường theo thiết kế, C1, C2, maze (w ≥ 4, δ = 0.5) và C3 (w ≥ 10, δ = 1) thỏa điều kiện với dư ít nhất 8 lần; mục 3.12 kiểm lại trên mọi instance thật.

### 3.11 Thời gian mỗi state check (phụ thuộc máy)

{t11}

Mô tả: đây là số đo thời gian trên máy ở mục 0, chỉ để tham khảo. Cùng số state check, `is_motion_valid` nhanh hơn vòng lặp gọi `is_state_valid` từng điểm khoảng {min(speed1):.0f}–{max(speed1):.0f} lần, và `is_motion_valid_batch` nhanh hơn khoảng {min(speed):.0f}–{max(speed):.0f} lần. Thời gian của một state check phụ thuộc cách gọi, nên thời gian chạy và số check là hai thước đo khác nhau (Mệnh đề 10); bài so sánh planner theo cả hai. Bảng này đổi mỗi lần chạy lại script; các bảng khác cố định theo seed.
"""


def section3_envs() -> str:
    ev = read("envs_validity.csv")
    nc = read("envs_negative_controls.csv")
    order = ["C1", "C2", "C3", "maze2d"]
    rows = []
    for cls in order:
        g = [r for r in ev if r["cls"] == cls]
        if not g:
            continue
        rows.append([cls, len(g), f"{min(num(r['thickness_over_delta']) for r in g):.2f}",
                     f"{min(num(r['clear_start']) for r in g):.3g}",
                     f"{min(num(r['clear_goal']) for r in g):.3g}",
                     f"{sum(r['straight_line_blocked'] == 'True' for r in g)} / {len(g)}",
                     f"{sum(r['rebuild_equal'] == 'True' for r in g)} / {len(g)}",
                     sum(r["violations"] != "none" for r in g)])
    t12 = md_table(["Lớp", "Instance", "min bề dày / δ", "min khoảng trống start",
                    "min khoảng trống goal", "Đường thẳng bị chặn", "Dựng lại từ tên đúng",
                    "Instance vi phạm"], rows)
    c3 = [r for r in ev if r["cls"] == "C3"]
    c3_rows = []
    for d in sorted({r["dim"] for r in c3}):
        g = [r for r in c3 if r["dim"] == d]
        occ = [num(r["occupancy"]) for r in g]
        kept = [int(r["n_obstacles"]) for r in g]
        c3_rows.append([d, len(g), f"{min(kept)}–{max(kept)}",
                        f"{100 * min(occ):.1f}–{100 * max(occ):.1f}%",
                        f"{100 * sum(occ) / len(occ):.1f}%",
                        f"{100 * max(num(r['occupancy_se']) for r in g):.2f}%",
                        f"{min(num(r['box_dist_min']) for r in g):.3g}"])
    t12b = md_table(["d", "Instance", "Hộp giữ lại", "Tỷ lệ bị chiếm", "Trung bình",
                     "Sai số chuẩn lớn nhất", "min khoảng cách start/goal tới hộp"], c3_rows)
    c1 = [r for r in ev if r["cls"] == "C1"]
    gaps = [num(r["gap_center"]) for r in c1]
    near = min(abs(y - 50) for y in gaps)
    t13 = md_table(["Bản đồ cố ý sai", "Lớp", "δ", "Vi phạm mong đợi", "Phát hiện", "Khớp"],
                   [[r["control"], r["cls"], r["delta"], r["expected_violations"], r["detected"],
                     "có" if r["match"] == "True" else "KHÔNG"] for r in nc])
    n_bad = sum(r["violations"] != "none" for r in ev)
    n_match = sum(r["match"] == "True" for r in nc)
    return f"""Mục 3.12–3.13 kiểm các môi trường (`src/sbp/env/generators.py`, `configs/envs.yaml`; mục 2.4). Nguồn: `tables/envs_validity.csv`, `envs_negative_controls.csv`. Unit test tương ứng: `tests/test_generators.py`. Mọi phép kiểm ở đây là hình học chính xác (khoảng cách Euclid tới hộp, giao đoạn–hộp theo phương pháp slab), không qua kiểm tra rời rạc.

### 3.12 Mệnh đề 11–14: mọi instance trong `configs/envs.yaml`

{t12}

Mô tả: trên {len(ev)} instance (tập chỉnh tham số, tập báo cáo và maze), số instance vi phạm là {n_bad}. Bề dày nhỏ nhất của vật cản không dưới {min(num(r['thickness_over_delta']) for r in ev):.1f} lần δ (Mệnh đề 13); khoảng trống của start và goal tới vật cản và biên không dưới {min(min(num(r['clear_start']), num(r['clear_goal'])) for r in ev):.3g} (Mệnh đề 12, δ ≤ 1); mọi instance dựng lại đúng từ tên (Mệnh đề 11). Ở C1, đường thẳng start–goal bị chặn ở mọi instance, và tâm khe gần đường `y = 50` nhất cách {near:.2f} (≥ 7.5, Mệnh đề 14). Khoảng cách từ start/goal tới hộp gần nhất ở C3 lớn hơn 3, đúng luật lọc.

C3, tỷ lệ thể tích bị chiếm (ước lượng Monte Carlo trong `meta` của từng instance):

{t12b}

Mô tả: số liệu chỉ để mô tả các bản đồ; so với dự đoán giải tích: `reports/envs/summary.md`, mục 4.3.

### 3.13 Đối chứng âm

{t13}

Mô tả: cùng các phép kiểm của mục 3.12 chạy trên các bản đồ cố ý sai; {n_match} / {len(nc)} hàng cho đúng vi phạm mong đợi, kể cả bản đồ đúng (không báo nhầm). Vậy "0 vi phạm" ở mục 3.12 là kết quả của phép kiểm có khả năng phát hiện từng loại lỗi, không phải của phép kiểm không bao giờ báo.
"""


SECTION4 = """## 4. Bàn giao: kiểu dữ liệu chung, bộ kiểm tra va chạm và môi trường

Code: `src/sbp/core/types.py` (chỉ dùng numpy). Mọi phần khác import từ đây.

```python
from sbp.core.types import Box, Problem, Result, Planner, check_result

b = Box([48, 0], [52, 40])                  # hộp đóng; ==, hash theo tọa độ; bất biến
p = Problem(name="demo", dim=2, lo=[0, 0], hi=[100, 100], start=[20, 50], goal=[80, 50],
            goal_radius=5.0, obstacles=[b], seed=0)   # frozen; obstacles lưu thành tuple
p.c_min                                     # 60.0: cận dưới của mọi chi phí
LO, HI = p.obstacle_arrays()                # (m, d), dùng cho kiểm tra va chạm vector hóa

d = result.to_dict()                        # JSON chuẩn: inf -> null
r = Result.from_dict(d)                     # bỏ qua khóa ngoài Result (config, host, ...)
violations = check_result(r, p)             # [] nếu nhất quán; mỗi phần tử có nhãn I1/I2/I3
```

- Planner: `__init__(problem, checker, rng, **params)`, `solve(time_budget=None, max_samples=None) -> Result`; thêm một dòng vào `trace` **mỗi khi** chi phí tốt nhất giảm.
- Baseline không có trace: đặt `extra["no_trace"] = True` để `check_result` bỏ qua I2.
- Không biết số mẫu (OMPL): ghi `n_samples = -1` ở `Result` **và** ở mọi dòng trace; trộn −1 với số đã biết bị báo vi phạm I2.
- `Problem` không sửa được sau khi tạo; muốn biến thể thì tạo `Problem` mới. `meta` chỉ chứa giá trị Python thuần (str, int, float, bool, None, list, dict), không chứa mảng numpy.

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

```python
import yaml
from sbp import config
from sbp.env.collision import CollisionChecker
from sbp.env.generators import get_problem, list_problems

delta = yaml.safe_load(open(config.CONFIG_DIR / "envs.yaml", encoding="utf-8"))["delta"]   # δ của từng lớp
for name in list_problems("report"):        # "tune" để chỉnh tham số; hai tập không giao nhau
    p = get_problem(name)                   # dựng lại đúng bài toán từ tên
    cc = CollisionChecker(p, delta[p.meta["cls"]])
```

- Tên instance: `C1_gap0.03_s100`, `C2_w2_s100`, `C3_d4_s100`, `maze2d`. Runner chỉ cần ghi tên vào JSONL; `get_problem(tên)` dựng lại đúng bài toán.
- δ của từng lớp chỉ ghi ở `configs/envs.yaml`; mọi vật cản dày ít nhất δ của lớp đó (Mệnh đề 13).
- C1: tâm khe không bao giờ nằm trong `(42.5, 57.5)`, nên đường tối ưu luôn phải đi qua khe và bẻ góc (Mệnh đề 14). Tâm khe chỉ phụ thuộc seed (Mệnh đề 15).
- C3: mọi seed trong `configs/envs.yaml` có chứng chỉ khả thi chính xác (`reports/envs/summary.md`, mục 4.1); `meta` có `occupancy`, `n_boxes_kept`.
- Chạy lại kiểm chứng: `python scripts/check_core_env.py` rồi `python scripts/build_core_env_summary.py`.
"""

SECTION5 = """## 5. Giới hạn

- **`check_result` không kiểm tra va chạm.** I3 bảo đảm đường nối đúng start với goal và chi phí đúng bằng độ dài, nhưng không bảo đảm từng cạnh nằm trong `X_free`. Runner kiểm lại từng cạnh của lời giải bằng một `CollisionChecker` riêng (trường `path_valid`), để không cộng vào bộ đếm của planner.
- **Kiểm tra cạnh rời rạc có thể cắt góc hộp** (mục 3.9: một phần nhỏ số cạnh va chạm thật được chấp nhận, tăng theo δ), nhưng chỉ lấn sâu tối đa δ/2 (Mệnh đề 8). Không có δ nào loại hết được hiện tượng này; hệ quả là chi phí có thể nhỏ hơn `c*` một chút (Hệ quả 2(ii), quyết định P7).
- **Thời gian chạy khác số check được đếm** (mục 3.11, Mệnh đề 10): bản vector hóa đánh giá cả những điểm sau va chạm đầu trong cùng một khối. Số check là thước đo của mô hình oracle; thời gian phụ thuộc cách cài và máy.
- **Mệnh đề 7–8 xét điểm kiểm tra chính xác**; điểm thật lệch cỡ `10⁻¹⁴` do làm tròn, nhỏ hơn δ hàng chục bậc. Các bảng ở mục 3.9 dùng số thực dấu phẩy động thật và vẫn khớp cận.
- **Kiểm chứng ở mục 3 dùng kết quả giả**, dựng để nhất quán rồi cài lỗi; nó cho thấy `check_result` phát hiện được các loại lỗi đã liệt kê, không chứng minh phát hiện mọi lỗi có thể có. Trên kết quả thật, runner gọi `check_result` cho mọi lần chạy (quyết định P2); số vi phạm ở `reports/experiments/summary.md`.
- **Nhận xét 1 chỉ phác thảo** vì sao đích là điểm vẫn giữ completeness / optimality khi `x_goal` có khoảng trống; phát biểu đầy đủ thuộc phần từng planner.
- **Cận `c_min` có thể lỏng** khi phải đi vòng (mục 3.2), nên gap trên C3 là cận trên thô.
- **Khả thi của C3 chỉ biết cho các seed đã chứng nhận**: không chứng minh được hộp ngẫu nhiên luôn chừa đường đi (mục 2.4, Phạm vi). Mọi seed trong `configs/envs.yaml` có chứng chỉ (`reports/envs/summary.md`, mục 4.1); một seed C3 mới phải được chứng nhận trước khi dùng.
- **Vùng đích của C2 ở tỷ lệ 1 lòi ra ngoài bản đồ**: với `L = 48`, quả cầu đích bán kính 5 quanh `(20, 0)` vượt biên `x = 24` một đơn vị; 5.2% diện tích của nó nằm ngoài `X` (mục 2.4, Phạm vi). `c*` không đổi vì được tính tới điểm goal, và goal vẫn cách biên 4 ≥ δ nên Nhận xét 1 vẫn đúng. Từ tỷ lệ 2 trở lên, quả cầu đích nằm trọn trong `X`.
- **Khe hẹp nhất của C1 rộng hơn với planner kiểm tra rời rạc**: cạnh được chấp nhận có thể lấn vào tường tối đa δ/2 mỗi bên (Mệnh đề 8), nên với khe cao 2 và δ = 0.5, khe hiệu dụng có thể rộng tới 2.5. Chi phí khi đó vẫn không nhỏ hơn `c*_{δ/2}` (Hệ quả 2(ii)).
- **Bất biến của `Problem` chặn sửa nhầm, không chặn cố ý**: `object.__setattr__(p, ...)` vẫn vượt được `frozen`, và `meta` (dict) vẫn sửa được tại chỗ; `meta` không đi vào oracle nên không làm sai Mệnh đề 1, nhưng có đi vào `==`.
"""


def main() -> None:
    theory = (DIR / "theory.md").read_text(encoding="utf-8").strip()
    proposals = (DIR / "proposals.md").read_text(encoding="utf-8").strip()
    head = f"""# Nền chung: bài toán, kiểu dữ liệu, bộ kiểm tra va chạm và môi trường — {dt.date.today().isoformat()}, commit {git_hash()}

> Mọi con số ở mục 0, 3 được sinh bởi `scripts/build_core_env_summary.py` từ `reports/core_env/tables/*.csv` (do `scripts/check_core_env.py` tạo ra). Mục 1–2 (lý thuyết, chứng minh) viết tay ở `reports/core_env/theory.md`; mục 6–7 (quyết định thiết kế, tài liệu tham khảo) ở `reports/core_env/proposals.md`.
"""
    text = "\n\n".join([head.strip(), section0().strip(), theory, section3().strip(),
                        SECTION4.strip(), SECTION5.strip(), proposals]) + "\n"
    out = DIR / "summary.md"
    out.write_text(text, encoding="utf-8", newline="\n")
    print(f"  wrote {out.relative_to(config.ROOT)}")


if __name__ == "__main__":
    main()

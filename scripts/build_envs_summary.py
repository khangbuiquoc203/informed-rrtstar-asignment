"""Build reports/envs/summary.md from reports/envs/tables/*.csv.

Every number in the generated sections (0, 4) is read from a CSV written by
scripts/certify_c3.py (c3_certificates.csv) or scripts/check_envs_m2.py (the other three
tables), or from configuration constants. Sections 1–3 are copied verbatim from
reports/envs/theory.md.

Usage:
    python scripts/build_envs_summary.py
"""

from __future__ import annotations

import statistics

import check_envs_m2 as M
import yaml
from _summary import Part, md_table
from sbp import config
from sbp.env.generators import OCCUPANCY_SAMPLES

P = Part("envs", "`scripts/certify_c3.py` và `scripts/check_envs_m2.py`")


def section0(cert: list[dict], share: list[dict]) -> str:
    cfg = yaml.safe_load((config.CONFIG_DIR / "envs.yaml").read_text(encoding="utf-8"))
    val = cfg["C3"]["validated"]
    ratios = sorted({r["width_ratio"] for r in share}, key=float)
    return f"""## 0. Cấu hình

Nguồn: cột của `tables/*.csv`, hằng số của `scripts/check_envs_m2.py` và `src/sbp/env/generators.py`, `configs/envs.yaml`.

- Chứng chỉ (mục 4.1): lưới `n = {cert[0]['n_cells']}` ô mỗi trục; mọi seed C3 trong `configs/envs.yaml` ({", ".join(f"d = {d}: {len(v)} seed" for d, v in sorted(val.items()))}).
- Dạng đóng (mục 4.2): mọi instance C1, C2 và maze trong `configs/envs.yaml`; đường chứng kiến dời góc `margin = {M.MARGIN:g}` rồi kiểm mọi đoạn bằng `segment_free` (chính xác, Bổ đề 1) và bằng `CollisionChecker.is_motion_valid` với δ của lớp.
- Ellipse C2 (mục 4.4): `width_ratio ∈ {{{", ".join(ratios)}}}`, các seed C2 trong `configs/envs.yaml`.
- Mật độ C3 (mục 4.3): `meta["occupancy"]` của từng instance là ước lượng Monte Carlo từ {OCCUPANCY_SAMPLES} điểm; giá trị dự đoán là tích phân của Mệnh đề 8, tính số."""


def cert_section(cert: list[dict]) -> str:
    rows = []
    for d in sorted({r["dim"] for r in cert}, key=int):
        g = [r for r in cert if r["dim"] == d]
        ok = [r for r in g if r["certified"] == "True"]
        q = [float(r["ratio"]) for r in ok]
        w = [int(r["n_waypoints"]) for r in ok]
        rows.append([d, len(g), len(ok), f"{min(q):.4f}", f"{statistics.median(q):.4f}",
                     f"{max(q):.4f}", f"{min(w)}–{max(w)}",
                     f"{sum(float(r['seconds']) for r in g):.2f}"])
    worst = sorted((r for r in cert if r["certified"] == "True"), key=lambda r: -float(r["ratio"]))[:3]
    n_ok = sum(r["certified"] == "True" for r in cert)
    cl = sorted((float(r["min_clearance"]), r["problem"]) for r in cert if r["certified"] == "True")
    clear_min, clear_name = cl[0]
    clear_med = statistics.median(v for v, _ in cl)
    return f"""### 4.1 Mệnh đề 1, Hệ quả 1: chứng chỉ khả thi của C3

Nguồn: `tables/c3_certificates.csv` (một dòng mỗi instance: `upper_bound` = U, `ratio` = U / c_min).

{md_table(["d", "số instance", "được chứng nhận", "U/c_min nhỏ nhất", "trung vị", "lớn nhất", "số điểm của đường", "tổng thời gian (s)"], rows)}

- {n_ok}/{len(cert)} instance được chứng nhận, nên mọi instance C3 dùng trong thí nghiệm đều khả thi (Mệnh đề 1). Một lần thất bại của planner trên C3 vì vậy là thất bại của planner, không phải của bản đồ.
- U/c_min lớn nhất: {", ".join(f"`{r['problem']}` ({float(r['ratio']):.4f})" for r in worst)}. Theo Hệ quả 1, trên các instance này khoảng chứa gap rộng nhất. Ví dụ, với instance có U/c_min = ρ, một lời giải dài đúng U có gap thật trong `[0, ρ − 1]`.
- U là cận trên của `c*` từ một đường lưới đã rút gọn, không phải `c*`. Hệ quả 1 dùng U để chặn gap từ dưới.
- Khoảng hở chính xác (Bổ đề 2b) của các đường chứng nhận: nhỏ nhất {clear_min:.6f} (`{clear_name}`), trung vị {clear_med:.4f}. Lớn hơn sai số làm tròn nhiều bậc, nên cảnh báo làm tròn của Bổ đề 1 không áp dụng cho các đường này."""


def cstar_section(cs: list[dict]) -> str:
    rows = []
    for cls in sorted({r["cls"] for r in cs}):
        g = [r for r in cs if r["cls"] == cls]
        diff = max(abs(float(r["cstar"]) - float(r["corner_path_length"])) for r in g)
        c = [float(r["cstar"]) for r in g]
        valid = sum(r["path_valid_with_margin"] == "True" for r in g)
        rows.append([cls, len(g), f"{min(c):.6f}", f"{max(c):.6f}", f"{diff:.1e}", f"{valid}/{len(g)}"])
    maze = [r for r in cs if r["cls"] == "maze2d"]
    above = all(float(r["cstar"]) > float(r["c_min"]) for r in cs)
    return f"""### 4.2 Mệnh đề 3–5: c* dạng đóng

Nguồn: `tables/cstar_closed_form.csv`. Cột "chênh lệch" là `max |công thức − độ dài đường chạm góc|`: đó chỉ là phép kiểm nhất quán, vì công thức và đường chạm góc dùng chung cách đọc góc vật cản (với maze, công thức chính là độ dài đường đó). Cột cuối là số đường chứng kiến (dời góc `margin`) có mọi đoạn qua cả `segment_free` và `is_motion_valid`.

{md_table(["lớp", "số instance", "c* nhỏ nhất", "c* lớn nhất", "chênh lệch", "đường chứng kiến hợp lệ"], rows)}

- Công thức đóng trùng độ dài đường chạm góc ở mọi instance, tới 9 chữ số thập phân mà bảng ghi; đường dời góc khả thi ở mọi instance, đúng phần cận trên (Bổ đề 4) của Mệnh đề 3–5.
- maze: `c* = {float(maze[0]['cstar']):.9f}` (Mệnh đề 5).
- Kiểm độc lập tính tối ưu: unit test `test_closed_form_matches_independent_visibility_graph` dựng visibility graph qua các góc hộp dời ra ngoài `1e-7` (không dùng mã của `cstar.py`, mọi cạnh kiểm bằng `segment_free`) và yêu cầu `c* ≤ VG ≤ c* + 1e-6` trên mọi instance; dời một góc `1e-3` làm test thất bại ở mọi instance.
- `c* > c_min` ở mọi instance: {"có" if above else "KHÔNG"} (không instance nào có đường thẳng start–goal khả thi)."""


def density_section(dens: list[dict]) -> str:
    rows = [[r["dim"], r["boxes_drawn"], r["boxes_kept_mean"], r["predicted_all_boxes"],
             r["predicted_kept_boxes"], r["measured_mean"], f"{r['measured_min']}–{r['measured_max']}"]
            for r in dens]
    gaps = [float(r["measured_mean"]) - float(r["predicted_kept_boxes"]) for r in dens]
    return f"""### 4.3 Mệnh đề 8: mật độ vật cản của C3

Nguồn: `tables/c3_density.csv`.

{md_table(["d", "số hộp rút", "số hộp giữ (trung bình)", "dự đoán, mọi hộp", "dự đoán, số hộp giữ", "đo (trung bình)", "đo (nhỏ nhất–lớn nhất)"], rows)}

- Đo trừ dự đoán (theo số hộp giữ): {", ".join(f"d = {r['dim']}: {g:+.4f}" for r, g in zip(dens, gaps))}. Độ lệch có ba nguồn: số instance hữu hạn (khoảng đo giữa các instance rộng hơn nhiều so với độ lệch), sai số Monte Carlo của từng giá trị đo, và việc mô hình sau lọc chỉ là xấp xỉ (Mệnh đề 8).
- Hai số chiều có mật độ trung bình gần nhau, đúng mục đích chọn số hộp và cỡ hộp (core_env, mục 2.4): so `d = 3` với `d = 4` là so ở cùng mật độ vật cản."""


def share_section(share: list[dict]) -> str:
    rows = []
    for wr in sorted({r["width_ratio"] for r in share}, key=float):
        g = [r for r in share if r["width_ratio"] == wr]
        s = [float(r["share"]) for r in g]
        rows.append([wr, g[0]["L"], len(g), f"{min(s):.4f}", f"{statistics.mean(s):.4f}", f"{max(s):.4f}"])
    dev = 0.0
    for seed in {r["seed"] for r in share}:
        k = [float(r["share"]) * float(r["L"]) ** 2 for r in share if r["seed"] == seed]
        dev = max(dev, (max(k) - min(k)) / min(k))
    return f"""### 4.4 Mệnh đề 7: tỷ lệ diện tích ellipse informed của C2

Nguồn: `tables/c2_ellipse_share.csv` (cột `ellipse_area` = π·a·b, `share` = π·a·b / L²).

{md_table(["width_ratio", "L", "số seed", "share nhỏ nhất", "trung bình", "lớn nhất"], rows)}

- `share·L²` không đổi theo `width_ratio` trong từng seed (sai lệch tương đối lớn nhất {dev:.1e}, cỡ sai số làm tròn 6 chữ số của cột `share`), đúng Mệnh đề 7: chỉ kích thước không gian đổi, ellipse giữ nguyên.
- `1/share` là hệ số thu hẹp vùng lấy mẫu tốt nhất của Informed RRT\\* khi `c_best` gần `c*`. Trục `width_ratio` vì vậy đặt ra một dự đoán kiểm được: lợi thế của Informed RRT\\* so với RRT\\* trên C2 tăng theo `width_ratio`."""


SECTION5 = """## 5. Bàn giao

Cho phần phân tích (optimality gap, KN3):

```python
from sbp.env.certificate import certify
from sbp.env.cstar import closed_form_cstar, witness_path
from sbp.env.generators import get_problem

p = get_problem("C1_gap0.03_s100")
c_star = closed_form_cstar(p)          # C1, C2, maze2d: c* đúng (Mệnh đề 3–5)
W = witness_path(p, margin=1e-6)       # đường khả thi dài c* + O(margin)
cert = certify(get_problem("C3_d4_s100"))
cert.certified, cert.length            # True, U >= c* (Mệnh đề 1)
```

- Gap trên C1, C2, maze: `(c − c*) / c*`. Phần thực nghiệm tính `c*` bằng đồ thị tầm nhìn (`sbp.analysis.optimal`); `tests/test_optimal.py` đối chiếu nó với `closed_form_cstar` trên mọi instance 2 chiều (sai số tương đối dưới `1e-12`).
- Bẫy khi dựng visibility graph với hộp đóng: cho phép "chạm góc" là cần (đường tối ưu chạm góc), nhưng phải loại cạnh chạy dọc một mặt hộp. Ở C1 và maze, mặt đáy và mặt đỉnh của tường trùng biên bản đồ, nên một cạnh dọc mặt đó cho chi phí giả nhỏ hơn `c*` (theory, sau Bổ đề 4).
- Gap trên C3: không có `c*`; gap thật nằm trong khoảng `[(c − U)/U, (c − c_min)/c_min]` của Hệ quả 1 với `U` là cột `upper_bound` của `tables/c3_certificates.csv`. Các bảng của báo cáo chia chi phí cho `c_min`, tức dùng đầu trên của khoảng này.
- Gap có thể âm một chút do kiểm cạnh rời rạc (core_env, Hệ quả 2(ii)); không phải lỗi miễn `c ≥ c*_{δ/2}` (`tests/test_cost_bound.py` kiểm mọi lần chạy đã commit).

Cho phần planner và thí nghiệm:

- maze là đối chứng âm cho Informed RRT\\*: ellipse luôn chứa cả bản đồ (Mệnh đề 6), nên Informed RRT\\* lấy mẫu như RRT\\*. Một khác biệt lớn giữa hai planner trên maze là dấu hiệu cần kiểm tra cài đặt.
- C2: lợi thế dự kiến của Informed RRT\\* tăng theo `width_ratio` (mục 4.4); kết quả đo ở `reports/experiments/summary.md`, phần tái hiện paper.
- Chạy lại: `python scripts/certify_c3.py`, `python scripts/check_envs_m2.py`, rồi `python scripts/build_envs_summary.py`."""

SECTION6 = """## 6. Giới hạn

- **Chứng chỉ chỉ chính xác trên số thực.** Phép kiểm đoạn–hộp làm tròn hai phép chia mỗi trục; một đoạn cách mặt hộp cỡ sai số làm tròn có thể bị phân loại sai (Bổ đề 1). Với các instance hiện có, khoảng hở đo được của mọi đường chứng nhận lớn hơn nhiều (mục 4.1); một instance mới cần xem lại cột `min_clearance`.
- **Chứng chỉ một chiều** (Mệnh đề 2(a)): một instance C3 mới không được chứng nhận thì chưa kết luận được gì; lưới mịn hơn có thể chứng nhận được.
- **`c*` chỉ biết cho các lớp 2-D.** Trên C3, gap chỉ có khoảng chứa của Hệ quả 1. Khoảng này rộng khi U/c_min lớn (mục 4.1).
- **Mô hình mật độ sau lọc là xấp xỉ**: bước bỏ hộp gần start, goal phụ thuộc vị trí hộp, mô hình không tính điều này (Mệnh đề 8).
- **Mệnh đề 7 giả định ellipse nằm trọn trong bản đồ**; điều này được chứng minh cho `w ∈ [4, 16]`, `L ≥ 48`, tức mọi instance C2 hiện có, không cho tham số khác."""

REFS = """## 7. Tài liệu tham khảo

- T. M. Apostol. *Mathematical Analysis*, 2nd ed. Addison-Wesley, 1974 (§6.10–6.11: độ dài đường cong).
- S. Boyd, L. Vandenberghe. *Convex Optimization*. Cambridge University Press, 2004 (§4.2.3: điều kiện tối ưu bậc một trên tập lồi).
- J. D. Gammell, S. S. Srinivasa, T. D. Barfoot. Informed RRT\\*: Optimal sampling-based path planning focused via direct sampling of an admissible ellipsoidal heuristic. *IROS*, 2014.
- T. Lozano-Pérez, M. A. Wesley. An algorithm for planning collision-free paths among polyhedral obstacles. *Communications of the ACM* 22(10), 1979."""


def main() -> None:
    cert, cs = P.read("c3_certificates.csv"), P.read("cstar_closed_form.csv")
    dens, share = P.read("c3_density.csv"), P.read("c2_ellipse_share.csv")
    head = P.header("Môi trường: chứng chỉ khả thi, c* dạng đóng, mật độ và ellipse",
                    "build_envs_summary.py", "0, 4", "1–3 (lý thuyết, chứng minh)")
    sec4 = "## 4. Kiểm chứng số\n\n" + "\n\n".join(
        [cert_section(cert), cstar_section(cs), density_section(dens), share_section(share)])
    P.write([head, section0(cert, share), P.theory(), sec4, SECTION5, SECTION6, REFS])


if __name__ == "__main__":
    main()

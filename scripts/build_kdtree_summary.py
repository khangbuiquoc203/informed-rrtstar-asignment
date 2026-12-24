"""Build reports/kdtree/summary.md from reports/kdtree/tables/*.csv.

Every number in the generated sections (0, 3) is read from a CSV written by
scripts/ablation_nn.py (timing table, and --depth for the depth table) or from that script's
configuration constants. Sections 1–2 are copied verbatim from reports/kdtree/theory.md.
Also writes report/tables/kdtree_macros.tex, the numbers quoted in Section 4 of the report.

Usage:
    python scripts/build_kdtree_summary.py
"""

from __future__ import annotations

from pathlib import Path

import ablation_nn as A
from _summary import Part, md_table
from sbp.analysis import tables as T
from sbp.config import LATEX_DIR

P = Part("kdtree", "`scripts/ablation_nn.py` và `scripts/ablation_nn.py --depth`")


def section0(depth: list[dict], timing: list[dict]) -> str:
    leaf = depth[0]["leaf_size"]
    return f"""## 0. Cấu hình

Nguồn: hằng số của `scripts/ablation_nn.py`, cột cấu hình của `tables/ablation_nn.csv` và `tables/kdtree_depth.csv`; mã trong `src/sbp/ds/kdtree.py`.

- Cỡ lá `L = {leaf}` (mặc định của `KDTree`).
- Thời gian (mục 3.2–3.3): `n ∈ {{{", ".join(str(n) for n in A.NS)}}}`, `d ∈ {{{", ".join(str(d) for d in A.DIMS)}}}`; điểm và {A.N_QUERIES} truy vấn đều trong `[0, 1]^d`, luồng ngẫu nhiên `(SEED, d, n)`; mỗi cấu hình đo {A.REPEATS} lần, báo trung vị. Bán kính `r` thỏa `n·V_d·r^d = log n` (Mệnh đề 5).
- Độ sâu (mục 3.1): `n ∈ {{{", ".join(sorted({r["n"] for r in depth}, key=int))}}}`, cùng điểm chèn theo thứ tự ngẫu nhiên và theo thứ tự tăng dần của `x₁`; luồng `(SEED, d, n, 1)`. Bảng này tất định, không phụ thuộc máy.
- Thời gian phụ thuộc máy và tải; chỉ so sánh tương đối trong cùng một lần chạy có ý nghĩa."""


def depth_section(depth: list[dict]) -> str:
    rows, excess = [], []
    for d in sorted({r["d"] for r in depth}, key=int):
        for n in sorted({r["n"] for r in depth}, key=int):
            g = {r["order"]: r for r in depth if r["d"] == d and r["n"] == n}
            lg = float(g["random"]["log2_n_over_leaf"])
            excess.append(int(g["random"]["depth"]) - lg)
            rows.append([d, n, f"{lg:.2f}", g["random"]["depth"], g["sorted_x1"]["depth"]])
    sorted_d2 = [int(r["depth"]) for r in depth if r["d"] == "2" and r["order"] == "sorted_x1"]
    ns = sorted({int(r["n"]) for r in depth})
    return f"""### 3.1 Mệnh đề 3: độ sâu của cây

Nguồn: `tables/kdtree_depth.csv`.

{md_table(["d", "n", "log₂(n/L)", "độ sâu, thứ tự ngẫu nhiên", "độ sâu, sắp theo x₁"], rows)}

- Thứ tự ngẫu nhiên: độ sâu vượt `log₂(n/L)` từ {min(excess):.2f} tới {max(excess):.2f} tầng trên mọi cấu hình, phù hợp với độ sâu `O(log n)` của Mệnh đề 3(b) (đo, không chứng minh).
- Sắp theo `x₁`, `d = 2`: độ sâu {", ".join(str(v) for v in sorted_d2)} khi `n` = {", ".join(str(n) for n in ns)}, tăng nhanh hơn hẳn `log n`. Chọn trục trải rộng nhất làm chậm hiện tượng (xa dưới `n/L`) nhưng không bỏ được; ở `d = 4` hiện tượng yếu hơn.
- Mệnh đề 3(a) (`d = 1`, độ sâu đúng bằng công thức tuyến tính) được kiểm bằng unit test `test_sorted_insertion_depth_exact_in_1d` với mọi `n < 400` và năm cỡ lá.
- Planner chèn mẫu ngẫu nhiên nên rơi vào trường hợp thứ tự ngẫu nhiên; một nguồn điểm có thứ tự (ví dụ lưới) thì không."""


def neighbours_section(timing: list[dict]) -> str:
    rows, ratios = [], {}
    for r in timing:
        if r["structure"] != "kdtree":
            continue
        ratio = float(r["mean_neighbours"]) / float(r["log_n"])
        ratios.setdefault(r["d"], []).append(ratio)
        rows.append([r["d"], r["n"], r["radius_r"], r["log_n"], r["mean_neighbours"], f"{ratio:.3f}"])
    same = all(a["mean_neighbours"] == b["mean_neighbours"] for a in timing for b in timing
               if a["n"] == b["n"] and a["d"] == b["d"])
    spans = "; ".join(f"`d = {d}`: {min(v):.3f}–{max(v):.3f}" for d, v in sorted(ratios.items()))
    return f"""### 3.2 Mệnh đề 5: số láng giềng trong quả cầu RRT\\*

Nguồn: `tables/ablation_nn.csv` (dòng `kdtree`).

{md_table(["d", "n", "r", "log n", "số láng giềng trung bình", "tỷ số / log n"], rows)}

- Tỷ số trên `log n`: {spans}. Mệnh đề 5 cho kỳ vọng không quá `log n`, bằng khi quả cầu nằm trọn trong khối. Giá trị đo là trung bình của {A.N_QUERIES} truy vấn trên một tập điểm, nên dao động quanh kỳ vọng và có thể vượt 1 một chút. Tỷ số nhỏ đi rõ khi `d` tăng vì bán kính lớn hơn so với khối, nên nhiều quả cầu bị biên cắt hơn.
- `KDTree` và `BruteForceNN` cho cùng số láng giềng trung bình ở mọi cấu hình: {"có" if same else "KHÔNG"}."""


def faster_from(timing: list[dict], d: str, op: str) -> tuple[list[int], dict[int, bool], int | None]:
    """(measured n, n -> kd-tree faster, smallest n from which the kd-tree is always faster)."""
    ns = sorted({int(r["n"]) for r in timing if r["d"] == d})
    faster = {}
    for n in ns:
        g = {r["structure"]: float(r[op]) for r in timing if r["d"] == d and int(r["n"]) == n}
        faster[n] = g["kdtree"] < g["brute"]
    first = None
    for n in reversed(ns):
        if not faster[n]:
            break
        first = n
    return ns, faster, first


def crossover(timing: list[dict], d: str, op: str) -> str:
    ns, faster, first = faster_from(timing, d, op)
    if first is None:
        return f"duyệt toàn bộ nhanh hơn ở n = {ns[-1]} (lớn nhất đo)"
    if first == ns[0]:
        return f"kd-tree nhanh hơn ở mọi n đo (từ {ns[0]})"
    return f"kd-tree nhanh hơn từ n = {first} trở lên (chậm hơn ở n = {max(n for n in ns if n < first and not faster[n])})"


def write_tex(out: Path) -> None:
    """kdtree_macros.tex from the committed CSVs."""
    depth, timing = P.read("kdtree_depth.csv"), P.read("ablation_nn.csv")
    m = {"KdLeaf": depth[0]["leaf_size"], "KdRepeats": str(A.REPEATS)}
    n_max = max(int(r["n"]) for r in depth)
    for d, tag in (("2", "Two"), ("4", "Four")):
        for op, name in (("nearest_us", "Nearest"), ("radius_us", "Radius")):
            m[f"Kd{name}From{tag}"] = T.vn(faster_from(timing, d, op)[2])
        g = {r["order"]: r for r in depth if r["d"] == d and int(r["n"]) == n_max}
        m[f"KdDepthSorted{tag}"], m[f"KdDepthRandom{tag}"] = g["sorted_x1"]["depth"], g["random"]["depth"]
    excess = [int(r["depth"]) - float(r["log2_n_over_leaf"]) for r in depth if r["order"] == "random"]
    m["KdExcessMin"], m["KdExcessMax"] = T.vn(min(excess), ".1f"), T.vn(max(excess), ".1f")
    big = {r["structure"]: float(r["nearest_us"]) for r in timing if r["d"] == "2" and int(r["n"]) == max(A.NS)}
    m["KdNearestUs"], m["BruteNearestUs"] = T.vn(big["kdtree"], ".0f"), T.vn(big["brute"], ".0f")
    T.write_macros(out / "kdtree_macros.tex", m,
                   "scripts/build_kdtree_summary.py from reports/kdtree/tables/*.csv")


def timing_section(timing: list[dict]) -> str:
    rows = []
    for d in sorted({r["d"] for r in timing}, key=int):
        for n in sorted({r["n"] for r in timing if r["d"] == d}, key=int):
            g = {r["structure"]: r for r in timing if r["d"] == d and r["n"] == n}
            k, b = g["kdtree"], g["brute"]
            rows.append([d, n, k["nearest_us"], b["nearest_us"],
                         f"{float(b['nearest_us']) / float(k['nearest_us']):.2f}",
                         k["radius_us"], b["radius_us"],
                         f"{float(b['radius_us']) / float(k['radius_us']):.2f}"])
    lines = []
    for d in sorted({r["d"] for r in timing}, key=int):
        lines.append(f"- `d = {d}`: `nearest`: {crossover(timing, d, 'nearest_us')}; "
                     f"`radius`: {crossover(timing, d, 'radius_us')}.")
    ins = {s: [float(r["insert_us_per_point"]) for r in timing if r["structure"] == s]
           for s in ("kdtree", "brute")}
    return f"""### 3.3 Ablation A1: thời gian kd-tree và duyệt toàn bộ (phụ thuộc máy)

Nguồn: `tables/ablation_nn.csv`; hình `figures/ablation_nn.pdf`. Thời gian mỗi truy vấn, µs (trung vị của {A.REPEATS} lần đo). Cột "brute / kd" lớn hơn 1 nghĩa là kd-tree nhanh hơn.

{md_table(["d", "n", "nearest kd", "nearest brute", "brute / kd", "radius kd", "radius brute", "brute / kd"], rows)}

Điểm giao trong lưới đo:

{chr(10).join(lines)}

- Chèn: kd-tree {min(ins['kdtree']):.1f}–{max(ins['kdtree']):.1f} µs mỗi điểm, duyệt toàn bộ {min(ins['brute']):.1f}–{max(ins['brute']):.1f} µs (chỉ ghi vào mảng). Một planner chèn một đỉnh mỗi vòng lặp, nên chi phí chèn cộng vào mỗi vòng.
- Điểm giao dịch về phía `n` lớn khi `d` tăng, đúng chiều mà Nhận xét 2 giải thích (nhiều lá được duyệt hơn, mỗi lá là một lần gọi numpy). Đây là kết quả đo của ablation A1, không phải lỗi: ở cỡ cây mà một lần chạy đạt được, cấu trúc nhanh hơn có thể là duyệt toàn bộ."""


SECTION4 = """## 4. Bàn giao cho planner (RRT\\*, Informed RRT\\*)

```python
from sbp.ds.kdtree import BruteForceNN, KDTree

nn = KDTree(p.dim)                  # hoặc BruteForceNN(p.dim): cùng API, cùng kết quả
i = nn.insert(x)                    # chỉ số = thứ tự chèn (0, 1, 2, ...)
j, dist = nn.nearest(q)             # bước mở rộng
idx = nn.radius(q, r)               # chọn cha / nối lại; thứ tự không xác định
pairs = nn.k_nearest(q, k)          # [(i, dist), ...] tăng dần
nn.points                           # (n, d) chỉ đọc, theo thứ tự chèn
```

- Chèn mỗi đỉnh đúng một lần, cùng lúc thêm vào cây, thì chỉ số của `nn` trùng chỉ số đỉnh, không cần bảng ánh xạ.
- Để chạy ablation A1, cho planner một tham số chọn cấu trúc (ví dụ `nn="kdtree"` hoặc `"brute"`); hai lớp có cùng API, nên planner không cần biết lớp nào đang dùng.
- Hai lớp có thể trả về chỉ số khác nhau khi hai điểm cách `q` đúng bằng nhau (xác suất 0 với mẫu liên tục), nên cây của planner giống nhau hầu chắc chắn, không bảo đảm giống từng bit.
- Không có thao tác xóa. Nếu Informed RRT\\* tỉa các đỉnh nằm ngoài ellipse, cách đơn giản là dựng lại cấu trúc từ các đỉnh còn lại (chèn theo thứ tự ngẫu nhiên để giữ độ sâu nhỏ, mục 3.1).
- Truy vấn kiểm đầu vào (hữu hạn, đúng số chiều) và báo `ValueError`; `nearest` trên cấu trúc rỗng báo lỗi, `radius` trả về `[]`.
- Chạy lại: `python scripts/ablation_nn.py`, `python scripts/ablation_nn.py --depth`, rồi `python scripts/build_kdtree_summary.py`."""

SECTION5 = """## 5. Giới hạn

- **Độ sâu với thứ tự ngẫu nhiên chỉ được đo** (mục 3.1), không chứng minh cho đúng biến thể cây này (Mệnh đề 3(b)).
- **Thời gian phụ thuộc máy và phiên bản numpy**; mỗi cấu hình chỉ có một tập điểm và {repeats} lần đo, nên điểm giao ở mục 3.3 là chỉ dấu, không phải ước lượng có khoảng tin cậy. Cần đo lại trên máy chạy benchmark chính.
- **Điểm và truy vấn đều trong khối**, không theo phân bố của một planner thật (mẫu của Informed RRT\\* dồn vào ellipse; đỉnh của cây dày gần đường đi). Ablation A1 trong planner thật thuộc phần thí nghiệm chung.
- **Không đo `d = 3`** (chỉ 2 và 4, hai đầu của bài).
- **`k_nearest` không được đo thời gian**; chỉ được kiểm tính đúng (unit test so với duyệt toàn bộ)."""

REFS = """## 6. Tài liệu tham khảo

- J. L. Bentley. Multidimensional binary search trees used for associative searching. *Communications of the ACM* 18(9), 1975.
- L. Devroye. A note on the height of binary search trees. *Journal of the ACM* 33(3), 1986.
- J. H. Friedman, J. L. Bentley, R. A. Finkel. An algorithm for finding best matches in logarithmic expected time. *ACM Transactions on Mathematical Software* 3(3), 1977.
- S. Karaman, E. Frazzoli. Sampling-based algorithms for optimal motion planning. *International Journal of Robotics Research* 30(7), 2011."""


def main() -> None:
    depth, timing = P.read("kdtree_depth.csv"), P.read("ablation_nn.csv")
    write_tex(LATEX_DIR / "tables")
    head = P.header("Láng giềng gần: kd-tree và duyệt toàn bộ", "build_kdtree_summary.py",
                    "0, 3", "1–2 (lý thuyết, chứng minh)")
    sec3 = "## 3. Kiểm chứng số\n\n" + "\n\n".join(
        [depth_section(depth), neighbours_section(timing), timing_section(timing)])
    P.write([head, section0(depth, timing), P.theory(), sec3, SECTION4,
             SECTION5.format(repeats=A.REPEATS), REFS])


if __name__ == "__main__":
    main()

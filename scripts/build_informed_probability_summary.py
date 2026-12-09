"""Build reports/informed_probability/summary.md from reports/informed_probability/tables/*.csv.

Every number in the generated sections (0, 3) is read from a CSV written by
scripts/informed_probability.py or from that script's configuration constants. Sections 1–2
are copied verbatim from reports/informed_probability/theory.md.

Usage:
    python scripts/build_informed_probability_summary.py
"""

from __future__ import annotations

import math

from scipy import stats

import informed_probability as IP
from sbp.sampling.informed import COST_RTOL_BELOW, RTOL
from _summary import Part, md_table

P = Part("informed_probability", "`scripts/informed_probability.py`")


def _pct(v: float, digits: int = 3) -> str:
    return f"{100 * v:.{digits}g}%"


def _sci(v: float) -> str:
    return f"{v:.3e}"


def section0(rows: list[dict], draws: list[dict]) -> str:
    n = sorted({r["n"] for r in rows})
    return f"""## 0. Cấu hình

Nguồn: hằng số của `scripts/informed_probability.py`, cột cấu hình của `tables/informed_probability.csv` và `tables/sampler_draws.csv`; mã trong `src/sbp/sampling/informed.py`.

- Lưới: `d ∈ {{{", ".join(str(d) for d in IP.DIMS)}}}`, `c/c_min ∈ {{{", ".join(str(r) for r in IP.RATIOS)}}}`, ba thiết lập:
  - S1: `X` là hộp ôm sát `E(c)`;
  - S2: `X` là hộp ôm `E({max(IP.RATIOS)}·c_min)`, chứa mọi `E(c)`;
  - S3: `X = [0, 100]^d`, start `5·1`, goal `95·1`.

  S1, S2 dùng `c_min = 1`, tiêu điểm trên trục `x₁`.
- Mỗi ô `n = {", ".join(n)}` điểm đều trong `X`, luồng ngẫu nhiên `(SEED, thiết lập, d, 1000·c/c_min)`. Phép thử là `f(x) ≤ c`, không dung sai; không dùng `InformedSampler.sample`.
- Tiêu chí:
  - S1, S2: kiểm định nhị thức chính xác hai phía, H0: `p = p_Eq3`, Bonferroni cho {len(IP.DIMS) * len(IP.RATIOS)} ô với mức họ `{IP.ALPHA_FAMILY}`, tức `α = {rows[0]["alpha_cell"]}` mỗi ô;
  - S3: kiểm định một phía `p_mc > p_Eq3`, tự động đạt khi `p_Eq3 ≥ 1`.

  Mỗi thiết lập là một họ kiểm định; tính cả ba thiết lập, xác suất báo động giả không quá `{3 * IP.ALPHA_FAMILY:.4g}`.
{sensitivity(rows)}

  Khoảng tin cậy Clopper–Pearson 95%.
- Số lần rút (mục 3.4): `d ∈ {{{", ".join(str(d) for d in IP.DRAW_DIMS)}}}`, `c/c_min ∈ {{{", ".join(str(r) for r in IP.DRAW_RATIOS)}}}`, miền S3; mỗi dòng {draws[0]["k"]} mẫu được nhận. `λ(E ∩ X)/λ(X)` bằng đúng `λ(E)/λ(X)` khi `E ⊂ X`, ngược lại ước lượng bằng {IP.DRAW_VOL_N} điểm; ngưỡng lệch {IP.DRAW_TOLERANCE:.0%}.
- Bảng tất định: chạy lại cho cùng file từng byte (cùng phiên bản numpy)."""


def sensitivity(rows: list[dict]) -> str:
    """Relative deviations each two-sided cell detects with probability ~1/2, from exact binomial
    critical values: the hit count is near its mean n p (1 + delta), so a mean on a critical value
    k_hi (k_lo) gives power ~1/2 on that side. k_lo = 0 means no decrease is detectable."""
    cells = []
    for r in rows:
        if r["setting"] not in ("S1", "S2"):
            continue
        n, p, a = int(r["n"]), float(r["p_eq3"]), float(r["alpha_cell"])
        m = n * p
        k_lo, k_hi = float(stats.binom.ppf(a / 2, n, p)), float(stats.binom.isf(a / 2, n, p))
        cells.append(((k_hi - m) / m, (m - k_lo) / m if k_lo > 0 else None, r))
    name = lambda r: f"{r['setting']}, `d = {r['d']}`, `c/c_min = {r['ratio']}`"
    best = min(cells, key=lambda t: t[0])
    worst = max(cells, key=lambda t: t[0])
    k = sum(dm is not None and max(dp, dm) <= 0.005 for dp, dm, _ in cells)
    no_dec = [r for _, dm, r in cells if dm is None]
    no_dec_txt = "; ".join(name(r) for r in no_dec) or "không có"
    return (f"- Độ nhạy (giá trị tới hạn chính xác `k_lo`, `k_hi` của phân phối nhị thức ở mức `α` mỗi ô): một ô phát hiện "
            f"sai lệch tương đối tăng `δ+ = (k_hi − np)/np` hoặc giảm `δ− = (np − k_lo)/np` với xác suất khoảng 1/2. "
            f"`δ+` đi từ {_pct(best[0], 2)} ({name(best[2])}) tới {worst[0] * 100:.0f}% ({name(worst[2])}); "
            f"{k}/{len(cells)} ô S1, S2 phát hiện được sai lệch 0.5% theo cả hai chiều. Ô có `k_lo = 0`, không phát hiện được "
            f"sai lệch giảm nào: {no_dec_txt}. Một công thức sai cùng tỷ lệ ở mọi ô bị cả họ phát hiện khi ô nhạy nhất "
            f"phát hiện được, nên độ nhạy của họ là `δ` nhỏ nhất.")


def _cells(rows: list[dict], setting: str) -> list[dict]:
    return [r for r in rows if r["setting"] == setting]


def table3(rows: list[dict]) -> str:
    s1 = _cells(rows, "S1")
    body = []
    for d in IP.DIMS:
        g = {r["ratio"]: r for r in s1 if int(r["d"]) == d}
        rs = [g[str(x)] for x in IP.RATIOS]
        body.append([d, _pct(float(rs[0]["p_eq3"]), 4)]
                    + [f"{_pct(float(r['p_mc']), 4)} [{_pct(float(r['ci_lo']), 4)}, {_pct(float(r['ci_hi']), 4)}]"
                       for r in rs]
                    + [f"{min(float(r['pvalue']) for r in rs):.3g}"])
    n_pass = sum(r["passed"] == "True" for r in s1)
    d6 = next(r for r in s1 if r["d"] == "6")
    max_rel = max(abs(float(r["rel_err"])) for r in s1)
    in_ci = sum(float(r["ci_lo"]) <= float(r["p_eq3"]) <= float(r["ci_hi"]) for r in s1)
    return f"""### 3.1 Bảng 3: hộp ôm sát (S1), Hệ quả 1

{md_table(["d", "ζ_d/2^d (Eq. 3)"] + [f"Monte Carlo, c/c_min = {x} [CI 95%]" for x in IP.RATIOS] + ["p-value nhỏ nhất"], body)}

- {n_pass}/{len(s1)} ô qua kiểm định. Sai số tương đối lớn nhất {_pct(max_rel, 3)}. Khoảng tin cậy 95% chứa giá trị lý thuyết ở {in_ci}/{len(s1)} ô (kỳ vọng khoảng 95% số ô).
- Ba cột cho cùng một giá trị: xác suất trong hộp ôm sát không phụ thuộc `c` (Hệ quả 1).
- **So với paper:** ở `d = 6`, `ζ_6/2^6 = {_pct(float(d6["p_eq3"]), 4)}`, khớp nhận xét của Gammell et al. (2014) rằng lấy mẫu loại bỏ trong hộp ôm sát chỉ đạt khoảng 8% ở `d = 6`. Monte Carlo cho {_pct(float(d6["p_mc"]), 4)} ở `c/c_min = {d6["ratio"]}`."""


def s2_section(rows: list[dict]) -> str:
    s2 = _cells(rows, "S2")
    body = []
    for d in IP.DIMS:
        g = {r["ratio"]: r for r in s2 if int(r["d"]) == d}
        body.append([d] + [f"{_sci(float(g[str(x)]['p_eq3']))} / {_sci(float(g[str(x)]['p_mc']))}"
                           for x in IP.RATIOS])
    low = [r for r in s2 if float(r["expected_hits"]) < IP.LOW_HITS]
    n_pass = sum(r["passed"] == "True" for r in s2)
    spread = max(float(next(r for r in s2 if r["d"] == str(d) and r["ratio"] == str(max(IP.RATIOS)))["p_eq3"])
                 / float(next(r for r in s2 if r["d"] == str(d) and r["ratio"] == str(min(IP.RATIOS)))["p_eq3"])
                 for d in IP.DIMS)
    low_txt = "; ".join(f"`d = {r['d']}`, `c/c_min = {r['ratio']}` ({float(r['expected_hits']):.1f} lần trúng kỳ vọng, "
                        f"{r['hits']} lần trúng)" for r in low)
    return f"""### 3.2 Hình 5a: `X` cố định chứa `E(c)` (S2), Hệ quả 2

Mỗi ô ghi `p_Eq3 / p_mc`.

{md_table(["d"] + [f"c/c_min = {x}" for x in IP.RATIOS], body)}

- {n_pass}/{len(s2)} ô qua kiểm định; p-value nhỏ nhất {min(float(r["pvalue"]) for r in s2):.3g} (ngưỡng mỗi ô {s2[0]["alpha_cell"]}).
- Với cùng `X`, tỷ số `P(c = {max(IP.RATIOS)}·c_min)/P(c = {min(IP.RATIOS)}·c_min)` lên tới {spread:.3g} (ở `d = {max(IP.DIMS)}`). `P` giảm theo `(c − c_min)^((d−1)/2)`.
- Ô có dưới {IP.LOW_HITS} lần trúng kỳ vọng (marker rỗng trên hình): {low_txt or "không có"}. Kiểm định chính xác vẫn hợp lệ, nhưng chỉ phát hiện được sai lệch lớn ở các ô này.

![Hình 5](figures/fig5_informed_probability.png)"""


def s3_section(rows: list[dict]) -> str:
    s3 = _cells(rows, "S3")
    body = [[r["d"], r["ratio"], f"{float(r['p_eq3']):.4g}", _pct(float(r["p_mc"]), 4),
             "có" if r["e_inside_x"] == "True" else "không", "đạt" if r["passed"] == "True" else "VI PHẠM"]
            for r in s3]
    above = [r for r in s3 if float(r["p_eq3"]) > 1]
    outside = [r for r in s3 if r["e_inside_x"] == "False"]
    inside = [r for r in s3 if r["e_inside_x"] == "True"]
    inside_txt = "".join(f" Ở ô `d = {r['d']}`, `c/c_min = {r['ratio']}`, `E(c) ⊂ X` nên Eq. 3 là đẳng thức; sai số tương đối "
                         f"{_pct(float(r['rel_err']), 3)}." for r in inside)
    viol = [r for r in s3 if r["passed"] != "True"]
    r_above = min(float(r["ratio"]) for r in above) if above else None
    exact = above and {id(r) for r in above} == {id(r) for r in s3 if float(r["ratio"]) >= r_above}
    above_txt = (f"đúng các ô có `c/c_min ≥ {r_above}`" if exact
                 else "các ô: " + ", ".join(f"(d = {r['d']}, {r['ratio']})" for r in above))
    return f"""### 3.3 Hình 5b: miền thật `[0, 100]^d` (S3), Hệ quả 3

{md_table(["d", "c/c_min", "Eq. 3", "Monte Carlo", "E(c) ⊂ X", "Kiểm định"], body)}

- `E(c)` tràn khỏi bản đồ ở {len(outside)}/{len(s3)} ô, nên Eq. 3 chỉ là cận trên.{inside_txt} Cận lớn hơn 1 ở {len(above)}/{len(s3)} ô ({above_txt}).
- Monte Carlo vượt cận một cách có ý nghĩa ở {len(viol)}/{len(s3)} ô.
- Khi start và goal nằm gần góc bản đồ và `c_best` còn xa `c_min`, tập informed chiếm phần lớn bản đồ; lợi ích của lấy mẫu informed chỉ xuất hiện khi `c_best` tiến gần `c_min` (giả thuyết H3 của thí nghiệm chính)."""


def draws_section(draws: list[dict]) -> str:
    body = [[r["d"], r["ratio"], r["mode"], f"{float(r['vol_ratio_E_X']):.3g}", f"{float(r['p_in_E']):.3g}",
             f"{float(r['draws_measured']):.3f}", f"{float(r['draws_predicted']):.3f}", f"{float(r['rel_dev']):+.3f}"]
            for r in draws]
    worst = max(abs(float(r["rel_dev"])) for r in draws)
    exact = len({(r["d"], r["ratio"]) for r in draws if r["p_in_E"] == r["vol_ratio_E_X"]})
    configs = len({(r["d"], r["ratio"]) for r in draws})
    return f"""### 3.4 Số lần rút mỗi mẫu được nhận (Mệnh đề 5)

{md_table(["d", "c/c_min", "chế độ", "λ(E)/λ(X)", "λ(E∩X)/λ(X)", "đo", "dự đoán", "lệch"], body)}

Độ lệch lớn nhất giữa số lần rút đo được và công thức `λ(E)/λ(E∩X)` (direct), `λ(X)/λ(E∩X)` (rejection) là {_pct(worst, 2)}. Ở {exact}/{configs} cấu hình `E ⊂ X`, nên `λ(E∩X)/λ(X)` là giá trị đúng và `direct` cần đúng 1 lần rút; các cấu hình khác dùng ước lượng Monte Carlo. Theo định nghĩa, `auto` dùng `direct` khi `λ(E)/λ(X) < 1` và `rejection` khi ngược lại, nên dự đoán của nó là dự đoán của chế độ được chọn; bảng chỉ kiểm số lần rút đo được khớp dự đoán đó."""


SECTION4 = f"""## 4. Bàn giao cho Informed RRT\\* (TA2) và ablation lấy mẫu (TA4)

- **Cách dùng:** `InformedSampler(problem.start, problem.goal, problem.lo, problem.hi)` dựng một lần cho mỗi bài toán. Mỗi vòng lặp gọi `sample(rng, c_best, mode)` với rng của planner.
- **Trước lời giải đầu** (`c_best = ∞`) và ở chế độ `uniform`, `InformedRRTStar._sample` nên gọi `super()._sample()`. Cây khi đó giống hệt RRT\\* cùng seed, kể cả khi RRT\\* có goal bias hoặc rút mẫu đều theo cách khác.
- **`n_samples`** đếm số lần gọi `_sample()`, kể cả trước lời giải đầu. Tổng số lần rút bên trong (`sampler.draws`) ghi vào `extra["sampler_draws"]`; vì trước lời giải đầu `_sample()` gọi `super()._sample()` mà không qua sampler, bộ đếm này chỉ tính các lần rút sau lời giải đầu. Ablation cần so số lần rút trên số mẫu **sau** lời giải đầu, hoặc ghi cả hai bộ đếm.
- **Ba chế độ** `direct`, `rejection`, `auto` cho cùng phân bố trên `E ∩ X` (Mệnh đề 3), nên ablation A3 so được thuần túy chi phí lấy mẫu; `uniform` (= RRT\\*) là đối chứng, lấy mẫu trên cả `X`.
- **Đầu vào:** chi phí nhỏ hơn `c_min` quá dải làm tròn (tương đối `{COST_RTOL_BELOW:g}`, bằng nửa dung sai `{RTOL:g}` của phép kiểm thành viên), kể cả `−∞`, và start/goal ngoài bản đồ đều báo `ValueError`; chế độ `uniform` bỏ qua chi phí."""

SECTION5 = """## 5. Giới hạn

- Eq. 3 và mọi bảng ở đây dùng tập informed theo độ dài Euclid. Tập này không biết vật cản, nên trên bản đồ buộc đi vòng, nơi `c* ≫ c_min`, nó gần như toàn bản đồ (mục 3.3).
- Monte Carlo ở S2 với `d = 8`, `c/c_min = 1.05` chỉ có vài lần trúng. Kiểm định ở ô đó hợp lệ nhưng có độ nhạy thấp.
- Số lần rút đo trên miền `[0, 100]^d` không vật cản. Trong planner, chi phí lấy mẫu còn phải so với chi phí collision check mỗi vòng lặp (TA6)."""

REFS = """## 6. Tài liệu tham khảo

- J. D. Gammell, S. S. Srinivasa, T. D. Barfoot. *Informed RRT\\*: Optimal sampling-based path planning focused via direct sampling of an admissible ellipsoidal heuristic.* IROS 2014 (arXiv:1404.2334): Eq. 3, Alg. 2, nhận xét về hộp ôm sát.
- S. Karaman, E. Frazzoli. *Sampling-based algorithms for optimal motion planning.* IJRR 2011 (arXiv:1105.1186).
- OMPL, `ompl::base::PathLengthDirectInfSampler` (quy tắc chọn giữa lấy mẫu trong ellipsoid và trong bản đồ)."""


def main() -> None:
    rows, draws = P.read("informed_probability.csv"), P.read("sampler_draws.csv")
    head = P.header("Xác suất rơi vào tập informed theo số chiều", "build_informed_probability_summary.py",
                    "0, 3", "1–2 (lý thuyết, chứng minh)")
    sec3 = "## 3. Kiểm chứng số\n\n" + "\n\n".join(
        [table3(rows), s2_section(rows), s3_section(rows), draws_section(draws)])
    P.write([head, section0(rows, draws), P.theory(), sec3, SECTION4, SECTION5, REFS])


if __name__ == "__main__":
    main()

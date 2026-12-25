# Xác suất rơi vào tập informed theo số chiều — 2026-12-25, commit 0504a15

> Mọi con số ở mục 0, 3 được sinh bởi `scripts/build_informed_probability_summary.py` từ `reports/informed_probability/tables/*.csv` (do `scripts/informed_probability.py` tạo ra). Mục 1–2 (lý thuyết, chứng minh) viết tay ở `reports/informed_probability/theory.md`.

## 0. Cấu hình

Nguồn: hằng số của `scripts/informed_probability.py`, cột cấu hình của `tables/informed_probability.csv` và `tables/sampler_draws.csv`; mã trong `src/sbp/sampling/informed.py`.

- Lưới: `d ∈ {2, 3, 4, 5, 6, 7, 8}`, `c/c_min ∈ {1.05, 1.2, 1.5}`, ba thiết lập:
  - S1: `X` là hộp ôm sát `E(c)`;
  - S2: `X` là hộp ôm `E(1.5·c_min)`, chứa mọi `E(c)`;
  - S3: `X = [0, 100]^d`, start `5·1`, goal `95·1`.

  S1, S2 dùng `c_min = 1`, tiêu điểm trên trục `x₁`.
- Mỗi ô `n = 1000000` điểm đều trong `X`, luồng ngẫu nhiên `(SEED, thiết lập, d, 1000·c/c_min)`. Phép thử là `f(x) ≤ c`, không dung sai; không dùng `InformedSampler.sample`.
- Tiêu chí:
  - S1, S2: kiểm định nhị thức chính xác hai phía, H0: `p = p_Eq3`, Bonferroni cho 21 ô với mức họ `0.0013`, tức `α = 6.19047619e-05` mỗi ô;
  - S3: kiểm định một phía `p_mc > p_Eq3`, tự động đạt khi `p_Eq3 ≥ 1`.

  Mỗi thiết lập là một họ kiểm định; tính cả ba thiết lập, xác suất báo động giả không quá `0.0039`.
- Độ nhạy (biên vùng bác bỏ của chính phép kiểm ở mức `α` mỗi ô: `k_hi` là số lần trúng nhỏ nhất bị bác bỏ phía trên `np`, `k_lo` là số lớn nhất bị bác bỏ phía dưới): một ô phát hiện sai lệch tương đối tăng `δ+ = (k_hi − np)/np` hoặc giảm `δ− = (np − k_lo)/np` với xác suất ít nhất 1/2 (khi trung bình là số nguyên `k_hi` hoặc `k_lo`, trung vị của phân phối nhị thức bằng đúng số đó; tính chính xác, xác suất ở 83 cặp (ô, chiều) đi từ 0.500 tới 0.736). `δ+` đi từ 0.21% (S1, `d = 2`, `c/c_min = 1.05`; S1, `d = 2`, `c/c_min = 1.2`; S1, `d = 2`, `c/c_min = 1.5`; S2, `d = 2`, `c/c_min = 1.5`) tới 471% (S2, `d = 8`, `c/c_min = 1.05`); `δ−` đi từ 0.21% (S1, `d = 2`, `c/c_min = 1.05`; S1, `d = 2`, `c/c_min = 1.2`; S1, `d = 2`, `c/c_min = 1.5`; S2, `d = 2`, `c/c_min = 1.5`) tới 93% (S2, `d = 7`, `c/c_min = 1.05`); 8/42 ô S1, S2 phát hiện được sai lệch 0.5% theo cả hai chiều. Ô không phát hiện được sai lệch giảm nào (không số lần trúng nào dưới `np` bị bác bỏ, kể cả 0): S2, `d = 8`, `c/c_min = 1.05`. Cả họ bác bỏ khi một ô bác bỏ, nên với một công thức sai cùng tỷ lệ ở mọi ô, xác suất họ phát hiện không kém ô nhạy nhất: ít nhất 1/2 từ `δ+` nhỏ nhất (sai lệch tăng) và từ `δ−` nhỏ nhất (sai lệch giảm).

  Khoảng tin cậy Clopper–Pearson 95%.
- Số lần rút (mục 3.4): `d ∈ {2, 3, 4}`, `c/c_min ∈ {1.02, 1.2, 1.6}`, miền S3; mỗi dòng 4000 mẫu được nhận. `λ(E ∩ X)/λ(X)` bằng đúng `λ(E)/λ(X)` khi `E ⊂ X`, ngược lại ước lượng bằng 1000000 điểm; ngưỡng lệch 10%.
- Bảng tất định: chạy lại cho cùng file từng byte (cùng phiên bản numpy).

## 1. Tập informed và bài toán lấy mẫu (→ báo cáo: phân tích thuật toán)

> Phần 1–2 viết tay (`reports/informed_probability/theory.md`), chỉ chứa toán; không có con số thực nghiệm. Kết quả đo ở mục 3 (sinh từ `reports/informed_probability/tables/*.csv`).

**Ký hiệu.**
- Bản đồ `X = [lo, hi] ⊂ ℝ^d` với độ đo Lebesgue `λ`; start `s`, goal `g`, `c_min = ‖g − s‖ > 0`.
- Chi phí của một đường là độ dài Euclid của nó.
- Với `x ∈ ℝ^d` đặt `f(x) = ‖x − s‖ + ‖x − g‖`, và với `c ≥ c_min`

```
E(c) = { x ∈ ℝ^d : f(x) ≤ c }.
```

`E(c)` là ellipsoid tròn xoay (prolate hyperspheroid):
- tiêu điểm `s, g`, tâm `m = (s + g)/2`;
- bán trục dọc `a = c/2` theo hướng `a₁ = (g − s)/c_min`;
- `d − 1` bán trục ngang `b = √(c² − c_min²)/2`, nên `b² = a² − (c_min/2)²`.

Thể tích của nó là `λ(E(c)) = ζ_d·a·b^(d−1)`, với `ζ_d = π^(d/2)/Γ(d/2 + 1)` là thể tích quả cầu đơn vị.

Informed RRT\* [Gammell et al. 2014] chạy như RRT\* cho tới lời giải đầu. Sau đó, khi chi phí tốt nhất hiện tại là `c_best`, nó chỉ lấy mẫu trong `E(c_best) ∩ X`. Bộ lấy mẫu `InformedSampler` (`src/sbp/sampling/informed.py`) có bốn chế độ:
- `direct`: lấy mẫu trong ellipsoid, lấy lại khi ra ngoài `X`;
- `rejection`: lấy mẫu đều trong `X`, lấy lại khi ra ngoài `E`;
- `uniform`: bỏ qua `c_best`;
- `auto`: chọn `direct` khi `λ(E) < λ(X)`, ngược lại `rejection`.

Phần 2 chứng minh vì sao lấy mẫu như vậy không bỏ sót lời giải tốt hơn (Mệnh đề 1–2), các cách lấy mẫu cho cùng phân bố đều (Mệnh đề 3), xác suất một mẫu đều rơi vào tập informed theo `d` (Mệnh đề 4, Eq. 3 của paper), và chi phí của từng chế độ (Mệnh đề 5).

## 2. Tính đúng, xác suất và chi phí

**Mệnh đề 1 (tập informed chứa mọi trạng thái cải thiện được).** Cho `σ : [0, 1] → ℝ^d` là một đường liên tục, khả trường, từ `s` tới `g`, có độ dài `L(σ)`. Khi đó mọi điểm `x` trên `σ` thỏa `f(x) ≤ L(σ)`. Hệ quả: nếu `x ∉ E(c_best)` thì không đường nào đi qua `x` có chi phí `≤ c_best`. Vì vậy bỏ các mẫu ngoài `E(c_best)` không làm mất lời giải nào tốt hơn lời giải hiện tại.

*Chứng minh.* Lấy `τ` với `σ(τ) = x`. Độ dài là cộng tính và mỗi đoạn đường dài ít nhất bằng dây cung nối hai đầu của nó, nên `L(σ) = L(σ|[0,τ]) + L(σ|[τ,1]) ≥ ‖x − s‖ + ‖g − x‖ = f(x)`. Nếu `f(x) > c_best` thì mọi đường qua `x` có `L(σ) ≥ f(x) > c_best`. ∎

Lập luận chỉ dùng bất đẳng thức tam giác. Nó đúng với mọi chuẩn và tổng quát cho mọi heuristic chấp nhận được `f̂(x) ≤ f*(x)` [Gammell et al. 2014, mục III].
*Kiểm chứng:* `test_informed_set_contains_improving_paths` (đường gấp khúc ngẫu nhiên, `d = 2..8`, kiểm cả đỉnh lẫn điểm trên cạnh, không dung sai).

**Mệnh đề 2 (tập informed chặt khi không dùng thông tin vật cản).** Với mọi `x` có `f(x) ≤ c`, đường hai đoạn `s → x → g` có độ dài đúng bằng `f(x) ≤ c`. Do đó, trong bài toán không vật cản với `X` lồi chứa `s, g, x`, điểm `x` nằm trên một lời giải chi phí `≤ c`. Mọi tập con thật sự của `E(c)` được định nghĩa mà không dùng thông tin vật cản đều bỏ sót một trạng thái cải thiện được ở một bài toán nào đó.

*Chứng minh.* Độ dài đường gấp khúc `s, x, g` là `‖x − s‖ + ‖g − x‖ = f(x)`. Trong `X` lồi không vật cản, hai đoạn thẳng nằm trong `X`, nên đường là khả thi. ∎

*Kiểm chứng:* `test_informed_set_is_tight`.

**Mệnh đề 3 (lấy mẫu trực tiếp cho phân bố đều trên `E(c) ∩ X`).**

(i) Nếu `G ~ N(0, I_d)` và `U ~ U(0, 1)` độc lập thì `z = U^(1/d)·G/‖G‖` có phân bố đều trên quả cầu đơn vị `B`.

(ii) Với `b > 0`, ánh xạ `T(z) = C·L·z + m`, với `L = diag(a, b, …, b)` và `C ∈ SO(d)` thỏa `C e₁ = a₁`, là song ánh từ `B` lên `E(c)`. Do đó `T(z)` có phân bố đều trên `E(c)`.

(iii) Lấy mẫu đều trên `E(c)` rồi giữ mẫu khi nằm trong `X` (chế độ `direct`), và lấy mẫu đều trên `X` rồi giữ mẫu khi nằm trong `E(c)` (chế độ `rejection`), đều cho phân bố đều trên `E(c) ∩ X`.

*Chứng minh.*

(i) Phân bố của `G` bất biến qua phép quay, nên `G/‖G‖` đều trên mặt cầu và độc lập với `U`. Bán kính `R = U^(1/d)` có `P(R ≤ r) = r^d = λ(rB)/λ(B)`. Trong tọa độ cực, mật độ của `z` vì thế là hằng số `1/λ(B)` trên `B`.

(ii) Đặt `y = Cᵀ(x − m)`. Trong hệ tọa độ này các tiêu điểm là `±(c_min/2)e₁`, và `E(c)` là tập `y₁²/a² + (y₂² + … + y_d²)/b² ≤ 1`. Đây là phương trình chuẩn của ellipsoid tròn xoay có `b² = a² − (c_min/2)²`. Vậy `E(c) = m + C·L·B`. `T` là ánh xạ affine có Jacobian hằng `|det(C L)| = a·b^(d−1)`, nên mật độ của `T(z)` là `1/(λ(B)·a·b^(d−1)) = 1/λ(E(c))` trên `E(c)`.

(iii) Phân bố đều trên một tập `A` có độ đo dương, khi điều kiện hóa theo biến cố `x ∈ A'`, là phân bố đều trên `A ∩ A'`, miễn `λ(A ∩ A') > 0`. Áp dụng với `(A, A') = (E, X)` và `(X, E)`. ∎

Phép quay `C` dựng theo Alg. 2 của paper: SVD `a₁ e₁ᵀ = U Σ Vᵀ`, rồi `C = U·diag(1, …, 1, det U·det V)·Vᵀ`. Thừa số cuối đảm bảo `det C = +1`.
*Kiểm chứng:* `test_unit_ball_*`, `test_rotation_is_so_d`, `test_direct_matches_bbox_rejection`, `test_direct_equals_rejection_on_E_cap_X`, `test_volume_formula`.

**Mệnh đề 4 (xác suất một mẫu đều rơi vào tập informed, Eq. 3).** Nếu `x` đều trên `X` thì

```
P(x ∈ E(c)) = λ(E(c) ∩ X) / λ(X)  ≤  λ(E(c)) / λ(X)  =  c·(c² − c_min²)^((d−1)/2)·ζ_d / (2^d·λ(X)),
```

với đẳng thức khi và chỉ khi `λ(E(c) \ X) = 0`.

*Chứng minh.* Đẳng thức đầu là định nghĩa của phân bố đều. Bất đẳng thức là tính đơn điệu của `λ`, và là đẳng thức khi và chỉ khi `λ(E \ X) = 0`. Đẳng thức cuối dùng `a·b^(d−1) = (c/2)·((c² − c_min²)^(1/2)/2)^(d−1) = c·(c² − c_min²)^((d−1)/2)/2^d`. ∎

*Hệ quả 1 (hộp ôm sát, Remark của paper).* Nếu `X` là hộp ôm sát `E(c)`, có cạnh `2a` theo `a₁` và `2b` theo các hướng ngang, thì `λ(X) = 2^d·a·b^(d−1)` và `P = ζ_d/2^d`, không phụ thuộc `c`. Giá trị này giảm nhanh hơn mọi hàm mũ theo `d`, vì `ζ_d/2^d = (π/4)^(d/2)/Γ(d/2 + 1)`. Ngay cả khi tập informed được bao sát nhất, lấy mẫu loại bỏ trong hộp bao vẫn kém hiệu quả ở chiều cao. Đây là lý do của lấy mẫu trực tiếp.

*Hệ quả 2 (`X` cố định chứa `E(c)`).* Khi `X` cố định, `P ∝ c·(c² − c_min²)^((d−1)/2)`, nên `P → 0` theo bậc `(c − c_min)^((d−1)/2)` khi `c → c_min`. Chiều càng cao thì `P` giảm càng nhanh khi lời giải tiến gần `c_min`.

*Hệ quả 3 (`E(c)` tràn khỏi bản đồ).* Khi `λ(E \ X) > 0`, Eq. 3 chỉ là cận trên và có thể lớn hơn 1. Khi đó nó không còn mô tả xác suất. Trên bản đồ buộc đi vòng, `c_best` lớn so với `c_min`, `E(c_best)` phủ phần lớn `X`, và lấy mẫu informed gần như không khác lấy mẫu đều.

*Nhận xét (kiểm `E(c) ⊂ X`).* Với `X = [lo, hi]` là hộp, `E ⊂ X` khi và chỉ khi hộp bao song song trục của `E` nằm trong `X`. Viết `E = {m + C·L·u : ‖u‖ ≤ 1}`, `L = diag(a, b, …, b)`. Khi đó `max_{x∈E} (x − m)_i = max_{‖u‖≤1} ⟨L·Cᵀe_i, u⟩ = ‖L·Cᵀe_i‖` (Cauchy–Schwarz, đạt tại `u = L·Cᵀe_i/‖L·Cᵀe_i‖`), nên nửa bề rộng theo trục `i` là `√(Σ_j C_ij²·r_j²)` với `r = (a, b, …, b)`. Cận `Σ_j |C_ij|·r_j` (bất đẳng thức tam giác) chỉ đúng bằng giá trị này khi mỗi hàng của `C` có một phần tử khác 0, tức trục của `E` song song trục tọa độ (S1, S2), hoặc khi `b = 0`. Ở S3, tiêu điểm nằm trên đường chéo, nên cận đó có thể báo "tràn" cho một `E` thật ra nằm gọn trong `X`.

*Kiểm chứng:* `tables/informed_probability.csv` (mục 3.1–3.3), Hình 5.

**Mệnh đề 5 (kỳ vọng số lần rút của từng chế độ).** Mỗi lần rút là một phép thử độc lập, thành công với xác suất `q`. Số lần rút tới mẫu được nhận đầu tiên có phân phối hình học với kỳ vọng `1/q`:

```
direct:     q = λ(E ∩ X)/λ(E)   →  E[N] = λ(E)/λ(E ∩ X)
rejection:  q = λ(E ∩ X)/λ(X)   →  E[N] = λ(X)/λ(E ∩ X)
auto:       E[N] = min(λ(E), λ(X)) / λ(E ∩ X).
```

*Chứng minh.* Các lần rút độc lập cùng phân bố. Xác suất thành công của `direct` là xác suất một điểm đều trên `E` nằm trong `X`, của `rejection` là xác suất một điểm đều trên `X` nằm trong `E`. Kỳ vọng của phân phối hình học là `1/q`. Hai kỳ vọng có cùng mẫu số, nên `direct` cần ít lần rút hơn khi và chỉ khi `λ(E) < λ(X)`. Đó là quy tắc của `auto`, và cũng là quy tắc của `PathLengthDirectInfSampler` trong OMPL. ∎

Mệnh đề 5 so **số lần rút**. Thời gian một lần rút của hai chế độ khác nhau và phụ thuộc cách cài đặt, nên `auto` tối ưu theo số lần rút, chưa chắc theo thời gian.

**Độ phức tạp:**
- dựng `C` (một SVD `d × d`) tốn `O(d³)`, một lần cho mỗi bài toán;
- mỗi lần rút tốn `O(d²)` cho `direct` (nhân ma trận–vector) và `O(d)` cho `rejection`;
- chi phí lấy mẫu kỳ vọng mỗi vòng lặp của planner là `O(d²·E[N])`.

Sau lời giải đầu, `direct` có `E[N] = 1` khi `E ⊂ X`. Còn `rejection` có `E[N] = λ(X)/λ(E)`, tăng không bị chặn khi `c_best → c_min` (Hệ quả 2).
*Kiểm chứng:* `tables/sampler_draws.csv` (mục 3.4), `test_expected_draws`.

**Nhận xét (làm tròn khi `c_best → c_min`).**
- **Chi phí dưới `c_min`:** chi phí tính bằng số thực dấu phẩy động của một đường gồm các đoạn thẳng hàng có thể nhỏ hơn `c_min` vài ulp. Khi đó `c² − c_min² < 0` và `√` cho NaN. Vì vậy, trong dải làm tròn `[c_min·(1 − ε), c_min]` với `ε = 5·10⁻¹³`, bán trục ngang được chặn: `b = √max(c² − c_min², 0)/2`. `ε` bằng nửa dung sai `10⁻¹²` của phép kiểm thành viên (mục dưới): với `c ≥ c_min·(1 − ε)` thì `c·(1 + 10⁻¹²) ≥ c_min·(1 + ε − ε·10⁻¹²)`, lớn hơn hẳn `f(x)` của một điểm trên đoạn suy biến (vượt `c_min` vài ulp), nên mẫu `direct` trong dải luôn qua phép kiểm. Chi phí thấp hơn dải đó không thể là chi phí của một đường thật (Hệ quả 1 của `core_env`: `c_best ≥ c* ≥ c_min`), nên là lỗi ghi sổ; sampler báo lỗi thay vì lấy mẫu trên một tập sai.
- **Mẫu trên đoạn suy biến:** với `b = 0` hoặc rất nhỏ, mẫu nằm trên (hoặc sát) đoạn `s–g`, nơi `f(x) = c_min` về mặt toán. Nhưng `f` tính bằng số thực có thể vượt `c` khoảng hai ulp. Phép kiểm thành viên vì thế dùng `f(x) ≤ c·(1 + 10⁻¹²)`, một dung sai nhỏ hơn mọi sai khác có nghĩa về chi phí.
- **Rejection khi `c = c_min`:** `λ(E) = 0`, nên `q = 0` (hoặc cực nhỏ với dung sai) và `E[N] = ∞`. Chế độ `rejection` vì thế dừng và báo lỗi sau một số lần rút giới hạn, thay vì lặp vô hạn hoặc lặng lẽ đổi sang chế độ khác.
- **Trong các instance của dự án:** `c_best ≥ c* ≥ c_min` (`reports/core_env/theory.md`, Hệ quả 1). Trường hợp `c_best ≈ c_min` chỉ xảy ra khi đoạn `s–g` gần như tự do. Các lớp môi trường được dựng để đoạn này bị vật cản chặn, nên các xử lý trên chỉ là phòng ngừa.

## 3. Kiểm chứng số

### 3.1 Hộp ôm sát (S1), Hệ quả 1

| d | ζ_d/2^d (Eq. 3) | Monte Carlo, c/c_min = 1.05 [CI 95%] | Monte Carlo, c/c_min = 1.2 [CI 95%] | Monte Carlo, c/c_min = 1.5 [CI 95%] | p-value nhỏ nhất |
|---|---|---|---|---|---|
| 2 | 78.54% | 78.55% [78.47%, 78.63%] | 78.55% [78.47%, 78.63%] | 78.52% [78.44%, 78.61%] | 0.717 |
| 3 | 52.36% | 52.36% [52.26%, 52.46%] | 52.4% [52.3%, 52.5%] | 52.44% [52.34%, 52.54%] | 0.109 |
| 4 | 30.84% | 30.88% [30.79%, 30.97%] | 30.83% [30.74%, 30.92%] | 30.81% [30.72%, 30.9%] | 0.443 |
| 5 | 16.45% | 16.44% [16.36%, 16.51%] | 16.43% [16.35%, 16.5%] | 16.4% [16.33%, 16.47%] | 0.185 |
| 6 | 8.075% | 8.111% [8.058%, 8.165%] | 8.017% [7.964%, 8.07%] | 8.042% [7.989%, 8.095%] | 0.035 |
| 7 | 3.691% | 3.703% [3.666%, 3.74%] | 3.707% [3.67%, 3.745%] | 3.689% [3.653%, 3.727%] | 0.393 |
| 8 | 1.585% | 1.59% [1.565%, 1.614%] | 1.592% [1.567%, 1.616%] | 1.578% [1.553%, 1.602%] | 0.535 |

- 21/21 ô qua kiểm định. Sai số tương đối lớn nhất 0.712%. Khoảng tin cậy 95% chứa giá trị lý thuyết ở 20/21 ô (kỳ vọng khoảng 95% số ô).
- Ba cột cho cùng một giá trị: xác suất trong hộp ôm sát không phụ thuộc `c` (Hệ quả 1).
- **So với paper:** ở `d = 6`, `ζ_6/2^6 = 8.075%`, khớp nhận xét của Gammell et al. (2014) rằng lấy mẫu loại bỏ trong hộp ôm sát chỉ đạt khoảng 8% ở `d = 6`. Monte Carlo cho 8.111% ở `c/c_min = 1.05`.

### 3.2 Hình 5a: `X` cố định chứa `E(c)` (S2), Hệ quả 2

Mỗi ô ghi `p_Eq3 / p_mc`.

| d | c/c_min = 1.05 | c/c_min = 1.2 | c/c_min = 1.5 |
|---|---|---|---|
| 2 | 1.574e-01 / 1.576e-01 | 3.728e-01 / 3.727e-01 | 7.854e-01 / 7.859e-01 |
| 3 | 3.005e-02 / 3.022e-02 | 1.474e-01 / 1.479e-01 | 5.236e-01 / 5.232e-01 |
| 4 | 5.070e-03 / 4.974e-03 | 5.153e-02 / 5.121e-02 | 3.084e-01 / 3.084e-01 |
| 5 | 7.742e-04 / 6.910e-04 | 1.631e-02 / 1.616e-02 | 1.645e-01 / 1.649e-01 |
| 6 | 1.088e-04 / 9.900e-05 | 4.749e-03 / 4.784e-03 | 8.075e-02 / 8.036e-02 |
| 7 | 1.425e-05 / 1.300e-05 | 1.288e-03 / 1.279e-03 | 3.691e-02 / 3.696e-02 |
| 8 | 1.752e-06 / 3.000e-06 | 3.282e-04 / 3.330e-04 | 1.585e-02 / 1.569e-02 |

- 21/21 ô qua kiểm định; p-value nhỏ nhất 0.00252 (ngưỡng mỗi ô 6.19047619e-05).
- Với cùng `X`, tỷ số `P(c = 1.5·c_min)/P(c = 1.05·c_min)` lên tới 9.05e+03 (ở `d = 8`). `P` giảm theo `(c − c_min)^((d−1)/2)`.
- Ô có dưới 100 lần trúng kỳ vọng (marker rỗng trên hình): `d = 7`, `c/c_min = 1.05` (14.2 lần trúng kỳ vọng, 13 lần trúng); `d = 8`, `c/c_min = 1.05` (1.8 lần trúng kỳ vọng, 3 lần trúng). Kiểm định chính xác vẫn hợp lệ, nhưng chỉ phát hiện được sai lệch lớn ở các ô này.

![Hình 5](figures/fig5_informed_probability.png)

### 3.3 Hình 5b: miền thật `[0, 100]^d` (S3), Hệ quả 3

| d | c/c_min | Eq. 3 | Monte Carlo | E(c) ⊂ X | Kiểm định |
|---|---|---|---|---|---|
| 2 | 1.05 | 0.4277 | 42.77% | có | đạt |
| 2 | 1.2 | 1.013 | 82.39% | không | đạt |
| 2 | 1.5 | 2.134 | 100% | không | đạt |
| 3 | 1.05 | 0.2135 | 21.34% | không | đạt |
| 3 | 1.2 | 1.047 | 75.49% | không | đạt |
| 3 | 1.5 | 3.719 | 100% | không | đạt |
| 4 | 1.05 | 0.1116 | 11.05% | không | đạt |
| 4 | 1.2 | 1.134 | 72.56% | không | đạt |
| 4 | 1.5 | 6.787 | 100% | không | đạt |
| 5 | 1.05 | 0.0599 | 5.982% | không | đạt |
| 5 | 1.2 | 1.261 | 71.28% | không | đạt |
| 5 | 1.5 | 12.73 | 100% | không | đạt |
| 6 | 1.05 | 0.03274 | 3.235% | không | đạt |
| 6 | 1.2 | 1.428 | 70.74% | không | đạt |
| 6 | 1.5 | 24.29 | 100% | không | đạt |
| 7 | 1.05 | 0.01812 | 1.793% | không | đạt |
| 7 | 1.2 | 1.638 | 70.28% | không | đạt |
| 7 | 1.5 | 46.94 | 100% | không | đạt |
| 8 | 1.05 | 0.01012 | 1.011% | không | đạt |
| 8 | 1.2 | 1.895 | 70.09% | không | đạt |
| 8 | 1.5 | 91.56 | 100% | không | đạt |

- `E(c)` tràn khỏi bản đồ ở 20/21 ô, nên Eq. 3 chỉ là cận trên. Ở ô `d = 2`, `c/c_min = 1.05`, `E(c) ⊂ X` nên Eq. 3 là đẳng thức; sai số tương đối -0.00552%. Cận lớn hơn 1 ở 14/21 ô (đúng các ô có `c/c_min ≥ 1.2`).
- Monte Carlo vượt cận một cách có ý nghĩa ở 0/21 ô.
- Khi start và goal nằm gần góc bản đồ và `c_best` còn xa `c_min`, tập informed chiếm phần lớn bản đồ; lợi ích của lấy mẫu informed chỉ xuất hiện khi `c_best` tiến gần `c_min`.

### 3.4 Số lần rút mỗi mẫu được nhận (Mệnh đề 5)

| d | c/c_min | chế độ | λ(E)/λ(X) | λ(E∩X)/λ(X) | đo | dự đoán | lệch |
|---|---|---|---|---|---|---|---|
| 2 | 1.02 | direct | 0.261 | 0.261 | 1.000 | 1.000 | +0.000 |
| 2 | 1.02 | rejection | 0.261 | 0.261 | 3.846 | 3.834 | +0.003 |
| 2 | 1.02 | auto | 0.261 | 0.261 | 1.000 | 1.000 | +0.000 |
| 2 | 1.2 | direct | 1.01 | 0.823 | 1.226 | 1.230 | -0.004 |
| 2 | 1.2 | rejection | 1.01 | 0.823 | 1.228 | 1.214 | +0.011 |
| 2 | 1.2 | auto | 1.01 | 0.823 | 1.214 | 1.214 | -0.000 |
| 2 | 1.6 | direct | 2.54 | 1 | 2.574 | 2.543 | +0.012 |
| 2 | 1.6 | rejection | 2.54 | 1 | 1.000 | 1.000 | +0.000 |
| 2 | 1.6 | auto | 2.54 | 1 | 1.000 | 1.000 | +0.000 |
| 3 | 1.02 | direct | 0.0817 | 0.0817 | 1.000 | 1.000 | +0.000 |
| 3 | 1.02 | rejection | 0.0817 | 0.0817 | 12.363 | 12.235 | +0.010 |
| 3 | 1.02 | auto | 0.0817 | 0.0817 | 1.000 | 1.000 | +0.000 |
| 3 | 1.2 | direct | 1.05 | 0.756 | 1.407 | 1.386 | +0.015 |
| 3 | 1.2 | rejection | 1.05 | 0.756 | 1.327 | 1.323 | +0.003 |
| 3 | 1.2 | auto | 1.05 | 0.756 | 1.316 | 1.323 | -0.005 |
| 3 | 1.6 | direct | 4.95 | 1 | 4.938 | 4.951 | -0.003 |
| 3 | 1.6 | rejection | 4.95 | 1 | 1.000 | 1.000 | +0.000 |
| 3 | 1.6 | auto | 4.95 | 1 | 1.000 | 1.000 | +0.000 |
| 4 | 1.02 | direct | 0.0268 | 0.0268 | 1.000 | 1.000 | +0.000 |
| 4 | 1.02 | rejection | 0.0268 | 0.0268 | 36.605 | 37.290 | -0.018 |
| 4 | 1.02 | auto | 0.0268 | 0.0268 | 1.000 | 1.000 | +0.000 |
| 4 | 1.2 | direct | 1.13 | 0.726 | 1.553 | 1.561 | -0.005 |
| 4 | 1.2 | rejection | 1.13 | 0.726 | 1.390 | 1.377 | +0.010 |
| 4 | 1.2 | auto | 1.13 | 0.726 | 1.386 | 1.377 | +0.006 |
| 4 | 1.6 | direct | 10.1 | 1 | 9.988 | 10.094 | -0.010 |
| 4 | 1.6 | rejection | 10.1 | 1 | 1.000 | 1.000 | +0.000 |
| 4 | 1.6 | auto | 10.1 | 1 | 1.000 | 1.000 | +0.000 |

Độ lệch lớn nhất giữa số lần rút đo được và công thức `λ(E)/λ(E∩X)` (direct), `λ(X)/λ(E∩X)` (rejection) là 1.8%. Ở 3/9 cấu hình `E ⊂ X`, nên `λ(E∩X)/λ(X)` là giá trị đúng và `direct` cần đúng 1 lần rút; các cấu hình khác dùng ước lượng Monte Carlo. Theo định nghĩa, `auto` dùng `direct` khi `λ(E)/λ(X) < 1` và `rejection` khi ngược lại, nên dự đoán của nó là dự đoán của chế độ được chọn; bảng chỉ kiểm số lần rút đo được khớp dự đoán đó.

## 4. Dùng trong Informed RRT\* và ablation lấy mẫu A3

- **Cách dùng:** `InformedSampler(problem.start, problem.goal, problem.lo, problem.hi)` dựng một lần cho mỗi bài toán. Mỗi vòng lặp gọi `sample(rng, c_best, mode)` với rng của planner.
- **Trước lời giải đầu** (`c_best = ∞`) và ở chế độ `uniform`, `InformedRRTStar._sample` gọi `super()._sample()`. Cây khi đó giống hệt RRT\* cùng seed, kể cả khi RRT\* có goal bias hoặc rút mẫu đều theo cách khác.
- **`n_samples`** đếm số lần gọi `_sample()`, kể cả trước lời giải đầu. Tổng số lần rút bên trong (`sampler.draws`) ghi vào `extra["sampler_draws"]`; vì trước lời giải đầu `_sample()` gọi `super()._sample()` mà không qua sampler, bộ đếm này chỉ tính các lần rút sau lời giải đầu. Ablation A3 vì vậy so số lần rút trên số mẫu **sau** lời giải đầu (cột `informed_samples` của `reports/ablation_sampling/tables/runs.csv`).
- **Ba chế độ** `direct`, `rejection`, `auto` cho cùng phân bố trên `E ∩ X` (Mệnh đề 3), nên ablation A3 so được thuần túy chi phí lấy mẫu; `uniform` (= RRT\*) là đối chứng, lấy mẫu trên cả `X`.
- **Đầu vào:** chi phí nhỏ hơn `c_min` quá dải làm tròn (tương đối `5e-13`, bằng nửa dung sai `1e-12` của phép kiểm thành viên), kể cả `−∞`, và start/goal ngoài bản đồ đều báo `ValueError`; chế độ `uniform` bỏ qua chi phí.

## 5. Giới hạn

- Eq. 3 và mọi bảng ở đây dùng tập informed theo độ dài Euclid. Tập này không biết vật cản, nên trên bản đồ buộc đi vòng, nơi `c* ≫ c_min`, nó gần như toàn bản đồ (mục 3.3).
- Monte Carlo ở S2 với `d = 8`, `c/c_min = 1.05` chỉ có vài lần trúng. Kiểm định ở ô đó hợp lệ nhưng có độ nhạy thấp.
- Số lần rút đo trên miền `[0, 100]^d` không vật cản. Trong planner, chi phí lấy mẫu còn phải so với chi phí collision check mỗi vòng lặp (`reports/profiling/summary.md`).

## 6. Tài liệu tham khảo

- J. D. Gammell, S. S. Srinivasa, T. D. Barfoot. *Informed RRT\*: Optimal sampling-based path planning focused via direct sampling of an admissible ellipsoidal heuristic.* IROS 2014 (arXiv:1404.2334): Eq. 3, Alg. 2, nhận xét về hộp ôm sát.
- S. Karaman, E. Frazzoli. *Sampling-based algorithms for optimal motion planning.* IJRR 2011 (arXiv:1105.1186).
- OMPL, `ompl::base::PathLengthDirectInfSampler` (quy tắc chọn giữa lấy mẫu trong ellipsoid và trong bản đồ).

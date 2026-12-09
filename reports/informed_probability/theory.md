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

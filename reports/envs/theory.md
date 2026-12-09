## 1. Chứng chỉ khả thi cho C3 (→ báo cáo: môi trường thí nghiệm)

> Phần 1–3 viết tay (`reports/envs/theory.md`), chỉ chứa toán; không có con số thực nghiệm. Kết quả kiểm chứng số ở mục 4 (sinh từ `reports/envs/tables/*.csv`). Ký hiệu như `reports/core_env/theory.md` mục 1: `X = [lo, hi]`, vật cản là hộp **đóng**, `X_free = X \ ∪ B_j`, `c* = inf c(σ)` trên mọi đường khả thi, `c_min = ‖x_goal − x_start‖`.

C3 sinh hộp ngẫu nhiên nên không có gì bảo đảm instance có lời giải (core_env, mục 2.4, *Phạm vi*). Lọc instance bằng một planner thì sẽ giữ đúng những instance planner đó giải được, làm lệch phép so. `certify(problem)` (`src/sbp/env/certificate.py`) thay thế bằng một phép kiểm tất định, độc lập với mọi planner:

1. chia `X` thành `n` ô mỗi trục (mặc định `n = 25`); một ô **tự do** khi ô đóng không cắt hộp đóng nào;
2. tìm theo chiều rộng (BFS) trên các ô tự do, mỗi ô có `3^d − 1` ô kề (chung mặt, cạnh hoặc đỉnh), từ ô chứa start tới ô chứa goal;
3. đường = start, tâm các ô trung gian, goal; kiểm **chính xác** từng đoạn bằng `segment_free`; rồi rút gọn tham lam: từ mỗi điểm nối thẳng tới điểm xa nhất phía sau mà đoạn nối vẫn tự do.

**Bổ đề 1 (kiểm đoạn–hộp chính xác).** `segment_hits_box(a, b, lo, hi)` trả về `True` khi và chỉ khi đoạn đóng `[a, b]` có điểm chung với hộp đóng `[lo, hi]` (chạm cũng tính). `segment_free(a, b)` trả về `True` khi và chỉ khi `[a, b] ⊂ X_free`.

*Chứng minh.* Điểm `a + t(b − a)`, `t ∈ [0, 1]`, thuộc hộp khi và chỉ khi với mọi trục `i`: `lo_i ≤ a_i + t·d_i ≤ hi_i`, với `d_i = b_i − a_i`. Nếu `d_i = 0`, điều kiện không phụ thuộc `t`: hoặc đúng với mọi `t` (khi `lo_i ≤ a_i ≤ hi_i`), hoặc không với `t` nào, và mã trả về `False` ngay trong trường hợp sau. Nếu `d_i ≠ 0`, điều kiện tương đương `t ∈ [min(u, v), max(u, v)]` với `u = (lo_i − a_i)/d_i`, `v = (hi_i − a_i)/d_i`. Đoạn cắt hộp khi và chỉ khi giao của `[0, 1]` với mọi khoảng đó khác rỗng; mã giữ giao `[t0, t1]` và trả về `False` đúng khi `t0 > t1`. Các khoảng đều đóng nên chạm (giao là một điểm) được tính là cắt. `segment_free`: `X` lồi, nên đoạn nằm trong `X` khi và chỉ khi hai đầu mút nằm trong `X`; cộng với việc không cắt hộp nào là đúng định nghĩa `[a, b] ⊂ X_free`. ∎

Bổ đề 1 chính xác trên số thực. Trên máy, `u` và `v` bị làm tròn (hai phép chia mỗi trục), nên một đoạn chỉ cách mặt hộp cỡ sai số làm tròn có thể bị phân loại sai. Tâm ô cách mọi vật cản ít nhất nửa cạnh ô, nhưng điều đó không tự chuyển sang các đoạn sau khi rút gọn. Vì vậy khoảng hở của từng đường chứng nhận được tính chính xác (`path_clearance`, Bổ đề 2b) và báo ở mục 4.1: nếu nó lớn hơn hẳn sai số làm tròn thì cảnh báo này không áp dụng cho đường đó.

**Bổ đề 2 (đoạn giữa hai ô kề).** Nếu hai ô đóng `C`, `C'` kề nhau (chỉ số lệch nhau không quá 1 trên mọi trục) thì đoạn nối hai tâm nằm trong `C ∪ C'`. Nếu điểm `x` thuộc ô `C` thì đoạn nối `x` với tâm của `C` nằm trong `C`.

*Chứng minh.* Gọi `m`, `m'` là hai tâm, `h` là vector cạnh ô; `m' − m = e ⊙ h` với `e ∈ {−1, 0, 1}^d`. Điểm `m + t·(e ⊙ h)` lệch khỏi `m` không quá `t·h_i ≤ h_i/2` trên trục `i` khi `t ≤ 1/2`, nên thuộc `C`; đối xứng, điểm đó thuộc `C'` khi `t ≥ 1/2`. Phần sau: ô là tập lồi. ∎

**Bổ đề 2b (khoảng cách đoạn–hộp chính xác).** `segment_box_distance(a, b, lo, hi)` trả về `min_{t ∈ [0,1]} dist(a + t(b − a), [lo, hi])`.

*Chứng minh.* `dist(x, [lo, hi])² = Σ_i g_i(x)²` với `g_i(x) = max(0, lo_i − x_i, x_i − hi_i)`. Trên đoạn, `x_i(t)` affine nên `g_i(x(t))` affine trên từng khoảng giữa các điểm `t` mà `x_i(t) = lo_i` hoặc `hi_i`; hợp tất cả các điểm đó với `{0, 1}` chia `[0, 1]` thành các khúc mà trên mỗi khúc mọi `g_i` đều affine, dạng `u_i + v_i t` (dấu của `x_i − lo_i`, `x_i − hi_i` không đổi trong khúc, nên lấy tại trung điểm). Tổng bình phương là hàm bậc hai lồi `Σ (u_i + v_i t)²`, cực tiểu tại `t = −(u·v)/(v·v)` (hoặc bất kỳ đâu nếu `v = 0`), kẹp vào khúc. Cực tiểu trên `[0, 1]` là cực tiểu của các cực tiểu từng khúc. Khi đoạn cắt hộp (Bổ đề 1), hàm trả về đúng 0. ∎

**Mệnh đề 1 (chứng chỉ đúng).** Nếu `certify` trả về `certified = True` thì `path` là một đường gấp khúc từ `x_start` tới `x_goal` nằm trong `X_free`, và `U = length ≥ c*`. Vậy instance khả thi.

*Chứng minh.* Mỗi đoạn của `path` đã qua `segment_free`: đoạn của đường lưới được kiểm ở bước 3; mỗi đoạn tắt được thêm vào sau khi `segment_free` trả về `True`, trừ trường hợp tắt tới điểm kề ngay sau, mà đoạn đó là một đoạn của đường lưới, đã kiểm. Theo Bổ đề 1 mọi đoạn nằm trong `X_free`; nối liền các đoạn được một đường liên tục từ start tới goal trong `X_free`. Độ dài của một đường khả thi không nhỏ hơn cận dưới đúng `c*`. ∎

Bước kiểm chính xác ở bước 3 thừa trên số thực: start thuộc ô của nó, ô đó tự do (bước 2 yêu cầu), và theo Bổ đề 2 mọi đoạn của đường lưới nằm trong hợp của các ô tự do. Bước này giữ lại để kết luận của Mệnh đề 1 không dựa vào phép tính chỉ số ô bằng số dấu phẩy động.

**Mệnh đề 2 (một chiều, và đầy đủ theo độ phân giải).**

- (a) `certified = False` **không** có nghĩa là instance vô nghiệm.
- (b) Nếu có một đường khả thi `σ` với khoảng hở `ε > 0` (`dist(σ(t), ∪ B_j) > ε` với mọi `t`) và đường chéo ô `‖h‖ ≤ ε`, thì trên số thực `certify` trả về `certified = True`.

*Chứng minh.* (a) Một khe rộng hơn 0 nhưng hẹp hơn cạnh ô làm mọi ô trên khe chạm vật cản, nên không ô nào ở đó tự do, dù instance khả thi. (b) Gọi `𝒞` là tập các ô đóng có điểm chung với `σ([0, 1])`. Mỗi điểm `y` của một ô như vậy cách một điểm `σ(t)` không quá `‖h‖ ≤ ε`, nên `dist(y, ∪ B_j) > ε − ‖h‖ ≥ 0`: mọi ô trong `𝒞` đều tự do. Ô của start và ô của goal thuộc `𝒞`. Đồ thị trên `𝒞` với cạnh "hai ô có điểm chung" liên thông: nếu `𝒞` chia được thành hai nhóm khác rỗng `A`, `B` không có ô nào của `A` chung điểm với ô nào của `B`, thì `∪A` và `∪B` là hai tập đóng rời nhau phủ `σ([0, 1])`, và `σ⁻¹(∪A)`, `σ⁻¹(∪B)` là hai tập đóng khác rỗng rời nhau phủ `[0, 1]`, trái với tính liên thông của `[0, 1]`. Hai ô lưới đóng có điểm chung khi và chỉ khi chỉ số của chúng lệch nhau không quá 1 trên mọi trục, tức đúng quan hệ kề `3^d − 1` của BFS. Vậy BFS tìm được đường lưới; bước 3 thành công theo Bổ đề 2. ∎

Mệnh đề 2(b) cho biết khi nào lưới đủ mịn, nhưng không dùng được để chứng minh vô nghiệm: không biết trước `ε`. Với C3 (`X = [0, 100]^d`, `n = 25`), `‖h‖ = 4√d`.

**Hệ quả 1 (khoảng chứa optimality gap).** Với một instance được chứng nhận có `U` như trên, mọi lời giải có chi phí `c ≥ c*` thỏa

```
(c − U) / U  ≤  (c − c*) / c*  ≤  (c − c_min) / c_min.
```

*Chứng minh.* `c_min ≤ c* ≤ U` (core_env Hệ quả 1(i) và Mệnh đề 1). Hàm `f(x) = (c − x)/x = c/x − 1` giảm trên `x > 0`, nên `f(U) ≤ f(c*) ≤ f(c_min)`. ∎

Trên C3 không tính được `c*`, nên gap được báo bằng khoảng này. Vế trái có thể âm (khi planner tìm được đường ngắn hơn `U`); vế phải là cận trên dùng ở core_env.

## 2. Chi phí tối ưu dạng đóng cho C1, C2 và maze

Hàm `closed_form_cstar` và `witness_path` ở `src/sbp/env/cstar.py`; tham số đọc từ `Problem` (vật cản, start, goal), không chép tay.

**Bổ đề 3 (cận dưới qua các đường cắt dọc).** Cho đường khả thi `σ` trong mặt phẳng và các số `x_start,1 < ξ_1 ≤ ξ_2 ≤ … ≤ ξ_m < x_goal,1`. Có các thời điểm `τ_1 ≤ … ≤ τ_m` với hoành độ `σ(τ_i)_1 = ξ_i`, và

```
c(σ) ≥ Σ_{i=0}^{m} ‖P_{i+1} − P_i‖,   P_0 = x_start,  P_i = σ(τ_i),  P_{m+1} = x_goal.
```

*Chứng minh.* Đặt `τ_i = inf{t ≥ τ_{i−1} : σ(t)_1 ≥ ξ_i}` (`τ_0 = 0`). Tập này khác rỗng vì `σ(1)_1 = x_goal,1 > ξ_i`. Do `σ` liên tục và `σ(τ_{i−1})_1 = ξ_{i−1} ≤ ξ_i`, nên `σ(τ_i)_1 = ξ_i` (định lý giá trị trung gian, và cận dưới đúng của một tập đóng thuộc tập đó). Độ dài của một đường cong không nhỏ hơn độ dài của đường gấp khúc nội tiếp qua `σ(0), σ(τ_1), …, σ(τ_m), σ(1)` [Apostol 1974, §6.10]. ∎

**Bổ đề 4 (cận trên bằng đường lệch góc).** Nếu với mọi `μ ∈ (0, μ_0)` có một đường khả thi dài `ℓ(μ)`, và `ℓ(μ) → ℓ_0` khi `μ → 0`, thì `c* ≤ ℓ_0`.

*Chứng minh.* `c* ≤ ℓ(μ)` với mọi `μ`; cho `μ → 0`. ∎

`witness_path(problem, margin=μ)` cho đúng đường của Bổ đề 4: đường qua các góc vật cản, mỗi góc dời `μ` vào vùng tự do. Với `μ = 0` nó là đường chạm góc, dài đúng `c*`, nhưng **không** khả thi vì chạm hộp đóng: `c*` là cận dưới đúng, không đạt được. Đây cũng là lý do một visibility graph cho phép "chạm góc" phải loại các cạnh chạy dọc một mặt hộp: các cạnh đó chạm hộp ở cả một đoạn, không lệch vào vùng tự do được, và khi mặt hộp trùng biên `X` (tường C1, maze chạm biên) chúng cho một chi phí giả nhỏ hơn `c*`.

**Mệnh đề 3 (C1).** Tường `x ∈ [48, 52]` có khe mở `(y_lo, y_hi)` (hai đoạn tường là hộp đóng), start `(20, 50)`, goal `(80, 50)`, và `y = 50` không thuộc bao đóng của khe (core_env, Mệnh đề 14(a)). Gọi `e` là khoảng cách từ `y = 50` tới mép khe gần nhất. Khi đó

```
c* = 2·√(28² + e²) + 4.
```

*Chứng minh.* Cận dưới: áp dụng Bổ đề 3 với `ξ = (48, 52)`. Hai điểm `P_1`, `P_2` nằm trên mặt tường và thuộc `X_free`, nên tung độ của chúng nằm trong khe mở, do đó `|y − 50| ≥ e`. Vậy `‖P_1 − x_start‖ ≥ √(28² + e²)`, `‖x_goal − P_2‖ ≥ √(28² + e²)`, `‖P_2 − P_1‖ ≥ 4`. Cận trên: với mép gần nhất ở tung độ `y_e`, đường `x_start → (48, y_e ± μ) → (52, y_e ± μ) → x_goal`, dấu chọn để dời vào trong khe, khả thi khi `0 < μ < y_hi − y_lo`. Đoạn đầu có `x ≤ 48` và chỉ chạm mặt `x = 48` tại đầu mút, nằm trong khe. Đoạn giữa nằm ngang bên trong khe. Đoạn cuối đối xứng. Độ dài là hàm liên tục của `μ`, tiến tới công thức khi `μ → 0`; áp dụng Bổ đề 4. ∎

**Mệnh đề 4 (C2).** Hộp `[−w/2, w/2] × [−10, 10]`, start `(−20, 0)`, goal `(20, 0)`, không gian `[−L/2, L/2]²` với `L ≥ 48`. Khi đó

```
c* = 2·√((20 − w/2)² + 10²) + w,
```

không phụ thuộc `L`.

*Chứng minh.* Cận dưới: Bổ đề 3 với `ξ = (−w/2, w/2)`. Trên hai đường thẳng đó, hộp đóng phủ `|y| ≤ 10`, nên `P_1`, `P_2` có `|y| > 10`. Ba số hạng không nhỏ hơn `√((20 − w/2)² + 10²)`, `w`, `√((20 − w/2)² + 10²)`. Cận trên: đường `x_start → (−w/2, 10 + μ) → (w/2, 10 + μ) → x_goal` khả thi với `0 < μ < L/2 − 10` (`L/2 ≥ 24`): đoạn đầu có `x ≤ −w/2` và chỉ chạm đường `x = −w/2` tại đầu mút, phía trên hộp; đoạn giữa phía trên hộp; đoạn cuối đối xứng. Bổ đề 4. `L` chỉ xuất hiện trong điều kiện `μ < L/2 − 10`. ∎

**Mệnh đề 5 (maze).** Ba tường `W_1 = [26, 30] × [0, 47]`, `W_2 = [48, 52] × [13, 60]`, `W_3 = [70, 74] × [0, 47]`, không gian `[0, 100] × [0, 60]`, start `(10, 30)`, goal `(90, 30)`. Khi đó

```
c* = 2·√(16² + 17²) + 2·√(18² + 34²) + 12 ≈ 135.632006366.
```

*Chứng minh.* Cận dưới: Bổ đề 3 với `ξ = (26, 30, 48, 52, 70, 74)`. Điểm tự do trên `x ∈ [26, 30]` có `y > 47` (`W_1` chạm đáy `y = 0` và không gian dừng ở `y = 60`); tương tự trên `x ∈ [70, 74]`; trên `x ∈ [48, 52]` có `y < 13`. Vậy `c(σ) ≥ F(y_1, …, y_6)` với

```
F(y) = Σ_{i=0}^{6} ‖(ξ_{i+1} − ξ_i, y_{i+1} − y_i)‖,   ξ_0 = 10, ξ_7 = 90, y_0 = y_7 = 30,
```

trên miền `K = {y_1, y_2, y_5, y_6 ≥ 47;  y_3, y_4 ≤ 13}` (lấy bao đóng chỉ làm cận nhỏ đi). `F` lồi (tổng chuẩn của hàm affine) và khả vi trên `K`, vì mọi số hạng có thành phần ngang `ξ_{i+1} − ξ_i ≥ 4 > 0`. Tại `y* = (47, 47, 13, 13, 47, 47)`:

```
∂F/∂y_i = (y_i − y_{i−1}) / ‖P_i − P_{i−1}‖ − (y_{i+1} − y_i) / ‖P_{i+1} − P_i‖
```

cho `∂_1 = 17/√545 > 0`, `∂_2 = 34/√1480 > 0`, `∂_3 = −34/√1480 < 0`, `∂_4 = −34/√1480 < 0`, `∂_5 = 34/√1480 > 0`, `∂_6 = 17/√545 > 0` (`√545 = ‖(16, 17)‖`, `√1480 = ‖(18, 34)‖`). Với mọi `y ∈ K`, `y − y*` có thành phần `≥ 0` ở các chỉ số 1, 2, 5, 6 và `≤ 0` ở 3, 4, nên `∇F(y*)·(y − y*) ≥ 0`. Với hàm lồi khả vi trên tập lồi, điều kiện này đủ để `y*` là cực tiểu toàn cục, nên `c* ≥ F(y*)`, đúng bằng công thức (ba số hạng ngang `4` cộng thành `12`).

Cận trên: đường qua `(26, 47 + μ)`, `(30, 47 + μ)`, `(48, 13 − μ)`, `(52, 13 − μ)`, `(70, 47 + μ)`, `(74, 47 + μ)` khả thi với `0 < μ < 13`. Mỗi đoạn xiên nằm trong một dải không có tường ở phần trong (`x ∈ [10, 26]`, `[30, 48]`, `[52, 70]`, `[74, 90]`) và chỉ chạm mặt tường tại đầu mút, ở phía tự do. Mỗi đoạn ngang đi trên `W_1`, `W_3` hoặc dưới `W_2`, bên trong không gian. Bổ đề 4. ∎

## 3. Hệ quả cho thiết kế thí nghiệm

Ellipse informed với ngân sách chi phí `c`: `E(c) = {x : ‖x − x_start‖ + ‖x − x_goal‖ ≤ c}`. Informed RRT\* chỉ lấy mẫu trong `E(c_best) ∩ X`.

**Mệnh đề 6 (maze: informed sampling không thu hẹp được vùng lấy mẫu).** Với maze, `X ⊂ E(c)` với mọi `c ≥ c*`. Vậy với mọi lời giải đã tìm được, `E(c_best) ∩ X = X`: trên maze, Informed RRT\* lấy mẫu như RRT\*.

*Chứng minh.* `g(x) = ‖x − x_start‖ + ‖x − x_goal‖` lồi, nên trên hình chữ nhật `X` nó đạt cực đại tại một đỉnh. Bốn đỉnh cho cùng giá trị do đối xứng qua `x = 50` và `y = 30`: `g(0, 0) = √(10² + 30²) + √(90² + 30²) = √1000 + √9000 ≈ 126.49 < c*`. Mọi lời giải có `c_best ≥ c*`. ∎

Maze vì vậy là đối chứng âm cho Informed RRT\*: mọi khác biệt so với RRT\* trên maze phải đến từ thứ khác ngoài việc thu hẹp vùng lấy mẫu (ví dụ nhiễu, hoặc lỗi cài đặt).

**Mệnh đề 7 (C2: tỷ lệ diện tích của ellipse).** Với C2, `E(c*) ⊂ X` với mọi `w ∈ [4, 16]` và `L ≥ 48`. Tỷ lệ diện tích ellipse trên diện tích không gian là

```
share(L) = π·a·b / L²,   a = c*/2,   b = √(c*² − c_min²)/2,   c_min = 40,
```

tỷ lệ nghịch với `L²` khi `w` cố định.

*Chứng minh.* `E(c)` là ellipse tâm `(0, 0)`, bán trục `a = c/2` theo `x` và `b = √(c² − c_min²)/2` theo `y`, diện tích `π·a·b`. `c*(w) = 2√((20 − w/2)² + 100) + w` tăng theo `w`, vì đạo hàm `1 − (20 − w/2)/√((20 − w/2)² + 100) > 0`. Vậy `c* ≤ c*(16) = 2√244 + 16 ≈ 47.24`, nên `a ≤ 23.62 < 24 ≤ L/2` và `b ≤ √(47.24² − 1600)/2 < 12.6 < L/2`: ellipse nằm trọn trong `X`. Theo Mệnh đề 4, `c*` không phụ thuộc `L`, và theo core_env Mệnh đề 15, `w` không đổi theo `width_ratio`. ∎

`share` là xác suất một mẫu đều trong `X` rơi vào `E(c*)`, nên `1/share` là hệ số thu hẹp vùng lấy mẫu tốt nhất mà Informed RRT\* có thể đạt khi `c_best` gần `c*`. Trục `width_ratio` của C2 vì vậy điều khiển trực tiếp lợi thế lý thuyết của informed sampling.

**Mệnh đề 8 (C3: mật độ vật cản kỳ vọng).** Xét mô hình `m` hộp độc lập trong `[0, 100]^d`, mỗi hộp có cạnh `s_i ~ U[a, b]` và góc dưới `lo_i = U_i·(100 − s_i)`, `U_i ~ U(0, 1)`, độc lập theo mọi trục (đúng cách `random_boxes` rút, trước bước lọc). Khi đó tỷ lệ thể tích bị chiếm có kỳ vọng

```
E[vol(∪ hộp)] / 100^d = 100^{−d} ∫_{[0,100]^d} (1 − (1 − p(x))^m) dx,   p(x) = Π_{i=1}^{d} p_1(x_i),
p_1(x) = E_s[ |[max(0, x − s), min(x, 100 − s)]| / (100 − s) ].
```

*Chứng minh.* Với cạnh `s` cố định, `lo ~ U[0, 100 − s]` và hộp phủ tọa độ `x` khi và chỉ khi `lo ∈ [x − s, x] ∩ [0, 100 − s]`; xác suất là độ dài khoảng đó chia `100 − s`; lấy kỳ vọng theo `s` được `p_1(x)`. Các trục độc lập nên một hộp phủ điểm `x` với xác suất `p(x)`, và các hộp độc lập nên không hộp nào phủ `x` với xác suất `(1 − p(x))^m`. Theo định lý Fubini, `E[vol(∪ hộp)] = ∫ P(x ∈ ∪ hộp) dx`. ∎

Generator còn bỏ các hộp mà bản nới rộng 3 đơn vị chứa start hoặc goal. Bước lọc này phụ thuộc vị trí hộp, nên mô hình sau lọc chỉ là **xấp xỉ**: thay `m` bằng số hộp giữ lại trung bình. Mật độ đo của từng instance (`meta["occupancy"]`) là ước lượng Monte Carlo từ 20 000 điểm, độ lệch chuẩn không quá `0.5/√20000 ≈ 0.0035`. So sánh mô hình với đo ở mục 4.3.

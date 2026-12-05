## 1. Bài toán hình thức (→ báo cáo mục 2)

> Phần 1–2 viết tay (`reports/core_env/theory.md`), chỉ chứa toán; không có con số thực nghiệm. Kết quả kiểm chứng số ở mục 3. Giải thích từng bước cho người đọc chỉ cần hình học cơ bản: `docs/prove_core_env_step_by_step.md`.

**Ký hiệu.** Không gian cấu hình `X = [lo, hi] ⊂ ℝ^d`, `d ∈ {2, 3, 4}`. Vật cản `X_obs = ∪_{j=1}^{m} B_j`, mỗi `B_j = {x : lo_j ≤ x ≤ hi_j}` là hộp trục song song **đóng**. `X_free = X \ X_obs`. Điểm đầu `x_start`, điểm đích `x_goal`. Một **đường khả thi** là ánh xạ liên tục `σ: [0, 1] → X_free` với `σ(0) = x_start`, `σ(1) = x_goal`; tập các đường khả thi là `Σ`. Chi phí `c(σ)` là độ dài Euclid của `σ`. Ký hiệu `c_min = ‖x_goal − x_start‖` và `c* = inf_{σ ∈ Σ} c(σ)`.

**Bài toán.** Cho `(X, X_obs, x_start, x_goal)` và ngân sách (thời gian `T` hoặc số mẫu `n`), tìm `σ ∈ Σ` với `c(σ)` nhỏ; planner anytime trả về chuỗi chi phí giảm dần theo thời gian. **Mô hình oracle:** planner không biết `X_obs` dạng tường minh, chỉ được hỏi "`x` có thuộc `X_free` không" (một *state check*); số lần hỏi là thước đo chi phí độc lập ngôn ngữ cài đặt.

### 1.1 Biểu diễn trong mã

**Mệnh đề 1 (biểu diễn đủ).** Mỗi thành phần của bài toán ứng với đúng một phần của `Problem` (`src/sbp/core/types.py`):

| Thành phần | Trong mã |
|---|---|
| `X = [lo, hi]` | `Problem.lo`, `Problem.hi`, `Problem.dim` |
| `X_obs = ∪ B_j` (hộp đóng) | `Problem.obstacles: list[Box]`, `Box.contains` (mép tính là bên trong), `Problem.obstacle_arrays()` |
| `x_start`, `x_goal` | `Problem.start`, `Problem.goal` |
| vùng đích | điểm `goal` + bán kính thử nối `goal_radius` (Nhận xét 1) |
| `c(σ)` | độ dài đường gấp khúc `Result.path` |
| ngân sách | `Planner.solve(time_budget, max_samples)` |
| tái lập | `Problem.seed`, `Problem.meta`; `rng` truyền vào planner |

*Chứng minh.* Theo cách xây dựng. `X_free` được xác định hoàn toàn bởi `(lo, hi, obstacles)`: `x ∈ X_free ⇔ lo ≤ x ≤ hi` và `x ∉ B_j` với mọi `j`. Oracle (`CollisionChecker.is_state_valid`) chỉ đọc ba trường đó, nên hai `Problem` bằng nhau (`==`, so sánh theo tọa độ) cho cùng một oracle. Mảng trong `Box` và `Problem` được sao chép và đặt chỉ đọc, nên bài toán không thể bị đổi giữa các lần chạy. ∎

**Nhận xét 1 (đích là một điểm).** Định nghĩa probabilistic completeness và asymptotic optimality [Karaman & Frazzoli 2011, Định nghĩa 14, 24] dùng *vùng* đích. Nhóm dùng điểm `x_goal` và quy tắc: mỗi khi đỉnh mới `v` có `‖v − x_goal‖ ≤ goal_radius`, planner thử cạnh thẳng `v → x_goal`. Nếu `x_goal` có khoảng trống `δ > 0` (quả cầu `B(x_goal, δ) ⊂ X_free`) thì quy tắc này giữ các bảo đảm: với xác suất 1 sẽ có đỉnh rơi vào `B(x_goal, min(δ, goal_radius))`, và cạnh thẳng từ đó tới `x_goal` nằm trọn trong quả cầu lồi nên hợp lệ. Lợi ích: mọi lời giải kết thúc **đúng** tại `x_goal`, nên chi phí so được với `c*` và ellipse informed có đúng hai tiêu điểm. Lập luận đầy đủ cho từng planner thuộc phần RRT\* và Informed RRT\*.

### 1.2 Cận dưới c_min

**Mệnh đề 2.** Với mọi `σ ∈ Σ`: `c(σ) ≥ c_min`.

*Chứng minh.* Với đường gấp khúc `x_start = p_0, p_1, …, p_k = x_goal`, áp dụng bất đẳng thức tam giác `k − 1` lần: `Σ_{i=0}^{k−1} ‖p_{i+1} − p_i‖ ≥ ‖p_k − p_0‖ = c_min`. Với đường cong liên tục bất kỳ có độ dài hữu hạn, độ dài là cận trên đúng của độ dài các đường gấp khúc nội tiếp [Apostol 1974, §6.10–6.11]; mỗi đường đó nối `x_start` với `x_goal` nên dài ít nhất `c_min`, do đó cận trên đúng cũng vậy. Đường không có độ dài hữu hạn thỏa trivially. Dấu bằng chỉ khi `σ` là đoạn thẳng `[x_start, x_goal]` (đi một lần). ∎

**Hệ quả 1.** (i) `c* ≥ c_min`. (ii) Với mọi `c ≥ c*`:

```
(c − c_min) / c_min  ≥  (c − c*) / c*
```

*Chứng minh.* (i) Lấy cận dưới đúng của Mệnh đề 2 trên `Σ`. (ii) Tử số: `c − c_min ≥ c − c* ≥ 0` theo (i); mẫu số: `0 < c_min ≤ c*`. Tử lớn hơn hoặc bằng và mẫu nhỏ hơn hoặc bằng nên phân số lớn hơn hoặc bằng. ∎

Ý nghĩa cho bài: (a) trên C3 không tính được `c*`, nên optimality gap báo theo `c_min` là **cận trên** của gap thật; (b) `c_min` là khoảng cách hai tiêu điểm của ellipse informed `{x : ‖x − x_start‖ + ‖x − x_goal‖ ≤ c_best}`, tập này khác rỗng khi và chỉ khi `c_best ≥ c_min`; (c) mọi kết quả có `cost < c_min` chắc chắn là lỗi cài đặt (bất biến I3).

## 2. Cài đặt: kết quả một lần chạy và bộ kiểm tra va chạm (→ báo cáo mục 2, phần cài đặt)

### 2.1 Metric bắt buộc

**Mệnh đề 3.** Mọi metric bắt buộc của đề (success rate, thời gian tới lời giải đầu, chi phí đường, đường cost–time, số collision check / số node) tính được từ các `Result` của các lần chạy, cộng với `Problem` cho các đại lượng hình học:

| Metric | Nguồn |
|---|---|
| Success rate | tỉ lệ `Result.success` qua các lần chạy |
| Thời gian / số check tới lời giải đầu | `t_first`, `checks_first` |
| Số collision check, số node | `n_state_checks`, `n_motion_checks`, `n_nodes`, `n_samples` |
| Đường cost–time | `trace = [(t, n_samples, n_state_checks, best_cost)]`, một dòng mỗi khi chi phí giảm |
| Độ dài | `cost` (= độ dài `path`, bất biến I3) |
| Clearance, độ trơn | `path` cùng `Problem.obstacles` (hàm hậu kiểm của phần thống kê) |
| Bộ nhớ đỉnh | do runner đo, ghi cạnh `Result` trong dòng JSONL (không thuộc một lần `solve`) |

*Chứng minh.* Theo bảng. Đường cost–time là hàm bậc thang `t ↦ best_cost(t)` dựng từ `trace`; tại thời điểm trước dòng đầu tiên giá trị là `∞`. Hai dòng cuối cố ý nằm ngoài `Result` vì cần thông tin ngoài một lần `solve` (hình học vật cản, tiến trình đo bộ nhớ). ∎

### 2.2 Bất biến

**Mệnh đề 4.** Một `Result` sinh ra bởi một planner cài đặt đúng thỏa:

- **I1 (cờ thành công nhất quán).** `success ⇔ t_first < ∞ ⇔ checks_first ≥ 0 ⇔ cost < ∞ ⇔ path có ≥ 2 điểm`; các bộ đếm không âm; `checks_first ≤ n_state_checks`; `t_first ≤ time_total`.
- **I2 (trace là bản ghi cải thiện).** Thời gian và số check trong `trace` không giảm, `best_cost` giảm ngặt; dòng đầu là `(t_first, ·, checks_first, ·)`; `best_cost` của dòng cuối bằng `cost`; `trace` rỗng khi thất bại.
- **I3 (đường là lời giải của bài toán).** `path[0] = x_start`, `path[−1] = x_goal`, độ dài `path` bằng `cost`, và `cost ≥ c_min`.

*Chứng minh.* I1: theo định nghĩa các trường (một lời giải được ghi nhận khi và chỉ khi có đường nối start với goal; thời điểm, số check và chi phí của nó được ghi cùng lúc; bộ đếm chỉ tăng). I2: theo định nghĩa của `trace` (thêm một dòng mỗi khi `best_cost` giảm, tại thời điểm và số check hiện tại, hai đại lượng không giảm theo thời gian); dòng đầu chính là lời giải đầu; dòng cuối là lần giảm cuối, bằng chi phí cuối. I3: theo Nhận xét 1 lời giải kết thúc đúng tại `x_goal`; chi phí của đường gấp khúc là tổng độ dài các cạnh; `cost ≥ c_min` theo Mệnh đề 2. ∎

Ngoại lệ: baseline OMPL RRTstar / InformedRRTstar có thể không cung cấp trace; khi đó `extra["no_trace"] = True` và I2 được bỏ qua.

**Vì sao cần.** Lỗi điển hình của RRT\* là cập nhật chi phí sai khi rewire (quên cập nhật cây con), làm `best_cost` tăng hoặc `cost` lệch khỏi độ dài thật của `path`. I2 và I3 bắt các lỗi này **tự động trên mọi lần chạy**, không cần biết lời giải tối ưu. Hàm `check_result(result, problem)` trả về danh sách vi phạm, mỗi vi phạm mang nhãn I1/I2/I3; danh sách rỗng nghĩa là nhất quán.

**Mệnh đề 5 (độ phức tạp).** `check_result` chạy trong `O(k·d + |trace|)` thời gian và `O(k + |trace|)` bộ nhớ, với `k` là số điểm của `path`.

*Chứng minh.* Mỗi kiểm tra I1 là `O(1)`; I2 duyệt `trace` một lần (`np.diff` trên 4 mảng độ dài `|trace|`); I3 tính độ dài đường bằng một lần `np.diff` trên mảng `(k, d)` và hai khoảng cách `O(d)`. ∎

So với một lần `solve` (ít nhất `|trace|` lần cải thiện và `k − 1` cạnh đã được kiểm tra va chạm), chi phí này không đáng kể, nên có thể gọi cho **mọi** lần chạy.

### 2.3 Bộ kiểm tra va chạm

Mọi planner (kể cả OMPL qua callback) hỏi oracle qua `CollisionChecker(problem, delta)` (`src/sbp/env/collision.py`). Kiểm tra cạnh `a → b` dài `L`: lấy `k = max(1, ⌈L/δ⌉)`, bước `s = L/k ≤ δ`, kiểm tra các điểm `p_i = (1 − t_i)·a + t_i·b`, `t_i = i/k`, `i = 1..k`; `a` được giả định hợp lệ (trong planner cây, `a` là một đỉnh đã được kiểm tra). Đây là cách kiểm tra cạnh rời rạc thông dụng [LaValle 2006, §5.3.4]; phần dưới chứng minh nó bảo đảm gì và không bảo đảm gì. Trên đoạn thẳng, `p_i` nằm ở độ dài cung `i·s`; ký hiệu `p_0 = a`.

**Mệnh đề 6 (oracle trạng thái đúng định nghĩa).** `is_state_valid(x) = True ⇔ x ∈ X_free`.

*Chứng minh.* Theo §1, `x ∈ X_free ⇔ lo ≤ x ≤ hi` và `x ∉ B_j` với mọi `j`. Hộp đóng nên `x ∈ B_j ⇔ ∀l: LO_jl ≤ x_l ≤ HI_jl`. Mã tính đúng `bad = any_l(x_l < lo_l ∨ x_l > hi_l) ∨ any_j all_l(LO_jl ≤ x_l ≤ HI_jl)` và trả về `¬bad`. ∎

**Bổ đề 1 (điểm cuối chính xác).** Trong số học IEEE 754 với `a, b` hữu hạn, điểm `p_k` tính bằng `(1 − t)·a + t·b` tại `t = k/k` bằng đúng `b` từng bit; dạng `a + t·(b − a)` thì không.

*Chứng minh.* `k/k` là phép chia hai số nguyên dương nhỏ hơn `2^53`, kết quả `1` biểu diễn chính xác. Khi đó `1 − 1 = 0`, `0·a = ±0`, `1·b = b`, và `±0 + b = b` (bằng giá trị; nếu `b = 0` thì cùng là số không). Với dạng kia: `0.2 + (0.9 − 0.2)` cho `0.8999999999999999 ≠ 0.9` [Goldberg 1991]. ∎

Hệ quả: nếu `b ∉ X_free` (kể cả `b` nằm đúng trên mặt hộp) thì cạnh bị từ chối. Đây là lý do mã dùng dạng `(1 − t)·a + t·b`; với dạng `a + t·(b − a)`, một goal nằm sát mặt vật cản có thể được nhận là hợp lệ.

**Mệnh đề 7 (không từ chối sai).** Nếu đoạn `[a, b] ⊂ X_free` thì `is_motion_valid(a, b) = True`, với mọi `δ > 0`.

*Chứng minh.* Mỗi `p_i` là tổ hợp lồi của `a` và `b` nên thuộc đoạn `[a, b] ⊂ X_free`; theo Mệnh đề 6 mọi lần kiểm tra trả về hợp lệ. ∎

(Ở đây và trong Mệnh đề 8, `p_i` được xét như điểm chính xác; sai số làm tròn của `p_i` cỡ `10⁻¹⁴·‖b‖`, nhỏ hơn `δ` hàng chục bậc độ lớn.)

**Mệnh đề 8 (bỏ sót bị chặn).** Giả sử `a ∈ X_free` và `is_motion_valid(a, b) = True`. Khi đó:

- (a) với mọi hộp `B_j`, dây cung `[a, b] ∩ B_j` có độ dài `< s ≤ δ`;
- (b) với mọi `x ∈ [a, b]`: `dist(x, X_free) ≤ s/2 ≤ δ/2`.

*Chứng minh.* (a) Hộp và đoạn thẳng đều lồi nên giao của chúng là một đoạn; theo độ dài cung từ `a`, gọi nó là `[u₁, u₂] ⊂ [0, L]`. Vì `a ∉ B_j` nên `u₁ > 0`. Giả sử `u₂ − u₁ ≥ s`. Các điểm lưới `0, s, 2s, …, ks = L` cách đều `s` và phủ `[0, L]`, nên đoạn đóng `[u₁, u₂]` dài ít nhất `s` chứa một điểm lưới `i·s`; `i ≥ 1` vì `u₁ > 0`. Khi đó `p_i ∈ B_j`, kiểm tra thứ `i` thất bại và cạnh bị từ chối, mâu thuẫn. (b) Điểm `x` ở độ dài cung `u ∈ [0, L]` cách điểm lưới gần nhất `i·s` không quá `s/2`. Điểm `p_i` thuộc `X_free` (`i = 0` theo giả thiết, `i ≥ 1` vì cạnh được chấp nhận), nên `dist(x, X_free) ≤ ‖x − p_i‖ ≤ s/2`. ∎

**Hệ quả 2.**

- (i) **Không xuyên tường khi `δ ≤ w`.** Nếu cạnh được chấp nhận chứa hai điểm của `B_j` nằm trên hai mặt đối diện `x_l = LO_jl` và `x_l = HI_jl` thì dây cung dài ít nhất `w = HI_jl − LO_jl`; theo (a) phải có `w < s ≤ δ`. Vậy với `δ ≤ w`, không cạnh được chấp nhận nào đi xuyên qua bề dày `w`.
- (ii) **Cận dưới của chi phí khi kiểm tra rời rạc.** Gọi `B_j^{δ/2} = {x : LO_j + δ/2 < x < HI_j − δ/2}` (hộp mở co lại `δ/2` mỗi phía, có thể rỗng) và `c*_{δ/2}` là chi phí tối ưu của bài toán dùng các hộp này. Mọi đường mà planner ghép từ các cạnh được chấp nhận, xuất phát từ `x_start ∈ X_free`, có chi phí `c ≥ c*_{δ/2}`. Do `c*_{δ/2} ≤ c*`, gap tính theo `c*` có thể **âm**, nhưng không nhỏ hơn `(c*_{δ/2} − c*) / c*`.

*Chứng minh.* (i) đã nêu. (ii) Nếu `x` trên đường thuộc `B_j^{δ/2}` thì mọi điểm ngoài `B_j` cách `x` hơn `δ/2`; vì `X_free` nằm ngoài `B_j` nên `dist(x, X_free) > δ/2`, trái với Mệnh đề 8(b). Vậy đường né mọi `B_j^{δ/2}`, tức khả thi trong bài toán co lại, và `c ≥ c*_{δ/2}`. Bài toán co lại có vật cản nhỏ hơn nên tập đường khả thi lớn hơn, do đó `c*_{δ/2} ≤ c*`. ∎

Ý nghĩa cho bài: (a) không có `δ > 0` nào loại hết được việc cắt góc hộp (dây cung qua góc có thể ngắn tùy ý), nhưng phần cắt chỉ sâu tối đa `δ/2`; (b) quy tắc chọn `δ` đúng là `δ ≤ độ dày nhỏ nhất`: C1, C2, maze có tường dày ≥ 4 với `δ = 0.5`, C3 có cạnh hộp ≥ 10 với `δ = 1`, dư ít nhất 8 lần; (c) khi so với `c*` từ visibility graph (đường đi sát góc), một gap âm rất nhỏ không phải lỗi; kiểm tra đúng là `c ≥ c*_{δ/2}`.

**Mệnh đề 9 (đếm như kiểm tra tuần tự).** (a) `is_motion_valid` cộng vào `n_state_checks` đúng số lần gọi oracle của vòng lặp `for i = 1..k: if p_i ∉ X_free: return False`, và cộng 1 vào `n_motion_checks`. (b) `is_motion_valid_batch(A, B)` trả về cùng kết quả và cộng cùng giá trị vào hai bộ đếm như gọi `is_motion_valid(A[r], B[r])` lần lượt với `r = 1..n`.

*Chứng minh.* (a) Vòng lặp dừng ở chỉ số va chạm đầu `j` sau đúng `j` lần gọi, hoặc sau `k` lần nếu không có va chạm. Mã đánh giá theo khối liên tiếp `[s+1, s+c]` và dừng ở khối đầu tiên có điểm không hợp lệ, cộng `s + (vị trí đầu tiên trong khối) = j`; nếu không khối nào có va chạm thì cộng `k`. (b) Với cặp `r`, bản batch tính `t = idx/k_r` và `(1 − t)·A_r + t·B_r` bằng đúng các phép toán dấu phẩy động như bản đơn, nên các điểm trùng nhau từng bit và kết quả kiểm tra trùng nhau. Chỉ số va chạm đầu `j_r = min{i : p_i bad}` được tính bằng `minimum.reduceat` trên nhóm của cặp `r` (giá trị `k_r + 1` cho điểm hợp lệ), nên cặp hợp lệ ⇔ `j_r > k_r` và số check cộng thêm là `min(j_r, k_r)`, đúng như (a). Phép cộng giao hoán nên tổng hai bộ đếm bằng tổng của `n` lần gọi đơn. ∎

**Mệnh đề 10 (độ phức tạp).** Với `m` hộp: `is_state_valid` tốn `O(m·d)`; `is_motion_valid` tốn `O(k·m·d)` thời gian và `O(min(k, 4096)·m·d)` bộ nhớ phụ; `is_motion_valid_batch` tốn `O(N·m·d)` thời gian với `N = Σ_r k_r`.

*Chứng minh.* Mỗi điểm so với `2·m·d` cận (biên và hộp); các mảng tạm có kích thước (số điểm của khối) × `m` × `d`, khối tối đa 4096 điểm. Bản batch thêm các mảng chỉ số độ dài `N` và một lần `reduceat` `O(N)`. ∎

Lưu ý: số check được đếm là thước đo của **mô hình oracle**; còn thời gian chạy phụ thuộc cách cài. Trong một khối, bản vector hóa đánh giá cả những điểm sau va chạm đầu (tối đa 4096 điểm thừa) nên thời gian không tỉ lệ đúng với số check. Vì vậy bài so sánh planner theo cả thời gian lẫn số check.

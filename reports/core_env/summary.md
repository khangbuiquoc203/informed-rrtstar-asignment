# Nền chung: bài toán, kiểu dữ liệu và bộ kiểm tra va chạm — 2026-12-05, commit d0a3a77

> Mọi con số ở mục 0, 3 được sinh bởi `scripts/build_core_env_summary.py` từ `reports/core_env/tables/*.csv` (do `scripts/check_core_env.py` tạo ra). Mục 1–2 (lý thuyết, chứng minh) viết tay ở `reports/core_env/theory.md`; mục 6–7 (đề xuất chờ duyệt, tài liệu tham khảo) ở `reports/core_env/proposals.md`.

## 0. Cấu hình

Nguồn: `tables/run_info.csv` và cột cấu hình của các bảng ở mục 3; mã trong `src/sbp/core/types.py`, `scripts/check_core_env.py`.

- Python 3.11.0, numpy 2.4.6, Windows-10-10.0.26100-SP0; `SEED = 2026`.
- Mệnh đề 2: 20000 đường gấp khúc ngẫu nhiên mỗi số chiều d ∈ {2, 3, 4}, số đỉnh 2–12, đỉnh đều trong [0, 100]^d.
- Hệ quả 1: 100000 bộ ngẫu nhiên c_min ≤ c* ≤ c.
- Mệnh đề 4: bài toán [0, 100]^d không vật cản, start = 10·1, goal = 90·1; 13 loại lỗi cài vào kết quả nhất quán, 200 lần mỗi (loại lỗi, d).
- JSON: 300 kết quả mỗi (d, loại).
- Dung sai của `check_result`: `atol = 1e-6` (điểm đầu/cuối, thời gian; khớp ngưỡng đích của OMPL), `rtol = 1e-9` (chi phí so với độ dài đường).
- Bộ kiểm tra va chạm: bài toán [0, 100]^d với 25 hộp ngẫu nhiên. Mệnh đề 6: 20000 điểm mỗi d, trong đó 6000 điểm đặt đúng lên mặt / cạnh / góc hộp. Bổ đề 1: 100000 cặp mỗi d. Mệnh đề 9: 5000 cạnh mỗi d, `δ = 1`, độ dài đều trong [0, 30], đầu `a` trong X_free.
- Mệnh đề 7–8: 20000 cạnh mỗi (δ, d), δ ∈ {0.25, 0.5, 1, 2}; lời giải chính xác bằng phương pháp slab [Liang & Barsky 1984]. Hệ quả 2(i): tường dày w ∈ {1, 2, 4} chắn hết chiều cao, δ ∈ {0.5, 1, 2, 4}.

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

## 3. Kiểm chứng số

Nguồn: `tables/cmin_lower_bound.csv`, `tables/gap_upper_bound.csv`, `tables/check_result_faults.csv`, `tables/json_roundtrip.csv`. Tất cả do `scripts/check_core_env.py` sinh ra. Unit test tương ứng: `tests/test_types.py`.

### 3.1 Mệnh đề 2: độ dài ≥ c_min

| d | Số đường | min (độ dài − c_min) | min (độ dài / c_min) | median (độ dài / c_min) | Vi phạm |
|---|---|---|---|---|---|
| 2 | 20000 | 0 | 1 | 5.87958 | 0 |
| 3 | 20000 | 0 | 1 | 5.90231 | 0 |
| 4 | 20000 | 0 | 1 | 5.95978 | 0 |

Mô tả: trên 60000 đường gấp khúc, số vi phạm là 0; giá trị nhỏ nhất của `độ dài − c_min` là 0, đạt khi đường chỉ có một đoạn (dấu bằng của Mệnh đề 2). Median của `độ dài / c_min` cỡ 5.88, tức đường ngẫu nhiên dài hơn nhiều so với cận dưới; cận chỉ chặt với đường thẳng.

### 3.2 Hệ quả 1: gap theo c_min là cận trên

| Số bộ | min (gap theo c_min − gap theo c*) | median gap theo c_min | median gap theo c* | Vi phạm |
|---|---|---|---|---|
| 100000 | 5.12607e-06 | 0.33208 | 0.0690437 | 0 |

Mô tả: số vi phạm là 0 trên 100000 bộ. Với phân phối đã chọn, median gap theo c_min (0.332) lớn gấp khoảng 4.8 lần median gap thật (0.069): cận trên có thể lỏng, nên trên C3 chỉ dùng nó để so sánh tương đối giữa các planner.

### 3.3 Mệnh đề 4: `check_result` phát hiện lỗi

Ô = số lần `check_result` báo đúng nhãn bất biến / số lần thử (dòng đầu: số lần báo nhầm trên kết quả nhất quán).

| Trường hợp | Bất biến phải báo | d = 2 | d = 3 | d = 4 |
|---|---|---|---|---|
| consistent (no fault) | - | 0 / 400 báo động giả | 0 / 400 báo động giả | 0 / 400 báo động giả |
| t_first = inf while success | I1 | 200 / 200 | 200 / 200 | 200 / 200 |
| checks_first = -1 while success | I1 | 200 / 200 | 200 / 200 | 200 / 200 |
| cost = inf while success | I1 | 200 / 200 | 200 / 200 | 200 / 200 |
| empty path while success | I1 | 200 / 200 | 200 / 200 | 200 / 200 |
| checks_first > n_state_checks | I1 | 200 / 200 | 200 / 200 | 200 / 200 |
| trace time goes back | I2 | 200 / 200 | 200 / 200 | 200 / 200 |
| trace best_cost increases | I2 | 200 / 200 | 200 / 200 | 200 / 200 |
| trace last best_cost != cost | I2 | 200 / 200 | 200 / 200 | 200 / 200 |
| trace[0] != (t_first, checks_first) | I2 | 200 / 200 | 200 / 200 | 200 / 200 |
| path does not start at start | I3 | 200 / 200 | 200 / 200 | 200 / 200 |
| path does not end at goal | I3 | 200 / 200 | 200 / 200 | 200 / 200 |
| cost != path length | I3 | 200 / 200 | 200 / 200 | 200 / 200 |
| cost < c_min | I3 | 200 / 200 | 200 / 200 | 200 / 200 |

Mô tả: trên 7800 kết quả bị cài lỗi, `check_result` báo vi phạm 7800 lần, trong đó 7800 lần có đúng nhãn bất biến; trên 1200 kết quả nhất quán (thành công và thất bại) số lần báo nhầm là 0.

### 3.4 Lưu `Result` dạng JSON

| d | Loại | Số kết quả | JSON chuẩn (allow_nan=False) | Đi một vòng giữ nguyên |
|---|---|---|---|---|
| 2 | thành công | 300 | 300 | 300 |
| 2 | thất bại | 300 | 300 | 300 |
| 3 | thành công | 300 | 300 | 300 |
| 3 | thất bại | 300 | 300 | 300 |
| 4 | thành công | 300 | 300 | 300 |
| 4 | thất bại | 300 | 300 | 300 |

Mô tả: 1800 / 1800 bản ghi ghi được thành JSON chuẩn (không có `Infinity`/`NaN`), và 1800 / 1800 bản ghi đọc lại cho đúng dữ liệu ban đầu, kể cả lần thất bại (`t_first`, `cost` vô cực ghi là `null`).

Mục 3.5–3.11 kiểm bộ kiểm tra va chạm (`src/sbp/env/collision.py`, mục 2.3). Nguồn: `tables/state_reference.csv`, `endpoint_exact.csv`, `motion_count.csv`, `batch_equivalence.csv`, `discretization_error.csv`, `wall_crossing.csv`, `motion_timing.csv`. Unit test tương ứng: `tests/test_collision.py`.

### 3.5 Mệnh đề 6: kiểm tra trạng thái

| d | Số điểm | Trên mặt/cạnh/góc | Không hợp lệ (tham chiếu) | Lệch: `is_state_valid` | Lệch: bản vector hóa |
|---|---|---|---|---|---|
| 2 | 20000 | 6000 | 9936 | 0 | 0 |
| 3 | 20000 | 6000 | 6707 | 0 | 0 |
| 4 | 20000 | 6000 | 6095 | 0 | 0 |

Mô tả: so với vòng lặp `Box.contains` (hộp đóng), số điểm lệch là 0 với `is_state_valid` và 0 với bản vector hóa, trên 60000 điểm, trong đó 18000 điểm nằm đúng trên mặt, cạnh hoặc góc hộp (đều được tính là không hợp lệ: 18000 / 18000).

### 3.6 Bổ đề 1: điểm cuối chính xác

| d | Số cặp | Lệch khỏi b: `a + t·(b − a)` | Lệch khỏi b: `(1 − t)·a + t·b` |
|---|---|---|---|
| 2 | 100000 | 27371 | 0 |
| 3 | 100000 | 38289 | 0 |
| 4 | 100000 | 47608 | 0 |

Mô tả: dạng `a + t·(b − a)` tại `t = 1` lệch khỏi `b` ở 37.8% số cặp (tăng theo d vì có nhiều tọa độ hơn để lệch); dạng `(1 − t)·a + t·b` dùng trong mã lệch 0 lần. Lỗi D4 của đặc tả cũ vì vậy là thật, không phải giả thuyết.

### 3.7 Mệnh đề 9(a): đếm như kiểm tra tuần tự

| d | Số cạnh | Hợp lệ | Va chạm | k trung bình | Tổng state check | Lệch kết quả | Lệch bộ đếm |
|---|---|---|---|---|---|---|---|
| 2 | 5000 | 2916 | 2084 | 14.0 | 47834 | 0 | 0 |
| 3 | 5000 | 4545 | 455 | 14.1 | 66270 | 0 | 0 |
| 4 | 5000 | 4924 | 76 | 14.2 | 70284 | 0 | 0 |

Mô tả: so với vòng lặp tuần tự dừng ở va chạm đầu (gọi `is_state_valid` từng điểm), số lần lệch kết quả là 0 và lệch bộ đếm là 0 trên 15000 cạnh.

### 3.8 Mệnh đề 9(b): batch bằng tuần tự

| d | Số cặp | Hợp lệ | Lệch kết quả | State check (tuần tự / batch) | Motion check (tuần tự / batch) |
|---|---|---|---|---|---|
| 2 | 5000 | 3066 | 0 | 50309 / 50309 | 5000 / 5000 |
| 3 | 5000 | 4587 | 0 | 67176 / 67176 | 5000 / 5000 |
| 4 | 5000 | 4932 | 0 | 70887 / 70887 | 5000 / 5000 |

Mô tả: số cặp lệch kết quả là 0 / 15000; hai bộ đếm của bản batch bằng đúng bản tuần tự ở mọi d.

### 3.9 Mệnh đề 7–8: so với lời giải chính xác

| d | δ | Va chạm thật | Từ chối sai | Chấp nhận sai (tỉ lệ trong số va chạm) | max dây cung bị sót / s | max độ lấn / (s/2) |
|---|---|---|---|---|---|---|
| 2 | 0.25 | 7812 | 0 | 27 (0.35%) | 0.848 | 0.466 |
| 2 | 0.5 | 7768 | 0 | 52 (0.67%) | 0.890 | 0.538 |
| 2 | 1 | 7832 | 0 | 94 (1.20%) | 0.899 | 0.600 |
| 2 | 2 | 7846 | 0 | 180 (2.29%) | 0.855 | 0.604 |
| 3 | 0.25 | 1674 | 0 | 17 (1.02%) | 0.864 | 0.596 |
| 3 | 0.5 | 1735 | 0 | 24 (1.38%) | 0.802 | 0.552 |
| 3 | 1 | 1750 | 0 | 44 (2.51%) | 0.964 | 0.515 |
| 3 | 2 | 1623 | 0 | 91 (5.61%) | 0.955 | 0.639 |
| 4 | 0.25 | 258 | 0 | 7 (2.71%) | 0.939 | 0.633 |
| 4 | 0.5 | 265 | 0 | 3 (1.13%) | 0.505 | 0.309 |
| 4 | 1 | 273 | 0 | 15 (5.49%) | 0.868 | 0.478 |
| 4 | 2 | 255 | 0 | 21 (8.24%) | 0.708 | 0.322 |

Mô tả: số lần từ chối sai là 0 (Mệnh đề 7). Chấp nhận sai có xảy ra, chiếm 0.35–8.24% số cạnh va chạm thật, tăng theo δ. Đó là các cạnh cắt qua một góc hoặc một cạnh của hộp (dây cung đi vào và ra qua hai mặt kề nhau; đi qua hai mặt đối diện thì dây cung dài ít nhất bằng cạnh hộp ≥ 5 > s): dây cung bị sót dài nhất bằng 0.964·s (< s, Mệnh đề 8a) và độ lấn sâu nhất bằng 0.639·(s/2) (≤ s/2, Mệnh đề 8b). Cận `s/2` không bị vượt; với các mẫu này nó cũng không bị chạm tới.

### 3.10 Hệ quả 2(i): xuyên tường

| w | δ | δ ≤ w | Số cạnh xuyên tường | Được chấp nhận |
|---|---|---|---|---|
| 1 | 0.5 | có | 20000 | 0 (0.0%) |
| 1 | 1 | có | 20000 | 0 (0.0%) |
| 1 | 2 | không | 20000 | 3378 (16.9%) |
| 1 | 4 | không | 20000 | 9045 (45.2%) |
| 2 | 0.5 | có | 20000 | 0 (0.0%) |
| 2 | 1 | có | 20000 | 0 (0.0%) |
| 2 | 2 | có | 20000 | 0 (0.0%) |
| 2 | 4 | không | 20000 | 3443 (17.2%) |
| 4 | 0.5 | có | 20000 | 0 (0.0%) |
| 4 | 1 | có | 20000 | 0 (0.0%) |
| 4 | 2 | có | 20000 | 0 (0.0%) |
| 4 | 4 | có | 20000 | 0 (0.0%) |

Mô tả: khi `δ ≤ w`, số cạnh xuyên tường được chấp nhận là 0 (kể cả trường hợp `δ = w`). Khi `δ > w` đã có cạnh xuyên tường được chấp nhận (w = 1, δ = 2: 16.9%; w = 1, δ = 4: 45.2%; w = 2, δ = 4: 17.2%), nên điều kiện `δ ≤ w` là chặt. Với tham số môi trường theo thiết kế, C1, C2, maze (w ≥ 4, δ = 0.5) và C3 (w ≥ 10, δ = 1) thỏa điều kiện với dư ít nhất 8 lần; kiểm lại trên môi trường thật khi có bộ sinh môi trường.

### 3.11 Thời gian mỗi state check (phụ thuộc máy)

| d | Cách gọi | State check | Giây | µs / state check |
|---|---|---|---|---|
| 2 | sequential is_state_valid loop | 10051 | 0.249 | 24.74 |
| 2 | is_motion_valid | 10051 | 0.057 | 5.71 |
| 2 | is_motion_valid_batch | 10051 | 0.013 | 1.28 |
| 3 | sequential is_state_valid loop | 12990 | 0.323 | 24.88 |
| 3 | is_motion_valid | 12990 | 0.057 | 4.36 |
| 3 | is_motion_valid_batch | 12990 | 0.013 | 1.01 |
| 4 | sequential is_state_valid loop | 13524 | 0.371 | 27.42 |
| 4 | is_motion_valid | 13524 | 0.056 | 4.11 |
| 4 | is_motion_valid_batch | 13524 | 0.015 | 1.07 |

Mô tả: đây là số đo thời gian trên máy ở mục 0, chỉ để tham khảo. Cùng số state check, `is_motion_valid` nhanh hơn vòng lặp gọi `is_state_valid` từng điểm khoảng 4–7 lần, và `is_motion_valid_batch` nhanh hơn khoảng 19–26 lần. Vì vậy thời gian và số check là hai thước đo khác nhau (Mệnh đề 10); bài so sánh planner theo cả hai.

## 4. Bàn giao: kiểu dữ liệu chung và bộ kiểm tra va chạm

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

## 5. Giới hạn

- **`check_result` không kiểm tra va chạm.** I3 bảo đảm đường nối đúng start với goal và chi phí đúng bằng độ dài, nhưng không bảo đảm từng cạnh nằm trong `X_free`. Có thể kiểm lại từng cạnh bằng một `CollisionChecker` riêng (để không cộng vào bộ đếm của planner); việc này để runner quyết định.
- **Kiểm tra cạnh rời rạc có thể cắt góc hộp** (mục 3.9: một phần nhỏ số cạnh va chạm thật được chấp nhận, tăng theo δ), nhưng chỉ lấn sâu tối đa δ/2 (Mệnh đề 8). Không có δ nào loại hết được hiện tượng này; hệ quả là chi phí có thể nhỏ hơn `c*` một chút (Hệ quả 2(ii), đề xuất P7).
- **Thời gian chạy khác số check được đếm** (mục 3.11, Mệnh đề 10): bản vector hóa đánh giá cả những điểm sau va chạm đầu trong cùng một khối. Số check là thước đo của mô hình oracle; thời gian phụ thuộc cách cài và máy.
- **Mệnh đề 7–8 xét điểm kiểm tra chính xác**; điểm thật lệch cỡ `10⁻¹⁴` do làm tròn, nhỏ hơn δ hàng chục bậc. Các bảng ở mục 3.9 dùng số thực dấu phẩy động thật và vẫn khớp cận.
- **Kiểm chứng ở mục 3 dùng kết quả giả**, dựng để nhất quán rồi cài lỗi; nó cho thấy `check_result` phát hiện được các loại lỗi đã liệt kê, không chứng minh phát hiện mọi lỗi có thể có. Kiểm chứng trên kết quả thật đến khi runner gọi `check_result` cho mọi lần chạy (đề xuất P2).
- **Nhận xét 1 chỉ phác thảo** vì sao đích là điểm vẫn giữ completeness / optimality khi `x_goal` có khoảng trống; phát biểu đầy đủ thuộc phần từng planner.
- **Cận `c_min` có thể lỏng** khi phải đi vòng (mục 3.2), nên gap trên C3 là cận trên thô.
- **`Problem` không `frozen`** (giữ chữ ký đã thống nhất): mảng chỉ đọc nhưng trường vẫn gán lại được; dựa vào quy ước (đề xuất P5).

## 6. Đề xuất — chờ nhóm duyệt

> Phần này là **đề xuất**. Mọi con số được trích từ mục 3 ở trên (nguồn: `tables/*.csv`).

**P1 — Ghi vô cực là `null` (cho runner, phần thống kê).** `Result.to_dict` ghi `inf`/`nan` thành `null`; `Result.from_dict` đọc `null` thành `inf` cho `t_first` và `cost`. Mọi dòng JSONL vì vậy là JSON chuẩn (`json.dumps(..., allow_nan=False)` không lỗi, mục 3.4). Khi tổng hợp: lần thất bại có `success = false`, thời gian và chi phí là `∞` (không lấy trung bình; median chỉ có nghĩa khi success > 50%).

**P2 — Runner gọi `check_result` cho mọi lần chạy.** Trên dữ liệu giả, `check_result` bắt được mọi lỗi đã cài, đúng nhãn bất biến, và không báo động giả (mục 3.3). Đề xuất runner ghi thêm trường `violations` (danh sách chuỗi) vào mỗi dòng JSONL và in cảnh báo khi danh sách khác rỗng; bảng tổng hợp báo số lần chạy có vi phạm theo planner (kỳ vọng 0). Đây là kiểm chứng tính nhất quán trên **toàn bộ** các lần chạy thật, không chỉ trên vài ví dụ.

**P3 — Đích là điểm, `goal_radius = η`.** Mọi planner tự cài thử nối tới đúng `x_goal` khi đỉnh mới cách nó ≤ `goal_radius` (mặc định bằng bước steer `η`: 5 cho C1, C2; 10 cho C3); OMPL dùng `GoalState` ngưỡng 1e-6. `check_result` dùng `atol = 1e-6` cho điểm cuối vì vậy. Phần RRT\* / Informed RRT\* cần nêu Nhận xét 1 khi phát biểu completeness / optimality.

**P4 — Báo optimality gap trên C3 là cận trên.** Theo Hệ quả 1, gap so với `c_min` không nhỏ hơn gap thật (mục 3.2: không có vi phạm). Bảng kết quả C3 nên ghi rõ "gap so với c_min (cận trên của gap thật)".

**P5 — Coi `Problem` là bất biến.** Mảng đã chỉ đọc, nhưng các trường vẫn gán lại được (`Problem` không `frozen` để giữ đúng chữ ký đã thống nhất). Quy ước: không gán lại trường sau khi tạo; muốn biến thể thì tạo `Problem` mới.

**P6 — Giữ `δ = 0.5` (C1, C2, maze) và `δ = 1` (C3); quy tắc chọn là `δ ≤ độ dày nhỏ nhất`.** Theo Hệ quả 2(i), điều kiện đủ để không cạnh nào xuyên qua bề dày một vật cản là `δ ≤ w`; bảng ở mục 3.10 cho thấy điều kiện này chặt (khi `δ > w` đã có cạnh xuyên tường được chấp nhận). Quy tắc cũ "`δ ≤ ½ độ dày`" an toàn nhưng không cần thiết, và không quy tắc nào loại được việc cắt góc: phần cắt góc bị chặn bởi `δ/2` (Mệnh đề 8, mục 3.9). Các giá trị hiện tại dư ít nhất 8 lần, nên không cần đổi.

**P7 — Cho phép gap âm nhỏ trên C1, C2 và báo thêm `c*_{δ/2}` (cho phần thống kê).** Theo Hệ quả 2(ii), chi phí planner tìm được có thể nhỏ hơn `c*` của visibility graph, nhưng luôn ≥ `c*_{δ/2}` (visibility graph trên các hộp co lại `δ/2`). Đề xuất: tính cả hai; kiểm tra `c ≥ c*_{δ/2} − 1e-6` cho mọi lần chạy (vi phạm là lỗi cài đặt); gap báo theo `c*`, ghi chú rằng gap âm cỡ `(c*_{δ/2} − c*)/c*` là do kiểm tra rời rạc.

**P8 — Đối chiếu OMPL khi viết wrapper (QK5).** Callback validity của OMPL gọi `is_state_valid`, nên số check của OMPL được đếm cùng cách. Còn cần: (a) đặt độ phân giải sao cho OMPL kiểm tra cùng số điểm `⌈L/δ⌉` mỗi cạnh; (b) đối chiếu thứ tự kiểm tra của trình kiểm tra cạnh của OMPL (có thể kiểm tra điểm cuối trước). Nếu thứ tự khác, số check chỉ lệch trên các cạnh va chạm; ghi vào mục Giới hạn của phần baseline.

**Tóm tắt (để nhóm quyết):** `null` cho vô cực trong JSONL; runner gọi `check_result` cho mọi lần chạy và ghi `violations`; đích là điểm với `goal_radius = η`; gap trên C3 ghi là cận trên; giữ `δ` hiện tại với quy tắc `δ ≤ độ dày nhỏ nhất`; cho phép gap âm nhỏ và kiểm tra `c ≥ c*_{δ/2}`.

## 7. Tài liệu tham khảo

- Apostol, T. M. (1974). *Mathematical Analysis* (2nd ed.). Addison-Wesley. Chương 6: hàm có biến phân bị chặn và đường cong đo được độ dài.
- Goldberg, D. (1991). What every computer scientist should know about floating-point arithmetic. *ACM Computing Surveys*, 23(1), 5–48.
- Gammell, J. D., Srinivasa, S. S., & Barfoot, T. D. (2014). Informed RRT\*: Optimal sampling-based path planning focused via direct sampling of an admissible ellipsoidal heuristic. *IROS 2014*, 2997–3004. arXiv:1404.2334.
- Karaman, S., & Frazzoli, E. (2011). Sampling-based algorithms for optimal motion planning. *International Journal of Robotics Research*, 30(7), 846–894. arXiv:1105.1186.
- LaValle, S. M. (2006). *Planning Algorithms*. Cambridge University Press. §5.3.4: kiểm tra va chạm cho đoạn đường bằng lấy mẫu rời rạc.
- Liang, Y.-D., & Barsky, B. A. (1984). A new concept and method for line clipping. *ACM Transactions on Graphics*, 3(1), 1–22.

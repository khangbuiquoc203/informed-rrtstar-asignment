## 1. Bài toán hình thức (→ báo cáo mục 2)

> Phần 1–2 viết tay (`reports/core_env/theory.md`), chỉ chứa toán; không có con số thực nghiệm. Kết quả kiểm chứng số ở mục 3.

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

## 2. Kết quả của một lần chạy: đủ metric và tự kiểm (→ báo cáo mục 2, phần cài đặt)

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

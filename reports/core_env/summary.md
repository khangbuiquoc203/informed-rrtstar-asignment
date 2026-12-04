# Nền chung: bài toán và kiểu dữ liệu — 2026-12-04, commit 9bbd038

> Mọi con số ở mục 0, 3 được sinh bởi `scripts/build_core_env_summary.py` từ `reports/core_env/tables/*.csv` (do `scripts/check_core_env.py` tạo ra). Mục 1–2 (lý thuyết, chứng minh) viết tay ở `reports/core_env/theory.md`; mục 6–7 (đề xuất chờ duyệt, tài liệu tham khảo) ở `reports/core_env/proposals.md`.

## 0. Cấu hình

Nguồn: `tables/run_info.csv` và cột cấu hình của các bảng ở mục 3; mã trong `src/sbp/core/types.py`, `scripts/check_core_env.py`.

- Python 3.11.0, numpy 2.4.6, Windows-10-10.0.26100-SP0; `SEED = 2026`.
- Mệnh đề 2: 20000 đường gấp khúc ngẫu nhiên mỗi số chiều d ∈ {2, 3, 4}, số đỉnh 2–12, đỉnh đều trong [0, 100]^d.
- Hệ quả 1: 100000 bộ ngẫu nhiên c_min ≤ c* ≤ c.
- Mệnh đề 4: bài toán [0, 100]^d không vật cản, start = 10·1, goal = 90·1; 13 loại lỗi cài vào kết quả nhất quán, 200 lần mỗi (loại lỗi, d).
- JSON: 300 kết quả mỗi (d, loại).
- Dung sai của `check_result`: `atol = 1e-6` (điểm đầu/cuối, thời gian; khớp ngưỡng đích của OMPL), `rtol = 1e-9` (chi phí so với độ dài đường).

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

## 4. Bàn giao: kiểu dữ liệu chung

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
- Chạy lại kiểm chứng: `python scripts/check_core_env.py` rồi `python scripts/build_core_env_summary.py`.

## 5. Giới hạn

- **`check_result` không kiểm tra va chạm.** I3 bảo đảm đường nối đúng start với goal và chi phí đúng bằng độ dài, nhưng không bảo đảm từng cạnh nằm trong `X_free`; việc đó cần `CollisionChecker` (phần collision checker bổ sung kiểm tra này).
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

**Tóm tắt (để nhóm quyết):** `null` cho vô cực trong JSONL; runner gọi `check_result` cho mọi lần chạy và ghi `violations`; đích là điểm với `goal_radius = η`; gap trên C3 ghi là cận trên.

## 7. Tài liệu tham khảo

- Apostol, T. M. (1974). *Mathematical Analysis* (2nd ed.). Addison-Wesley. Chương 6: hàm có biến phân bị chặn và đường cong đo được độ dài.
- Gammell, J. D., Srinivasa, S. S., & Barfoot, T. D. (2014). Informed RRT\*: Optimal sampling-based path planning focused via direct sampling of an admissible ellipsoidal heuristic. *IROS 2014*, 2997–3004. arXiv:1404.2334.
- Karaman, S., & Frazzoli, E. (2011). Sampling-based algorithms for optimal motion planning. *International Journal of Robotics Research*, 30(7), 846–894. arXiv:1105.1186.

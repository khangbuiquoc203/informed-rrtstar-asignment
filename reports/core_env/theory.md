## 1. Bài toán hình thức (→ báo cáo mục 2)

> Phần 1–2 viết tay (`reports/core_env/theory.md`), chỉ chứa toán; không có con số thực nghiệm. Kết quả kiểm chứng số ở mục 3. Giải thích từng bước cho người đọc chỉ cần hình học cơ bản: `docs/prove_core_env_step_by_step.md`.

**Ký hiệu.** Không gian cấu hình `X = [lo, hi] ⊂ ℝ^d`, `d ∈ {2, 3, 4}`. Vật cản `X_obs = ∪_{j=1}^{m} B_j`, mỗi `B_j = {x : lo_j ≤ x ≤ hi_j}` là hộp trục song song **đóng**. `X_free = X \ X_obs`. Điểm đầu `x_start`, điểm đích `x_goal`. Một **đường khả thi** là ánh xạ liên tục `σ: [0, 1] → X_free` với `σ(0) = x_start`, `σ(1) = x_goal`; tập các đường khả thi là `Σ`. Chi phí `c(σ)` là độ dài Euclid của `σ`. Ký hiệu `c_min = ‖x_goal − x_start‖` và `c* = inf_{σ ∈ Σ} c(σ)`.

**Bài toán.** Cho `(X, X_obs, x_start, x_goal)` và ngân sách (thời gian `T` hoặc số mẫu `n`), tìm `σ ∈ Σ` với `c(σ)` nhỏ; planner anytime trả về chuỗi chi phí giảm dần theo thời gian. **Mô hình oracle:** planner không biết `X_obs` dạng tường minh, chỉ được hỏi "`x` có thuộc `X_free` không" (một *state check*); số lần hỏi là thước đo chi phí độc lập ngôn ngữ cài đặt.

### 1.1 Biểu diễn trong mã

**Mệnh đề 1 (biểu diễn đủ).** Mỗi thành phần của bài toán ứng với đúng một phần của `Problem` (`src/sbp/core/types.py`):

| Thành phần | Trong mã |
|---|---|
| `X = [lo, hi]` | `Problem.lo`, `Problem.hi`, `Problem.dim` |
| `X_obs = ∪ B_j` (hộp đóng) | `Problem.obstacles: tuple[Box, ...]`, `Box.contains` (mép tính là bên trong), `Problem.obstacle_arrays()` |
| `x_start`, `x_goal` | `Problem.start`, `Problem.goal` |
| vùng đích | điểm `goal` + bán kính thử nối `goal_radius` (Nhận xét 1) |
| `c(σ)` | độ dài đường gấp khúc `Result.path` |
| ngân sách | `Planner.solve(time_budget, max_samples)` |
| tái lập | `Problem.seed`, `Problem.meta`; `rng` truyền vào planner |

*Chứng minh.* Theo cách xây dựng. `X_free` được xác định hoàn toàn bởi `(lo, hi, obstacles)`: `x ∈ X_free ⇔ lo ≤ x ≤ hi` và `x ∉ B_j` với mọi `j`. Oracle (`CollisionChecker`) đọc ba trường đó **một lần** khi được tạo, qua `lo`, `hi` và `obstacle_arrays()`; `obstacle_arrays()` dựng từ `obstacles` cũng một lần, trong `__post_init__`. Vì vậy mệnh đề "hai `Problem` bằng nhau (`==`, so theo tọa độ) cho cùng một oracle" chỉ đúng nếu không gì trong ba trường đó đổi được sau khi tạo. Điều này được bảo đảm bởi bốn lớp: (i) `Problem` và `Box` là dataclass `frozen`, nên gán lại trường báo `FrozenInstanceError`; (ii) `obstacles` lưu thành `tuple`, nên không thêm, bớt hay thay phần tử được; (iii) mọi mảng là bản sao có bộ nhớ là một đối tượng `bytes` (bất biến trong Python), nên không ghi được vào phần tử, và numpy từ chối bật lại cờ ghi (`setflags(write=True)`) trên bộ nhớ chỉ đọc mà mảng không sở hữu. Cờ chỉ đọc thông thường không đủ: trên mảng tự sở hữu bộ nhớ, `setflags(write=True)` bật lại được. (iv) `pickle` và `deepcopy` (ví dụ runner gửi bài toán sang tiến trình con) tạo lại `Box` và `Problem` qua constructor; cách mặc định sẽ khôi phục mảng thường, ghi được, và bỏ qua bước kiểm tra. Do đó giá trị `==` so sánh và giá trị oracle đọc là một, từ lúc tạo tới hết. `meta` không đi vào oracle. ∎

*Phạm vi.* Bốn lớp trên chặn sửa **nhầm**, không chặn sửa **cố ý**: `object.__setattr__` vẫn vượt được `frozen`. Một planner hay runner viết bình thường không có lý do gọi nó.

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

- **I1 (cờ thành công nhất quán).** `success ⇔ t_first < ∞ ⇔ checks_first ≥ 0 ⇔ cost < ∞ ⇔ path có ≥ 2 điểm`; các bộ đếm không âm, riêng `n_samples ≥ −1` (−1 nghĩa là không biết, như OMPL); `checks_first ≤ n_state_checks`; `0 ≤ t_first ≤ time_total`; `time_total` hữu hạn và `≥ 0`.
- **I2 (trace là bản ghi cải thiện).** Mọi thời gian và `best_cost` trong `trace` hữu hạn; thời gian và số check không giảm, `best_cost` giảm ngặt; dòng đầu là `(t_first, ·, checks_first, ·)`; dòng cuối có `best_cost = cost` và không vượt giá trị cuối: `t ≤ time_total`, số check `≤ n_state_checks`; `trace` rỗng khi thất bại. Số mẫu: hoặc **không biết ở mọi nơi** (`n_samples = −1` ở `Result` và ở mọi dòng), hoặc **biết ở mọi nơi** (mọi dòng `≥ 0`, không giảm, dòng cuối `≤ n_samples`).
- **I3 (đường là lời giải của bài toán).** `path[0] = x_start`, `path[−1] = x_goal`, độ dài `path` bằng `cost`, và `cost ≥ c_min`.

Định nghĩa các trường (docstring của `Result`): mọi thời gian đo bằng giây trên **cùng một đồng hồ, gốc là lúc bắt đầu `solve`**, `time_total` là thời lượng cả lần gọi; `n_samples` đếm **mọi** mẫu vòng lặp chính rút ra, kể cả mẫu bị loại; các bộ đếm là giá trị lúc kết thúc; mỗi dòng của `trace` là các đại lượng đó **tại lúc ghi**. Một planner hoặc đếm được số mẫu, hoặc không (OMPL không cho biết); đó là tính chất của planner, không đổi giữa lúc ghi trace và lúc ghi `Result`.

*Chứng minh.* I1: theo định nghĩa các trường (một lời giải được ghi nhận khi và chỉ khi có đường nối start với goal; thời điểm, số check và chi phí của nó được ghi cùng lúc; bộ đếm chỉ tăng). Thời gian đo từ gốc là lúc bắt đầu `solve` nên không âm, và lần gọi kết thúc sau một khoảng hữu hạn nên `time_total` hữu hạn. I2: theo định nghĩa của `trace` (thêm một dòng mỗi khi `best_cost` giảm, tại thời điểm và số check hiện tại, hai đại lượng không giảm theo thời gian); dòng đầu chính là lời giải đầu; dòng cuối là lần giảm cuối, bằng chi phí cuối. Mỗi dòng chụp lại thời gian, số mẫu và số check tại lúc ghi; ba đại lượng này chỉ tăng cho tới khi `solve` kết thúc, nên dòng cuối không vượt giá trị cuối. Số mẫu: nếu planner đếm được thì mọi dòng và `Result` ghi một số đếm, tức một số nguyên `≥ 0` không giảm; nếu không đếm được thì cả trace lẫn `Result` cùng ghi −1, vì việc đếm được hay không là của planner, không của từng dòng. Vậy trộn −1 với số đã biết, hoặc một giá trị `< −1`, không thể xảy ra với planner đúng. `best_cost` là độ dài một đường có các đỉnh đã qua `CollisionChecker`, mà bộ kiểm tra từ chối mọi trạng thái không hữu hạn (Mệnh đề 6, mục 2.3), nên `best_cost` hữu hạn; thời gian hữu hạn như ở I1. I3: theo Nhận xét 1 lời giải kết thúc đúng tại `x_goal`; chi phí của đường gấp khúc là tổng độ dài các cạnh; `cost ≥ c_min` theo Mệnh đề 2. ∎

Ngoại lệ: baseline OMPL RRTstar / InformedRRTstar có thể không cung cấp trace; khi đó `extra["no_trace"] = True` và I2 được bỏ qua.

**Nhận xét (giới hạn của phép so dòng cuối).** Sau lần cải thiện cuối, planner vẫn tiếp tục chạy, nên giữa dòng cuối và giá trị cuối chỉ có bất đẳng thức, không có đẳng thức. Một lỗi ghi sổ (ví dụ trace và `Result` đếm `n_samples` theo hai nghĩa khác nhau, hoặc đo thời gian từ hai gốc khác nhau) chỉ bị báo ở những lần chạy mà lần cải thiện cuối xảy ra đủ muộn. Vì lỗi ghi sổ có mặt ở **mọi** lần chạy, phép kiểm phát huy tác dụng trên cả tập 100 lần chạy, không phải trên từng lần: nếu mỗi lần bị báo với tỉ lệ q và các lần độc lập, xác suất ít nhất một lần bị báo là 1 − (1 − q)¹⁰⁰. Với lỗi nhỏ, q nhỏ và xác suất này có thể dưới một nửa (summary mục 3.3, phần "Độ nhạy của phép so dòng cuối"), nên đây là lưới an toàn, không thay cho việc đọc lại mã ghi sổ. Phần NaN thì khác: mọi phép so sánh với NaN đều sai, nên nếu không kiểm riêng tính hữu hạn thì một giá trị NaN làm các phép kiểm thứ tự im lặng; vì vậy I2 kiểm tính hữu hạn trước.

**Lưu dạng JSON.** `to_dict` ghi `inf` thành `null`, `−inf` và `nan` thành chuỗi `"-inf"`, `"nan"`; `from_dict` khôi phục đúng từng giá trị. Nhờ vậy `check_result` cho cùng kết luận trước khi ghi và sau khi đọc lại (summary mục 3.4); nếu ghi cả `nan` lẫn `inf` thành `null` thì một `nan` sẽ đọc lại thành `inf` và kết luận đổi theo. Vì `null` mang nghĩa `inf`, `from_dict` báo `TypeError` khi **thiếu** một trường thay vì coi nó là `inf`. Bộ đếm trong trace phải là số nguyên; số thực như `5.7` bị từ chối, không bị cắt im lặng thành `5`.

**Vì sao cần.** Lỗi điển hình của RRT\* là cập nhật chi phí sai khi rewire (quên cập nhật cây con), làm `best_cost` tăng hoặc `cost` lệch khỏi độ dài thật của `path`. I2 và I3 bắt các lỗi này **tự động trên mọi lần chạy**, không cần biết lời giải tối ưu. Hàm `check_result(result, problem)` trả về danh sách vi phạm, mỗi vi phạm mang nhãn I1/I2/I3; danh sách rỗng nghĩa là nhất quán.

**Mệnh đề 5 (độ phức tạp).** `check_result` chạy trong `O(k·d + |trace|)` thời gian và `O(k + |trace|)` bộ nhớ, với `k` là số điểm của `path`.

*Chứng minh.* Mỗi kiểm tra I1 là `O(1)`; I2 duyệt `trace` một lần (`np.diff` trên 4 mảng độ dài `|trace|`); I3 tính độ dài đường bằng một lần `np.diff` trên mảng `(k, d)` và hai khoảng cách `O(d)`. ∎

So với một lần `solve` (ít nhất `|trace|` lần cải thiện và `k − 1` cạnh đã được kiểm tra va chạm), chi phí này không đáng kể, nên có thể gọi cho **mọi** lần chạy.

### 2.3 Bộ kiểm tra va chạm

Mọi planner (kể cả OMPL qua callback) hỏi oracle qua `CollisionChecker(problem, delta)` (`src/sbp/env/collision.py`). Kiểm tra cạnh `a → b` dài `L`: lấy `k = max(1, ⌈L/δ⌉)`, bước `s = L/k ≤ δ`, kiểm tra các điểm `p_i = (1 − t_i)·a + t_i·b`, `t_i = i/k`, `i = 1..k`; `a` được giả định hợp lệ (trong planner cây, `a` là một đỉnh đã được kiểm tra). Đây là cách kiểm tra cạnh rời rạc thông dụng [LaValle 2006, §5.3.4]; phần dưới chứng minh nó bảo đảm gì và không bảo đảm gì. Trên đoạn thẳng, `p_i` nằm ở độ dài cung `i·s`; ký hiệu `p_0 = a`.

**Giới hạn số điểm.** Mã chỉ nhận `k ≤ 2^53` và báo `ValueError` nếu vượt (gồm cả `L/δ = ∞`, khi `b − a` tràn số). Lý do: mọi số nguyên tới `2^53` biểu diễn đúng trong float64, nên với `k ≤ 2^53` mọi chỉ số `i = 1..k` chuyển sang float không đổi, các `t_i = i/k` là `k` giá trị phân biệt và `t_k = 1` (Bổ đề 1). Quá `2^53` thì hai chỉ số kề nhau có thể thành cùng một float: 7 chỉ số liên tiếp ngay sau `2^53` chỉ cho 5 giá trị `t` khác nhau, tức có điểm bị bỏ và khoảng cách giữa hai điểm kiểm tra liên tiếp có thể vượt `δ` (Mệnh đề 7–8 không còn đúng). Quá `2^63` thì phép chuyển sang `int64` sai hẳn, ví dụ `δ = 10⁻³⁰⁰` cho `k = −2^63`: vòng kiểm tra không chạy lần nào, cạnh bị coi là hợp lệ và bộ đếm bị cộng một số âm. (Riêng phép `⌈·⌉` và phép chuyển của một float `≤ 2^63` thì vẫn chính xác; vấn đề nằm ở chỉ số `i`.) Mọi mệnh đề dưới đây giả định `1 ≤ k ≤ 2^53`. Ngưỡng này lớn hơn rất nhiều so với mọi cấu hình thật: kiểm tra `2^53` điểm đã mất hàng năm.

**Mệnh đề 6 (oracle trạng thái đúng định nghĩa).** Với `x` hữu hạn có đúng `d` tọa độ, `is_state_valid(x) = True ⇔ x ∈ X_free`; với `x` có tọa độ NaN, ±∞ hoặc sai số chiều, hàm báo `ValueError`.

*Chứng minh.* Theo §1, `x ∈ X_free ⇔ lo ≤ x ≤ hi` và `x ∉ B_j` với mọi `j`. Hộp đóng nên `x ∈ B_j ⇔ ∀l: LO_jl ≤ x_l ≤ HI_jl`. Mã tính đúng `bad = any_l(x_l < lo_l ∨ x_l > hi_l) ∨ any_j all_l(LO_jl ≤ x_l ≤ HI_jl)` và trả về `¬bad`. ∎

Phần "báo lỗi với `x` không hữu hạn" là cần thiết: mọi phép so sánh với NaN đều sai, nên công thức `bad` coi `(NaN, 5)` là hợp lệ kể cả khi một hộp phủ kín `X`. Nhờ phần này mọi đỉnh của cây hữu hạn (dùng trong I2, Mệnh đề 4).

**Bổ đề 1 (điểm cuối chính xác).** Trong số học IEEE 754 với `a, b` hữu hạn, điểm `p_k` tính bằng `(1 − t)·a + t·b` tại `t = k/k` bằng đúng `b` từng bit; dạng `a + t·(b − a)` thì không.

*Chứng minh.* `k/k` là phép chia hai số nguyên dương nhỏ hơn `2^53`, kết quả `1` biểu diễn chính xác. Khi đó `1 − 1 = 0`, `0·a = ±0`, `1·b = b`, và `±0 + b = b` (bằng giá trị; nếu `b = 0` thì cùng là số không). Với dạng kia: `0.2 + (0.9 − 0.2)` cho `0.8999999999999999 ≠ 0.9` [Goldberg 1991]. ∎

Hệ quả: nếu `b ∉ X_free` (kể cả `b` nằm đúng trên mặt hộp) thì cạnh bị từ chối. Vì vậy mọi đỉnh được thêm vào cây qua `is_motion_valid(a, b)` đều thật sự thuộc `X_free`; theo quy nạp trên thứ tự thêm đỉnh (gốc là `x_start ∈ X_free`), giả thiết "`a` hợp lệ" của Mệnh đề 8 đúng cho mọi cạnh về sau. Với dạng `a + t·(b − a)`, điểm được kiểm tra có thể lệch khỏi `b`, và một `b` nằm đúng trên mặt hộp có thể được nhận là hợp lệ.

**Mệnh đề 7 (không từ chối sai).** Nếu đoạn `[a, b] ⊂ X_free` thì `is_motion_valid(a, b) = True`, với mọi `δ > 0`.

*Chứng minh.* Mỗi `p_i` là tổ hợp lồi của `a` và `b` nên thuộc đoạn `[a, b] ⊂ X_free`; theo Mệnh đề 6 mọi lần kiểm tra trả về hợp lệ. ∎

(Ở đây và trong Mệnh đề 8, `p_i` được xét như điểm chính xác; sai số làm tròn của `p_i` cỡ `10⁻¹⁴·‖b‖`, nhỏ hơn `δ` hàng chục bậc độ lớn.)

**Mệnh đề 8 (bỏ sót bị chặn).** Giả sử `a ∈ X_free` và `is_motion_valid(a, b) = True`. Khi đó:

- (a) với mọi hộp `B_j`, dây cung `[a, b] ∩ B_j` có độ dài `< s ≤ δ`;
- (b) với mọi `x ∈ [a, b]`: `dist(x, X_free) ≤ s/2 ≤ δ/2`;
- (c) với mọi hộp `B_j` và mọi `x` thuộc dây cung `[a, b] ∩ B_j`: `dist(x, ℝ^d \ B_j) ≤ ℓ_j / 2`, với `ℓ_j < s` là độ dài dây cung đó.

*Chứng minh.* (a) Hộp và đoạn thẳng đều lồi nên giao của chúng là một đoạn; theo độ dài cung từ `a`, gọi nó là `[u₁, u₂] ⊂ [0, L]`. Vì `a ∉ B_j` nên `u₁ > 0`. Giả sử `u₂ − u₁ ≥ s`. Các điểm lưới `0, s, 2s, …, ks = L` cách đều `s` và phủ `[0, L]`, nên đoạn đóng `[u₁, u₂]` dài ít nhất `s` chứa một điểm lưới `i·s`; `i ≥ 1` vì `u₁ > 0`. Khi đó `p_i ∈ B_j`, kiểm tra thứ `i` thất bại và cạnh bị từ chối, mâu thuẫn. (b) Điểm `x` ở độ dài cung `u ∈ [0, L]` cách điểm lưới gần nhất `i·s` không quá `s/2`. Điểm `p_i` thuộc `X_free` (`i = 0` theo giả thiết, `i ≥ 1` vì cạnh được chấp nhận), nên `dist(x, X_free) ≤ ‖x − p_i‖ ≤ s/2`. (c) Theo (a), dây cung là đoạn `[u₁, u₂]` với `0 < u₁ ≤ u₂ < L` (`u₂ < L` vì `b ∉ B_j`). Các điểm của cạnh ngay trước `u₁` và ngay sau `u₂` nằm ngoài `B_j`, nên điểm `x` ở độ dài cung `u ∈ [u₁, u₂]` có `dist(x, ℝ^d \ B_j) ≤ min(u − u₁, u₂ − u) ≤ (u₂ − u₁)/2 = ℓ_j/2`. ∎

(c) chặt hơn (b) theo từng hộp: phần cắt góc sâu nhất cũng chỉ bằng nửa dây cung bị sót.

**Hệ quả 2.**

- (i) **Không xuyên tường khi `δ ≤ w`.** Nếu cạnh được chấp nhận chứa hai điểm của `B_j` nằm trên hai mặt đối diện `x_l = LO_jl` và `x_l = HI_jl` thì dây cung dài ít nhất `w = HI_jl − LO_jl`; theo (a) phải có `w < s ≤ δ`. Vậy với `δ ≤ w`, không cạnh được chấp nhận nào đi xuyên qua bề dày `w`.
- (ii) **Cận dưới của chi phí khi kiểm tra rời rạc.** Gọi `B_j^{δ/2} = {x : LO_j + δ/2 < x < HI_j − δ/2}` (hộp mở co lại `δ/2` mỗi phía, có thể rỗng) và `c*_{δ/2}` là chi phí tối ưu của bài toán dùng các hộp này. Mọi đường mà planner ghép từ các cạnh được chấp nhận, xuất phát từ `x_start ∈ X_free`, có chi phí `c ≥ c*_{δ/2}`. Do `c*_{δ/2} ≤ c*`, gap tính theo `c*` có thể **âm**, nhưng không nhỏ hơn `(c*_{δ/2} − c*) / c*`. Phát biểu này áp dụng cho đường mà mọi cạnh đã qua `is_motion_valid`, kể cả đường của OMPL: `OMPLPlanner` kiểm mọi cạnh qua `is_motion_valid` (`reports/ompl/theory.md`, Mệnh đề 1 và Hệ quả 1).

*Chứng minh.* (i) đã nêu. (ii) Nếu `x` trên đường thuộc `B_j^{δ/2}` thì mọi điểm ngoài `B_j` cách `x` hơn `δ/2`; vì `X_free` nằm ngoài `B_j` nên `dist(x, X_free) > δ/2`, trái với Mệnh đề 8(b). Vậy đường né mọi `B_j^{δ/2}`, tức khả thi trong bài toán co lại, và `c ≥ c*_{δ/2}`. Bài toán co lại có vật cản nhỏ hơn nên tập đường khả thi lớn hơn, do đó `c*_{δ/2} ≤ c*`. ∎

Ý nghĩa cho bài: (a) không có `δ > 0` nào loại hết được việc cắt góc hộp (dây cung qua góc có thể ngắn tùy ý), nhưng phần cắt chỉ sâu tối đa `δ/2`; (b) quy tắc chọn `δ` đúng là `δ ≤ độ dày nhỏ nhất`: C1, C2, maze có tường dày ≥ 4 với `δ = 0.5`, C3 có cạnh hộp ≥ 10 với `δ = 1`, dư ít nhất 8 lần; (c) khi so với `c*` từ visibility graph (đường đi sát góc), một gap âm rất nhỏ không phải lỗi; kiểm tra đúng là `c ≥ c*_{δ/2}`.

**Mệnh đề 9 (đếm như kiểm tra tuần tự).** (a) `is_motion_valid` cộng vào `n_state_checks` đúng số lần gọi oracle của vòng lặp `for i = 1..k: if p_i ∉ X_free: return False`, và cộng 1 vào `n_motion_checks`. (b) `is_motion_valid_batch(A, B)` trả về cùng kết quả và cộng cùng giá trị vào hai bộ đếm như gọi `is_motion_valid(A[r], B[r])` lần lượt với `r = 1..n`.

*Chứng minh.* (a) Vòng lặp dừng ở chỉ số va chạm đầu `j` sau đúng `j` lần gọi, hoặc sau `k` lần nếu không có va chạm. Mã đánh giá theo khối liên tiếp `[s+1, s+c]` và dừng ở khối đầu tiên có điểm không hợp lệ, cộng `s + (vị trí đầu tiên trong khối) = j`; nếu không khối nào có va chạm thì cộng `k`. (b) Trước hết, `k_r` trùng nhau: cả hai bản tính độ dài bằng cùng hàm `edge_lengths`, cộng bình phương theo đúng thứ tự tọa độ rồi lấy căn; nhân, cộng và căn bậc hai đều được làm tròn đúng theo IEEE 754, nên kết quả trùng nhau từng bit. (Không dùng `np.linalg.norm`: với mảng 1-D nó gọi BLAS `dot`, với mảng 2-D nó dùng phép rút gọn, và thứ tự cộng của hai cách phụ thuộc thư viện.) Sau đó bản batch tính `t = idx/k_r` và `(1 − t)·A_r + t·B_r` bằng đúng các phép toán như bản đơn, nên các điểm trùng nhau từng bit và kết quả kiểm tra trùng nhau. Việc chia các cặp thành nhóm (hoặc đưa một cặp rất dài qua đường đơn) không đổi giá trị nào. Chỉ số va chạm đầu `j_r = min{i : p_i bad}` được tính bằng `minimum.reduceat` trên nhóm của cặp `r` (giá trị `k_r + 1` cho điểm hợp lệ), nên cặp hợp lệ ⇔ `j_r > k_r` và số check cộng thêm là `min(j_r, k_r)`, đúng như (a). Phép cộng giao hoán nên tổng hai bộ đếm bằng tổng của `n` lần gọi đơn. ∎

**Mệnh đề 10 (độ phức tạp).** Với `m` hộp: `is_state_valid` tốn `O(m·d)`; `is_motion_valid` tốn `O(k·m·d)` thời gian và `O(min(k, 4096)·m·d)` bộ nhớ phụ; `is_motion_valid_batch` tốn `O(N·m·d)` thời gian với `N = Σ_r k_r`, và `O(min(N, 2^20)·d + 4096·m·d)` bộ nhớ phụ.

*Chứng minh.* Mỗi điểm so với `2·m·d` cận (biên và hộp); các mảng tạm có kích thước (số điểm của khối) × `m` × `d`, khối tối đa 4096 điểm. Bản batch xử lý các cặp theo nhóm liên tiếp có tổng tối đa `2^20` điểm; mỗi nhóm tạo các mảng điểm và chỉ số kích thước (số điểm của nhóm) × `d` và một lần `reduceat` tuyến tính. Một cặp có hơn `2^20` điểm đi theo đường đơn, bộ nhớ như `is_motion_valid`. ∎

Lưu ý: số check được đếm là thước đo của **mô hình oracle**; còn thời gian chạy phụ thuộc cách cài. Trong một khối, bản vector hóa đánh giá cả những điểm sau va chạm đầu (tối đa 4096 điểm thừa) nên thời gian không tỉ lệ đúng với số check. Vì vậy bài so sánh planner theo cả thời gian lẫn số check.

### 2.4 Môi trường thí nghiệm

Bốn lớp bài toán do `src/sbp/env/generators.py` sinh ra; tham số và danh sách instance ở `configs/envs.yaml`. Bước kiểm tra cạnh của từng lớp: `δ = 0.5` cho C1, C2 và maze, `δ = 1` cho C3. Mọi vật cản là hộp đóng.

| Lớp | Không gian | start → goal | Vật cản |
|---|---|---|---|
| C1 | `[0,100]²` | `(20,50) → (80,50)` | tường `x ∈ [48,52]` có một khe cao `h = 100·gap_ratio`, tâm khe `y_g`, `0 < gap_ratio ≤ 0.05` |
| C2 | `[−L/2, L/2]²`, `L = max(40·width_ratio, 48)` | `(−20,0) → (20,0)` | một hộp `[−w/2, w/2] × [−10, 10]`, `w ~ U[4,16]` |
| C3 | `[0,100]^d`, `d ∈ {3, 4}` | `10·𝟙 → 90·𝟙` | `m` hộp cạnh `U[a,b]` (d = 3: m = 30, `[10,30]`; d = 4: m = 40, `[15,40]`), nằm trọn trong không gian; bỏ hộp nới rộng 3 đơn vị mà chứa start hoặc goal |
| maze | `[0,100] × [0,60]` | `(10,30) → (90,30)` | `[26,30]×[0,47]`, `[48,52]×[13,60]`, `[70,74]×[0,47]` |

Tâm khe C1: rút `y_g ~ U[20, 80]`, rút lại chừng nào `y_g ∈ (42.5, 57.5) = 50 ± (h_max/2 + m)`, với `h_max = 5` và lề `m = 5`. Khoảng loại trừ không phụ thuộc `gap_ratio`.

**Mệnh đề 11 (tái lập, tên là định danh).** Mỗi hàm sinh là hàm tất định của `(tham số, seed)`. Với mọi instance hợp lệ `p`: `get_problem(p.name) == p`. Một tham số mà tên không biểu diễn đúng (ví dụ `gap_ratio = 0.025`, tên ghi `0.03`) bị từ chối.

*Chứng minh.* Mọi số ngẫu nhiên lấy từ `default_rng(seed)` tạo bên trong hàm (ước lượng thể tích C3 dùng luồng riêng `default_rng([seed, 1])`), theo một thứ tự rút cố định; không có trạng thái toàn cục, nên đầu ra chỉ phụ thuộc `(tham số, seed)`. Ở C3, hộp bị loại vẫn tiêu thụ đúng phần số của nó, nên thứ tự rút không phụ thuộc kết quả lọc. Tên ghi lớp, tham số và seed; hàm sinh kiểm `float(chuỗi trong tên) = tham số` trước khi dựng, nên đọc ngược tên cho lại đúng các đối số đã dùng, và `get_problem` gọi lại cùng hàm với cùng đối số. `get_problem` còn từ chối mọi tên khác với tên chuẩn của bài toán nó dựng (ví dụ seed viết `007`), nên hai tên khác nhau không thể cho cùng một bài toán theo hai cách viết. ∎

**Mệnh đề 12 (start và goal có khoảng trống).** Với mọi tham số hợp lệ và mọi seed, khoảng cách từ start và từ goal tới vật cản gần nhất và tới biên của `X` lớn hơn hoặc bằng `δ` của lớp. Do đó `B(x_goal, δ) ⊂ X_free`, tức giả thiết của Nhận xét 1 thỏa.

*Chứng minh.* Theo từng lớp:

- C1: tường gần nhất ở `x = 48` (từ start) hoặc `x = 52` (từ goal), cách 28; biên cách 20.
- C2: hộp nằm trong `|x| ≤ 8`, cách start và goal ít nhất 12; biên ở `|x| = L/2 ≥ 24`, cách ít nhất 4.
- C3: hộp được giữ thì hộp nới `[lo − 3, hi + 3]` không chứa start, tức có một tọa độ `l` với `x_l < lo_l − 3` hoặc `x_l > hi_l + 3`; khoảng cách Euclid tới hộp vì vậy lớn hơn 3. Biên cách 10.
- maze: tường gần nhất cách 16, biên cách 10.

Vậy khoảng trống ít nhất là 20 (C1), 4 (C2), hơn 3 (C3) và 10 (maze), đều lớn hơn `δ` của lớp (0.5 hoặc 1). Một điểm cách goal không quá `δ` thì nằm trong `X` và ngoài mọi hộp, nên `B(x_goal, δ) ⊂ X_free`. ∎

**Mệnh đề 13 (không xuyên vật cản).** Mọi vật cản có cạnh ngắn nhất lớn hơn hoặc bằng `δ` của lớp. Theo Hệ quả 2(i), không cạnh nào được `is_motion_valid` chấp nhận đi xuyên qua bề dày của một vật cản.

*Chứng minh.* C1: tường dày 4 theo `x`; hai đoạn tường cao `y_g − h/2 ≥ 20 − 2.5` và `100 − y_g − h/2 ≥ 17.5`. maze: ba tường dày 4, cao 47. C2: `w ≥ 4`, cao 20. C3: mọi cạnh `≥ a ≥ 10`. Cạnh ngắn nhất vì vậy là 4, 4, 4 và 10, đều lớn hơn hoặc bằng `δ`. Ở C3, hộp nằm trọn trong `X` (góc dưới `∈ [0, 100 − cạnh]`), nên phần hộp trong không gian chính là cả hộp; nếu cho hộp nhô ra ngoài biên thì phần còn lại trong `X` có thể mỏng tùy ý, và điều kiện của Hệ quả 2(i) không còn bảo đảm được. ∎

**Mệnh đề 14 (C1: đường tối ưu luôn phải bẻ góc).** Với mọi `gap_ratio ∈ (0, 0.05]` và mọi seed:
- (a) mép khe gần nhất cách đường `y = 50` ít nhất `7.5 − h/2 ≥ 5`;
- (b) đoạn thẳng start–goal va chạm, và `c* ≥ 2·√(28² + 5²) + 4 ≈ 60.89 > 60 = c_min`;
- (c) mỗi lần rút bị loại với xác suất `1/4`, nên số lần rút trung bình là `4/3` và vòng rút dừng với xác suất 1; `y_g` có phân bố đều trên `[20, 42.5] ∪ [57.5, 80]`;
- (d) hai đoạn tường đều khác rỗng.

*Chứng minh.* (a) `y_g ∉ (42.5, 57.5)` nên `|y_g − 50| ≥ 7.5`; khe là `(y_g − h/2, y_g + h/2)` với `h ≤ 5`, nên mép gần 50 nhất cách 50 ít nhất `7.5 − 2.5 = 5`. (b) Theo (a), `y = 50` không thuộc bao đóng của khe, nên điểm `(50, 50)` nằm trong một tường đóng; đoạn start–goal đi qua điểm đó. Xét một đường khả thi `σ`. Start có `x = 20 < 48` và goal có `x = 80 > 52`, nên theo tính liên tục có `t₁` nhỏ nhất với `σ(t₁)` nằm trên đường thẳng `x = 48`, có `t₂` lớn nhất với `σ(t₂)` nằm trên đường thẳng `x = 52`, và `t₁ < t₂`. Hai điểm này nằm trên mặt tường nhưng thuộc `X_free`, nên tung độ của chúng nằm trong khe; theo (a), `|y − 50| ≥ 5`. Đoạn `[0, t₁]` dài ít nhất `‖σ(t₁) − x_start‖ ≥ √(28² + 5²)`, đoạn `[t₂, 1]` dài ít nhất `‖x_goal − σ(t₂)‖ ≥ √(28² + 5²)`, còn đoạn `[t₁, t₂]` đi từ `x = 48` tới `x = 52` nên dài ít nhất 4. Ba đoạn không chồng nhau, nên `c(σ) ≥ 2·√(28² + 5²) + 4 ≈ 60.886`. Lấy cận dưới trên mọi đường khả thi được cận cho `c*`. Cận này không làm chặt hơn được nếu không dùng vị trí khe: khi mép khe gần 50 nhất cách 50 đúng 5 (ví dụ `y_g = 57.5`, `h = 5`), đường gấp khúc start → `(48, 55)` → `(52, 55)` → goal, lệch một chút vào trong khe, dài tiến tới đúng giá trị đó. (c) Khoảng bị loại dài 15 trên đoạn dài 60; số lần rút có phân bố hình học với tham số `3/4`; xác suất có điều kiện của mỗi tập con đo được của phần còn lại tỉ lệ với độ dài của nó. (d) `y_g ∈ [20, 80]` và `h/2 ≤ 2.5`, nên hai đoạn tường cao ít nhất 17.5. ∎

Công thức chính xác của `c*` cho C1, C2 và maze ở `reports/envs/theory.md` (Mệnh đề 3–5); Mệnh đề 14(b) chỉ cần cho thấy không instance C1 nào có `c* = c_min`, tức mọi instance đều đo đúng tác động của khe hẹp.

**Mệnh đề 15 (thiết kế có kiểm soát).** Với cùng seed, tâm khe `y_g` (C1) như nhau ở mọi `gap_ratio`, và bề rộng hộp `w` (C2) như nhau ở mọi `width_ratio`. Do đó dọc trục `gap_ratio` chỉ chiều cao khe thay đổi, và dọc trục `width_ratio` chỉ kích thước không gian thay đổi (start, goal và vật cản giữ nguyên).

*Chứng minh.* Vòng rút của `y_g` chỉ dùng `default_rng(seed)` và hai hằng số `42.5`, `57.5`; `gap_ratio` chỉ xuất hiện sau đó, khi dựng hai tường. `w` là số đầu tiên rút từ `default_rng(seed)`; `width_ratio` chỉ vào `L`. ∎

Trục số chiều của C3 không có tính chất này: d = 3 và d = 4 dùng số hộp và cỡ hộp khác nhau, chọn để tỷ lệ thể tích bị chiếm xấp xỉ nhau, nên hai số chiều được so ở cùng mật độ vật cản chứ không trên cùng một bản đồ.

*Phạm vi.* Không chứng minh được C3 luôn có lời giải: hộp ngẫu nhiên có thể chắn kín mọi đường. Vì vậy mỗi seed C3 trong `configs/envs.yaml` có một chứng chỉ khả thi chính xác, độc lập với mọi planner (`src/sbp/env/certificate.py`, `reports/envs/theory.md` Mệnh đề 1); seed nằm ngoài danh sách `validated` chưa được chứng nhận, và một planner thất bại trên các seed đó không tự động là lỗi của planner. Vùng đích của C2 ở `width_ratio = 1` (`L = 48`) lòi ra ngoài `X`: quả cầu bán kính 5 quanh `(20, 0)` vượt biên `x = 24` một đoạn 1; phần nằm ngoài là hình viên phân có diện tích `25·acos(0.8) − 4·3 ≈ 4.09`, tức khoảng 5.2% diện tích quả cầu. Điều này không làm đổi `c*` (c\* tính tới điểm goal, và đường tối ưu đi vào quả cầu tại `x ≤ 16.2`), không trái Mệnh đề 12 (goal cách biên 4 ≥ δ), và planner chỉ lấy mẫu trong `X` nên không sinh ra điểm nào ở phần lòi ra ngoài. Với `width_ratio ≥ 1.25`, quả cầu nằm trọn trong `X`. Vì vậy, ở Mệnh đề 15, "start, goal và vật cản giữ nguyên" vẫn đúng, chỉ phần vùng đích nằm trong `X` là khác ở tỷ lệ 1. Kiểm chứng số của Mệnh đề 11–14: mục 3.12–3.13 của `summary.md`; unit test: `tests/test_generators.py`.

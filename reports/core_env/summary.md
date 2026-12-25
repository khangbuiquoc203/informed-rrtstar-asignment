# Nền chung: bài toán, kiểu dữ liệu, bộ kiểm tra va chạm và môi trường — 2026-12-25, commit 0504a15

> Mọi con số ở mục 0, 3 được sinh bởi `scripts/build_core_env_summary.py` từ `reports/core_env/tables/*.csv` (do `scripts/check_core_env.py` tạo ra). Mục 1–2 (lý thuyết, chứng minh) viết tay ở `reports/core_env/theory.md`; mục 6–7 (quyết định thiết kế, tài liệu tham khảo) ở `reports/core_env/proposals.md`.

## 0. Cấu hình

Nguồn: `tables/run_info.csv` và cột cấu hình của các bảng ở mục 3; mã trong `src/sbp/core/types.py`, `scripts/check_core_env.py`.

- Python 3.11.0, numpy 2.4.6, Windows-10-10.0.26100-SP0; `SEED = 2026`.
- Mệnh đề 2: 20000 đường gấp khúc ngẫu nhiên mỗi số chiều d ∈ {2, 3, 4}, số đỉnh 2–12, đỉnh đều trong [0, 100]^d.
- Hệ quả 1: 100000 bộ ngẫu nhiên c_min ≤ c* ≤ c.
- Mệnh đề 4: bài toán [0, 100]^d không vật cản, start = 10·1, goal = 90·1; 34 loại lỗi (mỗi phép kiểm của I1–I3 có ít nhất một) cài vào kết quả nhất quán, 200 lần mỗi (loại lỗi, d).
- JSON: 300 kết quả mỗi (d, loại); loại "không hữu hạn" là kết quả thành công có một trường số thực (thời gian hoặc chi phí trong trace, `time_total`, `t_first`, `cost`, một tọa độ của `path`) bị đặt thành nan, inf hoặc −inf.
- Mỗi bảng dùng một luồng ngẫu nhiên riêng, seed `(SEED, số thứ tự bảng)`: thêm hay bớt trường hợp trong một bảng không làm đổi số của bảng khác.
- Dung sai của `check_result`: `atol = 1e-6` (điểm đầu/cuối, thời gian; khớp ngưỡng đích của OMPL), `rtol = 1e-9` (chi phí so với độ dài đường).
- Bộ kiểm tra va chạm: bài toán [0, 100]^d với 25 hộp ngẫu nhiên. Mệnh đề 6: 20000 điểm mỗi d, trong đó 6000 điểm đặt đúng lên mặt / cạnh / góc hộp. Bổ đề 1: 100000 cặp mỗi d. Mệnh đề 9: 5000 cạnh mỗi d, `δ = 1`, độ dài đều trong [0, 30], đầu `a` trong X_free.
- Mệnh đề 7–8: 20000 cạnh mỗi (δ, d), δ ∈ {0.25, 0.5, 1, 2}; lời giải chính xác bằng phương pháp slab [Liang & Barsky 1984]. Hệ quả 2(i): tường dày w ∈ {0, 1, 2, 4} chắn hết chiều cao, δ ∈ {0.5, 1, 2, 4}.
- Mệnh đề 9(b): batch chạy với nhóm mặc định 1048576 điểm và nhóm ép nhỏ 16 điểm; 20000 cạnh mỗi (d, δ) có độ dài đúng bằng bội của δ (δ ∈ {0.3, 0.5, 1}).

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

## 3. Kiểm chứng số

Nguồn: `tables/cmin_lower_bound.csv`, `tables/gap_upper_bound.csv`, `tables/check_result_faults.csv`, `tables/bookkeeping_faults.csv`, `tables/json_roundtrip.csv`. Tất cả do `scripts/check_core_env.py` sinh ra. Unit test tương ứng: `tests/test_types.py`.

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
| 100000 | 3.56099e-06 | 0.331727 | 0.0686442 | 0 |

Mô tả: số vi phạm là 0 trên 100000 bộ. Với phân phối đã chọn, median gap theo c_min (0.332) lớn gấp khoảng 4.8 lần median gap thật (0.069): cận trên có thể lỏng, nên trên C3 chỉ dùng nó để so sánh tương đối giữa các planner.

### 3.3 Mệnh đề 4: `check_result` phát hiện lỗi

Ô = số lần lỗi được báo bởi **đúng phép kiểm viết cho nó** (khớp phần đầu thông báo, ví dụ `I3: path starts at`) / số lần thử; dòng đầu: số lần báo nhầm trên kết quả nhất quán. Cột cuối: số lần **chỉ** phép kiểm đó báo, tức lỗi không cần phép kiểm khác bắt thay. Lỗi được cài sao cho các phần còn lại vẫn nhất quán: dời đầu / cuối đường thì chi phí và trace tính lại theo độ dài mới; lỗi ở dòng đầu hay dòng giữa của trace thì giữ nguyên dòng cuối và bộ đếm cuối.

| Trường hợp | Bất biến phải báo | d = 2 | d = 3 | d = 4 | Chỉ phép kiểm đó báo (mọi d) |
|---|---|---|---|---|---|
| consistent (no fault) | - | 0 / 400 báo động giả | 0 / 400 báo động giả | 0 / 400 báo động giả | – |
| t_first = inf while success | I1 | 200 / 200 | 200 / 200 | 200 / 200 | 0 / 600 |
| checks_first = -1 while success | I1 | 200 / 200 | 200 / 200 | 200 / 200 | 0 / 600 |
| cost = inf while success | I1 | 200 / 200 | 200 / 200 | 200 / 200 | 0 / 600 |
| empty path while success | I1 | 200 / 200 | 200 / 200 | 200 / 200 | 600 / 600 |
| checks_first > n_state_checks | I1 | 200 / 200 | 200 / 200 | 200 / 200 | 0 / 600 |
| negative counter | I1 | 200 / 200 | 200 / 200 | 200 / 200 | 600 / 600 |
| t_first > time_total | I1 | 200 / 200 | 200 / 200 | 200 / 200 | 0 / 600 |
| trace time goes back | I2 | 200 / 200 | 200 / 200 | 200 / 200 | 600 / 600 |
| trace check count goes back | I2 | 200 / 200 | 200 / 200 | 200 / 200 | 600 / 600 |
| trace best_cost increases | I2 | 200 / 200 | 200 / 200 | 200 / 200 | 600 / 600 |
| trace best_cost repeats | I2 | 200 / 200 | 200 / 200 | 200 / 200 | 600 / 600 |
| trace last best_cost != cost | I2 | 200 / 200 | 200 / 200 | 200 / 200 | 600 / 600 |
| trace[0] != (t_first, checks_first) | I2 | 200 / 200 | 200 / 200 | 200 / 200 | 600 / 600 |
| path does not start at start | I3 | 200 / 200 | 200 / 200 | 200 / 200 | 598 / 600 |
| path does not end at goal | I3 | 200 / 200 | 200 / 200 | 200 / 200 | 599 / 600 |
| cost != path length | I3 | 200 / 200 | 200 / 200 | 200 / 200 | 493 / 600 |
| cost < c_min | I3 | 200 / 200 | 200 / 200 | 200 / 200 | 0 / 600 |
| time_total = nan | I1 | 200 / 200 | 200 / 200 | 200 / 200 | 600 / 600 |
| time_total = inf | I1 | 200 / 200 | 200 / 200 | 200 / 200 | 600 / 600 |
| time_total < 0 (failure) | I1 | 200 / 200 | 200 / 200 | 200 / 200 | 600 / 600 |
| all times negative | I1 | 200 / 200 | 200 / 200 | 200 / 200 | 600 / 600 |
| trace time = nan, first row | I2 | 200 / 200 | 200 / 200 | 200 / 200 | 600 / 600 |
| trace time = nan, middle row | I2 | 200 / 200 | 200 / 200 | 200 / 200 | 600 / 600 |
| trace best_cost = nan, middle row | I2 | 200 / 200 | 200 / 200 | 200 / 200 | 600 / 600 |
| trace best_cost = inf, first row | I2 | 200 / 200 | 200 / 200 | 200 / 200 | 600 / 600 |
| trace last t > time_total | I2 | 200 / 200 | 200 / 200 | 200 / 200 | 600 / 600 |
| trace last n_samples > n_samples | I2 | 200 / 200 | 200 / 200 | 200 / 200 | 600 / 600 |
| trace last checks > n_state_checks | I2 | 200 / 200 | 200 / 200 | 200 / 200 | 600 / 600 |
| n_samples < -1 | I1 | 200 / 200 | 200 / 200 | 200 / 200 | 600 / 600 |
| trace n_samples goes back | I2 | 200 / 200 | 200 / 200 | 200 / 200 | 600 / 600 |
| trace n_samples = -1 in one row, known elsewhere | I2 | 200 / 200 | 200 / 200 | 200 / 200 | 600 / 600 |
| trace n_samples known, Result n_samples = -1 | I2 | 200 / 200 | 200 / 200 | 200 / 200 | 600 / 600 |
| one known trace n_samples, rest -1 | I2 | 200 / 200 | 200 / 200 | 200 / 200 | 600 / 600 |
| one trace n_samples < -1, rest -1 | I2 | 200 / 200 | 200 / 200 | 200 / 200 | 600 / 600 |
| consistent, n_samples unknown (-1) | - | 0 / 200 báo động giả | 0 / 200 báo động giả | 0 / 200 báo động giả | – |

Mô tả: trên 20400 kết quả bị cài lỗi (34 loại), `check_result` báo vi phạm 20400 lần, trong đó 20400 lần có đúng nhãn bất biến và 20400 lần do đúng phép kiểm viết cho lỗi đó báo; trên 1800 kết quả nhất quán (thành công, thất bại, và thành công kiểu OMPL với `n_samples = -1` ở `Result` lẫn mọi dòng trace) số lần báo nhầm là 0. 25 loại chỉ bị đúng phép kiểm của nó báo trong mọi lần thử. 9 loại còn lại kéo theo vi phạm khác **do chính định nghĩa của lỗi**:

- `t_first = inf while success`: dòng đầu của trace vẫn ghi thời điểm hữu hạn nên `trace[0].t ≠ t_first`, và `inf > time_total`.
- `checks_first = -1 while success`: dòng đầu của trace vẫn ghi số check thật nên `trace[0].checks ≠ checks_first`.
- `cost = inf while success`: dòng cuối của trace và độ dài đường vẫn hữu hạn nên cả hai phép so với `cost` đều báo.
- `checks_first > n_state_checks`: khi có trace, `checks_first = trace[0].checks ≤ trace[-1].checks`, nên dòng cuối cũng vượt `n_state_checks`.
- `t_first > time_total`: khi có trace, `t_first = trace[0].t ≤ trace[-1].t`, nên dòng cuối cũng vượt `time_total`.
- `path does not start at start`: đường không xuất phát từ start có thể ngắn hơn c_min = ‖goal − start‖, khi đó phép kiểm `cost ≥ c_min` cũng báo.
- `path does not end at goal`: đường không kết thúc ở goal có thể ngắn hơn c_min, khi đó phép kiểm `cost ≥ c_min` cũng báo.
- `cost != path length`: chi phí bị nhân hệ số trong [0.5, 0.95] có thể xuống dưới c_min, khi đó phép kiểm `cost ≥ c_min` cũng báo.
- `cost < c_min`: độ dài đường ≥ c_min > cost, nên `cost` luôn khác độ dài đường.

#### Độ nhạy của phép so dòng cuối của trace

Nguồn: `tables/bookkeeping_faults.csv`. Một planner hai đoạn (rút w, nhận đường start → w → goal nếu hai cạnh hợp lệ) dùng `CollisionChecker` thật trên một bài toán 2-D có 12 hộp; thời gian là mô phỏng và tất định (tỉ lệ với số check và số mẫu). Mỗi biến thể chạy 200 seed; khoảng tin cậy chính xác Clopper–Pearson. Cột P giả định các lần chạy độc lập và dùng tỉ lệ đo được.

| Biến thể | Lỗi ghi sổ | Có lời giải | Bị báo | Khoảng tin cậy 95% của tỉ lệ bị báo | P(≥ 1 lần bị báo trong 100 lần chạy) | Phép kiểm báo |
|---|---|---|---|---|---|---|
| correct | trace and Result use the same counters and clock | 200 / 200 | 0 / 200 | 0.0–1.8% | 0% | – |
| two counters | Result.n_state_checks counts motion points only, trace counts every check | 200 / 200 | 8 / 200 | 1.7–7.7% | 98% | I2: trace[-1].checks (8) |
| time clipped to budget | time_total = min(elapsed, budget), trace times unclipped | 200 / 200 | 5 / 200 | 0.8–5.7% | 92% | I2: trace[-1].t (5) |
| two clocks (lệch 0.001 s) | trace timed from planner construction, time_total from the start of solve | 200 / 200 | 1 / 200 | 0.0–2.8% | 39% | I2: trace[-1].t (1) |
| two clocks (lệch 0.004 s) | trace timed from planner construction, time_total from the start of solve | 200 / 200 | 6 / 200 | 1.1–6.4% | 95% | I2: trace[-1].t (6) |
| two clocks (lệch 0.02 s) | trace timed from planner construction, time_total from the start of solve | 200 / 200 | 20 / 200 | 6.2–15.0% | > 99% | I2: trace[-1].t (20) |
| two meanings of n_samples | Result.n_samples counts accepted samples, trace counts every draw | 200 / 200 | 27 / 200 | 9.1–19.0% | > 99% | I2: trace[-1].n_samples (27) |

Mô tả: planner đúng bị báo 0 / 200 lần. Mỗi lỗi ghi sổ có mặt ở **mọi** lần chạy nhưng chỉ 0.5–13.5% số lần bị báo, vì dòng cuối chỉ bị chặn bởi bất đẳng thức: lỗi chỉ lộ khi lần cải thiện cuối xảy ra đủ muộn. Yếu nhất là `two clocks lệch 0.001 s`: xác suất ít nhất một lần bị báo trong 100 lần chạy chỉ khoảng 39%. Vì vậy phép kiểm này là lưới an toàn trên cả tập lần chạy, không thay cho việc đọc lại mã ghi sổ của planner; tỉ lệ đo ở đây thuộc về planner thử, với RRT\* thật cần đo lại.

### 3.4 Lưu `Result` dạng JSON

| d | Loại | Số kết quả | JSON chuẩn (allow_nan=False) | Đọc lại đúng từng giá trị | `check_result` cho cùng kết luận |
|---|---|---|---|---|---|
| 2 | thành công | 300 | 300 | 300 | 300 |
| 2 | thất bại | 300 | 300 | 300 | 300 |
| 2 | không hữu hạn | 300 | 300 | 300 | 300 |
| 3 | thành công | 300 | 300 | 300 | 300 |
| 3 | thất bại | 300 | 300 | 300 | 300 |
| 3 | không hữu hạn | 300 | 300 | 300 | 300 |
| 4 | thành công | 300 | 300 | 300 | 300 |
| 4 | thất bại | 300 | 300 | 300 | 300 |
| 4 | không hữu hạn | 300 | 300 | 300 | 300 |

Mô tả: 2700 / 2700 bản ghi ghi được thành JSON chuẩn (không có `Infinity`/`NaN`); 2700 / 2700 bản ghi đọc lại đúng từng giá trị (so từng trường, nan bằng nan), và 2700 / 2700 lần `check_result` cho cùng kết luận trước khi ghi và sau khi đọc lại. Quy ước: `inf` ghi là `null`, `-inf` và `nan` ghi là chuỗi `"-inf"`, `"nan"`. Phép so sánh dùng giá trị chứ không dùng `to_dict() == to_dict()`, vì cách sau coi `nan` và `inf` là như nhau nếu cả hai cùng được ghi thành `null`. Đường rỗng ghi là `[]` và đọc lại có shape (0, 0): `[]` không mang số chiều.

Mục 3.5–3.11 kiểm bộ kiểm tra va chạm (`src/sbp/env/collision.py`, mục 2.3). Nguồn: `tables/state_reference.csv`, `endpoint_exact.csv`, `motion_count.csv`, `batch_equivalence.csv`, `length_consistency.csv`, `discretization_error.csv`, `wall_crossing.csv`, `motion_timing.csv`. Unit test tương ứng: `tests/test_collision.py`.

### 3.5 Mệnh đề 6: kiểm tra trạng thái

| d | Số điểm | Trên mặt/cạnh/góc | Không hợp lệ (tham chiếu) | Lệch: `is_state_valid` | Lệch: bản vector hóa |
|---|---|---|---|---|---|
| 2 | 20000 | 6000 | 11001 | 0 | 0 |
| 3 | 20000 | 6000 | 6674 | 0 | 0 |
| 4 | 20000 | 6000 | 6066 | 0 | 0 |

Mô tả: so với vòng lặp `Box.contains` (hộp đóng), số điểm lệch là 0 với `is_state_valid` và 0 với bản vector hóa, trên 60000 điểm, trong đó 18000 điểm nằm đúng trên mặt, cạnh hoặc góc hộp (đều được tính là không hợp lệ: 18000 / 18000).

### 3.6 Bổ đề 1: điểm cuối chính xác

| d | Số cặp | Lệch khỏi b: `a + t·(b − a)` | Lệch khỏi b: `(1 − t)·a + t·b` |
|---|---|---|---|
| 2 | 100000 | 27499 | 0 |
| 3 | 100000 | 38111 | 0 |
| 4 | 100000 | 47617 | 0 |

Mô tả: dạng `a + t·(b − a)` tại `t = 1` lệch khỏi `b` ở 37.7% số cặp (tăng theo d vì có nhiều tọa độ hơn để lệch); dạng `(1 − t)·a + t·b` dùng trong mã lệch 0 lần. Vì vậy mã phải dùng dạng thứ hai; với dạng thứ nhất, điểm cuối được kiểm tra thường không phải `b`.

### 3.7 Mệnh đề 9(a): đếm như kiểm tra tuần tự

| d | Số cạnh | Hợp lệ | Va chạm | k trung bình | Tổng state check | Lệch kết quả | Lệch bộ đếm |
|---|---|---|---|---|---|---|---|
| 2 | 5000 | 3276 | 1724 | 14.2 | 52663 | 0 | 0 |
| 3 | 5000 | 4601 | 399 | 14.3 | 67462 | 0 | 0 |
| 4 | 5000 | 4922 | 78 | 14.3 | 70705 | 0 | 0 |

Mô tả: so với vòng lặp tuần tự dừng ở va chạm đầu (gọi `is_state_valid` từng điểm), số lần lệch kết quả là 0 và lệch bộ đếm là 0 trên 15000 cạnh.

### 3.8 Mệnh đề 9(b): batch bằng tuần tự

| d | Nhóm (điểm) | Số cặp | Cặp dài hơn nhóm | Hợp lệ | Lệch kết quả | State check (tuần tự / batch) | Motion check (tuần tự / batch) |
|---|---|---|---|---|---|---|---|
| 2 | 1048576 | 5000 | 0 | 2959 | 0 | 50551 / 50551 | 5000 / 5000 |
| 2 | 16 | 5000 | 2090 | 2959 | 0 | 50551 / 50551 | 5000 / 5000 |
| 3 | 1048576 | 5000 | 0 | 4542 | 0 | 68200 / 68200 | 5000 / 5000 |
| 3 | 16 | 5000 | 2129 | 4542 | 0 | 68200 / 68200 | 5000 / 5000 |
| 4 | 1048576 | 5000 | 0 | 4928 | 0 | 69979 / 69979 | 5000 / 5000 |
| 4 | 16 | 5000 | 2004 | 4928 | 0 | 69979 / 69979 | 5000 / 5000 |

Mô tả: số cặp lệch kết quả là 0 / 30000; hai bộ đếm của bản batch bằng đúng bản tuần tự ở mọi dòng, kể cả khi ép nhóm nhỏ để 6223 cặp đi qua đường xử lý cặp dài.

Độ dài cạnh trong bản đơn và bản batch (bước đầu của chứng minh Mệnh đề 9(b)):

| d | δ | Số cạnh | L/δ cách số nguyên < 1e-9 | `np.linalg.norm` 1-D ≠ 2-D (bit) | … làm k khác | `edge_lengths` 1-D ≠ 2-D (bit) | k đơn ≠ k batch |
|---|---|---|---|---|---|---|---|
| 2 | 0.3 | 20000 | 20000 | 0 | 0 | 0 | 0 |
| 2 | 0.5 | 20000 | 20000 | 0 | 0 | 0 | 0 |
| 2 | 1 | 20000 | 20000 | 0 | 0 | 0 | 0 |
| 3 | 0.3 | 20000 | 20000 | 0 | 0 | 0 | 0 |
| 3 | 0.5 | 20000 | 20000 | 0 | 0 | 0 | 0 |
| 3 | 1 | 20000 | 20000 | 0 | 0 | 0 | 0 |
| 4 | 0.3 | 20000 | 20000 | 0 | 0 | 0 | 0 |
| 4 | 0.5 | 20000 | 20000 | 0 | 0 | 0 | 0 |
| 4 | 1 | 20000 | 20000 | 0 | 0 | 0 | 0 |

Mô tả: mọi cạnh được dựng để `L/δ` sát một số nguyên, chỗ mà lệch một ulp của `L` sẽ đổi `k`. `edge_lengths` cho cùng giá trị từng bit ở bản 1-D và 2-D (0 lần lệch), và `k` của bản đơn và bản batch lệch 0 lần. Về `np.linalg.norm`: trên máy này hai cách gọi `np.linalg.norm` không lệch nhau lần nào, nên lỗi chỉ là khả năng phụ thuộc thư viện BLAS chứ chưa xảy ra ở đây; dùng `edge_lengths` là để chứng minh không phụ thuộc vào điều đó.

### 3.9 Mệnh đề 7–8: so với lời giải chính xác

| d | δ | Va chạm thật | Từ chối sai | Chấp nhận sai (tỉ lệ trong số va chạm) | max dây cung bị sót / s | max độ lấn / (s/2) | max độ lấn / (dây cung/2) |
|---|---|---|---|---|---|---|---|
| 2 | 0.25 | 8794 | 0 | 24 (0.27%) | 0.894 | 0.412 | 0.7071 |
| 2 | 0.5 | 8866 | 0 | 49 (0.55%) | 0.936 | 0.619 | 0.7070 |
| 2 | 1 | 8776 | 0 | 91 (1.04%) | 0.955 | 0.675 | 0.7071 |
| 2 | 2 | 8844 | 0 | 181 (2.05%) | 0.939 | 0.637 | 0.7071 |
| 3 | 0.25 | 1553 | 0 | 15 (0.97%) | 0.586 | 0.338 | 0.6765 |
| 3 | 0.5 | 1598 | 0 | 19 (1.19%) | 0.879 | 0.611 | 0.6950 |
| 3 | 1 | 1578 | 0 | 41 (2.60%) | 0.707 | 0.404 | 0.7068 |
| 3 | 2 | 1541 | 0 | 99 (6.42%) | 0.891 | 0.553 | 0.7067 |
| 4 | 0.25 | 316 | 0 | 6 (1.90%) | 0.609 | 0.259 | 0.6283 |
| 4 | 0.5 | 383 | 0 | 9 (2.35%) | 0.667 | 0.400 | 0.6311 |
| 4 | 1 | 305 | 0 | 9 (2.95%) | 0.866 | 0.553 | 0.6997 |
| 4 | 2 | 322 | 0 | 24 (7.45%) | 0.879 | 0.459 | 0.6882 |

Mô tả: số lần từ chối sai là 0 (Mệnh đề 7). Chấp nhận sai có xảy ra, chiếm 0.27–7.45% số cạnh va chạm thật, tăng theo δ ở mọi d. Đó là các cạnh cắt qua một góc hoặc một cạnh của hộp (dây cung đi vào và ra qua hai mặt kề nhau; đi qua hai mặt đối diện thì dây cung dài ít nhất bằng cạnh hộp ≥ 5 > s): dây cung bị sót dài nhất bằng 0.955·s (< s, Mệnh đề 8a), độ lấn sâu nhất bằng 0.675·(s/2) (≤ s/2, Mệnh đề 8b) và không vượt 0.7071 lần nửa dây cung bị sót (≤ 1, Mệnh đề 8c). Giá trị 0.7071 sát `1/√2 ≈ 0.7071`, đúng mức tính tay cho một dây cung cắt góc vuông giữa hai mặt kề nhau dưới góc 45° (docs, Nhận xét sau Mệnh đề 8).

### 3.10 Hệ quả 2(i): xuyên tường

| w | δ | δ ≤ w | Số cạnh xuyên tường | Được chấp nhận |
|---|---|---|---|---|
| 0 | 0.5 | không | 20000 | 20000 (100.0%) |
| 0 | 1 | không | 20000 | 20000 (100.0%) |
| 0 | 2 | không | 20000 | 20000 (100.0%) |
| 0 | 4 | không | 20000 | 20000 (100.0%) |
| 1 | 0.5 | có | 20000 | 0 (0.0%) |
| 1 | 1 | có | 20000 | 0 (0.0%) |
| 1 | 2 | không | 20000 | 3470 (17.3%) |
| 1 | 4 | không | 20000 | 9059 (45.3%) |
| 2 | 0.5 | có | 20000 | 0 (0.0%) |
| 2 | 1 | có | 20000 | 0 (0.0%) |
| 2 | 2 | có | 20000 | 0 (0.0%) |
| 2 | 4 | không | 20000 | 3377 (16.9%) |
| 4 | 0.5 | có | 20000 | 0 (0.0%) |
| 4 | 1 | có | 20000 | 0 (0.0%) |
| 4 | 2 | có | 20000 | 0 (0.0%) |
| 4 | 4 | có | 20000 | 0 (0.0%) |

Mô tả: khi `δ ≤ w`, số cạnh xuyên tường được chấp nhận là 0 (kể cả trường hợp `δ = w`). Khi `0 < w < δ` đã có cạnh xuyên tường được chấp nhận (w = 1, δ = 2: 17.3%; w = 1, δ = 4: 45.3%; w = 2, δ = 4: 16.9%), nên điều kiện `δ ≤ w` là chặt. Tường dày 0 (hộp có `lo = hi` trên một trục, `Box` cho phép) bị xuyên ở 100.0% số cạnh với mọi δ: không δ nào thỏa `δ ≤ w`, nên bộ sinh môi trường không được tạo hộp như vậy. Với tham số môi trường theo thiết kế, C1, C2, maze (w ≥ 4, δ = 0.5) và C3 (w ≥ 10, δ = 1) thỏa điều kiện với dư ít nhất 8 lần; mục 3.12 kiểm lại trên mọi instance thật.

### 3.11 Thời gian mỗi state check (phụ thuộc máy)

| d | Cách gọi | State check | Giây | µs / state check |
|---|---|---|---|---|
| 2 | sequential is_state_valid loop | 8944 | 0.262 | 29.31 |
| 2 | is_motion_valid | 8944 | 0.067 | 7.53 |
| 2 | is_motion_valid_batch | 8944 | 0.012 | 1.32 |
| 3 | sequential is_state_valid loop | 13716 | 0.410 | 29.91 |
| 3 | is_motion_valid | 13716 | 0.068 | 4.97 |
| 3 | is_motion_valid_batch | 13716 | 0.013 | 0.98 |
| 4 | sequential is_state_valid loop | 14309 | 0.364 | 25.47 |
| 4 | is_motion_valid | 14309 | 0.067 | 4.71 |
| 4 | is_motion_valid_batch | 14309 | 0.013 | 0.89 |

Mô tả: đây là số đo thời gian trên máy ở mục 0, chỉ để tham khảo. Cùng số state check, `is_motion_valid` nhanh hơn vòng lặp gọi `is_state_valid` từng điểm khoảng 4–6 lần, và `is_motion_valid_batch` nhanh hơn khoảng 22–30 lần. Thời gian của một state check phụ thuộc cách gọi, nên thời gian chạy và số check là hai thước đo khác nhau (Mệnh đề 10); bài so sánh planner theo cả hai. Bảng này đổi mỗi lần chạy lại script; các bảng khác cố định theo seed.


Mục 3.12–3.13 kiểm các môi trường (`src/sbp/env/generators.py`, `configs/envs.yaml`; mục 2.4). Nguồn: `tables/envs_validity.csv`, `envs_negative_controls.csv`. Unit test tương ứng: `tests/test_generators.py`. Mọi phép kiểm ở đây là hình học chính xác (khoảng cách Euclid tới hộp, giao đoạn–hộp theo phương pháp slab), không qua kiểm tra rời rạc.

### 3.12 Mệnh đề 11–14: mọi instance trong `configs/envs.yaml`

| Lớp | Instance | min bề dày / δ | min khoảng trống start | min khoảng trống goal | Đường thẳng bị chặn | Dựng lại từ tên đúng | Instance vi phạm |
|---|---|---|---|---|---|---|---|
| C1 | 60 | 8.00 | 20 | 20 | 60 / 60 | 60 / 60 | 0 |
| C2 | 90 | 10.06 | 4 | 4 | 90 / 90 | 90 / 90 | 0 |
| C3 | 40 | 10.01 | 3.13 | 4.83 | 40 / 40 | 40 / 40 | 0 |
| maze2d | 1 | 8.00 | 10 | 10 | 1 / 1 | 1 / 1 | 0 |

Mô tả: trên 191 instance (tập chỉnh tham số, tập báo cáo và maze), số instance vi phạm là 0. Bề dày nhỏ nhất của vật cản không dưới 8.0 lần δ (Mệnh đề 13); khoảng trống của start và goal tới vật cản và biên không dưới 3.13 (Mệnh đề 12, δ ≤ 1); mọi instance dựng lại đúng từ tên (Mệnh đề 11). Ở C1, đường thẳng start–goal bị chặn ở mọi instance, và tâm khe gần đường `y = 50` nhất cách 7.51 (≥ 7.5, Mệnh đề 14). Khoảng cách từ start/goal tới hộp gần nhất ở C3 lớn hơn 3, đúng luật lọc.

C3, tỷ lệ thể tích bị chiếm (ước lượng Monte Carlo trong `meta` của từng instance):

| d | Instance | Hộp giữ lại | Tỷ lệ bị chiếm | Trung bình | Sai số chuẩn lớn nhất | min khoảng cách start/goal tới hộp |
|---|---|---|---|---|---|---|
| 3 | 20 | 28–30 | 17.2–25.5% | 20.8% | 0.31% | 3.13 |
| 4 | 20 | 40–40 | 16.5–21.5% | 18.7% | 0.29% | 7.96 |

Mô tả: số liệu chỉ để mô tả các bản đồ; so với dự đoán giải tích: `reports/envs/summary.md`, mục 4.3.

### 3.13 Đối chứng âm

| Bản đồ cố ý sai | Lớp | δ | Vi phạm mong đợi | Phát hiện | Khớp |
|---|---|---|---|---|---|
| unbroken C1 instance | C1 | 0.5 | none | none | có |
| wall 0.4 thick, delta 0.5 | C1 | 0.5 | thickness | thickness | có |
| gap containing y = 50 | C1 | 0.5 | straight_line | straight_line | có |
| C3 box next to start (filter skipped) | C3 | 1 | c3_clearance | c3_clearance | có |
| C3 box sticking out of the space | C3 | 1 | thickness;inside | thickness;inside | có |
| start inside an obstacle | C2 | 0.5 | clearance | clearance | có |

Mô tả: cùng các phép kiểm của mục 3.12 chạy trên các bản đồ cố ý sai; 6 / 6 hàng cho đúng vi phạm mong đợi, kể cả bản đồ đúng (không báo nhầm). Vậy "0 vi phạm" ở mục 3.12 là kết quả của phép kiểm có khả năng phát hiện từng loại lỗi, không phải của phép kiểm không bao giờ báo.

## 4. Bàn giao: kiểu dữ liệu chung, bộ kiểm tra va chạm và môi trường

Code: `src/sbp/core/types.py` (chỉ dùng numpy). Mọi phần khác import từ đây.

```python
from sbp.core.types import Box, Problem, Result, Planner, check_result

b = Box([48, 0], [52, 40])                  # hộp đóng; ==, hash theo tọa độ; bất biến
p = Problem(name="demo", dim=2, lo=[0, 0], hi=[100, 100], start=[20, 50], goal=[80, 50],
            goal_radius=5.0, obstacles=[b], seed=0)   # frozen; obstacles lưu thành tuple
p.c_min                                     # 60.0: cận dưới của mọi chi phí
LO, HI = p.obstacle_arrays()                # (m, d), dùng cho kiểm tra va chạm vector hóa

d = result.to_dict()                        # JSON chuẩn: inf -> null
r = Result.from_dict(d)                     # bỏ qua khóa ngoài Result (config, host, ...)
violations = check_result(r, p)             # [] nếu nhất quán; mỗi phần tử có nhãn I1/I2/I3
```

- Planner: `__init__(problem, checker, rng, **params)`, `solve(time_budget=None, max_samples=None) -> Result`; thêm một dòng vào `trace` **mỗi khi** chi phí tốt nhất giảm.
- Baseline không có trace: đặt `extra["no_trace"] = True` để `check_result` bỏ qua I2.
- Không biết số mẫu (OMPL): ghi `n_samples = -1` ở `Result` **và** ở mọi dòng trace; trộn −1 với số đã biết bị báo vi phạm I2.
- `Problem` không sửa được sau khi tạo; muốn biến thể thì tạo `Problem` mới. `meta` chỉ chứa giá trị Python thuần (str, int, float, bool, None, list, dict), không chứa mảng numpy.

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

```python
import yaml
from sbp import config
from sbp.env.collision import CollisionChecker
from sbp.env.generators import get_problem, list_problems

delta = yaml.safe_load(open(config.CONFIG_DIR / "envs.yaml", encoding="utf-8"))["delta"]   # δ của từng lớp
for name in list_problems("report"):        # "tune" để chỉnh tham số; hai tập không giao nhau
    p = get_problem(name)                   # dựng lại đúng bài toán từ tên
    cc = CollisionChecker(p, delta[p.meta["cls"]])
```

- Tên instance: `C1_gap0.03_s100`, `C2_w2_s100`, `C3_d4_s100`, `maze2d`. Runner chỉ cần ghi tên vào JSONL; `get_problem(tên)` dựng lại đúng bài toán.
- δ của từng lớp chỉ ghi ở `configs/envs.yaml`; mọi vật cản dày ít nhất δ của lớp đó (Mệnh đề 13).
- C1: tâm khe không bao giờ nằm trong `(42.5, 57.5)`, nên đường tối ưu luôn phải đi qua khe và bẻ góc (Mệnh đề 14). Tâm khe chỉ phụ thuộc seed (Mệnh đề 15).
- C3: mọi seed trong `configs/envs.yaml` có chứng chỉ khả thi chính xác (`reports/envs/summary.md`, mục 4.1); `meta` có `occupancy`, `n_boxes_kept`.
- Chạy lại kiểm chứng: `python scripts/check_core_env.py` rồi `python scripts/build_core_env_summary.py`.

## 5. Giới hạn

- **`check_result` không kiểm tra va chạm.** I3 bảo đảm đường nối đúng start với goal và chi phí đúng bằng độ dài, nhưng không bảo đảm từng cạnh nằm trong `X_free`. Runner kiểm lại từng cạnh của lời giải bằng một `CollisionChecker` riêng (trường `path_valid`), để không cộng vào bộ đếm của planner.
- **Kiểm tra cạnh rời rạc có thể cắt góc hộp** (mục 3.9: một phần nhỏ số cạnh va chạm thật được chấp nhận, tăng theo δ), nhưng chỉ lấn sâu tối đa δ/2 (Mệnh đề 8). Không có δ nào loại hết được hiện tượng này; hệ quả là chi phí có thể nhỏ hơn `c*` một chút (Hệ quả 2(ii), quyết định P7).
- **Thời gian chạy khác số check được đếm** (mục 3.11, Mệnh đề 10): bản vector hóa đánh giá cả những điểm sau va chạm đầu trong cùng một khối. Số check là thước đo của mô hình oracle; thời gian phụ thuộc cách cài và máy.
- **Mệnh đề 7–8 xét điểm kiểm tra chính xác**; điểm thật lệch cỡ `10⁻¹⁴` do làm tròn, nhỏ hơn δ hàng chục bậc. Các bảng ở mục 3.9 dùng số thực dấu phẩy động thật và vẫn khớp cận.
- **Kiểm chứng ở mục 3 dùng kết quả giả**, dựng để nhất quán rồi cài lỗi; nó cho thấy `check_result` phát hiện được các loại lỗi đã liệt kê, không chứng minh phát hiện mọi lỗi có thể có. Trên kết quả thật, runner gọi `check_result` cho mọi lần chạy (quyết định P2); số vi phạm ở `reports/experiments/summary.md`.
- **Nhận xét 1 chỉ phác thảo** vì sao đích là điểm vẫn giữ completeness / optimality khi `x_goal` có khoảng trống; phát biểu đầy đủ thuộc phần từng planner.
- **Cận `c_min` có thể lỏng** khi phải đi vòng (mục 3.2), nên gap trên C3 là cận trên thô.
- **Khả thi của C3 chỉ biết cho các seed đã chứng nhận**: không chứng minh được hộp ngẫu nhiên luôn chừa đường đi (mục 2.4, Phạm vi). Mọi seed trong `configs/envs.yaml` có chứng chỉ (`reports/envs/summary.md`, mục 4.1); một seed C3 mới phải được chứng nhận trước khi dùng.
- **Vùng đích của C2 ở tỷ lệ 1 lòi ra ngoài bản đồ**: với `L = 48`, quả cầu đích bán kính 5 quanh `(20, 0)` vượt biên `x = 24` một đơn vị; 5.2% diện tích của nó nằm ngoài `X` (mục 2.4, Phạm vi). `c*` không đổi vì được tính tới điểm goal, và goal vẫn cách biên 4 ≥ δ nên Nhận xét 1 vẫn đúng. Từ tỷ lệ 2 trở lên, quả cầu đích nằm trọn trong `X`.
- **Khe hẹp nhất của C1 rộng hơn với planner kiểm tra rời rạc**: cạnh được chấp nhận có thể lấn vào tường tối đa δ/2 mỗi bên (Mệnh đề 8), nên với khe cao 2 và δ = 0.5, khe hiệu dụng có thể rộng tới 2.5. Chi phí khi đó vẫn không nhỏ hơn `c*_{δ/2}` (Hệ quả 2(ii)).
- **Bất biến của `Problem` chặn sửa nhầm, không chặn cố ý**: `object.__setattr__(p, ...)` vẫn vượt được `frozen`, và `meta` (dict) vẫn sửa được tại chỗ; `meta` không đi vào oracle nên không làm sai Mệnh đề 1, nhưng có đi vào `==`.

## 6. Quyết định thiết kế (P1–P9)

> Các quyết định rút ra từ mục 1–3 và nơi áp dụng trong mã. Mọi con số ở phần này được trích từ mục 3 (nguồn: `tables/*.csv`).

| # | Quyết định | Áp dụng ở |
|---|---|---|
| P1 | Vô cực ghi là `null` trong JSONL | `Result.to_dict`, `Result.from_dict` (`src/sbp/core/types.py`); `src/sbp/bench/runner.py` |
| P2 | Mọi lần chạy đều qua `check_result` | `src/sbp/bench/runner.py`: trường `violations`, `path_valid` |
| P3 | Đích là điểm; `goal_radius` bằng bước steer `η` | `src/sbp/env/generators.py`; `configs/main.yaml`, `configs/paper_repro.yaml` |
| P4 | Gap trên C3 là cận trên của gap thật | `reports/experiments/summary.md`; Mục 5.1 của báo cáo |
| P5 | `Problem` bất biến | `src/sbp/core/types.py` |
| P6 | `δ` không lớn hơn độ dày nhỏ nhất của vật cản | `configs/envs.yaml`; `tests/test_generators.py` |
| P7 | Chi phí có thể nhỏ hơn `c*` một chút; cận dưới đúng là `c*_{δ/2}` | `tests/test_cost_bound.py`; Mục 5.5 của báo cáo |
| P8 | OMPL kiểm tra cạnh bằng chính `CollisionChecker` | `src/sbp/baselines/ompl_planners.py`; `reports/ompl/summary.md` |
| P9 | `δ` của từng lớp chỉ ghi ở `configs/envs.yaml` | `src/sbp/bench/runner.py` |

**P1 — Ghi vô cực là `null`.** `Result.to_dict` ghi `inf` thành `null`, `-inf` và `nan` thành chuỗi `"-inf"`, `"nan"`; `Result.from_dict` khôi phục đúng từng giá trị. Mọi dòng JSONL vì vậy là JSON chuẩn (`json.dumps(..., allow_nan=False)` không lỗi), và `check_result` cho cùng kết luận trước khi ghi và sau khi đọc lại (mục 3.4). Một kết quả đúng không bao giờ chứa `nan` hay `-inf`; hai chuỗi này chỉ để một kết quả lỗi vẫn đọc lại được và vẫn bị `check_result` báo. Khi tổng hợp, lần thất bại có thời gian và chi phí bằng `∞`; phần thống kê dùng trung vị và hạng, không lấy trung bình.

**P2 — Runner gọi `check_result` cho mọi lần chạy.** Trên dữ liệu giả, `check_result` bắt được mọi lỗi đã cài, đúng nhãn bất biến, và không báo động giả (mục 3.3). Runner ghi danh sách vi phạm vào trường `violations` của mỗi dòng JSONL, và kiểm lại từng cạnh của lời giải bằng một checker mới (`path_valid`). Bảng tổng hợp đếm số lần chạy có vấn đề theo từng cặp (planner, instance), cột `invalid`: phép so dòng cuối của trace với giá trị cuối chỉ bắt một lỗi ghi sổ ở những lần chạy có lần cải thiện cuối đủ muộn (theory.md, Nhận xét sau Mệnh đề 4), nên một lỗi như vậy có thể chỉ hiện ra ở vài lần chạy. Chỉ cần một lần có vi phạm là đủ để biết có lỗi, còn 0 lần thì chưa chứng minh được là không có lỗi.

**P3 — Đích là điểm, `goal_radius = η`.** RRT\* và Informed RRT\* thử nối tới đúng `x_goal` khi đỉnh mới cách nó không quá `goal_radius` (5 cho C1, C2; 10 cho C3), bằng bước steer `η` của thí nghiệm chính và phần tái hiện; FCITLite lấy `x_goal` làm một đỉnh của đồ thị. `check_result` dùng `atol = 1e-6` cho điểm cuối vì OMPL nhận đích trong khoảng đó; wrapper đặt hai đầu mút của đường OMPL đúng bằng start và goal. Các phát biểu về completeness và optimality dựa vào Nhận xét 1.

**P4 — Gap trên C3 là cận trên.** Theo Hệ quả 1, gap so với `c_min` không nhỏ hơn gap thật (mục 3.2: không có vi phạm). Báo cáo nêu điều này ở định nghĩa của cost/ref (Mục 5.1); `reports/experiments/summary.md` ghi `c_min` ở từng dòng của C3.

**P5 — `Problem` bất biến.** Bản đầu của `Problem` chỉ có mảng chỉ đọc, và dựa vào quy ước "không sửa sau khi tạo". Quy ước đó không đủ: `p.obstacles.append(box)` chạy được, `CollisionChecker` không thấy vật cản mới, và hai `Problem` bằng nhau lại cho hai oracle khác nhau (Mệnh đề 1 sai). Vì vậy `Problem` là `frozen`, `obstacles` lưu thành `tuple` (vẫn nhận list khi tạo), mảng có bộ nhớ bất biến, `pickle`/`deepcopy` tạo lại qua constructor (bản sao ở tiến trình con cũng bất biến), và `meta` chỉ chứa giá trị Python thuần. Muốn biến thể thì tạo `Problem` mới. Planner không biết số mẫu ghi `n_samples = -1` ở `Result` **và** ở mọi dòng trace.

**P6 — `δ = 0.5` (C1, C2, maze) và `δ = 1` (C3); quy tắc chọn là `δ ≤ độ dày nhỏ nhất`.** Theo Hệ quả 2(i), điều kiện đủ để không cạnh nào xuyên qua bề dày một vật cản là `δ ≤ w`; bảng ở mục 3.10 cho thấy điều kiện này chặt (khi `δ > w` đã có cạnh xuyên tường được chấp nhận). Quy tắc "`δ ≤ ½ độ dày`" an toàn nhưng không cần thiết, và không quy tắc nào loại được việc cắt góc: phần cắt góc bị chặn bởi nửa dây cung bị sót, tức dưới `δ/2` (Mệnh đề 8, mục 3.9). Các giá trị đang dùng dư ít nhất 8 lần. Độ nhạy của kết quả theo `δ` được đo ở ablation A4 (`reports/ablation_delta/summary.md`).

**P7 — Gap âm nhỏ trên C1, C2 không phải lỗi; cận dưới đúng là `c*_{δ/2}`.** Theo Hệ quả 2(ii), chi phí của một đường mà mọi cạnh đã qua `is_motion_valid` có thể nhỏ hơn `c*`, nhưng luôn không nhỏ hơn `c*_{δ/2}`, chi phí tối ưu của bản đồ có các hộp co lại `δ/2` mỗi phía. Kết quả này áp dụng cho cả OMPL (`reports/ompl/theory.md`, Hệ quả 1). `tests/test_cost_bound.py` tính `c*_{δ/2}` bằng đồ thị tầm nhìn và kiểm `c ≥ c*_{δ/2} − 1e-6` cho mọi lần chạy đã commit trên bản đồ 2 chiều, của mọi planner; một vi phạm nghĩa là có lỗi trong planner, trong bộ kiểm tra va chạm hoặc trong chi phí được ghi. Gap vẫn báo theo `c*`.

**P8 — OMPL dùng chung phép kiểm tra cạnh.** Callback trạng thái của OMPL gọi `is_state_valid`, và mọi phép kiểm tra cạnh đi qua một `MotionValidator` gọi `is_motion_valid`. Vì vậy OMPL kiểm tra cùng `⌈L/δ⌉` điểm trên mỗi cạnh, theo cùng thứ tự, và số check được đếm theo cùng một định nghĩa (`reports/ompl/theory.md`, Mệnh đề 1; kiểm chứng ở `reports/ompl/summary.md`, mục 3.1). Validator mặc định của OMPL kiểm tra theo thứ tự khác, nên số check của nó lệch trên các cạnh va chạm (mục 3.2 của cùng file).

**P9 — Runner lấy δ từ `configs/envs.yaml`.** δ của từng lớp chỉ ghi ở một nơi, khóa `delta` của `configs/envs.yaml`; mọi vật cản của lớp dày ít nhất δ đó, nên không cạnh nào xuyên vật cản (Mệnh đề 13, mục 3.12). Runner tạo `CollisionChecker(p, delta)` theo khóa này, nên mọi planner dùng cùng δ trên cùng lớp. Chỉ ablation A4 đặt δ khác, vì đó là đại lượng nó khảo sát.

## 7. Tài liệu tham khảo

- Apostol, T. M. (1974). *Mathematical Analysis* (2nd ed.). Addison-Wesley. Chương 6: hàm có biến phân bị chặn và đường cong đo được độ dài.
- Goldberg, D. (1991). What every computer scientist should know about floating-point arithmetic. *ACM Computing Surveys*, 23(1), 5–48.
- Gammell, J. D., Srinivasa, S. S., & Barfoot, T. D. (2014). Informed RRT\*: Optimal sampling-based path planning focused via direct sampling of an admissible ellipsoidal heuristic. *IROS 2014*, 2997–3004. arXiv:1404.2334.
- Karaman, S., & Frazzoli, E. (2011). Sampling-based algorithms for optimal motion planning. *International Journal of Robotics Research*, 30(7), 846–894. arXiv:1105.1186.
- LaValle, S. M. (2006). *Planning Algorithms*. Cambridge University Press. §5.3.4: kiểm tra va chạm cho đoạn đường bằng lấy mẫu rời rạc.
- Liang, Y.-D., & Barsky, B. A. (1984). A new concept and method for line clipping. *ACM Transactions on Graphics*, 3(1), 1–22.

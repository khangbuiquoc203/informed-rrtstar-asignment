# Chứng minh lý thuyết nền chung (bài toán, kết quả một lần chạy, bộ kiểm tra va chạm), giải thích từng bước

> Tài liệu này giải thích lại phần chứng minh trong `reports/core_env/theory.md` cho người đọc chỉ cần hình học Euclid và đại số cơ bản (vector, chuẩn, bất đẳng thức tam giác). Kết quả kiểm chứng số nằm ở `reports/core_env/summary.md`, mục 3.
>
> Ký hiệu nhỏ trong câu chữ được viết bằng ký tự thường (ví dụ c_min, x_start, δ); công thức dài đặt trong khối `$$ … $$`. Số thứ tự Mệnh đề, Bổ đề, Hệ quả giữ đúng như trong `theory.md`.

## Mục lục

0. [Lộ trình: từng bước làm gì, vì sao cần, vì sao quan trọng](#0-lộ-trình-từng-bước-làm-gì-vì-sao-cần-vì-sao-quan-trọng)
1. [Bộ công cụ](#1-bộ-công-cụ)
2. [Bài toán: Mệnh đề 1, Nhận xét 1, Mệnh đề 2, Hệ quả 1](#2-bài-toán)
3. [Kết quả một lần chạy: Mệnh đề 3, 4, 5](#3-kết-quả-một-lần-chạy)
4. [Bộ kiểm tra va chạm: Mệnh đề 6–10, Bổ đề 1, Hệ quả 2](#4-bộ-kiểm-tra-va-chạm)
5. [Tổng kết: giả thiết nào dùng ở đâu](#5-tổng-kết-giả-thiết-nào-dùng-ở-đâu)

---

## 0. Lộ trình: từng bước làm gì, vì sao cần, vì sao quan trọng

### Bài toán

Không gian cấu hình là hộp X = [lo, hi] ⊂ ℝᵈ với d ∈ {2, 3, 4}. Vật cản là hợp của m hộp trục song song **đóng** B₁, …, B_m. Vùng tự do là

$$
X_{free} = X \setminus (B_1 \cup \dots \cup B_m)
$$

Cần tìm một đường liên tục σ từ x_start tới x_goal nằm trọn trong X_free, với độ dài c(σ) càng nhỏ càng tốt. Planner không thấy vật cản; nó chỉ được hỏi "điểm x có thuộc X_free không" (một *state check*). Số lần hỏi là thước đo chi phí không phụ thuộc ngôn ngữ cài đặt.

Chỉ để **chạy** RRT\* thì cần một hàm kiểm tra va chạm và vài trường dữ liệu là đủ. Các bước dưới đây trả lời những câu hỏi mà riêng việc chạy **không trả lời được**: dữ liệu có biểu diễn đúng bài toán không, optimality gap có tin được không, một kết quả sai thì có tự phát hiện được không, và bộ kiểm tra va chạm có đúng và đếm công bằng không.

### Các bước theo thứ tự

| Bước | Kết quả | Câu hỏi được trả lời | Vì sao cần | Dùng ở đâu |
|---|---|---|---|---|
| 0 | **Bộ công cụ** (Mục 1) | Cần những sự thật hình học / số học nào? | Mọi chứng minh sau dựa vào 6 công cụ này | Toàn bộ tài liệu |
| 1 | **Mệnh đề 1**: biểu diễn đủ | `Problem` có chứa đủ bài toán không? | Hai lần chạy cùng `Problem` phải là cùng bài toán | `src/sbp/core/types.py`; bộ sinh môi trường |
| 2 | **Nhận xét 1**: đích là điểm | Lý thuyết dùng vùng đích, mình dùng điểm, có sao không? | Giữ được completeness / optimality và ellipse informed có đúng hai tiêu điểm | Phần RRT\* và Informed RRT\* |
| 3 | **Mệnh đề 2**: c ≥ c_min | Có cận dưới nào cho mọi chi phí? | Không biết c\* (C3) vẫn có một cận dưới tính được | Ellipse informed; bất biến I3 |
| 4 | **Hệ quả 1**: gap theo c_min là cận trên | Báo gap theo c_min có nói quá tốt không? | Bảo đảm gap báo trên C3 không bao giờ đẹp hơn gap thật | Bảng kết quả C3 (quyết định P4) |
| 5 | **Mệnh đề 3**: đủ metric | `Result` có đủ để tính mọi metric đề yêu cầu? | Không phải chạy lại thí nghiệm khi cần thêm một bảng | Runner, phần thống kê |
| 6 | **Mệnh đề 4**: bất biến I1–I3 | Một kết quả sai có tự lộ ra không? | Bắt lỗi rewire, lỗi cập nhật chi phí, lỗi ghi sổ (trace và `Result` đếm khác nhau) và giá trị NaN trên mọi lần chạy, không cần biết c\* | `check_result`; runner (quyết định P2) |
| 7 | **Mệnh đề 5**: chi phí của `check_result` | Gọi kiểm tra cho mọi lần chạy có đắt không? | Nếu đắt thì chỉ kiểm được vài lần | Runner |
| 8 | **Mệnh đề 6**: oracle trạng thái đúng | `is_state_valid` có đúng định nghĩa X_free không? | Mọi planner đều dựa vào nó | `CollisionChecker` |
| 9 | **Bổ đề 1**: điểm cuối chính xác | Điểm cuối được kiểm tra có đúng là b không? | Goal sát vật cản không bị nhận nhầm là hợp lệ | `CollisionChecker.is_motion_valid` |
| 10 | **Mệnh đề 7**: không từ chối sai | Cạnh thật sự an toàn có bao giờ bị loại không? | Bảo đảm planner không mất lời giải vì bộ kiểm tra | Completeness của mọi planner |
| 11 | **Mệnh đề 8**: bỏ sót bị chặn (dây cung < δ, lấn ≤ nửa dây cung < δ/2) | Cạnh bị nhận nhầm thì sai đến đâu? | Kiểm tra rời rạc không thể chính xác; cần biết sai số tối đa | Chọn δ; đọc kết quả |
| 12 | **Hệ quả 2**: không xuyên tường, cận dưới c\*_{δ/2} | Chọn δ thế nào? Gap âm có phải lỗi không? | Cho quy tắc chọn δ và giải thích gap âm nhỏ | Bộ sinh môi trường; `configs/envs.yaml`, `tests/test_cost_bound.py` (quyết định P6, P7) |
| 13 | **Mệnh đề 9**: đếm như tuần tự, batch bằng tuần tự | Số check có so được giữa các planner không? | Vector hóa không được làm sai số check | RRT\*, Informed RRT\*, FCITLite, OMPL |
| 14 | **Mệnh đề 10**: độ phức tạp | Một lần kiểm tra cạnh tốn bao nhiêu? | Cho phân tích độ phức tạp của planner | Phần phân tích; profiling |

### Sơ đồ phụ thuộc

```
Bộ công cụ (Mục 1)
   │
   ├── Mệnh đề 1 (biểu diễn) ── Nhận xét 1 (đích là điểm)
   │
   ├── Công cụ 1, 2 ── Mệnh đề 2 (c ≥ c_min) ── Hệ quả 1 (gap là cận trên) → bảng C3
   │                         │
   │                         └──────────────┐
   ├── Mệnh đề 3 (đủ metric)                │
   ├── Mệnh đề 4 (I1, I2, I3) ←─────────────┘ (I3 dùng Mệnh đề 2; I2 dùng Công cụ 5 và Mệnh đề 6) ── Mệnh đề 5 (rẻ) → runner
   │
   └── Bộ kiểm tra va chạm
          Mệnh đề 6 (oracle đúng) ── Công cụ 5 ── Bổ đề 1 (điểm cuối chính xác)
                │
                ├── Mệnh đề 7 (không từ chối sai) → completeness của planner
                ├── Công cụ 3, 4, 6 ── Mệnh đề 8 (bỏ sót ≤ δ, lấn ≤ δ/2)
                │                            └── Hệ quả 2 (δ ≤ w; c ≥ c*_{δ/2}) → chọn δ, đọc gap
                └── Mệnh đề 9 (đếm tuần tự, batch) ── Mệnh đề 10 (độ phức tạp)
```

### Ba nhóm câu hỏi lớn

1. **Bài toán có được biểu diễn đúng, và gap có tin được không?** (Mệnh đề 1, 2, Nhận xét 1, Hệ quả 1) → phục vụ mục "phát biểu bài toán" của báo cáo và bảng kết quả C3.
2. **Một lần chạy có tự kiểm được không?** (Mệnh đề 3, 4, 5) → bảo đảm mọi con số trong bảng đến từ kết quả nhất quán.
3. **Bộ kiểm tra va chạm có đúng và đếm công bằng không?** (Mệnh đề 6–10, Bổ đề 1, Hệ quả 2) → bảo đảm so sánh theo số collision check là công bằng giữa các planner, và giải thích sai số của kiểm tra rời rạc.

---

## 1. Bộ công cụ

### Công cụ 1: bất đẳng thức tam giác cho đường gấp khúc

Với mọi điểm p₀, p₁, …, p_k:

$$
\sum_{i=0}^{k-1} \lVert p_{i+1} - p_i \rVert \;\ge\; \lVert p_k - p_0 \rVert
$$

**Vì sao cần:** là lõi của Mệnh đề 2 (c ≥ c_min).

**Chứng minh (quy nạp theo k).** k = 1: hai vế bằng nhau. Giả sử đúng với k − 1 đoạn. Khi đó

$$
\sum_{i=0}^{k-1} \lVert p_{i+1} - p_i \rVert = \sum_{i=0}^{k-2} \lVert p_{i+1} - p_i \rVert + \lVert p_k - p_{k-1} \rVert \;\ge\; \lVert p_{k-1} - p_0 \rVert + \lVert p_k - p_{k-1} \rVert \;\ge\; \lVert p_k - p_0 \rVert
$$

bước đầu theo giả thiết quy nạp, bước sau là bất đẳng thức tam giác thường cho ba điểm p₀, p_{k−1}, p_k. ∎

**Ví dụ.** p₀ = (0, 0), p₁ = (3, 4), p₂ = (6, 0): vế trái 5 + 5 = 10, vế phải 6. ✓

### Công cụ 2: độ dài đường cong là cận trên đúng của độ dài đường gấp khúc nội tiếp

Với đường cong liên tục σ: [0, 1] → ℝᵈ, chọn các mốc 0 = t₀ < t₁ < … < t_k = 1; đường gấp khúc qua σ(t₀), …, σ(t_k) gọi là *nội tiếp*. Định nghĩa độ dài:

$$
c(\sigma) = \sup_{0 = t_0 < \dots < t_k = 1} \; \sum_{i=0}^{k-1} \lVert \sigma(t_{i+1}) - \sigma(t_i) \rVert
$$

[Apostol 1974, §6.10–6.11]. Nếu cận trên đúng là +∞ thì đường không có độ dài hữu hạn.

**Vì sao cần:** để Mệnh đề 2 đúng cho **mọi** đường liên tục, không chỉ đường gấp khúc. Planner chỉ trả về đường gấp khúc, nhưng c\* được định nghĩa trên mọi đường.

### Công cụ 3: hộp và đoạn thẳng đều lồi, giao của chúng là một đoạn

Hộp đóng B = {x : lo ≤ x ≤ hi} là giao của 2d nửa không gian đóng {x_l ≥ lo_l} và {x_l ≤ hi_l}. Mỗi nửa không gian lồi, giao của các tập lồi là lồi, nên B lồi và đóng. Đoạn thẳng [a, b] cũng lồi và đóng. Giao của hai tập lồi đóng là tập lồi đóng; một tập lồi đóng nằm trên một đoạn thẳng thì là một đoạn con (có thể rỗng hoặc một điểm).

**Vì sao cần:** trong Mệnh đề 8, phần cạnh nằm trong một hộp là **một** khúc liên tục [u₁, u₂], không phải nhiều khúc rời nhau. Nhờ vậy chỉ cần nói về một độ dài dây cung.

### Công cụ 4: lưới đều bước s trên [0, L]

Cho L > 0, số nguyên k ≥ 1 và s = L/k. Các điểm lưới là 0, s, 2s, …, ks = L.

- (a) Mọi đoạn đóng [u₁, u₂] ⊂ [0, L] dài ít nhất s chứa một điểm lưới.
- (b) Mọi u ∈ [0, L] cách điểm lưới gần nhất không quá s/2.

**Chứng minh.** (a) Đặt i = ⌈u₁/s⌉. Khi đó i·s ≥ u₁ và i·s < u₁ + s ≤ u₂; vì i·s ≤ u₂ ≤ L nên i ≤ k. Vậy i·s là điểm lưới trong [u₁, u₂]. (b) Đặt i là số nguyên gần u/s nhất; vì 0 ≤ u/s ≤ k nên 0 ≤ i ≤ k và \|u − i·s\| = s·\|u/s − i\| ≤ s/2. ∎

**Ví dụ.** L = 3.3, δ = 0.5 ⇒ k = ⌈6.6⌉ = 7, s ≈ 0.471. Đoạn [1.0, 1.5] dài 0.5 ≥ s chứa điểm lưới 3s ≈ 1.414. ✓

**Vì sao cần:** (a) là lõi của Mệnh đề 8(a) (dây cung dài ≥ s thì bị bắt), (b) là lõi của Mệnh đề 8(b) (độ lấn ≤ s/2).

### Công cụ 5: số thực dấu phẩy động (IEEE 754)

Máy tính lưu số thực với 53 bit định trị; mỗi phép toán làm tròn kết quả về số biểu diễn được gần nhất. Hệ quả:

- Mỗi phép cộng, trừ, nhân, chia và căn bậc hai được **làm tròn đúng**: kết quả là số biểu diễn được gần giá trị thật nhất. Vì vậy cùng một dãy phép toán trên cùng dữ liệu luôn cho cùng kết quả từng bit. Ngược lại, đổi thứ tự cộng, ví dụ (x + y) + z so với x + (y + z), có thể cho kết quả khác.
- Các phép sau **chính xác**: 1 − 1 = 0, 0·x = 0 (dấu có thể âm), 1·x = x, 0 + x = x, k/k = 1 với số nguyên dương k < 2⁵³.
- Mọi phép so sánh với NaN ("không phải số") đều cho **sai**: NaN < 1, NaN > 1, NaN = NaN đều sai. Một phép kiểm viết dạng "báo lỗi nếu x < 0" vì vậy im lặng khi x = NaN.
- Các phép khác có thể lệch một chút. Ví dụ:

$$
0.2 + (0.9 - 0.2) = 0.8999999999999999 \neq 0.9
$$

vì 0.9 − 0.2 đã bị làm tròn, rồi phép cộng lại làm tròn lần nữa [Goldberg 1991].

**Vì sao cần:** cho Bổ đề 1 và Mệnh đề 9(b). Hai công thức bằng nhau trên giấy, (1 − t)·a + t·b và a + t·(b − a), cho kết quả khác nhau trên máy tại t = 1. Ý về NaN dùng cho Mệnh đề 4 (I2 phải kiểm riêng tính hữu hạn) và Mệnh đề 6 (oracle phải từ chối trạng thái không hữu hạn).

### Công cụ 6: khoảng cách từ một điểm trong hộp ra ngoài hộp

Với x ∈ B = [lo, hi]:

$$
\operatorname{dist}(x, \mathbb{R}^d \setminus B) = \min_{l} \min(x_l - lo_l,\; hi_l - x_l)
$$

**Chứng minh.** Gọi vế phải là r, đạt tại tọa độ l và (giả sử) mặt lo_l. (≤) Đi từ x theo trục l một đoạn r + ε là ra khỏi hộp, với mọi ε > 0. (≥) Một điểm y ngoài hộp có ít nhất một tọa độ y_l' < lo_l' hoặc y_l' > hi_l'; khi đó ‖y − x‖ ≥ \|y_l' − x_l'\| > x_l' − lo_l' ≥ r (hoặc tương tự với hi). ∎

**Ví dụ.** B = [5, 6]², x = (5.1, 5.1): r = min(0.1, 0.9, 0.1, 0.9) = 0.1.

**Vì sao cần:** cho Hệ quả 2(ii) và để đo chính xác độ lấn trong bảng kiểm chứng (mục 3.9 của summary).

---

## 2. Bài toán

### Mệnh đề 1: `Problem` biểu diễn đủ bài toán

**Phát biểu.** Mỗi thành phần của bài toán ứng với đúng một phần của `Problem`: X ↔ (`lo`, `hi`, `dim`); X_obs ↔ `obstacles` (hộp đóng); x_start, x_goal ↔ `start`, `goal`; vùng đích ↔ `goal` cùng `goal_radius`; ngân sách ↔ tham số của `solve`; tái lập ↔ `seed`, `meta`, và `rng` truyền vào planner.

**Vì sao cần:** nếu hai `Problem` "bằng nhau" mà vẫn cho hai X_free khác nhau, thì so sánh giữa các planner hoặc giữa các lần chạy không còn ý nghĩa.

**Chứng minh từng bước.**

1. Theo định nghĩa, x ∈ X_free ⇔ lo ≤ x ≤ hi và x ∉ B_j với mọi j. Vậy X_free chỉ phụ thuộc ba trường `lo`, `hi`, `obstacles`.
2. Oracle (`CollisionChecker`, Mệnh đề 6) đọc đúng ba trường đó, và chỉ đọc **một lần**: lúc tạo checker nó lấy `lo`, `hi` và `obstacle_arrays()`. Bản thân `obstacle_arrays()` cũng dựng từ `obstacles` một lần, lúc tạo `Problem`.
3. `Problem.__eq__` so sánh mọi trường theo tọa độ, gồm `obstacles`.
4. Bước 2 và 3 chỉ ghép lại được thành "bằng nhau thì cùng oracle" nếu ba trường đó **không đổi được sau khi tạo**. Nếu đổi được, `==` sẽ so giá trị mới trong khi oracle vẫn dùng giá trị cũ. Bốn lớp bảo đảm điều này:
   - `Problem` và `Box` là dataclass `frozen`: gán lại trường (`p.start = ...`, `p.obstacles = ...`) báo `FrozenInstanceError`.
   - `obstacles` lưu thành `tuple`: không có `append`, không gán phần tử được.
   - Mọi mảng là bản sao có bộ nhớ là một đối tượng `bytes`, vốn bất biến trong Python: không ghi được vào phần tử, và numpy từ chối bật lại cờ ghi.
   - `pickle` và `deepcopy` tạo lại `Box` và `Problem` qua constructor. Cách mặc định khôi phục mảng thường, ghi được: đã chạy thật, trước khi sửa, bản `deepcopy` và bản `pickle` đều cho `lo` ghi được, và sửa `obstacles[0].lo` của bản sao làm nó lệch khỏi `obstacle_arrays()` của chính nó. Runner chạy song song bằng tiến trình con sẽ đi qua đúng đường này.
5. Vậy giá trị mà `==` so sánh và giá trị mà oracle đọc là một, từ lúc tạo tới hết; hai `Problem` bằng nhau cho cùng oracle. ∎

**Vì sao phải đủ các lớp (đã chạy thật, trước khi sửa).** Với `Problem` chưa `frozen` và `obstacles` là list: `p.obstacles.append(tường)` chạy được, `obstacle_arrays()` vẫn có 0 hộp, checker của `p` vẫn nói `(0.5, 0.5)` hợp lệ; một `q` tạo mới với đúng bức tường đó cho `p == q` là `True` nhưng checker của `q` nói `False`. Cờ chỉ đọc thông thường (`setflags(write=False)`) cũng không đủ: trên mảng tự sở hữu bộ nhớ, `b.lo.setflags(write=True); b.lo[0] = 99` chạy được, và hộp thành rỗng.

**Phạm vi.** Các lớp này chặn sửa **nhầm**, không chặn sửa **cố ý**: `object.__setattr__` vẫn vượt được `frozen`. `meta` (dict) vẫn sửa được tại chỗ; nó không đi vào oracle nên không ảnh hưởng mệnh đề, và chỉ được chứa giá trị Python thuần để `==` và JSON luôn chạy được.

**Kiểm ở đâu:** `tests/test_types.py`: `test_problem_is_frozen`, `test_box_fields_cannot_be_reassigned`, `test_read_only_flag_cannot_be_switched_back_on`, `test_copies_stay_frozen`, `test_problem_meta_must_be_plain_python`, `test_problem_equality`, `test_problem_rejects_bad_input`.

### Nhận xét 1: đích là một điểm

Lý thuyết của RRT\* [Karaman & Frazzoli 2011] dùng một **vùng** đích có thể tích dương. Nhóm dùng **điểm** x_goal và quy tắc: mỗi khi có đỉnh mới v với ‖v − x_goal‖ ≤ goal_radius, planner thử cạnh thẳng v → x_goal.

**Vì sao vẫn ổn.** Giả sử quanh x_goal có một quả cầu bán kính r > 0 nằm trong X_free. Vùng B(x_goal, min(r, goal_radius)) có thể tích dương, nên theo lý thuyết, với xác suất 1 sẽ có đỉnh rơi vào đó. Quả cầu lồi, nên cạnh thẳng từ đỉnh đó tới x_goal nằm trọn trong quả cầu, tức trong X_free, và được chấp nhận (Mệnh đề 7).

**Lợi ích.** Mọi lời giải kết thúc **đúng** tại x_goal. Vì vậy chi phí so được trực tiếp với c\*, và ellipse informed {x : ‖x − x_start‖ + ‖x − x_goal‖ ≤ c_best} có đúng hai tiêu điểm x_start, x_goal. Lập luận đầy đủ cho từng planner thuộc phần RRT\* và Informed RRT\*.

### Mệnh đề 2: mọi đường khả thi dài ít nhất c_min

**Phát biểu.** Với mọi đường σ từ x_start tới x_goal:

$$
c(\sigma) \;\ge\; c_{min} = \lVert x_{goal} - x_{start} \rVert
$$

**Vì sao cần:** trên C3 không tính được c\*, nhưng c_min tính được ngay. Nó là cận dưới cho mọi chi phí, là khoảng cách hai tiêu điểm của ellipse informed, và là căn cứ của bất biến I3 (cost < c_min chắc chắn là lỗi).

**Chứng minh từng bước.**

1. *Đường gấp khúc* x_start = p₀, …, p_k = x_goal: theo Công cụ 1, độ dài ≥ ‖p_k − p₀‖ = c_min.
2. *Đường liên tục bất kỳ có độ dài hữu hạn*: theo Công cụ 2, độ dài là cận trên đúng của độ dài các đường gấp khúc nội tiếp. Mỗi đường nội tiếp đều bắt đầu ở σ(0) = x_start và kết thúc ở σ(1) = x_goal, nên theo bước 1 đều dài ≥ c_min. Cận trên đúng của một tập số đều ≥ c_min thì cũng ≥ c_min.
3. *Đường không có độ dài hữu hạn*: c(σ) = +∞ ≥ c_min. ∎

**Ví dụ.** C1: x_start = (20, 50), x_goal = (80, 50) ⇒ c_min = 60. C3 với d = 3: x_start = 10·(1, 1, 1), x_goal = 90·(1, 1, 1) ⇒ c_min = 80√3 ≈ 138.56.

**Kiểm ở đâu:** summary mục 3.1 (60 000 đường gấp khúc ngẫu nhiên, không vi phạm).

### Hệ quả 1: gap theo c_min là cận trên của gap thật

**Phát biểu.** (i) c\* ≥ c_min. (ii) Với mọi chi phí c ≥ c\*:

$$
\frac{c - c_{min}}{c_{min}} \;\ge\; \frac{c - c^*}{c^*}
$$

**Vì sao cần:** bảng C3 báo gap theo c_min. Hệ quả này bảo đảm con số đó **không bao giờ đẹp hơn** gap thật. Nếu gap theo c_min là 5% thì gap thật chắc chắn ≤ 5%.

**Chứng minh.** (i) c\* là cận dưới đúng của các c(σ), mà mọi c(σ) ≥ c_min (Mệnh đề 2). (ii) Tử số: c − c_min ≥ c − c\* ≥ 0. Mẫu số: 0 < c_min ≤ c\*. Phân số có tử lớn hơn hoặc bằng và mẫu nhỏ hơn hoặc bằng thì lớn hơn hoặc bằng. ∎

**Ví dụ.** c_min = 60, c\* = 65, c = 70: gap theo c_min = 10/60 ≈ 16.7%, gap thật = 5/65 ≈ 7.7%. Cận đúng nhưng có thể lỏng.

**Kiểm ở đâu:** summary mục 3.2.

---

## 3. Kết quả một lần chạy

### Mệnh đề 3: `Result` đủ cho mọi metric bắt buộc

**Phát biểu.** Success rate, thời gian và số check tới lời giải đầu, chi phí, đường cost–time, số collision check và số node đều tính được từ các `Result`; clearance và độ trơn tính được từ `path` cùng `Problem`; bộ nhớ đỉnh do runner đo, ghi cạnh `Result`.

**Vì sao cần:** thí nghiệm chính và phần tái hiện paper có 2 100 lần chạy (`reports/experiments/tables/run_info.csv`). Nếu thiếu một trường thì phải chạy lại toàn bộ.

**Chứng minh.** Theo bảng ở `theory.md` §2.1, mỗi metric là một hàm của các trường đã có. Đường cost–time là hàm bậc thang dựng từ `trace`: trước dòng đầu tiên giá trị là ∞, sau dòng i giá trị là best_cost của dòng i. ∎

**Ví dụ.** `trace = [(0.12, 340, 5100, 98.0), (0.50, 1200, 17000, 91.5)]` cho đường cost–time: ∞ trên [0, 0.12), 98.0 trên [0.12, 0.50), 91.5 từ 0.50 trở đi.

### Mệnh đề 4: ba bất biến I1, I2, I3

**Phát biểu.** Một `Result` sinh từ planner cài đúng thỏa:

- **I1** (cờ thành công nhất quán): success ⇔ t_first < ∞ ⇔ checks_first ≥ 0 ⇔ cost < ∞ ⇔ path có ≥ 2 điểm; bộ đếm không âm, riêng n_samples ≥ −1 (−1 nghĩa là không biết, như OMPL); checks_first ≤ n_state_checks; 0 ≤ t_first ≤ time_total; time_total hữu hạn và ≥ 0.
- **I2** (trace là bản ghi cải thiện): mọi thời gian và best_cost trong trace hữu hạn; thời gian và số check không giảm, best_cost giảm ngặt; dòng đầu khớp (t_first, checks_first); dòng cuối có best_cost bằng cost và không vượt giá trị cuối (t ≤ time_total, số check ≤ n_state_checks); thất bại thì trace rỗng. Số mẫu **biết ở mọi nơi** (mọi dòng ≥ 0, không giảm, dòng cuối ≤ n_samples) hoặc **không biết ở mọi nơi** (−1 ở `Result` và ở mọi dòng).
- **I3** (đường là lời giải): path bắt đầu ở x_start, kết thúc ở x_goal, độ dài path bằng cost, và cost ≥ c_min.

Định nghĩa dùng trong chứng minh (docstring của `Result`): mọi thời gian đo trên **cùng một đồng hồ, gốc là lúc bắt đầu `solve`**; `n_samples` đếm **mọi** mẫu rút ra, kể cả mẫu bị loại; mỗi dòng trace chụp lại các đại lượng đó tại lúc ghi; planner đếm được số mẫu hay không là tính chất của planner, không của từng dòng.

**Vì sao cần:** lỗi điển hình của RRT\* là cập nhật chi phí sai khi rewire. Không cần biết c\* vẫn bắt được các lỗi này, **trên mọi lần chạy**. Hai ý thêm ở I2 bắt hai loại lỗi khác: lỗi **ghi sổ** (trace và `Result` đếm theo hai nghĩa, hoặc đo giờ từ hai gốc) và giá trị **NaN** (mọi phép so sánh với NaN đều sai, nên các phép kiểm thứ tự không thấy nó).

**Chứng minh từng bước.**

1. *I1.* Một lời giải được ghi nhận khi và chỉ khi có đường nối start với goal; thời điểm, số check và chi phí được ghi cùng lúc. Bộ đếm chỉ tăng, nên luôn không âm, và số check lúc có lời giải đầu không vượt tổng cuối cùng. Thời gian đo từ gốc là lúc bắt đầu `solve`, nên t_first ≥ 0; lần gọi kết thúc sau một khoảng hữu hạn, nên time_total hữu hạn và ≥ t_first.
2. *I2.* Theo cách ghi trace: thêm một dòng mỗi khi best_cost **giảm**, tại thời điểm và số check hiện tại. Hai đại lượng này không giảm theo thời gian, nên các dòng sau không nhỏ hơn dòng trước. Dòng đầu là lời giải đầu tiên; dòng cuối là lần giảm cuối cùng, nên bằng chi phí cuối.
3. *I2, dòng cuối.* Thời gian, số mẫu và số check chỉ tăng cho tới khi `solve` kết thúc. Dòng cuối chụp chúng ở một thời điểm trước đó, nên không vượt giá trị cuối. Không có đẳng thức, vì planner còn chạy tiếp sau lần cải thiện cuối.
3b. *I2, số mẫu.* Nếu planner đếm được số mẫu, mỗi dòng và `Result` ghi một giá trị của cùng một bộ đếm: số nguyên ≥ 0, không giảm. Nếu không đếm được (OMPL), không dòng nào và cả `Result` cũng không có số đó, nên đều ghi −1. Không có trường hợp thứ ba, nên trộn −1 với số đã biết, hay một giá trị < −1, chắc chắn là lỗi.
4. *I2, hữu hạn.* best_cost là độ dài một đường có các đỉnh đã qua `CollisionChecker`, mà bộ kiểm tra từ chối mọi trạng thái không hữu hạn (Mệnh đề 6), nên độ dài hữu hạn. Thời gian đo trên một lần gọi kết thúc được, nên cũng hữu hạn.
5. *I3.* Theo Nhận xét 1, lời giải kết thúc đúng tại x_goal. Chi phí của đường gấp khúc là tổng độ dài các cạnh, tức độ dài path. Cuối cùng cost ≥ c_min theo Mệnh đề 2. ∎

**Minh họa cơ chế (không phải số đo): lỗi rewire bị bắt thế nào.** Khi rewire, planner đổi cha của đỉnh v và giảm chi phí của v, nhưng quên cập nhật cây con của v. Chi phí lưu ở goal khi đó không còn bằng độ dài thật của đường nối từ start qua các cha tới goal, nên I3 báo "path length ≠ cost". Nếu lần cải thiện sau so sánh với chi phí cũ, best_cost có thể tăng lại hoặc lặp lại, và I2 báo "best_cost does not strictly decrease". Số đo thật cho từng loại lỗi nằm ở summary mục 3.3.

**Giới hạn (đo thật, không phải suy đoán).** Vì dòng cuối chỉ bị chặn bởi bất đẳng thức, một lỗi ghi sổ chỉ bị báo ở những lần chạy mà lần cải thiện cuối xảy ra đủ muộn. Summary mục 3.3, phần "Độ nhạy của phép so dòng cuối", đo điều này với một planner nhỏ dùng `CollisionChecker` thật và các lỗi ghi sổ thường gặp (hai bộ đếm, hai đồng hồ, hai nghĩa của `n_samples`): lỗi có mặt ở mọi lần chạy nhưng chỉ một phần nhỏ số lần bị báo. Nếu mỗi lần chạy bị báo với tỉ lệ q và các lần chạy độc lập, xác suất ít nhất một lần bị báo trong 100 lần là 1 − (1 − q)¹⁰⁰. Với lỗi lớn, con số này gần 1; với lỗi nhỏ (đồng hồ lệch cỡ 1 ms) nó có thể dưới một nửa. Vì vậy phép kiểm là **lưới an toàn trên cả tập** lần chạy, không thay cho việc đọc lại mã ghi sổ; với RRT\* thật cần đo lại.

**Lưu dạng JSON.** Mỗi `Result` được ghi thành một dòng JSON, mà JSON chuẩn không có số vô cực hay NaN. Quy ước: `inf` ghi là `null` (lần thất bại có t_first = cost = ∞), `−inf` và `nan` ghi là chuỗi `"-inf"`, `"nan"`, và khi đọc lại mỗi giá trị được khôi phục đúng. Lý do không ghi cả `nan` lẫn `inf` thành `null`: khi đó một best_cost = NaN đọc lại thành ∞, và `check_result` có thể cho kết luận khác trước khi ghi và sau khi đọc lại. Một kết quả đúng không chứa `nan` hay `−inf`; hai chuỗi này chỉ để một kết quả lỗi vẫn đọc lại được và vẫn bị báo.

**Kiểm ở đâu:** `tests/test_types.py` (34 lỗi cài sẵn, mỗi phép kiểm của I1–I3 có ít nhất một, khớp đúng thông báo của phép kiểm đó; lỗi nào không kéo theo vi phạm khác thì phải là vi phạm **duy nhất**; ghi JSON rồi đọc lại giữ nguyên từng giá trị và kết luận của `check_result`); summary mục 3.3 (34 loại lỗi × 200 lần × 3 số chiều, mọi lỗi do đúng phép kiểm viết cho nó báo, không báo động giả, kể cả trên kết quả kiểu OMPL với n_samples = −1; cột cuối cho biết loại nào chỉ bị một phép kiểm báo, và vì sao các loại còn lại không thể như vậy) và mục 3.4 (JSON). Lỗi được cài sao cho phần còn lại vẫn nhất quán: dời đầu / cuối đường thì chi phí và trace tính lại theo độ dài mới; lỗi ở dòng đầu hay dòng giữa của trace thì giữ nguyên dòng cuối và bộ đếm cuối.

### Mệnh đề 5: `check_result` rẻ

**Phát biểu.** `check_result` tốn O(k·d + \|trace\|) thời gian, với k là số điểm của path.

**Chứng minh.** I1 là vài phép so sánh O(1). I2 duyệt trace một lần. I3 tính độ dài path bằng một lần trừ các điểm liên tiếp (O(k·d)) và hai khoảng cách O(d). ∎

**Vì sao cần:** một lần `solve` đã kiểm tra va chạm ít nhất k − 1 cạnh và ghi \|trace\| lần cải thiện, nên chi phí của `check_result` không đáng kể. Vì vậy runner gọi nó cho **mọi** lần chạy (quyết định P2).

---

## 4. Bộ kiểm tra va chạm

Ký hiệu cho cả mục: cạnh a → b dài L, k = max(1, ⌈L/δ⌉) điểm kiểm tra, bước s = L/k ≤ δ. Điểm kiểm tra thứ i là

$$
p_i = (1 - t_i)\,a + t_i\,b, \qquad t_i = \frac{i}{k}, \quad i = 1, \dots, k
$$

nằm ở độ dài cung i·s tính từ a. Ký hiệu p₀ = a; a được **giả định hợp lệ**, vì trong planner cây a là một đỉnh đã được kiểm tra.

**Giới hạn số điểm: k ≤ 2^53.** Mã báo `ValueError` nếu ⌈L/δ⌉ vượt 2^53, kể cả khi L/δ = ∞ (b − a tràn số). Lý do từng bước:

1. Mọi số nguyên từ 0 tới 2^53 biểu diễn đúng trong float64. Với k ≤ 2^53, mọi chỉ số i = 1..k chuyển sang float không đổi, nên t_i = i/k là k giá trị phân biệt và t_k = k/k = 1 (Bổ đề 1).
2. Quá 2^53 thì không còn như vậy: `float(2^53 + 1) == float(2^53)`. Đã chạy thật: 7 chỉ số liên tiếp ngay sau 2^53 chỉ cho 5 giá trị t khác nhau. Có điểm bị bỏ, nên khoảng cách giữa hai điểm kiểm tra liên tiếp có thể vượt δ, và Mệnh đề 7–8 không còn đúng.
3. Quá 2^63 thì phép chuyển sang `int64` sai hẳn. Với δ = 10⁻³⁰⁰, L/δ = ∞ và phép chuyển cho k = −2^63 (đã chạy thật, trước khi sửa). Với k âm, vòng kiểm tra không chạy lần nào, nên "chỉ số va chạm đầu" là k + 1 > k: cạnh bị coi là **hợp lệ**, và bộ đếm bị cộng min(k + 1, k) = k, một số âm rất lớn.
4. Lưu ý: bản thân phép ⌈·⌉ và phép chuyển một float ≤ 2^63 sang `int64` vẫn chính xác (ví dụ 2^62 + 2048). Ngưỡng 2^53 là do chỉ số i, không phải do k.
5. Mọi mệnh đề trong mục này giả định 1 ≤ k ≤ 2^53. Ngưỡng này không chặn cấu hình thật nào: kiểm tra 2^53 điểm đã mất hàng năm.

**Kiểm ở đâu:** `tests/test_collision.py`: `test_point_count_overflow_is_refused` (δ = 10⁻³⁰⁰ và 10⁻¹⁷, cả ba hàm, bộ đếm giữ nguyên 0), `test_point_count_limit_is_exact` (k = 2^53 được nhận, lớn hơn và ∞ bị từ chối; 2^53 đúng là số nguyên lớn nhất mà mọi số nhỏ hơn nó đều là float chính xác).

### Mệnh đề 6: `is_state_valid` đúng định nghĩa X_free

**Phát biểu.** Với x hữu hạn có đúng d tọa độ, `is_state_valid(x)` trả về True khi và chỉ khi x ∈ X_free. Với x có tọa độ NaN hoặc ±∞, hoặc sai số chiều, hàm báo lỗi (`ValueError`) chứ không trả lời.

**Vì sao cần:** mọi planner, kể cả OMPL qua callback, dựa vào hàm này. Sai ở đây thì mọi kết quả đều sai.

**Chứng minh.** Hộp đóng nên x ∈ B_j ⇔ với mọi tọa độ l: LO_jl ≤ x_l ≤ HI_jl. Mã tính

$$
\text{bad} = \Big[\exists l:\; x_l < lo_l \lor x_l > hi_l\Big] \;\lor\; \Big[\exists j\; \forall l:\; LO_{jl} \le x_l \le HI_{jl}\Big]
$$

và trả về ¬bad, đúng là định nghĩa x ∈ X_free. ∎

**Vì sao phải từ chối trạng thái không hữu hạn.** Theo Công cụ 5, mọi phép so sánh với NaN đều sai, nên với x = (NaN, 5) cả hai ngoặc của `bad` đều sai và công thức trên coi x là **hợp lệ**, kể cả khi một hộp phủ kín toàn bộ X. Phép kiểm hữu hạn vì vậy là một phần của Mệnh đề 6, không chỉ là kiểm tra đầu vào. Nó cũng bảo đảm mọi đỉnh của cây hữu hạn, điều Mệnh đề 4 (I2) dùng.

**Ví dụ.** Hộp [4, 6]²: điểm (4, 5) nằm trên mặt nên không hợp lệ; điểm (4 − 10⁻⁹, 5) hợp lệ; góc (6, 6) không hợp lệ.

**Kiểm ở đâu:** `tests/test_collision.py` (mặt, cạnh, góc, biên; `test_bad_state` cho NaN, ±∞ và sai số chiều); summary mục 3.5 (60 000 điểm, 30% đặt đúng lên mặt / cạnh / góc, không lệch).

### Bổ đề 1: điểm cuối được kiểm tra đúng là b

**Phát biểu.** Tính bằng (1 − t)·a + t·b thì p_k = b chính xác từng bit; tính bằng a + t·(b − a) thì không.

**Vì sao cần:** mỗi đỉnh mới b của cây được thêm qua `is_motion_valid(a, b)`. Nếu điểm cuối được kiểm tra không đúng là b, một b nằm đúng trên mặt hộp có thể được nhận là hợp lệ, và đỉnh không hợp lệ đó trở thành điểm đầu a của các cạnh sau. Khi đó giả thiết "a hợp lệ" của Mệnh đề 8 hỏng. Với Bổ đề 1, theo quy nạp trên thứ tự thêm đỉnh (gốc là x_start ∈ X_free), mọi đỉnh của cây đều thật sự hợp lệ.

**Chứng minh từng bước** (dùng Công cụ 5).

1. t_k = k/k = 1 chính xác.
2. 1 − t_k = 0 chính xác, nên (1 − t_k)·a = 0.
3. t_k·b = 1·b = b chính xác.
4. 0 + b = b chính xác. ∎

**Ví dụ: dạng kia thất bại.** a = (0.2, 0.5), b = (0.9, 0.5), hộp [0.9, 1.0] × [0.4, 0.6] (b nằm đúng trên mặt trái của hộp). Dạng a + 1·(b − a) cho tọa độ đầu 0.8999999999999999 < 0.9, tức điểm nằm ngoài hộp, nên cạnh được chấp nhận. Sai. Dạng (1 − t)·a + t·b cho đúng 0.9, nên cạnh bị từ chối. Đúng.

**Kiểm ở đâu:** `test_motion_endpoint_on_box_face_is_rejected`; `test_batch_endpoint_on_box_face_is_rejected`; summary mục 3.6 (dạng cũ lệch khỏi b ở khoảng 27% số cặp ngẫu nhiên khi d = 2, tăng tới khoảng 48% khi d = 4; dạng mới không lệch).

### Mệnh đề 7: không bao giờ từ chối nhầm

**Phát biểu.** Nếu đoạn [a, b] nằm trọn trong X_free thì `is_motion_valid(a, b)` trả về True, với **mọi** δ > 0.

**Vì sao cần:** nếu bộ kiểm tra loại nhầm cạnh an toàn, planner có thể không bao giờ tìm ra lời giải dù lời giải tồn tại, và completeness hỏng.

**Chứng minh.** Mỗi p_i là tổ hợp lồi của a và b (hệ số 1 − t_i và t_i không âm, tổng bằng 1), nên nằm trên đoạn [a, b] ⊂ X_free. Theo Mệnh đề 6, mọi lần kiểm tra đều trả về hợp lệ. ∎

**Kiểm ở đâu:** summary mục 3.9, cột "Từ chối sai" bằng 0 ở mọi (δ, d).

### Mệnh đề 8: bỏ sót bị chặn

**Phát biểu.** Giả sử a ∈ X_free và cạnh a → b được chấp nhận. Khi đó:

- (a) phần của cạnh nằm trong bất kỳ hộp nào (dây cung) dài **ngắn hơn s ≤ δ**;
- (b) mọi điểm x của cạnh cách X_free không quá **s/2 ≤ δ/2**;
- (c) trong mỗi hộp, độ lấn (khoảng cách từ điểm của cạnh ra ngoài hộp) không quá **một nửa dây cung** trong hộp đó, tức < s/2.

Hình dưới là trường hợp cạnh bị sót: cạnh cắt qua góc hộp, nhưng phần nằm trong hộp ngắn hơn bước s, nên lọt giữa hai điểm kiểm tra.

```
 6.2 a
       ·
 6.0     ·               + ─ ─ ─ ─ ─ ─ ─ ─ ─ +
           ·             │                   │
             ·           │                   │
               ·         │    hộp [5, 6]²    │
                 ·       │                   │
 5.5               1     │                   │
                     ·   │                   │
                       · │                   │
                         ·  (5, 5.2)         │
                         │ *  (5.1, 5.1)     │
 5.0                     + ─ · ─ ─ ─ ─ ─ ─ ─ +
                               · (5.2, 5)
                                 ·
                                   2
                                     ·
 4.5                                   ·
                                         ·
                                           ·
                                             ·
                                               ·
 4.0                                             b
     4.0       4.5       5.0       5.5       6.0
```

`a`, `b`: hai đầu cạnh; `1`, `2`: điểm kiểm tra p₁ ≈ (4.73, 5.47), p₂ ≈ (5.47, 4.73), đều ở ngoài hộp; đoạn từ (5, 5.2) tới (5.2, 5) là dây cung nằm trong hộp; `*` là điểm lấn sâu nhất.

**Vì sao cần:** kiểm tra rời rạc không thể chính xác tuyệt đối. Mệnh đề này cho biết **sai tối đa đến đâu**: chỉ những dây cung ngắn bị sót, và không điểm nào lấn sâu quá δ/2.

**Chứng minh (a) từng bước.**

1. Theo Công cụ 3, giao của cạnh với hộp B_j là một đoạn; đo theo độ dài cung từ a, gọi nó là [u₁, u₂] ⊂ [0, L].
2. a ∉ B_j (vì a hợp lệ), nên u₁ > 0.
3. Giả sử u₂ − u₁ ≥ s. Theo Công cụ 4(a), [u₁, u₂] chứa một điểm lưới i·s; i ≥ 1 vì u₁ > 0.
4. Khi đó p_i ∈ B_j, lần kiểm tra thứ i thất bại và cạnh bị từ chối, mâu thuẫn với giả thiết. Vậy u₂ − u₁ < s. ∎

**Chứng minh (b) từng bước.**

1. Lấy x trên cạnh, ở độ dài cung u. Theo Công cụ 4(b), có điểm lưới i·s với \|u − i·s\| ≤ s/2.
2. Điểm p_i thuộc X_free: với i = 0 theo giả thiết, với i ≥ 1 vì cạnh được chấp nhận.
3. Vậy dist(x, X_free) ≤ ‖x − p_i‖ = \|u − i·s\| ≤ s/2. ∎

**Chứng minh (c) từng bước.**

1. Như ở (a), dây cung trong B_j là [u₁, u₂] với u₁ > 0; và u₂ < L vì b ∉ B_j.
2. Các điểm của cạnh ngay trước u₁ và ngay sau u₂ nằm ngoài B_j, và có thể lấy chúng gần hai đầu dây cung tùy ý.
3. Điểm x ở độ dài cung u ∈ [u₁, u₂] cách hai đầu đó lần lượt u − u₁ và u₂ − u, nên khoảng cách từ x ra ngoài B_j không quá min(u − u₁, u₂ − u) ≤ (u₂ − u₁)/2. ∎

**Nhận xét (cắt một góc vuông, cận 1/√2).** Khi dây cung đi vào qua một mặt và ra qua một mặt kề nó, cận của (c) còn chặt hơn. Đặt góc hộp ở gốc tọa độ, hai mặt là x = 0 và y = 0, và dây cung đi từ (0, q) tới (p, 0) với p, q > 0. Điểm trên dây cung là (λp, (1 − λ)q), có độ lấn min(λp, (1 − λ)q). Giá trị này lớn nhất khi λp = (1 − λ)q, bằng pq/(p + q). Dây cung dài √(p² + q²), nên

$$
\frac{\text{độ lấn lớn nhất}}{\text{dây cung}/2} = \frac{2pq}{(p+q)\sqrt{p^2+q^2}} \;\le\; \frac{1}{\sqrt 2}
$$

vì theo bất đẳng thức AM-GM, p + q ≥ 2√(pq) và √(p² + q²) ≥ √(2pq), nên mẫu số ≥ 2√2·pq. Dấu bằng khi p = q, tức cắt dưới góc 45°. Ví dụ dưới đây có p = q = 0.2: độ lấn 0.1, nửa dây cung 0.1414, tỉ số 0.707. Summary mục 3.9 đo được tỉ số lớn nhất là 0.7071 trên mọi (δ, d), khớp với cận này.

**Ví dụ (hình trên).** Hộp [5, 6]², cạnh a = (4, 6.2) → b = (6.2, 4), δ = 1.2. L = 2.2√2 ≈ 3.111, k = ⌈3.111/1.2⌉ = 3, s ≈ 1.037.

- Các điểm kiểm tra p₁ ≈ (4.73, 5.47), p₂ ≈ (5.47, 4.73), p₃ = b đều ngoài hộp, nên cạnh được chấp nhận.
- Dây cung thật từ (5, 5.2) tới (5.2, 5) dài 0.2√2 ≈ 0.283 < s. ✓ (a)
- Điểm lấn sâu nhất (5.1, 5.1) cách ngoài hộp 0.1 (Công cụ 6), và 0.1 ≤ s/2 ≈ 0.519. ✓ (b)
- Độ lấn 0.1 bằng 0.707 lần nửa dây cung 0.1414. ✓ (c)
- Với δ = 1 thì k = 4, điểm p₂ = (5.1, 5.1) nằm trong hộp, nên cạnh bị từ chối.

**Kiểm ở đâu:** `test_motion_corner_on_check_point_rejected_between_points_missed`, `test_no_false_rejection_chord_and_penetration_bounds` (kiểm cả ba ý (a), (b), (c) bằng lời giải chính xác). Summary mục 3.9: so với lời giải chính xác (phương pháp slab), ba cột "max dây cung bị sót / s", "max độ lấn / (s/2)" và "max độ lấn / (dây cung/2)" luôn < 1.

### Hệ quả 2: quy tắc chọn δ và cận dưới của chi phí

**Phát biểu.**

- (i) Nếu δ ≤ w thì không cạnh được chấp nhận nào đi xuyên qua bề dày w của một hộp, từ mặt này sang mặt đối diện.
- (ii) Gọi c\*_{δ/2} là chi phí tối ưu của bài toán mà mỗi hộp được **co lại δ/2 mỗi phía**. Mọi đường mà planner ghép từ các cạnh đã qua `is_motion_valid`, xuất phát từ x_start ∈ X_free, có chi phí c ≥ c\*_{δ/2}; và c\*_{δ/2} ≤ c\*. Đường của OMPL được kiểm bằng trình kiểm tra cạnh của OMPL nên chưa được bao phủ.

**Vì sao cần:** (i) cho quy tắc chọn δ thay cho quy tắc cũ "δ ≤ ½ độ dày" (an toàn nhưng không cần thiết). (ii) giải thích vì sao gap so với c\* có thể **âm một chút** mà không phải lỗi, và cho một kiểm tra đúng thay thế: c ≥ c\*_{δ/2} (quyết định P7, kiểm trong `tests/test_cost_bound.py`).

**Chứng minh (i).** Nếu cạnh chứa hai điểm của hộp nằm trên hai mặt đối diện x_l = LO_l và x_l = HI_l, thì dây cung dài ít nhất \|HI_l − LO_l\| = w. Theo Mệnh đề 8(a), cạnh được chấp nhận thì w < s ≤ δ. Vậy với δ ≤ w, không cạnh xuyên tường nào được chấp nhận. ∎

**Chứng minh (ii) từng bước.**

1. Hộp co lại là hộp mở B_j' = {x : LO_j + δ/2 < x < HI_j − δ/2} (rỗng nếu cạnh hộp ≤ δ).
2. Lấy x trên đường của planner và giả sử x ∈ B_j'. Theo Công cụ 6, x cách ngoài B_j hơn δ/2. Mà X_free nằm ngoài B_j, nên dist(x, X_free) > δ/2.
3. Mọi cạnh của đường đều được chấp nhận và đều bắt đầu từ một điểm hợp lệ, nên theo Mệnh đề 8(b), dist(x, X_free) ≤ δ/2. Mâu thuẫn với bước 2.
4. Vậy đường né mọi B_j', tức là khả thi trong bài toán co lại, và c ≥ c\*_{δ/2}.
5. Vật cản co lại nhỏ hơn, nên mọi đường khả thi của bài toán gốc cũng khả thi trong bài toán co lại; lấy cận dưới đúng ta được c\*_{δ/2} ≤ c\*. ∎

**Ví dụ.** C1: tường dày w = 4, δ = 0.5 ≤ 4 nên không xuyên tường, dư 8 lần. Đường tối ưu đi sát góc khe; planner có thể cắt góc sâu tối đa 0.25, nên chi phí có thể thấp hơn c\* một chút, nhưng không thấp hơn c\*_{0.25}.

**Kiểm ở đâu:** `test_zero_thickness_wall_is_crossed_when_points_straddle_it`; summary mục 3.10: khi δ ≤ w, không cạnh xuyên tường nào được chấp nhận (kể cả δ = w); khi 0 < w < δ đã có cạnh xuyên tường lọt qua, nên điều kiện là chặt; tường dày 0 bị xuyên ở mọi δ.

### Mệnh đề 9: đếm như kiểm tra tuần tự; batch bằng tuần tự

**Phát biểu.** (a) `is_motion_valid` cộng vào `n_state_checks` đúng số lần gọi oracle của vòng lặp "kiểm tra p₁, p₂, … theo thứ tự, dừng ở điểm va chạm đầu tiên", và cộng 1 vào `n_motion_checks`. (b) `is_motion_valid_batch` cho cùng kết quả và cùng bộ đếm như gọi `is_motion_valid` lần lượt cho từng cặp.

**Vì sao cần:** số collision check là thước đo chính để so sánh planner. Vector hóa (đánh giá nhiều điểm cùng lúc cho nhanh) **không được** làm thay đổi con số này. Nếu không, RRT\* (gọi từng cạnh) và FCITLite (gọi batch) sẽ không so được với nhau.

**Chứng minh (a).**

1. Vòng lặp tuần tự dừng ở chỉ số va chạm đầu j sau đúng j lần gọi, hoặc sau k lần nếu không có va chạm.
2. Mã đánh giá theo từng khối liên tiếp (tối đa 4096 điểm) và dừng ở khối đầu tiên có điểm không hợp lệ.
3. Trong khối đó, vị trí của điểm không hợp lệ đầu tiên cộng với số điểm của các khối trước chính là j. Nếu không khối nào có va chạm thì mã cộng k. ∎

**Chứng minh (b).**

1. Số điểm k_r phải trùng nhau trước đã. Cả hai bản tính độ dài cạnh bằng cùng hàm `edge_lengths`: bình phương từng tọa độ, cộng theo đúng thứ tự tọa độ, rồi lấy căn. Theo Công cụ 5, cùng dãy phép toán cho cùng kết quả từng bit, nên L và k_r = max(1, ⌈L/δ⌉) trùng nhau. (Mã không dùng `np.linalg.norm`: với mảng 1-D nó gọi BLAS `dot`, với mảng 2-D nó dùng phép rút gọn, và thứ tự cộng của hai cách phụ thuộc thư viện. Chỉ cần lệch một ulp khi L/δ sát một số nguyên là k lệch 1.)
2. Với mỗi cặp r, bản batch tính t = i/k_r và (1 − t)·A_r + t·B_r bằng đúng các phép toán như bản đơn, nên các điểm trùng nhau từng bit và kết quả kiểm tra từng điểm trùng nhau. Việc chia các cặp thành nhóm, hoặc đưa một cặp rất dài qua đường đơn, không đổi giá trị nào.
3. Mỗi điểm được gán một khóa: chỉ số i của nó nếu không hợp lệ, k_r + 1 nếu hợp lệ. Phép `minimum.reduceat` lấy khóa nhỏ nhất trong nhóm của cặp r, đó là j_r = chỉ số va chạm đầu, hoặc k_r + 1 nếu không có.
4. Cặp hợp lệ ⇔ j_r > k_r; số check cộng thêm là min(j_r, k_r), đúng như (a).
5. Cộng các số nguyên này theo thứ tự nào cũng ra cùng tổng. ∎

**Ví dụ.** Hai cặp với k = (3, 2). Mảng điểm có chỉ số i = [1, 2, 3 \| 1, 2], kết quả kiểm tra bad = [F, T, F \| F, F].

- Khóa: [4, 2, 4 \| 3, 3]; min theo nhóm: j = (2, 3).
- Cặp 1: 2 ≤ 3 nên không hợp lệ, cộng 2 check. Cặp 2: 3 > 2 nên hợp lệ, cộng 2 check. Tổng 4.
- Gọi tuần tự: cặp 1 dừng ở điểm 2 (2 check), cặp 2 kiểm tra đủ 2 điểm (2 check). Tổng 4. ✓

**Kiểm ở đâu:** `test_count_*`, `test_batch_equals_sequential`, `test_batch_groups_and_huge_pair_equal_sequential`, `test_edge_lengths_same_bits_for_one_and_many_rows`; summary mục 3.7 và 3.8 (không lệch kết quả, không lệch bộ đếm, k trùng nhau trên các cạnh dài đúng bằng bội của δ).

### Mệnh đề 10: độ phức tạp

**Phát biểu.** Với m hộp: `is_state_valid` tốn O(m·d); `is_motion_valid` tốn O(k·m·d) thời gian và O(min(k, 4096)·m·d) bộ nhớ phụ; `is_motion_valid_batch` tốn O(N·m·d) thời gian với N là tổng số điểm của mọi cặp, và O(min(N, 2²⁰)·d + 4096·m·d) bộ nhớ phụ.

**Chứng minh.** Mỗi điểm được so với 2d cận của không gian và 2·m·d cận của các hộp. Mảng tạm có kích thước (số điểm trong khối) × m × d, với khối tối đa 4096 điểm. Bản batch xử lý các cặp theo nhóm liên tiếp, mỗi nhóm tối đa 2²⁰ điểm, nên các mảng điểm và chỉ số không vượt 2²⁰ × d; một cặp dài hơn 2²⁰ điểm đi theo đường đơn. ∎

**Lưu ý quan trọng.** Số check được đếm là thước đo của **mô hình oracle**; thời gian chạy là thước đo của **cách cài**. Trong một khối, bản vector hóa đánh giá cả những điểm sau va chạm đầu, nên thời gian không tỉ lệ đúng với số check. Summary mục 3.11 cho thấy với cùng số check, bản vector hóa nhanh hơn vòng lặp nhiều lần. Vì vậy bài so sánh planner theo **cả hai** thước đo.

---

## 5. Tổng kết: giả thiết nào dùng ở đâu

| Giả thiết | Dùng cho | Nếu sai thì sao |
|---|---|---|
| Vật cản là hộp trục song song **đóng** | Mệnh đề 6, Bổ đề 1, Công cụ 3, 6 | Mép hộp được coi là tự do; điểm nằm đúng trên mặt (goal sát tường) bị nhận là hợp lệ |
| Điểm đầu cạnh a hợp lệ | Mệnh đề 8, Hệ quả 2 | Đầu cạnh có thể nằm sâu trong vật cản mà không bị phát hiện (a không được kiểm tra) |
| x_start ∈ X_free (không chỉ nằm trong biên) | Gốc của quy nạp "mọi đỉnh hợp lệ"; Hệ quả 2(ii) | `Problem` chỉ kiểm start nằm trong biên; nếu start nằm trong vật cản, cạnh đầu tiên có thể được chấp nhận dù đi ra từ trong hộp. Bộ sinh môi trường phải bảo đảm. |
| δ ≤ độ dày nhỏ nhất của vật cản | Hệ quả 2(i) | Cạnh xuyên tường được chấp nhận (summary mục 3.10, các dòng 0 < w < δ) |
| Mọi hộp có bề dày > 0 trên mọi trục | Hệ quả 2(i) | `Box` cho phép `lo = hi`; tường dày 0 bị xuyên ở mọi δ (summary mục 3.10). Bộ sinh môi trường không được tạo hộp như vậy. |
| Cạnh của đường đã qua `is_motion_valid` | Hệ quả 2(ii) | Cận c ≥ c\*_{δ/2} không còn được bảo đảm. Đường của OMPL thỏa giả thiết này, vì wrapper kiểm mọi cạnh qua `is_motion_valid` (`reports/ompl/theory.md`, Hệ quả 1) |
| x_goal có khoảng trống r > 0 | Nhận xét 1 | Có thể không nối được tới goal; mất completeness |
| Planner chỉ kiểm tra va chạm qua `CollisionChecker` | Mệnh đề 9; so sánh theo số check; Mệnh đề 4 (I2 hữu hạn) | Số check của các planner không còn so được với nhau; một đỉnh NaN không bị chặn lại |
| Trace thêm một dòng **mỗi khi** best_cost giảm | Mệnh đề 4 (I2) | I2 báo vi phạm với kết quả thật ra đúng; baseline không có trace phải đặt `extra["no_trace"]` |
| Trace, t_first và time_total đo trên **cùng một đồng hồ, gốc lúc bắt đầu `solve`** | Mệnh đề 4 (I1, I2 dòng cuối) | Đo trace từ lúc tạo planner mà runner đo `time_total` từ lúc gọi `solve` thì dòng cuối có thể vượt `time_total`: I2 báo, và đó là lỗi thật |
| `n_samples` đếm **mọi** mẫu, kể cả mẫu bị loại, ở cả trace lẫn `Result` | Mệnh đề 4 (I2 dòng cuối) | Hai cách đếm khác nhau làm dòng cuối vượt `n_samples`; OMPL không biết số mẫu thì ghi −1 ở `Result` **và** mọi dòng trace, khi đó phép so dòng cuối được bỏ qua |
| OMPL dùng cùng đồng hồ với runner | Mệnh đề 4 (I1, I2) | `t_first ≤ time_total` và phép so dòng cuối có thể báo sai cho OMPL. Giả thiết này thỏa: `OMPLPlanner` đo trace, `t_first` và `time_total` bằng cùng `time.perf_counter`, gốc lúc bắt đầu `solve` |
| Số học dấu phẩy động IEEE 754 | Bổ đề 1, Mệnh đề 9(b) | Điểm cuối có thể lệch khỏi b; batch có thể lệch bản đơn ở điểm nằm đúng trên mặt hộp |
| start, goal nằm trong X; goal_radius > 0 | Mệnh đề 1 | `Problem` từ chối ngay khi tạo (ValueError) |
| Không ai gọi `object.__setattr__` lên `Problem` | Mệnh đề 1 | `frozen` bị vượt; oracle và `==` có thể lệch nhau như trước khi sửa |
| Mỗi cạnh cần ≤ 2^53 điểm | Mệnh đề 6–10 | Mã báo `ValueError` thay vì đếm sai (mục 4, giới hạn số điểm) |

**Nhận xét cuối:** hai kết quả quan trọng nhất **không cần giả thiết nào về vật cản hay về δ**. Mệnh đề 2 (c ≥ c_min) đúng cho mọi bài toán, và Mệnh đề 7 (không từ chối nhầm) đúng với mọi δ > 0. Giả thiết chỉ cần cho các phát biểu **định lượng** về sai số: Mệnh đề 8 và Hệ quả 2 cần a hợp lệ, Hệ quả 2(i) cần δ ≤ độ dày. Đây là lý do bộ sinh môi trường phải bảo đảm độ dày vật cản và khoảng trống quanh start, goal.

## Tài liệu tham khảo

- Apostol, T. M. (1974). *Mathematical Analysis* (2nd ed.). Addison-Wesley. §6.10–6.11.
- Goldberg, D. (1991). What every computer scientist should know about floating-point arithmetic. *ACM Computing Surveys*, 23(1), 5–48.
- Karaman, S., & Frazzoli, E. (2011). Sampling-based algorithms for optimal motion planning. *International Journal of Robotics Research*, 30(7), 846–894.
- LaValle, S. M. (2006). *Planning Algorithms*. Cambridge University Press. §5.3.4.
- Liang, Y.-D., & Barsky, B. A. (1984). A new concept and method for line clipping. *ACM Transactions on Graphics*, 3(1), 1–22.

# Láng giềng gần: kd-tree và duyệt toàn bộ — 2026-12-09, commit e51b9af

> Mọi con số ở mục 0, 3 được sinh bởi `scripts/build_kdtree_summary.py` từ `reports/kdtree/tables/*.csv` (do `scripts/ablation_nn.py` và `scripts/ablation_nn.py --depth` tạo ra). Mục 1–2 (lý thuyết, chứng minh) viết tay ở `reports/kdtree/theory.md`.

## 0. Cấu hình

Nguồn: hằng số của `scripts/ablation_nn.py`, cột cấu hình của `tables/ablation_nn.csv` và `tables/kdtree_depth.csv`; mã trong `src/sbp/ds/kdtree.py`.

- Cỡ lá `L = 32` (mặc định của `KDTree`).
- Thời gian (mục 3.2–3.3): `n ∈ {1000, 2000, 3000, 5000, 10000, 30000, 100000}`, `d ∈ {2, 4}`; điểm và 1000 truy vấn đều trong `[0, 1]^d`, luồng ngẫu nhiên `(SEED, d, n)`; mỗi cấu hình đo 3 lần, báo trung vị. Bán kính `r` thỏa `n·V_d·r^d = log n` (Mệnh đề 5).
- Độ sâu (mục 3.1): `n ∈ {1000, 10000, 20000, 100000}`, cùng điểm chèn theo thứ tự ngẫu nhiên và theo thứ tự tăng dần của `x₁`; luồng `(SEED, d, n, 1)`. Bảng này tất định, không phụ thuộc máy.
- Thời gian phụ thuộc máy và tải; chỉ so sánh tương đối trong cùng một lần chạy có ý nghĩa.

## 1. Bài toán láng giềng gần trong planner (→ báo cáo: cài đặt)

> Phần 1–2 viết tay (`reports/kdtree/theory.md`), chỉ chứa toán; không có con số thực nghiệm. Kết quả đo ở mục 3 (sinh từ `reports/kdtree/tables/*.csv`).

**Ký hiệu.** Tập điểm đã chèn `P = {p_0, …, p_{n−1}} ⊂ ℝ^d`, chỉ số là thứ tự chèn. Với điểm truy vấn `q` và khoảng cách Euclid `‖·‖`:

- `nearest(q)`: một chỉ số `i` với `‖p_i − q‖ = min_j ‖p_j − q‖`;
- `k_nearest(q, k)`: `min(k, n)` chỉ số có khoảng cách nhỏ nhất, xếp tăng dần;
- `radius(q, r)`: tập `{i : ‖p_i − q‖ ≤ r}`.

RRT\* dùng `nearest` ở bước mở rộng và `radius` (hoặc `k_nearest`) ở bước chọn cha và nối lại, với bán kính co dần `r_n ∝ (log n / n)^{1/d}` [Karaman & Frazzoli 2011]. Mỗi vòng lặp chèn đúng một điểm, nên cấu trúc phải hỗ trợ chèn tăng dần, không dựng lại.

Hai cài đặt cùng API (`src/sbp/ds/kdtree.py`): `BruteForceNN` (một phép tính vector hóa trên cả `n` điểm) và `KDTree` (cây phân hoạch, lá chứa tối đa `L = leaf_size` điểm).

**Cấu trúc `KDTree`.** Nút trong có `(dim, val)`: điểm có `x[dim] ≤ val` đi sang trái, `> val` sang phải. Lá giữ danh sách chỉ số. Khi một lá có hơn `L` điểm, nó được tách:

1. `dim` = trục có độ trải (`max − min` của các điểm trong lá) lớn nhất;
2. nếu độ trải đó bằng 0 (mọi điểm trùng nhau) thì không tách;
3. `val` = trung vị dưới `s[⌊(m−1)/2⌋]` của `m` giá trị đã sắp xếp; nếu `val = max` thì lấy `val` = giá trị lớn nhất còn nhỏ hơn `max`;
4. chia điểm theo `x[dim] ≤ val`; con nào còn hơn `L` điểm thì tách tiếp.

## 2. Tính đúng và độ phức tạp

**Mệnh đề 1 (bất biến, dừng).** Sau mỗi lần `insert`:

- (I1) mỗi chỉ số đã chèn nằm ở đúng một lá;
- (I2) với mọi nút trong `(dim, val)`: mọi điểm trong cây con trái có `x[dim] ≤ val`, mọi điểm trong cây con phải có `x[dim] > val`;
- (I3) một lá có hơn `L` điểm thì mọi điểm của nó trùng nhau;

và mỗi lần `insert` dừng sau hữu hạn bước.

*Chứng minh.* Quy nạp theo số lần chèn; cây rỗng là một lá rỗng, thỏa cả ba.

(I1), (I2) khi đi xuống: điểm mới `a` đi theo đúng quy tắc `a[dim] ≤ val` ở mỗi nút trong, nên vào đúng một lá và thỏa (I2) ở mọi tổ tiên của lá đó. Các nút khác không đổi.

Khi tách lá có `m > L` điểm, độ trải `> 0` trên trục `dim` (bước 2 đã loại trường hợp bằng 0). Hai con đều khác rỗng: (a) nếu `val < max`, con trái chứa điểm có giá trị `val`, con phải chứa điểm có giá trị `max`; (b) nếu trung vị dưới bằng `max`, thì `val` mới là giá trị lớn nhất nhỏ hơn `max`, giá trị này tồn tại vì `min < max`; con trái chứa điểm đạt `min ≤ val`, con phải chứa điểm đạt `max > val`. Vậy mỗi con có ít hơn `m` điểm. Phép chia theo `x[dim] ≤ val` cho (I2) ở nút mới, và (I1) vì mỗi điểm vào đúng một con.

Dừng: mỗi lần tách gọi đệ quy trên con có số điểm giảm ngặt, nên độ sâu đệ quy không quá `m − L`. (I3): đệ quy chỉ dừng ở lá có không quá `L` điểm, hoặc ở lá có độ trải 0 trên mọi trục, tức mọi điểm trùng nhau. ∎

Hệ quả của (I3): chèn `n` bản sao của cùng một điểm không tạo chuỗi nút trong rỗng (một cây tách ở trung vị mà không có bước 3 sẽ tạo ra chuỗi như vậy và không dừng).

**Bổ đề 1 (cận dưới khi cắt tỉa).** Cho nút trong `(dim, val)` và `diff = q[dim] − val`. Gọi con "gần" là con trái nếu `diff ≤ 0`, con phải nếu `diff > 0`, con còn lại là con "xa". Mọi điểm `p` trong cây con xa thỏa `‖p − q‖ ≥ |p[dim] − q[dim]| ≥ |diff|`.

*Chứng minh.* Nếu `diff ≤ 0`, con xa là con phải: theo (I2), `p[dim] > val ≥ q[dim]`, nên `p[dim] − q[dim] > val − q[dim] = |diff|`. Nếu `diff > 0`, con xa là con trái: `p[dim] ≤ val < q[dim]`, nên `q[dim] − p[dim] ≥ q[dim] − val = |diff|`. Bất đẳng thức đầu là `‖v‖ ≥ |v_dim|`. ∎

**Mệnh đề 2 (truy vấn đúng).** `KDTree.nearest`, `k_nearest`, `radius` trả về đúng định nghĩa ở mục 1 (khi có nhiều điểm cùng khoảng cách, `nearest` và `k_nearest` trả về một lựa chọn hợp lệ, có thể khác `BruteForceNN`).

*Chứng minh.* Mỗi phần tử trên ngăn xếp là `(nút, lb)` với `lb` là cận dưới của bình phương khoảng cách từ `q` tới mọi điểm trong cây con của nút. Bất biến này đúng với gốc (`lb = 0`), và đúng khi đẩy hai con: con gần giữ `lb` của cha; con xa nhận `max(lb, diff²)`, vì cả hai cận đều đúng với các điểm của nó (cận của cha vì cây con xa nằm trong cây con của cha, `diff²` theo Bổ đề 1).

`nearest`: gọi `best` là bình phương khoảng cách nhỏ nhất đã thấy. Một cây con bị bỏ khi `lb ≥ best` tại lúc lấy ra; mọi điểm của nó có bình phương khoảng cách `≥ lb ≥ best ≥ best_cuối` (`best` chỉ giảm). Mọi điểm khác nằm trong một lá đã được duyệt hết. Vậy không điểm nào có khoảng cách nhỏ hơn đáp án; đáp án là một điểm thật, nên là cực tiểu.

`k_nearest`: heap giữ `k` điểm nhỏ nhất trong các điểm đã duyệt; ngưỡng là phần tử lớn nhất của heap khi heap đầy (`∞` khi chưa đầy). Cây con bị bỏ có mọi điểm `≥` ngưỡng lúc bỏ `≥` ngưỡng cuối, nên không điểm nào của nó lọt vào `k` điểm nhỏ nhất ngoại trừ trường hợp bằng nhau. Kết quả được sắp tăng dần trước khi trả về.

`radius`: cây con xa bị bỏ khi `diff² > r²`; theo Bổ đề 1 mọi điểm của nó có bình phương khoảng cách `≥ diff² > r²`, tức cách `q` hơn `r`. Mọi lá còn lại được duyệt và lọc bằng `d² ≤ r²`. ∎

**Nhận xét 1 (cắt tỉa đúng cả với số dấu phẩy động).** Mã so `diff·diff` với `d² = Σ_i fl(p_i − q_i)²`. Phép trừ, phép bình phương và phép cộng số không âm theo IEEE 754 đều đơn điệu (làm tròn đúng là hàm không giảm). Vì `|p[dim] − q[dim]| ≥ |diff|` trên số thực và cả hai phép trừ được làm tròn cùng chiều, nên `fl(p[dim] − q[dim])² ≥ fl(diff)²` sau làm tròn. Cộng thêm các số hạng không âm không làm tổng nhỏ đi. Vậy Bổ đề 1 vẫn đúng trên các giá trị máy tính ra: mọi điểm của cây con xa có `d²` (máy tính) `≥ fl(diff²)`. Với `nearest` và `k_nearest`, việc cắt tỉa không bỏ sót điểm nào mà một phép quét toàn bộ sẽ chọn. Với `radius`, cắt tỉa và lọc ở lá cùng so các giá trị đã bình phương với cùng `r² = fl(r·r)`: cây con bị bỏ khi `fl(diff²) > r²`, nên mọi điểm của nó có `d² > r²` và cũng bị phép lọc ở lá loại; tập trả về vì vậy đúng bằng tập `{i : d²_i ≤ r²}` mà phép quét toàn bộ tính. (Hai cấu trúc cũng có thể khác nhau ở bit cuối của `d²` do thứ tự cộng; điều đó chỉ ảnh hưởng tới các điểm cách `q` gần như bằng nhau.)

**Mệnh đề 3 (độ sâu).** Gọi độ sâu là số nút trong trên đường dài nhất từ gốc tới lá.

- (a) Không có cận `O(log n)` trong trường hợp xấu. Với `d = 1` và các điểm khác nhau chèn theo thứ tự tăng dần, sau `n > L` lần chèn độ sâu đúng bằng `⌊(n − L − 1) / (⌊L/2⌋ + 1)⌋ + 1`, tức `Θ(n / L)`.
- (b) Với các điểm chèn theo thứ tự ngẫu nhiên (đúng như cách một planner lấy mẫu chèn), nhóm **không chứng minh** cận cho cây này. Kết quả đã biết gần nhất: cây kd dựng bằng chèn ngẫu nhiên, mỗi nút tách tại điểm vừa chèn, có độ sâu trung bình `O(log n)` như cây nhị phân tìm kiếm ngẫu nhiên [Bentley 1975; Devroye 1986]. Cây ở đây khác ở hai điểm (tách lá tại trung vị, chọn trục trải rộng nhất), nên độ sâu được **đo** ở mục 3.1, cả với thứ tự ngẫu nhiên lẫn thứ tự sắp theo `x₁`.

*Chứng minh (a).* Mọi giá trị ngưỡng `val` đều là một điểm đã chèn, nên điểm mới (lớn hơn mọi điểm cũ) luôn đi vào lá ngoài cùng bên phải. Lá đó tách khi có `L + 1` điểm: trung vị dưới ở vị trí `⌊L/2⌋`, nên con trái nhận `⌊L/2⌋ + 1` điểm và con phải giữ `L − ⌊L/2⌋` điểm (các giá trị khác nhau nên không rơi vào bước 3). Các lá khác không bao giờ nhận thêm điểm. Vậy lần tách đầu xảy ra ở lần chèn thứ `L + 1`, và sau đó cứ `⌊L/2⌋ + 1` lần chèn lại có một lần tách, mỗi lần thêm đúng một nút trong vào đường ngoài cùng bên phải. Đường này là đường dài nhất, nên độ sâu bằng số lần tách. ∎

Với `d ≥ 2`, chọn trục trải rộng nhất làm thứ tự sắp theo một trục bớt xấu (lá mới tách theo trục khác), nhưng không bỏ được hiện tượng: xem mục 3.1.

**Mệnh đề 4 (độ phức tạp).** Gọi `h` là độ sâu, `L` là cỡ lá, `d` cố định.

- `insert`: `O(h)` để đi xuống, cộng `O(L log L + L·d)` khi lá tràn (sắp xếp `L + 1` giá trị). Trong lần chèn thường, cả hai con có không quá `L` điểm (Mệnh đề 1, mỗi con nhỏ hơn `L + 1`), nên không tách đệ quy; tách đệ quy chỉ xảy ra khi một lá kiểu (I3) chứa nhiều bản sao nhận một điểm khác.
- `nearest`, `k_nearest`: `O(h + (số lá được duyệt)·L·d)`; trường hợp xấu duyệt mọi lá, `O(n·d)`. `k_nearest` thêm `O(log k)` cho mỗi điểm được đưa vào heap.
- `radius`: `O(h + (số lá cắt quả cầu)·L·d)`, không thấp hơn `O(m)` với `m` điểm trả về.
- `BruteForceNN`: `insert` `O(d)` khấu hao (mảng gấp đôi), mọi truy vấn `Θ(n·d)`.

*Chứng minh.* Theo cấu trúc mã: mỗi nút trong tốn `O(1)`, mỗi lá được duyệt tốn một phép tính vector `O(L·d)`. Mảng điểm gấp đôi khi đầy, nên tổng chi phí sao chép sau `n` lần chèn là `O(n·d)`. ∎

Mệnh đề 4 không cho biết số lá được duyệt. Số đó phụ thuộc vào phân bố điểm và vào `d`: cận `diff²` theo một trục yếu đi khi `d` tăng, nên ở `d` cao gần như mọi lá đều phải duyệt [Friedman, Bentley & Finkel 1977].

**Mệnh đề 5 (số láng giềng trong quả cầu RRT\*).** Cho `n` điểm độc lập, phân bố đều trong `[0, 1]^d`, và `r` với `n·V_d·r^d = log n`, trong đó `V_d` là thể tích quả cầu đơn vị. Với truy vấn `q` sao cho `B(q, r) ⊂ [0, 1]^d`, số điểm trong `radius(q, r)` có kỳ vọng đúng bằng `log n`. Nếu quả cầu chạm biên thì kỳ vọng nhỏ hơn.

*Chứng minh.* Mỗi điểm rơi vào `B(q, r)` với xác suất `vol(B(q, r) ∩ [0, 1]^d)`. Xác suất này bằng `V_d r^d` khi quả cầu nằm trọn trong khối và nhỏ hơn khi không. Cộng `n` chỉ báo, theo tính tuyến tính của kỳ vọng, được `n·V_d·r^d = log n`. ∎

Đây là thang bán kính mà `scripts/ablation_nn.py` dùng, để thời gian `radius` đo đúng cỡ truy vấn RRT\* gặp; số trung bình đo được ở mục 3.2.

**Nhận xét 2 (vì sao duyệt toàn bộ có thể thắng ở `n` nhỏ; giải thích, không phải chứng minh).** `BruteForceNN` làm `Θ(n·d)` phép tính, nhưng trong một lần gọi numpy duy nhất. `KDTree` làm ít phép tính hơn, nhưng mỗi nút trong là một bước của vòng lặp Python và mỗi lá một lần gọi numpy nhỏ. Vì vậy điểm giao về thời gian phụ thuộc chi phí cố định của mỗi lần gọi, không chỉ vào số phép tính, và dịch về phía `n` lớn khi `d` tăng (Mệnh đề 4: nhiều lá được duyệt hơn). Đây là đối tượng của ablation A1: điểm giao được đo ở mục 3.3, không suy ra từ lý thuyết.

## 3. Kiểm chứng số

### 3.1 Mệnh đề 3: độ sâu của cây

Nguồn: `tables/kdtree_depth.csv`.

| d | n | log₂(n/L) | độ sâu, thứ tự ngẫu nhiên | độ sâu, sắp theo x₁ |
|---|---|---|---|---|
| 2 | 1000 | 4.97 | 8 | 11 |
| 2 | 10000 | 8.29 | 11 | 32 |
| 2 | 20000 | 9.29 | 12 | 44 |
| 2 | 100000 | 11.61 | 15 | 92 |
| 4 | 1000 | 4.97 | 7 | 7 |
| 4 | 10000 | 8.29 | 11 | 12 |
| 4 | 20000 | 9.29 | 12 | 15 |
| 4 | 100000 | 11.61 | 15 | 21 |

- Thứ tự ngẫu nhiên: độ sâu vượt `log₂(n/L)` từ 2.03 tới 3.39 tầng trên mọi cấu hình, phù hợp với độ sâu `O(log n)` của Mệnh đề 3(b) (đo, không chứng minh).
- Sắp theo `x₁`, `d = 2`: độ sâu 11, 32, 44, 92 khi `n` = 1000, 10000, 20000, 100000, tăng nhanh hơn hẳn `log n`. Chọn trục trải rộng nhất làm chậm hiện tượng (xa dưới `n/L`) nhưng không bỏ được; ở `d = 4` hiện tượng yếu hơn.
- Mệnh đề 3(a) (`d = 1`, độ sâu đúng bằng công thức tuyến tính) được kiểm bằng unit test `test_sorted_insertion_depth_exact_in_1d` với mọi `n < 400` và năm cỡ lá.
- Planner chèn mẫu ngẫu nhiên nên rơi vào trường hợp thứ tự ngẫu nhiên; một nguồn điểm có thứ tự (ví dụ lưới) thì không.

### 3.2 Mệnh đề 5: số láng giềng trong quả cầu RRT\*

Nguồn: `tables/ablation_nn.csv` (dòng `kdtree`).

| d | n | r | log n | số láng giềng trung bình | tỷ số / log n |
|---|---|---|---|---|---|
| 2 | 1000 | 0.0468914 | 6.908 | 6.585 | 0.953 |
| 2 | 2000 | 0.034781 | 7.601 | 7.348 | 0.967 |
| 2 | 3000 | 0.0291462 | 8.006 | 7.846 | 0.980 |
| 2 | 5000 | 0.0232856 | 8.517 | 8.172 | 0.959 |
| 2 | 10000 | 0.0171223 | 9.210 | 9.088 | 0.987 |
| 2 | 30000 | 0.0104586 | 10.309 | 10.354 | 1.004 |
| 2 | 100000 | 0.00605366 | 11.513 | 11.432 | 0.993 |
| 4 | 1000 | 0.193427 | 6.908 | 5.336 | 0.772 |
| 4 | 2000 | 0.166587 | 7.601 | 6.046 | 0.795 |
| 4 | 3000 | 0.152497 | 8.006 | 6.516 | 0.814 |
| 4 | 5000 | 0.136306 | 8.517 | 7.105 | 0.834 |
| 4 | 10000 | 0.116883 | 9.210 | 7.813 | 0.848 |
| 4 | 30000 | 0.0913494 | 10.309 | 9.145 | 0.887 |
| 4 | 100000 | 0.0694991 | 11.513 | 10.513 | 0.913 |

- Tỷ số trên `log n`: `d = 2`: 0.953–1.004; `d = 4`: 0.772–0.913. Mệnh đề 5 cho kỳ vọng không quá `log n`, bằng khi quả cầu nằm trọn trong khối. Giá trị đo là trung bình của 1000 truy vấn trên một tập điểm, nên dao động quanh kỳ vọng và có thể vượt 1 một chút. Tỷ số nhỏ đi rõ khi `d` tăng vì bán kính lớn hơn so với khối, nên nhiều quả cầu bị biên cắt hơn.
- `KDTree` và `BruteForceNN` cho cùng số láng giềng trung bình ở mọi cấu hình: có.

### 3.3 Ablation A1: thời gian kd-tree và duyệt toàn bộ (phụ thuộc máy)

Nguồn: `tables/ablation_nn.csv`; hình `figures/ablation_nn.pdf`. Thời gian mỗi truy vấn, µs (trung vị của 3 lần đo). Cột "brute / kd" lớn hơn 1 nghĩa là kd-tree nhanh hơn.

| d | n | nearest kd | nearest brute | brute / kd | radius kd | radius brute | brute / kd |
|---|---|---|---|---|---|---|---|
| 2 | 1000 | 24.816 | 26.850 | 1.08 | 32.816 | 30.093 | 0.92 |
| 2 | 2000 | 25.536 | 45.508 | 1.78 | 35.123 | 46.793 | 1.33 |
| 2 | 3000 | 27.268 | 59.657 | 2.19 | 38.320 | 63.124 | 1.65 |
| 2 | 5000 | 28.726 | 92.470 | 3.22 | 39.107 | 97.014 | 2.48 |
| 2 | 10000 | 30.268 | 170.754 | 5.64 | 41.186 | 174.966 | 4.25 |
| 2 | 30000 | 30.727 | 489.201 | 15.92 | 45.597 | 496.965 | 10.90 |
| 2 | 100000 | 34.897 | 2430.220 | 69.64 | 53.294 | 2399.073 | 45.02 |
| 4 | 1000 | 49.804 | 29.518 | 0.59 | 74.567 | 32.394 | 0.43 |
| 4 | 2000 | 57.046 | 45.685 | 0.80 | 99.146 | 50.777 | 0.51 |
| 4 | 3000 | 59.926 | 64.061 | 1.07 | 107.074 | 67.893 | 0.63 |
| 4 | 5000 | 65.333 | 98.100 | 1.50 | 115.285 | 100.423 | 0.87 |
| 4 | 10000 | 74.164 | 185.284 | 2.50 | 133.083 | 185.363 | 1.39 |
| 4 | 30000 | 85.405 | 1008.690 | 11.81 | 171.276 | 1010.354 | 5.90 |
| 4 | 100000 | 98.356 | 3299.449 | 33.55 | 217.864 | 3298.645 | 15.14 |

Điểm giao trong lưới đo:

- `d = 2`: `nearest`: kd-tree nhanh hơn ở mọi n đo (từ 1000); `radius`: kd-tree nhanh hơn từ n = 2000 trở lên (chậm hơn ở n = 1000).
- `d = 4`: `nearest`: kd-tree nhanh hơn từ n = 3000 trở lên (chậm hơn ở n = 2000); `radius`: kd-tree nhanh hơn từ n = 10000 trở lên (chậm hơn ở n = 5000).

- Chèn: kd-tree 5.8–8.0 µs mỗi điểm, duyệt toàn bộ 3.8–4.0 µs (chỉ ghi vào mảng). Một planner chèn một đỉnh mỗi vòng lặp, nên chi phí chèn cộng vào mỗi vòng.
- Điểm giao dịch về phía `n` lớn khi `d` tăng, đúng chiều mà Nhận xét 2 giải thích (nhiều lá được duyệt hơn, mỗi lá là một lần gọi numpy). Đây là kết quả đo của ablation A1, không phải lỗi: ở cỡ cây mà một lần chạy đạt được, cấu trúc nhanh hơn có thể là duyệt toàn bộ.

## 4. Bàn giao cho planner (RRT\*, Informed RRT\*)

```python
from sbp.ds.kdtree import BruteForceNN, KDTree

nn = KDTree(p.dim)                  # hoặc BruteForceNN(p.dim): cùng API, cùng kết quả
i = nn.insert(x)                    # chỉ số = thứ tự chèn (0, 1, 2, ...)
j, dist = nn.nearest(q)             # bước mở rộng
idx = nn.radius(q, r)               # chọn cha / nối lại; thứ tự không xác định
pairs = nn.k_nearest(q, k)          # [(i, dist), ...] tăng dần
nn.points                           # (n, d) chỉ đọc, theo thứ tự chèn
```

- Chèn mỗi đỉnh đúng một lần, cùng lúc thêm vào cây, thì chỉ số của `nn` trùng chỉ số đỉnh, không cần bảng ánh xạ.
- Để chạy ablation A1, cho planner một tham số chọn cấu trúc (ví dụ `nn="kdtree"` hoặc `"brute"`); hai lớp có cùng API, nên planner không cần biết lớp nào đang dùng.
- Hai lớp có thể trả về chỉ số khác nhau khi hai điểm cách `q` đúng bằng nhau (xác suất 0 với mẫu liên tục), nên cây của planner giống nhau hầu chắc chắn, không bảo đảm giống từng bit.
- Không có thao tác xóa. Nếu Informed RRT\* tỉa các đỉnh nằm ngoài ellipse, cách đơn giản là dựng lại cấu trúc từ các đỉnh còn lại (chèn theo thứ tự ngẫu nhiên để giữ độ sâu nhỏ, mục 3.1).
- Truy vấn kiểm đầu vào (hữu hạn, đúng số chiều) và báo `ValueError`; `nearest` trên cấu trúc rỗng báo lỗi, `radius` trả về `[]`.
- Chạy lại: `python scripts/ablation_nn.py`, `python scripts/ablation_nn.py --depth`, rồi `python scripts/build_kdtree_summary.py`.

## 5. Giới hạn

- **Độ sâu với thứ tự ngẫu nhiên chỉ được đo** (mục 3.1), không chứng minh cho đúng biến thể cây này (Mệnh đề 3(b)).
- **Thời gian phụ thuộc máy và phiên bản numpy**; mỗi cấu hình chỉ có một tập điểm và 3 lần đo, nên điểm giao ở mục 3.3 là chỉ dấu, không phải ước lượng có khoảng tin cậy. Cần đo lại trên máy chạy benchmark chính.
- **Điểm và truy vấn đều trong khối**, không theo phân bố của một planner thật (mẫu của Informed RRT\* dồn vào ellipse; đỉnh của cây dày gần đường đi). Ablation A1 trong planner thật thuộc phần thí nghiệm chung.
- **Không đo `d = 3`** (chỉ 2 và 4, hai đầu của bài).
- **`k_nearest` không được đo thời gian**; chỉ được kiểm tính đúng (unit test so với duyệt toàn bộ).

## 6. Tài liệu tham khảo

- J. L. Bentley. Multidimensional binary search trees used for associative searching. *Communications of the ACM* 18(9), 1975.
- L. Devroye. A note on the height of binary search trees. *Journal of the ACM* 33(3), 1986.
- J. H. Friedman, J. L. Bentley, R. A. Finkel. An algorithm for finding best matches in logarithmic expected time. *ACM Transactions on Mathematical Software* 3(3), 1977.
- S. Karaman, E. Frazzoli. Sampling-based algorithms for optimal motion planning. *International Journal of Robotics Research* 30(7), 2011.

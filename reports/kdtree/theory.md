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

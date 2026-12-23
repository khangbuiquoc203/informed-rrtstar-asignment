## 1. Thuật toán (→ báo cáo: mục Extensions)

> Phần 1–2 viết tay (`reports/fcit_lite/theory.md`), chỉ chứa lập luận; số đo ở mục 3 (sinh từ bảng).

**Ký hiệu.** `s`, `g` là start, goal; `V` là tập trạng thái hợp lệ đã lấy mẫu, gồm cả `s`, `g`; `n = |V|`. Cạnh `(v, w)` hợp lệ nếu `CollisionChecker.is_motion_valid` chấp nhận. `G(V)` là đồ thị **nối đầy đủ** trên `V`, chỉ giữ cạnh hợp lệ, trọng số `‖v − w‖`. `h(w) = ‖w − g‖`. `c*(V)` là độ dài đường ngắn nhất từ `s` tới `g` trong `G(V)` (∞ nếu không có). `c` là chi phí tốt nhất hiện có.

**FCIT\*** [Wilson et al. 2025] lấy mẫu theo batch như BIT\*, nhưng bỏ bán kính nối và cấu trúc láng giềng gần: mọi cặp trạng thái đều là cạnh ứng viên. Số cạnh `O(n²)` được xử lý bằng hai ý: kiểm tra cạnh lười (chỉ khi cạnh lên đầu hàng đợi), và mỗi đỉnh giữ một hàng đợi cục bộ các cạnh đi ra, sắp xếp một lần, để hàng đợi chung chỉ chứa cạnh tốt nhất của mỗi đỉnh.

**FCITLite** (`src/sbp/extensions/fcit_lite.py`):

```
V ← {s, g};  c ← ∞
lặp tới khi hết ngân sách hoặc c = c_min:
    TÌM(V):  g(s) ← 0; đóng s; đưa cạnh đầu hàng đợi của s vào Q
        khi Q ≠ ∅:
            (v, w) ← cạnh có khóa f = g(v) + ‖v − w‖ + h(w) nhỏ nhất trong Q
            nếu w chưa đóng và cạnh (v, w) hợp lệ (tra bảng, chưa có thì kiểm tra):
                g(w) ← g(v) + ‖v − w‖; cha(w) ← v
                nếu w = g: c ← g(w); dừng TÌM
                đóng w; dựng hàng đợi của w từ các cạnh có f < c tới đỉnh chưa đóng; đưa cạnh đầu vào Q
            đưa cạnh kế tiếp của v (tới đỉnh chưa đóng) vào Q
    V ← V ∪ {batch_size trạng thái hợp lệ lấy đều trong tập informed E(c) ∩ X}
```

**Giống và khác FCIT\*.**

| | FCIT\* | FCITLite |
|---|---|---|
| Đồ thị | nối đầy đủ | nối đầy đủ |
| Hàng đợi cạnh | cục bộ mỗi đỉnh + hàng đợi chung | như FCIT\* |
| Kiểm tra cạnh | lười, SIMD (VAMP) | lười, từng cạnh bằng `CollisionChecker` |
| Sang batch mới | giữ cây, sửa tiếp | tìm lại từ `s`, dùng lại kết quả mọi cạnh đã kiểm |
| Mẫu | informed, theo batch | informed, theo batch (`InformedSampler`, mode `auto`) |

Tìm lại từ đầu tốn thêm phép tính trên khóa, nhưng không tốn thêm collision check, và làm chứng minh dưới đây ngắn: mỗi lần tìm là một thuật toán A\* hoàn chỉnh.

## 2. Tính đúng, tối ưu và độ phức tạp

**Mệnh đề 1 (khóa không giảm; đóng ở cạnh hợp lệ đầu tiên là đúng).** Trong một lần tìm, các khóa lấy ra khỏi `Q` không giảm. Khi `w` được đóng, `g(w)` bằng độ dài đường ngắn nhất từ `s` tới `w` trong `G(V)`, với mọi `w` có `d(w) + h(w) < c`, trong đó `d(w)` là độ dài ngắn nhất đó.

*Chứng minh.* (Khóa) Khi lấy cạnh `(v, w)` có khóa `f`, khóa được thêm vào là của cạnh kế tiếp của `v`, không nhỏ hơn `f` vì hàng đợi của `v` đã sắp xếp; hoặc của một cạnh `(w, u)`:

`g(w) + ‖w − u‖ + h(u) ≥ g(w) + h(w) = g(v) + ‖v − w‖ + h(w) = f`,

do bất đẳng thức tam giác `h(w) ≤ ‖w − u‖ + h(u)`. Vậy mọi khóa thêm vào đều `≥ f`.

(Đóng) Quy nạp theo thứ tự đóng. Giả sử `w` được đóng qua cạnh `(v, w)`, và có một đường hợp lệ `s = u_0, …, u_k = w` ngắn hơn `g(w)`. Gọi `u_i` là đỉnh đầu tiên chưa đóng trên đường đó ngay trước lúc này; `i ≥ 1` và `u_{i−1}` đã đóng, theo giả thiết quy nạp `g(u_{i−1}) ≤` độ dài đoạn đường tới `u_{i−1}`. Cạnh `(u_{i−1}, u_i)` có khóa

`g(u_{i−1}) + ‖u_{i−1} − u_i‖ + h(u_i) ≤ (độ dài cả đường tới w) + h(w) < g(w) + h(w)`,

lại do bất đẳng thức tam giác dọc phần đường còn lại. Khóa này nhỏ hơn `c` (vì `(v, w)` đã qua phép lọc `f < c`), nên cạnh có mặt trong hàng đợi của `u_{i−1}`. Nó chưa được lấy ra: nếu đã lấy ra thì `u_i` đã đóng, vì cạnh hợp lệ. Do đó `Q` chứa một cạnh của `u_{i−1}` có khóa không lớn hơn khóa đó, nhỏ hơn khóa của `(v, w)`, trái với việc `(v, w)` có khóa nhỏ nhất. ∎

**Mệnh đề 2 (mỗi lần tìm là tối ưu trên đồ thị).** Sau một lần tìm không bị ngắt, `c = c*(V)`. Trong cả lần gọi `solve`, mỗi cạnh được kiểm tra nhiều nhất một lần, và mọi cạnh được kiểm tra trong lần tìm này có khóa không quá `c*(V)`.

*Chứng minh.* `c` cũ là độ dài một đường trong đồ thị trước, là đồ thị con của `G(V)`, nên `c ≥ c*(V)`. Nếu `c*(V) < c`: mọi đỉnh `u` trên đường ngắn nhất có `d(u) + h(u) ≤ c*(V) < c`. Lập luận như Mệnh đề 1, chừng nào `g` chưa đóng thì `Q` còn một cạnh của đường này với khóa `≤ c*(V)`; `Q` hữu hạn nên `g` sẽ được đóng, với giá trị `c*(V)`. Khóa không giảm, nên mọi cạnh lấy ra trước đó có khóa `≤ c*(V)`. Nếu `c*(V) = c` thì mọi khóa đều `< c` theo phép lọc và không lần đóng `g` nào cho giá trị nhỏ hơn `c`, nên `c` giữ nguyên. Bảng tra `(min, max)` bảo đảm mỗi cạnh được kiểm một lần. ∎

*Phạm vi.* Các mệnh đề phát biểu trên số thực. Trong số thực dấu phẩy động, độ dài đường lệch cỡ sai số làm tròn; unit test so `c` với Dijkstra độc lập ở sai số tương đối 10⁻⁹. Kết quả kiểm một cạnh theo hai chiều dùng cùng các điểm chia, chỉ khác làm tròn; bảng tra lưu kết quả của chiều được kiểm trước.

**Mệnh đề 3 (tiệm cận tối ưu).** Với bài toán khả thi bền vững có lời giải tối ưu bền vững [Karaman & Frazzoli 2011], chi phí của FCITLite hội tụ hầu chắc chắn về chi phí tối ưu khi số mẫu tăng vô hạn.

*Chứng minh (dựa trên kết quả đã có).* Trước hết xét lấy mẫu đều trên `X`. Trên cùng tập trạng thái, `G(V)` chứa mọi cạnh của đồ thị PRM với bán kính bất kỳ, nên `c*(V)` không lớn hơn chi phí của đồ thị đó. Biến thể đơn giản của PRM (sPRM, bán kính cố định) tiệm cận tối ưu [Karaman & Frazzoli 2011], và theo Mệnh đề 2 FCITLite trả về đúng `c*(V)`. Với lấy mẫu informed: một mẫu đều trên `E(c) ∩ X` có cùng phân bố với mẫu đều trên `X` bị loại nếu rơi ngoài `E(c)`. Vậy dãy mẫu informed là một dãy mẫu đều đã bỏ bớt các trạng thái ngoài `E(c)`; các trạng thái đó không nằm trên đường nào tốt hơn `c` (`reports/informed_probability/theory.md`), và `c` không tăng, nên bỏ chúng không làm tăng chi phí tốt nhất. ∎

Bảo đảm này nói về phép kiểm cạnh chính xác. Với phép kiểm rời rạc bước `δ`, "tối ưu" là tối ưu trên các đường mà `CollisionChecker` chấp nhận, có thể cắt góc vật cản sâu tối đa `δ/2` (`reports/core_env/theory.md`, Mệnh đề 8).

**Mệnh đề 4 (độ phức tạp).** Với `n` đỉnh, một lần tìm tốn `O(n²d + n² log n)` thời gian ngoài collision check, và `O(n²)` bộ nhớ, trong trường hợp xấu nhất. Hàng đợi chung có không quá `n` phần tử.

*Chứng minh.* Mỗi đỉnh được đóng một lần; mỗi lần đóng tính `n` khóa (`O(nd)`) và sắp xếp (`O(n log n)`). Mỗi cạnh được lấy khỏi hàng đợi cục bộ nhiều nhất một lần, và vào hàng đợi chung nhiều nhất một lần, tốn `O(log n)`. Mỗi đỉnh đóng có nhiều nhất một cạnh trong `Q`: cạnh mới của `v` chỉ được thêm sau khi cạnh cũ của `v` bị lấy ra. ∎

Để so: một vòng lặp RRT\* có kỳ vọng `O(log n)` láng giềng, nên `n` vòng tốn `O(n log n)` phép kiểm cạnh. FCITLite có thể phải kiểm `O(n²)` cạnh. Đổi lại nó dùng hết thông tin của tập mẫu. Cái giá này chỉ rẻ khi phép kiểm cạnh rất rẻ, đó là lý do FCIT\* dựa vào SIMD.

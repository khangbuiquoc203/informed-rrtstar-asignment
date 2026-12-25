# FCITLite: đồ thị nối đầy đủ, kiểm tra cạnh lười — 2026-12-25, commit 0682668 (+ thay đổi chưa commit)

> Mọi con số ở mục 0 và 3 được sinh bởi `scripts/build_fcit_lite_summary.py` từ `reports/fcit_lite/tables/*.csv` (do `scripts/fcit_lite_study.py` tạo ra). Mục 1–2 viết tay ở `reports/fcit_lite/theory.md`.

## 0. Cấu hình

- Instance: `C1_gap0.03_s100`, `C2_w2_s100`, `C3_d3_s100`, `C3_d4_s100` (seed báo cáo); 50 lần chạy mỗi instance, tối đa 1000 mẫu mỗi lần; tham số mặc định, không chỉnh.
- Mỗi lần chạy được kiểm bằng `check_result`; script dừng nếu có vi phạm.
- Chi phí chia cho `c*` (công thức đóng) ở C1, C2 và cho cận dưới `c_min` ở C3, nên ở C3 tỷ số là cận trên của tỷ số thật.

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

## 3. Kết quả đo

### 3.1 Chi phí theo số mẫu

Nguồn: `tables/anytime.csv`; hình `figures/fcit_lite_anytime.pdf`. Trung vị [tứ phân vị] của chi phí / tham chiếu.

| instance | tham chiếu | số mẫu | có lời giải | chi phí / tham chiếu |
|---|---|---|---|---|
| C1_gap0.03_s100 | c* | 200 | 50/50 | 1.1156 [1.0819, 1.1701] |
| C1_gap0.03_s100 | c* | 400 | 50/50 | 1.0243 [1.0180, 1.0312] |
| C1_gap0.03_s100 | c* | 700 | 50/50 | 1.0128 [1.0080, 1.0171] |
| C1_gap0.03_s100 | c* | 1000 | 50/50 | 1.0090 [1.0071, 1.0122] |
| C2_w2_s100 | c* | 200 | 50/50 | 1.0804 [1.0608, 1.1085] |
| C2_w2_s100 | c* | 400 | 50/50 | 1.0149 [1.0119, 1.0184] |
| C2_w2_s100 | c* | 700 | 50/50 | 1.0090 [1.0062, 1.0110] |
| C2_w2_s100 | c* | 1000 | 50/50 | 1.0059 [1.0039, 1.0079] |
| C3_d3_s100 | c_min | 200 | 50/50 | 1.2142 [1.1948, 1.2322] |
| C3_d3_s100 | c_min | 400 | 50/50 | 1.1533 [1.1122, 1.1841] |
| C3_d3_s100 | c_min | 700 | 50/50 | 1.0712 [1.0576, 1.0811] |
| C3_d3_s100 | c_min | 1000 | 50/50 | 1.0510 [1.0452, 1.0563] |
| C3_d4_s100 | c_min | 200 | 50/50 | 1.2466 [1.2271, 1.2644] |
| C3_d4_s100 | c_min | 400 | 50/50 | 1.1902 [1.1784, 1.2028] |
| C3_d4_s100 | c_min | 700 | 50/50 | 1.1486 [1.1343, 1.1656] |
| C3_d4_s100 | c_min | 1000 | 50/50 | 1.1267 [1.1135, 1.1372] |

- Có lời giải ở 200/200 lần chạy.
- Sau 1000 mẫu, chi phí trung vị cao hơn tham chiếu: `C1_gap0.03_s100` 0.9% so với c*; `C2_w2_s100` 0.6% so với c*; `C3_d3_s100` 5.1% so với c_min; `C3_d4_s100` 12.7% so với c_min.

### 3.2 Lời giải đầu và tổng chi phí tính toán

Nguồn: `tables/runs.csv`, trung vị trên 50 lần chạy. Thời gian đo khi chạy song song, phụ thuộc máy.

| instance | check tới lời giải đầu | giây tới lời giải đầu | check tổng | cạnh đã kiểm | giây tổng |
|---|---|---|---|---|---|
| C1_gap0.03_s100 | 7944 | 0.037 | 3283294 | 107536 | 14.31 |
| C2_w2_s100 | 1126 | 0.014 | 761003 | 54619 | 7.12 |
| C3_d3_s100 | 7934 | 0.094 | 156288 | 9760 | 2.34 |
| C3_d4_s100 | 6594 | 0.080 | 120718 | 5977 | 1.99 |

### 3.3 Tác dụng của kiểm tra lười

Nguồn: `tables/lazy.csv`, một lần chạy 300 mẫu mỗi instance. Cột cuối là số state check nếu kiểm mọi cạnh của đồ thị cuối.

| instance | đỉnh | cạnh của đồ thị | cạnh đã kiểm | state check (lười) | state check (mọi cạnh) |
|---|---|---|---|---|---|
| C1_gap0.03_s100 | 287 | 41041 | 4952 | 163238 | 2149241 |
| C2_w2_s100 | 251 | 31375 | 2486 | 29631 | 1323512 |
| C3_d3_s100 | 209 | 21736 | 793 | 13943 | 559438 |
| C3_d4_s100 | 223 | 24753 | 1337 | 32989 | 761221 |

- Chỉ 3.6%–12.1% số cạnh được kiểm; kiểm mọi cạnh tốn gấp 13–45 lần số state check.

### 3.4 So với RRT\* và Informed RRT\* trên cùng instance

Nguồn: `tables/vs_rrtstar.csv`, tính từ `tables/runs.csv` và `reports/experiments/tables/main_runs.csv` (cùng bản đồ, cùng `delta`, cùng `CollisionChecker`). Trung vị của số state check và trung vị [tứ phân vị] của chi phí cuối / tham chiếu; `A = P(FCITLite rẻ hơn)`; p Mann–Whitney hai phía, Holm trên cả bảng.

| instance | planner | số mẫu | state check | chi phí / tham chiếu | A | p Holm |
|---|---|---|---|---|---|---|
| C1_gap0.03_s100 | FCITLite | 1000 | 3283294 | 1.0090 [1.0071, 1.0122] |  |  |
| C1_gap0.03_s100 | RRT\* | 10000 | 153736 | 1.0092 [1.0075, 1.0114] | 0.50 | 0.98 |
| C1_gap0.03_s100 | Informed RRT\* | 10000 | 157854 | 1.0017 [1.0013, 1.0022] | 0.00 | 4.2e-17 |
| C3_d3_s100 | FCITLite | 1000 | 156288 | 1.0510 [1.0452, 1.0563] |  |  |
| C3_d3_s100 | RRT\* | 10000 | 174582 | 1.1328 [1.1177, 1.1497] | 1.00 | 4.2e-17 |
| C3_d3_s100 | Informed RRT\* | 10000 | 167998 | 1.0932 [1.0796, 1.1131] | 0.98 | 3e-16 |
| C3_d4_s100 | FCITLite | 1000 | 120718 | 1.1267 [1.1135, 1.1372] |  |  |
| C3_d4_s100 | RRT\* | 10000 | 118000 | 1.7434 [1.6655, 1.8472] | 1.00 | 4.2e-17 |
| C3_d4_s100 | Informed RRT\* | 10000 | 117704 | 1.7720 [1.6842, 1.8966] | 1.00 | 4.2e-17 |

- Số mẫu không so được giữa hai họ planner (FCITLite xét mọi cặp mẫu), số state check thì so được.
- RRT\* và Informed RRT\* dùng `eta` của thí nghiệm chính (10 trên C3), không được chỉnh.

## 4. Giới hạn

- Đây là bản rút gọn trên hộp trong ℝ²–ℝ⁴, viết bằng Python; không tái hiện các con số của bài báo (Panda 7 bậc tự do, SIMD, MotionBenchMaker).
- Số cạnh phải kiểm tăng nhanh theo số mẫu (Mệnh đề 4), nên với ngân sách dài FCITLite sẽ chậm dần.
- Mục 3.3 chỉ có một lần chạy mỗi instance.

## 5. Tài liệu tham khảo

- T. S. Wilson, W. Thomason, Z. Kingston, L. E. Kavraki, J. D. Gammell. *Nearest-Neighbourless Asymptotically Optimal Motion Planning with Fully Connected Informed Trees (FCIT\*).* ICRA 2025, arXiv:2411.17902.
- S. Karaman, E. Frazzoli. *Sampling-based algorithms for optimal motion planning.* IJRR 2011, arXiv:1105.1186.
- J. D. Gammell, S. S. Srinivasa, T. D. Barfoot. *Batch Informed Trees (BIT\*).* ICRA 2015, arXiv:1405.5848.

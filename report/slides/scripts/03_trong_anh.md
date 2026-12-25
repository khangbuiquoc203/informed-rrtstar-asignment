# Script Đoạn 3 — Nguyễn Trọng Anh (MSSV: 2670251)
- **Thời lượng mục tiêu:** 5–6 phút (tối thiểu 4 phút). Mốc thời gian ước lượng ở tốc độ khoảng 230 tiếng/phút; mỗi người đọc thử có bấm giờ trước khi quay.
- **Phạm vi:** Informed RRT\* (Thuật toán 2), chứng minh tập informed, xác suất theo $d$, Ablation A3, **chiếu video demo**, mở rộng FCITLite & tỷ trọng kiểm tra va chạm.
- **Lưu ý khi quay:**
  - Slide đã tự hiển thị tên *Nguyễn Trọng Anh -- 2670251* ở thanh dưới cùng. Số slide trong script là số ở góc phải của thanh đó.
  - Slide 21 (demo Informed RRT\*): file `reports/animation/figures/tree_C1_gap0.03_s100.mp4` dài 8,3 giây, phát ở tốc độ 0,25× (~33 giây). Mở sẵn cửa sổ phát toàn màn hình, chiếu xong quay lại slide 22.
  - Slide 24 (demo mở rộng FCITLite): file `reports/animation/figures/fcit_C3_d3_s100.mp4` dài 15 giây, phát ở tốc độ 0,5× (~30 giây) hoặc 1× rồi dừng vài giây ở khung cuối. Cách làm ở mục 3 của `report/slides/README.md`.

---

### Slide 16–17: Chuyển mục & Thuật toán 2 — Informed RRT\* `[00:00 – 00:40]` (~40s)
> Xin chào thầy và các bạn, mình là Nguyễn Trọng Anh. RRT\* rải mẫu trên cả bản đồ, kể cả ở những vùng không thể cải thiện lời giải. Informed RRT\* khắc phục điều đó, và chỉ thay đúng bước lấy mẫu.
>
> Trước lời giải đầu, thuật toán gọi đúng hàm lấy mẫu của RRT\*, nên dựng cùng một cây khi cùng seed. Khi đã có lời giải với chi phí $c$, mẫu được rút trực tiếp trong ellipsoid $E(c)$. Hai tiêu điểm là điểm đầu và điểm đích, bán trục dọc là $c/2$, các bán trục ngang là $\sqrt{c^2 - c_{\min}^2}/2$, và phép quay $C$ chỉ phải tính một lần bằng SVD. Nhóm giữ nguyên $r_n$ và không tỉa cây, để mọi khác biệt trong thí nghiệm chỉ đến từ bước lấy mẫu.

### Slide 18: Chứng minh tập informed & Lấy mẫu đều `[00:40 – 01:30]` (~50s)
> Có hai mệnh đề cốt lõi.
>
> Mệnh đề 4.4: điểm $x$ trên một đường đi chia đường đó thành hai phần, mỗi phần dài ít nhất bằng khoảng cách giữa hai đầu của nó. Vậy chi phí của đường không nhỏ hơn $f(x)$, tổng khoảng cách từ $x$ tới hai tiêu điểm. Nếu $x$ nằm ngoài $E(c)$ thì không đường nào qua $x$ có chi phí từ $c$ trở xuống. Khi không biết gì về vật cản, không thể thu nhỏ tập này hơn nữa.
>
> Mệnh đề 4.5: hướng $G/\lVert G \rVert$ đều trên mặt cầu vì phân bố chuẩn bất biến qua phép quay; bán kính $U^{1/d}$ có đúng tỷ lệ thể tích $r^d$, nên $z$ đều trong quả cầu đơn vị. Ánh xạ affine lên $E(c)$ có định thức hằng nên giữ tính đều, và lặp tới khi mẫu nằm trong $X$ cho phân bố đều trên $E(c) \cap X$. Hai mệnh đề này là hai điều kiện mà lập luận của bài báo gốc dùng để giữ tính tiệm cận tối ưu; nhóm không chứng minh lại định lý đó.

### Slide 19: Xác suất rơi vào $E(c)$ theo số chiều $d$ `[01:30 – 02:10]` (~40s)
> Mệnh đề 4.6 cho cận trên của xác suất một mẫu đều trên $X$ rơi vào $E(c)$: đó là tỷ số hai thể tích.
>
> Hệ quả rất mạnh: ngay cả khi $X$ là hộp ôm sát $E(c)$, xác suất chỉ là 78,5% ở 2 chiều, 30,8% ở 4 chiều và còn **1,6%** ở 8 chiều. Vì vậy khi $d$ lớn, cần lấy mẫu trực tiếp trong ellipsoid.
>
> Nhóm kiểm chứng bằng Monte Carlo, 1 triệu mẫu mỗi ô: cả 42 ô đều qua kiểm định nhị thức chính xác. Ngược lại, khi vật cản buộc đi vòng xa tới mức $E(c)$ phủ cả bản đồ, lấy mẫu informed trùng với lấy mẫu đều và không còn lợi thế.

### Slide 20: Chi phí lấy mẫu & Ablation A3 `[02:10 – 02:55]` (~45s)
> Mệnh đề 4.7: cách `direct` cần ít lần rút hơn cách `rejection` khi và chỉ khi thể tích của $E(c)$ nhỏ hơn thể tích của $X$. Mode `auto` dùng đúng quy tắc này.
>
> Ablation A3 chạy 50 lần, mỗi lần 5000 mẫu. Trên C2 với $\rho = 6$, khoảng cách tới $c^*$ giảm từ 36,52% xuống 0,20%; `direct` chỉ tốn 1 lần rút cho mỗi mẫu, còn `rejection` tốn gần 55 lần. Trên C3 bốn chiều, $E(c)$ tràn ra ngoài bản đồ: `direct` tốn gần 18 lần rút, còn `auto` tự chuyển sang `rejection` và chỉ tốn 1; ở đây lấy mẫu informed cũng không giảm chi phí có ý nghĩa. Giữa ba mode informed, nhóm không thấy khác biệt về chi phí, phù hợp với Mệnh đề 4.5.

### Slide 21: Video demo (`tree_C1_gap0.03_s100.mp4`) `[02:55 – 03:35]` (~40s)
> *(Hành động: chiếu toàn màn hình video demo ở tốc độ 0,25× và nói song song)*
>
> Đây là C1 với khe 3%. Bên trái là RRT\*, bên phải là Informed RRT\*, cùng seed. Chấm xanh lá là điểm đầu, ngôi sao cam là đích.
>
> Lúc đầu hai cây giống hệt nhau, và cả hai phải tìm được đường lọt qua khe. Khi có lời giải đầu tiên, đường màu đỏ hiện ra ở cả hai bên, và bên phải có thêm ellipse đỏ, chính là $E(c)$. Từ đây, RRT\* vẫn rải nhánh khắp bản đồ, còn Informed RRT\* chỉ lấy mẫu trong ellipse. Mỗi khi đường đi ngắn lại, ellipse co theo, và đường bên phải thẳng ra nhanh hơn.

### Slide 22: Mở rộng — Thuật toán 3: FCITLite `[03:35 – 04:25]` (~50s)
> *(Quay lại slide 22)*
>
> Phần mở rộng dựa trên FCIT\* ở ICRA 2025. Nhóm tự cài một bản rút gọn, gọi là **FCITLite**: mỗi batch lấy 100 trạng thái hợp lệ trong $E(c) \cap X$, bỏ hẳn kd-tree, rồi tìm trực tiếp trên **đồ thị nối đầy đủ**.
>
> Hai kỹ thuật giữ cho việc này xử lý được. Một là kiểm tra lười: cạnh chỉ được kiểm va chạm khi lên đầu hàng đợi, và kết quả được nhớ lại, nên chỉ 3,6 tới 12,1% số cạnh phải kiểm. Hai là hàng đợi phân tán: mỗi đỉnh giữ danh sách cạnh ra đã sắp xếp, nên hàng đợi chung có không quá $|V|$ phần tử.
>
> Theo Mệnh đề 6.1, các khóa lấy ra không giảm, giống A\* với heuristic nhất quán, nên mỗi lần tìm cho đường ngắn nhất trên đồ thị nối đầy đủ. Đồ thị này chứa đồ thị PRM bán kính cố định trên cùng tập mẫu, nên FCITLite cũng tiệm cận tối ưu.

### Slide 23: Kết quả FCITLite & Tỷ trọng kiểm tra va chạm `[04:25 – 05:25]` (~60s)
> Nhóm so FCITLite 1000 mẫu với RRT\* 10.000 mẫu, và so theo số check. Trên C3, với số check cùng cỡ, FCITLite cho chi phí nhỏ hơn có ý nghĩa: ở bốn chiều là 1,1267 so với 1,7434 của RRT\*. Giải thích hợp lý nhất là nó thử được ngay các cạnh dài. Trên C1 thì ngược lại: tường chặn phần lớn cạnh nối hai nửa bản đồ, nên FCITLite tốn gấp 21 lần số check mà không tốt hơn RRT\*.
>
> Về tỷ trọng thời gian, đo trên bốn instance: với RRT\* 5000 mẫu, kiểm tra va chạm chiếm 31 tới 47%, và kd-tree cũng cỡ đó; với FCITLite 1000 mẫu, kiểm tra va chạm chiếm **80,5 tới 86,9%**. Kết quả này khớp với lập luận của FCIT\*: đồ thị nối đầy đủ chỉ thật sự có lợi khi phép kiểm tra cạnh rất rẻ, như với SIMD.
>
> Để làm nổi bật phần mở rộng này, mình xin chiếu thêm một video demo trực quan trên bản đồ 3D C3.

### Slide 24: Video demo mở rộng (`fcit_C3_d3_s100.mp4`) `[05:25 – 05:55]` (~30s)
> *(Hành động: chiếu toàn màn hình `reports/animation/figures/fcit_C3_d3_s100.mp4` ở tốc độ 0,5× và nói song song)*
>
> Đây là C3 ba chiều, cùng seed và được đồng bộ theo đúng trục số lần kiểm tra va chạm ở biểu đồ phía dưới. Bên trái là Informed RRT\* với bước lái $\eta = 10$, phải rải hơn 6700 đỉnh tạo đường màu đỏ gồm 20 đoạn ngắn.
>
> Bên phải là FCITLite: mỗi batch chỉ thêm 100 đỉnh hợp lệ, tìm trực tiếp trên đồ thị nối đầy đủ nhưng nhờ kiểm tra lười chỉ kiểm vỏn vẹn **5,5% số cạnh**. Đường màu xanh đậm nối thẳng qua 4 đoạn dài, đưa chi phí xuống còn **1,0505** lần $c_{\min}$ so với 1,0978 của Informed RRT\* ở cùng ngân sách check.
>
> Mình xin chuyển sang phần của Kiều Ngân về thực nghiệm chính, tái hiện bài báo và kết luận.

# Script Đoạn 3 — Nguyễn Trọng Anh (MSSV: 2670251)
- **Thời lượng mục tiêu:** ~5 phút 30 giây (tối thiểu 4 phút)
- **Phạm vi:** Informed RRT\* (Thuật toán 2), chứng minh 3 mệnh đề tập informed, Ablation A3, **chiếu Video Demo Animation**, Mở rộng FCITLite (Thuật toán 3, Mệnh đề 6.1, so sánh & profiling collision checking).
- **Lưu ý khi quay:**
  - Slide đã tự hiển thị tên *Nguyễn Trọng Anh -- 2670251* ở thanh dưới cùng.
  - Ở Slide 6 (Demo trực quan), chuẩn bị sẵn cửa sổ phát file `reports/animation/figures/tree_C1_gap0.03_s100.mp4` toàn màn hình để chuyển sang chiếu ~30 giây rồi quay lại Slide 7.

---

### Slide 1 (chuyển mục) + Slide 2: Thuật toán 2 — Informed RRT\* `[00:00 – 00:50]` (~50s)
> Xin chào thầy và các bạn, mình là Nguyễn Trọng Anh. Như Hoàng Anh vừa chỉ ra, sau khi đã có một lời giải chi phí $c$, RRT\* vẫn tiếp tục lấy mẫu đều trên toàn bộ không gian, lãng phí phần lớn mẫu ở các vùng không thể cải thiện chi phí.
>
> Informed RRT\* của Gammell và cộng sự giải quyết đúng nút thắt này chỉ bằng cách thay duy nhất hàm lấy mẫu. Trước khi có lời giải đầu ($c = \infty$), nó gọi đúng hàm lấy mẫu của RRT\*, nên với cùng seed hai thuật toán dựng cùng một cây cho tới thời điểm có lời giải đầu.
>
> Ngay khi có chi phí tốt nhất $c$, thuật toán chỉ lấy mẫu trực tiếp trong tập ellipsoid $E(c)$ có hai tiêu điểm là $x_{\mathrm{start}}$ và $x_{\mathrm{goal}}$, bán trục dọc $a = c/2$ và $d-1$ bán trục ngang $b = \sqrt{c^2 - c_{\min}^2}/2$. Phép quay $C \in SO(d)$ đưa trục thứ nhất về hướng đầu–đích chỉ cần tính một lần bằng SVD. Nhóm giữ nguyên bán kính $r_n$ và không tỉa cây như bài báo gốc, để mọi khác biệt đo được trong thực nghiệm đến thuần túy từ bước lấy mẫu.

### Slide 3: Chứng minh tập informed & Lấy mẫu đều `[00:50 – 01:45]` (~55s)
> Hai tính chất lý thuyết nền tảng được nhóm chứng minh ở Mệnh đề 4.3 và 4.4.
>
> Thứ nhất, tại sao bỏ toàn bộ mẫu ngoài $E(c)$ không làm mất lời giải tốt hơn? Xét một điểm $x$ bất kỳ nằm trên một đường đi $\sigma$ từ đầu tới đích. Điểm $x$ chia $\sigma$ thành hai đoạn; theo bất đẳng thức tam giác, tổng độ dài hai đoạn không nhỏ hơn tổng khoảng cách thẳng $f(x) = \lVert x - x_{\mathrm{start}} \rVert + \lVert x_{\mathrm{goal}} - x \rVert$. Vì vậy nếu $x \notin E(c)$, mọi đường đi qua $x$ đều dài hơn $c$ nên chắc chắn không cải thiện được lời giải hiện tại. Tập $E(c)$ cũng là tập chặt nhất có thể nếu chưa biết vật cản.
>
> Thứ hai, tại sao Thuật toán 2 cho phân bố đều trên $E(c) \cap X$? Vectơ chuẩn chuẩn hóa $G/\lVert G \rVert$ đều trên mặt cầu đơn vị vì phân bố chuẩn bất biến qua phép quay; bán kính $U^{1/d}$ độc lập có hàm phân bố tích lũy $r^d$, khớp đúng tỷ lệ thể tích quả cầu $\Rightarrow z$ đều trong quả cầu đơn vị. Ánh xạ affine $C\,\mathrm{diag}(a, b, \dots, b)\,z + m$ có Jacobian hằng số $a b^{d-1}$ nên bảo toàn tính đều lên toàn bộ $E(c)$. Cuối cùng, lặp tới khi $x \in X$ lấy phân bố có điều kiện đều trên $E(c) \cap X$, bảo toàn mật độ dương và tính tiệm cận tối ưu.

### Slide 4: Xác suất rơi vào $E(c)$ theo số chiều $d$ `[01:45 – 02:35]` (~50s)
> Vậy vì sao lấy mẫu đều của RRT\* lại sụp đổ nhanh khi số chiều $d$ tăng? Mệnh đề 4.5 cho cận trên xác suất một mẫu đều trên $X$ rơi vào $E(c)$ bằng tỷ số thể tích $\mu(E(c))/\mu(X)$, tỷ lệ với $c(c^2 - c_{\min}^2)^{(d-1)/2} \zeta_d / (2^d \mu(X))$.
>
> Hệ quả rất rõ rệt: ngay cả trong trường hợp lạc quan nhất khi bản đồ $X$ là chiếc hộp ôm sát lấy $E(c)$, xác suất này chỉ còn $\zeta_d / 2^d$: giảm từ 78,5% ở 2D xuống 30,8% ở 4D và chỉ còn vỏn vẹn **1,6%** ở 8D! Ngoài ra, khi $c$ tiến gần $c_{\min}$, xác suất còn giảm theo bậc $(c - c_{\min})^{(d-1)/2}$.
>
> Hình 5 kiểm chứng công thức này bằng Monte Carlo với 1 triệu mẫu mỗi ô: cả 42/42 ô đều vượt qua kiểm định nhị thức chính xác có hiệu chỉnh Bonferroni. Tuy nhiên công thức cũng chỉ ra giới hạn cố hữu: khi vật cản buộc đường đi phải vòng xa làm $E(c)$ phủ kín bản đồ $X$, lấy mẫu trong $E(c) \cap X$ sẽ quay về giống hệt lấy mẫu đều.

### Slide 5: Chi phí lấy mẫu & Ablation A3 `[02:35 – 03:20]` (~45s)
> Khi $E(c)$ tràn ra ngoài biên bản đồ $X$, lấy mẫu trực tiếp cũng phải lặp lại để loại các điểm ngoài $X$. Mệnh đề 4.6 chứng minh số lần rút kỳ vọng của `direct` nhỏ hơn `rejection` khi và chỉ khi thể tích $\mu(E(c)) < \mu(X)$ — đây chính là quy tắc của mode `auto`.
>
> Ablation A3 (50 lần chạy, 5000 mẫu) xác nhận đúng ba điều: trên C2 $\rho=6$, khoảng cách tới tối ưu giảm mạnh từ 36,52% xuống chỉ còn 0,20%, và `direct` chỉ tốn đúng 1 lần rút/mẫu thay vì 54,81 lần của `rejection`. Ngược lại trên C3 4D, do $E(c)$ tràn rộng ngoài bản đồ, `direct` tốn tới 17,67 lần rút/mẫu trong khi `auto` tự chuyển sang `rejection` chỉ tốn 1 lần. Và đúng như Mệnh đề 4.4 dự đoán, ba mode informed cho chi phí cuối không khác biệt ($p_{\min} = 1$).

### Slide 6: Demo Animation (`tree_C1_gap0.03_s100.mp4`) `[03:20 – 04:05]` (~45s)
> *(Hành động: dừng 5 giây trên Slide 6 giới thiệu bối cảnh, sau đó bấm phát video `reports/animation/figures/tree_C1_gap0.03_s100.mp4` toàn màn hình và thuyết minh song song)*
>
> Để thấy rõ sự khác biệt trực quan, mình xin chiếu animation chạy cùng seed 100 trên bản đồ C1 khe hẹp 3%, bên trái là RRT\* và bên phải là Informed RRT\*.
>
> Trong giai đoạn đầu trước khi lọt qua khe, hai cây mọc giống hệt nhau từng nhánh một. Nhưng ngay khoảnh khắc cả hai chạm vùng đích xanh lục, ellipse đỏ $E(c_{\mathrm{best}})$ xuất hiện bên phải. Từ lúc đó, RRT\* bên trái vẫn tiếp tục rải dày đặc các nhánh ra bốn góc bản đồ dù không giúp rút ngắn đường đi; còn Informed RRT\* bên phải dồn 100% mẫu mới vào bên trong ellipse đỏ. Mỗi lần đường màu đen được nối lại ngắn hơn, ellipse lại co hẹp dần quanh đường tối ưu đi sát mép khe, giúp chi phí hội tụ nhanh hơn hẳn.

### Slide 7: Mở rộng — Thuật toán 3: FCITLite `[04:05 – 04:50]` (~45s)
> *(Quay lại Slide 7)*
>
> Ở phần mở rộng, nhóm tiếp cận ý tưởng mới nhất của FCIT\* tại ICRA 2025: thay vì giữ cây và dùng kd-tree với bán kính co dần, ta lấy mẫu theo từng batch 100 đỉnh hợp lệ trong $E(c) \cap X$ và tìm kiếm trực tiếp trên **đồ thị nối đầy đủ**. Nhóm tự cài bản rút gọn gọi là **FCITLite** với hai kỹ thuật giữ bài toán $O(|V|^2)$ cạnh chạy mượt:
>
> Thứ nhất là *kiểm tra lười* kèm bộ nhớ đệm: một cạnh chỉ bị gọi kiểm tra va chạm khi lên tới đầu hàng đợi ưu tiên và chỉ kiểm tối đa 1 lần trong cả lần chạy — thực tế chỉ phải kiểm 3,6% tới 12,1% số cạnh, tiết kiệm 13 đến 45 lần số check. Thứ hai là *hàng đợi phân tán*: mỗi đỉnh đã mở giữ danh sách cạnh ra đã sắp xếp của riêng mình, nên hàng đợi chung $H$ chỉ chứa tối đa $|V|$ phần tử.
>
> Mệnh đề 6.1 chứng minh: nhờ bất đẳng thức tam giác, khóa $f(v,w)$ lấy ra từ $H$ không giảm giống A\* với heuristic nhất quán, nên cạnh hợp lệ đầu tiên chạm đích luôn cho đường ngắn nhất trên đồ thị đầy đủ; và vì đồ thị chứa mọi đồ thị PRM trên cùng tập mẫu nên FCITLite cũng tiệm cận tối ưu.

### Slide 8: Kết quả FCITLite & Profiling kiểm tra va chạm `[04:50 – 05:35]` (~45s)
> Đặt FCITLite với 1000 mẫu cạnh RRT\* và Informed RRT\* 10.000 mẫu cho thấy một bức tranh đối lập rất thú vị theo hình học bài toán.
>
> Trên C3 3D và 4D, với cùng cỡ ngân sách state check (khoảng 120–156 nghìn check), FCITLite đạt chi phí tốt hơn vượt trội: ở 4D chỉ còn **1,1267** lần $c_{\min}$ so với 1,7434 của RRT\* ($p = 4{,}2 \cdot 10^{-17}$), vì đồ thị đầy đủ nối được ngay các cạnh dài mà không bị bước lái $\eta=10$ kìm chân. Ngược lại trên C1, tường chắn kín làm phần lớn cặp đỉnh giữa hai nửa bản đồ đều va chạm, khiến FCITLite tốn gấp 21 lần số check mà không rẻ hơn.
>
> Cuối cùng, Bảng profiling E1 giải thích rõ kiến trúc hai họ: RRT\* chia đều thời gian cho kiểm tra va chạm (31–47%) và kd-tree (29–49%), trong khi FCITLite đưa thời gian láng giềng về 0% và dồn **80,5% đến 86,9%** thời gian vào kiểm tra va chạm. Điều này xác nhận trực tiếp luận điểm của FCIT\* và VAMP: đồ thị nối đầy đủ chỉ thật sự phát huy sức mạnh tối đa khi ghép với bộ kiểm tra va chạm vector hóa bằng SIMD.
>
> Mình xin chuyển sang phần cuối của Kiều Ngân về kết quả thực nghiệm chính, tái hiện bài báo và kết luận.

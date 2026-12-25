# Script Đoạn 3 — Nguyễn Trọng Anh (MSSV: 2670251)
- **Thời lượng mục tiêu:** ~5 phút 15 giây – 5 phút 30 giây (tối thiểu 4 phút)
- **Phạm vi:** Informed RRT\* (Thuật toán 2), chứng minh tập informed, xác suất theo $d$, Ablation A3, **chiếu Video Demo Animation**, Mở rộng FCITLite & Profiling collision checking.
- **Lưu ý khi quay:**
  - Slide đã tự hiển thị tên *Nguyễn Trọng Anh -- 2670251* ở thanh dưới cùng.
  - Ở Slide 6 (Demo trực quan), chuẩn bị sẵn cửa sổ phát `reports/animation/figures/tree_C1_gap0.03_s100.mp4` toàn màn hình để chiếu ~30 giây rồi quay lại Slide 7.

---

### Slide 1 (chuyển mục) + Slide 2: Thuật toán 2 — Informed RRT\* `[00:00 – 00:45]` (~45s)
> Xin chào thầy và các bạn, mình là Nguyễn Trọng Anh. Để khắc phục việc RRT\* lãng phí mẫu ở các vùng không thể cải thiện lời giải, Informed RRT\* chỉ thay duy nhất bước lấy mẫu.
>
> Trước lời giải đầu ($c = \infty$), thuật toán gọi đúng hàm lấy mẫu của RRT\*, nên dựng cùng một cây khi cùng seed. Khi đã có chi phí $c$, mọi mẫu được rút trực tiếp trong ellipsoid tròn xoay $E(c)$ có tiêu điểm $x_{\mathrm{start}}, x_{\mathrm{goal}}$, bán trục dọc $a = c/2$ và $d-1$ bán trục ngang $b = \sqrt{c^2 - c_{\min}^2}/2$, qua phép quay $C \in SO(d)$ tính một lần bằng SVD. Nhóm giữ nguyên $r_n$ và không tỉa cây để tách bạch đúng tác động của bước lấy mẫu.

### Slide 3: Chứng minh tập informed & Lấy mẫu đều `[00:45 – 01:35]` (~50s)
> Hai mệnh đề cốt lõi được chứng minh như sau:
>
> Ở Mệnh đề 4.3, mọi điểm $x$ nằm trên đường $\sigma$ chia $\sigma$ thành hai đoạn; theo bất đẳng thức tam giác, $c(\sigma) \ge \lVert x - x_{\mathrm{start}} \rVert + \lVert x_{\mathrm{goal}} - x \rVert = f(x)$. Do đó nếu $x \notin E(c)$, không đường nào qua $x$ có thể rẻ hơn $c$; tập này cũng là tập chặt nhất khi chưa biết vật cản.
>
> Ở Mệnh đề 4.4, vectơ chuẩn chuẩn hóa $G/\lVert G \rVert$ đều trên mặt cầu đơn vị vì phân bố chuẩn bất biến qua phép quay; bán kính $U^{1/d}$ độc lập có $P(U^{1/d} \le r) = r^d$, nên $z$ đều trong quả cầu đơn vị. Ánh xạ affine lên $E(c)$ có Jacobian hằng $a b^{d-1}$ nên giữ tính đều, và lặp tới khi $x \in X$ lấy phân bố đều trên $E(c) \cap X$, bảo toàn tính PC và AO.

### Slide 4: Xác suất rơi vào $E(c)$ theo số chiều $d$ `[01:35 – 02:20]` (~45s)
> Mệnh đề 4.5 cho cận trên xác suất một mẫu đều trên $X$ rơi vào $E(c)$ là $\mu(E(c))/\mu(X) \propto c(c^2 - c_{\min}^2)^{(d-1)/2}\zeta_d / (2^d \mu(X))$.
>
> Hệ quả rất mạnh: ngay cả khi $X$ là hộp ôm sát $E(c)$, xác suất chỉ là $\zeta_d/2^d$ — giảm từ 78,5% ở 2D xuống 30,8% ở 4D và chỉ còn **1,6%** ở 8D! Ngoài ra khi $c \to c_{\min}$, xác suất giảm theo $(c - c_{\min})^{(d-1)/2}$. Kiểm chứng Monte Carlo 1 triệu mẫu/ô ở Hình 5 cho cả 42/42 ô đạt kiểm định nhị thức chính xác. Ngược lại, khi vật cản buộc đi vòng làm $E(c) \supseteq X$, lấy mẫu informed sẽ trùng với lấy mẫu đều.

### Slide 5: Chi phí lấy mẫu & Ablation A3 `[02:20 – 03:00]` (~40s)
> Mệnh đề 4.6 chứng minh `direct` cần ít lần rút hơn `rejection` khi và chỉ khi $\mu(E(c)) < \mu(X)$ — đúng quy tắc của mode `auto`.
>
> Ablation A3 (50 lần chạy, 5000 mẫu) xác nhận: trên C2 $\rho=6$, khoảng cách tới $c^*$ giảm từ 36,52% xuống 0,20% và `direct` chỉ tốn 1 rút/mẫu thay vì 54,81 của `rejection`. Trên C3 4D, $E(c)$ tràn ngoài bản đồ khiến `direct` tốn 17,67 rút/mẫu, còn `auto` tự chuyển sang `rejection` chỉ tốn 1. Đúng như Mệnh đề 4.4, ba mode informed cho cùng chi phí ($p_{\min} = 1$).

### Slide 6: Demo Animation (`tree_C1_gap0.03_s100.mp4`) `[03:00 – 03:45]` (~45s)
> *(Hành động: chiếu toàn màn hình `reports/animation/figures/tree_C1_gap0.03_s100.mp4` và thuyết minh song song)*
>
> Mình xin chiếu animation chạy cùng seed 100 trên C1 khe 3%, bên trái là RRT\* và bên phải là Informed RRT\*.
>
> Trước khi lọt qua khe, hai cây mọc giống hệt nhau. Ngay khi chạm vùng đích xanh lục, ellipse đỏ $E(c_{\mathrm{best}})$ xuất hiện bên phải: RRT\* bên trái tiếp tục rải nhánh ra khắp bốn góc vô ích, còn Informed RRT\* bên phải dồn toàn bộ mẫu mới vào trong ellipse đỏ. Mỗi khi đường màu đen ngắn lại, ellipse co hẹp dần quanh lối tối ưu sát mép khe, giúp hội tụ nhanh hơn hẳn.

### Slide 7: Mở rộng — Thuật toán 3: FCITLite `[03:45 – 04:30]` (~45s)
> *(Quay lại Slide 7)*
>
> Ở phần mở rộng, lấy cảm hứng từ FCIT\* tại ICRA 2025, nhóm tự cài **FCITLite**: lấy mẫu theo batch 100 đỉnh hợp lệ trong $E(c) \cap X$, bỏ hẳn kd-tree và tìm trực tiếp trên **đồ thị nối đầy đủ**.
>
> Hai kỹ thuật giữ chi phí hợp lý là: *kiểm tra lười kèm bộ nhớ đệm* (mỗi cạnh chỉ kiểm khi lên đầu hàng đợi và tối đa 1 lần $\Rightarrow$ chỉ kiểm 3,6%–12,1% số cạnh, tiết kiệm 13–45 lần check) và *hàng đợi phân tán* (mỗi đỉnh giữ hàng đợi cạnh ra đã sắp, nên hàng đợi chung $H$ có tối đa $|V|$ phần tử). Mệnh đề 6.1 chứng minh khóa $f(v,w)$ lấy ra không giảm như A\* nhất quán nên cạnh hợp lệ đầu tiên chạm đích cho đường ngắn nhất trên đồ thị đầy đủ, và vì chứa mọi đồ thị PRM nên FCITLite tiệm cận tối ưu.

### Slide 8: Kết quả FCITLite & Profiling kiểm tra va chạm `[04:30 – 05:15]` (~45s)
> So sánh FCITLite (1000 mẫu) với RRT\* và Informed RRT\* (10.000 mẫu): trên C3 3D và 4D, với cùng cỡ state check (120–156 nghìn), FCITLite cho chi phí vượt trội — ở 4D đạt **1,1267** so với 1,7434 của RRT\* ($p = 4{,}2 \cdot 10^{-17}$) vì nối được ngay các cạnh dài qua không gian. Ngược lại trên C1, tường chắn kín làm phần lớn cặp cạnh va chạm nên FCITLite tốn gấp 21 lần số check.
>
> Bảng profiling E1 cho thấy RRT\* chia đều thời gian cho kiểm tra va chạm (31–47%) và kd-tree (29–49%), còn FCITLite đưa láng giềng về 0% và dồn **80,5%–86,9%** thời gian vào kiểm tra va chạm — khẳng định luận điểm của FCIT\* và VAMP rằng đồ thị đầy đủ chỉ phát huy tối đa khi đi kèm kiểm tra va chạm vector hóa SIMD.
>
> Mình xin chuyển sang phần cuối của Kiều Ngân về thực nghiệm chính, tái hiện bài báo và kết luận.

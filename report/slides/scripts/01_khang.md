# Script Đoạn 1 — Bùi Quốc Khang (MSSV: 2670303)
- **Thời lượng mục tiêu:** ~5 phút 15 giây – 5 phút 30 giây (tối thiểu 4 phút)
- **Phạm vi:** Mở đầu, Tổng quan, Phát biểu bài toán & Độ khó, Bộ kiểm tra va chạm, 3 lớp môi trường C1–C3, kd-tree & Ablation A1.
- **Lưu ý khi quay:** Slide đã tự hiển thị tên *Bùi Quốc Khang -- 2670303* ở thanh dưới cùng.

---

### Slide 1–2: Trang bìa & Cấu trúc trình bày `[00:00 – 00:30]` (~30s)
> Xin chào thầy và các bạn. Mình là Bùi Quốc Khang, đại diện nhóm NMMB mở đầu Bài tập lớn môn Giải thuật Nâng cao với Chủ đề 1: *Informed và batch sampling-based planning*.
>
> Bài trình bày chia làm 4 đoạn theo 4 thành viên: mình trình bày bài toán, độ khó, môi trường và kd-tree; Hoàng Anh trình bày RRT\* và độ phức tạp; Trọng Anh trình bày Informed RRT\*, chiếu demo và mở rộng FCITLite; cuối cùng Kiều Ngân báo cáo thực nghiệm, tái hiện bài báo và kết luận.

### Slide 3: Tổng quan bài toán & các hướng tiếp cận `[00:30 – 01:20]` (~50s)
> Lập kế hoạch chuyển động tìm đường đi ngắn, không va chạm từ điểm đầu tới điểm đích trong $\mathbb{R}^d$. Nếu chia lưới, với $k$ ô mỗi trục ta có $k^d$ ô, bùng nổ hàm mũ theo $d$. Các planner lấy mẫu chỉ hỏi một oracle kiểm tra va chạm, đổi lại là bảo đảm xác suất khi số mẫu tiến ra vô hạn.
>
> Năm hướng chính gồm: RRT-Connect tìm rất nhanh một lời giải nhưng không tối ưu; RRT\* thêm chọn cha và nối lại nên tiệm cận tối ưu nhưng vẫn rải mẫu ở vùng vô ích; Informed RRT\* gom mẫu vào ellipsoid $E(c)$; BIT\* và EIT\* tìm kiếm theo batch; còn VAMP vector hóa kiểm tra va chạm bằng SIMD, mở đường cho FCIT\* bỏ hẳn kd-tree để tìm trên đồ thị nối đầy đủ.
>
> Nhóm tự cài đặt toàn bộ lõi từ RRT\*, Informed RRT\*, bộ lấy mẫu ellipsoid, kd-tree, bộ kiểm tra va chạm đến FCITLite, và so với 3 baseline của OMPL đi qua đúng một bộ kiểm tra va chạm chung.

### Slide 4: Phát biểu hình thức & Độ khó `[01:20 – 02:20]` (~60s)
> Không gian cấu hình là hộp $X \subset \mathbb{R}^d$ ($d=2,3,4$), vật cản là hợp của $m$ hộp đóng, không gian tự do là $X_{\mathrm{free}}$. Đầu vào gồm $X$, start, goal, oracle kiểm tra $x \in X_{\mathrm{free}}$ và ngân sách; đầu ra là đường liên tục $\sigma \subset X_{\mathrm{free}}$ cực tiểu hóa độ dài $c(\sigma)$. Khoảng cách thẳng $c_{\min}$ là cận dưới, nên $(c - c_{\min})/c_{\min}$ luôn là cận trên của optimality gap thật khi chưa biết $c^*$.
>
> Về độ khó: tổng quát khi $d$ là đầu vào, bài toán tồn tại đường đi là PSPACE-hard theo Reif 1979; đường ngắn nhất 3D giữa đa diện là NP-hard theo Canny và Reif 1987; đa giác 2D giải được đa thức bằng visibility graph.
>
> Riêng trường hợp $m$ hộp tường minh và $d$ cố định, nhóm chứng minh ở Mệnh đề 2.3 rằng các đầu mút hộp chia mỗi trục thành tối đa $4m+3$ điểm và khoảng mở, cho đồ thị ô lồi tối đa $(4m+3)^d$ đỉnh quyết định sự tồn tại đường đi. Tuy nhiên số ô vẫn hàm mũ theo $d$ và cần biết tường minh $X_{\mathrm{obs}}$, nên planner lấy mẫu chỉ dùng oracle vẫn rất cần thiết.

### Slide 5: Bộ kiểm tra va chạm & 3 lớp môi trường C1–C3 `[02:20 – 03:25]` (~65s)
> Cạnh $[a, b]$ được kiểm tại $k = \max(1, \lceil \lVert b-a \rVert / \delta \rceil)$ điểm cách đều, dừng ngay ở va chạm đầu tiên. Phép kiểm tra này không bao giờ từ chối cạnh hợp lệ, và cạnh được nhận chỉ có thể cắt góc hộp sâu tối đa $\delta/2$ mà không xuyên vật cản dày ít nhất $\delta$.
>
> Mỗi điểm đánh giá tính là 1 state check — thước đo chung không phụ thuộc ngôn ngữ giữa mã Python của nhóm và C++ của OMPL.
>
> Ba lớp môi trường tách riêng tập chỉnh tham số (seed 0–9) và tập báo cáo (seed từ 100): C1 là tường chắn kín 2D có khe hẹp 2–5%; C2 là một hộp giữa bản đồ mở rộng theo tỷ lệ $\rho$ từ 1 đến 6 — cả hai có công thức đóng cho $c^*$; C3 là 30 đến 40 hộp ngẫu nhiên ở 3D và 4D. Để không thiên vị planner nào, mọi seed C3 được chứng nhận khả thi bằng thuật toán duyệt lưới tất định + giao đoạn–hộp chính xác, cho luôn cận trên $c^* \le 1{,}182\,c_{\min}$ (3D) và $1{,}145\,c_{\min}$ (4D).

### Slide 6: Cấu trúc láng giềng gần — kd-tree tự cài `[03:25 – 04:20]` (~55s)
> Mỗi vòng RRT\* cần một truy vấn `Nearest`, một truy vấn `Near` bán kính $r_n$ và một phép chèn. Nhóm tự cài kd-tree chèn tăng dần: lá chứa tối đa 32 điểm, khi tràn tách tại trung vị trục trải rộng nhất.
>
> Tính đúng của việc cắt nhánh đến từ cận dưới trực tiếp: nếu hiệu tọa độ trên trục tách là $\mathit{diff}$, mọi điểm bên kia ngưỡng cách điểm truy vấn ít nhất $|\mathit{diff}|$, nên chỉ bỏ cây con khi $|\mathit{diff}|$ vượt đáp án hiện có.
>
> Về độ phức tạp, duyệt toàn bộ tốn $\Theta(nd)$, còn kd-tree tốn $O(h + \ell L d)$ và bộ nhớ $O(nd)$. Trường hợp xấu nhất khi chèn theo $x_1$ tăng dần ở $n=10^5$ làm cây sâu tới 92 tầng ở 2D, nhưng với chèn ngẫu nhiên như khi lấy mẫu, cây chỉ sâu 15 tầng — chỉ vượt $\log_2(n/L)$ từ 2 đến 3,4 tầng.

### Slide 7: Ablation A1 — kd-tree vs duyệt toàn bộ `[04:20 – 05:15]` (~55s)
> Hình Ablation A1 so thời gian truy vấn của kd-tree với duyệt toàn bộ vector hóa bằng numpy theo thang bán kính RRT\*.
>
> Ở 2D, kd-tree vượt duyệt toàn bộ từ $n = 1000$ với `Nearest` và từ $n = 2000$ với `Near`; tại $n = 10^5$ chỉ mất 35 micro-giây so với 2430 micro-giây (nhanh hơn gần 70 lần). Lên 4D, cận theo một trục yếu đi nên điểm cắt lùi tới $n = 3000$ và $10\,000$. Khi $n$ nhỏ, duyệt toàn bộ thắng vì chỉ tốn 1 lời gọi C/numpy, không mất chi phí Python ở từng nút.
>
> Mình xin chuyển sang phần của Hoàng Anh về thuật toán RRT\* và phân tích độ phức tạp.

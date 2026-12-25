# Script Đoạn 1 — Bùi Quốc Khang (MSSV: 2670303)
- **Thời lượng mục tiêu:** ~5 phút 30 giây (tối thiểu 4 phút)
- **Phạm vi:** Mở đầu, Tổng quan, Phát biểu bài toán & Độ khó, Bộ kiểm tra va chạm, 3 lớp môi trường C1–C3, kd-tree & Ablation A1.
- **Lưu ý khi quay:** Slide đã tự hiển thị tên *Bùi Quốc Khang -- 2670303* ở thanh dưới cùng.

---

### Slide 1–2: Trang bìa & Cấu trúc trình bày `[00:00 – 00:35]` (~35s)
> Xin chào thầy và các bạn. Mình là Bùi Quốc Khang, đại diện nhóm NMMB mở đầu phần trình bày Bài tập lớn môn Giải thuật Nâng cao với Chủ đề 1: *Informed và batch sampling-based planning*.
>
> Bài trình bày của nhóm gồm 4 phần tương ứng 4 thành viên. Mình sẽ trình bày phần đầu về bài toán, độ khó, môi trường và cấu trúc dữ liệu kd-tree. Tiếp theo, Hoàng Anh sẽ trình bày RRT\* và phân tích độ phức tạp. Trọng Anh sẽ trình bày Informed RRT\*, chiếu demo trực quan và phần mở rộng FCITLite. Cuối cùng, Kiều Ngân sẽ báo cáo thực nghiệm, tái hiện bài báo và kết luận.

### Slide 3: Tổng quan bài toán & các hướng tiếp cận `[00:35 – 01:30]` (~55s)
> Bài toán lập kế hoạch chuyển động yêu cầu tìm một đường đi không va chạm, độ dài càng ngắn càng tốt từ điểm đầu đến điểm đích trong không gian $\mathbb{R}^d$.
>
> Nếu giải trực tiếp bằng chia lưới, với $k$ ô mỗi trục ta có $k^d$ ô, chi phí bùng nổ theo hàm mũ của số chiều và lời giải chỉ tối ưu theo độ phân giải lưới. Các thuật toán lấy mẫu tránh dựng tường minh vùng vật cản mà chỉ truy vấn một bộ kiểm tra va chạm, đổi lại bảo đảm của chúng là bảo đảm xác suất khi số mẫu tiến ra vô hạn.
>
> Trên bảng là 5 mốc tiếp cận chính: RRT-Connect tìm rất nhanh một lời giải nhưng không tối ưu chi phí. RRT\* bổ sung bước chọn cha và nối lại nên tiệm cận tối ưu, nhưng sau lời giải đầu vẫn rải mẫu khắp cả những vùng không thể cải thiện chi phí. Informed RRT\* chỉ lấy mẫu trong ellipsoid $E(c)$. BIT\* và EIT\* tìm kiếm theo batch với heuristic. Gần đây nhất, VAMP vector hóa kiểm tra va chạm bằng SIMD, mở đường cho FCIT\* bỏ hẳn kd-tree và tìm trực tiếp trên đồ thị nối đầy đủ.
>
> Trong bài này, nhóm tự cài đặt toàn bộ lõi gồm RRT\*, Informed RRT\*, bộ lấy mẫu ellipsoid, kd-tree, bộ kiểm tra va chạm và bản rút gọn FCITLite, rồi so sánh với 3 planner baseline của OMPL đi qua đúng cùng một bộ kiểm tra va chạm.

### Slide 4: Phát biểu hình thức & Độ khó `[01:30 – 02:35]` (~65s)
> Về định nghĩa hình thức, không gian cấu hình là hộp $X \subset \mathbb{R}^d$ với $d$ từ 2 tới 4, vật cản là hợp của $m$ hộp đóng song song các trục, và không gian tự do là phần bù $X_{\mathrm{free}}$. Đầu vào gồm $X$, điểm đầu, điểm đích, một oracle trả lời trạng thái có thuộc $X_{\mathrm{free}}$ không, và ngân sách. Đầu ra là đường liên tục $\sigma$ nằm trọn trong $X_{\mathrm{free}}$ cực tiểu hóa độ dài Euclid $c(\sigma)$.
>
> Theo bất đẳng thức tam giác, khoảng cách thẳng $c_{\min}$ là cận dưới của mọi đường khả thi, nên khoảng cách tương đối tới $c_{\min}$ luôn là cận trên của optimality gap thật khi ta không tính được $c^*$ chính xác.
>
> Về độ khó: cần tách bài toán tổng quát với trường hợp riêng của nhóm. Tổng quát khi $d$ là đầu vào, quyết định tồn tại đường đi là PSPACE-hard theo Reif 1979; tìm đường ngắn nhất giữa đa diện trong 3D là NP-hard theo Canny và Reif 1987; còn đa giác 2D giải được đa thức bằng visibility graph.
>
> Riêng với robot điểm, $m$ hộp cho tường minh và $d$ cố định, nhóm chứng minh ở Mệnh đề 2.3 rằng các đầu mút của $m$ hộp chia mỗi trục thành không quá $4m+3$ điểm và khoảng mở, tạo thành đồ thị các ô lồi có tối đa $(4m+3)^d$ đỉnh; đường đi tồn tại khi và chỉ khi hai ô chứa start và goal liên thông. Dù vậy số ô vẫn hàm mũ theo $d$ và đòi hỏi biết tường minh vật cản — đó là lý do các planner lấy mẫu chỉ cần oracle vẫn rất quan trọng.

### Slide 5: Bộ kiểm tra va chạm & 3 lớp môi trường C1–C3 `[02:35 – 03:40]` (~65s)
> Để kiểm tra một cạnh $[a, b]$, bộ kiểm tra đánh giá $k = \max(1, \lceil \lVert b-a \rVert / \delta \rceil)$ điểm cách đều và dừng ngay tại điểm va chạm đầu tiên. Phép kiểm tra này có hai tính chất quan trọng: thứ nhất, không bao giờ từ chối cạnh hợp lệ; thứ hai, một cạnh được chấp nhận chỉ có thể cắt góc hộp sâu tối đa $\delta/2$, và không bao giờ xuyên qua vật cản dày ít nhất $\delta$.
>
> Mỗi lần đánh giá một điểm được đếm là 1 state check. Vì cả mã Python của nhóm lẫn mã C++ của OMPL đều đi qua đúng bộ kiểm tra này, số state check là thước đo chi phí công bằng, không phụ thuộc ngôn ngữ lập trình.
>
> Nhóm xây dựng 3 lớp môi trường tách biệt giữa tập chỉnh tham số (seed 0–9) và tập báo cáo (seed từ 100): C1 là bản đồ 2D có bức tường chắn kín với khe hẹp 2–5%; C2 là một hộp nằm giữa bản đồ mở rộng dần theo tỷ lệ $\rho$ từ 1 đến 6 theo bài báo Informed RRT\* — cả C1 và C2 đều có công thức đóng cho $c^*$; còn C3 là 30 đến 40 hộp ngẫu nhiên trong $\mathbb{R}^3$ và $\mathbb{R}^4$. Để không thiên vị planner nào khi lọc bản đồ C3, mỗi seed đều được chứng nhận khả thi bằng một thuật toán duyệt lưới tất định kết hợp giao đoạn–hộp chính xác, cho luôn cận trên $c^* \le 1{,}182\,c_{\min}$ ở $d=3$ và $1{,}145\,c_{\min}$ ở $d=4$.

### Slide 6: Cấu trúc láng giềng gần: kd-tree tự cài `[03:40 – 04:35]` (~55s)
> Ở mỗi vòng lặp, RRT\* cần một truy vấn điểm gần nhất, một truy vấn tất cả điểm trong bán kính $r_n$, và một phép chèn. Nhóm tự cài một kd-tree chèn tăng dần: mỗi nút trong lưu trục tách và ngưỡng, mỗi lá chứa tối đa 32 điểm, khi đầy thì tách tại trung vị của trục có độ trải lớn nhất.
>
> Tính đúng của truy vấn dựa trên cận dưới hình học đơn giản: nếu hiệu tọa độ trên trục tách là $\mathit{diff}$, mọi điểm ở phía bên kia siêu phẳng tách cách điểm truy vấn ít nhất $|\mathit{diff}|$. Nhờ đó ta chỉ cắt nhánh khi $|\mathit{diff}|$ vượt đáp án tốt nhất hiện có, không bao giờ bỏ sót láng giềng thật.
>
> Về độ phức tạp, duyệt toàn bộ luôn tốn $\Theta(nd)$, còn kd-tree tốn $O(h + \ell L d)$ với $h$ là độ sâu cây và $\ell$ là số lá phải duyệt, bộ nhớ $O(nd)$. Dù trường hợp xấu nhất vẫn là $O(nd)$ — chẳng hạn chèn theo $x_1$ tăng dần ở $n = 10^5$ làm cây sâu tới 92 tầng ở 2D — nhưng với thứ tự chèn ngẫu nhiên như khi planner lấy mẫu, cây chỉ sâu 15 tầng, gần sát mức cân bằng lý tưởng $\log_2(n/L)$.

### Slide 7: Ablation A1 — kd-tree vs duyệt toàn bộ `[04:35 – 05:30]` (~55s)
> Hình Ablation A1 so sánh trực tiếp thời gian trung vị mỗi truy vấn của kd-tree tự cài với cách duyệt toàn bộ vector hóa bằng numpy, theo đúng thang bán kính của RRT\*.
>
> Ở 2D, kd-tree vượt duyệt toàn bộ ngay từ $n = 1000$ với truy vấn điểm gần nhất và từ $n = 2000$ với truy vấn bán kính. Tới $n = 10^5$, kd-tree chỉ mất 35 micro-giây so với 2430 micro-giây của duyệt toàn bộ, nhanh hơn gần 70 lần.
>
> Lên 4D, do cận theo từng trục yếu đi khi số chiều tăng, mốc cắt lùi lên $n = 3000$ và $10\,000$. Khi $n$ rất nhỏ, duyệt toàn bộ nhanh hơn vì chỉ tốn một lời gọi numpy ở tầng C trong khi kd-tree phải trả chi phí duyệt nút bằng Python.
>
> Như vậy nền tảng môi trường, bộ kiểm tra va chạm và kd-tree đã sẵn sàng. Mình xin chuyển sang phần tiếp theo của Hoàng Anh về thuật toán RRT\* và phân tích độ phức tạp.

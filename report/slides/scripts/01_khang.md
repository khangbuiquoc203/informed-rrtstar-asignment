# Script Đoạn 1 — Bùi Quốc Khang (MSSV: 2670303)
- **Thời lượng mục tiêu:** 5–6 phút (tối thiểu 4 phút). Mốc thời gian ước lượng ở tốc độ khoảng 230 tiếng/phút; mỗi người đọc thử có bấm giờ trước khi quay.
- **Phạm vi:** Mở đầu, tổng quan, phát biểu bài toán & độ khó, bộ kiểm tra va chạm, 3 lớp môi trường C1–C3, kd-tree & Ablation A1.
- **Lưu ý khi quay:** Slide đã tự hiển thị tên *Bùi Quốc Khang -- 2670303* ở thanh dưới cùng. Số slide trong script là số ở góc phải của thanh đó.

---

### Slide 1–2: Trang bìa & Cấu trúc trình bày `[00:00 – 00:30]` (~30s)
> Xin chào thầy và các bạn. Mình là Bùi Quốc Khang, đại diện nhóm NMMB mở đầu Bài tập lớn môn Giải thuật Nâng cao với Chủ đề 1: *Informed và batch sampling-based planning*.
>
> Bài trình bày chia làm 4 đoạn theo 4 thành viên: mình trình bày bài toán, độ khó, môi trường và kd-tree; Hoàng Anh trình bày RRT\* và độ phức tạp; Trọng Anh trình bày Informed RRT\*, chiếu demo và mở rộng FCITLite; cuối cùng Kiều Ngân báo cáo thực nghiệm, tái hiện bài báo và kết luận.

### Slide 3–4: Chuyển mục & Tổng quan bài toán `[00:30 – 01:30]` (~60s)
> Lập kế hoạch chuyển động tìm đường đi ngắn, không va chạm từ điểm đầu tới điểm đích trong $\mathbb{R}^d$. Nếu chia lưới, với $k$ ô mỗi trục ta có $k^d$ ô, bùng nổ hàm mũ theo $d$. Các planner lấy mẫu chỉ hỏi một oracle kiểm tra va chạm, đổi lại chỉ có bảo đảm xác suất khi số mẫu tiến ra vô hạn.
>
> Năm hướng chính gồm: RRT-Connect tìm rất nhanh một lời giải nhưng không cải thiện nó; RRT\* thêm chọn cha và nối lại nên tiệm cận tối ưu, nhưng vẫn rải mẫu ở vùng vô ích; Informed RRT\* gom mẫu vào ellipsoid $E(c)$; BIT\*, AIT\*, EIT\* tìm kiếm theo batch; và FCIT\* dựa vào phép kiểm tra va chạm vector hóa của VAMP để bỏ hẳn cấu trúc láng giềng gần, tìm trên đồ thị nối đầy đủ.
>
> Nhóm tự cài đặt toàn bộ lõi: RRT\*, Informed RRT\*, bộ lấy mẫu ellipsoid, kd-tree, bộ kiểm tra va chạm và FCITLite, rồi so với 3 baseline của OMPL đi qua cùng một bộ kiểm tra va chạm.

### Slide 5: Phát biểu hình thức & Độ khó `[01:30 – 02:40]` (~70s)
> Không gian cấu hình là hộp $X$ trong $\mathbb{R}^d$, với $d$ từ 2 tới 4; vật cản là hợp của $m$ hộp. Đầu vào gồm $X$, điểm đầu, điểm đích, oracle kiểm tra một trạng thái có tự do hay không, và ngân sách. Đầu ra là một đường liên tục nằm trong $X_{\mathrm{free}}$, càng ngắn càng tốt. Khoảng cách thẳng $c_{\min}$ là cận dưới của $c^*$, nên khi chưa biết $c^*$, sai lệch tương đối so với $c_{\min}$ luôn là cận trên của optimality gap thật.
>
> Về độ khó: khi $d$ là một phần của đầu vào, bài toán tồn tại đường đi là PSPACE-hard theo Reif 1979; đường ngắn nhất giữa các đa diện trong không gian 3 chiều là NP-hard theo Canny và Reif 1987; còn với đa giác 2D thì giải được trong thời gian đa thức bằng visibility graph.
>
> Riêng trường hợp $m$ hộp cho tường minh và $d$ cố định, nhóm chứng minh ở Mệnh đề 2.3 rằng các đầu mút hộp chia mỗi trục thành không quá $4m+3$ điểm và khoảng mở, nên một đồ thị ô có không quá $(4m+3)^d$ đỉnh quyết định được có đường đi hay không. Nhưng số ô vẫn tăng theo hàm mũ của $d$, và cách này cần biết tường minh vật cản. Planner lấy mẫu thì chỉ cần oracle.

### Slide 6: Bộ kiểm tra va chạm & 3 lớp môi trường C1–C3 `[02:40 – 03:45]` (~65s)
> Cạnh $[a, b]$ được kiểm tại các điểm cách đều, bước không quá $\delta$, và dừng ngay ở va chạm đầu tiên. Phép kiểm tra này không bao giờ từ chối cạnh hợp lệ; cạnh được nhận chỉ có thể cắt góc hộp sâu tối đa $\delta/2$, không xuyên được vật cản dày ít nhất $\delta$. Mỗi điểm được đánh giá tính là 1 state check: đây là thước đo chung giữa mã Python của nhóm và mã C++ của OMPL.
>
> Có ba lớp môi trường. C1 là tường kín 2D có một khe hẹp 2 tới 5%. C2 là một hộp nằm giữa, bản đồ rộng dần theo tỷ lệ $\rho$ từ 1 đến 6. Hai lớp này có công thức đóng cho $c^*$. C3 gồm 30 hộp ngẫu nhiên trong 3 chiều và 40 hộp trong 4 chiều. Seed 0 đến 9 chỉ dùng để phát triển, seed từ 100 dùng để báo cáo.
>
> Để không thiên vị planner nào, mọi seed C3 được dùng đều có chứng chỉ khả thi từ một thuật toán tất định: tìm đường trên lưới rồi kiểm bằng phép giao đoạn–hộp chính xác. Chứng chỉ này cho luôn cận trên của $c^*$: trên hai instance báo cáo là 1,182 lần $c_{\min}$ ở 3 chiều và 1,145 lần ở 4 chiều.

### Slide 7: Cấu trúc láng giềng gần — kd-tree tự cài `[03:45 – 04:35]` (~50s)
> Mỗi vòng RRT\* cần một truy vấn `Nearest`, một truy vấn `Near` bán kính $r_n$ và một phép chèn. Nhóm tự cài kd-tree chèn tăng dần: lá chứa tối đa 32 điểm, khi tràn thì tách tại trung vị của trục trải rộng nhất.
>
> Việc cắt nhánh đúng vì: nếu hiệu tọa độ trên trục tách là $\mathit{diff}$, mọi điểm bên kia ngưỡng cách điểm truy vấn ít nhất $|\mathit{diff}|$, nên chỉ bỏ cây con khi $|\mathit{diff}|$ đã vượt đáp án hiện có.
>
> Duyệt toàn bộ tốn $\Theta(nd)$ mỗi truy vấn. Kd-tree tốn $O(h + \ell L d)$, với $h$ là độ sâu cây và $\ell$ là số lá phải duyệt; xấu nhất vẫn là $O(nd)$. Khi chèn ngẫu nhiên, như lúc lấy mẫu, độ sâu chỉ vượt $\log_2(n/L)$ từ 2 đến 3,4 tầng. Một thứ tự chèn xấu, ví dụ $x_1$ tăng dần, có thể làm cây 100 nghìn điểm trong 2 chiều sâu tới 92 tầng thay vì 15.

### Slide 8: Ablation A1 — kd-tree so với duyệt toàn bộ `[04:35 – 05:20]` (~45s)
> Ablation A1 so thời gian truy vấn của kd-tree với cách duyệt toàn bộ vector hóa bằng numpy, bán kính lấy theo thang của RRT\*.
>
> Ở 2 chiều, kd-tree nhanh hơn ngay từ $n = 1000$, mốc nhỏ nhất đã đo, với `Nearest`, và từ $n = 2000$ với `Near`. Ở $n = 100$ nghìn, một truy vấn `Nearest` mất 35 micro-giây so với 2430 micro-giây, nhanh hơn gần 70 lần. Lên 4 chiều, cận theo một trục yếu đi nên điểm cắt lùi tới $n = 3000$ và $10\,000$. Khi $n$ nhỏ hơn các mốc này, duyệt toàn bộ thắng vì chỉ tốn một lời gọi numpy, không mất chi phí Python ở từng nút.
>
> Mình xin chuyển sang phần của Hoàng Anh về thuật toán RRT\* và phân tích độ phức tạp.

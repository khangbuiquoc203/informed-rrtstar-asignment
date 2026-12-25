# Script Đoạn 2 — Trịnh Hoàng Anh (MSSV: 2670250)
- **Thời lượng mục tiêu:** ~5 phút 30 giây (tối thiểu 4 phút)
- **Phạm vi:** Thuật toán RRT\*, bất biến cây & chứng minh không chu trình, phân biệt PC vs AO & ngưỡng $\gamma^*$, độ phức tạp hai chế độ, đồ thị log–log & Ablation A2.
- **Lưu ý khi quay:** Slide đã tự hiển thị tên *Trịnh Hoàng Anh -- 2670250* ở thanh dưới cùng.

---

### Slide 1 (chuyển mục) + Slide 2: Thuật toán 1 — RRT\* `[00:00 – 01:00]` (~60s)
> Xin chào thầy và các bạn, mình là Trịnh Hoàng Anh. Mình xin trình bày phần cài đặt và phân tích thuật toán RRT\*.
>
> Giống RRT, mỗi vòng lặp RRT\* lấy một mẫu $x_{\mathrm{rand}}$, tìm đỉnh gần nhất $v$, rồi lái một bước không quá $\eta$ để tạo đỉnh mới $x_{\mathrm{new}}$. Nếu cạnh $v \to x_{\mathrm{new}}$ hợp lệ, RRT\* thực hiện hai bước cốt lõi trong tập láng giềng $N$ nằm trong bán kính $r_n = \min\{\gamma(\log n / n)^{1/d}, \eta\}$.
>
> Thứ nhất là bước chọn cha: thay vì kiểm tra va chạm toàn bộ láng giềng như mã giả gốc, nhóm sắp xếp ứng viên theo chi phí tiềm năng $g(u) + \lVert x_u - x_{\mathrm{new}} \rVert$ và dừng ngay ở ứng viên hợp lệ đầu tiên, giống OMPL. Cha chọn ra hoàn toàn giống bản gốc nhưng tiết kiệm đáng kể số lần kiểm tra cạnh.
>
> Thứ hai là bước nối lại (rewire): với mọi láng giềng $u$ mà đi qua $x_{\mathrm{new}}$ rẻ hơn $g(u)$, nếu cạnh hợp lệ thì đổi cha của $u$ sang $x_{\mathrm{new}}$ và cập nhật lại chi phí cây con. Cạnh nào đã kiểm ở bước chọn cha được dùng lại kết quả, không kiểm lần hai. Ngoài ra, tham số `rewire=False` biến RRT\* thành đúng RRT với cùng dãy đỉnh khi cùng seed, giúp đối chiếu trực tiếp.

### Slide 3: Tính đúng — Bất biến cây & Chứng minh không chu trình `[01:00 – 01:55]` (~55s)
> Để bảo đảm cài đặt đúng, cây của nhóm duy trì 4 bất biến sau mọi vòng lặp: (T1) chi phí $g(u)$ bằng đúng $g(\mathrm{cha}(u)) + \ell(u)$ không cần dung sai; (T2) $\ell(u)$ khớp khoảng cách Euclid; (T3) các con trỏ cha luôn tạo thành một cây gốc $x_{\mathrm{start}}$ không có chu trình; và (T4) danh sách con khớp đúng con trỏ cha.
>
> Điểm dễ sai nhất khi cài RRT\* là bước nối lại có thể tạo chu trình hay không. Mệnh đề 4.1 chứng minh điều này không bao giờ xảy ra: vì độ dài cạnh không âm và phép cộng dấu phẩy động số không âm là đơn điệu, mọi đỉnh $w$ nằm trong cây con của $u$ đều có $g(w) \ge g(u)$. Mặt khác, ta chỉ nối lại $u$ vào $x_{\mathrm{new}}$ khi $g(x_{\mathrm{new}}) + \lVert x_{\mathrm{new}} - x_u \rVert < g(u)$, suy ra $g(x_{\mathrm{new}}) < g(u)$. Do đó $x_{\mathrm{new}}$ chắc chắn nằm ngoài cây con của $u$, nên việc đổi cha không thể tạo chu trình. Sau đó `SetParent` duyệt cây con từ trên xuống để khôi phục đẳng thức (T1).
>
> Toàn bộ 4 bất biến được kiểm trong unit test, và trên cả 2100 lần chạy thí nghiệm chính, runner kiểm tra lại độc lập: 0 vi phạm bất biến và 0 đường đi không hợp lệ.

### Slide 4: Phân biệt PC vs AO & Ngưỡng $\gamma^*$ `[01:55 – 02:50]` (~55s)
> Tiếp theo, cần phân biệt rõ hai loại bảo đảm xác suất. Một thuật toán là *đầy đủ xác suất* (PC) nếu khi bài toán có lời giải độ thoáng dương, xác suất tìm được *một* lời giải bất kỳ tiến về 1 khi số mẫu $n \to \infty$. Còn *tiệm cận tối ưu* (AO) đòi hỏi mạnh hơn: chi phí tốt nhất $c_n$ hội tụ hầu chắc chắn về đúng chi phí tối ưu $c^*$.
>
> PC không suy ra AO: Karaman và Frazzoli năm 2011 chứng minh RRT là PC nhưng chi phí hầu chắc chắn hội tụ về giá trị lớn hơn $c^*$. Ngược lại, RRT\* thêm đúng tập đỉnh như RRT khi cùng dãy mẫu nên thừa hưởng tính PC, đồng thời đạt tính AO khi hằng số bán kính $\gamma$ vượt ngưỡng $\gamma^* = (2(1+1/d))^{1/d}(\mu(X_{\mathrm{free}})/\zeta_d)^{1/d}$.
>
> Trực giác là khi $\gamma > \gamma^*$, số đỉnh kỳ vọng trong quả cầu bán kính $r_n$ tăng cỡ $O(\log n)$ đủ lớn để phủ một chuỗi quả cầu dọc mọi đường gần tối ưu, giúp chọn cha và nối lại lần ra đường tối ưu. Nếu $\gamma$ quá nhỏ, quả cầu thường rỗng và RRT\* suy biến về RRT. Nhóm cũng ghi nhận kết quả của Solovey và cộng sự tại ICRA 2020 chỉ ra lỗ hổng trong chứng minh gốc và đề xuất tăng bán kính theo mũ $1/(d+1)$; nhóm giữ ngưỡng gốc làm mặc định như OMPL và khảo sát trực tiếp số mũ $1/(d+1)$ ở Ablation A2.

### Slide 5: Độ phức tạp mỗi vòng lặp — Hai chế độ của $r_n$ `[02:50 – 03:45]` (~55s)
> Bảng bên trái tóm tắt chi phí từng bước trong một vòng lặp của RRT\* với kd-tree: truy vấn `Nearest` kỳ vọng $O(\log n)$, `Near` tốn $O(\log n + |X_{\mathrm{near}}|)$, chọn cha và nối lại tốn tối đa $|X_{\mathrm{near}}|$ phép kiểm tra cạnh (mỗi cạnh $O((\eta/\delta)md)$), và tổng bộ nhớ là $O(nd)$.
>
> Điểm quan trọng khi phân tích thực tế là số láng giềng kỳ vọng $\mathbb{E}|X_{\mathrm{near}}|$ có **hai chế độ**, phân cách bởi ngưỡng $n^*$ nơi $\gamma(\log n^* / n^*)^{1/d} = \eta$.
>
> Khi $n < n^*$, bán kính $r_n$ bị chặn ở bước lái $\eta$ nên số láng giềng tăng tuyến tính theo $n$, khiến $n$ vòng lặp có xu hướng $O(n^2)$ với hằng số nhỏ. Chỉ khi $n \ge n^*$, $r_n$ mới thực sự co theo $(\log n / n)^{1/d}$, giữ $\mathbb{E}|X_{\mathrm{near}}| = O(\log n)$ và tổng thời gian là $O(n \log n)$.
>
> Tính cụ thể cho các bản đồ của nhóm: trên C1 2D, $n^*$ chỉ khoảng 3843 nên thuật toán sớm vào chế độ $O(n\log n)$. Trên C3 3D, $n^* \approx 7609$. Đặc biệt trên C3 4D với $\eta = 10$, $n^*$ lên tới hơn 84 nghìn đỉnh — nghĩa là bán kính bị chặn ở $\eta$ trong suốt cả thí nghiệm!

### Slide 6: Kiểm chứng độ phức tạp — Đồ thị log–log & Profiling `[03:45 – 04:40]` (~55s)
> Hình 4 kiểm chứng trực tiếp dự đoán hai chế độ bằng cách chạy RRT\* từ $2^{10}$ đến $2^{16}$ mẫu trên 5 seed.
>
> Trên đồ thị log–log (a), hệ số góc thực nghiệm cho $n \ge 2^{12}$ khớp hoàn toàn lý thuyết: trên C1 là 0,98 và trên C3 3D là 1,11 (đúng vùng $n \log n$). Trên C1, vì bán kính $r_n$ co dần nên các cạnh ngắn lại, mỗi lần kiểm tra cạnh tốn ít check hơn — tổng số check chỉ tăng theo mũ 0,70 và thời gian mỗi vòng giữ gần như hằng số quanh 298 micro-giây.
>
> Ngược lại, trên C3 4D, do $n^* > 2^{16}$, số láng giềng tăng tuyến tính ở hình (c) và hệ số góc thời gian tăng vọt lên 1,34. Đường duyệt toàn bộ trên C1 dù có cùng cây và cùng số láng giềng vẫn nhảy lên mũ 1,28 vì mỗi truy vấn tốn $O(n)$, khẳng định vai trò thiết yếu của kd-tree.
>
> Ngoài ra, đo profiling bằng `cProfile` trên 16.384 mẫu cho thấy hai thành phần tốn thời gian nhất của RRT\* là kiểm tra va chạm (33–40%) và truy vấn kd-tree (35–47%), ngang nhau chứ không bên nào áp đảo hoàn toàn.

### Slide 7: Ablation A2 — Độ nhạy theo bán kính nối `[04:40 – 05:30]` (~50s)
> Cuối phần của mình là Ablation A2, thay đổi từng tham số quanh mặc định $\gamma = 1{,}1\gamma^*$ trên C2 và C3 3D (30 lần chạy ghép cặp, 5000 mẫu).
>
> Kết quả minh họa rất sắc nét ngưỡng của Định lý 38: dưới ngưỡng ở $0{,}25\gamma^*$, quả cầu trên C3 chỉ chứa trung bình 0,8 láng giềng mỗi vòng và chi phí 1,7387 trùng khít với RRT. Từ $\gamma^*$ trở lên, tăng $\gamma$ lên $2\gamma^*$ và $4\gamma^*$ tiếp tục giảm chi phí từ 1,1764 xuống 1,0607, nhưng số state check phình gấp gần 4 lần (từ 96 nghìn lên hơn 356 nghìn).
>
> Đổi sang số mũ $1/(d+1)$ của Solovey giảm chi phí có ý nghĩa xuống 1,0816 nhưng tốn tới gần 160 nghìn check. Chế độ $k$-NN đạt chi phí tốt hơn mặc định chút ít (1,1071) mà không cần ước lượng thể tích $X_{\mathrm{free}}$.
>
> Như vậy chọn $\gamma$ là đánh đổi trực tiếp giữa chất lượng mỗi mẫu và chi phí tính toán. Tiếp theo, mình xin mời Trọng Anh trình bày cách Informed RRT\* khắc phục việc lấy mẫu vô ích, chiếu demo và giới thiệu phần mở rộng FCITLite.

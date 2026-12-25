# Script Đoạn 2 — Trịnh Hoàng Anh (MSSV: 2670250)
- **Thời lượng mục tiêu:** ~5 phút 15 giây – 5 phút 30 giây (tối thiểu 4 phút)
- **Phạm vi:** Thuật toán RRT\*, bất biến cây & chứng minh không chu trình, phân biệt PC vs AO & ngưỡng $\gamma^*$, độ phức tạp hai chế độ, đồ thị log–log & Ablation A2.
- **Lưu ý khi quay:** Slide đã tự hiển thị tên *Trịnh Hoàng Anh -- 2670250* ở thanh dưới cùng.

---

### Slide 1 (chuyển mục) + Slide 2: Thuật toán 1 — RRT\* `[00:00 – 00:55]` (~55s)
> Xin chào thầy và các bạn, mình là Trịnh Hoàng Anh. Mình trình bày phần cài đặt và phân tích RRT\*.
>
> Mỗi vòng lặp RRT\* lấy mẫu $x_{\mathrm{rand}}$, tìm đỉnh gần nhất $v$ và lái một đoạn không quá $\eta$ tạo đỉnh mới $x_{\mathrm{new}}$. Nếu cạnh $v \to x_{\mathrm{new}}$ hợp lệ, RRT\* tìm láng giềng trong bán kính $r_n = \min\{\gamma(\log n / n)^{1/d}, \eta\}$ và thực hiện hai bước:
>
> Thứ nhất là *chọn cha có sắp xếp lười*: sắp xếp ứng viên tăng dần theo $g(u) + \lVert x_u - x_{\mathrm{new}} \rVert$ và dừng ở ứng viên hợp lệ đầu tiên như OMPL — cho đúng cha tối ưu nhưng ít kiểm tra cạnh hơn. Thứ hai là *nối lại (rewire)*: đổi cha cho các láng giềng $u$ mà đi qua $x_{\mathrm{new}}$ rẻ hơn $g(u)$ rồi cập nhật cây con, đồng thời dùng lại kết quả kiểm tra cạnh từ bước chọn cha. Đặt `rewire=False` cho đúng RRT với cùng dãy đỉnh khi cùng seed.

### Slide 3: Tính đúng — Bất biến cây & Chứng minh không chu trình `[00:55 – 01:45]` (~50s)
> Cây duy trì 4 bất biến sau mọi vòng lặp: (T1) $g(u) = g(\mathrm{cha}(u)) + \ell(u)$ chính xác dấu phẩy động; (T2) $\ell(u)$ khớp độ dài Euclid; (T3) không có chu trình; và (T4) danh sách con khớp con trỏ cha.
>
> Mệnh đề 4.1 chứng minh nối lại không bao giờ tạo chu trình: vì mọi cạnh dài không âm và phép cộng dấu phẩy động số không âm đơn điệu, mọi đỉnh $w$ trong cây con của $u$ thỏa $g(w) \ge g(u)$. Trong khi đó, điều kiện nối lại là $g(x_{\mathrm{new}}) + \lVert x_{\mathrm{new}} - x_u \rVert < g(u)$, suy ra $g(x_{\mathrm{new}}) < g(u)$. Vậy $x_{\mathrm{new}}$ không thể nằm trong cây con của $u$, không thể tạo chu trình. Sau đó `SetParent` cập nhật cây con từ trên xuống để khôi phục (T1).
>
> Unit test kiểm tra cả 4 bất biến, và trên toàn bộ 2100 lần chạy thí nghiệm, runner ghi nhận 0 vi phạm bất biến và 0 đường bị từ chối.

### Slide 4: Phân biệt PC vs AO & Ngưỡng $\gamma^*$ `[01:45 – 02:35]` (~50s)
> Cần phân biệt rõ hai bảo đảm: *đầy đủ xác suất* (PC) nghĩa là xác suất tìm được *một* lời giải bất kỳ tiến về 1 khi $n \to \infty$; còn *tiệm cận tối ưu* (AO) yêu cầu chi phí $c_n$ hội tụ hầu chắc chắn về đúng $c^*$.
>
> PC không suy ra AO: RRT là PC nhưng chi phí hầu chắc chắn không hội tụ về $c^*$. RRT\* thêm đúng tập đỉnh như RRT nên thừa hưởng PC, và đạt AO theo Định lý 38 khi $\gamma > \gamma^* = (2(1+1/d))^{1/d}(\mu(X_{\mathrm{free}})/\zeta_d)^{1/d}$. Khi đó số đỉnh kỳ vọng trong quả cầu $r_n$ cỡ $O(\log n)$, đủ phủ chuỗi quả cầu dọc mọi đường gần tối ưu; nếu $\gamma$ quá nhỏ, cây suy biến về RRT.
>
> Nhóm cũng lưu ý nghiên cứu của Solovey et al. tại ICRA 2020 chỉ ra lỗ hổng chứng minh gốc và đề xuất mũ $1/(d+1)$; nhóm dùng ngưỡng gốc làm mặc định như OMPL và kiểm chứng cả mũ $1/(d+1)$ ở Ablation A2.

### Slide 5: Độ phức tạp mỗi vòng lặp — Hai chế độ của $r_n$ `[02:35 – 03:25]` (~50s)
> Với kd-tree, mỗi vòng lặp tốn $O(\log n)$ cho `Nearest`, $O(\log n + |X_{\mathrm{near}}|)$ cho `Near`, tối đa $|X_{\mathrm{near}}|$ phép kiểm tra cạnh và bộ nhớ $O(nd)$.
>
> Thực tế, số láng giềng kỳ vọng có **hai chế độ**, phân cách bởi ngưỡng $n^*$ nơi $\gamma(\log n^*/n^*)^{1/d} = \eta$. Trước $n^*$, bán kính bị chặn ở $\eta$ nên số láng giềng tăng tuyến tính theo $n$ (xu hướng $O(n^2)$ hằng số nhỏ). Từ $n^*$ trở đi, $r_n$ co dần nên số láng giềng chỉ là $O(\log n)$ và tổng thời gian là $O(n\log n)$.
>
> Tính ra con số cụ thể: trên C1 2D, $n^* \approx 3843$ (sớm vào $O(n\log n)$); trên C3 3D là 7609; còn trên C3 4D với $\eta=10$, $n^*$ lên tới hơn 84 nghìn — bán kính bị chặn suốt thí nghiệm!

### Slide 6: Kiểm chứng log–log & Profiling `[03:25 – 04:20]` (~55s)
> Hình 4 chạy RRT\* từ $2^{10}$ đến $2^{16}$ mẫu kiểm chứng trực tiếp hai chế độ này.
>
> Hệ số góc log–log cho $n \ge 2^{12}$ trên C1 là 0,98 và trên C3 3D là 1,11 (đúng vùng $n\log n$). Trên C1, cạnh ngắn dần theo $r_n$ nên tổng số check chỉ tăng mũ 0,70 và thời gian mỗi vòng gần hằng quanh 298 micro-giây. Ngược lại trên C3 4D, do $n^* > 2^{16}$, số láng giềng tăng tuyến tính và mũ thời gian vọt lên 1,34. Bản duyệt toàn bộ trên C1 cũng nhảy lên mũ 1,28 dù có cùng cây, chứng minh vai trò của kd-tree.
>
> Profiling bằng `cProfile` cho thấy hai thành phần lớn nhất của RRT\* là kiểm tra va chạm (33–40%) và kd-tree (35–47%), ngang nhau chứ không bên nào áp đảo.

### Slide 7: Ablation A2 — Độ nhạy bán kính nối `[04:20 – 05:15]` (~55s)
> Ablation A2 quét từng lựa chọn quanh mặc định $\gamma = 1{,}1\gamma^*$ (30 lần chạy, 5000 mẫu).
>
> Kết quả khớp chặt Định lý 38: dưới ngưỡng $0{,}25\gamma^*$, quả cầu trên C3 chỉ còn 0,8 láng giềng/vòng và chi phí 1,7387 trùng khít RRT. Từ $\gamma^*$ lên $4\gamma^*$, chi phí trên C3 giảm từ 1,1764 xuống 1,0607 nhưng số check tăng gấp gần 4 lần. Số mũ $1/(d+1)$ của Solovey giảm chi phí có ý nghĩa xuống 1,0816 nhưng tốn gần 160 nghìn check; còn $k$-NN đạt 1,1071 mà không cần biết thể tích $X_{\mathrm{free}}$.
>
> Tiếp theo, mình mời Trọng Anh trình bày Informed RRT\*, chiếu demo và phần mở rộng FCITLite.

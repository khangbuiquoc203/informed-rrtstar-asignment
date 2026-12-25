# Script Đoạn 2 — Trịnh Hoàng Anh (MSSV: 2670250)
- **Thời lượng mục tiêu:** 5–6 phút (tối thiểu 4 phút). Mốc thời gian ước lượng ở tốc độ khoảng 230 tiếng/phút; mỗi người đọc thử có bấm giờ trước khi quay.
- **Phạm vi:** Thuật toán RRT\*, bất biến cây & chứng minh không chu trình, phân biệt PC và AO & ngưỡng $\gamma^*$, độ phức tạp hai chế độ, đồ thị log–log & Ablation A2.
- **Lưu ý khi quay:** Slide đã tự hiển thị tên *Trịnh Hoàng Anh -- 2670250* ở thanh dưới cùng. Số slide trong script là số ở góc phải của thanh đó.

---

### Slide 9–10: Chuyển mục & Thuật toán 1 — RRT\* `[00:00 – 00:45]` (~45s)
> Xin chào thầy và các bạn, mình là Trịnh Hoàng Anh. Mình trình bày phần cài đặt và phân tích RRT\*.
>
> Mỗi vòng lặp RRT\* lấy một mẫu, tìm đỉnh gần nhất $v$ và lái về phía mẫu một đoạn không quá $\eta$ để có đỉnh mới $x_{\mathrm{new}}$. Nếu cạnh từ $v$ tới $x_{\mathrm{new}}$ hợp lệ, RRT\* tìm láng giềng trong bán kính $r_n$ và làm hai bước.
>
> Bước một là chọn cha: sắp xếp ứng viên tăng dần theo chi phí tới $x_{\mathrm{new}}$ và dừng ở ứng viên hợp lệ đầu tiên. Cách này cho đúng cha tốt nhất mà ít phải kiểm tra cạnh hơn. Bước hai là nối lại: láng giềng $u$ nào đi qua $x_{\mathrm{new}}$ rẻ hơn thì đổi cha sang $x_{\mathrm{new}}$ và cập nhật cây con; cạnh đã kiểm ở bước chọn cha không phải kiểm lại. Đặt `rewire=False` thì được đúng RRT, với cùng dãy đỉnh khi cùng seed.

### Slide 11: Tính đúng — Bất biến cây & Chứng minh không chu trình `[00:45 – 01:35]` (~50s)
> Sau mỗi vòng lặp, cây giữ 4 bất biến: một là chi phí của mỗi đỉnh bằng chi phí của cha cộng độ dài cạnh, chính xác tới từng bit; hai là độ dài cạnh khớp khoảng cách Euclid; ba là không có chu trình; và bốn là danh sách con khớp con trỏ cha.
>
> Mệnh đề 4.1 chứng minh nối lại không bao giờ tạo chu trình. Mọi cạnh có độ dài không âm, và phép cộng dấu phẩy động các số không âm là đơn điệu, nên mọi đỉnh $w$ trong cây con của $u$ có $g(w) \ge g(u)$. Trong khi đó, điều kiện nối lại buộc $g(x_{\mathrm{new}}) < g(u)$. Vậy $x_{\mathrm{new}}$ không thể nằm trong cây con của $u$, nên đổi cha không tạo chu trình. Sau đó `SetParent` cập nhật chi phí cây con từ trên xuống.
>
> Unit test kiểm tra cả 4 bất biến. Ngoài ra, runner kiểm lại kết quả của cả 2100 lần chạy thí nghiệm: không có vi phạm nào, và không đường đi nào bị từ chối.

### Slide 12: Phân biệt PC và AO & Ngưỡng $\gamma^*$ `[01:35 – 02:30]` (~55s)
> Cần phân biệt hai bảo đảm. Đầy đủ xác suất, viết tắt PC, nghĩa là xác suất tìm được *một* lời giải tiến về 1 khi $n \to \infty$. Tiệm cận tối ưu, viết tắt AO, đòi hỏi chi phí $c_n$ hội tụ hầu chắc chắn về đúng $c^*$.
>
> PC không suy ra AO: RRT là PC, nhưng chi phí của nó hầu chắc chắn hội tụ về một giá trị lớn hơn $c^*$. RRT\* thêm đúng tập đỉnh như RRT nên thừa hưởng PC, và theo Định lý 38 của Karaman và Frazzoli, nó là AO khi $\gamma$ lớn hơn ngưỡng $\gamma^*$ trên slide. Trực giác là khi đó quả cầu bán kính $r_n$ chứa số đỉnh kỳ vọng cỡ $\log n$, đủ để phủ một chuỗi quả cầu dọc theo đường gần tối ưu; nếu $\gamma$ quá nhỏ, cây suy biến về RRT.
>
> Solovey và cộng sự, ở ICRA 2020, chỉ ra một lỗ hổng trong chứng minh gốc và đề xuất số mũ $1/(d+1)$. Nhóm dùng ngưỡng gốc làm mặc định như OMPL, và khảo sát cả số mũ này trong Ablation A2.

### Slide 13: Độ phức tạp mỗi vòng lặp — Hai chế độ của $r_n$ `[02:30 – 03:20]` (~50s)
> Với kd-tree, mỗi vòng lặp tốn trung bình $O(\log n)$ cho `Nearest`, $O(\log n)$ cộng số láng giềng cho `Near`, và tối đa một phép kiểm tra cạnh cho mỗi láng giềng ở mỗi bước. Bộ nhớ là $O(nd)$.
>
> Số láng giềng kỳ vọng có **hai chế độ**, phân cách bởi ngưỡng $n^*$, nơi bán kính vừa giảm xuống bằng $\eta$. Trước $n^*$, bán kính bị chặn ở $\eta$ nên số láng giềng tăng tuyến tính theo $n$, và tổng thời gian là $O(n^2)$ với hằng số nhỏ. Từ $n^*$ trở đi, bán kính co dần nên số láng giềng chỉ là $O(\log n)$, và tổng thời gian là $O(n\log n)$, chưa kể cập nhật cây con.
>
> Tính ra số cụ thể: $n^*$ là 3843 trên C1, 7609 trên C3 ba chiều, và hơn 84 nghìn trên C3 bốn chiều. Nghĩa là ở bốn chiều, bán kính bị chặn suốt cả thí nghiệm.

### Slide 14: Kiểm chứng log–log & Profiling `[03:20 – 04:15]` (~55s)
> Để kiểm chứng, nhóm chạy RRT\* từ $2^{10}$ tới $2^{16}$ mẫu.
>
> Hệ số góc log–log của thời gian, tính từ $2^{12}$ mẫu, là 0,98 trên C1 và 1,11 trên C3 ba chiều; để so, $n\log n$ ứng với khoảng 1,1. Trên C1, cạnh ngắn dần theo $r_n$ nên tổng số check chỉ tăng với mũ 0,70 và thời gian mỗi vòng gần như không đổi. Trên C3 bốn chiều, $n^*$ vượt cả khoảng đo, số láng giềng còn tăng theo $n$, nên mũ lên tới 1,34. Nếu thay kd-tree bằng duyệt toàn bộ trên C1, mũ tăng từ 0,98 lên 1,28 dù cây giống hệt; đó là phần kd-tree tiết kiệm được.
>
> Profiling với hơn 16 nghìn mẫu cho thấy hai phần tốn thời gian nhất của RRT\* là kiểm tra va chạm, 33 tới 40%, và kd-tree, 35 tới 47%. Hai phần cùng cỡ, không phần nào áp đảo.

### Slide 15: Ablation A2 — Độ nhạy theo bán kính nối `[04:15 – 05:05]` (~50s)
> Ablation A2 thay đổi từng lựa chọn quanh mặc định $\gamma = 1{,}1\gamma^*$, mỗi cấu hình 30 lần chạy, 5000 mẫu.
>
> Kết quả khớp với dự đoán của Định lý 38. Dưới ngưỡng, ở $0{,}25\gamma^*$, mỗi vòng trên C3 chỉ còn 0,8 láng giềng, và chi phí gần như trùng với RRT, khoảng 1,74 lần $c_{\min}$. Từ $\gamma^*$ lên $4\gamma^*$, chi phí trên C3 giảm từ 1,1764 xuống 1,0607, nhưng số check tăng khoảng 4 lần. Số mũ của Solovey cho chi phí 1,0816, tốt hơn mặc định có ý nghĩa, nhưng cần gần 160 nghìn check thay vì 96 nghìn. Cách nối với $k$ láng giềng gần nhất tốt hơn mặc định một chút mà không cần biết thể tích $X_{\mathrm{free}}$.
>
> Tiếp theo, mình mời Trọng Anh trình bày Informed RRT\*, chiếu demo và phần mở rộng FCITLite.

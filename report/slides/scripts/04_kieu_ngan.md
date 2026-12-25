# Script Đoạn 4 — Lã Thị Kiều Ngân (MSSV: 2670333)
- **Thời lượng mục tiêu:** ~5 phút 15 giây – 5 phút 30 giây (tối thiểu 4 phút)
- **Phạm vi:** Giao thức thực nghiệm & thống kê, Kết quả chính (Bảng 2, 3, Hình 2, 3), Phân tích chuyên sâu C3 $d=4$, Tái hiện bài báo Informed RRT\* (Hình 6, 7, 9), Ablation A4 ($\delta$), Kết luận & hạn chế.
- **Lưu ý khi quay:** Slide đã tự hiển thị tên *Lã Thị Kiều Ngân -- 2670333* ở thanh dưới cùng.

---

### Slide 1 (chuyển mục) + Slide 2: Giao thức thực nghiệm & Thống kê `[00:00 – 00:50]` (~50s)
> Xin chào thầy và các bạn, mình là Lã Thị Kiều Ngân. Mình trình bày phần thực nghiệm, tái hiện bài báo gốc và kết luận.
>
> Thí nghiệm chính đánh giá 5 planner — RRT\* và Informed RRT\* tự cài, cùng RRT-Connect, RRT\* và Informed RRT\* của OMPL — trên 4 instance báo cáo seed 100: C1 khe 3%, C2 $\rho=4$, C3 3D và C3 4D. Bốn planner tối ưu nhận cùng 10.000 mẫu và cùng $\eta$, còn RRT-Connect dừng ở lời giải đầu. Mỗi planner chạy 50 lần ghép cặp theo seed trên tiến trình con độc lập, tự kiểm lại bất biến và tính hợp lệ của đường đi sau mỗi lần chạy.
>
> Nhóm tự dựng C1–C3 để đúng $\mathbb{R}^2$–$\mathbb{R}^4$, đưa cả OMPL qua cùng `CollisionChecker` cho phép so state check công bằng giữa Python và C++, và có $c^*$ chính xác trên 2D cùng cận $c_{\min}$ trên 3D/4D. Thống kê dùng trung vị kèm IQR hoặc CI 95% chính xác, khoảng Wilson cho tỷ lệ thành công, Mann–Whitney hai phía hiệu chỉnh Holm và cỡ hiệu ứng Vargha–Delaney $A$.

### Slide 3: Kết quả chính — Chi phí theo thời gian & So với OMPL `[00:50 – 01:40]` (~50s)
> Hình 2 trình bày chi phí tốt nhất theo thời gian, trung vị và dải IQR của 50 lần chạy. Trước hết, cả 5 planner đều thành công 50/50 trên mọi bản đồ, cận dưới Wilson là 92,9%.
>
> Sau 10.000 mẫu, Informed RRT\* của nhóm tốt hơn RRT\* có ý nghĩa trên C1 (1,0017 so với 1,0092 lần $c^*$), C2 (1,0003 so với 1,0294), và C3 3D (1,0932 so với 1,1328 lần $c_{\min}$), với $p_{\mathrm{Holm}} \le 1{,}5 \cdot 10^{-9}$. Riêng trên C3 4D không có khác biệt ($p = 0{,}30$).
>
> Đối chiếu với OMPL, hai cài đặt độc lập cho chi phí cuối cùng cỡ — hai bản Informed RRT\* không khác biệt có ý nghĩa trên C1, C2 và C3 3D — xác nhận độ đúng cài đặt của nhóm. Với cùng 10.000 mẫu, Informed RRT\* chạy lâu hơn RRT\* 1,1 đến 2 lần do mẫu dồn vào ellipse làm tăng số láng giềng, nhưng xét theo thời gian thực ở Hình 2 vẫn sớm vượt qua RRT\*.

### Slide 4: Lời giải đầu & Chất lượng hình học `[01:40 – 02:25]` (~45s)
> Hình 3 cho thấy sự đánh đổi rõ rệt giữa RRT-Connect và các planner tối ưu.
>
> RRT-Connect cần ít state check nhất để ra lời giải đầu trên cả 4 bản đồ (trên C1 chỉ 1077 check so với 4254 của RRT\*), nhưng không cải thiện nên chi phí cuối cao tới 1,49–1,61 lần tham chiếu trên C1, C2 và C3 3D. OMPL RRT\* cũng ra lời giải đầu ít check hơn bản nhóm trên C2, C3 nhờ goal bias 5% mặc định.
>
> Về chất lượng hình học ở Bảng 3: planner tối ưu bám sát góc hộp nên clearance gần 0, nhưng đường đi mượt hơn hẳn — tổng góc đổi hướng trên C1 chỉ 1,7 radian ở Informed RRT\* so với 11,9 radian ở RRT-Connect. Điểm bất ngờ là trên C3 4D, đường đầu của RRT-Connect (1,6528) lại tốt hơn RRT\* (1,7434, $p = 0{,}019$) sau 10.000 mẫu.

### Slide 5: Giải thích chuyên sâu — Vì sao C3 $d=4$ còn xa tối ưu? `[02:25 – 03:15]` (~50s)
> Chứng chỉ khả thi cho biết $c^* \le 1{,}145\,c_{\min}$, nên RRT\* vẫn cao hơn tối ưu ít nhất 52%. Hai phép đo giải thích trọn vẹn điều này:
>
> Thứ nhất, cây hầu như không được nối lại: với $\eta = 10$ trong $[0,100]^4$, bán kính $r_n$ bị chặn ở $\eta$ tới tận $n^* \approx 84\,162$ đỉnh. Trong 8192 mẫu đầu, mỗi vòng chỉ có trung bình **1,5 láng giềng** (so với 21 trên C1), nên RRT\* suy biến gần như RRT. Ngược lại, OMPL dùng $k$-NN luôn nối 34 láng giềng nên đạt kết quả tốt hơn ở đây.
>
> Thứ hai, tập informed phủ kín bản đồ khi $c \ge 1{,}601\,c_{\min}$, và 44/50 lần chạy Informed RRT\* kết thúc trên mức này — tức rơi về lấy mẫu đều. Đây là minh họa trực quan rằng tính tiệm cận tối ưu là bảo đảm khi $n \to \infty$, không tự động tốt ở ngân sách hữu hạn nếu bước lái $\eta$ quá nhỏ.

### Slide 6: Tái hiện bài báo Informed RRT\* `[03:15 – 04:05]` (~50s)
> Nhóm tái hiện 3 thí nghiệm của Gammell và cộng sự 2014 (50 lần chạy ghép cặp, trần 15.000 mẫu):
>
> Theo độ rộng $\rho$ từ 1 lên 6 trên C2, thời gian đạt $1{,}02\,c^*$ của Informed RRT\* chỉ tăng nhẹ từ 0,218 giây lên 0,590 giây, còn RRT\* thất bại gần hết ở $\rho=5$ (3/50) và $\rho=6$ (0/50). Trên C1 khi khe thu hẹp từ 5% xuống 2%, lời giải đầu muộn dần giống nhau, nhưng Informed RRT\* cần ít hơn 3 lần số mẫu để cải thiện về mục tiêu. Khi siết dung sai từ 3% xuống 1%, thời gian RRT\* tăng 3,3 lần còn Informed RRT\* chỉ tăng 1,9 lần. Informed RRT\* thắng có ý nghĩa ở mọi điểm ($p_{\mathrm{Holm}} \le 1{,}9 \cdot 10^{-13}$).
>
> Do 4 khác biệt so với paper gốc (50 thay vì 100 lần chạy, trần 15.000 mẫu, C1 không có đường vòng, và giữ cố định $\eta, r_n$), ta so sánh xu hướng và số mẫu thay vì thời gian tuyệt đối.

### Slide 7: Ablation A4 — Độ nhạy theo $\delta$ `[04:05 – 04:35]` (~30s)
> Ablation A4 quét bước kiểm tra $\delta$ từ $0{,}5\times$ tới $8\times$ giá trị mặc định. Số check giảm theo mũ log–log từ $-0{,}79$ đến $-0{,}82$. Quan trọng nhất là từ $0{,}5\times$ tới $4\times$, chi phí sau 5000 mẫu không đổi có ý nghĩa trên cả 3 lớp bài toán; chỉ tới $8\times$ mới giảm giả do cắt góc sâu hơn. Độ sâu cắt góc lớn nhất đo được là $0{,}30\,\delta < \delta/2$, khớp lý thuyết và không đường nào xuyên vật cản.

### Slide 8–9: Kết luận, Hạn chế & Cảm ơn `[04:35 – 05:20]` (~45s)
> Tổng kết lại, nhóm đã tự cài trọn vẹn lõi thuật toán với 995 unit test xanh, 2100 lần chạy không vi phạm bất biến; khẳng định ưu thế của Informed RRT\* khớp chặt với OMPL và tái hiện đầy đủ các xu hướng bài báo; kiểm chứng độ phức tạp hai chế độ qua đồ thị log–log, 4 ablation và mở rộng FCITLite với profiling kiểm tra va chạm.
>
> Các hạn chế được ghi nhận thẳng gồm: chưa làm ablation cho bước lái $\eta$, thí nghiệm chính dùng 1 instance mỗi lớp, C3 chưa có $c^*$ chính xác và kiểm tra rời rạc cho phép cắt góc $\delta/2$. Hướng tiếp theo là khảo sát $\eta$ theo số chiều, thêm goal bias, mở rộng nhiều instance và thử nghiệm FCIT\*/EIT\* trên MotionBenchMaker 7 bậc tự do.
>
> Cảm ơn thầy và các bạn đã lắng nghe bài trình bày của nhóm NMMB!

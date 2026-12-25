# Script Đoạn 4 — Lã Thị Kiều Ngân (MSSV: 2670333)
- **Thời lượng mục tiêu:** 5–6 phút (tối thiểu 4 phút). Mốc thời gian ước lượng ở tốc độ khoảng 230 tiếng/phút; mỗi người đọc thử có bấm giờ trước khi quay.
- **Phạm vi:** Giao thức thực nghiệm & thống kê, kết quả chính (báo cáo: Bảng 6, 7 và Hình 7, 8), phân tích C3 $d=4$, tái hiện bài báo Informed RRT\* (báo cáo: Bảng 8, Hình 9, 10), Ablation A4 ($\delta$), kết luận & hạn chế.
- **Lưu ý khi quay:** Slide đã tự hiển thị tên *Lã Thị Kiều Ngân -- 2670333* ở thanh dưới cùng. Số slide trong script là số ở góc phải của thanh đó.

---

### Slide 25–26: Chuyển mục & Giao thức thực nghiệm, thống kê `[00:00 – 00:50]` (~50s)
> Xin chào thầy và các bạn, mình là Lã Thị Kiều Ngân. Mình trình bày phần thực nghiệm và kết luận.
>
> Thí nghiệm chính so 5 planner: RRT\* và Informed RRT\* của nhóm; RRT-Connect, RRT\* và Informed RRT\* của OMPL. Có 4 instance: C1 khe 3%, C2 với $\rho = 4$, C3 ba chiều và C3 bốn chiều. Bốn planner tối ưu nhận cùng 10.000 mẫu và cùng $\eta$; RRT-Connect dừng ở lời giải đầu. Mỗi planner chạy 50 lần trên mỗi instance, ghép cặp theo seed.
>
> Nhóm tự dựng C1 tới C3 để đúng số chiều của đề, để OMPL dùng chung bộ kiểm tra va chạm nên số check so được, và để có $c^*$ hoặc cận dưới $c_{\min}$ làm chuẩn. Kết quả tóm tắt bằng trung vị; các planner được so bằng kiểm định Mann–Whitney, hiệu chỉnh Holm. Nhóm chỉ nói "tốt hơn" khi $p$ sau hiệu chỉnh nhỏ hơn 0,05.

### Slide 27: Kết quả chính & So với OMPL `[00:50 – 01:55]` (~65s)
> Hình này là chi phí tốt nhất theo thời gian, trung vị và dải IQR của 50 lần chạy. Cả 5 planner đều thành công ở mọi lần chạy.
>
> Với cùng 10.000 mẫu, Informed RRT\* tốt hơn RRT\* có ý nghĩa trên C1, C2 và C3 ba chiều. Ví dụ trên C2, chi phí trung vị là 1,0003 lần tối ưu, so với 1,0294 của RRT\*. Trên C3 bốn chiều, hai planner không khác nhau có ý nghĩa.
>
> So với OMPL, hai bản cài đặt độc lập cho chi phí cuối cùng cỡ; đây là một cách kiểm chứng cài đặt của nhóm. Hai bản Informed RRT\* chỉ khác nhau có ý nghĩa trên C3 bốn chiều, nơi OMPL tốt hơn.
>
> Với cùng số mẫu, Informed RRT\* chạy lâu gấp 1,1 tới 2 lần RRT\*, vì mỗi vòng có nhiều láng giềng hơn, hoặc phải rút nhiều lần cho một mẫu như ở C3 bốn chiều. Dù vậy, theo thời gian thực, nó vẫn vượt RRT\* gần như ngay sau lời giải đầu trên C1, C2, và sau khoảng 2,7 giây trên C3 ba chiều.

### Slide 28: Lời giải đầu & Chất lượng hình học `[01:55 – 02:45]` (~50s)
> RRT-Connect cần ít check nhất để có lời giải đầu: trên C1 là 1077 check, so với 4254 của RRT\*. Nhưng nó không cải thiện lời giải, nên trên C1, C2 và C3 ba chiều, chi phí cuối cao gấp 1,49 tới 1,61 lần giá trị tham chiếu. RRT\* của OMPL cũng cần ít check hơn bản của nhóm trên C2 và C3, nhiều khả năng nhờ goal bias 5%; nhóm chưa tách riêng yếu tố này.
>
> Về hình học, trên ba bản đồ đó, planner tối ưu đi sát góc hộp nhưng ít gãy khúc hơn: trên C1, tổng góc đổi hướng là 1,7 radian, so với 11,9 của RRT-Connect. C3 bốn chiều thì khác: đường nào cũng gãy khúc, và đường đầu tiên của RRT-Connect còn tốt hơn đường của RRT\* sau 10.000 mẫu.

### Slide 29: Vì sao C3 với $d=4$ còn xa tối ưu? `[02:45 – 03:40]` (~55s)
> Vì sao như vậy? Chứng chỉ khả thi cho biết $c^*$ không quá 1,145 lần $c_{\min}$, nên RRT\* còn cao hơn tối ưu ít nhất 52%. Hai số đo giải thích điều đó.
>
> Thứ nhất, cây hầu như không được nối lại. Với $\eta = 10$, bán kính nối bị chặn tới khi cây có khoảng 84 nghìn đỉnh. Trong 8192 mẫu đầu, mỗi vòng trung bình chỉ có **1,5 láng giềng**, so với 21 trên C1, nên RRT\* hành xử gần giống RRT. Điều này cũng gợi ý vì sao Informed RRT\* của OMPL tốt hơn ở đây: nó nối với $k$ láng giềng gần nhất, bất kể khoảng cách.
>
> Thứ hai, 44 trên 50 lần chạy Informed RRT\* kết thúc với chi phí còn cao tới mức $E(c)$ phủ cả bản đồ, nên lấy mẫu informed vẫn là lấy mẫu đều. Tính tiệm cận tối ưu là bảo đảm khi $n$ ra vô hạn, không nói gì về chất lượng ở ngân sách hữu hạn.

### Slide 30: Tái hiện bài báo Informed RRT\* `[03:40 – 04:35]` (~55s)
> Nhóm lặp lại 3 thí nghiệm của Gammell và cộng sự: đo thời gian tới khi chi phí đủ gần tối ưu, 50 lần chạy mỗi điểm.
>
> Khi bản đồ C2 rộng dần, $\rho$ từ 1 lên 6, thời gian của Informed RRT\* chỉ tăng từ 0,218 lên 0,590 giây; còn RRT\* chỉ đạt mục tiêu ở 3 trên 50 lần chạy với $\rho = 5$, và không lần nào với $\rho = 6$. Khi khe của C1 hẹp dần, lời giải đầu của hai planner muộn như nhau, nhưng sau đó Informed RRT\* chỉ cần khoảng 30% số mẫu của RRT\*. Khi siết dung sai từ 3% xuống 1%, thời gian của RRT\* tăng 3,3 lần, của Informed RRT\* tăng 1,9 lần. Informed RRT\* nhanh hơn có ý nghĩa ở mọi điểm đo.
>
> Thiết lập của nhóm khác bài báo ở vài điểm ghi trên slide, nên chỉ so xu hướng và số mẫu, không so thời gian tuyệt đối.

### Slide 31: Ablation A4 — Độ nhạy theo $\delta$ `[04:35 – 05:00]` (~25s)
> Ablation A4 đổi bước kiểm tra $\delta$ từ một nửa tới 8 lần giá trị mặc định. Số check giảm khi $\delta$ tăng, với hệ số góc log–log khoảng âm 0,8. Tới 4 lần mặc định, chi phí không khác có ý nghĩa trên cả ba instance. Ở 8 lần, chi phí trên C1 và C3 nhỏ hơn, nhưng chỉ vì đường đi được cắt góc sâu hơn. Độ sâu cắt góc lớn nhất là $0{,}30\,\delta$, dưới cận $\delta/2$ đã chứng minh.

### Slide 32–33: Kết luận, Hạn chế & Cảm ơn `[05:00 – 05:50]` (~50s)
> Tổng kết lại, nhóm tự cài toàn bộ lõi thuật toán với khoảng 1000 unit test, và 2100 lần chạy không có vi phạm bất biến nào. Informed RRT\* cho chi phí nhỏ hơn RRT\* trên C1, C2 và C3 ba chiều; các xu hướng chính của bài báo gốc lặp lại được; đồ thị log–log khớp với hai chế độ của bán kính nối. FCITLite cho chi phí tốt hơn trên C3 với số check cùng cỡ, nhưng tốn hơn nhiều trên C1.
>
> Về hạn chế: bước lái $\eta$ chưa được khảo sát; mỗi cấu hình chỉ có một instance; C3 chưa có $c^*$ chính xác; và bộ kiểm tra rời rạc cho phép cắt góc một chút. Hướng tiếp theo là khảo sát $\eta$, thêm goal bias, đo nhiều instance hơn, và thử FCIT\* trên MotionBenchMaker.
>
> Cảm ơn thầy và các bạn đã lắng nghe!

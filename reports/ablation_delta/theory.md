## 1. Câu hỏi và dự đoán

Bước δ của bộ kiểm tra chuyển động là tham số duy nhất mà mọi planner dùng chung và mà kết quả phụ thuộc trực tiếp; nhóm cố định nó theo lớp trong `configs/envs.yaml` (0,5 ở 2-D, 1 ở C3). Ablation này hỏi: kết luận của mục 5 có đứng vững khi δ đổi không, và cái giá của δ nhỏ là bao nhiêu?

Dự đoán từ lý thuyết của bộ kiểm tra (`reports/core_env/theory.md`, mục 2.3):

- **Chi phí.** Một chuyển động dài L được kiểm tra tại k = max(1, ⌈L/δ⌉) điểm. Với η cố định, các cạnh của RRT\* dài cỡ η hoặc bán kính nối r_n, nên số check mỗi vòng lặp tỷ lệ gần với 1/δ khi δ nhỏ so với các độ dài này, và bão hòa về 1 check mỗi cạnh khi δ vượt độ dài cạnh. Trên thang log–log, hệ số góc của số check theo δ nằm giữa −1 và 0.
- **Tính đúng.** Mệnh đề 8: một chuyển động được chấp nhận cắt mỗi hộp theo một dây ngắn hơn δ, và không điểm nào của nó sâu hơn δ/2 bên trong hộp. Với δ không vượt bề dày vật cản mỏng nhất (Hệ quả 2(i)), đường đi không thể xuyên qua một vật cản; nó chỉ có thể cắt góc. Ablation đo độ sâu lớn nhất thực tế để kiểm chứng cận δ/2.
- **Chất lượng.** Cắt góc làm đường đi ngắn hơn đường tối ưu của hộp chính xác một lượng O(δ) ở mỗi góc, nên cost/c\* có thể nhỏ hơn 1 và giảm nhẹ khi δ tăng. Mặt khác, δ lớn kiểm tra ít điểm hơn trên mỗi cạnh nên thường chấp nhận nhiều cạnh hơn (tập điểm của hai δ khác nhau không lồng nhau, nhưng điểm cuối luôn được kiểm), vì vậy không có lý do để cost tăng theo δ; nếu dữ liệu cho thấy điều ngược lại thì đó là nhiễu hoặc một hiệu ứng chưa được mô hình hóa.

## 2. Thiết kế

- Ba instance báo cáo, một mỗi lớp: `C1_gap0.03_s100` (tường dày 4), `C2_w4_s100` (khối rộng ≥ 4), `C3_d3_s100` (hộp cạnh ≥ 10). Năm giá trị δ mỗi instance, từ một nửa giá trị mặc định tới bề dày vật cản mỏng nhất.
- RRT\* của nhóm với 5 000 mẫu; seed của lần chạy k là `run_seed(instance, k)` cho mọi δ, nên các lần chạy được ghép cặp (cùng chuỗi mẫu; cây chỉ khác khi một phép kiểm tra cho kết quả khác).
- Độ nhạy theo ngân sách đọc từ trace: cost tốt nhất tại 500, 1 000, 2 000 và 5 000 mẫu.
- So sánh mỗi δ với δ mặc định bằng Mann–Whitney hai phía trên số check và cost cuối, hiệu chỉnh Holm trên toàn bảng.
- `exact_valid`: mọi đoạn của đường đi không chạm hộp đóng nào (kiểm tra slab chính xác của `src/sbp/env/certificate.py`). `depth`: khoảng cách lớn nhất từ một điểm của đường đi bên trong một hộp tới biên hộp, lấy mẫu 200 điểm trên mỗi đoạn (sai số không quá độ dài đoạn / 200).

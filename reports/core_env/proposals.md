## 6. Đề xuất — chờ nhóm duyệt

> Phần này là **đề xuất**. Mọi con số được trích từ mục 3 ở trên (nguồn: `tables/*.csv`).

**P1 — Ghi vô cực là `null` (cho runner, phần thống kê).** `Result.to_dict` ghi `inf`/`nan` thành `null`; `Result.from_dict` đọc `null` thành `inf` cho `t_first` và `cost`. Mọi dòng JSONL vì vậy là JSON chuẩn (`json.dumps(..., allow_nan=False)` không lỗi, mục 3.4). Khi tổng hợp: lần thất bại có `success = false`, thời gian và chi phí là `∞` (không lấy trung bình; median chỉ có nghĩa khi success > 50%).

**P2 — Runner gọi `check_result` cho mọi lần chạy.** Trên dữ liệu giả, `check_result` bắt được mọi lỗi đã cài, đúng nhãn bất biến, và không báo động giả (mục 3.3). Đề xuất runner ghi thêm trường `violations` (danh sách chuỗi) vào mỗi dòng JSONL và in cảnh báo khi danh sách khác rỗng; bảng tổng hợp báo số lần chạy có vi phạm theo planner (kỳ vọng 0). Đây là kiểm chứng tính nhất quán trên **toàn bộ** các lần chạy thật, không chỉ trên vài ví dụ.

**P3 — Đích là điểm, `goal_radius = η`.** Mọi planner tự cài thử nối tới đúng `x_goal` khi đỉnh mới cách nó ≤ `goal_radius` (mặc định bằng bước steer `η`: 5 cho C1, C2; 10 cho C3); OMPL dùng `GoalState` ngưỡng 1e-6. `check_result` dùng `atol = 1e-6` cho điểm cuối vì vậy. Phần RRT\* / Informed RRT\* cần nêu Nhận xét 1 khi phát biểu completeness / optimality.

**P4 — Báo optimality gap trên C3 là cận trên.** Theo Hệ quả 1, gap so với `c_min` không nhỏ hơn gap thật (mục 3.2: không có vi phạm). Bảng kết quả C3 nên ghi rõ "gap so với c_min (cận trên của gap thật)".

**P5 — Coi `Problem` là bất biến.** Mảng đã chỉ đọc, nhưng các trường vẫn gán lại được (`Problem` không `frozen` để giữ đúng chữ ký đã thống nhất). Quy ước: không gán lại trường sau khi tạo; muốn biến thể thì tạo `Problem` mới.

**P6 — Giữ `δ = 0.5` (C1, C2, maze) và `δ = 1` (C3); quy tắc chọn là `δ ≤ độ dày nhỏ nhất`.** Theo Hệ quả 2(i), điều kiện đủ để không cạnh nào xuyên qua bề dày một vật cản là `δ ≤ w`; bảng ở mục 3.10 cho thấy điều kiện này chặt (khi `δ > w` đã có cạnh xuyên tường được chấp nhận). Quy tắc cũ "`δ ≤ ½ độ dày`" an toàn nhưng không cần thiết, và không quy tắc nào loại được việc cắt góc: phần cắt góc bị chặn bởi `δ/2` (Mệnh đề 8, mục 3.9). Các giá trị hiện tại dư ít nhất 8 lần, nên không cần đổi.

**P7 — Cho phép gap âm nhỏ trên C1, C2 và báo thêm `c*_{δ/2}` (cho phần thống kê).** Theo Hệ quả 2(ii), chi phí planner tìm được có thể nhỏ hơn `c*` của visibility graph, nhưng luôn ≥ `c*_{δ/2}` (visibility graph trên các hộp co lại `δ/2`). Đề xuất: tính cả hai; kiểm tra `c ≥ c*_{δ/2} − 1e-6` cho mọi lần chạy (vi phạm là lỗi cài đặt); gap báo theo `c*`, ghi chú rằng gap âm cỡ `(c*_{δ/2} − c*)/c*` là do kiểm tra rời rạc.

**P8 — Đối chiếu OMPL khi viết wrapper (QK5).** Callback validity của OMPL gọi `is_state_valid`, nên số check của OMPL được đếm cùng cách. Còn cần: (a) đặt độ phân giải sao cho OMPL kiểm tra cùng số điểm `⌈L/δ⌉` mỗi cạnh; (b) đối chiếu thứ tự kiểm tra của trình kiểm tra cạnh của OMPL (có thể kiểm tra điểm cuối trước). Nếu thứ tự khác, số check chỉ lệch trên các cạnh va chạm; ghi vào mục Giới hạn của phần baseline.

**Tóm tắt (để nhóm quyết):** `null` cho vô cực trong JSONL; runner gọi `check_result` cho mọi lần chạy và ghi `violations`; đích là điểm với `goal_radius = η`; gap trên C3 ghi là cận trên; giữ `δ` hiện tại với quy tắc `δ ≤ độ dày nhỏ nhất`; cho phép gap âm nhỏ và kiểm tra `c ≥ c*_{δ/2}`.

## 7. Tài liệu tham khảo

- Apostol, T. M. (1974). *Mathematical Analysis* (2nd ed.). Addison-Wesley. Chương 6: hàm có biến phân bị chặn và đường cong đo được độ dài.
- Goldberg, D. (1991). What every computer scientist should know about floating-point arithmetic. *ACM Computing Surveys*, 23(1), 5–48.
- Gammell, J. D., Srinivasa, S. S., & Barfoot, T. D. (2014). Informed RRT\*: Optimal sampling-based path planning focused via direct sampling of an admissible ellipsoidal heuristic. *IROS 2014*, 2997–3004. arXiv:1404.2334.
- Karaman, S., & Frazzoli, E. (2011). Sampling-based algorithms for optimal motion planning. *International Journal of Robotics Research*, 30(7), 846–894. arXiv:1105.1186.
- LaValle, S. M. (2006). *Planning Algorithms*. Cambridge University Press. §5.3.4: kiểm tra va chạm cho đoạn đường bằng lấy mẫu rời rạc.
- Liang, Y.-D., & Barsky, B. A. (1984). A new concept and method for line clipping. *ACM Transactions on Graphics*, 3(1), 1–22.

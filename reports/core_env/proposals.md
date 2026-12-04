## 6. Đề xuất — chờ nhóm duyệt

> Phần này là **đề xuất**. Mọi con số được trích từ mục 3 ở trên (nguồn: `tables/*.csv`).

**P1 — Ghi vô cực là `null` (cho runner, phần thống kê).** `Result.to_dict` ghi `inf`/`nan` thành `null`; `Result.from_dict` đọc `null` thành `inf` cho `t_first` và `cost`. Mọi dòng JSONL vì vậy là JSON chuẩn (`json.dumps(..., allow_nan=False)` không lỗi, mục 3.4). Khi tổng hợp: lần thất bại có `success = false`, thời gian và chi phí là `∞` (không lấy trung bình; median chỉ có nghĩa khi success > 50%).

**P2 — Runner gọi `check_result` cho mọi lần chạy.** Trên dữ liệu giả, `check_result` bắt được mọi lỗi đã cài, đúng nhãn bất biến, và không báo động giả (mục 3.3). Đề xuất runner ghi thêm trường `violations` (danh sách chuỗi) vào mỗi dòng JSONL và in cảnh báo khi danh sách khác rỗng; bảng tổng hợp báo số lần chạy có vi phạm theo planner (kỳ vọng 0). Đây là kiểm chứng tính nhất quán trên **toàn bộ** các lần chạy thật, không chỉ trên vài ví dụ.

**P3 — Đích là điểm, `goal_radius = η`.** Mọi planner tự cài thử nối tới đúng `x_goal` khi đỉnh mới cách nó ≤ `goal_radius` (mặc định bằng bước steer `η`: 5 cho C1, C2; 10 cho C3); OMPL dùng `GoalState` ngưỡng 1e-6. `check_result` dùng `atol = 1e-6` cho điểm cuối vì vậy. Phần RRT\* / Informed RRT\* cần nêu Nhận xét 1 khi phát biểu completeness / optimality.

**P4 — Báo optimality gap trên C3 là cận trên.** Theo Hệ quả 1, gap so với `c_min` không nhỏ hơn gap thật (mục 3.2: không có vi phạm). Bảng kết quả C3 nên ghi rõ "gap so với c_min (cận trên của gap thật)".

**P5 — Coi `Problem` là bất biến.** Mảng đã chỉ đọc, nhưng các trường vẫn gán lại được (`Problem` không `frozen` để giữ đúng chữ ký đã thống nhất). Quy ước: không gán lại trường sau khi tạo; muốn biến thể thì tạo `Problem` mới.

**Tóm tắt (để nhóm quyết):** `null` cho vô cực trong JSONL; runner gọi `check_result` cho mọi lần chạy và ghi `violations`; đích là điểm với `goal_radius = η`; gap trên C3 ghi là cận trên.

## 7. Tài liệu tham khảo

- Apostol, T. M. (1974). *Mathematical Analysis* (2nd ed.). Addison-Wesley. Chương 6: hàm có biến phân bị chặn và đường cong đo được độ dài.
- Gammell, J. D., Srinivasa, S. S., & Barfoot, T. D. (2014). Informed RRT\*: Optimal sampling-based path planning focused via direct sampling of an admissible ellipsoidal heuristic. *IROS 2014*, 2997–3004. arXiv:1404.2334.
- Karaman, S., & Frazzoli, E. (2011). Sampling-based algorithms for optimal motion planning. *International Journal of Robotics Research*, 30(7), 846–894. arXiv:1105.1186.

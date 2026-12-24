# Mã nguồn tham khảo từ bên thứ ba

Mọi đoạn mã tham khảo từ repo công khai được ghi ở đây, kèm comment ở đầu file tương ứng. Lõi thuật toán (RRT\*, Informed RRT\*, informed sampler, kd-tree, collision checker, FCITLite) do nhóm tự viết hoàn toàn từ bài báo; không sao chép mã nguồn thuật toán từ bên thứ ba. OMPL chỉ được gọi qua Python bindings như thư viện hạ tầng để chạy baseline và đối chiếu.

| Nguồn | Link | File dùng | Phần tự viết / sửa |
| --- | --- | --- | --- |
| OMPL 2.0.3 (thư viện hạ tầng) | https://github.com/ompl/ompl | `src/sbp/baselines/ompl_planners.py` | Chỉ gọi các planner baseline (`RRTConnect`, `RRTstar`, `InformedRRTstar`) qua API Python; nhóm tự viết lớp bọc gắn `CollisionChecker` chung và trích trace theo mẫu/thời gian. |

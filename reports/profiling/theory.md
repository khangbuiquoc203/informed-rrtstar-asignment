## 1. Câu hỏi

Thời gian của mỗi planner đi vào đâu: kiểm tra va chạm, truy vấn láng giềng, cập nhật cây, lấy mẫu, hay phần còn lại của planner? Câu hỏi này đứng sau hướng mở rộng FCITLite: một đồ thị nối đầy đủ bỏ hẳn truy vấn láng giềng và cập nhật cây, đổi lại phải kiểm nhiều cạnh hơn, nên nó chỉ có lợi khi kiểm tra va chạm rẻ.

## 2. Cách đo

- Mỗi planner chạy một lần trên mỗi instance dưới `cProfile`, với số mẫu cố định và seed `SEED`.
- Một thành phần là một module của `sbp`: `env/collision.py` (va chạm), `ds/kdtree.py` (láng giềng), `planners/tree.py` (cây), `sampling/informed.py` (lấy mẫu). Thời gian của một thành phần là thời gian tích lũy của các lời gọi **đi vào** module từ bên ngoài. Vì vậy phần numpy chạy thay cho module được tính vào module, và các lời gọi lồng nhau bên trong một module không bị đếm hai lần.
- Mẫu số là thời gian tích lũy của lời gọi `solve` ngoài cùng. `InformedRRTStar.solve` gọi `RRTStar.solve`; nếu cộng cả hai, mọi tỷ trọng sẽ bị chia đôi.
- "Phần còn lại" là phần thời gian không thuộc bốn module trên: vòng lặp của planner, `steer`, chọn cha, rewire viết trong `planners/rrt_star.py`, tính khóa và hàng đợi của FCITLite.
- `cProfile` làm chậm các lời gọi Python ngắn nhiều hơn các lời gọi numpy dài, nên tỷ trọng chỉ mang tính chỉ dẫn. Cột `wall_s` là một lần chạy không đo với cùng seed.

# Profiling: tỷ trọng thời gian của kiểm tra va chạm — 2026-12-25, commit 0504a15

> Mọi con số ở mục 0 và 3 được sinh bởi `scripts/build_profiling_summary.py` từ `reports/profiling/tables/*.csv` (do `scripts/profile_collision.py` tạo ra). Mục 1–2 viết tay ở `reports/profiling/theory.md`.

## 0. Cấu hình

- Instance: `C1_gap0.03_s100`, `C2_w2_s100`, `C3_d3_s100`, `C3_d4_s100`; một lần chạy mỗi planner và instance, seed 2026.
- Số mẫu: RRT* 5000; Informed RRT* 5000; FCITLite 1000.
- `eta`: C1 = 5.0, C2 = 5.0, C3 = 10.0 (RRT\* và Informed RRT\*); Informed RRT\* dùng mode mặc định `direct`, như ở thí nghiệm chính; FCITLite dùng tham số mặc định.

## 1. Câu hỏi

Thời gian của mỗi planner đi vào đâu: kiểm tra va chạm, truy vấn láng giềng, cập nhật cây, lấy mẫu, hay phần còn lại của planner? Câu hỏi này đứng sau hướng mở rộng FCITLite: một đồ thị nối đầy đủ bỏ hẳn truy vấn láng giềng và cập nhật cây, đổi lại phải kiểm nhiều cạnh hơn, nên nó chỉ có lợi khi kiểm tra va chạm rẻ.

## 2. Cách đo

- Mỗi planner chạy một lần trên mỗi instance dưới `cProfile`, với số mẫu cố định và seed `SEED`.
- Một thành phần là một module của `sbp`: `env/collision.py` (va chạm), `ds/kdtree.py` (láng giềng), `planners/tree.py` (cây), `sampling/informed.py` (lấy mẫu). Thời gian của một thành phần là thời gian tích lũy của các lời gọi **đi vào** module từ bên ngoài. Vì vậy phần numpy chạy thay cho module được tính vào module, và các lời gọi lồng nhau bên trong một module không bị đếm hai lần.
- Mẫu số là thời gian tích lũy của lời gọi `solve` ngoài cùng. `InformedRRTStar.solve` gọi `RRTStar.solve`; nếu cộng cả hai, mọi tỷ trọng sẽ bị chia đôi.
- "Phần còn lại" là phần thời gian không thuộc bốn module trên: vòng lặp của planner, `steer`, chọn cha, rewire viết trong `planners/rrt_star.py`, tính khóa và hàng đợi của FCITLite.
- `cProfile` làm chậm các lời gọi Python ngắn nhiều hơn các lời gọi numpy dài, nên tỷ trọng chỉ mang tính chỉ dẫn. Cột `wall_s` là một lần chạy không đo với cùng seed.

## 3. Kết quả đo

Nguồn: `tables/profile.csv`; Bảng 11 của báo cáo: `report/tables/tabE1_profile.tex`.

| planner | instance | mẫu | state check | wall [s] | profiled [s] | collision | neighbours | tree | sampling | other |
|---|---|---|---|---|---|---|---|---|---|---|
| RRT* | C1_gap0.03_s100 | 5000 | 89634 | 1.846 | 3.029 | 47.3% | 29.4% | 6.2% | 0.0% | 17.1% |
| RRT* | C2_w2_s100 | 5000 | 80332 | 1.714 | 2.964 | 46.0% | 31.2% | 5.4% | 0.0% | 17.4% |
| RRT* | C3_d3_s100 | 5000 | 81456 | 1.625 | 2.766 | 45.6% | 33.7% | 4.8% | 0.0% | 15.8% |
| RRT* | C3_d4_s100 | 5000 | 48700 | 1.445 | 2.290 | 30.9% | 48.6% | 2.9% | 0.0% | 17.6% |
| Informed RRT* | C1_gap0.03_s100 | 5000 | 88740 | 2.123 | 3.760 | 41.6% | 32.7% | 5.3% | 8.0% | 12.4% |
| Informed RRT* | C2_w2_s100 | 5000 | 74232 | 2.314 | 3.848 | 39.9% | 36.4% | 3.9% | 8.6% | 11.3% |
| Informed RRT* | C3_d3_s100 | 5000 | 76322 | 1.836 | 2.979 | 41.2% | 32.8% | 4.2% | 11.5% | 10.3% |
| Informed RRT* | C3_d4_s100 | 5000 | 48406 | 1.772 | 3.115 | 22.8% | 36.8% | 2.2% | 25.8% | 12.5% |
| FCITLite | C1_gap0.03_s100 | 1000 | 3195641 | 7.952 | 13.353 | 80.5% | 0.0% | 0.0% | 0.4% | 19.1% |
| FCITLite | C2_w2_s100 | 1000 | 710820 | 3.609 | 6.426 | 81.1% | 0.0% | 0.0% | 0.8% | 18.0% |
| FCITLite | C3_d3_s100 | 1000 | 111175 | 1.099 | 1.418 | 86.9% | 0.0% | 0.0% | 4.2% | 8.9% |
| FCITLite | C3_d4_s100 | 1000 | 76989 | 0.710 | 1.005 | 84.4% | 0.0% | 0.0% | 6.1% | 9.5% |

- RRT*: va chạm 30.9%–47.3%, láng giềng 29.4%–48.6% trên 4 instance.
- Informed RRT*: va chạm 22.8%–41.6%, láng giềng 32.7%–36.8% trên 4 instance.
- FCITLite: va chạm 80.5%–86.9%, láng giềng 0.0%–0.0% trên 4 instance.

## 4. Giới hạn

- Một lần chạy mỗi ô; tỷ trọng thay đổi theo máy, phiên bản numpy và số mẫu.
- `cProfile` làm chậm các hàm Python ngắn (chọn cha, rewire, cập nhật cây) nhiều hơn các phép numpy dài (kiểm tra va chạm vector hóa), nên tỷ trọng va chạm có thể bị đánh giá thấp.

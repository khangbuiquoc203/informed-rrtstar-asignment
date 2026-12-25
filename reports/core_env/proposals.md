## 6. Quyết định thiết kế (P1–P9)

> Các quyết định rút ra từ mục 1–3 và nơi áp dụng trong mã. Mọi con số ở phần này được trích từ mục 3 (nguồn: `tables/*.csv`).

| # | Quyết định | Áp dụng ở |
|---|---|---|
| P1 | Vô cực ghi là `null` trong JSONL | `Result.to_dict`, `Result.from_dict` (`src/sbp/core/types.py`); `src/sbp/bench/runner.py` |
| P2 | Mọi lần chạy đều qua `check_result` | `src/sbp/bench/runner.py`: trường `violations`, `path_valid` |
| P3 | Đích là điểm; `goal_radius` bằng bước steer `η` | `src/sbp/env/generators.py`; `configs/main.yaml`, `configs/paper_repro.yaml` |
| P4 | Gap trên C3 là cận trên của gap thật | `reports/experiments/summary.md`; Mục 5.1 của báo cáo |
| P5 | `Problem` bất biến | `src/sbp/core/types.py` |
| P6 | `δ` không lớn hơn độ dày nhỏ nhất của vật cản | `configs/envs.yaml`; `tests/test_generators.py` |
| P7 | Chi phí có thể nhỏ hơn `c*` một chút; cận dưới đúng là `c*_{δ/2}` | `tests/test_cost_bound.py`; Mục 5.5 của báo cáo |
| P8 | OMPL kiểm tra cạnh bằng chính `CollisionChecker` | `src/sbp/baselines/ompl_planners.py`; `reports/ompl/summary.md` |
| P9 | `δ` của từng lớp chỉ ghi ở `configs/envs.yaml` | `src/sbp/bench/runner.py` |

**P1 — Ghi vô cực là `null`.** `Result.to_dict` ghi `inf` thành `null`, `-inf` và `nan` thành chuỗi `"-inf"`, `"nan"`; `Result.from_dict` khôi phục đúng từng giá trị. Mọi dòng JSONL vì vậy là JSON chuẩn (`json.dumps(..., allow_nan=False)` không lỗi), và `check_result` cho cùng kết luận trước khi ghi và sau khi đọc lại (mục 3.4). Một kết quả đúng không bao giờ chứa `nan` hay `-inf`; hai chuỗi này chỉ để một kết quả lỗi vẫn đọc lại được và vẫn bị `check_result` báo. Khi tổng hợp, lần thất bại có thời gian và chi phí bằng `∞`; phần thống kê dùng trung vị và hạng, không lấy trung bình.

**P2 — Runner gọi `check_result` cho mọi lần chạy.** Trên dữ liệu giả, `check_result` bắt được mọi lỗi đã cài, đúng nhãn bất biến, và không báo động giả (mục 3.3). Runner ghi danh sách vi phạm vào trường `violations` của mỗi dòng JSONL, và kiểm lại từng cạnh của lời giải bằng một checker mới (`path_valid`). Bảng tổng hợp đếm số lần chạy có vấn đề theo từng cặp (planner, instance), cột `invalid`: phép so dòng cuối của trace với giá trị cuối chỉ bắt một lỗi ghi sổ ở những lần chạy có lần cải thiện cuối đủ muộn (theory.md, Nhận xét sau Mệnh đề 4), nên một lỗi như vậy có thể chỉ hiện ra ở vài lần chạy. Chỉ cần một lần có vi phạm là đủ để biết có lỗi, còn 0 lần thì chưa chứng minh được là không có lỗi.

**P3 — Đích là điểm, `goal_radius = η`.** RRT\* và Informed RRT\* thử nối tới đúng `x_goal` khi đỉnh mới cách nó không quá `goal_radius` (5 cho C1, C2; 10 cho C3), bằng bước steer `η` của thí nghiệm chính và phần tái hiện; FCITLite lấy `x_goal` làm một đỉnh của đồ thị. `check_result` dùng `atol = 1e-6` cho điểm cuối vì OMPL nhận đích trong khoảng đó; wrapper đặt hai đầu mút của đường OMPL đúng bằng start và goal. Các phát biểu về completeness và optimality dựa vào Nhận xét 1.

**P4 — Gap trên C3 là cận trên.** Theo Hệ quả 1, gap so với `c_min` không nhỏ hơn gap thật (mục 3.2: không có vi phạm). Báo cáo nêu điều này ở định nghĩa của cost/ref (Mục 5.1); `reports/experiments/summary.md` ghi `c_min` ở từng dòng của C3.

**P5 — `Problem` bất biến.** Bản đầu của `Problem` chỉ có mảng chỉ đọc, và dựa vào quy ước "không sửa sau khi tạo". Quy ước đó không đủ: `p.obstacles.append(box)` chạy được, `CollisionChecker` không thấy vật cản mới, và hai `Problem` bằng nhau lại cho hai oracle khác nhau (Mệnh đề 1 sai). Vì vậy `Problem` là `frozen`, `obstacles` lưu thành `tuple` (vẫn nhận list khi tạo), mảng có bộ nhớ bất biến, `pickle`/`deepcopy` tạo lại qua constructor (bản sao ở tiến trình con cũng bất biến), và `meta` chỉ chứa giá trị Python thuần. Muốn biến thể thì tạo `Problem` mới. Planner không biết số mẫu ghi `n_samples = -1` ở `Result` **và** ở mọi dòng trace.

**P6 — `δ = 0.5` (C1, C2, maze) và `δ = 1` (C3); quy tắc chọn là `δ ≤ độ dày nhỏ nhất`.** Theo Hệ quả 2(i), điều kiện đủ để không cạnh nào xuyên qua bề dày một vật cản là `δ ≤ w`; bảng ở mục 3.10 cho thấy điều kiện này chặt (khi `δ > w` đã có cạnh xuyên tường được chấp nhận). Quy tắc "`δ ≤ ½ độ dày`" an toàn nhưng không cần thiết, và không quy tắc nào loại được việc cắt góc: phần cắt góc bị chặn bởi nửa dây cung bị sót, tức dưới `δ/2` (Mệnh đề 8, mục 3.9). Các giá trị đang dùng dư ít nhất 8 lần. Độ nhạy của kết quả theo `δ` được đo ở ablation A4 (`reports/ablation_delta/summary.md`).

**P7 — Gap âm nhỏ trên C1, C2 không phải lỗi; cận dưới đúng là `c*_{δ/2}`.** Theo Hệ quả 2(ii), chi phí của một đường mà mọi cạnh đã qua `is_motion_valid` có thể nhỏ hơn `c*`, nhưng luôn không nhỏ hơn `c*_{δ/2}`, chi phí tối ưu của bản đồ có các hộp co lại `δ/2` mỗi phía. Kết quả này áp dụng cho cả OMPL (`reports/ompl/theory.md`, Hệ quả 1). `tests/test_cost_bound.py` tính `c*_{δ/2}` bằng đồ thị tầm nhìn và kiểm `c ≥ c*_{δ/2} − 1e-6` cho mọi lần chạy đã commit trên bản đồ 2 chiều, của mọi planner; một vi phạm nghĩa là có lỗi trong planner, trong bộ kiểm tra va chạm hoặc trong chi phí được ghi. Gap vẫn báo theo `c*`.

**P8 — OMPL dùng chung phép kiểm tra cạnh.** Callback trạng thái của OMPL gọi `is_state_valid`, và mọi phép kiểm tra cạnh đi qua một `MotionValidator` gọi `is_motion_valid`. Vì vậy OMPL kiểm tra cùng `⌈L/δ⌉` điểm trên mỗi cạnh, theo cùng thứ tự, và số check được đếm theo cùng một định nghĩa (`reports/ompl/theory.md`, Mệnh đề 1; kiểm chứng ở `reports/ompl/summary.md`, mục 3.1). Validator mặc định của OMPL kiểm tra theo thứ tự khác, nên số check của nó lệch trên các cạnh va chạm (mục 3.2 của cùng file).

**P9 — Runner lấy δ từ `configs/envs.yaml`.** δ của từng lớp chỉ ghi ở một nơi, khóa `delta` của `configs/envs.yaml`; mọi vật cản của lớp dày ít nhất δ đó, nên không cạnh nào xuyên vật cản (Mệnh đề 13, mục 3.12). Runner tạo `CollisionChecker(p, delta)` theo khóa này, nên mọi planner dùng cùng δ trên cùng lớp. Chỉ ablation A4 đặt δ khác, vì đó là đại lượng nó khảo sát.

## 7. Tài liệu tham khảo

- Apostol, T. M. (1974). *Mathematical Analysis* (2nd ed.). Addison-Wesley. Chương 6: hàm có biến phân bị chặn và đường cong đo được độ dài.
- Goldberg, D. (1991). What every computer scientist should know about floating-point arithmetic. *ACM Computing Surveys*, 23(1), 5–48.
- Gammell, J. D., Srinivasa, S. S., & Barfoot, T. D. (2014). Informed RRT\*: Optimal sampling-based path planning focused via direct sampling of an admissible ellipsoidal heuristic. *IROS 2014*, 2997–3004. arXiv:1404.2334.
- Karaman, S., & Frazzoli, E. (2011). Sampling-based algorithms for optimal motion planning. *International Journal of Robotics Research*, 30(7), 846–894. arXiv:1105.1186.
- LaValle, S. M. (2006). *Planning Algorithms*. Cambridge University Press. §5.3.4: kiểm tra va chạm cho đoạn đường bằng lấy mẫu rời rạc.
- Liang, Y.-D., & Barsky, B. A. (1984). A new concept and method for line clipping. *ACM Transactions on Graphics*, 3(1), 1–22.

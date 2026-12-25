## 1. Thiết kế thí nghiệm

### 1.1 Câu hỏi

1. Trên cùng ngân sách số mẫu, Informed RRT\* của nhóm có cho cost nhỏ hơn RRT\* của nhóm không, và chênh lệch phụ thuộc lớp bài toán thế nào (C1 khe hẹp, C2 khối giữa, C3 hộp ngẫu nhiên d = 3, 4)?
2. RRT\* và Informed RRT\* của nhóm có cho chất lượng lời giải ngang OMPL không (kiểm chứng cài đặt), và so với RRT-Connect (baseline chỉ tìm một lời giải) thì đánh đổi giữa thời gian tới lời giải đầu và chất lượng ra sao?
3. Các kết luận định tính của paper Informed RRT\* (Gammell và cộng sự, IROS 2014, mục VI) có lặp lại được không: thời gian tới mục tiêu 1,02·c\* theo độ rộng bản đồ (Hình 8 của paper), theo độ chặt của mục tiêu (Hình 9), và theo độ hẹp của khe (so với Hình 10; paper dùng mục tiêu "rẻ hơn đường vòng", còn tường C1 chắn kín bản đồ nên ở đây vẫn dùng 1,02·c\*)?

### 1.2 Instance, planner và ngân sách

- **Thí nghiệm chính** (`configs/main.yaml`): một instance báo cáo cho mỗi lớp, `C1_gap0.03_s100`, `C2_w4_s100`, `C3_d3_s100`, `C3_d4_s100` (seed ≥ 100: tập báo cáo, tách khỏi tập chỉnh tham số seed 0–9). Năm planner: RRT\* và Informed RRT\* (`mode="direct"`) của nhóm; RRT-Connect, RRT\* và Informed RRT\* của OMPL. Mọi planner tối ưu dùng cùng ngân sách 10 000 mẫu (tức 10 000 vòng lặp) và cùng bước lái η (5 ở 2-D, 10 ở C3; OMPL: `range`). RRT-Connect dừng ở lời giải đầu nên nhận ngân sách thời gian 10 s. Mỗi planner 50 lần chạy mỗi instance.
- **Tái hiện paper** (`configs/paper_repro.yaml`): C2 với tỷ lệ độ rộng bản đồ / khoảng cách start–goal từ 1 tới 6 (seed 100) và C1 với khe 5 %, 4 %, 3 %, 2 % (seed 100); RRT\* và Informed RRT\* của nhóm dừng ngay khi cost ≤ 1,02·c\* (`stop_ratio`), tối đa 15 000 mẫu; 50 lần chạy mỗi instance. Nhóm thứ hai lặp lại thí nghiệm độ chặt (Hình 9 của paper) trên `C2_w2_s100`: dừng ở 1,01·c\*, các mục tiêu 3 %, 2,5 %, 2 %, 1,5 % đọc từ trace của cùng lần chạy.
- Bước kiểm tra chuyển động δ lấy theo lớp từ `configs/envs.yaml` (0,5 ở 2-D, 1 ở C3), giống nhau cho mọi planner. Mọi phép kiểm tra va chạm, kể cả của OMPL, đi qua cùng `CollisionChecker`, nên số check so được trực tiếp giữa các cài đặt.

### 1.3 Ghép cặp và tái lập

Seed của lần chạy `k` trên instance `I` là từ đầu tiên của `SeedSequence([2026, crc32(I), k])`, không phụ thuộc planner, config hay máy. Do đó lần chạy `k` của RRT\* và của Informed RRT\* dùng cùng chuỗi số ngẫu nhiên; vì Informed RRT\* gọi đúng bước lấy mẫu của RRT\* trước lời giải đầu, hai planner dựng cùng một cây tới thời điểm đó. Với ngân sách số mẫu, mọi số liệu trừ thời gian và bộ nhớ là tất định: chạy lại cùng config cho cùng giá trị (`tests/test_runner.py::test_same_config_same_numbers`).

Mỗi lần chạy là một tiến trình con riêng, có hạn cứng (`timeout`) để không lần chạy nào treo cả thí nghiệm. Sau khi chạy, ngoài phần đo thời gian, runner kiểm tra bất biến I1–I3 của kết quả (`check_result`) và cho từng cạnh của đường đi qua một bộ kiểm tra mới (`path_valid`). Lần chạy thất bại, quá hạn hay lỗi được ghi lại, không bị bỏ.

### 1.4 Đại lượng đo

- **Thành công**: có đường đi tới đích trong ngân sách.
- **Thời gian và số check tới lời giải đầu** (`t_first`, `checks_first`), **số mẫu tới lời giải đầu**.
- **Cost / ref**: cost cuối chia cho c\* (2-D, tính chính xác bằng đồ thị tầm nhìn, `src/sbp/analysis/optimal.py`) hoặc cho c_min = ‖goal − start‖ (C3, chỉ là cận dưới, nên tỷ số ở C3 phóng đại khoảng cách tới tối ưu). Khoảng cách tới tối ưu là `cost / c* − 1`. Trên bản đồ 2-D tỷ số có thể nhỏ hơn 1 một chút: bộ kiểm tra rời rạc cho phép đường đi cắt góc hộp sâu tối đa δ/2 (`reports/core_env/theory.md`, Mệnh đề 8), còn c\* tính cho hộp chính xác.
- **Đường cost–thời gian**: tại mỗi mốc thời gian (hoặc số mẫu), cost tốt nhất của mỗi lần chạy đọc từ trace; vẽ trung vị và IQR của 50 lần chạy. Lần chạy chưa có lời giải tính là ∞, nên đường trung vị chỉ bắt đầu khi quá nửa số lần chạy đã có lời giải.
- **Thời gian tới mục tiêu**: thời điểm của dòng trace đầu tiên có cost ≤ mục tiêu·c\*; ∞ nếu chưa đạt trong ngân sách.
- Phụ: tổng số check, số đỉnh, thời gian toàn bộ, bộ nhớ đỉnh của lần chạy (RSS), độ thoáng (clearance) và tổng góc quay của đường đi (`src/sbp/analysis/metrics.py`).

## 2. Thống kê

- Phân phối của cost và thời gian lệch và có đuôi dài (một số lần chạy tìm lời giải muộn), nên báo cáo **trung vị** kèm **IQR**, và khoảng tin cậy 95 % của trung vị dựng từ thống kê thứ tự `[x_(k), x_(n+1−k)]`, với k lớn nhất thỏa P(Bin(n, ½) ≤ k − 1) ≤ 0,025. Khoảng này đúng với mọi phân phối liên tục, không cần giả định chuẩn (với n = 50: [x₍₁₈₎, x₍₃₃₎], độ phủ 96,7 %).
- Tỷ lệ thành công kèm khoảng Wilson 95 %.
- So sánh hai planner trên một instance: **kiểm định Mann–Whitney hai phía**. Mỗi cặp (đại lượng, planner đối chứng) là một họ, gồm mọi instance và mọi planner được so với planner đối chứng đó, kể cả RRT-Connect; p-value hiệu chỉnh **Holm** để giữ xác suất sai loại I của mỗi họ ≤ 0,05. Kèm cỡ hiệu ứng A = P(X < Y) + ½P(X = Y) (Vargha–Delaney): A = 0,5 là không khác, A > 0,5 là planner đứng trước có giá trị nhỏ hơn. Một kết luận "A tốt hơn B" chỉ được viết khi p sau hiệu chỉnh < 0,05.
- Lần chạy thất bại mang giá trị ∞: đứng cuối trong mọi thứ hạng, nên vẫn được tính và làm xấu đi planner hay thất bại, thay vì bị loại.
- Kiểm định Mann–Whitney không dùng thông tin ghép cặp (Wilcoxon có dùng). Nhóm chọn nó vì nó áp dụng được cho mọi cặp planner, kể cả OMPL (seed của OMPL lấy từ cùng `rng` nhưng chuỗi ngẫu nhiên khác), và vì nó bảo thủ hơn khi cặp có tương quan dương.

### Hạn chế của phép đo

- Thời gian phụ thuộc máy, tải và ngôn ngữ: mã của nhóm là Python, OMPL là C++ nhưng gọi bộ kiểm tra va chạm Python qua callback ở mỗi trạng thái, nên thời gian của OMPL ở đây chủ yếu là thời gian của callback. Số check và số mẫu là đại lượng độc lập ngôn ngữ và là cơ sở chính để so sánh.
- Các lần chạy song song với nhau (máy và số lần chạy song song ở mục 0, `tables/run_info.csv`); thời gian của mỗi lần chạy có nhiễu do tranh chấp bộ nhớ đệm. Các lần chạy của một planner trên một instance nằm liền nhau trong hàng đợi, nên thay đổi tải của máy cũng có thể lẫn vào so sánh thời gian giữa các planner. Kiểm lại bằng một lần chạy mới của cả hai cấu hình (25/12/2026, cùng máy, bản clone mới): mọi cột kết quả của 2 100 lần chạy trùng với `tables/*_runs.csv`, và cả 27 kiểm định trên thời gian giữ nguyên kết luận ở mức 0,05.
- OMPL RRT\* và Informed RRT\* dùng goal bias 5 % (mặc định của OMPL), còn planner của nhóm lấy mẫu đều thuần túy như paper; điều này làm OMPL có lời giải đầu sớm hơn.

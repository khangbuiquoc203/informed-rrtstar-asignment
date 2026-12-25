# Thực nghiệm chính và tái hiện paper — 2026-12-25, commit 0504a15

> Mọi con số ở mục 0, 3–5 được sinh bởi `scripts/build_experiments_summary.py` từ `reports/experiments/tables/*.csv` (do `scripts/run_experiments.py configs/main.yaml` và `configs/paper_repro.yaml`, rồi stage 1 của `scripts/build_experiments_summary.py` tạo ra). Mục 1–2 viết tay ở `reports/experiments/theory.md`.

## 0. Cấu hình và máy chạy

Nguồn: `tables/run_info.csv` (chép từ `raw/*.jsonl.meta.json` của runner); cấu hình ở `configs/main.yaml`, `configs/paper_repro.yaml`.

| config | số lần chạy | chạy song song | thời gian [s] | commit | bắt đầu |
|---|---|---|---|---|---|
| main | 1000 | 6 | 619.6 | b74a668 | 2026-12-23T21:50:16 |
| paper_repro | 1100 | 6 | 383.5 | b74a668 | 2026-12-23T22:00:36 |

- Máy: Intel(R) Core(TM) i7-8700 CPU @ 3.20GHz, 12 CPU, 15.62 GB RAM, Linux-6.6.87.2-microsoft-standard-WSL2-x86_64-with-glibc2.39; Python 3.12.3, numpy 2.5.5, scipy 1.18.1, OMPL 2.0.3.
- Seed của lần chạy `k` trên instance `I` là `run_seed(I, k)` (`src/sbp/bench/runner.py`), như nhau cho mọi planner: các lần chạy được ghép cặp.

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

## 3. Thí nghiệm chính

Nguồn: `tables/main_summary.csv`, `tables/main_tests.csv`; hình `figures/fig2_cost_time.pdf`, `figures/fig3_success_time.pdf`, `figures/figA_cost_samples.pdf`, `figures/figA_box_cost.pdf`; bảng LaTeX `report/tables/tab2_main.tex`.

### 3.1 Bảng tổng hợp

| instance | planner | thành công [Wilson 95%] | t_first [s] trung vị [IQR] | check tới lời giải đầu | mẫu tới lời giải đầu | cost/ref trung vị [CI 95%] | ref | check tổng | thời gian [s] | bộ nhớ đỉnh [MB] | lần chạy lỗi |
|---|---|---|---|---|---|---|---|---|---|---|---|
| C1_gap0.03_s100 | RRT* | 50/50 [0.93, 1.00] | 0.113 [0.055, 0.252] | 4254 | 512 | 1.0092 [1.0077, 1.0103] | c* | 153736 | 4.59 | 9.0 | 0 |
| C1_gap0.03_s100 | Informed RRT* | 50/50 [0.93, 1.00] | 0.110 [0.054, 0.242] | 4254 | 512 | 1.0017 [1.0014, 1.0019] | c* | 157854 | 6.25 | 10.9 | 0 |
| C1_gap0.03_s100 | OMPL RRT-Connect | 50/50 [0.93, 1.00] | 0.024 [0.012, 0.069] | 1077 | – | 1.5319 [1.4215, 1.6220] | c* | 1077 | 0.02 | 8.8 | 0 |
| C1_gap0.03_s100 | OMPL RRT* | 50/50 [0.93, 1.00] | 0.044 [0.017, 0.139] | 2864 | 390 | 1.0072 [1.0065, 1.0085] | c* | 195379 | 3.47 | 13.2 | 0 |
| C1_gap0.03_s100 | OMPL Informed RRT* | 50/50 [0.93, 1.00] | 0.023 [0.011, 0.115] | 2046 | 244 | 1.0016 [1.0011, 1.0020] | c* | 189922 | 3.32 | 13.2 | 0 |
| C2_w4_s100 | RRT* | 50/50 [0.93, 1.00] | 0.118 [0.049, 0.199] | 5078 | 496 | 1.0294 [1.0239, 1.0310] | c* | 203616 | 4.61 | 8.9 | 0 |
| C2_w4_s100 | Informed RRT* | 50/50 [0.93, 1.00] | 0.110 [0.045, 0.202] | 5078 | 496 | 1.0003 [1.0002, 1.0006] | c* | 163280 | 7.12 | 10.1 | 0 |
| C2_w4_s100 | OMPL RRT-Connect | 50/50 [0.93, 1.00] | 0.005 [0.004, 0.006] | 392 | – | 1.6066 [1.5047, 1.8074] | c* | 392 | 0.01 | 8.8 | 0 |
| C2_w4_s100 | OMPL RRT* | 50/50 [0.93, 1.00] | 0.009 [0.006, 0.014] | 1094 | 112 | 1.0339 [1.0289, 1.0397] | c* | 208164 | 3.23 | 13.4 | 0 |
| C2_w4_s100 | OMPL Informed RRT* | 50/50 [0.93, 1.00] | 0.011 [0.008, 0.015] | 1232 | 122 | 1.0002 [1.0000, 1.0005] | c* | 134581 | 2.84 | 12.2 | 0 |
| C3_d3_s100 | RRT* | 50/50 [0.93, 1.00] | 0.130 [0.092, 0.178] | 4680 | 560 | 1.1328 [1.1226, 1.1454] | c_min | 174582 | 4.69 | 8.8 | 0 |
| C3_d3_s100 | Informed RRT* | 50/50 [0.93, 1.00] | 0.140 [0.097, 0.182] | 4680 | 560 | 1.0932 [1.0842, 1.1065] | c_min | 167998 | 5.28 | 10.5 | 0 |
| C3_d3_s100 | OMPL RRT-Connect | 50/50 [0.93, 1.00] | 0.011 [0.008, 0.014] | 688 | – | 1.4908 [1.4563, 1.5882] | c_min | 688 | 0.01 | 10.0 | 0 |
| C3_d3_s100 | OMPL RRT* | 50/50 [0.93, 1.00] | 0.035 [0.026, 0.046] | 2622 | 332 | 1.1224 [1.1164, 1.1387] | c_min | 177246 | 3.44 | 13.4 | 0 |
| C3_d3_s100 | OMPL Informed RRT* | 50/50 [0.93, 1.00] | 0.036 [0.025, 0.052] | 2385 | 317 | 1.0928 [1.0856, 1.1092] | c_min | 167950 | 3.33 | 12.3 | 0 |
| C3_d4_s100 | RRT* | 50/50 [0.93, 1.00] | 0.609 [0.405, 0.782] | 19179 | 2107 | 1.7434 [1.6804, 1.7798] | c_min | 118000 | 3.86 | 9.0 | 0 |
| C3_d4_s100 | Informed RRT* | 50/50 [0.93, 1.00] | 0.627 [0.410, 0.876] | 19179 | 2107 | 1.7720 [1.7190, 1.8407] | c_min | 117704 | 7.63 | 10.8 | 0 |
| C3_d4_s100 | OMPL RRT-Connect | 50/50 [0.93, 1.00] | 0.015 [0.012, 0.023] | 926 | – | 1.6528 [1.5507, 1.7556] | c_min | 926 | 0.02 | 10.0 | 0 |
| C3_d4_s100 | OMPL RRT* | 50/50 [0.93, 1.00] | 0.057 [0.043, 0.100] | 3630 | 470 | 1.6749 [1.5950, 1.7617] | c_min | 122999 | 3.88 | 13.8 | 0 |
| C3_d4_s100 | OMPL Informed RRT* | 50/50 [0.93, 1.00] | 0.077 [0.054, 0.101] | 4650 | 574 | 1.6846 [1.6292, 1.7193] | c_min | 122402 | 4.28 | 13.9 | 0 |

### 3.2 Chất lượng đường đi và số đỉnh (trung vị)

Clearance là khoảng cách nhỏ nhất từ đường đi cuối tới một vật cản; tổng góc quay đo độ trơn (0 với đường thẳng).

| instance | planner | check tổng | số đỉnh | clearance | tổng góc quay [rad] |
|---|---|---|---|---|---|
| C1_gap0.03_s100 | RRT* | 153736 | 9455 | 0.0000 | 2.895 |
| C1_gap0.03_s100 | Informed RRT* | 157854 | 9166 | 0.0000 | 1.651 |
| C1_gap0.03_s100 | OMPL RRT-Connect | 1077 | 78 | 0.2228 | 11.949 |
| C1_gap0.03_s100 | OMPL RRT* | 195379 | 9432 | 0.0000 | 2.387 |
| C1_gap0.03_s100 | OMPL Informed RRT* | 189922 | 8747 | 0.0000 | 1.464 |
| C2_w4_s100 | RRT* | 203616 | 9881 | 0.0338 | 2.974 |
| C2_w4_s100 | Informed RRT* | 163280 | 7178 | 0.0000 | 1.386 |
| C2_w4_s100 | OMPL RRT-Connect | 392 | 32 | 0.8747 | 7.825 |
| C2_w4_s100 | OMPL RRT* | 208164 | 9882 | 0.0218 | 3.202 |
| C2_w4_s100 | OMPL Informed RRT* | 134581 | 6624 | 0.0000 | 1.444 |
| C3_d3_s100 | RRT* | 174582 | 7330 | 0.0000 | 9.281 |
| C3_d3_s100 | Informed RRT* | 167998 | 6714 | 0.0000 | 7.407 |
| C3_d3_s100 | OMPL RRT-Connect | 688 | 43 | 0.0497 | 16.672 |
| C3_d3_s100 | OMPL RRT* | 177246 | 7319 | 0.0045 | 9.176 |
| C3_d3_s100 | OMPL Informed RRT* | 167950 | 4235 | 0.0000 | 7.655 |
| C3_d4_s100 | RRT* | 118000 | 7796 | 0.0843 | 28.580 |
| C3_d4_s100 | Informed RRT* | 117704 | 7792 | 0.1152 | 29.093 |
| C3_d4_s100 | OMPL RRT-Connect | 926 | 58 | 0.0260 | 23.408 |
| C3_d4_s100 | OMPL RRT* | 122999 | 7785 | 0.0579 | 24.262 |
| C3_d4_s100 | OMPL Informed RRT* | 122402 | 7760 | 0.0485 | 24.639 |

### 3.3 Kiểm định (Mann–Whitney hai phía)

Hiệu chỉnh Holm theo từng họ: mỗi cặp (đại lượng, planner đối chứng) là một họ, gồm mọi instance và planner của cặp đó.

| instance | planner | so với | đại lượng | trung vị | trung vị đối chứng | A = P(planner < đối chứng) | p (Holm) |
|---|---|---|---|---|---|---|---|
| C1_gap0.03_s100 | Informed RRT* | RRT* | ratio | 1.002 | 1.009 | 1.00 | 8.5e-17 |
| C1_gap0.03_s100 | OMPL RRT-Connect | RRT* | ratio | 1.532 | 1.009 | 0.00 | 8.5e-17 |
| C1_gap0.03_s100 | OMPL RRT* | RRT* | ratio | 1.007 | 1.009 | 0.68 | 0.0088 |
| C2_w4_s100 | Informed RRT* | RRT* | ratio | 1 | 1.029 | 1.00 | 8.5e-17 |
| C2_w4_s100 | OMPL RRT-Connect | RRT* | ratio | 1.607 | 1.029 | 0.00 | 8.5e-17 |
| C2_w4_s100 | OMPL RRT* | RRT* | ratio | 1.034 | 1.029 | 0.35 | 0.037 |
| C3_d3_s100 | Informed RRT* | RRT* | ratio | 1.093 | 1.133 | 0.87 | 1.5e-09 |
| C3_d3_s100 | OMPL RRT-Connect | RRT* | ratio | 1.491 | 1.133 | 0.00 | 8.5e-17 |
| C3_d3_s100 | OMPL RRT* | RRT* | ratio | 1.122 | 1.133 | 0.59 | 0.27 |
| C3_d4_s100 | Informed RRT* | RRT* | ratio | 1.772 | 1.743 | 0.44 | 0.3 |
| C3_d4_s100 | OMPL RRT-Connect | RRT* | ratio | 1.653 | 1.743 | 0.67 | 0.019 |
| C3_d4_s100 | OMPL RRT* | RRT* | ratio | 1.675 | 1.743 | 0.62 | 0.12 |
| C1_gap0.03_s100 | Informed RRT* | RRT* | checks_first | 4254 | 4254 | 0.50 | 1 |
| C1_gap0.03_s100 | OMPL RRT-Connect | RRT* | checks_first | 1077 | 4254 | 0.75 | 0.0001 |
| C1_gap0.03_s100 | OMPL RRT* | RRT* | checks_first | 2864 | 4254 | 0.54 | 1 |
| C2_w4_s100 | Informed RRT* | RRT* | checks_first | 5078 | 5078 | 0.50 | 1 |
| C2_w4_s100 | OMPL RRT-Connect | RRT* | checks_first | 392 | 5078 | 0.95 | 7.7e-14 |
| C2_w4_s100 | OMPL RRT* | RRT* | checks_first | 1094 | 5078 | 0.85 | 1.4e-08 |
| C3_d3_s100 | Informed RRT* | RRT* | checks_first | 4680 | 4680 | 0.50 | 1 |
| C3_d3_s100 | OMPL RRT-Connect | RRT* | checks_first | 687.5 | 4680 | 0.99 | 3.9e-16 |
| C3_d3_s100 | OMPL RRT* | RRT* | checks_first | 2622 | 4680 | 0.83 | 1.3e-07 |
| C3_d4_s100 | Informed RRT* | RRT* | checks_first | 1.918e+04 | 1.918e+04 | 0.50 | 1 |
| C3_d4_s100 | OMPL RRT-Connect | RRT* | checks_first | 926.5 | 1.918e+04 | 1.00 | 8.5e-17 |
| C3_d4_s100 | OMPL RRT* | RRT* | checks_first | 3630 | 1.918e+04 | 0.98 | 1.4e-15 |
| C1_gap0.03_s100 | Informed RRT* | RRT* | t_first | 0.1102 | 0.1129 | 0.52 | 1 |
| C1_gap0.03_s100 | OMPL RRT-Connect | RRT* | t_first | 0.02351 | 0.1129 | 0.80 | 1.2e-06 |
| C1_gap0.03_s100 | OMPL RRT* | RRT* | t_first | 0.04425 | 0.1129 | 0.67 | 0.018 |
| C2_w4_s100 | Informed RRT* | RRT* | t_first | 0.1103 | 0.1181 | 0.50 | 1 |
| C2_w4_s100 | OMPL RRT-Connect | RRT* | t_first | 0.004741 | 0.1181 | 0.99 | 3.8e-16 |
| C2_w4_s100 | OMPL RRT* | RRT* | t_first | 0.009485 | 0.1181 | 0.94 | 2.4e-13 |
| C3_d3_s100 | Informed RRT* | RRT* | t_first | 0.1401 | 0.13 | 0.49 | 1 |
| C3_d3_s100 | OMPL RRT-Connect | RRT* | t_first | 0.01138 | 0.13 | 1.00 | 1.3e-16 |
| C3_d3_s100 | OMPL RRT* | RRT* | t_first | 0.03479 | 0.13 | 0.95 | 9.5e-14 |
| C3_d4_s100 | Informed RRT* | RRT* | t_first | 0.6268 | 0.6093 | 0.48 | 1 |
| C3_d4_s100 | OMPL RRT-Connect | RRT* | t_first | 0.01529 | 0.6093 | 1.00 | 8.5e-17 |
| C3_d4_s100 | OMPL RRT* | RRT* | t_first | 0.05663 | 0.6093 | 1.00 | 1.3e-16 |
| C1_gap0.03_s100 | Informed RRT* | OMPL Informed RRT* | ratio | 1.002 | 1.002 | 0.46 | 0.88 |
| C2_w4_s100 | Informed RRT* | OMPL Informed RRT* | ratio | 1 | 1 | 0.41 | 0.42 |
| C3_d3_s100 | Informed RRT* | OMPL Informed RRT* | ratio | 1.093 | 1.093 | 0.54 | 0.88 |
| C3_d4_s100 | Informed RRT* | OMPL Informed RRT* | ratio | 1.772 | 1.685 | 0.31 | 0.0043 |
| C1_gap0.03_s100 | Informed RRT* | OMPL RRT-Connect | ratio | 1.002 | 1.532 | 1.00 | 2.8e-17 |
| C2_w4_s100 | Informed RRT* | OMPL RRT-Connect | ratio | 1 | 1.607 | 1.00 | 2.8e-17 |
| C3_d3_s100 | Informed RRT* | OMPL RRT-Connect | ratio | 1.093 | 1.491 | 1.00 | 2.8e-17 |
| C3_d4_s100 | Informed RRT* | OMPL RRT-Connect | ratio | 1.772 | 1.653 | 0.30 | 0.00057 |

### 3.4 Đọc kết quả (tính từ bảng trên)

- Cost cuối của Informed RRT\* nhỏ hơn RRT\* có ý nghĩa (p Holm < 0,05, A > 0,5) ở: C1_gap0.03_s100, C2_w4_s100, C3_d3_s100; lớn hơn có ý nghĩa ở: không instance nào.
- RRT\* của nhóm so với RRT\* của OMPL (cùng 10 000 mẫu, cùng bộ kiểm tra va chạm): khác biệt cost cuối có ý nghĩa ở C1_gap0.03_s100, C2_w4_s100. OMPL dùng goal bias 5 % mặc định nên thường có lời giải đầu sớm hơn; RRT\* của nhóm lấy mẫu đều thuần túy như trong paper.
- Trước lời giải đầu hai planner của nhóm dựng cùng một cây (cùng seed), nên cột "check tới lời giải đầu" của RRT\* và Informed RRT\* trùng nhau từng lần chạy; khác biệt chỉ đến sau lời giải đầu.

## 4. Tái hiện thí nghiệm của paper Informed RRT\*

Nguồn: `tables/paper_summary.csv`, `tables/paper_tests.csv`; hình `figures/fig6_width_{time,samples}.pdf` (độ rộng bản đồ, C2), `figures/fig7_gap_{time,samples}.pdf` (khe hẹp, C1), `figures/fig9_tolerance_time.pdf` (độ chặt mục tiêu); bảng LaTeX `report/tables/tab4_paper.tex`.

### 4.1 Thời gian và số mẫu tới 1,02·c\*

| instance | planner | đạt 1,02 c* | thời gian tới 1,02 c* [s] trung vị [CI 95%] | số mẫu tới 1,02 c* trung vị [CI 95%] |
|---|---|---|---|---|
| C1_gap0.02_s100 | RRT* | 50/50 | 2.070 [1.778, 2.522] | 5091 [4430, 6135] |
| C1_gap0.02_s100 | Informed RRT* | 50/50 | 0.803 [0.659, 0.950] | 1980 [1597, 2335] |
| C1_gap0.03_s100 | RRT* | 50/50 | 1.865 [1.718, 2.511] | 4462 [3995, 5669] |
| C1_gap0.03_s100 | Informed RRT* | 50/50 | 0.727 [0.686, 0.793] | 1815 [1737, 1992] |
| C1_gap0.04_s100 | RRT* | 50/50 | 1.947 [1.749, 2.099] | 4507 [4173, 4948] |
| C1_gap0.04_s100 | Informed RRT* | 50/50 | 0.712 [0.638, 0.776] | 1764 [1578, 1910] |
| C1_gap0.05_s100 | RRT* | 50/50 | 1.972 [1.748, 2.500] | 4540 [3974, 5672] |
| C1_gap0.05_s100 | Informed RRT* | 50/50 | 0.620 [0.564, 0.694] | 1492 [1389, 1631] |
| C2_w1_s100 | RRT* | 50/50 | 0.449 [0.395, 0.519] | 1142 [1002, 1429] |
| C2_w1_s100 | Informed RRT* | 50/50 | 0.218 [0.195, 0.240] | 572 [532, 620] |
| C2_w2_s100 | RRT* | 50/50 | 1.408 [1.238, 1.533] | 3252 [2863, 3659] |
| C2_w2_s100 | Informed RRT* | 50/50 | 0.294 [0.252, 0.339] | 796 [700, 854] |
| C2_w2_s100 | RRT* (dừng ở 1 %) | 50/50 | 1.433 [1.215, 1.573] | 3252 [2863, 3659] |
| C2_w2_s100 | Informed RRT* (dừng ở 1 %) | 50/50 | 0.305 [0.291, 0.352] | 796 [700, 854] |
| C2_w3_s100 | RRT* | 46/50 | 4.035 [3.170, 4.580] | 8560 [6934, 9789] |
| C2_w3_s100 | Informed RRT* | 50/50 | 0.374 [0.336, 0.439] | 1040 [950, 1175] |
| C2_w4_s100 | RRT* | 36/50 | 5.694 [5.183, 6.858] | 11869 [10378, 14192] |
| C2_w4_s100 | Informed RRT* | 50/50 | 0.517 [0.427, 0.569] | 1364 [1176, 1639] |
| C2_w5_s100 | RRT* | 3/50 | ∞ [∞, ∞] | ∞ [∞, ∞] |
| C2_w5_s100 | Informed RRT* | 50/50 | 0.596 [0.512, 0.686] | 1718 [1514, 1916] |
| C2_w6_s100 | RRT* | 0/50 | ∞ [∞, ∞] | ∞ [∞, ∞] |
| C2_w6_s100 | Informed RRT* | 50/50 | 0.590 [0.487, 0.774] | 1674 [1447, 2004] |

### 4.2 Độ chặt của mục tiêu (C2_w2_s100, dừng ở 1 %)

| mục tiêu trên c* | Informed RRT* | RRT* |
|---|---|---|
| 3.0 % | 50/50: 0.256 [0.224, 0.286] | 50/50: 0.915 [0.816, 1.005] |
| 2.5 % | 50/50: 0.278 [0.257, 0.329] | 50/50: 1.167 [0.966, 1.325] |
| 2.0 % | 50/50: 0.305 [0.291, 0.352] | 50/50: 1.433 [1.215, 1.573] |
| 1.5 % | 50/50: 0.367 [0.316, 0.409] | 50/50: 1.929 [1.584, 2.290] |
| 1.0 % | 50/50: 0.489 [0.417, 0.520] | 47/50: 2.995 [2.509, 3.562] |

### 4.3 Kiểm định Informed RRT\* so với RRT\* (Mann–Whitney hai phía, Holm theo từng đại lượng; chưa đạt = ∞)

| instance | đại lượng | trung vị Informed | trung vị RRT* | A = P(Informed < RRT*) | p (Holm) |
|---|---|---|---|---|---|
| C1_gap0.02_s100 | t_target_20 | 0.8029 | 2.07 | 0.93 | 1.9e-13 |
| C1_gap0.03_s100 | t_target_20 | 0.7266 | 1.865 | 0.97 | 3e-15 |
| C1_gap0.04_s100 | t_target_20 | 0.7122 | 1.947 | 0.99 | 8.8e-17 |
| C1_gap0.05_s100 | t_target_20 | 0.6203 | 1.972 | 0.99 | 8.7e-17 |
| C2_w1_s100 | t_target_20 | 0.2176 | 0.4486 | 0.94 | 1.1e-13 |
| C2_w2_s100 | t_target_20 | 0.2935 | 1.408 | 1.00 | 5.1e-17 |
| C2_w3_s100 | t_target_20 | 0.3742 | 4.035 | 1.00 | 5.1e-17 |
| C2_w4_s100 | t_target_20 | 0.517 | 5.694 | 1.00 | 5.1e-17 |
| C2_w5_s100 | t_target_20 | 0.5959 | ∞ | 1.00 | 8.2e-19 |
| C2_w6_s100 | t_target_20 | 0.5899 | ∞ | 1.00 | 3.3e-19 |
| C1_gap0.02_s100 | s_target_20 | 1980 | 5091 | 0.91 | 1.7e-12 |
| C1_gap0.03_s100 | s_target_20 | 1815 | 4462 | 0.95 | 2.9e-14 |
| C1_gap0.04_s100 | s_target_20 | 1764 | 4507 | 0.99 | 1.1e-16 |
| C1_gap0.05_s100 | s_target_20 | 1492 | 4540 | 0.99 | 1.1e-16 |
| C2_w1_s100 | s_target_20 | 572 | 1142 | 0.95 | 2.9e-14 |
| C2_w2_s100 | s_target_20 | 796.5 | 3252 | 1.00 | 5.1e-17 |
| C2_w3_s100 | s_target_20 | 1040 | 8560 | 1.00 | 5.1e-17 |
| C2_w4_s100 | s_target_20 | 1364 | 1.187e+04 | 1.00 | 5.1e-17 |
| C2_w5_s100 | s_target_20 | 1718 | ∞ | 1.00 | 8.2e-19 |
| C2_w6_s100 | s_target_20 | 1674 | ∞ | 1.00 | 3.3e-19 |
| C2_w2_s100 | t_target_30 | 0.2555 | 0.9151 | 0.99 | 2.6e-17 |
| C2_w2_s100 | t_target_25 | 0.278 | 1.167 | 1.00 | 1e-17 |
| C2_w2_s100 | t_target_20 | 0.3054 | 1.433 | 1.00 | 9e-18 |
| C2_w2_s100 | t_target_15 | 0.3668 | 1.929 | 1.00 | 7.1e-18 |
| C2_w2_s100 | t_target_10 | 0.4892 | 2.995 | 1.00 | 7.1e-18 |

### 4.4 Đối chiếu với paper

- Paper (Hình 8): thời gian của RRT\* tăng theo độ rộng bản đồ, còn của Informed RRT\* gần như không phụ thuộc độ rộng. Ở đây: `C2_w1_s100`: trung vị RRT\* 0.449 s, Informed 0.218 s, tỷ số 2.1; `C2_w6_s100`: trung vị RRT\* ∞ s, Informed 0.590 s, tỷ số ∞ (RRT\* chưa đạt ở trung vị).
- Paper (Hình 10) thay đổi tỷ lệ khe, với mục tiêu là một đường rẻ hơn đường vòng qua vật cản. Tường của C1 chắn kín bản đồ nên không có đường vòng; ở đây mục tiêu vẫn là 1,02·c\*. Trên C1, từ khe 5 % tới khe 2 %: RRT* 1.972 s → 2.070 s; Informed RRT* 0.620 s → 0.803 s.
- Khác biệt với paper: 50 thay vì 100 lần chạy, trần 15 000 mẫu; bước lái η = 5 cố định, trong khi paper đặt bước lái bằng bán kính nối ở mỗi vòng, và với Informed RRT\* tính bán kính cho bài toán con trong E(c); đo trên Intel(R) Core(TM) i7-8700 CPU @ 3.20GHz với 6 lần chạy song song; so sánh nên đọc theo xu hướng và theo số mẫu, không theo giá trị tuyệt đối của thời gian.

## 5. Kiểm tra tính hợp lệ của mọi lần chạy

Nguồn: `tables/main_runs.csv`, `tables/paper_runs.csv` (một dòng mỗi lần chạy).

- Tổng 2100 lần chạy; vi phạm bất biến `check_result`: 0; đường đi không qua được bộ kiểm tra mới (`path_valid = 0`): 0; quá hạn cứng (`timeout`): 0; lỗi ngoại lệ: 0.
- Lần chạy có cost < c\* trên bản đồ 2-D: 33 (nhỏ nhất cost/c\* = 0.99736). Đây không phải lỗi: bộ kiểm tra rời rạc cho phép cắt góc hộp sâu tối đa δ/2 (`reports/core_env/theory.md`, Mệnh đề 8), còn c\* tính cho hộp chính xác.

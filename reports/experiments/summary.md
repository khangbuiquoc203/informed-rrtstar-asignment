# Thực nghiệm chính và tái hiện paper — 2026-12-22, commit 97fb2b6 (+ thay đổi chưa commit)

> Mọi con số ở mục 0, 3–5 được sinh bởi `scripts/build_experiments_summary.py` từ `reports/experiments/tables/*.csv` (do `scripts/run_experiments.py configs/main.yaml` và `configs/paper_repro.yaml`, rồi stage 1 của `scripts/build_experiments_summary.py` tạo ra). Mục 1–2 viết tay ở `reports/experiments/theory.md`.

## 0. Cấu hình và máy chạy

Nguồn: `tables/run_info.csv` (chép từ `raw/*.jsonl.meta.json` của runner); cấu hình ở `configs/main.yaml`, `configs/paper_repro.yaml`.

| config | số lần chạy | chạy song song | thời gian [s] | commit | bắt đầu |
|---|---|---|---|---|---|
| main | 1000 | 2 | 1044.4 | ab5dbf5 (+ thay đổi chưa commit) | 2026-12-22T00:54:55 |
| paper_repro | 1100 | 2 | 663.2 | e1ca4e2 | 2026-12-22T01:12:20 |

- Máy: Intel(R) Xeon(R) Processor @ 2.10GHz, 2 CPU, 7.84 GB RAM, Linux-6.18.44-fc-v3140-x86_64-with-glibc2.39; Python 3.13.18, numpy 2.5.3, scipy 1.18.1, OMPL 2.0.3.
- Seed của lần chạy `k` trên instance `I` là `run_seed(I, k)` (`src/sbp/bench/runner.py`), như nhau cho mọi planner: các lần chạy được ghép cặp.

## 1. Thiết kế thí nghiệm

### 1.1 Câu hỏi

1. Trên cùng ngân sách số mẫu, Informed RRT\* của nhóm có cho cost nhỏ hơn RRT\* của nhóm không, và chênh lệch phụ thuộc lớp bài toán thế nào (C1 khe hẹp, C2 khối giữa, C3 hộp ngẫu nhiên d = 3, 4)?
2. RRT\* và Informed RRT\* của nhóm có cho chất lượng lời giải ngang OMPL không (kiểm chứng cài đặt), và so với RRT-Connect (baseline chỉ tìm một lời giải) thì đánh đổi giữa thời gian tới lời giải đầu và chất lượng ra sao?
3. Các kết luận định tính của paper Informed RRT\* (Gammell và cộng sự, IROS 2014, mục VI) có lặp lại được không: thời gian tới mục tiêu 1,02·c\* theo độ rộng bản đồ (Hình 8 của paper), theo độ hẹp của khe (Hình 10), và theo độ chặt của mục tiêu (Hình 9)?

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
- So sánh hai planner trên một instance: **kiểm định Mann–Whitney hai phía**; mọi so sánh trong một bảng là một họ, p-value hiệu chỉnh **Holm** để giữ xác suất sai loại I của cả họ ≤ 0,05. Kèm cỡ hiệu ứng A = P(X < Y) + ½P(X = Y) (Vargha–Delaney): A = 0,5 là không khác, A > 0,5 là planner đứng trước có giá trị nhỏ hơn. Một kết luận "A tốt hơn B" chỉ được viết khi p sau hiệu chỉnh < 0,05.
- Lần chạy thất bại mang giá trị ∞: đứng cuối trong mọi thứ hạng, nên vẫn được tính và làm xấu đi planner hay thất bại, thay vì bị loại.
- Kiểm định Mann–Whitney không dùng thông tin ghép cặp (Wilcoxon có dùng). Nhóm chọn nó vì nó áp dụng được cho mọi cặp planner, kể cả OMPL (seed của OMPL lấy từ cùng `rng` nhưng chuỗi ngẫu nhiên khác), và vì nó bảo thủ hơn khi cặp có tương quan dương.

### Hạn chế của phép đo

- Thời gian phụ thuộc máy, tải và ngôn ngữ: mã của nhóm là Python, OMPL là C++ nhưng gọi bộ kiểm tra va chạm Python qua callback ở mỗi trạng thái, nên thời gian của OMPL ở đây chủ yếu là thời gian của callback. Số check và số mẫu là đại lượng độc lập ngôn ngữ và là cơ sở chính để so sánh.
- Thí nghiệm chạy trên máy ảo 2 vCPU với 2 lần chạy song song; thời gian của mỗi lần chạy có nhiễu do tranh chấp bộ nhớ đệm.
- OMPL RRT\* và Informed RRT\* dùng goal bias 5 % (mặc định của OMPL), còn planner của nhóm lấy mẫu đều thuần túy như paper; điều này làm OMPL có lời giải đầu sớm hơn.

## 3. Thí nghiệm chính

Nguồn: `tables/main_summary.csv`, `tables/main_tests.csv`; hình `figures/fig2_cost_time.pdf`, `figures/fig3_success_time.pdf`, `figures/figA_cost_samples.pdf`, `figures/figA_box_cost.pdf`; bảng LaTeX `report/tables/tab2_main.tex`.

### 3.1 Bảng tổng hợp

| instance | planner | thành công [Wilson 95%] | t_first [s] trung vị [IQR] | check tới lời giải đầu | mẫu tới lời giải đầu | cost/ref trung vị [CI 95%] | ref | check tổng | thời gian [s] | bộ nhớ đỉnh [MB] | lần chạy lỗi |
|---|---|---|---|---|---|---|---|---|---|---|---|
| C1_gap0.03_s100 | RRT* | 50/50 [0.93, 1.00] | 0.061 [0.028, 0.121] | 4254 | 512 | 1.0092 [1.0077, 1.0103] | c* | 153736 | 2.23 | 8.7 | 0 |
| C1_gap0.03_s100 | Informed RRT* | 50/50 [0.93, 1.00] | 0.060 [0.027, 0.127] | 4254 | 512 | 1.0017 [1.0014, 1.0019] | c* | 157854 | 2.91 | 10.7 | 0 |
| C1_gap0.03_s100 | OMPL RRT-Connect | 50/50 [0.93, 1.00] | 0.007 [0.005, 0.025] | 1077 | – | 1.5319 [1.4215, 1.6220] | c* | 1077 | 0.01 | 9.1 | 0 |
| C1_gap0.03_s100 | OMPL RRT* | 50/50 [0.93, 1.00] | 0.021 [0.009, 0.066] | 2864 | 390 | 1.0072 [1.0065, 1.0085] | c* | 195379 | 1.61 | 13.9 | 0 |
| C1_gap0.03_s100 | OMPL Informed RRT* | 50/50 [0.93, 1.00] | 0.012 [0.007, 0.054] | 2046 | 244 | 1.0016 [1.0011, 1.0020] | c* | 189922 | 1.64 | 13.9 | 0 |
| C2_w4_s100 | RRT* | 50/50 [0.93, 1.00] | 0.062 [0.022, 0.101] | 5078 | 496 | 1.0294 [1.0239, 1.0310] | c* | 203616 | 2.29 | 8.9 | 0 |
| C2_w4_s100 | Informed RRT* | 50/50 [0.93, 1.00] | 0.081 [0.028, 0.123] | 5078 | 496 | 1.0003 [1.0002, 1.0006] | c* | 163280 | 3.84 | 10.6 | 0 |
| C2_w4_s100 | OMPL RRT-Connect | 50/50 [0.93, 1.00] | 0.003 [0.002, 0.004] | 392 | – | 1.6066 [1.5047, 1.8074] | c* | 392 | 0.00 | 9.3 | 0 |
| C2_w4_s100 | OMPL RRT* | 50/50 [0.93, 1.00] | 0.007 [0.004, 0.009] | 1094 | 112 | 1.0339 [1.0289, 1.0397] | c* | 208164 | 1.69 | 14.3 | 0 |
| C2_w4_s100 | OMPL Informed RRT* | 50/50 [0.93, 1.00] | 0.007 [0.004, 0.009] | 1232 | 122 | 1.0002 [1.0000, 1.0005] | c* | 134581 | 1.35 | 12.6 | 0 |
| C3_d3_s100 | RRT* | 50/50 [0.93, 1.00] | 0.069 [0.050, 0.092] | 4680 | 560 | 1.1328 [1.1226, 1.1454] | c_min | 174582 | 2.36 | 9.9 | 0 |
| C3_d3_s100 | Informed RRT* | 50/50 [0.93, 1.00] | 0.080 [0.053, 0.099] | 4680 | 560 | 1.0932 [1.0842, 1.1065] | c_min | 167996 | 2.77 | 11.6 | 0 |
| C3_d3_s100 | OMPL RRT-Connect | 50/50 [0.93, 1.00] | 0.007 [0.006, 0.008] | 688 | – | 1.4908 [1.4563, 1.5882] | c_min | 688 | 0.01 | 11.8 | 0 |
| C3_d3_s100 | OMPL RRT* | 50/50 [0.93, 1.00] | 0.024 [0.016, 0.033] | 2622 | 332 | 1.1224 [1.1164, 1.1387] | c_min | 177246 | 2.50 | 14.1 | 0 |
| C3_d3_s100 | OMPL Informed RRT* | 50/50 [0.93, 1.00] | 0.023 [0.015, 0.033] | 2385 | 317 | 1.0928 [1.0856, 1.1092] | c_min | 167950 | 2.42 | 12.9 | 0 |
| C3_d4_s100 | RRT* | 50/50 [0.93, 1.00] | 0.325 [0.252, 0.477] | 19179 | 2107 | 1.7434 [1.6804, 1.7798] | c_min | 118000 | 2.11 | 10.8 | 0 |
| C3_d4_s100 | Informed RRT* | 50/50 [0.93, 1.00] | 0.325 [0.219, 0.470] | 19179 | 2107 | 1.7720 [1.7190, 1.8407] | c_min | 117717 | 3.83 | 12.5 | 0 |
| C3_d4_s100 | OMPL RRT-Connect | 50/50 [0.93, 1.00] | 0.013 [0.011, 0.018] | 926 | – | 1.6528 [1.5507, 1.7556] | c_min | 926 | 0.01 | 12.7 | 0 |
| C3_d4_s100 | OMPL RRT* | 50/50 [0.93, 1.00] | 0.037 [0.024, 0.076] | 3630 | 470 | 1.6749 [1.5950, 1.7617] | c_min | 122999 | 3.60 | 14.4 | 0 |
| C3_d4_s100 | OMPL Informed RRT* | 50/50 [0.93, 1.00] | 0.043 [0.030, 0.055] | 4650 | 574 | 1.6846 [1.6292, 1.7193] | c_min | 122402 | 2.84 | 14.5 | 0 |

### 3.2 Kiểm định (Mann–Whitney hai phía, Holm trên toàn bảng)

| instance | planner | so với | đại lượng | trung vị | trung vị đối chứng | A = P(planner < đối chứng) | p (Holm) |
|---|---|---|---|---|---|---|---|
| C1_gap0.03_s100 | Informed RRT* | RRT* | ratio | 1.002 | 1.009 | 1.00 | 5.7e-17 |
| C1_gap0.03_s100 | OMPL RRT* | RRT* | ratio | 1.007 | 1.009 | 0.68 | 0.0073 |
| C2_w4_s100 | Informed RRT* | RRT* | ratio | 1 | 1.029 | 1.00 | 5.7e-17 |
| C2_w4_s100 | OMPL RRT* | RRT* | ratio | 1.034 | 1.029 | 0.35 | 0.037 |
| C3_d3_s100 | Informed RRT* | RRT* | ratio | 1.093 | 1.133 | 0.87 | 1.3e-09 |
| C3_d3_s100 | OMPL RRT* | RRT* | ratio | 1.122 | 1.133 | 0.59 | 0.27 |
| C3_d4_s100 | Informed RRT* | RRT* | ratio | 1.772 | 1.743 | 0.44 | 0.3 |
| C3_d4_s100 | OMPL RRT* | RRT* | ratio | 1.675 | 1.743 | 0.62 | 0.12 |
| C1_gap0.03_s100 | Informed RRT* | RRT* | checks_first | 4254 | 4254 | 0.50 | 1 |
| C1_gap0.03_s100 | OMPL RRT* | RRT* | checks_first | 2864 | 4254 | 0.54 | 1 |
| C2_w4_s100 | Informed RRT* | RRT* | checks_first | 5078 | 5078 | 0.50 | 1 |
| C2_w4_s100 | OMPL RRT* | RRT* | checks_first | 1094 | 5078 | 0.85 | 1.2e-08 |
| C3_d3_s100 | Informed RRT* | RRT* | checks_first | 4680 | 4680 | 0.50 | 1 |
| C3_d3_s100 | OMPL RRT* | RRT* | checks_first | 2622 | 4680 | 0.83 | 1.1e-07 |
| C3_d4_s100 | Informed RRT* | RRT* | checks_first | 1.918e+04 | 1.918e+04 | 0.50 | 1 |
| C3_d4_s100 | OMPL RRT* | RRT* | checks_first | 3630 | 1.918e+04 | 0.98 | 1.1e-15 |
| C1_gap0.03_s100 | Informed RRT* | RRT* | t_first | 0.06029 | 0.061 | 0.50 | 1 |
| C1_gap0.03_s100 | OMPL RRT* | RRT* | t_first | 0.02083 | 0.061 | 0.70 | 0.0039 |
| C2_w4_s100 | Informed RRT* | RRT* | t_first | 0.08081 | 0.0618 | 0.42 | 0.7 |
| C2_w4_s100 | OMPL RRT* | RRT* | t_first | 0.006571 | 0.0618 | 0.94 | 3.9e-13 |
| C3_d3_s100 | Informed RRT* | RRT* | t_first | 0.08028 | 0.06857 | 0.46 | 1 |
| C3_d3_s100 | OMPL RRT* | RRT* | t_first | 0.02378 | 0.06857 | 0.92 | 3.1e-12 |
| C3_d4_s100 | Informed RRT* | RRT* | t_first | 0.3252 | 0.3246 | 0.52 | 1 |
| C3_d4_s100 | OMPL RRT* | RRT* | t_first | 0.03682 | 0.3246 | 0.99 | 2.8e-16 |
| C1_gap0.03_s100 | Informed RRT* | OMPL Informed RRT* | ratio | 1.002 | 1.002 | 0.46 | 0.88 |
| C2_w4_s100 | Informed RRT* | OMPL Informed RRT* | ratio | 1 | 1 | 0.41 | 0.42 |
| C3_d3_s100 | Informed RRT* | OMPL Informed RRT* | ratio | 1.093 | 1.093 | 0.54 | 0.88 |
| C3_d4_s100 | Informed RRT* | OMPL Informed RRT* | ratio | 1.772 | 1.685 | 0.31 | 0.0043 |

### 3.3 Đọc kết quả (tính từ bảng trên)

- Cost cuối của Informed RRT\* nhỏ hơn RRT\* có ý nghĩa (p Holm < 0,05, A > 0,5) ở: C1_gap0.03_s100, C2_w4_s100, C3_d3_s100; lớn hơn có ý nghĩa ở: không instance nào.
- RRT\* của nhóm so với RRT\* của OMPL (cùng 10 000 mẫu, cùng bộ kiểm tra va chạm): khác biệt cost cuối có ý nghĩa ở C1_gap0.03_s100, C2_w4_s100. OMPL dùng goal bias 5 % mặc định nên thường có lời giải đầu sớm hơn; RRT\* của nhóm lấy mẫu đều thuần túy như trong paper.
- Trước lời giải đầu hai planner của nhóm dựng cùng một cây (cùng seed), nên cột "check tới lời giải đầu" của RRT\* và Informed RRT\* trùng nhau từng lần chạy; khác biệt chỉ đến sau lời giải đầu.

## 4. Tái hiện thí nghiệm của paper Informed RRT\*

Nguồn: `tables/paper_summary.csv`, `tables/paper_tests.csv`; hình `figures/fig6_width_{time,samples}.pdf` (độ rộng bản đồ, C2), `figures/fig7_gap_{time,samples}.pdf` (khe hẹp, C1), `figures/fig9_tolerance_time.pdf` (độ chặt mục tiêu); bảng LaTeX `report/tables/tab4_paper.tex`.

### 4.1 Thời gian và số mẫu tới 1,02·c\*

| instance | planner | đạt 1,02 c* | thời gian tới 1,02 c* [s] trung vị [CI 95%] | số mẫu tới 1,02 c* trung vị [CI 95%] |
|---|---|---|---|---|
| C1_gap0.02_s100 | RRT* | 50/50 | 1.202 [1.045, 1.363] | 5091 [4430, 6135] |
| C1_gap0.02_s100 | Informed RRT* | 50/50 | 0.471 [0.367, 0.577] | 1980 [1597, 2335] |
| C1_gap0.03_s100 | RRT* | 50/50 | 1.011 [0.892, 1.267] | 4462 [3995, 5669] |
| C1_gap0.03_s100 | Informed RRT* | 50/50 | 0.419 [0.380, 0.451] | 1815 [1737, 1992] |
| C1_gap0.04_s100 | RRT* | 50/50 | 0.969 [0.885, 1.082] | 4507 [4173, 4948] |
| C1_gap0.04_s100 | Informed RRT* | 50/50 | 0.365 [0.343, 0.390] | 1764 [1578, 1910] |
| C1_gap0.05_s100 | RRT* | 50/50 | 1.103 [0.889, 1.340] | 4540 [3974, 5672] |
| C1_gap0.05_s100 | Informed RRT* | 50/50 | 0.386 [0.332, 0.432] | 1492 [1389, 1631] |
| C2_w1_s100 | RRT* | 50/50 | 0.259 [0.223, 0.289] | 1142 [1002, 1429] |
| C2_w1_s100 | Informed RRT* | 50/50 | 0.145 [0.129, 0.168] | 572 [532, 620] |
| C2_w2_s100 | RRT* | 50/50 | 0.957 [0.817, 1.178] | 3252 [2863, 3659] |
| C2_w2_s100 | Informed RRT* | 50/50 | 0.199 [0.159, 0.216] | 796 [700, 854] |
| C2_w2_s100 | RRT* (dừng ở 1 %) | 50/50 | 0.817 [0.703, 0.996] | 3252 [2863, 3659] |
| C2_w2_s100 | Informed RRT* (dừng ở 1 %) | 50/50 | 0.172 [0.155, 0.197] | 796 [700, 854] |
| C2_w3_s100 | RRT* | 46/50 | 2.851 [2.349, 3.420] | 8560 [6934, 9789] |
| C2_w3_s100 | Informed RRT* | 50/50 | 0.270 [0.250, 0.309] | 1040 [950, 1175] |
| C2_w4_s100 | RRT* | 36/50 | 3.475 [2.851, 4.153] | 11869 [10378, 14192] |
| C2_w4_s100 | Informed RRT* | 50/50 | 0.285 [0.254, 0.317] | 1364 [1176, 1639] |
| C2_w5_s100 | RRT* | 3/50 | ∞ [∞, ∞] | ∞ [∞, ∞] |
| C2_w5_s100 | Informed RRT* | 50/50 | 0.325 [0.279, 0.362] | 1718 [1514, 1916] |
| C2_w6_s100 | RRT* | 0/50 | ∞ [∞, ∞] | ∞ [∞, ∞] |
| C2_w6_s100 | Informed RRT* | 50/50 | 0.284 [0.266, 0.351] | 1674 [1447, 2004] |

### 4.2 Độ chặt của mục tiêu (C2_w2_s100, dừng ở 1 %)

| mục tiêu trên c* | Informed RRT* | RRT* |
|---|---|---|
| 3.0 % | 50/50: 0.144 [0.122, 0.171] | 50/50: 0.559 [0.457, 0.688] |
| 2.5 % | 50/50: 0.155 [0.138, 0.182] | 50/50: 0.684 [0.586, 0.786] |
| 2.0 % | 50/50: 0.172 [0.155, 0.197] | 50/50: 0.817 [0.703, 0.996] |
| 1.5 % | 50/50: 0.191 [0.182, 0.233] | 50/50: 1.222 [0.931, 1.425] |
| 1.0 % | 50/50: 0.259 [0.243, 0.298] | 47/50: 1.885 [1.596, 2.061] |

### 4.3 Kiểm định Informed RRT\* so với RRT\* (Mann–Whitney hai phía, Holm trên toàn bảng; chưa đạt = ∞)

| instance | đại lượng | trung vị Informed | trung vị RRT* | A = P(Informed < RRT*) | p (Holm) |
|---|---|---|---|---|---|
| C1_gap0.02_s100 | t_target_20 | 0.4715 | 1.202 | 0.94 | 8.6e-14 |
| C1_gap0.03_s100 | t_target_20 | 0.4191 | 1.011 | 0.95 | 2e-14 |
| C1_gap0.04_s100 | t_target_20 | 0.3648 | 0.9691 | 1.00 | 5.7e-17 |
| C1_gap0.05_s100 | t_target_20 | 0.3864 | 1.103 | 0.98 | 7.6e-16 |
| C2_w1_s100 | t_target_20 | 0.1447 | 0.2589 | 0.89 | 1.7e-11 |
| C2_w2_s100 | t_target_20 | 0.1993 | 0.957 | 1.00 | 5.1e-17 |
| C2_w3_s100 | t_target_20 | 0.2704 | 2.851 | 1.00 | 5.1e-17 |
| C2_w4_s100 | t_target_20 | 0.2845 | 3.475 | 1.00 | 5.1e-17 |
| C2_w5_s100 | t_target_20 | 0.3251 | ∞ | 1.00 | 8.2e-19 |
| C2_w6_s100 | t_target_20 | 0.2841 | ∞ | 1.00 | 3.3e-19 |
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
| C2_w2_s100 | t_target_30 | 0.1438 | 0.559 | 0.99 | 4e-17 |
| C2_w2_s100 | t_target_25 | 0.1552 | 0.6843 | 1.00 | 1.1e-17 |
| C2_w2_s100 | t_target_20 | 0.1719 | 0.8175 | 1.00 | 1.1e-17 |
| C2_w2_s100 | t_target_15 | 0.1912 | 1.222 | 1.00 | 7.1e-18 |
| C2_w2_s100 | t_target_10 | 0.2586 | 1.885 | 1.00 | 7.1e-18 |

### 4.4 Đối chiếu với paper

- Paper (Hình 8): thời gian của RRT\* tăng theo độ rộng bản đồ, còn của Informed RRT\* gần như không phụ thuộc độ rộng. Ở đây: `C2_w1_s100`: trung vị RRT\* 0.259 s, Informed 0.145 s, tỷ số 1.8; `C2_w6_s100`: trung vị RRT\* ∞ s, Informed 0.284 s, tỷ số ∞ (RRT\* chưa đạt ở trung vị).
- Paper (Hình 10) thay đổi độ cao khe của bức tường. Ở đây (C1), từ khe 5 % tới khe 2 %: RRT* 1.103 s → 1.202 s; Informed RRT* 0.386 s → 0.471 s.
- Khác biệt với paper: mã Python (paper: C++), 50 thay vì 100 lần chạy, trần 15 000 mẫu, đo trên máy ảo 2 vCPU với 2 lần chạy song song; so sánh nên đọc theo xu hướng và theo số mẫu, không theo giá trị tuyệt đối của thời gian.

## 5. Kiểm tra tính hợp lệ của mọi lần chạy

Nguồn: `tables/main_runs.csv`, `tables/paper_runs.csv` (một dòng mỗi lần chạy).

- Tổng 2100 lần chạy; vi phạm bất biến `check_result`: 0; đường đi không qua được bộ kiểm tra mới (`path_valid = 0`): 0; quá hạn cứng (`timeout`): 0; lỗi ngoại lệ: 0.
- Lần chạy có cost < c\* trên bản đồ 2-D: 33 (nhỏ nhất cost/c\* = 0.99736). Đây không phải lỗi: bộ kiểm tra rời rạc cho phép cắt góc hộp sâu tối đa δ/2 (`reports/core_env/theory.md`, Mệnh đề 8), còn c\* tính cho hộp chính xác.

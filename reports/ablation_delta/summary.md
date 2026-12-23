# Ablation A4 — độ nhạy theo δ và ngân sách — 2026-12-22, commit 8b8597f (+ thay đổi chưa commit)

> Mọi con số ở mục 0, 3 được sinh bởi `scripts/ablation_delta.py` từ `reports/ablation_delta/tables/*.csv` (do `scripts/ablation_delta.py` tạo ra). Mục 1–2 viết tay ở `reports/ablation_delta/theory.md`.

## 0. Cấu hình

RRT\* của nhóm, 5000 mẫu, 30 lần chạy cặp mỗi (instance, δ) (cùng seed `run_seed(instance, k)` cho mọi δ); cost đọc tại 500, 1000, 2000, 5000 mẫu từ trace. η = 5 ở 2-D, 10 ở C3. δ lớn nhất bằng bề dày vật cản mỏng nhất của lớp (Hệ quả 2(i) của `reports/core_env/theory.md`).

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

## 3. Kết quả

Nguồn: `tables/summary.csv`, `tables/tests.csv`; hình `figures/figA4_delta.pdf`.

| instance | δ | thành công | check trung vị [IQR] | cost/ref @500 | cost/ref @1000 | cost/ref @2000 | cost/ref @5000 | CI 95% @5000 | đường cắt hộp | độ sâu max / δ | thời gian [s] |
|---|---|---|---|---|---|---|---|---|---|---|---|
| C1_gap0.03_s100 | 0.25 | 29/30 | 169903 [157536, 174961] | ∞ | 1.3231 | 1.0815 | 1.0190 | [1.0153, 1.0230] | 6 | 0.119 | 1.13 |
| C1_gap0.03_s100 | 0.5 (mặc định) | 30/30 | 88585 [82710, 91244] | ∞ | 1.3104 | 1.0806 | 1.0176 | [1.0144, 1.0226] | 11 | 0.196 | 1.38 |
| C1_gap0.03_s100 | 1 | 30/30 | 48239 [45780, 49286] | ∞ | 1.2590 | 1.0762 | 1.0152 | [1.0136, 1.0207] | 18 | 0.231 | 1.19 |
| C1_gap0.03_s100 | 2 | 30/30 | 28740 [27059, 29290] | ∞ | 1.2590 | 1.0712 | 1.0145 | [1.0118, 1.0178] | 27 | 0.287 | 1.12 |
| C1_gap0.03_s100 | 4 | 30/30 | 19156 [18554, 19360] | 1.4621 | 1.2388 | 1.0680 | 1.0092 | [1.0056, 1.0153] | 28 | 0.302 | 1.15 |
| C2_w4_s100 | 0.25 | 30/30 | 174390 [172484, 175851] | ∞ | 1.9698 | 1.4472 | 1.0780 | [1.0634, 1.1079] | 4 | 0.259 | 1.17 |
| C2_w4_s100 | 0.5 (mặc định) | 30/30 | 90518 [89531, 91202] | ∞ | 1.9698 | 1.4472 | 1.0780 | [1.0628, 1.1032] | 7 | 0.179 | 1.12 |
| C2_w4_s100 | 1 | 30/30 | 48422 [47959, 48767] | ∞ | 1.9698 | 1.4472 | 1.0780 | [1.0590, 1.1032] | 8 | 0.202 | 1.33 |
| C2_w4_s100 | 2 | 30/30 | 28276 [27971, 28517] | 2.7963 | 1.6485 | 1.3541 | 1.0682 | [1.0557, 1.0883] | 16 | 0.175 | 1.02 |
| C2_w4_s100 | 4 | 30/30 | 18227 [18093, 18385] | 2.2916 | 1.6290 | 1.3460 | 1.0639 | [1.0527, 1.0861] | 20 | 0.275 | 1.04 |
| C3_d3_s100 | 0.5 | 30/30 | 151448 [150141, 155222] | ∞ | 1.6233 | 1.4677 | 1.2461 | [1.2207, 1.2736] | 7 | 0.227 | 1.17 |
| C3_d3_s100 | 1 (mặc định) | 30/30 | 78762 [77766, 80698] | ∞ | 1.6283 | 1.4520 | 1.2430 | [1.2174, 1.2681] | 13 | 0.253 | 1.16 |
| C3_d3_s100 | 2 | 30/30 | 42566 [41687, 43306] | ∞ | 1.6348 | 1.4701 | 1.2242 | [1.1975, 1.2681] | 20 | 0.192 | 1.21 |
| C3_d3_s100 | 4 | 30/30 | 25078 [24629, 25347] | 2.0264 | 1.5510 | 1.4138 | 1.2264 | [1.2049, 1.2693] | 28 | 0.230 | 1.26 |
| C3_d3_s100 | 8 | 30/30 | 16006 [15708, 16176] | ∞ | 1.5425 | 1.4001 | 1.1797 | [1.1542, 1.2097] | 30 | 0.198 | 1.00 |

Kiểm định (Mann–Whitney hai phía, Holm trên toàn bảng):

| instance | δ | so với δ | đại lượng | A = P(δ < δ mặc định) | p Holm |
|---|---|---|---|---|---|
| C1_gap0.03_s100 | 0.25 | 0.5 | n_state_checks | 0.00 | 7.2e-10 |
| C1_gap0.03_s100 | 0.25 | 0.5 | ratio_5000 | 0.45 | 1 |
| C1_gap0.03_s100 | 1 | 0.5 | n_state_checks | 1.00 | 7.2e-10 |
| C1_gap0.03_s100 | 1 | 0.5 | ratio_5000 | 0.57 | 1 |
| C1_gap0.03_s100 | 2 | 0.5 | n_state_checks | 1.00 | 7.2e-10 |
| C1_gap0.03_s100 | 2 | 0.5 | ratio_5000 | 0.66 | 0.3 |
| C1_gap0.03_s100 | 4 | 0.5 | n_state_checks | 1.00 | 7.2e-10 |
| C1_gap0.03_s100 | 4 | 0.5 | ratio_5000 | 0.79 | 0.0014 |
| C2_w4_s100 | 0.25 | 0.5 | n_state_checks | 0.00 | 7.2e-10 |
| C2_w4_s100 | 0.25 | 0.5 | ratio_5000 | 0.48 | 1 |
| C2_w4_s100 | 1 | 0.5 | n_state_checks | 1.00 | 7.2e-10 |
| C2_w4_s100 | 1 | 0.5 | ratio_5000 | 0.51 | 1 |
| C2_w4_s100 | 2 | 0.5 | n_state_checks | 1.00 | 7.2e-10 |
| C2_w4_s100 | 2 | 0.5 | ratio_5000 | 0.56 | 1 |
| C2_w4_s100 | 4 | 0.5 | n_state_checks | 1.00 | 7.2e-10 |
| C2_w4_s100 | 4 | 0.5 | ratio_5000 | 0.62 | 1 |
| C3_d3_s100 | 0.5 | 1 | n_state_checks | 0.00 | 7.2e-10 |
| C3_d3_s100 | 0.5 | 1 | ratio_5000 | 0.47 | 1 |
| C3_d3_s100 | 2 | 1 | n_state_checks | 1.00 | 7.2e-10 |
| C3_d3_s100 | 2 | 1 | ratio_5000 | 0.57 | 1 |
| C3_d3_s100 | 4 | 1 | n_state_checks | 1.00 | 7.2e-10 |
| C3_d3_s100 | 4 | 1 | ratio_5000 | 0.57 | 1 |
| C3_d3_s100 | 8 | 1 | n_state_checks | 1.00 | 7.2e-10 |
| C3_d3_s100 | 8 | 1 | ratio_5000 | 0.80 | 0.00067 |

- Hệ số góc log–log của số check theo δ (khớp bình phương tối thiểu trên trung vị): `C1_gap0.03_s100`: -0.79; `C2_w4_s100`: -0.82; `C3_d3_s100`: -0.81. Mỗi phép kiểm tra cạnh dài L tốn ⌈L/δ⌉ check, nên hệ số gần −1 khi phần lớn check nằm trong kiểm tra cạnh.
- Độ sâu lớn nhất của đường đi trong một hộp, chia cho δ, trên mọi lần chạy: 0.302 (Mệnh đề 8 cho cận 0,5).

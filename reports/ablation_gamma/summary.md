# Ablation A2 — bán kính nối của RRT\* — 2026-12-25, commit 0504a15

> Mọi con số ở mục 0, 3 được sinh bởi `scripts/ablation_gamma.py` từ `reports/ablation_gamma/tables/*.csv` (do `scripts/ablation_gamma.py` tạo ra). Mục 1–2 viết tay ở `reports/ablation_gamma/theory.md`.

## 0. Cấu hình

Nguồn: hằng số của `scripts/ablation_gamma.py`, `tables/free_volume.csv`. RRT\* của nhóm, 5000 mẫu, 30 lần chạy cặp mỗi cấu hình (seed `run_seed(instance, k)`); η = 0,2·‖hi − lo‖ (mặc định của OMPL) để giới hạn η ít khi chặn bán kính.

| instance | μ(X_free) ước lượng | sai số chuẩn | λ(X) | γ* (μ ước lượng) | γ* (λ(X)) |
|---|---|---|---|---|---|
| C2_w4_s100 | 25321.2 | 5.94 | 25600 | 155.50 | 156.35 |
| C3_d3_s100 | 748785 | 970 | 1e+06 | 78.12 | 86.03 |

## 1. Bán kính nối và tính tối ưu tiệm cận

RRT\* nối x_new với các đỉnh trong quả cầu bán kính r_n = min(γ (log n / n)^e, η). Karaman và Frazzoli (IJRR 2011, Định lý 38) chứng minh RRT\* tiệm cận tối ưu khi e = 1/d và

  γ > γ\* = (2 (1 + 1/d))^{1/d} (μ(X_free) / ζ_d)^{1/d},

với ζ_d là thể tích quả cầu đơn vị (`gamma_threshold` trong `src/sbp/planners/rrt_star.py`, kiểm bằng giá trị tính tay trong `tests/test_rrt_star.py`). Ý tưởng: số đỉnh kỳ vọng trong quả cầu là (γ^d ζ_d / μ(X_free))·log n; khi hằng số này đủ lớn, đồ thị hình học ngẫu nhiên trên các đỉnh liên thông với xác suất tiến về 1 ở mọi thang nhỏ dần, nên mọi đường gần tối ưu có thể được xấp xỉ bằng một chuỗi đỉnh trong các quả cầu liên tiếp. Solovey và cộng sự (ICRA 2020) chỉ ra một lỗ hổng trong chứng minh gốc và đề xuất tăng bán kính từ γ (log n / n)^{1/d} lên γ' (log n / n)^{1/(d+1)}; nhóm giữ ngưỡng của Định lý 38 làm mặc định vì đó là ngưỡng mà OMPL và paper của chủ đề dùng, và đưa số mũ 1/(d+1) vào ablation.

**Dự đoán cho các cấu hình của ablation**
- γ < γ\* (0,25γ\*, 0,5γ\*): không còn bảo đảm tối ưu tiệm cận. Quả cầu chứa ít láng giềng (hằng số trước log n nhỏ đi theo hệ số γ^d), choose-parent và rewire ít tác dụng, cost hội tụ chậm hơn; ít kiểm tra cạnh hơn nên mỗi vòng rẻ hơn.
- γ > γ\* (2γ\*, 4γ\*): vẫn tối ưu tiệm cận; nhiều láng giềng hơn theo hệ số γ^d, nên mỗi vòng đắt hơn (nhiều kiểm tra cạnh hơn) nhưng mỗi mẫu cải thiện cost nhiều hơn. Khi r_n chạm trần η, tăng γ không còn tác dụng.
- e = 1/(2d) (bán kính co chậm): số láng giềng tăng như n^{1/2}(log n)^{1/2} thay vì log n: tốn hơn nhiều mỗi vòng.
- e = 1/(d+1) (bán kính của Solovey và cộng sự): số láng giềng tăng như n^{1/(d+1)}(log n)^{d/(d+1)}, chậm hơn 1/(2d) nhưng nhanh hơn log n.
- e = 2/d (bán kính co nhanh): số láng giềng tiến về 0; về lâu dài thuật toán gần như RRT.
- k-nearest (k = ⌈k_RRT log n⌉, k_RRT = 1,1·e·(1 + 1/d)): phiên bản k láng giềng của Karaman và Frazzoli, cũng tối ưu tiệm cận, không phụ thuộc μ(X_free).
- RRT (không choose-parent, không rewire): Karaman và Frazzoli chứng minh cost của RRT hội tụ hầu chắc chắn về một giá trị không tối ưu; đây là đường đối chứng cho thấy tác dụng của hai bước này.

## 2. Thiết kế

- Hai instance báo cáo: `C2_w4_s100` (d = 2) và `C3_d3_s100` (d = 3). γ\* tính bằng μ(X_free) ước lượng Monte Carlo (2·10⁵ điểm, seed cố định, sai số chuẩn ghi trong bảng), không phải λ(X) như mặc định của planner, để hệ số γ/γ\* đúng nghĩa của Định lý 38.
- η = 0,2·‖hi − lo‖ (mặc định của OMPL) thay vì η = 5 hay 10 của thí nghiệm chính: với η nhỏ, r_n bị chặn ở η suốt 5 000 mẫu đầu trên C2 và γ không còn tác dụng.
- 30 lần chạy cặp mỗi cấu hình, 5 000 mẫu; cost đọc tại 250, 500, 1 000, 2 000, 5 000 mẫu. Mỗi cấu hình so với mặc định (γ = 1,1γ\*, e = 1/d, theo bán kính, có rewire) bằng Mann–Whitney hai phía trên cost cuối, số check và thời gian, hiệu chỉnh Holm trên toàn bảng.
- Kiểm định trên thời gian chỉ để tham khảo. 30 lần chạy của một cấu hình nằm liền nhau trong hàng đợi, nên thay đổi tải của máy lẫn vào khác biệt giữa các cấu hình, và p nhỏ chưa đủ để kết luận. Bằng chứng: khi chạy lại (25/12/2026, i7-8700, 6 lần chạy song song; máy của lần chạy đã commit không được ghi), cost và số check trùng ở cả 660 lần chạy, nhưng hai so sánh thời gian đổi chiều dù p Holm < 0,05 ở cả hai lần đo (γ = 1,0γ\* và k-nearest, đều trên `C2_w4_s100`). Kết luận của ablation này vì vậy chỉ dựa trên cost và số check.

## 3. Kết quả

Nguồn: `tables/summary.csv`, `tables/tests.csv`; hình `figures/figA2_gamma.pdf`.

| instance | cấu hình | thành công | γ | r cuối | \|X_near\|/vòng | cost/ref @250 | cost/ref @500 | cost/ref @1000 | cost/ref @2000 | cost/ref @5000 | CI 95% @5000 | check | thời gian [s] |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| C2_w4_s100 | γ = 0.25γ* | 30/30 | 38.9 | 1.61 | 1.6 | ∞ | 3.3606 | 2.8284 | 2.7922 | 2.7910 | [1.9722, 3.1317] | 31550 | 0.64 |
| C2_w4_s100 | γ = 0.5γ* | 30/30 | 77.7 | 3.22 | 5.4 | ∞ | 1.6435 | 1.3930 | 1.2558 | 1.1569 | [1.1180, 1.1941] | 73672 | 0.91 |
| C2_w4_s100 | γ = 1.0γ* | 30/30 | 155.5 | 6.45 | 21.0 | ∞ | 1.1752 | 1.0910 | 1.0545 | 1.0308 | [1.0271, 1.0364] | 137524 | 1.20 |
| C2_w4_s100 | γ = 1.1γ* | 30/30 | 171.0 | 7.09 | 25.2 | ∞ | 1.1729 | 1.0910 | 1.0454 | 1.0293 | [1.0224, 1.0317] | 149202 | 1.03 |
| C2_w4_s100 | γ = 2γ* | 30/30 | 311.0 | 12.90 | 78.3 | ∞ | 1.1544 | 1.0813 | 1.0353 | 1.0190 | [1.0146, 1.0233] | 257164 | 1.31 |
| C2_w4_s100 | γ = 4γ* | 30/30 | 622.0 | 25.80 | 261.8 | ∞ | 1.1544 | 1.0813 | 1.0353 | 1.0190 | [1.0146, 1.0229] | 503376 | 1.91 |
| C2_w4_s100 | e = 1/(2d) | 30/30 | 171.0 | 34.84 | 359.1 | ∞ | 1.1544 | 1.0813 | 1.0353 | 1.0190 | [1.0146, 1.0229] | 615754 | 2.69 |
| C2_w4_s100 | e = 1/(d+1) | 30/30 | 171.0 | 20.50 | 153.0 | ∞ | 1.1544 | 1.0813 | 1.0353 | 1.0190 | [1.0146, 1.0229] | 375033 | 2.04 |
| C2_w4_s100 | e = 2/d | 30/30 | 171.0 | 0.29 | 1.0 | ∞ | 3.4349 | 2.3634 | 2.2119 | 2.2119 | [1.8282, 3.0923] | 25960 | 0.80 |
| C2_w4_s100 | k-nearest | 30/30 | 171.0 | – | 33.8 | ∞ | 1.1707 | 1.0900 | 1.0402 | 1.0209 | [1.0162, 1.0268] | 165937 | 1.60 |
| C2_w4_s100 | RRT (no rewire) | 30/30 | 171.0 | 7.09 | 0.0 | ∞ | 3.4349 | 2.8335 | 2.7922 | 2.7922 | [2.1997, 3.1317] | 25248 | 0.57 |
| C3_d3_s100 | γ = 0.25γ* | 30/30 | 19.5 | 2.56 | 0.8 | 2.0602 | 1.8816 | 1.7691 | 1.7387 | 1.7387 | [1.6519, 1.8636] | 26674 | 0.85 |
| C3_d3_s100 | γ = 0.5γ* | 30/30 | 39.1 | 5.12 | 1.6 | 2.0581 | 1.8348 | 1.7172 | 1.6452 | 1.5850 | [1.5338, 1.7160] | 38283 | 0.80 |
| C3_d3_s100 | γ = 1.0γ* | 30/30 | 78.1 | 10.25 | 10.0 | 1.5139 | 1.3650 | 1.2773 | 1.2254 | 1.1764 | [1.1467, 1.1965] | 88290 | 1.24 |
| C3_d3_s100 | γ = 1.1γ* | 30/30 | 85.9 | 11.27 | 12.8 | 1.4792 | 1.3323 | 1.2599 | 1.2007 | 1.1423 | [1.1360, 1.1614] | 96178 | 1.11 |
| C3_d3_s100 | γ = 2γ* | 30/30 | 156.2 | 20.50 | 56.8 | 1.4181 | 1.2690 | 1.1612 | 1.0989 | 1.0731 | [1.0685, 1.0770] | 191426 | 1.64 |
| C3_d3_s100 | γ = 4γ* | 30/30 | 312.5 | 34.64 | 135.7 | 1.4181 | 1.2690 | 1.1612 | 1.0905 | 1.0607 | [1.0526, 1.0638] | 356112 | 2.77 |
| C3_d3_s100 | e = 1/(2d) | 30/30 | 85.9 | 31.13 | 120.6 | 1.4181 | 1.2690 | 1.1612 | 1.0905 | 1.0614 | [1.0549, 1.0638] | 322256 | 2.70 |
| C3_d3_s100 | e = 1/(d+1) | 30/30 | 85.9 | 18.73 | 41.2 | 1.4181 | 1.2698 | 1.1746 | 1.1222 | 1.0816 | [1.0752, 1.0873] | 159647 | 1.38 |
| C3_d3_s100 | e = 2/d | 30/30 | 85.9 | 1.48 | 0.7 | 2.0581 | 1.8161 | 1.7214 | 1.7052 | 1.7052 | [1.6059, 1.7972] | 26846 | 0.65 |
| C3_d3_s100 | k-nearest | 30/30 | 85.9 | – | 21.2 | 1.3370 | 1.2509 | 1.1918 | 1.1522 | 1.1071 | [1.1013, 1.1143] | 117016 | 1.49 |
| C3_d3_s100 | RRT (no rewire) | 30/30 | 85.9 | 11.27 | 0.0 | 2.0602 | 1.8816 | 1.7706 | 1.7387 | 1.7387 | [1.6519, 1.8636] | 26461 | 0.50 |

Kiểm định so với γ = 1.1γ* (Mann–Whitney hai phía, Holm trên toàn bảng):

| instance | cấu hình | đại lượng | A = P(cấu hình < γ = 1.1γ*) | p Holm |
|---|---|---|---|---|
| C2_w4_s100 | γ = 0.25γ* | ratio_5000 | 0.00 | 1.8e-09 |
| C2_w4_s100 | γ = 0.25γ* | n_state_checks | 1.00 | 1.8e-09 |
| C2_w4_s100 | γ = 0.25γ* | time_s | 0.97 | 6.6e-09 |
| C2_w4_s100 | γ = 0.5γ* | ratio_5000 | 0.00 | 1.8e-09 |
| C2_w4_s100 | γ = 0.5γ* | n_state_checks | 1.00 | 1.8e-09 |
| C2_w4_s100 | γ = 0.5γ* | time_s | 0.71 | 0.023 |
| C2_w4_s100 | γ = 1.0γ* | ratio_5000 | 0.40 | 0.36 |
| C2_w4_s100 | γ = 1.0γ* | n_state_checks | 0.97 | 6.9e-09 |
| C2_w4_s100 | γ = 1.0γ* | time_s | 0.19 | 0.00042 |
| C2_w4_s100 | γ = 2γ* | ratio_5000 | 0.77 | 0.0021 |
| C2_w4_s100 | γ = 2γ* | n_state_checks | 0.00 | 1.8e-09 |
| C2_w4_s100 | γ = 2γ* | time_s | 0.05 | 5.1e-08 |
| C2_w4_s100 | γ = 4γ* | ratio_5000 | 0.78 | 0.0019 |
| C2_w4_s100 | γ = 4γ* | n_state_checks | 0.00 | 1.8e-09 |
| C2_w4_s100 | γ = 4γ* | time_s | 0.00 | 1.8e-09 |
| C2_w4_s100 | e = 1/(2d) | ratio_5000 | 0.78 | 0.0019 |
| C2_w4_s100 | e = 1/(2d) | n_state_checks | 0.00 | 1.8e-09 |
| C2_w4_s100 | e = 1/(2d) | time_s | 0.00 | 1.8e-09 |
| C2_w4_s100 | e = 1/(d+1) | ratio_5000 | 0.78 | 0.0019 |
| C2_w4_s100 | e = 1/(d+1) | n_state_checks | 0.00 | 1.8e-09 |
| C2_w4_s100 | e = 1/(d+1) | time_s | 0.00 | 1.8e-09 |
| C2_w4_s100 | e = 2/d | ratio_5000 | 0.00 | 1.8e-09 |
| C2_w4_s100 | e = 2/d | n_state_checks | 1.00 | 1.8e-09 |
| C2_w4_s100 | e = 2/d | time_s | 1.00 | 1.8e-09 |
| C2_w4_s100 | k-nearest | ratio_5000 | 0.71 | 0.023 |
| C2_w4_s100 | k-nearest | n_state_checks | 0.01 | 1.8e-09 |
| C2_w4_s100 | k-nearest | time_s | 0.09 | 5.1e-07 |
| C2_w4_s100 | RRT (no rewire) | ratio_5000 | 0.00 | 1.8e-09 |
| C2_w4_s100 | RRT (no rewire) | n_state_checks | 1.00 | 1.8e-09 |
| C2_w4_s100 | RRT (no rewire) | time_s | 1.00 | 1.8e-09 |
| C3_d3_s100 | γ = 0.25γ* | ratio_5000 | 0.00 | 1.8e-09 |
| C3_d3_s100 | γ = 0.25γ* | n_state_checks | 1.00 | 1.8e-09 |
| C3_d3_s100 | γ = 0.25γ* | time_s | 1.00 | 1.8e-09 |
| C3_d3_s100 | γ = 0.5γ* | ratio_5000 | 0.00 | 1.8e-09 |
| C3_d3_s100 | γ = 0.5γ* | n_state_checks | 1.00 | 1.8e-09 |
| C3_d3_s100 | γ = 0.5γ* | time_s | 0.96 | 1.8e-08 |
| C3_d3_s100 | γ = 1.0γ* | ratio_5000 | 0.29 | 0.023 |
| C3_d3_s100 | γ = 1.0γ* | n_state_checks | 1.00 | 1.8e-09 |
| C3_d3_s100 | γ = 1.0γ* | time_s | 0.46 | 0.63 |
| C3_d3_s100 | γ = 2γ* | ratio_5000 | 0.99 | 1.8e-09 |
| C3_d3_s100 | γ = 2γ* | n_state_checks | 0.00 | 1.8e-09 |
| C3_d3_s100 | γ = 2γ* | time_s | 0.05 | 5.1e-08 |
| C3_d3_s100 | γ = 4γ* | ratio_5000 | 1.00 | 1.8e-09 |
| C3_d3_s100 | γ = 4γ* | n_state_checks | 0.00 | 1.8e-09 |
| C3_d3_s100 | γ = 4γ* | time_s | 0.00 | 1.8e-09 |
| C3_d3_s100 | e = 1/(2d) | ratio_5000 | 1.00 | 1.8e-09 |
| C3_d3_s100 | e = 1/(2d) | n_state_checks | 0.00 | 1.8e-09 |
| C3_d3_s100 | e = 1/(2d) | time_s | 0.00 | 1.8e-09 |
| C3_d3_s100 | e = 1/(d+1) | ratio_5000 | 0.98 | 4.7e-09 |
| C3_d3_s100 | e = 1/(d+1) | n_state_checks | 0.00 | 1.8e-09 |
| C3_d3_s100 | e = 1/(d+1) | time_s | 0.22 | 0.0017 |
| C3_d3_s100 | e = 2/d | ratio_5000 | 0.00 | 1.8e-09 |
| C3_d3_s100 | e = 2/d | n_state_checks | 1.00 | 1.8e-09 |
| C3_d3_s100 | e = 2/d | time_s | 1.00 | 1.8e-09 |
| C3_d3_s100 | k-nearest | ratio_5000 | 0.83 | 0.00017 |
| C3_d3_s100 | k-nearest | n_state_checks | 0.00 | 1.8e-09 |
| C3_d3_s100 | k-nearest | time_s | 0.13 | 1.6e-05 |
| C3_d3_s100 | RRT (no rewire) | ratio_5000 | 0.00 | 1.8e-09 |
| C3_d3_s100 | RRT (no rewire) | n_state_checks | 1.00 | 1.8e-09 |
| C3_d3_s100 | RRT (no rewire) | time_s | 1.00 | 1.8e-09 |

- Cấu hình có cost cuối khác γ = 1.1γ* có ý nghĩa (p Holm < 0,05): γ = 0.25γ* (C2_w4_s100, A = 0.00); γ = 0.5γ* (C2_w4_s100, A = 0.00); γ = 2γ* (C2_w4_s100, A = 0.77); γ = 4γ* (C2_w4_s100, A = 0.78); e = 1/(2d) (C2_w4_s100, A = 0.78); e = 1/(d+1) (C2_w4_s100, A = 0.78); e = 2/d (C2_w4_s100, A = 0.00); k-nearest (C2_w4_s100, A = 0.71); RRT (no rewire) (C2_w4_s100, A = 0.00); γ = 0.25γ* (C3_d3_s100, A = 0.00); γ = 0.5γ* (C3_d3_s100, A = 0.00); γ = 1.0γ* (C3_d3_s100, A = 0.29); γ = 2γ* (C3_d3_s100, A = 0.99); γ = 4γ* (C3_d3_s100, A = 1.00); e = 1/(2d) (C3_d3_s100, A = 1.00); e = 1/(d+1) (C3_d3_s100, A = 0.98); e = 2/d (C3_d3_s100, A = 0.00); k-nearest (C3_d3_s100, A = 0.83); RRT (no rewire) (C3_d3_s100, A = 0.00). A < 0,5 nghĩa là cấu hình đó cho cost lớn hơn mặc định.

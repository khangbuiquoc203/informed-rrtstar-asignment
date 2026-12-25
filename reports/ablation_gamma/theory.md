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

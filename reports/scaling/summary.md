# Độ phức tạp thực nghiệm của RRT\* (log–log) — 2026-12-22, commit 724de00 (+ thay đổi chưa commit)

> Mọi con số ở mục 0, 3 được sinh bởi `scripts/scaling.py` từ `reports/scaling/tables/*.csv` (do `scripts/scaling.py` tạo ra). Mục 1–2 viết tay ở `reports/scaling/theory.md`.

## 0. Cấu hình

Nguồn: hằng số của `scripts/scaling.py`, `tables/machine.csv`. Mỗi seed một lần chạy 2^16 mẫu, đọc số liệu khi n đạt 2^10, 2^11, …, 2^16; seed `run_seed(instance, k)`. Máy: Intel(R) Xeon(R) Processor @ 2.10GHz, 2 CPU, Python 3.13.18, numpy 2.5.3; các lần chạy song song 2 tiến trình.

## 1. Độ phức tạp của một vòng lặp RRT\*

Ký hiệu n = số đỉnh hiện tại, d = số chiều (cố định), m = số hộp vật cản, δ = bước kiểm tra chuyển động, η = tầm lái, r_n = min(γ (log n / n)^{1/d}, η) và X_near = các đỉnh trong quả cầu bán kính r_n quanh x_new. Mã: `src/sbp/planners/rrt_star.py`, `src/sbp/planners/tree.py`, `src/sbp/ds/kdtree.py`.

| Bước | Chi phí | Ghi chú |
|---|---|---|
| Lấy mẫu, lái | O(d) | |
| Nearest | O(log n) kỳ vọng, O(n) xấu nhất | kd-tree chèn theo thứ tự ngẫu nhiên (`reports/kdtree/theory.md`, Mệnh đề 3) |
| Kiểm tra cạnh x_nearest → x_new | O((η/δ)·m·d) | k = ⌈L/δ⌉ ≤ ⌈η/δ⌉ điểm, mỗi điểm so với m hộp |
| Near (bán kính) | O(log n + \|X_near\|) kỳ vọng | |
| Choose-parent | O(\|X_near\| log \|X_near\|) + tối đa \|X_near\| kiểm tra cạnh | sắp xếp ứng viên, dừng ở ứng viên hợp lệ đầu tiên |
| Rewire | tối đa \|X_near\| kiểm tra cạnh + cập nhật cây con | `set_parent` cập nhật cost của cả cây con của đỉnh được nối lại |
| Nối đích | O((r_goal/δ)·m·d) khi x_new trong bán kính đích | |

**Số láng giềng.** Nếu quả cầu bán kính r nằm trọn trong X_free và các đỉnh xấp xỉ phân bố đều trên X_free, số đỉnh kỳ vọng trong quả cầu là n·ζ_d r^d / μ(X_free). Có hai chế độ:

- **r_n < η** (n lớn): thay r_n = γ (log n / n)^{1/d} được E\|X_near\| = (γ^d ζ_d / μ(X_free))·log n = O(log n). Với γ = 1,1·γ\* theo Định lý 38, hằng số này là 1,1^d·2(1 + 1/d) ≈ 3,6 ở d = 2.
- **r_n = η** (n nhỏ, trước ngưỡng n\* với γ (log n\*/n\*)^{1/d} = η): E\|X_near\| = n·ζ_d η^d / μ(X_free), tăng **tuyến tính** theo n. Ngưỡng n\* lớn khi η nhỏ so với γ: với η = 5 trên C1 thì n\* ≈ 4·10³, với η = 10 trên C3 d = 3 thì n\* ≈ 7·10³, còn ở d = 4 thì n\* ≈ 8·10⁴, vượt cả khoảng đo.

**Tổng chi phí n vòng lặp.**
- Chế độ r_n < η: O(n log n) cho láng giềng và sắp xếp, O(n log n · (η/δ)·m·d) cho kiểm tra va chạm trong trường hợp xấu (mọi láng giềng đều phải kiểm tra), cộng tổng kích thước các cây con được cập nhật khi rewire. Trên thực tế choose-parent dừng sớm và rewire chỉ kiểm tra những láng giềng mà đường qua x_new rẻ hơn, nên số check mỗi vòng gần như không đổi (đo được ở mục 3).
- Chế độ r_n = η: chi phí mỗi vòng tỷ lệ với n, tổng O(n²) với hằng số nhỏ ζ_d η^d / μ(X_free).
- Với quét brute force thay kd-tree, mỗi truy vấn tốn O(n·d), tổng O(n²·d) bất kể chế độ.
- Cập nhật cây con: xấu nhất O(n) mỗi lần rewire (nối lại một đỉnh gần gốc), nên cận trên lý thuyết là O(n²). Bộ đếm `n_subtree_updates` đo tổng thực tế.

**Bộ nhớ.** O(n·d): bốn mảng song song của cây (điểm, cha, cạnh, cost) tăng gấp đôi khi đầy, danh sách con, và kd-tree (mỗi điểm thuộc đúng một lá, số nút trong O(n / leaf_size)).

## 2. Cách đo

Mỗi seed chạy một lần 2^16 mẫu; hook `on_iteration` ghi thời gian, bộ đếm check, số đỉnh, tổng \|X_near\| và tổng số đỉnh được cập nhật cost khi số mẫu chạm 2^10, …, 2^16. Hệ số mũ là độ dốc của đường thẳng bình phương tối thiểu qua (log n, log trung vị) với n ≥ 2^12. Mũ 1 nghĩa là chi phí mỗi vòng không đổi; n log n cho mũ cục bộ 1 + 1/ln n ≈ 1,1 trên khoảng này; mũ 2 nghĩa là chi phí mỗi vòng tỷ lệ với n. Phân bổ thời gian lấy từ cProfile trên một lần chạy 2^14 mẫu: thời gian của các lời gọi đi vào `env/collision.py`, `ds/kdtree.py`, `planners/tree.py` từ bên ngoài các module đó (cách đếm giống `scripts/profile_collision.py`).

## 3. Kết quả

Nguồn: `tables/scaling.csv`, `tables/fit.csv`, `tables/profile.csv`; hình `figures/fig4_scaling.pdf`.

### 3.1 Hệ số mũ (khớp log–log trên trung vị, n ≥ 2^12)

| cấu hình | n | số seed | mũ thời gian | mũ số check | mũ tổng \|X_near\| | mũ cập nhật cây con | \|X_near\|/vòng ở n max | log n max | µs/mẫu ở n max |
|---|---|---|---|---|---|---|---|---|---|
| C1 d=2 kd-tree | 4096–65536 | 5 | 0.983 | 0.695 | 1.350 | 0.893 | 34.6 | 11.1 | 298 |
| C3 d=3 kd-tree | 4096–65536 | 5 | 1.115 | 0.913 | 1.618 | 0.936 | 26.9 | 11.1 | 335 |
| C3 d=4 kd-tree | 4096–65536 | 5 | 1.340 | 1.300 | 1.819 | 2.090 | 10.0 | 11.1 | 428 |
| C1 d=2 brute force | 4096–65536 | 5 | 1.276 | 0.695 | 1.350 | 0.893 | 34.6 | 11.1 | 514 |

- `C1 d=2 kd-tree`: mũ thời gian 0.98, mũ tổng |X_near| 1.35; γ = 107.5, η = 5, cả khoảng đo nằm trong chế độ r_n < η.
- `C3 d=3 kd-tree`: mũ thời gian 1.11, mũ tổng |X_near| 1.62; γ = 94.6, η = 10, chế độ r_n = η kết thúc ở n* ≈ 7609.
- `C3 d=4 kd-tree`: mũ thời gian 1.34, mũ tổng |X_near| 1.82; γ = 92.8, η = 10, cả khoảng đo nằm trong chế độ r_n = η.
- `C1 d=2 brute force`: mũ thời gian 1.28, mũ tổng |X_near| 1.35; γ = 107.5, η = 5, cả khoảng đo nằm trong chế độ r_n < η.
- Mũ 1 ứng với chi phí mỗi vòng không đổi; O(n log n) cho mũ cục bộ khoảng 1,1 trên khoảng n này; mũ 2 ứng với chi phí mỗi vòng tỷ lệ với n (số láng giềng tăng tuyến tính khi bán kính bị chặn ở η, hoặc truy vấn brute force O(n)).

### 3.2 Phân bổ thời gian (cProfile, 16384 mẫu)

| cấu hình | n | thời gian có profiler [s] | kiểm tra va chạm | láng giềng (kd-tree) | cây | phần còn lại |
|---|---|---|---|---|---|---|
| C1 d=2 kd-tree | 16384 | 7.15 | 39.6 % | 35.3 % | 7.1 % | 18.0 % |
| C3 d=3 kd-tree | 16384 | 7.772 | 40.5 % | 39.0 % | 5.5 % | 15.0 % |
| C3 d=4 kd-tree | 16384 | 6.395 | 32.6 % | 47.3 % | 4.8 % | 15.3 % |

- Profiler làm chậm các lời gọi Python ngắn, nên tỷ lệ chỉ mang tính chỉ dẫn; "phần còn lại" gồm vòng lặp chính, choose-parent, rewire và numpy gọi trực tiếp trong `rrt_star.py`.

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

## 1. Câu hỏi và giả thuyết

Ablation A3 hỏi: cách lấy mẫu trong tập informed ảnh hưởng thế nào tới Informed RRT\*, khi mọi thứ khác giữ nguyên (cùng instance, cùng seed, cùng `eta`, cùng số mẫu)?

Bốn mode của `InformedSampler`:

| mode | mẫu sau lời giải đầu | số lần rút kỳ vọng cho một mẫu |
|---|---|---|
| `uniform` | đều trên bản đồ X, tức RRT\* thường | 1 |
| `direct` | đều trong ellipse E(c), bỏ điểm ngoài X | vol(E) / vol(E ∩ X) |
| `rejection` | đều trên X, bỏ điểm ngoài E(c) | vol(X) / vol(E ∩ X) |
| `auto` | `direct` nếu vol(E) < vol(X), ngược lại `rejection` | min của hai số trên |

Giả thuyết, suy ra từ phần `informed_probability` (Mệnh đề 1–5 ở `reports/informed_probability/theory.md`):

- **G1.** `direct`, `rejection` và `auto` cho cùng một phân bố mẫu (đều trên E(c) ∩ X), nên chi phí cuối của chúng có cùng phân bố. Chúng chỉ khác nhau ở số lần rút và thời gian.
- **G2.** Cả ba mode informed cho chi phí cuối thấp hơn `uniform`, vì sau lời giải đầu mọi mẫu đều nằm trong vùng có thể cải thiện lời giải.
- **G3.** Tại cùng một giá trị c, số lần rút kỳ vọng cho một mẫu của `auto` bằng giá trị nhỏ hơn trong hai mode kia, vì vol(E) < vol(X) đúng khi và chỉ khi vol(E)/vol(E ∩ X) < vol(X)/vol(E ∩ X). Trên cả một lần chạy, ba mode đi qua các giá trị c khác nhau, nên so sánh tổng số lần rút chỉ là gần đúng. Khi ellipse còn lớn so với bản đồ (C3, nhất là d = 4), `direct` tốn nhiều lần rút vì phần lớn ellipse nằm ngoài X; khi ellipse nhỏ (C2 sau nhiều mẫu), `rejection` tốn nhiều lần rút.

## 2. Thiết kế

- Mỗi seed được dùng chung cho cả bốn mode. Trước lời giải đầu, sampler gọi đúng `rng.uniform(lo, hi)` như RRT\* thường (bất biến của `InformedSampler`), nên bốn mode có cùng cây và cùng lời giải đầu. Từ đó trở đi chúng tách nhau, nhưng các lần chạy vẫn ghép cặp theo seed.
- Kiểm định: Wilcoxon signed-rank hai phía của chi phí cuối mỗi mode so với `uniform` trên cùng seed, hiệu chỉnh Holm trên mọi dòng của bảng. Một cặp mà cả hai lần chạy đều không có lời giải được tính là hòa.
- Một lần rút của sampler không phải là collision check: kiểm tra biên bản đồ và kiểm tra thuộc ellipse là phép so sánh numpy. Collision check chỉ được đếm khi planner kiểm tra trạng thái hoặc cạnh, nên tổng số check của các mode khác nhau do cây khác nhau, không do sampler.
- Tham chiếu: `c*` (công thức đóng) trên C2 và cận dưới `c_min` trên C3. Trên C3, tỷ số chi phí / `c_min` là cận trên của tỷ số thật.

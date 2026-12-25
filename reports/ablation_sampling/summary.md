# Ablation A3: cách lấy mẫu của Informed RRT* — 2026-12-25, commit 0682668 (+ thay đổi chưa commit)

> Mọi con số ở mục 0, 3 và 4 được sinh bởi `scripts/build_ablation_sampling_summary.py` từ `reports/ablation_sampling/tables/*.csv` (do `scripts/ablation_sampling.py` tạo ra). Mục 1–2 viết tay ở `reports/ablation_sampling/theory.md`.

## 0. Cấu hình

- Instance: `C2_w2_s100`, `C2_w6_s100`, `C3_d3_s100`, `C3_d4_s100` (seed báo cáo); mode `uniform`, `direct`, `rejection`, `auto`.
- 50 lần chạy mỗi instance và mode, 5000 mẫu mỗi lần; chi phí ghi tại 500, 1000, 2000, 3500, 5000 mẫu.
- `eta`: C2 = 5.0, C3 = 10.0; bước `delta` theo `configs/envs.yaml`.
- Mỗi lần chạy được kiểm bằng `check_result`; script dừng nếu có vi phạm.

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

## 3. Kết quả đo

### 3.1 Chi phí cuối, số lần rút, thời gian

Nguồn: `tables/summary.csv`; hình `figures/ablation_sampling.pdf`; Bảng A3 ở `report/tables/tabA3_sampling.tex`.

| instance | mode | thành công | cost / ref (trung vị [Q1, Q3]) | lần rút / mẫu informed | t trung vị [s] | p Holm vs uniform |
|---|---|---|---|---|---|---|
| C2_w2_s100 | uniform | 50/50 | 1.013463 [1.009888, 1.017381] | – | 3.067 | – |
| C2_w2_s100 | direct | 50/50 | 1.001452 [1.000515, 1.001947] | 1.000 | 3.399 | 2.13e-14 |
| C2_w2_s100 | rejection | 50/50 | 1.001469 [1.000686, 1.002336] | 6.655 | 5.268 | 2.13e-14 |
| C2_w2_s100 | auto | 50/50 | 1.001443 [1.000515, 1.001940] | 1.000 | 4.027 | 2.13e-14 |
| C2_w6_s100 | uniform | 50/50 | 1.365204 [1.215076, 1.690866] | – | 2.784 | – |
| C2_w6_s100 | direct | 50/50 | 1.002043 [1.001378, 1.002822] | 1.000 | 3.260 | 2.13e-14 |
| C2_w6_s100 | rejection | 50/50 | 1.002207 [1.001366, 1.003146] | 54.812 | 14.664 | 2.13e-14 |
| C2_w6_s100 | auto | 50/50 | 1.002043 [1.001378, 1.002822] | 1.000 | 3.471 | 2.13e-14 |
| C3_d3_s100 | uniform | 50/50 | 1.241618 [1.217094, 1.271065] | – | 3.032 | – |
| C3_d3_s100 | direct | 50/50 | 1.222158 [1.177787, 1.259759] | 2.146 | 3.136 | 0.0784 |
| C3_d3_s100 | rejection | 50/50 | 1.221744 [1.189320, 1.254242] | 1.189 | 2.957 | 9.89e-08 |
| C3_d3_s100 | auto | 50/50 | 1.221558 [1.192523, 1.254050] | 1.100 | 2.971 | 2.68e-05 |
| C3_d4_s100 | uniform | 46/50 | 1.899029 [1.738406, 2.111996] | – | 2.242 | – |
| C3_d4_s100 | direct | 46/50 | 1.864165 [1.770396, 2.091276] | 17.668 | 4.591 | 1 |
| C3_d4_s100 | rejection | 46/50 | 1.899029 [1.738406, 2.111996] | 1.000 | 2.708 | 1 |
| C3_d4_s100 | auto | 46/50 | 1.899029 [1.738406, 2.111996] | 1.000 | 2.559 | 1 |

- **G2.** Với `direct`, chi phí trung vị cuối thấp hơn `uniform` 1.2% ở `C2_w2_s100`, 26.6% ở `C2_w6_s100`, 1.6% ở `C3_d3_s100`, 1.8% ở `C3_d4_s100`. Các ô có p Holm ≥ 0.05 so với `uniform`: `C3_d3_s100` `direct` (p = 0.0784), `C3_d4_s100` `direct` (p = 1), `C3_d4_s100` `rejection` (p = 1), `C3_d4_s100` `auto` (p = 1).
- Số lần chạy có chi phí cuối trùng từng bit với lần chạy `uniform` cùng seed: `C2_w2_s100` direct 0/50, rejection 0/50, auto 0/50; `C2_w6_s100` direct 0/50, rejection 0/50, auto 0/50; `C3_d3_s100` direct 0/50, rejection 8/50, auto 4/50; `C3_d4_s100` direct 7/50, rejection 50/50, auto 50/50. Khi ellipse phủ cả bản đồ, mọi lần rút loại bỏ đều được nhận (1 lần rút cho một mẫu), nên `rejection` tiêu thụ rng đúng như `uniform` và lần chạy chính là lần chạy RRT\*; `auto` chọn `rejection` trong trường hợp này.
- **G3.** `auto` có số lần rút cho một mẫu không lớn hơn mode tốt hơn trong hai mode kia ở mọi instance.

### 3.2 Kiểm định G1: ba mode informed có cùng chi phí cuối

Wilcoxon signed-rank hai phía, ghép cặp theo seed, so với `direct`; hiệu chỉnh Holm trên 8 dòng. Chênh lệch là trung vị của (chi phí mode − chi phí `direct`).

| instance | mode | trung vị chênh lệch | p | p Holm |
|---|---|---|---|---|
| C2_w2_s100 | rejection | 0.02102 | 0.415 | 1 |
| C2_w2_s100 | auto | 0 | 0.317 | 1 |
| C2_w6_s100 | rejection | 0.008576 | 0.605 | 1 |
| C2_w6_s100 | auto | 0 | 1 | 1 |
| C3_d3_s100 | rejection | -0.3107 | 0.674 | 1 |
| C3_d3_s100 | auto | -0.01935 | 0.784 | 1 |
| C3_d4_s100 | rejection | 0 | 0.866 | 1 |
| C3_d4_s100 | auto | 0 | 0.866 | 1 |

- Giá trị p Holm nhỏ nhất: 1. Không bác bỏ H0 ở mức 0.05 trên dòng nào; điều này phù hợp với G1 nhưng không chứng minh hai phân bố bằng nhau.

## 4. Giới hạn

- Chỉ có 4 instance, mỗi instance một seed bản đồ.
- Thời gian đo khi nhiều tiến trình chạy song song, nên chỉ dùng để so sánh tương đối giữa các mode.
- Trên C3, tham chiếu là cận dưới `c_min`, nên tỷ số cost/ref là cận trên của tỷ số thật.

# Slide & Script thuyết trình BTL CO5115 (Nhóm NMMB)

Bộ slide Beamer 16:9 dùng chung cho cả 4 thành viên, tái sử dụng trực tiếp toàn bộ macro số liệu (`report/tables/*_macros.tex`) và hình PDF vector (`report/figures/*.pdf`) của báo cáo.

## 1. Biên dịch slide thành PDF

- **Trên Overleaf (khuyên dùng):**
  1. Upload toàn bộ thư mục `report/` (gồm `figures/`, `tables/`, `slides/`).
  2. Vào **Menu → Main document** chọn `slides/main.tex`, **Compiler** chọn `pdfLaTeX`.
  3. Nhấn **Recompile** và tải PDF về chiếu khi quay.
- **Trên máy có TeX Live / MiKTeX:**
  ```bash
  cd report/slides
  latexmk -pdf main.tex       # hoặc: latexmk -xelatex main.tex
  ```

## 2. Phân công & Script nói (~22 phút tổng, $\ge 4$ phút/người)

Thanh chân trang (`footline`) tự động hiển thị **Họ tên — MSSV** người đang trình bày trên từng đoạn (đáp ứng tiêu chí rubric).

| Đoạn | Thành viên | File slide | File script | Thời lượng |
|---|---|---|---|---|
| 1 | Bùi Quốc Khang (2670303) | `Contents/1_problem_kdtree.tex` | `scripts/01_khang.md` | ~5,5 phút |
| 2 | Trịnh Hoàng Anh (2670250) | `Contents/2_rrtstar.tex` | `scripts/02_hoang_anh.md` | ~5,5 phút |
| 3 | Nguyễn Trọng Anh (2670251) | `Contents/3_informed_fcit.tex` | `scripts/03_trong_anh.md` | ~5,5 phút (có demo video) |
| 4 | Lã Thị Kiều Ngân (2670333) | `Contents/4_experiments_conclusion.tex` | `scripts/04_kieu_ngan.md` | ~5,5 phút |

- **Video demo (Đoạn 3):** `reports/animation/figures/tree_C1_gap0.03_s100.mp4`.

## 3. Quy chuẩn quay & Checklist trước khi nộp LMS

- Quay toàn màn hình **1920×1080 (16:9), 30 fps, MP4**; không nhạc nền; cân đều âm lượng khi ghép 4 đoạn.
- [ ] Tổng thời lượng video sau ghép nằm trong **20:00 – 25:00**.
- [ ] Mỗi thành viên trình bày **$\ge 04:00$** và có tên hiển thị rõ trên màn hình.
- [ ] Có chiếu demo animation `tree_C1_gap0.03_s100.mp4` trong Đoạn 3.
- [ ] Link video (Google Drive "Bất kỳ ai có liên kết" hoặc YouTube Unlisted) đã kiểm tra mở được trong cửa sổ **Ẩn danh (Incognito)** không cần đăng nhập.

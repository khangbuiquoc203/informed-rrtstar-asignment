# Slide & Script thuyết trình BTL CO5115 (Nhóm NMMB)

Bộ slide Beamer 16:9 dùng chung cho cả 4 thành viên, tái sử dụng trực tiếp toàn bộ macro số liệu (`report/tables/*_macros.tex`) và hình PDF vector (`report/figures/*.pdf`) của báo cáo. Bản đã biên dịch: [main.pdf](main.pdf).

## 1. Biên dịch slide thành PDF

- **Trên Overleaf (khuyên dùng):**
  1. Tải lên ba thư mục `figures/`, `tables/`, `slides/` của `report/`, để ngang hàng nhau ở gốc project (**New Project → Upload Project** nếu nén thành zip).
  2. Mở `slides/main.tex`, bấm dấu ba chấm cạnh tên file, chọn **Set as main document**; trong **Settings → Compiler** chọn `pdfLaTeX`.
  3. Nhấn **Recompile**, tải PDF về và lưu thành `report/slides/main.pdf`.
- **Trên máy có TeX Live / MiKTeX:**
  ```bash
  cd report/slides
  latexmk -pdf main.tex       # hoặc: latexmk -xelatex main.tex
  ```

## 2. Phân công & Script nói (khoảng 21–22 phút, mỗi người 5–6 phút)

Thanh chân trang (`footline`) tự động hiển thị **Họ tên — MSSV** người đang trình bày trên từng đoạn (đáp ứng tiêu chí rubric).

| Đoạn | Thành viên | Slide | File slide | File script | Thời lượng |
|---|---|---|---|---|---|
| 1 | Bùi Quốc Khang (2670303) | 1–8 | `Contents/1_problem_kdtree.tex` | `scripts/01_khang.md` | 5:20 |
| 2 | Trịnh Hoàng Anh (2670250) | 9–15 | `Contents/2_rrtstar.tex` | `scripts/02_hoang_anh.md` | 5:05 |
| 3 | Nguyễn Trọng Anh (2670251) | 16–24 | `Contents/3_informed_fcit.tex` | `scripts/03_trong_anh.md` | 5:55 (2 video demo) |
| 4 | Lã Thị Kiều Ngân (2670333) | 25–33 | `Contents/4_experiments_conclusion.tex` | `scripts/04_kieu_ngan.md` | 5:50 |

- Thời lượng và mốc thời gian trong script là ước lượng ở tốc độ khoảng 230 tiếng/phút. Mỗi người đọc thử có bấm giờ; nếu ra dưới 5 phút thì nói chậm lại, vì cả video phải dài ít nhất 20 phút.
- Số mệnh đề, bảng và hình nhắc tới trong slide và script là số trong báo cáo `report/main.pdf`.

## 3. Quy chuẩn quay & Checklist trước khi nộp LMS

- **Chiếu demo 1 — Informed RRT\* (slide 21):** `reports/animation/figures/tree_C1_gap0.03_s100.mp4` (8,3 giây), phát ở tốc độ 0,25× (~33 giây):
  ```bash
  vlc --rate 0.25 reports/animation/figures/tree_C1_gap0.03_s100.mp4
  # hoặc tạo sẵn bản chậm để ghép vào video (không commit file này)
  ffmpeg -i reports/animation/figures/tree_C1_gap0.03_s100.mp4 -vf "setpts=4*PTS" -r 30 demo_informed_cham.mp4
  ```
- **Chiếu demo 2 — Mở rộng FCITLite 3D (slide 24):** `reports/animation/figures/fcit_C3_d3_s100.mp4` (15 giây), phát ở tốc độ 0,5× (~30 giây) hoặc 1× (15 giây, có 3 giây dừng ở khung cuối):
  ```bash
  vlc --rate 0.5 reports/animation/figures/fcit_C3_d3_s100.mp4
  # hoặc tạo sẵn bản chậm để ghép vào video (không commit file này)
  ffmpeg -i reports/animation/figures/fcit_C3_d3_s100.mp4 -vf "setpts=2*PTS" -r 30 demo_fcit_cham.mp4
  ```
- Quay toàn màn hình **1920×1080 (16:9), 30 fps, MP4**; không nhạc nền; cân đều âm lượng khi ghép 4 đoạn.
- [ ] Tổng thời lượng video sau ghép nằm trong **20:00 – 25:00**.
- [ ] Mỗi thành viên trình bày **$\ge 04:00$** và có tên hiển thị rõ trên màn hình.
- [ ] Có chiếu cả 2 video demo trong Đoạn 3: `tree_C1_gap0.03_s100.mp4` (slide 21) và mở rộng `fcit_C3_d3_s100.mp4` (slide 24).
- [ ] Link video (Google Drive "Bất kỳ ai có liên kết" hoặc YouTube Unlisted) đã kiểm tra mở được trong cửa sổ **Ẩn danh (Incognito)** không cần đăng nhập.

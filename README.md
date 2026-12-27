# informed-rrtstar-asignment

BTL Informed & batch sampling-based planning (CO5115): tự cài RRT\* và Informed RRT\* bằng Python, so với OMPL trên ba lớp môi trường trong R²–R⁴. Báo cáo: [report/main.pdf](report/main.pdf). Slide: [report/slides/main.pdf](report/slides/main.pdf). Video thuyết trình: [GTNC_Nhóm_NMMB_VideoPresentation.mp4](https://drive.google.com/file/d/1stANicpDHKTvuImtoTdduijJVdo6w2D9/view?usp=sharing). Kế hoạch và phân công: [PLAN.md](PLAN.md).

## Cấu trúc

- `src/sbp/` — thư viện dùng chung: kiểu dữ liệu (`core`), môi trường và collision checker (`env`), kd-tree (`ds`), baseline OMPL (`baselines`), RRT\* và Informed RRT\* (`planners`, `sampling`), runner (`bench`), metric và thống kê (`analysis`), FCITLite (`extensions`)
- `scripts/` — script chạy thí nghiệm, ablation, vẽ hình, dựng `summary.md`
- `configs/` — cấu hình YAML (môi trường, thí nghiệm); `configs/envs.yaml`: danh sách instance và δ của từng lớp môi trường
- `reports/<phần>/` — kết quả của từng phần: `tables/*.csv`, `figures/`, `summary.md` (sinh bởi script; phần lý thuyết lấy từ `theory.md` viết tay)
- `docs/prove_core_env_step_by_step.md` — giải thích từng bước các chứng minh của `reports/core_env/theory.md` (bài toán, kiểu dữ liệu, bộ kiểm tra va chạm)
- `report/` — báo cáo LaTeX, biên dịch được riêng (hình và bảng đã chép vào `report/figures/`, `report/tables/`); slide và lời thuyết trình cho video ở `report/slides/`
- `tests/` — unit test (pytest)

## Cài đặt

Cần Python 3.10 trở lên. Trên Ubuntu/Debian, module `venv` nằm ở gói riêng: `sudo apt install python3-venv`.

```bash
python3 -m venv .venv                # Windows: python -m venv .venv
source .venv/bin/activate            # Windows: .venv\Scripts\activate
pip install -r requirements.txt
pip install -e .                     # cài package sbp ở chế độ editable
```

OMPL (chỉ dùng làm baseline) có Python bindings cho Linux, không có cho Windows native: trên Windows chạy phần baseline trong WSL2. `requirements.txt` tự bỏ qua `ompl` khi không phải Linux; test cần OMPL sẽ tự bỏ qua nếu chưa cài.

## Chạy

```bash
pytest -q                                              # unit test
python scripts/run_experiments.py configs/smoke.yaml   # thử runner (khoảng 5 giây)
WORKERS=6 bash scripts/run_all.sh                      # sinh lại toàn bộ kết quả, bảng và hình (khoảng 47 phút)
QUICK=1 bash scripts/run_all.sh                        # chỉ dựng lại summary.md, bảng LaTeX và hình từ CSV đã commit (khoảng 35 giây)
cd report && latexmk -pdf main.tex                     # báo cáo PDF: pdfLaTeX với gói vntex
```

- Thời gian ở trên đo trong WSL2 trên Intel Core i7-8700 (6 nhân), chạy từ một bản clone mới. `WORKERS` là số lần chạy song song, mặc định bằng số CPU logic; nên đặt không quá số nhân vật lý, vì chạy quá tải làm các cột thời gian tăng. Khi chạy riêng `scripts/run_experiments.py`, thêm `--workers 6`; nếu không, nó dùng số trong file cấu hình (2).
- `run_all.sh` cần OMPL (Linux/WSL) cho thí nghiệm chính. `QUICK=1` không cần OMPL, chạy được cả trên Windows (Git Bash).
- Chạy lại cho đúng mọi cột kết quả của CSV đã commit. Chỉ thời gian, bộ nhớ, thông tin máy và những gì tính từ thời gian là đổi (gồm cả p Holm của ablation A2, vì họ kiểm định ở đó có kiểm định thời gian). Lần kiểm gần nhất: 25/12/2026, chạy toàn bộ từ một bản clone và môi trường Python mới trong WSL2, trên commit `ac6ad3c`.
- Ngoại lệ khi khác nền tảng: số phép kiểm tra va chạm của Informed RRT\* trong R³ và R⁴ có thể lệch 1–2, vì `u ** (1/d)` với d = 3, 4 được thư viện toán của Windows và Linux làm tròn khác nhau ở chữ số cuối. CSV của ablation A3 được tạo trên Windows, nên ở lần kiểm trên (Linux) có 28 trong 800 dòng lệch như vậy.
- Không có LaTeX: tải nguyên thư mục `report/` lên Overleaf và chọn trình biên dịch pdfLaTeX.

## Hình và bảng của báo cáo

Mỗi dòng chạy riêng được; script nằm trong `scripts/`, kết quả ghi vào `reports/<phần>/`. Sau khi dựng lại hình, chạy `python scripts/sync_report_figures.py` để chép các hình báo cáo dùng vào `report/figures/`.

| Trong báo cáo | Chạy lại thí nghiệm | Dựng bảng, hình từ CSV | `reports/` |
|---|---|---|---|
| Hình 1 | – | `plot_envs.py` | `envs` |
| Hình 2 | `scaling.py` | `scaling.py --summary` | `scaling` |
| Hình 3 (A2) | `ablation_gamma.py` | `ablation_gamma.py --summary` | `ablation_gamma` |
| Hình 4 (A1) | `ablation_nn.py`, `ablation_nn.py --depth` | `ablation_nn.py --plot`, `build_kdtree_summary.py` | `kdtree` |
| Hình 5 | `informed_probability.py` | `informed_probability.py --plot`, `build_informed_probability_summary.py` | `informed_probability` |
| Hình 6, Bảng 5 (A3) | `ablation_sampling.py` | `ablation_sampling.py --plot`, `build_ablation_sampling_summary.py` | `ablation_sampling` |
| Hình 7, 8, 12, 13; Bảng 6, 7 | `run_experiments.py configs/main.yaml` | `build_experiments_summary.py` | `experiments` |
| Hình 9, 10; Bảng 8 | `run_experiments.py configs/paper_repro.yaml` | `build_experiments_summary.py` | `experiments` |
| Hình 11 (A4) | `ablation_delta.py` | `ablation_delta.py --summary` | `ablation_delta` |
| Hình 14, animation | `animate_tree.py` | – | `animation` |
| Bảng 9, 10 | `fcit_lite_study.py` | `build_fcit_lite_summary.py` | `fcit_lite` |
| Bảng 11 | `profile_collision.py` | `build_profiling_summary.py` | `profiling` |

- Bảng 1–4 và 12 không chứa số đo. Các số trong văn bản lấy từ `report/tables/*_macros.tex`, do cột thứ ba sinh ra.
- `build_experiments_summary.py` cần log thô của **cả hai** file cấu hình trong `reports/experiments/raw/` (không commit). Thiếu một trong hai thì nó in thông báo và dùng CSV đã commit.
- Bảng 10 so FCITLite với thí nghiệm chính nên đọc cả `reports/experiments/tables/main_runs.csv`. `animate_tree.py` ghi GIF; muốn có thêm MP4 thì máy cần `ffmpeg`.
- Phần kiểm chứng, không có hình hay bảng trong báo cáo: `check_core_env.py` (`reports/core_env/`), `certify_c3.py` và `check_envs_m2.py` (`reports/envs/`), `check_ompl.py` (`reports/ompl/`), mỗi phần dựng `summary.md` bằng `build_<phần>_summary.py`.

## Dùng thư viện

Planner tự viết: `sbp.planners.rrt_star.RRTStar` (RRT\*, `rewire=False` là RRT) và `sbp.planners.informed_rrt_star.InformedRRTStar`; mọi planner có `__init__(problem, checker, rng, **params)` và `solve(time_budget=None, max_samples=None) -> Result`. Runner (`sbp.bench.runner`) đọc YAML, chạy mỗi lần một tiến trình con có hạn cứng, seed theo `(instance, lần chạy)` giống nhau cho mọi planner, ghi JSONL vào `reports/<tên>/raw/` (không commit).

Lấy một bài toán theo tên: `from sbp.env.generators import get_problem; p = get_problem("C1_gap0.03_s100")` (danh sách: `list_problems("tune")`, `list_problems("report")`).

Mục 1–2 (lý thuyết, chứng minh) của `reports/core_env/summary.md` lấy từ `reports/core_env/theory.md`; mục 6–7 từ `reports/core_env/proposals.md` (viết tay).

Mã tham khảo từ bên thứ ba: [THIRD_PARTY.md](THIRD_PARTY.md).

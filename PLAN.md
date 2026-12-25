# PLAN — BTL Informed & batch sampling-based planning (CO5115)

> Kế hoạch làm việc của nhóm. **Mục 1: mỗi thành viên phụ trách gì** (đọc phần của mình và phần của người mình nhận/giao kết quả). Mục 2: branch và lịch merge. Mục 3: quy ước chung cho cả nhóm.

---

## Mục lục

1. [Phân công](#1-phân-công)
2. [Branch và lịch merge](#2-branch-và-lịch-merge)
3. [Quy ước chung](#3-quy-ước-chung)

---

## 1. Phân công

### 1.1 Ai phụ trách phần nào

Mỗi người phụ trách trọn vẹn phần của mình: **mã, mục báo cáo và đoạn video** tương ứng.

| Thành viên | Phần sở hữu | Vai trò thêm |
|---|---|---|
| **Trọng Anh** | Informed RRT\*: sampler, chứng minh, xác suất theo số chiều; mở rộng FCITLite, profiling collision checking | **Trưởng nhóm**: điều phối, gắn tag, nộp LMS; chủ trì mở rộng |
| **Quốc Khang** | Bài toán, môi trường, collision checker, kd-tree, baseline OMPL | Khởi tạo repo |
| **Hoàng Anh** | RRT\*: cài đặt, tính đúng, PC vs AO, độ phức tạp, log–log | – |
| **Kiều Ngân** | Runner, metric, thống kê, đồ thị, optimality gap, ghép báo cáo | Tích hợp & tái lập |

| Mục báo cáo | Người viết | Hình / bảng (số trong báo cáo) |
|---|---|---|
| 1. Introduction | Khang | Bảng 1 |
| 2. Problem formulation & complexity | Khang | Hình 1, Bảng 2 |
| 3. Algorithms | Hoàng Anh (RRT\*), Trọng Anh (Informed RRT\*) | Thuật toán 1, 2 |
| 4. Algorithm analysis | Hoàng Anh, Trọng Anh, Khang (kd-tree) | Hình 2–6, Bảng 3–5 |
| 5. Experiments | Kiều Ngân | Hình 7–11, Bảng 6–8 |
| 6. Extensions | Trọng Anh | Thuật toán 3, Bảng 9–11 |
| 7. Conclusion & limitations | Kiều Ngân | – |
| References, Phụ lục | Kiều Ngân ghép, cả nhóm xác nhận % đóng góp | Bảng 12 (phân công), Hình 12–14 |

Video: Khang → Hoàng Anh → Trọng Anh → Kiều Ngân, mỗi người 5–6 phút, có tên trên màn hình, trình bày đúng mục mình viết.

### 1.2 Luồng phối hợp

```
Khang: types + collision checker + môi trường C1–C3 ──► Problem, CollisionChecker, get_problem
        │                                   │
        ▼                                   ▼
Hoàng Anh: RRT* (tree, rewire, bán kính)   Kiều Ngân: runner (YAML → JSONL), metric, thống kê
        │                                   ▲
        ▼                                   │ mọi planner chạy qua runner
Trọng Anh: Informed RRT* (kế thừa RRT*) ────┤
        │                                   │
Khang: kd-tree, wrapper OMPL ───────────────┘
        │
        ▼
Kiều Ngân: thí nghiệm chính, tái hiện paper, hình/bảng ──► báo cáo
Trọng Anh: FCITLite, profiling ──► mục Extensions
```

- **Không phụ thuộc ai, làm ngay:** Khang QK1–QK3; Kiều Ngân KN1 (thử bằng planner giả); Trọng Anh TA1, TA3.
- **RRT\* (HA1–HA2) là nút thắt:** TA2 kế thừa từ nó, thí nghiệm chính cần nó → ai rảnh review PR của Hoàng Anh trước.
- kd-tree (QK4) cắm vào RRT\* sau; trước đó RRT\* dùng `BruteForceNN` (cùng API).

### 1.3 Từng thành viên

#### Quốc Khang — bài toán, môi trường, cấu trúc dữ liệu, baseline

| # | File | Việc | Xong khi |
|---|---|---|---|
| QK1 | `src/sbp/core/types.py` | `Box`, `Problem`, `Result`, `Planner` | 3 người còn lại import được |
| QK2 | `src/sbp/env/collision.py` | `CollisionChecker`: đếm check, kiểm tra cạnh theo `delta`, bản batch | `tests/test_collision.py` qua |
| QK3 | `src/sbp/env/generators.py`, `configs/envs.yaml` | C1, C2, C3, `maze_2d`, `get_problem`, `list_problems` | Cùng seed → cùng bản đồ; start/goal hợp lệ |
| QK4 | `src/sbp/ds/kdtree.py` | `KDTree` (leaf bucket), `BruteForceNN` | Trùng brute-force trên 10⁴ điểm, d = 2, 4 |
| QK5 | `src/sbp/baselines/ompl_planners.py`, `src/sbp/env/certificate.py`, `src/sbp/env/cstar.py` | Wrapper OMPL RRTConnect / RRTstar / InformedRRTstar; chứng chỉ khả thi cho seed C3 (độc lập planner, không lọc bằng planner); `c*` dạng đóng cho C1, C2, maze | Trả `Result` đúng, đếm check qua QK2 |
| QK6 | `scripts/ablation_nn.py`, `scripts/plot_envs.py` | Ablation A1 (kd-tree vs brute-force), Hình 1 | `reports/kdtree/`, `reports/envs/` |
| QK7 | `report/sections/01_intro.tex`, `02_problem.tex`, phần kd-tree của `04_analysis.tex` | Viết | Biên dịch được |

- **Đã có:** QK1 — `src/sbp/core/types.py` (`Box`, `Problem`, `Result`, `Planner`, `check_result`); QK2 — `src/sbp/env/collision.py` (`CollisionChecker`: đếm check, kiểm tra cạnh theo `delta`, bản batch bằng gọi tuần tự); QK3 — `src/sbp/env/generators.py`, `configs/envs.yaml` (C1, C2, C3, `maze_2d`, `get_problem`, `list_problems`). Báo cáo `reports/core_env/summary.md` (mục 1–2: bài toán hình thức, cận dưới c_min, bất biến của kết quả, bộ kiểm tra va chạm, môi trường và chứng minh; mục 3: kiểm chứng số; mục 6: quyết định thiết kế P1–P9 và nơi áp dụng); giải thích từng bước ở `docs/prove_core_env_step_by_step.md`.
- **Branch `feat/kdtree-ompl` (QK4–QK6):** `src/sbp/ds/kdtree.py`; `src/sbp/baselines/ompl_planners.py` (mọi check của OMPL đi qua `CollisionChecker`; job `ompl` riêng trong CI); `src/sbp/env/certificate.py` (mọi seed C3 trong `configs/envs.yaml` được chứng nhận khả thi), `src/sbp/env/cstar.py` (`c*` dạng đóng); ablation A1 và Hình 1. Báo cáo `reports/kdtree/`, `reports/ompl/`, `reports/envs/` (`theory.md` viết tay, `summary.md` sinh từ bảng).
- **Branch `docs/report-intro-problem` (QK7):** `report/sections/01_intro.tex`, `02_problem.tex`, `04_analysis_kdtree.tex`.
- **Giao cho:** cả nhóm `Problem`, `CollisionChecker`, `get_problem` (QK1–QK3); Hoàng Anh `KDTree` (QK4); Kiều Ngân `OMPLPlanner` để chạy qua runner (QK5).

#### Hoàng Anh — RRT\*

| # | File | Việc | Xong khi |
|---|---|---|---|
| HA1 | `src/sbp/planners/tree.py` | Mảng tăng dần, `set_parent`, `propagate_cost`, `path_to` | Bất biến cost + không chu trình |
| HA2 | `src/sbp/planners/rrt_star.py` | RRT\* đầy đủ (radius/knn, exponent, `rewire=False` → RRT), trace | Môi trường rỗng 20.000 mẫu ≤ 1,01·c_min |
| HA3 | `src/sbp/planners/rrt_star.py` | `estimate_free_volume`, `gamma_threshold` (Định lý 38) | Khớp giá trị tính tay |
| HA4 | `scripts/scaling.py` | Log–log n = 2¹⁰…2¹⁶ | `reports/scaling/` (CSV + Hình 2) |
| HA5 | `scripts/ablation_gamma.py` | Ablation A2 (γ, số mũ bán kính, không rewire) | `reports/ablation_gamma/` (Hình 3) |
| HA6 | `scripts/animate_tree.py` | Animation cây + ellipse cho video | MP4/GIF trên C1 |
| HA7 | `report/sections/03_algorithms.tex` (RRT\*), `04_analysis.tex` (RRT\*) | Viết | Biên dịch được |

- **Nhận:** QK1–QK3 của Khang; `KDTree` (QK4) khi có.
- **Giao cho:** Trọng Anh `RRTStar` để kế thừa; Kiều Ngân planner chạy qua runner.
- **Đã có (HA1–HA7):** branch `feat/rrt-star` (HA1–HA3: `src/sbp/planners/tree.py`, `src/sbp/planners/rrt_star.py`, `gamma_threshold`, `estimate_free_volume`, `stop_cost`; môi trường rỗng 20 000 mẫu ≤ 1,01·c_min là một unit test; Informed RRT\* của `feat/informed-planner` qua 13/13 test với `RRTStar` này); branch `feat/rrt-star-analysis` (HA4 `scripts/scaling.py` → `reports/scaling/`, Hình 2; HA5 `scripts/ablation_gamma.py` → `reports/ablation_gamma/`, Hình 3, có số mũ 1/(d+1) của Solovey và cộng sự; HA6 `scripts/animate_tree.py` → `reports/animation/figures/` MP4, GIF); branch `docs/report-rrt-star` (HA7: `report/sections/03_algorithms.tex`, `04_analysis.tex`, mục RRT\*). RRT\* dùng `KDTree` ngay từ đầu (`nn="brute"` để đối chiếu).

#### Trọng Anh — Informed RRT\*, mở rộng (trưởng nhóm)

| # | File | Việc | Xong khi |
|---|---|---|---|
| TA1 | `src/sbp/sampling/informed.py` | `sample_unit_ball`, `rotation_to_world`, `InformedSampler`, `in_informed_set` | Mẫu trong ellipse; CᵀC = I, det C = 1; KS cho ‖x_ball‖^d |
| TA2 | `src/sbp/planners/informed_rrt_star.py` | Kế thừa `RRTStar`, chỉ ghi đè `_sample`; mode direct / rejection / uniform / auto | mode uniform trùng RRT\* cùng seed |
| TA3 | `scripts/informed_probability.py` | Monte Carlo xác suất rơi vào tập informed theo d, so với Eq. 3 | Mọi ô qua kiểm định nhị thức chính xác (Bonferroni trong mỗi thiết lập, mức họ 0.0013); độ nhạy theo từng ô và theo cả họ ghi trong summary; `reports/informed_probability/` |
| TA4 | `scripts/ablation_sampling.py` | Ablation A3 (direct vs rejection vs uniform vs auto) | `reports/ablation_sampling/` (Hình 6, Bảng 5) |
| TA5 | `src/sbp/extensions/fcit_lite.py` | FCITLite (batch, nối đầy đủ, hàng đợi cạnh cục bộ, lazy) | Giải C1–C3; môi trường rỗng → c_min |
| TA6 | `scripts/profile_collision.py` | cProfile: tỷ trọng collision / nearest / rewire | `reports/profiling/` (Bảng 11) |
| TA7 | `report/sections/03_algorithms.tex` (Informed), `04_analysis.tex` (Informed), `06_extensions.tex` | Viết | Biên dịch được |

- **Branch `feat/informed-rrt-star` (TA1, TA3):** `src/sbp/sampling/informed.py` (`InformedSampler` với các mode `direct` theo paper, `rejection`, `uniform`, `auto`; `auto` chọn direct khi thể tích ellipsoid nhỏ hơn thể tích bản đồ, giống OMPL); `scripts/informed_probability.py` (Hình 5). Báo cáo `reports/informed_probability/` (`theory.md`: tập informed chứa mọi trạng thái cải thiện được, lấy mẫu trực tiếp cho phân bố đều, Eq. 3, số lần rút của từng mode).
- **TA2 cần ở `RRTStar`:** thuộc tính `best_cost` (∞ tới lời giải đầu); mỗi vòng lặp gọi `_sample()` đúng một lần; `n_samples` = số lần gọi `_sample()`. `InformedRRTStar._sample` gọi `super()._sample()` khi chưa có lời giải hoặc ở mode `uniform`, nên cây giống hệt RRT\* cùng seed. Mặc định của planner vẫn là `mode="direct"`.

- **Branch `feat/extensions` (TA5, một phần TA6):** `src/sbp/extensions/fcit_lite.py` (mỗi lần tìm trả về đường ngắn nhất của đồ thị nối đầy đủ, chứng minh ở `reports/fcit_lite/theory.md`); `scripts/profile_collision.py` đo FCITLite; phần RRT\* và Informed RRT\* chạy ở branch `feat/informed-ablation`.
- **Branch `feat/informed-planner` (TA2, TA4):** `src/sbp/planners/informed_rrt_star.py`, `scripts/ablation_sampling.py`; import `RRTStar` nên merge sau `feat/rrt-star`.
- **Branch `feat/informed-ablation` (TA4, TA6):** chạy A3 và profiling cho RRT\*, Informed RRT\*; `scripts/build_ablation_sampling_summary.py` → `reports/ablation_sampling/` (Bảng 5, Hình 6, kiểm định G1 giữa ba mode informed), `scripts/build_profiling_summary.py` → `reports/profiling/` (Bảng 11); Mục 4 thêm ablation A3, Mục 6 thêm Bảng 11. `scripts/profile_collision.py` đếm thời gian của `solve` lồng nhau một lần (`InformedRRTStar.solve` gọi `RRTStar.solve`).
- **Báo cáo:** `report/sections/` có `01_intro`, `02_problem`, `03_algorithms_informed`, `04_analysis_kdtree`, `04_analysis_informed`, `06_extensions`. `03_algorithms.tex` và `04_analysis.tex` `\input` các file con này sau phần RRT\*. `main.tex` cần `amsmath`, `amssymb`, `amsthm` (môi trường `proposition`, `corollary`), `graphicx`, `algorithm`, `algpseudocode`, hỗ trợ tiếng Việt.

- **Nhận:** `RRTStar` của Hoàng Anh; `CollisionChecker.is_motion_valid_batch` của Khang (cho FCITLite).
- **Giao cho:** Kiều Ngân planner Informed RRT\* và FCITLite chạy qua runner.

#### Kiều Ngân — thực nghiệm, tích hợp

| # | File | Việc | Xong khi |
|---|---|---|---|
| KN1 | `src/sbp/bench/runner.py`, `scripts/run_experiments.py` | YAML → chạy đa tiến trình, seed, timeout, JSONL, bộ nhớ đỉnh, thông tin máy | Chạy lại cùng config → cùng số liệu (trừ thời gian) |
| KN2 | `src/sbp/analysis/metrics.py` | `path_length`, `clearance`, `smoothness`, `success_rate` | Test với đường tính tay |
| KN3 | `src/sbp/analysis/optimal.py` | Visibility graph + Dijkstra cho C1, C2 | 3 bản đồ có đáp án tính tay |
| KN4 | `src/sbp/analysis/stats.py` | `median_iqr`, `median_ci`, `mann_whitney_holm` | Khớp ví dụ có đáp án |
| KN5 | `src/sbp/analysis/plots.py`, `figstyle.py`, `tables.py`, `scripts/build_experiments_summary.py` | Cost–time, success-vs-time, boxplot, bảng LaTeX; `summary.md` | Một lệnh sinh lại mọi hình/bảng |
| KN6 | `configs/main.yaml`, `configs/paper_repro.yaml`, `scripts/run_all.sh` | Thí nghiệm chính + tái hiện paper | Chạy trọn trên máy benchmark |
| KN7 | `scripts/ablation_delta.py` | Ablation A4 (độ nhạy theo `delta`, ngân sách) | `reports/ablation_delta/` (Hình 11) |
| KN8 | `report/main.tex`, `05_experiments.tex`, `07_conclusion.tex`, `08_appendix.tex` | Khung LaTeX từ ngày đầu, viết + ghép | PDF hoàn chỉnh |

- **Nhận:** mọi planner (Khang, Hoàng Anh, Trọng Anh) theo chữ ký chung ở mục 3.
- **Giao cho:** cả nhóm runner và config mẫu `configs/smoke.yaml` để tự chạy thử; bảng/hình cho mục 5.
- **Đã có (KN1–KN8):** branch `feat/bench-pipeline` (KN1 runner + `configs/smoke.yaml`, KN2 metric, KN3 `c*` bằng đồ thị tầm nhìn, KN4 thống kê); branch `feat/experiments` (gộp `feat/informed-planner`; KN5 `tables.py`, `plots.py`, `scripts/build_experiments_summary.py`; KN6 `configs/main.yaml`, `configs/paper_repro.yaml`, `scripts/run_all.sh`, kết quả 2 100 lần chạy trong `reports/experiments/`; KN7 `scripts/ablation_delta.py` → `reports/ablation_delta/`, Hình 11); branch `docs/report-final` (KN8: `report/main.tex`, `05_experiments.tex`, `07_conclusion.tex`, `08_appendix.tex`, `report/main.pdf`). Số liệu trong văn bản lấy từ các macro `report/tables/*_macros.tex` do script sinh.
- **Phụ lục:** MSSV, % đóng góp (chia đều 25%) và khai báo công cụ ở `report/sections/08_appendix.tex`.

---

## 2. Branch và lịch merge

| # | Branch | Người | Gộp task | Tách từ `main` khi | Merge trước | Reviewer |
|---|---|---|---|---|---|---|
| 1 | `feat/core-env` | Khang | QK1, QK2, QK3 | Ngay | 2/12 | Hoàng Anh |
| 2 | `feat/bench-pipeline` | Kiều Ngân | KN1, KN2, KN4 + khung LaTeX | Ngay, planner giả | 3/12 | Khang |
| 3 | `feat/rrt-star` | Hoàng Anh | HA1, HA2, HA3 (`BruteForceNN`) | Ngay; merge `main` sau #1 | **5/12** | Trọng Anh |
| 4 | `feat/informed-rrt-star` | Trọng Anh | TA1, TA3, rồi TA2 | Ngay; merge `main` sau #3 | **9/12** | Hoàng Anh |
| 5 | `feat/kdtree-ompl` | Khang | QK4, QK5, QK6 | Sau #1 | **9/12** | Kiều Ngân |
| 6 | `feat/rrt-star-analysis` | Hoàng Anh | HA4, HA5, HA6 + chuyển RRT\* sang `KDTree` | Sau #3; merge `main` sau #5 | 13/12 | Trọng Anh |
| 7 | `feat/experiments` | Kiều Ngân | KN3, KN5, KN6, KN7 | Sau #2 | **16/12** | Trọng Anh |
| 8 | `feat/extensions` | Trọng Anh | TA4, TA5, TA6 | Sau #4 | **16/12** | Kiều Ngân |
| 9 | `docs/report-intro-problem` | Khang | QK7 | Khi #1 merge | 20/12 | Kiều Ngân |
| 10 | `docs/report-rrt-star` | Hoàng Anh | HA7 | Khi #3 merge | 20/12 | Trọng Anh |
| 11 | `docs/report-informed` | Trọng Anh | TA7 | Khi #4 merge | 20/12 | Hoàng Anh |
| 12 | `docs/report-final` | Kiều Ngân | KN8 | Sau #9–#11 | **22/12** | Cả nhóm |

| Đợt | Hạn | Branch | `main` sau đợt có gì | Tag |
|---|---|---|---|---|
| 1 | 2/12 – 3/12 | #1, #2 | Nền chung + runner + khung LaTeX | – |
| 2 | 5/12 | #3 | RRT\* chạy qua runner | – |
| 3 | 9/12 | #4, #5 | Đủ 3 planner + OMPL qua runner | – |
| 4 | 13/12 – 16/12 | #6, #7, #8 | Đủ code + script | – |
| 5 | 20/12 – 22/12 | #9 – #12 | Báo cáo hoàn chỉnh | `v1.0-submit` |

Cột "Hạn" là kế hoạch ban đầu. Thí nghiệm chính và phần tái hiện paper chạy trên commit `b74a668` (`reports/experiments/tables/run_info.csv`, Phụ lục A.2 của báo cáo); sau commit đó, planner, bộ kiểm tra va chạm và runner chỉ đổi docstring và comment. Tag duy nhất là `v1.0-submit`, gắn trên commit nộp bài.

---

## 3. Quy ước chung

**Mã nguồn**
- **Lõi thuật toán tự viết:** RRT\*, Informed RRT\*, informed sampler, kd-tree, collision checker, FCITLite. Không dùng `scipy.spatial.KDTree`/`cKDTree`, `sklearn.neighbors` hay planner thư viện trong lõi. OMPL chỉ dùng làm baseline và đối chiếu.
- **Thư viện:** `numpy`, `scipy` (chỉ `scipy.stats` cho kiểm định), `matplotlib`, `shapely`, `networkx`, `pyyaml`, `pytest`, `ompl`. Hỏi nhóm trước khi thêm thư viện khác.
- **Python 3.10+**, type hints, numpy vector hóa khi có thể. Định danh và docstring tiếng Anh; docstring hàm lõi nêu ý tưởng, bất biến, độ phức tạp. Ghi chú giải thích có thể tiếng Việt.
- **Thư viện dùng chung** là package `sbp` trong `src/` (cài bằng `pip install -e .`). Script chạy được đặt trong `scripts/`, chỉ gọi hàm của `sbp`, không chứa thuật toán.
- **Chữ ký chung** (để mọi người cắm vào được nhau): kiểu dữ liệu trong `src/sbp/core/types.py`. Mọi planner có `__init__(problem, checker, rng, **params)` và `solve(time_budget=None, max_samples=None) -> Result`. Chỉ Khang sửa `types.py`; ai cần thêm trường thì mở PR nhỏ `fix/types-<mo-ta>`, cả nhóm duyệt trong ngày.
- **"Một collision check" = một lần đánh giá một trạng thái.** Mọi planner, kể cả OMPL, đi qua cùng `CollisionChecker` để đếm công bằng. Kiểm tra cạnh vector hóa vẫn đếm như kiểm tra tuần tự dừng ở điểm va chạm đầu tiên.
- **Tái lập:** không dùng `np.random.*` toàn cục hay module `random`; luôn nhận `rng: np.random.Generator` từ ngoài vào. Seed chung `sbp.config.SEED = 2026`; seed từng lần chạy do runner sinh từ (tên instance, chỉ số lần chạy), giống nhau giữa các planner.
- **Unit test** cho mọi thành phần lõi trong `tests/test_<module>.py` (người sở hữu module viết). CI chạy `pytest -q` cho mọi push và PR; test cần OMPL dùng `pytest.importorskip("ompl")`.

**Kết quả và báo cáo**
- Mỗi phần có thư mục `reports/<phần>/`: `tables/*.csv`, `figures/*`, `summary.md`. Script ghi bảng và hình; `summary.md` được dựng bằng script từ `tables/*.csv`, có ngày và mã commit ở đầu.
- **Không bịa số liệu:** mọi con số trong báo cáo phải truy được về một file do script sinh ra. Chưa chạy thì ghi "chưa có".
- Không commit kết quả lớn (`reports/*/raw/`, `*.jsonl`); chỉ commit CSV tổng hợp nhỏ, hình và `summary.md`. Kết quả sinh lại bằng `scripts/run_all.sh`.
- Tách tập instance chỉnh tham số (seed 0–9) và tập báo cáo (seed ≥ 100). Kết luận "A tốt hơn B" phải kèm kiểm định phi tham số.
- Chứng minh và giải thích lý thuyết dài đặt trong `docs/`; báo cáo LaTeX trong `report/` (mỗi người một file trong `report/sections/`).
- Mã tham khảo từ repo công khai: ghi nguồn trong `THIRD_PARTY.md` và comment đầu file, nêu rõ phần tự viết/sửa.

**Git**
- Mỗi người commit bằng tài khoản riêng: `git config user.email` phải trùng email của tài khoản GitHub.
- Không push thẳng vào `main`. Mỗi việc một branch `feat/<tính-năng>`, `docs/report-<mục>`, `fix/<mô-tả>` (đặt theo tính năng / bước làm, không theo tên người); mở Draft PR từ ngày đầu, commit và push mỗi ngày.
- PR cần CI xanh và 1 người khác duyệt (chạy thử trên máy mình, không chỉ đọc; duyệt trong 24 giờ). Merge bằng **"Create a merge commit"** để giữ từng commit và tác giả, rồi xóa branch.
- Cập nhật branch từ `main` bằng `git merge origin/main` (không rebase, không force-push).
- Commit nhỏ, message dạng Conventional Commits: `feat(kdtree): add radius query`, `test(collision): edge touching box corner`, `fix(generators): keep start outside boxes`, `docs(report): problem formulation`. Làm cặp thì thêm `Co-authored-by: Tên <email>`.
- Chỉ sửa thư mục mình sở hữu (`CODEOWNERS`). `requirements.txt`: mỗi thư viện một dòng, xếp chữ cái. `configs/`: mỗi người file YAML riêng. `report/main.tex`: chỉ Kiều Ngân sửa. `report/refs.bib`: ai cũng thêm được.

**Checklist PR**
- [ ] Đạt mục "Xong khi" của mọi task trong branch
- [ ] `pytest -q` xanh trên máy và trên CI
- [ ] Chỉ sửa thư mục mình sở hữu (hoặc đã được chủ sở hữu đồng ý)
- [ ] Không thêm thư viện ngoài danh sách
- [ ] Không có file kết quả lớn, `.venv`, `__pycache__`
- [ ] Docstring có ý tưởng, bất biến, độ phức tạp cho hàm lõi

# informed-rrtstar-asignment

Bài tập lớn môn **Giải thuật Nâng cao (CO5115)**, Chủ đề 1: *Informed & batch sampling-based planning*.

Nhóm tự cài đặt **RRT\*** và **Informed RRT\*** bằng Python, so sánh với **RRT-Connect của OMPL** trên ba lớp môi trường trong R²–R⁴ (tường có khe, vật cản giữa trên bản đồ rộng dần, hộp ngẫu nhiên R³/R⁴). Mỗi planner chạy 100 lần trên mỗi instance; báo cáo success rate, thời gian và số collision check tới lời giải đầu, đường cost–time và optimality gap. Hướng mở rộng: FCITLite và đo tỷ trọng thời gian collision checking.

> README đang ở dạng khung; hướng dẫn tái lập đầy đủ sẽ được hoàn thiện cùng pipeline thí nghiệm.

## Cài đặt

Yêu cầu Python 3.10+.

```bash
python -m venv .venv
source .venv/bin/activate          # Windows: .venv\Scripts\activate
pip install -r requirements.txt
```

**OMPL** (chỉ dùng làm baseline) có Python bindings cho Linux, không có cho Windows native. Trên Windows, chạy phần baseline trong WSL2; `requirements.txt` tự bỏ qua `ompl` khi không phải Linux. Các test cần OMPL sẽ tự bỏ qua nếu chưa cài.

## Chạy test

```bash
pytest -q
```

## Chạy toàn bộ thí nghiệm

```bash
bash scripts/run_all.sh            # sinh lại toàn bộ kết quả, bảng và hình (đang xây dựng)
```

Kết quả thô ghi vào `results/raw/` (không commit); bảng tổng hợp nhỏ ở `results/summary/`.

## Cấu trúc thư mục

```text
sbp/            thư viện chính
  core/         kiểu dữ liệu chung: Box, Problem, Result, Planner
  env/          collision checker, sinh môi trường C1, C2, C3
  ds/           kd-tree và brute-force nearest neighbour
  baselines/    wrapper OMPL (RRTConnect, RRTstar, InformedRRTstar)
  planners/     RRT*, Informed RRT*
  sampling/     informed sampler
bench/          runner thí nghiệm, ablation
analysis/       metric, thống kê, lời giải tối ưu, đồ thị
extensions/     FCITLite, profiling collision checking
configs/        file cấu hình YAML (môi trường, thí nghiệm)
scripts/        script chạy toàn bộ
tests/          unit test (pytest)
results/        kết quả (raw/ không commit, summary/ được commit)
report/         báo cáo LaTeX
```

## Nhóm

| Thành viên | Phụ trách chính |
| --- | --- |
| Bùi Quốc Khang (trưởng nhóm) | Bài toán, môi trường, collision checker, kd-tree, baseline OMPL |
| Hoàng Anh | RRT\*: cài đặt, tính đúng, độ phức tạp, log–log |
| Trọng Anh | Informed RRT\*: sampler, chứng minh, xác suất theo số chiều; mở rộng FCITLite |
| Kiều Ngân | Runner, metric, thống kê, đồ thị, optimality gap, ghép báo cáo |

Nguồn mã tham khảo: [THIRD_PARTY.md](THIRD_PARTY.md).

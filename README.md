# informed-rrtstar-asignment

BTL Informed & batch sampling-based planning (CO5115). Kế hoạch và phân công: [PLAN.md](PLAN.md).

## Cấu trúc

- `src/sbp/` — thư viện dùng chung: kiểu dữ liệu (`core`), môi trường và collision checker (`env`), kd-tree (`ds`), baseline OMPL (`baselines`), RRT\* và Informed RRT\* (`planners`, `sampling`), runner (`bench`), metric và thống kê (`analysis`), FCITLite (`extensions`)
- `scripts/` — script chạy thí nghiệm, ablation, vẽ hình, dựng `summary.md`
- `scripts/check_core_env.py` — kiểm chứng kiểu dữ liệu chung (cận dưới c_min, bất biến của kết quả, lưu JSON) và bộ kiểm tra va chạm (đếm check, sai số của kiểm tra rời rạc), ghi vào `reports/core_env/`; kết quả đọc ở `reports/core_env/summary.md`
- `configs/` — cấu hình YAML (môi trường, thí nghiệm)
- `reports/<phần>/` — kết quả của từng phần: `tables/*.csv`, `figures/`, `summary.md` (sinh bởi script)
- `docs/` — chứng minh và giải thích lý thuyết
- `docs/prove_core_env_step_by_step.md` — giải thích từng bước các chứng minh của `reports/core_env/theory.md` (bài toán, kiểu dữ liệu, bộ kiểm tra va chạm)
- `report/` — báo cáo LaTeX
- `tests/` — unit test (pytest)

## Cài đặt

```bash
python -m venv .venv
source .venv/bin/activate            # Windows: .venv\Scripts\activate
pip install -r requirements.txt
pip install -e .                     # cài package sbp ở chế độ editable
```

OMPL (chỉ dùng làm baseline) có Python bindings cho Linux, không có cho Windows native: trên Windows chạy phần baseline trong WSL2. `requirements.txt` tự bỏ qua `ompl` khi không phải Linux; test cần OMPL sẽ tự bỏ qua nếu chưa cài.

## Chạy

```bash
pytest -q                            # unit test
python scripts/check_core_env.py     # kiểm chứng kiểu dữ liệu chung và collision checker, ghi tables/ (khoảng 30 giây)
python scripts/build_core_env_summary.py   # dựng reports/core_env/summary.md từ tables/*.csv
bash scripts/run_all.sh              # sinh lại toàn bộ kết quả, bảng và hình (đang xây dựng)
```

Mục 1–2 (lý thuyết, chứng minh) của `reports/core_env/summary.md` lấy từ `reports/core_env/theory.md`; mục 6–7 từ `reports/core_env/proposals.md` (viết tay).

Mã tham khảo từ bên thứ ba: [THIRD_PARTY.md](THIRD_PARTY.md).

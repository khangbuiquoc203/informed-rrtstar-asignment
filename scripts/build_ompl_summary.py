"""Build reports/ompl/summary.md from reports/ompl/tables/*.csv.

Every number in the generated sections (0, 3) is read from a CSV written by
scripts/check_ompl.py (run on Linux/WSL, where OMPL's Python package exists), from that
script's configuration constants, or from the OMPL version pinned in the CI workflow.
Sections 1–2 are copied verbatim from reports/ompl/theory.md.

Usage:
    python scripts/build_ompl_summary.py
"""

from __future__ import annotations

import re

import check_ompl as C
from _summary import Part, md_table
from sbp import config

P = Part("ompl", "`scripts/check_ompl.py` (Linux/WSL)")


def pinned_ompl() -> str:
    wf = (config.ROOT / ".github" / "workflows" / "tests.yml").read_text(encoding="utf-8")
    m = re.search(r"ompl==([0-9.]+)", wf)
    return m.group(1) if m else "không rõ"


def section0(bias: list[dict]) -> str:
    problems = sorted({r["problem"] for r in bias})
    return f"""## 0. Cấu hình

Nguồn: hằng số của `scripts/check_ompl.py`, cột của `tables/*.csv`, phiên bản OMPL ghim trong `.github/workflows/tests.yml`; mã trong `src/sbp/baselines/ompl_planners.py`.

- OMPL {pinned_ompl()} (gói Python `ompl`, chỉ có cho Linux; chạy trên WSL2). Job `ompl` của CI cài đúng phiên bản này và chạy `tests/test_ompl_wrapper.py` với `SBP_REQUIRE_OMPL=1`, nên test không được bỏ qua âm thầm.
- Planner: {", ".join(C.PLANNERS)}; instance: {", ".join(f"`{p}`" for p in problems)}; seed {", ".join(str(s) for s in C.SEEDS)}; ngân sách {C.BUDGET:g} s mỗi lần chạy. δ của từng lớp lấy từ `configs/envs.yaml`.
- Mỗi lần chạy dùng một `CollisionChecker` mới; số check là phần tăng của bộ đếm trong `solve` (Mệnh đề 1)."""


def claims_section(claims: list[dict]) -> str:
    rows = [[c["claim"], c["description"], c["runs"], c["passed"],
             "đạt" if c["runs"] == c["passed"] else "**KHÔNG ĐẠT**"] for c in claims]
    ok = sum(c["runs"] == c["passed"] for c in claims)
    return f"""### 3.1 Mệnh đề 1, Nhận xét 1–2, Hệ quả 1: các claim kiểm trên lần chạy thật

Nguồn: `tables/fairness_claims.csv`.

{md_table(["claim", "nội dung", "số lần chạy", "đạt", "kết luận"], rows)}

- {ok}/{len(claims)} claim đạt trên mọi lần chạy.
- P1, P2 kiểm Mệnh đề 1: mỗi lần OMPL gọi state callback hoặc motion validator được ghi lại; số check của mỗi lần kiểm cạnh được đếm lại bằng một checker riêng quét tuần tự từng điểm, không đọc bộ đếm đang được kiểm. Một checker cộng sai (luôn cộng `k`) làm P1 thất bại ở mọi lần chạy.
- P3 kiểm Nhận xét 1 (check thừa của cây đích trong RRT-Connect).
- P4 kiểm Hệ quả 1: mọi lời giải chính xác được kiểm lại bằng một checker mới, và hai đầu mút đúng bằng start, goal.
- P5 kiểm Nhận xét 2 (cùng seed, cùng kết quả, trong một tiến trình).
- P6 là đối chứng âm: một motion validator bỏ qua vật cản phải bị phát hiện.
- P7: instance vô nghiệm được báo thất bại."""


def bias_section(bias: list[dict]) -> str:
    rows = [[r["problem"], r["seed"], r["checks_shared"], r["checks_default"], r["ratio"],
             "có" if r["same_path"] == "True" else "**không**"] for r in bias]
    ratios = [float(r["ratio"]) for r in bias]
    same = sum(r["same_path"] == "True" for r in bias)
    return f"""### 3.2 Mệnh đề 2: validator chung và validator mặc định của OMPL

Nguồn: `tables/count_bias.csv`. RRT-Connect, cùng seed, chạy hai lần: với validator chung (kiểm tuần tự) và với `DiscreteMotionValidator` mặc định của OMPL (cùng độ phân giải δ). Cả hai lần đều đếm qua cùng state callback.

{md_table(["instance", "seed", "check, validator chung", "check, validator mặc định", "tỷ số", "cùng đường"], rows)}

- Cùng đường ở {same}/{len(bias)} lần chạy, đúng như Mệnh đề 2(b).
- Validator chung tốn {min(ratios):.3f}–{max(ratios):.3f} lần số check của validator mặc định. Theo Mệnh đề 2(b)–(c), hai lần chạy dựng cùng cây nên phần chênh chỉ có thể nằm ở các cạnh bị từ chối; bảng chỉ đo tổng và việc hai đường trùng nhau, không đo riêng từng cạnh. Nó đo ảnh hưởng của *thứ tự kiểm*, không phải của thuật toán, nên nếu báo số check của OMPL với validator mặc định thì OMPL được lợi một hệ số cỡ này."""


SECTION4 = """## 4. Bàn giao cho runner

```python
from sbp.baselines.ompl_planners import NAMES, OMPLPlanner   # import được cả khi không có OMPL
from sbp.env.collision import CollisionChecker

chk = CollisionChecker(p, delta[p.meta["cls"]])               # checker mới cho mỗi lần chạy
planner = OMPLPlanner(p, chk, rng, name="RRTConnect")         # tạo planner mới cần OMPL (Linux/WSL)
res = planner.solve(time_budget=10.0)                         # RRTConnect bắt buộc có time_budget
res = OMPLPlanner(p, chk2, rng2, name="RRTstar").solve(time_budget=10.0, max_samples=5000)
```

- `Result.planner` là `"OMPL-RRTConnect"`, `"OMPL-RRTstar"`, `"OMPL-InformedRRTstar"`; không trùng tên với planner của nhóm.
- `Result.seed` là seed đưa cho OMPL (rút từ `rng`); runner ghi seed của lần chạy riêng của mình vào JSONL như với mọi planner.
- `n_samples = -1` với RRT-Connect, ở `Result` và ở dòng trace (quy ước của `check_result`); phần thống kê không vẽ RRT-Connect theo trục số mẫu.
- Thời gian của OMPL gồm một lần gọi hàm dừng bằng Python mỗi vòng lặp (Mệnh đề 3): RRT\\* và Informed RRT\\* đọc thêm `bestCost()` để ghi trace, RRT-Connect chỉ đọc đồng hồ. `t_first` của RRT-Connect đo ngay khi `solve` trả về, không gồm thời gian chép đường và cây ra.
- Chỉ dùng RRT-Connect làm baseline chính; RRT\\* và Informed RRT\\* của OMPL dùng để đối chiếu.
- Tham số OMPL nhận được: `range` (`OMPLPlanner(..., range=5.0)`); tên khác báo `ValueError`. Bước thực tế ghi ở `extra["range"]`.
- Trên máy không có OMPL, `OMPLPlanner(...)` báo `ImportError` có hướng dẫn cài; runner ghi lỗi vào trường `error` của lần chạy đó rồi chạy tiếp, còn `scripts/run_all.sh` dừng với thông báo trước thí nghiệm chính.
- Chạy lại (trên Linux/WSL): `python scripts/check_ompl.py`, rồi `python scripts/build_ompl_summary.py` (chạy được trên mọi máy, chỉ đọc CSV)."""

SECTION5 = """## 5. Giới hạn

- **Chi phí của hàm dừng bằng Python chưa được đo trong bảng.** Nó chạy ở mỗi vòng lặp của cả ba planner, nên thời gian và số vòng lặp đạt được trong một ngân sách thời gian đều thấp hơn OMPL chạy thuần C++. Với RRT-Connect, hàm này chỉ đọc đồng hồ, nhỏ so với các lần gọi Python của mỗi lần kiểm trạng thái và kiểm cạnh mà mọi planner trong bài đều chịu; với RRT\\* nó đọc thêm `bestCost()`.
- **Các khẳng định về bên trong OMPL** (thứ tự kiểm của validator mặc định, chiều kiểm cạnh của cây đích, cơ chế seed) đọc từ mã nguồn OMPL và được đối chiếu bằng các claim ở mục 3.1. Đó là kiểm chứng trên các lần chạy đã thử, không phải chứng minh.
- **Tái lập được kiểm trên cùng một máy**: trong một tiến trình (P5) và giữa các tiến trình (`tests/test_ompl_wrapper.py`, cả ba planner chạy qua runner). Giữa hai nền tảng khác nhau chưa kiểm.
- **Mục 3.2 có ít lần chạy** ({n_inst} instance × {n_seed} seed). Tỷ số ở đó là minh họa cho Mệnh đề 2(c), không phải ước lượng cho toàn bộ thí nghiệm.
- **RRT\\* với ngân sách thời gian không tái lập được** (số vòng lặp phụ thuộc tốc độ máy). Muốn tái lập thì dùng `max_samples`."""

REFS = """## 6. Tài liệu tham khảo

- J. J. Kuffner, S. M. LaValle. RRT-Connect: An efficient approach to single-query path planning. *ICRA*, 2000.
- I. A. Şucan, M. Moll, L. E. Kavraki. The Open Motion Planning Library. *IEEE Robotics & Automation Magazine* 19(4), 2012.
- S. Karaman, E. Frazzoli. Sampling-based algorithms for optimal motion planning. *International Journal of Robotics Research* 30(7), 2011.
- J. D. Gammell, S. S. Srinivasa, T. D. Barfoot. Informed RRT\\*: Optimal sampling-based path planning focused via direct sampling of an admissible ellipsoidal heuristic. *IROS*, 2014."""


def main() -> None:
    claims, bias = P.read("fairness_claims.csv"), P.read("count_bias.csv")
    head = P.header("Baseline OMPL: đếm collision check công bằng", "build_ompl_summary.py",
                    "0, 3", "1–2 (lập luận)")
    sec3 = "## 3. Kiểm chứng số\n\n" + claims_section(claims) + "\n\n" + bias_section(bias)
    sec5 = SECTION5.format(n_inst=len({r['problem'] for r in bias}), n_seed=len({r['seed'] for r in bias}))
    P.write([head, section0(bias), P.theory(), sec3, SECTION4, sec5, REFS])


if __name__ == "__main__":
    main()

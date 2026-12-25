# Baseline OMPL: đếm collision check công bằng — 2026-12-25, commit 0504a15

> Mọi con số ở mục 0, 3 được sinh bởi `scripts/build_ompl_summary.py` từ `reports/ompl/tables/*.csv` (do `scripts/check_ompl.py` (Linux/WSL) tạo ra). Mục 1–2 (lập luận) viết tay ở `reports/ompl/theory.md`.

## 0. Cấu hình

Nguồn: hằng số của `scripts/check_ompl.py`, cột của `tables/*.csv`, phiên bản OMPL ghim trong `.github/workflows/tests.yml`; mã trong `src/sbp/baselines/ompl_planners.py`.

- OMPL 2.0.3 (gói Python `ompl`, chỉ có cho Linux; chạy trên WSL2). Job `ompl` của CI cài đúng phiên bản này và chạy `tests/test_ompl_wrapper.py` với `SBP_REQUIRE_OMPL=1`, nên test không được bỏ qua âm thầm.
- Planner: RRTConnect, RRTstar, InformedRRTstar; instance: `C1_gap0.03_s100`, `C2_w1_s100`, `C3_d3_s100`, `C3_d4_s100`; seed 1, 2; ngân sách 1 s mỗi lần chạy. δ của từng lớp lấy từ `configs/envs.yaml`.
- Mỗi lần chạy dùng một `CollisionChecker` mới; số check là phần tăng của bộ đếm trong `solve` (Mệnh đề 1).

## 1. Đếm collision check công bằng với OMPL (→ báo cáo: thiết kế thí nghiệm, baseline)

> Phần 1–2 viết tay (`reports/ompl/theory.md`), chỉ chứa lập luận; không có con số thực nghiệm. Kết quả đo ở mục 3 (sinh từ `reports/ompl/tables/*.csv`, do `scripts/check_ompl.py` tạo ra). Các khẳng định về bên trong OMPL được đánh dấu **[mã OMPL]**: nhóm đọc từ mã nguồn OMPL và đối chiếu bằng phép đo, không chứng minh.

**Bối cảnh.** Đề yêu cầu so số collision check giữa planner tự viết và RRT-Connect của OMPL. Quy ước chung của nhóm: một check là một lần đánh giá một trạng thái (`n_state_checks += 1`), và một cạnh `a → b` được kiểm bằng `CollisionChecker.is_motion_valid`: các điểm `p_i = (1 − i/k)·a + (i/k)·b`, `i = 1, …, k`, `k = ⌈‖b − a‖/δ⌉`, kiểm lần lượt và dừng ở điểm va chạm đầu tiên (`reports/core_env/theory.md`, Mệnh đề 9).

OMPL hỏi tính hợp lệ qua đúng hai cửa **[mã OMPL]**: `SpaceInformation::isValid(s)` (gọi *state validity checker*) và `SpaceInformation::checkMotion(s1, s2)` (gọi *motion validator*). `OMPLPlanner` (`src/sbp/baselines/ompl_planners.py`) nối cả hai cửa vào cùng một `CollisionChecker`:

- state validity checker: `lambda s: checker.is_state_valid(s)`;
- motion validator: lớp `_SharedMotionValidator` với `checkMotion(s1, s2) = checker.is_motion_valid(s1, s2)`. Dạng nạp chồng `checkMotion(s1, s2, lastValid)` ném `NotImplementedError`, nên nếu planner nào dùng nó thì lần chạy báo lỗi thay vì kiểm mà không đếm.

**Mệnh đề 1 (đồng nhất thức đếm).** Trong một lần `solve`, gọi `N_cb` là số lần OMPL gọi state validity checker, `M` là số lần gọi `checkMotion`, và `s_j` là số trạng thái `is_motion_valid` đánh giá ở lần gọi thứ `j`. Khi đó phần tăng của hai bộ đếm trong lần `solve` là

```
Δn_state_checks  = N_cb + Σ_{j=1}^{M} s_j,       Δn_motion_checks = M.
```

*Chứng minh.* Bộ đếm của `CollisionChecker` chỉ đổi trong ba hàm: `is_state_valid` cộng 1 vào `n_state_checks`; `is_motion_valid` cộng số trạng thái đã đánh giá vào `n_state_checks` và 1 vào `n_motion_checks`; `is_motion_valid_batch` tương đương các lần gọi đơn (core_env, Mệnh đề 9). Trong `solve`, chỉ có hai hàm gọi lại kể trên gọi vào checker, và chúng gọi `is_state_valid` đúng một lần, `is_motion_valid` đúng một lần cho mỗi lần OMPL hỏi. Hàm dừng (`PlannerTerminationCondition`) chỉ *đọc* `n_state_checks` để ghi trace. `Result` ghi hiệu của bộ đếm giữa đầu và cuối `solve`, nên các lần dùng checker trước đó không bị tính vào. ∎

Hệ quả: số check của OMPL và của planner nhóm cùng một định nghĩa, cùng lưới điểm trên mỗi cạnh, cùng quy tắc dừng sớm. Hai planner khác nhau ở số cạnh và độ dài cạnh chúng yêu cầu kiểm, tức ở thuật toán, chứ không ở cách đếm. Mệnh đề 1 được kiểm trên mọi lần chạy ở mục 3.1 (claim P1, P2), bằng cách ghi lại từng lần gọi của OMPL; số check của mỗi lần kiểm cạnh được đếm lại độc lập bằng một checker riêng, quét tuần tự từng điểm `p_1, …, p_k` và dừng ở điểm không hợp lệ đầu tiên, rồi cộng với số lần gọi state callback và so với bộ đếm.

**Mệnh đề 2 (vì sao không dùng validator mặc định của OMPL).** Validator mặc định `DiscreteMotionValidator`, với độ phân giải đặt bằng `δ / (đường kính không gian)`, kiểm cùng tập điểm `{p_1, …, p_k}` như `is_motion_valid` nhưng theo thứ tự khác **[mã OMPL]**: `p_k = s2` trước, rồi các điểm trong theo kiểu chia đôi (giữa đoạn trước, rồi giữa từng nửa, …). Khi đó:

- (a) hai validator cho cùng kết quả chấp nhận/từ chối trên mọi cạnh, trừ các trường hợp có xác suất 0 với mẫu liên tục (một điểm lưới nằm trong sai số làm tròn của mặt hộp, hoặc `‖b − a‖/δ` nằm trong sai số làm tròn của một số nguyên, làm hai bên chọn `k` khác nhau);
- (b) do đó, với cùng seed, OMPL dựng cùng một cây và trả về cùng một đường với cả hai validator;
- (c) số check bằng nhau trên mọi cạnh được chấp nhận (cả hai đánh giá đủ `k` điểm) và thường khác nhau trên cạnh bị từ chối: kiểm tuần tự tốn `j` check với `j` là chỉ số va chạm đầu tiên, còn chia đôi dừng ở điểm va chạm đầu tiên nó gặp theo thứ tự của nó. Một cạnh bị chặn ở giữa bị chia đôi phát hiện sau khoảng 2 check, trong khi kiểm tuần tự cần khoảng `k/2` check.

*Chứng minh.* (a) Một cạnh được chấp nhận khi và chỉ khi mọi điểm trong tập được kiểm đều hợp lệ; kết quả không phụ thuộc thứ tự kiểm. Hai tập điểm trùng nhau trên số thực khi hai bên dùng cùng `k`: OMPL tính số đoạn bằng `⌈‖b − a‖ / (phân số · đường kính)⌉`, với phân số đặt bằng `δ / đường kính`, nên cho `⌈‖b − a‖/δ⌉` trừ khi phép chia rơi vào sai số làm tròn của một số nguyên. (b) Diễn tiến của planner (các mẫu rút từ RNG, các nhánh `if`) chỉ phụ thuộc vào RNG và vào giá trị Boolean trả về từ hai cửa kiểm. RNG như nhau với cùng seed. Cửa trạng thái là cùng một hàm, cửa cạnh cho cùng kết quả theo (a), nên mọi bước trùng nhau. (c) Theo định nghĩa hai thứ tự kiểm. ∎

Vậy dùng validator mặc định không đổi đường đi của OMPL, chỉ làm OMPL **rẻ hơn** trên các cạnh bị chặn, vì một thứ tự kiểm mà planner nhóm không dùng. Sai khác đó là của chính sách kiểm cạnh, không phải của thuật toán, nên bài dùng validator chung. Mục 3.2 đo độ lớn sai khác này (bảng `count_bias.csv`, `checks_default` là số check khi chạy OMPL với validator mặc định thật của nó, đi qua cùng state callback để đếm). Chính sách chia đôi cũng áp dụng được cho planner nhóm; đó là một hướng tối ưu riêng, ngoài phạm vi so sánh này.

**Nhận xét 1 (một check thừa mỗi bước của cây đích trong RRT-Connect).** **[mã OMPL]** Khi mở rộng cây gốc ở goal, RRT-Connect gọi `isValid(s_mới)` rồi `checkMotion(s_mới, s_gần)`, tức kiểm cạnh theo chiều *từ* trạng thái mới *về* đỉnh của cây. Với validator kiểm tuần tự (không kiểm điểm đầu, có kiểm điểm cuối), trạng thái mới được kiểm bởi `isValid`, còn điểm cuối `s_gần` (đã hợp lệ vì đã ở trong cây) bị kiểm lại một lần. Validator mặc định cũng kiểm `s2 = s_gần` trước, nên check thừa này có ở cả hai cấu hình, không làm lệch phép so ở Mệnh đề 2. Tổng số check thừa không quá số lần kiểm cạnh của cây đích, nên không quá `Δn_motion_checks`. Nhóm giữ nguyên hành vi này vì đó là thuật toán của OMPL, và đếm đúng như nó xảy ra. Claim P3 ở mục 3.1 kiểm hệ quả quan sát được: mỗi trạng thái đi qua state callback trong lúc chạy là trạng thái mới của lần kiểm cạnh ngay sau, hoặc là trạng thái không hợp lệ (khi đó `&&` dừng sớm và không kiểm cạnh).

**Hệ quả 1 (đường OMPL nằm trong phạm vi của core_env, Hệ quả 2).** Mọi cạnh của đường OMPL trả về đã được `is_motion_valid` chấp nhận, có thể theo chiều ngược. Cạnh của cây gốc ở start được kiểm theo chiều `cha → con`. Cạnh của cây đích được kiểm theo chiều `con → cha`. Cạnh nối hai cây được kiểm khi nối. Kiểm theo chiều ngược đánh giá các điểm `p_0, …, p_{k−1}` thay vì `p_1, …, p_k`, tức cùng lưới điểm trên số thực (máy có thể làm tròn khác nhau ở bit cuối), chỉ khác ở điểm đầu mút, mà hai đầu mút đều là đỉnh đã hợp lệ. Vậy mọi điểm lưới `p_0, …, p_k` của mỗi cạnh thuộc `X_free`, đúng giả thiết của core_env Mệnh đề 8(b). Do đó cận dưới `c ≥ c*_{δ/2}` của Hệ quả 2(ii) áp dụng cho cả đường OMPL. Claim P4 (mục 3.1) kiểm lại mọi đường OMPL bằng một checker mới.

## 2. Tái lập, đường cost–time và quy ước `Result`

**Nhận xét 2 (seed; kiểm chứng số, không chứng minh).** OMPL có một bộ sinh seed dùng chung cho cả tiến trình. `solve` rút `seed ∈ [1, 2^31)` từ `rng` được truyền vào và gọi `ompl.util.RNG.setSeed(seed)` trước khi tạo bất kỳ đối tượng OMPL nào có RNG riêng. Nếu mỗi RNG tạo sau đó nhận seed tất định từ bộ sinh này **[mã OMPL]**, thì theo lập luận của Mệnh đề 2(b), hai lần `solve` với cùng trạng thái `rng` trên cùng bài toán cho cùng cây, cùng đường và cùng số check, với điều kiện điểm dừng không phụ thuộc thời gian:

- RRT-Connect dừng ở lời giải đầu tiên, nên nếu tìm được trước khi hết `time_budget` thì kết quả không phụ thuộc tốc độ máy;
- RRT\* và Informed RRT\* với `max_samples` dừng sau đúng `max_samples` vòng lặp; với `time_budget`, số vòng lặp phụ thuộc tốc độ máy nên không tái lập được.

Claim P5 (mục 3.1) kiểm điều này cho RRT-Connect trong một tiến trình; `test_same_seed_same_result_in_another_process` (`tests/test_ompl_wrapper.py`) kiểm cho cả ba planner khi mỗi lần chạy là một tiến trình riêng.

**Mệnh đề 3 (trace qua hàm dừng).** OMPL gọi hàm dừng một lần trước vòng lặp đầu tiên và một lần trước mỗi vòng lặp tiếp theo **[mã OMPL]**, nên số lần gọi bằng số vòng lặp cộng 1. Với RRT\* và Informed RRT\*, mỗi lần gọi đọc `bestCost()` và thêm một dòng `(t, n_samples, n_state_checks, cost)` khi chi phí giảm ngặt. Khi đó:

- (a) chi phí trong trace giảm ngặt, và mỗi dòng ghi đúng chi phí tốt nhất sau `n_samples` vòng lặp;
- (b) một cải thiện xảy ra trong vòng lặp thứ `i` được ghi ở lần gọi ngay sau vòng lặp đó, kể cả vòng lặp cuối, vì lần gọi trả về "dừng" vẫn đọc `bestCost()` trước. Thời điểm và số check của dòng trễ hơn thời điểm thật của cải thiện không quá một vòng lặp, nên `t_first` và `checks_first` là cận trên, sai không quá chi phí của một vòng lặp;
- (c) dòng cuối được đặt chi phí bằng `cost`, độ dài Euclid của đường trả về. Với `PathLengthOptimizationObjective`, chi phí OMPL là tổng khoảng cách Euclid giữa các trạng thái liên tiếp **[mã OMPL]**, nên hai giá trị chỉ khác nhau ở sai số làm tròn của phép cộng. Nếu sau khi thay, dòng cuối không còn nhỏ hơn ngặt dòng trước, thì dòng trước bị bỏ. Kết quả thỏa bất biến I2 của core_env (trace giảm ngặt, dòng cuối bằng `cost`) với điều kiện sai số làm tròn nhỏ hơn bước giảm giữa hai dòng cuối. `check_result` kiểm I2 trên mọi `Result`.

*Chứng minh.* (a) Theo quy tắc thêm dòng; `bestCost()` là chi phí tốt nhất hiện có. (b) Mỗi vòng lặp được theo sau bởi một lần gọi hàm dừng. (c) Đã nêu. ∎

Hàm dừng chạy trong Python ở mỗi vòng lặp của cả ba planner (với RRT-Connect nó chỉ đọc đồng hồ, không đọc `bestCost()`), nên làm OMPL chậm đi; chi phí này nằm trong thời gian đo của OMPL, cộng thêm vào chi phí gọi Python ở mỗi lần kiểm trạng thái và kiểm cạnh. Các bảng của phần này không đo chi phí đó (xem mục 5).

**Quy ước `Result` của `OMPLPlanner`.**

| Trường | Giá trị |
|---|---|
| `planner` | `"OMPL-" + name` (`OMPL-RRTConnect`, `OMPL-RRTstar`, `OMPL-InformedRRTstar`), để RRT\* của OMPL không bị nhầm với RRT\* của nhóm |
| `success` | chỉ khi OMPL có lời giải **chính xác**; lời giải xấp xỉ tính là thất bại |
| `path`, `cost` | đường thô của OMPL (không làm mượt), hai đầu mút được đặt đúng bằng start, goal khi lệch không quá `1e-6`; `cost` = độ dài Euclid |
| `n_samples` | RRT\*, Informed RRT\*: số vòng lặp (mỗi vòng một mẫu); RRT-Connect: `-1` (OMPL không công bố số vòng lặp) |
| `n_nodes` | số đỉnh trong `PlannerData` sau khi chạy (cả hai cây với RRT-Connect) |
| `trace` | RRT-Connect: một dòng `(t, −1, n_state_checks, cost)` với `t` đo ngay khi `solve` của OMPL trả về, trước khi chép đường và cây ra (nên `t_first < time_total`); RRT\*: Mệnh đề 3 |
| `seed` | seed đưa cho OMPL (cũng ở `extra["ompl_seed"]`); runner giữ seed của lần chạy riêng |
| `extra["range"]` | bước mở rộng thực tế; mặc định của OMPL (0) nghĩa là OMPL tự chọn theo kích thước không gian |

## 3. Kiểm chứng số

### 3.1 Mệnh đề 1, Nhận xét 1–2, Hệ quả 1: các claim kiểm trên lần chạy thật

Nguồn: `tables/fairness_claims.csv`.

| claim | nội dung | số lần chạy | đạt | kết luận |
|---|---|---|---|---|
| P1 | n_state_checks = state-callback checks + checks inside motion checks | 24 | 24 | đạt |
| P2 | n_motion_checks = motion checks requested by OMPL | 24 | 24 | đạt |
| P3 | state-callback states are new states of the next motion check, or invalid | 24 | 24 | đạt |
| P4 | exact solutions valid for a fresh checker, exact start and goal | 24 | 24 | đạt |
| P5 | RRT-Connect: same seed, same path and counts (one process) | 4 | 4 | đạt |
| P6 | negative control: obstacle-blind motion check detected | 4 | 4 | đạt |
| P7 | infeasible instance reported as failure | 1 | 1 | đạt |

- 7/7 claim đạt trên mọi lần chạy.
- P1, P2 kiểm Mệnh đề 1: mỗi lần OMPL gọi state callback hoặc motion validator được ghi lại; số check của mỗi lần kiểm cạnh được đếm lại bằng một checker riêng quét tuần tự từng điểm, không đọc bộ đếm đang được kiểm. Một checker cộng sai (luôn cộng `k`) làm P1 thất bại ở mọi lần chạy.
- P3 kiểm Nhận xét 1 (check thừa của cây đích trong RRT-Connect).
- P4 kiểm Hệ quả 1: mọi lời giải chính xác được kiểm lại bằng một checker mới, và hai đầu mút đúng bằng start, goal.
- P5 kiểm Nhận xét 2 (cùng seed, cùng kết quả, trong một tiến trình).
- P6 là đối chứng âm: một motion validator bỏ qua vật cản phải bị phát hiện.
- P7: instance vô nghiệm được báo thất bại.

### 3.2 Mệnh đề 2: validator chung và validator mặc định của OMPL

Nguồn: `tables/count_bias.csv`. RRT-Connect, cùng seed, chạy hai lần: với validator chung (kiểm tuần tự) và với `DiscreteMotionValidator` mặc định của OMPL (cùng độ phân giải δ). Cả hai lần đều đếm qua cùng state callback.

| instance | seed | check, validator chung | check, validator mặc định | tỷ số | cùng đường |
|---|---|---|---|---|---|
| C1_gap0.03_s100 | 1 | 2507 | 1505 | 1.666 | có |
| C1_gap0.03_s100 | 2 | 3891 | 1922 | 2.024 | có |
| C2_w1_s100 | 1 | 160 | 157 | 1.019 | có |
| C2_w1_s100 | 2 | 370 | 324 | 1.142 | có |
| C3_d3_s100 | 1 | 1007 | 715 | 1.408 | có |
| C3_d3_s100 | 2 | 509 | 411 | 1.238 | có |
| C3_d4_s100 | 1 | 580 | 320 | 1.812 | có |
| C3_d4_s100 | 2 | 964 | 684 | 1.409 | có |

- Cùng đường ở 8/8 lần chạy, đúng như Mệnh đề 2(b).
- Validator chung tốn 1.019–2.024 lần số check của validator mặc định. Theo Mệnh đề 2(b)–(c), hai lần chạy dựng cùng cây nên phần chênh chỉ có thể nằm ở các cạnh bị từ chối; bảng chỉ đo tổng và việc hai đường trùng nhau, không đo riêng từng cạnh. Nó đo ảnh hưởng của *thứ tự kiểm*, không phải của thuật toán, nên nếu báo số check của OMPL với validator mặc định thì OMPL được lợi một hệ số cỡ này.

## 4. Bàn giao cho runner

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
- Thời gian của OMPL gồm một lần gọi hàm dừng bằng Python mỗi vòng lặp (Mệnh đề 3): RRT\* và Informed RRT\* đọc thêm `bestCost()` để ghi trace, RRT-Connect chỉ đọc đồng hồ. `t_first` của RRT-Connect đo ngay khi `solve` trả về, không gồm thời gian chép đường và cây ra.
- Chỉ dùng RRT-Connect làm baseline chính; RRT\* và Informed RRT\* của OMPL dùng để đối chiếu.
- Tham số OMPL nhận được: `range` (`OMPLPlanner(..., range=5.0)`); tên khác báo `ValueError`. Bước thực tế ghi ở `extra["range"]`.
- Trên máy không có OMPL, `OMPLPlanner(...)` báo `ImportError` có hướng dẫn cài; runner ghi lỗi vào trường `error` của lần chạy đó rồi chạy tiếp, còn `scripts/run_all.sh` dừng với thông báo trước thí nghiệm chính.
- Chạy lại (trên Linux/WSL): `python scripts/check_ompl.py`, rồi `python scripts/build_ompl_summary.py` (chạy được trên mọi máy, chỉ đọc CSV).

## 5. Giới hạn

- **Chi phí của hàm dừng bằng Python chưa được đo trong bảng.** Nó chạy ở mỗi vòng lặp của cả ba planner, nên thời gian và số vòng lặp đạt được trong một ngân sách thời gian đều thấp hơn OMPL chạy thuần C++. Với RRT-Connect, hàm này chỉ đọc đồng hồ, nhỏ so với các lần gọi Python của mỗi lần kiểm trạng thái và kiểm cạnh mà mọi planner trong bài đều chịu; với RRT\* nó đọc thêm `bestCost()`.
- **Các khẳng định về bên trong OMPL** (thứ tự kiểm của validator mặc định, chiều kiểm cạnh của cây đích, cơ chế seed) đọc từ mã nguồn OMPL và được đối chiếu bằng các claim ở mục 3.1. Đó là kiểm chứng trên các lần chạy đã thử, không phải chứng minh.
- **Tái lập được kiểm trên cùng một máy**: trong một tiến trình (P5) và giữa các tiến trình (`tests/test_ompl_wrapper.py`, cả ba planner chạy qua runner). Giữa hai nền tảng khác nhau chưa kiểm.
- **Mục 3.2 có ít lần chạy** (4 instance × 2 seed). Tỷ số ở đó là minh họa cho Mệnh đề 2(c), không phải ước lượng cho toàn bộ thí nghiệm.
- **RRT\* với ngân sách thời gian không tái lập được** (số vòng lặp phụ thuộc tốc độ máy). Muốn tái lập thì dùng `max_samples`.

## 6. Tài liệu tham khảo

- J. J. Kuffner, S. M. LaValle. RRT-Connect: An efficient approach to single-query path planning. *ICRA*, 2000.
- I. A. Şucan, M. Moll, L. E. Kavraki. The Open Motion Planning Library. *IEEE Robotics & Automation Magazine* 19(4), 2012.
- S. Karaman, E. Frazzoli. Sampling-based algorithms for optimal motion planning. *International Journal of Robotics Research* 30(7), 2011.
- J. D. Gammell, S. S. Srinivasa, T. D. Barfoot. Informed RRT\*: Optimal sampling-based path planning focused via direct sampling of an admissible ellipsoidal heuristic. *IROS*, 2014.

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

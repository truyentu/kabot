# Checkpoint: `B21-DEBT02-OVERLAP-RESTART-ADAPTIVE-RAMP` (`R3` — Consolidated `--no-ff` on `repo-controller-app main @ 8c20da03`)

- **Trạng thái:** `CONSOLIDATED_ON_MAIN` *(đã ký duyệt chính thức Human Safety Review `R3 Simulation` ngày 2026-12-09, hợp nhất `--no-ff` vào `repo-controller-app main @ 8c20da03` và xác minh trọn vẹn trực tiếp trên root; `0` xóa file, `0` push remote, giữ nguyên `PENDING_LINUX_HW`)*
- **Ngày hoàn tất / hợp nhất:** 2026-12-09
- **Risk Tier:** `R3` (Non-RT motion overlap-restart trajectory planner dưới `SafetyShield`; giữ nguyên 100% `VerifyFullRtShieldN` & `SafetyShield`; **đã ký duyệt Human Safety Review `R3 Simulation` trước merge vào `repo-controller-app main`**)
- **Mục nợ xử lý:** `B21-DEBT-02` (`BuildSeamOverlapRestartPlan` bị `SAFETY_REJECTED` ở `halted_step >= 3990` / cầu nâng interpass + flake `sleep(160 ms)` tại `tests/test_spline_cell_ipc_and_debt01.cpp:201`) — **`CLOSED_ON_CONSOLIDATED_MAIN`**
- **Worktree / Nhánh đích (bảo toàn chỉ-đọc, 0 xóa):** `debug_output/B21-DEBT02-RESTART/app-restart-wt`, nhánh `debt/b21-overlap-restart-adaptive`
- **Commit cục bộ nhánh feature:** `1a44c8f61c21cfa14c7429dd488a9c47f2b85a12` (`1a44c8f6`, parent `b63cb52594f242d14e78f12550b11739c430c8f6`)
- **Commit hợp nhất `--no-ff` trên root `repo-controller-app main`:** `8c20da03e002f243e34d1433bcf37110c9d92c42` (`8c20da03`, parents `b63cb525` + `1a44c8f6`, `3 files changed, 404 insertions(+), 20 deletions(-)`, `DIFF_CHECK_RC = 0`, `dirty = 0`)
- **Remote / Xóa file / HW:** `0` push remote, `0` xóa file, giữ nguyên **`PENDING_LINUX_HW`**.

---

## 1. Phạm vi thay đổi thực tế (100% đúng Scope Fence)

Chỉ sửa đúng **3 tệp** trong `repo-controller-app` (`git diff --cached --check`: `0` lỗi; `0` sửa `.hpp`, `VerifyFullRtShieldN`, `SafetyShield.*`, `RtCycle.*`, `CMakeLists.txt`, 8 sibling repos, 9 file niêm phong, `ADR-001..011`):

| Tệp (`repo-controller-app`) | Diff (`+ / -`) | Tổng dòng | Vai trò & bất biến |
|---|---|---|---|
| `src/planning/SplineMultiPassAndRestartPlanner.cpp` | **`+86 / -18` (`PROD_DIFF = 104 <= 150 L`)** | **`488 L <= 490 L <= 500 L`** | Nâng cấp `BuildSeamOverlapRestartPlan`; giữ nguyên 100% `VerifyFullRtShieldN` (`L66-92`), `CheckTrajectoryWorkspaceZones`, `SplineMultiPassAndRestartPlanner.hpp` (`94 L`) |
| `tests/test_spline_multipass_restart.cpp` | `+298 / -0` | `516 L` | Bổ sung bộ test `R3` 4 nhóm (Unit / Property / Fuzz 2,000 / Timing); giữ nguyên 100% lines `1-218` gốc |
| `tests/test_spline_cell_ipc_and_debt01.cpp` | `+20 / -2` | `286 L` | Ổn định dừng giữa Pass 1 (`arc_seen`, `current_segment == 1`, `GET_JOINT_POSITIONS` `qd11 <= 1e-6` settle trước `STOP_JOB`); `0` xóa/nới assertion cũ |

---

## 2. Nguyên nhân gốc & giải pháp kỹ thuật (Zero Loosening of `SafetyShield`)

1. **Nguyên nhân toán học đã cô lập trước khi sửa:**
   - Hằng cứng `h_ramp = 40` tạo gia tốc chuẩn hóa cực đại $\ddot{\tau}_{\max} = 23.4375\text{ s}^{-1}$, trong khi tỉ số $qdd_{\max}/qd_{\max} = 2.0\text{ s}^{-1}$ trên robot 6R; do đoạn weave/nâng rút đã tiêu thụ tới `0.84 * qdd_max`, chỉ cần `4% qd_max` tốc độ đầu đoạn đã đẩy tổng gia tốc lên `~1.31 * qdd_max > 0.995 * qdd_max` → `VerifyFullRtShieldN` từ chối fail-closed `SAFETY_REJECTED`.
   - Nội suy tuyến tính từng đoạn trong `sample_src` gây gai $\Delta^2 q_{\text{src}}$ tại các điểm cắt $\tau$ nguyên.
   - Ở `test_spline_cell_ipc_and_debt01.cpp`, gửi `STOP_JOB` ngay sau `PAUSE_JOB` khi robot đang chạy trên quỹ đạo weave cong `5.5 Hz` kích hoạt nhánh phanh tiếp tuyến thẳng (`STOPPING_HOLD`) của `MotionSimRunner`, làm lệch khỏi spline `> 1e-3 rad` khiến `ResolveHaltedStep` trượt ngẫu nhiên.
2. **Triển khai trong `BuildSeamOverlapRestartPlan` (`SplineMultiPassAndRestartPlanner.cpp`):**
   - **Tiền kiểm toàn bộ phần đuôi nguồn:** kiểm `CheckQ11N(sc, has_pos, eff_pos, ...)` trên `source_traj.q_steps[overlap_step..n_src-1]`, phần tử liền trước và `start_q` (bắt mọi `NaN`/`Inf`/vượt cận `q_min..q_max`/slot không hoạt động khác `0.0` trước khi nội suy).
   - **Nội suy cubic Hermite $C^1$ đơn điệu:** `tangent_at` dùng kẹp Fritsch-Carlson (`0` khi đổi dấu hoặc điểm cuối, ngược lại `0.5 * (d0 + d1)` kẹp trong `2 * min(|d0|, |d1|)`) đảm bảo không vọt vượt `[min(qa, qb), max(qa, qb)]` và tiếp đất bit-exact tại `tau = h_ramp` và `tau = rem`.
   - **Tách cửa sổ hòa `q_err` theo thời gian vật lý:** tính `t_err_s = max(0.08, sqrt(5.7735027 * |q_err[u]| / (0.30 * sc.qdd_max[u])))`, `n_err = min(n_ramp, base_err)` (nhánh `Smooth5`) và `s_err = min(ns, ceil(min(0.50, t_err_s * (1 + 0.5 * att)) / dt_s))` (nhánh `DoubleSScalar`), ngăn `q_err` (~2 mm TCP trên MA2010) bị kéo dài sang mối hàn sau hoặc gây `SAFETY_REJECTED` giả gần `q_max`; chỉ cắt sớm `fatal_geom` khi `bl == 0.0` hoặc `sample_src(..., 0.0)` không hòa trượt `CheckQ11N`.
   - **Chọn thích ứng `h_ramp` với tiền kiểm động học $O(H)$:** bậc thang `{40, 80, 120, 180, 260, 400, 600, 900, 1400}`, bảo toàn `h_ramp = 40` ở ca hàn giữa mối danh định và chỉ giãn khi biên `kVelM * qd_max` / `kAccM * qdd_max` / `kVelM * max_tcp` hoặc bước nối yêu cầu.
   - **Fallback `DoubleSScalar` giới hạn động:** quét đồng thời vận tốc khớp và tốc độ TCP (`p_scan` khởi tạo từ `source_traj.q_steps[overlap_step]`), kẹp đơn điệu `tau_s ∈ [prev_tau, rem]`, sàn retry `1.0e-4`, tối đa 6 vòng giảm tốc thích ứng; vượt trần `kMaxTotalSteps` hoặc không đạt → fail-closed `PLAN_FAILED`.
   - **Hàng rào cuối cùng giữ nguyên 100%:** `CheckTrajectoryWorkspaceZones` + `VerifyFullRtShieldN(pkg, rst, t1_req, max_spd)` không sửa 1 ký tự nào.
3. **Ổn định `test_spline_cell_ipc_and_debt01.cpp`:**
   - Thêm `ASSERT_TRUE(arc_seen)`, vòng chờ bounded giữa Pass 1 ngắt khi `current_segment != 1 || !arc_on`, và poll `GET_JOINT_POSITIONS` (`!empty()`, `v.is_number()`, `qd11 <= 1e-6`) + `ASSERT_TRUE(pause_settled)` sau `PAUSE_JOB` trước khi gọi `STOP_JOB` (`0` xóa/nới assertion cũ).

---

## 3. Bằng chứng kiểm chứng hậu lần sửa cuối

- **TDD Red-phase (trước bản vá):** `3/8` ca test mới trong `test_spline_multipass_restart` fail đúng `MotionStatus::SAFETY_REJECTED` (`RED_EXIT_CODE=1`) trên `BuildSeamOverlapRestartPlan` cũ.
- **Build MSVC Release `/W4 /WX` (`debug_output/B21-DEBT02-RESTART/build`, link `reloc_w2_consolidated`):** **`0W/0E`** (`robotcore_controller.lib`, `robotcontroller_daemon.exe`, `test_spline_multipass_restart.exe`, `test_spline_cell_ipc_and_debt01.exe`).
- **4 nhóm test `R3` — `test_spline_multipass_restart --gtest_repeat=3`:** **`24/24 PASS`** (`RC=0`, `0` flake):
  - *Unit:* quét `halted_step >= 3990` qua đoạn nâng rút & cầu PTP interpass (`h_ramp > 40`), cầu flyback, `q_max` sát cận + `q_err`, nhánh `DoubleSScalar` trên `rem = 420` (độ lệch điểm giữa $L_\infty < 2\times 10^{-4}$ trên đủ 8 trục), đuôi ngắn dốc `rem = 38`, 6-trục T1, 8-trục payload-derated.
  - *Property:* quét 16 điểm trên đường hàn 3-pass + hậu kiểm `VerifyFullRtShieldN` / `MultiAxisStepExecutor` + từ chối fail-closed `WorkspaceZoneSetPod`.
  - *Fuzz:* `2,000` đột biến đối kháng qua 11 nhánh (`NaN`/`Inf` sau `halted_step`, vượt `q_max` phần đuôi, slot không hoạt động khác `0.0`, v.v.) — 100% fail-closed, `0` crash.
  - *Timing:* 1-pass `< 60 ms`, 2-pass danh định & dốc `< 150 ms`.
- **Integration repeat — `test_spline_cell_ipc_and_debt01 --gtest_repeat=5`:** **`20/20 PASS`** (`168.89 s`, `RC=0`, `0` flake, `LEAKED_PROCS = 0`).
- **Strict Local Gate hậu lần sửa cuối (`./scripts/gate_local.sh --strict`, `nice -n -15`):** **`LOCAL_GATE: PASS`** (`GATE_LOCAL_RC=0`, `1m42s`):
  - `Protected checksums: 9/9 PASS` (`sha256sum -c .audit/protected_checksums.sha256`: `9/9 OK`, `SHA_RC=0`).
  - `repo-contracts`: **`4/4 PASS`** (`0.12 s`).
  - `repo-core-kernel`: **`42/42 PASS`** (`27.64 s`).
  - `repo-hardware`: **`8/8 PASS`** (`4.68 s`).
- **Dual Independent Read-Only Review (`R3`, Round 2 sau khi xử lý dứt điểm `MAJOR-1` + 7 `MINOR` của Round 1):** **`2/2 VERDICT: READY`**:
  - `brand-spec-reviewer` (`9c451722-3d77-4db4-ac2e-6bd78f2c78c2`): **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR / 0 MINOR`).
  - `brand-code-reviewer` (`be536fb9-0869-4aa5-a0a8-8d6146829d35`): **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR / 0 MINOR`).
- **Toàn vẹn hậu commit (`1a44c8f6`):** `WT_DIRTY = 0`, **`9/9` root code repos `dirty = 0`** (`HEAD` nguyên vẹn, không đổi ngoài scope), `LEAKED_PROCS = 0`, `C:` trống `5.44 GiB`, `E:` trống `12.85 GiB`.

---

## 4. Hồ sơ Human Safety Review (`R3 Simulation` — SIGNED OFF 2026-12-09)

- **Đối tượng đã ký duyệt:** Commit `1a44c8f61c21cfa14c7429dd488a9c47f2b85a12` trên nhánh `debt/b21-overlap-restart-adaptive` → đã hợp nhất `--no-ff` vào `repo-controller-app main @ 8c20da03e002f243e34d1433bcf37110c9d92c42` (parents `b63cb525` + `1a44c8f6`).
- **Khẳng định an toàn cốt lõi:**
  1. `VerifyFullRtShieldN` (`SplineMultiPassAndRestartPlanner.cpp:66-92`), `SafetyShield.*`, `RtCycle.*`, và `SplineMultiPassAndRestartPlanner.hpp` **không đổi 1 dòng nào**.
  2. Mọi quỹ đạo sinh từ nhánh thích ứng `h_ramp` hay fallback `DoubleSScalar` đều bắt buộc đi qua `CheckTrajectoryWorkspaceZones` và `VerifyFullRtShieldN` trước khi trả `OK`; mọi lỗi đầu vào/miền/biên/trần bước đều trả lỗi fail-closed.
  3. Đủ 4 nhóm bằng chứng `R3` (Unit / Property / Fuzz 2,000 / Timing), `20/20` lặp IPC E2E `0` flake, `gate_local.sh --strict` `LOCAL_GATE: PASS`, và Dual Read-Only Review `2/2 READY (0/0/0)`.
- **Giới hạn bắt buộc giữ nguyên:** **`PENDING_LINUX_HW`** — kết quả này xác nhận an toàn ở mức **`R3 Simulation` trên Windows/MSVC Release**; tuyệt đối không thay thế benchmark `PREEMPT_RT` Linux (`>= 60 s` idle/loaded), `gcovr`/GCC coverage (Shield `100%` line+branch, Core `>= 85%` line), hay chứng nhận chạy phần cứng thật.

---

## 5. Bằng chứng Hậu hợp nhất trực tiếp trên Root (`8c20da03`, 2026-12-09)

1. **Hợp nhất `--no-ff` sạch vào `repo-controller-app main`:** `8c20da03e002f243e34d1433bcf37110c9d92c42` (parents `b63cb525` + `1a44c8f6`, `3` files `+404/-20`, `SplineMultiPassAndRestartPlanner.cpp = 488 L`, `DIFF_CHECK_RC = 0`, `dirty = 0`).
2. **Root MSVC Release `/W4 /WX` build (`repo-controller-app/build`, liên kết `debug_output/HYBRID-AI-V6-RND/reloc_w2_consolidated`):** `BUILD_RC = 0`, `140.93 s`, **`0W/0E`** (`0` sửa `CMakeLists.txt`).
3. **Root `test_spline_multipass_restart --gtest_repeat=3`:** **`24/24 PASS`** (`25.28 s`, `RC = 0`, `0` flake).
4. **Root `test_spline_cell_ipc_and_debt01 --gtest_repeat=5`:** **`20/20 PASS`** (`157.75 s`, `RC = 0`, `0` flake, `LEAKED_PROCS = 0`).
5. **Root `./scripts/gate_local.sh --strict` (Git Bash, ưu tiên `High` dưới tải CPU host `93%` sau lượt mặc định gặp 2 ca Windows Non-RT timing jitter trên `repo-core-kernel` nguyên trạng):** **`LOCAL_GATE: PASS`** (`GATE_LOCAL_RC = 0`, `110.21 s`):
   - `Protected checksums: 9/9 PASS` (`sha256sum -c .audit/protected_checksums.sha256`: `9/9 OK`, `SHA_RC = 0`).
   - `repo-contracts`: **`4/4 PASS`** (`0.22 s`).
   - `repo-core-kernel`: **`42/42 PASS`** (`29.53 s`).
   - `repo-hardware`: **`8/8 PASS`** (`4.08 s`).
6. **Toàn vẹn workspace sau hợp nhất:** `9/9` root code repos `dirty = 0` (`repo-controller-app main @ 8c20da03`, 8 sibling repos giữ nguyên HEAD), `LEAKED_PROCS = 0`, `C:` trống `8.07 GiB`, `E:` trống `12.71 GiB`, `0` xóa file, `0` push remote, giữ nguyên **`PENDING_LINUX_HW`**.

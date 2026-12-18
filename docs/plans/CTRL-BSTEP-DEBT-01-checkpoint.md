# Checkpoint — `CTRL-BSTEP-DEBT-01` (R3 Simulation Signed Off & Consolidated on Root `main @ d7eebf51`)
- **Unit ID:** `CTRL-BSTEP-DEBT-01` (`R3` — Safety / RT Path, Phase 1 + Phase 2 Root Consolidation Complete)
- **Date:** `2026-12-12`
- **Human Safety Review (`R3 Simulation`):** **SIGNED OFF by project owner on `2026-12-12`** (preserving `PENDING_LINUX_HW`, `hardware_validated=false`, `live_arc_execution_authorized=false`).
- **Root Merge Commit (`--no-ff`):** **`repo-controller-app main @ d7eebf518ca0abd6b61a258c7003dcc2f4b4bf92`** (`d7eebf51`, parents `aa5d591d` + `6d593198`, `0` conflict, `TREE_EQUAL = True`, `MERGED_PROD_DIFF = 349 <= 350 L`, `DIFF_CHECK_RC = 0`, `dirty = 0`).
- **Plan:** `docs/plans/CTRL-BSTEP-DEBT-01.md`
- **Decisions Approved:** `D1 = A` (phòng vệ 3 lớp giữ nguyên 100% `SafetyShield`/`RtCycle` fail-closed), `D2 = A` (commit cô lập trên worktree + dừng trình **Human Safety Review R3 Simulation** trước `--no-ff` merge `main`), `D3 = A` (file test 4 nhóm R3 riêng `tests/test_ctrl_bstep_debt01_r3.cpp`, `0` sửa `CMakeLists.txt` hay 8 test cũ), `D4 = A` (`0` xóa file, build chọn lọc trên `debug_output/CTRL-BSTEP-DEBT-01/build`).

---

## 1. Commit & Scope Fence Integrity
- **Worktree cô lập:** `debug_output/CTRL-BSTEP-DEBT-01/app-bstep-wt`
- **Branch:** `fix/ctrl-bstep-debt01-bstep-smooth`
- **Local Feature Commit:** **`6d593198f83d292668603d66b8458e4311d212d6`** (`6d59319`)
- **Parent:** `aa5d591d641d883027bdd15ed80020877c3c6729` (`repo-controller-app main`, chưa merge)
- **Files Changed (`6` files, đúng 100% Scope Fence, `0` xóa file, `0` merge `main`, `0` push remote):**
  - `include/robotcontroller/exec/BackwardTraceRingBuffer.hpp`: `96 L` (`< 100 L`, `+10/-8 = 18 L`, CRLF)
  - `include/robotcontroller/exec/BurstStepTrackerN.hpp`: `89 L` (`< 100 L`, `+1/-0 = 1 L`, CRLF)
  - `src/exec/BackwardTraceRingBuffer.cpp`: `348 L` (`<= 380 L <= 500 L`, `+237/-54 = 291 L`, CRLF, `noexcept`, `0` heap/mutex/throw/I/O)
  - `src/exec/BurstStepTrackerN.cpp`: `291 L` (`<= 310 L <= 500 L`, `+8/-2 = 10 L`, CRLF, `noexcept`, `0` heap)
  - `src/exec/HybridBurstOrchestrator.cpp`: `499 L` (`<= 500 L`, `+14/-15 = 29 L`, CRLF)
  - `tests/test_ctrl_bstep_debt01_r3.cpp`: `826 L` (mới, auto-discovered qua `CMakeLists.txt:49`)
- **Product Diff (`git diff --cached --numstat -- include src`):** **`349 L <= 350 L <= 800 L`** (`git diff --cached --check` = `0`).
- **Untouched Invariants:** `0` sửa `SafetyShield.*`, `RtCycle.*`, `CMakeLists.txt`, `HybridBurstOrchestrator.hpp`, `MotionSimRunner.{hpp,cpp}`, `BurstProgramAndIoIpcModule.cpp`, `CobotAutonomyAndTechPacksR3Tests.cs`, 9 file niêm phong, `ADR-001..012`, 8 sibling repos.
- **Worktree & Root Repo State:** `WT_DIRTY = 0`; **`9/9` root code repos `dirty = 0`** (`repo-controller-app @ aa5d591d`, `repo-hmi-cobot @ 60699728`, `repo-hmi-studio @ 5e4f98b3`, `repo-hmi-kuka @ d8db3bc7`, `repo-hmi @ 36bbf3a8`, `repo-contracts @ 6be4158c`, `repo-core-kernel @ 96dbb2af`, `repo-hardware @ fb76110e`, `repo-perception-ai @ ac0dc88b`); `LEAKED_PROCS = 0`; `C: 11.51 GiB`, `E: 2.08 GiB`.

---

## 2. Tóm tắt 3 Lớp Phòng vệ (0 Bypass `SafetyShield` / `RtCycle`)
1. **Lớp 1 — `BurstStepTrackerN.{hpp,cpp}`:**
   - Ghi milestone chính xác (`force_exact = true`) tại điểm dừng `stop2_settled_` (`PAUSE_JOB`) và `finished_`, đồng thời kích ghi milestone cho xoay cổ tay thuần (`max_dq > 1.0e-12` khi `ds_mm == 0`).
   - Thêm `IsFinalBatchPushed()` và khóa fail-closed từ chối `PushWindowSamples` với `count > 0` sau khi `final_batch_ == true` (vẫn cho phép `count == 0, is_final_batch = true` idempotent drain).
2. **Lớp 2 — `BackwardTraceRingBuffer.{hpp,cpp}`:**
   - Thay bước tham số `du` bằng tích phân độ dài cung khớp Euclid ($L_k = \|\mathbf{q}_{k+1} - \mathbf{q}_k\|_2$) kết hợp **Receding-Horizon Braking Envelope** (`K = 64`, `v_horizon = 0` fail-closed, `BrakeEnvSpeed` không overshoot rời rạc) và **ngân sách rẽ góc bất đối xứng** `turn_budget = max(0, 0.35 * qdd_max[j] * dt - segs[m].a_s * dt * dt_j)` bảo đảm `braking 0.35 + turning 0.35 = 0.70 <= kAccCheckFrac < 1.00` dưới `SafetyShield`.
   - `ComputeFeasibleScalarSpeed` / `PickFeasibleSpeed` thử 3 nấc `{0.35, 0.45, 0.70}` kẹp cứng `[0.0, seg.v_max]`, fail-closed trả `0.0` khi vô nghiệm; bỏ blind snap về `sm.idx` thay bằng tìm kiếm `CheckStepKinematics(..., 0.70)` giới hạn `O(1)` 8 bước.
   - Chiếu cục bộ đối xứng (`±64` đoạn, `<= 5 mm / <= 0.05 rad`) **TRƯỚC** kiểm tra `AT_TRACE_START`, cộng cầu nối mượt khi lệch `> 1e-6 rad` có kẹp bảo thủ `v_cart_eff / 2500.0` dưới `check_process != 0`.
   - Bảo toàn `kSpanFlagRelativeMotion` qua `flags_changed`, giữ `M2-DEBT-02` exact-zero inactive tail trên mọi nhánh, giữ `Snapshot(now_ns)` arrow-state decay, chống tràn `total_arc_mm_ + step_arc_mm`, từ chối `cycle_ns > 1e9`, và giới hạn WCET quét đoạn suy biến `kMaxDegenerateScan = 256u`.
3. **Lớp 3 — `HybridBurstOrchestrator.cpp`:**
   - Tiền kiểm `ValidateBackwardStepPreconditions` trước khi cấp/gia hạn lease; đưa `StopRunnerToIdleClean()` lên trước `RenewDeadmanLease()` khi `start_new`; chặn push thừa khi `!start_new && (IsFinalBatchPushed() || WindowCount() >= 6u)`; chuyển `bstep_tracker_->Init` sang `sc_tl` (`MakeBstepSafety` T1); drain sạch `PushWindowSamples(nullptr, 0u, true)` khi gặp `AT_TRACE_START`.

---

## 3. Bằng chứng Kiểm chứng Hậu Lần Sửa Cuối (`6d593198`)
- **TDD Red (trước sửa mã sản phẩm, `task-491`):** `4/5 FAILED`, tái hiện tất định `EMPTY_TRACE` (thiếu milestone `stop2_settled_`), `RT_V_ACCELERATION (viol=3)` khi dừng giữa 2 milestone & ngắn-tới-dài, `PushWindowSamples` không chặn sau `final_batch`, và rò đuôi `1e-10 != 0.0`.
- **Quét tĩnh RT:** `RT_FORBIDDEN_HITS = 0` trên cả 4 file RT (`BackwardTraceRingBuffer.{hpp,cpp}`, `BurstStepTrackerN.{hpp,cpp}`).
- **MSVC Release `/W4 /WX` (`debug_output/CTRL-BSTEP-DEBT-01/build`):** **`10/10` targets `0W/0E`** (`robotcontroller_daemon`, `test_ctrl_bstep_debt01_r3`, + 8 target hồi quy).
- **R3 4-Group Suite (`test_ctrl_bstep_debt01_r3 --gtest_repeat=3`):** **`15/15 PASS`** (`0` flake):
  - **Unit1:** `7/7` mốc `pause_ticks ∈ {12, 25, 45, 65, 80, 95, 115}` trên `sf_u10`, `0` `RT_V_ACCELERATION`, lùi gần `q_prog_start`, `0` biến đổi DO.
  - **Unit2(a..g):** ngắn-tới-dài (`0.5 / 50 mm`), xoay cổ tay thuần `PTP_REL {A6 0.6}` về `< 1e-4 rad` + BCO, `check_process` (`30 mm/s`), ranh giới đa câu lệnh `L2 -> L1` Hold#1/2/3, re-projection chống false `AT_TRACE_START`, `override=0` `320` renewals (`0` overflow) + bad renewal không gia hạn lease + E-stop `RT_V_ESTOP` `0` bypass, góc cua ngắn `78.5/87/89.99/90°`, góc bất đối xứng `j2/j6` & `pos_tilt/j6` (`20/32.2/40/60°`) dưới `MotionSimRunner + SafetyShield`, cầu nối `check_process` (`25 mm/s`).
  - **Property:** `6` robot (`e2_valid`, `yaskawa_ma2010`, `kuka_kr10r1420`, `yaskawa_gp110`, `9-DOF track+pos`, `5-DOF gantry PPPRR`) × `4` spacings `{0.05, 0.5, 5.0, 50.0}` = `24/24` đa góc `35/60/180°`, `0` SafetyShield reject, về `IDLE` & `q_home < 1e-3`, `24/24` BCO latched.
  - **Fuzz:** `12,000` chuỗi đa trục + `BurstStepTrackerN` + kiểm gia tốc từng bước + M2-DEBT-02 exact-zero tail -> `0` crash/throw/vi phạm.
  - **Timing (`11-DOF`, `n=10,000`):** `p50_us = 4.700 / 4.700 / 4.700 us (< 10 us)`, `p99_us = 7.400 / 9.000 / 6.500 us (< 50 us)`, `max_us = 190.6 / 81.6 / 99.7 us`.
- **8/8 Existing C++ Regression Suites (`49/49` tests):** `test_burst_tracker_and_bstep` (`4/4`), `test_hybrid_burst_orchestrator_isr` (`8/8`), `test_ipc_v11_modules_and_compat` (`5/5`), `test_b24_debt01_mode_policy_r3` (`8/8`), `test_b24_debt01_u2a_ipc_autext_r3` (`11/11`), `test_b22_canary_autonomy_ipc` (`2/2`), `test_bounded_autonomy_8gate_r3` (`7/7`), `test_spline_cell_ipc_and_debt01` (`4/4`) -> **`100% PASS`**.
- **Live 3-Process Cobot E2E (trực tiếp trên root `repo-hmi-cobot @ 60699728` nguyên bản, `0` sửa `CobotAutonomyAndTechPacksR3Tests.cs`, chạy `robotcontroller_daemon.exe` từ `6d593198`):**
  - **`CI-U10` (`LiveThreeProcessE2e_CI_U10`): `3/3` lượt liên tiếp PASS** (`gates=8/8_PASS`, `audit_us=36.9..`, `LEAKED_PROCESSES=0`, `0` lỗi `JOINT_ACC_LIMIT`).
  - **`B25` (`CobotThreeProcessLiveE2eTests`): `1/1 PASS`** (`deadman_ms=2.21`, `f058_kill_ms=39.10`, `LEAKED_PROCESSES=0`).
  - **`CobotSdk013Scene3dAndFzg1Tests`: `6/6 PASS`** (`3` robot thật, `21` STL, `0.000E+000 mm` FK parity, `f058_ms=71.61`).
- **Root `./scripts/gate_local.sh --strict` (`High`):** **`LOCAL_GATE: PASS`** (`Protected checksums: 9/9 PASS`, `repo-contracts: 4/4 [0.10 s]`, `repo-core-kernel: 43/43 [25.82 s]`, `repo-hardware: 8/8 [3.39 s]`).

---

## 4. Dual Independent Read-Only Review (`R3`, Antigravity V4)
- **Round-1 (`NOT READY` — phát hiện giá trị thực sự trước commit):**
  - `brand-spec-reviewer` (`cd1e51d2-88fc-4856-ab31-152b19c606d7`): `1 BLOCKER` (`PickFeasibleSpeed` fail-open ở góc `78.5°–90°`), `1 MAJOR` (CRLF & diff ceiling), `3 MINOR`.
  - `brand-code-reviewer` (`8abcc047-829d-466d-899c-d239922a02c5`): `2 BLOCKER` (ngân sách rẽ góc bất đối xứng + blind snap `sm.idx`; `PickFeasibleSpeed` stale/unclamped), `2 MAJOR` (bridge threshold + `check_process`; test gaps), `2 MINOR`.
- **Round-2 (sau vá triệt để & tái kiểm chứng toàn phần):**
  - `brand-spec-reviewer` (`cd1e51d2-88fc-4856-ab31-152b19c606d7`): **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR / 2 MINOR`).
  - `brand-code-reviewer` (`8abcc047-829d-466d-899c-d239922a02c5`): **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR / 2 MINOR`).
- **MINOR phi-chặn ghi vào `DEBT.md` (`CTRL-BSTEP-DEBT-02`):** (1) `n_segs == 0u && !hit_exact_boundary` tại `kMaxDegenerateScan = 256u` chỉ với caller trực tiếp `single_statement_stop == false` (không thể chạm trong `HybridBurstOrchestrator`); (2) bổ sung assert cận dưới `max_br_qd > 0.001` ở `Unit2(g3)` & runway ở `Unit2(g1)`.

---

## 5. Ký duyệt Human Safety Review (`R3 Simulation`) & Kiểm chứng Hậu Hợp nhất Pha 2 trên Root `main @ d7eebf51`
- [x] **Đã ký duyệt chính thức Human Safety Review (`R3 Simulation`) bởi chủ dự án (`2026-12-12`):** xác nhận `SafetyShield` & `RtCycle` giữ nguyên 100% fail-closed (`0` bypass / `0` nới `qd_max`/`qdd_max`/`kVelLimitFrac=0.22`), 3 lớp phòng vệ trên `6d593198`, đủ 4 nhóm bằng chứng R3, và Dual Review Round-2 `2/2 READY`.
- **Hợp nhất `--no-ff` vào Root `repo-controller-app main`:** `d7eebf518ca0abd6b61a258c7003dcc2f4b4bf92` (`d7eebf51`, parents `aa5d591d` + `6d593198`, `0` conflict, `TREE_EQUAL = True`, `MERGED_PROD_DIFF = 349 L <= 350 L`, `DIFF_CHECK_RC = 0`, `0` sửa 8 sibling repos / 9 file niêm phong / `ADR-001..012`, `0` xóa file, `0` push remote).
- **Root Build (`repo-controller-app/build`, MSVC Release `/W4 /WX`, liên kết `debug_output/REAL-ROBOT/reloc_u1_consolidated`):** **`10/10` targets `0W/0E`** (`robotcontroller_daemon.exe` = `3,793,920 B`, `test_ctrl_bstep_debt01_r3.exe`, + 8 target hồi quy).
- **Root C++ Tests (`repo-controller-app/build/Release/`):**
  - `test_ctrl_bstep_debt01_r3 --gtest_repeat=3`: **`15/15 PASS`** (`p50_us = 6.4 / 6.2 / 6.6 us < 10 us`, `p99_us = 8.7 / 7.6 / 8.8 us < 50 us`).
  - `8/8` bộ test hồi quy C++ (`49/49` tests): `test_burst_tracker_and_bstep` (`4/4`), `test_hybrid_burst_orchestrator_isr` (`8/8`), `test_ipc_v11_modules_and_compat` (`5/5`), `test_b24_debt01_mode_policy_r3` (`8/8`), `test_b24_debt01_u2a_ipc_autext_r3` (`11/11`), `test_b22_canary_autonomy_ipc` (`2/2`), `test_bounded_autonomy_8gate_r3` (`7/7`), `test_spline_cell_ipc_and_debt01` (`4/4`) → **`100% PASS`**.
- **Root Live 3-Process E2E nối trực tiếp root `robotcontroller_daemon.exe` (`d7eebf51`) & `robotperception_daemon.exe` (`ac0dc88b`) trên đủ cả 3 Root UI (`FAIL = 0`, `LEAKED_PROCS = 0`):**
  - **Root Cobot (`60699728`, `0` sửa test):** **`CI-U10` `3/3` lượt liên tiếp PASS** (`gates=8/8_PASS`, `audit_us=58.8 / 56.4 / 35.7`, `0` `JOINT_ACC_LIMIT`, `LEAKED_PROCESSES=0`), `B25` **`1/1 PASS`** (`deadman_ms=2.21`, `f058_kill_ms=39.32`), `CobotSdk013` **`6/6 PASS`** (`3` robot thật, `21` STLs, `0.000E+000 mm` FK parity, `f058_ms=131.02`).
  - **Root KUKA (`d8db3bc7`):** **`2/2 PASS`** (`[B24_3PROC_E2E_PASS] f058_kill_ms=33.76`, `LEAKED_PROCESSES=0`).
  - **Root Studio (`5e4f98b3`):** **`3/3 PASS`** (`[REAL_ROBOT_U3_LIVE_E2E_PASS] robots=3 stls=21 max_fk_err_mm=0.000E+000`, `[C02_SIL_U1_DUAL_CLIENT_E2E_PASS] fresh_ticks=167 max_fk_err_mm=0.000E+000 f058_kill_ms=47.26`, `[B25_STUDIO_3PROC_E2E_PASS] f058_kill_ms=30.64 replay_max_skew_ns=0`, `LEAKED_PROCESSES=0`).
- **Root `./scripts/gate_local.sh --strict` (`High`):** **`LOCAL_GATE: PASS`** (`Protected checksums: 9/9 PASS`, `repo-contracts: 4/4 [0.27 s]`, `repo-core-kernel: 43/43 [26.55 s]`, `repo-hardware: 8/8 [3.03 s]`, `GATE_LOCAL_EXIT=0`).
- **Trạng thái cuối:** **`9/9` root code repos `dirty = 0`** (`repo-controller-app @ d7eebf51`, 8 sibling repos giữ nguyên HEAD), `LEAKED_PROCS = 0`, `C: 11.47 GiB`, `E: 1.74 GiB` (`debug_output/CTRL-BSTEP-DEBT-01/build` = `231.2 MB` giữ nguyên chờ duyệt xóa nếu cần); giữ nguyên **`PENDING_LINUX_HW`**, `hardware_validated=false`, `live_arc_execution_authorized=false`.

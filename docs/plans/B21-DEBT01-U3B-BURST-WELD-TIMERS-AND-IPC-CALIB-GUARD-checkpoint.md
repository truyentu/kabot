# Checkpoint `B21-DEBT01-U3B-BURST-WELD-TIMERS-AND-IPC-CALIB-GUARD`

- **Trạng thái:** `R3_SIM_SIGNED_OFF_CONSOLIDATED_MAIN` (Human Safety Review `R3 Simulation` đã ký duyệt `2026-12-13`; hợp nhất `--no-ff` vào root **`repo-controller-app main @ 4d60f610`**; chốt đóng trọn **`5/5` `B21-DEBT-01` (`#2b`)** và **`B21-DEBT01-U3A-DEBT-01 #1`** trên `main`; giữ `PENDING_LINUX_HW`, `0` push remote)
- **Ngày hoàn tất:** 2026-12-13
- **Risk Tier:** `R3` (Burst Welding Timers, 0-Tick Arc/Gas Interlocks, IPC Calibration Guards)
- **Worktree / Nhánh:** `debug_output/B21-DEBT01-U3B/app-wt` — nhánh `feat/b21-debt01-u3b-burst-weld-timers-ipc`
- **Local Feature Commit:** **`63bdc1cb0979880b6bbc642efb44ea2023f4dcc9`** (`63bdc1cb`, parent `24b79d23`, `WT_DIRTY = 0`, `15` files `+2048/-205`, **`STAGED_PROD_DIFF = 677 L << 800 L`**)
- **Root `--no-ff` Merge Commit:** **`4d60f610b8c660f8c1f7064c322203eafe7b94f1`** (`4d60f610`, `repo-controller-app main`, parents `24b79d23` + `63bdc1cb`, `0` xung đột, **`TREE_EQUAL = True`** [`f0af26fea6ac60af074fb02f1a5f389c438710fc`], **`MERGED_PROD_DIFF = 677 L << 800 L`**, **`DIFF_CHECK_RC = 0`**, **`LF_ONLY_TOTAL = 0`**, `9/9` root code repos `dirty = 0`)
- **Phạm vi đã duyệt:** `D1..D6 = A` + Scope Amendments `A1..A4` (`0` xóa/nới/skip assertion an toàn; `0` xóa file trên `E:` theo `D5=A`; `0` sửa `SafetyShield.*`, `RtCycle.*`, `BurstPreflightPipeline.*`, `BurstTrajectoryBuildersInternal.*`, `BurstStepTrackerN.*`, `BackwardTraceRingBuffer.*`, `MotionSimRunner.*`, `CMakeLists.txt`, 8 sibling repos, 9 file niêm phong, `ADR-001..012`).
- **Giới hạn bảo lưu:** `PENDING_LINUX_HW`, `hardware_validated=false`, `live_arc_execution_authorized=false`.

---

## 1. Tóm tắt thay đổi kỹ thuật (`15` files, `STAGED_PROD_DIFF = 677 < 800 L`, `LF_ONLY_TOTAL = 0`)

| File | Dòng | Vai trò & điểm cốt lõi |
|---|---:|---|
| `include/robotcontroller/welding/WeldProcessController.hpp` | `51 < 100` | Thêm `arc_loss_since_ns_` (private). |
| `src/welding/WeldProcessController.cpp` | `290 <= 450` | Hỗ trợ `recipe_.arc_loss_timeout_ns` (`0 ns` = cắt ngay tick đầu, tương thích ngược 100%; `>0` debounce `< timeout`, reset khi phục hồi, giữ liên tục qua `ARC_ACTIVE -> CRATER_FILL`). |
| `src/exec/BurstWeldProcessInternal.hpp` *(mới)* | `49 <= 70` | `detail::DefaultSafeBurstRecipe` + `detail::BurstWeldStateMachine` dùng pure-POD `RecipePod` (`0` cấp phát `std::string` trong hàm `noexcept`). |
| `src/exec/BurstWeldProcessInternal.cpp` *(mới)* | `204 <= 220` | Máy trạng thái `PREFLOW`/`IGNITING`/`ARC_ACTIVE`/`CRATER_FILL`/`POSTFLOW`/`FAULT_LATCHED`; từ chối khởi động lại từ `FAULT_LATCHED`; giám sát `stale_feedback_ns`, `gas_pressure_ok`, `power_source_fault`, `ignition_timeout_ns`, `arc_loss_timeout_ns`, `live_arc_allowed`, `speed_override`; `UpdateRecipeLive` chỉ cập nhật POD khi `ARC_ACTIVE && !dry_run_` (không pre-publish trước safety check). |
| `include/robotcontroller/exec/HybridBurstOrchestrator.hpp` | `97 < 100` | Thêm `weld_state`/`weld_fault_code` vào `OrchestratorSnapshot`, out-of-line `~HybridBurstOrchestrator()`, Pimpl `std::unique_ptr<detail::BurstWeldStateMachine>`, helpers `StartStationaryWeldHold`, `CancelWeldHoldToSaved`, `StepBurstWeldTick`, `StartTrackerWithActiveSamples`, `PrepareReturnBridge`. |
| `src/exec/HybridBurstOrchestrator.cpp` | `500 <= 500` | `StartStationaryWeldHold()` giữ `runner_.State() == TRAJECTORY_ACTIVE` với `0 mm` chuyển động suốt `PREFLOW`/`IGNITING`/`CRATER_FILL` & live-seam `WAITING_IO`; chỉ khởi chạy quỹ đạo tại `ARC_ACTIVE`; cắt 0 tick (`ts_ns == t_irq`) bỏ qua `CRATER_FILL` trên `ISR BRAKE` (`L174,L187,L342`), `RequestArcStopSafe` (`L132-139`), `IpcPauseJob` (`L378-379`), `SpeedOverride <= 0`, `E-STOP`, external `RequestHoldStop` (`STOPPING_HOLD` & `IDLE` sớm `L471`), mode drop (`L431`); cầu quay về off-path (`L266,L398`) cắt sạch `POSTFLOW` dư (`arc=false, gas=false`) rồi mới `PREFLOW -> IGNITING -> ARC_ACTIVE` tại `$POS_RET`; `ARC_END` trong ISR (`L317`) cắt ngay không kẹt `CRATER_FILL`; `BlockSelectLine` (`L100`) chặn `FAULTED`/`WAITING_IO`/`bstep_streaming_`; `ResetProgram` (`L84`) dọn đủ `isr_cut_live_seam_`/`stop2_for_pause_`/`isr_motion_active_`; 9/9 điểm sang `PAUSED` đều đưa `runner_` về `IDLE`. |
| `src/ipc/WeldWorkflowCoordinator.cpp` | `538 <= 550` | `RecordBurstWeldSample` ghi trung thực `snap.weld_state`, `snap.weld_fault_code`, setpoint crater trong `CRATER_FILL`, `0` record cho non-weld burst. |
| `src/ipc/CellSharedContext.cpp` | `153 <= 165` | Thêm trường additive `burst_weld_state`, `burst_weld_fault_code` trong `AugmentStatusPayload`. |
| `src/ipc/NabotWeldAndDiagIpcModule.cpp` | `414 <= 420` | `A2`: đồng bộ `GET_WELD_STATE`/`WELD_ARC_STOP` theo `s.weld_state`, `s.weld_fault_code`, `gas_valve_cmd` (gồm `PREFLOW`), `arc_on` (`ARC_ACTIVE`/`CRATER_FILL`), và setpoint `requested` đúng theo pha (`CRATER_FILL`/`POSTFLOW`/`PREFLOW`). |
| `src/ipc/BurstProgramAndIoIpcModule.cpp` | `427 <= 440` | `D4=A` + `A3`: chặn `BUSY` đủ 6 mutators thật (`START_POSITIONER_CALIB`, `RECORD_POSITIONER_POINT`, `FINISH_POSITIONER_CALIB`, `CALIBRATE_EXTERNAL_ROOT_4PIN`, `CONFIGURE_WORKSPACE_ZONES`, `CONFIGURE_TOOL_PAYLOAD`) cả lúc chạy lẫn `PAUSED`/`paused_in_seam`/`postflow_gas_active`; pause trên `SET_SPEED_OVERRIDE <= 0` cả trong `PREFLOW`; `SilentClear` cho `FINISH_POSITIONER_CALIB`/`CALIBRATE_EXTERNAL_ROOT_4PIN`. |
| `src/ipc/SplineMultipassCellCoordinator.cpp` | `417 <= 425` | `D4=A`: `PreflightRtcpJobGate` gọi `ac.pos->SyncPackageCalibrationState(active_model_id)` và chặn `HasExtAxes() && CalibCorrupt()` với `IO_ERROR / "corrupt_positioner_calib_registry"`. |
| `tests/test_b21_debt01_u3b_weld_timers_r3.cpp` *(mới)* | `1565` | Đủ 4 nhóm `R3` (8 tests): Unit (5 tests gồm toàn bộ hồi quy Round-1/2 `(a)..(g)` + file calib JSON hỏng trên đĩa 8 trục `ma2010_d500_8axis`), Property (24 cấu hình ngẫu nhiên), Fuzz (`10,500` bước `WeldProcessController` + `80` episode `HybridBurstOrchestrator`), Timing (`1 kHz` orchestrator + `50,000` ticks `WeldProcessController`). |
| `tests/test_b24_debt01_mode_policy_r3.cpp`, `test_b24_debt01_u2a_ipc_autext_r3.cpp`, `test_ipc_v11_modules_and_compat.cpp` | `+11/-11` | `A1` (4 dòng nhịp chờ `preflow`) + `A4` (`L769`: `rng() % 14u -> rng() % 18u`); **`0` xóa / `0` nới assertion an toàn**. |

---

## 2. Bằng chứng kiểm chứng hậu lần sửa cuối (Worktree `63bdc1cb`)

- **TDD Red -> Green:** Chạy trên nền `24b79d23` xác nhận compile fail tất định (`error C2039: 'weld_state': is not a member of 'OrchestratorSnapshot'`), sau triển khai đạt xanh 100%.
- **Build MSVC 2022 x64 Release `/W4 /WX` (`debug_output/B21-DEBT01-U3B/build`, liên kết `reloc_u1_consolidated`):** **`60/60` targets `0W/0E`** (0 popup DLL với tiền tố `PATH` chuẩn).
- **`--gtest_repeat=3` trên 9 bộ `R3` & hồi quy cốt lõi (`183/183` PASS, `0` flake):**
  - `test_b21_debt01_u3b_weld_timers_r3`: **`24/24 PASS`** (`orch_p50 = 4.30..6.60 us << 150 us`, `orch_p99 = 13.40..29.30 us << 800 us`; `wctrl_p50 = 0.10 us << 5 us`, `wctrl_p99 = 0.10..0.20 us << 25 us`).
  - `test_weld_process_controller` (`6/6`), `test_hybrid_burst_orchestrator_isr` (`27/27`), `test_b24_debt01_mode_policy_r3` (`24/24`), `test_b24_debt01_u2a_ipc_autext_r3` (`33/33`), `test_ipc_v11_modules_and_compat` (`15/15`), `test_v6_u1_safety_and_dataplane` (`15/15`), `test_b21_debt01_u3a_lookahead_rtcp_r3` (`18/18`), `test_bounded_autonomy_8gate_r3` (`21/21`).
- **Full 59-test sequential CTest (`-j1`):** **`58/59 PASS`** (`54/59` trực tiếp + `#1`, `#40`, `#42`, `#59` `4/4 PASS` ở `High`; `#43` Timing `PASS` trực tiếp `RTCP_PLAN_US=12691 < 15000, STEP_P50=400ns, STEP_P99=600ns`, chỉ lỗi SHA-256 legacy tồn đọng ngoài phạm vi `V6-U1-DEBT-01 #3`, parity 100% baseline `24b79d23`).
- **Root `./scripts/gate_local.sh --strict` (hậu lần sửa cuối):** **`LOCAL_GATE: PASS`** (`Protected checksums: 9/9 PASS`, `repo-contracts: 4/4 PASS`, `repo-core-kernel: 43/43 PASS`, `repo-hardware: 8/8 PASS`).
- **Sạch sẽ & bất biến:** `LF_ONLY_TOTAL = 0`, `git diff --cached --check` sạch, `WT_DIRTY = 0`, **`9/9` root code repos `dirty = 0`** (`repo-controller-app` root vẫn `@ 24b79d23`), `WORKSPACE_LEAKED_PROCS = 0`, `C: 2.22 GiB (99.52%)`, `E: 10.94 GiB (90.82%)`.

---

## 3. Kết quả Dual Independent Read-Only Review (`2/2 VERDICT: READY`)

| Reviewer | Conversation ID | Vòng 1 | Vòng 2 | Vòng 3 (trên cây cuối `63bdc1cb`) |
|---|---|---|---|---|
| `brand-spec-reviewer` | `a07b253f-333b-47a8-b60e-76e34a01f356` | `CHANGES_REQUIRED` (`0/3/6/0`) | `READY` (`0/0/1/1`, đóng `9/9`) | **`VERDICT: READY` (`0 BLOCKER / 0 MAJOR / 0 MINOR / 0 NIT`)** |
| `brand-code-reviewer` | `d64f5342-aae3-4370-8338-07d03b315368` | `CHANGES_REQUIRED` (`0/5/6/3`) | `CHANGES_REQUIRED` (`0/1/0/0`, đóng 100% R1, phát hiện `R2-MAJOR-1`) | **`VERDICT: READY` (`0 BLOCKER / 0 MAJOR / 0 MINOR / 0 NIT`)** |

---

## 4. Kiểm chứng Hậu Hợp nhất Trực tiếp trên Root `repo-controller-app main @ 4d60f610`

- **Root MSVC 2022 x64 Release `/W4 /WX` (`repo-controller-app/build`, liên kết `reloc_u1_consolidated`):** **`60/60` targets `0W/0E`** (`robotcontroller_daemon.exe = 3,930,624 B`, `test_b21_debt01_u3b_weld_timers_r3.exe = 4,100,096 B`, `Total Tests: 59`, `0` popup DLL với tiền tố `PATH` chuẩn).
- **Root `--gtest_repeat=3` trên 9 bộ `R3` & hồi quy cốt lõi (`183/183 PASS`, `0` FAIL, `0` flake):**
  - `test_b21_debt01_u3b_weld_timers_r3`: **`24/24 PASS`** (`18.26 s`, `orch_p50 = 6.50..7.00 us << 150 us`, `orch_p99 = 17.50..120.60 us << 800 us`, `wctrl_p50 = 0.10 us << 5 us`, `wctrl_p99 = 0.10..0.50 us << 25 us`).
  - `test_weld_process_controller` (`6/6`), `test_hybrid_burst_orchestrator_isr` (`27/27`), `test_b24_debt01_mode_policy_r3` (`24/24`), `test_b24_debt01_u2a_ipc_autext_r3` (`33/33`), `test_ipc_v11_modules_and_compat` (`15/15`), `test_v6_u1_safety_and_dataplane` (`15/15`), `test_b21_debt01_u3a_lookahead_rtcp_r3` (`18/18`), `test_bounded_autonomy_8gate_r3` (`21/21`).
- **Root Full 59-test Sequential CTest (`-j1`):** **`58/59 PASS`** (`56/59` trực tiếp ở Normal trong `410.18 s` + `#42 test_offline_rtcp_dp_optimizer` [`2.07 s`] & `#56 test_wave8_ops_ipc` [`6.09 s`] `2/2 PASS` ở `High` priority; `#43 test_positioner_calib_and_rtcp_plan` Timing `PASS` trực tiếp `RTCP_PLAN_US=13750 < 15000, STEP_P50_NS=400, STEP_P99_NS=900` + Property/Fuzz10k `PASS`, chỉ lỗi SHA-256 legacy ngoài workspace tồn sẵn `V6-U1-DEBT-01 #3`, parity 100% baseline `24b79d23`).
- **Root Live 3-Process E2E nối trực tiếp root `robotcontroller_daemon.exe` (`4d60f610`) & `robotperception_daemon.exe` (`ac0dc88b`) trên đủ 3 Root UI (`8/8 PASS`, `WORKSPACE_LEAKED_PROCS = 0`):**
  - **Root Cobot (`60699728`, `3/3 PASS`, `21.58 s`):** `B25` (`deadman_ms=2.48, f058_kill_ms=49.47, LEAKED_PROCESSES=0`), `CI-U10` (`gates=8/8_PASS, audit_us=67.1, LEAKED_PROCESSES=0`), `CobotSdk013` (`robots=3, stls=21, max_fk_err_mm=0.000E+000, f058_ms=66.70`).
  - **Root KUKA (`d8db3bc7`, `2/2 PASS`, `12.39 s`):** `LiveThreeProcessE2e` (`f058_kill_ms=40.60, LEAKED_PROCESSES=0`) + `MockServer_RealTcpZmtpV11` PASS (`256 ms`).
  - **Root Studio (`5e4f98b3`, `3/3 PASS`, `24.55 s`):** `LiveRealRobotThreePackages` (`robots=3, stls=21, max_fk_err_mm=0.000E+000`), `LiveDualClient_Sw08DigitalTwinSil` (`fresh_ticks=180, stale_before_kill=0, max_fk_err_mm=0.000E+000, f058_kill_ms=50.50, LEAKED_PROCESSES=0`), `B25_STUDIO` (`f058_kill_ms=32.25, shadow_d9_rows=2, replay_d1=11794, replay_max_skew_ns=0, LEAKED_PROCESSES=0`).
- **Root `./scripts/gate_local.sh --strict` (Git Bash, `High`):** **`LOCAL_GATE: PASS (9/9 protected checksums)`** (`117.75 s`: `repo-contracts 4/4 [0.27 s]`, `repo-core-kernel 43/43 [37.03 s]`, `repo-hardware 8/8 [3.53 s]`).
- **Bất biến & Trạng thái hệ thống:** `9/9` root code repos `dirty = 0`, 8 sibling repos / 9 file niêm phong / `ADR-001..012` nguyên vẹn `100%`, `0` xóa file chưa duyệt, `0` push remote, `WORKSPACE_LEAKED_PROCS = 0`, `C: 0.88 GiB (99.81%)`, `E: 10.56 GiB (91.14%)`.

---

## 5. Trạng thái Đóng Nợ & Giới hạn Bảo lưu

- **Đã đóng trọn trên `repo-controller-app main @ 4d60f610` (`2026-12-13`, Human Safety Review `R3 Simulation` đã ký duyệt):**
  - **`B21-DEBT-01` (`5/5` — `CLOSED_ON_CONSOLIDATED_MAIN`):** đóng dứt điểm phần cuối `#2b` (Burst Weld Timers `PREFLOW`/`IGNITING`/`ARC_ACTIVE`/`CRATER_FILL`/`POSTFLOW`/`FAULT_LATCHED`, `arc_loss_timeout_ns`, `stale_feedback_ns`, stationary hold, 0-tick emergency cuts).
  - **`B21-DEBT01-U3A-DEBT-01 #1` (`CLOSED_ON_CONSOLIDATED_MAIN`):** `PreflightRtcpJobGate` + `CalibCorrupt()` + chặn `BUSY` đủ 6 mutators thật cả running lẫn paused/postflow (giữ `#2–#3` OPEN phi-chặn).
- **Giới hạn bảo lưu:** `PENDING_LINUX_HW`, `hardware_validated=false`, `live_arc_execution_authorized=false`, `0` push remote.

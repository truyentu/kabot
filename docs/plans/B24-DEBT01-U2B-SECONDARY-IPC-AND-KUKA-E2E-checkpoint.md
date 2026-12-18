# Checkpoint: `B24-DEBT01-U2B-SECONDARY-IPC-AND-KUKA-E2E` (`R3`)
Trạng thái: R3_SIM_SIGNED_OFF_CONSOLIDATED_MAIN (Human Safety Review R3 Simulation signed off 2026-12-10; --no-ff merged into repo-controller-app main @ c89a9256 & repo-hmi-kuka main @ 6ae88de2; B24-DEBT-01 CLOSED_ON_CONSOLIDATED_MAIN; 0 push remote; PENDING_LINUX_HW)
Last updated: 2026-12-10

## 1. Thông tin Commit & Scope Fence
- **Task ID / Risk Tier:** `B24-DEBT01-U2B-SECONDARY-IPC-AND-KUKA-E2E` (`R3` — chặng cuối đóng trọn `B24-DEBT-01` trên 7 tệp IPC phụ `repo-controller-app` và guard DO + Live 4-mode E2E trên `repo-hmi-kuka`).
- **Worktrees / Nhánh & Commits cục bộ:**
  - `repo-controller-app`: worktree `debug_output/B24-DEBT01/app-u2b-secondary-ipc-wt`, nhánh `debt/b24-u2b-secondary-ipc` @ **`c92fc46ea26250f466320562728372e8a3a736c6`** (parent `f3f5eeee1a0d3bf266a15f6d947b3d5bd33b359b`, `8` files `+865/-30`, **`STAGED_APP_PROD_DIFF = 64 <= 65 L`** [`+34/-30`], `APP_WT_DIRTY = 0`, `APP_CACHED_CHECK = 0`).
  - `repo-hmi-kuka`: worktree `debug_output/B24-DEBT01/kuka-u2b-mode-e2e-wt`, nhánh `debt/b24-u2b-kuka-e2e` @ **`c01d9fd483f79949fa17687d383565b312b13d5b`** (parent `597d1a56c96ac7ed72dd44dc3ab24a3736b56d90`, `4` files `+97/-9`, **`STAGED_KUKA_PROD_DIFF = 10 <= 25 L`** [`+5/-5`], `KUKA_WT_DIRTY = 0`, `KUKA_CACHED_CHECK = 0`).
  - **Tổng `PROD_DIFF` 2 repo:** **`74 <= 90 L`**.
- **Kích thước tệp `.cpp` sửa đổi (tất cả `<= 500 L`):**
  - `src/ipc/NabotWeldAndDiagIpcModule.cpp`: `388 L` (`+1/-1 = 2 L`)
  - `src/ipc/PositionerRtcpCoordinator.cpp`: `491 L` (`+10/-7 = 17 L`)
  - `src/ipc/MultiSeamCadZoneCoordinator.cpp`: `375 L` (`+7/-7 = 14 L`)
  - `src/ipc/ScanToWeldCoordinator.cpp`: `436 L` (`+4/-4 = 8 L`)
  - `src/ipc/SeamTrackingIpcCoordinator.cpp`: `301 L` (`+3/-3 = 6 L`)
  - `src/ipc/Wave8CellOpsCoordinator.cpp`: `429 L` (`+7/-6 = 13 L`)
  - `src/ipc/WorkcellPoseCalibCoordinator.cpp`: `337 L` (`+2/-2 = 4 L`)
- **Kiểm tra Scope OUT (`100%` tuân thủ):** `0` sửa 7 sibling repos còn lại (`repo-contracts`, `repo-hardware`, `repo-core-kernel`, `repo-perception-ai`, `repo-hmi`, `repo-hmi-cobot`, `repo-hmi-studio`), `0` sửa `VlaStreamIpcModule.cpp` (`3A`), `0` sửa `.hpp` / `CMakeLists.txt` / 9 file niêm phong / `ADR-001..011`, `0` xóa file, `0` merge `main`, `0` push remote, **`9/9` root code repos `dirty = 0`** với HEAD không đổi.

## 2. Tóm tắt Triển khai Kỹ thuật (`1A / 2A / 3A / D1`)
1. **`repo-controller-app` (`c92fc46e`):**
   - `NabotWeldAndDiagIpcModule.cpp:332`: khóa `SET_DIGITAL_OUTPUT_SAFE` chỉ `MANUAL_T1` qua `jobs::AllowsManualDigitalOutput(ctx_.runner.Mode())`.
   - `PositionerRtcpCoordinator.cpp`: đồng bộ `RequiresT1SpeedCap`, `AllowsManualTeachOrJog`, `AllowsProgramPreflight`, `AllowsJobStart && IsModeMotionPermitted && (dry || AllowsLiveWeldArc)` (`L301`), hậu kiểm `RESUME_JOB` (`L333`); tại `StepRtcpJobCycle` (`L451`) thu hồi `PAUSED -> STOPPED` và phục hồi `SpeedOverride >= 0.05` qua `StopActiveRtcpForGate` khi `runner` rời `TRAJECTORY_ACTIVE` do nhả deadman/watchdog, và tại `L479-484` chặn báo giả `COMPLETED` / `"rtcp_job_completed"` khi đứt interlock hoặc chưa hội tụ đích `q_steps.back()`.
   - `MultiSeamCadZoneCoordinator.cpp`, `ScanToWeldCoordinator.cpp`, `WorkcellPoseCalibCoordinator.cpp`: đồng bộ nhất quán `RequiresT1SpeedCap`, `AllowsManualTeachOrJog`, `AllowsProgramPreflight`, `AllowsJobStart` / `AllowsLiveWeldArc`.
   - `SeamTrackingIpcCoordinator.cpp`: đồng bộ `jobs::AllowsLiveWeldArc(runner_.Mode())` (`AUTO || EXT`) và `&& runner_.IsModeMotionPermitted()` tại `ShouldTrackActiveWeld` (`L175`) khớp 1-1 `MotionSimRunner::SetActiveSeamOffset`.
   - `Wave8CellOpsCoordinator.cpp`: đồng bộ `AllowsProgramPreflight`, `RequiresT1SpeedCap`, `IsManualMode` cho `PreflightRtcpJobGate` và `APPROVED_CAP_REWORK_PASS` `allow_t1_dry_run` (`L413`); khóa telemetry `skill_arc_enabled` (`L168`) & `arc_enabled` (`L425`) theo `&& jobs::AllowsLiveWeldArc(wb.runner.Mode())`; đẩy `if (auto_start && !wb.runner.IsModeMotionPermitted())` lên `L402` trước cả nhánh rework lẫn nhánh `else if (auto_start)` để từ chối `MODE_FORBIDDEN` mà không xóa đề xuất rework hay làm bẩn `submit_`.
   - `tests/test_b24_debt01_u2b_secondary_ipc_r3.cpp` (`831 L`): 4 nhóm `R3` đầy đủ — Unit (7 coordinator + tốc độ `T2 > T1` + dry-run xuyên cửa sổ seam `0` arc/gas + phục hồi `PAUSED` + tick-0 không `COMPLETED` + `SeamTracking` `EXT` cắt `move_enable=false` + in-process ZMQ Bead QA stub kiểm `APPROVED_CAP_REWORK_PASS` + `POSTWELD_LASER_INSPECT_SWEEP`), Property (`0` `continue` âm thầm, đủ 4 mode × `usaf` × `perm` × `dry` + `EXECUTE_TYPED_SKILL`, tổng `do=4+12`, `rtcp=32`, `skill=16`, `seam=2+2`), Fuzz (`1,500` ops đủ `7/7` coordinator với `ext_live_arc_hits > 0` ở `AUTO`/`EXT` so với `0` live arc ở `T1`/`T2`), và Timing (`p50 < 500 µs`, `p99 < 5000 µs`).
2. **`repo-hmi-kuka` (`c01d9fd4`):**
   - `GenericDaemonIpcAdapter.cs:188,243-244` & `HmiSimOpTranslator.Extended.cs:446-447`: siết `WritePermitted`, `SetIoOutputAsync`, và `HMI_SIM IO_WRITE` về chỉ **`CellOperatingMode.ManualT1`** (`MODE_FORBIDDEN_REQUIRES_T1`, `0` frame `SET_DIGITAL_OUTPUT_SAFE` lọt lên wire).
   - `KukaBridgeR3SafetyTests.cs:237-277`: xác minh `T1` ghi `DO` hợp lệ lên wire, còn `T2`/`AUT`/`AUT_EXT` đều `WritePermitted == false`, trả `MODE_FORBIDDEN_REQUIRES_T1` trên cả adapter lẫn translator và `0` lệnh dây `SET_DIGITAL_OUTPUT_SAFE`.
   - `KukaThreeProcessLiveE2eTests.cs:201-242,307-315`: nâng cấp E2E sống trên `robotcontroller_daemon.exe` cho đủ 4 chế độ **`T1 -> T2 -> AUT -> AUT_EXT -> T1`**, kiểm `T2` khóa jog & DO, `AUT`/`AUT_EXT` khóa DO, và `AUT_EXT` trả chặt `PREFLIGHT_FAILED` / `aut_ext_gate:` cả trước homing lẫn sau homing + `CONFIGURE_AUT_EXT_CELL` trước PLC handshake.

## 3. Bằng chứng Kiểm chứng Hậu Sửa Cuối (Round-2)
- **TDD Red Phase:** Đã xác nhận lỗi đỏ đúng triệu chứng trước sửa production (`KUKA_RED_RC=1`, `CPP_RED_RC=1` `6/7 FAILED`).
- **C++ Build (`debug_output/B24-DEBT01/app-u2b-build`, liên kết `debug_output/HYBRID-AI-V6-RND/reloc_w2_consolidated`):** `11/11` targets MSVC Release `/W4 /WX` **`0W/0E`** (`CPP_BUILD_RC = 0`).
- **C++ R3 Repeat & Regression:**
  - `test_b24_debt01_u2b_secondary_ipc_r3 --gtest_repeat=3`: **`21/21 PASS`** (`3660 / 3998 / 4085 ms`, `0` flake, `U2B_REPEAT3_RC = 0`).
  - `10/10` CTest suites Release: **`100% PASS`** (`128.61 s`, `CTEST_10_RC = 0`): `test_b24_debt01_u2a_ipc_autext_r3`, `test_b24_debt01_u2b_secondary_ipc_r3`, `test_extaxis_rtcp_daemon_ipc`, `test_ipc_v11_modules_and_compat`, `test_live_seam_track_daemon_ipc`, `test_multiseam_cad_zone_daemon_ipc`, `test_scan_to_weld_ipc`, `test_spline_cell_ipc_and_debt01`, `test_wave8_ops_ipc`, `test_workcell_6d_daemon_ipc`.
- **KUKA Build, Live 3-Process E2E & Outsource Isolation Gate (`kuka-u2b-mode-e2e-wt`):**
  - `dotnet build -c Release -p:TreatWarningsAsErrors=true`: **`0W/0E`** (`28.12 s`, `KUKA_BUILD_RC = 0`).
  - Full `dotnet test` + **Live 3-Process E2E (`ROBOTHMI_E2E_REQUIRE_LIVE=1` trỏ `app-u2b-build/Release/robotcontroller_daemon.exe` + `robotperception_daemon.exe`)**: **`1007/1007 PASS`** (`0` fail, `0` skip, `33 s`, `[B24_3PROC_E2E_PASS] f058_kill_ms=44.11`, `[B24_LEAK_CHECK] LEAKED_PROCESSES=0`, `KUKA_LIVE_E2E_RC = 0`).
  - `verify_kuka_isolation_gate.ps1`: **`ALL 4 OUTSOURCE ISOLATION GATES PASSED`** (`4/4` SDK `0.1.1` SHA-256, `0W/0E`, Gate 1 `1006/1006`, Gate 2 `0` leak, Gate 3 `KUKA_ISOLATED_PASS`, Gate 4 `23/23`, `KUKA_ISOLATION_GATE_RC = 0`).
- **Root Strict Gate:** `./scripts/gate_local.sh --strict` (Git Bash, ưu tiên `High`) **`LOCAL_GATE: PASS`** (`85 s`, `Protected checksums: 9/9 PASS`, `repo-contracts: 4/4`, `repo-core-kernel: 42/42 [20.11 s]`, `repo-hardware: 8/8 [3.06 s]`, `GATE_LOCAL_RC = 0`).
- **Môi trường & Vệ sinh:** `9/9` root code repos `dirty = 0`; `WORKSPACE_LEAKED_PROCS = 0`; `C:` trống `9.66 GiB`, `E:` trống `9.10 GiB`.

## 4. Dual Independent Read-Only Review (`R3`)
- **Round 1:** `brand-spec-reviewer` (`ed8ce9bf`: `NOT_READY` `0/3/1`) & `brand-code-reviewer` (`c18fe7c9`: `NOT_READY` `0/4/4`) -> đã xử lý trọn `4/4 MAJOR` + `MINOR` và re-verify toàn bộ.
- **Round 2 (hậu sửa cuối):** **`2/2 VERDICT: READY`**:
  - `brand-spec-reviewer` (`ed8ce9bf-10aa-4db0-b2ff-a2eadcd83de9`): **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR / 0 MINOR`).
  - `brand-code-reviewer` (`c18fe7c9-e5eb-46b3-8bf5-4ce6eca8f54b`): **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR / 2 MINOR` pre-existing phi-chặn, đã ghi `DEBT.md` `B24-DEBT-01`).

## 5. Ký duyệt Human Safety Review (`R3 Simulation`), Hợp nhất `--no-ff` & Kiểm chứng Trực tiếp trên Root (`2026-12-10`)
- **Ký duyệt & Hợp nhất `--no-ff` (`0` xung đột, `0` xóa file, `0` push remote):**
  - Chủ dự án chính thức ký duyệt **Human Safety Review (`R3 Simulation`)** cho Unit cuối `B24-DEBT01-U2B-SECONDARY-IPC-AND-KUKA-E2E` (`c92fc46e` & `c01d9fd4`).
  - `repo-controller-app`: hợp nhất `--no-ff` `debt/b24-u2b-secondary-ipc @ c92fc46e` → **`main @ c89a9256eff523a148068ede362318e086c6ac9a`** (parents `f3f5eeee` + `c92fc46e`, `8` files `+865/-30`, `PROD_DIFF = 64/65 L`, `APP_DIFF_CHECK_RC = 0`, `APP_DIRTY = 0`).
  - `repo-hmi-kuka`: hợp nhất `--no-ff` `debt/b24-u2b-kuka-e2e @ c01d9fd4` → **`main @ 6ae88de291652bb23940aa9e812a93a5b0eb3425`** (parents `597d1a56` + `c01d9fd4`, `4` files `+97/-9`, `PROD_DIFF = 10/25 L`, `KUKA_DIFF_CHECK_RC = 0`, `KUKA_DIRTY = 0`).
- **Kiểm chứng Hậu Hợp nhất trực tiếp trên Root:**
  - Root `repo-controller-app/build` (liên kết `debug_output/HYBRID-AI-V6-RND/reloc_w2_consolidated`): MSVC Release `/W4 /WX` **`ALL_BUILD` `53/53` targets `0W/0E`** (`ROOT_ALL_BUILD_RC = 0`, `ROOT_ALL_BUILD_2_RC = 0`, gồm `robotcontroller_daemon.exe` & `test_b24_debt01_u2b_secondary_ipc_r3.exe`); **`test_b24_debt01_u2b_secondary_ipc_r3 --gtest_repeat=3` `21/21 PASS`** (`0` flake, `ROOT_U2B_REPEAT3_RC = 0`); **`10/10` CTest hồi quy trên root PASS** (`128.47 s`, `ROOT_CTEST_10_RC = 0`).
  - Root `repo-hmi-kuka` (`6ae88de2`): `dotnet build -c Release -p:TreatWarningsAsErrors=true` **`0W/0E`** (`36.07 s`, `ROOT_KUKA_BUILD_RC = 0`); Full `dotnet test` + **Live 3-Process E2E (`ROBOTHMI_E2E_REQUIRE_LIVE=1` trỏ thẳng root `repo-controller-app/build/Release/robotcontroller_daemon.exe` & root `repo-perception-ai/build/Release/robotperception_daemon.exe`) `1007/1007 PASS`** (`48 s`, `[B24_3PROC_E2E_PASS] f058_kill_ms=45.91`, `[B24_LEAK_CHECK] LEAKED_PROCESSES=0`, `ROOT_KUKA_LIVE_E2E_RC = 0`); **`verify_kuka_isolation_gate.ps1` `ALL 4 OUTSOURCE ISOLATION GATES PASSED`** (`4/4` SDK `0.1.1` SHA-256, `0W/0E`, Gate 1 `1006/1006`, Gate 2 `0` leak, Gate 3 `KUKA_ISOLATED_PASS`, Gate 4 `23/23`, `ROOT_KUKA_ISO_GATE_RC = 0`).
  - Root Strict Gate: `./scripts/gate_local.sh --strict` (Git Bash, ưu tiên `High`) **`LOCAL_GATE: PASS`** (`80.95 s`, `Protected checksums: 9/9 PASS`, `repo-contracts: 4/4 [0.12 s]`, `repo-core-kernel: 42/42 [20.37 s]`, `repo-hardware: 8/8 [3.41 s]`, `ROOT_GATE_LOCAL_RETRY_RC = 0`; lượt chạy trước gặp 1 gai Windows Non-RT preemption trên `repo-core-kernel/tests/test_boundary_s_and_lookahead.cpp:208` nguyên trạng [`p50=43.9 µs`, `p99=921.8 µs` vs `100 µs`], không sửa ngưỡng).
  - Kiểm toán tổng thể: **`9/9` root code repos `dirty = 0`**, `WORKSPACE_LEAKED_PROCS = 0`, `C:` trống `9.38 GiB`, `E:` trống `8.74 GiB`.
- **Trạng thái cuối:** **`B24-DEBT-01` ĐÃ ĐÓNG CHÍNH THỨC (`CLOSED_ON_CONSOLIDATED_MAIN`)**. Giữ nguyên **`PENDING_LINUX_HW`** cho chứng nhận Linux `PREEMPT_RT` (`>= 60 s` idle/loaded) và coverage GCC/`gcovr` thật (`Shield 100% line+branch`, `Core >= 85% line`); cấm chạy phần cứng thật.

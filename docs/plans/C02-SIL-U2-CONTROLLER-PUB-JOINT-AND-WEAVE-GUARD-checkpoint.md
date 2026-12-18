# Checkpoint: `C02-SIL-U2-CONTROLLER-PUB-JOINT-AND-WEAVE-GUARD` (`R2`)
Trạng thái: CONSOLIDATED_MAIN (`feat/c02-sil-u2-pub-joint-weave-guard @ d0df4c76` merged `--no-ff` -> `repo-controller-app main @ 098e22b8`; Round-2 Dual Independent Review `2/2 VERDICT: READY`; root `ALL_BUILD` + CTest + Studio Live Dual-Client E2E + `gate_local.sh --strict` PASS; `0` push remote; `PENDING_LINUX_HW`)
Last updated: 2026-12-10

## 1. Commit & Scope Fence Audit
- **Task ID / Risk Tier:** `C02-SIL-U2-CONTROLLER-PUB-JOINT-AND-WEAVE-GUARD` (`R2`).
- **Worktree / Branch / Commit:**
  - Repo: `repo-controller-app`
  - Worktree: `debug_output/C02-SIL/app-u2-wt`
  - Branch: `feat/c02-sil-u2-pub-joint-weave-guard`
  - Commit SHA: **`d0df4c76c66e6a254770fd9772c3eb209ee8bc7b`** (`d0df4c76`)
  - Parent SHA: `c89a9256eff523a148068ede362318e086c6ac9a` (`repo-controller-app main`)
- **Diff & Files (`9` files, `+1162/-14`, `STAGED_PROD_DIFF = 143 <= 150 L`, `CACHED_CHECK_RC = 0`, `WT_DIRTY = 0`):**
  - `include/robotcontroller/ipc/ZmqIpcServer.hpp` (`+2/-1 = 3 L`, `36 L < 100 L`)
  - `src/ipc/ZmqIpcServer.cpp` (`+47/-3 = 50 L`, `153 L`)
  - `include/robotcontroller/ipc/ControllerDaemonHost.hpp` (`+1/-1 = 2 L`, `95 L < 100 L`)
  - `src/ipc/ControllerDaemonHost.cpp` (`+6/-2 = 8 L`, `572 L`)
  - `apps/robotcontroller_daemon_main.cpp` (`+1/-0 = 1 L`, `157 L`)
  - `include/robotcontroller/adapters/WeldJobAdapter.hpp` (`+8/-1 = 9 L`, `66 L < 100 L`)
  - `src/adapters/WeldJobAdapter.cpp` (`+60/-4 = 64 L`, `426 L`)
  - `src/ipc/WeldWorkflowCoordinator.cpp` (`+4/-2 = 6 L`, `541 L`)
  - `tests/test_c02_sil_u2_pub_joint_and_weave_guard.cpp` (`+1033 L`, new, auto-glob)
- **Scope OUT compliance:** `0` sửa `IpcEnvelope.hpp`, `IpcDispatcher.cpp`, `CMakeLists.txt`, `OperationModePolicy.hpp`, `MotionSimRunner.*`, `JobManager.*`, `SafetyShield.*`, `RtCycle.*`, 8 sibling repos (`9/9` root code repos `dirty = 0`), `cypweld`, 9 file niêm phong, `ADR-001..011`; `0` xóa file, `0` merge `main`, `0` push remote.

## 2. Tóm tắt Triển khai Kỹ thuật
1. **`PUB JOINT_TELEMETRY` (`ipc/1.1`, Quyết định `D1`):**
   - `ZmqIpcServer::PublishJointTelemetrySnapshot(...)` (`noexcept`) phát phong bì `ipc/1.1` `type = "JOINT_TELEMETRY"` với `ts_ms = dispatcher_.NextMonotonicMs()`, `correlation_id` kiểm chuẩn `IsPrintableCorrId` (`1..128` ASCII `0x21..0x7E`, fallback `"pub-joint"`), payload tạo từ `planning::ComputeAuthoritativeTcpPose11` + `planning::BuildJointPositionsPayloadJson` + `"ok": true` khớp 1:1 đủ 14 trường với `GET_JOINT_POSITIONS` (`IpcCodec.TryReadJointPositions` của HMI SDK `v0.1.1`).
   - Fail-closed toàn phần: đồng bộ `active_model_ready_` trong `Start()`/`Stop()`/`PollOnce()` (`SyncActiveModelOnSelectReply` khớp 1:1 `SELECT_ROBOT_MODEL_ACK` vs lỗi xóa `active_model_id_` dưới E-stop/fault), kiểm `!running_`, `!active_model_ready_`, `!runner.IsConfigured()`, `MatchesCertifiedSafetyTcp`, `ComputeAuthoritativeTcpPose11`, và `std::isfinite` trên `q11`/`qd11`/`tcp_xyz`/`tcp_rpy`.
   - `ControllerDaemonConfig::pub_joint_telemetry_cycles = 25` (`40 Hz` khi đã cấu hình robot, hợp lệ `0..1000000`, `0` tắt; tăng `joint_pub_seq` chỉ khi phát thành công) và cờ CLI `--pub-joint-cycles <0..1000000>` (`apps/robotcontroller_daemon_main.cpp`, sai thoát mã `2`).
2. **Hàng rào `weave_ownership` fail-closed chống double-weaving (`"weld-job/0.1"`):**
   - `WeldJobAdapter.{hpp,cpp}`: thêm `WeaveOwnership { UNSPECIFIED, NONE, UPSTREAM_PREEXPANDED, CONTROLLER_PARAMETRIC }`, `WeldJobImportStatus::CONFLICTING_WEAVE_OWNERSHIP = 14`, kiểm trùng khóa JSON đệ quy theo từng object (`key_stack`, chặn độ sâu `>= 64`) chống vượt chốt bằng `last-key-wins`, kiểm tra tùy chọn `"weave_ownership"` & `"trajectory_contains_weave"` (sai kiểu/giá trị lạ -> `PARSE_ERROR`, 3 mâu thuẫn nội tại & 3 nhánh double-weaving -> `CONFLICTING_WEAVE_OWNERSHIP` kèm `Fail()` xóa sạch `out_job`), giữ tương thích ngược 100% khi bỏ trống.
   - `WeldWorkflowCoordinator.cpp`: ánh xạ `CONFLICTING_WEAVE_OWNERSHIP -> IpcErrorCode::PREFLIGHT_FAILED` (bao phủ `IMPORT_WELD_JOB`, `WEAVE_CONFIG` hậu-import tự rollback `prev_wv`, và `START_JOB` re-import), trả thêm `"weave_ownership"` và trường additive `"trajectory_contains_weave"` trong ack `WELD_JOB_IMPORTED`.

## 3. Bằng chứng Kiểm chứng Hậu Sửa Cuối (`d0df4c76`)
- **TDD Red:** Xác nhận đỏ trước mã sản phẩm (`TDD_RED_RC = 1`).
- **Build MSVC Release `/W4 /WX` (`debug_output/C02-SIL/app-u2-build`, liên kết `debug_output/HYBRID-AI-V6-RND/reloc_w2_consolidated`):** `robotcore_controller.lib`, `robotcontroller_daemon.exe` và `8` test targets **`0W/0E`**.
- **New Test Repeat (`test_c02_sil_u2_pub_joint_and_weave_guard --gtest_repeat=3`):** **`15/15 PASS`** (`22.8 / 22.9 / 22.9 s`, `0` flake — gồm Unit matrix, duplicate keys + stale `out_job` wipe, UTF-8 BOM file, IPC rollback + `weld_job_json` + negative `START_JOB` sau `WELD_WEAVE_CATALOG_UPSERT(activate=true)`, lifecycle boot/runtime E-stop parity + unsynced tool + bad `cid`, Live subprocess 2-client `SUB JOINT_TELEMETRY` exact 14-field parity `<= 1e-9` + CLI `--pub-joint-cycles`, Fuzz 300).
- **Regression CTest (`8/8`):** **`8/8 = 100% PASS`** (`87.55 s`, `LEAKED_DAEMONS = 0`): `test_b24_debt01_u2b_secondary_ipc_r3`, `test_c02_sil_u2_pub_joint_and_weave_guard`, `test_cypweld_adapter`, `test_daemon_out_of_process`, `test_e3_commissioning_slice`, `test_ipc_e2e_slice`, `test_spline_cell_ipc_and_debt01`, `test_weld_daemon_ipc`.
- **Strict Local Gate (`./scripts/gate_local.sh --strict`, Git Bash `High` priority trên máy nhàn rỗi sau gai Windows Non-RT host load):** **`LOCAL_GATE: PASS`** (`Protected checksums: 9/9 PASS`, `repo-contracts: 4/4 [0.12 s]`, `repo-core-kernel: 42/42 [19.79 s]`, `repo-hardware: 8/8 [3.09 s]`).
- **Vệ sinh:** `9/9` root code repos `dirty = 0`, `WT_DIRTY = 0`, `WORKSPACE_LEAKED_PROCS = 0`, `C:` `7.46 GiB`, `E:` `7.86 GiB`.

## 4. Dual Independent Read-Only Review (`R2`)
- **Round 1:** `brand-spec-reviewer` (`8511ea96`: `READY` `0/0/3`) & `brand-code-reviewer` (`e2140b68`: `NOT_READY` `0/2/5`) -> đã đóng trọn `2/2` `MAJOR` (`active_model_ready_` đồng bộ fail-closed với `SELECT_ROBOT_MODEL` & chặn duplicate JSON keys đệ quy `WeldJobAdapter.cpp`) cùng toàn bộ các `MINOR` trong phạm vi và tái kiểm chứng đầy đủ.
- **Round 2 (hậu sửa cuối):** **`2/2 VERDICT: READY`**:
  - `brand-spec-reviewer` (`8511ea96-3f0b-4bbe-8a47-c08b75540d65`): **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR / 0 MINOR`).
  - `brand-code-reviewer` (`e2140b68-757a-4727-92e5-af5ce8431257`): **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR / 3 MINOR` phi-chặn).
- 3 điểm `MINOR` phi-chặn Vòng 2 đã ghi vào `DEBT.md` `C02-SIL-U2-DEBT-01`.

## 5. Hợp nhất `--no-ff` & Kiểm chứng Trực tiếp trên Root (`2026-12-10`)
- **Root Merge Commit:** **`098e22b85016ff00aecef7a245939aeda082ae39`** (`098e22b8`) trên `repo-controller-app main`, parents `c89a9256` + `d0df4c76`, `0` xung đột, `9` files `+1162/-14`, `STAGED_PROD_DIFF = 143 <= 150 L`, `DIFF_CHECK_RC = 0`, `dirty = 0`, `0` xóa file, `0` push remote.
- **Root `ALL_BUILD` (`repo-controller-app/build`, MSVC Release `/W4 /WX`, liên kết `debug_output/HYBRID-AI-V6-RND/reloc_w2_consolidated`):** **`0W/0E`** (`406.17 s`, `RELEASE_EXES = 55`, gồm `robotcontroller_daemon.exe` & `test_c02_sil_u2_pub_joint_and_weave_guard.exe`).
- **Root New Test Repeat (`test_c02_sil_u2_pub_joint_and_weave_guard --gtest_repeat=3`):** **`15/15 PASS`** (`23.1 / 26.3 / 23.6 s`, `0` flake).
- **Root Regression CTest (`8/8`):** **`8/8 = 100% PASS`** (`93.83 s`, `ROOT_STEP2_LEAKED_DAEMONS = 0`).
- **Root Studio Live 3-Process + Dual-Client SW08 SIL E2E (`repo-hmi-studio @ 2a13d966`, `ROBOTHMI_E2E_REQUIRE_LIVE=1` nối thẳng `robotcontroller_daemon.exe` mới tại root `098e22b8` & `robotperception_daemon.exe @ ac0dc88b`):** **`2/2 PASS`** (`14.18 s`):
  - `[C02_SIL_U1_DUAL_CLIENT_E2E_PASS] fresh_ticks=187 stale_before_kill=0 fk_samples=187 max_fk_err_mm=0.000E+000 f058_kill_ms=42.09 LEAKED_PROCESSES=0`
  - `[B25_STUDIO_3PROC_E2E_PASS] f058_kill_ms=36.86 frozen_sha=02f5ef6dcc7c shadow_d9_rows=2 replay_d1=5821 replay_max_skew_ns=0 LEAKED_PROCESSES=0`
- **Root `./scripts/gate_local.sh --strict` (`High`):** **`LOCAL_GATE: PASS`** (`Protected checksums: 9/9 PASS`, `repo-contracts: 4/4 [0.28 s]`, `repo-core-kernel: 42/42 [25.39 s]`, `repo-hardware: 8/8 [3.47 s]`).
- **Vệ sinh Root:** `9/9` root code repos `dirty = 0` (`repo-controller-app @ 098e22b8`, `repo-hmi-studio @ 2a13d966`, 7 sibling repos giữ nguyên HEAD), `WORKSPACE_LEAKED_PROCS = 0`, `C:` `7.50 GiB`, `E:` `7.73 GiB`.

## 6. Checklist & Lệnh Khởi Chạy Bài Test Liên Thông 3 Tiến Trình Dual-3D Digital Twin SIL (`SW08`)
- **Điều kiện an toàn giữ cứng:** `DRY_RUN` / Simulation-only trên Windows; `hardware_validated=false`, `live_arc_execution_authorized=false`, `PENDING_LINUX_HW`.
- **Tiến trình 1 — Controller Daemon (`repo-controller-app main @ 098e22b8`, mặc định phát `PUB JOINT_TELEMETRY` `40 Hz` = `25` chu kỳ):**
  ```powershell
  & "E:\DEV_CONTEXT_PROJECTs\generic_robot_control\repo-controller-app\build\Release\robotcontroller_daemon.exe" `
    --rep tcp://127.0.0.1:5555 --pub tcp://127.0.0.1:5556 `
    --packages-dir "E:\DEV_CONTEXT_PROJECTs\generic_robot_control\repo-controller-app\tests\fixtures" `
    --jobs-dir "E:\DEV_CONTEXT_PROJECTs\generic_robot_control\debug_output\C02-SIL\live_run\jobs" `
    --data-root "E:\DEV_CONTEXT_PROJECTs\generic_robot_control\debug_output\C02-SIL\live_run\data" `
    --session-id sw08_sil_run01 --initial-model robot_package_e2_valid `
    --pub-heartbeat-cycles 50 --pub-joint-cycles 25 --max-runtime-ms 0
  ```
- **Tiến trình 2 — Controller 3D Digital Twin HMI (`repo-hmi-studio main @ 2a13d966`):**
  ```powershell
  & "E:\DEV_CONTEXT_PROJECTs\generic_robot_control\repo-hmi-studio\src\RobotHmi.Studio.App\bin\Release\net8.0\win-x64\RobotHmi.Studio.exe" `
    --rep tcp://127.0.0.1:5555 --pub tcp://127.0.0.1:5556 `
    --packages-dir "E:\DEV_CONTEXT_PROJECTs\generic_robot_control\repo-controller-app\tests\fixtures" `
    --robot-yaml "robot_package_e2_valid.yaml" `
    --display-mesh-root "<thu_muc_xuat_SW07_CAD>" `
    --display-mesh "<ten_file_cad_display_mesh.json>" `
    --robot-base-xyz-rpy-deg "0,0,0,0,0,0"
  ```
- **Tiến trình 3 — `WeldStudio.exe` (`cypweld` / mốc `SW08`, dùng gói NuGet HMI SDK `v0.1.1` từ `debug_output/HMI-SDK-011/nupkg_main`):**
  1. Kết nối `ZmtpReqClient` -> `tcp://127.0.0.1:5555` & `ZmtpSubClient` -> `tcp://127.0.0.1:5556` (`ipc/1.1` `HELLO`).
  2. Trình tự chuẩn: `SELECT_ROBOT_MODEL` (`robot_package_e2_valid`, nếu không truyền `--initial-model`) -> `START_HOMING` -> `SET_WELD_RECIPE` -> `IMPORT_WELD_JOB` (`"weld-job/0.1"`, ghi rõ `"weave_ownership": "upstream_preexpanded"` + `"trajectory_contains_weave": true` nếu quỹ đạo đã khai triển weave, hoặc `"controller_parametric"` nếu giao controller bung weave; dùng `"job_id"` trỏ file trong `--jobs-dir` khi vượt `64 KiB`) -> `START_JOB` với `allow_t1_dry_run: true` (hoặc `MANUAL_T2` + `deadman_held` + `WELD_SET_DRY_RUN`).
  3. Nhận luồng `PUB` `JOINT_TELEMETRY` (`ipc/1.1`, `40 Hz`, đọc thẳng bằng `IpcCodec.TryReadJointPositions`) & `WELD_STATE` để đồng bộ robot 3D và hồ quang dry-run 1:1 với `RobotHmi.Studio.exe`.

## 7. Giới hạn & Bước kế tiếp
- Đã hợp nhất trọn bộ cả `C02-SIL-U1` (`repo-hmi-studio @ 2a13d966`) lẫn `C02-SIL-U2` (`repo-controller-app @ 098e22b8`) vào root `main`; giữ nguyên worktrees `debug_output/C02-SIL/{studio-u1-wt,app-u2-wt}` (`0` xóa file chưa duyệt) và `0` push remote.
- Giữ nguyên **`PENDING_LINUX_HW`**, `hardware_validated=false`, `live_arc_execution_authorized=false`.

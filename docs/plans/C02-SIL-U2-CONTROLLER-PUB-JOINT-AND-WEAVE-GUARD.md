# Plan: `C02-SIL-U2-CONTROLLER-PUB-JOINT-AND-WEAVE-GUARD` (`R2`)
Trạng thái: CONSOLIDATED_MAIN (`d0df4c76` merged `--no-ff` into `repo-controller-app main @ 098e22b8`, Round-2 Dual Review `2/2 VERDICT: READY`, root `ALL_BUILD` + `15/15` + `8/8` CTest + Studio Live Dual-Client E2E + `gate_local.sh --strict` PASS, `0` push remote, `PENDING_LINUX_HW`)
Last updated: 2026-12-10
Parent Baseline: `repo-controller-app main @ c89a9256` (`B24-DEBT-01` closed), `repo-hmi-studio main @ 2a13d966` (`C02-SIL-U1` merged), `repo-hmi main @ 0df849c1` (HMI SDK `v0.1.1`)
Worktree / Branch: `debug_output/C02-SIL/app-u2-wt` (`feat/c02-sil-u2-pub-joint-weave-guard`)

## 1. Mục tiêu
Hoàn thiện nửa `repo-controller-app` cho kịch bản **Dual-3D Digital Twin SIL 3 tiến trình** (`WeldStudio.exe` + `RobotHmi.Studio.exe` đồng thời kết nối `robotcontroller_daemon.exe`) mà không đổi ABI `ipc/1.1` và không đụng đường RT/SafetyShield:
1. **`PUB JOINT_TELEMETRY` (`ipc/1.1`, Quyết định `D1`):**
   - Bổ sung `ZmqIpcServer::PublishJointTelemetrySnapshot(const std::string& correlation_id = "pub-joint") noexcept` phát phong bì `ipc/1.1` `type = "JOINT_TELEMETRY"`, `ts_ms = dispatcher_.NextMonotonicMs()`, payload tạo trực tiếp bởi `planning::ComputeAuthoritativeTcpPose11` + `planning::BuildJointPositionsPayloadJson` (khớp 1:1 `GET_JOINT_POSITIONS`, gồm `"ok": true`, `q_rad`, `qd_rad_s`, `q11`, `qd11`, `q_min11`, `q_max11`, `active_joints`, `arm_dof`, `joint_kind_mask11`, `tcp_id`, `frame_id`, `tcp_xyz_mm`, `tcp_rpy_rad`); fail-closed trả `false` nếu `!running_`, `!runner.IsConfigured()`, hoặc FK thất bại.
   - Bổ sung `ControllerDaemonConfig::pub_joint_telemetry_cycles = 25` (`40 Hz` khi `runner_->IsConfigured()`, phạm vi hợp lệ `0..1000000`, `0` = tắt) và cờ CLI `--pub-joint-cycles <0..1000000>` trên `apps/robotcontroller_daemon_main.cpp`.
2. **Hàng rào `weave_ownership` fail-closed chống double-weaving trên `"weld-job/0.1"`:**
   - Thêm `enum class WeaveOwnership : uint8_t { UNSPECIFIED = 0, NONE = 1, UPSTREAM_PREEXPANDED = 2, CONTROLLER_PARAMETRIC = 3 }` và `WeldJobImportStatus::CONFLICTING_WEAVE_OWNERSHIP = 14` trong `WeldJobAdapter.{hpp,cpp}`.
   - Hỗ trợ 2 trường tùy chọn ở mức gốc JSON `"weld-job/0.1"`: `"weave_ownership"` (`"none" | "upstream_preexpanded" | "controller_parametric"`) và `"trajectory_contains_weave"` (`bool`).
   - Fail-closed: sai kiểu/giá trị lạ -> `PARSE_ERROR`; mâu thuẫn nội tại (`"controller_parametric"` + `trajectory_contains_weave==true`, hoặc `"upstream_preexpanded"` + `trajectory_contains_weave==false`) -> `CONFLICTING_WEAVE_OWNERSHIP`; xung đột double-weaving (`weave.pattern != NONE` với `"upstream_preexpanded"` / `"none"` / `trajectory_contains_weave==true`) -> `CONFLICTING_WEAVE_OWNERSHIP`; bỏ trống cả 2 trường giữ `UNSPECIFIED` tương thích ngược 100%.
   - Ánh xạ `CONFLICTING_WEAVE_OWNERSHIP -> IpcErrorCode::PREFLIGHT_FAILED` và trả thêm `"weave_ownership"` trong ack `WELD_JOB_IMPORTED` tại `WeldWorkflowCoordinator.cpp`.

## 2. Files Allowed (chỉ `repo-controller-app`, trần product diff `<= 150 L`)
- `include/robotcontroller/ipc/ZmqIpcServer.hpp`
- `src/ipc/ZmqIpcServer.cpp`
- `include/robotcontroller/ipc/ControllerDaemonHost.hpp`
- `src/ipc/ControllerDaemonHost.cpp`
- `apps/robotcontroller_daemon_main.cpp`
- `include/robotcontroller/adapters/WeldJobAdapter.hpp`
- `src/adapters/WeldJobAdapter.cpp`
- `src/ipc/WeldWorkflowCoordinator.cpp`
- New test: `tests/test_c02_sil_u2_pub_joint_and_weave_guard.cpp` (auto-glob, `0` sửa `CMakeLists.txt`)

## 3. Scope OUT
- `0` sửa `IpcDispatcher.cpp`, `CMakeLists.txt`, `OperationModePolicy.hpp`, `MotionSimRunner.*`, `JobManager.*`, `SafetyShield.*`, `RtCycle.*`.
- `0` sửa 8 sibling repos, `cypweld`, 9 file niêm phong, `ADR-001..011`.
- `0` xóa file, `0` merge `main`, `0` push remote; giữ nguyên `PENDING_LINUX_HW`, `hardware_validated=false`, `live_arc_execution_authorized=false`.

## 4. Kế hoạch kiểm chứng bắt buộc (`R2`)
1. TDD Red trước khi sửa mã production.
2. Build MSVC Release `/W4 /WX` `0W/0E` liên kết `debug_output/HYBRID-AI-V6-RND/reloc_w2_consolidated`.
3. `test_c02_sil_u2_pub_joint_and_weave_guard --gtest_repeat=3` PASS `100%` (Unit, Adversarial/Fuzz, Live out-of-process 2-client `SUB JOINT_TELEMETRY` parity vs `GET_JOINT_POSITIONS`, CLI `--pub-joint-cycles`, ma trận `weave_ownership` + `WEAVE_CONFIG` rollback).
4. Hồi quy CTest `ZMQ_SUB`/weld/IPC (`test_daemon_out_of_process`, `test_weld_daemon_ipc`, `test_ipc_e2e_slice`, `test_e3_commissioning_slice`, `test_b24_debt01_u2b_secondary_ipc_r3`, `test_spline_cell_ipc_and_debt01`) PASS `100%`.
5. `./scripts/gate_local.sh --strict` PASS (`9/9` checksums, `4/4 + 42/42 + 8/8`).
6. Dual Independent Read-Only Review (`brand-spec-reviewer` + `brand-code-reviewer`) đạt `2/2 VERDICT: READY`, re-verify hậu sửa cuối, local commit sạch (`STAGED_PROD_DIFF <= 150 L`, `git diff --cached --check` sạch, `9/9` root repos `dirty = 0`).

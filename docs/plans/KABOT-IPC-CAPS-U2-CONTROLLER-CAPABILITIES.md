# Plan — `KABOT-IPC-CAPS-U2-CONTROLLER-CAPABILITIES` (`R2`)

**Trạng thái:** `COMPLETED_AND_CONSOLIDATED_MAIN` — Approved (`D1-A`, `D2-A`, `D3: commit + merge --no-ff`)
**Last updated:** 2026-12-14
**Risk Tier:** `R2` (IPC contract `ipc/1.2` & capability discovery)
**Target Repo / Base:** `repo-controller-app main @ 44dbe411` → consolidated `main @ 9ce0b179` (`79bbddf5`, `TREE_EQUAL = True`)
**Worktree / Branch:** `debug_output/KABOT-IPC-CAPS-U2/app-wt` (`r2/kabot-ipc-caps-u2-controller-capabilities`)

---

## 1. Goal & Scope Fence

Nâng `repo-controller-app` lên `ipc/1.2` tương thích ngược 100% với `ipc/1.0`/`ipc/1.1` (kể cả HMI SDK `v0.1.4`), công bố capability block 4 nhóm (`morphology`, `process`, `backend`, `control_authority`) trong `HELLO_ACK` và lệnh read-only `GET_CONTROLLER_CAPABILITIES`, đồng thời tách tường minh 4 trường backend identity (`backend_kind`, `driver_family`, `execution_model`, `hardware_validated`) trong `GET_STATUS` khỏi cờ simulation CiA-402 (`KABOT-IPC-CAPS-U1-GAP-01 #1–#2`).

- **Files Allowed:**
  - `include/robotcontroller/ipc/ControllerCapabilities.hpp` (NEW, `< 100 L`)
  - `src/ipc/ControllerCapabilities.cpp` (NEW, auto-discovered, `<= 450 L`)
  - `include/robotcontroller/ipc/IpcEnvelope.hpp` (`< 100 L`)
  - `src/ipc/IpcDispatcher.cpp` (`<= 500 L`)
  - `tests/test_kabot_ipc_caps_u2.cpp` (NEW, auto-discovered)
  - `tests/test_ipc_v11_modules_and_compat.cpp` (intentional `1.1 -> 1.2` updates at `:86,88` & U1 baseline cases `:668-848`)
  - `docs/plans/KABOT-IPC-CAPS-U2-CONTROLLER-CAPABILITIES.md`
  - `docs/plans/KABOT-IPC-CAPS-U2-CONTROLLER-CAPABILITIES-checkpoint.md`
  - `CURRENT_STATE.md`, `DEBT.md`, `shared_status/FROM_GENERIC_CONTROLLER.md`
- **Scope OUT:** `0` sửa `CMakeLists.txt`, `MotionSimRunner.*`, `IMotionFeedbackPort`, `MailboxFeedbackPort.*`, `SafetyShield.*`, `RtCycle.*`, `abi_rt_v1.h`, `repo-hmi`/`repo-hmi-kuka`/`repo-hmi-cobot`/sibling repos/`Robot_controller`/`ADR-001..013`/9 file niêm phong; `0` mastership `R3`; `0` xóa file; `0` push remote.

---

## 2. Thiết kế `ipc/1.2` & 4 Nhóm Capability (`D1-A`)

### 2.1 Version Negotiation (`ipc/1.0`, `ipc/1.1`, `ipc/1.2`, `ipc/1.3+`)
- `kIpcSchemaV12 = "ipc/1.2"`.
- Hàm `NegotiateSchemaV1Version(client_ver)`:
  - `minor == 0` → `"ipc/1.0"`
  - `minor == 1` → `"ipc/1.1"` (giữ 100% tương thích ngược HMI SDK `v0.1.4` KUKA/Cobot/Studio)
  - `minor >= 2` → `"ipc/1.2"` (clamped về `server_max_version`)
- `HELLO_ACK`: `ok=true`, `negotiated_version`, `server_max_version="ipc/1.2"`, `client_version`, `supported_schemas=["ipc/1.0","ipc/1.1","ipc/1.2"]`, `capabilities={morphology, process, backend, control_authority}`.
- Lệnh read-only `GET_CONTROLLER_CAPABILITIES` → trả `CONTROLLER_CAPABILITIES` với `ok=true`, `schema_max_version="ipc/1.2"`, `capabilities={...}` (cho phép làm mới capability sau `SELECT_ROBOT_MODEL` mà không cần chạy lại `HELLO`).
- `BuildStatusEnvelope` (`GET_STATUS` & PUB `STATUS`): gắn 4 trường phẳng additive `backend_kind`, `driver_family`, `execution_model`, `hardware_validated` (giữ `STATUS` PUB envelope trên `ipc/1.0` & `JOINT_TELEMETRY` PUB trên `ipc/1.1` để 100% tương thích `v0.1.4`).

### 2.2 Fail-Closed `BackendDescriptor` & 4 Nhóm `capabilities`
- `ControllerBackendKind`: `SIMULATED` (mặc định), `ETHERCAT_CIA402`, `SMC606_STREAM`.
- `ExecutionModelKind`: `CYCLIC_SETPOINT` (mặc định), `SEGMENT_STREAM`.
- `NormalizeBackendDescriptor(BackendDescriptor)` cưỡng chế fail-closed:
  - Khi `backend_kind == SIMULATED`: luôn ép `is_simulation = true`, `hardware_validated = false`, `driver_family = "SIMULATED_DRIVE"`.
  - Khi `backend_kind == SMC606_STREAM`: luôn ép `execution_model = SEGMENT_STREAM`, `hardware_validated = false` (chưa có commissioning phần cứng).
  - Trong phạm vi `PENDING_LINUX_HW`, `hardware_validated` luôn được giữ `false` trên mọi đường sản phẩm mặc định; `live_arc_execution_authorized` luôn `false`.
- 4 nhóm trong `capabilities`:
  1. **`morphology`**: `configured`, `active_model_id`, `robot_name`, `kinematics_family` (`UNCONFIGURED` / `LEGACY_6R_DH` / `URDF_NDOF`), `arm_dof`, `num_joints`, `num_external_axes`, `joint_kind_mask11`, `supports_5dof_plus_e1`, `supports_legacy_8dof_positioner_rpc`.
  2. **`process`**: `arc_welding`, `live_arc_execution_authorized` (`false`), `laser_seam_tracking`, `laser_3d_processing` (`false`), `staged_weld_job`, `hybrid_burst_ir`, `bounded_autonomy`.
  3. **`backend`**: `backend_kind`, `driver_family`, `execution_model`, `is_simulation`, `hardware_validated`, `cia402_sim_supervision_present`.
  4. **`control_authority`**: `role_model` (`"DAEMON_GLOBAL_ROLE"`), `current_user_role`, `exclusive_mastership_enforced` (`false`), `studio_allowlist_server_enforced` (`false`), `hardware_safety_owned` (`true`), `operation_mode`.

---

## 3. Kế hoạch Kiểm chứng & Hoàn tất

1. Build MSVC 2022 x64 Release `/W4 /WX` **`0W/0E`** (product diff `<< 800 L`, headers `< 100 L`, `IpcDispatcher.cpp <= 500 L`).
2. `test_kabot_ipc_caps_u2 --gtest_repeat=3`, `test_ipc_v11_modules_and_compat --gtest_repeat=3`, `test_studio_unify_ipc --gtest_repeat=3`, `test_c02_sil_u2_pub_joint_and_weave_guard`, `test_weld_daemon_ipc`, `test_ndof_plan_and_d1` **`100% PASS`**.
3. Live Compatibility Check (read-only): root `RobotHmi.Cobot.exe --headless-smoke` (`v0.1.4`, `0` sửa C#) nối trực tiếp `robotcontroller_daemon.exe` U2 `ipc/1.2` PASS.
4. `./scripts/gate_local.sh --strict` (`High`) **`LOCAL_GATE: PASS (9/9)`**.
5. Dual Independent Read-Only Review (`brand-spec-reviewer` + `brand-code-reviewer`) **`2/2 VERDICT: READY`** (`0 BLOCKER / 0 MAJOR`) + re-verify sau lần sửa cuối.
6. Local commit trên `r2/kabot-ipc-caps-u2-controller-capabilities` → `--no-ff` merge về root `repo-controller-app main` (`TREE_EQUAL = True`) → re-verify trên root build & `gate_local.sh --strict` → cập nhật checkpoint, `CURRENT_STATE.md`, `DEBT.md` và `shared_status/FROM_GENERIC_CONTROLLER.md`.

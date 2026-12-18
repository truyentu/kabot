# Plan — `KABOT-IPC-CAPS-U1-CONTRACT-BASELINE` (`R2`)

**Trạng thái:** `COMPLETED_AND_CONSOLIDATED_MAIN` — Local commit `e976c9c4` → `--no-ff` merged vào `repo-controller-app main @ 44dbe411` (`TREE_EQUAL = True`, Round-2 Dual Review `2/2 READY 0/0/0`, Root `21/21 + 15/15 PASS`, `gate_local.sh --strict PASS 9/9`)
**Last updated:** 2026-12-14
**Risk Tier:** `R2` (IPC contract & regression characterization)
**Target Repo / Base:** `repo-controller-app main @ 6e26c17`
**Worktree / Branch:** `debug_output/KABOT-IPC-CAPS-U1/app-wt` (`r2/kabot-ipc-caps-u1-contract-baseline`)

---

## 1. Goal & Scope Fence

Khóa baseline hành vi wire thực tế của `repo-controller-app` cho `HELLO` version negotiation, robot morphology (`6R` vs `5-DOF+E1`), backend identity và khoảng trống authority/mastership trước khi thiết kế `ipc/1.2` (`U2`), nâng HMI SDK (`U3`), tháo suy luận CiA-402 khỏi KUKA/Cobot (`U4A/B`) và triển khai mastership (`CONTROL-AUTH-U1`).

- **Files Allowed:**
  - `docs/plans/KABOT-IPC-CAPS-U1-CONTRACT-BASELINE.md`
  - `repo-controller-app/tests/test_ipc_v11_modules_and_compat.cpp`
  - `repo-controller-app/tests/test_studio_unify_ipc.cpp`
  - `docs/plans/KABOT-IPC-CAPS-U1-CONTRACT-BASELINE-checkpoint.md`
  - `CURRENT_STATE.md`, `DEBT.md`
- **Scope OUT:** `0` sửa production code (`src/`, `include/`), `0` sửa `CMakeLists.txt`, `0` sửa `ADR-001..013` / 9 file niêm phong / `SafetyShield` / `RtCycle` / `abi_rt_v1.h`, `0` đụng `repo-hmi`/UI/sibling repos/`Robot_controller`, `0` xóa file, `0` push/merge/commit khi chưa được cấp quyền local commit.
- **Limits preserved:** `PENDING_LINUX_HW`, `hardware_validated=false`, `live_arc_execution_authorized=false`.

---

## 2. Ma trận Hiện trạng (`[CURRENT]`) vs Đề xuất `ipc/1.2` (`[TARGET U2+]`)

| Hạng mục | `[CURRENT]` Wire thực tế (`6e26c17`) | `[TARGET U2+]` Đề xuất cho `ipc/1.2` | Fallback cho server cũ (`1.0`/`1.1`) |
|---|---|---|---|
| **Version negotiation (`HELLO`)** | `CheckSchemaVersion` chấp nhận mọi `ipc/1.<digits>` (từ chối major `!= 1` bằng `UNSUPPORTED_SCHEMA_VERSION`); `HELLO_ACK` kẹp `negotiated_version` về `ipc/1.0` hoặc `ipc/1.1`, lặp lại `client_version`, `server_max_version="ipc/1.1"`, `supported_schemas=["ipc/1.0","ipc/1.1"]`. | Nâng `server_max_version="ipc/1.2"`, `supported_schemas=["ipc/1.0","ipc/1.1","ipc/1.2"]`; bảo toàn kẹp xuống `1.0`/`1.1` cho client cũ. | Client `1.2` gửi `HELLO` với `ipc/1.2`: server `1.1` kẹp về `negotiated_version="ipc/1.1"` không lỗi; server `1.0` không có `HELLO` → fallback `ipc/1.0`. |
| **Forward-compat extra fields** | `ParseRequestEnvelope` & `HELLO` bỏ qua an toàn các field bổ sung ở top-level và trong `payload`. | Thêm optional fields trong `HELLO_ACK` & envelope mà không làm vỡ parser cũ. | Server cũ bỏ qua field mới trong request; client mới kiểm tra sự vắng mặt của `capabilities` để suy về tập tính năng bảo thủ. |
| **Capability discovery** | `HELLO_ACK` **không** chứa `capabilities`, `backend_kind`, `control_authority`. Cả KUKA & Cobot dùng danh sách tĩnh (`B24-DEBT-03`). | Tách 4 nhóm độc lập do controller công bố: `morphology`, `process`, `backend`, `control_authority`. | Không có `capabilities` trong `HELLO_ACK` → client dùng default capability tối thiểu, không giả định phần cứng thật. |
| **Morphology (`6R` vs `5+1`)** | `GET_ROBOT_CATALOG`, `GET_ACTIVE_ROBOT`, `GET_JOINT_POSITIONS`, `JOINT_TELEMETRY` PUB và `GET_EXTERNAL_AXES` đã phân tách `arm_dof`, `num_joints`, `num_external_axes`, `joint_kind_mask11`, `joints_rad` (mixed SI theo mask), `external_axes_rad`. | Giữ nguyên schema hiện có; gắn thêm tóm tắt `morphology` trong capability block + gói KABOT `5-DOF+E1` production sau characterization `P4a`. | Đọc trực tiếp từ `GET_ACTIVE_ROBOT` / `GET_JOINT_POSITIONS` như hiện hành. |
| **Backend identity** | `GET_STATUS`, `GET_IO_STATE`, `GET_WAVE8_CELL_OPS_STATE` **không** có `backend_kind`/`driver_family`/`hardware_validated`/`execution_model`. `STEP_CIA402_DRIVE_STATE` cho phép bật `cia402_armed`/`cia402_fault_latched` trên `SimulatedFeedbackPort`, khiến HMI hiểu nhầm `[HW — CiA-402]`. | Tách tường minh `backend_kind` (`SIMULATED`/`ETHERCAT_CIA402`/`SMC606_STREAM`), `execution_model` (`CYCLIC_SETPOINT`/`SEGMENT_STREAM`), `hardware_validated` (`bool`). | Vắng mặt `backend_kind` → luôn coi là chưa xác nhận phần cứng (`SIMULATED / UNVERIFIED`). |

---

## 3. Phân tích Authority, Studio Staging & Exclusive Ownership

- **Đang được daemon enforce (`[CURRENT]`):**
  - Mode policy (`OperationModePolicy.hpp`): `AUTO` chặn `JOG_JOINT`/`SET_DIGITAL_OUTPUT_SAFE` (`MODE_FORBIDDEN`); `MANUAL_T1` chặn `START_JOB` khi thiếu `allow_t1_dry_run=true` (`MODE_FORBIDDEN`).
  - Role gate cục bộ: `RESTORE_CONTROLLER_BACKUP` chặn `OPERATOR` (`MODE_FORBIDDEN`), cho phép `EXPERT`/`ADMIN`.
  - Safety override trap: `OVERRIDE_SAFETY`, `BYPASS_ESTOP`, `CLEAR_ESTOP`, `DISABLE_SHIELD` luôn trả `FORBIDDEN_SAFETY_OVERRIDE` ở mọi version (`1.0`/`1.1`/`1.2`) kể cả khi `user_role == ADMIN`.
- **Khoảng trống chưa được daemon enforce (`[CURRENT GAP -> CONTROL-AUTH-U1 R3]`):**
  - `ZmqIpcServer` dùng socket `REP` không định danh client; `IpcEnvelope` không mang `client_id` / `session_token` / `mastership_lease`.
  - `user_role_` lưu toàn cục trên `NabotWeldAndDiagIpcModule`: client A nâng quyền `EXPERT` làm client B tức thì thấy/hưởng quyền `EXPERT`.
  - Allowlist 5 lệnh của `RobotController.Studio` (`GET_STATUS`, `GET_JOINT_POSITIONS`, `SELECT_ROBOT_MODEL`, `SET_WELD_RECIPE`, `IMPORT_WELD_JOB`) mới enforce phía client; client thứ 2 (kể cả khi gửi metadata `client_kind="STUDIO_READONLY"`) vẫn gọi được `JOG_JOINT` và `START_JOB(allow_t1_dry_run=true)` dưới `MANUAL_T1`.

---

## 4. Kế hoạch Characterization Tests (0 sửa production)

1. **`tests/test_ipc_v11_modules_and_compat.cpp`:**
   - `KabotIpcCapsU1_HelloVersionNegotiationForwardCompatAndSafetyTraps`: phủ `ipc/1.0`, `ipc/1.1`, future minor `ipc/1.2` & `ipc/1.99` (kẹp `negotiated_version="ipc/1.1"`, giữ `client_version`), unsupported major (`ipc/0.9`, `ipc/2.0`, `ipc/99.0`), missing/malformed `schema_version`, extra fields ở cả top-level envelope lẫn `HELLO` payload, xác nhận vắng mặt `capabilities`/`backend_kind`/`control_authority`, và bất biến `FORBIDDEN_SAFETY_OVERRIDE` xuyên version kể cả dưới `ADMIN`.
   - `KabotIpcCapsU1_BackendIdentityAndCia402SimulationCouplingGap`: xác nhận vắng mặt trường định danh backend tường minh trên `GET_STATUS`/`GET_IO_STATE`/`GET_WAVE8_CELL_OPS_STATE`, kiểm baseline `cia402_armed=false`/`hard_rt_qualified=false`, chứng minh `STEP_CIA402_DRIVE_STATE` trên `SimulatedFeedbackPort` lật `cia402_armed=true` & `cia402_fault_latched=true` không cần phần cứng thật, và `SELECT_ROBOT_MODEL` xóa `cia402_armed`.
2. **`tests/test_studio_unify_ipc.cpp`:**
   - `KabotIpcCapsU1_Morphology6RVs5DofPlusE1CatalogActiveJointsAndPub`: đối chiếu song song `6R` (`robot_package_e2_valid`) vs `5-DOF+E1` tổng hợp (`ndof_gantry_ppprr_5dof` + `pos_rot`) trên `GET_ROBOT_CATALOG`, `GET_ACTIVE_ROBOT`, `GET_EXTERNAL_AXES` (`index=5`), `GET_JOINT_POSITIONS`, và ZMQ `JOINT_TELEMETRY` PUB parity (`arm_dof=5`, `active_joints=6`, `num_external_axes=1`, `joint_kind_mask11=0x07`, `joints_rad.size()==5` mixed SI `[m,m,m,rad,rad]`, `external_axes_rad.size()==1`, `q11[6..10]==0.0`, `pub == rep`), chống nhầm `5+1` với `6R`.
   - `KabotIpcCapsU1_DualClientAuthorityGlobalRoleAndStudioAllowlistGap`: 2 socket ZMQ `REQ` độc lập (`client_hmi`, `client_studio`) nối cùng `ControllerDaemonHost`, đặc trưng hóa: (a) `user_role_` dùng chung toàn daemon, (b) các cổng mode/role hiện hành vẫn hoạt động, và (c) khoảng trống thiếu mastership & server-side Studio allowlist enforcement.

---

## 5. Verification & Exit Criteria

1. Build MSVC 2022 x64 Release `/W4 /WX` **`0W/0E`** trên `debug_output/KABOT-IPC-CAPS-U1/build` (liên kết `reloc_u1_consolidated`).
2. `test_ipc_v11_modules_and_compat --gtest_repeat=3` và `test_studio_unify_ipc --gtest_repeat=3` **`100% PASS`**, cùng các bộ hồi quy IPC liên quan (`test_c02_sil_u2_pub_joint_and_weave_guard`, `test_weld_daemon_ipc`, `test_ndof_plan_and_d1`).
3. `./scripts/gate_local.sh --strict` qua Git Bash **`LOCAL_GATE: PASS (9/9)`**.
4. Dual Independent Read-Only Review (`brand-spec-reviewer` + `brand-code-reviewer`) đạt **`2/2 VERDICT: READY`** (`0 BLOCKER / 0 MAJOR`); re-verify đầy đủ sau lần sửa cuối.
5. Kiểm `git diff --check` sạch, 100% CRLF, `0` thay đổi production/`CMakeLists.txt`/sibling repos; ghi checkpoint và cập nhật `CURRENT_STATE.md`/`DEBT.md` (không commit cho tới khi người dùng cấp quyền local commit).

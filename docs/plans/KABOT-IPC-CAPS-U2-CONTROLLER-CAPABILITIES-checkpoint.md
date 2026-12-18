# Checkpoint — `KABOT-IPC-CAPS-U2-CONTROLLER-CAPABILITIES` (`R2`)

- **Trạng thái:** `COMPLETED_AND_CONSOLIDATED_MAIN` (Windows/MSVC Release simulation; giữ nguyên `PENDING_LINUX_HW`, `hardware_validated=false`, `live_arc_execution_authorized=false`)
- **Date:** 2026-12-14
- **Risk Tier:** `R2` (IPC contract `ipc/1.2` & capability discovery, thuần `repo-controller-app`)
- **Approved Decisions:** `D1-A` (4-group `capabilities` trong `HELLO_ACK` + lệnh read-only `GET_CONTROLLER_CAPABILITIES` -> `CONTROLLER_CAPABILITIES` + 4 trường phẳng backend identity trên `STATUS`), `D2-A` (`server_max_version="ipc/1.2"`, `supported_schemas=["ipc/1.0","ipc/1.1","ipc/1.2"]`, 100% tương thích ngược `ipc/1.0`/`ipc/1.1` gồm HMI SDK `v0.1.4`), `D3` (local commit + `--no-ff` merge về root `main`, `0` push remote).
- **Target Repo / Commits:**
  - Base: `repo-controller-app main @ 44dbe411cc7c221ac3ff103f833cc008d81614f4` (`44dbe411`)
  - Worktree / Branch: `debug_output/KABOT-IPC-CAPS-U2/app-wt` (`r2/kabot-ipc-caps-u2-controller-capabilities`)
  - Feature commit: `79bbddf5e4599ac6f94429a19482a773663c00d8` (`79bbddf5`, parent `44dbe411`, tree `6e5eeb16fec23f70ebe145b9e60acb93f54fd508`)
  - Root `--no-ff` merge commit: `9ce0b179462153f5086b377662832570a30bc963` (`9ce0b179`, parents `44dbe411` + `79bbddf5`, tree `6e5eeb16fec23f70ebe145b9e60acb93f54fd508`, **`TREE_EQUAL = True`**, **`ROOT_DIRTY = 0`**)

---

## 1. Phạm vi & Thay đổi (`6` file đúng Scope Fence, Product diff `276 L << 800 L`)

| File (`repo-controller-app`) | Vai trò | Số dòng / Diff | Ghi chú |
|---|---|---|---|
| `include/robotcontroller/ipc/ControllerCapabilities.hpp` | NEW (Public API) | `53 L` (`< 100 L`) | `ControllerBackendKind`, `ExecutionModelKind`, `BackendDescriptor`, `ControllerCapabilitiesInput`, `NormalizeBackendDescriptor`, `NegotiateSchemaV1Version`, `BuildBackendIdentityJson`, `BuildControllerCapabilitiesJson`, `BuildHelloAckPayload`, `BuildControllerCapabilitiesPayload`, `AugmentStatusWithBackendIdentity` (`noexcept`) |
| `src/ipc/ControllerCapabilities.cpp` | NEW (Auto-discovered) | `194 L` (`<= 450 L`) | Chuẩn hóa fail-closed dưới `PENDING_LINUX_HW`, thương lượng `ipc/1.0..1.2`, dựng 4 nhóm `morphology`/`process`/`backend`/`control_authority` khớp 1:1 `NdofCellSupport`, `SeamTrackingIpcCoordinator`, `PositionerRtcpCoordinator`, `WeldWorkflowCoordinator`, `NabotWeldAndDiagIpcModule` |
| `include/robotcontroller/ipc/IpcEnvelope.hpp` | Modified (Public API) | `83 L` (`< 100 L`, `+6/-1`) | Thêm `kIpcSchemaV12 = "ipc/1.2"`, `SetBackendDescriptor`/`Backend()`, `backend_desc_` |
| `src/ipc/IpcDispatcher.cpp` | Modified | `494 L` (`<= 500 L`, `+8/-14`) | Thương lượng `NegotiateSchemaV1Version`, `HELLO` -> `BuildHelloAckPayload`, thêm `GET_CONTROLLER_CAPABILITIES` -> `CONTROLLER_CAPABILITIES`, gọi `AugmentStatusWithBackendIdentity` trong `BuildStatusEnvelope` (PUB/REP `STATUS`) và trong `HandleRawRequest` (bao phủ cả nhánh `STATUS` bị `PositionerRtcpCoordinator` chặn) |
| `tests/test_kabot_ipc_caps_u2.cpp` | NEW (Auto-discovered) | `572 L` | 4 nhóm test: fail-closed normalization & 18 ca biên schema + `BuildBackendIdentityJson` + null/non-object; 5 hình học (`6R` tắt/bật seam, `5-DOF+E1`, `6R+2`, `9-DOF`) kèm parity `GET_SEAM_TRACKING_STATE`; tách backend khỏi CiA-402 sim (`ETHERCAT_CIA402` & `SMC606_STREAM`) + regression `MAJOR-1` RTCP-armed `GET_STATUS`; Live ZMQ daemon `REQ` + `SUB` (PUB `STATUS` `ipc/1.0` + 4 trường backend, PUB `JOINT_TELEMETRY` `ipc/1.1`) |
| `tests/test_ipc_v11_modules_and_compat.cpp` | Modified | `854 L` (`+32/-27`) | Cập nhật có chủ đích `1.1 -> 1.2` tại `:86,88` & các ca U1 baseline (`:668-853`); bảo toàn 100% assertion tương thích ngược & `FORBIDDEN_SAFETY_OVERRIDE` |

- **Hygiene & Scope OUT:** 100% CRLF (`lf_only = 0` trên `6/6` file), `git diff --cached --check` sạch, `0` sửa `CMakeLists.txt`, `MotionSimRunner.*`, `SafetyShield.*`, `RtCycle.*`, `abi_rt_v1.h`, `repo-hmi` SDK, `repo-hmi-kuka`, `repo-hmi-cobot`, `ADR-001..013`, 9 file niêm phong hay `Robot_controller`; `0` xóa file; `0` push remote.

---

## 2. Dual Independent Read-Only Review (`AGENTS.md §12`)

- **Round 1 (`NOT_READY` — đồng thuận bắt đúng lỗi thực tế):**
  - `brand-code-reviewer` (`bdb506ec-446a-4b08-922d-8d3a9d1e5fb3`): `0 BLOCKER / 1 MAJOR / 2 MINOR / 2 NOTE`
  - `brand-spec-reviewer` (`8e46e7b7-cade-49ab-9a46-329e7315e913`): `0 BLOCKER / 1 MAJOR / 2 MINOR / 3 NOTE`
  - **`MAJOR-1`:** `PositionerRtcpCoordinator::TryInterceptCommand` chặn `GET_STATUS` khi có RTCP / Multi-Seam / Spline job đang armed/active, bỏ qua `BuildStatusEnvelope` làm mất 4 trường backend identity trên REP `STATUS`.
  - **Đã sửa trọn vẹn toàn bộ `MAJOR`, `MINOR` & `NOTE`:** bổ sung `if (ok && resp.type == "STATUS") AugmentStatusWithBackendIdentity(resp.payload, backend_desc_);` tại `IpcDispatcher.cpp:207`, ràng buộc `input.cell_ctx->Positioner() != nullptr` cho `supports_legacy_8dof_positioner_rpc`, tái sử dụng `BuildBackendIdentityJson` trong `AugmentStatusWithBackendIdentity` (có guard `!is_object()`), `uint32_t` + fallback `URDF_NDOF`/`UNCONFIGURED`, thêm regression test `PLAN_RTCP_WELD_JOB` -> `GET_STATUS`, live ZMQ `SUB` PUB parity, 18 ca biên schema và `~InMemU2Harness()`.
- **Round 2 (`2/2 VERDICT: READY`):**
  - `brand-code-reviewer` (`bdb506ec`): **`0 BLOCKER / 0 MAJOR / 0 MINOR / 0 NOTE` -> `VERDICT: READY`**
  - `brand-spec-reviewer` (`8e46e7b7`): **`0 BLOCKER / 0 MAJOR / 0 MINOR / 1 NOTE` -> `VERDICT: READY`**

---

## 3. Bằng chứng Kiểm chứng (Worktree sau sửa cuối & Hậu Hợp nhất trên Root `9ce0b179`)

| Hạng mục | Kết quả | Chi tiết |
|---|---|---|
| Worktree MSVC Release `/W4 /WX` (`build2`) | **PASS (`0W/0E`)** | Đủ 7 targets (`robotcontroller_daemon` + 6 bộ test) |
| Worktree 6 bộ test C++ (`task-401`) | **62/62 PASS** | `test_kabot_ipc_caps_u2` `12/12` (x3), `test_ipc_v11_modules_and_compat` `21/21` (x3), `test_studio_unify_ipc` `15/15` (x3), `test_c02_sil_u2_pub_joint_and_weave_guard` `7/7`, `test_weld_daemon_ipc` `3/3`, `test_ndof_plan_and_d1` `4/4` |
| Worktree Live Compat `v0.1.4` (`RobotHmi.Cobot.exe`) | **PASS** | `[COBOT_HEADLESS_SMOKE_PASS] schema=ipc/1.1 mode=ManualT1 routes=15`, `DAEMON_EXIT=0`, `OWN_LIVE_PROCS=0` |
| Worktree `./scripts/gate_local.sh --strict` (`High`, `task-406`) | **PASS (`9/9`)** | Protected checksums `9/9 PASS`; `4/4 + 43/43 [30.07 s] + 8/8 [3.04 s]` |
| Consolidated Root `repo-controller-app/build` (`9ce0b179`, `task-422`) | **PASS (`0W/0E`)** | CMake reconfigure auto-discover 2 file mới (`0` sửa `CMakeLists.txt`), build Release `/W4 /WX` `0W/0E` |
| Consolidated Root C++ Suites (`--gtest_repeat=3`, `task-422`) | **48/48 PASS** | `test_kabot_ipc_caps_u2` `12/12`, `test_ipc_v11_modules_and_compat` `21/21`, `test_studio_unify_ipc` `15/15` |
| Consolidated Root Live Compat `v0.1.4` (`task-422`) | **PASS** | `RobotHmi.Cobot.exe --headless-smoke` nối root `robotcontroller_daemon.exe` (`9ce0b179`): `[COBOT_HEADLESS_SMOKE_PASS] schema=ipc/1.1 mode=ManualT1 routes=15`, `ROOT_DAEMON_EXIT=0`, `OWN_LIVE_PROCS=0` |
| Consolidated Root `./scripts/gate_local.sh --strict` (`High`, `task-431`) | **PASS (`9/9`)** | Protected checksums `9/9 PASS`; `4/4 [0.13 s] + 43/43 [32.36 s] + 8/8 [3.03 s]` |
| Trạng thái 9 root code repos | **9/9 CLEAN (`dirty=0`)** | `repo-controller-app @ 9ce0b179`; 8 sibling repos giữ nguyên HEAD baseline |

---

## 4. Giới hạn Bảo lưu & Bước Tiếp theo

- **Bảo lưu:** `PENDING_LINUX_HW` (chưa chứng nhận Linux `PREEMPT_RT` >=60s & GCC/`gcovr` coverage thật), `hardware_validated=false`, `live_arc_execution_authorized=false`, `exclusive_mastership_enforced=false`, `studio_allowlist_server_enforced=false`.
- **Đóng nợ:** Đóng dứt điểm mục `#1` & `#2` của `KABOT-IPC-CAPS-U1-GAP-01` trong `DEBT.md` (giữ mở `#3` mastership/Studio allowlist cho `KABOT-CONTROL-AUTH-U1` `R3` và `#4` 5-DOF+E1 cho `KABOT-5E1-CHAR-U1`).
- **Next Task:** `KABOT-IPC-CAPS-U3-HMI-SDK-015` (`R2`, `repo-hmi`) — bổ sung DTO/Codec `ipc/1.2` + `GET_CONTROLLER_CAPABILITIES` + 4 trường backend identity trên `STATUS`, xuất bản HMI SDK `v0.1.5` (`5` gói `.nupkg`) tương thích ngược `v0.1.4`.

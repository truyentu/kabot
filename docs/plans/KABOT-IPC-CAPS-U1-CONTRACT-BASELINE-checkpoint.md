# Checkpoint — `KABOT-IPC-CAPS-U1-CONTRACT-BASELINE` (`R2`)

**Trạng thái:** `COMPLETED & CONSOLIDATED_MAIN` — local commit `e976c9c4` → hợp nhất `--no-ff` vào root `repo-controller-app main @ 44dbe411` (`parents: 6e26c174 + e976c9c4`, `TREE_EQUAL = True`, `ROOT_DIRTY = 0`)
**Last updated:** 2026-12-14
**Risk Tier:** `R2` (IPC contract characterization)
**Target Repo / Base:** `repo-controller-app main @ 6e26c174` → consolidated **`main @ 44dbe411`** (`44dbe411cc7c221ac3ff103f833cc008d81614f4`)
**Worktree / Branch:** `debug_output/KABOT-IPC-CAPS-U1/app-wt` (`r2/kabot-ipc-caps-u1-contract-baseline @ e976c9c4`, `tree = ad99ed6c`)

---

## 1. Thay đổi trong Scope Fence (`0` production diff, `0` sửa `CMakeLists.txt`)

- `docs/plans/KABOT-IPC-CAPS-U1-CONTRACT-BASELINE.md`: lưu kế hoạch, ma trận `[CURRENT]` vs `[TARGET U2+]` (`ipc/1.2` + fallback `1.0`/`1.1`), và phân tích authority / Studio staging / exclusive ownership.
- `tests/test_ipc_v11_modules_and_compat.cpp` (`+184/-0`, 100% CRLF, `0` xóa/nới assertion cũ):
  - `KabotIpcCapsU1_HelloVersionNegotiationForwardCompatAndSafetyTraps`: đặc trưng hóa `HELLO` trên `ipc/1.0`, `ipc/1.1`, kẹp future minor (`ipc/1.2`, `ipc/1.99` → `negotiated_version="ipc/1.1"`, echo `client_version`), bỏ qua an toàn extra fields ở top-level & `payload` trên `1.0`/`1.1`/`1.2`, vắng mặt capability block hiện tại, từ chối unsupported major (`0.9`/`2.0`/`99.0` → `UNSUPPORTED_SCHEMA_VERSION`), missing/malformed `schema_version` (`MISSING_SCHEMA_VERSION`/`INVALID_SCHEMA_VERSION`), và bất biến `FORBIDDEN_SAFETY_OVERRIDE` xuyên version kể cả dưới `ADMIN`.
  - `KabotIpcCapsU1_BackendIdentityAndCia402SimulationCouplingGap`: xác nhận vắng mặt `backend_kind`/`driver_family`/`execution_model`/`hardware_validated` trên `STATUS`/`IO_STATE`/`WAVE8_CELL_OPS_STATE`, kiểm baseline `cia402_armed=false`/`hard_rt_qualified=false`, chứng minh `STEP_CIA402_DRIVE_STATE` lật `cia402_armed=true` & `cia402_fault_latched=true` trên `SimulatedFeedbackPort` không phần cứng thật, và `SELECT_ROBOT_MODEL` reset cả hai cờ.
- `tests/test_studio_unify_ipc.cpp` (`+312/-0`, 100% CRLF, `0` xóa/nới assertion cũ):
  - `KabotIpcCapsU1_Morphology6RVs5DofPlusE1CatalogActiveJointsAndPub`: đối chiếu `6R` (`arm_dof=6, num_joints=6, ext=0, mask=0`) vs `5-DOF+E1` tổng hợp (`arm_dof=5, num_joints=6, ext=1, mask=0x07`) & `9-DOF` xuyên `GET_ROBOT_CATALOG`, `GET_ACTIVE_ROBOT`, `GET_EXTERNAL_AXES` (`index=5`), `GET_JOINT_POSITIONS`, và ZMQ `JOINT_TELEMETRY` PUB parity (`jp5_rep["payload"] == pub5["payload"]`, mixed SI `joints_rad` `[0.4, 0.2, 0.3 m, 15°, 25°]`, `external_axes_rad=[0.0]`, `q11[6..10]==0`, `qd11[6..10]==0`), kèm đặc trưng hóa cổng legacy 8-DOF trên `SET_POSITIONER_ANGLE` (dùng đúng wire SI `e1_rad`/`e2_rad`).
  - `KabotIpcCapsU1_DualClientAuthorityGlobalRoleAndStudioAllowlistGap`: 2 socket ZMQ `REQ` độc lập (`req_hmi`, `req_studio`) nối 1 `ControllerDaemonHost`, chứng minh `user_role_` là toàn cục (nâng `EXPERT` từ `req_hmi` lập tức cấp quyền `RESTORE_CONTROLLER_BACKUP` cho `req_studio`), bảo lưu các cổng mode/role đang được daemon enforce (`OPERATOR` bị chặn restore, `AUTO` chặn jog, `MANUAL_T1` chặn `START_JOB` thiếu/false `allow_t1_dry_run`), kiểm `PREFLIGHT_STALE` sau jog lệch pose, và đặc trưng hóa khoảng trống thiếu mastership/Studio allowlist phía daemon.

---

## 2. Bằng chứng Kiểm chứng Hậu Sửa Cuối & Dual Independent Read-Only Review

- **Dual Independent Read-Only Review:**
  - Round 1: `brand-spec-reviewer` (`794ef84d`: `READY`, `0/0/1 MINOR`); `brand-code-reviewer` (`8af0d861`: `NOT_READY`, `0/1 MAJOR/4 MINOR` — phát hiện dùng `e1_deg`/`e2_deg` thay vì `e1_rad`/`e2_rad` cho `SET_POSITIONER_ANGLE` + 4 điểm hygiene).
  - Đã xử lý dứt điểm `1/1 MAJOR` và `4/4 MINOR` trên worktree.
  - **Round 2:** **`2/2 VERDICT: READY`** — `brand-code-reviewer` (`8af0d861`: **`0 BLOCKER / 0 MAJOR / 0 MINOR`**), `brand-spec-reviewer` (`794ef84d`: **`0 BLOCKER / 0 MAJOR / 0 MINOR`**).
- **Build & Test (chạy lại hoàn toàn sau lần sửa cuối, MSVC 2022 x64 Release `/W4 /WX`, liên kết `reloc_u1_consolidated`):**
  - Build `0W/0E`; `git diff --check` sạch (`0` lỗi); 100% CRLF (`lf_only = 0`).
  - `test_ipc_v11_modules_and_compat --gtest_repeat=3`: **`21/21 PASS`** (`ipc_p50=27.4..49.5 us`, `ipc_p99=81.9..159.5 us`, `tick_p50=5.4..8.1 us`, `tick_p99=15.1..27.0 us`).
  - `test_studio_unify_ipc --gtest_repeat=3`: **`15/15 PASS`**.
  - `test_c02_sil_u2_pub_joint_and_weave_guard`: **`7/7 PASS`**.
  - `test_weld_daemon_ipc`: **`3/3 PASS`** (`p50=297.3 us`, `p99=738.4 us`).
  - `test_ndof_plan_and_d1`: **`4/4 PASS`** (`col11_p50=2300 ns`, `col11_p99=2700 ns`, `qp_jog_p50=98800 ns`).
  - `./scripts/gate_local.sh --strict` (ưu tiên `High`): **`LOCAL_GATE: PASS (9/9)`** (`repo-contracts 4/4` + `repo-core-kernel 43/43 [28.69 s]` + `repo-hardware 8/8 [3.07 s]`, `Protected checksums: 9/9 PASS`, `0` token cấm RT/safety).
- **Kiểm chứng Hậu Hợp nhất Trực tiếp trên Root `repo-controller-app main @ 44dbe411`:**
  - Root `repo-controller-app/build` MSVC 2022 x64 Release `/W4 /WX`: **`0W/0E`**.
  - Root `test_ipc_v11_modules_and_compat --gtest_repeat=3`: **`21/21 PASS`** (`ipc_p50=29.3..42.6 us`, `ipc_p99=85.9..111.5 us`, `tick_p50=6.0..8.2 us`, `tick_p99=11.6..18.3 us`).
  - Root `test_studio_unify_ipc --gtest_repeat=3`: **`15/15 PASS`**.
  - Root `./scripts/gate_local.sh --strict` (ưu tiên `High`): **`LOCAL_GATE: PASS (9/9)`** (`repo-contracts 4/4` + `repo-core-kernel 43/43 [30.60 s]` + `repo-hardware 8/8 [3.37 s]`).
- **Sạch liên-repo & bảo toàn bất biến:**
  - `9/9` root code repos `dirty = 0` (`repo-contracts @ 6be4158`, `repo-core-kernel @ 96dbb2a`, `repo-hardware @ fb76110`, **`repo-controller-app @ 44dbe411`**, `repo-perception-ai @ ac0dc88`, `repo-hmi @ 52a2a91`, `repo-hmi-kuka @ d0fac6d`, `repo-hmi-cobot @ 2a70324`, `repo-hmi-studio @ 5c1ad9c`).
  - `OWN_LIVE_PROCS = 0`, `0` xóa file, `0` push remote.
  - Bảo toàn nguyên vẹn `ADR-001..013`, 9 file niêm phong, `PENDING_LINUX_HW`, `hardware_validated=false`, `live_arc_execution_authorized=false`.

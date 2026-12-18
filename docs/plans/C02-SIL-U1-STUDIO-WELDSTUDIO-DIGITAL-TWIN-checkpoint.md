# Checkpoint: `C02-SIL-U1-STUDIO-WELDSTUDIO-DIGITAL-TWIN` (`R2`)
Trạng thái: CONSOLIDATED_MAIN (`feat/c02-sil-u1-studio-twin @ 30f90181` merged `--no-ff` -> `repo-hmi-studio main @ 2a13d966`; Round-2 Dual Independent Review `2/2 VERDICT: READY`; root 6-stage verification PASS; `0` push remote; `PENDING_LINUX_HW`)
Last updated: 2026-12-10

## 1. Commit & Scope Fence Audit
- **Task ID / Risk Tier:** `C02-SIL-U1-STUDIO-WELDSTUDIO-DIGITAL-TWIN` (`R2`).
- **Worktree / Branch / Commit:**
  - Repo: `repo-hmi-studio`
  - Worktree: `debug_output/C02-SIL/studio-u1-wt`
  - Branch: `feat/c02-sil-u1-studio-twin`
  - Commit SHA: **`30f90181a79feb680867eaf488a5813320094d2d`** (`30f9018`)
  - Parent SHA: `54a61335bdd801b769b64cfb66c3cfa766df9612` (`repo-hmi-studio main`)
- **Diff & Files (`9` files, `+1377/-59`, `STAGED_PROD_DIFF = 540 <= 550 L`, `CACHED_CHECK_RC = 0`, `WT_DIRTY = 0`):**
  - `src/RobotHmi.Studio.App/Olp/WeldStudioDisplayMeshLoader.cs` (`+107 L`, new)
  - `src/RobotHmi.Studio.App/Olp/DigitalTwinSilSyncService.cs` (`+120 L`, new)
  - `src/RobotHmi.Studio.App/Olp/CadToSeamOlpWorkflow.cs` (`+54/-33 = 87 L`)
  - `src/RobotHmi.Studio.App/Viewport3D/StudioOpenGlViewportAdapter.cs` (`+47/-9 = 56 L`)
  - `src/RobotHmi.Studio.App/Shell/StudioMainWindow.cs` (`+83/-5 = 88 L`)
  - `src/RobotHmi.Studio.App/Program.cs` (`+40/-11 = 51 L`)
  - `src/RobotHmi.Studio.App/App.cs` (`+30/-1 = 31 L`)
  - `tests/RobotHmi.Studio.Tests/StudioWeldStudioSilBridgeTests.cs` (`+634 L`, new)
  - `tests/RobotHmi.Studio.Tests/StudioThreeProcessLiveE2eTests.cs` (`+262/-0 L`, 100% additive)
- **Scope OUT compliance:** `0` sửa 8 sibling repos (`9/9` root code repos `dirty = 0`), `0` sửa `cypweld` / `local-sdk-feed/` / `nuget.config` / `.csproj` / 9 file niêm phong / `ADR-001..011`, `0` xóa file, `0` merge `main`, `0` push remote.

## 2. Tóm tắt Triển khai Kỹ thuật
1. **`WeldStudioDisplayMeshLoader.cs`:** Nạp fail-closed manifest `weldstudio.cad_display_mesh/1` + Binary STL (`84 + 50*N`, `<= 65,536` tris, `<= 16 MiB`), chặn duplicate JSON key, xử lý UTF-8 BOM, đọc có trần `ReadBounded` không TOCTOU, khóa cứng `hmi_target_scene_node_id == "cad:workpiece"` & `hmi_target_mesh_key == "cad_workpiece"`, kiểm `nominal_cad_not_as_built`, `hardware_validated == false`, `live_acquisition == false`, `hmi_sil_compatible == true`, `hmi_target_limits` (cận dưới/trên/nhất quán), đối chiếu trực tiếp `rotation_xyzw` == `rotation_wxyz_mirror` == `matrix_4x4_row_major` (`det == +1`), tính `T_base_workpiece = inv(T_world_robot_base) * T_world_workpiece` trong biên `±1e6 mm`, kiểm SHA-256 & header không bắt đầu bằng `"solid"`, và khóa path confinement + NTFS junction qua `RobotPackageAndMeshLoader.ResolveSafePath`.
2. **`DigitalTwinSilSyncService.cs` & `CadToSeamOlpWorkflow.cs`:** Đồng bộ `Scene3DFrameBuilder` dùng chung dưới `_sceneSyncLock` với revision đơn điệu (`ConditionalWeakTable`), đẩy `Viewport.SyncSceneGraph` nghiêm ngặt trong `_sceneSyncLock` (DAG không chu trình, `TwinUpdated` gọi ngoài lock), kiểm `_modelGen` chống race đổi robot, kiểm chặt DOF (`ActiveJoints`/`ArmDof`), giới hạn `|q| <= 1e6`, bọc `try/catch` quanh `ComputeFk` (bảo vệ pump F058), ưu tiên `arcOn` trên `dryRun`, hỗ trợ `BurstWeldState`, lọc trail `< 2` điểm để `ClearLiveTrail`/`LoadRobotPackage` xóa sạch vệt ma, và tách `_ownedSeamIds` trên `ExtractAndDisplaySeams` bảo toàn `live_tcp_trail` & OBB.
3. **`StudioOpenGlViewportAdapter.cs`, `StudioMainWindow.cs`, `Program.cs`, `App.cs`:** Vẽ khung xương tay máy theo thứ tự topo `SetRobotChainOrder` (không xen kẽ trục trượt ngoài `E1` với `j1`), gắn `AttachDaemonSession`/`DetachDaemonSession` an toàn theo `_sessionSync`/`_attachEpoch`/`_closed` với fail-closed `ApplyDisconnectedState` (`UnknownDisconnected` + `BadgeDisconnected`), và tùy chọn CLI live SIL (`--rep/--pub`, `--packages-dir/--robot-yaml`, `--display-mesh-root/--display-mesh`, `--robot-base-xyz-rpy-deg`) có bắt lỗi sạch (`Program.Main` exit `2`, `App.ApplyLaunchOptionsSafe` báo lỗi fail-closed lên UI), bảo toàn 100% `--headless-smoke`.

## 3. Bằng chứng Kiểm chứng Hậu Sửa Cuối (`30f90181`)
- **TDD Red:** Xác nhận đỏ trước mã production (`TDD_RED_RC = 1`).
- **3-Target Release Build (`TreatWarningsAsErrors=true`):** `net8.0`, `win-x64`, `linux-x64` **`0W/0E`**.
- **Headless Tests (`Category!=Live3ProcessE2E`):** **`34/34 PASS`** (`0` fail, `0` skip, `5 s`).
- **Live 3-Process + Dual-Client SW08 SIL E2E (`Category=Live3ProcessE2E`, `ROBOTHMI_E2E_REQUIRE_LIVE=1` nối thẳng root `robotcontroller_daemon.exe @ c89a925` & `robotperception_daemon.exe @ ac0dc88`):** **`2/2 PASS`** (`14.7 s`):
  - `[C02_SIL_U1_DUAL_CLIENT_E2E_PASS] fresh_ticks=173 stale_before_kill=0 fk_samples=173 max_fk_err_mm=0.000E+000 f058_kill_ms=47.22 LEAKED_PROCESSES=0`
  - `[B25_STUDIO_3PROC_E2E_PASS] f058_kill_ms=48.77 frozen_sha=02f5ef6dcc7c shadow_d9_rows=2 replay_d1=7378 replay_max_skew_ns=0 LEAKED_PROCESSES=0`
- **Outsource Isolation Gate 1–4 + `CROSS_REPO_3UI` (`verify_studio_isolation_gate.ps1`):** **`ALL 4 GATES PASSED`** (`4/4` SDK `0.1.1` SHA-256, `34/34` Gate 1, `0` leak Gate 2, `CROSS_REPO_3UI=ALL_3_UI_ISOLATED_PASS` Gate 3, `24/24` Gate 4).
- **Strict Local Gate (`./scripts/gate_local.sh --strict`, Git Bash):** **`LOCAL_GATE: PASS`** (`Protected checksums: 9/9 PASS`, `repo-contracts: 4/4`, `repo-core-kernel: 42/42 [23.46 s]`, `repo-hardware: 8/8 [3.37 s]`).
- **Vệ sinh:** `9/9` root code repos `dirty = 0`, `WORKSPACE_LEAKED_PROCS = 0`, `C:` `7.98 GiB`, `E:` `8.24 GiB`.

## 4. Dual Independent Read-Only Review (`R2`)
- **Round 1:** `brand-spec-reviewer` (`e227e13d`: `NOT_READY` `0/5/4`) & `brand-code-reviewer` (`69b02052`: `NOT_READY` `0/8/5`) -> đã đóng trọn toàn bộ `MAJOR` + `MINOR` và tái kiểm chứng 6 tầng.
- **Round 2 (hậu sửa cuối):** **`2/2 VERDICT: READY`**:
  - `brand-spec-reviewer` (`e227e13d-2e96-4a87-b6cb-0ddeb4602b7b`): **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR / 2 MINOR` phi-chặn).
  - `brand-code-reviewer` (`69b02052-0099-4e9d-8fe9-8c63d6356f79`): **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR / 2 MINOR` phi-chặn).
- 2 ghi nhận `MINOR` chung đã lưu tại `DEBT.md` `C02-SIL-U1-DEBT-01`.

## 5. Hợp nhất `--no-ff` & Kiểm chứng Trực tiếp trên Root (`2026-12-10`)
- **Root Merge Commit:** **`2a13d9666bfd590a47e01786546a24aaba89f8a0`** (`2a13d966`) trên `repo-hmi-studio main`, parents `54a61335` + `30f90181`, `0` xung đột, `9` files `+1377/-59`, `STAGED_PROD_DIFF = 540 <= 550 L`, `DIFF_CHECK_RC = 0`, `dirty = 0`, `0` xóa file, `0` push remote.
- **Root 3-Target Release Build (`TreatWarningsAsErrors=true`):** `net8.0` (`8.10 s`), `win-x64` (`3.13 s`), `linux-x64` (`3.20 s`) — **`0W/0E`**.
- **Root Headless Tests (`Category!=Live3ProcessE2E`):** **`34/34 PASS`** (`0` fail, `0` skip, `4 s`).
- **Root Live 3-Process + Dual-Client SW08 SIL E2E (`Category=Live3ProcessE2E`, `ROBOTHMI_E2E_REQUIRE_LIVE=1` nối root `robotcontroller_daemon.exe @ c89a9256` & `robotperception_daemon.exe @ ac0dc88b`):** **`2/2 PASS`** (`16.40 s`):
  - `[C02_SIL_U1_DUAL_CLIENT_E2E_PASS] fresh_ticks=177 stale_before_kill=0 fk_samples=177 max_fk_err_mm=0.000E+000 f058_kill_ms=43.43 LEAKED_PROCESSES=0`
  - `[B25_STUDIO_3PROC_E2E_PASS] f058_kill_ms=37.43 frozen_sha=02f5ef6dcc7c shadow_d9_rows=2 replay_d1=11108 replay_max_skew_ns=0 LEAKED_PROCESSES=0`
- **Root Outsource Isolation Gate 1–4 + `CROSS_REPO_3UI` (`verify_studio_isolation_gate.ps1`):** **`ALL 4 STUDIO OUTSOURCE ISOLATION GATES PASSED`** (`4/4` SDK `0.1.1` SHA-256, Gate 1 `0W/0E` 3 targets + `34/34` + `--headless-smoke`, Gate 2 `0` leak, Gate 3 `CROSS_REPO_3UI=ALL_3_UI_ISOLATED_PASS`, Gate 4 `24/24 PASS`; ghi chú minh bạch: lần chạy đầu `task-342` bị một lỗi đơn lẻ trên `Start-Process` `--headless-smoke` tại `%TEMP%`, đã chẩn đoán trực tiếp đúng binary `%TEMP%` đó `DIRECT_EXIT=0` / `STARTPROC exitCode=0` và chạy lại toàn bộ script sạch trong `task-370` PASS `4/4`).
- **Root `./scripts/gate_local.sh --strict`:** **`LOCAL_GATE: PASS`** (`Protected checksums: 9/9 PASS`, `repo-contracts: 4/4 [0.28 s]`, `repo-core-kernel: 42/42 [21.48 s]`, `repo-hardware: 8/8 [3.24 s]`).
- **Vệ sinh Root:** `9/9` root code repos `dirty = 0` (`repo-hmi-studio @ 2a13d966`, 8 sibling repos giữ nguyên HEAD), `WORKSPACE_LEAKED_PROCS = 0`, `C:` `7.82 GiB`, `E:` `8.23 GiB`.

## 6. Giới hạn & Bước kế tiếp
- Đã hợp nhất hoàn chỉnh vào `repo-hmi-studio main @ 2a13d966`; giữ nguyên worktree `debug_output/C02-SIL/studio-u1-wt` (`0` xóa file chưa duyệt) và `0` push remote.
- Đã hoàn tất khảo sát chỉ-đọc và lập đề xuất Scope Fence cho **`C02-SIL-U2-CONTROLLER-PUB-JOINT-AND-WEAVE-GUARD`** (`R2`, `repo-controller-app @ c89a9256`).
- Giữ nguyên **`PENDING_LINUX_HW`**, `hardware_validated=false`, `live_arc_execution_authorized=false`.

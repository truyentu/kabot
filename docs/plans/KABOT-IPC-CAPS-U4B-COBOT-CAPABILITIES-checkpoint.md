# Checkpoint — `KABOT-IPC-CAPS-U4B-COBOT-CAPABILITIES` (`R2`)

- **Ngày hoàn tất:** 2026-12-14
- **Trạng thái:** `DONE_AND_CONSOLIDATED_ON_MAIN` (`R2`, thuần `repo-hmi-cobot`, Windows/.NET 8 Release simulation; giữ nguyên `PENDING_LINUX_HW`, `hardware_validated=false`, `live_arc_execution_authorized=false`, `F058 <= 250 ms`)
- **Nhánh worktree & Commit:** `r2/kabot-ipc-caps-u4b-cobot-capabilities @ 0529d640f0d9439761fa89008bfca790e867a64d` (`0529d640`, base `2a703242`)
- **Hợp nhất `--no-ff` vào Root:** `repo-hmi-cobot main @ da4cc34390d6c87248ee856a9a2b1bb1e3e52802` (`da4cc343`, parents `2a703242 + 0529d640`, `tree = 88f64878eab2c2432a5a244b422381913d79ba88`, **`TREE_EQUAL = True`**, `ROOT_POST_DIRTY = 0`, `0` push remote)
- **Phê duyệt áp dụng:** `D1-A`, `D2-A`, `D3-A`, `D4` (thay 5 `.0.1.4.nupkg` -> 5 `.0.1.5.nupkg` từ `debug_output/KABOT-IPC-CAPS-U3/nupkg_015_main/`, local commit + `--no-ff` merge + cập nhật `shared_status/`, `0` xóa mã nguồn).

## 1. Tóm tắt thay đổi & chỉ số Scope Fence

- **Quy mô:** `35` files changed (`10` `.nupkg` swap 5 cũ -> 5 mới, `14` product files sửa + `1` product helper mới, `9` test files sửa + `1` test suite mới).
  - **Total Product Diff (`src/` + `scripts/` + `SDK_FEED_SHA256.txt` + new helper `184 L`):** **`681 L <= 800 L`** (`+529 / -152`), `src/` = `593 L`.
  - **`CobotShellHost.cs`:** **`347 L <= 350 L`** (giữ vững chống nở God-file theo `STUDIO-UNIFY-U3C-DEBT-01 #2`).
  - **`OmniCoreMainWindow.cs`:** diff **`+10 / -6 = 16 L <= 18 L`** (`249 L`).
  - **`git diff --check = 0`**, **100% CRLF**, `0` WPF / `0` NetMQ / `0` MockServer trong `RobotHmi.Cobot.App` (`ADR-012`), `0` xóa file mã nguồn, `0` sửa 8 sibling repos / 9 file niêm phong / `ADR-001..013` / `SafetyShield` / `RtCycle` / `abi_rt_v1.h` / `Robot_controller`.
- **Chi tiết triển khai:**
  1. **SDK `v0.1.5` & Symmetric Isolation Gate (`D3-A`, `D4`):** thay 5 gói `.0.1.4.nupkg` bằng 5 gói `.0.1.5.nupkg` chính thức (4 lõi bit-for-bit trùng SHA-256 với root `repo-hmi-kuka @ a7fea4ac` + `RobotHmi.Scene3D.Avalonia.0.1.5.nupkg`), ghim `SDK_FEED_SHA256.txt`, `RobotHmi.Cobot.App.csproj`, `RobotHmi.Cobot.Tests.csproj`; nâng `scripts/verify_cobot_isolation_gate.ps1` (`v0.1.5`, `-eq`, `-LiteralPath`, `$seenPkgs.SetEquals`, `$kukaSeen.SetEquals`, `-NoNewWindow` cho smoke, Gate 4 gồm `CobotCapabilitiesU4bTests` chạy `-- xUnit.MaxParallelThreads=1`).
  2. **Decoupled Backend Identity Honesty & Fail-Closed SIM Gating (`D1-A`):** tạo `Bridge/CobotBackendAndCapabilities.cs` (`184 L`), gỡ hoàn toàn `_detectedCia402Hw` trên `CobotDaemonClient` và `CobotShellHost`; chuẩn hóa 7 nhãn `[DISCONNECTED]`, `[SIM]`, `[UNVALIDATED — CiA-402]`, `[HW — CiA-402]`, `[UNVALIDATED — SMC606]`, `[HW — SMC606]`, `[UNKNOWN]`; fail-closed `IsSimBackendAllowed` (chặn `SchemaVersion` rỗng/`null`/hỏng/`ipc/2.0`, `StaleTelemetry`, non-`SIMULATED`, `hardware_validated=true`, `Wave8.Cia402Armed`/`FaultLatched`) và allowlist `IsNonSimHardwareBadge`; bảo vệ `Vision6dAndBeadQaView` (`SIM_PRESET_FORBIDDEN_ON_HW`).
  3. **Dynamic `ipc/1.2` Capabilities & Fail-Closed TechPacks (`D2-A`):**
     - `CobotDaemonClient`: thương lượng `SchemaV12` (giữ `SchemaV11` cho `IHmiIpcTransport` thuần), snapshot nguyên tử `GetCapabilitiesSnapshot()` dưới `_stateLock`, `RefreshControllerCapabilities()` kèm `TryDrainPendingJogStopIoLocked`, tự động refresh sau `SELECT_ROBOT_MODEL` (trả `Ok=false / "DISCONNECTED"` nếu refresh ngắt phiên), chặn đột biến backend giữa phiên, dùng chung `HandleProtocolViolationIoLocked()` (kèm `HasPendingJogStop()`, không double-disconnect, gửi `STOP_HOMING`/`JOG_STOP` + ngắt phiên), `_capSeq`/`_lastEmittedCapSeq` chống giao sự kiện cũ, giữ nguyên DAG khóa `_eventLock -> _deadmanLock -> _deadman._sync -> _ioLock -> _stateLock`.
     - `CobotShellHost` + `DynamicShellRouteRegistry` + `DynamicCobotTechPackLoader` (`_syncOp`) + `OmniCoreMainWindow` + `App.cs` (`autoLoadStandardTechPacks: false` khi offline) + `PolyScopeWorkspacePanel.SyncPaletteBlocks` + `CommandsToolboxModal` (`TryParseSchemaV1Minor >= 1`) + `PolyScopeXHeaderBar` / `RobotModelAndBackupView` / `Program.cs`: nạp/thu hồi động standard TechPacks, giữ nguyên custom packs & route nền/ngoại, rollback nguyên tử khi va chạm/lỗi, xóa overlay 3D tức thời khi `UnregisterTechPack` (bảo toàn `_zoneCache`), đồng bộ pre-connected client và giữ idempotent `LoadStandardTechPacks`.
  4. **Tests:** thêm `tests/RobotHmi.Cobot.Tests/CobotCapabilitiesU4bTests.cs` (`809 L`, phủ trọn `D1-A`, `D2-A`, concurrency/rollback/wire-payload/legacy `1.1`/`1.0` & Live 3-Process E2E) và cập nhật có chủ đích 8 file test (`0` xóa/nới safety assertion).

## 2. Bằng chứng Kiểm duyệt & Kiểm chứng

- **Dual Independent Read-Only Review (Round 1 → Fix → Round 2):**
  - **Round 1:** `brand-code-reviewer` (`208eeb3a`: `NOT_READY`, `0/6/5/2`) & `brand-spec-reviewer` (`3dadbf75`: `NOT_READY`, `0/2/3/1`) → đã xử lý dứt điểm 100% `MAJOR` + `MINOR` và tái kiểm chứng toàn bộ.
  - **Round 2:** **`2/2 VERDICT: READY`**:
    - `brand-spec-reviewer` (`3dadbf75`): **`VERDICT: READY` (`0 BLOCKER / 0 MAJOR / 0 MINOR / 2 NOTE`)**
    - `brand-code-reviewer` (`208eeb3a`): **`VERDICT: READY` (`0 BLOCKER / 0 MAJOR / 0 MINOR / 1 NOTE`)**
- **Hậu kiểm Trực tiếp trên Root `repo-hmi-cobot main @ da4cc343` (sau `--no-ff` merge):**
  - 3-target `Release /WarnAsError` (`default`, `win-x64`, `linux-x64`): **`0 Warning(s), 0 Error(s)`** (`task-1337`).
  - Root Unit Tests (`Category!=Live3ProcessE2E`): **`178/178 PASS`** (`28 s`, `0 Failed`, `0 Skipped`).
  - Root Live 3-Process E2E nối trực tiếp root `robotcontroller_daemon.exe` (`9ce0b179`) + `robotperception_daemon.exe` (`ac0dc88b`): **`6/6 PASS`** (`ROOT_OWN_LIVE_PROCS = 0`):
    - `CobotCapabilitiesU4bTests`: `[COBOT_U4B_LIVE_PASS] schema=ipc/1.2 backend=[SIM] hw_val=false f058_kill_ms=47.29`, `LEAKED_PROCESSES=0`
    - `CobotStandaloneLaunchTests`: `[COBOT_HEADLESS_SMOKE_PASS] schema=ipc/1.2 mode=ManualT1 routes=15 backend=[SIM] hw_val=False`
    - `CobotStudioJobUnifyTests`: PASS (`182 ms`)
    - `CobotThreeProcessLiveE2eTests`: `[B25_COBOT_3PROC_E2E_PASS] deadman_ms=1.65 f058_kill_ms=34.06 span_node=sf_appr tend_arc_off=true`, `LEAKED_PROCESSES=0`
    - `CobotAutonomyAndTechPacksR3Tests`: `[CI_U10_3PROC_E2E_PASS] gates=8/8_PASS audit_us=35.8 tend_arc_off=true b22_debt_02_hw_locked=true`, `LEAKED_PROCESSES=0`
    - `CobotSdk013Scene3dAndFzg1Tests`: `[AV3D_COBOT_3PROC_E2E_PASS] robots=3 stls=21 max_fk_err_mm=0.000E+000 f058_ms=66.51`
  - **Cổng cách ly đối xứng trực tiếp giữa hai root repo (`task-1342`):**
    - `repo-hmi-cobot/scripts/verify_cobot_isolation_gate.ps1 -RepoRoot repo-hmi-cobot -KukaRepoRoot repo-hmi-kuka`: **`4/4 PASS`** (`178/178` Gate 1 + `--headless-smoke` + `0` WPF/NetMQ/PDB/leak Gate 2 + **`CROSS_REPO_2UI=PASS: 4-core v0.1.5 SHA-256 Cobot==KUKA, KUKA 0-Avalonia, Cobot 5-pkg`** Gate 3 + `61/61` Gate 4).
    - `repo-hmi-kuka/scripts/verify_kuka_isolation_gate.ps1 -RepoRoot repo-hmi-kuka -CobotRepoRoot repo-hmi-cobot`: **`4/4 PASS`** (`1058/1058` Gate 1 + `0` Avalonia Gate 2 + **`CROSS_REPO_2UI=PASS: 4-core v0.1.5 SHA-256 KUKA==Cobot, KUKA 0-Avalonia, Cobot 5-pkg`** Gate 3 + `75/75` Gate 4).
  - **Pre-Commit (`task-1321`) & Post-Merge (`task-1342`) `./scripts/gate_local.sh --strict`:** **`LOCAL_GATE: PASS`** (`Protected checksums: 9/9 PASS`, `repo-contracts 4/4` + `repo-core-kernel 43/43 [27.87 s]` + `repo-hardware 8/8 [3.12 s]`).
  - **Trạng thái 9 repo lõi:** **`9/9 dirty = 0`**, **`FINAL_OWN_LIVE_PROCS = 0`**.

## 3. Giới hạn & Bước tiếp theo

- **Bảo toàn giới hạn:** `PENDING_LINUX_HW`, `hardware_validated=false`, `live_arc_execution_authorized=false`, `F058 <= 250 ms`, `ADR-012/013`, `0` push remote.
- **Đóng nợ:** `#1` & `#2` của `KABOT-IPC-CAPS-U1-GAP-01` đã đóng hoàn chỉnh trên đủ **4/4 tầng** (`controller @ 9ce0b179`, `HMI SDK v0.1.5 @ 6600d420`, `KUKA @ a7fea4ac`, `Cobot @ da4cc343`, **`CROSS_REPO_2UI = PASS`**). Ghi nhận 2 `NOTE` phi-chặn vào `KABOT-IPC-CAPS-U4B-DEBT-01` trong `DEBT.md`.
- **Next milestone đề xuất (mở New Thread):** `KABOT-CONTROL-AUTH-U1` (`R3`, mastership lease & server-side Studio allowlist enforcement, đóng `#3` của `KABOT-IPC-CAPS-U1-GAP-01`).

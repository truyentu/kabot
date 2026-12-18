# Checkpoint: `V3D-STUDIO-U2-VIEWCUBE-LABELS-LAYERS-AND-HUD` (`R2`)

- **Ngày hoàn tất & hợp nhất `main`:** 2026-12-11
- **Trạng thái:** `CONSOLIDATED_MAIN` (`feat/v3d-studio-u2-viewcube-labels-hud @ 612edb66` đã hợp nhất `--no-ff` → `repo-hmi-studio main @ 90716f66`; chốt đóng `C02-SIL-U1-DEBT-01` `2/2` trên `main`; `0` push remote, `0` xóa file, giữ nguyên `PENDING_LINUX_HW`, `hardware_validated=false`, `live_arc_execution_authorized=false`)
- **Worktree / Nhánh / Commit:**
  - Repo: `repo-hmi-studio`
  - Worktree: `debug_output/V3D-STUDIO/studio-u2-wt`
  - Nhánh: `feat/v3d-studio-u2-viewcube-labels-hud`
  - **Feature Commit SHA:** **`612edb669931b5b9d8288e239dac8b684ab84268`** (`612edb66`)
  - **Root Merge Commit SHA (`--no-ff`):** **`90716f66f29ce34556d2c35333843e9241bd726f`** (`90716f66`, parents `428a822f` + `612edb66`, `0` xung đột, cây mã trùng khớp 100% với `612edb66`, `DIFF_CHECK_RC = 0`, `dirty = 0`)
  - **Parent SHA trước hợp nhất:** **`428a822fb6a72b79c8aac46333ce1e1a59850950`** (`repo-hmi-studio main @ 428a822f`)
- **Phạm vi & Diff đã stage (`5` files, `+773/-32`, `STAGED_PROD_DIFF = 423 / 450 L`, `CACHED_DIFF_CHECK_RC = 0`, `WT_DIRTY_AFTER_COMMIT = 0`):**
  1. `src/RobotHmi.Studio.App/Viewport3D/StudioViewportOverlayControl.cs` (`+225 L`, mới): lớp phủ 2D High-DPI thuần Avalonia (`win-x64` + `linux-x64`, `0` WPF / `0` P/Invoke / `0` `unsafe` / `0` `NetMQ` / `0` `"Robot_controller"`, dùng `ImmutableSolidColorBrush`/`ImmutablePen` an toàn non-UI `.cctor`), **ViewCube tương tác có normal culling** (ẩn chữ mặt sượt `nDotV <= 0.28`, chặn IEEE-754 `NaN`/`Inf` với `float.IsFinite` + `!(nDotV > 0.03)`, lọc LMB + `e.Pointer.Capture(this)` + `OnDetachedFromVisualTree`, `ICustomHitTest` cho sự kiện ngoài ViewCube xuyên thẳng xuống `StudioOpenGlViewportAdapter`), và **nhãn 3D chống chồng lấn kiểu xoắn ốc AABB tất định** né góc ViewCube (giữ bất biến `0 px` overlap trên mọi khung kể cả khung hẹp `140×120`).
  2. `src/RobotHmi.Studio.App/Viewport3D/StudioOpenGlViewportAdapter.cs` (`+59/-12 = 71 L`, `500 L`): thêm sự kiện `ViewChanged` (bắn ngoài `lock`), `GetOverlayCameraState`, `ProjectWorldPoint`, và `GetLabelAnchorsSnapshot` lọc theo cờ hiển thị từng lớp, bỏ qua `live_tcp_trail`, sắp thứ tự tất định nhãn `VIOLATION` theo `NodeId` (`StringComparer.Ordinal`).
  3. `src/RobotHmi.Studio.App/Shell/StudioMainWindow.cs` (`+89/-15 = 104 L`, `292 L`): xếp chồng `ViewportOverlay` trên `Viewport` trong `Grid` (gỡ `ViewportOverlay.Detach()` trong `OnClosed`), thêm đủ **7 chip bật/tắt lớp** (`Robot`/`CAD`/`Zones`/`Path`/`Env`/`Frames`/`Grid` khởi tạo đúng trạng thái thực `Viewport`), nút xoay chế độ màu vệt (`STATE`/`PATH`/`SPEED`/`OFF`) + `CLR` (`_closed` & UI-thread safe), và thanh **Pose/Mode/Arc HUD chỉ-đọc fail-closed** dùng bộ đếm đơn điệu `_poseHudSeq`/`_twinStatusSeq` + kiểm `expectedEpoch` (chống race F058 cross-thread), chặn rò `LastFk`/`homeFk` cũ khi `UNCONFIGURED`/`NO_JOINTS`/`DOF_MISMATCH`/`INVALID_JOINTS`/`FK_ERROR`/`StaleTelemetry`/`Disconnected`, và khóa nhánh fallback `ActiveRobotModel is null` chỉ nhận `Configured != false && FrameId == "base"`.
  4. `src/RobotHmi.Studio.App/Program.cs` (`+18/-5 = 23 L`, `89 L`): **đóng `C02-SIL-U1-DEBT-01 #1`** trên nhánh feature — `RunHeadlessSmoke` kiểm và parse CLI trước khi khởi tạo `StudioDaemonSession`, bắt `ArgumentException` / `--rep` & `--pub` lẻ cặp / trùng khóa (`Duplicate`) / phần tử `null` / `args == null`, trả mã thoát `2` kèm `[STUDIO_CLI_ERROR]` trong khi bảo toàn 100% `--headless-smoke` hợp lệ.
  5. `tests/RobotHmi.Studio.Tests/StudioViewportOverlayAndHudTests.cs` (`+382 L`, mới, chia sẻ `[Collection("Test collection for RobotHmi.Studio.Tests.StudioOlpShellTests")]`): 5 bộ test TDD Red-Green bao phủ normal culling & grazing non-empty, IEEE-754 `NaN`/`Inf`, `ICustomHitTest` & `ShowViewCube = false`, AABB `0 px` overlap cả khung `800×600` & hẹp `140×120` chạy trên non-UI `[Fact]`, sắp thứ tự `VIOLATION` tất định, đủ `7/7` chip lớp & pre-configured `Viewport`, xoay chế độ vệt + `CLR`, fail-closed HUD (`UNCONFIGURED`/`DOF_MISMATCH`/`INVALID_JOINTS`/`Stale`/no-robot `base` vs `world`), F058 cross-thread OS `Thread` vs `DetachDaemonSession()` race, post-close no-op, và `Program.Main` `--headless-smoke` malformed/unpaired/duplicate args.
- **Scope OUT tuân thủ tuyệt đối:** `0` sửa `.csproj`, `local-sdk-feed`, HMI SDK `0.1.1` (`repo-hmi`), `StudioViewportCameraRig.cs`, `StudioProceduralMeshBuilder.cs`, `DigitalTwinSilSyncService.cs`, 8 sibling repos (`9/9` root code repos `dirty = 0` & nguyên HEAD), `cypweld`, `Robot_controller`, 9 file niêm phong, `ADR-001..011`, và `0` xóa/nới test cũ.

## Bằng chứng Kiểm chứng Hậu Sửa Cuối (`612edb66`)
1. **3-Target Release Build (`TreatWarningsAsErrors=true`):** `net8.0` (`8.90 s`), `win-x64` (`1.45 s`), `linux-x64` (`1.33 s`) — **`0W/0E`**.
2. **Headless xUnit:** **`46/46 PASS`** (`4 s`, `0` skip, `MaxParallelThreads=4`) + **Repeat-3 `StudioViewportOverlayAndHudTests`: `15/15 PASS`** (`69 / 69 / 72 ms`, `0` flake).
3. **Live 3-Process + Dual-Client SW08 SIL E2E (`ROBOTHMI_E2E_REQUIRE_LIVE=1` nối thẳng root `robotcontroller_daemon.exe @ 098e22b8` & `robotperception_daemon.exe @ ac0dc88b`):** **`2/2 PASS` (`14.09 s`)**
   - `[C02_SIL_U1_DUAL_CLIENT_E2E_PASS] fresh_ticks=167 stale_before_kill=0 fk_samples=167 max_fk_err_mm=0.000E+000 f058_kill_ms=45.50 LEAKED_PROCESSES=0`
   - `[B25_STUDIO_3PROC_E2E_PASS] f058_kill_ms=42.74 frozen_sha=02f5ef6dcc7c shadow_d9_rows=2 replay_d1=6242 replay_max_skew_ns=0 LEAKED_PROCESSES=0`
4. **Studio Outsource Isolation Gate 1–4 + `CROSS_REPO_3UI` (`verify_studio_isolation_gate.ps1`):** **`ALL 4 STUDIO OUTSOURCE ISOLATION GATES PASSED`** (`4/4` SDK `0.1.1` SHA-256, Gate 1 `net8.0`/`win-x64`/`linux-x64` `0W/0E` + `46/46 PASS [4 s]` + `--headless-smoke` exit 0, Gate 2 `0` PDB/P/Invoke/`unsafe`/WPF/`NetMQ`/`MockServer`/path leak, Gate 3 `CROSS_REPO_3UI=ALL_3_UI_ISOLATED_PASS`, Gate 4 `24/24 PASS [4 s]`).
5. **Strict Local Gate (`./scripts/gate_local.sh --strict`, Git Bash `High` priority):** **`LOCAL_GATE: PASS`** (`Protected checksums: 9/9 PASS`, `repo-contracts: 4/4 [0.17 s]`, `repo-core-kernel: 42/42 [20.59 s]`, `repo-hardware: 8/8 [3.05 s]`, `GATE_EXIT_CODE=0`).
6. **Round-2 Dual Independent Read-Only Review (`R2`):** **`2/2 VERDICT: READY`** (`0 BLOCKER / 0 MAJOR`)
   - `brand-spec-reviewer` (`fe2b29f7-6f78-4f7b-a1da-be027382be7b`): Round-1 `REVISE` (`0/2/5`) → sau khi xử lý toàn bộ → Round-2 **`VERDICT: READY` (`0 BLOCKER / 0 MAJOR / 0 MINOR`)**.
   - `brand-code-reviewer` (`bcd704e2-3fcd-4984-8aa4-3bddb238c29e`): Round-1 `REVISE` (`0/4/5`) → sau khi xử lý toàn bộ → Round-2 **`VERDICT: READY` (`0 BLOCKER / 0 MAJOR / 1 MINOR` lý thuyết phi-chặn, ghi vào `DEBT.md` `V3D-STUDIO-U2-DEBT-01`)**.
7. **Tính toàn vẹn Root & Môi trường:** `9/9` root code repos `dirty = 0` (`repo-contracts @ 6be4158c`, `repo-core-kernel @ 23fb54ba`, `repo-hardware @ fb76110e`, `repo-controller-app @ 098e22b8`, `repo-perception-ai @ ac0dc88b`, `repo-hmi @ 0df849c1`, `repo-hmi-studio @ 428a822f`, `repo-hmi-kuka @ 6ae88de2`, `repo-hmi-cobot @ 0d227276`), `WT_DIRTY_AFTER_COMMIT = 0`, `WORKSPACE_LEAKED_PROCS = 0`, `C:` `4.30 GiB` trống, `E:` `5.84 GiB` trống.

## Hợp nhất `--no-ff` & Kiểm chứng Trực tiếp trên Root (`2026-12-11`)
- **Root Merge Commit:** **`90716f66f29ce34556d2c35333843e9241bd726f`** (`90716f66`) trên `repo-hmi-studio main`, parents `428a822f` + `612edb66`, `0` xung đột, `5` files `+773/-32`, `MERGED_PROD_DIFF = 423 <= 450 L`, `DIFF_CHECK_RC = 0`, cây mã trùng khớp 100% với `612edb66`, `dirty = 0`, `0` xóa file, `0` push remote. Chốt đóng chính thức **`C02-SIL-U1-DEBT-01` `2/2`** trên `main`.
- **Root 3-Target Release Build (`TreatWarningsAsErrors=true`, `--no-incremental`):** `net8.0` (`15.17 s`), `win-x64` (`4.47 s`), `linux-x64` (`3.71 s`) — **`0W/0E`** (`RobotHmi.Studio.exe` đã xuất tại `repo-hmi-studio/src/RobotHmi.Studio.App/bin/Release/net8.0/win-x64/RobotHmi.Studio.exe`).
- **Root Headless xUnit (`xUnit.MaxParallelThreads=4`):** **`46/46 PASS`** (`4 s` & `5 s` 2 lượt liên tiếp, `0` skip; lượt đầu chạy kèm cờ thường `xunit.maxParallelThreads=4` ngay sau build lúc `MsMpEng` quét binary gặp 2 timeout `6 s` trên 2 test `ZmtpMockServer` cũ) + **Repeat-3 `StudioViewportOverlayAndHudTests`: `15/15 PASS`** (`89 / 182 / 82 ms`, `0` flake).
- **Root Live 3-Process + Dual-Client SW08 SIL E2E (`ROBOTHMI_E2E_REQUIRE_LIVE=1` nối thẳng root `robotcontroller_daemon.exe @ 098e22b8` & `robotperception_daemon.exe @ ac0dc88b`):** **`2/2 PASS` (`18.44 s`, `LIVE_E2E_RC = 0`)**:
  - `[C02_SIL_U1_DUAL_CLIENT_E2E_PASS] fresh_ticks=160 stale_before_kill=1 fk_samples=160 max_fk_err_mm=0.000E+000 f058_kill_ms=113.65 LEAKED_PROCESSES=0`
  - `[B25_STUDIO_3PROC_E2E_PASS] f058_kill_ms=48.94 frozen_sha=02f5ef6dcc7c shadow_d9_rows=2 replay_d1=12640 replay_max_skew_ns=0 LEAKED_PROCESSES=0`
- **Root Studio Outsource Isolation Gate 1–4 + `CROSS_REPO_3UI` (`verify_studio_isolation_gate.ps1`):** **`ALL 4 STUDIO OUTSOURCE ISOLATION GATES PASSED`** (`50.01 s`, `ISO_GATE_RC = 0`, `4/4` SDK `0.1.1` SHA-256, Gate 1 `0W/0E` 3 target + `46/46 PASS [4 s]` + `--headless-smoke` exit `0`, Gate 2 `0` leak, Gate 3 `CROSS_REPO_3UI=ALL_3_UI_ISOLATED_PASS`, Gate 4 `24/24 PASS [4 s]`).
- **Root `./scripts/gate_local.sh --strict` (Git Bash `High` priority):** **`LOCAL_GATE: PASS`** (`108.30 s`, `Protected checksums: 9/9 PASS`, `repo-contracts: 4/4 [0.12 s]`, `repo-core-kernel: 42/42 [20.58 s]`, `repo-hardware: 8/8 [3.39 s]`; lượt trước gặp 1 gai Windows Non-RT preemption trên `test_boundary_s_and_lookahead.cpp:208` `p50=39.2 µs / p99=155.6 µs` nguyên trạng).
- **Vệ sinh Root:** `9/9` root code repos `dirty = 0` (`repo-contracts @ 6be4158c`, `repo-core-kernel @ 23fb54ba`, `repo-hardware @ fb76110e`, `repo-controller-app @ 098e22b8`, `repo-perception-ai @ ac0dc88b`, `repo-hmi @ 0df849c1`, `repo-hmi-studio @ 90716f66`, `repo-hmi-kuka @ 6ae88de2`, `repo-hmi-cobot @ 0d227276`), `WORKSPACE_LEAKED_PROCS = 0`, `C:` `4.20 GiB` trống, `E:` `5.84 GiB` trống.

## Lệnh Khởi Chạy Bài Test Liên Thông 3 Tiến Trình `SW08` Dual-3D Digital Twin SIL
- **Điều kiện an toàn giữ cứng:** Simulation / `DRY_RUN` trên Windows; `hardware_validated=false`, `live_arc_execution_authorized=false`, `PENDING_LINUX_HW`.
- **Tiến trình 1 — Controller Daemon (`repo-controller-app main @ 098e22b8`, `PUB JOINT_TELEMETRY` `40 Hz` mặc định):**
  ```powershell
  & "E:\DEV_CONTEXT_PROJECTs\generic_robot_control\repo-controller-app\build\Release\robotcontroller_daemon.exe" `
    --rep tcp://127.0.0.1:5555 --pub tcp://127.0.0.1:5556 `
    --packages-dir "E:\DEV_CONTEXT_PROJECTs\generic_robot_control\repo-controller-app\tests\fixtures" `
    --jobs-dir "E:\DEV_CONTEXT_PROJECTs\generic_robot_control\debug_output\C02-SIL\live_run\jobs" `
    --data-root "E:\DEV_CONTEXT_PROJECTs\generic_robot_control\debug_output\C02-SIL\live_run\data" `
    --session-id sw08_sil_run01 --initial-model robot_package_e2_valid `
    --pub-heartbeat-cycles 50 --pub-joint-cycles 25 --max-runtime-ms 0
  ```
- **Tiến trình 2 — Controller 3D Digital Twin HMI (`repo-hmi-studio main @ 90716f66`, đã có đủ `C02-SIL-U1` + `V3D-STUDIO-U1` + `V3D-STUDIO-U2`):**
  ```powershell
  & "E:\DEV_CONTEXT_PROJECTs\generic_robot_control\repo-hmi-studio\src\RobotHmi.Studio.App\bin\Release\net8.0\win-x64\RobotHmi.Studio.exe" `
    --rep tcp://127.0.0.1:5555 --pub tcp://127.0.0.1:5556 `
    --packages-dir "E:\DEV_CONTEXT_PROJECTs\generic_robot_control\repo-controller-app\tests\fixtures" `
    --robot-yaml "robot_package_e2_valid.yaml" `
    --display-mesh-root "<thu_muc_xuat_SW07_CAD>" `
    --display-mesh "<ten_file_cad_display_mesh.json>" `
    --robot-base-xyz-rpy-deg "0,0,0,0,0,0"
  ```
- **Tiến trình 3 — `WeldStudio.exe` (`cypweld` / mốc `SW08`, dùng gói NuGet HMI SDK `v0.1.1` tại `debug_output/HMI-SDK-011/nupkg_main`):** kết nối `ZmtpReqClient` (`tcp://127.0.0.1:5555`) + `ZmtpSubClient` (`tcp://127.0.0.1:5556`, `ipc/1.1`), chạy `START_HOMING -> SET_WELD_RECIPE -> IMPORT_WELD_JOB` (`"weld-job/0.1"` kèm `"weave_ownership"` + `"trajectory_contains_weave"`, dùng `"job_id"` trong `--jobs-dir` nếu `> 64 KiB`) `-> START_JOB` (`allow_t1_dry_run: true` hoặc `MANUAL_T2` + `deadman_held` + `WELD_SET_DRY_RUN`), đồng bộ 3D bằng `PUB JOINT_TELEMETRY` (`IpcCodec.TryReadJointPositions`) & `WELD_STATE`.

## Bước kế tiếp đề xuất
1. **Khi `cypweld` hoàn tất các tính năng đang nâng cấp và mở mốc `SW08`:** khởi chạy ngay bài test liên thông 3 tiến trình Dual-3D Digital Twin SIL trên Windows (`DRY_RUN`) theo 3 lệnh ở trên.
2. **Hoặc khi tiếp tục các nhánh khác của `generic_robot_control`:** chạy thực nghiệm Wave 3 Cloud Linux GPU (`V6-U7B` + `V6-U8`) theo `docs/plans/V6-W3-CLOUD-GPU-RUNBOOK.md`, hoặc dọn nợ kỹ thuật / chuẩn bị hạ tầng Linux `PREEMPT_RT` + `gcovr` (`PENDING_LINUX_HW`). Giữ nguyên các worktree tại `debug_output/` (`0` xóa file chưa duyệt) và `0` push remote.

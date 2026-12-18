# Checkpoint: B24-U3-KUKA-3D-TECHPACKS-E2E & Hợp nhất `repo-hmi-kuka main`

- **Task ID:** `B24-U3-KUKA-3D-TECHPACKS-E2E` (`R2`, kèm hoàn thiện tại `B24-R3-FIX2` & `B24-R3-FIX3`)
- **Last updated:** 2026-12-03
- **Repo độc lập:** `e:\DEV_CONTEXT_PROJECTs\generic_robot_control\repo-hmi-kuka`
- **Nhánh / Commit U3:** `b24/kuka-3d-techpacks-e2e` @ `d93d1e9136b3423cdd4a7ae145ee2141accfb876` + `6a1799d989c71fcde6ecf30e0d239180ff08bf02` (`PROD_DIFF = 722 <= 800`, worktree `u3-kuka-3d-techpacks-e2e-wt`) → tiếp nối qua `B24-R3-FIX1` (`adb2cd45`) → `B24-R3-FIX2` (`e9a53fd4`) → `B24-R3-FIX3` (`3d64c70d`)
- **Merge hợp nhất cục bộ `--no-ff` vào `repo-hmi-kuka main`:** **`545c8efe9f5efe672bcb313504bbc9f07f962eb1`** (`dirty = 0`)

## Những gì đã hoàn thành
1. **`HelixScene3DViewportAdapter : IScene3DViewportAdapter, IDisposable` (`src/RobotHmi.Kuka.App/Hmi/Viewport3D/HelixScene3DViewportAdapter.cs`):**
   - Dựng trực tiếp trên `RobotHmi.Scene3D.Core` (`0` `ViewportService`, `0` C++ checkout) + `HelixToolkit.Wpf`: link robot N-DOF `3..11` trục, OBB `WorkspaceZone` & `world-snapshot/0.1`, `WeldSeamTrail3D`, `AllowedPoseEnvelopeDto`, `SourceSpanDto` highlight hai chiều và world-space `HitTest` (`node.WorldTransform`, pháp tuyến xoay theo `R`, `FindTriangleIndex`), cập nhật `MatrixTransform3D` tại chỗ bảo toàn `_nodesById`, kiểm `IsFinite`, `AssertSta()`.
2. **`KukaShellHost : IShellHost` & 3 gói `ITechPack` thương mại (`src/RobotHmi.Kuka.App/Hmi/TechPacks/KukaShellHostAndTechPacks.cs`):**
   - `Vision6DTechPack` (`LOCATE_WORKPIECE_6D` + `FREEZE_SKILL_TEMPLATE` kèm 2-step T1 prompt + xóa `_activeEnvelope`/`_locatedWorkpieceObb` khi emergency/đổi mode).
   - `CadMultiSeamTechPack` (`EXTRACT_CAD_WELD_SEAMS` + `PLAN_MULTI_SEAM_WELD_JOB` kèm 2-step T1 prompt).
   - `BeadQaTechPack` (`INSPECT_POSTWELD_BEAD` + `ACK_AUTONOMY_BEAD_REJECT` + single-shot rework `<= 1` chỉ cho phép khi `SafeReady && ManualT1 && !Estop && !DriveFault && !RobStopLatched`, bắt buộc `_beadRejectLatched` trước khi ack/reset).
   - Cả 3 gói đều kiểm TOCTOU trước và sau `await`; khi mất kết nối/stale (F058), `KukaShellHost` xóa sạch cả overlays lẫn node `robot:*` và tái kiểm `ActiveRouteId`; nối live vào `HmiShellView`/`HmiShellViewModel` (`SafetyBannerText`, `ActiveKinematicsModel`, `SyncTechPackHostTickAsync`, dọn `adapter.Dispose()` khi đóng cửa sổ 3D).
3. **Outsource Isolation Gate 1–4 (`scripts/verify_kuka_isolation_gate.ps1`):**
   - Precheck xác minh SHA-256 đúng `4/4` gói `.nupkg` v`0.1.0`.
   - Gate 1 (`ZeroCoreCheckoutGate`): sao chép sạch sang `%TEMP%` hoàn toàn cô lập (`0` C++ checkout), restore từ `./local-sdk-feed`, build `0W/0E`, chạy toàn bộ unit/integration tests (`Category!=Live3ProcessE2E`) và `RobotHmi.Kuka.exe --sta-smoke` (timeout `20 s`).
   - Gate 2 (`ZeroPathAndSourceLeakGate`): quét nhị phân ASCII + UTF-16LE even/odd + IL metadata P/Invoke trên `.dll`/`.exe`, kiểm `0 .pdb`, kiểm `deps.json` & `App\bin\Release` không lọt `MockServer`/`NetMQ`, quét `src/` & `tests/` không rò đường dẫn host.
   - Gate 3 (`CrossUiIsolationGate`): xác nhận `CROSS_REPO_3UI=KUKA_ISOLATED_PASS | COBOT_STUDIO=DEFER_TO_B25`.
   - Gate 4 (`AntiFakeTelemetryGate`): kiểm F058 `<= 250 ms` + `JOG_STOP` + `F059=0` + TechPack T1 gates (khôi phục env trong `finally`).

## Bằng chứng Tái Kiểm Chứng Sau Merge trên `repo-hmi-kuka main @ 545c8efe`
1. `dotnet build RobotHmi.Kuka.sln -c Release -p:TreatWarningsAsErrors=true`: **`0 Warning(s), 0 Error(s)`**.
2. `scripts/verify_kuka_isolation_gate.ps1 -RepoRoot e:\DEV_CONTEXT_PROJECTs\generic_robot_control\repo-hmi-kuka`: **ALL 4 GATES PASS**:
   - Gate 1 (`%TEMP%\kuka_iso_gate_28716_1796284978807`): **`1003/1003` PASS** (`0` failed, `0` skipped), `--sta-smoke` exit `0`.
   - Gate 2: **PASS** (`0` leaks, `0 .pdb`, `4/4` exact `.nupkg`).
   - Gate 3: **PASS** (`CROSS_REPO_3UI=KUKA_ISOLATED_PASS | COBOT_STUDIO=DEFER_TO_B25`).
   - Gate 4: **`22/22` PASS** (`0` failed, `0` skipped).
3. **`Live3ProcessE2E`** (`robotperception_daemon.exe` + `robotcontroller_daemon.exe` + `RobotHmi.Kuka.exe --sta-smoke`, không silent fallback): **`1/1` PASS** (`10 s`, N-DOF 4/5/7/9-DOF + live FK 3D + `AUT_EXT` + KRL `#BSTEP` + live F059 25%->100% + `ACKNOWLEDGE_SAFETY_FAULT` & re-home + live Perception RPCs `CALIBRATE_BASE_INDIRECT_4PT`/`LOCATE_WORKPIECE_6D`/`EXTRACT_CAD_WELD_SEAMS`/`INSPECT_POSTWELD_BEAD`/`REVIEW_BEAD_INSPECTION` + 3 TechPacks + live `[HW — CiA-402]` `0x0006` + sudden kill **`f058_kill_ms = 42.86 ms <= 250 ms`**, **`LEAKED_PROCESSES = 0`**).
4. **`./scripts/gate_local.sh --strict`** (hậu merge): **`LOCAL_GATE: PASS`** (`Protected checksums: 9/9 PASS`, `repo-contracts: 2/2`, `repo-core-kernel: 35/35`, `repo-hardware: 4/4`).
5. **Kiểm tra cách ly toàn workspace:** 7 sibling repo hiện có không thay đổi `HEAD` hay `dirty`, `Robot_controller` không bị ghi, `0` xóa file/nhánh/worktree, `0` push remote.

## Giới hạn & Nợ ghi nhận
- Giữ nguyên `PENDING_LINUX_HW`, `STRUCT-DEBT-02`, `B21-DEBT-01/02`, `B22-DEBT-02`, `B23-DEBT-01`, `F038/F039 DEFER`, `CROSS_REPO_3UI=KUKA_ISOLATED_PASS | COBOT_STUDIO=DEFER_TO_B25`.
- Ghi mới `B24-DEBT-01` (`robotcontroller_daemon.exe` đóng băng hiện từ chối `SET_OPERATION_MODE(T2)` trực tiếp bằng `MODE_CHANGE_REJECTED`), `B24-DEBT-02` (các op phụ SmartHMI ngoài ~44 op cốt lõi trong bảng 136 op), và `B24-DEBT-03` (`EngineeringMeshResolver.cs` + `SubPumpLoopAsync` không giải mã trực tiếp payload PUB) tại `DEBT.md`.
- **Chờ Human Safety Review (`R3`) sign-off** cho 5 commit `R3` (`8fa02368`, `91def45d`, `adb2cd45`, `e9a53fd4`, `3d64c70d`) và merge hợp nhất `repo-hmi-kuka main` (`545c8efe`).

# Plan: B24-HMI-KUKA-STANDALONE-V4 (`repo-hmi-kuka`)

- **Trạng thái:** COMPLETED_CONSOLIDATED_MAIN_PENDING_R3_HUMAN_SIGNOFF (`repo-hmi-kuka main @ 545c8efe9f5efe672bcb313504bbc9f07f962eb1`)
- **Last updated:** 2026-12-03
- **Workflow:** Antigravity V4 (`AGENTS.md` sau `ORCH-11`)
- **Kiến trúc tham chiếu:** `ADR-007`, `ADR-008`, `ADR-009`, `ADR-010`, `docs/architecture/01_HMI_SDK_AND_MULTI_REPO_BOUNDARY.md`, `docs/architecture/05_KUKA_BRIDGE_1TO1_MAPPING.md`, `docs/architecture/06_BATCH_EXECUTION_ROADMAP_B20_B25.md`
- **Nguồn kế thừa chỉ đọc:** `E:/DEV_CONTEXT_PROJECTs/Robot_controller` commit `24801e74` (`UI07 B02`, `22` thư mục `Hmi/`, `66` routes `ApprovedRoutes.json`; TUYỆT ĐỐI `0` ghi/sửa trên `Robot_controller`)
- **4 gói HMI SDK v0.1.0 đầu vào:** `debug_output/B22-VISION-VLA-TWO-TIER-AUTONOMY-V4/nupkg_r3fix3/` (`Protocol` `F6C6FF5F...`, `Scene3D.Core` `2416A757...`, `MockServer` `FC255032...`, `Abstractions` `A038B7E3...`)
- **Repo độc lập đích:** `e:\DEV_CONTEXT_PROJECTs\generic_robot_control\repo-hmi-kuka` (nhánh chính `main`; worktrees/evidence tại `debug_output/B24-HMI-KUKA-STANDALONE-V4/`)

## 1. Phân rã Unit & Trần `PROD_DIFF <= 800`
1. **Commit 0 (`B24-U0` Baseline Verbatim Import — ngoại lệ verbatim copy đã duyệt kèm `BASELINE_PROVENANCE.sha256`):**
   - Nhập nguyên bản `0` sửa đổi từ `Robot_controller @ 24801e74`: `245` file `Hmi/` (đã loại 5 file `Engineering*`), `21` file DTO/interface không-NetMQ từ `RobotController.Common`, `WeldSeamFoldingStrategy.cs`, `RegexHelper.cs`, `Resources/KRL.xshd`, `Assets/Templates/Module.{src,dat}`, bộ unit/STA test sạch `RobotController.Tests/Hmi/`, và `local-sdk-feed/*.nupkg` + `SDK_FEED_SHA256.txt`.
2. **`B24-U1-KUKA-INIT-CLEAN-CUT` (`R2`, nhánh `b24/kuka-init-clean-cut`, authored `PROD_DIFF <= 800`):**
   - Tạo `RobotHmi.Kuka.sln`, `Directory.Build.props`, `nuget.config` (relative `./local-sdk-feed`), `RobotHmi.Kuka.Contracts.csproj`, `RobotHmi.Kuka.App.csproj`, `RobotHmi.Kuka.Tests.csproj`, `App.xaml(.cs)` mới (`0` NetMQ, `0` ViewportService, `0` legacy MainWindow).
   - Phẫu thuật 4 file: nội địa hóa `ExternalAxisStateData` & `WorkpieceMountData` vào `Hmi/Foundation/SessionRestoreDraft.cs`; gỡ `EngineeringWorkspace*` khỏi `Hmi/Shell/{HmiShellView.xaml,HmiShellView.xaml.cs,HmiShellViewModel.cs}` (giữ nguyên layout `66` routes).
   - Xác minh `dotnet build -c Release -p:TreatWarningsAsErrors=true` `0W/0E`, quét `0` NetMQ/ViewportService/EngineeringWorkspace/C++ core refs, chạy xanh `100%` bộ unit/STA tests kế thừa sạch.
3. **`B24-U2A-KUKA-FOUNDATION-ADAPTER` (`R3`, nhánh `b24/kuka-foundation-adapter`, authored `PROD_DIFF <= 800`):**
   - Gỡ 3 khóa cứng tại `Hmi/Foundation/{HmiSessionContext.cs,HmiSimRuntimeClient.cs}`:
     1. Thay `DriverName != "FirmwareSimulator"` bằng kiểm `ipc_schema_major == 1` & `backend_kind ∈ {"sim", "cia402_hw"}` kèm nhãn trung thực `[SIM]`/`[HW — CiA-402]` (`F058`).
     2. Mở tập `sim_mode` hợp lệ thành `("T1" | "T2" | "AUT" | "AUT_EXT")`.
     3. Chấp nhận `joints.Length ∈ [3, 11]` + `joint_kind_mask11` (`HmiUnits` `rad->deg`/`m->mm`) + `ProjectKuka8DisplayView` hiện `"—"` cho ô chưa cấu hình (`F059 = 0`, không bịa `0.0`).
   - Triển khai `GenericDaemonIpcAdapter : IIpcClientService` bọc `ZmtpIpcV11Client` + `SafetyBannerGuard` (`F058 <= 250 ms`), ánh xạ 10 thành phần trực tiếp, phát khẩn `JOG_STOP` khi disconnect/dispose/mất focus, chặn 115 hàm CNC/G-code cũ bằng `NotSupportedException`.
   - Triển khai lõi `HmiSimOpTranslator` Nhóm A + B1/B2 (`SYNC`, mode/override/jog, program catalog/source/compile, BCO/block-select/step-mode/`#BSTEP` 4 mũi tên đỏ).
4. **`B24-U2B-KUKA-SIMOP-TRANSLATOR-EXT` (`R3`, nhánh `b24/kuka-simop-translator-ext`, authored `PROD_DIFF <= 800`):**
   - Hoàn thiện `HmiSimOpTranslator` Nhóm B3/B4/C (Nabot `1..99` recipes/weaves CAS CRUD, `WELD_SET_DRY_RUN`, `WELD_ACK_INTERRUPT`, `SUBMIT`/`SPS.SUB`, `AUT_EXT` thật vs `CONFIG_SIM` cô lập UI `motion_dispatched=false`, `Frames`/`Station`/`Zones`/`Logbook`/`CallerStack`/`InterruptTable`/`DigitalIO` khóa `$OUT` ở `AUTO`/`EXT`, `Auth`, `Backup/Restore`, từ chối cứng `WELD_INJECT_RUNTIME_FAULT` trong production).
   - Bộ R3 4 nhóm test trên `RobotHmi.MockServer 0.1.0`: Unit (10 thành phần + 3 khóa cứng + Nhóm A/B/C), Property (`F058`/`F059`/không bịa `0.0`/cấm bypass), Fuzz (`>= 10,000` payload lỗi/NaN), Timing (`SuddenDisconnect` & `JOG_STOP <= 250 ms`) + integration suite SmartHMI/Welding/Backward trên `MockServer`.
5. **`B24-U3-KUKA-3D-TECHPACKS-E2E` (`R2`, nhánh `b24/kuka-3d-techpacks-e2e`, authored `PROD_DIFF <= 800`):**
   - Triển khai `HelixScene3DViewportAdapter : IScene3DViewportAdapter` trên `RobotHmi.Scene3D.Core` + `HelixToolkit.Wpf` (robot links `3..11` trục, OBB `WorkspaceZone`/`world-snapshot/0.1`, `WeldSeamTrail3D`, `AllowedPoseEnvelopeDto`, `SourceSpanDto`, `EntityPicked`; `0` `ViewportService`).
   - Triển khai `KukaShellHost : IShellHost` + 3 gói `ITechPack` (`Vision6DTechPack`, `CadMultiSeamTechPack`, `BeadQaTechPack` có `ITwoStepSafetyPrompt` `T1` + single-shot rework `<= 1`) tích hợp vào shell.
   - Viết `scripts/verify_kuka_isolation_gate.ps1` xác minh Outsource Isolation Gate 1–4 (sao chép cô lập `%TEMP%` 0 C++ checkout, 0 path/NetMQ/ViewportService/PInvoke leak, 0 cross-UI ref, F058 `<= 250 ms`).
   - Chạy E2E 3 tiến trình thật (`robotcontroller_daemon.exe` @ `1585faa1` + `perception_daemon.exe` @ `18544f2d` + `RobotHmi.Kuka.App` STA WPF Smoke) + `./scripts/gate_local.sh --strict`.

## 2. Kiểm duyệt & Bảo toàn Giới hạn
- Dual Independent Read-Only Review (`brand-spec-reviewer` & `brand-code-reviewer`) phải đạt `VERDICT: READY` (`0 BLOCKER / 0 MAJOR`) trước hợp nhất `--no-ff` vào `repo-hmi-kuka main`.
- 7 sibling repo hiện có không thay đổi `HEAD` hay trạng thái `dirty`; `9/9` file niêm phong nguyên vẹn; `0` xóa file/nhánh/worktree; `0` push remote; `0` chạy phần cứng thật.
- Bảo toàn: `PENDING_LINUX_HW`, `STRUCT-DEBT-02`, `B21-DEBT-01/02`, `B22-DEBT-02`, `B23-DEBT-01`, `F038/F039 DEFER`, `CROSS_REPO_3UI` (Cobot/Studio `DEFER_TO_B25`).
- Các commit `R3` của `B24-U2A/U2B` + merge `repo-hmi-kuka main` sẽ được trình Human Safety Review (`R3`) sign-off sau bàn giao.

# Checkpoint: B24-U1-KUKA-INIT-CLEAN-CUT

- **Task ID:** `B24-U1-KUKA-INIT-CLEAN-CUT` (`R2`)
- **Last updated:** 2026-12-03
- **Repo độc lập:** `e:\DEV_CONTEXT_PROJECTs\generic_robot_control\repo-hmi-kuka`
- **Baseline Verbatim Commit 0 (`main`):** `f7b9280033608caafc49c96e2fef685b65c1f640` (nhập nguyên bản `0` sửa đổi từ `E:/DEV_CONTEXT_PROJECTs/Robot_controller @ 24801e74` [`UI07 B02`, `22` thư mục `Hmi/`, `66` routes] + `BASELINE_PROVENANCE.sha256` + 4 gói `.nupkg` HMI SDK v`0.1.0` + `SDK_FEED_SHA256.txt`; `0` ghi lên `Robot_controller`)
- **Nhánh / Commit U1:** `b24/kuka-init-clean-cut` @ `b707fe240d31bc28ac3e7a423d177b420969c2fc` (worktree bảo toàn: `debug_output/B24-HMI-KUKA-STANDALONE-V4/u1-kuka-init-clean-cut-wt`)
- **Merge hợp nhất `repo-hmi-kuka main`:** `545c8efe9f5efe672bcb313504bbc9f07f962eb1`
- **Authored `PROD_DIFF` (`src/`):** `433 <= 800` dòng

## Những gì đã hoàn thành
1. Khởi tạo solution WPF độc lập `RobotHmi.Kuka.sln`, `Directory.Build.props` (`Deterministic=true`, `PathMap`, `DebugType=none`, `EmbedAllSources=false`, `AllowUnsafeBlocks=false`, `TreatWarningsAsErrors=true`), `nuget.config` trỏ tương đối `./local-sdk-feed` (chứa đúng 4 gói HMI SDK v`0.1.0`: `RobotHmi.Protocol`, `RobotHmi.Scene3D.Core`, `RobotHmi.MockServer`, `RobotHmi.Abstractions`).
2. Phẫu thuật sạch 4 file nền: nội địa hóa `ExternalAxisStateData` & `WorkpieceMountData` vào `Hmi/Foundation/SessionRestoreDraft.cs`; gỡ hoàn toàn `EngineeringWorkspace*`, `ViewportService`, `NetMQ` và cửa sổ legacy khỏi `App.xaml(.cs)` & `Hmi/Shell/{HmiShellView.xaml,HmiShellView.xaml.cs,HmiShellViewModel.cs}` trong khi giữ nguyên layout 597×800 SmartHMI với đủ `66` routes.
3. Tạo `UnsupportedLegacyIpcBase` và bộ test hợp đồng sạch `tests/RobotHmi.Kuka.Tests/Hmi/Bridge/KukaCleanCutContractTests.cs`.

## Bằng chứng kiểm chứng
- `dotnet build RobotHmi.Kuka.sln -c Release -p:TreatWarningsAsErrors=true`: **`0 Warning(s), 0 Error(s)`**.
- Quét tĩnh `src/` & `RobotHmi.Kuka.App.csproj`: **`0` `NetMQ`**, **`0` `ViewportService`**, **`0` `EngineeringWorkspace`**, **`0` `ProjectReference` C++ Core**, **`0` `MockServer`** trong `RobotHmi.Kuka.App`.
- Toàn bộ unit/STA test kế thừa sạch tại mốc U1: **`981/981` PASS** (`0` failed, `0` skipped) và `RobotHmi.Kuka.exe --sta-smoke` thoát mã `0`.
- Lưu ý phi-chặn: `src/RobotHmi.Kuka.App/Hmi/Shell/EngineeringMeshResolver.cs` (sạch NetMQ/ViewportService/EngineeringWorkspace) được giữ nguyên theo chính sách `0` xóa file (ghi nhận `B24-DEBT-03`).

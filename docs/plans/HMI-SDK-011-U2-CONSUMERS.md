# Plan: `HMI-SDK-011-U2-CONSUMERS` (`R2`)
Trạng thái: CONSOLIDATED_ON_MAIN (kuka @ 597d1a56, cobot @ 0d227276, studio @ 54a61335)
Last updated: 2026-12-10

## 1. Mục tiêu & Phạm vi (Scope Fence đã duyệt)
- **Risk Tier:** `R2` (Nâng cấp 3 repo UI consumer sang HMI SDK v`0.1.1` chính thức từ `debug_output/HMI-SDK-011/nupkg_main` [commit `0df849c1`]; `0` chạm 6 sibling repos gồm `repo-hmi`, `repo-controller-app`, `repo-perception-ai`, 3 repo lõi).
- **Worktrees / Nhánh (`debt/hmi-sdk-011-consumer`):**
  1. `debug_output/HMI-SDK-011/kuka-sdk-011-wt` (từ `repo-hmi-kuka main @ 545c8efe`)
  2. `debug_output/HMI-SDK-011/cobot-sdk-011-wt` (từ `repo-hmi-cobot main @ fdc2606f`)
  3. `debug_output/HMI-SDK-011/studio-sdk-011-wt` (từ `repo-hmi-studio main @ 671b7878`)
- **Thay thế đích danh 12 gói `.0.1.0.nupkg` cũ đã được duyệt:** thay 4 file `local-sdk-feed/RobotHmi.{Protocol,MockServer,Scene3D.Core,Abstractions}.0.1.0.nupkg` ở mỗi worktree (tổng 12 file) bằng 4 file `0.1.1.nupkg` chính thức từ `debug_output/HMI-SDK-011/nupkg_main` để đáp ứng `allNupkgs.Count -eq 4` và `CROSS_REPO_3UI` (SHA-256 đồng nhất 3/3 UI). Không xóa bất kỳ file nào khác.
- **Hạng mục kỹ thuật & nợ đóng (`PROD_DIFF <= 150 L` mã C#/csproj/script tổng cộng cả 3 repo):**
  1. **`repo-hmi-kuka`:**
     - Cập nhật `local-sdk-feed/` (`0.1.1` + `SDK_FEED_SHA256.txt`), `scripts/verify_kuka_isolation_gate.ps1` (`v0.1.0 -> v0.1.1`), `RobotHmi.Kuka.App.csproj` & `RobotHmi.Kuka.Tests.csproj` (`0.1.0 -> 0.1.1`).
     - `GenericDaemonIpcAdapter.cs`: gán `_client.DefaultRequestTimeoutMs = _requestTimeoutMs`; truyền `_requestTimeoutMs` vào `_client.StepBackwardHoldLease(200, 50.0, _requestTimeoutMs)` và `_pollTimeoutMs` vào `_client.SendJogStop(_pollTimeoutMs)` (đảm bảo emergency `JOG_STOP` không bao giờ chặn `1500 ms` vượt F058).
     - `KukaCleanCutContractTests.cs`: cập nhật exact version pin `0.1.0 -> 0.1.1` (giữ nguyên độ chặt `Assert.Contains`) và thêm regression tests (`KukaSdk011UpgradeTests.cs`) cho `DefaultRequestTimeoutMs`, `StepBackwardHoldLease` timeout propagation, `SendJogStop` timeout <= `_pollTimeoutMs`, non-blocking `Disconnect()` khi RPC dài đang bay, và logbook `> 240..1024` ký tự.
  2. **`repo-hmi-cobot`:**
     - Cập nhật `local-sdk-feed/` (`0.1.1` + `SDK_FEED_SHA256.txt`), `scripts/verify_cobot_isolation_gate.ps1` (`v0.1.0 -> v0.1.1`), `RobotHmi.Cobot.App.csproj` & `RobotHmi.Cobot.Tests.csproj` (`0.1.0 -> 0.1.1`).
     - `CobotDaemonClient.cs`: gỡ bỏ `TryReadWave8WithLongLogbookCompat` (đóng `B25-DEBT-01` phía Cobot), đọc thẳng `IpcCodec.TryReadWave8CellOpsState(w8Env.Payload)`; gán `_client.DefaultRequestTimeoutMs = _requestTimeoutMs` và truyền `_requestTimeoutMs` vào `GetBackwardTraceState(_requestTimeoutMs)` & `StepBackwardHoldLease(leaseMs, speedMmS, _requestTimeoutMs)` (đóng `B25-DEBT-02 #2` phía Cobot).
     - `PreflightDiagnosticsPanel.cs`: gỡ hằng & miễn trừ `EmptySha256` trong `SendCompileAndBco`, siết so sánh chặt `dto.SourceSha256 == expectedSha` (đóng `CI-U5-DEBT-01 #2`, đồng thời giảm dung lượng file dưới trần `audit_modularity.py`).
     - `CobotShellHost.cs`: thêm kiểm `if (Interlocked.Read(ref _sessionGen) != sessGen || Interlocked.Read(ref _tickGen) != myTickGen) break;` bên trong vòng `foreach (var p in packs)` ở `ProcessTelemetryTickAsync` (đóng `B25-DEBT-02 #1`).
     - Thêm regression tests (`CobotSdk011UpgradeTests.cs`): kiểm nhận nguyên vẹn `last_logbook_message` 300..1024 ký tự không cắt cụt (và fail-closed ở 1025), kiểm bác bỏ `EmptySha256` từ daemon lỗi, kiểm truyền `_requestTimeoutMs` tới `GetBackwardTraceState` & `StepBackwardHoldLease`, và kiểm `CobotShellHost` dừng gọi TechPack thứ 2 khi `NotifyDisconnect` hoặc tick mới xen vào giữa vòng `foreach`.
  3. **`repo-hmi-studio`:**
     - Cập nhật `local-sdk-feed/` (`0.1.1` + `SDK_FEED_SHA256.txt`), `scripts/verify_studio_isolation_gate.ps1` (`v0.1.0 -> v0.1.1`), `RobotHmi.Studio.App.csproj` & `RobotHmi.Studio.Tests.csproj` (`0.1.0 -> 0.1.1`).
     - `StudioDaemonSession.cs`: gỡ bỏ `TryReadWave8WithLongLogbookCompat` (đóng trọn `B25-DEBT-01`), đọc thẳng `IpcCodec.TryReadWave8CellOpsState(w8Env.Payload)`; gán `_client.DefaultRequestTimeoutMs = _requestTimeoutMs` (đóng trọn `B25-DEBT-02 #2` cho toàn bộ typed wrappers).
     - `StudioAdversarialReviewRegressionTests.cs`: cập nhật dòng 736 từ `Assert.Equal(240, ...)` (giả định cắt cụt `0.1.0`) lên `Assert.Equal(260, snap.Wave8!.LastLogbookMessage.Length)` (bảo toàn trọn vẹn chuỗi 260 ký tự không mất dữ liệu); thêm regression tests (`StudioSdk011UpgradeTests.cs`) cho `DefaultRequestTimeoutMs` propagation trên typed wrapper (`GetModelRegistry` / `GetSkillTemplateState`) và `StudioDaemonSession.Disconnect()` non-blocking `< 200 ms` khi RPC dài đang bay qua `ZmtpReqClient` thật.

## 2. Kiểm chứng Bắt buộc & Cổng Duyệt
1. **TDD Red-Green:** viết các ca test chứng minh hành vi cũ thiếu (`EmptySha256` từng bị bỏ qua, `CobotShellHost` từng gọi tiếp TechPack #2 sau khi `NotifyDisconnect` trong Pack #1, `260`-char logbook từng bị cắt xuống `240`), xác nhận Red FAIL rồi triển khai & xác nhận Green PASS.
2. **Build & Modularity:** `dotnet build -c Release -p:TreatWarningsAsErrors=true` `0W/0E` trên cả 3 UI (kèm `win-x64` & `linux-x64` cho Cobot & Studio); `audit_modularity.py` PASS `7/7` (`fail=0, warn=0`) trên `cobot-sdk-011-wt`.
3. **Unit / Regression & Live 3-Process E2E:** `100%` test PASS (`0` skip) trên cả 3 UI nối daemon C++ root (`repo-controller-app @ 8c20da03` & `repo-perception-ai @ ac0dc88b`).
4. **3 Outsource Isolation Gates + `CROSS_REPO_3UI`:** chạy đủ `verify_kuka_isolation_gate.ps1`, `verify_cobot_isolation_gate.ps1`, và `verify_studio_isolation_gate.ps1 -KukaRepoRoot <kuka-wt> -CobotRepoRoot <cobot-wt>`.
5. **`./scripts/gate_local.sh --strict`:** `LOCAL_GATE: PASS` (`9/9` checksums, `4/4 + 42/42 + 8/8`).
6. **Dual Independent Read-Only Review (`R2`):** gọi mới song song `brand-spec-reviewer` & `brand-code-reviewer` (`2/2 VERDICT: READY`), đóng mọi `BLOCKER`/`MAJOR`, re-verify sau lần sửa cuối, local commit trên 3 nhánh `debt/hmi-sdk-011-consumer`, cập nhật checkpoint/`CURRENT_STATE.md`/`DEBT.md`, và **dừng trước khi merge `main`**.

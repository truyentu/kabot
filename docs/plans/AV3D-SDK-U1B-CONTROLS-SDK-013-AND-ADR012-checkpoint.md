# Checkpoint — AV3D-SDK-U1B: Avalonia Scene3D Controls, HMI SDK v0.1.3 (5 Packages) & ADR-012

- **Task ID:** `AV3D-SDK-U1B-CONTROLS-SDK-013-AND-ADR012`
- **Risk Tier:** `R2`
- **Date:** `2026-12-11`
- **Approved Decisions:** `D1=A` (dọn đích danh 5 thư mục scratch C++ build đã thay thế trên `E:`), `D2=A` (tự ẩn floating 3D labels trong `Scene3DViewportOverlayControl` khi `RenderingSuspended == true`), `D3=A` (local commit + merge `--no-ff` vào `repo-hmi main` + xuất 5 `.0.1.3.nupkg` chính thức tại `debug_output/AV3D-SDK/nupkg_013_main/`; giữ `repo-docs` uncommitted tương tự `ADR-011`; `0` push remote)
- **Status:** **COMPLETED & CONSOLIDATED ON `repo-hmi main @ 36bbf3a8`** (`PENDING_LINUX_HW`, `hardware_validated=false`, `live_arc_execution_authorized=false`)

## 1. Git Commits & Scope Metrics
- **Feature branch / worktree:** `feat/av3d-sdk-u1b-controls-sdk-013` @ `debug_output/AV3D-SDK/hmi-u1b-wt`
  - **Feature commit:** `8e2bd6a74ba51de9c8d920c6c1fdbb3ddbffdfde` (`8e2bd6a7`, parent `3a75eae6`)
- **Consolidated root branch:** `repo-hmi main`
  - **Merge `--no-ff` commit:** `36bbf3a8039641708e82ff06a645bf7d27bb5765` (`36bbf3a8`, parents `3a75eae6` + `8e2bd6a7`, `0` xung đột, `dirty = 0`)
- **Diff & Line Ceilings:**
  - `10` files changed in `repo-hmi` (`+963/-30`), `STAGED_PROD_DIFF = 722 L <= 800 L`, `git diff --cached --check` = clean (`0`).
  - Product files (`5`):
    - `src/RobotHmi.Scene3D.Avalonia/AvaloniaScene3DViewportControl.cs`: `382 L <= 400 L` (`+382/-0`)
    - `src/RobotHmi.Scene3D.Avalonia/Scene3DViewportOverlayControl.cs`: `221 L <= 400 L` (`+221/-0`)
    - `src/RobotHmi.Scene3D.Avalonia/Scene3DCameraRig.cs`: `173 L` (`+14/-7 = 21 L`)
    - `Directory.Build.props`: `+2/-2 = 4 L` (`0.1.2 -> 0.1.3`)
    - `scripts/pack_hmi_sdk.ps1`: `+75/-19 = 94 L` (5 packages `v0.1.3`, Gate 1 Consumer #3, Gate 2 per-package rules)
  - Test files (`5`):
    - `tests/RobotHmi.Scene3D.Avalonia.Tests/RobotHmi.Scene3D.Avalonia.Tests.csproj` (`+1/-0`: `Avalonia.Headless.XUnit 11.2.5`)
    - `tests/RobotHmi.Scene3D.Avalonia.Tests/TestAppBuilder.cs` (`+16 L`)
    - `tests/RobotHmi.Scene3D.Avalonia.Tests/Scene3DAvaloniaCoreTests.cs` (`+20 L`, đóng `AV3D-SDK-U1A-DEBT-01 #1`)
    - `tests/RobotHmi.Scene3D.Avalonia.Tests/Scene3DAvaloniaViewportAndOverlayTests.cs` (`+230 L`, `4` `[AvaloniaFact]`)
    - `tests/RobotHmi.SdkTests/RealRobotSdk012Tests.cs` (`+2/-2`: đồng bộ version `0.1.2 -> 0.1.3`)
  - Architecture & Governance Docs (ngoài `repo-hmi`, `repo-docs` giữ uncommitted đúng `D3=A`, `0` sửa `ADR-001..011`):
    - `repo-docs/decisions/ADR-012-avalonia-scene3d-sdk-package.md` (`Extends: ADR-007`)
    - `repo-docs/decisions/README.md` (cập nhật mục lục `ADR-012`)
    - `docs/architecture/01_HMI_SDK_AND_MULTI_REPO_BOUNDARY.md` (đồng bộ §2, §3, §4 cho 5 gói SDK)

## 2. Official HMI SDK `v0.1.3` Artifacts (`debug_output/AV3D-SDK/nupkg_013_main/`)
Xuất trực tiếp từ root `repo-hmi main @ 36bbf3a8039641708e82ff06a645bf7d27bb5765`, **5/5** `.nuspec` `<repository commit="36bbf3a8039641708e82ff06a645bf7d27bb5765">` (`match_main=True`), manifest tại `debug_output/AV3D-SDK/nupkg_013_main/SDK_FEED_SHA256.txt`:
- `RobotHmi.Abstractions.0.1.3.nupkg`: `bb970900f6c6c55cc579db2f686e2b6bf56df2de33b2a0bdeb25d7c348e0ac9f`
- `RobotHmi.MockServer.0.1.3.nupkg`: `350219560b32b7df1d1b72e780c6b60c5a3c15c77eff686a0c50f4b15c18a532`
- `RobotHmi.Protocol.0.1.3.nupkg`: `9935cb060e7bafe8b9177640c418a40cc53f40ba2db8fcac0db5ac14f9b5a3ee`
- `RobotHmi.Scene3D.Avalonia.0.1.3.nupkg`: `530138706f8334e62c61183b850c440521afa389934b0c1b0e9a14ffab97386c`
- `RobotHmi.Scene3D.Core.0.1.3.nupkg`: `1cd7c3d9fa52e2955ef0b4c827163816815361fddbea274f9fbb1aebe47ea9b9`

## 3. Verification Evidence (Fresh Post-Final-Edit & Post-Merge Root)
1. **TDD Red → Green (`Avalonia.Headless.XUnit`):** Red `Passed: 8, Failed: 4` (`NotImplementedException`) → Green `12/12 PASSED` (`647 ms` trên worktree, `12/12 PASSED` trên root `36bbf3a8`).
2. **Release Build (`RobotHmi.sln`, `9/9` projects, `-nr:false`):** **`0 Warning(s), 0 Error(s)`** (cả worktree lẫn root `36bbf3a8`).
3. **Live Daemon & C#/C++ FK Parity (`RobotHmi.SdkTests`):** **`[B23-SDK-TESTS] ALL PASSED`** (Live `ipc/1.1`, `6+1` fixtures `0.000E+000 mm`, `HMI-SDK-011 6/6`, `HMI-SDK-012 7/7`, chạy trên cả worktree lẫn root `36bbf3a8`).
4. **Autonomy E2E (`RobotHmi.Tests --b22-only`):** **`[B22_AUTONOMY_E2E_PASS]`**.
5. **Official 5-Package Outsource Isolation Gate (`pack_hmi_sdk.ps1 -OutputDir debug_output/AV3D-SDK/nupkg_013_main -Version 0.1.3 -RunIsolationGate`):**
   - `[GATE2_ZERO_PATH_SOURCE_LEAK] PASS` (5 `.nupkg`: 4 core `0`-Avalonia + 1 `Scene3D.Avalonia` exact `Avalonia 11.2.5`, `0` pdb/cs/path-leak/PInvoke/unsafe, exact DAG)
   - `[GATE2_NEGATIVE_ODD_UTF16_PROBE] PASS` (`odd-offset=1741`)
   - `[CONSUMER1_KUKA_SIM] PASS (F058_reaction_ms=2)` (offline 4-core)
   - `[CONSUMER2_COBOT_SIM] PASS (F058_reaction_ms=0)` (offline 4-core)
   - `[CONSUMER3_AVALONIA3D_SIM] PASS (5-pkg SDK v0.1.3 ViewCube+Suspend+F058 verified)` (5-pkg `packageSourceMapping`)
   - `[GATE1_ZERO_CORE_CHECKOUT] PASS` & `[GATE4_ANTI_FAKE_TELEMETRY_F058] PASS`
6. **Dual Independent Read-Only Review (`R2`):**
   - `brand-spec-reviewer` (`fd2afbc1`): **`0 BLOCKER / 0 MAJOR / 4 MINOR` — `VERDICT: READY`** (2 điểm doc `MINOR-2`/`MINOR-3` đã đồng bộ ngay trên `01_HMI_SDK_AND_MULTI_REPO_BOUNDARY.md` và header `ADR-012`).
   - `brand-code-reviewer` (`73188079`): **`0 BLOCKER / 0 MAJOR / 4 MINOR` — `VERDICT: READY`**.
7. **Strict Local Gate (`./scripts/gate_local.sh --strict`, `High`):** **`LOCAL_GATE: PASS`** (`Protected checksums: 9/9 PASS`, `repo-contracts: 4/4 [0.12 s]`, `repo-core-kernel: 43/43 [30.73 s]`, `repo-hardware: 8/8 [3.74 s]`). *(Ghi chú minh bạch: 3 lượt chạy đầu ngay sau đợt pack NuGet gặp nhiễu Windows Non-RT dưới tải nền CPU `~66%` trên 3 bài timing C++ khác nhau nguyên trạng; lượt chạy khi tải CPU hạ `37%` đạt `100% PASS` toàn bộ `4/4 + 43/43 + 8/8`.)*
8. **Workspace & Disk Hygiene:**
   - **`9/9` root code repos `dirty = 0`** (`repo-hmi @ 36bbf3a8`, 8 sibling repos giữ nguyên HEAD).
   - `D1=A` dọn đích danh 5 thư mục scratch build C++ (`app-u2a-build`, `build-app-u1`, `app-u2b-build`, `app-u2-build`, `app-u1-build`; `reloc_u1_consolidated` còn nguyên) → **`E: 4.69 GiB`**, `C: 17.13 GiB`.
   - `WORKSPACE_LEAKED_PROCS = 0`, `0` push remote.

## 4. Debt Closure & Handoff Notes
- **Closed:** `AV3D-SDK-U1A-DEBT-01` (`#1`, `#2`, `#3` đều đã đóng trên `repo-hmi main @ 36bbf3a8`).
- **Logged non-blocking:** `AV3D-SDK-U1B-DEBT-01` trong `DEBT.md` (gồm các `MINOR` phi-chặn và **lưu ý quan trọng cho `AV3D-SDK-U3` (`repo-hmi-cobot`)**: `AvaloniaScene3DViewportControl` siết F058 bằng `activeIds.Count > 0` nên xóa zone cả khi snapshot rỗng có `seq/ts/rev > 0`, cần lưu ý tương thích với test đóng băng `Cobot3dHudTcpFramesAndProfilesTests.cs:335-338` khi tích hợp `U3`).
- **Next Recommended Unit:** **`AV3D-SDK-U2` (`repo-hmi-studio`, `R2`)** — nâng `repo-hmi-studio` lên 5 gói HMI SDK `v0.1.3` từ `debug_output/AV3D-SDK/nupkg_013_main/`, thay thế toàn bộ mã 3D lặp trong `Viewport3D/` bằng `RobotHmi.Scene3D.Avalonia` dùng chung, vá lỗi Dark Theme chữ đen nền xanh đậm trên `App.cs`, và đóng `REAL-ROBOT-U3-DEBT-01`.

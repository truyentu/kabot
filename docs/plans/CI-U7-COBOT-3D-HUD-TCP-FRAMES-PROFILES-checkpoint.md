# Checkpoint `CI-U7-COBOT-3D-HUD-TCP-FRAMES-PROFILES` (`R2` — Approved Golden Screen)

- **Ngày cập nhật:** 2026-12-05
- **Task ID:** `CI-U7-COBOT-3D-HUD-TCP-FRAMES-PROFILES` (`INSPIRE-COBOT-HMI-V1`, Unit 7/10, Risk Tier: **`R2`**)
- **Trạng thái:** `APPROVED_GOLDEN_SCREEN` *(chủ dự án đã phê duyệt Golden Screen `live_ci_u7_01..05.png` cho `CI-U7 @ 3abc332be768192d0e24fd7678275d566e0fff2f`; chưa merge `main`, chưa push remote, giữ `PENDING_LINUX_HW`)*
- **Worktree đích:** `E:\DEV_CONTEXT_PROJECTs\generic_robot_control\debug_output\INSPIRE-COBOT-HMI-V1\ci-u7-3d-hud-tcp-frames-profiles-wt`
- **Nhánh / Commit / Parent:**
  - Nhánh: `inspire/ci-u7-3d-hud-tcp-frames-profiles`
  - Commit SHA: **`3abc332be768192d0e24fd7678275d566e0fff2f`** (`3abc332`)
  - Parent SHA: `44ad5cabd5d8cdbb5e16a0ae7d0765f5affbae28` (`CI-U6` đã duyệt R3 Simulation & Golden Screen)
  - `git status --short`: sạch (`WT_DIRTY = 0`)

## 1. Phạm vi tệp & Số liệu Diff (`STAGED_PROD_DIFF_SRC = 799 <= 800`, `gt240 = 0`, thuần CRLF)

| File (`repo-hmi-cobot`) | Trạng thái | Lines | Size (KB CRLF) | Max Line | `gt240` | Diff (`+ / -`) |
|---|---|---:|---:|---:|---:|---:|
| `src/RobotHmi.Cobot.App/Viewport3D/AvaloniaOpenGlViewportAdapter.cs` *(logic `<= 350 L / 22.0 KB`)* | Modified | 331 | 21.98 | 238 | 0 | `161` |
| `src/RobotHmi.Cobot.App/Viewport3D/Viewport3DHudOverlay.cs` *(new view `<= 300 L / 18.0 KB`)* | Added | 142 | 17.30 | 228 | 0 | `+142` |
| `src/RobotHmi.Cobot.App/Apps/EndEffectorsTcpPayloadView.cs` *(new view `<= 300 L / 18.0 KB`)* | Added | 148 | 17.97 | 235 | 0 | `+148` |
| `src/RobotHmi.Cobot.App/Apps/FramesCalibrationView.cs` *(new view `<= 300 L / 18.0 KB`)* | Added | 148 | 17.92 | 233 | 0 | `+148` |
| `src/RobotHmi.Cobot.App/Apps/MotionProfilesView.cs` *(new view `<= 300 L / 18.0 KB`)* | Added | 148 | 17.96 | 217 | 0 | `+148` |
| `src/RobotHmi.Cobot.App/Shell/OmniCoreMainWindow.cs` *(view `<= 300 L / 18.0 KB`)* | Modified | 242 | 17.99 | 212 | 0 | `52` |
| `tests/RobotHmi.Cobot.Tests/Cobot3dHudTcpFramesAndProfilesTests.cs` | Added | 1072 | — | — | — | Test file mới (`+10` tests) |
| `tests/RobotHmi.Cobot.Tests/CobotMoveJogDeadmanAndNdofR3Tests.cs` *(ngoại lệ chủ dự án duyệt)* | Modified | 2459 | — | — | — | `+3 / -3` (`L2338–2341`, đóng `CI-U6-DEBT-02`) |

- **Tổng `STAGED_PROD_DIFF_SRC`:** `213 (mod) + 586 (new) = 799 <= 800` (`git diff --cached --check` sạch).
- **Đóng nợ kỹ thuật đúng phạm vi:**
  - Nối lớp Ghost 3D chuyên biệt `_ghost` (màu nâu cam `(0.85f, 0.45f, 0.15f)`) trên `AvaloniaOpenGlViewportAdapter` từ `MixedNdofJointsControl.GhostPreviewChanged` (đóng phần ghost 3D của `CI-U6-DEBT-01`).
  - Bảo toàn `OmniCoreMainWindow.cs` `242 <= 300 L` & `17.99 <= 18.00 KB` CRLF (`CI-U3-DEBT-01`).
  - Đóng `CI-U6-DEBT-02` theo ngoại lệ chủ dự án cấp (`CobotMoveJogDeadmanAndNdofR3Tests.cs:2338-2341`, đổi `RewriteReply -> BeforeSend` để tránh làm bẩn `InMemoryMockTransport._runnerState = "JOGGING"` qua nhịp pump `40 ms`, giữ nguyên 100% assertion).
- **Scope OUT bảo toàn 100%:** `0` sửa `ApplicationLauncherView.cs`, `Move/*`, `PolyScope/*`, `Bridge/*`, `DesignSystem/*`, `TechPacks/*`, các file `Shell/*` khác, `10` file test đóng băng còn lại, `9` file niêm phong governance, `7` file `BASELINE.json`, `0` stub `GAP-14`/`GAP-16`, và `9/9` sibling code repos (`dirty = 0`, `repo-hmi-cobot main @ f1d363b7`).

## 2. Bằng chứng Kiểm chứng 100% PASS trên đúng bộ mã đã commit (`3abc332b`)

1. **Modularity (`audit_modularity.py`):** **`PASS`** (`scanned_production_files: 6`, `fail: 0, warn: 0, legacy_debt: 0`; 5/5 view `<= 17.99 KB` CRLF, 1/1 logic `21.98 <= 22.00 KB` CRLF, `gt240 = 0`).
2. **3-Target Release Build (`TreatWarningsAsErrors=true`):** `net8.0`, `win-x64`, `linux-x64` đều **`0 Warning(s) / 0 Error(s)`**.
3. **Unit / Golden / Fuzz / Regression Tests (`G-POS-05/08`, `G-NEG-01/06`, `10,500` Fuzz):**
   - `dotnet test tests/RobotHmi.Cobot.Tests/RobotHmi.Cobot.Tests.csproj -c Release --no-build --filter "Category!=Live3ProcessE2E" -- xUnit.ParallelizeTestCollections=false`: **`119 / 119 PASS` (`19 s`)** (`109` test nền + `10` test `CI-U7` gồm `5-DOF PPPRR 0x0007`, `G-POS-08` gộp, `workspace-zones/0.1` fuzz, `B23-DEBT-01` kẹp `HalfExtentsMm <= 20000`, `SafetyBannerGuard.Evaluate` thật cho recovery `PAYLOAD_GATE_BLOCKED`, `Scene3DFrameBuilder.BuildDiffSnapshot(0,0)` + `ShellHost.NotifyDisconnect/NotifyStaleTelemetry` xóa sạch OBB, `GET_CALIBRATION_STATE.frames`, `GET_TOOL_LIST.revision`, `GET_EXTERNAL_AXES`, `LiveRotExt()` 9-DOF, `ProgramId` reset, và off-UI `CloseActiveKeypad`).
4. **Cobot Outsource Isolation Gate (`scripts/verify_cobot_isolation_gate.ps1`, `$env:TEMP = E:\iso_tmp`):** **`ALL 4 COBOT OUTSOURCE ISOLATION GATES PASSED`** (`4/4 .nupkg` SHA-256, Gate 1 `119/119 PASS` + `win-x64`/`linux-x64` `0W/0E` + `--headless-smoke` exit `0`, Gate 2 `0` PDB/path/source/P-Invoke/unsafe/WPF/NetMQ/MockServer leak, Gate 3 `COBOT_ISOLATED_PASS`, Gate 4 `40/40 PASS`).
5. **Workspace Strict Gate (`./scripts/gate_local.sh --strict` qua Git Bash, MSVC Release):** **`LOCAL_GATE: PASS`** (`Protected checksums: 9/9 PASS`, `0` token cấm RT/safety, `CTEST repo-contracts: 2/2 PASS`, `CTEST repo-core-kernel: 35/35 PASS` [`23.72 s`], `CTEST repo-hardware: 4/4 PASS`).
6. **Live Desktop Visual QA (`debug_output/INSPIRE-COBOT-HMI-V1/live_qa_ci_u7/`):** Đã chụp mới và kiểm trực quan `7/7` PNG trên đúng binary Round-2 (`REMAINING_PROCS = 0`, 0 tràn đè/cắt mép `1280×800` & `1920×1080`):
   - `live_ci_u7_01_exe_offline_3d_stale_f058_1280x800.png` (binary `win-x64\RobotHmi.Cobot.exe` offline F058)
   - `live_ci_u7_01b_3d_stale_overlay_f058_1280x800.png` (`3D STALE / DISCONNECTED` veil + `"—"` fail-closed)
   - `live_ci_u7_02_3d_hud_9dof_ghost_presets_1920x1080.png` (`M4-01/02/03` 9-DOF mixed `deg`/`mm`, amber Ghost preview, red OBBs + Violation banner, 8 camera + 4 layer chips)
   - `live_ci_u7_03_end_effectors_tcp_payload_1280x800.png` (`M4-04` 3-col Tools/TCP/Flange + 4-Pt/ABC Wizards)
   - `live_ci_u7_03b_end_effectors_payload_derated_1280x800.png` (`M4-05` amber `DERATED 6.2kg Vx0.65 Ax0.70 VER`, 0 stub `GAP-14`)
   - `live_ci_u7_04_frames_calib_wizard_move_sidebar_1280x800.png` (`M4-06` Frames 4-Pt wizard locked + `SO(3) 4x4: OK` + auto-opened Move sidebar)
   - `live_ci_u7_05_motion_profiles_affected_nodes_1280x800.png` (`M4-07` Motion Profiles + `>250 mm/s` warning + `Apply (2)` affected nodes)
7. **Dual Independent Read-Only Review (`R2` Vòng 2 trên đúng tập byte product của `3abc332b`):**
   - `brand-spec-reviewer` (`99105943-acfe-4c1d-8194-a8ae50174bf0`): **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR / 5 MINOR` phi-chặn -> `CI-U7-DEBT-01`).
   - `brand-code-reviewer` (`2027cecc-2d8e-45c0-850a-031d7529290d`): **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR / 3 MINOR` phi-chặn -> `CI-U7-DEBT-01`).
8. **Baseline & Sibling Integrity:** `BASELINE.json` **`7/7` SHA-256 PASS** (`c3a4970bf659f5c6b3a8ccef3ba2528af8103f8fb6db6b3918db084f6d4f91a2`), `9/9` sibling code repos `dirty = 0` (`repo-hmi-cobot main @ f1d363b7`).

## 3. Cổng chờ & Giới hạn

- **Trạng thái duyệt:** Chủ dự án đã phê duyệt **Golden Screen (`CI-U7`, 7 ảnh `live_ci_u7_01..05.png`)** cho `CI-U7 @ 3abc332b`; chuyển sang trình duyệt Scope Fence cho **`CI-U8` (`R2`: `M6-01..M6-04` — Communication & 64-ch Digital I/O Bank Grid, `SPS.SUB` Submit & `AUT_EXT` Cell Control)**.
- **Giới hạn bảo lưu:** `PENDING_LINUX_HW` (chưa có benchmark Linux `PREEMPT_RT` 2-process `>= 60 s` và coverage `gcovr`/GCC thật); chưa merge `main`, chưa push remote, chưa chạy phần cứng thật.
- **Lưu ý vận hành host:** Ổ `C:` hiện còn `~0.02 GB` trống do các thư mục tạm `C:\Users\brand\AppData\Local\Temp\cobot_iso_gate_*` tích lũy qua các unit; agent không tự xóa file theo chính sách an toàn — chủ dự án có thể tự dọn khi thuận tiện.

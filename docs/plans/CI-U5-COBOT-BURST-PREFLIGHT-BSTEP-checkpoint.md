# Checkpoint `CI-U5-COBOT-BURST-PREFLIGHT-BSTEP` (`R3` — APPROVED: Human Safety Review `R3 Simulation` & Golden Screen)

- **Ngày cập nhật:** 2026-12-05
- **Task ID:** `CI-U5-COBOT-BURST-PREFLIGHT-BSTEP` (`INSPIRE-COBOT-HMI-V1`, Unit 5/10, Risk Tier: **`R3`**)
- **Trạng thái:** `APPROVED_R3_SIMULATION_AND_GOLDEN_SCREEN` *(Chủ dự án đã phê duyệt Human Safety Review `R3 Simulation` + Golden Screen `live_ci_u5_01..05.png` trên `4d429d1d6c98a317313f8bf79c6e4b7c069b9b39`; chưa merge `main`, chưa push remote, giữ `PENDING_LINUX_HW`)*
- **Worktree đích:** `E:\DEV_CONTEXT_PROJECTs\generic_robot_control\debug_output\INSPIRE-COBOT-HMI-V1\ci-u5-burst-preflight-bstep-wt`
- **Nhánh / Commit / Parent:**
  - Nhánh: `inspire/ci-u5-burst-preflight-bstep`
  - Commit SHA: **`4d429d1d6c98a317313f8bf79c6e4b7c069b9b39`**
  - Parent SHA: `497092242cbcc7dbf1f476b2ecb655d32e983247` (`CI-U4` đã duyệt Golden Screen)
  - `git status --short`: sạch (`0` thay đổi dư)

## 1. Phạm vi tệp & Số liệu Diff (`STAGED_EXACT_PROD_DIFF_SRC = 762 <= 800`, `gt240 = 0`)

| File (`repo-hmi-cobot`) | Trạng thái | Lines | Size (KB) | Max Line | `gt240` | Diff (`+ / -`) |
|---|---|---:|---:|---:|---:|---:|
| `src/RobotHmi.Cobot.App/PolyScope/SkillFlowTreeModel.cs` *(allowlisted, `<= 500 L`)* | Modified | 449 | 27.10 | 236 | 0 | `+40 / -6` (`46`) |
| `src/RobotHmi.Cobot.App/PolyScope/PreflightDiagnosticsPanel.cs` *(new, user-approved)* | Added | 235 | 19.42 | 205 | 0 | `+235` |
| `src/RobotHmi.Cobot.App/PolyScope/BurstExecutionAndBstepBar.cs` *(new)* | Added | 259 | 20.99 | 210 | 0 | `+259` |
| `src/RobotHmi.Cobot.App/PolyScope/SkillFlowEditorEngine.cs` | Modified | 180 | 20.28 | 240 | 0 | `+32 / -3` (`35`) |
| `src/RobotHmi.Cobot.App/PolyScope/CommandsToolboxModal.cs` | Modified | 199 | 21.61 | 237 | 0 | `+55 / -5` (`60`) |
| `src/RobotHmi.Cobot.App/PolyScope/SkillFlowInspectorView.cs` *(view `<= 18.0 KB`)* | Modified | 157 | 17.93 | 225 | 0 | `+30 / -26` (`56`) |
| `src/RobotHmi.Cobot.App/PolyScope/PolyScopeWorkspacePanel.cs` | Modified | 263 | 21.83 | 236 | 0 | `+56 / -15` (`71`) |
| `tests/RobotHmi.Cobot.Tests/CobotBurstPreflightAndBstepR3Tests.cs` | Added | 996 | — | — | — | Test file mới |

- **Tổng `STAGED_EXACT_PROD_DIFF_SRC`:** `268 (mod) + 494 (new) = 762 <= 800` (`git diff --cached --check` sạch).
- **Scope OUT bảo toàn 100%:** `0` sửa `OmniCoreMainWindow.cs`, `CobotDaemonClient.cs`, `PolyScopeXFooterBar.cs`, `ApplicationLauncherView.cs`, `SystemManagerModal.cs`, `AvaloniaOpenGlViewportAdapter.cs`, `9` file test đóng băng, `9` file niêm phong governance, `7` file `BASELINE.json`, và `9/9` sibling code repos (`dirty = 0`, `repo-hmi-cobot main @ f1d363b7`).

## 2. Bằng chứng Kiểm chứng 100% PASS trên đúng bộ mã đã commit (`4d429d1d`)

1. **Modularity (`audit_modularity.py`):** **`PASS`** (`scanned_production_files: 6`, `fail: 0, warn: 0, legacy_debt: 0`); `SkillFlowTreeModel.cs = 449 L <= 500 L` (`0` reverse deps); `gt240 = 0` trên `7/7` file product.
2. **3-Target Release Build (`TreatWarningsAsErrors=true`):** `net8.0`, `win-x64`, `linux-x64` đều **`0 Warning(s) / 0 Error(s)`**.
3. **Unit / Property / Fuzz / Timing (`R3` 4 nhóm & Golden `G-POS-02/03/04/07`, `G-NEG-01/02/07/09/11`):**
   - `dotnet test RobotHmi.Cobot.sln -c Release --no-build --filter "Category!=Live3ProcessE2E"` trực tiếp trên worktree: **`79 / 79 PASS` (`10 s`)** (72 test cũ + 7 test `CI-U5` mới: 64-state truth table Property, `12,000`-sample Fuzz, Real-TCP `ZmtpMockServer` `< 50 ms` đủ 6 trigger `#BSTEP` & `<= 250 ms` `SuddenDisconnect`, regression suite `SOURCE_SHA_MISMATCH`, cross-session `SessionEpoch` reconnect, merged `eff` banner, delayed `PollTrcBg` `_tg`, `code:0:message`, và đóng `CI-U4-DEBT-01` #4).
4. **Cobot Outsource Isolation Gate (`scripts/verify_cobot_isolation_gate.ps1`):** **`ALL 4 COBOT OUTSOURCE ISOLATION GATES PASSED`** (`4/4 .nupkg` SHA-256, Gate 1 `79/79 PASS` + `win-x64`/`linux-x64` + smoke, Gate 2 `0` path/source/P-Invoke/unsafe/WPF/NetMQ/MockServer leak, Gate 3 `COBOT_ISOLATED_PASS`, Gate 4 `40/40 PASS`).
5. **Workspace Strict Gate (`./scripts/gate_local.sh --strict` qua Git Bash, MSVC Release):** **`LOCAL_GATE: PASS`** (`Protected checksums: 9/9 PASS`, `0` token cấm RT/safety, `CTEST repo-contracts: 2/2 PASS`, `CTEST repo-core-kernel: 35/35 PASS` [`71.91 s`], `CTEST repo-hardware: 4/4 PASS`).
6. **Live Desktop Visual QA (`debug_output/INSPIRE-COBOT-HMI-V1/live_qa_ci_u5/`):** Đã chụp và kiểm tra trực quan `5/5` PNG (`REMAINING_PROCS = 0`, đã nhả desktop control):
   - `live_ci_u5_01_exe_offline_failclosed_1280x800.png` (binary `win-x64\RobotHmi.Cobot.exe` offline fail-closed)
   - `live_ci_u5_02_compile_bco_ok_block_select_1280x800.png` (`M3-09` Compile & BCO OK + inline `Block Select` confirm + 4 nút `#BSTEP` gọn 1 hàng, 0 tràn đè)
   - `live_ci_u5_03_preflight_p4_diag_movecirc_inspector_1920x1080.png` (`P1..P6` P4 Collision diagnostics + `MoveCirc` Inspector `Aux TCP`)
   - `live_ci_u5_04_bstep_active_seam_overlap_1280x800.png` (`M3-10` active `#BSTEP` + `PausedInSeam` 2-step Seam-Overlap Restart, 0 tràn đè)
   - `live_ci_u5_05_toolbox_move_circ_slin_ptpspline_1280x800.png` (`CommandsToolboxModal` nhóm `Move`: `MoveC (Circ)`, `SLIN`, `PTP Spline`)
7. **Dual Independent Read-Only Review (`R3` Vòng 2 trên đúng tập byte của `4d429d1d`):**
   - `brand-spec-reviewer` (`1a7cfb8e-ee55-4525-817f-0423ee40af8f`): **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR / 1 MINOR` phi-chặn -> `CI-U5-DEBT-01`).
   - `brand-code-reviewer` (`c705b8a3-f6e6-4753-959d-71ad1ce77678`): **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR / 4 MINOR` phi-chặn -> `CI-U5-DEBT-01`).
8. **Baseline & Sibling Integrity:** `BASELINE.json` **`7/7` SHA-256 PASS** (`c3a4970bf659`), `9/9` sibling code repos `dirty = 0` (`repo-hmi-cobot main @ f1d363b7`).

## 3. Cổng chờ & Giới hạn

- **Trạng thái duyệt:** **ĐÃ ĐƯỢC CHỦ DỰ ÁN PHÊ DUYỆT Human Safety Review (`R3 Simulation`) + Golden Screen (`live_ci_u5_01..05.png`)** — đạt `26/54` IDs Cobot HMI; mở cổng lập & trình duyệt Scope Fence cho **`CI-U6` (`R3`: `M5-01..M5-06` Move/Jog Sidebar, Touch Deadman 3-Position Hold Bar, Cartesian Translate + `GAP-16`, Dynamic `3..11` DOF Mixed Joint Jog, TCP Delta, Positioner RTCP Jog & Waypoint Quick Capture)**.
- **Giới hạn bảo lưu:** `PENDING_LINUX_HW` (chưa có benchmark Linux `PREEMPT_RT` 2-process `>= 60 s` và coverage `gcovr`/GCC thật); chưa merge `main`, chưa push remote, chưa chạy phần cứng thật.

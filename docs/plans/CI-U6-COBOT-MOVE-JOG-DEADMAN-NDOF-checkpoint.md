# Checkpoint `CI-U6-COBOT-MOVE-JOG-DEADMAN-NDOF` (`R3` — Approved Human R3 Simulation Safety Review & Golden Screen)

- **Ngày cập nhật:** 2026-12-05
- **Task ID:** `CI-U6-COBOT-MOVE-JOG-DEADMAN-NDOF` (`INSPIRE-COBOT-HMI-V1`, Unit 6/10, Risk Tier: **`R3`**)
- **Trạng thái:** `APPROVED_R3_SIMULATION_AND_GOLDEN_SCREEN` *(chủ dự án đã phê duyệt Human Safety Review `R3 Simulation` & Golden Screen `live_ci_u6_01..05.png`; chưa merge `main`, chưa push remote, giữ `PENDING_LINUX_HW`)*
- **Worktree đích:** `E:\DEV_CONTEXT_PROJECTs\generic_robot_control\debug_output\INSPIRE-COBOT-HMI-V1\ci-u6-move-jog-deadman-ndof-wt`
- **Nhánh / Commit / Parent:**
  - Nhánh: `inspire/ci-u6-move-jog-deadman-ndof`
  - Commit SHA: **`44ad5cabd5d8cdbb5e16a0ae7d0765f5affbae28`**
  - Parent SHA: `4d429d1d6c98a317313f8bf79c6e4b7c069b9b39` (`CI-U5` đã duyệt R3 Simulation & Golden Screen)
  - `git status --short`: sạch (`0` thay đổi dư)

## 1. Phạm vi tệp & Số liệu Diff (`STAGED_EXACT_PROD_DIFF_SRC = 798 <= 800`, `gt240 = 0`, thuần CRLF)

| File (`repo-hmi-cobot`) | Trạng thái | Lines | Size (KB CRLF) | Max Line | `gt240` | Diff (`+ / -`) |
|---|---|---:|---:|---:|---:|---:|
| `src/RobotHmi.Cobot.App/Move/MoveSidebarView.cs` *(new, `<= 18.0 KB`)* | Added | 160 | 17.97 | 223 | 0 | `+160` |
| `src/RobotHmi.Cobot.App/Move/CartesianJogControl.cs` *(new, `<= 18.0 KB`)* | Added | 164 | 17.94 | 227 | 0 | `+164` |
| `src/RobotHmi.Cobot.App/Move/MixedNdofJointsControl.cs` *(new, `<= 18.0 KB`)* | Added | 162 | 17.95 | 238 | 0 | `+162` |
| `src/RobotHmi.Cobot.App/Move/PositionerRtcpJogControl.cs` *(new, `<= 18.0 KB`)* | Added | 159 | 17.90 | 235 | 0 | `+159` |
| `src/RobotHmi.Cobot.App/Bridge/CobotDaemonClient.cs` *(legacy allowlisted)* | Modified | 1334 | 71.62 | 238 | 0 | `+65 / -32` (`97`) |
| `src/RobotHmi.Cobot.App/Shell/OmniCoreMainWindow.cs` *(view `<= 18.0 KB`)* | Modified | 248 | 17.96 | 235 | 0 | `+26 / -30` (`56`) |
| `tests/RobotHmi.Cobot.Tests/CobotMoveJogDeadmanAndNdofR3Tests.cs` | Added | 2459 | — | — | — | Test file mới |

- **Tổng `STAGED_EXACT_PROD_DIFF_SRC`:** `153 (mod) + 645 (new) = 798 <= 800` (`git diff --cached --check` sạch).
- **Đóng nợ kỹ thuật đúng phạm vi:** Đóng placeholder `Move` của `CI-U1-DEBT-01`; đóng mục (1) & (2) của `CI-U2-DEBT-01` (`Dispose()` gửi `STOP_HOMING` & `JOG_STOP`; `SendStopHomingBestEffortIoLocked()` hạ `_homingActive = false` khi `IsOk == true`); giữ `OmniCoreMainWindow.cs` `248 <= 300 L` & `17.96 <= 18.00 KB` (`CI-U3-DEBT-01`).
- **Scope OUT bảo toàn 100%:** `0` sửa `PolyScope/*`, `Bridge/CobotAxisProjection.cs`, `Viewport3D/*`, các file `Shell/*` khác, `Apps/*`, `DesignSystem/*`, `TechPacks/*`, `10` file test đóng băng (`79` test cũ), `9` file niêm phong governance, `7` file `BASELINE.json`, và `9/9` sibling code repos (`dirty = 0`, `repo-hmi-cobot main @ f1d363b7`).

## 2. Bằng chứng Kiểm chứng 100% PASS trên đúng bộ mã đã commit (`44ad5cab`)

1. **Modularity (`audit_modularity.py`):** **`PASS`** (`scanned_production_files: 5`, `fail: 0, warn: 0, legacy_debt: 0`; 5/5 file non-legacy `<= 17.97 KB` CRLF, `avg <= 113.2 <= 120`, `gt240 = 0`).
2. **3-Target Release Build (`TreatWarningsAsErrors=true`):** `net8.0`, `win-x64`, `linux-x64` đều **`0 Warning(s) / 0 Error(s)`**.
3. **Unit / Property / Fuzz / Timing (`R3` 4 nhóm & Golden `G-POS-05/06`, `G-NEG-01/02/05/06/11`):**
   - `dotnet test RobotHmi.Cobot.sln -c Release --no-build --filter "Category!=Live3ProcessE2E"`: **`109 / 109 PASS` (`15 s`)** (`79` test cũ bất biến + `30` test case `CI-U6` `R3`: Unit, Property, `10,500`-iteration Fuzz, Real-TCP `ZmtpMockServer` Timing `< 50 ms` đủ trigger Deadman/Focus/Capture/Panic/Sidebar-close & `<= 250 ms` F058, ánh xạ `RT_V_*` `1..14` khớp `abi_rt_v1.h`, và bộ regression Vòng 2/3 gồm `15/15` stress test AB-BA deadlock tất định `_eventLock -> _holdSync` trên `OmniCoreMainWindow` thật & `WrapPanel` bounds `1280×800`/`1024×680`).
4. **Cobot Outsource Isolation Gate (`scripts/verify_cobot_isolation_gate.ps1`):** **`ALL 4 COBOT OUTSOURCE ISOLATION GATES PASSED`** (`4/4 .nupkg` SHA-256, Gate 1 `109/109 PASS` + `win-x64`/`linux-x64` + smoke, Gate 2 `0` path/source/P-Invoke/unsafe/WPF/NetMQ/MockServer leak, Gate 3 `COBOT_ISOLATED_PASS`, Gate 4 `40/40 PASS`).
5. **Workspace Strict Gate (`./scripts/gate_local.sh --strict` qua Git Bash, MSVC Release):** **`LOCAL_GATE: PASS`** (`Protected checksums: 9/9 PASS`, `0` token cấm RT/safety, `CTEST repo-contracts: 2/2 PASS`, `CTEST repo-core-kernel: 35/35 PASS` [`15.78 s`], `CTEST repo-hardware: 4/4 PASS`).
6. **Live Desktop Visual QA (`debug_output/INSPIRE-COBOT-HMI-V1/live_qa_ci_u6/`):** Đã chụp và kiểm tra trực quan `5/5` PNG trên đúng bộ mã cuối (`REMAINING_PROCS = 0`, 0 tràn đè/cắt mép):
   - `live_ci_u6_01_exe_offline_move_failclosed_1280x800.png` (binary `win-x64\RobotHmi.Cobot.exe` offline fail-closed)
   - `live_ci_u6_02_move_cartesian_arrows_deadman_1280x800.png` (`M5-01`/`M5-02` Move Arrows + Teach 2 hàng gọn + `68 px` green Deadman + `PANIC` + `GAP-16` banner)
   - `live_ci_u6_03_joints_9dof_mixed_ghost_fk_1920x1080.png` (`M5-03` 9-DOF `ADR-009` + `All/Arm/External` + `[SCHEMATIC] Ghost FK (0 motion)` + limit bars)
   - `live_ci_u6_04_tcp_delta_overwrite_confirm_1280x800.png` (`M5-04`/`M5-06` TCP 6D readout + `dX/dY/dZ` + `Reset Delta` + `HOLD STEP MOVE` unclipped cùng Overwrite confirm banner)
   - `live_ci_u6_05_positioner_rtcp_verified_1280x800.png` (`M5-05` `Pos/RTCP` `VERIFIED (0.042 mm)` + `Locked-TCP RTCP` + `RTCP Err 0.018 mm / Max TCP 42.5 mm/s` + `E1_Track [LIN]` disabled & `E2_Tilt [ROT]` enabled)
7. **Dual Independent Read-Only Review (`R3` Vòng 3 trên đúng tập byte của `44ad5cab`):**
   - `brand-spec-reviewer` (`21d8f6c1-1e81-4002-ba68-b1706f08c45c`): **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR / 2 MINOR` phi-chặn -> `CI-U6-DEBT-01`).
   - `brand-code-reviewer` (`16a6e210-7f80-4b09-a7b1-a7071b9c0d62`): **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR / 5 MINOR` phi-chặn -> `CI-U6-DEBT-01`, xác nhận DAG 6 tầng phi chu trình `_eventLock -> _holdSync -> _deadmanLock -> _deadman._sync -> _ioLock -> _stateLock`).
8. **Baseline & Sibling Integrity:** `BASELINE.json` **`7/7` SHA-256 PASS** (`c3a4970bf659`), `9/9` sibling code repos `dirty = 0` (`repo-hmi-cobot main @ f1d363b7`).

## 3. Cổng chờ & Giới hạn

- **Trạng thái duyệt:** Chủ dự án đã phê duyệt **Human Safety Review (`R3 Simulation`) + Golden Screen (`live_ci_u6_01..05.png`)** cho `CI-U6 @ 44ad5cab`; chuyển sang trình duyệt Scope Fence cho **`CI-U7` (`R2`: `M4-01..M4-07` — 3D Viewport Ghost Preview & View Presets, 3D Live HUD & OBB/Seam/Envelope Overlays, End Effectors TCP/Payload/4-Pt/ABC Wizards, Frames/Base/Positioner Calibration Wizards & Motion Profiles)**.
- **Giới hạn bảo lưu:** `PENDING_LINUX_HW` (chưa có benchmark Linux `PREEMPT_RT` 2-process `>= 60 s` và coverage `gcovr`/GCC thật); chưa merge `main`, chưa push remote, chưa chạy phần cứng thật.

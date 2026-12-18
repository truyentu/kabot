# Checkpoint `CI-U8-COBOT-COMMUNICATION-IO-SUBMIT-AUTEXT` (`R2` — **APPROVED GOLDEN SCREEN**)

- **Ngày cập nhật:** 2026-12-06
- **Task ID:** `CI-U8-COBOT-COMMUNICATION-IO-SUBMIT-AUTEXT` (`INSPIRE-COBOT-HMI-V1`, Unit 8/10, Risk Tier: **`R2`**)
- **Trạng thái:** `APPROVED_GOLDEN_SCREEN` *(chủ dự án đã chính thức phê duyệt **Golden Screen** cho 6 ảnh `live_ci_u8_01..05.png` trên `d9f4153`; chưa merge `main`, chưa push remote, giữ nguyên `PENDING_LINUX_HW`)*
- **Worktree đích:** `E:\DEV_CONTEXT_PROJECTs\generic_robot_control\debug_output\INSPIRE-COBOT-HMI-V1\ci-u8-comm-io-submit-autext-wt`
- **Nhánh / Commit / Parent:**
  - Nhánh: `inspire/ci-u8-comm-io-submit-autext`
  - Commit SHA: **`d9f415339c10d56d28f8ced341166041b26678de`** (`d9f4153`)
  - Parent SHA: `3abc332be768192d0e24fd7678275d566e0fff2f` (`CI-U7` đã duyệt Golden Screen)
  - `git status --short`: sạch (`WT_DIRTY = 0`)

## 1. Phạm vi tệp & Số liệu Diff (`STAGED_PROD_DIFF_SRC = 777 <= 800`, `gt240 = 0`, thuần CRLF)

| File (`repo-hmi-cobot`) | Trạng thái | Lines | Size (KB) | Avg Line | `gt240` | Diff (`+ / -`) |
|---|---|---:|---:|---:|---:|---:|
| `src/RobotHmi.Cobot.App/Apps/DigitalIoBankGrid.cs` *(new view `<= 300 L / 18.0 KB`)* | Added | 184 | 12.03 | 73.4 | 0 | `+184` |
| `src/RobotHmi.Cobot.App/Apps/SubmitAndAutExtView.cs` *(new view `<= 300 L / 18.0 KB`)* | Added | 273 | 17.97 | 70.8 | 0 | `+273` |
| `src/RobotHmi.Cobot.App/Apps/CommunicationIoView.cs` *(new view `<= 300 L / 18.0 KB`)* | Added | 292 | 16.49 | 63.0 | 0 | `+292` |
| `src/RobotHmi.Cobot.App/Viewport3D/Viewport3DHudOverlay.cs` *(view `<= 300 L / 18.0 KB`)* | Modified | 160 | 17.76 | 111.5 | 0 | `28` (`+23/-5`) |
| `tests/RobotHmi.Cobot.Tests/CobotCommunicationIoSubmitAutExtTests.cs` | Added | 749 | — | — | — | Test file mới (`+7` tests) |

- **Tổng `STAGED_PROD_DIFF_SRC`:** `28 (mod) + 749 (new) = 777 <= 800` (`git diff --cached --check` sạch).
- **Bảo toàn biên kích thước `CI-U3-DEBT-01`:** `OmniCoreMainWindow.cs` **giữ nguyên `0` sửa đổi** (`242 L / 17.99 KB`), nối route `cobot/communication` qua `Viewport3DHudOverlay.cs` (`17.76 KB <= 18.00 KB`).
- **Scope OUT bảo toàn 100%:** `0` sửa `OmniCoreMainWindow.cs`, `ApplicationLauncherView.cs`, `CobotDaemonClient.cs`, `Move/*`, `PolyScope/*`, các view `Apps/*` khác, `DesignSystem/*`, `TechPacks/*`, `12` file test cũ (`119` test đóng băng), `9` file niêm phong governance, `7` file `BASELINE.json`, `0` stub `GAP-04`/`GAP-05`, và `9/9` sibling code repos (`dirty = 0`, `repo-hmi-cobot main @ f1d363b`).

## 2. Bằng chứng Kiểm chứng 100% PASS trên đúng bộ mã đã commit (`d9f4153`)

1. **Modularity (`audit_modularity.py`):** **`PASS`** (`fail: 0, warn: 0, gt240 = 0`, mọi file view `<= 300 L / 18.00 KB`, `EXACT_PROD_DIFF_SRC = 777 <= 800`).
2. **3-Target Release Build (`TreatWarningsAsErrors=true`):** `net8.0`, `win-x64`, `linux-x64` đều **`0 Warning(s) / 0 Error(s)`**.
3. **Unit / Golden / Fuzz / Regression Tests (`G-POS-09`, `G-NEG-09`, `M6-02` 0-write UI-tree + static audit, `M6-03` 4 wire states `DESELECTED/RUNNING/STOPPED/ERROR_STATE` + conflict recovery `SafetyBannerGuard.Evaluate`, `M6-04` pin 1025 `SHIPPING_1025_MOVE_ENABLE_BLOCKED` + `UP-11` keypad, `10,800` Fuzz 64-bit):**
   - `verify_cobot_isolation_gate.ps1` (`$env:TEMP = E:\iso_tmp`) hậu sửa lần cuối: **`ALL 4 COBOT OUTSOURCE ISOLATION GATES PASSED`** (`4/4 .nupkg` SHA-256, Gate 1 **`126 / 126` PASS** [`19 s`] + `win-x64`/`linux-x64` `0W/0E` + `--headless-smoke` exit `0`, Gate 2 `0` PDB/path/source/P-Invoke/unsafe/WPF/NetMQ/MockServer leak, Gate 3 `COBOT_ISOLATED_PASS`, Gate 4 **`40/40` PASS** [`5 s`]).
4. **Workspace Strict Gate (`./scripts/gate_local.sh --strict` qua Git Bash, MSVC Release) hậu sửa lần cuối:** **`LOCAL_GATE: PASS`** (`Protected checksums: 9/9 PASS`, `0` token cấm RT/safety, `CTEST repo-contracts: 2/2 PASS`, `CTEST repo-core-kernel: 35/35 PASS` [`15.34 s`], `CTEST repo-hardware: 4/4 PASS`).
5. **Live Desktop Visual QA (`debug_output/INSPIRE-COBOT-HMI-V1/live_qa_ci_u8/`):** Chụp mới và kiểm trực quan `6/6` PNG trên binary `win-x64` cuối (`REMAINING_PROCS = 0`, 0 tràn đè/cắt mép `1280×800` & `1920×1080`, `AUT_EXT` / `$MOVE_ENABLE` hiển thị literal `_` không bị `AccessText` nuốt, `$PRO_ACT LOW` trung tính):
   - `live_ci_u8_01_exe_offline_f058_1280x800.png` (binary `win-x64\RobotHmi.Cobot.exe` offline F058)
   - `live_ci_u8_01b_comm_offline_f058_1280x800.png` (`cobot/communication` offline F058 `UNKNOWN` / `"—"`)
   - `live_ci_u8_02_digital_io_safety_ro_1280x800.png` (`M6-02` RO Safety cards vàng + `M6-01` `DO[4]/DO[12] HI`, `DO[7]/DO[15]` badge khóa `SPS`)
   - `live_ci_u8_03_digital_io_full_grid_1920x1080.png` (Full HD `1920×1080` toàn bảng 64 DO + DI)
   - `live_ci_u8_04_submit_sps_conflict_1280x800.png` (`M6-03` banner đỏ `DO[4], DO[7]` khóa `Start`, mở recovery `Stop`/`Deselect`/`Clear Error`/`Apply SPS` trong `T1+IDLE`)
   - `live_ci_u8_05_aut_ext_plc_allowlist_1280x800.png` (`M6-04` 2-way handshake lamps, allowlist PGNO, `$MOVE_ENABLE`, `Apply AUT_EXT`)
6. **Dual Independent Read-Only Review (`R2` trên `ci-u8-comm-io-submit-autext-wt`):**
   - `brand-code-reviewer` (`c0cc7a2b`): **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR / 4 MINOR` — đã vá các `MINOR` UI/AccessText/IoState/64-bit fuzz/wire assert và re-verify toàn bộ).
   - `brand-spec-reviewer` (`629097c5`): **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR / 5 MINOR` — đã vá `SafetyBannerGuard.Evaluate`, conflict-pin lock trên `M6-01`, neutral `PRO_ACT`/`PGNO_REQ`, check `ActiveMainTab`, phần còn lại lưu tại `DEBT.md` `CI-U8-DEBT-01`).
7. **Baseline & Sibling Integrity:** `BASELINE.json` **`7/7` SHA-256 PASS** (`c3a4970bf659f5c6b3a8ccef3ba2528af8103f8fb6db6b3918db084f6d4f91a2`), `9/9` sibling code repos `dirty = 0` (`repo-hmi-cobot main @ f1d363b`).

## 3. Trạng thái phê duyệt & Bước kế tiếp

- **Trạng thái phê duyệt:** Chủ dự án đã phê duyệt **Golden Screen (`CI-U8`, 6 ảnh `live_ci_u8_01..05.png`)** cho `inspire/ci-u8-comm-io-submit-autext @ d9f415339c10d56d28f8ced341166041b26678de` (`43/54` IDs trọn vẹn trong `LIVE_DISCREPANCY_LEDGER_COBOT_HMI.md`).
- **Bước kế tiếp:** Trình duyệt Scope Fence cho **`CI-U9` (`R3`: `M7-01..M7-06` — Safety Overview, 16 Workspace/CAD Zones, Joint Limits, Structured Logbook `6×3`, Runtime Diagnostics & Support Bundle/DataPlane)** xuất phát từ `d9f41533`.
- **Giới hạn bảo lưu:** `PENDING_LINUX_HW` (chưa có benchmark Linux `PREEMPT_RT` và `gcovr`/GCC coverage thật); chưa merge `main`, chưa push remote, chưa chạy phần cứng thật.

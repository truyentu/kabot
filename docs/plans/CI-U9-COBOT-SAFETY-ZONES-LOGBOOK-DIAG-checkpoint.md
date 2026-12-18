# Checkpoint `CI-U9-COBOT-SAFETY-ZONES-LOGBOOK-DIAG` (`R3` — **APPROVED HUMAN SAFETY REVIEW & GOLDEN SCREEN**)

- **Ngày cập nhật:** 2026-12-06
- **Task ID:** `CI-U9-COBOT-SAFETY-ZONES-LOGBOOK-DIAG` (`INSPIRE-COBOT-HMI-V1`, Unit 9/10, Risk Tier: **`R3`**)
- **Trạng thái:** `APPROVED_R3_SIMULATION_AND_GOLDEN_SCREEN` *(chủ dự án đã chính thức phê duyệt **Human Safety Review `R3 Simulation`** và **Golden Screen** 6 ảnh `live_ci_u9_01..06.png` trên `1b59857a8026e4b91ad6b9e59365f6b2c8c76716`; chưa merge `main`, chưa push remote, giữ nguyên `PENDING_LINUX_HW`)*
- **Worktree đích:** `E:\DEV_CONTEXT_PROJECTs\generic_robot_control\debug_output\INSPIRE-COBOT-HMI-V1\ci-u9-safety-zones-logbook-diag-wt`
- **Nhánh / Commit / Parent:**
  - Nhánh: `inspire/ci-u9-safety-zones-logbook-diag`
  - Commit SHA: **`1b59857a8026e4b91ad6b9e59365f6b2c8c76716`** (`1b59857`)
  - Parent SHA: `d9f415339c10d56d28f8ced341166041b26678de` (`CI-U8` đã duyệt Golden Screen)
  - `git status --short`: sạch (`WT_DIRTY = 0`)

## 1. Phạm vi tệp & Số liệu Diff (`STAGED_PROD_DIFF_SRC = 648 <= 800`, `gt240 = 0`, thuần CRLF)

| File (`repo-hmi-cobot`) | Trạng thái | Lines | Size (KB) | Avg Line | `gt240` | Diff (`+ / -`) |
|---|---|---:|---:|---:|---:|---:|
| `src/RobotHmi.Cobot.App/Safety/SafetyLogbookHubView.cs` *(new view `<= 145 L / 14.00 KB`)* | Added | 131 | 13.92 | 107.9 | 0 | `+131` |
| `src/RobotHmi.Cobot.App/Safety/SafetyWorkspaceZonesView.cs` *(new view `<= 195 L / 18.00 KB`)* | Added | 158 | 17.96 | 114.9 | 0 | `+158` |
| `src/RobotHmi.Cobot.App/Safety/StructuredLogbookView.cs` *(new view `<= 180 L / 18.00 KB`)* | Added | 163 | 17.98 | 110.7 | 0 | `+163` |
| `src/RobotHmi.Cobot.App/Safety/RuntimeDiagAndSupportView.cs` *(new view `<= 180 L / 18.00 KB`)* | Added | 162 | 17.92 | 110.8 | 0 | `+162` |
| `src/RobotHmi.Cobot.App/Viewport3D/Viewport3DHudOverlay.cs` *(view `<= 165 L / 18.00 KB`)* | Modified | 158 | 17.85 | 110.4 | 0 | `22` (`+10/-12`) |
| `src/RobotHmi.Cobot.App/Shell/OmniCoreMainWindow.cs` *(view `<= 242 L / 17.99 KB`, net `-155 B`)* | Modified | 242 | 17.84 | 72.8 | 0 | `8` (`+4/-4`) |
| `src/RobotHmi.Cobot.App/Shell/PolyScopeXHeaderBar.cs` *(view `<= 194 L / 15.50 KB`)* | Modified | 188 | 14.81 | 83.2 | 0 | `4` (`+2/-2`) |
| `tests/RobotHmi.Cobot.Tests/CobotSafetyZonesLogbookDiagR3Tests.cs` | Added | 1,634 | — | — | — | Test file mới (`+11` tests `R3`) |

- **Tổng `STAGED_PROD_DIFF_SRC`:** `614 (new) + 34 (mod) = 648 <= 800` (`git diff --cached --check` sạch).
- **Đóng dứt điểm `CI-U1-DEBT-01` & tôn trọng `CI-U3-DEBT-01` + ngưỡng thư mục phẳng:** Thay thế hoàn toàn 2 placeholder cuối cùng trên Right Multitask Sidebar (`ST.Logbook` & `ST.Diagnostics`), đồng thời **giảm ròng `155 B`** cho `OmniCoreMainWindow.cs` (`242 L / 17.84 KB <= 18.00 KB`) và đặt 4 view mới trong lát cắt dọc `Safety/` (`4 <= 12`, giữ `Apps/` ở `9 <= 12`).
- **Scope OUT bảo toàn 100%:** `0` sửa `CobotDaemonClient.cs`, `ApplicationLauncherView.cs`, `RobotModelAndBackupView.cs`, `Move/*`, `PolyScope/*`, `Apps/*`, `TechPacks/*`, `DesignSystem/*`, `13` file test đóng băng (`126` tests), `9` file niêm phong governance, `7` file `BASELINE.json`, `0` token `OVERRIDE_SAFETY`/`BYPASS_SHIELD`/`Clear All`/`GAP-06`/`GAP-09` (`ANTI_TOKEN_HITS = 0`), `0` `CollectionBehavior` (`COLLECTION_BEHAVIOR_HITS = 0`), và `9/9` sibling code repos (`dirty = 0`, `repo-hmi-cobot main @ f1d363b`).

## 2. Chức năng đã triển khai (`M7-01..M7-06` -> `49/54` IDs đã xây dựng)

1. **`M7-01` (`SafetyLogbookHubView.cs` + `PolyScopeXHeaderBar.cs`):** Safety Overview modal & Lock/Unlock gate mặc định **LOCKED** (chỉ đọc); `Unlock` đòi đủ `ConnectedFresh && SafeReady && ManualT1 && IDLE && !BurstActive && !Postflow && ArcOff && !ZoneCorrupt && ROLE==SafetyAdmin` qua `AUTH_SWITCH_USER_ROLE("ADMIN")` (`0` hardcode passcode), tự xóa passcode khi `!CanEdit`; 2-step `Apply Zones` ghim cứng `_ppl` + `_pm = MutSeq` chống bait-and-switch và kiểm `SessionEpoch` + `MutSeq` + `PollNow()` xuyên `await`, bắt buộc `WORKSPACE_ZONES_CONFIGURED` với `revision > 0`; tự khóa ngay cả khi `ZoneCorrupt == true` về cùng `ZoneRevision`; đồng bộ Checksum sống giữa Overview và `PolyScopeXHeaderBar`; `FRob()` qua `PollBg` có fallback `GET_ROBOT_CATALOG`, reset `"Offline"` khi F058 và tự nạp lại khi reconnect; `CloseModals()` marshal an toàn sang UI thread.
2. **`M7-02` & `M7-03` (`SafetyWorkspaceZonesView.cs`):** 16 Workspace/CAD Zones (`8` Cartesian OBB `id 1..255` + `8` Axis Zones `axis_mask <= 0x7FF`, `double[11]` SI `rad`/`m` qua `HmiUnits` & `UP-11` Keypad, chặn trùng ID cả OBB lẫn Axis, `DISABLED` cho phép `half-extent >= 0`), đồng bộ OBB 3D hai chiều (chọn list <-> pick `zone_<id>`), shared `_zg` poll nền từ `Viewport3DHudOverlay.PollZonesBg` không xóa OBB 3D và không nâng `_rv`/`_zRev` khi `r.Json == null`/corrupt, tiền kiểm live `EvaluateLivePreview` khớp toán học `WorkspaceZoneMonitor.cpp` fail-closed `INVALID_CONFIG`/`INVALID_INPUT` trên `NaN`/`Infinity`; bảng `Joint Limits` `3..11` DOF đọc-chỉ (`REV(°)`/`LIN(mm)`/`UNKNOWN`, 11 hàng cố định cập nhật in-place không nuốt click 25 Hz, nút `Tighten`, `0` stub `GAP-06`).
3. **`M7-04` (`StructuredLogbookView.cs`):** Structured Logbook `6×3` 18-bit (`0x00000..0x3FFFF`, rollback mask khi RPC lỗi, chặn offline), biểu tượng đa hình mù màu + khiên đỏ `PROTECTED`, **`0` nút `Clear All` / xóa mục `SafetyProtected`**, banner đỏ `LogbookCorrupt`, banner dính hổ phách `LogbookOverrunRejectedCount > 0`, đọc tương thích `B25-DEBT-01` `241..1024` ký tự printable & hộp `More Details`, `Jump to Node` khóa chặt `ManualT1 && Expert` (`ADR-010`, tự thoát ngữ cảnh ISR trước khi chọn node), đồng bộ 2 danh sách giữa Hub và `ST.Logbook`.
4. **`M7-05` & `M7-06` (`RuntimeDiagAndSupportView.cs`):** `GET_CALLER_STACK`, `GET_INTERRUPT_TABLE` (chỉ đọc, `0` stub `GAP-09`), `GET_RT_QUALIFICATION_SNAPSHOT` với badge trung thực `RT: SIM-WIN [PENDING_LINUX_HW]` / `RT: UNKNOWN` (chỉ `QUALIFIED` khi đủ `HardRtQualified && PreemptRtDetected && TimingTierPassed`), gắn đồng thời trên `cobot/system-info` và `ST.Diagnostics`; `GET_DATAPLANE_STATE` (`D10 SAFETY LOGGING PROTECTED`, `DiskProbeValid == false || DiskAlert == "UNKNOWN" || !IsFinite(DiskUsagePct)` -> `"DISK: UNKNOWN"` cấm hiển thị `OK`, cảnh báo `D1SheddingActive`) và `EXPORT_SUPPORT_BUNDLE` (`IDLE`/`FAULT_LATCHED`, `IsSafeId`, kiểm `SUPPORT_BUNDLE_EXPORTED` + `manifest_verified` + `rb == bid` + 64-hex `ManifestSha256`, Copy SHA-256, `PollNow()`).

## 3. Bằng chứng Kiểm chứng 100% PASS trên đúng bộ mã cuối (`1b59857`)

1. **Modularity (`audit_modularity.py` chạy trực tiếp bởi điều phối):** **`PASS`** (`scanned_production_files = 7`, `fail = 0, warn = 0, legacy_debt = 0, gt240 = 0`, mọi file trong trần Scope Fence & `<= 18.00 KB` CRLF, `STAGED_PROD_DIFF_SRC = 648 <= 800`, `ANTI_TOKEN_HITS = 0`, `COLLECTION_BEHAVIOR_HITS = 0`).
2. **3-Target Release Build (`TreatWarningsAsErrors=true`) & Outsource Isolation Gate 1–4 (`verify_cobot_isolation_gate.ps1`, `$env:TEMP = $env:TMP = "E:\iso_tmp"`, chạy trực tiếp bởi điều phối):**
   - **`ALL 4 COBOT OUTSOURCE ISOLATION GATES PASSED`** (`4/4 .nupkg` SHA-256; `net8.0`, `win-x64`, `linux-x64` **`0 Warning(s) / 0 Error(s)`**; Gate 1 **`137/137` PASS** [`31 s`, gồm `126` test đóng băng + `11` test `CI-U9` `R3` 4 nhóm Unit / Property / `10,500` Fuzz / Real-TCP `ZmtpMockServer` Timing `F058 <= 250 ms` & `SendEmergencyStopWhileStale`/auto-lock `< 50 ms` + regressions `A..I6`] + `--headless-smoke` exit `0`; Gate 2 `0` leaks; Gate 3 `COBOT_ISOLATED_PASS`; Gate 4 **`40/40` PASS** [`7 s`]).
   - Ghi nhận bổ sung (từ `DeepCoder` và log vào `DEBT.md` `CI-U9-DEBT-01`): `CobotSafetyZonesLogbookDiagR3Tests` đạt `11/11 PASS` (`10/10` lượt); full suite `137/137 PASS` `3/3` lượt liên tiếp ở `xUnit.MaxParallelThreads=4` (trên máy Windows 6 lõi vật lý ở mặc định 12 luồng xUnit, 2 test `ZmtpMockServer` đóng băng cũ vốn có tranh chấp CPU sẵn ngay cả khi loại bỏ `CI-U9`).
3. **Workspace Strict Gate (`./scripts/gate_local.sh --strict` qua Git Bash, MSVC Release — chạy trực tiếp bởi điều phối):** **`LOCAL_GATE: PASS`** (`Protected checksums: 9/9 PASS`, `0` token cấm RT/safety, `CTEST repo-contracts: 2/2 PASS`, `CTEST repo-core-kernel: 35/35 PASS` [`20.12 s`], `CTEST repo-hardware: 4/4 PASS`).
4. **Live Desktop Visual QA (`debug_output/INSPIRE-COBOT-HMI-V1/live_qa_ci_u9/`, chụp lại sau lần sửa cuối, kiểm trực quan 6/6 PNG bởi cả điều phối lẫn `brand-spec-reviewer`, `REMAINING_PROCS = 0`):**
   - `live_ci_u9_01_exe_offline_f058_1280x800.png` (binary thật `RobotHmi.Cobot.exe` offline F058)
   - `live_ci_u9_02_safety_zones_unlocked_1280x800.png` (`UNLOCKED`, Checksum khớp `9a d8 / 80 ba`, 2 OBB + 1 Axis + Keypad fields)
   - `live_ci_u9_03_joint_limits_9dof_1280x800.png` (`9 DOF · ADR-009`, Checksum `62 9d / 3f bb`, `J1..J6` + scroll `E1..E3`, `Z#1` override)
   - `live_ci_u9_04_logbook_6x3_and_sidebar_1920x1080.png` (`1920×1080` Logbook `6×3` + Right Sidebar `ST.Logbook`, overrun banner, `More Details` `[VERIFIED_END]` `>240` ký tự, đa hình + `PROTECTED`, `0` Clear/Delete)
   - `live_ci_u9_05_runtime_diag_and_sidebar_1280x800.png` (`System Info -> Runtime Diagnostics` + Right Sidebar `ST.Diagnostics`, `RT: SIM-WIN [PENDING_LINUX_HW]` nhất quán 3 chỗ, Caller Stack & Interrupt Table RO `0 GAP-09`)
   - `live_ci_u9_06_support_bundle_dataplane_1280x800.png` (`D10 SAFETY LOGGING PROTECTED`, cảnh báo tiết giảm D1 tiếng Việt, `DISK: 84.5% (DISK_WARNING · D1 SHEDDING)`, `Export Support Bundle` + 64-hex `Manifest SHA-256`)
5. **Dual Independent Read-Only Review (`R3`, Vòng 2 sau khi vá dứt điểm toàn bộ `MAJOR` Vòng 1):**
   - `brand-spec-reviewer` (`a6cb0154`): **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR / 3 MINOR` phi-chặn, kiểm trực quan 6/6 PNG `PASS`).
   - `brand-code-reviewer` (`eb984d80`): **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR / 4 MINOR` phi-chặn).
   - Toàn bộ `MINOR` phi-chặn được lưu tại `DEBT.md` (`CI-U9-DEBT-01`).
6. **Baseline & Sibling Integrity:** `BASELINE.json` nguyên vẹn (`sha256: c3a4970bf659f5c6b3a8ccef3ba2528af8103f8fb6db6b3918db084f6d4f91a2`), `9/9` sibling code repos `dirty = 0` (`repo-hmi-cobot main @ f1d363b`).

## 4. Cổng chờ & Giới hạn

- **Trạng thái duyệt (`R3`):** Chủ dự án đã phê duyệt **Human Safety Review (`R3 Simulation`)** và **Golden Screen (`CI-U9`, 6 ảnh `live_ci_u9_01..06.png`)** trên commit `1b59857a8026e4b91ad6b9e59365f6b2c8c76716` (`49/54` IDs đã duyệt trong `LIVE_DISCREPANCY_LEDGER_COBOT_HMI.md`); đang trình duyệt Scope Fence cho đơn vị cuối cùng **`CI-U10` (`R3`: `M8-01..M8-05` — Operator Screen ADR-010 Bounded Autonomy, Weld Assistant & ARC STOP, Machine Tending E7 Arc-Off Enforced, Vision 6D & Bead QA TechPacks -> hoàn tất `54/54` IDs)**.
- **Giới hạn bảo lưu:** `PENDING_LINUX_HW` (chưa có benchmark Linux `PREEMPT_RT` >=60s idle/loaded và `gcovr`/GCC coverage thật); chưa có Live 3-Process E2E với C++ `controller_daemon` thật cho riêng các lệnh M7 mới; chưa merge `main`, chưa push remote, chưa chạy phần cứng thật.

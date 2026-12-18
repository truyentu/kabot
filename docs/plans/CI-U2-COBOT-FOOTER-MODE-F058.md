# Kế hoạch Triển khai `CI-U2` — Cobot Footer Execution/Power/Override, Mode/Role Auth Drawer & F058 Fail-Closed
Trạng thái: DONE_LOCAL_COMMIT_PENDING_R3_AND_GOLDEN_GATE (`inspire/ci-u2-footer-mode-f058 @ 733719449c698e1ab152f9226c28a0618e42e680`)
Last updated: 2026-12-04

## 1. Ngữ cảnh & Phạm vi đã duyệt (`INSPIRE-COBOT-HMI-V1` · `R3`)
- **Baseline khóa:** `docs/inspire/cobot-hmi/APPROVALS.md` & `BASELINE.json` (`status: APPROVED_FROZEN`, `sha256: c3a4970bf659f5c6b3a8ccef3ba2528af8103f8fb6db6b3918db084f6d4f91a2`).
- **Repo / Worktree đích:** `repo-hmi-cobot` xuất phát từ `inspire/ci-u1-polyscope-shell @ 1824e926d2be8c0e01c43f0fb0f01dfbf5647230` → worktree `debug_output/INSPIRE-COBOT-HMI-V1/ci-u2-footer-mode-wt`, nhánh `inspire/ci-u2-footer-mode-f058`.
- **ID mục tiêu (`5` ID):** `M1-05` (Footer Robot State & Power/Homing/CiA-402 Popover), `M1-06` (Footer Play/Pause/Step/Stop/BCO/Dry-Run), `M1-07` (Footer Speed Override `0–100%` & T1 Cap), `M1-08` (Mode Selection & Role Auth Drawer `UP-03`), `M1-09` (F058 Watchdog `<= 250 ms` & Focus-Loss `< 50 ms`).
- **Trần bắt buộc:** `PROD_DIFF <= 800` dòng trên `src/`; mọi UI view mới/sửa `<= 300` dòng, `<= 18.0 KB`, `avg_chars_per_line <= 120`, `gt240 = 0`; `0` thay đổi DAG khóa `CobotDaemonClient`; `0` passcode hardcode; `0` NetMQ/WPF/P/Invoke/`unsafe`/MockServer trong `*.App`.

## 2. Files Allowed (`6` product files + `1` test file mới)
1. `src/RobotHmi.Cobot.App/Shell/PolyScopeXFooterBar.cs` (mới): Footer `M1-05` trigger (`>= 150×48 px`), `M1-06` Play/Pause/Step(`#GO/#MSTEP/#ISTEP`)/Stop(`>= 16 px` tách biệt, luôn bấm được)/BCO/Dry-Run, `M1-07` `-`/`+` (`44×44 px`, `5%`), nút `%` mở Keypad `UP-11`, `"— %"` offline, cảnh báo `0%` khi hàn, pill `T1 Cap <= 250 mm/s` & `T2 LOCKED`.
2. `src/RobotHmi.Cobot.App/Shell/RobotStatePopoverView.cs` (mới): Popover `M1-05` hiển thị `IsHomed`, `RunnerState`, `DriveRunning`, `EstopActive`, `DriveFault*`, `Cia402State`/`Statusword`/`Controlword`, `Active Payload`/`PayloadGate`; nút `Start Homing`, `Stop Homing`, `CiA-402 Step Enable` (chỉ hiện khi `Cia402Armed`), `Ack Safety Fault` (`>= 140×48 px`, khoảng hở `>= 12 px`).
3. `src/RobotHmi.Cobot.App/Shell/ModeRoleDrawerView.cs` (mới): Ngăn kéo `M1-08` (`UP-03`) gồm 4 Mode cards (`>= 120×56 px`: `Manual T1`, `Manual T2 [LOCKED — B24-DEBT-01]`, `AUTO`, `AUT_EXT` qua `AUTO` + `CONFIGURE_AUT_EXT_CELL` kèm xác nhận vùng làm việc trống người), 3 Role cards (`Operator`/`Expert`/`SafetyAdmin`) + khung passcode ẩn/hiện không hardcode tự xóa khi sai/đóng + `Lock Session`.
4. `src/RobotHmi.Cobot.App/Bridge/CobotDaemonClient.cs` (sửa nhỏ): thêm `"STOP_HOMING"` vào `isEmergencyStop` (`<= 50 ms`), chuẩn hóa `-0.0 -> +0.0` ở `SetSpeedOverride`, khóa fail-closed `ManualT2` ở `SwitchOperationMode`, thêm typed wrappers (`StartHoming`, `StopHoming`, `StepCia402DriveState`, `SetStepMode`, `SetWeldDryRun`, `SwitchUserRole`, `ConfigureAutExtMode`) chỉ đi qua `SendCommand`.
5. `src/RobotHmi.Cobot.App/Shell/PolyScopeXHeaderBar.cs` (sửa nhỏ): gỡ `CreateFooterBar`, thêm sự kiện `ModeDrawerRequested` khi chạm Mode pill, và xử lý `CI-U1-DEBT-01` mục (1) (`Watermark` `REP`/`PUB` + xanh cho `RT: QUALIFIED`).
6. `src/RobotHmi.Cobot.App/Shell/OmniCoreMainWindow.cs` (sửa gọn, giữ `<= 300` dòng & `<= 18.0 KB`): gắn `PolyScopeXFooterBar` & `ModeRoleDrawerView`, nối Keypad `UP-11` cho Speed Override, nối `M1-09` (tự hạ role về `Operator` khi rớt phiên + best-effort `STOP_HOMING` khi đang `HOMING`).
7. `tests/RobotHmi.Cobot.Tests/CobotFooterModeAndF058R3Tests.cs` (mới, `0` sửa 6 file test cũ): `G-NEG-01`, `G-NEG-02`, `G-NEG-03`, `G-NEG-11`, `G-POS-01` mở rộng, và đủ 4 nhóm `R3` (Unit / Property / `>= 10,500` Fuzz / Timing).

## 3. Kiểm chứng bắt buộc trước local commit
- `EXACT_PROD_DIFF_SRC <= 800`, `audit_modularity.py` `PASS` (`0 fail, 0 warn` cho 5 UI/Shell files; `CobotDaemonClient.cs` allowlist `--legacy-debt` B25).
- `dotnet build -c Release -p:TreatWarningsAsErrors=true` (`net8.0`, `win-x64`, `linux-x64`: `0W/0E`).
- `dotnet test -c Release`: `48/48` test cũ + toàn bộ `R3` 4-group tests mới PASS `100%`.
- `pwsh scripts/verify_cobot_isolation_gate.ps1`: `ALL 4 COBOT OUTSOURCE ISOLATION GATES PASSED`.
- `./scripts/gate_local.sh --strict`: `LOCAL_GATE: PASS` (`9/9` checksums, `100%` CTest).
- Live Desktop Visual QA (`RobotHmi.Cobot.exe` `win-x64`, `1280×800` & `1920×1080`, xem trực tiếp ảnh Footer + Popover + Mode Drawer).
- Dual Independent Read-Only Review (`brand-spec-reviewer` + `brand-code-reviewer`): `VERDICT: READY` (`0 BLOCKER / 0 MAJOR`).
- Local commit trên `inspire/ci-u2-footer-mode-f058`, không push, không merge `main`; dừng chờ **Human Safety Review (`R3`) + Golden Screen** trước `CI-U3`.

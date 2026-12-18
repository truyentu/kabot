# Checkpoint `CI-U2` — Cobot Footer Execution/Power/Override, Mode/Role Auth Drawer & F058 Fail-Closed (`R3`)

- **Trạng thái:** `DONE_LOCAL_COMMIT_PENDING_R3_AND_GOLDEN_GATE`
- **Last updated:** 2026-12-04
- **Risk Tier:** `R3` (chạm Footer E-Stop/Execution, Mode/Role Auth, CiA-402 Power/Homing, F058 Watchdog/Focus-Loss) — **bắt buộc Human Safety Review (`R3`) + Golden Screen Approval trước merge hoặc mở `CI-U3`**.
- **Worktree đích:** `E:\DEV_CONTEXT_PROJECTs\generic_robot_control\debug_output\INSPIRE-COBOT-HMI-V1\ci-u2-footer-mode-wt`
- **Nhánh / Commit cục bộ:** `inspire/ci-u2-footer-mode-f058` @ **`733719449c698e1ab152f9226c28a0618e42e680`**
- **Parent Commit:** `1824e926d2be8c0e01c43f0fb0f01dfbf5647230` (`CI-U1`, `inspire/ci-u1-polyscope-shell`)
- **Push / Merge:** `0` push remote, `0` merge vào `main` (`repo-hmi-cobot main` giữ nguyên `f1d363b7` `dirty=0`).

## 1. Phạm vi & Diff thực tế (`7` files trong Scope Fence)
- **`STAGED_PROD_DIFF_SRC = 792 <= 800` dòng** trên `6` product files (`0` sửa 6 file test cũ, `0` xóa file):
  1. `src/RobotHmi.Cobot.App/Bridge/CobotDaemonClient.cs` (`+86/-8`, tổng `1301` dòng — legacy B25 allowlisted; giữ nguyên DAG khóa `_eventLock -> _deadmanLock -> _deadman._sync -> _ioLock -> _stateLock`): thêm `"STOP_HOMING"` vào `isEmergencyStop` ép timeout `<= 50 ms` (`EmergencyStopStaleTimeoutMs`), theo dõi `_homingActive` & `_autExtArmed` dưới `_stateLock`, tự động gửi `SendStopHomingBestEffortIoLocked()` (`<= 50 ms`) khi stale/disconnect lúc `HOMING`, khóa cứng `ManualT2`/`AutExt` trên `SwitchOperationMode`, triển khai `ConfigureAutExtMode` an toàn (`CONFIGURE_AUT_EXT_CELL(true)` trước khi ở `T1` -> `SET_OPERATION_MODE("AUTO")` + rollback `false` nếu bước 2 lỗi) + giải giáp `aut_ext_enabled=false` khi thoát `AUT_EXT -> AUTO/T1`, chuẩn hóa `-0.0 -> +0.0` ở `SetSpeedOverride`, `SetStepMode` cắt 1 dấu `#` & khóa T1-only cho `MSTEP`/`ISTEP`, và các typed wrappers (`StartHoming`, `StopHoming`, `StepCia402DriveState`, `StartOrResumeJob`, `SetWeldDryRun`, `SwitchUserRole`).
  2. `src/RobotHmi.Cobot.App/Shell/RobotStatePopoverView.cs` (mới, `135` dòng, `8.59 KB`, `gt240 = 0`, `MinWidth = 376`): `M1-05` hiển thị live Runner/Homed/Mode/Drive/E-Stop/Fault/CiA-402/Payload, nút `Start Homing`, `Stop Homing`, `CiA-402 Step Enable` (ẩn khi unarmed, cạnh lên bit 7 `0 -> 1`: `FAULT_REACTION_ACTIVE -> 0x0000`, `FAULT(0x0080) -> 0x0000`, `FAULT(0x0000) -> 0x0080`, `0x0006 -> 0x0007 -> 0x000F`), `Ack Safety Fault` fail-closed khi `estop || DriveFaultPinActive`, và `IsBurstOrJobActive` đầy đủ.
  3. `src/RobotHmi.Cobot.App/Shell/PolyScopeXFooterBar.cs` (mới, `253` dòng, `17.92 KB <= 18.0 KB`, `gt240 = 0`): `M1-05` trigger (`152×48 px`), `M1-06` (`UP-05`) `Play/Resume`, `Pause`, `Step` (`#GO/#MSTEP/#ISTEP` khóa T1), `■ STOP` đỏ luôn enabled tách `>= 16 px`, `BCO: OK/REQ` (bắt cả off-path `READY`/`PAUSED`), `DRY`, `PausedInSeam` yêu cầu đủ `WeldInterruptAcked` + (`DryRun || SeamOverlapRestartReady`), `servoOk` fail-closed trên `IoState.Configured == true`, thông báo lỗi RPC `_rpcNotice` giữ bền qua tick 25 Hz (`MaxWidth = 220`, `CharacterEllipsis`, `ToolTip`), `M1-07` `-`/`+` `44×44 px` `5%` + `%` mở `TouchNumericKeypadDialog` có re-entrancy/TOCTOU guard theo `(SessionEpoch, _liveMode, SafeReady)` và tự đóng khi offline/fault, `ButtonForegroundDisabled` tương phản rõ trên nền tối.
  4. `src/RobotHmi.Cobot.App/Shell/ModeRoleDrawerView.cs` (mới, `207` dòng, `14.16 KB`, `gt240 = 0`): `M1-08` (`UP-03`) 4 thẻ Mode stretched (`Manual T1`, `Manual T2 LOCKED (B24-DEBT-01)`, `AUTO`, `AUT_EXT` qua `CONFIGURE_AUT_EXT_CELL + AUTO` kèm hộp xác nhận vùng làm việc trống người), 3 nút Role (`Operator`/`Expert`/`SafetyAdmin`) + ô passcode ẩn/hiện không hardcode tự xóa & đặt lại mask ngay khi submit/cancel/disconnect/đổi tab + `Lock Session`, đồng nhất hiển thị `autExtActive` khớp `SplineMultipassCellCoordinator.cpp:160`, idempotent `BindDaemon`.
  5. `src/RobotHmi.Cobot.App/Shell/PolyScopeXHeaderBar.cs` (`+35/-24`, `188` dòng, `14.77 KB`, `gt240 = 0`): bỏ `CreateFooterBar`, nâng `HeaderModePillBtn` lên `44 px` (`MinHitTargetPx`) phát `ModeDrawerRequested`, đồng nhất nhãn `AUT_EXT` theo `mode == Auto && Wave7.AutExtEnabled`, đóng `CI-U1-DEBT-01` mục (1) (`Watermark` `REP`/`PUB` + `RtQualifiedTint` static readonly xanh lá), và `TryReconnectDaemon` tự reset role trên cả daemon & `ShellHost` về `Operator`.
  6. `src/RobotHmi.Cobot.App/Shell/OmniCoreMainWindow.cs` (`+22/-22`, `294 <= 300` dòng, `16.88 KB <= 18.0 KB`, `gt240 = 0`): nối `FooterBar`, `ModeDrawer`, `HeaderBar.ModeDrawerRequested`; gọi `NotifyDisconnect` trước `SetUserRole(Operator)` triệt tiêu TOCTOU race khi rớt phiên; xóa passcode trên `OnClosed()`.
  7. `tests/RobotHmi.Cobot.Tests/CobotFooterModeAndF058R3Tests.cs` (mới, `618` dòng, `0` sửa 6 file test cũ): đủ 4 nhóm `R3` (Unit + UI Click + `AUT_EXT` rollback/disarm + CiA-402 rising edge + fail-closed ACK + off-path BCO + `SeamOverlapRestartReady` + persistent RPC notice + Reconnect reset + `OnClosed` wipe; Property `256-state` truth table + F059 + CiA-402; Fuzz `10,500` inputs; Timing `G-NEG-01a/b <= 250 ms` SafeDisconnect & SuddenDisconnect, `G-NEG-02 < 50 ms` Focus-Loss `JOG_STOP`, `G-NEG-03 <= 50 ms` stale `STOP_JOB`/`STOP_HOMING`, `G-NEG-11`).

## 2. Bằng chứng Kiểm chứng (chạy sau lần sửa cuối trước commit)
- **Modularity Audit:** `audit_modularity.py --root src/RobotHmi.Cobot.App --legacy-allow Bridge/CobotDaemonClient.cs PolyScope/SkillFlowTreeModel.cs` → **`PASS` (`0 fail, 0 warn, 2 legacy_debt`)**, tất cả 5 tệp Shell `<= 294` dòng, `<= 17.92 KB`, `gt240 = 0`.
- **Builds (`-c Release -p:TreatWarningsAsErrors=true`):** `net8.0` **`0W/0E`**, `win-x64` **`0W/0E`**, `linux-x64` **`0W/0E`**.
- **Unit & R3 Tests:** `dotnet test -c Release --no-build --filter "FullyQualifiedName!~LiveThreeProcessE2e"` → **`55 / 55 PASS`** (`40` B25 + `8` CI-U1 + `7` CI-U2, `5 s`).
- **Outsource Isolation Gate (`verify_cobot_isolation_gate.ps1`):** **`ALL 4 COBOT OUTSOURCE ISOLATION GATES PASSED`** (`PRECHECK 4/4 .nupkg`, `Gate 1` `55/55` + `win-x64`/`linux-x64` trong `%TEMP%`, `Gate 2` `0` leaks, `Gate 3` `COBOT_ISOLATED_PASS`, `Gate 4` `40/40` PASS).
- **Strict Local Gate (`./scripts/gate_local.sh --strict`):** **`LOCAL_GATE: PASS`** (`9/9` protected checksums, `repo-contracts 2/2`, `repo-core-kernel 35/35`, `repo-hardware 4/4`).
- **Live Desktop Visual QA (`win-x64\RobotHmi.Cobot.exe`, Round 2, mở xem trực tiếp 4/4 PNG qua `read_file`):**
  - `debug_output/INSPIRE-COBOT-HMI-V1/live_qa_ci_u2/live_r2_01_footer_1280x800.png`
  - `debug_output/INSPIRE-COBOT-HMI-V1/live_qa_ci_u2/live_r2_02_mode_drawer_1280x800.png`
  - `debug_output/INSPIRE-COBOT-HMI-V1/live_qa_ci_u2/live_r2_03_popover_1280x800.png`
  - `debug_output/INSPIRE-COBOT-HMI-V1/live_qa_ci_u2/live_r2_04_1920x1080.png`
- **Dual Independent Read-Only Review (`R3`, Round 2):**
  - `brand-spec-reviewer` (`4dbad639-3a11-4d67-9740-aadff244dec0`): **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR / 3 MINOR` phi-chặn).
  - `brand-code-reviewer` (`2bbdc576-7d5e-44df-8823-c63d10601bd7`): **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR / 2 MINOR` phi-chặn).
- **Toàn vẹn Governance & Baseline:** `BASELINE.json` `sha256 = c3a4970bf659f5c6b3a8ccef3ba2528af8103f8fb6db6b3918db084f6d4f91a2` (**`7/7` PASS**); `.audit/protected_checksums.sha256` (**`9/9` PASS**); `8/8` sibling code repos sạch (`dirty=0`, giữ nguyên HEAD).

## 3. Giới hạn & Cổng chờ
- Giữ nguyên **`PENDING_LINUX_HW`** (chưa có Linux `PREEMPT_RT` >=60s hay GCC/gcovr coverage thật).
- Các điểm `MINOR` phi-chặn vòng 2 được ghi nhận tại `DEBT.md` (`CI-U2-DEBT-01`).
- **Cổng bắt buộc trước khi mở `CI-U3` hoặc merge:** **Human Safety Review (`R3`) Sign-off + Golden Screen Approval** cho commit `733719449c698e1ab152f9226c28a0618e42e680` và 4 ảnh chụp Live QA Vòng 2.

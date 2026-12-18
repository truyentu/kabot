# Plan: B14-U7-HMI-POSITIONER-RTCP-WELD-E2E

- **Batch:** `B14-WAVE3-EXTAXIS-RTCP-DEBT-CLOSURE-V4`
- **Risk Tier:** `R3` (WPF HMI external-axis/RTCP supervision + 3-process cross-daemon E2E + Flywheel `< 1 ms` sync + Batch B14 closure)
- **Target Repo / Branch:** `repo-hmi` / `b14/hmi-positioner-rtcp-e2e` + merge `--no-ff` into root `repo-hmi` `main`
- **Status:** `DONE`

## 1. Goal & Safety Architecture
1. **HMI External Axes & Positioner RTCP Supervision (`PositionerSupervisionModel.cs` + `PendantViewModel.cs` + `MainWindow.xaml/.cs`):**
   - `F058` fail-closed default `EXT AXES: UNKNOWN / NONE` when disconnected/unconfigured/6-axis; displays live `E1/E2 (deg)`, calibration phase/residual (`mm`), and PA/1G downhand residual (`deg`) when connected to an 8-axis workcell.
   - Deadman-gated `E1/E2` jog (`JOG_START` `joint_index = 6, 7` + `JOG_KEEPALIVE` + `STOP` on release), `SET_POSITIONER_ANGLE`, 3-phase Positioner Calibration controls (`START_POSITIONER_CALIB`, `RECORD_POSITIONER_POINT`, `FINISH_POSITIONER_CALIB`), and `PLAN_RTCP_WELD_JOB` supervision without any `F059` native computation leak in C#.
2. **3-Process Real Daemon E2E + `< 1 ms` Flywheel CLI Verification:**
   - Spawns real `robotcontroller_daemon.exe` + `robotperception_daemon.exe` + `RobotHmi` (`ma2010_d500_8axis`), verifying Homing, Deadman `E1/E2` jog, 3-phase calibration (`< 0.05 mm`), rotating-OBB collision reject, `MANUAL_T1` dry-run (`arc_enabled == false`), `AUTO` live PA/1G RTCP weld + `0%` feed-hold/resume, Laser 2D Scan-to-Weld, `95%` D1 shedding (`d10_protected == true`), STA WPF smoke `[STA_WPF_SMOKE_PASS]`, `LEAKED_PROCESSES == 0`, and `python -m flywheel.cli build-dataset --max-sync-skew-ns 1000000` PASS.

## 2. Scope Fence (Approved 7-file Exception, `0` `.csproj`/`.sln` edits)
- **Files Allowed (7 files, diff `<= 800` lines):**
  1. `src/RobotHmi.Protocol/PositionerSupervisionModel.cs` (`< 95` lines)
  2. `src/RobotHmi.Protocol/IpcContractsDto.cs`
  3. `src/RobotHmi.Protocol/PendantViewModel.cs`
  4. `src/RobotHmi.App/MainWindow.xaml`
  5. `src/RobotHmi.App/MainWindow.xaml.cs`
  6. `tests/RobotHmi.Tests/PendantSafetyVmTests.cs`
  7. `tests/RobotHmi.Tests/CrossProcessDaemonE2eTests.cs`
- **Scope OUT:** `0` edits to `.csproj` / `.sln`, `0` native robotics/IK/trajectory math in C#, `0` edits to sealed governance files, `0` file deletions.

## 3. Verification & Batch Closure Criteria
1. TDD Red (`u7_tdd_red.log`) -> TDD Green (`dotnet build -c Release` `0W/0E` + `dotnet test -c Release` PASS -> `u7_dotnet_test.log` + Flywheel CLI `< 1 ms` -> `u7_flywheel_e2e.log`).
2. Dual independent read-only review (`brand-spec-reviewer` + `brand-code-reviewer`) `0 BLOCKER / 0 MAJOR`.
3. Local commit on `b14/hmi-positioner-rtcp-e2e`, merge `--no-ff` into root `repo-hmi` `main`, re-run root `dotnet test -c Release`, verify `51/51` `Robot_controller` SHA-256 bit-identical (`legacy_sha256_after.json`), run final root `./scripts/gate_local.sh --strict`, and update `CURRENT_STATE.md`, `DEBT.md`, and `debug_output/B14-WAVE3-EXTAXIS-RTCP-DEBT-CLOSURE-V4/verification.json`.

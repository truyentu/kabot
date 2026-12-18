# Plan: B16-U7-HMI-WORKCELL-6D-DP-WELD-E2E

- **Batch:** `B16-WAVE5-URDF-CALIB6D-POSE6D-DPOPT-V4`
- **Last updated:** `2026-11-26`
- **Risk Tier:** `R3` (WPF SmartPAD Workcell 6D Supervision `F058`/`F059`, 3-Process Consolidated E2E & `< 1 ms` Flywheel CLI)
- **Target Repo / Branch:** `repo-hmi` / `b16/hmi-workcell-6d-dp-e2e` @ `244e2bf3657c0935efee22fb867c72470eaba783` -> merged `--no-ff` into `main` @ `b4166c599a53295229ff0b1c36b29fac85bef4c8`
- **Status:** `DONE`

## 1. Goal & Safety Invariants
Adds anti-false-safe `F058` supervision & operator controls on WPF SmartPAD (`Workcell6dSupervisionModel.cs` `< 95` lines) for Hand-Eye Calibration (`HAND-EYE: UNKNOWN` / `UNCALIBRATED` / `CALIBRATED`), 6-DoF Workpiece Localization (`WORKPIECE 6D: UNKNOWN` / `PENDING REVIEW` / `ACCEPTED` / `PERCEPTION OFFLINE`), 6D TCP `ABC` & 4-Pt Indirect Base Calibration, and Globally Optimal `DP PA/1G RTCP` weld planning, with fail-closed `_workcellPollFailed` cutting active jogs and inhibiting motion (`0` `F059` leaks).

## 2. Scope Fence
- **Files Allowed (7 files, `0` edits to `.csproj`/`.sln`, `0` NuGet/PInvoke/`unsafe`):**
  1. `src/RobotHmi.Protocol/Workcell6dSupervisionModel.cs` (`< 95` lines)
  2. `src/RobotHmi.Protocol/IpcContractsDto.cs`
  3. `src/RobotHmi.Protocol/PendantViewModel.cs`
  4. `src/RobotHmi.App/MainWindow.xaml`
  5. `src/RobotHmi.App/MainWindow.xaml.cs`
  6. `tests/RobotHmi.Tests/PendantSafetyVmTests.cs`
  7. `tests/RobotHmi.Tests/CrossProcessDaemonE2eTests.cs`

## 3. Verification Criteria
1. TDD Red (`u7_tdd_red.log`) -> `dotnet build -c Release -warnaserror` (`0W/0E`), `0` `F059` leaks, `[STA_WPF_SMOKE_PASS]`.
2. Consolidated 3-process Wave 5 E2E + Python Flywheel CLI (`--max-sync-skew-ns 1000000` -> `0 <= max_skew_ns < 1000000`, URDF-verified `kr10r1420` + `ma2010_d500_8axis` + `ur10e_cobot_weld`, 6D TCP `ABC` + 4-pt Indirect Base + Hand-Eye `AX=XB` `< 0.25 mm`, randomly displaced/rotated workpiece `(+35, -22) mm, +12 deg` -> `LOCATE_WORKPIECE_6D` -> `reject`/`accept` -> collision-checked `AUTO` weld, `OPTIMIZE_RTCP_WELD_JOB` + OBB rejection, mid-session `percDaemon.Kill(true)` `F068`, `95%` D1 shedding with `d10_protected=true`, `LEAKED_PROCESSES=0`).
3. Dual review PASS -> merge `--no-ff` into `repo-hmi` `main` -> final root E2E + `./scripts/gate_local.sh --strict` PASS (`9/9`, `2/2 + 30/30 + 4/4`).

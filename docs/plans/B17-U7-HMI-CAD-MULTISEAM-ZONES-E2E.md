# Plan: B17-U7-HMI-CAD-MULTISEAM-ZONES-E2E

- **Batch:** `B17-WAVE6-REDUNDANT-QP-CAD-MULTISEAM-ZONES-V4`
- **Last updated:** `2026-11-27`
- **Risk Tier:** `R3` (Wave 6 SmartPAD Supervision for CAD Multi-Seam, Workspace Zones, 4-Pin External Root Calib & QP Coordinated RTCP Jog + 3-Process E2E + Flywheel `<1ms` Verification)
- **Target Repo / Branch:** `repo-hmi` / `b17/hmi-cad-multiseam-zones-e2e` (from `b4166c599a53295229ff0b1c36b29fac85bef4c8`) -> `--no-ff` merge to `main`
- **Status:** `DONE`

## 1. Goal & First-Principles Design
Extend `repo-hmi` (`.NET 8` / WPF, `0` NuGet / `0` PInvoke / `0` `unsafe` per `F059`) with fail-closed Wave 6 supervision and operator workflows (`F058`, `F060`, `F068`, `F076`):
1. `CadMultiSeamZoneSupervisionModel`:
   - Immutable `MultiSeamCadZoneStateDto` + `CadMultiSeamZoneSupervisionFormatter` formatting badges (`CAD MULTI-SEAM: UNKNOWN`, `ZONES: UNKNOWN`, `ZONE CORRUPT!`, `ZONE VIOLATION!`, `CAD PENDING REVIEW`, `MULTI-SEAM ARMED`) and readouts without false-safe display (`F058`).
   - Client-side argument validators for workspace zones, 4-pin external root calibration, CAD seam extraction/review, multi-seam planning, and coordinated RTCP jog (`F059`: client reject preserves active Deadman jog).
2. `IpcCodec.TryReadMultiSeamCadZoneState`:
   - Strict validation of all 30 `MULTISEAM_CAD_ZONE_STATE` fields, enum domains (`last_zone_verdict`, `cad_review_status`), `IsValidRigid16(T_base_posroot)` when `ext_root_4pin_calibrated`, and cross-field invariants (`has_cad_proposal` <-> `cad_review_status == "proposal"`, `zone_corrupt`, `perception_online` vs `perception_configured`, non-base `cad_workpiece_frame_id`).
3. `PendantViewModel` & `MainWindow`:
   - Polls `GET_MULTISEAM_CAD_ZONE_STATE` every cycle; `_multiSeamZonePollFailed` immediately cuts active jogs (`CutAllActiveJogs()`), locks motion/mode/override/fault-ack (`F058`), and displays `"CAD / ZONE TELEMETRY INVALID — MOTION INHIBITED"`.
   - Exposes `ConfigureWorkspaceZones`, `CalibrateExternalRoot4Pin`, `ExtractCadWeldSeams`, `AcceptCadSeamProposals`, `RejectCadSeamProposals`, `PlanMultiSeamWeldJob`, and `JogRtcpCoordinated` with strict `MANUAL_T1` / `IDLE` / `HOMED` / proposal-review interlocks.
   - Adds `CAD MULTI-SEAM, ZONES & 4-PIN SUPERVISION` panel + Wave 6 controls in `MainWindow.xaml` / `MainWindow.xaml.cs` and `--sta-smoke` disconnected/connected/disconnected `F058` checks.

## 2. Scope Fence
- **Files Allowed (`<= 7` WPF/XAML files exception, `0` edits to `.csproj`/`.sln`):**
  1. `src/RobotHmi.Protocol/CadMultiSeamZoneSupervisionModel.cs` (`< 95` lines)
  2. `src/RobotHmi.Protocol/IpcContractsDto.cs`
  3. `src/RobotHmi.Protocol/PendantViewModel.cs`
  4. `src/RobotHmi.App/MainWindow.xaml`
  5. `src/RobotHmi.App/MainWindow.xaml.cs`
  6. `tests/RobotHmi.Tests/PendantSafetyVmTests.cs`
  7. `tests/RobotHmi.Tests/CrossProcessDaemonE2eTests.cs`
- **Budget:** `PROD_DIFF <= 480 <= 800`, `ALL_DIFF <= 800`, `0` file deletions, `F059_VIOLATIONS = 0`.

## 3. Verification Criteria
1. TDD Red -> Green (`u7_tdd_red.log`, `u7_hmi_e2e.log`): `dotnet build -c Release -warnaserror` (`0W/0E`), VM unit/property/fuzz/timing tests, STA WPF smoke (`[STA_WPF_SMOKE_PASS]`), and live 3-process Wave 6 E2E (`CalibrateExternalRoot4Pin`, workspace zone block & clear, `ExtractCadWeldSeams` -> premature `START_JOB` block -> occluded seam reject -> accessible accept -> Held–Karp `PlanMultiSeamWeldJob` -> live `AUTO` multi-seam weld with multi-window `D3`/`D7` arc cycling, `JogRtcpCoordinated` `< 0.05 mm`, `F068` perception hot-kill isolation, Python Flywheel CLI `max_skew_ns < 1000000` + `95%` D1 shed / `100%` D10 preserved + `LEAKED_PROCESSES=0`).
2. `./scripts/gate_local.sh --strict` PASS, dual subagent review `0 BLOCKER / 0 MAJOR`, `--no-ff` merge to `repo-hmi` `main`, consolidated root 3-process E2E PASS (`u7_root_hmi_e2e.log`), and `113/113` legacy SHA-256 verification.

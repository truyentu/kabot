# Plan: B20-U5-HMI-MIXED-UNITS-E2E

## 1. Metadata & Scope Fence
- **Unit ID:** `B20-U5-HMI-MIXED-UNITS-E2E` (Batch `B20-NDOF-MORPHOLOGY-3TO11-V4`)
- **Repository:** `repo-hmi`
- **Risk Tier:** `R3` (Teach-Pendant Deadman Jog, Mixed-Unit Conversion `deg <-> rad` & `mm <-> SI m`, Cross-Process 3-Daemon E2E Gate)
- **Worktree & Branch:** `debug_output/B20-NDOF-MORPHOLOGY-3TO11-V4/u5-hmi-mixed-units-e2e-wt` (`b20/hmi-mixed-units-e2e` from `39684893`, merge `--no-ff` into `main`)
- **Files Allowed (`<= 11` files, `PROD_DIFF <= 800`, `0` edits to `.csproj`/`.sln`, `MainWindow.xaml.cs <= 500` lines, `F059_VIOLATIONS = 0`):**
  1. `src/RobotHmi.Protocol/IpcContractsDto.cs`
  2. `src/RobotHmi.Protocol/JogDeadmanCoordinator.cs`
  3. `src/RobotHmi.Protocol/PositionerSupervisionModel.cs`
  4. `src/RobotHmi.Protocol/PendantViewModel.cs`
  5. `src/RobotHmi.Protocol/PendantViewModel.Ndof.cs`
  6. `src/RobotHmi.App/MainWindow.xaml`
  7. `src/RobotHmi.App/MainWindow.xaml.cs`
  8. `src/RobotHmi.App/MainWindow.Ndof.cs`
  9. `tests/RobotHmi.Tests/Program.cs`
  10. `tests/RobotHmi.Tests/PendantSafetyVmTests.cs`
  11. `tests/RobotHmi.Tests/CrossProcessDaemonE2eTests.cs`

## 2. Implementation Steps
1. **Protocol DTO & Mixed-Unit Conversion (`ADR-009`, `F058`, `F059`):**
   - `HmiUnits`: add finite fail-closed `MetersToMm(double m)` (`m * 1000.0`) and `MmToMeters(double mm)` (`mm * 1.0e-3`), normalizing `-0.0 -> +0.0`.
   - `JointPositionsDto` & `IpcCodec.TryReadJointPositions`: remain 100% backward-compatible with legacy 6-axis `JOINT_POSITIONS`, while parsing optional `active_joints` (`3..11`), `arm_dof` (`3..7`), `joint_kind_mask11` (`0..(1<<active_joints)-1`), `q11`, `qd11`, `q_min11`, `q_max11` (validating zero tail for `i >= active_joints`).
   - `CatalogModelItemDto`: add optional `ArmDof`, `NumExternalAxes`, `JointKindMask11`.
   - `ExternalAxisItemDto` & `IpcCodec.TryReadExternalAxesState`: accept both `"rotary"` (`q_deg`) and `"prismatic"` (`q_mm = q_rad * 1000.0`) external axes with `index in [3, 10]` strictly increasing; format prismatic external axes in `PositionerSupervisionFormatter.FormatReadout` with `mm | mm/s`.
2. **Deadman Mixed-Unit Jog & ViewModel (`PendantViewModel.Ndof.cs`, `JogDeadmanCoordinator.cs`):**
   - `JogDeadmanCoordinator.TryBeginMixedJointJog(int jointIdx, int activeJoints, bool isPrismatic, double deltaDisplayUnit, double t1Scale, JogSafetyGateState gate)`: enforces `jointIdx in [0, activeJoints - 1]`, `|deltaMm| <= 100.0 mm` (`delta_rad = mm * 1e-3` SI m) for prismatic vs `|deltaDeg| <= 45.0 deg` (`delta_rad = deg * pi/180`) for revolute, `0 < t1Scale <= 0.10`, and immediate `JOG_STOP` on Deadman release/panic/fault/stale telemetry.
   - `PendantViewModel.Ndof.cs`: expose `ActiveJointCount`, `ActiveArmDof`, `JointKindMask11`, `JointDisplayValues11` (`deg` or `mm`), `JointDisplayVelocities11` (`deg/s` or `mm/s`), `JointReadoutFormattedText`, `IsJointPrismatic(idx)`, and `PressMixedJointJog(int jointIdx, double stepDisplayUnit, double t1Scale = 0.10)` while routing `PressJointJog` seamlessly for `0..ActiveJointCount-1`.
3. **SmartPAD UI (`MainWindow.xaml`, `MainWindow.xaml.cs <= 500` lines, `MainWindow.Ndof.cs`):**
   - Display dynamic `3..11`-axis mixed-unit readout (`deg | deg/s` for revolute, `mm | mm/s` for prismatic) in `JointReadoutText` and add an N-DOF Axis Jog selector (`J1..J11` `-` / `+` with automatic `±3.0 deg` vs `±10.0 mm` step) in `MainWindow.xaml` + `MainWindow.Ndof.cs`, preserving `RunStaSmoke` 100%.
4. **Tests & 3-Process E2E (`Program.cs`, `PendantSafetyVmTests.cs`, `CrossProcessDaemonE2eTests.cs`):**
   - Unit + Property + Fuzz tests for `MetersToMm`/`MmToMeters`, mixed-unit `JointPositionsDto` & `ExternalAxesStateDto` fail-closed validation, `PPPRR` 5-DOF & `9-DOF` `PendantViewModel` readouts and Deadman release cutoff.
   - Live 3-process E2E stage (`RunB20NdofMixedUnitsAndWorkcellE2e`): commission `ndof_scara_4dof`, `ndof_gantry_ppprr_5dof`, `ndof_cobot_7r`, and `ndof_workcell_6r_track_pos_9dof` through `PendantViewModel` over ZMQ TCP, verify `mm <-> SI m` & `deg <-> rad` jogs, Deadman release immediate stop, Cartesian QP jog, 9-DOF track `mm` + positioner `deg` telemetry, and full `flywheel.cli build-dataset` (`< 1 ms` skew) + `95%` D1 shedding with `100%` D10 preservation!

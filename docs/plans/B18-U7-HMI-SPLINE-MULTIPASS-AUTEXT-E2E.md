# Plan: B18-U7-HMI-SPLINE-MULTIPASS-AUTEXT-E2E

- **Batch:** `B18-WAVE7-SPLINE-MULTIPASS-AUTEXT-V4`
- **Last updated:** `2026-11-28`
- **Risk Tier:** `R3` (SmartPAD Wave 7 Cell `$USER_SAF`, Staged Payload, `AUT EXT` PLC Handshake, Curved Groove Multi-Pass, Two-Step Backward/Overlap Restart & Support Bundle UI/VM + 3-Process Wave 7 E2E + `< 1 ms` Flywheel CLI)
- **Target Repo / Branch:** `repo-hmi` / `b18/hmi-spline-multipass-autext-e2e` (`b78fca6a339767821512831f978a091d2779cf2f`) -> `--no-ff` merged to `main` (`efe00fc3f694a1382cfb76a704b39c556d8666b4`)
- **Status:** `DONE`

## 1. Goal & First-Principles Design
1. **Strict Wire Codec & F058 Supervision (`Wave7CellSplineSupervisionModel.cs` + `IpcContractsDto.cs`):**
   - Decode `WAVE7_CELL_SPLINE_STATE` fail-closed (`TryReadWave7CellSplineState`) verifying consistency of payload evaluation (`payload_gate_ok`, `velocity_scale` in `[0.25, 1.0]`), `$USER_SAF` fence & `AUT EXT` PLC state (`shipping_1025_blocked`, `peri_rdy`, `stopmess`, `pro_act`, `pgno_req`), curved groove proposal review state (`has_groove_proposal` iff `groove_review_status == "proposal"`), armed spline/multipass windows, two-step backward warning acknowledgement (`backward_warning_acked`), and last support bundle SHA-256.
   - Mask offline/unconfigured/poll-failed states with `UNKNOWN` (`F058`) and cut active jogs immediately on `_wave7CellPollFailed`.
2. **Partial `PendantViewModel` & SmartPAD WPF Controls (`PendantViewModel.Wave7.cs`, `PendantViewModel.cs`, `MainWindow.xaml`, `MainWindow.xaml.cs`):**
   - Gate `CanConfigureToolPayloadInT1`, `CanConfigureAutExtInT1`, `CanAnalyzeCurvedGroove`, `CanAcceptCurvedGrooveProposal`, `CanRejectCurvedGrooveProposal`, `CanPlanSplineMultipassWeld`, `CanAckBackwardWarningInT1`, `CanStepBackwardOnPathInT1` (requires `MANUAL_T1` + deadman center + `BackwardWarningAcked` + `ArcOn == false`), `CanPrepareSeamOverlapRestart`, and `CanExportSupportBundle`.
   - Zero industrial calculations in `RobotHmi.App` (`F059 = 0`); preserve `0W/0E` under `dotnet build -c Release -warnaserror`.
3. **Consolidated 3-Process Wave 7 E2E & `< 1 ms` Python Flywheel Verification:**
   - Prove live 3-process (`RobotHmi` <-> `robotcontroller_daemon` <-> `robotperception_daemon`) Wave 7 workflow: staged payload verification + derating + overload block, `$USER_SAF` open block in `AUTO`/`AUT EXT`, `AUT EXT` shipping `1025` block -> remapped PLC handshake start trigger, curved groove extraction -> operator review -> 3-pass `ROOT/FILL/CAP` spline weld -> mid-seam pause -> `T1` two-step `ACK_BACKWARD_WARNING` + `STEP_BACKWARD_ON_PATH` -> `PREPARE_SEAM_OVERLAP_RESTART` -> `AUTO` completion, support bundle manifest SHA-256 verification, `< 800 ms` `F068` perception crash isolation, and `< 1 ms` `D1..D10` Python Flywheel CLI (`max_skew_ns < 1000000`, `95%` D1 shed / `100%` D10 preserved, `LEAKED_PROCESSES = 0`).

## 2. Scope Fence
- **Files Allowed (`<= 8` WPF/partial-VM files exception, `0` `.csproj`/`.sln` edits):**
  1. `src/RobotHmi.Protocol/Wave7CellSplineSupervisionModel.cs`
  2. `src/RobotHmi.Protocol/PendantViewModel.Wave7.cs`
  3. `src/RobotHmi.Protocol/PendantViewModel.cs`
  4. `src/RobotHmi.Protocol/IpcContractsDto.cs`
  5. `src/RobotHmi.App/MainWindow.xaml`
  6. `src/RobotHmi.App/MainWindow.xaml.cs`
  7. `tests/RobotHmi.Tests/PendantSafetyVmTests.cs`
  8. `tests/RobotHmi.Tests/CrossProcessDaemonE2eTests.cs`
- **Budget:** `PROD_DIFF <= 800`, `ALL_DIFF <= 800`, `F059_VIOLATIONS = 0`, `0` deletions.

## 3. Verification Criteria
1. TDD Red (`u7_tdd_red.log`) -> Green (`dotnet build -c Release -warnaserror` `0W/0E`, `RobotHmi.Tests` VM `Unit`/`Property`/`Fuzz`/`Timing` + `[STA_WPF_SMOKE_PASS]` + 3-process Wave 7 E2E + Python Flywheel CLI -> `u7_dotnet_test.log`), strict gate PASS (`u7_gate_local.log`), dual review `0 BLOCKER / 0 MAJOR`, `--no-ff` merge to `repo-hmi` `main`, consolidated root E2E re-run (`u7_root_hmi_e2e.log`), and `337/337` legacy SHA-256 verification.

# Plan: B19-U7-HMI-WAVE8-OPS-BEADQA-SKILL-E2E

- **Batch:** `B19-WAVE8-JSPLINE-SUBMIT-LOGBOOK-BEADQA-V4`
- **Last updated:** `2026-11-29`
- **Risk Tier:** `R3` (WPF SmartPAD Wave 8 Cell Ops Supervision, Anti-False-Safe `F058`/`F059` & 3-Process Real Daemons E2E)
- **Target Repo / Branch:** `repo-hmi` / `b19/hmi-wave8-ops-beadqa-e2e` (from `efe00fc3f694a1382cfb76a704b39c556d8666b4`) -> `--no-ff` merge into `main`
- **Status:** `DONE` (committed @ `e56d227b5c2b91b68466bf4e7e35f969d9618435`, `--no-ff` merged into `repo-hmi` `main` @ `39684893daad419fbde19ec2d99884dba8719ff6`)

## 1. Goal & Scope Fence
Expose Wave 8 Cell Ops supervision (`StructuredLogbook`, `SPS.SUB`, `CiA-402`, `RT Qualification [PENDING_LINUX_HW]`, `Post-Weld Bead QA`, and `Typed Skills`) on WPF SmartPAD with strict `F058` anti-false-safe gating (`_wave8OpsPollFailed`, `RobStopLatched`, `SubmitOutputConflict`, `!DriveOpEnabled`, `BeadPendingReview`, `BeadRejectLatched` cut active jog via `JOG_STOP` and block motion) and `F059` unit safety (`0` raw `rad` on UI).
- **Files Allowed (`<= 8` files per narrow exception, `0` `.csproj`/`.sln` edits, `MainWindow.xaml.cs <= 500` lines):**
  1. `src/RobotHmi.Protocol/Wave8CellOpsSupervisionModel.cs` (`< 100` lines)
  2. `src/RobotHmi.Protocol/IpcContractsDto.cs`
  3. `src/RobotHmi.Protocol/PendantViewModel.cs`
  4. `src/RobotHmi.Protocol/PendantViewModel.Wave8.cs`
  5. `src/RobotHmi.App/MainWindow.xaml`
  6. `src/RobotHmi.App/MainWindow.xaml.cs` (`<= 500` lines)
  7. `src/RobotHmi.App/MainWindow.Wave8.cs`
  8. `tests/RobotHmi.Tests/CrossProcessDaemonE2eTests.cs` (VM fail-closed unit checks + 3-process real daemons Wave 8 E2E + `F068` `< 800 ms` perception kill isolation + `< 1 ms` Python Flywheel CLI)
- **Budget:** `PROD_DIFF <= 800`, `ALL_DIFF <= 800`; `0` deletions.

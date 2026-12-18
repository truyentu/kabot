# Plan: E6-U5-HMI-FLYWHEEL-E2E

- **Batch:** `E6-DATA-FLYWHEEL-B10-V4` (Antigravity V4 / `AGENTS.md`)
- **Risk:** `R3` (`repo-hmi`, SmartPAD Data Plane / Model Rollout Supervision & Full 3-Process + Python Parquet Flywheel E2E — requires Human Safety Review R3 before merge/hardware)
- **Base -> Branch:** `68757af8def6ed1e84c90ef8c7c9f63f5a556732` -> `e6/hmi-flywheel-e2e`
- **Worktree:** `debug_output/E6-DATA-FLYWHEEL-B10-V4/u5-hmi-flywheel-wt/repo-hmi`

## Goal
1. Add SmartPAD WPF **DATA PLANE & AI MODEL ROLLOUT** supervision (`F058`, `F073`, `F075`, `0` NuGet beyond BCL, `0` core/perception/PInvoke/unsafe leaks):
   - Anti-false-safe (`F058`): when disconnected/stale/unconfigured/`_dataplanePollFailed`, display `DATA PLANE: UNKNOWN | MODEL: UNKNOWN | DISK: UNKNOWN` and disable `Promote Canary` / `Rollback Model` (`IsEnabled="False"` by default in XAML, verified in `--sta-smoke`).
   - Show explicit `DISK WARNING` (`BrushWarn`/`BrushDanger`) when disk usage `> 80%`.
   - Require operator confirmation (`OperatorModelRolloutConfirmed`) + `IsSystemSafeReady` + `IDLE` + call `_jog.EndJogHold(...)` before `PromoteCanaryModel` / `RollbackModel`, and clear confirmation state fail-closed on disconnect/fault/after execution.
2. Verify **full closed-loop Data Flywheel E2E** (3 live processes `RobotHmi` <-> `robotcontroller_daemon.exe` <-> `robotperception_daemon.exe` + Python `flywheel/cli.py`):
   - Execute calibrated scan-to-weld session with operator intervention (`reject` + speed override + `accept` -> `AUTO` `COMPLETED`) -> stop daemons cleanly -> verify all 6 streams (`D1` `joint_states.jsonl`, `D3`, `D7`, `D8`, `D9`, `D10` + `meta.json` + `summary.json` + `dataplane_health.json`) -> invoke `flywheel/cli.py build-dataset` (ZSTD Parquet + `dataset_manifest.json`) -> invoke `flywheel/cli.py evaluate-candidate` (`validation_report.json` SHA-256) -> register canary & `Promote` + `Rollback` live via HMI -> verify new `model_version`/`model_sha256` stamped in `D9` -> verify `F068` manual fallback remains intact.

## Files Allowed (6 files — narrow WPF/XAML exception, `<= 800` diff lines, `0` NuGet)
1. `src/RobotHmi.Protocol/IpcContractsDto.cs`
2. `src/RobotHmi.Protocol/DataFlywheelModel.cs` (new, `< 100` lines)
3. `src/RobotHmi.Protocol/PendantViewModel.cs`
4. `src/RobotHmi.App/MainWindow.xaml`
5. `src/RobotHmi.App/MainWindow.xaml.cs`
6. `tests/RobotHmi.Tests/CrossProcessDaemonE2eTests.cs`

## Verification & Done Criteria
- TDD RED logged (`u5_tdd_red.log`).
- Clean `-warnaserror --no-incremental` build (`0 Warning(s), 0 Error(s)`), `STA_WPF_SMOKE_PASS`, full U8+U9+E4+E5+E6 3-proc + Python Parquet/Evaluator E2E PASS.
- `0` core/perception/PInvoke/unsafe/NuGet leaks across all repo-hmi files, `./scripts/gate_local.sh --strict` PASS, dual read-only review `0 BLOCKER / 0 MAJOR`, re-verify before local commit.

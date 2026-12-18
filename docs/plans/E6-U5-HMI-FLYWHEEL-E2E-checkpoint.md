# Checkpoint: E6-U5-HMI-FLYWHEEL-E2E

- **Batch:** `E6-DATA-FLYWHEEL-B10-V4` (Antigravity V4 / `AGENTS.md` post-`ORCH-11`)
- **Risk Tier:** `R3` (`repo-hmi`, SmartPAD Data Plane/Model Rollout Supervision & Full 3-Process + Python Parquet Flywheel E2E — **requires Human Safety Review R3 before merge/hardware**)
- **Worktree:** `debug_output/E6-DATA-FLYWHEEL-B10-V4/u5-hmi-flywheel-wt/repo-hmi`
- **Branch -> Commit:** `e6/hmi-flywheel-e2e` @ **`f1a593a06329f1eab8c5868ff6c2c3f3d984fc3a`**
- **Parent Commit:** `68757af8def6ed1e84c90ef8c7c9f63f5a556732` (`e5/hmi-scan-calib-e2e`, `E5-U5`)
- **Status:** **COMMITTED_ISOLATED_VERIFIED_PENDING_HUMAN_R3** (`dirty=0`, `0` deleted files, `0` NuGet beyond BCL, `0` root repo edits)

## Scope & Files Changed (6 files — narrow WPF/XAML exception, `+560/-12 = 572 <= 800`, 0 NuGet)
1. `src/RobotHmi.Protocol/DataFlywheelModel.cs` (new, `66 < 100` lines) — `DataFlywheelFormatter` (`F058` anti-false-safe `DATA PLANE: UNKNOWN | MODEL: UNKNOWN | DISK: UNKNOWN`, `"D10 LOG UNPROTECTED"` priority alert, `IsDiskWarning` for `> 80%` / `DISK_WARNING` / shedding / invalid probe, `IsValidSha256`, `IsValidPromoteThresholds`).
2. `src/RobotHmi.Protocol/IpcContractsDto.cs` (`+62/-0`) — `DataPlaneStateDto`, `ModelRegistryStateDto`, and fail-closed `TryReadDataPlaneState` / `TryReadModelRegistry` rejecting all contradictory flag combinations (`>80%` without warning, shedding without warning, non-null canary/previous when flag false, `registry_synced == false` with canary/previous, invalid SHA-256).
3. `src/RobotHmi.Protocol/PendantViewModel.cs` (`+121/-2`) — polls `GET_DATAPLANE_STATE` with fail-closed `_dataplanePollFailed`; `IsModelRolloutGateReady` requires `IsSystemSafeReady && !_dataplanePollFailed && _isHomed && !_jog.IsJogActive && IDLE && WeldState == IDLE`; single-use `OperatorModelRolloutConfirmed` cleared fail-closed on stale blackout, disconnect, mode switch, fault, `SelectRobotModel`/`SelectActiveTool`, `RefreshModelRegistry`, revision/SHA drift, and post-execution; calls `_jog.EndJogHold` before `PromoteCanaryModel` / `RollbackModel`.
4. `src/RobotHmi.App/MainWindow.xaml` (`+20/-2`) — `DATA PLANE & MODEL ROLLOUT` supervision card (`SmartPAD E6`, `TextWrapping="Wrap"`, `IsEnabled="False"` by default for `RefreshRegistryBtn`, `ModelRolloutCheckBox`, `PromoteCanaryBtn`, `RollbackModelBtn`).
5. `src/RobotHmi.App/MainWindow.xaml.cs` (`+25/-2`) — `BrushDanger`/`BrushWarn`/`BrushSafe` status mapping (`!SafetyLoggingProtected` -> `BrushDanger`), rollout button handlers, and extended `--sta-smoke` verifying disconnected & post-disconnect `UNKNOWN` masking and disabled buttons.
6. `tests/RobotHmi.Tests/CrossProcessDaemonE2eTests.cs` (`+278/-6`) — unit/negative/fuzz invariants + full closed-loop 3-process + Python `flywheel/cli.py` E2E (`RobotHmi` <-> U4 `robotcontroller_daemon.exe` <-> U3 `robotperception_daemon.exe` <-> Python `build-dataset` & `evaluate-candidate` ZSTD Parquet + negative `rc=2` & `REGISTER_CANARY_MODEL` refusal + positive `rc=0` holdout report -> live HMI `PromoteCanaryModel` + stale proposal invalidation + D9 exact Python `manifest_sha256` stamp -> live HMI `RollbackModel` + D9 revert + D7 audit + `F068` manual fallback).

## Verification Evidence
- **TDD RED:** `debug_output/E6-DATA-FLYWHEEL-B10-V4/u5_tdd_red.log` (`45 Error(s)`, missing E6 protocol types/methods).
- **Clean Build (`-warnaserror --no-incremental`):** `debug_output/E6-DATA-FLYWHEEL-B10-V4/u5_clean_build.log` — `0 Warning(s), 0 Error(s)`.
- **Full Closed-Loop E2E + STA WPF Smoke:** `debug_output/E6-DATA-FLYWHEEL-B10-V4/u5_e2e_test.log`:
  - `[E3U8_CODEC_1000_US] elapsed_us=3420.6`
  - `[E3U9_INTERLOCK_TIMING_US] p50_us=0.100 p99_us=1.300 keepalives=2000`
  - `[STA_WPF_SMOKE_PASS]`
  - `[E4U6_E2E_POLL_MS] p50_ms=4.76 p99_ms=5.60`
  - `[E6U5_D1_MODE] host_disk_pct=91.08 real_d1_shedding=true dropped=13611` (real host disk `> 90%` verified live shedding + D10 preserved; D1-synced copy fed into `flywheel/cli.py build-dataset` -> ZSTD Parquet -> `evaluate-candidate` -> live Phase 2 canary promote/rollback with `ExitCode == 0` on both daemons).
  - `[E6-U5] ALL WPF STA, UNICODE/RECOVERY, WELD, E5 & CLOSED-LOOP DATA FLYWHEEL E2E TESTS PASSED`
- **Budget, 0-NuGet & Leak Check:** `debug_output/E6-DATA-FLYWHEEL-B10-V4/u5_checks.json` — `6` files, `572 <= 800` diff lines, `DataFlywheelModel.cs = 66 < 100`, `0` leaks / `0` NuGet across `16` source files.
- **Strict Local Gate:** `debug_output/E6-DATA-FLYWHEEL-B10-V4/u5_gate_strict.log` — Protected checksums `9/9 PASS`, `2/2 + 10/10 + 4/4` CTest, `LOCAL_GATE: PASS`.
- **Dual Read-Only Review (Round 2):**
  - `brand-spec-reviewer` (`4ce696fa-2d83-4b18-becd-a8149b6ff186`): **PASS** (`0 BLOCKER / 0 MAJOR / 0 MINOR`).
  - `brand-code-reviewer` (`18638af2-801c-4f51-8b9a-5c0e09a41a19`): **PASS** (`0 BLOCKER / 0 MAJOR / 0 MINOR`).

## Pending Gates
- `PENDING_HUMAN_SAFETY_REVIEW_R3_E6_B10` (mandatory human safety review before merge/hardware) and `PENDING_LINUX_HW`.

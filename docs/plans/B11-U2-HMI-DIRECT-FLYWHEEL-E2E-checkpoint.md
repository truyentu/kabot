# Checkpoint: B11-U2-HMI-DIRECT-FLYWHEEL-E2E

- **Batch / Milestone:** `B11-CONSOLIDATION-DEBT-V4` (Direct raw 5-stream `< 1 ms` Flywheel CLI E2E + deterministic 95% D1 shedding)
- **Risk Tier:** `R2` (`repo-hmi` E2E test verification; 0 production HMI safety gate weakening, 0 NuGet)
- **Workflow:** Antigravity V4 (`AGENTS.md` sau `ORCH-11`)
- **Date:** 2026-11-24
- **Repo / Worktree:** `debug_output/B11-CONSOLIDATION-DEBT-V4/u2-hmi-direct-fw-wt/repo-hmi`
- **Branch:** `e6/hmi-direct-flywheel-e2e`
- **Parent Commit:** `f1a593a06329f1eab8c5868ff6c2c3f3d984fc3a` (`e6/hmi-flywheel-e2e`)
- **Local Commit:** `49115ce5fd346839c51dfc6f96e948c048e2b885`

## Summary of Changes (`1` file, `+76/-36 = 112 <= 800`, `0` NuGet)
- `tests/RobotHmi.Tests/CrossProcessDaemonE2eTests.cs`:
  - Removed all D1 synthesis (`fw_sess_synced`, synthetic `joint_states.jsonl`) completely.
  - Phase 1 runs `robotcontroller_daemon.exe` (`B11-U1` @ `fd4adeae`) with `--initial-model`, `--d1-decimation-stride 1`, and atomic `sim_disk_probe` at 50% (`107374182400 53687091200`), verifying `disk_usage_pct in [49.5, 50.5]`, `d1_records_decimated == 0`, `dropped_d1_records == 0`, and feeding the **untouched raw session directory directly** into `python -m flywheel.cli build-dataset --max-sync-skew-ns 1000000` (strict `< 1 ms`), asserting `compression == "zstd"`, `0 <= max_observed_sync_skew_ns < 1_000_000`, and all 7 stream `row_counts > 0`.
  - Phase 2 verifies healthy 50% badge (`"DATA OK | DISK 50%"`), live HMI 2-step canary promote (`0.1.0 -> 0.2.0`), D9 Python `manifest_sha256` verification, live HMI 2-step rollback (`0.2.0 -> 0.1.0`), and then **deterministic causal `> 90%` (95%) D1 shedding independent of host `C:` fullness**: waits for `D1SheddingActive && DroppedD1Records > 0 && DataPlaneBadgeText == "DISK WARNING 95% (D1 SHED)"` FIRST, snapshots `(safeBefore, d1WrittenAtShed, droppedAtShed)`, triggers `estop_assert`, confirms `SafetyEvents > safeBefore && DroppedD1Records > droppedAtShed && D1RecordsWritten == d1WrittenAtShed`, completes 2-step Ack under active shedding, and verifies `dataplane_health.json`, `safety_events.jsonl`, and `critical_safety.jsonl` preserve `E_STOP` 100%.

## Verification Evidence (Round 2 — Post Final Edit)
- **Clean Build (`-warnaserror --no-incremental`):** `debug_output/B11-CONSOLIDATION-DEBT-V4/u2_clean_build.log` (`RC=0`, `0 Warning(s), 0 Error(s)`).
- **Full 3-Process + Direct Python Flywheel CLI E2E:** `debug_output/B11-CONSOLIDATION-DEBT-V4/u2_e2e_test.log` (`RC=0`):
  - `[STA_WPF_SMOKE_PASS]`
  - `[E4U6_E2E_POLL_MS] p50_ms=6.04 p99_ms=8.16`
  - `[E6U5_D1_MODE] direct_raw_d1_written=139751 disk_pct=50.00`
  - `[B11U2_DIRECT_FLYWHEEL] joints=139751 weld=11164 d7=82 d8=3853 d10=5 d9=3 interventions=19 max_skew_ns=0`
  - `[B11U2_SHED_CHECK] disk_pct=95.00 dropped_d1=345 d10_protected=true`
  - `[E6-U5] ALL WPF STA, UNICODE/RECOVERY, WELD, E5 & CLOSED-LOOP DATA FLYWHEEL E2E TESTS PASSED`
- **Static / Leak / NuGet Checks:** `debug_output/B11-CONSOLIDATION-DEBT-V4/u2_checks.json` — `1` file, `112 <= 800`, `0` leaks (`F059`), `0` NuGet.
- **Strict Gate:** `debug_output/B11-CONSOLIDATION-DEBT-V4/u2_gate_strict.log` — `Protected checksums: 9/9 PASS`, `LOCAL_GATE: PASS`.
- **Dual Read-Only Review:**
  - `brand-spec-reviewer` (`43a6e8fe`): Round 1 FAIL (`MAJOR-1` causal ordering) -> Round 2 **PASS (`0 BLOCKER / 0 MAJOR / 0 MINOR`)**.
  - `brand-code-reviewer` (`f9e0604e`): Round 1 PASS (`2 MINOR`) -> Round 2 **PASS (`0 BLOCKER / 0 MAJOR / 0 MINOR`)**.
- **Post-Commit Hygiene:** `dirty=[]`, parent `f1a593a06329f1eab8c5868ff6c2c3f3d984fc3a`, 6 root repos untouched prior to `B11-U4`.

## Limitations & Gates
- `PENDING_LINUX_HW` retained; Windows/.NET 8 simulation stack only.

# Checkpoint: B11-U1-APP-D3-CLOCK-SYNC

- **Batch / Milestone:** `B11-CONSOLIDATION-DEBT-V4` (`E6-DEBT-01` closure)
- **Risk Tier:** `R3` (Controller daemon host, `WeldWorkflowCoordinator`, `SessionEventLogger`, data-plane clock sync & deterministic simulation disk probe)
- **Workflow:** Antigravity V4 (`AGENTS.md` sau `ORCH-11`)
- **Date:** 2026-11-24
- **Repo / Worktree:** `debug_output/B11-CONSOLIDATION-DEBT-V4/u1-app-d3-sync-wt/repo-controller-app`
- **Branch:** `e6/app-d3-clock-sync`
- **Parent Commit:** `d591cfc152f92d2e2427fe7b043f6b8c4d6e426d` (`e6/app-daemon-flywheel-ipc`)
- **Local Commit:** `fd4adeae72be53398c182d11f776080da0fdb4bd`

## Summary of Changes (8 files, `+723/-38 = 761 <= 800`, `0` CMakeLists edits)
1. `include/robotcontroller/dataplane/SessionEventLogger.hpp` (`98 < 100` lines) & `src/dataplane/SessionEventLogger.cpp`:
   - Added bounded monotonic event timestamp ring (`std::array<uint64_t, 16>`) with `DrainRecentEventTs(uint64_t*, std::size_t)` (null/zero-cap safe; reset on both `OpenSession()` and `CloseSession()`; `LogSafetyEvent` pushes only when `is_open_` after `safety_events.jsonl` write succeeds).
2. `include/robotcontroller/ipc/WeldWorkflowCoordinator.hpp` (`57 < 100` lines) & `src/ipc/WeldWorkflowCoordinator.cpp`:
   - Separated deterministic simulation physics clock (`sim_now_ns` for `WeldProcessController` timers & `100 Hz` `D3` cadence, overflow-safe `sim_now_ns >= last_d3_sim_ns_`) from `CLOCK_MONOTONIC` `D3` `weld_process.jsonl` record timestamps (`log_ts_hint_ns` / `logger_->NowNs()`).
   - Updated `last_d3_sim_ns_` / `last_d3_mono_ns_` only after `AppendRecord == OK`; added `IsD3LogFaulted()` & `LastD3LogTsNs()`.
3. `include/robotcontroller/ipc/ControllerDaemonHost.hpp` (`93 < 100` lines) & `src/ipc/ControllerDaemonHost.cpp`:
   - Added `initial_model_id` (validated via `IsSafeIpcId` + regular `.yaml`), `d1_decimation_stride` validation (`1..1000`), `AppendD1Sample`, and `SyncD1WithRecentEvents`.
   - Synchronized `D1` (`joint_states.jsonl`) to `< 1 ms` with `D3/D7/D8/D10` across `StepControllerCycle`, `PollOnce`, and `ShutdownOnOwnerThread` (with `--d1-decimation-stride 1` for full-rate event alignment).
   - Preserved `STOPPING_HOLD` deceleration loop to completion on shutdown without early break on D1/D3 logger error while propagating `IsD3LogFaulted()`; reset HW pins prior to `SELECT_ROBOT_MODEL` and preserved `verd < 2u -> 2u` on `FAULT_LATCHED`.
4. `apps/robotcontroller_daemon_main.cpp`:
   - Added CLI flags `--initial-model <id>` and `--d1-decimation-stride <1..1000>`.
   - Added simulation-only `SimPinDiskProbe` (bound only when `--sim-pin-dir` is passed; uses `std::filesystem::symlink_status` checking `file_type::not_found` before `ec` to fall back cleanly to real `DefaultDiskSpaceProbe`, rejects symlinks/non-regular/NUL/trailing bytes via `peek() == EOF` & `std::locale::classic()`, keeps `80%/90%` `DiskHealthMonitor` thresholds immutable).
5. `tests/test_d3_clock_sync.cpp` (`527` lines, auto-discovered):
   - 4-group `R3` safety verification: Unit/Integration (5-stream `D1+D3+D7+D8+D10 < 1 ms` including mid-weld shutdown, `DrainRecentEventTs` reset, corrupt YAML, `stride=1001`, subprocess real OS probe fallback + atomic `sim_disk_probe` 50%/95%/4 corrupt fail-closed cases), Property (`120 × 12 = 1440` live-stepped cycles, `ack_ok=3`, `saw_live_cmd && saw_dry_cmd`, `!arc_enable_cmd` invariant), Fuzz (`200` iterations on `log_ts_hint_ns` & bad configs), and Timing.

## Verification Evidence (Round 2 — Post Final Edit)
- **TDD RED:** `debug_output/B11-CONSOLIDATION-DEBT-V4/u1_tdd_red.log` (`BUILD_RC=1`, `C2039: initial_model_id`, `C2660: StepWeldCycle`).
- **Clean Build (MSVC Release `/W4 /WX`):** `debug_output/B11-CONSOLIDATION-DEBT-V4/u1_clean_build.log` (`RC=0`, `0` warnings/errors).
- **Full CTest:** `debug_output/B11-CONSOLIDATION-DEBT-V4/u1_ctest.log` — **`17/17 PASS` (`64.09 s`)**.
- **Verbose R3 Test:** `debug_output/B11-CONSOLIDATION-DEBT-V4/u1_d3_sync_verbose.log` — `3/3 PASSED`, `[B11U1_5STREAM_SKEW_NS] d3_max=0 d7_max=0 d8_max=0 d10_max=0`, `[B11U1_D3_SYNC_TIMING_US] count=1440 ack_ok=3 p50=0.2 p99=1842`.
- **Static & Scope Checks:** `debug_output/B11-CONSOLIDATION-DEBT-V4/u1_checks.json` — `8` files, `total_diff=761 <= 800`, headers `98/57/93 < 100`, `0` core/hardware src leaks.
- **Strict Gate:** `debug_output/B11-CONSOLIDATION-DEBT-V4/u1_gate_strict.log` — `Protected checksums: 9/9 PASS`, `LOCAL_GATE: PASS`.
- **Dual Read-Only Review:**
  - `brand-spec-reviewer` (`32ad566d`): Round 1 FAIL -> Round 2 **PASS (`0 BLOCKER / 0 MAJOR / 0 MINOR`)**.
  - `brand-code-reviewer` (`5c5f906b`): Round 1 FAIL -> Round 2 **PASS (`0 BLOCKER / 0 MAJOR / 0 MINOR`)**.
- **Post-Commit Hygiene:** `dirty=[]`, parent `d591cfc152f92d2e2427fe7b043f6b8c4d6e426d`, all 6 root repos unchanged.

## Limitations & Gates
- `PENDING_LINUX_HW` retained (Windows MSVC Release only; subprocess test path on POSIX uses `GTEST_SKIP()`).
- Full-rate `< 1 ms` `D1` alignment on every event uses `--d1-decimation-stride 1`.
- **Mandatory Human Safety Review (`R3`) required before production/hardware use.**

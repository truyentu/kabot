# Checkpoint: E6-U4-APP-DAEMON-FLYWHEEL-IPC

- **Batch:** `E6-DATA-FLYWHEEL-B10-V4` (Antigravity V4 / `AGENTS.md` post-`ORCH-11`)
- **Risk Tier:** `R3` (`repo-controller-app`, Non-RT Daemon D1 Capture & Safety-Gated Model Rollout IPC — **requires Human Safety Review R3 before merge/hardware**)
- **Worktree:** `debug_output/E6-DATA-FLYWHEEL-B10-V4/u4-app-ipc-wt/repo-controller-app`
- **Branch -> Commit:** `e6/app-daemon-flywheel-ipc` @ **`d591cfc152f92d2e2427fe7b043f6b8c4d6e426d`**
- **Parent Commit:** `b1d1b731b1c32869fa980e60d002b81c5b3f19c3` (`e6/app-d1-disk-guard`, `E6-U1`)
- **Status:** **COMMITTED_ISOLATED_VERIFIED_PENDING_HUMAN_R3** (`dirty=0`, `0` deleted files, `0` CMake edits, `0` root repo edits)

## Scope & Files Changed (7 files — narrow approved exception, `+775/-7 = 782 <= 800`, 0 CMake edits)
1. `include/robotcontroller/ipc/FlywheelIpcCoordinator.hpp` (new, `52 < 100` lines)
2. `src/ipc/FlywheelIpcCoordinator.cpp` (new, `284` lines) — implements `GET_DATAPLANE_STATE`, `GET_MODEL_REGISTRY`, `PROMOTE_CANARY_MODEL`, `ROLLBACK_MODEL` on `ipc/1.0`; single wall-clock budget `<= 450 ms < 500 ms` across `send + recv` (`F068`); fail-closed `operator_confirmed == true`, `configured`, `IDLE`, no active job/jog/weld, no `FAULT_LATCHED`/E-stop/drive fault, fail-closed `logger_ != nullptr && logger_->IsOpen()` D7 audit (`LOG_ERROR`), immediate invalidation of pending & accepted scan proposals (`SET_WELD_RECIPE` + `LOAD_JOB`) & cache reset on both `IO_ERROR` ambiguity and `MODEL_PROMOTED`/`MODEL_ROLLED_BACK` before `UpdateRegistryCache`; `safety_logging_protected = false` when `!sess_open`.
3. `include/robotcontroller/ipc/IpcEnvelope.hpp` (`+3/-0`, `72 < 100` lines)
4. `src/ipc/IpcDispatcher.cpp` (`+5/-0`, `498 <= 500` lines)
5. `include/robotcontroller/ipc/ControllerDaemonHost.hpp` (`+8/-1`, `90 < 100` lines) — adds `d1_decimation_stride`, injectable `DiskSpaceProbeFn` (defaults `nullptr -> DefaultDiskSpaceProbe`), and `d1_logger_`/`flywheel_coord_` ownership.
6. `src/ipc/ControllerDaemonHost.cpp` (`+59/-6`) — wires `JointStateLogger` + `DiskHealthMonitor` + staged `dataplane_health.json` into coordinator lifecycle; enforces non-false-safe `safety_verdict >= RT_VERDICT_REJECT (2)` and `runner_->LastViolationCode()` fallback while `FAULT_LATCHED`; syncs D1 timestamps on `StepControllerCycle` (`pre_step_ts`) and post-`PollOnce`.
7. `tests/test_flywheel_daemon_ipc.cpp` (new, `371` lines) — 4-group R3 tests: Unit/Integration (invalid config, unconfigured, active job `BUSY`, active jog `BUSY`, accepted scan proposal invalidation on both promote & rollback, E-stop + release-before-ACK D1 fault label + drive fault `FAULT_LATCHED`, malformed perception replies, hang `< 500 ms` + invalidation, disk 95% full D1 shedding + D10/`critical_safety.jsonl` preserved, absent session logger `LOG_ERROR`), Property (100 RNG state transitions), Fuzz (200 RNG mutated requests across all 4 commands), Timing (200 RTT), and strict `< 1 ms` cross-stream monotonic sync audit across D10/D7/D8.

## Verification Evidence
- **TDD RED:** `debug_output/E6-DATA-FLYWHEEL-B10-V4/u4_tdd_red.log` (`C1083` missing `FlywheelIpcCoordinator.hpp`).
- **Clean MSVC Release Build (`/W4 /WX`):** `debug_output/E6-DATA-FLYWHEEL-B10-V4/u4_clean_build.log` — `0` warnings, `0` errors.
- **CTest (16/16 PASS):** `debug_output/E6-DATA-FLYWHEEL-B10-V4/u4_ctest.log` (`16/16` PASS; `test_flywheel_daemon_ipc = 2.77 s`, `test_scan_to_weld_ipc = 9.89 s`).
- **Timing & Sync Audit:** `debug_output/E6-DATA-FLYWHEEL-B10-V4/u4_timing.log` — `2/2` PASS; `[E6U4_DATAPLANE_RTT_US] p50=1156.6 p99=3689.4`; `[E6U4_SYNC_SKEW_NS] d10_max=27700 d7_fw_max=1300 d7_p50=161900 d8_p95=652700 d8_max=4514100` (all strict `< 1_000_000 ns` assertions PASS; Windows Non-RT NTFS flush tail logged transparently).
- **Budget, Headers & Leak Check:** `debug_output/E6-DATA-FLYWHEEL-B10-V4/u4_checks.json` — `7` files, `782 <= 800` diff lines, headers `52/72/90 < 100`, `IpcDispatcher.cpp = 498 <= 500`, `leak_count: 0`.
- **Strict Local Gate:** `debug_output/E6-DATA-FLYWHEEL-B10-V4/u4_gate_strict.log` — Protected checksums `9/9 PASS`, `2/2 + 10/10 + 4/4` CTest, `LOCAL_GATE: PASS`.
- **Dual Read-Only Review (Round 2):**
  - `brand-spec-reviewer` (`354d1e54-3c18-4eb0-8cdb-28400821d593`): **PASS** (`0 BLOCKER / 0 MAJOR / 1 MINOR`).
  - `brand-code-reviewer` (`2f5d4a22-4542-491c-a85a-c63e66fbe830`): **PASS** (`0 BLOCKER / 0 MAJOR / 0 MINOR`).

## Explicit Limits, Debt & Safety Gates
- **Debt logged (`E6-DEBT-01` in `DEBT.md`):** `WeldWorkflowCoordinator::AdvanceWeldClockNs()` (outside U4's 7 allowed files) still stamps `D3` `weld_process.jsonl` from `runner_.CurrentTimeNs()` (`sim_now_ns_`) rather than `logger_->NowNs()` (`CLOCK_MONOTONIC`). Therefore U4 explicitly verifies `CLOCK_MONOTONIC` `< 1 ms` sync in-daemon for `D1/D7/D8/D10` only (D3 unit sync verified in `E6-U1`; unifying `D3` daemon clock is tracked as `E6-DEBT-01`).
- **Pending Gates:** `PENDING_HUMAN_SAFETY_REVIEW_R3_E6_B10` (mandatory human safety review before merge/hardware) and `PENDING_LINUX_HW`.

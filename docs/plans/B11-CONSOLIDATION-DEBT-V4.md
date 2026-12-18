# Plan: B11-CONSOLIDATION-DEBT-V4 (Phương án A)

- **Workflow:** Antigravity V4 (`AGENTS.md` sau `ORCH-11`)
- **Date:** 2026-11-24
- **Prior Sign-off Recorded:** Batch B10 (`E6-DATA-FLYWHEEL-B10-V4`) Human Safety Review `R3` signed-off by user for Simulation / Non-RT Data Plane, Offline Parquet Flywheel & Safe Model Rollout E6 (`d591cfc1`, `f1a593a0`; companion `R2`: `b1d1b731`, `363d97ac`, `254696ab`). `PENDING_LINUX_HW` retained; no push; no real hardware.
- **Approved Disk Reclamation:** Exact 27 intermediate `build/` dirs in `debug_output/E1..E5` removed (`E:` reclaimed to `15.25 GB` free, `87.21%`); 100% `.audit/`, 9/9 sealed files, `verification.json`, logs, checkpoints, `U3` binary and B10 preserved.

## Units & Execution Order

1. **`B11-U3-CORE-TIMING-DIAG` (`R1`, read-only diagnostic — `STRUCT-DEBT-02`)**
   - Run `>= 10` (12) iterations of `test_safety_coverage.exe` from `e5d1187d` (`E4-WELD-B8-V4/u1-core-unicode-wt`) with host CPU load telemetry.
   - Save raw distribution (`p50/p99/p999/max`, pass/fail count) to `debug_output/B11-CONSOLIDATION-DEBT-V4/timing_diag.json`. No code edits, no threshold relaxation (`50 µs` unchanged).

2. **`B11-U1-APP-D3-CLOCK-SYNC` (`R3`, `repo-controller-app`, isolated branch `e6/app-d3-clock-sync` from `d591cfc1`)**
   - Close `E6-DEBT-01`: separate `weld_clock_ns_` (`sim_clock_ns_` for deterministic `WeldProcessController` phase timers & 100 Hz cadence/`dt_ns`) from `CLOCK_MONOTONIC` D3 log `ts_ns` (`logger_->NowNs()` / synced `last_d1_ts_ns_` from `ControllerDaemonHost`).
   - Extract `ControllerDaemonHost::AppendD1Sample` so `D1` stays synced `< 1 ms` with `D3/D7/D8/D10` across `StepControllerCycle`, `PollOnce`, and `ShutdownOnOwnerThread`.
   - Support optional `initial_model_id` (`--initial-model`), `--d1-decimation-stride <1..1000>`, and simulation-only `sim_pin_dir/sim_disk_probe` in `apps/robotcontroller_daemon_main.cpp` (when `--sim-pin-dir` is empty or `sim_disk_probe` absent, real `DefaultDiskSpaceProbe` runs unconditionally; `80%/90%` thresholds immutable; malformed `sim_disk_probe` fails closed).
   - Files (narrow `8`-file scope within `<= 800` diff ceiling, `0` `CMakeLists.txt` edits, headers `< 100` lines):
     - `include/robotcontroller/dataplane/SessionEventLogger.hpp` (add `DrainRecentEventTs`, `< 100` lines)
     - `src/dataplane/SessionEventLogger.cpp` (track & reset recent event timestamps per session for `< 1 ms` D1 sync)
     - `include/robotcontroller/ipc/WeldWorkflowCoordinator.hpp`
     - `src/ipc/WeldWorkflowCoordinator.cpp`
     - `include/robotcontroller/ipc/ControllerDaemonHost.hpp`
     - `src/ipc/ControllerDaemonHost.cpp`
     - `apps/robotcontroller_daemon_main.cpp`
     - `tests/test_d3_clock_sync.cpp` (auto-discovered, 4-group R3 tests: Unit/Integration `D1+D3+D7+D8+D10 < 1 ms` on real daemon incl. mid-weld shutdown + CLI `sim_disk_probe`, Property with live motion stepping & recovery, Fuzz, Timing).
   - Gates: TDD RED -> clean MSVC Release `/W4 /WX` -> full CTest `17/17` PASS -> `0` core src leaks -> `./scripts/gate_local.sh --strict` PASS -> dual read-only review (`brand-spec-reviewer` + `brand-code-reviewer`) `0 BLOCKER / 0 MAJOR` -> local commit.

3. **`B11-U2-HMI-DIRECT-FLYWHEEL-E2E` (`R2`, `repo-hmi`, isolated branch `e6/hmi-direct-flywheel-e2e` from `f1a593a0`)**
   - Update `tests/RobotHmi.Tests/CrossProcessDaemonE2eTests.cs` (`1` file, `0` NuGet, `0` weakening of HMI safety gates) to verify:
     - Direct raw `D1+D3+D7+D8+D10` session from real `robotcontroller_daemon.exe` (`--initial-model`, `--d1-decimation-stride 1`, healthy `sim_disk_probe` 50%) fed **directly without synthesis** into `python -m flywheel.cli build-dataset --max-sync-skew-ns 1000000` (strict `< 1 ms`) -> ZSTD Parquet -> `evaluate-candidate` -> live HMI 2-step promote & rollback -> D9 SHA verification.
     - Deterministic `> 90%` (95%) `sim_disk_probe` D1 shedding + `"DISK WARNING 95% (D1 SHED)"` + `dropped_d1_records > 0` + 100% D10/`critical_safety.jsonl` protection independent of host `C:` fullness.
   - Gates: clean `-warnaserror --no-incremental` build -> full E2E + `--sta-smoke` PASS -> `0` leaks/NuGet -> strict gate PASS -> dual read-only review -> local commit.

4. **`B11-U4-REPO-CONSOLIDATION` (`R3` Integration — Option `(a)` approved)**
   - Create backup tag `archive/pre-b11-consolidation` at original root HEAD of all 6 root repos (`repo-contracts`, `repo-hardware`, `repo-core-kernel`, `repo-docs`, `repo-controller-app`, `repo-perception-ai`).
   - Commit clean `STRUCT-01` docs in the 4 dirty root repos (`repo-core-kernel`, `repo-docs`, `repo-controller-app`, `repo-perception-ai`).
   - Merge verified V4 branches sequentially into active root branch of each repo:
     `repo-contracts` (`be960cf7`) -> `repo-hardware` (`0c37156c`) -> `repo-core-kernel` (`e5d1187d`) -> `repo-perception-ai` (`254696ab`) -> `repo-controller-app` (HEAD `B11-U1`).
   - Clone clean `repo-hmi` (HEAD `B11-U2`) to top-level `repo-hmi/`.
   - Full system verification from consolidated root repos:
     - Rebuild & install split SDK prefixes from consolidated root repos (`contracts 0.1.0`, `hardware 0.1.0`, `core 0.2.2` KDL=ON & KDL=OFF).
     - `./scripts/gate_local.sh --strict` (now 9/9 checksums + `2/2` contracts + `19/19` core + `4/4` hardware right at root!).
     - Relocated SDK `0.2.2` consumer acceptance (`KDL=ON` & `KDL=OFF`).
     - Consolidated `repo-perception-ai` (`3/3` CTest + `18/18` pytest), `repo-controller-app` (`17/17` CTest), top-level `repo-hmi` (`--sta-smoke` + 3-process + direct Python CLI `< 1 ms` E2E).
   - Dual read-only review (`brand-spec-reviewer` & `brand-code-reviewer`) of consolidation integrity, checkpoints, `verification.json`, `CURRENT_STATE.md`, `DEBT.md`.

## Invariants
- 9/9 sealed files untouched; no push; no real hardware; `PENDING_LINUX_HW` preserved; zero unauthorized deletions.

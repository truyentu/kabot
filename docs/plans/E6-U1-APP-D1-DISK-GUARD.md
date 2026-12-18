# Plan: E6-U1-APP-D1-DISK-GUARD

- **Batch:** `E6-DATA-FLYWHEEL-B10-V4` (Antigravity V4 / `AGENTS.md`)
- **Risk:** `R2` (`repo-controller-app`, Non-RT Data Plane + `E5-DEBT-01` test runtime fix)
- **Base -> Branch:** `31cc9f78d937e7a7f0e14c29a1b6c092baece083` -> `e6/app-d1-disk-guard`
- **Worktree:** `debug_output/E6-DATA-FLYWHEEL-B10-V4/u1-app-d1-wt/repo-controller-app`

## Goal
1. Implement **D1 Joint-State Time-Series Logger (`JointStateLogger`, schema `joint-state-d1/0.1`)** per `DATA_MODEL.md §4.1` (`ts_ns` `CLOCK_MONOTONIC`, `seq`, `q[6]`, `qd[6]`, `cmd_q[6]`, `safety_verdict`, `violation_code`, explicit `num_joints=6` and explicit `missing_streams`: `["force_d2","camera_d4","imu_d5","audio_d6"]`, never fabricating missing sensors).
2. Implement **Disk Headroom & Backpressure Guard (`DiskHealthMonitor`)** (`F073`, `M1_ACCEPTANCE E6–E7`): injectable `DiskSpaceProbeFn` (defaults to `std::filesystem::space`), emits `DISK_WARNING` when usage `> 80%`, sheds/drops non-safety D1 records with exact counter `dropped_d1_records` when usage `> 90%`, writes staged `dataplane_health.json` (`*.tmp -> rename`, `0` deletions), and **NEVER drops or deletes `D10` `safety_events.jsonl` / `critical_safety.jsonl`**.
3. Extend `SessionEventLogger::ApplyRetention` to archive `joint_states.jsonl` and `weld_process.jsonl` (via `rename`, `0` file deletions) while strictly preserving `safety_events.jsonl` and `critical_safety.jsonl`.
4. Close **`E5-DEBT-01`**: optimize `tests/test_scan_to_weld_ipc.cpp` so CTest finishes in `< 15 s` (well below `TIMEOUT 60`) without removing any assertion or relaxing any safety tolerance.

## Files Allowed (6 files, `<= 800` diff lines, `0` CMakeLists edits)
1. `include/robotcontroller/dataplane/JointStateLogger.hpp` (new, `< 100` lines)
2. `src/dataplane/JointStateLogger.cpp` (new)
3. `include/robotcontroller/dataplane/SessionEventLogger.hpp` (`< 100` lines)
4. `src/dataplane/SessionEventLogger.cpp`
5. `tests/test_dataplane_d1_disk_guard.cpp` (new, auto-discovered)
6. `tests/test_scan_to_weld_ipc.cpp` (close `E5-DEBT-01`)

## Verification & Done Criteria
- TDD RED logged before implementation (`u1_tdd_red.log`).
- Clean MSVC Release build `/W4 /WX` against relocated split-prefix SDKs (`robotcore_kernel 0.2.2`, `robotcontracts 0.1.0`, `robot_hardware_sim 0.1.0`), `15/15` CTest PASS (`test_scan_to_weld_ipc < 15 s`).
- D1 roundtrip + monotonic rejection, time-sync `< 1 ms` across D1/D3/D7, fake-disk `79%/81%/91%` alert & backpressure preserving 100% D10 safety events, retention `0` deletions, `0` core src leaks.
- `./scripts/gate_local.sh --strict` PASS + dual read-only review (`brand-spec-reviewer` & `brand-code-reviewer`) `0 BLOCKER / 0 MAJOR` + re-verify after final edit before local commit.

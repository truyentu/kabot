# Checkpoint: `B14-U6-APP-EXTAXIS-RTCP-IPC` (`R3` + Root Consolidation)

- **Batch:** `B14-WAVE3-EXTAXIS-RTCP-DEBT-CLOSURE-V4`
- **Risk Tier:** `R3` (`PENDING_HUMAN_SAFETY_REVIEW_R3` before real hardware; `PENDING_LINUX_HW`)
- **Repo / Unit Branch:** `repo-controller-app` / `b14/app-extaxis-rtcp-ipc`
- **Unit Commit SHA:** `ad25408dd0877a2d85130de7b6b255dae786af92` (parent `8dd94c378e6c046bd792726a8164aa5d4b793640`)
- **Consolidated Root `main` Merge SHA (`--no-ff`):** `ea331e99a42e4f7cb8dc65e2d0523ce85e71f6a7`

## 1. Delivered Scope (`8/8` Allowed Files, `+785 / -8 = 793 <= 800` Total Diff, `519 <= 800` Product Diff, `0` Deletions)
1. `include/robotcontroller/ipc/PositionerRtcpCoordinator.hpp` (`48 < 95` lines) & `src/ipc/PositionerRtcpCoordinator.cpp` (`409 <= 440` lines):
   - Intercepts `GET_ROBOT_CATALOG` (`6..8` joints), `GET_ACTIVE_ROBOT` (`8` joints), `GET_EXTERNAL_AXES` (`q_rad`, `q_deg`, `qd_rad_s`, limits, `calib_phase`, `calib_state`, `calib_corrupt` `F058` visibility, `max_verify_deviation_mm`, `rtcp_job_state`, `max_gravity_residual_deg`, `last_collision_verdict`), `JOG_JOINT` (`0..7` through 11-axis `SafetyShield`), `SET_POSITIONER_ANGLE` (`MANUAL_T1`), 3-phase calibration (`START_POSITIONER_CALIB`, `RECORD_POSITIONER_POINT`, `FINISH_POSITIONER_CALIB` persisted atomically via `PositionerCalibRegistry`), and `PLAN_RTCP_WELD_JOB` + full RTCP weld lifecycle (`START_JOB` `T1` dry-run & `AUTO` live arc, `PAUSE_JOB` with `pause_hold_active_` stationary `SET_SPEED_OVERRIDE` hold, `RESUME_JOB`, `STOP_JOB`, `WELD_ARC_STOP` inhibition, `0%` feed-hold abort preserving `speed_override == 0.0`).
2. `include/robotcontroller/ipc/ScanToWeldCoordinator.hpp` (`74 < 85` lines) & `src/ipc/ScanToWeldCoordinator.cpp` (`404 <= 440` lines):
   - Chains `PositionerRtcpCoordinator` cleanly (`0` edits to `IpcDispatcher.cpp` or `CMakeLists.txt`) and tracks 11-axis `scan_q11` / `accepted_q_` (`MaxDiff11 > 1e-6` -> `PREFLIGHT_STALE`), invalidating proposals/accepted scan jobs on positioner moves or calibration.
3. `include/robotcontroller/ipc/ControllerDaemonHost.hpp` (`95 < 98` lines) & `src/ipc/ControllerDaemonHost.cpp` (`466 <= 475` lines):
   - Wires `PositionerRtcpCoordinator` into the 1 kHz coordinator loop with `< 1 ms` `D1/D3/D7/D8/D10` timestamp synchronization and clean shutdown stop.
4. `src/adapters/WeldJobAdapter.cpp` (`370 <= 380` lines):
   - Unlocks `robot_requirements.external_axes` for rotary axes matching `safety_cfg.num_external_axes` (`num_joints == 6 + num_external_axes`), keeping `UNSUPPORTED_EXTERNAL_AXES` fail-closed on 6-axis packages, mismatched counts, or non-`rotary` types.
5. `tests/test_extaxis_rtcp_daemon_ipc.cpp` (`274 <= 300` lines):
   - 4 `R3` suites (`Unit`, `Property`, `250`-case `Fuzz`, `Timing`: `U6_EXTAXES_P50_MS=1.0995 < 5 ms`, `U6_EXTAXES_P99_MS=1.6983 < 20 ms`, `U6_PLAN_RTCP_MS=17.0949 < 50 ms`) over real `robotcontroller_daemon.exe` subprocesses.

## 2. Verification & Independent Dual Review
- **TDD Red -> Green:** `debug_output/B14-WAVE3-EXTAXIS-RTCP-DEBT-CLOSURE-V4/u6_tdd_red.log` -> `u6_test_ipc.log` (`4/4` PASS), `u6_ctest.log` (`22/22` PASS), `u6_post_merge_ctest.log` (consolidated root `22/22` PASS against relocated SDK `0.5.0`), `u6_gate_local.log` (`9/9` protected checksums PASS, `LOCAL_GATE: PASS`).
- **Dual Read-Only Subagent Review (`AGENTS.md` Rule 12):**
  - `brand-spec-reviewer` (`cc9b5d3c-286e-4200-bc29-855ef3aad819`): Round 2 **`VERDICT: PASS`** (`0 BLOCKER / 0 MAJOR / 0 MINOR / 0 NIT`).
  - `brand-code-reviewer` (`85f7d73a-eed9-4915-b9ee-7f75ba1fb576`): Round 2 **`VERDICT: PASS`** (`0 BLOCKER / 0 MAJOR / 0 MINOR / 0 NIT`).

# Plan: `CTRL-BSTEP-DEBT-01` (`R3` — Safe Smooth `#BSTEP` Under `SafetyShield`/`RtCycle`)

- **Task ID:** `CTRL-BSTEP-DEBT-01`
- **Risk Tier:** `R3` (Motion/Safety `#BSTEP` — requires 4-group R3 evidence, Dual Independent Read-Only Review `2/2 READY`, and **Human Safety Review `R3 Simulation`** before `--no-ff` merge to root `main`)
- **Date:** `2026-12-12`
- **Approved Decisions:** `D1=A` (3-layer corrected defense: exact milestone recording + Euclidean joint-arc integrator with discrete zero-overshoot Receding-Horizon Braking Envelope `K=64, v_horizon=0` + symmetric local projection prior to `AT_TRACE_START` + smooth bridge + M2-DEBT-02 exact-zero tail + pre-lease `ValidateBackwardStepPreconditions` + `IsFinalBatchPushed()` guard), `D2=A` (Phase 1 local feature commit on isolated worktree `debug_output/CTRL-BSTEP-DEBT-01/app-bstep-wt`, stop for Human Safety Review `R3 Simulation`), `D3=A` (dedicated `tests/test_ctrl_bstep_debt01_r3.cpp` auto-discovered via CMake `GLOB`, `0` edits to `CMakeLists.txt` or existing 8 test files), `D4=A` (`0` deletions, targeted build in `debug_output/CTRL-BSTEP-DEBT-01/build` to protect `E: 2.89 GiB` free)
- **Worktree / Branch:** `debug_output/CTRL-BSTEP-DEBT-01/app-bstep-wt` (`fix/ctrl-bstep-debt01-bstep-smooth`, parent `aa5d591d`)

## 1. Files Allowed (`repo-controller-app` ONLY; `PROD_DIFF <= 350 L`, `.hpp < 100 L`, `.cpp <= 500 L`)
1. `include/robotcontroller/exec/BackwardTraceRingBuffer.hpp` (`94 L -> <= 98 L`)
2. `src/exec/BackwardTraceRingBuffer.cpp` (`165 L -> <= 380 L`, `noexcept`, `0` heap/mutex/throw/I/O)
3. `include/robotcontroller/exec/BurstStepTrackerN.hpp` (`88 L -> <= 90 L`)
4. `src/exec/BurstStepTrackerN.cpp` (`285 L -> <= 310 L`, `noexcept`, `0` heap)
5. `src/exec/HybridBurstOrchestrator.cpp` (`500 L -> <= 500 L`)
6. `tests/test_ctrl_bstep_debt01_r3.cpp` (new, 4-group R3: Unit, Property, Fuzz `>= 10,000`, Timing `10,000` 11-DOF `p50 < 10 us, p99 < 50 us`)
*(Plus root plan, checkpoint, `CURRENT_STATE.md`, `DEBT.md`.)*

## 2. Verification Gates (`R3` Phase 1)
1. TDD Red -> Green deterministic proof of `RT_V_JOINT_ACC_LIMIT` reproduction before fix -> `100% PASS` (`--gtest_repeat=3`) after fix.
2. MSVC 2022 x64 Release `/W4 /WX` **`0W/0E`** linked against `debug_output/REAL-ROBOT/reloc_u1_consolidated` + vcpkg toolchain.
3. 4-group R3 `test_ctrl_bstep_debt01_r3` + all `8/8` existing C++ regression targets PASS: `test_burst_tracker_and_bstep`, `test_hybrid_burst_orchestrator_isr`, `test_ipc_v11_modules_and_compat`, `test_b24_debt01_mode_policy_r3`, `test_b24_debt01_u2a_ipc_autext_r3`, `test_b22_canary_autonomy_ipc`, `test_bounded_autonomy_8gate_r3`, `test_spline_cell_ipc_and_debt01`.
4. Live 3-Process E2E on untouched root `repo-hmi-cobot @ 60699728` using worktree `robotcontroller_daemon.exe`: **`CI-U10` `3/3` consecutive PASS** (`LEAKED_PROCESSES=0`) + `B25` (`1/1 PASS`) + `CobotSdk013` (`1/1 PASS`).
5. Root `./scripts/gate_local.sh --strict` **`LOCAL_GATE: PASS`** (`9/9` protected checksums, `4/4 + 43/43 + 8/8`).
6. Dual Independent Read-Only Review (`brand-spec-reviewer` + `brand-code-reviewer`) **`2/2 VERDICT: READY`** (`0 BLOCKER / 0 MAJOR`, re-verified after final edit) -> local commit on `fix/ctrl-bstep-debt01-bstep-smooth` (`9/9` root repos `dirty=0`) -> present for **Human Safety Review (`R3 Simulation`)**.

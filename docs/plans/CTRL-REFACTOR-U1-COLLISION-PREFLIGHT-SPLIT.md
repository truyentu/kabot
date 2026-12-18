# Plan: `CTRL-REFACTOR-U1-COLLISION-PREFLIGHT-SPLIT` (`R2` Pure Refactor + `D3=A` Disk Cleanup)

- **Task ID:** `CTRL-REFACTOR-U1-COLLISION-PREFLIGHT-SPLIT`
- **Risk Tier:** `R2` (Pure Refactor — `0` behavioral change, `0` Public API/ABI change, `0` edits to `SafetyShield.*`/`RtCycle.*`/`CMakeLists.txt`/tests; requires MSVC Release `/W4 /WX` `0W/0E`, `18/18` collision-caller regression tests + `test_real_robot_u1_debt01_r3 --gtest_repeat=3` [`CheckPoseCollisionFree p99 < 100 us`], `./scripts/gate_local.sh --strict` PASS `9/9`, and Dual Independent Read-Only Review `2/2 VERDICT: READY`)
- **Date:** `2026-12-12`
- **Approved Decisions (`D1..D5 = A`):**
  - `D1 = A`: Run `CTRL-REFACTOR-U1-COLLISION-PREFLIGHT-SPLIT` (`R2` Pure Refactor closing `REAL-ROBOT-U1-DEBT-02 #5` per `AGENTS.md #4`).
  - `D2 = A`: Share 3 common `inline` helpers (`BoundedPt`, `ValidRot3x3`, `Mul4x4`) + 2 constants (`kMaxCoordMm`, `kMaxHalfExtMm`) in private internal header `src/planning/CollisionInternal.hpp` (`<= 45 L`, inside `src/planning/`, never exposed in `include/`).
  - `D3 = A`: Clean verified `reparse_count == 0`, `100% merged=True` leaf dirs in `debug_output/` (`Group A1 + A2 + B1`: C++ `build*` + HMI `bin/`/`obj/` + superseded `REAL-ROBOT-U1-DEBT-01/build` & `v6-u4a-reloc*`), strictly excluding `cobot-dual-review-fix-wt`, `B21-DEBT01-SALTED-AUTH/build` (`rp=2`), `repo-controller-app/build/test_scratch/`, `repo-core-kernel/build-audit-baseline/`, `live_qa_ci_u1..u10`, `reloc_u1_consolidated`, `nupkg_*`, all audit `.json`, and all 40 parent NTFS junctions (`PROTECTED_MISSING == 0`).
  - `D4 = A`: Post-unit order separates Risk Tiers (`R2` `C02-SIL-U2-DEBT-01` -> `R3` `REAL-ROBOT-U1-DEBT-02 #1..#4,#6` + `CTRL-BSTEP-DEBT-02` -> `R3` `B21-DEBT-01 #2b` -> `B21-DEBT-01 #1` or Pre-HW Gate `B22-DEBT-02 #1` + `repo-core-kernel`).
  - `D5 = A`: Local commit on `debug_output/CTRL-REFACTOR-U1/app-wt` (`refactor/ctrl-collision-preflight-split`) AND `--no-ff` merge into root `repo-controller-app main` + direct root re-verification after Dual Review `2/2 READY` & `gate_local.sh --strict` PASS `9/9` (`0` push remote).

## 1. Files Allowed (`repo-controller-app` ONLY, `3` product files, raw diff `<= 560 L << 800 L`)
1. `src/planning/CollisionInternal.hpp` (new, `<= 45 L`, CRLF): `namespace robotcontroller::planning::detail` containing `kMaxCoordMm`, `kMaxHalfExtMm`, `inline BoundedPt`, `inline Mul4x4`, `inline ValidRot3x3`.
2. `src/planning/CollisionSceneAndConfigParser.cpp` (new, `<= 250 L`, CRLF, auto-discovered via `CMakeLists.txt:18`): `ValidRadiusMm`, `TrimSv`, `ParseStrictDouble`, `IsValidUtf8NoNul`, `ReqPosU64`, `QuatToRot3x3`, `ValidateCapsuleRadiiConfig`, `ParsePackageCapsuleRadiiYaml`, `LoadPackageCapsuleRadiiFromYaml`, `ToString(CollisionVerdict)`, `ParseWorldSnapshotForPlanning`.
3. `src/planning/CollisionPreflightChecker.cpp` (`570 L -> <= 380 L`, CRLF): capsule/OBB geometry & swept collision preflight (`ValidCheckConfig`, `Dist3Mm`, `SegSegDistMm`, `BuildCapsules`, `BuildArm6Capsules`, `CheckCapsulesAgainstScene`, `FindCapSlot`, `MaxCapsuleDispMm`, `CheckSweptTransition`, `CheckSweptContinuousSegment`, `SegmentToObbDistanceMm`, `CheckPoseCollisionFree{,11}`, `CheckPlansCollisionFree{,N}`, `CheckStepTrajectoryCollisionFree`).
4. Root docs: `docs/plans/CTRL-REFACTOR-U1-COLLISION-PREFLIGHT-SPLIT{,-checkpoint}.md`, `CURRENT_STATE.md`, `DEBT.md`.

## 2. Scope OUT
- `0` edits to `include/robotcontroller/planning/CollisionPreflightChecker.hpp` (`60 L`), `CMakeLists.txt`, or any test file.
- `0` behavioral changes, `0` mixing of minor fixes (`REAL-ROBOT-U1-DEBT-02 #1..#4,#6`, `CTRL-BSTEP-DEBT-02`, `C02-SIL-U2-DEBT-01`, `B21-DEBT-01`).
- `0` edits to 8 sibling code repos, `repo-docs`, 9 sealed files, `ADR-001..012`, `.audit/`; `0` push remote; preserve `PENDING_LINUX_HW`, `hardware_validated=false`, `live_arc_execution_authorized=false`.

## 3. Verification Gates (Worktree + Post-Merge Root)
1. Line bounds (`<= 380 L / <= 250 L / <= 45 L`), `PROD_DIFF <= 560 L << 800 L`, CRLF preserved, `git diff --check = 0`, `0` edits to `.hpp`/tests/`CMakeLists.txt`.
2. MSVC 2022 x64 Release `/W4 /WX` (`debug_output/REAL-ROBOT/reloc_u1_consolidated`): `0W/0E` on `robotcontroller_daemon` + all 18 collision-caller test targets.
3. `test_real_robot_u1_debt01_r3 --gtest_repeat=3` (`24/24 PASS`, `CheckPoseCollisionFree p99 < 100 us`) + `18/18` CTest suites `100% PASS`: `test_calib_and_collision`, `test_v6_u1_safety_and_dataplane`, `test_real_robot_u1_urdf6r_packages_r3`, `test_real_robot_u1_debt01_r3`, `test_ndof_plan_and_d1`, `test_continuous_weld_daemon_ipc`, `test_hybrid_burst_orchestrator_isr`, `test_scan_to_weld_ipc`, `test_multiseam_cad_zone_daemon_ipc`, `test_multiseam_weld_planner`, `test_extaxis_rtcp_daemon_ipc`, `test_workcell_6d_daemon_ipc`, `test_spline_multipass_restart`, `test_spline_cell_ipc_and_debt01`, `test_weld_daemon_ipc`, `test_c02_sil_u2_pub_joint_and_weave_guard`, `test_wave8_ops_ipc`, `test_ctrl_bstep_debt01_r3`.
4. Root `./scripts/gate_local.sh --strict` (inherited `High` priority): `LOCAL_GATE: PASS (9/9)`.
5. Dual Independent Read-Only Review (`brand-spec-reviewer` & `brand-code-reviewer`): `2/2 VERDICT: READY` (`0 BLOCKER / 0 MAJOR`) -> local commit on worktree -> `--no-ff` merge to root `repo-controller-app main` -> full root rebuild & verification (`0W/0E`, `24/24`, `18/18`, `gate_local.sh --strict` `9/9`, `9/9` root repos `dirty=0`, `WORKSPACE_LEAKED_PROCS=0`, `PROTECTED_MISSING=0`).

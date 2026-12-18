# Checkpoint: B20-U1-CORE-NDOF-KIN-TRJ

- **Trạng thái:** `DONE` (`PENDING_HUMAN_SAFETY_REVIEW_R3`, `PENDING_LINUX_HW`)
- **Date:** `2026-12-01`
- **Repo / Branch / Commit:** `repo-core-kernel` / `b20/core-ndof-kin-trj` / `2051983e302e98c989ec900356afa4e4a9c0ca27` (review fix atop `95d42267aa3b7c9bfe8dbd593251454342be9ce6`, base `3b9c03e9b7db23a32d1fcefaa72272f498e7371b`)

## 1. Files Changed & Scope Metrics
- `11` files (`<= 11`), `PROD_DIFF = 771` (`<= 800`), `NdofKinematics.hpp = 97` lines (`< 100`), all `.cpp <= 363` lines (`<= 500`), `0` edits to `CMakeLists.txt` & `SafetyConfig.hpp`.
- Touched files:
  - `include/robotcore/kinematics/KinematicsTypes.hpp` (`+4/-4`, lines 171-174 unit comments)
  - `include/robotcore/kinematics/NdofKinematics.hpp` (`97` lines)
  - `src/kinematics/NdofKinematics.cpp` (`192` lines)
  - `src/kinematics/NdofSolverInternal.hpp` (`17` lines)
  - `src/kinematics/NdofSolverInternal.cpp` (`357` lines)
  - `include/robotcore/trajectory/JointPtpN.hpp` (`+3/-3`)
  - `src/trajectory/JointPtpN.cpp` (`+15/-2`)
  - `include/robotcore/trajectory/JointSplinePlannerN.hpp` (`+3/-3`)
  - `src/trajectory/JointSplinePlannerN.cpp` (`+30/-18`)
  - `src/rt/RtTrajectoryTrackerN.cpp` (`+11/-2`, `0` prohibited RT tokens)
  - `tests/test_safety_ndof_kinematics_and_traj.cpp` (`420` lines)

## 2. Verification Evidence
- `test_safety_ndof_kinematics_and_traj`: `5/5 PASS` (`Unit`, `Property`, `Fuzz 10,000`, `Timing`: `sigma_min_us p50=3.2 p99=5.4 < 15.0`, `qp11_us p50=7.0 p99=12.9 < 35.0`).
- Worktree CTest (`build-u1`, MSVC Release): `34/34 PASS` (`u1_ctest.log`).
- `./scripts/gate_local.sh --strict`: `PASS` (`9/9` protected checksums, `2/2` contracts, `33/33` root core, `4/4` hardware; `u1_gate_local.log`).
- Subagent Review Note: Native `spawn_agent` tool is unavailable inside this worker subagent session; executed sequential spec + code audit verifying all `ADR-009` unit, ABI (`sizeof(SafetyConfig)==792`, `sizeof(RtCommandV1)==256`, `sizeof(RtFeedbackV1)==320`), zero-heap (`#define EIGEN_NO_MALLOC`), and RT token invariants (`0` violations). Branch `b20/core-ndof-kin-trj` preserved for independent review.

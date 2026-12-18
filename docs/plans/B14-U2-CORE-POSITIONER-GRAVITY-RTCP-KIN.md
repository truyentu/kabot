# Plan: B14-U2-CORE-POSITIONER-GRAVITY-RTCP-KIN

- **Batch:** `B14-WAVE3-EXTAXIS-RTCP-DEBT-CLOSURE-V4`
- **Last updated:** `2026-11-25`
- **Risk Tier:** `R3` (Core kinematics touching RTCP / multi-axis geometry)
- **Target Repo / Branch:** `repo-core-kernel` / `b14/core-positioner-rtcp-kin` (stacked on `b14/core-m2-debt02-extaxis`)
- **Status:** `DONE`

## 1. Goal & First-Principles Fixes over Legacy `Robot_controller`
Clean-room POD 0-heap implementation of 2-axis positioner kinematics, analytical $6 \times 2$ geometric Jacobian, closed-form PA/1G downhand gravity-alignment IK + $2 \times 2$ DLS orientation solver, velocity-clamped step solver, and closed-loop RTCP $SE(3)$ frame transforms (`Workpiece <-> RobotBase`).

Fixes 4 concrete defects verified in read-only legacy `Robot_controller`:
1. **Constructor overwrite bug (`PositionerKinematics.cpp:11-27`):** Legacy constructor overwrote caller-supplied `e1Joint`/`e2Joint`/`faceplateOffset` with hardcoded D500 values whenever `useUrdfChain == true`, and omitted `faceplate_rpy`. Fixed via explicit stateless POD `PositionerConfigPod` supporting full `base_xyz_mm`/`base_rpy_rad`, `e1`/`e2` (`origin_xyz_mm`, `origin_rpy_rad`, unit `axis`), `faceplate_xyz_mm`/`faceplate_rpy_rad`, and `workpiece_mount` $SE(3)$ in both `URDF_CHAIN` and `PASHKEVICH` modes.
2. **Mixed-unit finite-difference Jacobian (`PositionerKinematics.cpp:147-184`):** Legacy perturbed by `de = 0.001 deg` (`mm/deg` and `rad/deg`), distorting DLS $\lambda^2 I$ damping against `rad` orientation error. Fixed via exact analytical $6 \times 2$ geometric Jacobian $J_i = [\omega_i \times (p_{\text{fp}} - o_i);\; \omega_i]$ in SI (`mm/rad` rows `0..2`, `rad/rad` rows `3..5`).
3. **Pashkevich-hardcoded `solveAnalytical` (`PositionerInverseKinematics.cpp:55-107`) & heap grid (`GravityConstraintSolver.cpp:378-412`):** Legacy `solveAnalytical` fixed `e1 = 0` (leaving $45^\circ$ error on tilted D500 seams) while `GravityConstraintSolver` allocated $13 \times 13$ `std::vector` grids + finite-difference NR. Fixed via general closed-form scalar trigonometric reduction $\hat{a}_1^\top \mathbf{v}(e_2) = A\cos e_2 + B\sin e_2 + C = \hat{a}_1^\top \mathbf{d}$ (plus reachable extremum fallback when $|\hat{a}_1^\top \mathbf{d} - C| > \sqrt{A^2 + B^2}$), enumerating periodic wraps inside `[q_min, q_max]` and polishing with stack-only $2 \times 2$ analytical-Jacobian DLS (`#define EIGEN_NO_MALLOC`, `0` heap).
4. **General Matrix4d `.inverse()` on $SE(3)$ (`WorkpieceFrame.cpp:23,58`):** Replaced with exact rigid-body inverse $[R^\top \mid -R^\top t]$ and orthogonality validation (`det(R) ≈ +1`, `||R^T R - I||_max <= 1e-6`).

## 2. Scope Fence
- **Files Allowed (5 files):**
  1. `include/robotcore/kinematics/PositionerKinematics.hpp` (`< 95` lines, POD, `noexcept`)
  2. `src/kinematics/PositionerKinematics.cpp` (`<= 420` lines, `#define EIGEN_NO_MALLOC`, `0` heap)
  3. `tests/characterization_kinematics/CMakeLists.txt` (SHA-256 lock on 8 legacy files + compile legacy positioner/gravity sources)
  4. `tests/characterization_kinematics/test_kinematics_char.cpp` (differential parity on URDF & Pashkevich FK, RTCP round-trip, and quantitative proof of Jacobian & URDF gravity solver improvements)
  5. `tests/test_positioner_gravity_rtcp.cpp` (`<= 450` lines, 4 `R3` groups: Unit, Property, Fuzz, Timing)
- **Scope OUT:** No changes to 6R `ForwardKinematics`/`AnalyticalPieperIK`, `SafetyShield`, `RtCycle`, or sealed governance files; `0` file deletions.

## 3. Verification Criteria
1. TDD Red (`test_positioner_gravity_rtcp` fails before implementation, logged to `u2_tdd_red.log`) -> TDD Green (`u2_test_pos.log`).
2. Characterization suite `char_kinematics` PASS (`0` failures) + negative tamper test on SHA-256 lock (`u2_char_kinematics.log`).
3. Full worktree CTest `26/26` PASS (`u2_ctest.log`), `p99 < 10 µs` timing, `0` prohibited RT/safety tokens, root `./scripts/gate_local.sh --strict` PASS (`u2_gate_local.log`).
4. Dual independent read-only review (`brand-spec-reviewer` + `brand-code-reviewer`) `0 BLOCKER / 0 MAJOR`.

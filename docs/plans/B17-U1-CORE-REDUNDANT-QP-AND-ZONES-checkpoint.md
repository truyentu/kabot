# Checkpoint: B17-U1-CORE-REDUNDANT-QP-AND-ZONES

- **Batch:** `B17-WAVE6-REDUNDANT-QP-CAD-MULTISEAM-ZONES-V4`
- **Risk Tier:** `R3` (Core 8-DOF Redundant Relative Jacobian & Box-Constrained Velocity QP `F076` + KSS §6.13 Oriented Workspace & Axis Safety Zones `F052`)
- **Repo / Branch:** `repo-core-kernel` / `b17/core-redundant-qp-zones`
- **Base Commit:** `f7d350f45a17bb67da5c1583f958f9cb6075c1a4`
- **Unit Commit:** `5289de350a3ca39d0ced51b544a9f19843491616`
- **Status:** `COMMITTED_ON_UNIT_BRANCH` (`dirty=0`, `0` file deletions, `PENDING_HUMAN_SAFETY_REVIEW_R3`, `PENDING_LINUX_HW`)

## 1. Files Changed & Diff Budget
- `include/robotcore/kinematics/RedundantWorkcellQp8.hpp` (new, `73 < 95 < 100` lines)
- `src/kinematics/RedundantWorkcellQp8.cpp` (new, `282 <= 310 <= 500` lines, `#define EIGEN_NO_MALLOC`)
- `include/robotcore/safety/WorkspaceZoneMonitor.hpp` (new, `68 < 85 < 100` lines)
- `src/safety/WorkspaceZoneMonitor.cpp` (new, `138 <= 190 <= 500` lines, `#define EIGEN_NO_MALLOC`)
- `tests/test_redundant_qp_and_zones.cpp` (new, `222 <= 280` lines)
- **Diff Summary:** `5` new files (`0` edits to `CMakeLists.txt`, `SafetyConfig.hpp`, or `SafetyShield.cpp`), `PROD_DIFF = 561 <= 660 <= 800`, `ALL_DIFF = 783 <= 795 <= 800`, `sizeof(SafetyConfig) == 792` unchanged.

## 2. Technical Summary & Safety Invariants
- Implemented clean-room POD zero-heap `#define EIGEN_NO_MALLOC` `RedundantWorkcellQp8`:
  - Exact closed-form screw-transformed $6\times 8$ relative TCP-in-workpiece Jacobian `ComputeRelativeWorkcellJacobian8` (`[v_wp_mm_s; w_wp_rad_s]`) and exact $2\times 8$ PA/1G tangent-plane gravity Jacobian `ComputeWorkcellGravityJacobian8` (including antipodal $\pi$ singularity escape).
  - Analytical slack elimination into an $8\times 8$ SPD box-constrained QP `SolveRedundantWorkcellQp8` solved via zero-heap primal active-set Cholesky (`l_i <= dq[i] <= h_i` intersecting position, velocity, and acceleration bounds), plus `SolvePositionerLockedTcpStep8` holding the TCP stationary in workpiece space (`<= 0.05 mm`, `<= 1e-3 rad`) for both spherical and offset cobot wrists.
- Implemented clean-room POD zero-heap `#define EIGEN_NO_MALLOC` `WorkspaceZoneMonitor` (KSS §6.13):
  - Supports up to `8` oriented 3D OBB Cartesian zones (`INSIDE_STOP`, `OUTSIDE_STOP`, `INSIDE_PERMITTED` station union) evaluated across `TCP`, `FLANGE`, and `WRIST_CENTER`, plus up to `8` multi-axis joint zones (`A1..A6, E1..E2`), failing closed on NaN/Inf/inverted bounds/non-zero inactive slots `num_joints..10`. `SafetyShield` retains 100% final Hard-RT servo authority.

## 3. Verification & Independent Dual Subagent Review
- **TDD Red -> Green:** [u1_tdd_red.log](file:///E:/DEV_CONTEXT_PROJECTs/generic_robot_control/debug_output/B17-WAVE6-REDUNDANT-QP-CAD-MULTISEAM-ZONES-V4/u1_tdd_red.log) (`0` passed, `4` failed) -> [u1_test_qp_zones.log](file:///E:/DEV_CONTEXT_PROJECTs/generic_robot_control/debug_output/B17-WAVE6-REDUNDANT-QP-CAD-MULTISEAM-ZONES-V4/u1_test_qp_zones.log) (`4/4` `R3` suites PASS: Unit 50-posture analytical vs central-diff `< 1e-7` + full zone mode branch coverage, Property KKT box optimality & locked-TCP `< 0.02 mm`, Fuzz `10,000` adversarial inputs, Timing `QP8 p99 < 25 µs` & `Zones p99 < 3 µs`).
- **Worktree CTest & Strict Gate:** `31/31` CTest PASS (`11.88 s`, [u1_ctest.log](file:///E:/DEV_CONTEXT_PROJECTs/generic_robot_control/debug_output/B17-WAVE6-REDUNDANT-QP-CAD-MULTISEAM-ZONES-V4/u1_ctest.log)); root `./scripts/gate_local.sh --strict` PASS (`9/9` protected checksums, [u1_gate_local.log](file:///E:/DEV_CONTEXT_PROJECTs/generic_robot_control/debug_output/B17-WAVE6-REDUNDANT-QP-CAD-MULTISEAM-ZONES-V4/u1_gate_local.log)).
- **Dual Read-Only Review (Round 3 Final Verification):**
  - `brand-spec-reviewer` ([6af5667e](conversation://6af5667e-5d62-4dc7-aec1-7af16d27c771)): **`PASS` (`0 BLOCKER / 0 MAJOR / 0 MINOR / 0 NIT`)**.
  - `brand-code-reviewer` ([c5c27d5a](conversation://c5c27d5a-528b-49e6-a773-d7723d0ef28b)): **`PASS` (`0 BLOCKER / 0 MAJOR / 0 MINOR / 0 NIT`)**.

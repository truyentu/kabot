# Plan: B17-U1-CORE-REDUNDANT-QP-AND-ZONES

- **Batch:** `B17-WAVE6-REDUNDANT-QP-CAD-MULTISEAM-ZONES-V4`
- **Last updated:** `2026-11-27`
- **Risk Tier:** `R3` (Core 8-DOF Redundant Relative Jacobian & Box-Constrained Velocity QP + KSS §6.13 Oriented Workspace & Axis Safety Zones `F052`/`F076`)
- **Target Repo / Branch:** `repo-core-kernel` / `b17/core-redundant-qp-zones` (from `f7d350f45a17bb67da5c1583f958f9cb6075c1a4` -> commit `5289de350a3ca39d0ced51b544a9f19843491616`)
- **Status:** `DONE`

## 1. Goal & First-Principles Design
Closes the decoupled arm/positioner redundancy gap and single-AABB workspace limitation while preserving `abi_rt_v1.h` (`rad`/`rad_s`) and `sizeof(SafetyConfig) == 792`:
1. **`RedundantWorkcellQp8` (`#define EIGEN_NO_MALLOC`, POD, `noexcept`):**
   - Replaces finite-difference / wrong-axis defects in legacy `AugmentedJacobian.cpp` with exact closed-form screw-transformed $6\times 8$ relative TCP-in-workpiece Jacobian $\mathbf{J}_{\text{rel}}(\mathbf{q}_6, E_1, E_2)$ (`[v_mm_s; omega_rad_s]`) and exact $2\times 8$ PA/1G tangent-plane gravity Jacobian $\mathbf{J}_{\text{grav}}$.
   - Replaces heap-allocating `Eigen::MatrixXd` in legacy `QPVelocityOptimizer.cpp` (Coutinho 2024) with analytical slack elimination into an $8\times 8$ strictly SPD box-constrained QP solved via zero-heap primal active-set LDLT (`l_i <= dq[i] <= h_i` intersecting joint position, velocity, and acceleration bounds).
   - Provides `SolvePositionerLockedTcpStep8` for coordinated RTCP null-space jog (positioner tilts while 6R arm holds TCP stationary in workpiece frame for both `spherical` and `offset` cobot wrists).
2. **`WorkspaceZoneMonitor` (`#define EIGEN_NO_MALLOC`, POD, `noexcept`, `0` `throw`):**
   - Clean-room KSS §6.13 monitor supporting up to `8` oriented 3D OBB Cartesian zones (`INSIDE_STOP`, `OUTSIDE_STOP`, `INSIDE_PERMITTED`) tested against TCP, flange, and wrist-center points, plus up to `8` multi-axis joint zones (`A1..A6, E1..E2`), failing closed on NaN/Inf/inverted bounds/non-zero inactive slots `num_joints..10`. `SafetyShield` retains 100% final Hard-RT servo authority.

## 2. Scope Fence
- **Files Allowed (`5` new files, `0` edits to `CMakeLists.txt`, `SafetyConfig.hpp`, or `SafetyShield.cpp`):**
  1. `include/robotcore/kinematics/RedundantWorkcellQp8.hpp` (`< 95` lines)
  2. `src/kinematics/RedundantWorkcellQp8.cpp` (`<= 310` lines, `#define EIGEN_NO_MALLOC`)
  3. `include/robotcore/safety/WorkspaceZoneMonitor.hpp` (`< 85` lines)
  4. `src/safety/WorkspaceZoneMonitor.cpp` (`<= 190` lines, `#define EIGEN_NO_MALLOC`)
  5. `tests/test_redundant_qp_and_zones.cpp` (`<= 280` lines)
- **Budget:** `PROD_DIFF <= 660 <= 800`, `ALL_DIFF <= 795 <= 800`; `0` deletions.

## 3. Verification Criteria
1. TDD Red (`u1_tdd_red.log`) -> TDD Green (`u1_test_qp_zones.log`: Unit analytical vs central-diff `< 1e-7` + zone modes, Property KKT box invariance & locked-TCP drift `< 0.02 mm`, Fuzz `10,000`, Timing `QP8 p99 < 25 µs` & `Zones p99 < 3 µs`).
2. Full worktree CTest `31/31` PASS (`u1_ctest.log`), `0` prohibited RT/safety tokens, root `./scripts/gate_local.sh --strict` PASS (`u1_gate_local.log`).
3. Dual independent read-only review (`brand-spec-reviewer` + `brand-code-reviewer`) `0 BLOCKER / 0 MAJOR`.

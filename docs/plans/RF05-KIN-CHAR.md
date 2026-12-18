# Plan: RF05-KIN-CHAR — Standalone Legacy vs. Core Kinematics/IK Characterization

Trạng thái: AUTHORIZED_BATCH_B2_EXECUTION
Last updated: 2026-11-22

## Scope & Governance
- **Task ID:** `RF05-KIN-CHAR` | **Risk:** `R2` (standalone characterization harness + analysis report; zero production code edits)
- **Target Repo / Branch / Worktree:** `repo-core-kernel` / `e1/rf05-kin-char` (parent: `e1/trj-ptp6` commit) / `debug_output/E1-TRJ-KIN-B2-V4/u3-rf05-kin-workspace/repo-core-kernel`
- **Read-only Siblings:** `repo-contracts` @ `be960cf7c5af539b2f7774121e24e288a37c6256`, `repo-hardware` @ `c2957cecd2168d9f16f528cdcf676d977219c37a`
- **Files Allowed (`repo-core-kernel`, <= 800 lines total, `.cpp` < 500 lines):**
  1. `tests/characterization_kinematics/CMakeLists.txt` *(new standalone CMake project)*
  2. `tests/characterization_kinematics/test_kinematics_char.cpp` *(new standalone 3-way characterization harness, 0 GTest)*
  3. `tests/characterization_kinematics/README.md` *(new usage, SHA-256 lock, tolerances, and limits doc)*
- **Reports/Checkpoints (outside core repos):**
  - `docs/surveys/RF05-KIN-CHAR-results.md` (measured evidence, static audit of `KDLKinematics.{hpp,cpp}` & `AnalyticalIK.hpp`, and `KEEP`/`ADAPT`/`BUILD`/`DEFER` decisions for Batch B3 `RF06` + `RF07`)
  - `docs/plans/RF05-KIN-CHAR-checkpoint.md`, `CURRENT_STATE.md`, `DEBT.md`, `debug_output/E1-TRJ-KIN-B2-V4/verification.json`

## Locked Immutable Legacy Sources (SHA-256 verified pre-configure, configure-time, and post-run)
- `E:/DEV_CONTEXT_PROJECTs/Robot_controller/src/core/src/kinematics/AnalyticalKinematics.hpp`: `99aa84219d42eebbb22744e9cff2e51a7a5368e5e4b6b440f82e7aaeed23f136`
- `E:/DEV_CONTEXT_PROJECTs/Robot_controller/src/core/src/kinematics/AnalyticalKinematics.cpp`: `d5cbc43365bf2006c76a6dfa4fab36f1dae4310fc85105813bc7175cd08fd29c`
- Read-only static audit pins (NOT compiled due to `Logger.hpp`/file I/O or deprecated Modified DH):
  - `KDLKinematics.hpp`: `9f9265ee2782a012c78095465f9f65454f08f0b202e1f1a67d2b3bab9a6d521f`
  - `KDLKinematics.cpp`: `85427b703ca96937a4e4b861459a2b7db268c63c394e56541121ab46db56df30`
  - `AnalyticalIK.hpp`: `d86b9ab81120fcea21bbb6801c9daa5fa1bd5a486762492783175ce5821388c7` (`deprecated Modified DH`)

## Characterization Matrix & Frozen Budgets
1. **Pre-Flight Fatal Independent Analytic Oracle Self-Checks (before SUT):**
   - Independent Standard-DH `T_i = Rz(sign*q+offset)*Tz(d)*Tx(a)*Rx(alpha)` + ZYX tool transform (`Rz(yaw)*Ry(pitch)*Rx(roll)`) + geometric Jacobian (cross-checked with central finite differences) + $SO(3)$ rigidity ($R^T R = I, \det R = 1$).
   - Verified against hand-derived exact closed-form poses: MA2010 `q=0` (`pos=(1332, 0, 1465) mm`, `R=[[0,0,1],[0,-1,0],[1,0,0]]`), generic 6R home `(-950, 0, 1265) mm`, planar quarter-turn, and 30/60/90 ZYX tool rotation.
2. **3-Way FK (mm/rad, Standard-DH, sign, theta_offset, TCP):**
   - MA2010 (`tcp=0`, `d6=100` in DH link 6): Oracle <-> Core `ComputeForwardKinematics` <-> Legacy `AnalyticalKinematics::computeFK` across `q=0` and diverse joint poses (`eps_pos = 1e-9 mm`, `eps_rot = 1e-12`).
   - Generic 6R with non-zero TCP `(xyz, rpy)`: Oracle <-> Core `ComputeForwardKinematics` (proving config-driven generality + ZYX TCP convention).
3. **3-Way Geometric Jacobian (mm/rad & rad/rad, sign):**
   - MA2010: Oracle <-> Core `ComputeGeometricJacobian` <-> Legacy `AnalyticalKinematics::computeJacobian` (`eps_jac = 1e-9`) + central finite-difference verification (`eps_fd = 1e-5`).
4. **Legacy IK Characterization cross-checked against BOTH Oracle FK & Core FK:**
   - Multi-branch `computeIK` (up to 8 branches, verify >= 4 branches on interior fixture, all within `[q_min, q_max]`, round-trip `eps_pos <= 1e-6 mm`, `eps_ori <= 1e-9 rad`).
   - `computeIKNearest` branch continuity, `computeWeldingIK` tool-Z spin $\psi$ position + tool-Z alignment.
   - Singularity suite (wrist `q5=0` / near-zero with & without `q_ref`, shoulder overhead `r_xy ~ 0`, elbow extended), unreachable poses, out-of-limit rejection (`computeIKRaw` vs `computeIK`).
   - Nonfinite / degenerate `[OBS]` (`NaN` pos/quat, zero-norm quat on legacy vs fail-closed `false` + unchanged output on Core; static guard avoiding `normalizeAngle(±Inf)` infinite loop hazard at `AnalyticalKinematics.cpp:118-122`).

## Verification Plan
1. Standalone build & CTest `char_kinematics --no-tests=error` on MSVC 2022 x64 Release (`/W4 /WX /fp:precise /utf-8` on harness & core sources; legacy read-only `.cpp` isolated in `legacy_analytical_kinematics` object target without modifying legacy source): 1/1 PASS, 0 unexpected failures.
2. Negative configure tests: missing `-DLEGACY_KINEMATICS_DIR` and mismatched SHA-256 both fail-closed (`exit != 0`); SHA-256 identical pre-configure and post-run.
3. `./scripts/gate_local.sh --strict` PASS (9/9 checksums, 2/2 + 13/13 + 4/4 CTest); product diff <= 800 lines, `.cpp` < 500 lines.
4. Native read-only `brand-spec-reviewer` & `brand-code-reviewer` PASS (0 BLOCKER, 0 MAJOR), re-verify after final edit, local commit on `e1/rf05-kin-char`.

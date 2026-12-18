# Plan: B12-CORE-ALGO-WAVE1-V4 (Core Algorithm Inspire & Lean Integration — Wave 1)

- **Workflow:** Antigravity V4 (`AGENTS.md` sau `ORCH-11`)
- **Date:** 2026-11-24
- **Prior Sign-off Recorded:** Batch B11 (`B11-U1` `fd4adeae` & `B11-U4` consolidated 7 repos) signed-off by user for Simulation / Local Consolidated Main (`PENDING_LINUX_HW` retained; no push; no real hardware).
- **Provenance & Inspire Authorization:** User confirmed project ownership of `E:/DEV_CONTEXT_PROJECTs/Robot_controller`, authorizing internal extraction/adaptation of core algorithms into the lean modular architecture while keeping `E:/DEV_CONTEXT_PROJECTs/Robot_controller` 100% read-only (SHA-256 verified before/after).

## Units & Sequential Execution

1. **`B12-U1-CORE-WELD-IK-WRIST` (`R3`, `repo-core-kernel`, branch `b12/core-weld-ik-wrist` from `9be240e9`)**
   - Inspire `AnalyticalKinematics::computeWeldingIK` (`psi_rad` tool-Z spin freedom around target approach axis) -> `SolveWeldingPieperIk6` in `AnalyticalPieperIK.{hpp,cpp}`.
   - Inspire `WristSingularityHandler` (2-level adaptive $J_4/J_6$ joint-space blend when $|J_5| < \theta_{\text{thresh}}$ or sign-crossing $0$, normalized to `rad` with convex physical joint-space lerp preserving $[q_{\min}, q_{\max}]$ without unsafe modulo-$2\pi$ hard-stop wrap, POD `noexcept`, 0 heap) -> `include/robotcore/kinematics/WristSingularityHandler.hpp` (`< 100` lines) & `src/kinematics/WristSingularityHandler.cpp`.
   - Differential 1-1 cross-check (`New AnalyticalPieperIK` vs `Legacy AnalyticalKinematics` across 1,000+ MA2010 poses + URDF FK equivalence check `< 0.01 mm`) in `tests/characterization_kinematics/test_kinematics_char.cpp` + 4-group R3 tests in `tests/test_welding_ik_and_wrist.cpp`.
   - Allowed files (`7` files narrow scope incl. standalone char CMakeLists, `<= 800` diff, `0` root `CMakeLists.txt` edits, headers `< 100` lines):
     - `include/robotcore/kinematics/AnalyticalPieperIK.hpp`
     - `include/robotcore/kinematics/WristSingularityHandler.hpp` (new)
     - `src/kinematics/AnalyticalPieperIK.cpp`
     - `src/kinematics/WristSingularityHandler.cpp` (new)
     - `tests/test_welding_ik_and_wrist.cpp` (new)
     - `tests/characterization_kinematics/CMakeLists.txt`
     - `tests/characterization_kinematics/test_kinematics_char.cpp`

2. **`B12-U2-CORE-DOUBLES-LOOKAHEAD` (`R3`, `repo-core-kernel`, branch `b12/core-doubles-lookahead` from U1)**
   - Inspire `DoubleSCurveProfile::computePhaseDurations` (Biagiotti–Melchiorri Alg 3.1 + 100-iter monotone bisection on `[max(v0, v1), v_max]` for nonzero boundary speeds `v0, v1 >= 0`) -> `PlanBoundarySpeeds` in `DoubleSScalar.{hpp,cpp}` (`PlanRestToRest` preserved 100%).
   - Inspire `LookAheadOptimizer` (Ni et al. 2015: `CornerAngle`, `MaxCornerVelocity`, `MaxReachableVelocity`, `TransitionDistance`, backward + forward pass) -> POD fixed-capacity / pointer+count `noexcept` API in `include/robotcore/trajectory/VelocityLookAhead.hpp` (`< 100` lines) & `src/trajectory/VelocityLookAhead.cpp`.
   - Differential 1-1 cross-check against legacy `DoubleSCurveProfile.cpp` & `LookAheadOptimizer.cpp` across `(v0, v1)` regimes and multi-segment corners in `tests/characterization/test_double_s_scalar.cpp` + 4-group R3 tests in `tests/test_boundary_s_and_lookahead.cpp`.
   - Allowed files (`7` files narrow scope incl. standalone char CMakeLists, `<= 800` diff, `0` root `CMakeLists.txt` edits, headers `< 100` lines):
     - `include/robotcore/trajectory/DoubleSScalar.hpp`
     - `include/robotcore/trajectory/VelocityLookAhead.hpp` (new)
     - `src/trajectory/DoubleSScalar.cpp`
     - `src/trajectory/VelocityLookAhead.cpp` (new)
     - `tests/test_boundary_s_and_lookahead.cpp` (new)
     - `tests/characterization/CMakeLists.txt`
     - `tests/characterization/test_double_s_scalar.cpp`

3. **`B12-U3-CORE-CARTESIAN-LIN-CIRC-BLEND` (`R3`, `repo-core-kernel`, branch `b12/core-cartesian-interp` from U2)**
   - Inspire `CartesianInterpolator` (`MoveL` SLERP + `MoveC` 3-point perpendicular bisector circumcenter & signed sweep angle) + exact analytical SLERP angular velocity $\boldsymbol{\omega}(t)$ & circular centripetal acceleration $\dot{s}^2/R$, plus `CartesianBlendZone` (`BlendZone.hpp` Quadratic Bezier corner blend KUKA CNT / ABB zone bounded by `radius_mm`).
   - POD immutable snapshot `noexcept` 0-heap RT sampler in `include/robotcore/trajectory/CartesianInterpolator.hpp` (`< 100` lines) & `src/trajectory/CartesianInterpolator.cpp` + closed-loop R3 tests through `AnalyticalPieperIK` + `WristSingularityHandler` + `RtCycle` + `SafetyShield` (`HARD_REJECT`) in `tests/test_cartesian_interpolator.cpp`.
   - Allowed files (`3` new files, `<= 800` diff, `0` `CMakeLists.txt` edits).

4. **`B12-U4-CORE-SDK-030-PKG` (`R2`, `repo-core-kernel`, branch `b12/core-sdk-030` from U3 -> merge cleanly into `m2/m2-03-geometric-jacobian`)**
   - Bump `CMakeLists.txt` `VERSION 0.3.0` (`SameMinorVersion`, approved 1-line exception), update `README.md` allowlist (`15` `.hpp`, `13` `.obj`), and extend `tests/sdk_consumer/` to exercise the full `0.3.0` surface on true relocated split prefixes (`KDL=ON` & `KDL=OFF` via `-DCMAKE_DISABLE_FIND_PACKAGE_orocos_kdl=ON`, negative versions `0.2`, `0.3.1`, `0.4`, `1.0`, `0.0` fail-closed, `0` leaks).
   - Merge cleanly (`--no-ff`) into `repo-core-kernel` root active branch and re-verify `./scripts/gate_local.sh --strict` (`22/22` CTest PASS at root).

5. **`B12-U5-APP-CARTESIAN-WELD-INTEGRATION` (`R3`, `repo-controller-app`, branch `b12/app-cartesian-weld` from `f8a91010` -> merge cleanly into `main`)**
   - Consume `robotcore_kernel 0.3` (approved 1-line `CMakeLists.txt` exception).
   - Inspire `PathConfigAnalyzer` (13-sample $\psi$-spin × 8 IK branches decoupled from G-code) + continuous `MoveL`/`MoveC` + `VelocityLookAhead` + `WristSingularityHandler` weld path planning + all **6 `WeavePattern` modes** (`NONE`, `LINEAR`, `TRIANGULAR`, `SINUSOIDAL`, `CIRCULAR`, `FIGURE8`, `CRESCENT`) verified end-to-end through `RtTrajectoryTracker` + `SafetyShield`, `18/18` CTest PASS + top-level `repo-hmi` full E2E PASS.

## Hard Invariants
- 9/9 sealed files untouched; `0` file deletions; `E:/DEV_CONTEXT_PROJECTs/Robot_controller` 100% read-only; no push; no real hardware; `PENDING_LINUX_HW` preserved; mandatory dual read-only review (`brand-spec-reviewer` & `brand-code-reviewer`) `0 BLOCKER / 0 MAJOR` before every commit/merge.

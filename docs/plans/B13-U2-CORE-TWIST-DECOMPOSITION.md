# Plan: `B13-U2-CORE-TWIST-DECOMPOSITION` (`R3`)
Trạng thái: DONE
Last updated: 2026-11-25

- **Repo / Branch:** `repo-core-kernel` / `b13/core-twist-decomposition` (parent: `B13-U1`)
- **Worktree:** `debug_output/B13-WAVE2-ALGO-WELD-IPC-V4/u2-core-twist-wt/repo-core-kernel`
- **Files Allowed (`5` files, `0` root `CMakeLists.txt` edits, diff `<= 800`):**
  1. `include/robotcore/kinematics/TwistDecomposition.hpp` (`< 95` lines POD, `static_assert` trivial/standard-layout & `noexcept`)
  2. `src/kinematics/TwistDecomposition.cpp` (`<= 320` lines, `0` heap / `0` `Eigen::MatrixXd`, `0` RT forbidden tokens)
  3. `tests/characterization_kinematics/CMakeLists.txt` (SHA-256 lock on `TwistDecomposition.{hpp,cpp}` & `MathTypes.hpp`)
  4. `tests/characterization_kinematics/test_kinematics_char.cpp` (1-1 differential parity on SI-normalized Jacobian + hysteresis velocity clamp)
  5. `tests/test_twist_decomposition_twa.cpp` (4-group `R3`: Unit, Property $T^2=T$ & closed-loop 6-DOF Jog near $J_5 \to 0^\circ$ through `RtCycle` + `SafetyShield`, 10k Fuzz, Timing `p99 < 50 µs`)

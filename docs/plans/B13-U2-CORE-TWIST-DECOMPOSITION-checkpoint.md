# Checkpoint: `B13-U2-CORE-TWIST-DECOMPOSITION` (`R3`)
Trạng thái: DONE (`PENDING_LINUX_HW`, `R3` Human Safety Review pending before real hardware)
Last updated: 2026-11-25

## 1. Scope & Files Committed (`5` files, `0` deletions)
- **Repo / Branch:** `repo-core-kernel` / `b13/core-twist-decomposition` (parent: `42ba3acb16134525d7a51831e2ad388bc431b989`)
- **Files:**
  1. `include/robotcore/kinematics/TwistDecomposition.hpp` (`82` lines `< 95` / `< 100`, POD trivial/standard-layout, `noexcept` static_asserts across all 8 functions)
  2. `src/kinematics/TwistDecomposition.cpp` (`274` lines `<= 320` / `<= 500`, `#define EIGEN_NO_MALLOC`, fixed-size `6x6` `JacobiSVD<Mat6, NoQRPreconditioner>` & `LDLT<Mat6>`, `0` heap, `0` RT prohibited tokens, `[v_mm (0..2); omega_rad (3..5)]` ordering + `1e-3` SI homogenization, hysteresis velocity clamp, pole guard `ps >= 1e5`, uniform direction-preserving rate cap)
  3. `tests/characterization_kinematics/CMakeLists.txt` (SHA-256 lock extended to 12 legacy files including `TwistDecomposition.{hpp,cpp}` & `MathTypes.hpp`)
  4. `tests/characterization_kinematics/test_kinematics_char.cpp` (150-sample 1-1 differential parity under $P=[0,I_3;I_3,0]$ + hysteresis velocity clamp verification)
  5. `tests/test_twist_decomposition_twa.cpp` (`270` lines, 4-group `R3`: Unit + pole guard + rate cap + byte-exact `memcmp` sentinels, Property $T^2=T$ & 400-step 1 kHz MA2010 Jog across $J_5=0.3^\circ$ under `RtCycle` `HARD_REJECT`, 10k Fuzz, Timing `p99 < 50 µs`)
- **Diff Stat:** `+738 / -25 = 763 <= 800` lines.

## 2. Verification & Independent Review Evidence
- **TDD Red -> Green:** `debug_output/B13-WAVE2-ALGO-WELD-IPC-V4/u2_tdd_red.log` (`U2_TDD_RED_EXIT_CODE=1`) -> `u2_test_twa.log` (`3/3` PASS, `p50 = 7.3 µs, p99 = 11.0 µs < 50 µs`).
- **Worktree CTest:** `u2_ctest.log` (`24/24` PASS, `100%`).
- **Characterization & Tamper Lock:** `u2_char_kinematics.log` (`oracle=10, fk=42, jac=42, ik=1238, domain=662, fail=0`) + `u2_tamper_check.log` (`SHA-256 mismatch` fail-closed).
- **Local Strict Gate:** `u2_gate_local.log` (`9/9` protected checksums PASS, `LOCAL_GATE: PASS`).
- **Dual Read-Only Subagent Review (`R3`):**
  - `brand-spec-reviewer` (`conversation://ece70aeb-83cc-4551-8f72-413724cc808c`): Round 2 **`PASS`** (`0 BLOCKER / 0 MAJOR / 0 MINOR / 0 NIT`).
  - `brand-code-reviewer` (`conversation://ac4ed850-5239-453d-a404-87897df5843a`): Round 2 **`PASS`** (`0 BLOCKER / 0 MAJOR / 0 MINOR / 0 NIT`).

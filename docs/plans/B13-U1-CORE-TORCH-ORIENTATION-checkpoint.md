# Checkpoint: `B13-U1-CORE-TORCH-ORIENTATION` (`R3`)
Trạng thái: DONE (`PENDING_LINUX_HW`, `R3` Human Safety Review pending before real hardware)
Last updated: 2026-11-25

## 1. Scope & Files Committed (`5` files, `0` deletions)
- **Repo / Branch:** `repo-core-kernel` / `b13/core-torch-orientation` (parent: `c13b394fcb24175628679cf7c5280d0309ed1362`)
- **Files:**
  1. `include/robotcore/kinematics/WeldTorchOrientation.hpp` (`88` lines `< 95` / `< 100`, POD trivial/standard-layout, `noexcept` static_asserts across all 7 functions)
  2. `src/kinematics/WeldTorchOrientation.cpp` (`318` lines `<= 320` / `<= 500`, `0` heap, `0` RT prohibited tokens, safe `NormalizeVec3` overflow/degenerate guard, outward `-Z_TCP` stickout safety)
  3. `tests/characterization_kinematics/CMakeLists.txt` (SHA-256 lock on 5 additional legacy `SeamFrameBuilder`/`TorchOrientationComputer`/`CadTypes` files, total 9 locked legacy files)
  4. `tests/characterization_kinematics/test_kinematics_char.cpp` (1-1 differential parity on `BuildSeamFrame`, `BuildSeamFramesFromPath`, `ApplySeamFrameTorchAngles`, `ComputeWeldTorchPose`, `ComputeWeldTorchPathWithOverride`, and explicit opposite-sign proof vs legacy inward `SeamFrameBuilder::computeTCPPosition`)
  5. `tests/test_weld_torch_orientation.cpp` (`228` lines, 4-group `R3`: Unit + byte-exact `memcmp` sentinels, Property `SO(3)` & outward stickout, 10k Fuzz, Timing `p99 < 10 µs`)
- **Diff Stat:** `+760 / -4 = 764 <= 800` lines.

## 2. Verification & Independent Review Evidence
- **TDD Red -> Green:** `debug_output/B13-WAVE2-ALGO-WELD-IPC-V4/u1_tdd_red.log` (`TDD_RED_EXIT_CODE=1`) -> `u1_test_torch_orient.log` (`3/3` PASS, `p50 = 0.6 µs, p99 = 2.2 µs < 10 µs`).
- **Worktree CTest:** `u1_ctest.log` (`23/23` PASS, `100%`).
- **Characterization & Tamper Lock:** `u1_char_kinematics.log` (`oracle=10, fk=42, jac=42, ik=1238, domain=511, fail=0`) + `u1_tamper_check.log` (`SHA-256 mismatch` fail-closed).
- **Local Strict Gate:** `u1_gate_local.log` (`9/9` protected checksums PASS, `LOCAL_GATE: PASS`).
- **Dual Read-Only Subagent Review (`R3`):**
  - `brand-spec-reviewer` (`conversation://30f54b0a-4a74-4f3b-99a2-80b97d09d79c`): Round 2 **`PASS`** (`0 BLOCKER / 0 MAJOR / 0 MINOR / 0 NIT`).
  - `brand-code-reviewer` (`conversation://4ee942f1-0f35-443f-9d60-bcc4e931ed29`): Round 2 **`PASS`** (`0 BLOCKER / 0 MAJOR / 0 MINOR / 1 non-blocking comment NIT`).

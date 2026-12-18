# Plan: B15-U2-CORE-RT-SEAM-CORRECTION

- **Batch:** `B15-WAVE4-GENERIC-IK-LIVE-SEAM-TRACKING-V4`
- **Last updated:** `2026-11-25`
- **Risk Tier:** `R3` (Hard-RT `RtCycle`, `SafetyConfig` Layout & `ADR-004` Residual Authority Boundary)
- **Target Repo / Branch:** `repo-core-kernel` / `b15/core-rt-seam-correction` (stacked on `b15/core-numerical-ik-dispatch`)
- **Status:** `DONE`

## 1. Goal & Safety Architecture
Implements the Hard-RT 1 kHz seam-offset Jacobian adapter specified in **`IPC_CONTRACTS.md §3.2`** (*"Active seam offsets are rejected in M1 until an M2 transform/IK adapter can apply them"*) and enforces the **`ADR-004` 20% Residual Authority Cap** (`F047`, `F050`, `F052`, `F064`):
1. **Zero-ABI-Drift `SafetyConfig` Extension:** Places `bool allow_seam_offset = false` into the existing 1-byte padding at `offset 391` (between `kinematics_configured` at `390` and `dh` at `392`), preserving `sizeof(SafetyConfig) == 792`, `alignof(SafetyConfig) == 8`, and all 25 existing `offsetof` invariants; `RobotPackageLoader` parses optional `safety.allow_seam_offset` (default `false` fail-closed).
2. **Hard-RT `RtSeamCorrection` (`0` heap, `noexcept`, `#define EIGEN_NO_MALLOC`, `0` prohibited RT tokens):**
   - Validates `seam_offset_enabled ∈ {0, 1}`; when `0` or `!allow_seam_offset`, requires `seam_offset[0..5] == 0.0f` (preserving 100% of M1 behavior and existing `test_rt_cycle.cpp` tests).
   - When `allow_seam_offset && kinematics_configured && opcode == RT_OP_SETPOINT && seam_offset_enabled == 1`:
     - Enforces hard sensor envelope (`|dx|,|dy|,|dz| <= 5.0 mm`, `|rx|,|ry|,|rz| <= 0.0872664626 rad` = `5 deg`; rejects NaN/Inf/out-of-envelope fail-closed with `RT_V_PROCESS` / `RT_V_INVALID_INPUT`).
     - Computes exact analytical $6 \times 6$ Standard-DH Geometric Jacobian at nominal reference pose `q_nom_next[0..5]` (`dh[0..5]`, `tcp_xyz_mm`), solves manipulability-adaptive Damped Least-Squares $\Delta\mathbf{q}_{\text{des}} = J^\top (J J^\top + \lambda^2 I_6)^{-1} \Delta\mathbf{x}_{\text{SI}}$, and enforces **`ADR-004` `<= 20%` per-cycle velocity & acceleration authority caps** ($|\Delta\dot{q}_{\text{seam},i}| \le 0.20\,\dot{q}_{\max,i}$, $|\Delta\ddot{q}_{\text{seam},i}| \le 0.20\,\ddot{q}_{\max,i}$) tracked continuously across cycles before adding to `(in.target_q[0..5], in.target_qd[0..5])` **prior to `SafetyShield::Verify(in)`**.
     - `SafetyShield::Verify(in)` retains 100% final verification authority (`HARD_REJECT`), and published `r.command` resets `seam_offset_enabled = 0`, `seam_offset = {0..0}`, `override_pct = 1` for `SimulatedDrive` compatibility.

## 2. Scope Fence
- **Files Allowed (7 files per approved exception, `0` edits to `CMakeLists.txt`):**
  1. `include/robotcore/safety/SafetyConfig.hpp` (`< 50` lines)
  2. `include/robotcore/rt/RtSeamCorrection.hpp` (`< 100` lines, POD, `noexcept`)
  3. `src/rt/RtSeamCorrection.cpp` (`<= 320` lines, `#define EIGEN_NO_MALLOC`, `0` RT forbidden tokens)
  4. `include/robotcore/rt/RtCycle.hpp` (`< 50` lines)
  5. `src/rt/RtCycle.cpp` (`<= 160` lines, `0` RT forbidden tokens)
  6. `src/config/RobotPackageLoader.cpp` (`<= 500` lines)
  7. `tests/test_rt_seam_correction.cpp` (`<= 340` lines, 4 `R3` groups: Unit, Property, Fuzz 10k, Timing)
- **Scope OUT:** No changes to `abi_rt_v1.h`, `SafetyShield.cpp`, `SimulatedDrive.cpp`, `test_rt_cycle.cpp`, `test_safety_config_api.cpp`, or sealed governance files; `0` file deletions.

## 3. Verification Criteria
1. TDD Red (`test_rt_seam_correction` fails before implementation, `u2_tdd_red.log`) -> TDD Green (`u2_test_seam.log`).
2. Full worktree CTest `29/29` PASS (`u2_ctest.log`), `RtCycle::Prepare` with seam offset `p99 < 25 µs`, `0` prohibited RT/safety tokens, root `./scripts/gate_local.sh --strict` PASS (`u2_gate_local.log`).
3. Dual independent read-only review (`brand-spec-reviewer` + `brand-code-reviewer`) `0 BLOCKER / 0 MAJOR`.

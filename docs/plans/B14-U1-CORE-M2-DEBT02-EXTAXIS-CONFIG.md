# Plan: `B14-U1-CORE-M2-DEBT02-EXTAXIS-CONFIG` (`R3`)
Trạng thái: DONE (commit `0679a3ef071907c901a306a85004e60a16618018`)
Last updated: 2026-11-25

- **Repo / Branch:** `repo-core-kernel` / `b14/core-m2-debt02-extaxis` (parent: `994192458a2d3ce19eb7496866c3ffcb3537e842`)
- **Worktree:** `debug_output/B14-WAVE3-EXTAXIS-RTCP-DEBT-CLOSURE-V4/u1-core-debt02-wt`
- **Files Allowed (`7` files per approved narrow exception, `0` `CMakeLists.txt` edits, diff `<= 800`):**
  1. `include/robotcore/safety/SafetyConfig.hpp` (`< 55` lines — add `MAX_ROBOT_JOINTS=6`, `MAX_EXTERNAL_AXES=5`, `int num_external_axes = 0` in the 4-byte padding slot at offset `356` preserving `sizeof(SafetyConfig) == 792` and all 25 field offsets)
  2. `src/safety/SafetyShield.cpp` (`<= 275` lines — validate `num_external_axes` & inactive config finiteness, support `num_joints == 6 + num_external_axes` in `[6, 11]` under `geometryEnabled`, reject any non-zero inactive runtime input `target_q`/`target_qd`/`current_q`/`current_qd` on `num_joints..10`)
  3. `src/rt/RtCycle.cpp` (`<= 115` lines — reject non-zero inactive feedback slots fail-closed without publishing and mark non-zero inactive command slots `malformed = RT_V_INVALID_INPUT` even when `override_pct == 0` or `opcode == RT_OP_HOLD`)
  4. `include/robotcore/config/RobotPackageLoader.hpp` (`< 85` lines — `ExternalAxisKind`, `ExternalAxisConfig`, `ExternalPositionerFrameConfig`, `MotionLimitsConfig::all_max_jerk_rad_s3`)
  5. `src/config/RobotPackageLoader.cpp` (`<= 465` lines — optional `external_axes` YAML map with `1..5` `rotary` joints, unit-axis & home & limit & all-or-none jerk validation across `6+M` joints, zero-filled inactive slots `6+M..10`, `LoadError::UNSUPPORTED` for non-rotary external axes)
  6. `tests/fixtures/robot_package_8axis_valid.yaml` (new — 6R arm + 2R MOTOPOS D500-inspired E1/E2 positioner)
  7. `tests/test_external_axes_debt02.cpp` (new — 4-group `R3`: Unit, Property, 10k Fuzz, Timing `p50 < 10 µs, p99 < 50 µs`)

## Safety & ABI Invariants
1. `abi_rt_v1.h` (`RT_MAX_JOINTS = 11`, `q`/`qd` in `rad`/`rad/s`) and `SafetyConfig` binary layout (`sizeof == 792`, all existing `offsetof` assertions in `test_safety_config_api.cpp`) are 100% preserved.
2. When `external_axes` is omitted, `RobotPackageLoader` produces `num_joints = 6`, `num_external_axes = 0`, preserving 100% backward compatibility with all existing 6-axis packages and `ComputeForwardKinematics`/`SolvePieperIk6` (`kinematics.num_joints == 6`).
3. Every inactive slot `i ∈ [num_joints, 10]` in `SafetyInput`, `RtCommandV1`, and `RtFeedbackV1` must be finite and exact `0.0`; any non-zero value fails closed with `INVALID_INPUT` / `RT_V_INVALID_INPUT`, matching `SimulatedDrive::Step`.

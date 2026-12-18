# E1-TRJ-CFG checkpoint — Validated max_jerk_deg_s3 Schema (Close M-CFG of CHAR-DEBT-03) & E1 End-to-End Integration

Trạng thái: COMMITTED_LOCAL; STRICT_GATE_PASS; PENDING_HUMAN_SAFETY_REVIEW_R3; PENDING_LINUX_HW
Last updated: 2026-11-23

## Authorization & Isolated Branch
- **Workflow:** Antigravity V4 (`AGENTS.md` sau `ORCH-11`, Gemini 4 Neon trực tiếp + native read-only `brand-spec-reviewer` & `brand-code-reviewer`).
- **Batch:** Batch B3 (`E1-KIN-CFG-B3-V4`: `RF06-HOME-WS` → `RF07-PIEPER-IK` → `E1-TRJ-CFG`), `local_commit: true`.
- **Risk:** `R3` (mở rộng public config struct `RobotPackage`, validator YAML jerk, và chứng minh vòng khép kín qua `RtCycle::Prepare -> SafetyShield`; **bắt buộc human safety review trước merge hoặc chạy phần cứng thật**).
- **Repo / Worktree / Branch:** `repo-core-kernel` tại `debug_output/E1-KIN-CFG-B3-V4/u3-e1-trj-cfg-workspace/repo-core-kernel`, nhánh `e1/trj-cfg`.
- **Parent commit:** `b5a717b2e1f4369360554ae123ecb31f92c901e1` (`e1/rf07-pieper-ik`).
- **Local commit:** `f0e9663dc09ba4c311202c1d770f5971ee4dc428` (`local_commit: true`, không push/merge/hardware).
- **Read-only siblings:** `repo-contracts` @ `be960cf7c5af539b2f7774121e24e288a37c6256`, `repo-hardware` @ `c2957cecd2168d9f16f528cdcf676d977219c37a` (sạch, HEAD không đổi).

## Files & Diff Summary (5 files, +403/-8 = 411 lines << 800, 0 sửa CMakeLists.txt / SafetyConfig.hpp / src/trajectory/**)
1. `include/robotcore/config/RobotPackageLoader.hpp` *(+12/-2, tổng 50 dòng < 60)*: thêm POD `MotionLimitsConfig { std::array<double, kinematics::MAX_ROBOT_JOINTS> max_jerk_rad_s3{}; bool has_jerk_limits = false; }` và trường `motion` trong `RobotPackage` (chỉ thêm `#include <array>`, không include `SafetyShield.hpp` hay `ForwardKinematics.hpp`; giữ nguyên `SafetyConfig` 792 B, `is_nothrow_move_assignable_v<RobotPackage>`, và 7 public headers SDK `0.1.0`).
2. `src/config/RobotPackageLoader.cpp` *(+29/-0, tổng 333 dòng)*: parse & validate all-or-none `joints[i].limits.max_jerk_deg_s3` — 6/6 hữu hạn `> 0` (chặn `null`, non-scalar, chuỗi ngoặc kép / `!!str`, underflow về `0.0` sau `DegToRad`) → `has_jerk_limits = true` & `rad/s³`; 0/6 → tương thích ngược SDK `0.1.0` (`has_jerk_limits = false`, zero-filled, 0 hardcoded default); 1..5/6 → fail-closed `LoadError::MISSING_FIELD`; giá trị sai → `LoadError::INVALID_VALUE`; mọi lỗi giữ nguyên `out`.
3. `tests/fixtures/robot_package_valid.yaml` *(+6/-6)*: bổ sung `max_jerk_deg_s3` (`1800, 1500, 1500, 2400, 2400, 3000`) cho đủ 6 khớp; không thêm `home_position_deg` (giữ coverage default home) và không sửa `tests/sdk_consumer/fixtures/robot_package_valid.yaml` (giữ 0/6 test backward-compat SDK `0.1.0`).
4. `tests/test_robot_package_loader.cpp` *(+51/-0, tổng 493 dòng)*: kiểm sentinel `motion` trong `ExpectInvalid`; xác minh 6/6 rad/s³; thêm `HandlesAllOrNoneJerkLimitsAndRejectsPartialOrInvalidJerk` phủ 0/6 legacy ghi đè sạch, partial (`miss_j1`, `miss_j6`, `only_j1` → `MISSING_FIELD`), và 15 ca invalid (`0`, `-1`, `.nan`, `.inf`, `-.inf`, `"1800"`, `'1800'`, `!!str 1800`, `null`, `~`, `true`, `[1800]`, `{a: 1}`, `abc`, `1e-323`) + lỗi ở khớp cuối `j6`.
5. `tests/test_package_ptp6_integration.cpp` *(mới, 305 dòng < 500, auto-discovered, 0 sửa `CMakeLists.txt`)*: 3 bài kiểm thử end-to-end — (1) `YAML -> RobotPackage -> JointMotionLimits6 -> PlanJointPtp6 -> RtCycle::Prepare -> SafetyShield` 100% `RT_VERDICT_ACCEPT` + settle `qd==0` dưới đủ 5 cờ safety `HARD_REJECT`; (2) `YAML -> SolvePieperIk6 -> SelectNearestPieperSolution -> JointPtp6 -> RtCycle -> SafetyShield` đến đích TCP trong `<= 1e-6 mm` và rotation `<= 1e-8`; (3) fail-closed legacy 0/6 thiếu jerk bị `BuildJointMotionLimits6` chặn `INVALID_JERK_LIMITS`, cùng negative rejections không vacuous (`RT_V_PROCESS`, `RT_V_CARTESIAN`, `RT_V_SINGULARITY`, `RT_V_ESTOP`, `RT_V_STALE_FEEDBACK`, `RT_V_STALE_COMMAND`).

## Verification Evidence (Windows/MSVC Release `/W4 /WX`, VS 17 2022 x64, MSVC 19.40)
- **Clean Rebuild (`debug_output/E1-KIN-CFG-B3-V4/u3_clean_build.log`):** `--clean-first` 0 warning / 0 error.
- **Strict Local Gate (`debug_output/E1-KIN-CFG-B3-V4/u3_gate_strict.log`):** **PASS** (`Protected checksums: 9/9 PASS`, `0` RT token cấm, `repo-contracts` 2/2, `repo-core-kernel` 15/15, `repo-hardware` 4/4).
- **Direct GTest:**
  - `debug_output/E1-KIN-CFG-B3-V4/u3_loader_test.log`: **13/13 PASSED** (`779 ms`).
  - `debug_output/E1-KIN-CFG-B3-V4/u3_safety_cfg_test.log`: **4/4 PASSED** (`SafetyConfig` 792 B & decoupling giữ nguyên).
  - `debug_output/E1-KIN-CFG-B3-V4/u3_e2e_test.log`: **3/3 PASSED** (`80 ms`).
- **Relocated SDK `0.1.0` Consumer Smoke (`u3_sdk_consumer_ctest.log`, `u3_checks.json`):**
  - `orig_dirs_absent: [true, true]`, **3/3 CTest PASS** (`sdk_consumer_compat`, `sdk_consumer_canonical`, `sdk_consumer_config_only`) trên fixture legacy 0/6 không sửa.
  - `installed_headers_exact_7: true` (đúng 7 `.hpp` allowlist), `pdb_files: []`, `leak_count: 0` trên 15 file quét.
- **Native Subagent Cross-Review (Read-Only):**
  - Vòng 1: `brand-spec-reviewer` PASS (`0/0/3`); `brand-code-reviewer` PASS (`0/0/4`).
  - Đánh bóng toàn bộ `MINOR` trong 2 file test (giữ nguyên 100% production code & fixture) và re-verify toàn bộ (`--clean-first` + strict gate + direct tests + SDK CTest):
    - `brand-spec-reviewer` (Vòng 2): **PASS** (`0 BLOCKER`, `0 MAJOR`, `0 MINOR`).
    - `brand-code-reviewer` (Vòng 2): **PASS** (`0 BLOCKER`, `0 MAJOR`, `0 MINOR mở mới`).

## Limits & Debt Disposition
- `CHAR-DEBT-03`: **đóng phần `M-CFG` trên nhánh** (`e1/trj-cfg` @ `f0e9663dc09ba4c311202c1d770f5971ee4dc428`, nối tiếp `M-TRJ` tại `e1/trj-ptp6` @ `7e9a5cb6`); **giữ `OPEN` phần `M-RT`/`M-APP`** (live dynamic override / controlled stop trong RT).
- Bảo toàn nguyên vẹn `SafetyConfig` 792 B, ABI 1, 7 public headers SDK `0.1.0`, `PENDING_LINUX_HW`, `M2-DEBT-02`, `STRUCT-DEBT-02`.

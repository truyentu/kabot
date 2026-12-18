# Plan: E1-TRJ-CFG — Đóng phần M-CFG của CHAR-DEBT-03 & End-to-End Integration

Trạng thái: APPROVED_IN_EXECUTION — Batch B3 (`E1-KIN-CFG-B3-V4`), Antigravity V4 (`AGENTS.md` sau `ORCH-11`)
Last updated: 2026-11-23

## Scope & Governance
- **Task ID:** `E1-TRJ-CFG`
- **Risk:** `R3` (mở rộng public config struct `RobotPackage`, validator YAML jerk, và chứng minh vòng khép kín qua `RtCycle::Prepare -> SafetyShield`; bắt buộc dual read-only subagent review + human safety review trước merge/hardware).
- **Worktree / Branch:** `debug_output/E1-KIN-CFG-B3-V4/u3-e1-trj-cfg-workspace/repo-core-kernel`, nhánh `e1/trj-cfg` (parent: local commit của `RF07-PIEPER-IK`; siblings read-only `repo-contracts @ be960cf7...`, `repo-hardware @ c2957cec...`).
- **Files Allowed (5 files, tổng diff `<= 800`, `.cpp` mới `< 500`):**
  1. `repo-core-kernel/include/robotcore/config/RobotPackageLoader.hpp` (thêm POD `MotionLimitsConfig` + trường `motion` trong `RobotPackage`, giữ `< 60` dòng, giữ nguyên includes & decoupling khỏi `SafetyShield.hpp`)
  2. `repo-core-kernel/src/config/RobotPackageLoader.cpp` (parse & validate all-or-none `joints[i].limits.max_jerk_deg_s3`)
  3. `repo-core-kernel/tests/fixtures/robot_package_valid.yaml` (bổ sung `max_jerk_deg_s3` hợp lệ cho cả 6 khớp; không thêm `home_position_deg` để giữ coverage default home)
  4. `repo-core-kernel/tests/test_robot_package_loader.cpp` (unit tests đầy đủ cho `max_jerk_deg_s3`: 6/6 hợp lệ, 0/6 legacy backward-compat, 1..5/6 partial → `MISSING_FIELD`, `<=0`/nonfinite/bad-type/quoted → `INVALID_VALUE`, `out` bất biến)
  5. `repo-core-kernel/tests/test_package_ptp6_integration.cpp` (mới, `< 500` dòng, auto-discovered, 0 sửa `CMakeLists.txt`: kiểm thử end-to-end `RobotPackage -> (SolvePieperIk6 ->) JointMotionLimits6 -> JointPtp6 -> RtCycle::Prepare -> SafetyShield` dưới đủ 5 cờ safety `HARD_REJECT`)

## Approved Design (D5 & D6)
- **D5 (`MotionLimitsConfig` POD trong `RobotPackage`):**
  ```cpp
  struct MotionLimitsConfig {
      std::array<double, kinematics::MAX_ROBOT_JOINTS> max_jerk_rad_s3{};
      bool has_jerk_limits = false;
  };
  ```
  - Không sửa `SafetyConfig.hpp` (giữ nguyên 792 B và mọi offset), không sửa `KinematicsTypes.hpp`, không sửa `src/trajectory/**`, không sửa `SafetyShield.*`/`RtCycle.*`/`CMakeLists.txt`.
  - Giữ `std::is_nothrow_move_assignable_v<RobotPackage>` và compile-time decoupling (`test_safety_config_api` & `sdk_consumer_config_only`).
- **D6 (`max_jerk_deg_s3` all-or-none optional ở loader + mandatory fail-closed ở `BuildJointMotionLimits6`):**
  - 6/6 khớp có `limits.max_jerk_deg_s3` hữu hạn `> 0` (chặn chuỗi ngoặc kép / `!!str` nhất quán với `RF06`): chuyển `DegToRad` → `candidate.motion.max_jerk_rad_s3[i]`, đặt `has_jerk_limits = true`.
  - 0/6 khớp có: tương thích ngược SDK `0.1.0`, đặt `has_jerk_limits = false` & `max_jerk_rad_s3.fill(0.0)` (**0 hardcoded default**; đưa vào `BuildJointMotionLimits6` lập tức fail-closed `INVALID_JERK_LIMITS`).
  - 1..5/6 khớp (thiếu cục bộ): fail-closed `LoadError::MISSING_FIELD`, giữ nguyên `out`.
  - Bất kỳ khớp nào khai báo giá trị `<= 0` / nonfinite / sai kiểu / `null` / chuỗi ngoặc kép: fail-closed `LoadError::INVALID_VALUE`, giữ nguyên `out`.
  - Giữ `tests/sdk_consumer/fixtures/robot_package_valid.yaml` ở dạng 0/6 để kiểm chứng trực tiếp backward-compat SDK `0.1.0`.

## Verification Plan
1. Clean build MSVC 17 2022 x64 Release (`/W4 /WX`), chạy `test_robot_package_loader.exe`, `test_safety_config_api.exe`, `test_package_ptp6_integration.exe`.
2. `./scripts/gate_local.sh --strict` PASS (9/9 checksums, 0 RT token cấm, 2/2 + 15/15 + 4/4 CTest PASS).
3. Relocated SDK `0.1.0` consumer smoke (`tests/sdk_consumer/` trên prefix di dời không chạm fixture consumer): **3/3 CTest PASS**, đúng **7 public headers**, **0 path leaks**, 0 `.pdb`.
4. Dual read-only subagent review (`brand-spec-reviewer` & `brand-code-reviewer`), khắc phục mọi `BLOCKER`/`MAJOR`, re-verify toàn bộ trước local commit trên `e1/trj-cfg`.

# E1-TRJ-PUBLIC-API checkpoint — Public C++17 POD API cho Trajectory 1D Double-S & 6-Axis Synchronized PTP

Trạng thái: COMMITTED_LOCAL; STRICT_GATE_PASS; PENDING_HUMAN_SAFETY_REVIEW_R3; PENDING_LINUX_HW
Last updated: 2026-11-23

## Authorization & Isolated Branch
- **Workflow:** Antigravity V4 (`AGENTS.md` sau `ORCH-11`, trực tiếp + native read-only `brand-spec-reviewer` & `brand-code-reviewer`).
- **Batch:** Batch B4 (`E1-SDK-020-B4-V4`: `RF07B-IK-PUBLIC-API` → `E1-TRJ-PUBLIC-API` → `E1-SDK-020-ACCEPTANCE`), `local_commit: true`, đã duyệt ngoại lệ hẹp 8 files (cặp 3 public headers + 3 forwarding shims không xóa file).
- **Risk:** `R3` (public headers vùng RT trajectory samplers & motion limits; **bắt buộc human safety review trước merge hoặc chạy phần cứng thật**).
- **Repo / Worktree / Branch:** `repo-core-kernel` tại `debug_output/E1-SDK-020-B4-V4/u2-trj-api-workspace/repo-core-kernel`, nhánh `e1/sdk-trj-api`.
- **Parent commit:** `431e1f04902522325ab1d36b8733cf2deab12de2` (`e1/sdk-ik-api`).
- **Local commit:** `3cd71758a9381afb9e1841aa427c9f6434cf6274` (`local_commit: true`, không push/merge/hardware).
- **Read-only siblings:** `repo-contracts` @ `be960cf7c5af539b2f7774121e24e288a37c6256`, `repo-hardware` @ `c2957cecd2168d9f16f528cdcf676d977219c37a` (sạch, HEAD không đổi).

## Files & Diff Summary (8 files, +474/-176 = 650 lines <= 800, 0 xóa file, 0 sửa CMakeLists.txt / src/trajectory/*.cpp)
1. `include/robotcore/trajectory/DoubleSScalar.hpp` *(mới, 90 dòng < 100)*: khai báo POD `DoubleSRegime`, `PlanStatus`, `SampleStatus`, `DoubleSScalarRequest` (`40 B`), `DoubleSScalarSample` (`32 B`), `DoubleSScalarPlan` (`448 B`), `PlanRestToRest`, `Sample`, 3 hàm `ToString` kèm `static_assert` POD/standard-layout/`noexcept`. `0` thuật toán inline.
2. `include/robotcore/trajectory/JointMotionLimits6.hpp` *(mới, 50 dòng < 100)*: khai báo POD `LimitsStatus`, `JointMotionCap6` (`96 B`), `JointMotionLimits6` (`264 B`), `BuildJointMotionLimits6`, `ToString`; chỉ phụ thuộc `SafetyConfig.hpp` + STL chuẩn.
3. `include/robotcore/trajectory/JointPtp6.hpp` *(mới, 56 dòng < 100)*: khai báo POD `Ptp6PlanStatus`, `JointPtp6Request` (`104 B`), `JointPtp6Sample` (`192 B`), `JointPtp6Plan` (`2784 B`), `PlanJointPtp6`, `SampleJointPtp6`, `SampleJointPtp6Step`, `ToString`; ghi rõ ranh giới `plan_speed_scale` vs `override_pct = 1.0f` và thẩm quyền `SafetyShield`.
4–6. `src/trajectory/{DoubleSScalar,JointMotionLimits6,JointPtp6}.hpp` *(3 forwarding shims 3 dòng/file)*: `#pragma once` + `#include "robotcore/trajectory/..."`, bảo toàn 100% white-box tests cũ mà không xóa file.
7. `tests/test_package_ptp6_integration.cpp` *(+2/-2, 305 dòng)*: đổi đúng 2 dòng `#include "../src/..."` sang public headers `"robotcore/..."` (`0` `../src/` còn lại, giữ nguyên 100% logic/assertions).
8. `tests/test_trajectory_public_api.cpp` *(mới, 270 dòng < 500, auto-discovered)*: khóa cứng `!IsComplete` trong `namespace { ... }`, toàn bộ enum `0..N`, `sizeof`/`alignof`/`offsetof` cho đủ 8 structs, đối chiếu bit-exact `SampleJointPtp6Step` vs `SampleJointPtp6` trên toàn lưới `0..num_steps` dưới `JointMotionCap6` (`max_qd > 0.3`, `0.8 < max_qdd < 2.25` không vacuous), frozen snapshot invariance, và 100% mã lỗi fail-closed bảo toàn `out`.

## Verification Evidence (Windows/MSVC Release `/W4 /WX`, VS 17 2022 x64, MSVC 19.40)
- **Clean Rebuild (`debug_output/E1-SDK-020-B4-V4/u2_clean_build.log`):** `--clean-first` 0 warning / 0 error.
- **Strict Local Gate (`debug_output/E1-SDK-020-B4-V4/u2_gate_strict.log`):** **PASS** (`Protected checksums: 9/9 PASS`, `0` RT token cấm, `repo-contracts` 2/2, `repo-core-kernel` 17/17, `repo-hardware` 4/4).
- **Direct GTest & MSBuild `.tlog` Decoupling (`u2_public_trj_test.log`, `u2_scalar_safety_test.log`, `u2_ptp6_safety_test.log`, `u2_e2e_test.log`, `u2_checks.json`):**
  - `test_trajectory_public_api.exe` **3/3 PASSED**; `CL.read.1.tlog` (`tlog_count = 1`, `tlog_pulled_forbidden = []`) xác nhận không kéo `SafetyShield.hpp`, `RtCycle.hpp`, `RobotPackageLoader.hpp`, `KinematicsTypes.hpp`, `Eigen`, `KDL`, `yaml-cpp`, `spdlog`.
  - `test_double_s_scalar.exe` **6/6 PASSED** (`p50 = 100 ns`, `p99 = 100 ns < 50 µs`); `test_ptp6_trajectory.exe` **7/7 PASSED** (`p50 = 300 ns`, `p99 = 800 ns < 50 µs`); `test_package_ptp6_integration.exe` **3/3 PASSED**.
- **Native Subagent Cross-Review (Read-Only):**
  - Vòng 1: `brand-spec-reviewer` PASS (`0/0/0`); `brand-code-reviewer` gắn `1 MAJOR` (kiểm `cap.qdd_max` chỉ tại midpoint đối xứng bị vacuous & thiếu ca dương `SampleJointPtp6`) + `2 MINOR` trong `test_trajectory_public_api.cpp`.
  - Sau khi khắc phục triệt để trong `test_trajectory_public_api.cpp` và re-verify toàn bộ (`--clean-first` + 4 direct tests + strict gate + `.tlog` scan):
    - `brand-spec-reviewer` (Vòng 2): **PASS** (`0 BLOCKER`, `0 MAJOR`, `0 MINOR`).
    - `brand-code-reviewer` (Vòng 2): **PASS** (`0 BLOCKER`, `0 MAJOR`, `0 MINOR`).

## Limits
- Bắt buộc **human safety review (R3)** trước merge/hardware; giữ nguyên `PENDING_LINUX_HW`, `STRUCT-DEBT-02`, `M2-DEBT-02`, và phần `M-RT`/`M-APP` của `CHAR-DEBT-03` còn `OPEN`.

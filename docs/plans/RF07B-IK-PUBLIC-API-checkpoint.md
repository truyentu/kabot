# RF07B-IK-PUBLIC-API checkpoint — Public C++17 POD API cho Clean-Room 6-DOF Pieper IK

Trạng thái: COMMITTED_LOCAL; STRICT_GATE_PASS; PENDING_HUMAN_SAFETY_REVIEW_R3; PENDING_LINUX_HW
Last updated: 2026-11-23

## Authorization & Isolated Branch
- **Workflow:** Antigravity V4 (`AGENTS.md` sau `ORCH-11`, trực tiếp + native read-only `brand-spec-reviewer` & `brand-code-reviewer`).
- **Batch:** Batch B4 (`E1-SDK-020-B4-V4`: `RF07B-IK-PUBLIC-API` → `E1-TRJ-PUBLIC-API` → `E1-SDK-020-ACCEPTANCE`), `local_commit: true`.
- **Risk:** `R3` (public header cho RT-capable kinematics solver; **bắt buộc human safety review trước merge hoặc chạy phần cứng thật**).
- **Repo / Worktree / Branch:** `repo-core-kernel` tại `debug_output/E1-SDK-020-B4-V4/u1-ik-api-workspace/repo-core-kernel`, nhánh `e1/sdk-ik-api`.
- **Parent commit:** `f0e9663dc09ba4c311202c1d770f5971ee4dc428` (`e1/trj-cfg`).
- **Local commit:** `431e1f04902522325ab1d36b8733cf2deab12de2` (`local_commit: true`, không push/merge/hardware).
- **Read-only siblings:** `repo-contracts` @ `be960cf7c5af539b2f7774121e24e288a37c6256`, `repo-hardware` @ `c2957cecd2168d9f16f528cdcf676d977219c37a` (sạch, HEAD không đổi).

## Files & Diff Summary (3 files, +348/-70 = 418 lines << 800, 0 xóa file, 0 sửa CMakeLists.txt / AnalyticalPieperIK.cpp)
1. `include/robotcore/kinematics/AnalyticalPieperIK.hpp` *(mới, 79 dòng < 100)*: khai báo POD `PieperIkStatus`, `PieperIkSolution` (`80 B`, `align 8`), `PieperIkSolutionSet` (`648 B`, `align 8`, `std::array<..., 8>`), 5 hàm `noexcept` (`PoseToFkTransform`, `IsPieperSphericalWristCompatible`, `SolvePieperIk6`, `SelectNearestPieperSolution`, `ToString`), `static_assert` cho `is_trivially_copyable_v` / `is_standard_layout_v` / `noexcept`, và ghi rõ hợp đồng `(tcp_xyz_mm, ZYX tcp_rpy_rad)` cùng độc quyền singularity của `SafetyShield` (SVD). `0` thuật toán inline.
2. `src/kinematics/AnalyticalPieperIK.hpp` *(sửa thành shim 3 dòng, +2/-70)*: `#pragma once` + `#include "robotcore/kinematics/AnalyticalPieperIK.hpp"`, bảo toàn 100% tương thích include nội bộ mà không xóa file.
3. `tests/test_kinematics_public_api.cpp` *(mới, 267 dòng < 500, auto-discovered)*: khóa cứng compile-time decoupling (`!IsComplete` cho `SafetyConfig`, `SafetyShield`, `RtCycle`, `RobotPackage`, `trajectory`, `Eigen::Matrix`, `KDL::Chain`, `YAML::Node`, `spdlog::logger`), `sizeof`/`alignof`/`offsetof`/enum values, round-trip 8 nhánh (`branch_mask == 0xFF`) với non-zero ZYX TCP + 6 nhánh lọc giới hạn khớp + `SelectNearestPieperSolution` + `PoseToFkTransform`, và bảo toàn `out` bất biến trên mọi đường lỗi (`UNSUPPORTED_GEOMETRY`, `INVALID_TCP`, `INVALID_REFERENCE`, `INVALID_TARGET_POSE`, `NUMERICAL_FAULT`, `UNREACHABLE`, `NO_SOLUTION_IN_LIMITS`).

## Verification Evidence (Windows/MSVC Release `/W4 /WX`, VS 17 2022 x64, MSVC 19.40)
- **Clean Rebuild (`debug_output/E1-SDK-020-B4-V4/u1_clean_build.log`):** `--clean-first` 0 warning / 0 error.
- **Strict Local Gate (`debug_output/E1-SDK-020-B4-V4/u1_gate_strict.log`):** **PASS** (`Protected checksums: 9/9 PASS`, `0` RT token cấm, `repo-contracts` 2/2, `repo-core-kernel` 16/16, `repo-hardware` 4/4).
- **Direct GTest & MSBuild `.tlog` Decoupling (`u1_public_ik_test.log`, `u1_pieper_safety_test.log`, `u1_checks.json`):**
  - `test_kinematics_public_api.exe`: **3/3 PASSED**; `CL.read.1.tlog` (`tlog_count = 1`, `tlog_pulled_forbidden = []`) xác nhận chỉ mở `AnalyticalPieperIK.hpp`, `ForwardKinematics.hpp`, `KinematicsTypes.hpp`.
  - `test_analytical_pieper_ik.exe`: **5/5 PASSED** (đủ 4 nhóm test safety, `p50 = 4.5–5.8 µs < 10 µs`, `p99 = 10.0–44.9 µs < 50 µs`).
- **Native Subagent Cross-Review (Read-Only):**
  - Vòng 1: `brand-spec-reviewer` PASS (`0/0/4`); `brand-code-reviewer` PASS (`0/0/3`).
  - Sau khi xử lý toàn bộ `MINOR` và re-verify đầy đủ (`--clean-first` + strict gate + direct tests + `.tlog` scan):
    - `brand-spec-reviewer` (Vòng 2): **PASS** (`0 BLOCKER`, `0 MAJOR`, `0 MINOR`).
    - `brand-code-reviewer` (Vòng 2): **PASS** (`0 BLOCKER`, `0 MAJOR`, `0 MINOR`).

## Limits
- Bắt buộc **human safety review (R3)** trước merge/hardware; giữ nguyên `PENDING_LINUX_HW`, `STRUCT-DEBT-02`, `M2-DEBT-02` và KDL numerical fallback `DEFER`.

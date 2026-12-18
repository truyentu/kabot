# Plan: RF07B-IK-PUBLIC-API — Public C++17 POD API cho Clean-Room 6-DOF Pieper IK

Trạng thái: APPROVED_IN_EXECUTION — Batch B4 (`E1-SDK-020-B4-V4`), Antigravity V4 (`AGENTS.md` sau `ORCH-11`)
Last updated: 2026-11-23

## Scope & Governance
- **Task ID:** `RF07B-IK-PUBLIC-API` (Unit 1/3 của Batch B4 `E1-SDK-020-B4-V4`)
- **Risk:** `R3` (mở public header cho RT-capable kinematics solver; bắt buộc `./scripts/gate_local.sh --strict`, bảo toàn 4 nhóm test safety, soát chéo read-only `brand-spec-reviewer` & `brand-code-reviewer`, và human safety review trước merge/hardware).
- **Base commits:**
  - `repo-core-kernel`: `f0e9663dc09ba4c311202c1d770f5971ee4dc428` (`e1/trj-cfg`)
  - `repo-contracts` (read-only): `be960cf7c5af539b2f7774121e24e288a37c6256` (`e0/rf02-contracts-pkg`)
  - `repo-hardware` (read-only): `c2957cecd2168d9f16f528cdcf676d977219c37a` (`m1/simulator`)
- **Worktree / Branch:** `debug_output/E1-SDK-020-B4-V4/u1-ik-api-workspace/repo-core-kernel`, nhánh `e1/sdk-ik-api` (`local_commit: true`, không push/merge/hardware).
- **Files Allowed (3 files, product diff << 800 dòng, 0 xóa file, 0 sửa `CMakeLists.txt`):**
  1. `repo-core-kernel/include/robotcore/kinematics/AnalyticalPieperIK.hpp` *(mới, `<80` dòng < 100)*
  2. `repo-core-kernel/src/kinematics/AnalyticalPieperIK.hpp` *(chuyển thành forwarding shim 3 dòng `#pragma once` + `#include "robotcore/kinematics/AnalyticalPieperIK.hpp"`, không xóa file)*
  3. `repo-core-kernel/tests/test_kinematics_public_api.cpp` *(mới, `<280` dòng < 500, auto-discovered qua CMake GLOB)*

## Design & Safety Invariants
1. **Public header sạch, ẩn thuật toán (`CLAUDE.md` #4):** `include/robotcore/kinematics/AnalyticalPieperIK.hpp` chỉ chứa POD declarations (`PieperIkStatus`, `PieperIkSolution`, `PieperIkSolutionSet`), 5 khai báo hàm `noexcept` (`PoseToFkTransform`, `IsPieperSphericalWristCompatible`, `SolvePieperIk6`, `SelectNearestPieperSolution`, `ToString`) và `static_assert` cho `is_trivially_copyable_v` / `is_standard_layout_v` / `noexcept`. 100% thuật toán giữ nguyên tại `src/kinematics/AnalyticalPieperIK.cpp` (0 byte thay đổi).
2. **Compile-time decoupling:** Header mới chỉ include `ForwardKinematics.hpp`, `KinematicsTypes.hpp` và STL headers chuẩn; tuyệt đối không kéo `SafetyConfig.hpp`, `SafetyShield.hpp`, `RtCycle.hpp`, `RobotPackageLoader.hpp`, `Eigen`, `KDL`, `yaml-cpp` hay `spdlog`.
3. **Thẩm quyền an toàn & hợp đồng frame/TCP:** Ghi rõ hợp đồng `(tcp_xyz_mm, tcp_rpy_rad)` ZYX khớp `ComputeForwardKinematics` & `SafetyConfig::tcp_rpy_rad`, và khẳng định `PieperIkStatus::OK` chỉ là nghiệm hình học — `SafetyShield` (SVD) giữ độc quyền phán quyết singularity/safety.
4. **Không xóa file / không sửa test cũ:** Shim `src/kinematics/AnalyticalPieperIK.hpp` giữ tương thích 100% với `src/kinematics/AnalyticalPieperIK.cpp`, `tests/test_analytical_pieper_ik.cpp` và `tests/test_package_ptp6_integration.cpp` mà không xóa file hay sửa assertion cũ.

## Verification Plan
1. Clean rebuild `--clean-first` trên Windows/MSVC Release (`/W4 /WX`, VS 17 2022 x64).
2. Chạy trực tiếp `test_kinematics_public_api.exe` và `test_analytical_pieper_ik.exe` (xác nhận đủ 4 nhóm test safety + timing `p50 < 10 µs`, `p99 < 50 µs`).
3. Chạy `./scripts/gate_local.sh --strict` qua Git Bash (`9/9` checksums, `0` RT token cấm, `2/2 + 16/16 + 4/4` CTest PASS).
4. Kiểm tra line count (`AnalyticalPieperIK.hpp < 100`, `.cpp < 500`, tổng diff `<= 800`), siblings sạch.
5. Soát chéo read-only bởi `brand-spec-reviewer` và `brand-code-reviewer`, xử lý triệt để mọi `BLOCKER`/`MAJOR`, re-verify toàn bộ trước khi local commit trên `e1/sdk-ik-api`.

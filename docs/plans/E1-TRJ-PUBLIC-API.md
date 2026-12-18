# Plan: E1-TRJ-PUBLIC-API — Public C++17 POD API cho Trajectory 1D Double-S & 6-Axis Synchronized PTP

Trạng thái: APPROVED_IN_EXECUTION — Batch B4 (`E1-SDK-020-B4-V4`), Antigravity V4 (`AGENTS.md` sau `ORCH-11`)
Last updated: 2026-11-23

## Scope & Governance
- **Task ID:** `E1-TRJ-PUBLIC-API` (Unit 2/3 của Batch B4 `E1-SDK-020-B4-V4`)
- **Risk:** `R3` (mở public headers cho RT trajectory samplers & motion limits; bắt buộc `./scripts/gate_local.sh --strict`, bảo toàn 4 nhóm test safety, soát chéo read-only `brand-spec-reviewer` & `brand-code-reviewer`, và human safety review trước merge/hardware).
- **Base commits:**
  - `repo-core-kernel`: `431e1f04902522325ab1d36b8733cf2deab12de2` (`e1/sdk-ik-api`, Unit 1 `RF07B-IK-PUBLIC-API`)
  - `repo-contracts` (read-only): `be960cf7c5af539b2f7774121e24e288a37c6256`
  - `repo-hardware` (read-only): `c2957cecd2168d9f16f528cdcf676d977219c37a`
- **Worktree / Branch:** `debug_output/E1-SDK-020-B4-V4/u2-trj-api-workspace/repo-core-kernel`, nhánh `e1/sdk-trj-api` (`local_commit: true`, không push/merge/hardware).
- **Files Allowed (8 files theo ngoại lệ hẹp đã duyệt, product diff << 800 dòng, 0 xóa file, 0 sửa `CMakeLists.txt`):**
  1. `repo-core-kernel/include/robotcore/trajectory/DoubleSScalar.hpp` *(mới, `<=90` dòng < 100)*
  2. `repo-core-kernel/include/robotcore/trajectory/JointMotionLimits6.hpp` *(mới, `<55` dòng < 100)*
  3. `repo-core-kernel/include/robotcore/trajectory/JointPtp6.hpp` *(mới, `<60` dòng < 100)*
  4. `repo-core-kernel/src/trajectory/DoubleSScalar.hpp` *(chuyển thành forwarding shim `#pragma once` + `#include "robotcore/trajectory/DoubleSScalar.hpp"`, không xóa file)*
  5. `repo-core-kernel/src/trajectory/JointMotionLimits6.hpp` *(chuyển thành forwarding shim `#pragma once` + `#include "robotcore/trajectory/JointMotionLimits6.hpp"`, không xóa file)*
  6. `repo-core-kernel/src/trajectory/JointPtp6.hpp` *(chuyển thành forwarding shim `#pragma once` + `#include "robotcore/trajectory/JointPtp6.hpp"`, không xóa file)*
  7. `repo-core-kernel/tests/test_package_ptp6_integration.cpp` *(đổi 2 dòng `#include "../src/..."` sang public headers `"robotcore/..."`, giữ nguyên 100% logic & assertions)*
  8. `repo-core-kernel/tests/test_trajectory_public_api.cpp` *(mới, `<280` dòng < 500, auto-discovered qua CMake GLOB)*

## Design & Safety Invariants
1. **Public headers sạch, ẩn thuật toán (`CLAUDE.md` #4):** Cả 3 header dưới `include/robotcore/trajectory/` chỉ chứa POD structs/enums, khai báo hàm `noexcept` và `static_assert` cho `is_trivially_copyable_v` / `is_standard_layout_v` / `noexcept`; 100% thuật toán giữ nguyên tại `src/trajectory/{DoubleSScalar,JointPtp6}.cpp` (`0` byte thay đổi).
2. **Compile-time decoupling:** `DoubleSScalar.hpp` chỉ include STL chuẩn; `JointMotionLimits6.hpp` chỉ include `robotcore/safety/SafetyConfig.hpp` + STL chuẩn; `JointPtp6.hpp` chỉ include 2 header trajectory trên + STL chuẩn. Tuyệt đối không kéo `SafetyShield.hpp`, `RtCycle.hpp`, `RobotPackageLoader.hpp`, `Eigen`, `KDL`, `yaml-cpp` hay `spdlog`.
3. **Ranh giới an toàn chuyển động (`CHAR-DEBT-03`):** Bảo toàn ranh giới `plan_speed_scale ∈ (0, 1]` thuộc `M-TRJ` và `RtCommandV1::override_pct = 1.0f`; không thêm hardcoded robot limits; xóa hoàn toàn việc include `../src/` trong `tests/test_package_ptp6_integration.cpp`.
4. **Không xóa file / bảo toàn white-box tests:** 3 forwarding shims giữ nguyên 100% tương thích cho `test_double_s_scalar.cpp` và `test_ptp6_trajectory.cpp` mà không xóa file hay sửa assertion cũ.

## Verification Plan
1. Clean rebuild `--clean-first` trên Windows/MSVC Release (`/W4 /WX`, VS 17 2022 x64).
2. Chạy trực tiếp `test_trajectory_public_api.exe`, `test_double_s_scalar.exe`, `test_ptp6_trajectory.exe`, `test_package_ptp6_integration.exe`.
3. Chạy `./scripts/gate_local.sh --strict` qua Git Bash (`9/9` checksums, `0` RT token cấm, `2/2 + 17/17 + 4/4` CTest PASS).
4. Kiểm tra line count (`<100` dòng mỗi public header, `<500` dòng `.cpp` mới, tổng diff `<= 800`), quét `tests/` đảm bảo `test_package_ptp6_integration.cpp` không còn `../src/`, kiểm tra siblings sạch.
5. Soát chéo read-only bởi `brand-spec-reviewer` và `brand-code-reviewer`, xử lý triệt để mọi `BLOCKER`/`MAJOR`, re-verify toàn bộ trước khi local commit trên `e1/sdk-trj-api`.

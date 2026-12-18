# Plan: E3-U2-HW-PKG-EXPORT — Relocatable `robot_hardware_sim 0.1.0` CMake Package & Public `Mailbox` Surface

Trạng thái: APPROVED_IN_EXECUTION — Batch B6 (`E3-M2-B6-V4`), Antigravity V4 (`AGENTS.md` sau `ORCH-11`)
Last updated: 2026-11-23

## Scope & Governance
- **Task ID:** `E3-U2-HW-PKG-EXPORT` (Unit 2/5 của Batch B6 `E3-M2-B6-V4`)
- **Risk:** `R2` (đóng gói CMake relocatable `robot_hardware_sim 0.1.0` + đưa SPSC `Mailbox.hpp` lên public `include/simulator/`; bắt buộc `./scripts/gate_local.sh --strict`, relocated split-prefix consumer + negative version checks + zero-leak audit, và soát chéo read-only `brand-spec-reviewer` & `brand-code-reviewer` PASS `0 BLOCKER / 0 MAJOR`).
- **Repo / Parent / Branch:** `repo-hardware`, parent `e3/hw-drive-conformance` → nhánh `e3/hw-pkg-export` tại `debug_output/E3-M2-B6-V4/u2-hw-pkg-wt/repo-hardware` (`local_commit: true`, `0` xóa file, không push/merge/hardware).
- **Files Allowed (6 files theo ngoại lệ hẹp đã duyệt trên `repo-hardware`, tổng diff <= 800 dòng, header < 100 dòng, `.cpp` < 500 dòng):**
  1. `include/simulator/Mailbox.hpp` *(mới, < 100 dòng: canonical SPSC lock-free `Mailbox<T>` chuẩn ADR-006)*
  2. `simulation/Mailbox.hpp` *(cập nhật làm shim 2 dòng trỏ sang `../include/simulator/Mailbox.hpp`, `0` xóa file)*
  3. `CMakeLists.txt` *(cập nhật theo ngoại lệ đã duyệt: `VERSION 0.1.0`, tùy chọn `ROBOTHARDWARE_USE_INSTALLED_CONTRACTS` mặc định `OFF`, `GNUInstallDirs` + `CMakePackageConfigHelpers`, install/export `robot_hardware_sim`)*
  4. `cmake/robot_hardware_sim-config.cmake.in` *(mới: `find_dependency(robotcontracts 0.1 CONFIG)` + targets `robot_hardware::robot_hardware_sim` & `robot_hardware::sim`)*
  5. `tests/consumer/CMakeLists.txt` *(mới: standalone CMake consumer project không cần GTest hay source `repo-hardware`)*
  6. `tests/consumer/main.cpp` *(mới, < 500 dòng: relocated consumer kiểm chứng `SimulatedDrive` + `Mailbox<RtCommandV1>`/`Mailbox<RtFeedbackV1>` SPSC 2-thread round-trip, `initial_q`, E-stop/fault/reset)*
- **Scope OUT:** Không sửa `SimulatedDrive.{hpp,cpp}`, `abi_rt_v1.h`, 9 file niêm phong hay 6 repo gốc; giữ nguyên `PENDING_LINUX_HW`.

## Design & Packaging Invariants
1. **Zero-Delete Header Promotion:** `include/simulator/Mailbox.hpp` là nguồn canonical được cài đặt vào `<prefix>/include/simulator/Mailbox.hpp`; `simulation/Mailbox.hpp` giữ làm shim `#pragma once` + `#include "../include/simulator/Mailbox.hpp"` để bảo toàn 100% tương thích cho `PosixChannel.hpp` và `test_mailbox.cpp`.
2. **Relocatable Split-Prefix Package (`0.1.0`, `SameMinorVersion`, x64 architecture-dependent):**
   - Không dùng `ARCH_INDEPENDENT` (vì xuất static binary `robot_hardware_sim.lib`).
   - Khi `ROBOTHARDWARE_USE_INSTALLED_CONTRACTS=OFF` (mặc định), giữ nguyên `add_subdirectory(${ROBOT_CONTRACTS_ROOT} ...)` để tương thích `scripts/gate_local.sh --strict`; khi `ON` (`BUILD_TESTING=OFF`), dùng `find_package(robotcontracts 0.1 CONFIG REQUIRED)` và chỉ cài đúng 2 headers (`SimulatedDrive.hpp`, `Mailbox.hpp`), 4 `.cmake` files và `robot_hardware_sim.lib` (`0` `.pdb`, `0` path leaks).

## Verification Plan
1. TDD Red → Green cho relocated split-prefix consumer (`tests/consumer/` copy ra ngoài repo, prefix gốc của `robotcontracts` và `robot_hardware_sim` đã di dời/không còn tồn tại).
2. Clean build `--clean-first` MSVC Release `/W4 /WX`, `4/4` `repo-hardware` CTest PASS, `2/2` relocated consumer CTest PASS (`compat` + `canonical`), `5/5` negative versions (`0.2`, `1.0`, `0.1.1`, `0.0`, `COMPONENTS NonExistent`) fail-closed, `0` path leaks, `./scripts/gate_local.sh --strict` PASS và dual read-only review PASS trước local commit.

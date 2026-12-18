# RF03-CORE-PKG — Đóng gói CMake SDK relocatable & Dependency Closure cho `repo-core-kernel`

Trạng thái: COMMITTED_LOCAL_PENDING_HUMAN_SAFETY_REVIEW; STRICT_GATE_PASS; PENDING_LINUX_HW
Last updated: 2026-11-22

## Task ID & Governance
- **Unit ID:** `RF03-CORE-PKG` (Batch B1-Dài, Antigravity V4 — `AGENTS.md` sau `ORCH-11`)
- **Risk:** `R3` (chạm `repo-core-kernel/CMakeLists.txt` — vùng xây dựng & đóng gói `SafetyShield`/`RtCycle`; bắt buộc 4 nhóm test safety + `./scripts/gate_local.sh --strict` + read-only `brand-spec-reviewer` & `brand-code-reviewer` + **human safety review trước merge hoặc chạy phần cứng thật**).
- **Repo & Branch/Worktree đích:** `repo-core-kernel`, nhánh mới `e0/rf03-core-pkg` từ base `5d1c7761ffda4d120f92fdaf47692274d04fb490` trên isolated worktree sạch `debug_output/E0-SDK-PKG-V4/rf03-workspace/repo-core-kernel`.
- **Siblings chỉ đọc:** `repo-contracts` (detached `be960cf7c5af539b2f7774121e24e288a37c6256`), `repo-hardware` (detached `c2957cecd2168d9f16f528cdcf676d977219c37a`).
- **Local commit authority:** `local_commit: true` chỉ trên nhánh `e0/rf03-core-pkg` sau khi toàn bộ Done Criteria và subagent review PASS (không push/merge/hardware).

## Goal
Bổ sung gói CMake relocatable `robotcore_kernelConfig.cmake` và `robotcore_kernelConfigVersion.cmake` (`VERSION 0.1.0`, `COMPATIBILITY SameMinorVersion`, architecture-dependent cho thư viện `STATIC` x64) cho `repo-core-kernel`; chuẩn hóa target naming (`robotcore::robotcore_kernel` canonical + `robotcore::kernel` compatibility target), khai báo đầy đủ transitive dependency closure (`Eigen3`, `robotcontracts` CONFIG, `spdlog`, `yaml-cpp`, và `orocos_kdl` có điều kiện theo producer build), bổ sung tuỳ chọn `ROBOTKERNEL_USE_INSTALLED_CONTRACTS` (mặc định `OFF`) để tách sạch prefix cài đặt của core và contracts khi đóng gói SDK, và tài liệu hóa ma trận toolchain/CRT/dependency Windows/MSVC Release trong `repo-core-kernel/README.md`.

## Files Allowed (ngoại lệ hẹp `CMakeLists.txt` đã được duyệt)
1. `repo-core-kernel/CMakeLists.txt` *(sửa hẹp)*:
   - Giữ nguyên `GLOB_RECURSE src/*.cpp`, `GLOB tests/test_*.cpp`, `STATIC`, `CXX_VISIBILITY_PRESET hidden`, `VISIBILITY_INLINES_HIDDEN YES`, `/W4 /WX`.
   - Thêm `option(ROBOTKERNEL_USE_INSTALLED_CONTRACTS "..." OFF)`: `OFF` giữ `add_subdirectory(${ROBOT_CONTRACTS_ROOT} ...)`, `ON` gọi `find_package(robotcontracts 0.1 CONFIG REQUIRED)` và link `robotcontracts::robotcontracts`.
   - Thêm `target_compile_features(robotcore_kernel PUBLIC cxx_std_17)`.
   - Ghi cờ `ROBOTKERNEL_HAS_OROCOS_KDL` (`ON`/`OFF`) từ kết quả `orocos_kdl_FOUND`.
   - `include(CMakePackageConfigHelpers)`, tạo `robotcore_kernelConfig.cmake` và `robotcore_kernelConfigVersion.cmake` (`VERSION ${PROJECT_VERSION}`, `COMPATIBILITY SameMinorVersion`, không `ARCH_INDEPENDENT`) và cài vào `${CMAKE_INSTALL_LIBDIR}/cmake/robotcore_kernel`.
2. `repo-core-kernel/cmake/robotcore_kernel-config.cmake.in` *(mới)*:
   - `@PACKAGE_INIT@`, `include(CMakeFindDependencyMacro)`, `find_dependency(Eigen3 3.4)`, `find_dependency(robotcontracts 0.1 CONFIG)`, `find_dependency(spdlog)`, `find_dependency(yaml-cpp)` kèm guard `yaml-cpp::yaml-cpp` nếu chỉ có `yaml-cpp`, `if(ROBOTKERNEL_HAS_OROCOS_KDL) find_dependency(orocos_kdl) endif()`.
   - `include("${CMAKE_CURRENT_LIST_DIR}/robotcore_kernel-targets.cmake")`.
   - Guard `if(NOT TARGET robotcore::kernel)` tạo `INTERFACE IMPORTED` link `robotcore::robotcore_kernel`.
   - `check_required_components(robotcore_kernel)`.
3. `repo-core-kernel/README.md` *(mới)*: tài liệu SDK có `Trạng thái` + `Last updated`, mô tả package, target naming, Windows/MSVC Release/CRT/dependency matrix, 7-header allowlist, non-RT vs RT boundary và giới hạn (`PENDING_LINUX_HW`, no cross-compiler C++ ABI, no ACL/IP security claim).

Ước lượng product diff: ~165–200 dòng thêm+xóa (<< 800 dòng).

## Scope OUT
- Không sửa `repo-core-kernel/src/**`, `repo-core-kernel/include/**`, hoặc 11 test C++ hiện hữu.
- Không đổi `STATIC` sang `SHARED`, không đổi package version `0.1.0` hay ABI 1.
- Không sửa `repo-contracts`, `repo-hardware`, `repo-docs`, 6 repo gốc, 9 file niêm phong hay `debug_output/E0-FOUNDATION-V4/`.

## Verification & Done Criteria
1. Split-prefix relocated install: `rf03-contracts-orig` → `rf03-contracts-relocated`; build core `-DROBOTKERNEL_USE_INSTALLED_CONTRACTS=ON -DROBOTKERNEL_BUILD_TESTS=OFF` Release x64 → `rf03-core-orig` → `rf03-core-relocated` (không còn `*-orig`).
2. Installed header inventory: đúng 7 file `.hpp`, 0 file `src/`, 0 `.pdb`.
3. Smoke test từ relocated prefixes verify cả `robotcore::kernel` & `robotcore::robotcore_kernel`; negative versions (`0.2`, `1.0`, `0.1.1`, `0.0`) & unknown `COMPONENTS` fail-closed.
4. Zero-leak check (0 đường dẫn source/build/`*-orig`/`GTest`/`repo-hardware`) + `lib /LIST` archive member inventory.
5. `./scripts/gate_local.sh --strict` PASS trên `rf03-workspace` (9/9 checksums, `repo-contracts` 2/2, `repo-core-kernel` 11/11, `repo-hardware` 4/4).
6. Đủ bằng chứng 4 nhóm test safety R3 (Unit, Property 10k, Fuzz 10k + RtCycle 10k, Timing p50 < 10 µs / p99 < 50 µs).
7. Read-only `brand-spec-reviewer` & `brand-code-reviewer`: 0 BLOCKER / 0 MAJOR, re-verify đầy đủ sau lần sửa cuối.
8. Local commit trên `e0/rf03-core-pkg` với parent `5d1c7761ffda4d120f92fdaf47692274d04fb490`, clean tree, siblings & 6 repo gốc nguyên vẹn.

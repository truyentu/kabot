# RF02-CONTRACTS-PKG — Đóng gói CMake relocatable cho `repo-contracts`

Trạng thái: COMMITTED_LOCAL; STRICT_GATE_PASS; PENDING_LINUX_HW
Last updated: 2026-11-22

## Task ID & Governance
- **Unit ID:** `RF02-CONTRACTS-PKG` (Antigravity V4 — `AGENTS.md` sau `ORCH-11`)
- **Risk:** `R2` (contracts packaging; bắt buộc regression/consumer tests + relocated/negative/zero-leak checks + `./scripts/gate_local.sh --strict` + read-only `brand-spec-reviewer` & `brand-code-reviewer`)
- **Repo & Branch/Worktree đích:** `repo-contracts`, nhánh mới `e0/rf02-contracts-pkg` từ base `053982fdd9bed66688ea129036ee38969e3c1048` trên isolated worktree sạch `debug_output/E0-FOUNDATION-V4/workspace/repo-contracts`
- **Local commit authority:** `local_commit: true` chỉ trên nhánh `e0/rf02-contracts-pkg` sau khi toàn bộ verification và subagent review PASS (không push/merge/hardware)

## Goal
Bổ sung gói CMake Config/Version relocatable (`robotcontractsConfig.cmake` và `robotcontractsConfigVersion.cmake` bằng `CMakePackageConfigHelpers`, `VERSION 0.1.0`, `COMPATIBILITY SameMinorVersion`, `ARCH_INDEPENDENT`) cho `repo-contracts` v0.1.0 / ABI 1; giữ nguyên 100% `abi_rt_v1.h`, target export `robotcontracts::robotcontracts` và cung cấp target tương thích `robotcontracts::abi` trong `cmake/robotcontracts-config.cmake.in`; kèm bộ kiểm thử consumer độc lập (C11 & C++17) chứng minh build/link/run từ thư mục install đã di dời (relocated prefix) mà không cần checkout source `repo-contracts`, đồng thời từ chối fail-closed các version không tương thích và không rò rỉ đường dẫn source/build/prefix gốc.

## Files Allowed
1. `repo-contracts/CMakeLists.txt` *(sửa hẹp)*: `include(CMakePackageConfigHelpers)`, sinh và `install(FILES ...)` cho `robotcontractsConfig.cmake` và `robotcontractsConfigVersion.cmake` (`VERSION ${PROJECT_VERSION}`, `COMPATIBILITY SameMinorVersion`, `ARCH_INDEPENDENT`) vào `lib/cmake/robotcontracts`; giữ nguyên target `robotcontracts`, alias `robotcontracts::abi`, `install(EXPORT robotcontracts_targets ...)`, `install(DIRECTORY include/ ...)` và 2 test ABI hiện có.
2. `repo-contracts/cmake/robotcontracts-config.cmake.in` *(mới)*: dùng `@PACKAGE_INIT@`, `include("${CMAKE_CURRENT_LIST_DIR}/robotcontracts_targets.cmake")`, tạo `robotcontracts::abi` (`INTERFACE IMPORTED` link `robotcontracts::robotcontracts`) nếu `NOT TARGET robotcontracts::abi`, và gọi `check_required_components(robotcontracts)`.
3. `repo-contracts/tests/consumer/CMakeLists.txt` *(mới)*: project CMake độc lập nhận `-DROBOTCONTRACTS_FIND_VERSION=0.1` (mặc định), gọi `find_package(robotcontracts ${ROBOTCONTRACTS_FIND_VERSION} CONFIG REQUIRED)`, build `consumer_c` (C11, `/W4 /WX`, link `robotcontracts::abi`) và `consumer_cpp` (C++17, `/W4 /WX`, link `robotcontracts::robotcontracts`), đăng ký CTest.
4. `repo-contracts/tests/consumer/main.c` *(mới)*: consumer C11 chỉ include `<robotcontracts/abi_rt_v1.h>`, kiểm chứng `_Static_assert` đầy đủ `sizeof`/`_Alignof`/`offsetof` cho `RtHeaderV1`, `RtCommandV1`, `RtSafetyStateV1`, `RtFeedbackV1`, `<2048` budget và little-endian.
5. `repo-contracts/tests/consumer/main.cpp` *(mới)*: consumer C++17 chỉ include `<robotcontracts/abi_rt_v1.h>`, kiểm chứng `is_standard_layout`, `is_trivially_copyable`, IEEE-754 và layout/offset ABI 1.

Ước lượng product diff: ~150–230 dòng thêm+xóa (dưới trần 800 dòng).

## Scope OUT
- Không sửa bất kỳ byte nào trong `repo-contracts/include/robotcontracts/abi_rt_v1.h`, `tests/layout_checks.h`, `tests/test_abi_c.c`, `tests/test_abi_cpp.cpp`.
- Không đổi package version `0.1.0` hay ABI version `1`, không thêm trường ABI mới.
- Không sửa `repo-core-kernel`, `repo-hardware`, `repo-docs`, 6 repo gốc hay 9 file niêm phong.
- Chỉ xử lý phần `repo-contracts` packaging của `SURVEY-DEBT-01`; giữ `SURVEY-DEBT-01` ở trạng thái OPEN (cập nhật tiến độ phần contracts xong, phần core SDK/consumer-only core còn mở cho RF-03/RF-04).

## Risks & Mitigations
- **Lệch tên target build-tree (`robotcontracts::abi`) vs install-tree (`robotcontracts::robotcontracts`):** Không thể dùng `ALIAS` của non-global `IMPORTED` target trong CMake; giải pháp dùng `add_library(robotcontracts::abi INTERFACE IMPORTED)` với `INTERFACE_LINK_LIBRARIES "robotcontracts::robotcontracts"` và test thực tế cả hai target (`consumer_c` link `robotcontracts::abi`, `consumer_cpp` link `robotcontracts::robotcontracts`).
- **Rò rỉ đường dẫn source/build/install-orig:** Install vào `debug_output/E0-FOUNDATION-V4/rf02-install-orig`, di dời (move/rename) sang `debug_output/E0-FOUNDATION-V4/rf02-install-relocated` sao cho thư mục gốc không còn tồn tại; copy `tests/consumer` ra `debug_output/E0-FOUNDATION-V4/rf02-consumer-src` và build ngoài repo tại `debug_output/E0-FOUNDATION-V4/rf02-consumer-build`; quét 0 đường dẫn source/build/prefix gốc trong toàn bộ file của `rf02-install-relocated` và `rf02-consumer-build/CMakeCache.txt`.
- **Negative version checks không làm bẩn source:** Truyền `-DROBOTCONTRACTS_FIND_VERSION=0.2`, `1.0`, `0.1.1` vào thư mục build riêng dưới `debug_output/E0-FOUNDATION-V4/` và xác nhận non-zero exit + log rõ ràng.
- **Tương thích `add_subdirectory` hiện hữu:** `repo-core-kernel` và `repo-hardware` tiếp tục build/CTest 100% PASS qua `add_subdirectory(${ROBOT_CONTRACTS_ROOT} ...)`.

## Done Criteria
1. `cmake --install` vào `rf02-install-orig`, move sang `rf02-install-relocated` (prefix gốc không còn tồn tại); build & CTest PASS consumer độc lập từ bản copy ngoài repo với chỉ `CMAKE_PREFIX_PATH=<rf02-install-relocated>` trên MSVC Release `/W4 /WX` (`consumer_c` + `consumer_cpp` 2/2 PASS).
2. Negative version checks (`0.2`, `1.0`, `0.1.1`) đều fail-closed (non-zero exit), log lưu tại `debug_output/E0-FOUNDATION-V4/`.
3. Zero-leak check: 0 đường dẫn source tree, build tree hoặc `rf02-install-orig` xuất hiện trong bất kỳ file nào của `rf02-install-relocated` và `rf02-consumer-build/CMakeCache.txt`.
4. `./scripts/gate_local.sh --strict` PASS qua Git Bash (9/9 protected checksums, `repo-contracts` 2/2, `repo-core-kernel` 11/11, `repo-hardware` 4/4).
5. `brand-spec-reviewer` và `brand-code-reviewer` (read-only) soát chéo diff + evidence, 0 finding `MAJOR`/`BLOCKER` còn mở; nếu có sửa thì re-verify đầy đủ.
6. Local commit trên `e0/rf02-contracts-pkg` với parent `053982fdd9bed66688ea129036ee38969e3c1048`, `git diff --cached --check` sạch, sibling repos sạch, 6 repo gốc và 9 file niêm phong nguyên vẹn; cập nhật checkpoint, `CURRENT_STATE.md` và `DEBT.md` (giữ `SURVEY-DEBT-01` OPEN phần core SDK).

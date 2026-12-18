# RF02-CONTRACTS-PKG checkpoint — Đóng gói CMake relocatable cho `repo-contracts`
Trạng thái: COMMITTED_LOCAL; STRICT_GATE_PASS; PENDING_LINUX_HW
Last updated: 2026-11-22

## Authorization & Isolated Branch
- **Workflow:** Antigravity V4 (`AGENTS.md` sau `ORCH-11`, Gemini 4 Neon trực tiếp + native read-only `brand-spec-reviewer` & `brand-code-reviewer`).
- **Risk:** `R2` (contracts packaging, không thay đổi ABI 1).
- **Repo / Worktree / Branch:** `repo-contracts` tại `debug_output/E0-FOUNDATION-V4/workspace/repo-contracts`, nhánh `e0/rf02-contracts-pkg`.
- **Parent commit:** `053982fdd9bed66688ea129036ee38969e3c1048`
- **Local commit:** `be960cf7c5af539b2f7774121e24e288a37c6256` (`local_commit: true`, không push/merge/hardware).

## Files & Diff Summary (5 files, +243/-0 = 243 lines <= 800)
1. `CMakeLists.txt` *(sửa, 41 dòng, +17/-0)*: `include(CMakePackageConfigHelpers)`, sinh và install `robotcontractsConfig.cmake` và `robotcontractsConfigVersion.cmake` (`VERSION 0.1.0`, `COMPATIBILITY SameMinorVersion`, `ARCH_INDEPENDENT`) vào `lib/cmake/robotcontracts`; giữ nguyên target `robotcontracts`, alias `robotcontracts::abi`, export `robotcontracts_targets` và 2 ABI test gốc.
2. `cmake/robotcontracts-config.cmake.in` *(mới, 12 dòng)*: `@PACKAGE_INIT@`, include `${CMAKE_CURRENT_LIST_DIR}/robotcontracts_targets.cmake`, tạo target tương thích `robotcontracts::abi` (`INTERFACE IMPORTED` -> `robotcontracts::robotcontracts`) có guard `if(NOT TARGET ...)`, gọi `check_required_components(robotcontracts)`.
3. `tests/consumer/CMakeLists.txt` *(mới, 31 dòng)*: project CMake độc lập nhận `-DROBOTCONTRACTS_FIND_VERSION=0.1`, `find_package(robotcontracts ... CONFIG REQUIRED)`, build `consumer_c` (C11, `/W4 /WX`, link `robotcontracts::abi`) và `consumer_cpp` (C++17, `/W4 /WX`, link `robotcontracts::robotcontracts`), đăng ký CTest.
4. `tests/consumer/main.c` *(mới, 90 dòng)*: consumer C11 độc lập chỉ include `<robotcontracts/abi_rt_v1.h>`, kiểm chứng đầy đủ `_Static_assert` layout/offset/size/align/budget + little-endian + constants.
5. `tests/consumer/main.cpp` *(mới, 93 dòng)*: consumer C++17 độc lập chỉ include `<robotcontracts/abi_rt_v1.h>`, kiểm chứng đầy đủ `is_standard_layout`, `is_trivially_copyable`, IEEE-754 và layout ABI 1.
- `include/robotcontracts/abi_rt_v1.h`, `tests/layout_checks.h`, `tests/test_abi_c.c`, `tests/test_abi_cpp.cpp`: 100% nguyên vẹn.

## Verification Evidence (Windows/MSVC Release `/W4 /WX`)
- **Relocated Prefix Consumer Build & CTest (`debug_output/E0-FOUNDATION-V4/rf02_consumer_ctest.log`, `rf02_checks.json`):**
  - Install vào `rf02-install-orig`, di dời (move) sang `rf02-install-relocated` (prefix gốc không còn tồn tại).
  - Copy `tests/consumer` ra ngoài repo (`rf02-consumer-src`), build & CTest chỉ với `CMAKE_PREFIX_PATH=<rf02-install-relocated>`: **2/2 PASS** (`consumer_c` link `robotcontracts::abi`, `consumer_cpp` link `robotcontracts::robotcontracts`).
- **Negative Version Checks (fail-closed, không sửa nguồn consumer):**
  - `-DROBOTCONTRACTS_FIND_VERSION=0.2` → **EXIT 1** (`rf02_neg_0_2.log`)
  - `-DROBOTCONTRACTS_FIND_VERSION=1.0` → **EXIT 1** (`rf02_neg_1_0.log`)
  - `-DROBOTCONTRACTS_FIND_VERSION=0.1.1` → **EXIT 1** (`rf02_neg_0_1_1.log`)
  - `-DROBOTCONTRACTS_FIND_VERSION=0.0` → **EXIT 1** (`rf02_neg_0_0.log`)
- **Zero-Leak Check (`rf02_checks.json`):** `leak_count: 0` trên cả 4 file cài đặt (`abi_rt_v1.h`, `robotcontracts_targets.cmake`, `robotcontractsConfig.cmake`, `robotcontractsConfigVersion.cmake`) và `rf02-consumer-build/CMakeCache.txt`.
- **Strict Local Gate (`./scripts/gate_local.sh --strict` qua Git Bash):** **PASS** (`Protected checksums: 9/9 PASS`, `repo-contracts` 2/2, `repo-core-kernel` 11/11, `repo-hardware` 4/4 — chứng minh tương thích `add_subdirectory`).
- **Native Subagent Cross-Review (Read-Only):**
  - `brand-spec-reviewer`: **PASS** (0 BLOCKER, 0 MAJOR, 2 MINOR)
  - `brand-code-reviewer`: **PASS** (0 BLOCKER, 0 MAJOR, 3 MINOR)
- **Integrity:** Worktree sạch sau commit, `git diff --cached --check` sạch, sibling repos sạch, 6 repo gốc và 9 file niêm phong tại root 100% nguyên vẹn (`debug_output/E0-FOUNDATION-V4/verification.json`).

## Limits & Debt Disposition
- `SURVEY-DEBT-01`: Giữ **OPEN** (phần `repo-contracts` Config/Version/relocated consumer đã hoàn tất trên `e0/rf02-contracts-pkg` @ `be960cf7`; phần `repo-core-kernel` SDK packaging & no-core consumer build còn mở cho `RF-03`/`RF-04`).
- Giữ nguyên `PENDING_LINUX_HW` (chưa kiểm chứng GCC/Clang trên Linux case-sensitive, Linux `PREEMPT_RT` hay `gcovr` coverage).

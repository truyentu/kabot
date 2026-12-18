# RF04-SDK-CONSUMER checkpoint — Consumer Acceptance độc lập từ Relocated Prefix

Trạng thái: COMMITTED_LOCAL; STRICT_GATE_PASS; PENDING_LINUX_HW
Last updated: 2026-11-22

## Authorization & Isolated Branch
- **Workflow:** Antigravity V4 (`AGENTS.md` sau `ORCH-11`, Gemini 4 Neon trực tiếp + native read-only `brand-spec-reviewer` & `brand-code-reviewer`).
- **Batch:** Batch B1-Dài (`RF03-CORE-PKG` → `RF04-SDK-CONSUMER` → `CHAR-02-SCALAR`), `local_commit: true`.
- **Risk:** `R2` (consumer acceptance độc lập & tài liệu kiểm chứng; không sửa `CMakeLists.txt` lõi, `include/` hay `src/`).
- **Repo / Worktree / Branch:** `repo-core-kernel` tại `debug_output/E0-SDK-PKG-V4/rf04-workspace/repo-core-kernel`, nhánh `e0/rf04-sdk-consumer`.
- **Parent commit:** `6b988836d3352502019c8354b73c497856c327fe` (`e0/rf03-core-pkg`).
- **Local commit:** `224467b7d92bd3c822b6e0e35dbf1ab537d26dc5` (`local_commit: true`, không push/merge/hardware).
- **Read-only siblings:** `repo-contracts` @ `be960cf7c5af539b2f7774121e24e288a37c6256`, `repo-hardware` @ `c2957cecd2168d9f16f528cdcf676d977219c37a` (sạch, HEAD không đổi).

## Files & Diff Summary (5 files, +546/-1 = 547 lines << 800)
1. `tests/sdk_consumer/CMakeLists.txt` *(mới, 42 dòng)*: standalone CMake project (`find_package(robotcore_kernel ${ROBOTCORE_FIND_VERSION} CONFIG REQUIRED)`), `/W4 /WX`, 0 `GTest`, 0 `repo-hardware`, build & CTest 3 targets (`sdk_consumer` → `robotcore::kernel`, `sdk_consumer_canonical` → `robotcore::robotcore_kernel`, `sdk_consumer_config_only` với `-DSDK_CONSUMER_SAFETY_CONFIG_ONLY=1`).
2. `tests/sdk_consumer/main.cpp` *(mới, 399 dòng < 400)*: kiểm chứng compile-time decoupling `SafetyConfig.hpp` (nhánh `SDK_CONSUMER_SAFETY_CONFIG_ONLY`) và đầy đủ valid + negative/fail-closed cho `LoadRobotPackage`, `ComputeForwardKinematics` (golden `q=0` + rigid transform + nonsingular + NaN/bad-shape), `ComputeGeometricJacobian` (finite-difference linear/spatial angular + NaN/bad-shape), `RtCycle::Prepare` (accept + E-stop/stale fb/stale cmd/replay seq/bad cmd&fb ABI/NaN/seam_offset) và `SafetyShield::Verify` (accept + joint/process/cartesian/singularity/E-stop) với đủ 5 cờ safety bật.
3. `tests/sdk_consumer/fixtures/robot_package_valid.yaml` *(mới, 58 dòng)*: synthetic 6-axis standard-DH fixture (truy nguyên từ `tests/fixtures/robot_package_valid.yaml`, 5 cờ `check_*=true`, `hard_reject`).
4. `tests/sdk_consumer/fixtures/robot_package_invalid.yaml` *(mới, 10 dòng)*: synthetic invalid empty-joints fixture.
5. `README.md` *(sửa hẹp, +37/-1)*: hướng dẫn tái lập relocated no-core consumer build/CTest, 4 negative version checks, zero-leak audit và bảng kiểm kê thực tế artifact/PE DLL.
- `CMakeLists.txt`, `cmake/`, `include/**`, `src/**`, 11 test gốc: 100% nguyên vẹn.

## Verification Evidence (Windows/MSVC Release `/W4 /WX`, VS 17 2022 x64, MSVC 19.40)
- **Relocated No-Core Consumer Build & CTest (`rf04_consumer_ctest.log`, `rf04-consumer-src-v2` / `rf04-consumer-build-v2`):**
  - `rf04-contracts-orig` → `rf04-contracts-relocated` và `rf04-core-orig` → `rf04-core-relocated` (`orig_dirs_absent: true, true`).
  - Copy `tests/sdk_consumer/` ra ngoài repo (`rf04-consumer-src-v2`), build & CTest chỉ với `CMAKE_PREFIX_PATH=<rf04-core-relocated>;<rf04-contracts-relocated>` + `vcpkg.cmake`: **3/3 PASS** (`sdk_consumer_compat`, `sdk_consumer_canonical`, `sdk_consumer_config_only`).
  - `CL.read.1.tlog` của `sdk_consumer_config_only` xác nhận trình biên dịch chỉ đọc `RobotPackageLoader.hpp`, `KinematicsTypes.hpp`, `SafetyConfig.hpp` và `abi_rt_v1.h`, không mở `SafetyShield.hpp`.
- **Negative SDK Version Checks (`rf04_neg_{0_2,1_0,0_1_1,0_0}.log`, `rf04_checks.json`):** `4/4` fail-closed (`exit_code = 1` tại `find_package`).
- **Zero-Leak & Artifact/PE DLL Inventory (`rf04_checks.json`):**
  - `installed_headers_exact_match: true` (7 `.hpp`), `pdb_files: []`, `archive_members`: 6 `.obj` production.
  - `leak_count: 0` trên toàn bộ **31 files quét** (`include/`, `lib/cmake/`, `CMakeCache.txt`, `*.vcxproj`, `*.tlog` của cả 3 targets).
  - `dumpbin /DEPENDENTS sdk_consumer.exe`: `yaml-cpp.dll` + MSVC/Windows Release CRT (`MSVCP140.dll`, `VCRUNTIME140.dll`, `VCRUNTIME140_1.dll`, `api-ms-win-crt-*.dll`, `KERNEL32.dll`); `applocal_dlls_in_release_dir: ["yaml-cpp.dll"]`.
- **Strict Local Gate (`./scripts/gate_local.sh --strict` qua Git Bash, `rf04_gate_strict.log`):** **PASS** (`Protected checksums: 9/9 PASS`, `repo-contracts` 2/2, `repo-core-kernel` 11/11, `repo-hardware` 4/4).
- **Native Subagent Cross-Review (Read-Only):**
  - Vòng 1: `brand-code-reviewer` PASS (0 BLOCKER, 0 MAJOR, 5 MINOR); `brand-spec-reviewer` gắn 1 MAJOR (thiếu mục `zero-leak audit` trong `README.md`) + 4 MINOR.
  - Sau khi khắc phục toàn bộ MAJOR + MINOR và re-verify đầy đủ (`rf04-consumer-build-v2` + `rf04_gate_strict.log` + `rf04_checks.json`):
    - `brand-spec-reviewer` (Vòng 2): **PASS** (`0 BLOCKER`, `0 MAJOR`, `0 MINOR`).
    - `brand-code-reviewer` (Vòng 2): **PASS** (`0 BLOCKER`, `0 MAJOR`, `0 MINOR`).

## Limits & Debt Disposition
- `SURVEY-DEBT-01`: chuyển sang **`CLOSED_ON_BRANCH`** (`e0/rf02-contracts-pkg` @ `be960cf7` + `e0/rf03-core-pkg` @ `6b988836` + `e0/rf04-sdk-consumer` @ `224467b7`; chờ human safety review R3 cho `RF01`/`RF03` và merge).
- Giữ nguyên giới hạn `PENDING_LINUX_HW` (chưa chứng nhận Linux GCC/Clang, `PREEMPT_RT`, GCC/`gcovr` coverage), `STRUCT-DEBT-02`, và không claim ACL/CI token isolation hay bảo mật chống dịch ngược nhị phân.

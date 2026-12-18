# RF03-CORE-PKG checkpoint — Đóng gói CMake SDK relocatable cho `repo-core-kernel`

Trạng thái: COMMITTED_LOCAL_PENDING_HUMAN_SAFETY_REVIEW; STRICT_GATE_PASS; PENDING_LINUX_HW
Last updated: 2026-11-22

## Authorization & Isolated Branch
- **Workflow:** Antigravity V4 (`AGENTS.md` sau `ORCH-11`, Gemini 4 Neon trực tiếp + native read-only `brand-spec-reviewer` & `brand-code-reviewer`).
- **Batch:** Batch B1-Dài (`RF03-CORE-PKG` → `RF04-SDK-CONSUMER` → `CHAR-02-SCALAR`), đã duyệt ngoại lệ hẹp sửa `repo-core-kernel/CMakeLists.txt` và `local_commit: true`.
- **Risk:** `R3` (chạm build/packaging vùng safety/RT; **bắt buộc human safety review trước merge hoặc chạy phần cứng thật**).
- **Repo / Worktree / Branch:** `repo-core-kernel` tại `debug_output/E0-SDK-PKG-V4/rf03-workspace/repo-core-kernel`, nhánh `e0/rf03-core-pkg`.
- **Parent commit:** `5d1c7761ffda4d120f92fdaf47692274d04fb490` (`e0/rf01-safety-config`).
- **Local commit:** `6b988836d3352502019c8354b73c497856c327fe` (`local_commit: true`, không push/merge/hardware).
- **Read-only siblings:** `repo-contracts` @ `be960cf7c5af539b2f7774121e24e288a37c6256`, `repo-hardware` @ `c2957cecd2168d9f16f528cdcf676d977219c37a` (sạch, HEAD không đổi).

## Files & Diff Summary (3 files, +130/-8 = 138 lines << 800)
1. `CMakeLists.txt` *(sửa hẹp theo ngoại lệ đã duyệt, +41/-8)*: thêm `option(ROBOTKERNEL_USE_INSTALLED_CONTRACTS OFF)` (mặc định `OFF` giữ `add_subdirectory`, `ON` gọi `find_package(robotcontracts 0.1 CONFIG REQUIRED)`), `target_compile_features(robotcore_kernel PUBLIC cxx_std_17)`, cờ `ROBOTKERNEL_HAS_OROCOS_KDL` (`ON`/`OFF`), `$<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>`, sinh & install `robotcore_kernelConfig.cmake` và `robotcore_kernelConfigVersion.cmake` (`0.1.0`, `SameMinorVersion`, architecture-dependent 64-bit) vào `${CMAKE_INSTALL_LIBDIR}/cmake/robotcore_kernel`. Giữ nguyên `GLOB_RECURSE src/*.cpp`, `GLOB tests/test_*.cpp`, `STATIC`, hidden visibility, `/W4 /WX`.
2. `cmake/robotcore_kernel-config.cmake.in` *(mới, 31 dòng)*: `@PACKAGE_INIT@`, `find_dependency` đầy đủ (`Eigen3 3.4`, `robotcontracts 0.1 CONFIG`, `spdlog`, `yaml-cpp` + compat guard `yaml-cpp::yaml-cpp`, `orocos_kdl` có điều kiện theo `@ROBOTKERNEL_HAS_OROCOS_KDL@`), include `robotcore_kernel-targets.cmake`, compat target `robotcore::kernel` → `robotcore::robotcore_kernel`, `check_required_components(robotcore_kernel)`.
3. `README.md` *(mới, 58 dòng)*: có `Trạng thái` + `Last updated`, mô tả package, target naming, ma trận Windows/MSVC Release/CRT/vcpkg, 7-header allowlist, hướng dẫn split-prefix install và giới hạn tường minh.
- `src/**`, `include/**`, 11 test C++ gốc: 100% nguyên vẹn.

## Verification Evidence (Windows/MSVC Release `/W4 /WX`, VS 17 2022 x64, MSVC 19.40)
- **Strict Local Gate (`./scripts/gate_local.sh --strict` qua Git Bash):** **PASS** (`debug_output/E0-SDK-PKG-V4/rf03_gate_strict.log`)
  - Protected checksums: `9/9 PASS` (trước và sau build/test); 0 RT/safety forbidden tokens
  - `repo-contracts`: `2/2 PASS`, `repo-core-kernel`: **`11/11 PASS`**, `repo-hardware`: `4/4 PASS`
- **4 nhóm test safety R3 (`debug_output/E0-SDK-PKG-V4/rf03_ctest_verbose.log`):**
  - **Unit:** `SafetyShield` (20/20), `SafetyCoverage` (9/9), `SafetyConfigApi` (4/4), `RobotPackageLoader` (10/10), `RtCycle` (11/11) — PASS.
  - **Property:** `NonfiniteAnyActiveInputRejected` + `BoundsVelocityAccelerationAndDeterminism10k` (10k) — PASS.
  - **Fuzz:** `NoCrashNoThrow10kBitPatterns` (10k) + `RtCycle.InvalidAbiFuzz10kAlwaysHoldsWithDiagnostic` (10k) — PASS.
  - **Timing:** `Under50usWorstCase` (`p50=1.9 µs < 10 µs`, `p99=3.4 µs < 50 µs`, `p999=12.1 µs`, `max=633.2 µs`); `NonsingularGeometryAndProcessUnder50us` (`p50=6.7 µs < 10 µs`, `p99=10.2 µs < 50 µs`, `p999=35.9 µs`, `max=889.5 µs`) — PASS.
- **Split-Prefix Relocated Install, Smoke, Negative & Zero-Leak (`rf03_checks.json`, `rf03_smoke_run.log`):**
  - `rf03-contracts-orig` → `rf03-contracts-relocated` và `rf03-core-orig` → `rf03-core-relocated` (`orig_dirs_absent: true, true`).
  - Installed header inventory: **đúng 7 file `.hpp`** allowlist (`installed_headers_exact_match: true`), `0` `.pdb`, `lib /LIST` đúng 6 `.obj` production.
  - Smoke runtime (`rf03_smoke_run.log`): `smoke_compat.exe` (`robotcore::kernel`, `exit_code=0`, `RF03_SMOKE_PASS`) và `smoke_canonical.exe` (`robotcore::robotcore_kernel`, `exit_code=0`, `RF03_SMOKE_PASS`).
  - Nhánh `ROBOTKERNEL_HAS_OROCOS_KDL=OFF` (`-DCMAKE_DISABLE_FIND_PACKAGE_orocos_kdl=TRUE`): `config_has_orocos_kdl_off: true`, `targets_references_orocos_kdl: false`, cả 2 smoke binary `exit_code=0` (`RF03_SMOKE_PASS`).
  - Negative checks (5/5 fail-closed, `exit_code=1`): `0.2`, `1.0`, `0.1.1`, `0.0`, và `COMPONENTS NonExistent` (`rf03_neg_*.log`).
  - Zero-leak scan: `leak_count: 0`.
- **Native Subagent Cross-Review (Read-Only):**
  - `brand-code-reviewer`: **PASS** (0 BLOCKER, 0 MAJOR, 4 MINOR).
  - `brand-spec-reviewer`: vòng 1 gắn 1 MAJOR thiếu persisted smoke runtime log → đã bổ sung `rf03_smoke_run.log` + `nokdl` verification + cập nhật `rf03_checks.json` (không sửa code sản phẩm) → vòng 2 **PASS** (0 BLOCKER, 0 MAJOR, 1 MINOR non-blocking).

## Limits & Debt Disposition
- `SURVEY-DEBT-01`: giữ **OPEN** cho tới khi hoàn tất `RF04-SDK-CONSUMER` (phần core packaging đã hoàn tất trên `e0/rf03-core-pkg` @ `6b988836`).
- **Bắt buộc human safety review (R3)** trước khi merge `e0/rf03-core-pkg` hoặc chạy phần cứng thật; giữ nguyên `PENDING_LINUX_HW` và `STRUCT-DEBT-02`.

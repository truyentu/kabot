# RF04-SDK-CONSUMER — Consumer Acceptance độc lập từ Relocated Prefix

Trạng thái: COMMITTED_LOCAL; STRICT_GATE_PASS; PENDING_LINUX_HW
Last updated: 2026-11-22

## Task ID & Governance
- **Unit ID:** `RF04-SDK-CONSUMER` (Batch B1-Dài, Antigravity V4 — `AGENTS.md` sau `ORCH-11`)
- **Risk:** `R2` (consumer acceptance độc lập & tài liệu kiểm chứng; không sửa `CMakeLists.txt` lõi, `include/` hay `src/` của `repo-core-kernel`; bắt buộc relocated consumer acceptance + negative + zero-leak + `./scripts/gate_local.sh --strict` + read-only `brand-spec-reviewer` & `brand-code-reviewer`).
- **Repo & Branch/Worktree đích:** `repo-core-kernel`, nhánh mới `e0/rf04-sdk-consumer` từ parent `6b988836d3352502019c8354b73c497856c327fe` (`e0/rf03-core-pkg`) trên isolated worktree sạch `debug_output/E0-SDK-PKG-V4/rf04-workspace/repo-core-kernel`.
- **Siblings chỉ đọc:** `repo-contracts` (detached `be960cf7c5af539b2f7774121e24e288a37c6256`), `repo-hardware` (detached `c2957cecd2168d9f16f528cdcf676d977219c37a`).
- **Local commit authority:** `local_commit: true` chỉ trên nhánh `e0/rf04-sdk-consumer` sau khi toàn bộ Done Criteria và subagent review PASS (không push/merge/hardware).

## Goal
Xây dựng project consumer C++17 độc lập tại `repo-core-kernel/tests/sdk_consumer/` (không dùng GTest, không checkout/include source `repo-core-kernel` hay `repo-hardware`) tiêu thụ `robotcore_kernel` + `robotcontracts` chỉ từ relocated install prefixes trên Windows/MSVC Release `/W4 /WX`; kiểm chứng đầy đủ valid & negative/fail-closed cho `RobotPackageLoader`, `ForwardKinematics`, `GeometricJacobian`, `RtCycle::Prepare`, `SafetyShield::Verify`, compile-time decoupling của `SafetyConfig.hpp` từ installed header, cả 2 target `robotcore::kernel` & `robotcore::robotcore_kernel`, negative SDK versions, zero-leak đường dẫn và kiểm kê thực tế artifact/PE DLL (`dumpbin /DEPENDENTS`, `lib /LIST`).

## Files Allowed (5 files, không sửa `repo-core-kernel/CMakeLists.txt`)
1. `repo-core-kernel/tests/sdk_consumer/CMakeLists.txt` *(mới)*: standalone CMake project, `find_package(robotcore_kernel ${ROBOTCORE_FIND_VERSION} CONFIG REQUIRED)`, `/W4 /WX`, build & đăng ký CTest cho 3 executable: `sdk_consumer` (link `robotcore::kernel`), `sdk_consumer_canonical` (link `robotcore::robotcore_kernel`), `sdk_consumer_config_only` (`-DSDK_CONSUMER_SAFETY_CONFIG_ONLY=1` chứng minh decoupling `SafetyConfig.hpp` từ installed headers).
2. `repo-core-kernel/tests/sdk_consumer/main.cpp` *(mới, <400 dòng)*: toàn bộ valid & negative/fail-closed tests bằng contract-driven mock feedback (0 GTest, 0 hardware source).
3. `repo-core-kernel/tests/sdk_consumer/fixtures/robot_package_valid.yaml` *(mới)*: synthetic 6-axis standard-DH fixture (đủ 5 cờ safety `true`, `strictness: hard_reject`, truy nguyên từ `tests/fixtures/robot_package_valid.yaml`).
4. `repo-core-kernel/tests/sdk_consumer/fixtures/robot_package_invalid.yaml` *(mới)*: synthetic invalid fixture (empty joints, truy nguyên từ `tests/fixtures/robot_package_invalid.yaml`).
5. `repo-core-kernel/README.md` *(sửa hẹp)*: bổ sung hướng dẫn tái lập relocated no-core consumer build/CTest, negative version checks, zero-leak audit và bảng kiểm kê thực tế artifact/DLL.

Ước lượng product diff: ~420–500 dòng thêm+xóa (<< 800 dòng).

## Scope OUT
- Không sửa `repo-core-kernel/CMakeLists.txt`, `cmake/`, `include/**`, `src/**`, hay 11 test gốc trong `tests/test_*.cpp`.
- Không dùng GTest, `repo-hardware`, UI/IPC, IK/trajectory mới hay hardware I/O.
- Không sửa `repo-contracts`, `repo-hardware`, `repo-docs`, 6 repo gốc hay 9 file niêm phong.

## Done Criteria
1. Split-prefix relocated install (`rf04-contracts-orig` → `rf04-contracts-relocated`, `rf04-core-orig` → `rf04-core-relocated`; cả 2 `*-orig` không còn tồn tại); copy `tests/sdk_consumer/` ra `debug_output/E0-SDK-PKG-V4/rf04-consumer-src` ngoài repo; build & CTest Release `/W4 /WX` đạt **3/3 PASS** (`sdk_consumer`, `sdk_consumer_canonical`, `sdk_consumer_config_only`).
2. Toàn bộ kịch bản valid & negative/fail-closed cho Config/FK/Jacobian/RtCycle/SafetyShield + decoupling `SafetyConfig.hpp` đều PASS với đầy đủ 5 cờ safety bật.
3. Negative SDK version checks (`0.2`, `1.0`, `0.1.1`, `0.0`) đều fail-closed (`exit != 0`).
4. Zero-leak check trên `rf04-consumer-build/CMakeCache.txt`, `*.vcxproj`, `*.tlog` và installed prefix: **0** tham chiếu đến source/build/`*-orig`/`GTest`/`repo-hardware`; kèm inventory `dumpbin /DEPENDENTS`, `lib /LIST`, 0 `.pdb`.
5. `./scripts/gate_local.sh --strict` PASS trên `rf04-workspace` (9/9 checksums, 2/2 + 11/11 + 4/4).
6. Read-only `brand-spec-reviewer` & `brand-code-reviewer`: 0 BLOCKER / 0 MAJOR, re-verify đầy đủ sau lần sửa cuối.
7. Local commit trên `e0/rf04-sdk-consumer` (parent `6b988836d3352502019c8354b73c497856c327fe`), clean tree, siblings & 6 repo gốc nguyên vẹn; cập nhật `DEBT.md` (`SURVEY-DEBT-01` → `CLOSED_ON_BRANCH`).

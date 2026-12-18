# Plan: E1-SDK-020-ACCEPTANCE — Nâng Gói CMake SDK `0.2.0` & Consumer Acceptance E1 End-to-End từ Relocated Prefix

Trạng thái: APPROVED_IN_EXECUTION — Batch B4 (`E1-SDK-020-B4-V4`), Antigravity V4 (`AGENTS.md` sau `ORCH-11`)
Last updated: 2026-11-23

## Scope & Governance
- **Task ID:** `E1-SDK-020-ACCEPTANCE` (Unit 3/3 của Batch B4 `E1-SDK-020-B4-V4`)
- **Risk:** `R3` (chạm `repo-core-kernel/CMakeLists.txt` vùng đóng gói binary safety/RT; bắt buộc `./scripts/gate_local.sh --strict`, relocated consumer matrix cả `KDL=ON` & `KDL=OFF`, negative version checks, zero-leak & PE/archive inventory, soát chéo read-only `brand-spec-reviewer` & `brand-code-reviewer`, và human safety review trước merge/hardware).
- **Base commits:**
  - `repo-core-kernel`: `3cd71758a9381afb9e1841aa427c9f6434cf6274` (`e1/sdk-trj-api`, Unit 2 `E1-TRJ-PUBLIC-API`)
  - `repo-contracts` (read-only): `be960cf7c5af539b2f7774121e24e288a37c6256`
  - `repo-hardware` (read-only): `c2957cecd2168d9f16f528cdcf676d977219c37a`
- **Worktree / Branch:** `debug_output/E1-SDK-020-B4-V4/u3-sdk-020-workspace/repo-core-kernel`, nhánh `e1/sdk-020-acceptance` (`local_commit: true`, không push/merge/hardware).
- **Files Allowed (6 files, kèm ngoại lệ hẹp đã duyệt sửa đúng 1 dòng `VERSION 0.2.0` trong `CMakeLists.txt`, product diff << 800 dòng, 0 xóa file):**
  1. `repo-core-kernel/CMakeLists.txt` *(ngoại lệ hẹp: đổi đúng 1 dòng `VERSION 0.1.0` → `VERSION 0.2.0`)*
  2. `repo-core-kernel/README.md` *(cập nhật package version `0.2.0`, allowlist **11** public headers, static archive **9** `.obj`, negative version matrix cho `0.2.0` và hướng dẫn kiểm chứng)*
  3. `repo-core-kernel/tests/sdk_consumer/CMakeLists.txt` *(đổi default `ROBOTCORE_FIND_VERSION "0.2"`, truyền thêm đường dẫn `robot_package_legacy_no_jerk.yaml` cho consumer)*
  4. `repo-core-kernel/tests/sdk_consumer/main.cpp` *(mở rộng `<500` dòng: giữ nguyên 100% bài kiểm tra E0 + bổ sung kiểm chứng E1 Pieper IK, `JointMotionLimits6`, `JointPtp6`, E2E Cartesian IK → PTP6 → `RtCycle::Prepare` → `SafetyShield` dưới đủ 5 cờ `HARD_REJECT`, và fail-closed legacy 0/6 thiếu jerk)*
  5. `repo-core-kernel/tests/sdk_consumer/fixtures/robot_package_valid.yaml` *(bổ sung `max_jerk_deg_s3` cho đủ 6 khớp khớp `tests/fixtures/robot_package_valid.yaml`)*
  6. `repo-core-kernel/tests/sdk_consumer/fixtures/robot_package_legacy_no_jerk.yaml` *(mới, bảo toàn bài kiểm tra tương thích ngược `has_jerk_limits == false` & fail-closed `INVALID_JERK_LIMITS` tại `BuildJointMotionLimits6`)*

## Design & Acceptance Matrix
1. **Semantic Versioning `0.2.0` (`SameMinorVersion`):** Phản ánh trung thực việc mở rộng `RobotPackage` (`MotionLimitsConfig`) và 4 public headers mới của Milestone E1 (`AnalyticalPieperIK.hpp`, `DoubleSScalar.hpp`, `JointMotionLimits6.hpp`, `JointPtp6.hpp`). Gói `0.2.0` chấp nhận yêu cầu `0.2` / `0.2.0`, và từ chối fail-closed `0.1`, `0.2.1`, `0.3`, `1.0`, `0.0`, cũng như `COMPONENTS NonExistent`.
2. **No-Core Relocated Consumer (`tests/sdk_consumer/`):**
   - Cài đặt `repo-contracts` (`0.1.0`) và `repo-core-kernel` (`0.2.0`) vào split prefixes `*-orig`, di dời bằng `Move-Item` sang `*-relocated` (`orig_dirs_absent == true`, không xóa file).
   - Copy `tests/sdk_consumer/` ra thư mục ngoài repo, build & chạy CTest Release `/W4 /WX` (0 GTest, 0 `repo-hardware`) đạt **3/3 PASS** (`sdk_consumer_compat`, `sdk_consumer_canonical`, `sdk_consumer_config_only`) trên cả 2 chế độ producer `KDL=ON` và `KDL=OFF`.
   - `CL.read.1.tlog` của `sdk_consumer_config_only` xác nhận chỉ đọc `RobotPackageLoader.hpp`, `KinematicsTypes.hpp`, `SafetyConfig.hpp`, `abi_rt_v1.h` (không mở `SafetyShield.hpp`, `AnalyticalPieperIK.hpp` hay `JointPtp6.hpp`).
3. **Artifact & Zero-Leak Inventory:** Installed prefix có đúng **11** file `.hpp` allowlist (`installed_headers_exact_11 == true`), **`0` `.pdb`**, `lib /LIST` đúng **9 `.obj`** production, `dumpbin /DEPENDENTS` xác nhận PE runtime imports sạch, và **`0` path leaks** trên toàn bộ `.cmake`, `CMakeCache.txt`, `.vcxproj`, `.tlog`.

## Verification Plan
1. Clean rebuild `--clean-first` trên Windows/MSVC Release (`/W4 /WX`) & chạy `./scripts/gate_local.sh --strict` qua Git Bash (`9/9` checksums, `0` RT token cấm, `2/2 + 17/17 + 4/4` CTest PASS).
2. Thực thi trọn bộ split-prefix relocated consumer (`KDL=ON` và `KDL=OFF`), 6 negative find_package checks (`0.1`, `0.2.1`, `0.3`, `1.0`, `0.0`, `NonExistent`), zero-leak scan và PE/archive inventory, lưu evidence vào `debug_output/E1-SDK-020-B4-V4/u3_checks.json`.
3. Soát chéo read-only bởi `brand-spec-reviewer` và `brand-code-reviewer`, xử lý triệt để mọi `BLOCKER`/`MAJOR`, re-verify toàn bộ trước khi local commit trên `e1/sdk-020-acceptance`.

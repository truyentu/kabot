# E1-SDK-020-ACCEPTANCE checkpoint — Nâng Gói CMake SDK `0.2.0` & Consumer Acceptance E1 End-to-End từ Relocated Prefix

Trạng thái: COMMITTED_LOCAL; STRICT_GATE_PASS; PENDING_HUMAN_SAFETY_REVIEW_R3; PENDING_LINUX_HW
Last updated: 2026-11-23

## Authorization & Isolated Branch
- **Workflow:** Antigravity V4 (`AGENTS.md` sau `ORCH-11`, trực tiếp + native read-only `brand-spec-reviewer` & `brand-code-reviewer`).
- **Batch:** Batch B4 (`E1-SDK-020-B4-V4`: `RF07B-IK-PUBLIC-API` → `E1-TRJ-PUBLIC-API` → `E1-SDK-020-ACCEPTANCE`), `local_commit: true`, đã duyệt ngoại lệ hẹp 1 dòng `VERSION 0.2.0` trong `repo-core-kernel/CMakeLists.txt`.
- **Risk:** `R3` (chạm `CMakeLists.txt` vùng đóng gói binary safety/RT; **bắt buộc human safety review trước merge hoặc chạy phần cứng thật**).
- **Repo / Worktree / Branch:** `repo-core-kernel` tại `debug_output/E1-SDK-020-B4-V4/u3-sdk-020-workspace/repo-core-kernel`, nhánh `e1/sdk-020-acceptance`.
- **Parent commit:** `3cd71758a9381afb9e1841aa427c9f6434cf6274` (`e1/sdk-trj-api`).
- **Local commit:** `77a145a54b238fb17fd59f9ffd11dac9402d9b0c` (`local_commit: true`, không push/merge/hardware).
- **Read-only siblings:** `repo-contracts` @ `be960cf7c5af539b2f7774121e24e288a37c6256`, `repo-hardware` @ `c2957cecd2168d9f16f528cdcf676d977219c37a` (sạch, HEAD không đổi).

## Files & Diff Summary (6 files, +295/-137 = 432 lines << 800, 0 xóa file, 0 sửa include/** hay src/**)
1. `CMakeLists.txt` *(+1/-1, tổng 231 dòng)*: đổi đúng 1 dòng `VERSION 0.1.0` → `VERSION 0.2.0` (`SameMinorVersion`, x64 `STATIC`, hidden visibility).
2. `README.md` *(+29/-25, tổng 98 dòng)*: cập nhật gói `0.2.0`, allowlist **11** public headers, static archive **9** `.obj`, ma trận **6/6** negative checks (`0.1`, `0.2.1`, `0.3`, `1.0`, `0.0`, `NonExistent`), PE runtime imports và giới hạn tường minh.
3. `tests/sdk_consumer/CMakeLists.txt` *(+6/-5, tổng 43 dòng)*: đổi `VERSION 0.2.0` và default `ROBOTCORE_FIND_VERSION "0.2"`, truyền đủ 3 YAML fixtures cho cả 3 CTest targets (`0` GTest, `0` `repo-hardware`, `/W4 /WX /utf-8`).
4. `tests/sdk_consumer/main.cpp` *(+196/-100, tổng 495 dòng < 500)*: bảo toàn 100% bài kiểm tra E0 + bổ sung kiểm chứng E1 Pieper IK (`PoseToFkTransform`, `IsPieperSphericalWristCompatible`, `SolvePieperIk6`, `SelectNearestPieperSolution`, `UNREACHABLE`), 1D/6-axis Trajectory (`PlanRestToRest`, `Sample`, `BuildJointMotionLimits6`, `PlanJointPtp6`, `SampleJointPtp6[Step]`), fail-closed legacy 0/6 thiếu jerk (`INVALID_JERK_LIMITS`), vòng khép kín E1 `YAML -> PieperIK -> JointPtp6 -> RtCycle::Prepare -> SafetyShield` dưới đủ 5 cờ `HARD_REJECT` + settle `qd == 0.0`, và compile-time decoupling mở rộng ở `sdk_consumer_config_only`.
5. `tests/sdk_consumer/fixtures/robot_package_valid.yaml` *(+6/-6)*: bổ sung `max_jerk_deg_s3` cho đủ 6 khớp khớp `tests/fixtures/robot_package_valid.yaml`.
6. `tests/sdk_consumer/fixtures/robot_package_legacy_no_jerk.yaml` *(mới, 57 dòng)*: bảo toàn cấu hình SDK `0.1.0` (`0/6` `max_jerk_deg_s3`) để kiểm chứng backward-compat `has_jerk_limits == false` và fail-closed tại `BuildJointMotionLimits6`.

## Verification Evidence (Windows/MSVC Release `/W4 /WX`, VS 17 2022 x64, MSVC 19.40)
- **Clean Rebuild & Strict Gate (`u3_clean_build.log`, `u3_gate_strict.log`):** `--clean-first` 0 warning / 0 error; `./scripts/gate_local.sh --strict` **PASS** (`Protected checksums: 9/9 PASS`, `0` RT token cấm, `repo-contracts` 2/2, `repo-core-kernel` 17/17, `repo-hardware` 4/4).
- **Relocated Split-Prefix Consumer Matrix (`u3_sdk_consumer_ctest.log`, `u3_sdk_consumer_nokdl_ctest.log`, `u3_checks.json`):**
  - `orig_dirs_absent == [true, true, true]` (chỉ dùng `Move-Item`, 0 xóa file).
  - **KDL=ON:** **3/3 CTest PASS** (`sdk_consumer_compat`, `sdk_consumer_canonical`, `sdk_consumer_config_only`).
  - **KDL=OFF:** `ROBOTKERNEL_HAS_OROCOS_KDL OFF`, `orocos-kdl` vắng mặt khỏi exported targets, **3/3 CTest PASS**.
  - `CL.read.1.tlog` của `sdk_consumer_config_only` xác nhận chỉ đọc đúng 4 SDK headers (`RobotPackageLoader.hpp`, `KinematicsTypes.hpp`, `SafetyConfig.hpp`, `abi_rt_v1.h`).
- **Negative `find_package` Matrix (`u3_neg_{0_1,0_2_1,0_3,1_0,0_0,component}.log`):** **6/6 fail-closed** (`exit_code != 0`).
- **Artifact & Zero-Leak Inventory (`u3_checks.json`, `u3_lib_list.log`, `u3_dumpbin_deps.log`):**
  - Đúng **11** `.hpp` allowlist (`installed_headers_exact_11: true`), tổng **16** files cài đặt, **`0` `.pdb`**, đúng **9 `.obj`** production, **`0` path leaks** trên **70 files** quét.
- **Native Subagent Cross-Review (Read-Only):**
  - `brand-spec-reviewer` (Vòng 1): **PASS** (`0 BLOCKER`, `0 MAJOR`, `0 MINOR`).
  - `brand-code-reviewer` (Vòng 1): **PASS** (`0 BLOCKER`, `0 MAJOR`, `0 MINOR`).

## Limits & Milestone Disposition
- **Hoàn tất trọn vẹn Milestone E0 + E1 (gồm cả thuật toán lõi và SDK `0.2.0` consumer-integration exit) trên chuỗi nhánh isolated Windows/MSVC Release** (`e1/sdk-020-acceptance` @ `77a145a54b238fb17fd59f9ffd11dac9402d9b0c`), mở sẵn cầu nối sạch cho Batch B5 (`E2 / RF-09` trên `repo-controller-app`).
- Bắt buộc **human safety review (R3)** trước merge/hardware; giữ nguyên `PENDING_LINUX_HW`, `STRUCT-DEBT-02`, `M2-DEBT-02`, KDL numerical fallback `DEFER`, và phần `M-RT`/`M-APP` của `CHAR-DEBT-03` còn `OPEN`.

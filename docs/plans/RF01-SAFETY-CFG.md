# RF01-SAFETY-CFG — Tách public header `SafetyConfig.hpp` (đóng `M2-DEBT-03`)

Trạng thái: COMMITTED_LOCAL_PENDING_HUMAN_SAFETY_REVIEW; STRICT_GATE_PASS; PENDING_LINUX_HW
Last updated: 2026-11-22

## Task ID & Governance
- **Unit ID:** `RF01-SAFETY-CFG` (Antigravity V4 — `AGENTS.md` sau `ORCH-11`)
- **Risk:** `R3` (chạm public header `SafetyShield.hpp` trong vùng safety-critical; bắt buộc 4 nhóm test safety + read-only `brand-spec-reviewer` & `brand-code-reviewer` + human safety review trước merge/hardware)
- **Repo & Branch/Worktree đích:** `repo-core-kernel`, nhánh mới `e0/rf01-safety-config` từ base `7f35b9d47619e22b0bc8a05e011f262b2dde1ee5` trên isolated worktree sạch `debug_output/E0-FOUNDATION-V4/workspace/repo-core-kernel`
- **Local commit authority:** `local_commit: true` chỉ trên nhánh `e0/rf01-safety-config` sau khi toàn bộ verification và subagent review PASS (không push/merge/hardware)

## Goal
Tách `MAX_JOINTS`, `Strictness`, `DhLink` và `SafetyConfig` (cùng `#include <array>`, `#include <cstdint>`, `#include <robotcontracts/abi_rt_v1.h>`) sang public header độc lập `repo-core-kernel/include/robotcore/safety/SafetyConfig.hpp` (<100 dòng); giữ `#include "robotcore/safety/SafetyConfig.hpp"` trong `SafetyShield.hpp` để bảo toàn 100% tương thích ngược và gỡ các khai báo trùng lặp; đổi `RobotPackageLoader.hpp` sang chỉ include `SafetyConfig.hpp` nhằm giải quyết dứt điểm `M2-DEBT-03`. Giữ nguyên 100% namespace, tên kiểu, thứ tự trường, kích thước/alignment/offset, giá trị mặc định và hành vi fail-closed của `SafetyShield`, `RobotPackageLoader`, `RtCycle`.

## Files Allowed
1. `repo-core-kernel/include/robotcore/safety/SafetyConfig.hpp` *(mới, <100 dòng)*: khai báo `MAX_JOINTS`, `enum class Strictness : uint8_t`, `struct DhLink`, `struct SafetyConfig` trong `namespace robotcore::safety`.
2. `repo-core-kernel/include/robotcore/safety/SafetyShield.hpp` *(sửa, <100 dòng)*: thêm `#include "robotcore/safety/SafetyConfig.hpp"`, gỡ khai báo trùng lặp của `MAX_JOINTS`, `Strictness`, `DhLink`, `SafetyConfig`; giữ nguyên `Verdict`, `ViolationCode`, `ToString`, `SafetyInput`, `SafetyVerdict`, `class SafetyShield`.
3. `repo-core-kernel/include/robotcore/config/RobotPackageLoader.hpp` *(sửa 1 dòng)*: đổi `#include "robotcore/safety/SafetyShield.hpp"` sang `#include "robotcore/safety/SafetyConfig.hpp"`.
4. `repo-core-kernel/tests/test_robot_package_loader.cpp` *(thêm 1 dòng include)*: thêm `#include "robotcore/safety/SafetyShield.hpp"` vì test `LoadedShieldEnforcesGeometryProcessAndTiming` sử dụng trực tiếp `SafetyShield`/`SafetyInput`/`Verdict`/`ViolationCode`; không sửa bất kỳ assertion nào.
5. `repo-core-kernel/tests/test_safety_config_api.cpp` *(mới, auto-discovered bởi CMake `GLOB tests/test_*.cpp`, không sửa `CMakeLists.txt`)*: kiểm chứng compile-time decoupling (`!IsComplete<SafetyShield>`, `IsComplete<SafetyConfig>`/`DhLink`), layout/ABI (`sizeof`/`alignof`/`offsetof`, `is_standard_layout`, `is_nothrow_move_assignable`, exact field types) và toàn bộ giá trị mặc định fail-closed.

Ước lượng product diff: ~160–240 dòng thêm+xóa (dưới trần 800 dòng), mọi public header <100 dòng.

## Scope OUT
- Không sửa bất kỳ file nào trong `repo-core-kernel/src/` (`SafetyShield.cpp`, `RobotPackageLoader.cpp`, `RtCycle.cpp`, `ForwardKinematics.cpp`, `GeometricJacobian.cpp`).
- Không sửa `repo-core-kernel/CMakeLists.txt`.
- Không sửa `repo-contracts`, `repo-hardware`, `repo-docs`, 6 repo gốc hay 9 file niêm phong.
- Không đổi tên, thứ tự trường, kiểu, default hay ngữ nghĩa fail-closed; không thêm bypass, không nới tolerance hay sửa assertion cũ.
- Không giải quyết `M2-DEBT-01`, `M2-DEBT-02`, `SURVEY-DEBT-01..03`, `STRUCT-DEBT-02` hoặc `PENDING_LINUX_HW`.

## Risks & Mitigations
- **Thiếu transitive include ở consumer hiện có của `RobotPackageLoader.hpp`:** Grep toàn bộ `repo-core-kernel` xác nhận chỉ `test_robot_package_loader.cpp` dùng trực tiếp `SafetyShield`; bổ sung đúng 1 `#include` và biên dịch toàn bộ suite `/W4 /WX`.
- **ODR / redefinition hoặc lệch layout C++ trên MSVC:** Gỡ sạch 4 khai báo cũ khỏi `SafetyShield.hpp`; kiểm chứng tĩnh toàn bộ `sizeof`/`alignof`/`offsetof`/type trong `test_safety_config_api.cpp` (`DhLink`=40B/align 8, `SafetyConfig`=792B/align 8).
- **Incomplete-type check trong C++17:** `test_safety_config_api.cpp` tuyệt đối không include `SafetyShield.hpp`, dùng forward declaration `class SafetyShield; struct SafetyInput; struct SafetyVerdict;` + SFINAE `IsComplete<T>` để chứng minh decoupling thật sự kèm positive control.
- **Biến thiên timing Windows (`STRUCT-DEBT-02`):** Giữ nguyên ngưỡng `<50 µs` (`test_safety_shield`, `test_safety_coverage`), ghi nhận thực đo nguyên trạng.

## Done Criteria
1. `SafetyConfig.hpp` (<100 dòng) độc lập, `SafetyShield.hpp` (<100 dòng) giữ backward include, `RobotPackageLoader.hpp` chỉ include `SafetyConfig.hpp`, không sửa `CMakeLists.txt`.
2. `test_safety_config_api.cpp` auto-discover thành test thứ 11 (`ctest -N`), kiểm chứng compile-time decoupling, layout/ABI đầy đủ và runtime defaults.
3. Đủ bằng chứng 4 nhóm test safety (`Unit`, `Property` 10k, `Fuzz` 10k, `Timing` p50 < 10 µs / p99 < 50 µs) trong `test_safety_shield` + `test_safety_coverage` và 11/11 CTest PASS trên Windows/MSVC Release.
4. `./scripts/gate_local.sh --strict` PASS qua Git Bash (9/9 protected checksums, 0 RT/safety token cấm, 100% CTest PASS cả 3 repo).
5. `brand-spec-reviewer` và `brand-code-reviewer` (read-only) soát chéo diff + evidence, 0 finding `MAJOR`/`BLOCKER` còn mở; nếu có sửa thì re-verify đầy đủ.
6. Local commit trên `e0/rf01-safety-config` với parent `7f35b9d47619e22b0bc8a05e011f262b2dde1ee5`, `git diff --cached --check` sạch, sibling repos sạch, 6 repo gốc và 9 file niêm phong nguyên vẹn; đóng `M2-DEBT-03` trong `DEBT.md` và giữ ghi chú bắt buộc **human safety review trước merge/hardware** + `PENDING_LINUX_HW`.

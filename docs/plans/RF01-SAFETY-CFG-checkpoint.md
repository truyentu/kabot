# RF01-SAFETY-CFG checkpoint — Tách `SafetyConfig.hpp` (đóng `M2-DEBT-03`)
Trạng thái: COMMITTED_LOCAL_PENDING_HUMAN_SAFETY_REVIEW; STRICT_GATE_PASS; PENDING_LINUX_HW
Last updated: 2026-11-22

## Authorization & Isolated Branch
- **Workflow:** Antigravity V4 (`AGENTS.md` sau `ORCH-11`, Gemini 4 Neon trực tiếp + native read-only `brand-spec-reviewer` & `brand-code-reviewer`).
- **Risk:** `R3` (public header vùng safety-critical; **bắt buộc human safety review trước merge hoặc chạy phần cứng thật**).
- **Repo / Worktree / Branch:** `repo-core-kernel` tại `debug_output/E0-FOUNDATION-V4/workspace/repo-core-kernel`, nhánh `e0/rf01-safety-config`.
- **Parent commit:** `7f35b9d47619e22b0bc8a05e011f262b2dde1ee5`
- **Local commit:** `5d1c7761ffda4d120f92fdaf47692274d04fb490` (`local_commit: true`, không push/merge/hardware).

## Files & Diff Summary (5 files, +242/-23 = 265 lines <= 800)
1. `include/robotcore/safety/SafetyConfig.hpp` *(mới, 35 dòng < 100)*: khai báo độc lập `MAX_JOINTS`, `Strictness`, `DhLink`, `SafetyConfig` trong `namespace robotcore::safety`, giữ nguyên 100% layout/default fail-closed.
2. `include/robotcore/safety/SafetyShield.hpp` *(sửa, 47 dòng < 100, +1/-22)*: thêm `#include "robotcore/safety/SafetyConfig.hpp"`, gỡ khai báo trùng lặp, giữ tương thích ngược và nguyên vẹn `SafetyShield` API.
3. `include/robotcore/config/RobotPackageLoader.hpp` *(sửa, 37 dòng, +1/-1)*: đổi `#include "robotcore/safety/SafetyShield.hpp"` sang `"robotcore/safety/SafetyConfig.hpp"`.
4. `tests/test_robot_package_loader.cpp` *(sửa, +1/-0)*: thêm `#include "robotcore/safety/SafetyShield.hpp"`, 0 assertion bị sửa/xóa.
5. `tests/test_safety_config_api.cpp` *(mới, 204 dòng, auto-discovered bởi CMake GLOB, không sửa `CMakeLists.txt`)*: chứng minh compile-time decoupling (`!IsComplete<SafetyShield/SafetyInput/SafetyVerdict>`, positive `IsComplete<SafetyConfig/DhLink/Strictness/RobotPackage>`), `sizeof`/`alignof`/`offsetof`/field types đầy đủ (`DhLink`=40B/8, `SafetyConfig`=792B/8) và runtime defaults.

## Verification Evidence (Windows/MSVC Release `/W4 /WX`)
- **Strict Local Gate (`./scripts/gate_local.sh --strict` qua Git Bash):** **PASS** (`debug_output/E0-FOUNDATION-V4/gate_strict.log`)
  - Protected checksums: `9/9 PASS` (trước và sau build/test)
  - RT/safety forbidden-token scan: `0` vi phạm
  - `repo-core-kernel`: **11/11 CTest PASS** (0 fail, 0 skip; gồm 10 test gốc + `test_safety_config_api` với timeout 60s)
  - `repo-contracts`: `2/2 PASS`, `repo-hardware`: `4/4 PASS`
- **4 nhóm test safety R3 (`debug_output/E0-FOUNDATION-V4/rf01_ctest_verbose.log`):**
  - **Unit:** `test_safety_shield` (20/20), `test_safety_coverage` (9/9 mọi `ViolationCode`), `test_safety_config_api` (4/4), `test_robot_package_loader` (10/10) — PASS.
  - **Property:** `NonfiniteAnyActiveInputRejected` + `BoundsVelocityAccelerationAndDeterminism10k` (10k) — PASS.
  - **Fuzz:** `NoCrashNoThrow10kBitPatterns` (10k) + `RtCycle.InvalidAbiFuzz10kAlwaysHoldsWithDiagnostic` (10k) — PASS.
  - **Timing:** `Under50usWorstCase` (`p50=1.8 µs < 10 µs`, `p99=2.4 µs < 50 µs`, `p999=6.7 µs`, `max=100.9 µs`); `NonsingularGeometryAndProcessUnder50us` (`p50=6.6 µs < 10 µs`, `p99=9.5 µs < 50 µs`, `p999=28.6 µs`, `max=336.5 µs`) — PASS.
- **Native Subagent Cross-Review (Read-Only):**
  - `brand-spec-reviewer`: **PASS** (0 BLOCKER, 0 MAJOR, 3 MINOR)
  - `brand-code-reviewer`: **PASS** (0 BLOCKER, 0 MAJOR, 3 MINOR)
- **Integrity:** Worktree sạch sau commit, `git diff --cached --check` sạch, `repo-hardware` sạch, 6 repo gốc và 9 file niêm phong tại root 100% nguyên vẹn (`debug_output/E0-FOUNDATION-V4/verification.json`).

## Limits & Debt Disposition
- `M2-DEBT-03`: Đã xử lý và kiểm chứng trên nhánh `e0/rf01-safety-config` (`5d1c7761`); **bắt buộc human safety review (R3)** trước khi merge vào nhánh chính hoặc chạy phần cứng.
- Giữ nguyên `PENDING_LINUX_HW` (Windows/MSVC không chứng nhận Linux `PREEMPT_RT` hay `gcovr`/GCC coverage 100% Shield / >=85% Core) và giữ nguyên `STRUCT-DEBT-02`.

# Checkpoint Unit V6-U4A (`V6-U4A-CORE-RUCKIG11-MIT-AND-DYNAMIC-LIMITS`)

- **Trạng thái:** `COMMITTED_LOCAL_READY` *(PENDING **Human Safety Review `R3 Simulation`** trước merge/HW; `0` merge `m2/m2-03-geometric-jacobian`, `0` push remote; giữ nguyên `PENDING_LINUX_HW`)*
- **Ngày hoàn tất:** 2026-12-07
- **Risk Tier:** `R3` (Safety dynamic limits, jerk-limited stopping envelope toàn miền $(v_0, a_0)$, Hard-RT `0`-heap/`0`-throw/`0`-`<chrono>` Type-V OTG Ruckig`<11>` MIT vendor, CMake SDK `0.11.0 -> 0.12.0` — Antigravity V4 `AGENTS.md` #11–#14)
- **Kế hoạch liên quan:** [HYBRID-AI-V6-RND-MASTER-PLAN.md](HYBRID-AI-V6-RND-MASTER-PLAN.md), [V6-U4A.md](V6-U4A.md), [V6-U3-checkpoint.md](V6-U3-checkpoint.md), [ADR-004](../../repo-docs/decisions/ADR-004-safety-shield.md), [ADR-006](../../repo-docs/decisions/ADR-006-hard-rt-pod-v1.md), [ADR-009](../../repo-docs/decisions/ADR-009-ndof-mixed-revolute-prismatic-units.md), [ADR-011](../../repo-docs/decisions/ADR-011-hybrid-vla-rnd-bridge-and-flywheel-v3.md)

---

## 1. Thông Tin Git & Phạm Vi `V6-U4A` (`repo-core-kernel` SDK `0.11.0 -> 0.12.0`, `PROD_DIFF = 798 <= 800`)

- **Worktree:** `debug_output/HYBRID-AI-V6-RND/v6-u4a-core-ruckig-limits-wt`
- **Nhánh:** `v6/u4a-core-ruckig-limits`
- **Local Commit SHA:** `75daf99ff692a9c6ec882de7c94c7607f1b726b7` (`75daf99`)
- **Parent SHA:** `fb14ba0ea251571a92e9f35b756d8ad0c0e106ea` (`repo-core-kernel m2/m2-03-geometric-jacobian`, giữ `dirty=0`)
- **Liên kết Contracts `0.1.1`:** `debug_output/HYBRID-AI-V6-RND/v6-u3-contracts-vla-wt @ 4ba2e49196101738b65a50cbeec89f7b5b636394`
- **Tổng diff (`38 files changed, 7989 insertions(+), 38 deletions(-)`):**
  1. **Mã GRC sản phẩm (`PROD_DIFF = 798 <= 800`, `2/2` public headers `< 100` dòng, `2/2` `.cpp <= 500` dòng):**
     - `include/robotcore/safety/SafetyDynamicLimits.hpp` (`73 < 100` L) & `src/safety/SafetyDynamicLimits.cpp` (`187 <= 500` L): `SafetyDynamicLimitsPod` (`104 B`, standard-layout & trivially-copyable, `j_max[11]` theo `ADR-009`, `braking_margin_scale >= 1.0`, forward-declare `RobotPackage`), `IsValidSafetyDynamicLimits`, `BuildSafetyDynamicLimits`, `ComputeJerkLimitedStoppingEnvelope` / `ComputeJerkLimitedStoppingDistance` giải tích chính xác toàn miền $(v_0, a_0) \in \mathbb{R}^2$ (gồm pha pre-brake $a_0 v_0 > 0$, pha hãm thuận tam giác/hình thang kể cả $|a_0| > a_{\max}$ tránh tràn giả `a_max^2/j_max` khi `a_max = 1e200`, pha đảo chiều $v < b^2/(2j_{\max})$ chống cancellation, validate `num_joints`/`num_external_axes` trước `arm_dof`).
     - `include/robotcore/trajectory/VlaRuckigAdapter.hpp` (`89 < 100` L) & `src/trajectory/VlaRuckigAdapter.cpp` (`449 <= 500` L): `TargetCalculator<11> + InputParameter<11> + Trajectory<11>` + double-buffer `trajs[2]` trong opaque storage `alignas(64)` (`40 KiB <= 48 KiB`, `std::launder`, `0` `#include <ruckig/...>` ra `include/`, `0` `<chrono>`, `= delete` copy/move); self-validation fail-closed `VlaChunkPacketV1` (strict `std::isfinite`, đơn điệu `(session_epoch, chunk_id)` bền qua `SyncFromFeedback`/`CommitTailStop`); look-ahead 1 bước an toàn `uint64_t` + `minimum_duration`; Catmull-Rom `vf`; kẹp 2 phía `af` lùi 1 ULP bằng `std::nextafter` trước khi lấy căn + hậu kiểm ULP; STOP 2 tự chuyển `VelocityInterface` ↔ `PositionInterface` sát biên kèm resting-only ULP snap (`<= max(1e-12, 16*eps*scale)`) & latch `outside_braking_set` xuyên standstill cho cả `STOP2` lẫn `TAIL_BRAKE`; `SyncFromFeedback`.
  2. **Third-party MIT Vendor (`third_party/ruckig/`, ngoại lệ diff `D2`, `28` files):**
     - `pantor/ruckig v0.15.3` (`MIT`), xác minh khớp 100% `SHA-512` `5399e1f0c61c1c4d96a8a910e4b934b629c6302fd18fd609c7a8bc76156bf0f3f5197ff9e83ac0fc443083e40cc7208d9a2f09070f4f8ab4511f4a6566981b5d`.
     - Đúng `15` non-cloud headers + `11` core `.cpp` + `LICENSE` + `VENDOR_PROVENANCE.md` (`0` cloud/python/wasm); bọc `37/37` điểm `throw` bằng macro `RUCKIG_THROW` (`0` raw `throw` ngoài `error.hpp`); build qua private `OBJECT` library `ruckig_mit_vendor` (`CXX_VISIBILITY_PRESET hidden`, `VISIBILITY_INLINES_HIDDEN YES`, `_USE_MATH_DEFINES`, miễn trừ warning đích danh, **0 trộn `_HAS_EXCEPTIONS=0`** vào `robotcore_kernel.lib`, **0 cài đặt header Ruckig**).
  3. **CMake, Packaging, Docs & Tests:**
     - `CMakeLists.txt` (`+43/-3`), `cmake/robotcore_kernel-config.cmake.in` (`+1/-1`), `README.md` (`+38/-18`): nâng SDK `0.11.0 -> 0.12.0` (`SameMinorVersion`), `find_dependency(robotcontracts 0.1.1 CONFIG)`, thêm guard `abi_vla_v1.h` ở nhánh `add_subdirectory`, tham số hóa `ROBOT_HARDWARE_ROOT` cho cả `test_simulated_loop` (`:180`) & `rt_benchmark` (`:220`).
     - `tests/test_safety_dynamic_limits_and_vla_ruckig.cpp` (`+1198` L): bộ `R3` 4 nhóm (`Unit` / `Property` gồm sweep 240 ca STOP 2 trong $\Omega$ / `Fuzz` >= 10,500 ca / `Timing` `p50/p99/p999/max` ở cả `H=4` & `H=50` + bẫy `0`-heap 4 overloads phủ cả `STOP2_VELOCITY` & `STOP2_POSITION`).
     - `tests/sdk_consumer/{CMakeLists.txt,main.cpp}` (`+3/-1`, `+76/-15`): `39` khẳng định `!IsComplete` (gồm `ruckig::{Ruckig,TargetCalculator,InputParameter,Trajectory}<11>`) + smoke API `SafetyDynamicLimits` & `VlaRuckigAdapter`.
  4. **Files Cấm Sửa (`0` diff):** `SafetyConfig.hpp` (`sizeof == 792`, `25 offsetof`), `RobotPackageLoader.hpp`, `SafetyShield.*`, `DoubleSScalar.*`, `RtTrajectoryTrackerN.*`, `NdofKinematics.*`, `9/9` file niêm phong, `ADR-001..011`, và `9/9` code repos chính tại root (`dirty = 0`).

---

## 2. Bằng Chứng Kiểm Chứng Hậu Sửa Cuối (`75daf99f`)

| Hạng mục kiểm chứng | Kết quả | Chi tiết |
|---|---|---|
| **Trần `PROD_DIFF` & Public Headers** | **PASS (`798 <= 800`)** | `SafetyDynamicLimits.hpp=73 < 100`, `VlaRuckigAdapter.hpp=89 < 100`, `SafetyDynamicLimits.cpp=187 <= 500`, `VlaRuckigAdapter.cpp=449 <= 500` (`798 <= 800`). |
| **MSVC Release `/W4 /WX` & Worktree CTest** | **`0W/0E`, `38/38` PASS (`16.82 s`)** | Toàn bộ 38 CTest trên `v6-u4a-build` (Release) PASS 100%, giữ nguyên `test_safety_config_api` (`sizeof == 792`, `25 offsetof`). |
| **R3 4-nhóm (`test_safety_dynamic_limits_and_vla_ruckig`)** | **`11/11` PASS (`928 ms`)** | Bẫy `0`-heap 4 overloads **`0` alloc** (phủ cả `STOP2_VELOCITY` & `STOP2_POSITION`); 240 ca STOP 2 sweep trong $\Omega$ (`0` vượt `[q_min, q_max]`, `|qd|<=qd_max`, `|qdd|<=qdd_max`, `|qddd|<=j_max`, zero-tail 5 mảng); Fuzz >= 10,500 ca `0` lỗi; **Timing (11-DOF, Windows Release):** Replan (`n=2000, H=4`): `p50=28.1 µs, p99=90.8 µs, p999=1067.0 µs, max=3049.4 µs`; Cached 1 kHz `H=4` (`n=20000`): `p50=3.9 µs, p99=11.2 µs, p999=59.2 µs, max=2497.6 µs`; Cached 1 kHz `H=50` (`n=20000`): `p50=3.7 µs, p99=12.8 µs, p999=120.8 µs, max=3911.7 µs`. |
| **Adversarial Probes Độc Lập** | **`31/31` PASS** | `probe_break 13/13`, `probe_attack2 10/10`, `probe_attack3 8/8`, `probe_diag_ulp 0/400` overshoot (`debug_output/HYBRID-AI-V6-RND/v6-u4a-review-probes/run_all_probes.bat`). |
| **Isolated No-Exceptions Smoke Compile** | **PASS (`0W/0E`)** | Biên dịch cô lập 11 `.cpp` Ruckig + `SafetyDynamicLimits.cpp` + `VlaRuckigAdapter.cpp` + driver với `/W4 /WX /EHs-c- /D_HAS_EXCEPTIONS=0 /DRUCKIG_NO_EXCEPTIONS` → `NOEXCEPT_SMOKE_OK` (`0` trộn vào `robotcore_kernel.lib`). |
| **Relocated Split-Prefix Consumer & Audit JSON** | **PASS (`3/3` pos, `8/8` neg, `0` leak)** | Bằng chứng [v6_u4a_round2_audit.json](../../debug_output/HYBRID-AI-V6-RND/v6-u4a-reloc-round2-20261207_195014/v6_u4a_round2_audit.json): `orig_*_absent = true`; copied `sdk_consumer` `kdl_on 0.12 / 0.12.0` & `kdl_off 0.12` **`3/3` PASS** (`39` `!IsComplete`); **`8/8` negative fail-closed** (`0.11`, `0.12.1`, `1.0`, `1.1`, `0.0`, `NonExistent`, `contracts 0.1.0`, `add_subdirectory abi_vla_v1.h guard`); inventory `37` files (`32 .hpp`, `0 .pdb`, `0` header Ruckig), `43 .obj`; **`0` path leaks** (`reloc_contracts_011: 0/5`, `kdl_on: 0/156`, `kdl_off: 0/96`); `rt_scan_src/rt: []`, `rt_scan_src/safety: []`, `rt_scan_src/trajectory` chỉ `#include <new>` (`std::launder`); `chrono_hits = 0` & **`chrono_transitive_include_hits = 0`** (`/showIncludes`); `vendor_file_count = 28`, `vendor_raw_throws = 0`. |
| **`./scripts/gate_local.sh --strict`** (Git Bash, Win/MSVC) | **`LOCAL_GATE: PASS`** | `Protected checksums: 9/9 PASS`; `0` token cấm RT/safety; `repo-contracts: 2/2`, `repo-core-kernel: 35/35`, `repo-hardware: 4/4` CTest PASS. |
| **Round-2 Dual Read-Only Subagent Review (`R3`)** | **`2/2 VERDICT: READY`** | `brand-spec-reviewer` (`3f5b4154`): **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR / 0 MINOR`); `brand-code-reviewer` (`6b36496a`): **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR / 0 MINOR`). *(Vòng 1 phát hiện `1 MAJOR` + `8 MINOR` và 2 lỗi biên adversarial probe đều đã vá dứt điểm và tái kiểm chứng 100%.)* |
| **Vệ sinh Git & Sibling Repos** | **PASS (`9/9` clean)** | `git diff --cached --check` exit `0`, worktree sạch sau commit `75daf99ff692a9c6ec882de7c94c7607f1b726b7` (parent `fb14ba0ea251571a92e9f35b756d8ad0c0e106ea`); `9/9` code repos chính tại root `dirty = 0`; `0` merge, `0` push, `0` xóa file. |

---

## 3. Giới Hạn Còn Lại, Cổng Bắt Buộc & Bước Tiếp Theo (`V6-U4B`)

- **Cổng bắt buộc còn hiệu lực:**
  1. **Human Safety Review (`R3 Simulation`)** bắt buộc trước khi merge `v6/u4a-core-ruckig-limits @ 75daf99f` vào `m2/m2-03-geometric-jacobian` hoặc chạy phần cứng thật (`AGENTS.md` #12; `.claude/rules/safety.md` #6).
  2. Giữ nguyên **`PENDING_LINUX_HW`** (chưa có Linux `PREEMPT_RT` >= 60 s idle/loaded và GCC/`gcovr` coverage thật; thuộc `V6-U9`).
- **Nợ kỹ thuật mới:** **`0`** (không phát sinh mục mới trong `DEBT.md`).
- **Bước tiếp theo (`Unit V6-U4B`, `R3`, SDK `0.12.0 -> 0.12.1`):**
  - Tạo worktree xếp chồng từ `V6-U4A @ 75daf99ff692a9c6ec882de7c94c7607f1b726b7` (nhánh `v6/u4b-core-fdcc-admittance-rollback`), liên kết `robotcontracts 0.1.1` (`4ba2e491`) và `robot_hardware_sim 0.1.1` (`4e89d29d`).
  - **Ràng buộc giải tích bắt buộc đã phát hiện khi khảo sát:** Tại `1 kHz` (`dt = 1 ms`), Explicit Euler **phân kỳ** trên `HardSteel` (`1e5 N/m`, $D_v \Delta t / M_v = 1.6 > 1$) và `RigidFixture` (`5e5 N/m`, $D_v \Delta t / M_v = 2.5 > 2$) → `FdccAdmittance` **bắt buộc dùng Backward Euler ổn định A-stable vô điều kiện** cho cả Nhánh 5A (6D Cartesian Deviation) và Nhánh 5B (11-DOF Joint-Space), không nạp lại Energy Tank $T(k)$ khi `CLAMP`/`REJECT` rollback, giữ `RtCycle.hpp` không include VLA headers, thêm cơ chế rollback `q_virt`/admittance trên `CLAMP` tại `RtCycle.cpp:83`, và kiểm chứng khép kín `1 kHz` trên `ContactWallBench` (`1e4 / 1e5 / 5e5 N/m`, `delay_ticks ∈ [0..16]`).

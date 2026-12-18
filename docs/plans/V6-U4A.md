# Kế Hoạch Triển Khai Unit V6-U4A (`V6-U4A-CORE-RUCKIG11-MIT-AND-DYNAMIC-LIMITS`)

- **Trạng thái:** `COMMITTED_LOCAL_READY` *(Local commit `75daf99ff692a9c6ec882de7c94c7607f1b726b7` trên `v6/u4a-core-ruckig-limits`; `PROD_DIFF=798<=800`; `38/38` CTest, `11/11` R3 suite, `31/31` adversarial probes, isolated no-except smoke, relocated split-prefix `KDL=ON/OFF` `0` leak, `gate_local.sh --strict` PASS; Round-2 Dual Read-Only Review `2/2 READY` [`0/0/0`]; bắt buộc **Human Safety Review `R3 Simulation`** trước merge/HW; giữ `PENDING_LINUX_HW` — xem [V6-U4A-checkpoint.md](V6-U4A-checkpoint.md))*
- **Last updated:** 2026-12-07
- **Risk Tier:** `R3` (Safety dynamic limits, jerk-limited stopping envelope, Hard-RT 0-heap Type-V OTG Ruckig<11> MIT vendor, CMake SDK `0.11.0 -> 0.12.0` — Antigravity V4 `AGENTS.md` #11–#14; bắt buộc 4 nhóm test Unit/Property/Fuzz>=10k/Timing + 0-heap 4 overloads + isolated no-exceptions smoke + relocated split-prefix consumer + Dual Read-Only Review 2/2 READY + Human Safety Review `R3` Sim trước merge/HW)
- **Tài liệu nền:** [HYBRID-AI-V6-RND-MASTER-PLAN.md](HYBRID-AI-V6-RND-MASTER-PLAN.md), [ADR-004](../../repo-docs/decisions/ADR-004-safety-shield.md), [ADR-006](../../repo-docs/decisions/ADR-006-hard-rt-pod-v1.md), [ADR-009](../../repo-docs/decisions/ADR-009-ndof-mixed-revolute-prismatic-units.md), [ADR-011](../../repo-docs/decisions/ADR-011-hybrid-vla-rnd-bridge-and-flywheel-v3.md), [01_RT_BRIDGE_COMPLIANCE_AND_CBF_SAFETY.md](../research/deep_dives/01_RT_BRIDGE_COMPLIANCE_AND_CBF_SAFETY.md) (§1.4, §2.1–2.4, §4.3)

---

## 1. Worktree, Phân Tách Unit & Quyền Commit Được Duyệt
- **Phân tách D1:** Tách `V6-U4` thành 2 Review Unit `R3` xếp chồng: `V6-U4A` (`SDK 0.11.0 -> 0.12.0`) trước, `V6-U4B` (`SDK 0.12.0 -> 0.12.1`, FDCC/Admittance + Energy Tank + `RtCycle` CLAMP rollback + ContactWallBench 1 kHz) ở lượt kế tiếp.
- **Worktree đích:** `debug_output/HYBRID-AI-V6-RND/v6-u4a-core-ruckig-limits-wt`
- **Nhánh đích:** `v6/u4a-core-ruckig-limits` từ `repo-core-kernel` `m2/m2-03-geometric-jacobian @ fb14ba0ea251571a92e9f35b756d8ad0c0e106ea`.
- **Liên kết Contracts `0.1.1`:** từ `debug_output/HYBRID-AI-V6-RND/v6-u3-contracts-vla-wt @ 4ba2e49196101738b65a50cbeec89f7b5b636394`.
- **Quyền commit:** 1 local commit sạch trên nhánh worktree `v6/u4a-core-ruckig-limits` sau khi vượt đủ mọi cổng kiểm chứng và Dual Read-Only Review `2/2 READY` (`0` merge, `0` push remote, `0` sửa `9/9` code repo tại root, `0` sửa `9/9` file niêm phong, giữ `PENDING_LINUX_HW`).

---

## 2. Files Allowed & Thiết Kế Kỹ Thuật

### 2.1. Third-Party MIT Vendor (`repo-core-kernel/third_party/ruckig/`, ngoại lệ diff D2)
- **Nguồn chính thức:** `https://github.com/pantor/ruckig/archive/refs/tags/v0.15.3.tar.gz` (`MIT License`).
- **SHA-512 đã xác minh khớp 100%:** `5399e1f0c61c1c4d96a8a910e4b934b629c6302fd18fd609c7a8bc76156bf0f3f5197ff9e83ac0fc443083e40cc7208d9a2f09070f4f8ab4511f4a6566981b5d`.
- **Copy chọn lọc (bỏ hoàn toàn `cloud`, `python`, `wasm`):**
  - Đúng **15 non-cloud headers** dưới `third_party/ruckig/include/ruckig/` (`block.hpp`, `brake.hpp`, `calculator.hpp`, `calculator_target.hpp`, `error.hpp`, `input_parameter.hpp`, `output_parameter.hpp`, `position.hpp`, `profile.hpp`, `result.hpp`, `roots.hpp`, `ruckig.hpp`, `trajectory.hpp`, `utils.hpp`, `velocity.hpp`).
  - Đúng **11 core `.cpp`** dưới `third_party/ruckig/src/ruckig/` (`brake.cpp`, `position_{first,second,third}_step{1,2}.cpp`, `velocity_{second,third}_step{1,2}.cpp`).
  - `LICENSE` (MIT gốc) + `VENDOR_PROVENANCE.md`.
- **Vá tối thiểu cho Hard-RT `-fno-exceptions`:** Định nghĩa macro `RUCKIG_THROW(msg_expr)` trong `error.hpp` (mở rộng sang `std::abort()` khi `RUCKIG_NO_EXCEPTIONS` hoặc `!defined(__cpp_exceptions) && !defined(_CPPUNWIND)`, giữ `throw ::ruckig::RuckigError(msg_expr)` ở chế độ thường) và bọc đủ **37/37 điểm `throw`** trên `calculator_target.hpp` (5), `input_parameter.hpp` (26), `ruckig.hpp` (3), `trajectory.hpp` (3); bổ sung `#include <numeric>` trong `calculator_target.hpp` cho `std::iota`.
- **CMake private build:** Private `OBJECT` library `ruckig_mit_vendor` (`CXX_VISIBILITY_PRESET hidden`, `VISIBILITY_INLINES_HIDDEN YES`, `_USE_MATH_DEFINES`, miễn trừ warning đích danh chỉ cho target vendor), nhúng `$<TARGET_OBJECTS:ruckig_mit_vendor>` vào `robotcore_kernel` STATIC (`PRIVATE` include `third_party/ruckig/include`, **0 cài đặt header Ruckig**, **0 trộn `_HAS_EXCEPTIONS=0`** vào `robotcore_kernel.lib`).

### 2.2. Mã GRC (`PROD_DIFF <= 800` dòng trên `include/ + src/`, mọi public header `< 100` dòng, `.cpp <= 500` dòng)
1. **`include/robotcore/safety/SafetyDynamicLimits.hpp` (`< 100` dòng) & `src/safety/SafetyDynamicLimits.cpp` (`<= 500` dòng):**
   - `SafetyDynamicLimitsPod` (`j_max[11]` theo đơn vị `ADR-009`, `braking_margin_scale >= 1.0`, `num_joints`, `enabled`, `reserved[3]`, standard-layout & trivially-copyable, `sizeof == 104`, forward-declare `RobotPackage` để giữ tách biệt compile-time).
   - `IsValidSafetyDynamicLimits`, `BuildSafetyDynamicLimits(SafetyConfig, j_max, out, scale)` & `BuildSafetyDynamicLimits(RobotPackage, out, scale)` (fail-closed, kiểm zero-tail, giữ `out` bất biến khi lỗi).
   - `ComputeJerkLimitedStoppingEnvelope` & `ComputeJerkLimitedStoppingDistance`: giải tích chính xác toàn miền $(v_0, a_0) \in \mathbb{R}^2$, gồm pha pre-brake khi $a_0 \cdot v_0 > 0$, pha hãm thuận ($a_0 \cdot v_0 \le 0$ tam giác/hình thang kể cả $|a_0| > a_{\max}$), pha đảo chiều bất khả kháng ($v < b^2/(2 j_{\max})$ với triệt tiêu cancellation), chống tràn số học và nhân hệ số `braking_margin_scale >= 1.0`.
2. **`include/robotcore/trajectory/VlaRuckigAdapter.hpp` (`< 100` dòng) & `src/trajectory/VlaRuckigAdapter.cpp` (`<= 500` dòng):**
   - Dùng trực tiếp `ruckig::TargetCalculator<11>` + `ruckig::InputParameter<11>` + `ruckig::Trajectory<11>` trong opaque storage `alignas(64)` (`<= 48 KiB`), **0 `#include <ruckig/...>`** ra `include/`, **0 `<chrono>`**, `= delete` copy/move, khởi tạo/hủy không cấp phát heap (`std::allocator_traits` trên buffer tĩnh).
   - Tự validate fail-closed `VlaChunkPacketV1` (header, magic/abi/size, reserved=0, timestamps & lease, `action_dt_ns`, `horizon/s/d`, `active_joints == num_joints`, `coord_mode`, `authority_pct`, strict `std::isfinite` trên mọi trường, zero-tail, zero unused waypoints, active `q ∈ [q_min, q_max]`).
   - Look-ahead 1 bước (`idx = (now - t_obs_ns) / action_dt_ns`, `target_idx = min(idx + 1, horizon - 1)`) + `minimum_duration = (t_target - now) * 1e-9` + Tier-2 tail-coast braking khi vượt `execute_horizon_s` và chạm khoảng phanh `t_stop_max`.
   - Vận tốc đích tiếp tuyến Catmull-Rom `vf = (wp[k+1].q - wp[k-1].q) / (2 * action_dt_s)` (khi `!VLA_WP_HAS_VEL` và `0 < k < horizon - 1`), kẹp vào `[-qd_max, qd_max]`.
   - Kẹp gia tốc đích `af` **2 phía chống tràn** (đáp ứng đồng thời cả tiền-kiểm Ruckig lẫn hậu-kiểm chống overshoot `Deep Dive 01 §2.3`: `|af| <= min(a_max, sqrt(2 * j_max * min(v_max - vf, vf - v_min)))`) + **hậu kiểm ULP** (lùi `std::nextafter(af, 0.0)` nếu làm tròn lên làm vỡ `v_at_a_zero` dù 1 ULP).
   - **STOP 2 `PositionInterface` sát biên:** chọn `VelocityInterface` (`Synchronization::None`, `vf=0, af=0`) khi bao phanh `[q + min_dq, q + max_dq]` nằm gọn trong `[q_min + eps, q_max - eps]`, tự động chuyển `PositionInterface` với `pf = clamp(q + final_delta_q, q_min, q_max)` khi sát biên (và báo cờ `outside_braking_set` nếu đã vượt $\Omega$).
   - **`SyncFromFeedback(fb_q, fb_qd, fb_qdd)`:** đồng bộ ngược chống windup khi `SafetyShield`/`CBF-QP` trả `CLAMP`/`REJECT` và vô hiệu hóa quỹ đạo cache để lập kế hoạch lại từ trạng thái đo thật.
3. **CMake & Packaging (`0.11.0 -> 0.12.0`, `SameMinorVersion`):**
   - `CMakeLists.txt`: nâng `VERSION 0.12.0`, `find_package(robotcontracts 0.1.1 CONFIG REQUIRED)`, thêm guard `EXISTS "${ROBOT_CONTRACTS_ROOT}/include/robotcontracts/abi_vla_v1.h"` ở nhánh `add_subdirectory`, tham số hóa `ROBOT_HARDWARE_ROOT` cho cả `test_simulated_loop` (`:180`) lẫn `rt_benchmark` (`:220`), thêm private OBJECT lib `ruckig_mit_vendor` và private include `third_party/ruckig/include`.
   - `cmake/robotcore_kernel-config.cmake.in`: `find_dependency(robotcontracts 0.1.1 CONFIG)`.
   - `README.md`, `tests/sdk_consumer/{CMakeLists.txt,main.cpp}` (32 public headers allowlist, kiểm `!IsComplete<ruckig::Ruckig<11>>` và bề mặt `SafetyDynamicLimits` + `VlaRuckigAdapter`).
4. **Files CẤM SỬA (`0` diff):** `SafetyConfig.hpp`, `RobotPackageLoader.hpp`, `SafetyShield.*`, `DoubleSScalar.*`, `RtTrajectoryTrackerN.*`, `NdofKinematics.*`, `9/9` code repos tại root, `9/9` file niêm phong.

---

## 3. Kế Hoạch Kiểm Chứng Bắt Buộc (`R3`)
1. **R3 4 nhóm test mới (`tests/test_safety_dynamic_limits_and_vla_ruckig.cpp`):**
   - **Unit:** Mọi mã lỗi `BuildSafetyDynamicLimits`, `ComputeJerkLimitedStoppingDistance` (gồm pre-brake $a_0 v_0 > 0$, $v_0 = 0, a_0 \ne 0$, tam giác/hình thang, đảo chiều $v < b^2/(2j_{\max})$, overflow), `VlaRuckigAdapter` (self-validation fail-closed, look-ahead + `minimum_duration`, Catmull-Rom chống scalloping, kẹp 2 phía `af` ở `vf=±v_max`, `j_max=1e200`, ULP sát biên, STOP 2 `Velocity` vs `PositionInterface` sát biên, `SyncFromFeedback`, 3..11 DOF hỗn hợp `ADR-009`).
   - **Property:** Đối chiếu `ComputeJerkLimitedStoppingEnvelope` trực tiếp với quỹ đạo dừng Ruckig thật; bất biến không vượt `[q_min, q_max]`, `|qd| <= qd_max`, `|qdd| <= qdd_max`, `|qddd| <= j_max`, không có overshoot hậu đích `vf + af^2/(2*j_max) <= v_max`, zero-tail bất biến.
   - **Fuzz `>= 10,000` ca:** Ngẫu nhiên có seed cố định (`>= 10,000` ca `ComputeJerkLimitedStoppingEnvelope` + `>= 10,000` ca `VlaRuckigAdapter` gồm NaN/Inf/extreme/random chunks & STOP 2), `0` crash, `0` throw, `0` vi phạm bất biến.
   - **Timing:** Đo phân vị `p50/p99/p999/max` cho cả 1 kHz step đánh giá đa thức (`< 10 µs`) lẫn replan 11-DOF đầy đủ (`TargetCalculator<11>`).
2. **Bẫy `0`-heap đủ 4 overloads (`operator new` thường, array, `std::align_val_t` scalar & array):** Chứng minh **0** lần cấp phát heap trong suốt `BuildSafetyDynamicLimits`, `ComputeJerkLimitedStoppingDistance`, khởi tạo/cấu hình/`SyncFromFeedback`/`StepFromChunk`/`StepStop2`/hủy `VlaRuckigAdapter`.
3. **Smoke compile không-ngoại-lệ cô lập:** Biên dịch độc lập 11 `.cpp` Ruckig + `SafetyDynamicLimits.cpp` + `VlaRuckigAdapter.cpp` + test driver với MSVC `/EHs-c- /D_HAS_EXCEPTIONS=0 /DRUCKIG_NO_EXCEPTIONS` trong thư mục tạm riêng dưới `debug_output/` (KHÔNG trộn `_HAS_EXCEPTIONS=0` vào `robotcore_kernel.lib`!).
4. **Relocated Split-Prefix Consumer (`KDL=ON` & `KDL=OFF`):** Cài `robotcontracts 0.1.1` và `robotcore_kernel 0.12.0` ra prefix tách biệt, di dời prefix, xác minh `3/3` consumer PASS (`0.12` & `0.12.0`), `0` `.pdb`, `0` path leak, `0` header Ruckig cài đặt, `!IsComplete<ruckig::Ruckig<11>>`, negative SDK version (`0.11`, `0.12.1`, `1.0`, `0.0`, `COMPONENTS NonExistent`) + negative ghép `robotcore_kernel 0.12.0` với `robotcontracts 0.1.0` fail-closed.
5. **Quét regex RT trên worktree** (`src/rt`, `src/safety`, `src/trajectory`, kiểm `0` `<chrono>`, `0` raw `throw` trong `third_party/ruckig/`) + **`./scripts/gate_local.sh --strict` PASS**.
6. **Dual Read-Only Review `R3` (`brand-spec-reviewer` + `brand-code-reviewer`, `2/2 READY`, `0 BLOCKER / 0 MAJOR`)** trước local commit và cập nhật checkpoint/Master Plan/CURRENT_STATE/DEBT.

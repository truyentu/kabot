# Kế Hoạch Triển Khai Unit V6-U5A (`V6-U5A-CORE-SAFETY-SHIELD-V2-AND-RTCYCLE-V2`)

- **Trạng thái:** `COMMITTED_LOCAL_READY` *(Local commit `454454b8e54c45264b00a5cc9d665fc6548cd939` trên nhánh worktree `v6/u5a-core-safety-shield-v2`, parent `V6-U4B @ be3fd0d67d0b4a56186ce6a459a03ed5fe769ab0`; đã vượt Dual Read-Only Review `2/2 READY` [`0 BLOCKER / 0 MAJOR`]; PENDING **Human Safety Review `R3 Simulation`** trước merge; giữ `PENDING_LINUX_HW` — xem [V6-U5A-checkpoint.md](V6-U5A-checkpoint.md))*
- **Last updated:** 2026-12-07
- **Risk Tier:** `R3` (Safety-critical Hard-RT `0`-heap/`0`-throw `SafetyShield v2` [`j_max` + tập bất biến khoảng phanh $\Omega$ + `WorkspaceZoneMonitor` độc lập] & `RtCycle v2` theo dõi gia tốc cát tuyến, SDK `0.12.1 -> 0.12.2` — Antigravity V4 `AGENTS.md` #11–#14; bắt buộc 4 nhóm test Unit/Property>=10k/Fuzz>=10k/Timing + bẫy `0`-heap 4 overloads + vòng kín `VlaRuckigAdapter`+`FdccAdmittance`+`RtCycle` + isolated `/EHs-c- /D_HAS_EXCEPTIONS=0` smoke + `/showIncludes` `0` forbidden + RT/safety regex scan + relocated split-prefix consumer `KDL=ON/OFF` `0` leak + `./scripts/gate_local.sh --strict` PASS + Dual Read-Only Review `2/2 READY` trước local commit + **Human Safety Review `R3` Sim** trước merge/HW)
- **Tài liệu nền:** [HYBRID-AI-V6-RND-MASTER-PLAN.md](HYBRID-AI-V6-RND-MASTER-PLAN.md), [V6-U4B-checkpoint.md](V6-U4B-checkpoint.md), [ADR-004](../../repo-docs/decisions/ADR-004-safety-shield.md), [ADR-006](../../repo-docs/decisions/ADR-006-hard-rt-pod-v1.md), [ADR-009](../../repo-docs/decisions/ADR-009-ndof-mixed-revolute-prismatic-units.md), [ADR-011](../../repo-docs/decisions/ADR-011-hybrid-vla-rnd-bridge-and-flywheel-v3.md), [01_RT_BRIDGE_COMPLIANCE_AND_CBF_SAFETY.md](../research/deep_dives/01_RT_BRIDGE_COMPLIANCE_AND_CBF_SAFETY.md) (§4.3)

---

## 1. Worktree, Nền Xếp Chồng & Quyền Scope Fence Được Duyệt
- **Worktree đích:** `debug_output/HYBRID-AI-V6-RND/v6-u5a-core-safety-shield-v2-wt`
- **Nhánh đích:** `v6/u5a-core-safety-shield-v2` xếp chồng trực tiếp từ `V6-U4B @ be3fd0d67d0b4a56186ce6a459a03ed5fe769ab0` (`repo-core-kernel` SDK `0.12.1 -> 0.12.2`, `SameMinorVersion`).
- **Liên kết nguồn pin CMake cho test worktree:**
  - `-DROBOT_CONTRACTS_ROOT=E:/DEV_CONTEXT_PROJECTs/generic_robot_control/debug_output/HYBRID-AI-V6-RND/v6-u3-contracts-vla-wt` (`@ 4ba2e491`, `robotcontracts 0.1.1`)
  - `-DROBOT_HARDWARE_ROOT=E:/DEV_CONTEXT_PROJECTs/generic_robot_control/debug_output/HYBRID-AI-V6-RND/v6-u3-hardware-vla-wt` (`@ 4e89d29d`, `robot_hardware_sim 0.1.1`)
- **Bất biến:** `0` sửa `SafetyConfig.hpp` (`sizeof == 792`, `25 offsetof`), `0` sửa `SafetyDynamicLimits.{hpp,cpp}` / `WorkspaceZoneMonitor.{hpp,cpp}` / `FdccAdmittance.*` / `VlaRuckigAdapter.*` / `NdofKinematics.*` / `third_party/ruckig/`, `0` sửa `9/9` file niêm phong, `0` sửa `ADR-001..011`, `0` sửa `9/9` root code repos (`dirty=0`), `0` xóa file, `0` merge, `0` push, giữ `PENDING_LINUX_HW`.

---

## 2. Thiết Kế Kỹ Thuật Theo 4 Quyết Định Đã Phê Duyệt (`D1..D4`)

### 2.1. `D1` — Tách `V6-U5A` (`SafetyShield v2 + RtCycle v2`, SDK `0.12.2`) Trước `V6-U5B` (`NdofCbfQp11`, SDK `0.13.0`)
- Đóng gói hoàn chỉnh nâng cấp tầng cắt cứng tối hậu `SafetyShield v2` và tích hợp `RtCycle v2` ở mức patch tương thích `SameMinorVersion` (`0.12.1 -> 0.12.2`), tạo nền kiểm chứng độc lập trước khi triển khai `NdofCbfQp11` (`V6-U5B`).

### 2.2. `D2` — Public Types, Opaque Companion Storage `2432 B` & 0-Bypass Delegation (`ADR-004`)
- Thêm `include/robotcore/safety/SafetyShieldV2Types.hpp` (`< 100 L`, POD standard-layout/trivially-copyable, `0` Eigen/VLA/`WorkspaceZoneMonitor`/`SafetyDynamicLimits` headers):
  - `SafetyV2Reason` (`uint16_t` + `ToString`), `SafetyV2PolicyPod` (`8 B`, mặc định toàn `0` = hành vi v1 tương thích ngược `100%`), `SafetyV2DiagnosticsPod` (`120 B`, `alignof == 8`, chứa `clamped_qdd[11]`, `worst_stopping_margin`, `zone_signed_margin`, `reason`, `jerk_violated_mask`, `omega_violated_mask`, `worst_joint_index`, `violated_zone_id`, `zone_point_kind`, `active_zones_checked`, `omega_root_iterations`, `v2_checks_executed`).
- Trong `include/robotcore/safety/SafetyShield.hpp` (`< 100 L`, trivially copyable):
  - Thêm `SafetyInputV2` (`SafetyInput base`, `current_qdd[11]`, `has_current_qdd`, `reserved[7]`, `0` bypass flags, mặc định `base.estop_active = true`).
  - Forward-declare `SafetyDynamicLimitsPod` và `WorkspaceZoneSetPod` (tuyệt đối không include header hai file này để bảo toàn decoupling cho `RtCycle.hpp` và `sdk_consumer_rt_cycle_only`).
  - Thêm `UpdateDynamicLimits`, `UpdateWorkspaceZones`, `UpdateV2Policy`, `GetV2Policy`, và `Verify(const SafetyInputV2&, SafetyV2DiagnosticsPod* = nullptr)`.
  - Lưu companion trong `alignas(8) uint8_t v2_ext_storage_[2432]{}` (`16 B` `SafetyShieldV2Header` tại offset `0` + `104 B` `SafetyDynamicLimitsPod` tại offset `16` + `2312 B` `WorkspaceZoneSetPod` tại offset `120`); đường v1 chỉ đọc `16 B` header (`0` cache/copy overhead).
  - **`Verify(const SafetyInput&)` ủy thác trực tiếp sang `Verify(SafetyInputV2)` (`0` bypass path theo `ADR-004`).** Mọi `Update*` luôn ghi đè trạng thái (trả `bool` chẩn đoán) và `Verify()` luôn tái thẩm định fail-closed.

### 2.3. `D3` — Chuỗi Cát Tuyến `j_max`, Tập Phanh $\Omega$, Hậu Kiểm ULP & `WorkspaceZoneMonitor` Độc Lập
- Cài đặt chi tiết trong `src/safety/SafetyShieldV2Internal.{hpp,cpp}` (`<= 500 L`, `0` heap, `0` throw, `0` `<chrono>`/`<new>`/`<vector>`/`<string>`, không dùng Eigen):
  - **Giới hạn jerk `j_max` (`enforce_jerk == 1u`):** Đòi `has_current_qdd == 1u` (thiếu → `REJECT(INVALID_INPUT / MISSING_CURRENT_QDD)`), giao giải tích $[v_0 + (a_0 - j_{\max}\Delta t)\Delta t,\, v_0 + (a_0 + j_{\max}\Delta t)\Delta t]$ vào `[low, high]`; rỗng hoặc `HARD_REJECT` → `REJECT(JOINT_ACC_LIMIT / JERK_LIMIT)`.
  - **Tập bất biến khoảng phanh $\Omega$ (`enforce_braking_envelope == 1u`):** Dùng chuỗi cát tuyến $(q_1(v)=q_0+v\Delta t,\, v,\, a_1(v)=(v-v_0)/\Delta t)$ gọi `ComputeJerkLimitedStoppingEnvelope` kiểm tra $q_1 + \text{max\_delta\_q} \le q_{\max}$ và $q_1 + \text{min\_delta\_q} \ge q_{\min}$:
    - Fast-path **1 lần gọi** trên `v_cand = clamp(wanted, low, high)` cho đường `ACCEPT` danh định.
    - Khi vi phạm trong `MIXED`/`SOFT_CLAMP`: kiểm biên `low`/`high` (rỗng → `REJECT`), giải biên $\Omega$ bằng **Illinois / secant-bisection có bảo vệ** (luôn trả đầu mút an toàn trong ngoặc) và **hậu kiểm ULP bắt buộc** trên đúng `(clamped_q, clamped_qd, clamped_qdd)` (nới lùi nội bộ tối đa vài ULP về phía an toàn khi kẹp; thất bại → fail-closed `REJECT`).
  - **`WorkspaceZoneMonitor` (`enforce_workspace_zones == 1u`):** Chạy hoàn toàn độc lập với `geometryEnabled(c)` (tự kiểm `c.kinematics_configured` + DH/URDF qua `IsValidWorkspaceZoneSet` và `EvaluateWorkspaceZones` cho cả 6R DH lẫn 3..11-DOF URDF), **LUÔN trả `REJECT`** trên cả 3 chế độ `Strictness`.
  - **Ánh xạ Wire `abi_rt_v1.h` (`0..14`):** `j_max` & $\Omega$ → `JOINT_ACC_LIMIT`, `CARTESIAN_ZONE` → `CARTESIAN_LIMIT`, `AXIS_ZONE` → `JOINT_POS_LIMIT`, kèm mã chi tiết tại `SafetyV2DiagnosticsPod::reason`.

### 2.4. `D4` — Tích Hợp `RtCycle.{hpp,cpp}` v2 & Theo Dõi Gia Tốc Cát Tuyến
- Mở rộng `RtCycle.{hpp,cpp}` (`RtCycle.hpp < 100 L`, `0` thay đổi `PreparedCycle` và `RtRollbackEventPod` `376 B`, `0` VLA/`SafetyDynamicLimits`/`WorkspaceZoneMonitor` headers):
  - Thêm `UpdateDynamicLimits`, `UpdateWorkspaceZones`, `UpdateV2Policy`, `GetV2Policy`, `GetLastV2Diagnostics`, `SetInitialAcceleration`, `ResetAccelerationTracking`, `HasAppliedAcceleration`, `GetLastAppliedAcceleration`.
  - Khi `!have_applied_qdd_`: nếu đứng yên (`fb.qd[i] == 0.0` mọi trục hoạt động) cấp `current_qdd = {0}, has_current_qdd = 1u`; nếu đang chuyển động mà chưa gọi `SetInitialAcceleration`, truyền `has_current_qdd = 0u` để `enforce_jerk` fail-closed `REJECT(INVALID_INPUT / MISSING_CURRENT_QDD)`.
  - Chỉ cập nhật `last_applied_qdd_[i] = (r.command.qd[i] - fb.qd[i]) / dt` khi `r.publish && r.command.opcode == RT_OP_SETPOINT && fb_seq_advanced` (bảo toàn chuỗi giảm tốc mượt của `RT_OP_HOLD`); xóa `have_applied_qdd_ = false` trên mọi nhánh `REJECT` / `STALE_FEEDBACK` / `STALE_COMMAND` / `INVALID_ABI` / feedback `INVALID_INPUT`.

---

## 3. Files Allowed & Cổng Kiểm Chứng Bắt Buộc (`R3`)

- **Files Allowed (`PROD_DIFF <= 800` trên `include/ + src/`, public headers `< 100 L`, `.cpp <= 500 L`):**
  - `include/robotcore/safety/SafetyShieldV2Types.hpp` (mới), `include/robotcore/safety/SafetyShield.hpp`, `src/safety/SafetyShield.cpp`, `src/safety/SafetyShieldV2Internal.hpp` (mới), `src/safety/SafetyShieldV2Internal.cpp` (mới), `include/robotcore/rt/RtCycle.hpp`, `src/rt/RtCycle.cpp`.
  - `CMakeLists.txt` (`0.12.1 -> 0.12.2`), `README.md`, `tests/test_safety_shield_v2_jerk_omega_zones.cpp` (mới), `tests/test_rt_cycle_vla_decoupling.cpp`, `tests/sdk_consumer/{CMakeLists.txt,main.cpp}`.
- **Kiểm chứng bắt buộc trước khi bàn giao Dual Review:**
  1. MSVC Release `/W4 /WX` (`0W/0E`) & `100%` worktree CTest PASS (gồm `test_safety_config_api` `sizeof==792` & `25 offsetof`, `test_rt_cycle_vla_decoupling`, `test_safety_shield_v2_jerk_omega_zones`).
  2. **R3 4-nhóm** (`Unit` / `Property >= 10k` / `Fuzz >= 10k` / `Timing` v1 & v2 `ACCEPT` & v2 `CLAMP`) + **4-overload `0`-heap trap** + vòng kín `VlaRuckigAdapter` + `FdccAdmittance` + `RtCycle` với `clamped_qdd = (clamped_qd - ref_qd) / dt` trên `CLAMP`.
  3. **Isolated `/EHs-c- /D_HAS_EXCEPTIONS=0` smoke** cho `SafetyShield` v2 & `RtCycle` + **`/showIncludes` `0` forbidden hits** + **RT/safety regex scan `0` hits**.
  4. **Relocated split-prefix consumer `0.12.2` (`KDL=ON` & `KDL=OFF`)** tái sử dụng `reloc_contracts_011`/`010` từ `v6-u4b-reloc-audit/run1`, `4/4` consumer CTests, negative versions (`0.11`, `0.12.3`, `0.13`, `1.0`, `1.1`, `0.0`, `COMPONENTS NonExistent`, `contracts 0.1.0`, guards), `0` `.pdb`, `0` path leaks.
  5. **`./scripts/gate_local.sh --strict` PASS** (`9/9` checksums, `9/9` root code repos `dirty=0`).

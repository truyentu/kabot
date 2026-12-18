# Checkpoint Unit V6-U4B (`V6-U4B-CORE-FDCC-ADMITTANCE-TANK-AND-CLAMP-ROLLBACK`)

- **Trạng thái:** `COMMITTED_LOCAL_READY` *(PENDING **Human Safety Review `R3 Simulation`** trước merge/HW; `0` merge `m2/m2-03-geometric-jacobian`, `0` push remote; giữ nguyên `PENDING_LINUX_HW`)*
- **Ngày hoàn tất:** 2026-12-07
- **Risk Tier:** `R3` (Hard-RT `0`-heap/`0`-throw/`0`-`<chrono>`/`0`-`<new>` Backward-Euler FDCC/Admittance 5A+5B, Energy Tank thụ động 2-pass, Series-PC tùy chọn, `RtCycle` `CLAMP`/`REJECT`/`RT_OP_HOLD` rollback & hook POD `0`-heap, CMake SDK `0.12.0 -> 0.12.1` — Antigravity V4 `AGENTS.md` #11–#14)
- **Kế hoạch liên quan:** [HYBRID-AI-V6-RND-MASTER-PLAN.md](HYBRID-AI-V6-RND-MASTER-PLAN.md), [V6-U4B.md](V6-U4B.md), [V6-U4A-checkpoint.md](V6-U4A-checkpoint.md), [V6-U3-checkpoint.md](V6-U3-checkpoint.md), [ADR-004](../../repo-docs/decisions/ADR-004-safety-shield.md), [ADR-006](../../repo-docs/decisions/ADR-006-hard-rt-pod-v1.md), [ADR-009](../../repo-docs/decisions/ADR-009-ndof-mixed-revolute-prismatic-units.md), [ADR-011](../../repo-docs/decisions/ADR-011-hybrid-vla-rnd-bridge-and-flywheel-v3.md)

---

## 1. Thông Tin Git & Phạm Vi `V6-U4B` (`repo-core-kernel` SDK `0.12.0 -> 0.12.1`, `PROD_DIFF = 686 <= 800`)

- **Worktree:** `debug_output/HYBRID-AI-V6-RND/v6-u4b-core-fdcc-admittance-wt`
- **Nhánh:** `v6/u4b-core-fdcc-admittance`
- **Local Commit SHA:** `be3fd0d67d0b4a56186ce6a459a03ed5fe769ab0` (`be3fd0d`)
- **Parent SHA:** `75daf99ff692a9c6ec882de7c94c7607f1b726b7` (`V6-U4A`, `v6/u4a-core-ruckig-limits`; `repo-core-kernel` root `m2/m2-03-geometric-jacobian @ fb14ba0e` giữ `dirty=0`)
- **Liên kết nguồn pin CMake cho test worktree:**
  - `robotcontracts 0.1.1`: `debug_output/HYBRID-AI-V6-RND/v6-u3-contracts-vla-wt @ 4ba2e49196101738b65a50cbeec89f7b5b636394`
  - `robot_hardware_sim 0.1.1`: `debug_output/HYBRID-AI-V6-RND/v6-u3-hardware-vla-wt @ 4e89d29dbaf44239a5930254334c25ad49d874b2` (`ContactWallBench`)
- **Tổng diff (`10 files changed, 2506 insertions(+), 43 deletions(-)`):**
  1. **Mã GRC sản phẩm (`PROD_DIFF = 686 <= 800` trên `include/ + src/`, `2/2` public headers `< 100` dòng, `2/2` `.cpp <= 500` dòng):**
     - `include/robotcore/rt/FdccAdmittance.hpp` (`94 < 100` L) & `src/rt/FdccAdmittance.cpp` (`473 <= 500` L):
       - **Đóng gói Hard-RT sạch (`D4`):** `alignas(64) uint8_t storage_[4096]{}` + `FdccImpl` trivially-copyable POD qua `std::memcpy`, `= delete` copy/move, commit nguyên tử fail-closed, `0` `#include <algorithm>`/`<new>`/`<string>`/`<vector>`/`<chrono>`/`SafetyShield.hpp`/`RtCycle.hpp`/`NdofKinematics.hpp`, `0` regex hit `src/rt/`.
       - **Tiền xử lý F/T fail-closed & Khung tọa độ (`D5`):** Kiểm `FT_MAGIC_V1`/`VLA_ABI_VERSION_V1`/`sizeof`/`reserved==0`/flags/12 phần tử finite/freshness/`seq` 32-bit wraparound & chống giả mạo đủ 12 phần tử khi `dseq == 0`; đóng băng `I_f` khi `FT_STATUS_SATURATED`; Butterworth bậc 2 Direct Form II Transposed + deadband liên tục chỉ áp trên $S_p$ (`0` trên $S_f$) + impact gain-scheduling; xoay `VLA_FRAME_TCP` qua $R \in SO(3)$ (`<= 1e-5`), bác trộn `BASE` ↔ `WORKPIECE` (`FRAME_MISMATCH`); `XYZ_TOOL_AXIS_5DOF` (`PPPRR`) cưỡng chế đẳng hướng `[3..5]` `(m/d/k)`, `force_axis_mask` góc all-or-nothing (`0x00`/`0x38`), `ScaleAngularUniform` + co đồng nhất biên vị trí `s ∈ [0, 1]` bảo toàn `z_tcp · out_dxd == 0`, `out_dx == prev_dx + dt * out_dxd` và thụ động rời rạc.
       - **Backward Euler A-stable 5A & 5B + Energy Tank 2-Pass (`D2`, `D3`, `D6`, `D7`):** Nhánh 5A (6D Cartesian Deviation, xuất `xd_cmd_mps_rads` & `xd_cmd_qp_mmps_rads` quy đổi `1000 mm/m`), Nhánh 5B (11-DOF Joint-Space thuần SI $J_{\text{SI}}[0..2] = 10^{-3} J_{\text{raw}}[0..2]$, `0` nghịch đảo $J$, zero-tail `[n_j..10]==0`, trần `ADR-009`/`ADR-010` `0.35 rad / 0.010 m`, anti-windup tại `q_min`/`q_max`), khóa 1 nhánh hoạt động; kiểm `Fin(...)` tường minh trước mọi `MinD`/`MaxD`/`ClampD` chống nuốt `NaN`; Energy Tank 2-Pass (`harvest_ratio ∈ [0, 1]` mặc định `0.8`, Pass 2 hạ `alpha=0, k_use=min(k_req, k_prev)`, khóa `I_f`, 5B `v_dyn` chống che giấu rút tank khi `[lo, hi]` co, 5A `harvest=0` khi Series-PC can thiệp); optional Hannaford & Ryu Series-PC (`enable_series_pc`, mặc định `0`); `Rollback()` hỗ trợ cả `rollback_resets_deviation = 1` (ghép `VlaRuckigAdapter::SyncFromFeedback`) lẫn `0` (standalone), giữ LPF & bảo toàn 2 chiều $T = \min(T_{\text{pre}}, T_{\text{post}})$, $E_{\text{obs}} = \min(E_{\text{obs,pre}}, E_{\text{obs,post}})$, không ghi đè `q_virt` khi `fb_valid == 0`; `ComputeStableFdccParams` (`c_d_factor ∈ [1.8, 2.0]`, $M_{v,\max} \le \min(D_v^2/(4\zeta^2(K_v+K_{\text{env}})), 0.25 D_v \tau_{\text{eff}})$ chống tràn, $H_{q,\max}$ nhân $j_{\text{gain}}^2$, `max_safe_approach_vel_mps`).
     - `include/robotcore/rt/RtCycle.hpp` (`64 < 100` L, `+37`) & `src/rt/RtCycle.cpp` (`165 <= 500` L, `+75/-7`):
       - **`D1`:** Mở rộng `RtCycle.cpp:83` rollback `seam_ = seam_backup; seam_.HaltVelocityKeepOffset();` trên cả `RT_VERDICT_CLAMP` lẫn `REJECT`/`RT_OP_HOLD` (giữ nguyên nhánh `STALE_COMMAND`); thêm `RtRollbackEventPod` (`376 B`, standard-layout, trivially-copyable, `alignof == 8`, `kMaxRollbackHooks = 4`, `0`-heap `noexcept`, `0` thay đổi `PreparedCycle`, `0` VLA/FDCC/Ruckig headers trong `RtCycle.hpp`).
  2. **CMake, Packaging, Docs & Tests:**
     - `CMakeLists.txt` (`+10/-2`), `README.md` (`+47/-18`): nâng SDK `0.12.0 -> 0.12.1` (`SameMinorVersion`), thêm guard `EXISTS ContactWallBench.{hpp,cpp}` chỉ trong `ROBOTKERNEL_BUILD_TESTS` cho `test_safety_fdcc_admittance_and_rollback`.
     - `tests/test_rt_cycle_vla_decoupling.cpp` (`+173` L): 22 `!IsComplete`, 14 `offsetof`, vòng đời hook `kMaxRollbackHooks=4`, reentrant `UnregisterRollbackHook`, `RT_OP_HOLD` đang chuyển động.
     - `tests/test_safety_fdcc_admittance_and_rollback.cpp` (`+1460` L): bộ `R3` 4 nhóm (`Unit` + `Round2RegressionsMajor1To3AndMinor1To5` / `Property` + bẫy `0`-heap 4 overloads + `54/54` ma trận vòng kín `1 kHz` `ContactWallBench` 3×6 cho cả `5A→QP11` & `5B PPPRR/6R` + chứng minh thụ động rời rạc + tích hợp `VlaRuckigAdapter`+`RtCycle` / `Fuzz` 10,000 ca / `Timing`).
     - `tests/sdk_consumer/{CMakeLists.txt,main.cpp}` (`+8/-1`, `+129/-15`): thêm mục tiêu thứ 4 `sdk_consumer_rt_cycle_only` và smoke cả 5A, 5B + hook `CLAMP`.
  3. **Files Cấm Sửa (`0` diff):** `SafetyConfig.hpp` (`sizeof == 792`, `25 offsetof`), `SafetyShield.*`, `RobotPackageLoader.*`, `SafetyDynamicLimits.*`, `VlaRuckigAdapter.*`, `NdofKinematics.*`, `NdofSolverInternal.*`, `RtSeamCorrection.*`, `DoubleSScalar.*`, `RtTrajectoryTrackerN.*`, `third_party/ruckig/`, `9/9` file niêm phong, `ADR-001..011`, và `9/9` code repos chính tại root (`dirty = 0`).

---

## 2. Bằng Chứng Kiểm Chứng Hậu Sửa Cuối (`be3fd0d6`)

| Hạng mục kiểm chứng | Kết quả | Chi tiết |
|---|---|---|
| **Trần `PROD_DIFF` & Public Headers** | **PASS (`686 <= 800`)** | `FdccAdmittance.hpp=94 < 100`, `RtCycle.hpp=64 < 100`, `FdccAdmittance.cpp=473 <= 500`, `RtCycle.cpp=165 <= 500`; tổng `include/+src/` = `94+37+473+75+7 = 686 <= 800`. |
| **MSVC Release `/W4 /WX` & Worktree CTest** | **`0W/0E`, `40/40` PASS (`18.04 s`)** | Toàn bộ 40 CTest trên `v6-u4b-build` (Release) PASS 100% (bao gồm `test_safety_config_api` `sizeof==792` & `25 offsetof`, `test_rt_cycle_vla_decoupling` `1/1`, `test_safety_fdcc_admittance_and_rollback` `12/12`). |
| **R3 4-nhóm & Vòng kín `ContactWallBench` 1 kHz** | **`12/12` PASS (`785 ms`)** | Bẫy `0`-heap 4 overloads **`0` alloc**; **`54/54`** ô ma trận 3×6 (`1e4 / 1e5 / 5e5 N/m` × `delay_ticks ∈ {0,1,3,4,8,16}`) cho `5A→SolveNdofWorkcellQp11`, `5B PPPRR 5-DOF`, `5B 6R` đạt **`0` overload** & `tail_std < 0.5 N`; Fuzz 10,000 ca `0` lỗi; **Timing (Windows Release):** `Fdcc_5A_6D p50=0.9 / p99=1.5 / p999=6.7 µs`, `Fdcc_5B_11DOF p50=1.5 / p99=2.3 / p999=8.1 µs`, `RtCycle_0hook_ACCEPT p50=1.4 / p99=1.9 / p999=8.4 µs`, `RtCycle_1hook_CLAMP p50=1.9 / p99=2.6 / p999=8.5 µs`. |
| **Isolated No-Exceptions Smoke & `/showIncludes`** | **PASS (`0/0` hits)** | `noexcept_fdcc`: `rc=0` (`NOEXCEPT_FDCC_SMOKE_OK`); `noexcept_rtcycle`: `rc=0`; `/showIncludes`: `fdcc_forbidden_hits = 0` (`0` `<new>`, `0` `<algorithm>`, `0` `<string>`, `0` `<vector>`, `0` `<chrono>`, `0` `SafetyShield`/`RtCycle`/`NdofKinematics`/`ruckig`), `rt_forbidden_hits = 0` (`0` VLA headers, `0` `<chrono>`, `0` `FdccAdmittance`/`ruckig`); `rt_scan_hits = 0`. |
| **Relocated Split-Prefix Consumer `0.12.1` & Audit JSON** | **PASS (`5/5` pos, `10/10` neg, `0` leak)** | Bằng chứng [v6_u4b_audit.json](../../debug_output/HYBRID-AI-V6-RND/v6-u4b-reloc-audit/run4/v6_u4b_audit.json): `orig_*_absent = 4/4 true`; `5/5` positive consumers (`kdl_on_012`, `kdl_on_0120`, `kdl_on_0121`, `kdl_off_012`, `kdl_off_0121`) đều PASS **`4/4` CTests**; **`10/10` negative checks fail-closed**; inventory **`38` files (`33 .hpp`, `0 .pdb`, `0` Ruckig headers, `0` ContactWallBench)**, **`44 .obj`** (`has_fdcc_obj: true`); **`0` path leaks** (`0/5`, `0/117`, `0/117`). |
| **`./scripts/gate_local.sh --strict`** (Git Bash, Win/MSVC) | **`LOCAL_GATE: PASS`** | `Protected checksums: 9/9 PASS`; `0` token cấm RT/safety; `repo-contracts: 2/2`, `repo-core-kernel: 35/35 [15.83 s]`, `repo-hardware: 4/4` CTest PASS. |
| **Round-2 Dual Read-Only Subagent Review (`R3`)** | **`2/2 VERDICT: READY`** | `brand-spec-reviewer` (`034aed8b`): **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR / 0 MINOR`); `brand-code-reviewer` (`16513baf`): **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR / 0 MINOR`). *(Toàn bộ `3 Code MAJOR + 5 Code MINOR + 3 Spec MINOR` của Vòng 1 đã đóng sạch và tái kiểm chứng 100%.)* |
| **Vệ sinh Git & Sibling Repos** | **PASS (`9/9` clean)** | `git diff --cached --check` exit `0`, worktree sạch sau commit `be3fd0d67d0b4a56186ce6a459a03ed5fe769ab0` (parent `75daf99ff692a9c6ec882de7c94c7607f1b726b7`); `9/9` code repos chính tại root `dirty = 0`; `0` merge, `0` push, `0` xóa file. |

---

## 3. Giới Hạn Còn Lại, Cổng Bắt Buộc & Bước Tiếp Theo (`V6-U5`)

- **Cổng bắt buộc còn hiệu lực:**
  1. **Human Safety Review (`R3 Simulation`)** bắt buộc trước khi merge `v6/u4b-core-fdcc-admittance @ be3fd0d6` (cùng chuỗi `V6-U4A @ 75daf99f`) vào `m2/m2-03-geometric-jacobian` hoặc chạy phần cứng thật (`AGENTS.md` #12; `.claude/rules/safety.md` #6).
  2. Giữ nguyên **`PENDING_LINUX_HW`** (chưa có Linux `PREEMPT_RT` >= 60 s idle/loaded và GCC/`gcovr` coverage thật; thuộc `V6-U9`).
- **Nợ kỹ thuật mới:** **`0`** (không phát sinh mục mới trong `DEBT.md`).
- **Bước tiếp theo (`Unit V6-U5`, `R3`, `repo-core-kernel` SDK `0.12.1 -> 0.13.0`):**
  - Tạo worktree xếp chồng từ `V6-U4B @ be3fd0d67d0b4a56186ce6a459a03ed5fe769ab0` (nhánh `v6/u5-core-cbf-qp11-shield-v2`), liên kết `robotcontracts 0.1.1` (`4ba2e491`) và `robot_hardware_sim 0.1.1` (`4e89d29d`).
  - Xây clean-room C++17 `0`-heap `NdofCbfQp11` (`n <= 11`, `M <= 128`, Goldfarb-Idnani dual active-set / ADMM theo phong cách `NdofSolverInternal.cpp`, `0` phụ thuộc ngoài) + `SafetyShield::Verify v2` (`j_max` + tập hãm $\Omega$ + Workspace Zones) trong khi **bảo toàn tuyệt đối `sizeof(SafetyConfig) == 792` và `25 offsetof`**, không bypass `ADR-004`.

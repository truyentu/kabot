# Kế Hoạch Triển Khai Unit V6-U5B (`V6-U5B-CORE-NDOF-CBF-QP11`)

- **Trạng thái:** `COMMITTED_LOCAL_READY` *(Local commit `d341e73afb4b8f3c9860639fa851a12f7f20c6c5` trên nhánh worktree `v6/u5b-core-cbf-qp11`, parent `V6-U5A @ 454454b8e54c45264b00a5cc9d665fc6548cd939`; đã vượt Round-2 Dual Read-Only Review `2/2 READY` [`Code 0/0/0`, `Spec 0/0/1`]; PENDING **Human Safety Review `R3 Simulation`** trước merge; giữ `PENDING_LINUX_HW` — xem [V6-U5B-checkpoint.md](V6-U5B-checkpoint.md))*
- **Last updated:** 2026-12-08
- **Risk Tier:** `R3` (Safety-critical Hard-RT `0`-heap/`0`-throw Clean-Room `NdofCbfQp11` + `GoldfarbIdnaniQp11` dual active-set, SDK `0.12.2 -> 0.13.0` `SameMinorVersion` — Antigravity V4 `AGENTS.md` #11–#14; bắt buộc 4 nhóm test Unit / Property `>= 10k` / Fuzz `>= 10k` / Timing `10k` + bẫy `0`-heap 4 overloads + vòng kín 1 kHz Branch 5A & Branch 5B [`VlaRuckigAdapter + FdccAdmittance + NdofCbfQp11 -> SafetyShield v2 -> RtCycle + ContactWallBench + SimulatedDrive`] + isolated `/W4 /WX /EHs-c- /D_HAS_EXCEPTIONS=0` smoke + `/showIncludes` + RT regex scan + relocated split-prefix consumer `0.13.0` `KDL=ON/OFF` `0` leak + `./scripts/gate_local.sh --strict` PASS + Dual Read-Only Review `2/2 READY` + **Human Safety Review `R3` Sim** trước merge/HW)
- **Tài liệu nền:** [HYBRID-AI-V6-RND-MASTER-PLAN.md](HYBRID-AI-V6-RND-MASTER-PLAN.md), [V6-U5A-checkpoint.md](V6-U5A-checkpoint.md), [ADR-004](../../repo-docs/decisions/ADR-004-safety-shield.md), [ADR-006](../../repo-docs/decisions/ADR-006-hard-rt-pod-v1.md), [ADR-009](../../repo-docs/decisions/ADR-009-ndof-mixed-revolute-prismatic-units.md), [ADR-011](../../repo-docs/decisions/ADR-011-hybrid-vla-rnd-bridge-and-flywheel-v3.md), [01_RT_BRIDGE_COMPLIANCE_AND_CBF_SAFETY.md](../research/deep_dives/01_RT_BRIDGE_COMPLIANCE_AND_CBF_SAFETY.md) (§4.3)

---

## 1. Worktree, Nền Xếp Chồng & Phân Bổ Đĩa Tạm (`0` Xóa File)
- **Worktree đích:** `debug_output/HYBRID-AI-V6-RND/v6-u5b-core-cbf-qp11-wt`
- **Nhánh đích:** `v6/u5b-core-cbf-qp11` xếp chồng trực tiếp từ `V6-U5A @ 454454b8e54c45264b00a5cc9d665fc6548cd939` (`repo-core-kernel` SDK `0.12.2 -> 0.13.0`, `SameMinorVersion`).
- **Thư mục tạm ngoài ổ `E:`:** `F:\grc_tmp\v6-u5b-build` và `F:\grc_tmp\v6-u5b-reloc-audit` (tái sử dụng `reloc_contracts_011`/`010` tại `debug_output/HYBRID-AI-V6-RND/v6-u4b-reloc-audit/run1`, chép `v6_u5b_audit.json` `< 20 KB` về `debug_output/HYBRID-AI-V6-RND/v6-u5b-reloc-audit/v6_u5b_audit.json`).
- **Pin CMake test worktree:**
  - `-DROBOT_CONTRACTS_ROOT=E:/DEV_CONTEXT_PROJECTs/generic_robot_control/debug_output/HYBRID-AI-V6-RND/v6-u3-contracts-vla-wt` (`@ 4ba2e491`, `0.1.1`)
  - `-DROBOT_HARDWARE_ROOT=E:/DEV_CONTEXT_PROJECTs/generic_robot_control/debug_output/HYBRID-AI-V6-RND/v6-u3-hardware-vla-wt` (`@ 4e89d29d`, `0.1.1`)
- **Bất biến Scope OUT (`0` diff):** Toàn bộ file sản phẩm hiện hữu (`SafetyConfig.hpp` `sizeof==792`, `SafetyShield.*`, `SafetyShieldV2Types.hpp`, `SafetyShieldV2Internal.*`, `RtCycle.*`, `SafetyDynamicLimits.*`, `WorkspaceZoneMonitor.*`, `NdofKinematics.*`, `NdofSolverInternal.*`, `FdccAdmittance.*`, `VlaRuckigAdapter.*`, `RobotPackageLoader.*`, `third_party/ruckig/`, `cmake/robotcore_kernel-config.cmake.in`), `V6-U5A-DEBT-01`, `9/9` file niêm phong, `ADR-001..011`, `9/9` root code repos (`dirty = 0`).

---

## 2. Thiết Kế Kỹ Thuật Clean-Room `NdofCbfQp11` + `GoldfarbIdnaniQp11`

### 2.1. Public API `include/robotcore/kinematics/NdofCbfQp11.hpp` (`< 100 L`, Zero-Hidden-Padding POD)
- Chỉ `#include <array>`, `<cstddef>`, `<cstdint>`, `<type_traits>`, `<utility>`; forward-declare `UrdfChain11Pod`, `NdofQpLimitsPod`, `SafetyDynamicLimitsPod`, `WorkspaceZoneSetPod`.
- Hằng: `kCbfMaxJoints = 11`, `kMaxCbfConstraints = 128u`, `kMaxCbfCollisionPairs = 16u`.
- Enums (`uint8_t`): `NdofCbfObjectiveMode`, `NdofCbfStatus`, `CbfBackupReason`, `CbfAnchorKind`.
- 4 POD `alignof == 8`, `trivially_copyable`, `standard_layout`, 0 hidden padding:
  - `CbfCollisionSpherePairPod == 72 B`
  - `NdofCbfConfigPod == 272 B` (`uint16_t max_qp_iters` + `3×uint8_t` + `reserved[3]`)
  - `NdofCbfInputPod == 1616 B`
  - `NdofCbfSolutionPod == 312 B`
- 4 hàm `noexcept`: `ToString(NdofCbfStatus)`, `ToString(CbfBackupReason)`, `IsValidNdofCbfConfig`, `SolveNdofCbfQp11` (ghi nguyên tử `out` chỉ khi `OK`/`BACKUP_BRAKING`).

### 2.2. Nhân QP `src/kinematics/GoldfarbIdnaniQp11.{hpp,cpp}` (Private, `0`-Heap, `<= 500 L`)
- Giải $\min \frac{1}{2} x^\top H x + g^\top x$ dưới $l \le x \le h$ (`2n <= 22` cận hộp ngầm `±e_i`, dành trọn `M = 128` hàng cho CBF chuẩn hóa) & $C^\top x \ge d$.
- Loại biến ghim (`h_i - l_i <= 1e-13`) trước GI; duy trì $(J, R)$ bằng phép quay Givens; chống lặp Bland trên `t1 == 0` (chọn chỉ số nhỏ nhất `A[j]`); xử lý phụ thuộc tuyến tính & chứng chỉ vô nghiệm Farkas; hậu kiểm primal/dual/KKT trên bài toán gốc.

### 2.3. Tầng Lọc CBF `src/kinematics/NdofCbfQp11.cpp` (`<= 500 L`)
- **2 chế độ mục tiêu:** `NOMINAL_JOINT_VEL_OSCBF` ($J_\lambda^\#$ Cholesky $m \times m$, $N = I - J_\lambda^\# J_t$, $H = N^\top W_j N + w_{\text{task}} J_t^\top W_t J_t + \epsilon_{\text{tikh}} I_n$ với `tikhonov_eps > 0`, $g = -H \dot{q}_{\text{nom}} - N^\top g_{\text{lim}}$) và `DESIRED_TWIST_WORKCELL` (`tikhonov_eps >= 0`, khớp `SolveNdofWorkcellQp11`). Bắt buộc đẳng hướng `w_task[3] == w_task[4] == w_task[5]` cho `XYZ_TOOL_AXIS_5DOF` (`INVALID_CONFIG` nếu lệch) và `w_task[5]` cho hàng 3 của `XYZ_YAW_4DOF`.
- **3 Jacobian tách bạch:** `J_task`, `J_p` khung thế giới (`ARM_LINK[i]` sau khớp `i`, `WRIST_CENTER` trước `wi`, `FLANGE`/`TCP`, `WORLD_STATIC=0`, mọi cột positioner `== 0.0` chặt), và Gramian đồng nhất `G_m` (`0..arm-1`) tính $\mu = \sqrt{\det(G_m)} = \prod L_{rr}$ qua Cholesky + $\nabla_q \mu$ sai phân trung tâm (`arm_dof < m && enforce_singularity == 1u -> INVALID_CONFIG`).
- **5 họ rào chắn (`0 < gamma * dt_s < 1.0`, `cbf_margin_eps >= 0.0`, `adaptive_margin_mm` kẹp `[eps_teb_mm, eps_max_mm]`):**
  1. `AxisZonePod`: `OUTSIDE_STOP`/`INSIDE_PERMITTED` & 1-axis `INSIDE_STOP` gộp vào `[q_eff_min, q_eff_max]`, đa-trục `INSIDE_STOP` dùng SDF Euclidean.
  2. `CartesianZonePod`: `OUTSIDE_STOP` 6 mặt phẳng $C^1$/điểm, `INSIDE_PERMITTED` chọn vùng sâu nhất $z^*$ 6 mặt phẳng $C^1$/điểm, `INSIDE_STOP` SDF Euclidean trơn ngoài hộp + độ xuyên âm & pháp tuyến hướng ra của mặt gần nhất khi $d_{\text{euc}} == 0$.
  3. `<= 16` cặp cầu va chạm (`dist <= 1e-9 -> DEGENERATE_BARRIER`; bác cả 2 `WORLD_STATIC`, cùng vật rắn, bán kính âm, `r_a+r_b <= 0`, `link_index` sai, đuôi khác 0).
  4. Kỳ dị $h = \mu - \mu_{\min}$.
  5. Tập phanh $\Omega$ trên `[q_eff_min, q_eff_max]` kết hợp chuyển tiếp mềm TEB ZCBF khi $q_0$ nằm trong dải đệm TEB (không kích `EMPTY_BOX_OR_OMEGA` giả) + bảo vệ lùi ULP `dv_ulp` + hậu kiểm vòng ngược `next_q = clamp(q0 + u*dt, q_min, q_max)` bảo đảm `SafetyShield::Verify` v2 trả `ACCEPT` (`0` `CLAMP`/`REJECT` giả).
- **`BACKUP_BRAKING` 0-slack có jerk:** Đường cong chuyển mạch rời rạc $a_{\text{disc}} = \frac{1}{2}(-j_{\max}\Delta t + \sqrt{(j_{\max}\Delta t)^2 + 8 j_{\max}|v_0|})$ kẹp $[-a_{\max}, a_{\max}] \cap [a_0 - j_{\max}\Delta t, a_0 + j_{\max}\Delta t]$ (kéo $a_0 \to 0$ khi $v_0 = 0$, không chattering quanh 0; luôn validate `dyn_limits`).

---

## 3. Files Allowed & Cổng Kiểm Chứng Bắt Buộc (`R3`)
- **Files Allowed (`PROD_DIFF <= 800` trên `include/ + src/`):**
  - `include/robotcore/kinematics/NdofCbfQp11.hpp`, `src/kinematics/GoldfarbIdnaniQp11.{hpp,cpp}`, `src/kinematics/NdofCbfQp11.cpp`.
  - `CMakeLists.txt` (`0.12.2 -> 0.13.0`, thêm `test_safety_cbf_qp11` tại `L216`), `README.md` (`35 .hpp`, `40` files, `47 .obj`).
  - `tests/test_safety_cbf_qp11.cpp` (mới), `tests/test_kinematics_public_api.cpp`, `tests/test_rt_cycle_vla_decoupling.cpp`, `tests/sdk_consumer/{CMakeLists.txt,main.cpp}`.
- **Kiểm chứng bắt buộc:** MSVC Release `/W4 /WX` (`0W/0E`) + `42/42` CTest PASS tại `F:\grc_tmp\v6-u5b-build`; R3 4-nhóm (`>= 10k` Property/Fuzz/Timing + `0`-heap 4 overloads + vòng kín 1 kHz Branch 5A & 5B); isolated `/W4 /WX /EHs-c- /D_HAS_EXCEPTIONS=0` smoke; `/showIncludes` & RT regex scan; relocated split-prefix `0.13.0` (`4/4` pos, `11/11` neg, `40` files, `35 .hpp`, `47 .obj`, `0` leak); `./scripts/gate_local.sh --strict` PASS (`9/9` checksums, `9/9` root repos `dirty = 0`).

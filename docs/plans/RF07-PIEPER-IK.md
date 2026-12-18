# Plan: RF07-PIEPER-IK — Clean-Room Config-Driven 6-DOF Analytical Spherical-Wrist IK

Trạng thái: APPROVED_IN_EXECUTION — Batch B3 (`E1-KIN-CFG-B3-V4`), Antigravity V4 (`AGENTS.md` sau `ORCH-11`)
Last updated: 2026-11-23

## Scope & Governance
- **Task ID:** `RF07-PIEPER-IK`
- **Risk:** `R3` (RT-capable kinematics solver, `noexcept` + 0 heap + 4 nhóm test safety; bắt buộc dual read-only subagent review + human safety review trước merge/hardware).
- **Worktree / Branch:** `debug_output/E1-KIN-CFG-B3-V4/u2-rf07-pieper-ik-workspace/repo-core-kernel`, nhánh `e1/rf07-pieper-ik` (parent: local commit của `RF06-HOME-WS`; siblings read-only `repo-contracts @ be960cf7...`, `repo-hardware @ c2957cec...`).
- **Files Allowed (3 files mới, tổng diff `<= 800`, mỗi `.cpp` `< 500`):**
  1. `repo-core-kernel/src/kinematics/AnalyticalPieperIK.hpp` (internal header, `< 100` dòng, giữ nguyên 7 public headers SDK `0.1.0`)
  2. `repo-core-kernel/src/kinematics/AnalyticalPieperIK.cpp` (`< 500` dòng, clean-room 100%, 0 copy legacy `license: UNVERIFIED`, 0 RT token cấm)
  3. `repo-core-kernel/tests/test_analytical_pieper_ik.cpp` (`< 500` dòng, auto-discovered, 0 sửa `CMakeLists.txt`, đủ 4 nhóm test safety)

## Approved Design (D3 & D4)
- **D3 (Internal header):** Đặt tại `src/kinematics/AnalyticalPieperIK.hpp`, không sửa `include/**` hay `CMakeLists.txt`.
- **D4 (6R Standard-DH Spherical-Wrist Pieper tổng quát):**
  - Nhận `RobotKinConfig` + `(tcp_xyz_mm, tcp_rpy_rad)` tách rời, tính $T_{\text{flange}} = T_{\text{target}} \cdot T_{\text{tcp}}^{-1}$ bằng nghịch đảo rigid trực tiếp (không heap).
  - Kiểm tương thích hình học tường minh (`IsPieperSphericalWristCompatible`): 6 trục revolute, `STANDARD_DH`, `WristType::SPHERICAL`, `ik_solver != NUMERICAL`, $|\alpha_1|=\pi/2$, $\alpha_2=0$, $|\alpha_3|=|\alpha_4|=|\alpha_5|=\pi/2$, $\alpha_6=0$ (tol `1e-9 rad`), $a_4=a_5=a_6=d_5=0$ (tol `1e-9 mm`), $a_2 > 10^{-6}$, $\sqrt{a_3^2+d_4^2} > 10^{-6}$, hỗ trợ $d_2+d_3 \ne 0$ (shoulder offset), mọi `sign ∈ {±1}` & `theta_offset`. Ngoài family → fail-closed `UNSUPPORTED_GEOMETRY`.
  - Fixed-capacity `std::array<PieperIkSolution, 8>` + POD structs + `noexcept` + 0 heap (`static_assert` `is_trivially_copyable_v` & `noexcept`).
  - Fail-closed cho `NaN`/`±Inf`, zero-quaternion / unnormalized quaternion (`PoseToFkTransform`), non-$SO(3)$ matrix ($R^T R \ne I$, $\det(R) \ne +1$, hàng cuối $\ne [0,0,0,1]$).
  - Chuẩn hóa góc O(1) bằng `std::remainder` (0 `while`, không gọi `KinematicsTypes::NormalizeAngle`), chọn bội `±2π` hữu hạn O(1) trong `[q_min, q_max]`, lọc giới hạn khớp fail-closed `!(q >= q_min && q <= q_max)` (0 silent-clamp), xác minh residual FK nội bộ từng nhánh, giữ `SafetyShield` SVD là thẩm quyền singularity.
  - Bổ sung `SelectNearestPieperSolution` (`noexcept`, 0 heap, fail-closed với nonfinite `reference_q`).

## Verification Plan
1. RT-prohibited token scan trên `src/kinematics/AnalyticalPieperIK.{hpp,cpp}` (`0` hits theo regex `scripts/gate_local.sh`).
2. Clean build MSVC 17 2022 x64 Release (`/W4 /WX`), chạy `test_analytical_pieper_ik.exe` kiểm đủ 4 nhóm safety (Unit + Independent Oracle, Property, Fuzz 10k, Timing `p50 < 10 µs`, `p99 < 50 µs`).
3. `./scripts/gate_local.sh --strict` PASS (9/9 checksums, 2/2 + 14/14 + 4/4 CTest PASS).
4. Dual read-only subagent review (`brand-spec-reviewer` & `brand-code-reviewer`), khắc phục mọi `BLOCKER`/`MAJOR`, re-verify toàn bộ trước khi local commit trên `e1/rf07-pieper-ik`.

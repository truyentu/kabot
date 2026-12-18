# Plan: RF06-HOME-WS — Đóng M2-DEBT-01 (Home Position & Workspace AABB Validation)

Trạng thái: APPROVED_IN_EXECUTION — Batch B3 (`E1-KIN-CFG-B3-V4`), Antigravity V4 (`AGENTS.md` sau `ORCH-11`)
Last updated: 2026-11-23

## Scope & Governance
- **Task ID:** `RF06-HOME-WS`
- **Risk:** `R3` (config safety validation gate; bắt buộc dual read-only subagent review + human safety review trước merge/hardware).
- **Base commits:** `repo-core-kernel @ 29beffc5f28ecc8e9444e49dd07cf8b029213945`, `repo-contracts @ be960cf7c5af539b2f7774121e24e288a37c6256` (read-only), `repo-hardware @ c2957cecd2168d9f16f528cdcf676d977219c37a` (read-only).
- **Worktree / Branch:** `debug_output/E1-KIN-CFG-B3-V4/u1-rf06-home-ws-workspace/repo-core-kernel`, nhánh `e1/rf06-home-ws` (`local_commit: true`).
- **Files Allowed:**
  1. `repo-core-kernel/src/config/RobotPackageLoader.cpp`
  2. `repo-core-kernel/include/robotcore/config/RobotPackageLoader.hpp` (chỉ comment nếu cần, 0 đổi struct/API/includes)
  3. `repo-core-kernel/tests/test_robot_package_loader.cpp`

## Approved Design (D1 & D2)
- **D1 (`kinematics.home_position_deg`):** Optional backward-compatible. Nếu khai báo: phải là sequence 6 số hữu hạn (độ), chuyển sang rad, gán vào `RobotKinConfig::home_position`. Nếu vắng mặt: fallback `{0,0,0,0,0,0}` rad nhưng vẫn bắt buộc qua đủ bước kiểm `[q_min, q_max]` và `FK(home) ∈ workspace AABB` (nếu khớp không chứa `0` → fail-closed `INVALID_VALUE`).
- **D2 (Workspace AABB tại home):** Dùng `ComputeForwardKinematics(candidate.kinematics, homeRad, candidate.safety.tcp_xyz_mm, candidate.safety.tcp_rpy_rad, homeTcp)` để kiểm TCP tại `home_position` nằm trong AABB đóng `[workspace_*_min, workspace_*_max]` (fail-closed `!(v >= lo && v <= hi)`). Không bắt workspace chứa gốc `(0,0,0)`, không kiểm singularity/torch-angle tại home, không suy rộng thành toàn reachable set. Mọi lỗi đều fail-closed và giữ nguyên `out`.
- **Preserved invariants:** Không sửa `CMakeLists.txt`, `SafetyConfig.hpp` (792 B), `SafetyShield.*`, `RtCycle.*`, ABI 1; giữ nguyên compile-time decoupling (`RobotPackageLoader.hpp` không include `SafetyShield.hpp` hay `ForwardKinematics.hpp`).

## Verification Plan
1. Build MSVC 17 2022 x64 Release (`/W4 /WX`), chạy trực tiếp `test_robot_package_loader.exe` và `test_safety_config_api.exe`.
2. Chạy `./scripts/gate_local.sh --strict` qua Git Bash (`Protected checksums: 9/9 PASS`, 0 RT token cấm, 2/2 + 13/13 + 4/4 CTest PASS).
3. Kiểm đếm diff `<= 800` dòng và kiểm tra siblings sạch.
4. Soát chéo read-only bởi `brand-spec-reviewer` và `brand-code-reviewer`, khắc phục mọi `BLOCKER`/`MAJOR`, re-verify toàn bộ trước khi local commit trên `e1/rf06-home-ws`.

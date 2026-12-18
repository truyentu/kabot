# RF07-PIEPER-IK checkpoint — Clean-Room Config-Driven 6-DOF Analytical Spherical-Wrist Pieper IK

Trạng thái: COMMITTED_LOCAL; STRICT_GATE_PASS; PENDING_HUMAN_SAFETY_REVIEW_R3; PENDING_LINUX_HW
Last updated: 2026-11-23

## Authorization & Isolated Branch
- **Workflow:** Antigravity V4 (`AGENTS.md` sau `ORCH-11`, Gemini 4 Neon trực tiếp + native read-only `brand-spec-reviewer` & `brand-code-reviewer`).
- **Batch:** Batch B3 (`E1-KIN-CFG-B3-V4`: `RF06-HOME-WS` → `RF07-PIEPER-IK` → `E1-TRJ-CFG`), `local_commit: true`.
- **Risk:** `R3` (RT-capable kinematics solver, `noexcept`/0 heap, đủ 4 nhóm test safety; **bắt buộc human safety review trước merge hoặc chạy phần cứng thật**).
- **Repo / Worktree / Branch:** `repo-core-kernel` tại `debug_output/E1-KIN-CFG-B3-V4/u2-rf07-pieper-ik-workspace/repo-core-kernel`, nhánh `e1/rf07-pieper-ik`.
- **Parent commit:** `daa27b896f22aa4bc29b700aa143c84714bf8be6` (`e1/rf06-home-ws`).
- **Local commit:** `b5a717b2e1f4369360554ae123ecb31f92c901e1` (`local_commit: true`, không push/merge/hardware).
- **Read-only siblings:** `repo-contracts` @ `be960cf7c5af539b2f7774121e24e288a37c6256`, `repo-hardware` @ `c2957cecd2168d9f16f528cdcf676d977219c37a` (sạch, HEAD không đổi).

## Files & Diff Summary (3 files mới, +794/-0 = 794 lines <= 800, 0 sửa include/** / CMakeLists.txt)
1. `src/kinematics/AnalyticalPieperIK.hpp` *(mới, 71 dòng < 100, internal header — bảo toàn 7 public headers SDK `0.1.0`)*: POD structs `PieperIkSolution`, `PieperIkSolutionSet` (`std::array<..., 8>`), `PieperIkStatus`, `PoseToFkTransform` (chặn zero-quat/unnormalized/nonfinite/`norm_tol ∉ [0, 1e-2]`), `IsPieperSphericalWristCompatible`, `SolvePieperIk6`, `SelectNearestPieperSolution`, `ToString`, kèm `static_assert` `is_trivially_copyable_v` và `noexcept`.
2. `src/kinematics/AnalyticalPieperIK.cpp` *(mới, 332 dòng < 500)*: cài đặt clean-room 100% (0 copy mã legacy `license: UNVERIFIED`, 0 Eigen, 0 heap, 0 vòng `while`, 0 RT token cấm); hỗ trợ họ 6R Standard-DH spherical-wrist tổng quát (`|α1|=|α3|=|α4|=|α5|=90°`, `α2=α6=0°`, `a4=a5=a6=d5=0`, `a2>0`, `hypot(a3,d4)>0`, hỗ trợ cả `d2+d3 != 0` shoulder offset, mọi `sign ∈ {±1}` & `theta_offset`, allow-list `ik_solver ∈ {AUTO, ANALYTICAL}`), ngoài family fail-closed `UNSUPPORTED_GEOMETRY`; đảo rigid `T_flange = T_target * T_tcp^-1` tách rời TCP ZYX; kiểm `MulRigid` từng tích/tổng bộ phận chống ẩn tràn; chuẩn hóa góc O(1) `std::remainder` + chọn bội `±2π` hữu hạn trong `[q_min, q_max]` không silent-clamp; rút gọn `std::remainder` tại pole vai/cổ tay (`q5=0`, `q5=π`); tự kiểm FK residual mỗi nhánh; giữ `SafetyShield` SVD là thẩm quyền singularity duy nhất.
3. `tests/test_analytical_pieper_ik.cpp` *(mới, 391 dòng < 500, auto-discovered, 0 sửa `CMakeLists.txt`)*: đủ **4 nhóm test safety R3** — Unit + Independent `OracleFK` (3 họ robot MA2010 / Generic 6R multi-turn / PUMA shoulder-offset đủ 8 nhánh + non-zero ZYX TCP + pole cổ tay `q5=0/π` & vai + đối chiếu `ComputeForwardKinematics` + fail-closed `NaN`/`±Inf`/zero-quat/non-$SO(3)$/unreachable/limits/12 case `UNSUPPORTED_GEOMETRY`/`NUMERICAL_FAULT`/`out` bất biến), Property (240 trial có seed trên 3 họ robot), Fuzz (`10,000` trial có seed phủ 6 specials × 4 kênh không modulo-aliasing, hậu kiểm thống nhất 100% trial, 0 hang/0 NaN), Timing (`50,000` mẫu + 2,000 warmup + anti-DCE).

## Verification Evidence (Windows/MSVC Release `/W4 /WX`, VS 17 2022 x64, MSVC 19.40)
- **RT Token Scan & Line Budget (`debug_output/E1-KIN-CFG-B3-V4/u2_checks.json`):** `total_lines = 794 <= 800`, `.cpp` `< 500`, `rt_token_total_hits = 0` trên `src/kinematics/AnalyticalPieperIK.{hpp,cpp}`.
- **Clean Rebuild (`debug_output/E1-KIN-CFG-B3-V4/u2_clean_build.log`):** `--clean-first` 0 warning / 0 error.
- **Strict Local Gate (`debug_output/E1-KIN-CFG-B3-V4/u2_gate_strict.log`):** **PASS** (`Protected checksums: 9/9 PASS`, `0` RT token cấm, `repo-contracts` 2/2, `repo-core-kernel` 14/14, `repo-hardware` 4/4).
- **Direct GTest & Timing (`debug_output/E1-KIN-CFG-B3-V4/u2_pieper_test.log`):** **5/5 PASSED**, `PIEPER_IK_SOLVE_NS avg=5592.31 p50=4700 p99=13600 p999=55600 max=1249200` (`p50 = 4.7 µs < 10 µs`, `p99 = 13.6 µs < 50 µs`, thấp hơn nhiều trần `100 µs` của `rt-path.md`).
- **Native Subagent Cross-Review (Read-Only):**
  - Vòng 1: `brand-spec-reviewer` PASS (`0/0/5`); `brand-code-reviewer` PASS (`0/0/6`).
  - Tinh chỉnh gọn các `MINOR` giá trị cao (allow-list `ik_solver`, kiểm từng tích trong `MulRigid`, `std::remainder` tại pole, unit test `NUMERICAL_FAULT`/`norm_tol`, hậu kiểm thống nhất cả 10,000 trial Fuzz) và re-verify toàn bộ (`--clean-first` + strict gate + direct test):
    - `brand-spec-reviewer` (Vòng 2): **PASS** (`0 BLOCKER`, `0 MAJOR`, `0 MINOR mở mới`).
    - `brand-code-reviewer` (Vòng 2): **PASS** (`0 BLOCKER`, `0 MAJOR`, `0 hồi quy mới`).

## Limits & Debt Disposition
- `SURVEY-DEBT-02`: **đóng lõi Analytical Spherical-Wrist IK trên nhánh** (`e1/rf07-pieper-ik` @ `b5a717b2e1f4369360554ae123ecb31f92c901e1`; chờ human safety review R3 & merge); numerical KDL fallback cho robot non-spherical vẫn giữ **`DEFER`** (xây mới Non-RT sau nếu cần, không transplant legacy `KDLKinematics.cpp`).
- Bảo toàn nguyên vẹn 7 public headers SDK `0.1.0`, `SafetyConfig` 792 B, ABI 1, `PENDING_LINUX_HW`, `STRUCT-DEBT-02`.

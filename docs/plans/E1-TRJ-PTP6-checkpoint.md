# E1-TRJ-PTP6 checkpoint — Clean-Room 6-Axis Synchronized Joint-Space PTP

Trạng thái: COMMITTED_LOCAL; STRICT_GATE_PASS; PENDING_HUMAN_SAFETY_REVIEW_R3; PENDING_LINUX_HW
Last updated: 2026-11-22

## Authorization & Isolated Branch
- **Workflow:** Antigravity V4 (`AGENTS.md` sau `ORCH-11`, Gemini 4 Neon trực tiếp + native read-only `brand-spec-reviewer` & `brand-code-reviewer`).
- **Batch:** Batch B2 (`E1-TRJ-SCALAR` → `E1-TRJ-PTP6` → `RF05-KIN-CHAR`), `local_commit: true`.
- **Risk:** `R3` (RT 6-axis sampler + ranh giới motion limits & `RtCycle::override_pct`; đủ 4 nhóm test safety + vòng khép kín qua `RtCycle::Prepare -> SafetyShield`; **bắt buộc human safety review trước merge hoặc chạy phần cứng thật**).
- **Repo / Worktree / Branch:** `repo-core-kernel` tại `debug_output/E1-TRJ-KIN-B2-V4/u2-ptp6-workspace/repo-core-kernel`, nhánh `e1/trj-ptp6`.
- **Parent commit:** `f8d3f6b36e2f2f6dbecc23ed1c74ad229d13f6c1` (`e1/trj-scalar`).
- **Local commit:** `7e9a5cb655d075b4442d5dc2c2ba22b3565febe5` (`local_commit: true`, không push/merge/hardware).
- **Read-only siblings:** `repo-contracts` @ `be960cf7c5af539b2f7774121e24e288a37c6256`, `repo-hardware` @ `c2957cecd2168d9f16f528cdcf676d977219c37a` (sạch, HEAD không đổi).

## Files & Diff Summary (4 files mới, +791/-0 = 791 lines <= 800, 0 tracked modified)
1. `src/trajectory/JointMotionLimits6.hpp` *(mới, 45 dòng, internal header)*: struct POD `JointMotionLimits6` & `JointMotionCap6`, builder fail-closed `BuildJointMotionLimits6`, chỉ include `SafetyConfig.hpp` (không `SafetyShield.hpp`, không Eigen/KDL/yaml/spdlog), `static_assert(PTP6_NUM_JOINTS <= safety::MAX_JOINTS)` + `is_trivially_copyable_v` + `noexcept`, 0 hardcoded robot defaults.
2. `src/trajectory/JointPtp6.hpp` *(mới, 49 dòng, internal header)*: `JointPtp6Request` (dùng `plan_speed_scale` $\in (0,1]$, tách khỏi `RtCycle::override_pct`), `JointPtp6Sample`, `JointPtp6Plan`, `PlanJointPtp6`, `SampleJointPtp6`, `SampleJointPtp6Step` với `static_assert` `is_trivially_copyable_v` & `noexcept`.
3. `src/trajectory/JointPtp6.cpp` *(mới, 246 dòng < 500)*: clean-room 100% (tách hoàn toàn khỏi `CHAR-DEBT-02`), common-$T$ căn lưới `ceil` có khóa tràn $2^{52}$ và không rút ngắn `T_native`, chain-rule scaling ($r, r^2, r^3$), `ValidatePlanSnapshot` kiểm chặt `r == T_i / T_common`, stationary `q0 == q1`, `any_moving`, tách `SampleJointPtp6Validated` tránh validate lặp, fail-closed giữ nguyên `out` trên mọi đường lỗi.
4. `tests/test_ptp6_trajectory.cpp` *(mới, 451 dòng < 500, auto-discovered, không sửa `CMakeLists.txt`)*: đủ 4 nhóm test R3 + vòng khép kín qua `RtCycle::Prepare -> SafetyShield` — Unit + independent chain-rule & central finite-difference oracle (`CASE-14..17`, corrupted snapshots, step-count overflow), Property (arrival đồng bộ `t=0/T_minus/T_common` cho cả 6 trục + bounds tại knots `sa/sm/sb` + Simpson quadrature chính xác từng pha giãn), Fuzz (`10,000` trials không modulo-aliasing phủ 6/6 fault specials trên `limits`, `scale`, `q0/q1`, `t`, 5 chế độ `step`), Timing (`100,000` calls + warmup + anti-DCE), và Integration (quỹ đạo 4 chế độ `CRUISE_TRAP`/`ACC`/`TRI`/`ZERO` với `cmd.override_pct = 1.0f`: 100% `ACCEPT` ở `scale=0.99 HARD_REJECT` + settle `qd==0`, non-vacuous boundary ở `scale=1.0 HARD_REJECT` & `MIXED`, cộng E-stop & stale-feedback fail-closed không bypass).

## Verification Evidence (Windows/MSVC Release `/W4 /WX`, VS 17 2022 x64, MSVC 19.40)
- **RT-Prohibited Token Scan (`debug_output/E1-TRJ-KIN-B2-V4/u2_checks.json`):** `0` hits trên toàn bộ 5 file `src/trajectory/**`.
- **Strict Local Gate (`debug_output/E1-TRJ-KIN-B2-V4/u2_gate_strict.log`):** **PASS** (`Protected checksums: 9/9 PASS`, `repo-contracts` 2/2, `repo-core-kernel` 13/13, `repo-hardware` 4/4).
- **Direct GTest & Timing (`debug_output/E1-TRJ-KIN-B2-V4/u2_ptp6_test.log`):** **7/7 PASS**, `JOINT_PTP6_SAMPLE_NS avg=383.996 p50=400 p99=700 p999=1600 max=178000` (`p50 < 10 µs`, `p99 < 50 µs`, vượt xa trần `200 µs` của `rt-path.md`).
- **Native Subagent Cross-Review (Read-Only):**
  - Vòng 1: `brand-spec-reviewer` gắn 3 MAJOR + 4 MINOR; `brand-code-reviewer` gắn 3 MAJOR + 2 MINOR (`ValidatePlanSnapshot` in-range `time_scale` & stationary guard, Fuzz modulo-aliasing, Property endpoints/knots, Integration multi-regime & `scale=1.0` non-vacuous check).
  - Sau khi khắc phục toàn bộ MAJOR + MINOR và re-verify (`u2_checks.json`, `u2_gate_strict.log`, `u2_ptp6_test.log`):
    - `brand-spec-reviewer` (Vòng 2): **PASS** (`0 BLOCKER`, `0 MAJOR`, `0 MINOR`).
    - `brand-code-reviewer` (Vòng 2): **PASS** (`0 BLOCKER`, `0 MAJOR`, `0 MINOR`).

## Limits & Debt Disposition
- `CHAR-DEBT-02`: `JointPtp6` clean-room tách rời hoàn toàn khỏi legacy coordinator (không kéo Eigen/KDL/positioner/gravity/observation guard/fixed-8); legacy coordinator vẫn giữ DEFER.
- `CHAR-DEBT-03`: **đóng phần `M-TRJ`** (struct `JointMotionLimits6` không hardcode + ranh giới `plan_speed_scale` vs `RtCommandV1::override_pct = 1.0f`, bảo toàn `SafetyConfig` 792 B & ABI 1, không tuyên bố Shield kiểm jerk); giữ `OPEN` phần YAML schema `max_jerk_deg_s3` (`M-CFG`) và live dynamic override/controlled stop (`M-RT`/`M-APP`) cho các unit tích hợp sau.
- Bảo toàn `PENDING_LINUX_HW`, `M2-DEBT-02`, `STRUCT-DEBT-02`, và allowlist 7 public headers SDK `0.1.0`.

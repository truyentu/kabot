# Kế hoạch triển khai `B21-DEBT01-U3A-BURST-LOOKAHEAD-SPLINE-AND-6R2-RTCP` (`R3`)
Trạng thái: R3_SIM_SIGNED_OFF_CONSOLIDATED_MAIN (`repo-controller-app main @ 24b79d23`, merged `--no-ff` from `28e995e2`, `D1..D6 = A`)
Last updated: 2026-12-12

## 1. Mục tiêu & Phạm vi (Scope Fence đã duyệt)
- **Task ID / Risk Tier:** `B21-DEBT01-U3A-BURST-LOOKAHEAD-SPLINE-AND-6R2-RTCP` (**`R3`** — đóng mục `#1` của `B21-DEBT-01` trên nhánh feature, chờ Human Safety Review `R3 Simulation` trước khi merge `--no-ff` vào `main`).
- **Baseline:** `repo-controller-app main @ aa2aa0a5`, worktree `debug_output/B21-DEBT01-U3A/app-wt`, nhánh `feat/b21-debt01-u3a-lookahead-spline-rtcp`, build `debug_output/B21-DEBT01-U3A/build` (MSVC 2022 x64 Release `/W4 /WX`, liên kết `debug_output/REAL-ROBOT/reloc_u1_consolidated`).
- **Dọn đĩa Tier 1 (`D3=A`):** Đã hoàn tất (`4` thư mục `build/` `rp=0` đã hợp nhất `main`, giải phóng `2.218 GiB`, `E:` xuống `87.73%` / `14.64 GiB` trống, `PROTECTED_MISSING=0`).
- **Files Allowed (Product diff `< 800 L` theo trần cứng `AGENTS.md #5` — gồm cả tính gộp extraction `-274 L` từ `BurstPreflightPipeline.cpp` + file helper mới `BurstTrajectoryBuildersInternal.{hpp,cpp}`, `.cpp <= 450 L` trừ `HybridBurstOrchestrator.cpp <= 500 L`, public `.hpp < 100 L`, 100% CRLF):**
  1. `repo-controller-app/include/robotcontroller/exec/BurstPreflightPipeline.hpp` (`<= 44 L`, thêm `const robotcore::kinematics::PositionerConfigPod* optional_pos_cfg = nullptr` ở cuối aggregate).
  2. `repo-controller-app/src/exec/BurstPreflightPipeline.cpp` (`<= 450 L`).
  3. `repo-controller-app/src/exec/BurstTrajectoryBuildersInternal.hpp` (mới, nội bộ `src/exec/`, `<= 120 L`).
  4. `repo-controller-app/src/exec/BurstTrajectoryBuildersInternal.cpp` (mới, nội bộ `src/exec/`, `<= 450 L`, auto-glob).
  5. `repo-controller-app/include/robotcontroller/exec/HybridBurstOrchestrator.hpp` (`< 100 L`, thêm `SetPositionerConfig` lưu by-value `PositionerConfigPod` + `has_pos_cfg_` cho `D2=A`).
  6. `repo-controller-app/src/exec/HybridBurstOrchestrator.cpp` (`<= 500 L`, truyền `has_pos_cfg_ ? &pos_cfg_ : nullptr` vào `BurstPreflightContext`).
  7. `repo-controller-app/src/ipc/CellSharedContext.cpp` (`+7/-1 L`, gọi `SyncPackageCalibrationState` và nối `pos_->Calib().Config()` khi `verified && !CalibCorrupt()`).
  8. `repo-controller-app/tests/test_b21_debt01_u3a_lookahead_rtcp_r3.cpp` (mới, bộ test 4 nhóm R3, `0` sửa test cũ).
- **Scope OUT:** `0` sửa `SafetyShield.*`, `RtCycle.*`, `repo-core-kernel`, `repo-contracts`, `repo-hardware`, `repo-perception-ai`, `repo-hmi*`, `CMakeLists.txt`, `WeldProcessController.*`, `BurstStepTrackerN.*`, `BackwardTraceRingBuffer.*`, các file IPC của `#2b`, 9 file niêm phong, `ADR-001..012`; `0` sửa assertion test cũ; `0` merge `main` trước Human Safety Review (`R3 Simulation`); `0` push remote.

## 2. Thiết kế Toán học & An toàn cốt lõi
1. **Chuỗi động học `6R+2` Legacy DH + hiệu chuẩn `PositionerConfigPod` (`D2=A`):**
   - Không ghi đè `ctx.pkg.ndof_urdf` bằng `BuildUrdfChain11FromStandardDh6` khi `pkg.ndof_urdf.configured == 1u` (bảo toàn đầy đủ `ext_dof = 2` và `positioner_*`).
   - Khi `ctx.optional_pos_cfg != nullptr`: xác thực `mode == URDF_CHAIN`, kiểm `VerifyRigidTransformAndInverse(workpiece_mount)` và `ComputePositionerFk`, hợp `T_fp_eff = T_faceplate * workpiece_mount` vào `chain.positioner_faceplate_{xyz,rpy}` cùng `positioner_base_{xyz,rpy}` và giới hạn `E1/E2` giao với `sc_tool`.
2. **Giải IK chính xác & hiệu năng `< 5000 ms`:**
   - 6R standard DH cổ tay cầu (`IsPieperSphericalWristCompatible`): dùng `SolvePieperIk6` + `SelectNearestPieperSolution` (chặn nhảy nhánh `> 2.4 rad` trên `LIN`/`CIRC`/`SLIN`) cho cả non-RTCP và `6R+2` RTCP khi `has_ext_axes == true` (hoặc khóa toàn bộ positioner qua `ex_ax_ignore_mask`).
   - `use_rtcp && has_ext_axes`: nội suy mượt `E1/E2` theo đích tường minh, biến đổi pose phôi sang base `T_world_wp(E1,E2) * T_wp_target` rồi giải IK tay máy.
   - `use_rtcp && !has_ext_axes`: nếu `ex_ax_ignore_mask` khóa toàn bộ trục positioner thì cố định `seed_q[ext]` và giải IK tay máy; nếu khóa bán phần trục positioner thì từ chối fail-closed `RTCP_PARTIAL_EXT_IGNORE_UNSUPPORTED`; ngược lại dùng `SolveNdofWorkcellIk` warm-start.
   - `urdf_ndof` / phi-cầu non-RTCP: warm-start 1-seed (`SolveNdofWorkcellIk` hoặc `SolveNdofArmIk` tại điểm đầu/cuối hoặc khi cần chuyển nhánh).
3. **Nối lõi `repo-core-kernel` theo từng nhóm `MotionPrimitiveKind`:**
   - **Chuỗi `LIN`/`LIN_REL` không weave:** tính trước `d_eff[i] = min(c_dis[i], 0.48*min(L[i], L[i+1]))` (góc đảo chiều với `dot <= -1.0 + 2.0e-5`, tức $\ge 179.64^\circ$, hạ về exact-stop), chạy 4-pass `OptimizeVelocityLookAhead` qua vòng hội tụ trên độ dài cạnh đã cắt `L_eff[i] * (1 - 1e-6)`, kẹp vận tốc góc theo gia tốc hướng tâm Bezier $v_c \le \sqrt{0.88 a_{\max} d_{\text{eff}} \cos^2(\theta/2)/\sin(\theta/2)}$, lấy mẫu `1 ms` bằng `PlanMoveL`/`SampleMoveL` + `PlanCartesianCornerBlend`/`SampleCartesianCornerBlend`, có vòng co giãn tốc độ khi `|qd|`/`|qdd|` chạm biên `SafetyConfig`. Đoạn `orientation_only`/`stationary` đi thẳng `PlanMoveL` (và tự động mở rộng thời lượng theo `ExtDurForMove` khi xoay trục ngoài tại chỗ).
   - **`CIRC` không weave:** kẹp $v_{\max} \le \min(v_{\text{cmd}}, \sqrt{a_{\max} R})$, lập kế hoạch bằng `PlanMoveC`/`SampleMoveC` exact-stop.
   - **`LIN`/`LIN_REL`/`CIRC` có `has_weave`:** giữ nguyên `WEAVE_CDIS_SUPPRESSED_EXACT_STOP`, nền Double-S `SampleMoveL`/`SampleMoveC` cộng dao động weave (cửa sổ biên mềm đầu/cuối để `qd = 0`).
   - **`SLIN` (`<= 32` knots/chunk):** gọi `PlanCartesianSpline`/`SampleCartesianSpline`, knot suy biến `< 1e-3 mm` từ chối fail-closed, chunk `> 31` đoạn dừng sạch `v = 0` tại biên chunk.
   - **`PTP_SPLINE` / multi-`PTP` có `c_dis > 0` (`<= 32` knots/chunk):** gọi `PlanJointSplineN`/`SampleJointSplineN`; `PTP`/`PTP_REL` đơn đoạn hoặc `c_dis == 0` gọi `PlanJointPtpN`/`SampleJointPtpN` (kèm co giãn nếu `max(v_base, v_wp)` vượt trần T1 `250 mm/s` / `travel_speed_max_mm_s`).
4. **P4 Dynamic OBB Collision & P6 Dual-Frame T1 Cap:**
   - Khi `chain.positioner_configured != 0` và có `optional_scene`: xoay động mọi OBB `workpiece`/`pos_*`/`faceplate*` theo `T_delta = T_world_fp(q) * inv(T_world_fp(home))` (cả `6R+2` legacy DH lẫn `9-DOF urdf_ndof`).
   - Tại P6 (`SafetyShield HARD_REJECT` không sửa): khi `use_rtcp == true`, kiểm đồng thời `v_tcp = max(v_base, v_wp) <= 250 mm/s` trong T1.

## 3. Kế hoạch TDD & Cổng kiểm chứng Bắt buộc
- **TDD Red:** Thêm `tests/test_b21_debt01_u3a_lookahead_rtcp_r3.cpp` chạy đỏ tất định trên `aa2aa0a5` trước khi sửa product code.
- **TDD Green & 4 nhóm R3:** Unit + Property + Fuzz (`>= 10,000` mẫu) + Timing (65-corner `< 5000 ms`, `6R+2` RTCP & `9-DOF` latency, P6 `0`-heap).
- **Build & Test:** MSVC Release `/W4 /WX` `0W/0E`, `--gtest_repeat=3` cho test R3 mới + `test_hybrid_burst_orchestrator_isr` + `test_skill_template_gate_r3` + `test_bounded_autonomy_8gate_r3`, 100% CTest worktree, `./scripts/gate_local.sh --strict` PASS (`9/9`).
- **Dual Review & Stop Gate:** `brand-spec-reviewer` + `brand-code-reviewer` (`2/2 READY`, giải quyết 100% `BLOCKER`/`MAJOR` và re-verify) → local commit trên `feat/b21-debt01-u3a-lookahead-spline-rtcp` → **DỪNG tại Human Safety Review (`R3 Simulation`)**.

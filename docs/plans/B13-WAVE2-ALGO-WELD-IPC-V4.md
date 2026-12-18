# Kế hoạch Tổng thể Batch B13 — `B13-WAVE2-ALGO-WELD-IPC-V4`
Trạng thái: DONE (7/7 units completed & consolidated on top-level branches; `PENDING_HUMAN_SAFETY_REVIEW_R3`, `PENDING_LINUX_HW`)
Last updated: 2026-11-25

## 1. Human Safety Review `R3` Sign-off đã ghi nhận (Batch B12)
- Người dùng đã chốt sign-off `R3` cho Batch B12 (`b620e4e5`, `7323af1a`, `65a7d66f`, `76b3ae4f` và hai merge head `c13b394f`, `a0caadb8`) trong phạm vi **Simulation / SDK `0.3.0` / Local Consolidated Main** (giữ nguyên `PENDING_LINUX_HW`, cấm push remote, cấm chạy phần cứng thật).

## 2. Mục tiêu & Thứ tự 7 Unit của Batch B13
1. **`B13-U1-CORE-TORCH-ORIENTATION` (`R3`, `repo-core-kernel`):** Inspire `SeamFrameBuilder` + `TorchOrientationComputer` thành POD 0-heap `WeldTorchOrientation` (`mm`/`rad`, `noexcept`, sửa dấu `stickout_mm` rút dọc $-\hat{\mathbf{z}}_{\text{TCP}}$), đối chiếu 1-1 legacy.
2. **`B13-U2-CORE-TWIST-DECOMPOSITION` (`R3`, `repo-core-kernel`):** Inspire `TwistDecomposition` (Huo & Baron TWA 5-DOF + DLS) sang POD 0-heap $6\times 6$, khớp hàng `[v_mm (0..2); ω_rad (3..5)]` + chuẩn hóa SI `1e-3 m/mm` + hysteresis không khuếch đại vận tốc, đối chiếu 1-1 legacy.
3. **`B13-U3-CORE-SDK-040-PKG` (`R2`, `repo-core-kernel` + merge `m2/m2-03-geometric-jacobian`):** Đóng gói `robotcore_kernel 0.4.0` (`17` `.hpp`, `15` `.obj`, `22` files), relocated split-prefix consumer `KDL=ON` & `KDL=OFF` `3/3` PASS, `6/6` negative checks, `0` leaks.
4. **`B13-U4-PER-LASER-SEAM-TRACKER` (`R2`, `repo-perception-ai` + merge `main`):** Inspire `ProfileProcessor` + `JointDetector` + `SeamTracker` thành `LaserSeamTracker` tất định (V-Groove/Lap/Fillet RANSAC `rng_seed`, Kalman 4 trạng thái chuẩn vật lý chia `dt_s` từ `CLOCK_MONOTONIC`, $SE(3)$ `T_flange_sensor`, kẹp biên bão hòa `max_offset_mm`/`max_step_rate_mm_s`/`tracking_lost` fail-closed, `review_status == "proposal"`, ghi `D9`).
5. **`B13-U5-APP-TWA-JOG-CONTINUOUS-EXEC` (`R3`, `repo-controller-app`):** Nâng lên SDK `0.4`, xây dựng `ContinuousMotionExecutor` (nội suy Hermite thời gian ảo $\tau(t)$ hỗ trợ `speed_override` `[0..1]` qua `RtCycle` + `SafetyShield`), tích hợp TWA Cartesian Jog mượt vào `MotionSimRunner`, mở rộng `JobManager` chạy đoạn quỹ đạo liên tục.
6. **`B13-U6-APP-WELD-IPC-DEBT01-CLOSURE` (`R3`, `repo-controller-app` + merge `main`):** Đóng phần daemon `B12-DEBT-01` (`NONE` + 6 mẫu `WeavePattern` + `figure8_ratio` trên `WeldWorkflowCoordinator` & `ScanToWeldCoordinator`, lệnh `PLAN_CONTINUOUS_WELD_JOB` nối `AnalyzeWeldPathConfig` + `PlanContinuousWeldPath` + `WeldTorchOrientation` + `CheckStepTrajectoryCollisionFree`).
7. **`B13-U7-HMI-WEAVE6-CONTINUOUS-WELD-E2E` (`R3`, `repo-hmi` + merge `main` & khép sổ B13):** Đóng phần WPF SmartPAD `B12-DEBT-01` (6 mẫu weave + `figure8_ratio` + `PlanContinuousWeldJob`), chạy E2E 3 tiến trình + `< 1 ms` Flywheel CLI, cập nhật `CURRENT_STATE.md`, `DEBT.md`, checkpoints, `verification.json`.

## 3. Ràng buộc Bất biến Toàn đợt
- `<= 800` dòng diff/unit; mọi public header mới/sửa `< 100` dòng; mọi `.cpp` C++ mới/sửa `<= 500` dòng.
- `0` xóa file, `9/9` file niêm phong nguyên vẹn, `33/33` file tham chiếu `E:/DEV_CONTEXT_PROJECTs/Robot_controller/src/core/src/` khóa SHA-256 chỉ đọc 100%.
- TDD Red → Green bắt buộc cho mọi code mới; Dual independent review (`brand-spec-reviewer` & `brand-code-reviewer`) giải quyết dứt điểm mọi `BLOCKER`/`MAJOR` và re-verify trước commit.

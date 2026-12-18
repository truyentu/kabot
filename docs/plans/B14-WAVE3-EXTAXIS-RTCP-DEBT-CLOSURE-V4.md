# Kế hoạch Tổng thể Batch B14 — `B14-WAVE3-EXTAXIS-RTCP-DEBT-CLOSURE-V4`
Trạng thái: IN_PROGRESS
Last updated: 2026-11-25

## 1. Human Safety Review `R3` Sign-off đã ghi nhận (Batch B13)
- Người dùng đã xác nhận sign-off `R3` cho Batch B13 (`42ba3acb`, `ae3b9894`, `d6f41ebb`, `1d6c8584`, `78bc7d1c` cùng 3 merge head `99419245`, `28b04e7a`, `628ec335`) trong phạm vi **Simulation / SDK `0.4.0` / Local Consolidated Main** (giữ nguyên `PENDING_LINUX_HW`, cấm push remote, cấm chạy phần cứng thật).

## 2. Mục tiêu & Thứ tự 7 Unit của Batch B14
1. **`B14-U1-CORE-M2-DEBT02-EXTAXIS-CONFIG` (`R3`, `repo-core-kernel`):** Đóng dứt điểm `M2-DEBT-02` — chuẩn hóa slot không hoạt động `num_joints..10` (`== 0.0` fail-closed) trên `SafetyConfig`, `SafetyShield`, `RtCycle`; mở rộng `SafetyShield` hỗ trợ `num_joints ∈ [6, 11]` (`6 + num_external_axes`, bảo toàn `sizeof(SafetyConfig) == 792` & toàn bộ offset cũ) và mở rộng `RobotPackageLoader` nạp tùy chọn `external_axes` (`0..5` trục xoay `rotary` `deg -> rad`, từ chối `prismatic` với `LoadError::UNSUPPORTED`).
2. **`B14-U2-CORE-POSITIONER-GRAVITY-RTCP-KIN` (`R3`, `repo-core-kernel`):** Inspire & sửa lỗi từ nguyên lý cơ bản `PositionerKinematics`, `PositionerInverseKinematics`, `GravityConstraintSolver`, `WorkpieceFrame` sang POD `0`-heap `PositionerKinematics` (`#define EIGEN_NO_MALLOC`, `noexcept`, Jacobian giải tích $6\times 2$ SI `mm/rad` & `rad/rad`, IK giải tích lượng giác đóng 2-DOF cho tư thế hàn sấp 1G + DLS $2\times 2$, biến đổi khép vòng RTCP `Workpiece <-> RobotBase`).
3. **`B14-U3-CORE-MULTIAXIS-PTP-TRACKER` (`R3`, `repo-core-kernel`):** Đóng phần Core `CHAR-DEBT-02` & đáp ứng `M1_ACCEPTANCE C5` (`ptp_with_external`) — xây dựng POD `0`-heap `JointPtpN` (`DoubleSScalar` đồng bộ `N ∈ [6, 11]` trục) và `RtTrajectoryTrackerN` (bám thời gian ảo $\tau(t)$ 1 kHz hỗ trợ `speed_override ∈ [0, 1]`, `0%` feed-hold & resume dưới `RtCycle` + `SafetyShield` `HARD_REJECT`, zero-fill `N..10`).
4. **`B14-U4-CORE-SDK-050-PKG` (`R2`, `repo-core-kernel` + merge `m2/m2-03-geometric-jacobian`):** Đóng gói `robotcore_kernel 0.5.0` (`SameMinorVersion`, `20` `.hpp`, `18` `.obj`, `25` installed files), relocated split-prefix consumer `KDL=ON` & `KDL=OFF` `3/3` PASS, `6/6` negative checks, `0` leaks.
5. **`B14-U5-APP-POSITIONER-CALIB-RTCP-PLANNER` (`R3`, `repo-controller-app`):** Nâng lên SDK `0.5`, mở rộng `MailboxFeedbackPort` & `MotionSimRunner` chạy đồng bộ `6..8` trục dưới `RtCycle` + `SafetyShield`, xây dựng `RtcpWeldPlanner` (hiệu chuẩn bàn gá 3 pha + `PlanRtcpContinuousWeld` đóng trọn vẹn `CHAR-DEBT-02`, kiểm va chạm OBB động theo `T_posFK(e1, e2)` và khóa FK `<= 250 mm/s` trong `MANUAL_T1`).
6. **`B14-U6-APP-EXTAXIS-RTCP-IPC` (`R3`, `repo-controller-app` + merge `main`):** Xây dựng `PositionerRtcpCoordinator` mở `GET_EXTERNAL_AXES`, `SET_POSITIONER_ANGLE`, hiệu chuẩn 3 pha & `PLAN_RTCP_WELD_JOB` trên `ipc/1.0`, mở khóa có kiểm soát `external_axes` trong `WeldJobAdapter.cpp`, nối vào `ScanToWeldCoordinator` & `ControllerDaemonHost`.
7. **`B14-U7-HMI-POSITIONER-RTCP-WELD-E2E` (`R3`, `repo-hmi` + merge `main` & khép sổ B14):** Bổ sung `PositionerSupervisionModel.cs` & bảng điều khiển External Axes / RTCP trên WPF SmartPAD, chạy E2E 3 tiến trình + `< 1 ms` Flywheel CLI, cập nhật `CURRENT_STATE.md`, `DEBT.md`, checkpoints, `verification.json`.

## 3. Ràng buộc Bất biến Toàn đợt
- `<= 800` dòng diff/unit; mọi public header C++ mới/sửa `< 100` dòng; mọi `.cpp` C++ mới/sửa `<= 500` dòng.
- Giữ `STRUCT-DEBT-02` ở trạng thái `OPEN (PENDING_LINUX_HW)`; `0` xóa file, `9/9` file niêm phong nguyên vẹn, `46/46` file tham chiếu `E:/DEV_CONTEXT_PROJECTs/Robot_controller` khóa SHA-256 chỉ đọc 100%.
- TDD Red → Green bắt buộc cho mọi code mới; Dual independent review (`brand-spec-reviewer` & `brand-code-reviewer`) giải quyết dứt điểm mọi `BLOCKER`/`MAJOR` và re-verify trước commit.

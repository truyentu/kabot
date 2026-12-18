# robotcore-controller
Trạng thái: B11-CONSOLIDATION-DEBT-V4 — Non-RT `ipc/1.0` Commissioning, Welding, Scan-to-Weld, Data Plane (D1/D3/D7/D8/D10 `< 1 ms` sync) & Model Rollout trên SDK `0.2.2` (`PENDING_LINUX_HW`)
Last updated: 2026-11-24

Non-RT orchestration tiêu thụ duy nhất installed packages `robotcore::robotcore_kernel` (`0.2.2`), `robot_hardware::robot_hardware_sim` (`0.1.0`), và `robotcontracts::robotcontracts` (`0.1.0`, ABI `1`), không `#include` hay `add_subdirectory` mã nguồn lõi. Tách module để tránh RobotController façade giữ toàn bộ domain.

| Location | Responsibility |
|---|---|
| [src/ipc](src/ipc/README.md) | ZeroMQ `REP`/`PUB` `ipc/1.0`, `IpcDispatcher`, `ControllerDaemonHost`, `WeldWorkflowCoordinator`, `ScanToWeldCoordinator`, `FlywheelIpcCoordinator` |
| [src/jobs](src/jobs/README.md) | `MotionSimRunner` (`RtTrajectoryTracker` live override `[0, 1]` + `HOMING`, `MANUAL_T1`/`AUTO`) & `JobManager` (`waypoint-job/0.1`) |
| [src/planning](src/planning/README.md) | `RobotCatalogService`/`ToolCatalogRegistry`, `FrameCalibrationSolver` (TCP 4-pt & Base 3-pt), `CollisionPreflightChecker` (16-substep OBB/capsule) |
| [src/welding](src/welding/README.md) | `WeldProcessController` (7-phase arc state machine, T1 dry-run lock, weave speed guard) |
| [src/dataplane](src/dataplane/README.md) | `SessionEventLogger` (D7/D8/D10 + `critical_safety.jsonl`), `WeldProcessLogger` (D3), `DiskHealthMonitor` (80%/90% guard) & `JointStateLogger` (D1) |
| [src/adapters](src/adapters/README.md) | `MailboxFeedbackPort` (SPSC `Mailbox<RtCommandV1/RtFeedbackV1>` <-> `SimulatedDrive`) & `WeldJobAdapter` (`weld-job/0.1` CypWeld) |
| [tests](tests/README.md) | 17 auto-discovered GTest/CTest suites (`test_d3_clock_sync` .. `test_weld_process_controller`) + standalone `robotcontroller_daemon` |

M-APP điều phối qua ports, ủy quyền toàn bộ IK/quỹ đạo/`RtTrajectoryTracker`/`SafetyShield` cho SDK `0.2.2`; E-stop/fault chỉ đến từ feedback phần cứng/simulator và `ACKNOWLEDGE_SAFETY_FAULT` chỉ giải chốt khi phần cứng thực tế đã an toàn (không bao giờ tự động resume job bị fault). Tham chiếu: [Structure + IP handoff](../repo-docs/structure/README.md), [roadmap](../docs/roadmap/controller-execution-roadmap.md), [process model](../repo-docs/architecture/PROCESS_MODEL.md). Giữ nguyên giới hạn `PENDING_LINUX_HW` (chưa có Linux `PREEMPT_RT` / GCC `gcovr` / chứng nhận phần cứng thật).

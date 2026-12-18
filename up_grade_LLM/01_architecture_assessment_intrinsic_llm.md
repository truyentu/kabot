---
title: "Đánh giá kiến trúc generic_robot_control cho hướng teach robot qua LLM (đối chiếu intrinsic-core)"
date: 2026-12-14
target_repo: "E:\DEV_CONTEXT_PROJECTs\generic_robot_control"
reference: "https://github.com/intrinsic-ai/intrinsic-core"
engine: "gpt-6.3-astra"
effort: "xhigh"
sandbox: "read-only"
codex_thread_id: "01a2746e-8fe7-7ed0-80b2-61a6d6caf6c1"
status: "STATIC_READONLY_ASSESSMENT"
---

# Đánh giá kiến trúc `generic_robot_control` cho hướng teach robot qua LLM

## 1. Kết luận

**Có. Dự án của bạn đã có nền tảng kiến trúc khá tốt để phát triển theo hướng `intrinsic-core`, đặc biệt ở tầng motion execution, structured program, verification và bounded autonomy.**

Thậm chí, sau khi khảo sát mã nguồn thực tế, mình đánh giá controller này đã vượt qua khá nhiều giới hạn của một robot controller truyền thống.

Bạn đã có những thành phần quan trọng để xây dựng một **AI-programmable industrial robot controller**.

| Năng lực | Mức sẵn sàng hiện tại |
|---|---|
| Motion, IK, trajectory, Safety Shield | 🟢 Đã có nền tảng mạnh, chủ yếu được kiểm chứng trong simulation |
| Structured Robot Program / Intermediate Representation | 🟢 Đã có |
| Skill lifecycle, template approval, bounded autonomy | 🟢 Đã có implementation đáng kể |
| World Model, scene graph, collision | 🟡 Có một phần |
| Executive, reactive execution, recovery | 🟡 Có một phần |
| Hardware abstraction và Sim-to-Real | 🟡 Có kiến trúc nền, thiếu kiểm chứng phần cứng |
| Semantic Skill Registry, automatic discovery | 🔴 Chưa đầy đủ |
| Natural Language → Robot Program | 🔴 Chưa có LLM Planner thực sự |
| Teach bằng LLM trên robot thật | 🔴 Chưa sẵn sàng |

**Điểm mạnh bất ngờ nhất** là dự án đã có cả `SkillFlow`, `BurstProgramIr`, `ApprovedSkillTemplateRegistry`, `BoundedAutonomyGateEngine`, kiểm tra 64 góc của pose envelope và cơ chế đóng băng chương trình bằng SHA-256.

**Điểm nghẽn lớn nhất** là tầng ngữ nghĩa nằm giữa LLM và controller. LLM hiện chưa có một World API và Skill API đủ mạnh để hiểu robot có thể làm gì, vật thể nào đang tồn tại, hành động nào hợp lệ và hậu quả của hành động đó.

Mình khuyến nghị **giữ nguyên kiến trúc controller hiện tại và bổ sung một tầng Semantic Programming & Teaching phía trên**.

---

## 2. Kiến trúc thực tế của dự án

Có một phát hiện quan trọng ngay trong tài liệu kiến trúc của bạn.

Trong `docs/roadmap/controller-module-map.md` đã định nghĩa:

| Module | Định hướng đã có trong tài liệu |
|---|---|
| `M-WORLD` | Scene, frame, robot, tool, fixture, sensor snapshots |
| `M-PER` | Camera, pose, seam inference |
| `M-PLAN` | Path planning, collision, constraints |
| `M-EXEC` | Reusable skill lifecycle, capability dispatch |
| `M-ADAPT` | Backend, ROS2, **Intrinsic adapters** |
| `C07` | Perception và World contracts |
| `C08` | Skills, runtime, ROS2 và Intrinsic interfaces |

Đặc biệt, những quyết định kiến trúc sau đã được ghi nhận trong repo.

| ADR | Nội dung |
|---|---|
| `repo-docs/decisions/ADR-008-hybrid-burst-ir-execution.md` | Hợp nhất KRL và SkillFlow về một execution IR |
| `repo-docs/decisions/ADR-009-ndof-mixed-revolute-prismatic-units.md` | Robot 3–11 trục, hỗ trợ revolute và prismatic |
| `repo-docs/decisions/ADR-010-two-tier-bounded-autonomy.md` | Vision + LLM/VLA, Human Gate và 8 Runtime Gates |
| `repo-docs/decisions/ADR-011-hybrid-vla-rnd-bridge-and-flywheel-v3.md` | Hybrid classical controller + learned policy |
| `repo-docs/decisions/ADR-013-single-studio-two-hmi-product-line.md` | Một PC Studio, một Controller, một HMI tại máy |

Như vậy, **hướng phát triển AI-native đã được tính đến trong kiến trúc từ trước**. Một phần đáng kể của nó cũng đã được implement.

### Sơ đồ kiến trúc hiện tại theo mã nguồn

```text
                    PC Welding Studio
                   (dự án ngoài workspace)
                             │
                       weld-job/0.1
                             │
       KUKA HMI ─────────────┼──────────── COBOT HMI
       WPF                   │             Avalonia
                             │
                   RobotHmi.Protocol SDK
                  ZeroMQ REQ/REP + PUB/SUB
                             │
 ┌───────────────────────────▼──────────────────────────┐
 │                  repo-controller-app                 │
 │                                                      │
 │ IpcDispatcher + ControlAuthorityManager              │
 │ CellSharedContext + IIpcCommandModule                │
 │                                                      │
 │ KRL Compiler ─────┐                                  │
 │ SkillFlow Compiler├───► BurstProgramIr               │
 │                   │          │                       │
 │ Typed Skills      │    HybridBurstOrchestrator       │
 │ WeldJobAdapter    │          │                       │
 │                   │    BurstPreflightPipeline        │
 │ ApprovedSkillTemplateRegistry │                      │
 │ BoundedAutonomyGateEngine ────┘                      │
 │                                                      │
 │ Planning / Collision / Calibration / Data Plane      │
 └───────────────┬─────────────────────────┬────────────┘
                 │                         │
                 │                 ZeroMQ perception IPC
                 │                         │
                 │              ┌──────────▼────────────┐
                 │              │ repo-perception-ai    │
                 │              │ WorldSnapshot         │
                 │              │ 6D Pose / CAD / Laser │
                 │              │ ModelRegistry         │
                 │              │ Shadow / VLA R&D      │
                 │              └───────────────────────┘
                 ▼
 ┌──────────────────────────────────────────────────────┐
 │                  repo-core-kernel                    │
 │ FK / IK / Jacobian / Trajectory / RT Tracking        │
 │ RtCycle → SafetyShield → PreparedCycle               │
 └──────────────────────────┬───────────────────────────┘
                            │
                   Fixed-layout C ABI
                            │
 ┌──────────────────────────▼───────────────────────────┐
 │                    repo-hardware                     │
 │ SimulatedDrive / Mailbox / VlaRingBuffer             │
 │ Physical backend qualification: PENDING_LINUX_HW    │
 └──────────────────────────────────────────────────────┘
```

Sơ đồ thể hiện các quan hệ logic. Một số đường thực thi như `JobManager`, typed skills và Burst hiện vẫn có lifecycle riêng.

---

# 3. Đối chiếu trực tiếp với 6 trụ cột của Intrinsic Core

Trong các bảng dưới đây, mình viết tắt đường dẫn để dễ đọc.

- `CORE` = `repo-core-kernel`
- `APP` = `repo-controller-app`
- `PER` = `repo-perception-ai`
- `HW` = `repo-hardware`
- `CON` = `repo-contracts`

| Trụ cột Intrinsic | Thành phần tương ứng trong dự án | Trạng thái |
|---|---|---|
| **1. ICON** | `CORE/src/rt/RtCycle.cpp` → `RtCycle::Prepare`, `SafetyShield::Verify`, `NdofKinematics`, trajectory planners, `APP/src/exec/BurstStepTrackerN.cpp` | 🟡 Mạnh về thuật toán và execution. Thiếu qualification RT thật và generic one-cycle reaction framework |
| **2. Assets & Services** | `RobotPackage`, `IMotionFeedbackPort`, `MailboxFeedbackPort`, `SimulatedDrive`, `ControllerCapabilities`, `IIpcCommandModule`, ZeroMQ | 🟡 Có abstraction và capability negotiation. Thiếu generic Asset Registry và Sim-to-Real đầy đủ |
| **3. ObjectWorld** | `PER/src/scene_graph/WorldSnapshot.cpp`, `FrameEdge`, `OrientedBoxObstacle`, `ValidatedSceneView`, `CollisionPreflightChecker` | 🟡 Có geometric world và frame graph. Thiếu semantic world và ba world độc lập |
| **4. Typed Skills** | `TypedSkillLifecycleRunner`, `TypedSkillRequest`, `SkillFlowFrontendCompiler`, `ApprovedSkillTemplateRegistry` | 🟡 Đã có typed skills thực tế. Thiếu discoverable skill definitions và generic footprint/preview |
| **5. Executive / BT** | `HybridBurstOrchestrator`, `JobManager`, `BurstProgramIr`, ISR, branch, bounded loops, recovery | 🟡 Có execution engine đáng kể. Thiếu BT runtime tổng quát, Blackboard và operation lifecycle thống nhất |
| **6. SBL / LLM Teaching** | `RobotHmi.Protocol`, `BoundedAutonomyContractsAndClient`, perception daemon, model registry, VLA adapters | 🟡 Có nền programmatic API và AI. 🔴 Chưa có semantic LLM planner/tool-calling hoàn chỉnh |

Dưới đây là phân tích chi tiết từng tầng.

---

# 4. Phân tích mã nguồn từng trụ cột

## 4.1. Real-time Control / Motion Engine — tương đương ICON

### 🟢 [ĐÃ CÓ TRONG CODE]

Đây là một trong những phần mạnh nhất của dự án.

| File thực tế | Symbol và chức năng |
|---|---|
| `CORE/src/config/RobotPackageLoader.cpp` | `LoadRobotPackage()` |
| `CORE/include/robotcore/kinematics/NdofKinematics.hpp` | `ComputeNdofArmFk`, `SolveNdofArmIk`, `SolveNdofWorkcellQp11`, `ComputeNdofHomogeneousTaskSigmaMin` |
| `CORE/src/kinematics/AnalyticalPieperIK.cpp` | Analytical IK |
| `CORE/src/kinematics/NumericalIk6.cpp` | Numerical IK |
| `CORE/src/trajectory/JointSplinePlannerN.cpp` | Joint spline |
| `CORE/src/trajectory/VelocityLookAhead.cpp` | Velocity look-ahead |
| `APP/src/exec/BurstTrajectoryBuildersInternal.cpp` | `AppendLinLookahead`, `PlanJointSplineN`, `OptimizeVelocityLookAhead` |
| `CORE/src/rt/RtCycle.cpp` | `RtCycle::Prepare()` |
| `CORE/src/safety/SafetyShield.cpp` | `SafetyShield::Verify()` |
| `CORE/src/rt/RtSeamCorrection.cpp` | `RtSeamCorrector::StepSuperposition()` |
| `CORE/src/rt/FdccAdmittance.cpp` | Force/admittance control |
| `CORE/src/kinematics/NdofCbfQp11.cpp` | CBF/QP implementation |

Có thể thấy controller đã có hầu hết các khối toán học cần thiết để tiếp nhận chương trình do một tầng AI cấp cao tạo ra.

Đường thực thi đáng chú ý:

```text
BurstProgramIr
      ↓
GenerateBurstSamples()
      ↓
RunBurstPreflightPipeline()
      ↓
BurstStepTrackerN::Step()
      ↓
MotionSimRunner::StepCycle()
      ↓
RtCycle::Prepare()
      ↓
SafetyShield::Verify()
      ↓
ApplyPreparedCommand()
```

Có thể kiểm tra trực tiếp tại:

- `APP/src/jobs/MotionSimRunner.cpp:362–449`
- `CORE/src/rt/RtCycle.cpp:93–188`
- `CORE/src/safety/SafetyShield.cpp:179–303`

`RtCycle::Prepare()` thực hiện kiểm tra ABI, feedback freshness, sequence, E-stop, servo fault, seam superposition và gọi Shield.

### 🟡 [CÓ MỘT PHẦN / PARTIAL]

Dự án đã có những thành phần gần với reactive control:

- `HybridBurstOrchestrator::CheckAndFireEdgeInterrupt()`
- `LiveSeamTrackerSupervisor`
- `RtSeamCorrector`
- `VlaServoStreamEngine::Step1ms()`
- `FdccAdmittance`
- Rollback hooks của `RtCycle`

Tuy nhiên, chưa thấy framework tổng quát cho phép khai báo và chuyển đổi action/controller dựa trên sensor condition trong đúng một chu kỳ RT như ICON.

Cần phân biệt interrupt ở tầng orchestration với phản ứng đã được bảo đảm deadline trong hard RT.

### 🔴 [CHƯA CÓ / GAP]

- Generic RT Action/Reaction framework.
- Đảm bảo timing cho việc chuyển controller dựa trên sensor feedback.
- Hardware backend đã qualification đầy đủ.
- Bằng chứng Linux PREEMPT_RT trên cấu hình triển khai thật.

`CORE/src/rt/RtPlatformQualification.cpp` đã có `EvaluateRtQualificationGate()`, nhưng `CURRENT_STATE.md:402–406` vẫn ghi rõ `PENDING_LINUX_HW`.

**Đánh giá:** giữ nguyên motion kernel làm nền tảng. LLM không cần tham gia giải IK, interpolation, trajectory tracking hay servo control.

---

## 4.2. Hardware / Assets / Services / Sim-to-Real

### 🟢 [ĐÃ CÓ TRONG CODE]

#### Contract RT đã được tách riêng

`repo-contracts/include/robotcontracts/abi_rt_v1.h`

Có các kiểu:

```cpp
RtHeaderV1
RtCommandV1
RtFeedbackV1
RtSafetyStateV1
```

Ngoài ra, dự án còn có:

`repo-contracts/include/robotcontracts/abi_vla_v1.h`

```cpp
VlaActionWaypointV1
VlaChunkHeaderV1
VlaChunkPacketV1
FtWrenchFeedbackV1
```

Đây là ranh giới tốt để giữ cho AI, JSON, network và logic phức tạp nằm ngoài RT.

#### Hardware abstraction và simulator

| File | Chức năng |
|---|---|
| `APP/include/robotcontroller/jobs/MotionSimRunner.hpp` | Abstraction `IMotionFeedbackPort` |
| `APP/src/adapters/MailboxFeedbackPort.cpp` | Feedback và command adapter |
| `HW/src/SimulatedDrive.cpp` | `SimulatedDrive::Step()` |
| `HW/src/ContactWallBench.cpp` | Contact simulation |
| `HW/src/VlaRingBuffer.cpp` | VLA communication |
| `APP/src/ipc/ControllerCapabilities.cpp` | `BuildControllerCapabilitiesJson()` |

Đặc biệt, controller đã có khả năng công bố backend và capability:

- `SIMULATED`
- `ETHERCAT_CIA402`
- `SMC606_STREAM`
- `CYCLIC_SETPOINT`
- `SEGMENT_STREAM`
- `hybrid_burst_ir`
- `bounded_autonomy`
- `laser_seam_tracking`
- `hardware_validated`

Đây là nền tảng phù hợp để mở rộng thành Asset/Capability Registry.

#### IPC và service

Mã nguồn thực tế đang dùng:

- `APP/src/ipc/ZmqIpcServer.cpp` — ZeroMQ REP/PUB.
- `APP/src/ipc/IpcDispatcher.cpp` — command dispatch.
- `APP/src/ipc/CellSharedContext.cpp` — `IIpcCommandModule`.
- `APP/src/ipc/ScanToWeldCoordinator.cpp` — ZeroMQ REQ tới perception.
- `PER/src/policy/PerceptionDaemonHost.cpp` — perception service.

Các phiên bản contract đã thấy gồm `ipc/1.0`, `ipc/1.1`, `ipc/1.2` và `perception-ipc/0.1`.

### 🟡 [CÓ MỘT PHẦN / PARTIAL]

Dự án có kiến trúc phân tách simulator với motion logic. Ngoài ra còn có một số môi trường simulation khá đáng chú ý:

```text
repo-perception-ai/sim/
├── grc_urdf_generator.py
├── maniskill3_grc_pickplace.py
├── maniskill3_grc_contact_tasks.py
├── vla_lan_bridge.py
└── vla_rtc_controller.py
```

`PickPlaceWorkpieceGrcEnv` đã được thiết kế với hai backend `kinematic-cpu` và `maniskill3`.

Đây là tài sản R&D có thể tái sử dụng cho preview và manipulation sau này. Chưa có đủ bằng chứng rằng chúng đang dùng chung một execution contract hoàn chỉnh với controller sản phẩm.

### 🔴 [CHƯA CÓ / GAP]

Chưa thấy một Asset Registry thống nhất cho:

- Robot arm.
- Gripper.
- Camera.
- Positioner.
- Welding power source.
- Fixture.
- Simulator.
- Perception service.

Cũng chưa thấy `.proto`, `.idl`, `.fbs` hoặc gRPC service implementation trong mã sản phẩm của các repo đã khảo sát.

Phần lớn C++ service contract Non-RT vẫn nằm phân tán trong `repo-controller-app`, `repo-perception-ai` và C# SDK.

Quan trọng hơn, `APP/src/ipc/ControllerCapabilities.cpp:12–13` hiện khai báo:

```cpp
constexpr bool kPendingLinuxHwValidated = false;
constexpr bool kLiveArcExecutionAuthorized = false;
```

`ControllerDaemonHost` đang sử dụng `MailboxFeedbackPort` và `SimulatedWeldProcessPort`.

Vì vậy, giá trị enum `ETHERCAT_CIA402` hay `SMC606_STREAM` chưa đủ để kết luận rằng đã có driver sản phẩm và Sim-to-Real parity.

---

## 4.3. World Model / ObjectWorld / Frames / Collision

### 🟢 [ĐÃ CÓ TRONG CODE]

Đây là một phát hiện rất tích cực.

Dự án đã có **WorldSnapshot thực sự**.

File:

`repo-perception-ai/include/robotperception/scene_graph/WorldSnapshot.hpp`

```cpp
class WorldSnapshot {
    // ...
    BuildValidated(...)
    CheckFreshness(...)
    ResolveTransformFromBase(...)
    ResolveObstacleInBase(...)
    ToJsonString(...)
    FromJsonString(...)
};
```

Implementation:

`repo-perception-ai/src/scene_graph/WorldSnapshot.cpp`

World hiện hỗ trợ:

- Frame graph.
- SE(3) validation.
- Parent/child transforms.
- Scene revision.
- Timestamp.
- Producer.
- Oriented Bounding Box.
- Freshness checking.
- Resolve obstacle về hệ tọa độ base.

Header hiện giới hạn `32` frames và `64` obstacles.

Schema được định nghĩa trong:

`repo-perception-ai/include/robotperception/contracts/PerceptionContracts.hpp`

```cpp
kWorldSnapshotSchema = "world-snapshot/0.1"
kSeamProposalSchema  = "seam-proposal/0.1"
kPerceptionIpcSchema = "perception-ipc/0.1"
kModelRegistrySchema = "model-registry/0.1"
```

Perception daemon thực sự có:

```text
GET_WORLD_SNAPSHOT
SET_WORLD_SNAPSHOT
```

Xem `PER/src/policy/PerceptionDaemonHost.cpp:184–201`.

### Collision checking đã có implementation

| File | Symbol |
|---|---|
| `APP/src/planning/CollisionSceneAndConfigParser.cpp` | `ParseWorldSnapshotForPlanning()` |
| `APP/src/planning/CollisionPreflightChecker.cpp` | `CheckPoseCollisionFree11()` |
| `APP/include/robotcontroller/planning/CollisionPreflightChecker.hpp` | `ValidatedSceneView`, `CollisionReport`, `CollisionCheckConfig` |
| `CORE/src/safety/WorkspaceZoneMonitor.cpp` | Workspace zone monitoring |

Đã hỗ trợ kiểm tra capsule của robot với:

- OBB của vật cản.
- Floor.
- Self-collision.
- Tool/torch.
- Scene freshness.
- Workspace zone.

### 🟡 [CÓ MỘT PHẦN / PARTIAL]

World hiện tại thiên về **geometric world**.

Nó có thể trả lời những thông tin như:

> Frame của workpiece nằm ở đâu so với base?  
> Obstacle nằm ở đâu?  
> Pose robot có va chạm với obstacle không?

Tuy nhiên, một LLM cần thêm khả năng trả lời:

> Chi tiết nào là phôi A?  
> Phôi A đang nằm trên bàn nào?  
> A đã được kẹp chưa?  
> Robot đang giữ vật gì?  
> Đồ gá B còn trống không?  
> Mối hàn nào đã hoàn thành và mối nào chưa kiểm tra?

Đây là phần Semantic World.

### 🔴 [CHƯA CÓ / GAP]

| Intrinsic World | Hiện trạng dự án |
|---|---|
| Init / Static Scene World | Có robot config, tool, frame, CAD và zone rời rạc |
| Belief World | Có runtime snapshot và perception proposals |
| Simulation World | Có simulator và R&D environment độc lập |
| Semantic relations | Chưa thấy model thống nhất |
| Object attachment / detachment | Chưa thấy lifecycle tổng quát |
| Transactional world updates | Chưa thấy |
| Independent world fork để preview | Chưa thấy |
| Physics preview đồng bộ với executive | Chưa đầy đủ |

### ⚠️ Một khoảng trống quan trọng trong collision preflight

Trong `APP/src/exec/BurstPreflightPipeline.cpp:86–99`:

```cpp
if (ctx.optional_scene != nullptr) {
    // Collision checking
}
```

Và phía `APP/src/ipc/CellSharedContext.cpp:129`, scene chỉ được cung cấp khi có snapshot hợp lệ từ scan.

Điều này có nghĩa là **một chương trình có thể đi qua pipeline mà chưa thực hiện kiểm tra collision với toàn bộ workcell nếu scene không được cung cấp**.

Đặc biệt hơn, tại `Wave8CellOpsCoordinator.cpp:365–399`, nhánh `MACHINE_TEND_PICK_PLACE` hiện không tự gắn scene vào `PreflightSkill()` như nhánh rework có thể làm.

Vì vậy, khi phát triển teach qua LLM, cần thêm yêu cầu bắt buộc scene đầy đủ, đúng revision và còn hiệu lực cho mọi skill cần kiểm tra vật cản.

`SafetyShield` vẫn cần thiết, nhưng không thay thế được collision checking với đồ gá, chi tiết và môi trường động.

---

## 4.4. Typed Skills — phần gần Intrinsic nhất

### 🟢 [ĐÃ CÓ TRONG CODE]

Thực tế dự án của bạn đã có **ba lớp abstraction liên quan tới Skill**.

### Lớp 1 — Typed Skill

File:

`APP/include/robotcontroller/planning/JointSplineSkillAndReworkPlanner.hpp`

Đã có:

```cpp
enum class TypedSkillKind {
    MACHINE_TEND_PICK_PLACE,
    POSTWELD_LASER_INSPECT_SWEEP,
    APPROVED_CAP_REWORK_PASS
};
```

Và:

```cpp
class TypedSkillLifecycleRunner {
    PreflightSkill(...)
    StartSkill()
    TriggerPausePathBrake(...)
    ResumeFromPause()
    MarkCompleted()
    CancelSkill()
    LatchFault(...)
    RecoverFault(...)
};
```

Lifecycle thực tế:

```text
IDLE
  → PREFLIGHTED
  → RUNNING
  → PAUSED_PATH_BRAKE
  → COMPLETED / CANCELLED
  → FAULT_RECOVERY
```

IPC cũng đã tồn tại:

```text
EXECUTE_TYPED_SKILL
```

Xem:

- `APP/src/ipc/Wave8CellOpsCoordinator.cpp:365–424`
- `APP/tests/test_jspline_skill_rework_planner.cpp`
- `APP/tests/test_wave8_ops_ipc.cpp`

Có cả `digital_out_mask64` và `AuditSharedOutputConflicts()` để phát hiện xung đột với submit rules.

Đây là tiền đề tốt cho `get_footprint()`.

**Giới hạn hiện tại:** `MACHINE_TEND_PICK_PLACE` nhận `q_knots_rad` và tạo joint spline. Nó chưa phải một semantic skill có thể nhận `object_id = A`, `destination_id = B`, sau đó tự thực hiện grasp planning và kiểm chứng trạng thái gripper.

### Lớp 2 — SkillFlow và Robot Program IR

File quan trọng nhất cho LLM teaching:

`APP/src/exec/SkillFlowFrontendCompiler.cpp`

```cpp
CompileSkillFlowToBurstIr(...)
```

Compiler nhận JSON:

```text
skill-flow/1.0
```

Và biên dịch thành:

```text
burst-ir/1.0
```

Định nghĩa IR nằm tại:

`APP/include/robotcontroller/exec/BurstProgramIr.hpp`

```cpp
enum class IrBlockKind {
    MOTION_BURST,
    FLOW_BRANCH,
    IO_SYNC_BARRIER,
    WELD_BARRIER,
    PERCEPTION_CALL,
    INTERRUPT_CONTROL
};
```

Các primitive và control-flow đã có:

| Nhóm | Khả năng |
|---|---|
| Motion | PTP, LIN, CIRC, PTP_SPLINE, SLIN |
| Relative motion | PTP_REL, LIN_REL |
| Flow | IF, WHILE có giới hạn, SWITCH |
| I/O | WAIT_SEC, WAIT_FOR_IN, SET_OUT |
| Welding | ARC_START, ARC_END, ARC_SWITCH, weave |
| Perception | LOCATE_6D, ANALYZE_GROOVE, INSPECT_BEAD |
| Interrupt | DECL, ON, OFF, BRAKE, RESUME |
| Traceability | `SourceSpanPod`, `node_id`, `line_no` |

Ngoài ra còn có `CompileKrlToBurstIr()`.

Đây là một quyết định kiến trúc rất phù hợp cho mục tiêu của bạn.

```text
Traditional programming       AI-assisted programming
          │                              │
         KRL                         SkillFlow
          │                              │
          └──────────────┬───────────────┘
                         ▼
                   BurstProgramIr
                         │
                Same motion execution
                         │
                   Safety Shield
```

Bạn có thể bổ sung frontend AI mà vẫn giữ nguyên backend execution cho chương trình truyền thống.

### Lớp 3 — Approved Skill Template

File:

`APP/include/robotcontroller/planning/ApprovedSkillTemplateRegistry.hpp`

Đã có:

```cpp
enum class SkillTemplateStatus {
    DRAFT_PROPOSAL,
    VERIFIED_OFFLINE,
    APPROVED_FROZEN,
    INVALIDATED_DRIFT
};
```

Các API:

```cpp
RegisterDraft(...)
VerifyTemplateEnvelopeOffline(...)
VerifyAndFreezeTemplate(...)
VerifyRuntimeContext(...)
ListTemplates(...)
ComputeSkillTemplateSha256(...)
```

Template có khả năng ràng buộc:

- Canonical SkillFlow SHA-256.
- Robot model.
- TCP ID và revision.
- Workpiece frame ID và revision.
- Sensor calibration.
- Workspace zone revision.
- Payload revision.
- Approved perception model hashes.
- Allowed pose envelope.
- Autonomous limits.

`ApprovedSkillTemplateRegistry.cpp:281–294` thực hiện kiểm tra nominal pose và `2⁶ = 64` góc của envelope 6D.

**Đây chính là một trong những cơ chế quan trọng nhất cần có khi cho LLM sinh chương trình robot.**

### 🟡 So sánh với Intrinsic Skill Interface

| Intrinsic | Dự án hiện tại |
|---|---|
| Typed parameters | `TypedSkillRequest`, `SkillFlow JSON`, C++ structs |
| `get_footprint()` | Có I/O conflict và resource checks một phần |
| `preview()` | `PreflightSkill`, `VerifyTemplateEnvelopeOffline`, `RunBurstPreflightPipeline` |
| `execute()` | `StartSkill`, `StartProgram`, `ExecuteApprovedCycle` |
| Skill lifecycle | `TypedSkillLifecycleRunner` |
| Skill Registry | `ApprovedSkillTemplateRegistry` lưu template |
| Skill discovery | Chưa có generic discovery cho skill definitions |
| Typed result | Có từng loại report, chưa thống nhất |
| World effects | Chưa có generic predicted/applied world updates |

### 🔴 [CHƯA CÓ / GAP]

Cần phân biệt rõ:

- `ApprovedSkillTemplateRegistry` quản lý **chương trình đã được duyệt**.
- `SkillRegistry` kiểu Intrinsic quản lý **định nghĩa những năng lực robot có thể thực hiện**.

Ví dụ LLM cần discover được:

```text
LocateWorkpiece
PickObject
PlaceObject
InspectWeld
FollowSeam
MoveToSafePose
ValidateFixture
```

Cùng với input schema, output schema, resource requirements, preconditions và effects của từng skill.

Hiện chưa thấy registry tổng quát này.

---

## 4.5. Executive / Behavior Tree / Recovery

### 🟢 [ĐÃ CÓ TRONG CODE]

Dự án đã có một execution engine đáng kể.

`APP/include/robotcontroller/exec/HybridBurstOrchestrator.hpp`

Các API thực tế:

```cpp
LoadAndSelectProgram(...)
ConfirmBco()
BlockSelectLine(...)
SetStepMode(...)
SetDryRun(...)
SetPerceptionCallback(...)
StartProgram()
IpcPauseJob()
RunUntilBlockedOrDone(...)
```

Implementation:

`APP/src/exec/HybridBurstOrchestrator.cpp`

Đã có:

- Program counter.
- Caller stack.
- Interrupt table.
- Digital input/output.
- Bounded loops.
- WAIT I/O và timeout.
- BCO.
- Backward stepping.
- Pause/resume.
- Weld interruption.
- Seam overlap restart.
- Fault state.
- Source span mapping.

Ngoài ra, `APP/include/robotcontroller/jobs/JobManager.hpp` đã có lifecycle:

```text
EMPTY
 → PREFLIGHT_OK
 → RUNNING
 → PAUSING
 → PAUSED
 → STOPPING
 → COMPLETED / ABORTED / FAULTED
```

Và hai thao tác tách biệt:

```cpp
LoadAndPreflightJob(...)
StartJob(...)
```

Đây là nền tảng tương đối gần tư tưởng `CreateOperation → StartOperation`.

### Whole-Burst Preflight đã có sáu tầng

`APP/include/robotcontroller/exec/BurstPreflightPipeline.hpp:15–18`

| Stage | Kiểm tra |
|---|---|
| P1 | IK và weave |
| P2 | Velocity và T1 limits |
| P3 | Submit I/O conflict |
| P4 | Collision |
| P5 | Workspace zones |
| P6 | Safety Shield dry-run |

Có thể tái sử dụng pipeline này làm verification backend cho chương trình được LLM đề xuất, sau khi bổ sung các điều kiện bắt buộc về scene và coverage của đường thực thi.

### 🔴 [CHƯA CÓ / GAP]

Chưa thấy implementation tương đương đầy đủ với:

- Behavior Tree runtime tổng quát.
- Sequence, Parallel, Fallback dưới dạng reusable composite nodes.
- Typed Blackboard.
- CEL hoặc expression engine có type checking đầy đủ.
- Resource scheduling giữa nhiều skill.
- Operation ID và immutable preview artifact.
- Generic cancellation và compensation cho từng skill.
- Simulation world effects.

Một chi tiết cần lưu ý là `HybridBurstOrchestrator::LoadAndSelectProgram()` chủ yếu nạp IR và chuyển trạng thái BCO/READY. Whole-burst preflight còn được thực hiện khi chuẩn bị chạy từng burst.

Vì thế, `READY` chưa thể được dùng làm bằng chứng toàn bộ chương trình đã được preview thành công.

### ⚠️ `PERCEPTION_CALL` hiện chưa hoàn thiện

Đây là một trong những phát hiện quan trọng nhất khi đọc source.

Trong `APP/src/ipc/CellSharedContext.cpp:30`, callback được đăng ký cho orchestrator hiện thực hiện:

```cpp
CallPerceptionIpc("GET_MODEL_REGISTRY", ...)
```

Callback chưa dispatch theo nội dung của `PerceptionCallIr`.

Trong khi compiler đã nhận:

```cpp
LOCATE_6D
ANALYZE_GROOVE
INSPECT_BEAD
```

Nghĩa là syntax của perception instruction đã có, nhưng đường thực thi generic perception node trong Burst hiện mới kiểm tra khả năng phản hồi của registry.

Luồng autonomy riêng có gọi định vị và kiểm tra mối hàn thực sự qua perception IPC. Hai đường này cần được chuẩn hóa để phục vụ semantic skill execution.

---

## 4.6. Perception AI và LLM Teaching

### 🟢 [ĐÃ CÓ TRONG CODE]

`repo-perception-ai` đã có khá nhiều tài sản có giá trị.

| File | Năng lực |
|---|---|
| `src/pose_est/WorkpiecePoseEstimator6D.cpp` | 6D workpiece localization |
| `src/pose_est/CadMeshSeamExtractor.cpp` | CAD seam extraction |
| `src/pose_est/PlanarFilletSeamExtractor.cpp` | Fillet seam extraction |
| `src/pose_est/CurvedGrooveMultiPassExtractor.cpp` | Curved groove và multipass |
| `src/pose_est/PostWeldBeadInspector.cpp` | Weld bead inspection |
| `src/laser/LaserSeamTracker.cpp` | Laser seam tracking |
| `src/policy/ModelRegistry.cpp` | Model management |
| `src/policy/ShadowCanaryRunner.cpp` | Shadow inference |
| `training/dp3_grc_adapter.py` | DP3 training/inference adapter |
| `training/smolvla_force_adapter.py` | SmolVLA và force branch |
| `flywheel/lerobot_converter.py` | LeRobotDataset v3.0 conversion |

Điều này cho phép bạn phát triển song song hai hướng AI.

| AI cấp cao | AI cấp thấp |
|---|---|
| LLM/VLM Planner | VLA / DP3 / SmolVLA |
| Hiểu yêu cầu operator | Xử lý learned manipulation |
| Chọn skill | Đề xuất local action |
| Sinh chương trình | Thực hiện leaf skill có giới hạn |
| Hoạt động ở design-time và Non-RT | Có bridge riêng xuống motion pipeline |
| Human approval | Watchdog, envelope, Shield |

Định hướng này hoàn toàn phù hợp với ADR-011 của dự án.

### 🟢 Bounded Autonomy đã được implement

`APP/src/exec/BoundedAutonomyGateEngine.cpp`

Symbol chính:

```cpp
BoundedAutonomyGateEngine::ExecuteApprovedCycle(...)
```

Có tám nhóm kiểm tra:

| Gate | Chức năng |
|---|---|
| G1 | Template integrity, calibration revision, payload, model hash |
| G2 | Pose SE(3) và allowed envelope |
| G3 | Perception quality, latency, confidence, freshness |
| G4 | Bounded trim và offset |
| G5 | Live trajectory preflight sau khi áp dụng pose thực tế |
| G6 | Bead QA, giới hạn rework và reject latch |
| G7 | Execution budget, loop và I/O timeout |
| G8 | Safety Shield veto |

Các RPC thực tế nằm trong:

`APP/src/ipc/AutonomyTemplateIpcModule.cpp:177–178`

```text
REGISTER_SKILL_TEMPLATE
VERIFY_SKILL_TEMPLATE_ENVELOPE
FREEZE_SKILL_TEMPLATE
GET_SKILL_TEMPLATE_STATE
RUN_APPROVED_SKILL_AUTONOMOUS
ACK_AUTONOMY_BEAD_REJECT
```

Đây là nền tảng rất có giá trị để nối một LLM planner vào hệ thống.

### 🟡 [CÓ MỘT PHẦN / PARTIAL] AI Skill Composer

Dự án thậm chí đã có file:

`repo-hmi-studio/src/RobotHmi.Studio.App/Autonomy/AiSkillComposerAndGateService.cs`

Các method:

```csharp
ComposeWeldSkillFlowDraft(...)
UpdateDraftSkillFlow(...)
Render3DEnvelopePreview(...)
RegisterDraft(...)
VerifyEnvelope64Corners(...)
FreezeWithTwoStepExpertGateAsync(...)
```

Tuy nhiên, đọc trực tiếp `ComposeWeldSkillFlowDraft()` tại dòng 59–92 cho thấy nó nhận CAD seam waypoints và sinh JSON bằng logic deterministic.

Chưa có lời gọi tới LLM.

**Một điểm cần đặc biệt lưu ý:** `repo-hmi-studio/README.md` và ADR-013 đã đánh dấu repo này là:

```text
DEPRECATED / ARCHIVED
NOT IN ACTIVE PRODUCT LINE
```

Do đó, không nên tiếp tục phát triển AI teaching trên application đã archive này.

Sản phẩm chính thức hiện hướng tới `RobotController.Studio.exe` thuộc dự án `E:\DEV_CONTEXT_PROJECTs\Robot_controller`, nằm ngoài workspace được khảo sát. Mình chưa kiểm chứng source của ứng dụng ngoài đó.

### 🔴 [CHƯA CÓ / GAP]

Trong mã sản phẩm của các repo thuộc workspace hiện tại, mình chưa tìm thấy implementation hoàn chỉnh của:

- LLM inference client cho robot programming.
- MCP server dành cho robot teaching.
- Semantic tool-calling.
- Natural language intent parsing.
- Skill schema discovery.
- LLM-generated Behavior Tree.
- Structured program repair loop.
- Auto-generated programming SDK tương đương SBL.

**Đây là tầng nên đầu tư tiếp theo.**

---

# 5. Kiến trúc đích để support teach qua LLM

## [ĐỀ XUẤT KIẾN TRÚC]

Mình sẽ bổ sung ba nhóm năng lực chính lên nền tảng hiện tại.

1. **Semantic World Service** — robot biết môi trường có những gì.
2. **Skill Registry + Executive** — robot biết mình có thể làm gì.
3. **LLM Teaching Service** — chuyển ý định operator thành chương trình có thể kiểm chứng.

```text
┌─────────────────────────────────────────────────────────────┐
│                  OPERATOR / ENGINEER                        │
│        Natural Language / Voice / CAD / 3D Selection        │
└─────────────────────────────┬───────────────────────────────┘
                              ▼
┌─────────────────────────────────────────────────────────────┐
│                 LLM TEACHING SERVICE                  [NEW] │
│  Intent Parser / Tool Calling / MCP / Structured Output      │
│  Program Synthesis / Explanation / Repair                    │
│                                                             │
│  Authority: READ + PROPOSE + PREVIEW ONLY                    │
└───────────┬─────────────────┬──────────────────┬────────────┘
            │                 │                  │
            ▼                 ▼                  ▼
    ┌───────────────┐ ┌────────────────┐ ┌──────────────────┐
    │ Semantic World│ │ Skill Registry │ │ Asset Registry   │
    │               │ │                │ │                  │
    │ Init World    │ │ Schema         │ │ Robot / Gripper  │
    │ Belief World  │ │ Preconditions  │ │ Camera / Sensor  │
    │ Sim World     │ │ Footprint      │ │ Tools / Fixture  │
    │ Relationships │ │ Effects        │ │ Simulator        │
    └───────────────┘ └────────────────┘ └──────────────────┘
                              │
                              ▼
                  Semantic Skill Graph                 [NEW]
                              │
                  Deterministic Compiler
                              │
                  SkillFlow / BurstProgramIr           [EXISTING]
                              │
                              ▼
┌─────────────────────────────────────────────────────────────┐
│                     VERIFICATION                            │
│  Resource Conflict → IK → Trajectory → Collision → Zones     │
│  Singularity → Shield Dry-run → Simulation → Visual Diff     │
└─────────────────────────────┬───────────────────────────────┘
                              ▼
                 HUMAN APPROVAL / FREEZE
                  Hash + Revision + Audit
                              │
                              ▼
┌─────────────────────────────────────────────────────────────┐
│                     EXECUTIVE                               │
│  BT Runner + SkillRuntime + BoundedAutonomyGateEngine        │
│  HybridBurstOrchestrator + JobManager                        │
└─────────────────────────────┬───────────────────────────────┘
                              ▼
                  Deterministic RT Boundary
                              │
                 RtCycle → SafetyShield
                              │
                  Simulator / Hardware
```

LLM chỉ được tiếp xúc với các API đọc dữ liệu, đề xuất chương trình và yêu cầu preview.

Mọi quyết định tạo motion, kiểm chứng và cấp quyền thực thi vẫn do phần mềm deterministic cùng người vận hành đảm nhiệm.

---

## 6. Nên đặt từng module mới vào repo nào?

Các đường dẫn dưới đây là **đề xuất mới**, chưa tồn tại trong codebase hiện tại.

| Repo | Module đề xuất | Trách nhiệm |
|---|---|---|
| `repo-contracts` | `schemas/world/` | Semantic world, object, frame, observation |
| `repo-contracts` | `schemas/skills/` | Skill definition, arguments, footprint, result |
| `repo-contracts` | `schemas/executive/` | Skill graph, operation, preview, approval |
| `repo-contracts` | `schemas/assets/` | Asset descriptor, capability, simulation backend |
| `repo-perception-ai` | `src/scene_graph/` mở rộng | Quan sát 3D, object pose, uncertainty, semantic observations |
| `repo-perception-ai` | `teaching/` | LLM planner, tool adapter, MCP, structured output, chạy process riêng |
| `repo-controller-app` | `src/world/` | Authoritative WorldService, world revision và simulation fork |
| `repo-controller-app` | `src/skills/` | SkillRegistry, SkillRuntime, resource arbitration |
| `repo-controller-app` | `src/exec/` mở rộng | Semantic compiler, Executive, BT Runner |
| `repo-controller-app` | `src/ipc/` mở rộng | Versioned World, Skill, Preview, Operation RPC |
| `repo-core-kernel` | Giữ kiến trúc hiện tại | Motion math, deterministic RT, Shield. Chỉ bổ sung reactive primitives khi cần |
| `repo-hardware` | Driver và simulator adapters | Chung capability contract giữa sim và real |
| `repo-hmi` | `RobotHmi.Protocol`, `RobotHmi.Scene3D.Core` | Generated DTO, preview và visual diff |
| `repo-hmi-kuka` | HMI operator review | Xem chương trình, xác nhận, dry-run, execution |
| `repo-hmi-cobot` | Mở rộng SkillFlow editor | Review/edit semantic skills, approval và execution |

PC Studio chính thức có thể tích hợp giao diện hội thoại AI qua Teaching Service sau khi được khảo sát riêng.

Không cần khởi động lại `repo-hmi-studio` đã archive.

### Phần nào có thể tận dụng ngay từ HMI?

**Cobot HMI**

- `repo-hmi-cobot/src/RobotHmi.Cobot.App/PolyScope/SkillFlowEditorEngine.cs`
- `repo-hmi-cobot/src/RobotHmi.Cobot.App/PolyScope/SkillFlowTreeModel.cs`
- `repo-hmi-cobot/src/RobotHmi.Cobot.App/Autonomy/OperatorAutonomyScreenView.cs`

Đã có nền editor, template view và autonomy execution.

**KUKA HMI**

- `repo-hmi-kuka/src/RobotHmi.Kuka.App/Hmi/TechPacks/KukaShellHostAndTechPacks.cs`
- `repo-hmi-kuka/src/RobotHmi.Kuka.App/Hmi/Programs/StudioJobPanelViewModel.cs`
- `repo-hmi-kuka/src/RobotHmi.Kuka.App/Hmi/Bridge/KukaMastershipCoordinator.cs`

Đã có `FreezeTemplateWithTwoStepPromptAsync()`, kiểm tra T1, Expert role, freshness và kiểm tra lại context sau khi người dùng xác nhận.

**Shared SDK**

- `repo-hmi/src/RobotHmi.Protocol/BoundedAutonomyContractsAndClient.cs`

Đã có typed RPC client cho template registration, verification, freeze, autonomous cycle và các report.

---

# 7. Các contract mới cần bổ sung

## 7.1. WorldService

Mình đề xuất tiếp tục giữ `world-snapshot/0.1` làm nền geometric snapshot và bổ sung semantic layer versioned.

Ví dụ dữ liệu **đề xuất mới**:

```json
{
  "schema": "semantic-world/1.0",
  "world_id": "belief_cell_01",
  "revision": 152,
  "objects": [
    {
      "id": "part_A",
      "type": "workpiece",
      "frame_id": "frame_part_A",
      "supported_by": "feed_table",
      "grasp_profile": "profile_A",
      "state": "available"
    },
    {
      "id": "fixture_B",
      "type": "fixture",
      "state": "empty"
    },
    {
      "id": "clamp_C",
      "type": "clamp",
      "collision_role": "keepout"
    }
  ]
}
```

Các API đề xuất:

```text
WorldService.GetSnapshot()
WorldService.QueryObjects()
WorldService.ResolveFrame()
WorldService.GetRelations()
WorldService.GetObservationQuality()
WorldService.ForkSimulationWorld()
WorldService.GetWorldDiff()
```

### Hình thành ba World

```text
Init World
    │
    │  CAD + robot package + fixture + calibration
    ▼
Belief World ◄──────── Camera / Laser / PLC / Feedback
    │
    │  Immutable snapshot + revision
    ▼
Simulation World
    │
    └──── Preview → Predicted world changes
```

Mỗi lần preview cần tạo simulation fork riêng. Thay đổi trên simulation world không được ghi trực tiếp vào Belief World.

Controller giữ quyền quyết định observation nào được chấp nhận cho planning và execution.

---

## 7.2. SkillRegistry và SkillRuntime

Một skill cần có định nghĩa máy đọc được trước khi LLM có thể sử dụng.

Ví dụ **schema đề xuất**:

```json
{
  "skill_id": "handling.pick_object",
  "version": "1.0",
  "inputs": {
    "object": "WorkpieceRef",
    "gripper": "GripperRef",
    "grasp_profile": "ApprovedGraspProfileRef"
  },
  "outputs": {
    "result": "PickResult"
  },
  "requires": [
    "object.localized",
    "gripper.available"
  ],
  "effects": [
    "object.attached_to_gripper"
  ],
  "supports_preview": true
}
```

Interface C++ Non-RT **đề xuất**:

```cpp
class ISkill {
public:
    virtual SkillDescriptor Describe() const = 0;

    virtual SkillFootprint GetFootprint(
        const SkillRequest& request,
        const WorldView& world) const = 0;

    virtual PreviewResult Preview(
        const SkillRequest& request,
        SimulationWorld& world) const = 0;

    virtual SkillResult Execute(
        const ApprovedSkillRequest& request,
        ExecutionContext& context) = 0;

    virtual CancelResult Cancel() = 0;

    virtual ~ISkill() = default;
};
```

Mutable execution state nên nằm trong `ExecutionContext` của từng operation. Skill definition giữ tính tái sử dụng và tránh giữ model hoặc trạng thái robot nặng trong constructor.

### Ánh xạ vào code đã có

| Interface mới | Thành phần hiện tại có thể tái sử dụng |
|---|---|
| `Describe()` | `ControllerCapabilities`, `TypedSkillKind` |
| `GetFootprint()` | `digital_out_mask64`, `AuditSharedOutputConflicts` |
| `Preview()` | `PreflightSkill`, `RunBurstPreflightPipeline`, `VerifyTemplateEnvelopeOffline` |
| `Execute()` | `StartSkill`, `HybridBurstOrchestrator`, `JobManager` |
| `Cancel()` | `CancelSkill`, existing stop/pause lifecycle |
| `Recover()` | `RecoverFault`, existing weld recovery |

Footprint cần mở rộng từ I/O sang robot, gripper, camera, tool, positioner, volume bị chiếm dụng và tài nguyên workcell khác.

---

## 7.3. Semantic Skill Graph

**Mình không khuyến nghị cho LLM trực tiếp sinh `BurstProgramIr`, KRL hoặc motion JSON cấp thấp.**

Nên thêm một tầng semantic IR phía trên `skill-flow/1.0`.

Ví dụ đề xuất:

```json
{
  "schema": "semantic-skill-flow/1.0",
  "status": "DRAFT_PROPOSAL",
  "world_revision": 152,
  "root": {
    "type": "sequence",
    "children": [
      {
        "skill": "vision.locate_workpiece",
        "object": "part_A"
      },
      {
        "skill": "handling.pick_object",
        "object": "part_A",
        "gripper": "gripper_01"
      },
      {
        "skill": "vision.verify_grasp",
        "object": "part_A"
      },
      {
        "skill": "handling.place_object",
        "object": "part_A",
        "destination": "fixture_B"
      }
    ]
  },
  "constraints": {
    "avoid": ["clamp_C"]
  }
}
```

Đây là IR minh họa cho kiến trúc mới. Compiler hiện tại chưa hỗ trợ trực tiếp schema này.

LLM chỉ cung cấp:

- Object reference.
- Skill ID.
- Logical sequence.
- Constraints.
- Intent.

Phần mềm deterministic chịu trách nhiệm resolve tọa độ, chọn grasp profile, tính IK, path, trajectory, collision và sinh IR hiện hữu.

```text
LLM
 ↓
Semantic Skill Graph
 ↓
Schema validation
 ↓
Semantic resolver
 ↓
Deterministic Skill Compiler
 ↓
skill-flow/1.0
 ↓
CompileSkillFlowToBurstIr()
 ↓
burst-ir/1.0
```

Nhờ đó, backend motion hiện tại được bảo toàn.

---

## 7.4. Executive Service

Đề xuất một lifecycle thống nhất:

```text
DRAFT
  ↓
SCHEMA_VALIDATED
  ↓
RESOURCES_CHECKED
  ↓
PREVIEWED
  ↓
WAITING_HUMAN_APPROVAL
  ↓
APPROVED_FROZEN
  ↓
READY
  ↓
RUNNING
  ├── PAUSED
  ├── RECOVERY_REQUIRED
  ├── CANCELLED
  ├── FAULTED
  └── COMPLETED
```

RPC mới nên có:

```text
CreateOperation
ValidateOperation
PreviewOperation
GetOperationDiff
ApproveOperation
StartOperation
PauseOperation
CancelOperation
GetOperationState
```

Áp dụng `CreateOperation → StartOperation` của Intrinsic, trong đó `StartOperation` chỉ được chấp nhận từ authority được cấp quyền tại máy.

Executive điều phối các skill. `HybridBurstOrchestrator` tiếp tục xử lý execution của motion program.

Không cần thay thế orchestrator đang có bằng một Behavior Tree engine khổng lồ.

---

## 7.5. LLM Teaching / MCP Adapter

Có thể xây MCP server nội bộ với các tool giới hạn.

| Tool đề xuất cho LLM | Quyền |
|---|---|
| `list_robot_capabilities` | Read |
| `list_available_skills` | Read |
| `get_skill_schema` | Read |
| `query_world_objects` | Read |
| `resolve_object_frame` | Read |
| `get_approved_recipes` | Read |
| `create_program_draft` | Proposal |
| `validate_program_draft` | Verify |
| `preview_program` | Simulation |
| `get_preview_diagnostics` | Read |
| `explain_program_diff` | Read |

### Những quyền LLM không được có

- Acquire control mastership.
- Start/Resume robot.
- Jog robot.
- Điều khiển raw digital output.
- Kích hoạt hồ quang.
- Freeze/approve template.
- Reset safety fault.
- Thay đổi safety configuration.
- Ghi trực tiếp vào RT mailbox.
- Gửi VLA servo stream.

MCP ở đây chỉ đóng vai trò giao diện agent với software services. Network isolation, authentication và command authorization vẫn phải được controller enforce độc lập.

### Có cần chuyển sang gRPC/Protobuf ngay không?

**Chưa cần.**

Giai đoạn đầu, bạn có thể giữ ZeroMQ và JSON hiện tại, bổ sung JSON Schema versioned và generated DTO cho C++, C# và Python.

Khi phát triển thành nền tảng nhiều service, nhiều robot hoặc nhiều vendor, có thể bổ sung Protobuf/gRPC ở tầng Non-RT.

Không thay đổi `abi_rt_v1.h` chỉ vì muốn tích hợp LLM.

---

# 8. Luồng End-to-End khi operator teach bằng ngôn ngữ tự nhiên

Giả sử operator yêu cầu:

> “Gắp chi tiết A trên bàn cấp phôi, kiểm tra vị trí bằng camera, đặt vào đồ gá B và tránh kẹp C.”

## Bước 1 — LLM hiểu yêu cầu

LLM xác định:

```text
Task          = PickAndPlace
Source        = feed_table
Object        = part_A
Destination   = fixture_B
Constraint    = avoid clamp_C
Verification  = camera
```

Nếu có nhiều chi tiết cùng tên A, hệ thống phải yêu cầu operator chọn đúng object trên giao diện 3D.

## Bước 2 — Semantic World Query

WorldService xác minh:

- A có tồn tại và được định vị hợp lệ không?
- B có ở trạng thái sẵn sàng không?
- C có collision geometry hợp lệ không?
- Camera đã được calibration chưa?
- Gripper có phù hợp với phôi A không?
- Robot package, tool và payload có hợp lệ không?

Chưa đủ thông tin thì dừng tại trạng thái proposal.

## Bước 3 — Discover Skills

SkillRegistry trả về các skill đã được cài đặt và cho phép trong workcell.

LLM chọn skill dựa trên schema được cung cấp.

## Bước 4 — Tổng hợp Behavior Tree

Ví dụ logic đích:

```text
Sequence
│
├── ValidateWorkcell
│
├── Fallback
│   ├── LocateWorkpiece(A)
│   └── RequestOperatorInspection
│
├── VerifyFixtureEmpty(B)
│
├── PickObject(A)
│
├── VerifyGrasp(A)
│
├── PlaceObject(A, B)
│
├── VerifyPlacement(A, B)
│
└── CompleteOperation
```

Các nhánh recovery phải được định nghĩa trước, có số lần retry giới hạn và yêu cầu trạng thái an toàn phù hợp.

## Bước 5 — Footprint và planning

SkillRuntime xác định tài nguyên cần sử dụng:

```text
Robot arm
Gripper
Camera
Fixture B
Workpiece A
Shared workspace
Required I/O
```

Motion planner tính toán quỹ đạo dựa trên robot package, calibrated frames, grasp profile và obstacle geometry.

`clamp_C` được đưa vào collision scene như keepout.

## Bước 6 — Preview và verification

Phần này tận dụng được nhiều code hiện tại nhất:

```text
Skill footprint check
        ↓
IK / Reachability
        ↓
Joint limits / Singularity checking
        ↓
Trajectory generation
        ↓
Self-collision / Fixture collision
        ↓
Workspace zones / Payload derating
        ↓
Safety Shield dry-run
        ↓
Simulated skill effects
        ↓
Verification report
```

Nếu phát hiện collision, planner trả diagnostic có cấu trúc về cho LLM.

LLM có thể đề xuất phương án khác trong phạm vi skill được phép. Mọi phương án mới phải trải qua verification lại.

## Bước 7 — Visual Diff và Human Gate

Operator nhìn thấy trên HMI:

- Phôi A và đồ gá B.
- Kẹp C và vùng cấm.
- Đường di chuyển dự kiến.
- Tool orientation.
- Clearance nhỏ nhất.
- Thay đổi so với chương trình trước.
- Các skill được thêm, xóa hoặc thay đổi.
- Dự kiến trạng thái workcell sau chương trình.
- Kết quả từng verification gate.

Sau khi operator xác nhận hợp lệ, controller đóng băng chương trình và lưu approval record.

## Bước 8 — Executive execution

```text
Approved Operation
       ↓
Revalidate live world + calibration
       ↓
Acquire approved resources
       ↓
Executive / BT Runner
       ↓
HybridBurstOrchestrator
       ↓
BurstStepTrackerN
       ↓
RtCycle + SafetyShield
       ↓
Qualified hardware backend
```

Sau mỗi skill, feedback thực tế cập nhật Belief World.

Nếu vật thể thay đổi vị trí vượt envelope hoặc grasp verification thất bại, Executive chuyển sang recovery đã được duyệt hoặc yêu cầu operator can thiệp.

LLM không trực tiếp quyết định phản ứng RT.

---

# 9. Lộ trình triển khai thực tế

Mình đề xuất chia thành bốn phase độc lập.

| Phase | Mục tiêu | Thành phần chính | Kết quả |
|---|---|---|---|
| **Phase 1** | LLM Teaching MVP trong simulation | Structured output, skill catalog giới hạn, semantic compiler, verification, review | Demo teach bằng ngôn ngữ tự nhiên |
| **Phase 2** | Semantic World + Skill Platform | Object registry, world revisions, footprint, preview, effects | Teach theo object và task |
| **Phase 3** | Executive + reactive skills | BT, Blackboard, resource scheduler, perception binding, recovery | Adaptive task execution trong SIM |
| **Phase 4** | Sim-to-Real và industrial qualification | Real drivers, sensor provenance, Linux RT, independent safety qualification | Tiến tới vận hành thực tế |

## Phase 1 — Nên làm ngay

**Đây là Phase sớm nhất có thể demo teach qua LLM an toàn trong môi trường simulation cô lập.**

Không cần triển khai k3s, cluster gateway, Gazebo hoặc full ObjectWorld.

Mình sẽ chọn use case welding trước vì codebase đã có rất nhiều thành phần hỗ trợ sẵn.

Ví dụ:

> “Từ CAD đã nạp, tạo chương trình hàn hai đường seam S1 và S2. Dùng recipe đã được duyệt, kiểm tra khoảng hở với đồ gá và cho tôi xem mô phỏng.”

Tầng LLM chỉ sinh một proposal sử dụng seam ID và recipe ID đã biết.

```text
Natural Language
       ↓
LLM structured proposal
       ↓
Whitelisted seam/recipe resolver
       ↓
SkillFlow JSON
       ↓
CompileSkillFlowToBurstIr
       ↓
Preflight + Envelope Verification
       ↓
3D Preview + Human Review
       ↓
Simulation-only execution
```

Phạm vi MVP nên giới hạn:

- Một robot model đã validate.
- Một workcell cố định.
- Một bộ tool/fixture/calibration đã biết.
- Một số skill và recipe đã được định nghĩa trước.
- Bắt buộc collision scene.
- Chỉ simulator.
- Không raw I/O, không live arc, không learned servo policy.

### Done Criteria đề xuất cho Phase 1

- Prompt hợp lệ tạo được structured draft.
- Prompt mơ hồ không tạo chương trình chạy được.
- Skill ngoài allowlist bị từ chối.
- Object không tồn tại bị từ chối.
- Unknown frame hoặc stale scene bị từ chối.
- Unreachable pose và collision bị từ chối.
- Thay đổi TCP, calibration hoặc scene làm mất hiệu lực approval.
- Operator có thể xem và từ chối chương trình.
- Không có đường từ LLM tới motion authority.
- Có thể replay và audit toàn bộ kết quả.

## Phase 2 — Xây Semantic World

Mở rộng `WorldSnapshot` và bổ sung:

- Object identity.
- Object relationships.
- Attachment state.
- Classified collision geometry.
- Init/Belief/Simulation Worlds.
- Generic Skill Registry.
- Footprint và resource conflict.
- Typed skill results.

Đây là phase bắt đầu hỗ trợ câu lệnh kiểu “gắp phôi A và đặt vào đồ gá B” theo semantics thực sự.

## Phase 3 — Executive và sensor-guided automation

- BT Runner.
- Typed Blackboard.
- Bounded retry/fallback.
- Generic `PERCEPTION_CALL` dispatch.
- Skill cancellation và recovery.
- Resource locking.
- Simulation effects.
- Reactive primitives cấp RT đã được kiểm chứng.

VLA có thể được tích hợp dưới dạng leaf skill có giới hạn sau khi hoàn thành các điều kiện kiểm chứng riêng theo ADR-011.

## Phase 4 — Industrial deployment

- Hardware driver thực tế.
- Calibration và sensor acquisition thật.
- Hardware E-stop và safety chain độc lập.
- Linux PREEMPT_RT qualification.
- Hardware-in-the-loop.
- Simulation-to-real discrepancy tests.
- Safety coverage và human safety review.
- Deployment packaging.

Chỉ cần triển khai orchestration hạ tầng kiểu k3s khi số lượng service và yêu cầu deployment thực tế chứng minh sự cần thiết.

---

# 10. Những bẫy kỹ thuật và an toàn đặc thù của codebase này

Đây là những vấn đề mình sẽ ưu tiên xử lý trước khi cấp quyền thực thi cho chương trình sinh bởi AI.

## 10.1. Không được xem hash là chữ ký phê duyệt của con người

Hiện tại template đã có SHA-256. Đây là cơ chế tốt để kiểm tra integrity.

Tuy nhiên, `APP/src/ipc/AutonomyTemplateIpcModule.cpp:326–334` nhận hai boolean:

```cpp
preview_3d_confirmed
operator_freeze_confirmed
```

Sau đó gọi `VerifyAndFreezeTemplate()`.

Trong luồng RPC này, mình chưa thấy xác thực đầy đủ ở server rằng một Expert đang ở T1 đã thực sự xem đúng preview tương ứng với revision của draft.

Đáng chú ý, `test_b22_canary_autonomy_ipc.cpp:220–233` chuyển sang AUTO để kiểm tra draft bị từ chối rồi thực hiện verify/freeze mà không chuyển lại T1 trong đoạn test đó.

Trong khi đó, HMI KUKA đã có guard T1 và Expert trong `FreezeTemplateWithTwoStepPromptAsync()`.

**Đề xuất:** controller phải tự kiểm tra role, mode, mastership, approval transaction, preview hash, draft revision và context revision. Không phụ thuộc vào boolean do client tự khai báo.

---

## 10.2. Không dùng chung quyền của HMI và LLM

Dự án đã có:

`APP/src/ipc/ControlAuthorityManager.cpp`

- `STUDIO_READONLY`.
- `DIAGNOSTIC_READONLY`.
- `HMI_KUKA`.
- `HMI_COBOT`.
- Exclusive mastership lease.
- `STRICT_MASTERSHIP_REQUIRED`.
- `COMPAT_LEASE_ACTIVATED`.

Đây là nền rất tốt.

Tuy nhiên, chế độ mặc định trong `ControllerDaemonHost.hpp` vẫn có `require_mastership = false`.

Trong `ControlAuthorityManager.cpp:443–460`, khi chưa có lease và chưa bật strict, compatibility policy vẫn cho phép đi tiếp với một số client.

Bên cạnh đó, Studio có allowlist riêng và không được quyền acquire mastership.

Do vậy, Teaching Service cần một identity riêng với server-side permission giới hạn. Không nên reuse identity của một HMI có quyền motion.

---

## 10.3. Scene có thể thiếu hoặc không đồng nhất

Ngoài việc `optional_scene` có thể rỗng, một chi tiết đáng chú ý nằm tại:

`APP/src/ipc/AutonomyTemplateIpcModule.cpp:405–419`

Snapshot gửi cho perception trong autonomy callback đang tạo `obstacles` là mảng rỗng, trong khi collision preflight có thể lấy scene riêng từ `ScanToWeldCoordinator`.

Hai nguồn dữ liệu này cần được thống nhất bằng world ID, revision và provenance trước khi dùng cho semantic teaching.

Đối với yêu cầu “tránh kẹp C”, controller phải chứng minh C có trong đúng scene dùng để kiểm tra quỹ đạo.

---

## 10.4. Kiểm tra 64 góc envelope chưa chứng minh toàn bộ không gian an toàn

`VerifyTemplateEnvelopeOffline()` là một implementation tốt.

Tuy nhiên, collision, IK branch và singularity là các bài toán phi tuyến. Việc nominal pose và cả 64 góc đều hợp lệ chưa bảo đảm mọi pose nằm bên trong envelope cũng hợp lệ.

Ngoài ra, `ApprovedSkillTemplateRegistry.cpp:244–278` và `BoundedAutonomyGateEngine.cpp:374–389` đang duyệt các motion blocks theo cấu trúc danh sách. Đây chưa phải symbolic execution đầy đủ cho mọi đường đi có thể xảy ra qua IF/ELSE, WHILE và ISR.

`DEBT.md` mục `B22-DEBT-02` cũng đã ghi nhận những giới hạn về `cur_q` qua nhánh IF/ELSE, RTCP và relative motion.

Cần bổ sung live revalidation, adaptive sampling và kiểm chứng theo từng execution path có thể đạt tới.

---

## 10.5. Perception đã có thuật toán nhưng vẫn còn dữ liệu synthetic

Trong:

`PER/src/policy/PerceptionDaemonHost.cpp:270–300`

Có ba đường nhận dữ liệu:

- `scan_points_base_mm`.
- `laser_profiles` kết hợp transform của flange.
- `GenerateSyntheticWorkpieceScan6D()`.

Nhánh autonomous template hiện còn sử dụng `synthetic_offset_*` và `bead_qa_preset`.

`PER/src/camera_drivers/README.md` cũng ghi rõ `PLACEHOLDER_NOT_IMPLEMENTED`.

Và `DEBT.md` mục `B22-DEBT-02` đã xác định việc khóa preset mô phỏng trước khi nối hardware là yêu cầu tiền triển khai.

LLM teaching phải luôn biết observation đến từ camera thật, replay, synthetic hay simulator. Tuyệt đối không sử dụng dữ liệu mô phỏng để xác nhận trạng thái vật lý.

---

## 10.6. Units và coordinate frames

Đây là nguy cơ đặc biệt lớn khi đưa LLM vào robotics.

Theo `ADR-009`:

| Đại lượng | Đơn vị |
|---|---|
| Revolute joint | rad |
| Prismatic joint | m |
| Cartesian TCP | mm |
| Orientation trong motion target | rad |
| Một số pose envelope | deg |
| HMI hiển thị | deg/mm |

Trong khi đó, một số tên trường như `q_rad`, `q_knots_rad` vẫn tồn tại trên các đường hỗ trợ hình thái robot khác nhau.

Mỗi semantic contract cần có:

- Frame ID.
- Unit.
- Joint type.
- Transform convention.
- Timestamp.
- Calibration revision.
- Object revision.

LLM nên dùng tên đối tượng và reference. Controller mới thực hiện coordinate resolution, unit conversion và transform validation.

---

## 10.7. E-stop, deadman và T1 dry-run

`APP/include/robotcontroller/jobs/OperationModePolicy.hpp:37–51` hiện định nghĩa:

- T2 cần deadman và safeguard.
- AUTO cần safeguard.
- EXT cần safeguard và PLC permission.
- T1 được cho phép tại hàm `IsModeMotionPermitted()` mà không yêu cầu deadman trong chính hàm này.

Vì vậy, chưa thể suy ra toàn bộ T1 hold-to-run đã được bảo đảm chỉ từ operation mode policy.

Ngoài ra, `BoundedAutonomyGateEngine.cpp:265–272` yêu cầu AUTO/EXT và từ chối orchestrator đang bật dry-run.

Do đó, **không được nhầm `RUN_APPROVED_SKILL_AUTONOMOUS` với một API preview an toàn**.

Preview cho AI cần chạy trong execution context simulation riêng, không mang quyền tác động hardware.

---

## 10.8. Không để LLM làm tắc execution control

Trong `AutonomyTemplateIpcModule.cpp`, lời gọi `ExecuteApprovedCycle()` hiện có thể đi vào:

```cpp
ctx.orchestrator.RunUntilBlockedOrDone(ctx.max_cycle_ticks);
```

`HybridBurstOrchestrator.cpp:490–495` thực hiện vòng lặp `StepTick1ms()`.

Trong khi đó, daemon cũng đang thực hiện `PollOnce()` và kiểm tra mastership expiry trong vòng điều phối.

Đây là điểm cần kiểm toán kỹ khi tiến tới hardware. Không thể mặc định rằng synchronous execution trong SIM đã đảm bảo khả năng phục vụ đồng thời mọi yêu cầu stop, heartbeat và lease renewal dưới tải thật.

Tầng Teaching phải chạy process riêng. Network, inference, JSON, logging và model loading tuyệt đối không đi vào hard RT path.

---

# 11. Những bằng chứng test đáng chú ý

Mình đã đối chiếu cả source của các test sau, thay vì chỉ dựa vào tên module.

| Test | Bằng chứng về năng lực đã được xây dựng |
|---|---|
| `APP/tests/test_burst_ir_compilers.cpp` | KRL/SkillFlow semantic equivalence, validation, fuzz |
| `APP/tests/test_hybrid_burst_orchestrator_isr.cpp` | Whole-burst preflight, ISR, failure handling |
| `APP/tests/test_skill_template_gate_r3.cpp` | Draft fence, 64 corners, SHA-256, context drift |
| `APP/tests/test_bounded_autonomy_8gate_r3.cpp` | G1–G8, timeout, collision, rework, E-stop, fuzz |
| `APP/tests/test_b22_canary_autonomy_ipc.cpp` | Template lifecycle và autonomy qua IPC |
| `APP/tests/test_wave8_ops_ipc.cpp` | Typed skill, I/O conflict, lifecycle |
| `APP/tests/test_studio_unify_ipc.cpp` | Staged job, dry-run, fault, invalidation |
| `APP/tests/test_kabot_control_auth_r3.cpp` | Control authority và mastership |
| `PER/tests/test_world_snapshot.cpp` | Scene graph validation |
| `PER/tests/test_workpiece_pose_6d.cpp` | 6D localization |
| `CORE/tests/test_rt_cycle.cpp` | RT cycle |
| `CORE/tests/test_safety_shield.cpp` | Shield verification |

Checkpoint `docs/plans/B22-U4-APP-CANARY-IPC-E2E-checkpoint.md` có ghi nhận kết quả kiểm thử lịch sử của ba suite B22 liên quan trực tiếp tới autonomy.

Điều này củng cố nhận định rằng nền tảng AI execution của dự án đã có implementation và regression tests thực tế.

---

# 12. Khuyến nghị chiến lược cuối cùng

Nếu mình chịu trách nhiệm kiến trúc dự án này, mình sẽ chốt hướng phát triển như sau.

| Thành phần | Quyết định |
|---|---|
| Core motion kernel | Giữ nguyên |
| Safety Shield | Giữ nguyên quyền quyết định cuối cùng |
| KRL compiler | Giữ để tương thích robot truyền thống |
| SkillFlow compiler | Dùng làm compilation backend cho AI |
| BurstProgramIr | Giữ làm execution IR |
| HybridBurstOrchestrator | Mở rộng bằng Executive cấp cao |
| ApprovedSkillTemplateRegistry | Tận dụng làm nền approval |
| WorldSnapshot | Mở rộng thành Semantic World |
| TypedSkillLifecycleRunner | Mở rộng thành SkillRuntime |
| ControllerCapabilities | Mở rộng thành Asset/Skill discovery |
| ZeroMQ | Tiếp tục dùng trong MVP |
| VLA | Giữ thành nhánh learned leaf skill độc lập |
| LLM Planner | Bổ sung mới ở tầng Non-RT |
| Full k3s/Gazebo | Chưa cần trong giai đoạn đầu |

### Task nên triển khai đầu tiên

**`AI-TEACH-01 — Natural Language to Verified SkillFlow, Simulation Only`**

Mục tiêu đầu tiên nên là cho operator nhập một yêu cầu hàn bằng ngôn ngữ tự nhiên, hệ thống chọn seam và recipe có sẵn, sinh structured proposal, chạy verification, hiển thị quỹ đạo 3D và cho phép con người duyệt trong simulation.

Sau khi hoàn thành luồng này, mở rộng sang object-centric manipulation, semantic world và Behavior Trees.

**Giá trị lớn nhất của kiến trúc bạn đang có là khả năng dùng chung một motion engine cho cả robot truyền thống và robot được lập trình bằng AI.**

```text
KRL Programming ──────┐
                      │
Visual SkillFlow ─────┤
                      ├──► Verified Execution ──► Safety Shield
CAD/CAM Programming ──┤
                      │
LLM Teaching ─────────┘
```

Đây là hướng mình đánh giá đáng đầu tư nhất cho `generic_robot_control`.

---

**Phạm vi kiểm chứng:** Phân tích tĩnh, chỉ đọc workspace theo snapshot ngày 14/12/2026. Mình đã khảo sát các repo sản phẩm, tài liệu kiến trúc, ADR, trạng thái, debt và test source. Thư mục `generic_robot_control/` lồng bên trong chỉ có debug output, không phát hiện thêm source sản phẩm. Phần đối chiếu Intrinsic sử dụng sáu trụ cột bạn đã cung cấp.

Không sửa file, không commit, không build, không chạy gate, không kết nối hardware. Các kết quả kiểm thử được dẫn từ evidence có sẵn. Giữ nguyên `PENDING_LINUX_HW`, `hardware_validated=false` và `live_arc_execution_authorized=false`.

Nếu chuyển sang triển khai `AI-TEACH-01`, nên mở **New Thread** và duyệt Scope Fence riêng theo `AGENTS.md`.

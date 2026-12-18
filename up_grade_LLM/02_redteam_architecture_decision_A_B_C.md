---
title: "Red-Team kiến trúc LLM Teaching cho generic_robot_control (So sánh Phương án A / B / C)"
date: 2026-12-14
target_repo: "E:\DEV_CONTEXT_PROJECTs\generic_robot_control"
reference: "https://github.com/intrinsic-ai/intrinsic-core"
baseline_doc: "up_grade_LLM/01_architecture_assessment_intrinsic_llm.md"
engine: "gpt-6.3-astra"
effort: "xhigh"
sandbox: "read-only"
codex_thread_id: "01a2746e-8fe7-7ed0-80b2-61a6d6caf6c1"
decision: "Option C — Dual-Ready Contract (minimal C07/C08 scope in Phase 1-2)"
status: "STATIC_READONLY_REDTEAM_DECISION"
---

# Red-Team kiến trúc LLM Teaching cho `generic_robot_control`

## 1. Kết luận điều hành

**Mình chọn phương án C — Dual-Ready Contract, với phạm vi triển khai cực gọn trong Phase 1–2.**

Trong hai giai đoạn đầu, sản phẩm vẫn chạy trên kiến trúc C++17, ZeroMQ, C# HMI và motion kernel hiện tại. Điểm đầu tư bổ sung là các contract độc lập với execution engine, để sau này có thể tích hợp Intrinsic hoặc ROS 2 thông qua adapter.

**Không đưa `intrinsic-core`, Bazel, k3s, Gazebo hoặc ROS 2 thành dependency bắt buộc của controller thương mại ở thời điểm này.**

Lý do quan trọng nhất là dự án của bạn đang phát triển **một industrial robot controller có năng lực công nghệ hàn riêng**, trong khi Intrinsic cung cấp một robotics application platform rộng hơn. Hai sản phẩm có phần giao nhau rất lớn tại tầng execution, planning và world management. Nếu ghép trực tiếp ngay bây giờ, bạn sẽ phải giải quyết xung đột giữa hai kiến trúc trước khi thu được lợi ích từ LLM teaching.

### Xếp hạng tổng hợp

| Tiêu chí | A — Native Lightweight | B — Intrinsic-on-Top | C — Dual-Ready Contract |
|---|---:|---:|---:|
| Tốc độ ra MVP | **9/10** | 4/10 | 8/10 |
| Chi phí triển khai IPC | **9/10** | 4/10 | 9/10 |
| Khả năng bảo trì offline | **9/10** | 5/10 | 9/10 |
| Bảo toàn motion và welding hiện tại | **9/10** | 5/10 | 9/10 |
| Kiểm soát authority và safety | 8/10 | 4/10 | **9/10** |
| Khả năng mở rộng handling | 6/10 | **9/10** | 8/10 |
| Khả năng tiếp cận ecosystem | 4/10 | **10/10** | 8/10 |
| Bảo trì dài hạn với team nhỏ | 6/10 | 5/10 | **8/10** |
| Khả năng thay thế công nghệ | 6/10 | 5/10 | **9/10** |

Đây là điểm đánh giá kỹ thuật theo bối cảnh dự án hiện tại, chưa phải kết quả benchmark thực nghiệm.

---

# 2. Những dữ kiện trong repo quyết định lựa chọn kiến trúc

Sau khi đối chiếu bản khảo sát `up_grade_LLM/01_architecture_assessment_intrinsic_llm.md` với source, build và roadmap, mình thấy có sáu dữ kiện đặc biệt quan trọng.

## 2.1. Roadmap hiện tại thực chất đã nghiêng về phương án C

Trong [controller-module-map.md](E:/DEV_CONTEXT_PROJECTs/generic_robot_control/docs/roadmap/controller-module-map.md#L28), các module được định nghĩa khá rõ.

| Module | Ranh giới đã định hướng |
|---|---|
| `M-ADAPT` | Adapter cho CypWeld, CAD, backend, ROS 2 và Intrinsic. Chuyển đổi units, frames, version tại biên |
| `M-EXEC` | Skill lifecycle, capability dispatch, cancel, deadline, recovery |
| `M-WORLD` | Immutable scene snapshot, calibration authority |
| `M-PLAN` | Planning, collision, constraints, preflight |
| `M-RT` | Cycle, freshness, Shield ordering. Loại network, JSON và point cloud khỏi RT |
| `C08` | Future skill/runtime/ROS2/Intrinsic adapter interfaces |

Đặc biệt, tại dòng 86, `C08` đã ghi:

> Lifecycle/preconditions/cancel/results and pinned ecosystem versions first; no native compatibility claim.

Và tại dòng 97:

> Adapter conformance or selective reuse; no wholesale CMake→Bazel/C++17→20/k3s migration.

Đây là một định hướng hợp lý về mặt thương mại hóa.

`docs/roadmap/controller-execution-roadmap.md:31` cũng đặt nguyên tắc chỉ mở rộng HAL, skill engine và digital twin khi use case thực tế yêu cầu.

**Phương án C phù hợp với hướng kiến trúc đã có. Tuy nhiên, `C08` vẫn chưa phải một contract đã hoàn thiện.**

## 2.2. Build hiện tại đã hình thành một hệ sinh thái riêng

| Repo | Build và dependency thực tế |
|---|---|
| `repo-contracts/CMakeLists.txt:1–6` | CMake 3.20, `robotcontracts 0.1.1`, C/C++ |
| `repo-core-kernel/CMakeLists.txt:3–10,112` | C++17, `robotcore_kernel 0.13.0`, STATIC library |
| `repo-controller-app/CMakeLists.txt:12–38` | `robotcontracts`, `robotcore_kernel`, `robot_hardware_sim`, `nlohmann_json`, `cppzmq` |
| `repo-hardware/CMakeLists.txt:2–33` | C++17, `robot_hardware_sim 0.1.1` |
| `repo-perception-ai/CMakeLists.txt:6–34` | C++17, Eigen, JSON, ZeroMQ, perception daemon |
| `repo-hmi-kuka` | .NET 8 Windows, WPF, HMI SDK 0.1.6 |
| `repo-hmi-cobot` | .NET 8, Avalonia 11.2.5, HMI SDK 0.1.5 |

Nếu chọn B, bạn sẽ phải duy trì thêm một hệ sinh thái build và đóng gói khác với C++ hiện tại.

Việc này vẫn khả thi nếu dùng process boundary. Nhưng sẽ phát sinh thêm công việc về version compatibility, CI, release engineering và hỗ trợ khách hàng.

## 2.3. Controller của bạn đã có Executive riêng

Những implementation sau đã tồn tại:

```text
repo-controller-app/src/exec/
├── HybridBurstOrchestrator.cpp
├── BurstStepTrackerN.cpp
├── BurstPreflightPipeline.cpp
├── BoundedAutonomyGateEngine.cpp
├── KrlFrontendCompiler.cpp
├── SkillFlowFrontendCompiler.cpp
├── BackwardTraceRingBuffer.cpp
└── VlaServoStreamEngine.cpp
```

Bạn còn có:

- `JobManager`
- `TypedSkillLifecycleRunner`
- `ApprovedSkillTemplateRegistry`
- `WeldProcessController`
- `ControlAuthorityManager`

Nếu đưa Intrinsic Executive vào, phần khó nhất là xác định quyền sở hữu execution state giữa hai bên.

## 2.4. Controller có những semantics công nghệ riêng rất khó thay thế

Ví dụ:

- BCO.
- KRL interrupt và ISR resume.
- Backward stepping.
- Weld arc ignition.
- Crater và postflow.
- Multipass welding.
- Positioner RTCP.
- Seam overlap restart.
- Bounded rework.
- PLC AUT EXT.

Đây là phần tạo nên giá trị của một industrial welding controller.

Một Behavior Tree platform tổng quát không tự động cung cấp các semantics này.

## 2.5. Hardware production vẫn là một khoản đầu tư bắt buộc

`repo-controller-app/CMakeLists.txt:33–35` hiện link trực tiếp:

```cmake
robot_hardware::robot_hardware_sim
```

`ControllerDaemonHost.hpp:73–74` sử dụng:

```cpp
adapters::MailboxFeedbackPort fb_port_{};
welding::SimulatedWeldProcessPort weld_port_{};
```

Trong `ControllerCapabilities.cpp:12–13`:

```cpp
constexpr bool kPendingLinuxHwValidated = false;
constexpr bool kLiveArcExecutionAuthorized = false;
```

Cả ba phương án đều phải giải quyết hardware qualification.

Dùng Intrinsic phía trên không làm biến mất công việc này.

## 2.6. Chính sách an toàn AI đã có nền tảng khá tốt

Các quyết định:

- ADR-008 — Hybrid Burst IR.
- ADR-010 — Two-tier bounded autonomy.
- ADR-011 — Hybrid VLA.
- ADR-013 — Single Studio, two HMI product line.

Đã tạo thành một kiến trúc có giá trị cần bảo toàn.

Đặc biệt, ADR-011 dòng 46–48 quy định classical controller giữ toàn quyền điều phối cell, PLC I/O, hồ quang và Halt. Learned policy chỉ đóng vai trò leaf skill có giới hạn.

Đây là ràng buộc trực tiếp đối với phương án B.

---

# 3. Trục 1 — Chi phí kỹ thuật và triển khai trên IPC nhà máy

## Phương án A — Native Lightweight

### Kiến trúc triển khai

```text
Windows Engineering PC
├── RobotController.Studio
└── LLM Teaching Client

Industrial Controller IPC
├── robotcontroller_daemon
├── robotperception_daemon
├── Native Semantic Modules
├── Local Teaching Service (optional)
└── RT Core + Hardware

Machine HMI
└── KUKA WPF hoặc COBOT Avalonia
```

### Ưu điểm

- Giữ được CMake, MSVC, GCC và SDK packaging hiện tại.
- Có thể triển khai bằng systemd hoặc native service.
- Có thể đóng gói offline theo version cố định.
- Dễ kiểm soát footprint và startup order.
- Kỹ thuật viên hiện trường có thể xử lý lỗi theo từng service.
- Có thể đặt local LLM trên máy tính riêng, tránh yêu cầu GPU trên mọi controller IPC.

### Red-Team — Điểm yếu thực sự

Native Lightweight dễ biến thành **tự xây lại một robotics platform hoàn chỉnh**.

Ban đầu bạn chỉ định xây một WorldService và vài skill. Sau một thời gian, khách hàng sẽ yêu cầu:

- Skill version migration.
- Resource locking.
- Concurrent execution.
- Blackboard.
- Recovery.
- Object attachment.
- Multi-robot coordination.
- Simulation preview.
- Program debugging.
- Distributed tracing.

Mỗi chức năng lại tạo ra thêm các trường hợp lỗi liên quan đến restart, cancellation, stale data và concurrency.

Dự án hiện đã có nhiều coordinator khác nhau tại `repo-controller-app/src/ipc/`. Nếu xây Semantic World và Skill Runtime theo đúng cách tổ chức IPC hiện tại mà không kiểm soát dependency, `CellSharedContext` có nguy cơ tiếp tục phình to.

Ngoài ra, native deployment cũng chưa hoàn toàn offline-ready. Hai file `repo-hmi-kuka/nuget.config` và `repo-hmi-cobot/nuget.config` đều khai báo local SDK feed cùng với `nuget.org`. Cần chuẩn bị đầy đủ dependency cache và quy trình reproducible release trước khi triển khai xưởng không internet.

**Chi phí bị che giấu của A là chi phí duy trì nền tảng do chính team xây dựng.**

---

## Phương án B — Intrinsic-on-Top

### Kiến trúc triển khai hợp lý nhất nếu chọn B

```text
Windows Studio / HMI
          │
          ▼
Linux Application IPC
┌─────────────────────────────────────┐
│ Intrinsic Runtime                   │
│ k3s / Containers / Gateway          │
│ ObjectWorld / Executive / Registry  │
│ Python SBL / Custom Skills           │
└─────────────────┬───────────────────┘
                  │
           M-ADAPT Gateway
                  │
                  ▼
Linux Controller IPC
┌─────────────────────────────────────┐
│ generic_robot_control               │
│ Welding / Motion / Shield / RT       │
└─────────────────────────────────────┘
```

Có thể dùng chung một PC vật lý sau khi chứng minh được resource isolation. Với bản thương mại đầu tiên, mình sẽ tách hai môi trường khi đánh giá B.

### Ưu điểm

- Tận dụng được ObjectWorld, Skill Registry, Executive và SBL.
- Có hệ sinh thái asset và simulator.
- Có sẵn hướng mở rộng tới các robot arm thương mại.
- Giảm khối lượng phát triển nếu mục tiêu là một application platform đa robot.
- Apache-2.0 thuận lợi cho thương mại hóa mã nguồn thuộc phạm vi license đó.

### Red-Team — Chi phí thực sự

Bạn sẽ phải duy trì đồng thời:

| Hệ thống hiện tại | Hệ thống bổ sung |
|---|---|
| CMake/C++17 | Bazel toolchain |
| Native static SDK | Protobuf-generated interfaces |
| ZeroMQ | gRPC và các transport của Intrinsic |
| C# HMI | Python SBL/custom skill packages |
| Native services | k3s workload |
| Local daemon diagnostics | Kubernetes và gateway diagnostics |
| Native simulation | Gazebo và asset runtime |
| Existing release pipeline | Container image và asset release pipeline |

Có thể tránh việc chuyển core sang Bazel bằng cách tạo adapter process độc lập. Tuy nhiên, hai release pipeline vẫn phải được duy trì.

### Vấn đề lớn tại nhà máy không internet

Bạn phải có cơ chế cung cấp và bảo trì:

- Container images đã pin theo digest.
- Offline registry hoặc image bundle.
- Kubernetes manifests và runtime dependencies.
- Gateway configuration.
- Certificate lifecycle.
- Persistent storage và backup.
- Offline update, downgrade và disaster recovery.
- Version compatibility giữa runtime và custom skills.
- SBOM và security patch management.

Một controller công nghiệp cần có khả năng phục hồi sau khi mất điện, thay SSD hoặc thay IPC mà kỹ thuật viên nhà máy không phải hiểu toàn bộ Kubernetes.

### Footprint tài nguyên

Chưa có benchmark A/B/C trên IPC mục tiêu, nên không thể kết luận Intrinsic cần chính xác bao nhiêu GB RAM hoặc chiếm bao nhiêu CPU.

Tuy nhiên, B bổ sung workload thường trực cho control plane, container runtime, gateway và các service. Đặc biệt cần đo ảnh hưởng từ:

- CPU scheduling.
- IRQ contention.
- Memory pressure.
- Disk I/O.
- Network processing.
- Container restart.
- GPU resource contention nếu có inference.

**Apache-2.0 giảm rào cản bản quyền. Nó không loại bỏ chi phí vận hành và bảo trì runtime.**

---

## Phương án C — Dual-Ready Contract

### Kiến trúc triển khai

```text
               LLM Teaching Service
                        │
              Versioned C08 Contract
                        │
            ┌───────────▼───────────┐
            │ Native Skill Runtime  │
            │ Minimal Semantic World│
            └───────────┬───────────┘
                        │
              Existing Controller
                        │
                    RT + Shield

Future optional adapters
─────────────────────────────────────
Intrinsic ── M-ADAPT ── C08
ROS 2     ── M-ADAPT ── C08
```

Phase 1–2 có runtime footprint gần A.

Không cần cài Intrinsic trên IPC sản phẩm.

Điểm khác biệt là semantic model, skill semantics và execution lifecycle được định nghĩa độc lập với transport.

### Red-Team — Bẫy nguy hiểm nhất của C

C rất dễ trở thành một phương án tốn kém hơn cả A và B nếu team bắt đầu thiết kế:

```text
IGenericRobotBackend
IGenericWorldBackend
IGenericSkillBackend
IGenericExecutiveBackend
IGenericSimulationBackend
IGenericTransportBackend
IGenericAssetBackend
```

Trong khi chỉ có một backend thực sự hoạt động.

Đó là **premature abstraction**.

Team sẽ phải duy trì nhiều interface chưa được kiểm chứng bởi production use case. Khi backend thứ hai xuất hiện, phần lớn abstraction ban đầu vẫn có thể phải sửa.

Vì vậy, C chỉ có giá trị khi giới hạn ở contract dữ liệu, lifecycle và conformance tests cụ thể.

**Không implement backend thứ hai trước khi có lý do kinh doanh.**

---

# 4. Trục 2 — Latency, industrial safety và split-brain authority

Đây là trục mình đặt trọng số cao nhất.

## 4.1. Phải phân biệt bốn miền thời gian

| Tầng | Thời gian thiết kế tham khảo | Thành phần |
|---|---|---|
| AI Teaching | Giây | LLM, VLM, reasoning, program synthesis |
| Task orchestration | Millisecond đến giây | Executive, skill dispatch |
| Sensor processing | Theo chu kỳ cảm biến | Camera, laser, pose, learned policy |
| Hard RT | 1 ms | Motion tracking, correction, Safety Shield |

LLM có thể mất vài giây để tạo chương trình và vẫn hoàn toàn phù hợp cho teach.

Ngược lại, một network service thường phản hồi nhanh vẫn có thể gây vấn đề nếu đặt vào đường xử lý có deadline 1 ms.

### Phát hiện quan trọng từ code

`repo-controller-app/src/ipc/SeamTrackingIpcCoordinator.cpp:181–194,278–303`

Hiện có:

- Poll stride `10` khi online.
- Poll stride `200` khi mất kết nối.
- IPC timeout được clamp trong khoảng `15–35 ms`.

Trong khi đó, tại `repo-core-kernel/src/rt/RtCycle.cpp:158–162`:

```cpp
seam_.StepSuperposition(...);
shield_.Verify(...);
```

Điều này cho thấy phần áp dụng seam correction được đặt trong RT cycle, còn acquisition và processing của laser hoạt động theo nhịp khác.

Với nominal cycle 1 ms, stride 10 tương ứng nhịp yêu cầu khoảng 100 Hz trong điều kiện lý tưởng. Chưa thể gọi toàn bộ chuỗi laser perception là một pipeline 1 kHz đã được kiểm chứng.

**Không đưa Intrinsic gateway, ROS 2 RPC hoặc MCP call vào đường correction này.**

---

## 4.2. Red-Team phương án A — Một controller vẫn có thể có nhiều nguồn authority

Một nhược điểm dễ bị bỏ qua là bản thân `generic_robot_control` đã có nhiều đường thực thi.

```text
JobManager
HybridBurstOrchestrator
TypedSkillLifecycleRunner
WeldWorkflowCoordinator
SplineMultipassCellCoordinator
BoundedAutonomyGateEngine
VlaServoStreamEngine
```

Hiện hệ thống đã có nhiều busy checks và interlock giữa các đường này.

Tuy nhiên, nếu tự xây BT Executive rồi cho từng node gọi trực tiếp các IPC command hiện hữu, bạn vẫn có thể tạo split-brain bên trong controller native.

Ví dụ:

1. BT cho rằng skill đang `RUNNING`.
2. `HybridBurstOrchestrator` chuyển sang `PAUSED`.
3. Operator thay đổi mode hoặc có sự kiện mất mastership.
4. BT nhận timeout từ RPC.
5. BT quyết định retry skill.
6. Controller vẫn đang ở trạng thái yêu cầu recovery của operation trước.

Một BT thông thường không thể tự suy luận rằng retry ở đây có thể dẫn đến lặp lại một hành động công nghệ đã xảy ra.

### Điều bắt buộc đối với A

Executive mới phải sử dụng một execution state machine có authority thống nhất trong controller, cùng operation identity và nguyên tắc chống thực thi lặp.

---

## 4.3. Red-Team phương án B — Split-brain authority

Đây là rủi ro lớn nhất của B.

### Xung đột 1 — Hai Executive

```text
Intrinsic Executive
    RUNNING / SUSPENDED / CANCELLED
                  │
                  ▼
             Adapter
                  │
                  ▼
HybridBurstOrchestrator
    READY / RUNNING_BURST / PAUSED
    WAITING_IO / ISR_BRAKING / FAULTED
```

Hai state machine có semantics khác nhau.

Ví dụ, Intrinsic Executive có thể yêu cầu cancel một node welding. Controller còn phải quản lý trạng thái chuyển động và process, xác định khả năng restart và duy trì fault latch.

Tại `HybridBurstOrchestrator.cpp:366–389` đã có các trạng thái lỗi:

```text
BCO_REQUIRED
WELD_INTERRUPT_ACK_REQUIRED
SEAM_OVERLAP_RESTART_REQUIRED
```

`SplineMultiPassAndRestartPlanner.cpp` còn có:

```cpp
PlanMultiPassGrooveWeldJob(...)
BuildSeamOverlapRestartPlan(...)
```

Nếu adapter chuyển tất cả thành một mã lỗi `FAILED`, tầng trên có thể mất thông tin quan trọng để quyết định recovery.

**Một operation chưa được coi là đã cancel hoàn tất cho đến khi controller xác nhận terminal state phù hợp.**

### Xung đột 2 — Hai nguồn mastership

Controller đã có:

`repo-controller-app/src/ipc/ControlAuthorityManager.cpp`

- `ACQUIRE_CONTROL_MASTERSHIP`.
- `RENEW_CONTROL_MASTERSHIP`.
- `RELEASE_CONTROL_MASTERSHIP`.
- Lease expiry.
- Strict và compatibility mode.
- Studio allowlist.

Nếu Intrinsic Executive có thể tự giành quyền motion, trong khi HMI tại máy cũng điều khiển cùng robot, quy tắc ownership hiện tại sẽ bị phá vỡ.

Theo ADR-013, Studio đảm nhận OLP và staging. HMI tại máy giữ vai trò vận hành.

Với B, adapter phải chịu sự kiểm soát của cùng authority policy và không được trở thành một HMI thứ hai có quyền độc lập.

### Xung đột 3 — Hai World

```text
Intrinsic ObjectWorld
    Fixture B = empty
    Part A = on table
    Calibration revision = 100
                  │
                  │  synchronization
                  ▼
Controller Belief World
    Fixture B = occupied
    Part A = attached
    Calibration revision = 101
```

Kết quả preview của Intrinsic có thể hoàn toàn hợp lệ với dữ liệu của nó và vẫn không phù hợp với trạng thái controller.

Vấn đề này đã có dấu hiệu ngay trong kiến trúc hiện tại.

- `AutonomyTemplateIpcModule.cpp:307` lấy scene từ `ScanToWeldCoordinator`.
- `AutonomyTemplateIpcModule.cpp:410–418` tạo snapshot gửi sang perception với danh sách obstacles rỗng.
- `BurstPreflightPipeline.cpp:90–96` thực hiện collision và zone checking tùy thuộc context được cung cấp.

Thêm ObjectWorld mà chưa xác định canonical owner sẽ làm tăng rủi ro.

**Controller cần giữ authoritative execution snapshot. ObjectWorld bên ngoài chỉ được dùng bản sao có revision và provenance rõ ràng cho planning và preview.**

### Xung đột 4 — Hai hệ thống safety

Intrinsic có ICON và HAL. Bạn đã có `RtCycle`, `SafetyShield` và hardware abstraction riêng.

Trong phương án B như người dùng định nghĩa, GRC giữ quyền RT motion. Vì vậy, không được để ICON đồng thời điều khiển cùng actuator.

Cần phân quyền rõ:

| Quyền | Chủ sở hữu |
|---|---|
| Semantic planning | Intrinsic hoặc native planner |
| Task composition | Một Executive cấp cao được lựa chọn |
| Operation execution state | GRC Controller |
| Tool/base calibration dùng cho motion | GRC Controller |
| BCO và weld restart | GRC Controller |
| PLC I/O và arc process | GRC Controller |
| Servo verification | GRC SafetyShield |
| Functional safety, E-stop, STO | Hệ thống safety phần cứng độc lập đã qualification |

Hai tầng kiểm tra có thể cùng tồn tại. Một tầng bên ngoài không được phép vô hiệu hóa quyết định từ chối của tầng bên dưới.

---

## 4.4. Rủi ro chung của cả ba phương án cần xử lý trước commercialization

### Rủi ro A — Approval hiện chưa đủ mạnh tại server

`AutonomyTemplateIpcModule.cpp:326–334` nhận:

```cpp
preview_3d_confirmed
operator_freeze_confirmed
```

HMI SDK tại `BoundedAutonomyContractsAndClient.cs:382–390` gửi `template_id` cùng hai boolean này.

HMI KUKA đã có guard T1/Expert. Tuy nhiên, trong đường xử lý freeze ở daemon, mình chưa thấy bằng chứng đầy đủ rằng server ràng buộc quyền phê duyệt với đúng người, đúng draft revision và đúng preview artifact.

`test_b22_canary_autonomy_ipc.cpp:221–233` còn có trường hợp freeze sau khi chuyển AUTO trong chuỗi test.

Đây là điểm phải xử lý trước khi mở agent-facing API.

### Rủi ro B — Approval hash chưa ràng buộc đầy đủ runtime context

`ApprovedSkillTemplateRegistry.cpp:73–90` đã hash rất nhiều thông tin calibration và autonomy limits.

Tuy nhiên, chưa thấy scene content hash và resolved welding recipe content hash trong canonical manifest.

Trong `AutonomyTemplateIpcModule.cpp:394–400`, recipe còn được resolve tại runtime.

Nếu recipe giữ nguyên ID nhưng thay đổi nội dung, cần có quy tắc rõ ràng về invalidation và phê duyệt lại.

### Rủi ro C — Synchronous operation có thể làm chậm control plane

Đường gọi hiện tại:

```text
ZmqIpcServer::PollOnce()
    → IpcDispatcher::HandleRawRequest()
    → AutonomyTemplateIpcModule
    → ExecuteApprovedCycle()
    → RunUntilBlockedOrDone()
```

Bằng chứng:

- `ZmqIpcServer.cpp:96–116`
- `AutonomyTemplateIpcModule.cpp:485`
- `BoundedAutonomyGateEngine.cpp:423–435`
- `HybridBurstOrchestrator.cpp:490–495`

`ControllerDaemonHost.cpp:314–368` cũng thực hiện kiểm tra mastership expiry và điều phối cycle.

Đây là lý do cần operation API bất đồng bộ khi tiến tới sản phẩm. Không nên giữ một request chain dài bao trùm toàn bộ execution.

Chưa có dữ liệu thực nghiệm trong khảo sát này để kết luận deadline đã bị vi phạm. Đây là rủi ro cần đo bằng fault injection và timing test.

### Rủi ro D — Không đánh đồng Windows SIM với hard RT

`MailboxFeedbackPort.cpp:195–205` hiện sử dụng mutex trong `ReadFeedback()` và `ApplyPreparedCommand()`.

Điều này phù hợp với vai trò simulation adapter đang có, nhưng chưa đủ điều kiện để tái sử dụng nguyên đường chạy đó như một production hard-RT loop.

### Rủi ro E — Interlock phụ thuộc mode

`OperationModePolicy.hpp:36–51` cho thấy:

| Mode | Policy đang có |
|---|---|
| T1 | Cho phép manual motion tại hàm kiểm tra mode |
| T2 | Guard closed và deadman |
| AUTO | Guard closed |
| EXT | Guard closed và PLC permission |
| Active VLA | AUTO-only |

T1 vẫn cần xác minh đầy đủ hold-to-run, enabling device và safety chain tương ứng trong triển khai phần cứng.

Không phương án kiến trúc nào được dùng để thay thế human safety review hoặc qualification của E-stop, deadman và physical interlocks.

---

# 5. Trục 3 — Mở rộng từ welding sang handling và VLA

## 5.1. Dự án đã có lợi thế đặc biệt về welding

| Năng lực | File hiện tại |
|---|---|
| Welding process | `APP/src/welding/WeldProcessController.cpp` |
| Laser tracking | `APP/src/welding/LiveSeamTrackerSupervisor.cpp` |
| Live correction | `CORE/src/rt/RtSeamCorrection.cpp` |
| Multipass | `APP/src/planning/SplineMultiPassAndRestartPlanner.cpp` |
| RTCP | `APP/src/planning/RtcpWeldPlanner.cpp` |
| Offline optimization | `APP/src/planning/OfflineRtcpDpOptimizer.cpp` |
| Bead inspection | `PER/src/pose_est/PostWeldBeadInspector.cpp` |
| Automatic bounded rework | `APP/src/exec/BoundedAutonomyGateEngine.cpp` |

Trong bảng này, `APP`, `CORE`, `PER` lần lượt đại diện cho `repo-controller-app`, `repo-core-kernel`, `repo-perception-ai`.

Những thành phần này là IP công nghệ quan trọng của bạn.

Intrinsic có thể cung cấp orchestration cho chúng. Giá trị tạo ra chất lượng hàn vẫn chủ yếu nằm ở controller và process engineering hiện tại.

## 5.2. Handling còn thiếu nhiều hơn tên skill hiện tại thể hiện

`JointSplineSkillAndReworkPlanner.hpp` đã có:

```cpp
MACHINE_TEND_PICK_PLACE
POSTWELD_LASER_INSPECT_SWEEP
APPROVED_CAP_REWORK_PASS
```

Nhưng `JointSplineSkillAndReworkPlanner.cpp:301–313` cho thấy `MACHINE_TEND_PICK_PLACE` hiện dùng joint spline với các knot được cung cấp trước.

Còn thiếu những năng lực sau để đạt semantic manipulation:

- Object-centric grasp planning.
- Gripper capability và geometry.
- Approach/retreat generation.
- Attached-object collision.
- Payload update sau khi gắp.
- Grasp verification.
- Object placement constraints.
- Recovery khi mất phôi.
- Physics-based preview.

Đây là nơi B có lợi thế về ecosystem nhiều nhất.

### So sánh theo use case

| Use case | A | B | C |
|---|---|---|---|
| CAD-to-weld | Rất tốt | Phải tích hợp lại | Rất tốt |
| Multipass welding | Rất tốt | Custom skill riêng | Rất tốt |
| Laser seam correction | Native | GRC phải giữ quyền | Native |
| Welding recovery | Native | Adapter phức tạp | Native |
| Pick-and-place cố định | Tốt | Tốt | Tốt |
| Pick-and-place theo object | Phải tự xây | Có nền ecosystem mạnh | Xây tối thiểu, có thể tích hợp sau |
| Nhiều loại robot thương mại | Chi phí cao | Có lợi thế | Mở rộng theo nhu cầu |
| Simulation nhiều thiết bị | Phải tự phát triển | Có lợi thế | Chọn backend theo use case |
| VLA | Tích hợp trực tiếp | Cần bridge bổ sung | Tích hợp trực tiếp và giữ adapter ngoài |

---

## 5.3. ADR-011 làm thay đổi đáng kể bài toán

Dự án đã đầu tư vào learned policy với kiến trúc riêng.

```text
repo-perception-ai/
├── training/
│   ├── dp3_grc_adapter.py
│   └── smolvla_force_adapter.py
├── sim/
│   ├── maniskill3_grc_pickplace.py
│   ├── maniskill3_grc_contact_tasks.py
│   ├── vla_lan_bridge.py
│   └── vla_rtc_controller.py
└── flywheel/
    └── lerobot_converter.py
```

Trong controller:

```text
repo-controller-app/src/exec/VlaServoStreamEngine.cpp
repo-controller-app/src/ipc/VlaStreamIpcModule.cpp
repo-hardware/src/VlaRingBuffer.cpp
repo-core-kernel/src/rt/FdccAdmittance.cpp
repo-core-kernel/src/kinematics/NdofCbfQp11.cpp
repo-core-kernel/src/trajectory/VlaRuckigAdapter.cpp
```

`VlaServoStreamEngine::Step1ms()` thực hiện xử lý watchdog, feedback, FDCC và CBF/QP.

`VlaStreamIpcModule.cpp:178–224` kiểm tra trạng thái cell, orchestrator, arc, mode và các điều kiện khác trước khi cho phép active stream. Mặc định lane là `SHADOW_CANARY`.

### Kiến trúc AI nên duy trì

```text
                     LLM Planner
                          │
                 Semantic Skill Graph
                          │
                   Native Executive
                          │
         ┌────────────────┴────────────────┐
         ▼                                 ▼
 Classical Skills                    Learned Leaf Skills
 ─────────────────                   ───────────────────
 WeldSeam                            DP3 Grasp
 MoveToPose                          SmolVLA Contact
 InspectBead                         Learned Alignment
 FollowTrajectory                    Force-assisted task
         │                                 │
         ▼                                 ▼
 HybridBurstOrchestrator            VlaServoStreamEngine
         │                                 │
         └────────────────┬────────────────┘
                          ▼
                   SafetyShield
                          │
                   Hardware backend
```

Đây là kiến trúc đích. VLA hiện còn có những điều kiện yêu cầu orchestrator idle và process không hoạt động, nên chưa thể mặc định nó đã là một leaf skill được gọi tùy ý bên trong Burst.

### Điểm yếu của từng phương án với VLA

- **A:** Team phải tự xây semantic manipulation, simulation và policy integration, nhưng có khả năng kiểm soát trực tiếp pipeline.
- **B:** Có lợi thế task-level robotics ecosystem. Tuy nhiên, custom skill vẫn phải chuyển sang VLA execution boundary của GRC. Nuôi đồng thời Gazebo và ManiSkill3 có thể phát sinh hai bộ asset, calibration và physics assumptions.
- **C:** Giữ được đầu tư ADR-011. Có thể đưa learned skill cho Intrinsic hoặc ROS 2 sử dụng thông qua capability contract sau này.

Với VLA, mình đánh giá C phù hợp nhất với lượng công việc dự án đã thực hiện.

---

# 6. Trục 4 — Lock-in và khả năng bảo trì dài hạn

## A — Internal technology lock-in

A có ưu điểm sở hữu toàn bộ source và roadmap.

Mặt trái là team phải tự duy trì:

- Semantic IR.
- World representation.
- BT implementation.
- Planner.
- Runtime.
- Simulation.
- Plugins.
- SDK.
- Debugging tools.
- Version migration.

Nguy cơ lớn nhất là kiến thức tập trung vào một vài kỹ sư. Sau vài năm, những thành phần nội bộ có thể trở thành technology lock-in của chính công ty.

## B — Ecosystem lock-in

Apache-2.0 cho phép sử dụng thương mại và sửa đổi mã nguồn theo các điều kiện của license.

Tuy nhiên, cần đánh giá riêng:

- License của dependency và container image.
- Robot vendor SDK.
- Simulation assets.
- Model weights.
- Third-party services.
- Các nghĩa vụ NOTICE, attribution và redistribution.

Điều này đặc biệt quan trọng vì ADR-011 đã đặt ra chính sách lựa chọn dependency và asset thương mại.

### Chi phí upstream

Nếu custom skills phụ thuộc sâu vào:

```text
Intrinsic Protobuf
Intrinsic ObjectWorld
Intrinsic Executive
Intrinsic SBL
Intrinsic Asset Model
Intrinsic Runtime
```

thì version mới của upstream có thể yêu cầu:

- Regenerate bindings.
- Thay đổi skill schema.
- Thay đổi deployment manifests.
- Revalidate operation semantics.
- Nâng toolchain.
- Chạy lại safety regression.

Bạn có quyền fork Apache-2.0, nhưng khi fork dài hạn, công ty sẽ tự chịu chi phí bảo trì phần platform đã fork.

## C — Abstraction lock-in

C cũng có lock-in riêng.

Nếu semantic contract được thiết kế quá giống Intrinsic, toàn bộ skill nội bộ vẫn sẽ phụ thuộc vào object model và execution semantics của Intrinsic.

Nếu contract quá generic, mọi tính năng đặc thù hàn lại phải đi qua escape hatch hoặc vendor-specific extension.

Cả hai trường hợp đều làm mất lợi ích của việc giữ boundary độc lập.

### Nguyên tắc chống over-abstraction

**Chỉ chuẩn hóa những semantics đã có use case thật và có thể viết conformance test.**

Không xây một interface chỉ vì dự đoán năm năm nữa có thể cần nó.

---

# 7. Kiến trúc C mình khuyến nghị triển khai

## 7.1. Một execution authority duy nhất

```text
                     Application Layer
 ┌───────────────────────────────────────────────────────────┐
 │ Windows Studio │ Cobot HMI │ KUKA HMI │ LLM Teaching     │
 └─────────────────────────────┬─────────────────────────────┘
                               │
         ┌─────────────────────▼──────────────────────┐
         │           M-ADAPT / Non-RT                │
         │                                           │
         │ Native JSON / ZeroMQ                      │
         │ Future ROS 2 adapter                      │
         │ Future Intrinsic adapter                  │
         └─────────────────────┬──────────────────────┘
                               │
                    C07 / C08 Contracts
                               │
 ┌─────────────────────────────▼─────────────────────────────┐
 │                repo-controller-app                       │
 │                                                         │
 │  Authoritative World Snapshot                            │
 │  Skill Definitions + Resource Validation                 │
 │  Operation Lifecycle + Approval                          │
 │  ControlAuthorityManager                                 │
 │                                                         │
 │  Existing Welding / Burst / Job / VLA Execution          │
 └─────────────────────────────┬─────────────────────────────┘
                               │
                        Native RT Boundary
                               │
 ┌─────────────────────────────▼─────────────────────────────┐
 │                 repo-core-kernel                         │
 │         Kinematics / Trajectory / SafetyShield            │
 └─────────────────────────────┬─────────────────────────────┘
                               │
                 Qualified Hardware / Simulator
```

Intrinsic và ROS 2 nằm ngoài controller core. Chúng có thể trở thành consumer hoặc task orchestrator phía trên trong tương lai, với quyền hạn được giới hạn rõ ràng.

## 7.2. Chỉ giữ sạch 5 ranh giới contract

Đây là toàn bộ những gì mình đề xuất chuẩn hóa ngay từ đầu.

Tất cả tên schema và API dưới đây là **đề xuất mới**.

### Contract 1 — C07 World Snapshot

Đặt tại:

```text
repo-contracts/schemas/world/
```

Thông tin tối thiểu:

```text
world_id
world_kind
revision
timestamp
clock_domain
source
object_id
frame_id
parent_frame_id
transform
geometry_reference
calibration_revision
observation_quality
```

Quy tắc:

- Snapshot dùng cho planning là immutable.
- Phân biệt static, belief và simulation.
- Có provenance cho observation.
- Mỗi transform có units và convention rõ ràng.
- Scene stale hoặc thiếu geometry bắt buộc phải được từ chối.
- Simulation không ghi trực tiếp vào Belief World.

Có thể tái sử dụng `WorldSnapshot`, `FrameEdge`, `OrientedBoxObstacle` hiện có.

Không cần xây distributed world database.

### Contract 2 — C08 Skill Definition

```text
repo-contracts/schemas/skills/
```

```text
skill_id
version
input_schema
output_schema
required_capabilities
preconditions
resource_footprint
expected_effects
timeout_policy
recovery_policy
```

Ví dụ:

```json
{
  "skill_id": "welding.follow_seam",
  "version": "1.0",
  "inputs": {
    "seam": "SeamRef",
    "recipe": "ApprovedRecipeRef",
    "tool": "ToolRef"
  },
  "resources": [
    "robot_arm",
    "welding_source",
    "positioner"
  ],
  "preview_required": true
}
```

Skill definition không chứa:

- Intrinsic-specific protobuf object.
- ROS 2 node handle.
- ZeroMQ socket.
- C# UI object.
- Python model runtime.

Sau này adapter có thể ánh xạ cùng skill definition sang Intrinsic skill descriptor hoặc ROS 2 action.

### Contract 3 — C08 Operation Lifecycle

```text
repo-contracts/schemas/operations/
```

Các operation tối thiểu:

```text
Create
Validate
Preview
Approve
Start
GetState
Cancel
```

Dữ liệu tối thiểu:

```text
operation_id
request_id
idempotency_key
skill_version
world_revision
authority_epoch
execution_state
result
fault_code
recovery_required
```

Các nguyên tắc quan trọng:

- `Create` không gây motion.
- `Preview` không có hardware side effects.
- `Start` yêu cầu approval hợp lệ và authority hiện hành.
- Retry cùng request không làm lặp lại operation.
- Timeout tạo trạng thái cần đối soát khi chưa biết kết quả thực tế.
- `Cancel` phải có acknowledgment và terminal state.

Đây là phần quan trọng nhất để tránh split-brain.

### Contract 4 — Preview và Approval Artifact

```text
repo-contracts/schemas/verification/
```

```text
program_hash
skill_definition_versions
world_revision
scene_geometry_hash
robot_package_hash
tool_revision
payload_revision
calibration_revision
recipe_content_hash
trajectory_reference
verification_results
approval_identity
approval_timestamp
```

Có thể xây trên `ApprovedSkillTemplateRegistry` hiện tại.

Kết quả preview phải đủ dữ liệu để HMI hiển thị, audit và đối chiếu lại trước execution.

Cần phân biệt hai loại thay đổi:

- Thay đổi cấu trúc, recipe hoặc calibration làm mất hiệu lực approval.
- Thay đổi pose của phôi nằm trong envelope đã duyệt có thể đi qua live verification theo ADR-010.

Nếu mọi scene revision đều bắt operator duyệt lại, bạn sẽ làm mất lợi ích của bounded autonomy.

### Contract 5 — Capability và Authority

Mở rộng `ControllerCapabilities` hiện tại.

```text
capability_id
capability_version
supported_operations
supported_robot_models
execution_backend
simulation_available
hardware_validated
authorization_required
```

Phân quyền:

| Client | Quyền |
|---|---|
| LLM Teaching | Read, propose, validate, preview |
| PC Studio | OLP và staging được phép |
| Machine HMI | Operator control theo role/mode/mastership |
| External Executive | Operation requests trong phạm vi đã cấp |
| Controller | Execution authority |
| Perception | Observation và proposal |
| RT Core | Final deterministic motion verification |

Mỗi lần execution phải đối chiếu quyền tại controller.

### Những thứ chưa cần chuẩn hóa

- Universal robot HAL.
- Distributed lock service.
- Plugin marketplace.
- Generic physics engine abstraction.
- Full CEL expression runtime.
- Universal Behavior Tree interpreter.
- ROS 2 và Intrinsic transport plugins.
- Kubernetes deployment framework.

Năm contract trên đã đủ để giữ cửa tích hợp trong tương lai.

---

# 8. Cách duy trì khả năng tích hợp Intrinsic mà không rewrite skill

Ví dụ sau này bạn có một skill:

```text
welding.follow_seam
```

Business logic được triển khai một lần tại:

```text
repo-controller-app
```

Các frontend sử dụng cùng capability.

```text
Native HMI
    │
    ├───────────────┐
    │               │
LLM / MCP           │
    │               │
    ├───────────────┤
    │               ▼
ROS 2 Action ──► C08 Skill Runtime
    │               │
    │               ▼
Intrinsic Skill  Existing Welding Planner
Wrapper ────────► Existing Motion Execution
```

Ánh xạ dự kiến:

| Native contract | Intrinsic adapter | ROS 2 adapter |
|---|---|---|
| `SkillDescriptor` | Skill metadata / schema | Action definition |
| Resource footprint | `get_footprint()` | Resource policy phía adapter |
| Preview artifact | `preview()` | Planning/preview service |
| Approved operation | `execute()` | Action goal |
| Cancellation | Executive cancellation | Action cancel |
| Skill result | Typed result | Action result |
| World snapshot | ObjectWorld mapping | TF và scene mapping |

Điểm cần nói thẳng là **không có contract nào bảo đảm hoàn toàn zero-rewrite trước khi tích hợp backend thứ hai**.

Mục tiêu khả thi hơn là giữ nguyên business logic của skill, motion planner, welding process và safety implementation. Phần wrapper, transport, schema mapping và lifecycle adapter vẫn cần được viết và kiểm chứng.

---

# 9. Decision Gates — Khi nào phải đổi hướng?

Đây là phần mình cho rằng cần đưa vào chiến lược phát triển ngay để tránh cố chấp kiến trúc.

Các ngưỡng thương mại và vận hành dưới đây là **đề xuất quản trị kỹ thuật**, chưa phải benchmark hoặc tiêu chuẩn hiện có của repo.

## Gate 1 — Khi nào bắt đầu tích hợp Intrinsic thật?

Chỉ mở một Intrinsic feasibility project khi đạt **ít nhất 2 trong 5 điều kiện**.

| Trigger | Ngưỡng đề xuất |
|---|---:|
| Khách hàng trả tiền yêu cầu Intrinsic/ROS 2 | ≥ 2 khách hàng độc lập |
| Các backend robot khác nhau cần hỗ trợ | ≥ 3 backend thực tế |
| Workcell yêu cầu multi-robot/shared resource | ≥ 2 dự án thương mại |
| Team dành thời gian cho generic BT/World infrastructure | > 25% engineering capacity trong 2 quý liên tiếp |
| Skill library có nhu cầu tái sử dụng ngoài controller | ≥ 20 production skills thuộc ≥ 3 nhóm ứng dụng |

Một khách hàng chiến lược có hợp đồng bắt buộc native Intrinsic integration cũng có thể kích hoạt feasibility project riêng.

Không cần đợi đủ các ngưỡng nếu có nghĩa vụ hợp đồng rõ ràng.

---

## Gate 2 — Khi nào chuyển từ C sang B?

Sau khi có trigger, thực hiện PoC trên một commit Intrinsic được pin, với cùng một hardware profile và cùng một tập use case.

PoC tối thiểu gồm:

1. Multipass weld.
2. Weld interruption và overlap restart.
3. Camera-guided pick-and-place.
4. Perception failure và recovery.
5. Learned leaf skill chạy simulation.

Chỉ chuyển B thành runtime sản phẩm khi đáp ứng toàn bộ điều kiện:

| Tiêu chí | Ngưỡng đề xuất |
|---|---:|
| Business logic của skill được tái sử dụng | ≥ 90% |
| Giảm thời gian phát triển application mới | ≥ 30% qua ít nhất 3 use case |
| Tổng chi phí bảo trì dự kiến trong 3 năm | Thấp hơn C ≥ 20% |
| Operation conformance test | 100% PASS |
| Safety/authority regression | 0 failure |
| Cài đặt offline từ máy sạch | ≤ 60 phút |
| Rollback phiên bản | ≤ 15 phút |
| Restart sau mất điện trong điều kiện thử nghiệm | ≤ 120 giây tới trạng thái sẵn sàng kiểm tra |
| RT qualification | Không suy giảm dưới hard gate hiện hành |
| WAN dependency khi sản xuất | 0 |

Nếu B chỉ giúp tạo demo đẹp hơn nhưng không giảm chi phí ứng dụng hoặc hỗ trợ hiện trường, tiếp tục giữ C.

---

## Gate 3 — Khi nào C đang bị over-engineering?

| Dấu hiệu | Hành động |
|---|---|
| Một abstraction tồn tại hơn 2 release nhưng không có consumer thực tế | Dừng mở rộng và đánh giá thu gọn |
| Adapter/contract infrastructure chiếm > 15% effort Phase 1–2 | Review phạm vi |
| Thêm một skill đơn giản cần sửa > 5 module không liên quan | Kiểm tra dependency coupling |
| Một capability có > 2 lớp chuyển đổi dữ liệu nội bộ trước compiler | Đánh giá loại bỏ mapping dư thừa |
| Một schema mới không có producer, consumer và golden fixture | Chưa phát hành contract đó |
| Hai implementation của cùng business rule giữa adapter và controller | Đưa rule về một authoritative owner |

Nếu C vượt các ngưỡng này qua hai release liên tiếp, cần thu gọn về mức native implementation gần A cho tới khi có backend thứ hai.

---

## Gate 4 — Budget tài nguyên IPC

Đo trên chính IPC dự kiến bán cho khách hàng, với cùng workload welding và handling.

Đây là ngân sách đề xuất cho phần service/application được bổ sung.

| Chỉ số | Mục tiêu ban đầu |
|---|---:|
| RAM còn khả dụng dưới tải sản xuất | ≥ 30% |
| CPU headroom trên Non-RT cores | ≥ 30% |
| Swap hoặc major page fault trên RT path | 0 trong test |
| RT deadline miss | 0 |
| Cold boot tới trạng thái controller ready | ≤ 60 giây cho native deployment |
| Thời gian recovery sau application-service crash | ≤ 30 giây, không tự resume motion |
| Chạy offline liên tục | ≥ 72 giờ trong soak test |
| Operation bị thực thi hai lần do RPC retry | 0/10.000 fault-injection cases |

Nếu Intrinsic phải dùng thêm một application IPC hoặc GPU để giữ được budget, cần tính phần hardware và bảo trì tăng thêm vào BOM và TCO của phương án B.

---

## Gate 5 — Hard gate an toàn

Phần này cần tách khỏi các ngưỡng kinh doanh.

### Những gate đã tồn tại trong repo

`repo-core-kernel/include/robotcore/rt/RtPlatformQualification.hpp:36–38`

| Gate | Giá trị mặc định trong code |
|---|---:|
| `min_total_cycles` | 60.000 |
| `max_p99_jitter_ns` | 50.000 ns |
| `max_peak_jitter_ns` | 250.000 ns |
| `max_work_fraction` | 0,50 |
| `require_preempt_rt_host` | true |

`RtPlatformQualification.cpp:102–126` còn kiểm tra overrun, PREEMPT_RT, memory locking và RT priority.

Theo `CURRENT_STATE.md:403` và `M1_ACCEPTANCE.md`:

- Linux PREEMPT_RT, hai process, tối thiểu 60 giây idle/loaded.
- Shield 100% line và branch coverage.
- Core ≥ 85% line coverage.
- Safety Shield p99 < 50 μs theo acceptance.
- Human safety review trước hardware.

Lưu ý rằng Shield verification latency và RT cycle jitter là hai metric riêng biệt, dù cùng có ngưỡng 50 μs trong các tài liệu tương ứng.

### Gate bổ sung cho AI Teaching

| Fault injection | Kết quả bắt buộc |
|---|---|
| LLM process crash | Không phát sinh motion ngoài operation đã được phép |
| LLM yêu cầu start hoặc tự approve | Bị từ chối |
| Preview world khác execution context ngoài envelope | Bị từ chối |
| Calibration thay đổi sau approval | Approval mất hiệu lực |
| Thiếu required collision scene | Bị từ chối |
| Duplicate operation request | Không thực thi lặp |
| Executive gateway mất kết nối | Controller chuyển theo policy an toàn đã xác định |
| Mastership hết hạn | Không nhận thêm motion authority cũ |
| Daemon restart trong recovery | Không tự động chạy lại công đoạn |
| E-stop trong mọi trạng thái | Giữ nguyên quyền ưu tiên safety độc lập |

Riêng giới hạn `F058 ≤ 250 ms` đang được dự án theo dõi cần tiếp tục kiểm chứng dưới tải. Chỉ số này không được dùng thay thế yêu cầu thời gian phản ứng của hệ thống E-stop phần cứng.

---

# 10. Lộ trình thực thi mình đề xuất cho team nhỏ

## Phase 1 — Native LLM Teaching MVP

**Mục tiêu:** chứng minh giá trị sản phẩm bằng một use case hàn thực tế trong SIM.

```text
Natural Language
      ↓
Limited skill catalog
      ↓
Typed semantic proposal
      ↓
Deterministic compiler
      ↓
Existing SkillFlow
      ↓
Burst IR
      ↓
Preview / Collision / Shield
      ↓
Operator Review
      ↓
Simulation
```

Chỉ cần khoảng 3–5 skill ban đầu, ví dụ:

- `LocateWorkpiece`
- `SelectSeam`
- `FollowSeam`
- `InspectBead`
- `MoveToApprovedPose`

Không cần BT tổng quát, distributed registry hay runtime Intrinsic.

Nếu đã có kỹ sư hiểu codebase, mình ước lượng sơ bộ **4–8 engineer-weeks** cho MVP SIM giới hạn như trên, chưa tính hardware, certification và tích hợp với source PC Studio bên ngoài workspace.

## Phase 2 — Semantic World và Handling

- Object/frame identity.
- Required collision scene.
- Preview artifact.
- Resource footprints.
- Operation lifecycle.
- Object attachment.
- Pick/place và grasp verification.
- Golden fixtures cho C07/C08.
- Simulation-only recovery.

Đây là thời điểm chứng minh một skill có thể tái sử dụng giữa welding và handling.

Ước lượng sơ bộ **8–16 engineer-weeks**, tùy độ phức tạp grasp planning, simulator, gripper và dữ liệu CAD.

## Phase 3 — Optional ecosystem integration

Chỉ mở khi đạt Decision Gate 1.

Thực hiện một trong các nhánh:

- ROS 2 adapter.
- Intrinsic skill wrapper.
- ObjectWorld mapping.
- Intrinsic Executive feasibility.
- Native bounded BT nếu use case thương mại cần.

Không triển khai đồng thời toàn bộ các nhánh.

## Phase 4 — Commercial hardening

- Real hardware adapters.
- Sensor acquisition thật.
- Offline installer.
- Version pinning.
- Hardware-in-the-loop.
- Long-duration soak tests.
- RT qualification.
- Safety validation.
- Field recovery.
- Operator training.

Công việc hardware qualification nên được tiến hành song song với Phase 1–2 khi nguồn lực cho phép. Không nên chờ hoàn thiện AI platform mới bắt đầu kiểm chứng phần cứng.

---

# 11. Tại sao mình bác bỏ hai phương án còn lại?

## Bác bỏ A cho chiến lược dài hạn

A rất hấp dẫn nếu chỉ nhìn vào thời gian ra MVP.

Tuy nhiên, mục tiêu của bạn bao gồm welding, handling, learned manipulation và khả năng thương mại hóa lâu dài.

Nếu không chuẩn hóa contract ngay ở mức tối thiểu, sau này semantic skill rất dễ phụ thuộc trực tiếp vào:

- `CellSharedContext`.
- `MotionSimRunner`.
- `JobManager`.
- `nlohmann::json`.
- `ZmqIpcServer`.
- State machine riêng của từng process.

Khi cần tích hợp robot thương mại hoặc Intrinsic, chi phí tách business logic khỏi controller có thể rất lớn.

Khoản đầu tư nhỏ vào C07/C08 và lifecycle contract là hợp lý ngay từ bây giờ.

## Bác bỏ B cho giai đoạn hiện tại

B có lợi thế rõ ràng về ecosystem, nhưng hiện có bốn bất lợi lớn:

1. Bạn đã sở hữu motion kernel và execution engine đáng kể.
2. Hardware production vẫn chưa qualification đầy đủ.
3. Welding controller có nhiều semantics đặc thù khó ánh xạ sang generic robotics runtime.
4. Chưa có bằng chứng từ khách hàng hoặc benchmark cho thấy Intrinsic giảm tổng chi phí phát triển và hỗ trợ.

Dùng B ngay bây giờ sẽ buộc team giải quyết thêm platform deployment, compatibility và dual authority trong lúc những ranh giới hardware, world và industrial approval vẫn cần hoàn thiện.

Đây là phân bổ nguồn lực không thuận lợi cho một team nhỏ.

---

# 12. Quyết định cuối cùng

**Chọn C — Dual-Ready Contract.**

Nếu mình là kiến trúc sư trưởng của dự án này, mình sẽ phân loại tài sản công nghệ như sau.

| Tài sản | Chiến lược |
|---|---|
| Motion kernel | Tự sở hữu |
| Safety Shield | Tự sở hữu và kiểm chứng độc lập |
| Welding process | Tự sở hữu |
| Calibration, RTCP, multipass, seam control | IP công nghệ cốt lõi |
| Hardware integration | Tự kiểm soát thông qua driver boundary |
| Semantic Skill Contract | Tự định nghĩa, trung lập với ecosystem |
| World Snapshot Contract | Tự kiểm soát |
| LLM model | Có thể thay thế |
| VLA model | Có thể thay thế qua approved policy interface |
| BT framework | Chọn sau khi có use case |
| Intrinsic Core | Optional ecosystem và integration target |
| ROS 2 | Optional integration target |
| k3s | Optional infrastructure |

Sản phẩm thương mại nên giữ được cấu trúc sau:

```text
            Replaceable Intelligence
          LLM / VLM / VLA / External AI
                       │
            Stable Semantic Contracts
                    C07 / C08
                       │
          Proprietary Industrial Execution
        Welding / Handling / Motion / Safety
                       │
              Qualified Hardware
```

**Lợi thế cạnh tranh của bạn nằm ở khả năng biến một yêu cầu công nghệ thành operation robot có thể kiểm chứng, thực thi và phục hồi an toàn.** LLM, Intrinsic và ROS 2 đều có thể trở thành những công cụ phục vụ năng lực đó.

Ưu tiên đầu tư tiếp theo của mình sẽ là **`AI-TEACH-01` kết hợp một phiên bản C08 tối thiểu, simulation-only, có approval và verification artifact rõ ràng**. Chưa cần triển khai Intrinsic runtime.

---

*Phạm vi khảo sát: read-only. Đã đối chiếu bản assessment, module map, ADR, CMake, HMI project files, runtime source, IPC, safety policy, VLA và test evidence hiện có. Thông tin Intrinsic sử dụng các dữ kiện bạn cung cấp. Chưa benchmark trực tiếp Intrinsic trên IPC mục tiêu. Các điểm số, engineer-weeks và Decision Gates bổ sung là đề xuất đánh giá, chưa phải số liệu đo thực tế. Không tạo hoặc sửa file, không build, không chạy hardware. Giữ nguyên `PENDING_LINUX_HW`, `hardware_validated=false`, `live_arc_execution_authorized=false`.*

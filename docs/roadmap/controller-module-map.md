# Controller module map — ownership, dependencies và IP
Trạng thái: PROPOSED_BOUNDARIES — ROADMAP-01/BOUNDARIES; giữ accepted ADR, không thay contract hoặc safety authority.
Last updated: 2026-11-22

Entry point: [execution roadmap](controller-execution-roadmap.md); [feature map](controller-feature-map.md) chứa stable F* và sources S01..S17. Logical modules dưới đây không đồng nghĩa18 repo/process/service mới. Giữ repo split theo ADR-003; chỉ tách process khi cần RT isolation, dependency/crash isolation hoặc access boundary có bằng chứng.

## Physical allocation — STRUCT-01
[Structure entry](../../repo-docs/structure/README.md), [physical tree](../../repo-docs/structure/module-layout.md), [ownership manifest](../../repo-docs/structure/modules.json) và [four walkthroughs](../../repo-docs/structure/boundary-walkthroughs.md) hiện thực hóa bản đồ này bằng README trong các thư mục có sẵn.87 feature IDs/18 owners giữ nguyên; không tạo API/classes/build targets hoặc thêm repo.

CURRENT: core loader/FK/Jacobian/Shield/RtCycle + simulator baseline; trajectory/app/perception là placeholder. TARGET: dependencies/capabilities dưới đây là phân bổ để thiết kế, không xác nhận interface đã có. HMI repo và canonical world/frame authority vẫn OPEN. Ba README core được user duyệt ngoại lệ review một lần, independent review + strict gate; audit pending được giữ nguyên. Không thay review requirement cho future math/safety/core code. SDK/source-access/standalone handoff cần consumer/artifact/ACL evidence sau này.

## Module ownership và minimum handoff
| ID | Trách nhiệm / Scope OUT | Repo/owner/access | Boundary và dependency dự kiến | Mock / acceptance bàn giao |
|---|---|---|---|---|
| M-CON | Versioned ABI/schema/types; OUT core algorithms | repo-contracts; mọi consumer được đọc | C01..C08 theo maturity; không import implementation repo | Layout/version-negative fixtures, producer-consumer pins |
| M-KIN | FK/IK/Jacobian/model math; OUT UI/job/driver | repo-core-kernel; owner-only source | Immutable validated model/types; public declarations, algorithms src; config loader không là dependency của solver | Independent goldens/roundtrip, unsupported geometry explicit |
| M-SAFE | Deterministic final command verification; OUT planner/UI/AI decision override | repo-core-kernel; owner-only, human safety review theo gate | C01 and safety config/input declarations; trusted feedback/process inputs; no dependency on UI/app/perception | Violation/property/fuzz/coverage/timing regressions; no bypass hooks |
| M-CFG | Non-RT load/validate/snapshot RobotPackage; OUT changing live RT state | repo-core-kernel; owner-only implementation, allowlisted config assets for consumer | M-KIN model + M-SAFE config types; SafetyConfig extraction reduces header coupling, not safety checks | Invalid/unsupported/unchanged-output tests, immutable snapshot publish |
| M-TRJ | Profiles/interpolation/coordinated motion; OUT welding recipe/driver access | repo-core-kernel; owner-only source | M-KIN for Cartesian realization when needed, C01 fixed samples; Non-RT construction/RT sampling explicit | Endpoint/v/a/j/continuity oracle; allocation tests on actual RT path |
| M-RT | Cycle/freshness/Shield ordering and publication; OUT JSON/file/network/pointcloud | repo-core-kernel; owner-only source | M-SAFE + C01; trajectory sampling added only in reviewed unit; no direct external command authority | Stale/replay/estop/fault tests; Linux timing remains separate |
| M-HW | Simulator, drive/fieldbus/IO adapters and trusted feedback; OUT IK/job policy | repo-hardware; team HW source, no core algorithms | C01; HAL extension is future capability boundary, not new universal driver now | Simulator/fault conformance, real watchdog/STO/stop commissioning separate |
| M-HMI | Presentation/jog/teach/job/calibration screens; OUT solver/servo authority | Existing old UI reference; destination repo OPEN, team UI only relevant source | C02 with mock; DTO/config assets only, no native core implementation dependency | Build without core SDK when UI is IPC-only; disconnect/stale UX tests |
| M-APP | Non-RT orchestration/state/job routing; OUT containing all math/device/perception algorithms | repo-controller-app; team SW approved source | Depends on capabilities/public SDK and C02/C05, not core src; collaborators injected through ports | Job state-machine/mock integration; component replacement without facade-wide edits |
| M-WELD | Recipe/arc sequence/weave semantics/process coordination; OUT generic IK/RT safety implementation | repo-controller-app, separate logical module; team SW | Typed motion/process ports + C06 input; requested/measured values separate | Arc loss/pause/abort/speed propagation, no direct drive sink |
| M-PLAN | Offline constraints/path/branch/collision preflight; OUT final servo safety or perception inference | repo-controller-app; approved planning source, proprietary parts scoped separately | M-KIN/M-TRJ public SDK + M-WORLD snapshot + contracts; scene timestamp/versions | Feasible/infeasible scenes, stale world, independent collision/reference fixtures |
| M-WORLD | Scene/frame/robot-tool-fixture-sensor snapshots; OUT rendering engine/RT transport | Initial scene module repo-perception-ai per direction; canonical frame/snapshot ownership OPEN | C07 proposal; immutable snapshots to planning/sim, explicit authority for calibrated frames | Frame/time/units/version consistency; shared-world contracts before multi-robot |
| M-PER | Camera/pose/seam inference adapters; OUT direct servo commands | repo-perception-ai; team AI approved source; private policy/weights only by access policy | C07 proposals + M-WORLD snapshots; runtime/GPU dependency isolated from RT | Recorded fixtures, ground truth, inference timeout/crash/manual fallback |
| M-ADAPT | CypWeld/CAD/backend/ROS2/Intrinsic anti-corruption adapters; OUT absorbing upstream algorithms into controller | repo-controller-app adapters; vendor-heavy worker only if justified | C02/C06/C07/C08 as needed; map units/frames/versions at edge | Golden import/export, invalid/version negatives, backend mock and isolation tests |
| M-DATA | Bounded logging/session/query/retention; OUT blocking RT, silently claiming missing sensor data | repo-controller-app; team SW/data with customer-data permissions | Versioned records/events, monotonic timestamps; RT ringbuffer→Non-RT sink | Backpressure/disk-full/sync/corruption tests; safety-event retention |
| M-EXEC | Future reusable skill lifecycle/capability dispatch; OUT arbitrary script authority or replacing Shield | Initially logical module in repo-controller-app; repository choice later | C08 proposal, typed capabilities not direct actuator calls | Cancel/deadline/preconditions/recovery, module-only mock tests |
| M-SDK | Producer packaging/dependency/version/artifact manifests; OUT new runtime framework | Owner-only core producer; public headers/contracts/binary to approved consumer | C04, installed contracts/dependencies, approved toolchain/CRT; no source/history/debug leakage by default | Relocated SDK-only build/link/run, artifact review, no-core CI |
| M-OPS | Build/release/commissioning/monitoring operations; OUT deployment authority without grant | Each repo CI/release, approved operators; documentation here only | Versioned manifests and evidence; no implicit new CI/security tooling edits | Supported target matrix, acceptance evidence, rollback/update tests when authorized |

## Dependency direction — enforce in implementation, not by folder names
Observed current source: loader includes KinematicsTypes and SafetyShield; RtCycle includes Shield; kernel links contracts/Eigen PUBLIC; app/perception are skeletons. The target graph below is an allocation proposal; it does not claim interfaces/services exist.

```mermaid
flowchart LR
    HMI[M-HMI] --> CON[M-CON]
    APP[M-APP] --> CON
    APP --> CFG[M-CFG]
    APP --> KIN[M-KIN]
    APP --> TRJ[M-TRJ]
    APP --> PLAN[M-PLAN]
    APP --> WELD[M-WELD]
    APP --> DATA[M-DATA]
    APP --> EXEC[M-EXEC]
    APP --> ADAPT[M-ADAPT]
    PLAN --> WORLD[M-WORLD]
    PLAN --> KIN
    PLAN --> TRJ
    PER[M-PER] --> WORLD
    PER --> CON
    WORLD --> CON
    WELD --> CON
    DATA --> CON
    EXEC --> CON
    ADAPT --> CON
    CFG --> KIN
    CFG --> SAFE[M-SAFE]
    TRJ --> KIN
    KIN --> CON
    SAFE --> CON
    RT[M-RT] --> SAFE
    RT --> CON
    HW[M-HW] --> CON
    SDK[M-SDK] --> CFG
    SDK --> RT
    SDK --> TRJ
    OPS[M-OPS] --> SDK
```

Arrows mean source/package dependencies on approved interfaces, not a real-time call schedule. CFG→SAFE means public config types, not loader calling a mutable live Shield. SDK/OPS arrows are delivery dependencies, not runtime orchestration. Command/feedback naturally form a runtime loop through C01 but must not create cyclic source imports. No KIN/SAFE/RT→APP/HMI/PER import is allowed; hardware driver source is not needed by SDK consumer.
APP routes state/workflow; math stays KIN/TRJ, weld process WELD, inference PER, storage DATA. Avoid one interface exposing all internals; add only capabilities required by the chosen vertical slice.

## Boundary catalogue — current vs target
| ID | Current evidence / proposed interface | Compatibility and authority |
|---|---|---|
| C01 | ABI1/package0.1.0 C POD, one command/cycle and feedback; ADR-006 current | Magic/version/size exact; reserved zero; q rad/qd rad/s, seam offset mm/rad reserved. Fields cannot be appended under unchanged ABI. Core→simulator command, simulator→core trusted feedback current; app→core planning is separate future integration. |
| C02 | ipc/1.0 document target; old JSON/ZeroMQ seam differs | Old type/id/UTC timestamp vs target schema_version/correlation_id/monotonic semantics require versioned adapter. No implicit old→new compatibility. UI sender cannot clear E-stop/fault. |
| C03 | Current RobotPackage C++ Non-RT init API, validated6R Standard-DH | std::string/vector allowed here; not RT serialized payload or cross-compiler ABI guarantee. Unit conversion at init, freeze model/config before cycle. |
| C04 | Current native C++ declarations/static library; SDK package acceptance missing | Pin compiler/STL/CRT/arch/build/dependency versions. SafetyConfig extraction preserves same-toolchain layout; it does not hide every public class layout. Opaque/C facade would be separate ADR/review work if needed. |
| C05 | Non-RT trajectory/batch loading target, FlatBuffers historically proposed | Separate future schema/review; never replace C01 with batch JSON/FlatBuffers. Do not claim old M1 F2/F4 acceptance complete. |
| C06 | Robot-independent WeldJob/SeamJob proposed upstream contract | Preserve provenance/revision/review/units/frame/TCP; exact schema and controller acceptance OPEN. PowerMill/Mach3 is feasibility work, not current backend. |
| C07 | Future perception/world snapshots/capability interfaces | Must define canonical frame/time/version/source and stale handling; no invented schema implementation or model selection here. Never raw camera/pointcloud in C01. |
| C08 | Future skills/runtime/ROS2/Intrinsic adapter interfaces | Lifecycle/preconditions/cancel/results and pinned ecosystem versions first; no native compatibility claim. Skill may request capability, cannot override Shield or command drives directly. |

## Intrinsic path — NOW/NEXT/LATER
Reference: [pinned official README](https://github.com/intrinsic-ai/intrinsic-core/blob/c356226664fd9d9e884ee5f6b9e47ea5750949f0/README.md); [retrieval/hash metadata](../../debug_output/ROADMAP-01/intrinsic-reference.json). README describes capabilities, not proof of our implementation or compatibility.

| Area | NOW: protect extension point | NEXT: evidence-driven growth | LATER: only after concrete need |
|---|---|---|---|
| HAL/hardware independence | C01/trusted feedback, no device names in kinematics | Real driver vs simulator conformance and capability inventory | Generic HAL only after second supported backend; no instant arbitrary robot support |
| Skills/execution runtime | Explicit job lifecycle/ports, welding separated from generic motion | One reusable non-weld-specific operation with cancel/recovery | Skill registry/composition/Intrinsic integration after capability/lifecycle contracts |
| World model/digital twin | Immutable robot/config/frame provenance, simulator fidelity limits | Calibrated scene snapshot shared by planner/sim | Dynamic world/digital twin/multi-robot; do not build full engine now |
| Perception/planning | Separate process and versioned output boundary | Recorded pose/seam fixture feeding preflight | Live perception/inference pipelines; models chosen by measured use-case |
| ROS2/Intrinsic ecosystem | Keep core independent of middleware and container platform | Read-only pinned API/license/platform feasibility at integration trigger | Adapter conformance or selective reuse; no wholesale CMake→Bazel/C++17→20/k3s migration |

Reuse modes must be explicit: architectural inspiration; selective library reuse with license/toolchain review; external adapter; native runtime integration. These are different commitments. Current roadmap approves investigating the direction, not porting all Intrinsic modules. Their README exposes machine-tending reference direction; our first product remains welding.

## Outsource acceptance packages
| Recipient | May receive | Must not require | Proof before handoff |
|---|---|---|---|
| UI contractor | UI source, C02 DTO/mock, allowlisted robot/tool assets and UX fixtures | Core binary/source/history/read token when IPC-only | Clean UI consumer build/tests with no core checkout; versioned mock behavior |
| Controller/welding contractor | Scoped APP/WELD modules, public SDK, contracts, simulator endpoint/mock | KIN/SAFE/RT implementation and producer CI access | SDK-only build/link; job/process tests; boundary/artifact allowlist |
| Perception contractor | Camera/pose module, approved data/model assets and C07 mock | Drive authority, private policy/weights without explicit access | Replay fixture tests, timeout/crash isolation, no safety override |
| Hardware contractor | HW source/drive specs, C01, simulator/conformance fixtures | IK/trajectory/Shield source | Driver contract/fault tests, human-reviewed commissioning boundary |

Repo access, CI identities, caches/releases, PDB/debug/source maps, embedded paths and license notices must be checked on actual artifacts. Binary delivery reduces source exposure but cannot guarantee resistance to reverse engineering. No ACL/security tooling is changed by ROADMAP-01.

## Open decisions and anti-God-project checks
- HMI destination repository, world/frame authority, program language, supported native toolchain/runtime and exact future capability schemas remain OPEN; choose per next implementation scope.
- Existing product core is STATIC; keep that baseline until a justified review unit changes it. SDK packaging is not a mandate to expose more API or add new infrastructure.
- Each module must build/test with only its declared interfaces/dependencies and scoped mocks. A change to one feature must not require reading the entire controller façade or shipping core implementation.
- Architecture tests should check dependency direction and consumer artifacts; do not confuse a no-cycle source graph with safety, RT or IP certification.
- No source, contract, thresholds, accepted ADR or governance changes were performed for this proposal; new safety/security decisions require their own appropriate review units.

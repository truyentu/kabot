# Physical module layout
Trạng thái: STRUCT-01 — PROPOSED_ALLOCATION_WITH_CURRENT_INVENTORY
Last updated: 2026-11-22

Ba README core đã có theo ngoại lệ tài liệu một lần được user duyệt; independent review/strict gate là điều kiện bàn giao. Wrapper CORE vẫn REVIEW_PENDING, không đổi thành Claude PASS. Cây này phân biệt hiện trạng với chỗ giữ trước khi triển khai. Không thêm process, framework, class hoặc dependency. Đường dẫn manifest tính từ workspace root; bảng dưới liên kết sang các repo trong cùng workspace.

```text
workspace/
├── repo-contracts/          [current] include/robotcontracts + tests; C01 ABI1
├── repo-core-kernel/       [owner-only source]
│   ├── include/robotcore/  [current] public declarations, no algorithms
│   ├── src/
│   │   ├── config/        [current] Non-RT loader6R
│   │   ├── kinematics/    [current] FK/Jacobian; IK not implemented here
│   │   ├── safety/        [current] Shield
│   │   ├── rt/            [current] Prepare/freshness/publication
│   │   ├── trajectory/    [reserved + README] M-TRJ
│   │   ├── frames/        [reserved] no canonical world ownership implied
│   │   └── external_axis/ [reserved] ABI11 slots ≠ supported11-axis robot
│   └── tests/             [current8 cpp + README] future tests
├── repo-controller-app/    [README placeholders; no implementation]
│   ├── src/{ipc,jobs,planning,welding,dataplane,adapters}/README.md
│   └── tests/README.md
├── repo-perception-ai/     [README placeholders; no implementation/model]
│   ├── src/{camera_drivers,pose_est,scene_graph,policy}/README.md
│   └── tests/README.md
├── repo-hardware/          [current] simulator/src/tests; real fieldbus pending
└── repo-docs/structure/    [this task] allocation + walkthroughs + manifest
HMI destination: OPEN; old UI is reference, no new UI repo created.
```

## Phân bổ 18 module

| Module | Paths / status | Owner, access và handoff |
|---|---|---|
| M-CON | [repo-contracts/include/robotcontracts](../../repo-contracts/include/robotcontracts), [repo-contracts/tests](../../repo-contracts/tests); IMPLEMENTED_ABI1_FUTURE_SCHEMAS_OPEN | repo-contracts; mọi consumer được đọc; Layout/version-negative fixtures, producer-consumer pins |
| M-KIN | [repo-core-kernel/src/kinematics](../../repo-core-kernel/src/kinematics), [repo-core-kernel/include/robotcore/kinematics](../../repo-core-kernel/include/robotcore/kinematics); PARTIAL_FK_JACOBIAN_6R_IK_OPEN | repo-core-kernel; owner-only source; Independent goldens/roundtrip, unsupported geometry explicit |
| M-SAFE | [repo-core-kernel/src/safety](../../repo-core-kernel/src/safety), [repo-core-kernel/include/robotcore/safety](../../repo-core-kernel/include/robotcore/safety); IMPLEMENTED_SIMULATION_BASELINE_HW_PENDING | repo-core-kernel; owner-only, human safety review theo gate; Violation/property/fuzz/coverage/timing regressions; no bypass hooks |
| M-CFG | [repo-core-kernel/src/config](../../repo-core-kernel/src/config), [repo-core-kernel/include/robotcore/config](../../repo-core-kernel/include/robotcore/config); IMPLEMENTED_NON_RT_6R_DEBTS_OPEN | repo-core-kernel; owner-only implementation, allowlisted config assets for consumer; Invalid/unsupported/unchanged-output tests, immutable snapshot publish |
| M-TRJ | [repo-core-kernel/src/trajectory](../../repo-core-kernel/src/trajectory), [repo-core-kernel/src/external_axis](../../repo-core-kernel/src/external_axis); RESERVED_NO_IMPLEMENTATION | repo-core-kernel; owner-only source; Endpoint/v/a/j/continuity oracle; allocation tests on actual RT path |
| M-RT | [repo-core-kernel/src/rt](../../repo-core-kernel/src/rt), [repo-core-kernel/include/robotcore/rt](../../repo-core-kernel/include/robotcore/rt); IMPLEMENTED_PREPARE_SIMULATION_LINUX_PENDING | repo-core-kernel; owner-only source; Stale/replay/estop/fault tests; Linux timing remains separate |
| M-HW | [repo-hardware/src](../../repo-hardware/src), [repo-hardware/simulation](../../repo-hardware/simulation), [repo-hardware/ethercat](../../repo-hardware/ethercat), [repo-hardware/firmware](../../repo-hardware/firmware); PARTIAL_SIMULATOR_REAL_DRIVES_PENDING | repo-hardware; team HW source, no core algorithms; Simulator/fault conformance, real watchdog/STO/stop commissioning separate |
| M-HMI | OPEN — chưa tạo repo/path HMI; DESTINATION_OPEN_OLD_UI_REFERENCE_ONLY | Existing old UI reference; destination repo OPEN, team UI only relevant source; Build without core SDK when UI is IPC-only; disconnect/stale UX tests |
| M-APP | [repo-controller-app/src/ipc](../../repo-controller-app/src/ipc), [repo-controller-app/src/jobs](../../repo-controller-app/src/jobs); README_PLACEHOLDER_NO_IMPLEMENTATION | repo-controller-app; team SW approved source; Job state-machine/mock integration; component replacement without facade-wide edits |
| M-WELD | [repo-controller-app/src/welding](../../repo-controller-app/src/welding); README_PLACEHOLDER_NO_IMPLEMENTATION | repo-controller-app, separate logical module; team SW; Arc loss/pause/abort/speed propagation, no direct drive sink |
| M-PLAN | [repo-controller-app/src/planning](../../repo-controller-app/src/planning); README_PLACEHOLDER_NO_IMPLEMENTATION | repo-controller-app; approved planning source, proprietary parts scoped separately; Feasible/infeasible scenes, stale world, independent collision/reference fixtures |
| M-WORLD | [repo-perception-ai/src/scene_graph](../../repo-perception-ai/src/scene_graph); README_RESERVATION_CANONICAL_AUTHORITY_OPEN | Initial scene module repo-perception-ai per direction; canonical frame/snapshot ownership OPEN; Frame/time/units/version consistency; shared-world contracts before multi-robot |
| M-PER | [repo-perception-ai/src/camera_drivers](../../repo-perception-ai/src/camera_drivers), [repo-perception-ai/src/pose_est](../../repo-perception-ai/src/pose_est), [repo-perception-ai/src/policy](../../repo-perception-ai/src/policy); README_PLACEHOLDER_NO_MODELS_SELECTED | repo-perception-ai; team AI approved source; private policy/weights only by access policy; Recorded fixtures, ground truth, inference timeout/crash/manual fallback |
| M-ADAPT | [repo-controller-app/src/adapters](../../repo-controller-app/src/adapters); README_PLACEHOLDER_NO_INTEGRATION | repo-controller-app adapters; vendor-heavy worker only if justified; Golden import/export, invalid/version negatives, backend mock and isolation tests |
| M-DATA | [repo-controller-app/src/dataplane](../../repo-controller-app/src/dataplane); README_PLACEHOLDER_NO_RECORDING | repo-controller-app; team SW/data with customer-data permissions; Backpressure/disk-full/sync/corruption tests; safety-event retention |
| M-EXEC | [repo-controller-app/src/jobs](../../repo-controller-app/src/jobs); LOGICAL_RESERVATION_NO_SKILL_ENGINE | Initially logical module in repo-controller-app; repository choice later; Cancel/deadline/preconditions/recovery, module-only mock tests |
| M-SDK | [repo-core-kernel/CMakeLists.txt](../../repo-core-kernel/CMakeLists.txt), [repo-contracts/CMakeLists.txt](../../repo-contracts/CMakeLists.txt), [repo-core-kernel/tests](../../repo-core-kernel/tests); PARTIAL_INSTALL_EXPORT_CONSUMER_PROOF_MISSING | Owner-only core producer; public headers/contracts/binary to approved consumer; Relocated SDK-only build/link/run, artifact review, no-core CI |
| M-OPS | [repo-docs/ops](../../repo-docs/ops), [repo-core-kernel/.github](../../repo-core-kernel/.github), [repo-hardware/CMakeLists.txt](../../repo-hardware/CMakeLists.txt); PARTIAL_LOCAL_WINDOWS_REMOTE_LINUX_HW_PENDING | Each repo CI/release, approved operators; documentation here only; Supported target matrix, acceptance evidence, rollback/update tests when authorized |

## Dependency và state ownership
M-CON là lá interface. KIN/SAFE/RT không import APP/HMI/PER; CFG chỉ load/validate ở Non-RT, solver nhận validated snapshot. M-TRJ chuẩn bị profile ngoài RT, sampling RT chỉ sau chứng minh call graph/fixed storage. M-RT giữ freshness và Shield ordering; M-HW sở hữu trusted feedback. App giữ lifecycle/correlation, weld giữ recipe/arc state, data giữ recording; không đưa mọi domain vào RobotController mới.

M-PLAN nhận world snapshot bất biến và gọi math qua public SDK. M-PER tạo quan sát/proposal; không là safety authority. M-WORLD scene_graph hiện chỉ là reservation: ai được publish calibrated frame/canonical snapshot còn OPEN. M-EXEC là lifecycle reservation trong jobs, không tạo engine mới. SDK/OPS edges là dependency giao hàng, không runtime cycle. Dependency graph chính xác ở modules.json và module map; signal command/feedback loop không phải cyclic source imports.

Thay module chỉ dùng interface/mocks đã declare. Mọi dependency thư viện ở README là candidate, chưa chọn/cài/link. Không nâng toolchain theo Intrinsic; HAL mở sau backend thứ hai, skill sau lifecycle cần reuse, world model sau snapshot use-case, ecosystem qua adapter có pin/license/conformance riêng.

## Test locations và handoff trước khi thuê ngoài
Current core tests nằm tests/test_*.cpp; contracts/tests và hardware/tests giữ nguyên. Future characterization/goldens sẽ được cấp scope trong core/tests; app/tests cho job/process/adapter/data mocks; perception/tests cho recorded fixture/frame/stale/timeout tests. Tên tests/fixtures, tests/characterization, tests/consumer ở các README là vị trí đề xuất, chưa tạo tests giả hoặc kết quả PASS.

Handoff mỗi module phải có scope IN/OUT, versioned inputs/outputs với units/frame/time, dependency allowlist, fixture license/provenance, negative cases và kết quả build/test không cần source core. UI chỉ IPC không cần SDK core. Team app nhận public headers/contracts/binary đã xét artifact; team AI chỉ data/model được phép; team HW nhận C01 và driver fixtures. Repo split chưa chứng minh ACL/artifact/source protection; M2-DEBT-03 và SURVEY-DEBT-01 chưa đóng.

## Evidence / điểm cần chốt
[Source metadata](../../debug_output/STRUCT-01/source-evidence.json) chốt hash và line ranges cho mẫu source cũ/mới. [Walkthroughs](boundary-walkthroughs.md) chỉ ra chỗ nối thiếu. Khảo sát tĩnh không chứng nhận motion, safety, RT hay IP; old project có thể thay đổi sau sampling. Không sửa survey cũ hoặc claim mọi feature đã khảo sát exhaustive.

OPEN trước implementation tương ứng: HMI repo; mode/language policy; world/frame authority; app→core trajectory loading C05; toolchain/CRT và SDK dependency closure; weld process/motion handshake; jog deadman/timeout policy. Giữ 6 debt cũ và Linux/HW pending. Characterization tiếp theo chốt input/expected/failure behavior, sau đó mới quyết định KEEP/ADAPT/BUILD/DEFER trong unit được duyệt.

# Controller feature map — stable IDs và nguồn yêu cầu
Trạng thái: PROPOSED_PRODUCT_TARGETS — ROADMAP-01/FEATURES; approved documentation scope, chưa cấp quyền triển khai feature.
Last updated: 2026-11-21

Entry point: [execution roadmap](controller-execution-roadmap.md). [Module map](controller-module-map.md) định nghĩa M-*; E0..E7 là outcome milestones, không phải các task M2-01..03. CURRENT_STATE.md vẫn là sổ tiến độ chuẩn.

## Cách đọc và mức bằng chứng
- TARGET: mục tiêu có trong tài liệu/hội thoại; không tự là approval triển khai. CANDIDATE: chỉ thấy tài sản/ý tưởng cần đánh giá. OPEN: thiếu quyết định/spec/evidence. Maturity này độc lập với mức implementation.
- KEEP = giữ phần đã kiểm chứng; ADAPT = giữ hành vi nhưng sửa boundary/config; BUILD = năng lực mới; DEFER = chờ dependency/use-case. Đây là disposition đề xuất, không phải quyền sửa code.
- N = baseline mới có source/prior evidence, không chạy lại tests trong ROADMAP-01. O = sampled source cũ theo SURVEY-01, không runtime certification. GAP = chưa có implementation/evidence trong phạm vi khảo sát; không khẳng định không tồn tại ở mọi nơi.
- Evidence Axx/Nxx và source hash được giữ tại S07; statements từ roadmap cũ không thay thế evidence đó. Mọi acceptance trong bảng là tiêu chí tương lai, không test PASS của batch tài liệu.

## Sources/provenance
| Ref | Nguồn và giới hạn |
|---|---|
| S01 | [Strategic roadmap](../../repo-docs/roadmap/ROADMAP.md): Proposed M1..M7; ngày cũ là dự kiến, không tiến độ. |
| S02 | [M1 plan](../../repo-docs/roadmap/M1_core_data_plane/M1_PLAN.md) và [task inventory](../../repo-docs/roadmap/M1_core_data_plane/M1_TASKS.md): mục tiêu lịch sử, một số transport/status đã superseded. |
| S03 | [ADR-005](../../repo-docs/decisions/ADR-005-ik-generic-from-start.md): accepted config/solver-selection direction; không universal closed-form guarantee. |
| S04 | [IPC contract document](../../repo-docs/architecture/IPC_CONTRACTS.md): danh mục jog/job/teach/config/calibration/homing/welding/external axes; declaration không là integration proof. |
| S05 | [Safety model](../../repo-docs/architecture/SAFETY_MODEL.md), [ADR-004](../../repo-docs/decisions/ADR-004-safety-shield.md): current simulation constraints và safety targets; chưa hardware acceptance. |
| S06 | [Data model](../../repo-docs/architecture/DATA_MODEL.md): multimodal data/flywheel/retention targets. |
| S07 | [Assets survey](../surveys/controller-assets.md), [source metadata](../../debug_output/SURVEY-01/assets-evidence.json): old/new sampling, lexical registration, Axx/Nxx ranges. |
| S08 | [SDK/module survey](../surveys/controller-module-sdk.md), [source metadata](../../debug_output/SURVEY-01/sdk-evidence.json): packaging/IP/IPC findings; chưa release/ACL audit. |
| S09 | [ADR-003](../../repo-docs/decisions/ADR-003-repo-split.md), [architecture](../../repo-docs/architecture/ARCHITECTURE.md): repo/IP/dependency direction; architecture §7 là snapshot cũ, ưu tiên S11 cho trạng thái mới. |
| S10 | [CypWeld handoff](../../repo-docs/reference/CYPWELD_INTEGRATION.md): PROPOSED upstream/adapter direction; không OEM algorithm hoặc Mach3 compatibility proof. |
| S11 | [CURRENT_STATE](../../CURRENT_STATE.md), [DEBT](../../DEBT.md): committed-local Windows evidence và nợ còn mở; không milestone acceptance. |
| S12 | [ABI v1](../../repo-contracts/include/robotcontracts/abi_rt_v1.h), [ADR-006](../../repo-docs/decisions/ADR-006-hard-rt-pod-v1.md), [process model](../../repo-docs/architecture/PROCESS_MODEL.md): RT fixed POD; supersedes old FlatBuffers-in-RT/futex assumptions. |
| S13 | [Intrinsic reference metadata](../../debug_output/ROADMAP-01/intrinsic-reference.json): official README pinned commit c356226664fd9d9e884ee5f6b9e47ea5750949f0; declared capabilities only. |
| S14 | Hội thoại hiện có: user nhấn mạnh old-code understanding, lean/modules/outsource/IP, autonomous bounded batches và xác nhận hướng Intrinsic. ROADMAP-01 scope approval không nghiệm thu mọi target. Lịch sử ngoài transcript/tài liệu là UNKNOWN. |
| S15 | [Public loader](../../repo-core-kernel/include/robotcore/config/RobotPackageLoader.hpp), [FK](../../repo-core-kernel/include/robotcore/kinematics/ForwardKinematics.hpp), [Jacobian](../../repo-core-kernel/include/robotcore/kinematics/GeometricJacobian.hpp): đúng6 revolute Standard-DH; Non-RT init; no safety authorization from FK. |
| S16 | [RtCycle API](../../repo-core-kernel/include/robotcore/rt/RtCycle.hpp), [simulated-loop source tests](../../repo-core-kernel/tests/test_simulated_loop.cpp): command preparation/Shield and simulator baseline; tests không chạy trong batch này. |
| S17 | [Deploy draft](../../repo-docs/ops/DEPLOY.md), [data collection playbook](../../repo-docs/ops/DATA_COLLECTION_PLAYBOOK.md): future commissioning/collection procedures, không chứng nhận safety hoặc timing. |

## G01 — Robot model/config
| ID | Hành vi / maturity + nguồn | Old → new evidence; disposition / gap | Module | Milestone | Acceptance đích |
|---|---|---|---|---|---|
| F001 | Load/validate RobotPackage — TARGET S02,S15 | O config không quyết định hết solver; N loader6R; KEEP+ADAPT schema theo capability | M-CFG | E0 | Invalid/missing/unsupported config reject, output unchanged |
| F002 | Chọn model/catalog robot — TARGET S04 | O IPC assets; N app skeleton; ADAPT | M-APP | E2 | Chọn model chỉ publish config đã validate khi cycle stopped |
| F003 | Thêm robot bằng config trong geometry được hỗ trợ — TARGET S03 | O MA2010 hardcode; N chỉ6R Standard-DH; ADAPT, không hứa mọi robot | M-KIN | E1 | Hai compatible fixtures độc lập; unsupported geometry báo rõ |
| F004 | DH/URDF, units/sign/frame nhất quán — TARGET S02,S03 | O DH/URDF references; N Standard-DH only; ADAPT, Modified-DH OPEN | M-KIN | E1 | Reference FK/sign/TCP; convention mismatch reject |
| F005 | Home/workspace/reachability policy — OPEN S11 | N M2-DEBT-01 OPEN; ADAPT sau policy | M-CFG | E1 | Home boundary/overflow tests; AABB không chứng minh full reachable set |

## G02 — Kinematics
| ID | Hành vi / maturity + nguồn | Old → new evidence; disposition / gap | Module | Milestone | Acceptance đích |
|---|---|---|---|---|---|
| F006 | FK base→TCP — TARGET S15 | O oracle candidates; N FK committed-local; KEEP | M-KIN | E0 | Independent goldens, units/rotation/sign và unchanged output |
| F007 | Geometric Jacobian — TARGET S11,S15 | N M2-03 source/evidence; KEEP | M-KIN | E0 | Independent/finite-difference checks, overflow reject; không safety verdict |
| F008 | Analytical IK cho compatible geometry — TARGET S03,S07 | O hardcode/frame coupling; N GAP; ADAPT | M-KIN | E1 | FK↔IK oracle, reachability/branches, validated config |
| F009 | Numerical IK fallback/solver selection — TARGET S03 | O KDL I/O/dynamic solve; N GAP; ADAPT ngoài RT trước | M-KIN | E1 | Residual/timeout/failure explicit; RT readiness đo riêng |
| F010 | Continuous-process IK, tool-Z freedom — TARGET S03 | O candidate interfaces; N GAP; ADAPT/BUILD | M-KIN | E1 | Continuity and orientation tolerance theo weld-use-case đã chốt |
| F011 | Rigid6DoF + multi-branch selection — TARGET S03 | O computeAllIK API; N GAP; ADAPT | M-KIN | E1 | Valid distinct solutions theo geometry, seed/config flags; không hứa luôn8 |
| F012 | Singularity/branch/unreachable diagnostics — TARGET S03,S05 | N Shield singularity checks; generic IK GAP; ADAPT | M-KIN | E1 | Nonfinite/unreachable reject, branch continuity và diagnostic tests |

## G03 — Motion/trajectory
| ID | Hành vi / maturity + nguồn | Old → new evidence; disposition / gap | Module | Milestone | Acceptance đích |
|---|---|---|---|---|---|
| F013 | Joint PTP/coordinated axes — TARGET S02,S07 | O golden/callback candidates; N trajectory GAP; ADAPT | M-TRJ | E1 | Synchronized endpoints and limit checks, independent oracle |
| F014 | Cartesian LIN — TARGET S02,S07 | O golden/test-only interpolator; N GAP; ADAPT | M-TRJ | E1 | Straight TCP geometry, orientation/IK continuity, short moves |
| F015 | Cartesian CIRC — TARGET S02,S07 | O candidates; N GAP; ADAPT | M-TRJ | E1 | Arc geometry/collinear rejection and orientation policy |
| F016 | Jerk-limited Double-S profile — TARGET S02,S07 | O production source+registered test; N GAP; ADAPT | M-TRJ | E1 | Endpoint/phase continuity and v/a/j bounds incl reverse/zero/short |
| F017 | Continuous path/blend/APO/lookahead — TARGET S02,S07 | O mixed production/test-only assets; N GAP; ADAPT sau primitive | M-TRJ | E1 | Blend deviation/limit/orientation bounds và multi-segment tests |
| F018 | Speed override/hold/stop semantics — TARGET S07,S12,S16 | N RtCycle HOLD prep; trajectory behavior GAP; ADAPT | M-RT | E1 | No discontinuity beyond policy; rejected/freshness paths giữ fail-closed |
| F019 | Non-RT planning/RT sampling separation — TARGET S09,S12 | O executor mutex/sleep; N RtCycle fixed path; BUILD+KEEP | M-TRJ | E1 | Preallocated sampling, call-graph/allocation regression; target timing riêng |

## G04 — Manual operation
| ID | Hành vi / maturity + nguồn | Old → new evidence; disposition / gap | Module | Milestone | Acceptance đích |
|---|---|---|---|---|---|
| F020 | Joint jog/start/stop — TARGET S04 | O JogController sampled; N app GAP; ADAPT | M-APP | E2 | Press/release/timeout tests, all requests through Shield |
| F021 | Cartesian jog — TARGET S04 | O assets; N GAP; ADAPT sau IK | M-APP | E2 | Correct active frame/units, singular/unreachable handling |
| F022 | Homing — TARGET S04,S17 | O commands, runtime unsurveyed; N GAP; ADAPT/OPEN policy | M-HW | E3 | Per-axis state/fault/cancel and hardware commissioning evidence |
| F023 | T1/T2/AUT/EXT operation modes — OPEN S04 | O vocabulary; N GAP; BUILD policy riêng | M-APP | E2 | Mode/permission/transition matrix reviewed; no safety weakening |
| F024 | Joint/status/IO monitoring — TARGET S04 | O IPC seam; N simulated feedback; ADAPT | M-HMI | E2 | Timestamp/correlation/disconnect and display-unit tests |
| F025 | Servo/peripheral I/O authority — OPEN S04,S12 | O façade IO; N trusted simulator bits; ADAPT | M-HW | E3 | Command/feedback ownership, drive fault/watchdog tests; no AI clearing safety bits |

## G05 — Tool/frame/calibration
| ID | Hành vi / maturity + nguồn | Old → new evidence; disposition / gap | Module | Milestone | Acceptance đích |
|---|---|---|---|---|---|
| F026 | Tool list/active TCP — TARGET S04 | O tool/frame assets; N config TCP only; ADAPT | M-APP | E2 | Validated active snapshot; no concurrent RT config mutation |
| F027 | TCP calibration — TARGET S04,S17 | O API vocabulary; runtime unsurveyed; N GAP; ADAPT/BUILD | M-APP | E2 | Independent fixtures/residual and invalid-point handling |
| F028 | Base calibration/frame resolution — TARGET S04,S17 | O assets; N FK base transforms unsupported; ADAPT | M-APP | E2 | Frame graph/units/handedness tested; core change riêng nếu cần |
| F029 | Durable tool/frame persistence — TARGET S07 | O staged publish/native-format debt; N GAP; ADAPT | M-APP | E2 | Corruption/IO/crash/concurrent-writer tests and version contract |
| F030 | Mechanical-error compensation — OPEN S14,CLAUDE.md | Mentioned core direction; no sampled acceptance/spec; DEFER | M-KIN | E7 | Calibration model/error budget/provenance before algorithm work |

## G06 — Jobs/program execution
| ID | Hành vi / maturity + nguồn | Old → new evidence; disposition / gap | Module | Milestone | Acceptance đích |
|---|---|---|---|---|---|
| F031 | Load/preflight job — TARGET S01,S04 | O program/controller assets; N GAP; ADAPT | M-APP | E2 | Version/robot/TCP/limits validation before execution |
| F032 | Start/pause/resume/stop lifecycle — TARGET S04 | O callbacks/state tests; N GAP; ADAPT | M-APP | E2 | Legal/illegal transitions, disconnect/fault ordering |
| F033 | Progress/correlation/events — TARGET S04 | O IPC fields differ target; N GAP; ADAPT | M-APP | E2 | Versioned envelope, monotonic event ordering, old adapter tests |
| F034 | Program editor/language semantics — OPEN S07,S14 | O façade has program domain; no accepted language spec; DEFER | M-APP | E2 | Decide supported language/subset before interpreter/editor scope |
| F035 | Reusable skill/execution lifecycle — TARGET S13,S14 | Future direction; N GAP; BUILD later | M-EXEC | E7 | Typed input/output, capability/version/cancel/recovery and isolated test |

## G07 — Teaching
| ID | Hành vi / maturity + nguồn | Old → new evidence; disposition / gap | Module | Milestone | Acceptance đích |
|---|---|---|---|---|---|
| F036 | Record waypoint/save teach path — TARGET S04 | O recorder assets/native-format debt; N GAP; ADAPT | M-APP | E2 | Frame/tool provenance, durable versioned path roundtrip |
| F037 | Replay teach path — TARGET S04 | O candidates; N GAP; ADAPT sau motion | M-APP | E2 | Preflight/limits/stop/fault tests, no direct driver sink |
| F038 | Kinesthetic teaching/freedrive — TARGET S01,S04 | O current-feedback zero/TODO, unregistered teach sources; N GAP; DEFER | M-HW | E4 | Real feedback/authority/fault validation before human hardware acceptance |
| F039 | Force observer/friction/admittance math — CANDIDATE S07 | O modules/tests; N GAP; ADAPT chọn theo freedrive need | M-TRJ | E4 | Independent numeric/passivity/units tests as applicable, no hardware claim |

## G08 — Welding application
| ID | Hành vi / maturity + nguồn | Old → new evidence; disposition / gap | Module | Milestone | Acceptance đích |
|---|---|---|---|---|---|
| F040 | Weld recipe/process configuration — TARGET S04 | O job data; N GAP; ADAPT | M-WELD | E4 | Units/ranges/version/provenance validated |
| F041 | Arc start/stop + weld state machine — TARGET S01,S04,S07 | O state tests/header implementation; N GAP; ADAPT | M-WELD | E4 | Interlock/arc-loss/stop/E-stop ordering with adapter |
| F042 | Travel-speed/process synchronization — TARGET S07 | O notify-motion TODO; N GAP; BUILD integration | M-WELD | E4 | Propagation/delay/fault tests; requested≠measured data distinguished |
| F043 | Weaving generator/config — TARGET S01,S04 | O linear/triangular/sinusoidal/circular/figure8/crescent candidates; N GAP; ADAPT subset | M-WELD | E4 | Chosen pattern geometry/speed bounds and phase continuity |
| F044 | Load→teach/review→preflight→run weld workflow — TARGET S01 | O partial pieces, no new end-to-end app; BUILD | M-WELD | E4 | Repeatable mock then commissioned weld acceptance; operator recovery |

## G09 — RT/hardware
| ID | Hành vi / maturity + nguồn | Old → new evidence; disposition / gap | Module | Milestone | Acceptance đích |
|---|---|---|---|---|---|
| F045 | Linux PREEMPT_RT 1kHz execution — TARGET S01,S12 | N Windows logic only; Linux pending; BUILD/VERIFY | M-RT | E3 | Real idle/loaded RT evidence per unchanged acceptance; no Windows substitution |
| F046 | EtherCAT/CiA402 CSP drive adapter — TARGET S01,S09 | N simulator only; real driver GAP; BUILD | M-HW | E3 | PDO/DC/drive-state/watchdog commissioning on approved target |
| F047 | Feedback, freshness, command sequencing — TARGET S12,S16 | N ABI/RtCycle/simulator baseline; KEEP+ADAPT adapters | M-RT | E0 | Replay/future/stale/wrap/invalid input fail-closed tests |
| F048 | Simulator/mock execution — TARGET S12,S16 | N simulator and loop source tests; KEEP | M-HW | E0 | Reproducible command/feedback faults; not physical braking/STO proof |
| F049 | Hardware capability/HAL extension — TARGET S13,S14 | N simulator seam only; BUILD minimal adapter before generic HAL | M-HW | E7 | Second backend contract tests, no core rewrite or safety bypass |

## G10 — Safety
| ID | Hành vi / maturity + nguồn | Old → new evidence; disposition / gap | Module | Milestone | Acceptance đích |
|---|---|---|---|---|---|
| F050 | Every actuator command through Shield — TARGET S05,S09 | N RtCycle integration baseline; KEEP | M-SAFE | E0 | Negative/bypass regression and trusted input ownership |
| F051 | Joint position/velocity/acceleration checks — TARGET S05 | N Shield baseline; KEEP | M-SAFE | E0 | Unit/property/fuzz/coverage per acceptance |
| F052 | Workspace/singularity/process checks — TARGET S05 | N6R checks, M2-DEBT01 OPEN; KEEP+ADAPT policy | M-SAFE | E1 | Final candidate checked; numerical/units/invalid config tests |
| F053 | E-stop/servo fault/stale recovery — TARGET S05,S12 | N simulated reject/watchdog; real safety GAP; KEEP+VERIFY | M-SAFE | E3 | Human-approved hardware safety chain/recovery evidence |
| F054 | Collision detection vs rejection authority — TARGET S01,S05 | N collision bit check, no mesh detection; BUILD planner detector later | M-PLAN | E5 | Detector/model freshness tests; Shield still final boundary |
| F055 | Safety event/audit trail — TARGET S05,S06 | N verdict codes; persistent logger GAP; BUILD | M-DATA | E2 | Loss/ordering/correlation tests, retention never drops safety events |

## G11 — HMI
| ID | Hành vi / maturity + nguồn | Old → new evidence; disposition / gap | Module | Milestone | Acceptance đích |
|---|---|---|---|---|---|
| F056 | Industrial pendant UI, KUKA-inspired — TARGET S01,S09 | O WPF UI; new UI repo decision OPEN; ADAPT | M-HMI | E2 | Approved task workflows/reference review, mock acceptance |
| F057 | Teach/jog/job/tool/status screens — TARGET S04 | O UI+IPC seam; N GAP; ADAPT | M-HMI | E2 | End-to-end interaction tests against versioned mock |
| F058 | Fault/warning/recovery guidance — TARGET S04,S05 | O events; N verdicts; ADAPT | M-HMI | E2 | Stale/disconnected display clear; no false safe indication |
| F059 | HMI independent of core source — TARGET S08,S14 | O Common/IIpc seam; N SDK acceptance missing; ADAPT | M-HMI | E0 | UI mock builds with DTO/schema/assets only, no native algorithm source |

## G12 — CAD/offline/scan integration
| ID | Hành vi / maturity + nguồn | Old → new evidence; disposition / gap | Module | Milestone | Acceptance đích |
|---|---|---|---|---|---|
| F060 | CAD/OLP isolated from RT — TARGET S09 | O OCCT coupling; N GAP; ADAPT as optional worker | M-ADAPT | E4 | Worker failure isolation; versioned geometry exchange |
| F061 | Offline reachability/collision/path planning — TARGET S01 | O optimization candidates; N GAP; BUILD/ADAPT | M-PLAN | E5 | Independent scene/robot fixtures, infeasible path rejected |
| F062 | Import robot-independent SeamJob/WeldJob — TARGET S10 | Upstream proposed; N importer GAP; BUILD adapter | M-ADAPT | E4 | Golden job/frame/TCP/unit/version/provenance tests |
| F063 | PowerMill/Mach3 handoff — OPEN S10 | Feasibility proposal only; DEFER | M-ADAPT | E7 | Backend capabilities/post/timing/IO acceptance before compatibility claim |

## G13 — Perception/AI
| ID | Hành vi / maturity + nguồn | Old → new evidence; disposition / gap | Module | Milestone | Acceptance đích |
|---|---|---|---|---|---|
| F064 | Laser2D seam tracking — TARGET S01 | O vision candidates, some unregistered; N GAP; ADAPT | M-PER | E5 | Calibrated fixtures, latency/outlier/stale handling |
| F065 | RGB-D/6DoF pose perception — TARGET S01,S13 | N perception skeleton; BUILD | M-PER | E5 | Metal-part independent ground truth and camera calibration |
| F066 | Scene graph/world/frame model — TARGET S01,S13 | N GAP; BUILD minimal needed model | M-WORLD | E5 | Frame/time/version consistency, ownership and stale-scene tests |
| F067 | Seam→torch path→joint waypoints — TARGET S01,S10 | Upstream proposals; N GAP; BUILD | M-PLAN | E5 | Pose/IK/collision preflight and operator review, no pointcloud in RT |
| F068 | Isolated inference/policy updates — TARGET S09,S13 | N GAP; BUILD | M-PER | E5 | Crash/model-version/timeout tests; manual fallback, no safety override |

## G14 — Data Plane/learning
| ID | Hành vi / maturity + nguồn | Old → new evidence; disposition / gap | Module | Milestone | Acceptance đích |
|---|---|---|---|---|---|
| F069 | Time-synced multimodal recording — TARGET S06 | O recorder joint-only; N persistent logger GAP; BUILD | M-DATA | E2 | Monotonic timestamps, drift/source/units metadata, no RT IO |
| F070 | Joint/weld/force/camera/IMU datasets — TARGET S06 | Only available sensors initially; BUILD staged | M-DATA | E4 | Missing streams explicit, measured/requested distinguished, session provenance |
| F071 | Operator/UI/AI intervention events — TARGET S06,S17 | N GAP; BUILD | M-DATA | E2 | Before/during/after context, action/outcome correlation |
| F072 | Storage/query/schema evolution — TARGET S06 | Parquet/JSONL target, MCAP candidate; N GAP; BUILD | M-DATA | E2 | Roundtrip/query/version negatives and bounded backpressure |
| F073 | Rotation/retention/export/data access — TARGET S06 | N GAP; BUILD | M-DATA | E2 | Disk-full/retention tests; safety events retained; customer-data policy |
| F074 | Handheld/UMI expert-data collection — TARGET S01,S17 | Collection draft only; DEFER | M-DATA | E6 | Calibration/sync/expert protocol and dataset quality evidence |
| F075 | Collect→train→validate→deploy learning loop — TARGET S01,S06 | N GAP; BUILD after useful field data | M-PER | E6 | Independent validation, intervention metrics and safety regression |

## G15 — Expansion/operations
| ID | Hành vi / maturity + nguồn | Old → new evidence; disposition / gap | Module | Milestone | Acceptance đích |
|---|---|---|---|---|---|
| F076 | External axis/positioner coordination — TARGET S02,S04 | O candidates; N11 ABI slots but loader6 only; DEFER | M-TRJ | E7 | Counts/inactive slots/units/frames and synchronized motion tests |
| F077 | Multi-robot/shared workspace — TARGET S01 | N GAP; DEFER | M-PLAN | E7 | Coordination/collision/recovery evidence, dedicated ADRs as needed |
| F078 | Fleet/remote monitoring/controlled updates — TARGET S01 | N GAP; DEFER | M-OPS | E7 | Version/authorization/canary/recovery tests before deployment |
| F079 | Machine tending/handling beyond welding — TARGET S13,S14 | Product direction only; DEFER | M-EXEC | E7 | Second real use-case reuses capabilities without welding dependency |
| F080 | Simulation/world-model consistency — TARGET S13,S14 | N drive simulator only; full digital twin GAP; BUILD later | M-WORLD | E5 | Same model/frame/version across plan/sim; fidelity limits explicit |

## G16 — Architecture/IP/quality requirements
| ID | Hành vi / maturity + nguồn | Old → new evidence; disposition / gap | Module | Milestone | Acceptance đích |
|---|---|---|---|---|---|
| F081 | Evidence-based salvage, no debt transplant — TARGET S07,S14 | O defects/registration gaps; N partial salvage; KEEP process | M-SDK | E0 | Characterization before port; independent expectations, no tolerance laundering |
| F082 | Lean ownership/dependency isolation — TARGET S09,S14 | O large façade; N split repos but consumers skeleton; ADAPT | M-APP | E0 | Declared dependencies, no reverse imports, replace/mock one module |
| F083 | Binary core SDK/consumer-only build — TARGET S08,S09 | N install/export, package closure GAP; BUILD acceptance | M-SDK | E0 | Relocated SDK-only consumer compile/link/run; no core checkout |
| F084 | Versioned API/ABI/schema contracts — TARGET S09,S12 | N C ABI1; native C++ ABI/toolchain matrix OPEN; KEEP+ADAPT | M-CON | E0 | Compatibility/negative tests, pins, breaking changes per accepted ADR |
| F085 | Outsource/source/artifact separation — TARGET S08,S14 | N repository structure, ACL/binary audit not performed; BUILD acceptance | M-SDK | E0 | Consumer no core tokens/history/debug source; artifact/dependency/license review |
| F086 | Independent build/test/release + integration CI — TARGET S02,S09 | N local Windows evidence; remote CI/Linux pending; ADAPT | M-OPS | E0 | Supported toolchain matrix, contract/safety gates, no false Linux PASS |
| F087 | ROS2/Intrinsic ecosystem adapter — TARGET S13,S14 | No compatibility evidence; DEFER adapter until use-case | M-ADAPT | E7 | Pinned API/license/dependency review and adapter conformance, core not tied to middleware |

## Gaps/follow-up boundaries
87 entries cover the16 discussion groups, not87 accepted implementation tasks. Stable IDs are retained when split/reprioritized; new discoveries need provenance and scope review, not silent additions to active grants.
Old program-language/calibration/jog details, full robot-package inventory, source licenses and all runtime paths were not exhaustively surveyed: targeted read-only follow-ups precede their implementation. No promise to port all old code or recover OEM proprietary algorithms.
M2-DEBT-01..03, SURVEY-DEBT-01..03 and PENDING_LINUX_HW remain OPEN. API proposals in historical ADR examples containing vector/string do not authorize their use in RT messages. No new safety threshold, contract or governance decision is made here.

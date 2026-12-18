# Controller execution roadmap — từ controller cũ đến nền tảng modular
Trạng thái: STRUCTURE_FIRST_STEERING — STRUCT-01 documentation closure; E0..E7 là proposed product outcomes.
Last updated: 2026-11-22

## Entry point và north star
Đây là entry point cho thứ tự kỹ thuật. [Strategic ROADMAP](../../repo-docs/roadmap/ROADMAP.md) giữ mục tiêu kinh doanh M1..M7; [feature map](controller-feature-map.md) là inventory/provenance; [module map](controller-module-map.md) là ownership/boundaries; [CURRENT_STATE](../../CURRENT_STATE.md) là tiến độ có evidence; [DEBT](../../DEBT.md) giữ nợ. Không tạo một sổ trạng thái song song.
North star: controller hàn có thể vận hành, kiểm chứng và giao việc theo module; core/IP được giữ riêng; sau này tái sử dụng motion/hardware/perception/skills cho ứng dụng khác theo hướng Intrinsic. Hàn là application đầu tiên, không phải dependency của mọi capability nền tảng.
ROADMAP-01 approval chỉ cho batch tài liệu. Milestones/feature targets dưới đây là đề xuất; mỗi đợt implementation cần grant hữu hạn. Không đồng nghĩa đã native-compatible Intrinsic hoặc có robot an toàn để chạy máy.

## Thứ tự hiện tại sau STRUCT-01
User đã chuyển hướng từ SDK-first sang **khảo sát → structure/boundaries → characterization → chọn port/refactor → integration**. [Structure](../../repo-docs/structure/README.md) phân bổ18 module/87 features vào physical paths, ghi current/reserved/OPEN và đi xuyên PTP/jog/weld/fault. STRUCT-01 chỉ hoàn thành skeleton/tài liệu; không có motion algorithm/API/build mới. Human exception cho3 core README không phải review exception chung của roadmap.

Việc kỹ thuật kế tiếp được đề xuất là **CHAR-01: characterization một nhánh motion cũ có giới hạn**, ưu tiên joint-space profile/opt-in KRL PTP vì đã tìm thấy source/call site. Đầu ra trước port: (1) snapshot nguồn/build/callgraph/license và phạm vi branch thực sự; (2) input/units/limits/time/stop/override assumptions; (3) oracle độc lập và case matrix zero/short/reverse/endpoints/v/a/j/continuity; (4) observed-vs-expected, gaps và quyết định KEEP/ADAPT/BUILD/DEFER cùng vị trí module. Có thể phát hiện behavior cũ sai; không khóa lỗi cũ thành golden đúng và không nới tolerance.

Chỉ viết harness/test hoặc port trong exact future scope đã duyệt, sau khi chọn fixture/oracle; chưa có grant cho CHAR-01 và chưa hứa có năng lực motion end-to-end từ task đầu. Chọn profile math characterization trước; scheduling/override/stop integration là boundary review riêng khi evidence yêu cầu. Không chạy controller/robot để khảo sát mặc định.

SDK-SLICE-01/RF-01..04 bên dưới là lane E0 cần cho consumer integration/outsource, không còn là việc mặc định ngay sau STRUCT-01 hoặc prerequisite của independent profile characterization. E0..E7 exit dependencies giữ nguyên; characterization/offline evidence có thể đi trước E0 exit. Không tạo roadmap mới, không nâng toolchain theo Intrinsic hoặc xây full HAL/skill/world framework trước use-case.

## Baseline có thể tin và phần chưa biết
- Core HEAD7f35b9d: config loader, FK, geometric Jacobian, Shield, RtCycle; contracts053982f ABI1; hardwarec2957ce simulator. ROADMAP-01 dùng evidence có trước batch; STRUCT-01 chạy strict Windows/MSVC Release gate riêng cho README closure (kết quả tại CURRENT_STATE/checkpoint), không nghiệm thu Linux/HW.
- Loader/FK/Jacobian hiện6 revolute Standard-DH; ABI có11 slots không chứng minh supported11-axis geometry. IK/trajectory production mới còn thiếu theo sampling; controller-app/perception source là skeleton theo survey.
- Old controller có kinematics, Double-S, jog, program/tool/frame, teach/welding/CAD candidates. Mẫu STRUCT-01 xác nhận local opt-in Double-S đã nối cho KRL PTP simulation; không suy rộng LIN/G-code/home dùng cùng profile hoặc đã nghiệm thu runtime. Production/test-only/unregistered phải phân biệt; chưa được coi là đầy đủ/đúng chỉ vì tồn tại source hoặc comment test counts.
- Package install/export có nhưng consumer độc lập chưa được chứng minh. Source access/ACL/license/release artifact chưa audit. M2-DEBT-01..03, SURVEY-DEBT-01..03 giữ OPEN; PENDING_LINUX_HW giữ nguyên.
- Mã task M2-01..03 trong CURRENT_STATE là lịch sử task cục bộ; không phải bằng chứng milestone chiến lược M2 hardware đã hoàn tất. Các ngày2027..2030 cũ không là cam kết lịch triển khai hiện tại.

## Cách chọn việc để giữ lean
1. Mỗi feature có F-ID và module owner; tìm source cũ/build/test/call path trước khi port. Ghi KEEP/ADAPT/BUILD/DEFER và lý do, dùng expected độc lập bên cạnh golden behavior.
2. Chọn luồng nhỏ có giá trị/evidence; refactor chỉ phần dependency hoặc debt cản luồng đó. Không port toàn bộ65k lines theo số lượng hoặc làm abstraction cho mọi robot từ đầu.
3. Generic nghĩa là config/capability-driven trong family được hỗ trợ, không universal solver. Unsupported geometry/backend phải báo rõ/fail-closed.
4. Dependency/IP boundary phải có consumer/mock acceptance. Tách namespace/folder, đổi class name hoặc ship binary chưa đủ chứng minh module độc lập.
5. Intrinsic path được giữ ở interfaces/capabilities; HAL/skill engine/digital twin hoàn chỉnh chỉ mở khi use-case yêu cầu. Không nâng toàn bộ toolchain/middleware/container để giống reference.

## Outcome milestones — không theo danh sách microtask
| ID / horizon | Kết quả vận hành | Prerequisites của exit | Feature/module coverage | Evidence để nghiệm thu |
|---|---|---|---|---|
| E0 / NOW | Consumer dùng cấu hình/geometry/safe command preparation bằng public SDK, không checkout core | Baseline hiện có + SDK slice bên dưới | G01/G02 baseline, F047/F048/F050/F051/F059/F081..F086; M-CON/M-CFG/M-KIN/M-SAFE/M-RT/M-SDK | Relocated installed-package build/link/run; valid/invalid config và mock fault cases; artifact/source dependency inventory; không claim full motion hoặc ACL security |
| E1 / NOW | Joint motion simulation có trajectory; Cartesian/IK theo family được hỗ trợ | E0 cho consumer integration; characterization math có thể làm độc lập trước E0 exit | G01..G03, F052; M-KIN/M-TRJ/M-CFG/M-SAFE/M-RT/M-HW | Independent profile/IK goldens, v/a/j/continuity, simulation/fault tests; selected units finish separately, no blanket all-robot claim |
| E2 / NEXT | Operator/mock→IPC→job/jog→motion simulation→feedback; data/event foundation từ đầu | E1 đủ capability cho slice; E0 boundary | G04..G07 software subset, G11, F055/F069/F071..F073; M-HMI/M-APP/M-DATA | Versioned mock/IPC/lifecycle/units/disconnect/preflight tests; waypoint/tool/frame persistence. F023/F034 phải chốt policy/subset hoặc explicit defer; không ngầm thêm language/interpreter |
| E3 / NEXT, external host/hardware dependency | Commissioned target RT/drive lane, manual operation có safety evidence | E1 + phần manual/monitoring tối thiểu E2; hardware/host/human authorization riêng | F022/F025/F045/F046/F053; M-RT/M-HW/M-SAFE/M-OPS | Linux PREEMPT_RT idle/loaded benchmark, GCC coverage, drive/watchdog/E-stop/stop/recovery evidence theo acceptance không sửa. No hardware khi chưa được cấp quyền |
| E4 / NEXT | Một welding workflow được nghiệm thu: job→teach/review→preflight→run→session evidence | E2/E3 và welding adapter/feedback; selected customer use-case | G08, F038/F039 nếu freedrive cần, F060/F062/F070; M-WELD/M-ADAPT/M-DATA | Recipe/arc/speed/weave/fault integration, repeatable weld acceptance; freedrive optional đến khi có feedback/safety proof; CAD optional |
| E5 / LATER | Perception-assisted planning/scan workflow có world/model consistency | E2 capability/contract baseline; E4 cho physical weld validation | F054/F061/G13/F080; M-PER/M-WORLD/M-PLAN | Recorded then live calibrated fixtures/metal ground truth, pose/scene freshness, collision/preflight and operator-review evidence |
| E6 / LATER | Data flywheel cải thiện kết quả vận hành có kiểm chứng | Useful versioned field data từ E4; E5 nếu dùng vision policy | F074/F075; M-DATA/M-PER/M-OPS | Expert-data protocol, independent holdout/safety validation, intervention/outcome metrics, controlled model rollout |
| E7 / LATER, use-case triggered | Second backend/robot/application, reusable skills và fleet ecosystem | E0 boundary + capabilities cần thiết của E1..E6, không đòi hoàn thành mọi nhánh | F030/F035/F049/F063/F076..F079/F087; M-HW/M-EXEC/M-ADAPT/M-OPS | Second-use-case conformance; external-axis/version rollout; skill cancel/recovery; pinned ROS2/Intrinsic adapter evidence nếu được chọn |

Every F-ID has one owner milestone in feature map; that assignment is not a mandate to implement all optional/open items before the first exit. A milestone exit must explicitly list its accepted subset and deferred IDs in CURRENT_STATE/evidence. No completed milestone status is assigned by ROADMAP-01.

```mermaid
flowchart LR
    E0[E0 SDK boundary] --> E1[E1 Motion simulation]
    E1 --> E2[E2 Operator workflow and data]
    E1 --> E3[E3 Target RT hardware]
    E2 --> E3
    E2 --> E4[E4 Welding cell]
    E3 --> E4
    E2 --> E5[E5 Perception and world]
    E4 --> E5
    E4 --> E6[E6 Learning loop]
    E5 --> E6
    E0 --> E7[E7 Triggered extensions]
```

Graph shows exit dependencies, not a ban on independent characterization/offline research. E7 needs only capabilities of the selected extension, not all E6. Hardware unavailable keeps E3 pending; approved independent software units may continue, never relabel simulator proof as hardware acceptance. E5→E6 applies to vision-dependent policies; a non-vision field-data loop can start from E4 independently.

## Historical roadmap mapping and refactor placement
| Strategic milestone | Execution outcomes / evidence boundary |
|---|---|
| M1 Foundation/Data Plane | E0/E1, E2 IPC/data foundations; original M1 acceptance remains pending where evidence missing, including Linux/coverage/FlatBuffers criteria |
| M2 RT/EtherCAT | E3 plus manual operation subset E2; no inference from task name M2-03 |
| M3 First welding workcell | E4; upstream job adapter/review can start offline; product/customer outcome remains owner acceptance |
| M4 Data flywheel | E6 after useful data; logger/intervention capture starts much earlier E2/E4 |
| M5 Perception | E5; operator-approved scan/job handoff can precede full AI perception |
| M6 Scale/multi-robot | Selected E7 extensions, E0/F085 onboarding readiness starts now rather than waiting for hiring |
| M7 Broader platform | Evidence-backed composition of E4..E7; no generic platform rewrite as prerequisite |

Prior [RF backlog](../surveys/controller-refactor-backlog.md) stays an evidence input, not a second execution queue. RF-01..04 serve E0; RF-05 characterization serves E1 and can proceed independently when granted; RF-06 home/workspace debt serves E1; RF-07 IK and RF-08 profiles serve E1; RF-09 operator IPC serves E2; RF-10 Linux lane serves E3; RF-11 teach/welding serves E4; RF-12 external axes serves E7. Its SDK-first recommendation is evaluated below rather than silently inherited as universal priority.

## SDK-SLICE-01 — retained E0 integration candidate, not immediate next batch
Observable result: an ordinary native consumer, with only distributed SDK/contracts/declared dependencies and allowlisted synthetic config fixtures, loads RobotPackage, computes FK/Jacobian and exercises RtCycle/Shield preparation against contract-driven mock feedback. It observes a valid prepared result or explicit rejection for invalid/stale/E-stop input. No driver source, hardware write, UI or new trajectory algorithm is needed.
This slice links F001/F006/F007/F047/F050/F051/F083/F084/F085 and selected module boundary evidence. Current source already exposes these functions. At least one independently validated nonsingular fixture must support the valid case with all loader safety flags enabled; if it fails, investigate within approved future scope rather than disabling checks or inventing a safe pose. Physical safety/real-time timing is outside this outcome.

### Vì sao giữ SDK slice và điều chỉnh thứ tự
| Alternative | Value / blocker | Decision |
|---|---|---|
| SDK-only functional slice using current math/Shield | Tests outsource boundary early, exercises real existing capabilities, avoids introducing new motion math at the same time | Retained E0 candidate; sau structure/characterization theo steering mới, trước SDK-only consumer integration |
| Motion-first Double-S/IK characterization | Direct motion progress, important old-code learning; independent math work need not wait SDK | Đề xuất kế tiếp sau STRUCT-01: bounded characterization/oracle trước quyết định port |
| Full HMI→weld or generic Intrinsic framework | Needs multiple missing runtime/IK/trajectory/process/world/driver capabilities | Too broad for next finite batch; keep staged outcomes |

SDK packaging is not a mathematical prerequisite for writing IK/profile tests. It is a prerequisite for this no-core consumer integration slice when selected, not for the next independent characterization. Acceptance here proves local dependency separation; actual contractor access/CI/release controls require additional scoped evidence before claiming handoff-ready IP protection.

### Four retained proposed SDK review units — not registered or authorized for implementation
| Unit | Risk / dependency | Expected finite product paths | Done evidence |
|---|---|---|---|
| RF-01 | R3 refactor, none | core include/robotcore/safety/SafetyConfig.hpp new, SafetyShield.hpp, config/RobotPackageLoader.hpp, tests/test_safety_config_api.cpp | Move only config and required public types, preserve names/layout/API/behavior; standalone header and backward include builds, prior Shield/loader/RT regressions unchanged. Existing test auto-discovery avoids CMake edit for this test. Close M2-DEBT-03 only after actual evidence |
| RF-02 | R2 contracts packaging, independent RF-01 | contracts CMakeLists.txt; cmake/robotcontracts-config.cmake.in; tests/consumer/CMakeLists.txt; tests/consumer/main.c and main.cpp | Relocatable find_package CONFIG/version and exported targets; ABI1 C11/C++17 layout unchanged; unsupported version negative; no new ABI fields |
| RF-03 | R3 core packaging, RF-01+RF-02 | core CMakeLists.txt explicit exception; cmake/robotcore_kernel-config.cmake.in; README.md | Package dependency closure/target naming and installed includes; preserve STATIC and native API; no source/build/sibling dependency leakage; declared MSVC/Release/CRT/dependency matrix |
| RF-04 | R2 consumer acceptance, RF-03 | core tests/sdk_consumer/ finite fixtures/main/CMake scope; CMakeLists.txt exception only for registering acceptance; README.md evidence instructions | Relocated consumer build/link/run without core checkout/GTest/hardware source; config/FK/Jacobian/Prepare valid and negative cases, include/link/package trace; approved artifact/header/debug policy inventory |

Before a future grant, exact paths/file names, fixture provenance, source license/dependency checks and budget estimates must be finalized in its review plans. Product diff ceiling800 per unit, public header target<100; split before implementation if estimate exceeds cap. Separate feature/refactor units remain mandatory. No auto-generated product grant, no code or local commits in ROADMAP-01.
Historical candidate bounds for a future SDK grant, not current next-batch authorization:4 fixed units,4h, <=20 reserved attempted reviewer launches (unit2plan/2code/1conditional arbitration, not physical requests/dollar cap); R2/R3 wrapper plan+check-plan, strict gate+code audit+check-code per V3. Local commit rights must be explicit in that future grant; not granted here. Parent/base transitions and all-three-HEAD checks remain required for each commit; no push/merge/hardware.

## Sau characterization và selected integration slice
E1 starts with bounded old/new characterization and a KEEP/ADAPT/BUILD/DEFER decision; only subsequent scoped units implement a joint-space profile/simulation capability; IK/cartesian behavior gets separate units with independent oracle and supported geometry criteria. Reuse current simulator/freshness/Shield boundaries, never old direct driver sinks. Select input fixture families before port, not after a test fails.
E2 adds minimal command/job/feedback UI mock + persistent safety/intervention data; choose only workflows needed to operate the slice. E3 starts when real target/human safety conditions are available. E4 chooses one weld use-case/recipe/pattern before expanding teach/weave/CAD. E5/E6/E7 grow from measured user needs and acceptance, not library availability alone.
Retrospective trigger: revisit sequence when a unit exposes a real missing dependency, business priority changes, second backend/use-case arrives, or evidence invalidates an assumption. Routine successful microsteps only update checkpoint/evidence; they do not trigger another governance migration or full roadmap rewrite.

## Open decisions and preserved limits
| Decision | When to resolve / behavior until then |
|---|---|
| Supported SDK toolchain/CRT/dependency/artifact set | Before SDK-SLICE-01 grant; use current Windows/MSVC Release as baseline, no cross-compiler ABI promise |
| Actual source/artifact/CI identities and contractor ACL | Before real outsource handoff; local consumer test alone is insufficient |
| Program language/mode permissions/HMI destination | Before related E2 units; do not port entire old interpreter/UI by default |
| Home/workspace policy and >6-axis model | Before corresponding behavior rollout; M2 debts remain OPEN |
| Canonical world/frame authority, capability/skill schemas | Before E5/E7 contract proposals; do not encode them in RT ABI now |
| Intrinsic integration mode and supported versions | At concrete adapter/reuse trigger; official README pin is reference only, no source/API conformance tested |
| Roadmap distribution/versioning | Master docs/roadmap files currently live in workspace root outside repo-docs Git; relative links resolve in this workspace. Before standalone docs/contractor handoff, explicitly bundle/version these allowlisted documents in a scoped publication task; do not silently move/delete files or claim repo-docs clone alone contains them |

ROADMAP-01 evidence: documentation checks+self-review, provenance and unchanged-source/audit verification only. No product build/test/RT/coverage/ABI/ACL/hardware certification was performed in this batch. Existing accepted ADR and M1 acceptance requirements are unchanged.

STRUCT-01 closure evidence is [checkpoint](../plans/STRUCT-01-checkpoint.md); physical READMEs and boundary checks do not complete E0/E1 or prove source secrecy. Reviewer reliability remains tooling debt; wrapper CORE plan2/pending preserved, documentation accepted via explicit user exception with independent review/strict gate, not Claude PASS. Existing accepted ADR/M1 acceptance/debts and PENDING_LINUX_HW remain unchanged.

# CHAR-01 — Module fit và quyết định tái sử dụng
Trạng thái: PROPOSED_ALLOCATION_FROM_STATIC_EVIDENCE — chưa đổi structure/API hoặc port
Last updated: 2026-11-22

Kết luận: tiếp tục với kiểm chứng scalar Double-S độc lập; không mang nguyên coordinator/controller cũ vào kernel. Structure18 module/87 features vẫn dùng được làm khung, nhưng cần chốt sampling failure policy và validated jerk-limit authority trước implementation tương ứng. Không có bằng chứng cần tạo repo/service/framework mới ở bước này.

Nguồn: [source map](CHAR-01-motion-source-map.md), [behavior/oracle matrix](CHAR-01-profile-behavior.md), [evidence](../../debug_output/CHAR-01/source-evidence.json), [current allocation](../../repo-docs/structure/module-layout.md), [execution roadmap](../roadmap/controller-execution-roadmap.md). Mapping dưới đây là đề xuất ownership, không public signatures hoặc runtime implementation.

## Responsibility/state/dependency allocation
| Trách nhiệm | Owner/state dự kiến | Input→output mô tả | Allowed dependency và test location | Boundary/gap trước triển khai |
|---|---|---|---|---|
| Scalar phase construction | M-TRJ, private src/trajectory; Non-RT owns mutable construction, published plan immutable | Finite unit-normalized q0/q1/boundary speeds + V/A/J→valid plan hoặc explicit error | Scalar math/std fixed storage; future core/tests characterization fixtures | S01/S02; no robot/DH/UI/driver imports; numerical/sampling error policy chưa chốt |
| Scalar evaluate | M-TRJ, read-only plan snapshot; caller owns lifetime | Valid plan + finite local time→q/v/a/j hoặc explicit sampling failure | Same leaf; independent phase/endpoint oracle tests | S02 endpoint clamps/fallback chưa là accepted failure semantics; no concurrent replan |
| Multi-axis synchronization | M-TRJ, Non-RT owns common-time plan; future RT only read snapshot | Supported active axes + native plans + sample period→aligned common T and samples | Scalar leaf + validated limits/types; future core/tests coordinated tests | Tách khỏi S03 LIN/RTCP/gravity/observation hook; no fixed8 assumption; derivative scaling phải kiểm |
| Limit loading/validation | M-CFG; stopped/Non-RT snapshot producer | Approved package/config revision→normalized immutable V/A/J limits | Existing public model/safety types; future config validation tests | N03/N04/N05 chưa có jerk field; không dùng hardcoded S03 defaults hoặc sửa ABI để lấp chỗ trống |
| Job/mode/override/cancel intent | M-APP/jobs, M-RT owns accepted execution/stop semantics theo F018 | Versioned request/identity/config revision→accepted/rejected/cancel lifecycle | Contracts/public capabilities/mocks; future app/tests | Static override khác live execution override. Không cho app clear safety hoặc driver direct-write |
| Preflight/path/IK selection | M-PLAN khi selected use-case cần, M-KIN owns math | Supported target/path/config→feasible joint targets/preflight result | Public SDK/model contracts; app/planning mocks | Scalar characterization không cần pull entire IK/CAD stack; kiểm path/target không thuộc scalar |
| RT cycle/publication | M-RT + M-SAFE; trusted feedback/state owned at current boundary | Fresh sampled intent + fresh feedback→Shield-verified publication hoặc rejection | Current ABI/C01, existing Shield path; future RT/fault tests | N01 override không phải time dilation; sampler/loading C05 chưa tích hợp; không đổi semantics trong survey |
| Drive/simulator | M-HW owns actuation/trusted feedback | Verified C01 command→feedback/fault | Contracts only, existing hardware/tests | S06 direct driver setter không được port làm bypass; downstream cũ UNRESOLVED |
| Instrumentation/diagnostic/materialized sequence | Non-RT test/tool owner; bounded snapshots, không state authority RT | Plan/counters→evidence, optional precomputed sequence | Test-only adapter; future explicit debug paths | S04 observation guard implementation chưa đọc; generateAllSteps vector không hot-path proof |

Các tên future test locations là vị trí dự kiến, chưa tạo suites. New code nếu được chọn sẽ nằm implementation private src; include chỉ public API/ABI thực sự cần consumer. Scalar helper không tự trở thành public SDK surface.

## Điều structure đã đáp ứng và điều chưa cưỡng chế
Đã có chỗ cho M-TRJ và tách repo contracts/core/app/perception/hardware. Existing core CMake src PRIVATE, public include riêng (N06:78–93). Có thể bố trí scalar leaf mà không phụ thuộc welding/AI/HMI/driver. Không cần18 repo hoặc một RobotController chứa mọi domain.

Chưa có per-module build/consumer conformance chứng minh độc lập. Kernel vẫn một static target với GLOB và PUBLIC Eigen/contracts (N06:61–93); không suy rằng scalar source tự có module target/package riêng. Scope sau chỉ tách dependency khi thực sự cản selected slice, không tạo full build-system rewrite.

Validated motion jerk limit còn thiếu trong structs sampled (N03:19–35; N04:28–44; N05:166–212). Chưa quyết định nên thêm motion config hoặc versioned request ở đâu; phải review config authority riêng trước product integration. Current SafetyShield chưa có jerk-limit field không đồng nghĩa profile jerk được kiểm bởi Shield.

RtCycle override_pct hiện làm feedback-relative setpoint/velocity scaling (N01:45–55). Static Double-S time dilation có chain-rule scaling khác. Phải có một authority cho execution timeline và policy mapping trước integration; không ghép hai phép scaling hoặc tuyên bố tương đương. HMI/world authority, C05 và broad SDK closure vẫn OPEN ở tài liệu gốc.

## Disposition theo component
| Component | Quyết định | Evidence/reason | Điều kiện thay đổi quyết định |
|---|---|---|---|
| Scalar Double-S mathematical core | ADAPT_CANDIDATE; KEEP intent/domain/integration checks | S01/S02 gọn, fixed arrays; S08 có pre-clamp integration. API/units/error/publish semantics vẫn khác nhu cầu mới | Independent characterization + provenance/license clearance trước port; fail thì sửa/chọn BUILD qua scope mới |
| Old scalar tests | KEEP selected cases làm evidence input; ADAPT independent oracle | S08:459–617 mạnh hơn endpoint-only checks; sampled grid không toàn miền, long double chưa chắc precision cao | Chốt synthetic fixtures/tolerance trước test; không regenerate hoặc thay tests để che failure |
| PTP synchronization math | ADAPT later, sau scalar evidence | S04:84–145 và182–204 có common T/dilation; S09 verifies selected invariants | Tách pure responsibility khỏi observation/header dependencies; supported axes/config và time derivative semantics rõ |
| Whole CoordinatedMotion header/class | DEFER wholesale transplant | S03 gộp PTP/LIN/RTCP/gravity/Eigen/vector và defaults8 axes; không cần cho scalar | Chỉ chọn bounded PTP parts khi demonstrated use-case; không copy entire class chỉ vì có test |
| Native math/profile plan boundary | BUILD minimal target-specific boundary khi cần | Current M-TRJ mới reservation; error/state/lifetime và normalized units phải explicit | Signature/API review sau characterization; chưa tạo scaffolding/class hierarchy |
| Callback scheduler/direct driver sink | DEFER reuse; BUILD future integration against existing new route | S05 wait/sleep/throw/mode locks và S06 setter; N01/N07 có authority khác | Separate reviewed lifecycle/stop/config/RT scope; no motion publication before Shield route proof |
| Old instrumentation/options | DEFER, direct includes UNRESOLVED | PTPPlanObservation/SimPTPOptions bodies ngoài allowlist | Không port hook/config parser ngầm; metadata use-case đủ rõ mới khảo sát riêng |
| LIN/CIRC/blend/RTCP/positioner/welding | DEFER | Không là selected scalar outcome; S10 frame identity không chứng minh planner timing | Selected future features có oracle/use-case/grant riêng |
| Existing FK/Jacobian/Shield/RtCycle/ABI | KEEP baseline | Không có source/runtime evidence từ CHAR-01 đòi thay | Change chỉ qua task math/safety/contracts riêng, không vì tiện port |

ADAPT_CANDIDATE không là permission copy/distribute hoặc verdict code PASS. Không có accepted SDK/IP/ACL/Linux/HW evidence mới.

## Gaps phải giải quyết đúng thời điểm
| Gap | Evidence | Cách xử lý hữu hạn |
|---|---|---|
| Nonfinite sample time / invalid-plan consumption / replan publication | S02:46–59; S02:269–304; S04:149–182 | Ghi CHAR-DEBT-01; chọn future explicit error/no publish policy, characterize legacy trước implementation |
| Coordinator header và hidden observation dependency | S03:1–125; S04:1–4; S04:41–53; S07:2365–2382 | Ghi CHAR-DEBT-02; không cần mở dependency để chọn scalar; unresolved không thành purity proof |
| Validated jerk-limit authority và override mapping | N03/N04/N05 structs; N01:45–55; S04:84–93 | Ghi CHAR-DEBT-03; config/RT boundary decision trước production trajectory integration, không block synthetic scalar math study |
| Primary reference và full-family feasibility/optimality | S01:5–21 author citations | NEEDS_REFERENCE; first verification slice không claim optimality/general boundary-speed coverage |
| License/provenance cho port/distribution | Không root license trong3 paths/notice trong10 files | UNVERIFIED; resolve trước reuse/distribution decision; không suy vô license hoặc được phép copy |
| Current dirty working trees / reviewer pending | CHAR baseline và STRUCT checkpoint | Giữ nguyên; một product V3 batch tương lai cần clean isolated baseline hợp lệ, không commit/reset để né |

8 debt M2/SURVEY/STRUCT cũ giữ OPEN. Gaps này không đóng SDK packaging/source access/ACL hoặc real-time acceptance. Không mở thêm source ngoài allowlist để tạo cảm giác khảo sát exhaustive.

## Đúng một next-slice proposal — chưa cấp quyền
Đề xuất **CHAR-02-SCALAR: executable characterization chỉ scalar, rest-to-rest synthetic family**, phục vụ F016/F019 và E1. Không tích hợp coordinator, RT, driver hoặc công bố public API. Slice kế tiếp phải có fence R2 riêng; không tự lấy approval CHAR-01 làm quyền viết test/code.

Đầu vào: pinned S01/S02/S08 source hashes, behavior CASE-01..07/09..13/18 theo subset được chốt và O-A/B/C/E oracle. Static observations là baseline; một finite direct-failure case có thể đủ để quyết định ADAPT/BUILD, không đòi toàn bộ roadmap trước khi học được gì.

Trước thực thi: chọn exact bounded fixtures/domain và failure policy/tolerance, xác nhận nguồn được phép dùng cho internal characterization; direct primary reference nếu mở rộng beyond independently derived rest-to-rest checks. Chọn isolated baseline/build/test location phù hợp và quyền cần thiết; existing Windows/MSVC Release là target verification, không tự configure/build old root kéo toàn CAD/runtime dependencies. Không tự tạo build/harness trong CHAR-01.

Đầu ra kỳ vọng của proposal: measured legacy-vs-independent expected, finite failure reproduction nếu có, dependency inventory và quyết định có nên port scalar vào private M-TRJ. Nếu chưa đủ quyền/provenance/oracle, báo exact blocker thay vì port. Bước đó vẫn chưa hứa full motion hoặc completed E1.

Source/header/API/build/manifest/feature owner/roadmap files không thay trong CHAR-01. CURRENT_STATE/checkpoint mới là tiến độ thực tế; no model call, no commit, original CORE pending và PENDING_LINUX_HW giữ nguyên.

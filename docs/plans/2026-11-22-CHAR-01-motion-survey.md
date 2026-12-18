# CHAR-01 — Scope Fence khảo sát motion và kiểm chứng module boundary
Trạng thái: PROPOSED_SCOPE_FENCE — đã duyệt hướng/lập fence; chưa duyệt thực thi exact fence
Last updated: 2026-11-22

> For agentic workers: thực thi inline theo checklist khi fence này được user duyệt; dùng executing-plans và verification-before-completion. Không tự chia agent, viết code sản phẩm hoặc commit. Quy định workspace và quyền user cao hơn workflow skill chung.

## Task ID / Goal
CHAR-01, task đơn khảo sát tĩnh và thiết kế kiểm chứng; timebox tối đa4h kể từ bắt đầu thực thi sau approval, không tự gia hạn. Không đăng ký product batch hoặc mở unit để lấy thêm reviewer budget.

Goal: đưa ra quyết định có evidence về phần joint-space Double-S/KRL PTP cũ đáng tái sử dụng, dependency phải tách và vị trí phù hợp trong structure mới, trước khi tạo harness hoặc port. Kết quả là source map, behavior/oracle specification và module-fit decision; không phải motion capability đã chạy được.

Architecture: giữ6 repo kỹ thuật và18 logical modules đã phân bổ. Đối chiếu M-TRJ/M-PLAN/M-CFG/M-RT/M-HW bằng call paths và quyền sở hữu state thực tế; không coi folder là bằng chứng module độc lập. Tech stack của task: đọc C++/CMake/test source; Markdown và metadata JSON; không chạy source cũ.

## Context / Roadmap
User đã đồng ý thứ tự khảo sát→structure/boundaries→characterization→KEEP/ADAPT/BUILD/DEFER→port/integration. Lượt “ok,đồng ý” gần nhất đồng ý lập fence cụ thể để duyệt một lần; chưa coi là approval exact files hoặc runtime implementation.

Nguồn định hướng: [execution roadmap](../roadmap/controller-execution-roadmap.md), [feature map](../roadmap/controller-feature-map.md), [module map](../roadmap/controller-module-map.md), [physical structure](../../repo-docs/structure/module-layout.md), [PTP walkthrough](../../repo-docs/structure/boundary-walkthroughs.md). CHAR-01 chuẩn bị evidence cho E1; không hoàn tất E1 hoặc thay đổi E0..E7 exits. SDK-SLICE-01 vẫn là E0 consumer/outsource candidate.

STRUCT-01 đã tạo skeleton/README và đóng documentation bằng ngoại lệ riêng. Mẫu cũ đã ghi nhận opt-in Double-S trong KRL PTP simulation; không suy rộng LIN/G-code/home hoặc runtime correctness. [STRUCT checkpoint](STRUCT-01-checkpoint.md) và [source evidence](../../debug_output/STRUCT-01/source-evidence.json) là prior evidence, cần đối chiếu hash hiện tại trước trích dẫn mới.

## Files Allowed — chỉ sau khi fence được duyệt
Mọi write nằm trong workspace, không sửa bất cứ repo sản phẩm nào:

| Exact file | Trách nhiệm |
|---|---|
| `docs/surveys/CHAR-01-motion-source-map.md` | Provenance, source/build/call-path map, evidence và dependency inventory |
| `docs/surveys/CHAR-01-profile-behavior.md` | Inputs/outputs/units/state, observed source behavior, proposed oracle và case matrix |
| `docs/surveys/CHAR-01-module-fit.md` | Responsibility/state/dependency allocation, gaps, disposition và next-slice proposal |
| `docs/plans/CHAR-01-checkpoint.md` | Approval/start/deadline, phase, findings, verification và resume boundary |
| `CURRENT_STATE.md` | Kết quả khảo sát thực tế; giữ lịch sử và original CORE pending |
| `DEBT.md` | Chỉ thêm finding ngoài phạm vi có evidence; không đóng/nới debt cũ |
| `debug_output/CHAR-01/baseline.json` | HEAD/branch/status và metadata/hash snapshot trước khảo sát |
| `debug_output/CHAR-01/source-evidence.json` | Exact source paths, before/after SHA256, ranges và observation IDs |
| `debug_output/CHAR-01/verification.json` | Kết quả kiểm tra tài liệu/integrity, giới hạn và phần chưa kiểm chứng |

Plan này được lưu theo AGENTS11 trước approval; execution không tự sửa fence đã duyệt để mở rộng scope. Ba deliverable Markdown mỗi file<=300 dòng, có Trạng thái/Last updated và relative links. Không copy implementation hoặc fixture private vào tài liệu; chỉ ghi path/hash/range và mô tả cần thiết.

## Read Allowlist
Đọc required governance/safety/RT/acceptance và contracts ABI1/package0.1.0 trong workspace; structure/roadmap/survey/checkpoint/evidence liên quan đã nêu. Source mới chỉ đọc `repo-core-kernel/src/rt/RtCycle.cpp`, public model/config/safety/RT headers, `repo-core-kernel/CMakeLists.txt`, contracts ABI và simulator header/source để đối chiếu boundary; không sửa.

Source cũ ordinary source, root `E:/DEV_CONTEXT_PROJECTs/Robot_controller/`, chỉ các file sau:

1. `src/core/src/trajectory/DoubleSCurveProfile.hpp`
2. `src/core/src/trajectory/DoubleSCurveProfile.cpp`
3. `src/core/src/motion/CoordinatedMotion.hpp`
4. `src/core/src/motion/CoordinatedMotion.cpp`
5. `src/core/src/controller/RobotController_MotionStep.cpp` — nhánh PTP và guards/callers cục bộ liên quan
6. `src/core/src/controller/RobotController_Motion.cpp` — boundary sendJointsToDriver, không truy toàn bộ hardware
7. `src/core/CMakeLists.txt` — source/test registration và dependency declaration liên quan
8. `src/core/tests/test_double_scurve.cpp`
9. `src/core/tests/test_coordinated_motion.cpp`
10. `src/core/tests/test_coordinated_sync.cpp`

Chỉ metadata/path discovery cho direct include/test-fixture references; không tự mở thêm source ngoài allowlist. Dependency quan trọng ngoài danh sách ghi UNRESOLVED cùng tác động; không giả đã khảo sát đầy đủ. Có thể đọc license notice ở10 file trên và root `LICENSE`, `LICENSE.md`, `COPYING` nếu tồn tại; thiếu hoặc không rõ ghi UNVERIFIED, không tự kết luận quyền phân phối.

Không đọc secrets/credentials/company-private/profile/private/vendor/generated/log/build-output content của project cũ. Không quét toàn bộ ổ hoặc thư mục cá nhân. File symlink/reparse resolve ra ngoài ordinary source root bị loại. Không yêu cầu người dùng sao chép secrets hoặc source private để hoàn thành khảo sát.

## Branch / Base / Existing Work
Workspace root không có Git; plan và deliverables root không được gọi là đã version/commit trong repo-docs. Không tạo/chuyển branch, worktree, source move hoặc stage trong task này. Phạm vi là task đơn tài liệu độc lập, không tiếp tục original STRUCT-01 batch và không dùng output để làm CORE pending thành PASS.

| Repo | Branch hiện tại phải giữ | Base HEAD phải giữ |
|---|---|---|
| repo-core-kernel | m2/m2-03-geometric-jacobian | 7f35b9d47619e22b0bc8a05e011f262b2dde1ee5 |
| repo-contracts | main | 053982fdd9bed66688ea129036ee38969e3c1048 |
| repo-hardware | m1/simulator | c2957cecd2168d9f16f528cdcf676d977219c37a |
| repo-docs | main | 1005ff1a93f028f3aa54991de684306cf9770582 |
| repo-controller-app | main | 6729ff3b9af4fd23b50321357159ffbecd4cbb0a |
| repo-perception-ai | main | b37096bbb9fa2d8a4f47edc50a481ccf0501554d |

Core có3 README add-N từ STRUCT-01; docs/app/perception có uncommitted documentation. Giữ nguyên bytes/index/status/diff kế thừa; không reset/clean/commit chúng để tạo workspace sạch. New task chỉ có root-document writes theo danh sách trên, product diff mới=0. Không đăng ký V3 batch trong workspace dirty; wrapper yêu cầu clean product baseline. Nếu cần batch/product execution, phải có scope và baseline sạch hợp lệ riêng, không chữa bằng cách xóa hoặc commit không được duyệt.

## Scope OUT
- Không tạo/sửa `.cpp/.hpp/.h`, product Python, algorithms/classes/API/ABI/schema/CMake/CI/dependency hoặc folder sản phẩm; không port, scaffold, harness, executable test, benchmark hoặc golden generation.
- Không chạy controller cũ, source test, build, simulator, drivers hoặc hardware; không đổi motion/stop/override/Shield behavior. Không dùng khảo sát làm bằng chứng correctness/safety/timing.
- Không chốt public signatures, đưa công thức chưa được kiểm chứng vào runtime hoặc thiết kế full HAL/skill/world framework. HMI/world authority không thuộc quyết định task này.
- Không sửa governance/rules/prompts/scripts/accepted ADR/M1 acceptance, manifest hoặc audit ledger/report/receipt/history; không reseal/recovery/Claude retry/đổi model/provider/parser/tools.
- Không local commit, stage/add-N, push/merge/deploy/install/network/model calls. Không thêm roadmap mới, đổi feature owner IDs/E0..E7 exits hoặc đóng debt cũ.

## Review / Authorization
R1 static survey theo tiền lệ SURVEY-01: chỉ quan sát source và lập đề xuất kiểm chứng, không đổi math/core/contracts hoặc chuẩn nghiệm thu. Relevant documentation/integrity checks + Codex self-review; không gọi đó là Claude PASS. Mọi executable characterization/port, quyết định làm thay đổi behavior, contract hoặc safety policy cần scope R2/R3 và review riêng trước triển khai.

Live reviewer invocations của CHAR-01=0. Preflight hiện tại: legacy head key aa5a6fd5eb5c97d2b9bca90488fcc134476a4f572a579fe58263bdd6d7d2b68e có plan rounds2/2; original STRUCT-01 CORE plan2/code0/arbitration0,pending=[CORE] giữ nguyên. Không dùng task này hoặc một grant mới để review lại nội dung pending; approval hiện tại không cấp recovery ngoại lệ thứ hai. Protected9/9 đang hợp lệ.

## Execution Checklist
- [ ] Sau exact fence approval, ghi reference/start/deadline; kiểm tra6 HEAD/branch, Git index/status/diff và protected9. Lưu baseline hashes cho product source/build files, inherited docs và audit artifacts; chỉ ghi metadata không chứa secrets. Sai baseline thì dừng phần phụ thuộc, không tự sửa Git/governance.
- [ ] Đối chiếu10 ordinary source files: đọc declarations→profile implementation→coordinator→PTP guard/call site→driver boundary→CMake/test registration. Ghi observation IDs có path/hash/range; tách source declaration, lexical registration, author test claim và runtime evidence. Test chưa chạy phải ghi NOT_EXECUTED.
- [ ] Viết source-map: trách nhiệm từng lớp, dependency/include/runtime sinks, opt-in/simulation guards, provenance/license status. Chỉ map branch đã đọc; không suy rộng LIN/CIRC/G-code/home từ PTP.
- [ ] Viết behavior-spec: vị trí/vận tốc/gia tốc/jerk, units và conversions; initial/final state, scalar/coordinated duration, quantization và time-domain handling. Tách OBSERVED_IN_SOURCE, EXPECTED_PROPOSAL và UNVERIFIED; không gọi static source reading là observed runtime.
- [ ] Lập finite oracle/case matrix: zero/short/long/reverse moves; endpoints và ngoài time domain; phase boundaries/continuity; v/a/j bounds; invalid/nonfinite/overflow limits; multi-axis/no-op-axis/duration quantization. Mỗi case có input family, đại lượng so sánh, expected basis độc lập, proposed tolerance có lý do, verification level và gap. Chưa đủ căn cứ thì ghi NEEDS_REFERENCE, không chế expected numbers hoặc lấy output cũ làm chuẩn đúng duy nhất.
- [ ] Stop/hold/override/cancel chỉ ghi ownership và source assumptions liên quan nhánh đã đọc. Tách profile math khỏi scheduler/control integration; legacy driver sink là dependency phải loại khi port, không kết luận toàn controller bypass Shield từ một call site.
- [ ] Viết module-fit: profile construction/state/sampling dự kiến thuộc M-TRJ; planning/lifecycle/config/RT/driver responsibilities đối chiếu evidence, không ép mapping nếu dependency chưa hiểu. Mỗi responsibility ghi owner, inputs/outputs dạng mô tả, allowed dependencies, test location và unresolved boundary. Không tạo public API/header để lấp gap.
- [ ] Đưa disposition KEEP/ADAPT/BUILD/DEFER theo component kèm evidence/reason/risks/điều kiện thay đổi quyết định. Đề xuất đúng một next implementation slice hữu hạn hoặc kết luận chưa đủ evidence; chưa cấp grant và chưa hứa full motion. Gắn feature IDs hiện hành, M-TRJ/M-RT ownership và E1 mà không đổi manifest.
- [ ] Self-review semantic: nguồn/quote/range có thật, units/state/authority phân biệt; oracle không circular; no core source leakage; gaps không bị mô tả thành acceptance. Thêm debt ngoài scope khi có finding mới, giữ nguyên6 debt M2/SURVEY và2 STRUCT debt hiện có.
- [ ] Kiểm tra status/date/links/<=300lines trên3 deliverables, citation ranges và source hashes trước/sau. Kiểm tra6 HEAD/branch/index/status, product/header/build hashes, inherited docs/audit/protected9 giữ nguyên; root writes chỉ exact allowed files. Ghi verification.json rồi checkpoint/current state với actual checks, no runtime PASS/Claude PASS/commit claim.

## Done Criteria
1. Ba deliverables trả lời được code nào thực sự thuộc nhánh khảo sát, dependencies gì và evidence nào thiếu; có hash/range traceability, không kết luận từ tên class/comment đơn thuần.
2. Behavior/oracle matrix chỉ rõ input/units/state/limits, expected basis và gaps; không regenerate golden, nới tolerance hoặc khóa bug cũ thành hành vi đúng. Không có executed characterization claim.
3. Module-fit đủ quyết định phần nào đáng giữ/adapt/build/defer, đặt ở đâu và dependency nào phải tách. Nếu còn blocker, ghi finite next evidence requirement thay vì tạo API giả hoặc tuyên bố thiết kế đã hoàn tất.
4. Documentation checks/self-review có kết quả cụ thể. New product diff=0; tất cả6 HEAD/branch/index và inherited changes giữ nguyên; audit artifacts/protected9 không đổi. Giữ original CORE pending và PENDING_LINUX_HW.
5. CURRENT_STATE/checkpoint phân biệt source observation, proposed design và missing acceptance; không product/SDK/IP/ACL/RT/hardware acceptance, không local commit hoặc tự bắt đầu port sau bàn giao.

## Risks / Stop Conditions
Source cũ có thể thay đổi sau prior hash; report phải ghi phiên bản mới, không trộn ranges cũ. Thay đổi trong cửa sổ khảo sát thì đánh dấu evidence không ổn định và dừng kết luận phụ thuộc. Không truy đọc secrets/private để giải thích dependency.

Kết quả có thể là DEFER hoặc cần bổ sung oracle/license/dependency evidence. Đây là kết quả hợp lệ của khảo sát, không lý do nới scope/tolerance. Boundary chưa chốt được là gap phải giải quyết trước product implementation tương ứng.

Timing variability STRUCT-DEBT-02 và reviewer protocol STRUCT-DEBT-01 vẫn OPEN; khảo sát này không sửa hai vấn đề. Existing gate Windows PASS/FAIL của STRUCT-01 là lịch sử, không phải gate mới cho CHAR-01 hoặc bằng chứng Linux RT.

Deadline4h hết, phát hiện source ngoài allowlist cần thiết, hoặc Git/audit/protected integrity không giữ được: checkpoint phần đã xác minh và dừng phần phụ thuộc; không retry live model/new task để lấy quyền. Không tự sửa safety issue được phát hiện; ghi evidence và báo phạm vi xử lý riêng.

## Plan Self-Review / Approval Boundary
Lựa chọn đã thống nhất: bounded static motion survey + module-fit, trước executable characterization/port. Hai lựa chọn còn lại là mở thêm một đợt structure tổng thể (chưa có evidence cần thiết) hoặc port ngay (chưa có oracle/dependency proof); không chọn trong task này.

Plan bao phủ4 đầu ra user đã đồng ý: source map, behavior/oracle specification, boundary allocation và disposition. Không hỏi lại các quyết định thiết kế đó. Exact files/limits/branches/no-commit trên đây là phần reviewable cần user duyệt trước thực thi task; sau approval tự làm hết trong scope, không hỏi từng bước.

Lượt lập fence hiện tại chỉ tạo file plan này theo AGENTS11; không ghi CURRENT_STATE/DEBT/deliverables, không register batch/gọi model/sửa sản phẩm. Verification trước bàn giao phải xác nhận điều này. Không có Claude PASS và không tự dùng ngoại lệ STRUCT-01 cho CHAR-01.

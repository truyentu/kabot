# STRUCT-01 checkpoint
Trạng thái: LOCAL_DOCUMENTATION_COMPLETE_VIA_HUMAN_EXCEPTION; CORE_REVIEW_PENDING; no product grant/commit
Last updated: 2026-11-22

## Kết quả và phạm vi
Theo [ngoại lệ đã được user duyệt](STRUCT-01-docs-exception.md), đã tạo đúng ba README core từ payload có trước: src/README.md, src/trajectory/README.md, tests/README.md (61 insertions). Không thuật toán/classes/API/ABI/schema/build/dependency mới; trajectory chỉ reservation. App8 và perception6 README,18 logical modules,87 stable feature owners,4 static PTP/jog/weld/fault walkthroughs đã có. Existing repo structure được tái sử dụng, không tạo framework/repo mới.

[Structure entry](../../repo-docs/structure/README.md), [manifest](../../repo-docs/structure/modules.json), [module map](../roadmap/controller-module-map.md), [execution roadmap](../roadmap/controller-execution-roadmap.md) và index đã nối; current/reserved/OPEN tách rõ. HMI destination và canonical world/frame authority OPEN. SDK/artifact/ACL/source secrecy chưa được chứng minh; clone repo-docs riêng thiếu workspace-root roadmap/evidence, chưa standalone outsource bundle.

## Review và strict gate — kết quả đầy đủ
[Independent Codex review](../../debug_output/STRUCT-01/closure/independent-review.md): không có finding MAJOR/BLOCKER trong snapshot được review; không phải Claude PASS. Final handoff addendum và integrity evidence được lưu cùng thư mục closure.

Strict gate qua Git Bash, existing Visual Studio17 2022 x64 Release:
- [Lần đầu](../../debug_output/STRUCT-01/closure/gate.log) exit1: contracts2/2,core9/10; SafetyShieldTiming.NonsingularGeometryAndProcessUnder50us tại test_safety_coverage.cpp:217 có p50=7600ns,p99=51200ns,p999=213300ns,max=5979300ns; p99 phải<50000ns. Acceptance verdict100000/100000 vẫn pass. Hardware chưa được chạy trong lần này.
- [Diagnostic cố định3 lần](../../debug_output/STRUCT-01/closure/timing-diagnostic.log) cùng executable SHA256 trước/sau, không rebuild hoặc thay priority/affinity/test/threshold: p99=11900/11500/12800ns, cả3 PASS. [Metadata](../../debug_output/STRUCT-01/closure/timing-diagnostic.json) lưu hash/command. Chỉ chứng minh variability, chưa xác định root cause scheduler/load/host hay thuật toán.
- [Duy nhất một full strict recheck](../../debug_output/STRUCT-01/closure/gate-recheck.log), exit0: contracts2/2,core10/10,hardware4/4,protected9/9 PASS. Không gọi thêm lần gate để săn PASS. Lần đầu giữ nguyên, STRUCT-DEBT-02 OPEN; recheck không là evidence đã sửa timing issue, không chứng nhận Linux RT/GCC/HW.

[Final integrity verification](../../debug_output/STRUCT-01/closure/verification.json) ghi checks và diff. Sáu HEAD/branch không đổi, không real staged diff/commit; original source/header/build files, inherited strategic ROADMAP dirty bytes/diff, protected9 và toàn bộ preclosure audit artifacts giữ nguyên.6 debt M2/SURVEY OPEN; PENDING_LINUX_HW. Snapshot trước closure nằm debug_output/STRUCT-01/closure/before/.

## Audit pending và quyền hạn giữ nguyên
[Original grant](2026-11-22-STRUCT-01.json) SHA256 986d5d86f61b5a90cdad61502badf1e66bc8b42223076d02b2ede7fd191973cf. Start1795280829.986724, deadline1795295229.986724 (4h);5 fixed units MAP/APP/AI/CORE/HANDOFF,<=5 launches, không local commit. Ngoại lệ tài liệu không reset deadline/budget/grant và không cấp quyền triển khai kế tiếp.

CORE attempted launches plan2/code0/arbitration0,pending=[CORE]. First report protocol-invalid (missing verdict/malformed FINDING); approved recovery CLI0/protocol21 QUOTE_NOT_IN_PACKET, raw final PLAN_VERDICT: ESCALATE_HUMAN. [Recovery assessment](STRUCT-01-recovery-assessment.md) giữ references; reports/history/ledger/receipts không thay đổi. Không model retry/arbitration/new task ID hoặc manual PASS. Human exception đóng outcome documentation này, không biến report thành Claude PASS hoặc exempt future core code.

Tooling repair trước closure: exact patch ce88955d8dcfcdc0038a869ee0b6f90d476e0611376bf8c70c77dc02923faf50 trên4 file governance đã được duyệt, human bootstrap, unique manifest backup/reseal9/9;76/76 candidate và25/25 postdeploy checks PASS. Recovery vẫn lỗi nên reviewer reliability chưa được kết luận fixed. Closure không sửa tooling/governance/manifest.

## Bước kế tiếp được đề xuất — chưa kích hoạt
Bám execution roadmap: khảo sát→structure/boundaries→bounded characterization→KEEP/ADAPT/BUILD/DEFER→port/integration. CHAR-01 ưu tiên một nhánh joint profile/opt-in KRL PTP đã có source evidence: source/build/callgraph/license snapshot, input/units/limits/time/stop/override assumptions, independent oracle/case matrix và observed-vs-expected/gap decision. Chưa viết harness/test/port nếu chưa có scope phù hợp; không hứa một năng lực motion end-to-end ngay task đầu.

SDK-SLICE-01/RF-01..04 vẫn là lane E0 trước consumer integration/outsource, không bắt buộc đi trước independent profile characterization. E0..E7 exits giữ nguyên. Reviewer tooling và timing investigation cần phạm vi riêng nếu được chọn, không tự sửa safety source/governance trong task README. Không có NotebookLM notebook ID được dùng. Dừng sau bàn giao; không commit/push/merge/deploy/hardware hoặc mở grant mới.

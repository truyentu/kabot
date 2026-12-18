# ORCH-09 — Controlled protocol replay and system block comparison
Trạng thái: EVIDENCE_COMPLETE_ORCH06_PLAN_PASS — A/B fixture và system breakdown hoàn tất; review thật vòng2 PASS, chưa khẳng định chữa dứt điểm lỗi gián đoạn.
Last updated: 2026-11-21

## Task ID
ORCH-09. Không đổi/reset budget theo bộ HEAD ba repo sản phẩm.

## Goal
Giải thích chênh lệch149 byte system text và xác định CLI/wrapper có làm đổi response khi cùng payload/response đi trực tiếp hoặc qua relay hay không. Trước hết chạy fixture local không gọi model, rồi tối đa một review thật với metadata chi tiết nếu cần.

## Files Allowed
Diagnostic collector/tests/fixture/evidence dưới `debug_output/ORCH-09/`, plan này, `CURRENT_STATE.md`. Tái dùng collector ORCH-08 qua import, không sửa artifact cũ. Nếu root cause cần sửa file điều phối thì chỉ thực hiện bản sửa tối thiểu có evidence, test và reseal theo quyền hiện có; không tự sửa bộ luật milestone ORCH-06.

## Scope OUT
Không đổi model/provider/no-tools hoặc tiêu hao review bằng API ngoài wrapper; không sửa audit artifacts/ledgers/receipts root; không đọc/log credential hoặc raw auth headers. Không commit/push/merge hay sửa code sản phẩm. Không dùng kết quả fixture làm PASS thật.

## Risks
Fixture dùng clone local ba repo chỉ đọc source, không tạo commit và không sửa repo nguồn. `.audit` fixture nằm trong debug_output/ORCH-09 và được đánh dấu OFFLINE_FIXTURE_ONLY. Native CLI vẫn do bản copy wrapper gọi, endpoint127.0.0.1 với token giả và telemetry tắt. Không lưu request/body/header thô; payload replay chỉ trong RAM. System metadata chỉ ghi type/length/hash, so sánh prompt và phân loại boilerplate theo marker; không in text chưa xác định.

## Done Criteria
Offline A/B dùng cùng bytes request và response đã cố định cho nhánh relay, xác minh report CLI giống nhau (có tính newline) cho cả valid report và invalid tool markup. System block breakdown chỉ ra block prompt có/không khớp và block bổ sung. Root baseline9/9, HEAD/diff và ledger không đổi sau fixture. Sau kết luận offline, nếu chưa có nguyên nhân đủ để sửa thì không sửa wrapper theo phỏng đoán. Một review thật cuối qua wrapper có trace nâng cấp được tính đúng budget còn lại; exit21/20/2 dừng, không retry.

## Context
ORCH-08: qua relay một report NEEDS_FIX hợp lệ vòng1, sau sửa plan review trực tiếp lại tool-call invalid/Review only. Metadata tools0/model đúng nhưng chưa có system block breakdown. Prompt wrapper3289 byte, tổngsystem3438 byte, mọi biến thể strip/newline không khớp hash. Còn một vòng plan hợp lệ, không cấp thêm vòng bằng Task ID mới. PENDING_LINUX_HW giữ nguyên.

## Offline Evidence
Native CLI + copied wrapper được kiểm tra bằng hai API HTTP fixture nội bộ, token giả, không có model/provider bên ngoài. Do Git từ chối local upload-pack khác owner, fixture được tạo từ bundle xuất chỉ đọc và clone vào thư mục task; không thay global Git config hoặc repo nguồn. Không tạo commit.

Metadata tại `debug_output/ORCH-09/offline-1cc1c4d95a8b4dc785d0ce1d19bd22b2/metadata.json`: cả hai cặp A/B có SHA-256 request bytes giống hệt nhau và response SSE cố định. Bốn case đạt: invalid/direct21, invalid/relay21, valid/direct0, valid/relay0. Hash report CLI của mỗi cặp giống nhau và khớp fixture text cộng một newline. Kết quả exit0 là OFFLINE_FIXTURE_ONLY, không phải review sản phẩm hay quyền triển khai. Root audit/receipt/ledger/protected checksum không đổi sau bốn case.

System breakdown: block85 byte là `x-anthropic-billing-header`; block62 byte khớp literal public `You are a Claude agent, built on Anthropic's Claude Agent SDK.` (hash `0d7062851dd7bd7e66d4be4f12ac4951e3d2f587ec408295333a49963bd3f6b7`); block3289 byte khớp nguyên byte system-prompt wrapper. Hai newline nối block giải thích đủ149 byte chênh lệch. Billing metadata thay đổi giữa các process là lý do không so sánh hash tổngsystem như hash riêngprompt. Không ghi raw billing identifier hoặc text block không nhận diện.

Giới hạn: fixture kiểm tra đường parsing/serialization HTTP và có body replay byte-for-byte; không tái hiện TLS, compression hoặc routing của proxy thật. Không suy ra chỉ cần thêm relay là chữa được lỗi upstream. Unit privacy/metadata2/2 và collector privacy/framing3/3 PASS. Bước live tối đa một lần qua wrapper giữ nguyên model/tools/payload và chỉ bổ sung metadata system blocks; verdict phải đọc từ artifact thật, không từ fixture.

## Live Outcome and Handoff
Một lần gọi CLI/wrapper live đã hoàn tất: `PLAN_VERDICT: PASS`, vòng2/2, exit0. Report cố định tại `.audit/plan/history/20261121T143420-d61748a27e444746bffa21ce0e0553ae/review.md`; receipt tại `.audit/plan/latest_receipt.json` có plan SHA-256 `3e99573884f1397e8606db9880ac5c41a00a9860cd900f4d4695385f17f70ad7`. `./scripts/audit_claude.sh --check-plan docs/plans/2026-11-21-ORCH-06-milestone-autonomy.md` exit0, không gọi model. Hai finding MINOR không chặn; không sửa plan sau PASS.

Metadata live tại `debug_output/ORCH-09/metadata.1b9ac46b653448ce9efd48f7187817d0.json`: review chính gửi model claude-fable-5-2, tools0; system reviewer exact match3289 byte, SDK/billing blocks như fixture; response HTTP200/text/end_turn, không tool markup. Hash text upstream khớp report CLI sau bỏ đúng một newline cuối.

Trace đồng thời phát hiện CLI tự phát sinh một request phụ tới gemini-4-carbon (model cấu hình cho Haiku), tools0/system1066 byte không được phân loại; request này HTTP503, không có report. Một CLI invocation vì vậy có hai API requests, không thể dùng số lần wrapper invocation làm bằng chứng duy nhất cho số API requests/chi phí. Không đổi model trong task này, không phát lại request phụ, không suy đoán chức năng hoặc tác động của nó khi chưa có evidence. Cần đánh giá/tắt hoặc tính đúng các request phụ trước khi khẳng định quota tổng số lời gọi của milestone được kiểm soát; hiện chưa kích hoạt pilot. Đây là hạn chế cần đưa vào nghiệm thu triển khai ORCH-06, không dùng để tự thêm scope hoặc đổi provider.

Không có capture upstream của các lần lỗi trực tiếp trước đây, nên vẫn chưa quy được căn nguyên tool markup cho CLI/gateway/model hay transport; chỉ xác nhận fixture giữ response nguyên vẹn và lần live này thành công. Không coi PASS của thiết kế là chứng nhận đã khắc phục lỗi gián đoạn.

Giữ nguyên CURRENT_STATE.md và các file context sau receipt PASS để không làm receipt hết hiệu lực; trạng thái kết quả cuối đọc từ report/receipt và mục này. Chưa triển khai ORCH-06, chưa có milestone grant, không commit/push/merge. Người dùng cần duyệt đúng Scope Fence cuối trong plan trước triển khai; xác minh lại --check-plan trước khi bắt đầu thay đổi context/code. Không reset budget hoặc tạo HEAD để xin vòng mới.

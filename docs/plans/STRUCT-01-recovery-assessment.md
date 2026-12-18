# STRUCT-01 — recovery outcome and evidence assessment
Trạng thái: REVIEW_PENDING — không có valid plan PASS; chỉ giải trình, không mở khóa
Last updated: 2026-11-22

Một recovery CORE đã được người dùng duyệt và thực hiện qua wrapper sau exact-patch bootstrap/reseal. Recovery không thành công; không có quyền thử lại, arbitration trên report invalid hoặc thay grant/task để lấy lượt. Không tạo3 README core hay làm HANDOFF.

## Exact outcome
Report: [.audit recovery review](../../.audit/batches/STRUCT-01/tasks/CORE/plan/history/20261121T175415-74ef59cad0ba47118a27747bd67e135b/review.md).
Diagnostic: [protocol_error.json](../../.audit/batches/STRUCT-01/tasks/CORE/plan/history/20261121T175415-74ef59cad0ba47118a27747bd67e135b/protocol_error.json).
Report SHA256: `0a221b0c602b4c42daecd9c0b985fd1ba84b760eb4cc17c64ecbaa2472725ca2`.

CLI0; strict assessor protocol21 (`QUOTE_NOT_IN_PACKET`); host command reported process exit1. Raw final line là `PLAN_VERDICT: ESCALATE_HUMAN`; report không được accepted vì quote F1 không có nguyên văn trong packet. Không dùng raw verdict đó làm valid20/arbitration receipt, cũng không bỏ qua semantic escalation hoặc tự gán PASS.

F1 quote có `before adding 3 README files`; plan thực tế có `before adding3 README files`. Diagnostic xác định khác biệt bằng đối chiếu raw request, không sửa report. F2/F3 quote có trong packet. Full report được giữ nguyên; không chỉ thêm verdict hay normalize whitespace để qua validator.

## Assessment — không phải reviewer verdict thay thế
| Finding trong raw report | Evidence / việc chưa được kết luận |
|---|---|
| F1: không rõ quyền retry/budget | User đã duyệt recovery một lần; authorization.json giữ note hash, exact grant/plan/report/state và before-state. Wrapper đã reserve original launch thứ2, giữ deadline/start. Đây là evidence thi hành authorization; không có reset hoặc reuse invalid receipt. Không dùng giải trình để nhận raw report là PASS. |
| F2: roadmap update xung đột inherited dirty roadmap | Exact scope tách `docs/roadmap/controller-execution-roadmap.md` được sửa trong HANDOFF khỏi `repo-docs/roadmap/ROADMAP.md` phải giữ byte-identical. Root roadmap chưa versioned/standalone là gap đã ghi, không phải hai file cùng đường dẫn. HANDOFF hiện chưa chạy, cả hai vẫn như baseline. Future review cần đối chiếu đúng physical path và tách workspace navigation khỏi contractor publication. |
| F3: placeholder dependency có thể bị hiểu là API hiện có | READMEs root/app/AI nói skeleton, candidate/future boundaries và no new implementation. Một số dependency wording như public TRJ capability cần đọc cùng status/reservation; chưa có evidence consumer/API/runtime độc lập. Không tuyên bố đã loại hết ambiguity; không tự sửa app/AI sau failure trong repo đang dirty hoặc đóng debt SDK. |

## Remaining boundary
CORE calls: plan2/code0/arbitration0; pending=[CORE]. Original grant vẫn SHA `986d5d86f61b5a90cdad61502badf1e66bc8b42223076d02b2ede7fd191973cf`, start1795280829.986724/deadline1795295229.986724; phase plan đã hết2 lượt dù tổng batch chưa dùng hết5 invocations. Recovery permission đã tiêu hao, không refund. REPAIR plan vẫn pending; tooling được deploy bằng explicit human bootstrap exception, không Claude PASS.

Protocol/output phía reviewer chưa được chứng minh đã khắc phục. New diagnostic và one-use recovery hoạt động theo tests/live failure path, nhưng không bảo đảm model tuân thủ quote/format hoặc giải quyết findings. Không có wire/finish_reason của upstream để quy lỗi provider/CLI/truncation. Không đổi model/provider/tools/parser hoặc đọc credentials. Cần quyết định tiếp theo ngoài quyền recovery đã dùng; báo cáo này không tự cấp quyền đó.

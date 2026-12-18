# ORCH-08 — Trace reviewer protocol boundary
Trạng thái: AUTHORIZED_DIAGNOSTIC — người dùng đồng ý truy vết CLI/proxy/model sau ORCH-07.
Last updated: 2026-11-21

## Task ID
ORCH-08. Task chẩn đoán đường giao thức, không reset budget theo bộ HEAD.

## Goal
Dùng một relay loopback tạm để quan sát metadata request CLI thực gửi và kiểu response proxy thực trả. Xác định tool-call là tool_use của giao thức hay text do upstream tạo, xác minh model/tools. Không giả lập verdict hoặc sửa response để đạt PASS.

## Files Allowed
`debug_output/ORCH-08/protocol_trace.py`, `debug_output/ORCH-08/test_protocol_trace.py`, metadata JSON đã lọc trong cùng thư mục, `CURRENT_STATE.md`, và plan chẩn đoán này. Chưa sửa bất kỳ file niêm phong nào trong task này. Nếu evidence cho thấy cần sửa ngoài phạm vi thì trình thay đổi cụ thể; không tự đổi model/provider/auth.

## Scope OUT
Code sản phẩm, ORCH-06 implementation, thay model/no-tools, sửa/nới verdict, audit history/ledger/receipt bằng tay, secrets/credential files, ghi request/response/header xác thực thô, cài package, commit/push/merge. Chỉ chuyển tiếp credential hiện có dưới dạng opaque trong bộ nhớ; không đọc/in/lưu giá trị.

## Risks
Relay chỉ bind127.0.0.1; upstream HTTPS xác minh certificate mặc định. Không theo redirect sang host khác. Child env chỉ thay endpoint sang relay, không sửa cấu hình toàn cục. Headers được chuyển tiếp nguyên dạng ngoại trừ hop-by-hop/Host/Accept-Encoding; không log headers. Metadata chỉ ghi model, tool count/name, role/type, hash/length và bool tool markup, không ghi nội dung messages/text/tool input. Một lần model call qua wrapper; mọi exit lỗi vẫn phải dừng, không retry để săn PASS.

## Done Criteria
Test privacy bằng sentinel giả và stream chia nhỏ phải PASS. Baseline9/9 không đổi. Capture request/response metadata của một lần gọi wrapper --plan ORCH-06; không dùng API thay wrapper hoặc tự gọi claude. Đối chiếu model/tools thực, kiểu block response, stop_reason, HTTP status và report CLI; kết luận trong giới hạn evidence. Nếu wrapper21 thì ghi nhận thất bại, không có verdict PASS, dừng và báo người dùng. Ba repo sản phẩm giữ HEAD/diff0 và PENDING_LINUX_HW.

## Context
ORCH-07 đã tắt settings sources và auto memory/CLAUDE.md; 33 test PASS, checksum9/9. Review thật vẫn ra text code_execution tool markup, CLI0/wrapper21; chưa có evidence wire-level. Existing proxy endpoint gatecheap.vn, không có credential trong URL. Wrapper/model/guard hiện có giữ nguyên cho phép so sánh.

## Observed Results
- Privacy/framing tests3/3 PASS. Relay metadata: `debug_output/ORCH-08/metadata.d72c6883359c4ac380ab0552252b73fd.json`; request đúng model claude-fable-5-2/tools0, response HTTP200/text/end_turn, không tool markup. Report hợp lệ NEEDS_FIX vòng1 tại `.audit/plan/history/20261121T141256-ea6a662267a24f2f8550409f9d12823d/review.md`.
- Hash text response khớp report CLI sau bỏ đúng một newline cuối. Hash tổng system text không khớp riêng prompt wrapper; chưa có breakdown block để xác định vì sao. Không khẳng định request chỉ chứa riêng prompt wrapper.
- Đã sửa plan ORCH-06 theo F1 và làm rõ hai MINOR, không triển khai code. Lần review kế qua wrapper trực tiếp không relay lại exit21: `.audit/plan/history/20261121T141603-8ab4d2f1f326481cbe634cb269a059b1/review.md`, tool invalid/Review only. Dừng, không retry; latest receipt cũ vẫn NEEDS_FIX/vòng1 và không chứng nhận plan mới.
- Chưa xác định căn nguyên hoặc bảo đảm lỗi đã hết. Relay thay transport/headers và lần gọi khác thời điểm/context, nên kết quả khác nhau chưa chứng minh relay là bản sửa. Không đổi model/provider/guard, không sửa thêm file niêm phong; baseline9/9 và product HEAD/diff cần được xác nhận khi bàn giao.

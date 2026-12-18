# SDK-SLICE-01 — hồ sơ phân xử evidence gốc
Trạng thái: TECHNICAL_ASSESSMENT_COMPLETE; HUMAN_DISPOSITION_PENDING; REVIEW_PENDING_UNCHANGED
Last updated: 2026-11-22

## Task ID
SDK-SLICE-01 / CONTRACT-PKG, đối chiếu evidence gốc. Không phải review unit hoặc grant thay thế.

## Goal
Đưa ra kết luận có thể kiểm chứng để người dùng phân xử; không tự nhận quyền Human Arbitration hoặc tạo Claude PASS.

## Files Allowed
Hồ sơ này và proposal AUDIT-COVERAGE-01 trong docs/plans/. Chỉ tài liệu; không sửa bản plan/context đã gửi reviewer.

## Scope OUT
Không retry/recover/arbitrate live model, sửa grant/state/report/receipt, reset deadline/quota, triển khai SDK, commit hoặc sửa governance.

## Context
Run gốc: `debug_output/SDK-SLICE-01/workspace/.audit/batches/SDK-SLICE-01/tasks/CONTRACT-PKG/plan/history/20261122T061215-0f7c343377b64d2e949abf99bf28894c/`.

| Artifact | SHA-256 |
|---|---|
| grant.json | a6c9f2416706349aa529a34a78edcb7bd085c79865941f06791962a4b63071a8 |
| state.json tại đối chiếu | bffe47b2660b4708269f066a2874959adcae78238910f2941c14debee7a8c18b |
| request.txt | 75292209323de688ab1df3c37929ff8afbbc47a1445a7eb6aeba95918aa59c4b |
| review.md | 1b4d2283dbcabd7c00f1a1dcb7eeccd6fc7d0475db8df699c8d125b620e54464 |

## Kết luận kỹ thuật đề nghị

| Nội dung | Kết luận | Căn cứ và hệ quả |
|---|---|---|
| F1: repo-docs thiếu trong scope | Bác nhận định này | Batch scope và CONSUMER-ACCEPT scope đều chứa repo-docs/tests/sdk_consumer/. |
| F1: repo-docs thiếu trong bases | Là giới hạn schema, không phải tự ý vượt grant | load_grant bắt bases bằng đúng TARGET_REPOS gồm ba repo lõi; thêm repo-docs sẽ bị schema hiện tại từ chối. Hardware base cũng bắt buộc dù không có diff. |
| Review consumer trong repo-docs | Giữ là gap thật, chặn nghiệm thu consumer | collect, validate_batch_scope, code_snapshot và check-code chỉ thu/kiểm ba repo lõi. Scope có path không đồng nghĩa diff được audit. |
| F2: APPROVED_FOR_EXECUTION | Chấp nhận lỗi wording của Codex | Phải phân biệt HUMAN_SCOPE_APPROVED và PLAN_REVIEW_PENDING. Executor thực tế chưa sửa product; không có bằng chứng bypass đã xảy ra. |
| F3: Files Allowed không đồng nhất | Giữ làm yêu cầu làm rõ | Bản plan có nhiều danh sách; grant còn dùng prefix rộng hơn exact files. Không tự sửa frozen grant để khắc phục. |
| F4: số file/diff | Góp ý không chặn tự thân | AGENTS5 đặt trần 800 dòng/unit; 2–5 file và 150–400 là hướng dẫn. Không tự đặt 500 thành trần bắt buộc. |
| F5: fail-closed assertions | Giữ mục tiêu; kiểm chứng tên API trước khi viết test | Cần assert riêng từng fault/public result theo header thực tế, không sao chép tên trường/enum do reviewer gợi ý nếu chưa tồn tại. Chưa triển khai test. |
| QUOTE_NOT_IN_PACKET | Xác nhận | F1.quote không là substring nguyên văn trong request; F2–F5 có. Không sửa report hoặc nới parser để hợp thức hóa. |

Report raw kết thúc `PLAN_VERDICT: ESCALATE_HUMAN`, nhưng verdict được wrapper chấp nhận vẫn là protocol-invalid exit21, không phải accepted semantic verdict hoặc PASS. AGENTS25 và begin_plan_recovery từ chối recovery khi raw report có escalation này. Kết luận kỹ thuật không xóa pending và không tự cho phép review lại.

## Risks
Sai lầm cần tránh: mở grant mới cho cùng nội dung để lấy lượt; diễn giải đồng ý với bản đánh giá là cấp ngoại lệ; coi scope approval là plan PASS; sửa schema chỉ để thêm base mà bỏ sót diff/index/receipt; đổi model/parser/no-tools để săn PASS.

## Done Criteria
Đã đối chiếu claim với request/grant và implementation wrapper. Hồ sơ sẵn để người dùng quyết định về evidence; chưa có human decision đích danh chấp nhận/bác từng điểm hoặc ngoại lệ triển khai. SDK giữ REVIEW_PENDING, plan1/code0/arbitration0, dependents chưa chạy. Proposal governance độc lập ở [AUDIT-COVERAGE-01](2026-11-22-AUDIT-COVERAGE-01.md).

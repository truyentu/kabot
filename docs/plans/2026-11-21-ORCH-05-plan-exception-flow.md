# ORCH-05 — Plan review human-on-exception
Trạng thái: APPROVED_DESIGN — người dùng đồng ý cơ chế 2026-11-21; triển khai task điều phối riêng.
Last updated: 2026-11-21

## Task ID
ORCH-05. Không đổi HEAD/Task ID để tạo lại budget; không sửa code sản phẩm.

## Goal
MINOR không chặn review plan; finding có quote kiểm tra được; tối đa một lượt phân xử độc lập cho bất đồng sau NEEDS_FIX. Giữ nguyên code audit, safety gate, quyền duyệt Scope Fence và human review trước hardware/merge safety.

## Files Allowed
AGENTS.md; scripts/audit_claude.sh; .claude/prompts/auditor_system.md; scripts/test_plan_review.py; CURRENT_STATE.md. Tài liệu plan/rebuttal trong docs/plans theo ngoại lệ tài liệu. Không sửa scripts/lock_rules.sh trong task này; chỉ gọi nó theo ủy quyền reseal đã duyệt.

## Scope OUT
Code/core/contracts/hardware, audit code, threshold/test sản phẩm, commit/push/merge, đổi model hoặc tools, sửa/xóa báo cáo/lịch sử/bộ đếm cũ. Không cấp quyền tự triển khai sản phẩm khi chưa có duyệt Scope Fence.

## Risks
- Không suy luận verdict từ giọng văn: structured FINDING có id/severity/location/quote/trigger/impact/verification; quote phải tồn tại trong packet. PASS với MAJOR/BLOCKER là lỗi protocol; BLOCKER không bị hạ thành MINOR bằng parser.
- Với chỉ MINOR, policy có thể cho phép PASS dù raw model ghi NEEDS_FIX: giữ nguyên report và ghi rõ quyết định policy trong receipt, không đổi report thành model PASS.
- Phân xử dùng lời gọi Claude mới, không session/tools, model ghim như reviewer; đây là context độc lập, không bảo đảm lỗi hai lần độc lập thống kê.
- Chỉ phân xử raw NEEDS_FIX; ESCALATE_HUMAN thật không tự chuyển thành PASS. Mọi lỗi CLI/protocol của phân xử vẫn tiêu hao lượt phân xử đã dành, không retry ngầm.
- Trước phân xử, receipt gốc phải khớp HEAD và hash plan; request lịch sử phải chứa đúng plan và cùng public headers/diff hiện tại. Policy/context thay đổi phải được đưa đầy đủ vào packet phân xử và receipt mới, không tái sử dụng PASS cũ.
- Một lượt phân xử theo cùng SHA-256 bộ HEAD, độc lập hai vòng primary và audit code; lưu report/receipt/ledger riêng. Reseal không reset bất kỳ budget nào.

## Done Criteria
- Regression RED rồi GREEN: minor nonblocking; quote sai bị từ chối; MAJOR vẫn chặn; không auto xử lý ESCALATE_HUMAN; một lượt phân xử kể cả protocol fail; receipt hết hiệu lực khi đổi plan/code/context/rebuttal/primary evidence; history và primary/code budgets không bị sửa.
- CLI: `./scripts/audit_claude.sh --arbitrate-plan <plan.md> <rebuttal.md>`; check receipt chung qua `--check-plan <plan.md>`.
- Nếu phân xử PASS, receipt riêng đủ điều kiện trình người dùng duyệt đúng Scope Fence; không tự triển khai. Nếu phân xử giữ vấn đề nghiêm trọng hoặc không đủ bằng chứng thì exit20, dừng báo người dùng.
- 18 test cũ giữ mục đích bảo vệ; test NEEDS_FIX dùng structured MAJOR fixture theo protocol mới, không bỏ assertion. Thêm regression cho cơ chế mới, syntax PASS.
- AGENTS.md <60 dòng; chỉ reseal các thay đổi đã được duyệt, lưu manifest cũ tên riêng và xác minh9/9; chạy thử phân xử M2-03 bằng wrapper, không gọi trực tiếp claude.

## Context
Người dùng đồng ý thiết kế human-on-exception sau ORCH-04. M2-03 đã dùng2 vòng primary trên HEAD core36bf7c7/contracts053982f/hardwarec2957ce; raw report cuối NEEDS_FIX, receipt exit20. Finding sign không khớp công thức a_i=sign_i*z đang có; góp ý trạng thái là MINOR. Không reset các vòng đó: dùng đúng một lượt phân xử mới được người dùng duyệt trong ORCH-05. Các report cũ vẫn nguyên vẹn.

## Steps
1. Ghi Task/scope; bổ sung regression trước sửa wrapper và xác nhận RED.
2. Thêm kiểm tra finding có evidence và policy MINOR; giữ code audit bất biến.
3. Thêm dispatch phân xử, kiểm tra provenance, khóa chung, ledger một lần, fresh CLI context, report/receipt riêng và check-plan hỗ trợ receipt mới.
4. Cập nhật prompt/rules theo quyền đã duyệt; chạy toàn bộ regression/syntax; kiểm tra diff và artifact trước đó.
5. Sao lưu manifest, gọi lock_rules.sh, xác minh9/9. Chuẩn bị rebuttal M2-03 trong docs/plans rồi gọi wrapper phân xử một lần. Không thay plan sau quyết định; dừng theo verdict.

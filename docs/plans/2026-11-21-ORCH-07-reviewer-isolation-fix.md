# ORCH-07 — Isolate plan reviewer configuration
Trạng thái: AUTHORIZED_FIX — người dùng yêu cầu tiến hành sửa lỗi reviewer ORCH-06; không cấp quyền triển khai milestone.
Last updated: 2026-11-21

## Task ID
ORCH-07. Giữ nguyên bộ HEAD M2-03/contracts/hardware; đổi Task ID không reset bất kỳ budget nào.

## Goal
Đóng khe hở nạp cấu hình và chỉ dẫn ngoài packet của tiến trình review plan/phân xử; kiểm thử rồi review lại phương án ORCH-06 bằng wrapper. Không coi việc cô lập CLI là bảo đảm proxy/model sẽ không còn xuất tool-call.

## Files Allowed
`scripts/audit_claude.sh`, `scripts/test_plan_review.py`, `CURRENT_STATE.md`. Plan này và debug_output baseline là tài liệu/evidence hỗ trợ. Thay đổi file niêm phong wrapper được người dùng cho phép trong task sửa lỗi riêng; reseal theo ủy quyền có điều kiện hiện có, lưu manifest cũ nguyên byte tên riêng trước khi gọi lock_rules.sh.

## Scope OUT
Không triển khai ORCH-06, không sửa code sản phẩm, AGENTS.md, prompt, gate, lock script, model/tools, proxy/auth/settings toàn cục hoặc budget/verdict validation. Không retry ngầm, không sửa artifact cũ, không commit/push/merge, không đọc credential/secrets.

## Risks
Lỗi thật là CLI exit0 nhưng output chứa tool-call invalid/str_replace, không có report hợp lệ. Wrapper đã chặn đúng exit21. Chưa có evidence wire-level để quy trách nhiệm cho riêng gateway hay model. Native CLI 2.1.168 hỗ trợ --setting-sources và các cờ môi trường disable CLAUDE_MDS/auto-memory; cấu hình cũ không tắt các nguồn này. --bare không dùng vì nó thay đổi cơ chế auth, không phù hợp quyền giữ auth hiện có.

## Done Criteria
Giữ 31 regression hiện có. Thêm RED/GREEN test cho review và arbitration: settings sources rỗng; child env tắt CLAUDE.md/rules và auto memory; proxy/auth env được chuyển nguyên dạng; parent env không bị sửa; model strict/no-tools không đổi. Tool-call vẫn exit21, giữ raw artifact, không tiêu hao vòng hợp lệ hoặc retry. Code audit không đổi cấu hình. Syntax PASS; baseline reseal9/9; product HEAD/diff không đổi. Sau đó gọi duy nhất wrapper --plan cho ORCH-06; exit0/10/20/21 xử lý đúng luật hiện có, không bảo đảm trước verdict. Không thay plan ORCH-06 để ép PASS.

## Context
Artifact lỗi gốc: `.audit/plan/history/20261121T133945-ace4286ad16a4e47a85aad58ed6d9098/review.md`. Tool str_replace không có trong request; no-tools có trong argv wrapper. Các lần trước với cùng model từng trả NEEDS_FIX hợp lệ, nên lỗi có tính không ổn định. Không đọc cấu hình mật ngoài workspace; chỉ xem package metadata và implementation public của CLI để xác nhận cờ hỗ trợ. M2-03 đã commit7f35b9d; contracts053982f/hardwarec2957ce giữ nguyên; PENDING_LINUX_HW vẫn mở.

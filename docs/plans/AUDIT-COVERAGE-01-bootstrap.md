# AUDIT-COVERAGE-01 — exact-patch bootstrap
Trạng thái: HUMAN_APPROVED; DEPLOYED_RESEALED_VERIFIED; NO_CLAUDE_CODE_PASS
Last updated: 2026-11-22

## Task ID / Goal
AUDIT-COVERAGE-01 deployment continuation: áp dụng đúng patch đã kiểm chứng, không mở rộng candidate hoặc product scope.

## Authorization / Context
Người dùng trả lời “đồng ý duyệt” sau báo cáo cuối đề nghị ngoại lệ bootstrap đúng patch, sao lưu manifest và reseal 9 checksum. Đây là explicit approval cho bước triển khai này, không phải Claude code PASS. Metadata này ghi lại approval trong hội thoại, không tự chứng minh authorization.

Patch SHA256: `81ecdd2cf55bc11c1604c2e064909dd3fbec73b6e10a91d426f3b6502e51a7ed`.
Nguồn: debug_output/AUDIT-COVERAGE-01/candidate.patch và patch-manifest.json; kết quả 113/113 offline tests; docs/surveys/AUDIT-COVERAGE-01-results.md.

## Files Allowed
- scripts/audit_claude.sh
- scripts/test_plan_review.py
- docs/milestone_workflow.md
- Manifest .audit/protected_checksums.sha256 chỉ cho archive tên duy nhất, exclusive reseal qua scripts/lock_rules.sh và verify 9 checksum.
- Evidence debug_output/AUDIT-COVERAGE-01/, checkpoint/results, CURRENT_STATE.md và DEBT.md cho trạng thái triển khai.

## Scope OUT
Không sửa candidate hoặc patch; không sửa governance khác, product code, model/parser/tools/provider, budgets/deadlines, grant/report/receipt/counter/history cũ. Không gọi model, không đăng ký grant mới, không recovery/retry SDK/CHAR/META/STRUCT; không commit/push/merge/hardware. Không biến bootstrap thành Claude code PASS. Root-governance code collector chưa được giải quyết bởi patch này.

## Risks
Áp sai bytes hoặc reseal ngoài ba file sẽ vượt approval. Xác minh before/after hashes và bảo toàn originals trước khi apply. Nếu strict gate thất bại, giữ log và báo failure; không nới test/tolerance. SDK semantic escalation/pending vẫn nguyên trạng.

## Done Criteria
Preflight baseline khớp; apply đúng ba file và after hashes; manifest cũ archive không ghi đè; lock_rules.sh chạy qua Git Bash thành công và checksum 9/9. Bash/Python syntax, regression coverage hậu triển khai và strict Windows/MSVC Release gate có evidence. Sáu repo và audit history/ledger cũ giữ nguyên ngoại trừ manifest mới đã duyệt. Giữ PENDING_LINUX_HW. Báo trạng thái thực, không tuyên bố Claude code PASS hoặc product continuation.

## Execution evidence
Người dùng “đồng ý duyệt” đã cấp ngoại lệ bootstrap đúng patch SHA256 `81ecdd2cf55bc11c1604c2e064909dd3fbec73b6e10a91d426f3b6502e51a7ed`, sao lưu manifest và reseal9. Đã áp đúng ba file/507 dòng thêm+xóa; hashes khớp candidate. Manifest cũ nguyên byte tại `.audit/protected_checksums.AUDIT-COVERAGE-01.20261122T082304Z.d98c7886f6674727aaee2f7d9a920902.sha256`. lock_rules.sh qua Git Bash exit0; checksum9/9.

Hậu triển khai: Bash/embedded Python/test syntax PASS;25/25 regression coverage+cleanup PASS; strict Windows/MSVC Release gate PASS contracts2/2,core10/10,hardware4/4. Candidate full suite113/113 PASS trước triển khai, không chạy lại full suite với cùng bytes. Preflight giữ nguyên6 repos/215 files; hậu triển khai6 repos và211 baseline files ngoài đúng4 paths (ba file được duyệt + manifest) không đổi. Không sửa report/receipt/counter/grant/deadline cũ; COVERAGE calls plan1/code0/arbitration1,pending=[] giữ nguyên.

Không có Claude code PASS; bootstrap chỉ là ngoại lệ human-approved. Repo-docs opt-in v2 coverage đã triển khai cho future grants, chưa có live consumer audit/acceptance. Root-governance code collector còn thiếu; AUDIT-DEBT-01 vẫn OPEN phần này. SDK/CHAR/META/STRUCT pending không mở lại, không commit/push/merge/hardware; PENDING_LINUX_HW giữ nguyên.

Evidence: debug_output/AUDIT-COVERAGE-01/deployment.json, postdeploy-tests.log/.json, postdeploy-gate.log/.json, postdeploy-syntax.json, postdeploy-integrity.json. Lần gọi syntax đầu có option igncr không được Git Bash hỗ trợ; log giữ nguyên, lệnh bash -n chuẩn exit0 sau đó, không sửa source.

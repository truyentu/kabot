# REVIEW-REPAIR-01 — exact offline patch / bootstrap exception
Trạng thái: USER_APPROVED_BOOTSTRAP_DEPLOYED; CORE_RECOVERY_FAILED_REVIEW_PENDING
Last updated: 2026-11-22

Execution: user “Duyệt bootstrap exact patch và tiếp tục”; exact4-file patch applied, reseal9/9. One CORE recovery used and failed quote validation; no CORE/HANDOFF materialization. Earlier pre-deployment conditions below are the approved proposal/history; latest status in CURRENT_STATE.

## Task ID
REVIEW-REPAIR-01 / one-time bootstrap, không tạo unit/grant/model budget mới.

## Goal
Cho phép áp dụng đúng patch recovery đã chuẩn bị, khi đường mandatory plan review của chính repair cũng trả output sai protocol. Đây là human exception rõ ràng cho deployment tooling; không coi malformed review thành PASS hoặc thành Human Arbitration của một verdict hợp lệ.

## Files Allowed
Đúng4 file đã được user duyệt trước: `scripts/audit_claude.sh`, `scripts/test_plan_review.py`, `AGENTS.md`, `docs/milestone_workflow.md`.
Exact diff: [proposed.patch](../../debug_output/REVIEW-REPAIR-01/proposed.patch).
Before/candidate SHA256: [patch-manifest.json](../../debug_output/REVIEW-REPAIR-01/patch-manifest.json).
Final evidence: [candidate-verification.json](../../debug_output/REVIEW-REPAIR-01/candidate-verification.json),76/76 PASS trong248.138s; hashes không đổi trong run.
Candidate sources: debug_output/REVIEW-REPAIR-01/candidate/; các file khác trong fixture chỉ là input tests, không deploy.

## Scope OUT
Không thay strict parser/assessor (AST được đối chiếu nguyên vẹn), model/provider/auth/tools. Không tự sửa/add verdict hoặc chuyển report invalid thành NEEDS_FIX/PASS. Không bypass review/gate của CORE. Không sửa/reset report,receipt,counter,grant bytes,deadline hoặc pending bằng tay. Không tạo review unit mới để lấy lượt cho CORE/REPAIR. Không commit/push/merge/deploy ứng dụng/hardware/product algorithms.

## Risks
Một plan recovery mới có thể vẫn invalid hoặc không PASS; sửa wrapper chỉ tạo diagnostic/recovery có kiểm soát, không chứng minh nguyên nhân upstream hoặc bảo đảm model tuân thủ format. Human note/reference không phải crypto-authentication. Deadline STRUCT-01 không gia hạn:1795295229.986724 (2026-11-21 21:07:09 UTC / 2026-11-22 04:07:09 Asia/Saigon). Hết giờ/quota thì dừng, không tạo grant thay thế.

## Done Criteria
1. User duyệt **một ngoại lệ bổ sung** với AGENTS22 (`--plan PASS` và `--check-plan` trước triển khai) chỉ cho deployment exact4-file tooling patch trong manifest. Quyền sửa4 file/reseal/one CORE recovery đã được duyệt; không xin lại những quyền đó. Không giả rằng review REPAIR đã PASS.
2. Final candidate regression giữ61 tests cũ +15 tests mới, RED đã quan sát trước implementation và trước fix finding độc lập; candidate sources không đổi trong full run. Xem candidate-regression-final.json/log sau khi kết thúc. Python/Bash syntax PASS, unchanged strict validator AST, independent exact-patch review: [independent-review.md](../../debug_output/REVIEW-REPAIR-01/independent-review.md).
3. Independent MAJOR về MINOR-only NEEDS_FIX đã có RED và được sửa: chỉ literal fresh PLAN_VERDICT: PASS mới resolve recovery; global MINOR policy không đổi. Targeted25/25 checks PASS sau fix. Baseline strict gate Windows/MSVC Release PASS contracts2/2,core10/10,hardware4/4; đây chưa phải evidence deployed repair.
4. Sau explicit bootstrap approval: verify current original/candidate hashes; copy đúng4 file; backup current manifest tên timestamp+UUID không ghi đè; chạy lock_rules.sh qua Git Bash và verify9/9. Preserve failed review reports, REPAIR pending/state/counters, legacy127 artifacts. Không ghi giả Claude PASS cho repair; ghi accepted via human bootstrap exception nếu được duyệt.
5. Chạy checks sau apply rồi dùng **duy nhất recovery đã được duyệt** cho original STRUCT-01/CORE, original grant/plan, state/report hashes mới nhất. Wrapper lưu new authorization/before-state, reserve original plan launch thứ2 trước CLI. Chỉ literal fresh valid PASS/unchanged context resolve pending; NEEDS_FIX/ESCALATE/error/timeout/crash giữ blocked và dừng. Không sửa REQUIREMENTS của CORE để né reviewer.
6. Nếu recovery PASS: --check-plan fresh; tạo3 README core đúng original scope; add-N đúng3 file; strict Windows gate và code audit wrapper; chỉ sau code PASS làm HANDOFF/roadmap/manifest/status/debt navigation. No commit. Gate/test failure thường tự sửa trong scope; model protocol failure không retry. CORE product behavior/build/ABI vẫn không đổi.

## Context / evidence
User đã trả lời “Duyệt 4 file, reseal và recovery một lần”. Trong bước mandatory review trước live edit, REPAIR plan review lại malformed: FINDING objects nối bằng `+ "; " + FINDING:` dù có PLAN_VERDICT: NEEDS_FIX. Strict validator trả protocol21; không nhận finding/verdict đó là valid review. Artifact: [.audit repair review](../../.audit/batches/REVIEW-REPAIR-01/tasks/REPAIR/plan/history/20261121T173033-41e735c6120441d880d50e44e02f55e0/review.md). REPAIR attempted plan1/code0/arbitration0 và pending; không retry hoặc reset. Original CORE cũng giữ nguyên plan1/pending; quyền recovery CORE chưa sử dụng.

Bốn file live vẫn nguyên byte trước repair; chỉ fixture offline được sửa. Patch khoảng317 dòng thêm+xóa, core/contracts/hardware product diff0. Chưa reseal, chưa chạy CORE recovery, chưa tạo3 core README hoặc sửa HANDOFF. Với quy định hiện hành, không thể tự áp patch thiếu mandatory plan PASS; bootstrap approval này là bước cuối trước deployment, không phải lời yêu cầu duyệt lại scope sản phẩm.

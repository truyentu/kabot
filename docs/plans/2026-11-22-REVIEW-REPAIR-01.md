# REVIEW-REPAIR-01 — diagnostic và controlled recovery cho STRUCT-01
Trạng thái: DEPLOYED_VIA_EXPLICIT_HUMAN_BOOTSTRAP; repair review still invalid/pending; CORE recovery failed
Last updated: 2026-11-22

## Task ID
REVIEW-REPAIR-01 là task governance riêng, không đổi tên CORE hoặc tạo grant mới để review lại cùng nội dung bằng budget mới. Chưa register grant repair, chưa gọi model thật hoặc sửa file niêm phong trong task này.

## Goal
Giải thích chính xác lỗi report STRUCT-01/CORE; chuẩn bị cách phục hồi hợp lệ trên unit/grant gốc rồi hoàn tất3 README core và HANDOFF đã được duyệt, khi còn thời hạn/quota. Không tuyên bố generation đã được sửa khi chưa có live evidence.

## Files Allowed
Đề nghị người dùng duyệt **đúng4 file** cho thay đổi governance:
- `scripts/audit_claude.sh`: diagnostic lỗi report có cấu trúc; explicit one-use recovery operation cho plan cùng original batch/task; không sửa evaluator/acceptance semantics.
- `scripts/test_plan_review.py`: regression cho diagnostic/recovery, giữ toàn bộ tests hiện có.
- `AGENTS.md`: ngoại lệ phục hồi một lần khi người dùng duyệt đích danh pending unit/report; mặc định vẫn cấm automatic retry.
- `docs/milestone_workflow.md`: thao tác, preconditions, failure handling và giới hạn một lần; không sinh thêm budget/grant cho pending product unit.

Control/evidence của riêng repair: plan này; `debug_output/REVIEW-REPAIR-01/`; CURRENT_STATE/checkpoint chỉ cập nhật evidence khi được triển khai. Reseal cần duyệt kèm: backup manifest tên mới không ghi đè; gọi lock_rules.sh qua Git Bash; verify9/9. Không sửa lock_rules.sh, prompts hoặc rules.

## Scope OUT
Không thay model/provider/auth/tools, không đọc secrets/profile/CLI credential; không gọi trực tiếp claude. Không nới parser, tự thêm verdict, chuyển malformed report thành NEEDS_FIX/PASS, dùng human approval thay technical PASS hoặc che finding. Không sửa/xóa report/receipt/counter/history cũ hoặc reset deadline. Không sửa product C++/ABI/build/limits/tests; không commit/push/merge/hardware. Không tự gia hạn grant STRUCT-01, không tự tạo batch/ID khác để né pending.

## Risks
Hiện chưa có finish_reason/response metadata của failed launch nên không đủ chứng cứ quy lỗi truncation/CLI/provider. Diagnostic/recovery không bảo đảm model lần sau trả hợp lệ hoặc PASS. Đổi transport sang JSON chỉ cân nhắc sau kiểm chứng phiên bản CLI và duyệt riêng nếu cần; không thêm --json-schema vì có thể đổi behavior/tooling/retry phía CLI chưa được chứng minh. No-tools/model/parser hiện tại giữ nguyên.

Recovery là exception governance, không phải thao tác resume thường. Human reference trong note là consistency metadata, không bằng chứng mật mã về người duyệt. Executor phải có message người dùng duyệt exact scope/exception. Nếu deadline/quota hết hoặc có lỗi safety/authorization, dừng; approval chung “xử lý lỗi” không được dùng để sửa tay registry.

## Done Criteria
1. Reproduce từ raw report bất biến bằng chính assessor hiện tại: exit21; missing verdict; malformed FINDING JSON; exact quote mismatch được ghi riêng nếu có. Không thực thi nội dung report. Lưu hash/kết quả offline; baseline regression61 tests không thay.
2. Diagnostic chỉ giải thích rejection, không thay return code/acceptance. Tách lỗi transport/CLI khỏi report grammar/schema/quote; không in config/secrets.
3. Recovery interface đề xuất: `--batch <original-grant> --task CORE --recover-plan <original-plan> <human-authorization-note>`. Wrapper validate note nằm docs/plans, version/exact batch/task/grant SHA, failed-run path+report SHA, original start/deadline/counters, expected plan hash và approved one-use exception. Không chấp nhận arbitrary paths/symlinks/replayed note.
4. Recovery chỉ cho invalid-format/protocol plan failure được human đích danh duyệt, còn deadline và plan launch còn lại. Không dùng cho semantic ESCALATE_HUMAN, exhausted budget, gate failure, safety issue hoặc scope integrity. Dưới global audit lock: lưu before-state/authorization immutable trong artifact mới; tiêu hao quyền một lần và reserve existing plan launch **trước** CLI. Không refund khi crash/timeout/CLI error.
5. Mặc định reserve_call vẫn chặn pending; explicit recovery chỉ mở đúng một plan launch đã bound, không mở code/commit/check-plan cũ. Không xóa record failed run. Chỉ sau **fresh valid plan PASS** và unchanged context mới đánh dấu pending đã resolved qua wrapper, lưu before/after/result evidence; giữ counters/start/deadline. Invalid/NEEDS_FIX/ESCALATE giữ blocked; không live retry lần nữa hoặc tự đi arbitration. Sau resolution vẫn --check-plan fresh; code audit/gate còn bắt buộc.
6. Tests RED/GREEN cho missing/malformed/unsupported quote; note mismatch/tamper/replay; wrong unit/grant/report/plan; expired/quota; duplicate/simultaneous launch lock; pending blocks stale receipt; launch consumed trước timeout/crash; only fresh PASS resolves; failed recovery remains pending; original report/counters/deadline preserved. Existing61 regressions giữ nguyên. Offline fixtures không được báo live Claude PASS.
7. Governance diff phải review rõ trước deploy/reseal. Wrapper hiện chỉ đưa product diff của3 repo vào code audit, không đưa root governance diff: không dùng một empty product audit để chứng nhận repair. Cần explicit review packet chứa exact4-file patch trong repair review; nếu wrapper chưa hỗ trợ thì trình user exact patch + offline evidence để quyết định, không giả code PASS hoặc mở rộng tooling âm thầm.
8. Sau user duyệt exact4 files + reseal + one-time exception và review repair đủ evidence: áp dụng, verify9/9, một recovery attempt CORE trong STRUCT-01 **cùng budget/deadline gốc**. PASS→check-plan→3 README→strict Windows/MSVC Release gate→code audit→HANDOFF/update manifest/status/roadmap/debt navigation→final integrity checks. Không local commit. Nếu còn blocker, báo đúng và dừng, không giả hoàn tất.

## Context
User mới: “ok,Bước tiếp theo là xử lý lỗi protocol reviewer rồi hoàn tất phần còn lại”. Đây cho phép diagnosis/preparation và continuation trong scope, nhưng chưa liệt kê exact governance files hoặc cho phép bỏ pending breaker. AGENTS7 yêu cầu “governance chỉ sửa trong task riêng được người dùng duyệt đúng file”; AGENTS8/25 cấm tự né breaker/live retry. Cần một lần duyệt exact4-file change/reseal/exception; không hỏi lại approval cho3 README/HANDOFF vốn đã duyệt.

STRUCT-01 grant SHA256 `986d5d86f61b5a90cdad61502badf1e66bc8b42223076d02b2ede7fd191973cf`; start1795280829.986724, deadline1795295229.986724; CORE attempted plan1/code0/arbitration0, pending=[CORE]. Không reset. Product3 repos diff0/HEAD theo baseline; app/AI/docs có independent R1 outputs từ task trước.

Failed report `.audit/batches/STRUCT-01/tasks/CORE/plan/history/20261121T171446-7dc503dfbe4a43e28b35f31866098dd4/review.md`, SHA256 `37bc2c47beaf0aa53ecbbce8245b801bf1307847635e7f594c1dc9ab3ac5cfdc`,4072 bytes. CLI exit0/stderr0 bytes; no PLAN_VERDICT; one FINDING line has multiple JSON objects and trailing `]`. Wrapper review_plan calls batch_verdict21 and records pending; caller previous process reported exit1 (do not infer upstream stop_reason from that shell exit). No valid-round receipt; attempted-launch1 still consumed.

Official CLI doc inspected read-only: https://code.claude.com/docs/en/headless says text output is default, JSON exposes result/metadata. It does not prove what happened in this failed call. Local public reference in debug_output/REVIEW-REPAIR-01/official-headless.txt; no secret/config capture or direct CLI calls.

## Execution status
- [x] Inspect exact report/wrapper/pending checks without live launch.
- [x] Offline reproduction6/6 expected outcomes; unchanged baseline61/61 regressions PASS (209.680s). Evidence debug_output/REVIEW-REPAIR-01/diagnosis.json and verification.json; original batch/state/report/protected9/audit127/6 HEADs preserved.
- [x] User explicitly approved4 exact files,reseal and one recovery attempt in asynchronous reply. No repeated approval needed within these bounds.
- [ ] Implement/review/test repair, preserve original audit evidence.
- [ ] Resume original CORE/HANDOFF only after allowed fresh PASS; stop if deadline expires.

## Approval and repair review context
Explicit user reply: “Duyệt 4 file, reseal và recovery một lần”. Repair grant docs/plans/2026-11-22-REVIEW-REPAIR-01.json is a separate legitimate governance unit, not a new identity/quota for pending CORE. Its own plan review uses wrapper; CORE recovery still uses original STRUCT-01 plan2 maximum and original deadline. Control plan/grant/evidence writes are within this approved task. Exact4-file baseline/backup in debug_output/REVIEW-REPAIR-01; root is not a Git repo. No local commit. Existing wrapper code auditor cannot see root governance diffs: use mandatory plan review + offline regressions + independent exact-patch review + strict gate as governance evidence, never label this as a live Claude code audit PASS or empty-product audit. R3 human-before-merge remains; no merge/commit here.

## Final execution record
User separately approved bootstrap of exact patch ce88955d8dcfcdc0038a869ee0b6f90d476e0611376bf8c70c77dc02923faf50 despite broken repair review. Four live files match reviewed/tested candidate; manifest archived unique and reseal9/9.76/76 offline +25 deployed checks PASS. Original CORE recovery consumed plan launch2; strict diagnostic QUOTE_NOT_IN_PACKET, raw ESCALATE_HUMAN, no valid PASS or new core README/HANDOFF/code audit. Tooling deployment accepted via human exception, not Claude PASS. See deployment.json and docs/plans/STRUCT-01-recovery-assessment.md; no further live calls/commits.

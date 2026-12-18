# AUDIT-COVERAGE-01 results
Trạng thái: DEPLOYED_BY_HUMAN_BOOTSTRAP; VERIFIED; NO_CLAUDE_CODE_PASS; SDK/CHAR/META pending unchanged
Last updated: 2026-11-22

## Current deployment outcome
Người dùng “đồng ý duyệt” đã cấp ngoại lệ bootstrap đúng patch SHA256 `81ecdd2cf55bc11c1604c2e064909dd3fbec73b6e10a91d426f3b6502e51a7ed`, sao lưu manifest và reseal9. Đã áp đúng ba file/507 dòng thêm+xóa; hashes khớp candidate. Manifest cũ nguyên byte tại `.audit/protected_checksums.AUDIT-COVERAGE-01.20261122T082304Z.d98c7886f6674727aaee2f7d9a920902.sha256`. lock_rules.sh qua Git Bash exit0; checksum9/9.

Hậu triển khai: Bash/embedded Python/test syntax PASS;25/25 regression coverage+cleanup PASS; strict Windows/MSVC Release gate PASS contracts2/2,core10/10,hardware4/4. Candidate full suite113/113 PASS trước triển khai, không chạy lại full suite với cùng bytes. Preflight giữ nguyên6 repos/215 files; hậu triển khai6 repos và211 baseline files ngoài đúng4 paths (ba file được duyệt + manifest) không đổi. Không sửa report/receipt/counter/grant/deadline cũ; COVERAGE calls plan1/code0/arbitration1,pending=[] giữ nguyên.

Không có Claude code PASS; bootstrap chỉ là ngoại lệ human-approved. Repo-docs opt-in v2 coverage đã triển khai cho future grants, chưa có live consumer audit/acceptance. Root-governance code collector còn thiếu; AUDIT-DEBT-01 vẫn OPEN phần này. SDK/CHAR/META/STRUCT pending không mở lại, không commit/push/merge/hardware; PENDING_LINUX_HW giữ nguyên.

Evidence: debug_output/AUDIT-COVERAGE-01/deployment.json, postdeploy-tests.log/.json, postdeploy-gate.log/.json, postdeploy-syntax.json, postdeploy-integrity.json. Lần gọi syntax đầu có option igncr không được Git Bash hỗ trợ; log giữ nguyên, lệnh bash -n chuẩn exit0 sau đó, không sửa source.

## Candidate preparation history (before bootstrap approval)
Prepared exactly three candidate files, not applied to operational root: `scripts/audit_claude.sh`, `scripts/test_plan_review.py`, `docs/milestone_workflow.md`. They add future opt-in repo-docs coverage across grant schema, registration, packet, scope, HEAD/branch signatures, code receipt and index validation. Existing SDK/CHAR/META pending states remain unchanged; no new SDK grant, retry, product edit, commit, deploy or reseal occurred.

## Reviews
- Original plan round1 valid NEEDS_FIX preserved at [primary review](../../debug_output/AUDIT-COVERAGE-01/review-workspace/.audit/batches/AUDIT-COVERAGE-01/tasks/COVERAGE/plan/history/20261122T072815-a7e9357bac024f5692241c3d6c0bad61/review.md).
- Same-context single arbitration disputed two factual claims with original packet evidence. [Arbitration report](../../debug_output/AUDIT-COVERAGE-01/review-workspace/.audit/batches/AUDIT-COVERAGE-01/tasks/COVERAGE/plan/arbitration/history/20261122T073011-1ec38a5823dd476ebff3a20f623b5b1c/review.md) ends ARBITRATION_VERDICT: PASS; wrapper exit0, then --check-plan exit0 before candidate edits and rechecked unchanged. Primary report remains intact.
- Independent Codex read-only review found two MAJOR gaps (legacy recovery and template/script scopes), both reproduced RED and fixed. Follow-up found no unresolved critical/important issue. See [Codex review](../../debug_output/AUDIT-COVERAGE-01/independent-codex-review.md). This is not Claude code audit.
- Task calls: plan1/code0/arbitration1;2 of5 wrapper launches, not physical API requests or dollar spend. Start1795332463.5606854, deadline1795346863.5606854; neither reset.

## Verification
Full final suite: **113/113 PASS**, exit0, no failures/errors,490.693s reported by unittest. [Full log](../../debug_output/AUDIT-COVERAGE-01/full-candidate-final-tests.log), [run metadata](../../debug_output/AUDIT-COVERAGE-01/full-candidate-final-tests.json). Candidate source hashes unchanged during run. Two actual WinError32 cleanup events retried once each with warning and succeeded; five dedicated tests prove permanent32/non32 failures propagate and targets outside the fixture are rejected.

All88 original test methods retain identical AST, with25 new regressions. Initial real-Git coverage RED exposed silent v1 registration without repo-docs coverage. Independent-review REDs exposed recovery/templates; index-only gitlink RED added cached raw checking. Tests exercise real Git packet/receipt/index behavior; only reviewer/gate and path-negative probes are mocked. No live model in tests.

Failure evidence retained honestly: baseline full88 had zero assertion failures/one cleanup error; first full108 candidate run had zero assertion failures/two errors (cleanup and missing unchanged prompt dependency). Final candidate addresses fixture lifecycle only, not production Git behavior; unchanged prompt is test context and excluded from patch. See baseline-tests.log, full-candidate-tests.log, red-* and green-* under debug_output/AUDIT-COVERAGE-01/.

Bash and embedded Python/test syntax PASS. git apply --check and isolated apply with whitespace=error PASS; applied three files match exact candidate bytes. Patch retains CRLF. No product strict build/gate was needed for offline tooling tests and none is claimed; PENDING_LINUX_HW remains open.

## Reviewable artifact
[Exact three-file patch](../../debug_output/AUDIT-COVERAGE-01/candidate.patch), SHA256 `81ecdd2cf55bc11c1604c2e064909dd3fbec73b6e10a91d426f3b6502e51a7ed`. [Manifest](../../debug_output/AUDIT-COVERAGE-01/patch-manifest.json) records before/after hashes and excluded prompt context. Diff507 added+removed lines (wrapper91+/13-, tests383+/2-, workflow18+). Candidate tree: debug_output/AUDIT-COVERAGE-01/candidate/.

## Deployment boundary
The current wrapper cannot collect root-governance code diffs, so no genuine Claude code audit PASS for this patch exists. Do not fabricate product diffs, replay receipts or substitute Codex review for that requirement. The approved task is candidate-only; deploying requires a later explicit exact-patch bootstrap decision, after reviewing this patch/evidence. Such an exception would authorize only deploying the three bytesets plus separately named manifest backup/reseal9 verification; it would not create Claude PASS, reset a budget/deadline, waive product gates, commit or reopen SDK pending. None of that deployment authority is inferred here.

Current operational scripts/checksums9/9, six original repo HEADs/branches/indexes/diffs and215 baseline governance/history files remain unchanged. See [integrity evidence](../../debug_output/AUDIT-COVERAGE-01/integrity-verification.json). AUDIT-DEBT-01 stays OPEN because coverage is not deployed and root-governance audit remains unsupported.

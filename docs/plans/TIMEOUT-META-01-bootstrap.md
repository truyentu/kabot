# TIMEOUT-META-01 — exact-patch deployment decision
Trạng thái: APPROVED_AND_DEPLOYED_USER_BOOTSTRAP_ACCEPTED; earlier cleanup limitation retained
Last updated: 2026-11-22

## Task ID
TIMEOUT-META-01, exact two-file metadata patch approved in scope by user. This document asks only for a one-use deployment-review exception; it is not a request to approve the same scope again.

## Goal
Install safe plan-launch/outcome telemetry and clear attempt-vs-valid-round messages. No timeout/model/transport/parser/quota change. No CHAR-02 or META review retry, recovery, commit, product algorithm or hardware change.

## Files Allowed
Only scripts/audit_claude.sh and scripts/test_plan_review.py at original workspace root. [Candidate diff](../../debug_output/TIMEOUT-META-01/candidate.patch), [hash manifest](../../debug_output/TIMEOUT-META-01/patch-manifest.json). Patch SHA256 **1ff9aafc8d76d6d02263801b98592344fe8e788b25cc91a1fcde58e5277a5b7d**;295 added+removed lines total, CRLF preserved.

Wrapper: before5bcbd6dfa8dc7a14c5c8432f4cb3a48bd68781a33ec68ea28823065d90219a02, after8c492126b6b9a49453ab4fecfc69214a60544f692a30f7bdfd3c6c345ce45dd2. Tests: beforeb1fcc42d558e0ed95d3e3fae373b6b3b2bc5680a4d501f7a78af3d98497caff1, after702d8f943a9126c7d02315542361a46c2c0ee8adf68446a5bc4971b2c8d08aa0. No other sealed file changes. Candidate copies remain under debug_output/TIMEOUT-META-01/candidate/scripts.

After explicit approval: retain uniquely named backup of original2 files under debug_output; verify current before/candidate hashes; copy exact2 candidate files. Archive manifest under a unique task/timestamp/UUID name without overwriting history, run existing scripts/lock_rules.sh through Git Bash, then verify all9 checksums. This is deployment bookkeeping, not an audit budget/verdict reset. Do not alter the frozen isolated copies used for past reviews or backfill metadata into old runs.

## Context / blocker requiring this decision
[AGENTS.md](../../AGENTS.md)22 requires “PASS rồi --check-plan … trước triển khai”;19/23 require R3/code review and strict gate. An independent new META plan review was attempted through unchanged wrapper, not a retry of CHAR-02. Its raw report includes PLAN_VERDICT: ESCALATE_HUMAN but fails strict parsing with QUOTE_NOT_IN_PACKET (a FINDING quote uses text joined with an ellipsis absent from packet). It is not a valid PASS or accepted arbitration. META now plan1/code0/arbitration0,pending=[META]; no second live launch.

Immutable evidence: debug_output/CHAR-02-SCALAR/workspace/.audit/batches/TIMEOUT-META-01/tasks/META/plan/history/20261121T193022-b582d03f55ce454ea222b53687ad18ab/{request.txt,review.md,protocol_error.json}. The existing wrapper code-audit packet only collects three product-repo diffs, so two root governance files cannot receive a genuine code PASS through it. No fake product file/diff, parser weakening or replayed receipt is acceptable. User must explicitly decide a narrowly bounded bootstrap exception if installation is wanted while these gates cannot supply the required review.

Requested exception waives mandatory plan PASS/check-plan and wrapper code-audit PASS **only for this exact two-file tooling patch**, accepting offline evidence and human exact-patch review. It does not declare Claude PASS, waive any future product review, authorize a live diagnostic/recovery or extend any original deadline/quota. Strict Windows gate after approved installation/reseal remains required; record any failure and stop certification without changing tests/timing thresholds or unrelated source. No product/RT/hardware acceptance follows from tooling deployment.

## Evidence
- New regressions were RED against unchanged wrapper (missing launch/outcome metadata and explicit quota text), then all12 added tests PASS. Coverage includes timeout with partial file output, success/nonzero/protocol separation, sanitized safe-env schema, spawn/storage failure, exclusive/no-overwrite records, old receipt preservation and consumed batch reservation/pending/no retry. No CLI version/network/model subprocess in fixture tests.
- Baseline old76 tests: zero assertion failures, one Windows temporary-directory cleanup ERROR. Full candidate88: same cleanup ERROR, zero assertion failures; logs retained at baseline.log and green-full.log. The failing test run alone PASS (cleanup-diagnostic.log). This is an unresolved monolithic-fixture cleanup limitation, not a silently skipped test or claimed full-suite PASS.
- Every test was additionally run with unchanged assertions in a fresh process: [isolated suite](../../debug_output/TIMEOUT-META-01/isolated-suite.json) is87/88 PASS, zero assertion failures, one WinError32 cleanup ERROR in a different existing fixture (test_new_intent_to_add_file_and_partial_index). Process isolation did not eliminate the Windows cleanup limitation; root cause of that external file hold remains unknown. No more rerun-until-green. All12 added metadata regressions PASS in targeted and isolated execution. The full suite is NOT PASS.
- Python compile and Git Bash -n PASS; existing test classes unchanged by AST comparison. AST of parser/budget/recovery/receipt/code-audit functions is unchanged. Only review_plan integration and3 small telemetry helpers differ. Semantic self-review17/17, explicitly Codex self-review rather than independent Claude approval.
- No production build/strict gate was run for the candidate, no live2 files installed/resealed, no commit. Integrity verification is at debug_output/TIMEOUT-META-01/verification.json after preparation ends; existing CHAR-02/STRUCT pending/history must remain unchanged.

## Scope OUT
No new CLI/model/provider/proxy call, CHAR-02/META recovery or budget reset, timeout change, secrets, root CURRENT_STATE/DEBT/AGENTS/prompt edits, commit/push/merge or hardware. No automatic replacement grant for pending review content. Only the exact patch above may be installed under this exception; hash drift requires renewed review.

## Risks
Telemetry cannot identify a backend cause without future authorized evidence. Failed telemetry write may consume a reservation before a child starts; it fails closed with pending21 and no retry. Missing outcome after crash is incomplete evidence, never success. Metadata contains only requested model, timing, hashes/counts, numeric timeout and routing-presence booleans; no arbitrary env/URLs/credentials. The unresolved fixture cleanup error remains visible in both monolithic and fresh-process results. Bootstrap acceptance would explicitly accept this known verification limitation for the exact metadata patch; never record it as all tests PASS.

## Done Criteria
Before approval: exact diff/manifest, RED/GREEN evidence, truthful test limitations and preserved live/old audit state are reviewable. After explicit approval only: verify hashes, install exact2, archive/reseal9, rerun relevant offline checks and strict Windows/MSVC Release gate. Record USER_BOOTSTRAP_ACCEPTED rather than Claude PASS; preserve old counters, reports, receipts and both pending units. On failure report evidence and stop dependent certification, no automatic hardware/product work or commit.

## Executed approval
User explicitly approved this exact bootstrap patch and reseal9. Installation and9/9 reseal completed; postapply69/69 relevant offline regressions and strict Windows/MSVC Release gate PASS. Final integrity32/32, no live reviewer calls/retry/commit. Original exception scope/patch and historical limitations above are preserved. Actual artifacts: [deployment.json](../../debug_output/TIMEOUT-META-01/deployment.json), [checkpoint](TIMEOUT-META-01-checkpoint.md). Original pending reports remain invalid/pending, not Claude PASS.

# TIMEOUT-META-01 — plan reviewer timeout telemetry
Trạng thái: APPROVED_SCOPE; R3 mandatory review pending, no live edits
Last updated: 2026-11-22

## Task ID
TIMEOUT-META-01 / META, independent tooling repair. User approved the diagnosis recommendation to fix exactly scripts/audit_claude.sh and scripts/test_plan_review.py. No approval to retry CHAR-02, alter timeout/quota/model/parser, commit or change other governance files. Use writing-plans/TDD and inline execution, no agents.

## Goal
For future plan reviewer launches, persist safe exclusive launch/outcome metadata and distinguish attempted batch quota from valid-review rounds. Preserve existing180s timeout and all verdict/accounting semantics. This improves observability; it does not fix an identified provider fault or unblock old pending tasks.

## Context
Read AGENTS/CLAUDE/safety/RT rules, contracts ABI1, CURRENT_STATE and docs/plans/2026-11-22-CHAR-02-TIMEOUT-DIAG.md. CHAR-02 round1 valid NEEDS_FIX, round2 timeout180 with empty stdout/stderr and no exit-code record; state plan2/code0/arbitration0,pending=[SCALAR]. Existing recovery requires plan1 and CLI0 protocol-invalid, so is inapplicable. No automatic exception/retry.

Root legacy plan budget already exhausted, so a genuinely independent approved V3 tooling grant is used in the existing clean isolated review workspace debug_output/CHAR-02-SCALAR/workspace. Keep its root scripts/sealed manifest unchanged while reviewing this plan. No new product checkout/branch/reset is needed: core char/char-02-scalar HEAD7f35b9d47619e22b0bc8a05e011f262b2dde1ee5; contracts char/char-02-contracts HEAD053982fdd9bed66688ea129036ee38969e3c1048; hardware char/char-02-hardware HEADc2957cecd2168d9f16f528cdcf676d977219c37a, all clean. New grant TIMEOUT-META-01/META contains only these two scripts, R3, deadline4h from registration/max5 calls, no commits. Do not re-register CHAR-02 or change old history.

## Files Allowed
Proposed live edits: scripts/audit_claude.sh and scripts/test_plan_review.py ONLY. Prepare exact candidate copies under debug_output/TIMEOUT-META-01/candidate/scripts; copied read-only fixture prompts support tests. Additional root artifacts: this plan, docs/plans/TIMEOUT-META-01-checkpoint.md, debug_output/TIMEOUT-META-01/ bounded backups/diff/test logs/hash manifests. Wrapper registration/review writes its own META namespace in isolated .audit, never existing CHAR/STRUCT records. No root CURRENT_STATE/DEBT/AGENTS/CLAUDE/prompt changes.

Existing wrapper collects code diffs only from core/contracts/hardware; governance-only code cannot receive a genuine wrapper code PASS by adding a fake product diff or hiding code inside a product path. Therefore candidate preparation/offline verification may complete, but live deployment/reseal must remain blocked until mandatory review conditions are met or user approves an exact-patch bootstrap exception explicitly. This scope approval is not that exception. Do all concrete candidate/test work before any final exception question.

## Scope OUT
No CHAR-02 calls/recovery, new grant for its content, product math/build/source, physical hardware, live trace/proxy, credentials/settings read, environment dumps, timeout increase, quota refund/reset, parser/risk weakening, commits/push/merge, governance outside exact2 files. No direct Claude CLI (including version/help). No old audit outcome backfill. Do not write/replace manifest before authorized deployment conditions; root remains sealed on its original bytes during candidate preparation.

## Design
Limit instrumentation to review_plan (normal and existing recovery share this function). Arbitration and code audit remain unchanged. Add small helper(s) for exclusive JSON writes and plan child launch/outcome capture.

Every new run gets launch.json (exclusive create) with version1, phase=plan, root-relative run path, batch_id/task_id or null for legacy, SHA256 request, requested model claude-fable-5-2, tool_mode strict, UTC timestamp, monotonic start, timeout_seconds180, and SHA256 of resolved executable path string (no executable/version subprocess or binary read required). Only numeric API_TIMEOUT_MS accepted by fullmatch [0-9]{1,12}, otherwise null, plus explicit boolean presence flags for routing-variable names. Do not record arbitrary model aliases, URLs, auth data, full environment/argv or prompts. Snapshot env is the exact child env after existing overrides/removal; do not mutate it for telemetry.

Reservation order remains existing reserve_call then metadata/open/process. Launch metadata records a reservation/attempt, not proof of HTTP or child start. Missing/invalid metadata must never grant PASS or permit retry. On instrumentation I/O error fail closed21/pending (reservation remains consumed) and print sanitized generic error with run path, no exception/env text. No extra model call.

Use subprocess.run with the same args/env/stdin/stdout/stderr and timeout180. On normal return, write exclusive outcome.json after streams close, with UTC end, nonnegative elapsed monotonic seconds, launch hash, request hash, failure_kind=null for return0 or cli_nonzero for nonzero, actual cli_exit_code, stdout/stderr byte counts and hashes. Outcome is process telemetry only; never semantic verdict/PASS. Existing cli_exit_code.txt and report parser behavior remain. On TimeoutExpired, write outcome with failure_kind=timeout and cli_exit_code=null; no invented exit code or verdict. Preserve any partial stdout/stderr. No read/serialization of exception cmd/output or full args. On subprocess OSError record failure_kind=launch_error and cli_exit_code=null (if possible), then fail21/pending, not uncaught success. No broad changes to existing recovery eligibility, receipt bindings or budgets.

Files must be created with x, never overwrite. Paths come only from newly generated run, not reviewer text. If outcome creation fails or a prior launch/outcome exists, fail21/pending without retry or replacing prior evidence; no latest receipt advance. Do not claim crash completeness: a missing outcome explicitly means unknown/incomplete attempt, never success. Actual HTTP/effective model/child-tree cancellation remain unproven.

Timeout message includes exact root-relative run artifact path and REVIEW_PENDING; in batch say attempted launch consumed, valid-review round unchanged, no retry. Legacy message must not pretend legacy attempted quota is stored: say valid-review round unchanged, REVIEW_PENDING, no retry. Nonzero CLI/protocol errors should likewise avoid ambiguous “no round consumed” in the plan path and preserve return codes/parser. Normal accepted-review console message is unchanged.

## Implementation and checks
- [ ] Snapshot root exact2 bytes, sealed9, original177/isolated190 audit files and9 product repo HEAD/branch/index/status/diffs before any new registration; old snapshots remain.
- [ ] Register independent META plan grant and review via unchanged wrapper. Fresh PASS then --check-plan before live changes; exit21 pending is terminal and cannot be retried. Candidate offline work is preparation for exact human-reviewable patch, never installation or a claimed live approval.
- [ ] Copy existing2 files into candidate, copy exact prompt only for existing fixture test. Run existing76 tests offline to establish baseline. Tests mock CLI/gate and use temporary workspace, never real reviewer or real ledgers.
- [ ] Add meaningful regression tests first: exclusive launch/outcome schema for success/nonzero/timeout, timing/request/hash bindings, no semantic verdict in telemetry, partial timeout outputs preserved, safe env redaction/malformed timeout, failed-launch quota/pending/old receipt/lock unchanged, OSError/metadata-write failure before/after child, no overwrite, and no direct version process. See existing PlanReviewTests/BatchReviewTests fixture seam. Confirm RED on unchanged candidate wrapper, preserving existing assertions.
- [ ] Implement minimal helper/integration in candidate. Full offline suite passes; no timeout/model/parser/reserve/recovery changes. Test behavior with fixed fake subprocess outcomes, not remote model. Preserve RED/GREEN logs and candidate hashes.
- [ ] Bash syntax via Git Bash -n and Python compile without execution/import of CLI. Semantic self-review checks AST equality of strict parser/receipt/budget/recovery functions; only intended new helper(s) and review_plan flow differ. Compile/mocks are not Claude PASS or product strict gate.
- [ ] Freeze exact2-file patch (before/after SHA256 + unified diff) and report risk/validation. Because governance isn't a product diff accepted by code audit, do not invent code PASS or reseal/deploy without explicit exact-patch bootstrap if required. No commit. Successful preparation is CANDIDATE_VERIFIED_PENDING_DEPLOYMENT, not tooling deployed or CHAR-02 ready.

## Risks
Metadata failures may consume a reserved attempt without launching a child; fail-closed semantics and explicit labeling avoid quota refund/retry. No telemetry can prove historical env or provider behavior. Existing protocol instability may block this separate plan review; do not change parser/model or open a replacement unit. Candidate tests exercise Windows/Python filesystem and mocks; not Linux RT/hardware. Reseal would invalidate old receipts by design and is only done after deployment is authorized.

## Done Criteria
Exact candidate2-file patch and sufficient offline RED/GREEN regression evidence available; no secrets in metadata and no new process/model calls; immutable budgets/pending/history/source preserved. Report actual review status separately from test PASS. If required deployment review is unavailable, preserve root live2 unchanged and hand over exact patch with a single concrete exception decision; no premature scope reapproval or commit.

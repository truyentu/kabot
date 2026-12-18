# CHAR-02-TIMEOUT-DIAG — read-only diagnosis and repair recommendation
Trạng thái: DIAGNOSIS_COMPLETE; CLI/backend root cause UNRESOLVED; no fix/retry performed
Last updated: 2026-11-22

## Task ID
CHAR-02-TIMEOUT-DIAG. User “ok, đồng ý” approved the proposed separate read-only investigation of CHAR-02-SCALAR timeout. No new product grant, live call, recovery or governance edit is authorized.

## Goal
Identify the observed failing boundary, compare the working/failed invocations and recommend a concrete bounded repair without changing existing reviewer rules or artifacts.

## Files Allowed
Read: sealed wrapper/test code, mandatory project context/contracts, exact CHAR-02 request/report/state/receipt artifacts, existing curated ORCH-08/09 metadata and public installed package metadata. Inspect only numeric timeout and presence/equality of selected model variables; never read endpoint values, credentials, settings/secret files or full process command lines. No direct Claude CLI execution, including version/help.

New report/evidence only: this file and debug_output/CHAR-02-TIMEOUT-DIAG/{baseline.json,diagnosis.json,replay_timeout.py,offline-timeout-replay.json,verification.json}. The replay uses exact wrapper functions with in-memory path/process/ledger fakes; it cannot launch a CLI. All real source, governance, product, CURRENT_STATE/DEBT, original CHAR-02 documents and .audit files remain unchanged.

## Context
CHAR-02-SCALAR is pending after plan2 attempted launches, code0/arbitration0. Round1 returned valid NEEDS_FIX; F1..F4 were addressed. Round2 produced no report before wrapper timeout180. Original STRUCT-01 CORE remains independently pending. No scalar harness/build/test exists.

Sources: [diagnosis metadata](../../debug_output/CHAR-02-TIMEOUT-DIAG/diagnosis.json), [offline replay](../../debug_output/CHAR-02-TIMEOUT-DIAG/offline-timeout-replay.json), [batch state](../../debug_output/CHAR-02-SCALAR/workspace/.audit/batches/CHAR-02-SCALAR/state.json), [prior checkpoint](CHAR-02-SCALAR-checkpoint.md).

## Confirmed findings
1. **Timeout boundary, not parser rejection.** scripts/audit_claude.sh:527 reserves the attempted launch before subprocess.run(...,timeout=180) at530. Timeout handler531–533 returns pending21 before cli_exit_code.txt at534 and report parser539. Empty review.md and cli_error.log, with no cli_exit_code.txt/protocol_error.json, match this branch. Python3.13 subprocess.run kills/waits for its direct child on timeout; no evidence here proves cleanup of any descendants or cancellation of upstream work.
2. **Working comparison exists.** Round1 began 2026-11-21 18:58:46 UTC and exit-code file was created18:59:32 UTC (about46.23s; filesystem approximation, not an instrumented latency measurement). CLI exited0 with a6094-byte report. Round2 request was created19:00:07 UTC; wrapper reported timeout. No finish/HTTP timing was recorded, so do not infer model latency or upstream failure from empty text output alone.
3. **Only plan changed in supplied requests.** Bytes63786→65043, +1257 (+1.971%). Entire49402-byte non-plan context is identical. Diff consists of F1..F4 clarifications. This rules out a changed supplied public-header/grant/state context between those requests; it does not rule out runtime environment, network, CLI/provider behavior or input-dependent latency. Payload size alone is not a proved cause.
4. **Explicit model/no-tools configuration is intact in wrapper.** It uses native claude.exe fallback, --model claude-fable-5-2, --tools empty, --max-turns1, --setting-sources empty, disabled hooks/MCP/Chrome/session persistence and disabled ambient rules/memory. Copies match sealed9. Installed public package metadata reports2.1.168 and native executable exists. No CLI version process was launched. Successful round1 is evidence against an unconditional missing-executable/invalid-argument failure in that session, not proof that round2 reached HTTP.
5. **Current timeout settings are inconsistent in scale.** Current parent environment has numeric API_TIMEOUT_MS=3000000 (50min), while wrapper kills CLI after180s (3min). Code copies the environment and does not normalize/remove API_TIMEOUT_MS. However launch environment was not snapshotted: its historical value, CLI interpretation and impact are UNPROVEN. Current model-routing variables are present; explicit main --model remains fixed. Endpoint/auth values were not read. Do not conclude the main model changed or that an auxiliary request caused this particular timeout.
6. **Historical auxiliary traffic is a hypothesis, not current evidence.** Existing ORCH-09 curated metadata records an auxiliary gemini-4-carbon request returning503 plus a main claude-fable-5-2 request returning200/text/end_turn. That is a different invocation, not evidence that CHAR-02 repeated it. CHAR-02 has no sanitized HTTP/phase telemetry to test this hypothesis.
7. **Accounting works, message is ambiguous.** “no round consumed” means no valid-review round; attempted batch launch was already consumed. Real state remains plan2, pending=[SCALAR], valid round1 receipt NEEDS_FIX for the previous plan. No quota refund/retry follows from the message. In-memory replay of exact review_plan/reserve_call/batch_verdict gave9/9 expected outcomes, including no parser, unchanged stale receipt and released lock. This is not live backend reproduction or a product test result. Two setup errors in memory fakes were corrected before the successful replay; real artifacts were untouched.
8. **Existing recovery does not apply.** begin_plan_recovery requires exactly plan1/code0/arbitration0 and a bound CLI0 protocol-invalid report. This unit has plan2 and a timeout with no CLI0 report. Neither recovery, arbitration of an altered context nor a replacement grant can lawfully convert it into PASS. Inspection did not invoke any of those operations.

## Root cause and limits
Immediate cause of interruption is the wrapper's fixed180-second child-process deadline. It is distinct from the still-unidentified reason the child did not finish. Current evidence cannot separate slow main response, internal retries/auxiliary work, network stall or local CLI wait. Increasing timeout alone would merely change when a failure is declared; it is not a proven fix.

The confirmed diagnostic defect is lack of a structured timeout outcome and sanitized launch/elapsed metadata. The latest receipt stays stale, empty logs contain no progress, and the console message does not distinguish attempted budget from accepted review rounds. Do not fabricate an exit code or semantic verdict for a killed process.

## Proposed bounded repair — NOT AUTHORIZED / NOT IMPLEMENTED
Create a separate tooling task affecting exactly scripts/audit_claude.sh and scripts/test_plan_review.py, with separately approved reseal handling under AGENTS7/9. First improve observability; retain model, tools, parser, quotas, pending and fixed grant deadline.

- For future plan invocations, create an exclusive launch metadata record and append a distinct outcome record on success/CLI error/timeout. Include task/run bindings, exact requested model/tool mode, public CLI version/path fingerprint if available without launching extra commands, start UTC, monotonic elapsed time, wrapper timeout, stdout/stderr bytes/hashes and failure_kind. A timeout has no semantic verdict and no invented CLI exit0. Bind request hash; never overwrite old runs or backfill them as if instrumentation existed.
- Record only an explicit allowlist of safe non-secret settings, including numeric API_TIMEOUT_MS and boolean presence of relevant routing overrides. Never dump environment, raw settings, URLs/auth headers or prompt text into new diagnostics. Effective upstream model/HTTP phases require separate privacy-filtered transport evidence; local launch metadata alone cannot prove them. No proxy insertion or credential inspection is proposed.
- Replace ambiguous timeout text with “attempted launch consumed; valid-review round unchanged; REVIEW_PENDING; no retry”, and include exact run artifact path. Keep pending21 and prelaunch reservation unchanged.
- Add offline tests for timeout outcome, unchanged prior receipt, attempted launch consumption, pending/no retry, released lock, no false exit/verdict, safe-field redaction and exclusive history writes. Preserve all existing assertions. No live model call is needed to implement these tests.
- Choose aligned CLI/API timeout behavior only after measurement and explicit policy review; any timeout must fit remaining original grant time. Do not blindly adopt50min or silently extend the4h deadline. Better instrumentation does not make old pending content eligible to resume. Any future live diagnostic/recovery needs its own explicit authority consistent with original budgets/history; do not reset counters or create a replacement scalar task to obtain launches.

## Scope OUT
No code fix, model/transport/parser changes, review retry, counter edits, reseal, status/debt updates, commits or hardware. No network probe, credential read, background daemon, product build or Linux/RT acceptance.

## Risks
Current environment and installed package metadata are observations after the failure, not a historical launch snapshot. Filesystem times are approximate. CLI text stdout may not expose intermediate progress. Older provider observations cannot identify this run's root cause. Metadata-only read access does not prove wire requests or physical API counts.

## Done Criteria
Exact timeout path and state accounting explained; working/failed request comparison verified; confirmed vs hypothetical causes separated; concrete repair recommendation recorded. No live reviewer call or protected/product/audit modification. [Verification](../../debug_output/CHAR-02-TIMEOUT-DIAG/verification.json) checks original177 and isolated190 audit files, protected9 in both roots,9 repo states and original handoff files. CHAR-02 remains REVIEW_PENDING and all existing safety/roadmap/debt limitations remain.

# SDK-SLICE-01 results

Status: STOPPED — `CONTRACT-PKG` is `REVIEW_PENDING`

The approved batch was registered in an isolated workspace with clean worktrees at the recorded product HEADs. The first R2 plan launch for `CONTRACT-PKG` completed at the CLI level (`exit 0`, 72.336 seconds, `claude-fable-5-2`, strict/no-tools), but the wrapper classified the report as protocol-invalid (`QUOTE_NOT_IN_PACKET`) and returned exit 21. The report's semantic tail was `PLAN_VERDICT: ESCALATE_HUMAN`.

Evidence is preserved at [the review run](../../debug_output/SDK-SLICE-01/workspace/.audit/batches/SDK-SLICE-01/tasks/CONTRACT-PKG/plan/history/20261122T061215-0f7c343377b64d2e949abf99bf28894c/review.md), its [protocol diagnostic](../../debug_output/SDK-SLICE-01/workspace/.audit/batches/SDK-SLICE-01/tasks/CONTRACT-PKG/plan/history/20261122T061215-0f7c343377b64d2e949abf99bf28894c/protocol_error.json), and immutable [batch state](../../debug_output/SDK-SLICE-01/workspace/.audit/batches/SDK-SLICE-01/state.json).

The report raised the following claims; the read-only follow-up below corrects their interpretation:

- `repo-docs/tests/sdk_consumer/` is in the consumer task and isolated worktree, but `repo-docs` is absent from the registered grant bases and the wrapper's three-repo base set; hardware is registered as a base but no task touches it.
- The plan header says `APPROVED_FOR_EXECUTION` while the same plan requires fresh per-unit plan PASS and `--check-plan` before any product edit, with no such PASS evidence yet.

Minor findings cover exact Files Allowed consistency, per-unit diff bounds, and explicit assertion of each fail-closed violation. No product file, test harness, build, strict gate, code audit, `--check-plan`, commit or pending ledger outside this batch was changed. Per AGENTS.md exit 21 semantics, this unit and its dependents must not be retried in the live reviewer. A replacement grant for the same content is prohibited, not a recovery mechanism; the registered grant and all historical pending ledgers remain unchanged.

## Read-only follow-up correction

Trạng thái: EVIDENCE_ASSESSED; REVIEW_PENDING unchanged
Last updated: 2026-11-22

`repo-docs/tests/sdk_consumer/` is present in both the registered batch scope and CONSUMER-ACCEPT task scope. The wrapper schema requires `bases` to contain exactly core/contracts/hardware; absence of repo-docs from bases is therefore not a schema violation. However, `collect`, `validate_batch_scope`, and code snapshot collection are restricted to those three repositories, leaving the proposed repo-docs consumer diff outside code-audit coverage. This is a real tooling limitation, separate from the reviewer's incorrect claim that repo-docs is absent from scope.

`APPROVED_FOR_EXECUTION` ambiguously described human scope approval; it does not establish Claude plan PASS or permit product edits. The execution stopped before any product edit. The appropriate distinction is HUMAN_SCOPE_APPROVED / PLAN_REVIEW_PENDING.

Offline comparison found F1's quote absent as an exact substring of the request; F2–F5 quotes are present. The report also ends `PLAN_VERDICT: ESCALATE_HUMAN`. AGENTS.md section 25 and the wrapper's recovery guard exclude such semantic escalation from `--recover-plan`, despite the protocol-invalid classification. Neither a replacement grant nor an automatic recovery is authorized. See [assessment](../plans/SDK-SLICE-01-review-assessment.md).

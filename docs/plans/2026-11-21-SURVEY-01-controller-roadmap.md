# SURVEY-01 — Controller assets, module boundaries and refactor roadmap
Trạng thái: APPROVED_R1_DOCUMENTATION_BATCH — user message “duyệt” after proposed controller survey; no product/code/commit grant.
Last updated: 2026-11-21
## Task ID
SURVEY-01 batch: ASSETS, MODULES, BACKLOG. One approval covers the survey objective; documentation only.
## Goal
Read actual old/new source, map reusable assets/debts and module/IP boundaries, then order a refactor backlog tied to strategic roadmap and current evidence.
## Files Allowed
Grant JSON docs/plans/2026-11-21-SURVEY-01.json; this plan; docs/surveys/controller-assets.md, controller-module-sdk.md, controller-refactor-backlog.md; docs/plans/SURVEY-01-checkpoint.md; CURRENT_STATE.md, DEBT.md; debug_output/SURVEY-01/ evidence metadata. Root not a Git repo: no invented branch; three product branches/HEADs frozen in grant.
## Scope OUT
No source/build/config/governance/accepted ADR edits; no commit/push/merge/hardware, controller launch, credential/private/secret reads or model calls. Old E:/DEV_CONTEXT_PROJECTs/Robot_controller source/build definitions/tests read-only; exclude profiles/logs/private/vendor/generated artifacts. No access to repo-company-private even though historical CLAUDE points there. Source analysis is bounded sampling, not proof of runtime correctness or exhaustive security audit.
## Risks
Do not port based on filename or documentation alone: cite actual implementation/build/test registration. Distinguish observed source facts, existing evidence and unverified hypotheses. Industrial fixes are proposals only; safety/RT/contract implementation needs R2/R3 review. SDK headers and hidden symbols do not alone prove IP isolation.
## Done Criteria
ASSETS: evidence-backed source/build/test map and keep/adapt/defer decisions. MODULES: dependency map, ownership/access/public/binary boundary, consumer-only CI criteria. BACKLOG: ordered small units with dependencies, risk, meaningful regression and roadmap mapping. Preserve M2-DEBT01..03/PENDING_LINUX_HW; confirm old source sampled hashes and three product HEAD/clean status unchanged, baseline9/audit history preserved. R1 checks+selfreview, zero Claude calls, no Claude PASS claim.
## Context
Strategic ROADMAP Proposed/index stale; CURRENT_STATE records M2-03 committed local. Survey reads controller old core/UI/tests and present core/contracts/hardware; contracts ABI1/v0.1.0. Approval authorizes documentation survey, not implementation of resulting backlog. Duration4h from registration, max reviewer launches1 (unused), commits forbidden.

# PARSER-HARDEN-01 checkpoint
Trạng thái: DEPLOYED_BY_HUMAN_BOOTSTRAP; VERIFIED; NO_CLAUDE_CODE_PASS; PENDING_LINUX_HW
Last updated: 2026-11-22

## Authorization & Scope
- User approval: `2026-11-22 user: 'ok,theo đề xuất'` approving bounded 3-file governance hardening for `STRUCT-DEBT-01` (`scripts/audit_claude.sh`, `.claude/prompts/auditor_system.md`, `scripts/test_plan_review.py`), manifest backup, and reseal 9.
- Governance bootstrap exception: verified via RED/GREEN offline tests + real-report replay + strict Windows/MSVC Release gate; **not** claimed as Claude code PASS (root-governance collector remains OPEN under `AUDIT-DEBT-01`).

## Exact changes
1. `.claude/prompts/auditor_system.md`: explicitly forbids preamble before `## Findings`, forbids extra JSON keys such as `quote2`, mandates preserving Markdown characters (`**`, backticks) in `quote`, and permits concise `Không có yêu cầu sửa bắt buộc.` on `PASS`.
2. `scripts/audit_claude.sh`: adds `strip_safe_preamble()` (at most 1 short non-verdict/non-tool/non-finding/non-heading/non-fence preamble line before `## Findings`) and `quote_matches_packet()` (strict exact byte match for `MAJOR`/`BLOCKER`; `**`-stripped match len >= 12 only for `MINOR` nonblocking findings; up to 2 non-empty string extra keys tolerated only on `MINOR` with `quote*` keys still verified against packet). Preserves 100% strict validation for `MAJOR`, `BLOCKER`, `NEEDS_FIX`, `ESCALATE_HUMAN`, `<tool_call>`, and fabricated quotes.
3. `scripts/test_plan_review.py`: adds 6 new tests in `ParserHardeningTests` (all 113 original tests untouched).

## Verification & Reseal evidence
- RED confirmed before fix (5/6 new tests failed on original code; negative `MAJOR` invariant passed).
- GREEN after fix: **119/119** offline tests PASS (118/119 in sandbox + 1/1 Windows symlink/junction test `test_ledger_and_run_receipt_mismatch_and_symlink_reject` unsandboxed), `bash -n scripts/audit_claude.sh` exit 0, `py_compile` PASS.
- Real replay of the 3 captured `E0-FOUNDATION-01` runs: `RF01` round 1 (`PASS`, F8 `MINOR` bold-stripped) → `0`; `RF02` round 1 (`PASS`, F2 `MINOR` `quote2`) → `0`; `RF01` recovery (`NEEDS_FIX`, `MAJOR` shortened quote) → `21` (strictly rejected).
- Archived manifest: `.audit/protected_checksums.PARSER-HARDEN-01.20261122T112717Z.ba8f855028b9fb79feb45146dadcff86.sha256` (exact byte match to baseline).
- Reseal: `scripts/lock_rules.sh` via Git Bash exit 0; 9/9 protected checksums PASS.
- Strict gate (`./scripts/gate_local.sh --strict`, Windows/MSVC Release): **PASS** (`repo-contracts` 2/2, `repo-core-kernel` 10/10, `repo-hardware` 4/4, protected 9/9).
- All 6 product repos and all existing `.audit/` pending histories (`E0-FOUNDATION-01`, `SDK-SLICE-01`, `CHAR-02-SCALAR`, `STRUCT-01 CORE`, `TIMEOUT-META-01`) preserved untouched.
- Full evidence: `debug_output/PARSER-HARDEN-01/deployment.json`, `debug_output/PARSER-HARDEN-01/baseline.json`.

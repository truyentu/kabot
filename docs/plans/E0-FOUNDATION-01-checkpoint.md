# E0-FOUNDATION-01 checkpoint
Trạng thái: STOPPED_REVIEW_PENDING; DOC-STATE-TRIM DONE (R1); RF01/RF02 REVIEW_PENDING (protocol parser friction)
Last updated: 2026-11-22

## Grant & registration
- Approval: `2026-11-22 user: 'ok,theo PA 2' + 'tiếp tục' + 'ok,theo PA A' approving E0-FOUNDATION-01 (DOC-STATE-TRIM, RF01-SAFETY-CFG, RF02-CONTRACTS-PKG; isolated worktrees, local_commit=true on isolated branches only, r1_local_commit=false) and human adjudication superseding SDK-SLICE-01 v1`; follow-up user approval `'theo Phương án 1'` for one-use `--recover-plan` on `RF01-SAFETY-CFG` and running `RF02-CONTRACTS-PKG`.
- Canonical grant: `debug_output/E0-FOUNDATION-01/workspace/docs/plans/E0-FOUNDATION-01.json` (SHA-256 `8c02d1789de612a75194afb88c702146782a66bf32488d3d106f24cd3f1502ce`)
- Immutable start: `1795341779.203529`; deadline: `1795356179.203529` (4h); wrapper launches used: `3/10` (`DOC-STATE-TRIM: 0`, `RF01: 2`, `RF02: 1`).
- Isolated bases (all 3 clean, zero product edits/commits; original 6 root repos and root `.audit/` unchanged):
  - `repo-core-kernel`: `e0/e0-foundation-01-core` @ `7f35b9d47619e22b0bc8a05e011f262b2dde1ee5`
  - `repo-contracts`: `e0/e0-foundation-01-contracts` @ `053982fdd9bed66688ea129036ee38969e3c1048`
  - `repo-hardware`: `e0/e0-foundation-01-hardware` @ `c2957cecd2168d9f16f528cdcf676d977219c37a`

## Unit outcomes
1. `DOC-STATE-TRIM` (`R1`): **DONE** (relevant checks + self-review, 0 reviewer launches, not Claude PASS). `CURRENT_STATE.md` trimmed 107 lines (32,996 B) -> 35 lines (4,224 B); 100% lossless archive at `docs/history/STATE_ARCHIVE.md`. Evidence: `debug_output/E0-FOUNDATION-01/doc-state-trim-check.json`. Direct impact observed: 0 CLI timeouts across 3 subsequent live runs (98.75s, 69.54s, 56.72s).
2. `RF01-SAFETY-CFG` (`R3`, `repo-core-kernel`): **REVIEW_PENDING (terminal)** (`plan=2, code=0, arbitration=0`; one-use recovery consumed; no retry).
   - Round 1 (`20261122T100456-6108884de7c14cd78e7bcf168ae838b3`): `cli_exit_code=0`, `98.75s`, raw `PLAN_VERDICT: PASS` (0 MAJOR/BLOCKER, 10 MINOR). Rejected `exit 21 / QUOTE_NOT_IN_PACKET` solely because `F8 (MINOR)` stripped Markdown `**` bold asterisks (9/10 other quotes matched exact bytes).
   - Recovery (`20261122T101602-71004959a84746279d4459cbd85adeb8`): `cli_exit_code=0`, `69.54s`, raw `PLAN_VERDICT: NEEDS_FIX`. Rejected `exit 21 / QUOTE_NOT_IN_PACKET` + conversational preamble line before `## Findings`.
3. `RF02-CONTRACTS-PKG` (`R2`, `repo-contracts`): **REVIEW_PENDING** (`plan=1, code=0, arbitration=0`; eligible for one-use `--recover-plan` under `AGENTS.md` #25 if user desires, though parser fragility remains root blocker).
   - Round 1 (`20261122T101800-02adcdc93b2c401a8df266e9f3cd8197`): `cli_exit_code=0`, `56.72s`, raw `PLAN_VERDICT: PASS` (0 MAJOR/BLOCKER, 3 MINOR, **3/3 quotes matched exact bytes**). Rejected `exit 21 / INVALID_REPORT_CONTRACT` solely because `F2 (MINOR)` included an extra JSON key `"quote2"` (`set(finding) != 7 exact keys`).

## Root cause evidence for `STRUCT-DEBT-01`
Across 3/3 live runs (`cli_exit_code=0`, 0 timeouts, 56–98s), `claude-fable-5-2` returned substantive reviews (including 2 literal `PLAN_VERDICT: PASS` reports with 0 MAJOR/BLOCKER), yet the strict regex/schema parser in `scripts/audit_claude.sh` (`plan_verdict` / `assess_plan_report`) converted harmless LLM formatting quirks on nonblocking `MINOR` findings (stripping `**`, a 1-line preamble, or an extra `"quote2"` key) into terminal `exit 21 / REVIEW_PENDING`. Evidence: `debug_output/E0-FOUNDATION-01/verification.json`.

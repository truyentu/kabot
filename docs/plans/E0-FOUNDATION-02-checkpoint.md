# E0-FOUNDATION-02 checkpoint
Trạng thái: STOPPED_REVIEW_PENDING; RF01-SAFETY-CFG REVIEW_PENDING (terminal, plan=2); RF02-CONTRACTS-PKG REVIEW_PENDING (terminal, plan=2); PENDING_LINUX_HW
Last updated: 2026-11-22

## Grant & registration
- Approval: `2026-11-22 user explicit approval for grant V3 E0-FOUNDATION-02 (Schema v2, additional_bases={}, 4h, max_invocations=10, isolated worktrees under debug_output/E0-FOUNDATION-02/workspace, local_commit=true only on e0/e0-foundation-02-core and e0/e0-foundation-02-contracts, r1_local_commit=false) and human adjudication superseding E0-FOUNDATION-01 and SDK-SLICE-01 v1 under resealed 9/9 PARSER-HARDEN-01`; follow-up approvals `'theo khuyến nghị 1'` (one-use `--recover-plan` on `RF01-SAFETY-CFG` + running `RF02-CONTRACTS-PKG`) and `'đồng ý'` (one-use `--recover-plan` on `RF02-CONTRACTS-PKG`).
- Canonical grant: `debug_output/E0-FOUNDATION-02/workspace/docs/plans/E0-FOUNDATION-02.json` (SHA-256 `445cdbdc3e1891a01265efd8dcc1d42308a98a5dd9c50a925743d906895f1118`)
- Immutable start: `1795347822.4789095`; deadline: `1795362222.4789095` (4h); wrapper launches used: `4/10` (`RF01-SAFETY-CFG: plan=2, code=0, arbitration=0`; `RF02-CONTRACTS-PKG: plan=2, code=0, arbitration=0`).
- Isolated bases (all 3 clean, zero product edits/commits; original 6 root repos, 9 sealed governance files, and root `.audit/` unchanged):
  - `repo-core-kernel`: `e0/e0-foundation-02-core` @ `7f35b9d47619e22b0bc8a05e011f262b2dde1ee5`
  - `repo-contracts`: `e0/e0-foundation-02-contracts` @ `053982fdd9bed66688ea129036ee38969e3c1048`
  - `repo-hardware`: `e0/e0-foundation-02-hardware` @ `c2957cecd2168d9f16f528cdcf676d977219c37a`

## Unit outcomes
1. `RF01-SAFETY-CFG` (`R3`, `repo-core-kernel`): **REVIEW_PENDING (terminal)** (`plan=2, code=0, arbitration=0`; one-use recovery consumed; no retry allowed).
   - Round 1 (`20261122T114413-0752e02667d4486ba34fe8efe31267e5`): `cli_exit_code=0`, `68.84s`, raw `PLAN_VERDICT: NEEDS_FIX`. Zero preamble, 12/12 exact 7-key findings, 0 `**` issues. Strictly rejected `exit 21 / QUOTE_NOT_IN_PACKET` because `claude-fable-5-2` hallucinated 2 `MAJOR` quotes (`F9` misquoted `SafetyShield` as `SafetyConfig`; `F12` misquoted `alignof(DhLink) == 8` as `offsetof(DhLink) == 8`).
   - Recovery (`20261122T120434-08100ab17766479bbfc2f2e215dc3a17`, note `docs/plans/E0-FOUNDATION-02-RF01-recovery.json`): `cli_exit_code=0`, `83.72s`, raw **`PLAN_VERDICT: PASS`** (0 MAJOR/BLOCKER, 10 MINOR, 10/10 exact 7-key findings, 0 preamble). Rejected `exit 21 / QUOTE_NOT_IN_PACKET` solely because `F3 (MINOR)` omitted 1 word (`"tung"`).
2. `RF02-CONTRACTS-PKG` (`R2`, `repo-contracts`): **REVIEW_PENDING (terminal)** (`plan=2, code=0, arbitration=0`; one-use recovery consumed; no retry allowed).
   - Round 1 (`20261122T120636-4a014759ca4041bba4256ccc9cee3138`): `cli_exit_code=0`, `15.06s`, `538 B` stdout, strictly rejected `exit 21 / TOOL_CALL_MARKUP + MISSING_OR_DUPLICATE_FINAL_VERDICT`. Endpoint `claude-fable-5-2` emitted raw XML `<tool_call><function=bash>...cd /Users/Shared/gdrive-synology...</function></tool_call>` despite `--tools ''`.
   - Recovery (`20261122T130328-3c3909f81b94417a952a56e7a9fd6638`, note `docs/plans/E0-FOUNDATION-02-RF02-recovery.json`): hard **180s CLI timeout** (`elapsed_seconds=180.12`, `cli_exit_code=null`, `stdout=0 B`, `stderr=0 B`, `failure_kind="timeout"`, `routing_present` all `true`). Remains terminal `REVIEW_PENDING`.

## Live evidence for `STRUCT-DEBT-01`
Under resealed `PARSER-HARDEN-01` (9/9), all 3 previous formatting failure modes (`preamble`, `quote2`, `**` bold stripping) dropped to **0/4**, confirming the hardening worked as designed. However, **0/4** live runs achieved accepted PASS due to:
1. Upstream `claude-fable-5-2` proxy/model endpoint instability (`RF01` r1 hallucinated 2 `MAJOR` quotes; `RF02` r1 spontaneous `<tool_call><function=bash>` leak with unrelated macOS path; `RF02` recovery 180s silent timeout with 0 bytes).
2. Nonblocking `MINOR` exact-quote brittleness on literal `PLAN_VERDICT: PASS` (`RF01` recovery dropped 1 word in `F3 MINOR`, converting a 0-MAJOR `PASS` into terminal `exit 21`).

Full machine-readable evidence: `debug_output/E0-FOUNDATION-02/verification.json` and `debug_output/E0-FOUNDATION-02/baseline.json`.

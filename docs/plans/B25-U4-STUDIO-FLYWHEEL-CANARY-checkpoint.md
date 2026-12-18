# Checkpoint: B25-U4-STUDIO-FLYWHEEL-CANARY & Consolidated Main Verification

- **Task ID:** `B25-U4-STUDIO-FLYWHEEL-CANARY` (`R2`) + Final Consolidated Main Re-Verification
- **Repo / Branch:** `repo-hmi-studio` / `b25/studio-flywheel-canary` -> `b25/studio-r3-review-fix` -> `b25/studio-dual-review-fix` (merged `--no-ff` into `main` @ **`671b787889863566129365731e360c3354042d22`**)
- **Commits (EVERY non-merge commit `PROD_DIFF_SRC <= 800`):**
  - `B25-U4`: `85a76dbc5f61be80a127ef2a011227f148797b2a` (`PROD_DIFF_SRC=753 <= 800`)
  - `B25-AUDIT-STUDIO`: `583f8352202b48fab56894d93cc9c7a6c0484ab7` (`PROD_DIFF_SRC=2 <= 800`)
  - Merge `main` #1: `73647ac09c9e3238448fb77a956095e421c7d1f6`
  - `B25-R3-REVIEW-FIX-STUDIO`: `f81ce3a8467c522ce65184d488ef10483c331c9f` (`PROD_DIFF_SRC=526 <= 800`)
  - Merge `main` #2: `c289216cb38f7a071856cdb4ed058d0d1909552c`
  - `B25-DUAL-REVIEW-STUDIO-1`: `7e333ff7ab4857392c68fd96a5c96c4dfc4fa2f1` (`PROD_DIFF_SRC=503 <= 800`, per-segment/per-file symlink sandbox, strict `TryArr11` zero-tail `6/11`, `StudioShellHost` default `Operator`, `CadToSeamOlpWorkflow` Identity + `ClearOverlays()`, UI-thread marshaling)
  - `B25-DUAL-REVIEW-STUDIO-2`: `c76002e6758bd8320c63b535c1a5451cd8c2d7ba` (`PROD_DIFF_SRC=82 <= 800`, align `D9_sess` controller `< 1 ms` vs `D9_perc` perception with `dataset_builder.py:213-236`, dangling symlink/NTFS ADS/D3/D9 strictness, `ContextPin.PayloadVerified`)
  - `B25-DUAL-REVIEW-STUDIO-3`: `6356483d9203bbfd57e041a18b0d819a52fbc96b` (`PROD_DIFF_SRC=174 <= 800`, `_eventLock` + `_pumpWaiters` epoch-gated events, `150 mm / 30 deg` envelope, `ClearVerifiedStateLocked()`)
  - `B25-DUAL-REVIEW-STUDIO-4`: `2f3d437c299599d883d655f0bbc13fec11fb2539` (`PROD_DIFF_SRC=138 <= 800`, eliminate 12-RPC Wave8 amplification)
  - `B25-DUAL-REVIEW-STUDIO-5`: `9c7ab4070bcd41bc32aa453e61f2767c3a9b64a7` (`PROD_DIFF_SRC=208 <= 800`, single-pass shared 6-RPC F058 `_pollBudgetMs <= 155 ms`, eliminate `_stateLock -> ZmtpReqClient._sync` lock inversion, fail-closed OOB drop commands)
  - Final Consolidated `--no-ff` Merge `main`: **`671b787889863566129365731e360c3354042d22`** (`dirty=0`)
- **Worktrees (preserved):**
  - `debug_output/B25-COBOT-STUDIO-AVALONIA-V4/studio-u4-flywheel-canary-wt`
  - `debug_output/B25-COBOT-STUDIO-AVALONIA-V4/studio-dual-review-fix-wt`

## Delivered
- `SessionReplayEngine`: sandboxed multimodal `D1..D10` session loader checking `ReparsePoint`/`LinkTarget` on root, all intermediate segments, and every `.jsonl` file (blocking dangling symlinks, UNC, NTFS ADS `:`, files `> 256 MiB`, corrupt D1/D3/D9 fields, and non-zero inactive tails for both 6- and 11-element arrays), UpperBound duplicate-ts binary search `< 1 ms` sync (`D1`/`D3`/`D7`/`D8`/`D9_sess`/`D10` matching `dataset_builder.py:213-236`), 11-axis Digital Twin viewport playback, and `D9` Active vs Shadow Canary divergence aggregation.
- `FlywheelCanaryController` (`REGISTER_CANARY_MODEL`, `SET_CANARY_SHADOW_MODE` default `SHADOW_CANARY`, D9 divergence stats, 2-step T1 Expert TOCTOU-safe `PROMOTE_CANARY_MODEL` & `ROLLBACK_MODEL` with post-await live `PollNow()` and full registry/previous-model pin) + `SessionReplayPanel` (`HmiUnits` `deg`/`mm`/`"—"`, UI-thread marshaling) & `FlywheelCanaryPanel` wired into `StudioMainWindow`.
- `scripts/verify_studio_isolation_gate.ps1` (Gate 1–4 incl. `net8.0/*.dll` & `linux-x64` native ELF apphost scan + 3-repo `CROSS_REPO_3UI=ALL_3_UI_ISOLATED_PASS`).

## Dual Independent Read-Only Review (Pre-Merge Round-3/4 on `9c7ab407` & `23ac2863`)
- `brand-spec-reviewer` (`9b1782a7-0a99-4ead-ae23-8f108aa51b96`): **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR / 2 MINOR` non-blocking).
- `brand-code-reviewer` (`8728f3d2-85ad-4e70-ad4a-86c6661946a7`): **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR / 4 MINOR` non-blocking across both repos).

## Post-Merge Verification (`repo-hmi-studio main @ 671b7878` + `repo-hmi-cobot main @ f1d363b7` + Full Workspace)
- `dotnet build` (`net8.0`, `win-x64`, `linux-x64`, `-p:TreatWarningsAsErrors=true`): **`0W/0E`** on both repos.
- Unit / R3 4-Group / Avalonia Headless UI / Adversarial Regression tests: **`24/24` PASS** (`5 s`) on Studio `main`, **`40/40` PASS** (`5 s`) on Cobot `main`.
- Live 3-Process E2E directly on `main`:
  - Studio: **`1/1` PASS** (`f058_kill_ms=43.41 <= 250 ms`, `frozen_sha=02f5ef6dcc7c`, `shadow_d9_rows=2`, `replay_d1=12149`, `replay_max_skew_ns=0 < 1 ms`, **`LEAKED_PROCESSES=0`**).
  - Cobot: **`1/1` PASS** (`deadman_ms=2.69 < 50 ms`, `f058_kill_ms=44.01 <= 250 ms`, `span_node=sf_appr`, `tend_arc_off=true`, **`LEAKED_PROCESSES=0`**).
- Outsource Isolation Gate 1–4 directly on `main`:
  - `verify_cobot_isolation_gate.ps1`: **ALL 4 GATES PASS** (`COBOT_ISOLATED_PASS`, `40/40` PASS).
  - `verify_studio_isolation_gate.ps1`: **ALL 4 GATES PASS + `CROSS_REPO_3UI=ALL_3_UI_ISOLATED_PASS`** (across `repo-hmi-kuka @ 545c8efe`, `repo-hmi-cobot @ f1d363b7`, `repo-hmi-studio @ 671b7878`, `24/24` PASS).
- `./scripts/gate_local.sh --strict`: **`LOCAL_GATE: PASS`** (`Protected checksums: 9/9 PASS`, `repo-contracts: 2/2 PASS` `0.08 s`, `repo-core-kernel: 35/35 PASS` `19.89 s`, `repo-hardware: 4/4 PASS` `0.64 s`).
- All 8 pre-existing sibling repos verified 100% untouched (`repo-docs` remains `dirty=5`, other 7 `dirty=0`), `LEAKED_PROCESSES=0`.

# Checkpoint: B25-U3-STUDIO-OLP-COMPOSER (`U3A` + `U3B` + Dual-Review R1–R3 Hardening)

- **Task ID:** `B25-U3A-STUDIO-OLP-SHELL` + `B25-U3B-STUDIO-AI-COMPOSER-GATE` (`R3`)
- **Repo / Branches:** `repo-hmi-studio` / `b25/studio-olp-shell` -> `b25/studio-olp-composer` -> `b25/studio-flywheel-canary` -> `b25/studio-r3-review-fix` -> `b25/studio-dual-review-fix` (merged `--no-ff` into `main` @ **`671b787889863566129365731e360c3354042d22`**)
- **Commits (`R3` pending Human Safety Review sign-off; EVERY non-merge commit `PROD_DIFF_SRC <= 800`):**
  - `B25-U0` (`main` init): `77f5ea3a7a6ec6a5c164f1e38c66f0c8fafe3b30` (`PROD_DIFF_SRC=0`)
  - `B25-U3A`: `21d45b2bf88b427809aa3ade4e41f933fc903012` (`PROD_DIFF_SRC=789 <= 800`)
  - `B25-U3B`: `a084a51ccd31fe939aea156b3ad385640782f32e` (`PROD_DIFF_SRC=479 <= 800`)
  - `B25-AUDIT-STUDIO`: `583f8352202b48fab56894d93cc9c7a6c0484ab7` (`PROD_DIFF_SRC=2 <= 800`)
  - Merge `main` #1: `73647ac09c9e3238448fb77a956095e421c7d1f6`
  - `B25-R3-REVIEW-FIX-STUDIO`: `f81ce3a8467c522ce65184d488ef10483c331c9f` (`PROD_DIFF_SRC=526 <= 800`)
  - Merge `main` #2: `c289216cb38f7a071856cdb4ed058d0d1909552c`
  - `B25-DUAL-REVIEW-STUDIO-1..5` (on U3/U4 files): `7e333ff7` (`503`), `c76002e6` (`82`), `6356483d` (`174`), `2f3d437c` (`138`), `9c7ab407` (`208`)
  - Final Consolidated `--no-ff` Merge `main`: **`671b787889863566129365731e360c3354042d22`** (`dirty=0`)
- **Worktrees (preserved):**
  - `debug_output/B25-COBOT-STUDIO-AVALONIA-V4/studio-u3a-shell-cad-olp-wt`
  - `debug_output/B25-COBOT-STUDIO-AVALONIA-V4/studio-u3b-ai-composer-gate-wt`
  - `debug_output/B25-COBOT-STUDIO-AVALONIA-V4/studio-dual-review-fix-wt`

## Delivered
- Standalone `.NET 8` Avalonia (`11.2.5`, `net8.0`) solution `RobotHmi.Studio.sln` with `./local-sdk-feed/*.nupkg` (`4/4` v`0.1.0` SHA-256 verified), `nuget.config` (`packageSourceMapping` locking `RobotHmi.*` to `./local-sdk-feed`), deterministic `Directory.Build.props` (`PathMap=/studio/`, `DebugType=none`, `AllowUnsafeBlocks=false`, `TreatWarningsAsErrors=true`).
- `StudioOpenGlViewportAdapter` Digital Twin `.stl` CAD viewer (managed `GlInterface`, `0` P/Invoke/`unsafe`, polyline seam + highlight/violation rendering, resize/camera/HiDPI), `CadToSeamOlpWorkflow` (`Identity` transform, `ClearOverlays()`, strict JSON parser, `EXTRACT_CAD_WELD_SEAMS`, `REVIEW_CAD_SEAM_PROPOSALS`, `PLAN_MULTISEAM_WELD_JOB`, `OPTIMIZE_RTCP_WELD_JOB`).
- `StudioDaemonSession`: owned `_clock`/`_freshness`/`_transportConnected` under `_stateLock` (zero `ZmtpReqClient._sync` lock inversion), single-pass 6-RPC shared-deadline poll (`_pollBudgetMs <= 155 ms`, F058 `<= 250 ms`, no 12-RPC amplification for `B25-DEBT-01`), `_eventLock` + `_pumpWaiters` epoch-gated events, fail-closed `EnsureFreshIfConnectedIoLocked` on OOB drop, and fail-closed `ExecuteTypedIoSafe` on all 10 typed RPCs.
- `AiSkillComposerAndGateService` (ADR-010 Design-Time Human Gate: `DRAFT_PROPOSAL` strictly blocked in `AUTO`/`EXT`, `150 mm / 30 deg` envelope aligned with `ApprovedSkillTemplateRegistry.cpp:17`, 3D Envelope Preview -> `REGISTER` demoting prior frozen state -> `VERIFY` 64 corners + mandatory `ContextPin.PayloadVerified` + `ClearVerifiedStateLocked()` on mismatch -> 2-step T1 Expert TOCTOU-safe `FREEZE` SHA-256 verifying `SavedRevision == snapRev + 1UL`), `StudioShellHost` (default `HmiUserRole.Operator`), and `StudioMainWindow`.

## Dual Independent Read-Only Review (Pre-Merge Round-3/4 on `9c7ab407`)
- `brand-spec-reviewer` (`9b1782a7-0a99-4ead-ae23-8f108aa51b96`): **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR`).
- `brand-code-reviewer` (`8728f3d2-85ad-4e70-ad4a-86c6661946a7`): **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR / 2 MINOR` non-blocking on Studio).

## Post-Merge Verification (`repo-hmi-studio main @ 671b787889863566129365731e360c3354042d22`)
- `dotnet build` (`net8.0`, `win-x64`, `linux-x64`, `-p:TreatWarningsAsErrors=true`): **`0W/0E`**.
- Unit / R3 4-Group / Avalonia Headless UI / Adversarial Regression tests: **`24/24` PASS** (`5 s`; incl. `10,500` Fuzz, Property, real-TCP `ZmtpMockServer` shared-deadline F058 `<= 250 ms` & no lock inversion, ADR-010 TOCTOU drift tests).
- **Pending Human Safety Review (`R3`) sign-off:** `21d45b2b`, `a084a51c`, `583f8352`, `73647ac0`, `f81ce3a8`, `c289216c`, `7e333ff7`, `c76002e6`, `6356483d`, `2f3d437c`, `9c7ab407`, `671b7878`.

# Plan — `COBOT-STANDALONE-DAEMON-AND-U3C-DEBT01` (`R2`)

- **Date:** 2026-12-13
- **Repo / Branch / Worktree:** `repo-hmi-cobot` (`feat/cobot-standalone-daemon-cli-and-u3c-debt01` at `debug_output/COBOT-STANDALONE-DAEMON/cobot-wt`, base `main @ c280878`)
- **Risk Tier:** `R2` (standalone desktop `CobotDaemonClient` lifecycle & CLI endpoint validation + `STUDIO-UNIFY-U3C-DEBT-01` closure; `0` WPF, `0` NetMQ, `0` edits to 8 sibling repos / 9 sealed files / `ADR-001..013` / `BASELINE.json` / `E:\DEV_CONTEXT_PROJECTs\Robot_controller`, `0` file deletions)
- **Goals:**
  1. **Close `COBOT-STANDALONE-DAEMON-CLI-DEBT-01`:**
     - Extend `CobotLaunchOptions` in `src/RobotHmi.Cobot.App/Program.cs` with optional `--rep`, `--pub`, `--allow-lan` (preserving backward-compatible 2-arg ctor/defaults for existing callers/tests).
     - Enforce fail-closed endpoint validation (matching `HmiLaunchOptions` in KUKA): explicit `tcp://host:port` (1..65535), no userinfo/query/fragment/path/wildcard/`0.0.0.0`/`::`, loopback-only (`127.0.0.1`/`::1`/`localhost`) unless `--allow-lan`, paired `--rep` + `--pub` required (reject half-pair, duplicate flags, empty values, or `rep == pub`). Unify `--headless-smoke` with strict endpoint parsing (`--rep`/`--pub`/`--allow-lan`).
     - Wire real `CobotDaemonClient` lifecycle in `src/RobotHmi.Cobot.App/App.cs`: create `CobotDaemonClient(SafetyBannerGuard.MaxDisconnectReactionMs)` on desktop startup, pass into `new OmniCoreMainWindow(daemonClient: client, autoLoadStandardTechPacks: true)`, synchronize `HeaderBar.SetEndpoints(rep, pub)` when specified, keep default launch fail-closed `OFFLINE · F058` unless BOTH `--rep` and `--pub` are explicitly passed (then connect via `win.TryReconnectDaemon(rep, pub)`), and guarantee idempotent safe teardown (`win.RequestSafeDisconnect()` + `client.Dispose()`) on window close / `ShutdownRequested` / `Exit`.
  2. **Close `STUDIO-UNIFY-U3C-DEBT-01` (`3/3`):**
     - `#1` Update `StudioJobTransferView.Mount` back callback in `OmniCoreMainWindow.cs:86` to `() => ApplyMainTab(ActiveMainTab)` so returning from Studio Job in `AUTO` from `Viewport3D` restores `ViewportStage` cleanly (and reduces byte count).
     - `#2` Compact `CobotShellHost.cs` (`353 -> <= 350 L`, 0 behavioral change) and reduce `OmniCoreMainWindow.cs` size.
     - `#3` Add dedicated unit tests in `CobotStudioJobUnifyTests.cs` for `RECIPE_REQUIRED`, `ControllerPreflightVerified == false` (`NO_VERIFIED_STAGED_JOB`), and `OperatingMode == Auto && Wave7.AutExtEnabled == true` (`MODE_FORBIDDEN`), plus `AUTO` + `Viewport3D` -> Studio Job -> Back -> `ViewportStage` regression test.
  3. **TDD Tests (`tests/RobotHmi.Cobot.Tests/CobotStandaloneLaunchTests.cs`):**
     - Cover `CobotLaunchOptions.Parse` positive & fail-closed negative cases (`--rep`/`--pub` loopback, `--allow-lan`, half-pair, `rep == pub`, duplicate flag, `0.0.0.0`, `*`, LAN without `--allow-lan`, bad scheme/port/path), `App.CreateStandaloneSession` / `ApplyLaunchOptionsSafe` offline-by-default vs explicit `--rep`+`--pub` connect, Hamburger Reconnect on standalone desktop session, safe dispose on close, and Live daemon launch test (`RobotHmi.Cobot.exe --headless-smoke --rep ... --pub ...` + in-process standalone session connected to live `robotcontroller_daemon.exe`).
- **Verification Gates (`R2`):**
  - Product `src/` diff `< 800 L`, `git diff --check = 0`.
  - 3-target Release (`net8.0`, `win-x64`, `linux-x64`) `/WarnAsError` `0W/0E`.
  - 100% xUnit + Avalonia Headless + Live 3-Process E2E (`LEAKED_PROCS = 0`, `F058 <= 250 ms`).
  - `verify_cobot_isolation_gate.ps1 -KukaRepoRoot repo-hmi-kuka` **4/4 PASS + `CROSS_REPO_2UI = PASS`**.
  - Dual Independent Read-Only Review (`brand-spec-reviewer` + `brand-code-reviewer`): **2/2 `VERDICT: READY`**.
  - Local commit + `--no-ff` merge into root `repo-hmi-cobot main`, root Release `win-x64` rebuild, bidirectional `CROSS_REPO_2UI`, `./scripts/gate_local.sh --strict` (`9/9 PASS`), live headless WGC visual verification of `RobotHmi.Cobot.exe --rep tcp://127.0.0.1:5555 --pub tcp://127.0.0.1:5556 --packages-dir ...` connected live (`SAFE READY`, `[SIM]`, `6 DOF`), `OWN_LIVE_PROCS = 0`, and checkpoint/`CURRENT_STATE.md`/`DEBT.md` update.

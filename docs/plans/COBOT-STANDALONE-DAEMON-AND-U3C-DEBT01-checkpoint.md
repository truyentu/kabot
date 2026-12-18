# Checkpoint — COBOT-STANDALONE-DAEMON-AND-U3C-DEBT01

- **Task ID:** `COBOT-STANDALONE-DAEMON-AND-U3C-DEBT01` (`R2`)
- **Date:** 2026-12-13
- **Target Repo / Branch:** `repo-hmi-cobot` (`feat/cobot-standalone-daemon-cli-and-u3c-debt01` -> merged `--no-ff` into `main`)
- **Feature Commit:** `8b3ed9429c1fc3c68210017f6936abdefc758b76` (`8b3ed94`)
- **Merge Commit (`main`):** `2a7032427a41a71318e643532a112bca98083df1` (`2a70324`) — `TREE_EQUAL = True`, `ROOT_DIRTY = 0`
- **Plan:** `docs/plans/COBOT-STANDALONE-DAEMON-AND-U3C-DEBT01.md`
- **Debt Closed:** `COBOT-STANDALONE-DAEMON-CLI-DEBT-01` (`100% CLOSED_ON_CONSOLIDATED_MAIN`) + `STUDIO-UNIFY-U3C-DEBT-01` (`3/3 CLOSED_ON_CONSOLIDATED_MAIN`)

## Summary of Changes

1. **Standalone `CobotDaemonClient` Lifecycle & Fail-Closed CLI (`src/RobotHmi.Cobot.App/Program.cs`, `App.cs`):**
   - Extended `CobotLaunchOptions` with optional `RepEndpoint`, `PubEndpoint`, `AllowLan` (preserving 2-arg backward compatibility) and `HasDaemonEndpoints` + `ValidateEndpointsOrThrow()`.
   - Aligned `ValidateEndpoint` 1:1 with `ZmtpWire.ParseTcpEndpoint`: exact lowercase `tcp://`, forbids whitespace/control chars and `/`, `?`, `#`, `@`, `%`, `*`, enforces ASCII digit port `1..65535`, strict bracketed IPv6 literal parsing, canonicalizes IPv4-mapped IPv6 (`MapToIPv4()`) for both loopback/wildcard/broadcast filtering and `rep != pub` checking, loopback-only default unless `--allow-lan`.
   - Unified `--headless-smoke` with strict `CobotLaunchOptions.Parse` (exit `2` on invalid CLI args, `3` on connect fail, `0` on offline/live pass).
   - Added `App.CreateStandaloneDesktopSession()` wiring real `CobotDaemonClient(SafetyBannerGuard.MaxDisconnectReactionMs)` into `OmniCoreMainWindow`, keeping default launch fail-closed `OFFLINE · F058` while enabling Hamburger Reconnect and explicit `--rep`+`--pub` connect in `ApplyLaunchOptionsSafe`, with idempotent disposal on `win.Closed` and `desktop.Exit` (safe against cancelled `Closing` / `ShutdownRequested` and zero use-after-close).
2. **`STUDIO-UNIFY-U3C-DEBT-01` (`3/3`) Closure:**
   - `#1` `OmniCoreMainWindow.cs:86`: updated `StudioJobTransferView.Mount` back callback to `() => ApplyMainTab(ActiveMainTab)` (`AUTO` + `Viewport3D` -> Studio Job -> Back returns `ViewportStage`, file shrunk `-63 B` to `18.30 KB`).
   - `#2` `CobotShellHost.cs`: compacted `NotifyTechPacks` (`353 L -> 342 L <= 350 L`, `0` behavioral change).
   - `#3` `CobotStudioJobUnifyTests.cs` + `CobotStandaloneLaunchTests.cs`: added dedicated tests for `RECIPE_REQUIRED`, `ControllerPreflightVerified == false`, `Auto && Wave7.AutExtEnabled == true`, `AUTO` + `Viewport3D` Back regression, `29` fail-closed CLI endpoint vectors, non-Live `--headless-smoke` exit codes `0/2/3`, cancelled `Closing` preservation, real `Dispose()` verification, and Live C++ daemon connection (`--headless-smoke` + `CreateStandaloneDesktopSession`).

## Verification Evidence

- **Product Diff Budget:** `TOTAL_SRC_PRODUCT_DIFF = 219 L` (`<< 800 L`), `git diff --cached --check = 0`, 100% CRLF.
- **3-Target Release Build (`/WarnAsError`):** `net8.0`, `win-x64`, `linux-x64` -> `0 Warning(s), 0 Error(s)` (worktree & consolidated root `2a70324`).
- **Live 3-Process E2E + Unit Suites:** **13/13 PASS** (`LEAKED_PROCS = 0`, `0.000E+000 mm` FK parity, `F058 <= 250 ms`).
- **Consolidated Root Isolation Gate (`verify_cobot_isolation_gate.ps1 -KukaRepoRoot repo-hmi-kuka`):** **ALL 4 GATES PASS** (`167/167` Gate 1 + `50/50` Gate 4 + `CROSS_REPO_2UI = PASS: 4-core v0.1.4 SHA-256 Cobot==KUKA, KUKA 0-Avalonia, Cobot 5-pkg`).
- **Strict Local Gate (`./scripts/gate_local.sh --strict`):** **`LOCAL_GATE: PASS`** (`9/9` protected checksums, `4/4 + 43/43 + 8/8` CTest PASS).
- **Dual Independent Read-Only Review (Round-2):**
  - `brand-spec-reviewer`: **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR / 0 MINOR`).
  - `brand-code-reviewer`: **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR / 0 MINOR`).
- **Live Standalone Desktop GUI Verification (`RobotHmi.Cobot.exe` `2a70324` -> `robotcontroller_daemon.exe` `6e26c17`):**
  - Headless WGC screenshot `debug_output/COBOT-STANDALONE-DAEMON/screenshots/01_cobot_live_connected_daemon.png` inspected via `read_file`: green `SAFE READY (ManualT1)` banner, `[SIM]`, `6 DOF · ADR-009`, `Program (skill-flow/1.0): studio_live_cobot_gui_01`, `Studio Job` blue header button, `RT: SIM-WIN [PENDING_LINUX_HW]`, `BCO: OK`. Clean exit (`OWN_LIVE_PROCS = 0`).
- **Workspace Hygiene:** `9/9` root code repos `dirty = 0`, `0` edits to `E:\DEV_CONTEXT_PROJECTs\Robot_controller`, `PENDING_LINUX_HW`, `hardware_validated = false`, `live_arc_execution_authorized = false`.

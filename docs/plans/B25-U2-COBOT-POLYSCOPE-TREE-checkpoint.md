# Checkpoint: B25-U2-COBOT-POLYSCOPE-TREE (`U2A` + `U2B` + Dual-Review R1–R4 Hardening)

- **Task ID:** `B25-U2A-COBOT-DAEMON-SAFETY` + `B25-U2B-COBOT-POLYSCOPE-TREE` (`R3`)
- **Repo / Branches:** `repo-hmi-cobot` / `b25/cobot-daemon-safety` -> `b25/cobot-polyscope-tree` -> `b25/cobot-r3-review-fix` -> `b25/cobot-dual-review-fix-r3` (merged `--no-ff` into `main` @ **`f1d363b78a29f7d6735c657d8bbb63241eff1755`**)
- **Commits (`R3` pending Human Safety Review sign-off; EVERY non-merge commit `PROD_DIFF_SRC <= 800`):**
  - `B25-U2A`: `91a02f0664357031a0e058749544b7164caec6f8` (`PROD_DIFF_SRC=438 <= 800`)
  - `B25-U2B`: `9b497f529532fde9c1552890504e8e682797dbe0` (`PROD_DIFF_SRC=659 <= 800`)
  - `B25-AUDIT-COBOT`: `271d5ccce9222f911b81c152f7ef2846df9f4997` (`PROD_DIFF_SRC=12 <= 800`)
  - Merge `main` #1: `887ff282f10ce8c5b853a49fcb464c2c60c39578`
  - `B25-R3-REVIEW-FIX-COBOT`: `7f6dfaf7e07fafd4f1b0f60c779d4ddab86d231d` (`PROD_DIFF_SRC=424 <= 800`)
  - Merge `main` #2: `e815bbce13198ae298ac39c9e233eb677285130c`
  - `B25-DUAL-REVIEW-COBOT-1`: `852d585f5dcd14d664f7ab370bb82c6913a9fb30` (`PROD_DIFF_SRC=519 <= 800`, strict DAG `_deadmanLock -> _deadman._sync -> _ioLock -> _stateLock`, `"arc_enabled"` fail-closed matching `Wave8CellOpsCoordinator.cpp:423-425`, `IsArcOff`, zero-tail `M2-DEBT-02`)
  - `B25-DUAL-REVIEW-COBOT-2`: `ded0a810e904c8d64506c14d0bcfb05bfb6ba611` (`PROD_DIFF_SRC=194 <= 800`, remove public `RawClient`, UI-thread marshaling & route switching, `SkillFlowTreeModel` target precedence)
  - `B25-DUAL-REVIEW-R3-COBOT-1`: `592e581c27dff16d981b69f43c2b52ac54327fda` (`PROD_DIFF_SRC=647 <= 800`, `#BSTEP`/`Dispose()` unconditional `JOG_STOP`, bounded stop timeout, Deadman DAG serialization, `OmniCoreMainWindow` disconnect/stale propagation, `_disposed` guards)
  - `B25-DUAL-REVIEW-R3-COBOT-2`: `771d8aae601af576677f71c2ca6d10d9b6a0e523` (`PROD_DIFF_SRC=303 <= 800`, atomic `TryClaimBstepStopLocked`, epoch-scoped `EnqueueGuaranteedJogStop`, `CobotShellHost` `_viewportSync`/`_bannerEmitSync`)
  - `B25-DUAL-REVIEW-R3-COBOT-3`: `80d08eb20f37c496d2a85ab41790e96b71f22962` (`PROD_DIFF_SRC=773 <= 800`, port owned `_clock`/`_freshness`/`_transportConnected` eliminating real-TCP `ZmtpReqClient._sync` blocking + shared 6-RPC F058 `_pollBudgetMs <= 155 ms`, stale emergency stops `WELD_ARC_STOP`/`STOP_JOB`/`JOG_STOP`/`ESTOP`, `CobotShellHost` `_tickGen` + `dispatchJogStop` outside `_sync`, `MINOR-C1..C4`)
  - `B25-DUAL-REVIEW-R4-COBOT-1`: `2b1b93da658a3d988e67b477544434b07a90fbbd` (`PROD_DIFF_SRC=468 <= 800`, `fromPump` propagation eliminating `StopPump()` deadlock, split `_bannerSeq`/`_telemetrySeq`, drain pending `JOG_STOP` on `Disconnect()`, `< 35 ms` jog-start `_deadmanLock` bound, `CobotShellHost` `_detectedCia402Hw` disconnect reset)
  - `B25-DUAL-REVIEW-R4-COBOT-2`: `23ac2863d38e2d916fee5ac90a46724f1b66efee` (`PROD_DIFF_SRC=43 <= 800`, drain pending guaranteed `JOG_STOP` before `SendCommand`, `CompileAndSelectSkillFlow`, `PollNow`, and `SubPumpLoop`)
  - Final Consolidated `--no-ff` Merge `main`: **`f1d363b78a29f7d6735c657d8bbb63241eff1755`** (`dirty=0`)
- **Worktrees (preserved):**
  - `debug_output/B25-COBOT-STUDIO-AVALONIA-V4/cobot-u2a-daemon-safety-wt`
  - `debug_output/B25-COBOT-STUDIO-AVALONIA-V4/cobot-u2b-polyscope-techpacks-wt`
  - `debug_output/B25-COBOT-STUDIO-AVALONIA-V4/cobot-dual-review-fix-wt`
  - `debug_output/B25-COBOT-STUDIO-AVALONIA-V4/cobot-r3-fix-wt`

## Delivered
- `CobotDaemonClient`: acyclic lock DAG `_eventLock -> _deadmanLock -> _deadman._sync -> _ioLock -> _stateLock`, zero `ZmtpReqClient._sync` blocking on real TCP, single-pass 6-RPC shared-deadline poll (`_pollBudgetMs <= 155 ms`, autonomous F058 `<= 250 ms`), Touch Deadman `< 50 ms` `JOG_STOP` + `100 ms` heartbeat + epoch-scoped guaranteed stop drain, `#BSTEP` fail-closed T1/Focus/Deadman/ArcOff + forced stop on release/`Dispose()`, emergency stops (`WELD_ARC_STOP`/`STOP_JOB`/`JOG_STOP`/`ESTOP`) allowed while connected even if stale, `"arc_enabled": false` fail-closed MachineTending guard, sticky `[SIM]`/`[HW — CiA-402]` badge, and `CobotAxisProjection` (`3..11` N-DOF `deg`/`mm`/`"—"`, zero-tail `M2-DEBT-02`).
- `SkillFlowTreeModel` (14-node PolyScope `skill-flow/1.0` matching `SkillFlowFrontendCompiler.cpp`, strict `ContainsKey` fail-closed JSON parser, `SourceSpan.node_id` live highlight), `PolyScopeWorkspacePanel` (UI-thread marshaling, flattened row mapping, F058 stale clear, 11-DOF readout), `OmniCoreMainWindow` + `CobotShellHost` (disconnect/stale viewport+overlay clear, monotonic `_sessionGen`/`_tickGen`), 3 dynamic URCap `ITechPack`s (`Welding`, `MachineTending E7`, `Vision6D`), and `scripts/verify_cobot_isolation_gate.ps1`.

## Dual Independent Read-Only Review (Pre-Merge Round-4 on `23ac2863`)
- `brand-spec-reviewer` (`9b1782a7-0a99-4ead-ae23-8f108aa51b96`): **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR / 2 MINOR` non-blocking).
- `brand-code-reviewer` (`8728f3d2-85ad-4e70-ad4a-86c6661946a7`): **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR / 2 MINOR` non-blocking on Cobot).

## Post-Merge Verification (`repo-hmi-cobot main @ f1d363b78a29f7d6735c657d8bbb63241eff1755`)
- `dotnet build` (`net8.0`, `win-x64`, `linux-x64`, `-p:TreatWarningsAsErrors=true`): **`0W/0E`**.
- Unit / R3 4-Group / Avalonia Headless UI / Adversarial Regression tests: **`40/40` PASS** (`5 s`; plus pre-merge 5x stress `200/200` PASS on `23ac2863`, incl. `10,500` Fuzz & real-TCP `ZmtpMockServer` contention `< 50 ms` Deadman / `<= 250 ms` F058).
- Live 3-Process E2E (`robotperception_daemon.exe` + `robotcontroller_daemon.exe` + `RobotHmi.Cobot.exe --headless-smoke`): **`1/1` PASS** (`deadman_ms=2.69`, `f058_kill_ms=44.01`, `span_node=sf_appr`, `tend_arc_off=true`, **`LEAKED_PROCESSES=0`**).
- Outsource Isolation Gate 1–4 (`verify_cobot_isolation_gate.ps1` directly on `repo-hmi-cobot main`): **ALL 4 GATES PASS** (`COBOT_ISOLATED_PASS`, `40/40` tests PASS, `0` PDB / `0` P/Invoke / `0` unsafe / `0` WPF / `0` NetMQ / `0` MockServer / `0` path leak).
- **Pending Human Safety Review (`R3`) sign-off:** `91a02f06`, `9b497f52`, `271d5ccc`, `887ff282`, `7f6dfaf7`, `e815bbce`, `852d585f`, `ded0a810`, `592e581c`, `771d8aae`, `80d08eb2`, `2b1b93da`, `23ac2863`, `f1d363b7`.

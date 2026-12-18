# Plan — `CI-U8-COBOT-COMMUNICATION-IO-SUBMIT-AUTEXT` (`INSPIRE-COBOT-HMI-V1`, Unit 8/10)

- **Status:** `APPROVED_GOLDEN_SCREEN` (`inspire/ci-u8-comm-io-submit-autext @ d9f415339c10d56d28f8ced341166041b26678de`, parent `3abc332b`, `STAGED_PROD_DIFF_SRC = 777 <= 800`, Dual Review `2/2 READY`, Isolation Gate `4/4 PASS` [`126/126` + `40/40`], `./scripts/gate_local.sh --strict` `LOCAL_GATE: PASS`, Live QA `6/6` PNGs **APPROVED** by Project Owner)
- **Risk Tier:** **`R2`** (all `M6-02` Safety I/O is 100% read-only; `M6-01/03/04` invoke existing IPC commands via `CobotDaemonClient.SendCommand`; zero edits to `CobotDaemonClient.cs`, RT/Deadman, or `OmniCoreMainWindow.cs`)
- **Base Commit:** `repo-hmi-cobot` `inspire/ci-u7-3d-hud-tcp-frames-profiles @ 3abc332be768192d0e24fd7678275d566e0fff2f`
- **Target Worktree / Branch:** `debug_output/INSPIRE-COBOT-HMI-V1/ci-u8-comm-io-submit-autext-wt` (`inspire/ci-u8-comm-io-submit-autext`)
- **Target Ledger IDs (`4` IDs -> `43/54`):**
  1. `M6-01` (`UP-07`): Digital I/O 64-ch Bank Grid (`GET_DIGITAL_IO_BANK`, `SET_DIGITAL_OUTPUT_SAFE`)
  2. `M6-02` (`ADAPT_INTENTIONAL`): Safety Configurable I/O & Cell Interlock Status Panel (**100% READ-ONLY**, yellow/red cards, separated `Drive Fault Pin` vs `Drive Fault Latched`)
  3. `M6-03` (`UP-07`): Background Submit (`SPS.SUB`: `CONFIGURE_SUBMIT_TASK`, `CONTROL_SUBMIT_STATE`, `SubmitState ∈ {DESELECTED, RUNNING, STOPPED, ERROR_STATE}`, conflict-pin banner)
  4. `M6-04` (`UP-03`): External PLC (`AUT_EXT`: `CONFIGURE_AUT_EXT_CELL` blocking shipping pin `1025` with `SHIPPING_1025_MOVE_ENABLE_BLOCKED`, `STEP_AUT_EXT_PLC_IO`, 2-way lamps, allowlist `<= 32`, `UP-11` Touch Numeric Keypad)

## Files Allowed (`PROD_DIFF_SRC <= 800`, `gt240 = 0`, all views `<= 300 L / 18.00 KB`)
1. `src/RobotHmi.Cobot.App/Apps/DigitalIoBankGrid.cs` *(new, `<= 160 L / 18.00 KB`)*
2. `src/RobotHmi.Cobot.App/Apps/SubmitAndAutExtView.cs` *(new, `<= 160 L / 18.00 KB`)*
3. `src/RobotHmi.Cobot.App/Apps/CommunicationIoView.cs` *(new, `<= 150 L / 18.00 KB`)*
4. `src/RobotHmi.Cobot.App/Viewport3D/Viewport3DHudOverlay.cs` *(modify `+6..8 L`, `<= 148 L / 17.85 KB`, preserving `OmniCoreMainWindow.cs` at `0` edits / `17.99 KB`)*
5. `tests/RobotHmi.Cobot.Tests/CobotCommunicationIoSubmitAutExtTests.cs` *(new; `0` edits to `12` frozen test files / `119` tests)*

## Verification & Done Criteria
- `G-POS-09`, `G-NEG-09`, F058 offline/stale `"—"`, `M6-02` zero-write static+UI proof, fuzz `>= 10,500` cases.
- `audit_modularity.py` `PASS` (`fail=0, warn=0, gt240=0`), `EXACT_PROD_DIFF_SRC <= 800`.
- 3-target Release build `0W/0E`; `dotnet test` `100% PASS`; `verify_cobot_isolation_gate.ps1` `4/4 PASS` (using `$env:TEMP = $env:TMP = "E:\iso_tmp"`).
- `./scripts/gate_local.sh --strict` `LOCAL_GATE: PASS` (`9/9` checksums, `100%` CTest).
- Live Desktop Visual QA (`5/5` PNGs `live_ci_u8_01..05.png` at `1280×800` & `1920×1080`, `REMAINING_PROCS = 0`).
- Dual Independent Read-Only Review (`brand-spec-reviewer` + `brand-code-reviewer` `2/2 VERDICT: READY`) -> re-verify after final edit -> 1 local commit on `inspire/ci-u8-comm-io-submit-autext` -> update checkpoint, ledger, `CURRENT_STATE.md`, `DEBT.md`.

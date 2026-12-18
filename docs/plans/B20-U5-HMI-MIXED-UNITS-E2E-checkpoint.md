# Checkpoint: B20-U5-HMI-MIXED-UNITS-E2E

- **Trạng thái:** `DONE` (`PENDING_HUMAN_SAFETY_REVIEW_R3`, `PENDING_LINUX_HW`)
- **Date:** `2026-12-01`
- **Repo / Branch / Commit:** `repo-hmi` / `b20/hmi-mixed-units-e2e` (`fa927b2e12d4957ea210bda65eaac5d56ed74227`, review fix atop `719670880b19f31f783399e2d8b9139a0377fd31`) -> `--no-ff` merge `7d16ce5b256a32c6c0997275d1fc5ab4bc152118` on `main`

## 1. Files Changed & Scope Metrics
- `11` files (`<= 11` allowed): `src/RobotHmi.Protocol/{IpcContractsDto,JogDeadmanCoordinator,PositionerSupervisionModel,PendantViewModel,PendantViewModel.Ndof}.cs`, `src/RobotHmi.App/{MainWindow.xaml,MainWindow.xaml.cs,MainWindow.Ndof}.cs`, `tests/RobotHmi.Tests/{Program,PendantSafetyVmTests,CrossProcessDaemonE2eTests}.cs`.
- `PROD_DIFF = 390` (`<= 800`), `MainWindow.xaml.cs = 498` (`<= 500` lines), `0` edits to `.csproj`/`.sln`, `F059_VIOLATIONS = 0` (`0` NuGet/PInvoke/`unsafe`).

## 2. Verification Evidence
- Release build (`dotnet build -c Release -warnaserror`): `0 Warning(s), 0 Error(s)` on both worktree and consolidated root `repo-hmi`.
- Consolidated post-merge 3-process E2E (`u5_e2e_postmerge.log`):
  - `[E3-U9] ALL PENDANT SAFETY VM TESTS PASSED` (`p50=0.200 us, p99=2.500 us, keepalives=2000`)
  - `[B19U7_F059_AUDIT] F059_VIOLATIONS=0`
  - `[STA_WPF_SMOKE_PASS]`
  - `[B20_NDOF_E2E_PASS] scara4=ok gantry5_ppprr=ok cobot7r=ok workcell9=ok` (4-DOF SCARA `RRRP` `mm`/`deg`, 5-DOF `PPPRR` Gantry `mm <-> SI m` jog + Deadman release `< 50 ms` immediate `JOG_STOP` + QP Cartesian jog, 7R Cobot `J7` jog, 9-DOF `6R + 1P Track + 2R Positioner` external axes `mm` + `deg` unified via `EffectiveJointKindMask11`)
  - `[B11U2_DIRECT_FLYWHEEL] joints=547918 weld=25107 d7=392 d8=18461 d10=6 d9=349 interventions=123 max_skew_ns=250000` (`0.25 ms < 1 ms`, live `repo-perception-ai` `flywheel.cli` ingesting N-DOF D1 `joint_states.jsonl` with `0` modifications to `repo-perception-ai`)
  - `[B11U2_SHED_CHECK] disk_pct=95.00 dropped_d1=706 d10_protected=true`
  - `[E4U6_E2E_POLL_MS] p50_ms=29.62 p99_ms=43.49`, `[E3-U8] ALL PROTOCOL TESTS PASSED`, `LEAKED_PROCESSES = 0`
- Final `./scripts/gate_local.sh --strict`: `PASS` (`9/9` protected checksums, `2/2` contracts, `35/35` core, `4/4` hardware; `u5_gate_local_final.log`).
- Reviewer disclosure: Subagent quota hit `429 RESOURCE_EXHAUSTED` after Step 2 hardening; executed independent parent spec + code audit sequentially per `brand-global.md` (`0 BLOCKER / 0 MAJOR`); `R3` requires Human Safety Review sign-off before real hardware execution.

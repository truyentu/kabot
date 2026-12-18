# Checkpoint — `KUKA-B24-DEBT02-U2-WORKSPACE-AND-STATION-BRIDGE`

- **Date:** 2026-12-13
- **Status:** COMPLETED & MERGED TO `repo-hmi-kuka main`
- **Risk Tier:** `R2` (pure `repo-hmi-kuka`; 0 edits to 8 sibling repos / 9 sealed files / `ADR-001..012`; 0 Avalonia; 0 NetMQ; 0 file deletions)
- **Feature Branch / Commits:** `feat/kuka-b24-debt02-u2-ws-station` @ `62d92511` + `9eef798f1185590f725daf775d1fe0c510be3e00` (`9eef798f`, live GUI `SYNC.station.execution_ready` fail-closed fix)
- **Worktree:** `debug_output/KUKA-16X10-3D/kuka-b24-u2-wt`
- **Root Merge Commit:** `repo-hmi-kuka main` @ `9e42edccb7ccb2e0a36fea54876a4c870fb4f992` (`9e42edcc`, `--no-ff`, parents `682b5e15` + `9eef798f`, `TREE_EQUAL = True`, tree `06d087216173377fad06e24c6fbe93f72f053b67`)

## 1. Files Changed & Diff Ceiling
| File | Lines | Category |
|---|---:|---|
| `src/RobotHmi.Kuka.App/Hmi/Bridge/KukaWorkspaceAndStationBridge.cs` | +756 / -0 | Product (`src/`) |
| `src/RobotHmi.Kuka.App/Hmi/Bridge/HmiSimOpTranslator.cs` | +9 / -27 | Product (`src/`) |
| `tests/RobotHmi.Kuka.Tests/Hmi/Bridge/KukaWorkspaceAndStationBridgeU2Tests.cs` | +959 / -0 | Test |
| `scripts/verify_kuka_isolation_gate.ps1` | +2 / -2 | Gate 4 filter |

- **Total product `src/` diff vs `60fb5114`:** `756 + 36 = 792 L` (`< 800 L` ceiling).
- **Formatting / hygiene:** `git diff --cached --check` clean; 0 Avalonia references; 0 NetMQ; 0 host path leaks.

## 2. Implemented Capabilities
- Extracted `KukaWorkspaceAndStationBridge` with `_stateSync` enforced as a **100% strict leaf lock** across all 14 lock blocks (0 calls to `_owner.*`, `Refusal(...)`, `_adapter.*`, or `SendRaw(...)` inside `lock (_stateSync)`) and `_stateEpoch` guards across every RPC.
- Hydrated `SYNC.workspace` from `GET_WORKSPACE_ZONES` (zero extra steady-state RPCs on 20 Hz `SYNC`; MockServer `UNSUPPORTED_COMMAND` fallback on readback only) with mandatory `catalog_revision` + `expected_revision` 64-hex CAS, `start_held` in `SYNC`, and exact `WorkspaceValidation.TryParse` compliance.
- Wired `WORKSPACE_SAVE_GEOMETRY` -> `CONFIGURE_WORKSPACE_ZONES` (real 1 kHz `WorkspaceZoneMonitor` enforcement), converting Cartesian `[X,Y,Z,A,B,C]` (mm/deg, `A=rz, B=ry, C=rx`) <-> `origin_xyz_mm`/`origin_rpy_rad[C,B,A]` and Axis-specific `deg<->rad`/`mm<->m` across 11-slot arrays; rejects signal-only `INSIDE`/`OUTSIDE` modes (`UNSUPPORTED_WORKSPACE_MODE_SIGNAL_ONLY`) and cleanly distinguishes definitive pre-commit refusals (`accepted: false`) from post-commit/ambiguous `LOG_ERROR`/`IO_ERROR`/corrupt readback (`WorkspaceEditState.Unknown + NeedsReadback = true`).
- Hydrated `SYNC.station` from `GET_EXTERNAL_AXES` (compatible with `StationWorkspaceViewModel`, `ProgramWorkspaceViewModel.StationExecutionReady`, and `ServiceRestoreComparison`: includes `adapter="CONFIG_SIM"`, `saved.station_id="CELL_SIM_01"`, and strict whitelist fail-closed `execution_ready = _extLoaded && string.IsNullOrEmpty(stationError) && !_extState.CalibCorrupt && (CalibState is "IDLE" or "COMPLETED")` with missing daemon `calib_state` defaulting to `""` -> fail-closed; live 20 Hz E1/E2 projection from `jp.Q11`, fail-closed on invalid limits) and wired `EXT_ROOT_4PIN` -> `CALIBRATE_EXTERNAL_ROOT_4PIN`, `POSITIONER_CALIB_START/RECORD/FINISH` -> `START/RECORD/FINISH_POSITIONER_CALIB`, and `POSITIONER_ANGLE_SET` -> `SET_POSITIONER_ANGLE` under strict T1 + Focus + Deadman + `VirtualEnable` + `IDLE` + `!JobActive` + `IsArcOff` + `speed_scale <= 0.25`.
- Enforced transparent fail-closed refusals (`success: false, accepted: false, error: UNSUPPORTED_DAEMON_IPC:<OP>`) with zero fake local persistence on all 15 unsupported sub-ops (`WORKSPACE_SAVE_SIGNALS`, `RETEACH_POLICY_SAVE`, `STATION_*`, `EXT_CAL_*`).

## 3. Verification Evidence (Post-Merge on Root `repo-hmi-kuka main @ 9e42edcc`)
- `dotnet build RobotHmi.Kuka.sln -c Release /p:TreatWarningsAsErrors=true`: **0 Warning(s), 0 Error(s)**.
- Full-shell regression (`KukaWorkspaceAndStationBridgeU2Tests`, `7/7 PASS`): `FullHmiShell_ConnectAndSync_NoCrash_AndStationExecutionReadyFailClosed(is8Axis: False/True)` exercises full `HmiShellViewModel` across 12 routes + 5 independent fail-closed `execution_ready=false` cases (`IN_PROGRESS`, `CALIB_ERROR` with `calib_corrupt=false`, omitted `calib_state`, `calib_corrupt=true`, `GET_EXTERNAL_AXES` `IO_ERROR`).
- `dotnet test ... --filter "Category=Live3ProcessE2E"` (`ROBOTHMI_E2E_REQUIRE_LIVE=1`, `High`): **6/6 PASS**, `POST_MERGE_LEAKED_PROCS = 0`:
  - `KUKA_16X10_U3_3PROC_E2E_PASS fk_err_mm=0.000E+000 world_dz=24.78 base_rot90_dy=24.78 tool_cos=1.00000 f058_ms=116.99`
  - `KUKA_16X10_U2_3PROC_E2E_PASS robots=3 stls=21 max_fk_err_mm=0.000E+000 j1_jog_deg=0.222 f058_ms=84.66`
  - `KUKA_16X10_U1_3PROC_E2E_PASS robots=3 stls=21 max_fk_err_mm=0.000E+000 f058_ms=72.01`
  - `LIVE_B24_U1_FRAMES_CALIB_PASS fk_err_mm=0.000E+000 f058_ms=32.36`
  - `B24_3PROC_E2E_PASS f058_kill_ms=36.06`
  - `LIVE_B24_U2_WS_STATION_PASS fk_err_mm=0.000E+000 root4_rms_mm=0.0000 e1_deg=12.00 e2_deg=-15.00 f058_ms=30.63`
- `pwsh scripts/verify_kuka_isolation_gate.ps1`: **4/4 PASS** (Gate 1: `1035/1035 PASS`, Gate 2: PASS, Gate 3: `KUKA_ISOLATED_PASS; 4-core v0.1.3, 0-Avalonia per ADR-012`, Gate 4: `52/52 PASS`).
- `pwsh repo-hmi-studio/scripts/verify_studio_isolation_gate.ps1`: **4/4 PASS** (`CROSS_REPO_3UI=ALL_3_UI_ISOLATED_PASS`).
- `./scripts/gate_local.sh --strict` (`High`, Git Bash): **`LOCAL_GATE: PASS (9/9)`** (`repo-contracts 4/4 [0.36 s]`, `repo-core-kernel 43/43 [40.16 s]`, `repo-hardware 8/8 [3.23 s]`, `Protected checksums: 9/9 PASS`).
- Independent Dual Review (Round 2 on `62d92511` & Round 4 Final on `9eef798f`):
  - `brand-spec-reviewer` (`4a753b76`): **VERDICT: READY** (0 BLOCKER, 0 MAJOR, 0 MINOR).
  - `brand-code-reviewer` (`b4a1ead2`): **VERDICT: READY** (0 BLOCKER, 0 MAJOR, 0 MINOR).
- Live 16:10 Computer Use Visual Verification on root `RobotHmi.Kuka.exe` connected to real `robotcontroller_daemon.exe` (`4d60f610`) + `robotperception_daemon.exe` (`ac0dc88b`): 0 crashes, `OWN_LIVE_PROCS = 0`, `ControlStatus(release=true) -> ready`; 4 screenshots captured & inspected in `debug_output/KUKA-16X10-3D/screenshots/`:
  - `04_u3_live_world_jog_rail.png` (`WORLD` Jog Rail `X/Y/Z mm` live + `A/B/C ORI LOCK` + 7-STL KUKA KR10 R1420)
  - `05_u1_live_frames_calib.png` (`Tool/Base · SIM` live `welding_torch` `Z=150 mm` + 64-hex CAS revision)
  - `06_u2_live_workspace.png` (`Workspace monitoring` `VALID`, 8 `WORLD` regions, `CONFIG_SIM`)
  - `07_u2_live_station.png` (`Station configuration` `CELL_SIM_01`, `INDEPENDENT`, revision `0f299a5a`)
- Sibling code repos: 8/8 untouched (`9/9` root code repos `dirty=0`).
- Governance constraints preserved: `PENDING_LINUX_HW`, `hardware_validated=false`, `live_arc_execution_authorized=false`.

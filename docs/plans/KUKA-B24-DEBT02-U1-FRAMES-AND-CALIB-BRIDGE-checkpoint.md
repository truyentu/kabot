# Checkpoint — `KUKA-B24-DEBT02-U1-FRAMES-AND-CALIB-BRIDGE`

- **Date:** 2026-12-13
- **Status:** COMPLETED & MERGED TO `repo-hmi-kuka main`
- **Risk Tier:** `R2` (pure `repo-hmi-kuka`; 0 edits to 8 sibling repos / 9 sealed files / `ADR-001..012`; 0 Avalonia; 0 NetMQ; 0 file deletions)
- **Feature Branch / Commit:** `feat/kuka-b24-debt02-u1-frames-calib` @ `0b7d0c3fd7667737c7e3470e7d8e18080b45022c` (`0b7d0c3f`)
- **Worktree:** `debug_output/KUKA-16X10-3D/kuka-b24-u1-wt`
- **Root Merge Commit:** `repo-hmi-kuka main` @ `60fb51146a925d516998367c5c9b299216be4351` (`60fb5114`, `--no-ff`, `TREE_EQUAL = True`, tree `9493d8a86b0150055c5afe4a8df20056ff6a2ab8`)

## 1. Files Changed & Diff Ceiling
| File | Lines | Category |
|---|---:|---|
| `src/RobotHmi.Kuka.App/Hmi/Bridge/KukaFramesAndCalibBridge.cs` | +718 / -0 | Product (`src/`) |
| `src/RobotHmi.Kuka.App/Hmi/Bridge/HmiSimOpTranslator.cs` | +15 / -39 | Product (`src/`) |
| `tests/RobotHmi.Kuka.Tests/Hmi/Bridge/KukaFramesAndCalibBridgeU1Tests.cs` | +824 / -0 | Test |
| `scripts/verify_kuka_isolation_gate.ps1` | +1 / -1 | Gate 4 filter |

- **Total product `src/` diff:** `718 + 54 = 772 L` (`< 800 L` ceiling).
- **Formatting / hygiene:** `git diff --cached --check` clean; 0 Avalonia references; 0 NetMQ; 0 host path leaks.

## 2. Implemented Capabilities
- Extracted `KukaFramesAndCalibBridge` with `_stateSync` enforced as a **100% strict leaf lock** (zero calls to `_owner.Ok`, `_owner.Error`, `_adapter.*`, or `SendRaw` inside `lock (_stateSync)`, preventing AB-BA lock inversion with `GenericDaemonIpcAdapter.ForceDisconnectFast()`), plus `_stateEpoch` guards across all RPCs.
- Populated `SYNC.tools[]` (from `GET_TOOL_LIST`) and `SYNC.bases[]` (from `GET_CALIBRATION_STATE`) with content-addressed 64-hex SHA-256 revisions and zero extra steady-state RPCs on 20 Hz `SYNC`.
- Wired `FRAME_SAVE` (Tool -> `UPSERT_TOOL`; Base numeric save fails closed `BASE_NUMERIC_SAVE_UNSUPPORTED_BY_DAEMON`), `FRAME_USE` / `FRAMES` (`SELECT_ACTIVE_TOOL` + active Base `T_world_base` resolution + T1/Homed/IDLE/MotionLocked/JobActive/ArcOff preconditions).
- Wired `CAL_BEGIN` / `CAL_CAPTURE` / `CAL_RETAKE` / `CAL_SOLVE` (idempotent post-solve re-solve for `Result -> Back -> Next`) / `CAL_SAVE` / `CAL_CANCEL` (with real daemon rollback on post-solve cancel) down to `START/RECORD/FINISH_TCP_CALIBRATION`, `CALIBRATE_TCP_ORIENTATION_ABC`, `START/RECORD/FINISH_BASE_CALIBRATION`, and `CALIBRATE_BASE_INDIRECT_4PT`.

## 3. Verification Evidence (Post-Merge on Root `repo-hmi-kuka main @ 60fb5114`)
- `dotnet build RobotHmi.Kuka.sln -c Release --no-restore -p:TreatWarningsAsErrors=true`: **0 Warning(s), 0 Error(s)**.
- `dotnet test ... --filter "Category=Live3ProcessE2E"` (`ROBOTHMI_E2E_REQUIRE_LIVE=1`): **5/5 PASS**:
  - `LIVE_B24_U1_FRAMES_CALIB_PASS fk_err_mm=0.000E+000 f058_ms=33.38`
  - `KUKA_16X10_U3_3PROC_E2E_PASS fk_err_mm=0.000E+000 world_dz=24.78 base_rot90_dy=24.78 tool_cos=1.00000 f058_ms=113.86`
  - `B24_3PROC_E2E_PASS f058_kill_ms=38.02`
  - `POST_MERGE_LEAKED_PROCS = 0`
- `pwsh scripts/verify_kuka_isolation_gate.ps1`: **4/4 PASS** (Gate 1: `1029/1029 PASS`, Gate 2: PASS, Gate 3: `KUKA_ISOLATED_PASS; 4-core v0.1.3, 0-Avalonia per ADR-012`, Gate 4: `46/46 PASS`).
- `pwsh repo-hmi-studio/scripts/verify_studio_isolation_gate.ps1`: **4/4 PASS** (`CROSS_REPO_3UI=ALL_3_UI_ISOLATED_PASS`).
- Independent Dual Review (Round 3):
  - `brand-spec-reviewer`: **VERDICT: READY** (0 BLOCKER, 0 MAJOR, 1 non-blocking MINOR: Tool preview label `FLANGE_IN_WORLD` displays live TCP pose while daemon solver uses true flange FK from `q_rad`).
  - `brand-code-reviewer`: **VERDICT: READY** (0 BLOCKER, 0 MAJOR, 0 MINOR).
- Sibling code repos: 8/8 untouched (`dirty=0`).
- Governance constraints preserved: `PENDING_LINUX_HW`, `hardware_validated=false`, `live_arc_execution_authorized=false`.

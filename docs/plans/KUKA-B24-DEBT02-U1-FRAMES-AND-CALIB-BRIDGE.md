# Plan — Unit 2 R2: `KUKA-B24-DEBT02-U1-FRAMES-AND-CALIB-BRIDGE`

- **Task ID:** `KUKA-B24-DEBT02-U1-FRAMES-AND-CALIB-BRIDGE`
- **Risk Tier:** `R2` (pure `repo-hmi-kuka` bridge/contracts + regression & live 3-process E2E; `0` edits to 8 sibling repos / 9 sealed files / `ADR-001..012`, `0` Avalonia per `ADR-012`, `0` NetMQ, `0` file deletion, `PENDING_LINUX_HW` preserved).
- **Target Branch / Worktree:** `feat/kuka-b24-debt02-u1-frames-calib` at `debug_output/KUKA-16X10-3D/kuka-b24-u1-wt` (from `repo-hmi-kuka main @ 0fc4ece6`).
- **Authorized Local Commit & Merge:** Local commit on feature branch + `--no-ff` merge into root `repo-hmi-kuka main` after all R2 gates + Dual Review (`2/2 READY`) PASS.

## 1. Goal
Extract `KukaFramesAndCalibBridge.cs` from `HmiSimOpTranslator` to wire real `robotcontroller_daemon` Tool/Base catalog & calibration IPC 1-to-1 into SmartHMI (`UI05-*` / `FrameWorkspaceViewModel` / `CalibrationExtensionsViewModel` / `HmiActiveFrames`), with deterministic 64-hex CAS revisions, zero extra steady-state 20 Hz `SYNC` RPC bloat (preserving F058 `<= 250 ms`), and strict fail-closed handling for every sub-op unsupported by daemon IPC.

## 2. Files Allowed (Scope Fence)
- **Product `src/` (target `< 800 L` total diff):**
  1. `src/RobotHmi.Kuka.App/Hmi/Bridge/KukaFramesAndCalibBridge.cs` *(new module)*
  2. `src/RobotHmi.Kuka.App/Hmi/Bridge/HmiSimOpTranslator.cs` *(minimal delegation hooks)*
- **Tests & Gate:**
  3. `tests/RobotHmi.Kuka.Tests/Hmi/Bridge/KukaFramesAndCalibBridgeU1Tests.cs` *(new unit + ViewModel + Live 3-Process E2E tests)*
  4. `scripts/verify_kuka_isolation_gate.ps1` *(add `KukaFramesAndCalibBridgeU1Tests` to Gate 4 filter)*
- **Scope OUT:** All 8 sibling repos, all 9 sealed files, `ADR-001..012`, `HmiSessionContext.cs`, `HmiSimRuntimeClient.cs`, `GenericDaemonIpcAdapter.cs`, `Hmi/Workspace/*`, `Hmi/Station/*` (deferred to Unit 3).

## 3. Exact Design & Contracts
1. **Cached Catalog Hydration (0 extra RPCs at 20 Hz steady-state `SYNC`):**
   - `KukaFramesAndCalibBridge` caches daemon `GET_TOOL_LIST` and `GET_CALIBRATION_STATE` snapshots; refreshes lazily on first `SYNC` after connect/reset, when observed `jp.TcpId` changes, on `MODEL`, and immediately on every write/calibration op (`FRAME_SAVE`, `FRAME_USE`, `FRAMES`, `CAL_BEGIN`, `CAL_CAPTURE`, `CAL_RETAKE`, `CAL_SOLVE`, `CAL_SAVE`, `CAL_CANCEL`, `CAL_READ`).
   - Emits `SYNC.tools[]` (`id`, `name`, `revision` 64-hex, `provenance`, `data.tcp.{x,y,z,rx,ry,rz}` mm/deg, `xyz_known`, `abc_known`, optional `calibration_report`), `SYNC.bases[]` (always includes `"world"` identity base + daemon calibrated frames with 64-hex revisions and `frame.{x,y,z,rx,ry,rz}`), `active_tool_id/name/revision/stale`, `active_base_id/name/revision/stale`, `calibration` (active session state + deterministic `current_sample`), and `calibration_policy` (daemon thresholds + KSS defaults, initialized=true with deterministic 64-hex revision).
   - Degree/radian round-trip rounding (`Math.Round(..., 9)`) guarantees exact `FramePose.Values.SequenceEqual` readback on `FRAME_SAVE` and `CAL_SAVE` (`pose = [X, Y, Z, A, B, C]` where `A=rz, B=ry, C=rx`).
2. **CAS Revisions & Stale Tracking:**
   - Deterministic 64-hex SHA-256 revision per row (`ComputeFrameRevisionHex`).
   - `ActiveToolRevision` / `ActiveBaseRevision` are pinned at connect/first-SYNC and updated ONLY on `FRAME_USE` (or external daemon active tool switch) — NEVER on `FRAME_SAVE` or `CAL_SAVE`, and neither `FRAME_SAVE` nor `CAL_SAVE` bumps `context_revision`.
   - When catalog row revision diverges from pinned active revision, `active_tool_stale` / `active_base_stale` becomes `true` until `FRAME_USE`.
3. **Frame Mutations (`FRAME_SAVE`, `FRAME_USE`/`FRAMES`):**
   - `FRAME_SAVE`: `kind="tool"` validates finite 6-element pose `[X,Y,Z,A,B,C]`, non-empty name, non-readonly (`!= "tool_default"`), CAS `expected_revision`, calls `UPSERT_TOOL`, refreshes cache, returns `{ success: true, accepted: true, kind: "tool", id, name, revision }`. `kind="base"` fails closed `BASE_NUMERIC_SAVE_UNSUPPORTED_BY_DAEMON` (`accepted: false`).
   - `FRAME_USE` / `FRAMES`: enforces optional CAS `expected_revision`, blocks tool with `abc_known == false` (`TOOL_ABC_UNKNOWN`), calls `SELECT_ACTIVE_TOOL` for tool, resolves fresh `T_world_base` from `GET_CALIBRATION_STATE` for non-identity base (`ACTIVE_BASE_TRANSFORM_UNAVAILABLE` fail-closed), pins active 64-hex revision, bumps `context_revision`, returns `{ active_tool_id, active_base_id, revision, active_tool_revision, active_base_revision }`.
4. **Calibration State Machine (`CAL_BEGIN`/`CAPTURE`/`RETAKE`/`SOLVE`/`SAVE`/`CANCEL`):**
   - Supported daemon methods:
     - `XYZ_4PT` (default for `kind="tool"`, alias `XYZ_4POINT`) -> `START_TCP_CALIBRATION` / `RECORD_CALIBRATION_POINT` / `FINISH_CALIBRATION` (`quality: "GOOD_SIM"` / `"BAD_SIM"`; post-`CAL_SAVE` `abc_known = false`).
     - `ABC_2POINT` (alias `ABC_2PT`) -> 3 captured joint configs -> `CALIBRATE_TCP_ORIENTATION_ABC` (`quality: "GOOD_POLICY"` / `"BAD_POLICY"`; post-`CAL_SAVE` `abc_known = true`).
     - `BASE_3PT` (default for `kind="base"`, alias `BASE_3POINT`) -> `START_BASE_CALIBRATION` / `RECORD_BASE_POINT` / `FINISH_BASE_CALIBRATION` (`quality: "GOOD_SIM"` / `"BAD_SIM"`).
     - `BASE_INDIRECT` (alias `BASE_INDIRECT_4PT`) -> 4+ CAD + TCP/joint pairs -> `CALIBRATE_BASE_INDIRECT_4PT` (`quality: "GOOD_POLICY"` / `"BAD_POLICY"`).
   - `CAL_RETAKE` truncates captured points to `0..index-1`, clears solved result, and replays `START_*` + `RECORD_*` prefix to daemon for stateful `XYZ_4PT`/`BASE_3PT`.
   - Holds `PreSessionRevision` on target catalog row while `SolvedPendingSave` so `FrameWorkspaceViewModel` draft stays valid until explicit `CAL_SAVE`; on `CAL_SAVE` persists final name/pose for Tool via `UPSERT_TOOL`, commits catalog revision without bumping `context_revision`; on `CAL_CANCEL` after Tool solve restores pre-session Tool via `UPSERT_TOOL`.
   - Unsupported ops/methods fail closed transparently: `CAL_POLICY_SAVE`, `CAL_SIM_SAMPLE`, `ABC_WORLD_5D`, `ABC_WORLD_6D`, `XYZ_REFERENCE`.

## 4. Verification & Done Criteria
1. Product `src/` diff `< 800 L`, `git diff --check` clean, `0` Avalonia / `0` NetMQ / `0` file deletions.
2. `dotnet build RobotHmi.Kuka.sln -c Release -p:TreatWarningsAsErrors=true` -> `0 Warning(s), 0 Error(s)`.
3. `dotnet test RobotHmi.Kuka.sln -c Release --filter "Category!=Live3ProcessE2E"` -> `100% PASS`.
4. Live 3-Process E2E (`Category=Live3ProcessE2E`) against real `robotcontroller_daemon.exe` + `robotperception_daemon.exe` -> `5/5 PASS`, `0.000 mm` FK parity, `F058 <= 250 ms`, `0` leaked processes.
5. `pwsh scripts/verify_kuka_isolation_gate.ps1` -> `4/4 PASS`.
6. Independent read-only Dual Review (`brand-spec-reviewer` + `brand-code-reviewer`) -> `2/2 VERDICT: READY` (`0 BLOCKER, 0 MAJOR`).
7. Local commit + `--no-ff` merge to root `repo-hmi-kuka main` + post-merge verification (`TREE_EQUAL = True`, KUKA + Studio isolation gates) + checkpoint.

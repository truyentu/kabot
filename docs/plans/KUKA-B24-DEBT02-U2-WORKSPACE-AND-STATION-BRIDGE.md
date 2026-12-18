# Unit 3 Plan — `KUKA-B24-DEBT02-U2-WORKSPACE-AND-STATION-BRIDGE`

- **Risk tier:** `R2` (pure `repo-hmi-kuka`, 0 edits to 8 sibling code repos / 9 sealed files / `ADR-001..012`, 0 Avalonia, 0 NetMQ, 0 file deletions)
- **Target repo / branch / worktree:** `repo-hmi-kuka` / `feat/kuka-b24-debt02-u2-ws-station` at `debug_output/KUKA-16X10-3D/kuka-b24-u2-wt` (branched from merged Unit 2 `repo-hmi-kuka main`)
- **Product `src/` diff ceiling:** `< 800 L` (target `~550–680 L` total across `KukaWorkspaceAndStationBridge.cs` + minimal wiring in `HmiSimOpTranslator.cs` / `HmiSimOpTranslator.Extended.cs`)

## 1. Goal & Scope Fence
1. Extract `src/RobotHmi.Kuka.App/Hmi/Bridge/KukaWorkspaceAndStationBridge.cs` with `_stateSync` as a **100% strict leaf lock** (ZERO calls to `_owner.Ok`, `_owner.Error`, `_adapter.*`, or `SendRaw` inside `lock (_stateSync)` to prevent AB-BA inversion with `ForceDisconnectFast()`), plus `_stateEpoch` guards across every RPC.
2. **Workspace Zones (`SYNC.workspace` + `WORKSPACE_SAVE_GEOMETRY`):**
   - Lazily read `GET_WORKSPACE_ZONES` on first `SYNC` after connect/model-change/reset (0 extra RPCs during steady-state 20 Hz `SYNC`; refresh on `WORKSPACE_SAVE_GEOMETRY`, `ZONE_READ`, `MODEL`, `ResetSessionState`).
   - MockServer fallback (`UNSUPPORTED_COMMAND` on `GET_WORKSPACE_ZONES` readback ONLY) emits a valid empty `SYNC.workspace` so existing headless MockServer tests remain green; `WORKSPACE_SAVE_GEOMETRY` ALWAYS calls `CONFIGURE_WORKSPACE_ZONES` and fails closed on any error.
   - `SYNC.workspace` strictly satisfies `WorkspaceValidation.TryParse`: `schema=1`, `adapter="CONFIG_SIM"`, `quality="VALID"` (`error=""`) or `"UNKNOWN"` (non-empty `error` if daemon `corrupt=true`), `runtime_monitoring=false`, `safety_rated=false`, 4 valid 64-hex revisions with 3 distinct `geometry_revision`/`signals_revision`/`reteach_revision`, `reteach_external_supported == axes.Any(a => a.Slot >= 6)`, axes A1..A6 + confirmed E1/E2 (slots 6..7) from `GET_EXTERNAL_AXES` (or `jp.ActiveJoints`/`jp.JointKindMask11`).
   - `WORKSPACE_SAVE_GEOMETRY`:
     - Preconditions: connected, `!MotionLocked`, `ManualT1`, `Configured && IsHomed`, `IDLE`, `!JobActive`, `IsArcOff`, `!IsJogOrBstepActive`.
     - CAS validation: `catalog_revision` and `expected_revision` must match current cached workspace snapshot; mismatch returns `{ success: false, accepted: false, error: "Workspace session/context/catalog/domain revision changed; ...", hmi_meta }`.
     - Mode translation: `OFF <-> DISABLED`, `INSIDE_STOP <-> INSIDE_STOP`, `OUTSIDE_STOP <-> OUTSIDE_STOP` (readback maps `INSIDE_PERMITTED -> OUTSIDE_STOP`); signal-only modes `INSIDE` / `OUTSIDE` fail closed (`success: false, accepted: false, error: "UNSUPPORTED_WORKSPACE_MODE_SIGNAL_ONLY"`).
     - Unit translation: Cartesian `pose[X,Y,Z,A,B,C]` (mm/deg, `A=rz, B=ry, C=rx`) <-> `origin_xyz_mm[3]` & `origin_rpy_rad[C,B,A]`; Axis-specific `axes[]` (`excluded` clears bit in `axis_mask`; included sets `1 << slot`, converts deg->rad for rotary / mm->m for linear into 11-element `min_rad[11]`/`max_rad[11]`). Preserves region display names per `(variant, id)` map so `WorkspaceTransactions.Equal` matches round-trip JSON cleanly.
     - Sends `CONFIGURE_WORKSPACE_ZONES` to real daemon 1 kHz `WorkspaceZoneMonitor`, refreshes via `GET_WORKSPACE_ZONES`, and returns `WorkspaceTransactions.ValidAck`-compliant `{ success: true, accepted: true, adapter: "CONFIG_SIM", domain: "geometry", revision, workspace, hmi_meta }`.
   - `WORKSPACE_SAVE_SIGNALS` and `RETEACH_POLICY_SAVE` fail closed transparently: `{ success: false, accepted: false, error: "UNSUPPORTED_DAEMON_IPC:<OP>", hmi_meta }`.
3. **Station & Positioner / External Axes (`SYNC.station` + live IPC ops):**
   - Lazily read `GET_EXTERNAL_AXES` (0 extra steady-state RPCs on 20 Hz `SYNC`; refresh on connect/model-change/reset and after any `EXT_ROOT_4PIN` / `POSITIONER_*` write).
   - `SYNC.station` strictly satisfies `StationWorkspaceViewModel.Refresh()`: `error`, `catalog_revision` (64-hex), `saved_revision` (64-hex), `applied_revision` (64-hex), `last_selected_binding: null`, `units[]` (empty on 6-DOF; emits `positioner_d500` with E1/E2 slots 6..7 and daemon min/max limits in deg/mm when 2 external axes are configured), `saved`, `applied`, plus truthful daemon `external_axes` telemetry (`configured`, `ext_axis_count`, `calib_phase`, `calib_state`, `calib_corrupt`, `points_recorded`, `points_required`, `base_calibrated`, `workpiece_calibrated`, `verified`, `max_verify_deviation_mm`, `calib_revision`, `rtcp_job_state`, `rtcp_job_id`, `axes[]`).
   - Live ops wired 1:1 to daemon:
     - `EXT_ROOT_4PIN` -> `CALIBRATE_EXTERNAL_ROOT_4PIN` (accepts `joint8_samples_rad` or `tcp_samples_base_mm` + `ext_samples_rad`, optional `max_rms_mm`, `max_error_mm`, `min_pairwise_distance_mm`; T1 + Homed + IDLE + `!MotionLocked` + `!JobActive` + `IsArcOff`).
     - `POSITIONER_CALIB_START` -> `START_POSITIONER_CALIB` (`phase ∈ {POSITIONER_BASE, WORKPIECE_FRAME, VERIFICATION}`, optional `verify_tolerance_mm ∈ (0,50]`, `verify_points ∈ [2,32]`).
     - `POSITIONER_CALIB_RECORD` -> `RECORD_POSITIONER_POINT` (optional `tcp_base_mm[3]`, `e1_rad`/`e1_deg`, `e2_rad`/`e2_deg`).
     - `POSITIONER_CALIB_FINISH` -> `FINISH_POSITIONER_CALIB`.
     - `POSITIONER_ANGLE_SET` -> `SET_POSITIONER_ANGLE` (`e1_rad`/`e1_deg`, `e2_rad`/`e2_deg`, `speed_scale ∈ (0, 0.25]`; **strict motion gate**: fresh poll, connected, `!MotionLocked`, `ManualT1`, `WindowHasFocus`, `VirtualEnable`, `Configured && IsHomed`, `IDLE`, `!JobActive`, `IsArcOff`, `!IsJogOrBstepActive`).
   - Unsupported Station/External-Calib sub-ops (`STATION_SAVE`, `STATION_APPLY`, `STATION_ROOT_SAVE`, `STATION_OFFSET_SAVE`, `EXT_CAL_BEGIN`, `EXT_CAL_CAPTURE`, `EXT_CAL_RETAKE`, `EXT_CAL_SOLVE`, `EXT_CAL_SAVE`, `EXT_CAL_CANCEL`, `EXT_CAL_NUMERIC_SAVE`, `EXT_CAL_PIN_SAVE`, `EXT_CAL_SIM_SAMPLE`) MUST fail closed transparently (`success: false, accepted: false, error: "UNSUPPORTED_DAEMON_IPC:<OP>", hmi_meta`) — ZERO fake local persistence.

## 2. Files Allowed
1. `src/RobotHmi.Kuka.App/Hmi/Bridge/KukaWorkspaceAndStationBridge.cs` (new)
2. `src/RobotHmi.Kuka.App/Hmi/Bridge/HmiSimOpTranslator.cs` (modify: replace `BuildDefaultWorkspaceSnapshot()` with `_wsStationBridge`, wire ops & `ResetSessionState`/`MODEL`)
3. `src/RobotHmi.Kuka.App/Hmi/Bridge/HmiSimOpTranslator.Extended.cs` (optional tiny hook on `ZONE_READ` cache refresh if helpful)
4. `tests/RobotHmi.Kuka.Tests/Hmi/Bridge/KukaWorkspaceAndStationBridgeU2Tests.cs` (new: headless unit + ViewModel integration + adversarial/deadlock + Live 3-Process E2E for 1 kHz `WorkspaceZoneMonitor` blocking + 8-DOF positioner calibration & angle move)
5. `scripts/verify_kuka_isolation_gate.ps1` (add `KukaWorkspaceAndStationBridgeU2Tests` to Gate 4 filter)

## 3. Done Criteria
- Product `src/` diff `< 800 L`, `git diff --check` clean, `0` Avalonia, `0` NetMQ, `0` deletions.
- Release build `/WarnAsError`: `0W/0E`.
- `100%` headless xUnit PASS + `6/6` Live 3-Process E2E PASS (`0.000 mm` FK parity, `F058 <= 250 ms`, `LEAKED_PROCS = 0`).
- `verify_kuka_isolation_gate.ps1` `4/4 PASS` + `verify_studio_isolation_gate.ps1` (`CROSS_REPO_3UI=ALL_3_UI_ISOLATED_PASS`).
- Independent Dual Review (`brand-spec-reviewer` & `brand-code-reviewer`): `2/2 VERDICT: READY` (0 BLOCKER, 0 MAJOR).
- Local commit on `feat/kuka-b24-debt02-u2-ws-station` + `--no-ff` merge into root `repo-hmi-kuka main` + post-merge verification.

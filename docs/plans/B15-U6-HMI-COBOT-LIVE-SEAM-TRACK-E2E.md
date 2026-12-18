# Plan: B15-U6-HMI-COBOT-LIVE-SEAM-TRACK-E2E

- **Batch:** `B15-WAVE4-GENERIC-IK-LIVE-SEAM-TRACKING-V4`
- **Last updated:** `2026-11-26`
- **Risk Tier:** `R3` (WPF SmartPAD Live Seam-Tracking & Solver Supervision `F058`/`F059`, Offset-Wrist Cobot Commissioning, 3-Process Thermal-Drift E2E & `< 1 ms` Flywheel CLI)
- **Target Repo / Branch:** `repo-hmi` / `b15/hmi-cobot-seam-track-e2e` -> merge `--no-ff` into consolidated `main`
- **Status:** `DONE`

## 1. Goal & Safety / HMI Contract
Completes Wave 4 end-to-end across `repo-hmi`, `repo-controller-app`, and `repo-perception-ai` while closing the catalog/commissioning & E2E validation of **`SURVEY-DEBT-02`**:
1. **Fail-Closed HMI Seam-Tracking & IK Solver Supervision (`F058`, `F059`):**
   - Adds `SeamTrackingStateDto` + strict `TryReadSeamTrackingState` in `IpcContractsDto.cs` (`0` NuGet, `0` P/Invoke, `0` `unsafe`).
   - Adds `SeamTrackingSupervisionModel.cs` (`< 95` lines) formatting anti-false-safe `F058` badges/readouts: `"SEAM TRACK: UNKNOWN"` on stale/disconnect/poll-fail, `"SEAM TRACK: PERCEPTION OFFLINE (DECAY 0)"` on `F068`, `"SEAM TRACK: LOST (DECAY)"`, `"SEAM TRACK: TRACKING [CLAMP 20%]"` / `"SEAM TRACK: TRACKING"`, `"SEAM TRACK: ARMED"`, `"SEAM TRACK: OFF"` / `"NOT ALLOWED"`, plus active IK solver badge (`"IK: ANALYTICAL"` vs `"IK: NUMERICAL [OFFSET]"`).
   - Extends `PendantViewModel.cs` (`GET_SEAM_TRACKING_STATE` polling, `ConfigureSeamTracking`, `ResetSeamTracking`, fail-closed clearing on disconnect/stale/model-switch/E-stop/stop) and `MainWindow.xaml` / `MainWindow.xaml.cs` with compact Live Seam Tracking & Solver controls.
2. **Commissioned Cobot Catalog & Live 3-Process + Python Flywheel CLI E2E:**
   - Adds `ur10e_cobot_weld` (`wrist_type: offset`, `ik_solver: auto` -> `NUMERICAL`, `allow_seam_offset: true`) to catalog/E2E commissioning alongside `ma2010` (`ANALYTICAL`) and `ma2010_d500_8axis` (`8-axis RTCP`).
   - Verifies in `CrossProcessDaemonE2eTests.cs` (`RobotHmi` ↔ `robotcontroller_daemon.exe` ↔ `robotperception_daemon.exe` + `python -m flywheel.cli build-dataset --max-sync-skew-ns 1000000`):
     1. Runtime switching `ma2010` → `ur10e_cobot_weld` → `ma2010_d500_8axis` + Homing + Deadman Jog + Continuous Weld on `ur10e_cobot_weld`.
     2. Live Laser Seam Tracking during `AUTO` weld on `ur10e_cobot_weld` with thermal drift (`+2.2 mm` lateral, `-1.4 mm` height): TCP follows drifted seam under `<= 20%` `ADR-004` authority cap, `0` Shield violations, `D9` logs `laser_kalman_tracker_v1`.
     3. Mid-weld `robotperception_daemon` hot-kill (`F068`): transitions to `PERCEPTION_OFFLINE`, smoothly decays offset to `0.0`, completes weld without Shield fault, surfaces `F058` warning on HMI, and passes `< 1 ms` Flywheel CLI (`max_skew_ns <= 1000000`, `95%` D1 shedding with `d10_protected == true`, `LEAKED_PROCESSES == 0`).

## 2. Scope Fence
- **Files Allowed (7 files in `repo-hmi` + 1 catalog YAML `repo-controller-app/config/robots/ur10e_cobot_weld.yaml` if needed in U5/U6 — keep `repo-hmi` strictly 7 files):**
  1. `src/RobotHmi.Protocol/SeamTrackingSupervisionModel.cs` (new, `< 95` lines)
  2. `src/RobotHmi.Protocol/IpcContractsDto.cs`
  3. `src/RobotHmi.Protocol/PendantViewModel.cs`
  4. `src/RobotHmi.App/MainWindow.xaml`
  5. `src/RobotHmi.App/MainWindow.xaml.cs`
  6. `tests/RobotHmi.Tests/PendantSafetyVmTests.cs`
  7. `tests/RobotHmi.Tests/CrossProcessDaemonE2eTests.cs`
- **Scope OUT:** `0` `.csproj`/`.sln` edits, `0` NuGet/PInvoke/`unsafe`, `0` file deletions.

## 3. Verification & Done Criteria (`R3`)
1. `dotnet build RobotHmi.sln -c Release -warnaserror` (`0` warnings, `0` errors), `[STA_WPF_SMOKE_PASS]`, `0` `F059` violations.
2. All HMI unit/property/fuzz/timing + live 3-process + `< 1 ms` Flywheel CLI E2E tests PASS (`LEAKED_PROCESSES == 0`).
3. Dual review (`0 BLOCKER / 0 MAJOR`) -> commit on `b15/hmi-cobot-seam-track-e2e` -> merge `--no-ff` into consolidated `repo-hmi` (`main`) -> consolidated root E2E + `./scripts/gate_local.sh --strict` PASS.

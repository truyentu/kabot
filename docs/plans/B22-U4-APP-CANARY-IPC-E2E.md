# Plan: B22-U4-APP-CANARY-IPC-E2E

- **Trạng thái:** `DONE_ON_CONSOLIDATED_MAIN_DUAL_REVIEW_READY_PENDING_R3_SIGNOFF` (`repo-perception-ai` `18544f2d`, `repo-controller-app` `1ca1671e` [gồm `fix4` `f7c8ba73` + `fix5` `349b498f`], `repo-hmi` `0ea5600b`; Round-3 dual read-only review `5212e773` & `007db1e3` **`VERDICT: READY`**, `0 BLOCKER / 0 MAJOR`; chỉ còn chờ Human Safety Review `R3` sign-off)
- **Last updated:** `2026-12-03`
- **Batch:** `B22-VISION-VLA-TWO-TIER-AUTONOMY-V4`
- **Risk Tier:** `R2` (Canary + ApprovedSkillTemplate + Bounded Autonomy IPC Modules, HMI Protocol v1.1 Client & Consolidated 3-Process E2E)
- **Target Repos / Branches:**
  - `repo-controller-app` / `b22/app-canary-ipc-e2e` (from `b22/app-8gate-autonomy`) -> `--no-ff` merge to `main`
  - `repo-hmi` / `b22/hmi-canary-autonomy-e2e` (from `main` @ `c80c5f677da87c889f837e58e3478f5c31a604d9`) -> `--no-ff` merge to `main`
  - Plus `--no-ff` merge `b22/per-shadow-canary` -> `repo-perception-ai` `main`

## 1. Design & Scope IN (`04_VISION_VLA_TWO_TIER_AUTONOMY.md`, `05_KUKA_BRIDGE_1TO1_MAPPING.md` §4.10)
1. **`repo-controller-app` (`PROD_DIFF <= 800`, headers `< 100`, `.cpp <= 500`):**
   - Extend `FlywheelIpcCoordinator` with `REGISTER_CANARY_MODEL` & `SET_CANARY_SHADOW_MODE` (retaining `PROMOTE_CANARY_MODEL`, `ROLLBACK_MODEL`, `GET_MODEL_REGISTRY`, D7 audit, and scan invalidation).
   - Add flat `IIpcCommandModule` `AutonomyTemplateIpcModule` registered in `CellSharedContext`: `REGISTER_SKILL_TEMPLATE`, `VERIFY_SKILL_TEMPLATE_ENVELOPE`, `FREEZE_SKILL_TEMPLATE`, `GET_SKILL_TEMPLATE_STATE`, `RUN_APPROVED_SKILL_AUTONOMOUS`, `ACK_AUTONOMY_BEAD_REJECT`.
   - Add `tests/test_b22_canary_autonomy_ipc.cpp`.
2. **`repo-hmi` (`PROD_DIFF <= 800`, `0` external NuGet, 100% `ipc/1.0` & `ipc/1.1` & B23 SDK v0.1.0 backward compatibility, `F058`, `F059 = 0`):**
   - Add additive DTOs, fail-closed `IpcCodec` parsers, and `ZmtpIpcV11Client` methods in `RobotHmi.Protocol` (`BoundedAutonomyContractsAndClient.cs`).
   - Add SDK tests (`RobotHmi.SdkTests/AutonomyAndCanarySdkTests.cs`) and live 3-process B22 E2E stage (`RobotHmi.Tests/B22AutonomyE2eTests.cs`, hooked in `RobotHmi.Tests/Program.cs`).
3. **Consolidated Regression Matrix on `main`:**
   - `repo-perception-ai` CTest 100% PASS + `pytest` 100% PASS
   - `repo-controller-app` CTest 100% PASS
   - `dotnet build repo-hmi/RobotHmi.sln -c Release` (`0W/0E`)
   - `RobotHmi.SdkTests.exe` (offline + live `ipc/1.1` + live 6+1 fixture FK `< 1e-3 mm`)
   - `pack_hmi_sdk.ps1 -Version 0.1.0 -RunIsolationGate` (Gates 1–4 + odd-offset UTF-16LE probe)
   - Full 3-process `RobotHmi.Tests.exe` + Flywheel CLI (consecutive multi-part AUTO autonomy + shadow canary D9 + envelope/rework rejects + `F059=0` + `[STA_WPF_SMOKE_PASS]` + `[B20_NDOF_E2E_PASS]` + `max_skew_ns < 1 ms` + `d10_protected=true` + `LEAKED_PROCESSES=0`)
   - `./scripts/gate_local.sh --strict` (9/9 checksums, 2/2 + 35/35 + 4/4 CTest PASS).

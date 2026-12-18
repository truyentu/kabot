# Plan: `AV3D-SDK-U3B-KUKA-SDK-013-AND-3UI-CONSOLIDATION` (`R2`)

- **Task ID:** `AV3D-SDK-U3B-KUKA-SDK-013-AND-3UI-CONSOLIDATION`
- **Risk Tier:** `R2`
- **Date:** `2026-12-11`
- **Approved Decisions:** `D1=A` (Phase 1 local feature commit on `debug_output/AV3D-SDK/kuka-u3b-wt` -> Phase 2 synchronized `--no-ff` merges of `Studio ba6a8bdf` + `Cobot 6ef63d20` + `KUKA <U3B_SHA>` into root `main`), `D2=A` (`KukaSdk012UpgradeTests.cs:166` 1-line `2 -> 3` only + clean new `KukaSdk013UpgradeTests.cs`), `D3=A` (authorized deletion of ONLY 4 `*.0.1.2.nupkg` on `kuka-u3b-wt`, keep `%TEMP%\*_iso_gate_*` & worktrees untouched), `D4=A` (run all 3 Root Cobot Live E2E sequentially after `dotnet build-server shutdown`; if `CI-U10` hits pre-existing `CTRL-BSTEP-DEBT-01`, retry up to 2 clean attempts and document transparently without weakening assertions or touching `repo-controller-app`)
- **Worktrees / Targets:**
  - Phase 1: `debug_output/AV3D-SDK/kuka-u3b-wt` (`feat/av3d-sdk-u3b-kuka-sdk-013`, parent `8aa62a08`)
  - Phase 2: root `main` of `repo-hmi-studio` (`a3fee49c`), `repo-hmi-cobot` (`6215c41a`), `repo-hmi-kuka` (`8aa62a08`)

## 1. Files Allowed
1. `repo-hmi-kuka` (Phase 1 on `kuka-u3b-wt`; `0` edits to `src/**/*.cs`):
   - `local-sdk-feed/`: remove 4 `*.0.1.2.nupkg`, add 4 core `.0.1.3.nupkg` from `debug_output/AV3D-SDK/nupkg_013_main/` (`0` `RobotHmi.Scene3D.Avalonia`), update `SDK_FEED_SHA256.txt` (4 UPPERCASE lines, `398 B`, no-BOM, CRLF).
   - `src/RobotHmi.Kuka.App/RobotHmi.Kuka.App.csproj`, `tests/RobotHmi.Kuka.Tests/RobotHmi.Kuka.Tests.csproj` (pin `0.1.3`, preserve `AvalonEdit 6.3.1.120`, preserve no-BOM LF).
   - `scripts/verify_kuka_isolation_gate.ps1` (preserve `UTF-8 no-BOM + LF`, enforce `0` Avalonia per `ADR-012`, `"/XF", ".git"`, 3 core DLL presence, strict manifest 1-1 check, update Gate 3 label & Gate 4 filter).
   - `tests/RobotHmi.Kuka.Tests/Hmi/Bridge/KukaCleanCutContractTests.cs` (`0.1.3` + `0` Avalonia on `refs`, `appCsproj`, `testsCsproj`, `src/`).
   - `tests/RobotHmi.Kuka.Tests/Hmi/Bridge/KukaSdk012UpgradeTests.cs` (line 166 `2 -> 3` only).
   - `tests/RobotHmi.Kuka.Tests/Hmi/Bridge/KukaSdk013UpgradeTests.cs` (new: 4 core `0.1.3.0`, `0` Avalonia across assemblies/output/feed/csproj, clean STA `robot:base` + F058 `RenderedNodeCount == 0`, separate E1 `PositionerFaceplate` `RigidTransform3d.ApproxEquals(..., 1e-9, 1e-9)` + `ClearAttachedWorkpiece`).
2. `repo-hmi-studio` & `repo-hmi-cobot` (Phase 2): `--no-ff` merge only (`ba6a8bdf` & `6ef63d20`), `0` additional edits.
3. Root docs: plan, checkpoint, `CURRENT_STATE.md`, `DEBT.md`.

## 2. Verification Gates (`R2`)
- **Phase 1 (`kuka-u3b-wt`):** Release build (`TreatWarningsAsErrors=true`) `0W/0E`, full headless + Live 3-Process E2E (`1/1`, `LEAKED_PROCESSES=0`), `verify_kuka_isolation_gate.ps1` `4/4 PASS` (`BOM=False, CRLF=0`), dry-run `verify_studio_isolation_gate.ps1` across 3 worktrees -> `CROSS_REPO_3UI=ALL_3_UI_ISOLATED_PASS`, Dual Independent Read-Only Review (`brand-spec-reviewer` + `brand-code-reviewer`) `2/2 VERDICT: READY` -> local feature commit.
- **Phase 2 (Root `main` 3 UIs):** `3/3` `--no-ff` merges clean (`TREE_EQUAL=True`, `0` conflicts), `7/7` Root Release builds `0W/0E`, full headless + Live 3-Process E2E (`ROBOTHMI_PACKAGES_DIR` + `ROBOTHMI_REAL_ROBOTS_DIR`, `LEAKED_PROCESSES=0`), `3/3` Root Outsource Isolation Gates (`CROSS_REPO_3UI=ALL_3_UI_ISOLATED_PASS; 4-core 3/3 + Scene3D.Avalonia 2/2 + KUKA 0-Avalonia`), Root Cobot `audit_modularity.py` (`--focus-paths` 13 files, `scanned=13, fail=0, warn=0, gt240=0`) & `BASELINE.json` SHA-256 unchanged, `./scripts/gate_local.sh --strict` `LOCAL_GATE: PASS` (`9/9`), `9/9` root code repos `dirty=0`, `WORKSPACE_LEAKED_PROCS=0`, `0` push remote.

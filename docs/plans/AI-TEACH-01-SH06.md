# Plan — `AI-TEACH-01-SH06` (Mandatory Verified World Propagation & Hardened Perception Sync)

- **Task ID:** `AI-TEACH-01-SH06`
- **Risk Tier:** `R3` (Safety-critical Mandatory World Hardening, thuộc **Blocker B3 — Unified Mandatory World**)
- **Base:** `repo-controller-app main @ d742454` (`9/9` root code repos clean; `CS01–CS03`, `SH01–SH05`, `CF01–CF04`, `SH06B` consolidated)
- **Feature Branch / Worktree / Build:**
  - Branch: `r3/ai-teach-01-sh06-scene-propagation`
  - Worktree: `debug_output/AI-TEACH-01/sh06-controller-wt`
  - Build tree: `debug_output/AI-TEACH-01/sh06-build`
- **Authoritative Spec References:**
  - `up_grade_LLM/03_tech_spec_AI_TEACH_01_part1.md` (§1.c.4–1.c.6: mandatory world propagation, owned lifetime, no fabricated empty world / `++job_seq` / `ts_ns` restamp, 4-field teaching-aware `WORLD_SNAPSHOT_ACK`, clock-domain separation)
  - `up_grade_LLM/04_tech_spec_AI_TEACH_01_part2.md` (§4.7.2 `SH06` line 2458)

## Scope Fence (Exact 5 Files in `repo-controller-app`)
1. `[MODIFY] include/robotcontroller/exec/HybridBurstOrchestrator.hpp` (`< 100 L`, `0 friend class`, `0 <windows.h>`, `0 <nlohmann/json.hpp>`)
2. `[MODIFY] src/exec/HybridBurstOrchestrator.cpp`
3. `[MODIFY] src/exec/BoundedAutonomyGateEngine.cpp`
4. `[MODIFY] src/ipc/AutonomyTemplateIpcModule.cpp`
5. `[NEW] tests/test_teaching_scene_propagation.cpp` (4 groups `R3`: Unit, Property, Fuzz >= 10k, Timing p50 < 10 µs / p99 < 50 µs fast-reject)

Zero edits to `BoundedAutonomyGateEngine.hpp`, `CMakeLists.txt`, `BurstPreflightPipeline.*`, `ApprovedSkillTemplateRegistry.*`, `CellSharedContext.*`, `ScanToWeldCoordinator.*`, `SH01–SH05`, 8 sibling repos, or 9 sealed files. Product diff across 4 product files `<= 320 L` (`<< 800 L`), 100% CRLF, `0` deleted/weakened assertions.

## Design Summary
1. **`HybridBurstOrchestrator.{hpp,cpp}`:**
   - Add `SetVerifiedWorldPolicy(SceneRequirement req, planning::TeachingWorldHandle world, const planning::TeachingWorldRuntimeCheck& check = {})` (strong exception safety + owned `std::string` deep copies of all 4 `std::string_view` pin fields in `TeachingWorldRuntimeCheck` to prevent dangling views or self-aliasing), `ClearVerifiedWorldPolicy() noexcept`, `GetSceneRequirement()`, `VerifiedWorld()`, `EffectiveWorldCheck()`, and `SetCollisionCheckConfig()` / `CollisionCheckConfig()`.
   - Retain `TeachingWorldHandle` ownership and `SceneRequirement` across `ResetProgram()`, `LoadAndSelectProgram()`, `SetSceneAndZones()` (legacy calls update `zones_` without downgrading `REQUIRED_VERIFIED_WORLD` or substituting/promoting legacy `ValidatedSceneView`), multi-burst `AdvanceBlocks()`, `IpcPauseJob()`/`IpcResumeJob()`, and `PrepareReturnBridge()` (including ISR return).
   - Advance `world_check_.now_monotonic_ns` via saturating runner elapsed delta only when `> 0ULL` (never fabricating/restamping `0`, never expiring `SIMULATION` clock domain).
   - Add `MakePreflightContext()` shared by `PreflightAndLaunchBurst()` and `PrepareReturnBridge()`, plus upfront `ValidateWorldPolicyOrFault()` before `AdvanceBlocks()` in `StartProgram()`, before resume in `IpcResumeJob()`, and before ISR resume in `AdvanceBlocks()` so 0 motion / 0 I/O / 0 arc occurs on invalid, missing, stale, or tampered world.
2. **`BoundedAutonomyGateEngine.cpp` (zero `.hpp` edits):**
   - Snapshot entry `SceneRequirement` and `TeachingWorldHandle` from `ctx.orchestrator`.
   - When hardened (`req != LEGACY_OPTIONAL || world != nullptr`): reject mid-cycle policy drop/mutation, validate `SceneRequirement`, `VerifyTeachingWorldHandle`, pointer conflict (`ctx.optional_scene != nullptr && ctx.optional_scene != &world->collision_view`), and `VerifyTeachingWorldDigestIntegrity` fail-closed right after G1 (before `perception_cb` and motion, recording full D9/D10/Logbook audit) AND re-validate at G5 (`run_g5_ir`, passing `scene_requirement`, `verified_world`, and `EffectiveWorldCheck()` into every `BurstPreflightContext` and rejecting even 0-burst IRs) AND forward `ctx.col_cfg` + restore via RAII guard while preserving `REQUIRED_VERIFIED_WORLD` through `StartProgram()`, `RunUntilBlockedOrDone()`, and rework pass 1.
   - Preserve 100% legacy compatibility profile when `LEGACY_OPTIONAL` and `verified_world == nullptr`.
3. **`AutonomyTemplateIpcModule.cpp`:**
   - Detect hardened mode whenever `ctx_.Scan()->LastVerifiedWorldSnapshot() != nullptr` OR `ctx_.Orchestrator().GetSceneRequirement() != LEGACY_OPTIONAL` OR `ctx_.Orchestrator().VerifiedWorld() != nullptr`.
   - For `VERIFY_SKILL_TEMPLATE_ENVELOPE` & `FREEZE_SKILL_TEMPLATE` in hardened mode: validate verified world + digest integrity fail-closed before offline envelope verification and pass `&active_world->collision_view` with original `ts_ns` (never restamping).
   - For `RUN_APPROVED_SKILL_AUTONOMOUS` in hardened mode:
     - When armed from `ScanToWeldCoordinator::LastVerifiedWorldSnapshot()` (and orchestrator was `LEGACY_OPTIONAL`), build pinned `TeachingWorldRuntimeCheck` (`require_sim_phase1 = true`, `require_fixture = true`, `require_clamp = true`, all 6 identity/revision/hash pins, monotonic clock + `max_scene_age_ms`), arm `REQUIRED_VERIFIED_WORLD` on `ctx_.Orchestrator()` with RAII `ScopedWorldPolicyRestore` (so future cycles pick up new world revisions and legacy commands remain clean).
     - When orchestrator was already hardened by caller, keep caller's exact policy/check intact (never downgrading or silently replacing a null required world).
     - Eliminate fabricated empty world / `++ctx_.job_seq` / `ts_ns` restamp in `perception_cb`: send exact `active_world->canonical_snapshot_json` alongside `world_id`, `calibration_revision`, and `freeze_timestamp` (`clock_domain == "SIMULATION"`), and strictly verify all 4 teaching-aware `WORLD_SNAPSHOT_ACK` fields (`ok == true`, `world_id`, `scene_revision`, `snapshot_sha256`, `calibration_revision`) with strict integer/string/hex64 checks.
     - Enforce clock-domain separation on `LOCATE_WORKPIECE_6D` reply (`preserve_world_ts: true` for `SIMULATION`; never fold `SIMULATION` `world_snapshot.ts_ns` into monotonic observation age; still check `prop_ts` freshness and `world_snapshot.scene_revision == active_world->revision`; still fold `MONOTONIC` `world_snapshot.ts_ns`).
   - Preserve 100% legacy compatibility profile (`AR 7/7`) when `!hardened`.
4. **`tests/test_teaching_scene_propagation.cpp` (4 groups `R3`):**
   - **Unit:** `HybridBurstOrchestrator` policy retention across `ResetProgram`/`LoadAndSelectProgram`/`SetSceneAndZones`/pause-resume/ISR/multi-burst + lifetime after caller handle drop + dangling `string_view` safety + non-motion block upfront rejection + `SIMULATION` non-expiry vs `MONOTONIC` expiry across waits/rework + `BoundedAutonomyGateEngine` G1/G5/rework propagation, mid-cycle drop rejection, conflicting `optional_scene` rejection, legacy compat + `AutonomyTemplateIpcModule` hardened IPC end-to-end (`VERIFY`/`FREEZE`/`RUN`), zero `++job_seq`, zero `ts_ns` restamp, exact obstacles sent, all 4 `WORLD_SNAPSHOT_ACK` field mismatches/type-errors rejected, `SIMULATION` clock separation, and legacy compat parity.
   - **Property:** Systematic matrix over `(policy, world_state, clock_domain, optional_scene, ack_fields)` verified against an independent oracle (`0` mismatches).
   - **Fuzz (`>= 10,000` iterations):** Deterministic PRNG fuzzing malformed/tampered/mismatched policies, handles, checks, and `WORLD_SNAPSHOT_ACK` payloads (`0` crashes, `0` bypasses, `0` dead branches).
   - **Timing:** Fast-reject latency across orchestrator & gate-engine world rejection paths (`p50 < 10 µs`, `p99 < 50 µs`).

## Verification Plan
- Hygiene: product diff `<= 320 L`, `HybridBurstOrchestrator.hpp < 100 L`, `0 friend class`, `0 <windows.h>`, `0 <nlohmann/json.hpp>`, 100% CRLF, `git diff --cached --check = 0`, `0` deleted/weakened assertions.
- Build: MSVC 2022 x64 Release `/W4 /WX` `0W/0E` (`debug_output/AI-TEACH-01/sh06-build`) + GCC 14.2 strict (`-std=c++17 -Wall -Wextra -Wpedantic -Werror -fsyntax-only`) on all 4 modified/new `.cpp` + standalone header check for `HybridBurstOrchestrator.hpp`.
- Tests: `test_teaching_scene_propagation --gtest_repeat=3`, CTest `A(test_teaching_scene_propagation)` + `AR (7/7)` + `test_teaching_required_scene` + `test_teaching_world_snapshot` + `test_teaching_world_capture` (`--no-tests=error --timeout 60`), `LEAKED_DAEMON_PROCS = 0`, `./scripts/gate_local.sh --strict` (`9/9`).
- Dual Read-Only Review: `brand-spec-reviewer` + `brand-code-reviewer` achieving `2/2 VERDICT: READY` (`0 BLOCKER / 0 MAJOR`).
- Local commit ONLY on `r3/ai-teach-01-sh06-scene-propagation` (HOLD merge into root `main` pending Human Safety Review `R3 Simulation`).

## Completion Record (2026-12-16)
- **Status:** `COMPLETED_AND_CONSOLIDATED_MAIN` (Human Safety Review `R3 Simulation` signed off & `--no-ff` merged into root `repo-controller-app main @ 6a0cc9f`)
- **Commits:** feature commit `2b7a42823aee817d3afe79f655f5301cf991eb2b` (`2b7a428`) on `r3/ai-teach-01-sh06-scene-propagation` (parent `d742454`) → merged `--no-ff` into root `repo-controller-app main @ 6a0cc9f9437461ec8d17ef105bdf2f5be5e03cfe` (`6a0cc9f`, `TREE_EQUAL = True`, `5/5` SHA-256 exact match, `ROOT_POST_DIRTY = 0`, `WT_POST_DIRTY = 0`, `9/9` root code repos `dirty = 0`).
- **Round-2 Safety Tightening (beyond initial draft above):**
  - Eliminated raw `scene_` dangling pointer hazard (R1 BLOCKER): `BoundedAutonomyGateEngine` passes `nullptr` into `SetSceneAndZones` on hardened runs, and `HybridBurstOrchestrator::{SetVerifiedWorldPolicy,ClearVerifiedWorldPolicy}` clear aliased `scene_` before replacing/releasing `verified_world_`.
  - Unconditionally send `"freeze_timestamp": true` (`SET_WORLD_SNAPSHOT`) and `"preserve_world_ts": true` (`LOCATE_WORKPIECE_6D`) for **all** hardened worlds (`SIMULATION` and `MONOTONIC`), require `payload.world_snapshot` object presence, assert exact `ws_ts == active_world->snapshot_ts_ns` (blocking restamp on both clock domains) and `ws_rev == active_world->revision` (plus `workpiece_pose_proposal.scene_revision` when present), while retaining clock-domain separation (`fold_ts(ws_ts)` only on `clock_domain != "SIMULATION"`).
  - Latched `run_hardened_` & `run_world_gen_` at `StartProgram()` and enforced `ValidateWorldPolicyOrFault(..., check_run_gen = true)` across `PreflightAndLaunchBurst`, `IpcResumeJob`, ISR exit (with & without `BRAKE`), `WAITING_IO` wake-up, `weld_hold_launch_` ignition completion, `bridge_to_seam_active_` completion, and `SET_OUT`/`ARC_START`/`PERCEPTION_CALL` in `AdvanceBlocks()`.
- **Verification & Dual Review Summary:** Hygiene `PASS` (`HEADER_LINES = 99 < 100`, `PRODUCT_DIFF_LINES = 318 <= 320`, 5/5 100% CRLF, `0` whitespace errors), GCC 14.2 strict `5/5 PASS`, MSVC 2022 x64 Release `/W4 /WX` `13/13` `0W/0E`, `test_teaching_scene_propagation --gtest_repeat=3` `18/18 PASS` (`p50 = 0.40–1.20 µs < 10 µs`, `p99 = 0.50–1.70 µs < 50 µs`), CTest `11/11 PASS` (`82.00 s`, `AR 7/7`), `LEAKED_DAEMON_PROCS = 0`, `./scripts/gate_local.sh --strict` `LOCAL_GATE: PASS (9/9)`, Round-2 Dual Read-Only Review **`2/2 VERDICT: READY`** (`brand-spec-reviewer` `c5463e7e` `0/0/0`, `brand-code-reviewer` `0257d42b` `0/0/0`). See `docs/plans/AI-TEACH-01-SH06-checkpoint.md`.

# Plan — `AI-TEACH-01-CF05` (Preflight Diagnostic Evidence Capture & `preview-diagnostic/1.0` Builder)

- **Task ID:** `AI-TEACH-01-CF05`
- **Risk Tier:** `R3` (First unit of §4.8 Verification, Hash & Artifact; foundation for closing **Blocker B4 — Isolated Preview** and **Blocker B1 — Approval Transaction**)
- **Base:** `repo-controller-app main @ 6a0cc9f` (`6a0cc9f9437461ec8d17ef105bdf2f5be5e03cfe`, `9/9` root code repos clean; `CS01–CS03`, `SH01–SH06`, `SH06B`, `SH06C`, `CF01–CF04` consolidated; Blockers B2 & B3 closed on simulation)
- **Feature Branch / Worktree / Build:**
  - Branch: `r3/ai-teach-01-cf05-diagnostic-capture`
  - Worktree: `debug_output/AI-TEACH-01/cf05-controller-wt`
  - Build tree: `debug_output/AI-TEACH-01/cf05-build`
- **Authoritative Spec References:**
  - `up_grade_LLM/03_tech_spec_AI_TEACH_01_part1.md` (§1.d.3 6-stage & singularity policy, §2.4 `preview-diagnostic/1.0` evidence capture, clearance rules, error mapping, PASS predicate, HMI vs LLM projection)
  - `up_grade_LLM/04_tech_spec_AI_TEACH_01_part2.md` (§4.8 `CF05` line 2472 & §4.8.1 Preview acceptance invariant)
  - `repo-contracts/schemas/verification/preview-diagnostic-1.0.schema.json` & `repo-contracts/tests/test_teaching_schemas.py` (`validate_diagnostic`)

## Scope Fence (Exact 4 Files in `repo-controller-app`)
1. `[MODIFY] include/robotcontroller/exec/BurstPreflightPipeline.hpp` (`< 100 L`, `0 friend class`, `0 <windows.h>`, `0 <nlohmann/json.hpp>`, preserves `std::is_aggregate_v<BurstPreflightContext>`)
2. `[MODIFY] src/exec/BurstPreflightPipeline.cpp` (captures collision/clearance/zone/span/failed_sample/shield/singularity/T1 evidence before `out.samples.clear()`, fixes 0-indexed `zr.violating_step` at line 145, guarantees `out.samples.empty()` on every reject)
3. `[NEW] src/exec/TeachingDiagnosticBuilder.cpp` (builds canonical `preview-diagnostic/1.0` JSON & structured projection conforming to schema, golden fixtures, §2.4.5–2.4.7, §4.8.1)
4. `[NEW] tests/test_teaching_diagnostic_capture.cpp` (4 groups `R3`: Unit + offline schema conformance against `repo-contracts`, Property, Fuzz `>= 10,000`, Timing)

- Product diff budget (3 product files): `<= 550 L << 800 L`.
- 100% CRLF, `git diff --cached --check = 0`, `0` edits to `CMakeLists.txt` / sibling repos / 9 sealed files, `0` deleted or weakened existing assertions.

## Design Summary
1. **`include/robotcontroller/exec/BurstPreflightPipeline.hpp` (`< 100 L`):**
   - Preserve `BurstPreflightStage`, `BurstPreflightStatus`, `SceneRequirement`, and `BurstPreflightContext` unchanged (C++17 aggregate intact).
   - Add `DiagnosticClearanceScope` (`NOT_COMPUTED`, `CHECKED_PREFIX`, `FULL_TRAJECTORY`), `DiagnosticCheckState` (`NOT_RUN`, `PASS`, `FAIL`, `UNAVAILABLE`), `DiagnosticAudience` (`MACHINE_HMI`, `LLM_PROJECTION`), and `ToString(...)` overloads.
   - Add `BurstVerificationEvidence` (appended to `BurstPreflightResult`): `has_collision_report`, `collision`, `has_zone_report`, `zone`, `has_failed_sample`, `failed_sample_index`, `failed_sample_q11`, `failed_sample_path_s_mm`, `has_clearance`, `min_clearance_mm`, `clearance_complete`, `clearance_scope`, `has_shield_run`, `shield_verdict`, `singularity_check_enabled`, `has_observed_tcp_speed`, `zones_configured`, `total_samples_checked`.
   - Forward-declare `struct SemanticSourceMapEntry;` and declare `TeachingDiagnosticEnvelopeSummary`, `TeachingDiagnosticBuildInput`, `TeachingDiagnosticSummary`, and `BuildTeachingPreviewDiagnosticJson(...)` (`0 <nlohmann/json.hpp>` in header).
2. **`src/exec/BurstPreflightPipeline.cpp`:**
   - Helper `CaptureFailedSample(idx)` captures `failed_sample_index`, `failed_sample_q11`, `failed_sample_path_s_mm` BEFORE `reject(...)` invokes `out.samples.clear()`.
   - Record `evidence.singularity_check_enabled` truthfully from `sc_tool` (`check_singularity && kinematics_configured && sigma_min_threshold > 0 && jacobian_linear_scale_mm > 0`).
   - **P4 Collision:** Track running `min_clearance_mm` across all evaluated samples (rejecting sentinel `>= 1.0e9` / non-finite). On confirmed collision (`OBB`/`FLOOR`/`SELF`), record `has_collision_report = true`, `collision = cr` (with `segment_index = i`), `failed_sample = i`, `has_clearance = true`, `min_clearance_mm = min(running, cr.min_clearance_mm) < 0`, `clearance_complete = false`, `clearance_scope = CHECKED_PREFIX`. On `SCENE_STALE`/`SCENE_PARSE_ERROR`/`INVALID_INPUT`/`DYNAMIC_OBB_FK_FAILED`, record `has_clearance = false`, `clearance_complete = false`, `clearance_scope = NOT_COMPUTED` (never emitting `0` or `1.0e9`). On full pass with `active_scene != nullptr`, record `CLEAR`, `has_clearance = true`, `clearance_complete = true`, `clearance_scope = FULL_TRAJECTORY`, `min_clearance_mm >= 0`.
   - **P5 Workspace Zones:** When `ctx.optional_zones != nullptr`, validate and run `CheckTrajectoryWorkspaceZones`; record `zones_configured = true`, `has_zone_report = true`, `zone = zr`. Fix 0-indexed `idx = std::min(out.samples.size() - 1u, zr.violating_step)` on zone violations and capture failed sample before `out.samples.clear()`.
   - **P6 SafetyShield & T1 TCP Speed:** Record `has_shield_run = true`, `shield_verdict = sv.verdict`, `shield_violation_code` on reject; capture `failed_sample = i` before `reject(...)` on `SAFETY_SHIELD_REJECTED`, `FK_FAILED`, and `T1_TCP_SPEED_EXCEEDED` (setting `has_observed_tcp_speed = true` once TCP speed is measured); on full pass record `shield_verdict = ACCEPT`, `has_observed_tcp_speed = true`, `total_samples_checked = out.samples.size()`.
   - Preserve 100% fail-closed `out.samples.empty()` on every reject path and 100% `LEGACY_OPTIONAL` compatibility (`AR 7/7`).
3. **`src/exec/TeachingDiagnosticBuilder.cpp`:**
   - Validate all external metadata (`operation_id`, `world_id` via `IsSafeCatalogId`; `world_revision >= 1`; `draft_sha256` lowercase hex64; `preview_hash` empty or lowercase hex64; `visual_trace_ref` empty or safe ID; envelope bounds `0..64` / `-1..63`). Fail closed (`return false`) on malformed metadata.
   - Resolve `source.native_node_id` from `offending_span.node_id` and `source.semantic_node_id` via `LookupSemanticNodeForSpan` (`CF04`).
   - Populate all 8 mandatory `checks` (`ik`, `reachability`, `singularity`, `collision`, `workspace_zones`, `t1_velocity`, `submit_io`, `shield`) matching §2.4.5 and `test_teaching_schemas.py`:
     - Never infer `singularity = FAIL` from generic IK errors; never report `singularity = PASS` when `!singularity_check_enabled` (emit `UNAVAILABLE` + `SINGULARITY_CHECK_UNAVAILABLE` and deny PASS).
     - `ViolationCode::SINGULARITY` (`5`) sets both `singularity = FAIL` and `shield = FAIL`.
     - Enforce exact §2.4.6 / §4.8.1 PASS predicate (`failed_stage == NONE`, all 8 checks `PASS`, `collision.verdict == CLEAR`, `FULL_TRAJECTORY`, finite clearance in `[0, 1e9)`, `shield.verdict == ACCEPT`, `t1_velocity.max_observed_mm_s in [0, 250]`, `nominal_checked && corners_checked == 64 && failed_corner_index == -1 && all_clear`, valid `preview_hash`, `immutable_context_pins_match`). Any unmet prerequisite forces fail-closed `REJECTED`/`ERROR` with `preview_hash = null`.
     - Enforce §2.4.7 audience projection: `LLM_PROJECTION` forces `visual_trace_ref = null`.
     - Normalize `-0.0 -> +0.0`, sanitize `shield.reason` to `<= 96` printable ASCII, output canonical compact sorted-key JSON (`dump(-1, ' ', false, strict)`).
4. **`tests/test_teaching_diagnostic_capture.cpp` (4 groups `R3`):**
   - **Unit:** Every stage reject (`WORLD_VALIDATION`, `P1`, `P2` early & late T1 TCP, `P3`, `P4` OBB/floor/self/stale/invalid, `P5` Cartesian/axis with exact 0-indexed `violating_step` & span, `P6` `CLAMP`/`REJECT`/`SINGULARITY`/`SINGULARITY_CHECK_UNAVAILABLE`), golden `diagnostic-pass.json` & `diagnostic-collision.json` structural + canonical parity, `CF04` source-map semantic node attribution (`s3`/`s3_001`), HMI vs LLM `visual_trace_ref` projection, zero `samples` on every reject, and live offline Python schema verification against `repo-contracts/tests/test_teaching_schemas.py` (`Draft202012Validator` + `validate_diagnostic`).
   - **Property:** Exhaustive matrix over preflight outcomes × clearance states × singularity enabled × zone config × envelope completeness × pin match × audience verified against independent §2.4.6 oracle (`0` mismatches).
   - **Fuzz (`>= 10,000` iterations):** Deterministic mutations covering corrupt/sentinel clearances (`NaN`, `Inf`, `1e9`, `-0.0`), invalid IDs/DOS devices/hashes, stage/status/verdict mismatches, non-zero `samples` tampering, and live pipeline inputs (`0` crashes, `0` false PASS, `0` sentinel leaks, `0` LLM trace leaks).
   - **Timing:** Bounded fast-reject capture & `BuildTeachingPreviewDiagnosticJson` latency (`n = 10,000`, `p50 < 50 µs`, `p99 < 250 µs` for JSON serialization; fast-reject preflight `p50 < 10 µs`, `p99 < 50 µs`).

## Verification Plan
- Hygiene: `BurstPreflightPipeline.hpp < 100 L`, `0 friend`/`<windows.h>`/`<nlohmann/json.hpp>`, 3-file product diff `<= 550 L`, 4/4 files 100% CRLF, `git diff --cached --check = 0`.
- Build: GCC 14.2 strict (`-std=c++17 -Wall -Wextra -Wpedantic -Werror -fsyntax-only`) + MSVC 2022 x64 Release `/W4 /WX` `0W/0E`.
- Tests: `test_teaching_diagnostic_capture --gtest_repeat=3`, `AR` (`7/7`), `test_teaching_required_scene`, `test_teaching_semantic_resolver`, `test_teaching_scene_propagation`, offline Python `preview-diagnostic/1.0` schema conformance on generated C++ diagnostics, `LEAKED_DAEMON_PROCS = 0`, `./scripts/gate_local.sh --strict` (`9/9`).
- Dual Read-Only Review: `brand-spec-reviewer` + `brand-code-reviewer` (`2/2 VERDICT: READY`, `0 BLOCKER / 0 MAJOR`).
- Local commit ONLY on `r3/ai-teach-01-cf05-diagnostic-capture` (**HOLD merge into root `repo-controller-app main`** pending Human Safety Review `R3 Simulation`).

## Completion Record (`2026-12-16`)
- **Status:** `COMPLETED_AND_CONSOLIDATED_MAIN` (`R3 Simulation` HSR signed off & merged `--no-ff` into root `repo-controller-app main @ a558d6d`)
- **Commits:** Feature `6c33fc48478399c83fbf31edebc55c0c38c194ce` (`6c33fc4`) on `r3/ai-teach-01-cf05-diagnostic-capture` → `--no-ff` merge `a558d6d5ab44cf2c083af556fe8ea0b9ff64e3b2` (`a558d6d`) on root `repo-controller-app main` (`parents: 6a0cc9f + 6c33fc4`, `TREE_EQUAL = True`, `4/4` SHA-256 match, `ROOT_POST_DIRTY = 0`, `WT_POST_DIRTY = 0`, `9/9` root code repos `dirty = 0`).
- **Scope & Hygiene:** Exact 4 files (`BurstPreflightPipeline.hpp` `98 L < 100 L`, `BurstPreflightPipeline.cpp` `284 L`, `TeachingDiagnosticBuilder.cpp` `360 L`, `test_teaching_diagnostic_capture.cpp` `1292 L`), `PRODUCT_DIFF_LINES = 542 <= 550`, `4/4` CRLF clean, `git diff --cached --check = 0`, `0` edits to `CMakeLists.txt` / sibling repos / 9 sealed files.
- **Verification (Worktree + Direct Root):** GCC 14.2 strict `4/4 PASS`; Root MSVC 2022 x64 Release `/W4 /WX` `13/13 0W/0E`; Root `test_teaching_diagnostic_capture --gtest_repeat=3` `15/15 PASS` (`p50 <= 2.30 µs`, `p99 <= 4.30 µs`); Root Python Draft 2020-12 conformance (`-B`) `26/26 PASS (0 errors)`; Root CTest `11/11 PASS` (`84.91 s`, `AR 7/7` + 4 teaching suites); `LEAKED_DAEMON_PROCS = 0`; Root `./scripts/gate_local.sh --strict` `LOCAL_GATE: PASS (9/9)`.
- **Dual Read-Only Review (Round 2):** `brand-spec-reviewer` (`b37ccbe0`) `VERDICT: READY` (`0/0/1`) + `brand-code-reviewer` (`394dac1e`) `VERDICT: READY` (`0/0/1`); 2 non-blocking informational `MINOR` notes logged in `DEBT.md` (`AI-TEACH-01-CF05-DEBT-01`).
- **Checkpoint:** `docs/plans/AI-TEACH-01-CF05-checkpoint.md`.

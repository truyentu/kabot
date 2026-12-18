# Plan — `AI-TEACH-01-SH06B` (Verified Workcell B22 Fixture & Mandatory World Test Readiness)

- **Task ID:** `AI-TEACH-01-SH06B`
- **Risk Tier:** `R3` (Security Hardening Test & Fixture Prerequisite trước `SH06`, thuộc **Blocker B3 — Unified Mandatory World**)
- **Base:** `repo-controller-app main @ c298da1` (`9/9` root code repos clean)
- **Feature Branch / Worktree / Build:**
  - Branch: `r3/ai-teach-01-sh06b-verified-workcell-fixtures`
  - Worktree: `debug_output/AI-TEACH-01/sh06b-controller-wt`
  - Build tree: `debug_output/AI-TEACH-01/sh06b-build`
- **Authoritative Spec References:**
  - `up_grade_LLM/03_tech_spec_AI_TEACH_01_part1.md` (§1.c.4–1.c.5 mandatory world, no fabricated empty world, teaching-aware perception ACK)
  - `up_grade_LLM/04_tech_spec_AI_TEACH_01_part2.md` (§4.7.2 `SH06B` lines 2459–2462)
  - `repo-contracts/schemas/world/semantic-world-1.0.schema.json`

## Scope Fence (Exact 3 Files in `repo-controller-app`; ZERO Product `include/`/`src/` or `CMakeLists.txt` Edits)
1. `[NEW] tests/fixtures/teaching/verified-workcell-b22.json`
2. `[MODIFY] tests/test_b22_canary_autonomy_ipc.cpp`
3. `[MODIFY] tests/test_bounded_autonomy_8gate_r3.cpp`

Zero edits to product source/headers (`AutonomyTemplateIpcModule.cpp`, `BoundedAutonomyGateEngine.*`, `HybridBurstOrchestrator.*`, `BurstPreflightPipeline.*`, `ScanToWeldCoordinator.*`, `TeachingWorldSnapshot.*`), `CMakeLists.txt`, 8 sibling repos, or 9 sealed files. Zero deleted or weakened existing assertions.

## Design Summary
1. **`tests/fixtures/teaching/verified-workcell-b22.json`:**
   - Full `semantic-world/1.0` + `world-snapshot/0.1` SIM fixture (`world_id: "cell_b22_sim"`, `world_kind: "sim"`, `revision: 42`, `calibration_revision: 7`, `provenance: SIM_FIXTURE / SIMULATION`).
   - Anchored geometrically to `robot_package_e2_valid.yaml` home TCP (`wp_b22` frame in `base`) with all 3 mandatory object categories (`workpieces`: `part_A`/`obb_part_A`, `fixtures`: `fixture_B`/`obb_fixture_B`, `clamps`: `clamp_C`/`obb_clamp_C`) plus seam `S1` (`approved_recipe_ids: ["mig_steel"]`).
   - Physically coherent clearance (`> torch_radius 18 mm + safety_margin 8 mm = 26 mm` across nominal + ±6 mm envelope + ±5 mm seam offset, checked against all 6 arm capsules and torch capsule), passing offline `semantic-world-1.0.schema.json`, `BuildVerifiedTeachingWorldSnapshot`, and `RunBurstPreflightPipeline(..., SceneRequirement::REQUIRED_VERIFIED_WORLD)`.
2. **`tests/test_b22_canary_autonomy_ipc.cpp`:**
   - Loads and validates `verified-workcell-b22.json` via `BuildVerifiedTeachingWorldSnapshot` + `VerifyTeachingWorldDigestIntegrity` + `REQUIRED_VERIFIED_WORLD` preflight check.
   - Upgrades mock perception `SET_WORLD_SNAPSHOT` handler to validate incoming `world_snapshot`, echo exact incoming `scene_revision` (never hardcoded `1`), and include additive teaching-aware ACK fields (`world_id`, `snapshot_sha256`, `calibration_revision`) when supplied while preserving 100% legacy compatibility profile.
   - Replaces empty stub `{"schema_version":"world-snapshot/0.1"}` replies on `LOCATE_WORKPIECE_6D`/`INSPECT_WELD_BEAD` with valid full `world_snapshot` (preserving live `ts_ns` / `stale_locate_ts` fault-injection semantics).
   - Preserves 100% of existing assertions (`0` deleted/weakened).
3. **`tests/test_bounded_autonomy_8gate_r3.cpp`:**
   - Loads `verified-workcell-b22.json` into a `TeachingWorldHandle` owned by `TestRig` (re-anchored cleanly at `rig.nom_wp` for the `ndof_workcell_6r_track_pos_9dof` 9-DOF rig while preserving identical local workpiece/fixture/clamp OBBs).
   - Supplies `verified_world->collision_view` & `ts_ns` into `EnvelopeVerificationContext` and `TestRig::MakeCtx()` (all existing happy-path and adversarial G1–G8 cycles now run against a real mandatory verified workcell scene instead of `nullptr`).
   - Overlays the 3 intentional G5 live-collision obstacles (`live_clamp`, `seam_off_clash`, `isr_live_clash`) on top of the verified workcell obstacles so G5 still catches exact collision on a full mandatory world.
   - Adds explicit regression checks confirming `verified-workcell-b22.json` passes `REQUIRED_VERIFIED_WORLD` preflight and confirming legacy `LEGACY_OPTIONAL` (`optional_scene = nullptr`) compatibility profile remains intact prior to `SH06`.

## Verification Plan
- Schema & Hygiene: Python offline `semantic-world-1.0.schema.json` validation PASS; `0` product diff, 100% CRLF, `WHITESPACE_ISSUES = 0`, `git diff --cached --check = 0`, `9/9` root code repos `dirty = 0`.
- Build: MSVC 2022 x64 Release `/W4 /WX` `0W/0E` in `debug_output/AI-TEACH-01/sh06b-build` (`-- /nr:false /m:1`) + GCC 14.2 strict (`-std=c++17 -Wall -Wextra -Wpedantic -Werror -fsyntax-only`) on both modified `.cpp` test files.
- Tests: `test_b22_canary_autonomy_ipc --gtest_repeat=3`, `test_bounded_autonomy_8gate_r3 --gtest_repeat=3`, CTest `AR (7/7)` + `test_teaching_required_scene` + `test_teaching_world_snapshot` + `test_teaching_semantic_resolver` (`10/10`, `--no-tests=error --timeout 60`), `LEAKED_DAEMON_PROCS = 0`, `./scripts/gate_local.sh --strict` (`9/9`).
- V4 Independent Review: read-only `brand-spec-reviewer` + `brand-code-reviewer` reaching `2/2 VERDICT: READY` (`0 BLOCKER / 0 MAJOR`).
- Commit: local commit ONLY on `r3/ai-teach-01-sh06b-verified-workcell-fixtures` (HOLD merge into root `main` pending Human Safety Review `R3 Simulation`).

## Completion Record (Feature Branch Committed — HOLD Merge Pending Human Safety Review `R3 Simulation`)
- **Feature Commit:** `0ae8c232631725e174138a277838d0550eec6a31` (`0ae8c23`, parent `c298da1c5b5bb0d5856867ef1f68049bddb90193`, tree `d1bd5e253ca22dfdaae77ad78134658bd154f011`) trên nhánh `r3/ai-teach-01-sh06b-verified-workcell-fixtures` trong worktree `debug_output/AI-TEACH-01/sh06b-controller-wt` (`WT_POST_DIRTY = 0`).
- **Scope & Hygiene:** đúng 3 file (`3 files changed, 620 insertions(+), 40 deletions(-)`, `PRODUCT_DIFF_LINES = 0`, `3/3` 100% CRLF `bare_lf=0, bare_cr=0`, `WHITESPACE_ISSUES = 0`, `GIT_DIFF_CACHED_CHECK = 0`, `0` deleted/weakened assertions).
- **Round-2 Independent Read-Only Review (`2/2 VERDICT: READY`):**
  - `brand-spec-reviewer` (`c04dfee1`): `0 BLOCKER / 0 MAJOR / 0 MINOR` — `VERDICT: READY`
  - `brand-code-reviewer` (`a949e8d2`): `0 BLOCKER / 0 MAJOR / 1 MINOR` (tracked debt `AI-TEACH-01-SH06B-DEBT-01`) — `VERDICT: READY`
- **Verification (Fresh Monotonic Round-2 Logs):** Offline schema `PASS (0 errors)`, GCC 14.2 strict `2/2 PASS`, MSVC 2022 x64 Release `/W4 /WX` `12/12` `0W/0E`, `test_b22_canary_autonomy_ipc --gtest_repeat=3` `9/9 PASS`, `test_bounded_autonomy_8gate_r3 --gtest_repeat=3` `24/24 PASS`, CTest `10/10 PASS` (`64.49 s`, `LEAKED_DAEMON_PROCS = 0`), `./scripts/gate_local.sh --strict` `LOCAL_GATE: PASS (9/9)`, `9/9` root code repos `dirty = 0` (`repo-controller-app main @ c298da1` unchanged), `sha256sum -c .audit/protected_checksums.sha256` `9/9 OK`.
- **Gate Status:** **ĐÃ KÝ DUYỆT HUMAN SAFETY REVIEW (`R3 SIMULATION`) & HỢP NHẤT `--no-ff` VÀO ROOT `repo-controller-app main @ d742454`** (`parents: c298da1 + 0ae8c23`, `TREE_EQUAL = True`, `3/3` SHA-256 khớp tuyệt đối, `ROOT_POST_DIRTY = 0`, `PRODUCT_DIFF_LINES = 0`, Root offline schema `PASS (0 errors)`, Root MSVC `/W4 /WX` `12/12` `0W/0E`, Root repeat-3 `9/9 + 24/24`, Root CTest `10/10` [`60.07 s`], Root `./scripts/gate_local.sh --strict` `LOCAL_GATE: PASS (9/9)`, `9/9` root code repos `dirty = 0`, `LEAKED_DAEMON_PROCS = 0`). Xem chi tiết tại `docs/plans/AI-TEACH-01-SH06B-checkpoint.md`.

# Plan — AI-TEACH-01-CF01: Immutable TeachingWorldSnapshot & TeachingWorldValidator (R3)

Trạng thái: COMPLETED_AND_CONSOLIDATED_MAIN — Human Safety Review (`R3 Simulation`, `2026-12-15`) đã ký duyệt & hợp nhất `--no-ff` commit `09a0d35` (`r3/ai-teach-01-cf01-world-snapshot`) vào root `repo-controller-app main @ 46d9031` (`parents: 975f7a9 + 09a0d35`, `TREE_EQUAL = True`, `ROOT_POST_DIRTY = 0`, `2/2` Round-2 `VERDICT: READY`: `brand-spec-reviewer afe60a32` `0/0/0` + `brand-code-reviewer e3022ae3` `0/0/2`, hậu kiểm trực tiếp trên root 100% PASS). Xem `docs/plans/AI-TEACH-01-CF01-checkpoint.md`.
Last updated: 2026-12-15

## 1. Scope & Governance Fence
- **Task ID:** `AI-TEACH-01-CF01` (`R3` — Core Feature / Mandatory World foundation, mở đầu đóng **Blocker B3 — Unified Mandatory World** theo `part2.md:1910` trên mô phỏng; phụ thuộc `CS03` `repo-contracts main @ bd52f58`).
- **Base:** root `repo-controller-app main @ 975f7a9a5f9458935ad116e2dd3e9de0e519209c` (`SH01–SH04` đã hợp nhất, Blocker B2 đóng trên mô phỏng, `9/9` root code repos `dirty = 0`).
- **Target Branch / Worktree / Build:**
  - Branch: `r3/ai-teach-01-cf01-world-snapshot`
  - Worktree: `debug_output/AI-TEACH-01/cf01-controller-wt`
  - Build tree: `debug_output/AI-TEACH-01/cf01-build` (VS 2022 x64 MSVC Release `/W4 /WX`, vcpkg, `reloc_u1_consolidated`)
- **Files Allowed (EXACTLY 4 new files; `0` edits to `CMakeLists.txt`, `CollisionPreflightChecker.*`, `SH01–SH04`, 8 sibling repos, 9 protected files):**
  1. `[NEW] include/robotcontroller/planning/TeachingWorldSnapshot.hpp` (`< 100 L`, `0` `"friend class"`, `0` `<windows.h>`)
  2. `[NEW] src/planning/TeachingWorldSnapshot.cpp`
  3. `[NEW] src/planning/TeachingWorldValidator.cpp`
  4. `[NEW] tests/test_teaching_world_snapshot.cpp` (4-group `R3` suite: Unit + golden parity `semantic-world-b22.json`, Property `>= 1,024`, Fuzz `>= 10,000`, Timing `>= 50,000` `p50 < 10 µs / p99 < 50 µs`)
- **Product Diff Budget:** 3 product files `<= 780 L` (`< 800 L`), 100% CRLF, `git diff --cached --check = 0`.
- **Scope OUT:** `CMakeLists.txt`, `CollisionPreflightChecker.*`, `ScanToWeldCoordinator.*` (`CF02`), `WorkcellPoseCalibCoordinator.*` (`CF02`), `BurstPreflightPipeline.*` (`SH05`), `HybridBurstOrchestrator.*` (`SH06`), `SH01–SH04`, `SafetyShield`, `RtCycle`, 8 sibling repos, 9 protected files, real LLM connections, merge to root `main` before Human Safety Review, remote push.

## 2. Design & Safety Invariants
1. **Immutable Snapshot & Handle (`TeachingWorldSnapshot.hpp` < 100 L):**
   - `TeachingWorldHandle = std::shared_ptr<const TeachingWorldSnapshot>` (compile-time immutable pointee; `0` construction path from legacy `ValidatedSceneView`).
   - Exact status enum `TeachingWorldStatus` covering `OK`, all 9 authoritative diagnostic codes (`WORLD_REQUIRED`, `WORLD_EMPTY`, `WORLD_STALE`, `WORLD_REVISION_MISMATCH`, `WORLD_PROVENANCE_INVALID`, `WORLD_CLOCK_MISMATCH`, `WORLD_GEOMETRY_MISMATCH`, `WORLD_CALIBRATION_MISMATCH`, `WORLD_REQUIRED_OBJECT_MISSING`) plus `PARSE_ERROR`, `SCHEMA_INVALID`, `GEOMETRY_INVALID`, `REFERENCE_INVALID`.
   - Stores `world_id`, `revision`, `world_kind`, `clock_domain`, `producer`, provenance (`source`, `source_id`, `confidence`, `model_sha256`), `snapshot_ts_ns` (never restamped), `captured_ns` (strict `> 0`), `calibration_revision`, `canonical_world_json`, `canonical_snapshot_json`, `world_sha256`, `snapshot_sha256`, `scene_geometry_hash`, structured `frames`/`obstacles`/`workpieces`/`fixtures`/`clamps`/`seams`, and flattened `ValidatedSceneView collision_view`.
2. **Strict Parsing & Validation (`TeachingWorldValidator.cpp`):**
   - Pre-check size `<= 256 KiB`, non-empty, reject UTF-8 BOM (`0xEF 0xBB 0xBF`), strict UTF-8 with `0` raw NUL, SAX parser (`StrictWorldJsonSax`) rejecting duplicate keys at all depths (including escaped `\uXXXX`), decoded `\u0000`, non-finite floats, depth `> 64`, normalizing `-0.0 -> 0.0`.
   - Full `semantic-world/1.0` + `world-snapshot/0.1` closed-object (`additionalProperties: false`), exact `uint64` (`1..UINT64_MAX`, rejecting integral float/bool/0/overflow), `IsSafeCatalogId` (including 22 DOS devices), `IsValidSha256Hex64`, array bounds, `revision == snapshot.scene_revision`, frame DAG reaching `"base"` (no `"base"` redefinition/self-loop/cycle/orphan), `VerifyRigidTransformAndInverse` SE(3), OBB/quaternion validation, semantic object kind/frame/unique-obstacle binding, seam/workpiece/recipe validation, provenance cross-consistency (`SIM_FIXTURE`+`sim`+`SIMULATION`, `CALIBRATED_SCAN`+`belief`+`MONOTONIC`+confidence+`model_sha256`, `CAD`+`static|sim`), fail-closed `require_sim_phase1 = true` default, and mandatory object checks (`WORKPIECES`/`SEAMS`/`require_fixture`/`require_clamp`/`required_object_ids`).
3. **Authoritative Canonical Hashes & Runtime Verification (`TeachingWorldSnapshot.cpp`):**
   - `world_sha256`: SHA-256 of `canonical_world_json` — exact byte-for-byte parity with `repo-contracts` golden `semantic-world-b22.json` (`0aef4f1e2fdb5632ad6b66de1c97b9eb5818e622ac57921d270f4cd6845466ef`).
   - `snapshot_sha256`: SHA-256 of `canonical_snapshot_json` (`world-snapshot/0.1`).
   - `scene_geometry_hash`: set-canonical SHA-256 of frame topology, nominal transforms, obstacles, workpieces, fixtures, clamps, and seams (sorted by ID; invariant to unordered array permutation and timestamp/revision metadata; sensitive to any structural/geometry change).
   - Bridges `canonical_snapshot_json` through `ParseWorldSnapshotForPlanning()` to build & cross-verify `collision_view`.
   - `noexcept` zero-heap `VerifyTeachingWorldHandle()` (enforcing all 9 `WORLD_*` codes; `SIMULATION` clock does not expire on review time while `MONOTONIC` checks freshness and clock rollback) + `VerifyTeachingWorldDigestIntegrity()`.

## 3. Verification & Review Gates
1. MSVC 2022 x64 Release `/W4 /WX` `0W/0E` on `cf01-build` (`robotcore_controller`, `robotcontroller_daemon`, `test_teaching_world_snapshot`, `7 AR`, `SH01–SH04`).
2. GCC 14.2 `-std=c++17 -Wall -Wextra -Wpedantic -Werror -fsyntax-only` across the new TUs + standalone include-only consumer.
3. `test_teaching_world_snapshot.exe --gtest_repeat=3` (Unit + Golden parity, Property `>= 1,024`, Fuzz `>= 10,000`, Timing `>= 50,000` `p50 < 10 µs / p99 < 50 µs`).
4. CTest `A(test_teaching_world_snapshot)` + `AR` (`7/7`) (`--no-tests=error --timeout 60`).
5. `./scripts/gate_local.sh --strict` (`9/9` on quiet CPU).
6. Independent read-only review (`brand-spec-reviewer` + `brand-code-reviewer`) reaching `2/2 VERDICT: READY` (`0 BLOCKER / 0 MAJOR`), re-verifying after final edit.
7. Local commit ONLY on `r3/ai-teach-01-cf01-world-snapshot` (HOLD merge into root `repo-controller-app main @ 975f7a9`).

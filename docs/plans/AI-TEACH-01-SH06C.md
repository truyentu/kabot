# Plan — `AI-TEACH-01-SH06C` (Teaching-Aware Perception World Synchronization & 4-Field ACK)

- **Task ID:** `AI-TEACH-01-SH06C`
- **Risk Tier:** `R3` (Final unit closing **Blocker B3 — Unified Mandatory World** on simulation)
- **Base:** `repo-perception-ai main @ ac0dc88` (`ac0dc88b23df005ea6fbcb7d8e690e8b630b227a`, `9/9` root code repos clean; `repo-controller-app main @ 6a0cc9f` has `CS01–CS03`, `SH01–SH06`, `SH06B`, `CF01–CF04` consolidated)
- **Feature Branch / Worktree / Build:**
  - Branch: `r3/ai-teach-01-sh06c-perception-world-ack`
  - Worktree: `debug_output/AI-TEACH-01/sh06c-perception-wt`
  - Build tree: `debug_output/AI-TEACH-01/sh06c-build`
- **Authoritative Spec References:**
  - `up_grade_LLM/03_tech_spec_AI_TEACH_01_part1.md` (§1.c.5–1.c.6: teaching-aware `SET_WORLD_SNAPSHOT` + 4-field `WORLD_SNAPSHOT_ACK`, no `ts_ns` restamp, no empty obstacles, Belief World write protection)
  - `up_grade_LLM/04_tech_spec_AI_TEACH_01_part2.md` (§4.7.2 `SH06C` line 2460 & §4.3.5 Command `P`)

## Scope Fence (Exact 2 Files in `repo-perception-ai`)
1. `[MODIFY] src/policy/PerceptionDaemonHost.cpp` (product diff `<= 160 L << 800 L`)
2. `[NEW] tests/test_teaching_world_ack.cpp` (4 groups `R3`: Unit, Property, Fuzz `>= 10,000`, Timing fast-reject)

Zero edits to `PerceptionDaemonHost.hpp`, `WorldSnapshot.{hpp,cpp}`, `PerceptionContracts.hpp`, `CMakeLists.txt`, `ModelRegistry.*`, `ShadowCanaryRunner.*`, 8 sibling repos, or 9 sealed files. 100% CRLF, `git diff --cached --check = 0`, `0` deleted/weakened existing assertions.

## Design Summary
1. **`src/policy/PerceptionDaemonHost.cpp`:**
   - Add file-local mutex-guarded per-instance `TeachingWorldSyncState` map keyed by `const PerceptionDaemonHost*` (matching `g_laser_mtx` / `g_laser_trackers`), reset in `ExecuteOwned()` and erased in `~PerceptionDaemonHost() noexcept` (zero `.hpp` changes).
   - Add `ReqStrictPosU64` (strict positive integer `>= 1`, rejecting bool/float/0/neg/string) and `StrictNoDupJsonSax` / `ParseStrictNoDupJson` (rejecting UTF-8 BOM, raw/decoded `\u0000`, duplicate keys at any depth, depth `> 64`, non-finite floats, binary values, and normalizing `-0.0 -> +0.0`).
   - Upgrade `SET_WORLD_SNAPSHOT` with two strictly separated paths (fail-closed — zero mutation of `current_world_`, `freeze_world_ts_`, or sync state on error):
     - **Operational Belief World protection (`part1:927`, `part2:2464`):**
       - Operational (non-teaching) sync carrying `"world_kind": "belief"` marks `belief_world_active = true` (after full validation) and returns legacy ACK.
       - Once `belief_world_active == true` on a daemon instance, ANY teaching-aware `SET_WORLD_SNAPSHOT` is rejected fail-closed (`BELIEF_WORLD_WRITE_FORBIDDEN`).
       - Any teaching-aware request with `"world_kind": "belief"` (or any `world_kind != "sim"`) is rejected fail-closed (`BELIEF_WORLD_WRITE_FORBIDDEN` / `INVALID_PAYLOAD`).
     - **Teaching-aware path** (triggered when payload contains any of `world_id`, `expected_world_id`, `calibration_revision`, `expected_calibration_revision`, `snapshot_sha256`, `expected_snapshot_sha256`, `scene_revision`, `expected_scene_revision`, `teaching_sync`, `clock_domain`, or `world_kind == "sim"`):
       - Parse `raw_utf8` in a single pass with `ParseStrictNoDupJson` at envelope entry (zero double-parse, zero duplicate keys / BOM / NUL / depth `> 64` / `-0.0`), zero-copy `ws_ptr` for `world_snapshot`, closed-schema checks (`HasOnlyAllowedTeachingSyncKeys` + `HasClosedWorldSnapshotKeys` including flat 16-element frame transforms), and fail-closed fast-rejects (`EMPTY_WORLD_OBSTACLES`, `SCENE_REVISION_MISMATCH`, `IsValidSha256Hex`, `SNAPSHOT_HASH_MISMATCH`) BEFORE `WorldSnapshot::FromJsonString(canon_ws, next)` (mandatory before any state commit or ACK).
       - Require valid `world_id` (`contracts::IsSafePerceptionId`), strict positive `calibration_revision >= 1`, `freeze_timestamp` defaulting to `true` (explicit `false` rejected fail-closed), exact one of `world_snapshot` (object) or `world_snapshot_json` (strictly parsed object), strict positive `ts_ns >= 1` & `scene_revision >= 1`, `WorldSnapshot::FromJsonString == OK`, and non-empty `obstacles` (rejects fabricated empty world per §1.c.5).
       - Compute canonical `snapshot_sha256 = ComputeSha256Hex(ws_obj.dump(-1, ' ', false, strict))` (100% byte-for-byte parity with `TeachingWorldSnapshot::snapshot_sha256` & `verified-workcell-b22.json`).
       - Server-side cross-check optional caller expectations (`snapshot_sha256` / `expected_snapshot_sha256` lowercase hex64 exact match; `scene_revision` / `expected_scene_revision` strict positive u64 exact match; `teaching_sync == true`; `clock_domain` in `{"SIMULATION", "MONOTONIC"}`).
       - Commit `current_world_`, latch `freeze_world_ts_ = true`, record `TeachingWorldSyncState`, and return 4-field `WORLD_SNAPSHOT_ACK`: `{"ok": true, "world_id", "scene_revision", "snapshot_sha256", "calibration_revision"}`.
     - **Legacy compatibility path** (no teaching-aware fields): preserves 100% existing behavior (`{"ok": true, "scene_revision": current_world_.SceneRevision()}`, zero fabricated teaching fields, all 10 existing `P` tests untouched).
   - `GET_WORLD_SNAPSHOT`: respects `freeze_world_ts_ = true` (zero `ts_ns` restamp); attaches `world_id`, `calibration_revision`, `snapshot_sha256` when `has_teaching_world == true`, keeping legacy replies byte-for-byte unchanged.
2. **`tests/test_teaching_world_ack.cpp` (4 groups `R3`):**
   - **Unit:** Valid teaching-aware sync (`world_snapshot` object & `world_snapshot_json` string), exact `verified-workcell-b22.json` canonical `snapshot_sha256` (`e148fe7d...d65e455d`) & `-0.0 -> +0.0` parity, server-side cross-check of `expected_snapshot_sha256`/`expected_scene_revision`, zero `ts_ns` restamp across `GET_WORLD_SNAPSHOT` / `LOCATE_WORKPIECE_6D` / `SCAN_EXTRACT_SEAM` / `EXTRACT_CAD_SEAMS` / `ANALYZE_CURVED_GROOVE` / `INSPECT_WELD_BEAD`, Belief World write protection (both `world_kind: "belief"` on teaching sync and overwriting active operational Belief World), empty obstacles rejection, duplicate-key / BOM / `\u0000` / dual-field rejection, failed sync leaves prior world intact, legacy compatibility (`no world_id`/`calibration_revision` fabricated), and out-of-process `robotperception_daemon` E2E.
   - **Property:** Systematic matrix over `(mode, world_id, cal_rev, freeze_ts, obstacles, sha_expect, rev_expect, belief_lock)` verified against an independent oracle (`0` mismatches).
   - **Fuzz (`>= 10,000` iterations):** Deterministic PRNG fuzzing malformed/tampered/duplicate-key/type-confused/belief-overwrite teaching sync requests over live `PerceptionDaemonHost` (`0` crashes, `0` bypasses, `0` state corruption, `0` dead branches).
   - **Timing:** Fast-reject latency across teaching world sync rejection paths (in-process ZMQ loopback fast-reject `p50` / `p99` strictly bounded).

## Verification Plan
- Hygiene: `PerceptionDaemonHost.cpp` diff `<= 160 L`, 100% CRLF, `git diff --cached --check = 0`, `9/9` root code repos `dirty = 0`.
- Build: MSVC 2022 x64 Release `/W4 /WX` `0W/0E` + GCC 14.2 strict (`-std=c++17 -Wall -Wextra -Wpedantic -Werror -fsyntax-only`).
- Tests: `test_teaching_world_ack --gtest_repeat=3`, full Command `P` (`11/11` CTest `--timeout 60 --no-tests=error --output-on-failure`), `LEAKED_DAEMON_PROCS = 0`, `./scripts/gate_local.sh --strict` (`9/9`).
- Independent Dual Read-Only Review: `brand-spec-reviewer` + `brand-code-reviewer` (`2/2 VERDICT: READY`, `0 BLOCKER / 0 MAJOR`).
- Local commit ONLY on `r3/ai-teach-01-sh06c-perception-world-ack` (HOLD merge into root `repo-perception-ai main` pending Human Safety Review `R3 Simulation`).

## Completion Record (`2026-12-16`)
- **Feature Commit:** `df51525632e697361fa3dad9eeef6f9423b0b996` (`df51525`, parent `ac0dc88b23df005ea6fbcb7d8e690e8b630b227a`, tree `e7512d3b7beb4fa91ef3ba74722c5c0491107af2`, branch `r3/ai-teach-01-sh06c-perception-world-ack`, worktree `debug_output/AI-TEACH-01/sh06c-perception-wt`, `WT_POST_DIRTY = 0`).
- **Scope & Hygiene:** Exact 2 files (`src/policy/PerceptionDaemonHost.cpp` `641 L`, `+136/-15 = 151 L <= 160 L`; `tests/test_teaching_world_ack.cpp` `828 L`), 100% CRLF, `GIT_DIFF_CHECK_EXIT = 0`, `9/9` root code repos `dirty = 0`, `9/9` protected checksums `OK`, `LEAKED_DAEMON_PROCS = 0`.
- **Verification (Round-3 Monotonic UTC `05:42–05:46Z`):** GCC 14.2 strict `2/2 PASS`, MSVC 2022 x64 Release `/W4 /WX` `0W/0E` (`52.43 s`), `test_teaching_world_ack --gtest_repeat=3` `rc=0` (`15/15 PASS`, `p50=251.90–366.40 µs < 500 µs`, `p99=412.40–763.40 µs < 2500 µs`, `0` loosened thresholds), Command `P` `10/11 PASS` (`+ 2/3` subtests inside `test_laser_seam_tracker` PASS; pre-existing external-workspace `Robot_controller` SHA-256 drift reproduced identically on base `ac0dc88` in `sh06c_base_laser_repro.log`, waived under user **Option A** & logged at `AI-TEACH-01-SH06C-DEBT-01` in `DEBT.md`), `./scripts/gate_local.sh --strict` `LOCAL_GATE: PASS (9/9)`.
- **Independent Dual Read-Only Review (Round-3 Final):** `2/2 VERDICT: READY` (`0 BLOCKER / 0 MAJOR / 0 MINOR`: `brand-spec-reviewer` `e6e66f5e`, `brand-code-reviewer` `453afebb`).
- **Merge Gate:** **HOLD merge into root `repo-perception-ai main @ ac0dc88` pending Human Safety Review (`R3 Simulation`).** See `docs/plans/AI-TEACH-01-SH06C-checkpoint.md`.

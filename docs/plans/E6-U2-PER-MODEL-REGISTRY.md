# Plan: E6-U2-PER-MODEL-REGISTRY

- **Batch:** `E6-DATA-FLYWHEEL-B10-V4` (Antigravity V4 / `AGENTS.md`)
- **Risk:** `R2` (`repo-perception-ai`, isolated Non-RT Model Registry & Controlled Rollout)
- **Base -> Branch:** `f42a32f0d7ed98f4956cedd37505ea6388d5fd8f` -> `e6/per-model-registry`
- **Worktree:** `debug_output/E6-DATA-FLYWHEEL-B10-V4/u2-per-registry-wt/repo-perception-ai`

## Goal
1. Build **`ModelRegistry` (`model-registry/0.1`)** in `repo-perception-ai` (`0` dependency on `repo-core-kernel`/`repo-hardware` per `ADR-003`):
   - Pure C++17 deterministic FIPS 180-4 **SHA-256** (`ComputeSha256Hex`, zero external crypto libraries).
   - Manages versioned `ModelCard` entries (`model_id`, `model_version`, physical-bounded `PlanarFilletExtractorConfig` params, `manifest_sha256`, `validation_report_sha256`, `safety_regression_passed`, `holdout_rms_mm`, `holdout_intervention_rate`, `lane`: `active`/`canary`/`rolled_back`).
   - Append-only staged persistence `model_registry_rev_NNNNNN.json` (`*.tmp -> rename`, skips orphaned `.tmp`, `0` file deletions).
   - Fail-closed checks: rejects `HASH_MISMATCH` on tampered manifests, rejects `PROMOTE_CANARY` when `safety_regression_passed != true` or missing valid SHA-256 report or missing canary, and supports deterministic `ROLLBACK` to prior active model.
2. Integrate into **`PerceptionDaemonHost`** (`perception-ipc/0.1` backward-compatible):
   - Add RPCs: `GET_MODEL_REGISTRY`, `REGISTER_CANARY_MODEL`, `PROMOTE_CANARY_MODEL`, `ROLLBACK_MODEL`.
   - `SCAN_EXTRACT_SEAM` applies the active (or explicitly requested canary) model parameters within physical bounds, stamps `model_id`, `model_version`, `model_sha256`, and `rollout_lane` into `SeamProposal` & `D9` `ai_predictions.jsonl` (preserving invariant `review_status == "proposal"`).

## Files Allowed (6 files — narrow approved exception, `<= 800` diff lines, `0` CMakeLists edits)
1. `include/robotperception/contracts/PerceptionContracts.hpp` (`< 100` lines)
2. `include/robotperception/policy/ModelRegistry.hpp` (new, `< 100` lines)
3. `src/policy/ModelRegistry.cpp` (new)
4. `include/robotperception/policy/PerceptionDaemonHost.hpp` (`< 100` lines)
5. `src/policy/PerceptionDaemonHost.cpp`
6. `tests/test_model_registry_rollout.cpp` (new, auto-discovered)

## Verification & Done Criteria
- TDD RED logged (`u2_tdd_red.log`).
- Clean MSVC Release build `/W4 /WX`, `3/3` CTest PASS (NIST SHA-256 vectors, staged persistence, tamper `HASH_MISMATCH` fail-closed, unvalidated promote reject, subprocess canary -> promote -> rollback + D9 audit).
- `0` core/hardware leaks, `./scripts/gate_local.sh --strict` PASS, dual read-only review `0 BLOCKER / 0 MAJOR`, re-verify before local commit.

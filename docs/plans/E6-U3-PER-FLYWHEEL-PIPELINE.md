# Plan: E6-U3-PER-FLYWHEEL-PIPELINE

- **Batch:** `E6-DATA-FLYWHEEL-B10-V4` (Antigravity V4 / `AGENTS.md`)
- **Risk:** `R2` (`repo-perception-ai`, Offline Data Flywheel Extractor, Parquet ZSTD Exporter & Holdout Validation Gate)
- **Base -> Branch:** `e6/per-model-registry` -> `e6/per-flywheel-pipeline`
- **Worktree:** `debug_output/E6-DATA-FLYWHEEL-B10-V4/u3-per-flywheel-wt/repo-perception-ai`

## Goal
1. Build offline **`flywheel/dataset_builder.py`** (`F071`, `F072`, `DATA_MODEL.md §3 & §6`, `DATA_COLLECTION_PLAYBOOK.md §2.1 & §7`) using pre-installed `Python 3.13 + numpy + pyarrow + pytest` (`0` new packages, `0` core/hardware deps):
   - Ingest real session directories (`meta.json`, `summary.json`, `joint_states.jsonl` D1, `weld_process.jsonl` D3, `operator_events.jsonl` D7, `ui_events.jsonl` D8, `ai_predictions.jsonl` D9, `safety_events.jsonl` D10).
   - Validate `CLOCK_MONOTONIC` non-decreasing timestamps and cross-stream time-sync (`< 1 ms` skew verification); reject corrupted/non-monotonic/missing-schema inputs fail-closed (`0` source file deletion).
   - Extract intervention episodes (`[-10s, during, +5s]` around `operator_intervention` / `operator_reject` / `jog_override`).
   - Export **Apache Parquet with ZSTD compression** (`joints.parquet`, `weld.parquet`, `interventions.parquet`) and deterministic `dataset_manifest.json` (`dataset-manifest/0.1`, deterministic `70/15/15` split by `session_id` hash, SHA-256 per Parquet artifact).
2. Build offline **`flywheel/model_evaluator.py`** (`F075`):
   - Evaluate candidate seam-extractor parameters vs baseline on independent holdout fixtures + session metrics (`holdout_rms_mm`, `holdout_angle_err_deg`, `intervention_rate`, `review_status == "proposal"` invariant, physical parameter bounds, `0` contract violations).
   - Emit SHA-256-signed `validation_report.json` (`validation-report/0.1`) required by `REGISTER_CANARY_MODEL` / `PROMOTE_CANARY_MODEL` (explicitly stating `SafetyShield` remains final Hard-RT authority).
3. Provide **`flywheel/cli.py`** (`build-dataset`, `evaluate-candidate`) for automated E2E invocation.

## Files Allowed (5 new Python files, `<= 800` diff lines, `0` C++/CMake edits)
1. `flywheel/__init__.py`
2. `flywheel/dataset_builder.py`
3. `flywheel/model_evaluator.py`
4. `flywheel/cli.py`
5. `tests/test_flywheel_pipeline.py`

## Verification & Done Criteria
- TDD RED logged (`u3_tdd_red.log`).
- `pytest` 100% PASS (ZSTD Parquet roundtrip, 10k-row query `< 100 ms` per `M1_ACCEPTANCE E2`, negative non-monotonic/corrupt JSONL, deterministic 70/15/15 split, holdout pass vs regression reject).
- `3/3` CTest regression PASS, `0` core/hardware leaks, `./scripts/gate_local.sh --strict` PASS, dual read-only review `0 BLOCKER / 0 MAJOR`, re-verify before local commit.

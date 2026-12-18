# Checkpoint: E6-U3-PER-FLYWHEEL-PIPELINE

- **Batch:** `E6-DATA-FLYWHEEL-B10-V4` (Antigravity V4 / `AGENTS.md` post-`ORCH-11`)
- **Risk Tier:** `R2` (`repo-perception-ai`, Offline Data Flywheel Extractor, ZSTD Parquet Exporter & Holdout Evaluator)
- **Worktree:** `debug_output/E6-DATA-FLYWHEEL-B10-V4/u3-per-flywheel-wt/repo-perception-ai`
- **Branch -> Commit:** `e6/per-flywheel-pipeline` @ **`254696ab8fc3d70301088670da3eda56aa00989d`**
- **Parent Commit:** `363d97ac6b4613a950891e19cb36fa5f0587ad8c` (`e6/per-model-registry`, `E6-U2`)
- **Status:** **COMMITTED_ISOLATED_VERIFIED** (`dirty=0`, `0` deleted files, `0` C++/CMake edits, `0` root repo edits)

## Scope & Files Changed (5 files, `+782/-0 = 782 <= 800`, 0 new packages)
1. `flywheel/__init__.py` (17 lines)
2. `flywheel/dataset_builder.py` (264 lines) — fail-closed offline ingestion of `meta.json`, `summary.json`, `joint_states.jsonl` (D1), `weld_process.jsonl` (D3), `operator_events.jsonl` (D7), `ui_events.jsonl` (D8), `ai_predictions.jsonl` (D9), `safety_events.jsonl` (D10); strict JSON parser rejecting `NaN`/`Infinity`; streaming bounded line reads; strict `CLOCK_MONOTONIC` & `< 1 ms` cross-stream sync verification; `[-10s, during, +5s]` intervention window extraction; atomic 4-file staged ZSTD Parquet export (`joints.parquet`, `weld.parquet`, `interventions.parquet`) + deterministic 70/15/15 `dataset_manifest.json` with streaming SHA-256 (`0` source deletions, `0` partial artifacts on error).
3. `flywheel/model_evaluator.py` (264 lines) — byte-for-byte cross-language parity with C++ `ModelRegistry::ComputeModelManifestSha256`, `WorldSnapshot.cpp` `IsSafePerceptionId`, `ModelRegistry.cpp` `IsPrintableVersion` & `2.0 mm` RMS cap, and `PlanarFilletSeamExtractor.cpp` (`inlier_ratio >= 0.50`, PCA degeneracy, coordinate & count bounds); emits SHA-256-signed `validation-report/0.1` asserting `review_status == "proposal"` and `safety_shield_authority == "final_hard_rt_gate_unchanged"`.
4. `flywheel/cli.py` (63 lines) — `build-dataset` and `evaluate-candidate` CLI entry points (`rc=0` pass, `rc=2` holdout/regression reject, `rc=1` fail-closed error).
5. `tests/test_flywheel_pipeline.py` (174 lines) — 18 pytest cases covering ZSTD Parquet roundtrip, `< 100 ms` 10k-row PyArrow analytical query, exact `[-10s, +5s]` window exclusion, 70/15/15 split determinism, 15-case fail-closed negative matrix, staged zero-partial-artifact check, cross-language SHA-256 parity, evaluator negatives, and CLI `rc=0/1/2`.

## Verification Evidence
- **TDD RED:** `debug_output/E6-DATA-FLYWHEEL-B10-V4/u3_tdd_red.log` (`ModuleNotFoundError: No module named 'flywheel'`, exit 2).
- **Pytest (Round 2):** `debug_output/E6-DATA-FLYWHEEL-B10-V4/u3_pytest.log` — **`18 passed`** (`8.77 s`, ZSTD roundtrip, `< 100 ms` 10k query via PyArrow + NumPy, `d1_before_count=10000`, `d1_after_count=5000`, all negative & CLI checks PASS).
- **C++ Regression CTest:** `debug_output/E6-DATA-FLYWHEEL-B10-V4/u3_ctest.log` — **`3/3 PASS`** (`0.54 s`, `0` C++/CMake changes verified in `u3_git_status.log`).
- **Budget & Leak Check:** `debug_output/E6-DATA-FLYWHEEL-B10-V4/u3_checks.json` — `5` files, `782 <= 800` lines, `leak_count: 0`, `0` new packages.
- **Strict Local Gate:** `debug_output/E6-DATA-FLYWHEEL-B10-V4/u3_gate_strict.log` — Protected checksums `9/9 PASS`, `repo-contracts 2/2`, `repo-core-kernel 10/10`, `repo-hardware 4/4`, `LOCAL_GATE: PASS`.
- **Dual Read-Only Review (Round 2):**
  - `brand-spec-reviewer` (`9ddccaaa-a796-4f58-8c4f-8fa9afd42e5d`): **PASS** (`0 BLOCKER / 0 MAJOR / 0 MINOR`).
  - `brand-code-reviewer` (`57b24c91-dfe3-419b-823e-331ae9ef6eda`): **PASS** (`0 BLOCKER / 0 MAJOR / 1 MINOR`).

## Explicit Limits & Notes
- `M1_ACCEPTANCE E2` (`< 100 ms` on 10k rows) is verified using pre-installed `pyarrow` + `numpy` per the `0` new packages constraint (DuckDB is not installed/run).
- `PENDING_LINUX_HW` remains unchanged; offline Python tools never bypass Hard-RT `SafetyShield`.

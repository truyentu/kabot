# Checkpoint — `AI-TEACH-01-CS01`

- **Trạng thái:** `COMPLETED_AND_CONSOLIDATED_MAIN` (`R2`, `G2`, `D1-A`, `D2-A`, `2026-12-14`)
- **Last updated:** 2026-12-14
- **Repo & Commits:** `repo-contracts` (`main @ 6be4158` → feature `7416dab` trên `r2/ai-teach-01-cs01-contracts` → `--no-ff` merge **`943d00c`**, `TREE = b1acba1f4a6e15b3312f674308df606bb79177e8`, `TREE_EQUAL = True`)
- **Dual-Loop Codex Tags:**
  - `GPT-6.3-Astra | phase=plan | effort=xhigh | sandbox=read-only | thread=01a27502`
  - `GPT-6.3-Astra | phase=review-r1 | effort=xhigh | sandbox=read-only | thread=01a2750e` (`0 BLOCKER / 2 MAJOR / 3 MINOR` → `CHANGES_REQUIRED`)
  - `GPT-6.3-Astra | phase=review-r2 | effort=xhigh | sandbox=read-only | thread=01a27518` (`0 BLOCKER / 0 MAJOR / 1 MINOR doc` → **`VERDICT: READY`**)

## Files & Diff (`STAGED_TOTAL_DELTA = 786 <= 800`, 100% CRLF, `git diff --cached --check` = 0)
- `[NEW] schemas/common/teaching-types-1.0.schema.json` (`11 L`, SHA-256 `0adfff5a...81d37d2`)
- `[NEW] schemas/world/semantic-world-1.0.schema.json` (`99 L`, SHA-256 `08c74e69...e5aeb33`)
- `[NEW] tests/fixtures/teaching/semantic-world-b22.json` (`40 L`, SHA-256 `0aef4f1e...45466ef`)
- `[NEW] tests/teaching-schema-requirements.txt` (`5 L`: `jsonschema==4.24.0`, `referencing==0.36.2`, `jsonschema-specifications==2025.4.1`, `attrs==25.3.0`, `rpds-py==0.26.0`)
- `[NEW] tests/test_teaching_schemas.py` (`631 L`, 24 test methods, 0 skipped)

## Review Disposition Summary
| Finding | Verified? | Action |
|---|---|---|
| `MAJOR-01` (SE(3) `sum()` compensated summation vs C++ chained `+`) | Confirmed | Fixed `_mul_se3` & dot product to explicit left-to-right IEEE-754 `+`; added both regression vectors |
| `MAJOR-02` (Windows UCRT `_hypot` vs `math.hypot` at 1 ULP) | Counter-evidence (60-digit Decimal) | Kept portable stdlib `math.hypot` (zero OS `ctypes`); documented nested ULP caveat & `WorldSnapshot.cpp` runtime authority |
| `MINOR-01` (3 mutation gaps: `world_kind`, `base`, DOS list) | Confirmed | Added isolated `SIMULATION` non-sim cases, explicit `base` redef regex test, literal 22-entry DOS tuple |
| `MINOR-02` (`10**309` `OverflowError` -> `ValueError`) | Confirmed | Caught `OverflowError` in `_finite_num`; added 3 `10**309` regressions |
| `MINOR-03` (CS01 vs CF01+ boundary docstring) | Confirmed | Documented CS01 conformance scope in `validate_world` docstring |
| `MINOR-R2-01` (`<= 1 ULP` wording on nested `hypot`) | Confirmed | Updated `docs/plans/AI-TEACH-01-CS01.md` to reflect composed nested ULP variance |

## Post-Merge Root Verification (`repo-contracts main @ 943d00c`)
- `cmake --build repo-contracts/build --config Release --parallel 4`: `0W/0E`
- `ctest --test-dir repo-contracts/build -C Release`: **`4/4 PASS`** (`0.21 s`)
- `python -B repo-contracts/tests/test_teaching_schemas.py`: **`24/24 PASS`** (`1.344 s`, `skipped=0`)
- `./scripts/gate_local.sh --strict`: **`LOCAL_GATE: PASS (9/9)`** (`4/4 + 43/43 [30.21 s] + 8/8 [3.31 s]`)
- `9/9` root code repos `dirty = 0`; `0` sửa RT/VLA ABI, `CMakeLists.txt`, 8 sibling repos, 9 protected files; `0` push remote.
- Giữ nguyên `PENDING_LINUX_HW`, `hardware_validated=false`, `live_arc_execution_authorized=false`.

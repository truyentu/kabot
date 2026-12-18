# Plan — `STUDIO-UNIFY-U1-ADR013-DEPRECATE-HMI-STUDIO` (`R1`)

- **Date:** 2026-12-13
- **Risk Tier:** `R1` (architecture decision record + deprecation notice; 0 product C#/C++ edits, 0 file deletions, 0 edits to `ADR-001..012` or 9 sealed files)
- **Decisions:** `D1-A` (freeze `repo-hmi-studio` as `DEPRECATED / ARCHIVED` at SDK `v0.1.3`; active product line uses 2 HMIs + `CROSS_REPO_2UI` on SDK `v0.1.4+`), `D2-A` (0 edits to `E:\DEV_CONTEXT_PROJECTs\Robot_controller`).
- **Targets:**
  1. `repo-docs/decisions/ADR-013-single-studio-two-hmi-product-line.md` (new)
  2. `repo-docs/decisions/README.md` & `repo-docs/00_INDEX.md` (register `ADR-013`)
  3. `repo-hmi-studio` (`docs/deprecate-hmi-studio` at `debug_output/STUDIO-UNIFY/studio-u1-wt` -> `--no-ff` into `repo-hmi-studio main`): add `README.md` marking `DEPRECATED / ARCHIVED — NOT IN ACTIVE PRODUCT LINE`.
- **Verification:** Self-review, `git diff --check`, confirm 0 edits to `ADR-001..012` & 9 sealed files, `TREE_EQUAL = True` on `repo-hmi-studio`, `9/9` root code repos `dirty = 0`.

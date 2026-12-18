# Checkpoint — `STUDIO-UNIFY-U1-ADR013-DEPRECATE-HMI-STUDIO` (`R1`)

- **Date:** 2026-12-13
- **Status:** COMPLETED & MERGED (`D1-A + D2-A`, 0 deletions, 0 edits to `ADR-001..012` / 9 sealed files / `Robot_controller`)
- **Artifacts:**
  - `repo-docs/decisions/ADR-013-single-studio-two-hmi-product-line.md` (new, `Accepted`, supersedes `repo-hmi-studio` & `CROSS_REPO_3UI` in `ADR-007`/`ADR-012`)
  - `repo-docs/decisions/README.md` & `repo-docs/00_INDEX.md` (registered `ADR-013`)
  - `repo-hmi-studio`: `docs/deprecate-hmi-studio @ 18855762` → merged `--no-ff` into `repo-hmi-studio main @ 5c1ad9cd` (`TREE_EQUAL = True`, `dirty = 0`, added `README.md` marking `DEPRECATED / ARCHIVED — NOT IN ACTIVE PRODUCT LINE`, frozen at SDK `v0.1.3`)
- **Verification:** `git diff --cached --check` clean, 0 edits to `ADR-001..012` & 9 sealed files, `9/9` code repos clean (`dirty = 0`), `LIVE_DEMO_REMAINING = 0`.
- **Governance:** Preserves `PENDING_LINUX_HW`, `hardware_validated=false`, `live_arc_execution_authorized=false`.

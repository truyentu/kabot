# Plan: B17-U3-PER-CAD-MESH-SEAM-EXTRACTOR

- **Batch:** `B17-WAVE6-REDUNDANT-QP-CAD-MULTISEAM-ZONES-V4`
- **Last updated:** `2026-11-27`
- **Risk Tier:** `R2` (Non-RT Multi-Body CAD Mesh Seam Extractor & Ray-Cast Torch Accessibility `F060`, `F067`)
- **Target Repo / Branch:** `repo-perception-ai` / `b17/per-cad-mesh-seams` (from `2d71e508610e672d12bd1154b3af9875474a8cf5` -> commit `8e1ea0feb53067eae7593860cfd379e64611999d`) -> merged `--no-ff` into `main` (`af439883f5117d6e81d5c3cd66f2036c7ad913ac`)
- **Status:** `DONE`

## 1. Goal & First-Principles Design
Implement clean-room `CadMeshSeamExtractor` in isolated `repo-perception-ai` (`0` OpenCASCADE, `0` `repo-core-kernel` / `repo-hardware` dependencies):
1. Bounded reader for `cad-mesh-assembly/0.1` JSON and binary/ASCII `.stl` files (rejecting path traversal, DOS device names, non-finite coords, degenerate triangles, or `> 65,536` triangles).
2. Coplanar face clustering + inter-body proximity / intra-body sharp dihedral seam polyline extraction classifying `BUTT`, `FILLET`, `LAP`, `V_GROOVE`, `CORNER`, computing torch bisector / surface normal, and 3D Möller–Trumbore concentric cone ray-casting (`spatial_openness_deg`, `is_accessible`) to detect occluded seams.
3. Enforces `ADR-004` (`review_status == "proposal"` always; never emits `"accepted"`), exposes `EXTRACT_CAD_SEAMS` -> `CAD_SEAM_PROPOSALS` on `PerceptionDaemonHost`, and appends `D9` `ai_predictions.jsonl` (`cad_mesh_seam_extractor_v1` with active/canary provenance).

## 2. Scope Fence
- **Files Allowed (`5` files, `0` edits to `CMakeLists.txt`):**
  1. `include/robotperception/pose_est/CadMeshSeamExtractor.hpp` (`< 90` lines)
  2. `src/pose_est/CadMeshSeamExtractor.cpp` (`<= 350` lines)
  3. `include/robotperception/policy/PerceptionDaemonHost.hpp` (`<= 75 < 100` lines)
  4. `src/policy/PerceptionDaemonHost.cpp` (`<= 495 <= 500` lines)
  5. `tests/test_cad_mesh_seam_extractor.cpp` (`<= 240` lines)
- **Budget:** `PROD_DIFF <= 480 <= 800`, `ALL_DIFF <= 720 <= 800`, `0` deletions.

## 3. Verification Criteria
1. TDD Red (`u3_tdd_red.log`) -> TDD Green (`u3_test_cad_seams.log`: T-fillet + butt + V-groove classification, occluded seam `is_accessible == false` via ray-cast, binary/ASCII `.stl` + path traversal/corrupt fuzz fail-closed, live `EXTRACT_CAD_SEAMS` ZMQ IPC + `D9` provenance).
2. Worktree & post-merge root `6/6` CTest + `18/18` pytest PASS, strict gate `9/9` PASS, dual review `0 BLOCKER / 0 MAJOR`.

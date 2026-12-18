# Plan: B18-U4-APP-PAYLOAD-AUTEXT-AND-BUNDLE

- **Batch:** `B18-WAVE7-SPLINE-MULTIPASS-AUTEXT-V4`
- **Last updated:** `2026-11-27`
- **Risk Tier:** `R3` (Staged Tool Payload Registry `F030`, 4-Mode Safety Fence & KSS §6.17 `AUT EXT` PLC Handshake `F023`, and Tamper-Evident Diagnostic Support Bundle `F055`/`F073`)
- **Target Repo / Branch:** `repo-controller-app` / `b18/app-payload-autext-bundle` (from `8424fe2939b941dadec89db35836e230e4bc13ba`)
- **Status:** `DONE`

## 1. Goal & First-Principles Design
Upgrade `repo-controller-app` to `robotcore_kernel` SDK `0.9.0` and implement `CellSafetyPayloadAndBundle`:
1. `ToolPayloadRegistry`: staged append-only `payload_rev_NNNNNN.json` (`*.tmp -> rename`) per robot model storing per-tool `mass_kg`, `cog_xyz_mm`, `inertia_kgm2`, `rated_payload_kg`, and `load_verified`; evaluates `EvaluateToolPayloadEnvelope` (`SDK 0.9.0`) and fails closed on corrupt registry or overloaded tool.
2. `CellModeAndAutExtEngine`: enforces ISO 10218-1 4-mode interlocks (`MANUAL_T1 <= 250 mm/s` Deadman; `MANUAL_T2` / `AUTO` / `EXT` strictly require safety fence `$USER_SAF == true`) and KSS §6.17 `AUT EXT` PLC handshake (`$MOVE_ENABLE` shipping-1025 block when `check_move_enable`, inverted `$DRIVES_OFF`, `$DRIVES_ON` pulse, `$CONF_MESS` fault ack, `PGNO` Binary/BCD/1-of-n + parity decoding to allowlisted job IDs, and `$EXT_START` rising edge).
3. `SupportBundleExporter`: atomic SHA-256 manifest diagnostic export (`support_info.json`, `cycle_timing.json`, `aut_ext_snapshot.json`, `payload_snapshot.json`, `manifest.json`) preserving `safety_events.jsonl` immutable.

## 2. Scope Fence
- **Files Allowed (`4` files, explicit 1-line `find_package(robotcore_kernel 0.9)` bump in `CMakeLists.txt`):**
  1. `CMakeLists.txt` (`+1/-1`)
  2. `include/robotcontroller/planning/CellSafetyPayloadAndBundle.hpp` (`< 95` lines)
  3. `src/planning/CellSafetyPayloadAndBundle.cpp` (`<= 395` lines)
  4. `tests/test_cell_safety_payload_bundle.cpp` (`<= 260` lines)
- **Budget:** `PROD_DIFF <= 495 <= 800`, `ALL_DIFF <= 760 <= 800`, `0` deletions.

## 3. Verification Criteria
1. TDD Red -> Green (`u4_test_cell_payload_bundle.log`): 4 `R3` suites (Unit, Property, Fuzz `5,000`, Timing `p99 < 150 µs`), worktree `31/31` CTest PASS against relocated SDK `0.9.0`, strict gate PASS, dual review `0 BLOCKER / 0 MAJOR`.

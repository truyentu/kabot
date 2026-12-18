# Plan: B19-U4-APP-LOGBOOK-SUBMIT-AND-CIA402

- **Batch:** `B19-WAVE8-JSPLINE-SUBMIT-LOGBOOK-BEADQA-V4`
- **Last updated:** `2026-11-29`
- **Risk Tier:** `R3` (Structured Logbook, Background Submit `SPS.SUB` & IEC 61800-7 CiA-402 CSP Drive State Machine `F048`/`F051`/`F056`/`F057`)
- **Target Repo / Branch:** `repo-controller-app` / `b19/app-logbook-submit-cia402` (from `9e3a0c50c4667cb11bfd21524a37419db89e017e`)
- **Status:** `DONE`

## 1. Goal & First-Principles Design
1. **Consume Relocated `robotcore_kernel` SDK `0.10.0`:**
   - Bump `find_package(robotcore_kernel 0.10 CONFIG REQUIRED)` (narrow 1-line exception in `repo-controller-app/CMakeLists.txt`).
2. **`StructuredLogbookEngine` (KSS 8.3 §13.1):**
   - `6 × 3` filter matrix (`Status`, `Notification`, `Acknowledgement`, `Wait`, `Dialog`, `Error` × `User`, `Expert`, `Internal`), KSS timestamp `"YYYY-MM-DD HH:MM:SS'mmm"`, staged atomic JSON persistence, bounded overrun ring buffer whose eviction policy **never** evicts `Error` or safety-flagged entries.
3. **`BackgroundSubmitSupervisor` (`SPS.SUB`, KSS 8.3 §11.14.2):**
   - Lifecycle `DESELECTED / RUNNING / STOPPED / ERROR`, bounded cyclic non-motion Boolean/I/O logic rules, strict fail-closed rejection of motion commands or safety-input writes, static `AuditSharedOutputConflicts` detecting `$OUT` pin collisions between robot jobs and Submit rules, and dual-source `RobStopLatch` (first stop mode wins until both Submit and PLC latches release).
4. **`Cia402DriveStateMachine` (IEC 61800-7 CiA-402 CSP `0x6040` ↔ `0x6041`):**
   - Full 8-state FSA (`NOT_READY_TO_SWITCH_ON`, `SWITCH_ON_DISABLED`, `READY_TO_SWITCH_ON`, `SWITCHED_ON`, `OPERATION_ENABLED`, `QUICK_STOP_ACTIVE`, `FAULT_REACTION_ACTIVE`, `FAULT`), mandatory 2-step `0x06 -> 0x07 -> 0x0F` enable sequence, fail-closed rejection of direct `0x0F` jump from `SWITCH_ON_DISABLED` / `READY_TO_SWITCH_ON`, and rising-edge `0x80` fault reset gated on cleared hardware fault pin.

## 2. Scope Fence
- **Files Allowed (`4` files):**
  1. `CMakeLists.txt` (`1`-line bump `0.9 -> 0.10`)
  2. `include/robotcontroller/planning/CellLogbookSubmitAndDrive.hpp` (`< 95` lines)
  3. `src/planning/CellLogbookSubmitAndDrive.cpp` (`<= 500` lines)
  4. `tests/test_logbook_submit_cia402.cpp` (4 `R3` groups: Unit, Property, Fuzz, Timing)
- **Budget:** `PROD_DIFF <= 800`, `ALL_DIFF <= 800`; `0` deletions.

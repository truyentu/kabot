# Checkpoint — `B21-U4R-APP-HYBRID-ORCH-ISR-R3-FIX`

- **Task ID / Scope:** `B21-U4R-APP-HYBRID-ORCH-ISR-R3-FIX` (User-approved `AGENTS.md §5` split `PROD_DIFF <= 550`, `R3`)
- **Repo / Branch:** `repo-controller-app` / `b21/app-hybrid-orch-isr-r3-fix`
- **Base -> Head:** `d173a6ba57d5247ee119174de50611d7d7ec9804` -> `09d93cdaa59df2986d0169b5887dfd22f87cc6c9` (commits: `d97db22`, `ab2ffdc`, `09d93cd`; merged into `b21/app-ipc-v11-modules-r3-fix` @ `c4e8c96` -> `main` @ `3918a27cd35cc6d8fe7a75d2b6262c3a655c2c62`)
- **Files Changed (4, 0 new files):**
  - `include/robotcontroller/exec/HybridBurstOrchestrator.hpp` (`96 < 100` lines, `+10/-4`)
  - `src/exec/BurstPreflightPipeline.cpp` (`373 <= 500` lines, `+173/-46`)
  - `src/exec/HybridBurstOrchestrator.cpp` (`500 <= 500` lines, `+195/-116`)
  - `tests/test_hybrid_burst_orchestrator_isr.cpp` (`1028` lines, `+474/-2`)
- **Product Diff Budget:** `PROD_DIFF = 14 + 219 + 311 = 544 <= 550` (within approved split cap `550/800`)

## Summary of Round-1..3 Review Findings Closed
1. **Round-1 `[B-1]` / `[M-01]` / `[M-04]` / `[M-05]` / `[M-2]` / `[M-3]`:** Deferred PTP BCO return bridge (`PrepareReturnBridge` + `pending_seam_ignite_` holding `arc_enable_cmd_ == false` until `$POS_RET`), Cartesian `LIN` sub-chords + 3D `CIRC` + 6-pattern lateral `Weave` + RTCP workcell-relative FK T1 speed, `<` branch comparator, runtime `ARC_SWITCH`, ISR motion without `BRAKE` cutting arc + settling before preflight, `SatAddNs` & `[0, 86400]` wait bounds.
2. **Round-2 `[R2-B1]` / `[BLOCKER-1]` / `[MAJOR-2]` / `[R2-M1]` / `[MAJOR-1]`:** `#BSTEP` hardware E-stop/drive-fault/`ext_stop_latched_` supervision & `runner_.StepCycle()` check + `EffectiveTool()` TCP; cleared `kSpanFlagInsideSeam` on air return bridge; Pause-on-Bridge preserves `$POS_RET`; no-`BRAKE` ISR captures `pos_ret_` + `SliceRemainingFromPosRet()`; `HasWeldHwFault` pre-checked before every `PublishActiveRecipe(true)`; `IpcResumeJob()` fail-closed at `0%` override & deferred ignite on empty `saved_burst_samples_`; `#ISTEP` `ARC_START` deferred & `#MSTEP`/`#ISTEP` burst-end arc cut before `PAUSED`; multi-burst `scene_ns_` monotonic advancement (`scene_sync_ns_`); P6 FK fail-closed & `P2_VELOCITY_AND_T1` step-budget preservation.
3. **Round-3 `[R3-M1]` / `[R3-M2]` / `[R3-M3]`:** `#BSTEP` blocked in `WAITING_IO` and `FAULTED`; `active_samples_.clear()` on non-ISR burst completion + `!isr_motion_active_ && !burst_tracker_->IsFinished()` guard so no-`BRAKE` ISR during `WAITING_IO` never skips `WAIT FOR $IN`; unified `IsHwOrCellStopped` pre-check in `StartProgram`, `IpcResumeJob`, `StepBackwardHoldLease`, and `StepTick1ms` guaranteeing `0`-tick arc leak under live E-stop / drive fault / `ext_stop_latched_`.

## Verification & Dual Independent Read-Only Review
- **`test_hybrid_burst_orchestrator_isr.exe`:** **`8/8` PASS** (`1431 ms`, MSVC Release `/W4 /WX`, 10,200 fuzz trials).
- **Round-4 Independent Read-Only Dual Review:**
  - `brand-code-reviewer` (`e85e69fa`): **`READY`** (`0 BLOCKER`, `0 MAJOR`, `0 MINOR`).
  - `brand-spec-reviewer` (`c972deb6`): **`READY`** (`0 BLOCKER`, `0 MAJOR`, `3` non-blocking architectural minors tracked in `DEBT.md` `B21-DEBT-01`).
- **Remaining Gates:** `PENDING_LINUX_HW` (Linux `PREEMPT_RT` >=60s & GCC/`gcovr` coverage) and **Human Safety Review (`R3`)** required before production merge or real hardware execution.

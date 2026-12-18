# Plan: B21-U4-APP-HYBRID-ORCH-ISR

- **Trạng thái:** `DONE` (Committed on `b21/app-hybrid-orch-isr` @ `0de9158c27bcf291827077f86f379cacad261b78`)
- **Last updated:** `2026-12-02`
- **Batch:** `B21-HYBRID-BURST-IR-IPC-V11-V4`
- **Risk Tier:** `R3` (Non-RT `HybridBurstOrchestrator`, 6-Stage Whole-Burst Preflight & `KRL_ISR_RESUME` Arc-Kill Unwind)
- **Target Repo / Branch:** `repo-controller-app` / `b21/app-hybrid-orch-isr` (from `b21/app-burst-tracker-bstep`)

## 1. Design & Safety Invariants (`ADR-008`, `02_HYBRID_BURST_IR_EXECUTION.md` §3.1 & §4.1)
1. **Whole-Burst 6-Stage Preflight (`Zero-Motion on Reject`):** Every `MotionBurst` passes `P1` (N-DOF IK / `$EX_AX_IGNORE` / RTCP + `WEAVE_CDIS_SUPPRESSED_EXACT_STOP` + reject weave on `SPLINE`/`RTCP`), `P2` (lookahead/spline velocity + `ToolPayloadRegistry` `[0.25, 1.0]` derating + `MANUAL_T1 <= 250 mm/s`), `P3` (`SPS.SUB` `$OUT` conflict audit), `P4` (`Capsule-OBB` collision sweep), `P5` (`WorkspaceZoneMonitor` `3..11` axes), and `P6` (`SafetyShield` dry-run). Any failure rejects the entire burst with `0` joint motion and reports the offending `SourceSpanPod`.
2. **Strict Separation of `KRL_ISR_RESUME` vs `IPC_RESUME_JOB`:**
   - `INTERRUPT BRAKE`: triggers `STOP 2` brake, latches `$POS_RET`, and if `ArcOn == true` immediately cuts live arc (`0` arc leak, maintains `PostFlow` shield gas with power source locked `false`).
   - `KRL_ISR_RESUME`: unwinds call stack to `INTERRUPT DECL` depth, discards remaining `MotionBurst`, enforces `0` arc leak without false `WELD_UNCLOSED_ARC` fault during `PostFlow`. Without `KRL_ISR_RESUME`, normal ISR return resumes burst from `$POS_RET`.
   - `IPC_RESUME_JOB`: resumes `PAUSED` program; if paused mid-seam, enforces dual gate (`weld_interrupt_acked && (dry_run || seam_overlap_restart_ready)`).

## 2. Scope Fence (`<= 5` files, `PROD_DIFF <= 800`, headers `< 100`, `.cpp <= 500`)
- **Allowed:** `include/robotcontroller/exec/{BurstPreflightPipeline,HybridBurstOrchestrator}.hpp`, `src/exec/{BurstPreflightPipeline,HybridBurstOrchestrator}.cpp`, `tests/test_hybrid_burst_orchestrator_isr.cpp` (Unit/Property/Fuzz/Timing).

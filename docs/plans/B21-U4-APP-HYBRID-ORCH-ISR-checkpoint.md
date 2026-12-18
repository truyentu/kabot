# Checkpoint: B21-U4-APP-HYBRID-ORCH-ISR

- **Trạng thái:** `DONE` (Committed on `b21/app-hybrid-orch-isr` @ `0de9158c27bcf291827077f86f379cacad261b78`, parent `6b840e987e53068bb3754c97a73e1613c7ec3375`)
- **Last updated:** `2026-12-02`
- **Risk Tier:** `R3` (Non-RT `HybridBurstOrchestrator`, 6-Stage Whole-Burst Preflight & `KRL_ISR_RESUME` Arc-Kill Unwind)

## 1. Evidence & Metrics
- **Files Changed:** `5 <= 5` (`4` prod + `1` test; `0` edits to `CMakeLists.txt`, `JobManager.cpp`, `WeldWorkflowCoordinator.cpp`, `40` existing tests, or sibling repos).
- **Product Diff:** `+796 / -0 = 796 <= 800` lines (`BurstPreflightPipeline.hpp = 39 < 100`, `HybridBurstOrchestrator.hpp = 90 < 100`, `BurstPreflightPipeline.cpp = 246 <= 500`, `HybridBurstOrchestrator.cpp = 421 <= 500`).
- **Safety & Execution Invariants (`ADR-008`, `02_HYBRID_BURST_IR_EXECUTION.md` §3.1 & §4.1):**
  - Whole-Burst 6-stage preflight (`P1` N-DOF IK / `$EX_AX_IGNORE` / `CIRC` aux+end / `WEAVE_CDIS_SUPPRESSED_EXACT_STOP` + reject weave on `PTP`/`SPLINE`/`RTCP`, `P2` velocity + payload `[0.25, 1.0]` derating + `MANUAL_T1 <= 250 mm/s` + `<= 32768`-sample anti-DoS cap, `P3` `SPS.SUB` `$OUT` conflict audit, `P4` every-sample `Capsule-OBB` collision sweep, `P5` every-sample `WorkspaceZoneMonitor` `3..11` axes, `P6` `SafetyShield` full-step dry-run): `0` joint motion on reject across all stages including final-sample faults.
  - `INTERRUPT BRAKE` + `KRL_ISR_RESUME` stack unwind: `0` ticks of arc leak (`arc_enable_cmd == false` & `power_source_locked_off == true` from the exact `BRAKE` tick while maintaining `PostFlow` shield gas), `$POS_RET` capture on `STOP 2` settle, `0` false `WELD_UNCLOSED_ARC` fault during `PostFlow`, normal ISR return resuming from `$POS_RET` (or pausing if live seam was cut), `IPC_RESUME_JOB` dual gate (`weld_interrupt_acked && (dry_run || seam_overlap_restart_ready)`), and `WAIT FOR $IN` fault scan `1 ms <= 5 ms`.
- **Verification:** `41/41` CTest PASS (`u4_ctest.log`, `u4_ctest_rerun.log`: Unit, Property, `10,200`-trial Fuzz, Timing), `./scripts/gate_local.sh --strict` PASS (`9/9` checksums, `2/2` contracts, `35/35` core-kernel, `4/4` hardware; `u4_gate_local.log`). Sequential `R3` spec + code review: `0 BLOCKER / 0 MAJOR` (native nested subagent tool unavailable inside worker session; sequential review disclosed per `brand-global.md`). Human Safety Review (`R3`) required prior to real hardware execution (`PENDING_LINUX_HW`).

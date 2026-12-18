# Plan: B21-U3-APP-BURST-TRACKER-BSTEP

- **Trạng thái:** `DONE`
- **Last updated:** `2026-12-02`
- **Batch:** `B21-HYBRID-BURST-IR-IPC-V11-V4`
- **Risk Tier:** `R3` (`3..11`-Axis `BurstStepTrackerN`, `STOP 2` Path Brake & `#BSTEP` `BackwardTraceRingBuffer`)
- **Target Repo / Branch:** `repo-controller-app` / `b21/app-burst-tracker-bstep` (from `b21/app-burst-ir-compilers`)

## 1. Design & Safety Invariants (`ADR-008`, `02_HYBRID_BURST_IR_EXECUTION.md` §3.2 & §4.2)
1. **`BurstStepTrackerN` (`3..11` Axes, `C05 <= 256` Window, `0` Step-Time Heap):** Consumes sliding POD windows (`<= 256` samples), advances monotonic virtual time $\tau(t)$ under `override_pct ∈ [0, 1]`, executes monotonic on-path KUKA `STOP 2` braking, and routes `1 RtCommandV1 / 1 ms` exclusively through `RtCycle` -> `RtSeamCorrector` -> `SafetyShield` (`0` shield bypass).
2. **`BackwardTraceRingBuffer` (`4096` Milestones, `#BSTEP` 5 Safety Invariants):**
   - Permitted strictly in `MANUAL_T1` (`v_tcp <= 250 mm/s`), `arc_is_off == true`, `warning_acknowledged == true`, and active Deadman lease `<= 250 ms` (expiry > `250 ms` halts immediately).
   - Retraces geometry only (`CD = OFF` exact-stop); never mutates/restores `$OUT` or variables.
   - Retracing across relative motion (`flags & 1`, `PTP_REL`/`LIN_REL`) latches `bco_required_for_forward` until explicit BCO selection.
   - Implements `5` silent clears (`PROGRAM_EDIT`, `TOOL_OR_BASE_CHANGE`, `ROBOT_MODEL_CHANGE`, `MODE_TO_AUTO_OR_EXT`, `PROGRAM_RESET`) and `4` KUKA red-arrow states.
3. **Thin `MotionSimRunner` Hook:** Keeps `MotionSimRunner.hpp < 100` lines and `MotionSimRunner.cpp <= 500` lines.

## 2. Scope Fence (`<= 7` files, `PROD_DIFF <= 800`)
- **Allowed:** `include/robotcontroller/exec/{BurstStepTrackerN,BackwardTraceRingBuffer}.hpp`, `src/exec/{BurstStepTrackerN,BackwardTraceRingBuffer}.cpp`, `include/robotcontroller/jobs/MotionSimRunner.hpp`, `src/jobs/MotionSimRunner.cpp`, `tests/test_burst_tracker_and_bstep.cpp` (Unit/Property/Fuzz/Timing).

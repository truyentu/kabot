# Plan: B21-U2-APP-BURST-IR-COMPILERS

- **Trạng thái:** `DONE`
- **Last updated:** `2026-12-02`
- **Batch:** `B21-HYBRID-BURST-IR-IPC-V11-V4`
- **Risk Tier:** `R2` (`burst-ir/1.0` POD & Dual KRL / SkillFlow Frontend Compilers)
- **Target Repo / Branch:** `repo-controller-app` / `b21/app-burst-ir-compilers` (from `b21/app-ipc-router-refactor`)

## 1. Design & Architectural Invariants (`ADR-008`, `02_HYBRID_BURST_IR_EXECUTION.md`)
1. **`SourceSpanPod` (`48B` Fixed POD):** Exact layout `{ module_id(0), line_no(4), col_no(8), dialect(10), flags(11), node_id[36](12) }` enforced by `sizeof(SourceSpanPod) == 48` and `6` `offsetof` `static_assert`s (`Bit 0`: `PTP_REL`/`LIN_REL`, `Bit 1`: `inside_seam`).
2. **Unified `burst-ir/1.0` & Maximal `MotionBurst` Coalescing:** Both `KrlFrontendCompiler` (`.src/.dat` + Nabot `PendelWelding 1.0.3` `ArcStart/ArcSwitch/ArcEnd/Weave`) and `SkillFlowFrontendCompiler` (`skill-flow/1.0` JSON) lower into `BurstProgramIr`, coalescing consecutive motions + `ArcSwitch` + `Weave` + `TRIGGER` into `MOTION_BURST` blocks and splitting at exact-stop barriers (`IO_SYNC_BARRIER`, `WELD_BARRIER`, `PERCEPTION_CALL`, `FLOW_BRANCH`, `INTERRUPT_CONTROL`).
3. **Fail-Closed Validation:** Bounded `max_loop_iterations` required on all loops; `KRL_ISR_RESUME` (`RESUME`) rejected outside ISR subroutines; non-finite coordinates rejected at compile time. Does not claim `M1_ACCEPTANCE` FlatBuffers `F2/F4` closure.

## 2. Scope Fence (`<= 5` files, `PROD_DIFF <= 800`, headers `< 100`, `.cpp <= 500`)
- **Allowed:** `include/robotcontroller/exec/{BurstProgramIr,BurstFrontendCompilers}.hpp`, `src/exec/{KrlFrontendCompiler,SkillFlowFrontendCompiler}.cpp`, `tests/test_burst_ir_compilers.cpp`.
- **Forbidden (`0` edits):** `CMakeLists.txt`, `JobManager.cpp`, `WeldWorkflowCoordinator.cpp`, existing tests, sibling repos.

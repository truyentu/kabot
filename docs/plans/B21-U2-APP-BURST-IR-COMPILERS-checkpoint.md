# Checkpoint: B21-U2-APP-BURST-IR-COMPILERS

- **Trạng thái:** `DONE` (Committed on `b21/app-burst-ir-compilers` @ `ea8af079f90ae850d8925546afcd027e63f552e3`, parent `ffe4f8367b0a08aa0a71535c7f703a5850db286d`)
- **Last updated:** `2026-12-02`
- **Risk Tier:** `R2` (`burst-ir/1.0` POD & Dual KRL / SkillFlow Frontend Compilers)

## 1. Evidence & Metrics
- **Files Changed:** `5 <= 5` (`4` prod + `1` test; `0` edits to `CMakeLists.txt`, `JobManager.cpp`, `WeldWorkflowCoordinator.cpp`, existing tests, or sibling repos).
- **Product Diff:** `+728 / -0 = 728 <= 800` lines (`BurstProgramIr.hpp = 66 < 100`, `BurstFrontendCompilers.hpp = 24 < 100`, `KrlFrontendCompiler.cpp = 408 <= 500`, `SkillFlowFrontendCompiler.cpp = 230 <= 500`).
- **ABI & Semantic Invariants:** `sizeof(SourceSpanPod) == 48`, standard layout, trivially copyable, all `6` `offsetof` `static_assert`s verified; maximal `MotionBurst` coalescing (`ArcSwitch`, `Weave`, `TRIGGER` inside burst; exact-stop barriers split cleanly); KUKA `E6POS` `{A,B,C}` ZYX Euler & `$VEL.CP` `m/s -> mm/s` verified; `RESUME`/`BRAKE` outside ISR rejected (`ILLEGAL_ISR_RESUME`); unbounded `WHILE` rejected (`UNBOUNDED_LOOP`); does not claim `M1_ACCEPTANCE` FlatBuffers `F2/F4` closure.
- **Verification:** `39/39` CTest PASS (`u2_ctest.log`, `u2_ctest_rerun.log`), `./scripts/gate_local.sh --strict` PASS (`u2_gate_local.log`). Sequential spec + code review: `0 BLOCKER / 0 MAJOR`.

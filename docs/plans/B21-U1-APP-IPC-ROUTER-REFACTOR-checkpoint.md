# Checkpoint: B21-U1-APP-IPC-ROUTER-REFACTOR

- **Trạng thái:** `DONE` (Committed on `b21/app-ipc-router-refactor` @ `ffe4f8367b0a08aa0a71535c7f703a5850db286d`, parent `0bcf05fec4fec93fe93ef38f6cd67828091a4dd5`)
- **Last updated:** `2026-12-02`
- **Risk Tier:** `R2` (Pure IPC Router Flattening Refactor — `0` Behavior Change)

## 1. Evidence & Metrics
- **Files Changed:** `19 <= 19` (`18` prod + `1` test; `0` edits to `CMakeLists.txt`, `JobManager.cpp`, `WeldWorkflowCoordinator.cpp`, `37` existing tests, or sibling repos).
- **Product Diff:** `+392 / -392 = 784 <= 800` lines.
- **Line Caps:** All headers `< 100` lines (`ControllerDaemonHost.hpp = 92`, `CellSharedContext.hpp = 44`); all `.cpp <= 500` lines (`IpcDispatcher.cpp = 494`, `ControllerDaemonHost.cpp = 488`, `PositionerRtcpCoordinator.cpp = 488`, `CellSharedContext.cpp = 48`).
- **Structural Invariants:** `friend class` count across `include/robotcontroller/ipc/*.hpp` reduced `6 -> 0`; 5-layer nested `unique_ptr` ownership flattened into `CellSharedContext` + `IIpcCommandModule` two-phase dispatch with re-entrancy guard.
- **Verification:** `38/38` CTest PASS (`u1_ctest.log`, `u1_ctest_rerun.log`), `./scripts/gate_local.sh --strict` PASS (`9/9` checksums, `2/2` contracts, `35/35` core-kernel, `4/4` hardware; `u1_gate_local.log`). Sequential spec + code review: `0 BLOCKER / 0 MAJOR` (native nested subagent tool unavailable inside worker session; sequential review disclosed per `brand-global.md`).

# Checkpoint: E4-U3-APP-WELD-PROCESS

- **Trạng thái:** COMPLETED_ON_BRANCH (`R3` — `PENDING_HUMAN_SAFETY_REVIEW_R3`, giữ `PENDING_LINUX_HW`)
- **Date:** 2026-11-23
- **Repo / Worktree:** `repo-controller-app` tại `debug_output/E4-WELD-B8-V4/u3-app-weld-process-wt/repo-controller-app`
- **Branch / Commit:** `e4/app-weld-process` @ `9745110a14e8de456e0e14eeedecf8476e148e1e` (parent `d416cdc5b0ada07506ed42085dc2afad2bec7631`, `dirty = 0`)

## Phạm vi & Diff (`6` files mới theo ngoại lệ hẹp đã duyệt, `+795 / -0 = 795 <= 800`, `0` sửa `CMakeLists.txt`, `0` xóa file)
1. `include/robotcontroller/welding/WeldProcessTypes.hpp` (`57 < 100` dòng): kiểu dữ liệu sạch `M-WELD` (`WeldRecipe`, `WeaveConfig`, `WeldCommandOutput` requested tách biệt `WeldProcessFeedback` measured mặc định fail-closed `ts_ns=0, gas_pressure_ok=false`, `WeldMotionContext`, `IWeldProcessPort`).
2. `include/robotcontroller/welding/WeldProcessController.hpp` (`51 < 100` dòng): khai báo `ValidateWeldRecipe`, `ValidateWeaveConfig`, `DeriveWeldSpeedScale`, `GenerateWeaveWaypoints`, `SimulatedWeldProcessPort`, `WeldProcessController`.
3. `src/welding/WeldProcessController.cpp` (`259 < 450` dòng): máy trạng thái xác định `IDLE -> PREFLOW -> IGNITING -> ARC_ACTIVE -> CRATER_FILL -> POSTFLOW` + `FAULT_LATCHED`; ngắt hồ quang & khí 1 chu kỳ cho cả 8 mã lỗi (`FEED_HOLD_ABORT`, `ARC_LOSS` ở cả `ARC_ACTIVE` & `CRATER_FILL`, `GAS_LOSS`, `POWER_SOURCE_FAULT`, `STALE_FEEDBACK`, `ARC_IGNITION_TIMEOUT`, `MOTION_SAFETY_FAULT`, `MODE_VIOLATION`); tạo waypoint lắc mỏ `SINUSOIDAL`/`TRIANGULAR` biên pha `0` có khóa trần tốc độ tổng hợp `MANUAL_T1 <= 250 mm/s` và chống tràn `std::hypot`/`llround`.
4. `include/robotcontroller/dataplane/WeldProcessLogger.hpp` (`40 < 100` dòng): khai báo `WeldProcessRecord`, `WeldSessionReport`, `WeldProcessLogger` (`D3` / `F070`).
5. `src/dataplane/WeldProcessLogger.cpp` (`114 < 250` dòng): ghi append-only `weld_process.jsonl` (`weld-d3/0.1`) tách `requested` vs `measured`, khóa `ts_ns` đơn điệu, xuất staged `weld_session_report.json` không ghi đè/không xóa file, đọc JSONL không ném ngoại lệ.
6. `tests/test_weld_process_controller.cpp` (`274 < 350` dòng): đủ 4 nhóm kiểm chứng R3 (Unit, Property `5.000` chu kỳ với `arc_cmd_hits=2386`, `arc_est_hits=2289`, Fuzz `2.000` mẫu, Timing `50.000` chu kỳ `p50=0.100 µs`, `p99=0.100 µs`).

## Bằng chứng kiểm chứng & Subagent Review
- TDD RED (`debug_output/E4-WELD-B8-V4/u3_tdd_red.log`), clean rebuild `/W4 /WX` (`u3_clean_build.log`), `10/10` CTest PASS (`u3_ctest.log`), `0` path leaks / `191` build files (`u3_checks.json`), `./scripts/gate_local.sh --strict` PASS (`u3_gate_strict.log`).
- Dual Read-Only Review Vòng 2: `brand-spec-reviewer` (`33fd6d0d-dfe9-4fa0-bd73-2c98cc398f31`) **VERDICT: PASS** (`0/0/0`) & `brand-code-reviewer` (`2ccd9cbd-67cb-4c67-9cb0-35eb18299f59`) **VERDICT: PASS** (`0/0/0`).

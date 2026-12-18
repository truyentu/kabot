# Checkpoint: B22-U3-APP-8GATE-AUTONOMY

- **Trạng thái:** `MERGED_LOCAL_CONSOLIDATED_MAIN_PENDING_ROUND3_REVIEW_AND_R3_SIGNOFF` (đã qua vòng vá Round-1 `fix2` + hậu kiểm `fix3` + Round-2 `fix4` + hậu kiểm `b22/app-autonomy-r3-fix5` và hợp nhất `--no-ff` vào `repo-controller-app main @ 1ca1671e`)
- **Last updated:** `2026-12-03`
- **Risk Tier:** `R3`
- **Repo / Branches / Commits:**
  - `b22/app-8gate-autonomy` @ `ab066885e39c85d26f7d7bcedc559a507c34681e` (parent `2b3e78f47bd22b7127b6ccc9225c209c19baa436`)
  - `b22/app-autonomy-r3-fix` @ `47866217f29cd2a2c6063a0a2218ed0fbbc7a6e0` → `--no-ff` `cc7578d3`
  - `b22/app-autonomy-r3-fix2` @ `ca4fe58d7285379b9010ba25655fec1d259836c8` (`PROD_DIFF = 378 <= 800`) → `--no-ff` `a517342a`
  - `b22/app-autonomy-r3-fix3` @ `183c36765f8e43867256ee59caff97cbdd4b5900` (`PROD_DIFF = 192 <= 800`) → `--no-ff` `1585faa1`
  - `b22/app-autonomy-r3-fix4` @ `f7c8ba73e591d758fefac705e3e4b7742d071d82` (`PROD_DIFF = 147 <= 800`) → `--no-ff` `30dba691`
  - `b22/app-autonomy-r3-fix5` @ **`349b498f9d6259d1a1828e3632f2e728769f7f46`** (`PROD_DIFF = 49 <= 800`) → `--no-ff` `main` @ **`1ca1671eb8c56e5120df80ffb6b851dbb9858539`** (`dirty=0`)
- **Worktrees preserved:** `u3-app-8gate-autonomy-wt`, `u234-app-autonomy-r3-fix-wt`, `u234-app-autonomy-r3-fix2-wt`, `u234-app-autonomy-r3-fix3-wt`, `u234-app-autonomy-r3-fix4-wt`, `u234-app-autonomy-r3-fix5-wt` under `debug_output/B22-VISION-VLA-TWO-TIER-AUTONOMY-V4/`.

## 1. Files & Ceilings (on consolidated `main @ 1ca1671e`)
- `include/robotcontroller/exec/BoundedAutonomyGateEngine.hpp`: `94` lines (`< 100`)
- `src/exec/BoundedAutonomyGateEngine.cpp`: `499` lines (`<= 500`)
- `tests/test_bounded_autonomy_8gate_r3.cpp`: `1065` lines (R3 4-group safety + 8 adversarial gates + Round-1 `fix2`, `fix3`, Round-2 `fix4` & skeptical `fix5` regressions)
- `U3 orig PROD_DIFF = 539 <= 800`, `FIX2 PROD_DIFF = 378 <= 800`, `FIX3 PROD_DIFF = 192 <= 800`, `FIX4 PROD_DIFF = 147 <= 800`, `FIX5 PROD_DIFF = 49 <= 800`, `0` edits to `CMakeLists.txt`, `0` edits to pre-B22 tests, `0` bypass of `SafetyShield`/E-stop.
- **Round-1 Dual-Review Fix2 (`ca4fe58d`):** bỏ `SeamOffsetGuard`/`SetActiveSeamOffset` và nạp trực tiếp `exec_ir` đã dịch `seam_offset_xyz_mm` & qua G5 (`Spec MAJOR-1 / Code MAJOR-6`); bỏ fallback recipe `5500/20V/165A`, fail-closed khi thiếu resolver và áp trim thực qua `RecipeResolverGuard` cho cả `ARC_SWITCH` (`Code BLOCKER-4`); G5 `run_g5_ir` tiền kiểm đủ cả `isr_subroutines` (`Code BLOCKER-5 / Spec MINOR-1`); fail-closed `MODE_FORBIDDEN` khi `orchestrator.Snapshot().dry_run == true` (`Code MAJOR-7`); thêm `AutonomyCycleStatus::LOG_ERROR` fail-closed trên mọi lỗi ghi `StructuredLogbook`/D9 (`Code MAJOR-8 / Spec MINOR-4`); kiểm `drive_fault_latched` trong `HasHwFault` và `ISR_BRAKING`/`ISR_ACTIVE`/`postflow_gas_active` trong G7.
- **Skeptical Review Fix3 (`183c3676`):** (1) nén bản ghi `StructuredLogbook` `< 512 B` + kiểm mã trả về `Append(...) != OK -> LOG_ERROR` trên cả `ExecuteApprovedCycle` lẫn `AcknowledgeBeadRejectInT1`; (2) đóng lỗ hổng fail-open Gate G6 khi template có hàn mà `ctx.bead_qa_cb == nullptr` (`0` motion); (3) phân loại đúng `StartProgram()` (`MOTION_OR_WELD_FAULT -> G8`, `LOOP_LIMIT_EXCEEDED`/`IO_WAIT_TIMEOUT -> G7`).
- **Round-2 Dual-Review Fix4 (`f7c8ba73`):** (1) `AcknowledgeBeadRejectInT1` nhận `LogbookSaveFn save_logbook_cb`, dựng bản sao tạm `staged = *logbook`, chạy `staged.Append(...)` + `save_logbook_cb(staged)` + `event_logger->LogOperatorEvent(...)` và CHỈ commit `*logbook = std::move(staged)` + hạ `bead_reject_latched_` khi toàn bộ thành công (`MAJOR-1 / MAJOR-R2-1`); (2) `AutonomyExecutionContext::save_logbook_cb` chạy trong `finish()` trước khi kết luận `OK` / tăng `autonomous_passes_` (lỗi ghi trả `LOG_ERROR` không tăng counter; lỗi trên chu kỳ fail nối `|logbook_save_failed`) (`Code MINOR-1 / Spec MINOR-3`); (3) dùng `TruncAscii(out_report.template_sha256, 64u)`, `error_handler_t::replace` + `try/catch` cho `lb_msg.dump()` và `d9.dump()`, kẹp `Round3` trong `[-1e12, 1e12]` (`Code MINOR-2`).
- **Skeptical Review Fix5 (`349b498f`):** (1) `TruncAscii` đổi `"` và `\` sang `_` kèm fallback `<= 512 B` chặn tuyệt đối tràn `StructuredLogbookEngine::Append` do nhân đôi escape JSON; (2) đồng bộ trạng thái `LOG_ERROR` / `|logbook_save_failed` ngay sau khối `StructuredLogbook` TRƯỚC khi ghi `D7`/`D10`/`D9` (dẹp mâu thuẫn `D7`/`D9` báo `OK` và thiếu `D10` khi `save_logbook_cb` lỗi ở Trigger D); (3) xóa sạch `out_delta = {}` khi không hữu hạn trong `ComputeRelativePoseDeltaSe3`.

## 2. Verification Evidence (on consolidated `main @ 1ca1671e`)
- **Build:** MSVC Release `/W4 /WX` `0W/0E`.
- **R3 4-Group Suite (`test_bounded_autonomy_8gate_r3`):** **`PASS` (`19.90 s` solo)** — consecutive multi-part `AUTO` cycles (`3/3`), all 8 adversarial gates (`G1..G8`), `10,500` fuzz samples, Timing (`logbook_p50=29.3 µs < 1000 µs`, `logbook_p95=36.1 µs < 1000 µs`, `max_d9_d10_skew_ns=0`), plus all `fix2`/`fix3`/`fix4` and `fix5` regressions (`7/7` PASS).
- **Review Status:** Round-1 (`ca4fe58d`), `fix3` (`183c3676`), Round-2 `MAJOR-1`/`MINOR-1`/`MINOR-2` (`f7c8ba73`), and skeptical `fix5` (`349b498f`) closed & verified on `1ca1671e`; awaiting parent Round-3 dual read-only verification (`READY`) & Human Safety Review (`R3`) sign-off.

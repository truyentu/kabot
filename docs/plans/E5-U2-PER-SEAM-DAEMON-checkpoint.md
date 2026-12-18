# Checkpoint: E5-U2-PER-SEAM-DAEMON

- **Trạng thái:** COMPLETED_ON_BRANCH (`R2` — giữ `PENDING_LINUX_HW`)
- **Date:** 2026-11-24
- **Repo / Worktree:** `repo-perception-ai` tại `debug_output/E5-PERCEPTION-WORLD-B9-V4/u2-per-seam-wt/repo-perception-ai`
- **Branch / Commit:** `e5/per-seam-daemon` @ `f42a32f0d7ed98f4956cedd37505ea6388d5fd8f` (parent `39b275d425e2927a3d093620d5887076de1ab018`, `dirty = 0`)

## Phạm vi & Diff (`7` files theo ngoại lệ `robotperception_daemon` đã duyệt, `+798 / -1 = 799 <= 800`, `0` xóa file)
1. `CMakeLists.txt` (`63` dòng): đóng gói thực thi độc lập `robotperception_daemon` và ràng buộc phụ thuộc `add_dependencies(${test_name} robotperception_daemon)` + truyền `ROBOTPERCEPTION_DAEMON_EXE`.
2. `include/robotperception/pose_est/PlanarFilletSeamExtractor.hpp` (`25 < 100` dòng): khai báo cấu hình & bộ trích xuất giao tuyến mối hàn góc/phẳng `ExtractPlanarFilletSeam` cùng codec `seam-proposal/0.1` (`F064`).
3. `src/pose_est/PlanarFilletSeamExtractor.cpp` (`235 < 350` dòng): RANSAC 2 mặt phẳng tất định + 3-pass iterative PCA refit có kiểm định trị riêng thứ hai chống suy biến cộng tuyến 1D, giao tuyến $p_{\text{line}}$ & phân giác góc nhị diện `surface_normal_wp`, khóa bất biến `review_status == "proposal"` ở mọi điểm sinh/tuần tự hóa/parse.
4. `include/robotperception/policy/PerceptionDaemonHost.hpp` (`52 < 100` dòng): khai báo dịch vụ `PerceptionDaemonHost` cô lập tiến trình (`F068`).
5. `src/policy/PerceptionDaemonHost.cpp` (`222 < 320` dòng): giao thức ZeroMQ `REP` `perception-ipc/0.1` (`PING`, `GET_WORLD_SNAPSHOT`, `SET_WORLD_SNAPSHOT` kèm `freeze_timestamp`, `SCAN_EXTRACT_SEAM`), rút cạn ZMQ multipart an toàn, kiểm kiểu JSON chặt không throw, staged `ready_file` (`*.tmp -> rename`), và ghi append-only `D9` `ai_predictions.jsonl` (`ai-d9/0.1`) fail-closed `LOG_ERROR`.
6. `apps/robotperception_daemon_main.cpp` (`89 < 120` dòng): CLI Unicode-safe với `SignalGuard` RAII xử lý `SIGINT`/`SIGTERM`/ConsoleCtrl.
7. `tests/test_perception_daemon.cpp` (`164 < 300` dòng): kiểm chứng trích xuất giao tuyến dưới nhiễu + `20%` specular outliers (`< 0.5 mm`, `< 1.0 deg`), từ chối đám mây thưa/đồng phẳng/1D skew/outlier/NaN, subprocess `robotperception_daemon.exe`, multipart/sai kiểu JSON, fuzz 300 gói, `>= 2` bản ghi `ai_predictions.jsonl` đơn điệu `ts_ns`, và fail-closed `LOG_ERROR`.

## Bằng chứng kiểm chứng & Subagent Review
- TDD RED (`debug_output/E5-PERCEPTION-WORLD-B9-V4/u2_tdd_red.log`), clean rebuild `/W4 /WX` (`u2_clean_build.log`), `2/2` CTest PASS (`u2_ctest.log`), `0` core leaks / `11` files (`u2_checks.json`), `./scripts/gate_local.sh --strict` PASS (`u2_gate_strict.log`).
- Dual Read-Only Review (Round 2 sau khi đóng toàn bộ góp ý Round 1 và re-verify): `brand-spec-reviewer` (`0055da65-5b65-4188-9fd4-704435709661`) **VERDICT: PASS** (`0 BLOCKER / 0 MAJOR / 0 MINOR`) & `brand-code-reviewer` (`3d5e664b-d0a0-40b6-96b9-47726999d17c`) **VERDICT: PASS** (`0 BLOCKER / 0 MAJOR / 0 MINOR`).

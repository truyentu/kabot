# Plan: E5-U2-PER-SEAM-DAEMON — Planar/Fillet Seam Extractor, `D9` Logger & Isolated `robotperception_daemon` (`M-PER`, `F064`/`F068`)

Trạng thái: APPROVED_IN_EXECUTION — Batch B9 (`E5-PERCEPTION-WORLD-B9-V4`), Antigravity V4 (`AGENTS.md` sau `ORCH-11`)
Last updated: 2026-11-24

## Scope & Governance
- **Task ID:** `E5-U2-PER-SEAM-DAEMON` (Unit 2/5 của Batch B9 `E5-PERCEPTION-WORLD-B9-V4`)
- **Risk:** `R2` (trích xuất giao tuyến mối hàn góc/phẳng từ point-cloud / laser-2D scan kim loại có nhiễu/outlier, ghi `D9` `ai_predictions.jsonl`, và đóng gói tiến trình độc lập `robotperception_daemon` cô lập sự cố hoàn toàn khỏi controller; bắt buộc `./scripts/gate_local.sh --strict` PASS, zero-core-leak audit PASS, và dual read-only review PASS `0 BLOCKER / 0 MAJOR`).
- **Repo / Parent / Branch:** `repo-perception-ai`, parent = HEAD của `E5-U1` → nhánh `e5/per-seam-daemon` tại `debug_output/E5-PERCEPTION-WORLD-B9-V4/u2-per-seam-wt/repo-perception-ai` (`local_commit: true`, `0` xóa file).
- **Files Allowed (tối đa 7 files theo ngoại lệ hẹp đã duyệt cho `add_executable(robotperception_daemon)` trong `CMakeLists.txt`, tổng diff <= 800 dòng, public header < 100 dòng):**
  1. `CMakeLists.txt` *(thêm `robotperception_daemon` + truyền `ROBOTPERCEPTION_DAEMON_EXE` cho tests)*
  2. `include/robotperception/pose_est/PlanarFilletSeamExtractor.hpp` *(< 100 dòng)*
  3. `src/pose_est/PlanarFilletSeamExtractor.cpp` *(< 350 dòng)*
  4. `include/robotperception/policy/PerceptionDaemonHost.hpp` *(< 100 dòng)*
  5. `src/policy/PerceptionDaemonHost.cpp` *(< 320 dòng)*
  6. `apps/robotperception_daemon_main.cpp` *(< 120 dòng)*
  7. `tests/test_perception_daemon.cpp` *(< 300 dòng, auto-discovered)*
- **Scope OUT:** Không bao giờ xuất `review_status == "accepted"` từ `M-PER` (luôn khóa `"proposal"`); không chạm `repo-core-kernel`, `repo-hardware`, 9 file niêm phong hay 6 repo gốc.

## Verification Plan
1. TDD Red → Green trên `tests/test_perception_daemon.cpp`:
   - Trích xuất giao tuyến 2 mặt phẳng góc chữ T / fillet trên fixture kim loại có nhiễu Gaussian + 20% specular outliers: sai số giao tuyến `< 0.5 mm`, góc hướng `< 1.0 deg`, từ chối đám mây điểm suy biến/đồng phẳng/non-finite/quá ít inliers.
   - Subprocess `robotperception_daemon.exe` qua TCP loopback (`127.0.0.1:0`, staged `ready_file`, `stop_file`, ghi append-only `ai_predictions.jsonl` `ai-d9/0.1`), trả `GET_WORLD_SNAPSHOT` & `SCAN_EXTRACT_SEAM` (`seam-proposal/0.1`, `review_status == "proposal"`), fuzz 300 gói IPC.
2. Clean build `--clean-first` `/W4 /WX`, `2/2` CTest PASS, zero-core-leak audit PASS, `./scripts/gate_local.sh --strict` PASS, dual review PASS trước local commit.

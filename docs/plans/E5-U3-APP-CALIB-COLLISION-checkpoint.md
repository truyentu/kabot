# Checkpoint: E5-U3-APP-CALIB-COLLISION

- **Trạng thái:** COMPLETED_ON_BRANCH (`R3` — `PENDING_HUMAN_SAFETY_REVIEW_R3`, giữ `PENDING_LINUX_HW`)
- **Date:** 2026-11-24
- **Repo / Worktree:** `repo-controller-app` tại `debug_output/E5-PERCEPTION-WORLD-B9-V4/u3-app-calib-wt/repo-controller-app`
- **Branch / Commit:** `e5/app-calib-collision` @ `33e5af5963f2bfe6e7f3f327147fa524ba9218a9` (parent `33e9d86f94278ce4ea5412ccafc998aa580b256d`, `dirty = 0`)

## Phạm vi & Diff (`5` files mới, `+785 / -0 = 785 <= 800`, `0` sửa `CMakeLists.txt`, `0` xóa file)
1. `include/robotcontroller/planning/FrameCalibrationSolver.hpp` (`44 < 100` dòng): khai báo `SolveTcpPivotCalibration`, `SolveWorkpieceFrame3Point` và `FrameCatalogRegistry` (`F027`–`F029`).
2. `src/planning/FrameCalibrationSolver.cpp` (`235 < 340` dòng): giải TCP 4-point+ pivot bằng khử tâm Schur + Jacobi eigensolver $3\times 3$ (khóa số điều kiện $\kappa \le 80$, $\lambda_{\min} > 10^{-3}$, `rms` & `max_err`, không tự động ghi đè `SafetyConfig::tcp_xyz_mm`), giải hệ trục bàn tay phải `SE(3)` 3 điểm (`origin`, `+X`, `+XY`), và lưu trữ append-only staged `frame_registry_rev_NNNNNN.json` (`frame-registry/0.1`, bỏ qua `.tmp`, `0` xóa file).
3. `include/robotcontroller/planning/CollisionPreflightChecker.hpp` (`43 < 100` dòng): khai báo `ParseWorldSnapshotForPlanning`, `SegmentToObbDistanceMm`, `CheckPoseCollisionFree`, `CheckPlansCollisionFree` (`F054`, `F061`).
4. `src/planning/CollisionPreflightChecker.cpp` (`289 < 340` dòng): hậu kiểm đồ thị khung tọa độ & OBB `world-snapshot/0.1`, chuỗi hình nang `Capsule` theo bảng Standard-DH đối chiếu `ComputeForwardKinematics`, khoảng cách giải tích đoạn thẳng–OBB từng đoạn bậc hai 8-breakpoint chống triệt tiêu số học, kiểm độ tươi `SCENE_STALE`, va chạm mặt sàn, tự va chạm khâu không kề và tiền kiểm quỹ đạo 16-substep (giữ `SafetyShield` là chốt chặn Hard-RT duy nhất).
5. `tests/test_calib_and_collision.cpp` (`174 < 300` dòng): đủ 4 nhóm kiểm thử R3 — Unit (TCP `< 0.05 mm`, `< 4` điểm, suy biến song song & trục đơn, residual cao; Workpiece 3 điểm + staged registry; multi-hop frame graph + chu trình + OBB xoay + `allow_workpiece_proximity` + va chạm giữa quỹ đạo), Property (1.000 mẫu bất biến đẳng cự `SE(3)` & đối xứng), Fuzz (1.000 mẫu bytes + `NaN`/`Inf`/`1e160`), Timing (`p50 = 83.9 us`, `p99 = 212.4 us`).

## Bằng chứng kiểm chứng & Subagent Review
- TDD RED (`debug_output/E5-PERCEPTION-WORLD-B9-V4/u3_tdd_red.log`), clean rebuild `/W4 /WX` (`u3_clean_build.log`), `13/13` CTest PASS (`u3_ctest.log`, `u3_timing.log`), `0` core src leaks / `45` files (`u3_checks.json`), `./scripts/gate_local.sh --strict` PASS (`u3_gate_strict.log`).
- Dual Read-Only Review (Round 2 sau khi đóng toàn bộ góp ý Round 1 và re-verify): `brand-spec-reviewer` (`d9fdc0d6-d65b-4dc2-a61f-35db28bba748`) **VERDICT: PASS** (`0 BLOCKER / 0 MAJOR / 0 MINOR`) & `brand-code-reviewer` (`c1799b3a-7d26-49c5-8e63-af3e86797316`) **VERDICT: PASS** (`0 BLOCKER / 0 MAJOR / 0 MINOR`).

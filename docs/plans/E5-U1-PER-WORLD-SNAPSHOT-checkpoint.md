# Checkpoint: E5-U1-PER-WORLD-SNAPSHOT

- **Trạng thái:** COMPLETED_ON_BRANCH (`R2` — giữ `PENDING_LINUX_HW`)
- **Date:** 2026-11-24
- **Repo / Worktree:** `repo-perception-ai` tại `debug_output/E5-PERCEPTION-WORLD-B9-V4/u1-per-world-wt/repo-perception-ai`
- **Branch / Commit:** `e5/per-world-snapshot` @ `39b275d425e2927a3d093620d5887076de1ab018` (base `b37096bbb9fa2d8a4f47edc50a481ccf0501554d`, `dirty = 0`)

## Phạm vi & Diff (`5` files mới theo ngoại lệ bootstrap đã duyệt, `+782 / -0 = 782 <= 800`, `0` xóa file)
1. `CMakeLists.txt` (`53` dòng): khởi tạo CMake C++17 độc lập cho `robotcore_perception` (`/W4 /WX /utf-8`, chỉ dùng `Eigen3`, `nlohmann_json`, `cppzmq` và `GTest`; `0` phụ thuộc `repo-core-kernel`/`repo-hardware` theo `ADR-003`).
2. `include/robotperception/contracts/PerceptionContracts.hpp` (`82 < 100` dòng): khai báo schema `C07` (`world-snapshot/0.1`, `seam-proposal/0.1`, `perception-ipc/0.1`, `ai-d9/0.1`), `PerceptionStatus`, `FrameEdge`, `OrientedBoxObstacle`, `SeamProposal` (mặc định bất biến `review_status = "proposal"`).
3. `include/robotperception/scene_graph/WorldSnapshot.hpp` (`69 < 100` dòng): khai báo `VerifyRigidTransformSE3`, `MultiplySE3`, `TransformPointSE3`, `QuatWxyzToRotation3x3`, `Rotation3x3ToQuatWxyz` và lớp bất biến `WorldSnapshot` (`F066`, `F080`).
4. `src/scene_graph/WorldSnapshot.cpp` (`421 < 450` dòng): kiểm định $SE(3)$ trực chuẩn bàn tay phải ($\det(R)=+1$, $\|T \cdot T^{-1} - I\|_{\max} \le 10^{-6}$), đồ thị khung tọa độ phi chu trình gốc `"base"`, chiếu OBB sang `"base"`, kiểm độ tươi `CLOCK_MONOTONIC`, và tuần tự hóa `world-snapshot/0.1` yêu cầu tường minh `units` (`mm`/`rad`) fail-closed bảo toàn `out`.
5. `tests/test_world_snapshot.cpp` (`157` dòng): kiểm chứng $SE(3)$, chuỗi khung tọa độ 2 bước + tích xoay OBB không giao hoán $R_z(\pi/2) R_x(\pi/2)$, độ tươi, ca âm tính (chu trình, trùng ID, DOS device, thiếu `units`, byte `NUL`), roundtrip BOM và fuzz 500 mẫu.

## Bằng chứng kiểm chứng & Subagent Review
- TDD RED (`debug_output/E5-PERCEPTION-WORLD-B9-V4/u1_tdd_red.log`), clean rebuild `/W4 /WX` (`u1_clean_build.log`), `1/1` CTest PASS (`u1_ctest.log`), `0` core leaks / `116` files (`u1_checks.json`), `./scripts/gate_local.sh --strict` PASS (`u1_gate_strict.log`).
- Dual Read-Only Review: `brand-spec-reviewer` (`d1395410-70dd-4079-926a-fa7fc673d76c`) **VERDICT: PASS** (`0 BLOCKER / 0 MAJOR`) & `brand-code-reviewer` (`e66ab9d0-0bba-42de-89de-a40751f29ca0`) **VERDICT: PASS** (`0 BLOCKER / 0 MAJOR`), đã đóng bổ sung các góp ý minor và re-verify PASS trước commit.

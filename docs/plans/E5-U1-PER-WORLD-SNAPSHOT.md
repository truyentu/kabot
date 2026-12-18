# Plan: E5-U1-PER-WORLD-SNAPSHOT — Bootstrap `repo-perception-ai` & Immutable `WorldSnapshot` (`M-WORLD`, `F066`/`F080`)

Trạng thái: APPROVED_IN_EXECUTION — Batch B9 (`E5-PERCEPTION-WORLD-B9-V4`), Antigravity V4 (`AGENTS.md` sau `ORCH-11`)
Last updated: 2026-11-24

## Scope & Governance
- **Task ID:** `E5-U1-PER-WORLD-SNAPSHOT` (Unit 1/5 của Batch B9 `E5-PERCEPTION-WORLD-B9-V4`)
- **Risk:** `R2` (bootstrap CMake độc lập `repo-perception-ai` không phụ thuộc `repo-core-kernel`/`repo-hardware` theo `ADR-003`, hiện thực hóa `WorldSnapshot` bất biến, đồ thị hệ tọa độ $SE(3)$ trực chuẩn và hợp đồng `world-snapshot/0.1`; bắt buộc `./scripts/gate_local.sh --strict` PASS, zero-core-leak audit PASS, và dual read-only review PASS `0 BLOCKER / 0 MAJOR`).
- **Repo / Parent / Branch:** `repo-perception-ai`, parent `b37096bbb9fa2d8a4f47edc50a481ccf0501554d` (`main`) → nhánh `e5/per-world-snapshot` tại `debug_output/E5-PERCEPTION-WORLD-B9-V4/u1-per-world-wt/repo-perception-ai` (`local_commit: true`, `0` xóa file).
- **Files Allowed (5 files mới theo ngoại lệ bootstrap đã duyệt, tổng diff <= 800 dòng, public header < 100 dòng):**
  1. `CMakeLists.txt` *(C++17, `/W4 /WX /utf-8`, chỉ link `Eigen3` + `nlohmann_json` + `cppzmq` + `GTest`, `0` link `repo-core-kernel`)*
  2. `include/robotperception/contracts/PerceptionContracts.hpp` *(< 100 dòng — schema versions `C07`, `PerceptionStatus`, `FrameEdge`, `OrientedBoxObstacle`, `SeamProposal`)*
  3. `include/robotperception/scene_graph/WorldSnapshot.hpp` *(< 100 dòng — `VerifyRigidTransformSE3`, `WorldSnapshot`, `CheckFreshness`, `ResolveTransformFromBase`, `ResolveObstacleInBase`, JSON roundtrip)*
  4. `src/scene_graph/WorldSnapshot.cpp` *(< 450 dòng)*
  5. `tests/test_world_snapshot.cpp` *(< 300 dòng, auto-discovered)*
- **Scope OUT:** Không chạm `repo-core-kernel`, `repo-hardware`, `repo-contracts`, 9 file niêm phong hay 6 repo gốc; không có quyền điều khiển servo hay override `SafetyShield`.

## Verification Plan
1. TDD Red → Green trên `tests/test_world_snapshot.cpp`:
   - Kiểm chứng `VerifyRigidTransformSE3` ($\det(R)=+1$, $R^T R = I$, $\|T \cdot T^{-1} - I\|_\infty \le 10^{-6}$, từ chối reflection $\det=-1$, shear, scale, `NaN`/`Inf`, $|\vec{t}| > 10^6\text{ mm}$).
   - Đồ thị hệ tọa độ `base -> fixture -> workpiece`, `flange -> camera_optical` (nếu có `base -> flange`), phát hiện chu trình, thiếu parent, trùng `frame_id`, DOS device names.
   - `ResolveObstacleInBase` biến đổi chính xác tâm và quaternion OBB sang khung `"base"`; `CheckFreshness` chặn stale/lùi đồng hồ/`0`.
   - Roundtrip JSON `world-snapshot/0.1`, cấm default ngầm `units`, bảo toàn bất biến `out` khi parse lỗi + fuzz 500 JSON dị dạng.
2. Clean build `--clean-first` `/W4 /WX`, `1/1` CTest PASS, zero-leak audit (`0` tham chiếu `robotcore`/`repo-core-kernel`), `./scripts/gate_local.sh --strict` PASS, dual subagent review PASS trước local commit.

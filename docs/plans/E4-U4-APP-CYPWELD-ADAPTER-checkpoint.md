# Checkpoint: E4-U4-APP-CYPWELD-ADAPTER

- **Trạng thái:** COMPLETED_ON_BRANCH (`R2` — giữ `PENDING_LINUX_HW`)
- **Date:** 2026-11-23
- **Repo / Worktree:** `repo-controller-app` tại `debug_output/E4-WELD-B8-V4/u4-app-cypweld-adapter-wt/repo-controller-app`
- **Branch / Commit:** `e4/app-cypweld-adapter` @ `4af8ef7a2a5c9eac009dc32e7319fb751dfce2f3` (parent `9745110a14e8de456e0e14eeedecf8476e148e1e`, `dirty = 0`)

## Phạm vi & Diff (`3` files mới, `+601 / -0 = 601 <= 800`, `0` sửa `CMakeLists.txt`, `0` xóa file)
1. `include/robotcontroller/adapters/WeldJobAdapter.hpp` (`59 < 100` dòng): khai báo `WeldJobImportStatus`, `WeldProvenanceInfo`, `ConvertedWeldJob` (ghi rõ quy ước chỉ số `segment_weld_active` đối với `JobManager::Progress().current_segment`), `VerifyRigidTransformAndInverse`, `ImportCypWeldJobJson`, `ImportCypWeldJobFile`.
2. `src/adapters/WeldJobAdapter.cpp` (`348 < 350` dòng): anti-corruption importer cho hợp đồng `C3` `weld-job/0.1` (`IPC_CONTRACTS.md §4`, `CYPWELD_INTEGRATION.md §7`); cấm default ngầm cho `units` (`mm/rad/mm_s`), `workpiece_frame` (`frame_id != "base"`, `parent == "base"`, kiểm trực chuẩn $SE(3)$ $\det(R)=+1$ và nghịch đảo $T \cdot T^{-1} = I$), `torch_path.frame_id` tường minh, `orientation.format == "xyzw"` chuẩn hóa sang `wxyz` trong `"base"`, từ chối mọi seam `review_status != "accepted"`, bảo toàn trung thực `validation.ik_checked` mà không bao giờ bỏ qua preflight của `JobManager`, khóa UTF-8/NUL & trần `1 MiB` không ném ngoại lệ.
3. `tests/test_cypweld_adapter.cpp` (`194 < 260` dòng): kiểm chứng golden `weld-job/0.1` (cả thẳng & lắc mỏ `SINUSOIDAL`) đi trọn qua `JobManager::LoadAndPreflightJob` (`PieperIK` + 16-substep `SafetyShield`), chặn pose ngoài tầm với dù `ik_checked=true`, 17 ca âm tính fail-closed + reset nguyên tử `out_job`, và fuzz `1.000` JSON dị dạng.

## Bằng chứng kiểm chứng & Subagent Review
- TDD RED (`debug_output/E4-WELD-B8-V4/u4_tdd_red.log`), clean rebuild `/W4 /WX` (`u4_clean_build.log`), `11/11` CTest PASS (`u4_ctest.log`), `0` path leaks / `200` build files (`u4_checks.json`), `./scripts/gate_local.sh --strict` PASS (`u4_gate_strict.log`).
- Dual Read-Only Review Vòng 2: `brand-spec-reviewer` (`7de93d98-3b50-458b-b864-98e4589f1663`) **VERDICT: PASS** (`0/0/0`) & `brand-code-reviewer` (`6e584441-a765-4018-80a9-803bcffb36ca`) **VERDICT: PASS** (`0/0/0`).

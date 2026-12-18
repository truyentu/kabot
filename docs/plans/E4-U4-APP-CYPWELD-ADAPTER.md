# Plan: E4-U4-APP-CYPWELD-ADAPTER — Anti-Corruption `weld-job/0.1` Importer (`M-ADAPT` / `F062`)

Trạng thái: APPROVED_IN_EXECUTION — Batch B8 (`E4-WELD-B8-V4`), Antigravity V4 (`AGENTS.md` sau `ORCH-11`)
Last updated: 2026-11-23

## Scope & Governance
- **Task ID:** `E4-U4-APP-CYPWELD-ADAPTER` (Unit 4/6 của Batch B8 `E4-WELD-B8-V4`, thực thi **`M-ADAPT` (`F062`, hợp đồng `C3` `weld-job/0.1`)**)
- **Risk:** `R2` (anti-corruption adapter biên JSON `weld-job/0.1` theo `IPC_CONTRACTS.md §4` & `CYPWELD_INTEGRATION.md §7`; bắt buộc kiểm chứng độc lập transform/units/quaternion/provenance, `./scripts/gate_local.sh --strict` PASS, zero-leak audit PASS, dual review PASS `0 BLOCKER / 0 MAJOR`).
- **Repo / Parent / Branch:** `repo-controller-app`, parent = HEAD của `E4-U3` (`e4/app-weld-process`) → nhánh `e4/app-cypweld-adapter` tại `debug_output/E4-WELD-B8-V4/u4-app-cypweld-adapter-wt/repo-controller-app` (`local_commit: true`, `0` xóa file, `0` sửa `CMakeLists.txt`).
- **Files Allowed (3 files, tổng diff <= 800 dòng, header < 100 dòng, `.cpp` < 500 dòng):**
  1. `include/robotcontroller/adapters/WeldJobAdapter.hpp` *(< 100 dòng — `WeldJobImportStatus`, `WeldProvenanceInfo`, `ConvertedWeldJob`, `ImportCypWeldJobJson`, `ImportCypWeldJobFile`, `VerifyRigidTransformAndInverse`)*
  2. `src/adapters/WeldJobAdapter.cpp` *(< 350 dòng — kiểm tra bắt buộc `schema_version == "weld-job/0.1"`, cấm default ngầm cho `units` `mm/rad/mm_s`, `workpiece_frame` `parent == "base"` với ma trận $SE(3)$ trực giao $\det(R)=+1$ + kiểm nghịch đảo $T \cdot T^{-1} = I$, quaternion `format == "xyzw"` đơn vị đổi sang `wxyz` trong `base`, từ chối mọi seam `review_status != "accepted"`, ánh xạ `torch_path.samples` kèm `approach`/`retract`/`travel_speed_mm_s` & tùy chọn `WeaveConfig` sang `WaypointJob` + cờ phân đoạn hàn `segment_weld_active`)*
  3. `tests/test_cypweld_adapter.cpp` *(< 260 dòng, auto-discovered)*
- **Scope OUT:** Không bao giờ tin cờ `validation.ik_checked` từ CypWeld làm điều kiện bỏ qua preflight của `JobManager`; không kéo OpenCASCADE (`F060` giữ `DEFER`) hay Mach3 postprocessor (`F063` giữ `DEFER`).

## Verification Plan
1. TDD Red → Green trên `tests/test_cypweld_adapter.cpp`:
   - Golden `weld-job/0.1` fixture (non-identity `workpiece_frame` xoay + tịnh tiến, `xyzw` quaternion, `approach` -> `weld` -> `retract`) chuyển sang `WaypointJob` và đi trọn qua `JobManager::LoadAndPreflightJob` (`PieperIK` + 16 điểm `SafetyShield` mỗi đoạn) đạt `PREFLIGHT_OK`.
   - Kiểm tra nghịch đảo transform $T \cdot T^{-1} = I$ (`< 1e-12`), bảo toàn `source_provenance` (`content_hash`, `scan_revision`) & cờ trung thực `upstream_ik_checked == false`.
   - Negative tests fail-closed: thiếu `units`, sai đơn vị (`deg`, `m`), thiếu `orientation.format` hoặc `wxyz` không khai báo, quaternion `0`/không chuẩn hóa, ma trận `workpiece_frame` suy biến/phản xạ ($\det = -1$), seam `review_status == "needs_review"`, `schema_version == "weld-job/0.2"`, pose ngoài tầm với bị `JobManager` từ chối `PREFLIGHT_FAILED`.
   - Fuzz 1.000 JSON payloads dị dạng -> `0` crash, `0` throw lọt biên.
2. Clean build `--clean-first` `/W4 /WX`, `11/11` CTest PASS, `0` leaks, strict gate PASS, dual review PASS trước local commit.

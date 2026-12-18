# Plan — `AI-TEACH-01-SH05` (`R3` — `BurstPreflightPipeline`: Mandatory `SceneRequirement::REQUIRED_VERIFIED_WORLD` Gate)

- **Trạng thái:** `COMPLETED_AND_CONSOLIDATED_MAIN` (Human Safety Review `R3 Simulation` đã ký duyệt & hợp nhất `--no-ff` vào root `repo-controller-app main @ 3bde6d2` [`3bde6d2a4db07eb535dd2672fe3d8a1e404b6d13`], `parents: 2d7a93c + 3387b36`, `TREE_EQUAL = True`, `ROOT_POST_DIRTY = 0`, `2/2` Round-1 `VERDICT: READY` [`f63c872a`, `94b988a4`], hậu kiểm trực tiếp trên root PASS 100%, `2026-12-16`)
- **Last updated:** 2026-12-16
- **Risk Tier:** `R3` (Safety/World Boundary — bắt buộc 4 nhóm test Unit/Property/Fuzz/Timing + V4 dual read-only review `brand-spec-reviewer` & `brand-code-reviewer` + **HOLD merge vào root `main` chờ Human Safety Review `R3 Simulation`**)
- **Repo / Base / Branch / Worktree / Build:**
  - Repo: `repo-controller-app`, base root `main @ 2d7a93c` (`2d7a93c53b0ccf32de84c61f1c24264778dfe72a`)
  - Feature branch: `r3/ai-teach-01-sh05-required-scene`
  - Isolated worktree: `debug_output/AI-TEACH-01/sh05-controller-wt`
  - Isolated build tree: `debug_output/AI-TEACH-01/sh05-build`

## Scope Fence (đúng 3 file theo `part2.md:2457`; `0` sửa `CMakeLists.txt`, `TeachingWorldSnapshot.*`, `ScanToWeldCoordinator.*`, `HybridBurstOrchestrator.*`, `AutonomyTemplateIpcModule.*`, `BoundedAutonomyGateEngine.*`, `SH01–SH04`, 8 sibling repos, 9 file niêm phong)
1. `[MODIFY] include/robotcontroller/exec/BurstPreflightPipeline.hpp` (`< 100 L`, `0 friend class`, `0 <windows.h>`):
   - Include `"robotcontroller/planning/TeachingWorldSnapshot.hpp"` (`0 <windows.h>`, `0 <nlohmann/json.hpp>`).
   - Bổ sung `BurstPreflightStage::WORLD_VALIDATION = 7` (khớp exact token `"WORLD_VALIDATION"` trong `preview-diagnostic-1.0.schema.json`) và `BurstPreflightStatus::WORLD_REJECTED = 10`.
   - Bổ sung `enum class SceneRequirement : uint8_t { LEGACY_OPTIONAL = 0, REQUIRED_VERIFIED_WORLD = 1 };` và `const char* ToString(SceneRequirement req) noexcept;`.
   - Bổ sung cuối `BurstPreflightContext` (bảo toàn 100% aggregate initialization của toàn bộ caller hiện hữu):
     - `SceneRequirement scene_requirement = SceneRequirement::LEGACY_OPTIONAL;`
     - `planning::TeachingWorldHandle verified_world{};`
     - `planning::TeachingWorldRuntimeCheck world_check{};`
   - Bổ sung `planning::TeachingWorldStatus world_status = planning::TeachingWorldStatus::OK;` cuối `BurstPreflightResult`.
2. `[MODIFY] src/exec/BurstPreflightPipeline.cpp` (`<= 250 L`):
   - Cập nhật `ToString(BurstPreflightStage)`, `ToString(BurstPreflightStatus)` và thêm `ToString(SceneRequirement)` an toàn toàn miền `uint8_t`.
   - Triển khai cổng `REQUIRED_VERIFIED_WORLD` fail-closed **TRƯỚC** `BuildBurstWorkcellRuntime` và **TRƯỚC** trajectory generation (`GenerateBurstSamples`):
     1. Reject mọi giá trị `SceneRequirement` không hợp lệ (`!= LEGACY_OPTIONAL && != REQUIRED_VERIFIED_WORLD`) và reject `LEGACY_OPTIONAL` có kèm `verified_world != nullptr` (`INVALID_CONFIG` / `WORLD_VALIDATION` / `"INVALID_SCENE_REQUIREMENT"` — không bao giờ âm thầm bỏ qua va chạm khi caller vô tình làm rơi policy).
     2. Dưới `REQUIRED_VERIFIED_WORLD`: giữ local handle `pinned_world = ctx.verified_world`, gọi `VerifyTeachingWorldHandle(pinned_world, ctx.world_check)` (reject đủ 9 mã `WORLD_*`: `WORLD_REQUIRED`, `WORLD_EMPTY`, `WORLD_STALE`, `WORLD_REVISION_MISMATCH`, `WORLD_PROVENANCE_INVALID`, `WORLD_CLOCK_MISMATCH`, `WORLD_GEOMETRY_MISMATCH`, `WORLD_CALIBRATION_MISMATCH`, `WORLD_REQUIRED_OBJECT_MISSING`; tuyệt đối không nâng `optional_scene` thành verified world).
     3. Reject xung đột `ctx.optional_scene != nullptr && ctx.optional_scene != &pinned_world->collision_view` (`WORLD_GEOMETRY_MISMATCH` / `"conflicting_optional_scene_pointer"`).
     4. Gọi `VerifyTeachingWorldDigestIntegrity(*pinned_world)` bắt mọi đột biến giả mạo snapshot/OBB/JSON/hash (`WORLD_GEOMETRY_MISMATCH` / `"world_digest_integrity_failed"`), không có bypass flag.
     5. Nối `active_scene = &pinned_world->collision_view` và `scene_now_ns = active_scene->ts_ns` xuống Stage P4 (`CheckPoseCollisionFree11` + `dyn_obb` positioner transform) để `SIMULATION` không hết hạn theo thời gian review đồng thời vẫn kiểm đủ OBB/floor/self-collision và `ValidCheckConfig(ctx.col_cfg)`; `MONOTONIC` (`belief`/`static`) đã được kiểm freshness fail-closed trước trajectory generation.
   - Bảo toàn 100% hành vi `LEGACY_OPTIONAL` (`verified_world == nullptr`: dùng `ctx.optional_scene` & `ctx.now_ns` như cũ).
3. `[NEW] tests/test_teaching_required_scene.cpp` (đủ 4 nhóm test `R3`):
   - **Group 1 (Unit):** enum `ToString` toàn miền `0..255` + `static_assert(std::is_aggregate_v<BurstPreflightContext>)`, đủ 9 mã `WORLD_*` + invalid `SceneRequirement` + `LEGACY_OPTIONAL` kèm `verified_world` + conflicting `optional_scene` + tampered `collision_view`/JSON/hash, chứng minh reject **TRƯỚC** trajectory generation (target không với tới `x = 99999 mm`, T1 speed exceeded, invalid weave, out-of-limits `start_q11` vẫn trả `WORLD_*` thay vì lỗi P1/P2 và `samples.empty()`), valid `SIM/SIMULATION` (không hết hạn theo thời gian review dài + phát hiện va chạm thực tế với clamp ở P4), valid `MONOTONIC` (`belief` & `static` + kiểm freshness/rollback), và 100% legacy parity (`LEGACY_OPTIONAL` null scene / valid scene / stale scene).
   - **Group 2 (Property):** `>= 1,000` tổ hợp trạng thái ngẫu nhiên/lưới (`SceneRequirement` × world kinds × clock/freshness × drift pins × mandatory objects × tamper × conflicting `optional_scene`) đối chiếu oracle độc lập (`mismatches == 0`).
   - **Group 3 (Fuzz):** `>= 10,000` đột biến ngẫu nhiên vào `BurstPreflightContext` & `TeachingWorldSnapshot` (0 crash, 0 bypass, mọi reject trả `samples.empty()` và `failed_stage == WORLD_VALIDATION`).
   - **Group 4 (Timing):** `50,000` mẫu/nhánh trên các đường reject tiền-trajectory (`WORLD_REQUIRED`, `WORLD_STALE`, `WORLD_REVISION_MISMATCH`, `WORLD_REQUIRED_OBJECT_MISSING`, `INVALID_SCENE_REQUIREMENT`) xác nhận `p50 < 10 µs`, `p99 < 50 µs`, `mismatches == 0`.

## Verification & Governance Gates
- Diff 2 file sản phẩm `<= 150 L` (`<< 800 L`), `BurstPreflightPipeline.hpp < 100 L` (`0 friend class`, `0 <windows.h>`), `BurstPreflightPipeline.cpp <= 250 L`, 100% CRLF, `git diff --cached --check = 0`.
- MSVC 2022 x64 Release `/W4 /WX` `0W/0E` + GCC 14.2 strict (`-std=c++17 -Wall -Wextra -Wpedantic -Werror -fsyntax-only`) PASS.
- `test_teaching_required_scene --gtest_repeat=3` PASS; CTest `A(test_teaching_required_scene)` + `test_teaching_world_snapshot` + `test_teaching_world_capture` + `AR (7/7)` (`--no-tests=error --timeout 60`) PASS 100%.
- `./scripts/gate_local.sh --strict` (`9/9`) PASS; `sha256sum -c .audit/protected_checksums.sha256 = 9/9 OK`; `9/9` root code repos `dirty = 0`.
- V4 Independent Read-Only Review (`brand-spec-reviewer` + `brand-code-reviewer`) đạt `2/2 VERDICT: READY` (`0 BLOCKER / 0 MAJOR`).
- Local commit CHỈ trên nhánh feature `r3/ai-teach-01-sh05-required-scene`; **HOLD merge vào root `main`** chờ Human Safety Review (`R3 Simulation`).

# Plan — `AI-TEACH-01-SH08` (`R3` — Manifest `skill-template/1.1` & `ApprovedSkillTemplateRegistry` Storage/Execution Isolation, Unit đầu tiên Mốc `M2`)

- **Trạng thái:** `COMPLETED_AND_CONSOLIDATED_MAIN` (đã triển khai theo `D1-A`, `D2-A`, `D3-A`, đạt Round-2 Dual Read-Only Review `2/2 VERDICT: READY` [`0 BLOCKER / 0 MAJOR`], ký duyệt Human Safety Review `R3 Simulation`, hợp nhất `--no-ff` **`3d4fe03` -> root `repo-controller-app main @ b46bd7c`**, và hậu kiểm trực tiếp trên root PASS toàn phần `24/24` MSVC Release `0W/0E`, `30/30` repeat=3, `22/22` CTest `100%`, `LOCAL_GATE: PASS 9/9`, xem `docs/plans/AI-TEACH-01-SH08-checkpoint.md`, `2026-12-17`)
- **Last updated:** 2026-12-17
- **Phân tầng rủi ro:** `R3` (Security Hardening: Manifest `skill-template/1.1`, `TeachingExecutionPins`, tách namespace lưu trữ đĩa và chặn tuyệt đối sử dụng teaching `SIM_ONLY` template trên đường thực thi / freeze truyền thống — bắt buộc đủ 4 nhóm test `R3`, Dual Read-Only Review `2/2 READY`, `./scripts/gate_local.sh --strict`, và Human Safety Review `R3 Simulation` trước merge)
- **Mốc (`docs/plans/AI-TEACH-01-MILESTONES.md`):** Unit đầu tiên của **Mốc `M2`** (`12` units: `SH08..SH13`, `CF08..CF11`) nhằm đặt nền móng manifest `skill-template/1.1` đóng **Blocker B1 — Server-side Approval Transaction** trên mô phỏng (`M0 = PASS`, `M1 = PASS`, `B2/B3/B4 SIM = CLOSED`).

---

## 1. Scope Fence & Invariants
- **Repo / Base:** `repo-controller-app` từ `main @ 74cf32c2daa2a6ef59b6329354f4e96b9f0db9d1` (`74cf32c`).
- **Nhánh / Worktree / Build cô lập:**
  - Branch: `r3/ai-teach-01-sh08-manifest-v11`
  - Worktree: `debug_output/AI-TEACH-01/sh08-controller-wt`
  - Build: `debug_output/AI-TEACH-01/sh08-build`
- **Files Allowed (đúng 4 file theo `D1-A`, `0` sửa `CMakeLists.txt`):**
  1. `[MODIFY] include/robotcontroller/planning/ApprovedSkillTemplateRegistry.hpp` (`<= 99 L < 100 L`, `0 friend`, `0 <windows.h>`, `0 <nlohmann/json.hpp>`)
  2. `[MODIFY] src/planning/ApprovedSkillTemplateRegistry.cpp` (`<= 495 L`)
  3. `[NEW] src/planning/TeachingManifestV11.cpp` (`<= 350 L`, tự động nạp qua `CMake GLOB_RECURSE`)
  4. `[NEW] tests/test_teaching_manifest_v11.cpp` (đủ 4 nhóm `R3`: Unit, Property, Fuzz `>= 10,000`, Timing)
- **Trần & Vệ sinh:** `PRODUCT_DIFF_LINES <= 550 << 800 L`, `100%` CRLF (`bare_lf=0, bare_cr=0`), `git diff --check` sạch, `0` sửa `CMakeLists.txt` / `AutonomyTemplateIpcModule.cpp` / `BoundedAutonomyGateEngine.cpp` / `TeachingEnvelopeVerifier.cpp` / `TeachingArtifactHasher.*` / `TeachingPreviewWorker.*` / 8 sibling repos / 9 file niêm phong, `0` xóa file/worktree, `0` push remote.
- **Scope OUT:** không triển khai `TeachingApprovalTransaction` (`SH09`), durable journal (`SH10`), `TeachingOperationManager` (`CF08`), IPC modules (`CF09–SH13`), hay mở kết nối LLM/HMI; giữ nguyên `PENDING_TWO_ACCOUNT_WIN_FIXTURE`, `PENDING_REMOTE_SMB_FIXTURE`, `PENDING_LINUX_HW`, `hardware_validated=false`, `live_arc_execution_authorized=false`, `services_ready=false`, `capability_enabled=false`.

---

## 2. Khóa Thiết kế (`D1-A`, `D2-A`, `D3-A`)

### `D1-A` — Tách Module `TeachingManifestV11.cpp` (Chống God-File, 4 File trong Scope)
- Toàn bộ logic đặc thù `skill-template/1.1` (validate 23 trường canonical + 7 `TeachingExecutionPins`, serialize compact canonical & record JSON 28 khóa đóng kín, parse nghiêm ngặt qua `CanonicalizeTeachingJsonStrict` + chống duplicate key / BOM / `\0` / unknown key / unsorted-duplicate perception hashes, và `VerifyTeachingRuntimeContext`) nằm trong `src/planning/TeachingManifestV11.cpp` (`<= 350 L`).
- `ApprovedSkillTemplateRegistry.cpp` giữ `<= 495 L`, bảo toàn 100% đường `skill-template/1.0` hiện hữu và ủy quyền nhánh `1.1` sang các hàm nội bộ `detail::*` của `TeachingManifestV11.cpp`.

### `D2-A` — Tái sử dụng `TeachingExecutionPins` (`CF07`) & Chặn Tuyệt đối Đường Legacy
- `#include "robotcontroller/planning/TeachingArtifactHasher.hpp"` + `#include <optional>` trong `ApprovedSkillTemplateRegistry.hpp` (`0` vòng include, giữ `std::is_aggregate_v` C++17).
- Thêm `std::optional<TeachingExecutionPins> teaching_pins{};` (mặc định `std::nullopt`) vào cả `SkillTemplateManifest` và `SkillTemplateContextPin` để `1.0` không bao giờ vô tình mang `execution_backend = "SIM_ONLY"`.
- `skill-template/1.0`:
  - Bắt buộc `!teaching_pins.has_value()`; `BuildCanonicalSkillTemplateJson` & `ComputeSkillTemplateSha256` giữ **100% byte-for-byte & SHA-256 bất biến** so với baseline.
  - `detail::ValidateSkillTemplateManifestFields` giữ thuần `1.0` nên `VerifyTemplateEnvelopeOffline` (`TeachingEnvelopeVerifier.cpp`) tự động từ chối `1.1` mà không cần sửa file ngoài scope.
- `skill-template/1.1`:
  - Bắt buộc `schema_version == kSkillTemplateSchemaV11`, `teaching_pins.has_value()`, đủ 6 SHA-256 hex64 lowercase hợp lệ (`scene_geometry_hash`, `recipe_content_hash`, `robot_package_hash`, `skill_catalog_hash`, `verification_policy_hash`, `calibration_content_hash`), và `execution_backend == "SIM_ONLY"`.
  - Canonical manifest `1.1` gồm đủ 16 khóa `1.0` + 7 khóa mới (`23` khóa sorted RFC 8259) với `"schema":"skill-template/1.1"`; trả chuỗi rỗng / `false` fail-closed khi thiếu hoặc sai bất kỳ pin nào.
- Chặn đường thực thi và freeze truyền thống:
  - `CanExecuteTemplateInMode(rec, mode)`: trả **`false`** với mọi mode (`MANUAL_T1`, `MANUAL_T2`, `AUTO`, `EXT`) nếu `schema_version != kSkillTemplateSchemaV10` hoặc `teaching_pins.has_value()`.
  - `VerifyRuntimeContext(rec, live_ctx, &det)`: trả **`TemplateGateStatus::MODE_FORBIDDEN`** nếu `rec.manifest.schema_version == kSkillTemplateSchemaV11`, hoặc `rec.manifest.teaching_pins.has_value()`, hoặc `live_ctx.teaching_pins.has_value()`.
  - `VerifyAndFreezeTemplate(...)`: trả **`TemplateGateStatus::MODE_FORBIDDEN`** nếu registry ở namespace `TEACHING_SIM_V11` hoặc bản ghi không phải thuần `1.0` (chặn tuyệt đối legacy 2-boolean freeze).
  - `VerifyTeachingRuntimeContext(rec, live_ctx, &det)`: dành riêng cho `skill-template/1.1` `SIM_ONLY`, từ chối `1.0` (`MODE_FORBIDDEN`), kiểm `APPROVED_FROZEN`, `execution_backend == "SIM_ONLY"`, `template_sha256`, `skill_flow_canonical_sha256`, `payload_verified`, toàn bộ base pins và `VerifyTeachingExecutionPinsMatch` (đủ 7 pins).

### `D3-A` — Storage Namespace Isolation & Zero Auto-Upgrade `1.0 -> 1.1`
- Thêm `enum class TemplateStorageNamespace : uint8_t { LEGACY_AUTONOMY_V10 = 0, TEACHING_SIM_V11 = 1 };` trên `ApprovedSkillTemplateRegistry` (mặc định `LEGACY_AUTONOMY_V10`, giữ nguyên 100% tương thích ngược cho mọi caller hiện hữu).
- `LEGACY_AUTONOMY_V10`: lưu tại `<templates_dir>/<template_id>.template.json`; chỉ nhận `1.0`; từ chối `1.1` trong `RegisterDraft`, `VerifyAndFreezeTemplate`, `SaveAtomic`, và `LoadFromDisk` (kể cả file `1.1` hoặc file `1.0` bị chèn thêm khóa pin `1.1` bị chép tay vào thư mục legacy).
- `TEACHING_SIM_V11`: lưu tại `<templates_dir>/teaching_sim_v11/<template_id>.teaching_v11.json`; chỉ nhận `1.1` + `SIM_ONLY`; từ chối tuyệt đối mọi file `1.0` (**`0` auto-upgrade `1.0 -> 1.1`**); parse nghiêm ngặt qua `CanonicalizeTeachingJsonStrict` (chống UTF-8 BOM, raw/decoded `\0`, lone surrogate, duplicate keys, depth `> 64`, non-finite, out-of-range integer) + đóng kín đúng 28 khóa cấp gốc / 6 khóa envelope / 9 khóa limits + kiểm `approved_perception_model_hashes` sorted & unique + kiểm `skill_flow_json` canonical & biên dịch IR + kiểm `template_sha256`.
- Cung cấp pure helpers `SerializeTeachingManifestV11RecordJson` và `ParseTeachingManifestV11RecordJson` (không ghi đĩa, không bypass approval) phục vụ kiểm chứng `SH08` và tái sử dụng trực tiếp trong `SH10` atomic journal.

---

## 3. Kế hoạch Kiểm chứng Bắt buộc (`R3`)
1. **Hygiene:** `ApprovedSkillTemplateRegistry.hpp <= 99 L < 100 L`, `ApprovedSkillTemplateRegistry.cpp <= 495 L`, `TeachingManifestV11.cpp <= 350 L`, `PRODUCT_DIFF_LINES <= 550 << 800 L`, `0 friend`/`<windows.h>`/`<nlohmann/json.hpp>`, `100%` CRLF (`bare_lf=0, bare_cr=0`), `git diff --check` exit 0.
2. **GCC 14.2 Strict:** `-std=c++17 -Wall -Wextra -Wpedantic -Werror -fsyntax-only` trên đủ 3 file `.cpp` (`ApprovedSkillTemplateRegistry.cpp`, `TeachingManifestV11.cpp`, `test_teaching_manifest_v11.cpp`) + `TeachingEnvelopeVerifier.cpp` + `BoundedAutonomyGateEngine.cpp`.
3. **MSVC 2022 x64 Release `/W4 /WX` (`0W/0E`):** dựng trong `debug_output/AI-TEACH-01/sh08-build` (`robotcore_controller`, `robotcontroller_daemon`, `test_teaching_manifest_v11`, `AR 7/7`, teaching suites liên quan).
4. **4 Nhóm Test `R3` (`test_teaching_manifest_v11 --gtest_repeat=3`):**
   - **Group 1 (Unit):** `1.0` golden canonical JSON & exact SHA-256 regression parity; `1.1` 23-key canonical JSON & deterministic SHA-256 + parity tích hợp trực tiếp `CF07 BuildTeachingExecutionPins`; storage namespace isolation hai chiều (`LEGACY_AUTONOMY_V10` ↔ `TEACHING_SIM_V11`, cùng `templates_dir`, không auto-upgrade `1.0 -> 1.1`, cross-file rename reject, legacy directory rejecting `1.1` / injected v1.1 keys); rejection of `1.1` & `SIM_ONLY` trên `CanExecuteTemplateInMode` (mọi mode), `VerifyRuntimeContext`, `VerifyAndFreezeTemplate`, `VerifyTemplateEnvelopeOffline`; `VerifyTeachingRuntimeContext` kiểm từng pin (7/7 `TeachingExecutionPins` + toàn bộ base pins + `payload_verified` + `APPROVED_FROZEN` + tamper); strict disk parser negative suite (BOM, NUL, duplicate key, unknown extra key, unsorted/duplicate perception hashes, non-canonical `skill_flow_json`, float-for-int, `execution_backend != SIM_ONLY`, oversized/empty file, 1-byte tamper, rollback khi `IO_ERROR`).
   - **Group 2 (Property):** Bất biến khóa `1.0` ↔ `1.1`, ma trận vét cạn `2^7 = 128/128` bitmask drift trên `VerifyTeachingRuntimeContext`, và bất biến fail-closed trên mọi `(schema_version × status × mode × has_pins)`.
   - **Group 3 (Fuzz):** `>= 10,000` (`12,000`) ca tất định phủ `ParseTeachingManifestV11RecordJson`, `ComputeSkillTemplateSha256`, `VerifyRuntimeContext`, `VerifyTeachingRuntimeContext`, `CanExecuteTemplateInMode` (`0` crash, `0` throw, `0` bypass).
   - **Group 4 (Timing):** `compute_v11_sha256_us` (`p50 < 200 µs, p99 < 1500 µs`), `verify_teaching_runtime_ctx_us` (`p50 < 250 µs, p99 < 1500 µs`), `parse_v11_record_json_us` (`p50 < 500 µs, p99 < 3000 µs`), `legacy_reject_v11_fast_us` (`p50 < 5 µs, p99 < 50 µs`).
5. **Regression & Strict Gate:** CTest `AR 7/7` + toàn bộ teaching suites liên quan (`22/22`, `LEAKED_DAEMON_PROCS = 0`) + `./scripts/gate_local.sh --strict` (`9/9`).
6. **Independent Dual Read-Only Review:** `brand-spec-reviewer` + `brand-code-reviewer` đạt `2/2 VERDICT: READY` (`0 BLOCKER / 0 MAJOR`), re-verify sau lần sửa cuối, local commit duy nhất trên `r3/ai-teach-01-sh08-manifest-v11` (**HOLD merge** vào root `main`).

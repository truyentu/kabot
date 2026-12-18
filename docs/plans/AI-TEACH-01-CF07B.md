# Plan — `AI-TEACH-01-CF07B` (`R3` — `TeachingPreviewWorker` & `TeachingPreviewArtifact`, Unit cuối Mốc `M1` đóng Blocker B4 trên mô phỏng)

- **Trạng thái:** `APPROVED_IN_PROGRESS` (đã được chủ dự án cấp quyền triển khai trực tiếp trên nhánh/worktree cô lập, `HOLD` merge chờ Human Safety Review `R3 Simulation`, `2026-12-17`)
- **Last updated:** 2026-12-17
- **Phân tầng rủi ro:** `R3` (Isolated Preview Worker, 64-Corner Verification Orchestration, §4.8.1 Pass Invariant & Immutable Artifact/Trace Chunks — bắt buộc 4 nhóm test `R3`, Dual Read-Only Review `2/2 READY`, `./scripts/gate_local.sh --strict`, và Human Safety Review `R3 Simulation` trước merge)
- **Mốc (`docs/plans/AI-TEACH-01-MILESTONES.md`):** Unit cuối cùng của **Mốc `M1`** (`CF07 [8d3baba]` + **`CF07B`**) nhằm khép **Blocker B4 — Isolated Preview Context** trên mô phỏng và xuất mẫu archive `debug_output/AI-TEACH-01/m1_preview_artifact_sample.json`.

---

## 1. Scope Fence & Invariants
- **Repo / Base:** `repo-controller-app` từ `main @ 8d3baba3e925f9bf1eacb1dcf37f1e16a699c20e` (`8d3baba`).
- **Nhánh / Worktree / Build cô lập:**
  - Branch: `r3/ai-teach-01-cf07b-preview-worker`
  - Worktree: `debug_output/AI-TEACH-01/cf07b-controller-wt`
  - Build: `debug_output/AI-TEACH-01/cf07b-build`
- **Files Allowed (đúng 4 file `[NEW]`):**
  1. `[NEW] include/robotcontroller/exec/TeachingPreviewWorker.hpp` (`< 100 L`, `0 friend`, `0 <windows.h>`, `0 <nlohmann/json.hpp>`, compile-time hardware-isolated — chỉ `#include "robotcontroller/planning/TeachingArtifactHasher.hpp"` + C++17 stdlib & forward declarations)
  2. `[NEW] src/exec/TeachingPreviewArtifact.cpp` (`<= 500 L`)
  3. `[NEW] src/exec/TeachingPreviewWorker.cpp` (`<= 500 L`)
  4. `[NEW] tests/test_teaching_preview_worker.cpp` (đủ 4 nhóm `R3`: Unit, Property, Fuzz `>= 10,000`, Timing)
- **Trần & Vệ sinh:** `PRODUCT_DIFF_LINES <= 780 < 800 L`, `100%` CRLF (`bare_lf=0, bare_cr=0`), `0` sửa `CMakeLists.txt` / file hiện hữu / 8 sibling repos / 9 file niêm phong, `0` xóa file/worktree, `0` push remote.
- **Scope OUT:** không sửa `TeachingEnvelopeVerifier.cpp` / `TeachingArtifactHasher.*` / `TeachingPreviewContext.*` / `BurstPreflightPipeline.*` / `ControllerDaemonHost.*`; không mở `SH08–SH13` / `CF08–CF11` / HMI / MCP server; giữ nguyên `PENDING_TWO_ACCOUNT_WIN_FIXTURE`, `PENDING_REMOTE_SMB_FIXTURE`, `PENDING_LINUX_HW`, `hardware_validated=false`, `live_arc_execution_authorized=false`.

---

## 2. Khóa Thiết kế (`D1`–`D3`)

### `D1` — Single Non-RT Worker Thread, Bounded Queue (`PREVIEW_BUSY`), Cooperative Cancel & Never Publish PASS After Cancel
- Mỗi `TeachingPreviewWorker` sở hữu đúng **1** luồng nền Non-RT (`std::thread`, khởi chạy trong constructor, dừng & `join()` idempotent trong `Stop()` và `~TeachingPreviewWorker()`). Không bao giờ tạo worker thứ hai.
- Bounded queue đúng `1` preview/workcell (`kMaxPendingPreviewsPerWorkcell = 1u`): khi có job đang `QUEUED`, `RUNNING` hoặc `CANCELLING`, mọi `SubmitPreview()` mới lập tức trả `TeachingWorkerStatus::PREVIEW_BUSY`.
- Mọi dữ liệu trong `TeachingPreviewRequest` được sở hữu theo value hoặc `std::shared_ptr<const ...>` (0 raw pointer xuyên thread -> 0 UAF).
- `CancelPreview(operation_id)` gắn cờ hủy nguyên tử (`std::atomic<bool>`) kiểm tra hợp tác trước mọi bước pipeline, trước **từng góc `0..63`**, và trước **từng burst**.
- Khóa xuất bản nguyên tử dưới `std::mutex`: ngay cả khi `CancelPreview` đến sau góc `63` nhưng trước lúc publish, worker hủy bỏ hoàn toàn bản `PASS` và chỉ xuất bản `CANCELLED` với `preview_hash == ""`, `sample_count == 0`, `trace_store == nullptr`. Completion callback luôn gọi **ngoài** lock trong `try/catch`.

### `D2` — Khóa Kín §4.8.1 Fail-Closed, Dual Projections, Zero Pre-Draft Fabrication & Bounded Trace Chunk `<= 65536 B`
- `PASS` ⇔ đồng thời thỏa mãn 100% §4.8.1: `preview_hash` hợp lệ 64-hex (`!= ""`), `sample_count > 0`, `64/64` corners `all_clear`, `Shield ACCEPT` (`violation_code == 0`), `collision == CLEAR` + `FULL_TRAJECTORY` + `0 <= min_clearance_mm < 1e9`, `workspace_zones == CLEAR`, `singularity_check_enabled == true`, `T1 <= 250 mm/s`, `ComputeTeachingPreviewHash` khớp và `immutable context pins` khớp cả trước lẫn sau sweep.
- Mọi nhánh `REJECTED` / `ERROR` / `CANCELLED` bắt buộc trả `preview_hash == ""`, `trajectory_digest_sha256 == ""`, `visual_trace_ref == ""`, `sample_count == 0`, `marker_count == 0`, `trace_store == nullptr`.
- Tuyệt đối không bịa `preview-diagnostic/1.0` trước khi có `draft_sha256` hợp lệ (hoặc trên `CANCELLED`): `has_preview_diagnostic = false`, `hmi_diagnostic_json = ""`, `llm_diagnostic_json = ""`.
- Sau khi có `draft_sha256` hợp lệ (cả `PASS` lẫn `REJECTED`/`ERROR`): xuất đồng thời `hmi_diagnostic_json` (`DiagnosticAudience::MACHINE_HMI`) và `llm_diagnostic_json` (`DiagnosticAudience::LLM_PROJECTION`, ép & kiểm chứng cứng `"visual_trace_ref":null`).
- `ReadTeachingPreviewTraceChunk`: xác thực toàn vẹn `artifact_integrity_sha256` + `outcome == PASS` + khớp `expected_preview_hash` + `max_chunk_bytes <= 65536u`, đóng gói thích ứng JSON chuẩn RFC 8259 sorted-key `<= max_chunk_bytes <= 65536 B` kèm `chunk_sha256` và `trajectory_digest_sha256`, kèm `VerifyTeachingTraceChunkIntegrity`.

### `D3` — Mẫu Archive Chốt Mốc `M1` từ Golden Flow `semantic-flow-b22.json`
- Chạy `TeachingPreviewWorker` thật trên golden `semantic-flow-b22.json` (`14c6aff4...`) + `verified-workcell-b22.json` (`cell_b22_sim`, rev 42, calib 7) + `skill-catalog-welding.json` (`656da763...`) + `robot_package_e2_valid.yaml`, xác minh `preview_hash` trùng bit-for-bit với `SH07 VerifyTeachingEnvelopeOffline + CF07 ComputeTeachingPreviewHash`, xuất mẫu Archive tại `debug_output/AI-TEACH-01/m1_preview_artifact_sample.json` và đối kiểm độc lập cả `hmi_diagnostic` lẫn `llm_diagnostic` qua `repo-contracts/tests/test_teaching_schemas.py`.

---

## 3. Kế hoạch Kiểm chứng Bắt buộc (`R3`)
1. **Hygiene & Line Ceilings:** `PRODUCT_DIFF_LINES <= 780 < 800`, `.hpp < 100 L`, `.cpp <= 500 L`, `0 friend`/`<windows.h>`/`<nlohmann/json.hpp>`, `100%` CRLF, `git diff --check` exit 0.
2. **GCC 14.2 Strict (`-std=c++17 -Wall -Wextra -Wpedantic -Werror -fsyntax-only`):** trên `debug_output/AI-TEACH-01/cf07b_header_isolation_check.cpp` (chứng minh `!IsCompleteType` cho toàn bộ 17 kiểu cấm phần cứng/runner/weld/registry/package) + 3 file `.cpp` mới.
3. **MSVC 2022 x64 Release `/W4 /WX` (`0W/0E`):** dựng trong `debug_output/AI-TEACH-01/cf07b-build` (`robotcore_controller`, `robotcontroller_daemon`, `test_teaching_preview_worker`, `AR 7/7`, teaching suites liên quan).
4. **4 Nhóm Test `R3` (`test_teaching_preview_worker --gtest_repeat=3`):**
   - Group 1 (Unit): Golden B22 end-to-end PASS + bit-for-bit SHA-256 parity vs `SH07+CF07`; `PREVIEW_BUSY` queue enforcement; cooperative cancel mid-sweep + rapid race cancel (`0` PASS after cancel); pre-draft reject (0 fabricated diagnostic JSON); collision/zone/T1/pin-mismatch/tampered-context rejects (`preview_hash == ""`, `samples == 0`, dual HMI/LLM JSON); trace chunking pagination `<= 65536 B` + tamper rejection; `Stop()` & destructor clean join.
   - Group 2 (Property): Bất biến §4.8.1 & `VerifyTeachingPreviewArtifactIntegrity` trên toàn bộ biến thể tamper/mismatch (outcome, preview_hash, sample_count, trace_store, corners, visual_trace_ref leak, chunk budget/hash).
   - Group 3 (Fuzz): `>= 10,000` ca tất định (`12,000` đột biến) phủ `SubmitPreview`/`CancelPreview` invalid requests, artifact integrity tamper, và trace chunk boundary/tamper (`0` crash, `0` bypass).
   - Group 4 (Timing): `submit_busy_fast_reject_us`, `verify_artifact_integrity_us`, `read_trace_chunk_us`, `verify_trace_chunk_us`, `full_golden_b22_preview_ms` + cooperative cancel latency `< 1000 ms`.
5. **Cross-Language Schema Verification (`D3`):** chấm `m1_preview_artifact_sample.json` bằng `repo-contracts/tests/test_teaching_schemas.py` (`0` errors, `hmi_diagnostic` PASS, `llm_diagnostic` PASS + `visual_trace_ref=null`, `chunk_0 <= 65536 B` + SHA-256 khớp).
6. **Regression & Strict Gate:** CTest teaching suites liên quan + `AR 7/7` (`LEAKED_DAEMON_PROCS = 0`) + `./scripts/gate_local.sh --strict` (`9/9`).
7. **Independent Dual Read-Only Review:** `brand-spec-reviewer` + `brand-code-reviewer` đạt `2/2 VERDICT: READY` (`0 BLOCKER / 0 MAJOR`), re-verify sau lần sửa cuối, chỉ local commit trên `r3/ai-teach-01-cf07b-preview-worker` (**HOLD merge**).

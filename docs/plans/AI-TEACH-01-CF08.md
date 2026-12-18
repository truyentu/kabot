# Plan — `AI-TEACH-01-CF08` (`R3` — `TeachingOperationManager` & `TeachingOperationTransitions`, Unit 4/12 Mốc `M2`)

- **Trạng thái:** **`COMPLETED_AND_CONSOLIDATED_MAIN`** (đã hoàn tất triển khai theo `D1-A`/`D2-A`/`D3-A`, đạt **Independent Dual Read-Only Review Round-2 `2/2 VERDICT: READY` [`0 BLOCKER / 0 MAJOR`]**, được chủ dự án **ký duyệt Human Safety Review `R3 Simulation`**, hợp nhất `--no-ff` vào root **`repo-controller-app main @ e3a48eddd2cdcdea4f45471e9b74a369865bca0f`** [`parents: 6170c4a + c7c1115`, `TREE_EQUAL = True`, `4/4` SHA-256 trùng khớp, `ROOT_POST_DIRTY = 0`], và hậu kiểm trực tiếp toàn phần trên root PASS `27/27` MSVC Release `/W4 /WX` `0W/0E`, `21/21` `CF08` + `21/21` `SH10` + `27/27` `SH09` repeat=3, `25/25` CTest `100%`, `LOCAL_GATE: PASS 9/9`, `2026-12-17`) — xem `docs/plans/AI-TEACH-01-CF08-checkpoint.md`
- **Last updated:** 2026-12-17
- **Phân tầng rủi ro:** `R3` (Core Operation Lifecycle & Safety Enforcement: máy trạng thái 16 trạng thái `TeachingOperationState`, tách quyền & sở hữu phiên giữa `TEACHING_PROPOSAL_ONLY` và authenticated Machine HMI, tích hợp phần cứng cách ly với `CF04`/`CF06`/`CF07B`/`SH09`/`SH10`, zero-deadlock async `Preview`/`Cancel` với cancel acknowledgment + terminal invariants, ưu tiên tuyệt đối E-stop/safety trên đủ 16 trạng thái, và đối soát khởi động không auto-replay — bắt buộc đủ 4 nhóm test `R3`, Dual Read-Only Review `2/2 VERDICT: READY`, `./scripts/gate_local.sh --strict`, và Human Safety Review `R3 Simulation` trước merge)
- **Mốc (`docs/plans/AI-TEACH-01-MILESTONES.md`):** Unit `4/12` của **Mốc `M2`** (`SH08 @ b46bd7c` ✅ → `SH09 @ 059264e` ✅ → `SH10 @ 6170c4a` ✅ → **`CF08`** → `CF08B`, `CF08C`, `SH11`, `CF09..CF11`, `SH12`, `SH13`).

---

## 1. Scope Fence & Invariants
- **Repo / Base:** `repo-controller-app` từ `main @ 6170c4a3eaadc39cf795f9e7b25106b58dc109f0` (`6170c4a`, root giữ nguyên sạch untouched).
- **Nhánh / Worktree / Build cô lập:**
  - Branch: `r3/ai-teach-01-cf08-operation-lifecycle`
  - Worktree: `debug_output/AI-TEACH-01/cf08-controller-wt`
  - Build: `debug_output/AI-TEACH-01/cf08-build`
- **Files Allowed (đúng 4 file `[NEW]` theo spec §4.9 — `0` sửa file hiện hữu, `0` sửa `CMakeLists.txt`, `0` sửa 8 sibling repos / 9 file niêm phong):**
  1. `[NEW] include/robotcontroller/exec/TeachingOperationManager.hpp` (`< 100 L`, `0 friend`, `0 <windows.h>`, `0 <nlohmann/json.hpp>`, compile-time hardware-isolated: `0` `MotionSimRunner`, `JobManager`, `HybridBurstOrchestrator`, `CellSharedContext`, `IWeldProcessPort`, hardware/I/O ports, mutable frame registry)
  2. `[NEW] src/exec/TeachingOperationTransitions.cpp` (`<= 280 L`, bảng chuyển trạng thái tất định cho đủ 16 `TeachingOperationState`, terminal/cancel/safety/ownership/principal guards)
  3. `[NEW] src/exec/TeachingOperationManager.cpp` (`<= 400 L`, điều phối đủ 7 C08 lifecycle actions tích hợp `CF04`/`CF06`/`CF07B`/`SH09`/`SH10`, zero-deadlock unlocked worker/journal calls, startup journal reconciliation)
  4. `[NEW] tests/test_teaching_operation_lifecycle.cpp` (đủ 4 nhóm `R3`: Unit, Property, Fuzz `>= 10,000`, Timing)
- **Trần & Vệ sinh:** `PRODUCT_DIFF_LINES <= 780 < 800 L`, `.hpp < 100 L`, `100%` CRLF (`bare_lf=0, bare_cr=0`), `git diff --check = 0`, `0` xóa file/worktree, `0` push remote.
- **Scope OUT:** không triển khai `CF08B` (`TeachingIdempotencyStore`), `CF08C` (`TeachingTraceReplay` / `TeachingPoseReverification`), `SH11` (`ControllerDaemonHost` interlock wiring), `CF09–SH13`, không sửa `CMakeLists.txt` hay bất kỳ file nguồn hiện hữu nào; giữ nguyên `Blocker B1 = OPEN`, `PENDING_TWO_ACCOUNT_WIN_FIXTURE`, `PENDING_REMOTE_SMB_FIXTURE`, `PENDING_LINUX_HW`, `hardware_validated=false`, `live_arc_execution_authorized=false`, `services_ready=false`, `capability_enabled=false`.

---

## 2. Khóa Thiết kế (`D1-A`, `D2-A`, `D3-A`)

### `D1-A` — Ranh giới Sạch giữa `CF08` với `CF08B` / `CF08C` / `SH11` & Tích hợp Thực với Lõi Đã Hợp nhất
- Đủ **16 trạng thái** `TeachingOperationState` theo đặc tả (`CREATED`, `VALIDATED`, `PREVIEWING`, `VERIFICATION_FAILED`, `PREVIEW_READY`, `REVIEW_OPEN`, `REJECTED`, `APPROVED_SIM`, `REPLAYING`, `COMPLETED`, `CANCELLING`, `CANCELLED`, `INVALIDATED`, `EXPIRED`, `RECOVERY_REQUIRED`, `FAULTED`), tách bạch hoàn toàn khỏi `SkillTemplateStatus` và `TeachingApprovalState`.
- Đủ **7 C08 lifecycle actions** tích hợp trực tiếp lõi đã hợp nhất:
  1. `CreateOperation`: kiểm principal `TEACHING_PROPOSAL_ONLY` (authenticated), world/catalog immutable hợp lệ, kích thước & UTF-8 không NUL của `raw_semantic_flow_json` (`<= 65536 B`), `idempotency_key` hợp lệ (safe ID), server tự sinh `operation_id` (`op_<seq>_<hex>`, cấm client cung cấp), khóa bất biến draft (`draft_revision = 1`, `execution_backend = "SIM_ONLY"`), **không** tự validate/preview/approve/start.
  2. `ValidateOperation`: kiểm ownership & state `CREATED`, đối chiếu bất biến world/catalog revision, gọi thật `CF04` `ResolveAndLowerSemanticSkillFlow(...)` + `CF06` `ValidateTeachingRestrictedIr(...)`, công bố authoritative `draft_sha256` & chuyển sang `VALIDATED` (nếu fail trả structured error `VALIDATION_FAILED` hoặc lỗi world/schema cụ thể, **không** bịa `preview-diagnostic/1.0` thiếu hash).
  3. `PreviewOperation`: kiểm ownership & state `VALIDATED`, xây dựng `TeachingPreviewRequest` từ `LoweredTeachingProgram` & `TeachingPreviewContextHandle` đã xác thực toàn vẹn, chuyển `VALIDATED -> PREVIEWING` rồi gọi `CF07B` `TeachingPreviewWorker::SubmitPreview` ngoài lock (`PREVIEW_BUSY` rollback an toàn về `VALIDATED` nếu worker đang bận, `0` worker thứ hai).
  4. `BeginApproval` / `CommitApproval` / `RejectApproval`: chỉ cho authenticated Machine HMI (`HMI_PENDANT`/`HMI_KUKA`/`HMI_COBOT`), gọi thật `SH09` `TeachingApprovalTransactionManager` + `SH10` `TeachingTransactionJournal`:
     - `BeginApproval`: `PREVIEW_READY -> REVIEW_OPEN` (trả `one_time_challenge` chỉ trong output của `BeginApproval`, **không** lưu/phát qua `GetState`).
     - `CommitApproval`: `REVIEW_OPEN -> APPROVED_SIM` (chỉ khi `SH09` + `SH10` commit thành công; nếu lỗi persistence/journal → `RECOVERY_REQUIRED`; nếu E-stop/invalidation → `INVALIDATED`; nếu hết hạn → `EXPIRED`).
     - `RejectApproval`: `REVIEW_OPEN -> REJECTED` (hoặc `RECOVERY_REQUIRED` nếu persistence fail-closed).
  5. `StartSimulation`: chỉ cho authenticated Machine HMI, kiểm chặt `APPROVED_SIM`, `VerifyApprovedTeachingExecutionPermission` (`SH09`), `VerifyTeachingPreviewArtifactIntegrity` (`CF07B`), journal ready (`SH10`), pins/world/safety/E-stop (`0` gọi `StartProgram()`/`MotionSimRunner`/`IWeldProcessPort`), chuyển sang `REPLAYING` và gọi hook sạch `ITeachingReplayBackend*` (để `CF08C` gắn `TeachingTraceReplay` + `TeachingPoseReverification` mà không phá `.hpp < 100 L`), kèm `CompleteReplay` / `FailReplay` / `AcknowledgeReplayStopped`.
  6. `GetOperationState`: read-only projection (`TeachingOperationStateView`), lọc quyền theo session/principal, `0` secret (`0` challenge/token/credential/raw trajectory), `draft_sha256` chỉ xuất sau `VALIDATED`, `preview_hash` chỉ xuất sau `PREVIEW_READY`.
  7. `CancelOperation`: trả `cancel_acknowledged = true`, thu hồi approval đang mở/đã duyệt (`OPERATION_CANCELLED`), chuyển thẳng `CANCELLED` cho các trạng thái đồng bộ và `CANCELLING -> CANCELLED` (cooperative stop) cho `PREVIEWING`/`REPLAYING`, chặn tuyệt đối `Cancel` trên terminal state (`INVALID_OPERATION_STATE`).

### `D2-A` — Principal Separation (§1.b.3 & `SH01` Parity), Session Ownership & Bounded Retention
- `TEACHING_PROPOSAL_ONLY`: đúng allowlist §1.b.3 / `SH01` `IsTeachingProposalAllowedCommand` — chỉ `Create`, `Validate` (đúng `owner_session_id`), `Preview` (đúng `owner_session_id`), `GetState` (đúng `owner_session_id`, khác session trả `OPERATION_NOT_ACCESSIBLE`), và `GetDiagnosticProjection` (chỉ `llm_diagnostic_json` có `visual_trace_ref=null`, 0 raw samples); mọi lời gọi `BeginApproval`/`CommitApproval`/`RejectApproval`/`StartSimulation`/`Cancel`/`GetPreviewArtifact` đều trả `AUTHORITY_DENIED`.
- Authenticated Machine HMI (`HMI_PENDANT`/`HMI_KUKA`/`HMI_COBOT`): đúng allowlist §1.b.3 — được `Create`/`Validate`/`Preview`/`GetState`/`GetDiagnosticProjection`/`GetPreviewArtifact` và `BeginApproval`/`CommitApproval`/`RejectApproval`/`StartSimulation`/`Cancel` (bắt buộc xác thực khớp `caller == live` & đủ 18 điều kiện `SH09` + `SH10` trên approval/start); mọi principal chưa xác thực hoặc `STUDIO_READONLY`/`DIAGNOSTIC_READONLY` đều bị chặn fail-closed.
- Không expose `ListAllOperations` cho teaching principal; giới hạn retention `<= 64` operations trong RAM (tuyệt đối không evict operation non-terminal đang hoạt động).

### `D3-A` — Zero-Deadlock Async Concurrency, Cancel Race Safety & E-stop Precedence đủ 16 Trạng thái
- Mọi lời gọi ra ngoài (`TeachingPreviewWorker`, `TeachingApprovalTransactionManager`, `TeachingTransactionJournal`, `ITeachingReplayBackend`) đều thực hiện **ngoài `impl_->mtx`**, triệt tiêu AB-BA deadlock khi `CompletionCallback` của worker chạy đồng thời với `CancelOperation` hoặc `OnSafetyInterlock`.
- Khi ở `CANCELLING` (hoặc đã bị E-stop/invalidated trong khi `PREVIEWING`/`REPLAYING` đang chạy), completion trả về từ worker hoặc replay **tuyệt đối không** được ghi đè sang `PREVIEW_READY` hay `COMPLETED` — luôn hoàn tất về `CANCELLED` hoặc `INVALIDATED`.
- `OnSafetyInterlock` (E-stop / safety fault / lease expiry / daemon restart) kiểm chứng đủ cả 16 trạng thái: mọi active state lập tức vô hiệu hóa approval + yêu cầu dừng worker/replay → `INVALIDATED` (`0` auto-resume khi clear); mọi terminal state & `RECOVERY_REQUIRED` tuyệt đối không chuyển sang active state.
- `ReconcileWithJournal`: khi journal `SH10` chưa `Recover()` hoặc đang `RECOVERY_REQUIRED`/`CORRUPT`, khóa fail-closed mọi mutation (`RECOVERY_REQUIRED`); mọi bản ghi `COMMITTED` từ boot epoch cũ chỉ nạp đối soát read-only ở trạng thái `INVALIDATED`/`EXPIRED` với `auto_replay_authorized = false`.

---

## 3. Kế hoạch Kiểm chứng `R3`
1. **Hygiene & Compile-Time Isolation:** `.hpp < 100 L`, `PRODUCT_DIFF_LINES <= 780 < 800 L`, `100%` CRLF, `0` forbidden tokens, `cf08_header_isolation_check.cpp` SFINAE `!IsComplete`, `git diff --check = 0`.
2. **GCC 14.2 strict (`-std=c++17 -Wall -Wextra -Wpedantic -Werror -fsyntax-only`):** `100% PASS`.
3. **MSVC 2022 x64 Release `/W4 /WX`:** build `27/27` targets `0W/0E` trong `cf08-build`.
4. **4 nhóm test `R3` (`test_teaching_operation_lifecycle --gtest_repeat=3`):**
   - Unit: đủ 7 C08 lifecycle actions E2E với thật `CF04` + `CF06` + `CF07B` + `SH09` + `SH10`, toàn bộ ma trận illegal transition (16×action), `Cancel` acknowledgment & terminal invariants + concurrent cancel-vs-preview-completion race, principal/session ownership + zero-secret `GetState`, `RECOVERY_REQUIRED` / journal reconciliation (0 auto-replay), `OnSafetyInterlock` (E-stop) trên đủ 16 trạng thái (`G5-10` foundation), retention-64 không evict active op, self-aliasing `out_detail`.
   - Property: `>= 512` chuỗi hành động ngẫu nhiên kiểm toàn bộ bất biến chuyển trạng thái (0 illegal transition, 0 escape từ terminal state, 0 `APPROVED_SIM`/`REPLAYING` từ teaching principal, 0 `PREVIEW_READY`/`COMPLETED` sau cancel/E-stop, 0 secret trong `GetState`).
   - Fuzz: `>= 12,000` adversarial inputs/actions (`0` crash / `0` throw / `0` bypass).
   - Timing: đo `Create`, `GetState`, `IllegalTransitionReject`, `CancelSync`, `SafetyInterlockAllStates` (`0` nới ngưỡng).
5. **Regression & Gates:** `test_teaching_approval_atomicity --gtest_repeat=3`, `test_teaching_approval_guards --gtest_repeat=3`, CTest `25/25` (`AR 7/7` + `18` teaching suites, `LEAKED_DAEMON_PROCS = 0`), `./scripts/gate_local.sh --strict` (`9/9`).
6. **Independent Dual Read-Only Review:** `brand-spec-reviewer` + `brand-code-reviewer` đạt **`2/2 VERDICT: READY`** (`0 BLOCKER / 0 MAJOR`), tái kiểm chứng toàn phần sau lần sửa cuối.
7. **1 Local Commit** trên `r3/ai-teach-01-cf08-operation-lifecycle`, **`HOLD` merge** vào root `repo-controller-app main @ 6170c4a` chờ Human Safety Review (`R3 Simulation`).

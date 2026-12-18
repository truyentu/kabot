# Plan — `AI-TEACH-01-SH11` (`R3` — `TeachingSafetyInterlock`, Unit 7/12 Mốc `M2`)

- **Trạng thái:** `COMMITTED_ISOLATED_BRANCH_HOLD_HSR_SIM` (`3242d41ab64191deab3db1f3611ec65f476d296d` trên `r3/ai-teach-01-sh11-safety-interlock` từ `CF08C @ 1c88aa5062556ec3e5a7515bd61f4d9b30156699`; Round-2 Dual Read-Only Review `2/2 VERDICT: READY` [`0 BLOCKER / 0 MAJOR`], toàn bộ kiểm chứng sau sửa cuối `PASS`, **`HOLD` merge vào root `main` chờ Human Safety Review `R3 Simulation`**; HSR `R3 Simulation` cho `CF08C @ 1c88aa5` đã ký duyệt theo Phương án `M1`)
- **Last updated:** 2026-12-18
- **Phân tầng rủi ro:** `R3` (Runtime Safety, Mode, Mastership Lease, Role, HMI Session & Teaching Pipe Disconnect Interlock Coordinator — thu hồi quyền & dừng worker/SIM replay tức thì, khóa mức liên tục khi lỗi/E-stop/non-T1 còn hiệu lực, tuyệt đối `0` auto-resume / `0` auto-replay; bắt buộc đủ 4 nhóm test `R3`, Dual Read-Only Review `2/2 VERDICT: READY`, `./scripts/gate_local.sh --strict 9/9`, và Human Safety Review `R3 Simulation` trước merge vào root `main`)
- **Mốc (`docs/plans/AI-TEACH-01-MILESTONES.md`):** Unit `7/12` của **Mốc `M2`** (`SH08 @ b46bd7c` ✅ → `SH09 @ 059264e` ✅ → `SH10 @ 6170c4a` ✅ → `CF08 @ e3a48ed` ✅ → `CF08B @ 1dac9f1` ✅ → `CF08C @ 1c88aa5` ✅ HSR Approved [M1] → **`SH11`** → `CF09..CF11`, `SH12`, `SH13`).

---

## 1. Scope Fence & Invariants
- **Repo / Base:** `repo-controller-app` tách từ `CF08C` commit `1c88aa5062556ec3e5a7515bd61f4d9b30156699` (parent `main @ 1dac9f17457e2b553e3122c885113c5d50d7b127`; giữ nguyên root working tree untouched).
- **Nhánh / Worktree / Build cô lập:**
  - Branch: `r3/ai-teach-01-sh11-safety-interlock`
  - Worktree: `debug_output/AI-TEACH-01/sh11-controller-wt`
  - Build: `debug_output/AI-TEACH-01/sh11-build`
- **Files Allowed (đúng 7 file, `0` sửa `CMakeLists.txt` / `TeachingBootPolicy.cpp` / `TeachingRestrictedEndpoint` / `ControlAuthorityManager` / `TeachingTraceReplay` / `TeachingPoseReverification` / `TeachingPreviewWorker` / `TeachingApprovalTransaction` / `TeachingOperationTransitions` / `IpcDispatcher` / 8 sibling code repos / 9 file niêm phong):**
  1. `[NEW] include/robotcontroller/exec/TeachingSafetyInterlock.hpp` (`< 100 L`, `0 friend`, `0 <windows.h>`, `0 <nlohmann/json.hpp>`, compile-time hardware-isolated)
  2. `[NEW] src/exec/TeachingSafetyInterlock.cpp` (`<= 370 L < 500 L`, compile-time hardware-isolated)
  3. `[MODIFY] include/robotcontroller/exec/TeachingOperationManager.hpp` (`<= 99 L < 100 L`, `diff <= 8 L`, `0` `#include` mới)
  4. `[MODIFY] src/exec/TeachingOperationManager.cpp` (`<= 498 L < 500 L`, `diff <= 60 L`)
  5. `[MODIFY] include/robotcontroller/ipc/ControllerDaemonHost.hpp` (`<= 99 L < 100 L`, `diff <= 10 L`, `0` `#include` mới)
  6. `[MODIFY] src/ipc/ControllerDaemonHost.cpp` (`<= 648 L`, `diff <= 50 L`)
  7. `[NEW] tests/test_teaching_safety_interlock.cpp` (đủ 4 nhóm `R3`, không tính vào product diff)
- **Trần & Vệ sinh:** `PRODUCT_DIFF_LINES <= 780 < 800 L`, `.hpp < 100 L`, new/`CF08` `.cpp < 500 L`, `100%` CRLF (`bare_lf=0, bare_cr=0`), `git diff --check = 0`, `0` xóa file/worktree, `0` push remote.
- **Scope OUT:** không triển khai `CF09–CF11`, `SH12`, `SH13`; giữ nguyên `TeachingBootSnapshot.services_ready = false` & `capability_enabled = false` tới `SH13`; giữ nguyên `Blocker B1 = OPEN`, `PENDING_TWO_ACCOUNT_WIN_FIXTURE`, `PENDING_REMOTE_SMB_FIXTURE`, `PENDING_LINUX_HW`, `hardware_validated=false`, `live_arc_execution_authorized=false`.

---

## 2. Khóa Thiết kế (`D1-A`, `D2-A`, `D3-A`)

### `D1-A` — Compile-Time Hardware-Isolated `TeachingSafetyInterlock.{hpp,cpp}` & Non-Intrusive Daemon Producer Hook
- Cả `TeachingSafetyInterlock.hpp` (`< 100 L`) lẫn `TeachingSafetyInterlock.cpp` (`<= 370 L`) chỉ phụ thuộc value-snapshot `TeachingSafetySignalSnapshot` và `TeachingOperationManager` / `TeachingInvalidationReason` — hoàn toàn không kéo `MotionSimRunner`, `JobManager`, `IMotionFeedbackPort`, `MailboxFeedbackPort`, `IWeldProcessPort`, `WeldProcessController`, `ControllerDaemonHost`, `IpcDispatcher`, `ZmqIpcServer`, `ControlAuthorityManager`, `TeachingRestrictedEndpoint`, `SessionEventLogger`, `<windows.h>`, hay `<nlohmann/json.hpp>` (chứng minh bằng `25+` SFINAE `!IsComplete` tại `sh11_header_isolation_check.cpp` và `static_assert` nội tuyến trong `TeachingSafetyInterlock.cpp`).
- `ControllerDaemonHost` thêm hook gọn `AttachTeachingSafetyInterlock(exec::TeachingSafetyInterlock* interlock) noexcept` (thread-safe qua pointer atomic hoặc trước `StartAsync`/`RunBlocking`), trích xuất `TeachingSafetySignalSnapshot` từ trạng thái thực của `fb_port_`, `runner_`, `jobs_`, `weld_coord_`, `cell_ctx_`, `dispatcher_->ControlAuthority().Snapshot()`, `NabotWeldMod()`, `teaching_ep_` (bắt cả kết quả `REJECTED`/`STOPPING`/`STOPPED`/`FAULT` khi poll pipe lẫn sự kiện xoay `session_id` trong callback) và `logger_` tại mỗi chu kỳ `RunCoordinatorLoop()` và khi `ShutdownOnOwnerThread()` / `TeardownFailedInit()`. Giữ nguyên `services_ready = false` & `capability_enabled = false`.

### `D2-A` — Phân tách 3 Nhóm Interlock: Global Cell Safety vs HMI Authority/Role (`G5-07`/`G5-08`) vs Teaching Session Loss (`G5-01`)
1. **Global Cell Safety Interlocks** (ưu tiên chặt: `ESTOP_ASSERTED` > `DAEMON_RESTART` > `SAFETY_FAULT` [servo/drive/runner fault, weld/D3 fault, `live_arc_active`, `!audit_available`, active cell motion khi đang `REPLAYING`] > `MODE_CHANGED` rời `MANUAL_T1`):
   - Duy trì bitmask active & phát hiện sườn lên `newly_asserted = active_global_mask & ~prev_global_mask_` (kể cả ngay tại chu kỳ 0 nếu boot trong trạng thái unsafe, và leo thang ngay khi `ESTOP_ASSERTED` xuất hiện chồng lên `MODE_CHANGED`/`SAFETY_FAULT`).
   - Gọi `TeachingOperationManager::SetSafetyGateBlocked(true, highest_reason)` + `OnSafetyInterlock(trip_reason, now_ns, fault_code)` → chuyển toàn bộ active operations (`CREATED..CANCELLING`) sang `INVALIDATED`, thu hồi mọi active approval transactions (`REVIEW_OPEN`, `COMMITTING`, `APPROVED`), thu hồi mọi pose-reverified grants, hủy preview worker và dừng SIM trace replay tức thì.
2. **HMI Mastership, Session & Role Interlocks (`G5-07`, `G5-08`):**
   - Thứ tự ưu tiên chống che lấp khi `ControlAuthorityManager` tự reset role về `OPERATOR` lúc thu hồi lease: `HMI_DISCONNECTED` > `LEASE_TAKEOVER` (`takeover_count` tăng / `force_takeover` / đổi owner trên lease đang active) > `LEASE_EXPIRED` (`expiry_count` tăng / `expired`) > `LEASE_RELEASED` (`released` / mất `mastership_active` hoặc nhảy `mastership_epoch`) > `ROLE_CHANGED` (hạ khỏi `EXPERT` hoặc mất `configured_auth` khi lease vẫn giữ cùng epoch & owner).
   - Gọi `TeachingOperationManager::OnAuthorityInterlock(reason, now_ns, invalidated_epoch, fault_code)` → thu hồi toàn bộ active approval transactions + toàn bộ pose-reverified grants, khóa watermark `last_invalidated_hmi_epoch` chống TOCTOU stale-epoch commit/start giữa chừng, chuyển mọi operation gắn quyền HMI (`REVIEW_OPEN`, `APPROVED_SIM`, `REPLAYING`, có `approval_id`, `PREVIEW_READY` đang `in_flight` duyệt, hoặc do HMI tạo) sang `INVALIDATED` và dừng SIM replay ngay lập tức; giữ nguyên các nháp chưa duyệt (`CREATED..PREVIEW_READY`) thuộc phiên `TEACHING_PROPOSAL_ONLY` đang sống.
3. **Teaching Proposal Session Disconnect / Pipe Reset / Endpoint Fault (`G5-01`, `G5-07`):**
   - Khi phiên `TEACHING_PROPOSAL_ONLY` bị đứt/timeout/reject/xoay `session_id` hoặc endpoint dừng/fault: gọi `TeachingOperationManager::OnTeachingSessionDisconnected(session_id, now_ns, reason_code, cancel_unreviewed_preview_ready)` → hủy sạch các công việc đề xuất/preview dở dang (`CREATED`, `VALIDATED`, `PREVIEWING`, và `PREVIEW_READY` chưa duyệt khi endpoint fault/purge) của phiên đó + `CancelPreview` trên worker mà **không** thu hồi pose grant hay dừng `APPROVED_SIM`/`REPLAYING` hợp lệ dưới quyền Machine HMI.

### `D3-A` — Khóa Mức Liên tục (Level-Blocking), Zero Auto-Resume & Zero-Deadlock Lock Ordering
- Khi `safety_gate_blocked == true`, mọi lệnh tạo/xác thực/preview/duyệt/reverify/start/idempotency-replay (trừ đọc trạng thái & `CancelOperation`) đều bị chặn fail-closed với `TeachingOperationStatus::SAFETY_INTERLOCK_BLOCKED` ngay dưới `impl_->mtx` (kể cả tại điểm hoàn tất bất đồng bộ của `HandlePreviewDone`, `FinishApproval`, `StartSimulation`, `ReverifyApprovedPose`).
- Khi toàn bộ điều kiện chặn toàn cục được xóa (`active_global_mask == 0`), `SetSafetyGateBlocked(false)` chỉ mở cổng cho **operation/phiên duyệt mới**; mọi operation và approval đã `INVALIDATED`/`CANCELLED` giữ nguyên trạng thái terminal vĩnh viễn (`auto_resume_permitted == false`, `0` auto-resume / `0` auto-replay).
- Giữ nghiêm ngặt trật tự mở khóa 1 chiều: `TeachingSafetyInterlock` không giữ mutex nội bộ khi gọi `TeachingOperationManager`; `TeachingOperationManager` không giữ `impl_->mtx` khi gọi `ApprovalManager`, `PreviewWorker`, hay `ITeachingReplayBackend` → `0` AB-BA deadlock.

---

## 3. Kế hoạch Kiểm chứng `R3`
1. **Hygiene & Compile-Time Isolation:** đúng 7 file, `PRODUCT_DIFF_LINES <= 780 < 800 L`, `.hpp < 100 L`, `TeachingSafetyInterlock.cpp < 500 L`, `TeachingOperationManager.cpp < 500 L`, `100%` CRLF, `sh11_header_isolation_check.cpp` (`25+` SFINAE `!IsComplete` + macro guards), `git diff --check = 0`.
2. **GCC 14.2 strict (`-std=c++17 -Wall -Wextra -Wpedantic -Werror -fsyntax-only`):** `100% PASS` trên toàn bộ TU chạm tới + isolation check.
3. **MSVC 2022 x64 Release `/W4 /WX`:** build `30/30` targets `0W/0E` trong `debug_output/AI-TEACH-01/sh11-build`.
4. **4 nhóm test `R3` (`test_teaching_safety_interlock --gtest_repeat=3`):**
   - **Unit:** E-stop precedence trên đủ `16/16` operation states & `7/7` approval states (`G5-10`); safety fault / weld fault / live arc / `!audit_available` / rời `MANUAL_T1` + level-blocking chặn lệnh mới + clear lỗi `0` auto-resume; HMI lease expiry / release / force takeover / HMI disconnect / role drop khỏi `EXPERT` (`G5-07`/`G5-08`) thu hồi challenge/approval/pose-grant & dừng `REPLAYING` mà không xóa nhầm `PREVIEW_READY` của `TEACHING_PROPOSAL_ONLY`, kèm race chống TOCTOU stale-epoch commit/start; Teaching session disconnect / pipe reset / endpoint fault (`G5-01`/`G5-07`) hủy `CREATED`/`VALIDATED`/`PREVIEWING` + worker task mà giữ nguyên `REPLAYING` dưới quyền HMI; live `ControllerDaemonHost` integration test (sim pins E-stop/fault, mode change, mastership TTL expiry, force takeover, role downgrade, shutdown) xác nhận invalidation tức thì trong chu kỳ daemon & `services_ready = false`, `capability_enabled = false`.
   - **Property:** `>= 512` kịch bản ngẫu nhiên kiểm tra bất biến đơn điệu terminal (`0` auto-resume sau clear), phân tách `D2-A` (global vs HMI authority vs teaching session), precedence khi nhiều lỗi xảy ra đồng thời, và stale-epoch monotonicity.
   - **Fuzz:** `>= 10,000` chuỗi sự kiện bất đối xứng / đa luồng (ngẫu nhiên E-stop, fault, mode flip, lease acquire/renew/expire/takeover/release, role flip, teaching session connect/disconnect/fault xen kẽ `Create..StartSimulation`/`CancelOperation` — `0` crash, `0` deadlock, `0` auto-resume, `0` stale execution).
   - **Timing:** đo bền vững `EvaluateCycle` steady-state & trip edge (`p99 <= 250 us`) và độ trễ dừng SIM replay / thu hồi quyền khi E-stop hoặc lease hết hạn.
5. **Regression & Gates:** `--gtest_repeat=3` cho `test_teaching_trace_replay`, `test_teaching_operation_lifecycle`, `test_teaching_boot_policy`, `test_teaching_authority`; full CTest `28/28` (`AR 7/7` + `21` teaching suites, `LEAKED_DAEMON_PROCS = 0`); `./scripts/gate_local.sh --strict` (`9/9`).
6. **Independent Dual Read-Only Review:** `brand-spec-reviewer` + `brand-code-reviewer` đạt **`2/2 VERDICT: READY`** (`0 BLOCKER / 0 MAJOR`), tái kiểm chứng toàn phần sau lần sửa cuối.
7. **1 Local Commit** trên `r3/ai-teach-01-sh11-safety-interlock`, **`HOLD` merge** chờ Human Safety Review (`R3 Simulation`).

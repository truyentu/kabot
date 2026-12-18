# Plan — `AI-TEACH-01-CF08B` (`R3` — `TeachingIdempotencyStore` & Operation Deduplication Barrier, Unit 5/12 Mốc `M2`)

- **Trạng thái:** `COMPLETED_AND_CONSOLIDATED_MAIN` (đã hoàn tất triển khai theo `D1-A`/`D2-A`/`D3-A`, đạt Round-3 Independent Dual Read-Only Review **`2/2 VERDICT: READY` [`0 BLOCKER / 0 MAJOR / 0 MINOR`, `0` nợ mới]**, được chủ dự án ký duyệt Human Safety Review `R3 Simulation` `2026-12-18`, hợp nhất `--no-ff` vào root **`repo-controller-app main @ 1dac9f1`** [`parents: e3a48ed + 1c66f70`, `TREE_EQUAL = True`, `6/6` SHA-256 trùng khớp, `ROOT_POST_DIRTY = 0`], và hậu kiểm toàn phần trực tiếp trên root PASS; xem `docs/plans/AI-TEACH-01-CF08B-checkpoint.md`)
- **Last updated:** 2026-12-18
- **Phân tầng rủi ro:** `R3` (Deduplication & Durable Idempotency Barrier chống thực thi lặp / duplicate commit / duplicate SIM replay trên đủ 8 mutating actions của `TeachingOperationManager`, bảo vệ bí mật `one_time_challenge`, chống tái cấp quyền sau thu hồi/E-stop/restart, và phục hồi bền vững sau crash — bắt buộc đủ 4 nhóm test `R3`, Dual Read-Only Review `2/2 VERDICT: READY`, `./scripts/gate_local.sh --strict 9/9`, và Human Safety Review `R3 Simulation` trước merge)
- **Mốc (`docs/plans/AI-TEACH-01-MILESTONES.md`):** Unit `5/12` của **Mốc `M2`** (`SH08 @ b46bd7c` ✅ → `SH09 @ 059264e` ✅ → `SH10 @ 6170c4a` ✅ → `CF08 @ e3a48ed` ✅ → **`CF08B`** → `CF08C`, `SH11`, `CF09..CF11`, `SH12`, `SH13`).

---

## 1. Scope Fence & Invariants
- **Repo / Base:** `repo-controller-app` từ root `main @ e3a48eddd2cdcdea4f45471e9b74a369865bca0f` (`e3a48ed`, giữ nguyên root sạch untouched).
- **Nhánh / Worktree / Build cô lập:**
  - Branch: `r3/ai-teach-01-cf08b-idempotency-store`
  - Worktree: `debug_output/AI-TEACH-01/cf08b-controller-wt`
  - Build: `debug_output/AI-TEACH-01/cf08b-build`
- **Files Allowed (đúng 6 file theo chốt `D1-A`, `0` sửa `CMakeLists.txt` / `test_teaching_operation_lifecycle.cpp` / 8 sibling repos / 9 file niêm phong):**
  1. `[NEW] include/robotcontroller/exec/TeachingIdempotencyStore.hpp` (`< 100 L`, `0 friend`, `0 <windows.h>`, `0 <nlohmann/json.hpp>`, compile-time hardware-isolated)
  2. `[NEW] src/exec/TeachingIdempotencyStore.cpp` (`<= 485 L < 500 L`)
  3. `[MODIFY] src/exec/TeachingOperationManager.cpp` (diff `<= 160 L`, tổng file `<= 480 L < 500 L`)
  4. `[MODIFY] include/robotcontroller/exec/TeachingOperationManager.hpp` (diff `<= 8 L`, giữ `<= 96 L < 100 L`, `0` include mới)
  5. `[MODIFY] src/exec/TeachingOperationTransitions.cpp` (diff `<= 4 L`, giữ `278 L <= 280 L`)
  6. `[NEW] tests/test_teaching_idempotency.cpp` (4 nhóm `R3`, không tính vào product diff)
- **Trần & Vệ sinh:** `PRODUCT_DIFF_LINES <= 780 < 800 L`, `.hpp < 100 L`, `.cpp < 500 L`, `100%` CRLF (`bare_lf=0, bare_cr=0`), `git diff --check = 0`, `0` xóa file/worktree, `0` push remote.
- **Scope OUT:** không triển khai `CF08C`, `SH11`, `CF09–CF11`, `SH12–SH13`, `FI03` (`test_teaching_retry_10000` + CMake sharding); giữ nguyên `Blocker B1 = OPEN`, `PENDING_TWO_ACCOUNT_WIN_FIXTURE`, `PENDING_REMOTE_SMB_FIXTURE`, `PENDING_LINUX_HW`, `hardware_validated=false`, `live_arc_execution_authorized=false`, `services_ready=false`, `capability_enabled=false`.

---

## 2. Khóa Thiết kế (`D1-A`, `D2-A`, `D3-A`)

### `D1-A` — Typed `IDEMPOTENCY_CONFLICT` & Tích hợp Tương thích Ngược với `TeachingOperationManager`
- Thêm `IDEMPOTENCY_CONFLICT = 17` vào `enum class TeachingOperationStatus : uint8_t` (và `"IDEMPOTENCY_CONFLICT"` vào `kStatusNames` `18u` trong `TeachingOperationTransitions.cpp`).
- Forward-declare `class TeachingIdempotencyStore;` và thêm tham số tùy chọn thứ 5 `TeachingIdempotencyStore* idempotency_store = nullptr` vào constructor `TeachingOperationManager` (bảo toàn 100% tương thích nguồn/nhị phân cho `CF08` và `test_teaching_operation_lifecycle.cpp`, `0` include mới, `0` vi phạm compile-time isolation).
- Toàn bộ hàm tính business digest, RAII reservation gate, bounded store và durable hash-chained journal nằm trong `TeachingIdempotencyStore.cpp` để `TeachingOperationManager.cpp` luôn gọn `<= 480 L < 500 L`.

### `D2-A` — Dedup Key, Canonical Business Digest, Anti-Oracle & Zero-Secret Replay
- **Dedup key:** `(principal_kind, client_id, session_id, action, idempotency_key)` — khớp tuyệt đối ranh giới sở hữu phiên của `SH01`/`SH09`/`CF08`.
- **Thứ tự Anti-Oracle:** kiểm tra xác thực caller (`CheckCallerBasicAndActionCapability`, `CheckCallerMatchesLive`) và định danh hợp lệ (`IsSafeTeachingApprovalId(idempotency_key)`) **trước** khi tra cứu store.
- **Canonical business digest (domain-separated length-prefixed SHA-256):** bao phủ toàn bộ payload nghiệp vụ và ngữ cảnh bất biến của từng RPC trong 8 mutating actions (`CREATE`, `VALIDATE`, `PREVIEW`, `BEGIN_APPROVAL`, `COMMIT_APPROVAL`, `REJECT_APPROVAL`, `START_SIMULATION`, `CANCEL`); loại trừ `request_id`, `now_monotonic_ns`, `live.now_monotonic_ns`, `live.mastership_remaining_ttl_ms`.
- **Zero-secret replay (§3.10.2 & §3.12.1):**
  - `COMMIT_APPROVAL` chỉ băm `one_time_challenge` kèm domain separation vào request digest rồi wipe sạch ngay trên stack (`0` lưu plaintext RAM/đĩa).
  - `BEGIN_APPROVAL` replay chỉ trả metadata `TeachingApprovalTransaction` đã tạo + trạng thái hiện tại, luôn giữ `out_begin.one_time_challenge = ""`.
- **Retry sau thu hồi quyền / E-stop / restart (§3.10.2):** replay hit trên các hành động HMI có quyền luôn kiểm tra recovery lock & live safety/authority trước → `0` duplicate side effect, `0` trả giả `OK` khi quyền đã bị thu hồi hoặc E-stop, và bản ghi phục hồi qua boot epoch cũ trả kết quả đối soát read-only với `auto_replay_authorized = false` (khác digest vẫn trả `IDEMPOTENCY_CONFLICT`).
- **Commit vs Abort:** commit các kết quả đã tạo/chốt side effect; abort sạch slot `IN_PROGRESS` trên các reject tiền kiểm không side effect (`PREVIEW_BUSY`, `INVALID_ARGUMENT`, `NOT_FOUND`, `OPERATION_NOT_ACCESSIBLE`, `AUTHORITY_DENIED`, `UNAUTHENTICATED_PRINCIPAL`, `SAFETY_INTERLOCK_BLOCKED` chưa mutate).

### `D3-A` — Dual Mode (In-Memory & Durable Hash-Chained Journal), Crash Recovery & Zero-Deadlock
- Tái sử dụng `planning::ITeachingJournalStorageOps` & `TeachingTransactionJournal::DefaultOsStorageOps()` (forward-declare trong `.hpp`) cho lưu trữ bền vững OS-synced.
- Khung NDJSON `teaching-idempotency-frame/1.0` băm dây chuyền (`seq`, `prev_frame_sha256`, `frame_sha256`), gồm `IDEM_BEGIN`, `IDEM_COMMITTED`, `IDEM_CONFLICT` (§3.12.2 audit) và bộ lọc chống rò bí mật `SECRET_LEAK_BLOCKED`.
- Chế độ durable khóa fail-closed `NOT_RECOVERED` cho tới khi `Recover(current_boot_epoch, report)` hợp lệ (`boot_epoch > 0`): cách ly torn tail sang `quarantine/` (`0` xóa), khóa `journal_corrupt` khi interior tamper (`0` auto-repair), đánh dấu `IDEM_BEGIN` mồ côi là `RECOVERED_INCOMPLETE` (`RECOVERY_REQUIRED` khi retry cùng digest, `IDEMPOTENCY_CONFLICT` khi khác digest, `0` double-exec), và nạp `IDEM_COMMITTED` epoch cũ với `auto_replay_authorized = false`. Đồng bộ khi gọi `TeachingOperationManager::ReconcileWithJournal(boot_epoch)`.
- Thứ tự khóa bất biến: `TeachingOperationManager` không giữ `impl_->mtx` khi gọi `TeachingIdempotencyStore`; `TeachingIdempotencyStore` không gọi ngược vào `TeachingOperationManager` / worker / approval manager → `0` AB-BA deadlock và `OnSafetyInterlock` (E-stop) hoàn toàn độc lập với trạng thái đĩa/`DISK_FULL`.
- Bounded RAM `kMaxRetainedIdempotencyEntries = 4096u`: chỉ evict bản ghi `COMMITTED` cũ nhất, không bao giờ evict `IN_PROGRESS` hoặc `RECOVERED_INCOMPLETE`.

---

## 3. Kế hoạch Kiểm chứng `R3`
1. **Hygiene & Compile-Time Isolation:** đúng 6 file, `PRODUCT_DIFF_LINES <= 780 < 800 L`, `.hpp < 100 L`, `.cpp < 500 L`, `100%` CRLF, `0` forbidden tokens, `cf08b_header_isolation_check.cpp` SFINAE `!IsComplete`, `git diff --check = 0`.
2. **GCC 14.2 strict (`-std=c++17 -Wall -Wextra -Wpedantic -Werror -fsyntax-only`):** `100% PASS`.
3. **MSVC 2022 x64 Release `/W4 /WX`:** build `28/28` targets `0W/0E` trong `cf08b-build`.
4. **4 nhóm test `R3` (`test_teaching_idempotency --gtest_repeat=3`):** Unit (đủ 8 mutating RPCs với side-effect counters `== 1`, concurrent duplicate, `IDEMPOTENCY_CONFLICT` + audit, zero-secret replay, revoked authority/E-stop/`PREVIEW_BUSY`, durable crash recovery & `DISK_FULL` E-stop independence, self-aliasing), Property (`>= 512`), Fuzz (`>= 12,000`), Timing (ngân sách chặt, `0` nới ngưỡng).
5. **Regression & Gates:** `test_teaching_operation_lifecycle --gtest_repeat=3` (`21/21`), `test_teaching_approval_atomicity --gtest_repeat=3` (`21/21`), `test_teaching_approval_guards --gtest_repeat=3` (`27/27`), CTest `26/26` (`AR 7/7` + `19` teaching suites, `LEAKED_DAEMON_PROCS = 0`), `./scripts/gate_local.sh --strict` (`9/9`).
6. **Independent Dual Read-Only Review:** `brand-spec-reviewer` + `brand-code-reviewer` đạt **`2/2 VERDICT: READY`** (`0 BLOCKER / 0 MAJOR`), tái kiểm chứng toàn phần sau lần sửa cuối.
7. **1 Local Commit** trên `r3/ai-teach-01-cf08b-idempotency-store`, **`HOLD` merge** vào root `repo-controller-app main @ e3a48ed` chờ Human Safety Review (`R3 Simulation`).

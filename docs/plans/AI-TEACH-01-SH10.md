# Plan — `AI-TEACH-01-SH10` (`R3` — `TeachingTransactionJournal` & `TeachingTransactionRecovery`, Unit 3/12 Mốc `M2`)

- **Trạng thái:** `COMPLETED_AND_CONSOLIDATED_MAIN` (đã hoàn tất triển khai `D1-A`/`D2-A`/`D3-A`, đạt Round-2 Independent Dual Read-Only Review `2/2 VERDICT: READY` [`0 BLOCKER / 0 MAJOR`], ký duyệt Human Safety Review `R3 Simulation`, hợp nhất `--no-ff` vào root `repo-controller-app main @ 6170c4a` [`parents: 059264e + bc23af7`, `TREE_EQUAL = True`, `5/5` SHA-256 match] & hậu kiểm trực tiếp trên root PASS toàn phần, `2026-12-17`)
- **Last updated:** 2026-12-17
- **Phân tầng rủi ro:** `R3` (Security Hardening: durable atomic transaction journal 4 pha, hash-chain tamper-evident, OS durable sync `FlushFileBuffers`/`fsync`, crash/disk-full/torn-write recovery & quarantine, lost-response reconciliation không auto-replay, và E-stop precedence độc lập với trạng thái đĩa — bắt buộc đủ 4 nhóm test `R3`, Dual Read-Only Review `2/2 VERDICT: READY`, `./scripts/gate_local.sh --strict`, và Human Safety Review `R3 Simulation` trước merge)
- **Mốc (`docs/plans/AI-TEACH-01-MILESTONES.md`):** Unit `3/12` của **Mốc `M2`** (`SH08 @ b46bd7c` ✅ → `SH09 @ 059264e` ✅ → **`SH10`** → `CF08`, `CF08B`, `CF08C`, `SH11`, `CF09..CF11`, `SH12`, `SH13`) nhằm mở khóa `CF08` và tiến tới đóng **Blocker B1 — Server-side Approval Transaction** trên mô phỏng.

---

## 1. Scope Fence & Invariants
- **Repo / Base:** `repo-controller-app` từ `main @ 059264e7c751c510e0a06b32937d8696674b15ff` (`059264e`, root giữ nguyên sạch untouched).
- **Nhánh / Worktree / Build cô lập:**
  - Branch: `r3/ai-teach-01-sh10-approval-journal`
  - Worktree: `debug_output/AI-TEACH-01/sh10-controller-wt`
  - Build: `debug_output/AI-TEACH-01/sh10-build`
- **Files Allowed (đúng 5 file theo spec §4.9, `0` sửa `TeachingApprovalTransaction.hpp` / `CMakeLists.txt` / 8 sibling repos / 9 file niêm phong):**
  1. `[NEW] include/robotcontroller/planning/TeachingTransactionJournal.hpp` (`< 100 L`, `0 friend`, `0 <windows.h>`, `0 <nlohmann/json.hpp>`, compile-time isolated)
  2. `[NEW] src/planning/TeachingTransactionJournal.cpp` (`<= 340 L`, tự động nạp qua `CMake GLOB_RECURSE`)
  3. `[NEW] src/planning/TeachingTransactionRecovery.cpp` (`<= 280 L`, tự động nạp qua `CMake GLOB_RECURSE`)
  4. `[MODIFY] src/planning/TeachingApprovalTransaction.cpp` (diff mục tiêu `<= 140 L` thêm+xóa)
  5. `[NEW] tests/test_teaching_approval_atomicity.cpp` (đủ 4 nhóm `R3`: Unit, Property, Fuzz `>= 10,000`, Timing)
- **Trần & Vệ sinh:** `PRODUCT_DIFF_LINES <= 780 < 800 L`, `100%` CRLF (`bare_lf=0, bare_cr=0`), `git diff --check = 0`, `0` xóa file/worktree, `0` push remote.
- **Scope OUT:** không triển khai `CF08`/`CF08B`/`CF08C`/`SH11`/`CF09–SH13`, không sửa `TeachingApprovalTransaction.hpp`, `TeachingApprovalGuards.cpp`, `ApprovedSkillTemplateRegistry.*`, `TeachingManifestV11.cpp`, `SessionEventLogger.*`, `CellSafetyPayloadAndBundle.cpp`; giữ nguyên `Blocker B1 = OPEN`, `PENDING_TWO_ACCOUNT_WIN_FIXTURE`, `PENDING_REMOTE_SMB_FIXTURE`, `PENDING_LINUX_HW`, `hardware_validated=false`, `live_arc_execution_authorized=false`, `services_ready=false`, `capability_enabled=false`.

---

## 2. Khóa Thiết kế (`D1-A`, `D2-A`, `D3-A`)

### `D1-A` — Hash-Chained Framed Journal & Chuỗi Commit Nguyên tử 4 Pha
- Thư mục `journal_dir/` gồm:
  - `approval_journal.jsonl`: append-only NDJSON, mỗi dòng là một frame `teaching-journal-frame/1.0` strict closed-key UTF-8 không BOM, có `seq` đơn điệu `1..N`, `prev_frame_sha256` (genesis `64*'0'`), `frame_sha256` (SHA-256 phần canonical bỏ `frame_sha256`), `0` trường bí mật (`one_time_challenge`, `mastership_token`, `passcode`).
  - `frozen/<approval_id>.frozen.json`: bản ghi đóng băng bất biến (`skill-template/1.1` qua `SH08 SerializeTeachingManifestV11RecordJson` khi có `SkillTemplateRecord`, hoặc `teaching-approved-record/1.0` canonical khi không kèm manifest).
  - `receipts/<approval_id>.receipt.json`: biên lai `teaching-approval-receipt/1.0` gắn `audit_receipt_id`, `frozen_record_sha256`, 7 `TeachingExecutionPins` (`SIM_ONLY`) và toàn bộ digest bất biến.
  - `quarantine/`: lưu nguyên vẹn bản sao journal hỏng đuôi và mọi artifact/temp orphan bị cách ly (`0` xóa bằng chứng).
- Chuỗi commit 4 pha đồng bộ OS (`FlushFileBuffers` + `MoveFileExW(MOVEFILE_REPLACE_EXISTING | MOVEFILE_WRITE_THROUGH)` trên Windows; `fsync` + `rename` + dir `fsync` trên POSIX):
  1. `APPEND_COMMIT_INTENT` → sync
  2. `APPEND_AUDIT` → sync
  3. `WRITE_FROZEN_RECORD` + `WRITE_APPROVAL_RECEIPT` (atomic temp+sync+rename + đối chiếu readback SHA-256)
  4. `APPEND_COMMITTED_MARKER` (khóa chéo `intent_seq`, `audit_seq`, `audit_receipt_id`, `frozen_record_sha256`, `receipt_sha256`) → sync
- Lỗi I/O / `DISK_FULL` tại bất kỳ pha nào đặt `recovery_required_ = true` (fail-closed mọi mutation mới tới khi `Recover()` cách ly) và tuyệt đối không publish `APPROVED`.

### `D2-A` — Crash Recovery, Quarantine & Lost-Response Reconciliation
- Khóa fail-closed toàn bộ mutation trước khi `Recover(current_boot_epoch, ...)` chạy.
- Phân tách 3 lớp phục hồi:
  1. **Torn tail ở dòng cuối:** sao lưu nguyên trạng file gốc sang `quarantine/`, viết nguyên tử tiền tố sạch `1..k` + frame `RECOVERY_QUARANTINE`, cách ly mọi `INTENT` thiếu `COMMITTED` cùng toàn bộ file orphan `frozen/`/`receipts/`/`.tmp.*` sang `quarantine/` (`RECOVERY_REQUIRED`, `0` approved record dở dang).
  2. **Interior tamper / đứt hash-chain / 1-byte tamper hoặc mất file `frozen`/`receipt` đã commit:** khóa cứng toàn journal sang `JOURNAL_CORRUPT` (`RECOVERY_REQUIRED`, `IsReadyForMutation() == false`, `0` auto-repair).
  3. **Committed hợp lệ (kể cả lost response sau `COMMITTED`):** khôi phục bản ghi đối soát chỉ đọc (`FindCommittedReceiptByApprovalId` / `FindLatestRecordByOperationId`), ép cứng `auto_replay_authorized = false` và `live_permission_valid = false` (challenge & lease/boot epoch cũ vô hiệu vĩnh viễn), chặn tuyệt đối double-commit.

### `D3-A` — Kết nối không-RTTI vào `TeachingApprovalTransaction.cpp` & Fault Injection Tất định
- Giữ nguyên **100% bất biến `TeachingApprovalTransaction.hpp`** (`96 L`).
- `TeachingTransactionJournal` kế thừa `ITeachingApprovalCommitSink` và đăng ký hook nội bộ trong `detail` (0 RTTI / 0 `dynamic_cast`), bảo toàn 100% tương thích với các `ITeachingApprovalCommitSink` tùy biến của `SH09`.
- `TeachingApprovalTransaction.cpp` phối hợp qua hook `detail` (luôn thực hiện I/O ngoài `impl_->mtx`):
  - Chặn `BeginApproval`/`CommitApproval`/`RejectApproval` nếu journal chưa `Recover()`, đang `JOURNAL_CORRUPT`, hoặc `operation_id` đã `COMMITTED`/`QUARANTINED`.
  - Chuyển tiếp `req.template_record` sang pha ghi `frozen` của journal.
  - Khi E-stop / safety fault preempt `COMMITTING` ở Phase 3 (hoặc gọi `InvalidateActive*`), **E-stop luôn thắng tức thì trong RAM không phụ thuộc trạng thái đĩa**, reset `committed_at_monotonic_ns = 0ULL` (đóng `AI-TEACH-01-SH09-DEBT-01` mục `#2`), và ghi best-effort tombstone `APPROVAL_INVALIDATED` để sau restart recovery chuyển `COMMITTED -> INVALIDATED`.
- Cung cấp `ITeachingJournalStorageOps*` (mặc định real OS durable backend khi `nullptr`) để tiêm `DISK_FULL` / `TORN_WRITE` / `SYNC_FAIL` / crash từng pha `0..4` trên file đĩa thật trong `test_scratch/` mà không có bất kỳ phương thức bypass guard nào.

---

## 3. Kế hoạch Kiểm chứng `R3`
1. **Hygiene & Compile-Time Isolation:** `.hpp < 100 L`, `PRODUCT_DIFF_LINES <= 780 < 800 L`, `100%` CRLF, `0` forbidden tokens, `sh10_header_isolation_check.cpp` SFINAE `!IsComplete`, `git diff --check = 0`.
2. **GCC 14.2 strict (`-std=c++17 -Wall -Wextra -Wpedantic -Werror -fsyntax-only`):** `100% PASS`.
3. **MSVC 2022 x64 Release `/W4 /WX`:** build `26/26` targets `0W/0E` trong `sh10-build`.
4. **4 nhóm test `R3` (`test_teaching_approval_atomicity --gtest_repeat=3`):**
   - Unit: crash matrix từng pha `0..4`, disk-full `ENOSPC`, torn tail, interior checksum/hash-chain tamper, tampered/missing frozen & receipt, orphan `.tmp`/artifact quarantine, lost-response reconciliation, double-commit reject, `skill-template/1.1` frozen integration, zero-secret disk scan, E-stop preemption vs disk-full independence.
   - Property: 256+ tổ hợp crash/fault/restart invariants (`0` incomplete approved, `0` auto-replay, `0` secret leak, `0` double commit).
   - Fuzz: `>= 12,000` mutations trên frame/journal/receipt parser & recovery (`0` crash / `0` throw / `0` bypass).
   - Timing: đo commit durable, recovery 100 giao dịch (`<< 30 s` theo §4.22.4), fast-reject corrupt/unrecovered.
5. **Regression & Gates:** `test_teaching_approval_guards --gtest_repeat=3`, CTest `24/24` (`AR 7/7` + `17` teaching suites, `LEAKED_DAEMON_PROCS = 0`), `./scripts/gate_local.sh --strict` (`9/9`).
6. **Independent Dual Read-Only Review:** `brand-spec-reviewer` + `brand-code-reviewer` đạt **`2/2 VERDICT: READY`** (`0 BLOCKER / 0 MAJOR`), tái kiểm chứng toàn phần sau lần sửa cuối.
7. **1 Local Commit** trên `r3/ai-teach-01-sh10-approval-journal`, **`HOLD` merge** vào root `repo-controller-app main @ 059264e` chờ Human Safety Review (`R3 Simulation`).

---

## 4. Kết quả Thực hiện, Hợp nhất & Hậu kiểm Root (`COMPLETED_AND_CONSOLIDATED_MAIN`)
- **Commit & Merge Root:** `r3/ai-teach-01-sh10-approval-journal @ bc23af7` → hợp nhất `--no-ff` vào root `repo-controller-app main @ 6170c4a3eaadc39cf795f9e7b25106b58dc109f0` (`parents: 059264e + bc23af7`, `MAIN_TREE = FEAT_TREE = fed94f4b`, `TREE_EQUAL = True`, `5/5` SHA-256 trùng khớp, `ROOT_POST_DIRTY = 0`, `WT_POST_DIRTY = 0`, `9/9` root code repos `dirty = 0`, `9/9` protected checksums `OK`, `LEAKED_DAEMON_PROCS = 0`).
- **Scope & Hygiene:** đúng 5 file (`TeachingTransactionJournal.hpp` `84 L < 100 L`, `TeachingTransactionJournal.cpp` `338 L <= 340 L`, `TeachingTransactionRecovery.cpp` `233 L <= 280 L`, `TeachingApprovalTransaction.cpp` diff `+90/-30 = 120 L <= 140 L`, `test_teaching_approval_atomicity.cpp` `1406 L`); `PRODUCT_DIFF_LINES = 775 <= 780 < 800 L`, `100%` CRLF, `0` forbidden tokens, `ROOT_DIFF_CHECK_EXIT = 0`.
- **Root Verification (`6170c4a`, `0` nới ngưỡng):** GCC 14.2 strict `6/6 PASS` (trên `bc23af7`, `TREE_EQUAL = True`), Root MSVC 2022 x64 Release `/W4 /WX` `26/26` `0W/0E` (`161.81 s`, `sh10_root_msvc.log`), Root `test_teaching_approval_atomicity --gtest_repeat=3` `21/21 PASS` (`60.58 s`, `commit_p50 = 34.99–36.51 ms`, `sh10_root_repeat3.log`), Root `test_teaching_approval_guards --gtest_repeat=3` `27/27 PASS` (`10.02 s`, `sh10_root_sh09_repeat3.log`), Root CTest `24/24 PASS (100%, 165.46 s, LEAKED=0)` (`sh10_root_ctest24_recheck.log`; bảo lưu minh bạch `sh10_root_ctest24.log`), Root `./scripts/gate_local.sh --strict` `LOCAL_GATE: PASS (9/9)` (`94.56 s`, `sh10_root_gate_strict_recheck.log`; bảo lưu minh bạch `sh10_root_gate_strict.log`).
- **Dual Read-Only Review Round-2:** `2/2 VERDICT: READY` (`brand-spec-reviewer` `900be4b6` `0B/0M/0 new m`; `brand-code-reviewer` `00daaec7` `0B/0M/3 new m` ghi sổ tại `AI-TEACH-01-SH10-DEBT-01`). Chi tiết đầy đủ tại `docs/plans/AI-TEACH-01-SH10-checkpoint.md`.

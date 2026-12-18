# Plan — `AI-TEACH-01-SH09` (`R3` — `TeachingApprovalTransaction` & `TeachingApprovalGuards`, Unit 2/12 Mốc `M2`)

- **Trạng thái:** `COMPLETED_AND_CONSOLIDATED_MAIN` (đã hoàn tất triển khai theo `D1-A`, `D2-A`, `D3-A`, đạt Round-2 Dual Read-Only Review `2/2 VERDICT: READY` [`0 BLOCKER / 0 MAJOR / 0 NEW MINOR`], ký duyệt Human Safety Review `R3 Simulation`, hợp nhất `--no-ff` **`7127c16` -> root `repo-controller-app main @ 059264e`**, và hậu kiểm trực tiếp trên root PASS toàn phần `25/25` MSVC Release `/W4 /WX` `0W/0E`, `27/27` repeat=3, `23/23` CTest `100%`, `LOCAL_GATE: PASS 9/9`, xem `docs/plans/AI-TEACH-01-SH09-checkpoint.md`, `2026-12-17`)
- **Last updated:** 2026-12-17
- **Phân tầng rủi ro:** `R3` (Security Hardening: máy trạng thái giao dịch phê duyệt phía server, 18 điều kiện bảo vệ bắt buộc tại cả `BEGIN` & `COMMIT`, challenge một lần 256-bit domain-separated SHA-256 + so sánh constant-time, TTL `120 s` độc lập mastership TTL, CAS `draft_revision`, và khóa đồng bộ chống đua với E-stop/mất quyền — bắt buộc đủ 4 nhóm test `R3`, Dual Read-Only Review `2/2 READY`, `./scripts/gate_local.sh --strict`, và Human Safety Review `R3 Simulation` trước merge)
- **Mốc (`docs/plans/AI-TEACH-01-MILESTONES.md`):** Unit `2/12` của **Mốc `M2`** (`SH08` ✅ `@ b46bd7c` → **`SH09`** → `SH10..SH13`, `CF08..CF11`) nhằm xây dựng lõi giao dịch phê duyệt phía server tiến tới đóng **Blocker B1 — Server-side Approval Transaction** trên mô phỏng (`M0 = PASS`, `M1 = PASS`, `B2/B3/B4 SIM = CLOSED`).

---

## 1. Scope Fence & Invariants
- **Repo / Base:** `repo-controller-app` từ `main @ b46bd7ce9b755d999f349dda38992978497872e8` (`b46bd7c`).
- **Nhánh / Worktree / Build cô lập:**
  - Branch: `r3/ai-teach-01-sh09-approval-transaction`
  - Worktree: `debug_output/AI-TEACH-01/sh09-controller-wt`
  - Build: `debug_output/AI-TEACH-01/sh09-build`
- **Files Allowed (đúng 4 file `[NEW]` theo `D1-A`, `0` sửa `CMakeLists.txt` hay bất kỳ file hiện hữu nào):**
  1. `[NEW] include/robotcontroller/planning/TeachingApprovalTransaction.hpp` (`< 100 L`, `0 friend`, `0 <windows.h>`, `0 <nlohmann/json.hpp>`, compile-time hardware-isolated)
  2. `[NEW] src/planning/TeachingApprovalTransaction.cpp` (`<= 420 L`, tự động nạp qua `CMake GLOB_RECURSE`)
  3. `[NEW] src/planning/TeachingApprovalGuards.cpp` (`<= 350 L`, tự động nạp qua `CMake GLOB_RECURSE`)
  4. `[NEW] tests/test_teaching_approval_guards.cpp` (đủ 4 nhóm `R3`: Unit, Property, Fuzz `>= 10,000`, Timing)
- **Trần & Vệ sinh:** `PRODUCT_DIFF_LINES <= 780 < 800 L`, `100%` CRLF (`bare_lf=0, bare_cr=0`), `git diff --check = 0`, `0` sửa `CMakeLists.txt` / `ApprovedSkillTemplateRegistry.*` / `RoleAuthStore.*` / `ControlAuthorityManager.*` / `IpcDispatcher.*` / `ControllerDaemonHost.*` / 8 sibling repos / 9 file niêm phong, `0` xóa file/worktree, `0` push remote.
- **Scope OUT:** không ghi durable journal đĩa / crash recovery (`SH10`), không triển khai `TeachingOperationManager` / idempotency / trace replay (`CF08`, `CF08B`, `CF08C`), không nối interlock vào `ControllerDaemonHost` (`SH11`) hay RPC IPC (`CF09–SH13`), giữ nguyên `Blocker B1 = OPEN`, `PENDING_TWO_ACCOUNT_WIN_FIXTURE`, `PENDING_REMOTE_SMB_FIXTURE`, `PENDING_LINUX_HW`, `hardware_validated=false`, `live_arc_execution_authorized=false`, `services_ready=false`, `capability_enabled=false`.

---

## 2. Khóa Thiết kế (`D1-A`, `D2-A`, `D3-A`)

### `D1-A` — Cô lập Biên Header & 18 Điều kiện Bảo vệ §4.9.1
- `TeachingApprovalTransaction.hpp` chỉ include `TeachingArtifactHasher.hpp`, `OperationModePolicy.hpp`, `RoleAuthStore.hpp` và C++17 stdlib (tuyệt đối không kéo `MotionSimRunner.hpp`, `JobManager.hpp`, `WeldProcessController.hpp`, `IpcEnvelope.hpp`, `ControlAuthorityManager.hpp`, `ControllerDaemonHost.hpp`, `ZmqIpcServer.hpp`, `<nlohmann/json.hpp>`, `<windows.h>`). Chứng minh compile-time isolation bằng `debug_output/AI-TEACH-01/sh09_header_isolation_check.cpp` (SFINAE `!IsCompleteType`).
- `TeachingApprovalLiveSnapshot` khởi tạo mặc định **fail-closed hoàn toàn** (mọi cờ xác thực/mastership/payload/audit = `false`, mọi cờ fault/estop/motion/arc = `true`, mode = `AUTO`, role = `ADMIN`, auth source = `NONE`, clock = `0`).
- `TeachingApprovalGuards.cpp` kiểm tra đầy đủ **18 điều kiện §4.9.1** tại cả `BEGIN` và `COMMIT`:
  1. Authenticated Machine HMI (`HMI_PENDANT` / `HMI_KUKA` / `HMI_COBOT`, `hmi_session_authenticated == true`; chặn `TEACHING_PROPOSAL_ONLY`, `STUDIO_READONLY`, `DIAGNOSTIC_READONLY`, `UNSPECIFIED_OR_UNAUTHENTICATED`, chặn client-supplied approval identity & legacy 2-boolean freeze)
  2. `role_auth_source == RoleAuthSource::CONFIGURED` (chặn tuyệt đối `SIM_DEFAULT` và `NONE`)
  3. `operation_mode == OperationMode::MANUAL_T1` (chặn `MANUAL_T2`, `AUTO`, `EXT`, enum sai)
  4. `has_verified_role && user_role == AuthRole::EXPERT` (chặn tuyệt đối `ADMIN`, không tự nâng quyền)
  5. `strict_mastership_policy && mastership_active && mastership_remaining_ttl_ms > 0 && mastership_remaining_ttl_ms <= 10000`
  6. `owner_client_id` hợp lệ & khớp `mastership_owner_client_id` (và khớp `tx.owner_client_id` tại `COMMIT`)
  7. `operator_session_id` hợp lệ phía server (và khớp `tx.operator_session_id` tại `COMMIT`)
  8. `mastership_epoch > 0` (và khớp `tx.mastership_epoch` tại `COMMIT`)
  9. `daemon_boot_epoch > 0` (và khớp `tx.daemon_boot_epoch` tại `COMMIT`)
  10. `draft_revision > 0` (và CAS khớp `tx.draft_revision` tại `COMMIT`)
  11. `preview_hash` hex64 hợp lệ (và khớp `tx.preview_hash` + xác thực trực tiếp `TeachingPreviewArtifact` `CF07B` khi được cung cấp)
  12. `world_id` hợp lệ & `world_revision > 0` (và khớp `tx.world_id`/`tx.world_revision` tại `COMMIT`)
  13. Đủ 7 `TeachingExecutionPins` (`execution_backend == "SIM_ONLY"`, `VerifyTeachingExecutionPinsMatch`) + `draft_sha256`, `scene_geometry_hash`, `recipe_content_hash`, `trajectory_digest_sha256` + đối chiếu `SkillTemplateRecord` `skill-template/1.1` (`SH08`) khi được cung cấp
  14. `payload_verified == true`
  15. `!safety_fault_active && !estop_active`
  16. `!active_motion`
  17. `!live_arc_active`
  18. `audit_available == true`

### `D2-A` — Challenge Một Lần 256-bit, Constant-Time Verify & TTL `120 s`
- Sinh `one_time_challenge` 256-bit (64 hex lowercase) bằng 2 lần gọi `ControlAuthorityManager::GenerateCsprngTokenHex32` (xóa sạch bộ nhớ tạm qua `RoleAuthStore::WipeString`).
- Không lưu plaintext challenge trong `TeachingApprovalTransaction`; chỉ lưu `challenge_digest = SHA-256("teaching-approval-challenge/1.0\0" || <len>:<approval_id>| || <len>:<operation_id>| || <len>:<operator_session_id>| || <len>:<challenge>|)` (length-prefixed domain separation chống va chạm ranh giới).
- Đối chiếu constant-time 32-byte qua `RoleAuthStore::HexDecode` + `RoleAuthStore::ConstantTimeEquals32` (RAII zero-wipe mọi buffer trung gian).
- Giới hạn sai challenge tối đa `kMaxFailedChallengeAttempts = 3u` trước khi tự động vô hiệu hóa (`INVALIDATED` + burn challenge).
- Tiêu thụ nguyên tử (`challenge_consumed = true`) trước khi gọi commit sink / publish `APPROVED`; cấm tái sử dụng sau `APPROVED`, `REJECTED`, `EXPIRED`, `INVALIDATED`.
- TTL mặc định & tối đa `120 s` (`kDefaultTeachingApprovalTtlNs = 120e9`, tối thiểu `1 s`), chống tràn `uint64_t` và chống lùi đồng hồ đơn điệu (`now_monotonic_ns < last_observed_now_ns_`). TTL 120 s hoàn toàn độc lập, không gia hạn mastership TTL.

### `D3-A` — Mutex-Protected CAS & `ITeachingApprovalCommitSink` Hook sạch cho `SH10`
- `TeachingApprovalTransactionManager` dùng `std::mutex` bảo vệ nguyên tử toàn chu trình `BEGIN` / `COMMIT` / `REJECT` / `EXPIRE` / `INVALIDATE` / `VerifyApprovedExecutionPermission` (chống race G5-08/G5-10 giữa `COMMIT` và E-stop/mất lease).
- Giữa trạng thái `COMMITTING` và `APPROVED`, gọi `ITeachingApprovalCommitSink::PersistCommittedApproval(tx, receipt_id, &det)` nếu có (mặc định in-memory receipt khi `SH10` chưa gắn). Nếu sink thất bại hoặc trả receipt rỗng/không hợp lệ, chuyển fail-closed sang `INVALIDATED` (`PERSISTENCE_FAILED`, `challenge_consumed = true`), tuyệt đối không publish `APPROVED`.
- Nhờ hook này, `SH10` chỉ cần `[MODIFY] src/planning/TeachingApprovalTransaction.cpp` đúng nguyên văn spec §4.9 mà không sửa `.hpp`.

---

## 3. Kế hoạch Kiểm chứng `R3`
1. **Hygiene:** physical lines `.hpp < 100 L`, `TeachingApprovalTransaction.cpp <= 420 L`, `TeachingApprovalGuards.cpp <= 350 L`, `PRODUCT_DIFF_LINES <= 780`, `100%` CRLF, `0` forbidden tokens, `git diff --check = 0`, compile-time isolation check.
2. **GCC 14.2 strict (`-std=c++17 -Wall -Wextra -Wpedantic -Werror -fsyntax-only`):** `5/5 PASS`.
3. **MSVC 2022 x64 Release `/W4 /WX`:** build `25/25` targets `0W/0E` trong `sh09-build`.
4. **4 nhóm test `R3` (`test_teaching_approval_guards --gtest_repeat=3`):**
   - Unit (đủ 18/18 điều kiện tại cả `BEGIN` & `COMMIT`, anti-bypass, challenge/TTL, tích hợp thật `CF07B` + `SH08`, `ITeachingApprovalCommitSink` fail/pass, self-aliasing, race đa luồng)
   - Property (18-bit fault mask + FSM transition matrix + challenge/clock oracle)
   - Fuzz (`>= 12,000` mutations, `0` crash / `0` throw / `0` bypass)
   - Timing (10-iter warmup, `guard_eval_ok p50<20/p99<100 µs`, `guard_eval_reject p50<10/p99<50 µs`, `begin_commit p50<150/p99<600 µs`, `invalidate p50<10/p99<50 µs`)
5. **CTest (`AR 7/7` + `16` teaching suites = `23/23`, `LEAKED_DAEMON_PROCS = 0`)** & **`./scripts/gate_local.sh --strict` (`9/9`)**.
6. **Independent Dual Read-Only Review:** `brand-spec-reviewer` + `brand-code-reviewer` đạt **`2/2 VERDICT: READY`** (`0 BLOCKER / 0 MAJOR`).
7. **1 Local Commit** trên `r3/ai-teach-01-sh09-approval-transaction`, **`HOLD` merge** vào root `repo-controller-app main @ b46bd7c` chờ Human Safety Review (`R3 Simulation`).

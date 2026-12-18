# Checkpoint — `AI-TEACH-01-SH11` (`R3` — `TeachingSafetyInterlock`, Unit `7/12` Mốc `M2`)

- **Trạng thái:** `COMMITTED_ISOLATED_BRANCH_HOLD_HSR_SIM`
- **Last updated:** 2026-12-18
- **Repo / Base / Commit:**
  - Repo: `repo-controller-app` (root giữ nguyên untouched trên nhánh song song của người dùng `r3b/cross-repo-olp-sync`; ref `main` của root giữ nguyên tại `1dac9f17457e2b553e3122c885113c5d50d7b127`)
  - Base commit: `1c88aa5062556ec3e5a7515bd61f4d9b30156699` (`AI-TEACH-01-CF08C` — đã được chủ dự án ký duyệt Human Safety Review `R3 Simulation` theo Phương án `M1`, chờ hợp nhất `--no-ff` vào root `main` khi root quay về `main` sạch)
  - Isolated branch: `r3/ai-teach-01-sh11-safety-interlock`
  - Isolated worktree: `debug_output/AI-TEACH-01/sh11-controller-wt`
  - Isolated build tree: `debug_output/AI-TEACH-01/sh11-build`
  - Commit SHA: **`3242d41ab64191deab3db1f3611ec65f476d296d`** (`3242d41`, `TREE_SHA = 8fdcc3c4b705202e5c42a3b028a333f95ec90854`, `WT_POST_DIRTY = 0`)
- **Truy vết Mốc & Final Goal (`docs/plans/AI-TEACH-01-MILESTONES.md`):**
  - Đang ở **Mốc `M2`** (`Unit 7/12`: `SH08 @ b46bd7c` ✅ → `SH09 @ 059264e` ✅ → `SH10 @ 6170c4a` ✅ → `CF08 @ e3a48ed` ✅ → `CF08B @ 1dac9f1` ✅ → `CF08C @ 1c88aa5` ✅ HSR Approved [M1] → **`SH11 @ 3242d41` ⏸ HOLD HSR `R3 Sim`** → còn `5` units `CF09`, `CF10`, `CF11`, `SH12`, `SH13` tới đợt **Live Daemon E2E Verify** cuối Mốc `M2`).
  - Mắt xích vừa hoàn tất trong chuỗi `Chat → JSON → Verify 3D → Approve → Replay`: bộ điều phối khóa liên động an toàn runtime **`TeachingSafetyInterlock`** tách chặt 3 tầng (`Global Cell Safety` > `HMI Mastership/Session/Role` > `Teaching Proposal Session Disconnect`), khóa mức liên tục (level-blocking) fail-closed từ lúc khởi tạo, cắt tức thì preview worker / approval challenge / pose-reverified grant / SIM trace replay và đảm bảo tuyệt đối `0` auto-resume / `0` auto-replay.

---

## 1. Phạm vi 7 Tệp & Thiết kế Đã Khóa (`D1-A`, `D2-A`, `D3-A`)

1. `[NEW] include/robotcontroller/exec/TeachingSafetyInterlock.hpp` (`90 L < 100 L`, `100%` CRLF, `0 friend`, `0 <windows.h>`, `0 <nlohmann/json.hpp>`, SHA-256 `f184ee8948ea80b6d9a5211ee821211a2ae4388c738a0d946cf295c4232024ae`)
2. `[NEW] src/exec/TeachingSafetyInterlock.cpp` (`351 L <= 370 L < 500 L`, `100%` CRLF, 25 inline `!IsComplete` `static_assert`s + macro guards, SHA-256 `9811ca588b0ca888caebf84820481297d201bcdbff520dabe7ab365d9e3fd2d9`)
3. `[MODIFY] include/robotcontroller/exec/TeachingOperationManager.hpp` (`99 L <= 99 L < 100 L`, diff `+2/-1 = 3 L <= 8 L`, `0` `#include` mới, `100%` CRLF, SHA-256 `99012aecc3f185ebd33d9310f9d60543d4f6cfd83c501a90179a1ce8735501ba`)
4. `[MODIFY] src/exec/TeachingOperationManager.cpp` (`497 L <= 498 L < 500 L`, diff `+40/-16 = 56 L <= 60 L`, `100%` CRLF, SHA-256 `a19ed78822770677e45236d0d777937ae3581ed01f269f26eb6091906da5aaba`)
5. `[MODIFY] include/robotcontroller/ipc/ControllerDaemonHost.hpp` (`99 L <= 99 L < 100 L`, diff `+5/-4 = 9 L <= 10 L`, `0` `#include` mới, bảo toàn `services_ready = false` & `capability_enabled = false`, `100%` CRLF, SHA-256 `7332f76b26b665937080918b9d3dbd58193fdcfa1757b5f55861707c4ff2ff72`)
6. `[MODIFY] src/ipc/ControllerDaemonHost.cpp` (`648 L <= 648 L`, diff `+43/-6 = 49 L <= 50 L`, `100%` CRLF, SHA-256 `417569130939410c5f3eeaa3fe57544ddc41de8d6d6b7e9693f23be4d7e1a77a`)
7. `[NEW] tests/test_teaching_safety_interlock.cpp` (`2263 L`, đủ 4 nhóm `R3`, `100%` CRLF, SHA-256 `1b637b8aeb9bde801542e7c42ee3174ccaa0df51084456effb3dc634c88053a0`)

- **Tổng `PRODUCT_DIFF_LINES`:** `90 + 351 + 3 + 56 + 9 + 49 = 558 <= 780 < 800 L` (`0` sửa `CMakeLists.txt` / `TeachingBootPolicy.cpp` / `TeachingRestrictedEndpoint` / `ControlAuthorityManager` / `TeachingTraceReplay` / `TeachingPoseReverification` / `TeachingPreviewWorker` / `TeachingApprovalTransaction` / `TeachingOperationTransitions` / `IpcDispatcher` / 8 sibling code repos / 9 file niêm phong).
- **Tóm tắt 3 chốt kỹ thuật:**
  - **`D1-A`:** `TeachingSafetyInterlock.{hpp,cpp}` cô lập phần cứng/IPC/OS/JSON ở mức compile-time (`25` SFINAE `!IsComplete` tại `debug_output/AI-TEACH-01/sh11_header_isolation_check.cpp` + nội tuyến trong `TeachingSafetyInterlock.cpp`). `ControllerDaemonHost` cung cấp `AttachTeachingSafetyInterlock` an toàn dưới `state_mtx_` khi `!active_session_` và RAII `InitFailG` bảo đảm mọi nhánh lỗi sớm trong `InitializeOnOwnerThread()` đều kích hoạt `StepTeachingInterlock(true)` (`DAEMON_RESTART`).
  - **`D2-A`:** Phân tách 3 tầng interlock: (1) Global Cell Safety (`ESTOP_ASSERTED` > `DAEMON_RESTART` > `SAFETY_FAULT` [drive/runner/weld/D3 fault, `live_arc_active`, `!audit_available`, active cell motion khi `REPLAYING`] > `MODE_CHANGED` rời `MANUAL_T1`) với phát hiện sườn lên bitmask leo thang tức thì sang `INVALIDATED` trên toàn bộ `16/16` operation states & `7/7` approval states; (2) HMI Mastership/Session/Role (`HMI_DISCONNECTED` / `LEASE_TAKEOVER` / `LEASE_EXPIRED` / `LEASE_RELEASED` ưu tiên trước `ROLE_CHANGED`, kèm watermark `last_invalidated_hmi_epoch` xử lý cả cửa sổ acquire+expire giữa 2 chu kỳ và `OverlayLiveApprovalGates` kiểm khớp `session_id`/`epoch`/`owner`) thu hồi mọi approval/pose-grant/replay HMI mà giữ sống nháp `CREATED..PREVIEW_READY` chưa duyệt của `TEACHING_PROPOSAL_ONLY`; (3) Teaching Session Disconnect/Pipe Reset/Endpoint Fault hủy sạch đề xuất dở dang + blacklist phiên `dead_teach_sess` (kể cả phiên ephemeral 0-op đứt trong cùng burst) mà không chạm `APPROVED_SIM`/`REPLAYING` của HMI.
  - **`D3-A`:** Khóa mức liên tục ngay từ constructor (`SetSafetyGateBlocked(true, ESTOP_ASSERTED, true)`), chặn cả lệnh mới lẫn idempotency replay của lệnh đã commit khi `safety_gate_blocked` hoặc `hmi_authority_blocked` đang bật, kiểm hậu mở khóa `IsHmiPostGateBlocked` trên `FinishApproval`/`StartSimulation`/`ReverifyApprovedPose`, xóa lỗi chỉ mở cho operation mới (`0` auto-resume / `0` auto-replay), và giữ đồ thị khóa một chiều phi chu trình (`0` AB-BA deadlock).

---

## 2. Bằng chứng Kiểm chứng Sau Lần Sửa Cuối (100% đồng bộ commit `3242d41`)

Toàn bộ kiểm chứng dưới đây chạy sau lần sửa code cuối cùng, trên cùng bộ mã nguồn (`7/7` SHA-256 khớp tuyệt đối commit `3242d41ab64191deab3db1f3611ec65f476d296d`) và cùng bộ binary MSVC 2022 x64 Release `/W4 /WX` (`robotcore_controller.lib = 17c6ba2e...fc8af695`, `robotcontroller_daemon.exe = 585f16b4...c6215cf3...bf3f48001`, `test_teaching_safety_interlock.exe = 4cda2112...e35f027...081937eeb`, `LEAKED_DAEMON_PROCS = 0`):

1. **Hygiene (`debug_output/AI-TEACH-01/sh11_hygiene.log`):**
   - `STATUS_FILES = 7`, `100% CRLF` (`bare_lf = 0`), `GIT_DIFF_CHECK_RC = 0`, `PRODUCT_DIFF_LINES = 558 <= 780 < 800`, `HYGIENE_ALL_PASS = True`.
2. **GCC 14.2.0 Strict & Compile-Time Isolation (`debug_output/AI-TEACH-01/sh11_gcc14_strict.log`):**
   - `-std=c++17 -Wall -Wextra -Wpedantic -Werror -fsyntax-only` **`5/5` TUs `EXIT = 0`** (`sh11_header_isolation_check.cpp` [25 `!IsComplete` + macro guards], `TeachingSafetyInterlock.cpp`, `TeachingOperationManager.cpp`, `ControllerDaemonHost.cpp`, `test_teaching_safety_interlock.cpp`), **`GCC14_STRICT_ALL_PASS = True`**.
3. **MSVC 2022 x64 Release `/W4 /WX` (`debug_output/AI-TEACH-01/sh11_msvc_build.log`):**
   - **`MSVC_EXIT = 0`, `BUILT_TARGETS = 86/86`, `WARNINGS = 0`, `ERRORS = 0`**.
4. **5× `--gtest_repeat=3` Suites (`RC = 0`, `LEAKED_DAEMON_PROCS = 0`):**
   - `test_teaching_safety_interlock.exe --gtest_repeat=3` (`debug_output/AI-TEACH-01/sh11_repeat3.log`): **`RC = 0`, `27/27 PASS (9/9 × 3)`** (`129.79 s`, ~`41.5–45.4 s`/lượt `< 60 s`, `LEAKED_DAEMON_PROCS = 0`).
   - Regression `test_teaching_trace_replay.exe --gtest_repeat=3` (`debug_output/AI-TEACH-01/sh11_cf08c_repeat3.log`): **`RC = 0`, `27/27 PASS`** (`111.42 s`, `LEAKED_DAEMON_PROCS = 0`).
   - Regression `test_teaching_operation_lifecycle.exe --gtest_repeat=3` (`debug_output/AI-TEACH-01/sh11_cf08_repeat3.log`): **`RC = 0`, `21/21 PASS`** (`92.54 s`, `LEAKED_DAEMON_PROCS = 0`).
   - Regression `test_teaching_boot_policy.exe --gtest_repeat=3` (`debug_output/AI-TEACH-01/sh11_sh04_repeat3.log`): **`RC = 0`, `24/24 PASS`** (`17.64 s`, `LEAKED_DAEMON_PROCS = 0`).
   - Regression `test_teaching_authority.exe --gtest_repeat=3` (`debug_output/AI-TEACH-01/sh11_sh01_repeat3.log`): **`RC = 0`, `18/18 PASS`** (`19.91 s`, `LEAKED_DAEMON_PROCS = 0`).
5. **Single-Shot CTest `29/29` (`AR 7/7` + `22` teaching suites, `debug_output/AI-TEACH-01/sh11_ctest29_29of29.log`):**
   - **`SINGLE_SHOT_29OF29_RC = 0`, `29/29 PASS (100%, 0 tests failed out of 29)`**, `343.10 s`, **`#68 test_teaching_safety_interlock = 42.15 s << 60 s`**, `#72 test_teaching_trace_replay = 48.14 s`, `#64 test_teaching_operation_lifecycle = 31.18 s`, `#57 test_teaching_boot_policy = 6.16 s`, `#56 test_teaching_authority = 8.58 s`, **`LEAKED_DAEMON_PROCS = 0`**.
6. **Strict Local Gate (`./scripts/gate_local.sh --strict`, `debug_output/AI-TEACH-01/sh11_gate_strict.log`):**
   - **`GATE_RC = 0`**, **`LOCAL_GATE: PASS`** (`143.18 s`, `BOOSTED = 0`, `Protected checksums: 9/9 PASS`, `repo-contracts: 7/7 PASS`, `repo-core-kernel: 44/44 PASS`, `repo-hardware: 9/9 PASS`). *(Bảo lưu nguyên vẹn log 2 lượt tiền chạy khi `MsMpEng`/`WmiPrvSE` chiếm `60–100%` CPU trên Windows Non-RT tại `sh11_gate_strict_cpu_spike_run{1,2}.log` với `0` xóa log, `0` sửa code, `0` nới ngưỡng.)*
7. **Independent Dual Read-Only Review (`R3`, Round 1 → Round 2 `2/2 VERDICT: READY`, `0 BLOCKER / 0 MAJOR`):**
   - Round 1: `brand-spec-reviewer` (`124aaacb-1653-43e2-aefb-b6ed40d5f157`: `0B / 2M / 2m NOT_READY`, findings `F1`–`F4`) — đã vá triệt để 100% toàn bộ `F1`–`F4` và bổ sung regression tests tương ứng.
   - **Round 2 Final (`2/2 VERDICT: READY`, `0 BLOCKER / 0 MAJOR`):**
     - `brand-spec-reviewer` (`124aaacb-1653-43e2-aefb-b6ed40d5f157`): **`0 BLOCKER / 0 MAJOR / 0 MINOR — VERDICT: READY`**.
     - `brand-code-reviewer` (`54ca96a7-5aa7-4b51-9a15-48f0fa28c36d`): **`0 BLOCKER / 0 MAJOR / 3 MINOR — VERDICT: READY`** (3 điểm `MINOR-1..3` phi-chặn đã ghi vào `DEBT.md` tại `AI-TEACH-01-SH11-DEBT-01`).
8. **Post-Commit Audit (`debug_output/AI-TEACH-01/sh11_post_commit.log`):**
   - `COMMIT_SHA = 3242d41ab64191deab3db1f3611ec65f476d296d`, `PARENT_SHA = 1c88aa5062556ec3e5a7515bd61f4d9b30156699` (`PARENT_MATCH_BASE = True`), `TREE_SHA = 8fdcc3c4b705202e5c42a3b028a333f95ec90854`, `COMMITTED_FILES_COUNT = 7`, `POST_SHA256_ALL_MATCH = True`, `WT_POST_DIRTY = 0`, `ROOT_MAIN_REF = 1dac9f17457e2b553e3122c885113c5d50d7b127`, `CF08C_WT_CLEAN_AT_1C88AA5 = True`, `PROTECTED_CHECKSUMS_OK = 9/9`, `LEAKED_DAEMON_PROCS = 0`, **`POST_COMMIT_AUDIT_VERDICT = PASS`**.

---

## 3. Giới hạn, Sổ nợ & Bước Kế tiếp

- **Trạng thái Merge (`HOLD`):** Commit `3242d41ab64191deab3db1f3611ec65f476d296d` nằm trên nhánh cô lập `r3/ai-teach-01-sh11-safety-interlock` tại `debug_output/AI-TEACH-01/sh11-controller-wt`; **`HOLD` merge vào root `repo-controller-app main` chờ chủ dự án ký duyệt Human Safety Review (`R3 Simulation`)** (và hợp nhất tuần tự `CF08C @ 1c88aa5` [đã ký HSR theo Phương án `M1`] + `SH11 @ 3242d41` vào root `main` khi root `repo-controller-app` quay về `main` sạch).
- **Sổ nợ mới (`DEBT.md`):** `AI-TEACH-01-SH11-DEBT-01` (`P3`, `OPEN / NON-BLOCKING`, 3 mục `Code R2 MINOR-1..3`).
- **Giữ nguyên bất biến & giới hạn:** `0` xóa file/worktree, `0` push remote, `Blocker B1 = OPEN` (đã đóng B2/B3/B4 trên SIM), `PENDING_TWO_ACCOUNT_WIN_FIXTURE`, `PENDING_REMOTE_SMB_FIXTURE`, `PENDING_LINUX_HW`, `hardware_validated=false`, `live_arc_execution_authorized=false`, `services_ready=false`, `capability_enabled=false`.
- **Bước kế tiếp:** Trình chủ dự án ký duyệt **Human Safety Review (`R3 Simulation`)** cho `AI-TEACH-01-SH11` (`3242d41`) và lập đề xuất Scope Fence (chỉ đọc) cho Unit thứ 8 (`8/12`) của **Mốc `M2`**: **`AI-TEACH-01-CF09`**.

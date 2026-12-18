# E2-U4-ZMQ-IPC checkpoint — Non-RT ZeroMQ `ipc/1.0` Adapter & End-to-End Milestone E2 Slice

Trạng thái: COMMITTED_LOCAL; STRICT_GATE_PASS; SUBAGENT_REVIEW_PASS; PENDING_HUMAN_SAFETY_REVIEW_R3; PENDING_LINUX_HW
Last updated: 2026-11-23

## Authorization & Isolated Branch
- **Workflow:** Antigravity V4 (`AGENTS.md` sau `ORCH-11`, trực tiếp + native read-only `brand-spec-reviewer` & `brand-code-reviewer`).
- **Batch:** Batch B5 (`E2-APP-B5-V4` / `RF-09`), Unit 4/4, `local_commit: true`, đã duyệt ngoại lệ hẹp 6 files.
- **Risk:** `R3` (ranh giới `C02` `ipc/1.0` ZeroMQ `REP`/`PUB`, phân quyền lệnh qua `SafetyShield`, xử lý mất kết nối/jog-watchdog và quảng bá `SAFETY_EVENT`/`JOB_PROGRESS`; bắt buộc human safety review trước merge/hardware).
- **Repo / Worktree / Branch:** `repo-controller-app` tại `debug_output/E2-APP-B5-V4/u4-zmq-ipc-wt/repo-controller-app`, nhánh `e2/app-zmq-ipc`.
- **Parent commit:** `d9c08082ba62255fe321c50ea4b1de00fe8bc32c` (`e2/app-job-lifecycle`).
- **Local commit:** `22bc2c6c8bfde14a8df141695950cdfba3f0c893` (`local_commit: true`, không push/merge/hardware).
- **Relocated SDK Producers (read-only):** `robotcontracts 0.1.0` @ `be960cf7c5af539b2f7774121e24e288a37c6256`, `robotcore_kernel 0.2.0` @ `77a145a54b238fb17fd59f9ffd11dac9402d9b0c`.

## Files & Diff Summary (6 files, +745/-27 = 772 lines <= 800, 0 sửa CMakeLists.txt, 0 xóa file)
1. `include/robotcontroller/ipc/IpcEnvelope.hpp` *(53 dòng < 100)*: khai báo `IpcErrorCode`, `IpcEnvelope`, `IpcWorkspaceConfig`, `ParseRequestEnvelope`, `SerializeEnvelope`, `SyncFaultLatchToJobs` và `IpcDispatcher` (`kMaxMessageBytes = 65536`).
2. `include/robotcontroller/ipc/ZmqIpcServer.hpp` *(35 dòng < 100)*: khai báo `ZmqIpcServer` (`REP` + `PUB`, `Start`/`Stop`, `PollOnce`, `StepControllerCycle`, `PublishStatusSnapshot`).
3. `src/ipc/IpcDispatcher.cpp` *(322 dòng < 500)*: kiểm tra chặt envelope `ipc/1.x` không throw (chặn `> 64 KiB`, thiếu `schema_version` / legacy UTC, `major != 1`, tràn `ts_ms`/`joint_idx` `UINT64_MAX`, path traversal & tên thiết bị DOS Windows), chặn mọi lệnh giả mạo clear E-stop/fault/shield (`FORBIDDEN_SAFETY_OVERRIDE`), probe phần cứng trực tiếp khi `IDLE`, kiểm tĩnh `VerifyPoseShield` cho `JOG_JOINT`, đồng bộ `SyncFaultLatchToJobs`, định tuyến đủ 17 message types E2 và ghi `UiEvent` (D8).
4. `src/ipc/ZmqIpcServer.cpp` *(105 dòng < 500)*: cấu hình `linger = 0`, `maxmsgsize = 1 MiB`, rút cạn multipart frames trước khi từ chối fail-closed (`0` lệch pha `EFSM`), cắt hậu tố `'\0'` ở `last_endpoint`, và phát quảng bá `SAFETY_EVENT`, `JOB_PROGRESS`, `STATUS` trên kênh `PUB`.
5. `README.md` *(+9/-27 = 36 diff dòng, tổng 13 dòng)*: cập nhật trạng thái baseline E2 trên SDK `0.2.0`, bỏ các link gãy và ghi rõ danh mục `DEFER` sang E3+ cùng nhãn `PENDING_HUMAN_SAFETY_REVIEW_R3; PENDING_LINUX_HW`.
6. `tests/test_ipc_e2e_slice.cpp` *(221 dòng < 500)*: kiểm chứng trên cả `inproc://` lẫn `tcp://127.0.0.1:0` ephemeral port cho multipart 2 frames, `> 64 KiB`, frame rỗng, forward-compat `ipc/1.1`, legacy UTC, `ipc/2.0`/`0.9`, `UINT64_MAX`, path traversal / DOS `"CON"`, `CLEAR_E_STOP`/`DISABLE_SHIELD`, 1.000-iteration fuzz (`0` crash), full E2 slice (`SELECT_ROBOT_MODEL -> MANUAL_T1 -> JOG -> RECORD/SAVE -> AUTO -> LOAD -> START -> PAUSE -> RESUME -> req.close() disconnect -> COMPLETED` với sai số FK `< 1e-4 mm`), phi-vacuous `PING` @ chu kỳ 20 & 40 không gia hạn `jog_watchdog_ns = 50 ms` (`STOPPING_HOLD` đúng chu kỳ 51), unpolled E-stop khi `IDLE`, và E-stop khi `PAUSED` chốt `JobState::FAULTED` + phát `SAFETY_EVENT` & `JOB_PROGRESS(FAULTED)` + kiểm chứng `critical_safety.jsonl` & `ui_events.jsonl`.

## Verification Evidence (Windows/MSVC Release `/W4 /WX`, VS 17 2022 x64, MSVC 19.40)
- **Clean Rebuild & CTest (`u4_clean_build.log`, `u4_ctest.log`):** `--clean-first` 0 warning / 0 error; **4/4 CTest PASS** (`test_dataplane_jsonl`, `test_ipc_e2e_slice`, `test_job_lifecycle`, `test_motion_jog_sim`).
- **Strict Local Gate (`u4_gate_strict.log`):** `./scripts/gate_local.sh --strict` **PASS** (`Protected checksums: 9/9 PASS`, `0` RT token cấm, `2/2 + 17/17 + 4/4` CTest PASS).
- **Zero-Leak Audit (`u4_checks.json`):** **`0` path leaks** trên **93 files**.
- **Native Subagent Cross-Review (Read-Only):**
  - Vòng 1: `brand-spec-reviewer` FAIL (`0/1/4`); `brand-code-reviewer` FAIL (`0/4/1`).
  - Sau khi xử lý triệt để toàn bộ findings và re-verify:
    - `brand-spec-reviewer` (Vòng 2): **PASS** (`0 BLOCKER`, `0 MAJOR`, `0 MINOR`).
    - `brand-code-reviewer` (Vòng 2): **PASS** (`0 BLOCKER`, `0 MAJOR`, `0 MINOR`).

## Limits & Milestone Disposition
- **Hoàn tất trọn vẹn Batch B5 (`E2-APP-B5-V4` / Milestone E2 `RF-09` Non-RT IPC + Job + Jog/Motion-Sim + Data-Plane JSONL foundation) trên chuỗi nhánh isolated của `repo-controller-app`** (`e2/app-zmq-ipc` @ `22bc2c6c8bfde14a8df141695950cdfba3f0c893`).
- Bắt buộc **human safety review (`R3`)** cho `U2`–`U4` trước merge/hardware; giữ nguyên `PENDING_LINUX_HW`.

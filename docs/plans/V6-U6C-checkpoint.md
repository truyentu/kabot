# Checkpoint: Unit V6-U6C (`V6-U6C-D2-FT-LOGGER-AND-FT-STATUS-PARITY`)

- **Trạng thái:** `COMMITTED_LOCAL_READY` *(1 local commit sạch trên mỗi nhánh worktree đã duyệt; `2/2` Round-2 Dual Independent Read-Only Review `VERDICT: READY` [`0 BLOCKER / 0 MAJOR`]; `0` merge `main`, `0` push remote, `9/9` root code repos `dirty = 0`; giữ nguyên **`PENDING_LINUX_HW`**)*
- **Last updated:** 2026-12-08
- **Risk Tier:** `R2` (Non-RT Data Plane D2 logger, read-only commanded-joint accessor, D2 retention archival, Python Flywheel F/T bitmask parity & Live 2-Daemon E2E — Antigravity V4 `AGENTS.md` #11–#14)
- **Tài liệu liên quan:** [V6-U6C.md](V6-U6C.md), [HYBRID-AI-V6-RND-MASTER-PLAN.md](HYBRID-AI-V6-RND-MASTER-PLAN.md), [V6-W2-CONSOLIDATION-R3-SIGNOFF-checkpoint.md](V6-W2-CONSOLIDATION-R3-SIGNOFF-checkpoint.md), [CURRENT_STATE.md](../../CURRENT_STATE.md), [DEBT.md](../../DEBT.md)

---

## 1. Commits Cục Bộ, Worktrees & Ngân Sách Diff

| Repo | Worktree / Nhánh | Parent SHA (Root Consolidated) | Commit SHA (`V6-U6C`) | Diff Stats | `PROD_DIFF` | Trạng thái |
|---|---|---|---|---|---:|---|
| `repo-controller-app` | `debug_output/HYBRID-AI-V6-RND/v6-u6c-controller-d2-wt`<br>`v6/u6c-controller-d2-logger` | `e836486ae05f22d707330501cf21513c8a2fe4a8` | **`865987bc3920747e08c061957a8f8e0bfcd020cf`** | `10 files, +1484/-14` (`7` tracked + `3` new) | `426` (`94` tracked + `332` new) | `clean (dirty=0)` |
| `repo-perception-ai` | `debug_output/HYBRID-AI-V6-RND/v6-u6c-perception-d2-wt`<br>`v6/u6c-perception-d2-parity` | `1226997a6b4c2beab3cd1988f2922ecb40fb9a41` | **`08be6757b393831dd5d767bd5e8aa1a38b259f1f`** | `3 files, +394/-91` | `42` (`+33/-9` `lerobot_converter.py`) | `clean (dirty=0)` |
| **Tổng** | **2 worktrees** | — | — | `13 files` | **`468 <= 500 <= 800`** | `git diff --cached --check RC=0` |

- **Kích thước public headers (`< 100 L`):** `ForceTorqueLogger.hpp = 59 L`, `VlaServoStreamEngine.hpp = 92 L`, `MotionSimRunner.hpp = 99 L`, `ControllerDaemonHost.hpp = 95 L`.
- **Kích thước nguồn cốt lõi:** `ForceTorqueLogger.cpp = 273 L`, `VlaServoStreamEngine.cpp = 335 L`, `MotionSimRunner.cpp = 500 L <= 500 L`, `ControllerDaemonHost.cpp = 568 L`, `SessionEventLogger.cpp = 472 L`, `flywheel/lerobot_converter.py = 598 L`.
- **Biên giới Scope OUT (100% bảo toàn):** `0` sửa 3 repo lõi (`repo-contracts`, `repo-core-kernel`, `repo-hardware`), `0` sửa 4 repo HMI (`repo-hmi*`), `0` sửa `9/9` file niêm phong, `0` sửa `ADR-001..011`, `0` sửa `CMakeLists.txt`, `0` xóa file (giữ nguyên cả thư mục staging USB `F:\grc_tmp\v6-u6c-ctrl-build`), `9/9` root code repos `dirty = 0` & giữ nguyên HEAD.

---

## 2. Các Hạng Mục Đã Hoàn Thành & Audit Trail Minh Bạch

1. **`ForceTorqueLogger` (`ForceTorqueLogger.{hpp,cpp}` — đóng `V6-U6A-DEBT-01` #1):**
   - Ghi luồng D2 `force_d2.jsonl` (`ft-wrench-d2/0.1`: `ts_ns`, `seq`, `frame`, `status`, `status_flags`, `wrench_tcp_comp_n_nm[6]`, `wrench_sensor_n_nm[6]`), giữ mở `std::ofstream` bền (mở lười ở mẫu đầu tiên), chuẩn hóa `lexically_normal()` (cắt trailing slash/dot) và tiền kiểm `symlink_status(check_dir)` **trước** `create_directories(check_dir)` (chặn cả NTFS directory junction/symlink sống lẫn dangling trước khi tạo thư mục) + hậu kiểm `directory` và kiểm `symlink_status` trên `force_d2.jsonl`.
   - `FormatFtStatusFlags`, `IsFtStatusFaultFlags`, `FromAbiFeedback` tự validate fail-closed, và `ReadRecordsJsonl` giới hạn `16384 B`/dòng giữ nguyên `out` khi lỗi.
2. **Nối `ControllerDaemonHost` & Truy Vết Lớp Cận-RT `VlaServoStreamEngine` (`R3` Observability-Only Traceability per Spec `MINOR-1`):**
   - **Audit trail minh bạch:** `VlaServoStreamEngine.{hpp,cpp}` thuộc lớp `V6-U6A` (`R3`) có tổng diff `+29/-4`. Cả 2 reviewer độc lập (`brand-spec-reviewer` & `brand-code-reviewer`) đã xác minh trực tiếp **100% thay đổi chỉ mang tính quan sát** (`LastFtFeedback()`, `FtSampleCount()`, `HasFtSource()`, `FtWrenchFrameName()`, `MarkFdccFtFault`, `had_non_finite`, `ft_stale`, `FT_STATUS_FAULT` cập nhật **duy nhất** `last_ft_.status_flags`; hoàn toàn `noexcept`, `0`-heap, `O(1)`), **0 thay đổi** lên `ft_fb`, `EnterStop2`, `FDCC`, `CBF`, hay `SafetyShield`.
   - `FtWrenchFrameName()` ghi đúng `"base"` cho `ContactWallBench`/synthetic và 9-DOF `use_wp` tiền-xoay, `"tcp"` cho external `VLA_FRAME_TCP`, `"workpiece"` cho external `VLA_FRAME_WORKPIECE` khi `!use_wp` (đóng Round-1 `MAJOR-1`).
   - `ControllerDaemonHost::AppendD2SampleIfVlaFt` tôn trọng trạng thái cắt tải đĩa `> 90%` / `!disk_probe_valid` từ `d1_logger_->Health()` để bảo vệ 10% headroom cho `D10` `safety_events.jsonl`/`critical_safety.jsonl`, đồng bộ `0 ns` skew với `D1`, fail-closed `LOG_ERROR` khi I/O lỗi và đóng sạch ở `ShutdownOnOwnerThread`/`TeardownFailedInit` (đóng Round-1 `MAJOR-2`).
   - Lan truyền đầy đủ lỗi stateful `FdccAdmittance` (`FT_STALE`/`FT_FAULT`/`FT_OVERLOAD` tại `StepCartesian` & `StepJoint`), `VALID|OVERLOAD + NaN/Inf/stale/future`, và `VALID|FAULT` vào `last_ft_.status_flags` (đóng Round-1 `MAJOR-3`).
3. **`LastCommandedJointPositions11()` (`MotionSimRunner.{hpp,cpp}` — đóng `V6-U6A-DEBT-01` #3):**
   - Lưu lệnh `prep.command.q[0..nj-1]` sau `SafetyShield` với zero-tail `[nj..10] == 0.0`, bảo toàn giá trị hợp lệ trước khi `!prep.publish`, nối vào `ControllerDaemonHost::AppendD1Sample()` cho cả `cmd_q_rad` và `cmd_q11`.
4. **Archive `force_d2.jsonl` (`SessionEventLogger.cpp`):**
   - Thêm `"force_d2.jsonl"` vào `kArchivable[]` của `ApplyRetention` (rename sang `cold_archive/<session_id>/force_d2.jsonl`, bảo toàn `safety_events.jsonl` & `critical_safety.jsonl`, fail-closed symlink).
5. **Đồng bộ Bitmask `FT_STATUS_*` & Live 2-Daemon E2E (`lerobot_converter.py`, `test_lerobot_converter_v3.py`, `test_v6_u6_wave2_e2e.py` — đóng `V6-U6A-DEBT-01` #2 & `V6-U6B-DEBT-01` #5, #6):**
   - `_is_ft_fault_status`: chặn non-ASCII (`"VAL\u0131D"`), kiểm `parts == ["OK"]` trước cắt `"FT_STATUS_"` (bác `"FT_STATUS_OK"`), allowlist chặt (`"VALID"`, `"VALID|TARE_ACTIVE"`).
   - `_is_ft_fault_flags(sf, allow_zero=...)`: chấp nhận chỉ `FT_STATUS_VALID` (`1`) và `VALID|TARE_ACTIVE` (`9`), miễn trừ `sf == 0` chỉ khi tương thích ngược (`status == "OK"` hoặc Parquet legacy không cột `status`), cô lập `quarantine_force_anomaly` cho cặp mâu thuẫn `("VALID", 0)` kể cả trộn hàng.
   - Thêm fallback root daemon `repo-{controller-app,perception-ai}/build/Release/*.exe` (`V6-U6B-DEBT-01` #6), dọn guard `worker_started` (`V6-U6B-DEBT-01` #5), và thêm ca Live 2-Daemon E2E `D1+D2+D9 -> LeRobotDataset v3.0` (`frame == "base"`, skew `0 ns`, clean PASS vs overload quarantine).

---

## 3. Bằng Chứng Kiểm Chứng (Chạy Sau Lần Sửa Cuối Trên Đúng Nội Dung Commit)

1. **NVMe MSVC Release Build (`debug_output/HYBRID-AI-V6-RND/v6-u6c-ctrl-nvme-build`, link `reloc_w2_consolidated`):** `/W4 /WX /utf-8`, `/p:PreferredToolArchitecture=x64` → **`0W/0E`** (`50/50` targets gồm `robotcontroller_daemon.exe` & `49` test binaries).
2. **Controller GTest & Targeted CTest (NVMe):**
   - `test_v6_u6c_d2_ft_logger_and_cmd_q.exe --gtest_repeat=3`: **`15/15 PASS`** (`5 tests × 3 vòng`, `0` flake; phủ real NTFS junction `mklink /J` live & dangling, dynamic disk shedding `80% → 95% → 80%`, 9-DOF `FtWrenchFrameName`, stateful FDCC `FT_STALE`, `VALID|OVERLOAD + NaN/stale/future`).
   - Bộ **`25/25` CTest trọng tâm** (trên `49` binary đã build): `25/25 PASS` *(ghi nhận trung thực: dưới tải CPU nền `72–100%` từ tiến trình ngoài `dcam_vs6_tests`/`Desktop.S1.Tests`/`dotnet`, lượt Normal đạt `23/25` và `2/2` ca timing jitter `#17`/`#32` PASS ngay khi re-run riêng [`8.35 s`/`5.19 s`]; lượt ưu tiên `High` đạt `24/25` và `#10 test_continuous_weld_daemon_ipc` PASS `34.70 s` ở Normal & `33.94 s` khi re-run riêng)*.
3. **Perception Pytest (`v6-u6c-perception-d2-wt`, `GRC_V6_U6A_CONTROLLER_DAEMON_EXE` trỏ NVMe binary mới, perception dùng root fallback):** **`35 passed, 0 skipped, 0 failed (90.35 s, LEAKED_DAEMONS=0)`**.
4. **Strict Local Gate (`./scripts/gate_local.sh --strict`, Git Bash):** **`LOCAL_GATE: PASS (Windows results do not certify Linux RT/coverage)`** — `Protected checksums: 9/9 PASS`, `0` token cấm RT/safety, **`repo-contracts 4/4 (0.77 s)`**, **`repo-core-kernel 42/42 (32.98 s)`**, **`repo-hardware 8/8 (7.98 s)`** *(ghi nhận trung thực: chạy ở ưu tiên `High` do tiến trình ngoài chiếm `80–100%` CPU host gây OS preempt p99 ở chế độ Normal trên 3 repo lõi không sửa `dirty=0`, không nới bất kỳ ngưỡng/test nào; giữ nguyên `PENDING_LINUX_HW`)*.
5. **Round-2 Dual Independent Read-Only Review (`AGENTS.md` #12–#13):**
   - **`brand-spec-reviewer` (`9b9786d0`):** **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR / 2 MINOR` ghi chép checkpoint/DEBT).
   - **`brand-code-reviewer` (`747c9495`):** **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR / 3 MINOR` phi-chặn ghi vào `DEBT.md` `V6-U6C-DEBT-01`).

---

## 4. Giới Hạn & Nợ Chuyển Tiếp

- **Giữ nguyên `PENDING_LINUX_HW`:** Chưa có bằng chứng soak Linux `PREEMPT_RT` (`2` process `>= 60 s` idle/loaded) và chưa có GCC/`gcovr` coverage thật (`Shield 100% line+branch`, `Core >= 85% line`); trên Windows mới test NTFS junction `mklink /J` (chưa test POSIX symlink thật trên Linux CI).
- **Chưa merge `main` & chưa push remote:** Hai nhánh cục bộ `v6/u6c-controller-d2-logger @ 865987bc` và `v6/u6c-perception-d2-parity @ 08be6757` sẵn sàng hợp nhất khi người dùng duyệt (hoặc chạy tiếp `V6-U7A` trực tiếp từ `08be6757`).
- **Nợ phi-chặn đã ghi nhận trong [DEBT.md](../../DEBT.md):** `V6-U6A-DEBT-01` chuyển `PARTIALLY_CLOSED_IN_V6_U6C` (`#1..#3` CLOSED; `#4..#7` OPEN), `V6-U6B-DEBT-01` chuyển `PARTIALLY_CLOSED_IN_V6_U6C` (`#5, #6` CLOSED; `#1..#4, #7` OPEN), và bổ sung `V6-U6C-DEBT-01` (`P3` phi-chặn).

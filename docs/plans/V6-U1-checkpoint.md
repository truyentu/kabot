# Checkpoint Unit V6-U1 (`V6-U1-APP-SAFETY-HYGIENE-AND-ROTATING-DATAPLANE`) + `V6-U0` (`ADR-011 Accepted`)

- **Trạng thái:** `COMMITTED_LOCAL_READY` (`0` merge `main`, `0` push remote; giữ nguyên `PENDING_LINUX_HW`)
- **Ngày hoàn tất:** 2026-12-07
- **Risk Tier:** `R2` (Core planning / Non-RT Data Plane — Antigravity V4 `AGENTS.md` #11–#14)
- **Kế hoạch liên quan:** [HYBRID-AI-V6-RND-MASTER-PLAN.md](file:///e:/DEV_CONTEXT_PROJECTs/generic_robot_control/docs/plans/HYBRID-AI-V6-RND-MASTER-PLAN.md), [V6-U1.md](file:///e:/DEV_CONTEXT_PROJECTs/generic_robot_control/docs/plans/V6-U1.md)

---

## 1. Hoàn Tất `V6-U0` (Tài Liệu Kiến Trúc `repo-docs`)

- [ADR-011-hybrid-vla-rnd-bridge-and-flywheel-v3.md](file:///e:/DEV_CONTEXT_PROJECTs/generic_robot_control/repo-docs/decisions/ADR-011-hybrid-vla-rnd-bridge-and-flywheel-v3.md): chuyển trạng thái `Proposed` → **`Accepted`**.
- [README.md](file:///e:/DEV_CONTEXT_PROJECTs/generic_robot_control/repo-docs/decisions/README.md): ghi nhận `ADR-011` (`Accepted`), cập nhật ngày `2026-12-07`, đánh số lại backlog `ADR-012..015`.
- [DATA_MODEL.md](file:///e:/DEV_CONTEXT_PROJECTs/generic_robot_control/repo-docs/architecture/DATA_MODEL.md#L287): đính chính §6 thay `UMI rig` bằng **`Force-GELLO (<$600)`** cho hàn / tiếp xúc lực (chỉ giữ `HIL-UMI` cho gắp/tending thô) và liên kết `ADR-011` tại §10 (`#L377`).
- Bảo toàn tuyệt đối `ADR-001..010` (`0` chỉnh sửa).

---

## 2. Thông Tin Git & Phạm Vi `V6-U1`

- **Worktree:** `debug_output/HYBRID-AI-V6-RND/v6-u1-app-safety-dataplane-wt`
- **Nhánh:** `v6/u1-app-safety-dataplane`
- **Local Commit SHA:** `cdbc1383cf15a7882b246d016d725f1b97dec15d` (`cdbc1383`)
- **Parent SHA:** `1ca1671eb8c56e5120df80ffb6b851dbb9858539` (`repo-controller-app main`, giữ nguyên `dirty=0`)
- **Mở rộng Scope Fence đã được Chủ dự án duyệt:** bổ sung 4 file đi kèm trong `repo-controller-app` (`CollisionPreflightChecker.hpp`, `NdofCellSupport.hpp`, `WeldWorkflowCoordinator.hpp`, `WeldWorkflowCoordinator.cpp`), giữ `PROD_DIFF <= 800`, `0` sửa 8 sibling code repos, `0` dependency C++ ngoài, và mọi public header sửa `< 100` dòng.
- **Thống kê diff commit (`15 files changed, 1382 insertions(+), 195 deletions(-)`):**
  - **Tổng `PROD_DIFF` (`include/ + src/`, 12 file sản phẩm):** **`798 <= 800`** dòng thêm+xóa.
  - **5/5 public header sửa `< 100` dòng:**
    - `include/robotcontroller/dataplane/JointStateLogger.hpp` (`+17/-23`, **92 dòng**)
    - `include/robotcontroller/dataplane/WeldProcessLogger.hpp` (`+6/-1`, **45 dòng**)
    - `include/robotcontroller/ipc/WeldWorkflowCoordinator.hpp` (`+9/-2`, **70 dòng**)
    - `include/robotcontroller/planning/CollisionPreflightChecker.hpp` (`+14/-0`, **60 dòng**)
    - `include/robotcontroller/planning/NdofCellSupport.hpp` (`+5/-1`, **51 dòng**)
  - **7 file `.cpp` sản phẩm:**
    - `src/exec/SkillFlowFrontendCompiler.cpp` (`+34/-11`)
    - `src/planning/CollisionPreflightChecker.cpp` (`+269/-105`)
    - `src/planning/NdofCellSupport.cpp` (`+19/-10`)
    - `src/dataplane/WeldProcessLogger.cpp` (`+21/-6`)
    - `src/ipc/WeldWorkflowCoordinator.cpp` (`+46/-3`)
    - `src/ipc/ControllerDaemonHost.cpp` (`+40/-8`)
    - `src/dataplane/JointStateLogger.cpp` (`+128/-20`)
  - **3 file test (`tests/`):**
    - `tests/test_v6_u1_safety_and_dataplane.cpp` (mới, `+767`, 5 tổ hợp kiểm thử hồi quy)
    - `tests/test_dataplane_d1_disk_guard.cpp` (`+1`: `d3.Close();` trước `ApplyRetention` khớp stream bền trên Windows; `0` sửa assertion)
    - `tests/test_continuous_weld_daemon_ipc.cpp` (`+9/-2`: đọc đủ đa chunk `<= 64 MiB` qua `JointStateLogger::ReadSessionRecordsJsonl` và siết thêm invariant `D3` `!(IDLE && arc_on)` + `ARC_ACTIVE && arc_on && !dry_run => requested_current_a > 0`)

---

## 3. Tóm Tắt 4 Hạng Mục Đã Triển Khai

1. **Vá `SkillFlowFrontendCompiler.cpp` (fail-closed lệch `inside_seam` / `weave_on`):**
   - Xóa sạch `out_ir` khi `fail(...)`, lưu `seq_idx` của nút `if`/`while` trước đệ quy, từ chối `else_nodes` không phải array.
   - Từ chối biên dịch fail-closed (`UNCLOSED_ARC_OR_BLOCK`: `IF_SEAM_MISMATCH`, `IF_WEAVE_MISMATCH`, `WHILE_SEAM_MISMATCH`, `WHILE_WEAVE_MISMATCH`) khi nhánh `if`/`else`, `if` khuyết `else`, hoặc thân `while` làm lệch `inside_seam` hay `weave_on`/`WeaveConfig`.
2. **Vá `CollisionPreflightChecker.{hpp,cpp}` & `NdofCellSupport.{hpp,cpp}` (Capsule Radii từ `RobotPackage` + Swept Anti-Tunneling):**
   - Thêm `CapsuleRadiiConfig`, `ValidateCapsuleRadiiConfig`, `ParsePackageCapsuleRadiiYaml`, `LoadPackageCapsuleRadiiFromYaml` (YAML thuần C++17 đọc khối tùy chọn `collision:`, `0` dep mới): kiểm biên dương hữu hạn `(0, 1000] mm` (bác `<= 0`/`NaN`/`Inf`/`> 1000`/sai số khớp/khóa lạ fail-closed `INVALID_INPUT`), có fallback an toàn cho gói cũ không khai báo `collision:`.
   - Thêm `NdofCapsule3D::slot_id` phân biệt hình học các capsule `pre`/`post` cùng `link_idx` khi trục tịnh tiến `q_track` đi qua `0` (tránh ghép nhầm capsule biến mất với khâu tay máy).
   - Bổ sung chống tunneling 2 tầng (`max_tcp_substep_mm = 25.0`): chia đôi thích nghi không heap (`noexcept`) trên cả 6R và N-DOF + kiểm đoạn quét `(prev → cur)`, trả fail-closed `swept_step_exceeded` nếu bước nhảy vượt ngân sách chia.
3. **Đóng `B21-DEBT-01` phần `D3` (`WeldProcessLogger.{hpp,cpp}`, `WeldWorkflowCoordinator.{hpp,cpp}`, `ControllerDaemonHost.cpp`):**
   - `WeldProcessLogger` giữ mở `std::ofstream stream_` bền (flush từng dòng, `Close()` + destructor `noexcept`, non-copyable), bỏ mở/đóng file theo từng dòng.
   - `WeldWorkflowCoordinator::RecordBurstWeldSample(...)` + `HasActiveBurstD3()` tách riêng trạng thái Burst (`last_burst_d3_state_`, `last_burst_d3_arc_`, `last_burst_d3_sim_ns_`, `burst_d3_seq_`) khỏi `last_d3_arc_` của luồng legacy trong khi vẫn chia sẻ duy nhất `d3_logger_` và đồng hồ đơn điệu `last_d3_mono_ns_`.
   - Nối gọi tại nhánh `burst_step`, `PollOnce()` (đóng cleanly bằng bản ghi `IDLE` nếu `STOP_JOB`/`JOG_STOP` cắt giữa mối hàn) và `ShutdownOnOwnerThread()` (có guard `cell_ctx_ &&`), giữ đồng bộ `D1↔D3 < 1 ms`.
4. **Xoay vòng `<= 64 MiB` & ghi gọn 6+11 khớp (`JointStateLogger.{hpp,cpp}`):**
   - Bổ sung `max_chunk_bytes = 64 MiB` (validate `[512 B, 64 MiB]`, chặn dòng oversize) và `compact_ndof_encoding = false` vào `DiskGuardConfig` (tương thích ngược `100%`).
   - Part 0 giữ tên `joint_states.jsonl`; part `k >= 1` là `joint_states.part{k:03d}.jsonl`, ghi danh sách `d1_chunk_files`/`d1_chunk_count`/`d1_max_chunk_bytes`/`d1_compact_encoding` vào `dataplane_health.json`; reopen tìm đúng part cuối (`!has_next`).
   - Khử trùng lặp mảng khớp: ở `0.1` với `active_joints <= 6` lược bỏ `q11/qd11/cmd_q11` dư thừa; ở `compact_ndof_encoding = true` ghi `joint-state-d1/0.2` chỉ mang một bộ `q/qd/cmd_q` dài đúng `active_joints`. `ReadRecordsJsonl` đọc cả `0.1` & `0.2`; `ReadSessionRecordsJsonl` ghép trọn mọi chunk liên tiếp và bác gap/tên part lỗi fail-closed.

---

## 4. Bằng Chứng Kiểm Chứng Sau Lần Sửa Cuối (`cdbc1383`)

| Hạng mục kiểm chứng | Kết quả | Chi tiết |
|---|---|---|
| **Build MSVC Release `/W4 /WX`** (worktree) | **PASS (`0W / 0E`)** | Đủ 47 target (`robotcore_controller.lib`, `robotcontroller_daemon.exe`, 46 test `.exe`). |
| **CTest mục tiêu & liên quan** (worktree) | **`12/12` PASS (`100%`)** | `test_v6_u1_safety_and_dataplane` (`0.91 s`), `test_burst_ir_compilers` (`0.09 s`), `test_calib_and_collision` (`0.13 s`), `test_continuous_weld_daemon_ipc` (`30.80 s` — xoay vòng thực tế `70.8 MB` sang `part001.jsonl` + `< 1 ms` 5-stream sync + invariant D3), `test_d3_clock_sync` (`8.23 s`), `test_dataplane_d1_disk_guard` (`0.25 s`), `test_ipc_v11_modules_and_compat` (`8.87 s`), `test_ndof_plan_and_d1` (`3.27 s`), `test_weld_daemon_ipc` (`24.10 s`), `test_weld_process_controller` (`0.18 s`), `test_hybrid_burst_orchestrator_isr` (`1.01 s`), `test_offline_rtcp_dp_optimizer` (`2.19 s`). |
| **CTest toàn bộ worktree (46 test)** | **`44/46` PASS** | 2 lỗi tồn sẵn ngoài scope `V6-U1` (không che giấu): (1) `test_spline_cell_ipc_and_debt01` = `B21-DEBT-02` flake nhịp sleep Windows; (2) `test_positioner_calib_and_rtcp_plan:46` = trôi SHA-256 file repo ngoài `E:/DEV_CONTEXT_PROJECTs/Robot_controller/src/core/src/motion/CoordinatedMotion.cpp` (`3/4` ca khác trong binary PASS). |
| **`./scripts/gate_local.sh --strict`** (Git Bash, Win/MSVC) | **`LOCAL_GATE: PASS`** | `Protected checksums: 9/9 PASS`; `0` token cấm RT/safety; `repo-contracts: 2/2 PASS` (`0.07 s`), `repo-core-kernel: 35/35 PASS` (`17.69 s`), `repo-hardware: 4/4 PASS` (`0.64 s`). |
| **Dual Read-Only Subagent Review (Vòng 3 cuối)** | **`2/2 VERDICT: READY`** | `brand-spec-reviewer` (`7d11dc57-a8e1-4a06-ba6c-dc284e9352e7`): **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR`); `brand-code-reviewer` (`5cf7fa8a-4f78-4e35-b4e8-2e8b16a2fb1d`): **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR`). |
| **Vệ sinh Git & Sibling Repos** | **PASS (`9/9` clean)** | `git diff --cached --check` sạch; worktree tracked clean @ `cdbc1383`; `8/8` sibling code repos + `repo-controller-app main @ 1ca1671` đều `dirty=0`; `0` merge `main`, `0` push remote, `0` xóa file. |

---

## 5. Giới Hạn & Nợ Kỹ Thuật Ghi Nhận

- **Giữ nguyên `PENDING_LINUX_HW`:** Chưa có soak Linux `PREEMPT_RT` 2-process `>= 60 s` hay `gcovr`/GCC coverage thật (`Shield 100% line+branch`, `Core >= 85% line`).
- **`DEBT.md` cập nhật:**
  - `B21-DEBT-01`: đóng phần `D3` `WeldProcessLogger` trên Burst (`PARTIALLY_CLOSED_IN_V6_U1 @ cdbc1383`); giữ OPEN phần lookahead/6R+2 legacy RTCP, timer `WeldProcessController`, và `SWITCH`/salted auth.
  - `V6-U1-DEBT-01` (P3, phi-chặn): (1) `SessionEventLogger::ApplyRetention` (`src/dataplane/SessionEventLogger.cpp:379`) chưa archive `joint_states.part*.jsonl` ngoài `joint_states.jsonl`; (2) `OrchestratorSnapshot` (`include/robotcontroller/exec/HybridBurstOrchestrator.hpp:28-33`) chưa expose trạng thái weave đang chạy của Burst cho `RecordBurstWeldSample`; (3) lưu ý lỗi tồn sẵn trôi SHA-256 repo ngoài tại `tests/test_positioner_calib_and_rtcp_plan.cpp:46`.
- **Bước kế tiếp đề xuất:** Trình duyệt Scope Fence **`Unit V6-U2`** (`R2` — `repo-perception-ai` + điểm đọc tương thích `repo-controller-app`: vá `DP-01..DP-09` trên `dataset_builder.py`/`ModelRegistry`/`ShadowCanaryRunner` và xây `flywheel/lerobot_converter.py` `LeRobotDataset v3.0`).

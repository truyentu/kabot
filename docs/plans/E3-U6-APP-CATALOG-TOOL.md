# Plan: E3-U6-APP-CATALOG-TOOL — Robot Package Catalog, Durable Tool Registry & Authoritative FK Readout (`ipc/1.0`)

Trạng thái: APPROVED_IN_EXECUTION — Batch B7 (`E3-HMI-B7-V4`), Antigravity V4 (`AGENTS.md` sau `ORCH-11`)
Last updated: 2026-11-23

## Scope & Governance
- **Task ID:** `E3-U6-APP-CATALOG-TOOL` (Unit 1/5 của Batch B7 `E3-HMI-B7-V4`)
- **Risk:** `R3` (biên cấu hình Robot Catalog, lưu trữ bền vững `ToolFrameSnapshot` và đồng bộ thẩm quyền TCP với `SafetyConfig` / preflight `JobManager`; bắt buộc `./scripts/gate_local.sh --strict` PASS, zero-leak audit PASS, đủ 4 khía cạnh kiểm chứng safety R3, soát chéo read-only `brand-spec-reviewer` & `brand-code-reviewer` PASS `0 BLOCKER / 0 MAJOR`, và gắn `PENDING_HUMAN_SAFETY_REVIEW_R3`).
- **Repo / Parent / Branch:** `repo-controller-app`, parent `2085b5dc4ba77165743c7630549cf4af7b7553df` (`e3/app-ipc-commissioning`) → nhánh `e3/app-catalog-tool` tại `debug_output/E3-HMI-B7-V4/u6-app-catalog-wt/repo-controller-app` (`local_commit: true`, `0` xóa file, `0` sửa `CMakeLists.txt`, không push/merge/hardware).
- **Files Allowed (5 files, tổng diff <= 800 dòng, header < 100 dòng, `.cpp` < 500 dòng):**
  1. `include/robotcontroller/planning/ToolCatalogRegistry.hpp` *(mới, < 100 dòng)*
  2. `src/planning/ToolCatalogRegistry.cpp` *(mới, < 500 dòng)*
  3. `include/robotcontroller/ipc/IpcEnvelope.hpp` *(< 100 dòng — thêm optional `tools_dir` tương thích ngược trong `IpcWorkspaceConfig`)*
  4. `src/ipc/IpcDispatcher.cpp` *(< 500 dòng)*
  5. `tests/test_catalog_tool_ipc.cpp` *(mới, < 500 dòng)*
- **Scope OUT:** Không sửa `CMakeLists.txt`, `MotionSimRunner.{hpp,cpp}`, `JobManager.{hpp,cpp}`, `ZmqIpcServer.{hpp,cpp}`, 6 test suites cũ, 9 file niêm phong hay 6 repo gốc; giữ nguyên `PENDING_LINUX_HW`.

## Design & Safety Invariants (`F002`, `F024`, `F026`, `F029`)
1. **Read-Only Robot Catalog Discovery (`GET_ROBOT_CATALOG` → `ROBOT_CATALOG`):**
   - Quét chỉ đọc `packages_dir/*.yaml` (sắp xếp tất định theo `model_id` hợp lệ, bỏ qua tên thiết bị DOS / ký tự không an toàn), gọi `robotcore::config::LoadRobotPackage` trên bản tạm cục bộ để thu danh mục các model hợp lệ (`model_id`, `robot_name`, `num_joints == 6`, `has_jerk_limits`, `default_tcp_xyz_mm`, `default_tcp_rpy_rad`) mà **không bao giờ thay đổi trạng thái `MotionSimRunner` đang chạy**.
2. **Append-Only Staged Durable Tool Registry (`tool-registry/0.1` — `GET_TOOL_LIST`, `UPSERT_TOOL`, `SELECT_ACTIVE_TOOL`):**
   - Lưu trữ bền vững trong `tools_dir` (nếu rỗng thì mặc định `jobs_dir / "tools"`) bằng chuỗi phiên bản bất biến `registry_rev_NNNNNN.json.tmp` → `rename` → `registry_rev_NNNNNN.json` (`0` xóa file, `0` ghi đè bản đã commit, bỏ qua `*.tmp` mồ côi khi khởi động, fail-closed `IO_ERROR`/`INVALID_PAYLOAD` khi bản mới nhất bị hỏng JSON/schema).
   - `UPSERT_TOOL` kiểm tra safe ID (`!IsDosDeviceName`), `frame_id == "base"`, hữu hạn `tcp_xyz_mm` / `tcp_rpy_rad`; từ chối `BUSY` nếu đang sửa đúng `active_tool.tcp_id` khi runner không `IDLE` hoặc đang có job/teach buffer.
   - `SELECT_ACTIVE_TOOL` chỉ cho phép khi `RunnerState::IDLE`, không có job active hay teach buffer, ủy quyền qua `jobs_.SetActiveToolSnapshot(tool)`:
     - Nếu `(tcp_xyz_mm, tcp_rpy_rad)` khớp biên chứng nhận `runner_.Package().safety`, cập nhật `active_tool`, ghi D7 `OperatorEvent` và tự động hủy `JobState::PREFLIGHT_OK` cũ (buộc `LOAD_JOB` preflight lại với `tcp_id` mới).
     - Nếu lệch khỏi `runner_.Package().safety`, từ chối fail-closed `PREFLIGHT_FAILED` (`TOOL_MISMATCH`) để không bao giờ gây lệch hình học TCP giữa Non-RT planning và Hard-RT `SafetyShield`.
3. **Authoritative Base→TCP FK Readout trong `JOINT_POSITIONS` (`F024`):**
   - Bổ sung các trường tương thích ngược `tcp_id`, `frame_id`, `tcp_xyz_mm` và `tcp_rpy_rad` (chuẩn ZYX `Rz(yaw)*Ry(pitch)*Rx(roll)`, xử lý suy biến $\pm 90^\circ$ pitch chính xác) tính trực tiếp từ `ComputeForwardKinematics` trên cấu hình đã validate để HMI hiển thị tọa độ `mm`/`deg` mà không cần link mã nguồn `repo-core-kernel`.

## Verification Plan
1. TDD Red → Green với `tests/test_catalog_tool_ipc.cpp` phủ đủ 4 khía cạnh R3:
   - **Unit / Catalog & Tool Persistence:** `GET_ROBOT_CATALOG` lọc đúng YAML hợp lệ/bất hợp lệ không làm bẩn runner; `UPSERT_TOOL` staged-write nhiều revision (`0` xóa file), bỏ qua `.tmp` mồ côi, từ chối file revision hỏng; `SELECT_ACTIVE_TOOL` đổi `tcp_id` hợp lệ làm hủy `PREFLIGHT_OK` cũ và từ chối `PREFLIGHT_FAILED` khi TCP lệch `SafetyConfig`.
   - **Property (FK ZYX Round-Trip):** 500 tư thế khớp ngẫu nhiên kiểm chứng `JOINT_POSITIONS` (`tcp_xyz_mm`, `tcp_rpy_rad`) tái tạo ma trận `ComputeForwardKinematics` sai số `< 1e-11`.
   - **Fuzz & Adversarial Guards:** 1.000-iteration fuzz cho 4 message types mới + path traversal / DOS device names / `NaN` / `1e309` (`0` crash/throw).
   - **Timing:** đo độ trễ `GET_JOINT_POSITIONS` (kèm FK) và `GET_TOOL_LIST`.
2. Clean build `--clean-first` MSVC Release `/W4 /WX` trên 3 relocated SDK prefixes, **`7/7` CTest PASS**, zero-leak audit PASS, `./scripts/gate_local.sh --strict` PASS và dual read-only review PASS trước local commit.

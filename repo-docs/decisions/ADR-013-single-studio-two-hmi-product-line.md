# ADR-013: Kiến Trúc 1 PC Studio Duy Nhất (`RobotController.Studio.exe`) + 1 Controller + 1 HMI/Máy (`KUKA` hoặc `Cobot`) & Ngừng Sử Dụng `repo-hmi-studio`

**Trạng thái:** Accepted (owner approval `D1-A + D2-A`, 2026-12-13)
**Last updated:** 2026-12-13
**Date:** 2026-12-13
**Deciders:** Chủ dự án (CEO/Architect)
**Extends:** [ADR-007](ADR-007-hmi-sdk-and-three-ui-repos.md), [ADR-012](ADR-012-avalonia-scene3d-sdk-package.md) *(bảo toàn nguyên vẹn `ADR-001..012`, không sửa file cũ)*
**Supersedes:** Phần dòng sản phẩm UI thứ 3 (`repo-hmi-studio` và cổng `CROSS_REPO_3UI`) trong [ADR-007](ADR-007-hmi-sdk-and-three-ui-repos.md) và [ADR-012](ADR-012-avalonia-scene3d-sdk-package.md)

---

## Context

1. Theo [ADR-007](ADR-007-hmi-sdk-and-three-ui-repos.md) và [ADR-012](ADR-012-avalonia-scene3d-sdk-package.md), `generic_robot_control` trước đây duy trì 3 kho UI (`repo-hmi-kuka`, `repo-hmi-cobot`, `repo-hmi-studio`).
2. Trong thực tế kỹ thuật, công cụ PC CAD/CAM hàn đầy đủ (**`RobotController.Studio.exe`**, `RobotController.Studio.App` + `RobotController.Studio.Contracts`) đã tồn tại và vận hành độc lập tại dự án tham chiếu `E:\DEV_CONTEXT_PROJECTs\Robot_controller`, có sẵn 3D Live Twin Mirror (`EnableLiveTwinMirror`), bộ xuất chuẩn **`weld-job/0.1`** (`GenericWeldJobV01Exporter`), bộ xuất phôi hiển thị **`weldstudio.cad_display_mesh/1`** (`CadDisplayMeshV1Exporter`), và thin-client ZeroMQ `ipc/1.1` allowlist (`GenericRobotControlZmqClient`) kết nối trực tiếp xuống `robotcontroller_daemon`.
3. Thực tiễn công nghiệp từ các hãng lớn (ABB `RobotStudio → OmniCore → FlexPendant`, FANUC `ROBOGUIDE → R-30iB Plus → iPendant hoặc CRX Tablet TP`, KUKA `KUKA.Sim/iiQWorks → KR C5 → smartPAD hoặc iiQKA.UI`) thống nhất 3 nguyên tắc:
   - **Chỉ 1 PC Studio duy nhất** cho kỹ sư lập trình ngoại tuyến (OLP) — không tạo cửa sổ Studio/HMI 3D thứ hai chồng vai bên ngoài controller.
   - **Chỉ 1 lõi Controller thống nhất** làm nguồn sự thật chung (lưu Staged Job, IK/Trajectory, `SafetyShield`, phân quyền kiểu Mastership: PC Studio chỉ staging/read-only, HMI tại máy giữ quyền thực thi).
   - **Mỗi tủ máy chỉ vận hành đúng 1 HMI phù hợp dòng robot** (tủ hàn công nghiệp dùng **KUKA SmartHMI** `repo-hmi-kuka`, tủ cobot/tablet Linux dùng **PolyScope X** `repo-hmi-cobot` — **không chạy 2 HMI điều khiển đồng thời 1 robot**), nhưng cả 2 HMI đều tiêu thụ **cùng 1 chuẩn dữ liệu duy nhất** (`ipc/1.1` + `weld-job/0.1` + `weldstudio.cad_display_mesh/1`) từ `robotcontroller_daemon`.

---

## Options

### Option A — Duy trì song song `repo-hmi-studio` và `RobotController.Studio.exe` (`CROSS_REPO_3UI`)
- **Nhược điểm:** Trùng vai 3D Digital Twin / CAD OLP, tốn chi phí đồng bộ SDK cho một giao diện không dùng trong vận hành thực tế, gây nhầm lẫn luồng kết nối cho người dùng.

### Option B — Chốt 1 PC Studio duy nhất (`RobotController.Studio.exe`) ➔ 1 Controller (`ipc/1.1`) ➔ 2 HMI chính thức (`repo-hmi-kuka` / `repo-hmi-cobot`), đóng băng `repo-hmi-studio` là `DEPRECATED / ARCHIVED` (`D1-A + D2-A`) ⭐
- **Ưu điểm:**
  - Khớp 100% mô hình OEM công nghiệp (ABB / FANUC / KUKA).
  - Không sửa bất kỳ file nào bên `E:\DEV_CONTEXT_PROJECTs\Robot_controller` (`D2-A`).
  - Không xóa file lịch sử (`repo-hmi-studio` được bảo toàn ở trạng thái `DEPRECATED / ARCHIVED` chỉ đọc trên SDK `v0.1.3` làm kho tham khảo cho công cụ Ops nội bộ AI Composer / Replay `D1..D10` / Flywheel nếu cần sau này).
  - Tập trung chuẩn hóa **1 chuẩn truyền dữ liệu chung** (`JOINT_TELEMETRY` PUB + `IMPORT_WELD_JOB` + `GET_STAGED_WELD_JOB` + `weldstudio.cad_display_mesh/1`) vào HMI SDK `v0.1.4+` phục vụ trực tiếp cả `repo-hmi-kuka` và `repo-hmi-cobot`.

---

## Decision

**Chọn Option B (`D1-A + D2-A`):**

1. **Đánh dấu `repo-hmi-studio` là `DEPRECATED / NOT_IN_ACTIVE_PRODUCT_LINE`:**
   - Các phân hệ UI trong `repo-hmi-studio` (`CAD OLP`, `AI Composer Gate`, `Replay D1..D10`, `Flywheel Canary`) không sử dụng trong dòng sản phẩm vận hành chính thức.
   - Đóng băng `repo-hmi-studio` ở HMI SDK `v0.1.3` (không xóa file/repo, chỉ gắn `repo-hmi-studio/README.md` ghi rõ trạng thái `DEPRECATED / ARCHIVED`).
2. **Chốt 1 PC Studio duy nhất + 1 chuẩn truyền dữ liệu chung tới 2 HMI tủ máy:**
   - **PC OLP:** `RobotController.Studio.exe` (`E:\DEV_CONTEXT_PROJECTs\Robot_controller`, giữ nguyên `0` sửa đổi) kết nối trực tiếp tới `robotcontroller_daemon` qua ZeroMQ `ipc/1.1` (allowlist chỉ cho phép `GET_STATUS`, `GET_JOINT_POSITIONS`, `SELECT_ROBOT_MODEL`, `SET_WELD_RECIPE`, `IMPORT_WELD_JOB`; cấm tự `START_JOB`/`JOG`/`WELD_ARC_START`).
   - **Controller (`repo-controller-app`):**
     - `JOINT_TELEMETRY` PUB phát bổ sung các trường alias tương thích ngược `joints_rad`, `external_axes_rad`, `runner_state` song song `q_rad`/`q11` để Live Twin Mirror của `RobotController.Studio.exe` đồng bộ thời gian thực.
     - Cung cấp lệnh read-only `GET_STAGED_WELD_JOB` làm nguồn sự thật duy nhất cho mọi HMI đọc job `weld-job/0.1` vừa đẩy từ Studio.
   - **HMI SDK (`repo-hmi` `v0.1.4+`):** Bổ sung `StagedWeldJobDto` / `GetStagedWeldJob()` (`RobotHmi.Protocol`) và `WeldStudioDisplayMeshLoader` cho `weldstudio.cad_display_mesh/1` (`RobotHmi.Scene3D.Core`, `0` phụ thuộc Avalonia/WPF/NetMQ).
   - **2 HMI chính thức (`1 máy chỉ triển khai 1 HMI`):**
     - `repo-hmi-kuka` (WPF, 4 gói lõi `v0.1.4+`, `0` Avalonia theo `ADR-012`) — cho tủ robot công nghiệp.
     - `repo-hmi-cobot` (Avalonia, 5 gói `v0.1.4+` gồm `RobotHmi.Scene3D.Avalonia`) — cho tủ cobot / tablet Linux.
     - Cả hai đọc chung `GET_STAGED_WELD_JOB`, nạp chung gói phôi `weldstudio.cad_display_mesh/1` + đường hàn 3D trên khung 3D tích hợp sẵn, và chỉ cho phép thợ bấm `Dry-Run (T1)` / `Start (AUT)` tại tủ máy dưới `SafetyShield` & `F058 <= 250 ms`.
3. **Cổng kiểm định chéo `CROSS_REPO_2UI` (thay `CROSS_REPO_3UI` từ SDK `v0.1.4+`):**
   - `verify_kuka_isolation_gate.ps1` và `verify_cobot_isolation_gate.ps1` xác minh 4 gói lõi `v0.1.4+` trùng khớp SHA-256 tuyệt đối giữa `repo-hmi-kuka` và `repo-hmi-cobot`, `repo-hmi-kuka` chứa `0` gói Avalonia, và `repo-hmi-cobot` chứa đủ 5 gói (kèm `RobotHmi.Scene3D.Avalonia`).
4. **Bất biến giữ nguyên:** Không sửa `ADR-001..012`, không sửa Hard-RT `1 kHz` / `SafetyShield`, giữ nguyên `PENDING_LINUX_HW`, `hardware_validated=false`, `live_arc_execution_authorized=false`.

---

## Consequences

- **Tích cực:** Loại bỏ chồng vai giữa 2 ứng dụng Studio; thống nhất 1 chuẩn truyền dữ liệu `weld-job/0.1` + `weldstudio.cad_display_mesh/1` từ `RobotController.Studio.exe` xuống cả 2 dòng tủ máy; giảm chi phí bảo trì SDK cho kho không sử dụng.
- **Lưu ý / Đánh đổi:** Các năng lực AI Composer Gate / Replay `D1..D10` / Flywheel Canary trong `repo-hmi-studio` được giữ ở trạng thái archive chỉ đọc; khi cần dùng lại ở giai đoạn sau sẽ được tích hợp như plugin/công cụ Ops gắn vào 1 Studio duy nhất hoặc CLI vận hành riêng.

---

## References
- [ADR-007](ADR-007-hmi-sdk-and-three-ui-repos.md)
- [ADR-012](ADR-012-avalonia-scene3d-sdk-package.md)
- `repo-hmi-studio/README.md` (`DEPRECATED / ARCHIVED`)
- `docs/plans/STUDIO-UNIFY-U1-ADR013-DEPRECATE-HMI-STUDIO.md`

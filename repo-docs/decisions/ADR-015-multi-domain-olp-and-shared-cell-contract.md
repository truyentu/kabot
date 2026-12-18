# ADR-015: Kiến Trúc Multi-Domain OLP (`WeldStudio` + `RobotController.Studio.exe`) & Hợp Đồng Cell Dùng Chung `robotcontroller.cell_package/1`

**Trạng thái:** Accepted (owner approval `R3B-G1..R3B-G6` Option A, 2026-12-18)
**Last updated:** 2026-12-18
**Date:** 2026-12-18
**Deciders:** Chủ dự án (CEO/Architect)
**Extends:** [ADR-007](ADR-007-hmi-sdk-and-three-ui-repos.md), [ADR-009](ADR-009-ndof-mixed-revolute-prismatic-units.md), [ADR-012](ADR-012-avalonia-scene3d-sdk-package.md), [ADR-013](ADR-013-single-studio-two-hmi-product-line.md), [ADR-014](ADR-014-ai-teach-gemini-llm-provider.md) *(bảo toàn nguyên vẹn `ADR-001..014`, `0` byte chỉnh sửa trên các ADR đã `Accepted`)*
**Supersedes:** **CHỈ RIÊNG** mệnh đề giới hạn độc quyền "1 PC Studio duy nhất (`RobotController.Studio.exe`)" tại dòng `44–45` của [ADR-013](ADR-013-single-studio-two-hmi-product-line.md) — giữ nguyên 100% mọi điều khoản còn lại của `ADR-013`.

---

## Context

1. [ADR-013](ADR-013-single-studio-two-hmi-product-line.md) (`Accepted`, `2026-12-13`) đã đóng băng `repo-hmi-studio` (`DEPRECATED / ARCHIVED` ở SDK `v0.1.3`), chuẩn hóa mô hình **1 `robotcontroller_daemon` thống nhất + 1 HMI tại mỗi tủ máy** (`repo-hmi-kuka` cho tủ hàn công nghiệp hoặc `repo-hmi-cobot` cho tủ cobot/Linux dưới cổng `CROSS_REPO_2UI`), và tại thời điểm đó tạm giới hạn tầng PC OLP ở một ứng dụng duy nhất (`RobotController.Studio.exe`).
2. Trong thực tế phát triển dòng sản phẩm công nghiệp của dự án, tầng lập trình ngoại tuyến trên PC (OLP) phục vụ hai miền công nghệ có pipeline toán học, cảm biến và quy trình nghiệm thu hoàn toàn khác biệt:
   - **Scan-to-Weld OLP (`WeldStudio`, kho `cypweld`):** Thu nhận/phát lại đám mây điểm 3D kim loại bóng, khử nhiễu phản xạ, đăng ký phôi đa giả thuyết, trích xuất & biên tập đường hàn, thư viện chế độ hàn / dao động (`weave`) / nhiều lớp (`multipass`), kiểm chứng chiếm chỗ (`occupancy evidence`) + va chạm thể tích quét, và xuất `WeldJob` / `ExecutionManifest`.
   - **CAD/CAM & General Path OLP (`RobotController.Studio.exe`, kho tham chiếu `Robot_controller`):** Lập trình đường chạy dao CAD/CAM tổng quát, Live Twin Mirror và xuất `weld-job/0.1` cơ bản.
3. Nếu ép gộp cả hai miền vào chung một executable Studio duy nhất sẽ gây phình to phụ thuộc (OpenCASCADE, point-cloud/scanner engines, UI chuyên ngành CypWeld `B03`) và làm chậm chu kỳ kiểm định an toàn. Ngược lại, nếu để hai ứng dụng PC OLP tự định nghĩa cấu trúc robot/workcell và giao thức đẩy chương trình riêng rẽ sẽ phá vỡ nguồn sự thật duy nhất (SSoT) giữa OLP, `robotcontroller_daemon` và HMI tủ máy.

---

## Options

### Option A — Giữ cứng 1 PC Studio executable duy nhất cho mọi miền công nghệ
- **Nhược điểm:** Ghép chặt hai miền sản phẩm có nhịp phát triển khác nhau; hoặc phải chỉnh sửa kho tham chiếu `Robot_controller` (vi phạm ràng buộc `D2-A` của `ADR-013`), hoặc buộc bỏ phí toàn bộ nền tảng Scan-to-Weld `SW00–SW08` đã kiểm định trong `WeldStudio`.

### Option B — Cho phép 2 PC Studio chạy song song với schema cell và giao thức staging riêng theo từng miền
- **Nhược điểm:** Lệch hệ tọa độ, đơn vị (`mm` vs `m`, `deg` vs `rad`), lệch revision hiệu chuẩn TCP/Hand-Eye và nguy cơ ghi đè mù (`ClearImportedJob` / lost-update) khi hai công cụ cùng kết nối một `robotcontroller_daemon`.

### Option C — Kiến trúc Multi-Domain OLP: 2 PC OLP chuyên biệt (`WeldStudio` + `RobotController.Studio.exe`) dùng chung HMI SDK `0.1.6+`, chung hợp đồng `robotcontroller.cell_package/1` và giao dịch Staging/Calibration CAS trên 1 `robotcontroller_daemon` ⭐
- **Ưu điểm:**
  - Tách sạch độ phức tạp miền ứng dụng trên PC mà vẫn giữ **1 lõi `robotcontroller_daemon` duy nhất** và **1 HMI/tủ máy** (`repo-hmi-kuka` hoặc `repo-hmi-cobot`).
  - Không sửa 1 byte nào của `RobotController.Studio.exe`, `repo-hmi-studio`, hay ABI vòng lặp cứng `abi_rt_v1.h`.
  - Khóa chặt tính nhất quán đa công cụ bằng mật mã học (4 khóa CAS cho staging `G-06`, Dual CAS cho calibration `06-E`, per-topic producer freshness `G-07`).

---

## Decision

**Chọn Option C — Chốt kiến trúc Multi-Domain OLP và hợp đồng dùng chung `robotcontroller.cell_package/1`:**

### 1. Kế thừa và cập nhật có kiểm soát đối với `ADR-013`

| Điều khoản trong `ADR-013` | Hiệu lực tại `ADR-015` |
|---|---|
| Giới hạn độc quyền 1 PC Studio (`ADR-013` dòng `44–45`) | **SUPERSEDED** bởi **Multi-Domain OLP**: công nhận hai PC OLP độc lập (`WeldStudio` cho Scan-to-Weld; `RobotController.Studio.exe` cho CAD/CAM tổng quát) cùng tiêu thụ chuẩn hợp đồng của `generic_robot_control`. |
| `repo-hmi-studio` `DEPRECATED / ARCHIVED` (`v0.1.3`) | **GIỮ NGUYÊN 100%** (không kích hoạt lại, không sửa đổi). |
| Một `robotcontroller_daemon` thống nhất & một HMI/tủ máy (`KUKA` hoặc `Cobot`) | **GIỮ NGUYÊN 100%** (HMI tại tủ máy giữ độc quyền Mastership thực thi `T1 Dry-Run` / `AUT` và phê duyệt xuất bản Calibration). |
| Cổng cách ly `CROSS_REPO_2UI` giữa `repo-hmi-kuka` và `repo-hmi-cobot` | **GIỮ NGUYÊN 100%** trên HMI SDK `v0.1.6`; bổ sung thêm cổng **`CROSS_REPO_OLP_CONTRACT`** cho các OLP tiêu thụ hợp đồng. |
| Ranh giới Hard-RT `1 kHz`, `abi_rt_v1.h`, `SafetyShield`, `PENDING_LINUX_HW`, `hardware_validated=false`, `live_arc_execution_authorized=false` | **GIỮ NGUYÊN TUYỆT ĐỐI** (`0` byte thay đổi trên `abi_rt_v1.h` và `repo-core-kernel`). |

### 2. Phân định quyền sở hữu hợp đồng (Contract Ownership & SSoT)

1. **`repo-contracts` là chủ sở hữu chuẩn tắc (Canonical Owner)** của:
   - `robotcontroller.cell_package/1` (`schemas/cell_package/v1/cell.schema.json`, `semantic_rules.json`, bộ mẫu chuẩn `tests/fixtures/cell_package/v1/CP01..CP06`): đồ thị lắp ráp có khớp nối (`Fixed` / `Revolute` / `Prismatic`), thống nhất đơn vị chiều dài **`mm`**, góc **`rad`**, quaternion **`xyzw`**, chuyển đổi `mm -> m` **đúng 1 lần duy nhất** tại ranh giới adapter vào `ADR-009` (`q11`), kèm ma trận năng lực 7 bậc (chỉ cho phép plan/stage `Fixed 6R` ở giai đoạn hiện tại; chặn fail-closed trục ngoài và dual-robot tới khi mở cổng `6+N` DOF).
   - Các schema giao dịch OLP–Controller trên `ipc/1.2` (`schemas/ipc/`): `active-cell-snapshot-1.0`, `stage-prepare-1.0`, `stage-commit-1.0`, `stage-receipt-1.0`, `calibration-publish-1.0`.
2. **`WeldStudio` (`cypweld`)** tiêu thụ bản chụp vendored chỉ đọc (`contracts/cell_package/v1/` + `upstream_sha256.json`) để tự chủ build/test offline không phụ thuộc ổ đĩa ngoài, được kiểm tra đối xứng bit-exact bởi cổng `CROSS_REPO_OLP_CONTRACT`.
3. **Phân tách 3 giao diện OLP trên HMI SDK `0.1.6` & Chính sách Mastership:**
   - `IStudioMirror` (`client_kind = "STUDIO_READONLY"`): chỉ đọc trạng thái cell, danh mục robot/tool, bản chiếu `GET_STAGED_WELD_JOB`, `GET_ACTIVE_CELL_SNAPSHOT` và nhận telemetry PUB có dấu producer (`controller_boot_id`, `telemetry_epoch`, `topic_sequence`, `sample_timestamp_ns`, `WELD_STATE` `10 Hz` khi chạy / `1 Hz` khi nghỉ, hủy mẫu trễ `> 50 ms`).
   - `IStudioStaging` (`client_kind = "STUDIO_READONLY"`): thực hiện giao dịch 2 pha không mất mát (`STAGE_PREPARE` được phép chạy khi `IDLE` kể cả dưới lease vì `0` tác dụng phụ; `IMPORT_WELD_JOB` transactional commit bắt buộc kiểm 4 khóa CAS `[controller_boot_id, expected_staging_revision, expected_binding_key_sha256, expected_cell_context_sha256]`, nhúng bất biến `recipe + weave`, lưu receipt bền vững tra cứu qua `QUERY_STAGE_RECEIPT` / `QUERY_EXECUTION_RECEIPT`, và **chặn cứng khi HMI đang giữ Mastership lease**; cấm tuyệt đối OLP gọi `START_JOB`, `JOG`, `WELD_ARC_START`, `WEAVE_CONFIG`).
   - `ILocalSilSession` (`client_kind = "LOCAL_SIL_HARNESS"`): chỉ được daemon cấp trên loopback cục bộ khi xác minh tích cực `SIMULATED_DRIVE` + `local_sil_only=true` + `simulator_instance_id` (bỏ cơ chế normalize backend lạ về `SIMULATED`), khóa cứng `DRY_RUN`.
4. **Quyền hiệu chuẩn vật lý/SIL (`CalibrationProposal → CalibrationSet`):**
   - Lưu trữ trên controller tách theo khóa định danh thực thể `binding_key_sha256 = H(robot_instance_id, hardware_serial_digest, mount_revision)` (hỗ trợ `mount_frame` thuộc `flange | world_fixed | cell_frame`).
   - Các bước `SOLVE_*_PROPOSAL` hoàn toàn thuần tính toán (`0` ghi đĩa). Chỉ HMI giữ Mastership mới được xuất bản nguyên tử qua `PUBLISH_CALIBRATION_SET` / `UPSERT_TOOL` với **Dual CAS** `(expected_revision, expected_content_sha256)`, kích hoạt thông báo để OLP đối chiếu an toàn 5 bước (`Keep Offline / Compare Diff / Adopt`).

---

## Consequences

- **Tích cực:** Giải phóng `WeldStudio` và `RobotController.Studio.exe` phát triển chuyên sâu theo từng miền mà không thể gây xung đột trạng thái, ghi đè job đang chạy, hay trộn lẫn hiệu chuẩn giữa hai robot cùng model; giữ tương thích ngược cho `ipc/1.1` và bảo toàn trọn vẹn cổng `CROSS_REPO_2UI`.
- **Chi phí / Giới hạn:** Cần duy trì cổng kiểm tra đồng bộ `CROSS_REPO_OLP_CONTRACT` mỗi khi nâng phiên bản `cell_package/1`; mọi giao dịch OLP ở giai đoạn này tiếp tục khóa cứng ở `DRY_RUN` (`hardware_validated=false`, `live_arc_execution_authorized=false`, `PENDING_LINUX_HW`).

---

## References

- [ADR-007](ADR-007-hmi-sdk-and-three-ui-repos.md), [ADR-009](ADR-009-ndof-mixed-revolute-prismatic-units.md), [ADR-012](ADR-012-avalonia-scene3d-sdk-package.md), [ADR-013](ADR-013-single-studio-two-hmi-product-line.md), [ADR-014](ADR-014-ai-teach-gemini-llm-provider.md)
- `repo-contracts/schemas/cell_package/v1/cell.schema.json` & `repo-contracts/schemas/ipc/*.schema.json`
- `cypweld/docs/DECISIONS.md` (`DEC-2026-12-14-r0-2track-architecture-gates`, `DEC-2026-12-18-r3b-cross-repo-plan-approval-and-gates`)

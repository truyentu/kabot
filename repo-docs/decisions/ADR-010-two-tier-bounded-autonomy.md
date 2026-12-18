# ADR-010: Quyền Tự Chủ Có Biên 2 Tầng Cho Vision + LLM/VLA Dưới Sự Kiểm Soát Của `SafetyShield`

**Trạng thái:** Accepted (by owner `/grill-me` decision, 2026-11-29)
**Last updated:** 2026-11-29
**Date:** 2026-11-29
**Deciders:** Chủ dự án (CEO/Architect)
**Extends:** [ADR-004](ADR-004-safety-shield.md) *(bảo toàn nguyên vẹn `ADR-004`, không nới lỏng bất kỳ rào chắn Hard-RT nào)*
**Supersedes:** —

---

## Context

Trong các đợt `B15..B19`, mọi đề xuất từ mô-đun thị giác máy tính và suy luận AI (`LOCATE_WORKPIECE_6D`, `EXTRACT_CAD_SEAMS`, `ANALYZE_CURVED_GROOVE`, `INSPECT_WELD_BEAD`) đều yêu cầu người vận hành bấm nút `ACCEPT` thủ công cho từng lần chạy. Khi mở rộng sang:
1. **Trợ lý VLM/LLM sinh hoặc chỉnh sửa cây kỹ năng `SkillFlow`** trên `repo-hmi-studio`, và
2. **Chế độ sản xuất tự động hàng loạt (`AUTO` / `AUT EXT` điều khiển bởi PLC)**, nơi công nhân chỉ gá phôi mới vào đồ gá và bấm nút chu kỳ (mỗi phôi lệch ngẫu nhiên vài `mm`/`deg`),

việc bắt thợ đứng bấm `ACCEPT` trên màn hình sau mỗi lần chụp camera ở mọi phôi sẽ triệt tiêu năng suất tự động hóa. Tuy nhiên, nếu mở cho LLM/VLA hoặc Vision tự ý đổi cấu trúc chương trình, tự lặp hàn sửa không giới hạn hoặc chấp nhận pose lệch lớn không kiểm soát trong `AUTO`, robot sẽ đâm đồ gá hoặc hàn cháy thủng phôi.

---

## Options

### Option A — Bắt buộc con người bấm `ACCEPT` tay trên HMI ở mọi chu kỳ Vision trong `AUTO` / `AUT EXT`
- **Ưu điểm:** Đơn giản, giữ nguyên cơ chế của `B16..B19`.
- **Nhược điểm:** Phá hỏng chu kỳ tự động không người can thiệp của dây chuyền `AUT EXT` PLC; không cạnh tranh được trong sản xuất công nghiệp thực tế.

### Option B — Cho phép mô hình VLA / LLM tự sinh hành động trực tiếp ở Run-Time miễn là qua `SafetyShield` 1 kHz
- **Ưu điểm:** Độ linh hoạt AI tối đa.
- **Nhược điểm:** `SafetyShield` 1 kHz giữ an toàn giới hạn khớp/vận tốc/vùng tĩnh nhưng không thể tự biết trình tự công nghệ hợp lý (ví dụ: LLM sinh vòng lặp hàn đè 5 lượt lên cùng một mối hàn gây thủng phôi, hoặc nhầm thứ tự mở kẹp phôi khi phôi đang treo trên không!).

### Option C — Kiến trúc Quyền Tự Chủ Có Biên 2 Tầng (Design-Time SHA-256 Human Gate + Run-Time 8-Gate Bounded Autonomy) ⭐
- **Ưu điểm:**
  - **Tầng 1 (Design-Time):** Con người kiểm duyệt trực quan 3D một lần toàn bộ cấu trúc cây `SkillFlow` + hộp dung sai `AllowedPoseEnvelope` và ký đóng băng thành **`ApprovedSkillTemplate` (SHA-256)** ghim chặt cả `revision` của các bảng hiệu chuẩn.
  - **Tầng 2 (Run-Time):** Trong `AUTO` / `AUT EXT`, hệ thống chạy tự động liên tục qua hàng trăm phôi không cần bấm tay **chỉ bên trong chiếc hộp đã duyệt** khi thỏa mãn đồng thời 8 cổng tất định (`G1..G8`), dưới quyền phủ quyết tối hậu 1 kHz của `SafetyShield`.
- **Nhược điểm:** Khi kỹ thuật viên hiệu chuẩn lại `TCP` hoặc `Base` (làm tăng `revision`), phải bấm xác nhận lại Template trước khi chạy lại `AUTO`.

---

## Decision

**Chọn Option C: Thiết lập cơ chế Quyền Tự Chủ Có Biên 2 Tầng mở rộng trên nền [ADR-004](ADR-004-safety-shield.md).**

1. **Tầng 1 — Design-Time Human Gate (`ApprovedSkillTemplate`):**
   - Mọi cây `SkillFlow` do VLM/LLM/Scan-to-Plan sinh ra hoặc chỉnh sửa đều mang trạng thái `DRAFT_PROPOSAL` (cấm chạy trong `AUTO` / `AUT EXT`).
   - Kỹ sư bắt buộc xem mô phỏng **3D Preview** đã vượt qua phép quét va chạm trên các đỉnh hộp `AllowedPoseEnvelope` (`VerifyTemplateEnvelopeOffline`) và ký duyệt 2 bước để đóng băng thành `ApprovedSkillTemplate`.
   - Mã băm **FIPS 180-4 SHA-256** của Template bắt buộc ràng buộc: `skill_flow_canonical_sha256`, `robot_model_id`, `tcp_id + tcp_revision`, `workpiece_frame_id + workpiece_frame_revision`, `sensor_calibration_id + sensor_calib_revision`, `workspace_zones_revision`, `payload_id + payload_revision`, `approved_perception_model_hashes`, `allowed_pose_envelope`, `max_loop_iterations`, và `max_autonomous_rework_passes <= 1`.
2. **Tầng 2 — Run-Time 8-Gate Bounded Autonomy (`AUTO` / `AUT EXT`):**
   - Chu kỳ tự động được phép gọi Vision và thực thi không cần bấm tay từng phôi khi và chỉ khi **cả 8 cổng `G1..G8` đồng thời PASS**:
     * `G1`: Khớp SHA-256 Template, khớp toàn bộ `revision` hiệu chuẩn/vùng cấm, `payload_verified == true` và hash model Vision được phê duyệt.
     * `G2`: Pose đo được thuộc $SE(3)$ hợp lệ và độ lệch nằm trọn trong `AllowedPoseEnvelope`.
     * `G3`: Đạt ngưỡng `confidence`, `inlier_ratio`, `icp_rms_mm`, tuổi dữ liệu tươi và phản hồi `< 500 ms` (`F068`).
     * `G4`: Mọi tinh chỉnh thông số/quỹ đạo trực tuyến nằm trong biên **`<= ±20%`** (`ADR-004`) và trần khớp (`0.35 rad` / `0.010 m`).
     * `G5`: `MotionBurst` với pose thực tế vượt qua `100%` Whole-Burst Preflight (`IK + OBB + Zones == CLEAR`).
     * `G6`: Kiểm định mối hàn sau hàn không trả `REJECT_DEFECT` và số lần tự động hàn sửa **`<= 1` lần/mối hàn** (lần kiểm thứ 2 chưa đạt `PASS_QUALITY` bắt buộc chốt dừng yêu cầu xác nhận 2 bước ở `MANUAL_T1`).
     * `G7`: Không vượt ngân sách vòng lặp `max_loop_iterations` và thời gian chờ I/O.
     * `G8`: **`SafetyShield` 1 kHz** giữ toàn quyền cắt/giữ vị trí tối hậu ở mọi chu kỳ `1 ms`.
3. **Chính sách Canary Model Rollout (`SHADOW_CANARY` mặc định):**
   - Mô hình thử nghiệm mới đăng ký từ `repo-hmi-studio` mặc định chỉ chạy ngầm ở chế độ **Shadow Mode** (ghi dự đoán đối chiếu vào `D9` `ai_predictions.jsonl`, `0` quyền điều khiển robot) cho tới khi vượt qua cổng hồi quy an toàn và được ký cập nhật vào danh sách hash phê duyệt của Template.

---

## Consequences

### Tích cực
- Giải phóng hoàn toàn chu kỳ sản xuất tự động `AUTO` / `AUT EXT` cho xưởng mà vẫn triệt tiêu rủi ro ảo giác LLM, trôi ngầm tọa độ `Base`/`TCP` hoặc lặp hàn sửa gây thủng phôi.
- Cho phép thu thập dữ liệu đối chiếu mô hình Canary thực chiến ngay trên dây chuyền với rủi ro cơ khí bằng `0`.

### Tiêu cực
- Phôi gá lệch vượt ra ngoài `AllowedPoseEnvelope` sẽ làm máy dừng chờ công nhân chỉnh lại gá thay vì cố tự uốn đường chạy liều lĩnh.

---

## References
- [ADR-004: Safety Shield](ADR-004-safety-shield.md)
- [04_VISION_VLA_TWO_TIER_AUTONOMY.md](../../docs/architecture/04_VISION_VLA_TWO_TIER_AUTONOMY.md)

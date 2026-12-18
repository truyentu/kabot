# 04 — QUYỀN TỰ CHỦ CÓ BIÊN 2 TẦNG CHO VISION + LLM/VLA (`C08` & `ADR-004`)

**Trạng thái:** TARGET_SPEC — Quyết định 4 (`Extends: ADR-004`, chi tiết hóa bởi [ADR-010](../../repo-docs/decisions/ADR-010-two-tier-bounded-autonomy.md))
**Last updated:** 2026-11-29
**Modules liên quan:** `M-EXEC`, `M-PER`, `M-WORLD`, `M-PLAN`, `M-SAFE`, `M-DATA` | **Boundaries:** `C07`, `C08`

---

## 1. [CURRENT] Hiện trạng Cơ chế Duyệt Tay Từng Phôi (`B15..B19`)

Trên baseline `B19` (`repo-perception-ai` @ `fbda89d`, `repo-controller-app` @ `8b00529`):
- Mọi kết quả suy luận từ `PerceptionDaemonHost` (`LOCATE_WORKPIECE_6D`, `EXTRACT_CAD_SEAMS`, `ANALYZE_CURVED_GROOVE`, `INSPECT_WELD_BEAD`) đều khóa cứng trường `review_status == "proposal"`, và các coordinator trong `repo-controller-app` chặn cứng `START_JOB` / `RESUME_JOB` cho tới khi người vận hành bấm lệnh `REVIEW_*` duyệt tay cho từng lần quét.
- Mô hình duyệt từng phôi bảo vệ tốt giai đoạn R&D nhưng làm đứt chu kỳ sản xuất tự động (`AUTO` / `AUT EXT` điều khiển bởi PLC) khi hàng loạt phôi cùng mã hàng gá lệch nhẹ vài milimét/độ trong đồ gá xưởng.
- Đồng thời, chưa có cơ chế đóng băng chữ ký cho cây kỹ năng sinh bởi LLM/VLM để ngăn trôi ngầm bảng tọa độ (`TCP`/`Base`) hoặc lặp hàn sửa vô tận.

---

## 2. [TARGET] Tầng 1 — Design-Time Human Gate (`ApprovedSkillTemplate`)

Nguyên tắc cốt lõi: **Con người duyệt không gian hành vi và biên an toàn một lần ở thời điểm thiết kế (Design-Time); máy tự động thực thi lặp lại bên trong chiếc hộp đã niêm phong đó ở thời điểm sản xuất (Run-Time).**

```mermaid
flowchart LR
    GEN["AI/VLM Composer, Scan-to-Plan\nhoặc Kỹ sư Chỉnh sửa Cây SkillFlow"] --> DRAFT["DRAFT_PROPOSAL\n(Cấm tuyệt đối AUTO / AUT EXT;\nchỉ cho thử bước T1 <= 250 mm/s)"]
    DRAFT --> SIM["3D Preview & Envelope Sweep\nKiểm IK + OBB + Zones trên\n2^6 đỉnh AllowedPoseEnvelope"]
    SIM -->|"Kỹ sư thẩm định 3D\n& ký duyệt 2 bước"| TMPL["ApprovedSkillTemplate (skill-template/1.0)\nĐóng băng SHA-256 + Pin toàn bộ Revision"]
```

### 2.1. Quy trình Thẩm định 3D & Đóng băng Template
1. Bất kỳ thay đổi nào trên cấu trúc nút `SkillFlow`, công thức hàn, biên dịch chuyển hoặc lời gợi ý từ LLM/VLM đều đặt chương trình về trạng thái `DRAFT_PROPOSAL`.
2. Trước khi nút `Approve & Freeze Template` được phép kích hoạt trên `repo-hmi-studio` / `repo-hmi-cobot` / `repo-hmi-kuka`, `repo-controller-app` bắt buộc chạy bài kiểm tra **`VerifyTemplateEnvelopeOffline`**:
   - Quét quỹ đạo danh định và tổ hợp các điểm cực trị của hộp **`AllowedPoseEnvelope`** (`±dx_max_mm, ±dy_max_mm, ±dz_max_mm, ±droll_deg, ±dpitch_deg, ±dyaw_deg`).
   - Đảm bảo 100% điểm kiểm tra đều có nghiệm IK liên tục nhánh, `Capsule-OBB == CLEAR`, `WorkspaceZoneMonitor == CLEAR`, và tải trọng công cụ đạt `payload_verified == true`.
3. Khi kỹ sư bấm xác nhận 2 bước, hệ thống xuất bản bản ghi bất biến **`ApprovedSkillTemplate` (`skill-template/1.0`)** lưu nguyên tử (`*.tmp -> rename`) kèm chữ ký băm **FIPS 180-4 SHA-256**.

### 2.2. Manifest Băm Bất biến Ghim Chặt Revision (Chống Trôi Ngầm Khung Tọa độ)
Nếu chỉ băm tên chuỗi `tcp_id = "torch_1"` hay `workpiece_frame_id = "base_1"`, việc kỹ thuật viên dạy lại `base_1` dịch đi `150 mm` dưới cùng tên ID sẽ làm hỏng hoàn toàn biên va chạm đã duyệt! Do đó dữ liệu đưa vào hàm băm `template_sha256` **bắt buộc ghim cứng cả ID lẫn số `revision` nguyên dương**:

```json
{
  "schema": "skill-template/1.0",
  "template_id": " bracket_mig_cell_v3 ",
  "skill_flow_canonical_sha256": "e3b0c442...",
  "robot_model_id": "KUKA_KR10_R1420",
  "tcp_id": "torch_mig_350a", "tcp_revision": 4,
  "workpiece_frame_id": "fixture_bay_a", "workpiece_frame_revision": 7,
  "sensor_calibration_id": "handeye_laser_01", "sensor_calib_revision": 3,
  "workspace_zones_revision": 5,
  "payload_id": "torch_mig_payload", "payload_revision": 2,
  "approved_perception_model_hashes": ["9f86d081..."],
  "allowed_pose_envelope": {
    "dx_max_mm": 15.0, "dy_max_mm": 15.0, "dz_max_mm": 8.0,
    "droll_max_deg": 3.0, "dpitch_max_deg": 3.0, "dyaw_max_deg": 5.0
  },
  "autonomy_limits": {
    "max_online_trim_ratio": 0.20,
    "max_scene_age_ms": 1500,
    "min_confidence": 0.88, "min_inlier_ratio": 0.75, "max_icp_rms_mm": 0.60,
    "max_perception_retries": 2,
    "max_loop_iterations": 100,
    "max_autonomous_rework_passes": 1
  }
}
```

---

## 3. [TARGET] Tầng 2 — Run-Time 8-Gate Bounded Autonomy (`AUTO` / `AUT EXT`)

Trong chế độ `AUTO` hoặc `AUT EXT`, `HybridBurstOrchestrator` được phép tự động kích hoạt Vision, nhận bù pose phôi và thực thi chu kỳ sản xuất liên tục **không cần bấm ACCEPT tay từng phôi** khi và chỉ khi **cả 8 cổng giao tất định (`G1..G8`) đồng thời đạt `PASS`**:

| Cổng | Tên Cổng Kiểm Soát | Điều kiện Toán học / Logic Bắt buộc (`PASS`) | Hành vi Fail-Closed khi Vi phạm |
|---|---|---|---|
| **`G1`** | **Template & Revision Pin** | `template_sha256` hợp lệ; mọi `tcp_revision`, `workpiece_frame_revision`, `sensor_calib_revision`, `workspace_zones_revision`, `payload_revision` (`verified==true`) và hash model Vision đang active khớp 100% với manifest. | Chặn ngay từ đầu chu kỳ (`TEMPLATE_CONTEXT_DRIFT`), yêu cầu thẩm định lại 3D Preview. |
| **`G2`** | **Pose Envelope & $SE(3)$** | Biến đổi đo được $T_{\text{meas}}$ thỏa `VerifyRigidTransformSE3` (`\|R^T R - I\|_F <= 1e-4, det(R)=+1`) và vector sai lệch $(\Delta x, \Delta y, \Delta z, \Delta\phi_x, \Delta\phi_y, \Delta\phi_z)$ so với pose chuẩn nằm trọn trong `allowed_pose_envelope`. | Giữ phôi ở trạng thái dừng an toàn (`POSE_OUTSIDE_APPROVED_ENVELOPE`), báo đèn/PLC chờ người kiểm tra đồ gá. |
| **`G3`** | **Perception Quality & `F068`** | `confidence >= min_confidence`, `inlier_ratio >= min_inlier_ratio`, `rms_mm <= max_icp_rms_mm`, tuổi mẫu `<= max_scene_age_ms`, và cuộc gọi IPC hoàn tất `< 500 ms`. | Thử lại tối đa `max_perception_retries`; nếu vẫn lỗi hoặc daemon Vision sập/timeout `< 500 ms` thì dừng an toàn không treo bộ điều khiển. |
| **`G4`** | **Bounded Trim (`ADR-004`)** | Mọi điều chỉnh tốc độ hàn, tốc độ cấp dây (`trim_ratio`) nằm trong `[-0.20, +0.20]`; bù đường hàn trực tuyến không vượt `±5 mm` Cartesian và trần khớp (`0.35 rad` / `0.010 m`). | Kẹp cứng vào biên `±20%` (kèm cờ audit `trim_clamped=true`) hoặc `REJECT` nếu vượt biên an toàn đường hàn. |
| **`G5`** | **Live Whole-Burst Preflight** | Với pose thực tế vừa đo của phôi hiện tại, toàn bộ `MotionBurst` vượt qua 100% 6 bước preflight (`IK + Lookahead + Payload + Capsule-OBB + Zones + dry-run Shield == CLEAR`). | Từ chối phát chuyển động với **`0` dịch chuyển khớp** (`LIVE_PREFLIGHT_BLOCKED`), không bao giờ chạy thử may rủi. |
| **`G6`** | **Bead QA & Single-Shot Rework** | Sau hàn nếu quét ISO 5817: `PASS_QUALITY` $\rightarrow$ hoàn tất phôi; `REWORK_CAP_PROPOSAL` chỉ được tự động hàn sửa **tối đa `<= 1` lần/mối hàn** rồi bắt buộc quét lại. | Nếu gặp `REJECT_DEFECT` hoặc sau **1 lần rework** vẫn chưa đạt `PASS_QUALITY`, lập tức chốt `bead_reject_latched_ = true`, cấm chạy tiếp `AUTO` tới khi xác nhận 2 bước ở `MANUAL_T1` (chống hàn chồng thủng phôi). |
| **`G7`** | **Loop & Timeout Budget** | Số vòng lặp động `<= max_loop_iterations` và thời gian chờ `$IN` `<= wait_timeout_ms`. | Dừng có kiểm soát (`EXECUTION_BUDGET_EXCEEDED`), ngắt hồ quang an toàn. |
| **`G8`** | **1 kHz `SafetyShield` Veto** | Mỗi chu kỳ 1 ms tại tầng Hard-RT, `SafetyShield::Verify()` kiểm độc lập vị trí, vận tốc, gia tốc, kỳ dị `3D..6D`, vùng Cartesian và E-stop/fault. | Phủ quyết tối hậu ở 1 kHz (`HOLD` vị trí hiện tại hoặc ngắt STO phần cứng); không tầng AI/Orchestrator nào được bypass. |

---

## 4. [TARGET] Quản trị Canary Model Rollout & Nhật ký Kiểm toán (`D9`/`D10`)

Để `repo-hmi-studio` có thể triển khai vòng lặp cải tiến mô hình (Data Flywheel) mà không phá vỡ cổng `G1` trên dây chuyền đang sản xuất:

1. **Chế độ mặc định — `SHADOW_CANARY` (An toàn tuyệt đối cho sản xuất):**
   - Khi kỹ sư gọi `REGISTER_CANARY_MODEL` và bật `SET_CANARY_SHADOW_MODE`, `PerceptionDaemonHost` chạy mô hình chính thức (`Active`) để trả kết quả điều khiển, đồng thời chạy không đồng bộ mô hình thử nghiệm (`Canary`) trên bản sao khung dữ liệu cảm biến (có ngân sách CPU/GPU tách riêng, không làm chậm đường chính quá `500 ms`).
   - Toàn bộ cặp kết quả `{ active_pose, canary_pose, delta_mm, delta_deg, canary_latency_ms }` được ghi vào luồng `D9` (`ai_predictions.jsonl`) với nhãn `role: "shadow_canary"`, **tuyệt đối `0` ảnh hưởng tới chuyển động robot**.
2. **Chế độ thăng cấp — `PROMOTED_ACTIVE`:**
   - Mô hình Canary chỉ được phép chuyển lên điều khiển thực tế khi: (a) vượt qua bộ kiểm thử hồi quy an toàn (`safety_regression_passed == true` trong `ModelRegistry`), và (b) kỹ sư ký cập nhật danh sách `approved_perception_model_hashes` của `ApprovedSkillTemplate` (hoặc kích hoạt `ROLLBACK_MODEL` tức thì về bản trước nếu tỷ lệ chặn ở cổng `G2`/`G3` tăng bất thường).
3. **Truy xuất nguồn gốc đầy đủ (`StructuredLogbook` + `D9` + `D10`):**
   - Mỗi chu kỳ tự chủ đều ghi một bản ghi kiểm toán đồng bộ thời gian `< 1 ms` gồm `template_id`, `template_sha256`, `measured_pose_delta`, trạng thái `G1..G8` và mã can thiệp nếu bị chặn, đảm bảo truy vết pháp lý 100% cho mọi mối hàn xuất xưởng.

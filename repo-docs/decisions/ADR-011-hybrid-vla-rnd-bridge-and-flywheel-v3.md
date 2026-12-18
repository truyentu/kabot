# ADR-011: Kiến Trúc Lai Cho Prototype R&D (`SERVO_STREAM_VLA` + Leaf Skill Sạch Bản Quyền + Data Flywheel `LeRobotDataset v3.0`)

**Trạng thái:** `Accepted` *(Chủ dự án đã phê duyệt ngày 2026-12-07; đã cập nhật `ADR Index` tại `README.md` và đính chính `DATA_MODEL.md#L287`)*
**Last updated:** 2026-12-07
**Date:** 2026-12-07
**Deciders:** Chủ dự án (CEO/Architect)
**Extends:** [ADR-004](ADR-004-safety-shield.md), [ADR-006](ADR-006-hard-rt-pod-v1.md), [ADR-008](ADR-008-hybrid-burst-ir-execution.md), [ADR-009](ADR-009-ndof-mixed-revolute-prismatic-units.md), [ADR-010](ADR-010-two-tier-bounded-autonomy.md) *(bảo toàn nguyên vẹn `100%` các ADR cũ, không sửa bất kỳ ADR nào đã `Accepted`)*
**Supersedes:** —

---

## Context

Sau khi bóc tách định lượng `80/80` bài báo học thuật trong `docs/research/papers_intrinsic_vla/` (tổng hợp tại `docs/research/deep_dives/00..04_*.md`) và kiểm toán trực tiếp 9 repo mã nguồn hiện hữu của `generic_robot_control`, dự án cần xác lập kiến trúc cho giai đoạn **Prototype R&D tích hợp thử nhanh VLA / 3D Policy + Tiếp xúc lực** trên simulation/bench, đồng thời bảo toàn con đường nâng cấp thẳng sang sản xuất thương mại mà không phải viết lại lõi an toàn hay vi phạm bản quyền phần mềm:

1. **Giới hạn thực nghiệm của VLA/Policy hiện hành:** Hệ agentic đỉnh nhất (`Gemini Robotics 1.5`) vẫn có tỷ lệ lỗi subtask `22%`; các VLA tiếp xúc tốt nhất (`ForceVLA2`, `ForceDelta-VLA`) đạt `66–82%`; chính sách thuần vị trí chỉ đạt hạng điều khiển được `rank(C) <= 6 < 12` (`50%`) trong không gian lực-vị trí. Do đó, VLA không được phép điều phối toàn cell hay thay thế `HybridBurstOrchestrator` / `SafetyShield` 1 kHz.
2. **Khoảng trống cầu nối 20–50 Hz AI → 1 kHz Hard-RT:** `DoubleSScalar` hiện tại khóa cứng $a_0 = a_1 = 0$ và từ chối vận tốc đảo chiều; `RtTrajectoryTrackerN` khóa lỗi `FEEDBACK_DIVERGED` khi lệch `> 1e-4`; `SolveNdofWorkcellQp11` chỉ hỗ trợ box constraint (chưa có bất đẳng thức tuyến tính CBF $A\dot{q} \le b$); và tay máy công nghiệp Delta B3-E CiA-402 CSP 1 kHz không có API mô-men khớp trực tiếp kiểu Franka.
3. **Rủi ro bản quyền `LICENSE` & nghẽn Data Plane:** Các công cụ phổ biến trong bài báo mang bẫy pháp lý nặng (`FastSAM` là `AGPL-3.0`, `SAM-6D` không có `LICENSE`, `GR00T-N1-2B`/`FoundationPose` là NVIDIA Non-Commercial, `ManiSkill3` assets là `CC BY-NC 4.0`). Ở tầng dữ liệu, `JointStateLogger` ghi JSONL phình `1.2–1.6 GB/h` làm vượt trần `256 MB` của `SessionReplayEngine` chỉ sau `10–13 phút`, `dataset_builder.py` hardcode `6` trục (bỏ trục `7..11`), và `DATA_MODEL.md#L287` đề xuất `UMI rig` vốn có sai số SLAM ATE `6.1 mm` (`12×` dung sai hàn `±0.5 mm`).
4. **Ràng buộc hạ tầng R&D hiện tại:** Máy phát triển chính là Windows/MSVC (không có GPU NVIDIA cục bộ), trong khi mô phỏng GPU (`ManiSkill3`/`Isaac Lab`) và huấn luyện/suy luận VLA chạy trên máy chủ Linux GPU riêng hoặc cloud GPU.

---

## Options

### Option A — Thử nghiệm VLA độc lập thuần Python/ROS2 ngoài `generic_robot_control`
- **Ưu điểm:** Dựng demo nhanh trong vài ngày bằng script Python rời.
- **Nhược điểm:** Không kiểm chứng được cầu nối thực tế xuống `repo-core-kernel` (`1 kHz`, `0`-heap, `SafetyShield`, `sizeof(SafetyConfig)==792`); khi chuyển về sản phẩm phải viết lại từ đầu toàn bộ lớp bridge, watchdog, compliance và data pipeline.

### Option B — Thay thế toàn bộ Kiểu 1 (`burst-ir/1.0`) bằng VLA đầu-cuối (End-to-End VLA)
- **Ưu điểm:** Kiến trúc đơn nhất, linh hoạt với vật thể phi cấu trúc.
- **Nhược điểm:** Trái ngược nguyên tắc `80% cổ điển / 20% AI` (`CLAUDE.md#L40`) và `ADR-010 Option B`; tỷ lệ lỗi `18–34%` không đạt SLA công nghiệp; mất toàn bộ năng lực hàn sub-mm và khả năng kiểm chứng tiền kiểm tĩnh `0-Motion on Reject`.

### Option C — Kiến trúc Lai 2-Máy (`Kiểu 1 Xương Sống — Kiểu 2 Leaf Skill Có Biên`) + `SERVO_STREAM_VLA` + `LeRobotDataset v3.0` Sạch Bản Quyền ⭐
- **Ưu điểm:**
  - Chạy trọn vòng **Full-Loop E2E** (Thu dữ liệu → `LeRobotDataset v3.0` → Policy → `SERVO_STREAM_VLA` → `SafetyShield 1 kHz`) ngay từ pha R&D trên cấu hình 2 máy (Windows/MSVC cho C++ Hard-RT/Bridge/Flywheel + Linux GPU cho Sim/Policy).
  - Giữ sạch bản quyền thương mại ngay trên đường chính (`DP3 MIT`, `SmolVLA Apache-2.0`, `Ruckig MIT`, `cuRobo/SAM 2/LeRobot Apache-2.0`, `ManiSkill3` code `Apache-2.0` + URDF/CAD riêng của GRC) và giữ sạch binary IP `repo-core-kernel` (viết clean-room QP C++17 `0`-heap, không thêm Apache Arrow C++ vào Windows/MSVC).
  - Bảo toàn `100%` `abi_rt_v1.h`, `sizeof(SafetyConfig) == 792`, `ADR-004..010` và `PENDING_LINUX_HW`.
- **Nhược điểm:** Cần duy trì ranh giới đồng bộ proxy LAN/TCP giữa Máy 2 (Linux GPU) và Máy 1 (Windows C++) trong pha simulation trước khi gộp về POSIX SHM cục bộ trên Linux `PREEMPT_RT`.

---

## Decision

**Chọn Option C: Chuẩn hóa kiến trúc lai cho Prototype R&D và nền mở rộng thương mại trên `generic_robot_control`.**

1. **Phân vai Kiểu 1 & Kiểu 2 (`80% cổ điển / 20% AI`):**
   - Kiểu 1 (`skill-flow/1.0 → 2.0` + `burst-ir/1.0` + `G1..G8`) giữ `100%` quyền điều phối cell, PLC I/O, hồ quang và `Halt()`.
   - Chính sách Kiểu 2 chỉ được gọi như **Leaf Skill bị đóng hộp** bên trong `AllowedPoseEnvelope` + biên lực cứng, mặc định triển khai ở chế độ **`SHADOW_CANARY`** (`0` quyền điều khiển, cấm mở ghi SHM lệnh) trước khi phê duyệt 2 bước `T1 + Expert`.
2. **Hợp đồng `SERVO_STREAM_VLA` tách biệt & bảo toàn ABI cũ (`repo-contracts` + `repo-core-kernel` + `repo-hardware`):**
   - Giữ nguyên bit-identical [abi_rt_v1.h](file:///e:/DEV_CONTEXT_PROJECTs/generic_robot_control/repo-contracts/include/robotcontracts/abi_rt_v1.h) và `sizeof(SafetyConfig) == 792` (`25 offsetof`).
   - Bổ sung `abi_vla_v1.h` thuần C11 (`0` atomic): `VlaChunkPacketV1` (`20,608 B`), `FtWrenchFeedbackV1` (`128 B`), kết nối qua `VlaShmRingBufferV1` (`82,624 B`, `mlock` + Lease Watchdog kẹp trần phía RT, tăng `active_session_epoch` khi E-Stop/Fault).
   - Trong `repo-core-kernel/src/`: vendor **`Ruckig<11>` Community (`MIT`, `-fno-exceptions`, `0`-heap, kẹp $a_f$ có dấu)** song song với `DoubleSScalar`/`BurstStepTrackerN`; thêm `SafetyDynamicLimitsPod` (`j_max[11]`), **`Deviation Admittance / Second-Order FDCC + Energy Tank`**, bộ giải **clean-room C++17 `0`-heap `NdofCbfQp11`** (`n<=11, M<=128` bất đẳng thức $A\dot{q}\le b$), **`SafetyShield::Verify v2`** (`j_max` + $\Omega$ + `WorkspaceZoneMonitor`), và rollback trạng thái `q_virt`/`Ruckig` trên **cả `CLAMP` lẫn `REJECT`**.
3. **Thang Policy & Tách 2 Máy R&D (`repo-perception-ai`):**
   - Máy 1 (Windows/MSVC): chạy C++ Hard-RT + Bridge + Contact-Wall 1 kHz bench + Python Flywheel. Máy 2 (Linux GPU / Cloud): chạy `ManiSkill3` (chỉ nạp CAD/URDF riêng GRC) / `Isaac Lab` (`Tiled-Camera`) + Policy Server + `RTC` (đã vá 6 lỗi) kết nối sang Máy 1 qua LAN/TCP proxy.
   - Thang kiểm chứng 2 bậc trên đường chính: **Bậc 1 = `DP3` (`MIT`)** (3D tiếp cận/gắp) → **Bậc 2 = `SmolVLA 450M` (`Apache-2.0`) + nhánh Force clean-room** (`100 Hz` F/T + cổng tiếp xúc $\phi$ / `CRAFT VIB` sau VLM) cho Peg-in-Hole / Surface Wiping.
4. **Kỷ luật bản quyền `LICENSE` (Commercial-Clean Primary + Isolated R&D Eval):**
   - Đường chính thương mại chỉ cho phép mã/weights `MIT`/`Apache-2.0`/`BSD` hoặc commercial agreement (`C-Fast-FoundationStereo`, `SAM 2`, `BiSeNetV2`, `cuRobo/nvblox`, `Ruckig`, `DP3`, `SmolVLA`, `openpi` tuân thủ Gemma Terms, `HIL-SERL`, `LeRobot`, `ManiSkill3` code + CAD/URDF riêng).
   - Mọi model Non-Commercial (`GR00T-N1-2B`, `FoundationPose`) chỉ được phép đánh giá trong thư mục `research_eval/` cách ly hoàn toàn khỏi build phát hành.
   - **Cấm tuyệt đối** nhúng `FastSAM` (`AGPL-3.0`), `SAM-6D` (All Rights Reserved), `SafeVLA` (`CC BY-NC 4.0`) và 3D assets `CC BY-NC 4.0` của `ManiSkill3` vào nhánh sản phẩm.
5. **Data Plane `0`-Arrow-C++ & Chuẩn `LeRobotDataset v3.0` (`repo-controller-app` + `repo-perception-ai/flywheel/`):**
   - Tầng C++ giữ `0` phụ thuộc Arrow/Parquet nặng trên Windows/MSVC: ghi luồng xoay vòng `<= 64 MB`/chunk (bỏ lặp trùng `6+11` khớp, giữ mở stream D3, đóng `B21-DEBT-01`).
   - Tầng Python `flywheel/lerobot_converter.py` (`pyarrow` sẵn có) chuyển `D1` (11-DOF SI) + `D2` (`6-axis F/T` + history `100–300 Hz`) + `D3` (full Weld tách khỏi `observation.state`) + `D4` (`camera.mcap`) + `D7..D10` sang **`LeRobotDataset v3.0`** (ZSTD Parquet + MP4/FFV1 `gray12le` kẹp dải `[0.15, 2.50] m` đạt `~0.34 mm @ 0.5 m` + bảo toàn raw `16UC1` trong `camera.mcap`), áp dụng Bộ lọc 4 tầng (Quarantine D10 → Force-Aware No-Op → Force Anomaly `>3σ` → Energy Score OOD + `meta/stats.json` đủ `q01..q99`).
   - Đính chính quy trình thu mẫu xưởng (cập nhật tham chiếu của `DATA_MODEL.md §6`): **cấm dùng `UMI` (`6.1 mm` ATE) cho hàn/tiếp xúc thép cứng**; dùng **Force-GELLO (`<\$600`)** cho tiếp xúc/mài/lắp ráp và **HIL-UMI (Quest 3)** cho OOD Machine Tending.

---

## Consequences

### Tích cực
- Thử nghiệm được trọn vòng **Full-Loop VLA/3D Policy → Hard-RT 1 kHz SafetyShield** ngay bằng hạ tầng hiện có mà không tốn tháng build Arrow C++ hay mua phần cứng sớm.
- Loại trừ ngay từ đầu rủi ro lây nhiễm bản quyền `AGPL-3.0` / `Non-Commercial`, giúp code Prototype R&D nâng thẳng sang sản phẩm thương mại.
- Toàn bộ nợ Data Plane thật (`DP-01..DP-09`, `B21-DEBT-01`) được dọn sạch ngay trong Wave 1.

### Tiêu cực
- Chưa có bằng chứng vật lý ổn định pha `FDCC + Wrist F/T` trên Delta B3-E chạm thép cứng và chưa có worst-case latency Linux thật cho tới khi mở khóa Wave 4 (`PENDING_LINUX_HW`).
- Phải duy trì bản clean-room cho lớp QP (`NdofCbfQp11`) và nhánh Force trên `SmolVLA` thay vì chép trực tiếp mã nghiên cứu chưa rõ license.

---

## References
- [ADR-004](ADR-004-safety-shield.md) · [ADR-006](ADR-006-hard-rt-pod-v1.md) · [ADR-008](ADR-008-hybrid-burst-ir-execution.md) · [ADR-009](ADR-009-ndof-mixed-revolute-prismatic-units.md) · [ADR-010](ADR-010-two-tier-bounded-autonomy.md)
- [HYBRID-AI-V6-RND-MASTER-PLAN.md](../../docs/plans/HYBRID-AI-V6-RND-MASTER-PLAN.md)
- [00_SYNTHESIS_HYBRID_AI_ARCHITECTURE_FOR_GRC.md](../../docs/research/deep_dives/00_SYNTHESIS_HYBRID_AI_ARCHITECTURE_FOR_GRC.md) · [01_RT_BRIDGE_COMPLIANCE_AND_CBF_SAFETY.md](../../docs/research/deep_dives/01_RT_BRIDGE_COMPLIANCE_AND_CBF_SAFETY.md) · [04_DATA_TELEOP_SIM_AND_FLYWHEEL.md](../../docs/research/deep_dives/04_DATA_TELEOP_SIM_AND_FLYWHEEL.md)
- [DATA_MODEL.md](../architecture/DATA_MODEL.md)

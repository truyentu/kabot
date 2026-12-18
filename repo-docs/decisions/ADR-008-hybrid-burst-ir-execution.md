# ADR-008: Thực Thi Thống Nhất KRL & SkillFlow Qua Non-RT Hybrid Burst IR

**Trạng thái:** Accepted (by owner `/grill-me` decision, 2026-11-29)
**Last updated:** 2026-11-29
**Date:** 2026-11-29
**Deciders:** Chủ dự án (CEO/Architect)
**Extends:** [ADR-002](ADR-002-serialization-format.md), [ADR-004](ADR-004-safety-shield.md), [ADR-006](ADR-006-hard-rt-pod-v1.md) *(không sửa bất kỳ ADR cũ nào)*
**Supersedes:** —

---

## Context

Hệ thống phải thực thi đồng thời hai mô hình lập trình robot đối lập nhau về hình thức biểu diễn:
1. **Ngôn ngữ dòng lệnh công nghiệp KUKA KRL (`F034` `.src/.dat` + Nabot `PendelWelding 1.0.3`):** Có biến cục bộ/toàn cục, vòng lặp `IF/WHILE`, chờ tín hiệu ngoại vi `WAIT FOR $IN[n]`, ngắt thời gian thực `INTERRUPT DECL ... BRAKE / RESUME`, trộn góc `C_DIS`, và tính năng lùi đường `#BSTEP` kèm 4 trạng thái mũi tên đỏ.
2. **Đồ thị kỹ năng có kiểu `SkillFlow` (`C08` `skill-flow/1.0` JSON):** Cây kéo-thả trên `repo-hmi-cobot` và `repo-hmi-studio`, gọi Vision động, gắp-đặt `Machine Tending` hoặc hàn đa lớp, cần tô sáng khối lệnh đang chạy theo `node_id`.

**Các cạm bẫy kiến trúc nếu thiết kế sai:**
- Nếu viết 2 bộ thông dịch/điều phối riêng biệt (một cho KRL, một cho `SkillFlow`), mọi quy tắc an toàn (xung đột `$OUT` với `SPS.SUB`, dừng `STOP 2`, dập hồ quang khi ngắt, tiền kiểm vùng cấm OBB/Zones, lùi `#BSTEP`) sẽ bị nhân đôi và lệch hành vi.
- Nếu biên dịch tĩnh toàn bộ chương trình thành 1 mảng điểm khớp phẳng ngay từ đầu, robot không thể rẽ nhánh theo `$IN` hay kết quả Vision động. Ngược lại, nếu thông dịch từng dòng đơn lẻ không gom cụm, bộ quy hoạch không thể trộn góc `C_DIS` hay phát hiện va chạm/kỳ dị ở đoạn cuối đường hàn trước khi robot bắt đầu chạy.
- Bên cạnh đó, `RtTrajectoryTrackerN` hiện tại chỉ nhận `JointPtpNPlan` đơn đoạn dừng hẳn, chưa bám được quỹ đạo liên tục đa đoạn trên `3..11` trục.

---

## Options

### Option A — Hai bộ máy thực thi tách rời (`KrlExecutor` riêng + `SkillTreeRunner` riêng)
- **Ưu điểm:** Mỗi bộ máy bám sát cú pháp riêng của ngôn ngữ đầu vào.
- **Nhược điểm:** Chia đôi bề mặt kiểm thử an toàn; lỗi rò hồ quang khi ngắt hoặc lệch khóa `#BSTEP` sẽ lặp lại ở hai nơi; vi phạm nguyên tắc lõi điều khiển thống nhất.

### Option B — Đẩy máy ảo thông dịch KRL / đồ thị xuống thẳng tiến trình Hard-RT 1 kHz
- **Ưu điểm:** Độ trễ phản ứng rẽ nhánh I/O nhỏ tới mức `1 ms`.
- **Nhược điểm:** Vi phạm trực tiếp [ADR-006](ADR-006-hard-rt-pod-v1.md) và `.claude/rules/rt-path.md` (phát sinh trạng thái phức tạp, ngăn xếp gọi hàm động và nguy cơ vượt ngân sách `< 1000 µs` trong vòng lặp RT).

### Option C — Hội tụ về Non-RT `burst-ir/1.0` + `HybridBurstOrchestrator` + `BurstStepTrackerN` ⭐
- **Ưu điểm:**
  - Hai trình biên dịch đầu vào mỏng (`KrlFrontendCompiler` & `SkillFlowFrontendCompiler`) cùng hạ mã về một IR duy nhất **`burst-ir/1.0`** gắn thẻ `SourceSpanPod` (`48B` POD gồm cả `line_no` lẫn `node_id`).
  - Một `HybridBurstOrchestrator` duy nhất ở tầng Non-RT xử lý rẽ nhánh động, `WAIT FOR $IN`, `INTERRUPT` và gom chuỗi chuyển động liên tiếp thành **`MotionBurst`** để chạy **Whole-Burst Preflight 6 bước** trước khi nạp cửa sổ POD cố định (`<= 256` mẫu, `C05`) sang `BurstStepTrackerN`.
  - Giữ kênh Hard-RT 1 kHz thuần khiết `1 setpoint/cycle` (`RtCommandV1` `256B` POD) dưới quyền kiểm soát cuối của `SafetyShield`.
- **Nhược điểm:** Phải định nghĩa chính xác ngữ nghĩa rào chắn dừng chính xác (`Exact-Stop Barrier`) tại các điểm chuyển giao giữa chuyển động và I/O/Vision.

---

## Decision

**Chọn Option C: Chuẩn hóa kiến trúc thực thi thống nhất `Hybrid Burst IR` trong `repo-controller-app`.**

1. **Biểu diễn trung gian chung `burst-ir/1.0` & `SourceSpanPod` (`48B`):** Mọi khối lệnh và mẫu quỹ đạo mang thông tin nguồn `{ module_id, line_no, col_no, dialect, flags, node_id[36] }` phục vụ đồng thời mũi tên dòng KRL và highlight khối `SkillFlow`.
2. **Whole-Burst Preflight nguyên khối (Zero-Motion on Reject):** Mọi `MotionBurst` bắt buộc vượt qua đủ 6 bước tiền kiểm (`IK` đa trục $\rightarrow$ `Lookahead/Spline/Weave` + giảm tải Payload $\rightarrow$ kiểm xung đột `$OUT` với `SPS.SUB` $\rightarrow$ `Capsule-OBB` $\rightarrow$ `WorkspaceZoneMonitor` $\rightarrow$ tiền xác minh `SafetyShield`). Bất kỳ vi phạm nào đều từ chối cả burst với **`0` chuyển động khớp**.
3. **Bộ bám thống nhất `BurstStepTrackerN` (`3..11` trục):** Thay thế sự phân mảnh giữa `ContinuousMotionExecutor` / `MultiAxisStepExecutor` / `RtTrajectoryTrackerN`, đọc cửa sổ trượt POD cố định `<= 256` mẫu (`C05`), nội suy thời gian ảo $\tau(t)$, thực thi phanh giữ đường đơn điệu `STOP 2` và phát đúng 1 `RtCommandV1`/chu kỳ sang `RtCycle` $\rightarrow$ `RtSeamCorrector` $\rightarrow$ `SafetyShield`.
4. **Tách bạch nghiêm ngặt `KRL_ISR_RESUME` và `IPC_RESUME_JOB`:** Trong chương trình con ngắt KRL, `KRL_ISR_RESUME` thực hiện **hủy phần quỹ đạo còn lại, thu hồi ngăn xếp về cấp `INTERRUPT DECL` và khóa dập tắt hồ quang tức thì (`0` rò lửa)**; chỉ khi ISR kết thúc không có `KRL_ISR_RESUME` thì quỹ đạo mới đi tiếp từ `$POS_RET`.
5. **Bộ đệm vết lùi `BackwardTraceRingBuffer` (`#BSTEP`):** Chỉ lùi hình học trong `MANUAL_T1 <= 250 mm/s` với Deadman lease `<= 250 ms` và `ArcOn == false`; không bao giờ hoàn tác `$OUT`/biến số; khóa đảo sang chạy tiến sau `PTP_REL`/`LIN_REL` cho tới khi chọn lại BCO.
6. **Bảo toàn tính trung thực nghiệm thu `M1`:** `burst-ir/1.0` không thay thế và không được dùng để đánh dấu hoàn thành tiêu chí FlatBuffers `F2/F4` gốc còn mở trong `M1_ACCEPTANCE.md`.

---

## Consequences

### Tích cực
- Một nguồn sự thật duy nhất cho mọi luật an toàn chuyển động, hàn, ngắt và `#BSTEP` trên cả 3 dòng HMI.
- Triệt tiêu hoàn toàn nguy cơ robot chạy được nửa đường mới dừng gấp do va chạm OBB, vùng cấm hoặc kỳ dị cuối đoạn.

### Tiêu cực
- Độ trễ rẽ nhánh động tại rào chắn `IO_SYNC_BARRIER` / `PERCEPTION_CALL` chịu jitter của tầng Non-RT (`~1–5 ms`), đòi hỏi các tác vụ phản xạ tức thời theo vị trí phải dùng lệnh `TRIGGER` đã tiền biên dịch gắn sẵn trên mẫu của `BurstStepTrackerN`.

---

## References
- [ADR-002: Serialization Format](ADR-002-serialization-format.md) · [ADR-004: Safety Shield](ADR-004-safety-shield.md) · [ADR-006: Hard-RT POD v1](ADR-006-hard-rt-pod-v1.md)
- [02_HYBRID_BURST_IR_EXECUTION.md](../../docs/architecture/02_HYBRID_BURST_IR_EXECUTION.md)

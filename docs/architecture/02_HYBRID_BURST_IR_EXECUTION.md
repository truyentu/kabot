# 02 — THỰC THI THỐNG NHẤT Ở BACKEND: HYBRID BURST IR (`F034` KRL & `C08` SKILLFLOW)

**Trạng thái:** TARGET_SPEC — Quyết định 2 (`Extends: ADR-002, ADR-004, ADR-006`, chi tiết hóa bởi [ADR-008](../../repo-docs/decisions/ADR-008-hybrid-burst-ir-execution.md))
**Last updated:** 2026-11-29
**Modules liên quan:** `M-APP`, `M-EXEC`, `M-PLAN`, `M-WELD`, `M-TRJ`, `M-RT` | **Boundaries:** `C01`, `C02`, `C05`, `C08`

---

## 1. `[CURRENT]` Hiện Trạng Luồng Thực Thi Chuyển Động & Kỹ Năng (`B19`)

Trên baseline `B19` (`repo-core-kernel` @ `3b9c03e`, `repo-controller-app` @ `8b00529`):
- `RtTrajectoryTrackerN` trong `repo-core-kernel` hiện **chỉ nhận `JointPtpNPlan` đơn đoạn dừng hẳn (`rest-to-rest`)**, chưa trực tiếp nhận quỹ đạo trộn góc liên tục `LIN`/`CIRC` `C_DIS`, `CartesianSplinePlan`, `JointSplinePlanN` hay lắc mỏ hàn `PendelWeave`.
- Trong `repo-controller-app`, việc phát mẫu liên tục xuống `RtCycle` đang chia tách giữa `ContinuousMotionExecutor` (`6` trục), `MultiAxisStepExecutor` (`6..11` trục) và [TypedSkillLifecycleRunner](../../repo-controller-app/include/robotcontroller/planning/JointSplineSkillAndReworkPlanner.hpp) (3 kỹ năng cố định: `MACHINE_TEND_PICK_PLACE`, `POSTWELD_LASER_INSPECT_SWEEP`, `APPROVED_CAP_REWORK_PASS`).
- Chưa có trình biên dịch KRL (`.src/.dat`) hay trình thực thi đồ thị `SkillFlow` có rẽ nhánh động (`IF/WHILE`, `WAIT FOR $IN`, `INTERRUPT`), và lùi đường hiện tại (`STEP_BACKWARD_ON_PATH` của Wave 7) mới phục vụ lùi dọc rãnh hàn, chưa tổng quát hóa thành bộ đệm `#BSTEP` KUKA gắn thẻ dòng lệnh/khối kỹ năng.

---

## 2. `[TARGET]` Kiến Trúc Hội Tụ `burst-ir/1.0` & `HybridBurstOrchestrator`

Mọi chương trình người dùng — dù viết bằng văn bản **KRL (`F034` `.src/.dat` + Nabot `PendelWelding 1.0.3`)** từ `repo-hmi-kuka` hay soạn bằng cây kéo-thả **`SkillFlow` (`skill-flow/1.0` JSON)** từ `repo-hmi-cobot` / `repo-hmi-studio` — đều được biên dịch thành cùng một biểu diễn trung gian **`burst-ir/1.0`** trong bộ nhớ Non-RT của `repo-controller-app` và thực thi bởi **duy nhất một `HybridBurstOrchestrator`**.

```mermaid
flowchart LR
    KRL["KRL .src/.dat\n+ Nabot Arc/Weave"] --> KC["KrlFrontendCompiler"]
    SF["SkillFlow JSON\n(skill-flow/1.0)"] --> SFC["SkillFlowFrontendCompiler"]
    KC --> IR["BurstProgramIr\n(burst-ir/1.0 + SourceSpan)"]
    SFC --> IR
    IR --> ORCH["HybridBurstOrchestrator (Non-RT)\nIF/WHILE | WAIT $IN | INTERRUPT\nWhole-Burst 6-Stage Preflight"]
    ORCH -- "C05 POD Window (<=256 steps)" --> BST["BurstStepTrackerN\n(tau(t) + STOP 2 Brake)"]
    BST -- "1 RtCommandV1 / 1 ms" --> RT["RtCycle -> RtSeamCorrector\n-> SafetyShield (1 kHz)"]
    BST --> BWD["BackwardTraceRingBuffer\n(#BSTEP & UI Highlight)"]
```

### 2.1. Định Nghĩa Cấu Trúc `SourceSpanPod` & Khối Lệnh `burst-ir/1.0`

```cpp
namespace robotcontroller::exec {

enum class SourceDialect : uint8_t { KRL_SRC = 0, SKILL_FLOW_JSON = 1, CYPWELD_IMPORT = 2 };

struct SourceSpanPod { // POD cố định 48 bytes — đi kèm mọi mẫu quỹ đạo & logbook
    uint32_t module_id = 0;       // Chỉ số module trong bảng ký hiệu chương trình
    uint32_t line_no = 0;         // Số dòng .src (1-based) cho KUKA SmartHMI & mũi tên #BSTEP
    uint16_t col_no = 0;
    SourceDialect dialect = SourceDialect::KRL_SRC;
    uint8_t flags = 0;            // Bit 0: is_relative_motion (PTP_REL/LIN_REL), Bit 1: inside_seam
    char node_id[36]{};           // UUID rút gọn / ID khối cho Cobot PolyScope & Studio highlight
};
static_assert(sizeof(SourceSpanPod) == 48, "SourceSpanPod fixed size");

enum class IrBlockKind : uint8_t {
    MOTION_BURST = 0,          // Chuỗi cực đại các lệnh chuyển động liên tiếp (PTP/LIN/CIRC/SPLINE/WEAVE)
    FLOW_BRANCH = 1,           // IF / ELSE / WHILE / SWITCH (kèm trần max_loop_iterations bắt buộc)
    IO_SYNC_BARRIER = 2,       // Exact-stop: WAIT SEC, WAIT FOR $IN[n], SET $OUT[n] (kiểm xung đột SPS.SUB)
    WELD_BARRIER = 3,          // Exact-stop: ArcStart, ArcEnd (riêng ArcSwitch đi xuyên qua MOTION_BURST)
    PERCEPTION_CALL = 4,       // Exact-stop: LOCATE_6D, ANALYZE_GROOVE, INSPECT_BEAD (qua cổng G1..G8)
    INTERRUPT_CONTROL = 5      // INTERRUPT DECL / ON / OFF, BRAKE, BRAKE_F, KRL_ISR_RESUME
};

} // namespace robotcontroller::exec
```

*Ghi chú bảo toàn `ADR-002`/`ADR-006`:* `burst-ir/1.0` là cấu trúc điều phối nội bộ Non-RT trong `repo-controller-app`; không truyền xuống shared memory Hard-RT và **không** được dùng để khai khống tiêu chí nghiệm thu FlatBuffers `F2/F4` còn mở của `M1_ACCEPTANCE`.

---

## 3. `[TARGET]` Gom Cụm `MotionBurst`, Tiền Kiểm Nguyên Khối & `BurstStepTrackerN`

### 3.1. Quy Tắc Gom `MotionBurst` & Tiền Kiểm 6 Bước (`Zero-Motion Rejection`)
1. Trình biên dịch gom liên tiếp mọi lệnh `PTP`, `PTP_REL`, `LIN`, `LIN_REL`, `CIRC`, `PTP_SPLINE`, `SLIN`/`SPL`, `ArcSwitch` và cấu hình lắc mỏ `WeaveStart..WeaveEnd` cho tới khi gặp một rào chắn dừng chính xác (`IO_SYNC_BARRIER`, `ArcStart`, `ArcEnd`, `PERCEPTION_CALL`, `FLOW_BRANCH`).
2. Ngay trước khi phát mẫu đầu tiên của `MotionBurst`, `HybridBurstOrchestrator` bắt buộc hoàn tất **Whole-Burst Preflight 6 bước** trong bộ nhớ Non-RT:
   - **(P1) Giải động học ngược & cấu hình đa trục (`3..11` khớp):** Kiểm liên tục nhánh, `$EX_AX_IGNORE`, hoặc quy hoạch RTCP PA/1G; hạ cấp `C_DIS` về dừng chính xác nếu bật lắc mỏ (`WEAVE_CDIS_SUPPRESSED_EXACT_STOP`) và từ chối lắc mỏ trên `SPLINE`/`RTCP` như đặc tả Nabot W2.
   - **(P2) Quy hoạch vận tốc toàn cục:** Chạy 4-pass `OptimizeVelocityLookAhead` / `CartesianSplineInterpolator` / `JointSplinePlannerN` kết hợp hệ số giảm tải tải trọng từ `ToolPayloadRegistry` (`[0.25, 1.0]`) và khóa trần `MANUAL_T1 <= 250 mm/s` tương đối so với phôi.
   - **(P3) Quét xung đột I/O với `SPS.SUB`:** Đối chiếu mọi lệnh ghi `$OUT` hoặc `TRIGGER` gắn trên đường chạy với mặt nạ sở hữu của `SubmitSupervisorEngine`.
   - **(P4) Kiểm va chạm hình học không tiếp xúc (`Capsule-OBB`):** Quét dọc toàn bộ chuỗi mẫu với `ValidatedSceneView` tươi.
   - **(P5) Kiểm vùng cấm buồng máy (`WorkspaceZoneMonitor`):** Kiểm toàn bộ `TCP`, `FLANGE`, `WRIST_CENTER` và vùng khớp `3..11` trục.
   - **(P6) Tiền xác minh `SafetyShield`:** Đảm bảo `0` mẫu nào vi phạm giới hạn vị trí, vận tốc, gia tốc hoặc biên kỳ dị `sigma_min`.
   - **Bất biến Fail-Closed:** Nếu bất kỳ bước nào trong `(P1)..(P6)` thất bại, cả `MotionBurst` bị từ chối ngay lập tức với **`0` chuyển động khớp**, giữ nguyên trạng thái an toàn và ghi mã lỗi kèm `SourceSpanPod` chính xác tới từng dòng KRL / khối `SkillFlow`.

### 3.2. Chuẩn Hóa Bộ Bám Bước `BurstStepTrackerN` (`3..11` Trục)
Để khắc phục giới hạn đơn đoạn của `RtTrajectoryTrackerN`, `BurstStepTrackerN` hợp nhất `ContinuousMotionExecutor` + `MultiAxisStepExecutor` + `RtTrajectoryTrackerN`:
- Nạp quỹ đạo đã qua preflight theo từng cửa sổ trượt POD cố định `<= 256` mẫu (`C05`), mỗi mẫu lưu `(q[11], qd[11], qdd[11], path_s_mm, SourceSpanPod, trigger_mask)`.
- Nội suy thời gian ảo đơn điệu $\tau(t)$ theo `override_pct` (`[0..100%]`), đảm bảo khi giảm tốc độ hoặc kích hoạt phanh giữ đường **KUKA `STOP 2`** (`StepPathMaintainingBrakeN`), TCP **bám chặt 100% trên đường cong hình học đã tiền kiểm** (`0` vọt lố ra ngoài vùng OBB/Zones).
- Mỗi chu kỳ `1 ms` phát đúng **1 gói `RtCommandV1` (`256B` POD)** xuống `RtCycle` → `RtSeamCorrector` → `SafetyShield` → `repo-hardware`.

---

## 4. `[TARGET]` Máy Trạng Thái Ngắt `INTERRUPT` (`KRL_ISR_RESUME` vs `IPC_RESUME_JOB`) & `#BSTEP`

### 4.1. Ngữ Nghĩa Chuẩn Xác Của `INTERRUPT BRAKE` & `KRL_ISR_RESUME` (Chống Rò Lửa Hồ Quang)
Bám sát chuẩn công nghiệp KUKA `KSS 8.3` và bài học đóng lỗi rò lửa từ Wave W1/W2 của `Robot_controller`, hệ thống **tách bạch tuyệt đối hai khái niệm trùng tên `"Resume"`**:

1. **Khi tín hiệu ngắt đã vũ trang (`INTERRUPT ON`) kích hoạt giữa `MotionBurst`:**
   - Lệnh `BRAKE` (hoặc `BRAKE F`): kích hoạt phanh giữ đường `STOP 2` trên `BurstStepTrackerN`, chốt tọa độ điểm dừng vào biến hệ thống `$POS_RET`, và nếu đang hàn sống (`ArcOn == true`) thì **ngắt hồ quang an toàn ngay lập tức** (`interruptArc` -> duy trì khí bảo vệ `PostFlow` ngầm, khóa cứng đầu ra nguồn hàn `false`).
   - **Trường hợp ISR kết thúc KHÔNG có lệnh `KRL_ISR_RESUME`:** Sau khi chương trình con ngắt chạy xong, robot được phép tiếp tục phần còn lại của `MotionBurst` từ `$POS_RET` (nếu không có mối hàn bị ngắt chờ xác nhận).
   - **Trường hợp ISR thực thi lệnh `KRL_ISR_RESUME`:** Đây là lệnh **HỦY BỎ VÀ THU HỒI NGĂN XẾP (Stack Unwind)** về đúng cấp chương trình đã khai báo `INTERRUPT DECL`! Bộ điều phối lập tức xóa sạch phần còn lại của `MotionBurst` đang treo, thu hồi toàn bộ khung gọi con, đảm bảo nguồn hàn đã khóa chết `0` rò lửa (và không báo lỗi giả `WELD_UNCLOSED_ARC` khi `PostFlow` đang xả nốt), rồi nhảy con trỏ lệnh tới dòng kế tiếp sau chương trình con bị hủy.
2. **Lệnh `IPC_RESUME_JOB` (từ nút Start/Resume trên HMI hoặc PLC):**
   - Chỉ dùng để chạy tiếp chương trình đang ở trạng thái `PAUSED`. Nếu chương trình bị tạm dừng giữa một mối hàn đang cháy, `HybridBurstOrchestrator` bắt buộc kiểm **cổng kép**: người vận hành đã bấm `WELD_ACK_INTERRUPT` **và** chọn `Dry-Run` hoặc kế hoạch khởi động lại chồng mí (`PrepareSeamOverlapRestart`).

### 4.2. Bộ Đệm Vết Lùi `#BSTEP` (`BackwardTraceRingBuffer`) & Đồng Bộ Hiển Thị Đa UI
- Trong khi chạy tiến, `BurstStepTrackerN` ghi các mốc hình học đã đi qua kèm `SourceSpanPod` vào `BackwardTraceRingBuffer` (dung lượng cố định `4.096` mốc nén theo độ dài cung, `0` cấp phát động khi chạy).
- **5 bất biến an toàn của `#BSTEP` (áp dụng đồng nhất cho KUKA và Cobot/Studio):**
  1. Chỉ cho phép trong chế độ **`MANUAL_T1`** (`v_tcp <= 250 mm/s`), `ArcOn == false`, đã xác nhận cảnh báo lùi và duy trì **Deadman lease `<= 250 ms`** (hết hạn lease hoặc nhả phím lập tức phanh dừng).
  2. **Chỉ lùi hình học chuyển động**, tuyệt đối **không bao giờ khôi phục/đảo ngược trạng thái `$OUT`** hay biến số logic KRL/SkillFlow; trộn góc tự động tắt (`CD = OFF` dừng chính xác từng điểm).
  3. Sau khi lùi qua một lệnh chuyển động tương đối (`PTP_REL` / `LIN_REL`, bit `flags & 1` trên `SourceSpanPod`), hệ thống **khóa chuyển sang chạy tiến (`Start +`)** cho tới khi thực hiện chọn dòng `BCO` (Block Coincidence) tường minh theo KSS §8.12.2.4.
  4. Mọi thao tác sửa chương trình, đổi `Tool`/`Base`, đổi gói robot hoặc chuyển chế độ sang `AUT`/`AUT_EXT` lập tức xóa sạch bộ đệm lùi (`5 silent clears`).
  5. Telemetry `ipc/1.1` xuất trực tiếp `active_span` và `bstep_arrow_state` (`4` trạng thái mũi tên đỏ KUKA `Figs. 8-7..8-10`), cho phép `repo-hmi-kuka` vẽ mũi tên dòng `.src` còn `repo-hmi-cobot`/`studio` tô sáng đúng khối `node_id` mà không cần tính đoán ở phía giao diện.

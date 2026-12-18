# Boundary walkthroughs — PTP, jog, weld, fault
Trạng thái: STRUCT-01 — STATIC_DESIGN_REVIEW; không chạy controller
Last updated: 2026-11-22

Nguồn: [metadata theo hash/line](../../debug_output/STRUCT-01/source-evidence.json), [survey assets](../../docs/surveys/controller-assets.md), [C01..C08](../../docs/roadmap/controller-module-map.md). OLD là mẫu source hiện tại; TARGET là hướng phân bổ chưa có code. Không suy một route từ việc một class tồn tại.

## 1. PTP — từ yêu cầu đến feedback
OLD-PTP: RobotController_MotionStep.cpp:732–789 tạo local CoordinatedMotion, planPTP và evaluate rồi sendJointsToDriver. Double-S **đã nối opt-in cho KRL PTP simulation** trong mẫu hiện tại; kiểm tra sim/current driver/override ở751–775. Comment732–733 giữ LIN/G-code/home/BCO ở shared cubic, không chứng minh các route này dùng Double-S. OLD-PROFILE: CoordinatedMotion.cpp:71–92 chọn DOUBLE_S và plan giới hạn; :120 quantize thời gian; :190–194 evaluate. OLD-BUILD đăng ký nguồn; chưa chạy nhánh này trong STRUCT-01.

OLD-SINK: RobotController_Motion.cpp:369–377 gọi setJointPositionsDirect khi có active driver. Đây là dependency cần tách; chưa đọc toàn bộ downstream để kết luận toàn hệ cũ bypass Shield hoặc đạt RT. Sleep/throw/log ở executor không phù hợp transplant nguyên khối vào hard RT mới.

TARGET: HMI/mock → M-APP/ipc (C02 request, chưa có schema tích hợp) → jobs (mode/lifecycle/config revision) → M-PLAN preflight nếu cần → M-TRJ Non-RT profile → future app/core loading C05 → reviewed fixed-storage sampling → M-RT/Shield → C01 single joint setpoint → M-HW simulator → trusted feedback → M-APP events/M-DATA.

MISSING: C05 và request/state handoff chưa triển khai; caller mới phải validate units/frame/limits/config snapshot, không copy độ/radian từ source cũ theo giả định. Planned path không được ghi thẳng driver. NEW-RT/ADR-006 hiện chỉ command preparation/simulation, không phải complete trajectory executor. Future tests: independent endpoint/v/a/j/phase oracles, short/reverse/zero cases, coupled-axis timing, stale/fault/cancel integration. Characterization đầu tiên chưa hứa motion end-to-end.

## 2. Jog — start/update/release/timeout
OLD-JOG: RobotController_IpcJog.cpp:26–105 đăng ký JOG_START/JOG_STOP/JOG_MOVE; enableJog:50, stopJog:71, override:95–97, startContinuousJog:100–101. Debug I/O tồn tại ở handler; không mang xuống RT. Sampling này chưa chứng minh deadman/disconnect/stop propagation toàn đường.

TARGET: HMI request → ipc envelope/version/units validation → jobs mode/jog lifecycle → motion capability → cùng M-RT/Shield/C01 route như PTP. Command UI không có quyền tạo trusted feedback hoặc clear E-stop/fault. HMI hiển thị feedback/correlation chứ không tự coi gửi STOP là robot đã dừng.

MISSING: deadman/timeout authority, disconnect behavior, Cartesian frame/IK và safe stop policy. HOLD hiện có acceleration-limited preparation với fresh feedback; không đồng nghĩa guaranteed physical controlled stop. Future app/tests mock start/update/release/duplicate/disconnect, core tests cho stale/replay/fault; hardware stop commissioning riêng. Frame/TCP change không sửa live RT config giữa cycle.

## 3. Weld — recipe, motion và process outputs
OLD-WELD: WeldingController.hpp:223–230 tách wire-speed update/stateMachine.setParams khỏi adjustTravelSpeed chỉ đổi job field và comment notify-motion. OLD-ARC: WeldingStateMachine.hpp:323–334 có retry/ARC_FAIL, :363–370 arc/gas loss, :467–484 set output fields. Không chứng minh physical arc IO hoặc travel-speed đến motion qua những hàm này.

TARGET: C06 imported/reviewed job → jobs lifecycle → M-WELD recipe/arc state + requested process settings → typed motion/process ports (contract OPEN) → M-TRJ safe motion path và M-HW process adapter. Feedback measured/arc state quay lại WELD; DATA ghi requested vs measured và cause/result. WELD không implement IK/Shield hoặc tự gọi driver. Generic jobs không phụ thuộc welding algorithms để future skills khác tái dùng.

MISSING: preflight/ready/arc-established handshake, speed acceptance/correlation, timeout/arc loss/pause/abort ordering và process feedback authority. Recovery là state transition được kiểm chứng, không tự resume sau fault. Future tests: process/motion mocks, rejected speed update, delayed/missing feedback, arc loss, cancel và safety precedence; operator/hardware approval trước hàn thật. STRUCT không tự chọn schema/model hoặc bảo đảm extinguish arc.

## 4. Fault/E-stop/stale — authority trước UX
CURRENT NEW-RT: RtCycle.cpp:16–37 reject malformed/stale feedback và không dùng duplicate seq để refresh/clear trạng thái; :47–48 dùng trusted feedback cho E-stop/servo fault; :55 gọi Shield; :61–71 kiểm tra command freshness/sequence; :74–83 chuẩn bị publication. NEW-ADR/C01 xác định core→simulator commands và simulator→core feedback, không phải app→core batch transport.

Fresh finite feedback có thể tạo rejected HOLD; khi feedback không đủ tin cậy, không phát fresh command, simulator watchdog giữ. Valid HOLD được prepare thành acceleration-limited SETPOINT theo source; không gán tất cả lỗi thành HOLD tức thời. Phân biệt simulator behavior với physical braking/STO.

TARGET extension: HW trusted feedback → RT validation/Shield/publication decision → APP read-only event/lifecycle → HMI recovery presentation + DATA safety record. Command/AI không clear safety bits; reset/re-enable thực tế phải có policy và feedback/hardware evidence. Logger hoặc camera crash không được chặn vòng RT.

MISSING: app fault acknowledgement/recovery state, backpressure/loss handling ngoài RT, real STO/watchdog/commissioning và Linux timing/coverage. Future tests giữ negative cases hiện có và thêm port/failure mocks trong scope riêng; không skip assertion/nới tolerance. PENDING_LINUX_HW chưa đóng.

## Architecture self-review trước materialization
Đã kiểm tra bốn route đều có owner cho intent, lifecycle, math, safety, actuation, feedback và recording; chỗ nối chưa có được ghi MISSING, không che bằng API giả. Dependency quay về interface contracts/public SDK, không import ngược core→app/AI. C01 current khác C02/C05/C06/C07/C08 target; source build registration khác runtime proof. M-WORLD/HMI/M-EXEC chỉ reserve, không tạo God framework. Kết quả là design/self-review của Codex, không Claude PASS hoặc safety/IP certification.

# Khảo sát tài sản controller cũ
Trạng thái: CURRENT — SURVEY-01 / R1, khảo sát tĩnh, chưa cấp quyền port
Last updated: 2026-11-21

Kết luận: giữ hành vi và bộ test làm tài sản tham chiếu; adapt từng module theo contract mới, không mang nguyên controller hoặc executor cũ vào kernel RT. Có code và test trên đĩa không đồng nghĩa đang được build hoặc đã chạy đúng.

## Phạm vi và cách đọc evidence
- Chỉ đọc source/CMake trong `E:/DEV_CONTEXT_PROJECTs/Robot_controller/src/core` và code test trong `tests`; không đọc company-private, credential, thư mục profile/private/log/vendor/generated hoặc chạy controller/build/model.
- Axx là file controller cũ; Nxx là file workspace mới. Exact relative/absolute path, SHA256, số dòng và khoảng dòng ở [assets-evidence.json](../../debug_output/SURVEY-01/assets-evidence.json). Không chép implementation vào báo cáo công khai.
- SHA256 trước/sau của 25 mẫu khớp trong cửa sổ thu evidence; không phải snapshot nguyên cây từ đầu khảo sát. Inventory dưới đây có chọn mẫu, không phải audit toàn bộ mã.
- Không có execution/coverage/timing/hardware proof mới. Claim 18/18 trong comment test cũ là claim của tác giả, không là kết quả SURVEY-01. Giữ `PENDING_LINUX_HW`.

## Build thật được khai báo
| Quan sát từ source | Evidence | Ý nghĩa |
|---|---|---|
| `robot_core_lib` STATIC từ danh sách thủ công, bỏ `main.cpp`; executable `robot_core` chỉ link lib | A01:266–313 | Đã tách shell nhưng chưa tách module SDK |
| Include `src`, `include`, OpenCASCADE được PUBLIC; Eigen/KDL/spdlog/json PUBLIC | A01:283–305 | Consumer cũ nhìn được implementation và kéo dependency; không dùng làm boundary IP mới |
| GTest, Ruckig, KDL, OpenCASCADE REQUIRED | A01:35–44 | Configure production cũng cần test/CAD deps; cần consumer CI riêng khi đóng SDK |
| Install hiện khai báo executable và config | A01:2658–2665 | Chưa thấy install/export library+public SDK headers trong CMake này |
| CartesianInterpolator và LookAhead được compile ở test riêng | A01:746–803 | Không có trong CORE_SOURCES; chưa chứng minh production gọi những implementation này |

Đếm lexical trên A01 gồm 2.675 dòng, 79 `add_executable`, 61 `gtest_discover_tests`, 4 `add_test`. Đây là số declaration/call, không phải số test runtime. Có 116 `.cpp` dưới `src`; CORE_SOURCES ghi 97 `.cpp` gồm main (96 cho lib). Trong 97 `tests/test_*.cpp` cấp đầu, 76 tên xuất hiện trong active CMake, 21 không xuất hiện. JSON lưu đầy đủ hai danh sách chênh lệch; không suy ra 21 file đều bị lỗi hoặc không thể được build từ entry point khác.

## Giữ / adapt / defer theo tài sản
| Tài sản | Quyết định và boundary đích | Evidence + việc cần chứng minh |
|---|---|---|
| FK / Jacobian | KEEP implementation mới; ADAPT dữ liệu/test cũ làm oracle chéo | N02:36–84, N03:32–81 đã config-driven Standard-DH 6R, TCP, finite checks/unchanged output; không port lại FK inline A cũ |
| Analytical IK / KDL fallback | ADAPT thuật toán trong kernel private, R2; chưa coi RT-ready | A02:38–65 hardcode MA2010 DH/limits và quy ước tool; A03:170–210 mở file debug, tạo KDL arrays; phải nhận validated config, preallocate và tách diagnostic |
| Double-S curve | KEEP candidate ưu tiên sau IK/contract; ADAPT API private kernel, R2 | A04:41–117 kiểm finite, sign, zero-distance, terminal integrated state; A01:718–741 đăng ký test riêng; cần chứng minh v/a/j và endpoint độc lập |
| LIN/CIRC / lookahead / blend | ADAPT sau trajectory primitive; không nhầm test-only với runtime | A05:25–58,142–172; A06:1–80; A01:746–803. Characterize đoạn ngắn, collinear arc, reversal, zero speed, override/stop |
| Teach observer / friction / admittance / recorder | DEFER freedrive hardware; tách math candidate và Non-RT persistence | A07:261–300 dùng direct driver sink, vector mỗi update và currents toàn zero/TODO. A16 có NaN/dt/CRC test nhưng test_teach_modules không được nhắc trong CMake |
| Welding / weaving | KEEP state-transition và pattern test; ADAPT sang controller-app/Non-RT, command đi contract+Shield | A11:306–340 update theo deltaMs; A12 có linear/triangular/sinusoidal/circular/figure8/crescent; A17:164–240 sequence/abort/E-stop; A10:259–272 loop sleep không chứng nhận hard RT |
| Frame/tool persistence | KEEP staged-publish semantics và test; ADAPT storage controller-app | A09:19–48 ghi pending rồi replace; A18:13–62 active snapshot/callback/reload. Cần lỗi IO, crash, concurrent save; không gọi file IO từ RT |
| Golden PTP/LIN + motion callback | KEEP làm characterization; không là chứng minh đúng/safe | A14:34 REGEN=false, :70–105 và :215–250 so chuỗi tolerance1e-4; A15:1–30 callback golden; CMake A01:1798–1869 có registration |
| NumPy FK reference | KEEP như oracle kiểm chéo có kiểm nguồn/frame/unit | A19:1–20,29–75 URDF translation+axis math, m→mm; source hardcode MA2010, chưa chạy/cross-check nguồn ROS trong survey |
| CAD/vision, positioner/multi-axis, QP/offline optimization | DEFER theo roadmap và dependency riêng | File inventory có; QP/offline/teach/vision `.cpp` không nằm CORE_SOURCES. Không đủ evidence để gọi chúng production-ready hoặc chuẩn hóa >6 trục |

Kernel hiện tại có 6 `.cpp`: loader, kinematics types, FK, geometric Jacobian, SafetyShield, RtCycle. Không thấy implementation IK/trajectory/teach/welding/persistence trong `repo-core-kernel/src` hiện tại. N04:15–55 đi qua Shield; N05:1–19,54–75 ABI có 11 slots, q rad/qd rad/s, offset mm/rad. Số slot ABI không là bằng chứng loader/FK đã hỗ trợ robot >6 trục.

## Nợ quan sát được, chưa sửa
| Finding | Trigger / tác động | Follow-up |
|---|---|---|
| ASSET-D01 — build graph lệch inventory | Teach 7 `.cpp`, QP/path optimizers và các test liên quan không được liệt kê trong active CMake; Cartesian/LookAhead chỉ test targets | R2 build-registration characterization trước port; source tồn tại không đủ chứng minh link. Không claim build hiện tại fail khi chưa chạy |
| ASSET-D02 — geometry hardcode + frame coupling | A02:38–65 robot/limit cố định; FK output DH frame, IK phải cùng convention | R2 derive từ validated RobotPackage; independent FK↔IK roundtrip, signs/TCP/base transform; không thay config authority |
| ASSET-D03 — RT-incompatible transplant | A03:173–186 file IO/allocation; A13:139–140,426–461 mutex/sleep executor; A20:36–45,99–105 debug IO/throw ở controller motion | R3 review boundary/call graph và RT allocation/timing proof trước kết nối kernel; không suy ra toàn bộ code này đang ở hard RT |
| ASSET-D04 — teach feedback/authority gap | A07:275–280 current-feedback chưa nối, :261–267 gửi trực tiếp driver | R3 hardware feedback/state/watchdog/Shield requirement; không sử dụng freedrive thật dựa vào test math |
| ASSET-D05 — travel-speed integration gap | A10:228–230 chỉ cập nhật job rồi comment notify motion | R2/R3 state+motion integration test, arc loss/stop ordering; không claim welding speed sync đã hoàn tất |
| ASSET-D06 — persistence portability/durability | A08:82 ghi native FileHeader, :97–119 readback CRC+rename; A09:30–34 Windows write-through khác POSIX rename | R2 bounds/endian/version/corruption/overwrite/crash tests; atomic rename không tự chứng minh durability hoặc concurrent writer safety |
| ASSET-D07 — public boundary cũ rộng | A01:283–305 source include/dependencies PUBLIC | SDK follow-up tách public facade, export/install deps và consumer build từ package không truy cập src; không ship source algorithms |

M2-DEBT-01 (workspace/home/reach), M2-DEBT-02 (inactive slots/>6 axes), M2-DEBT-03 (loader→SafetyConfig header coupling) giữ OPEN như DEBT.md; survey này không giải quyết hoặc đổi ưu tiên mặc định của chúng.

## Thứ tự characterization trước khi chọn port
1. Đóng input contract và oracle độc lập FK/IK: mm/rad, DH signs, TCP/ZYX, joint limits, singular/unreachable, NaN/Inf, unchanged output; tách MA2010 fixture khỏi production geometry.
2. Freeze golden sequence/callback hiện có ở chế độ LOCK, kiểm fixtures/working-directory thật; không regenerate để làm xanh. Bổ sung analytic endpoint/dynamics oracle vì golden chỉ giữ hành vi.
3. Với candidate trajectory: lập finite scope source+registered tests, kiểm v/a/j qua phase boundaries, short moves, zero-distance, reversal, override=0 và hold/stop. R2 plan/code review trước implementation.
4. Với welding/teach: simulation/fault injection cho current loss, stale input, E-stop/arc loss, driver disconnect, pause/abort; mọi command qua Shield, R3 human trước hardware.
5. Với persistence/SDK: roundtrip và failure injection, package consumer compile/link độc lập, dependency/license/provenance review; chưa có bằng chứng license cũ trong phạm vi được đọc.

R1 self-review: source citations đối chiếu; 25 hashes matched lúc chốt evidence; không sửa controller/product, không test/coverage claim, không commit. Các follow-up trên là đề xuất cần grant riêng.

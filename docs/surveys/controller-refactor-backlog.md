# Controller refactor backlog — từ tài sản cũ đến module có thể giao việc
Trạng thái: PROPOSED_EXECUTION_BACKLOG — SURVEY-01 R1; không phải grant triển khai các unit bên dưới.
Last updated: 2026-11-21

## Kết quả cần đạt và cấu trúc roadmap
Mục tiêu hiện tại: giữ hành vi có giá trị của controller cũ, loại coupling làm khó kiểm chứng/thuê người, rồi mở rộng chức năng trên boundary đã ổn định. Tránh chuyển nguyên controller cũ sang repo mới hoặc viết lại tất cả cùng lúc.
Ba tầng tài liệu: ROADMAP.md = mốc sản phẩm/kinh doanh; backlog này = thứ tự kỹ thuật có dependency; grant từng đợt = mục tiêu hữu hạn/paths/API/Done Criteria và quyền thực thi. Không biến mỗi microstep thành một lần xin duyệt.
ROADMAP.md còn Proposed (M1 foundation/Data Plane, M2 RT/EtherCAT, M3 workcell); index hiện chưa phản ánh M2-03. Không dùng ngày dự kiến trong roadmap làm bằng chứng hoàn tất. CURRENT_STATE ghi M2-03 đã commit Windows; Linux RT/GCC và hardware vẫn chưa được nghiệm thu.
Nguồn: [asset map](controller-assets.md), [module/SDK map](controller-module-sdk.md), CURRENT_STATE.md, DEBT.md và metadata debug_output/SURVEY-01/*.json. Source “old/” trong báo cáo là E:/DEV_CONTEXT_PROJECTs/Robot_controller; “new/” là workspace hiện tại.

## Hiện trạng làm cơ sở xếp việc
- New core có6 translation units: KinematicsTypes, RobotPackageLoader, FK, GeometricJacobian, SafetyShield, RtCycle. Chưa có IK/trajectory production trong src mới; src controller-app/perception chỉ là skeleton tại lần kiểm tra này.
- Old RobotController.hpp:8–43 kéo nhiều domain; :500–586 sở hữu state/IPC/program/jog/drivers/teach/axes. Tách file handlers trước đó chưa đồng nghĩa dependency đã tách module.
- New RobotPackageLoader.hpp:4 include SafetyShield để dùng SafetyConfig; debt M2-DEBT-03 có tác động trực tiếp tới boundary phát triển.
- New core CMakeLists.txt:71 tạo STATIC lib, :107–124 có install/export. Contracts CMakeLists.txt:22–24 có install/export. Chưa có package Config/Version setup trong hai CMake được đọc; cần consumer-only acceptance để chứng minh binary delivery.
- Old AnalyticalKinematics.cpp:38–54 hardcode DH/limits; KDLKinematics.cpp:173–186 có debug I/O và KDL arrays trong solve. Không đưa nguyên các đường đó vào RT.
- Old TeachController.cpp:261–280 gọi driver và để motor currents zero/TODO. Đây là thiếu evidence ở integration boundary; không kết luận toàn hệ thống bypass an toàn chỉ từ một hàm.

## Ba luồng công việc
1. Bảo toàn hành vi: trace/golden/characterization cho units/frames/sign/TCP, profile và protocol; đối chiếu expected độc lập, không coi output cũ là ground truth duy nhất.
2. Module/IP: config/API tách implementation; contracts pinned; package binary và mock/simulator; consumer build không checkout source core. Có thể giao UI/controller cho người mới sau acceptance này.
3. Chức năng: generic IK/trajectory trước jog/orchestration/welding; Linux RT/EtherCAT/hardware theo gate riêng. CAD/perception/teach nâng cao chỉ mở khi có use-case và boundary phù hợp.

## Backlog theo thứ tự và bằng chứng hoàn thành
Mỗi unit tương lai chỉ sửa một repo; feature/refactor riêng. Paths dưới đây là đề xuất để lập grant, không tự cấp quyền sửa governance/CMake/source. Trần800 dòng/unit, header<100 mục tiêu; nếu khối lượng lớn phải chia trước triển khai.

| ID / ưu tiên | Kết quả / repo / risk | Phụ thuộc | Scope dự kiến | Done Criteria có ý nghĩa | Roadmap |
|---|---|---|---|---|---|
| RF-01 / P1 | Tách SafetyConfig khỏi class header, giữ API/layout/hành vi — core, refactor R3 | Không | include/robotcore/safety/SafetyConfig.hpp mới; SafetyShield.hpp; config/RobotPackageLoader.hpp; tests/test_safety_config_api.cpp | Consumer chỉ include config được; consumer include cũ vẫn build; layout/size/alignment/field offsets giữ nguyên cùng toolchain; toàn bộ Shield/loader/RT regression giữ nguyên và PASS; gate/audit strict | M1 boundary nền tảng, đóng M2-DEBT-03 sau evidence |
| RF-02 / P1 | Contracts package relocatable — contracts, build/package R2 | Không; có thể sau RF-01 cùng đợt | CMakeLists.txt, cmake/robotcontracts-config.cmake.in, tests/consumer/CMakeLists.txt và consumer C/C++ | Install vào prefix tạm; find_package đúng version từ prefix đã chuyển chỗ; không source/include root cũ; ABI1 layout tests C11/C++17 PASS; version không hỗ trợ bị từ chối | M1 contract/CI, chuẩn bị thuê người |
| RF-03 / P1 | Core SDK entry point — core, build/package R3 sensitivity | RF-01 + RF-02 | CMakeLists.txt (cần ngoại lệ tường minh trong grant), cmake/robotcore_kernel-config.cmake.in, README SDK | Khai báo dependency/package/target names nhất quán, không src include PUBLIC; install/export dùng compiler/runtime matrix đã chốt; STATIC hiện tại không tự đổi SHARED hoặc ABI; reviewer kiểm tra artifact/debug-symbol policy | M1 binary/API boundary |
| RF-04 / P1 | Consumer-only SDK acceptance — core, test R2 | RF-03 | tests/sdk_consumer/ narrow path và cách đăng ký test được duyệt | Build/link/call FK bằng chỉ SDK+contracts+declared deps, core source không tồn tại trong sandbox; negative wrong-version/missing-dependency; header/source/PDB artifact allowlist; không link hardware source ở consumer; publish evidence | M1 CI, bằng chứng sẵn sàng onboarding |
| RF-05 / P1 | Characterization kinematics cũ/mới — core, test R2 | RF-01; có thể song song chuỗi packaging | tests/fixtures/kinematics/ và một tests/test_kinematics_characterization.cpp | Fixture nguồn/generation provenance; độc lập kiểm chứng units mm/rad, Standard-DH/sign/TCP/frame/orientation; giữ old/current discrepancy như finding, không sửa expected/tolerance cho khớp; không đưa algorithm old vào public headers | M1 salvage, M2 motion foundation |
| RF-06 / P2 | Close home/workspace debt đã xác định — core, behavior feature R3 | RF-05 + policy đã chốt | src/config/RobotPackageLoader.cpp; tests/test_robot_package_loader.cpp; fixture hẹp | Dùng FK validated config; home hợp lệ/ngoài workspace, boundary/tolerance cụ thể, invalid/overflow fail-closed và output không đổi; không bắt workspace chứa origin; không tuyên bố AABB suy ra toàn reachable set | M2-DEBT-01, config safety |
| RF-07 / P2 | Generic IK kernel/adaptation — core, feature R2/R3 theo đường gọi | RF-05; prerequisite tiêu chí solver/geometry riêng | src/kinematics/ và public declaration tối thiểu; regression hẹp | Config-driven, unsupported geometry rõ; unreachable/singular/multiple branches/NaN; FK round-trip độc lập và continuity policy; fixed-capacity nếu đi RT; không copy MA2010 constants hoặc dynamic/debug KDL solve vào RT | M1 generic solver, M2 motion |
| RF-08 / P2 | Double-S characterization rồi port kernel — core, tách test và feature units R2/R3 | RF-05; thời điểm sau IK hoặc song song theo nhu cầu joint-space | tests/fixtures/profile/, tests/test_double_scurve.cpp, src/trajectory/ scope hẹp | Zero/short/reverse/asymmetric/invalid limits, endpoints/continuity/velocity-acceleration-jerk bounds; independent oracle; Non-RT planning và RT sampling tách; no heap/I/O sampling | M2 interpolation |
| RF-09 / P2 | IPC/HMI adapter ngoài RT — controller-app, R2/R3 theo motion quyền hạn | RF-04; IK/profile đủ cho vertical slice đã chọn | non-RT IPC service + contract fixtures; không include core src | Correlation/version/error semantics, disconnect/timeout, command permission qua Shield; UI mock chạy không core source; no UI/control authority trong core | M2 jog, M3 operator workflow |
| RF-10 / P2 | Linux RT/coverage lane — từng repo/unit riêng, R3 | Host/toolchain thật; không bị thay bằng Windows result | Build/CI/bench scopes phải được duyệt riêng | PREEMPT_RT idle/loaded benchmarks thật và GCC/gcovr coverage theo acceptance; lưu raw evidence; nếu không có host giữ PENDING_LINUX_HW và tiếp tục việc độc lập đủ quyền | M1 acceptance debt, M2 target execution |
| RF-11 / P3 | Teach/welding integration readiness — controller-app, feature R3; không port freedrive ngay | RF-09 + firmware feedback/motion acceptance | adapter/mock/state-machine tests, đề xuất contract nếu cần riêng | Teach measured-current/feedback đầy đủ và toàn lệnh đi Shield; welding travel-speed có adapter/test propagation; không nghiệm thu freedrive/hardware từ simulator | M3 workcell |
| RF-12 / P3 | Extra-axis model — tách contracts/hardware/core units, R3 | Solver/model needs thật + ABI rollout plan | inactive slots/joint counts/config schema/tests riêng | Chốt trục/units/frames, zero inactive slots; producer-consumer compatibility; tests >6 trục có nghĩa; chưa có nhu cầu thì giữ M2-DEBT-02 OPEN | M6 scale/multi-robot, chưa cần làm trước |

## Đợt triển khai tôi khuyến nghị tiếp theo
Một outcome grant tập trung **“core có thể bàn giao dưới dạng SDK, không cần lộ source khi onboarding”**, bao gồm RF-01→RF-02→RF-03→RF-04. Codex tự chia bước/test/fix/review/commit trong grant, không chờ người dùng sau từng bước.
Grant phải liệt kê bốn unit, ba HEAD/branches ban đầu và base kế thừa commit thực, các narrow paths/CMake exceptions, API unchanged, no hardware/push/merge và quyền local commit rõ. SURVEY-01 hiện không có quyền đó; không tự đăng ký grant triển khai từ báo cáo này.
RF-01 và RF-02 khác repo; sau mỗi commit cập nhật parent/tree/three HEADs rồi unit tiếp theo. Nếu hết4h hoặc quota, checkpoint phần có evidence; không hứa hoàn thành cả bốn trong một lượt. Không bỏ test/audit để kịp thời gian.
Một đợt alternative hợp lý là RF-05 characterization trước nếu ưu tiên chứng minh chất lượng thuật toán hơn onboarding. Khuyến nghị packaging trước vì đây là yêu cầu thuê người/IP mà kiểm chứng được sớm, không cần mở thêm motion behavior.

## Các quyết định vẫn cần khi mở grant triển khai
- Toolchain/runtime/dependency versions hỗ trợ SDK là gì; chưa cam kết native C++ binary tương thích mọi compiler. RT C ABI1 và C++ config API là hai boundary khác nhau.
- Package STATIC hiện tại được giữ ở bước đầu hay có nhu cầu shared/process boundary riêng: quyết định latter cần ADR/ABI work riêng, không đổi ngầm để gọi là “bảo mật”.
- Nơi phân quyền repo/artifact/CI thực tế và ai được đọc core; tách folder không phải access control. Không phát PDB/source map/private headers/source history cùng SDK ngoài policy.
- Hardware safety nghiệm thu và Linux RT evidence là workstream riêng; mọi đề xuất của khảo sát này chưa chứng nhận khả năng chạy máy.

## Giới hạn evidence và vận hành
Đây là R1 static survey, không build/run controller cũ hoặc mới, không benchmark, không test/coverage/security certification. Các test được nêu là tiêu chí tương lai hoặc source registration đã đọc, không phải kết quả chạy trong SURVEY-01.
Kiểm chứng đợt này: path/line references tồn tại, metadata hashes của file source đã lấy mẫu còn khớp, registry/grant đúng bytes/deadline, baseline9 hợp lệ, các repo sản phẩm sạch/HEAD không đổi, old audit artifacts giữ nguyên. Zero reviewer launches; không gọi là Claude PASS.
Điểm hoàn thành: LOCAL_BATCH_COMPLETE_PENDING_ACCEPTANCE cho ba tài liệu khảo sát; M2-DEBT01..03 và PENDING_LINUX_HW còn OPEN. Không sửa accepted ADR, source, gate hoặc bộ điều phối để hợp thức hóa backlog.

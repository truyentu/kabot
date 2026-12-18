# CHAR-01 — Motion source map và provenance
Trạng thái: STATIC_SURVEY_COMPLETE — source observations; runtime NOT_EXECUTED
Last updated: 2026-11-22

Kết luận: scalar Double-S là candidate nhỏ để kiểm chứng trước; không transplant nguyên `CoordinatedMotion` hoặc callback controller. Header coordinator kéo cả LIN/RTCP/positioner/gravity và cấu hình8 trục; nhánh PTP opt-in có guard simulator, chưa là RT/hardware capability mới. Không thay structure hoặc source trong khảo sát này.

## Phạm vi và cách đọc
[Fence](../plans/2026-11-22-CHAR-01-motion-survey.md), [checkpoint](../plans/CHAR-01-checkpoint.md), [baseline](../../debug_output/CHAR-01/baseline.json), [evidence](../../debug_output/CHAR-01/source-evidence.json). S* là10 ordinary source files dưới `E:/DEV_CONTEXT_PROJECTs/Robot_controller/`; N* là source mới. Exact SHA256 before/after, selected line ranges và O01..O19 observations nằm trong evidence. Đây là hash window của mẫu, không phải Git snapshot toàn controller.

OBSERVED_IN_SOURCE chỉ có nghĩa đã đọc code/declaration. LEXICALLY_REGISTERED chỉ có nghĩa CMake có tên target/source; không configure/build/run. EXPECTED_PROPOSAL là đặc tả cho bước kiểm chứng tương lai. Mọi test/runtime hiện NOT_EXECUTED; source không được chép nguyên vào deliverables.

## Inventory cũ
| ID | Path tương đối | Vai trò/điểm cần giữ riêng |
|---|---|---|
| S01 | src/core/src/trajectory/DoubleSCurveProfile.hpp | Scalar state/plan/evaluate; arrays7 phases,8 boundary states |
| S02 | src/core/src/trajectory/DoubleSCurveProfile.cpp | Validation, sign, phase-duration solve, integration, endpoint clamp |
| S03 | src/core/src/motion/CoordinatedMotion.hpp | PTP+LIN+AutoLIN+RTCP trong cùng public shape; fixed6+2 axes |
| S04 | src/core/src/motion/CoordinatedMotion.cpp | PTP admission/coordinated duration/evaluation; sampled1–231 |
| S05 | src/core/src/controller/RobotController_MotionStep.cpp | KRL joint branch, local config/guards/wait/publication |
| S06 | src/core/src/controller/RobotController_Motion.cpp | sendJointsToDriver direct setter boundary |
| S07 | src/core/CMakeLists.txt | Source/test registration và dependency propagation |
| S08 | src/core/tests/test_double_scurve.cpp | Scalar examples, sampled constraints, integrated endpoint regressions |
| S09 | src/core/tests/test_coordinated_motion.cpp | PTP/coordinator/observation/options tests; selected bodies |
| S10 | src/core/tests/test_coordinated_sync.cpp | Positioner/frame identity tests; không test PTP planner |

## Static call/data path đã đọc
```mermaid
flowchart LR
    KRL[KRL joint callback / S05] --> G[Simulator + profile admission guards]
    G --> CFG[Local degrees / limits / static override]
    CFG --> P[CoordinatedMotion planPTP / S04]
    P --> OBS[Observation guard / implementation UNRESOLVED]
    P --> SC[Per-axis scalar Double-S / S02]
    SC --> PLAN[Plan owns native profiles + aligned duration]
    PLAN --> EV[Evaluate normalized time / S04]
    EV --> SINK[sendJointsToDriver / S06]
    SINK --> DRIVER[Direct setter / downstream UNRESOLVED]
```
Đây là mối nối tĩnh trong nhánh đã đọc, không phải trace execution hay sơ đồ safety đầy đủ. Thời gian chờ và checks STOP/override/driver nằm ở S05, ngoài scalar/coordinator sampling.

## Observations có evidence
| Observation | Source/range | Ý nghĩa cho reuse |
|---|---|---|
| O01 Scalar reject input không finite/limits không dương; boundary speed là magnitude; zero-distance cần rest; integrated terminal check trước valid | S01:49–65; S02:41–118 | Giữ domain rõ; vẫn cần independent characterization |
| O02 evaluate có start/end clamp, invalid fallback và không explicit finite-time guard | S02:269–304 | Tách valid status khỏi output; kiểm NaN/Inf/replan, không coi fallback là safe command |
| O03 Fixed arrays và loop100 lần nhìn thấy; methods chưa khai báo noexcept | S01:63–130; S02:124–207 | Candidate bounded math, chưa RT/no-allocation/timing proof |
| O04 Header imports Eigen/Geometry, GravityOptimizer, PositionerInverseKinematics, vector; fixed8 axes và defaults | S03:1–125 | Dependency của toàn header không phải nhu cầu của scalar; không copy API coordinator vào kernel |
| O05 planPTP tạo PTPPlanObservationGuard ngay đầu | S04:1–4; S04:41–53; S09:10–45 | Guard implementation chưa đọc; không khẳng định coordinator pure/no-tools/no-I/O |
| O06 Double-S PTP dùng rest-to-rest; duration mỗi trục chia static override, lấy max và ceil theo sample period; evaluate giãn native time | S04:62–145; S04:182–204 | Candidate synchronization rule, phân biệt planned time với wall clock |
| O07 Step chỉ trả positions/time/parameter; invalid plan trả zeros, generateAllSteps dùng vector | S03:38–51; S04:149–222 | Không dùng invalid zeros như setpoint; materialization là Non-RT; cần v/a/j semantics khi tích hợp |
| O08 Degrees và8 slots từ caller; Double-S chỉ built-in simulator, hạn chế PTP_REL; reject APO C_PTP; compose local limits/override | S05:323–344; S05:629–730 | Không mang constants/config/driver ownership vào scalar; chưa audit providers |
| O09 Fixed-period wait từng sample, kiểm STOP/override/driver, rồi direct publication | S05:732–790 | Không có bằng chứng controlled stop/deceleration từ return/throw; không port scheduler/sleep vào RT |
| O10 Sink gọi activeDriver.setJointPositionsDirect | S06:369–377 | Dependency driver phải thay bằng route mới; chưa đọc downstream để kết luận toàn hệ cũ bypass Shield |
| O11 Scalar/coordinator có source/test registration; old robot_core_lib PUBLIC src/includes/deps | S07:133–142; S07:268–305; S07:718–741; S07:2365–2388 | Tránh copy build/export structure cũ; target scalar nhỏ nhưng configure root vẫn kéo deps rộng |
| O14 Config mới có velocity/acceleration nhưng chưa có jerk field trong các structs đọc | N03:19–35; N04:28–44; N05:166–212 | Validated jerk-limit authority là gap trước production integration |
| O15 RtCycle override nội suy target quanh feedback và scale qd, không giãn timeline | N01:39–55 | Không nối static trajectory override vào field này theo giả định tương đương |
| O16/O17 Route mới có Shield/trusted feedback/freshness; core src PRIVATE, ABI rad/ns | N01:15–83; N02:9–20; N06:78–118; N07:1–5 | Giữ existing authority; trajectory sampler/loading chưa tích hợp |
| O19 Scalar test minh họa mm, coordinator deg/ms, ABI rad/rad_s/ns | S08:35–43; S03:103–124; N07:1–5 | Không bê tolerance/limits qua boundary nếu chưa normalize units |

N01=RtCycle.cpp; N02=RtCycle.hpp; N03=RobotPackageLoader.hpp; N04=SafetyShield.hpp; N05=KinematicsTypes.hpp; N06=core CMake; N07=abi_rt_v1.h; N08/N09=simulator header/source. Exact paths/hashes ở evidence; không suy11 ABI slots thành supported11-axis geometry.

## Test registration và giá trị oracle
| File | Lexical declarations | Registration trong S07 | Điều đã thấy / giới hạn |
|---|---|---|---|
| S08 | 31 TEST_F | target test_double_scurve,718–741 | Có independent integration từ phase times và analytic four-ramp seed tại S08:459–617. Không chỉ endpoint clamp; chưa chạy hoặc chứng minh solver optimality |
| S09 | 34 TEST/TEST_F | target test_coordinated_motion,2365–2388 | S09:519–648 kiểm integration/dilation/frozen plan. Dùng phase times của production, không phải independent duration solver; không giả toàn file là PTP-only |
| S10 | 6 TEST_F | Không có tên test_coordinated_sync trong CMake này | S10:38–81 tự sinh world point bằng FK rồi inverse cùng transform; S10:188–227 dùng cùng normalized interpolation. Không include/call CoordinatedMotion; không chứng minh PTP timing/synchronization |

31/34/6 là đếm declaration, không counts đã chạy/PASS/skip. Không suy ra S10 không thể build từ entry point khác. Sampled grid checks v/a/j không tự bảo đảm toàn miền; old long-double integration không mặc nhiên có precision cao hơn double trên mọi toolchain.

## Dependency/provenance chưa resolve
- Scalar S01/S02 chỉ direct standard headers trong mẫu; library/link/runtime dependencies thực tế vẫn chưa build để chứng minh.
- Coordinator observation hook `motion/PTPPlanObservation.hpp`, `config/SimPTPOptions.hpp`, GravityOptimizer/PositionerInverseKinematics/PositionerKinematics và test infra header chỉ được nhận diện từ include/use; implementation ngoài allowlist không mở.
- RobotController/JogController/active package/driver/resolve8AxisTarget providers chưa audit; nguồn degrees/limits ở caller là observation, không chứng minh toàn bộ upstream conversion/validation.
- Source S01:5–21 tự viện dẫn Biagiotti–Melchiorri Algorithm3.1 và Ni et al.; chưa đọc primary reference trong scope không-network này. NEEDS_REFERENCE trước khi claim conformance hoặc time optimality; analytic/integration invariants ở behavior doc là proposed independent checks.
- Không có license notice khớp trong10 files; ba allowed root paths LICENSE/LICENSE.md/COPYING không tồn tại. Trạng thái UNVERIFIED, không kết luận toàn project không có license hoặc được phép phân phối. Chưa audit provenance chain/third-party rights.

## Kết quả sử dụng
Đọc tiếp [behavior/oracle](CHAR-01-profile-behavior.md) và [module-fit/disposition](CHAR-01-module-fit.md). Old hash window giữ nguyên19 mẫu cũ/mới; không có code/build/runtime/model call/commit mới. Module independence, SDK/IP/ACL, Linux RT/GCC/HW và full motion acceptance đều chưa được chứng minh. Giữ original CORE pending và PENDING_LINUX_HW.

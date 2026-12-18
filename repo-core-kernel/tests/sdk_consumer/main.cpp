#ifdef SDK_CONSUMER_RT_CYCLE_ONLY
#include <robotcore/rt/RtCycle.hpp>
#else
#include <robotcore/config/RobotPackageLoader.hpp>

#ifndef SDK_CONSUMER_SAFETY_CONFIG_ONLY
#include <robotcore/kinematics/AnalyticalPieperIK.hpp>
#include <robotcore/kinematics/ForwardKinematics.hpp>
#include <robotcore/kinematics/GeometricJacobian.hpp>
#include <robotcore/kinematics/NdofCbfQp11.hpp>
#include <robotcore/kinematics/NdofKinematics.hpp>
#include <robotcore/kinematics/NumericalIk6.hpp>
#include <robotcore/kinematics/PositionerKinematics.hpp>
#include <robotcore/kinematics/RedundantWorkcellQp8.hpp>
#include <robotcore/kinematics/TwistDecomposition.hpp>
#include <robotcore/kinematics/UrdfForwardKinematics.hpp>
#include <robotcore/kinematics/WeldTorchOrientation.hpp>
#include <robotcore/kinematics/WristSingularityHandler.hpp>
#include <robotcore/rt/FdccAdmittance.hpp>
#include <robotcore/rt/RtCycle.hpp>
#include <robotcore/rt/RtPlatformQualification.hpp>
#include <robotcore/rt/RtSeamCorrection.hpp>
#include <robotcore/rt/RtTrajectoryTracker.hpp>
#include <robotcore/rt/RtTrajectoryTrackerN.hpp>
#include <robotcore/safety/PayloadAndCycleTiming.hpp>
#include <robotcore/safety/SafetyDynamicLimits.hpp>
#include <robotcore/safety/SafetyShield.hpp>
#include <robotcore/safety/SafetyShieldV2Types.hpp>
#include <robotcore/safety/WorkspaceZoneMonitor.hpp>
#include <robotcore/trajectory/CartesianInterpolator.hpp>
#include <robotcore/trajectory/CartesianSplineInterpolator.hpp>
#include <robotcore/trajectory/DoubleSScalar.hpp>
#include <robotcore/trajectory/JointMotionLimits6.hpp>
#include <robotcore/trajectory/JointPtp6.hpp>
#include <robotcore/trajectory/JointPtpN.hpp>
#include <robotcore/trajectory/JointSplinePlannerN.hpp>
#include <robotcore/trajectory/VelocityLookAhead.hpp>
#include <robotcore/trajectory/VlaRuckigAdapter.hpp>
#endif
#endif

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <string>
#include <type_traits>

namespace {

int g_failures = 0;

void Check(bool cond, const char* expr, int line) {
    if (!cond) {
        std::fprintf(stderr, "FAIL [line %d]: %s\n", line, expr);
        ++g_failures;
    }
}

#define EXPECT_TRUE(x) Check((x), #x, __LINE__)
#define EXPECT_FALSE(x) Check(!(x), "!(" #x ")", __LINE__)
#define EXPECT_EQ(a, b) Check(((a) == (b)), #a " == " #b, __LINE__)

}  // namespace

#ifdef SDK_CONSUMER_RT_CYCLE_ONLY

struct VlaActionWaypointV1;
struct VlaChunkHeaderV1;
struct VlaChunkPacketV1;
struct FtWrenchFeedbackV1;
namespace robotcore::rt { class FdccAdmittance; struct FdccConfigPod; struct FdccCartesianOutputPod; struct FdccJointOutputPod; }
namespace robotcore::kinematics { struct CbfCollisionSpherePairPod; struct NdofCbfConfigPod; struct NdofCbfInputPod; struct NdofCbfSolutionPod; }
namespace robotcore::safety { struct SafetyDynamicLimitsPod; struct WorkspaceZoneSetPod; }
namespace robotcore::trajectory { class VlaRuckigAdapter; }
namespace ruckig { template <std::size_t> class Ruckig; }

namespace {
template <typename T, typename = void> struct IsCompleteRt : std::false_type {};
template <typename T> struct IsCompleteRt<T, std::void_t<decltype(sizeof(T))>> : std::true_type {};

static_assert(!IsCompleteRt<VlaActionWaypointV1>::value, "RtCycle.hpp must not include abi_vla_v1.h");
static_assert(!IsCompleteRt<VlaChunkHeaderV1>::value, "RtCycle.hpp must not include abi_vla_v1.h");
static_assert(!IsCompleteRt<VlaChunkPacketV1>::value, "RtCycle.hpp must not include abi_vla_v1.h");
static_assert(!IsCompleteRt<FtWrenchFeedbackV1>::value, "RtCycle.hpp must not include abi_vla_v1.h");
static_assert(!IsCompleteRt<robotcore::rt::FdccAdmittance>::value, "RtCycle.hpp must not include FdccAdmittance.hpp");
static_assert(!IsCompleteRt<robotcore::rt::FdccConfigPod>::value, "RtCycle.hpp must not include FdccAdmittance.hpp");
static_assert(!IsCompleteRt<robotcore::rt::FdccCartesianOutputPod>::value, "RtCycle.hpp must not include FdccAdmittance.hpp");
static_assert(!IsCompleteRt<robotcore::rt::FdccJointOutputPod>::value, "RtCycle.hpp must not include FdccAdmittance.hpp");
static_assert(!IsCompleteRt<robotcore::kinematics::CbfCollisionSpherePairPod>::value, "RtCycle.hpp must not include NdofCbfQp11.hpp");
static_assert(!IsCompleteRt<robotcore::kinematics::NdofCbfConfigPod>::value, "RtCycle.hpp must not include NdofCbfQp11.hpp");
static_assert(!IsCompleteRt<robotcore::kinematics::NdofCbfInputPod>::value, "RtCycle.hpp must not include NdofCbfQp11.hpp");
static_assert(!IsCompleteRt<robotcore::kinematics::NdofCbfSolutionPod>::value, "RtCycle.hpp must not include NdofCbfQp11.hpp");
static_assert(!IsCompleteRt<robotcore::safety::SafetyDynamicLimitsPod>::value, "RtCycle.hpp must not include SafetyDynamicLimits.hpp");
static_assert(!IsCompleteRt<robotcore::safety::WorkspaceZoneSetPod>::value, "RtCycle.hpp must not include WorkspaceZoneMonitor.hpp");
static_assert(IsCompleteRt<robotcore::safety::SafetyV2PolicyPod>::value);
static_assert(IsCompleteRt<robotcore::safety::SafetyV2DiagnosticsPod>::value);
static_assert(!IsCompleteRt<robotcore::trajectory::VlaRuckigAdapter>::value, "RtCycle.hpp must not include VlaRuckigAdapter.hpp");
static_assert(!IsCompleteRt<ruckig::Ruckig<11>>::value, "RtCycle.hpp must not include Ruckig");
static_assert(sizeof(robotcore::rt::RtRollbackEventPod) == 376u);
static_assert(IsCompleteRt<robotcore::rt::RtCycle>::value);

struct HookCapture {
    int count = 0;
    robotcore::rt::RtRollbackEventPod last{};
};
void CaptureHook(void* ctx, const robotcore::rt::RtRollbackEventPod& ev) noexcept {
    auto* c = static_cast<HookCapture*>(ctx);
    ++c->count;
    c->last = ev;
}
}  // namespace

int main() {
    robotcore::safety::SafetyConfig sc{};
    sc.num_joints = 6; sc.cycle_ns = 1000000ULL; sc.stale_feedback_ns = 5000000ULL; sc.stale_command_ns = 2000000ULL;
    sc.strictness = robotcore::safety::Strictness::MIXED;
    for (int i = 0; i < 6; ++i) { sc.q_min[i] = -3.0; sc.q_max[i] = 3.0; sc.qd_max[i] = 2.0; sc.qdd_max[i] = 10.0; }
    robotcore::rt::RtCycle cycle(sc);
    HookCapture cap{};
    EXPECT_TRUE(cycle.RegisterRollbackHook(&CaptureHook, &cap));
    EXPECT_EQ(cycle.RollbackHookCount(), std::size_t{1});

    RtFeedbackV1 fb{}; fb.header = {RT_MAGIC_V1, RT_ABI_VERSION_V1, sizeof(fb), 0u};
    fb.seq = 1u; fb.ts_ns = 10000000ULL; fb.status_flags = RT_STATUS_RUNNING; fb.safety.verdict = RT_VERDICT_ACCEPT;
    RtCommandV1 cmd{}; cmd.header = {RT_MAGIC_V1, RT_ABI_VERSION_V1, sizeof(cmd), 0u};
    cmd.seq = 1u; cmd.ts_ns = 10000000ULL; cmd.opcode = RT_OP_SETPOINT; cmd.override_pct = 1.0f; cmd.q[0] = 0.5;
    const auto prep = cycle.Prepare(cmd, fb, 10000000ULL);
    EXPECT_TRUE(prep.publish);
    EXPECT_EQ(prep.safety.verdict, RT_VERDICT_CLAMP);
    EXPECT_EQ(cap.count, 1);
    EXPECT_EQ(cap.last.verdict, RT_VERDICT_CLAMP);
    EXPECT_EQ(cap.last.publish, 1u);
    EXPECT_EQ(cap.last.fb_valid, 1u);
    EXPECT_EQ(cap.last.hard_halt, 0u);
    EXPECT_TRUE(cycle.UnregisterRollbackHook(&CaptureHook, &cap));
    EXPECT_EQ(cycle.RollbackHookCount(), std::size_t{0});

    if (g_failures == 0) std::printf("SDK_CONSUMER_RT_CYCLE_ONLY_PASS\n");
    return g_failures == 0 ? 0 : 1;
}

#elif defined(SDK_CONSUMER_SAFETY_CONFIG_ONLY)

namespace robotcore::safety { class SafetyShield; struct SafetyInput; struct SafetyInputV2; struct SafetyVerdict; struct SafetyV2PolicyPod; struct SafetyV2DiagnosticsPod; struct SafetyKinematicsModelPod; struct WorkspaceZoneSetPod; struct ToolPayloadPod; struct SafetyDynamicLimitsPod; struct JerkStoppingEnvelopePod; }
namespace robotcore::rt {
class RtCycle; class RtSeamCorrector; class RtTrajectoryTracker; class RtTrajectoryTrackerN;
class FdccAdmittance; struct FdccConfigPod; struct RtRollbackEventPod;
struct RtSeamStatePod; struct TrackerStepOutputN; struct RtPlatformInfoPod;
}
namespace robotcore::kinematics {
struct NumericalIkConfigPod; struct PieperIkSolution; struct WristSingularityPlan; struct WeldTorchPosePod;
struct TwaResultPod; struct PositionerConfigPod; struct WorkcellQpConfigPod;
struct CbfCollisionSpherePairPod; struct NdofCbfConfigPod; struct NdofCbfInputPod; struct NdofCbfSolutionPod;
}
namespace robotcore::trajectory {
struct DoubleSScalarPlan; struct JointMotionLimits6; struct JointPtp6Plan;
struct JointMotionLimitsN; struct JointPtpNPlan; struct JointSplinePlanN;
struct LookAheadSegment; struct MoveLPlan; struct MoveCPlan; struct CartesianBlendPlan; struct CartesianSplinePlan;
class VlaRuckigAdapter; struct VlaRuckigStepOutputPod;
}
namespace ruckig {
template <std::size_t> class Ruckig;
template <std::size_t> class TargetCalculator;
template <std::size_t> class InputParameter;
template <std::size_t> class Trajectory;
}

namespace {
template <typename T, typename = void> struct IsComplete : std::false_type {};
template <typename T> struct IsComplete<T, std::void_t<decltype(sizeof(T))>> : std::true_type {};

static_assert(!IsComplete<robotcore::safety::SafetyShield>::value);
static_assert(!IsComplete<robotcore::safety::SafetyInput>::value);
static_assert(!IsComplete<robotcore::safety::SafetyInputV2>::value);
static_assert(!IsComplete<robotcore::safety::SafetyVerdict>::value);
static_assert(!IsComplete<robotcore::safety::SafetyV2PolicyPod>::value);
static_assert(!IsComplete<robotcore::safety::SafetyV2DiagnosticsPod>::value);
static_assert(!IsComplete<robotcore::safety::WorkspaceZoneSetPod>::value);
static_assert(!IsComplete<robotcore::safety::ToolPayloadPod>::value);
static_assert(!IsComplete<robotcore::rt::RtCycle>::value);
static_assert(!IsComplete<robotcore::rt::RtRollbackEventPod>::value);
static_assert(!IsComplete<robotcore::rt::FdccAdmittance>::value);
static_assert(!IsComplete<robotcore::rt::FdccConfigPod>::value);
static_assert(!IsComplete<robotcore::rt::RtSeamCorrector>::value);
static_assert(!IsComplete<robotcore::rt::RtSeamStatePod>::value);
static_assert(!IsComplete<robotcore::rt::RtTrajectoryTracker>::value);
static_assert(!IsComplete<robotcore::rt::RtTrajectoryTrackerN>::value);
static_assert(!IsComplete<robotcore::rt::TrackerStepOutputN>::value);
static_assert(!IsComplete<robotcore::kinematics::NumericalIkConfigPod>::value);
static_assert(!IsComplete<robotcore::kinematics::PieperIkSolution>::value);
static_assert(!IsComplete<robotcore::kinematics::WristSingularityPlan>::value);
static_assert(!IsComplete<robotcore::kinematics::WeldTorchPosePod>::value);
static_assert(!IsComplete<robotcore::kinematics::TwaResultPod>::value);
static_assert(!IsComplete<robotcore::kinematics::PositionerConfigPod>::value);
static_assert(!IsComplete<robotcore::kinematics::WorkcellQpConfigPod>::value);
static_assert(!IsComplete<robotcore::kinematics::CbfCollisionSpherePairPod>::value);
static_assert(!IsComplete<robotcore::kinematics::NdofCbfConfigPod>::value);
static_assert(!IsComplete<robotcore::kinematics::NdofCbfInputPod>::value);
static_assert(!IsComplete<robotcore::kinematics::NdofCbfSolutionPod>::value);
static_assert(!IsComplete<robotcore::trajectory::DoubleSScalarPlan>::value);
static_assert(!IsComplete<robotcore::trajectory::JointMotionLimits6>::value);
static_assert(!IsComplete<robotcore::trajectory::JointPtp6Plan>::value);
static_assert(!IsComplete<robotcore::trajectory::JointMotionLimitsN>::value);
static_assert(!IsComplete<robotcore::trajectory::JointPtpNPlan>::value);
static_assert(!IsComplete<robotcore::trajectory::LookAheadSegment>::value);
static_assert(!IsComplete<robotcore::trajectory::MoveLPlan>::value);
static_assert(!IsComplete<robotcore::trajectory::MoveCPlan>::value);
static_assert(!IsComplete<robotcore::trajectory::CartesianBlendPlan>::value);
static_assert(!IsComplete<robotcore::trajectory::CartesianSplinePlan>::value);
static_assert(!IsComplete<robotcore::trajectory::JointSplinePlanN>::value);
static_assert(!IsComplete<robotcore::rt::RtPlatformInfoPod>::value);
static_assert(!IsComplete<robotcore::safety::SafetyKinematicsModelPod>::value);
static_assert(!IsComplete<robotcore::safety::SafetyDynamicLimitsPod>::value);
static_assert(!IsComplete<robotcore::safety::JerkStoppingEnvelopePod>::value);
static_assert(!IsComplete<robotcore::trajectory::VlaRuckigAdapter>::value);
static_assert(!IsComplete<robotcore::trajectory::VlaRuckigStepOutputPod>::value);
static_assert(!IsComplete<ruckig::Ruckig<11>>::value);
static_assert(!IsComplete<ruckig::TargetCalculator<11>>::value);
static_assert(!IsComplete<ruckig::InputParameter<11>>::value);
static_assert(!IsComplete<ruckig::Trajectory<11>>::value);
static_assert(IsComplete<robotcore::safety::SafetyConfig>::value);
static_assert(IsComplete<robotcore::safety::DhLink>::value);
static_assert(IsComplete<robotcore::kinematics::UrdfChain6Pod>::value);
static_assert(IsComplete<robotcore::kinematics::UrdfChain11Pod>::value);
static_assert(IsComplete<robotcore::config::ExternalAxisConfig>::value);
static_assert(IsComplete<robotcore::config::MotionLimitsConfig>::value);
static_assert(IsComplete<robotcore::config::RobotPackage>::value);
}  // namespace

int main(int argc, char** argv) {
    if (argc != 5) {
        std::fprintf(stderr, "Usage: %s <valid_yaml> <invalid_yaml> <legacy_no_jerk_yaml> <8axis_yaml>\n", argv[0]);
        return 2;
    }
    robotcore::config::RobotPackage pkg;
    const auto ok_status = robotcore::config::LoadRobotPackage(argv[1], pkg);
    EXPECT_TRUE(ok_status.ok);
    EXPECT_EQ(pkg.kinematics.num_joints, 6);
    EXPECT_TRUE(pkg.safety.kinematics_configured);
    EXPECT_TRUE(pkg.motion.has_jerk_limits);
    for (double j : pkg.motion.max_jerk_rad_s3) EXPECT_TRUE(std::isfinite(j) && j > 0.0);

    robotcore::config::RobotPackage sentinel;
    sentinel.kinematics.name = "keep_me";
    sentinel.safety.num_joints = 3;
    sentinel.motion.has_jerk_limits = true;
    const auto bad_status = robotcore::config::LoadRobotPackage(argv[2], sentinel);
    EXPECT_FALSE(bad_status.ok);
    EXPECT_EQ(bad_status.error, robotcore::config::LoadError::INVALID_VALUE);
    EXPECT_EQ(sentinel.kinematics.name, std::string("keep_me"));
    EXPECT_EQ(sentinel.safety.num_joints, 3);
    EXPECT_TRUE(sentinel.motion.has_jerk_limits);

    robotcore::config::RobotPackage legacy;
    legacy.motion.has_jerk_limits = true;
    legacy.motion.max_jerk_rad_s3.fill(9.9);
    const auto leg_status = robotcore::config::LoadRobotPackage(argv[3], legacy);
    EXPECT_TRUE(leg_status.ok);
    EXPECT_FALSE(legacy.motion.has_jerk_limits);
    for (double j : legacy.motion.max_jerk_rad_s3) EXPECT_EQ(j, 0.0);

    robotcore::config::RobotPackage pkg8;
    EXPECT_TRUE(robotcore::config::LoadRobotPackage(argv[4], pkg8).ok);
    EXPECT_EQ(pkg8.safety.num_joints, 8);
    EXPECT_EQ(pkg8.safety.num_external_axes, 2);
    EXPECT_EQ(pkg8.external_axes.size(), std::size_t{2});

    if (g_failures == 0) std::printf("SDK_CONSUMER_CONFIG_ONLY_PASS\n");
    return g_failures == 0 ? 0 : 1;
}

#else

namespace ruckig {
template <std::size_t> class Ruckig;
template <std::size_t> class TargetCalculator;
template <std::size_t> class InputParameter;
template <std::size_t> class Trajectory;
}

namespace {

template <typename T, typename = void> struct IsCompleteFull : std::false_type {};
template <typename T> struct IsCompleteFull<T, std::void_t<decltype(sizeof(T))>> : std::true_type {};
static_assert(!IsCompleteFull<ruckig::Ruckig<11>>::value, "Ruckig headers must never leak into public SDK headers");
static_assert(!IsCompleteFull<ruckig::TargetCalculator<11>>::value, "Ruckig TargetCalculator must never leak");
static_assert(!IsCompleteFull<ruckig::InputParameter<11>>::value, "Ruckig InputParameter must never leak");
static_assert(!IsCompleteFull<ruckig::Trajectory<11>>::value, "Ruckig Trajectory must never leak");

using robotcore::config::LoadError;
using robotcore::config::LoadRobotPackage;
using robotcore::config::RobotPackage;
using robotcore::kinematics::ComputeForwardKinematics;
using robotcore::kinematics::ComputeGeometricJacobian;
using robotcore::kinematics::FkTransform;
using robotcore::kinematics::GeometricJacobian;
using robotcore::kinematics::IsPieperSphericalWristCompatible;
using robotcore::kinematics::PieperIkSolution;
using robotcore::kinematics::PieperIkSolutionSet;
using robotcore::kinematics::PieperIkStatus;
using robotcore::kinematics::PoseToFkTransform;
using robotcore::kinematics::SelectNearestPieperSolution;
using robotcore::kinematics::SolvePieperIk6;
using robotcore::rt::RtCycle;
using robotcore::safety::SafetyInput;
using robotcore::safety::SafetyShield;
using robotcore::safety::Strictness;
using robotcore::safety::Verdict;
using robotcore::safety::ViolationCode;
using robotcore::trajectory::BuildJointMotionLimits6;
using robotcore::trajectory::DoubleSScalarPlan;
using robotcore::trajectory::DoubleSScalarSample;
using robotcore::trajectory::JointMotionCap6;
using robotcore::trajectory::JointMotionLimits6;
using robotcore::trajectory::JointPtp6Plan;
using robotcore::trajectory::JointPtp6Sample;
using robotcore::trajectory::LimitsStatus;
using robotcore::trajectory::PlanJointPtp6;
using robotcore::trajectory::PlanRestToRest;
using robotcore::trajectory::PlanStatus;
using robotcore::trajectory::Ptp6PlanStatus;
using robotcore::trajectory::Sample;
using robotcore::trajectory::SampleJointPtp6;
using robotcore::trajectory::SampleJointPtp6Step;
using robotcore::trajectory::SampleStatus;

constexpr double kPosTol = 1e-9;
constexpr double kRotTol = 1e-12;
constexpr std::array<double, 6> kNonsingularQ{0.0, 0.4, 0.0, 0.0, 0.5, 0.0};

void CheckNear(double actual, double expected, double tol, const char* label, int line) {
    if (!std::isfinite(actual) || !std::isfinite(expected) || !std::isfinite(tol) ||
        tol < 0.0 || !(std::fabs(actual - expected) <= tol)) {
        std::fprintf(stderr, "FAIL [line %d]: %s actual=%.12g expected=%.12g tol=%.3g\n",
                     line, label, actual, expected, tol);
        ++g_failures;
    }
}

#define EXPECT_NEAR(a, b, tol) CheckNear((a), (b), (tol), #a, __LINE__)

void CheckRigidTransform(const FkTransform& t) {
    for (double v : t) EXPECT_TRUE(std::isfinite(v));
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            double dot = 0.0;
            for (int k = 0; k < 3; ++k) dot += t[4 * k + i] * t[4 * k + j];
            EXPECT_NEAR(dot, i == j ? 1.0 : 0.0, kRotTol);
        }
    }
    const double det = t[0] * (t[5] * t[10] - t[6] * t[9]) -
                       t[1] * (t[4] * t[10] - t[6] * t[8]) +
                       t[2] * (t[4] * t[9] - t[5] * t[8]);
    EXPECT_NEAR(det, 1.0, kRotTol);
    EXPECT_EQ(t[12], 0.0); EXPECT_EQ(t[13], 0.0); EXPECT_EQ(t[14], 0.0); EXPECT_EQ(t[15], 1.0);
}

RtCommandV1 MakeValidCommand(const std::array<double, 6>& q, uint32_t seq, uint64_t ts_ns,
                             const std::array<double, 6>& qd = {}) {
    RtCommandV1 cmd{};
    cmd.header = {RT_MAGIC_V1, RT_ABI_VERSION_V1, static_cast<uint32_t>(sizeof(cmd)), 0};
    cmd.seq = seq;
    cmd.opcode = RT_OP_SETPOINT;
    cmd.ts_ns = ts_ns;
    cmd.override_pct = 1.0f;
    for (std::size_t i = 0; i < 6; ++i) { cmd.q[i] = q[i]; cmd.qd[i] = qd[i]; }
    return cmd;
}

RtFeedbackV1 MakeValidFeedback(const std::array<double, 6>& q, uint32_t seq, uint64_t ts_ns,
                               uint32_t status = RT_STATUS_IDLE, const std::array<double, 6>& qd = {}) {
    RtFeedbackV1 fb{};
    fb.header = {RT_MAGIC_V1, RT_ABI_VERSION_V1, static_cast<uint32_t>(sizeof(fb)), 0};
    fb.seq = seq;
    fb.status_flags = status;
    fb.ts_ns = ts_ns;
    fb.safety.verdict = RT_VERDICT_ACCEPT;
    fb.safety.violation_code = RT_V_NONE;
    for (std::size_t i = 0; i < 6; ++i) { fb.q[i] = q[i]; fb.qd[i] = qd[i]; }
    return fb;
}

void TestConfigLoader(const char* valid_path, const char* invalid_path, RobotPackage& pkg) {
    const auto status = LoadRobotPackage(valid_path, pkg);
    EXPECT_TRUE(status.ok);
    EXPECT_EQ(status.error, LoadError::NONE);
    EXPECT_EQ(pkg.kinematics.name, std::string("generic_6axis"));
    EXPECT_EQ(pkg.kinematics.num_joints, 6);
    EXPECT_EQ(pkg.safety.num_joints, 6);
    EXPECT_TRUE(pkg.safety.kinematics_configured);
    EXPECT_TRUE(pkg.safety.check_velocity);
    EXPECT_TRUE(pkg.safety.check_acceleration);
    EXPECT_TRUE(pkg.safety.check_cartesian);
    EXPECT_TRUE(pkg.safety.check_singularity);
    EXPECT_TRUE(pkg.safety.check_process);
    EXPECT_EQ(pkg.safety.strictness, Strictness::HARD_REJECT);
    EXPECT_TRUE(pkg.motion.has_jerk_limits);
    for (double j : pkg.motion.max_jerk_rad_s3) EXPECT_TRUE(std::isfinite(j) && j > 0.0);

    RobotPackage sentinel;
    sentinel.kinematics.name = "sentinel_pkg";
    sentinel.safety.num_joints = 3;
    const auto bad = LoadRobotPackage(invalid_path, sentinel);
    EXPECT_FALSE(bad.ok);
    EXPECT_EQ(bad.error, LoadError::INVALID_VALUE);
    EXPECT_EQ(sentinel.kinematics.name, std::string("sentinel_pkg"));
    EXPECT_EQ(sentinel.safety.num_joints, 3);

    const auto missing = LoadRobotPackage("nonexistent_sdk_consumer_fixture.yaml", sentinel);
    EXPECT_FALSE(missing.ok);
    EXPECT_EQ(missing.error, LoadError::IO);
    EXPECT_EQ(sentinel.kinematics.name, std::string("sentinel_pkg"));
    EXPECT_EQ(sentinel.safety.num_joints, 3);
}

void TestFkAndJacobian(const RobotPackage& pkg) {
    FkTransform fk_zero{};
    EXPECT_TRUE(ComputeForwardKinematics(
        pkg.kinematics, {}, pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad, fk_zero));
    const FkTransform golden_zero{0, 0, -1, -950, 0, 1, 0, 0, 1, 0, 0, 1265, 0, 0, 0, 1};
    for (int i = 0; i < 12; ++i) {
        EXPECT_NEAR(fk_zero[i], golden_zero[i], (i % 4 == 3) ? kPosTol : kRotTol);
    }
    CheckRigidTransform(fk_zero);

    FkTransform fk_ns{};
    EXPECT_TRUE(ComputeForwardKinematics(
        pkg.kinematics, kNonsingularQ, pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad, fk_ns));
    CheckRigidTransform(fk_ns);

    GeometricJacobian jac{};
    EXPECT_TRUE(ComputeGeometricJacobian(
        pkg.kinematics, kNonsingularQ, pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad, jac));
    for (double v : jac) EXPECT_TRUE(std::isfinite(v));

    constexpr double h = 1e-6;
    for (std::size_t col = 0; col < 6; ++col) {
        auto qp = kNonsingularQ, qm = kNonsingularQ;
        qp[col] += h; qm[col] -= h;
        FkTransform plus{}, minus{};
        EXPECT_TRUE(ComputeForwardKinematics(
            pkg.kinematics, qp, pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad, plus));
        EXPECT_TRUE(ComputeForwardKinematics(
            pkg.kinematics, qm, pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad, minus));
        for (int r = 0; r < 3; ++r) {
            EXPECT_NEAR(jac[6 * r + col], (plus[4 * r + 3] - minus[4 * r + 3]) / (2.0 * h), 1e-5);
        }
        std::array<double, 9> w{};
        for (int r = 0; r < 3; ++r)
            for (int s = 0; s < 3; ++s)
                for (int k = 0; k < 3; ++k)
                    w[3 * r + s] += (plus[4 * r + k] - minus[4 * r + k]) / (2.0 * h) * fk_ns[4 * s + k];
        EXPECT_NEAR(jac[18 + col], w[7], 1e-8);
        EXPECT_NEAR(jac[24 + col], w[2], 1e-8);
        EXPECT_NEAR(jac[30 + col], w[3], 1e-8);
    }

    FkTransform fk_sentinel; fk_sentinel.fill(777.0);
    const auto fk_expected = fk_sentinel;
    auto q_nan = kNonsingularQ; q_nan[2] = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(ComputeForwardKinematics(
        pkg.kinematics, q_nan, pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad, fk_sentinel));
    EXPECT_TRUE(fk_sentinel == fk_expected);

    auto bad_kin = pkg.kinematics; bad_kin.num_joints = 5;
    EXPECT_FALSE(ComputeForwardKinematics(
        bad_kin, kNonsingularQ, pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad, fk_sentinel));
    EXPECT_TRUE(fk_sentinel == fk_expected);

    GeometricJacobian jac_sentinel; jac_sentinel.fill(888.0);
    const auto jac_expected = jac_sentinel;
    EXPECT_FALSE(ComputeGeometricJacobian(
        pkg.kinematics, q_nan, pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad, jac_sentinel));
    EXPECT_TRUE(jac_sentinel == jac_expected);
    EXPECT_FALSE(ComputeGeometricJacobian(
        bad_kin, kNonsingularQ, pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad, jac_sentinel));
    EXPECT_TRUE(jac_sentinel == jac_expected);
}

void CheckRtReject(const robotcore::rt::PreparedCycle& prep, bool expect_publish,
                   uint32_t expect_opcode, uint16_t expect_violation) {
    EXPECT_EQ(prep.publish, expect_publish);
    if (expect_publish) EXPECT_EQ(prep.command.opcode, expect_opcode);
    EXPECT_EQ(prep.safety.verdict, RT_VERDICT_REJECT);
    EXPECT_EQ(prep.safety.violation_code, expect_violation);
}

void TestRtCycleAndShield(const RobotPackage& pkg) {
    constexpr uint64_t kNow = 10000000ULL;

    {
        RtCycle cycle(pkg.safety);
        const auto prep = cycle.Prepare(
            MakeValidCommand(kNonsingularQ, 1, kNow), MakeValidFeedback(kNonsingularQ, 1, kNow), kNow);
        EXPECT_TRUE(prep.publish);
        EXPECT_EQ(prep.command.opcode, RT_OP_SETPOINT);
        EXPECT_EQ(prep.safety.verdict, RT_VERDICT_ACCEPT);
        EXPECT_EQ(prep.safety.violation_code, RT_V_NONE);
        EXPECT_EQ(prep.command.ts_ns, kNow);
    }
    {
        RtCycle cycle(pkg.safety);
        auto fb = MakeValidFeedback(kNonsingularQ, 1, kNow); fb.status_flags = RT_STATUS_ESTOP;
        CheckRtReject(cycle.Prepare(MakeValidCommand(kNonsingularQ, 1, kNow), fb, kNow), true, RT_OP_HOLD, RT_V_ESTOP);
    }
    {
        RtCycle cycle(pkg.safety);
        const auto fb = MakeValidFeedback(kNonsingularQ, 1, kNow - pkg.safety.stale_feedback_ns - 1);
        CheckRtReject(cycle.Prepare(MakeValidCommand(kNonsingularQ, 1, kNow), fb, kNow), false, RT_OP_NONE, RT_V_STALE_FEEDBACK);
    }
    {
        RtCycle cycle(pkg.safety);
        const auto cmd = MakeValidCommand(kNonsingularQ, 1, kNow - pkg.safety.stale_command_ns - 1);
        CheckRtReject(cycle.Prepare(cmd, MakeValidFeedback(kNonsingularQ, 1, kNow), kNow), false, RT_OP_NONE, RT_V_STALE_COMMAND);
    }
    {
        RtCycle cycle(pkg.safety);
        EXPECT_TRUE(cycle.Prepare(MakeValidCommand(kNonsingularQ, 10, kNow), MakeValidFeedback(kNonsingularQ, 10, kNow), kNow).publish);
        CheckRtReject(cycle.Prepare(MakeValidCommand(kNonsingularQ, 10, kNow + 100000),
                                    MakeValidFeedback(kNonsingularQ, 11, kNow + 100000), kNow + 100000),
                      false, RT_OP_NONE, RT_V_STALE_COMMAND);
    }
    {
        RtCycle cycle(pkg.safety);
        auto cmd = MakeValidCommand(kNonsingularQ, 1, kNow); cmd.header.abi_version = 2;
        CheckRtReject(cycle.Prepare(cmd, MakeValidFeedback(kNonsingularQ, 1, kNow), kNow), true, RT_OP_HOLD, RT_V_INVALID_ABI);
    }
    {
        RtCycle cycle(pkg.safety);
        auto fb = MakeValidFeedback(kNonsingularQ, 1, kNow); fb.header.struct_size = 0;
        CheckRtReject(cycle.Prepare(MakeValidCommand(kNonsingularQ, 1, kNow), fb, kNow), false, RT_OP_NONE, RT_V_INVALID_ABI);
    }
    {
        RtCycle cycle(pkg.safety);
        auto cmd = MakeValidCommand(kNonsingularQ, 1, kNow); cmd.q[0] = std::numeric_limits<double>::quiet_NaN();
        CheckRtReject(cycle.Prepare(cmd, MakeValidFeedback(kNonsingularQ, 1, kNow), kNow), true, RT_OP_HOLD, RT_V_INVALID_INPUT);
    }
    {
        RtCycle cycle(pkg.safety);
        auto cmd = MakeValidCommand(kNonsingularQ, 1, kNow); cmd.seam_offset_enabled = 1;
        CheckRtReject(cycle.Prepare(cmd, MakeValidFeedback(kNonsingularQ, 1, kNow), kNow), true, RT_OP_HOLD, RT_V_INVALID_INPUT);
    }

    SafetyShield shield(pkg.safety);
    SafetyInput in{};
    in.estop_active = false;
    in.timestamp_ns = in.command_ts_ns = in.last_feedback_ns = kNow;
    for (std::size_t i = 0; i < 6; ++i) in.current_q[i] = in.target_q[i] = kNonsingularQ[i];

    const auto ok_v = shield.Verify(in);
    EXPECT_EQ(ok_v.verdict, Verdict::ACCEPT);
    EXPECT_EQ(ok_v.primary_violation, ViolationCode::NONE);

    auto check_shield_reject = [](const robotcore::safety::SafetyVerdict& v, ViolationCode code) {
        EXPECT_EQ(v.verdict, Verdict::REJECT);
        EXPECT_EQ(v.primary_violation, code);
    };
    auto over_pos = in; over_pos.target_q[1] = pkg.safety.q_max[1] + 0.5;
    check_shield_reject(shield.Verify(over_pos), ViolationCode::JOINT_POS_LIMIT);
    auto over_wire = in; over_wire.wire_feed_mm_min = pkg.safety.wire_feed_max_mm_min + 1.0;
    check_shield_reject(shield.Verify(over_wire), ViolationCode::PROCESS_LIMIT);
    auto tight_ws = pkg.safety; tight_ws.workspace_x_min = 2999.0;
    check_shield_reject(SafetyShield(tight_ws).Verify(in), ViolationCode::CARTESIAN_LIMIT);
    auto tight_sing = pkg.safety; tight_sing.sigma_min_threshold = 100.0;
    check_shield_reject(SafetyShield(tight_sing).Verify(in), ViolationCode::SINGULARITY);
    auto estop_in = in; estop_in.estop_active = true;
    check_shield_reject(shield.Verify(estop_in), ViolationCode::E_STOP);
}

void TestE1IkTrajectoryAndClosedLoop(const RobotPackage& pkg, const char* legacy_no_jerk_path) {
    EXPECT_TRUE(IsPieperSphericalWristCompatible(pkg.kinematics));

    RobotPackage legacy;
    EXPECT_TRUE(LoadRobotPackage(legacy_no_jerk_path, legacy).ok);
    EXPECT_FALSE(legacy.motion.has_jerk_limits);
    JointMotionLimits6 leg_lim_sent{}; leg_lim_sent.valid = true;
    EXPECT_EQ(BuildJointMotionLimits6(legacy.safety, legacy.motion.max_jerk_rad_s3, leg_lim_sent),
              LimitsStatus::INVALID_JERK_LIMITS);
    EXPECT_TRUE(leg_lim_sent.valid);

    DoubleSScalarPlan sp{};
    EXPECT_EQ(PlanRestToRest({0.0, 0.5, 1.5, 3.0, 15.0}, sp), PlanStatus::OK);
    DoubleSScalarSample ss{};
    EXPECT_EQ(Sample(sp, sp.total_duration, ss), SampleStatus::OK);
    EXPECT_NEAR(ss.q, 0.5, 1e-12);
    EXPECT_EQ(Sample(sp, sp.total_duration + 0.1, ss), SampleStatus::OUT_OF_RANGE);

    FkTransform pose_tf{};
    EXPECT_TRUE(PoseToFkTransform(10.0, 20.0, 30.0, 1.0, 0.0, 0.0, 0.0, pose_tf));
    EXPECT_FALSE(PoseToFkTransform(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, pose_tf));

    const std::array<double, 6> q0{0.05, 0.40, 0.10, 0.05, 0.50, -0.10};
    const std::array<double, 6> q1_ref{0.15, 0.50, 0.20, -0.10, 0.60, 0.15};
    FkTransform target_tcp{};
    EXPECT_TRUE(ComputeForwardKinematics(
        pkg.kinematics, q1_ref, pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad, target_tcp));

    PieperIkSolutionSet ik_set{};
    EXPECT_EQ(SolvePieperIk6(pkg.kinematics, target_tcp, pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad, ik_set, &q0),
              PieperIkStatus::OK);
    EXPECT_TRUE(ik_set.count >= 4u);
    PieperIkSolution ik_best{};
    EXPECT_EQ(SelectNearestPieperSolution(ik_set, q1_ref, ik_best), PieperIkStatus::OK);
    for (std::size_t j = 0; j < 6; ++j) EXPECT_NEAR(ik_best.q[j], q1_ref[j], 1e-9);

    PieperIkSolutionSet ik_sent = ik_set;
    FkTransform far_tf = target_tcp; far_tf[3] = 50000.0;
    EXPECT_EQ(SolvePieperIk6(pkg.kinematics, far_tf, pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad, ik_sent),
              PieperIkStatus::UNREACHABLE);
    EXPECT_EQ(ik_sent.count, ik_set.count);

    const JointMotionCap6 cap{{0.04, 0.04, 0.04, 0.06, 0.06, 0.08}, {0.2, 0.2, 0.2, 0.3, 0.3, 0.4}};
    JointMotionLimits6 lim{};
    EXPECT_EQ(BuildJointMotionLimits6(pkg.safety, pkg.motion.max_jerk_rad_s3, lim, &cap), LimitsStatus::OK);
    JointMotionCap6 bad_cap = cap; bad_cap.qd_max_rad_s[0] = pkg.safety.qd_max[0] + 1.0;
    EXPECT_EQ(BuildJointMotionLimits6(pkg.safety, pkg.motion.max_jerk_rad_s3, lim, &bad_cap),
              LimitsStatus::CAP_EXCEEDS_SAFETY);

    JointPtp6Plan plan{};
    EXPECT_EQ(PlanJointPtp6(lim, {q0, ik_best.q, 0.99}, plan), Ptp6PlanStatus::OK);
    EXPECT_TRUE(plan.valid && plan.num_steps > 100u);
    JointPtp6Sample s_end{};
    EXPECT_EQ(SampleJointPtp6(plan, plan.total_duration, s_end), SampleStatus::OK);
    for (std::size_t i = 0; i < 6; ++i) EXPECT_NEAR(s_end.q[i], ik_best.q[i], 1e-12);

    RtCycle cycle(pkg.safety);
    std::array<double, 6> cur_q = q0, cur_qd{};
    uint64_t now_ns = 1000000000ULL;
    for (uint64_t k = 0; k <= plan.num_steps; ++k) {
        now_ns += pkg.safety.cycle_ns;
        const uint32_t seq = static_cast<uint32_t>(k + 1);
        JointPtp6Sample sp_k{};
        EXPECT_EQ(SampleJointPtp6Step(plan, k, sp_k), SampleStatus::OK);
        const auto prep = cycle.Prepare(
            MakeValidCommand(sp_k.q, seq, now_ns, sp_k.qd),
            MakeValidFeedback(cur_q, seq, now_ns, RT_STATUS_RUNNING, cur_qd), now_ns);
        EXPECT_TRUE(prep.publish);
        EXPECT_EQ(prep.safety.verdict, RT_VERDICT_ACCEPT);
        EXPECT_EQ(prep.command.opcode, RT_OP_SETPOINT);
        for (std::size_t i = 0; i < 6; ++i) { cur_q[i] = prep.command.q[i]; cur_qd[i] = prep.command.qd[i]; }
    }
    FkTransform reached_tcp{};
    EXPECT_TRUE(ComputeForwardKinematics(
        pkg.kinematics, cur_q, pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad, reached_tcp));
    const double dx = reached_tcp[3] - target_tcp[3];
    const double dy = reached_tcp[7] - target_tcp[7];
    const double dz = reached_tcp[11] - target_tcp[11];
    EXPECT_NEAR(std::sqrt(dx * dx + dy * dy + dz * dz), 0.0, 1e-6);

    now_ns += pkg.safety.cycle_ns;
    const uint32_t settle_seq = static_cast<uint32_t>(plan.num_steps + 2);
    const auto settle = cycle.Prepare(
        MakeValidCommand(ik_best.q, settle_seq, now_ns),
        MakeValidFeedback(cur_q, settle_seq, now_ns, RT_STATUS_RUNNING, cur_qd), now_ns);
    EXPECT_TRUE(settle.publish);
    EXPECT_EQ(settle.safety.verdict, RT_VERDICT_ACCEPT);
    for (std::size_t i = 0; i < 6; ++i) EXPECT_EQ(settle.command.qd[i], 0.0);
}

void TestB12Wave1Surface(const RobotPackage& pkg) {
    using namespace robotcore::kinematics;
    using namespace robotcore::trajectory;
    FkTransform tf0{}, tf_rot{};
    EXPECT_TRUE(ComputeForwardKinematics(pkg.kinematics, kNonsingularQ, pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad, tf0));
    EXPECT_TRUE(RotateTargetAroundToolZ(tf0, 0.35, tf_rot));
    WeldingPieperIkResult w_sol{};
    EXPECT_EQ(SolveWeldingPieperIk6(pkg.kinematics, tf_rot, pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad, kNonsingularQ, w_sol), PieperIkStatus::OK);
    EXPECT_TRUE(w_sol.valid);

    WristSingularityPlan wp{};
    EXPECT_EQ(PrepareWristSingularityAdaptive({0.0, 0.3, 0.1, 0.2, 0.03, -0.2}, {0.0, 0.3, 0.1, 0.5, -0.02, -0.5}, wp), WristSingularityStatus::OK);
    std::array<double, 6> q_w{0.0, 0.3, 0.1, 1.2, 0.01, -1.2};
    EXPECT_EQ(ApplyWristSingularityOverride(wp, 0.5, q_w), WristSingularityStatus::OK);

    DoubleSScalarPlan b_plan{}; DoubleSScalarSample b_smp{};
    EXPECT_EQ(PlanBoundarySpeeds({0.0, 30.0, 5.0, 8.0, 40.0, 150.0, 1000.0}, b_plan), PlanStatus::OK);
    EXPECT_EQ(Sample(b_plan, 0.0, b_smp), SampleStatus::OK);
    EXPECT_NEAR(b_smp.v, 5.0, 1e-9);

    std::array<LookAheadSegment, 2> segs{{{25.0, 1.0, 0.0, 0.0, 50.0, 200.0, 1500.0, 0, 0, 0},
                                          {25.0, 0.70710678, 0.70710678, 0.0, 50.0, 200.0, 1500.0, 0, 0, 0}}};
    EXPECT_EQ(OptimizeVelocityLookAhead(segs.data(), segs.size(), 0.0, 0.0, 0.5), LookAheadStatus::OK);
    EXPECT_TRUE(segs[0].v_end > 1.0);

    const CartesianPose p0{{tf0[3], tf0[7], tf0[11]}, {1.0, 0.0, 0.0, 0.0}};
    const CartesianPose p1{{tf0[3] + 20.0, tf0[7], tf0[11]}, {1.0, 0.0, 0.0, 0.0}};
    const CartesianPose p2{{tf0[3] + 20.0, tf0[7] + 20.0, tf0[11]}, {0.9800665778, 0.0, 0.0, 0.1986693308}};
    MoveLPlan ml{}; CartesianBlendPlan cb{}; MoveCPlan mc{}; CartesianSample cs{};
    EXPECT_EQ(PlanMoveL(p0, p1, {0.0, segs[0].v_end, 50.0, 200.0, 1500.0}, ml), CartesianInterpStatus::OK);
    EXPECT_EQ(SampleMoveL(ml, 0.5 * ml.profile.total_duration, cs), SampleStatus::OK);
    EXPECT_EQ(PlanCartesianCornerBlend(p0, p1, p2, 4.0, {segs[0].v_end, segs[0].v_end, 50.0, 200.0, 1500.0}, cb), CartesianInterpStatus::OK);
    EXPECT_EQ(SampleCartesianCornerBlend(cb, 0.5 * cb.profile.total_duration, cs), SampleStatus::OK);
    EXPECT_EQ(PlanMoveC(p0, {{tf0[3] + 10.0, tf0[7] + 10.0, tf0[11]}, {1, 0, 0, 0}}, p2, {0, 0, 50.0, 200.0, 1500.0}, mc), CartesianInterpStatus::DEGENERATE_ARC);
    EXPECT_EQ(PlanMoveC(p0, p1, p2, {0, 0, 50.0, 200.0, 1500.0}, mc), CartesianInterpStatus::OK);
    EXPECT_EQ(SampleMoveC(mc, 0.5 * mc.profile.total_duration, cs), SampleStatus::OK);

    JointMotionLimits6 lim{}; JointPtp6Plan ptp{};
    const JointMotionCap6 cap{{0.04, 0.04, 0.04, 0.06, 0.06, 0.08}, {0.2, 0.2, 0.2, 0.3, 0.3, 0.4}};
    EXPECT_EQ(BuildJointMotionLimits6(pkg.safety, pkg.motion.max_jerk_rad_s3, lim, &cap), LimitsStatus::OK);
    EXPECT_EQ(PlanJointPtp6(lim, {kNonsingularQ, w_sol.solution.q, 0.8}, ptp), Ptp6PlanStatus::OK);
    robotcore::rt::RtTrajectoryTracker tracker{}; robotcore::rt::TrackerStepOutput tout{};
    EXPECT_EQ(tracker.Init(pkg.safety, ptp, kNonsingularQ, 0.5), robotcore::rt::TrackerStatus::OK);
    EXPECT_EQ(tracker.Step(kNonsingularQ, {}, 0.5, tout), robotcore::rt::TrackerStatus::OK);
}

void TestB13Wave2Surface(const RobotPackage& pkg) {
    using namespace robotcore::kinematics;
    SeamFramePod sf{};
    EXPECT_EQ(BuildSeamFrame({0.0, 0.0, 0.0}, {40.0, 0.0, 0.0}, {80.0, 0.0, 0.0}, {0.0, 0.0, 1.0}, sf),
              TorchOrientStatus::OK);
    WeldTorchPosePod tp_sf{}, tp_bis{};
    EXPECT_EQ(ApplySeamFrameTorchAngles(sf, {0.0, 0.0, 0.0, 15.0}, tp_sf), TorchOrientStatus::OK);
    EXPECT_NEAR(tp_sf.tcp_xyz_mm[2], 15.0, 1e-11);
    EXPECT_NEAR(tp_sf.approach_dir[2], -1.0, 1e-12);
    EXPECT_EQ(ApplySeamFrameTorchAngles(sf, {0.0, 0.0, 0.0, -1.0}, tp_sf), TorchOrientStatus::INVALID_INPUT);

    const WeldSeamPointSpec sp{{-650.0, 0.0, 900.0}, {0.0, 0.0, 1.0}, {0.0, -1.0, 0.0}, {1.0, 0.0, 0.0}};
    EXPECT_EQ(ComputeWeldTorchPose(sp, {0.15, 0.10, 0.0, 12.0}, tp_bis), TorchOrientStatus::OK);
    CheckRigidTransform(tp_bis.pose_matrix);
    std::array<WeldSeamPointSpec, 2> sp_path{sp, {{-630.0, 0.0, 900.0}, {0.0, 0.0, 1.0}, {0.0, -1.0, 0.0}, {1.0, 0.0, 0.0}}};
    std::array<WeldTorchPosePod, 2> path_out{};
    EXPECT_EQ(ComputeWeldTorchPathWithOverride(sp_path.data(), 2, {0.1, 0.1, 0.0, 12.0}, {0, 0, 1}, {0, 0, 1}, path_out.data(), 2),
              TorchOrientStatus::OK);

    GeometricJacobian jac{}, proj{};
    EXPECT_TRUE(ComputeGeometricJacobian(pkg.kinematics, kNonsingularQ, pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad, jac));
    EXPECT_EQ(ComputeTwistProjector({0.0, 0.0, -1.0}, proj), TwaStatus::OK);
    EXPECT_NEAR(proj[0], 1.0, 1e-12);
    EXPECT_NEAR(proj[35], 0.0, 1e-12);
    double ps = 0.0;
    EXPECT_EQ(ComputePsIndex(jac, 1.0e-3, ps), TwaStatus::OK);
    EXPECT_TRUE(ps > 0.0 && ps < 1.0e5);

    TwaConfigPod tcfg{};
    for (std::size_t i = 0; i < 6; ++i) {
        tcfg.joint_min_rad[i] = pkg.safety.q_min[i];
        tcfg.joint_max_rad[i] = pkg.safety.q_max[i];
        tcfg.joint_mid_rad[i] = 0.5 * (tcfg.joint_min_rad[i] + tcfg.joint_max_rad[i]);
    }
    tcfg.max_joint_vel_rad_s = 1.5;
    TwaResultPod tres{};
    EXPECT_EQ(ComputeSafeTwaVelocity(jac, {0.0, 0.0, -1.0}, {50.0, -25.0, 10.0, 0.0, 0.0, 0.0},
                                     kNonsingularQ, kNonsingularQ, tcfg, false, tres),
              TwaStatus::OK);
    EXPECT_TRUE(tres.valid);
    for (double qd : tres.joint_delta_or_vel) EXPECT_TRUE(std::isfinite(qd) && std::fabs(qd) <= 1.5 + 1e-12);
    std::array<double, 6> dls_qd{};
    EXPECT_EQ(SolveDampedLeastSquares(jac, {20.0, 0.0, 0.0, 0.0, 0.0, 0.0}, 0.05, 1.0e-3, dls_qd), TwaStatus::OK);
}

void TestB14Wave3ExtAxisRtcpSurface(const char* pkg8_path) {
    using namespace robotcore::kinematics;
    using namespace robotcore::trajectory;
    RobotPackage pkg8;
    EXPECT_TRUE(LoadRobotPackage(pkg8_path, pkg8).ok);
    EXPECT_EQ(pkg8.safety.num_joints, 8);
    EXPECT_EQ(pkg8.safety.num_external_axes, 2);
    EXPECT_EQ(pkg8.external_axes.size(), std::size_t{2});

    const auto pcfg = MakeDefaultD500PositionerConfig();
    PositionerFkResultPod pfk{}; PositionerJacobian6x2 pjac{}; PositionerIkSolutionPod pik{};
    EXPECT_EQ(ComputePositionerFk(pcfg, 0.2, -0.3, pfk), PositionerStatus::OK);
    CheckRigidTransform(pfk.world_to_workpiece);
    EXPECT_EQ(ComputePositionerJacobian(pcfg, 0.2, -0.3, pjac), PositionerStatus::OK);
    EXPECT_EQ(SolvePositionerGravityBest(pcfg, {0.5, 0.3, 0.8124038405}, 0.0, 0.0, {}, pik), PositionerStatus::OK);
    EXPECT_TRUE(pik.converged && pik.within_limits && pik.residual_rad < 1e-6);
    const FkTransform id{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    const FkTransform wp_pose{1, 0, 0, 45.0, 0, 1, 0, -20.0, 0, 0, 1, 10.0, 0, 0, 0, 1};
    FkTransform rb_pose{}, rt_pose{};
    EXPECT_EQ(TransformWorkpiecePoseToRobotBase(pcfg, id, wp_pose, pik.e1_rad, pik.e2_rad, rb_pose), PositionerStatus::OK);
    EXPECT_EQ(TransformRobotBasePoseToWorkpiece(pcfg, id, rb_pose, pik.e1_rad, pik.e2_rad, rt_pose), PositionerStatus::OK);
    for (int i = 0; i < 16; ++i) EXPECT_NEAR(rt_pose[i], wp_pose[i], 1e-9);

    JointMotionCapN cap8{};
    for (int i = 0; i < 8; ++i) { cap8.qd_max_rad_s[i] = 0.15; cap8.qdd_max_rad_s2[i] = 0.80; }
    JointMotionLimitsN lim8{}; JointPtpNPlan plan8{};
    EXPECT_EQ(BuildJointMotionLimitsN(pkg8.safety, pkg8.motion.all_max_jerk_rad_s3, lim8, &cap8), LimitsStatus::OK);
    const std::array<double, 11> q0{0.0, 0.35, -0.20, 0.0, 0.55, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    const std::array<double, 11> q1{0.04, 0.39, -0.17, 0.02, 0.58, -0.04, 0.06, -0.08, 0.0, 0.0, 0.0};
    EXPECT_EQ(PlanJointPtpN(lim8, {q0, q1, 0.95, 8, {}}, plan8), PtpNPlanStatus::OK);
    robotcore::rt::RtTrajectoryTrackerN trk8{}; robotcore::rt::TrackerStepOutputN out8{};
    EXPECT_EQ(trk8.Init(pkg8.safety, plan8, q0, 1.0), robotcore::rt::TrackerStatus::OK);
    EXPECT_EQ(trk8.Step(q0, {}, 0.8, out8), robotcore::rt::TrackerStatus::OK);
    RtCommandV1 cmd8{}; RtFeedbackV1 fb8{};
    fb8.header = {RT_MAGIC_V1, RT_ABI_VERSION_V1, sizeof(fb8), 0};
    fb8.seq = 1u; fb8.ts_ns = 1000000ULL; fb8.status_flags = RT_STATUS_RUNNING; fb8.safety.verdict = RT_VERDICT_ACCEPT;
    for (int i = 0; i < 11; ++i) fb8.q[i] = q0[i];
    EXPECT_EQ(robotcore::rt::BuildTrackedCommandN(out8, 1u, 1000000ULL, cmd8), robotcore::rt::TrackerStatus::OK);
    RtCycle cyc8(pkg8.safety);
    const auto prep8 = cyc8.Prepare(cmd8, fb8, 1000000ULL);
    EXPECT_TRUE(prep8.publish && prep8.safety.verdict == RT_VERDICT_ACCEPT);
    for (int i = 8; i < 11; ++i) EXPECT_EQ(prep8.command.q[i], 0.0);
}

void TestB15Wave4NumIkAndRtSeamSurface(const RobotPackage& pkg, const char* pkg8_path) {
    using namespace robotcore::kinematics;
    EXPECT_FALSE(pkg.safety.allow_seam_offset);
    RobotPackage ma_pkg;
    EXPECT_TRUE(LoadRobotPackage(pkg8_path, ma_pkg).ok);
    EXPECT_EQ(SelectEffectiveIkSolver(ma_pkg.kinematics), IKSolverType::ANALYTICAL);
    FkTransform tf_ma{}, tf_ma_chk{};
    const std::array<double, 6> q_ma{0.1, 0.35, -0.20, 0.05, 0.55, -0.1};
    EXPECT_TRUE(ComputeForwardKinematics(ma_pkg.kinematics, q_ma, ma_pkg.safety.tcp_xyz_mm, ma_pkg.safety.tcp_rpy_rad, tf_ma));
    PieperIkSolutionSet ma_set{}; WeldingPieperIkResult ma_wsol{}; IKSolverType used_ma = IKSolverType::AUTO, used_maw = IKSolverType::AUTO;
    EXPECT_EQ(SolveRobotIk6(ma_pkg.kinematics, tf_ma, ma_pkg.safety.tcp_xyz_mm, ma_pkg.safety.tcp_rpy_rad, ma_set, &q_ma, &used_ma), PieperIkStatus::OK);
    EXPECT_EQ(used_ma, IKSolverType::ANALYTICAL);
    EXPECT_TRUE(ma_set.count >= 1u && ma_set.solutions[0].valid &&
                ComputeForwardKinematics(ma_pkg.kinematics, ma_set.solutions[0].q, ma_pkg.safety.tcp_xyz_mm, ma_pkg.safety.tcp_rpy_rad, tf_ma_chk));
    for (int k : {3, 7, 11}) EXPECT_NEAR(tf_ma_chk[k], tf_ma[k], 1e-4);
    EXPECT_EQ(SolveWeldingRobotIk6(ma_pkg.kinematics, tf_ma, ma_pkg.safety.tcp_xyz_mm, ma_pkg.safety.tcp_rpy_rad, q_ma, ma_wsol, 0.1, &used_maw), PieperIkStatus::OK);
    EXPECT_TRUE(used_maw == IKSolverType::ANALYTICAL && ma_wsol.valid && ma_wsol.solution.valid);

    RobotKinConfig ur10e{};
    ur10e.name = "ur10e_sdk"; ur10e.num_joints = 6; ur10e.ik_solver = IKSolverType::AUTO; ur10e.wrist_type = WristType::OFFSET;
    ur10e.dh_table.convention = DHConvention::STANDARD_DH; ur10e.dh_table.num_joints = 6; ur10e.joints.resize(6);
    const std::array<DHParam, 6> udh{{{0.0, 0.5 * PI, 180.7, 0.0, 1.0, -PI, PI},
                                      {-612.7, 0.0, 0.0, 0.0, 1.0, -PI, PI},
                                      {-571.55, 0.0, 0.0, 0.0, 1.0, -2.7, 2.7},
                                      {0.0, 0.5 * PI, 174.15, 0.0, 1.0, -PI, PI},
                                      {0.0, -0.5 * PI, 119.85, 0.0, 1.0, -PI, PI},
                                      {0.0, 0.0, 116.55, 0.0, 1.0, -2.0 * PI, 2.0 * PI}}};
    for (std::size_t i = 0; i < 6; ++i) {
        ur10e.dh_table.params[i] = udh[i];
        ur10e.joints[i].is_revolute = true; ur10e.joints[i].dh = udh[i];
        ur10e.joints[i].min_limit = udh[i].q_min; ur10e.joints[i].max_limit = udh[i].q_max;
    }
    EXPECT_FALSE(ur10e.AnalyticalCompatible());
    EXPECT_EQ(SelectEffectiveIkSolver(ur10e), IKSolverType::NUMERICAL);

    const std::array<double, 6> q_seed{0.2, -1.2, 1.5, -1.8, -1.5, 0.3};
    const std::array<double, 3> tcp_xyz{0.0, 0.0, 120.0}, tcp_rpy{0.0, 0.0, 0.0};
    FkTransform tf_ur{}, tf_chk{};
    EXPECT_TRUE(ComputeForwardKinematics(ur10e, q_seed, tcp_xyz, tcp_rpy, tf_ur));
    PieperIkSolutionSet sset{}; WeldingPieperIkResult wsol{}; IKSolverType used_ur = IKSolverType::AUTO, used_urw = IKSolverType::AUTO;
    const std::array<double, 6> near_seed{0.23, -1.18, 1.48, -1.78, -1.52, 0.28};
    EXPECT_EQ(SolveRobotIk6(ur10e, tf_ur, tcp_xyz, tcp_rpy, sset, &near_seed, &used_ur), PieperIkStatus::OK);
    EXPECT_TRUE(used_ur == IKSolverType::NUMERICAL && sset.count >= 1u && sset.solutions[0].valid && sset.solutions[0].pos_residual_mm < 1e-3);
    EXPECT_TRUE(ComputeForwardKinematics(ur10e, sset.solutions[0].q, tcp_xyz, tcp_rpy, tf_chk));
    for (int k : {3, 7, 11}) EXPECT_NEAR(tf_chk[k], tf_ur[k], 1e-3);
    EXPECT_EQ(SolveWeldingRobotIk6(ur10e, tf_ur, tcp_xyz, tcp_rpy, near_seed, wsol, 0.1, &used_urw), PieperIkStatus::OK);
    EXPECT_TRUE(used_urw == IKSolverType::NUMERICAL && wsol.valid && wsol.solution.valid);

    auto sc_seam = pkg.safety;
    sc_seam.allow_seam_offset = true;
    robotcore::rt::RtCycle seam_cyc(sc_seam);
    const double dt_s = static_cast<double>(sc_seam.cycle_ns) * 1.0e-9;
    uint64_t now_ns = 1000000ULL; uint32_t seq = 0u;
    RtFeedbackV1 fb{};
    fb.header = {RT_MAGIC_V1, RT_ABI_VERSION_V1, sizeof(fb), 0};
    fb.status_flags = RT_STATUS_RUNNING; fb.safety.verdict = RT_VERDICT_ACCEPT;
    for (std::size_t i = 0; i < 6; ++i) fb.q[i] = kNonsingularQ[i];
    std::array<double, 6> prev_dqd{};
    for (int step = 0; step < 180; ++step) {
        now_ns += sc_seam.cycle_ns; ++seq; fb.seq = seq; fb.ts_ns = now_ns;
        RtCommandV1 cmd{};
        cmd.header = {RT_MAGIC_V1, RT_ABI_VERSION_V1, sizeof(cmd), 0};
        cmd.seq = seq; cmd.ts_ns = now_ns; cmd.opcode = RT_OP_SETPOINT; cmd.override_pct = 1.0f;
        for (std::size_t i = 0; i < 6; ++i) cmd.q[i] = kNonsingularQ[i];
        if (step < 20) { cmd.seam_offset_enabled = 1u; cmd.seam_offset[1] = 2.0f; cmd.seam_offset[2] = -1.5f; }
        const auto prep_ok = seam_cyc.Prepare(cmd, fb, now_ns);
        EXPECT_TRUE(prep_ok.publish && prep_ok.safety.verdict == RT_VERDICT_ACCEPT && prep_ok.command.seam_offset_enabled == 0u);
        if (step == 19) EXPECT_TRUE(seam_cyc.GetSeamState().active);
        for (std::size_t i = 0; i < 6; ++i) {
            const double dqd = seam_cyc.GetSeamState().active_dqd_rad_s[i];
            EXPECT_TRUE(std::fabs(dqd) <= 0.20 * sc_seam.qd_max[i] + 1e-12);
            EXPECT_TRUE(std::fabs(dqd - prev_dqd[i]) / dt_s <= 0.20 * sc_seam.qdd_max[i] + 1e-9);
            fb.q[i] = prep_ok.command.q[i]; fb.qd[i] = prep_ok.command.qd[i];
        }
        prev_dqd = seam_cyc.GetSeamState().active_dqd_rad_s;
    }
    EXPECT_FALSE(seam_cyc.GetSeamState().active);
    for (std::size_t i = 0; i < 6; ++i) {
        EXPECT_NEAR(seam_cyc.GetSeamState().active_dq_rad[i], 0.0, 1e-9);
        EXPECT_NEAR(fb.q[i], kNonsingularQ[i], 1e-6);
    }
    now_ns += sc_seam.cycle_ns; ++seq; fb.seq = seq; fb.ts_ns = now_ns;
    RtCommandV1 bad_cmd{};
    bad_cmd.header = {RT_MAGIC_V1, RT_ABI_VERSION_V1, sizeof(bad_cmd), 0};
    bad_cmd.seq = seq; bad_cmd.ts_ns = now_ns; bad_cmd.opcode = RT_OP_SETPOINT; bad_cmd.override_pct = 1.0f;
    for (std::size_t i = 0; i < 6; ++i) bad_cmd.q[i] = kNonsingularQ[i];
    bad_cmd.seam_offset_enabled = 1u; bad_cmd.seam_offset[2] = 6.0f;
    const auto prep_bad = seam_cyc.Prepare(bad_cmd, fb, now_ns);
    EXPECT_EQ(prep_bad.safety.verdict, RT_VERDICT_REJECT);
    EXPECT_EQ(prep_bad.safety.violation_code, RT_V_PROCESS);
}

void TestB16Wave5UrdfFkAnd7RobotSurface(const RobotPackage& pkg, const char* pkg8_path) {
    using namespace robotcore::kinematics;
    EXPECT_FALSE(pkg.urdf.configured);
    RobotPackage ma_pkg;
    EXPECT_TRUE(LoadRobotPackage(pkg8_path, ma_pkg).ok);

    auto verify_robot = [&](const RobotKinConfig& rcfg, const std::array<double, 3>& tcp_xyz,
                            const std::array<double, 3>& tcp_rpy, const std::array<double, 6>& q_test) {
        UrdfChain6Pod uchain{};
        EXPECT_TRUE(BuildCanonicalUrdfFromStandardDh6(rcfg, uchain));
        EXPECT_TRUE(IsValidUrdfChain6(uchain));
        FkTransform tf_dh{}, tf_urdf{};
        GeometricJacobian j_dh{}, j_urdf{};
        EXPECT_TRUE(ComputeForwardKinematics(rcfg, q_test, tcp_xyz, tcp_rpy, tf_dh));
        EXPECT_TRUE(ComputeUrdfForwardKinematics6(uchain, q_test, tcp_xyz, tcp_rpy, tf_urdf));
        EXPECT_TRUE(ComputeGeometricJacobian(rcfg, q_test, tcp_xyz, tcp_rpy, j_dh));
        EXPECT_TRUE(ComputeUrdfGeometricJacobian6(uchain, q_test, tcp_xyz, tcp_rpy, j_urdf));
        for (int i = 0; i < 16; ++i) EXPECT_NEAR(tf_urdf[i], tf_dh[i], (i % 4 == 3) ? 1e-6 : 1e-9);
        for (int i = 0; i < 36; ++i) EXPECT_NEAR(j_urdf[i], j_dh[i], 1e-7);
        UrdfDhParityReportPod rep{};
        EXPECT_TRUE(VerifyDhAgainstUrdf6(rcfg, uchain, tcp_xyz, tcp_rpy, rep));
        EXPECT_TRUE(rep.valid && rep.samples_checked >= 34u);
        EXPECT_TRUE(rep.max_pos_err_mm < 1e-2 && rep.max_ori_err_rad < 1e-4);

        auto bad_chain = uchain;
        bad_chain.joints[2].axis = {0.0, 0.0, -uchain.joints[2].axis[2]};
        UrdfDhParityReportPod bad_rep{};
        EXPECT_FALSE(VerifyDhAgainstUrdf6(rcfg, bad_chain, tcp_xyz, tcp_rpy, bad_rep));
        EXPECT_FALSE(bad_rep.valid);
    };

    verify_robot(pkg.kinematics, pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad, kNonsingularQ);
    verify_robot(ma_pkg.kinematics, ma_pkg.safety.tcp_xyz_mm, ma_pkg.safety.tcp_rpy_rad, {0.1, 0.35, -0.2, 0.05, 0.55, -0.1});

    RobotKinConfig ur10e{};
    ur10e.name = "ur10e_urdf_sdk"; ur10e.num_joints = 6; ur10e.ik_solver = IKSolverType::AUTO; ur10e.wrist_type = WristType::OFFSET;
    ur10e.dh_table.convention = DHConvention::STANDARD_DH; ur10e.dh_table.num_joints = 6; ur10e.joints.resize(6);
    const std::array<DHParam, 6> udh{{{0.0, 0.5 * PI, 180.7, 0.0, 1.0, -PI, PI},
                                      {-612.7, 0.0, 0.0, 0.0, 1.0, -PI, PI},
                                      {-571.55, 0.0, 0.0, 0.0, 1.0, -2.7, 2.7},
                                      {0.0, 0.5 * PI, 174.15, 0.0, 1.0, -PI, PI},
                                      {0.0, -0.5 * PI, 119.85, 0.0, 1.0, -PI, PI},
                                      {0.0, 0.0, 116.55, 0.0, 1.0, -2.0 * PI, 2.0 * PI}}};
    for (std::size_t i = 0; i < 6; ++i) {
        ur10e.dh_table.params[i] = udh[i];
        ur10e.joints[i].is_revolute = true; ur10e.joints[i].dh = udh[i];
        ur10e.joints[i].min_limit = udh[i].q_min; ur10e.joints[i].max_limit = udh[i].q_max;
    }
    verify_robot(ur10e, {0.0, 0.0, 120.0}, {0.0, 0.0, 0.0}, {0.2, -1.2, 1.5, -1.8, -1.5, 0.3});

    FkTransform fk_sent; fk_sent.fill(555.0);
    EXPECT_FALSE(ComputeUrdfForwardKinematics6(UrdfChain6Pod{}, kNonsingularQ, {}, {}, fk_sent));
    EXPECT_EQ(fk_sent[0], 555.0);
}

void TestB17Wave6RedundantQpAndZonesSurface(const char* pkg8_path) {
    using namespace robotcore::kinematics;
    using namespace robotcore::safety;
    RobotPackage pkg8;
    EXPECT_TRUE(LoadRobotPackage(pkg8_path, pkg8).ok);
    const auto pcfg = MakeDefaultD500PositionerConfig();
    const FkTransform id{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    const std::array<double, 8> q8{0.10, 0.35, -0.20, 0.05, 0.55, -0.10, 0.15, -0.25}, qd8{};
    RelativeJacobian6x8 j_rel{}; GravityJacobian2x8 j_grav{}; std::array<double, 2> g_err{};
    EXPECT_EQ(ComputeRelativeWorkcellJacobian8(pkg8.kinematics, pkg8.safety.tcp_xyz_mm, pkg8.safety.tcp_rpy_rad,
                                               pcfg, id, {q8[0], q8[1], q8[2], q8[3], q8[4], q8[5]}, q8[6], q8[7], j_rel),
              WorkcellQpStatus::OK);
    EXPECT_EQ(ComputeWorkcellGravityJacobian8(pcfg, {0.0, 0.0, 1.0}, {0.0, 0.0, -1.0}, q8[6], q8[7], j_grav, g_err),
              WorkcellQpStatus::OK);
    WorkcellQpLimits8Pod lim{};
    for (std::size_t i = 0; i < 8; ++i) {
        lim.q_min_rad[i] = pkg8.safety.q_min[i]; lim.q_max_rad[i] = pkg8.safety.q_max[i];
        lim.qd_max_rad_s[i] = pkg8.safety.qd_max[i]; lim.qdd_max_rad_s2[i] = pkg8.safety.qdd_max[i];
    }
    WorkcellQpSolutionPod qsol{}, qbad{};
    EXPECT_EQ(SolveRedundantWorkcellQp8(j_rel, j_grav, {80.0, -25.0, 10.0, 0.1, -0.05, 0.15}, g_err, q8, qd8, lim, {}, qsol),
              WorkcellQpStatus::OK);
    EXPECT_EQ(qsol.feasible, 1u);
    for (std::size_t i = 0; i < 8; ++i) {
        EXPECT_TRUE(std::fabs(qsol.dq_rad_s[i]) <= lim.qd_max_rad_s[i] + 1e-9);
        EXPECT_TRUE(qsol.next_q_rad[i] >= lim.q_min_rad[i] - 1e-9 && qsol.next_q_rad[i] <= lim.q_max_rad[i] + 1e-9);
    }
    auto nan_twist = std::array<double, 6>{std::numeric_limits<double>::quiet_NaN(), 0, 0, 0, 0, 0};
    EXPECT_EQ(SolveRedundantWorkcellQp8(j_rel, j_grav, nan_twist, g_err, q8, qd8, lim, {}, qbad), WorkcellQpStatus::INVALID_INPUT);

    FkTransform arm_fk{}, wp_fk{};
    EXPECT_TRUE(ComputeForwardKinematics(pkg8.kinematics, {q8[0], q8[1], q8[2], q8[3], q8[4], q8[5]},
                                         pkg8.safety.tcp_xyz_mm, pkg8.safety.tcp_rpy_rad, arm_fk));
    EXPECT_EQ(TransformRobotBasePoseToWorkpiece(pcfg, id, arm_fk, q8[6], q8[7], wp_fk), PositionerStatus::OK);
    LockedTcpStepResultPod lstep{};
    WorkcellQpConfigPod lcfg{}; lcfg.dt_s = 0.02;
    EXPECT_EQ(SolvePositionerLockedTcpStep8(pkg8.kinematics, pkg8.safety.tcp_xyz_mm, pkg8.safety.tcp_rpy_rad,
                                            pcfg, id, wp_fk, q8, qd8, 0.008, -0.006, lim, lcfg, lstep),
              WorkcellQpStatus::OK);
    EXPECT_TRUE(lstep.valid && lstep.tcp_pos_err_mm <= 0.05 && lstep.tcp_ori_err_rad <= 1.0e-3);

    WorkspaceZoneSetPod zones{};
    zones.cartesian_count = 2u;
    zones.cartesian[0] = {1u, ZoneMode::INSIDE_STOP, true, {}, {arm_fk[3] + 600.0, arm_fk[7], arm_fk[11]}, {0, 0, 0}, {-50, -50, -50}, {50, 50, 50}};
    zones.cartesian[1] = {2u, ZoneMode::INSIDE_PERMITTED, true, {}, {0.0, 0.0, 0.0}, {0, 0, 0}, {-3500, -3500, -1500}, {3500, 3500, 3500}};
    zones.axis_count = 1u;
    zones.axis[0] = {3u, ZoneMode::OUTSIDE_STOP, 0x00FFu, {}, {-4, -4, -4, -4, -4, -4, -4, -4, 0, 0, 0}, {4, 4, 4, 4, 4, 4, 4, 4, 0, 0, 0}};
    EXPECT_TRUE(IsValidWorkspaceZoneSet(pkg8.safety, zones));
    std::array<double, 11> q11{q8[0], q8[1], q8[2], q8[3], q8[4], q8[5], q8[6], q8[7], 0.0, 0.0, 0.0};
    EXPECT_EQ(EvaluateWorkspaceZones(pkg8.safety, zones, q11).verdict, ZoneVerdict::CLEAR);
    auto hit_zones = zones;
    hit_zones.cartesian[0].origin_xyz_mm = {arm_fk[3], arm_fk[7], arm_fk[11]};
    const auto hit_rep = EvaluateWorkspaceZones(pkg8.safety, hit_zones, q11);
    EXPECT_EQ(hit_rep.verdict, ZoneVerdict::CARTESIAN_ZONE_VIOLATION);
    EXPECT_EQ(hit_rep.violated_zone_id, 1u);
    auto bad_q11 = q11; bad_q11[9] = 0.01;
    EXPECT_EQ(EvaluateWorkspaceZones(pkg8.safety, zones, bad_q11).verdict, ZoneVerdict::INVALID_INPUT);
}

void TestB18Wave7SplinePayloadTimingSurface() {
    using namespace robotcore::safety;
    using namespace robotcore::trajectory;
    CartesianSplineRequest sreq{}; sreq.knot_count = 5;
    for (uint8_t k = 0; k < 5; ++k) {
        const double th = 0.25 * k;
        sreq.knots[k] = {{350.0 + 40.0 * k, 35.0 * std::sin(th), 200.0 + 15.0 * std::cos(th)},
                         {std::cos(0.5 * th), 0.0, 0.0, std::sin(0.5 * th)}};
    }
    sreq.limits = {0.0, 0.0, 150.0, 600.0, 4000.0}; sreq.max_centripetal_acc_mm_s2 = 120.0;
    CartesianSplinePlan splan{};
    EXPECT_EQ(PlanCartesianSpline(sreq, splan), CartesianInterpStatus::OK);
    EXPECT_TRUE(splan.valid && splan.segment_count == 4u && splan.total_arc_length_mm > 150.0);
    CartesianPose spose{}; CartesianSample ssmp{};
    EXPECT_EQ(EvaluateCartesianSplineAtArc(splan, 0.5 * splan.total_arc_length_mm, spose), SampleStatus::OK);
    EXPECT_EQ(SampleCartesianSpline(splan, 0.5 * splan.profile.total_duration, ssmp), SampleStatus::OK);
    auto bad_plan = splan; bad_plan.lut_count = 999u;
    EXPECT_EQ(SampleCartesianSpline(bad_plan, 0.1, ssmp), SampleStatus::INVALID_PLAN);

    const RatedPayloadEnvelopePod env{10.0, 18.0, 35.0, 35.0, 0.80, 0.25};
    const auto ok_pl = EvaluateToolPayloadEnvelope(env, {8.0, {0.0, 0.0, 250.0}, {0.02, 0.02, 0.02}, true, {}});
    EXPECT_EQ(ok_pl.verdict, PayloadVerdict::VALID);
    EXPECT_TRUE(ok_pl.velocity_scale >= 0.25 && ok_pl.velocity_scale <= 1.0);
    EXPECT_EQ(EvaluateToolPayloadEnvelope(env, {8.0, {250.0, 0.0, 0.0}, {0.02, 0.02, 0.02}, true, {}}).verdict, PayloadVerdict::MOMENT_OVERLOAD);
    EXPECT_EQ(EvaluateToolPayloadEnvelope(env, {4.0, {0.0, 0.0, 50.0}, {0.02, 0.02, 0.10}, true, {}}).verdict, PayloadVerdict::NONPHYSICAL_INERTIA);

    RtCycleTimingWindowPod win{}; RtCycleTimingStatsPod st{}; bool ov = false;
    EXPECT_TRUE(InitCycleTimingWindow(win, 1000000ULL));
    EXPECT_EQ(AdvancePhaseLockedDeadlineNs(10000000ULL, 1000000ULL, 10400000ULL, ov), 11000000ULL);
    EXPECT_FALSE(ov);
    for (uint32_t i = 0; i < 64u; ++i) EXPECT_TRUE(RecordCycleTimingNs(win, 1002000ULL, 12000ULL, false));
    EXPECT_TRUE(ComputeCycleTimingStats(win, st));
    EXPECT_TRUE(st.valid && st.sample_count == 64u && st.overrun_cycles == 0ULL);
}

void TestB19Wave8JointSplineAndRtQualSurface(const char* yaml_8axis) {
    robotcore::config::RobotPackage pkg8;
    EXPECT_TRUE(robotcore::config::LoadRobotPackage(yaml_8axis, pkg8).ok);
    robotcore::trajectory::JointMotionLimitsN lim8{};
    EXPECT_EQ(robotcore::trajectory::BuildJointMotionLimitsN(pkg8.safety, pkg8.motion.all_max_jerk_rad_s3, lim8),
              robotcore::trajectory::LimitsStatus::OK);
    robotcore::trajectory::JointSplineRequestN jreq{};
    jreq.num_joints = 8; jreq.knot_count = 4; jreq.external_axis_ignore_mask = 0x02u;
    jreq.q_knots_rad[0] = {0.0, -0.3, 0.2, 0.0, 0.1, 0.0, 0.05, -0.25, 0, 0, 0};
    jreq.q_knots_rad[1] = {0.2, -0.1, 0.4, 0.1, 0.2, -0.1, 0.20, 0.40, 0, 0, 0};
    jreq.q_knots_rad[2] = {0.5, 0.1, 0.3, -0.1, 0.3, -0.2, 0.35, 0.70, 0, 0, 0};
    jreq.q_knots_rad[3] = {0.7, 0.2, 0.1, -0.2, 0.1, -0.3, 0.50, -0.60, 0, 0, 0};
    jreq.use_time_blocks = true; jreq.segment_time_block_s = {0.5, 0.6, 0.5};
    robotcore::trajectory::JointSplinePlanN jplan{};
    EXPECT_EQ(robotcore::trajectory::PlanJointSplineN(lim8, jreq, jplan), robotcore::trajectory::JointSplineStatus::OK);
    EXPECT_TRUE(jplan.valid && jplan.total_duration_s >= 1.6 - 1.0e-9);
    std::array<double, 11> q_mid{}; robotcore::trajectory::JointPtpNSample jsmp{};
    EXPECT_EQ(robotcore::trajectory::EvaluateJointSplineAtParamN(jplan, 0.5 * jplan.total_param_u, q_mid), robotcore::trajectory::SampleStatus::OK);
    EXPECT_EQ(robotcore::trajectory::SampleJointSplineN(jplan, 0.5 * jplan.total_duration_s, jsmp), robotcore::trajectory::SampleStatus::OK);
    EXPECT_EQ(jsmp.q[7], -0.25);
    robotcore::trajectory::PathMaintainingBrakeStateN brk{};
    EXPECT_EQ(robotcore::trajectory::InitPathMaintainingBrakeN(jplan, 0.4 * jplan.total_duration_s, brk), robotcore::trajectory::SampleStatus::OK);
    for (int k = 0; k < 2000 && !brk.standstill_reached; ++k) {
        EXPECT_EQ(robotcore::trajectory::StepPathMaintainingBrakeN(jplan, brk, jsmp), robotcore::trajectory::SampleStatus::OK);
    }
    EXPECT_TRUE(brk.standstill_reached);

    const auto san = robotcore::rt::SanitizeRtLoopConfig({2048, 99, 4096u, true, {}});
    EXPECT_EQ(san.sched_fifo_priority, 90);
    int64_t sec = 0, nsec = 0;
    EXPECT_TRUE(robotcore::rt::SplitAbsMonotonicNs(1000000500ULL, sec, nsec) && sec == 1 && nsec == 500);
    const auto plat = robotcore::rt::ActivateCurrentThreadRt(san);
    robotcore::safety::RtCycleTimingStatsPod st{1000000ULL, 60000ULL, 0ULL, 998000ULL, 1000000ULL, 1002000ULL,
                                                1005000ULL, 1010000ULL, 1020000ULL, 5000ULL, 20000ULL, 15000ULL, 30000ULL, 512u, true, {}};
    const auto vd = robotcore::rt::EvaluateRtQualificationGate(plat, st, {});
    EXPECT_TRUE(vd.timing_tier_passed);
#ifdef _WIN32
    EXPECT_FALSE(vd.hard_rt_qualified);
#endif
}

void TestB20NdofMixedUnitsAndShieldSurface() {
    using namespace robotcore;
    static_assert(sizeof(safety::SafetyConfig) == 792);
    static_assert(sizeof(RtCommandV1) == 256 && sizeof(RtFeedbackV1) == 320);

    kinematics::UrdfChain11Pod ppprr{};
    ppprr.arm_dof = 5; ppprr.ext_dof = 0; ppprr.configured = 1;
    ppprr.family = kinematics::KinematicFamily::GANTRY_CARTESIAN_3_TO_5;
    ppprr.task_mask = kinematics::TaskSpaceMask::XYZ_TOOL_AXIS_5DOF;
    ppprr.joints[0] = {{0, 0, 0}, {0, 0, 0}, {1, 0, 0}, 1.0, -0.5, 3.0, kinematics::JointKind::PRISMATIC, {}};
    ppprr.joints[1] = {{0, 0, 0}, {0, 0, 0}, {0, 1, 0}, 1.0, -0.5, 2.0, kinematics::JointKind::PRISMATIC, {}};
    ppprr.joints[2] = {{0, 0, 0}, {0, 0, 0}, {0, 0, 1}, 1.0, -1.0, 0.5, kinematics::JointKind::PRISMATIC, {}};
    ppprr.joints[3] = {{0, 0, 0}, {0, 0, 0}, {1, 0, 0}, 1.0, -1.5, 1.5, kinematics::JointKind::REVOLUTE, {}};
    ppprr.joints[4] = {{0, 0, 0}, {0, 0, 0}, {0, 1, 0}, 1.0, -1.5, 1.5, kinematics::JointKind::REVOLUTE, {}};
    ppprr.flange_xyz_mm = {0, 0, -100.0}; ppprr.flange_rpy_rad = {kinematics::PI, 0.0, 0.0};

    const std::array<double, 11> q5{0.8, 0.4, -0.2, 0.1, -0.1};
    kinematics::FkTransform tf5{}; double sig5 = 0.0; kinematics::NdofIkSolutionSetPod ik5{};
    EXPECT_EQ(kinematics::ComputeNdofHomogeneousTaskSigmaMin(ppprr, q5, {0, 0, 120}, {0, 0, 0}, 1000.0, sig5, &tf5),
              kinematics::NdofStatus::OK);
    EXPECT_TRUE(sig5 > 0.05);
    EXPECT_EQ(kinematics::SolveNdofArmIk(ppprr, tf5, {0, 0, 120}, {0, 0, 0}, {}, ik5), kinematics::NdofStatus::OK);
    EXPECT_TRUE(ik5.count >= 1u && ik5.solutions[0].pos_residual_mm < 1e-3);

    safety::SafetyConfig sc5{};
    sc5.num_joints = 5; sc5.cycle_ns = 1000000ULL; sc5.stale_feedback_ns = 5000000ULL; sc5.stale_command_ns = 2000000ULL;
    sc5.strictness = safety::Strictness::HARD_REJECT;
    sc5.check_velocity = sc5.check_acceleration = sc5.check_cartesian = sc5.check_singularity = sc5.check_process = true;
    sc5.kinematics_configured = true; sc5.allow_seam_offset = true;
    for (int i = 0; i < 5; ++i) {
        sc5.q_min[static_cast<std::size_t>(i)] = ppprr.joints[static_cast<std::size_t>(i)].q_min;
        sc5.q_max[static_cast<std::size_t>(i)] = ppprr.joints[static_cast<std::size_t>(i)].q_max;
        sc5.qd_max[static_cast<std::size_t>(i)] = (i < 3) ? 1.5 : 3.0;
        sc5.qdd_max[static_cast<std::size_t>(i)] = (i < 3) ? 6.0 : 15.0;
    }
    sc5.tcp_xyz_mm = {0, 0, 120}; sc5.workspace_x_min = -1000; sc5.workspace_x_max = 4000;
    sc5.workspace_y_min = -1000; sc5.workspace_y_max = 3000; sc5.workspace_z_min = -1500; sc5.workspace_z_max = 2500;
    sc5.sigma_min_threshold = 0.02; sc5.jacobian_linear_scale_mm = 1000.0;
    sc5.torch_angle_max_deg = 70.0; sc5.travel_speed_max_mm_s = 2500.0; sc5.wire_feed_max_mm_min = 18000.0;
    sc5.work_normal = {0.0, 0.0, -1.0};

    const auto m5 = safety::BuildSafetyKinematicsModel(ppprr);
    safety::SafetyInput in{};
    in.current_q = q5; in.target_q = q5; in.timestamp_ns = in.last_feedback_ns = in.command_ts_ns = 10000000ULL;
    in.estop_active = false; in.wire_feed_mm_min = 4000.0;
    EXPECT_EQ(safety::SafetyShield(sc5, m5).Verify(in).verdict, safety::Verdict::ACCEPT);
    auto m5_6d = m5; m5_6d.task_mask = kinematics::TaskSpaceMask::SE3_6DOF;
    EXPECT_EQ(safety::SafetyShield(sc5, m5_6d).Verify(in).primary_violation, safety::ViolationCode::SINGULARITY);

    std::array<double, 11> dq_seam{};
    const float huge[6] = {50.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
    EXPECT_TRUE(rt::RtSeamCorrector::ComputeDesiredSeamJointOffsetNdof(sc5, m5, q5, huge, dq_seam));
    EXPECT_TRUE(std::abs(dq_seam[0] - rt::kMaxSeamJointOffsetM) < 1e-12);
}

void TestV6U4aRuckigAndDynamicLimitsSurface(const RobotPackage& pkg, const char* legacy_no_jerk_path) {
    using namespace robotcore::safety;
    using namespace robotcore::trajectory;
    static_assert(sizeof(SafetyConfig) == 792);
    static_assert(alignof(VlaRuckigAdapter) == 64 && sizeof(VlaRuckigAdapter) <= 49152u);

    SafetyDynamicLimitsPod dyn{};
    EXPECT_EQ(BuildSafetyDynamicLimits(pkg, dyn, 1.15), DynamicLimitsStatus::OK);
    EXPECT_TRUE(IsValidSafetyDynamicLimits(pkg.safety, dyn));
    EXPECT_EQ(dyn.num_joints, 6);

    RobotPackage legacy;
    EXPECT_TRUE(LoadRobotPackage(legacy_no_jerk_path, legacy).ok);
    SafetyDynamicLimitsPod dyn_sent = dyn;
    EXPECT_EQ(BuildSafetyDynamicLimits(legacy, dyn_sent, 1.0), DynamicLimitsStatus::MISSING_JERK_LIMITS);
    EXPECT_EQ(dyn_sent.num_joints, 6);

    double d0 = 0.0, d_pre = 0.0;
    EXPECT_TRUE(ComputeJerkLimitedStoppingDistance(1.0, 0.0, 4.0, 20.0, 1.0, d0));
    EXPECT_TRUE(ComputeJerkLimitedStoppingDistance(1.0, 2.0, 4.0, 20.0, 1.0, d_pre));
    EXPECT_TRUE(d_pre > d0 && d0 > 0.0);

    const double af_clamped = ClampTargetAccelerationTwoSided(10.0, 2.0, -2.0, 2.0, 10.0, 40.0);
    EXPECT_EQ(af_clamped, 0.0);

    VlaRuckigAdapter adapter;
    std::array<double, MAX_JOINTS> q0{};
    for (int i = 0; i < 6; ++i) q0[static_cast<std::size_t>(i)] = kNonsingularQ[static_cast<std::size_t>(i)];
    EXPECT_EQ(adapter.Configure(pkg.safety, dyn, q0), VlaRuckigStatus::OK);
    EXPECT_TRUE(adapter.IsConfigured() && adapter.ActiveJoints() == 6);

    VlaChunkPacketV1 pkt{};
    pkt.meta.header = {VLA_MAGIC_V1, VLA_ABI_VERSION_V1, static_cast<uint32_t>(sizeof(pkt)), 0u};
    pkt.meta.session_epoch = 1ULL; pkt.meta.chunk_id = 1ULL;
    pkt.meta.t_obs_ns = 1000000000ULL; pkt.meta.t_publish_ns = 1000000000ULL;
    pkt.meta.lease_expiry_ns = 1200000000ULL; pkt.meta.action_dt_ns = 20000000u;
    pkt.meta.horizon = 4u; pkt.meta.execute_horizon_s = 2u; pkt.meta.est_delay_d = 1u;
    pkt.meta.active_joints = 6u; pkt.meta.coord_mode = VLA_COORD_JOINT_POS; pkt.meta.authority_pct = 20u;
    for (uint16_t k = 0; k < 4u; ++k) {
        for (int j = 0; j < 6; ++j) pkt.wp[k].q[j] = q0[static_cast<std::size_t>(j)] + 0.005 * static_cast<double>(k);
    }
    VlaRuckigStepOutputPod out{};
    EXPECT_EQ(adapter.StepFromChunk(pkt, 1000000000ULL, out), VlaRuckigStatus::OK);
    EXPECT_EQ(out.mode, VlaRuckigMode::TRACKING);
    EXPECT_EQ(out.target_waypoint_idx, 1u);
    EXPECT_EQ(out.new_calculation, 1u);

    VlaRuckigStepOutputPod stop_out{};
    VlaRuckigStatus st = VlaRuckigStatus::STOP2_ACTIVE;
    for (int step = 0; step < 500 && st != VlaRuckigStatus::STOP2_STANDSTILL; ++step) {
        st = adapter.StepStop2(stop_out);
        EXPECT_TRUE(st == VlaRuckigStatus::STOP2_ACTIVE || st == VlaRuckigStatus::STOP2_STANDSTILL);
    }
    EXPECT_EQ(st, VlaRuckigStatus::STOP2_STANDSTILL);
    EXPECT_EQ(adapter.SyncFromFeedback(q0, {}, {}), VlaRuckigStatus::OK);
}

void TestV6U4bFdccAdmittanceAndRollbackSurface(const RobotPackage& pkg) {
    using namespace robotcore::rt;
    static_assert(sizeof(RtRollbackEventPod) == 376u);
    static_assert(alignof(FdccAdmittance) == 64u && sizeof(FdccAdmittance) == kFdccStorageBytes);

    FdccStabilityQueryPod sq{};
    sq.k_env_n_per_m = 100000.0; sq.delay_ticks = 3u; sq.c_d_factor = 2.0; sq.j_tn_norm_sq = 2.0;
    FdccStableParamsPod sp{};
    EXPECT_TRUE(ComputeStableFdccParams(sq, sp));
    EXPECT_TRUE(sp.d_v_min_ns_per_m > 0.0 && sp.m_v_max_kg > 0.0 && sp.d_q_min_si > sp.d_v_min_ns_per_m && sp.max_safe_approach_vel_mps > 0.0);

    FdccConfigPod fcfg{};
    fcfg.d_virt_nsm_nmsrad = {sp.d_v_min_ns_per_m, sp.d_v_min_ns_per_m, sp.d_v_min_ns_per_m, 40.0, 40.0, 40.0};
    fcfg.m_virt_kg_kgm2 = {std::min(0.5, sp.m_v_max_kg), std::min(0.5, sp.m_v_max_kg), std::min(0.5, sp.m_v_max_kg), 0.05, 0.05, 0.05};
    fcfg.d_joint_si.fill(sp.d_q_min_si);
    fcfg.h_joint_si.fill(std::min(0.5, sp.h_q_max_si));
    fcfg.rollback_resets_deviation = 1u;

    FdccAdmittance fdcc;
    std::array<double, robotcore::safety::MAX_JOINTS> q0{};
    for (int i = 0; i < 6; ++i) q0[static_cast<std::size_t>(i)] = kNonsingularQ[static_cast<std::size_t>(i)];
    EXPECT_EQ(fdcc.Configure(pkg.safety, fcfg, q0), FdccStatus::OK);
    EXPECT_TRUE(fdcc.IsConfigured());

    FtWrenchFeedbackV1 ft{};
    ft.header = {FT_MAGIC_V1, VLA_ABI_VERSION_V1, sizeof(ft), 0u};
    ft.seq = 1u; ft.ts_ns = 10000000ULL; ft.status_flags = FT_STATUS_VALID;
    ft.wrench_tcp_comp_n_nm[2] = 25.0; ft.wrench_sensor_n_nm[2] = 25.0;
    FdccCartesianInputPod cin{};
    FdccCartesianOutputPod cout{};
    EXPECT_EQ(fdcc.StepCartesian(cin, ft, 10000000ULL, cout), FdccStatus::OK);
    EXPECT_TRUE(cout.delta_xd_mps_rads[2] >= 0.0 && std::abs(cout.xd_cmd_qp_mmps_rads[2] - 1000.0 * cout.xd_cmd_mps_rads[2]) <= 1e-12);

    FdccAdmittance fdcc_j;
    EXPECT_EQ(fdcc_j.Configure(pkg.safety, fcfg, q0), FdccStatus::OK);
    FdccJointInputPod jin{};
    jin.q_nom = q0; jin.jac_raw_6x11[22] = 1000.0; jin.force_axis_mask = 0x04u;
    FdccJointOutputPod jout{};
    EXPECT_EQ(fdcc_j.StepJoint(jin, ft, 10000000ULL, jout), FdccStatus::OK);
    EXPECT_TRUE(jout.delta_qd[0] > 0.0);

    auto sc_mix = pkg.safety; sc_mix.strictness = robotcore::safety::Strictness::MIXED;
    RtCycle cyc(sc_mix);
    int rb_calls = 0;
    struct Bridge { FdccAdmittance* f; int* n; } br{&fdcc_j, &rb_calls};
    auto hook = [](void* ctx, const RtRollbackEventPod& ev) noexcept {
        auto* b = static_cast<Bridge*>(ctx);
        ++(*b->n);
        const auto& sq = (ev.publish != 0u && ev.hard_halt == 0u) ? ev.clamped_q : ev.ref_q;
        const auto& sqd = (ev.publish != 0u && ev.hard_halt == 0u) ? ev.clamped_qd : ev.ref_qd;
        b->f->Rollback(sq, sqd, ev.fb_valid, ev.hard_halt);
    };
    EXPECT_TRUE(cyc.RegisterRollbackHook(hook, &br));
    const double t_before = fdcc_j.TankEnergyJ();
    auto cmd = MakeValidCommand(kNonsingularQ, 1u, 10000000ULL);
    cmd.q[0] += 0.5;
    const auto prep = cyc.Prepare(cmd, MakeValidFeedback(kNonsingularQ, 1u, 10000000ULL, RT_STATUS_RUNNING), 10000000ULL);
    EXPECT_EQ(prep.safety.verdict, RT_VERDICT_CLAMP);
    EXPECT_EQ(rb_calls, 1);
    EXPECT_TRUE(fdcc_j.TankEnergyJ() <= t_before);
    EXPECT_EQ(fdcc_j.StateSnapshot().rollback_count, 1u);
}

void TestV6U5aSafetyShieldV2AndRtCycleV2Surface(const RobotPackage& pkg) {
    using namespace robotcore::safety;
    using namespace robotcore::rt;
    static_assert(sizeof(SafetyConfig) == 792u);
    static_assert(sizeof(SafetyV2PolicyPod) == 8u && sizeof(SafetyV2DiagnosticsPod) == 120u);
    static_assert(std::is_trivially_copyable_v<SafetyShield>);
    static_assert(sizeof(RtRollbackEventPod) == 376u);

    auto sc = pkg.safety;
    sc.strictness = Strictness::MIXED;
    sc.check_cartesian = sc.check_singularity = sc.check_process = false;
    SafetyDynamicLimitsPod dyn{};
    EXPECT_EQ(BuildSafetyDynamicLimits(pkg, dyn, 1.1), DynamicLimitsStatus::OK);

    FkTransform tf_ns{};
    EXPECT_TRUE(ComputeForwardKinematics(pkg.kinematics, kNonsingularQ, sc.tcp_xyz_mm, sc.tcp_rpy_rad, tf_ns));
    WorkspaceZoneSetPod zones{};
    zones.cartesian_count = 1u;
    zones.cartesian[0] = {7u, ZoneMode::INSIDE_STOP, true, {}, {tf_ns[3] + 500.0, tf_ns[7], tf_ns[11]}, {0, 0, 0}, {-40, -40, -40}, {40, 40, 40}};

    SafetyShield shield(sc);
    EXPECT_TRUE(shield.UpdateDynamicLimits(dyn));
    EXPECT_TRUE(shield.UpdateWorkspaceZones(zones));
    SafetyV2PolicyPod pol{};
    pol.enforce_jerk = 1u; pol.enforce_braking_envelope = 1u; pol.enforce_workspace_zones = 1u;
    EXPECT_TRUE(shield.UpdateV2Policy(pol));
    EXPECT_EQ(shield.GetV2Policy().enforce_jerk, 1u);

    SafetyInputV2 in{};
    in.base.estop_active = false;
    in.base.timestamp_ns = in.base.last_feedback_ns = in.base.command_ts_ns = 10000000ULL;
    for (std::size_t i = 0; i < 6; ++i) in.base.current_q[i] = in.base.target_q[i] = kNonsingularQ[i];
    in.has_current_qdd = 1u;
    SafetyV2DiagnosticsPod diag{};
    const auto v_ok = shield.Verify(in, &diag);
    EXPECT_EQ(v_ok.verdict, Verdict::ACCEPT);
    EXPECT_EQ(diag.reason, SafetyV2Reason::NONE);
    EXPECT_EQ(diag.v2_checks_executed, uint8_t{0x07u});
    EXPECT_EQ(diag.active_zones_checked, 1u);

    // v1 Verify(SafetyInput) MUST delegate to v2 (0 bypass -> MISSING_CURRENT_QDD).
    const auto v_nobypass = shield.Verify(in.base);
    EXPECT_EQ(v_nobypass.verdict, Verdict::REJECT);
    EXPECT_EQ(v_nobypass.primary_violation, ViolationCode::INVALID_INPUT);

    // Zone violation always REJECT even in MIXED/SOFT_CLAMP, independent of geometryEnabled(c).
    auto hit_zones = zones;
    hit_zones.cartesian[0].origin_xyz_mm = {tf_ns[3], tf_ns[7], tf_ns[11]};
    EXPECT_TRUE(shield.UpdateWorkspaceZones(hit_zones));
    const auto v_zone = shield.Verify(in, &diag);
    EXPECT_EQ(v_zone.verdict, Verdict::REJECT);
    EXPECT_EQ(v_zone.primary_violation, ViolationCode::CARTESIAN_LIMIT);
    EXPECT_EQ(diag.reason, SafetyV2Reason::CARTESIAN_ZONE);
    EXPECT_EQ(diag.violated_zone_id, 7u);

    // RtCycle v2 secant acceleration tracking smoke:
    RtCycle cyc(sc);
    EXPECT_TRUE(cyc.UpdateDynamicLimits(dyn));
    EXPECT_TRUE(cyc.UpdateWorkspaceZones(zones));
    EXPECT_TRUE(cyc.UpdateV2Policy(pol));
    auto cmd = MakeValidCommand(kNonsingularQ, 1u, 10000000ULL);
    cmd.q[0] += 1.0e-6;  // v=1e-3 <= qd_max, a=1.0 <= qdd_max, j=1000 > j_max -> pure JERK_LIMIT clamp in MIXED
    const auto prep = cyc.Prepare(cmd, MakeValidFeedback(kNonsingularQ, 1u, 10000000ULL, RT_STATUS_RUNNING), 10000000ULL);
    EXPECT_TRUE(prep.publish);
    EXPECT_EQ(prep.safety.verdict, RT_VERDICT_CLAMP);
    EXPECT_EQ(prep.safety.violation_code, RT_V_ACCELERATION);
    EXPECT_EQ(cyc.GetLastV2Diagnostics().reason, SafetyV2Reason::JERK_LIMIT);
    EXPECT_TRUE(cyc.HasAppliedAcceleration());
    EXPECT_TRUE(std::abs(cyc.GetLastAppliedAcceleration()[0]) <= dyn.j_max[0] * 0.001 + 1e-12);
}

void TestV6U5bNdofCbfQp11Surface(const RobotPackage& pkg) {
    using namespace robotcore::kinematics;
    using namespace robotcore::safety;
    static_assert(sizeof(CbfCollisionSpherePairPod) == 72u && sizeof(NdofCbfConfigPod) == 272u &&
                  sizeof(NdofCbfInputPod) == 1616u && sizeof(NdofCbfSolutionPod) == 312u);
    UrdfChain11Pod ch{};
    EXPECT_TRUE(BuildUrdfChain11FromStandardDh6(pkg.kinematics, ch));
    NdofQpLimitsPod lim{}; lim.num_joints = 6; lim.enforce_acceleration = true;
    for (std::size_t i = 0; i < 6u; ++i) {
        lim.q_min[i] = pkg.safety.q_min[i]; lim.q_max[i] = pkg.safety.q_max[i];
        lim.qd_max[i] = pkg.safety.qd_max[i]; lim.qdd_max[i] = pkg.safety.qdd_max[i];
    }
    SafetyDynamicLimitsPod dyn{};
    EXPECT_EQ(BuildSafetyDynamicLimits(pkg, dyn, 1.1), DynamicLimitsStatus::OK);
    NdofCbfConfigPod cfg{};
    EXPECT_TRUE(IsValidNdofCbfConfig(ch, lim, dyn, cfg));
    EXPECT_EQ(std::string(ToString(NdofCbfStatus::OK)), std::string("OK"));
    EXPECT_EQ(std::string(ToString(CbfBackupReason::DEGENERATE_BARRIER)), std::string("DEGENERATE_BARRIER"));

    NdofCbfInputPod in{};
    for (std::size_t i = 0; i < 6u; ++i) { in.current_q[i] = kNonsingularQ[i]; in.nominal_qd[i] = 0.01; }
    in.tcp_xyz_mm = pkg.safety.tcp_xyz_mm; in.tcp_rpy_rad = pkg.safety.tcp_rpy_rad;
    in.has_current_qdd = 1u; in.adaptive_margin_mm = 5.0;
    NdofCbfSolutionPod sol{};
    EXPECT_EQ(SolveNdofCbfQp11(ch, lim, dyn, cfg, in, sol, nullptr), NdofCbfStatus::OK);
    EXPECT_EQ(sol.backup_active, 0u);
    EXPECT_TRUE(sol.manipulability_mu > cfg.mu_min);
    EXPECT_NEAR(sol.effective_margin_mm, 5.0, 1e-12);

    // Degenerate collision sphere triggers BACKUP_BRAKING fail-closed.
    FkTransform tf_ns{};
    EXPECT_TRUE(ComputeNdofArmFk(ch, in.current_q, in.tcp_xyz_mm, in.tcp_rpy_rad, tf_ns) == NdofStatus::OK);
    in.collision_pair_count = 1u;
    in.collision_pairs[0].anchor_a = CbfAnchorKind::TCP;
    in.collision_pairs[0].anchor_b = CbfAnchorKind::WORLD_STATIC;
    in.collision_pairs[0].offset_b_mm = {tf_ns[3], tf_ns[7], tf_ns[11]};
    in.collision_pairs[0].radius_a_mm = 20.0; in.collision_pairs[0].radius_b_mm = 20.0;
    in.collision_pairs[0].enabled = 1u;
    EXPECT_EQ(SolveNdofCbfQp11(ch, lim, dyn, cfg, in, sol, nullptr), NdofCbfStatus::BACKUP_BRAKING);
    EXPECT_EQ(sol.backup_active, 1u);
    EXPECT_EQ(sol.backup_reason, CbfBackupReason::DEGENERATE_BARRIER);
}

}  // namespace

int main(int argc, char** argv) {
    if (argc != 5) {
        std::fprintf(stderr, "Usage: %s <valid_yaml> <invalid_yaml> <legacy_no_jerk_yaml> <8axis_yaml>\n", argv[0]);
        return 2;
    }

    RobotPackage pkg;
    TestConfigLoader(argv[1], argv[2], pkg);
    if (g_failures == 0) {
        TestFkAndJacobian(pkg);
        TestRtCycleAndShield(pkg);
        TestE1IkTrajectoryAndClosedLoop(pkg, argv[3]);
        TestB12Wave1Surface(pkg);
        TestB13Wave2Surface(pkg);
        TestB14Wave3ExtAxisRtcpSurface(argv[4]);
        TestB15Wave4NumIkAndRtSeamSurface(pkg, argv[4]);
        TestB16Wave5UrdfFkAnd7RobotSurface(pkg, argv[4]);
        TestB17Wave6RedundantQpAndZonesSurface(argv[4]);
        TestB18Wave7SplinePayloadTimingSurface();
        TestB19Wave8JointSplineAndRtQualSurface(argv[4]);
        TestB20NdofMixedUnitsAndShieldSurface();
        TestV6U4aRuckigAndDynamicLimitsSurface(pkg, argv[3]);
        TestV6U4bFdccAdmittanceAndRollbackSurface(pkg);
        TestV6U5aSafetyShieldV2AndRtCycleV2Surface(pkg);
        TestV6U5bNdofCbfQp11Surface(pkg);
    }

    if (g_failures == 0) std::printf("SDK_CONSUMER_FULL_PASS\n");
    return g_failures == 0 ? 0 : 1;
}

#endif

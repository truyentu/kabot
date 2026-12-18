#include "robotcore/kinematics/AnalyticalPieperIK.hpp"
#include "robotcore/kinematics/NdofCbfQp11.hpp"
#include "robotcore/kinematics/NdofKinematics.hpp"
#include "robotcore/kinematics/NumericalIk6.hpp"
#include "robotcore/kinematics/RedundantWorkcellQp8.hpp"
#include "robotcore/kinematics/UrdfForwardKinematics.hpp"

namespace robotcore::safety { struct SafetyConfig; class SafetyShield; struct SafetyInput; struct SafetyVerdict; struct ToolPayloadPod; struct SafetyDynamicLimitsPod; struct WorkspaceZoneSetPod; }
namespace robotcore::rt { class RtCycle; class RtSeamCorrector; struct PreparedCycle; struct RtSeamStatePod; struct RtPlatformInfoPod; }
namespace robotcore::config { struct RobotPackage; struct MotionLimitsConfig; }
namespace robotcore::trajectory { struct DoubleSScalarPlan; struct JointMotionLimits6; struct JointPtp6Plan; struct CartesianSplinePlan; struct JointSplinePlanN; }
namespace Eigen { template <typename, int, int, int, int, int> class Matrix; }
namespace KDL { class Chain; }
namespace YAML { class Node; }
namespace spdlog { class logger; }

template <typename T, typename = void> struct IsComplete : std::false_type {};
template <typename T> struct IsComplete<T, std::void_t<decltype(sizeof(T))>> : std::true_type {};

static_assert(!IsComplete<robotcore::safety::SafetyConfig>::value);
static_assert(!IsComplete<robotcore::safety::SafetyShield>::value);
static_assert(!IsComplete<robotcore::safety::SafetyInput>::value);
static_assert(!IsComplete<robotcore::safety::SafetyVerdict>::value);
static_assert(!IsComplete<robotcore::safety::ToolPayloadPod>::value);
static_assert(!IsComplete<robotcore::safety::SafetyDynamicLimitsPod>::value);
static_assert(!IsComplete<robotcore::safety::WorkspaceZoneSetPod>::value);
static_assert(!IsComplete<robotcore::rt::RtCycle>::value);
static_assert(!IsComplete<robotcore::rt::RtSeamCorrector>::value);
static_assert(!IsComplete<robotcore::rt::PreparedCycle>::value);
static_assert(!IsComplete<robotcore::rt::RtSeamStatePod>::value);
static_assert(!IsComplete<robotcore::rt::RtPlatformInfoPod>::value);
static_assert(!IsComplete<robotcore::config::RobotPackage>::value);
static_assert(!IsComplete<robotcore::config::MotionLimitsConfig>::value);
static_assert(!IsComplete<robotcore::trajectory::DoubleSScalarPlan>::value);
static_assert(!IsComplete<robotcore::trajectory::JointMotionLimits6>::value);
static_assert(!IsComplete<robotcore::trajectory::JointPtp6Plan>::value);
static_assert(!IsComplete<robotcore::trajectory::CartesianSplinePlan>::value);
static_assert(!IsComplete<robotcore::trajectory::JointSplinePlanN>::value);
static_assert(!IsComplete<Eigen::Matrix<double, 6, 6, 0, 6, 6>>::value);
static_assert(!IsComplete<KDL::Chain>::value);
static_assert(!IsComplete<YAML::Node>::value);
static_assert(!IsComplete<spdlog::logger>::value);

static_assert(IsComplete<robotcore::kinematics::NumericalIkConfigPod>::value);
static_assert(IsComplete<robotcore::kinematics::CbfCollisionSpherePairPod>::value && sizeof(robotcore::kinematics::CbfCollisionSpherePairPod) == 72u);
static_assert(IsComplete<robotcore::kinematics::NdofCbfConfigPod>::value && sizeof(robotcore::kinematics::NdofCbfConfigPod) == 272u);
static_assert(IsComplete<robotcore::kinematics::NdofCbfInputPod>::value && sizeof(robotcore::kinematics::NdofCbfInputPod) == 1616u);
static_assert(IsComplete<robotcore::kinematics::NdofCbfSolutionPod>::value && sizeof(robotcore::kinematics::NdofCbfSolutionPod) == 312u);
static_assert(IsComplete<robotcore::kinematics::NumericalIkSolutionPod>::value);
static_assert(IsComplete<robotcore::kinematics::UrdfChain6Pod>::value);
static_assert(IsComplete<robotcore::kinematics::UrdfDhParityReportPod>::value);
static_assert(IsComplete<robotcore::kinematics::WorkcellQpConfigPod>::value);
static_assert(IsComplete<robotcore::kinematics::WorkcellQpSolutionPod>::value);
static_assert(IsComplete<robotcore::kinematics::LockedTcpStepResultPod>::value);
static_assert(std::is_trivially_copyable_v<robotcore::kinematics::NumericalIkConfigPod> &&
              std::is_standard_layout_v<robotcore::kinematics::NumericalIkConfigPod>);
static_assert(IsComplete<robotcore::kinematics::PieperIkSolution>::value);
static_assert(IsComplete<robotcore::kinematics::PieperIkSolutionSet>::value);
static_assert(IsComplete<robotcore::kinematics::FkTransform>::value);
static_assert(IsComplete<robotcore::kinematics::RobotKinConfig>::value);
static_assert(robotcore::kinematics::PIEPER_MAX_SOLUTIONS == 8);
static_assert(std::is_same_v<std::underlying_type_t<robotcore::kinematics::PieperIkStatus>, uint8_t>);
static_assert(static_cast<uint8_t>(robotcore::kinematics::PieperIkStatus::OK) == 0);
static_assert(static_cast<uint8_t>(robotcore::kinematics::PieperIkStatus::UNSUPPORTED_GEOMETRY) == 1);
static_assert(static_cast<uint8_t>(robotcore::kinematics::PieperIkStatus::INVALID_TARGET_POSE) == 2);
static_assert(static_cast<uint8_t>(robotcore::kinematics::PieperIkStatus::INVALID_TCP) == 3);
static_assert(static_cast<uint8_t>(robotcore::kinematics::PieperIkStatus::INVALID_REFERENCE) == 4);
static_assert(static_cast<uint8_t>(robotcore::kinematics::PieperIkStatus::UNREACHABLE) == 5);
static_assert(static_cast<uint8_t>(robotcore::kinematics::PieperIkStatus::NO_SOLUTION_IN_LIMITS) == 6);
static_assert(static_cast<uint8_t>(robotcore::kinematics::PieperIkStatus::NUMERICAL_FAULT) == 7);
static_assert(sizeof(robotcore::kinematics::PieperIkSolution) == 80 && alignof(robotcore::kinematics::PieperIkSolution) == 8);
static_assert(offsetof(robotcore::kinematics::PieperIkSolution, q) == 0);
static_assert(offsetof(robotcore::kinematics::PieperIkSolution, config) == 48);
static_assert(offsetof(robotcore::kinematics::PieperIkSolution, pos_residual_mm) == 56);
static_assert(offsetof(robotcore::kinematics::PieperIkSolution, ori_residual_rad) == 64);
static_assert(offsetof(robotcore::kinematics::PieperIkSolution, valid) == 72);
static_assert(sizeof(robotcore::kinematics::PieperIkSolutionSet) == 648 && alignof(robotcore::kinematics::PieperIkSolutionSet) == 8);
static_assert(offsetof(robotcore::kinematics::PieperIkSolutionSet, solutions) == 0);
static_assert(offsetof(robotcore::kinematics::PieperIkSolutionSet, count) == 640);

#include "robotcore/safety/PayloadAndCycleTiming.hpp"
#include "robotcore/safety/SafetyShield.hpp"
#include "robotcore/safety/WorkspaceZoneMonitor.hpp"
#include "robotcore/rt/RtPlatformQualification.hpp"
#include "robotcore/rt/RtSeamCorrection.hpp"
#include "robotcore/trajectory/CartesianSplineInterpolator.hpp"
#include "robotcore/trajectory/JointSplinePlannerN.hpp"
#include <gtest/gtest.h>
#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace {
using namespace robotcore::kinematics;

RobotKinConfig MakeConfigFromDh(const char* name, const std::array<DHParam, 6>& dh) {
    RobotKinConfig cfg{};
    cfg.name = name; cfg.num_joints = 6;
    cfg.dh_table.convention = DHConvention::STANDARD_DH; cfg.dh_table.num_joints = 6;
    cfg.ik_solver = IKSolverType::AUTO; cfg.wrist_type = WristType::SPHERICAL;
    cfg.joints.resize(6);
    for (std::size_t i = 0; i < 6; ++i) {
        cfg.dh_table.params[i] = dh[i];
        cfg.joints[i].name = "j" + std::to_string(i + 1);
        cfg.joints[i].is_revolute = true; cfg.joints[i].dh = dh[i];
        cfg.joints[i].min_limit = dh[i].q_min; cfg.joints[i].max_limit = dh[i].q_max;
    }
    return cfg;
}

RobotKinConfig MakeSphericalWristConfig() {
    return MakeConfigFromDh("synthetic_6r", {{
        {150.0, -0.5 * PI, 505.0, 0.0, 1.0, -PI, PI},
        {760.0, 0.0, 0.0, -0.5 * PI, 1.0, -2.09, 2.09},
        {0.0, 0.5 * PI, 0.0, 0.0, 1.0, -2.61, 2.61},
        {0.0, -0.5 * PI, 900.0, 0.0, 1.0, -PI, PI},
        {0.0, 0.5 * PI, 0.0, 0.0, 1.0, -2.09, 2.09},
        {0.0, 0.0, 100.0, 0.0, -1.0, -2.0 * PI, 2.0 * PI}}});
}

RobotKinConfig MakePumaFullRangeConfig() {
    return MakeConfigFromDh("puma_full_6r", {{
        {0.0, 0.5 * PI, 400.0, 0.0, 1.0, -PI, PI},
        {450.0, 0.0, 110.0, 0.0, 1.0, -PI, PI},
        {40.0, -0.5 * PI, 40.0, 0.0, 1.0, -PI, PI},
        {0.0, 0.5 * PI, 420.0, 0.0, 1.0, -PI, PI},
        {0.0, 0.5 * PI, 0.0, 0.0, 1.0, -PI, PI},
        {0.0, 0.0, 80.0, 0.0, -1.0, -2.0 * PI, 2.0 * PI}}});
}

double RotationErrorRad(const FkTransform& a, const FkTransform& b) {
    double r[3][3]{};
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            r[i][j] = a[i] * b[j] + a[4 + i] * b[4 + j] + a[8 + i] * b[8 + j];
    const double sx = 0.5 * (r[2][1] - r[1][2]), sy = 0.5 * (r[0][2] - r[2][0]), sz = 0.5 * (r[1][0] - r[0][1]);
    return std::atan2(std::sqrt(sx * sx + sy * sy + sz * sz), 0.5 * (r[0][0] + r[1][1] + r[2][2] - 1.0));
}

void ExpectSetEq(const PieperIkSolutionSet& a, const PieperIkSolutionSet& b) {
    ASSERT_EQ(a.count, b.count);
    for (std::size_t i = 0; i < PIEPER_MAX_SOLUTIONS; ++i) {
        EXPECT_EQ(a.solutions[i].valid, b.solutions[i].valid);
        EXPECT_EQ(a.solutions[i].q, b.solutions[i].q);
        EXPECT_EQ(a.solutions[i].config.encode(), b.solutions[i].config.encode());
        EXPECT_DOUBLE_EQ(a.solutions[i].pos_residual_mm, b.solutions[i].pos_residual_mm);
        EXPECT_DOUBLE_EQ(a.solutions[i].ori_residual_rad, b.solutions[i].ori_residual_rad);
    }
}
}  // namespace

TEST(KinematicsPublicApi, DefaultsAndExhaustiveStatusStrings) {
    const PieperIkSolution def_sol{};
    EXPECT_FALSE(def_sol.valid);
    EXPECT_DOUBLE_EQ(def_sol.pos_residual_mm, 0.0);
    EXPECT_DOUBLE_EQ(def_sol.ori_residual_rad, 0.0);
    for (double v : def_sol.q) EXPECT_DOUBLE_EQ(v, 0.0);

    const PieperIkSolutionSet def_set{};
    EXPECT_EQ(def_set.count, 0u);
    for (const auto& s : def_set.solutions) EXPECT_FALSE(s.valid);

    const std::pair<PieperIkStatus, const char*> table[] = {
        {PieperIkStatus::OK, "OK"}, {PieperIkStatus::UNSUPPORTED_GEOMETRY, "UNSUPPORTED_GEOMETRY"},
        {PieperIkStatus::INVALID_TARGET_POSE, "INVALID_TARGET_POSE"}, {PieperIkStatus::INVALID_TCP, "INVALID_TCP"},
        {PieperIkStatus::INVALID_REFERENCE, "INVALID_REFERENCE"}, {PieperIkStatus::UNREACHABLE, "UNREACHABLE"},
        {PieperIkStatus::NO_SOLUTION_IN_LIMITS, "NO_SOLUTION_IN_LIMITS"},
        {PieperIkStatus::NUMERICAL_FAULT, "NUMERICAL_FAULT"}, {static_cast<PieperIkStatus>(255), "UNKNOWN"}};
    for (const auto& kv : table) EXPECT_STREQ(ToString(kv.first), kv.second);
}

TEST(KinematicsPublicApi, EightBranchRoundTripWithNonZeroTcpRpyAndNearestSelection) {
    const RobotKinConfig cfg = MakePumaFullRangeConfig();
    ASSERT_TRUE(IsPieperSphericalWristCompatible(cfg));

    const std::array<double, 3> tcp_xyz{25.0, -15.0, 120.0};
    const std::array<double, 3> tcp_rpy{0.20, -0.35, 0.50};
    const std::array<double, 6> q_seed{0.15, 0.25, -0.35, 0.40, 0.55, -0.60};

    FkTransform target_tcp{};
    ASSERT_TRUE(ComputeForwardKinematics(cfg, q_seed, tcp_xyz, tcp_rpy, target_tcp));
    PieperIkSolutionSet set{};
    ASSERT_EQ(SolvePieperIk6(cfg, target_tcp, tcp_xyz, tcp_rpy, set, &q_seed), PieperIkStatus::OK);
    ASSERT_EQ(set.count, 8u);

    const RobotKinConfig lim_cfg = MakeSphericalWristConfig();
    FkTransform lim_target{};
    ASSERT_TRUE(ComputeForwardKinematics(lim_cfg, q_seed, tcp_xyz, tcp_rpy, lim_target));
    PieperIkSolutionSet lim_set{};
    ASSERT_EQ(SolvePieperIk6(lim_cfg, lim_target, tcp_xyz, tcp_rpy, lim_set, &q_seed), PieperIkStatus::OK);
    EXPECT_EQ(lim_set.count, 6u);
    PieperIkSolution lim_nearest{};
    ASSERT_EQ(SelectNearestPieperSolution(lim_set, q_seed, lim_nearest), PieperIkStatus::OK);
    for (std::size_t j = 0; j < 6; ++j) EXPECT_NEAR(lim_nearest.q[j], q_seed[j], 1e-9);

    unsigned int branch_mask = 0;
    for (uint8_t i = 0; i < set.count; ++i) {
        const auto& sol = set.solutions[i];
        ASSERT_TRUE(sol.valid);
        const int code = sol.config.encode();
        ASSERT_GE(code, 0); ASSERT_LT(code, 8);
        branch_mask |= (1u << static_cast<unsigned int>(code));
        for (std::size_t j = 0; j < 6; ++j) {
            EXPECT_GE(sol.q[j], cfg.dh_table.params[j].q_min);
            EXPECT_LE(sol.q[j], cfg.dh_table.params[j].q_max);
        }
        FkTransform fk_rt{};
        ASSERT_TRUE(ComputeForwardKinematics(cfg, sol.q, tcp_xyz, tcp_rpy, fk_rt));
        const double dx = fk_rt[3] - target_tcp[3], dy = fk_rt[7] - target_tcp[7], dz = fk_rt[11] - target_tcp[11];
        EXPECT_LE(std::sqrt(dx * dx + dy * dy + dz * dz), 1e-9);
        EXPECT_LE(RotationErrorRad(fk_rt, target_tcp), 1e-11);
    }
    EXPECT_EQ(branch_mask, 0xFFu);

    PieperIkSolution nearest{};
    ASSERT_EQ(SelectNearestPieperSolution(set, q_seed, nearest), PieperIkStatus::OK);
    ASSERT_TRUE(nearest.valid);
    for (std::size_t j = 0; j < 6; ++j) EXPECT_NEAR(nearest.q[j], q_seed[j], 1e-9);

    FkTransform pose_tf{};
    const double s2 = std::sqrt(0.5);
    ASSERT_TRUE(PoseToFkTransform(100.0, -200.0, 300.0, s2, 0.0, 0.0, s2, pose_tf));
    EXPECT_NEAR(pose_tf[0], 0.0, 1e-12); EXPECT_NEAR(pose_tf[1], -1.0, 1e-12);
    EXPECT_NEAR(pose_tf[4], 1.0, 1e-12); EXPECT_DOUBLE_EQ(pose_tf[3], 100.0);

    FkTransform tf_sentinel; tf_sentinel.fill(-99.0);
    const auto tf_saved = tf_sentinel;
    const double nan_v = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(PoseToFkTransform(nan_v, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, tf_sentinel));
    EXPECT_FALSE(PoseToFkTransform(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, tf_sentinel));
    EXPECT_FALSE(PoseToFkTransform(0.0, 0.0, 0.0, 2.0, 0.0, 0.0, 0.0, tf_sentinel));
    EXPECT_FALSE(PoseToFkTransform(0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, tf_sentinel, -1e-6));
    EXPECT_FALSE(PoseToFkTransform(0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, tf_sentinel, 0.02));
    EXPECT_EQ(tf_sentinel, tf_saved);
}

TEST(KinematicsPublicApi, FailClosedInvariantsLeaveOutputUnchanged) {
    const RobotKinConfig cfg = MakeSphericalWristConfig();
    const std::array<double, 3> tcp_xyz{0.0, 0.0, 100.0}, tcp_rpy{0.0, 0.0, 0.0};
    const std::array<double, 6> q_seed{0.1, 0.2, -0.3, 0.2, 0.5, -0.4};
    FkTransform target{};
    ASSERT_TRUE(ComputeForwardKinematics(cfg, q_seed, tcp_xyz, tcp_rpy, target));

    PieperIkSolutionSet sentinel{};
    sentinel.count = 5; sentinel.solutions[0].valid = true;
    sentinel.solutions[0].q.fill(3.21); sentinel.solutions[0].pos_residual_mm = 0.25;
    const PieperIkSolutionSet saved = sentinel;

    auto check_geom_reject = [&](auto mutator) {
        RobotKinConfig bad = cfg; mutator(bad);
        EXPECT_FALSE(IsPieperSphericalWristCompatible(bad));
        EXPECT_EQ(SolvePieperIk6(bad, target, tcp_xyz, tcp_rpy, sentinel, &q_seed), PieperIkStatus::UNSUPPORTED_GEOMETRY);
        ExpectSetEq(sentinel, saved);
    };
    check_geom_reject([](auto& c) { c.dh_table.convention = DHConvention::MODIFIED_DH; });
    check_geom_reject([](auto& c) { c.wrist_type = WristType::NON_SPHERICAL; });
    check_geom_reject([](auto& c) { c.ik_solver = IKSolverType::NUMERICAL; });
    check_geom_reject([](auto& c) { c.dh_table.params[3].a = 10.0; });
    check_geom_reject([](auto& c) { c.dh_table.params[4].d = 5.0; });
    check_geom_reject([](auto& c) { c.joints[2].is_revolute = false; });

    const double nan_v = std::numeric_limits<double>::quiet_NaN();
    const double inf_v = std::numeric_limits<double>::infinity();
    EXPECT_EQ(SolvePieperIk6(cfg, target, {nan_v, 0.0, 0.0}, tcp_rpy, sentinel), PieperIkStatus::INVALID_TCP);
    ExpectSetEq(sentinel, saved);
    EXPECT_EQ(SolvePieperIk6(cfg, target, tcp_xyz, {0.0, nan_v, 0.0}, sentinel), PieperIkStatus::INVALID_TCP);
    ExpectSetEq(sentinel, saved);

    std::array<double, 6> bad_ref = q_seed; bad_ref[3] = inf_v;
    EXPECT_EQ(SolvePieperIk6(cfg, target, tcp_xyz, tcp_rpy, sentinel, &bad_ref), PieperIkStatus::INVALID_REFERENCE);
    ExpectSetEq(sentinel, saved);

    FkTransform bad_tf = target;
    bad_tf[0] = -target[0]; bad_tf[4] = -target[4]; bad_tf[8] = -target[8];
    EXPECT_EQ(SolvePieperIk6(cfg, bad_tf, tcp_xyz, tcp_rpy, sentinel), PieperIkStatus::INVALID_TARGET_POSE);
    ExpectSetEq(sentinel, saved);

    FkTransform huge_tf = target; huge_tf[3] = 1e308;
    EXPECT_EQ(SolvePieperIk6(cfg, huge_tf, {-1e308, 0.0, 0.0}, tcp_rpy, sentinel), PieperIkStatus::NUMERICAL_FAULT);
    ExpectSetEq(sentinel, saved);

    FkTransform far_tf = target; far_tf[3] = 50000.0;
    EXPECT_EQ(SolvePieperIk6(cfg, far_tf, tcp_xyz, tcp_rpy, sentinel), PieperIkStatus::UNREACHABLE);
    ExpectSetEq(sentinel, saved);

    RobotKinConfig narrow = cfg;
    narrow.dh_table.params[1].q_min = 1.90; narrow.dh_table.params[1].q_max = 1.95;
    EXPECT_EQ(SolvePieperIk6(narrow, target, tcp_xyz, tcp_rpy, sentinel), PieperIkStatus::NO_SOLUTION_IN_LIMITS);
    ExpectSetEq(sentinel, saved);

    PieperIkSolution sol_sentinel{}; sol_sentinel.valid = true; sol_sentinel.q.fill(6.54);
    const PieperIkSolution sol_saved = sol_sentinel;
    EXPECT_EQ(SelectNearestPieperSolution(PieperIkSolutionSet{}, q_seed, sol_sentinel), PieperIkStatus::NO_SOLUTION_IN_LIMITS);
    EXPECT_EQ(SelectNearestPieperSolution(sentinel, bad_ref, sol_sentinel), PieperIkStatus::INVALID_REFERENCE);
    PieperIkSolutionSet corrupt = sentinel; corrupt.count = 9;
    EXPECT_EQ(SelectNearestPieperSolution(corrupt, q_seed, sol_sentinel), PieperIkStatus::NO_SOLUTION_IN_LIMITS);
    EXPECT_EQ(sol_sentinel.valid, sol_saved.valid);
    EXPECT_EQ(sol_sentinel.q, sol_saved.q);
}

TEST(KinematicsPublicApi, PublicNumericalIkAndDispatchContract) {
    RobotKinConfig sph = MakeSphericalWristConfig();
    EXPECT_TRUE(sph.AnalyticalCompatible());
    EXPECT_EQ(SelectEffectiveIkSolver(sph), IKSolverType::ANALYTICAL);
    const std::array<double, 6> q_sph{0.1, -0.35, 0.45, 0.05, -0.65, 0.1};
    const std::array<double, 3> tcp_xyz{0.0, 0.0, 120.0}, tcp_rpy{0.0, 0.0, 0.0};
    FkTransform tf_sph{};
    ASSERT_TRUE(ComputeForwardKinematics(sph, q_sph, tcp_xyz, tcp_rpy, tf_sph));
    PieperIkSolutionSet sph_set{}; WeldingPieperIkResult sph_weld{};
    IKSolverType sph_used = IKSolverType::AUTO, sphw_used = IKSolverType::AUTO;
    ASSERT_EQ(SolveRobotIk6(sph, tf_sph, tcp_xyz, tcp_rpy, sph_set, &q_sph, &sph_used), PieperIkStatus::OK);
    EXPECT_EQ(sph_used, IKSolverType::ANALYTICAL);
    ASSERT_GE(sph_set.count, 1u);
    ASSERT_EQ(SolveWeldingRobotIk6(sph, tf_sph, tcp_xyz, tcp_rpy, q_sph, sph_weld, 0.1, &sphw_used), PieperIkStatus::OK);
    EXPECT_EQ(sphw_used, IKSolverType::ANALYTICAL);
    EXPECT_TRUE(sph_weld.valid && sph_weld.solution.valid);

    RobotKinConfig cobot = MakeConfigFromDh("ur10e_api", {{
        {0.0, 0.5 * PI, 180.7, 0.0, 1.0, -PI, PI},
        {-612.7, 0.0, 0.0, 0.0, 1.0, -PI, PI},
        {-571.55, 0.0, 0.0, 0.0, 1.0, -2.7, 2.7},
        {0.0, 0.5 * PI, 174.15, 0.0, 1.0, -PI, PI},
        {0.0, -0.5 * PI, 119.85, 0.0, 1.0, -PI, PI},
        {0.0, 0.0, 116.55, 0.0, 1.0, -2.0 * PI, 2.0 * PI}}});
    cobot.wrist_type = WristType::OFFSET;
    EXPECT_FALSE(cobot.AnalyticalCompatible());
    EXPECT_EQ(SelectEffectiveIkSolver(cobot), IKSolverType::NUMERICAL);

    const std::array<double, 6> q0{0.2, -1.2, 1.5, -1.8, -1.5, 0.3};
    FkTransform tf{};
    ASSERT_TRUE(ComputeForwardKinematics(cobot, q0, tcp_xyz, tcp_rpy, tf));
    PieperIkSolutionSet out{}; WeldingPieperIkResult cobot_weld{};
    IKSolverType num_used = IKSolverType::AUTO, numw_used = IKSolverType::AUTO;
    const std::array<double, 6> seed{0.22, -1.18, 1.48, -1.78, -1.52, 0.28};
    ASSERT_EQ(SolveRobotIk6(cobot, tf, tcp_xyz, tcp_rpy, out, &seed, &num_used), PieperIkStatus::OK);
    EXPECT_EQ(num_used, IKSolverType::NUMERICAL);
    ASSERT_GE(out.count, 1u);
    EXPECT_LT(out.solutions[0].pos_residual_mm, 1e-4);
    ASSERT_EQ(SolveWeldingRobotIk6(cobot, tf, tcp_xyz, tcp_rpy, seed, cobot_weld, 0.1, &numw_used), PieperIkStatus::OK);
    EXPECT_EQ(numw_used, IKSolverType::NUMERICAL);
    EXPECT_TRUE(cobot_weld.valid && cobot_weld.solution.valid);
}

TEST(KinematicsPublicApi, PublicUrdfFkAndDhParityContract) {
    const RobotKinConfig sph = MakeSphericalWristConfig();
    UrdfChain6Pod chain{};
    ASSERT_TRUE(BuildCanonicalUrdfFromStandardDh6(sph, chain));
    ASSERT_TRUE(IsValidUrdfChain6(chain));
    const std::array<double, 6> q{0.15, -0.30, 0.40, -0.20, 0.55, 0.25};
    const std::array<double, 3> tcp_xyz{10.0, -5.0, 115.0}, tcp_rpy{0.1, -0.2, 0.3};
    FkTransform tf_dh{}, tf_urdf{};
    GeometricJacobian j_dh{}, j_urdf{};
    ASSERT_TRUE(ComputeForwardKinematics(sph, q, tcp_xyz, tcp_rpy, tf_dh));
    ASSERT_TRUE(ComputeUrdfForwardKinematics6(chain, q, tcp_xyz, tcp_rpy, tf_urdf));
    ASSERT_TRUE(ComputeGeometricJacobian(sph, q, tcp_xyz, tcp_rpy, j_dh));
    ASSERT_TRUE(ComputeUrdfGeometricJacobian6(chain, q, tcp_xyz, tcp_rpy, j_urdf));
    for (int i = 0; i < 16; ++i) EXPECT_NEAR(tf_urdf[i], tf_dh[i], (i % 4 == 3) ? 1e-8 : 1e-11);
    for (int i = 0; i < 36; ++i) EXPECT_NEAR(j_urdf[i], j_dh[i], 1e-8);
    UrdfDhParityReportPod rep{};
    ASSERT_TRUE(VerifyDhAgainstUrdf6(sph, chain, tcp_xyz, tcp_rpy, rep));
    EXPECT_TRUE(rep.valid && rep.max_pos_err_mm < 1e-2 && rep.max_ori_err_rad < 1e-4);
}

TEST(KinematicsPublicApi, PublicRedundantQp8AndWorkspaceZonesContract) {
    const RobotKinConfig sph = MakeSphericalWristConfig();
    const auto pcfg = MakeDefaultD500PositionerConfig();
    const FkTransform id{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    const std::array<double, 8> q8{0.1, -0.3, 0.35, 0.05, -0.55, 0.1, 0.2, -0.25}, qd8{};
    const std::array<double, 3> tcp_xyz{0.0, 0.0, 100.0}, tcp_rpy{0.0, 0.0, 0.0};
    RelativeJacobian6x8 j_rel{}; GravityJacobian2x8 j_grav{}; std::array<double, 2> g_err{};
    ASSERT_EQ(ComputeRelativeWorkcellJacobian8(sph, tcp_xyz, tcp_rpy, pcfg, id, {q8[0], q8[1], q8[2], q8[3], q8[4], q8[5]}, q8[6], q8[7], j_rel),
              WorkcellQpStatus::OK);
    ASSERT_EQ(ComputeWorkcellGravityJacobian8(pcfg, {0.0, 0.0, 1.0}, {0.0, 0.0, -1.0}, q8[6], q8[7], j_grav, g_err),
              WorkcellQpStatus::OK);
    WorkcellQpLimits8Pod lim{};
    lim.q_min_rad.fill(-3.0); lim.q_max_rad.fill(3.0); lim.qd_max_rad_s.fill(2.0); lim.qdd_max_rad_s2.fill(8.0);
    WorkcellQpSolutionPod qsol{};
    ASSERT_EQ(SolveRedundantWorkcellQp8(j_rel, j_grav, {60.0, -20.0, 10.0, 0.1, 0.0, -0.1}, g_err, q8, qd8, lim, {}, qsol),
              WorkcellQpStatus::OK);
    EXPECT_EQ(qsol.feasible, 1u);
    EXPECT_STREQ(ToString(WorkcellQpStatus::OK), "OK");

    robotcore::safety::SafetyConfig sc{};
    sc.num_joints = 8; sc.num_external_axes = 2; sc.kinematics_configured = true;
    sc.tcp_xyz_mm = tcp_xyz; sc.tcp_rpy_rad = tcp_rpy;
    for (int i = 0; i < 6; ++i) {
        const auto& p = sph.dh_table.params[static_cast<std::size_t>(i)];
        sc.dh[static_cast<std::size_t>(i)] = {p.a, p.alpha, p.d, p.theta_offset, p.sign};
    }
    robotcore::safety::WorkspaceZoneSetPod zones{};
    zones.cartesian_count = 1u;
    zones.cartesian[0] = {1u, robotcore::safety::ZoneMode::OUTSIDE_STOP, true, {}, {0, 0, 0}, {0, 0, 0}, {-3000, -3000, -1500}, {3000, 3000, 3000}};
    ASSERT_TRUE(robotcore::safety::IsValidWorkspaceZoneSet(sc, zones));
    const std::array<double, 11> q11{q8[0], q8[1], q8[2], q8[3], q8[4], q8[5], q8[6], q8[7], 0, 0, 0};
    EXPECT_EQ(robotcore::safety::EvaluateWorkspaceZones(sc, zones, q11).verdict, robotcore::safety::ZoneVerdict::CLEAR);
}

TEST(KinematicsPublicApi, PublicSplinePayloadAndCycleTimingContract) {
    robotcore::trajectory::CartesianSplineRequest sreq{}; sreq.knot_count = 4;
    for (uint8_t k = 0; k < 4; ++k) sreq.knots[k] = {{300.0 + 35.0 * k, 20.0 * k, 180.0}, {1.0, 0.0, 0.0, 0.0}};
    sreq.limits = {0.0, 0.0, 120.0, 500.0, 3500.0};
    robotcore::trajectory::CartesianSplinePlan splan{};
    ASSERT_EQ(robotcore::trajectory::PlanCartesianSpline(sreq, splan), robotcore::trajectory::CartesianInterpStatus::OK);
    robotcore::trajectory::CartesianSample ssmp{};
    EXPECT_EQ(robotcore::trajectory::SampleCartesianSpline(splan, 0.5 * splan.profile.total_duration, ssmp), robotcore::trajectory::SampleStatus::OK);

    const robotcore::safety::RatedPayloadEnvelopePod env{10.0, 18.0, 35.0, 35.0, 0.80, 0.25};
    EXPECT_EQ(robotcore::safety::EvaluateToolPayloadEnvelope(env, {8.0, {0.0, 0.0, 250.0}, {0.02, 0.02, 0.02}, true, {}}).verdict,
              robotcore::safety::PayloadVerdict::VALID);
    EXPECT_EQ(robotcore::safety::EvaluateToolPayloadEnvelope(env, {8.0, {250.0, 0.0, 0.0}, {0.02, 0.02, 0.02}, true, {}}).verdict,
              robotcore::safety::PayloadVerdict::MOMENT_OVERLOAD);
    robotcore::safety::RtCycleTimingWindowPod win{}; robotcore::safety::RtCycleTimingStatsPod st{};
    ASSERT_TRUE(robotcore::safety::InitCycleTimingWindow(win, 1000000ULL));
    ASSERT_TRUE(robotcore::safety::RecordCycleTimingNs(win, 1001000ULL, 9000ULL, false));
    ASSERT_TRUE(robotcore::safety::ComputeCycleTimingStats(win, st));
    EXPECT_TRUE(st.valid && st.sample_count == 1u);
}

TEST(KinematicsPublicApi, PublicJointSplineAndRtQualificationContract) {
    robotcore::safety::SafetyConfig sc{};
    sc.num_joints = 7; sc.num_external_axes = 1; sc.cycle_ns = 1000000ULL;
    std::array<double, 11> jmax{};
    for (int i = 0; i < 7; ++i) { sc.q_min[i] = -3.0; sc.q_max[i] = 3.0; sc.qd_max[i] = 2.0; sc.qdd_max[i] = 8.0; jmax[i] = 35.0; }
    robotcore::trajectory::JointMotionLimitsN lim{};
    ASSERT_EQ(robotcore::trajectory::BuildJointMotionLimitsN(sc, jmax, lim), robotcore::trajectory::LimitsStatus::OK);
    robotcore::trajectory::JointSplineRequestN req{};
    req.num_joints = 7; req.knot_count = 3; req.external_axis_ignore_mask = 0x01u;
    req.q_knots_rad[0] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.25};
    req.q_knots_rad[1] = {0.3, -0.2, 0.2, 0.1, -0.1, 0.2, -0.80};
    req.q_knots_rad[2] = {0.6, -0.4, 0.4, 0.2, -0.2, 0.4, 0.90};
    robotcore::trajectory::JointSplinePlanN plan{};
    ASSERT_EQ(robotcore::trajectory::PlanJointSplineN(lim, req, plan), robotcore::trajectory::JointSplineStatus::OK);
    robotcore::trajectory::JointPtpNSample smp{};
    ASSERT_EQ(robotcore::trajectory::SampleJointSplineN(plan, 0.5 * plan.total_duration_s, smp), robotcore::trajectory::SampleStatus::OK);
    EXPECT_DOUBLE_EQ(smp.q[6], 0.25);
    const auto san = robotcore::rt::SanitizeRtLoopConfig({2, 99, 64u, true, {}});
    EXPECT_EQ(san.sched_fifo_priority, 90);
    EXPECT_FALSE(robotcore::rt::ProbeRtPlatform().hard_rt_certified);
}

TEST(KinematicsPublicApi, PublicNdofMixedUnitsShieldAndSeamContract) {
    static_assert(IsComplete<UrdfChain11Pod>::value && IsComplete<NdofQpSolutionPod>::value);
    static_assert(sizeof(robotcore::safety::SafetyConfig) == 792);
    UrdfChain11Pod ppp{};
    ppp.arm_dof = 3; ppp.configured = 1;
    ppp.family = KinematicFamily::GANTRY_CARTESIAN_3_TO_5;
    ppp.task_mask = TaskSpaceMask::XYZ_3DOF;
    ppp.joints[0] = {{0, 0, 0}, {0, 0, 0}, {1, 0, 0}, 1.0, -0.5, 3.0, JointKind::PRISMATIC, {}};
    ppp.joints[1] = {{0, 0, 0}, {0, 0, 0}, {0, 1, 0}, 1.0, -0.5, 2.0, JointKind::PRISMATIC, {}};
    ppp.joints[2] = {{0, 0, 0}, {0, 0, 0}, {0, 0, 1}, 1.0, -1.0, 0.5, JointKind::PRISMATIC, {}};
    FkTransform tf{}; double sig = 0.0;
    ASSERT_EQ(ComputeNdofHomogeneousTaskSigmaMin(ppp, {1.2, -0.4, -0.2}, {0, 0, 0}, {0, 0, 0}, 1000.0, sig, &tf), NdofStatus::OK);
    EXPECT_NEAR(tf[3], 1200.0, 1e-9);
    EXPECT_NEAR(sig, 1.0, 1e-12);
    const auto mdl = robotcore::safety::BuildSafetyKinematicsModel(ppp);
    EXPECT_EQ(mdl.enabled, 1u);
    EXPECT_EQ(mdl.joint_kinds[0], JointKind::PRISMATIC);
    EXPECT_DOUBLE_EQ(robotcore::rt::kMaxSeamJointOffsetM, 0.010);
}

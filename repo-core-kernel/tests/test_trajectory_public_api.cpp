#include "robotcore/trajectory/JointPtp6.hpp"

namespace robotcore::safety { class SafetyShield; struct SafetyInput; struct SafetyVerdict; }
namespace robotcore::rt { class RtCycle; struct PreparedCycle; }
namespace robotcore::config { struct RobotPackage; struct MotionLimitsConfig; }
namespace robotcore::kinematics { struct RobotKinConfig; struct PieperIkSolution; }
namespace Eigen { template <typename, int, int, int, int, int> class Matrix; }
namespace KDL { class Chain; }
namespace YAML { class Node; }
namespace spdlog { class logger; }

namespace {
template <typename T, typename = void> struct IsComplete : std::false_type {};
template <typename T> struct IsComplete<T, std::void_t<decltype(sizeof(T))>> : std::true_type {};

static_assert(!IsComplete<robotcore::safety::SafetyShield>::value);
static_assert(!IsComplete<robotcore::safety::SafetyInput>::value);
static_assert(!IsComplete<robotcore::safety::SafetyVerdict>::value);
static_assert(!IsComplete<robotcore::rt::RtCycle>::value);
static_assert(!IsComplete<robotcore::rt::PreparedCycle>::value);
static_assert(!IsComplete<robotcore::config::RobotPackage>::value);
static_assert(!IsComplete<robotcore::config::MotionLimitsConfig>::value);
static_assert(!IsComplete<robotcore::kinematics::RobotKinConfig>::value);
static_assert(!IsComplete<robotcore::kinematics::PieperIkSolution>::value);
static_assert(!IsComplete<Eigen::Matrix<double, 6, 6, 0, 6, 6>>::value);
static_assert(!IsComplete<KDL::Chain>::value);
static_assert(!IsComplete<YAML::Node>::value);
static_assert(!IsComplete<spdlog::logger>::value);

static_assert(IsComplete<robotcore::safety::SafetyConfig>::value);
static_assert(IsComplete<robotcore::trajectory::DoubleSScalarPlan>::value);
static_assert(IsComplete<robotcore::trajectory::JointMotionLimits6>::value);
static_assert(IsComplete<robotcore::trajectory::JointPtp6Plan>::value);
}  // namespace

#include <cstddef>
#include <gtest/gtest.h>
#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace {
using namespace robotcore::trajectory;
using robotcore::safety::SafetyConfig;

static_assert(DOUBLE_S_NUM_PHASES == 7 && DOUBLE_S_NUM_KNOTS == 8 && PTP6_NUM_JOINTS == 6);
static_assert(std::is_same_v<std::underlying_type_t<DoubleSRegime>, uint8_t>);
static_assert(std::is_same_v<std::underlying_type_t<PlanStatus>, uint8_t>);
static_assert(std::is_same_v<std::underlying_type_t<SampleStatus>, uint8_t>);
static_assert(std::is_same_v<std::underlying_type_t<LimitsStatus>, uint8_t>);
static_assert(std::is_same_v<std::underlying_type_t<Ptp6PlanStatus>, uint8_t>);
static_assert(static_cast<uint8_t>(DoubleSRegime::INVALID) == 0 && static_cast<uint8_t>(DoubleSRegime::ZERO) == 1 &&
              static_cast<uint8_t>(DoubleSRegime::TRI) == 2 && static_cast<uint8_t>(DoubleSRegime::ACC) == 3 &&
              static_cast<uint8_t>(DoubleSRegime::CRUISE_TRI_ACCEL) == 4 && static_cast<uint8_t>(DoubleSRegime::CRUISE_TRAP_ACCEL) == 5);
static_assert(static_cast<uint8_t>(PlanStatus::OK) == 0 && static_cast<uint8_t>(PlanStatus::INVALID_INPUT) == 1 &&
              static_cast<uint8_t>(PlanStatus::INVALID_LIMITS) == 2 && static_cast<uint8_t>(PlanStatus::NUMERICAL_OVERFLOW) == 3 &&
              static_cast<uint8_t>(PlanStatus::NUMERICAL_FAULT) == 4);
static_assert(static_cast<uint8_t>(SampleStatus::OK) == 0 && static_cast<uint8_t>(SampleStatus::INVALID_PLAN) == 1 &&
              static_cast<uint8_t>(SampleStatus::NONFINITE_TIME) == 2 && static_cast<uint8_t>(SampleStatus::OUT_OF_RANGE) == 3 &&
              static_cast<uint8_t>(SampleStatus::NUMERICAL_FAULT) == 4);
static_assert(static_cast<uint8_t>(LimitsStatus::OK) == 0 && static_cast<uint8_t>(LimitsStatus::UNSUPPORTED_JOINT_COUNT) == 1 &&
              static_cast<uint8_t>(LimitsStatus::INVALID_CYCLE) == 2 && static_cast<uint8_t>(LimitsStatus::INVALID_SAFETY_CONFIG) == 3 &&
              static_cast<uint8_t>(LimitsStatus::INVALID_JERK_LIMITS) == 4 && static_cast<uint8_t>(LimitsStatus::INVALID_CAP) == 5 &&
              static_cast<uint8_t>(LimitsStatus::CAP_EXCEEDS_SAFETY) == 6);
static_assert(static_cast<uint8_t>(Ptp6PlanStatus::OK) == 0 && static_cast<uint8_t>(Ptp6PlanStatus::INVALID_LIMITS) == 1 &&
              static_cast<uint8_t>(Ptp6PlanStatus::INVALID_SPEED_SCALE) == 2 && static_cast<uint8_t>(Ptp6PlanStatus::INVALID_INPUT) == 3 &&
              static_cast<uint8_t>(Ptp6PlanStatus::OUT_OF_JOINT_LIMITS) == 4 && static_cast<uint8_t>(Ptp6PlanStatus::AXIS_PLAN_FAILED) == 5 &&
              static_cast<uint8_t>(Ptp6PlanStatus::STEP_COUNT_OVERFLOW) == 6 && static_cast<uint8_t>(Ptp6PlanStatus::NUMERICAL_FAULT) == 7);

static_assert(sizeof(DoubleSScalarRequest) == 40 && alignof(DoubleSScalarRequest) == 8);
static_assert(offsetof(DoubleSScalarRequest, q0) == 0 && offsetof(DoubleSScalarRequest, q1) == 8 &&
              offsetof(DoubleSScalarRequest, v_max) == 16 && offsetof(DoubleSScalarRequest, a_max) == 24 &&
              offsetof(DoubleSScalarRequest, j_max) == 32);
static_assert(sizeof(DoubleSScalarSample) == 32 && alignof(DoubleSScalarSample) == 8);
static_assert(offsetof(DoubleSScalarSample, q) == 0 && offsetof(DoubleSScalarSample, v) == 8 &&
              offsetof(DoubleSScalarSample, a) == 16 && offsetof(DoubleSScalarSample, j) == 24);
static_assert(sizeof(DoubleSScalarPlan) == 448 && alignof(DoubleSScalarPlan) == 8);
static_assert(offsetof(DoubleSScalarPlan, total_duration) == 48 && offsetof(DoubleSScalarPlan, regime) == 440 &&
              offsetof(DoubleSScalarPlan, valid) == 441);
static_assert(sizeof(JointMotionCap6) == 96 && alignof(JointMotionCap6) == 8);
static_assert(offsetof(JointMotionCap6, qd_max_rad_s) == 0 && offsetof(JointMotionCap6, qdd_max_rad_s2) == 48);
static_assert(sizeof(JointMotionLimits6) == 264 && alignof(JointMotionLimits6) == 8);
static_assert(offsetof(JointMotionLimits6, qddd_max_rad_s3) == 192 && offsetof(JointMotionLimits6, cycle_ns) == 240 &&
              offsetof(JointMotionLimits6, dt_s) == 248 && offsetof(JointMotionLimits6, valid) == 256);
static_assert(sizeof(JointPtp6Request) == 104 && alignof(JointPtp6Request) == 8);
static_assert(offsetof(JointPtp6Request, q0_rad) == 0 && offsetof(JointPtp6Request, q1_rad) == 48 &&
              offsetof(JointPtp6Request, plan_speed_scale) == 96);
static_assert(sizeof(JointPtp6Sample) == 192 && alignof(JointPtp6Sample) == 8);
static_assert(offsetof(JointPtp6Sample, q) == 0 && offsetof(JointPtp6Sample, qd) == 48 &&
              offsetof(JointPtp6Sample, qdd) == 96 && offsetof(JointPtp6Sample, qddd) == 144);
static_assert(sizeof(JointPtp6Plan) == 2784 && alignof(JointPtp6Plan) == 8);
static_assert(offsetof(JointPtp6Plan, axes) == 0 && offsetof(JointPtp6Plan, time_scale) == 2688 &&
              offsetof(JointPtp6Plan, total_duration) == 2736 && offsetof(JointPtp6Plan, num_steps) == 2768 &&
              offsetof(JointPtp6Plan, valid) == 2776);

SafetyConfig MakeSafetyCfg(uint64_t cycle_ns = 1000000ULL) {
    SafetyConfig cfg{};
    cfg.num_joints = 6; cfg.cycle_ns = cycle_ns;
    cfg.stale_feedback_ns = 5 * cycle_ns; cfg.stale_command_ns = 2 * cycle_ns;
    for (int i = 0; i < 6; ++i) {
        cfg.q_min[i] = -3.0; cfg.q_max[i] = 3.0;
        cfg.qd_max[i] = 2.5; cfg.qdd_max[i] = 5.0;
    }
    return cfg;
}
std::array<double, 6> MakeJerk() { return {20.0, 20.0, 20.0, 25.0, 25.0, 30.0}; }
}  // namespace

TEST(TrajectoryPublicApi, DefaultsAndExhaustiveStatusStrings) {
    EXPECT_FALSE(DoubleSScalarPlan{}.valid);
    EXPECT_EQ(DoubleSScalarPlan{}.regime, DoubleSRegime::INVALID);
    EXPECT_FALSE(JointMotionLimits6{}.valid);
    EXPECT_FALSE(JointPtp6Plan{}.valid);

    const std::pair<DoubleSRegime, const char*> rmap[] = {
        {DoubleSRegime::INVALID, "INVALID"}, {DoubleSRegime::ZERO, "ZERO"},
        {DoubleSRegime::TRI, "TRI"}, {DoubleSRegime::ACC, "ACC"},
        {DoubleSRegime::CRUISE_TRI_ACCEL, "CRUISE_TRI_ACCEL"},
        {DoubleSRegime::CRUISE_TRAP_ACCEL, "CRUISE_TRAP_ACCEL"}, {static_cast<DoubleSRegime>(255), "UNKNOWN"}};
    for (const auto& kv : rmap) EXPECT_STREQ(ToString(kv.first), kv.second);

    const std::pair<PlanStatus, const char*> pmap[] = {
        {PlanStatus::OK, "OK"}, {PlanStatus::INVALID_INPUT, "INVALID_INPUT"},
        {PlanStatus::INVALID_LIMITS, "INVALID_LIMITS"}, {PlanStatus::NUMERICAL_OVERFLOW, "NUMERICAL_OVERFLOW"},
        {PlanStatus::NUMERICAL_FAULT, "NUMERICAL_FAULT"}, {static_cast<PlanStatus>(255), "UNKNOWN"}};
    for (const auto& kv : pmap) EXPECT_STREQ(ToString(kv.first), kv.second);

    const std::pair<SampleStatus, const char*> smap[] = {
        {SampleStatus::OK, "OK"}, {SampleStatus::INVALID_PLAN, "INVALID_PLAN"},
        {SampleStatus::NONFINITE_TIME, "NONFINITE_TIME"}, {SampleStatus::OUT_OF_RANGE, "OUT_OF_RANGE"},
        {SampleStatus::NUMERICAL_FAULT, "NUMERICAL_FAULT"}, {static_cast<SampleStatus>(255), "UNKNOWN"}};
    for (const auto& kv : smap) EXPECT_STREQ(ToString(kv.first), kv.second);

    const std::pair<LimitsStatus, const char*> lmap[] = {
        {LimitsStatus::OK, "OK"}, {LimitsStatus::UNSUPPORTED_JOINT_COUNT, "UNSUPPORTED_JOINT_COUNT"},
        {LimitsStatus::INVALID_CYCLE, "INVALID_CYCLE"}, {LimitsStatus::INVALID_SAFETY_CONFIG, "INVALID_SAFETY_CONFIG"},
        {LimitsStatus::INVALID_JERK_LIMITS, "INVALID_JERK_LIMITS"}, {LimitsStatus::INVALID_CAP, "INVALID_CAP"},
        {LimitsStatus::CAP_EXCEEDS_SAFETY, "CAP_EXCEEDS_SAFETY"}, {static_cast<LimitsStatus>(255), "UNKNOWN"}};
    for (const auto& kv : lmap) EXPECT_STREQ(ToString(kv.first), kv.second);

    const std::pair<Ptp6PlanStatus, const char*> jmap[] = {
        {Ptp6PlanStatus::OK, "OK"}, {Ptp6PlanStatus::INVALID_LIMITS, "INVALID_LIMITS"},
        {Ptp6PlanStatus::INVALID_SPEED_SCALE, "INVALID_SPEED_SCALE"}, {Ptp6PlanStatus::INVALID_INPUT, "INVALID_INPUT"},
        {Ptp6PlanStatus::OUT_OF_JOINT_LIMITS, "OUT_OF_JOINT_LIMITS"}, {Ptp6PlanStatus::AXIS_PLAN_FAILED, "AXIS_PLAN_FAILED"},
        {Ptp6PlanStatus::STEP_COUNT_OVERFLOW, "STEP_COUNT_OVERFLOW"}, {Ptp6PlanStatus::NUMERICAL_FAULT, "NUMERICAL_FAULT"},
        {static_cast<Ptp6PlanStatus>(255), "UNKNOWN"}};
    for (const auto& kv : jmap) EXPECT_STREQ(ToString(kv.first), kv.second);
}

TEST(TrajectoryPublicApi, ScalarAndPtp6FrozenSnapshotsSynchronizedEndpointsAndCaps) {
    DoubleSScalarRequest sreq{-0.5, 1.0, 2.0, 4.0, 20.0};
    DoubleSScalarPlan sp{};
    ASSERT_EQ(PlanRestToRest(sreq, sp), PlanStatus::OK);
    ASSERT_TRUE(sp.valid);
    sreq = {99.0, -99.0, 0.01, 0.01, 0.01};  // Mutate request after plan: snapshot must stay frozen.

    DoubleSScalarSample s0{}, sm{}, s1{};
    ASSERT_EQ(Sample(sp, 0.0, s0), SampleStatus::OK);
    ASSERT_EQ(Sample(sp, 0.5 * sp.total_duration, sm), SampleStatus::OK);
    ASSERT_EQ(Sample(sp, sp.total_duration, s1), SampleStatus::OK);
    EXPECT_DOUBLE_EQ(s0.q, -0.5); EXPECT_DOUBLE_EQ(s0.v, 0.0); EXPECT_DOUBLE_EQ(s0.a, 0.0); EXPECT_DOUBLE_EQ(s0.j, 0.0);
    EXPECT_GT(sm.v, 0.0); EXPECT_LE(sm.v, 2.0 + 1e-9);
    EXPECT_DOUBLE_EQ(s1.q, 1.0); EXPECT_DOUBLE_EQ(s1.v, 0.0); EXPECT_DOUBLE_EQ(s1.a, 0.0); EXPECT_DOUBLE_EQ(s1.j, 0.0);

    SafetyConfig scfg = MakeSafetyCfg(2000000ULL);
    const auto jerk = MakeJerk();
    const JointMotionCap6 cap{{1.2, 1.2, 1.2, 1.5, 1.5, 1.8}, {2.2, 2.2, 2.2, 2.6, 2.6, 3.0}};
    JointMotionLimits6 lim{};
    ASSERT_EQ(BuildJointMotionLimits6(scfg, jerk, lim, &cap), LimitsStatus::OK);
    ASSERT_TRUE(lim.valid);
    EXPECT_EQ(lim.qd_max_rad_s, cap.qd_max_rad_s);
    EXPECT_EQ(lim.qdd_max_rad_s2, cap.qdd_max_rad_s2);

    const std::array<double, 6> q0{0.0, -0.4, 0.3, -0.2, 0.5, 0.1};
    const std::array<double, 6> q1{1.2, 0.4, 0.3, 0.8, -0.3, -1.1};
    JointPtp6Request preq{q0, q1, 0.95};
    JointPtp6Plan plan{};
    ASSERT_EQ(PlanJointPtp6(lim, preq, plan), Ptp6PlanStatus::OK);
    ASSERT_TRUE(plan.valid);
    ASSERT_GT(plan.num_steps, 20u);
    EXPECT_DOUBLE_EQ(plan.total_duration, static_cast<double>(plan.num_steps) * 0.002);

    scfg.qd_max.fill(0.0); lim.qd_max_rad_s.fill(0.01); lim.valid = false; preq.q1_rad.fill(0.0);

    std::array<double, 6> max_qd{}, max_qdd{};
    JointPtp6Sample first{}, last{};
    for (uint64_t k = 0; k <= plan.num_steps; ++k) {
        JointPtp6Sample sk{}, st{};
        const double t = (k == plan.num_steps) ? plan.total_duration : static_cast<double>(k) * plan.dt_s;
        ASSERT_EQ(SampleJointPtp6Step(plan, k, sk), SampleStatus::OK);
        ASSERT_EQ(SampleJointPtp6(plan, t, st), SampleStatus::OK);
        EXPECT_EQ(sk.q, st.q); EXPECT_EQ(sk.qd, st.qd); EXPECT_EQ(sk.qdd, st.qdd); EXPECT_EQ(sk.qddd, st.qddd);
        if (k == 0) first = sk;
        if (k == plan.num_steps) last = sk;
        for (std::size_t i = 0; i < 6; ++i) {
            max_qd[i] = std::max(max_qd[i], std::abs(sk.qd[i]));
            max_qdd[i] = std::max(max_qdd[i], std::abs(sk.qdd[i]));
            EXPECT_LE(std::abs(sk.qd[i]), cap.qd_max_rad_s[i] * (1.0 + 1e-8) + 1e-9);
            EXPECT_LE(std::abs(sk.qdd[i]), cap.qdd_max_rad_s2[i] * (1.0 + 1e-8) + 1e-9);
            EXPECT_LE(std::abs(sk.qddd[i]), jerk[i] * (1.0 + 1e-8) + 1e-9);
        }
        EXPECT_DOUBLE_EQ(sk.q[2], 0.3); EXPECT_DOUBLE_EQ(sk.qd[2], 0.0);
    }
    for (std::size_t i = 0; i < 6; ++i) {
        EXPECT_DOUBLE_EQ(first.q[i], q0[i]); EXPECT_DOUBLE_EQ(first.qd[i], 0.0);
        EXPECT_DOUBLE_EQ(last.q[i], q1[i]);  EXPECT_DOUBLE_EQ(last.qd[i], 0.0);
        if (i != 2) { EXPECT_GT(max_qd[i], 0.3); EXPECT_GT(max_qdd[i], 0.8); }
    }
    EXPECT_LT(max_qdd[0], 2.25);  // Strictly below uncapped SafetyConfig qdd_max = 5.0.
}

TEST(TrajectoryPublicApi, FailClosedInvariantsLeaveOutputsUnchanged) {
    const double nan_v = std::numeric_limits<double>::quiet_NaN();
    DoubleSScalarPlan sp_sent{}; sp_sent.valid = true; sp_sent.q0 = 4.2;
    EXPECT_EQ(PlanRestToRest({nan_v, 1.0, 1.0, 1.0, 1.0}, sp_sent), PlanStatus::INVALID_INPUT);
    EXPECT_EQ(PlanRestToRest({0.0, 1.0, 0.0, 1.0, 1.0}, sp_sent), PlanStatus::INVALID_LIMITS);
    EXPECT_EQ(PlanRestToRest({-1e308, 1e308, 1.0, 1.0, 1.0}, sp_sent), PlanStatus::NUMERICAL_OVERFLOW);
    EXPECT_EQ(PlanRestToRest({0.0, 1e-320, 1.0, 1.0, 1e30}, sp_sent), PlanStatus::NUMERICAL_FAULT);
    EXPECT_TRUE(sp_sent.valid); EXPECT_DOUBLE_EQ(sp_sent.q0, 4.2);

    DoubleSScalarSample ss_sent{7.7, -8.8, 9.9, -1.1};
    EXPECT_EQ(Sample(DoubleSScalarPlan{}, 0.0, ss_sent), SampleStatus::INVALID_PLAN);
    DoubleSScalarPlan ok_sp{};
    ASSERT_EQ(PlanRestToRest({0.0, 1.0, 2.0, 4.0, 20.0}, ok_sp), PlanStatus::OK);
    EXPECT_EQ(Sample(ok_sp, nan_v, ss_sent), SampleStatus::NONFINITE_TIME);
    EXPECT_EQ(Sample(ok_sp, ok_sp.total_duration + 0.1, ss_sent), SampleStatus::OUT_OF_RANGE);
    EXPECT_DOUBLE_EQ(ss_sent.q, 7.7); EXPECT_DOUBLE_EQ(ss_sent.v, -8.8);
    EXPECT_DOUBLE_EQ(ss_sent.a, 9.9); EXPECT_DOUBLE_EQ(ss_sent.j, -1.1);

    JointMotionLimits6 lim_ok{};
    ASSERT_EQ(BuildJointMotionLimits6(MakeSafetyCfg(), MakeJerk(), lim_ok), LimitsStatus::OK);
    JointMotionLimits6 lim_sent = lim_ok;
    SafetyConfig bad_j = MakeSafetyCfg(); bad_j.num_joints = 5;
    EXPECT_EQ(BuildJointMotionLimits6(bad_j, MakeJerk(), lim_sent), LimitsStatus::UNSUPPORTED_JOINT_COUNT);
    EXPECT_EQ(BuildJointMotionLimits6(MakeSafetyCfg(0), MakeJerk(), lim_sent), LimitsStatus::INVALID_CYCLE);
    SafetyConfig bad_s = MakeSafetyCfg(); bad_s.qd_max[0] = 0.0;
    EXPECT_EQ(BuildJointMotionLimits6(bad_s, MakeJerk(), lim_sent), LimitsStatus::INVALID_SAFETY_CONFIG);
    auto bad_jrk = MakeJerk(); bad_jrk[2] = 0.0;
    EXPECT_EQ(BuildJointMotionLimits6(MakeSafetyCfg(), bad_jrk, lim_sent), LimitsStatus::INVALID_JERK_LIMITS);
    JointMotionCap6 zero_cap{{0.0, 1.0, 1.0, 1.0, 1.0, 1.0}, {1.0, 1.0, 1.0, 1.0, 1.0, 1.0}};
    EXPECT_EQ(BuildJointMotionLimits6(MakeSafetyCfg(), MakeJerk(), lim_sent, &zero_cap), LimitsStatus::INVALID_CAP);
    JointMotionCap6 over_cap{{9.9, 1.0, 1.0, 1.0, 1.0, 1.0}, {1.0, 1.0, 1.0, 1.0, 1.0, 1.0}};
    EXPECT_EQ(BuildJointMotionLimits6(MakeSafetyCfg(), MakeJerk(), lim_sent, &over_cap), LimitsStatus::CAP_EXCEEDS_SAFETY);
    EXPECT_TRUE(lim_sent.valid); EXPECT_EQ(lim_sent.qd_max_rad_s, lim_ok.qd_max_rad_s);

    JointMotionLimits6 lim_ext = lim_ok; lim_ext.qddd_max_rad_s3.fill(1e30);
    JointPtp6Plan plan_sent{}; plan_sent.valid = true; plan_sent.num_steps = 42;
    EXPECT_EQ(PlanJointPtp6(JointMotionLimits6{}, {{}, {}, 1.0}, plan_sent), Ptp6PlanStatus::INVALID_LIMITS);
    EXPECT_EQ(PlanJointPtp6(lim_ok, {{}, {}, 0.0}, plan_sent), Ptp6PlanStatus::INVALID_SPEED_SCALE);
    EXPECT_EQ(PlanJointPtp6(lim_ok, {{nan_v, 0, 0, 0, 0, 0}, {}, 1.0}, plan_sent), Ptp6PlanStatus::INVALID_INPUT);
    EXPECT_EQ(PlanJointPtp6(lim_ok, {{3.5, 0, 0, 0, 0, 0}, {}, 1.0}, plan_sent), Ptp6PlanStatus::OUT_OF_JOINT_LIMITS);
    EXPECT_EQ(PlanJointPtp6(lim_ext, {{}, {1e-320, 0, 0, 0, 0, 0}, 1.0}, plan_sent), Ptp6PlanStatus::AXIS_PLAN_FAILED);
    EXPECT_EQ(PlanJointPtp6(lim_ok, {{}, {1, 0, 0, 0, 0, 0}, 1e-20}, plan_sent), Ptp6PlanStatus::STEP_COUNT_OVERFLOW);
    EXPECT_EQ(PlanJointPtp6(lim_ok, {{}, {2.0, 0, 0, 0, 0, 0}, 1e-310}, plan_sent), Ptp6PlanStatus::NUMERICAL_FAULT);
    EXPECT_TRUE(plan_sent.valid); EXPECT_EQ(plan_sent.num_steps, 42u);

    JointPtp6Plan ok_plan{};
    ASSERT_EQ(PlanJointPtp6(lim_ok, {{}, {0.5, 0, 0, 0, 0, 0}, 1.0}, ok_plan), Ptp6PlanStatus::OK);
    JointPtp6Sample ps_sent{};
    ps_sent.q.fill(5.5); ps_sent.qd.fill(-6.6); ps_sent.qdd.fill(7.7); ps_sent.qddd.fill(-8.8);
    const JointPtp6Sample ps_saved = ps_sent;
    EXPECT_EQ(SampleJointPtp6(JointPtp6Plan{}, 0.0, ps_sent), SampleStatus::INVALID_PLAN);
    EXPECT_EQ(SampleJointPtp6(ok_plan, nan_v, ps_sent), SampleStatus::NONFINITE_TIME);
    EXPECT_EQ(SampleJointPtp6(ok_plan, -0.01, ps_sent), SampleStatus::OUT_OF_RANGE);
    EXPECT_EQ(SampleJointPtp6(ok_plan, ok_plan.total_duration + 0.01, ps_sent), SampleStatus::OUT_OF_RANGE);
    EXPECT_EQ(SampleJointPtp6Step(ok_plan, ok_plan.num_steps + 1, ps_sent), SampleStatus::OUT_OF_RANGE);
    EXPECT_EQ(ps_sent.q, ps_saved.q); EXPECT_EQ(ps_sent.qd, ps_saved.qd);
    EXPECT_EQ(ps_sent.qdd, ps_saved.qdd); EXPECT_EQ(ps_sent.qddd, ps_saved.qddd);
}

#include "robotcore/safety/PayloadAndCycleTiming.hpp"
#include "robotcore/safety/SafetyConfig.hpp"
#include "robotcore/trajectory/CartesianSplineInterpolator.hpp"
#include <gtest/gtest.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <random>
#include <vector>

namespace {
using namespace robotcore::safety;
using namespace robotcore::trajectory;
constexpr double kPi = 3.14159265358979323846;
CartesianPose MakeRpyPose(double x, double y, double z, double r, double p, double yw) {
    const double cr = std::cos(0.5 * r), sr = std::sin(0.5 * r), cp = std::cos(0.5 * p), sp = std::sin(0.5 * p), cy = std::cos(0.5 * yw), sy = std::sin(0.5 * yw);
    return {{x, y, z}, {cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy}};
}
double QuatDistRad(const std::array<double, 4>& a, const std::array<double, 4>& b) {
    return 2.0 * std::acos(std::min(1.0, std::fabs(a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3])));
}
std::array<double, 3> BaseOmegaFiniteDiff(const std::array<double, 4>& q0, const std::array<double, 4>& q1, double dt) {
    std::array<double, 4> dq{q1[0] * q0[0] + q1[1] * q0[1] + q1[2] * q0[2] + q1[3] * q0[3],
                             q1[1] * q0[0] - q1[0] * q0[1] + q1[3] * q0[2] - q1[2] * q0[3],
                             q1[2] * q0[0] - q1[3] * q0[1] - q1[0] * q0[2] + q1[1] * q0[3],
                             q1[3] * q0[0] + q1[2] * q0[1] - q1[1] * q0[2] - q1[0] * q0[3]};
    if (dq[0] < 0.0) for (double& v : dq) v = -v;
    const double vn = std::hypot(dq[1], std::hypot(dq[2], dq[3])), s = (vn > 1e-12) ? ((2.0 * std::atan2(vn, dq[0])) / (vn * dt)) : (2.0 / dt);
    return {dq[1] * s, dq[2] * s, dq[3] * s};
}
}  // namespace

TEST(SplinePayloadTimingUnit, SplineC2ArcLength3DRpyBoundarySpeedsAndFullPayloadTimingBranches) {
    static_assert(sizeof(SafetyConfig) == 792, "SafetyConfig ABI size must remain 792 bytes");
    EXPECT_STREQ(ToString(PayloadVerdict::VALID), "VALID");
    EXPECT_STREQ(ToString(static_cast<PayloadVerdict>(99)), "INVALID_CONFIG");

    CartesianSplineRequest lin{}; lin.knot_count = 4;
    for (uint8_t k = 0; k < 4; ++k) lin.knots[k] = MakeRpyPose(100.0 + 30.0 * k, -40.0 + 40.0 * k, 200.0 + 120.0 * k, 0.25 * k, -0.20 * k, 0.35 * k);
    lin.clamp_start_tangent = lin.clamp_end_tangent = true;
    lin.start_tangent_dir = lin.end_tangent_dir = {30.0, 40.0, 120.0};
    lin.limits = {25.0, 30.0, 140.0, 600.0, 4000.0};
    CartesianSplinePlan lplan{}; ASSERT_EQ(PlanCartesianSpline(lin, lplan), CartesianInterpStatus::OK);
    EXPECT_NEAR(lplan.total_arc_length_mm, 390.0, 1.0e-7);
    for (double s_irr : {17.317, 131.771, 277.913, 381.123}) {
        CartesianPose lp{}; ASSERT_EQ(EvaluateCartesianSplineAtArc(lplan, s_irr, lp), SampleStatus::OK);
        EXPECT_NEAR(lp.xyz_mm[0], 100.0 + s_irr * (30.0 / 130.0), 1.0e-6);
        EXPECT_NEAR(lp.xyz_mm[1], -40.0 + s_irr * (40.0 / 130.0), 1.0e-6);
        EXPECT_NEAR(lp.xyz_mm[2], 200.0 + s_irr * (120.0 / 130.0), 1.0e-6);
    }
    CartesianSample bs0{}, bs1{}, bmid{}, bmid_dt{};
    ASSERT_EQ(SampleCartesianSpline(lplan, 0.0, bs0), SampleStatus::OK);
    ASSERT_EQ(SampleCartesianSpline(lplan, lplan.profile.total_duration, bs1), SampleStatus::OK);
    EXPECT_NEAR(bs0.path_v_mm_s, 25.0, 1.0e-6); EXPECT_NEAR(bs1.path_v_mm_s, 30.0, 1.0e-6);
    const double t_mid = 0.5 * lplan.profile.total_duration, dt_fd = 1.0e-5;
    ASSERT_EQ(SampleCartesianSpline(lplan, t_mid, bmid), SampleStatus::OK);
    ASSERT_EQ(SampleCartesianSpline(lplan, t_mid + dt_fd, bmid_dt), SampleStatus::OK);
    const auto w_fd = BaseOmegaFiniteDiff(bmid.pose.quat_wxyz, bmid_dt.pose.quat_wxyz, dt_fd);
    for (int a = 0; a < 3; ++a) EXPECT_NEAR(bmid.angular_vel_rad_s[a], w_fd[a], 2.0e-3);
    CartesianSplineRequest pi_req{}; pi_req.knot_count = 3;
    pi_req.knots[0] = MakeRpyPose(0.0, 0.0, 0.0, 0.0, 0.0, 0.0); pi_req.knots[1] = MakeRpyPose(80.0, 20.0, 10.0, kPi, 0.0, 0.0);
    pi_req.knots[2] = MakeRpyPose(160.0, 0.0, 20.0, 0.4, -0.5, kPi); pi_req.limits = {0.0, 0.0, 100.0, 500.0, 3000.0};
    CartesianSplinePlan pi_plan{}; ASSERT_EQ(PlanCartesianSpline(pi_req, pi_plan), CartesianInterpStatus::OK);

    CartesianSplineRequest req{}; req.knot_count = 7;
    for (uint8_t k = 0; k < req.knot_count; ++k) {
        const double th = (0.5 * kPi * k) / 6.0;
        req.knots[k] = MakeRpyPose(200.0 * std::cos(th), 200.0 * std::sin(th), 120.0 + 18.0 * std::sin(th), 0.30 * std::sin(th), -0.25 * std::cos(th), th);
    }
    req.limits = {0.0, 0.0, 120.0, 600.0, 4000.0}; req.max_centripetal_acc_mm_s2 = 50.0;
    CartesianSplinePlan plan{}; ASSERT_EQ(PlanCartesianSpline(req, plan), CartesianInterpStatus::OK);
    ASSERT_TRUE(plan.valid && plan.velocity_clamped_by_curvature);
    for (uint8_t k = 1; k + 1 < req.knot_count; ++k) {
        const double s_k = plan.lut_s_mm[k * SPLINE_LUT_SUBDIVS];
        CartesianPose pm{}, pp{}; std::array<double, 3> tm{}, tp{}; double km = 0.0, kp = 0.0;
        ASSERT_EQ(EvaluateCartesianSplineAtArc(plan, s_k - 1.0e-3, pm, &tm, &km), SampleStatus::OK);
        ASSERT_EQ(EvaluateCartesianSplineAtArc(plan, s_k + 1.0e-3, pp, &tp, &kp), SampleStatus::OK);
        for (int a = 0; a < 3; ++a) EXPECT_NEAR(tm[a], tp[a], 2.0e-5);
        EXPECT_NEAR(km, kp, 2.0e-5);
    }
    CartesianSplinePlan corrupt = plan; corrupt.lut_count = 999u; CartesianSample cs{}; CartesianPose cp{};
    EXPECT_EQ(SampleCartesianSpline(corrupt, 0.1, cs), SampleStatus::INVALID_PLAN);
    EXPECT_EQ(EvaluateCartesianSplineAtArc(corrupt, 1.0, cp), SampleStatus::INVALID_PLAN);
    corrupt = plan; corrupt.total_arc_length_mm = -5.0; EXPECT_EQ(SampleCartesianSpline(corrupt, 0.1, cs), SampleStatus::INVALID_PLAN);
    corrupt = plan; corrupt.segments[0].u1 = corrupt.segments[0].u0; EXPECT_EQ(EvaluateCartesianSplineAtArc(corrupt, 1.0, cp), SampleStatus::INVALID_PLAN);
    CartesianSplineRequest bad_req = req; bad_req.limits.v_start_mm_s = 115.0; EXPECT_EQ(PlanCartesianSpline(bad_req, corrupt), CartesianInterpStatus::INFEASIBLE_PROFILE);

    const RatedPayloadEnvelopePod env{10.0, 18.0, 35.0, 35.0, 0.80, 0.25};
    EXPECT_EQ(EvaluateToolPayloadEnvelope(env, {0.0, {}, {}, true, {}}).verdict, PayloadVerdict::VALID);
    EXPECT_EQ(EvaluateToolPayloadEnvelope(env, {8.0, {0.0, 0.0, 250.0}, {0.02, 0.02, 0.02}, true, {}}).verdict, PayloadVerdict::VALID);
    EXPECT_EQ(EvaluateToolPayloadEnvelope(env, {8.0, {250.0, 0.0, 0.0}, {0.02, 0.02, 0.02}, true, {}}).verdict, PayloadVerdict::MOMENT_OVERLOAD);
    EXPECT_EQ(EvaluateToolPayloadEnvelope({10.0, 18.0, 35.0, 35.0, 0.80, 0.05}, {1.0, {}, {}, true, {}}).verdict, PayloadVerdict::INVALID_CONFIG);
    EXPECT_EQ(EvaluateToolPayloadEnvelope(env, {2.0, {}, {}, false, {}}).verdict, PayloadVerdict::INVALID_PAYLOAD);
    EXPECT_EQ(EvaluateToolPayloadEnvelope(env, {2.0, {2.0e5, 0.0, 0.0}, {}, true, {}}).verdict, PayloadVerdict::INVALID_PAYLOAD);
    EXPECT_EQ(EvaluateToolPayloadEnvelope(env, {2.0, {}, {-0.01, 0.0, 0.0}, true, {}}).verdict, PayloadVerdict::INVALID_PAYLOAD);
    EXPECT_EQ(EvaluateToolPayloadEnvelope(env, {0.0, {}, {0.01, 0.01, 0.01}, true, {}}).verdict, PayloadVerdict::NONPHYSICAL_INERTIA);
    EXPECT_EQ(EvaluateToolPayloadEnvelope(env, {4.0, {0.0, 0.0, 50.0}, {0.02, 0.02, 0.10}, true, {}}).verdict, PayloadVerdict::NONPHYSICAL_INERTIA);
    EXPECT_EQ(EvaluateToolPayloadEnvelope(env, {11.5, {}, {}, true, {}}).verdict, PayloadVerdict::MASS_OVERLOAD);
    EXPECT_EQ(EvaluateToolPayloadEnvelope(env, {5.0, {0.0, 0.0, 100.0}, {0.95, 0.95, 0.50}, true, {}}).verdict, PayloadVerdict::INERTIA_OVERLOAD);

    RtCycleTimingWindowPod win{}; RtCycleTimingStatsPod st{};
    EXPECT_FALSE(InitCycleTimingWindow(win, 0ULL)); EXPECT_FALSE(InitCycleTimingWindow(win, 2000000000ULL));
    ASSERT_TRUE(InitCycleTimingWindow(win, 1000000ULL)); EXPECT_FALSE(ComputeCycleTimingStats(win, st));
    bool ov = false; const uint64_t umax = std::numeric_limits<uint64_t>::max();
    EXPECT_EQ(AdvancePhaseLockedDeadlineNs(umax - 500ULL, 1000000ULL, umax - 2000000ULL, ov), umax); EXPECT_FALSE(ov);
    EXPECT_EQ(AdvancePhaseLockedDeadlineNs(10000000ULL, 1000000ULL, umax - 200ULL, ov), umax); EXPECT_TRUE(ov);
    for (uint32_t i = 0; i < 600; ++i) ASSERT_TRUE(RecordCycleTimingNs(win, (i == 550) ? 2300000ULL : 1001000ULL, 15000ULL, i == 550));
    ASSERT_TRUE(ComputeCycleTimingStats(win, st));
    EXPECT_TRUE(st.valid && st.total_cycles == 600ULL && st.sample_count == RT_TIMING_RING_CAPACITY && st.overrun_cycles == 1ULL);
    auto bad_win = win; bad_win.head = 9999u;
    EXPECT_FALSE(RecordCycleTimingNs(bad_win, 1000000ULL, 5000ULL, false)); EXPECT_FALSE(ComputeCycleTimingStats(bad_win, st));
}

TEST(SplinePayloadTimingProperty, CurvatureClampInertiaTriangleAndPhaseLockedDeadlineInvariants) {
    CartesianSplineRequest req{}; req.knot_count = 6;
    req.knots[0] = MakeRpyPose(300.0, -120.0, 200.0, 0.0, 0.1, 0.0); req.knots[1] = MakeRpyPose(360.0, -40.0, 220.0, 0.15, -0.1, 0.2);
    req.knots[2] = MakeRpyPose(430.0, 20.0, 235.0, -0.1, 0.2, 0.45); req.knots[3] = MakeRpyPose(500.0, 45.0, 225.0, 0.2, 0.05, 0.6);
    req.knots[4] = MakeRpyPose(570.0, 15.0, 205.0, 0.05, -0.15, 0.35); req.knots[5] = MakeRpyPose(630.0, -35.0, 190.0, -0.1, 0.0, 0.1);
    req.limits = {0.0, 0.0, 220.0, 700.0, 4000.0}; req.max_centripetal_acc_mm_s2 = 260.0;
    CartesianSplinePlan plan{}; ASSERT_EQ(PlanCartesianSpline(req, plan), CartesianInterpStatus::OK);
    ASSERT_TRUE(plan.velocity_clamped_by_curvature);
    CartesianSample prev{}; ASSERT_EQ(SampleCartesianSpline(plan, 0.0, prev), SampleStatus::OK);
    double chord_sum = 0.0;
    for (double t = 0.001; t <= plan.profile.total_duration; t += 0.001) {
        CartesianSample cur{}; ASSERT_EQ(SampleCartesianSpline(plan, t, cur), SampleStatus::OK);
        EXPECT_LE(cur.path_v_mm_s, plan.effective_const_vel_mm_s + 1.0e-6);
        const double an_sq = std::max(0.0, cur.linear_acc_mm_s2[0] * cur.linear_acc_mm_s2[0] + cur.linear_acc_mm_s2[1] * cur.linear_acc_mm_s2[1] +
                                           cur.linear_acc_mm_s2[2] * cur.linear_acc_mm_s2[2] - cur.path_a_mm_s2 * cur.path_a_mm_s2);
        EXPECT_LE(std::sqrt(an_sq), req.max_centripetal_acc_mm_s2);
        if (cur.path_v_mm_s > 10.0) {
            for (int a = 0; a < 3; ++a) EXPECT_LT(std::fabs(cur.angular_vel_rad_s[a] - prev.angular_vel_rad_s[a]), 0.15);
        }
        chord_sum += std::hypot(cur.pose.xyz_mm[0] - prev.pose.xyz_mm[0], std::hypot(cur.pose.xyz_mm[1] - prev.pose.xyz_mm[1], cur.pose.xyz_mm[2] - prev.pose.xyz_mm[2]));
        prev = cur;
    }
    EXPECT_NEAR(chord_sum, plan.total_arc_length_mm, 0.05);
    CartesianPose pa{}, pb{}; double sub_chord = 0.0; ASSERT_EQ(EvaluateCartesianSplineAtArc(plan, 23.456, pa), SampleStatus::OK);
    for (int i = 1; i <= 200; ++i) {
        ASSERT_EQ(EvaluateCartesianSplineAtArc(plan, 23.456 + 0.05 * i, pb), SampleStatus::OK);
        sub_chord += std::hypot(pb.xyz_mm[0] - pa.xyz_mm[0], std::hypot(pb.xyz_mm[1] - pa.xyz_mm[1], pb.xyz_mm[2] - pa.xyz_mm[2]));
        pa = pb;
    }
    EXPECT_NEAR(sub_chord, 10.0, 1.0e-4);

    const RatedPayloadEnvelopePod env{12.0, 30.0, 45.0, 45.0, 1.2, 0.25};
    for (int i = 1; i <= 20; ++i) {
        const double m = 2.5, a = 0.04 * i, b = 0.06, c = 0.08;
        const double jx = (m / 12.0) * (b * b + c * c), jy = (m / 12.0) * (a * a + c * c), jz = (m / 12.0) * (a * a + b * b);
        EXPECT_EQ(EvaluateToolPayloadEnvelope(env, {m, {15.0, 10.0, 80.0}, {jx, jy, jz}, true, {}}).verdict, PayloadVerdict::VALID);
        EXPECT_EQ(EvaluateToolPayloadEnvelope(env, {m, {15.0, 10.0, 80.0}, {jx, jy, jx + jy + 1.0e-4}, true, {}}).verdict, PayloadVerdict::NONPHYSICAL_INERTIA);
    }

    const uint64_t t0 = 50000000ULL, T = 1000000ULL;
    uint64_t dl = t0; bool ov = false;
    for (uint64_t k = 1; k <= 200; ++k) {
        dl = AdvancePhaseLockedDeadlineNs(dl, T, dl + ((k * 37ULL) % 400000ULL), ov);
        EXPECT_FALSE(ov); EXPECT_EQ(dl, t0 + k * T);
    }
    const uint64_t late_now = dl + 3750000ULL;
    dl = AdvancePhaseLockedDeadlineNs(dl, T, late_now, ov);
    EXPECT_TRUE(ov); EXPECT_EQ(dl, late_now + T);
}

TEST(SplinePayloadTimingFuzz, TenThousandAdversarialInputsZeroCrashAndFailClosed) {
    std::mt19937_64 rng(20261127ULL); std::uniform_real_distribution<double> u_val(-2000.0, 2000.0);
    const double specials[4] = {0.0, std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity()};
    RtCycleTimingWindowPod win{}; (void)InitCycleTimingWindow(win, 1000000ULL);
    for (int iter = 0; iter < 10000; ++iter) {
        RatedPayloadEnvelopePod env{u_val(rng), u_val(rng), u_val(rng), u_val(rng), u_val(rng), 0.25};
        ToolPayloadPod pl{u_val(rng), {u_val(rng), u_val(rng), u_val(rng)},
                          {std::fabs(u_val(rng)) * 1e-3, std::fabs(u_val(rng)) * 1e-3, std::fabs(u_val(rng)) * 1e-3}, (iter % 3) != 0, {}};
        if (iter % 7 == 0) pl.mass_kg = specials[iter % 4];
        const auto ev = EvaluateToolPayloadEnvelope(env, pl);
        if (ev.verdict == PayloadVerdict::VALID) {
            EXPECT_TRUE(ev.velocity_scale > 0.0 && ev.velocity_scale <= 1.0 && ev.accel_jerk_scale > 0.0 && ev.accel_jerk_scale <= 1.0);
        } else {
            EXPECT_TRUE(ev.velocity_scale == 0.0 && ev.accel_jerk_scale == 0.0);
        }
        if (iter % 5 == 0) {
            CartesianSplineRequest sreq{}; sreq.knot_count = static_cast<uint8_t>(iter % 36);
            for (uint8_t k = 0; k < std::min<uint8_t>(sreq.knot_count, 8u); ++k) {
                sreq.knots[k] = MakeRpyPose(u_val(rng), u_val(rng), u_val(rng), 0.01 * u_val(rng), 0.01 * u_val(rng), 0.01 * u_val(rng));
                if (iter % 25 == 0) sreq.knots[k].xyz_mm[0] = specials[iter % 4];
            }
            sreq.limits = {0.0, 0.0, std::fabs(u_val(rng)) + 1.0, std::fabs(u_val(rng)) + 1.0, std::fabs(u_val(rng)) + 1.0};
            sreq.max_centripetal_acc_mm_s2 = (iter % 15 == 0) ? -5.0 : 1500.0;
            CartesianSplinePlan sp{};
            if (PlanCartesianSpline(sreq, sp) == CartesianInterpStatus::OK) {
                CartesianSample smp{}; EXPECT_EQ(SampleCartesianSpline(sp, 0.5 * sp.profile.total_duration, smp), SampleStatus::OK);
            } else EXPECT_FALSE(sp.valid);
        }
        bool ov = false;
        (void)AdvancePhaseLockedDeadlineNs(static_cast<uint64_t>(iter) * 1000ULL, 1000000ULL, static_cast<uint64_t>(iter) * 1200ULL, ov);
        (void)RecordCycleTimingNs(win, 995000ULL + (iter % 40000ULL), 12000ULL, ov);
    }
    RtCycleTimingStatsPod stats{}; ASSERT_TRUE(ComputeCycleTimingStats(win, stats)); EXPECT_TRUE(stats.valid);
}

TEST(SplinePayloadTimingBench, RtSamplingPayloadAndTimingP99Under10Microseconds) {
    CartesianSplineRequest req{}; req.knot_count = 12;
    for (uint8_t k = 0; k < req.knot_count; ++k) req.knots[k] = MakeRpyPose(300.0 + 25.0 * k, 40.0 * std::sin(0.4 * k), 200.0 + 10.0 * std::cos(0.3 * k), 0.04 * k, -0.03 * k, 0.05 * k);
    req.limits = {0.0, 0.0, 150.0, 800.0, 5000.0};
    CartesianSplinePlan plan{}; ASSERT_EQ(PlanCartesianSpline(req, plan), CartesianInterpStatus::OK);
    const RatedPayloadEnvelopePod env{10.0, 25.0, 35.0, 35.0, 0.80, 0.25};
    const ToolPayloadPod pl{4.2, {15.0, -10.0, 140.0}, {0.04, 0.04, 0.02}, true, {}};
    RtCycleTimingWindowPod win{}; ASSERT_TRUE(InitCycleTimingWindow(win, 1000000ULL));

    constexpr int kN = 10000;
    std::vector<int64_t> spl_ns(kN), safe_ns(kN);
    CartesianSample smp{}; double sink = 0.0;
    for (int w = 0; w < 64; ++w) (void)SampleCartesianSpline(plan, 0.01 * w, smp);
    for (int i = 0; i < kN; ++i) {
        const double t = (plan.profile.total_duration * (i % 1000)) / 1000.0;
        const auto t0 = std::chrono::steady_clock::now();
        ASSERT_EQ(SampleCartesianSpline(plan, t, smp), SampleStatus::OK);
        const auto t1 = std::chrono::steady_clock::now();
        const auto ev = EvaluateToolPayloadEnvelope(env, pl);
        ASSERT_EQ(ev.verdict, PayloadVerdict::VALID);
        ASSERT_TRUE(RecordCycleTimingNs(win, 1000000ULL, 8000ULL, false));
        const auto t2 = std::chrono::steady_clock::now();
        sink += smp.pose.xyz_mm[0] + ev.utilization_ratio;
        spl_ns[i] = std::chrono::duration_cast<std::chrono::nanoseconds>(t1 - t0).count();
        safe_ns[i] = std::chrono::duration_cast<std::chrono::nanoseconds>(t2 - t1).count();
    }
    EXPECT_TRUE(std::isfinite(sink));
    std::sort(spl_ns.begin(), spl_ns.end()); std::sort(safe_ns.begin(), safe_ns.end());
    EXPECT_LT(spl_ns[static_cast<std::size_t>(0.99 * kN)], 10000);
    EXPECT_LT(safe_ns[static_cast<std::size_t>(0.99 * kN)], 10000);
}

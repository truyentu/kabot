#include "robotcore/trajectory/DoubleSScalar.hpp"
#include "robotcore/trajectory/VelocityLookAhead.hpp"
#include <gtest/gtest.h>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstring>
#include <cstdint>
#include <iostream>
#include <limits>
#include <random>
#include <vector>

namespace robotcore::trajectory {
namespace {
constexpr double kPi = 3.14159265358979323846;

double SimpsonVelocityIntegral(const DoubleSScalarPlan& plan, int n_even = 400) {
    if (plan.total_duration == 0.0) return 0.0;
    const double h = plan.total_duration / static_cast<double>(n_even);
    DoubleSScalarSample s{}; double sum = 0.0;
    for (int i = 0; i <= n_even; ++i) {
        const double t = (i == n_even) ? plan.total_duration : (h * static_cast<double>(i));
        EXPECT_EQ(Sample(plan, t, s), SampleStatus::OK);
        sum += ((i == 0 || i == n_even) ? 1.0 : ((i % 2 == 1) ? 4.0 : 2.0)) * s.v;
    }
    return sum * (h / 3.0);
}

TEST(BoundarySAndLookAheadUnit, BoundaryDoubleSRegimesForwardReverseConstantAndFailClosed) {
    DoubleSScalarPlan pf{}, pr{}, pb{}, pc{}, pz{};
    ASSERT_EQ(PlanBoundarySpeeds({10.0, 110.0, 20.0, 30.0, 80.0, 200.0, 1000.0}, pf), PlanStatus::OK);
    ASSERT_EQ(PlanBoundarySpeeds({110.0, 10.0, 20.0, 30.0, 80.0, 200.0, 1000.0}, pr), PlanStatus::OK);
    ASSERT_TRUE(pf.valid && pr.valid);
    EXPECT_NEAR(pf.total_duration, pr.total_duration, 1e-12); EXPECT_NEAR(pf.peak_velocity, 80.0, 1e-9);
    DoubleSScalarSample s0{}, se{}, sr0{}, sre{};
    ASSERT_EQ(Sample(pf, 0.0, s0), SampleStatus::OK); ASSERT_EQ(Sample(pf, pf.total_duration, se), SampleStatus::OK);
    EXPECT_DOUBLE_EQ(s0.q, 10.0); EXPECT_DOUBLE_EQ(s0.v, 20.0); EXPECT_DOUBLE_EQ(s0.a, 0.0);
    EXPECT_DOUBLE_EQ(se.q, 110.0); EXPECT_DOUBLE_EQ(se.v, 30.0); EXPECT_DOUBLE_EQ(se.a, 0.0);
    ASSERT_EQ(Sample(pr, 0.0, sr0), SampleStatus::OK); ASSERT_EQ(Sample(pr, pr.total_duration, sre), SampleStatus::OK);
    EXPECT_DOUBLE_EQ(sr0.q, 110.0); EXPECT_DOUBLE_EQ(sr0.v, -20.0);
    EXPECT_DOUBLE_EQ(sre.q, 10.0); EXPECT_DOUBLE_EQ(sre.v, -30.0);
    EXPECT_NEAR(SimpsonVelocityIntegral(pf), 100.0, 1e-5); EXPECT_NEAR(SimpsonVelocityIntegral(pr), -100.0, 1e-5);

    ASSERT_EQ(PlanBoundarySpeeds({0.0, 5.0, 10.0, 12.0, 100.0, 200.0, 1000.0}, pb), PlanStatus::OK);
    EXPECT_LT(pb.peak_velocity, 100.0); EXPECT_GE(pb.peak_velocity, 12.0); EXPECT_NEAR(SimpsonVelocityIntegral(pb), 5.0, 1e-6);
    ASSERT_EQ(PlanBoundarySpeeds({-4.0, 16.0, 50.0, 50.0, 50.0, 200.0, 1000.0}, pc), PlanStatus::OK);
    EXPECT_NEAR(pc.total_duration, 0.4, 1e-12); EXPECT_DOUBLE_EQ(pc.peak_acceleration, 0.0);
    ASSERT_EQ(PlanBoundarySpeeds({3.5, 3.5, 0.0, 0.0, 10.0, 20.0, 100.0}, pz), PlanStatus::OK);
    EXPECT_EQ(pz.regime, DoubleSRegime::ZERO); EXPECT_DOUBLE_EQ(pz.total_duration, 0.0);

    // Fail-closed checks (incl. IEEE-754 time-resolution exhaustion at T=1e18 and J=2e13) leave output untouched
    const DoubleSScalarPlan sentinel = pf; DoubleSScalarPlan keep = sentinel;
    const double nan_v = std::numeric_limits<double>::quiet_NaN();
    EXPECT_EQ(PlanBoundarySpeeds({nan_v, 1.0, 0.0, 0.0, 10.0, 20.0, 100.0}, keep), PlanStatus::INVALID_INPUT);
    EXPECT_EQ(PlanBoundarySpeeds({0.0, 10.0, -0.1, 0.0, 10.0, 20.0, 100.0}, keep), PlanStatus::INVALID_LIMITS);
    EXPECT_EQ(PlanBoundarySpeeds({0.0, 10.0, 10.1, 0.0, 10.0, 20.0, 100.0}, keep), PlanStatus::INVALID_LIMITS);
    EXPECT_EQ(PlanBoundarySpeeds({5.0, 5.0, 1.0, 0.0, 10.0, 20.0, 100.0}, keep), PlanStatus::INFEASIBLE_BOUNDARY_SPEED);
    EXPECT_EQ(PlanBoundarySpeeds({0.0, 0.01, 0.0, 50.0, 100.0, 100.0, 500.0}, keep), PlanStatus::INFEASIBLE_BOUNDARY_SPEED);
    EXPECT_EQ(PlanBoundarySpeeds({0.0, 1e18, 0.0, 0.0, 1.0, 1.0, 1.0}, keep), PlanStatus::NUMERICAL_FAULT);
    EXPECT_EQ(PlanBoundarySpeeds({0.0, 1000.0, 0.0, 0.0, 1.0, 1.0, 2e13}, keep), PlanStatus::NUMERICAL_FAULT);
    EXPECT_EQ(PlanBoundarySpeeds({0.0, 100.0, 10.0, 0.0, 10.0, 1000.0, 1e17}, keep), PlanStatus::NUMERICAL_FAULT);
    EXPECT_EQ(std::memcmp(&keep, &sentinel, sizeof(sentinel)), 0);
    EXPECT_STREQ(ToString(PlanStatus::INFEASIBLE_BOUNDARY_SPEED), "INFEASIBLE_BOUNDARY_SPEED");
    EXPECT_STREQ(ToString(DoubleSRegime::BOUNDARY_SPEED), "BOUNDARY_SPEED");
}

TEST(BoundarySAndLookAheadUnit, LookAheadCornersMicroSegmentsOverflowGuardAndFailClosed) {
    EXPECT_NEAR(CornerAngle(1, 0, 0, 1, 0, 0), 0.0, 1e-12);
    EXPECT_NEAR(CornerAngle(1, 0, 0, 0, 1, 0), 0.5 * kPi, 1e-12);
    EXPECT_NEAR(CornerAngle(1, 0, 0, -1, 0, 0), kPi, 1e-12);
    EXPECT_DOUBLE_EQ(MaxCornerVelocity(kPi, 500.0, 5000.0, 0.5), 0.0);
    EXPECT_GT(MaxCornerVelocity(0.0, 500.0, 5000.0, 0.5), 1e100);

    // 0-ULP micro-segment & intermediate-overflow regression checks
    const double v_micro = MaxReachableVelocity(7.0, 1.0e-8, 100.0, 1000.0);
    EXPECT_LE(TransitionDistance(7.0, v_micro, 100.0, 1000.0), 1.0e-8);
    std::array<LookAheadSegment, 2> micro_segs{{{9.995e-11, 1, 0, 0, 100, 100, 1000, 0, 0, 0},
                                                {100.0, 1, 0, 0, 100, 100, 1000, 0, 0, 0}}};
    EXPECT_EQ(OptimizeVelocityLookAhead(micro_segs.data(), micro_segs.size(), 0.1, 0.0, 0.5), LookAheadStatus::OK);
    const double v_huge = MaxReachableVelocity(0.0, 1e160, 1e120, 1e60);
    EXPECT_GT(v_huge, 1e126); EXPECT_LT(v_huge, 1e127);

    std::array<LookAheadSegment, 4> segs{{
        {20.0, 1, 0, 0, 100.0, 500.0, 5000.0, 0, 0, 0}, {20.0, 1, 0, 0, 100.0, 500.0, 5000.0, 0, 0, 0},
        {30.0, 0, 1, 0, 100.0, 500.0, 5000.0, 0, 0, 0}, {15.0, 0, -1, 0, 100.0, 500.0, 5000.0, 0, 0, 0},
    }};
    ASSERT_EQ(OptimizeVelocityLookAhead(segs.data(), segs.size(), 0.0, 0.0, 0.5), LookAheadStatus::OK);
    EXPECT_DOUBLE_EQ(segs[0].v_start, 0.0); EXPECT_GT(segs[0].v_end, 50.0);
    EXPECT_DOUBLE_EQ(segs[0].v_end, segs[1].v_start); EXPECT_LT(segs[1].v_end, segs[0].v_end);
    EXPECT_DOUBLE_EQ(segs[2].v_end, 0.0); EXPECT_DOUBLE_EQ(segs[3].v_start, 0.0); EXPECT_DOUBLE_EQ(segs[3].v_end, 0.0);
    for (const auto& s : segs) {
        DoubleSScalarPlan sp{};
        ASSERT_EQ(PlanBoundarySpeeds({0.0, s.length, s.v_start, s.v_end, s.v_max, s.a_max, s.j_max}, sp), PlanStatus::OK);
        EXPECT_NEAR(sp.peak_velocity, s.v_cruise, 1e-9);
    }

    const auto saved = segs;
    EXPECT_EQ(OptimizeVelocityLookAhead(nullptr, 1), LookAheadStatus::INVALID_INPUT);
    EXPECT_EQ(OptimizeVelocityLookAhead(segs.data(), 0), LookAheadStatus::INVALID_INPUT);
    EXPECT_EQ(OptimizeVelocityLookAhead(segs.data(), MAX_LOOKAHEAD_SEGMENTS + 1), LookAheadStatus::CAPACITY_EXCEEDED);
    EXPECT_EQ(OptimizeVelocityLookAhead(segs.data(), segs.size(), -1.0, 0.0), LookAheadStatus::INVALID_BOUNDARY_SPEED);
    EXPECT_EQ(OptimizeVelocityLookAhead(segs.data(), segs.size(), 200.0, 0.0), LookAheadStatus::INVALID_BOUNDARY_SPEED);
    EXPECT_EQ(std::memcmp(segs.data(), saved.data(), sizeof(saved)), 0);
    std::array<LookAheadSegment, 1> short_seg{{{5.0, 1, 0, 0, 100.0, 500.0, 5000.0, 1.1, 2.2, 3.3}}};
    const auto short_saved = short_seg;
    EXPECT_EQ(OptimizeVelocityLookAhead(short_seg.data(), 1, 100.0, 0.0), LookAheadStatus::INFEASIBLE_BOUNDARY_SPEED);
    EXPECT_EQ(std::memcmp(short_seg.data(), short_saved.data(), sizeof(short_saved)), 0);
    auto bad_dir = segs; bad_dir[1].dx = 0.0; bad_dir[1].dy = 0.0; bad_dir[1].dz = 0.0;
    const auto bad_saved = bad_dir;
    EXPECT_EQ(OptimizeVelocityLookAhead(bad_dir.data(), bad_dir.size()), LookAheadStatus::INVALID_DIRECTION);
    EXPECT_EQ(std::memcmp(bad_dir.data(), bad_saved.data(), sizeof(bad_saved)), 0);
    EXPECT_STREQ(ToString(LookAheadStatus::OK), "OK");
    EXPECT_STREQ(ToString(LookAheadStatus::INFEASIBLE_BOUNDARY_SPEED), "INFEASIBLE_BOUNDARY_SPEED");
}

TEST(BoundarySAndLookAheadPropertyFuzzAndTiming, ExactFeasibilityChain10kFuzzAndTiming) {
    std::mt19937_64 rng(0xB1202AULL);
    std::uniform_real_distribution<double> u_len(0.2, 80.0), u_v(20.0, 250.0), u_a(100.0, 1500.0), u_j(500.0, 10000.0), u_d(-1.0, 1.0);

    for (int p = 0; p < 200; ++p) {
        std::array<LookAheadSegment, 12> path{};
        for (auto& s : path) {
            double dx = u_d(rng), dy = u_d(rng), dz = u_d(rng);
            const double n = std::hypot(dx, std::hypot(dy, dz));
            if (n < 1e-3) { dx = 1.0; dy = 0.0; dz = 0.0; } else { dx /= n; dy /= n; dz /= n; }
            s = {u_len(rng), dx, dy, dz, u_v(rng), u_a(rng), u_j(rng), 0.0, 0.0, 0.0};
        }
        ASSERT_EQ(OptimizeVelocityLookAhead(path.data(), path.size(), 0.0, 0.0, 0.3), LookAheadStatus::OK);
        ASSERT_DOUBLE_EQ(path.front().v_start, 0.0); ASSERT_DOUBLE_EQ(path.back().v_end, 0.0);
        for (std::size_t i = 0; i < path.size(); ++i) {
            if (i + 1 < path.size()) ASSERT_DOUBLE_EQ(path[i].v_end, path[i + 1].v_start);
            ASSERT_LE(TransitionDistance(path[i].v_start, path[i].v_end, path[i].a_max, path[i].j_max), path[i].length);
            DoubleSScalarPlan sp{};
            ASSERT_EQ(PlanBoundarySpeeds({0.0, path[i].length, path[i].v_start, path[i].v_end, path[i].v_max, path[i].a_max, path[i].j_max}, sp), PlanStatus::OK);
            ASSERT_LE(sp.peak_velocity, path[i].v_max * (1.0 + 1e-9));
            ASSERT_LE(sp.peak_acceleration, path[i].a_max * (1.0 + 1e-9));
        }
    }

    const double bad_vals[5] = {std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity(),
                                -std::numeric_limits<double>::infinity(), -5.0, 1e305};
    int ds_ok = 0, ds_fail = 0, la_ok = 0, la_fail = 0;
    DoubleSScalarPlan ds_sent{}; ds_sent.q0 = -99.0; ds_sent.peak_velocity = 12.34;
    for (int i = 0; i < 10000; ++i) {
        DoubleSBoundaryRequest req{0.0, u_len(rng), 0.2 * u_v(rng), 0.2 * u_v(rng), u_v(rng), u_a(rng), u_j(rng)};
        req.v0 = std::min(req.v0, req.v_max); req.v1 = std::min(req.v1, req.v_max);
        if (i % 4 == 1) req.q1 = bad_vals[i % 5];
        else if (i % 4 == 2) req.v0 = bad_vals[i % 5];
        else if (i % 4 == 3) req.a_max = bad_vals[i % 5];
        DoubleSScalarPlan dp = ds_sent;
        if (PlanBoundarySpeeds(req, dp) == PlanStatus::OK) {
            ++ds_ok; DoubleSScalarSample sm{};
            ASSERT_EQ(Sample(dp, 0.5 * dp.total_duration, sm), SampleStatus::OK);
            ASSERT_TRUE(std::isfinite(sm.q) && std::isfinite(sm.v) && std::isfinite(sm.a));
        } else { ++ds_fail; ASSERT_EQ(std::memcmp(&dp, &ds_sent, sizeof(ds_sent)), 0); }

        std::array<LookAheadSegment, 4> segs{{
            {u_len(rng), 1, 0, 0, u_v(rng), u_a(rng), u_j(rng), 7.7, 8.8, 9.9},
            {u_len(rng), 0, 1, 0, u_v(rng), u_a(rng), u_j(rng), 7.7, 8.8, 9.9},
            {u_len(rng), 0, 0, 1, u_v(rng), u_a(rng), u_j(rng), 7.7, 8.8, 9.9},
            {u_len(rng), 1, 0, 0, u_v(rng), u_a(rng), u_j(rng), 7.7, 8.8, 9.9},
        }};
        if (i % 3 == 1) segs[i % 4].length = bad_vals[i % 5];
        else if (i % 3 == 2) {
            if (i % 2 == 0) segs[i % 4].a_max = bad_vals[i % 5];
            else { segs[i % 4].dx = bad_vals[i % 3]; segs[i % 4].dy = 0.0; segs[i % 4].dz = 0.0; }
        }
        const auto segs_sent = segs;
        if (OptimizeVelocityLookAhead(segs.data(), segs.size(), 0.0, 0.0, (i % 19 == 0) ? bad_vals[i % 5] : 0.5) == LookAheadStatus::OK) {
            ++la_ok;
            for (const auto& s : segs) ASSERT_TRUE(std::isfinite(s.v_start) && std::isfinite(s.v_end) && std::isfinite(s.v_cruise));
        } else { ++la_fail; ASSERT_EQ(std::memcmp(segs.data(), segs_sent.data(), sizeof(segs_sent)), 0); }
    }
    EXPECT_GT(ds_ok, 1000); EXPECT_GT(ds_fail, 5000); EXPECT_GT(la_ok, 2500); EXPECT_GT(la_fail, 5000);

    // Timing: RT Sample(BOUNDARY_SPEED) < 50 us, PlanBoundarySpeeds < 50 us, Non-RT 16-seg LookAhead < 100 us
    volatile double sink = 0.0;
    DoubleSScalarPlan tp{}; DoubleSScalarSample ts{};
    for (int w = 0; w < 2000; ++w) { (void)PlanBoundarySpeeds({0.0, 25.0, 15.0, 20.0, 120.0, 500.0, 4000.0}, tp); sink += tp.total_duration; }
    std::array<LookAheadSegment, 16> bench_segs{};
    for (std::size_t k = 0; k < 16; ++k) bench_segs[k] = {15.0, (k % 2 == 0) ? 1.0 : 0.70710678, (k % 2 == 0) ? 0.0 : 0.70710678, 0.0, 150.0, 600.0, 5000.0, 0, 0, 0};
    std::vector<int64_t> ds_ns(5000), sm_ns(5000), la_ns(5000);
    for (std::size_t i = 0; i < ds_ns.size(); ++i) {
        const auto t0 = std::chrono::steady_clock::now();
        const auto st = PlanBoundarySpeeds({0.0, 12.0, 15.0, 25.0, 150.0, 500.0, 4000.0}, tp);
        const auto t1 = std::chrono::steady_clock::now();
        ASSERT_EQ(st, PlanStatus::OK); sink += tp.peak_velocity;
        ds_ns[i] = std::chrono::duration_cast<std::chrono::nanoseconds>(t1 - t0).count();
        const auto t2 = std::chrono::steady_clock::now();
        const auto sst = Sample(tp, 0.5 * tp.total_duration, ts);
        const auto t3 = std::chrono::steady_clock::now();
        ASSERT_EQ(sst, SampleStatus::OK); sink += ts.v;
        sm_ns[i] = std::chrono::duration_cast<std::chrono::nanoseconds>(t3 - t2).count();
    }
    for (std::size_t i = 0; i < la_ns.size(); ++i) {
        const auto t0 = std::chrono::steady_clock::now();
        const auto st = OptimizeVelocityLookAhead(bench_segs.data(), bench_segs.size(), 0.0, 0.0, 0.5);
        const auto t1 = std::chrono::steady_clock::now();
        ASSERT_EQ(st, LookAheadStatus::OK); sink += bench_segs[7].v_cruise;
        la_ns[i] = std::chrono::duration_cast<std::chrono::nanoseconds>(t1 - t0).count();
    }
    (void)sink;
    std::sort(ds_ns.begin(), ds_ns.end()); std::sort(sm_ns.begin(), sm_ns.end()); std::sort(la_ns.begin(), la_ns.end());
    std::cout << "[B12U2_TIMING_NS] sample_p99=" << sm_ns[4950] << " boundary_ds_p50=" << ds_ns[2500]
              << " boundary_ds_p99=" << ds_ns[4950] << " lookahead16_p50=" << la_ns[2500] << " lookahead16_p99=" << la_ns[4950] << "\n";
    EXPECT_LT(sm_ns[4950], 50000); EXPECT_LT(ds_ns[4950], 50000); EXPECT_LT(la_ns[4950], 100000);
}

}  // namespace
}  // namespace robotcore::trajectory

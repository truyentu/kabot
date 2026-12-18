#include "../src/trajectory/DoubleSScalar.hpp"

#include <gtest/gtest.h>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <limits>
#include <random>
#include <utility>
#include <vector>

using namespace robotcore::trajectory;

namespace {

constexpr double RAD_TO_DEG = 180.0 / 3.14159265358979323846;

double Ulp(double v) {
    const double mag = std::abs(v);
    return std::max(mag - std::nextafter(mag, 0.0), std::numeric_limits<double>::denorm_min());
}

void ExpectSampleEq(const DoubleSScalarSample& a, const DoubleSScalarSample& b) {
    EXPECT_DOUBLE_EQ(a.q, b.q); EXPECT_DOUBLE_EQ(a.v, b.v);
    EXPECT_DOUBLE_EQ(a.a, b.a); EXPECT_DOUBLE_EQ(a.j, b.j);
}

void ExpectPlanEq(const DoubleSScalarPlan& a, const DoubleSScalarPlan& b) {
    EXPECT_EQ(a.valid, b.valid); EXPECT_EQ(a.regime, b.regime);
    EXPECT_DOUBLE_EQ(a.q0, b.q0); EXPECT_DOUBLE_EQ(a.q1, b.q1);
    EXPECT_DOUBLE_EQ(a.direction, b.direction);
    EXPECT_DOUBLE_EQ(a.total_duration, b.total_duration);
    EXPECT_DOUBLE_EQ(a.peak_velocity, b.peak_velocity);
    EXPECT_DOUBLE_EQ(a.peak_acceleration, b.peak_acceleration);
    EXPECT_EQ(a.phase_durations, b.phase_durations);
    EXPECT_EQ(a.phase_jerk, b.phase_jerk);
    EXPECT_EQ(a.knot_t, b.knot_t); EXPECT_EQ(a.knot_dq, b.knot_dq);
    EXPECT_EQ(a.knot_v, b.knot_v); EXPECT_EQ(a.knot_a, b.knot_a);
}

struct AnalyticFixture {
    const char* name;
    DoubleSScalarRequest req;
    DoubleSRegime expected_regime;
    std::array<double, 7> dur;
    double expected_peak_v, expected_peak_a;
};

// Independent piecewise-constant-jerk evaluator (never reads SUT plan internals).
DoubleSScalarSample OracleEval(const AnalyticFixture& fx, double t) {
    const double dir = (fx.req.q1 >= fx.req.q0) ? 1.0 : -1.0;
    const double sj = (fx.req.q1 == fx.req.q0) ? 0.0 : dir * fx.req.j_max;
    const std::array<double, 7> jerks{sj, 0.0, -sj, 0.0, -sj, 0.0, sj};
    double elapsed = 0.0, dq = 0.0, v = 0.0, a = 0.0;
    for (int k = 0; k < 7; ++k) {
        const double dk = fx.dur[k];
        if (dk == 0.0) continue;
        if (t < elapsed + dk) {
            const double tau = std::max(0.0, t - elapsed);
            dq += v * tau + 0.5 * a * tau * tau + (1.0 / 6.0) * jerks[k] * tau * tau * tau;
            v += a * tau + 0.5 * jerks[k] * tau * tau;
            a += jerks[k] * tau;
            return {fx.req.q0 + dq, v, a, jerks[k]};
        }
        dq += v * dk + 0.5 * a * dk * dk + (1.0 / 6.0) * jerks[k] * dk * dk * dk;
        v += a * dk + 0.5 * jerks[k] * dk * dk;
        a += jerks[k] * dk;
        elapsed += dk;
    }
    return {fx.req.q0 + dq, v, a, 0.0};
}

std::vector<AnalyticFixture> BuildOracleFixtures() {
    const double tj_tri = std::cbrt(1.0 / 16.0);
    const double tj_ctri = std::sqrt(1.0 / 8.0);
    return {
        {"TRI_seed", {0.0, 1.0, 2.0, 4.0, 8.0}, DoubleSRegime::TRI,
         {tj_tri, 0.0, tj_tri, 0.0, tj_tri, 0.0, tj_tri}, 8.0 * tj_tri * tj_tri, 8.0 * tj_tri},
        {"ACC_exact", {0.0, 6.0, 5.0, 4.0, 8.0}, DoubleSRegime::ACC,
         {0.5, 0.5, 0.5, 0.0, 0.5, 0.5, 0.5}, 4.0, 4.0},
        {"CRUISE_TRAP", {0.0, 9.75, 3.0, 4.0, 8.0}, DoubleSRegime::CRUISE_TRAP_ACCEL,
         {0.5, 0.25, 0.5, 2.0, 0.5, 0.25, 0.5}, 3.0, 4.0},
        {"CRUISE_TRI", {0.0, 2.0 + 2.0 * tj_ctri, 1.0, 4.0, 8.0}, DoubleSRegime::CRUISE_TRI_ACCEL,
         {tj_ctri, 0.0, tj_ctri, 2.0, tj_ctri, 0.0, tj_ctri}, 1.0, 8.0 * tj_ctri},
    };
}

AnalyticFixture TransformFixture(const AnalyticFixture& b, const char* tag,
                                 double offset, double scale, bool reflect) {
    AnalyticFixture out = b;
    out.name = tag;
    out.req = {(reflect ? b.req.q1 : b.req.q0) * scale + offset,
               (reflect ? b.req.q0 : b.req.q1) * scale + offset,
               b.req.v_max * scale, b.req.a_max * scale, b.req.j_max * scale};
    out.expected_peak_v = b.expected_peak_v * scale;
    out.expected_peak_a = b.expected_peak_a * scale;
    return out;
}

void VerifyAgainstOracle(const AnalyticFixture& fx) {
    SCOPED_TRACE(fx.name);
    double total_t = 0.0;
    for (double dk : fx.dur) total_t += dk;
    const double d = std::abs(fx.req.q1 - fx.req.q0);
    const double q_mag = std::max(std::abs(fx.req.q0), std::abs(fx.req.q1));
    const double eps_q = 1e-9 * std::max(1.0, d) + 8.0 * Ulp(q_mag);
    const double eps_v = 1e-9 * std::max(1.0, fx.req.v_max);
    const double eps_a = 1e-9 * std::max(1.0, fx.req.a_max);
    const double eps_j = 1e-9 * std::max(1.0, fx.req.j_max);
    const double eps_t = 1e-12 * std::max(1.0, total_t);

    // Fatal pre-flight oracle self-check before testing SUT.
    const auto end_ref = OracleEval(fx, total_t);
    ASSERT_NEAR(end_ref.q, fx.req.q1, eps_q);
    ASSERT_NEAR(end_ref.v, 0.0, eps_v);
    ASSERT_NEAR(end_ref.a, 0.0, eps_a);

    DoubleSScalarPlan plan{};
    ASSERT_EQ(PlanRestToRest(fx.req, plan), PlanStatus::OK);
    ASSERT_TRUE(plan.valid);
    EXPECT_EQ(plan.regime, fx.expected_regime);
    EXPECT_NEAR(plan.total_duration, total_t, eps_t);
    EXPECT_NEAR(plan.peak_velocity, fx.expected_peak_v, eps_v);
    EXPECT_NEAR(plan.peak_acceleration, fx.expected_peak_a, eps_a);
    for (int k = 0; k < 7; ++k) EXPECT_NEAR(plan.phase_durations[k], fx.dur[k], eps_t);

    // Interior fractions per positive phase + two-sided continuity at all 8 boundaries (incl. 0+, T-).
    double t_acc = 0.0;
    for (int k = 0; k < 7; ++k) {
        const double dk = fx.dur[k];
        if (dk > 0.0) {
            for (double frac : {0.125, 0.5, 0.875}) {
                const double t = t_acc + frac * dk;
                DoubleSScalarSample s{};
                ASSERT_EQ(Sample(plan, t, s), SampleStatus::OK);
                const auto ref = OracleEval(fx, t);
                EXPECT_NEAR(s.q, ref.q, eps_q); EXPECT_NEAR(s.v, ref.v, eps_v);
                EXPECT_NEAR(s.a, ref.a, eps_a); EXPECT_NEAR(s.j, ref.j, eps_j);
            }
        }
        t_acc += dk;
        if (t_acc > 0.0 && t_acc < plan.total_duration) {
            DoubleSScalarSample l{}, m{}, r{};
            ASSERT_EQ(Sample(plan, std::nextafter(t_acc, 0.0), l), SampleStatus::OK);
            ASSERT_EQ(Sample(plan, t_acc, m), SampleStatus::OK);
            ASSERT_EQ(Sample(plan, std::nextafter(t_acc, plan.total_duration), r), SampleStatus::OK);
            EXPECT_NEAR(l.q, m.q, eps_q); EXPECT_NEAR(l.v, m.v, eps_v); EXPECT_NEAR(l.a, m.a, eps_a);
            EXPECT_NEAR(r.q, m.q, eps_q); EXPECT_NEAR(r.v, m.v, eps_v); EXPECT_NEAR(r.a, m.a, eps_a);
        }
    }

    const double dir = (fx.req.q1 >= fx.req.q0) ? 1.0 : -1.0;
    DoubleSScalarSample s0{}, sp{}, sm{}, se{};
    ASSERT_EQ(Sample(plan, 0.0, s0), SampleStatus::OK);
    EXPECT_DOUBLE_EQ(s0.q, fx.req.q0); EXPECT_DOUBLE_EQ(s0.v, 0.0);
    EXPECT_DOUBLE_EQ(s0.a, 0.0); EXPECT_DOUBLE_EQ(s0.j, 0.0);
    ASSERT_EQ(Sample(plan, std::nextafter(0.0, plan.total_duration), sp), SampleStatus::OK);
    EXPECT_NEAR(sp.q, s0.q, eps_q); EXPECT_NEAR(sp.v, 0.0, eps_v);
    EXPECT_NEAR(sp.a, 0.0, eps_a); EXPECT_NEAR(sp.j, dir * fx.req.j_max, eps_j);

    const double t_minus = std::nextafter(plan.total_duration, 0.0);
    ASSERT_EQ(Sample(plan, t_minus, sm), SampleStatus::OK);
    const auto ref_m = OracleEval(fx, std::nextafter(total_t, 0.0));
    EXPECT_NEAR(sm.q, ref_m.q, eps_q); EXPECT_NEAR(sm.v, ref_m.v, eps_v);
    EXPECT_NEAR(sm.a, ref_m.a, eps_a); EXPECT_NEAR(sm.j, dir * fx.req.j_max, eps_j);

    ASSERT_EQ(Sample(plan, plan.total_duration, se), SampleStatus::OK);
    EXPECT_DOUBLE_EQ(se.q, fx.req.q1); EXPECT_DOUBLE_EQ(se.v, 0.0);
    EXPECT_DOUBLE_EQ(se.a, 0.0); EXPECT_DOUBLE_EQ(se.j, 0.0);

    double prev_q = fx.req.q0;
    for (int i = 0; i <= 200; ++i) {
        const double t = (i == 200) ? plan.total_duration
                                    : (plan.total_duration * static_cast<double>(i) / 200.0);
        DoubleSScalarSample s{};
        ASSERT_EQ(Sample(plan, t, s), SampleStatus::OK);
        EXPECT_TRUE(std::isfinite(s.q) && std::isfinite(s.v) && std::isfinite(s.a) && std::isfinite(s.j));
        EXPECT_GE((s.q - prev_q) * dir, -eps_q);
        EXPECT_LE(std::abs(s.v), fx.req.v_max + eps_v);
        EXPECT_LE(std::abs(s.a), fx.req.a_max + eps_a);
        EXPECT_LE(std::abs(s.j), fx.req.j_max + eps_j);
        prev_q = s.q;
    }
}

}  // namespace

TEST(DoubleSScalarUnit, IndependentAnalyticOracleAllRegimesAndMetamorphicVariants) {
    for (const auto& base : BuildOracleFixtures()) {
        VerifyAgainstOracle(base);
        VerifyAgainstOracle(TransformFixture(base, "translated_10", 10.0, 1.0, false));
        VerifyAgainstOracle(TransformFixture(base, "reflected", 0.0, 1.0, true));
        VerifyAgainstOracle(TransformFixture(base, "unit_deg", 0.0, RAD_TO_DEG, false));
        VerifyAgainstOracle(TransformFixture(base, "large_offset", 1000.0, 1.0, false));
    }
}

TEST(DoubleSScalarUnit, ZeroDistanceRestMoveAndStatusStrings) {
    DoubleSScalarPlan plan{};
    ASSERT_EQ(PlanRestToRest({3.5, 3.5, 2.0, 4.0, 8.0}, plan), PlanStatus::OK);
    EXPECT_TRUE(plan.valid); EXPECT_EQ(plan.regime, DoubleSRegime::ZERO);
    EXPECT_DOUBLE_EQ(plan.total_duration, 0.0);
    DoubleSScalarSample s{};
    ASSERT_EQ(Sample(plan, 0.0, s), SampleStatus::OK);
    ExpectSampleEq(s, {3.5, 0.0, 0.0, 0.0});

    const DoubleSScalarSample sentinel{99.0, 88.0, 77.0, 66.0};
    DoubleSScalarSample out = sentinel;
    EXPECT_EQ(Sample(plan, -1e-12, out), SampleStatus::OUT_OF_RANGE); ExpectSampleEq(out, sentinel);
    EXPECT_EQ(Sample(plan, 1e-12, out), SampleStatus::OUT_OF_RANGE); ExpectSampleEq(out, sentinel);

    const std::pair<PlanStatus, const char*> ps_map[] = {
        {PlanStatus::OK, "OK"}, {PlanStatus::INVALID_INPUT, "INVALID_INPUT"},
        {PlanStatus::INVALID_LIMITS, "INVALID_LIMITS"}, {PlanStatus::NUMERICAL_OVERFLOW, "NUMERICAL_OVERFLOW"},
        {PlanStatus::NUMERICAL_FAULT, "NUMERICAL_FAULT"}, {static_cast<PlanStatus>(255), "UNKNOWN"}};
    for (const auto& kv : ps_map) EXPECT_STREQ(ToString(kv.first), kv.second);
    const std::pair<SampleStatus, const char*> ss_map[] = {
        {SampleStatus::OK, "OK"}, {SampleStatus::INVALID_PLAN, "INVALID_PLAN"},
        {SampleStatus::NONFINITE_TIME, "NONFINITE_TIME"}, {SampleStatus::OUT_OF_RANGE, "OUT_OF_RANGE"},
        {SampleStatus::NUMERICAL_FAULT, "NUMERICAL_FAULT"}, {static_cast<SampleStatus>(255), "UNKNOWN"}};
    for (const auto& kv : ss_map) EXPECT_STREQ(ToString(kv.first), kv.second);
    const std::pair<DoubleSRegime, const char*> rg_map[] = {
        {DoubleSRegime::INVALID, "INVALID"}, {DoubleSRegime::ZERO, "ZERO"}, {DoubleSRegime::TRI, "TRI"},
        {DoubleSRegime::ACC, "ACC"}, {DoubleSRegime::CRUISE_TRI_ACCEL, "CRUISE_TRI_ACCEL"},
        {DoubleSRegime::CRUISE_TRAP_ACCEL, "CRUISE_TRAP_ACCEL"}, {static_cast<DoubleSRegime>(255), "UNKNOWN"}};
    for (const auto& kv : rg_map) EXPECT_STREQ(ToString(kv.first), kv.second);
}

TEST(DoubleSScalarUnit, FailClosedOnInvalidInputsCollapseNonfiniteAndFailedReplan) {
    const double nan_v = std::numeric_limits<double>::quiet_NaN();
    const double inf_v = std::numeric_limits<double>::infinity();
    const double max_v = std::numeric_limits<double>::max();
    const DoubleSScalarSample sentinel{12.3, -4.5, 6.7, -8.9};

    DoubleSScalarSample out = sentinel;
    EXPECT_EQ(Sample(DoubleSScalarPlan{}, 0.0, out), SampleStatus::INVALID_PLAN);
    ExpectSampleEq(out, sentinel);

    DoubleSScalarPlan plan{};
    ASSERT_EQ(PlanRestToRest({1.0, 2.0, 2.0, 4.0, 8.0}, plan), PlanStatus::OK);
    const DoubleSScalarPlan saved = plan;

    for (double bad_t : {nan_v, inf_v, -inf_v}) {
        out = sentinel;
        EXPECT_EQ(Sample(plan, bad_t, out), SampleStatus::NONFINITE_TIME);
        ExpectSampleEq(out, sentinel);
    }
    for (double oor : {-1.0, -1e-15, std::nextafter(plan.total_duration, inf_v), plan.total_duration + 1.0}) {
        out = sentinel;
        EXPECT_EQ(Sample(plan, oor, out), SampleStatus::OUT_OF_RANGE);
        ExpectSampleEq(out, sentinel);
    }

    // Includes IEEE-754 phase-time collapse cases (q1=1e18, j=2e13) and overflow/underflow.
    const std::vector<std::pair<DoubleSScalarRequest, PlanStatus>> bad_reqs = {
        {{nan_v, 1.0, 2.0, 4.0, 8.0}, PlanStatus::INVALID_INPUT},
        {{0.0, inf_v, 2.0, 4.0, 8.0}, PlanStatus::INVALID_INPUT},
        {{0.0, 1.0, 0.0, 4.0, 8.0}, PlanStatus::INVALID_LIMITS},
        {{0.0, 1.0, -1.0, 4.0, 8.0}, PlanStatus::INVALID_LIMITS},
        {{0.0, 1.0, 2.0, 0.0, 8.0}, PlanStatus::INVALID_LIMITS},
        {{0.0, 1.0, 2.0, 4.0, -8.0}, PlanStatus::INVALID_LIMITS},
        {{0.0, 1.0, nan_v, 4.0, 8.0}, PlanStatus::INVALID_LIMITS},
        {{-max_v, max_v, 2.0, 4.0, 8.0}, PlanStatus::NUMERICAL_OVERFLOW},
        {{0.0, 1e-320, 1.0, 1.0, 1e30}, PlanStatus::NUMERICAL_FAULT},
        {{0.0, 1e18, 1.0, 1.0, 1.0}, PlanStatus::NUMERICAL_FAULT},
        {{0.0, 1000.0, 1.0, 1.0, 2e13}, PlanStatus::NUMERICAL_FAULT},
    };
    for (const auto& item : bad_reqs) {
        EXPECT_EQ(PlanRestToRest(item.first, plan), item.second);
        ExpectPlanEq(plan, saved);
    }

    // Corrupted plan invariants fail closed without modifying out.
    auto check_corrupt = [&](auto mutator, double t, SampleStatus expected) {
        DoubleSScalarPlan c = saved;
        mutator(c);
        out = sentinel;
        EXPECT_EQ(Sample(c, t, out), expected);
        ExpectSampleEq(out, sentinel);
    };
    check_corrupt([&](auto& c) { c.total_duration = nan_v; }, 0.0, SampleStatus::INVALID_PLAN);
    check_corrupt([&](auto& c) { c.knot_t[7] = 0.0; }, 0.5 * saved.total_duration, SampleStatus::INVALID_PLAN);
    check_corrupt([&](auto& c) { c.knot_t[1] = -5.0; }, 0.5 * saved.total_duration, SampleStatus::INVALID_PLAN);
    check_corrupt([&](auto& c) { c.knot_t[1] = 5.0; }, 0.5 * saved.total_duration, SampleStatus::INVALID_PLAN);
    check_corrupt([&](auto& c) { c.knot_t[1] = nan_v; }, 0.5 * saved.total_duration, SampleStatus::INVALID_PLAN);
    check_corrupt([&](auto& c) { c.phase_jerk[0] = nan_v; }, 0.5 * saved.phase_durations[0], SampleStatus::NUMERICAL_FAULT);
}

TEST(DoubleSScalarProperty, RegimeTransitionsBoundsAndIndependentIntegration) {
    struct Lim { double v, a, j; };
    const Lim cfgs[] = {{2.0, 4.0, 8.0}, {3.0, 4.0, 8.0}, {1.0, 4.0, 8.0}, {0.5, 2.0, 20.0}};
    for (const auto& lim : cfgs) {
        const double tj_a = lim.a / lim.j;
        const double ta_v = lim.v / lim.a;
        const double d_acc = 2.0 * lim.a * tj_a * tj_a;
        const double d_ad = (ta_v >= tj_a) ? lim.v * (ta_v + tj_a)
                                           : 2.0 * lim.v * std::sqrt(lim.v / lim.j);
        for (double dist : {1e-6, 0.5 * d_acc, d_acc * (1.0 - 1e-7), d_acc, d_acc * (1.0 + 1e-7),
                            d_ad * (1.0 - 1e-7), d_ad, d_ad * (1.0 + 1e-7), 50.0}) {
            DoubleSScalarPlan plan{};
            ASSERT_EQ(PlanRestToRest({-0.25, -0.25 + dist, lim.v, lim.a, lim.j}, plan), PlanStatus::OK);
            const double eps_q = 1e-9 * std::max(1.0, dist);
            const double eps_v = 1e-9 * std::max(1.0, lim.v);
            const double eps_a = 1e-9 * std::max(1.0, lim.a);
            const double eps_j = 1e-9 * std::max(1.0, lim.j);

            // Independent Simpson quadrature over Sample() outputs (exact for quadratic v, linear a).
            double int_q = 0.0, int_v = 0.0, int_a = 0.0;
            for (int k = 0; k < DOUBLE_S_NUM_PHASES; ++k) {
                const double t0 = plan.knot_t[k], t1 = plan.knot_t[k + 1], h = t1 - t0;
                if (h <= 0.0) continue;
                DoubleSScalarSample sa{}, sm{}, sb{};
                ASSERT_EQ(Sample(plan, t0, sa), SampleStatus::OK);
                ASSERT_EQ(Sample(plan, t0 + 0.5 * h, sm), SampleStatus::OK);
                ASSERT_EQ(Sample(plan, std::nextafter(t1, t0), sb), SampleStatus::OK);
                int_q += (h / 6.0) * (sa.v + 4.0 * sm.v + sb.v);
                int_v += (h / 6.0) * (sa.a + 4.0 * sm.a + sb.a);
                int_a += h * sm.j;
            }
            EXPECT_NEAR(int_q, dist, eps_q);
            EXPECT_NEAR(int_v, 0.0, eps_v);
            EXPECT_NEAR(int_a, 0.0, eps_a);

            DoubleSScalarSample s_minus{};
            ASSERT_EQ(Sample(plan, std::nextafter(plan.total_duration, 0.0), s_minus), SampleStatus::OK);
            EXPECT_NEAR(s_minus.q, -0.25 + dist, eps_q);
            EXPECT_NEAR(s_minus.v, 0.0, eps_v);
            EXPECT_NEAR(s_minus.a, 0.0, eps_a);

            double prev_q = -0.25;
            for (int i = 0; i <= 40; ++i) {
                const double t = (i == 40) ? plan.total_duration
                                           : plan.total_duration * static_cast<double>(i) / 40.0;
                DoubleSScalarSample s{};
                ASSERT_EQ(Sample(plan, t, s), SampleStatus::OK);
                EXPECT_GE(s.q - prev_q, -eps_q);
                EXPECT_LE(std::abs(s.v), lim.v + eps_v);
                EXPECT_LE(std::abs(s.a), lim.a + eps_a);
                EXPECT_LE(std::abs(s.j), lim.j + eps_j);
                prev_q = s.q;
            }
        }
    }
}

TEST(DoubleSScalarFuzz, TenThousandSeededTrialsNeverCrashOrEmitNonfinite) {
    std::mt19937_64 rng(0xE17A5CA1ULL);
    std::uniform_real_distribution<double> u_pos(-100.0, 100.0);
    std::uniform_real_distribution<double> u_log(-4.0, 4.0);
    std::uniform_real_distribution<double> u_unit(-0.2, 1.2);
    std::uniform_int_distribution<int> u_spec(0, 5);
    const double specials[] = {0.0, -1.0, std::numeric_limits<double>::quiet_NaN(),
                               std::numeric_limits<double>::infinity(),
                               -std::numeric_limits<double>::infinity(),
                               std::numeric_limits<double>::max()};
    const DoubleSScalarSample sentinel{7.7, -8.8, 9.9, -1.1};
    uint32_t ok_plans = 0, req_spec_hits[6]{}, t_spec_hits[6]{}, ok_samples = 0, oor_samples = 0;

    for (int i = 0; i < 10000; ++i) {
        DoubleSScalarRequest req{u_pos(rng), u_pos(rng), std::pow(10.0, u_log(rng)),
                                 std::pow(10.0, u_log(rng)), std::pow(10.0, u_log(rng))};
        if (i % 10 == 0) {
            const int idx = (i / 10) % 6;
            ++req_spec_hits[idx];
            double* fields[] = {&req.q0, &req.q1, &req.v_max, &req.a_max, &req.j_max};
            *fields[(i / 10) % 5] = specials[idx];
        }
        DoubleSScalarPlan plan{};
        if (PlanRestToRest(req, plan) == PlanStatus::OK) {
            ++ok_plans;
            ASSERT_TRUE(plan.valid);
            double t = u_unit(rng) * plan.total_duration;
            if ((ok_plans % 17u) == 0u) { const int tidx = u_spec(rng); ++t_spec_hits[tidx]; t = specials[tidx]; }
            DoubleSScalarSample s = sentinel;
            const SampleStatus ss = Sample(plan, t, s);
            if (!std::isfinite(t)) { ASSERT_EQ(ss, SampleStatus::NONFINITE_TIME); ExpectSampleEq(s, sentinel); }
            else if (t < 0.0 || t > plan.total_duration) {
                ++oor_samples; ASSERT_EQ(ss, SampleStatus::OUT_OF_RANGE); ExpectSampleEq(s, sentinel);
            } else {
                ++ok_samples; ASSERT_EQ(ss, SampleStatus::OK);
                ASSERT_TRUE(std::isfinite(s.q) && std::isfinite(s.v) && std::isfinite(s.a) && std::isfinite(s.j));
                const double eps_q = 1e-8 * std::max(1.0, std::abs(req.q1 - req.q0)) +
                                     16.0 * Ulp(std::max(std::abs(req.q0), std::abs(req.q1)));
                EXPECT_GE(s.q, std::min(req.q0, req.q1) - eps_q);
                EXPECT_LE(s.q, std::max(req.q0, req.q1) + eps_q);
                EXPECT_LE(std::abs(s.v), req.v_max * (1.0 + 1e-8) + 1e-9);
                EXPECT_LE(std::abs(s.a), req.a_max * (1.0 + 1e-8) + 1e-9);
                EXPECT_LE(std::abs(s.j), req.j_max * (1.0 + 1e-8) + 1e-9);
            }
        } else {
            ASSERT_FALSE(plan.valid);
            DoubleSScalarSample s = sentinel;
            ASSERT_EQ(Sample(plan, 0.0, s), SampleStatus::INVALID_PLAN);
            ExpectSampleEq(s, sentinel);
        }
    }
    EXPECT_GT(ok_plans, 7000u);
    EXPECT_GT(ok_samples, 5000u);
    EXPECT_GT(oor_samples, 500u);
    for (int k = 0; k < 6; ++k) {
        EXPECT_GT(req_spec_hits[k], 100u) << "req_spec=" << k;
        EXPECT_GT(t_spec_hits[k], 40u) << "t_spec=" << k;
    }
}

TEST(DoubleSScalarTiming, SampleHotPathUnderBudget) {
    DoubleSScalarPlan plan{};
    ASSERT_EQ(PlanRestToRest({0.0, 9.75, 3.0, 4.0, 8.0}, plan), PlanStatus::OK);
    DoubleSScalarSample sink{};
    volatile double checksum = 0.0;
    for (int i = 0; i < 5000; ++i) {
        ASSERT_EQ(Sample(plan, plan.total_duration * static_cast<double>(i % 1024) / 1024.0, sink),
                  SampleStatus::OK);
        checksum += sink.q + sink.v + sink.a + sink.j;
    }
    constexpr int N = 100000;
    std::vector<int64_t> samples;
    samples.reserve(N);
    int64_t total_ns = 0;
    for (int i = 0; i < N; ++i) {
        const double t = plan.total_duration * static_cast<double>(i % 4096) / 4096.0;
        const auto t0 = std::chrono::steady_clock::now();
        const SampleStatus st = Sample(plan, t, sink);
        const auto t1 = std::chrono::steady_clock::now();
        ASSERT_EQ(st, SampleStatus::OK);
        checksum += sink.q + sink.v + sink.a + sink.j;
        const int64_t dt_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(t1 - t0).count();
        total_ns += dt_ns;
        samples.push_back(dt_ns);
    }
    EXPECT_TRUE(std::isfinite(static_cast<double>(checksum)));
    std::sort(samples.begin(), samples.end());
    std::cout << "DOUBLE_S_SCALAR_SAMPLE_NS avg=" << (static_cast<double>(total_ns) / N)
              << " p50=" << samples[N / 2] << " p99=" << samples[99 * N / 100]
              << " p999=" << samples[999 * N / 1000] << " max=" << samples.back() << std::endl;
    EXPECT_LT(samples[N / 2], 10000);
    EXPECT_LT(samples[99 * N / 100], 50000);
}

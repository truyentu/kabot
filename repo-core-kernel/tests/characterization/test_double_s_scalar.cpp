#include "DoubleSCurveProfile.hpp"
#include "LookAheadOptimizer.hpp"
#include "robotcore/trajectory/DoubleSScalar.hpp"
#include "robotcore/trajectory/VelocityLookAhead.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <initializer_list>
#include <limits>
#include <random>
#include <string>
#include <vector>

namespace {

using robot_controller::trajectory::DoubleSCurveProfile;
using robot_controller::trajectory::SCurveState;

constexpr std::array<double, 7> kJerkSigns{1.0, 0.0, -1.0, 0.0, -1.0, 0.0, 1.0};

int g_math_checks = 0;
int g_math_failures = 0;
int g_domain_checks = 0;
int g_domain_failures = 0;
int g_observations = 0;

double Ulp(double x) {
    const double ax = std::fabs(x);
    return std::nextafter(ax, std::numeric_limits<double>::infinity()) - ax;
}

struct Budgets {
    double eps_q;
    double eps_v;
    double eps_a;
    double eps_j;
    double eps_t;
};

Budgets MakeRadBudgets(double q0_rad, double q1_rad, double v_rad, double a_rad, double j_rad, double total_t) {
    const double d = std::fabs(q1_rad - q0_rad);
    const double max_q = std::max(std::fabs(q0_rad), std::fabs(q1_rad));
    return {
        1e-9 * std::max(1.0, d) + 8.0 * Ulp(max_q),
        1e-9 * std::max(1.0, v_rad),
        1e-9 * std::max(1.0, a_rad),
        1e-9 * std::max(1.0, j_rad),
        1e-12 * std::max(1.0, total_t),
    };
}

void MathExpect(bool cond, const char* ctx, const char* msg) {
    ++g_math_checks;
    if (!cond) {
        ++g_math_failures;
        std::fprintf(stderr, "MATH_FAIL [%s]: %s\n", ctx, msg);
    }
}

void MathNear(double actual, double expected, double tol, const char* ctx, const char* label) {
    ++g_math_checks;
    if (!std::isfinite(actual) || !std::isfinite(expected) || !std::isfinite(tol) ||
        tol < 0.0 || !(std::fabs(actual - expected) <= tol)) {
        ++g_math_failures;
        std::fprintf(stderr, "MATH_FAIL [%s]: %s actual=%.15g expected=%.15g diff=%.3e tol=%.3e\n",
                     ctx, label, actual, expected, std::fabs(actual - expected), tol);
    }
}

void DomainExpect(bool cond, const char* label) {
    ++g_domain_checks;
    if (!cond) {
        ++g_domain_failures;
        std::fprintf(stderr, "DOMAIN_FAIL: %s\n", label);
    }
}

// Independent analytic piecewise constant-jerk evaluator (O-A) using Heaviside
// superposition of jerk jumps at phase boundaries:
//   a(t) = sum_p jp * (u0 - u1)
//   v(t) = sum_p jp * (u0^2 - u1^2) / 2
//   q(t) = q0 + sum_p jp * (u0^3 - u1^3) / 6
SCurveState EvalAnalytic(double q0, double dir, double j_mag,
                         const std::array<double, 7>& dur, double t,
                         bool& inside_nonzero_phase) {
    double b = 0.0;
    double q = q0;
    double v = 0.0;
    double a = 0.0;
    double j = 0.0;
    inside_nonzero_phase = false;
    for (std::size_t p = 0; p < 7; ++p) {
        const double b0 = b;
        const double b1 = b + dur[p];
        b = b1;
        if (dur[p] <= 0.0) continue;
        const double jp = dir * kJerkSigns[p] * j_mag;
        const double u0 = (t > b0) ? (t - b0) : 0.0;
        const double u1 = (t > b1) ? (t - b1) : 0.0;
        a += jp * (u0 - u1);
        v += 0.5 * jp * (u0 * u0 - u1 * u1);
        q += (1.0 / 6.0) * jp * (u0 * u0 * u0 - u1 * u1 * u1);
        if (t > b0 && t < b1) {
            j = jp;
            inside_nonzero_phase = true;
        }
    }
    return {q, v, a, j};
}

struct SeedFixture {
    const char* name;
    double d_rad;
    double v_rad;
    double a_rad;
    double j_rad;
    std::array<double, 7> dur;
    double total_t;
    double v_peak;
    double a_peak;
};

void CheckFixtureVariant(const SeedFixture& seed, const char* variant,
                         double q0_rad, double q1_rad, double unit_scale) {
    const std::string ctx_str = std::string(seed.name) + "/" + variant;
    const char* ctx = ctx_str.c_str();
    const double dir = (q1_rad >= q0_rad) ? 1.0 : -1.0;
    const Budgets b = MakeRadBudgets(q0_rad, q1_rad, seed.v_rad, seed.a_rad, seed.j_rad, seed.total_t);

    const double q0 = q0_rad * unit_scale;
    const double q1 = q1_rad * unit_scale;
    const double v_max = seed.v_rad * unit_scale;
    const double a_max = seed.a_rad * unit_scale;
    const double j_max = seed.j_rad * unit_scale;
    const double inv_scale = 1.0 / unit_scale;

    DoubleSCurveProfile prof;
    const bool ok = prof.plan(q0, q1, 0.0, 0.0, v_max, a_max, j_max);
    MathExpect(ok && prof.isValid(), ctx, "plan() must succeed and be valid");
    if (!ok || !prof.isValid()) return;

    const auto& got_d = prof.getPhaseDurations();
    double sum_d = 0.0;
    for (std::size_t p = 0; p < 7; ++p) {
        MathExpect(std::isfinite(got_d[p]) && got_d[p] >= 0.0, ctx, "phase duration finite and >= 0");
        MathNear(got_d[p], seed.dur[p], b.eps_t, ctx, "phase duration vs prescribed");
        sum_d += got_d[p];
    }
    MathNear(prof.getDuration(), seed.total_t, b.eps_t, ctx, "totalDuration vs prescribed");
    MathNear(prof.getDuration(), sum_d, b.eps_t, ctx, "totalDuration vs sum(T_)");
    MathNear(prof.getPeakVelocity() * inv_scale, seed.v_peak, b.eps_v, ctx, "peakVelocity vs prescribed");

    // Unclamped terminal closure via O-A using returned durations + T-minus check
    bool unused_inside = false;
    const SCurveState term_ret = EvalAnalytic(q0_rad, dir, seed.j_rad, got_d, sum_d, unused_inside);
    MathNear(term_ret.position, q1_rad, b.eps_q, ctx, "integrated terminal q (unclamped)");
    MathNear(term_ret.velocity, 0.0, b.eps_v, ctx, "integrated terminal v (unclamped)");
    MathNear(term_ret.acceleration, 0.0, b.eps_a, ctx, "integrated terminal a (unclamped)");

    const double t_minus = std::nextafter(std::min(seed.total_t, prof.getDuration()), 0.0);
    MathExpect(t_minus < prof.getDuration(), ctx, "T-minus strictly precedes prof.getDuration()");
    bool tm_inside = false;
    const SCurveState exp_tm = EvalAnalytic(q0_rad, dir, seed.j_rad, seed.dur, t_minus, tm_inside);
    const SCurveState got_tm = prof.evaluate(t_minus);
    MathNear(got_tm.position * inv_scale, exp_tm.position, b.eps_q, ctx, "T-minus q");
    MathNear(got_tm.velocity * inv_scale, exp_tm.velocity, b.eps_v, ctx, "T-minus v");
    MathNear(got_tm.acceleration * inv_scale, exp_tm.acceleration, b.eps_a, ctx, "T-minus a");
    if (tm_inside) MathNear(got_tm.jerk * inv_scale, exp_tm.jerk, b.eps_j, ctx, "T-minus j (unclamped)");

    // Prescribed phase boundaries, interior fractions (0.125, 0.5, 0.875), and one-sided limits
    std::array<double, 8> bounds{};
    for (std::size_t p = 0; p < 7; ++p) bounds[p + 1] = bounds[p] + seed.dur[p];
    for (std::size_t p = 0; p < 7; ++p) {
        if (seed.dur[p] <= 0.0) continue;
        for (double frac : {0.125, 0.5, 0.875}) {
            const double t = bounds[p] + frac * seed.dur[p];
            bool in_nz = false;
            const SCurveState exp = EvalAnalytic(q0_rad, dir, seed.j_rad, seed.dur, t, in_nz);
            const SCurveState got = prof.evaluate(t);
            MathNear(got.position * inv_scale, exp.position, b.eps_q, ctx, "interior q");
            MathNear(got.velocity * inv_scale, exp.velocity, b.eps_v, ctx, "interior v");
            MathNear(got.acceleration * inv_scale, exp.acceleration, b.eps_a, ctx, "interior a");
            if (in_nz) MathNear(got.jerk * inv_scale, exp.jerk, b.eps_j, ctx, "interior j");
        }
    }
    for (std::size_t k = 0; k < 8; ++k) {
        const double bk = bounds[k];
        const std::array<double, 3> probes{
            std::max(0.0, std::nextafter(bk, -std::numeric_limits<double>::infinity())),
            bk,
            std::min(seed.total_t, std::nextafter(bk, std::numeric_limits<double>::infinity())),
        };
        for (double t : probes) {
            bool in_nz = false;
            const SCurveState exp = EvalAnalytic(q0_rad, dir, seed.j_rad, seed.dur, t, in_nz);
            const SCurveState got = prof.evaluate(t);
            MathNear(got.position * inv_scale, exp.position, b.eps_q, ctx, "boundary q");
            MathNear(got.velocity * inv_scale, exp.velocity, b.eps_v, ctx, "boundary v");
            MathNear(got.acceleration * inv_scale, exp.acceleration, b.eps_a, ctx, "boundary a");
        }
    }

    // Fixed 201-point timeline: oracle comparison, finiteness, monotonicity, and limit bounds
    const double q_lo = std::min(q0_rad, q1_rad);
    const double q_hi = std::max(q0_rad, q1_rad);
    double prev_q = q0_rad;
    for (int i = 0; i <= 200; ++i) {
        const double t = seed.total_t * static_cast<double>(i) / 200.0;
        bool in_nz = false;
        const SCurveState exp = EvalAnalytic(q0_rad, dir, seed.j_rad, seed.dur, t, in_nz);
        const SCurveState got = prof.evaluate(t);
        const double gq = got.position * inv_scale;
        const double gv = got.velocity * inv_scale;
        const double ga = got.acceleration * inv_scale;
        const double gj = got.jerk * inv_scale;
        MathExpect(std::isfinite(gq) && std::isfinite(gv) && std::isfinite(ga) && std::isfinite(gj),
                   ctx, "timeline state finite");
        MathNear(gq, exp.position, b.eps_q, ctx, "timeline q");
        MathNear(gv, exp.velocity, b.eps_v, ctx, "timeline v");
        MathNear(ga, exp.acceleration, b.eps_a, ctx, "timeline a");
        MathExpect(gq >= q_lo - b.eps_q && gq <= q_hi + b.eps_q, ctx, "q within [q0,q1]");
        if (i > 0) MathExpect(dir * (gq - prev_q) >= -b.eps_q, ctx, "q monotonic in direction");
        MathExpect(dir * gv >= -b.eps_v && std::fabs(gv) <= seed.v_rad + b.eps_v, ctx, "v bounds");
        MathExpect(std::fabs(ga) <= seed.a_rad + b.eps_a, ctx, "a bounds");
        MathExpect(std::fabs(gj) <= seed.j_rad + b.eps_j, ctx, "j bounds");
        prev_q = gq;
    }

    // Analytic phase-endpoint a extrema and interior v extrema at a == 0 using returned durations
    double tb = 0.0;
    double max_a_seen = 0.0;
    double max_v_seen = 0.0;
    for (std::size_t p = 0; p < 7; ++p) {
        const double dp = got_d[p];
        const double t0 = tb;
        const double t1 = tb + dp;
        tb = t1;
        if (dp <= 0.0) continue;
        bool in_nz = false;
        const SCurveState s0 = EvalAnalytic(q0_rad, dir, seed.j_rad, got_d, t0, in_nz);
        const SCurveState s1 = EvalAnalytic(q0_rad, dir, seed.j_rad, got_d, t1, in_nz);
        max_a_seen = std::max(max_a_seen, std::max(std::fabs(s0.acceleration), std::fabs(s1.acceleration)));
        max_v_seen = std::max(max_v_seen, std::max(std::fabs(s0.velocity), std::fabs(s1.velocity)));
        const double jp = dir * kJerkSigns[p] * seed.j_rad;
        if (jp != 0.0) {
            const double tau_zero = -s0.acceleration / jp;
            if (tau_zero > 0.0 && tau_zero < dp) {
                const SCurveState sz = EvalAnalytic(q0_rad, dir, seed.j_rad, got_d, t0 + tau_zero, in_nz);
                max_v_seen = std::max(max_v_seen, std::fabs(sz.velocity));
            }
        }
    }
    MathExpect(max_a_seen <= seed.a_rad + b.eps_a, ctx, "analytic max |a| <= A");
    MathNear(max_a_seen, seed.a_peak, b.eps_a, ctx, "analytic peak |a|");
    MathExpect(max_v_seen <= seed.v_rad + b.eps_v, ctx, "analytic max |v| <= V");
    MathNear(max_v_seen, seed.v_peak, b.eps_v, ctx, "analytic peak |v|");
}

bool SelfCheckOracleFixtures(const std::array<SeedFixture, 3>& seeds) {
    const int fail_before = g_math_failures;
    for (const auto& s : seeds) {
        const std::string ctx_str = std::string("ORACLE_SELF_CHECK/") + s.name;
        const char* ctx = ctx_str.c_str();
        const Budgets b = MakeRadBudgets(0.0, s.d_rad, s.v_rad, s.a_rad, s.j_rad, s.total_t);
        bool in_nz = false;
        const SCurveState term = EvalAnalytic(0.0, 1.0, s.j_rad, s.dur, s.total_t, in_nz);
        MathNear(term.position, s.d_rad, b.eps_q, ctx, "oracle terminal q");
        MathNear(term.velocity, 0.0, b.eps_v, ctx, "oracle terminal v");
        MathNear(term.acceleration, 0.0, b.eps_a, ctx, "oracle terminal a");
        const SCurveState at_p1 = EvalAnalytic(0.0, 1.0, s.j_rad, s.dur, s.dur[0], in_nz);
        MathNear(at_p1.acceleration, s.a_peak, b.eps_a, ctx, "oracle known a_peak");
        const double t_acc = s.dur[0] + s.dur[1] + s.dur[2];
        const SCurveState at_p3 = EvalAnalytic(0.0, 1.0, s.j_rad, s.dur, t_acc, in_nz);
        MathNear(at_p3.velocity, s.v_peak, b.eps_v, ctx, "oracle known v_peak");
    }
    return g_math_failures == fail_before;
}

bool RunFixtureSuite() {
    const double tau = std::cbrt(1.0 / 16.0);
    const std::array<SeedFixture, 3> seeds{{
        {"TRI", 1.0, 2.0, 4.0, 8.0, {tau, 0.0, tau, 0.0, tau, 0.0, tau}, 4.0 * tau, 8.0 * tau * tau, 8.0 * tau},
        {"ACC", 1.5, 3.0, 2.0, 8.0, {0.25, 0.5, 0.25, 0.0, 0.25, 0.5, 0.25}, 2.0, 1.5, 2.0},
        {"CRUISE", 3.0, 1.5, 2.0, 8.0, {0.25, 0.5, 0.25, 1.0, 0.25, 0.5, 0.25}, 3.0, 1.5, 2.0},
    }};
    if (!SelfCheckOracleFixtures(seeds)) {
        std::fprintf(stderr, "FATAL: Oracle fixture self-check failed; aborting SUT evaluation\n");
        return false;
    }
    const double rad_to_deg = 180.0 / std::acos(-1.0);
    for (const auto& s : seeds) {
        CheckFixtureVariant(s, "base_rad", 0.0, s.d_rad, 1.0);
        CheckFixtureVariant(s, "translated_q0_10", 10.0, 10.0 + s.d_rad, 1.0);
        CheckFixtureVariant(s, "reflected", 0.0, -s.d_rad, 1.0);
        CheckFixtureVariant(s, "unit_deg", 0.0, s.d_rad, rad_to_deg);
    }
    return true;
}

void RunDomainChecks() {
    // 1. Zero rest move at q = 2.0
    {
        DoubleSCurveProfile p;
        const bool ok = p.plan(2.0, 2.0, 0.0, 0.0, 2.0, 4.0, 8.0);
        DomainExpect(ok && p.isValid() && p.getDuration() == 0.0, "zero rest move valid T=0");
        const auto s = p.evaluate(0.0);
        DomainExpect(s.position == 2.0 && s.velocity == 0.0 && s.acceleration == 0.0 && s.jerk == 0.0,
                     "zero rest move state constant q=2");
    }
    // 2. Equal q with nonzero v0 or v1 rejected
    for (int which = 0; which < 2; ++which) {
        DoubleSCurveProfile p;
        const bool ok = p.plan(2.0, 2.0, which == 0 ? 0.5 : 0.0, which == 1 ? 0.5 : 0.0, 2.0, 4.0, 8.0);
        DomainExpect(!ok && !p.isValid(), "equal q with nonzero boundary speed rejected");
    }
    // 3. Each of 7 plan arguments replaced with NaN / +Inf / -Inf (21 inputs)
    const double bads[3] = {
        std::numeric_limits<double>::quiet_NaN(),
        std::numeric_limits<double>::infinity(),
        -std::numeric_limits<double>::infinity(),
    };
    for (int idx = 0; idx < 7; ++idx) {
        for (double bad : bads) {
            double a[7] = {0.0, 1.0, 0.0, 0.0, 2.0, 4.0, 8.0};
            a[idx] = bad;
            DoubleSCurveProfile p;
            const bool ok = p.plan(a[0], a[1], a[2], a[3], a[4], a[5], a[6]);
            DomainExpect(!ok && !p.isValid(), "nonfinite plan argument rejected");
        }
    }
    // 4. Nonpositive V/A/J rejected (6 inputs)
    for (int idx = 4; idx < 7; ++idx) {
        for (double bad : {0.0, -1.0}) {
            double a[7] = {0.0, 1.0, 0.0, 0.0, 2.0, 4.0, 8.0};
            a[idx] = bad;
            DoubleSCurveProfile p;
            const bool ok = p.plan(a[0], a[1], a[2], a[3], a[4], a[5], a[6]);
            DomainExpect(!ok && !p.isValid(), "nonpositive limit rejected");
        }
    }
    // 5. Negative or excess v0/v1 rejected (4 inputs)
    for (int idx : {2, 3}) {
        for (double bad : {-0.1, 2.1}) {
            double a[7] = {0.0, 1.0, 0.0, 0.0, 2.0, 4.0, 8.0};
            a[idx] = bad;
            DoubleSCurveProfile p;
            const bool ok = p.plan(a[0], a[1], a[2], a[3], a[4], a[5], a[6]);
            DomainExpect(!ok && !p.isValid(), "out-of-range boundary speed rejected");
        }
    }
    // 6. Displacement overflow rejected
    {
        const double huge = std::numeric_limits<double>::max();
        DoubleSCurveProfile p;
        const bool ok = p.plan(-huge, huge, 0.0, 0.0, 2.0, 4.0, 8.0);
        DomainExpect(!ok && !p.isValid(), "displacement overflow rejected");
    }
    // 7. Replan sequence: long -> zero -> reverse -> invalid (verify state/duration clearing)
    {
        DoubleSCurveProfile p;
        DomainExpect(p.plan(0.0, 3.0, 0.0, 0.0, 1.5, 2.0, 8.0) && p.isValid() && p.getDuration() > 2.9,
                     "replan step 1: long CRUISE valid");
        DomainExpect(p.plan(5.0, 5.0, 0.0, 0.0, 1.5, 2.0, 8.0) && p.isValid() &&
                     p.getDuration() == 0.0 && p.getPeakVelocity() == 0.0 && p.evaluate(0.0).position == 5.0,
                     "replan step 2: zero move clears duration/peak and sets q=5");
        for (double d : p.getPhaseDurations()) DomainExpect(d == 0.0, "replan step 2: phase durations cleared");
        DomainExpect(p.plan(0.0, -1.0, 0.0, 0.0, 2.0, 4.0, 8.0) && p.isValid() && p.getDuration() > 1.0,
                     "replan step 3: reverse TRI valid");
        DomainExpect(!p.plan(0.0, 1.0, 0.0, 0.0, -1.0, 4.0, 8.0) && !p.isValid() &&
                     p.getDuration() == 0.0 && p.getPeakVelocity() == 0.0,
                     "replan step 4: invalid clears valid flag, duration and peak");
        for (double d : p.getPhaseDurations()) DomainExpect(d == 0.0, "replan step 4: phase durations cleared");
    }
}

void RecordObs(const char* label, const SCurveState& s) {
    ++g_observations;
    const bool all_fin = std::isfinite(s.position) && std::isfinite(s.velocity) &&
                         std::isfinite(s.acceleration) && std::isfinite(s.jerk);
    std::printf("[OBS] %-28s class=%-9s q=%.12g v=%.12g a=%.12g j=%.12g\n",
                label, all_fin ? "FINITE" : "NONFINITE",
                s.position, s.velocity, s.acceleration, s.jerk);
}

void RunPolicyObservations() {
    DoubleSCurveProfile uninit;
    RecordObs("before_plan(t=0)", uninit.evaluate(0.0));

    DoubleSCurveProfile p;
    const bool ok = p.plan(0.0, 1.0, 0.0, 0.0, 2.0, 4.0, 8.0);
    std::printf("[OBS] seed_tri_planned=%d T=%.15g\n", ok ? 1 : 0, p.getDuration());
    const double T = p.getDuration();
    RecordObs("valid_TRI(t=-1)", p.evaluate(-1.0));
    RecordObs("valid_TRI(t=0)", p.evaluate(0.0));
    RecordObs("valid_TRI(t=T_minus)", p.evaluate(std::nextafter(T, 0.0)));
    RecordObs("valid_TRI(t=T)", p.evaluate(T));
    RecordObs("valid_TRI(t=T+1)", p.evaluate(T + 1.0));
    RecordObs("valid_TRI(t=NaN)", p.evaluate(std::numeric_limits<double>::quiet_NaN()));
    RecordObs("valid_TRI(t=+Inf)", p.evaluate(std::numeric_limits<double>::infinity()));
    RecordObs("valid_TRI(t=-Inf)", p.evaluate(-std::numeric_limits<double>::infinity()));

    const bool failed = p.plan(2.0, 3.0, 0.0, 0.0, -1.0, 4.0, 8.0);
    std::printf("[OBS] failed_replan_ret=%d isValid=%d\n", failed ? 1 : 0, p.isValid() ? 1 : 0);
    RecordObs("after_failed_replan(t=0)", p.evaluate(0.0));
    RecordObs("after_failed_replan(t=0.5)", p.evaluate(0.5));
}

void RunB12U2DifferentialChecks() {
    namespace ct = robotcore::trajectory;
    using robot_controller::trajectory::LookAheadOptimizer;
    std::mt19937_64 rng(0xB12C02ULL);
    std::uniform_real_distribution<double> u_q(-50.0, 50.0), u_h(0.05, 120.0), u_v(10.0, 200.0), u_a(50.0, 1200.0), u_j(300.0, 8000.0);

    // 1. 500-case 1-1 differential cross-check: PlanBoundarySpeeds vs legacy DoubleSCurveProfile::plan
    for (int i = 0; i < 500; ++i) {
        const double q0 = u_q(rng), h = u_h(rng), sgn = (i % 3 == 0) ? -1.0 : 1.0;
        const double vm = u_v(rng), am = u_a(rng), jm = u_j(rng);
        double v0 = (i % 5 == 0) ? 0.0 : (0.8 * vm * std::uniform_real_distribution<double>(0.0, 1.0)(rng));
        double v1 = (i % 7 == 0) ? 0.0 : (0.8 * vm * std::uniform_real_distribution<double>(0.0, 1.0)(rng));
        if (i % 25 == 0) { v0 = vm; v1 = vm; }  // exact constant-speed cruise
        const double q1 = q0 + sgn * h;
        DoubleSCurveProfile leg;
        const bool ok_leg = leg.plan(q0, q1, v0, v1, vm, am, jm);
        ct::DoubleSScalarPlan core{};
        const auto st_core = ct::PlanBoundarySpeeds({q0, q1, v0, v1, vm, am, jm}, core);
        DomainExpect((st_core == ct::PlanStatus::OK) == ok_leg, "diff_500_plan_feasibility_parity");
        if (!ok_leg || st_core != ct::PlanStatus::OK) continue;
        const double T = leg.getDuration();
        MathNear(core.total_duration, T, 1e-12 * std::max(1.0, T), "diff_500", "total_duration");
        MathNear(core.peak_velocity, leg.getPeakVelocity(), 1e-9 * std::max(1.0, vm), "diff_500", "peak_velocity");
        for (std::size_t p = 0; p < 7; ++p)
            MathNear(core.phase_durations[p], leg.getPhaseDurations()[p], 1e-12 * std::max(1.0, T), "diff_500", "phase_dur");
        for (double f : {0.0, 0.25, 0.5, 0.75, 1.0}) {
            const double t = f * core.total_duration;
            ct::DoubleSScalarSample sc{};
            DomainExpect(ct::Sample(core, t, sc) == ct::SampleStatus::OK, "diff_500_sample_ok");
            const auto sl = leg.evaluate(t);
            MathNear(sc.q, sl.position, 1e-8 * std::max(1.0, h), "diff_500", "sample_q");
            MathNear(sc.v, sl.velocity, 1e-8 * std::max(1.0, vm), "diff_500", "sample_v");
            MathNear(sc.a, sl.acceleration, 1e-7 * std::max(1.0, am), "diff_500", "sample_a");
        }
    }

    // 2. 200-case 1-1 differential check: CornerAngle, MaxCornerVelocity, TransitionDistance vs legacy LookAheadOptimizer
    for (int i = 0; i < 200; ++i) {
        double d1[3]{u_q(rng), u_q(rng), u_q(rng)}, d2[3]{u_q(rng), u_q(rng), u_q(rng)};
        const double n1 = std::hypot(d1[0], std::hypot(d1[1], d1[2])), n2 = std::hypot(d2[0], std::hypot(d2[1], d2[2]));
        if (n1 < 1e-3 || n2 < 1e-3) continue;
        for (int k = 0; k < 3; ++k) { d1[k] /= n1; d2[k] /= n2; }
        const double ang_c = ct::CornerAngle(d1[0], d1[1], d1[2], d2[0], d2[1], d2[2]);
        const double ang_l = LookAheadOptimizer::cornerAngle(d1[0], d1[1], d1[2], d2[0], d2[1], d2[2]);
        MathNear(ang_c, ang_l, 1e-12, "diff_la", "corner_angle");
        const double am = u_a(rng), jm = u_j(rng);
        const double vc_c = ct::MaxCornerVelocity(ang_c, am, jm, 0.5), vc_l = LookAheadOptimizer::maxCornerVelocity(ang_l, am, jm, 0.5);
        if (std::isfinite(vc_l) && vc_l < 1e100) MathNear(vc_c, vc_l, 1e-9 * std::max(1.0, vc_l), "diff_la", "max_corner_vel");
        const double v1 = 0.5 * u_v(rng), v2 = 0.5 * u_v(rng);
        MathNear(ct::TransitionDistance(v1, v2, am, jm), LookAheadOptimizer::transitionDistance(v1, v2, am, jm),
                 1e-11 * std::max(1.0, v1 + v2), "diff_la", "transition_dist");
    }

    // 3. Multi-segment corner polylines (OptimizeVelocityLookAhead vs LookAheadOptimizer::optimize) + short-seg proof
    LookAheadOptimizer leg_opt;
    for (int p = 0; p < 40; ++p) {
        std::vector<robot_controller::trajectory::PathSegment> ls(6); std::array<ct::LookAheadSegment, 6> cs{};
        for (std::size_t k = 0; k < 6; ++k) {
            double dx = u_q(rng), dy = u_q(rng), dz = u_q(rng), n = std::hypot(dx, std::hypot(dy, dz));
            if (n < 1e-3) { dx = 1; dy = 0; dz = 0; } else { dx /= n; dy /= n; dz /= n; }
            const double len = 90.0 + 0.5 * u_h(rng);
            ls[k] = {len, dx, dy, dz, 80.0, 600.0, 6000.0, 0, 0, 0}; cs[k] = {len, dx, dy, dz, 80.0, 600.0, 6000.0, 0, 0, 0};
        }
        leg_opt.optimize(ls, 0.0, 0.0);
        DomainExpect(ct::OptimizeVelocityLookAhead(cs.data(), cs.size(), 0.0, 0.0, 0.5) == ct::LookAheadStatus::OK, "diff_poly_ok");
        for (std::size_t k = 0; k < 6; ++k) {
            MathNear(cs[k].v_start, ls[k].v_start, 1e-9, "diff_poly", "v_start");
            MathNear(cs[k].v_end, ls[k].v_end, 1e-9, "diff_poly", "v_end");
            MathNear(cs[k].v_cruise, ls[k].v_cruise, 1e-9, "diff_poly", "v_cruise");
        }
    }
    const double v_leg_short = LookAheadOptimizer::maxReachableVelocity(0.0, 1.0, 1000.0, 5000.0);
    const double v_core_short = ct::MaxReachableVelocity(0.0, 1.0, 1000.0, 5000.0);
    DoubleSCurveProfile leg_short_prof;
    const bool leg_short_feasible = leg_short_prof.plan(0.0, 1.0, 0.0, v_leg_short, 200.0, 1000.0, 5000.0);
    const bool core_short_feasible = leg_short_prof.plan(0.0, 1.0, 0.0, v_core_short, 200.0, 1000.0, 5000.0);
    ++g_observations;
    std::printf("[OBS] short_1mm_reachable v_legacy=%.6g (ds_ok=%d) v_core=%.6g (ds_ok=%d)\n",
                v_leg_short, leg_short_feasible ? 1 : 0, v_core_short, core_short_feasible ? 1 : 0);
    DomainExpect(!leg_short_feasible && core_short_feasible, "core_exact_reachable_velocity_fixes_short_segment_infeasibility");
}

}  // namespace

int main() {
    if (!RunFixtureSuite()) {
        return 2;
    }
    RunDomainChecks();
    RunPolicyObservations();
    RunB12U2DifferentialChecks();

    std::printf("CHAR_SUMMARY math_checks=%d math_failures=%d domain_checks=%d domain_failures=%d observations=%d\n",
                g_math_checks, g_math_failures, g_domain_checks, g_domain_failures, g_observations);
    return (g_math_failures == 0 && g_domain_failures == 0) ? 0 : 1;
}

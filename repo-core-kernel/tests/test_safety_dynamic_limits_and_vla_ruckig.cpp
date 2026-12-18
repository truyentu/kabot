#include <gtest/gtest.h>
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <new>
#include <type_traits>
#include <vector>
#if defined(_WIN32)
#include <malloc.h>
#endif

#include "robotcore/safety/SafetyDynamicLimits.hpp"
#include "robotcore/trajectory/VlaRuckigAdapter.hpp"

// Compile-time decoupling proof: neither public header may pull Ruckig, SafetyShield, or RobotPackage.
namespace ruckig {
template <std::size_t> class Ruckig;
template <std::size_t> class TargetCalculator;
template <std::size_t> class InputParameter;
template <std::size_t> class Trajectory;
}
namespace robotcore::safety { class SafetyShield; struct SafetyInput; struct SafetyVerdict; }
namespace robotcore::config { struct RobotPackage; }

namespace {
template <typename T, typename = void> struct IsComplete : std::false_type {};
template <typename T> struct IsComplete<T, std::void_t<decltype(sizeof(T))>> : std::true_type {};

static_assert(!IsComplete<ruckig::Ruckig<11>>::value, "Ruckig must remain incomplete in public headers");
static_assert(!IsComplete<ruckig::TargetCalculator<11>>::value, "Ruckig TargetCalculator must remain incomplete");
static_assert(!IsComplete<ruckig::InputParameter<11>>::value, "Ruckig InputParameter must remain incomplete");
static_assert(!IsComplete<ruckig::Trajectory<11>>::value, "Ruckig Trajectory must remain incomplete");
static_assert(!IsComplete<robotcore::safety::SafetyShield>::value, "SafetyShield must remain incomplete");
static_assert(!IsComplete<robotcore::config::RobotPackage>::value, "RobotPackage must remain incomplete");
static_assert(sizeof(robotcore::safety::SafetyConfig) == 792, "SafetyConfig ABI must stay 792 B");
static_assert(alignof(robotcore::trajectory::VlaRuckigAdapter) == 64 &&
              sizeof(robotcore::trajectory::VlaRuckigAdapter) <= 49152u);
}  // namespace

// Include RobotPackageLoader ONLY after proving compile-time decoupling above.
#include "robotcore/config/RobotPackageLoader.hpp"

// 4-overload heap allocation trap (scalar, array, align_val_t scalar, align_val_t array).
namespace {
std::atomic<bool> g_trap_heap{false};
std::atomic<uint64_t> g_heap_allocs{0};

void* AllocUnaligned(std::size_t sz) noexcept {
    if (g_trap_heap.load(std::memory_order_relaxed)) g_heap_allocs.fetch_add(1u, std::memory_order_relaxed);
    return std::malloc(sz ? sz : 1u);
}

void* AllocAligned(std::size_t sz, std::align_val_t al) noexcept {
    if (g_trap_heap.load(std::memory_order_relaxed)) g_heap_allocs.fetch_add(1u, std::memory_order_relaxed);
    const std::size_t align = std::max<std::size_t>(static_cast<std::size_t>(al), sizeof(void*));
    const std::size_t n = sz ? sz : align;
#if defined(_WIN32)
    return _aligned_malloc(n, align);
#else
    const std::size_t padded = ((n + align - 1u) / align) * align;
    return std::aligned_alloc(align, padded);
#endif
}

void FreeAligned(void* p) noexcept {
#if defined(_WIN32)
    _aligned_free(p);
#else
    std::free(p);
#endif
}

struct alignas(64) AlignedProbe64 { uint8_t bytes[64]; };
}  // namespace

void* operator new(std::size_t sz) {
    if (void* p = AllocUnaligned(sz)) return p;
    throw std::bad_alloc();
}
void* operator new[](std::size_t sz) {
    if (void* p = AllocUnaligned(sz)) return p;
    throw std::bad_alloc();
}
void* operator new(std::size_t sz, std::align_val_t al) {
    if (void* p = AllocAligned(sz, al)) return p;
    throw std::bad_alloc();
}
void* operator new[](std::size_t sz, std::align_val_t al) {
    if (void* p = AllocAligned(sz, al)) return p;
    throw std::bad_alloc();
}
void* operator new(std::size_t sz, const std::nothrow_t&) noexcept { return AllocUnaligned(sz); }
void* operator new[](std::size_t sz, const std::nothrow_t&) noexcept { return AllocUnaligned(sz); }
void* operator new(std::size_t sz, std::align_val_t al, const std::nothrow_t&) noexcept { return AllocAligned(sz, al); }
void* operator new[](std::size_t sz, std::align_val_t al, const std::nothrow_t&) noexcept { return AllocAligned(sz, al); }
void operator delete(void* p) noexcept { std::free(p); }
void operator delete[](void* p) noexcept { std::free(p); }
void operator delete(void* p, std::size_t) noexcept { std::free(p); }
void operator delete[](void* p, std::size_t) noexcept { std::free(p); }
void operator delete(void* p, std::align_val_t) noexcept { FreeAligned(p); }
void operator delete[](void* p, std::align_val_t) noexcept { FreeAligned(p); }
void operator delete(void* p, std::size_t, std::align_val_t) noexcept { FreeAligned(p); }
void operator delete[](void* p, std::size_t, std::align_val_t) noexcept { FreeAligned(p); }

namespace {
using namespace robotcore::safety;
using namespace robotcore::trajectory;

struct HeapGuard {
    HeapGuard() { g_heap_allocs.store(0u, std::memory_order_relaxed); g_trap_heap.store(true, std::memory_order_release); }
    ~HeapGuard() { g_trap_heap.store(false, std::memory_order_release); }
    uint64_t Count() const { return g_heap_allocs.load(std::memory_order_acquire); }
};

struct XorShift64 {
    uint64_t s = 0x9E3779B97F4A7C15ULL;
    uint64_t Next() {
        uint64_t x = s; x ^= x << 13; x ^= x >> 7; x ^= x << 17; s = x; return x;
    }
    double Uniform(double lo, double hi) {
        const double u = static_cast<double>(Next() >> 11) * (1.0 / 9007199254740992.0);
        return lo + u * (hi - lo);
    }
};

SafetyConfig MakeSafetyCfg(int joints = 6, int ext = 0) {
    SafetyConfig cfg{};
    cfg.num_joints = joints;
    cfg.num_external_axes = ext;
    cfg.cycle_ns = 1000000ULL;
    cfg.stale_feedback_ns = 5000000ULL;
    cfg.stale_command_ns = 2000000ULL;
    for (int i = 0; i < joints; ++i) {
        const auto u = static_cast<std::size_t>(i);
        cfg.q_min[u] = -3.0;
        cfg.q_max[u] = 3.0;
        cfg.qd_max[u] = 2.0;
        cfg.qdd_max[u] = 6.0;
    }
    return cfg;
}

std::array<double, MAX_JOINTS> MakeJerk(int joints = 6, double val = 30.0) {
    std::array<double, MAX_JOINTS> j{};
    for (int i = 0; i < joints; ++i) j[static_cast<std::size_t>(i)] = val;
    return j;
}

VlaChunkPacketV1 MakeBaseChunk(int joints, uint16_t horizon, uint16_t exec_s,
                               uint64_t t_obs, uint32_t action_dt_ns = 20000000u) {
    VlaChunkPacketV1 pkt{};
    pkt.meta.header = {VLA_MAGIC_V1, VLA_ABI_VERSION_V1, static_cast<uint32_t>(sizeof(pkt)), 0u};
    pkt.meta.session_epoch = 1ULL;
    pkt.meta.chunk_id = 1ULL;
    pkt.meta.t_obs_ns = t_obs;
    pkt.meta.t_publish_ns = t_obs;
    pkt.meta.lease_expiry_ns = t_obs + 5000000000ULL;
    pkt.meta.action_dt_ns = action_dt_ns;
    pkt.meta.horizon = horizon;
    pkt.meta.execute_horizon_s = exec_s;
    pkt.meta.est_delay_d = 1u;
    pkt.meta.active_joints = static_cast<uint8_t>(joints);
    pkt.meta.coord_mode = VLA_COORD_JOINT_POS;
    pkt.meta.authority_pct = 20u;
    return pkt;
}

}  // namespace

TEST(SafetyDynamicLimitsUnit, BuildValidationAndFailClosedImmutability) {
    EXPECT_STREQ(ToString(DynamicLimitsStatus::OK), "OK");
    EXPECT_STREQ(ToString(DynamicLimitsStatus::MISSING_JERK_LIMITS), "MISSING_JERK_LIMITS");
    EXPECT_STREQ(ToString(static_cast<DynamicLimitsStatus>(99)), "UNKNOWN");

    const auto cfg6 = MakeSafetyCfg(6, 0);
    const auto j6 = MakeJerk(6, 25.0);
    SafetyDynamicLimitsPod dyn{};
    ASSERT_EQ(BuildSafetyDynamicLimits(cfg6, j6, dyn, 1.2), DynamicLimitsStatus::OK);
    EXPECT_TRUE(IsValidSafetyDynamicLimits(cfg6, dyn));
    EXPECT_EQ(dyn.num_joints, 6);
    EXPECT_DOUBLE_EQ(dyn.braking_margin_scale, 1.2);
    for (int i = 0; i < 6; ++i) EXPECT_DOUBLE_EQ(dyn.j_max[static_cast<std::size_t>(i)], 25.0);
    for (int i = 6; i < MAX_JOINTS; ++i) EXPECT_DOUBLE_EQ(dyn.j_max[static_cast<std::size_t>(i)], 0.0);

    // Fail-closed: output stays unchanged on every error.
    const SafetyDynamicLimitsPod saved = dyn;
    EXPECT_EQ(BuildSafetyDynamicLimits(cfg6, j6, dyn, 0.999), DynamicLimitsStatus::INVALID_MARGIN_SCALE);
    EXPECT_EQ(BuildSafetyDynamicLimits(cfg6, j6, dyn, std::numeric_limits<double>::quiet_NaN()),
              DynamicLimitsStatus::INVALID_MARGIN_SCALE);
    EXPECT_EQ(BuildSafetyDynamicLimits(cfg6, j6, dyn, std::numeric_limits<double>::infinity()),
              DynamicLimitsStatus::INVALID_MARGIN_SCALE);
    auto j_bad_tail = j6; j_bad_tail[8] = 1.0;
    EXPECT_EQ(BuildSafetyDynamicLimits(cfg6, j_bad_tail, dyn, 1.0), DynamicLimitsStatus::INVALID_JERK_LIMITS);
    auto j_zero = j6; j_zero[3] = 0.0;
    EXPECT_EQ(BuildSafetyDynamicLimits(cfg6, j_zero, dyn, 1.0), DynamicLimitsStatus::INVALID_JERK_LIMITS);
    auto bad_cfg = cfg6; bad_cfg.num_joints = 2;
    EXPECT_EQ(BuildSafetyDynamicLimits(bad_cfg, j6, dyn, 1.0), DynamicLimitsStatus::INVALID_SAFETY_CONFIG);
    auto ovf_cfg = cfg6; ovf_cfg.num_joints = std::numeric_limits<int>::max(); ovf_cfg.num_external_axes = -1;
    EXPECT_EQ(BuildSafetyDynamicLimits(ovf_cfg, j6, dyn, 1.0), DynamicLimitsStatus::INVALID_SAFETY_CONFIG);
    ovf_cfg.num_joints = std::numeric_limits<int>::min(); ovf_cfg.num_external_axes = 1;
    EXPECT_EQ(BuildSafetyDynamicLimits(ovf_cfg, j6, dyn, 1.0), DynamicLimitsStatus::INVALID_SAFETY_CONFIG);
    EXPECT_EQ(dyn.num_joints, saved.num_joints);
    EXPECT_DOUBLE_EQ(dyn.braking_margin_scale, saved.braking_margin_scale);

    // RobotPackage overload: missing jerk fails closed, valid 11-DOF succeeds.
    robotcore::config::RobotPackage pkg{};
    pkg.safety = MakeSafetyCfg(11, 5);
    pkg.motion.has_jerk_limits = false;
    EXPECT_EQ(BuildSafetyDynamicLimits(pkg, dyn, 1.0), DynamicLimitsStatus::MISSING_JERK_LIMITS);
    pkg.motion.has_jerk_limits = true;
    pkg.motion.all_max_jerk_rad_s3 = MakeJerk(11, 40.0);
    ASSERT_EQ(BuildSafetyDynamicLimits(pkg, dyn, 1.1), DynamicLimitsStatus::OK);
    EXPECT_EQ(dyn.num_joints, 11);
    EXPECT_TRUE(IsValidSafetyDynamicLimits(pkg.safety, dyn));

    // Reserved byte corruption fails validation.
    auto corrupt = dyn; corrupt.reserved[0] = 1u;
    EXPECT_FALSE(IsValidSafetyDynamicLimits(pkg.safety, corrupt));
}

TEST(SafetyDynamicLimitsUnit, StoppingDistanceExactRegimesAndPreBrake) {
    double d_zero = 99.0;
    ASSERT_TRUE(ComputeJerkLimitedStoppingDistance(0.0, 0.0, 5.0, 20.0, 1.0, d_zero));
    EXPECT_DOUBLE_EQ(d_zero, 0.0);

    // Triangular a0 == 0: v_crit = a_max^2 / j_max = 25 / 20 = 1.25. For v0 = 0.8 < 1.25: d = v^(3/2)/sqrt(j)
    double d_tri = 0.0;
    ASSERT_TRUE(ComputeJerkLimitedStoppingDistance(0.8, 0.0, 5.0, 20.0, 1.0, d_tri));
    EXPECT_NEAR(d_tri, 0.8 * std::sqrt(0.8 / 20.0), 1e-12);

    // Trapezoidal a0 == 0: for v0 = 2.0 > 1.25: d = v^2/(2a) + v*a/(2j) = 4/10 + 10/40 = 0.65
    double d_trap = 0.0;
    ASSERT_TRUE(ComputeJerkLimitedStoppingDistance(2.0, 0.0, 5.0, 20.0, 1.0, d_trap));
    EXPECT_NEAR(d_trap, 0.65, 1e-12);

    // Pre-brake phase a0 * v0 > 0 MUST strictly exceed a0 == 0 stopping distance.
    double d_pre_pos = 0.0, d_pre_neg = 0.0;
    ASSERT_TRUE(ComputeJerkLimitedStoppingDistance(2.0, 3.0, 5.0, 20.0, 1.0, d_pre_pos));
    ASSERT_TRUE(ComputeJerkLimitedStoppingDistance(-2.0, -3.0, 5.0, 20.0, 1.0, d_pre_neg));
    EXPECT_DOUBLE_EQ(d_pre_pos, d_pre_neg);
    // Exact check: t0 = 3/20 = 0.15, v1 = 2 + 9/40 = 2.225, dq0 = 0.15*(2 + 0.45/3) = 0.3225
    // dq_dec = 2.225^2/10 + 2.225*5/40 = 0.4950625 + 0.278125 = 0.7731875 => total = 1.0956875
    EXPECT_NEAR(d_pre_pos, 1.0956875, 1e-12);
    EXPECT_GT(d_pre_pos, d_trap);

    // Zero velocity with non-zero acceleration still requires pre-brake + brake.
    JerkStoppingEnvelopePod env_v0{};
    ASSERT_TRUE(ComputeJerkLimitedStoppingEnvelope(0.0, 4.0, 5.0, 20.0, 1.0, env_v0));
    EXPECT_GT(env_v0.stopping_distance, 0.0);
    EXPECT_GT(env_v0.max_delta_q, 0.0);
    EXPECT_DOUBLE_EQ(env_v0.min_delta_q, 0.0);

    // Reverse overshoot regime (v0 = 0.1, a0 = -2.0, a_max = 5.0, j_max = 10.0):
    // dq_az = -1/150, v_rev = 0.1 -> dq_rev = 0.1 * sqrt(0.1/10) = 1/100 => final = -1/60 exact.
    JerkStoppingEnvelopePod env_rev{};
    ASSERT_TRUE(ComputeJerkLimitedStoppingEnvelope(0.1, -2.0, 5.0, 10.0, 1.0, env_rev));
    EXPECT_GT(env_rev.max_delta_q, 0.0);
    EXPECT_LT(env_rev.min_delta_q, 0.0);
    EXPECT_NEAR(env_rev.max_delta_q, 0.002761423749153966, 1e-12);
    EXPECT_NEAR(env_rev.min_delta_q, -1.0 / 60.0, 1e-12);

    // Braking margin scale multiplies distance & envelope linearly.
    double d_scaled = 0.0;
    ASSERT_TRUE(ComputeJerkLimitedStoppingDistance(2.0, 3.0, 5.0, 20.0, 1.25, d_scaled));
    EXPECT_NEAR(d_scaled, d_pre_pos * 1.25, 1e-12);

    // Non-finite, invalid limits, and overflow fail closed leaving out unchanged.
    double sentinel = 123.456;
    EXPECT_FALSE(ComputeJerkLimitedStoppingDistance(std::numeric_limits<double>::quiet_NaN(), 0.0, 5.0, 20.0, 1.0, sentinel));
    EXPECT_FALSE(ComputeJerkLimitedStoppingDistance(1.0, 0.0, 0.0, 20.0, 1.0, sentinel));
    EXPECT_FALSE(ComputeJerkLimitedStoppingDistance(1.0, 0.0, 5.0, -1.0, 1.0, sentinel));
    EXPECT_FALSE(ComputeJerkLimitedStoppingDistance(1.0, 0.0, 5.0, 20.0, 0.5, sentinel));
    EXPECT_FALSE(ComputeJerkLimitedStoppingDistance(1e200, 1e200, 5.0, 20.0, 1.0, sentinel));
    EXPECT_FALSE(ComputeJerkLimitedStoppingDistance(10.0, 0.0, 5.0, 20.0, 1e308, sentinel));
    EXPECT_DOUBLE_EQ(sentinel, 123.456);

    // Extreme underflow regression: v0 / j_max underflows to 0.0, must still compute exact trapezoidal distance!
    JerkStoppingEnvelopePod env_uf{};
    ASSERT_TRUE(ComputeJerkLimitedStoppingEnvelope(1e-20, 0.0, 1e-30, 1e305, 1.0, env_uf));
    EXPECT_NEAR(env_uf.stopping_distance, 5.0e-11, 1e-20);
    EXPECT_NEAR(env_uf.stopping_time_s, 1.0e10, 1e1);

    // Huge a_max Case 2 (a0*v0 < 0, triangular b <= a_max) must NOT spuriously overflow a_max^2 / j_max!
    JerkStoppingEnvelopePod env_huge_a{}, env_ref_a{};
    ASSERT_TRUE(ComputeJerkLimitedStoppingEnvelope(1.0, -1.0, 100.0, 10.0, 1.0, env_ref_a));
    ASSERT_TRUE(ComputeJerkLimitedStoppingEnvelope(1.0, -1.0, 1e200, 10.0, 1.0, env_huge_a));
    EXPECT_DOUBLE_EQ(env_huge_a.stopping_distance, env_ref_a.stopping_distance);
    EXPECT_DOUBLE_EQ(env_huge_a.stopping_time_s, env_ref_a.stopping_time_s);
    EXPECT_NEAR(env_huge_a.stopping_distance, 0.23690555333307933, 1e-12);
    EXPECT_DOUBLE_EQ(env_huge_a.min_delta_q, 0.0);
}

TEST(VlaRuckigAdapterUnit, TwoSidedAfClampOverflowAndUlpVerification) {
    // At boundary vf == v_max or vf == v_min, af MUST clamp to exact 0.0 (both sides!).
    EXPECT_DOUBLE_EQ(ClampTargetAccelerationTwoSided(5.0, 2.0, -2.0, 2.0, 10.0, 40.0), 0.0);
    EXPECT_DOUBLE_EQ(ClampTargetAccelerationTwoSided(-5.0, 2.0, -2.0, 2.0, 10.0, 40.0), 0.0);
    EXPECT_DOUBLE_EQ(ClampTargetAccelerationTwoSided(5.0, -2.0, -2.0, 2.0, 10.0, 40.0), 0.0);
    EXPECT_DOUBLE_EQ(ClampTargetAccelerationTwoSided(-5.0, -2.0, -2.0, 2.0, 10.0, 40.0), 0.0);

    // Extreme j_max = 1e200 and j_max = 1e308 must NOT overflow 2*j_max*dv.
    const double af_huge_j = ClampTargetAccelerationTwoSided(10.0, 1.0, -2.0, 2.0, 8.0, 1e200);
    EXPECT_DOUBLE_EQ(af_huge_j, 8.0);
    const double af_max_j = ClampTargetAccelerationTwoSided(-10.0, 1.0, -2.0, 2.0, 8.0, 1e308);
    EXPECT_DOUBLE_EQ(af_max_j, -8.0);

    // Regressions: near-boundary vf cases where vf - af^2/(2j) absorbs into v_min (-2.0)
    // unless both unabsorbed residual dv_r < dv_safe AND strict interior vf - dv_r > v_min hold.
    for (double vf : {-1.9826789573113559, -1.5544406335138863}) {
        const double af = ClampTargetAccelerationTwoSided(12.0, vf, -2.0, 2.0, 6.0, 40.0);
        const double dv = vf - (-2.0);
        EXPECT_LT((af * af) / 80.0, dv);
        EXPECT_LT(af * af, 80.0 * dv);
        EXPECT_GT(vf - (af * af) / 80.0, -2.0);
    }

    // Near-boundary vf=1.99 regression (Code MINOR-1): must NOT collapse to 0.0 while keeping vf + af^2/(2*j) < v_max.
    const double af_199 = ClampTargetAccelerationTwoSided(6.0, 1.99, -2.0, 2.0, 6.0, 40.0);
    EXPECT_GT(af_199, 0.89);
    EXPECT_LT(af_199, 0.90);
    EXPECT_LT(1.99 + (af_199 * af_199) / 80.0, 2.0);
    const double af_n199 = ClampTargetAccelerationTwoSided(-6.0, -1.99, -2.0, 2.0, 6.0, 40.0);
    EXPECT_LT(af_n199, -0.89);
    EXPECT_GT(-1.99 - (af_n199 * af_n199) / 80.0, -2.0);

    // Asymmetric & large-magnitude boundaries (including positive [v_min, v_max] and huge [-1e5, 1e5]).
    const double af_big = ClampTargetAccelerationTwoSided(6.0, 1e5 - 1e-6, -1e5, 1e5, 6.0, 40.0);
    EXPECT_GT(af_big, 0.008);
    EXPECT_LT((1e5 - 1e-6) + (af_big * af_big) / 80.0, 1e5);
    const double af_pos_int = ClampTargetAccelerationTwoSided(6.0, 1.01, 1.0, 5.0, 6.0, 40.0);
    EXPECT_GT(af_pos_int, 0.89);
    EXPECT_GT(1.01 - (af_pos_int * af_pos_int) / 80.0, 1.0);
    EXPECT_DOUBLE_EQ(ClampTargetAccelerationTwoSided(6.0, -0.5e308, -1.5e308, 1.5e308, 6.0, 40.0), 6.0);

    // Near-boundary ULP stress: verify vf + af^2/(2*j) <= v_max AND vf - af^2/(2*j) >= v_min strictly.
    XorShift64 rng{0xCAFEBABE12345678ULL};
    for (int i = 0; i < 2000; ++i) {
        const double vmax = rng.Uniform(0.5, 5.0);
        const double vf = rng.Uniform(-vmax, vmax);
        const double amax = rng.Uniform(1.0, 50.0);
        const double jmax = std::pow(10.0, rng.Uniform(-1.0, 4.0));
        const double af_req = rng.Uniform(-100.0, 100.0);
        const double af = ClampTargetAccelerationTwoSided(af_req, vf, -vmax, vmax, amax, jmax);
        ASSERT_TRUE(std::isfinite(af));
        EXPECT_LE(std::abs(af), amax);
        if (std::abs(af_req) > 1e-6 && std::min(vmax - vf, vf - (-vmax)) > 1e-9) {
            EXPECT_GT(std::abs(af), 0.0);
        }
        const double dv = (af * af) / (2.0 * jmax);
        EXPECT_LE(vf + dv, vmax);
        EXPECT_GE(vf - dv, -vmax);
    }
}

TEST(VlaRuckigAdapterUnit, SelfValidationLookAheadCatmullRomAndSyncFromFeedback) {
    const auto cfg = MakeSafetyCfg(6, 0);
    SafetyDynamicLimitsPod dyn{};
    ASSERT_EQ(BuildSafetyDynamicLimits(cfg, MakeJerk(6, 30.0), dyn, 1.05), DynamicLimitsStatus::OK);

    VlaRuckigAdapter adapter;
    VlaRuckigStepOutputPod out{};
    const auto pkt0 = MakeBaseChunk(6, 5, 3, 1000000000ULL);
    EXPECT_EQ(adapter.StepFromChunk(pkt0, 1000000000ULL, out), VlaRuckigStatus::NOT_CONFIGURED);

    std::array<double, MAX_JOINTS> init_q{};
    ASSERT_EQ(adapter.Configure(cfg, dyn, init_q), VlaRuckigStatus::OK);

    // Self-validation fail-closed checks (including NaN/Inf, bad magic, non-zero tail, out-of-limits q, expired lease).
    auto check_invalid = [&](VlaChunkPacketV1 bad, uint64_t now) {
        VlaRuckigStepOutputPod sent{}; sent.target_waypoint_idx = 777u;
        EXPECT_EQ(adapter.StepFromChunk(bad, now, sent), VlaRuckigStatus::INVALID_PACKET);
        EXPECT_EQ(sent.target_waypoint_idx, 777u);
    };
    { auto b = pkt0; b.meta.header.magic = 0u; check_invalid(b, 1000000000ULL); }
    { auto b = pkt0; b.meta.active_joints = 5u; check_invalid(b, 1000000000ULL); }
    { auto b = pkt0; b.meta.action_dt_ns = 0u; check_invalid(b, 1000000000ULL); }
    { auto b = pkt0; b.wp[1].q[0] = std::numeric_limits<double>::quiet_NaN(); check_invalid(b, 1000000000ULL); }
    { auto b = pkt0; b.wp[1].q[0] = std::numeric_limits<double>::infinity(); check_invalid(b, 1000000000ULL); }
    { auto b = pkt0; b.wp[1].q[0] = 3.5; check_invalid(b, 1000000000ULL); }
    { auto b = pkt0; b.wp[1].q[7] = 0.01; check_invalid(b, 1000000000ULL); }
    { auto b = pkt0; b.wp[6].q[0] = 0.01; check_invalid(b, 1000000000ULL); }
    { auto b = pkt0; b.meta.lease_expiry_ns = 999999999ULL; check_invalid(b, 1000000000ULL); }

    // Smooth 50 Hz steady-state ramp chunk without VLA_WP_HAS_VEL: Catmull-Rom prevents scalloping!
    auto ramp = MakeBaseChunk(6, 10, 6, 1000000000ULL, 20000000u);
    for (uint16_t k = 0; k < 10u; ++k) {
        ramp.wp[k].q[0] = 0.02 * static_cast<double>(k);  // 1.0 rad/s constant slope
    }
    std::array<double, MAX_JOINTS> steady_v{};
    steady_v[0] = 1.0;
    ASSERT_EQ(adapter.SyncFromFeedback(init_q, steady_v, {}), VlaRuckigStatus::OK);
    uint64_t now = 1000000000ULL;
    double v_at_20ms = 0.0, v_at_40ms = 0.0;
    for (int tick = 0; tick < 40; ++tick) {
        ASSERT_EQ(adapter.StepFromChunk(ramp, now, out), VlaRuckigStatus::OK);
        EXPECT_EQ(out.mode, VlaRuckigMode::TRACKING);
        if (tick == 0 || tick == 20) EXPECT_EQ(out.new_calculation, 1u);
        if (tick == 1 || tick == 21) EXPECT_EQ(out.new_calculation, 0u);
        if (tick == 19) v_at_20ms = out.qd[0];
        if (tick == 39) v_at_40ms = out.qd[0];
        EXPECT_EQ(out.q[6], 0.0);
        now += 1000000ULL;
    }
    // Without Catmull-Rom (vf=0), v_at_20ms would collapse to ~0; with Catmull-Rom, v stays flat at 1.0 rad/s!
    EXPECT_NEAR(v_at_20ms, 1.0, 1e-6);
    EXPECT_NEAR(v_at_40ms, 1.0, 1e-6);

    // SyncFromFeedback resets state & forces replan on next tick.
    std::array<double, MAX_JOINTS> fb_q{}, fb_qd{};
    fb_q[0] = 0.05; fb_qd[0] = 0.2;
    ASSERT_EQ(adapter.SyncFromFeedback(fb_q, fb_qd, {}), VlaRuckigStatus::OK);
    ASSERT_EQ(adapter.StepFromChunk(ramp, now, out), VlaRuckigStatus::OK);
    EXPECT_EQ(out.new_calculation, 1u);
    EXPECT_NEAR(out.q[0], 0.05, 0.005);

    // Zero-motion chunk with positive minimum_duration succeeds cleanly.
    auto still = MakeBaseChunk(6, 4, 2, now, 20000000u);
    for (uint16_t k = 0; k < 4u; ++k) still.wp[k].q[0] = 0.05;
    ASSERT_EQ(adapter.SyncFromFeedback(fb_q, {}, {}), VlaRuckigStatus::OK);
    ASSERT_EQ(adapter.StepFromChunk(still, now, out), VlaRuckigStatus::OK);
    EXPECT_NEAR(out.q[0], 0.05, 1e-12);
    EXPECT_NEAR(out.qd[0], 0.0, 1e-12);
}

TEST(VlaRuckigAdapterUnit, Stop2VelocityVsPositionInterfaceNearBoundary) {
    const auto cfg = MakeSafetyCfg(6, 0);
    SafetyDynamicLimitsPod dyn{};
    ASSERT_EQ(BuildSafetyDynamicLimits(cfg, MakeJerk(6, 20.0), dyn, 1.5), DynamicLimitsStatus::OK);

    // Case A: Far from boundary -> uses STOP2_VELOCITY and stops inside [q_min, q_max].
    {
        VlaRuckigAdapter adapter;
        std::array<double, MAX_JOINTS> q0{}, v0{};
        q0[0] = 0.0; v0[0] = 1.5;
        ASSERT_EQ(adapter.Configure(cfg, dyn, q0), VlaRuckigStatus::OK);
        ASSERT_EQ(adapter.SyncFromFeedback(q0, v0, {}), VlaRuckigStatus::OK);
        VlaRuckigStepOutputPod out{};
        VlaRuckigStatus st = adapter.StepStop2(out);
        EXPECT_EQ(st, VlaRuckigStatus::STOP2_ACTIVE);
        EXPECT_EQ(out.mode, VlaRuckigMode::STOP2_VELOCITY);
        EXPECT_EQ(out.outside_braking_set, 0u);
        for (int k = 0; k < 2000 && st != VlaRuckigStatus::STOP2_STANDSTILL; ++k) {
            st = adapter.StepStop2(out);
            EXPECT_GE(out.q[0], cfg.q_min[0]);
            EXPECT_LE(out.q[0], cfg.q_max[0]);
        }
        EXPECT_EQ(st, VlaRuckigStatus::STOP2_STANDSTILL);
        EXPECT_DOUBLE_EQ(out.qd[0], 0.0);
    }

    // Case B: Near boundary inside Omega (margin pushes envelope near q_max) -> switches to STOP2_POSITION!
    {
        VlaRuckigAdapter adapter;
        std::array<double, MAX_JOINTS> q0{}, v0{};
        // At v=0.8, a=0, a_max=6, j_max=20: exact stop dist = 0.8*sqrt(0.8/20) = 0.16 rad; scaled 1.5x = 0.24 rad.
        // Place q0 = 2.80 (2.80 + 0.16 = 2.96 <= 3.0 inside Omega, but 2.80 + 0.24 = 3.04 > 3.0 -> near boundary!).
        q0[0] = 2.80; v0[0] = 0.8;
        ASSERT_EQ(adapter.Configure(cfg, dyn, q0), VlaRuckigStatus::OK);
        ASSERT_EQ(adapter.SyncFromFeedback(q0, v0, {}), VlaRuckigStatus::OK);
        VlaRuckigStepOutputPod out{};
        VlaRuckigStatus st = adapter.StepStop2(out);
        EXPECT_EQ(st, VlaRuckigStatus::STOP2_ACTIVE);
        EXPECT_EQ(out.mode, VlaRuckigMode::STOP2_POSITION);
        EXPECT_EQ(out.outside_braking_set, 0u);
        for (int k = 0; k < 2000 && st != VlaRuckigStatus::STOP2_STANDSTILL; ++k) {
            st = adapter.StepStop2(out);
            EXPECT_GE(out.q[0], cfg.q_min[0] - 1e-9);
            EXPECT_LE(out.q[0], cfg.q_max[0] + 1e-9);
        }
        EXPECT_EQ(st, VlaRuckigStatus::STOP2_STANDSTILL);
        EXPECT_LE(out.q[0], cfg.q_max[0]);
        EXPECT_DOUBLE_EQ(out.qd[0], 0.0);
    }

    // Case C: Already outside braking set Omega -> STOP2_POSITION + outside_braking_set == 1.
    {
        VlaRuckigAdapter adapter;
        std::array<double, MAX_JOINTS> q0{}, v0{};
        q0[0] = 2.95; v0[0] = 1.5;
        ASSERT_EQ(adapter.Configure(cfg, dyn, q0), VlaRuckigStatus::OK);
        ASSERT_EQ(adapter.SyncFromFeedback(q0, v0, {}), VlaRuckigStatus::OK);
        VlaRuckigStepOutputPod out{};
        EXPECT_EQ(adapter.StepStop2(out), VlaRuckigStatus::STOP2_ACTIVE);
        EXPECT_EQ(out.mode, VlaRuckigMode::STOP2_POSITION);
        EXPECT_EQ(out.outside_braking_set, 1u);
    }
}

TEST(VlaRuckigAdapterUnit, EdgeCasesTailBrakeRecoveryUint64WrapMixed5DofOverspeedAndPostArrival) {
    // 1) Tier-2 tail-coast brake + seamless recovery on fresh chunk + horizon==1 + UINT64_MAX wrap safety.
    {
        const auto cfg = MakeSafetyCfg(6, 0);
        SafetyDynamicLimitsPod dyn{};
        ASSERT_EQ(BuildSafetyDynamicLimits(cfg, MakeJerk(6, 20.0), dyn, 1.0), DynamicLimitsStatus::OK);
        VlaRuckigAdapter adapter;
        ASSERT_EQ(adapter.Configure(cfg, dyn, {}), VlaRuckigStatus::OK);

        // Failed reconfigure preserves existing configured state.
        auto bad_cfg = cfg; bad_cfg.num_joints = 2;
        EXPECT_EQ(adapter.Configure(bad_cfg, dyn, {}), VlaRuckigStatus::INVALID_CONFIG);
        EXPECT_TRUE(adapter.IsConfigured() && adapter.ActiveJoints() == 6);

        // SyncFromFeedback rejects NaN, out-of-range q, and non-zero inactive tail.
        std::array<double, MAX_JOINTS> bad_q{};
        bad_q[0] = std::numeric_limits<double>::quiet_NaN();
        EXPECT_EQ(adapter.SyncFromFeedback(bad_q, {}, {}), VlaRuckigStatus::INVALID_STATE);
        bad_q[0] = 4.0;
        EXPECT_EQ(adapter.SyncFromFeedback(bad_q, {}, {}), VlaRuckigStatus::INVALID_STATE);
        bad_q[0] = 0.0; bad_q[7] = 0.01;
        EXPECT_EQ(adapter.SyncFromFeedback(bad_q, {}, {}), VlaRuckigStatus::INVALID_STATE);

        // Enter Tier-2 tail-coast brake when moving fast past execute_horizon_s.
        std::array<double, MAX_JOINTS> v_fast{}; v_fast[0] = 1.5;
        ASSERT_EQ(adapter.SyncFromFeedback({}, v_fast, {}), VlaRuckigStatus::OK);
        auto pkt = MakeBaseChunk(6, 10, 2, 1000000000ULL, 20000000u);
        for (uint16_t k = 0; k < 10u; ++k) pkt.wp[k].q[0] = 0.02 * static_cast<double>(k);
        VlaRuckigStepOutputPod out{};
        // At idx=4 >= execute_horizon_s(2), remaining time = 100 ms < t_stop(~250 ms) => TAIL_BRAKE!
        const uint64_t t_tail = 1000000000ULL + 80000000ULL;
        EXPECT_EQ(adapter.StepFromChunk(pkt, t_tail, out), VlaRuckigStatus::STOP2_ACTIVE);
        EXPECT_EQ(out.mode, VlaRuckigMode::TAIL_BRAKE);

        // Backward clock fails closed.
        EXPECT_EQ(adapter.StepFromChunk(pkt, t_tail - 1ULL, out), VlaRuckigStatus::INVALID_PACKET);

        // Fresh chunk arriving mid-tail-brake seamlessly resumes TRACKING!
        auto pkt2 = MakeBaseChunk(6, 6, 3, t_tail + 1000000ULL, 20000000u);
        pkt2.meta.chunk_id = 2ULL;
        for (uint16_t k = 0; k < 6u; ++k) pkt2.wp[k].q[0] = out.q[0] + 0.01 * static_cast<double>(k);
        EXPECT_EQ(adapter.StepFromChunk(pkt2, t_tail + 1000000ULL, out), VlaRuckigStatus::OK);
        EXPECT_EQ(out.mode, VlaRuckigMode::TRACKING);

        // horizon == 1 chunk executes cleanly.
        auto pkt_h1 = MakeBaseChunk(6, 1, 1, t_tail + 2000000ULL, 20000000u);
        pkt_h1.meta.chunk_id = 3ULL;
        pkt_h1.wp[0].q[0] = out.q[0];
        EXPECT_EQ(adapter.StepFromChunk(pkt_h1, t_tail + 2000000ULL, out), VlaRuckigStatus::OK);

        // UINT64_MAX near-wrap timestamps do not overflow.
        const uint64_t hi_obs = std::numeric_limits<uint64_t>::max() - 10000000ULL;
        auto pkt_hi = MakeBaseChunk(6, 5, 3, hi_obs, 20000000u);
        pkt_hi.meta.chunk_id = 4ULL;
        pkt_hi.meta.lease_expiry_ns = std::numeric_limits<uint64_t>::max();
        for (uint16_t k = 0; k < 5u; ++k) pkt_hi.wp[k].q[0] = out.q[0];
        EXPECT_EQ(adapter.StepFromChunk(pkt_hi, hi_obs + 5000000ULL, out), VlaRuckigStatus::OK);
        EXPECT_EQ(out.target_waypoint_idx, 1u);
    }

    // 2) Mixed 5-DOF PPPRR gantry (SI meters + rad, ADR-009) + overspeed/overaccel brake pre-trajectory recovery.
    {
        SafetyConfig sc5 = MakeSafetyCfg(5, 0);
        for (int i = 0; i < 3; ++i) {
            sc5.q_min[i] = -0.5; sc5.q_max[i] = 2.5; sc5.qd_max[i] = 1.2; sc5.qdd_max[i] = 4.0;
        }
        std::array<double, MAX_JOINTS> j5{15.0, 15.0, 15.0, 30.0, 30.0, 0, 0, 0, 0, 0, 0};
        SafetyDynamicLimitsPod dyn5{};
        ASSERT_EQ(BuildSafetyDynamicLimits(sc5, j5, dyn5, 1.0), DynamicLimitsStatus::OK);
        VlaRuckigAdapter adapter5;
        std::array<double, MAX_JOINTS> q0{0.5, 0.5, 0.5, 0.0, 0.0, 0, 0, 0, 0, 0, 0};
        ASSERT_EQ(adapter5.Configure(sc5, dyn5, q0), VlaRuckigStatus::OK);
        // Inject overspeed (1.8 > 1.2 m/s) and overaccel (6.0 > 4.0 m/s^2) via feedback.
        std::array<double, MAX_JOINTS> v_over{1.8, 0.0, 0.0, 0.0, 0.0, 0, 0, 0, 0, 0, 0};
        std::array<double, MAX_JOINTS> a_over{6.0, 0.0, 0.0, 0.0, 0.0, 0, 0, 0, 0, 0, 0};
        ASSERT_EQ(adapter5.SyncFromFeedback(q0, v_over, a_over), VlaRuckigStatus::OK);
        VlaRuckigStepOutputPod out{};
        VlaRuckigStatus st = adapter5.StepStop2(out);
        EXPECT_EQ(st, VlaRuckigStatus::STOP2_ACTIVE);
        for (int k = 5; k < MAX_JOINTS; ++k) EXPECT_DOUBLE_EQ(out.q[k], 0.0);
        // Also verify stopping envelope handles b > a_max (v0=2.0, a0=-8.0, a_max=5.0, j_max=20.0).
        JerkStoppingEnvelopePod env_b{};
        ASSERT_TRUE(ComputeJerkLimitedStoppingEnvelope(2.0, -8.0, 5.0, 20.0, 1.0, env_b));
        EXPECT_GT(env_b.stopping_distance, 0.0);
        EXPECT_DOUBLE_EQ(env_b.min_delta_q, 0.0);
    }

    // 3) Deep Dive 01 Pitfall #1 E2E: target vf near v_max with huge positive af MUST NOT overshoot v_max post-arrival!
    {
        const auto cfg = MakeSafetyCfg(6, 0);
        SafetyDynamicLimitsPod dyn{};
        ASSERT_EQ(BuildSafetyDynamicLimits(cfg, MakeJerk(6, 20.0), dyn, 1.0), DynamicLimitsStatus::OK);
        VlaRuckigConfigPod acfg{};
        acfg.max_obs_age_ns = 2000000000ULL;
        VlaRuckigAdapter adapter;
        ASSERT_EQ(adapter.Configure(cfg, dyn, {}, acfg), VlaRuckigStatus::OK);
        std::array<double, MAX_JOINTS> v_init{}; v_init[0] = 1.5;
        ASSERT_EQ(adapter.SyncFromFeedback({}, v_init, {}), VlaRuckigStatus::OK);
        auto pkt = MakeBaseChunk(6, 12, 10, 1000000000ULL, 100000000u);
        for (uint16_t k = 0; k < 12u; ++k) {
            pkt.wp[k].flags = VLA_WP_HAS_VEL | VLA_WP_HAS_ACC;
            pkt.wp[k].q[0] = (k == 0u) ? 0.0 : std::min(2.5, 0.80 + 0.15 * static_cast<double>(k - 1u));
            pkt.wp[k].qd[0] = 1.95;   // Near v_max = 2.0
            pkt.wp[k].qdd[0] = 6.0;   // Would overshoot 2.0 by +0.9 rad/s without 2-sided clamp!
        }
        VlaRuckigStepOutputPod out{};
        uint64_t now = 1000000000ULL;
        ASSERT_EQ(adapter.StepFromChunk(pkt, now, out), VlaRuckigStatus::OK);
        EXPECT_LT(out.clamped_target_af[0], 1.5);  // Strictly bounded by sqrt(2*20*0.05) = 1.4142
        EXPECT_GT(out.clamped_target_af[0], 1.4);
        const int arrival_ticks = static_cast<int>(std::ceil(out.trajectory_duration_s * 1000.0));
        ASSERT_LT(arrival_ticks, 700);
        for (int t = 1; t < arrival_ticks; ++t) {
            now += 1000000ULL;
            // Keep target on wp[1] by advancing via a fresh chunk or stepping cached trajectory within [0..arrival_ticks].
            auto pkt_t = pkt;
            pkt_t.meta.t_obs_ns = now - 1000000ULL;  // Keeps idx = 0 -> target_idx = 1 until arrival.
            pkt_t.meta.t_publish_ns = pkt_t.meta.t_obs_ns;
            pkt_t.meta.lease_expiry_ns = now + 5000000000ULL;
            ASSERT_EQ(adapter.StepFromChunk(pkt_t, now, out), VlaRuckigStatus::OK);
            EXPECT_LE(std::abs(out.qd[0]), cfg.qd_max[0] + 1e-6);
        }
        EXPECT_GT(out.qd[0], 1.85);
        EXPECT_GT(out.qdd[0], 1.2);
        // Immediately brake after arrival: post-arrival velocity must STILL never exceed v_max!
        VlaRuckigStatus st = VlaRuckigStatus::STOP2_ACTIVE;
        for (int t = 0; t < 1500 && st != VlaRuckigStatus::STOP2_STANDSTILL; ++t) {
            st = adapter.StepStop2(out);
            ASSERT_TRUE(st == VlaRuckigStatus::STOP2_ACTIVE || st == VlaRuckigStatus::STOP2_STANDSTILL);
            EXPECT_LE(std::abs(out.qd[0]), cfg.qd_max[0] + 1e-6);
        }
        EXPECT_EQ(st, VlaRuckigStatus::STOP2_STANDSTILL);
    }

    // 4) Adversarial regressions: 1000 ms H=50 coast under default 250ms max_obs_age, monotonicity replay,
    //    TAIL_BRAKE latch/standstill/post-TAIL_BRAKE StepStop2, cycle_ns > 200ms, and Catmull-Rom overflow.
    {
        const auto cfg = MakeSafetyCfg(6, 0);
        SafetyDynamicLimitsPod dyn{};
        ASSERT_EQ(BuildSafetyDynamicLimits(cfg, MakeJerk(6, 20.0), dyn, 1.0), DynamicLimitsStatus::OK);

        // cycle_ns > kMaxActionDtNs (200ms) fails closed in Configure().
        auto cfg_slow = cfg; cfg_slow.cycle_ns = 500000000ULL;
        SafetyDynamicLimitsPod dyn_slow{};
        ASSERT_EQ(BuildSafetyDynamicLimits(cfg_slow, MakeJerk(6, 20.0), dyn_slow, 1.0), DynamicLimitsStatus::OK);
        VlaRuckigAdapter slow_ad;
        EXPECT_EQ(slow_ad.Configure(cfg_slow, dyn_slow, {}), VlaRuckigStatus::INVALID_CONFIG);

        // Full H=50 (1000ms) chunk with DEFAULT VlaRuckigConfigPod (max_obs_age_ns=250ms) succeeds Tier-1 -> Tier-2 -> TAIL_BRAKE!
        VlaRuckigAdapter ad;
        ASSERT_EQ(ad.Configure(cfg, dyn, {}), VlaRuckigStatus::OK);
        auto pkt50 = MakeBaseChunk(6, 50, 15, 1000000000ULL, 20000000u);
        for (uint16_t k = 0; k < 50u; ++k) pkt50.wp[k].q[0] = 0.01 * static_cast<double>(k);
        VlaRuckigStepOutputPod out{};
        bool saw_tail = false, saw_standstill = false;
        for (int tick = 0; tick < 1050; ++tick) {
            const auto st = ad.StepFromChunk(pkt50, 1000000000ULL + static_cast<uint64_t>(tick) * 1000000ULL, out);
            ASSERT_TRUE(st == VlaRuckigStatus::OK || st == VlaRuckigStatus::STOP2_ACTIVE || st == VlaRuckigStatus::STOP2_STANDSTILL);
            if (out.mode == VlaRuckigMode::TAIL_BRAKE) saw_tail = true;
            if (st == VlaRuckigStatus::STOP2_STANDSTILL) { saw_standstill = true; break; }
        }
        EXPECT_TRUE(saw_tail && saw_standstill);
        // StepStop2 after TAIL_BRAKE standstill MUST switch mode from TAIL_BRAKE to STOP2_*.
        EXPECT_EQ(ad.StepStop2(out), VlaRuckigStatus::STOP2_STANDSTILL);
        EXPECT_EQ(out.mode, VlaRuckigMode::STOP2_VELOCITY);

        // Stale newly-arrived chunk (now - t_obs > 250ms) MUST fail closed!
        auto stale_new = MakeBaseChunk(6, 10, 5, 1500000000ULL, 20000000u);
        stale_new.meta.chunk_id = 2ULL;
        EXPECT_EQ(ad.StepFromChunk(stale_new, 2200000000ULL, out), VlaRuckigStatus::INVALID_PACKET);

        // Monotonicity: replay of older chunk_id or older session_epoch fails closed, even after SyncFromFeedback.
        auto fresh2 = MakeBaseChunk(6, 6, 3, 2200000000ULL, 20000000u);
        fresh2.meta.session_epoch = 2ULL; fresh2.meta.chunk_id = 5ULL;
        ASSERT_EQ(ad.StepFromChunk(fresh2, 2200000000ULL, out), VlaRuckigStatus::OK);
        ASSERT_EQ(ad.SyncFromFeedback(out.q, {}, {}), VlaRuckigStatus::OK);
        auto old_cid = fresh2; old_cid.meta.chunk_id = 4ULL;
        EXPECT_EQ(ad.StepFromChunk(old_cid, 2201000000ULL, out), VlaRuckigStatus::INVALID_PACKET);
        auto old_ep = fresh2; old_ep.meta.session_epoch = 1ULL; old_ep.meta.chunk_id = 99ULL;
        EXPECT_EQ(ad.StepFromChunk(old_ep, 2201000000ULL, out), VlaRuckigStatus::INVALID_PACKET);
        auto next_ep = MakeBaseChunk(6, 6, 3, 2202000000ULL, 20000000u);
        next_ep.meta.session_epoch = 3ULL; next_ep.meta.chunk_id = 1ULL;
        EXPECT_EQ(ad.StepFromChunk(next_ep, 2202000000ULL, out), VlaRuckigStatus::OK);

        // TAIL_BRAKE latch: stays in TAIL_BRAKE on same chunk after SyncFromFeedback(0), and standstill tail preserves mode/idx.
        VlaRuckigAdapter ad2;
        ASSERT_EQ(ad2.Configure(cfg, dyn, {}), VlaRuckigStatus::OK);
        std::array<double, MAX_JOINTS> v_init{}, a_init{}; v_init[0] = 0.2; a_init[0] = 6.0;
        ASSERT_EQ(ad2.SyncFromFeedback({}, v_init, a_init), VlaRuckigStatus::OK);
        auto p_tail = MakeBaseChunk(6, 25, 2, 1000000000ULL, 20000000u);
        for (uint16_t k = 0; k < 25u; ++k) p_tail.wp[k].q[0] = 0.05 * static_cast<double>(k);
        EXPECT_EQ(ad2.StepFromChunk(p_tail, 1080000000ULL, out), VlaRuckigStatus::STOP2_ACTIVE);
        EXPECT_EQ(out.mode, VlaRuckigMode::TAIL_BRAKE);
        ASSERT_EQ(ad2.SyncFromFeedback(out.q, {}, {}), VlaRuckigStatus::OK);
        EXPECT_EQ(ad2.StepFromChunk(p_tail, 1090000000ULL, out), VlaRuckigStatus::STOP2_STANDSTILL);
        EXPECT_EQ(out.mode, VlaRuckigMode::TAIL_BRAKE);

        VlaRuckigAdapter ad3;
        VlaRuckigConfigPod acfg3{}; acfg3.max_obs_age_ns = 2000000000ULL;
        ASSERT_EQ(ad3.Configure(cfg, dyn, {}, acfg3), VlaRuckigStatus::OK);
        EXPECT_EQ(ad3.StepFromChunk(p_tail, 1500000000ULL, out), VlaRuckigStatus::STOP2_STANDSTILL);
        EXPECT_EQ(out.mode, VlaRuckigMode::TAIL_BRAKE);
        EXPECT_EQ(out.target_waypoint_idx, 24u);

        // TAIL_BRAKE entered outside Omega must KEEP outside_braking_set == 1 across standstill & post-standstill ticks!
        VlaRuckigAdapter ad_out;
        std::array<double, MAX_JOINTS> q_edge{}, v_edge{};
        q_edge[0] = 2.95; v_edge[0] = 1.5;
        ASSERT_EQ(ad_out.Configure(cfg, dyn, q_edge, acfg3), VlaRuckigStatus::OK);
        ASSERT_EQ(ad_out.SyncFromFeedback(q_edge, v_edge, {}), VlaRuckigStatus::OK);
        auto p_edge = MakeBaseChunk(6, 5, 1, 1000000000ULL, 20000000u);
        for (uint16_t k = 0; k < 5u; ++k) p_edge.wp[k].q[0] = 2.95;
        uint64_t t_edge = 1080000000ULL;
        VlaRuckigStatus st_edge = VlaRuckigStatus::OK;
        for (int k = 0; k < 3000 && st_edge != VlaRuckigStatus::STOP2_STANDSTILL; ++k) {
            st_edge = ad_out.StepFromChunk(p_edge, t_edge, out);
            t_edge += 1000000ULL;
        }
        ASSERT_EQ(st_edge, VlaRuckigStatus::STOP2_STANDSTILL);
        EXPECT_EQ(out.outside_braking_set, 1u);
        EXPECT_LE(out.q[0], cfg.q_max[0]);
        EXPECT_EQ(ad_out.StepFromChunk(p_edge, t_edge, out), VlaRuckigStatus::STOP2_STANDSTILL);
        EXPECT_EQ(out.mode, VlaRuckigMode::TAIL_BRAKE);
        EXPECT_EQ(out.outside_braking_set, 1u);
        EXPECT_EQ(ad_out.SyncFromFeedback(out.q, out.qd, out.qdd), VlaRuckigStatus::OK);

        // Extreme Catmull-Rom slope overflow clamps to +vmax (not 0.0): starting at q=0, v=2 towards q=0.04 keeps v=+2!
        auto cfg_wide = cfg; cfg_wide.q_min[0] = -1e308; cfg_wide.q_max[0] = 1e308;
        SafetyDynamicLimitsPod dyn_w{};
        ASSERT_EQ(BuildSafetyDynamicLimits(cfg_wide, MakeJerk(6, 20.0), dyn_w, 1.0), DynamicLimitsStatus::OK);
        VlaRuckigAdapter ad4;
        ASSERT_EQ(ad4.Configure(cfg_wide, dyn_w, {}), VlaRuckigStatus::OK);
        std::array<double, MAX_JOINTS> v_cr{}; v_cr[0] = 2.0;
        ASSERT_EQ(ad4.SyncFromFeedback({}, v_cr, {}), VlaRuckigStatus::OK);
        auto p_wide = MakeBaseChunk(6, 4, 2, 1000000000ULL, 20000000u);
        p_wide.wp[0].q[0] = -1e308; p_wide.wp[1].q[0] = 0.04; p_wide.wp[2].q[0] = 1e308; p_wide.wp[3].q[0] = 1e308;
        for (int tick = 0; tick < 20; ++tick) {
            ASSERT_EQ(ad4.StepFromChunk(p_wide, 1000000000ULL + static_cast<uint64_t>(tick) * 1000000ULL, out), VlaRuckigStatus::OK);
        }
        EXPECT_NEAR(out.qd[0], 2.0, 1e-6);
    }
}

TEST(VlaRuckigAdapterProperty, StoppingEnvelopeMatchesActualRuckigStopTrajectory) {
    // Property: across 300 random (v0, a0, a_max, j_max) states, actual Ruckig VelocityInterface stop
    // trajectory peak excursion is ALWAYS bounded by ComputeJerkLimitedStoppingEnvelope (margin=1.0).
    XorShift64 rng{0x1122334455667788ULL};
    VlaRuckigAdapter adapter;
    for (int trial = 0; trial < 300; ++trial) {
        SafetyConfig cfg = MakeSafetyCfg(3, 0);
        cfg.q_min.fill(-1000.0); cfg.q_max.fill(1000.0);
        cfg.qd_max.fill(10.0);
        const double amax = rng.Uniform(2.0, 12.0);
        const double jmax = rng.Uniform(10.0, 60.0);
        cfg.qdd_max[0] = amax; cfg.qdd_max[1] = amax; cfg.qdd_max[2] = amax;
        SafetyDynamicLimitsPod dyn{};
        ASSERT_EQ(BuildSafetyDynamicLimits(cfg, MakeJerk(3, jmax), dyn, 1.0), DynamicLimitsStatus::OK);

        const double v0 = rng.Uniform(-3.0, 3.0);
        // Include |a0| > a_max on every 3rd trial to verify over-accel stopping envelope against Ruckig too.
        const double a_span = (trial % 3 == 0) ? (2.0 * amax) : amax;
        const double a0 = rng.Uniform(-a_span, a_span);
        JerkStoppingEnvelopePod env{};
        ASSERT_TRUE(ComputeJerkLimitedStoppingEnvelope(v0, a0, amax, jmax, 1.0, env));

        std::array<double, MAX_JOINTS> q_init{}, v_init{}, a_init{};
        v_init[0] = v0; a_init[0] = a0;
        ASSERT_EQ(adapter.Configure(cfg, dyn, q_init), VlaRuckigStatus::OK);
        ASSERT_EQ(adapter.SyncFromFeedback(q_init, v_init, a_init), VlaRuckigStatus::OK);

        double sim_min = 0.0, sim_max = 0.0;
        VlaRuckigStepOutputPod out{};
        VlaRuckigStatus st = VlaRuckigStatus::STOP2_ACTIVE;
        for (int k = 0; k < 4000 && st != VlaRuckigStatus::STOP2_STANDSTILL; ++k) {
            st = adapter.StepStop2(out);
            ASSERT_TRUE(st == VlaRuckigStatus::STOP2_ACTIVE || st == VlaRuckigStatus::STOP2_STANDSTILL);
            ASSERT_TRUE(std::isfinite(out.q[0]) && std::isfinite(out.qd[0]) &&
                        std::isfinite(out.qdd[0]) && std::isfinite(out.qddd[0]));
            EXPECT_LE(std::abs(out.qddd[0]), jmax + 1e-5);
            if (std::abs(a0) <= amax) EXPECT_LE(std::abs(out.qdd[0]), amax + 1e-6);
            for (int slot = 3; slot < MAX_JOINTS; ++slot) {
                EXPECT_DOUBLE_EQ(out.q[slot], 0.0);
                EXPECT_DOUBLE_EQ(out.qd[slot], 0.0);
                EXPECT_DOUBLE_EQ(out.qdd[slot], 0.0);
                EXPECT_DOUBLE_EQ(out.qddd[slot], 0.0);
                EXPECT_DOUBLE_EQ(out.clamped_target_af[slot], 0.0);
            }
            sim_min = std::min(sim_min, out.q[0]);
            sim_max = std::max(sim_max, out.q[0]);
        }
        ASSERT_EQ(st, VlaRuckigStatus::STOP2_STANDSTILL);
        EXPECT_GE(sim_min, env.min_delta_q - 1e-5);
        EXPECT_LE(sim_max, env.max_delta_q + 1e-5);
        EXPECT_LE(std::max(std::abs(sim_min), std::abs(sim_max)), env.stopping_distance + 1e-5);
    }

    // Also verify 5-array zero-tail invariant during 3-DOF StepFromChunk (with active non-zero clamped_target_af).
    {
        SafetyConfig cfg3 = MakeSafetyCfg(3, 0);
        SafetyDynamicLimitsPod dyn3{};
        ASSERT_EQ(BuildSafetyDynamicLimits(cfg3, MakeJerk(3, 30.0), dyn3, 1.0), DynamicLimitsStatus::OK);
        ASSERT_EQ(adapter.Configure(cfg3, dyn3, {}), VlaRuckigStatus::OK);
        auto pkt3 = MakeBaseChunk(3, 4, 2, 1000000000ULL, 20000000u);
        for (uint16_t k = 0; k < 4u; ++k) {
            pkt3.wp[k].flags = VLA_WP_HAS_VEL | VLA_WP_HAS_ACC;
            for (int j = 0; j < 3; ++j) {
                pkt3.wp[k].q[j] = 0.05 * static_cast<double>(k);
                pkt3.wp[k].qd[j] = 0.5;
                pkt3.wp[k].qdd[j] = 2.0;
            }
        }
        VlaRuckigStepOutputPod out{};
        ASSERT_EQ(adapter.StepFromChunk(pkt3, 1000000000ULL, out), VlaRuckigStatus::OK);
        EXPECT_GT(std::abs(out.clamped_target_af[0]), 0.1);
        for (int slot = 3; slot < MAX_JOINTS; ++slot) {
            EXPECT_DOUBLE_EQ(out.q[slot], 0.0);
            EXPECT_DOUBLE_EQ(out.qd[slot], 0.0);
            EXPECT_DOUBLE_EQ(out.qdd[slot], 0.0);
            EXPECT_DOUBLE_EQ(out.qddd[slot], 0.0);
            EXPECT_DOUBLE_EQ(out.clamped_target_af[slot], 0.0);
        }
    }
}

TEST(VlaRuckigAdapterProperty, Stop2NearBoundaryInsideBrakingSetSweep) {
    // Property: across 240 randomized multi-DOF trials strictly inside the braking set Omega
    // (covering braking_margin_scale >= 1.0, both STOP2_VELOCITY and STOP2_POSITION modes),
    // StepStop2 stays inside [q_min, q_max], respects |qd|<=qd_max, |qdd|<=qdd_max, |qddd|<=j_max,
    // keeps outside_braking_set == 0, preserves 5-array zero-tail, and reaches STOP2_STANDSTILL.
    XorShift64 rng{0x778899AABBCCDDEEULL};
    VlaRuckigAdapter adapter;
    const int dof_cycle[3] = {3, 6, 11};
    const int ext_cycle[3] = {0, 0, 5};
    int vel_mode_trials = 0;
    int pos_mode_trials = 0;

    for (int trial = 0; trial < 240; ++trial) {
        const int dof = dof_cycle[trial % 3];
        const int ext = ext_cycle[trial % 3];
        SafetyConfig cfg = MakeSafetyCfg(dof, ext);
        std::array<double, MAX_JOINTS> j_arr{};
        for (int i = 0; i < dof; ++i) {
            const auto u = static_cast<std::size_t>(i);
            cfg.q_min[u] = -3.0;
            cfg.q_max[u] = 3.0;
            cfg.qd_max[u] = rng.Uniform(1.2, 3.0);
            cfg.qdd_max[u] = rng.Uniform(3.0, 9.0);
            j_arr[u] = rng.Uniform(18.0, 60.0);
        }
        const bool near_case = (trial % 2 == 0);
        const double margin = near_case ? rng.Uniform(1.10, 1.50) : ((trial % 4 == 1) ? 1.0 : rng.Uniform(1.0, 1.25));
        SafetyDynamicLimitsPod dyn{};
        ASSERT_EQ(BuildSafetyDynamicLimits(cfg, j_arr, dyn, margin), DynamicLimitsStatus::OK);

        std::array<double, MAX_JOINTS> q0{}, v0{}, a0{};
        const bool rev_overshoot_case = near_case && (trial % 6 == 0);
        const bool exact_boundary_case = near_case && (trial % 4 == 0);
        for (int i = 0; i < dof; ++i) {
            const auto u = static_cast<std::size_t>(i);
            const double vmax = cfg.qd_max[u], amax = cfg.qdd_max[u], jmax = dyn.j_max[u];
            if (rev_overshoot_case && i == 0) {
                // Force strong reverse overshoot (a0*v0 < 0 with |v0| < b^2/(2*jmax)) inside Omega.
                const double b = std::min(amax, std::sqrt(2.0 * jmax * 0.75 * vmax));
                const double dv_min = (0.5 * b * b) / jmax;
                const double sgn = (trial % 12 == 0) ? 1.0 : -1.0;
                v0[u] = sgn * rng.Uniform(0.05 * dv_min, 0.65 * dv_min);
                a0[u] = -sgn * b;
            } else {
                // Pick dynamically admissible (v0, a0) so |v0| + a0^2/(2*jmax) <= 0.90*vmax.
                const double a_cap = std::min(amax, std::sqrt(2.0 * jmax * 0.40 * vmax));
                a0[u] = rng.Uniform(-a_cap, a_cap);
                const double v_rem = std::max(0.05, 0.90 * vmax - (a0[u] * a0[u]) / (2.0 * jmax));
                double v_draw = rng.Uniform(-v_rem, v_rem);
                if (i == 0 && near_case && std::abs(v_draw) < 0.35) v_draw = (v_draw >= 0.0) ? 0.55 : -0.55;
                v0[u] = std::clamp(v_draw, -v_rem, v_rem);
            }

            JerkStoppingEnvelopePod env_ex{}, env_sc{};
            ASSERT_TRUE(ComputeJerkLimitedStoppingEnvelope(v0[u], a0[u], amax, jmax, 1.0, env_ex));
            ASSERT_TRUE(ComputeJerkLimitedStoppingEnvelope(v0[u], a0[u], amax, jmax, margin, env_sc));

            const double pad = (exact_boundary_case && i == 0) ? 0.0 : 5.0e-4;
            const double q_lo_ex = cfg.q_min[u] - env_ex.min_delta_q + pad;
            const double q_hi_ex = cfg.q_max[u] - env_ex.max_delta_q - pad;
            ASSERT_LT(q_lo_ex, q_hi_ex);
            if (near_case && i == 0) {
                // Place inside exact Omega (including exact pad==0 boundary), triggering STOP2_POSITION.
                if (env_sc.max_delta_q >= std::abs(env_sc.min_delta_q)) {
                    const double q_trig = cfg.q_max[u] - env_sc.max_delta_q;
                    const double lo_pick = std::max(q_lo_ex, q_trig + 1.0e-4);
                    q0[u] = exact_boundary_case ? q_hi_ex : ((lo_pick < q_hi_ex) ? rng.Uniform(lo_pick, q_hi_ex) : q_hi_ex);
                } else {
                    const double q_trig = cfg.q_min[u] - env_sc.min_delta_q;
                    const double hi_pick = std::min(q_hi_ex, q_trig - 1.0e-4);
                    q0[u] = exact_boundary_case ? q_lo_ex : ((q_lo_ex < hi_pick) ? rng.Uniform(q_lo_ex, hi_pick) : q_lo_ex);
                }
                if (q0[u] + env_ex.max_delta_q > cfg.q_max[u]) q0[u] = std::nextafter(q0[u], cfg.q_min[u]);
                if (q0[u] + env_ex.min_delta_q < cfg.q_min[u]) q0[u] = std::nextafter(q0[u], cfg.q_max[u]);
            } else {
                const double q_lo_sc = cfg.q_min[u] - env_sc.min_delta_q + 0.05;
                const double q_hi_sc = cfg.q_max[u] - env_sc.max_delta_q - 0.05;
                if (q_lo_sc < q_hi_sc) {
                    q0[u] = rng.Uniform(q_lo_sc, q_hi_sc);
                } else {
                    q0[u] = 0.5 * (q_lo_ex + q_hi_ex);
                }
            }
        }

        ASSERT_EQ(adapter.Configure(cfg, dyn, q0), VlaRuckigStatus::OK);
        ASSERT_EQ(adapter.SyncFromFeedback(q0, v0, a0), VlaRuckigStatus::OK);

        VlaRuckigStepOutputPod out{};
        VlaRuckigStatus st = VlaRuckigStatus::STOP2_ACTIVE;
        VlaRuckigMode first_mode = VlaRuckigMode::IDLE;
        for (int step = 0; step < 5000 && st != VlaRuckigStatus::STOP2_STANDSTILL; ++step) {
            st = adapter.StepStop2(out);
            ASSERT_TRUE(st == VlaRuckigStatus::STOP2_ACTIVE || st == VlaRuckigStatus::STOP2_STANDSTILL);
            if (step == 0) first_mode = out.mode;
            EXPECT_EQ(out.outside_braking_set, 0u);
            for (int i = 0; i < dof; ++i) {
                const auto u = static_cast<std::size_t>(i);
                ASSERT_TRUE(std::isfinite(out.q[u]) && std::isfinite(out.qd[u]) &&
                            std::isfinite(out.qdd[u]) && std::isfinite(out.qddd[u]));
                EXPECT_GE(out.q[u], cfg.q_min[u]);
                EXPECT_LE(out.q[u], cfg.q_max[u]);
                EXPECT_LE(std::abs(out.qd[u]), cfg.qd_max[u] + 1e-6);
                EXPECT_LE(std::abs(out.qdd[u]), cfg.qdd_max[u] + 1e-6);
                EXPECT_LE(std::abs(out.qddd[u]), dyn.j_max[u] + 1e-5);
            }
            for (int slot = dof; slot < MAX_JOINTS; ++slot) {
                EXPECT_DOUBLE_EQ(out.q[slot], 0.0);
                EXPECT_DOUBLE_EQ(out.qd[slot], 0.0);
                EXPECT_DOUBLE_EQ(out.qdd[slot], 0.0);
                EXPECT_DOUBLE_EQ(out.qddd[slot], 0.0);
                EXPECT_DOUBLE_EQ(out.clamped_target_af[slot], 0.0);
            }
        }
        ASSERT_EQ(st, VlaRuckigStatus::STOP2_STANDSTILL);
        for (int i = 0; i < dof; ++i) {
            EXPECT_DOUBLE_EQ(out.qd[static_cast<std::size_t>(i)], 0.0);
            EXPECT_DOUBLE_EQ(out.qdd[static_cast<std::size_t>(i)], 0.0);
        }
        // Final standstill state MUST be accepted verbatim by SyncFromFeedback (zero 1-ULP boundary leak).
        EXPECT_EQ(adapter.SyncFromFeedback(out.q, out.qd, out.qdd), VlaRuckigStatus::OK);
        if (first_mode == VlaRuckigMode::STOP2_VELOCITY) ++vel_mode_trials;
        if (first_mode == VlaRuckigMode::STOP2_POSITION) ++pos_mode_trials;
    }
    EXPECT_GT(vel_mode_trials, 50);
    EXPECT_GT(pos_mode_trials, 50);
}

TEST(VlaRuckigAdapterZeroHeap, FourOverloadsLiveAndZeroAllocInHotPath) {
    // Step 1: Prove all 4 operator new overloads (including std::align_val_t) are live in this binary.
    {
        HeapGuard probe;
        int* p1 = new int(1);
        int* p2 = new int[4];
        auto* p3 = new AlignedProbe64();
        auto* p4 = new AlignedProbe64[2];
        EXPECT_GE(probe.Count(), 4u);
        delete p1; delete[] p2; delete p3; delete[] p4;
    }

    // Step 2: Prove 0 heap allocations across construct, configure, dynamic limits, stopping dist,
    // chunk tracking (replan + cached 1 kHz step), SyncFromFeedback, STOP 2 (Vel + Pos), and destroy!
    const auto cfg11 = MakeSafetyCfg(11, 5);
    const auto j11 = MakeJerk(11, 35.0);
    auto pkt = MakeBaseChunk(11, 10, 5, 1000000000ULL, 20000000u);
    for (uint16_t k = 0; k < 10u; ++k) {
        pkt.wp[k].flags = VLA_WP_HAS_VEL | VLA_WP_HAS_ACC;
        for (int j = 0; j < 11; ++j) {
            pkt.wp[k].q[j] = 0.01 * static_cast<double>(k) * (j % 2 == 0 ? 1.0 : -1.0);
            pkt.wp[k].qd[j] = 0.5 * (j % 2 == 0 ? 1.0 : -1.0);
            pkt.wp[k].qdd[j] = 2.0;
        }
    }

    HeapGuard guard;
    {
        SafetyDynamicLimitsPod dyn{};
        ASSERT_EQ(BuildSafetyDynamicLimits(cfg11, j11, dyn, 1.2), DynamicLimitsStatus::OK);
        double d_stop = 0.0;
        ASSERT_TRUE(ComputeJerkLimitedStoppingDistance(1.2, 2.5, 6.0, 35.0, 1.2, d_stop));

        VlaRuckigAdapter adapter;
        std::array<double, MAX_JOINTS> q0{};
        ASSERT_EQ(adapter.Configure(cfg11, dyn, q0), VlaRuckigStatus::OK);

        VlaRuckigStepOutputPod out{};
        uint64_t now = 1000000000ULL;
        for (int t = 0; t < 45; ++t) {
            const auto st = adapter.StepFromChunk(pkt, now, out);
            ASSERT_TRUE(st == VlaRuckigStatus::OK || st == VlaRuckigStatus::STOP2_ACTIVE ||
                        st == VlaRuckigStatus::STOP2_STANDSTILL);
            now += 1000000ULL;
        }
        // Exercise STOP2_VELOCITY (mid-range) AND STOP2_POSITION (near boundary) under 0-heap trap!
        std::array<double, MAX_JOINTS> q_mid{}, v_mid{};
        q_mid[0] = 0.0; v_mid[0] = 0.7;
        ASSERT_EQ(adapter.SyncFromFeedback(q_mid, v_mid, {}), VlaRuckigStatus::OK);
        for (int t = 0; t < 15; ++t) {
            const auto st = adapter.StepStop2(out);
            ASSERT_TRUE(st == VlaRuckigStatus::STOP2_ACTIVE || st == VlaRuckigStatus::STOP2_STANDSTILL);
            if (t == 0) ASSERT_EQ(out.mode, VlaRuckigMode::STOP2_VELOCITY);
        }
        std::array<double, MAX_JOINTS> q_near{}, v_near{};
        q_near[0] = 2.95; v_near[0] = 0.7;
        ASSERT_EQ(adapter.SyncFromFeedback(q_near, v_near, {}), VlaRuckigStatus::OK);
        for (int t = 0; t < 30; ++t) {
            const auto st = adapter.StepStop2(out);
            ASSERT_TRUE(st == VlaRuckigStatus::STOP2_ACTIVE || st == VlaRuckigStatus::STOP2_STANDSTILL);
            if (t == 0) ASSERT_EQ(out.mode, VlaRuckigMode::STOP2_POSITION);
        }
    }
    EXPECT_EQ(guard.Count(), 0u);
}

TEST(VlaRuckigAdapterFuzz, TenThousandStoppingEnvelopeAndTenThousandAdapterSteps) {
    XorShift64 rng{0xDEADBEEFCAFE0042ULL};

    // 10,000+ fuzz cases on ComputeJerkLimitedStoppingEnvelope (including NaN/Inf/extreme/normal).
    int valid_env = 0;
    for (int i = 0; i < 12000; ++i) {
        double v0 = rng.Uniform(-10.0, 10.0);
        double a0 = rng.Uniform(-30.0, 30.0);
        double amax = rng.Uniform(0.1, 20.0);
        double jmax = rng.Uniform(0.5, 100.0);
        double scale = rng.Uniform(1.0, 3.0);
        if (i % 97 == 0) v0 = std::numeric_limits<double>::quiet_NaN();
        if (i % 101 == 0) a0 = std::numeric_limits<double>::infinity();
        if (i % 103 == 0) scale = 0.5;
        if (i % 107 == 0) { v0 = 1e250; a0 = 1e250; }
        JerkStoppingEnvelopePod env{};
        env.stopping_distance = -999.0;
        const bool ok = ComputeJerkLimitedStoppingEnvelope(v0, a0, amax, jmax, scale, env);
        if (ok) {
            ++valid_env;
            ASSERT_TRUE(std::isfinite(env.stopping_distance) && env.stopping_distance >= 0.0);
            ASSERT_TRUE(std::isfinite(env.stopping_time_s) && env.stopping_time_s >= 0.0);
            ASSERT_TRUE(std::isfinite(env.min_delta_q) && env.min_delta_q <= 0.0);
            ASSERT_TRUE(std::isfinite(env.max_delta_q) && env.max_delta_q >= 0.0);
        } else {
            EXPECT_DOUBLE_EQ(env.stopping_distance, -999.0);
        }
    }
    EXPECT_GT(valid_env, 10000);

    // 10,000+ fuzz calls on 11-DOF VlaRuckigAdapter (random valid chunks, corrupted chunks, STOP 2, Sync).
    const auto cfg11 = MakeSafetyCfg(11, 5);
    SafetyDynamicLimitsPod dyn{};
    ASSERT_EQ(BuildSafetyDynamicLimits(cfg11, MakeJerk(11, 40.0), dyn, 1.1), DynamicLimitsStatus::OK);
    VlaRuckigAdapter adapter;
    std::array<double, MAX_JOINTS> cur_q{};
    ASSERT_EQ(adapter.Configure(cfg11, dyn, cur_q), VlaRuckigStatus::OK);

    uint64_t now = 10000000000ULL;
    uint64_t cid = 1ULL;
    int ok_steps = 0;
    for (int i = 0; i < 10500; ++i) {
        VlaRuckigStepOutputPod out{};
        const uint64_t mode_pick = rng.Next() % 100u;
        if (mode_pick < 10u) {
            const auto st = adapter.StepStop2(out);
            ASSERT_TRUE(st == VlaRuckigStatus::STOP2_ACTIVE || st == VlaRuckigStatus::STOP2_STANDSTILL);
            for (int j = 0; j < 11; ++j) {
                ASSERT_TRUE(std::isfinite(out.q[j]) && std::isfinite(out.qd[j]) &&
                            std::isfinite(out.qdd[j]) && std::isfinite(out.qddd[j]));
                EXPECT_LE(std::abs(out.qd[j]), cfg11.qd_max[j] + 1e-6);
                EXPECT_LE(std::abs(out.qdd[j]), cfg11.qdd_max[j] + 1e-6);
                EXPECT_LE(std::abs(out.qddd[j]), dyn.j_max[j] + 1e-5);
                EXPECT_DOUBLE_EQ(out.clamped_target_af[j], 0.0);
            }
        } else if (mode_pick < 15u) {
            auto pkt = MakeBaseChunk(11, 4, 2, now, 20000000u);
            pkt.meta.chunk_id = ++cid;
            pkt.wp[1].q[0] = (i % 2 == 0) ? std::numeric_limits<double>::quiet_NaN() : 99.0;
            EXPECT_EQ(adapter.StepFromChunk(pkt, now, out), VlaRuckigStatus::INVALID_PACKET);
        } else if (mode_pick < 19u) {
            // Admissible SyncFromFeedback (|qd| + qdd^2/(2*j_max) <= 0.9*qd_max) resets cached trajectory cleanly.
            std::array<double, MAX_JOINTS> fq{}, fqd{}, fqdd{};
            for (int j = 0; j < 11; ++j) {
                fq[j] = rng.Uniform(-2.5, 2.5);
                fqdd[j] = rng.Uniform(-4.0, 4.0);
                const double v_cap = std::max(0.1, 0.9 * cfg11.qd_max[j] - (fqdd[j] * fqdd[j]) / (2.0 * dyn.j_max[j]));
                fqd[j] = rng.Uniform(-v_cap, v_cap);
            }
            EXPECT_EQ(adapter.SyncFromFeedback(fq, fqd, fqdd), VlaRuckigStatus::OK);
        } else {
            auto pkt = MakeBaseChunk(11, 6, 4, now, 20000000u);
            pkt.meta.chunk_id = ++cid;
            for (uint16_t k = 0; k < 6u; ++k) {
                const bool use_va = ((i + k) % 3 == 0);
                pkt.wp[k].flags = use_va ? (VLA_WP_HAS_VEL | VLA_WP_HAS_ACC) : 0u;
                for (int j = 0; j < 11; ++j) {
                    pkt.wp[k].q[j] = rng.Uniform(-2.5, 2.5);
                    if (use_va) {
                        pkt.wp[k].qd[j] = rng.Uniform(-3.0, 3.0);
                        pkt.wp[k].qdd[j] = rng.Uniform(-12.0, 12.0);
                    }
                }
            }
            const auto st = adapter.StepFromChunk(pkt, now, out);
            ASSERT_EQ(st, VlaRuckigStatus::OK);
            ++ok_steps;
            const uint16_t tidx = out.target_waypoint_idx;
            const bool hv = (pkt.wp[tidx].flags & VLA_WP_HAS_VEL) != 0u;
            const double action_dt_s = static_cast<double>(pkt.meta.action_dt_ns) * 1.0e-9;
            for (int j = 0; j < 11; ++j) {
                ASSERT_TRUE(std::isfinite(out.q[j]) && std::isfinite(out.qd[j]) &&
                            std::isfinite(out.qdd[j]) && std::isfinite(out.qddd[j]));
                EXPECT_LE(std::abs(out.qd[j]), cfg11.qd_max[j] + 1e-6);
                EXPECT_LE(std::abs(out.qdd[j]), cfg11.qdd_max[j] + 1e-6);
                EXPECT_LE(std::abs(out.qddd[j]), dyn.j_max[j] + 1e-5);
                EXPECT_LE(std::abs(out.clamped_target_af[j]), cfg11.qdd_max[j] + 1e-12);
                double vf_exp = 0.0;
                if (hv) {
                    vf_exp = std::clamp(pkt.wp[tidx].qd[j], -cfg11.qd_max[j], cfg11.qd_max[j]);
                } else if (tidx > 0u && static_cast<uint16_t>(tidx + 1u) < pkt.meta.horizon) {
                    vf_exp = std::clamp((pkt.wp[tidx + 1u].q[j] - pkt.wp[tidx - 1u].q[j]) / (2.0 * action_dt_s),
                                        -cfg11.qd_max[j], cfg11.qd_max[j]);
                }
                const double dv_post = (out.clamped_target_af[j] * out.clamped_target_af[j]) / (2.0 * dyn.j_max[j]);
                EXPECT_LE(vf_exp + dv_post, cfg11.qd_max[j]);
                EXPECT_GE(vf_exp - dv_post, -cfg11.qd_max[j]);
            }
        }
        now += 1000000ULL;
    }
    EXPECT_GT(ok_steps, 8000);
}

TEST(VlaRuckigAdapterTiming, ElevenDofCachedStepAndFullReplanTiming) {
    const auto cfg11 = MakeSafetyCfg(11, 5);
    SafetyDynamicLimitsPod dyn{};
    ASSERT_EQ(BuildSafetyDynamicLimits(cfg11, MakeJerk(11, 40.0), dyn, 1.1), DynamicLimitsStatus::OK);
    VlaRuckigAdapter adapter;
    ASSERT_EQ(adapter.Configure(cfg11, dyn, {}), VlaRuckigStatus::OK);

    // 1) Measure 11-DOF full TargetCalculator<11> replans (2,000 random transitions).
    XorShift64 rng{0xABCD0123456789EFULL};
    std::vector<int64_t> replan_ns;
    replan_ns.reserve(2000);
    uint64_t now = 1000000000ULL;
    VlaRuckigStepOutputPod out{};
    for (int i = 0; i < 2000; ++i) {
        auto pkt = MakeBaseChunk(11, 4, 2, now, 20000000u);
        pkt.meta.chunk_id = static_cast<uint64_t>(i + 1);
        for (uint16_t k = 0; k < 4u; ++k) {
            pkt.wp[k].flags = VLA_WP_HAS_VEL | VLA_WP_HAS_ACC;
            for (int j = 0; j < 11; ++j) {
                pkt.wp[k].q[j] = rng.Uniform(-1.5, 1.5);
                pkt.wp[k].qd[j] = rng.Uniform(-1.5, 1.5);
                pkt.wp[k].qdd[j] = rng.Uniform(-4.0, 4.0);
            }
        }
        const auto t0 = std::chrono::steady_clock::now();
        ASSERT_EQ(adapter.StepFromChunk(pkt, now, out), VlaRuckigStatus::OK);
        const auto t1 = std::chrono::steady_clock::now();
        EXPECT_EQ(out.new_calculation, 1u);
        replan_ns.push_back(std::chrono::duration_cast<std::chrono::nanoseconds>(t1 - t0).count());
        now += 1000000ULL;
    }
    std::sort(replan_ns.begin(), replan_ns.end());
    std::cout << "[VLA_RUCKIG_11DOF_REPLAN_NS] n=" << replan_ns.size()
              << " p50=" << replan_ns[replan_ns.size() / 2]
              << " p99=" << replan_ns[(replan_ns.size() * 99) / 100]
              << " p999=" << replan_ns[(replan_ns.size() * 999) / 1000]
              << " max=" << replan_ns.back() << std::endl;
    EXPECT_LT(replan_ns[replan_ns.size() / 2], 200000);  // p50 < 200 us

    // 2) Measure 11-DOF cached 1 kHz evaluation steps at horizon=4 AND horizon=50 (20,000 steps each).
    auto bench_cached = [&](uint16_t horizon, uint64_t cid_base, const char* tag) {
        std::vector<int64_t> eval_ns;
        eval_ns.reserve(20000);
        for (int block = 0; block < 200; ++block) {
            auto pkt = MakeBaseChunk(11, horizon, static_cast<uint16_t>(horizon > 2u ? horizon / 2u : 1u), now, 120000000u);
            pkt.meta.chunk_id = cid_base + static_cast<uint64_t>(block);
            for (uint16_t k = 0; k < horizon; ++k) {
                for (int j = 0; j < 11; ++j) pkt.wp[k].q[j] = rng.Uniform(-1.0, 1.0);
            }
            ASSERT_EQ(adapter.StepFromChunk(pkt, now, out), VlaRuckigStatus::OK);
            now += 1000000ULL;
            for (int step = 0; step < 100; ++step) {
                const auto t0 = std::chrono::steady_clock::now();
                ASSERT_EQ(adapter.StepFromChunk(pkt, now, out), VlaRuckigStatus::OK);
                const auto t1 = std::chrono::steady_clock::now();
                EXPECT_EQ(out.new_calculation, 0u);
                eval_ns.push_back(std::chrono::duration_cast<std::chrono::nanoseconds>(t1 - t0).count());
                now += 1000000ULL;
            }
        }
        std::sort(eval_ns.begin(), eval_ns.end());
        std::cout << "[" << tag << "] n=" << eval_ns.size()
                  << " p50=" << eval_ns[eval_ns.size() / 2]
                  << " p99=" << eval_ns[(eval_ns.size() * 99) / 100]
                  << " p999=" << eval_ns[(eval_ns.size() * 999) / 1000]
                  << " max=" << eval_ns.back() << std::endl;
        EXPECT_LT(eval_ns[eval_ns.size() / 2], 10000);  // p50 < 10 us
        EXPECT_LT(eval_ns[(eval_ns.size() * 99) / 100], 50000);  // p99 < 50 us
    };
    bench_cached(4u, 10000ULL, "VLA_RUCKIG_11DOF_CACHED_1KHZ_H4_NS");
    bench_cached(50u, 20000ULL, "VLA_RUCKIG_11DOF_CACHED_1KHZ_H50_NS");
}

// R3 4-Group Verification Suite for V6-U4B: FdccAdmittance (5A/5B), Energy Tank 2-Pass,
// Series-PC, RtCycle CLAMP Rollback, 4-overload 0-heap trap, and 1 kHz ContactWallBench 3x6 Matrix.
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

// Include ONLY FdccAdmittance.hpp first to prove compile-time decoupling (D4).
#include "robotcore/rt/FdccAdmittance.hpp"

namespace robotcore::safety { class SafetyShield; struct SafetyInput; struct SafetyVerdict; struct SafetyDynamicLimitsPod; }
namespace robotcore::rt { class RtCycle; struct RtRollbackEventPod; }
namespace robotcore::kinematics { struct UrdfChain11Pod; }
namespace robotcore::trajectory { class VlaRuckigAdapter; }
namespace ruckig { template <std::size_t> class Ruckig; }

namespace {
template <typename T, typename = void> struct IsComplete : std::false_type {};
template <typename T> struct IsComplete<T, std::void_t<decltype(sizeof(T))>> : std::true_type {};

static_assert(!IsComplete<robotcore::safety::SafetyShield>::value, "FdccAdmittance.hpp must not pull SafetyShield.hpp");
static_assert(!IsComplete<robotcore::safety::SafetyInput>::value, "FdccAdmittance.hpp must not pull SafetyShield.hpp");
static_assert(!IsComplete<robotcore::safety::SafetyVerdict>::value, "FdccAdmittance.hpp must not pull SafetyShield.hpp");
static_assert(!IsComplete<robotcore::safety::SafetyDynamicLimitsPod>::value, "FdccAdmittance.hpp must not pull SafetyDynamicLimits.hpp");
static_assert(!IsComplete<robotcore::rt::RtCycle>::value, "FdccAdmittance.hpp must not pull RtCycle.hpp");
static_assert(!IsComplete<robotcore::rt::RtRollbackEventPod>::value, "FdccAdmittance.hpp must not pull RtCycle.hpp");
static_assert(!IsComplete<robotcore::kinematics::UrdfChain11Pod>::value, "FdccAdmittance.hpp must not pull NdofKinematics.hpp");
static_assert(!IsComplete<robotcore::trajectory::VlaRuckigAdapter>::value, "FdccAdmittance.hpp must not pull VlaRuckigAdapter.hpp");
static_assert(!IsComplete<ruckig::Ruckig<11>>::value, "FdccAdmittance.hpp must not pull Ruckig");
static_assert(sizeof(robotcore::safety::SafetyConfig) == 792u, "SafetyConfig ABI must stay 792 B");
static_assert(alignof(robotcore::rt::FdccAdmittance) == 64u && sizeof(robotcore::rt::FdccAdmittance) == 4096u);
}  // namespace

// Include remaining headers ONLY after proving FdccAdmittance.hpp decoupling above.
#include "robotcore/kinematics/NdofKinematics.hpp"
#include "robotcore/rt/RtCycle.hpp"
#include "robotcore/safety/SafetyDynamicLimits.hpp"
#include "robotcore/safety/SafetyShield.hpp"
#include "robotcore/trajectory/VlaRuckigAdapter.hpp"
#include "simulator/ContactWallBench.hpp"
#include "simulator/SimulatedDrive.hpp"

// 4-overload global heap trap (scalar, array, align_val_t scalar, align_val_t array).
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

void* operator new(std::size_t sz) { if (void* p = AllocUnaligned(sz)) return p; throw std::bad_alloc(); }
void* operator new[](std::size_t sz) { if (void* p = AllocUnaligned(sz)) return p; throw std::bad_alloc(); }
void* operator new(std::size_t sz, std::align_val_t al) { if (void* p = AllocAligned(sz, al)) return p; throw std::bad_alloc(); }
void* operator new[](std::size_t sz, std::align_val_t al) { if (void* p = AllocAligned(sz, al)) return p; throw std::bad_alloc(); }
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
using namespace robotcore;
using namespace robotcore::kinematics;
using namespace robotcore::rt;
using namespace robotcore::safety;
using namespace robotcore::trajectory;
constexpr int kMaxJ = robotcore::safety::MAX_JOINTS;

struct HeapGuard {
    HeapGuard() { g_heap_allocs.store(0u, std::memory_order_relaxed); g_trap_heap.store(true, std::memory_order_release); }
    ~HeapGuard() { g_trap_heap.store(false, std::memory_order_release); }
    uint64_t Count() const { return g_heap_allocs.load(std::memory_order_acquire); }
};

struct XorShift64 {
    uint64_t s = 0x5636553442464443ULL;
    uint64_t Next() { uint64_t x = s; x ^= x << 13; x ^= x >> 7; x ^= x << 17; s = x; return x; }
    double Uniform(double lo, double hi) { return lo + (static_cast<double>(Next() >> 11) * (1.0 / 9007199254740992.0)) * (hi - lo); }
};

FtWrenchFeedbackV1 MakeFt(uint32_t seq, uint64_t ts_ns, const std::array<double, 6>& w, uint32_t flags = FT_STATUS_VALID) {
    FtWrenchFeedbackV1 ft{};
    ft.header = {FT_MAGIC_V1, VLA_ABI_VERSION_V1, sizeof(ft), 0u};
    ft.seq = seq; ft.ts_ns = ts_ns; ft.status_flags = flags;
    for (int i = 0; i < 6; ++i) { ft.wrench_sensor_n_nm[i] = w[static_cast<std::size_t>(i)]; ft.wrench_tcp_comp_n_nm[i] = w[static_cast<std::size_t>(i)]; }
    return ft;
}

UrdfChain11Pod MakePpprr5Chain() {
    UrdfChain11Pod c{};
    c.arm_dof = 5; c.ext_dof = 0; c.configured = 1;
    c.family = KinematicFamily::GANTRY_CARTESIAN_3_TO_5;
    c.task_mask = TaskSpaceMask::XYZ_TOOL_AXIS_5DOF;
    c.joints[0] = {{0, 0, 0}, {0, 0, 0}, {1, 0, 0}, 1.0, -0.5, 3.0, JointKind::PRISMATIC, {}};
    c.joints[1] = {{0, 0, 0}, {0, 0, 0}, {0, 1, 0}, 1.0, -0.5, 2.0, JointKind::PRISMATIC, {}};
    c.joints[2] = {{0, 0, 0}, {0, 0, 0}, {0, 0, 1}, 1.0, -1.0, 0.5, JointKind::PRISMATIC, {}};
    c.joints[3] = {{0, 0, 0}, {0, 0, 0}, {1, 0, 0}, 1.0, -1.5, 1.5, JointKind::REVOLUTE, {}};
    c.joints[4] = {{0, 0, 0}, {0, 0, 0}, {0, 1, 0}, 1.0, -1.5, 1.5, JointKind::REVOLUTE, {}};
    c.flange_xyz_mm = {0, 0, -100.0}; c.flange_rpy_rad = {PI, 0.0, 0.0};
    return c;
}

UrdfChain11Pod MakeSerial6rChain() {
    UrdfChain11Pod c{};
    c.arm_dof = 6; c.ext_dof = 0; c.configured = 1;
    c.family = KinematicFamily::SERIAL_6R;
    c.task_mask = TaskSpaceMask::SE3_6DOF;
    c.joints[0] = {{0, 0, 450}, {0, 0, 0}, {0, 0, 1}, 1.0, -3.0, 3.0, JointKind::REVOLUTE, {}};
    c.joints[1] = {{150, 0, 0}, {0, 0, 0}, {0, 1, 0}, 1.0, -2.0, 2.0, JointKind::REVOLUTE, {}};
    c.joints[2] = {{0, 0, 760}, {0, 0, 0}, {0, 1, 0}, 1.0, -2.5, 2.5, JointKind::REVOLUTE, {}};
    c.joints[3] = {{200, 0, 150}, {0, 0, 0}, {1, 0, 0}, 1.0, -3.0, 3.0, JointKind::REVOLUTE, {}};
    c.joints[4] = {{640, 0, 0}, {0, 0, 0}, {0, 1, 0}, 1.0, -2.2, 2.2, JointKind::REVOLUTE, {}};
    c.joints[5] = {{100, 0, 0}, {0, 0, 0}, {1, 0, 0}, 1.0, -6.0, 6.0, JointKind::REVOLUTE, {}};
    c.flange_xyz_mm = {0, 0, 0}; c.flange_rpy_rad = {0, 0.5 * PI, 0};
    return c;
}

SafetyConfig MakeSafetyCfgFromChain(const UrdfChain11Pod& ch, Strictness strict = Strictness::HARD_REJECT) {
    SafetyConfig sc{};
    sc.num_joints = static_cast<int>(ch.arm_dof) + static_cast<int>(ch.ext_dof);
    sc.num_external_axes = static_cast<int>(ch.ext_dof);
    sc.cycle_ns = 1000000ULL; sc.stale_feedback_ns = 5000000ULL; sc.stale_command_ns = 2000000ULL;
    sc.strictness = strict;
    sc.check_velocity = true; sc.check_acceleration = true;
    sc.check_cartesian = false; sc.check_singularity = false; sc.check_process = false;
    sc.kinematics_configured = true; sc.allow_seam_offset = true;
    sc.tcp_xyz_mm = {0.0, 0.0, 120.0}; sc.tcp_rpy_rad = {0.0, 0.0, 0.0};
    for (int i = 0; i < sc.num_joints; ++i) {
        const auto u = static_cast<std::size_t>(i);
        const bool pris = (ch.joints[u].kind == JointKind::PRISMATIC);
        sc.q_min[u] = ch.joints[u].q_min; sc.q_max[u] = ch.joints[u].q_max;
        sc.qd_max[u] = pris ? 1.5 : 3.0; sc.qdd_max[u] = pris ? 8.0 : 15.0;
    }
    return sc;
}

simulator::Limits MakeDriveLimits(const SafetyConfig& sc, const std::array<double, kMaxJ>& q0) {
    simulator::Limits lim{};
    lim.joints = sc.num_joints;
    lim.minimum = sc.q_min; lim.maximum = sc.q_max; lim.max_velocity = sc.qd_max; lim.initial_q = q0;
    return lim;
}

RtCommandV1 MakeRtCmd(uint32_t seq, uint64_t ts_ns, const std::array<double, kMaxJ>& q,
                      const std::array<double, kMaxJ>& qd, int nj, uint32_t op = RT_OP_SETPOINT) {
    RtCommandV1 c{};
    c.header = {RT_MAGIC_V1, RT_ABI_VERSION_V1, sizeof(c), 0u};
    c.seq = seq; c.ts_ns = ts_ns; c.opcode = op; c.override_pct = 1.0f;
    for (int i = 0; i < nj; ++i) { c.q[i] = q[static_cast<std::size_t>(i)]; c.qd[i] = qd[static_cast<std::size_t>(i)]; }
    return c;
}

void ComputeTcpVelMps(const NdofJacobian6x11& j_raw, const double qd[RT_MAX_JOINTS], int nj, double out_v[3]) {
    for (int r = 0; r < 3; ++r) {
        double s = 0.0;
        for (int j = 0; j < nj; ++j) s += j_raw[static_cast<std::size_t>(11 * r + j)] * 1.0e-3 * qd[j];
        out_v[r] = s;
    }
}

}  // namespace

// ============================================================================
// GROUP 1: UNIT TESTS
// ============================================================================

TEST(FdccAdmittanceUnit, StableParamsCalculatorAndNormalJacobianGain) {
    EXPECT_STREQ(ToString(FdccStatus::OK), "OK");
    EXPECT_STREQ(ToString(FdccStatus::FRAME_MISMATCH), "FRAME_MISMATCH");
    EXPECT_STREQ(ToString(FdccStatus::FT_OVERLOAD), "FT_OVERLOAD");
    EXPECT_STREQ(ToString(static_cast<FdccStatus>(99)), "UNKNOWN");

    FdccStabilityQueryPod q{};
    q.k_env_n_per_m = 500000.0; q.b_env_ns_per_m = 100.0; q.dt_s = 0.001;
    q.lpf_cutoff_hz = 30.0; q.c_d_factor = 2.0; q.min_damping_ratio = 1.2;
    q.f_limit_n = 150.0; q.impact_damping_scale = 1.5; q.j_tn_norm_sq = 2.5; q.delay_ticks = 16u;
    FdccStableParamsPod out{};
    ASSERT_TRUE(ComputeStableFdccParams(q, out));
    EXPECT_GT(out.effective_delay_s, 0.017);
    EXPECT_NEAR(out.d_v_min_ns_per_m, 2.0 * 500000.0 * out.effective_delay_s, 1e-9);
    EXPECT_NEAR(out.d_q_min_si, out.d_v_min_ns_per_m * 2.5, 1e-9);
    EXPECT_GT(out.m_v_max_kg, 0.0);
    EXPECT_GT(out.h_q_max_si, 0.0);
    EXPECT_GT(out.max_safe_approach_vel_mps, 0.0);
    EXPECT_LT(out.max_safe_approach_vel_mps * 500000.0 * 0.017, 150.0);

    // c_D must be in [1.8, 2.0]; fail-closed preserves out.
    const FdccStableParamsPod saved = out;
    auto bad = q; bad.c_d_factor = 1.79;
    EXPECT_FALSE(ComputeStableFdccParams(bad, out));
    bad = q; bad.c_d_factor = 2.01;
    EXPECT_FALSE(ComputeStableFdccParams(bad, out));
    bad = q; bad.k_env_n_per_m = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(ComputeStableFdccParams(bad, out));
    bad = q; bad.j_tn_norm_sq = 0.0;
    EXPECT_FALSE(ComputeStableFdccParams(bad, out));
    bad = q; bad.reserved = 1u;
    EXPECT_FALSE(ComputeStableFdccParams(bad, out));
    EXPECT_DOUBLE_EQ(out.d_v_min_ns_per_m, saved.d_v_min_ns_per_m);

    // Normal Jacobian gain ||J_SI^T n||^2 check.
    NdofJacobian6x11 jraw{};
    jraw[22 + 0] = 1000.0;  // 1.0 m/rad along Z
    jraw[22 + 1] = 2000.0;  // 2.0 m/rad along Z
    double gsq = 0.0;
    ASSERT_TRUE(ComputeNormalJacobianGainSq(jraw, 6, {0.0, 0.0, 1.0}, gsq));
    EXPECT_NEAR(gsq, 1.0 + 4.0, 1e-12);
    EXPECT_FALSE(ComputeNormalJacobianGainSq(jraw, 6, {0.0, 0.0, 0.0}, gsq));
    EXPECT_FALSE(ComputeNormalJacobianGainSq(jraw, 0, {0.0, 0.0, 1.0}, gsq));
}

TEST(FdccAdmittanceUnit, ConfigValidationFtFailClosedLpfDeadbandAndSaturatedFreeze) {
    const auto chain = MakeSerial6rChain();
    const auto sc = MakeSafetyCfgFromChain(chain);
    FdccAdmittance fdcc;
    FdccCartesianOutputPod cout{};
    EXPECT_EQ(fdcc.StepCartesian({}, MakeFt(1u, 1000000ULL, {}), 1000000ULL, cout), FdccStatus::NOT_CONFIGURED);

    FdccConfigPod cfg{};
    cfg.working_frame = VLA_FRAME_TCP;  // TCP cannot be working_frame
    EXPECT_EQ(fdcc.Configure(sc, cfg), FdccStatus::INVALID_CONFIG);
    cfg.working_frame = VLA_FRAME_BASE;
    cfg.ft_wrench_frame = VLA_FRAME_WORKPIECE;  // mixing BASE vs WORKPIECE rejected
    EXPECT_EQ(fdcc.Configure(sc, cfg), FdccStatus::FRAME_MISMATCH);
    cfg.ft_wrench_frame = VLA_FRAME_BASE;
    cfg.tank_damping_harvest_ratio = 1.05;
    EXPECT_EQ(fdcc.Configure(sc, cfg), FdccStatus::INVALID_CONFIG);
    cfg.tank_damping_harvest_ratio = 0.8;
    std::array<double, kMaxJ> bad_tail{}; bad_tail[9] = 0.01;
    EXPECT_EQ(fdcc.Configure(sc, cfg, bad_tail), FdccStatus::INVALID_INPUT);
    // ADR-010 joint deviation caps enforced fail-closed: REVOLUTE <= 0.35 rad, PRISMATIC <= 0.010 m.
    auto bad_cap = cfg; bad_cap.max_delta_q[0] = 0.36;
    EXPECT_EQ(fdcc.Configure(sc, bad_cap), FdccStatus::INVALID_CONFIG);
    bad_cap = cfg; bad_cap.joint_kinds[0] = JointKind::PRISMATIC; bad_cap.max_delta_q[0] = 0.011;
    EXPECT_EQ(fdcc.Configure(sc, bad_cap), FdccStatus::INVALID_CONFIG);

    cfg.lpf_cutoff_hz = 30.0;
    cfg.deadband_n_nm = {2.0, 2.0, 2.0, 0.2, 0.2, 0.2};
    cfg.k_i_force_inv_s = {2.0, 2.0, 2.0, 0.5, 0.5, 0.5};
    cfg.i_max_n_nm = {20.0, 20.0, 20.0, 5.0, 5.0, 5.0};
    ASSERT_EQ(fdcc.Configure(sc, cfg), FdccStatus::OK);
    // Failed reconfigure must leave configured state intact.
    auto bad_cfg = cfg; bad_cfg.m_virt_kg_kgm2[0] = -1.0;
    EXPECT_EQ(fdcc.Configure(sc, bad_cfg), FdccStatus::INVALID_CONFIG);
    EXPECT_TRUE(fdcc.IsConfigured());

    // Fail-closed F/T checks: bad header, bad flags, NaN in any of 12 elements, overload, stale/future, seq tamper.
    FdccCartesianInputPod cin{};
    uint64_t now = 10000000ULL;
    auto ft_bad = MakeFt(1u, now, {0, 0, 10, 0, 0, 0});
    ft_bad.header.magic = 0u;
    EXPECT_EQ(fdcc.StepCartesian(cin, ft_bad, now, cout), FdccStatus::FT_FAULT);
    ft_bad = MakeFt(1u, now, {0, 0, 10, 0, 0, 0}, FT_STATUS_FAULT | FT_STATUS_VALID);
    EXPECT_EQ(fdcc.StepCartesian(cin, ft_bad, now, cout), FdccStatus::FT_FAULT);
    ft_bad = MakeFt(1u, now, {0, 0, 10, 0, 0, 0}, 0u);  // missing VALID
    EXPECT_EQ(fdcc.StepCartesian(cin, ft_bad, now, cout), FdccStatus::FT_FAULT);
    ft_bad = MakeFt(1u, now, {0, 0, 10, 0, 0, 0}, FT_STATUS_VALID | FT_STATUS_OVERLOAD);
    EXPECT_EQ(fdcc.StepCartesian(cin, ft_bad, now, cout), FdccStatus::FT_OVERLOAD);
    for (int k = 0; k < 6; ++k) {
        auto f1 = MakeFt(1u, now, {}); f1.wrench_sensor_n_nm[k] = std::numeric_limits<double>::quiet_NaN();
        EXPECT_EQ(fdcc.StepCartesian(cin, f1, now, cout), FdccStatus::FT_FAULT);
        auto f2 = MakeFt(1u, now, {}); f2.wrench_tcp_comp_n_nm[k] = std::numeric_limits<double>::infinity();
        EXPECT_EQ(fdcc.StepCartesian(cin, f2, now, cout), FdccStatus::FT_FAULT);
    }
    EXPECT_EQ(fdcc.StepCartesian(cin, MakeFt(1u, now + 1ULL, {}), now, cout), FdccStatus::FT_STALE);
    EXPECT_EQ(fdcc.StepCartesian(cin, MakeFt(1u, now - cfg.max_ft_age_ns - 1ULL, {}), now, cout), FdccStatus::FT_STALE);

    // Deadband suppresses <= 1.8 N even through 4.3% Butterworth step overshoot; exact 2.0 N settles to 0.0 at DC!
    uint32_t seq = 0u;
    for (int step = 0; step < 30; ++step) {
        now += 1000000ULL;
        ASSERT_EQ(fdcc.StepCartesian(cin, MakeFt(++seq, now, {1.5, -1.8, 1.8, 0.1, -0.18, 0.0}), now, cout), FdccStatus::OK);
        for (int a = 0; a < 6; ++a) EXPECT_DOUBLE_EQ(cout.f_ext_filtered_n_nm[static_cast<std::size_t>(a)], 0.0);
    }
    // Same seq with identical ts_ns & payload (lower-rate F/T hold) succeeds; tampering fails closed.
    const auto held = MakeFt(seq, now, {1.5, -1.8, 1.8, 0.1, -0.18, 0.0});
    now += 1000000ULL;
    EXPECT_EQ(fdcc.StepCartesian(cin, held, now, cout), FdccStatus::OK);
    auto tamper = held; tamper.wrench_tcp_comp_n_nm[2] = 50.0;
    EXPECT_EQ(fdcc.StepCartesian(cin, tamper, now, cout), FdccStatus::FT_STALE);
    auto back_seq = MakeFt(seq - 1u, now, {});
    EXPECT_EQ(fdcc.StepCartesian(cin, back_seq, now, cout), FdccStatus::FT_STALE);

    // Position axis S_p applies deadband (25 - 2 = 23 N); force axis S_f skips deadband (exact 25 N, 0 bias)!
    for (int step = 0; step < 250; ++step) {
        now += 1000000ULL;
        ASSERT_EQ(fdcc.StepCartesian(cin, MakeFt(++seq, now, {0, 0, 25.0, 0, 0, 0}), now, cout), FdccStatus::OK);
    }
    EXPECT_NEAR(cout.f_ext_filtered_n_nm[2], 23.0, 0.05);  // S_p: 25 N DC - 2 N deadband = 23 N
    // Single-branch integrity: mixing StepJoint onto a 5A instance fails closed.
    FdccJointInputPod bad_mix{}; FdccJointOutputPod bad_jout{};
    EXPECT_EQ(fdcc.StepJoint(bad_mix, MakeFt(seq + 1u, now + 1000000ULL, {}), now + 1000000ULL, bad_jout), FdccStatus::INVALID_INPUT);

    // Force axis S_f has 0 deadband bias + FT_STATUS_SATURATED freezes I_f exactly while yielding passively.
    cin.force_axis_mask = 0x04u; cin.f_desired_n_nm[2] = 10.0;
    for (int step = 0; step < 30; ++step) {
        now += 1000000ULL;
        ASSERT_EQ(fdcc.StepCartesian(cin, MakeFt(++seq, now, {0, 0, 25.0, 0, 0, 0}), now, cout), FdccStatus::OK);
    }
    EXPECT_NEAR(cout.f_ext_filtered_n_nm[2], 25.0, 0.05);  // S_f: exact 25 N (no +2 N deadband bias)
    const double i_before_sat = cout.force_integral_n_nm[2];
    EXPECT_GT(i_before_sat, 0.5);
    for (int step = 0; step < 20; ++step) {
        now += 1000000ULL;
        ASSERT_EQ(fdcc.StepCartesian(cin, MakeFt(++seq, now, {0, 0, 200.0, 0, 0, 0}, FT_STATUS_VALID | FT_STATUS_SATURATED), now, cout), FdccStatus::OK);
        EXPECT_EQ(cout.ft_saturated, 1u);
        EXPECT_DOUBLE_EQ(cout.force_integral_n_nm[2], i_before_sat);
        EXPECT_GT(cout.delta_xd_mps_rads[2], 0.0);
    }
}

TEST(FdccAdmittanceUnit, FrameRotationSo3GuardAndPpprr5DofTaskMaskEliminatesToolSpinTorque) {
    const auto ppprr = MakePpprr5Chain();
    const auto sc = MakeSafetyCfgFromChain(ppprr);
    FdccConfigPod cfg{};
    cfg.working_frame = VLA_FRAME_BASE;
    cfg.ft_wrench_frame = VLA_FRAME_TCP;
    cfg.task_mask = TaskSpaceMask::XYZ_TOOL_AXIS_5DOF;
    cfg.lpf_cutoff_hz = 0.0;
    cfg.deadband_n_nm.fill(0.0);
    cfg.d_virt_nsm_nmsrad = {500, 500, 500, 10, 10, 10};
    cfg.m_virt_kg_kgm2 = {0.2, 0.2, 0.2, 0.02, 0.02, 0.02};
    cfg.d_joint_si.fill(200.0);
    cfg.h_joint_si.fill(0.2);
    for (int i = 0; i < 5; ++i) {
        const auto u = static_cast<std::size_t>(i);
        cfg.joint_kinds[u] = ppprr.joints[u].kind;
        cfg.max_delta_q[u] = (ppprr.joints[u].kind == JointKind::PRISMATIC) ? 0.010 : 0.35;
    }

    FdccAdmittance fdcc;
    ASSERT_EQ(fdcc.Configure(sc, cfg), FdccStatus::OK);

    // Non-SO(3) transforms fail closed (reflection det=-1, scale 2x, bad bottom row).
    FdccCartesianInputPod cin{};
    FdccCartesianOutputPod cout{};
    cin.work_to_tcp = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, -1, 0, 0, 0, 0, 1};  // det = -1!
    EXPECT_EQ(fdcc.StepCartesian(cin, MakeFt(1u, 1000000ULL, {0, 0, 10, 0, 0, 0}), 1000000ULL, cout), FdccStatus::INVALID_INPUT);
    cin.work_to_tcp = {2, 0, 0, 0, 0, 2, 0, 0, 0, 0, 2, 0, 0, 0, 0, 1};
    EXPECT_EQ(fdcc.StepCartesian(cin, MakeFt(1u, 1000000ULL, {0, 0, 10, 0, 0, 0}), 1000000ULL, cout), FdccStatus::INVALID_INPUT);
    cin.work_to_tcp = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 2};
    EXPECT_EQ(fdcc.StepCartesian(cin, MakeFt(1u, 1000000ULL, {0, 0, 10, 0, 0, 0}), 1000000ULL, cout), FdccStatus::INVALID_INPUT);
    // Mixing BASE vs WORKPIECE fails with FRAME_MISMATCH.
    cin.work_to_tcp = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    cin.desired_wrench_frame = VLA_FRAME_WORKPIECE;
    EXPECT_EQ(fdcc.StepCartesian(cin, MakeFt(1u, 1000000ULL, {}), 1000000ULL, cout), FdccStatus::FRAME_MISMATCH);
    cin.desired_wrench_frame = VLA_FRAME_TCP;

    // Tilted 5-DOF PPPRR tool pose: pure torque around TCP z_tcp MUST be eliminated to ~0!
    const std::array<double, kMaxJ> q_tilt{0.5, 0.3, -0.2, 0.25, -0.35};
    FkTransform fk_tilt{}; NdofJacobian6x11 j_tilt{};
    ASSERT_EQ(ComputeNdofArmJacobian(ppprr, q_tilt, sc.tcp_xyz_mm, sc.tcp_rpy_rad, j_tilt, &fk_tilt), NdofStatus::OK);
    cin.work_to_tcp = fk_tilt;
    ASSERT_EQ(fdcc.StepCartesian(cin, MakeFt(1u, 2000000ULL, {10.0, 0.0, 0.0, 0.0, 0.0, 15.0}), 2000000ULL, cout), FdccStatus::OK);
    // TCP Fx=10 rotates to 10 * col0(R); TCP Tz=15 (along z_tcp) is eliminated!
    EXPECT_NEAR(cout.f_ext_filtered_n_nm[0], 10.0 * fk_tilt[0], 1e-11);
    EXPECT_NEAR(cout.f_ext_filtered_n_nm[1], 10.0 * fk_tilt[4], 1e-11);
    EXPECT_NEAR(cout.f_ext_filtered_n_nm[2], 10.0 * fk_tilt[8], 1e-11);
    EXPECT_NEAR(cout.f_ext_filtered_n_nm[3], 0.0, 1e-12);
    EXPECT_NEAR(cout.f_ext_filtered_n_nm[4], 0.0, 1e-12);
    EXPECT_NEAR(cout.f_ext_filtered_n_nm[5], 0.0, 1e-12);
    EXPECT_NEAR(cout.delta_xd_mps_rads[3], 0.0, 1e-12);
    EXPECT_NEAR(cout.delta_xd_mps_rads[4], 0.0, 1e-12);
    EXPECT_NEAR(cout.delta_xd_mps_rads[5], 0.0, 1e-12);

    // Same pure spin torque along z_tcp in Branch 5B produces ZERO joint motion on all 5 joints!
    FdccAdmittance fdcc_j;
    ASSERT_EQ(fdcc_j.Configure(sc, cfg, q_tilt), FdccStatus::OK);
    FdccJointInputPod jin{};
    jin.q_nom = q_tilt; jin.jac_raw_6x11 = j_tilt; jin.work_to_tcp = fk_tilt; jin.desired_wrench_frame = VLA_FRAME_TCP;
    FdccJointOutputPod jout{};
    ASSERT_EQ(fdcc_j.StepJoint(jin, MakeFt(1u, 3000000ULL, {0, 0, 0, 0, 0, 20.0}), 3000000ULL, jout), FdccStatus::OK);
    for (int j = 0; j < kMaxJ; ++j) EXPECT_NEAR(jout.delta_qd[static_cast<std::size_t>(j)], 0.0, 1e-12);
    // Bending torque Tx=10 perpendicular to z_tcp DOES drive revolute wrist joints cleanly!
    ASSERT_EQ(fdcc_j.StepJoint(jin, MakeFt(2u, 4000000ULL, {0, 0, 0, 10.0, 0, 0}), 4000000ULL, jout), FdccStatus::OK);
    EXPECT_GT(std::hypot(jout.delta_qd[3], jout.delta_qd[4]), 1e-4);
    for (int j = 5; j < kMaxJ; ++j) EXPECT_DOUBLE_EQ(jout.q_virt[static_cast<std::size_t>(j)], 0.0);
}

TEST(FdccAdmittanceUnit, BackwardEulerAStabilityTank2PassSeriesPcAndRollbackModes) {
    const auto sc = MakeSafetyCfgFromChain(MakeSerial6rChain(), Strictness::MIXED);
    // 1) Stiff Backward Euler stability where D_v*dt/M_v = 50 >> 2 (Explicit Euler diverges instantly!).
    {
        FdccConfigPod cfg{};
        cfg.lpf_cutoff_hz = 0.0; cfg.deadband_n_nm.fill(0.0);
        cfg.m_virt_kg_kgm2.fill(0.1); cfg.d_virt_nsm_nmsrad.fill(5000.0);  // D*dt/M = 50.0!
        cfg.k_virt_nm_nmrad.fill(2000.0);
        FdccAdmittance f;
        ASSERT_EQ(f.Configure(sc, cfg), FdccStatus::OK);
        FdccCartesianInputPod cin{}; FdccCartesianOutputPod cout{};
        for (uint32_t k = 1u; k <= 500u; ++k) {
            ASSERT_EQ(f.StepCartesian(cin, MakeFt(k, k * 1000000ULL, {0, 0, 100.0, 0, 0, 0}), k * 1000000ULL, cout), FdccStatus::OK);
            EXPECT_TRUE(std::isfinite(cout.delta_x_m_rad[2]) && std::abs(cout.delta_x_m_rad[2]) <= 0.05);
        }
        const double exact_05s = 0.05 * (1.0 - std::exp(-0.5 / 2.5));
        EXPECT_NEAR(cout.delta_x_m_rad[2], exact_05s, 0.0005);  // matches analytical overdamped response (tau=2.5 s)
    }

    // 2) Energy Tank 2-Pass: tank_damping_harvest_ratio = 0.0 drains -> Pass 2 drops alpha=0 & blocks K_use jump!
    {
        FdccConfigPod cfg{};
        cfg.lpf_cutoff_hz = 0.0; cfg.deadband_n_nm.fill(0.0);
        cfg.m_virt_kg_kgm2.fill(0.5); cfg.d_virt_nsm_nmsrad.fill(400.0); cfg.k_virt_nm_nmrad.fill(20000.0);
        cfg.max_delta_x_m_rad.fill(0.2);
        cfg.tank_e_init_j = 0.06; cfg.tank_e_min_j = 0.05; cfg.tank_e_max_j = 1.0;
        cfg.tank_damping_harvest_ratio = 0.0;
        FdccAdmittance f;
        ASSERT_EQ(f.Configure(sc, cfg), FdccStatus::OK);
        FdccCartesianInputPod cin{}; FdccCartesianOutputPod cout{};
        cin.force_axis_mask = 0x04u; cin.f_desired_n_nm[2] = -80.0;  // active pull to drain 0.01 J tank rapidly
        bool saw_pass2 = false;
        uint32_t seq = 0u;
        for (int k = 0; k < 200; ++k) {
            ++seq;
            ASSERT_EQ(f.StepCartesian(cin, MakeFt(seq, seq * 1000000ULL, {}), seq * 1000000ULL, cout), FdccStatus::OK);
            EXPECT_GE(cout.tank_energy_j, cfg.tank_e_min_j - 1e-12);
            EXPECT_LE(cout.tank_energy_j, cfg.tank_e_init_j + 1e-12);  // harvest=0 never recharges
            if (cout.tank_pass2_active != 0u) { saw_pass2 = true; break; }
        }
        EXPECT_TRUE(saw_pass2);
        const double t_at_pass2 = cout.tank_energy_j;
        EXPECT_GE(t_at_pass2, cfg.tank_e_min_j);
        EXPECT_LT(t_at_pass2, cfg.tank_e_min_j + 0.005);
        // Push delta_x to ~0.01 m passively so 0.5*20000*dx^2 ~ 1.0 J >> remaining headroom above T_min:
        // switching force_axis_mask 0x04 -> 0x00 MUST trigger Pass 2 and block stiffness jump K=0->20000!
        cin.f_desired_n_nm[2] = 0.0;
        for (int k = 0; k < 40; ++k) {
            ++seq;
            ASSERT_EQ(f.StepCartesian(cin, MakeFt(seq, seq * 1000000ULL, {0, 0, 150.0, 0, 0, 0}), seq * 1000000ULL, cout), FdccStatus::OK);
        }
        ASSERT_GT(std::abs(cout.delta_x_m_rad[2]), 0.005);
        const double t_before_jump = cout.tank_energy_j;
        cin.force_axis_mask = 0u;
        ++seq;
        ASSERT_EQ(f.StepCartesian(cin, MakeFt(seq, seq * 1000000ULL, {}), seq * 1000000ULL, cout), FdccStatus::OK);
        EXPECT_EQ(cout.tank_pass2_active, 1u);
        EXPECT_DOUBLE_EQ(cout.tank_energy_j, t_before_jump);
    }

    // 3) Series-PC (D6) activates on pure compliance when stored spring recoil drives E_obs_pre < 0,
    //    integrates delta_x AFTER PC, and preserves E_obs on rollback!
    {
        FdccConfigPod cfg{};
        cfg.lpf_cutoff_hz = 0.0; cfg.deadband_n_nm.fill(0.0);
        cfg.m_virt_kg_kgm2.fill(0.2); cfg.d_virt_nsm_nmsrad.fill(10.0); cfg.k_virt_nm_nmrad.fill(8000.0);
        cfg.tank_e_init_j = 0.005; cfg.tank_e_min_j = 0.001; cfg.tank_e_max_j = 0.005;  // cap E_obs at 0.005 J
        cfg.enable_series_pc = 1u;
        FdccAdmittance f;
        ASSERT_EQ(f.Configure(sc, cfg), FdccStatus::OK);
        FdccCartesianInputPod cin{}; FdccCartesianOutputPod cout{};
        // Compress spring to store ~2.5 J elastic energy while E_obs is capped at 0.005 J, then lower external force
        // to +20 N so spring recoils backward (delta_xd < 0 while f_ext = +20 N > 0 -> f_ext * v < 0 -> E_obs_pre < 0!).
        uint32_t seq = 0u;
        for (int k = 0; k < 80; ++k) {
            ++seq;
            ASSERT_EQ(f.StepCartesian(cin, MakeFt(seq, seq * 1000000ULL, {0, 0, 200.0, 0, 0, 0}), seq * 1000000ULL, cout), FdccStatus::OK);
        }
        bool saw_pc = false;
        double dx_prev = cout.delta_x_m_rad[2];
        for (int k = 0; k < 60; ++k) {
            ++seq;
            ASSERT_EQ(f.StepCartesian(cin, MakeFt(seq, seq * 1000000ULL, {0, 0, 20.0, 0, 0, 0}), seq * 1000000ULL, cout), FdccStatus::OK);
            if (cout.series_pc_active != 0u) {
                saw_pc = true;
                EXPECT_GE(cout.e_obs_j, -1e-12);
                // Verify delta_x was integrated AFTER Series-PC: dx_k == dx_{k-1} + dt * dxd_k.
                EXPECT_NEAR(cout.delta_x_m_rad[2], dx_prev + 0.001 * cout.delta_xd_mps_rads[2], 1e-12);
                break;
            }
            dx_prev = cout.delta_x_m_rad[2];
        }
        EXPECT_TRUE(saw_pc);
        const double e_before = cout.e_obs_j, t_before = cout.tank_energy_j;
        f.Rollback({}, {}, 0u, 1u);
        EXPECT_LE(f.StateSnapshot().e_obs_j, e_before);
        EXPECT_LE(f.TankEnergyJ(), t_before);
    }

    // 4) Rollback D1 (fb_valid==0) & D2 (rollback_resets_deviation=1 vs 0) + LPF preservation!
    for (uint8_t reset_dev : {uint8_t{1u}, uint8_t{0u}}) {
        FdccConfigPod cfg{};
        cfg.lpf_cutoff_hz = 25.0; cfg.deadband_n_nm.fill(0.0);
        cfg.d_joint_si.fill(100.0); cfg.h_joint_si.fill(0.5);
        cfg.rollback_resets_deviation = reset_dev;
        std::array<double, kMaxJ> q_init{0.1, 0.2, 0.0, 0.0, 0.3, 0.0};
        FdccAdmittance f;
        ASSERT_EQ(f.Configure(sc, cfg, q_init), FdccStatus::OK);
        NdofJacobian6x11 jraw{}; jraw[22 + 0] = 1000.0;
        FdccJointInputPod jin{}; jin.q_nom = q_init; jin.jac_raw_6x11 = jraw; jin.force_axis_mask = 0x04u;
        FdccJointOutputPod jout{};
        for (uint32_t k = 1u; k <= 30u; ++k) {
            ASSERT_EQ(f.StepJoint(jin, MakeFt(k, k * 1000000ULL, {0, 0, 30.0, 0, 0, 0}), k * 1000000ULL, jout), FdccStatus::OK);
        }
        const auto pre_rb = f.StateSnapshot();
        const double lpf_out_pre = jout.f_ext_filtered_n_nm[2];
        ASSERT_GT(std::abs(pre_rb.delta_q[0]), 1e-4);
        ASSERT_GT(std::abs(pre_rb.force_integral_n_nm[2]), 1e-4);

        // fb_valid == 0 MUST NOT overwrite q_virt from corrupt feedback!
        std::array<double, kMaxJ> junk_q{2.5, 2.5, 2.5, 2.5, 2.5, 2.5};
        f.Rollback(junk_q, junk_q, 0u, 1u);
        const auto after_bad_fb = f.StateSnapshot();
        EXPECT_DOUBLE_EQ(after_bad_fb.q_virt[0], pre_rb.q_virt[0]);
        EXPECT_DOUBLE_EQ(after_bad_fb.delta_qd[0], 0.0);
        EXPECT_DOUBLE_EQ(after_bad_fb.force_integral_n_nm[2], 0.0);
        EXPECT_LE(after_bad_fb.tank_energy_j, pre_rb.tank_energy_j);

        // fb_valid == 1 honors rollback_resets_deviation (1 -> delta_q=0; 0 -> clamp(ref_q - last_q_nom)).
        std::array<double, kMaxJ> fb_q = q_init; fb_q[0] += 0.02;
        f.Rollback(fb_q, {}, 1u, 0u);
        const auto after_ok_fb = f.StateSnapshot();
        EXPECT_NEAR(after_ok_fb.q_virt[0], fb_q[0], 1e-12);
        if (reset_dev == 1u) EXPECT_DOUBLE_EQ(after_ok_fb.delta_q[0], 0.0);
        else EXPECT_NEAR(after_ok_fb.delta_q[0], 0.02, 1e-12);
        EXPECT_LE(after_ok_fb.tank_energy_j, after_bad_fb.tank_energy_j);

        // LPF state was preserved across both rollbacks (next tick stays near steady-state filtered 30 N, not reset to ~0!).
        ASSERT_EQ(f.StepJoint(jin, MakeFt(31u, 31000000ULL, {0, 0, 30.0, 0, 0, 0}), 31000000ULL, jout), FdccStatus::OK);
        EXPECT_GT(jout.f_ext_filtered_n_nm[2], 0.8 * lpf_out_pre);
    }

    // 5) Exact Both-Direction Rollback Energy Tank Invariant:
    //    (a) unexecuted step gained harvest (T_post > T_pre) -> Rollback strips fake recharge back to T_pre!
    //    (b) unexecuted step spent active energy (T_post < T_pre) -> Rollback keeps T_post (0 refund)!
    //    (c) 1000 consecutive step+rollback ticks never recharge tank above initial energy!
    {
        FdccConfigPod cfg{};
        cfg.lpf_cutoff_hz = 0.0; cfg.deadband_n_nm.fill(0.0);
        cfg.m_virt_kg_kgm2.fill(0.2); cfg.d_virt_nsm_nmsrad.fill(200.0); cfg.k_virt_nm_nmrad.fill(0.0);
        cfg.tank_e_init_j = 0.50; cfg.tank_e_min_j = 0.05; cfg.tank_e_max_j = 5.0; cfg.tank_damping_harvest_ratio = 0.8;
        FdccAdmittance f;
        ASSERT_EQ(f.Configure(sc, cfg), FdccStatus::OK);
        FdccCartesianInputPod cin{}; FdccCartesianOutputPod cout{};
        // (a) Pure external push harvests damping energy (+dT > 0), then Rollback MUST revert to 0.50!
        ASSERT_EQ(f.StepCartesian(cin, MakeFt(1u, 1000000ULL, {0, 0, 100.0, 0, 0, 0}), 1000000ULL, cout), FdccStatus::OK);
        ASSERT_GT(cout.tank_energy_j, 0.50);
        f.Rollback({}, {}, 1u, 0u);
        EXPECT_DOUBLE_EQ(f.TankEnergyJ(), 0.50);
        // (b) Active pull drains tank (T_post < 0.50), then Rollback MUST NOT refund back to 0.50!
        cin.force_axis_mask = 0x04u; cin.f_desired_n_nm[2] = -100.0;
        ASSERT_EQ(f.StepCartesian(cin, MakeFt(2u, 2000000ULL, {}), 2000000ULL, cout), FdccStatus::OK);
        ASSERT_LT(cout.tank_energy_j, 0.50);
        const double t_spent = cout.tank_energy_j;
        f.Rollback({}, {}, 1u, 0u);
        EXPECT_DOUBLE_EQ(f.TankEnergyJ(), t_spent);
        // (c) 1000x consecutive harvest-step + rollback stress: tank stays <= t_spent!
        cin.force_axis_mask = 0u; cin.f_desired_n_nm[2] = 0.0;
        for (uint32_t k = 3u; k <= 1002u; ++k) {
            ASSERT_EQ(f.StepCartesian(cin, MakeFt(k, k * 1000000ULL, {0, 0, 120.0, 0, 0, 0}), k * 1000000ULL, cout), FdccStatus::OK);
            f.Rollback({}, {}, 1u, static_cast<uint8_t>(k & 1u));
            EXPECT_LE(f.TankEnergyJ(), t_spent + 1e-15);
        }
    }
}

// ============================================================================
// GROUP 2: PROPERTY, 0-HEAP TRAP (4 OVERLOADS), 1 KHZ CONTACTWALLBENCH 3x6 MATRIX
// ============================================================================

TEST(FdccAdmittanceProperty, ZeroHeapTrap4OverloadsAcrossFdccRtCycleAndBench) {
    // Self-check that the trap catches all 4 global operator new overloads.
    {
        HeapGuard hg;
        int* p1 = new int(1); delete p1;
        int* p2 = new int[4]; delete[] p2;
        auto* p3 = new AlignedProbe64{}; delete p3;
        auto* p4 = new AlignedProbe64[2]; delete[] p4;
        EXPECT_EQ(hg.Count(), 4u);
    }

    const auto chain = MakeSerial6rChain();
    const auto sc = MakeSafetyCfgFromChain(chain, Strictness::MIXED);
    const std::array<double, kMaxJ> q0{0.0, 0.35, -0.2, 0.0, 0.55, 0.0};
    NdofJacobian6x11 jraw{}; FkTransform fk0{};
    ASSERT_EQ(ComputeNdofArmJacobian(chain, q0, sc.tcp_xyz_mm, sc.tcp_rpy_rad, jraw, &fk0), NdofStatus::OK);

    HeapGuard hg;
    FdccStabilityQueryPod sq{}; FdccStableParamsPod sp{};
    double gsq = 0.0;
    EXPECT_TRUE(ComputeNormalJacobianGainSq(jraw, 6, {0, 0, 1}, gsq));
    sq.j_tn_norm_sq = gsq;
    EXPECT_TRUE(ComputeStableFdccParams(sq, sp));

    FdccConfigPod cfg{};
    cfg.enable_series_pc = 1u;
    FdccAdmittance fdcc_5a, fdcc_5b;
    EXPECT_EQ(fdcc_5a.Configure(sc, cfg, q0), FdccStatus::OK);
    EXPECT_EQ(fdcc_5b.Configure(sc, cfg, q0), FdccStatus::OK);
    simulator::ContactWallBench bench(simulator::ContactWallConfig::HardSteel());
    RtCycle cyc(sc);
    auto hook = [](void* ctx, const RtRollbackEventPod& ev) noexcept {
        const auto& rq = (ev.publish != 0u && ev.hard_halt == 0u) ? ev.clamped_q : ev.ref_q;
        const auto& rqd = (ev.publish != 0u && ev.hard_halt == 0u) ? ev.clamped_qd : ev.ref_qd;
        static_cast<FdccAdmittance*>(ctx)->Rollback(rq, rqd, ev.fb_valid, ev.hard_halt);
    };
    EXPECT_TRUE(cyc.RegisterRollbackHook(hook, &fdcc_5b));

    const double pos[3] = {0.0, 0.0, -0.0005}, vel[3] = {0.0, 0.0, -0.01};
    for (uint32_t k = 1u; k <= 50u; ++k) {
        const uint64_t now = 10000000ULL + k * 1000000ULL;
        const auto wr = bench.Step(pos, vel, now);
        FdccCartesianInputPod cin{}; cin.work_to_tcp = fk0;
        FdccCartesianOutputPod cout{};
        EXPECT_EQ(fdcc_5a.StepCartesian(cin, wr.feedback, now, cout), FdccStatus::OK);
        FdccJointInputPod jin{}; jin.q_nom = q0; jin.jac_raw_6x11 = jraw; jin.work_to_tcp = fk0;
        FdccJointOutputPod jout{};
        EXPECT_EQ(fdcc_5b.StepJoint(jin, wr.feedback, now, jout), FdccStatus::OK);

        RtFeedbackV1 fb{}; fb.header = {RT_MAGIC_V1, RT_ABI_VERSION_V1, sizeof(fb), 0u};
        fb.seq = k; fb.ts_ns = now; fb.status_flags = RT_STATUS_RUNNING; fb.safety.verdict = RT_VERDICT_ACCEPT;
        for (int i = 0; i < 6; ++i) fb.q[i] = q0[static_cast<std::size_t>(i)];
        auto cmd = MakeRtCmd(k, now, jout.q_virt, jout.qd_virt, 6);
        if (k == 20u) cmd.q[0] += 0.5;             // trigger CLAMP rollback
        if (k == 30u) fb.status_flags = RT_STATUS_ESTOP;  // trigger REJECT rollback
        (void)cyc.Prepare(cmd, fb, now);
    }
    EXPECT_EQ(hg.Count(), 0u);
}

TEST(FdccAdmittanceProperty, ContactWallBench1kHzMatrix3x6Branch5aToQp11ZeroOverload) {
    const auto chain = MakeSerial6rChain();
    const auto sc = MakeSafetyCfgFromChain(chain, Strictness::MIXED);
    const auto m6 = BuildSafetyKinematicsModel(chain);
    const std::array<double, kMaxJ> q0{0.0, 0.35, -0.25, 0.0, 0.60, 0.0};
    FkTransform fk0{}; NdofJacobian6x11 j0{};
    ASSERT_EQ(ComputeNdofWorkcellRelativeFkAndJacobian(chain, q0, sc.tcp_xyz_mm, sc.tcp_rpy_rad, fk0, j0), NdofStatus::OK);

    const std::array<simulator::ContactWallConfig, 3> presets{
        simulator::ContactWallConfig::CompliantPad(),
        simulator::ContactWallConfig::HardSteel(),
        simulator::ContactWallConfig::RigidFixture()};
    const std::array<uint32_t, 6> delays{0u, 1u, 3u, 4u, 8u, 16u};

    NdofQpLimitsPod qlim{}; qlim.num_joints = 6; qlim.q_min = sc.q_min; qlim.q_max = sc.q_max; qlim.qd_max = sc.qd_max; qlim.qdd_max = sc.qdd_max;
    NdofQpConfigPod qcfg{}; qcfg.dt_s = 0.001;

    for (const auto& base_wcfg : presets) {
        for (uint32_t d_ticks : delays) {
            auto wcfg = base_wcfg;
            wcfg.delay_ticks = d_ticks;
            // Place horizontal wall 0.3 mm below initial TCP Z, normal pointing +Z out of wall.
            wcfg.wall_point_m = {fk0[3] * 1e-3, fk0[7] * 1e-3, fk0[11] * 1e-3 - 0.0003};
            wcfg.wall_normal = {0.0, 0.0, 1.0};
            simulator::ContactWallBench bench(wcfg);

            FdccStabilityQueryPod sq{};
            sq.k_env_n_per_m = wcfg.stiffness_n_per_m; sq.b_env_ns_per_m = wcfg.damping_ns_per_m;
            sq.dt_s = 0.001; sq.lpf_cutoff_hz = 30.0; sq.c_d_factor = 2.0; sq.min_damping_ratio = 1.2;
            sq.f_limit_n = 150.0; sq.impact_damping_scale = 1.5; sq.delay_ticks = d_ticks;
            FdccStableParamsPod sp{};
            ASSERT_TRUE(ComputeStableFdccParams(sq, sp));

            FdccConfigPod fcfg{};
            fcfg.lpf_cutoff_hz = 30.0; fcfg.deadband_n_nm = {1.0, 1.0, 1.0, 0.1, 0.1, 0.1};
            fcfg.m_virt_kg_kgm2 = {std::min(0.5, sp.m_v_max_kg), std::min(0.5, sp.m_v_max_kg), std::min(0.5, sp.m_v_max_kg), 0.05, 0.05, 0.05};
            fcfg.d_virt_nsm_nmsrad = {sp.d_v_min_ns_per_m, sp.d_v_min_ns_per_m, sp.d_v_min_ns_per_m, 40.0, 40.0, 40.0};
            fcfg.k_virt_nm_nmrad.fill(0.0);
            fcfg.impact_damping_scale = 1.5; fcfg.impact_boost_duration_s = 0.04;
            FdccAdmittance fdcc;
            ASSERT_EQ(fdcc.Configure(sc, fcfg, q0), FdccStatus::OK);

            RtCycle cyc(sc, m6);
            auto hook = [](void* ctx, const RtRollbackEventPod& ev) noexcept {
                const auto& rq = (ev.publish != 0u && ev.hard_halt == 0u) ? ev.clamped_q : ev.ref_q;
                const auto& rqd = (ev.publish != 0u && ev.hard_halt == 0u) ? ev.clamped_qd : ev.ref_qd;
                static_cast<FdccAdmittance*>(ctx)->Rollback(rq, rqd, ev.fb_valid, ev.hard_halt);
            };
            ASSERT_TRUE(cyc.RegisterRollbackHook(hook, &fdcc));
            simulator::SimulatedDrive drive(MakeDriveLimits(sc, q0));
            uint64_t now = 1000000000ULL;
            auto fb = drive.Step(nullptr, now);
            ASSERT_EQ(fb.safety.verdict, RT_VERDICT_ACCEPT);

            // Descend bounded nominal distance 2.5 mm (0.3 mm air + 2.2 mm target depth inside 50 mm cap), then hold & settle.
            const double v_app = std::min(0.8 * sp.max_safe_approach_vel_mps, 0.025);
            const uint32_t approach_ticks = static_cast<uint32_t>(std::ceil(0.0025 / (v_app * 0.001)));
            const uint32_t total_ticks = approach_ticks + 500u;
            double max_f = 0.0, tail_sum = 0.0, tail_sum2 = 0.0;
            uint32_t tail_cnt = 0u;
            bool contacted = false;
            for (uint32_t k = 1u; k <= total_ticks; ++k) {
                now += 1000000ULL;
                std::array<double, kMaxJ> cq{}, cqd{};
                for (int i = 0; i < 6; ++i) { cq[static_cast<std::size_t>(i)] = fb.q[i]; cqd[static_cast<std::size_t>(i)] = fb.qd[i]; }
                FkTransform wp_tcp{}; NdofJacobian6x11 j_rel{};
                ASSERT_EQ(ComputeNdofWorkcellRelativeFkAndJacobian(chain, cq, sc.tcp_xyz_mm, sc.tcp_rpy_rad, wp_tcp, j_rel), NdofStatus::OK);
                const double tcp_pos_m[3] = {wp_tcp[3] * 1e-3, wp_tcp[7] * 1e-3, wp_tcp[11] * 1e-3};
                double tcp_vel_mps[3]{}; ComputeTcpVelMps(j_rel, fb.qd, 6, tcp_vel_mps);
                const auto wr = bench.Step(tcp_pos_m, tcp_vel_mps, now);
                ASSERT_FALSE(bench.IsOverloadLatched()) << "K=" << wcfg.stiffness_n_per_m << " delay=" << d_ticks << " tick=" << k;
                if (wr.in_contact) contacted = true;
                max_f = std::max(max_f, wr.unclamped_normal_force_n);
                if (k > total_ticks - 200u) {
                    tail_sum += wr.unclamped_normal_force_n;
                    tail_sum2 += wr.unclamped_normal_force_n * wr.unclamped_normal_force_n;
                    ++tail_cnt;
                }

                FdccCartesianInputPod cin{};
                cin.xd_nom_mps_rads = {0.0, 0.0, (k <= approach_ticks) ? -v_app : 0.0, 0.0, 0.0, 0.0};
                cin.work_to_tcp = wp_tcp;
                FdccCartesianOutputPod cout{};
                ASSERT_EQ(fdcc.StepCartesian(cin, wr.feedback, now, cout), FdccStatus::OK);
                EXPECT_GE(cout.tank_energy_j, fcfg.tank_e_min_j - 1e-12);
                EXPECT_LE(cout.tank_energy_j, fcfg.tank_e_max_j + 1e-12);

                NdofQpSolutionPod qsol{};
                ASSERT_EQ(SolveNdofWorkcellQp11(chain, j_rel, wp_tcp, cout.xd_cmd_qp_mmps_rads, cq, cqd, qlim, qcfg, qsol), NdofStatus::OK);
                const auto cmd = MakeRtCmd(k, now, qsol.next_q, qsol.dq_dt, 6);
                const auto prep = cyc.Prepare(cmd, fb, now);
                ASSERT_TRUE(prep.publish);
                ASSERT_NE(prep.safety.verdict, RT_VERDICT_REJECT);
                fb = drive.Step(&prep.command, now);
                ASSERT_EQ(fb.safety.verdict, RT_VERDICT_ACCEPT);
            }
            const double mean_t = tail_sum / static_cast<double>(tail_cnt);
            const double var_t = std::max(0.0, tail_sum2 / static_cast<double>(tail_cnt) - mean_t * mean_t);
            EXPECT_TRUE(contacted) << "K=" << wcfg.stiffness_n_per_m << " delay=" << d_ticks;
            EXPECT_LT(max_f, wcfg.f_overload_n) << "K=" << wcfg.stiffness_n_per_m << " delay=" << d_ticks;
            EXPECT_LT(std::sqrt(var_t), 0.5) << "Chattering detected K=" << wcfg.stiffness_n_per_m << " delay=" << d_ticks;
        }
    }
}

TEST(FdccAdmittanceProperty, ContactWallBench1kHzMatrix3x6Branch5bPpprrAnd6rZeroOverloadAndForceTracking) {
    const std::array<simulator::ContactWallConfig, 3> presets{
        simulator::ContactWallConfig::CompliantPad(),
        simulator::ContactWallConfig::HardSteel(),
        simulator::ContactWallConfig::RigidFixture()};
    const std::array<uint32_t, 6> delays{0u, 1u, 3u, 4u, 8u, 16u};

    auto run_matrix = [&](const UrdfChain11Pod& chain, const std::array<double, kMaxJ>& q0, bool check_force_track) {
        const auto sc = MakeSafetyCfgFromChain(chain, Strictness::MIXED);
        const auto model = BuildSafetyKinematicsModel(chain);
        const int nj = sc.num_joints;
        FkTransform fk0{}; NdofJacobian6x11 j0{};
        ASSERT_EQ(ComputeNdofArmJacobian(chain, q0, sc.tcp_xyz_mm, sc.tcp_rpy_rad, j0, &fk0), NdofStatus::OK);
        double j_gain_sq = 1.0;
        ASSERT_TRUE(ComputeNormalJacobianGainSq(j0, nj, {0.0, 0.0, 1.0}, j_gain_sq));
        ASSERT_GT(j_gain_sq, 0.05);

        for (const auto& base_wcfg : presets) {
            for (uint32_t d_ticks : delays) {
                auto wcfg = base_wcfg;
                wcfg.delay_ticks = d_ticks;
                wcfg.wall_point_m = {fk0[3] * 1e-3, fk0[7] * 1e-3, fk0[11] * 1e-3 - 0.0003};
                wcfg.wall_normal = {0.0, 0.0, 1.0};
                simulator::ContactWallBench bench(wcfg);

                FdccStabilityQueryPod sq{};
                sq.k_env_n_per_m = wcfg.stiffness_n_per_m; sq.b_env_ns_per_m = wcfg.damping_ns_per_m;
                sq.dt_s = 0.001; sq.lpf_cutoff_hz = 30.0; sq.c_d_factor = 2.0; sq.min_damping_ratio = 1.2;
                sq.f_limit_n = 150.0; sq.impact_damping_scale = 1.5; sq.j_tn_norm_sq = j_gain_sq; sq.delay_ticks = d_ticks;
                FdccStableParamsPod sp{};
                ASSERT_TRUE(ComputeStableFdccParams(sq, sp));

                FdccConfigPod fcfg{};
                fcfg.lpf_cutoff_hz = 30.0; fcfg.deadband_n_nm = {0.5, 0.5, 0.5, 0.1, 0.1, 0.1};
                fcfg.task_mask = chain.task_mask;
                fcfg.rollback_resets_deviation = 0u;  // standalone mode (q_nom not resynced on CLAMP — D2)
                for (int i = 0; i < nj; ++i) {
                    const auto u = static_cast<std::size_t>(i);
                    fcfg.joint_kinds[u] = chain.joints[u].kind;
                    fcfg.d_joint_si[u] = std::max(50.0, sp.d_q_min_si);
                    fcfg.h_joint_si[u] = std::min(0.5, sp.h_q_max_si);
                    fcfg.k_joint_si[u] = 0.0;
                    fcfg.max_delta_q[u] = (chain.joints[u].kind == JointKind::PRISMATIC) ? 0.010 : 0.35;
                }
                FdccAdmittance fdcc;
                ASSERT_EQ(fdcc.Configure(sc, fcfg, q0), FdccStatus::OK);
                RtCycle cyc(sc, model);
                auto hook = [](void* ctx, const RtRollbackEventPod& ev) noexcept {
                    const auto& rq = (ev.publish != 0u && ev.hard_halt == 0u) ? ev.clamped_q : ev.ref_q;
                    const auto& rqd = (ev.publish != 0u && ev.hard_halt == 0u) ? ev.clamped_qd : ev.ref_qd;
                    static_cast<FdccAdmittance*>(ctx)->Rollback(rq, rqd, ev.fb_valid, ev.hard_halt);
                };
                ASSERT_TRUE(cyc.RegisterRollbackHook(hook, &fdcc));

                simulator::SimulatedDrive drive(MakeDriveLimits(sc, q0));
                uint64_t now = 1000000000ULL;
                auto fb = drive.Step(nullptr, now);
                ASSERT_EQ(fb.safety.verdict, RT_VERDICT_ACCEPT);
                std::array<double, kMaxJ> q_nom = q0;
                // Bounded nominal descent of 2.0 mm (0.3 mm air + 1.7 mm inside 10 mm prismatic cap), then hold & settle.
                const double v_app = std::min(0.7 * sp.max_safe_approach_vel_mps, 0.020);
                const uint32_t approach_ticks = static_cast<uint32_t>(std::ceil(0.0020 / (v_app * 0.001)));
                const uint32_t total_ticks = approach_ticks + 500u;
                std::array<double, kMaxJ> qd_app{}, qd_zero{};
                for (int i = 0; i < nj; ++i) {
                    const auto u = static_cast<std::size_t>(i);
                    const double gz = j0[22u + u] * 1.0e-3;
                    qd_app[u] = -(v_app / j_gain_sq) * gz;
                }

                double max_f = 0.0, tail_sum = 0.0, tail_sum2 = 0.0;
                uint32_t tail_cnt = 0u;
                bool contacted = false;
                for (uint32_t k = 1u; k <= total_ticks; ++k) {
                    now += 1000000ULL;
                    const bool moving = (k <= approach_ticks);
                    std::array<double, kMaxJ> cq{};
                    for (int i = 0; i < nj; ++i) {
                        const auto u = static_cast<std::size_t>(i);
                        cq[u] = fb.q[i];
                        if (moving) q_nom[u] = std::clamp(q_nom[u] + qd_app[u] * 0.001, sc.q_min[u], sc.q_max[u]);
                    }
                    FkTransform fk{}; NdofJacobian6x11 jraw{};
                    ASSERT_EQ(ComputeNdofArmJacobian(chain, cq, sc.tcp_xyz_mm, sc.tcp_rpy_rad, jraw, &fk), NdofStatus::OK);
                    const double tcp_pos_m[3] = {fk[3] * 1e-3, fk[7] * 1e-3, fk[11] * 1e-3};
                    double tcp_vel_mps[3]{}; ComputeTcpVelMps(jraw, fb.qd, nj, tcp_vel_mps);
                    const auto wr = bench.Step(tcp_pos_m, tcp_vel_mps, now);
                    ASSERT_FALSE(bench.IsOverloadLatched()) << "nj=" << nj << " K=" << wcfg.stiffness_n_per_m << " delay=" << d_ticks;
                    if (wr.in_contact) contacted = true;
                    max_f = std::max(max_f, wr.unclamped_normal_force_n);
                    if (k > total_ticks - 200u) {
                        tail_sum += wr.unclamped_normal_force_n;
                        tail_sum2 += wr.unclamped_normal_force_n * wr.unclamped_normal_force_n;
                        ++tail_cnt;
                    }

                    FdccJointInputPod jin{};
                    jin.q_nom = q_nom; jin.qd_nom = moving ? qd_app : qd_zero; jin.jac_raw_6x11 = jraw; jin.work_to_tcp = fk;
                    FdccJointOutputPod jout{};
                    ASSERT_EQ(fdcc.StepJoint(jin, wr.feedback, now, jout), FdccStatus::OK);
                    for (int t = nj; t < kMaxJ; ++t) {
                        EXPECT_DOUBLE_EQ(jout.q_virt[static_cast<std::size_t>(t)], 0.0);
                        EXPECT_DOUBLE_EQ(jout.qd_virt[static_cast<std::size_t>(t)], 0.0);
                    }
                    const auto cmd = MakeRtCmd(k, now, jout.q_virt, jout.qd_virt, nj);
                    const auto prep = cyc.Prepare(cmd, fb, now);
                    ASSERT_TRUE(prep.publish);
                    ASSERT_NE(prep.safety.verdict, RT_VERDICT_REJECT);
                    fb = drive.Step(&prep.command, now);
                    ASSERT_EQ(fb.safety.verdict, RT_VERDICT_ACCEPT);
                }
                const double mean_t = tail_sum / static_cast<double>(tail_cnt);
                const double var_t = std::max(0.0, tail_sum2 / static_cast<double>(tail_cnt) - mean_t * mean_t);
                EXPECT_TRUE(contacted) << "nj=" << nj << " K=" << wcfg.stiffness_n_per_m << " delay=" << d_ticks;
                EXPECT_LT(max_f, wcfg.f_overload_n) << "nj=" << nj << " K=" << wcfg.stiffness_n_per_m << " delay=" << d_ticks;
                EXPECT_LT(std::sqrt(var_t), 0.5) << "Chattering nj=" << nj << " K=" << wcfg.stiffness_n_per_m << " delay=" << d_ticks;
            }
        }

        // Force regulation accuracy test on PPPRR (no 28-33% static spring error!).
        if (check_force_track) {
            auto wcfg = simulator::ContactWallConfig::CompliantPad();
            wcfg.wall_point_m = {fk0[3] * 1e-3, fk0[7] * 1e-3, fk0[11] * 1e-3};  // start at wall surface
            wcfg.wall_normal = {0.0, 0.0, 1.0};
            simulator::ContactWallBench bench(wcfg);
            FdccConfigPod fcfg{};
            fcfg.lpf_cutoff_hz = 30.0; fcfg.deadband_n_nm.fill(0.0);
            fcfg.task_mask = chain.task_mask;
            fcfg.k_i_force_inv_s = {0, 0, 2.0, 0, 0, 0}; fcfg.i_max_n_nm = {0, 0, 30.0, 0, 0, 0};
            fcfg.tank_e_init_j = 5.0; fcfg.tank_e_max_j = 10.0;
            for (int i = 0; i < nj; ++i) {
                const auto u = static_cast<std::size_t>(i);
                fcfg.joint_kinds[u] = chain.joints[u].kind;
                fcfg.d_joint_si[u] = 400.0; fcfg.h_joint_si[u] = 0.5; fcfg.k_joint_si[u] = 1500.0;
                fcfg.max_delta_q[u] = (chain.joints[u].kind == JointKind::PRISMATIC) ? 0.010 : 0.35;
            }
            FdccAdmittance fdcc;
            ASSERT_EQ(fdcc.Configure(sc, fcfg, q0), FdccStatus::OK);
            std::array<double, kMaxJ> cq = q0, cqd{};
            uint64_t now = 2000000000ULL;
            double last_f = 0.0;
            for (uint32_t k = 1u; k <= 1200u; ++k) {
                now += 1000000ULL;
                FkTransform fk{}; NdofJacobian6x11 jraw{};
                ASSERT_EQ(ComputeNdofArmJacobian(chain, cq, sc.tcp_xyz_mm, sc.tcp_rpy_rad, jraw, &fk), NdofStatus::OK);
                const double tcp_pos_m[3] = {fk[3] * 1e-3, fk[7] * 1e-3, fk[11] * 1e-3};
                double tcp_vel_mps[3]{}; ComputeTcpVelMps(jraw, cqd.data(), nj, tcp_vel_mps);
                const auto wr = bench.Step(tcp_pos_m, tcp_vel_mps, now);
                last_f = wr.unclamped_normal_force_n;
                FdccJointInputPod jin{};
                jin.q_nom = q0; jin.jac_raw_6x11 = jraw; jin.work_to_tcp = fk;
                jin.force_axis_mask = 0x04u; jin.f_desired_n_nm[2] = 20.0;
                FdccJointOutputPod jout{};
                ASSERT_EQ(fdcc.StepJoint(jin, wr.feedback, now, jout), FdccStatus::OK);
                cq = jout.q_virt; cqd = jout.qd_virt;
            }
            EXPECT_NEAR(last_f, 20.0, 0.5);  // < 2.5% steady-state error (vs 28-33% original FDCC!)
        }
    };

    run_matrix(MakePpprr5Chain(), {0.8, 0.4, -0.2, 0.0, 0.0}, true);
    run_matrix(MakeSerial6rChain(), {0.0, 0.35, -0.25, 0.0, 0.60, 0.0}, false);
}

TEST(FdccAdmittanceProperty, DiscretePassivityStorageBalance5aAnd5bUnderModeSwitches) {
    const auto sc = MakeSafetyCfgFromChain(MakeSerial6rChain());
    FdccConfigPod cfg{};
    cfg.lpf_cutoff_hz = 0.0; cfg.deadband_n_nm.fill(0.0);
    cfg.m_virt_kg_kgm2 = {1.0, 1.0, 1.0, 0.1, 0.1, 0.1};
    cfg.d_virt_nsm_nmsrad = {600.0, 600.0, 600.0, 30.0, 30.0, 30.0};
    cfg.k_virt_nm_nmrad = {800.0, 800.0, 800.0, 20.0, 20.0, 20.0};
    cfg.max_delta_x_m_rad.fill(10.0); cfg.max_delta_xd_mps_rads.fill(10.0);  // unclamped interior for exact energy check
    cfg.impact_damping_scale = 1.0;
    cfg.tank_e_init_j = 0.25; cfg.tank_e_min_j = 0.05; cfg.tank_e_max_j = 50.0;
    cfg.tank_damping_harvest_ratio = 0.8;

    FdccAdmittance fa;
    ASSERT_EQ(fa.Configure(sc, cfg), FdccStatus::OK);
    XorShift64 rng{};
    double v_prev = 0.0, t_prev = cfg.tank_e_init_j;
    std::array<double, 6> k_prev = cfg.k_virt_nm_nmrad;
    for (uint32_t k = 1u; k <= 1500u; ++k) {
        const std::array<double, 6> w{rng.Uniform(-50, 50), rng.Uniform(-50, 50), rng.Uniform(-80, 80),
                                      rng.Uniform(-5, 5), rng.Uniform(-5, 5), rng.Uniform(-5, 5)};
        FdccCartesianInputPod cin{};
        cin.force_axis_mask = ((k / 40u) % 2u == 0u) ? 0x04u : 0x00u;
        cin.f_desired_n_nm[2] = (cin.force_axis_mask != 0u) ? rng.Uniform(-60.0, 60.0) : 0.0;
        FdccCartesianOutputPod cout{};
        ASSERT_EQ(fa.StepCartesian(cin, MakeFt(k, k * 1000000ULL, w), k * 1000000ULL, cout), FdccStatus::OK);
        std::array<double, 6> k_eff = cfg.k_virt_nm_nmrad;
        if (cin.force_axis_mask != 0u) k_eff[2] = 0.0;
        if (cout.tank_pass2_active != 0u) for (std::size_t i = 0; i < 6u; ++i) k_eff[i] = std::min(k_eff[i], k_prev[i]);
        double v_cur = 0.0, p_ext = 0.0;
        for (std::size_t i = 0; i < 6u; ++i) {
            v_cur += 0.5 * cfg.m_virt_kg_kgm2[i] * cout.delta_xd_mps_rads[i] * cout.delta_xd_mps_rads[i] +
                     0.5 * k_eff[i] * cout.delta_x_m_rad[i] * cout.delta_x_m_rad[i];
            p_ext += cout.delta_xd_mps_rads[i] * cout.f_ext_filtered_n_nm[i];
        }
        const double d_storage = (v_cur + cout.tank_energy_j) - (v_prev + t_prev);
        EXPECT_LE(d_storage, 0.001 * p_ext + 1.0e-11) << "Passivity violated (5A) at tick=" << k;
        v_prev = v_cur; t_prev = cout.tank_energy_j; k_prev = k_eff;
    }

    // 5A with tight position boundary clamping active (proves clamping stop force is purely dissipative!).
    {
        auto c_cl = cfg; c_cl.max_delta_x_m_rad.fill(0.002); c_cl.max_delta_xd_mps_rads.fill(0.1);
        FdccAdmittance fc; ASSERT_EQ(fc.Configure(sc, c_cl), FdccStatus::OK);
        double vp = 0.0, tp = c_cl.tank_e_init_j; std::array<double, 6> kp = c_cl.k_virt_nm_nmrad;
        bool hit_cap = false;
        for (uint32_t k = 1u; k <= 600u; ++k) {
            const std::array<double, 6> w{0, 0, (k % 120u < 60u) ? 200.0 : -200.0, 0, 0, 0};
            FdccCartesianInputPod cin{}; cin.force_axis_mask = ((k / 30u) % 2u == 0u) ? 0x04u : 0x00u;
            cin.f_desired_n_nm[2] = (cin.force_axis_mask != 0u) ? 40.0 : 0.0;
            FdccCartesianOutputPod cout{};
            ASSERT_EQ(fc.StepCartesian(cin, MakeFt(k, k * 1000000ULL, w), k * 1000000ULL, cout), FdccStatus::OK);
            if (std::abs(cout.delta_x_m_rad[2]) >= 0.002 - 1e-12) hit_cap = true;
            std::array<double, 6> ke = c_cl.k_virt_nm_nmrad;
            if (cin.force_axis_mask != 0u) ke[2] = 0.0;
            if (cout.tank_pass2_active != 0u) for (std::size_t i = 0; i < 6u; ++i) ke[i] = std::min(ke[i], kp[i]);
            double vc = 0.0, pe = 0.0;
            for (std::size_t i = 0; i < 6u; ++i) {
                vc += 0.5 * c_cl.m_virt_kg_kgm2[i] * cout.delta_xd_mps_rads[i] * cout.delta_xd_mps_rads[i] +
                      0.5 * ke[i] * cout.delta_x_m_rad[i] * cout.delta_x_m_rad[i];
                pe += cout.delta_xd_mps_rads[i] * cout.f_ext_filtered_n_nm[i];
            }
            EXPECT_LE((vc + cout.tank_energy_j) - (vp + tp), 0.001 * pe + 1.0e-11) << "Clamped 5A passivity tick=" << k;
            vp = vc; tp = cout.tank_energy_j; kp = ke;
        }
        EXPECT_TRUE(hit_cap);
    }

    // Branch 5B exact discrete passivity storage balance under force/position switches!
    {
        auto cb = cfg;
        cb.h_joint_si.fill(1.0); cb.d_joint_si.fill(400.0); cb.k_joint_si.fill(300.0);
        cb.max_delta_q.fill(0.35); cb.max_delta_qd.fill(2.0);
        FdccAdmittance fb; ASSERT_EQ(fb.Configure(sc, cb), FdccStatus::OK);
        NdofJacobian6x11 jraw{};
        for (int j = 0; j < 6; ++j) jraw[static_cast<std::size_t>(22 + j)] = 500.0 + 100.0 * j;
        double vp = 0.0, tp = cb.tank_e_init_j; std::array<double, kMaxJ> kp = cb.k_joint_si;
        for (uint32_t k = 1u; k <= 1200u; ++k) {
            const std::array<double, 6> w{0, 0, rng.Uniform(-80.0, 80.0), 0, 0, 0};
            FdccJointInputPod jin{}; jin.jac_raw_6x11 = jraw;
            jin.force_axis_mask = ((k / 35u) % 2u == 0u) ? 0x04u : 0x00u;
            jin.f_desired_n_nm[2] = (jin.force_axis_mask != 0u) ? rng.Uniform(-50.0, 50.0) : 0.0;
            FdccJointOutputPod jout{};
            ASSERT_EQ(fb.StepJoint(jin, MakeFt(k, k * 1000000ULL, w), k * 1000000ULL, jout), FdccStatus::OK);
            std::array<double, kMaxJ> ke = cb.k_joint_si;
            if (jin.force_axis_mask != 0u) for (int j = 0; j < 6; ++j) ke[static_cast<std::size_t>(j)] = 0.0;
            if (jout.tank_pass2_active != 0u) for (int j = 0; j < 6; ++j) ke[static_cast<std::size_t>(j)] = std::min(ke[static_cast<std::size_t>(j)], kp[static_cast<std::size_t>(j)]);
            double vc = 0.0, pe = 0.0;
            for (int j = 0; j < 6; ++j) {
                const auto u = static_cast<std::size_t>(j);
                const double tau_e = (jraw[22u + u] * 1.0e-3) * jout.f_ext_filtered_n_nm[2];
                vc += 0.5 * cb.h_joint_si[u] * jout.delta_qd[u] * jout.delta_qd[u] + 0.5 * ke[u] * jout.delta_q[u] * jout.delta_q[u];
                pe += jout.delta_qd[u] * tau_e;
            }
            EXPECT_LE((vc + jout.tank_energy_j) - (vp + tp), 0.001 * pe + 1.0e-11) << "Passivity violated (5B) at tick=" << k;
            vp = vc; tp = jout.tank_energy_j; kp = ke;
        }
    }
}

TEST(FdccAdmittanceProperty, VlaRuckigAdapterFdccAndRtCycleClampRejectRollbackIntegration) {
    const auto chain = MakeSerial6rChain();
    const auto sc = MakeSafetyCfgFromChain(chain, Strictness::MIXED);
    const auto m6 = BuildSafetyKinematicsModel(chain);
    std::array<double, kMaxJ> jmax{}; for (int i = 0; i < 6; ++i) jmax[static_cast<std::size_t>(i)] = 40.0;
    SafetyDynamicLimitsPod dyn{};
    ASSERT_EQ(BuildSafetyDynamicLimits(sc, jmax, dyn, 1.1), DynamicLimitsStatus::OK);

    const std::array<double, kMaxJ> q0{0.0, 0.35, -0.2, 0.0, 0.55, 0.0};
    VlaRuckigAdapter ruckig;
    ASSERT_EQ(ruckig.Configure(sc, dyn, q0), VlaRuckigStatus::OK);
    FdccConfigPod fcfg{}; fcfg.rollback_resets_deviation = 1u; fcfg.lpf_cutoff_hz = 25.0;
    fcfg.d_joint_si.fill(500.0); fcfg.h_joint_si.fill(0.5);
    FdccAdmittance fdcc;
    ASSERT_EQ(fdcc.Configure(sc, fcfg, q0), FdccStatus::OK);

    struct Bridge { VlaRuckigAdapter* r; FdccAdmittance* f; int clamp_cnt = 0; int reject_cnt = 0; int fb_invalid_cnt = 0; } br{&ruckig, &fdcc};
    auto hook = [](void* ctx, const RtRollbackEventPod& ev) noexcept {
        auto* b = static_cast<Bridge*>(ctx);
        const auto& rq = (ev.publish != 0u && ev.hard_halt == 0u) ? ev.clamped_q : ev.ref_q;
        const auto& rqd = (ev.publish != 0u && ev.hard_halt == 0u) ? ev.clamped_qd : ev.ref_qd;
        if (ev.fb_valid == 0u) ++b->fb_invalid_cnt;
        else (void)b->r->SyncFromFeedback(rq, rqd);
        if (ev.verdict == RT_VERDICT_CLAMP) ++b->clamp_cnt;
        if (ev.verdict == RT_VERDICT_REJECT) ++b->reject_cnt;
        b->f->Rollback(rq, rqd, ev.fb_valid, ev.hard_halt);
    };
    RtCycle cyc(sc, m6);
    ASSERT_TRUE(cyc.RegisterRollbackHook(hook, &br));

    uint64_t now = 1000000000ULL;
    VlaChunkPacketV1 pkt{};
    pkt.meta.header = {VLA_MAGIC_V1, VLA_ABI_VERSION_V1, sizeof(pkt), 0u};
    pkt.meta.session_epoch = 1ULL; pkt.meta.chunk_id = 1ULL;
    pkt.meta.t_obs_ns = now; pkt.meta.t_publish_ns = now; pkt.meta.lease_expiry_ns = now + 500000000ULL;
    pkt.meta.action_dt_ns = 20000000u; pkt.meta.horizon = 10u; pkt.meta.execute_horizon_s = 6u;
    pkt.meta.est_delay_d = 1u; pkt.meta.active_joints = 6u; pkt.meta.coord_mode = VLA_COORD_HYBRID_COMPLIANCE; pkt.meta.authority_pct = 20u;
    for (uint16_t k = 0; k < 10u; ++k) for (int j = 0; j < 6; ++j) pkt.wp[k].q[j] = q0[static_cast<std::size_t>(j)] + 0.004 * k;

    RtFeedbackV1 fb{}; fb.header = {RT_MAGIC_V1, RT_ABI_VERSION_V1, sizeof(fb), 0u};
    fb.status_flags = RT_STATUS_RUNNING; fb.safety.verdict = RT_VERDICT_ACCEPT;
    for (int i = 0; i < 6; ++i) fb.q[i] = q0[static_cast<std::size_t>(i)];

    uint32_t seq = 0u;
    for (int k = 0; k < 25; ++k) {
        now += 1000000ULL; ++seq; fb.seq = seq; fb.ts_ns = now;
        VlaRuckigStepOutputPod rout{};
        ASSERT_EQ(ruckig.StepFromChunk(pkt, now, rout), VlaRuckigStatus::OK);
        FkTransform fk{}; NdofJacobian6x11 jraw{};
        ASSERT_EQ(ComputeNdofArmJacobian(chain, rout.q, sc.tcp_xyz_mm, sc.tcp_rpy_rad, jraw, &fk), NdofStatus::OK);
        FdccJointInputPod jin{}; jin.q_nom = rout.q; jin.qd_nom = rout.qd; jin.jac_raw_6x11 = jraw; jin.work_to_tcp = fk;
        FdccJointOutputPod jout{};
        ASSERT_EQ(fdcc.StepJoint(jin, MakeFt(seq, now, {0, 0, 20.0, 0, 0, 0}), now, jout), FdccStatus::OK);
        auto cmd = MakeRtCmd(seq, now, jout.q_virt, jout.qd_virt, 6);
        // Enable seam offset on tick 10..14 then force CLAMP on tick 15 to verify seam_ rollback on CLAMP!
        if (k >= 10 && k <= 15) { cmd.seam_offset_enabled = 1u; cmd.seam_offset[1] = 2.0f; }
        if (k == 15) cmd.q[0] += 0.6;
        const auto prep = cyc.Prepare(cmd, fb, now);
        ASSERT_TRUE(prep.publish);
        if (k == 15) {
            EXPECT_EQ(prep.safety.verdict, RT_VERDICT_CLAMP);
            EXPECT_EQ(br.clamp_cnt, 1);
            // Seam velocity halted on CLAMP, FDCC synced to clamped setpoint (0 jump), deviation reset to 0!
            for (double v : cyc.GetSeamState().active_dqd_rad_s) EXPECT_DOUBLE_EQ(v, 0.0);
            const auto snap_cl = fdcc.StateSnapshot();
            for (int i = 0; i < 6; ++i) EXPECT_NEAR(snap_cl.q_virt[static_cast<std::size_t>(i)], prep.command.q[i], 1e-12);
            for (double d : snap_cl.delta_q) EXPECT_DOUBLE_EQ(d, 0.0);
        }
        for (int i = 0; i < 6; ++i) { fb.q[i] = prep.command.q[i]; fb.qd[i] = prep.command.qd[i]; }
    }

    // Trigger STALE_FEEDBACK (fb_valid == 0) -> q_virt must NOT be corrupted!
    const auto qv_before = fdcc.StateSnapshot().q_virt;
    now += 1000000ULL; ++seq;
    auto stale_fb = fb; stale_fb.ts_ns = now - sc.stale_feedback_ns - 10ULL; stale_fb.q[0] = 2.9;
    const auto prep_stale = cyc.Prepare(MakeRtCmd(seq, now, q0, {}, 6), stale_fb, now);
    EXPECT_FALSE(prep_stale.publish);
    EXPECT_EQ(br.fb_invalid_cnt, 1);
    EXPECT_EQ(fdcc.StateSnapshot().q_virt, qv_before);

    // Trigger STALE_COMMAND -> seam_ backup untouched (lines 74-79), publish == false, hook fires with fb_valid == 1.
    const auto seam_saved = cyc.GetSeamState();
    now += 1000000ULL; ++seq; fb.seq = seq; fb.ts_ns = now;
    auto stale_cmd = MakeRtCmd(seq - 1u, now - sc.stale_command_ns - 10ULL, q0, {}, 6);
    const auto prep_sc = cyc.Prepare(stale_cmd, fb, now);
    EXPECT_FALSE(prep_sc.publish);
    EXPECT_EQ(prep_sc.safety.violation_code, RT_V_STALE_COMMAND);
    EXPECT_EQ(cyc.GetSeamState().active_dq_rad, seam_saved.active_dq_rad);
    EXPECT_GE(br.reject_cnt, 2);
}

// ============================================================================
// GROUP 3: FUZZ >= 10,000 CASES EACH (BRANCH 5A & BRANCH 5B)
// ============================================================================

TEST(FdccAdmittanceFuzz, TenThousandAdversarialBranch5aAndBranch5bNeverCrashOrViolateInvariants) {
    const auto sc = MakeSafetyCfgFromChain(MakeSerial6rChain());
    FdccConfigPod cfg{};
    cfg.lpf_cutoff_hz = 30.0; cfg.enable_series_pc = 1u;
    cfg.d_virt_nsm_nmsrad.fill(1500.0); cfg.m_virt_kg_kgm2.fill(0.5); cfg.k_virt_nm_nmrad.fill(500.0);
    cfg.d_joint_si.fill(1500.0); cfg.h_joint_si.fill(0.5); cfg.k_joint_si.fill(100.0);
    FdccAdmittance fa, fb;
    ASSERT_EQ(fa.Configure(sc, cfg), FdccStatus::OK);
    ASSERT_EQ(fb.Configure(sc, cfg), FdccStatus::OK);

    XorShift64 rng{};
    uint64_t now_a = 10000000ULL, now_b = 10000000ULL;
    uint32_t seq_a = 0u, seq_b = 0u;
    int ok_a = 0, ok_b = 0;

    for (int it = 0; it < 10500; ++it) {
        // Branch 5A fuzz
        now_a += 1000000ULL;
        const bool adv = (it % 11 == 0);
        auto ft = MakeFt(adv ? seq_a : ++seq_a, now_a,
                         {rng.Uniform(-1e4, 1e4), rng.Uniform(-1e4, 1e4), rng.Uniform(-1e4, 1e4),
                          rng.Uniform(-500, 500), rng.Uniform(-500, 500), rng.Uniform(-500, 500)});
        if (it % 19 == 0) ft.wrench_tcp_comp_n_nm[it % 6] = std::numeric_limits<double>::quiet_NaN();
        if (it % 23 == 0) ft.status_flags |= FT_STATUS_SATURATED;
        if (it % 29 == 0) ft.status_flags |= FT_STATUS_OVERLOAD;
        FdccCartesianInputPod cin{};
        cin.force_axis_mask = static_cast<uint8_t>(it % 64);
        if (it % 37 == 0) cin.work_to_tcp[10] = -1.0;  // reflection det=-1
        for (std::size_t i = 0; i < 6u; ++i) {
            cin.xd_nom_mps_rads[i] = (it % 5 == 0) ? 0.0 : rng.Uniform(-0.5, 0.5);
            cin.f_desired_n_nm[i] = (it % 5 == 0) ? 0.0 : rng.Uniform(-100.0, 100.0);
        }
        FdccCartesianOutputPod cout{};
        const auto sta = fa.StepCartesian(cin, ft, now_a, cout);
        if (sta == FdccStatus::OK) {
            ++ok_a;
            for (std::size_t i = 0; i < 6u; ++i) {
                ASSERT_TRUE(std::isfinite(cout.delta_x_m_rad[i]) && std::isfinite(cout.delta_xd_mps_rads[i]));
                EXPECT_LE(std::abs(cout.delta_x_m_rad[i]), cfg.max_delta_x_m_rad[i] + 1e-12);
                EXPECT_LE(std::abs(cout.delta_xd_mps_rads[i]), cfg.max_delta_xd_mps_rads[i] + 1e-12);
            }
            EXPECT_GE(cout.tank_energy_j, cfg.tank_e_min_j - 1e-12);
            EXPECT_LE(cout.tank_energy_j, cfg.tank_e_max_j + 1e-12);
        }
        if (it % 97 == 0) {
            const double t0 = fa.TankEnergyJ();
            fa.Rollback({}, {}, static_cast<uint8_t>(it & 1), 1u);
            EXPECT_LE(fa.TankEnergyJ(), t0 + 1e-15);
        }

        // Branch 5B fuzz
        now_b += 1000000ULL;
        auto ftb = MakeFt(++seq_b, now_b,
                          {rng.Uniform(-5e3, 5e3), rng.Uniform(-5e3, 5e3), rng.Uniform(-5e3, 5e3),
                           rng.Uniform(-200, 200), rng.Uniform(-200, 200), rng.Uniform(-200, 200)});
        if (it % 31 == 0) ftb.wrench_sensor_n_nm[it % 6] = std::numeric_limits<double>::infinity();
        FdccJointInputPod jin{};
        jin.force_axis_mask = static_cast<uint8_t>(it % 64);
        for (int j = 0; j < 6; ++j) {
            const auto u = static_cast<std::size_t>(j);
            jin.q_nom[u] = rng.Uniform(sc.q_min[u], sc.q_max[u]);
            jin.qd_nom[u] = rng.Uniform(-1.0, 1.0);
        }
        if (it % 41 == 0) jin.q_nom[8] = 0.05;  // tail violation -> must reject
        if (it % 43 != 0) {  // keep some singular J==0 cases too!
            for (std::size_t k = 0; k < 66u; ++k) jin.jac_raw_6x11[k] = rng.Uniform(-1500.0, 1500.0);
        }
        FdccJointOutputPod jout{};
        const auto stb = fb.StepJoint(jin, ftb, now_b, jout);
        if (stb == FdccStatus::OK) {
            ++ok_b;
            for (int j = 0; j < 6; ++j) {
                const auto u = static_cast<std::size_t>(j);
                ASSERT_TRUE(std::isfinite(jout.q_virt[u]) && std::isfinite(jout.qd_virt[u]));
                EXPECT_GE(jout.q_virt[u], sc.q_min[u] - 1e-12);
                EXPECT_LE(jout.q_virt[u], sc.q_max[u] + 1e-12);
                EXPECT_LE(std::abs(jout.qd_virt[u]), sc.qd_max[u] + 1e-12);
            }
            for (int j = 6; j < kMaxJ; ++j) {
                EXPECT_DOUBLE_EQ(jout.q_virt[static_cast<std::size_t>(j)], 0.0);
                EXPECT_DOUBLE_EQ(jout.qd_virt[static_cast<std::size_t>(j)], 0.0);
            }
            EXPECT_GE(jout.tank_energy_j, cfg.tank_e_min_j - 1e-12);
            EXPECT_LE(jout.tank_energy_j, cfg.tank_e_max_j + 1e-12);
        }
        if (it % 101 == 0) {
            const double t0 = fb.TankEnergyJ();
            fb.Rollback(jin.q_nom, {}, static_cast<uint8_t>(it & 1), 1u);
            EXPECT_LE(fb.TankEnergyJ(), t0 + 1e-15);
        }
    }
    EXPECT_GT(ok_a, 5000);
    EXPECT_GT(ok_b, 5000);
}

// ============================================================================
// GROUP 4: TIMING BENCHMARKS (1 kHz HARD-RT BUDGET)
// ============================================================================

TEST(FdccAdmittanceTiming, StepCartesianStepJointAndRtCycleHookUnderBudget) {
    SafetyConfig sc{};
    sc.num_joints = 11; sc.num_external_axes = 5; sc.cycle_ns = 1000000ULL;
    sc.stale_feedback_ns = 5000000ULL; sc.stale_command_ns = 2000000ULL;
    sc.strictness = Strictness::MIXED;
    sc.q_min.fill(-3.0); sc.q_max.fill(3.0); sc.qd_max.fill(2.0); sc.qdd_max.fill(10.0);

    FdccConfigPod cfg{}; cfg.lpf_cutoff_hz = 30.0; cfg.enable_series_pc = 1u;
    FdccAdmittance fa, fb;
    ASSERT_EQ(fa.Configure(sc, cfg), FdccStatus::OK);
    ASSERT_EQ(fb.Configure(sc, cfg), FdccStatus::OK);

    constexpr std::size_t kWarmup = 500, kN = 10000;
    std::vector<double> us_5a(kN), us_5b(kN), us_rt0(kN), us_rt1(kN);

    FdccCartesianInputPod cin{}; FdccCartesianOutputPod cout{};
    FdccJointInputPod jin{}; FdccJointOutputPod jout{};
    for (std::size_t k = 0; k < 66u; ++k) jin.jac_raw_6x11[k] = 500.0 * std::sin(0.1 * static_cast<double>(k));

    uint64_t now = 1000000000ULL;
    for (std::size_t k = 0; k < kWarmup + kN; ++k) {
        now += 1000000ULL;
        const auto ft = MakeFt(static_cast<uint32_t>(k + 1u), now, {10.0, -5.0, 25.0, 1.0, -1.0, 0.5});
        const auto t0 = std::chrono::steady_clock::now();
        ASSERT_EQ(fa.StepCartesian(cin, ft, now, cout), FdccStatus::OK);
        const auto t1 = std::chrono::steady_clock::now();
        ASSERT_EQ(fb.StepJoint(jin, ft, now, jout), FdccStatus::OK);
        const auto t2 = std::chrono::steady_clock::now();
        if (k >= kWarmup) {
            us_5a[k - kWarmup] = std::chrono::duration<double, std::micro>(t1 - t0).count();
            us_5b[k - kWarmup] = std::chrono::duration<double, std::micro>(t2 - t1).count();
        }
    }

    RtCycle cyc0(sc), cyc1(sc);
    auto noop = [](void* ctx, const RtRollbackEventPod& ev) noexcept {
        const auto& rq = (ev.publish != 0u && ev.hard_halt == 0u) ? ev.clamped_q : ev.ref_q;
        const auto& rqd = (ev.publish != 0u && ev.hard_halt == 0u) ? ev.clamped_qd : ev.ref_qd;
        static_cast<FdccAdmittance*>(ctx)->Rollback(rq, rqd, ev.fb_valid, ev.hard_halt);
    };
    ASSERT_TRUE(cyc1.RegisterRollbackHook(noop, &fb));
    RtFeedbackV1 rfb{}; rfb.header = {RT_MAGIC_V1, RT_ABI_VERSION_V1, sizeof(rfb), 0u};
    rfb.status_flags = RT_STATUS_RUNNING; rfb.safety.verdict = RT_VERDICT_ACCEPT;
    now = 2000000000ULL;
    for (std::size_t k = 0; k < kWarmup + kN; ++k) {
        now += 1000000ULL;
        rfb.seq = static_cast<uint32_t>(k + 1u); rfb.ts_ns = now;
        const auto cmd_ok = MakeRtCmd(static_cast<uint32_t>(k + 1u), now, {}, {}, 11);
        auto cmd_cl = cmd_ok; cmd_cl.q[0] = 0.5;
        const auto t0 = std::chrono::steady_clock::now();
        (void)cyc0.Prepare(cmd_ok, rfb, now);
        const auto t1 = std::chrono::steady_clock::now();
        (void)cyc1.Prepare(cmd_cl, rfb, now);
        const auto t2 = std::chrono::steady_clock::now();
        if (k >= kWarmup) {
            us_rt0[k - kWarmup] = std::chrono::duration<double, std::micro>(t1 - t0).count();
            us_rt1[k - kWarmup] = std::chrono::duration<double, std::micro>(t2 - t1).count();
        }
    }

    auto report = [&](const char* name, std::vector<double>& v) {
        std::sort(v.begin(), v.end());
        const double p50 = v[kN / 2], p99 = v[(kN * 99) / 100], p999 = v[(kN * 999) / 1000], mx = v.back();
        std::cout << "[V6-U4B TIMING] " << name << " p50_us=" << p50 << " p99_us=" << p99
                  << " p999_us=" << p999 << " max_us=" << mx << "\n";
        EXPECT_LT(p50, 10.0) << name;
        EXPECT_LT(p99, 50.0) << name;
    };
    report("Fdcc_5A_6D", us_5a);
    report("Fdcc_5B_11DOF", us_5b);
    report("RtCycle_0hook_ACCEPT", us_rt0);
    report("RtCycle_1hook_CLAMP", us_rt1);
}

// ============================================================================
// ROUND-2 REGRESSION TESTS CLOSING CODE REVIEW MAJOR-1..3 & MINOR-1..5
// ============================================================================

TEST(FdccAdmittanceUnit, Round2RegressionsMajor1To3AndMinor1To5) {
    const auto sc = MakeSafetyCfgFromChain(MakeSerial6rChain());

    // (1) MAJOR-1: Tilted 3D XYZ_TOOL_AXIS_5DOF (z_tcp = (1,1,1)/sqrt(3)) — isotropy & force_mask enforced,
    //     saturated max_delta_xd / max_delta_x / i_max NEVER overshoot, dx == prev_dx + dt*dxd, z_tcp . dxd == 0,
    //     and exact discrete passivity holds even under 3D saturation!
    {
        FdccConfigPod cfg{};
        cfg.task_mask = TaskSpaceMask::XYZ_TOOL_AXIS_5DOF;
        cfg.lpf_cutoff_hz = 0.0; cfg.deadband_n_nm.fill(0.0);
        cfg.m_virt_kg_kgm2 = {0.5, 0.5, 0.5, 0.1, 0.2, 0.1};  // anisotropic angular -> must reject!
        FdccAdmittance bad_f;
        EXPECT_EQ(bad_f.Configure(sc, cfg), FdccStatus::INVALID_CONFIG);

        // Isotropic angular params + huge m_virt/dt overflow rejected (MINOR-2).
        cfg.m_virt_kg_kgm2 = {0.5, 0.5, 0.5, 0.1, 0.1, 0.1};
        cfg.d_virt_nsm_nmsrad = {500, 500, 500, 20.0, 20.0, 20.0};
        cfg.k_virt_nm_nmrad = {0, 0, 0, 10.0, 10.0, 10.0};
        cfg.max_delta_xd_mps_rads = {0.5, 0.5, 0.5, 0.5, 0.5, 0.5};
        cfg.max_delta_x_m_rad = {0.05, 0.05, 0.05, 0.002, 0.002, 0.002};
        cfg.i_max_n_nm = {20, 20, 20, 5.0, 5.0, 5.0};
        cfg.k_i_force_inv_s.fill(200.0);
        auto ovf_cfg = cfg; ovf_cfg.m_virt_kg_kgm2[0] = 1.0e308;
        EXPECT_EQ(bad_f.Configure(sc, ovf_cfg), FdccStatus::INVALID_CONFIG);

        FdccAdmittance f;
        ASSERT_EQ(f.Configure(sc, cfg), FdccStatus::OK);
        // Orthonormal SO(3) with col2 = z_tcp = (1, 1, 1)/sqrt(3).
        const double inv_s2 = 1.0 / std::sqrt(2.0), inv_s3 = 1.0 / std::sqrt(3.0), inv_s6 = 1.0 / std::sqrt(6.0);
        const std::array<double, 16> t_111{
            inv_s2,  inv_s6,  inv_s3, 0.0,
           -inv_s2,  inv_s6,  inv_s3, 0.0,
            0.0,    -2.0 * inv_s6, inv_s3, 0.0,
            0.0,     0.0,     0.0,    1.0};
        FdccCartesianInputPod cin{}; cin.work_to_tcp = t_111;
        FdccCartesianOutputPod cout{};
        // Mixed rotational force_axis_mask (0x08 only) rejected fail-closed!
        cin.force_axis_mask = 0x08u;
        EXPECT_EQ(f.StepCartesian(cin, MakeFt(1u, 1000000ULL, {0, 0, 0, 10, 0, 0}), 1000000ULL, cout), FdccStatus::INVALID_INPUT);

        // Full rotational force mask 0x38 with huge torques saturating i_max, max_delta_xd, and max_delta_x:
        cin.force_axis_mask = 0x38u; cin.f_desired_n_nm = {0, 0, 0, -50.0, 50.0, 50.0};
        double v_prev = 0.0, t_prev = cfg.tank_e_init_j;
        std::array<double, 6> dx_prev{}, k_prev = cfg.k_virt_nm_nmrad;
        for (uint32_t k = 1u; k <= 60u; ++k) {
            const std::array<double, 6> w{0, 0, 0, 200.0, -200.0, -200.0};
            ASSERT_EQ(f.StepCartesian(cin, MakeFt(k, k * 1000000ULL, w), k * 1000000ULL, cout), FdccStatus::OK);
            for (std::size_t i = 3u; i < 6u; ++i) {
                EXPECT_LE(std::abs(cout.force_integral_n_nm[i]), cfg.i_max_n_nm[i] + 1e-12);
                EXPECT_LE(std::abs(cout.delta_xd_mps_rads[i]), cfg.max_delta_xd_mps_rads[i] + 1e-12);
                EXPECT_LE(std::abs(cout.delta_x_m_rad[i]), cfg.max_delta_x_m_rad[i] + 1e-12);
                EXPECT_NEAR(cout.delta_x_m_rad[i], dx_prev[i] + 0.001 * cout.delta_xd_mps_rads[i], 1e-12);
            }
            const double z_dot_w = inv_s3 * (cout.delta_xd_mps_rads[3] + cout.delta_xd_mps_rads[4] + cout.delta_xd_mps_rads[5]);
            EXPECT_NEAR(z_dot_w, 0.0, 1e-12);
            std::array<double, 6> ke = cfg.k_virt_nm_nmrad;
            for (std::size_t i = 3u; i < 6u; ++i) ke[i] = 0.0;
            if (cout.tank_pass2_active != 0u) for (std::size_t i = 0; i < 6u; ++i) ke[i] = std::min(ke[i], k_prev[i]);
            double vc = 0.0, pe = 0.0;
            for (std::size_t i = 0; i < 6u; ++i) {
                vc += 0.5 * cfg.m_virt_kg_kgm2[i] * cout.delta_xd_mps_rads[i] * cout.delta_xd_mps_rads[i] +
                      0.5 * ke[i] * cout.delta_x_m_rad[i] * cout.delta_x_m_rad[i];
                pe += cout.delta_xd_mps_rads[i] * cout.f_ext_filtered_n_nm[i];
            }
            EXPECT_LE((vc + cout.tank_energy_j) - (v_prev + t_prev), 0.001 * pe + 1e-11);
            dx_prev = cout.delta_x_m_rad; v_prev = vc; t_prev = cout.tank_energy_j; k_prev = ke;
        }
    }

    // (2) MAJOR-2: Extreme finite inputs causing intermediate +-inf MUST fail-closed (NEVER swallow NaN)!
    {
        FdccConfigPod cfg{}; cfg.lpf_cutoff_hz = 0.0; cfg.deadband_n_nm.fill(0.0); cfg.enable_series_pc = 1u;
        FdccAdmittance fa, fb;
        ASSERT_EQ(fa.Configure(sc, cfg), FdccStatus::OK);
        ASSERT_EQ(fb.Configure(sc, cfg), FdccStatus::OK);
        FdccCartesianInputPod cin{}; cin.force_axis_mask = 0x04u; cin.f_desired_n_nm[2] = 1.0e308;
        FdccCartesianOutputPod cout{};
        EXPECT_EQ(fa.StepCartesian(cin, MakeFt(1u, 1000000ULL, {0, 0, -1.0e308, 0, 0, 0}), 1000000ULL, cout), FdccStatus::INVALID_INPUT);
        EXPECT_DOUBLE_EQ(fa.TankEnergyJ(), cfg.tank_e_init_j);
        EXPECT_DOUBLE_EQ(fa.StateSnapshot().e_obs_j, 0.0);

        FdccJointInputPod jin{}; jin.force_axis_mask = 0x04u; jin.f_desired_n_nm[2] = 1.0e200;
        jin.jac_raw_6x11[22] = 1.0e200; jin.jac_raw_6x11[23] = -1.0e200;
        FdccJointOutputPod jout{};
        EXPECT_EQ(fb.StepJoint(jin, MakeFt(1u, 1000000ULL, {0, 0, 1.0e200, 0, 0, 0}), 1000000ULL, jout), FdccStatus::INVALID_INPUT);
        EXPECT_DOUBLE_EQ(fb.TankEnergyJ(), cfg.tank_e_init_j);
    }

    // (3) MAJOR-3: 5B shrinking [lo, hi] on joint 0 MUST NOT mask joint 1 active tank drain + 5B Pass 2 & rollback!
    {
        FdccConfigPod cfg{}; cfg.lpf_cutoff_hz = 0.0; cfg.deadband_n_nm.fill(0.0);
        cfg.h_joint_si.fill(0.2); cfg.d_joint_si.fill(50.0); cfg.k_joint_si.fill(0.0);
        cfg.tank_e_init_j = 10.0; cfg.tank_e_min_j = 0.05; cfg.tank_e_max_j = 20.0;
        cfg.tank_damping_harvest_ratio = 0.0;
        std::array<double, kMaxJ> q_start{sc.q_max[0] - 0.05, 0.0, 0.0, 0.0, 0.0, 0.0};
        FdccAdmittance fb;
        ASSERT_EQ(fb.Configure(sc, cfg, q_start), FdccStatus::OK);
        NdofJacobian6x11 jraw{}; jraw[22 + 0] = 1000.0; jraw[22 + 1] = 1000.0;
        FdccJointInputPod jin{}; jin.jac_raw_6x11 = jraw; jin.force_axis_mask = 0x04u;
        jin.q_nom = q_start; jin.f_desired_n_nm[2] = -60.0;  // ta = +60 on BOTH j0 and j1
        FdccJointOutputPod jout{};
        // Push j0 to q_max[0] first so delta_q[0] = +0.05.
        for (uint32_t k = 1u; k <= 60u; ++k) {
            ASSERT_EQ(fb.StepJoint(jin, MakeFt(k, k * 1000000ULL, {}), k * 1000000ULL, jout), FdccStatus::OK);
        }
        // Now advance q_nom[0] toward q_max[0] so hi[0] shrinks (forcing out_dqd[0] < 0 while ta[0] > 0!).
        // Joint 1 is still free and drawing positive active power -> Tank MUST strictly decrease!
        const double t_before_squeeze = fb.TankEnergyJ();
        ASSERT_GT(t_before_squeeze, 1.0);
        for (uint32_t k = 61u; k <= 70u; ++k) {
            jin.q_nom[0] = std::min(sc.q_max[0], jin.q_nom[0] + 0.002);
            ASSERT_EQ(fb.StepJoint(jin, MakeFt(k, k * 1000000ULL, {}), k * 1000000ULL, jout), FdccStatus::OK);
            EXPECT_EQ(jout.tank_pass2_active, 0u);
        }
        // Actual drain on joint 1 at max_delta_qd_rad_s=0.5 rad/s, ta~61.8 N*m over 10 ticks is ~0.309 J
        // (whereas unfixed sum(p_act) would add j0's -1.20 J squeeze -> 0.0 J drain!).
        EXPECT_LT(fb.TankEnergyJ(), t_before_squeeze - 0.25);

        // Verify 5B Pass 2 triggers + both-direction Rollback tank invariant on 5B.
        bool saw_p2 = false;
        for (uint32_t k = 71u; k <= 600u; ++k) {
            ASSERT_EQ(fb.StepJoint(jin, MakeFt(k, k * 1000000ULL, {}), k * 1000000ULL, jout), FdccStatus::OK);
            if (jout.tank_pass2_active != 0u) { saw_p2 = true; break; }
        }
        EXPECT_TRUE(saw_p2);
        // Fresh 5B harvest rollback reverts T_post > T_pre back to T_pre!
        cfg.tank_e_init_j = 0.20; cfg.tank_damping_harvest_ratio = 0.8;
        FdccAdmittance fb2; ASSERT_EQ(fb2.Configure(sc, cfg, q_start), FdccStatus::OK);
        jin.q_nom = q_start; jin.force_axis_mask = 0u; jin.f_desired_n_nm[2] = 0.0;
        ASSERT_EQ(fb2.StepJoint(jin, MakeFt(1u, 1000000ULL, {0, 0, 100.0, 0, 0, 0}), 1000000ULL, jout), FdccStatus::OK);
        ASSERT_GT(jout.tank_energy_j, 0.20);
        fb2.Rollback(q_start, {}, 1u, 0u);
        EXPECT_DOUBLE_EQ(fb2.TankEnergyJ(), 0.20);
    }

    // (4) MINOR-1 & MINOR-5: ComputeStableFdccParams h_q scaling & 1e200 guard + 32-bit ft.seq wraparound & sensor tamper!
    {
        FdccStabilityQueryPod sq{};
        sq.k_env_n_per_m = 100000.0; sq.k_virt_n_per_m = 50000.0; sq.j_tn_norm_sq = 4.0; sq.delay_ticks = 3u;
        FdccStableParamsPod sp{};
        ASSERT_TRUE(ComputeStableFdccParams(sq, sp));
        EXPECT_NEAR(sp.h_q_max_si, sp.m_v_max_kg * sq.j_tn_norm_sq, 1e-12);
        sq.k_env_n_per_m = 1.0e200; sq.k_virt_n_per_m = 0.0; sq.j_tn_norm_sq = 1.0;
        ASSERT_TRUE(ComputeStableFdccParams(sq, sp));
        EXPECT_TRUE(std::isfinite(sp.m_v_max_kg) && sp.m_v_max_kg > 0.0);

        FdccConfigPod cfg{}; cfg.lpf_cutoff_hz = 0.0;
        FdccAdmittance f; ASSERT_EQ(f.Configure(sc, cfg), FdccStatus::OK);
        FdccCartesianInputPod cin{}; FdccCartesianOutputPod cout{};
        auto ft_hi = MakeFt(0xFFFFFFFFu, 10000000ULL, {0, 0, 5.0, 0, 0, 0});
        ASSERT_EQ(f.StepCartesian(cin, ft_hi, 10000000ULL, cout), FdccStatus::OK);
        // Tampering wrench_sensor_n_nm with same seq fails closed (MINOR-5).
        auto ft_tamper = ft_hi; ft_tamper.wrench_sensor_n_nm[0] = 99.0;
        EXPECT_EQ(f.StepCartesian(cin, ft_tamper, 11000000ULL, cout), FdccStatus::FT_STALE);
        // 32-bit wraparound 0xFFFFFFFF -> 0x00000000 succeeds; backward 0 -> 0xFFFFFFFF fails closed!
        ASSERT_EQ(f.StepCartesian(cin, MakeFt(0u, 11000000ULL, {0, 0, 5.0, 0, 0, 0}), 11000000ULL, cout), FdccStatus::OK);
        EXPECT_EQ(f.StepCartesian(cin, MakeFt(0xFFFFFFFFu, 12000000ULL, {0, 0, 5.0, 0, 0, 0}), 12000000ULL, cout), FdccStatus::FT_STALE);
    }
}

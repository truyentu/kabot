// R3 4-Group Verification Suite for V6-U5A: SafetyShield v2 (j_max, braking envelope Omega,
// independent WorkspaceZoneMonitor) + RtCycle v2 secant acceleration tracking + 4-overload
// 0-heap trap + closed-loop VlaRuckigAdapter + FdccAdmittance + RtCycle integration.
#include <gtest/gtest.h>
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <limits>
#include <new>
#include <type_traits>
#include <vector>
#if defined(_WIN32)
#include <malloc.h>
#endif

#include "robotcore/kinematics/NdofKinematics.hpp"
#include "robotcore/rt/FdccAdmittance.hpp"
#include "robotcore/rt/RtCycle.hpp"
#include "robotcore/safety/SafetyDynamicLimits.hpp"
#include "robotcore/safety/SafetyShield.hpp"
#include "robotcore/safety/SafetyShieldV2Types.hpp"
#include "robotcore/safety/WorkspaceZoneMonitor.hpp"
#include "robotcore/trajectory/VlaRuckigAdapter.hpp"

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
constexpr double kPi = 3.14159265358979323846;

struct HeapGuard {
    HeapGuard() { g_heap_allocs.store(0u, std::memory_order_relaxed); g_trap_heap.store(true, std::memory_order_release); }
    ~HeapGuard() { g_trap_heap.store(false, std::memory_order_release); }
    uint64_t Count() const { return g_heap_allocs.load(std::memory_order_acquire); }
};

struct XorShift64 {
    uint64_t s = 0x5636553541534832ULL;
    uint64_t Next() { uint64_t x = s; x ^= x << 13; x ^= x >> 7; x ^= x << 17; s = x; return x; }
    double Uniform(double lo, double hi) {
        return lo + (static_cast<double>(Next() >> 11) * (1.0 / 9007199254740992.0)) * (hi - lo);
    }
};

SafetyConfig Make6rConfig(Strictness strict = Strictness::MIXED, bool geom_flags = false) {
    SafetyConfig c{};
    c.num_joints = 6; c.num_external_axes = 0;
    c.cycle_ns = 1000000ULL; c.stale_feedback_ns = 5000000ULL; c.stale_command_ns = 2000000ULL;
    c.strictness = strict;
    c.check_velocity = true; c.check_acceleration = true;
    c.check_cartesian = geom_flags; c.check_singularity = geom_flags; c.check_process = geom_flags;
    c.kinematics_configured = true;
    for (int i = 0; i < 6; ++i) {
        c.q_min[static_cast<std::size_t>(i)] = -2.5;
        c.q_max[static_cast<std::size_t>(i)] = 2.5;
        c.qd_max[static_cast<std::size_t>(i)] = 2.0;
        c.qdd_max[static_cast<std::size_t>(i)] = 10.0;
    }
    const double a[] = {0, 300, 250, 0, 0, 0}, alpha[] = {kPi / 2, 0, kPi / 2, -kPi / 2, kPi / 2, 0};
    const double d[] = {300, 0, 0, 250, 0, 100};
    for (int i = 0; i < 6; ++i) c.dh[static_cast<std::size_t>(i)] = {a[i], alpha[i], d[i], 0.0, 1.0};
    c.workspace_x_min = c.workspace_y_min = c.workspace_z_min = -2000.0;
    c.workspace_x_max = c.workspace_y_max = c.workspace_z_max = 2000.0;
    c.jacobian_linear_scale_mm = 500.0; c.sigma_min_threshold = 0.001;
    c.torch_angle_max_deg = 180.0; c.travel_speed_max_mm_s = 10000.0; c.wire_feed_max_mm_min = 1000.0;
    return c;
}

SafetyDynamicLimitsPod MakeDynLimits(const SafetyConfig& cfg, double j_val = 80.0, double margin = 1.0) {
    std::array<double, kMaxJ> jmax{};
    for (int i = 0; i < cfg.num_joints; ++i) jmax[static_cast<std::size_t>(i)] = j_val;
    SafetyDynamicLimitsPod dyn{};
    EXPECT_EQ(BuildSafetyDynamicLimits(cfg, jmax, dyn, margin), DynamicLimitsStatus::OK);
    return dyn;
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
    c.flange_xyz_mm = {0, 0, -100.0}; c.flange_rpy_rad = {kPi, 0.0, 0.0};
    return c;
}

SafetyConfig MakePpprr5Config(const UrdfChain11Pod& ch, Strictness strict = Strictness::MIXED, bool geom_flags = false) {
    SafetyConfig sc{};
    sc.num_joints = 5; sc.num_external_axes = 0;
    sc.cycle_ns = 1000000ULL; sc.stale_feedback_ns = 5000000ULL; sc.stale_command_ns = 2000000ULL;
    sc.strictness = strict;
    sc.check_velocity = true; sc.check_acceleration = true;
    sc.check_cartesian = geom_flags; sc.check_singularity = geom_flags; sc.check_process = geom_flags;
    sc.kinematics_configured = true;
    for (int i = 0; i < 5; ++i) {
        const auto u = static_cast<std::size_t>(i);
        sc.q_min[u] = ch.joints[u].q_min; sc.q_max[u] = ch.joints[u].q_max;
        sc.qd_max[u] = (i < 3) ? 1.5 : 3.0; sc.qdd_max[u] = (i < 3) ? 6.0 : 15.0;
    }
    sc.tcp_xyz_mm = {0.0, 0.0, 120.0};
    sc.workspace_x_min = -1000; sc.workspace_x_max = 4000;
    sc.workspace_y_min = -1000; sc.workspace_y_max = 3000;
    sc.workspace_z_min = -1500; sc.workspace_z_max = 2500;
    sc.sigma_min_threshold = 0.02; sc.jacobian_linear_scale_mm = 1000.0;
    sc.torch_angle_max_deg = 70.0; sc.travel_speed_max_mm_s = 2500.0; sc.wire_feed_max_mm_min = 18000.0;
    sc.work_normal = {0.0, 0.0, -1.0};
    return sc;
}

SafetyInputV2 MakeCleanInputV2(const std::array<double, kMaxJ>& q = {},
                               const std::array<double, kMaxJ>& qd = {},
                               const std::array<double, kMaxJ>& qdd = {},
                               uint8_t has_qdd = 1u) {
    SafetyInputV2 in{};
    in.base.estop_active = false;
    in.base.timestamp_ns = in.base.last_feedback_ns = in.base.command_ts_ns = 10000000ULL;
    in.base.current_q = q; in.base.target_q = q;
    in.base.current_qd = qd; in.base.target_qd = qd;
    in.current_qdd = qdd; in.has_current_qdd = has_qdd;
    return in;
}

RtFeedbackV1 MakeRtFb(uint32_t seq, uint64_t ts_ns, const std::array<double, kMaxJ>& q = {},
                      const std::array<double, kMaxJ>& qd = {}, uint32_t flags = RT_STATUS_RUNNING) {
    RtFeedbackV1 fb{};
    fb.header = {RT_MAGIC_V1, RT_ABI_VERSION_V1, sizeof(fb), 0u};
    fb.seq = seq; fb.ts_ns = ts_ns; fb.status_flags = flags; fb.safety.verdict = RT_VERDICT_ACCEPT;
    for (int i = 0; i < kMaxJ; ++i) {
        fb.q[i] = q[static_cast<std::size_t>(i)];
        fb.qd[i] = qd[static_cast<std::size_t>(i)];
    }
    return fb;
}

RtCommandV1 MakeRtCmd(uint32_t seq, uint64_t ts_ns, const std::array<double, kMaxJ>& q = {},
                      const std::array<double, kMaxJ>& qd = {}, uint32_t op = RT_OP_SETPOINT) {
    RtCommandV1 cmd{};
    cmd.header = {RT_MAGIC_V1, RT_ABI_VERSION_V1, sizeof(cmd), 0u};
    cmd.seq = seq; cmd.ts_ns = ts_ns; cmd.opcode = op; cmd.override_pct = 1.0f;
    for (int i = 0; i < kMaxJ; ++i) {
        cmd.q[i] = q[static_cast<std::size_t>(i)];
        cmd.qd[i] = qd[static_cast<std::size_t>(i)];
    }
    return cmd;
}

WorkspaceZoneSetPod MakeClearZones6r() {
    WorkspaceZoneSetPod z{};
    z.cartesian_count = 2u;
    z.cartesian[0] = {11u, ZoneMode::INSIDE_STOP, true, {}, {1800.0, 1800.0, 1800.0}, {0, 0, 0}, {-50, -50, -50}, {50, 50, 50}};
    z.cartesian[1] = {12u, ZoneMode::OUTSIDE_STOP, true, {}, {0.0, 0.0, 0.0}, {0, 0, 0}, {-2500, -2500, -1500}, {2500, 2500, 2500}};
    z.axis_count = 1u;
    z.axis[0] = {21u, ZoneMode::OUTSIDE_STOP, 0x003Fu, {}, {-2.6, -2.6, -2.6, -2.6, -2.6, -2.6, 0, 0, 0, 0, 0},
                                                           {2.6, 2.6, 2.6, 2.6, 2.6, 2.6, 0, 0, 0, 0, 0}};
    return z;
}

void VerifyStrictV2Invariants(const SafetyConfig& cfg, const SafetyDynamicLimitsPod& dyn,
                              const SafetyV2PolicyPod& pol, const SafetyInputV2& in,
                              const SafetyVerdict& v, const SafetyV2DiagnosticsPod& diag) {
    const double dt = static_cast<double>(cfg.cycle_ns) * 1.0e-9;
    if (v.verdict == Verdict::REJECT) {
        for (int i = 0; i < kMaxJ; ++i) {
            const auto u = static_cast<std::size_t>(i);
            EXPECT_DOUBLE_EQ(v.clamped_q[u], 0.0);
            EXPECT_DOUBLE_EQ(v.clamped_qd[u], 0.0);
            EXPECT_DOUBLE_EQ(diag.clamped_qdd[u], 0.0);
        }
        return;
    }
    for (int i = 0; i < cfg.num_joints; ++i) {
        const auto u = static_cast<std::size_t>(i);
        const double q = v.clamped_q[u], qd = v.clamped_qd[u], qdd = diag.clamped_qdd[u];
        ASSERT_TRUE(std::isfinite(q) && std::isfinite(qd) && std::isfinite(qdd));
        EXPECT_GE(q, cfg.q_min[u]);
        EXPECT_LE(q, cfg.q_max[u]);
        if (cfg.check_velocity) EXPECT_LE(std::abs(qd), cfg.qd_max[u]);
        const double sec_qdd = (qd - in.base.current_qd[u]) / dt;
        EXPECT_DOUBLE_EQ(qdd, sec_qdd);
        if (cfg.check_acceleration) EXPECT_LE(std::abs(qdd), cfg.qdd_max[u]);
        if (pol.enforce_jerk != 0u) {
            const double sec_j = (qdd - in.current_qdd[u]) / dt;
            EXPECT_LE(std::abs(sec_j), dyn.j_max[u]);
        }
        if (pol.enforce_braking_envelope != 0u) {
            JerkStoppingEnvelopePod env{};
            ASSERT_TRUE(ComputeJerkLimitedStoppingEnvelope(qd, qdd, cfg.qdd_max[u], dyn.j_max[u], dyn.braking_margin_scale, env));
            EXPECT_LE(q + env.max_delta_q, cfg.q_max[u]);
            EXPECT_GE(q + env.min_delta_q, cfg.q_min[u]);
        }
    }
    for (int i = cfg.num_joints; i < kMaxJ; ++i) {
        const auto u = static_cast<std::size_t>(i);
        EXPECT_DOUBLE_EQ(v.clamped_q[u], 0.0);
        EXPECT_DOUBLE_EQ(v.clamped_qd[u], 0.0);
        EXPECT_DOUBLE_EQ(diag.clamped_qdd[u], 0.0);
    }
}

}  // namespace

// ============================================================================
// GROUP 1: UNIT TESTS — ALL REASONS, 0-BYPASS, OVERWRITE, JERK, OMEGA, ZONES, RTCYCLE
// ============================================================================

TEST(SafetyShieldV2Unit, AbiTraitsToStringAndZeroBypassDelegation) {
    static_assert(sizeof(SafetyConfig) == 792u && alignof(SafetyConfig) == 8u);
    static_assert(sizeof(SafetyV2PolicyPod) == 8u && alignof(SafetyV2PolicyPod) == 1u);
    static_assert(sizeof(SafetyV2DiagnosticsPod) == 120u && alignof(SafetyV2DiagnosticsPod) == 8u);
    static_assert(sizeof(RtRollbackEventPod) == 376u && alignof(RtRollbackEventPod) == 8u);
    static_assert(std::is_trivially_copyable_v<SafetyShield>);
    static_assert(std::is_trivially_copyable_v<SafetyInputV2> && std::is_standard_layout_v<SafetyInputV2>);
    static_assert(noexcept(std::declval<const SafetyShield&>().Verify(std::declval<const SafetyInputV2&>(), nullptr)));
    static_assert(noexcept(std::declval<SafetyShield&>().UpdateDynamicLimits(std::declval<const SafetyDynamicLimitsPod&>())));
    static_assert(noexcept(std::declval<SafetyShield&>().UpdateWorkspaceZones(std::declval<const WorkspaceZoneSetPod&>())));
    static_assert(noexcept(std::declval<SafetyShield&>().UpdateV2Policy(std::declval<const SafetyV2PolicyPod&>())));

    const std::pair<SafetyV2Reason, const char*> names[] = {
        {SafetyV2Reason::NONE, "NONE"},
        {SafetyV2Reason::INVALID_V2_POLICY, "INVALID_V2_POLICY"},
        {SafetyV2Reason::MISSING_DYNAMIC_LIMITS, "MISSING_DYNAMIC_LIMITS"},
        {SafetyV2Reason::INVALID_DYNAMIC_LIMITS, "INVALID_DYNAMIC_LIMITS"},
        {SafetyV2Reason::MISSING_WORKSPACE_ZONES, "MISSING_WORKSPACE_ZONES"},
        {SafetyV2Reason::INVALID_WORKSPACE_ZONES, "INVALID_WORKSPACE_ZONES"},
        {SafetyV2Reason::MISSING_CURRENT_QDD, "MISSING_CURRENT_QDD"},
        {SafetyV2Reason::INVALID_CURRENT_QDD, "INVALID_CURRENT_QDD"},
        {SafetyV2Reason::JERK_LIMIT, "JERK_LIMIT"},
        {SafetyV2Reason::BRAKING_ENVELOPE, "BRAKING_ENVELOPE"},
        {SafetyV2Reason::CARTESIAN_ZONE, "CARTESIAN_ZONE"},
        {SafetyV2Reason::AXIS_ZONE, "AXIS_ZONE"},
        {SafetyV2Reason::ZONE_EVAL_ERROR, "ZONE_EVAL_ERROR"},
        {SafetyV2Reason::NUMERICAL_OVERFLOW, "NUMERICAL_OVERFLOW"},
        {static_cast<SafetyV2Reason>(65535u), "UNKNOWN"}
    };
    for (const auto& item : names) EXPECT_STREQ(ToString(item.first), item.second);

    // Default SafetyInputV2 fails closed on E-stop.
    const auto cfg = Make6rConfig();
    SafetyShield shield(cfg);
    SafetyV2DiagnosticsPod diag{};
    EXPECT_EQ(shield.Verify(SafetyInputV2{}, &diag).primary_violation, ViolationCode::E_STOP);
    EXPECT_EQ(shield.GetV2Policy().enforce_jerk, 0u);
    EXPECT_EQ(shield.GetV2Policy().enforce_braking_envelope, 0u);
    EXPECT_EQ(shield.GetV2Policy().enforce_workspace_zones, 0u);

    // 0-bypass: v1 Verify(SafetyInput) MUST delegate directly to v2!
    const auto dyn = MakeDynLimits(cfg, 80.0, 1.0);
    ASSERT_TRUE(shield.UpdateDynamicLimits(dyn));
    SafetyV2PolicyPod pol{};
    pol.enforce_jerk = 1u;
    ASSERT_TRUE(shield.UpdateV2Policy(pol));
    auto in_clean = MakeCleanInputV2();
    const auto v1_nobypass = shield.Verify(in_clean.base);
    EXPECT_EQ(v1_nobypass.verdict, Verdict::REJECT);
    EXPECT_EQ(v1_nobypass.primary_violation, ViolationCode::INVALID_INPUT);

    // Copy semantics preserve full v2 companion storage.
    SafetyShield copy_shield = shield;
    EXPECT_EQ(copy_shield.GetV2Policy().enforce_jerk, 1u);
    EXPECT_EQ(copy_shield.Verify(in_clean, &diag).verdict, Verdict::ACCEPT);
    EXPECT_EQ(diag.v2_checks_executed, kV2CheckJerkBit);

    // v1 Verify(SafetyInput) also enforces Omega & Zones when jerk=0!
    pol.enforce_jerk = 0u; pol.enforce_braking_envelope = 1u;
    ASSERT_TRUE(shield.UpdateV2Policy(pol));
    auto near_edge = MakeCleanInputV2({2.495, 0, 0, 0, 0, 0}, {1.5, 0, 0, 0, 0, 0});
    near_edge.base.target_q[0] = 2.4965;
    const auto v1_om = shield.Verify(near_edge.base);
    EXPECT_EQ(v1_om.verdict, Verdict::REJECT);
    EXPECT_EQ(v1_om.primary_violation, ViolationCode::JOINT_ACC_LIMIT);
}

TEST(SafetyShieldV2Unit, UpdateAlwaysOverwritesAndVerifyRevalidatesFailClosed) {
    const auto cfg = Make6rConfig();
    const auto dyn = MakeDynLimits(cfg, 80.0, 1.0);
    const auto zones = MakeClearZones6r();
    const auto in = MakeCleanInputV2();
    SafetyV2DiagnosticsPod diag{};

    // Missing dynamic limits for jerk and Omega.
    {
        SafetyShield s(cfg);
        SafetyV2PolicyPod p{}; p.enforce_jerk = 1u;
        ASSERT_TRUE(s.UpdateV2Policy(p));
        const auto v = s.Verify(in, &diag);
        EXPECT_EQ(v.verdict, Verdict::REJECT);
        EXPECT_EQ(v.primary_violation, ViolationCode::INVALID_CONFIG);
        EXPECT_EQ(diag.reason, SafetyV2Reason::MISSING_DYNAMIC_LIMITS);

        p = {}; p.enforce_braking_envelope = 1u;
        ASSERT_TRUE(s.UpdateV2Policy(p));
        EXPECT_EQ(s.Verify(in, &diag).primary_violation, ViolationCode::INVALID_CONFIG);
        EXPECT_EQ(diag.reason, SafetyV2Reason::MISSING_DYNAMIC_LIMITS);
    }

    // Missing workspace zones.
    {
        SafetyShield s(cfg);
        SafetyV2PolicyPod p{}; p.enforce_workspace_zones = 1u;
        ASSERT_TRUE(s.UpdateV2Policy(p));
        EXPECT_EQ(s.Verify(in, &diag).primary_violation, ViolationCode::INVALID_CONFIG);
        EXPECT_EQ(diag.reason, SafetyV2Reason::MISSING_WORKSPACE_ZONES);
    }

    // Bad UpdateDynamicLimits ALWAYS overwrites previous valid limits!
    {
        SafetyShield s(cfg);
        ASSERT_TRUE(s.UpdateDynamicLimits(dyn));
        SafetyV2PolicyPod p{}; p.enforce_jerk = 1u;
        ASSERT_TRUE(s.UpdateV2Policy(p));
        ASSERT_EQ(s.Verify(in, &diag).verdict, Verdict::ACCEPT);

        SafetyDynamicLimitsPod bad_dyn = dyn;
        bad_dyn.j_max[0] = -1.0;
        EXPECT_FALSE(s.UpdateDynamicLimits(bad_dyn));  // returns false AND overwrites!
        const auto v = s.Verify(in, &diag);
        EXPECT_EQ(v.verdict, Verdict::REJECT);
        EXPECT_EQ(v.primary_violation, ViolationCode::INVALID_CONFIG);
        EXPECT_EQ(diag.reason, SafetyV2Reason::INVALID_DYNAMIC_LIMITS);
    }

    // Bad UpdateWorkspaceZones ALWAYS overwrites previous valid zones!
    {
        SafetyShield s(cfg);
        ASSERT_TRUE(s.UpdateWorkspaceZones(zones));
        SafetyV2PolicyPod p{}; p.enforce_workspace_zones = 1u;
        ASSERT_TRUE(s.UpdateV2Policy(p));
        ASSERT_EQ(s.Verify(in, &diag).verdict, Verdict::ACCEPT);

        WorkspaceZoneSetPod bad_z = zones;
        bad_z.cartesian_count = 99u;
        EXPECT_FALSE(s.UpdateWorkspaceZones(bad_z));
        EXPECT_EQ(s.Verify(in, &diag).primary_violation, ViolationCode::INVALID_CONFIG);
        EXPECT_EQ(diag.reason, SafetyV2Reason::INVALID_WORKSPACE_ZONES);
    }

    // Bad UpdateV2Policy ALWAYS overwrites and Verify catches INVALID_V2_POLICY!
    {
        SafetyShield s(cfg);
        SafetyV2PolicyPod bad_p{}; bad_p.enforce_jerk = 2u;
        EXPECT_FALSE(s.UpdateV2Policy(bad_p));
        EXPECT_EQ(s.Verify(in, &diag).primary_violation, ViolationCode::INVALID_CONFIG);
        EXPECT_EQ(diag.reason, SafetyV2Reason::INVALID_V2_POLICY);

        bad_p = {}; bad_p.reserved[3] = 1u;
        EXPECT_FALSE(s.UpdateV2Policy(bad_p));
        EXPECT_EQ(s.Verify(in, &diag).primary_violation, ViolationCode::INVALID_CONFIG);
        EXPECT_EQ(diag.reason, SafetyV2Reason::INVALID_V2_POLICY);
    }

    // UpdateConfig drift invalidates previously valid dynamic limits & zones!
    {
        SafetyShield s(cfg);
        ASSERT_TRUE(s.UpdateDynamicLimits(dyn));
        ASSERT_TRUE(s.UpdateWorkspaceZones(zones));
        SafetyV2PolicyPod p{1u, 1u, 1u, {}};
        ASSERT_TRUE(s.UpdateV2Policy(p));
        ASSERT_EQ(s.Verify(in, &diag).verdict, Verdict::ACCEPT);

        auto cfg8 = cfg; cfg8.num_joints = 8; cfg8.num_external_axes = 2;
        for (int i = 6; i < 8; ++i) { cfg8.q_min[i] = -2; cfg8.q_max[i] = 2; cfg8.qd_max[i] = 2; cfg8.qdd_max[i] = 10; }
        s.UpdateConfig(cfg8);
        EXPECT_EQ(s.Verify(in, &diag).primary_violation, ViolationCode::INVALID_CONFIG);
        EXPECT_EQ(diag.reason, SafetyV2Reason::INVALID_DYNAMIC_LIMITS);
    }

    // Invalid SafetyInputV2 fields fail closed even with v2 policy off!
    {
        SafetyShield s(cfg);
        auto bad_in = in; bad_in.has_current_qdd = 2u;
        EXPECT_EQ(s.Verify(bad_in, &diag).primary_violation, ViolationCode::INVALID_INPUT);
        EXPECT_EQ(diag.reason, SafetyV2Reason::INVALID_CURRENT_QDD);

        bad_in = in; bad_in.reserved[6] = 1u;
        EXPECT_EQ(s.Verify(bad_in, &diag).primary_violation, ViolationCode::INVALID_INPUT);
        EXPECT_EQ(diag.reason, SafetyV2Reason::INVALID_CURRENT_QDD);

        bad_in = in; bad_in.current_qdd[0] = std::numeric_limits<double>::quiet_NaN();
        EXPECT_EQ(s.Verify(bad_in, &diag).primary_violation, ViolationCode::INVALID_INPUT);
        EXPECT_EQ(diag.reason, SafetyV2Reason::INVALID_CURRENT_QDD);

        bad_in = in; bad_in.current_qdd[7] = 0.01;  // inactive tail on 6-DOF
        EXPECT_EQ(s.Verify(bad_in, &diag).primary_violation, ViolationCode::INVALID_INPUT);
        EXPECT_EQ(diag.reason, SafetyV2Reason::INVALID_CURRENT_QDD);
    }
}

TEST(SafetyShieldV2Unit, JerkClampRejectEmptyIntervalOverflowAndUlpBoundary) {
    const auto cfg_mix = Make6rConfig(Strictness::MIXED);
    const auto dyn = MakeDynLimits(cfg_mix, 50.0, 1.0);
    SafetyV2PolicyPod pol{}; pol.enforce_jerk = 1u;
    SafetyV2DiagnosticsPod diag{};

    SafetyShield shield(cfg_mix);
    ASSERT_TRUE(shield.UpdateDynamicLimits(dyn));
    ASSERT_TRUE(shield.UpdateV2Policy(pol));

    // From rest (q=1.0, v=0, a=0), j_max=50, dt=1e-3 -> max |a1| = 0.05, max |v1| = 5e-5, max |dq| = 5e-8.
    auto in = MakeCleanInputV2({1.0, 0, 0, 0, 0, 0}, {}, {}, 1u);
    in.base.target_q[0] = 1.0 + 1.0e-5;  // within qdd_max=10 (dq<=1e-5), exceeds j_max=50!
    const auto v_cl = shield.Verify(in, &diag);
    ASSERT_EQ(v_cl.verdict, Verdict::CLAMP);
    EXPECT_EQ(v_cl.primary_violation, ViolationCode::JOINT_ACC_LIMIT);
    EXPECT_EQ(diag.reason, SafetyV2Reason::JERK_LIMIT);
    EXPECT_EQ(diag.worst_joint_index, 0);
    EXPECT_EQ(diag.jerk_violated_mask, uint16_t{1u});
    VerifyStrictV2Invariants(cfg_mix, dyn, pol, in, v_cl, diag);
    EXPECT_NEAR(diag.clamped_qdd[0], 0.05, 1e-8);

    // Negative direction clamp with nonzero a0 = -2.0.
    auto in_neg = MakeCleanInputV2({-1.0, 0, 0, 0, 0, 0}, {0.5, 0, 0, 0, 0, 0}, {-2.0, 0, 0, 0, 0, 0}, 1u);
    in_neg.base.target_q[0] = -1.0 + 0.000490;  // wanted = 0.490 -> a = -10, j = -8000 < -50
    const auto v_neg = shield.Verify(in_neg, &diag);
    ASSERT_EQ(v_neg.verdict, Verdict::CLAMP);
    EXPECT_EQ(diag.reason, SafetyV2Reason::JERK_LIMIT);
    VerifyStrictV2Invariants(cfg_mix, dyn, pol, in_neg, v_neg, diag);
    EXPECT_NEAR(diag.clamped_qdd[0], -2.05, 1e-8);

    // HARD_REJECT rejects jerk violation.
    auto cfg_hard = Make6rConfig(Strictness::HARD_REJECT);
    SafetyShield s_hard(cfg_hard);
    ASSERT_TRUE(s_hard.UpdateDynamicLimits(dyn));
    ASSERT_TRUE(s_hard.UpdateV2Policy(pol));
    const auto v_hr = s_hard.Verify(in, &diag);
    EXPECT_EQ(v_hr.verdict, Verdict::REJECT);
    EXPECT_EQ(v_hr.primary_violation, ViolationCode::JOINT_ACC_LIMIT);
    EXPECT_EQ(diag.reason, SafetyV2Reason::JERK_LIMIT);

    // Empty interval: a0 = +12.0 > qdd_max = 10.0, a0 - j_max*dt = 11.95 > 10.0 -> REJECT even in SOFT_CLAMP!
    for (auto mode : {Strictness::SOFT_CLAMP, Strictness::MIXED, Strictness::HARD_REJECT}) {
        auto cm = Make6rConfig(mode);
        SafetyShield sm(cm);
        ASSERT_TRUE(sm.UpdateDynamicLimits(dyn));
        ASSERT_TRUE(sm.UpdateV2Policy(pol));
        auto in_emp = MakeCleanInputV2({}, {}, {12.0, 0, 0, 0, 0, 0}, 1u);
        const auto ve = sm.Verify(in_emp, &diag);
        EXPECT_EQ(ve.verdict, Verdict::REJECT);
        EXPECT_EQ(ve.primary_violation, ViolationCode::JOINT_ACC_LIMIT);
        EXPECT_EQ(diag.reason, SafetyV2Reason::JERK_LIMIT);
    }

    // Missing current_qdd fails closed; stale feedback/command watchdogs still take priority over MISSING_CURRENT_QDD.
    auto in_no_a = in; in_no_a.has_current_qdd = 0u;
    const auto v_miss = shield.Verify(in_no_a, &diag);
    EXPECT_EQ(v_miss.verdict, Verdict::REJECT);
    EXPECT_EQ(v_miss.primary_violation, ViolationCode::INVALID_INPUT);
    EXPECT_EQ(diag.reason, SafetyV2Reason::MISSING_CURRENT_QDD);
    auto in_stale_fb = in_no_a; in_stale_fb.base.last_feedback_ns = 0ULL;
    const auto v_sfb = shield.Verify(in_stale_fb, &diag);
    EXPECT_EQ(v_sfb.primary_violation, ViolationCode::STALE_FEEDBACK);
    EXPECT_EQ(diag.reason, SafetyV2Reason::NONE);
    auto in_stale_cmd = in_no_a; in_stale_cmd.base.command_ts_ns = 0ULL;
    const auto v_scmd = shield.Verify(in_stale_cmd, &diag);
    EXPECT_EQ(v_scmd.primary_violation, ViolationCode::STALE_COMMAND);
    EXPECT_EQ(diag.reason, SafetyV2Reason::NONE);

    // IEEE-754 cancellation ULP backoff regression: q0=0, v0=0, a0=-j_max*dt cancels j_high to ~0
    // so Ulp(velocity)/Ulp(v0)/Ulp(q0) collapse to ~5e-324; backoff MUST include Ulp(a0)*dt & Ulp(j_max)*dt^2!
    {
        const auto dyn_c = MakeDynLimits(cfg_mix, 251.97, 1.0);
        SafetyShield s_c(cfg_mix);
        ASSERT_TRUE(s_c.UpdateDynamicLimits(dyn_c));
        SafetyV2PolicyPod pol_c{1u, 1u, 0u, {}};
        ASSERT_TRUE(s_c.UpdateV2Policy(pol_c));
        auto in_c = MakeCleanInputV2({}, {}, {-0.25197, 0, 0, 0, 0, 0}, 1u);
        in_c.base.target_q[0] = 0.001;
        const auto vc = s_c.Verify(in_c, &diag);
        ASSERT_EQ(vc.verdict, Verdict::CLAMP);
        EXPECT_EQ(vc.primary_violation, ViolationCode::JOINT_ACC_LIMIT);
        EXPECT_EQ(diag.reason, SafetyV2Reason::JERK_LIMIT);
        VerifyStrictV2Invariants(cfg_mix, dyn_c, pol_c, in_c, vc, diag);
    }

    // Huge a0 still finite with small j_max -> empty interval -> REJECT(JOINT_ACC_LIMIT, JERK_LIMIT).
    auto in_huge_a = MakeCleanInputV2({}, {}, {1.0e308, 0, 0, 0, 0, 0}, 1u);
    const auto v_ha = shield.Verify(in_huge_a, &diag);
    EXPECT_EQ(v_ha.verdict, Verdict::REJECT);
    EXPECT_EQ(v_ha.primary_violation, ViolationCode::JOINT_ACC_LIMIT);
    EXPECT_EQ(diag.reason, SafetyV2Reason::JERK_LIMIT);

    // Genuine numerical overflow in a0 + j_max*dt -> fail closed REJECT(INVALID_INPUT, NUMERICAL_OVERFLOW)!
    auto cfg_ovf = Make6rConfig(Strictness::MIXED);
    cfg_ovf.cycle_ns = 1000000000ULL;  // dt = 1.0 s
    const auto dyn_ovf = MakeDynLimits(cfg_ovf, 1.0e308, 1.0);
    SafetyShield s_ovf(cfg_ovf);
    ASSERT_TRUE(s_ovf.UpdateDynamicLimits(dyn_ovf));
    ASSERT_TRUE(s_ovf.UpdateV2Policy(pol));
    auto in_ovf = MakeCleanInputV2({}, {}, {1.0e308, 0, 0, 0, 0, 0}, 1u);
    const auto v_ovf = s_ovf.Verify(in_ovf, &diag);
    EXPECT_EQ(v_ovf.verdict, Verdict::REJECT);
    EXPECT_EQ(v_ovf.primary_violation, ViolationCode::INVALID_INPUT);
    EXPECT_EQ(diag.reason, SafetyV2Reason::NUMERICAL_OVERFLOW);

    // v2 jerk + Omega still enforce strictly even when v1 check_velocity=false && check_acceleration=false!
    auto cfg_v2only = Make6rConfig(Strictness::MIXED);
    cfg_v2only.check_velocity = false; cfg_v2only.check_acceleration = false;
    SafetyShield s_v2only(cfg_v2only);
    ASSERT_TRUE(s_v2only.UpdateDynamicLimits(dyn));
    SafetyV2PolicyPod pol_jo{1u, 1u, 0u, {}};
    ASSERT_TRUE(s_v2only.UpdateV2Policy(pol_jo));
    const auto v_v2o = s_v2only.Verify(in, &diag);
    ASSERT_EQ(v_v2o.verdict, Verdict::CLAMP);
    EXPECT_EQ(diag.reason, SafetyV2Reason::JERK_LIMIT);
    VerifyStrictV2Invariants(cfg_v2only, dyn, pol_jo, in, v_v2o, diag);
}

TEST(SafetyShieldV2Unit, BrakingEnvelopeOmegaFastPathIllinoisClampEmptyRejectAndReverseOvershoot) {
    const auto cfg_mix = Make6rConfig(Strictness::MIXED);
    const auto dyn = MakeDynLimits(cfg_mix, 40.0, 1.15);
    SafetyV2PolicyPod pol{}; pol.enforce_braking_envelope = 1u;
    SafetyV2DiagnosticsPod diag{};

    SafetyShield shield(cfg_mix);
    ASSERT_TRUE(shield.UpdateDynamicLimits(dyn));
    ASSERT_TRUE(shield.UpdateV2Policy(pol));

    // (1) Fast-path 1-call ACCEPT well inside Omega.
    auto in_ok = MakeCleanInputV2({0.0, 0, 0, 0, 0, 0}, {0.5, 0, 0, 0, 0, 0}, {}, 0u);
    in_ok.base.target_q[0] = 0.0005;
    const auto v_ok = shield.Verify(in_ok, &diag);
    ASSERT_EQ(v_ok.verdict, Verdict::ACCEPT);
    EXPECT_EQ(diag.reason, SafetyV2Reason::NONE);
    EXPECT_EQ(diag.omega_root_iterations, 0u);
    EXPECT_GT(diag.worst_stopping_margin, 2.0);
    VerifyStrictV2Invariants(cfg_mix, dyn, pol, in_ok, v_ok, diag);

    // (2) Upper Omega clamp: approaching q_max=2.5 so accelerating exits Omega, while decelerating stays in Omega!
    // At v0=0.8, a_max=10, j_max=40, scale=1.15:
    //   v=0.805 (a1=+5) -> stopping dist ~ 0.145; v=0.790 (a1=-10) -> stopping dist ~ 0.044.
    // Place q0 = 2.40 so v=0.805 exits q_max=2.5 (2.40 + 0.145 > 2.5), while v=0.790 stays inside (2.40 + 0.044 < 2.5)!
    auto in_up = MakeCleanInputV2({2.40, 0, 0, 0, 0, 0}, {0.80, 0, 0, 0, 0, 0}, {}, 0u);
    in_up.base.target_q[0] = 2.40 + 0.000805;  // wanted = 0.805, within vel & acc!
    const auto v_up = shield.Verify(in_up, &diag);
    ASSERT_EQ(v_up.verdict, Verdict::CLAMP);
    EXPECT_EQ(v_up.primary_violation, ViolationCode::JOINT_ACC_LIMIT);
    EXPECT_EQ(diag.reason, SafetyV2Reason::BRAKING_ENVELOPE);
    EXPECT_EQ(diag.worst_joint_index, 0);
    EXPECT_EQ(diag.omega_violated_mask, uint16_t{1u});
    EXPECT_GT(diag.omega_root_iterations, 0u);
    EXPECT_GE(diag.worst_stopping_margin, 0.0);
    EXPECT_LT(diag.worst_stopping_margin, 1.0e-6);  // tight near exact boundary!
    VerifyStrictV2Invariants(cfg_mix, dyn, pol, in_up, v_up, diag);

    // Same case under HARD_REJECT -> REJECT(JOINT_ACC_LIMIT, BRAKING_ENVELOPE).
    SafetyShield s_hard(Make6rConfig(Strictness::HARD_REJECT));
    ASSERT_TRUE(s_hard.UpdateDynamicLimits(dyn));
    ASSERT_TRUE(s_hard.UpdateV2Policy(pol));
    const auto v_hr = s_hard.Verify(in_up, &diag);
    EXPECT_EQ(v_hr.verdict, Verdict::REJECT);
    EXPECT_EQ(v_hr.primary_violation, ViolationCode::JOINT_ACC_LIMIT);
    EXPECT_EQ(diag.reason, SafetyV2Reason::BRAKING_ENVELOPE);
    EXPECT_LT(diag.worst_stopping_margin, 0.0);

    // (3) Lower Omega clamp (symmetric near q_min=-2.5 with negative velocity).
    auto in_lo = MakeCleanInputV2({-2.40, 0, 0, 0, 0, 0}, {-0.80, 0, 0, 0, 0, 0}, {}, 0u);
    in_lo.base.target_q[0] = -2.40 - 0.000805;
    const auto v_lo = shield.Verify(in_lo, &diag);
    ASSERT_EQ(v_lo.verdict, Verdict::CLAMP);
    EXPECT_EQ(v_lo.primary_violation, ViolationCode::JOINT_ACC_LIMIT);
    EXPECT_EQ(diag.reason, SafetyV2Reason::BRAKING_ENVELOPE);
    EXPECT_GT(diag.omega_root_iterations, 0u);
    EXPECT_GE(diag.worst_stopping_margin, 0.0);
    VerifyStrictV2Invariants(cfg_mix, dyn, pol, in_lo, v_lo, diag);

    // (4) Empty Omega interval: too fast too close to q_max (q0=2.49, v0=1.5) -> REJECT under ALL 3 Strictness!
    for (auto mode : {Strictness::SOFT_CLAMP, Strictness::MIXED, Strictness::HARD_REJECT}) {
        SafetyShield sm(Make6rConfig(mode));
        ASSERT_TRUE(sm.UpdateDynamicLimits(dyn));
        ASSERT_TRUE(sm.UpdateV2Policy(pol));
        auto in_emp = MakeCleanInputV2({2.49, 0, 0, 0, 0, 0}, {1.5, 0, 0, 0, 0, 0}, {}, 0u);
        in_emp.base.target_q[0] = 2.49149;
        const auto ve = sm.Verify(in_emp, &diag);
        EXPECT_EQ(ve.verdict, Verdict::REJECT);
        EXPECT_EQ(ve.primary_violation, ViolationCode::JOINT_ACC_LIMIT);
        EXPECT_EQ(diag.reason, SafetyV2Reason::BRAKING_ENVELOPE);
        EXPECT_LT(diag.worst_stopping_margin, 0.0);
    }

    // (5) Reverse-overshoot case: small positive v near q_min with strong negative decel -> exits q_min!
    auto in_rev = MakeCleanInputV2({-2.495, 0, 0, 0, 0, 0}, {0.02, 0, 0, 0, 0, 0}, {}, 0u);
    in_rev.base.target_q[0] = -2.495 + 0.000010;  // wanted = 0.01 -> a1 = -10, dv_min = 100/(80)=1.25 >> 0.01 -> huge reverse overshoot!
    const auto v_rev = shield.Verify(in_rev, &diag);
    ASSERT_EQ(v_rev.verdict, Verdict::CLAMP);
    EXPECT_EQ(diag.reason, SafetyV2Reason::BRAKING_ENVELOPE);
    VerifyStrictV2Invariants(cfg_mix, dyn, pol, in_rev, v_rev, diag);

    // (6) Interior Omega corridor strictly inside (low, high): low violates L and high violates U -> CLAMP both sides!
    {
        auto cfg_nar = Make6rConfig(Strictness::MIXED);
        cfg_nar.q_min[0] = -0.15; cfg_nar.q_max[0] = 0.15;
        const auto dyn_nar = MakeDynLimits(cfg_nar, 20.0, 1.0);
        SafetyShield s_nar(cfg_nar);
        ASSERT_TRUE(s_nar.UpdateDynamicLimits(dyn_nar));
        ASSERT_TRUE(s_nar.UpdateV2Policy(pol));
        auto in_hi = MakeCleanInputV2({0.0, 0, 0, 0, 0, 0}, {0.40, 0, 0, 0, 0, 0}, {}, 0u);
        in_hi.base.target_q[0] = 0.000410;  // violates upper Omega while low=0.390 violates lower Omega
        const auto v_hi = s_nar.Verify(in_hi, &diag);
        ASSERT_EQ(v_hi.verdict, Verdict::CLAMP);
        EXPECT_EQ(diag.reason, SafetyV2Reason::BRAKING_ENVELOPE);
        VerifyStrictV2Invariants(cfg_nar, dyn_nar, pol, in_hi, v_hi, diag);

        auto in_lo2 = in_hi;
        in_lo2.base.target_q[0] = 0.000390;  // violates lower Omega while high=0.410 violates upper Omega
        const auto v_lo2 = s_nar.Verify(in_lo2, &diag);
        ASSERT_EQ(v_lo2.verdict, Verdict::CLAMP);
        EXPECT_EQ(diag.reason, SafetyV2Reason::BRAKING_ENVELOPE);
        VerifyStrictV2Invariants(cfg_nar, dyn_nar, pol, in_lo2, v_lo2, diag);
    }
}

TEST(SafetyShieldV2Unit, WorkspaceZonesIndependentOfGeometryFlagsAndAlwaysReject) {
    // geometryEnabled(c) == FALSE (check_cartesian=check_singularity=check_process=false)!
    const auto zones_clear = MakeClearZones6r();
    const std::array<double, kMaxJ> q_pose{0.3, -0.7, 0.8, 0.4, 0.6, -0.2};
    SafetyV2PolicyPod pol{}; pol.enforce_workspace_zones = 1u;
    SafetyV2DiagnosticsPod diag{};

    // (1) kinematics_configured=false MUST fail closed even when geometryEnabled(c)==false!
    {
        auto cfg_nokin = Make6rConfig(Strictness::SOFT_CLAMP, false);
        cfg_nokin.kinematics_configured = false;
        SafetyShield s(cfg_nokin);
        EXPECT_FALSE(s.UpdateWorkspaceZones(zones_clear));
        ASSERT_TRUE(s.UpdateV2Policy(pol));
        const auto v = s.Verify(MakeCleanInputV2(q_pose), &diag);
        EXPECT_EQ(v.verdict, Verdict::REJECT);
        EXPECT_EQ(v.primary_violation, ViolationCode::INVALID_CONFIG);
        EXPECT_EQ(diag.reason, SafetyV2Reason::INVALID_WORKSPACE_ZONES);
    }

    // (2) 6R DH Cartesian INSIDE_STOP & Axis OUTSIDE_STOP ALWAYS REJECT under ALL 3 Strictness modes!
    for (auto mode : {Strictness::SOFT_CLAMP, Strictness::MIXED, Strictness::HARD_REJECT}) {
        const auto cfg = Make6rConfig(mode, false);  // geometryEnabled == false!
        SafetyShield s(cfg);
        ASSERT_TRUE(s.UpdateWorkspaceZones(zones_clear));
        ASSERT_TRUE(s.UpdateV2Policy(pol));
        const auto v_ok = s.Verify(MakeCleanInputV2(q_pose), &diag);
        EXPECT_EQ(v_ok.verdict, Verdict::ACCEPT);
        EXPECT_EQ(diag.v2_checks_executed, kV2CheckZonesBit);
        EXPECT_EQ(diag.active_zones_checked, 3u);
        EXPECT_GT(diag.zone_signed_margin, 0.0);

        // Make Cartesian INSIDE_STOP cover the entire cell -> CARTESIAN_LIMIT / CARTESIAN_ZONE!
        auto z_cart = zones_clear;
        z_cart.cartesian[0] = {42u, ZoneMode::INSIDE_STOP, true, {}, {0, 0, 0}, {0, 0, 0}, {-2000, -2000, -2000}, {2000, 2000, 2000}};
        ASSERT_TRUE(s.UpdateWorkspaceZones(z_cart));
        const auto v_c = s.Verify(MakeCleanInputV2(q_pose), &diag);
        EXPECT_EQ(v_c.verdict, Verdict::REJECT);
        EXPECT_EQ(v_c.primary_violation, ViolationCode::CARTESIAN_LIMIT);
        EXPECT_EQ(diag.reason, SafetyV2Reason::CARTESIAN_ZONE);
        EXPECT_EQ(diag.violated_zone_id, 42u);

        // Make Axis OUTSIDE_STOP tighten joint 0 to [-0.1, 0.1] while q_pose[0] = 0.3 -> JOINT_POS_LIMIT / AXIS_ZONE!
        auto z_ax = zones_clear;
        z_ax.axis[0].id = 55u; z_ax.axis[0].min_rad[0] = -0.1; z_ax.axis[0].max_rad[0] = 0.1;
        ASSERT_TRUE(s.UpdateWorkspaceZones(z_ax));
        const auto v_a = s.Verify(MakeCleanInputV2(q_pose), &diag);
        EXPECT_EQ(v_a.verdict, Verdict::REJECT);
        EXPECT_EQ(v_a.primary_violation, ViolationCode::JOINT_POS_LIMIT);
        EXPECT_EQ(diag.reason, SafetyV2Reason::AXIS_ZONE);
        EXPECT_EQ(diag.violated_zone_id, 55u);
        EXPECT_EQ(diag.worst_joint_index, 0);
    }

    // (3) 5-DOF PPPRR URDF (prismatic SI m + revolute rad) independent of geometryEnabled(c):
    const auto ppprr = MakePpprr5Chain();
    const auto sc5 = MakePpprr5Config(ppprr, Strictness::SOFT_CLAMP, false);
    const auto m5 = BuildSafetyKinematicsModel(ppprr);
    SafetyShield s5(sc5, m5);
    WorkspaceZoneSetPod z5{};
    z5.cartesian_count = 1u;
    z5.cartesian[0] = {7u, ZoneMode::INSIDE_STOP, true, {}, {0, 0, 0}, {0, 0, 0}, {450, 250, -400}, {550, 350, -250}};
    z5.axis_count = 1u;
    z5.axis[0] = {8u, ZoneMode::OUTSIDE_STOP, 0x0001u, {}, {-0.2, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0}, {2.0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0}};
    ASSERT_TRUE(s5.UpdateWorkspaceZones(z5));
    ASSERT_TRUE(s5.UpdateV2Policy(pol));
    // Clear pose X=1.0 m:
    EXPECT_EQ(s5.Verify(MakeCleanInputV2({1.0, 0.3, -0.1, 0, 0}), &diag).verdict, Verdict::ACCEPT);
    // Keep-out box hit at X=0.5 m (TCP = 500, 300, -320):
    const auto v5c = s5.Verify(MakeCleanInputV2({0.5, 0.3, -0.1, 0, 0}), &diag);
    EXPECT_EQ(v5c.verdict, Verdict::REJECT);
    EXPECT_EQ(v5c.primary_violation, ViolationCode::CARTESIAN_LIMIT);
    EXPECT_EQ(diag.reason, SafetyV2Reason::CARTESIAN_ZONE);
    EXPECT_EQ(diag.violated_zone_id, 7u);
    // Prismatic axis zone violation at X=2.5 m:
    const auto v5a = s5.Verify(MakeCleanInputV2({2.5, 0.3, -0.1, 0, 0}), &diag);
    EXPECT_EQ(v5a.verdict, Verdict::REJECT);
    EXPECT_EQ(v5a.primary_violation, ViolationCode::JOINT_POS_LIMIT);
    EXPECT_EQ(diag.reason, SafetyV2Reason::AXIS_ZONE);
    EXPECT_EQ(diag.violated_zone_id, 8u);

    // (4) ZONE_EVAL_ERROR when |q| > 1e4 fails WorkspaceZoneMonitor input range check:
    auto cfg_wide = Make6rConfig(Strictness::SOFT_CLAMP, false);
    cfg_wide.q_min[0] = -20000.0; cfg_wide.q_max[0] = 20000.0;
    SafetyShield s_wide(cfg_wide);
    ASSERT_TRUE(s_wide.UpdateWorkspaceZones(zones_clear));
    ASSERT_TRUE(s_wide.UpdateV2Policy(pol));
    const auto v_ze = s_wide.Verify(MakeCleanInputV2({15000.0, 0, 0, 0, 0, 0}), &diag);
    EXPECT_EQ(v_ze.verdict, Verdict::REJECT);
    EXPECT_EQ(v_ze.primary_violation, ViolationCode::INVALID_INPUT);
    EXPECT_EQ(diag.reason, SafetyV2Reason::ZONE_EVAL_ERROR);

    // (5) V2 jerk CLAMP followed by v1 CARTESIAN_LIMIT REJECT must clear diag.reason to NONE (no stale JERK_LIMIT):
    {
        auto cfg_box = Make6rConfig(Strictness::MIXED, true);
        cfg_box.workspace_x_min = -1.0; cfg_box.workspace_x_max = 1.0;  // impossible tiny box -> v1 CARTESIAN_LIMIT
        SafetyShield s_box(cfg_box);
        ASSERT_TRUE(s_box.UpdateDynamicLimits(MakeDynLimits(cfg_box, 60.0, 1.0)));
        SafetyV2PolicyPod pol_j{}; pol_j.enforce_jerk = 1u;
        ASSERT_TRUE(s_box.UpdateV2Policy(pol_j));
        auto in_jb = MakeCleanInputV2(q_pose, {}, {}, 1u);
        in_jb.base.target_q[0] = q_pose[0] + 1.0e-5;  // v=0.01, a=10, j=10000 > 60 -> v2 JERK CLAMP on joint 0
        const auto v_jb = s_box.Verify(in_jb, &diag);
        EXPECT_EQ(v_jb.verdict, Verdict::REJECT);
        EXPECT_EQ(v_jb.primary_violation, ViolationCode::CARTESIAN_LIMIT);
        EXPECT_EQ(diag.reason, SafetyV2Reason::NONE);
        EXPECT_EQ(diag.worst_joint_index, -1);
        EXPECT_NE(diag.jerk_violated_mask & 1u, 0u);
    }
}

TEST(SafetyShieldV2Unit, RtCycleV2SecantAccelerationTrackingHoldReplayAndClearOnFaults) {
    const auto cfg = Make6rConfig(Strictness::MIXED, false);
    const auto dyn = MakeDynLimits(cfg, 60.0, 1.0);
    const auto zones = MakeClearZones6r();
    SafetyV2PolicyPod pol{1u, 1u, 1u, {}};

    // (1) Stationary start auto-supplies current_qdd={0}, updates on published SETPOINT when fb_seq advances.
    {
        RtCycle cyc(cfg);
        ASSERT_TRUE(cyc.UpdateDynamicLimits(dyn));
        ASSERT_TRUE(cyc.UpdateWorkspaceZones(zones));
        ASSERT_TRUE(cyc.UpdateV2Policy(pol));
        EXPECT_FALSE(cyc.HasAppliedAcceleration());

        uint64_t now = 10000000ULL;
        std::array<double, kMaxJ> q{}, qd{};
        // Tick 1: stationary start with pure jerk violation (dq=1e-6 -> v=1e-3 <= 2, a=1 <= 10, j=1000 > 60).
        auto cmd = MakeRtCmd(1u, now, {1.0e-6, 0, 0, 0, 0, 0});
        auto prep = cyc.Prepare(cmd, MakeRtFb(1u, now, q, qd), now);
        ASSERT_TRUE(prep.publish);
        EXPECT_EQ(prep.command.opcode, RT_OP_SETPOINT);
        EXPECT_EQ(prep.safety.verdict, RT_VERDICT_CLAMP);
        EXPECT_EQ(prep.safety.violation_code, RT_V_ACCELERATION);
        EXPECT_EQ(cyc.GetLastV2Diagnostics().reason, SafetyV2Reason::JERK_LIMIT);
        EXPECT_TRUE(cyc.HasAppliedAcceleration());
        const double a_tick1 = cyc.GetLastAppliedAcceleration()[0];
        EXPECT_NEAR(a_tick1, 0.06, 1e-8);

        // Tick 2: REPLAYED fb.seq=1 (fb_seq_advanced==false) MUST NOT overwrite last_applied_qdd_!
        now += 1000000ULL;
        cmd = MakeRtCmd(2u, now, {0.01, 0, 0, 0, 0, 0});
        prep = cyc.Prepare(cmd, MakeRtFb(1u, now - 1000000ULL, q, qd), now);
        ASSERT_TRUE(prep.publish);
        EXPECT_DOUBLE_EQ(cyc.GetLastAppliedAcceleration()[0], a_tick1);

        // Tick 3: fb.seq=2 advances with robot moving at qd = prep.command.qd; valid RT_OP_HOLD decelerates smoothly!
        q[0] = prep.command.q[0]; qd[0] = prep.command.qd[0];
        now += 1000000ULL;
        cmd = MakeRtCmd(3u, now, {}, {}, RT_OP_HOLD);
        prep = cyc.Prepare(cmd, MakeRtFb(2u, now, q, qd), now);
        ASSERT_TRUE(prep.publish);
        EXPECT_EQ(prep.command.opcode, RT_OP_SETPOINT);  // decelerating HOLD is a setpoint!
        EXPECT_TRUE(cyc.HasAppliedAcceleration());
        EXPECT_LT(cyc.GetLastAppliedAcceleration()[0], a_tick1);  // updated during decelerating HOLD!

        // Tick 4: STALE_COMMAND clears have_applied_qdd_ = false & does not leak stale v2 reason!
        now += 1000000ULL;
        cmd = MakeRtCmd(3u, now, q, qd);  // duplicate cmd.seq -> STALE_COMMAND
        prep = cyc.Prepare(cmd, MakeRtFb(3u, now, q, qd), now);
        EXPECT_FALSE(prep.publish);
        EXPECT_EQ(prep.safety.violation_code, RT_V_STALE_COMMAND);
        EXPECT_FALSE(cyc.HasAppliedAcceleration());
        EXPECT_EQ(cyc.GetLastV2Diagnostics().reason, SafetyV2Reason::NONE);

        // Tick 5: Still moving (qd[0] > 0) without SetInitialAcceleration -> fail closed MISSING_CURRENT_QDD!
        now += 1000000ULL;
        cmd = MakeRtCmd(4u, now, q, qd);
        prep = cyc.Prepare(cmd, MakeRtFb(4u, now, q, qd), now);
        EXPECT_EQ(prep.safety.verdict, RT_VERDICT_REJECT);
        EXPECT_EQ(prep.safety.violation_code, RT_V_INVALID_INPUT);
        EXPECT_EQ(cyc.GetLastV2Diagnostics().reason, SafetyV2Reason::MISSING_CURRENT_QDD);
        EXPECT_FALSE(cyc.HasAppliedAcceleration());
    }

    // (2) Moving start without SetInitialAcceleration fails closed; with valid SetInitialAcceleration succeeds;
    //     invalid SetInitialAcceleration clears tracking fail-closed!
    {
        RtCycle cyc(cfg);
        ASSERT_TRUE(cyc.UpdateDynamicLimits(dyn));
        ASSERT_TRUE(cyc.UpdateWorkspaceZones(zones));
        ASSERT_TRUE(cyc.UpdateV2Policy(pol));
        const uint64_t now = 20000000ULL;
        const std::array<double, kMaxJ> q{0.1, 0, 0, 0, 0, 0}, qd{0.2, 0, 0, 0, 0, 0};
        auto prep = cyc.Prepare(MakeRtCmd(1u, now, {0.1002, 0, 0, 0, 0, 0}, qd), MakeRtFb(1u, now, q, qd), now);
        EXPECT_EQ(prep.safety.verdict, RT_VERDICT_REJECT);
        EXPECT_EQ(cyc.GetLastV2Diagnostics().reason, SafetyV2Reason::MISSING_CURRENT_QDD);

        EXPECT_FALSE(cyc.SetInitialAcceleration({std::numeric_limits<double>::quiet_NaN()}));
        EXPECT_FALSE(cyc.HasAppliedAcceleration());
        EXPECT_FALSE(cyc.SetInitialAcceleration({0, 0, 0, 0, 0, 0, 0.1}));  // non-zero inactive tail!
        EXPECT_FALSE(cyc.HasAppliedAcceleration());

        ASSERT_TRUE(cyc.SetInitialAcceleration({0.0, 0, 0, 0, 0, 0}));
        EXPECT_TRUE(cyc.HasAppliedAcceleration());
        prep = cyc.Prepare(MakeRtCmd(2u, now + 1000000ULL, {0.1002, 0, 0, 0, 0, 0}, qd),
                           MakeRtFb(2u, now + 1000000ULL, q, qd), now + 1000000ULL);
        EXPECT_EQ(prep.safety.verdict, RT_VERDICT_ACCEPT);
        EXPECT_TRUE(cyc.HasAppliedAcceleration());

        // Clear on STALE_FEEDBACK, INVALID_ABI, and E_STOP REJECT:
        prep = cyc.Prepare(MakeRtCmd(3u, now + 2000000ULL, q), MakeRtFb(3u, now - 10000000ULL, q), now + 2000000ULL);
        EXPECT_EQ(prep.safety.violation_code, RT_V_STALE_FEEDBACK);
        EXPECT_FALSE(cyc.HasAppliedAcceleration());

        ASSERT_TRUE(cyc.SetInitialAcceleration({}));
        auto bad_fb = MakeRtFb(4u, now + 3000000ULL, q); bad_fb.header.magic = 0u;
        prep = cyc.Prepare(MakeRtCmd(4u, now + 3000000ULL, q), bad_fb, now + 3000000ULL);
        EXPECT_EQ(prep.safety.violation_code, RT_V_INVALID_ABI);
        EXPECT_FALSE(cyc.HasAppliedAcceleration());

        ASSERT_TRUE(cyc.SetInitialAcceleration({}));
        prep = cyc.Prepare(MakeRtCmd(5u, now + 4000000ULL, q),
                           MakeRtFb(5u, now + 4000000ULL, q, {}, RT_STATUS_ESTOP), now + 4000000ULL);
        EXPECT_EQ(prep.safety.violation_code, RT_V_ESTOP);
        EXPECT_FALSE(cyc.HasAppliedAcceleration());

        // Moving with !have_applied_qdd_ + enforce_jerk=1: malformed INVALID_ABI and STALE_COMMAND
        // MUST NOT be masked by MISSING_CURRENT_QDD, while E_STOP still beats both!
        auto bad_cmd = MakeRtCmd(6u, now + 5000000ULL, q, qd);
        bad_cmd.header.magic = 0u;
        prep = cyc.Prepare(bad_cmd, MakeRtFb(6u, now + 5000000ULL, q, qd), now + 5000000ULL);
        EXPECT_EQ(prep.safety.verdict, RT_VERDICT_REJECT);
        EXPECT_EQ(prep.safety.violation_code, RT_V_INVALID_ABI);
        EXPECT_EQ(cyc.GetLastV2Diagnostics().reason, SafetyV2Reason::NONE);
        EXPECT_FALSE(cyc.HasAppliedAcceleration());

        prep = cyc.Prepare(bad_cmd, MakeRtFb(7u, now + 6000000ULL, q, qd, RT_STATUS_ESTOP), now + 6000000ULL);
        EXPECT_EQ(prep.safety.violation_code, RT_V_ESTOP);

        prep = cyc.Prepare(MakeRtCmd(2u, now + 7000000ULL, q, qd),  // duplicate seq (last accepted seq was 2)
                           MakeRtFb(8u, now + 7000000ULL, q, qd), now + 7000000ULL);
        EXPECT_FALSE(prep.publish);
        EXPECT_EQ(prep.safety.violation_code, RT_V_STALE_COMMAND);
        EXPECT_EQ(cyc.GetLastV2Diagnostics().reason, SafetyV2Reason::NONE);

        prep = cyc.Prepare(MakeRtCmd(9u, now, q, qd),  // expired cmd.ts_ns
                           MakeRtFb(9u, now + 8000000ULL, q, qd), now + 8000000ULL);
        EXPECT_FALSE(prep.publish);
        EXPECT_EQ(prep.safety.violation_code, RT_V_STALE_COMMAND);
        EXPECT_EQ(cyc.GetLastV2Diagnostics().reason, SafetyV2Reason::NONE);
    }
}

// ============================================================================
// GROUP 2: PROPERTY (>= 10k), 4-OVERLOAD 0-HEAP TRAP, & CLOSED-LOOP INTEGRATION
// ============================================================================

TEST(SafetyShieldV2Property, TenThousandRandomInvariantsAndDeterminism) {
    const auto cfg_mix = Make6rConfig(Strictness::MIXED, false);
    const auto cfg_soft = Make6rConfig(Strictness::SOFT_CLAMP, false);
    const auto cfg_hard = Make6rConfig(Strictness::HARD_REJECT, false);
    const auto dyn = MakeDynLimits(cfg_mix, 60.0, 1.1);
    const auto zones = MakeClearZones6r();
    const SafetyV2PolicyPod pol{1u, 1u, 1u, {}};

    SafetyShield s_mix(cfg_mix), s_soft(cfg_soft), s_hard(cfg_hard);
    for (auto* sp : {&s_mix, &s_soft, &s_hard}) {
        ASSERT_TRUE(sp->UpdateDynamicLimits(dyn));
        ASSERT_TRUE(sp->UpdateWorkspaceZones(zones));
        ASSERT_TRUE(sp->UpdateV2Policy(pol));
    }

    XorShift64 rng{};
    int n_accept = 0, n_clamp = 0, n_reject = 0, n_omega_clamp = 0, n_jerk_clamp = 0;
    for (int it = 0; it < 10500; ++it) {
        const int mode_sel = it % 3;
        const int bucket = (it / 3) % 3;  // 0: smooth nominal, 1: near-Omega boundary, 2: wild adversarial
        const SafetyConfig& cfg = (mode_sel == 0) ? cfg_mix : ((mode_sel == 1) ? cfg_soft : cfg_hard);
        const SafetyShield& shield = (mode_sel == 0) ? s_mix : ((mode_sel == 1) ? s_soft : s_hard);

        SafetyInputV2 in = MakeCleanInputV2();
        for (int j = 0; j < 6; ++j) {
            const auto u = static_cast<std::size_t>(j);
            if (bucket == 0) {
                // Smooth nominal within jerk & Omega -> exercises ACCEPT + fine ULP boundary.
                in.base.current_q[u] = rng.Uniform(-1.2, 1.2);
                in.base.current_qd[u] = rng.Uniform(-0.8, 0.8);
                in.current_qdd[u] = rng.Uniform(-4.0, 4.0);
                const double v_nom = in.base.current_qd[u] + in.current_qdd[u] * 0.001 + rng.Uniform(-4.0e-5, 4.0e-5);
                in.base.target_q[u] = in.base.current_q[u] + v_nom * 0.001;
                in.base.target_qd[u] = v_nom;
            } else if (bucket == 1) {
                // Near-boundary Omega regime: place q0 right around the exact stopping boundary so Illinois actively solves!
                if (j == 0) {
                    const double sgn = (it & 1) ? 1.0 : -1.0;
                    const double v0_j = sgn * rng.Uniform(0.55, 1.15);
                    const double a0_j = -sgn * rng.Uniform(1.0, 9.0);
                    JerkStoppingEnvelopePod env_ref{};
                    ASSERT_TRUE(ComputeJerkLimitedStoppingEnvelope(v0_j, a0_j, cfg.qdd_max[0], dyn.j_max[0], dyn.braking_margin_scale, env_ref));
                    const double d_ref = (sgn > 0.0) ? env_ref.max_delta_q : -env_ref.min_delta_q;
                    // Offset slightly inside/outside the 1-tick jerk-window Omega boundary:
                    in.base.current_q[u] = std::clamp(sgn * (2.5 - d_ref + rng.Uniform(-0.0012, 0.0004)), -2.499, 2.499);
                    in.base.current_qd[u] = v0_j;
                    in.current_qdd[u] = a0_j;
                    const double a_try = a0_j + sgn * rng.Uniform(0.01, 0.058);  // within j_max, pushes past Omega!
                    const double v_want = v0_j + a_try * 0.001;
                    in.base.target_q[u] = in.base.current_q[u] + v_want * 0.001;
                    in.base.target_qd[u] = v_want;
                } else {
                    in.base.current_q[u] = rng.Uniform(-1.0, 1.0);
                    in.base.current_qd[u] = rng.Uniform(-0.5, 0.5);
                    in.current_qdd[u] = rng.Uniform(-2.0, 2.0);
                    const double v_nom = in.base.current_qd[u] + in.current_qdd[u] * 0.001;
                    in.base.target_q[u] = in.base.current_q[u] + v_nom * 0.001;
                    in.base.target_qd[u] = v_nom;
                }
            } else {
                // Wild adversarial multi-joint perturbations.
                const bool near_edge = ((it + j) % 4 == 0);
                in.base.current_q[u] = near_edge ? ((it & 1) ? rng.Uniform(2.25, 2.495) : rng.Uniform(-2.495, -2.25))
                                                 : rng.Uniform(-2.2, 2.2);
                in.base.current_qd[u] = rng.Uniform(-1.6, 1.6);
                in.current_qdd[u] = rng.Uniform(-9.5, 9.5);
                const double v_want = in.base.current_qd[u] + rng.Uniform(-0.04, 0.04);
                in.base.target_q[u] = in.base.current_q[u] + v_want * 0.001;
                in.base.target_qd[u] = v_want;
            }
        }
        SafetyV2DiagnosticsPod d1{}, d2{};
        const auto v1 = shield.Verify(in, &d1);
        const auto v2 = shield.Verify(in, &d2);
        ASSERT_EQ(v1.verdict, v2.verdict);
        ASSERT_EQ(v1.primary_violation, v2.primary_violation);
        ASSERT_EQ(v1.clamped_q, v2.clamped_q);
        ASSERT_EQ(v1.clamped_qd, v2.clamped_qd);
        ASSERT_EQ(d1.clamped_qdd, d2.clamped_qdd);
        ASSERT_EQ(d1.reason, d2.reason);
        if (cfg.strictness == Strictness::HARD_REJECT) EXPECT_NE(v1.verdict, Verdict::CLAMP);

        VerifyStrictV2Invariants(cfg, dyn, pol, in, v1, d1);
        if (v1.verdict != Verdict::REJECT) {
            EXPECT_EQ(EvaluateWorkspaceZones(cfg, zones, v1.clamped_q).verdict, ZoneVerdict::CLEAR);
        }
        if (v1.verdict == Verdict::ACCEPT) ++n_accept;
        else if (v1.verdict == Verdict::CLAMP) {
            ++n_clamp;
            if (d1.jerk_violated_mask != 0u) ++n_jerk_clamp;
            if (d1.omega_violated_mask != 0u) ++n_omega_clamp;
        } else {
            ++n_reject;
        }
    }
    EXPECT_GT(n_accept, 50);
    EXPECT_GT(n_clamp, 1000);
    EXPECT_GT(n_reject, 500);
    EXPECT_GT(n_jerk_clamp, 500);
    EXPECT_GT(n_omega_clamp, 50);
}

TEST(SafetyShieldV2Property, ZeroHeapFourOverloadTrapAndClosedLoopRuckigFdccRtCycle) {
    // Sanity check: prove the 4-overload heap trap actually catches allocations!
    {
        HeapGuard hg;
        int* p1 = new int(1);
        int* p2 = new int[4];
        AlignedProbe64* p3 = new AlignedProbe64{};
        AlignedProbe64* p4 = new AlignedProbe64[2]{};
        EXPECT_GE(hg.Count(), 4u);
        delete p1; delete[] p2; delete p3; delete[] p4;
    }

    const auto cfg = Make6rConfig(Strictness::MIXED, false);
    const auto dyn = MakeDynLimits(cfg, 60.0, 1.1);
    const auto zones = MakeClearZones6r();
    const SafetyV2PolicyPod pol{1u, 1u, 1u, {}};

    // 0-heap proof across SafetyShield v2 (all paths) + RtCycle v2 + VlaRuckigAdapter + FdccAdmittance!
    // Planner uses 90% of Shield j_max (matching JointPtp6 0.99 margin) so bang-bang float64 ULP never trips Shield.
    const auto dyn_plan = MakeDynLimits(cfg, 54.0, 1.1);
    SafetyShield shield(cfg);
    RtCycle cyc(cfg);
    VlaRuckigAdapter ruckig;
    FdccAdmittance fdcc;
    FdccConfigPod fcfg{}; fcfg.rollback_resets_deviation = 1u; fcfg.lpf_cutoff_hz = 30.0;
    const std::array<double, kMaxJ> q_init{0.2, -0.3, 0.4, 0.1, 0.5, -0.2};
    ASSERT_EQ(ruckig.Configure(cfg, dyn_plan, q_init), VlaRuckigStatus::OK);
    ASSERT_EQ(fdcc.Configure(cfg, fcfg, q_init), FdccStatus::OK);

    struct LoopBridge {
        VlaRuckigAdapter* rk;
        FdccAdmittance* fd;
        double dt;
        int clamp_rollbacks = 0;
        int hard_rollbacks = 0;
        std::array<double, kMaxJ> last_sync_qdd{};
    } bridge{&ruckig, &fdcc, 0.001, 0, 0, {}};

    auto rb_hook = [](void* ctx, const RtRollbackEventPod& ev) noexcept {
        auto* b = static_cast<LoopBridge*>(ctx);
        if (ev.publish != 0u && ev.hard_halt == 0u) {
            ++b->clamp_rollbacks;
            std::array<double, kMaxJ> clamped_qdd{};
            for (int i = 0; i < static_cast<int>(ev.num_joints) && i < kMaxJ; ++i) {
                const auto u = static_cast<std::size_t>(i);
                clamped_qdd[u] = (ev.clamped_qd[u] - ev.ref_qd[u]) / b->dt;
            }
            b->last_sync_qdd = clamped_qdd;
            (void)b->rk->SyncFromFeedback(ev.clamped_q, ev.clamped_qd, clamped_qdd);
            b->fd->Rollback(ev.clamped_q, ev.clamped_qd, ev.fb_valid, 0u);
        } else {
            ++b->hard_rollbacks;
            (void)b->rk->SyncFromFeedback(ev.ref_q, ev.ref_qd, {});
            b->fd->Rollback(ev.ref_q, ev.ref_qd, ev.fb_valid, 1u);
        }
    };
    ASSERT_TRUE(cyc.RegisterRollbackHook(rb_hook, &bridge));

    VlaChunkPacketV1 pkt{};
    pkt.meta.header = {VLA_MAGIC_V1, VLA_ABI_VERSION_V1, static_cast<uint32_t>(sizeof(pkt)), 0u};
    pkt.meta.session_epoch = 1ULL; pkt.meta.chunk_id = 1ULL;
    pkt.meta.t_obs_ns = 100000000ULL; pkt.meta.t_publish_ns = 100000000ULL;
    pkt.meta.lease_expiry_ns = 400000000ULL; pkt.meta.action_dt_ns = 20000000u;
    pkt.meta.horizon = 8u; pkt.meta.execute_horizon_s = 4u; pkt.meta.est_delay_d = 1u;
    pkt.meta.active_joints = 6u; pkt.meta.coord_mode = VLA_COORD_JOINT_POS; pkt.meta.authority_pct = 20u;
    for (uint16_t k = 0; k < 8u; ++k) {
        for (int j = 0; j < 6; ++j) {
            pkt.wp[k].q[j] = q_init[static_cast<std::size_t>(j)] + ((j == 0) ? 0.015 * static_cast<double>(k) : 0.002 * static_cast<double>(k));
        }
    }

    std::array<double, kMaxJ> cur_q = q_init, cur_qd{};
    uint64_t now = 100000000ULL;
    uint32_t seq = 0u;
    int saw_accept = 0, saw_clamp = 0;

    {
        HeapGuard hg;
        ASSERT_TRUE(shield.UpdateDynamicLimits(dyn));
        ASSERT_TRUE(shield.UpdateWorkspaceZones(zones));
        ASSERT_TRUE(shield.UpdateV2Policy(pol));
        ASSERT_TRUE(cyc.UpdateDynamicLimits(dyn));
        ASSERT_TRUE(cyc.UpdateWorkspaceZones(zones));
        ASSERT_TRUE(cyc.UpdateV2Policy(pol));

        // Direct SafetyShield v2 0-heap calls (ACCEPT, JERK CLAMP, OMEGA CLAMP, ZONE REJECT):
        SafetyV2DiagnosticsPod diag{};
        EXPECT_EQ(shield.Verify(MakeCleanInputV2(q_init), &diag).verdict, Verdict::ACCEPT);
        auto in_j = MakeCleanInputV2(q_init); in_j.base.target_q[0] += 0.005;
        EXPECT_EQ(shield.Verify(in_j, &diag).verdict, Verdict::CLAMP);
        auto in_om = MakeCleanInputV2({2.40, 0, 0, 0, 0, 0}, {0.80, 0, 0, 0, 0, 0});
        in_om.base.target_q[0] = 2.400805;
        auto pol_om = pol; pol_om.enforce_jerk = 0u;
        ASSERT_TRUE(shield.UpdateV2Policy(pol_om));
        EXPECT_EQ(shield.Verify(in_om, &diag).verdict, Verdict::CLAMP);

        // Closed-loop 1 kHz: 60 ticks tracking + injected step perturbation at tick 30 triggering CLAMP & rollback sync,
        // then STOP 2 all the way to STOP2_STANDSTILL!
        bool reached_standstill = false;
        for (int tick = 0; tick < 800 && !reached_standstill; ++tick) {
            now += 1000000ULL; ++seq;
            VlaRuckigStepOutputPod rk_out{};
            const auto rk_st = (tick < 60) ? ruckig.StepFromChunk(pkt, now, rk_out) : ruckig.StepStop2(rk_out);
            ASSERT_TRUE(rk_st == VlaRuckigStatus::OK || rk_st == VlaRuckigStatus::STOP2_ACTIVE ||
                        rk_st == VlaRuckigStatus::STOP2_STANDSTILL);
            if (tick >= 60 && rk_st == VlaRuckigStatus::STOP2_STANDSTILL) reached_standstill = true;

            FtWrenchFeedbackV1 ft{};
            ft.header = {FT_MAGIC_V1, VLA_ABI_VERSION_V1, sizeof(ft), 0u};
            ft.seq = seq; ft.ts_ns = now; ft.status_flags = FT_STATUS_VALID;
            ft.wrench_sensor_n_nm[2] = (tick < 60) ? 15.0 : 0.0;
            ft.wrench_tcp_comp_n_nm[2] = (tick < 60) ? 15.0 : 0.0;
            FdccJointInputPod jin{}; jin.q_nom = rk_out.q; jin.qd_nom = rk_out.qd;
            jin.jac_raw_6x11[22] = 400.0; jin.force_axis_mask = 0x04u;
            FdccJointOutputPod jout{};
            ASSERT_EQ(fdcc.StepJoint(jin, ft, now, jout), FdccStatus::OK);

            auto cmd_q = jout.q_virt, cmd_qd = jout.qd_virt;
            if (tick == 30) cmd_q[0] += 0.008;  // inject disturbance forcing SafetyShield v2 CLAMP!
            const auto prep = cyc.Prepare(MakeRtCmd(seq, now, cmd_q, cmd_qd),
                                          MakeRtFb(seq, now, cur_q, cur_qd), now);
            ASSERT_TRUE(prep.publish);
            ASSERT_NE(prep.safety.verdict, RT_VERDICT_REJECT) << "tick=" << tick << " reason=" << ToString(cyc.GetLastV2Diagnostics().reason);
            if (prep.safety.verdict == RT_VERDICT_ACCEPT) ++saw_accept;
            else if (prep.safety.verdict == RT_VERDICT_CLAMP) ++saw_clamp;

            for (int j = 0; j < 6; ++j) {
                const auto u = static_cast<std::size_t>(j);
                EXPECT_GE(prep.command.q[j], cfg.q_min[u]);
                EXPECT_LE(prep.command.q[j], cfg.q_max[u]);
                cur_q[u] = prep.command.q[j];
                cur_qd[u] = prep.command.qd[j];
            }
        }
        EXPECT_TRUE(reached_standstill);
        EXPECT_EQ(hg.Count(), 0u);
    }
    EXPECT_GT(saw_accept, 10);
    EXPECT_GE(saw_clamp, 1);
    EXPECT_GE(bridge.clamp_rollbacks, 1);
    EXPECT_EQ(bridge.hard_rollbacks, 0);
    EXPECT_TRUE(cyc.HasAppliedAcceleration());
}

// ============================================================================
// GROUP 3: FUZZ TESTS (>= 10,500 ADVERSARIAL BIT-PATTERNS & MUTATED CONFIGS)
// ============================================================================

TEST(SafetyShieldV2Fuzz, TenThousandAdversarialBitPatternsAndConfigMutationsFailClosed) {
    const auto base_cfg = Make6rConfig(Strictness::MIXED, false);
    const auto base_dyn = MakeDynLimits(base_cfg, 80.0, 1.05);
    const auto base_zones = MakeClearZones6r();
    SafetyShield shield(base_cfg);
    ASSERT_TRUE(shield.UpdateDynamicLimits(base_dyn));
    ASSERT_TRUE(shield.UpdateWorkspaceZones(base_zones));
    ASSERT_TRUE(shield.UpdateV2Policy({1u, 1u, 1u, {}}));

    XorShift64 rng{0xF0225636553541ULL};
    for (int it = 0; it < 10500; ++it) {
        SafetyInputV2 in{};
        in.base.estop_active = ((it % 37) == 0);
        in.base.servo_fault = ((it % 41) == 0);
        in.base.collision_detected = ((it % 43) == 0);
        in.base.timestamp_ns = (it % 7 == 0) ? rng.Next() : 10000000ULL;
        in.base.last_feedback_ns = (it % 11 == 0) ? rng.Next() : 10000000ULL;
        in.base.command_ts_ns = (it % 13 == 0) ? rng.Next() : 10000000ULL;
        in.has_current_qdd = static_cast<uint8_t>((it % 19 == 0) ? (rng.Next() & 0xFFu) : 1u);
        if (it % 29 == 0) in.reserved[it % 7] = static_cast<uint8_t>(rng.Next() & 0xFFu);

        bool injected_nonfinite = false;
        for (int j = 0; j < kMaxJ; ++j) {
            const auto u = static_cast<std::size_t>(j);
            if (it % 3 == 0) {
                const uint64_t b1 = rng.Next(), b2 = rng.Next(), b3 = rng.Next(), b4 = rng.Next(), b5 = rng.Next();
                std::memcpy(&in.base.target_q[u], &b1, sizeof(double));
                std::memcpy(&in.base.target_qd[u], &b2, sizeof(double));
                std::memcpy(&in.base.current_q[u], &b3, sizeof(double));
                std::memcpy(&in.base.current_qd[u], &b4, sizeof(double));
                std::memcpy(&in.current_qdd[u], &b5, sizeof(double));
            } else if (j < 6) {
                in.base.current_q[u] = rng.Uniform(-3.0, 3.0);
                in.base.target_q[u] = in.base.current_q[u] + rng.Uniform(-0.02, 0.02);
                in.base.current_qd[u] = rng.Uniform(-3.0, 3.0);
                in.base.target_qd[u] = rng.Uniform(-3.0, 3.0);
                in.current_qdd[u] = rng.Uniform(-20.0, 20.0);
            }
            if (!std::isfinite(in.base.target_q[u]) || !std::isfinite(in.base.target_qd[u]) ||
                !std::isfinite(in.base.current_q[u]) || !std::isfinite(in.base.current_qd[u]) ||
                !std::isfinite(in.current_qdd[u])) {
                injected_nonfinite = true;
            }
        }
        SafetyV2DiagnosticsPod diag{};
        const auto v = shield.Verify(in, &diag);
        EXPECT_TRUE(v.verdict == Verdict::ACCEPT || v.verdict == Verdict::CLAMP || v.verdict == Verdict::REJECT);
        if (injected_nonfinite) EXPECT_EQ(v.verdict, Verdict::REJECT);
        for (int j = 0; j < kMaxJ; ++j) {
            const auto u = static_cast<std::size_t>(j);
            EXPECT_TRUE(std::isfinite(v.clamped_q[u]));
            EXPECT_TRUE(std::isfinite(v.clamped_qd[u]));
            EXPECT_TRUE(std::isfinite(diag.clamped_qdd[u]));
            if (v.verdict == Verdict::REJECT) {
                EXPECT_DOUBLE_EQ(v.clamped_q[u], 0.0);
                EXPECT_DOUBLE_EQ(v.clamped_qd[u], 0.0);
                EXPECT_DOUBLE_EQ(diag.clamped_qdd[u], 0.0);
            }
        }
        EXPECT_TRUE(std::isfinite(diag.worst_stopping_margin));
        EXPECT_TRUE(std::isfinite(diag.zone_signed_margin));
    }
}

// ============================================================================
// GROUP 4: TIMING BENCHMARKS (v1 ACCEPT, v2 ACCEPT, v2 CLAMP, RtCycle v2)
// ============================================================================

TEST(SafetyShieldV2Timing, V1AcceptV2AcceptV2ClampAndRtCycleV2UnderBudget) {
    const auto cfg_v1 = Make6rConfig(Strictness::MIXED, true);
    const auto cfg_v2 = Make6rConfig(Strictness::MIXED, false);
    const auto dyn = MakeDynLimits(cfg_v2, 60.0, 1.1);
    const auto zones = MakeClearZones6r();
    const SafetyV2PolicyPod pol_all{1u, 1u, 1u, {}};

    SafetyShield s_v1(cfg_v1);
    SafetyShield s_v2(cfg_v2);
    ASSERT_TRUE(s_v2.UpdateDynamicLimits(dyn));
    ASSERT_TRUE(s_v2.UpdateWorkspaceZones(zones));
    ASSERT_TRUE(s_v2.UpdateV2Policy(pol_all));

    RtCycle cyc_v2(cfg_v2);
    ASSERT_TRUE(cyc_v2.UpdateDynamicLimits(dyn));
    ASSERT_TRUE(cyc_v2.UpdateWorkspaceZones(zones));
    ASSERT_TRUE(cyc_v2.UpdateV2Policy(pol_all));

    const std::array<double, kMaxJ> q_pose{0.3, -0.7, 0.8, 0.4, 0.6, -0.2};
    auto in_v1 = MakeCleanInputV2(q_pose).base;
    auto in_v2_acc = MakeCleanInputV2(q_pose);
    // Active Omega Illinois + jerk + zones CLAMP case:
    auto in_v2_cl = MakeCleanInputV2({2.40, -0.7, 0.8, 0.4, 0.6, -0.2}, {0.80, 0, 0, 0, 0, 0}, {0.0, 0, 0, 0, 0, 0}, 1u);
    in_v2_cl.base.target_q[0] = 2.400805;

    auto pol_om_z = pol_all; pol_om_z.enforce_jerk = 0u;
    SafetyShield s_v2_om(cfg_v2);
    ASSERT_TRUE(s_v2_om.UpdateDynamicLimits(dyn));
    ASSERT_TRUE(s_v2_om.UpdateWorkspaceZones(zones));
    ASSERT_TRUE(s_v2_om.UpdateV2Policy(pol_om_z));

    constexpr std::size_t kWarmup = 500, kN = 10000;
    std::vector<double> t_v1(kN), t_v2_acc(kN), t_v2_cl(kN), t_rt_v2(kN);
    SafetyV2DiagnosticsPod diag{};
    uint64_t now = 100000000ULL;
    for (std::size_t k = 0; k < kWarmup + kN; ++k) {
        now += 1000000ULL;
        const auto c0 = std::chrono::steady_clock::now();
        const auto r0 = s_v1.Verify(in_v1);
        const auto c1 = std::chrono::steady_clock::now();
        const auto r1 = s_v2.Verify(in_v2_acc, &diag);
        const auto c2 = std::chrono::steady_clock::now();
        const auto r2 = s_v2_om.Verify(in_v2_cl, &diag);
        const auto c3 = std::chrono::steady_clock::now();
        const auto r3 = cyc_v2.Prepare(MakeRtCmd(static_cast<uint32_t>(k + 1u), now, q_pose),
                                       MakeRtFb(static_cast<uint32_t>(k + 1u), now, q_pose), now);
        const auto c4 = std::chrono::steady_clock::now();
        ASSERT_EQ(r0.verdict, Verdict::ACCEPT);
        ASSERT_EQ(r1.verdict, Verdict::ACCEPT);
        ASSERT_EQ(r2.verdict, Verdict::CLAMP);
        ASSERT_EQ(r3.safety.verdict, RT_VERDICT_ACCEPT);
        if (k >= kWarmup) {
            const std::size_t idx = k - kWarmup;
            t_v1[idx] = std::chrono::duration<double, std::micro>(c1 - c0).count();
            t_v2_acc[idx] = std::chrono::duration<double, std::micro>(c2 - c1).count();
            t_v2_cl[idx] = std::chrono::duration<double, std::micro>(c3 - c2).count();
            t_rt_v2[idx] = std::chrono::duration<double, std::micro>(c4 - c3).count();
        }
    }
    auto report = [&](const char* name, std::vector<double>& v) {
        std::sort(v.begin(), v.end());
        const double p50 = v[kN / 2], p99 = v[(kN * 99) / 100], p999 = v[(kN * 999) / 1000], mx = v.back();
        std::cout << "[V6-U5A TIMING] " << name << " p50_us=" << p50 << " p99_us=" << p99
                  << " p999_us=" << p999 << " max_us=" << mx << "\n";
        EXPECT_LT(p50, 10.0) << name;
        EXPECT_LT(p99, 50.0) << name;
    };
    report("Shield_v1_Geom_ACCEPT", t_v1);
    report("Shield_v2_All_ACCEPT", t_v2_acc);
    report("Shield_v2_OmegaIllinois_CLAMP", t_v2_cl);
    report("RtCycle_v2_All_ACCEPT", t_rt_v2);
}

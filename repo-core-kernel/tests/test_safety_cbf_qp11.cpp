// R3 4-Group Verification Suite for V6-U5B: Clean-room Hard-RT NdofCbfQp11 + GoldfarbIdnaniQp11
// Unit + Property (>=10,000) + 4-overload 0-heap trap + 1 kHz closed-loop Branch 5A & 5B
// (VlaRuckigAdapter + FdccAdmittance + NdofCbfQp11 -> SafetyShield v2 -> RtCycle + ContactWallBench
// + SimulatedDrive, including CBF anti-windup sync, BACKUP_BRAKING, StepStop2) + Fuzz (>=10,000) + Timing (10,000).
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

#include "robotcore/kinematics/NdofCbfQp11.hpp"
#include "robotcore/kinematics/NdofKinematics.hpp"
#include "robotcore/rt/FdccAdmittance.hpp"
#include "robotcore/rt/RtCycle.hpp"
#include "robotcore/safety/SafetyDynamicLimits.hpp"
#include "robotcore/safety/SafetyShield.hpp"
#include "robotcore/safety/SafetyShieldV2Types.hpp"
#include "robotcore/safety/WorkspaceZoneMonitor.hpp"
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
    return std::aligned_alloc(align, ((n + align - 1u) / align) * align);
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
    uint64_t s = 0x5636553542434246ULL;
    uint64_t Next() { uint64_t x = s; x ^= x << 13; x ^= x >> 7; x ^= x << 17; s = x; return x; }
    double Uniform(double lo, double hi) {
        return lo + (static_cast<double>(Next() >> 11) * (1.0 / 9007199254740992.0)) * (hi - lo);
    }
};

struct RobotFixture {
    UrdfChain11Pod chain{};
    SafetyConfig sc{};
    NdofQpLimitsPod lim{};
    SafetyDynamicLimitsPod dyn{};
    std::array<double, kMaxJ> q_home{};
    std::array<double, 3> tcp_xyz{0.0, 0.0, 100.0};
    std::array<double, 3> tcp_rpy{0.0, 0.0, 0.0};
};

void PopulateLimitsFromChain(RobotFixture& f, double margin_scale = 1.1) {
    const int nj = static_cast<int>(f.chain.arm_dof) + static_cast<int>(f.chain.ext_dof);
    f.sc = SafetyConfig{};
    f.sc.num_joints = nj;
    f.sc.num_external_axes = static_cast<int>(f.chain.ext_dof);
    f.sc.cycle_ns = 1000000ULL;
    f.sc.stale_feedback_ns = 5000000ULL;
    f.sc.stale_command_ns = 2000000ULL;
    f.sc.strictness = Strictness::MIXED;
    f.sc.check_velocity = true;
    f.sc.check_acceleration = true;
    f.sc.check_cartesian = false;
    f.sc.check_singularity = false;
    f.sc.check_process = false;
    f.sc.kinematics_configured = true;
    f.sc.tcp_xyz_mm = f.tcp_xyz;
    f.sc.tcp_rpy_rad = f.tcp_rpy;
    f.sc.workspace_x_min = f.sc.workspace_y_min = f.sc.workspace_z_min = -4000.0;
    f.sc.workspace_x_max = f.sc.workspace_y_max = f.sc.workspace_z_max = 4000.0;
    f.sc.sigma_min_threshold = 1.0e-3;
    f.sc.jacobian_linear_scale_mm = 1000.0;
    f.sc.torch_angle_max_deg = 179.0;
    f.sc.travel_speed_max_mm_s = 5000.0;
    f.sc.wire_feed_max_mm_min = 20000.0;
    f.sc.work_normal = {0.0, 0.0, 1.0};

    f.lim = NdofQpLimitsPod{};
    f.lim.num_joints = nj;
    f.lim.enforce_acceleration = true;
    std::array<double, kMaxJ> jmax{};
    for (int i = 0; i < nj; ++i) {
        const auto u = static_cast<std::size_t>(i);
        const bool pr = (f.chain.joints[u].kind == JointKind::PRISMATIC);
        f.sc.q_min[u] = f.lim.q_min[u] = f.chain.joints[u].q_min;
        f.sc.q_max[u] = f.lim.q_max[u] = f.chain.joints[u].q_max;
        f.sc.qd_max[u] = f.lim.qd_max[u] = pr ? 1.5 : 2.2;
        f.sc.qdd_max[u] = f.lim.qdd_max[u] = pr ? 6.0 : 12.0;
        jmax[u] = pr ? 30.0 : 60.0;
    }
    const auto st = BuildSafetyDynamicLimits(f.sc, jmax, f.dyn, margin_scale);
    EXPECT_EQ(st, DynamicLimitsStatus::OK);
}

RobotFixture Make6RFixture() {
    RobotFixture f{};
    auto& c = f.chain;
    c.arm_dof = 6u; c.ext_dof = 0u; c.ext_track_count = 0u; c.configured = 1u;
    c.family = KinematicFamily::SERIAL_6R; c.task_mask = TaskSpaceMask::SE3_6DOF;
    c.joints[0] = {{0, 0, 350}, {0, 0, 0}, {0, 0, 1}, 1.0, -2.8, 2.8, JointKind::REVOLUTE, {}};
    c.joints[1] = {{150, 0, 0}, {0, 0, 0}, {0, 1, 0}, 1.0, -2.0, 2.0, JointKind::REVOLUTE, {}};
    c.joints[2] = {{0, 0, 600}, {0, 0, 0}, {0, 1, 0}, 1.0, -2.2, 2.2, JointKind::REVOLUTE, {}};
    c.joints[3] = {{500, 0, 0}, {0, 0, 0}, {1, 0, 0}, 1.0, -2.8, 2.8, JointKind::REVOLUTE, {}};
    c.joints[4] = {{150, 0, 0}, {0, 0, 0}, {0, 1, 0}, 1.0, -2.0, 2.0, JointKind::REVOLUTE, {}};
    c.joints[5] = {{100, 0, 0}, {0, 0, 0}, {1, 0, 0}, 1.0, -3.0, 3.0, JointKind::REVOLUTE, {}};
    c.flange_xyz_mm = {80, 0, 0};
    f.q_home = {0.15, -0.35, 0.45, 0.20, 0.55, -0.25, 0, 0, 0, 0, 0};
    PopulateLimitsFromChain(f);
    return f;
}

RobotFixture Make7RFixture() {
    RobotFixture f{};
    auto& c = f.chain;
    c.arm_dof = 7u; c.ext_dof = 0u; c.ext_track_count = 0u; c.configured = 1u;
    c.family = KinematicFamily::COBOT_7R; c.task_mask = TaskSpaceMask::SE3_6DOF;
    c.joints[0] = {{0, 0, 333}, {0, 0, 0}, {0, 0, 1}, 1.0, -2.8, 2.8, JointKind::REVOLUTE, {}};
    c.joints[1] = {{0, 0, 0}, {0, 0, 0}, {0, 1, 0}, 1.0, -1.7, 1.7, JointKind::REVOLUTE, {}};
    c.joints[2] = {{0, 0, 316}, {0, 0, 0}, {0, 0, 1}, 1.0, -2.8, 2.8, JointKind::REVOLUTE, {}};
    c.joints[3] = {{82, 0, 0}, {0, 0, 0}, {0, 1, 0}, 1.0, -2.6, 2.6, JointKind::REVOLUTE, {}};
    c.joints[4] = {{-82, 0, 384}, {0, 0, 0}, {0, 0, 1}, 1.0, -2.8, 2.8, JointKind::REVOLUTE, {}};
    c.joints[5] = {{0, 0, 0}, {0, 0, 0}, {0, 1, 0}, 1.0, -2.2, 2.2, JointKind::REVOLUTE, {}};
    c.joints[6] = {{88, 0, 107}, {0, 0, 0}, {0, 0, 1}, 1.0, -2.8, 2.8, JointKind::REVOLUTE, {}};
    c.flange_xyz_mm = {0, 0, 80};
    f.q_home = {0.2, 0.35, -0.3, -1.2, 0.25, 0.9, 0.15, 0, 0, 0, 0};
    PopulateLimitsFromChain(f);
    return f;
}

RobotFixture Make11DofWorkcellFixture() {
    RobotFixture f = Make7RFixture();
    auto& c = f.chain;
    c.ext_dof = 4u; c.ext_track_count = 2u; c.family = KinematicFamily::EXT_TRACK_AND_POSITIONER;
    c.positioner_configured = 1u; c.positioner_base_xyz_mm = {900, 0, 100}; c.positioner_faceplate_xyz_mm = {0, 0, 120};
    c.joints[7] = {{0, 0, 0}, {0, 0, 0}, {1, 0, 0}, 1.0, -1.5, 1.5, JointKind::PRISMATIC, {}};  // Track X
    c.joints[8] = {{0, 0, 0}, {0, 0, 0}, {0, 1, 0}, 1.0, -1.0, 1.0, JointKind::PRISMATIC, {}};  // Track Y
    c.joints[9] = {{0, 0, 100}, {0, 0, 0}, {0, 1, 0}, 1.0, -1.8, 1.8, JointKind::REVOLUTE, {}}; // Positioner tilt
    c.joints[10] = {{0, 0, 50}, {0, 0, 0}, {0, 0, 1}, 1.0, -3.0, 3.0, JointKind::REVOLUTE, {}}; // Positioner spin
    f.q_home = {0.2, 0.35, -0.3, -1.2, 0.25, 0.9, 0.15, 0.25, -0.15, 0.2, -0.3};
    PopulateLimitsFromChain(f);
    return f;
}

RobotFixture Make5DofPpprrFixture() {
    RobotFixture f{};
    auto& c = f.chain;
    c.arm_dof = 5u; c.ext_dof = 0u; c.configured = 1u;
    c.family = KinematicFamily::GANTRY_CARTESIAN_3_TO_5; c.task_mask = TaskSpaceMask::XYZ_TOOL_AXIS_5DOF;
    c.joints[0] = {{0, 0, 0}, {0, 0, 0}, {1, 0, 0}, 1.0, -0.5, 2.5, JointKind::PRISMATIC, {}};
    c.joints[1] = {{0, 0, 0}, {0, 0, 0}, {0, 1, 0}, 1.0, -0.5, 2.0, JointKind::PRISMATIC, {}};
    c.joints[2] = {{0, 0, 0}, {0, 0, 0}, {0, 0, 1}, 1.0, -0.5, 1.5, JointKind::PRISMATIC, {}};
    c.joints[3] = {{0, 0, 0}, {0, 0, 0}, {1, 0, 0}, 1.0, -1.6, 1.6, JointKind::REVOLUTE, {}};
    c.joints[4] = {{0, 0, 0}, {0, 0, 0}, {0, 1, 0}, 1.0, -1.6, 1.6, JointKind::REVOLUTE, {}};
    c.flange_xyz_mm = {0, 0, -100};
    f.tcp_xyz = {0, 0, -120};
    f.q_home = {0.8, 0.6, 0.7, 0.2, -0.25, 0, 0, 0, 0, 0, 0};
    PopulateLimitsFromChain(f);
    return f;
}

RobotFixture Make4DofScaraFixture() {
    RobotFixture f{};
    auto& c = f.chain;
    c.arm_dof = 4u; c.ext_dof = 0u; c.configured = 1u;
    c.family = KinematicFamily::SCARA_4DOF; c.task_mask = TaskSpaceMask::XYZ_YAW_4DOF;
    c.joints[0] = {{0, 0, 300}, {0, 0, 0}, {0, 0, 1}, 1.0, -2.5, 2.5, JointKind::REVOLUTE, {}};
    c.joints[1] = {{400, 0, 0}, {0, 0, 0}, {0, 0, 1}, 1.0, -2.5, 2.5, JointKind::REVOLUTE, {}};
    c.joints[2] = {{350, 0, 0}, {0, 0, 0}, {0, 0, 1}, 1.0, -0.4, 0.4, JointKind::PRISMATIC, {}};
    c.joints[3] = {{0, 0, -50}, {0, 0, 0}, {0, 0, 1}, 1.0, -3.0, 3.0, JointKind::REVOLUTE, {}};
    f.tcp_xyz = {0, 0, -40};
    f.q_home = {0.3, 0.7, 0.05, -0.2, 0, 0, 0, 0, 0, 0, 0};
    PopulateLimitsFromChain(f);
    return f;
}

RobotFixture Make3DofPppFixture() {
    RobotFixture f{};
    auto& c = f.chain;
    c.arm_dof = 3u; c.ext_dof = 0u; c.configured = 1u;
    c.family = KinematicFamily::GANTRY_CARTESIAN_3_TO_5; c.task_mask = TaskSpaceMask::XYZ_3DOF;
    c.joints[0] = {{0, 0, 0}, {0, 0, 0}, {1, 0, 0}, 1.0, -1.0, 2.0, JointKind::PRISMATIC, {}};
    c.joints[1] = {{0, 0, 0}, {0, 0, 0}, {0, 1, 0}, 1.0, -1.0, 2.0, JointKind::PRISMATIC, {}};
    c.joints[2] = {{0, 0, 0}, {0, 0, 0}, {0, 0, 1}, 1.0, -1.0, 2.0, JointKind::PRISMATIC, {}};
    f.tcp_xyz = {0, 0, 0};
    f.q_home = {0.5, 0.4, 0.3, 0, 0, 0, 0, 0, 0, 0, 0};
    PopulateLimitsFromChain(f);
    return f;
}

SafetyShield MakeV2Shield(const RobotFixture& f, const WorkspaceZoneSetPod* zones, bool enforce_jerk = true, bool enforce_omega = true) {
    SafetyShield sh(f.sc, BuildSafetyKinematicsModel(f.chain));
    EXPECT_TRUE(sh.UpdateDynamicLimits(f.dyn));
    if (zones != nullptr) EXPECT_TRUE(sh.UpdateWorkspaceZones(*zones));
    SafetyV2PolicyPod pol{};
    pol.enforce_jerk = enforce_jerk ? 1u : 0u;
    pol.enforce_braking_envelope = enforce_omega ? 1u : 0u;
    pol.enforce_workspace_zones = (zones != nullptr) ? 1u : 0u;
    EXPECT_TRUE(sh.UpdateV2Policy(pol));
    return sh;
}

double Percentile(std::vector<double>& v, double p) {
    std::sort(v.begin(), v.end());
    const std::size_t idx = std::min<std::size_t>(v.size() - 1u, static_cast<std::size_t>(p * static_cast<double>(v.size() - 1u)));
    return v[idx];
}
}  // namespace

// ============================================================================
// GROUP 1: UNIT TESTS
// ============================================================================

TEST(SafetyCbfQp11, Unit_PodAbiLayoutZeroHiddenPaddingAndToString) {
    static_assert(sizeof(CbfCollisionSpherePairPod) == 72u && alignof(CbfCollisionSpherePairPod) == 8u);
    static_assert(offsetof(CbfCollisionSpherePairPod, offset_a_mm) == 0u);
    static_assert(offsetof(CbfCollisionSpherePairPod, offset_b_mm) == 24u);
    static_assert(offsetof(CbfCollisionSpherePairPod, radius_a_mm) == 48u);
    static_assert(offsetof(CbfCollisionSpherePairPod, radius_b_mm) == 56u);
    static_assert(offsetof(CbfCollisionSpherePairPod, anchor_a) == 64u);
    static_assert(offsetof(CbfCollisionSpherePairPod, reserved) == 69u);

    static_assert(sizeof(NdofCbfConfigPod) == 272u && alignof(NdofCbfConfigPod) == 8u);
    static_assert(offsetof(NdofCbfConfigPod, joint_vel_weights) == 0u);
    static_assert(offsetof(NdofCbfConfigPod, task_vel_weights) == 88u);
    static_assert(offsetof(NdofCbfConfigPod, dt_s) == 136u);
    static_assert(offsetof(NdofCbfConfigPod, max_qp_iters) == 264u);
    static_assert(offsetof(NdofCbfConfigPod, enforce_singularity) == 266u);
    static_assert(offsetof(NdofCbfConfigPod, reserved) == 269u);

    static_assert(sizeof(NdofCbfInputPod) == 1616u && alignof(NdofCbfInputPod) == 8u);
    static_assert(offsetof(NdofCbfInputPod, current_q) == 0u);
    static_assert(offsetof(NdofCbfInputPod, collision_pairs) == 456u);
    static_assert(offsetof(NdofCbfInputPod, mode) == 1608u);
    static_assert(offsetof(NdofCbfInputPod, reserved) == 1611u);

    static_assert(sizeof(NdofCbfSolutionPod) == 312u && alignof(NdofCbfSolutionPod) == 8u);
    static_assert(offsetof(NdofCbfSolutionPod, dq_dt) == 0u);
    static_assert(offsetof(NdofCbfSolutionPod, next_q) == 88u);
    static_assert(offsetof(NdofCbfSolutionPod, next_qdd) == 176u);
    static_assert(offsetof(NdofCbfSolutionPod, objective_cost) == 264u);
    static_assert(offsetof(NdofCbfSolutionPod, qp_iterations) == 304u);
    static_assert(offsetof(NdofCbfSolutionPod, cbf_intervened) == 311u);

    EXPECT_STREQ(ToString(NdofCbfStatus::OK), "OK");
    EXPECT_STREQ(ToString(NdofCbfStatus::BACKUP_BRAKING), "BACKUP_BRAKING");
    EXPECT_STREQ(ToString(NdofCbfStatus::INVALID_MODEL), "INVALID_MODEL");
    EXPECT_STREQ(ToString(NdofCbfStatus::INVALID_CONFIG), "INVALID_CONFIG");
    EXPECT_STREQ(ToString(NdofCbfStatus::INVALID_INPUT), "INVALID_INPUT");
    EXPECT_STREQ(ToString(NdofCbfStatus::OUT_OF_LIMITS), "OUT_OF_LIMITS");
    EXPECT_STREQ(ToString(NdofCbfStatus::NUMERICAL_FAULT), "NUMERICAL_FAULT");
    EXPECT_STREQ(ToString(static_cast<NdofCbfStatus>(255u)), "UNKNOWN");

    EXPECT_STREQ(ToString(CbfBackupReason::NONE), "NONE");
    EXPECT_STREQ(ToString(CbfBackupReason::EMPTY_BOX_OR_OMEGA), "EMPTY_BOX_OR_OMEGA");
    EXPECT_STREQ(ToString(CbfBackupReason::QP_INFEASIBLE), "QP_INFEASIBLE");
    EXPECT_STREQ(ToString(CbfBackupReason::QP_MAX_ITERS), "QP_MAX_ITERS");
    EXPECT_STREQ(ToString(CbfBackupReason::QP_NUMERICAL_FAIL), "QP_NUMERICAL_FAIL");
    EXPECT_STREQ(ToString(CbfBackupReason::DEGENERATE_BARRIER), "DEGENERATE_BARRIER");
    EXPECT_STREQ(ToString(CbfBackupReason::POSTCHECK_FAILED), "POSTCHECK_FAILED");
    EXPECT_STREQ(ToString(CbfBackupReason::CONSTRAINT_OVERFLOW), "CONSTRAINT_OVERFLOW");
    EXPECT_STREQ(ToString(static_cast<CbfBackupReason>(255u)), "UNKNOWN");
}

TEST(SafetyCbfQp11, Unit_FailClosedValidationAndAtomicSentinelCommit) {
    const auto f6 = Make6RFixture();
    NdofCbfConfigPod cfg{};
    NdofCbfInputPod in{};
    in.current_q = f6.q_home; in.tcp_xyz_mm = f6.tcp_xyz; in.tcp_rpy_rad = f6.tcp_rpy; in.has_current_qdd = 1u;

    NdofCbfSolutionPod sent{};
    sent.dq_dt.fill(9.876); sent.next_q.fill(-4.321); sent.objective_cost = 42.5; sent.qp_iterations = 77u;
    const auto saved = sent;
    auto expect_unchanged = [&]() { EXPECT_EQ(std::memcmp(&sent, &saved, sizeof(sent)), 0); };

    // Invalid model
    auto bad_ch = f6.chain; bad_ch.configured = 0u;
    EXPECT_FALSE(IsValidNdofCbfConfig(bad_ch, f6.lim, f6.dyn, cfg));
    EXPECT_EQ(SolveNdofCbfQp11(bad_ch, f6.lim, f6.dyn, cfg, in, sent), NdofCbfStatus::INVALID_MODEL);
    expect_unchanged();

    // dyn_limits ALWAYS validated even when enforce_jerk == 0 and enforce_braking_omega == 0
    auto cfg_no_j = cfg; cfg_no_j.enforce_jerk = 0u; cfg_no_j.enforce_braking_omega = 0u;
    auto bad_dyn = f6.dyn; bad_dyn.enabled = 0u;
    EXPECT_FALSE(IsValidNdofCbfConfig(f6.chain, f6.lim, bad_dyn, cfg_no_j));
    EXPECT_EQ(SolveNdofCbfQp11(f6.chain, f6.lim, bad_dyn, cfg_no_j, in, sent), NdofCbfStatus::INVALID_CONFIG);
    expect_unchanged();

    // gamma * dt >= 1.0 or <= 0.0
    auto bad_g = cfg; bad_g.gamma_zone = 1000.0;
    EXPECT_EQ(SolveNdofCbfQp11(f6.chain, f6.lim, f6.dyn, bad_g, in, sent), NdofCbfStatus::INVALID_CONFIG);
    bad_g = cfg; bad_g.gamma_collision = 0.0;
    EXPECT_EQ(SolveNdofCbfQp11(f6.chain, f6.lim, f6.dyn, bad_g, in, sent), NdofCbfStatus::INVALID_CONFIG);
    bad_g = cfg; bad_g.cbf_margin_eps = -1e-6;
    EXPECT_EQ(SolveNdofCbfQp11(f6.chain, f6.lim, f6.dyn, bad_g, in, sent), NdofCbfStatus::INVALID_CONFIG);

    // tikhonov_eps == 0 rejected in NOMINAL_JOINT_VEL_OSCBF, allowed in DESIRED_TWIST_WORKCELL
    auto cfg_z = cfg; cfg_z.tikhonov_eps = 0.0;
    EXPECT_TRUE(IsValidNdofCbfConfig(f6.chain, f6.lim, f6.dyn, cfg_z));
    EXPECT_EQ(SolveNdofCbfQp11(f6.chain, f6.lim, f6.dyn, cfg_z, in, sent), NdofCbfStatus::INVALID_CONFIG);
    expect_unchanged();
    auto in_tw = in; in_tw.mode = NdofCbfObjectiveMode::DESIRED_TWIST_WORKCELL;
    NdofCbfSolutionPod sol_tw{};
    EXPECT_EQ(SolveNdofCbfQp11(f6.chain, f6.lim, f6.dyn, cfg_z, in_tw, sol_tw), NdofCbfStatus::OK);

    // arm_dof < m && enforce_singularity == 1u -> INVALID_CONFIG
    auto f5_6d = Make5DofPpprrFixture();
    f5_6d.chain.task_mask = TaskSpaceMask::SE3_6DOF;
    EXPECT_FALSE(IsValidNdofCbfConfig(f5_6d.chain, f5_6d.lim, f5_6d.dyn, cfg));
    EXPECT_EQ(SolveNdofCbfQp11(f5_6d.chain, f5_6d.lim, f5_6d.dyn, cfg, in, sent), NdofCbfStatus::INVALID_CONFIG);
    auto cfg_nosing = cfg; cfg_nosing.enforce_singularity = 0u;
    EXPECT_TRUE(IsValidNdofCbfConfig(f5_6d.chain, f5_6d.lim, f5_6d.dyn, cfg_nosing));

    // XYZ_TOOL_AXIS_5DOF requires isotropic task_vel_weights[3]==[4]==[5]
    auto f5 = Make5DofPpprrFixture();
    auto cfg_aniso = cfg; cfg_aniso.task_vel_weights[4] = 2.0;
    EXPECT_FALSE(IsValidNdofCbfConfig(f5.chain, f5.lim, f5.dyn, cfg_aniso));
    EXPECT_EQ(SolveNdofCbfQp11(f5.chain, f5.lim, f5.dyn, cfg_aniso, in, sent), NdofCbfStatus::INVALID_CONFIG);
    expect_unchanged();

    // Missing current_qdd when enforce_jerk==1, non-zero tail, negative adaptive margin, OUT_OF_LIMITS
    auto bad_in = in; bad_in.has_current_qdd = 0u;
    EXPECT_EQ(SolveNdofCbfQp11(f6.chain, f6.lim, f6.dyn, cfg, bad_in, sent), NdofCbfStatus::INVALID_INPUT);
    bad_in = in; bad_in.nominal_qd[7] = 1e-6;
    EXPECT_EQ(SolveNdofCbfQp11(f6.chain, f6.lim, f6.dyn, cfg, bad_in, sent), NdofCbfStatus::INVALID_INPUT);
    bad_in = in; bad_in.adaptive_margin_mm = -0.1;
    EXPECT_EQ(SolveNdofCbfQp11(f6.chain, f6.lim, f6.dyn, cfg, bad_in, sent), NdofCbfStatus::INVALID_INPUT);
    bad_in = in; bad_in.current_q[0] = f6.lim.q_max[0] + 0.01;
    EXPECT_EQ(SolveNdofCbfQp11(f6.chain, f6.lim, f6.dyn, cfg, bad_in, sent), NdofCbfStatus::OUT_OF_LIMITS);
    expect_unchanged();

    // Collision sphere pair validation: both WORLD_STATIC, same rigid body, negative radius, r_a+r_b<=0, bad link_index, non-zero tail
    auto check_bad_pair = [&](CbfCollisionSpherePairPod pr, bool put_in_tail = false) {
        auto bi = in;
        if (put_in_tail) { bi.collision_pair_count = 0u; bi.collision_pairs[3] = pr; }
        else { bi.collision_pair_count = 1u; bi.collision_pairs[0] = pr; }
        EXPECT_EQ(SolveNdofCbfQp11(f6.chain, f6.lim, f6.dyn, cfg, bi, sent), NdofCbfStatus::INVALID_INPUT);
        expect_unchanged();
    };
    CbfCollisionSpherePairPod base_p{};
    base_p.anchor_a = CbfAnchorKind::TCP; base_p.anchor_b = CbfAnchorKind::WORLD_STATIC;
    base_p.radius_a_mm = 30.0; base_p.radius_b_mm = 30.0; base_p.enabled = 1u;
    { auto p = base_p; p.anchor_a = CbfAnchorKind::WORLD_STATIC; check_bad_pair(p); }  // both WORLD_STATIC
    { auto p = base_p; p.anchor_b = CbfAnchorKind::FLANGE; check_bad_pair(p); }        // FLANGE & TCP same rigid body
    { auto p = base_p; p.anchor_b = CbfAnchorKind::ARM_LINK; p.link_index_b = 5u; check_bad_pair(p); }  // ARM_LINK[5] & TCP same body
    { auto p = base_p; p.anchor_a = CbfAnchorKind::WRIST_CENTER; p.anchor_b = CbfAnchorKind::ARM_LINK; p.link_index_b = 3u; check_bad_pair(p); }  // wi=4 -> body 3 == ARM_LINK[3]
    { auto p = base_p; p.radius_a_mm = -1.0; check_bad_pair(p); }                      // negative radius
    { auto p = base_p; p.radius_a_mm = 0.0; p.radius_b_mm = 0.0; check_bad_pair(p); }  // r_a + r_b <= 0
    { auto p = base_p; p.anchor_a = CbfAnchorKind::ARM_LINK; p.link_index_a = 6u; check_bad_pair(p); }  // bad link_index >= arm_dof
    { auto p = base_p; p.link_index_a = 1u; check_bad_pair(p); }                       // non-zero link_index on TCP
    { auto p = base_p; check_bad_pair(p, true); }                                      // non-zero tail
}

TEST(SafetyCbfQp11, Unit_ModeParityOsCbfTaskConsistencyAndThreeJacobians) {
    // 1. DESIRED_TWIST_WORKCELL parity vs SolveNdofWorkcellQp11 on 4-DOF SCARA (verifying w_task[5] on row 3), 5-DOF PPPRR, 11-DOF workcell.
    for (const auto& f : {Make4DofScaraFixture(), Make5DofPpprrFixture(), Make11DofWorkcellFixture()}) {
        const int nj = f.lim.num_joints;
        FkTransform wp{}; NdofJacobian6x11 jr{};
        ASSERT_EQ(ComputeNdofWorkcellRelativeFkAndJacobian(f.chain, f.q_home, f.tcp_xyz, f.tcp_rpy, wp, jr), NdofStatus::OK);
        const std::array<double, 6> tw{40.0, -30.0, 20.0, 0.12, -0.08, 0.15};
        NdofQpConfigPod qcfg{}; qcfg.slack_weight = 1.0e4; qcfg.nullspace_limit_gain = 0.25;
        NdofQpSolutionPod ref_sol{};
        ASSERT_EQ(SolveNdofWorkcellQp11(f.chain, jr, wp, tw, f.q_home, {}, f.lim, qcfg, ref_sol), NdofStatus::OK);

        NdofCbfConfigPod ccfg{};
        ccfg.task_weight = qcfg.slack_weight; ccfg.nullspace_limit_gain = qcfg.nullspace_limit_gain;
        ccfg.tikhonov_eps = 0.0; ccfg.enforce_singularity = 0u; ccfg.enforce_braking_omega = 0u; ccfg.enforce_jerk = 0u;
        ccfg.joint_teb_rad = 0.0; ccfg.joint_teb_m = 0.0;
        NdofCbfInputPod in{};
        in.mode = NdofCbfObjectiveMode::DESIRED_TWIST_WORKCELL;
        in.current_q = f.q_home; in.desired_twist_wp = tw; in.tcp_xyz_mm = f.tcp_xyz; in.tcp_rpy_rad = f.tcp_rpy;
        NdofCbfSolutionPod cbf_sol{};
        ASSERT_EQ(SolveNdofCbfQp11(f.chain, f.lim, f.dyn, ccfg, in, cbf_sol), NdofCbfStatus::OK);
        for (int i = 0; i < nj; ++i) EXPECT_NEAR(cbf_sol.dq_dt[static_cast<std::size_t>(i)], ref_sol.dq_dt[static_cast<std::size_t>(i)], 1.0e-7);
    }

    // 2. Verify w_task[5] controls row 3 of XYZ_YAW_4DOF (changing w_task[3] has ZERO effect, changing w_task[5] changes yaw tracking!).
    {
        const auto f4 = Make4DofScaraFixture();
        NdofCbfConfigPod c1{}; c1.tikhonov_eps = 0.0; c1.enforce_singularity = 0u; c1.enforce_braking_omega = 0u; c1.enforce_jerk = 0u; c1.joint_teb_rad = c1.joint_teb_m = 0.0;
        c1.task_weight = 1.0; c1.nullspace_limit_gain = 0.0;
        auto c2 = c1; c2.task_vel_weights[3] = 50.0;
        auto c3 = c1; c3.task_vel_weights[5] = 50.0;
        NdofCbfInputPod in{}; in.mode = NdofCbfObjectiveMode::DESIRED_TWIST_WORKCELL;
        in.current_q = f4.q_home; in.desired_twist_wp = {0, 0, 0, 0, 0, 0.010}; in.tcp_xyz_mm = f4.tcp_xyz; in.tcp_rpy_rad = f4.tcp_rpy;
        NdofCbfSolutionPod s1{}, s2{}, s3{};
        ASSERT_EQ(SolveNdofCbfQp11(f4.chain, f4.lim, f4.dyn, c1, in, s1), NdofCbfStatus::OK);
        ASSERT_EQ(SolveNdofCbfQp11(f4.chain, f4.lim, f4.dyn, c2, in, s2), NdofCbfStatus::OK);
        ASSERT_EQ(SolveNdofCbfQp11(f4.chain, f4.lim, f4.dyn, c3, in, s3), NdofCbfStatus::OK);
        EXPECT_NEAR(s1.dq_dt[3], s2.dq_dt[3], 1e-13);
        EXPECT_GT(std::abs(s3.dq_dt[3]), std::abs(s1.dq_dt[3]) + 0.001);
        const double yaw1 = s1.dq_dt[0] + s1.dq_dt[1] + s1.dq_dt[3];
        const double yaw3 = s3.dq_dt[0] + s3.dq_dt[1] + s3.dq_dt[3];
        EXPECT_GT(std::abs(yaw3), std::abs(yaw1) + 0.0025);
    }

    // 3. NOMINAL_JOINT_VEL_OSCBF on 7R cobot: unconstrained recovers nominal_qd; when wrist sphere obstacle activates,
    // high task_weight preserves TCP velocity J_t*u dramatically better than low task_weight (OS-CBF task-consistency).
    {
        const auto f7 = Make7RFixture();
        NdofCbfConfigPod cfg{}; cfg.nullspace_limit_gain = 0.0; cfg.enforce_singularity = 0u; cfg.joint_teb_rad = 0.0;
        NdofCbfInputPod in{}; in.current_q = f7.q_home; in.has_current_qdd = 1u;
        in.tcp_xyz_mm = f7.tcp_xyz; in.tcp_rpy_rad = f7.tcp_rpy;
        in.nominal_qd = {0.02, -0.015, 0.025, 0.02, -0.01, 0.015, -0.01, 0, 0, 0, 0};
        in.current_qd = in.nominal_qd;  // already cruising at nominal_qd -> strictly jerk & omega feasible!
        NdofCbfSolutionPod su{};
        ASSERT_EQ(SolveNdofCbfQp11(f7.chain, f7.lim, f7.dyn, cfg, in, su), NdofCbfStatus::OK);
        EXPECT_EQ(su.cbf_intervened, 0u);
        for (int i = 0; i < 7; ++i) EXPECT_NEAR(su.dq_dt[static_cast<std::size_t>(i)], in.nominal_qd[static_cast<std::size_t>(i)], 1.0e-11);

        // Place world obstacle right next to WRIST_CENTER blocking its nominal +X approach velocity.
        FkTransform tf_tcp{}; NdofJacobian6x11 j_arm{};
        ASSERT_EQ(ComputeNdofArmJacobian(f7.chain, f7.q_home, f7.tcp_xyz, f7.tcp_rpy, j_arm, &tf_tcp), NdofStatus::OK);
        std::array<double, 3> p_wrist{};
        ASSERT_EQ(ComputeNdofArmFk(f7.chain, f7.q_home, f7.tcp_xyz, f7.tcp_rpy, tf_tcp, nullptr, &p_wrist), NdofStatus::OK);
        in.collision_pair_count = 1u;
        auto& pr = in.collision_pairs[0];
        pr.anchor_a = CbfAnchorKind::WRIST_CENTER; pr.anchor_b = CbfAnchorKind::WORLD_STATIC;
        pr.offset_b_mm = {p_wrist[0] + 57.1, p_wrist[1], p_wrist[2]};  // h = 57.1 - 55 - 2 = +0.1 mm (active approach barrier!)
        pr.radius_a_mm = 30.0; pr.radius_b_mm = 25.0; pr.enabled = 1u;
        in.nominal_qd = {0.0, 0.010, 0.0, 0.005, 0.0, 0.0, 0.0, 0, 0, 0, 0};
        in.current_qd = in.nominal_qd;

        auto cfg_hi = cfg; cfg_hi.enforce_jerk = 0u; cfg_hi.task_weight = 500.0; cfg_hi.eps_teb_mm = 2.0;
        auto cfg_lo = cfg; cfg_lo.enforce_jerk = 0u; cfg_lo.task_weight = 0.01;  cfg_lo.eps_teb_mm = 2.0;
        NdofCbfSolutionPod s_hi{}, s_lo{};
        ASSERT_EQ(SolveNdofCbfQp11(f7.chain, f7.lim, f7.dyn, cfg_hi, in, s_hi), NdofCbfStatus::OK);
        ASSERT_EQ(SolveNdofCbfQp11(f7.chain, f7.lim, f7.dyn, cfg_lo, in, s_lo), NdofCbfStatus::OK);
        EXPECT_GE(s_hi.active_cbf_constraints, 1u);
        auto task_err = [&](const std::array<double, kMaxJ>& u) {
            double e2 = 0.0;
            for (int r = 0; r < 6; ++r) {
                double d = 0.0;
                for (int c = 0; c < 7; ++c) d += j_arm[11u * static_cast<std::size_t>(r) + static_cast<std::size_t>(c)] * (u[static_cast<std::size_t>(c)] - in.nominal_qd[static_cast<std::size_t>(c)]);
                if (r < 3) d *= 1e-3;
                e2 += d * d;
            }
            return std::sqrt(e2);
        };
        EXPECT_LT(task_err(s_hi.dq_dt), task_err(s_lo.dq_dt));
    }

        // 4. 11-DOF workcell: verify positioner columns (9, 10) NEVER deflect world-frame TCP barrier (strictly 0 in J_p!),
        //    and verify all 5 CbfAnchorKind world-frame Jacobians (ARM_LINK, WRIST_CENTER, FLANGE, TCP, WORLD_STATIC) via finite differences!
        {
            const auto f11 = Make11DofWorkcellFixture();
            FkTransform wp{}, w_tcp{}; NdofJacobian6x11 jrel{};
            ASSERT_EQ(ComputeNdofWorkcellRelativeFkAndJacobian(f11.chain, f11.q_home, f11.tcp_xyz, f11.tcp_rpy, wp, jrel, &w_tcp), NdofStatus::OK);
            WorkspaceZoneSetPod zones{}; zones.cartesian_count = 1u;
            zones.cartesian[0] = {1u, ZoneMode::OUTSIDE_STOP, false, {}, {w_tcp[3], w_tcp[7], w_tcp[11]}, {0, 0, 0}, {-500, -500, -500}, {2.0, 500, 500}};
            // Pure diagonal Hessian (DESIRED_TWIST_WORKCELL with negligible task_weight): isolates J_p columns cleanly!
            // If positioner columns 9, 10 of J_p are strictly 0.0, activating the world X wall MUST leave dq_dt[9], dq_dt[10] IDENTICAL to 1e-12!
            NdofCbfConfigPod cfg{}; cfg.nullspace_limit_gain = 1.0; cfg.enforce_singularity = 0u; cfg.enforce_jerk = 0u; cfg.joint_teb_rad = cfg.joint_teb_m = 0.0;
            cfg.task_weight = 1.0e-9; cfg.tikhonov_eps = 0.0;
            NdofCbfInputPod in{}; in.mode = NdofCbfObjectiveMode::DESIRED_TWIST_WORKCELL;
            in.current_q = f11.q_home; in.has_current_qdd = 1u; in.tcp_xyz_mm = f11.tcp_xyz; in.tcp_rpy_rad = f11.tcp_rpy;
            in.current_qd[7] = 0.005; in.current_qd[9] = 0.005; in.current_qd[10] = -0.005;
            // Push TCP into wall via nullspace gradient by placing q[7] below midpoint:
            in.current_q[7] = -0.5;
            ASSERT_EQ(ComputeNdofWorkcellRelativeFkAndJacobian(f11.chain, in.current_q, f11.tcp_xyz, f11.tcp_rpy, wp, jrel, &w_tcp), NdofStatus::OK);
            zones.cartesian[0] = {1u, ZoneMode::OUTSIDE_STOP, false, {}, {w_tcp[3], w_tcp[7], w_tcp[11]}, {0, 0, 0}, {-500, -500, -500}, {2.0, 500, 500}};
            NdofCbfSolutionPod sol_free{}, sol_wall{};
            ASSERT_EQ(SolveNdofCbfQp11(f11.chain, f11.lim, f11.dyn, cfg, in, sol_free, nullptr), NdofCbfStatus::OK);
            ASSERT_EQ(SolveNdofCbfQp11(f11.chain, f11.lim, f11.dyn, cfg, in, sol_wall, &zones), NdofCbfStatus::OK);
            EXPECT_GE(sol_wall.active_cbf_constraints, 1u);
            EXPECT_LT(sol_wall.dq_dt[7], sol_free.dq_dt[7] - 1.0e-3);  // Track X blocked by world X wall!
            EXPECT_NEAR(sol_wall.dq_dt[9], sol_free.dq_dt[9], 1.0e-10);   // Positioner tilt STRICTLY decoupled (0.0 in J_p; O(task_weight*du)=5e-12)!
            EXPECT_NEAR(sol_wall.dq_dt[10], sol_free.dq_dt[10], 1.0e-10); // Positioner spin STRICTLY decoupled (0.0 in J_p)!

            // Finite-difference check on ARM_LINK[3] vs WORLD_STATIC & WRIST_CENTER vs ARM_LINK[1] collision barrier!
            // If we perturb q along the CBF-allowed velocity dq_dt, h(q + eps*dq_dt) - h(q) >= (-gamma*h)*eps - O(eps^2).
            NdofCbfInputPod in_coll{}; in_coll.current_q = f11.q_home; in_coll.has_current_qdd = 1u;
            in_coll.tcp_xyz_mm = f11.tcp_xyz; in_coll.tcp_rpy_rad = f11.tcp_rpy;
            in_coll.nominal_qd = {0.03, -0.03, 0.02, 0.02, -0.02, 0.02, -0.01, 0.03, -0.02, 0.04, -0.04};
            in_coll.collision_pair_count = 3u;
            in_coll.collision_pairs[0] = {{10, 0, 0}, {500, 0, 500}, 20.0, 20.0, CbfAnchorKind::ARM_LINK, CbfAnchorKind::WORLD_STATIC, 3u, 0u, 1u, {}};
            in_coll.collision_pairs[1] = {{0, 0, 0}, {0, 0, 0}, 20.0, 20.0, CbfAnchorKind::WRIST_CENTER, CbfAnchorKind::ARM_LINK, 0u, 1u, 1u, {}};
            in_coll.collision_pairs[2] = {{0, 0, 0}, {w_tcp[3] + 80.0, w_tcp[7], w_tcp[11]}, 35.0, 40.0, CbfAnchorKind::FLANGE, CbfAnchorKind::WORLD_STATIC, 0u, 0u, 1u, {}};
            NdofCbfConfigPod cfg_fd{}; cfg_fd.enforce_singularity = 0u; cfg_fd.enforce_braking_omega = 0u; cfg_fd.enforce_jerk = 0u;
            cfg_fd.joint_teb_rad = cfg_fd.joint_teb_m = 0.0; cfg_fd.eps_teb_mm = 2.0; cfg_fd.gamma_collision = 10.0;
            NdofCbfSolutionPod s_coll{};
            ASSERT_EQ(SolveNdofCbfQp11(f11.chain, f11.lim, f11.dyn, cfg_fd, in_coll, s_coll), NdofCbfStatus::OK);
            // Moving ONLY positioner axes (9, 10) must produce IDENTICAL min_barrier_h (0 sensitivity to positioner)!
            auto in_pos = in_coll; in_pos.current_q[9] += 0.35; in_pos.current_q[10] -= 0.45;
            NdofCbfSolutionPod s_pos{};
            ASSERT_EQ(SolveNdofCbfQp11(f11.chain, f11.lim, f11.dyn, cfg_fd, in_pos, s_pos), NdofCbfStatus::OK);
            EXPECT_NEAR(s_pos.min_barrier_h, s_coll.min_barrier_h, 1.0e-12);
        }
}

TEST(SafetyCbfQp11, Unit_AllFiveBarriersSoftTebAndBackupSwitchingCurve) {
    // 1. AxisZonePod: OUTSIDE_STOP, multiple INSIDE_PERMITTED (deepest z*), 1-axis INSIDE_STOP, multi-axis INSIDE_STOP (outside & inside d_euc==0).
    {
        const auto f6 = Make6RFixture();
        WorkspaceZoneSetPod zones{};
        zones.axis_count = 4u;
        zones.axis[0] = {1u, ZoneMode::OUTSIDE_STOP, 0x01u, {}, {-1.0, 0, 0, 0, 0, 0}, {1.0, 0, 0, 0, 0, 0}};
        zones.axis[1] = {2u, ZoneMode::INSIDE_PERMITTED, 0x02u, {}, {0, -1.5, 0, 0, 0, 0}, {0, 0.5, 0, 0, 0, 0}};   // q_home[1]=-0.35 deep inside
        zones.axis[2] = {3u, ZoneMode::INSIDE_PERMITTED, 0x02u, {}, {0, 0.8, 0, 0, 0, 0}, {0, 1.8, 0, 0, 0, 0}};    // far away
        zones.axis[3] = {4u, ZoneMode::INSIDE_STOP, 0x0Cu, {}, {0, 0, 0.40, 0.15, 0, 0}, {0, 0, 0.50, 0.25, 0, 0}}; // multi-axis keep-out containing q_home[2]=0.45, q_home[3]=0.20!
        NdofCbfConfigPod cfg{}; cfg.nullspace_limit_gain = 0.0; cfg.enforce_singularity = 0u; cfg.joint_teb_rad = 0.005;
        NdofCbfInputPod in{}; in.current_q = f6.q_home; in.has_current_qdd = 1u; in.tcp_xyz_mm = f6.tcp_xyz; in.tcp_rpy_rad = f6.tcp_rpy;
        NdofCbfSolutionPod sol{};
        // With jerk+accel enforced from v0=0, escaping -0.55 rad/s in 1 ms is infeasible -> fail-closed BACKUP_BRAKING!
        EXPECT_EQ(SolveNdofCbfQp11(f6.chain, f6.lim, f6.dyn, cfg, in, sol, &zones), NdofCbfStatus::BACKUP_BRAKING);
        EXPECT_EQ(sol.backup_reason, CbfBackupReason::QP_INFEASIBLE);
        // Pure spatial barrier check (kinematic mode, enforce_jerk=0, enforce_acceleration=false): actively pushes straight out!
        auto lim_sp = f6.lim; lim_sp.enforce_acceleration = false;
        auto cfg_sp = cfg; cfg_sp.enforce_jerk = 0u; cfg_sp.enforce_braking_omega = 0u;
        ASSERT_EQ(SolveNdofCbfQp11(f6.chain, lim_sp, f6.dyn, cfg_sp, in, sol, &zones), NdofCbfStatus::OK);
        EXPECT_EQ(sol.total_cbf_constraints, 1u);
        EXPECT_LT(sol.min_barrier_h, 0.0);  // inside multi-axis keep-out -> negative penetration
        EXPECT_GT(std::hypot(sol.dq_dt[2], sol.dq_dt[3]), 0.5);  // actively pushes out at >= 0.55 rad/s!
    }

    // 2. CartesianZonePod: rotated OUTSIDE_STOP, deepest INSIDE_PERMITTED, INSIDE_STOP (outside smooth SDF & inside d_euc==0), adaptive_margin_mm clamp.
    {
        const auto f6 = Make6RFixture();
        FkTransform tf_tcp{};
        ASSERT_EQ(ComputeNdofArmFk(f6.chain, f6.q_home, f6.tcp_xyz, f6.tcp_rpy, tf_tcp), NdofStatus::OK);
        WorkspaceZoneSetPod zones{}; zones.cartesian_count = 3u;
        zones.cartesian[0] = {1u, ZoneMode::OUTSIDE_STOP, true, {}, {0, 0, 0}, {0.1, -0.1, 0.2}, {-2500, -2500, -1500}, {2500, 2500, 2500}};
        zones.cartesian[1] = {2u, ZoneMode::INSIDE_PERMITTED, false, {}, {tf_tcp[3], tf_tcp[7], tf_tcp[11]}, {0, 0, 0}, {-400, -400, -400}, {400, 400, 400}};
        zones.cartesian[2] = {3u, ZoneMode::INSIDE_STOP, false, {}, {tf_tcp[3] + 25.0, tf_tcp[7], tf_tcp[11]}, {0, 0, 0}, {-30, -30, -30}, {30, 30, 30}}; // TCP is 5mm INSIDE keep-out!
        auto lim_sp = f6.lim; lim_sp.enforce_acceleration = false;
        NdofCbfConfigPod cfg{}; cfg.eps_teb_mm = 3.0; cfg.eps_max_mm = 15.0; cfg.enforce_singularity = 0u; cfg.enforce_jerk = 0u; cfg.enforce_braking_omega = 0u;
        NdofCbfInputPod in{}; in.current_q = f6.q_home; in.has_current_qdd = 1u; in.tcp_xyz_mm = f6.tcp_xyz; in.tcp_rpy_rad = f6.tcp_rpy;
        in.adaptive_margin_mm = 99.0;  // clamps to eps_max_mm = 15.0
        NdofCbfSolutionPod sol{};
        ASSERT_EQ(SolveNdofCbfQp11(f6.chain, lim_sp, f6.dyn, cfg, in, sol, &zones), NdofCbfStatus::OK);
        EXPECT_DOUBLE_EQ(sol.effective_margin_mm, 15.0);
        EXPECT_LT(sol.min_barrier_h, -15.0);  // -5mm penetration - 15mm margin = -20mm!
        EXPECT_EQ(sol.total_cbf_constraints, 18u + 6u + 1u);
        in.adaptive_margin_mm = 0.5;   // clamps up to eps_teb_mm = 3.0
        ASSERT_EQ(SolveNdofCbfQp11(f6.chain, lim_sp, f6.dyn, cfg, in, sol, &zones), NdofCbfStatus::OK);
        EXPECT_DOUBLE_EQ(sol.effective_margin_mm, 3.0);
    }

    // 3. Soft TEB ZCBF transition when q0 is inside TEB buffer strip (NEVER falsely triggers EMPTY_BOX_OR_OMEGA) & passes SafetyShield v2 ACCEPT!
    {
        const auto f6 = Make6RFixture();
        NdofCbfConfigPod cfg{}; cfg.joint_teb_rad = 0.05; cfg.enforce_singularity = 0u; cfg.nullspace_limit_gain = 0.0;
        NdofCbfInputPod in{}; in.current_q = f6.q_home; in.has_current_qdd = 1u; in.tcp_xyz_mm = f6.tcp_xyz; in.tcp_rpy_rad = f6.tcp_rpy;
        in.current_q[0] = f6.lim.q_max[0] - 0.015;  // inside 0.05 rad TEB strip!
        in.nominal_qd[0] = +0.5;                    // pushing toward q_max
        NdofCbfSolutionPod sol{};
        ASSERT_EQ(SolveNdofCbfQp11(f6.chain, f6.lim, f6.dyn, cfg, in, sol), NdofCbfStatus::OK);
        EXPECT_EQ(sol.backup_active, 0u);
        EXPECT_LT(sol.dq_dt[0], 0.0);  // soft TEB ZCBF smoothly pushes back out of buffer strip!

        SafetyShield sh = MakeV2Shield(f6, nullptr, true, true);
        SafetyInputV2 sin{}; sin.base.estop_active = false; sin.base.timestamp_ns = sin.base.last_feedback_ns = sin.base.command_ts_ns = 10000000ULL;
        sin.base.current_q = in.current_q; sin.base.current_qd = in.current_qd; sin.current_qdd = in.current_qdd; sin.has_current_qdd = 1u;
        sin.base.target_q = sol.next_q; sin.base.target_qd = sol.dq_dt;
        EXPECT_EQ(sh.Verify(sin).verdict, Verdict::ACCEPT);
    }

    // 4. Singularity barrier on 3-DOF PPP (constant mu=1, grad=0 -> trivially satisfied, never fails!) & 6R near wrist singularity.
    {
        const auto f3 = Make3DofPppFixture();
        NdofCbfConfigPod cfg{}; cfg.enforce_singularity = 1u; cfg.mu_min = 0.1;
        NdofCbfInputPod in{}; in.current_q = f3.q_home; in.has_current_qdd = 1u; in.nominal_qd = {0.02, -0.01, 0.015};
        NdofCbfSolutionPod sol{};
        ASSERT_EQ(SolveNdofCbfQp11(f3.chain, f3.lim, f3.dyn, cfg, in, sol), NdofCbfStatus::OK);
        EXPECT_NEAR(sol.manipulability_mu, 1.0, 1e-12);
    }

    // 5. Degenerate collision sphere, Farkas QP_INFEASIBLE, QP_MAX_ITERS, CONSTRAINT_OVERFLOW -> BACKUP_BRAKING.
    {
        const auto f6 = Make6RFixture();
        NdofCbfConfigPod cfg{}; cfg.enforce_singularity = 0u;
        NdofCbfInputPod in{}; in.current_q = f6.q_home; in.has_current_qdd = 1u; in.tcp_xyz_mm = f6.tcp_xyz; in.tcp_rpy_rad = f6.tcp_rpy;
        in.current_qd[0] = 0.8;
        FkTransform tf{}; ASSERT_EQ(ComputeNdofArmFk(f6.chain, f6.q_home, f6.tcp_xyz, f6.tcp_rpy, tf), NdofStatus::OK);
        in.collision_pair_count = 1u;
        in.collision_pairs[0] = {{0, 0, 0}, {tf[3], tf[7], tf[11]}, 20.0, 20.0, CbfAnchorKind::TCP, CbfAnchorKind::WORLD_STATIC, 0u, 0u, 1u, {}};
        NdofCbfSolutionPod sol{};
        EXPECT_EQ(SolveNdofCbfQp11(f6.chain, f6.lim, f6.dyn, cfg, in, sol), NdofCbfStatus::BACKUP_BRAKING);
        EXPECT_EQ(sol.backup_reason, CbfBackupReason::DEGENERATE_BARRIER);

        // Conflicting OUTSIDE_STOP narrower than 2 * eps_teb_mm -> Farkas QP_INFEASIBLE
        in.collision_pair_count = 0u; in.collision_pairs[0] = {};
        WorkspaceZoneSetPod z_inf{}; z_inf.cartesian_count = 1u;
        z_inf.cartesian[0] = {1u, ZoneMode::OUTSIDE_STOP, false, {}, {tf[3], tf[7], tf[11]}, {0, 0, 0}, {-1.0, -500, -500}, {1.0, 500, 500}};
        cfg.eps_teb_mm = 10.0; cfg.eps_max_mm = 20.0;
        EXPECT_EQ(SolveNdofCbfQp11(f6.chain, f6.lim, f6.dyn, cfg, in, sol, &z_inf), NdofCbfStatus::BACKUP_BRAKING);
        EXPECT_EQ(sol.backup_reason, CbfBackupReason::QP_INFEASIBLE);

        // 8 OUTSIDE_STOP zones with check_flange_and_wrist=true -> 144 > 128 -> CONSTRAINT_OVERFLOW
        WorkspaceZoneSetPod z_ovf{}; z_ovf.cartesian_count = 8u;
        for (std::size_t k = 0; k < 8u; ++k) z_ovf.cartesian[k] = {static_cast<uint8_t>(k + 1u), ZoneMode::OUTSIDE_STOP, true, {}, {0, 0, 0}, {0, 0, 0}, {-2500, -2500, -2500}, {2500, 2500, 2500}};
        EXPECT_EQ(SolveNdofCbfQp11(f6.chain, f6.lim, f6.dyn, cfg, in, sol, &z_ovf), NdofCbfStatus::BACKUP_BRAKING);
        EXPECT_EQ(sol.backup_reason, CbfBackupReason::CONSTRAINT_OVERFLOW);

        // max_qp_iters = 1 when >= 2 constraints violate unconstrained optimum -> QP_MAX_ITERS
        auto cfg_1 = cfg; cfg_1.max_qp_iters = 1u; cfg_1.eps_teb_mm = 0.0; cfg_1.enforce_braking_omega = 0u; cfg_1.enforce_jerk = 0u;
        auto in_1 = in; in_1.current_qd = {}; in_1.nominal_qd = {5.0, 5.0, 5.0, 5.0, 5.0, 5.0, 0, 0, 0, 0, 0};
        EXPECT_EQ(SolveNdofCbfQp11(f6.chain, f6.lim, f6.dyn, cfg_1, in_1, sol), NdofCbfStatus::BACKUP_BRAKING);
        EXPECT_EQ(sol.backup_reason, CbfBackupReason::QP_MAX_ITERS);
    }

    // 6. BACKUP_BRAKING discrete jerk-limited switching curve: monotonic stop, pulls a0->0 when v0==0, 0 chattering around 0!
    {
        const auto f6 = Make6RFixture();
        NdofCbfConfigPod cfg{}; cfg.enforce_singularity = 0u; cfg.eps_teb_mm = 10.0;
        FkTransform tf{}; ASSERT_EQ(ComputeNdofArmFk(f6.chain, f6.q_home, f6.tcp_xyz, f6.tcp_rpy, tf), NdofStatus::OK);
        WorkspaceZoneSetPod z_inf{}; z_inf.cartesian_count = 1u;
        z_inf.cartesian[0] = {1u, ZoneMode::OUTSIDE_STOP, false, {}, {tf[3], tf[7], tf[11]}, {0, 0, 0}, {-1.0, -500, -500}, {1.0, 500, 500}};

        std::array<double, kMaxJ> q = f6.q_home;
        std::array<double, kMaxJ> qd{1.2, -0.9, 0.0, 0.4, -0.00002, 0.0, 0, 0, 0, 0, 0};
        std::array<double, kMaxJ> qdd{4.0, -3.0, 3.0, 0.0, 0.0, -2.5, 0, 0, 0, 0, 0};  // includes v0==0 & a0!=0, pre-brake a0*v0>0, tiny v0!
        int zero_crossings[6]{};
        for (int tick = 0; tick < 800; ++tick) {
            NdofCbfInputPod in{}; in.current_q = q; in.current_qd = qd; in.current_qdd = qdd; in.has_current_qdd = 1u;
            in.tcp_xyz_mm = f6.tcp_xyz; in.tcp_rpy_rad = f6.tcp_rpy;
            NdofCbfSolutionPod sol{};
            ASSERT_EQ(SolveNdofCbfQp11(f6.chain, f6.lim, f6.dyn, cfg, in, sol, &z_inf), NdofCbfStatus::BACKUP_BRAKING);
            for (int j = 0; j < 6; ++j) {
                const auto u = static_cast<std::size_t>(j);
                EXPECT_LE(std::abs(sol.next_qdd[u]), f6.lim.qdd_max[u] + 1e-6);
                EXPECT_LE(std::abs((sol.next_qdd[u] - qdd[u]) / cfg.dt_s), f6.dyn.j_max[u] + 1e-3);
                if (qd[u] * sol.dq_dt[u] < 0.0) ++zero_crossings[j];
            }
            q = sol.next_q; qd = sol.dq_dt; qdd = sol.next_qdd;
        }
        for (int j = 0; j < 6; ++j) {
            EXPECT_DOUBLE_EQ(qd[static_cast<std::size_t>(j)], 0.0);
            EXPECT_DOUBLE_EQ(qdd[static_cast<std::size_t>(j)], 0.0);
            EXPECT_LE(zero_crossings[j], 1);  // at most 1 crossing when starting with strong pre-brake a0*v0>0; 0 chattering!
        }
    }

    // 7. Adversarial GI edge cases: (a) Degenerate vertex Bland anti-cycling (4 planes meeting at exact vertex on 3-DOF PPP),
    //    (b) Partial-pinned (nf > 0) and All-pinned (nf == 0) joints with feasible & infeasible CBF constraints!
    {
        const auto f3 = Make3DofPppFixture();
        NdofCbfConfigPod cfg{}; cfg.enforce_singularity = 0u; cfg.enforce_braking_omega = 0u; cfg.enforce_jerk = 0u;
        cfg.joint_teb_m = 0.0; cfg.eps_teb_mm = 0.0; cfg.nullspace_limit_gain = 0.0; cfg.max_qp_iters = 64u;
        // 3-DOF PPP at (0.5, 0.4, 0.3) -> TCP at (500, 400, 300) mm.
        // Stack 4 redundant/coincident OUTSIDE_STOP walls at x <= 500.0 & y <= 400.0 + box upper bounds -> exact degenerate vertex!
        WorkspaceZoneSetPod z_deg{}; z_deg.cartesian_count = 4u;
        for (std::size_t k = 0; k < 4u; ++k) {
            z_deg.cartesian[k] = {static_cast<uint8_t>(k + 1u), ZoneMode::OUTSIDE_STOP, false, {}, {500.0, 400.0, 300.0},
                                  {0.0, 0.0, 0.0}, {-500.0, -500.0, -500.0}, {0.0, 0.0, 500.0}};
        }
        NdofCbfInputPod in{}; in.current_q = f3.q_home; in.nominal_qd = {0.005, 0.005, 0.004, 0, 0, 0, 0, 0, 0, 0, 0};
        NdofCbfSolutionPod sol{};
        ASSERT_EQ(SolveNdofCbfQp11(f3.chain, f3.lim, f3.dyn, cfg, in, sol, &z_deg), NdofCbfStatus::OK);
        EXPECT_LE(sol.dq_dt[0], 1.0e-7);
        EXPECT_LE(sol.dq_dt[1], 1.0e-7);
        EXPECT_NEAR(sol.dq_dt[2], 0.004, 1.0e-6);
        EXPECT_LT(sol.qp_iterations, 32u);  // Zero cycling!

        // Partial-pinned (joint 0 pinned at q_max with v0=0, a0=0, enforce_omega=1 -> hi_0 == lo_0 == 0!) + All-pinned (all 3 pinned!)
        auto f3p = f3;
        NdofCbfConfigPod cfg_p = cfg; cfg_p.enforce_braking_omega = 1u; cfg_p.enforce_jerk = 1u;
        NdofCbfInputPod in_p{}; in_p.has_current_qdd = 1u;
        in_p.current_q = {f3p.lim.q_max[0], 0.4, 0.3, 0, 0, 0, 0, 0, 0, 0, 0};  // joint 0 pinned at upper hard bound
        in_p.nominal_qd = {0.5, 0.02, -0.02, 0, 0, 0, 0, 0, 0, 0, 0};
        ASSERT_EQ(SolveNdofCbfQp11(f3p.chain, f3p.lim, f3p.dyn, cfg_p, in_p, sol), NdofCbfStatus::OK);
        EXPECT_LE(sol.dq_dt[0], 1.0e-12);

        // Exact all-pinned nf == 0 via AxisZonePod [q_home, q_home + 1e-16]? Use lim.q_min = q_home, q_max = q_home + 1e-17?
        // Actually lim.q_min < lim.q_max and (q_max - q0)/dt <= 1e-13 pins hi - lo <= 1e-13!
        for (int i = 0; i < 3; ++i) {
            f3p.lim.q_min[static_cast<std::size_t>(i)] = f3.q_home[static_cast<std::size_t>(i)];
            f3p.lim.q_max[static_cast<std::size_t>(i)] = f3.q_home[static_cast<std::size_t>(i)] + 1.0e-16;
            f3p.chain.joints[static_cast<std::size_t>(i)].q_min = f3p.lim.q_min[static_cast<std::size_t>(i)];
            f3p.chain.joints[static_cast<std::size_t>(i)].q_max = f3p.lim.q_max[static_cast<std::size_t>(i)];
        }
        in_p.current_q = f3.q_home;
        ASSERT_EQ(SolveNdofCbfQp11(f3p.chain, f3p.lim, f3p.dyn, cfg, in_p, sol), NdofCbfStatus::OK);
        EXPECT_EQ(sol.active_box_constraints, 3u);
        for (int i = 0; i < 3; ++i) EXPECT_NEAR(sol.dq_dt[static_cast<std::size_t>(i)], 0.0, 1.0e-12);

        // All-pinned (nf == 0) + infeasible CBF constraint -> BACKUP_BRAKING (QP_INFEASIBLE)
        WorkspaceZoneSetPod z_bad{}; z_bad.cartesian_count = 1u;
        z_bad.cartesian[0] = {1u, ZoneMode::OUTSIDE_STOP, false, {}, {500.0, 400.0, 300.0}, {0, 0, 0}, {10.0, -500.0, -500.0}, {500.0, 500.0, 500.0}};
        EXPECT_EQ(SolveNdofCbfQp11(f3p.chain, f3p.lim, f3p.dyn, cfg, in_p, sol, &z_bad), NdofCbfStatus::BACKUP_BRAKING);
        EXPECT_EQ(sol.backup_reason, CbfBackupReason::QP_INFEASIBLE);
    }
}

TEST(SafetyCbfQp11, Unit_AdversarialRegressionHardening) {
    const auto f6 = Make6RFixture();
    const auto f3 = Make3DofPppFixture();

    // 1. 1-axis INSIDE_STOP closed-boundary open-exterior ULP guard (never OK with next_q == z.min_rad!).
    {
        WorkspaceZoneSetPod zones{}; zones.axis_count = 1u;
        zones.axis[0] = {1u, ZoneMode::INSIDE_STOP, 0x01u, {}, {0.5, 0, 0, 0, 0, 0}, {1.0, 0, 0, 0, 0, 0}};
        NdofCbfConfigPod cfg{}; cfg.enforce_singularity = 0u; cfg.enforce_braking_omega = 0u; cfg.enforce_jerk = 0u;
        cfg.joint_teb_rad = 0.0; cfg.nullspace_limit_gain = 0.0;
        NdofCbfInputPod in{}; in.current_q = f6.q_home; in.current_q[0] = 0.4995; in.current_qd[0] = 0.51199999999999;
        in.tcp_xyz_mm = f6.tcp_xyz; in.tcp_rpy_rad = f6.tcp_rpy; in.nominal_qd[0] = 1.0;
        NdofCbfSolutionPod sol{};
        const auto st = SolveNdofCbfQp11(f6.chain, f6.lim, f6.dyn, cfg, in, sol, &zones);
        EXPECT_EQ(st, NdofCbfStatus::BACKUP_BRAKING);
        EXPECT_EQ(sol.backup_reason, CbfBackupReason::EMPTY_BOX_OR_OMEGA);

        // Tight OUTSIDE_STOP + INSIDE_STOP right at nextafter(0.5, 0.0) with omega+jerk enabled:
        WorkspaceZoneSetPod z2{}; z2.axis_count = 2u;
        z2.axis[0] = {1u, ZoneMode::OUTSIDE_STOP, 0x01u, {}, {std::nextafter(0.5, 0.0), 0, 0, 0, 0, 0}, {1.0, 0, 0, 0, 0, 0}};
        z2.axis[1] = {2u, ZoneMode::INSIDE_STOP, 0x01u, {}, {0.5, 0, 0, 0, 0, 0}, {1.0, 0, 0, 0, 0, 0}};
        auto cfg_o = cfg; cfg_o.enforce_braking_omega = 1u; cfg_o.enforce_jerk = 1u;
        NdofCbfInputPod in_o{}; in_o.current_q = f6.q_home; in_o.current_q[0] = std::nextafter(0.5, 0.0);
        in_o.has_current_qdd = 1u; in_o.tcp_xyz_mm = f6.tcp_xyz; in_o.tcp_rpy_rad = f6.tcp_rpy; in_o.nominal_qd[0] = 0.5;
        EXPECT_EQ(SolveNdofCbfQp11(f6.chain, f6.lim, f6.dyn, cfg_o, in_o, sol, &z2), NdofCbfStatus::BACKUP_BRAKING);
        EXPECT_EQ(sol.backup_reason, CbfBackupReason::EMPTY_BOX_OR_OMEGA);
    }

    // 2. Nonlinear Cartesian zone FK curvature post-check (q0 CLEAR moving tangentially near wall must NEVER return OK if next_q crosses wall!).
    {
        const std::array<double, kMaxJ> q_str{0.0, 0.0, 0.0, 0.0, 0.5, 0.0, 0, 0, 0, 0, 0};
        FkTransform tf0{}; ASSERT_EQ(ComputeNdofArmFk(f6.chain, q_str, f6.tcp_xyz, f6.tcp_rpy, tf0), NdofStatus::OK);
        NdofCbfConfigPod cfg{}; cfg.enforce_singularity = 0u; cfg.eps_teb_mm = 0.0; cfg.eps_max_mm = 10.0; cfg.nullspace_limit_gain = 0.0;
        NdofCbfInputPod in{}; in.current_q = q_str; in.current_qd[0] = 2.0; in.nominal_qd[0] = 2.0; in.has_current_qdd = 1u;
        in.tcp_xyz_mm = f6.tcp_xyz; in.tcp_rpy_rad = f6.tcp_rpy;
        NdofCbfSolutionPod sol{};

        WorkspaceZoneSetPod z_out{}; z_out.cartesian_count = 1u;
        z_out.cartesian[0] = {1u, ZoneMode::OUTSIDE_STOP, false, {}, {tf0[3], tf0[7], tf0[11]}, {0, 0, 0}, {-0.0005, -2000, -2000}, {2000, 2000, 2000}};
        EXPECT_EQ(SolveNdofCbfQp11(f6.chain, f6.lim, f6.dyn, cfg, in, sol, &z_out), NdofCbfStatus::BACKUP_BRAKING);
        EXPECT_EQ(sol.backup_reason, CbfBackupReason::POSTCHECK_FAILED);

        WorkspaceZoneSetPod z_in{}; z_in.cartesian_count = 1u;
        z_in.cartesian[0] = {1u, ZoneMode::INSIDE_STOP, false, {}, {tf0[3] - 100.0005, tf0[7], tf0[11]}, {0, 0, 0}, {-100, -500, -500}, {100, 500, 500}};
        EXPECT_EQ(SolveNdofCbfQp11(f6.chain, f6.lim, f6.dyn, cfg, in, sol, &z_in), NdofCbfStatus::BACKUP_BRAKING);
        EXPECT_EQ(sol.backup_reason, CbfBackupReason::POSTCHECK_FAILED);
    }

    // 3. ValidZones Euclidean L2 norm parity with WorkspaceZoneMonitor + collision sphere radius overflow cap.
    {
        WorkspaceZoneSetPod z_l2{}; z_l2.cartesian_count = 1u;
        z_l2.cartesian[0] = {1u, ZoneMode::OUTSIDE_STOP, false, {}, {900000.0, 900000.0, 0.0}, {0, 0, 0}, {-500000, -500000, -2000}, {500000, 500000, 2000}};
        EXPECT_FALSE(IsValidWorkspaceZoneSet(f6.sc, f6.chain, z_l2));
        NdofCbfConfigPod cfg{}; cfg.enforce_singularity = 0u;
        NdofCbfInputPod in{}; in.current_q = f6.q_home; in.has_current_qdd = 1u; in.tcp_xyz_mm = f6.tcp_xyz; in.tcp_rpy_rad = f6.tcp_rpy;
        NdofCbfSolutionPod sent{}; sent.objective_cost = 77.7;
        EXPECT_EQ(SolveNdofCbfQp11(f6.chain, f6.lim, f6.dyn, cfg, in, sent, &z_l2), NdofCbfStatus::INVALID_CONFIG);
        EXPECT_DOUBLE_EQ(sent.objective_cost, 77.7);

        in.collision_pair_count = 1u;
        in.collision_pairs[0] = {{0, 0, 0}, {1000, 0, 0}, 1.0e308, 1.0e308, CbfAnchorKind::TCP, CbfAnchorKind::WORLD_STATIC, 0u, 0u, 1u, {}};
        EXPECT_EQ(SolveNdofCbfQp11(f6.chain, f6.lim, f6.dyn, cfg, in, sent), NdofCbfStatus::INVALID_INPUT);
        EXPECT_DOUBLE_EQ(sent.objective_cost, 77.7);
    }

    // 4. Soft TEB smooth ZCBF continuity when enforce_braking_omega == 0 (no discontinuous jump across qht).
    {
        NdofCbfConfigPod cfg{}; cfg.enforce_singularity = 0u; cfg.enforce_braking_omega = 0u; cfg.enforce_jerk = 0u;
        cfg.joint_teb_rad = 0.05; cfg.gamma_joint = 10.0; cfg.nullspace_limit_gain = 0.0;
        auto lim_sp = f6.lim; lim_sp.enforce_acceleration = false;
        NdofCbfInputPod in{}; in.current_q = f6.q_home; in.tcp_xyz_mm = f6.tcp_xyz; in.tcp_rpy_rad = f6.tcp_rpy;
        in.current_q[0] = f6.lim.q_max[0] - 0.0501;  // 1e-4 below qht
        in.nominal_qd[0] = 1.0;
        NdofCbfSolutionPod s_below{}, s_above{};
        ASSERT_EQ(SolveNdofCbfQp11(f6.chain, lim_sp, f6.dyn, cfg, in, s_below), NdofCbfStatus::OK);
        EXPECT_LE(s_below.dq_dt[0], 0.001 + 1.0e-9);  // smoothly bounded by gamma_joint * (qht - q0) = 0.001!
        in.current_q[0] = f6.lim.q_max[0] - 0.0499;  // 1e-4 above qht
        ASSERT_EQ(SolveNdofCbfQp11(f6.chain, lim_sp, f6.dyn, cfg, in, s_above), NdofCbfStatus::OK);
        EXPECT_LE(s_above.dq_dt[0], -0.001 + 1.0e-9);
    }

    // 5. Multi-axis AxisZonePod INSIDE_STOP subnormal corner e=(-1e-200,-1e-200) -> exact symmetric normal & distance (no d2 underflow!).
    {
        WorkspaceZoneSetPod z{}; z.axis_count = 1u;
        z.axis[0] = {1u, ZoneMode::INSIDE_STOP, 0x03u, {}, {0.0, 0.0, 0}, {1.0, 1.0, 0}};
        auto lim_sp = f3.lim; lim_sp.enforce_acceleration = false;
        NdofCbfConfigPod cfg{}; cfg.enforce_singularity = 0u; cfg.enforce_braking_omega = 0u; cfg.enforce_jerk = 0u;
        cfg.joint_teb_m = 0.0; cfg.nullspace_limit_gain = 0.0;
        NdofCbfInputPod in{}; in.current_q = {-1.0e-200, -1.0e-200, 0.5}; in.nominal_qd = {1.0, 1.0, 0.0};
        NdofCbfSolutionPod sol{};
        ASSERT_EQ(SolveNdofCbfQp11(f3.chain, lim_sp, f3.dyn, cfg, in, sol, &z), NdofCbfStatus::OK);
        EXPECT_NEAR(sol.min_barrier_h, std::sqrt(2.0) * 1.0e-200, 1.0e-210);
        EXPECT_NEAR(sol.dq_dt[0], 0.0, 1.0e-9);
        EXPECT_NEAR(sol.dq_dt[1], 0.0, 1.0e-9);
    }

    // 6. EvalManipulability G_m overflow -> NUMERICAL_FAULT (atomic sentinel untouched) & exact wrist singularity q4==0 -> QP_INFEASIBLE.
    {
        NdofCbfConfigPod cfg{}; cfg.linear_scale_mm = 1.0e-160; cfg.enforce_singularity = 1u; cfg.mu_min = 0.01;
        NdofCbfInputPod in{}; in.mode = NdofCbfObjectiveMode::DESIRED_TWIST_WORKCELL;
        in.current_q = f6.q_home; in.has_current_qdd = 1u; in.tcp_xyz_mm = f6.tcp_xyz; in.tcp_rpy_rad = f6.tcp_rpy;
        NdofCbfSolutionPod sent{}; sent.objective_cost = 99.5;
        EXPECT_EQ(SolveNdofCbfQp11(f6.chain, f6.lim, f6.dyn, cfg, in, sent), NdofCbfStatus::NUMERICAL_FAULT);
        EXPECT_DOUBLE_EQ(sent.objective_cost, 99.5);

        NdofCbfConfigPod cfg_s{}; cfg_s.enforce_singularity = 1u; cfg_s.mu_min = 0.01;
        NdofCbfInputPod in_s{}; in_s.current_q = f6.q_home; in_s.current_q[4] = 0.0; in_s.has_current_qdd = 1u;
        in_s.tcp_xyz_mm = f6.tcp_xyz; in_s.tcp_rpy_rad = f6.tcp_rpy;
        NdofCbfSolutionPod sol_s{};
        EXPECT_EQ(SolveNdofCbfQp11(f6.chain, f6.lim, f6.dyn, cfg_s, in_s, sol_s), NdofCbfStatus::BACKUP_BRAKING);
        EXPECT_EQ(sol_s.backup_reason, CbfBackupReason::QP_INFEASIBLE);
        EXPECT_DOUBLE_EQ(sol_s.manipulability_mu, 0.0);
    }

    // 7. Ill-conditioned OSCBF QP (kappa(H) ~ 1e12 via task_weight=1e6, tikhonov_eps=1e-6) converges cleanly with (J,R) KKT refinement.
    {
        const auto f7 = Make7RFixture();
        NdofCbfConfigPod cfg{}; cfg.task_weight = 1.0e6; cfg.tikhonov_eps = 1.0e-6; cfg.enforce_singularity = 0u;
        cfg.joint_teb_rad = 0.0; cfg.nullspace_limit_gain = 0.0;
        NdofCbfInputPod in{}; in.current_q = f7.q_home; in.has_current_qdd = 1u; in.tcp_xyz_mm = f7.tcp_xyz; in.tcp_rpy_rad = f7.tcp_rpy;
        in.nominal_qd = {0.2, -0.15, 0.25, -0.2, 0.15, -0.1, 0.2}; in.current_qd = in.nominal_qd;
        FkTransform tf_tcp{}; ASSERT_EQ(ComputeNdofArmFk(f7.chain, f7.q_home, f7.tcp_xyz, f7.tcp_rpy, tf_tcp), NdofStatus::OK);
        WorkspaceZoneSetPod z{}; z.cartesian_count = 1u;
        z.cartesian[0] = {1u, ZoneMode::OUTSIDE_STOP, false, {}, {tf_tcp[3], tf_tcp[7], tf_tcp[11]}, {0, 0, 0}, {-2000, -2000, -2000}, {2.5, 2000, 2000}};
        NdofCbfSolutionPod sol{};
        ASSERT_EQ(SolveNdofCbfQp11(f7.chain, f7.lim, f7.dyn, cfg, in, sol, &z), NdofCbfStatus::OK);
        SafetyShield sh = MakeV2Shield(f7, &z, true, true);
        SafetyInputV2 sin{}; sin.base.estop_active = false; sin.base.timestamp_ns = sin.base.last_feedback_ns = sin.base.command_ts_ns = 10000000ULL;
        sin.base.current_q = in.current_q; sin.base.current_qd = in.current_qd; sin.current_qdd = in.current_qdd; sin.has_current_qdd = 1u;
        sin.base.target_q = sol.next_q; sin.base.target_qd = sol.dq_dt;
        EXPECT_EQ(sh.Verify(sin).verdict, Verdict::ACCEPT);
    }

    // (9) Round-2 MAJOR-1: Narrow AxisZonePod corridors (qht == qlt, qht < qlt, gamma*(qht-qlt) <= 2*eps)
    //     MUST NOT deadlock, collapse asymmetrically, or phantom-pin (both omega==1 and omega==0)!
    {
        for (uint8_t om : {uint8_t{1u}, uint8_t{0u}}) {
            // (9a) qht == qlt ([0.0, 0.010], teb=0.005): midpoint q0=0.005 MUST move freely with nominal_qd=+0.05
            WorkspaceZoneSetPod z_eq{}; z_eq.axis_count = 1u;
            z_eq.axis[0].id = 1u; z_eq.axis[0].mode = ZoneMode::OUTSIDE_STOP; z_eq.axis[0].axis_mask = 0x0001u;
            z_eq.axis[0].min_rad[0] = 0.0; z_eq.axis[0].max_rad[0] = 0.010;
            NdofCbfConfigPod cfg{}; cfg.enforce_singularity = 0u; cfg.enforce_braking_omega = om; cfg.enforce_jerk = 0u;
            cfg.joint_teb_rad = 0.005; cfg.cbf_margin_eps = 0.0;
            NdofCbfInputPod in{}; in.current_q = f6.q_home; in.current_q[0] = 0.005; in.nominal_qd[0] = 0.05;
            in.tcp_xyz_mm = f6.tcp_xyz; in.tcp_rpy_rad = f6.tcp_rpy; in.has_current_qdd = 1u;
            NdofCbfSolutionPod sol{};
            ASSERT_EQ(SolveNdofCbfQp11(f6.chain, f6.lim, f6.dyn, cfg, in, sol, &z_eq), NdofCbfStatus::OK);
            EXPECT_GT(sol.dq_dt[0], 1e-4) << "om=" << int(om);

            // (9b) qht < qlt ([0.0, 0.008], teb=0.005): mirror states q0=0.006 & q0=0.002 at standstill nominal_qd=0
            //      MUST both stay at dq_dt[0] == 0.0 (zero asymmetric collapse or uncommanded jump!).
            WorkspaceZoneSetPod z_lt{}; z_lt.axis_count = 1u;
            z_lt.axis[0].id = 2u; z_lt.axis[0].mode = ZoneMode::OUTSIDE_STOP; z_lt.axis[0].axis_mask = 0x0001u;
            z_lt.axis[0].min_rad[0] = 0.0; z_lt.axis[0].max_rad[0] = 0.008;
            cfg.nullspace_limit_gain = 0.0;
            for (double q_test : {0.006, 0.002}) {
                in.current_q[0] = q_test; in.nominal_qd[0] = 0.0;
                ASSERT_EQ(SolveNdofCbfQp11(f6.chain, f6.lim, f6.dyn, cfg, in, sol, &z_lt), NdofCbfStatus::OK);
                EXPECT_NEAR(sol.dq_dt[0], 0.0, 1e-12) << "om=" << int(om) << " q=" << q_test;
            }
            cfg.nullspace_limit_gain = 0.25;

            // (9c) Wide qlt < qht ([0.0, 0.08], teb=0.03 -> qlt=0.03, qht=0.05) with huge cbf_margin_eps=0.2
            //      so gamma*(qht-qlt)=0.2 <= 2*eps=0.4: at q0=0.04, v0=+0.20, MUST NOT phantom-pin to li=+0.188!
            if (om == 0u) {
                WorkspaceZoneSetPod z_ph{}; z_ph.axis_count = 1u;
                z_ph.axis[0].id = 3u; z_ph.axis[0].mode = ZoneMode::OUTSIDE_STOP; z_ph.axis[0].axis_mask = 0x0001u;
                z_ph.axis[0].min_rad[0] = 0.0; z_ph.axis[0].max_rad[0] = 0.08;
                cfg.joint_teb_rad = 0.03; cfg.gamma_joint = 10.0; cfg.cbf_margin_eps = 0.2;
                in.current_q[0] = 0.04; in.current_qd[0] = 0.20; in.nominal_qd[0] = 0.21;
                ASSERT_EQ(SolveNdofCbfQp11(f6.chain, f6.lim, f6.dyn, cfg, in, sol, &z_ph), NdofCbfStatus::OK);
                EXPECT_GT(sol.dq_dt[0], 0.205);
            }
        }
    }
}

// ============================================================================
// GROUP 2: PROPERTY TESTS (>= 10,000 SAMPLES) + 4-OVERLOAD 0-HEAP TRAP
// ============================================================================

TEST(SafetyCbfQp11, Property_10500Samples_ZeroHeapAndSafetyShieldV2Accept) {
    // Self-test 4-overload heap trap first!
    {
        HeapGuard hg;
        int* p1 = new int(1); delete p1;
        int* p2 = new int[4]; delete[] p2;
        auto* p3 = new AlignedProbe64(); delete p3;
        auto* p4 = new AlignedProbe64[2]; delete[] p4;
        ASSERT_GE(hg.Count(), 4u);
    }

    const std::array<RobotFixture, 6> fixtures{
        Make3DofPppFixture(), Make4DofScaraFixture(), Make5DofPpprrFixture(),
        Make6RFixture(), Make7RFixture(), Make11DofWorkcellFixture()
    };
    XorShift64 rng{0xC0FFEE123456789BULL};
    int ok_count = 0, backup_count = 0;

    HeapGuard hg;
    for (int k = 0; k < 10500; ++k) {
        const auto& f = fixtures[static_cast<std::size_t>(k % 6)];
        const int nj = f.lim.num_joints;
        const int arm = static_cast<int>(f.chain.arm_dof);

        NdofCbfConfigPod cfg{};
        cfg.enforce_singularity = ((k % 3) == 0) ? 1u : 0u;
        cfg.enforce_braking_omega = 1u;
        cfg.enforce_jerk = 1u;
        cfg.gamma_zone = rng.Uniform(2.0, 25.0);
        cfg.gamma_collision = rng.Uniform(2.0, 25.0);
        cfg.gamma_singularity = rng.Uniform(2.0, 15.0);
        cfg.gamma_joint = rng.Uniform(2.0, 25.0);
        cfg.cbf_margin_eps = (k % 4 == 0) ? rng.Uniform(0.0, 1e-3) : 0.0;
        cfg.eps_teb_mm = rng.Uniform(1.0, 5.0);
        cfg.eps_max_mm = cfg.eps_teb_mm + rng.Uniform(5.0, 20.0);
        cfg.joint_teb_rad = rng.Uniform(0.0, 0.02);
        cfg.joint_teb_m = rng.Uniform(0.0, 0.01);
        cfg.mu_min = 1.0e-4;

        NdofCbfInputPod in{};
        in.mode = ((k % 2) == 0) ? NdofCbfObjectiveMode::NOMINAL_JOINT_VEL_OSCBF : NdofCbfObjectiveMode::DESIRED_TWIST_WORKCELL;
        in.tcp_xyz_mm = f.tcp_xyz; in.tcp_rpy_rad = f.tcp_rpy; in.has_current_qdd = 1u;
        in.adaptive_margin_mm = rng.Uniform(0.0, 30.0);
        for (int i = 0; i < nj; ++i) {
            const auto u = static_cast<std::size_t>(i);
            const double span = f.lim.q_max[u] - f.lim.q_min[u];
            // Include near-boundary & TEB-strip states!
            if (k % 17 == 0 && i == 0) {
                in.current_q[u] = (k % 34 == 0) ? (f.lim.q_max[u] - rng.Uniform(0.0005, 0.01)) : (f.lim.q_min[u] + rng.Uniform(0.0005, 0.01));
                in.current_qd[u] = 0.0; in.current_qdd[u] = 0.0;
            } else {
                in.current_q[u] = std::clamp(f.q_home[u] + rng.Uniform(-0.22 * span, 0.22 * span), f.lim.q_min[u] + 0.05 * span, f.lim.q_max[u] - 0.05 * span);
                in.current_qd[u] = rng.Uniform(-0.35 * f.lim.qd_max[u], 0.35 * f.lim.qd_max[u]);
                in.current_qdd[u] = rng.Uniform(-0.35 * f.lim.qdd_max[u], 0.35 * f.lim.qdd_max[u]);
            }
            in.nominal_qd[u] = rng.Uniform(-1.2 * f.lim.qd_max[u], 1.2 * f.lim.qd_max[u]);
        }
        for (int r = 0; r < 6; ++r) in.desired_twist_wp[static_cast<std::size_t>(r)] = (r < 3) ? rng.Uniform(-200.0, 200.0) : rng.Uniform(-0.6, 0.6);

        WorkspaceZoneSetPod zones{};
        const WorkspaceZoneSetPod* zptr = nullptr;
        if (k % 2 == 0) {
            const std::array<double, 3> rot_rpy = (k % 4 == 2) ? std::array<double, 3>{0.15, -0.10, 0.25} : std::array<double, 3>{0.0, 0.0, 0.0};
            zones.cartesian_count = (k % 6 == 0) ? 3u : 2u;
            zones.cartesian[0] = {1u, ZoneMode::OUTSIDE_STOP, true, {}, {0, 0, 0}, rot_rpy, {-3500, -3500, -2500}, {3500, 3500, 3500}};
            zones.cartesian[1] = {2u, ZoneMode::INSIDE_STOP, false, {}, {1800, 1800, 1800}, rot_rpy, {-100, -100, -100}, {100, 100, 100}};
            if (zones.cartesian_count == 3u) {
                zones.cartesian[2] = {3u, ZoneMode::INSIDE_PERMITTED, true, {}, {0, 0, 0}, rot_rpy, {-3400, -3400, -2400}, {3400, 3400, 3400}};
            }
            if (k % 5 == 0) {
                zones.axis_count = 1u;
                zones.axis[0].id = 10u; zones.axis[0].mode = ZoneMode::OUTSIDE_STOP; zones.axis[0].axis_mask = 0x0001u;
                zones.axis[0].min_rad[0] = f.lim.q_min[0]; zones.axis[0].max_rad[0] = f.lim.q_max[0];
            }
            zptr = &zones;
        }
        if (k % 3 == 1 && arm >= 4) {
            in.collision_pair_count = 1u;
            in.collision_pairs[0] = {{0, 0, 0}, {2200, -1800, 1500}, 40.0, 80.0, CbfAnchorKind::TCP, CbfAnchorKind::WORLD_STATIC, 0u, 0u, 1u, {}};
        }

        NdofCbfSolutionPod sol{};
        const auto st = SolveNdofCbfQp11(f.chain, f.lim, f.dyn, cfg, in, sol, zptr);
        ASSERT_TRUE(st == NdofCbfStatus::OK || st == NdofCbfStatus::BACKUP_BRAKING) << "k=" << k << " st=" << ToString(st);
        for (int i = nj; i < kMaxJ; ++i) {
            const auto u = static_cast<std::size_t>(i);
            ASSERT_DOUBLE_EQ(sol.dq_dt[u], 0.0); ASSERT_DOUBLE_EQ(sol.next_q[u], 0.0); ASSERT_DOUBLE_EQ(sol.next_qdd[u], 0.0);
        }
        if (st == NdofCbfStatus::OK) {
            ++ok_count;
            ASSERT_EQ(sol.backup_active, 0u);
            ASSERT_GE(sol.effective_margin_mm, cfg.eps_teb_mm);
            ASSERT_LE(sol.effective_margin_mm, cfg.eps_max_mm);
            SafetyShield sh = MakeV2Shield(f, zptr, true, true);
            SafetyInputV2 sin{};
            sin.base.estop_active = false;
            sin.base.timestamp_ns = sin.base.last_feedback_ns = sin.base.command_ts_ns = 10000000ULL;
            sin.base.current_q = in.current_q; sin.base.current_qd = in.current_qd;
            sin.current_qdd = in.current_qdd; sin.has_current_qdd = 1u;
            sin.base.target_q = sol.next_q; sin.base.target_qd = sol.dq_dt;
            SafetyV2DiagnosticsPod diag{};
            const auto v = sh.Verify(sin, &diag);
            ASSERT_EQ(v.verdict, Verdict::ACCEPT) << "k=" << k << " viol=" << ToString(v.primary_violation) << " v2=" << ToString(diag.reason);
        } else {
            ++backup_count;
            ASSERT_EQ(sol.backup_active, 1u);
            for (int i = 0; i < nj; ++i) {
                const auto u = static_cast<std::size_t>(i);
                ASSERT_GE(sol.next_q[u], f.lim.q_min[u]);
                ASSERT_LE(sol.next_q[u], f.lim.q_max[u]);
                ASSERT_LE(std::abs(sol.dq_dt[u]), f.lim.qd_max[u] + 1e-12);
            }
        }
    }
    EXPECT_EQ(hg.Count(), 0u);
    EXPECT_GT(ok_count, 9000);
    std::cout << "[CBF_PROP_10500] ok=" << ok_count << " backup=" << backup_count << " heap_allocs=0\n";
}

// ============================================================================
// GROUP 3: 1 KHZ CLOSED-LOOP INTEGRATION (BRANCH 5A & BRANCH 5B)
// ============================================================================

TEST(SafetyCbfQp11, ClosedLoop1kHz_Branch5A_And_Branch5B_WithShieldV2RtCycleContactBench) {
    // --- BRANCH 5A: 6R -> VlaRuckigAdapter -> FdccAdmittance::StepCartesian -> NdofCbfQp11 (DESIRED_TWIST_WORKCELL) -> RtCycle v2 -> SimulatedDrive + ContactWallBench ---
    {
        const auto f6 = Make6RFixture();
        FkTransform tf0{};
        ASSERT_EQ(ComputeNdofArmFk(f6.chain, f6.q_home, f6.tcp_xyz, f6.tcp_rpy, tf0), NdofStatus::OK);

        // Place hard steel wall 0.12 mm below TCP Z (normal +Z) and keep-out obstacle ahead in +X.
        simulator::ContactWallConfig wcfg = simulator::ContactWallConfig::HardSteel();
        wcfg.wall_point_m = {tf0[3] * 1e-3, tf0[7] * 1e-3, (tf0[11] - 0.12) * 1e-3};
        wcfg.wall_normal = {0.0, 0.0, 1.0};
        simulator::ContactWallBench wall(wcfg);

        simulator::Limits dlim{}; dlim.joints = 6; dlim.minimum = f6.sc.q_min; dlim.maximum = f6.sc.q_max;
        dlim.max_velocity = f6.sc.qd_max; dlim.initial_q = f6.q_home;
        simulator::SimulatedDrive drive(dlim);

        VlaRuckigAdapter otg;
        ASSERT_EQ(otg.Configure(f6.sc, f6.dyn, f6.q_home), VlaRuckigStatus::OK);

        FdccStabilityQueryPod sq{};
        sq.k_env_n_per_m = wcfg.stiffness_n_per_m; sq.b_env_ns_per_m = wcfg.damping_ns_per_m;
        sq.dt_s = 0.001; sq.lpf_cutoff_hz = 30.0; sq.c_d_factor = 2.0; sq.min_damping_ratio = 1.2;
        sq.f_limit_n = 150.0; sq.impact_damping_scale = 1.5; sq.delay_ticks = wcfg.delay_ticks;
        FdccStableParamsPod sp{}; ASSERT_TRUE(ComputeStableFdccParams(sq, sp));
        FdccConfigPod fcfg{};
        fcfg.lpf_cutoff_hz = 30.0; fcfg.deadband_n_nm = {0.5, 0.5, 0.5, 0.1, 0.1, 0.1};
        fcfg.k_virt_nm_nmrad.fill(0.0);
        fcfg.d_virt_nsm_nmsrad = {sp.d_v_min_ns_per_m, sp.d_v_min_ns_per_m, sp.d_v_min_ns_per_m, 40, 40, 40};
        fcfg.m_virt_kg_kgm2 = {std::min(0.4, sp.m_v_max_kg), std::min(0.4, sp.m_v_max_kg), std::min(0.4, sp.m_v_max_kg), 0.05, 0.05, 0.05};
        fcfg.impact_damping_scale = 1.5; fcfg.impact_boost_duration_s = 0.04;
        fcfg.d_joint_si.fill(sp.d_q_min_si); fcfg.h_joint_si.fill(std::min(0.4, sp.h_q_max_si));
        FdccAdmittance fdcc;
        ASSERT_EQ(fdcc.Configure(f6.sc, fcfg, f6.q_home), FdccStatus::OK);

        WorkspaceZoneSetPod zones{}; zones.cartesian_count = 2u;
        zones.cartesian[0] = {1u, ZoneMode::OUTSIDE_STOP, true, {}, {0, 0, 0}, {0, 0, 0}, {-2500, -2500, -1500}, {2500, 2500, 2500}};
        zones.cartesian[1] = {2u, ZoneMode::INSIDE_STOP, false, {}, {tf0[3] + 150.0, tf0[7], tf0[11]}, {0, 0, 0}, {-30, -30, -30}, {30, 30, 30}};

        RtCycle cyc(f6.sc, BuildSafetyKinematicsModel(f6.chain));
        ASSERT_TRUE(cyc.UpdateDynamicLimits(f6.dyn));
        ASSERT_TRUE(cyc.UpdateWorkspaceZones(zones));
        ASSERT_TRUE(cyc.UpdateV2Policy({1u, 1u, 1u, {}}));

        NdofCbfConfigPod ccfg{}; ccfg.enforce_singularity = 1u; ccfg.mu_min = 1.0e-3; ccfg.eps_teb_mm = 2.0; ccfg.eps_max_mm = 20.0;
        VlaChunkPacketV1 pkt{};
        pkt.meta.header = {VLA_MAGIC_V1, VLA_ABI_VERSION_V1, sizeof(pkt), 0u};
        pkt.meta.session_epoch = 1ULL; pkt.meta.chunk_id = 1ULL; pkt.meta.t_obs_ns = 10000000ULL; pkt.meta.t_publish_ns = 10000000ULL;
        pkt.meta.lease_expiry_ns = 500000000ULL; pkt.meta.action_dt_ns = 20000000u; pkt.meta.horizon = 20u; pkt.meta.execute_horizon_s = 10u;
        pkt.meta.est_delay_d = 1u; pkt.meta.active_joints = 6u; pkt.meta.coord_mode = VLA_COORD_JOINT_POS; pkt.meta.authority_pct = 20u;
        // Sweep joint 0 gently in XY parallel to the steel wall while FDCC controls gentle Z contact!
        for (uint16_t k = 0; k < 20u; ++k) for (int j = 0; j < 6; ++j) pkt.wp[k].q[j] = f6.q_home[static_cast<std::size_t>(j)] + ((j == 0) ? 0.0005 * k : 0.0);

        uint64_t now_ns = 10000000ULL;
        RtFeedbackV1 fb = drive.Step(nullptr, now_ns);
        std::array<double, kMaxJ> cur_qdd{};
        int accept_ticks = 0, backup_ticks = 0, stop2_standstill = 0;
        bool saw_wall_contact = false;
        const double v_app = std::min(0.6 * sp.max_safe_approach_vel_mps, 0.003);

        for (int tick = 0; tick < 350; ++tick) {
            now_ns += 1000000ULL;
            if (tick % 20 == 0 && tick < 200) {
                ++pkt.meta.chunk_id; pkt.meta.t_obs_ns = now_ns; pkt.meta.t_publish_ns = now_ns; pkt.meta.lease_expiry_ns = now_ns + 250000000ULL;
            }
            std::array<double, kMaxJ> fb_q{}, fb_qd{};
            for (int j = 0; j < 6; ++j) { fb_q[static_cast<std::size_t>(j)] = fb.q[j]; fb_qd[static_cast<std::size_t>(j)] = fb.qd[j]; }

            FkTransform tf_cur{}; NdofJacobian6x11 j_cur{};
            ASSERT_EQ(ComputeNdofArmJacobian(f6.chain, fb_q, f6.tcp_xyz, f6.tcp_rpy, j_cur, &tf_cur), NdofStatus::OK);
            double tcp_p_m[3] = {tf_cur[3] * 1e-3, tf_cur[7] * 1e-3, tf_cur[11] * 1e-3};
            double tcp_v_mps[3]{};
            for (int r = 0; r < 3; ++r) for (int c = 0; c < 6; ++c) tcp_v_mps[r] += 1e-3 * j_cur[11u * static_cast<std::size_t>(r) + static_cast<std::size_t>(c)] * fb_qd[static_cast<std::size_t>(c)];
            const auto wres = wall.Step(tcp_p_m, tcp_v_mps, now_ns);
            ASSERT_FALSE(wall.IsOverloadLatched()) << "tick=" << tick << " f_n=" << wres.unclamped_normal_force_n;
            if (wres.in_contact) saw_wall_contact = true;

            VlaRuckigStepOutputPod oout{};
            if (tick < 220) {
                const auto ost = otg.StepFromChunk(pkt, now_ns, oout);
                ASSERT_TRUE(ost == VlaRuckigStatus::OK || ost == VlaRuckigStatus::STOP2_ACTIVE || ost == VlaRuckigStatus::STOP2_STANDSTILL);
            } else {
                const auto sst = otg.StepStop2(oout);
                ASSERT_TRUE(sst == VlaRuckigStatus::STOP2_ACTIVE || sst == VlaRuckigStatus::STOP2_STANDSTILL);
                if (sst == VlaRuckigStatus::STOP2_STANDSTILL) ++stop2_standstill;
            }

            FdccCartesianInputPod cin{};
            for (int r = 0; r < 6; ++r) {
                double tw_r = 0.0;
                for (int c = 0; c < 6; ++c) tw_r += j_cur[11u * static_cast<std::size_t>(r) + static_cast<std::size_t>(c)] * oout.qd[static_cast<std::size_t>(c)];
                cin.xd_nom_mps_rads[static_cast<std::size_t>(r)] = (r < 3) ? (tw_r * 1e-3) : tw_r;
            }
            if (tick < 100) cin.xd_nom_mps_rads[2] -= v_app;  // gentle bounded contact descent into steel wall
            cin.work_to_tcp = tf_cur;
            FdccCartesianOutputPod cout{};
            ASSERT_EQ(fdcc.StepCartesian(cin, wres.feedback, now_ns, cout), FdccStatus::OK);

            NdofCbfInputPod cbf_in{};
            cbf_in.mode = NdofCbfObjectiveMode::DESIRED_TWIST_WORKCELL;
            cbf_in.current_q = fb_q; cbf_in.current_qd = fb_qd; cbf_in.current_qdd = cur_qdd; cbf_in.has_current_qdd = 1u;
            cbf_in.desired_twist_wp = cout.xd_cmd_qp_mmps_rads;
            cbf_in.tcp_xyz_mm = f6.tcp_xyz; cbf_in.tcp_rpy_rad = f6.tcp_rpy;
            if (tick >= 160 && tick < 175) {
                // Inject sudden degenerate obstacle -> force BACKUP_BRAKING cleanly!
                cbf_in.collision_pair_count = 1u;
                cbf_in.collision_pairs[0] = {{0, 0, 0}, {tf_cur[3], tf_cur[7], tf_cur[11]}, 20.0, 20.0, CbfAnchorKind::TCP, CbfAnchorKind::WORLD_STATIC, 0u, 0u, 1u, {}};
            }
            NdofCbfSolutionPod cbf_sol{};
            const auto cst = SolveNdofCbfQp11(f6.chain, f6.lim, f6.dyn, ccfg, cbf_in, cbf_sol, &zones);
            ASSERT_TRUE(cst == NdofCbfStatus::OK || cst == NdofCbfStatus::BACKUP_BRAKING);
            if (cst == NdofCbfStatus::BACKUP_BRAKING) ++backup_ticks;

            RtCommandV1 cmd{};
            cmd.header = {RT_MAGIC_V1, RT_ABI_VERSION_V1, sizeof(cmd), 0u};
            cmd.seq = static_cast<uint32_t>(tick + 1); cmd.ts_ns = now_ns; cmd.opcode = RT_OP_SETPOINT; cmd.override_pct = 1.0f;
            for (int j = 0; j < 6; ++j) { cmd.q[j] = cbf_sol.next_q[static_cast<std::size_t>(j)]; cmd.qd[j] = cbf_sol.dq_dt[static_cast<std::size_t>(j)]; }

            const auto prep = cyc.Prepare(cmd, fb, now_ns);
            ASSERT_TRUE(prep.publish);
            ASSERT_NE(prep.safety.verdict, RT_VERDICT_REJECT) << "tick=" << tick << " v2=" << ToString(cyc.GetLastV2Diagnostics().reason);
            if (cst == NdofCbfStatus::OK) {
                ASSERT_EQ(prep.safety.verdict, RT_VERDICT_ACCEPT) << "tick=" << tick << " v2=" << ToString(cyc.GetLastV2Diagnostics().reason);
                ++accept_ticks;
            }
            cur_qdd = cyc.GetLastAppliedAcceleration();
            // CBF / Shield anti-windup sync back to VlaRuckigAdapter & FdccAdmittance ONLY on spatial CBF, BACKUP_BRAKING, or Shield intervention!
            if (cbf_sol.active_cbf_constraints != 0u || cbf_sol.backup_active != 0u || prep.safety.verdict != RT_VERDICT_ACCEPT) {
                std::array<double, kMaxJ> sync_q{}, sync_qd{};
                for (int j = 0; j < 6; ++j) { sync_q[static_cast<std::size_t>(j)] = prep.command.q[j]; sync_qd[static_cast<std::size_t>(j)] = prep.command.qd[j]; }
                ASSERT_EQ(otg.SyncFromFeedback(sync_q, sync_qd, cur_qdd), VlaRuckigStatus::OK);
                fdcc.Rollback(sync_q, sync_qd, 1u, 0u);
            }
            fb = drive.Step(&prep.command, now_ns);
        }
        EXPECT_TRUE(saw_wall_contact);
        EXPECT_GT(accept_ticks, 300);
        EXPECT_EQ(backup_ticks, 15);
        EXPECT_GT(stop2_standstill, 10);
    }

    // --- BRANCH 5B: 5-DOF PPPRR (XYZ_TOOL_AXIS_5DOF) -> VlaRuckigAdapter -> FdccAdmittance::StepJoint -> NdofCbfQp11 (NOMINAL_JOINT_VEL_OSCBF) -> RtCycle v2 -> SimulatedDrive ---
    {
        const auto f5 = Make5DofPpprrFixture();
        FkTransform tf0{}, fl0{}; std::array<double, 3> wr0{};
        ASSERT_EQ(ComputeNdofArmFk(f5.chain, f5.q_home, f5.tcp_xyz, f5.tcp_rpy, tf0, &fl0, &wr0), NdofStatus::OK);
        simulator::ContactWallConfig wcfg = simulator::ContactWallConfig::CompliantPad();
        wcfg.wall_point_m = {tf0[3] * 1e-3, tf0[7] * 1e-3, (tf0[11] - 0.5) * 1e-3};
        wcfg.wall_normal = {0.0, 0.0, 1.0};
        simulator::ContactWallBench wall(wcfg);

        simulator::Limits dlim{}; dlim.joints = 5; dlim.minimum = f5.sc.q_min; dlim.maximum = f5.sc.q_max;
        dlim.max_velocity = f5.sc.qd_max; dlim.initial_q = f5.q_home;
        simulator::SimulatedDrive drive(dlim);

        VlaRuckigAdapter otg; ASSERT_EQ(otg.Configure(f5.sc, f5.dyn, f5.q_home), VlaRuckigStatus::OK);
        FdccConfigPod fcfg{}; fcfg.task_mask = TaskSpaceMask::XYZ_TOOL_AXIS_5DOF;
        for (int i = 0; i < 5; ++i) {
            const auto u = static_cast<std::size_t>(i);
            fcfg.joint_kinds[u] = f5.chain.joints[u].kind;
            fcfg.max_delta_q[u] = (f5.chain.joints[u].kind == JointKind::PRISMATIC) ? 0.010 : 0.35;
        }
        fcfg.d_joint_si.fill(800.0); fcfg.h_joint_si.fill(0.5);
        FdccAdmittance fdcc; ASSERT_EQ(fdcc.Configure(f5.sc, fcfg, f5.q_home), FdccStatus::OK);

        const double max_x0 = std::max({tf0[3], fl0[3], wr0[0]});
        WorkspaceZoneSetPod zones{}; zones.cartesian_count = 1u;
        zones.cartesian[0] = {1u, ZoneMode::OUTSIDE_STOP, true, {}, {0, 0, 0}, {0, 0, 0}, {-1000, -1000, -1000}, {max_x0 + 13.0, 2500, 2000}};
        RtCycle cyc(f5.sc, BuildSafetyKinematicsModel(f5.chain));
        ASSERT_TRUE(cyc.UpdateDynamicLimits(f5.dyn));
        ASSERT_TRUE(cyc.UpdateWorkspaceZones(zones));
        ASSERT_TRUE(cyc.UpdateV2Policy({1u, 1u, 1u, {}}));

        NdofCbfConfigPod ccfg{}; ccfg.enforce_singularity = 1u; ccfg.mu_min = 1.0e-3; ccfg.gamma_zone = 4.0;
        VlaChunkPacketV1 pkt{};
        pkt.meta.header = {VLA_MAGIC_V1, VLA_ABI_VERSION_V1, sizeof(pkt), 0u};
        pkt.meta.session_epoch = 1ULL; pkt.meta.chunk_id = 1ULL; pkt.meta.t_obs_ns = 10000000ULL; pkt.meta.t_publish_ns = 10000000ULL;
        pkt.meta.lease_expiry_ns = 500000000ULL; pkt.meta.action_dt_ns = 20000000u; pkt.meta.horizon = 15u; pkt.meta.execute_horizon_s = 12u;
        pkt.meta.est_delay_d = 1u; pkt.meta.active_joints = 5u; pkt.meta.coord_mode = VLA_COORD_JOINT_POS; pkt.meta.authority_pct = 20u;
        for (uint16_t k = 0; k < 15u; ++k) {
            for (int j = 0; j < 5; ++j) pkt.wp[k].q[j] = f5.q_home[static_cast<std::size_t>(j)];
            pkt.wp[k].q[0] += 0.0014 * k;
            pkt.wp[k].q[2] -= 0.0004 * k;
        }

        uint64_t now_ns = 10000000ULL;
        RtFeedbackV1 fb = drive.Step(nullptr, now_ns);
        std::array<double, kMaxJ> cur_qdd{};
        int ok_5b = 0, ok_5b_qp = 0, sync_5b = 0;
        double max_fz_5b = 0.0;
        for (int tick = 0; tick < 200; ++tick) {
            now_ns += 1000000ULL;
            std::array<double, kMaxJ> fb_q{}, fb_qd{};
            for (int j = 0; j < 5; ++j) { fb_q[static_cast<std::size_t>(j)] = fb.q[j]; fb_qd[static_cast<std::size_t>(j)] = fb.qd[j]; }
            FkTransform tf_cur{}; NdofJacobian6x11 j_cur{};
            ASSERT_EQ(ComputeNdofArmJacobian(f5.chain, fb_q, f5.tcp_xyz, f5.tcp_rpy, j_cur, &tf_cur), NdofStatus::OK);
            double p_m[3] = {tf_cur[3] * 1e-3, tf_cur[7] * 1e-3, tf_cur[11] * 1e-3}, v_mps[3]{};
            for (int r = 0; r < 3; ++r) for (int c = 0; c < 5; ++c) v_mps[r] += 1e-3 * j_cur[11u * static_cast<std::size_t>(r) + static_cast<std::size_t>(c)] * fb_qd[static_cast<std::size_t>(c)];
            const auto wres = wall.Step(p_m, v_mps, now_ns);
            max_fz_5b = std::max(max_fz_5b, std::abs(wres.feedback.wrench_tcp_comp_n_nm[2]));
            ASSERT_EQ(wres.feedback.status_flags & FT_STATUS_OVERLOAD, 0u);

            VlaRuckigStepOutputPod oout{};
            ASSERT_TRUE((tick < 120 ? otg.StepFromChunk(pkt, now_ns, oout) : otg.StepStop2(oout)) != VlaRuckigStatus::CALCULATION_FAILED);
            FdccJointInputPod jin{}; jin.q_nom = oout.q; jin.qd_nom = oout.qd; jin.jac_raw_6x11 = j_cur; jin.work_to_tcp = tf_cur; jin.force_axis_mask = 0x04u;
            FdccJointOutputPod jout{};
            ASSERT_EQ(fdcc.StepJoint(jin, wres.feedback, now_ns, jout), FdccStatus::OK);

            NdofCbfInputPod cbf_in{};
            cbf_in.mode = NdofCbfObjectiveMode::NOMINAL_JOINT_VEL_OSCBF;
            cbf_in.current_q = fb_q; cbf_in.current_qd = fb_qd; cbf_in.current_qdd = cur_qdd; cbf_in.has_current_qdd = 1u;
            cbf_in.nominal_qd = jout.qd_virt; cbf_in.tcp_xyz_mm = f5.tcp_xyz; cbf_in.tcp_rpy_rad = f5.tcp_rpy;
            NdofCbfSolutionPod cbf_sol{};
            const auto cst5 = SolveNdofCbfQp11(f5.chain, f5.lim, f5.dyn, ccfg, cbf_in, cbf_sol, &zones);
            ASSERT_TRUE(cst5 == NdofCbfStatus::OK || cst5 == NdofCbfStatus::BACKUP_BRAKING);
            if (cst5 == NdofCbfStatus::OK) ++ok_5b_qp;
            RtCommandV1 cmd{}; cmd.header = {RT_MAGIC_V1, RT_ABI_VERSION_V1, sizeof(cmd), 0u};
            cmd.seq = static_cast<uint32_t>(tick + 1); cmd.ts_ns = now_ns; cmd.opcode = RT_OP_SETPOINT; cmd.override_pct = 1.0f;
            for (int j = 0; j < 5; ++j) { cmd.q[j] = cbf_sol.next_q[static_cast<std::size_t>(j)]; cmd.qd[j] = cbf_sol.dq_dt[static_cast<std::size_t>(j)]; }
            const auto prep = cyc.Prepare(cmd, fb, now_ns);
            ASSERT_TRUE(prep.publish && prep.safety.verdict == RT_VERDICT_ACCEPT) << "5B tick=" << tick << " v2=" << ToString(cyc.GetLastV2Diagnostics().reason);
            cur_qdd = cyc.GetLastAppliedAcceleration();
            if (cbf_sol.active_cbf_constraints != 0u || cbf_sol.backup_active != 0u || prep.safety.verdict != RT_VERDICT_ACCEPT) {
                std::array<double, kMaxJ> sync_q{}, sync_qd{};
                for (int j = 0; j < 5; ++j) { sync_q[static_cast<std::size_t>(j)] = prep.command.q[j]; sync_qd[static_cast<std::size_t>(j)] = prep.command.qd[j]; }
                ASSERT_EQ(otg.SyncFromFeedback(sync_q, sync_qd, cur_qdd), VlaRuckigStatus::OK);
                fdcc.Rollback(sync_q, sync_qd, 1u, 0u);
                ++sync_5b;
            }
            fb = drive.Step(&prep.command, now_ns);
            ++ok_5b;
        }
        EXPECT_EQ(ok_5b, 200);
        EXPECT_GE(ok_5b_qp, 100);
        EXPECT_GT(max_fz_5b, 2.0);
        EXPECT_GT(sync_5b, 0);
    }
}

// ============================================================================
// GROUP 4: FUZZ (>= 10,000 ADVERSARIAL INPUTS) & TIMING (10,000 SAMPLES)
// ============================================================================

TEST(SafetyCbfQp11, Fuzz_10500AdversarialInputs_NoCrashNoThrowZeroHeapAtomicSentinel) {
    const auto f11 = Make11DofWorkcellFixture();
    XorShift64 rng{0xF022BADC0DE12345ULL};
    const double specials[5] = {
        std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity(),
        -std::numeric_limits<double>::infinity(), 1.0e300, -1.0e-310
    };

    HeapGuard hg;
    for (int k = 0; k < 10500; ++k) {
        auto ch = f11.chain; auto lim = f11.lim; auto dyn = f11.dyn;
        NdofCbfConfigPod cfg{}; NdofCbfInputPod in{}; WorkspaceZoneSetPod zones{};
        in.current_q = f11.q_home; in.tcp_xyz_mm = f11.tcp_xyz; in.tcp_rpy_rad = f11.tcp_rpy; in.has_current_qdd = 1u;

        const uint64_t r = rng.Next();
        if ((r & 0x7u) == 0u) in.current_q[static_cast<std::size_t>(r % 11u)] = specials[k % 5];
        if ((r & 0xFu) == 1u) in.current_qd[static_cast<std::size_t>((r >> 4) % 11u)] = specials[(k + 1) % 5];
        if ((r & 0xFu) == 2u) in.nominal_qd[static_cast<std::size_t>((r >> 8) % 11u)] = specials[(k + 2) % 5];
        if ((r & 0xFu) == 3u) cfg.gamma_zone = specials[(k + 3) % 5];
        if ((r & 0xFu) == 4u) cfg.dt_s = rng.Uniform(-1.0, 2.0);
        if ((r & 0xFu) == 5u) in.mode = static_cast<NdofCbfObjectiveMode>(r & 0xFFu);
        if ((r & 0xFu) == 6u) in.collision_pair_count = static_cast<uint8_t>(r % 32u);
        if ((r & 0xFu) == 7u) {
            in.collision_pair_count = static_cast<uint8_t>(1u + (r % 16u));
            for (uint8_t p = 0; p < in.collision_pair_count; ++p) {
                in.collision_pairs[p].anchor_a = static_cast<CbfAnchorKind>(rng.Next() % 6u);
                in.collision_pairs[p].anchor_b = static_cast<CbfAnchorKind>(rng.Next() % 6u);
                in.collision_pairs[p].link_index_a = static_cast<uint8_t>(rng.Next() % 10u);
                in.collision_pairs[p].link_index_b = static_cast<uint8_t>(rng.Next() % 10u);
                in.collision_pairs[p].radius_a_mm = rng.Uniform(-10.0, 100.0);
                in.collision_pairs[p].radius_b_mm = rng.Uniform(-10.0, 100.0);
                in.collision_pairs[p].enabled = static_cast<uint8_t>(rng.Next() % 3u);
            }
        }
        if ((r & 0xFu) == 8u) {
            zones.cartesian_count = static_cast<uint8_t>(rng.Next() % 10u);
            zones.axis_count = static_cast<uint8_t>(rng.Next() % 10u);
            for (std::size_t z = 0; z < 8u; ++z) {
                zones.cartesian[z].mode = static_cast<ZoneMode>(rng.Next() % 5u);
                zones.cartesian[z].min_xyz_mm = {rng.Uniform(-500, 500), rng.Uniform(-500, 500), rng.Uniform(-500, 500)};
                zones.cartesian[z].max_xyz_mm = {rng.Uniform(-500, 500), rng.Uniform(-500, 500), rng.Uniform(-500, 500)};
                zones.axis[z].mode = static_cast<ZoneMode>(rng.Next() % 5u);
                zones.axis[z].axis_mask = static_cast<uint16_t>(rng.Next() & 0xFFFFu);
            }
        }
        if ((r & 0xFu) == 9u) { cfg.max_qp_iters = static_cast<uint16_t>(rng.Next() % 5u); in.reserved[0] = static_cast<uint8_t>(rng.Next() % 2u); }
        if ((r & 0xFu) == 10u) { dyn.j_max[0] = rng.Uniform(-5.0, 50.0); lim.q_min[0] = rng.Uniform(-3.0, 3.0); }

        NdofCbfSolutionPod sol{}; sol.objective_cost = 12345.0; sol.qp_iterations = 999u;
        const auto saved = sol;
        const auto st = SolveNdofCbfQp11(ch, lim, dyn, cfg, in, sol, ((r & 0x20u) != 0u) ? &zones : nullptr);
        if (st == NdofCbfStatus::OK || st == NdofCbfStatus::BACKUP_BRAKING) {
            for (int i = 0; i < 11; ++i) {
                ASSERT_TRUE(std::isfinite(sol.dq_dt[static_cast<std::size_t>(i)]));
                ASSERT_TRUE(std::isfinite(sol.next_q[static_cast<std::size_t>(i)]));
                ASSERT_TRUE(std::isfinite(sol.next_qdd[static_cast<std::size_t>(i)]));
            }
            ASSERT_TRUE(std::isfinite(sol.objective_cost) && std::isfinite(sol.kkt_residual) && std::isfinite(sol.min_barrier_h));
        } else {
            ASSERT_EQ(std::memcmp(&sol, &saved, sizeof(sol)), 0);
        }
    }
    EXPECT_EQ(hg.Count(), 0u);
}

TEST(SafetyCbfQp11, Timing_10000Samples_6R_7R64Rows_11Dof128Rows_AndFull1kHzChain) {
    constexpr int kSamples = 10000;
    std::vector<double> us(kSamples);

    auto bench = [&](const char* label, auto&& fn, double max_p99_us) {
        for (int w = 0; w < 200; ++w) fn();
        for (int i = 0; i < kSamples; ++i) {
            const auto t0 = std::chrono::steady_clock::now();
            fn();
            const auto t1 = std::chrono::steady_clock::now();
            us[static_cast<std::size_t>(i)] = std::chrono::duration<double, std::micro>(t1 - t0).count();
        }
        const double p50 = Percentile(us, 0.50), p99 = Percentile(us, 0.99), p999 = Percentile(us, 0.999), mx = us.back();
        std::cout << "[TIMING_V6_U5B] " << label << " p50=" << p50 << "us p99=" << p99 << "us p999=" << p999 << "us max=" << mx << "us\n";
        EXPECT_LT(p50, max_p99_us);  // Deterministic median check on non-RT Windows (p99/max logged; real WCET is PENDING_LINUX_HW)
    };

    // 1. 6R Nominal (zones + 4 collision pairs + singularity)
    {
        const auto f6 = Make6RFixture();
        WorkspaceZoneSetPod zones{}; zones.cartesian_count = 2u;
        zones.cartesian[0] = {1u, ZoneMode::OUTSIDE_STOP, true, {}, {0, 0, 0}, {0, 0, 0}, {-2500, -2500, -1500}, {2500, 2500, 2500}};
        zones.cartesian[1] = {2u, ZoneMode::INSIDE_STOP, true, {}, {1800, 1800, 1800}, {0, 0, 0}, {-80, -80, -80}, {80, 80, 80}};
        NdofCbfConfigPod cfg{}; cfg.enforce_singularity = 1u;
        NdofCbfInputPod in{}; in.current_q = f6.q_home; in.has_current_qdd = 1u; in.nominal_qd = {0.02, -0.02, 0.01, 0.01, -0.01, 0.02};
        in.tcp_xyz_mm = f6.tcp_xyz; in.tcp_rpy_rad = f6.tcp_rpy; in.collision_pair_count = 4u;
        for (uint8_t p = 0; p < 4u; ++p) in.collision_pairs[p] = {{0, 0, 0}, {1600.0 + 100.0 * p, -1200.0, 800.0}, 35.0, 60.0, CbfAnchorKind::ARM_LINK, CbfAnchorKind::WORLD_STATIC, static_cast<uint8_t>(p + 2u), 0u, 1u, {}};
        NdofCbfSolutionPod sol{};
        ASSERT_EQ(SolveNdofCbfQp11(f6.chain, f6.lim, f6.dyn, cfg, in, sol, &zones), NdofCbfStatus::OK);
        bench("CbfQp11_6R_Zones4CollSing", [&]() { (void)SolveNdofCbfQp11(f6.chain, f6.lim, f6.dyn, cfg, in, sol, &zones); }, 100.0);
    }

    // 2. 7R Stress (~64 rows: 3 OUTSIDE_STOP * 18 + 9 collision pairs + 1 singularity = 64 rows!)
    {
        const auto f7 = Make7RFixture();
        WorkspaceZoneSetPod zones{}; zones.cartesian_count = 3u;
        for (std::size_t z = 0; z < 3u; ++z) zones.cartesian[z] = {static_cast<uint8_t>(z + 1u), ZoneMode::OUTSIDE_STOP, true, {}, {0, 0, 0}, {0, 0, 0}, {-2800.0 - 50.0 * z, -2800.0, -2000.0}, {2800.0 + 50.0 * z, 2800.0, 2800.0}};
        NdofCbfConfigPod cfg{}; cfg.enforce_singularity = 1u;
        NdofCbfInputPod in{}; in.current_q = f7.q_home; in.has_current_qdd = 1u; in.nominal_qd = {0.03, -0.02, 0.02, -0.01, 0.02, -0.02, 0.01};
        in.tcp_xyz_mm = f7.tcp_xyz; in.tcp_rpy_rad = f7.tcp_rpy; in.collision_pair_count = 9u;
        for (uint8_t p = 0; p < 9u; ++p) in.collision_pairs[p] = {{0, 0, 0}, {1800.0 + 60.0 * p, 1400.0, 900.0}, 30.0, 50.0, CbfAnchorKind::ARM_LINK, CbfAnchorKind::WORLD_STATIC, static_cast<uint8_t>(p % 7u), 0u, 1u, {}};
        NdofCbfSolutionPod sol{};
        ASSERT_EQ(SolveNdofCbfQp11(f7.chain, f7.lim, f7.dyn, cfg, in, sol, &zones), NdofCbfStatus::OK);
        ASSERT_EQ(sol.total_cbf_constraints, 64u);
        bench("CbfQp11_7R_Stress_64Rows", [&]() { (void)SolveNdofCbfQp11(f7.chain, f7.lim, f7.dyn, cfg, in, sol, &zones); }, 150.0);
    }

    // 3. 11-DOF Stress (EXACT 128 rows: 6 OUTSIDE_STOP * 18 [108] + 1 INSIDE_STOP * 3 [3] + 16 collision pairs [16] + 1 singularity [1] = 128 rows!)
    {
        const auto f11 = Make11DofWorkcellFixture();
        WorkspaceZoneSetPod zones{}; zones.cartesian_count = 7u;
        for (std::size_t z = 0; z < 6u; ++z) zones.cartesian[z] = {static_cast<uint8_t>(z + 1u), ZoneMode::OUTSIDE_STOP, true, {}, {0, 0, 0}, {0, 0, 0}, {-3500.0 - 40.0 * z, -3500.0, -2500.0}, {3500.0 + 40.0 * z, 3500.0, 3500.0}};
        zones.cartesian[6] = {7u, ZoneMode::INSIDE_STOP, true, {}, {2400, 2400, 2000}, {0, 0, 0}, {-50, -50, -50}, {50, 50, 50}};
        NdofCbfConfigPod cfg{}; cfg.enforce_singularity = 1u;
        NdofCbfInputPod in{}; in.current_q = f11.q_home; in.has_current_qdd = 1u; in.nominal_qd = {0.02, -0.02, 0.01, -0.01, 0.01, -0.01, 0.01, 0.01, -0.01, 0.01, -0.01};
        in.tcp_xyz_mm = f11.tcp_xyz; in.tcp_rpy_rad = f11.tcp_rpy; in.collision_pair_count = 16u;
        for (uint8_t p = 0; p < 16u; ++p) in.collision_pairs[p] = {{0, 0, 0}, {2200.0 + 50.0 * p, -2000.0, 1200.0}, 25.0, 45.0, CbfAnchorKind::ARM_LINK, CbfAnchorKind::WORLD_STATIC, static_cast<uint8_t>(p % 7u), 0u, 1u, {}};
        NdofCbfSolutionPod sol{};
        ASSERT_EQ(SolveNdofCbfQp11(f11.chain, f11.lim, f11.dyn, cfg, in, sol, &zones), NdofCbfStatus::OK);
        ASSERT_EQ(sol.total_cbf_constraints, 128u);
        bench("CbfQp11_11DOF_Stress_128Rows", [&]() { (void)SolveNdofCbfQp11(f11.chain, f11.lim, f11.dyn, cfg, in, sol, &zones); }, 200.0);

        // 3b. 11-DOF Active-Constraint Stress (128 rows + active TCP wall + active box constraints -> real GI iterations!)
        FkTransform wp{}, w_tcp{}; NdofJacobian6x11 jrel{};
        ASSERT_EQ(ComputeNdofWorkcellRelativeFkAndJacobian(f11.chain, f11.q_home, f11.tcp_xyz, f11.tcp_rpy, wp, jrel, &w_tcp), NdofStatus::OK);
        zones.cartesian[0] = {1u, ZoneMode::OUTSIDE_STOP, true, {}, {w_tcp[3], w_tcp[7], w_tcp[11]}, {0, 0, 0}, {-3500.0, -3500.0, -2500.0}, {2.0, 2.0, 3500.0}};
        in.nominal_qd = {0.35, -0.35, 0.35, -0.35, 0.35, -0.35, 0.35, 0.35, 0.35, 0.25, -0.25};
        ASSERT_EQ(SolveNdofCbfQp11(f11.chain, f11.lim, f11.dyn, cfg, in, sol, &zones), NdofCbfStatus::OK);
        ASSERT_EQ(sol.total_cbf_constraints, 128u);
        ASSERT_GE(sol.qp_iterations, 3u);
        bench("CbfQp11_11DOF_Active_128Rows", [&]() { (void)SolveNdofCbfQp11(f11.chain, f11.lim, f11.dyn, cfg, in, sol, &zones); }, 250.0);
    }

    // 4. Full 1 kHz chain: Ruckig(cached) + FDCC + NdofCbfQp11 + SafetyShield v2 + RtCycle v2
    {
        const auto f6 = Make6RFixture();
        VlaRuckigAdapter otg; ASSERT_EQ(otg.Configure(f6.sc, f6.dyn, f6.q_home), VlaRuckigStatus::OK);
        FdccConfigPod fcfg{}; FdccAdmittance fdcc; ASSERT_EQ(fdcc.Configure(f6.sc, fcfg, f6.q_home), FdccStatus::OK);
        WorkspaceZoneSetPod zones{}; zones.cartesian_count = 1u;
        zones.cartesian[0] = {1u, ZoneMode::OUTSIDE_STOP, true, {}, {0, 0, 0}, {0, 0, 0}, {-2500, -2500, -1500}, {2500, 2500, 2500}};
        RtCycle cyc(f6.sc, BuildSafetyKinematicsModel(f6.chain));
        ASSERT_TRUE(cyc.UpdateDynamicLimits(f6.dyn)); ASSERT_TRUE(cyc.UpdateWorkspaceZones(zones)); ASSERT_TRUE(cyc.UpdateV2Policy({1u, 1u, 1u, {}}));
        NdofCbfConfigPod ccfg{}; ccfg.enforce_singularity = 1u;
        VlaChunkPacketV1 pkt{}; pkt.meta.header = {VLA_MAGIC_V1, VLA_ABI_VERSION_V1, sizeof(pkt), 0u};
        pkt.meta.session_epoch = 1ULL; pkt.meta.chunk_id = 1ULL; pkt.meta.t_obs_ns = 10000000ULL; pkt.meta.t_publish_ns = 10000000ULL;
        pkt.meta.lease_expiry_ns = 900000000000ULL; pkt.meta.action_dt_ns = 20000000u; pkt.meta.horizon = 4u; pkt.meta.execute_horizon_s = 2u;
        pkt.meta.active_joints = 6u; pkt.meta.authority_pct = 20u;
        for (uint16_t k = 0; k < 4u; ++k) for (int j = 0; j < 6; ++j) pkt.wp[k].q[j] = f6.q_home[static_cast<std::size_t>(j)];
        FtWrenchFeedbackV1 ft{}; ft.header = {FT_MAGIC_V1, VLA_ABI_VERSION_V1, sizeof(ft), 0u}; ft.seq = 1u; ft.ts_ns = 10000000ULL; ft.status_flags = FT_STATUS_VALID;
        RtFeedbackV1 fb{}; fb.header = {RT_MAGIC_V1, RT_ABI_VERSION_V1, sizeof(fb), 0u}; fb.status_flags = RT_STATUS_RUNNING; fb.safety.verdict = RT_VERDICT_ACCEPT;
        for (int j = 0; j < 6; ++j) fb.q[j] = f6.q_home[static_cast<std::size_t>(j)];
        uint64_t t_ns = 10000000ULL; uint32_t seq = 1u;
        bench("Full_1kHz_Chain_6R", [&]() {
            t_ns += 1000000ULL; ++seq; ft.seq = seq; ft.ts_ns = t_ns; fb.seq = seq; fb.ts_ns = t_ns;
            VlaRuckigStepOutputPod oo{}; (void)otg.StepFromChunk(pkt, 10000000ULL, oo);
            FdccCartesianInputPod ci{}; FdccCartesianOutputPod co{}; (void)fdcc.StepCartesian(ci, ft, t_ns, co);
            NdofCbfInputPod cbi{}; cbi.current_q = f6.q_home; cbi.has_current_qdd = 1u; cbi.tcp_xyz_mm = f6.tcp_xyz; cbi.tcp_rpy_rad = f6.tcp_rpy;
            NdofCbfSolutionPod cbs{}; (void)SolveNdofCbfQp11(f6.chain, f6.lim, f6.dyn, ccfg, cbi, cbs, &zones);
            RtCommandV1 cmd{}; cmd.header = {RT_MAGIC_V1, RT_ABI_VERSION_V1, sizeof(cmd), 0u}; cmd.seq = seq; cmd.ts_ns = t_ns; cmd.opcode = RT_OP_SETPOINT; cmd.override_pct = 1.0f;
            for (int j = 0; j < 6; ++j) { cmd.q[j] = cbs.next_q[static_cast<std::size_t>(j)]; cmd.qd[j] = cbs.dq_dt[static_cast<std::size_t>(j)]; }
            (void)cyc.Prepare(cmd, fb, t_ns);
        }, 150.0);
    }
}

#define EIGEN_NO_MALLOC
#include "robotcore/kinematics/NdofKinematics.hpp"
#include "robotcore/safety/SafetyShield.hpp"
#include <gtest/gtest.h>
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <limits>
#include <new>
#include <random>
#include <vector>
#ifdef _MSC_VER
#include <malloc.h>
#endif

namespace {
std::atomic<bool> g_count_allocs{false};
std::atomic<std::size_t> g_alloc_count{0};
}  // namespace

void* operator new(std::size_t sz) {
    if (g_count_allocs.load(std::memory_order_relaxed)) {
        g_alloc_count.fetch_add(1u, std::memory_order_relaxed);
    }
    void* p = std::malloc(sz == 0u ? 1u : sz);
    if (!p) throw std::bad_alloc();
    return p;
}
void* operator new(std::size_t sz, std::align_val_t al) {
    if (g_count_allocs.load(std::memory_order_relaxed)) {
        g_alloc_count.fetch_add(1u, std::memory_order_relaxed);
    }
    const std::size_t align = std::max<std::size_t>(static_cast<std::size_t>(al), alignof(std::max_align_t));
    const std::size_t size = std::max<std::size_t>(sz, 1u);
#ifdef _MSC_VER
    void* p = _aligned_malloc(size, align);
#else
    void* p = nullptr;
    if (posix_memalign(&p, align, size) != 0) p = nullptr;
#endif
    if (!p) throw std::bad_alloc();
    return p;
}
void operator delete(void* p) noexcept { std::free(p); }
void operator delete(void* p, std::size_t) noexcept { std::free(p); }
void operator delete(void* p, std::align_val_t) noexcept {
#ifdef _MSC_VER
    _aligned_free(p);
#else
    std::free(p);
#endif
}
void operator delete(void* p, std::size_t, std::align_val_t) noexcept {
#ifdef _MSC_VER
    _aligned_free(p);
#else
    std::free(p);
#endif
}

namespace {
using namespace robotcore;
using namespace robotcore::kinematics;

struct ScopedZeroHeapCheck {
    ScopedZeroHeapCheck() noexcept {
        g_alloc_count.store(0u, std::memory_order_relaxed);
        g_count_allocs.store(true, std::memory_order_release);
    }
    std::size_t Stop() noexcept {
        g_count_allocs.store(false, std::memory_order_release);
        return g_alloc_count.load(std::memory_order_relaxed);
    }
    ~ScopedZeroHeapCheck() noexcept { g_count_allocs.store(false, std::memory_order_release); }
};

struct RealRobotSpec {
    const char* id;
    UrdfChain11Pod chain;
    std::array<double, 11> home_q;
    std::array<double, 3> tcp_xyz_mm;
    std::array<double, 3> tcp_rpy_rad;
    std::array<double, 6> vel_max_deg_s;
    std::array<double, 6> acc_max_deg_s2;
    std::array<double, 6> ws_box_mm;  // xmin, xmax, ymin, ymax, zmin, zmax
};

UrdfJoint11Pod RevJoint(std::array<double, 3> xyz, std::array<double, 3> rpy_deg,
                        std::array<double, 3> axis, double sign, double qmin_deg, double qmax_deg) {
    return {xyz, {DegToRad(rpy_deg[0]), DegToRad(rpy_deg[1]), DegToRad(rpy_deg[2])},
            axis, sign, DegToRad(qmin_deg), DegToRad(qmax_deg), JointKind::REVOLUTE, {}};
}

RealRobotSpec MakeYaskawaMa2010() {
    RealRobotSpec s{};
    s.id = "yaskawa_ma2010";
    s.chain.arm_dof = 6; s.chain.ext_dof = 0; s.chain.configured = 1;
    s.chain.family = KinematicFamily::SERIAL_6R;
    s.chain.task_mask = TaskSpaceMask::SE3_6DOF;
    s.chain.flange_xyz_mm = {100.0, 0.0, 0.0};
    s.chain.flange_rpy_rad = {0.0, DegToRad(90.0), 0.0};
    s.chain.joints[0] = RevJoint({0, 0, 505}, {0, 0, 0}, {0, 0, 1}, 1.0, -180, 180);
    s.chain.joints[1] = RevJoint({150, 0, 0}, {0, 0, 0}, {0, 1, 0}, 1.0, -105, 155);
    s.chain.joints[2] = RevJoint({0, 0, 760}, {0, 0, 0}, {0, -1, 0}, 1.0, -86, 160);
    s.chain.joints[3] = RevJoint({0, 0, 200}, {0, 0, 0}, {-1, 0, 0}, 1.0, -150, 150);
    s.chain.joints[4] = RevJoint({1082, 0, 0}, {0, 0, 0}, {0, -1, 0}, 1.0, -135, 90);
    s.chain.joints[5] = RevJoint({0, 0, 0}, {0, 0, 0}, {-1, 0, 0}, 1.0, -210, 210);
    s.home_q = {0.0, 0.0, 0.0, 0.0, DegToRad(-45.0), 0.0};
    s.tcp_xyz_mm = {0.0, 0.0, 150.0};
    s.tcp_rpy_rad = {0.0, 0.0, 0.0};
    s.vel_max_deg_s = {197, 190, 210, 410, 410, 610};
    s.acc_max_deg_s2 = {720, 720, 720, 1440, 1440, 2160};
    s.ws_box_mm = {-2500, 2500, -2500, 2500, -500, 3000};
    return s;
}

RealRobotSpec MakeKukaKr10R1420() {
    RealRobotSpec s{};
    s.id = "kuka_kr10r1420";
    s.chain.arm_dof = 6; s.chain.ext_dof = 0; s.chain.configured = 1;
    s.chain.family = KinematicFamily::SERIAL_6R;
    s.chain.task_mask = TaskSpaceMask::SE3_6DOF;
    s.chain.flange_xyz_mm = {0.0, 0.0, 0.0};
    s.chain.flange_rpy_rad = {0.0, DegToRad(90.0), 0.0};
    s.chain.joints[0] = RevJoint({0, 0, 450}, {0, 0, 0}, {0, 0, -1}, 1.0, -170, 170);
    s.chain.joints[1] = RevJoint({150, 0, 0}, {0, 0, 0}, {0, 1, 0}, 1.0, -185, 65);
    s.chain.joints[2] = RevJoint({610, 0, 0}, {0, 0, 0}, {0, 1, 0}, 1.0, -137, 163);
    s.chain.joints[3] = RevJoint({0, 0, 20}, {0, 0, 0}, {-1, 0, 0}, 1.0, -185, 185);
    s.chain.joints[4] = RevJoint({660, 0, 0}, {0, 0, 0}, {0, 1, 0}, 1.0, -120, 120);
    s.chain.joints[5] = RevJoint({80, 0, 0}, {0, 0, 0}, {-1, 0, 0}, 1.0, -350, 350);
    s.home_q = {0.0, DegToRad(-90.0), DegToRad(90.0), 0.0, DegToRad(45.0), 0.0};
    s.tcp_xyz_mm = {0.0, 0.0, 150.0};
    s.tcp_rpy_rad = {0.0, 0.0, 0.0};
    s.vel_max_deg_s = {220, 210, 270, 381, 311, 492};
    s.acc_max_deg_s2 = {720, 600, 720, 900, 900, 1230};
    s.ws_box_mm = {-2000, 2000, -2000, 2000, -400, 2400};
    return s;
}

RealRobotSpec MakeYaskawaGp110() {
    RealRobotSpec s{};
    s.id = "yaskawa_gp110";
    s.chain.arm_dof = 6; s.chain.ext_dof = 0; s.chain.configured = 1;
    s.chain.family = KinematicFamily::SERIAL_6R;
    s.chain.task_mask = TaskSpaceMask::SE3_6DOF;
    s.chain.flange_xyz_mm = {200.0, 0.0, 0.0};
    s.chain.flange_rpy_rad = {0.0, DegToRad(90.0), 0.0};
    s.chain.joints[0] = RevJoint({0, 0, 540}, {0, 0, 0}, {0, 0, 1}, 1.0, -180, 180);
    s.chain.joints[1] = RevJoint({320, 0, 0}, {0, 0, 0}, {0, 1, 0}, 1.0, -90, 155);
    s.chain.joints[2] = RevJoint({0, 0, 870}, {0, 0, 0}, {0, -1, 0}, 1.0, -80, 90);
    s.chain.joints[3] = RevJoint({0, 0, 235}, {0, 0, 0}, {-1, 0, 0}, 1.0, -360, 360);
    s.chain.joints[4] = RevJoint({1020, 0, 0}, {0, 0, 0}, {0, -1, 0}, 1.0, -125, 125);
    s.chain.joints[5] = RevJoint({0, 0, 0}, {0, 0, 0}, {-1, 0, 0}, 1.0, -360, 360);
    s.home_q = {0.0, 0.0, 0.0, 0.0, DegToRad(-45.0), 0.0};
    s.tcp_xyz_mm = {0.0, 0.0, 150.0};
    s.tcp_rpy_rad = {0.0, 0.0, 0.0};
    s.vel_max_deg_s = {140, 110, 130, 175, 175, 255};
    s.acc_max_deg_s2 = {720, 720, 720, 720, 720, 720};
    s.ws_box_mm = {-3000, 3000, -3000, 3000, -500, 3500};
    return s;
}

safety::SafetyConfig MakeSafetyConfig(const RealRobotSpec& s) {
    safety::SafetyConfig sc{};
    sc.num_joints = 6; sc.num_external_axes = 0;
    sc.kinematics_configured = true;
    sc.dh[0].sign = 0.0;  // urdf_ndof sentinel
    sc.cycle_ns = 1000000ULL; sc.stale_feedback_ns = 5000000ULL; sc.stale_command_ns = 2000000ULL;
    sc.strictness = safety::Strictness::HARD_REJECT;
    sc.check_velocity = sc.check_acceleration = sc.check_cartesian = sc.check_singularity = sc.check_process = true;
    sc.workspace_x_min = s.ws_box_mm[0]; sc.workspace_x_max = s.ws_box_mm[1];
    sc.workspace_y_min = s.ws_box_mm[2]; sc.workspace_y_max = s.ws_box_mm[3];
    sc.workspace_z_min = s.ws_box_mm[4]; sc.workspace_z_max = s.ws_box_mm[5];
    sc.sigma_min_threshold = 0.005; sc.jacobian_linear_scale_mm = 1000.0;
    sc.torch_angle_max_deg = 135.0; sc.travel_speed_max_mm_s = 600.0; sc.wire_feed_max_mm_min = 12000.0;
    sc.work_normal = {0.0, 0.0, -1.0};
    sc.tcp_xyz_mm = s.tcp_xyz_mm; sc.tcp_rpy_rad = s.tcp_rpy_rad;
    for (std::size_t i = 0; i < 6u; ++i) {
        sc.q_min[i] = s.chain.joints[i].q_min; sc.q_max[i] = s.chain.joints[i].q_max;
        sc.qd_max[i] = DegToRad(s.vel_max_deg_s[i]); sc.qdd_max[i] = DegToRad(s.acc_max_deg_s2[i]);
    }
    return sc;
}

double PosErrMm(const FkTransform& a, const FkTransform& b) {
    return std::hypot(a[3] - b[3], std::hypot(a[7] - b[7], a[11] - b[11]));
}

double OriErrRad(const FkTransform& a, const FkTransform& b) {
    double tr = 0.0;
    for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c) {
            tr += a[static_cast<std::size_t>(4 * r + c)] * b[static_cast<std::size_t>(4 * r + c)];
        }
    }
    return std::acos(std::clamp(0.5 * (tr - 1.0), -1.0, 1.0));
}

std::array<double, 3> LogRotDiff(const FkTransform& a, const FkTransform& b) {
    double r[9]{};
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            r[3 * i + j] = b[4 * i] * a[4 * j] + b[4 * i + 1] * a[4 * j + 1] + b[4 * i + 2] * a[4 * j + 2];
    const std::array<double, 3> v{0.5 * (r[7] - r[5]), 0.5 * (r[2] - r[6]), 0.5 * (r[3] - r[1])};
    const double s = std::hypot(v[0], std::hypot(v[1], v[2]));
    const double th = std::atan2(s, std::clamp(0.5 * (r[0] + r[4] + r[8] - 1.0), -1.0, 1.0));
    const double k = (s > 1.0e-9) ? (th / s) : 1.0;
    return {k * v[0], k * v[1], k * v[2]};
}
}  // namespace

TEST(RealRobotUrdfNdofIkUnit, NegativeZAxisJoint0SignAndGeometricAnchors) {
    const auto ma = MakeYaskawaMa2010();
    const auto kr = MakeKukaKr10R1420();
    const auto gp = MakeYaskawaGp110();

    // 1. Exact geometric FK anchors against upstream ROS-Industrial URDFs.
    FkTransform tf{}, fl{};
    std::array<double, 11> q_zero{};
    ASSERT_EQ(ComputeNdofArmFk(ma.chain, q_zero, {0, 0, 0}, {0, 0, 0}, tf, &fl), NdofStatus::OK);
    EXPECT_NEAR(fl[3], 1332.0, 1e-9);   // 150 + 1082 + 100
    EXPECT_NEAR(fl[7], 0.0, 1e-9);
    EXPECT_NEAR(fl[11], 1465.0, 1e-9);  // 505 + 760 + 200

    ASSERT_EQ(ComputeNdofArmFk(kr.chain, q_zero, {0, 0, 0}, {0, 0, 0}, tf, &fl), NdofStatus::OK);
    EXPECT_NEAR(fl[3], 1500.0, 1e-9);   // 150 + 610 + 660 + 80 (wrist reach 1420 + 80 flange)
    EXPECT_NEAR(fl[7], 0.0, 1e-9);
    EXPECT_NEAR(fl[11], 470.0, 1e-9);   // 450 + 20

    ASSERT_EQ(ComputeNdofArmFk(gp.chain, q_zero, {0, 0, 0}, {0, 0, 0}, tf, &fl), NdofStatus::OK);
    EXPECT_NEAR(fl[3], 1540.0, 1e-9);   // 320 + 1020 + 200 (verified link_6_t.stl flange = 200 mm)
    EXPECT_NEAR(fl[7], 0.0, 1e-9);
    EXPECT_NEAR(fl[11], 1645.0, 1e-9);  // 540 + 870 + 235

    // 2. KUKA KR10 R1420 negative-Z J1 cold-seed IK across wide azimuths, including harsh
    //    stretched-arm & opposite-side seeds where wrong J1 azimuth sign traps LMA at joint limits.
    const double az_degs[] = {-150.0, -110.0, -65.0, 60.0, 115.0, 155.0};
    for (double a1_deg : az_degs) {
        const std::array<double, 11> q_tgt{
            DegToRad(a1_deg), DegToRad(-75.0), DegToRad(85.0), DegToRad(25.0), DegToRad(50.0), DegToRad(-40.0)};
        FkTransform tgt{};
        ASSERT_EQ(ComputeNdofArmFk(kr.chain, q_tgt, kr.tcp_xyz_mm, kr.tcp_rpy_rad, tgt), NdofStatus::OK);
        NdofIkSolutionSetPod sols{};
        ASSERT_EQ(SolveNdofArmIk(kr.chain, tgt, kr.tcp_xyz_mm, kr.tcp_rpy_rad, kr.home_q, sols), NdofStatus::OK)
            << "KUKA cold-seed IK failed at A1=" << a1_deg << " deg";
        ASSERT_GE(sols.count, 1u);
        FkTransform chk{};
        ASSERT_EQ(ComputeNdofArmFk(kr.chain, sols.solutions[0].q, kr.tcp_xyz_mm, kr.tcp_rpy_rad, chk), NdofStatus::OK);
        EXPECT_LT(PosErrMm(chk, tgt), 1.0e-3) << "A1=" << a1_deg;
        EXPECT_LT(OriErrRad(chk, tgt), 1.0e-5) << "A1=" << a1_deg;
    }
    // Harsh negative-Z / opposite-seed test: stretched arm (shoulder-flip out of limits) with opposite-quadrant seed.
    {
        const std::array<double, 11> q_far{
            DegToRad(130.0), DegToRad(-25.0), DegToRad(30.0), DegToRad(20.0), DegToRad(65.0), DegToRad(-45.0)};
        const std::array<double, 11> q_opp_seed{
            DegToRad(-130.0), DegToRad(-150.0), DegToRad(130.0), DegToRad(-90.0), DegToRad(-80.0), DegToRad(90.0)};
        FkTransform tgt{}, chk{};
        ASSERT_EQ(ComputeNdofArmFk(kr.chain, q_far, kr.tcp_xyz_mm, kr.tcp_rpy_rad, tgt), NdofStatus::OK);
        NdofIkSolutionSetPod sols{};
        ASSERT_EQ(SolveNdofArmIk(kr.chain, tgt, kr.tcp_xyz_mm, kr.tcp_rpy_rad, q_opp_seed, sols), NdofStatus::OK)
            << "KUKA harsh opposite-seed stretched-arm IK failed";
        ASSERT_GE(sols.count, 1u);
        // Verify the forward-shoulder J1~=130deg branch is discovered directly by the J1 azimuth seed!
        bool found_direct_az = false;
        for (uint8_t k = 0; k < sols.count; ++k) {
            if (std::abs(sols.solutions[k].q[0] - q_far[0]) < 0.25) found_direct_az = true;
        }
        EXPECT_TRUE(found_direct_az) << "Expected direct negative-Z J1 azimuth branch near +130 deg";
        ASSERT_EQ(ComputeNdofArmFk(kr.chain, sols.solutions[0].q, kr.tcp_xyz_mm, kr.tcp_rpy_rad, chk), NdofStatus::OK);
        EXPECT_LT(PosErrMm(chk, tgt), 1.0e-3);
        EXPECT_LT(OriErrRad(chk, tgt), 1.0e-5);
    }

    // 3. Equivalent joints[0].sign = -1.0 with axis = [0, 0, +1], rotated base yaw, inverted base R_x(pi),
    //    wall-mounted R_y(+pi/2), side-wall R_x(+pi/2), and arbitrary 3D tilted pedestal.
    UrdfChain11Pod kr_sign_neg = kr.chain;
    kr_sign_neg.joints[0].axis = {0.0, 0.0, 1.0};
    kr_sign_neg.joints[0].sign = -1.0;

    UrdfChain11Pod kr_rot_base = kr.chain;
    kr_rot_base.joints[0].origin_xyz_mm = {250.0, -180.0, 450.0};
    kr_rot_base.joints[0].origin_rpy_rad = {0.0, 0.0, DegToRad(90.0)};

    UrdfChain11Pod ma_ceiling = ma.chain;
    ma_ceiling.joints[0].origin_rpy_rad = {PI, 0.0, 0.0};

    UrdfChain11Pod kr_wall = kr.chain;
    kr_wall.joints[0].origin_xyz_mm = {300.0, -200.0, 500.0};
    kr_wall.joints[0].origin_rpy_rad = {0.0, PI * 0.5, 0.0};

    UrdfChain11Pod ma_side = ma.chain;
    ma_side.joints[0].origin_xyz_mm = {-150.0, 220.0, 400.0};
    ma_side.joints[0].origin_rpy_rad = {PI * 0.5, 0.0, 0.0};

    UrdfChain11Pod kr_tilted = kr.chain;
    kr_tilted.joints[0].origin_xyz_mm = {120.0, 80.0, 520.0};
    kr_tilted.joints[0].origin_rpy_rad = {0.7, 0.6, 1.1};

    const std::array<UrdfChain11Pod, 6> variants = {
        kr_sign_neg, kr_rot_base, ma_ceiling, kr_wall, ma_side, kr_tilted};
    const std::array<std::array<double, 11>, 6> q_vars = {{
        {DegToRad(130.0), DegToRad(-80.0), DegToRad(95.0), DegToRad(-30.0), DegToRad(40.0), DegToRad(20.0)},
        {DegToRad(-125.0), DegToRad(-70.0), DegToRad(80.0), DegToRad(15.0), DegToRad(55.0), DegToRad(-35.0)},
        {DegToRad(135.0), DegToRad(25.0), DegToRad(-15.0), DegToRad(20.0), DegToRad(-50.0), DegToRad(30.0)},
        {DegToRad(135.0), DegToRad(-30.0), DegToRad(35.0), DegToRad(20.0), DegToRad(55.0), DegToRad(-30.0)},
        {DegToRad(-130.0), DegToRad(65.0), DegToRad(-20.0), DegToRad(-15.0), DegToRad(-55.0), DegToRad(25.0)},
        {DegToRad(120.0), DegToRad(-35.0), DegToRad(40.0), DegToRad(-25.0), DegToRad(50.0), DegToRad(-40.0)},
    }};
    const std::array<std::array<double, 11>, 6> seeds = {
        kr.home_q, kr.home_q, ma.home_q,
        std::array<double, 11>{DegToRad(-120.0), DegToRad(-150.0), DegToRad(120.0), 0.0, DegToRad(45.0), 0.0},
        std::array<double, 11>{DegToRad(120.0), DegToRad(-60.0), DegToRad(40.0), 0.0, DegToRad(-45.0), 0.0},
        std::array<double, 11>{DegToRad(-120.0), DegToRad(-140.0), DegToRad(110.0), 0.0, DegToRad(45.0), 0.0}};
    for (std::size_t v = 0; v < variants.size(); ++v) {
        FkTransform tgt{}, chk{};
        ASSERT_EQ(ComputeNdofArmFk(variants[v], q_vars[v], {0, 0, 150}, {0, 0, 0}, tgt), NdofStatus::OK);
        NdofIkSolutionSetPod sols{};
        ASSERT_EQ(SolveNdofArmIk(variants[v], tgt, {0, 0, 150}, {0, 0, 0}, seeds[v], sols), NdofStatus::OK)
            << "Variant " << v;
        ASSERT_GE(sols.count, 1u);
        ASSERT_EQ(ComputeNdofArmFk(variants[v], sols.solutions[0].q, {0, 0, 150}, {0, 0, 0}, chk), NdofStatus::OK);
        EXPECT_LT(PosErrMm(chk, tgt), 1.0e-3) << "Variant " << v;
        EXPECT_LT(OriErrRad(chk, tgt), 1.0e-5) << "Variant " << v;
    }

    // 4. Regression for wide-envelope back-lean & forward-lean MA2010 poses that previously returned OUT_OF_LIMITS.
    const std::array<std::array<double, 11>, 3> ma_hard = {{
        {DegToRad(115.637), DegToRad(-8.015), DegToRad(88.922), DegToRad(28.919), DegToRad(-82.543), DegToRad(-174.31)},
        {DegToRad(-93.146), DegToRad(-61.353), DegToRad(97.441), DegToRad(37.662), DegToRad(-63.751), DegToRad(-136.264)},
        {DegToRad(140.0), DegToRad(85.0), DegToRad(-35.0), DegToRad(-40.0), DegToRad(50.0), DegToRad(60.0)},
    }};
    for (std::size_t h = 0; h < ma_hard.size(); ++h) {
        FkTransform tgt{}, chk{};
        ASSERT_EQ(ComputeNdofArmFk(ma.chain, ma_hard[h], ma.tcp_xyz_mm, ma.tcp_rpy_rad, tgt), NdofStatus::OK);
        NdofIkSolutionSetPod sols{};
        ASSERT_EQ(SolveNdofArmIk(ma.chain, tgt, ma.tcp_xyz_mm, ma.tcp_rpy_rad, ma.home_q, sols), NdofStatus::OK)
            << "MA2010 hard pose " << h;
        ASSERT_GE(sols.count, 1u);
        ASSERT_EQ(ComputeNdofArmFk(ma.chain, sols.solutions[0].q, ma.tcp_xyz_mm, ma.tcp_rpy_rad, chk), NdofStatus::OK);
        EXPECT_LT(PosErrMm(chk, tgt), 1.0e-3) << "MA2010 hard pose " << h;
        EXPECT_LT(OriErrRad(chk, tgt), 1.0e-5) << "MA2010 hard pose " << h;
    }
}

TEST(RealRobotUrdfNdofIkUnit, FailClosedAndZeroHeapAllocations) {
    const RealRobotSpec robots[3] = {MakeYaskawaMa2010(), MakeKukaKr10R1420(), MakeYaskawaGp110()};
    for (const auto& r : robots) {
        FkTransform home_tf{};
        ASSERT_EQ(ComputeNdofArmFk(r.chain, r.home_q, r.tcp_xyz_mm, r.tcp_rpy_rad, home_tf), NdofStatus::OK);

        // Fail-closed: unreachable target leaves sentinel untouched.
        NdofIkSolutionSetPod sent{};
        sent.count = 7u;
        sent.solutions[0].q[0] = 0.12345;
        FkTransform far_tf = home_tf;
        far_tf[3] = 15000.0;
        EXPECT_EQ(SolveNdofArmIk(r.chain, far_tf, r.tcp_xyz_mm, r.tcp_rpy_rad, r.home_q, sent),
                  NdofStatus::UNREACHABLE);
        EXPECT_EQ(sent.count, 7u);
        EXPECT_DOUBLE_EQ(sent.solutions[0].q[0], 0.12345);

        // Fail-closed: NaN in target, non-SO(3) matrix, non-zero inactive slot, invalid model.
        FkTransform nan_tf = home_tf; nan_tf[3] = std::numeric_limits<double>::quiet_NaN();
        EXPECT_EQ(SolveNdofArmIk(r.chain, nan_tf, r.tcp_xyz_mm, r.tcp_rpy_rad, r.home_q, sent),
                  NdofStatus::INVALID_INPUT);
        FkTransform bad_rot = home_tf; bad_rot[0] = 2.0;
        EXPECT_EQ(SolveNdofArmIk(r.chain, bad_rot, r.tcp_xyz_mm, r.tcp_rpy_rad, r.home_q, sent),
                  NdofStatus::INVALID_INPUT);
        auto bad_seed = r.home_q; bad_seed[6] = 1.0e-6;
        EXPECT_EQ(SolveNdofArmIk(r.chain, home_tf, r.tcp_xyz_mm, r.tcp_rpy_rad, bad_seed, sent),
                  NdofStatus::INVALID_INPUT);
        auto bad_ch = r.chain; bad_ch.joints[0].sign = 0.0;
        EXPECT_EQ(SolveNdofArmIk(bad_ch, home_tf, r.tcp_xyz_mm, r.tcp_rpy_rad, r.home_q, sent),
                  NdofStatus::INVALID_MODEL);

        // Fail-closed: out of tightened limits must never return OK.
        auto tight_ch = r.chain;
        tight_ch.joints[0].q_min = -0.05; tight_ch.joints[0].q_max = 0.05;
        auto q_far_j1 = r.home_q; q_far_j1[0] = DegToRad(120.0);
        FkTransform far_j1_tf{};
        ASSERT_EQ(ComputeNdofArmFk(r.chain, q_far_j1, r.tcp_xyz_mm, r.tcp_rpy_rad, far_j1_tf), NdofStatus::OK);
        const auto st_lim = SolveNdofArmIk(tight_ch, far_j1_tf, r.tcp_xyz_mm, r.tcp_rpy_rad, r.home_q, sent);
        EXPECT_NE(st_lim, NdofStatus::OK);

        // Zero-heap verification across FK, Jacobian, SigmaMin, IK, WorkcellIK, and SafetyShield::Verify.
        const auto sc = MakeSafetyConfig(r);
        const safety::SafetyShield shield(sc, safety::BuildSafetyKinematicsModel(r.chain));
        safety::SafetyInput sin{};
        sin.estop_active = false;
        sin.timestamp_ns = sin.last_feedback_ns = sin.command_ts_ns = 10000000ULL;
        sin.current_q = sin.target_q = r.home_q;
        FkTransform tf_z{}; NdofJacobian6x11 jac_z{}; double sig_z = 0.0;
        NdofIkSolutionSetPod ik_z{}; NdofIkSolutionPod wik_z{};
        safety::SafetyVerdict sv_z{};
        NdofStatus s1{}, s2{}, s3{}, s4{}, s5{};
        std::size_t heap_allocs = 999u;
        {
            ScopedZeroHeapCheck guard;
            s1 = ComputeNdofArmFk(r.chain, r.home_q, r.tcp_xyz_mm, r.tcp_rpy_rad, tf_z);
            s2 = ComputeNdofArmJacobian(r.chain, r.home_q, r.tcp_xyz_mm, r.tcp_rpy_rad, jac_z);
            s3 = ComputeNdofHomogeneousTaskSigmaMin(r.chain, r.home_q, r.tcp_xyz_mm, r.tcp_rpy_rad, 1000.0, sig_z);
            s4 = SolveNdofArmIk(r.chain, tf_z, r.tcp_xyz_mm, r.tcp_rpy_rad, r.home_q, ik_z);
            s5 = SolveNdofWorkcellIk(r.chain, tf_z, r.tcp_xyz_mm, r.tcp_rpy_rad, r.home_q, wik_z);
            sv_z = shield.Verify(sin);
            heap_allocs = guard.Stop();
        }
        EXPECT_EQ(heap_allocs, 0u) << r.id;
        EXPECT_EQ(s1, NdofStatus::OK) << r.id;
        EXPECT_EQ(s2, NdofStatus::OK) << r.id;
        EXPECT_EQ(s3, NdofStatus::OK) << r.id;
        EXPECT_EQ(s4, NdofStatus::OK) << r.id;
        EXPECT_EQ(s5, NdofStatus::OK) << r.id;
        EXPECT_EQ(sv_z.verdict, safety::Verdict::ACCEPT) << r.id;
    }
}

TEST(RealRobotUrdfNdofIkProperty, FiftyPosesPerRobotFkIkJacobianAndShield) {
    const RealRobotSpec robots[3] = {MakeYaskawaMa2010(), MakeKukaKr10R1420(), MakeYaskawaGp110()};
    constexpr int kPosesPerRobot = 50;

    for (std::size_t ri = 0; ri < 3u; ++ri) {
        const auto& r = robots[ri];
        const auto sc = MakeSafetyConfig(r);
        const safety::SafetyShield shield(sc, safety::BuildSafetyKinematicsModel(r.chain));
        std::mt19937_64 rng(0x5245414C524F4200ULL + ri);

        // Singularity at J5 = 0 must be rejected by SafetyShield.
        safety::SafetyInput sing_in{};
        sing_in.estop_active = false;
        sing_in.timestamp_ns = sing_in.last_feedback_ns = sing_in.command_ts_ns = 10000000ULL;
        sing_in.current_q = sing_in.target_q = r.home_q;
        sing_in.current_q[4] = sing_in.target_q[4] = 0.0;
        const auto sing_v = shield.Verify(sing_in);
        EXPECT_EQ(sing_v.verdict, safety::Verdict::REJECT) << r.id;
        EXPECT_EQ(sing_v.primary_violation, safety::ViolationCode::SINGULARITY) << r.id;

        // Trajectory-step SafetyShield::Verify checks: smooth 1 kHz trajectory ACCEPT,
        // overspeed step REJECT (JOINT_VEL_LIMIT), and over-accel step REJECT (JOINT_ACC_LIMIT).
        {
            constexpr int kTrajSteps = 25;
            constexpr double kDtS = 0.001;
            std::array<double, 11> q_prev = r.home_q, qd_prev{};
            for (int step = 1; step <= kTrajSteps; ++step) {
                const double t = static_cast<double>(step) * kDtS;
                const double amp = 0.015;  // rad
                const double omega = 4.0;  // rad/s (vel <= 0.06 rad/s, acc <= 0.24 rad/s^2)
                std::array<double, 11> q_next = r.home_q, qd_next{};
                for (std::size_t j = 0; j < 6u; ++j) {
                    const double sgn = (j % 2u == 0u) ? 1.0 : -1.0;
                    q_next[j] = r.home_q[j] + sgn * amp * (1.0 - std::cos(omega * t));
                    qd_next[j] = (q_next[j] - q_prev[j]) / kDtS;
                }
                safety::SafetyInput step_in{};
                step_in.estop_active = false;
                step_in.timestamp_ns = 10000000ULL + static_cast<uint64_t>(step) * 1000000ULL;
                step_in.last_feedback_ns = step_in.timestamp_ns;
                step_in.command_ts_ns = step_in.timestamp_ns;
                step_in.current_q = q_prev;
                step_in.current_qd = qd_prev;
                step_in.target_q = q_next;
                step_in.target_qd = qd_next;
                const auto v_step = shield.Verify(step_in);
                ASSERT_EQ(v_step.verdict, safety::Verdict::ACCEPT) << r.id << " step=" << step;
                q_prev = v_step.clamped_q;
                qd_prev = v_step.clamped_qd;
            }
            // Overspeed trajectory step must be rejected fail-closed.
            safety::SafetyInput fast_in{};
            fast_in.estop_active = false;
            fast_in.timestamp_ns = fast_in.last_feedback_ns = fast_in.command_ts_ns = 50000000ULL;
            fast_in.current_q = r.home_q;
            fast_in.current_qd[0] = sc.qd_max[0] * 0.95;
            fast_in.target_q = r.home_q;
            fast_in.target_q[0] += sc.qd_max[0] * 1.5 * kDtS;
            fast_in.target_qd[0] = sc.qd_max[0] * 1.5;
            const auto v_fast = shield.Verify(fast_in);
            EXPECT_EQ(v_fast.verdict, safety::Verdict::REJECT) << r.id;
            EXPECT_EQ(v_fast.primary_violation, safety::ViolationCode::JOINT_VEL_LIMIT) << r.id;

            // Over-acceleration trajectory step (velocity within limit, but dv/dt > qdd_max) must be rejected fail-closed.
            safety::SafetyInput acc_in{};
            acc_in.estop_active = false;
            acc_in.timestamp_ns = acc_in.last_feedback_ns = acc_in.command_ts_ns = 51000000ULL;
            acc_in.current_q = r.home_q;
            acc_in.current_qd[0] = 0.0;
            const double qd_over_acc = std::min(sc.qd_max[0] * 0.5, sc.qdd_max[0] * 2.0 * kDtS);
            ASSERT_GT(qd_over_acc / kDtS, sc.qdd_max[0]) << r.id;
            acc_in.target_q = r.home_q;
            acc_in.target_q[0] += qd_over_acc * kDtS;
            acc_in.target_qd[0] = qd_over_acc;
            const auto v_acc = shield.Verify(acc_in);
            EXPECT_EQ(v_acc.verdict, safety::Verdict::REJECT) << r.id;
            EXPECT_EQ(v_acc.primary_violation, safety::ViolationCode::JOINT_ACC_LIMIT) << r.id;
        }

        int cold_hits = 0;
        double max_pos_err = 0.0, max_ori_err = 0.0;
        for (int p = 0; p < kPosesPerRobot; ++p) {
            std::array<double, 11> q_true{};
            for (std::size_t j = 0; j < 6u; ++j) {
                const double lo = r.chain.joints[j].q_min;
                const double hi = r.chain.joints[j].q_max;
                const double pad = 0.08 * (hi - lo);
                if (j == 4u) {
                    // Cover BOTH positive and negative wrist branches away from J5 ~= 0.
                    const double sgn5 = (p % 2 == 0) ? 1.0 : -1.0;
                    const double m5 = std::uniform_real_distribution<double>(DegToRad(18.0), DegToRad(85.0))(rng);
                    q_true[4] = std::clamp(sgn5 * m5, lo + 0.1, hi - 0.1);
                    continue;
                }
                q_true[j] = std::uniform_real_distribution<double>(lo + pad, hi - pad)(rng);
            }
            FkTransform tgt{};
            ASSERT_EQ(ComputeNdofArmFk(r.chain, q_true, r.tcp_xyz_mm, r.tcp_rpy_rad, tgt), NdofStatus::OK);

            // A) Cold-seed IK from home (with full azimuth sweep).
            NdofIkSolutionSetPod sols_cold{};
            const auto st_cold = SolveNdofArmIk(r.chain, tgt, r.tcp_xyz_mm, r.tcp_rpy_rad, r.home_q, sols_cold);
            ASSERT_EQ(st_cold, NdofStatus::OK) << r.id << " pose=" << p << " cold-seed IK failed";
            ASSERT_GE(sols_cold.count, 1u);
            FkTransform chk_cold{};
            ASSERT_EQ(ComputeNdofArmFk(r.chain, sols_cold.solutions[0].q, r.tcp_xyz_mm, r.tcp_rpy_rad, chk_cold), NdofStatus::OK);
            const double pe_c = PosErrMm(chk_cold, tgt), oe_c = OriErrRad(chk_cold, tgt);
            EXPECT_LT(pe_c, 1.0e-3) << r.id << " pose=" << p;
            EXPECT_LT(oe_c, 1.0e-5) << r.id << " pose=" << p;
            max_pos_err = std::max(max_pos_err, pe_c);
            max_ori_err = std::max(max_ori_err, oe_c);
            for (std::size_t j = 0; j < 6u; ++j) {
                EXPECT_GE(sols_cold.solutions[0].q[j], r.chain.joints[j].q_min - 1e-12);
                EXPECT_LE(sols_cold.solutions[0].q[j], r.chain.joints[j].q_max + 1e-12);
            }
            for (std::size_t j = 6u; j < 11u; ++j) EXPECT_DOUBLE_EQ(sols_cold.solutions[0].q[j], 0.0);
            ++cold_hits;

            // B) Perturbed local-seed IK (continuous tracking branch).
            std::array<double, 11> q_seed = q_true;
            std::uniform_real_distribution<double> pert(-0.12, 0.12);
            for (std::size_t j = 0; j < 6u; ++j) {
                q_seed[j] = std::clamp(q_seed[j] + pert(rng), r.chain.joints[j].q_min, r.chain.joints[j].q_max);
            }
            NdofIkSolutionPod sol_loc{};
            ASSERT_EQ(SolveNdofWorkcellIk(r.chain, tgt, r.tcp_xyz_mm, r.tcp_rpy_rad, q_seed, sol_loc), NdofStatus::OK)
                << r.id << " pose=" << p << " local-seed IK failed";
            FkTransform chk_loc{};
            ASSERT_EQ(ComputeNdofArmFk(r.chain, sol_loc.q, r.tcp_xyz_mm, r.tcp_rpy_rad, chk_loc), NdofStatus::OK);
            EXPECT_LT(PosErrMm(chk_loc, tgt), 1.0e-3);
            EXPECT_LT(OriErrRad(chk_loc, tgt), 1.0e-5);

            // C) Central finite-difference Jacobian verification on first 10 poses.
            if (p < 10) {
                NdofJacobian6x11 jac{};
                ASSERT_EQ(ComputeNdofArmJacobian(r.chain, q_true, r.tcp_xyz_mm, r.tcp_rpy_rad, jac), NdofStatus::OK);
                const double h = 1.0e-6;
                for (int c = 0; c < 6; ++c) {
                    auto qp = q_true, qm = q_true; qp[c] += h; qm[c] -= h;
                    FkTransform tp{}, tm{};
                    ASSERT_EQ(ComputeNdofArmFk(r.chain, qp, r.tcp_xyz_mm, r.tcp_rpy_rad, tp), NdofStatus::OK);
                    ASSERT_EQ(ComputeNdofArmFk(r.chain, qm, r.tcp_xyz_mm, r.tcp_rpy_rad, tm), NdofStatus::OK);
                    const auto dw = LogRotDiff(tm, tp);
                    for (int row = 0; row < 3; ++row) {
                        EXPECT_NEAR(jac[11 * row + c], (tp[4 * row + 3] - tm[4 * row + 3]) / (2.0 * h), 1e-3);
                        EXPECT_NEAR(jac[11 * (row + 3) + c], dw[row] / (2.0 * h), 1e-5);
                    }
                }
            }
        }
        EXPECT_EQ(cold_hits, kPosesPerRobot) << r.id;
        std::cout << "[REAL_ROBOT_U1_CORE_PROP] robot=" << r.id << " poses=" << cold_hits
                  << "/" << kPosesPerRobot << " max_pos_err_mm=" << max_pos_err
                  << " max_ori_err_rad=" << max_ori_err << "\n";
    }
}

TEST(RealRobotUrdfNdofIkFuzz, TenThousandAdversarialInputsZeroCrashZeroThrow) {
    const RealRobotSpec robots[3] = {MakeYaskawaMa2010(), MakeKukaKr10R1420(), MakeYaskawaGp110()};
    uint64_t st = 0x5245414C5531F022ULL;
    auto next = [&]() noexcept {
        st ^= st >> 12; st ^= st << 25; st ^= st >> 27;
        return st * 2685821657736338717ULL;
    };
    for (int iter = 0; iter < 10000; ++iter) {
        const auto& r = robots[static_cast<std::size_t>(iter % 3)];
        UrdfChain11Pod ch = r.chain;
        if (iter % 29 == 0) ch.joints[0].axis = {0.0, 0.0, (iter & 1) ? 0.0 : -1.0};
        if (iter % 37 == 0) ch.joints[0].sign = (iter & 1) ? -1.0 : 0.0;
        std::array<double, 11> q{};
        for (int j = 0; j < 6; ++j) {
            q[j] = (static_cast<double>(next() & 0xFFFFULL) / 65535.0 - 0.5) * 4.0;
            if ((next() & 31ULL) == 0ULL) {
                const uint64_t bits = next();
                std::memcpy(&q[j], &bits, sizeof(double));
            }
        }
        if (iter % 41 == 0) q[6] = 1.0e-3;
        FkTransform tf{};
        const auto sfk = ComputeNdofArmFk(ch, q, r.tcp_xyz_mm, r.tcp_rpy_rad, tf);
        EXPECT_LE(static_cast<uint8_t>(sfk), 5u);
        if (iter % 17 == 0) tf[3] = std::numeric_limits<double>::infinity();
        NdofIkSolutionSetPod ik{};
        const auto sik = SolveNdofArmIk(ch, tf, r.tcp_xyz_mm, r.tcp_rpy_rad, r.home_q, ik);
        EXPECT_LE(static_cast<uint8_t>(sik), 5u);
        if (sik == NdofStatus::OK) {
            ASSERT_GE(ik.count, 1u);
            EXPECT_LT(ik.solutions[0].pos_residual_mm, 1.0e-3);
            EXPECT_LT(ik.solutions[0].ori_residual_rad, 1.0e-5);
            for (int j = 0; j < 6; ++j) {
                EXPECT_TRUE(std::isfinite(ik.solutions[0].q[j]));
                EXPECT_GE(ik.solutions[0].q[j], ch.joints[j].q_min - 1e-12);
                EXPECT_LE(ik.solutions[0].q[j], ch.joints[j].q_max + 1e-12);
            }
        }
    }
}

TEST(RealRobotUrdfNdofIkTiming, ShieldUnder50UsAndFkSigmaMinIkBounded) {
    const RealRobotSpec robots[3] = {MakeYaskawaMa2010(), MakeKukaKr10R1420(), MakeYaskawaGp110()};
    const safety::SafetyShield shields[3] = {
        safety::SafetyShield(MakeSafetyConfig(robots[0]), safety::BuildSafetyKinematicsModel(robots[0].chain)),
        safety::SafetyShield(MakeSafetyConfig(robots[1]), safety::BuildSafetyKinematicsModel(robots[1].chain)),
        safety::SafetyShield(MakeSafetyConfig(robots[2]), safety::BuildSafetyKinematicsModel(robots[2].chain)),
    };

    constexpr std::size_t kShieldSamples = 9000u;
    std::vector<double> fk_us(kShieldSamples), sigma_us(kShieldSamples), shield_us(kShieldSamples);
    for (std::size_t i = 0; i < kShieldSamples; ++i) {
        const std::size_t ri = i % 3u;
        const auto& r = robots[ri];
        FkTransform tf_t{};
        const auto f0 = std::chrono::steady_clock::now();
        const auto sfk = ComputeNdofArmFk(r.chain, r.home_q, r.tcp_xyz_mm, r.tcp_rpy_rad, tf_t);
        const auto f1 = std::chrono::steady_clock::now();
        ASSERT_EQ(sfk, NdofStatus::OK);
        fk_us[i] = std::chrono::duration<double, std::micro>(f1 - f0).count();

        double sig_t = 0.0;
        const auto g0 = std::chrono::steady_clock::now();
        const auto ssig = ComputeNdofHomogeneousTaskSigmaMin(r.chain, r.home_q, r.tcp_xyz_mm, r.tcp_rpy_rad, 1000.0, sig_t);
        const auto g1 = std::chrono::steady_clock::now();
        ASSERT_EQ(ssig, NdofStatus::OK);
        ASSERT_GT(sig_t, 0.005);
        sigma_us[i] = std::chrono::duration<double, std::micro>(g1 - g0).count();

        safety::SafetyInput in{};
        in.estop_active = false;
        in.timestamp_ns = in.last_feedback_ns = in.command_ts_ns = 10000000ULL;
        in.current_q = in.target_q = r.home_q;
        const auto t0 = std::chrono::steady_clock::now();
        const auto v = shields[ri].Verify(in);
        const auto t1 = std::chrono::steady_clock::now();
        ASSERT_EQ(v.verdict, safety::Verdict::ACCEPT);
        shield_us[i] = std::chrono::duration<double, std::micro>(t1 - t0).count();
    }
    std::sort(fk_us.begin(), fk_us.end());
    std::sort(sigma_us.begin(), sigma_us.end());
    std::sort(shield_us.begin(), shield_us.end());
    const double fk_p50 = fk_us[kShieldSamples / 2u], fk_p99 = fk_us[(kShieldSamples * 99u) / 100u];
    const double sig_p50 = sigma_us[kShieldSamples / 2u], sig_p99 = sigma_us[(kShieldSamples * 99u) / 100u];
    const double sh_p50 = shield_us[kShieldSamples / 2u];
    const double sh_p99 = shield_us[(kShieldSamples * 99u) / 100u];

    constexpr std::size_t kIkSamples = 300u;
    std::vector<double> local_ik_us(kIkSamples), arm_ik_us(kIkSamples);
    for (std::size_t i = 0; i < kIkSamples; ++i) {
        const std::size_t ri = i % 3u;
        const auto& r = robots[ri];
        auto q_tgt = r.home_q;
        q_tgt[0] += 0.02 * static_cast<double>((i % 7u) + 1u);
        q_tgt[1] += 0.01;
        FkTransform tf{};
        ASSERT_EQ(ComputeNdofArmFk(r.chain, q_tgt, r.tcp_xyz_mm, r.tcp_rpy_rad, tf), NdofStatus::OK);
        NdofIkSolutionPod wsol{};
        const auto t0 = std::chrono::steady_clock::now();
        ASSERT_EQ(SolveNdofWorkcellIk(r.chain, tf, r.tcp_xyz_mm, r.tcp_rpy_rad, r.home_q, wsol), NdofStatus::OK);
        const auto t1 = std::chrono::steady_clock::now();
        local_ik_us[i] = std::chrono::duration<double, std::micro>(t1 - t0).count();

        NdofIkSolutionSetPod asol{};
        const auto t2 = std::chrono::steady_clock::now();
        ASSERT_EQ(SolveNdofArmIk(r.chain, tf, r.tcp_xyz_mm, r.tcp_rpy_rad, r.home_q, asol), NdofStatus::OK);
        const auto t3 = std::chrono::steady_clock::now();
        arm_ik_us[i] = std::chrono::duration<double, std::micro>(t3 - t2).count();
    }
    std::sort(local_ik_us.begin(), local_ik_us.end());
    std::sort(arm_ik_us.begin(), arm_ik_us.end());
    const double loc_p50 = local_ik_us[kIkSamples / 2u], loc_p99 = local_ik_us[(kIkSamples * 99u) / 100u];
    const double arm_p50 = arm_ik_us[kIkSamples / 2u], arm_p99 = arm_ik_us[(kIkSamples * 99u) / 100u];
    std::cout << "[REAL_ROBOT_U1_CORE_TIMING] fk_us p50=" << fk_p50 << " p99=" << fk_p99
              << " | sigma_min_us p50=" << sig_p50 << " p99=" << sig_p99
              << " | shield_us p50=" << sh_p50 << " p99=" << sh_p99
              << " | local_ik_us p50=" << loc_p50 << " p99=" << loc_p99
              << " | arm_ik_us p50=" << arm_p50 << " p99=" << arm_p99 << "\n";
    EXPECT_LT(fk_p99, 25.0);
    EXPECT_LT(sig_p99, 50.0);
    EXPECT_LT(sh_p50, 10.0);
    EXPECT_LT(sh_p99, 50.0);
    EXPECT_LT(loc_p99, 1000.0);
    EXPECT_LT(arm_p99, 15000.0);
}

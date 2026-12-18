#include "robotcore/safety/SafetyConfig.hpp"
#include "robotcore/config/RobotPackageLoader.hpp"
#include <gtest/gtest.h>
#include <array>
#include <cstddef>
#include <cstdint>
#include <type_traits>

// Deliberately do NOT include SafetyShield.hpp to prove compile-time decoupling.
namespace robotcore::safety {
class SafetyShield;
struct SafetyInput;
struct SafetyVerdict;
}  // namespace robotcore::safety

namespace {
template <typename T, typename = void>
struct IsComplete : std::false_type {};

template <typename T>
struct IsComplete<T, std::void_t<decltype(sizeof(T))>> : std::true_type {};

using robotcore::config::RobotPackage;
using robotcore::safety::DhLink;
using robotcore::safety::MAX_JOINTS;
using robotcore::safety::SafetyConfig;
using robotcore::safety::SafetyInput;
using robotcore::safety::SafetyShield;
using robotcore::safety::SafetyVerdict;
using robotcore::safety::Strictness;

// Compile-time decoupling: SafetyConfig.hpp and RobotPackageLoader.hpp must not pull in SafetyShield.
static_assert(!IsComplete<SafetyShield>::value, "SafetyShield must remain incomplete without SafetyShield.hpp");
static_assert(!IsComplete<SafetyInput>::value, "SafetyInput must remain incomplete without SafetyShield.hpp");
static_assert(!IsComplete<SafetyVerdict>::value, "SafetyVerdict must remain incomplete without SafetyShield.hpp");
static_assert(IsComplete<SafetyConfig>::value, "SafetyConfig must be complete via SafetyConfig.hpp");
static_assert(IsComplete<DhLink>::value, "DhLink must be complete via SafetyConfig.hpp");
static_assert(IsComplete<Strictness>::value, "Strictness must be complete via SafetyConfig.hpp");
static_assert(IsComplete<RobotPackage>::value, "RobotPackage must be complete via RobotPackageLoader.hpp");

// Constants and type traits.
static_assert(MAX_JOINTS == RT_MAX_JOINTS && MAX_JOINTS == 11, "MAX_JOINTS must match RT_MAX_JOINTS (11)");
static_assert(std::is_same_v<std::underlying_type_t<Strictness>, uint8_t>, "Strictness underlying type must be uint8_t");
static_assert(std::is_standard_layout_v<DhLink>, "DhLink must remain standard-layout");
static_assert(std::is_trivially_copyable_v<DhLink>, "DhLink must remain trivially copyable");
static_assert(std::is_nothrow_move_assignable_v<DhLink>, "DhLink must be nothrow move-assignable");
static_assert(std::is_standard_layout_v<SafetyConfig>, "SafetyConfig must remain standard-layout");
static_assert(std::is_trivially_copyable_v<SafetyConfig>, "SafetyConfig must remain trivially copyable");
static_assert(std::is_nothrow_move_assignable_v<SafetyConfig>, "SafetyConfig must be nothrow move-assignable");
static_assert(std::is_nothrow_move_assignable_v<RobotPackage>, "RobotPackage must remain nothrow move-assignable");

// Exact field types.
static_assert(std::is_same_v<decltype(DhLink::a_mm), double>);
static_assert(std::is_same_v<decltype(DhLink::alpha_rad), double>);
static_assert(std::is_same_v<decltype(DhLink::d_mm), double>);
static_assert(std::is_same_v<decltype(DhLink::theta_offset_rad), double>);
static_assert(std::is_same_v<decltype(DhLink::sign), double>);

static_assert(std::is_same_v<decltype(SafetyConfig::q_min), std::array<double, MAX_JOINTS>>);
static_assert(std::is_same_v<decltype(SafetyConfig::q_max), std::array<double, MAX_JOINTS>>);
static_assert(std::is_same_v<decltype(SafetyConfig::qd_max), std::array<double, MAX_JOINTS>>);
static_assert(std::is_same_v<decltype(SafetyConfig::qdd_max), std::array<double, MAX_JOINTS>>);
static_assert(std::is_same_v<decltype(SafetyConfig::num_joints), int>);
static_assert(std::is_same_v<decltype(SafetyConfig::cycle_ns), uint64_t>);
static_assert(std::is_same_v<decltype(SafetyConfig::stale_feedback_ns), uint64_t>);
static_assert(std::is_same_v<decltype(SafetyConfig::stale_command_ns), uint64_t>);
static_assert(std::is_same_v<decltype(SafetyConfig::strictness), Strictness>);
static_assert(std::is_same_v<decltype(SafetyConfig::check_velocity), bool>);
static_assert(std::is_same_v<decltype(SafetyConfig::check_acceleration), bool>);
static_assert(std::is_same_v<decltype(SafetyConfig::check_cartesian), bool>);
static_assert(std::is_same_v<decltype(SafetyConfig::check_singularity), bool>);
static_assert(std::is_same_v<decltype(SafetyConfig::check_process), bool>);
static_assert(std::is_same_v<decltype(SafetyConfig::kinematics_configured), bool>);
static_assert(std::is_same_v<decltype(SafetyConfig::dh), std::array<DhLink, 6>>);
static_assert(std::is_same_v<decltype(SafetyConfig::tcp_xyz_mm), std::array<double, 3>>);
static_assert(std::is_same_v<decltype(SafetyConfig::tcp_rpy_rad), std::array<double, 3>>);
static_assert(std::is_same_v<decltype(SafetyConfig::workspace_x_min), double>);
static_assert(std::is_same_v<decltype(SafetyConfig::workspace_x_max), double>);
static_assert(std::is_same_v<decltype(SafetyConfig::workspace_y_min), double>);
static_assert(std::is_same_v<decltype(SafetyConfig::workspace_y_max), double>);
static_assert(std::is_same_v<decltype(SafetyConfig::workspace_z_min), double>);
static_assert(std::is_same_v<decltype(SafetyConfig::workspace_z_max), double>);
static_assert(std::is_same_v<decltype(SafetyConfig::sigma_min_threshold), double>);
static_assert(std::is_same_v<decltype(SafetyConfig::jacobian_linear_scale_mm), double>);
static_assert(std::is_same_v<decltype(SafetyConfig::torch_angle_max_deg), double>);
static_assert(std::is_same_v<decltype(SafetyConfig::travel_speed_max_mm_s), double>);
static_assert(std::is_same_v<decltype(SafetyConfig::wire_feed_max_mm_min), double>);
static_assert(std::is_same_v<decltype(SafetyConfig::work_normal), std::array<double, 3>>);

// Layout preservation: DhLink.
static_assert(sizeof(DhLink) == 40, "DhLink size changed");
static_assert(alignof(DhLink) == 8, "DhLink alignment changed");
static_assert(offsetof(DhLink, a_mm) == 0);
static_assert(offsetof(DhLink, alpha_rad) == 8);
static_assert(offsetof(DhLink, d_mm) == 16);
static_assert(offsetof(DhLink, theta_offset_rad) == 24);
static_assert(offsetof(DhLink, sign) == 32);

// Layout preservation: SafetyConfig.
static_assert(sizeof(SafetyConfig) == 792, "SafetyConfig size changed");
static_assert(alignof(SafetyConfig) == 8, "SafetyConfig alignment changed");
static_assert(offsetof(SafetyConfig, q_min) == 0);
static_assert(offsetof(SafetyConfig, q_max) == 88);
static_assert(offsetof(SafetyConfig, qd_max) == 176);
static_assert(offsetof(SafetyConfig, qdd_max) == 264);
static_assert(offsetof(SafetyConfig, num_joints) == 352);
static_assert(offsetof(SafetyConfig, cycle_ns) == 360);
static_assert(offsetof(SafetyConfig, stale_feedback_ns) == 368);
static_assert(offsetof(SafetyConfig, stale_command_ns) == 376);
static_assert(offsetof(SafetyConfig, strictness) == 384);
static_assert(offsetof(SafetyConfig, check_velocity) == 385);
static_assert(offsetof(SafetyConfig, check_acceleration) == 386);
static_assert(offsetof(SafetyConfig, check_cartesian) == 387);
static_assert(offsetof(SafetyConfig, check_singularity) == 388);
static_assert(offsetof(SafetyConfig, check_process) == 389);
static_assert(offsetof(SafetyConfig, kinematics_configured) == 390);
static_assert(offsetof(SafetyConfig, dh) == 392);
static_assert(offsetof(SafetyConfig, tcp_xyz_mm) == 632);
static_assert(offsetof(SafetyConfig, tcp_rpy_rad) == 656);
static_assert(offsetof(SafetyConfig, workspace_x_min) == 680);
static_assert(offsetof(SafetyConfig, workspace_x_max) == 688);
static_assert(offsetof(SafetyConfig, workspace_y_min) == 696);
static_assert(offsetof(SafetyConfig, workspace_y_max) == 704);
static_assert(offsetof(SafetyConfig, workspace_z_min) == 712);
static_assert(offsetof(SafetyConfig, workspace_z_max) == 720);
static_assert(offsetof(SafetyConfig, sigma_min_threshold) == 728);
static_assert(offsetof(SafetyConfig, jacobian_linear_scale_mm) == 736);
static_assert(offsetof(SafetyConfig, torch_angle_max_deg) == 744);
static_assert(offsetof(SafetyConfig, travel_speed_max_mm_s) == 752);
static_assert(offsetof(SafetyConfig, wire_feed_max_mm_min) == 760);
static_assert(offsetof(SafetyConfig, work_normal) == 768);
}  // namespace

TEST(SafetyConfigApi, DecoupledFromSafetyShieldHeader) {
    EXPECT_FALSE(IsComplete<SafetyShield>::value);
    EXPECT_FALSE(IsComplete<SafetyInput>::value);
    EXPECT_FALSE(IsComplete<SafetyVerdict>::value);
    EXPECT_TRUE(IsComplete<SafetyConfig>::value);
    EXPECT_TRUE(IsComplete<DhLink>::value);
    EXPECT_TRUE(IsComplete<Strictness>::value);
    RobotPackage pkg;
    EXPECT_EQ(pkg.safety.num_joints, 0);
}

TEST(SafetyConfigApi, StrictnessEnumValuesUnchanged) {
    EXPECT_EQ(static_cast<uint8_t>(Strictness::SOFT_CLAMP), 0u);
    EXPECT_EQ(static_cast<uint8_t>(Strictness::HARD_REJECT), 1u);
    EXPECT_EQ(static_cast<uint8_t>(Strictness::MIXED), 2u);
}

TEST(SafetyConfigApi, DhLinkDefaultValuesPreserved) {
    const DhLink link{};
    EXPECT_DOUBLE_EQ(link.a_mm, 0.0);
    EXPECT_DOUBLE_EQ(link.alpha_rad, 0.0);
    EXPECT_DOUBLE_EQ(link.d_mm, 0.0);
    EXPECT_DOUBLE_EQ(link.theta_offset_rad, 0.0);
    EXPECT_DOUBLE_EQ(link.sign, 1.0);
}

TEST(SafetyConfigApi, SafetyConfigDefaultValuesFailClosedAndUnchanged) {
    const SafetyConfig cfg{};
    for (int i = 0; i < MAX_JOINTS; ++i) {
        EXPECT_DOUBLE_EQ(cfg.q_min[i], 0.0);
        EXPECT_DOUBLE_EQ(cfg.q_max[i], 0.0);
        EXPECT_DOUBLE_EQ(cfg.qd_max[i], 0.0);
        EXPECT_DOUBLE_EQ(cfg.qdd_max[i], 0.0);
    }
    EXPECT_EQ(cfg.num_joints, 0);
    EXPECT_EQ(cfg.cycle_ns, 1000000u);
    EXPECT_EQ(cfg.stale_feedback_ns, 5000000u);
    EXPECT_EQ(cfg.stale_command_ns, 2000000u);
    EXPECT_EQ(cfg.strictness, Strictness::MIXED);
    EXPECT_TRUE(cfg.check_velocity);
    EXPECT_TRUE(cfg.check_acceleration);
    EXPECT_FALSE(cfg.check_cartesian);
    EXPECT_FALSE(cfg.check_singularity);
    EXPECT_FALSE(cfg.check_process);
    EXPECT_FALSE(cfg.kinematics_configured);
    for (const auto& link : cfg.dh) {
        EXPECT_DOUBLE_EQ(link.a_mm, 0.0);
        EXPECT_DOUBLE_EQ(link.alpha_rad, 0.0);
        EXPECT_DOUBLE_EQ(link.d_mm, 0.0);
        EXPECT_DOUBLE_EQ(link.theta_offset_rad, 0.0);
        EXPECT_DOUBLE_EQ(link.sign, 1.0);
    }
    for (int i = 0; i < 3; ++i) {
        EXPECT_DOUBLE_EQ(cfg.tcp_xyz_mm[i], 0.0);
        EXPECT_DOUBLE_EQ(cfg.tcp_rpy_rad[i], 0.0);
    }
    EXPECT_DOUBLE_EQ(cfg.workspace_x_min, 0.0);
    EXPECT_DOUBLE_EQ(cfg.workspace_x_max, 0.0);
    EXPECT_DOUBLE_EQ(cfg.workspace_y_min, 0.0);
    EXPECT_DOUBLE_EQ(cfg.workspace_y_max, 0.0);
    EXPECT_DOUBLE_EQ(cfg.workspace_z_min, 0.0);
    EXPECT_DOUBLE_EQ(cfg.workspace_z_max, 0.0);
    EXPECT_DOUBLE_EQ(cfg.sigma_min_threshold, 0.0);
    EXPECT_DOUBLE_EQ(cfg.jacobian_linear_scale_mm, 0.0);
    EXPECT_DOUBLE_EQ(cfg.torch_angle_max_deg, 0.0);
    EXPECT_DOUBLE_EQ(cfg.travel_speed_max_mm_s, 0.0);
    EXPECT_DOUBLE_EQ(cfg.wire_feed_max_mm_min, 0.0);
    EXPECT_DOUBLE_EQ(cfg.work_normal[0], 0.0);
    EXPECT_DOUBLE_EQ(cfg.work_normal[1], 0.0);
    EXPECT_DOUBLE_EQ(cfg.work_normal[2], 1.0);
}

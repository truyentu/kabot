#pragma once

#include "robotcore/kinematics/KinematicsTypes.hpp"
#include "robotcore/kinematics/NdofKinematics.hpp"
#include "robotcore/kinematics/UrdfForwardKinematics.hpp"
#include "robotcore/safety/SafetyConfig.hpp"
#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace robotcore::config {

enum class LoadError : uint8_t {
    NONE = 0,
    IO,
    YAML,
    MISSING_FIELD,
    INVALID_VALUE,
    UNSUPPORTED
};

enum class ExternalAxisKind : uint8_t {
    ROTARY = 0,
    PRISMATIC = 1
};

struct ExternalAxisConfig {
    std::string name;
    ExternalAxisKind kind = ExternalAxisKind::ROTARY;
    std::array<double, 3> origin_xyz_mm{};
    std::array<double, 3> origin_rpy_rad{};
    std::array<double, 3> axis{0.0, 0.0, 1.0};
    double q_min_rad = 0.0;               // rad (ROTARY) or SI m (PRISMATIC, ADR-009)
    double q_max_rad = 0.0;               // rad (ROTARY) or SI m (PRISMATIC, ADR-009)
    double max_velocity_rad_s = 0.0;      // rad/s (ROTARY) or SI m/s (PRISMATIC, ADR-009)
    double max_acceleration_rad_s2 = 0.0; // rad/s^2 (ROTARY) or SI m/s^2 (PRISMATIC, ADR-009)
    double home_rad = 0.0;                // rad (ROTARY) or SI m (PRISMATIC, ADR-009)
};

struct ExternalPositionerFrameConfig {
    std::array<double, 3> base_xyz_mm{};
    std::array<double, 3> base_rpy_rad{};
    std::array<double, 3> faceplate_xyz_mm{};
    std::array<double, 3> faceplate_rpy_rad{};
    bool configured = false;
};

struct MotionLimitsConfig {
    std::array<double, kinematics::MAX_ROBOT_JOINTS> max_jerk_rad_s3{};
    std::array<double, safety::MAX_JOINTS> all_max_jerk_rad_s3{};
    bool has_jerk_limits = false;
};

struct RobotPackage {
    kinematics::RobotKinConfig kinematics;
    kinematics::UrdfChain6Pod urdf;
    kinematics::UrdfChain11Pod ndof_urdf{};
    safety::SafetyConfig safety;
    MotionLimitsConfig motion;
    std::vector<ExternalAxisConfig> external_axes;
    ExternalPositionerFrameConfig positioner_frame;
};

struct LoadStatus {
    bool ok = false;
    LoadError error = LoadError::YAML;
    const char* message = "";
};

// Non-RT initialization only. Supports convention: standard_dh (6R + rotary external axes)
// and convention: urdf_ndof (3..7 mixed R/P arm + 0..5 rotary/prismatic external axes, total <= 11;
// YAML mm converted *1e-3 -> SI m, deg -> rad per ADR-009). Failure leaves out unchanged.
LoadStatus LoadRobotPackage(const std::string& path, RobotPackage& out) noexcept;

}  // namespace robotcore::config

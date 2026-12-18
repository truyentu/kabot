#pragma once
#include "robotcore/config/RobotPackageLoader.hpp"
#include <yaml-cpp/yaml.h>
#include <string>

namespace robotcore::config::detail {
bool IsValidUtf8PathNoNul(const std::string& s) noexcept;
LoadStatus ParseSafetyProfile(const YAML::Node& node, safety::SafetyConfig& config);
LoadStatus ValidateOptionalUrdfBlock(const YAML::Node& kinematics_node, RobotPackage& candidate);
void PopulateStandardDhNdofChain(RobotPackage& candidate) noexcept;
LoadStatus ParseUrdfNdofPackage(const YAML::Node& root, const std::string& name,
                                const YAML::Node& kinematics_node, RobotPackage& package);
}  // namespace robotcore::config::detail

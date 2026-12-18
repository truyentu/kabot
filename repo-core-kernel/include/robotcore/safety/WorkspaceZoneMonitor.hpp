/**
 * Clean-room KSS §6.13 Oriented 3D Cartesian & Multi-Axis Workspace Zone Monitor (F052; B17-U1 / B20-U2).
 * Fixed-size POD, noexcept, zero-heap (#define EIGEN_NO_MALLOC), zero throw, fail-closed (3..11 axes).
 */
#pragma once
#include "robotcore/kinematics/NdofKinematics.hpp"
#include "robotcore/safety/SafetyConfig.hpp"
#include <array>
#include <cstdint>
#include <type_traits>
#include <utility>

namespace robotcore::safety {
constexpr std::size_t MAX_WORKSPACE_ZONES = 8;
enum class ZoneMode : uint8_t {
    DISABLED = 0,
    INSIDE_STOP = 1,       // Keep-out box: violation when monitored point is inside/on box
    OUTSIDE_STOP = 2,      // Cell containment: violation when monitored point leaves box
    INSIDE_PERMITTED = 3   // Permitted station union: robot must lie fully inside >= 1 permitted zone
};
enum class ZoneVerdict : uint8_t {
    CLEAR = 0, CARTESIAN_ZONE_VIOLATION = 1, AXIS_ZONE_VIOLATION = 2, INVALID_CONFIG = 3, INVALID_INPUT = 4
};
enum class MonitoredPointKind : uint8_t { NONE = 0, TCP = 1, FLANGE = 2, WRIST_CENTER = 3 };

struct CartesianZonePod {
    uint8_t id = 0;
    ZoneMode mode = ZoneMode::DISABLED;
    bool check_flange_and_wrist = true;
    uint8_t reserved[5]{};
    std::array<double, 3> origin_xyz_mm{0.0, 0.0, 0.0}, origin_rpy_rad{0.0, 0.0, 0.0};
    std::array<double, 3> min_xyz_mm{0.0, 0.0, 0.0}, max_xyz_mm{0.0, 0.0, 0.0};
};
struct AxisZonePod {
    uint8_t id = 0;
    ZoneMode mode = ZoneMode::DISABLED;
    uint16_t axis_mask = 0;  // Bit j (0..10) selects active axis j
    uint8_t reserved[4]{};
    std::array<double, MAX_JOINTS> min_rad{}, max_rad{};  // rad (revolute) or SI m (prismatic)
};
struct WorkspaceZoneSetPod {
    std::array<CartesianZonePod, MAX_WORKSPACE_ZONES> cartesian{};
    std::array<AxisZonePod, MAX_WORKSPACE_ZONES> axis{};
    uint8_t cartesian_count = 0, axis_count = 0, reserved[6]{};
};
struct WorkspaceZoneReportPod {
    ZoneVerdict verdict = ZoneVerdict::INVALID_CONFIG;
    uint8_t violated_zone_id = 0;
    MonitoredPointKind point_kind = MonitoredPointKind::NONE;
    int8_t violated_axis_index = -1;
    uint8_t active_zones_checked = 0, reserved[3]{};
    double signed_margin_mm_or_rad = 0.0;  // <= 0 when violating, >= 0 when clear
};

const char* ToString(ZoneVerdict verdict) noexcept;
const char* ToString(ZoneMode mode) noexcept;
bool IsValidWorkspaceZoneSet(const SafetyConfig& safety_cfg, const WorkspaceZoneSetPod& zones) noexcept;
bool IsValidWorkspaceZoneSet(const SafetyConfig& safety_cfg, const kinematics::UrdfChain11Pod& ndof_chain,
                             const WorkspaceZoneSetPod& zones) noexcept;
WorkspaceZoneReportPod EvaluateWorkspaceZones(
    const SafetyConfig& safety_cfg, const WorkspaceZoneSetPod& zones, const std::array<double, MAX_JOINTS>& q_rad) noexcept;
WorkspaceZoneReportPod EvaluateWorkspaceZones(
    const SafetyConfig& safety_cfg, const kinematics::UrdfChain11Pod& ndof_chain,
    const WorkspaceZoneSetPod& zones, const std::array<double, MAX_JOINTS>& q_rad_or_m) noexcept;

static_assert(std::is_trivially_copyable_v<CartesianZonePod> && std::is_standard_layout_v<CartesianZonePod> &&
              std::is_trivially_copyable_v<AxisZonePod> && std::is_standard_layout_v<AxisZonePod> &&
              std::is_trivially_copyable_v<WorkspaceZoneSetPod> && std::is_standard_layout_v<WorkspaceZoneSetPod> &&
              std::is_trivially_copyable_v<WorkspaceZoneReportPod> && std::is_standard_layout_v<WorkspaceZoneReportPod>);
static_assert(noexcept(ToString(ZoneVerdict::CLEAR)) && noexcept(ToString(ZoneMode::DISABLED)) &&
              noexcept(IsValidWorkspaceZoneSet(std::declval<const SafetyConfig&>(), std::declval<const WorkspaceZoneSetPod&>())) &&
              noexcept(EvaluateWorkspaceZones(std::declval<const SafetyConfig&>(), std::declval<const WorkspaceZoneSetPod&>(),
                                              std::declval<const std::array<double, MAX_JOINTS>&>())));
}  // namespace robotcore::safety

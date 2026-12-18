// Non-RT N-DOF (3..11 mixed Revolute rad / Prismatic SI m) cell support, ISO 10218-1 T1 <= 0.250 m/s cap,
// capsule-chain builder, QP11 Cartesian jog planner, and IPC payload helpers (B20-U4 / ADR-009).
#pragma once
#include "robotcontroller/jobs/JobManager.hpp"
#include <nlohmann/json.hpp>
#include <robotcore/kinematics/AnalyticalPieperIK.hpp>
#include <robotcore/kinematics/GeometricJacobian.hpp>
#include <robotcore/kinematics/NdofKinematics.hpp>
#include <robotcore/safety/SafetyShield.hpp>
#include <robotcore/trajectory/JointPtpN.hpp>
#include <array>
#include <cstddef>
#include <cstdint>
#include <string>

namespace robotcontroller::planning {

constexpr double kIsoT1MaxPrismaticVelMPerS = 0.250;  // 250 mm/s in SI m/s (ISO 10218-1 T1 cap)

struct CapsuleRadiiConfig;

struct NdofCapsule3D {
    std::array<double, 3> p0{}, p1{};
    double radius_mm = 20.0;
    int link_idx = 0;
    bool is_torch = false;
    uint8_t slot_id = 0;
};

bool IsSupportedControllerPackage(const robotcore::config::RobotPackage& pkg) noexcept;
bool IsLegacy6rStandardDh(const robotcore::config::RobotPackage& pkg) noexcept;
bool IsArm6Package(const robotcore::config::RobotPackage& pkg) noexcept;
robotcore::trajectory::JointMotionCap6 ToMotionCap6(const robotcore::trajectory::JointMotionCapN& cap_n) noexcept;
bool ComputePackageFk6(const robotcore::config::RobotPackage& pkg, const std::array<double, 6>& q6,
                       const std::array<double, 3>& tcp_xyz_mm, const std::array<double, 3>& tcp_rpy_rad,
                       robotcore::kinematics::FkTransform& out_fk) noexcept;
bool ComputePackageJacobian6(const robotcore::config::RobotPackage& pkg, const std::array<double, 6>& q6,
                             const std::array<double, 3>& tcp_xyz_mm, const std::array<double, 3>& tcp_rpy_rad,
                             robotcore::kinematics::GeometricJacobian& out_jac) noexcept;
bool SolvePackageIk6(const robotcore::config::RobotPackage& pkg, const robotcore::kinematics::FkTransform& target_tf,
                     const std::array<double, 3>& tcp_xyz_mm, const std::array<double, 3>& tcp_rpy_rad,
                     const std::array<double, 6>& seed_q, robotcore::kinematics::PieperIkSolutionSet& out_set) noexcept;
bool SolvePackageNearestIk6(const robotcore::config::RobotPackage& pkg, const robotcore::kinematics::FkTransform& target_tf,
                            const std::array<double, 3>& tcp_xyz_mm, const std::array<double, 3>& tcp_rpy_rad,
                            const std::array<double, 6>& seed_q, std::array<double, 6>& out_q) noexcept;
const robotcore::kinematics::UrdfChain11Pod* OptionalNdofChainPtr(const robotcore::config::RobotPackage& pkg) noexcept;
uint16_t ComputeJointKindMask11(const robotcore::config::RobotPackage& pkg) noexcept;
robotcore::safety::SafetyKinematicsModelPod BuildPackageSafetyModel(const robotcore::config::RobotPackage& pkg) noexcept;
bool VerifyPoseShield11Pkg(const robotcore::config::RobotPackage& pkg, const std::array<double, 11>& q11) noexcept;
robotcore::trajectory::JointMotionCapN DeriveNdofMotionCapN(const robotcore::config::RobotPackage& pkg, bool is_t1) noexcept;
std::array<double, 11> BuildPackageHomeJoints11(const robotcore::config::RobotPackage& pkg) noexcept;
bool ComputeAuthoritativeTcpPose11(const robotcore::config::RobotPackage& pkg, const jobs::ToolFrameSnapshot& active_tool,
                                   const std::array<double, 11>& q11, std::array<double, 3>& out_xyz_mm, std::array<double, 3>& out_rpy_rad) noexcept;
bool BuildNdofCapsules11(const robotcore::config::RobotPackage& pkg, const jobs::ToolFrameSnapshot& tool,
                         const std::array<double, 11>& q11, std::array<NdofCapsule3D, 16>& out_caps, std::size_t& out_count,
                         const CapsuleRadiiConfig* radii = nullptr, double safety_margin_mm = 8.0) noexcept;
jobs::MotionStatus PlanNdofCartesianJog(const robotcore::config::RobotPackage& pkg, const robotcore::trajectory::JointMotionLimitsN& t1_limits_n,
                                        const std::array<double, 11>& start_q11, double dx_mm, double dy_mm, double dz_mm,
                                        double speed_scale, robotcore::trajectory::JointPtpNPlan& out_plan) noexcept;
nlohmann::json BuildRobotCatalogEntryJson(const std::string& model_id, const robotcore::config::RobotPackage& pkg);
nlohmann::json BuildActiveRobotPayloadJson(const std::string& model_id, const robotcore::config::RobotPackage& pkg, const jobs::ToolFrameSnapshot& active_tool);
nlohmann::json BuildJointPositionsPayloadJson(const robotcore::config::RobotPackage& pkg, const jobs::ToolFrameSnapshot& active_tool,
                                              const std::array<double, 11>& q11, const std::array<double, 11>& qd11,
                                              const std::array<double, 3>& tcp_xyz_mm, const std::array<double, 3>& tcp_rpy_rad,
                                              const char* runner_state = nullptr);
nlohmann::json BuildExternalAxesListJson(const robotcore::config::RobotPackage& pkg, const std::array<double, 11>& q11, const std::array<double, 11>& qd11);

}  // namespace robotcontroller::planning

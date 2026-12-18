/**
 * Public safety API. All algorithms are compiled in src/safety.
 * No bypass. Input defaults to E-stop active. UpdateConfig/UpdateKinematicsModel require a
 * stopped cycle thread; concurrent mutation is forbidden. Config is loaded outside RT.
 */
#pragma once
#include <array>
#include <cstdint>
#include <type_traits>
#include <robotcontracts/abi_rt_v1.h>
#include "robotcore/kinematics/NdofKinematics.hpp"
#include "robotcore/safety/SafetyConfig.hpp"
#include "robotcore/safety/SafetyShieldV2Types.hpp"
namespace robotcore::safety {
struct SafetyDynamicLimitsPod;
struct WorkspaceZoneSetPod;
using JointKind = kinematics::JointKind;
using TaskSpaceMask = kinematics::TaskSpaceMask;
enum class Verdict : uint8_t { ACCEPT=RT_VERDICT_ACCEPT, CLAMP=RT_VERDICT_CLAMP, REJECT=RT_VERDICT_REJECT };
enum class ViolationCode : uint16_t {
 NONE=RT_V_NONE, JOINT_POS_LIMIT=RT_V_POSITION, JOINT_VEL_LIMIT=RT_V_VELOCITY,
 JOINT_ACC_LIMIT=RT_V_ACCELERATION, CARTESIAN_LIMIT=RT_V_CARTESIAN,
 SINGULARITY=RT_V_SINGULARITY, STALE_FEEDBACK=RT_V_STALE_FEEDBACK,
 SERVO_FAULT=RT_V_SERVO_FAULT, E_STOP=RT_V_ESTOP, PROCESS_LIMIT=RT_V_PROCESS,
 COLLISION=RT_V_COLLISION, INVALID_INPUT=RT_V_INVALID_INPUT,
 INVALID_CONFIG=RT_V_INVALID_CONFIG, STALE_COMMAND=RT_V_STALE_COMMAND,
 INVALID_ABI=RT_V_INVALID_ABI
};
const char* ToString(ViolationCode) noexcept;
const char* ToString(Verdict) noexcept;
struct SafetyKinematicsModelPod {
 uint8_t arm_dof=6;
 uint8_t ext_dof=0;
 TaskSpaceMask task_mask=TaskSpaceMask::SE3_6DOF;
 uint8_t enabled=0;
 std::array<JointKind,MAX_JOINTS> joint_kinds{};
 uint8_t reserved[5]{};
 kinematics::UrdfChain11Pod chain11{};
};
SafetyKinematicsModelPod BuildSafetyKinematicsModel(const kinematics::UrdfChain11Pod& chain) noexcept;
struct SafetyInput {
 std::array<double,MAX_JOINTS> target_q{},target_qd{},current_q{},current_qd{};
 uint64_t timestamp_ns=0,last_feedback_ns=0,command_ts_ns=0;
 bool estop_active=true,servo_fault=false,collision_detected=false;
 // process scalars come from the trusted process adapter, not the AI command.
 double wire_feed_mm_min=0;
};
struct SafetyInputV2 {
 SafetyInput base{};
 std::array<double,MAX_JOINTS> current_qdd{};
 uint8_t has_current_qdd=0u;
 uint8_t reserved[7]{};
};
struct SafetyVerdict {
 Verdict verdict=Verdict::REJECT;
 ViolationCode primary_violation=ViolationCode::INVALID_INPUT;
 std::array<double,MAX_JOINTS> clamped_q{},clamped_qd{};
 uint64_t timestamp_ns=0;
};
class SafetyShield {
public:
 explicit SafetyShield(const SafetyConfig&) noexcept;
 SafetyShield(const SafetyConfig&,const SafetyKinematicsModelPod&) noexcept;
 SafetyVerdict Verify(const SafetyInput&) const noexcept;
 SafetyVerdict Verify(const SafetyInputV2&,SafetyV2DiagnosticsPod* out_diag=nullptr) const noexcept;
 // Called only while the RT cycle is stopped. No concurrent reader/writer.
 void UpdateConfig(const SafetyConfig&) noexcept;
 void UpdateKinematicsModel(const SafetyKinematicsModelPod&) noexcept;
 bool UpdateDynamicLimits(const SafetyDynamicLimitsPod&) noexcept;
 bool UpdateWorkspaceZones(const WorkspaceZoneSetPod&) noexcept;
 bool UpdateV2Policy(const SafetyV2PolicyPod&) noexcept;
 const SafetyConfig& GetConfig() const noexcept;
 const SafetyKinematicsModelPod& GetKinematicsModel() const noexcept;
 SafetyV2PolicyPod GetV2Policy() const noexcept;
private:
 SafetyConfig config_;
 SafetyKinematicsModelPod model_{};
 alignas(8) uint8_t v2_ext_storage_[kSafetyShieldV2StorageBytes]{};
};
static_assert(std::is_trivially_copyable_v<SafetyKinematicsModelPod> &&
              std::is_standard_layout_v<SafetyKinematicsModelPod> &&
              std::is_trivially_copyable_v<SafetyInputV2> &&
              std::is_standard_layout_v<SafetyInputV2> &&
              std::is_trivially_copyable_v<SafetyShield>);
} // namespace robotcore::safety

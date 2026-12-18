#include "robotcontroller/ipc/ControllerCapabilities.hpp"
#include "robotcontroller/ipc/CellSharedContext.hpp"
#include "robotcontroller/ipc/ControlAuthorityManager.hpp"
#include "robotcontroller/ipc/IpcEnvelope.hpp"
#include "robotcontroller/ipc/NabotWeldAndDiagIpcModule.hpp"
#include "robotcontroller/ipc/WeldWorkflowCoordinator.hpp"
#include "robotcontroller/jobs/MotionSimRunner.hpp"
#include "robotcontroller/planning/NdofCellSupport.hpp"

namespace robotcontroller::ipc {
namespace {
constexpr bool kPendingLinuxHwValidated = false;
constexpr bool kLiveArcExecutionAuthorized = false;

bool IsSafeCapabilityToken(const std::string& s, std::size_t min_len, std::size_t max_len) noexcept {
    if (s.size() < min_len || s.size() > max_len || !IsSafeIpcId(s)) return false;
    return true;
}
}  // namespace

bool IsKnownBackendKind(ControllerBackendKind kind) noexcept {
    return kind == ControllerBackendKind::SIMULATED ||
           kind == ControllerBackendKind::ETHERCAT_CIA402 ||
           kind == ControllerBackendKind::SMC606_STREAM;
}

bool IsPositiveLocalSilBackend(const BackendDescriptor& desc) noexcept {
    return IsKnownBackendKind(desc.backend_kind) &&
           desc.backend_kind == ControllerBackendKind::SIMULATED &&
           desc.backend_verified &&
           !desc.hardware_validated &&
           desc.local_sil_only &&
           IsSafeCapabilityToken(desc.simulator_instance_id, 1u, 128u);
}

const char* ToString(ControllerBackendKind kind) noexcept {
    if (kind == ControllerBackendKind::ETHERCAT_CIA402) return "ETHERCAT_CIA402";
    if (kind == ControllerBackendKind::SMC606_STREAM) return "SMC606_STREAM";
    return "SIMULATED";
}

const char* ToString(ExecutionModelKind model) noexcept {
    return (model == ExecutionModelKind::SEGMENT_STREAM) ? "SEGMENT_STREAM" : "CYCLIC_SETPOINT";
}

const char* DriverFamilyForBackend(ControllerBackendKind kind) noexcept {
    if (kind == ControllerBackendKind::ETHERCAT_CIA402) return "ETHERCAT_CIA402";
    if (kind == ControllerBackendKind::SMC606_STREAM) return "SMC606_IEC";
    return "SIMULATED_DRIVE";
}

BackendDescriptor NormalizeBackendDescriptor(const BackendDescriptor& desc) noexcept try {
    BackendDescriptor out{};
    const bool known = IsKnownBackendKind(desc.backend_kind);
    out.backend_kind = known ? desc.backend_kind : ControllerBackendKind::SIMULATED;
    if (out.backend_kind == ControllerBackendKind::SMC606_STREAM) {
        out.execution_model = ExecutionModelKind::SEGMENT_STREAM;
    } else {
        out.execution_model = ExecutionModelKind::CYCLIC_SETPOINT;
    }
    // Fail-closed under PENDING_LINUX_HW: software simulation/unqualified builds never assert hardware_validated=true.
    out.hardware_validated = kPendingLinuxHwValidated;
    out.backend_verified = known && desc.backend_verified;
    out.controller_boot_id = IsSafeCapabilityToken(desc.controller_boot_id, 8u, 128u) ? desc.controller_boot_id : std::string{};
    const bool allow_sil = out.backend_verified && (out.backend_kind == ControllerBackendKind::SIMULATED) &&
                           !desc.hardware_validated && desc.local_sil_only &&
                           IsSafeCapabilityToken(desc.simulator_instance_id, 1u, 128u);
    out.local_sil_only = allow_sil;
    out.simulator_instance_id = allow_sil ? desc.simulator_instance_id : std::string{};
    return out;
} catch (...) {
    BackendDescriptor fb{};
    fb.backend_verified = false;
    return fb;
}

const char* NegotiateSchemaV1Version(const std::string& ver) noexcept {
    if (ver.size() < 7u || ver.compare(0, 4, "ipc/") != 0) return kIpcSchemaV10;
    const std::size_t dot = ver.find('.', 4);
    if (dot == std::string::npos || dot == 4u || dot + 1u >= ver.size() ||
        (dot - 4u) > 6u || (ver.size() - dot - 1u) > 6u) {
        return kIpcSchemaV10;
    }
    uint32_t major = 0u;
    for (std::size_t i = 4u; i < dot; ++i) {
        if (ver[i] < '0' || ver[i] > '9') return kIpcSchemaV10;
        major = major * 10u + static_cast<uint32_t>(ver[i] - '0');
    }
    if (major != 1u) return kIpcSchemaV10;
    uint32_t minor = 0u;
    for (std::size_t i = dot + 1u; i < ver.size(); ++i) {
        if (ver[i] < '0' || ver[i] > '9') return kIpcSchemaV10;
        minor = minor * 10u + static_cast<uint32_t>(ver[i] - '0');
    }
    if (minor == 0u) return kIpcSchemaV10;
    if (minor == 1u) return kIpcSchemaV11;
    return kIpcSchemaV12;
}

nlohmann::json BuildBackendIdentityJson(const BackendDescriptor& desc) {
    const BackendDescriptor norm = NormalizeBackendDescriptor(desc);
    return {
        {"backend_kind", ToString(norm.backend_kind)},
        {"driver_family", DriverFamilyForBackend(norm.backend_kind)},
        {"execution_model", ToString(norm.execution_model)},
        {"hardware_validated", norm.hardware_validated}
    };
}

nlohmann::json BuildControllerCapabilitiesJson(const ControllerCapabilitiesInput& input) {
    const bool configured = (input.runner != nullptr && input.runner->IsConfigured() && !input.active_model_id.empty());
    nlohmann::json morphology;
    bool laser_seam_tracking = false;
    if (!configured) {
        morphology = {
            {"configured", false},
            {"active_model_id", ""},
            {"robot_name", ""},
            {"kinematics_family", "UNCONFIGURED"},
            {"arm_dof", 0},
            {"num_joints", 0},
            {"num_external_axes", 0},
            {"joint_kind_mask11", 0u},
            {"supports_5dof_plus_e1", false},
            {"supports_legacy_8dof_positioner_rpc", false}
        };
    } else {
        const auto& pkg = input.runner->Package();
        const bool legacy6r = planning::IsLegacy6rStandardDh(pkg);
        const int arm_dof = (pkg.ndof_urdf.configured == 1u) ? static_cast<int>(pkg.ndof_urdf.arm_dof) : pkg.kinematics.num_joints;
        const int num_joints = pkg.safety.num_joints;
        const int num_ext = pkg.safety.num_external_axes;
        const uint32_t mask11 = planning::ComputeJointKindMask11(pkg);
        morphology = {
            {"configured", true},
            {"active_model_id", input.active_model_id},
            {"robot_name", pkg.kinematics.name},
            {"kinematics_family", legacy6r ? "LEGACY_6R_DH" : (pkg.ndof_urdf.configured == 1u ? "URDF_NDOF" : "UNCONFIGURED")},
            {"arm_dof", arm_dof},
            {"num_joints", num_joints},
            {"num_external_axes", num_ext},
            {"joint_kind_mask11", mask11},
            {"supports_5dof_plus_e1", arm_dof == 5 && num_ext == 1 && num_joints == 6},
            {"supports_legacy_8dof_positioner_rpc", input.cell_ctx != nullptr && input.cell_ctx->Positioner() != nullptr && legacy6r && num_ext >= 1 && num_joints == 8}
        };
        laser_seam_tracking = (input.cell_ctx != nullptr && input.cell_ctx->Seam() != nullptr &&
                               pkg.safety.allow_seam_offset && planning::IsArm6Package(pkg));
    }

    const bool has_weld = (input.weld != nullptr);
    const bool has_burst = (input.cell_ctx != nullptr && input.cell_ctx->BurstProgMod() != nullptr);
    const bool has_autonomy = (input.cell_ctx != nullptr && input.cell_ctx->AutonomyMod() != nullptr);
    const nlohmann::json process = {
        {"arc_welding", has_weld},
        {"live_arc_execution_authorized", kLiveArcExecutionAuthorized},
        {"laser_seam_tracking", laser_seam_tracking},
        {"laser_3d_processing", false},
        {"staged_weld_job", has_weld},
        {"hybrid_burst_ir", has_burst},
        {"bounded_autonomy", has_autonomy}
    };

    const BackendDescriptor norm = NormalizeBackendDescriptor(input.backend);
    const bool has_cia402_sim = (input.cell_ctx != nullptr && input.cell_ctx->Wave8() != nullptr);
    const bool pos_sim = norm.backend_verified && norm.backend_kind == ControllerBackendKind::SIMULATED && !norm.hardware_validated;
    const nlohmann::json backend = {
        {"backend_kind", ToString(norm.backend_kind)},
        {"driver_family", DriverFamilyForBackend(norm.backend_kind)},
        {"execution_model", ToString(norm.execution_model)},
        {"is_simulation", norm.backend_kind == ControllerBackendKind::SIMULATED},
        {"hardware_validated", norm.hardware_validated},
        {"cia402_sim_supervision_present", has_cia402_sim},
        {"backend_verified", norm.backend_verified},
        {"positive_simulator_verified", pos_sim},
        {"controller_boot_id", norm.controller_boot_id},
        {"simulator_instance_id", norm.simulator_instance_id}
    };

    const char* user_role = (input.cell_ctx != nullptr && input.cell_ctx->NabotWeldMod() != nullptr)
                                ? ToString(input.cell_ctx->NabotWeldMod()->UserRole())
                                : "OPERATOR";
    const char* op_mode = (input.runner != nullptr) ? jobs::ToString(input.runner->Mode()) : "MANUAL_T1";
    nlohmann::json control_authority;
    if (input.authority != nullptr) {
        control_authority = input.authority->BuildCapabilitiesControlAuthorityJson(user_role, op_mode);
    } else {
        control_authority = {
            {"role_model", "DAEMON_GLOBAL_ROLE"}, {"current_user_role", user_role},
            {"exclusive_mastership_enforced", false}, {"studio_allowlist_server_enforced", true},
            {"hardware_safety_owned", true}, {"operation_mode", op_mode},
            {"mastership_lease_supported", true}, {"mastership_strict_mode", false},
            {"mastership_active", false}, {"mastership_client_id", ""}, {"mastership_client_kind", ""},
            {"mastership_lease_ttl_ms", 0u}, {"mastership_epoch", 0ULL}
        };
    }

    const nlohmann::json studio_extensions = {
        {"telemetry_identity_v1", true},
        {"cell_snapshot_v1", true},
        {"atomic_staging_v1", true},
        {"execution_receipt_v1", true},
        {"display_binding_v1", true},
        {"local_sil_only", IsPositiveLocalSilBackend(norm)}
    };

    return {
        {"morphology", std::move(morphology)},
        {"process", std::move(process)},
        {"backend", std::move(backend)},
        {"control_authority", std::move(control_authority)},
        {"studio_extensions", std::move(studio_extensions)}
    };
}

nlohmann::json BuildHelloAckPayload(const std::string& client_schema_version, const ControllerCapabilitiesInput& input) {
    return {
        {"negotiated_version", NegotiateSchemaV1Version(client_schema_version)},
        {"server_max_version", kIpcSchemaV12},
        {"client_version", client_schema_version},
        {"supported_schemas", nlohmann::json::array({kIpcSchemaV10, kIpcSchemaV11, kIpcSchemaV12})},
        {"capabilities", BuildControllerCapabilitiesJson(input)}
    };
}

nlohmann::json BuildControllerCapabilitiesPayload(const ControllerCapabilitiesInput& input) {
    return {
        {"schema_max_version", kIpcSchemaV12},
        {"capabilities", BuildControllerCapabilitiesJson(input)}
    };
}

void AugmentStatusWithBackendIdentity(nlohmann::json& status_payload, const BackendDescriptor& desc) noexcept {
    try {
        if (!status_payload.is_object()) return;
        const auto id = BuildBackendIdentityJson(desc);
        for (auto it = id.begin(); it != id.end(); ++it) {
            status_payload[it.key()] = it.value();
        }
    } catch (...) {}
}
}  // namespace robotcontroller::ipc

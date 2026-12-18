// Non-RT ipc/1.2 controller capability discovery & backend identity descriptor (KABOT-IPC-CAPS-U2).
#pragma once
#include <nlohmann/json.hpp>
#include <cstdint>
#include <string>

namespace robotcontroller::jobs { class MotionSimRunner; }
namespace robotcontroller::ipc {
class CellSharedContext;
class ControlAuthorityManager;
class WeldWorkflowCoordinator;

enum class ControllerBackendKind : uint8_t {
    SIMULATED = 0,
    ETHERCAT_CIA402 = 1,
    SMC606_STREAM = 2
};

enum class ExecutionModelKind : uint8_t {
    CYCLIC_SETPOINT = 0,
    SEGMENT_STREAM = 1
};

struct BackendDescriptor {
    ControllerBackendKind backend_kind = ControllerBackendKind::SIMULATED;
    ExecutionModelKind execution_model = ExecutionModelKind::CYCLIC_SETPOINT;
    bool hardware_validated = false;
    bool backend_verified = true;
    bool local_sil_only = false;
    std::string controller_boot_id{};
    std::string simulator_instance_id{};
};

struct ControllerCapabilitiesInput {
    const jobs::MotionSimRunner* runner = nullptr;
    const WeldWorkflowCoordinator* weld = nullptr;
    CellSharedContext* cell_ctx = nullptr;
    std::string active_model_id{};
    BackendDescriptor backend{};
    const ControlAuthorityManager* authority = nullptr;
};

const char* ToString(ControllerBackendKind kind) noexcept;
const char* ToString(ExecutionModelKind model) noexcept;
const char* DriverFamilyForBackend(ControllerBackendKind kind) noexcept;
bool IsKnownBackendKind(ControllerBackendKind kind) noexcept;
bool IsPositiveLocalSilBackend(const BackendDescriptor& desc) noexcept;

// Enforces fail-closed invariants: unknown enum -> SIMULATED with backend_verified=false & local_sil_only=false;
// SIMULATED -> CYCLIC_SETPOINT; SMC606_STREAM -> SEGMENT_STREAM; hardware_validated=false under PENDING_LINUX_HW.
BackendDescriptor NormalizeBackendDescriptor(const BackendDescriptor& desc) noexcept;

// Maps validated major-1 client schema ("ipc/1.<digits>") to "ipc/1.0", "ipc/1.1", or "ipc/1.2".
const char* NegotiateSchemaV1Version(const std::string& client_schema_version) noexcept;

nlohmann::json BuildBackendIdentityJson(const BackendDescriptor& desc);
nlohmann::json BuildControllerCapabilitiesJson(const ControllerCapabilitiesInput& input);
nlohmann::json BuildHelloAckPayload(const std::string& client_schema_version, const ControllerCapabilitiesInput& input);
nlohmann::json BuildControllerCapabilitiesPayload(const ControllerCapabilitiesInput& input);
void AugmentStatusWithBackendIdentity(nlohmann::json& status_payload, const BackendDescriptor& desc) noexcept;
}  // namespace robotcontroller::ipc

// Non-RT C1 ipc/1.0, ipc/1.1 & ipc/1.2 JSON envelope contract, ingress trust binding & dispatcher (IPC_CONTRACTS.md §2, B21-U5, KABOT-IPC-CAPS-U2, AI-TEACH-01-SH03).
#pragma once
#include "robotcontroller/ipc/ControlAuthorityManager.hpp"
#include "robotcontroller/ipc/ControllerCapabilities.hpp"
#include "robotcontroller/jobs/JobManager.hpp"
#include "robotcontroller/planning/CalibrationSetRegistry.hpp"
#include "robotcontroller/planning/ToolCatalogRegistry.hpp"
#include <nlohmann/json.hpp>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <string>
#include <string_view>

namespace robotcontroller::ipc {
inline constexpr const char* kIpcSchemaV10 = "ipc/1.0";
inline constexpr const char* kIpcSchemaV11 = "ipc/1.1";
inline constexpr const char* kIpcSchemaV12 = "ipc/1.2";
class CellSharedContext; class FlywheelIpcCoordinator; class ScanToWeldCoordinator; class TeachingPeerIdentity; class WeldWorkflowCoordinator;
enum class IpcErrorCode : uint8_t {
    NONE = 0, PAYLOAD_TOO_LARGE = 1, MALFORMED_JSON = 2, INVALID_ENVELOPE = 3,
    MISSING_SCHEMA_VERSION = 4, INVALID_SCHEMA_VERSION = 5, UNSUPPORTED_SCHEMA_VERSION = 6,
    INVALID_TIMESTAMP = 7, UNSUPPORTED_COMMAND = 8, FORBIDDEN_SAFETY_OVERRIDE = 9,
    INVALID_PAYLOAD = 10, NOT_READY = 11, BUSY = 12, MODE_FORBIDDEN = 13,
    PREFLIGHT_FAILED = 14, PREFLIGHT_STALE = 15, FAULT_LATCHED = 16, IO_ERROR = 17, LOG_ERROR = 18,
    CONTROL_AUTHORITY_DENIED = 19, IDENTITY_MISMATCH = 20
};
enum class IngressChannel : uint8_t { GENERIC_CONTROL = 0, RESTRICTED_TEACHING = 1 };
struct IngressPrincipal { AuthorityClientKind kind = AuthorityClientKind::UNSPECIFIED_LEGACY; std::string client_id{}, session_id{}; };
struct TrustedIngressContext { IngressChannel channel = IngressChannel::GENERIC_CONTROL; IngressPrincipal principal{}; };
using HmiSessionVerifierFn = std::function<bool(std::string_view, std::string_view, IngressPrincipal&)>;

const char* ToString(IpcErrorCode code) noexcept;
bool IsSafeIpcId(const std::string& id) noexcept;
bool IsPrivilegedTeachingHmiCommand(const std::string& type) noexcept;
IpcErrorCode MapJobError(jobs::JobStatus status) noexcept;
void SyncFaultLatchToJobs(jobs::MotionSimRunner& runner, jobs::JobManager& jobs) noexcept;

struct IpcEnvelope {
    std::string schema_version = "ipc/1.0", type, correlation_id;
    int64_t ts_ms = 0;
    nlohmann::json payload = nlohmann::json::object();
    std::string client_id{}, client_kind{}, mastership_token{}; bool identity_metadata_invalid = false;
    TrustedIngressContext ingress{};
};
struct IpcWorkspaceConfig { std::filesystem::path packages_dir, jobs_dir, tools_dir{}; };
IpcErrorCode ParseRequestEnvelope(const std::string& raw_json, IpcEnvelope& out, std::string* best_effort_corr_id = nullptr) noexcept;
std::string SerializeEnvelope(const IpcEnvelope& env);

class IpcDispatcher {
public:
    static constexpr std::size_t kMaxMessageBytes = 65536;
    IpcDispatcher(jobs::MotionSimRunner& runner, jobs::JobManager& jobs, IpcWorkspaceConfig workspace,
                  dataplane::SessionEventLogger* logger = nullptr, HmiSessionVerifierFn hmi_verifier = {});
    std::string HandleRawRequest(const std::string& raw_json);
    std::string HandleTeachingRequest(const TeachingPeerIdentity& peer, std::string_view raw_json);
    std::string RejectTransportError(IpcErrorCode code, const char* detail);
    IpcEnvelope BuildStatusEnvelope(const std::string& correlation_id) noexcept;
    IpcEnvelope BuildIoStateEnvelope(const std::string& correlation_id) noexcept;
    IpcEnvelope BuildHomingStateEnvelope(const std::string& correlation_id) noexcept;
    IpcEnvelope BuildJobProgressEnvelope(const std::string& correlation_id) noexcept;
    IpcEnvelope BuildSafetyEventEnvelope(uint16_t violation_code, const std::string& correlation_id) noexcept;
    void ResetBroadcastTracking() noexcept;
    bool ConsumeHomingStateChanged(jobs::RunnerState prev_runner) noexcept;
    int64_t NextMonotonicMs() noexcept;
    void SetWeldCoordinator(WeldWorkflowCoordinator* weld) noexcept { weld_ = weld; emit_weld_pub_ = false; }
    void SetScanCoordinator(ScanToWeldCoordinator* scan) noexcept;
    void SetFlywheelCoordinator(FlywheelIpcCoordinator* fw) noexcept { flywheel_ = fw; }
    void SetCellContext(CellSharedContext* ctx) noexcept;
    void SetBackendDescriptor(BackendDescriptor desc) noexcept; BackendDescriptor Backend() const noexcept { return backend_desc_; }
    void SetControlAuthorityPolicy(ControlAuthorityPolicy policy) noexcept { authority_.SetPolicy(policy); }
    ControlAuthorityManager& ControlAuthority() noexcept { return authority_; } const ControlAuthorityManager& ControlAuthority() const noexcept { return authority_; }
    bool CheckMastershipExpiry(bool* out_audit_ok = nullptr) noexcept;
    const char* ConsumeAuthorityPubBroadcastPrefix() noexcept { return authority_.ConsumePubBroadcastPrefix(); }
    void ArmNextStatusAsWeldStatePub(bool arm = true) noexcept { emit_weld_pub_ = arm; }
    IpcEnvelope BuildWeldStatePubEnvelope(const std::string& correlation_id) noexcept;
    uint64_t NowMonotonicNs() const noexcept; const std::string& ControllerBootId() const noexcept { return controller_boot_id_; }
    uint64_t TelemetryEpoch() const noexcept { return telemetry_epoch_; } uint64_t RobotConfigRevision() const noexcept { return robot_config_rev_; }
    uint64_t CellRevision() const noexcept { return cell_rev_; } std::string ComputeCellContextSha256() const noexcept;
    void BumpTelemetryAndCellRevision(bool bump_robot_cfg = false) noexcept;
    bool StampTelemetryPayload(nlohmann::json& payload, uint64_t topic_seq, uint64_t sample_ts_ns) const noexcept;
    jobs::MotionSimRunner& Runner() noexcept { return runner_; } jobs::JobManager& Jobs() noexcept { return jobs_; }
    bool HasActiveModel() const noexcept { return runner_.IsConfigured() && !active_model_id_.empty(); }
private:
    std::string HandleIngress(std::string_view raw_json, const TeachingPeerIdentity* peer);
    std::string FinalizeDispatched(IpcEnvelope& req, bool exp_audit_ok);
    IpcEnvelope DispatchEnvelope(const IpcEnvelope& req, IpcErrorCode& out_err);
    IpcEnvelope MakeErrorEnvelope(const std::string& corr_id, IpcErrorCode code, const std::string& detail);
    bool AuditUiEvent(const std::string& type, const std::string& corr_id, bool accepted, const std::string& detail);
    jobs::MotionSimRunner& runner_; jobs::JobManager& jobs_; IpcWorkspaceConfig workspace_;
    planning::ToolCatalogRegistry catalog_; planning::CalibrationSetRegistry calib_set_; dataplane::SessionEventLogger* logger_; const HmiSessionVerifierFn hmi_verifier_{};
    WeldWorkflowCoordinator* weld_ = nullptr; ScanToWeldCoordinator* scan_ = nullptr; FlywheelIpcCoordinator* flywheel_ = nullptr; CellSharedContext* cell_ctx_ = nullptr;
    BackendDescriptor backend_desc_{}; ControlAuthorityManager authority_{}; std::string active_model_id_, controller_boot_id_;
    mutable std::string cached_cell_ctx_sha256_; mutable uint64_t cached_tool_rev_ = 0ULL, cached_frame_rev_ = 0ULL, cached_calib_rev_ = 0ULL; mutable bool cell_ctx_dirty_ = true, cached_cfgd_ = false;
    uint64_t telemetry_epoch_ = 1ULL, robot_config_rev_ = 0ULL, cell_rev_ = 1ULL, last_tool_rev_ = 0ULL, last_frame_rev_ = 0ULL;
    int64_t last_ts_ms_ = 0; bool pub_homed_tracked_ = false, last_pub_homed_ = false, emit_weld_pub_ = false;
};
}  // namespace robotcontroller::ipc

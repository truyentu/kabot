// Non-RT Data Plane state & safety-gated AI model rollout IPC coordinator (M-DATA / M-APP; F073, F075).
#pragma once
#include "robotcontroller/dataplane/JointStateLogger.hpp"
#include "robotcontroller/ipc/IpcEnvelope.hpp"
#include "robotcontroller/ipc/ScanToWeldCoordinator.hpp"
#include "robotcontroller/ipc/WeldWorkflowCoordinator.hpp"
#include <zmq.hpp>
#include <cstdint>
#include <functional>
#include <string>

namespace robotcontroller::ipc {

class FlywheelIpcCoordinator {
public:
    FlywheelIpcCoordinator(jobs::MotionSimRunner& runner, jobs::JobManager& jobs,
                           WeldWorkflowCoordinator* weld, ScanToWeldCoordinator* scan,
                           dataplane::SessionEventLogger* logger, dataplane::JointStateLogger* d1_logger,
                           std::string session_id, std::string perception_rep_endpoint,
                           uint32_t perception_timeout_ms = 220u);

    bool TryInterceptCommand(const IpcEnvelope& req, const std::string& active_model_id, int64_t ts_ms,
                             IpcEnvelope& out_resp, IpcErrorCode& out_err);

    bool PerceptionOnline() const noexcept { return perception_online_; }
    bool RegistrySynced() const noexcept { return registry_synced_; }
    const std::string& ActiveModelSha256() const noexcept { return active_model_sha256_; }
    bool HasCanary() const noexcept { return has_canary_; }
    bool CanaryShadowEnabled() const noexcept { return shadow_enabled_; }
    uint32_t CanaryShadowBudgetMs() const noexcept { return shadow_budget_ms_; }
    bool EnsureRegistrySynced(const std::string& cid, int64_t ts_ms);
    void SetCellBusyCallback(std::function<bool()> cb) { cell_busy_cb_ = std::move(cb); }

private:
    bool CallPerceptionRpc(const std::string& type, const std::string& cid, int64_t ts_ms,
                           const nlohmann::json& payload, nlohmann::json& out_reply);
    bool UpdateRegistryCache(const nlohmann::json& payload);

    jobs::MotionSimRunner& runner_;
    jobs::JobManager& jobs_;
    WeldWorkflowCoordinator* weld_ = nullptr;
    ScanToWeldCoordinator* scan_ = nullptr;
    dataplane::SessionEventLogger* logger_ = nullptr;
    dataplane::JointStateLogger* d1_logger_ = nullptr;
    std::string session_id_;
    std::string perception_ep_;
    uint32_t perception_timeout_ms_ = 220u;
    zmq::context_t zmq_ctx_{1};
    bool perception_online_ = false;
    bool registry_synced_ = false;
    uint64_t registry_revision_ = 0;
    std::string active_model_id_{};
    std::string active_model_version_{};
    std::string active_model_sha256_{};
    bool has_canary_ = false;
    std::string canary_model_version_{};
    bool has_previous_ = false;
    bool shadow_enabled_ = true;
    uint32_t shadow_budget_ms_ = 120u;
    uint64_t shadow_completed_ = 0, shadow_faults_ = 0;
    std::function<bool()> cell_busy_cb_;
};

}  // namespace robotcontroller::ipc

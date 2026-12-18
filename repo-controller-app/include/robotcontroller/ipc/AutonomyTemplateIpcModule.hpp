// Non-RT Flat IIpcCommandModule for ApprovedSkillTemplateRegistry & BoundedAutonomyGateEngine (B22-U4).
// Authority invariants: DRAFT_PROPOSAL forbidden in AUTO/EXT; G1..G8 fail-closed; 0 bypass of SafetyShield/E-stop.
#pragma once
#include "robotcontroller/exec/BoundedAutonomyGateEngine.hpp"
#include "robotcontroller/ipc/CellSharedContext.hpp"
#include <array>
#include <cstdint>
#include <string>

namespace robotcontroller::ipc {

class AutonomyTemplateIpcModule final : public IIpcCommandModule {
public:
    explicit AutonomyTemplateIpcModule(CellSharedContext& ctx);
    const char* ModuleName() const noexcept override { return "autonomy_template"; }
    bool TryInterceptCommand(const IpcEnvelope& req, const std::string& active_model_id, int64_t ts_ms,
                             IpcEnvelope& out_resp, IpcErrorCode& out_err) override;
    void OnPostCommandAccepted(const std::string& req_type) noexcept override;
    bool HasPendingOperatorGate() const noexcept override { return gate_engine_.IsBeadRejectLatched(); }

    bool IsBeadRejectLatched() const noexcept { return gate_engine_.IsBeadRejectLatched(); }
    const exec::BoundedAutonomyGateEngine& GateEngine() const noexcept { return gate_engine_; }

private:
    void SyncTemplatesPath(const std::string& active_model_id) noexcept;
    planning::SkillTemplateContextPin BuildLiveContextPin(const std::string& active_model_id,
                                                          const std::string& wp_frame_id,
                                                          const std::string& cid, int64_t ts_ms);
    bool ResolveWorkpieceFrame(const std::string& wp_frame_id, std::array<double, 16>& out_T) const;
    void SyncD1AuditTimestamp(uint64_t ts_ns) noexcept;

    CellSharedContext& ctx_;
    planning::ApprovedSkillTemplateRegistry reg_{};
    exec::BoundedAutonomyGateEngine gate_engine_{};
    std::string synced_model_id_;
};

}  // namespace robotcontroller::ipc

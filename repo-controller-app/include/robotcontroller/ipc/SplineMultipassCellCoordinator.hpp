// Non-RT Wave 7 Curved Groove Spline Multi-Pass, Staged Payload, ISO 10218-1 Fence / KSS §6.17
// AUT EXT PLC Handshake, KSS §6.16 Backward/Overlap Restart & Support Bundle IPC Coordinator (B18-U6/B19-U6).
#pragma once
#include "robotcontroller/ipc/CellSharedContext.hpp"
#include "robotcontroller/planning/SplineMultiPassAndRestartPlanner.hpp"
#include <array>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>
namespace robotcontroller::ipc {
class SplineMultipassCellCoordinator : public IIpcCommandModule {
public:
    explicit SplineMultipassCellCoordinator(CellSharedContext& ctx);
    ~SplineMultipassCellCoordinator() override;
    const char* ModuleName() const noexcept override { return "spline_multipass_cell"; }
    bool TryInterceptCommand(const IpcEnvelope& req, const std::string& active_model_id, int64_t ts_ms, IpcEnvelope& out_resp, IpcErrorCode& out_err) override;
    void OnPostCommandAccepted(const std::string& req_type) noexcept override;
    bool HasPendingOperatorGate() const noexcept override { return has_groove_proposal_; }
    void ClearGrooveState() noexcept;
    void ClearRestartState() noexcept;
    void NotifySplineInterrupted(double tau_steps) noexcept;
    void NotifyJobEnded() noexcept;
    void SyncPayloadState(const std::string& active_model_id) noexcept; void NotifyAutExtJobEnded() noexcept { aut_ext_.NotifyJobEnded(); }
    bool PayloadStaged() const noexcept { return payload_staged_; } bool PayloadCorrupt() const noexcept { return payload_corrupt_; }
    bool PayloadVerified() const noexcept { return payload_staged_ && !payload_corrupt_ && !payload_overload_latched_ && payload_gate_ok_; }
    uint64_t PayloadRevision() const noexcept { return payload_revision_ + 1ULL; }
    std::string PayloadId() const { return synced_tcp_id_.empty() ? "default_payload" : (synced_tcp_id_ + "_payload"); }
    double PayloadVelocityScale() const noexcept { return payload_staged_ ? payload_eval_.velocity_scale : 1.0; } double PayloadAccelJerkScale() const noexcept { return payload_staged_ ? payload_eval_.accel_jerk_scale : 1.0; }
    bool PreflightNonRtcpCellGate(const std::string& req_type, const nlohmann::json& payload, const std::string& active_model_id, IpcErrorCode& out_err, std::string& out_det);
    bool PreflightRtcpJobGate(const std::string& active_model_id, bool dry_run, IpcErrorCode& out_err, std::string& out_det);
private:
    struct PendingGrooveProposal {
        std::string proposal_id, seam_id, workpiece_frame_id, model_id, model_version; uint64_t ts_ns = 0, scene_revision = 0;
        double total_arc_length_mm = 0.0, max_root_gap_mm = 0.0, confidence = 0.0;
        std::array<double, 16> t_base_workpiece{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
        std::vector<std::array<double, 3>> spline_knots_wp_mm; std::array<double, 3> seam_normal_wp{0.0, 0.0, 1.0};
        std::vector<planning::GroovePassSpec> passes; planning::ValidatedSceneView scene{}; std::array<double, 11> scan_q11{};
    };
    bool ResolveHaltedStep(const std::array<double, 11>& q_now, int num_joints, std::size_t& out_step) const noexcept;
    CellSharedContext& ctx_;
    planning::ToolPayloadRegistry payload_reg_; planning::CellModeAndAutExtEngine aut_ext_;
    robotcore::safety::ToolPayloadPod active_payload_{}; robotcore::safety::PayloadEvaluationPod payload_eval_{};
    planning::PayloadRegistryStatus payload_status_ = planning::PayloadRegistryStatus::NOT_FOUND; uint64_t payload_revision_ = 0;
    std::string synced_model_id_, synced_tcp_id_, groove_review_status_ = "none", spline_job_id_, last_bundle_id_, last_bundle_sha256_;
    PendingGrooveProposal pending_groove_{}, accepted_groove_{};
    planning::MultiAxisStepTrajectory source_traj_{}; std::vector<planning::SeamStepWindow> source_windows_;
    double spline_arc_len_mm_ = 0.0, approx_halt_tau_ = 0.0, last_retrace_mm_ = 0.0; std::size_t halted_step_ = 0, overlap_step_ = 0;
    bool payload_staged_ = false, payload_corrupt_ = false, payload_overload_latched_ = false, payload_gate_ok_ = true;
    bool user_saf_closed_ = true, aut_ext_enabled_ = false, aut_ext_starting_ = false, has_groove_proposal_ = false, has_accepted_groove_ = false;
    bool interrupted_ = false, backward_warning_acked_ = false, retrace_done_ = false, overlap_ready_ = false;
};
}  // namespace robotcontroller::ipc

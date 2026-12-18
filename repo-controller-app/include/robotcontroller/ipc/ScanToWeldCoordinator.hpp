// Non-RT Scan-to-Weld & Calibration IPC coordinator with crash-isolated perception REQ client (F027-F029, F067, F068; B13-U6/B16-U6).
// Invariants: perception never emits accepted seams or starts motion; operator accept + CollisionPreflight + SafetyShield required.
#pragma once
#include "robotcontroller/ipc/CellSharedContext.hpp"
#include "robotcontroller/planning/CollisionPreflightChecker.hpp"
#include "robotcontroller/planning/TeachingWorldSnapshot.hpp"
#include "robotcontroller/planning/FrameCalibrationSolver.hpp"
#include <zmq.hpp>
#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace robotcontroller::ipc {

class ScanToWeldCoordinator : public IIpcCommandModule {
public:
    ScanToWeldCoordinator(jobs::MotionSimRunner& runner, jobs::JobManager& jobs, WeldWorkflowCoordinator* weld,
                          IpcWorkspaceConfig workspace, std::string perception_rep_endpoint = "",
                          dataplane::SessionEventLogger* logger = nullptr, uint32_t perception_timeout_ms = 220);
    ~ScanToWeldCoordinator() override;

    const char* ModuleName() const noexcept override { return "scan_to_weld"; } void SetCellContext(CellSharedContext* ctx) noexcept { ctx_ = ctx; }
    void SetPerceptionEndpoint(std::string ep) { perception_ep_ = std::move(ep); perception_online_ = false; }
    const std::string& PerceptionEndpoint() const noexcept { return perception_ep_; }
    void SetPositionerCoordinator(PositionerRtcpCoordinator* pos) noexcept { pos_ = pos; }
    void SetSeamTrackingCoordinator(SeamTrackingIpcCoordinator* seam) noexcept { seam_ = seam; }

    bool TryInterceptPre(const IpcEnvelope& req, const std::string& active_model_id, int64_t ts_ms, IpcEnvelope& out_resp, IpcErrorCode& out_err) override;
    bool TryInterceptCommand(const IpcEnvelope& req, const std::string& active_model_id, int64_t ts_ms,
                             IpcEnvelope& out_resp, IpcErrorCode& out_err) override;
    void OnPostCommandAccepted(const std::string& req_type) noexcept override; bool HasPendingOperatorGate() const noexcept override { return has_pending_proposal_; }

    struct PendingProposal {
        std::string proposal_id, project_id, scan_asset_id, workpiece_frame_id, seam_id, model_id, model_version;
        uint64_t ts_ns = 0, scene_revision = 0, scan_revision = 0;
        double confidence = 0.0, rms_residual_mm = 0.0;
        std::array<double, 16> t_base_workpiece{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
        std::vector<std::array<double, 3>> seam_points_wp_mm;
        std::array<double, 3> surface_normal_wp{0, 0, 1}, seam_tangent_wp{1, 0, 0};
        std::array<double, 11> scan_q11{};
        std::string sensor_calibration_id{};
    };
    struct ObservedWorkpiecePoseOverlay {
        std::string frame_id, proposal_id, sensor_calibration_id;
        std::array<double, 16> t_base_workpiece_observed{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
        uint64_t observation_revision = 0, nominal_calibration_revision = 0, scene_revision = 0, ts_ns = 0;
        double confidence = 0.0, rms_residual_mm = 0.0; bool valid = false;
    };

    bool CallPerceptionIpc(const std::string& type, const std::string& cid, int64_t ts_ms,
                           const nlohmann::json& payload, int timeout_ms, nlohmann::json& out_reply);
    void ClearAcceptedScanJob(int64_t ts_ms) noexcept; void ClearPendingProposalOnly() noexcept { has_pending_proposal_ = false; pending_ = {}; review_state_ = "none"; }
    void CaptureSceneSnapshot(planning::ValidatedSceneView scene, uint64_t cap_ns) noexcept { scene_captured_ns_ = cap_ns; last_scene_ = std::move(scene); }
    // LastVerifiedWorldSnapshot() is multi-reader safe; mutators and ObservedWorkpiecePose() are owner-thread only.
    planning::TeachingWorldStatus CaptureVerifiedWorldSnapshot(std::string_view raw_semantic_world_json, uint64_t cap_ns, const planning::TeachingWorldValidationPolicy& policy = {}, std::string* out_detail = nullptr) noexcept;
    planning::TeachingWorldHandle LastVerifiedWorldSnapshot() const noexcept; void ClearVerifiedWorldSnapshot() noexcept;
    bool RecordObservedWorkpiecePose(const ObservedWorkpiecePoseOverlay& obs, std::string* out_detail = nullptr) noexcept;
    const ObservedWorkpiecePoseOverlay& ObservedWorkpiecePose() const noexcept { return observed_pose_overlay_; } void ClearObservedWorkpiecePose() noexcept { observed_pose_overlay_ = {}; } uint64_t NominalCalibrationRevision() const noexcept { return frame_reg_.Revision(); }
    uint64_t SceneCapturedNs() const noexcept { return scene_captured_ns_; }
    const planning::ValidatedSceneView& LastScene() const noexcept { return last_scene_; }
    const planning::CollisionReport& LastCollision() const noexcept { return last_collision_; }
    planning::ToolCatalogRegistry& ToolReg() noexcept { return tool_reg_; } planning::FrameCatalogRegistry& FrameReg() noexcept { return frame_reg_; } std::string& PerceptionEpRef() noexcept { return perception_ep_; } bool& PerceptionOnlineRef() noexcept { return perception_online_; }
    bool& MutablePendingFlag() noexcept { return has_pending_proposal_; } uint64_t& JobSeqRef() noexcept { return job_seq_; } bool AcceptLocalizedPoseAsWeldJob(PendingProposal in, planning::ValidatedSceneView scene, const std::string& active_model_id, const std::string& cid, int64_t ts_ms, uint64_t max_age_ns, IpcEnvelope& out_resp, IpcErrorCode& out_err, bool mutate_nominal_frame = true);
private:
    bool VerifyWeldDocPlansAndCollision(const std::string& raw_weld_json, const welding::WeaveConfig& weave,
                                        uint64_t scene_rev, uint64_t max_age_ns, IpcErrorCode& out_err, std::string& out_detail);
    bool BuildAndPreflightAcceptedWeldJob(const std::string& active_model_id, const std::string& cid, int64_t ts_ms,
                                          uint64_t max_age_ns, IpcEnvelope& out_resp, IpcErrorCode& out_err, bool is_workpiece_pose = false, bool mutate_nominal_frame = true);

    jobs::MotionSimRunner& runner_;
    jobs::JobManager& jobs_;
    WeldWorkflowCoordinator* weld_;
    IpcWorkspaceConfig workspace_;
    planning::ToolCatalogRegistry tool_reg_;
    planning::FrameCatalogRegistry frame_reg_;
    dataplane::SessionEventLogger* logger_;
    zmq::context_t zmq_ctx_{1};
    std::string perception_ep_, tcp_calib_id_ = "tcp_calibrated", base_frame_id_, review_state_ = "none", accepted_raw_doc_;
    uint32_t perception_timeout_ms_ = 220;
    double tcp_max_rms_mm_ = 2.0;
    bool tcp_calib_active_ = false, last_tcp_valid_ = false, base_calib_active_ = false;
    bool perception_online_ = false, has_pending_proposal_ = false, accepted_scan_job_active_ = false;
    std::vector<std::array<double, 6>> tcp_samples_;
    planning::TcpCalibrationResult last_tcp_res_{};
    std::vector<std::array<double, 3>> base_points_;
    PendingProposal pending_{};
    planning::ValidatedSceneView last_scene_{};
    std::array<double, 11> accepted_q_{};
    uint64_t scene_captured_ns_ = 0, accepted_scene_rev_ = 0, job_seq_ = 0;
    planning::CollisionReport last_collision_{planning::CollisionVerdict::CLEAR, "", 0, -1, 0.0};
    PositionerRtcpCoordinator* pos_ = nullptr;
    SeamTrackingIpcCoordinator* seam_ = nullptr;
    CellSharedContext* ctx_ = nullptr;
    planning::TeachingWorldHandle verified_world_{};
    ObservedWorkpiecePoseOverlay observed_pose_overlay_{}; uint64_t observation_revision_seq_ = 0;
};

}  // namespace robotcontroller::ipc

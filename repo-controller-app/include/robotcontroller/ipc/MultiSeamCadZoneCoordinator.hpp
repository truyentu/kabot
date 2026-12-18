// Non-RT Wave 6 Multi-Seam CAD-to-Weld, KSS 4-Pin External Root Calib, Workspace Zones & QP Coordinated RTCP Jog IPC (B17-U6).
#pragma once
#include "robotcontroller/ipc/CellSharedContext.hpp"
#include "robotcontroller/planning/MultiSeamWeldPlanner.hpp"
#include <array>
#include <cstdint>
#include <string>
#include <vector>
namespace robotcontroller::ipc {
class MultiSeamCadZoneCoordinator : public IIpcCommandModule {
public:
    explicit MultiSeamCadZoneCoordinator(CellSharedContext& ctx);
    ~MultiSeamCadZoneCoordinator() override;
    const char* ModuleName() const noexcept override { return "multiseam_cad_zone"; }
    bool TryInterceptCommand(const IpcEnvelope& req, const std::string& active_model_id, int64_t ts_ms, IpcEnvelope& out_resp, IpcErrorCode& out_err) override;
    void OnPostCommandAccepted(const std::string& req_type) noexcept override;
    bool HasPendingOperatorGate() const noexcept override { return has_cad_proposal_; } void ClearCadProposals() noexcept;
    static bool PreflightNonRtcpZones(PositionerRtcpCoordinator& pos, const IpcEnvelope& req, const std::string& active_model_id, IpcErrorCode& out_err, std::string& out_det);
private:
    struct CadSeamEntry {
        std::string seam_id, joint_kind; double length_mm = 0.0, openness_deg = 0.0, confidence = 0.0; bool is_accessible = false;
        std::vector<std::array<double, 3>> points_wp_mm; std::array<double, 3> surface_normal_wp{0.0, 0.0, 1.0};
    };
    struct PendingCadBatch {
        std::string proposal_id, assembly_id, workpiece_frame_id, model_id, model_version; uint64_t ts_ns = 0, scene_revision = 0;
        uint32_t total_candidates = 0, accessible_count = 0, occluded_count = 0;
        std::array<double, 16> t_base_workpiece{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
        std::vector<CadSeamEntry> seams; planning::ValidatedSceneView scene{}; std::array<double, 11> scan_q11{};
    };
    CellSharedContext& ctx_;
    planning::ExternalRoot4PinResult last_ext4_{}; PendingCadBatch pending_cad_{};
    std::vector<planning::MultiSeamSpec> accepted_seams_; planning::ValidatedSceneView accepted_scene_{};
    std::array<double, 16> accepted_t_base_wp_{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1}; std::array<double, 2> accepted_scan_e12_{0.0, 0.0};
    std::string cad_review_status_ = "none", accepted_cad_prop_id_, accepted_assembly_id_, accepted_wp_frame_;
    double last_jog_locked_err_mm_ = 0.0, last_jog_max_tcp_mm_s_ = 0.0;
    bool ext_root_4pin_valid_ = false, has_cad_proposal_ = false, has_accepted_cad_seams_ = false, has_accepted_scene_ = false;
};
}  // namespace robotcontroller::ipc

// Non-RT Wave 8 Cell Operations Coordinator: KSS §13.1 Structured Logbook, §11.14.2 Submit (SPS.SUB),
// CiA-402 Drive FSA, Live RT Qualification (PENDING_LINUX_HW), Post-Weld Bead QA & E7/ADR-004 Skills (B19-U6).
#pragma once
#include "robotcontroller/ipc/CellSharedContext.hpp"
#include "robotcontroller/planning/JointSplineSkillAndReworkPlanner.hpp"
#include <robotcore/rt/RtPlatformQualification.hpp>
#include <array>
#include <cstdint>
#include <string>
#include <vector>
namespace robotcontroller::ipc {
class Wave8CellOpsCoordinator : public IIpcCommandModule {
public:
    explicit Wave8CellOpsCoordinator(CellSharedContext& ctx);
    const char* ModuleName() const noexcept override { return "wave8_cell_ops"; }
    bool TryInterceptCommand(const IpcEnvelope& req, const std::string& active_model_id, int64_t ts_ms, IpcEnvelope& out_resp, IpcErrorCode& out_err) override;
    void OnPostCommandAccepted(const std::string& req_type) noexcept override;
    bool HasPendingOperatorGate() const noexcept override { return HasPendingBeadGate(); }
    void NotifyJobEnded() noexcept;
    void CancelActiveSkill(bool preflighted_only = false) noexcept;
    bool HasPendingBeadGate() const noexcept { return has_bead_proposal_ || bead_reject_latched_; }
    planning::StructuredLogbookEngine& Logbook() noexcept { return logbook_; }
    bool SyncAndCheckLogbookHealthy(const std::string& active_model_id) noexcept;
    bool PreflightMotionAndJobGate(const std::string& active_model_id, bool is_job_cmd, IpcErrorCode& out_err, std::string& out_det);
private:
    struct BeadInspectionRecord {
        std::string proposal_id, seam_id, workpiece_frame_id, quality_class = "NONE", defect_reason = "NONE", model_id, model_version;
        uint64_t ts_ns = 0, scene_revision = 0; bool rework_permitted = false, trim_clamped = false;
        double total_arc_length_mm = 0.0, rework_travel_trim_ratio = 0.0, rework_wire_trim_ratio = 0.0, confidence = 0.0;
        std::array<double, 16> t_base_workpiece{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
        std::vector<std::array<double, 3>> rework_knots_wp_mm; std::array<double, 3> seam_normal_wp{0.0, 0.0, 1.0};
        planning::ValidatedSceneView scene{}; std::array<double, 11> scan_q11{};
    };
    void SyncModelLogbookAndTiming(const std::string& active_model_id) noexcept;
    void ClearBeadState() noexcept;
    void CutActiveMotionOnGateDrop(const char* reason) noexcept;

    CellSharedContext& ctx_;
    planning::StructuredLogbookEngine logbook_{512};
    planning::BackgroundSubmitSupervisor submit_{};
    planning::Cia402DriveStateMachine cia402_{};
    planning::TypedSkillLifecycleRunner skill_runner_{};
    robotcore::safety::RtCycleTimingWindowPod rt_win_{};
    std::string synced_model_id_, bead_review_status_ = "none", last_log_code_, last_log_msg_;
    BeadInspectionRecord pending_bead_{}, accepted_bead_{};
    uint64_t last_timing_sample_ns_ = 0, active_skill_out_mask64_ = 0;
    bool logbook_corrupt_ = false, cia402_armed_ = false, has_bead_proposal_ = false, has_accepted_rework_ = false, bead_reject_latched_ = false, rework_rtcp_skill_ = false;
};
}  // namespace robotcontroller::ipc

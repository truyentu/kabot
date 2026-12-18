// Non-RT External Axes, 3-Phase & 4-Pin Positioner Calib, Workspace Zones & RTCP / Multi-Seam Weld IPC Coordinator (B14-U6/B17-U6).
#pragma once
#include "robotcontroller/ipc/CellSharedContext.hpp"
#include "robotcontroller/planning/MultiSeamWeldPlanner.hpp"
#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace robotcontroller::ipc {
enum class RtcpJobState : uint8_t { EMPTY = 0, PREFLIGHT_OK = 1, RUNNING = 2, PAUSED = 3, COMPLETED = 4, STOPPED = 5, ABORTED = 6 };
const char* ToString(RtcpJobState s) noexcept;
class PositionerRtcpCoordinator : public IIpcCommandModule {
public:
    PositionerRtcpCoordinator(jobs::MotionSimRunner& runner, jobs::JobManager& jobs, WeldWorkflowCoordinator* weld,
                              IpcWorkspaceConfig workspace, dataplane::SessionEventLogger* logger = nullptr);
    const char* ModuleName() const noexcept override { return "positioner_rtcp"; } void SetWave7(SplineMultipassCellCoordinator* w7) noexcept { wave7_ = w7; } SplineMultipassCellCoordinator* Wave7() noexcept { return wave7_; }
    bool TryInterceptCommand(const IpcEnvelope& req, const std::string& active_model_id, int64_t ts_ms, IpcEnvelope& out_resp, IpcErrorCode& out_err) override;
    void OnPostCommandAccepted(const std::string& req_type) noexcept override;
    dataplane::LogStatus StepRtcpJobCycle() noexcept;
    void SafeStopOnShutdown() noexcept;
    bool HasArmedRtcpJob() const noexcept { return rtcp_job_state_ != RtcpJobState::EMPTY; }
    bool IsRtcpJobActive() const noexcept { return rtcp_job_state_ == RtcpJobState::RUNNING || rtcp_job_state_ == RtcpJobState::PAUSED; }
    bool IsMultiSeamArmed() const noexcept { return HasArmedRtcpJob() && multi_seam_armed_; }
    bool IsSplineMultipassArmed() const noexcept { return HasArmedRtcpJob() && spline_multipass_armed_; }
    RtcpJobState JobState() const noexcept { return rtcp_job_state_; }
    bool ArmExternalRtcpPlan(const std::string& active_model_id, const nlohmann::json& plan_req,
                             IpcErrorCode& out_err, std::string& out_det, nlohmann::json& out_ack);
    void SyncPackageCalibrationState(const std::string& active_model_id) noexcept;
    void ClearRtcpJob() noexcept; void ClearSyncedModel() noexcept { synced_model_id_.clear(); }
    bool HasActiveZones() const noexcept { return active_zones_.cartesian_count > 0u || active_zones_.axis_count > 0u; }
    bool CheckZones11(const std::vector<std::array<double, 11>>& steps, const std::array<double, 11>* start_q, IpcErrorCode& out_err, std::string& out_det);
    void ArmWindowedRtcpPlan(const std::string& job_id, planning::MultiAxisStepTrajectory traj, std::vector<planning::SeamStepWindow> wins, double max_grav_deg, double max_spd_mm_s, double air_mm, bool multiseam, bool spline, const planning::ValidatedSceneView* scene_ptr); void StopActiveRtcpForGate(const char* reason) noexcept;
    jobs::MotionSimRunner& Runner() noexcept { return runner_; } jobs::JobManager& Jobs() noexcept { return jobs_; } WeldWorkflowCoordinator* Weld() noexcept { return weld_; }
    const IpcWorkspaceConfig& Workspace() const noexcept { return workspace_; } bool HasExtAxes() const noexcept { return has_ext_axes_; }
    planning::PositionerCalibRegistry& CalibReg() noexcept { return calib_reg_; } planning::PositionerCalibrationSession& Calib() noexcept { return calib_; }
    planning::WorkspaceZoneRegistry& ZoneReg() noexcept { return zone_reg_; } robotcore::safety::WorkspaceZoneSetPod& ActiveZones() noexcept { return active_zones_; }
    planning::TrajectoryZoneReport& LastZoneReport() noexcept { return last_zone_rep_; } planning::CollisionReport& LastCollision() noexcept { return last_collision_; }
    const planning::RtcpWeldPlanOutput& ActivePlan() const noexcept { return active_plan_; } const std::vector<planning::SeamStepWindow>& MultiSeamWindows() const noexcept { return multi_seam_windows_; }
    const std::string& RtcpJobId() const noexcept { return rtcp_job_id_; } double MultiSeamAirMm() const noexcept { return multi_seam_air_mm_; }
    bool& CalibCorrupt() noexcept { return calib_corrupt_; } bool& ZoneCorrupt() noexcept { return zone_corrupt_; }
private:
    bool BuildAndPlanRtcpJob(const nlohmann::json& p, const welding::WeaveConfig* override_wv, bool recheck_saved_scene,
                             IpcErrorCode& out_err, std::string& out_det, nlohmann::json* out_ack = nullptr);
    nlohmann::json BuildExternalAxesPayload(bool configured) const;

    jobs::MotionSimRunner& runner_;
    jobs::JobManager& jobs_;
    WeldWorkflowCoordinator* weld_ = nullptr;
    IpcWorkspaceConfig workspace_;
    dataplane::SessionEventLogger* logger_ = nullptr;
    planning::PositionerCalibRegistry calib_reg_;
    planning::PositionerCalibrationSession calib_{};
    planning::WorkspaceZoneRegistry zone_reg_;
    robotcore::safety::WorkspaceZoneSetPod active_zones_{};
    planning::TrajectoryZoneReport last_zone_rep_{robotcore::safety::ZoneVerdict::CLEAR, 0, robotcore::safety::MonitoredPointKind::NONE, -1, 0, 0.0};
    planning::RtcpWeldPlanOutput active_plan_{};
    std::vector<planning::SeamStepWindow> multi_seam_windows_;
    planning::ValidatedSceneView saved_scene_{};
    planning::CollisionReport last_collision_{planning::CollisionVerdict::CLEAR, "", 0, -1, 0.0};
    nlohmann::json saved_plan_req_{};
    std::string synced_model_id_, rtcp_job_id_;
    double rtcp_tau_steps_ = 0.0, paused_override_ = 1.0, multi_seam_air_mm_ = 0.0;
    int last_ignited_win_ = -1;
    RtcpJobState rtcp_job_state_ = RtcpJobState::EMPTY;
    bool has_ext_axes_ = false, calib_corrupt_ = false, zone_corrupt_ = false, has_saved_scene_ = false, multi_seam_armed_ = false;
    bool rtcp_dry_run_ = false, rtcp_arc_started_ = false, rtcp_arc_stopped_ = false, pause_hold_active_ = false, spline_multipass_armed_ = false;
    SplineMultipassCellCoordinator* wave7_ = nullptr;
};
}  // namespace robotcontroller::ipc

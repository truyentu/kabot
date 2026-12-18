// Non-RT Workcell 6D Calibration (TCP ABC, 4-Pt Indirect Base, Hand-Eye AX=XB), 6-DoF Pose Localization & DP RTCP IPC (B16-U6/B17-U6).
// Authority invariants: calibrations require MANUAL_T1 + IDLE + HOMED; perception proposals require operator accept + Preflight + Shield.
#pragma once
#include "robotcontroller/ipc/CellSharedContext.hpp"
#include "robotcontroller/planning/AdvancedCalibrationSolvers.hpp"
#include "robotcontroller/planning/CollisionPreflightChecker.hpp"
#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace robotcontroller::ipc {

class WorkcellPoseCalibCoordinator : public IIpcCommandModule {
public:
    explicit WorkcellPoseCalibCoordinator(CellSharedContext& ctx);
    ~WorkcellPoseCalibCoordinator() override;
    const char* ModuleName() const noexcept override { return "workcell_pose_calib"; }
    bool TryInterceptCommand(const IpcEnvelope& req, const std::string& active_model_id, int64_t ts_ms,
                             IpcEnvelope& out_resp, IpcErrorCode& out_err) override;
    void OnPostCommandAccepted(const std::string& req_type) noexcept override;
    bool HasPendingOperatorGate() const noexcept override { return has_pose_proposal_; } void ClearPoseProposal() noexcept;
    void SyncSensorCalibrationState(const std::string& active_model_id) noexcept;
    std::string SensorCalibId() const { return sensor_calib_.sensor_id.empty() ? "seam_laser_01" : sensor_calib_.sensor_id; }
    uint64_t SensorCalibRevision() const noexcept { return sensor_reg_.Revision() + 1ULL; }
    bool SensorCalibCorrupt() const noexcept { return sensor_calib_corrupt_; }

private:
    struct PendingPose6D {
        std::string proposal_id, project_id, scan_asset_id, workpiece_frame_id, seam_id, model_id, model_version, sensor_calib_id;
        uint64_t ts_ns = 0, scene_revision = 0;
        double rms_residual_mm = 0.0, inlier_ratio = 0.0, confidence = 0.0;
        std::array<double, 16> t_base_workpiece{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
        std::vector<std::array<double, 3>> seam_points_wp_mm, localized_seam_base_mm;
        std::array<double, 3> surface_normal_wp{0, 0, 1}, seam_tangent_wp{1, 0, 0};
        nlohmann::json obstacles_json = nlohmann::json::array();
        std::array<double, 11> scan_q11{};
    };

    bool SyncSensorToPerception(const std::string& cid, int64_t ts_ms, int timeout_ms, IpcErrorCode& out_err, std::string& out_det);

    CellSharedContext& ctx_;
    planning::SensorCalibRegistry sensor_reg_;
    planning::PersistedSensorCalib sensor_calib_{};
    planning::TcpOrientationAbcResult last_abc_{};
    planning::BaseIndirectResult last_base4_{};
    PendingPose6D pending_pose_{};
    std::string synced_model_id_, last_abc_tcp_id_, pose_review_status_ = "none", accepted_pose_id_, accepted_wp_frame_id_;
    std::array<double, 16> accepted_t_base_wp_{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    double accepted_pose_rms_mm_ = 0.0, accepted_inlier_ratio_ = 0.0, accepted_confidence_ = 0.0;
    double last_dp_cost_ = 0.0, last_dp_max_grav_deg_ = 0.0, last_dp_min_sigma_ = 0.0;
    uint64_t pose_seq_ = 0;
    bool sensor_calib_corrupt_ = false, sensor_synced_to_perception_ = false;
    bool last_abc_valid_ = false, last_base4_valid_ = false, has_pose_proposal_ = false;
    bool dp_armed_ = false, last_dp_used_num_ik_ = false;
};

}  // namespace robotcontroller::ipc

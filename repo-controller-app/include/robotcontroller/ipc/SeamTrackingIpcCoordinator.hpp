// Non-RT Live Laser Seam-Tracking IPC Coordinator with perception crash isolation (F033, F034, F051, F068; B15-U5).
// Polls LASER_PROFILE_TRACK over ZMQ REQ/REP with bounded timeout and drives LiveSeamTrackerSupervisor -> MotionSimRunner.
#pragma once
#include "robotcontroller/ipc/WeldWorkflowCoordinator.hpp"
#include "robotcontroller/welding/LiveSeamTrackerSupervisor.hpp"
#include <robotcore/kinematics/ForwardKinematics.hpp>
#include <zmq.hpp>
#include <array>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <string>

namespace robotcontroller::ipc {

class SeamTrackingIpcCoordinator {
public:
    SeamTrackingIpcCoordinator(jobs::MotionSimRunner& runner, jobs::JobManager& jobs, WeldWorkflowCoordinator* weld,
                               std::string perception_rep_endpoint = "", dataplane::SessionEventLogger* logger = nullptr,
                               uint32_t perception_timeout_ms = 35);

    using Fk6EvalFn = bool (*)(const robotcore::config::RobotPackage&, const std::array<double, 6>&,
                               const std::array<double, 3>&, const std::array<double, 3>&,
                               robotcore::kinematics::FkTransform&) noexcept;

    void SetPerceptionEndpoint(std::string ep) { req_sock_.reset(); perception_ep_ = std::move(ep); perception_online_ = false; }
    void SetFkEvaluator(Fk6EvalFn fn) noexcept { fk_eval_ = fn; }
    bool IsPerceptionOnline() const noexcept { return perception_online_; }
    bool TryInterceptCommand(const IpcEnvelope& req, const std::string& active_model_id, int64_t ts_ms,
                             IpcEnvelope& out_resp, IpcErrorCode& out_err);
    void OnPostCommandAccepted(const std::string& req_type) noexcept;
    bool WillPollPerceptionNextCycle() const noexcept;
    dataplane::LogStatus StepTrackingCycle(const std::filesystem::path& sim_pin_dir, bool& out_polled_perception) noexcept;
    void SafeStopOnShutdown() noexcept;

private:
    bool ShouldTrackActiveWeld(bool& out_arc_on) const noexcept;
    bool CallLaserTrackIpc(uint64_t req_ts_ns, const std::array<double, 16>& t_bf, double root_x_mm, double root_z_mm,
                           bool force_lost_profile, bool reset_tracker, welding::SeamSensorProposalInput& out_prop);
    nlohmann::json BuildStatePayload() const;
    uint64_t MonotonicNowNs() const noexcept;

    jobs::MotionSimRunner& runner_;
    jobs::JobManager& jobs_;
    WeldWorkflowCoordinator* weld_ = nullptr;
    dataplane::SessionEventLogger* logger_ = nullptr;
    Fk6EvalFn fk_eval_ = nullptr;
    zmq::context_t zmq_ctx_{1};
    std::unique_ptr<zmq::socket_t> req_sock_;
    std::string perception_ep_, joint_preset_ = "v_groove";
    uint32_t perception_timeout_ms_ = 35, poll_tick_ = 0;
    welding::LiveSeamTrackerSupervisor supervisor_{};
    welding::SeamSensorProposalInput last_prop_{};
    welding::SeamSupervisorDecision last_dec_{};
    std::array<double, 3> cfg_tangent_base_{1.0, 0.0, 0.0}, cfg_normal_base_{0.0, 0.0, 1.0};
    std::array<double, 3> auto_tangent_base_{1.0, 0.0, 0.0}, anchor_nom_pos_{};
    uint64_t last_req_ts_ns_ = 0;
    bool perception_online_ = false, has_ever_polled_ = false, reset_next_poll_ = true;
    bool has_explicit_tangent_ = false, has_explicit_normal_ = false;
    bool has_anchor_pos_ = false, anchor_locked_ = false, d7_log_faulted_ = false;
};

}  // namespace robotcontroller::ipc

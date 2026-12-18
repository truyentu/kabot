// Non-RT safe motion simulation runner & jog orchestrator over robotcore_kernel 0.6.0 (6..8 axes + RT seam offset).
#pragma once
#include "robotcontroller/dataplane/SessionEventLogger.hpp"
#include "robotcontroller/jobs/ContinuousMotionExecutor.hpp"
#include "robotcontroller/jobs/OperationModePolicy.hpp"
#include <robotcontracts/abi_rt_v1.h>
#include <robotcore/config/RobotPackageLoader.hpp>
#include <robotcore/rt/RtCycle.hpp>
#include <robotcore/rt/RtSeamCorrection.hpp>
#include <robotcore/rt/RtTrajectoryTrackerN.hpp>
#include <robotcore/trajectory/JointPtpN.hpp>
#include <array>
#include <cstdint>
#include <memory>
#include <string>
namespace robotcontroller::planning { struct MultiAxisStepTrajectory; class MultiAxisStepExecutor; } namespace robotcontroller::exec { class BurstStepTrackerN; class VlaServoStreamEngine; }
namespace robotcontroller::jobs {
enum class RunnerState : uint8_t { UNCONFIGURED = 0, IDLE = 1, JOGGING = 2, TRAJECTORY_ACTIVE = 3, STOPPING_HOLD = 4, FAULT_LATCHED = 5, HOMING = 6 };
enum class MotionStatus : uint8_t {
    OK = 0, UNCONFIGURED = 1, BUSY = 2, INVALID_CONFIG = 3, UNSUPPORTED_MODE = 4, MODE_FORBIDDEN = 5,
    INVALID_ARGUMENT = 6, IK_FAILED = 7, PLAN_FAILED = 8, SAFETY_REJECTED = 9, FAULT_LATCHED = 10, LOG_ERROR = 11
};
const char* ToString(OperationMode mode) noexcept; const char* ToString(RunnerState state) noexcept; const char* ToString(MotionStatus status) noexcept;
struct IoStateSnapshot {
    uint64_t last_feedback_ts_ns = 0;
    uint32_t status_flags = 0, last_feedback_seq = 0, last_cmd_seq = 0;
    uint16_t violation_code = RT_V_NONE;
    uint8_t safety_verdict = RT_VERDICT_ACCEPT;
    bool estop_active = false, drive_fault_active = false, drive_running = false, drive_fault_pin_active = false, drive_fault_latched = false;
};
class IMotionFeedbackPort {
public:
    virtual ~IMotionFeedbackPort() = default;
    virtual void ConfigureFromSafety(const robotcore::safety::SafetyConfig&, const std::array<double, 6>&) noexcept {}
    virtual void ConfigureFromSafety11(const robotcore::safety::SafetyConfig& sc, const std::array<double, 11>& q) noexcept { ConfigureFromSafety(sc, {q[0], q[1], q[2], q[3], q[4], q[5]}); }
    virtual void SyncInitialJoints(const std::array<double, 6>& home_q_rad, uint64_t now_ns) noexcept = 0;
    virtual void SyncInitialJoints11(const std::array<double, 11>& q, uint64_t now_ns) noexcept { SyncInitialJoints({q[0], q[1], q[2], q[3], q[4], q[5]}, now_ns); }
    virtual RtFeedbackV1 ReadFeedback(uint64_t now_ns) noexcept = 0;
    virtual void ApplyPreparedCommand(const robotcore::rt::PreparedCycle& prep, uint64_t now_ns) noexcept = 0;
    virtual bool TryResetHardwareFaultWhenSafe() noexcept { return true; }
    virtual IoStateSnapshot ReadIoSnapshot() const noexcept { return {}; }
};
class SimulatedFeedbackPort final : public IMotionFeedbackPort {
public:
    void ConfigureFromSafety(const robotcore::safety::SafetyConfig& sc, const std::array<double, 6>& q6) noexcept override;
    void ConfigureFromSafety11(const robotcore::safety::SafetyConfig& sc, const std::array<double, 11>& q11) noexcept override;
    void SyncInitialJoints(const std::array<double, 6>& home_q_rad, uint64_t now_ns) noexcept override;
    void SyncInitialJoints11(const std::array<double, 11>& home_q_rad, uint64_t now_ns) noexcept override;
    void SetHardwareEstop(bool active) noexcept { estop_ = active; } void SetHardwareServoFault(bool active) noexcept { fault_ = active; }
    void SetStaleFeedbackLagNs(uint64_t lag_ns) noexcept { stale_lag_ns_ = lag_ns; }
    RtFeedbackV1 ReadFeedback(uint64_t now_ns) noexcept override;
    void ApplyPreparedCommand(const robotcore::rt::PreparedCycle& prep, uint64_t now_ns) noexcept override;
    bool TryResetHardwareFaultWhenSafe() noexcept override { return !estop_ && !fault_; }
    IoStateSnapshot ReadIoSnapshot() const noexcept override;
private:
    std::array<double, 11> q_{}, qd_{}; int32_t active_joints_ = 6; uint32_t seq_ = 0, last_cmd_seq_ = 0;
    uint64_t last_ts_ns_ = 0, stale_lag_ns_ = 0; bool estop_ = false, fault_ = false, moving_ = false;
};
class MotionSimRunner {
public:
    static constexpr double kManualT1MaxScale = 0.25;
    MotionSimRunner(IMotionFeedbackPort& fb_port, dataplane::SessionEventLogger* logger = nullptr, uint64_t jog_watchdog_ns = 250000000ULL); ~MotionSimRunner() noexcept;
    MotionStatus LoadRobotPackageFromFile(const std::string& yaml_path); MotionStatus SetOperationMode(OperationMode mode);
    void SetUserSafClosed(bool closed) noexcept; void SetDeadmanHeld(bool held) noexcept; void SetAutExtMotionPermitted(bool ok) noexcept;
    MotionStatus SetSpeedOverride(double override_pct, const std::string& correlation_id = "");
    MotionStatus StartHoming(double speed_scale = kManualT1MaxScale, const std::string& correlation_id = "");
    MotionStatus StartJogJoint(int joint_idx, double delta_rad, double speed_scale = 0.25, const std::string& correlation_id = "");
    MotionStatus StartJogCartesian(double dx_mm, double dy_mm, double dz_mm, double speed_scale = 0.25, const std::string& correlation_id = "");
    MotionStatus StartPlannedTrajectory(const robotcore::trajectory::JointPtp6Plan& plan, const std::string& correlation_id = "");
    MotionStatus StartPlannedMultiAxisTrajectory(const robotcore::trajectory::JointPtpNPlan& plan, const std::string& correlation_id = "");
    MotionStatus StartDiscreteTrajectory(const DiscreteStepTrajectory& traj, const std::string& correlation_id = "");
    MotionStatus StartMultiAxisDiscreteTrajectory(const planning::MultiAxisStepTrajectory& traj, const std::string& correlation_id = "");
    MotionStatus StartBurstStepTracking(exec::BurstStepTrackerN& tracker, const std::string& correlation_id = "");
    MotionStatus StartVlaStream(exec::VlaServoStreamEngine& engine, const std::string& correlation_id = ""); void DetachVlaStream(const exec::VlaServoStreamEngine* engine) noexcept;
    MotionStatus RefreshJogKeepalive() noexcept; MotionStatus RequestHoldStop(const std::string& reason = "stop_requested");
    MotionStatus SetActiveSeamOffset(bool enabled, const std::array<float, 6>& base_offset_mm_rad) noexcept;
    void ClearActiveSeamOffset() noexcept; robotcore::rt::RtSeamStatePod ActiveSeamState() const noexcept;
    MotionStatus StepCycle(); MotionStatus RunUntilSettled(uint64_t max_cycles = 100000ULL); MotionStatus ResetFaultWhenHardwareSafe();
    bool IsConfigured() const noexcept { return configured_; } bool IsHomed() const noexcept { return is_homed_; }
    double SpeedOverride() const noexcept { return speed_override_; } IoStateSnapshot ReadIoState() const noexcept { return fb_port_.ReadIoSnapshot(); }
    RunnerState State() const noexcept { return state_; } OperationMode Mode() const noexcept { return mode_; } CellInterlockState Interlocks() const noexcept { return interlocks_; } bool IsModeMotionPermitted() const noexcept;
    uint64_t CurrentTimeNs() const noexcept { return sim_now_ns_; } uint16_t LastViolationCode() const noexcept { return last_violation_; }
    std::array<double, 6> CurrentJointPositions() const noexcept { return last_q_; } std::array<double, 6> CurrentJointVelocities() const noexcept { return last_qd_; }
    std::array<double, 11> CurrentAllJointPositions() const noexcept { return last_q11_; } std::array<double, 11> CurrentAllJointVelocities() const noexcept { return last_qd11_; } std::array<double, 11> LastCommandedJointPositions11() const noexcept { return last_cmd_q11_; }
    const robotcore::config::RobotPackage& Package() const noexcept { return pkg_; } dataplane::SessionEventLogger* Logger() const noexcept { return logger_; }
    const robotcore::trajectory::JointMotionLimits6& AutoLimits() const noexcept { return auto_limits_; } const robotcore::trajectory::JointMotionLimits6& T1Limits() const noexcept { return t1_limits_; }
    const robotcore::trajectory::JointMotionLimitsN& AutoLimitsN() const noexcept { return auto_limits_n_; } const robotcore::trajectory::JointMotionLimitsN& T1LimitsN() const noexcept { return t1_limits_n_; }
    const TwaJogDiagnostics& LastJogDiagnostics() const noexcept { return last_jog_diag_; } const ContinuousMotionExecutor& DiscreteExecutor() const noexcept { return cont_exec_; }
private: bool IsT2KeepaliveExpired() const noexcept; bool CheckModeMotionPermitted() noexcept;
    IMotionFeedbackPort& fb_port_; dataplane::SessionEventLogger* logger_;
    robotcore::config::RobotPackage pkg_{}; robotcore::trajectory::JointMotionLimits6 auto_limits_{}, t1_limits_{}; robotcore::trajectory::JointMotionLimitsN auto_limits_n_{}, t1_limits_n_{};
    std::unique_ptr<robotcore::rt::RtCycle> rt_cycle_; robotcore::rt::RtTrajectoryTracker tracker_{}; robotcore::rt::RtTrajectoryTrackerN tracker_n_{};
    ContinuousMotionExecutor cont_exec_{}; std::unique_ptr<planning::MultiAxisStepExecutor> multi_exec_; exec::BurstStepTrackerN* burst_tracker_ = nullptr; exec::VlaServoStreamEngine* vla_engine_ = nullptr; TwaJogDiagnostics last_jog_diag_{};
    std::array<double, 6> last_q_{}, last_qd_{}, home_q_{}; std::array<double, 11> last_q11_{}, last_qd11_{}, last_cmd_q11_{}, home_q11_{}; std::string active_corr_id_;
    uint64_t sim_now_ns_ = 1000000000ULL, jog_watchdog_ns_ = 250000000ULL, last_jog_keepalive_ns_ = 0;
    double speed_override_ = 1.0; uint32_t cmd_seq_ = 0; uint16_t last_violation_ = RT_V_NONE; std::array<float, 6> seam_req_offset_{};
    OperationMode mode_ = OperationMode::MANUAL_T1; RunnerState state_ = RunnerState::UNCONFIGURED; CellInterlockState interlocks_{}; uint8_t multi_mode_ = 0; bool configured_ = false, is_homed_ = false, using_cont_exec_ = false, seam_req_enabled_ = false, interlock_trip_ = false;
};
}  // namespace robotcontroller::jobs

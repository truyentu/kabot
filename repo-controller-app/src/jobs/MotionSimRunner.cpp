#include "robotcontroller/jobs/MotionSimRunner.hpp"
#include "robotcontroller/exec/BurstStepTrackerN.hpp"
#include "robotcontroller/exec/VlaServoStreamEngine.hpp"
#include "robotcontroller/planning/NdofCellSupport.hpp"
#include "robotcontroller/planning/RtcpWeldPlanner.hpp"
#include <robotcore/safety/SafetyShield.hpp>
#include <algorithm>
#include <cmath>

namespace robotcontroller::jobs {
namespace {
constexpr double kZeroVelTol = 1e-9, kStartMatchTol = 1e-6, kIsoT1MaxTcpMmS = 250.0, kHoldDecelRatio = 0.85;
double MaxAbs6(const std::array<double, 6>& v) noexcept {
    double m = 0.0; for (double x : v) m = std::max(m, std::fabs(x)); return m;
}
double MaxDiff6(const std::array<double, 6>& a, const std::array<double, 6>& b) noexcept {
    double m = 0.0; for (std::size_t i = 0; i < 6; ++i) m = std::max(m, std::fabs(a[i] - b[i])); return m;
}
double MaxAbs11(const double (&arr)[RT_MAX_JOINTS]) noexcept {
    double m = 0.0; for (int i = 0; i < RT_MAX_JOINTS; ++i) m = std::max(m, std::fabs(arr[i])); return m;
}
bool AllFinite11(const double (&arr)[RT_MAX_JOINTS]) noexcept {
    for (int i = 0; i < RT_MAX_JOINTS; ++i) if (!std::isfinite(arr[i])) return false;
    return true;
}
bool ValidFeedbackHeader(const RtFeedbackV1& fb) noexcept {
    return fb.header.magic == RT_MAGIC_V1 && fb.header.abi_version == RT_ABI_VERSION_V1 &&
           fb.header.struct_size == sizeof(RtFeedbackV1) && AllFinite11(fb.q) && AllFinite11(fb.qd);
}
double MaxAbsN(const std::array<double, 11>& v, int n) noexcept { double m = 0.0; for (int i = 0; i < n; ++i) m = std::max(m, std::fabs(v[static_cast<std::size_t>(i)])); return m; }
double MaxDiffN(const std::array<double, 11>& a, const std::array<double, 11>& b, int n) noexcept { double m = 0.0; for (int i = 0; i < n; ++i) m = std::max(m, std::fabs(a[static_cast<std::size_t>(i)] - b[static_cast<std::size_t>(i)])); return m; }
planning::MultiAxisStepTrajectory LiftDiscreteToMultiAxis(const DiscreteStepTrajectory& src, const std::array<double, 11>& hold_q11, int nj) {
    planning::MultiAxisStepTrajectory m{{}, {}, hold_q11, src.cycle_ns, nj, src.is_t1_compatible, src.valid};
    for (std::size_t j = 0; j < 6u; ++j) m.start_q[j] = src.start_q[j];
    for (std::size_t j = static_cast<std::size_t>(nj); j < 11u; ++j) m.start_q[j] = 0.0;
    m.q_steps.resize(src.q_steps.size(), m.start_q); m.qd_steps.resize(src.qd_steps.size(), std::array<double, 11>{});
    for (std::size_t k = 0; k < src.q_steps.size(); ++k) for (std::size_t j = 0; j < 6u; ++j) { m.q_steps[k][j] = src.q_steps[k][j]; if (k < src.qd_steps.size()) m.qd_steps[k][j] = src.qd_steps[k][j]; }
    if (!m.q_steps.empty() && m.q_steps.size() == src.qd_steps.size() && MaxAbs6(src.qd_steps.back()) > 0.0) { m.q_steps.push_back(m.q_steps.back()); m.qd_steps.push_back({}); } return m;
}
MotionStatus RecordSafetyViolation(dataplane::SessionEventLogger* logger, uint16_t code,
                                   const char* severity, const char* action, const std::string& corr_id) {
    if (logger == nullptr) return MotionStatus::OK;
    const char* vn = robotcore::safety::ToString(static_cast<robotcore::safety::ViolationCode>(code));
    const dataplane::SafetyEventRecord rec{0, severity, (vn && vn[0]) ? vn : "UNKNOWN_VIOLATION", action,
                                           "Verify physical safety state, clear fault source, then reset", corr_id, code};
    return (logger->LogSafetyEvent(rec) == dataplane::LogStatus::OK) ? MotionStatus::OK : MotionStatus::LOG_ERROR;
}
MotionStatus LogOpIfOpen(dataplane::SessionEventLogger* logger, const char* ev_name, const char* action,
                         const std::string& reason, const std::string& corr_id, int joint_idx, double delta_rad) {
    if (logger == nullptr || !logger->IsOpen()) return MotionStatus::OK;
    const dataplane::OperatorEvent ev{0, ev_name, "", "", action, reason, corr_id, joint_idx, delta_rad};
    return (logger->LogOperatorEvent(ev) == dataplane::LogStatus::OK) ? MotionStatus::OK : MotionStatus::LOG_ERROR;
}
MotionStatus CheckJogReady(bool configured, RunnerState state, OperationMode mode, double speed_scale) noexcept {
    if (!configured) return MotionStatus::UNCONFIGURED;
    if (state == RunnerState::FAULT_LATCHED) return MotionStatus::FAULT_LATCHED;
    if (!AllowsManualTeachOrJog(mode)) return MotionStatus::MODE_FORBIDDEN;
    if (state != RunnerState::IDLE) return MotionStatus::BUSY;
    if (!std::isfinite(speed_scale) || speed_scale <= 0.0 || speed_scale > 1.0) return MotionStatus::INVALID_ARGUMENT;
    return (speed_scale <= MotionSimRunner::kManualT1MaxScale) ? MotionStatus::OK : MotionStatus::MODE_FORBIDDEN;
}
void DetachVlaRestoreRtV1(robotcore::rt::RtCycle* c, exec::VlaServoStreamEngine*& ve, bool faulted) noexcept {
    if (ve != nullptr) { ve->NotifyDetached(faulted); ve = nullptr; } if (c != nullptr) { (void)c->UpdateV2Policy({}); c->ClearRollbackHooks(); c->ResetAccelerationTracking(); }
} void DetachVlaThunk(void* ctx, const exec::VlaServoStreamEngine* e) noexcept { if (ctx) static_cast<MotionSimRunner*>(ctx)->DetachVlaStream(e); }
}  // namespace
const char* ToString(OperationMode m) noexcept {
    static const char* const k[] = {"MANUAL_T1", "AUTO", "MANUAL_T2", "EXT"};
    return static_cast<unsigned>(m) < 4u ? k[static_cast<unsigned>(m)] : "UNKNOWN";
}
const char* ToString(RunnerState s) noexcept {
    static const char* const k[] = {"UNCONFIGURED", "IDLE", "JOGGING", "TRAJECTORY_ACTIVE", "STOPPING_HOLD", "FAULT_LATCHED", "HOMING"};
    return static_cast<unsigned>(s) < 7u ? k[static_cast<unsigned>(s)] : "UNKNOWN";
}
const char* ToString(MotionStatus s) noexcept {
    static const char* const k[] = {"OK", "UNCONFIGURED", "BUSY", "INVALID_CONFIG", "UNSUPPORTED_MODE", "MODE_FORBIDDEN",
                                    "INVALID_ARGUMENT", "IK_FAILED", "PLAN_FAILED", "SAFETY_REJECTED", "FAULT_LATCHED", "LOG_ERROR"};
    return static_cast<unsigned>(s) < 12u ? k[static_cast<unsigned>(s)] : "UNKNOWN";
}
void SimulatedFeedbackPort::ConfigureFromSafety(const robotcore::safety::SafetyConfig& sc, const std::array<double, 6>& q6) noexcept { ConfigureFromSafety11(sc, {q6[0], q6[1], q6[2], q6[3], q6[4], q6[5], 0, 0, 0, 0, 0}); }
void SimulatedFeedbackPort::ConfigureFromSafety11(const robotcore::safety::SafetyConfig& sc, const std::array<double, 11>& q11) noexcept {
    active_joints_ = std::clamp(sc.num_joints, 3, 11);
    if (!estop_ && !fault_ && !moving_) { q_.fill(0.0); qd_.fill(0.0); for (int i = 0; i < active_joints_; ++i) q_[static_cast<std::size_t>(i)] = q11[static_cast<std::size_t>(i)]; }
}
void SimulatedFeedbackPort::SyncInitialJoints(const std::array<double, 6>& home_q_rad, uint64_t now_ns) noexcept { active_joints_ = 6; SyncInitialJoints11({home_q_rad[0], home_q_rad[1], home_q_rad[2], home_q_rad[3], home_q_rad[4], home_q_rad[5], 0, 0, 0, 0, 0}, now_ns); }
void SimulatedFeedbackPort::SyncInitialJoints11(const std::array<double, 11>& home_q_rad, uint64_t now_ns) noexcept {
    last_ts_ns_ = now_ns;
    if (!estop_ && !fault_ && !moving_) { q_.fill(0.0); qd_.fill(0.0); for (int i = 0; i < active_joints_; ++i) q_[static_cast<std::size_t>(i)] = home_q_rad[static_cast<std::size_t>(i)]; }
}
RtFeedbackV1 SimulatedFeedbackPort::ReadFeedback(uint64_t now_ns) noexcept {
    RtFeedbackV1 fb{};
    fb.header = {RT_MAGIC_V1, RT_ABI_VERSION_V1, static_cast<uint32_t>(sizeof(fb)), 0};
    fb.seq = ++seq_;
    fb.ts_ns = (now_ns > stale_lag_ns_) ? (now_ns - stale_lag_ns_) : 0ULL;
    last_ts_ns_ = fb.ts_ns;
    uint32_t flags = moving_ ? RT_STATUS_RUNNING : RT_STATUS_IDLE;
    if (estop_) flags |= RT_STATUS_ESTOP;
    if (fault_) flags |= RT_STATUS_FAULT;
    fb.status_flags = flags;
    fb.last_cmd_seq = last_cmd_seq_;
    fb.safety.verdict = (estop_ || fault_) ? RT_VERDICT_REJECT : RT_VERDICT_ACCEPT;
    fb.safety.violation_code = estop_ ? RT_V_ESTOP : (fault_ ? RT_V_SERVO_FAULT : RT_V_NONE);
    for (int i = 0; i < active_joints_; ++i) { fb.q[i] = q_[static_cast<std::size_t>(i)]; fb.qd[i] = qd_[static_cast<std::size_t>(i)]; }
    return fb;
}

void SimulatedFeedbackPort::ApplyPreparedCommand(const robotcore::rt::PreparedCycle& prep, uint64_t now_ns) noexcept {
    last_ts_ns_ = now_ns;
    if (estop_ || fault_ || !prep.publish || (prep.safety.verdict != RT_VERDICT_ACCEPT && prep.safety.verdict != RT_VERDICT_CLAMP) ||
        prep.command.opcode != RT_OP_SETPOINT) {
        qd_.fill(0.0);
        moving_ = false;
        return;
    }
    last_cmd_seq_ = prep.command.seq; q_.fill(0.0); qd_.fill(0.0);
    for (int i = 0; i < active_joints_; ++i) { q_[static_cast<std::size_t>(i)] = prep.command.q[i]; qd_[static_cast<std::size_t>(i)] = prep.command.qd[i]; }
    moving_ = (MaxAbsN(qd_, active_joints_) > kZeroVelTol);
}

IoStateSnapshot SimulatedFeedbackPort::ReadIoSnapshot() const noexcept {
    const uint32_t flags = (moving_ ? RT_STATUS_RUNNING : RT_STATUS_IDLE) | (estop_ ? RT_STATUS_ESTOP : 0u) | (fault_ ? RT_STATUS_FAULT : 0u);
    return {last_ts_ns_, flags, seq_, last_cmd_seq_,
            static_cast<uint16_t>(estop_ ? RT_V_ESTOP : (fault_ ? RT_V_SERVO_FAULT : RT_V_NONE)),
            static_cast<uint8_t>((estop_ || fault_) ? RT_VERDICT_REJECT : RT_VERDICT_ACCEPT),
            estop_, fault_, moving_, fault_, fault_};
}

MotionSimRunner::MotionSimRunner(IMotionFeedbackPort& fb_port, dataplane::SessionEventLogger* logger, uint64_t jog_watchdog_ns)
    : fb_port_(fb_port), logger_(logger), multi_exec_(std::make_unique<planning::MultiAxisStepExecutor>()), jog_watchdog_ns_(jog_watchdog_ns > 0ULL ? jog_watchdog_ns : 250000000ULL) {}
MotionSimRunner::~MotionSimRunner() noexcept { DetachVlaRestoreRtV1(rt_cycle_.get(), vla_engine_, true); }
MotionStatus MotionSimRunner::LoadRobotPackageFromFile(const std::string& yaml_path) {
    if (state_ == RunnerState::FAULT_LATCHED) return MotionStatus::FAULT_LATCHED;
    if (configured_ && (state_ != RunnerState::IDLE || MaxAbsN(last_qd11_, pkg_.safety.num_joints) > kZeroVelTol)) return MotionStatus::BUSY;
    if (yaml_path.empty()) return MotionStatus::INVALID_ARGUMENT;
    robotcore::config::RobotPackage candidate{}; const auto st = robotcore::config::LoadRobotPackage(yaml_path, candidate); const int nj = candidate.safety.num_joints;
    if (!st.ok || !planning::IsSupportedControllerPackage(candidate)) return MotionStatus::INVALID_CONFIG;
    const bool leg6 = planning::IsLegacy6rStandardDh(candidate);
    const auto auto_cap_n = planning::DeriveNdofMotionCapN(candidate, false), t1_cap_n = planning::DeriveNdofMotionCapN(candidate, true);
    robotcore::trajectory::JointMotionLimits6 auto_lim{}, t1_lim{}; robotcore::trajectory::JointMotionLimitsN auto_lim_n{}, t1_lim_n{};
    if (robotcore::trajectory::BuildJointMotionLimitsN(candidate.safety, candidate.motion.all_max_jerk_rad_s3, auto_lim_n, &auto_cap_n) != robotcore::trajectory::LimitsStatus::OK ||
        robotcore::trajectory::BuildJointMotionLimitsN(candidate.safety, candidate.motion.all_max_jerk_rad_s3, t1_lim_n, &t1_cap_n) != robotcore::trajectory::LimitsStatus::OK) return MotionStatus::INVALID_CONFIG;
    if (leg6 || planning::IsArm6Package(candidate)) {
        const auto auto_cap = planning::ToMotionCap6(auto_cap_n), t1_cap = planning::ToMotionCap6(t1_cap_n);
        auto c6_sc = candidate.safety; c6_sc.num_joints = 6; c6_sc.num_external_axes = 0; for (std::size_t k = 6u; k < 11u; ++k) c6_sc.q_min[k] = c6_sc.q_max[k] = c6_sc.qd_max[k] = c6_sc.qdd_max[k] = 0.0;
        if (robotcore::trajectory::BuildJointMotionLimits6(c6_sc, candidate.motion.max_jerk_rad_s3, auto_lim, &auto_cap) != robotcore::trajectory::LimitsStatus::OK ||
            robotcore::trajectory::BuildJointMotionLimits6(c6_sc, candidate.motion.max_jerk_rad_s3, t1_lim, &t1_cap) != robotcore::trajectory::LimitsStatus::OK) return MotionStatus::INVALID_CONFIG;
    }
    const RtFeedbackV1 pre_fb = fb_port_.ReadFeedback(sim_now_ns_);
    if (!ValidFeedbackHeader(pre_fb)) return MotionStatus::INVALID_CONFIG;
    if ((pre_fb.status_flags & RT_STATUS_RUNNING) != 0u || MaxAbs11(pre_fb.qd) > kZeroVelTol) return MotionStatus::BUSY;
    const std::array<double, 11> home_q11 = planning::BuildPackageHomeJoints11(candidate);
    std::array<double, 6> home_q{home_q11[0], home_q11[1], home_q11[2], home_q11[3], home_q11[4], home_q11[5]};
    sim_now_ns_ += candidate.safety.cycle_ns; fb_port_.ConfigureFromSafety11(candidate.safety, home_q11); fb_port_.SyncInitialJoints11(home_q11, sim_now_ns_);
    const RtFeedbackV1 fb = fb_port_.ReadFeedback(sim_now_ns_);
    if (!ValidFeedbackHeader(fb)) { if (configured_) { state_ = RunnerState::FAULT_LATCHED; last_violation_ = RT_V_INVALID_ABI; is_homed_ = false; } return MotionStatus::INVALID_CONFIG; }
    pkg_ = std::move(candidate); auto_limits_ = auto_lim; t1_limits_ = t1_lim; auto_limits_n_ = auto_lim_n; t1_limits_n_ = t1_lim_n; home_q_ = home_q; home_q11_ = home_q11;
    rt_cycle_ = std::make_unique<robotcore::rt::RtCycle>(pkg_.safety, planning::BuildPackageSafetyModel(pkg_)); ClearActiveSeamOffset(); DetachVlaRestoreRtV1(rt_cycle_.get(), vla_engine_, true);
    tracker_.Reset(); tracker_n_.Reset(); cont_exec_.Reset(); multi_exec_->Reset(); burst_tracker_ = nullptr; using_cont_exec_ = false; multi_mode_ = 0; last_jog_diag_ = {};
    active_corr_id_.clear(); speed_override_ = 1.0; is_homed_ = false;
    last_q11_.fill(0.0); last_qd11_.fill(0.0); last_cmd_q11_.fill(0.0); for (int i = 0; i < nj; ++i) { last_q11_[static_cast<std::size_t>(i)] = last_cmd_q11_[static_cast<std::size_t>(i)] = fb.q[i]; last_qd11_[static_cast<std::size_t>(i)] = fb.qd[i]; }
    for (std::size_t i = 0; i < 6; ++i) { last_q_[i] = fb.q[i]; last_qd_[i] = fb.qd[i]; }
    configured_ = true; mode_ = OperationMode::MANUAL_T1; interlocks_.deadman_held = false; interlocks_.aut_ext_motion_permitted = false; interlock_trip_ = false;
    if ((fb.status_flags & (RT_STATUS_ESTOP | RT_STATUS_FAULT)) != 0u) {
        last_violation_ = (fb.status_flags & RT_STATUS_ESTOP) ? RT_V_ESTOP : RT_V_SERVO_FAULT; state_ = RunnerState::FAULT_LATCHED;
        return (RecordSafetyViolation(logger_, last_violation_, "CRITICAL", "HOLD", "init") == MotionStatus::OK) ? MotionStatus::FAULT_LATCHED : MotionStatus::LOG_ERROR;
    }
    last_violation_ = RT_V_NONE; state_ = RunnerState::IDLE; return MotionStatus::OK;
}
MotionStatus MotionSimRunner::SetOperationMode(OperationMode mode) {
    if (!configured_) return MotionStatus::UNCONFIGURED;
    if (!IsKnownOperationMode(mode)) return MotionStatus::UNSUPPORTED_MODE;
    if (state_ == RunnerState::FAULT_LATCHED) return MotionStatus::FAULT_LATCHED;
    if (state_ != RunnerState::IDLE || MaxAbs6(last_qd_) > kZeroVelTol || MaxAbsN(last_qd11_, pkg_.safety.num_joints) > kZeroVelTol) return MotionStatus::BUSY;
    ClearActiveSeamOffset(); if (rt_cycle_) rt_cycle_->ResetSeamState();
    if (mode != mode_ || mode != OperationMode::MANUAL_T2) interlocks_.deadman_held = false;
    if (mode != mode_ || mode != OperationMode::EXT) interlocks_.aut_ext_motion_permitted = false;
    mode_ = mode; return MotionStatus::OK;
}
bool MotionSimRunner::IsT2KeepaliveExpired() const noexcept { return mode_ == OperationMode::MANUAL_T2 && interlocks_.deadman_held && sim_now_ns_ > last_jog_keepalive_ns_ && (sim_now_ns_ - last_jog_keepalive_ns_) > jog_watchdog_ns_; }
bool MotionSimRunner::IsModeMotionPermitted() const noexcept { return jobs::IsModeMotionPermitted(mode_, interlocks_) && !interlock_trip_ && !IsT2KeepaliveExpired(); }
bool MotionSimRunner::CheckModeMotionPermitted() noexcept { if (IsT2KeepaliveExpired()) interlocks_.deadman_held = false; return IsModeMotionPermitted(); }
void MotionSimRunner::SetUserSafClosed(bool closed) noexcept { interlocks_.user_saf_closed = closed; if (!closed) { interlocks_.deadman_held = false; interlocks_.aut_ext_motion_permitted = false; if (state_ == RunnerState::TRAJECTORY_ACTIVE && RequiresUserSafClosed(mode_)) interlock_trip_ = true; } }
void MotionSimRunner::SetDeadmanHeld(bool held) noexcept { if (!held && state_ == RunnerState::TRAJECTORY_ACTIVE && mode_ == OperationMode::MANUAL_T2) interlock_trip_ = true; interlocks_.deadman_held = held && !interlock_trip_ && configured_ && state_ != RunnerState::FAULT_LATCHED && mode_ == OperationMode::MANUAL_T2 && interlocks_.user_saf_closed; if (interlocks_.deadman_held) last_jog_keepalive_ns_ = sim_now_ns_; }
void MotionSimRunner::SetAutExtMotionPermitted(bool ok) noexcept { if (!ok && state_ == RunnerState::TRAJECTORY_ACTIVE && mode_ == OperationMode::EXT) interlock_trip_ = true; interlocks_.aut_ext_motion_permitted = ok && !interlock_trip_ && configured_ && state_ != RunnerState::FAULT_LATCHED && mode_ == OperationMode::EXT && interlocks_.user_saf_closed; }
MotionStatus MotionSimRunner::SetSpeedOverride(double override_pct, const std::string& correlation_id) {
    if (!configured_ || state_ == RunnerState::FAULT_LATCHED) return !configured_ ? MotionStatus::UNCONFIGURED : MotionStatus::FAULT_LATCHED;
    if (!std::isfinite(override_pct) || override_pct < 0.0 || override_pct > 1.0) return MotionStatus::INVALID_ARGUMENT;
    if (LogOpIfOpen(logger_, "operator_intervention", "set_speed_override", "", correlation_id, -1, override_pct) != MotionStatus::OK) return MotionStatus::LOG_ERROR;
    speed_override_ = override_pct; return MotionStatus::OK;
}
MotionStatus MotionSimRunner::StartHoming(double speed_scale, const std::string& correlation_id) {
    if (const MotionStatus pre = CheckJogReady(configured_, state_, mode_, speed_scale); pre != MotionStatus::OK) return pre;
    const bool use6 = planning::IsLegacy6rStandardDh(pkg_) && pkg_.safety.num_joints == 6; int n_pris = 0, has_rev = 0;
    if (!planning::IsLegacy6rStandardDh(pkg_)) for (int i = 0; i < pkg_.safety.num_joints; ++i) if (std::fabs(home_q11_[static_cast<std::size_t>(i)] - last_q11_[static_cast<std::size_t>(i)]) > 1e-6) { if (pkg_.ndof_urdf.joints[static_cast<std::size_t>(i)].kind == robotcore::kinematics::JointKind::PRISMATIC) ++n_pris; else has_rev = 1; }
    const double rel = std::min(n_pris > 0 ? (0.99 / static_cast<double>(n_pris + has_rev)) : 0.99, speed_scale / kManualT1MaxScale); robotcore::trajectory::JointPtp6Plan p6{}; robotcore::trajectory::JointPtpNPlan pn{};
    if (use6 ? (robotcore::trajectory::PlanJointPtp6(t1_limits_, {last_q_, home_q_, rel}, p6) != robotcore::trajectory::Ptp6PlanStatus::OK || tracker_.Init(pkg_.safety, p6, last_q_, speed_override_) != robotcore::rt::TrackerStatus::OK)
             : (robotcore::trajectory::PlanJointPtpN(t1_limits_n_, {last_q11_, home_q11_, rel, pkg_.safety.num_joints, {}}, pn) != robotcore::trajectory::PtpNPlanStatus::OK || tracker_n_.Init(pkg_.safety, pn, last_q11_, speed_override_) != robotcore::rt::TrackerStatus::OK)) return MotionStatus::PLAN_FAILED;
    if (LogOpIfOpen(logger_, "operator_intervention", "start_homing", "", correlation_id, -1, speed_scale) != MotionStatus::OK) { tracker_.Reset(); tracker_n_.Reset(); return MotionStatus::LOG_ERROR; }
    ClearActiveSeamOffset(); if (rt_cycle_) rt_cycle_->ResetSeamState();
    multi_mode_ = use6 ? 0u : 1u; cont_exec_.Reset(); multi_exec_->Reset(); using_cont_exec_ = false; is_homed_ = false; active_corr_id_ = correlation_id; state_ = RunnerState::HOMING;
    return MotionStatus::OK;
}
MotionStatus MotionSimRunner::StartJogJoint(int joint_idx, double delta_rad, double speed_scale, const std::string& correlation_id) {
    if (const MotionStatus pre = CheckJogReady(configured_, state_, mode_, speed_scale); pre != MotionStatus::OK) return pre;
    if (joint_idx < 0 || joint_idx >= pkg_.safety.num_joints || !std::isfinite(delta_rad)) return MotionStatus::INVALID_ARGUMENT;
    const bool use6 = planning::IsLegacy6rStandardDh(pkg_) && pkg_.safety.num_joints == 6;
    const double t1_rel = std::min(0.99, speed_scale / kManualT1MaxScale);
    auto tq6 = last_q_; if (joint_idx < 6) tq6[static_cast<std::size_t>(joint_idx)] += delta_rad;
    auto tq11 = last_q11_; tq11[static_cast<std::size_t>(joint_idx)] += delta_rad;
    robotcore::trajectory::JointPtp6Plan p6{}; robotcore::trajectory::JointPtpNPlan pn{};
    if (use6 ? (robotcore::trajectory::PlanJointPtp6(t1_limits_, {last_q_, tq6, t1_rel}, p6) != robotcore::trajectory::Ptp6PlanStatus::OK || tracker_.Init(pkg_.safety, p6, last_q_, speed_override_) != robotcore::rt::TrackerStatus::OK)
             : (robotcore::trajectory::PlanJointPtpN(t1_limits_n_, {last_q11_, tq11, t1_rel, pkg_.safety.num_joints, {}}, pn) != robotcore::trajectory::PtpNPlanStatus::OK || tracker_n_.Init(pkg_.safety, pn, last_q11_, speed_override_) != robotcore::rt::TrackerStatus::OK)) return MotionStatus::PLAN_FAILED;
    if (LogOpIfOpen(logger_, "operator_intervention", "jog_joint", "", correlation_id, joint_idx, delta_rad) != MotionStatus::OK) { tracker_.Reset(); tracker_n_.Reset(); return MotionStatus::LOG_ERROR; }
    ClearActiveSeamOffset(); if (rt_cycle_) rt_cycle_->ResetSeamState();
    multi_mode_ = use6 ? 0u : 1u; cont_exec_.Reset(); multi_exec_->Reset(); using_cont_exec_ = false; active_corr_id_ = correlation_id;
    last_jog_keepalive_ns_ = sim_now_ns_; state_ = RunnerState::JOGGING;
    return MotionStatus::OK;
}
MotionStatus MotionSimRunner::StartJogCartesian(double dx_mm, double dy_mm, double dz_mm, double speed_scale, const std::string& correlation_id) {
    if (const MotionStatus pre = CheckJogReady(configured_, state_, mode_, speed_scale); pre != MotionStatus::OK) return pre;
    if (!std::isfinite(dx_mm) || !std::isfinite(dy_mm) || !std::isfinite(dz_mm)) return MotionStatus::INVALID_ARGUMENT;
    if (!planning::IsLegacy6rStandardDh(pkg_) && !planning::IsArm6Package(pkg_)) {
        robotcore::trajectory::JointPtpNPlan pn{};
        if (const MotionStatus ps = planning::PlanNdofCartesianJog(pkg_, t1_limits_n_, last_q11_, dx_mm, dy_mm, dz_mm, speed_scale, pn); ps != MotionStatus::OK) return ps;
        if (tracker_n_.Init(pkg_.safety, pn, last_q11_, speed_override_) != robotcore::rt::TrackerStatus::OK) return MotionStatus::PLAN_FAILED;
        if (LogOpIfOpen(logger_, "operator_intervention", "jog_cartesian", "", correlation_id, -1, 0.0) != MotionStatus::OK) { tracker_n_.Reset(); return MotionStatus::LOG_ERROR; }
        ClearActiveSeamOffset(); if (rt_cycle_) rt_cycle_->ResetSeamState();
        tracker_.Reset(); cont_exec_.Reset(); multi_exec_->Reset(); multi_mode_ = 1; using_cont_exec_ = false; last_jog_diag_ = {};
        active_corr_id_ = correlation_id; last_jog_keepalive_ns_ = sim_now_ns_; state_ = RunnerState::JOGGING;
        return MotionStatus::OK;
    }
    auto pkg6 = pkg_; pkg6.safety.num_joints = 6; pkg6.safety.num_external_axes = 0; for (std::size_t k = 6u; k < 11u; ++k) pkg6.safety.q_min[k] = pkg6.safety.q_max[k] = pkg6.safety.qd_max[k] = pkg6.safety.qdd_max[k] = 0.0;
    DiscreteStepTrajectory jog_traj{}; TwaJogDiagnostics diag{};
    if (const MotionStatus ps = PlanTwaCartesianJog(pkg6, t1_limits_, last_q_, dx_mm, dy_mm, dz_mm, speed_scale, jog_traj, &diag); ps != MotionStatus::OK) return ps;
    if (pkg_.safety.num_joints == 6 ? (cont_exec_.Init(pkg_.safety, std::move(jog_traj), last_q_, speed_override_) != robotcore::rt::TrackerStatus::OK) : (multi_exec_->Init(pkg_, LiftDiscreteToMultiAxis(jog_traj, last_q11_, pkg_.safety.num_joints), last_q11_, true, speed_override_) != MotionStatus::OK)) return MotionStatus::PLAN_FAILED;
    if (LogOpIfOpen(logger_, "operator_intervention", "jog_cartesian", "", correlation_id, -1, 0.0) != MotionStatus::OK) { cont_exec_.Reset(); multi_exec_->Reset(); return MotionStatus::LOG_ERROR; }
    ClearActiveSeamOffset(); if (rt_cycle_) rt_cycle_->ResetSeamState();
    tracker_.Reset(); tracker_n_.Reset(); if (pkg_.safety.num_joints == 6) { multi_exec_->Reset(); multi_mode_ = 0; using_cont_exec_ = true; } else { cont_exec_.Reset(); multi_mode_ = 2; using_cont_exec_ = false; } last_jog_diag_ = diag;
    active_corr_id_ = correlation_id; last_jog_keepalive_ns_ = sim_now_ns_; state_ = RunnerState::JOGGING;
    return MotionStatus::OK;
}
MotionStatus MotionSimRunner::StartPlannedTrajectory(const robotcore::trajectory::JointPtp6Plan& plan,
                                                     const std::string& correlation_id) {
    if (!configured_) return MotionStatus::UNCONFIGURED;
    if (state_ == RunnerState::FAULT_LATCHED) return MotionStatus::FAULT_LATCHED;
    if (state_ != RunnerState::IDLE) return MotionStatus::BUSY;
    if (!CheckModeMotionPermitted()) return MotionStatus::MODE_FORBIDDEN;
    robotcore::trajectory::JointPtp6Sample s0{}, s1{};
    if (!plan.valid || plan.cycle_ns != pkg_.safety.cycle_ns ||
        !std::isfinite(plan.plan_speed_scale) || plan.plan_speed_scale <= 0.0 || plan.plan_speed_scale > 1.0 ||
        robotcore::trajectory::SampleJointPtp6(plan, 0.0, s0) != robotcore::trajectory::SampleStatus::OK ||
        robotcore::trajectory::SampleJointPtp6(plan, plan.total_duration, s1) != robotcore::trajectory::SampleStatus::OK) {
        return MotionStatus::INVALID_ARGUMENT;
    }
    if (RequiresT1SpeedCap(mode_) && plan.plan_speed_scale > kManualT1MaxScale + 1e-12) return MotionStatus::MODE_FORBIDDEN;
    for (std::size_t i = 0; i < 6; ++i) {
        const double r = plan.time_scale[i];
        if (!std::isfinite(r) || r < 0.0 || r > 1.0 + 1e-9 || std::fabs(s0.q[i] - last_q_[i]) > kStartMatchTol ||
            s0.q[i] < auto_limits_.q_min_rad[i] - 1e-9 || s0.q[i] > auto_limits_.q_max_rad[i] + 1e-9 ||
            s1.q[i] < auto_limits_.q_min_rad[i] - 1e-9 || s1.q[i] > auto_limits_.q_max_rad[i] + 1e-9) {
            return MotionStatus::INVALID_ARGUMENT;
        }
        const double v_pk = plan.axes[i].peak_velocity * r;
        const double a_pk = plan.axes[i].peak_acceleration * r * r;
        const double j_pk = plan.axes[i].j_max * r * r * r;
        if (v_pk > auto_limits_.qd_max_rad_s[i] + 1e-9 || a_pk > auto_limits_.qdd_max_rad_s2[i] + 1e-9 ||
            j_pk > auto_limits_.qddd_max_rad_s3[i] + 1e-9) return MotionStatus::INVALID_ARGUMENT;
        if (RequiresT1SpeedCap(mode_) && (v_pk > t1_limits_.qd_max_rad_s[i] + 1e-9 || a_pk > t1_limits_.qdd_max_rad_s2[i] + 1e-9)) return MotionStatus::MODE_FORBIDDEN;
    }
    if (pkg_.safety.num_joints == 6) {
        if (tracker_.Init(pkg_.safety, plan, last_q_, speed_override_) != robotcore::rt::TrackerStatus::OK) return MotionStatus::PLAN_FAILED;
        tracker_n_.Reset(); multi_mode_ = 0;
    } else {
        robotcore::trajectory::JointPtpNPlan pn{{}, {}, plan.total_duration, plan.dt_s, plan.plan_speed_scale, plan.cycle_ns, plan.num_steps, pkg_.safety.num_joints, true};
        for (std::size_t i = 0; i < 6u; ++i) { pn.axes[i] = plan.axes[i]; pn.time_scale[i] = plan.time_scale[i]; }
        for (int j = 6; j < pkg_.safety.num_joints; ++j) { const auto u = static_cast<std::size_t>(j); if (robotcore::trajectory::PlanRestToRest({last_q11_[u], last_q11_[u], auto_limits_n_.qd_max_rad_s[u], auto_limits_n_.qdd_max_rad_s2[u], auto_limits_n_.qddd_max_rad_s3[u]}, pn.axes[u]) != robotcore::trajectory::PlanStatus::OK) return MotionStatus::PLAN_FAILED; pn.time_scale[u] = 0.0; }
        if (tracker_n_.Init(pkg_.safety, pn, last_q11_, speed_override_) != robotcore::rt::TrackerStatus::OK) return MotionStatus::PLAN_FAILED;
        tracker_.Reset(); multi_mode_ = 1;
    }
    if (rt_cycle_) rt_cycle_->ResetSeamState();
    cont_exec_.Reset(); multi_exec_->Reset(); using_cont_exec_ = false; active_corr_id_ = correlation_id;
    state_ = RunnerState::TRAJECTORY_ACTIVE; return MotionStatus::OK;
}
MotionStatus MotionSimRunner::StartPlannedMultiAxisTrajectory(const robotcore::trajectory::JointPtpNPlan& plan, const std::string& correlation_id) {
    if (!configured_ || state_ == RunnerState::FAULT_LATCHED || state_ != RunnerState::IDLE) return !configured_ ? MotionStatus::UNCONFIGURED : (state_ == RunnerState::FAULT_LATCHED ? MotionStatus::FAULT_LATCHED : MotionStatus::BUSY);
    if (!CheckModeMotionPermitted()) return MotionStatus::MODE_FORBIDDEN;
    robotcore::trajectory::JointPtpNSample s0{}, s1{};
    if (!plan.valid || plan.num_joints != pkg_.safety.num_joints || plan.cycle_ns != pkg_.safety.cycle_ns || !std::isfinite(plan.plan_speed_scale) || plan.plan_speed_scale <= 0.0 || plan.plan_speed_scale > 1.0 || robotcore::trajectory::SampleJointPtpN(plan, 0.0, s0) != robotcore::trajectory::SampleStatus::OK || robotcore::trajectory::SampleJointPtpN(plan, plan.total_duration, s1) != robotcore::trajectory::SampleStatus::OK) return MotionStatus::INVALID_ARGUMENT;
    if (RequiresT1SpeedCap(mode_) && plan.plan_speed_scale > kManualT1MaxScale + 1e-12) return MotionStatus::MODE_FORBIDDEN;
    for (int j = 0; j < pkg_.safety.num_joints; ++j) {
        const auto i = static_cast<std::size_t>(j); const double r = plan.time_scale[i], v_pk = plan.axes[i].peak_velocity * r, a_pk = plan.axes[i].peak_acceleration * r * r, j_pk = plan.axes[i].j_max * r * r * r;
        if (!std::isfinite(r) || r < 0.0 || r > 1.0 + 1e-9 || std::fabs(s0.q[i] - last_q11_[i]) > kStartMatchTol || s0.q[i] < auto_limits_n_.q_min_rad[i] - 1e-9 || s0.q[i] > auto_limits_n_.q_max_rad[i] + 1e-9 || s1.q[i] < auto_limits_n_.q_min_rad[i] - 1e-9 || s1.q[i] > auto_limits_n_.q_max_rad[i] + 1e-9 || !std::isfinite(v_pk) || v_pk > auto_limits_n_.qd_max_rad_s[i] + 1e-9 || !std::isfinite(a_pk) || a_pk > auto_limits_n_.qdd_max_rad_s2[i] + 1e-9 || !std::isfinite(j_pk) || j_pk > auto_limits_n_.qddd_max_rad_s3[i] + 1e-9) return MotionStatus::INVALID_ARGUMENT;
        if (RequiresT1SpeedCap(mode_) && (v_pk > t1_limits_n_.qd_max_rad_s[i] + 1e-9 || a_pk > t1_limits_n_.qdd_max_rad_s2[i] + 1e-9)) return MotionStatus::MODE_FORBIDDEN;
    }
    if (tracker_n_.Init(pkg_.safety, plan, last_q11_, speed_override_) != robotcore::rt::TrackerStatus::OK) return MotionStatus::PLAN_FAILED;
    ClearActiveSeamOffset(); if (rt_cycle_) rt_cycle_->ResetSeamState();
    tracker_.Reset(); cont_exec_.Reset(); multi_exec_->Reset(); using_cont_exec_ = false; multi_mode_ = 1; active_corr_id_ = correlation_id;
    state_ = RunnerState::TRAJECTORY_ACTIVE; return MotionStatus::OK;
}
MotionStatus MotionSimRunner::StartDiscreteTrajectory(const DiscreteStepTrajectory& traj, const std::string& correlation_id) {
    if (!configured_ || state_ == RunnerState::FAULT_LATCHED || state_ != RunnerState::IDLE) return !configured_ ? MotionStatus::UNCONFIGURED : (state_ == RunnerState::FAULT_LATCHED ? MotionStatus::FAULT_LATCHED : MotionStatus::BUSY);
    if (!CheckModeMotionPermitted()) return MotionStatus::MODE_FORBIDDEN;
    if (pkg_.safety.num_joints > 6) return StartMultiAxisDiscreteTrajectory(LiftDiscreteToMultiAxis(traj, last_q11_, pkg_.safety.num_joints), correlation_id);
    if (const MotionStatus vs = ValidateDiscreteTrajectoryForMode(pkg_, traj, last_q_, RequiresT1SpeedCap(mode_)); vs != MotionStatus::OK) return vs;
    if (cont_exec_.Init(pkg_.safety, traj, last_q_, speed_override_) != robotcore::rt::TrackerStatus::OK) return MotionStatus::PLAN_FAILED;
    if (rt_cycle_) rt_cycle_->ResetSeamState();
    tracker_.Reset(); tracker_n_.Reset(); multi_exec_->Reset(); multi_mode_ = 0; using_cont_exec_ = true; active_corr_id_ = correlation_id;
    state_ = RunnerState::TRAJECTORY_ACTIVE; return MotionStatus::OK;
}
MotionStatus MotionSimRunner::StartMultiAxisDiscreteTrajectory(const planning::MultiAxisStepTrajectory& traj, const std::string& correlation_id) {
    if (!configured_ || state_ == RunnerState::FAULT_LATCHED || state_ != RunnerState::IDLE) return !configured_ ? MotionStatus::UNCONFIGURED : (state_ == RunnerState::FAULT_LATCHED ? MotionStatus::FAULT_LATCHED : MotionStatus::BUSY);
    if (!CheckModeMotionPermitted()) return MotionStatus::MODE_FORBIDDEN;
    if (const MotionStatus ms = multi_exec_->Init(pkg_, traj, last_q11_, RequiresT1SpeedCap(mode_), speed_override_); ms != MotionStatus::OK) return ms;
    ClearActiveSeamOffset(); if (rt_cycle_) rt_cycle_->ResetSeamState();
    tracker_.Reset(); tracker_n_.Reset(); cont_exec_.Reset(); burst_tracker_ = nullptr; using_cont_exec_ = false; multi_mode_ = 2; active_corr_id_ = correlation_id;
    state_ = RunnerState::TRAJECTORY_ACTIVE; return MotionStatus::OK;
}
MotionStatus MotionSimRunner::StartBurstStepTracking(exec::BurstStepTrackerN& tracker, const std::string& correlation_id) {
    if (!configured_ || state_ == RunnerState::FAULT_LATCHED || state_ != RunnerState::IDLE) return !configured_ ? MotionStatus::UNCONFIGURED : (state_ == RunnerState::FAULT_LATCHED ? MotionStatus::FAULT_LATCHED : MotionStatus::BUSY);
    if (!CheckModeMotionPermitted()) return MotionStatus::MODE_FORBIDDEN;
    if (!tracker.IsInitialized() || tracker.WindowCount() == 0u || MaxDiffN(last_q11_, tracker.StartJoints(), pkg_.safety.num_joints) > 1.0e-3) return MotionStatus::INVALID_ARGUMENT;
    if (RequiresT1SpeedCap(mode_) && !tracker.IsT1Compatible()) return MotionStatus::MODE_FORBIDDEN;
    ClearActiveSeamOffset(); if (rt_cycle_) rt_cycle_->ResetSeamState();
    tracker_.Reset(); tracker_n_.Reset(); cont_exec_.Reset(); multi_exec_->Reset(); burst_tracker_ = &tracker; using_cont_exec_ = false; multi_mode_ = 3; active_corr_id_ = correlation_id;
    state_ = RunnerState::TRAJECTORY_ACTIVE; return MotionStatus::OK;
}
MotionStatus MotionSimRunner::StartVlaStream(exec::VlaServoStreamEngine& engine, const std::string& correlation_id) {
    if (!configured_ || state_ == RunnerState::FAULT_LATCHED || state_ != RunnerState::IDLE) return !configured_ ? MotionStatus::UNCONFIGURED : (state_ == RunnerState::FAULT_LATCHED ? MotionStatus::FAULT_LATCHED : MotionStatus::BUSY);
    if (!AllowsVlaActiveStream(mode_, interlocks_) || interlock_trip_) return MotionStatus::MODE_FORBIDDEN;
    if (!rt_cycle_ || !engine.AttachToRtCycle(*rt_cycle_, sim_now_ns_, last_q11_)) return MotionStatus::INVALID_ARGUMENT;
    ClearActiveSeamOffset(); rt_cycle_->ResetSeamState(); tracker_.Reset(); tracker_n_.Reset(); cont_exec_.Reset(); multi_exec_->Reset(); burst_tracker_ = nullptr;
    vla_engine_ = &engine; engine.SetDetachCallback(&DetachVlaThunk, this); using_cont_exec_ = false; multi_mode_ = 4; active_corr_id_ = correlation_id; state_ = RunnerState::TRAJECTORY_ACTIVE; return MotionStatus::OK; }
void MotionSimRunner::DetachVlaStream(const exec::VlaServoStreamEngine* e) noexcept { if (vla_engine_ == e && e != nullptr) { DetachVlaRestoreRtV1(rt_cycle_.get(), vla_engine_, true); if (multi_mode_ == 4) { multi_mode_ = 0; if (state_ != RunnerState::IDLE) { state_ = RunnerState::FAULT_LATCHED; is_homed_ = false; interlocks_.deadman_held = false; interlocks_.aut_ext_motion_permitted = false; interlock_trip_ = false; } } } }
MotionStatus MotionSimRunner::RefreshJogKeepalive() noexcept {
    if (!configured_ || state_ == RunnerState::FAULT_LATCHED) return !configured_ ? MotionStatus::UNCONFIGURED : MotionStatus::FAULT_LATCHED;
    if (mode_ == OperationMode::MANUAL_T2 && !CheckModeMotionPermitted()) return MotionStatus::MODE_FORBIDDEN;
    last_jog_keepalive_ns_ = sim_now_ns_; return MotionStatus::OK;
}
MotionStatus MotionSimRunner::SetActiveSeamOffset(bool enabled, const std::array<float, 6>& off) noexcept {
    if (!configured_ || state_ == RunnerState::FAULT_LATCHED) return !configured_ ? MotionStatus::UNCONFIGURED : MotionStatus::FAULT_LATCHED;
    if (!enabled) { ClearActiveSeamOffset(); return MotionStatus::OK; }
    if (!pkg_.safety.allow_seam_offset || pkg_.safety.num_external_axes != 0) return MotionStatus::INVALID_CONFIG;
    for (int k = 0; k < 6; ++k) {
        const float v = off[static_cast<std::size_t>(k)];
        const double lim = (k < 3) ? robotcore::rt::kMaxRtSeamPosOffsetMm : robotcore::rt::kMaxRtSeamOriOffsetRad;
        if (!std::isfinite(v) || std::fabs(static_cast<double>(v)) > lim) return MotionStatus::INVALID_ARGUMENT;
    }
    if (!AllowsLiveWeldArc(mode_) || !IsModeMotionPermitted()) return MotionStatus::MODE_FORBIDDEN;
    seam_req_offset_ = off; seam_req_enabled_ = true; return MotionStatus::OK;
}
void MotionSimRunner::ClearActiveSeamOffset() noexcept { seam_req_enabled_ = false; seam_req_offset_.fill(0.0f); }
robotcore::rt::RtSeamStatePod MotionSimRunner::ActiveSeamState() const noexcept { return (configured_ && rt_cycle_) ? rt_cycle_->GetSeamState() : robotcore::rt::RtSeamStatePod{}; }

MotionStatus MotionSimRunner::RequestHoldStop(const std::string& reason) {
    if (!configured_ || state_ == RunnerState::FAULT_LATCHED) return !configured_ ? MotionStatus::UNCONFIGURED : MotionStatus::FAULT_LATCHED;
    ClearActiveSeamOffset();
    if (state_ == RunnerState::IDLE) { if (rt_cycle_) rt_cycle_->ResetSeamState(); return MotionStatus::OK; }
    if (state_ == RunnerState::HOMING) is_homed_ = false;
    if (multi_mode_ == 4 && vla_engine_ != nullptr) { vla_engine_->RequestStop2(reason.c_str()); state_ = RunnerState::STOPPING_HOLD; return LogOpIfOpen(logger_, "hold_stop", "stop", reason, active_corr_id_, -1, 0.0); }
    tracker_.Reset(); tracker_n_.Reset(); cont_exec_.Reset(); multi_exec_->Reset(); burst_tracker_ = nullptr; multi_mode_ = 0; using_cont_exec_ = false;
    state_ = RunnerState::STOPPING_HOLD; return LogOpIfOpen(logger_, "hold_stop", "stop", reason, active_corr_id_, -1, 0.0);
}
MotionStatus MotionSimRunner::StepCycle() {
    if (!configured_ || state_ == RunnerState::FAULT_LATCHED) return !configured_ ? MotionStatus::UNCONFIGURED : MotionStatus::FAULT_LATCHED;
    sim_now_ns_ += pkg_.safety.cycle_ns;
    bool watchdog_log_err = false;
    const bool t2_exp = IsT2KeepaliveExpired(); if (t2_exp) interlocks_.deadman_held = false;
    const bool jog_tmo = (state_ == RunnerState::JOGGING && sim_now_ns_ > last_jog_keepalive_ns_ && (sim_now_ns_ - last_jog_keepalive_ns_) > jog_watchdog_ns_);
    const bool t2_tmo = (state_ == RunnerState::TRAJECTORY_ACTIVE && t2_exp);
    const bool il_lost = (state_ == RunnerState::TRAJECTORY_ACTIVE && !IsModeMotionPermitted());
    if (jog_tmo || t2_tmo || il_lost) {
        if (t2_tmo || il_lost) interlock_trip_ = true;
        ClearActiveSeamOffset();
        if (multi_mode_ == 4 && vla_engine_ != nullptr) vla_engine_->RequestStop2("interlock_lost");
        else { tracker_.Reset(); tracker_n_.Reset(); cont_exec_.Reset(); multi_exec_->Reset(); burst_tracker_ = nullptr; multi_mode_ = 0; using_cont_exec_ = false; }
        state_ = RunnerState::STOPPING_HOLD;
        watchdog_log_err = (LogOpIfOpen(logger_, jog_tmo ? "jog_watchdog_hold" : (t2_tmo ? "t2_deadman_hold" : "cell_interlock_hold"), "auto_hold", jog_tmo ? "keepalive_timeout" : (t2_tmo ? "t2_keepalive_timeout" : "mode_interlock_lost"), active_corr_id_, -1, 0.0) != MotionStatus::OK);
    }

    const int nj = pkg_.safety.num_joints; const RtFeedbackV1 fb = fb_port_.ReadFeedback(sim_now_ns_);
    const auto seam_st = rt_cycle_->GetSeamState();
    RtCommandV1 cmd{}; cmd.header = {RT_MAGIC_V1, RT_ABI_VERSION_V1, static_cast<uint32_t>(sizeof(cmd)), 0};
    const uint32_t seq = ++cmd_seq_; cmd.seq = seq; cmd.ts_ns = sim_now_ns_; cmd.override_pct = 1.0f;
    bool tracker_finished = false;

    if (multi_mode_ == 4 && vla_engine_ != nullptr && (state_ == RunnerState::TRAJECTORY_ACTIVE || state_ == RunnerState::STOPPING_HOLD)) { vla_engine_->Step1ms(fb, sim_now_ns_, seq, cmd, tracker_finished); if (vla_engine_->Phase() == exec::VlaStreamPhase::STOPPING_STOP2) state_ = RunnerState::STOPPING_HOLD; } else if (state_ == RunnerState::STOPPING_HOLD) {
        double alpha = 0.0; const double dt = auto_limits_n_.dt_s, dec_r = seam_st.active ? 0.65 : kHoldDecelRatio;
        bool total_fast = false;
        std::array<double, 11> q_nom{}, qd_nom{};
        if (ValidFeedbackHeader(fb) && (fb.status_flags & (RT_STATUS_ESTOP | RT_STATUS_FAULT)) == 0u) {
            for (int i = 0; i < nj; ++i) {
                const auto u = static_cast<std::size_t>(i);
                q_nom[u] = fb.q[i] - (seam_st.active ? seam_st.ActiveArmDq(u) : 0.0);
                qd_nom[u] = fb.qd[i] - (seam_st.active ? ((i < 6) ? seam_st.active_dqd_rad_s[u] : (i == 6 ? seam_st.active_dqd_j7_s : 0.0)) : 0.0);
                const double dv = dec_r * pkg_.safety.qdd_max[u] * dt, vn_abs = std::fabs(qd_nom[u]);
                if (vn_abs > dv && vn_abs > 0.0) alpha = std::max(alpha, (vn_abs - dv) / vn_abs);
                if (std::fabs(fb.qd[i]) > kHoldDecelRatio * pkg_.safety.qdd_max[u] * dt) total_fast = true;
            }
        }
        if (alpha > 0.0 || (seam_st.active && total_fast)) {
            cmd.opcode = RT_OP_SETPOINT;
            for (int i = 0; i < nj; ++i) { const auto u = static_cast<std::size_t>(i); cmd.qd[i] = alpha * qd_nom[u]; cmd.q[i] = q_nom[u] + cmd.qd[i] * dt; }
        } else cmd.opcode = RT_OP_HOLD;
    } else if (state_ == RunnerState::JOGGING || state_ == RunnerState::TRAJECTORY_ACTIVE || state_ == RunnerState::HOMING) {
        if (ValidFeedbackHeader(fb) && (fb.status_flags & (RT_STATUS_ESTOP | RT_STATUS_FAULT)) == 0u && fb.safety.verdict == RT_VERDICT_ACCEPT) {
            if (multi_mode_ != 0) {
                std::array<double, 11> fb_q{}, fb_qd{};
                const bool sub_seam = ((multi_mode_ == 1 || multi_mode_ == 3) && state_ == RunnerState::TRAJECTORY_ACTIVE && pkg_.safety.allow_seam_offset && seam_st.active);
                for (std::size_t i = 0; i < 11u; ++i) {
                    fb_q[i] = fb.q[i] - (sub_seam ? seam_st.ActiveArmDq(i) : 0.0);
                    fb_qd[i] = fb.qd[i] - (sub_seam ? ((i < 6u) ? seam_st.active_dqd_rad_s[i] : (i == 6u ? seam_st.active_dqd_j7_s : 0.0)) : 0.0);
                }
                robotcore::rt::TrackerStepOutputN sn{};
                const auto tst = (multi_mode_ == 3) ? (burst_tracker_ ? burst_tracker_->Step(fb_q, fb_qd, speed_override_, sn) : robotcore::rt::TrackerStatus::NOT_INITIALIZED)
                                                    : ((multi_mode_ == 2) ? multi_exec_->Step(fb_q, fb_qd, speed_override_, sn) : tracker_n_.Step(fb_q, fb_qd, speed_override_, sn));
                if (tst != robotcore::rt::TrackerStatus::OK || robotcore::rt::BuildTrackedCommandN(sn, seq, sim_now_ns_, cmd) != robotcore::rt::TrackerStatus::OK) cmd.opcode = RT_OP_NONE;
                else {
                    tracker_finished = sn.finished;
                    if (tracker_finished) ClearActiveSeamOffset();
                    else if ((multi_mode_ == 1 || multi_mode_ == 3) && state_ == RunnerState::TRAJECTORY_ACTIVE && AllowsLiveWeldArc(mode_) && pkg_.safety.allow_seam_offset && seam_req_enabled_ && cmd.opcode == RT_OP_SETPOINT) {
                        cmd.seam_offset_enabled = 1u; for (std::size_t i = 0; i < 6u; ++i) cmd.seam_offset[i] = seam_req_offset_[i];
                    }
                }
            } else {
                std::array<double, 6> fb_q{}, fb_qd{};
                const bool sub_seam = (state_ == RunnerState::TRAJECTORY_ACTIVE && pkg_.safety.allow_seam_offset && seam_st.active);
                for (std::size_t i = 0; i < 6; ++i) { fb_q[i] = fb.q[i] - (sub_seam ? seam_st.active_dq_rad[i] : 0.0); fb_qd[i] = fb.qd[i] - (sub_seam ? seam_st.active_dqd_rad_s[i] : 0.0); }
                robotcore::rt::TrackerStepOutput step_out{}; const auto tst = using_cont_exec_ ? cont_exec_.Step(fb_q, fb_qd, speed_override_, step_out) : tracker_.Step(fb_q, fb_qd, speed_override_, step_out);
                if (tst != robotcore::rt::TrackerStatus::OK || robotcore::rt::BuildTrackedCommand(step_out, seq, sim_now_ns_, cmd) != robotcore::rt::TrackerStatus::OK) cmd.opcode = RT_OP_NONE;
                else {
                    tracker_finished = step_out.finished;
                    if (tracker_finished) ClearActiveSeamOffset();
                    else if (state_ == RunnerState::TRAJECTORY_ACTIVE && AllowsLiveWeldArc(mode_) && pkg_.safety.allow_seam_offset && seam_req_enabled_ && cmd.opcode == RT_OP_SETPOINT) {
                        cmd.seam_offset_enabled = 1u; for (std::size_t i = 0; i < 6u; ++i) cmd.seam_offset[i] = seam_req_offset_[i];
                    }
                }
            }
        } else cmd.opcode = RT_OP_HOLD;
    } else { cmd.opcode = RT_OP_SETPOINT; for (int i = 0; i < nj; ++i) { cmd.q[i] = last_q11_[static_cast<std::size_t>(i)]; cmd.qd[i] = 0.0; } }
    const auto prep = rt_cycle_->Prepare(cmd, fb, sim_now_ns_); fb_port_.ApplyPreparedCommand(prep, sim_now_ns_); if (multi_mode_ == 4 && vla_engine_ != nullptr) vla_engine_->OnPostPrepare(prep, *rt_cycle_);
    if (!prep.publish || (prep.safety.verdict != RT_VERDICT_ACCEPT && !(multi_mode_ == 4 && prep.safety.verdict == RT_VERDICT_CLAMP && prep.command.opcode == RT_OP_SETPOINT))) {
        last_violation_ = (prep.safety.violation_code != RT_V_NONE) ? prep.safety.violation_code : RT_V_INVALID_INPUT;
        ClearActiveSeamOffset(); rt_cycle_->ResetSeamState(); DetachVlaRestoreRtV1(rt_cycle_.get(), vla_engine_, true); interlocks_.deadman_held = false; interlocks_.aut_ext_motion_permitted = false; interlock_trip_ = false; state_ = RunnerState::FAULT_LATCHED; is_homed_ = false; tracker_.Reset(); tracker_n_.Reset(); cont_exec_.Reset(); multi_exec_->Reset(); burst_tracker_ = nullptr; multi_mode_ = 0; using_cont_exec_ = false;
        if (AllFinite11(fb.q)) { last_q11_.fill(0.0); for (int i = 0; i < nj; ++i) last_q11_[static_cast<std::size_t>(i)] = fb.q[i]; for (std::size_t i = 0; i < 6; ++i) last_q_[i] = fb.q[i]; }
        if (prep.publish && AllFinite11(prep.command.q)) { last_cmd_q11_.fill(0.0); for (int i = 0; i < nj; ++i) last_cmd_q11_[static_cast<std::size_t>(i)] = prep.command.q[i]; } last_qd_.fill(0.0); last_qd11_.fill(0.0); const char* sev = (last_violation_ == RT_V_ESTOP || last_violation_ == RT_V_SERVO_FAULT) ? "CRITICAL" : "ERROR";
        return (RecordSafetyViolation(logger_, last_violation_, sev, prep.publish ? "HOLD" : "REJECT", active_corr_id_) == MotionStatus::OK) ? MotionStatus::SAFETY_REJECTED : MotionStatus::LOG_ERROR;
    }
    last_q11_.fill(0.0); last_qd11_.fill(0.0); last_cmd_q11_.fill(0.0); for (int i = 0; i < nj; ++i) { last_q11_[static_cast<std::size_t>(i)] = last_cmd_q11_[static_cast<std::size_t>(i)] = prep.command.q[i]; last_qd11_[static_cast<std::size_t>(i)] = prep.command.qd[i]; }
    for (std::size_t i = 0; i < 6; ++i) { last_q_[i] = prep.command.q[i]; last_qd_[i] = prep.command.qd[i]; }
    const bool vla_clamp = (multi_mode_ == 4 && prep.safety.verdict == RT_VERDICT_CLAMP && prep.command.opcode == RT_OP_SETPOINT); last_violation_ = vla_clamp ? ((prep.safety.violation_code != RT_V_NONE) ? prep.safety.violation_code : RT_V_INVALID_INPUT) : RT_V_NONE;
    if (watchdog_log_err || (vla_clamp && RecordSafetyViolation(logger_, last_violation_, "WARNING", "CLAMP", active_corr_id_) != MotionStatus::OK)) { ClearActiveSeamOffset(); rt_cycle_->ResetSeamState(); DetachVlaRestoreRtV1(rt_cycle_.get(), vla_engine_, true); interlocks_.deadman_held = false; interlocks_.aut_ext_motion_permitted = false; interlock_trip_ = false; state_ = RunnerState::FAULT_LATCHED; is_homed_ = false; tracker_.Reset(); tracker_n_.Reset(); cont_exec_.Reset(); multi_exec_->Reset(); burst_tracker_ = nullptr; multi_mode_ = 0; using_cont_exec_ = false; return MotionStatus::LOG_ERROR; }
    const bool settled = (MaxAbs6(last_qd_) <= kZeroVelTol && MaxAbsN(last_qd11_, nj) <= kZeroVelTol);
    const bool seam_done = (state_ != RunnerState::TRAJECTORY_ACTIVE) || !rt_cycle_->GetSeamState().active;
    if (((state_ == RunnerState::JOGGING || state_ == RunnerState::TRAJECTORY_ACTIVE || state_ == RunnerState::HOMING) && tracker_finished && settled && seam_done) || (state_ == RunnerState::STOPPING_HOLD && settled && (multi_mode_ != 4 || tracker_finished))) {
        if (state_ == RunnerState::HOMING && MaxDiff6(last_q_, home_q_) <= kStartMatchTol && MaxDiffN(last_q11_, home_q11_, nj) <= kStartMatchTol) {
            is_homed_ = true;
            if (LogOpIfOpen(logger_, "operator_intervention", "homing_completed", "", active_corr_id_, -1, 0.0) != MotionStatus::OK) { rt_cycle_->ResetSeamState(); interlocks_.deadman_held = false; interlocks_.aut_ext_motion_permitted = false; interlock_trip_ = false; state_ = RunnerState::FAULT_LATCHED; is_homed_ = false; return MotionStatus::LOG_ERROR; }
        }
        ClearActiveSeamOffset(); rt_cycle_->ResetSeamState(); DetachVlaRestoreRtV1(rt_cycle_.get(), vla_engine_, false); interlock_trip_ = false; state_ = RunnerState::IDLE; tracker_.Reset(); tracker_n_.Reset(); cont_exec_.Reset(); multi_exec_->Reset(); burst_tracker_ = nullptr; multi_mode_ = 0; using_cont_exec_ = false; active_corr_id_.clear();
    }
    return MotionStatus::OK;
}
MotionStatus MotionSimRunner::RunUntilSettled(uint64_t max_cycles) {
    if (!configured_ || state_ == RunnerState::FAULT_LATCHED) return !configured_ ? MotionStatus::UNCONFIGURED : MotionStatus::FAULT_LATCHED;
    for (uint64_t c = 0; c < max_cycles && state_ != RunnerState::IDLE; ++c) if (const MotionStatus st = StepCycle(); st != MotionStatus::OK) return st;
    return (state_ == RunnerState::IDLE) ? MotionStatus::OK : MotionStatus::BUSY;
}
MotionStatus MotionSimRunner::ResetFaultWhenHardwareSafe() {
    if (!configured_) return MotionStatus::UNCONFIGURED;
    if (state_ != RunnerState::FAULT_LATCHED) return (state_ == RunnerState::IDLE) ? MotionStatus::OK : MotionStatus::BUSY;
    sim_now_ns_ += pkg_.safety.cycle_ns;
    const bool hw_ok = fb_port_.TryResetHardwareFaultWhenSafe(); const RtFeedbackV1 fb = fb_port_.ReadFeedback(sim_now_ns_);
    if (!hw_ok || !ValidFeedbackHeader(fb) || (fb.status_flags & (RT_STATUS_ESTOP | RT_STATUS_FAULT | RT_STATUS_RUNNING)) != 0u || MaxAbs11(fb.qd) > kZeroVelTol) return MotionStatus::FAULT_LATCHED;
    RtCommandV1 hold{}; hold.header = {RT_MAGIC_V1, RT_ABI_VERSION_V1, static_cast<uint32_t>(sizeof(hold)), 0};
    hold.seq = ++cmd_seq_; hold.ts_ns = sim_now_ns_; hold.opcode = RT_OP_HOLD; hold.override_pct = 1.0f;
    const auto prep = rt_cycle_->Prepare(hold, fb, sim_now_ns_); fb_port_.ApplyPreparedCommand(prep, sim_now_ns_);
    if (!prep.publish || prep.safety.verdict != RT_VERDICT_ACCEPT) {
        last_violation_ = (prep.safety.violation_code != RT_V_NONE) ? prep.safety.violation_code : RT_V_INVALID_INPUT;
        return (RecordSafetyViolation(logger_, last_violation_, "ERROR", prep.publish ? "HOLD" : "REJECT", "fault_reset") == MotionStatus::OK) ? MotionStatus::FAULT_LATCHED : MotionStatus::LOG_ERROR;
    }
    last_q11_.fill(0.0); last_qd11_.fill(0.0); last_cmd_q11_.fill(0.0); for (int i = 0; i < pkg_.safety.num_joints; ++i) { last_q11_[static_cast<std::size_t>(i)] = last_cmd_q11_[static_cast<std::size_t>(i)] = prep.command.q[i]; last_qd11_[static_cast<std::size_t>(i)] = prep.command.qd[i]; }
    for (std::size_t i = 0; i < 6; ++i) { last_q_[i] = prep.command.q[i]; last_qd_[i] = prep.command.qd[i]; }
    if (MaxAbsN(last_qd11_, pkg_.safety.num_joints) > kZeroVelTol) return MotionStatus::FAULT_LATCHED;
    ClearActiveSeamOffset(); if (rt_cycle_) rt_cycle_->ResetSeamState(); DetachVlaRestoreRtV1(rt_cycle_.get(), vla_engine_, false); interlocks_.deadman_held = false; interlocks_.aut_ext_motion_permitted = false; interlock_trip_ = false;
    state_ = RunnerState::IDLE; last_violation_ = RT_V_NONE; is_homed_ = false; tracker_.Reset(); tracker_n_.Reset(); cont_exec_.Reset(); multi_exec_->Reset(); burst_tracker_ = nullptr; multi_mode_ = 0; using_cont_exec_ = false; active_corr_id_.clear(); return MotionStatus::OK;
}

}  // namespace robotcontroller::jobs

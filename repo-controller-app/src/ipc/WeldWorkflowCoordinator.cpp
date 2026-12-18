#include "robotcontroller/ipc/WeldWorkflowCoordinator.hpp"
#include "robotcontroller/exec/HybridBurstOrchestrator.hpp"
#include "robotcontroller/planning/NdofCellSupport.hpp"
#include "robotcontroller/planning/ToolCatalogRegistry.hpp"
#include "robotcontroller/planning/WeldPathConfigPlanner.hpp"
#include <robotcore/safety/SafetyShield.hpp>
#include <algorithm>
#include <cmath>
#include <fstream>

namespace robotcontroller::ipc {
namespace {
constexpr std::uintmax_t kMaxImportBytes = 1048576ULL;
bool IsActiveJob(jobs::JobState s) noexcept {
    return s == jobs::JobState::RUNNING || s == jobs::JobState::PAUSING || s == jobs::JobState::PAUSED || s == jobs::JobState::STOPPING;
}
bool ReqStr(const nlohmann::json& j, const char* k, std::string& out) {
    const auto it = j.find(k); return it != j.end() && it->is_string() && (out = it->get<std::string>(), true);
}
bool ReqFinite(const nlohmann::json& j, const char* k, double& out) noexcept {
    const auto it = j.find(k); return it != j.end() && it->is_number() && (out = it->get<double>(), std::isfinite(out));
}
bool OptFinite(const nlohmann::json& j, const char* k, double def, double& out) noexcept {
    return (j.find(k) == j.end()) ? (out = def, true) : ReqFinite(j, k, out);
}
bool OptBool(const nlohmann::json& j, const char* k, bool def, bool& out) noexcept {
    const auto it = j.find(k); return (it == j.end()) ? (out = def, true) : (it->is_boolean() && (out = it->get<bool>(), true));
}
bool OptU53(const nlohmann::json& j, const char* k, uint64_t& out) noexcept {
    const auto it = j.find(k); if (it == j.end()) return (out = 0ULL, true);
    if (!it->is_number_integer()) return false;
    if (it->is_number_unsigned()) return (out = it->get<uint64_t>()) <= 9007199254740991ULL;
    const int64_t v = it->get<int64_t>(); return v >= 0 && static_cast<uint64_t>(v) <= 9007199254740991ULL && (out = static_cast<uint64_t>(v), true);
}
IpcErrorCode MapStageStoreErr(StageStoreStatus s, const std::string& det) noexcept {
    if (s == StageStoreStatus::STALE_CELL_BINDING || s == StageStoreStatus::PREPARED_STAGE_NOT_FOUND ||
        s == StageStoreStatus::PREPARED_STAGE_EXPIRED || s == StageStoreStatus::PREPARED_STAGE_DIGEST_MISMATCH ||
        s == StageStoreStatus::CROSS_OLP_CONFLICT || s == StageStoreStatus::START_CANCELLED) return IpcErrorCode::PREFLIGHT_STALE;
    if (s == StageStoreStatus::ARTIFACT_VERIFICATION_FAILED) return IpcErrorCode::PREFLIGHT_FAILED;
    if (s == StageStoreStatus::BUSY || s == StageStoreStatus::IN_PROGRESS) return IpcErrorCode::BUSY;
    if (s == StageStoreStatus::MASTERSHIP_HELD) return IpcErrorCode::CONTROL_AUTHORITY_DENIED;
    if (s == StageStoreStatus::NOT_FOUND) return IpcErrorCode::NOT_READY;
    if (s == StageStoreStatus::IO_ERROR || s == StageStoreStatus::CORRUPT_JOURNAL || s == StageStoreStatus::NOT_RECOVERED) return IpcErrorCode::IO_ERROR;
    std::string low = det;
    for (char& c : low) if (c >= 'A' && c <= 'Z') c = static_cast<char>(c + 32);
    if (low.find("mode_forbidden") != std::string::npos) return IpcErrorCode::MODE_FORBIDDEN;
    if (low.find("invalid_embedded_weave") != std::string::npos || low.find("invalid weave_ownership") != std::string::npos ||
        low.find("invalid trajectory_contains_weave") != std::string::npos) return IpcErrorCode::INVALID_PAYLOAD;
    if (low.find("preflight_failed") != std::string::npos || low.find("tool_mismatch") != std::string::npos ||
        low.find("robot_mismatch") != std::string::npos || low.find("unsupported_frame") != std::string::npos ||
        low.find("unsupported_version") != std::string::npos || low.find("unsupported ") != std::string::npos ||
        low.find("ik") != std::string::npos || low.find("mismatch") != std::string::npos ||
        low.find("safety") != std::string::npos || low.find("weave") != std::string::npos ||
        low.find("review_status") != std::string::npos) return IpcErrorCode::PREFLIGHT_FAILED;
    return IpcErrorCode::INVALID_PAYLOAD;
}
template <std::size_t N>
bool ReqFiniteArr(const nlohmann::json& j, const char* k, std::array<double, N>& out) noexcept {
    const auto it = j.find(k); if (it == j.end() || !it->is_array() || it->size() != N) return false;
    for (std::size_t i = 0; i < N; ++i) { if (!(*it)[i].is_number() || !std::isfinite((*it)[i].get<double>())) return false; out[i] = (*it)[i].get<double>(); }
    return true;
}
bool ParseWeavePatternStr(const std::string& s, welding::WeavePattern& out) noexcept {
    static const char* const k[] = {"NONE", "TRIANGULAR", "SINUSOIDAL", "LINEAR", "CIRCULAR", "FIGURE8", "CRESCENT"};
    for (std::size_t i = 0; i < 7u; ++i) if (s == k[i]) { out = static_cast<welding::WeavePattern>(i); return true; }
    return false;
}
bool ParseCartPose(const nlohmann::json& j, robotcore::trajectory::CartesianPose& out) noexcept {
    robotcore::kinematics::FkTransform tf{};
    return j.is_object() && ReqFiniteArr<3>(j, "pos_mm", out.xyz_mm) && ReqFiniteArr<4>(j, "quat_wxyz", out.quat_wxyz) &&
           std::hypot(out.xyz_mm[0], std::hypot(out.xyz_mm[1], out.xyz_mm[2])) <= 1.0e5 &&
           robotcore::kinematics::PoseToFkTransform(out.xyz_mm[0], out.xyz_mm[1], out.xyz_mm[2], out.quat_wxyz[0], out.quat_wxyz[1], out.quat_wxyz[2], out.quat_wxyz[3], tf);
}
bool BuildPtpDiscreteSeg(const robotcore::safety::SafetyConfig& sc, const robotcore::trajectory::JointMotionLimits6& lim,
                         const std::array<double, 6>& q0, const std::array<double, 6>& q1, bool is_t1, jobs::DiscreteStepTrajectory& out) {
    out = {{}, {}, q0, sc.cycle_ns, is_t1, true};
    double md = 0.0; for (std::size_t j = 0; j < 6; ++j) md = std::max(md, std::fabs(q1[j] - q0[j]));
    if (md <= 1e-9) { out.q_steps.push_back(q0); out.qd_steps.push_back({}); return true; }
    robotcore::trajectory::JointPtp6Plan pl{};
    if (robotcore::trajectory::PlanJointPtp6(lim, {q0, q1, is_t1 ? 0.25 : 0.80}, pl) != robotcore::trajectory::Ptp6PlanStatus::OK) return false;
    const double dt_s = static_cast<double>(sc.cycle_ns) * 1.0e-9; auto qp = q0;
    for (uint64_t s = 1; s <= pl.num_steps; ++s) {
        robotcore::trajectory::JointPtp6Sample smp{};
        if (robotcore::trajectory::SampleJointPtp6(pl, std::min(pl.total_duration, static_cast<double>(s) * dt_s), smp) != robotcore::trajectory::SampleStatus::OK) return false;
        std::array<double, 6> qd{}; for (std::size_t j = 0; j < 6; ++j) qd[j] = (smp.q[j] - qp[j]) / dt_s;
        out.q_steps.push_back(smp.q); out.qd_steps.push_back(qd); qp = smp.q;
    }
    std::array<double, 6> fqd{}; for (std::size_t j = 0; j < 6; ++j) fqd[j] = (q1[j] - qp[j]) / dt_s;
    out.q_steps.push_back(q1); out.qd_steps.push_back(fqd); out.q_steps.push_back(q1); out.qd_steps.push_back({}); return true;
}
void AppendZeroVelSettleTail(const robotcore::safety::SafetyConfig& sc, jobs::DiscreteStepTrajectory& seg) {
    if (seg.q_steps.empty() || seg.qd_steps.empty()) return;
    const double dt_s = static_cast<double>(sc.cycle_ns) * 1.0e-9; auto q = seg.q_steps.back(), qd = seg.qd_steps.back();
    for (int guard = 0; guard < 64; ++guard) {
        double m = 0.0; for (double v : qd) m = std::max(m, std::fabs(v));
        if (m <= 1.0e-12) break;
        for (std::size_t j = 0; j < 6u; ++j) { const double dv = 0.75 * sc.qdd_max[j] * dt_s; qd[j] = (std::fabs(qd[j]) <= dv) ? 0.0 : (qd[j] - std::copysign(dv, qd[j])); q[j] += qd[j] * dt_s; }
        seg.q_steps.push_back(q); seg.qd_steps.push_back(qd);
    }
}
bool OptDurationNs(const nlohmann::json& j, const char* ms_k, const char* ns_k, uint64_t def_ns, uint64_t& out) noexcept {
    if (j.contains(ms_k) && j.contains(ns_k)) return false;
    if (const auto nit = j.find(ns_k); nit != j.end()) return nit->is_number_unsigned() && (out = nit->get<uint64_t>()) <= 60000000000ULL;
    if (j.find(ms_k) == j.end()) return (out = def_ns, true);
    double ms = 0.0;
    return ReqFinite(j, ms_k, ms) && ms >= 0.0 && ms <= 60000.0 && (out = static_cast<uint64_t>(std::llround(ms * 1000000.0)), true);
}
IpcErrorCode MapWeldErr(welding::WeldStatus s) noexcept {
    if (s == welding::WeldStatus::SAFETY_LIMIT_EXCEEDED) return IpcErrorCode::PREFLIGHT_FAILED;
    if (s == welding::WeldStatus::MODE_FORBIDDEN) return IpcErrorCode::MODE_FORBIDDEN;
    if (s == welding::WeldStatus::FAULT_LATCHED) return IpcErrorCode::FAULT_LATCHED;
    if (s == welding::WeldStatus::BUSY) return IpcErrorCode::BUSY;
    if (s == welding::WeldStatus::NOT_READY) return IpcErrorCode::NOT_READY;
    return (s == welding::WeldStatus::LOG_ERROR) ? IpcErrorCode::LOG_ERROR : IpcErrorCode::INVALID_PAYLOAD;
}
IpcErrorCode MapImportErr(adapters::WeldJobImportStatus s) noexcept {
    if (s == adapters::WeldJobImportStatus::IO_ERROR) return IpcErrorCode::IO_ERROR;
    return (s == adapters::WeldJobImportStatus::UNSUPPORTED_VERSION || s == adapters::WeldJobImportStatus::UNSUPPORTED_FRAME ||
            s == adapters::WeldJobImportStatus::UNSUPPORTED_EXTERNAL_AXES || s == adapters::WeldJobImportStatus::SAFETY_LIMIT_EXCEEDED ||
            s == adapters::WeldJobImportStatus::ROBOT_OR_TOOL_MISMATCH || s == adapters::WeldJobImportStatus::SEAM_NOT_ACCEPTED ||
            s == adapters::WeldJobImportStatus::CONFLICTING_WEAVE_OWNERSHIP)
               ? IpcErrorCode::PREFLIGHT_FAILED : IpcErrorCode::INVALID_PAYLOAD;
}
bool ReadBoundedFileUtf8(const std::filesystem::path& path, std::string& out) {
    std::error_code ec;
    if (path.empty() || !std::filesystem::exists(path, ec) || ec || !std::filesystem::is_regular_file(path, ec) || ec) return false;
    const auto sz = std::filesystem::file_size(path, ec);
    if (ec || sz == 0u || sz > kMaxImportBytes) return false;
    std::ifstream in(path, std::ios::binary);
    if (!in.is_open()) return false;
    out.assign(static_cast<std::size_t>(sz), '\0');
    in.read(out.data(), static_cast<std::streamsize>(sz));
    if (in.gcount() != static_cast<std::streamsize>(sz) || in.bad() || in.peek() != std::char_traits<char>::eof()) return false;
    if (out.size() >= 3u && static_cast<unsigned char>(out[0]) == 0xEFu &&
        static_cast<unsigned char>(out[1]) == 0xBBu && static_cast<unsigned char>(out[2]) == 0xBFu) out.erase(0u, 3u);
    return true;
}
}  // namespace

WeldWorkflowCoordinator::WeldWorkflowCoordinator(jobs::MotionSimRunner& runner, jobs::JobManager& jobs, welding::IWeldProcessPort& weld_port,
                                                 IpcWorkspaceConfig workspace, dataplane::SessionEventLogger* logger)
    : runner_(runner), jobs_(jobs), workspace_(std::move(workspace)), logger_(logger), weld_ctrl_(weld_port),
      stage_store_(workspace_.jobs_dir.empty() ? std::filesystem::path{} : (workspace_.jobs_dir / "stage_tx")) {
    if (logger_ != nullptr && logger_->IsOpen() && !logger_->SessionDir().empty()) d3_logger_ = std::make_unique<dataplane::WeldProcessLogger>(logger_->SessionDir());
}
void WeldWorkflowCoordinator::BindBootIdentity(const std::string& boot_id) noexcept {
    if (boot_id.empty() || bound_boot_id_ == boot_id) return;
    bound_boot_id_ = boot_id; cell_tokens_.controller_boot_id = boot_id;
    if (!workspace_.jobs_dir.empty()) (void)stage_store_.Recover(boot_id);
}
void WeldWorkflowCoordinator::SyncDispatcherContext(const CellBindingTokens& tokens, uint64_t now_mono_ns) noexcept {
    if (!tokens.controller_boot_id.empty() && bound_boot_id_ != tokens.controller_boot_id) BindBootIdentity(tokens.controller_boot_id);
    cell_tokens_ = tokens; mono_now_ns_ = now_mono_ns;
}
void WeldWorkflowCoordinator::InvalidateTransactionalStage(const char* reason) noexcept {
    stage_store_.InvalidateOnCellOrConfigChange(reason);
    if (has_transactional_stage_) ClearImportedJob(runner_.State() == jobs::RunnerState::IDLE && !IsActiveJob(jobs_.State()));
}
uint64_t WeldWorkflowCoordinator::AdvanceWeldClockNs(uint64_t delta_ns) noexcept {
    return (weld_clock_ns_ = std::max(weld_clock_ns_ + std::max<uint64_t>(1ULL, delta_ns), runner_.CurrentTimeNs()));
}
welding::WeldMotionContext WeldWorkflowCoordinator::CurrentMotionContext(bool dry_run) const noexcept {
    const auto io = runner_.ReadIoState();
    return {runner_.Mode(), runner_.State(), runner_.SpeedOverride(), io.estop_active, io.drive_fault_active || io.drive_fault_pin_active || io.drive_fault_latched, dry_run};
}
bool WeldWorkflowCoordinator::IsJobSegmentWeld(std::size_t current_segment) const noexcept {
    return has_imported_job_ && current_segment > 0u && (current_segment - 1u) < imported_job_.segment_weld_active.size() && imported_job_.segment_weld_active[current_segment - 1u];
}
bool WeldWorkflowCoordinator::IsHoldingMotionForSeamEnd() const noexcept {
    if (!seam_end_dwell_ || runner_.SpeedOverride() <= 0.0 || !runner_.IsModeMotionPermitted()) return false;
    const auto io = runner_.ReadIoState();
    return !io.estop_active && !io.drive_fault_active && !io.drive_fault_pin_active && !io.drive_fault_latched && runner_.State() != jobs::RunnerState::FAULT_LATCHED &&
           (weld_ctrl_.State() == welding::WeldState::CRATER_FILL || weld_ctrl_.State() == welding::WeldState::POSTFLOW);
}
void WeldWorkflowCoordinator::ClearImportedJob(bool reset_job_mgr) noexcept {
    try {
        const bool was_tx = has_transactional_stage_;
        has_imported_job_ = false; has_transactional_stage_ = false; has_continuous_job_ = false; has_cont_scene_ = false;
        active_weld_run_ = false; active_dry_run_ = false; manual_arc_inhibited_ = false; seam_end_dwell_ = false;
        imported_job_ = {}; imported_raw_json_.clear(); cont_job_req_ = {}; cont_scene_ = {}; pub_dirty_ = true;
        stage_store_.InvalidateOnCellOrConfigChange("clear");
        if (reset_job_mgr && runner_.State() == jobs::RunnerState::IDLE &&
            (jobs_.State() == jobs::JobState::PREFLIGHT_OK || (was_tx && !IsActiveJob(jobs_.State())))) jobs_.ClearLoadedJob();
    } catch (...) { d3_log_faulted_ = true; }
}
bool WeldWorkflowCoordinator::AppendD3Now(uint64_t sim_now_ns, bool force, uint64_t log_ts_hint_ns) noexcept {
    try {
        const auto cur_st = weld_ctrl_.State(); const auto& c = weld_ctrl_.LastCommand(); const auto& f = weld_ctrl_.LastFeedback();
        const bool arc_chg = (f.arc_established != last_d3_arc_); last_d3_arc_ = f.arc_established;
        const bool sim_due = (sim_now_ns >= last_d3_sim_ns_) && ((sim_now_ns - last_d3_sim_ns_) >= 10000000ULL);
        if (d3_logger_ == nullptr || (!force && !arc_chg && !((active_weld_run_ || manual_arc_active_ || cur_st != welding::WeldState::IDLE) && sim_due))) return true;
        const uint64_t dt_ns = (last_d3_sim_ns_ == 0ULL || sim_now_ns <= last_d3_sim_ns_) ? 1000000ULL : std::min<uint64_t>(10000000ULL, sim_now_ns - last_d3_sim_ns_);
        const uint64_t raw_mono = (log_ts_hint_ns > 0ULL) ? log_ts_hint_ns : ((logger_ != nullptr) ? logger_->NowNs() : dataplane::DefaultMonotonicNowNs());
        const uint64_t log_ts = std::max(last_d3_mono_ns_, std::max<uint64_t>(1ULL, raw_mono));
        const auto& wv = weld_ctrl_.ActiveWeave();
        if (d3_logger_->AppendRecord({log_ts, c.seq, cur_st, weld_ctrl_.LastFaultCode(), f.arc_established, c.gas_valve_cmd, wv.pattern != welding::WeavePattern::NONE,
                                      c.dry_run_active, c.requested_wire_feed_mm_min, f.measured_wire_feed_mm_min, c.requested_voltage_v, f.measured_voltage_v,
                                      c.requested_current_a, f.measured_current_a, c.requested_travel_speed_mm_s, wv.amplitude_mm}, dt_ns) != dataplane::LogStatus::OK) {
            d3_log_faulted_ = true; return false;
        }
        last_d3_sim_ns_ = sim_now_ns; last_d3_mono_ns_ = log_ts; return true;
    } catch (...) { d3_log_faulted_ = true; return false; }
}
bool WeldWorkflowCoordinator::HandleLatchedWeldFault(const std::string& corr_id, uint64_t sim_now_ns, uint64_t log_ts_hint_ns) noexcept {
    try {
        active_weld_run_ = false; manual_arc_active_ = false; seam_end_dwell_ = false; pub_dirty_ = true;
        const auto jst = jobs_.State();
        if ((IsActiveJob(jst) || jst == jobs::JobState::PREFLIGHT_OK) && jobs_.StopJob("weld_process_fault") == jobs::JobStatus::LOG_ERROR) d3_log_faulted_ = true;
        if (!active_attempt_id_.empty()) {
            stage_store_.RecordExecutionAttemptState(active_attempt_id_, active_stage_rcpt_id_, jobs_.Progress().job_id, jobs::ToString(jobs_.State()), jobs::ToString(runner_.State()), active_op_gen_, true, static_cast<int64_t>(sim_now_ns / 1000000ULL));
            active_attempt_id_.clear();
        }
        const auto fc = weld_ctrl_.LastFaultCode();
        if (logger_ != nullptr && logger_->IsOpen() && fc != welding::WeldFaultCode::NONE &&
            logger_->LogSafetyEvent({0, "ERROR", welding::ToString(fc), "ABORT_ARC_AND_STOP_JOB", "Verify gas/power/torch safety, clear fault source, then acknowledge",
                                     corr_id, static_cast<uint16_t>(1000u + static_cast<unsigned>(fc)), -1, 0.0, 0.0}) != dataplane::LogStatus::OK) d3_log_faulted_ = true;
        (void)AppendD3Now(sim_now_ns, true, log_ts_hint_ns);
        return !d3_log_faulted_;
    } catch (...) { d3_log_faulted_ = true; return false; }
}
void WeldWorkflowCoordinator::ExtinguishArcControlled(bool flush_postflow) noexcept {
    try {
        manual_arc_active_ = false; seam_end_dwell_ = false; if (!active_weld_run_) active_dry_run_ = false;
        const auto prev = weld_ctrl_.State();
        if (prev == welding::WeldState::IDLE || prev == welding::WeldState::FAULT_LATCHED) return;
        uint64_t t = AdvanceWeldClockNs();
        if (prev != welding::WeldState::POSTFLOW) (void)weld_ctrl_.RequestArcStop(t);
        if (weld_ctrl_.State() == welding::WeldState::CRATER_FILL) {
            auto ctx = CurrentMotionContext(false); ctx.mode = jobs::OperationMode::AUTO; ctx.runner_state = jobs::RunnerState::TRAJECTORY_ACTIVE; ctx.speed_override = 1.0;
            t = AdvanceWeldClockNs(weld_ctrl_.ActiveRecipe().crater_fill_ns); (void)weld_ctrl_.StepCycle(t, ctx);
        }
        if (flush_postflow && weld_ctrl_.State() == welding::WeldState::POSTFLOW) {
            auto ctx = CurrentMotionContext(false); ctx.mode = jobs::OperationMode::AUTO; ctx.runner_state = jobs::RunnerState::IDLE; ctx.speed_override = 1.0;
            t = AdvanceWeldClockNs(weld_ctrl_.ActiveRecipe().postflow_ns); (void)weld_ctrl_.StepCycle(t, ctx);
        }
        if (weld_ctrl_.State() == welding::WeldState::FAULT_LATCHED && prev != welding::WeldState::FAULT_LATCHED) (void)HandleLatchedWeldFault("weld-stop", t);
        else (void)AppendD3Now(t, weld_ctrl_.State() != prev);
        pub_dirty_ = true;
    } catch (...) { d3_log_faulted_ = true; }
}
bool WeldWorkflowCoordinator::ConsumePubBroadcastNeeded() noexcept {
    const auto st = weld_ctrl_.State(); const auto fc = weld_ctrl_.LastFaultCode(); const bool arc = weld_ctrl_.LastFeedback().arc_established;
    if (st != last_pub_state_ || fc != last_pub_fault_ || arc != last_pub_arc_) { last_pub_state_ = st; last_pub_fault_ = fc; last_pub_arc_ = arc; pub_dirty_ = true; }
    const bool out = pub_dirty_; pub_dirty_ = false; return out;
}
IpcEnvelope WeldWorkflowCoordinator::BuildWeldStateEnvelope(const std::string& corr_id, int64_t ts_ms) const {
    const auto& cmd = weld_ctrl_.LastCommand(); const auto& fb = weld_ctrl_.LastFeedback(); const auto& wv = weld_ctrl_.ActiveWeave();
    return {"ipc/1.0", "WELD_STATE", corr_id, ts_ms,
            {{"ok", true}, {"configured", runner_.IsConfigured()}, {"recipe_configured", weld_ctrl_.IsRecipeConfigured()},
             {"recipe_id", weld_ctrl_.IsRecipeConfigured() ? weld_ctrl_.ActiveRecipe().recipe_id : ""},
             {"weld_state", welding::ToString(weld_ctrl_.State())}, {"fault_code", welding::ToString(weld_ctrl_.LastFaultCode())},
             {"weave_pattern", welding::ToString(wv.pattern)}, {"weave_amplitude_mm", wv.amplitude_mm}, {"weave_wavelength_mm", wv.wavelength_mm}, {"weave_figure8_ratio", wv.figure8_ratio},
             {"arc_cmd", cmd.arc_enable_cmd}, {"arc_on", fb.arc_established}, {"gas_valve_cmd", cmd.gas_valve_cmd},
             {"gas_pressure_ok", fb.gas_pressure_ok}, {"power_source_fault", fb.power_source_fault}, {"dry_run", weld_ctrl_.IsDryRunActive()},
             {"has_weld_job", has_imported_job_}, {"job_id", has_imported_job_ ? imported_job_.waypoint_job.job_id : ""},
             {"provenance_hash", has_imported_job_ ? imported_job_.provenance.content_hash : ""}, {"last_feedback_ts_ns", fb.ts_ns},
             {"requested", {{"wire_feed_mm_min", cmd.requested_wire_feed_mm_min}, {"voltage_v", cmd.requested_voltage_v}, {"current_a", cmd.requested_current_a}, {"travel_speed_mm_s", cmd.requested_travel_speed_mm_s}}},
             {"measured", {{"wire_feed_mm_min", fb.measured_wire_feed_mm_min}, {"voltage_v", fb.measured_voltage_v}, {"current_a", fb.measured_current_a}}}}};
}
bool WeldWorkflowCoordinator::BuildAndLoadContinuousJob(const nlohmann::json& p, const welding::WeaveConfig& wv, const std::string& cid,
                                                        bool recheck_saved_scene, IpcErrorCode& out_err, std::string& out_det, nlohmann::json* out_ack) {
    const auto& pkg = runner_.Package(); const auto& act_tool = jobs_.ActiveToolSnapshot();
    if (!planning::MatchesCertifiedSafetyTcp(act_tool.tcp_xyz_mm, act_tool.tcp_rpy_rad, pkg.safety)) { out_err = IpcErrorCode::PREFLIGHT_FAILED; out_det = "tool_mismatch"; return false; }
    std::string jid; robotcore::trajectory::CartesianPose s_pose{};
    if (!ReqStr(p, "job_id", jid) || !IsSafeIpcId(jid) || !p.contains("seam_start_pose") || !ParseCartPose(p["seam_start_pose"], s_pose) ||
        !p.contains("segments") || !p["segments"].is_array() || p["segments"].empty() || p["segments"].size() > 64u) {
        out_err = IpcErrorCode::INVALID_PAYLOAD; out_det = "invalid_continuous_weld_args"; return false;
    }
    std::array<double, 3> app_off{0.0, 0.0, 30.0}, ret_off{0.0, 0.0, 30.0};
    if ((p.contains("approach_offset_mm") && !ReqFiniteArr<3>(p, "approach_offset_mm", app_off)) || (p.contains("retract_offset_mm") && !ReqFiniteArr<3>(p, "retract_offset_mm", ret_off)) ||
        std::hypot(app_off[0], std::hypot(app_off[1], app_off[2])) > 500.0 || std::hypot(ret_off[0], std::hypot(ret_off[1], ret_off[2])) > 500.0) {
        out_err = IpcErrorCode::INVALID_PAYLOAD; out_det = "invalid_approach_or_retract_offset"; return false;
    }
    const bool is_t1 = jobs::RequiresT1SpeedCap(runner_.Mode());
    const double def_v = weld_ctrl_.IsRecipeConfigured() ? weld_ctrl_.ActiveRecipe().travel_speed_mm_s : 40.0;
    std::vector<planning::WeldPathSegmentSpec> exp_segs; std::vector<robotcore::trajectory::CartesianPose> sample_poses{s_pose};
    auto cur_p = s_pose;
    for (const auto& item : p["segments"]) {
        std::string ks; planning::WeldPathSegmentSpec sp{};
        if (!item.is_object() || !ReqStr(item, "kind", ks) || !item.contains("target_pose") || !ParseCartPose(item["target_pose"], sp.target) ||
            !OptFinite(item, "v_max_mm_s", def_v, sp.v_max_mm_s) || !OptFinite(item, "a_max_mm_s2", 200.0, sp.a_max_mm_s2) ||
            !OptFinite(item, "j_max_mm_s3", 1500.0, sp.j_max_mm_s3) || !OptFinite(item, "blend_radius_mm", 0.0, sp.blend_radius_mm) ||
            sp.v_max_mm_s <= 0.0 || sp.a_max_mm_s2 <= 0.0 || sp.j_max_mm_s3 <= 0.0 || sp.blend_radius_mm < 0.0) {
            out_err = IpcErrorCode::INVALID_PAYLOAD; out_det = "invalid_segment_spec"; return false;
        }
        if (ks == "MOVE_L") sp.kind = planning::WeldSegKind::MOVE_L;
        else if (ks == "MOVE_C" && item.contains("via_pose") && ParseCartPose(item["via_pose"], sp.via)) sp.kind = planning::WeldSegKind::MOVE_C;
        else { out_err = IpcErrorCode::INVALID_PAYLOAD; out_det = "invalid_segment_kind_or_via"; return false; }
        if (wv.pattern != welding::WeavePattern::NONE && sp.kind == planning::WeldSegKind::MOVE_L) {
            std::vector<jobs::WaypointSpec> ww;
            const jobs::WaypointSpec w0{jobs::WaypointKind::CARTESIAN, {}, cur_p.xyz_mm, cur_p.quat_wxyz, 0.25}, w1{jobs::WaypointKind::CARTESIAN, {}, sp.target.xyz_mm, sp.target.quat_wxyz, 0.25};
            if (const auto ws = welding::GenerateWeaveWaypoints(w0, w1, wv, pkg.safety, sp.v_max_mm_s, is_t1, ww); ws != welding::WeldStatus::OK) {
                out_err = MapWeldErr(ws); out_det = welding::ToString(ws); return false;
            }
            for (std::size_t wi = 0; wi < ww.size(); ++wi) {
                const robotcore::trajectory::CartesianPose wp{ww[wi].pos_mm, ww[wi].quat_wxyz};
                const double sl = std::hypot(wp.xyz_mm[0] - cur_p.xyz_mm[0], std::hypot(wp.xyz_mm[1] - cur_p.xyz_mm[1], wp.xyz_mm[2] - cur_p.xyz_mm[2]));
                if (sl <= 1e-4 && wi + 1u < ww.size()) continue;
                exp_segs.push_back({planning::WeldSegKind::MOVE_L, wp, {}, sp.v_max_mm_s, sp.a_max_mm_s2, sp.j_max_mm_s3, (wi + 1u < ww.size()) ? 0.15 * sl : std::min(sp.blend_radius_mm, 0.25 * sl)});
                sample_poses.push_back(wp); cur_p = wp;
            }
        } else { exp_segs.push_back(sp); sample_poses.push_back(sp.target); cur_p = sp.target; }
    }
    planning::ValidatedSceneView scene{}; bool check_col = false;
    const uint64_t now_ns = std::max<uint64_t>(1ULL, (logger_ != nullptr) ? logger_->NowNs() : dataplane::DefaultMonotonicNowNs());
    if (!recheck_saved_scene && p.contains("world_snapshot")) {
        const std::string ws_raw = p["world_snapshot"].is_string() ? p["world_snapshot"].get<std::string>() : p["world_snapshot"].dump(-1, ' ', false, nlohmann::json::error_handler_t::replace);
        if (planning::ParseWorldSnapshotForPlanning(ws_raw, scene) != planning::CollisionVerdict::CLEAR) { out_err = IpcErrorCode::INVALID_PAYLOAD; out_det = "invalid_world_snapshot"; return false; }
        check_col = true;
    } else if (recheck_saved_scene && has_cont_scene_) { scene = cont_scene_; check_col = true; }

    const auto q_cur = runner_.CurrentJointPositions();
    planning::PathConfigAnalysis ana{};
    if (planning::AnalyzeWeldPathConfig(pkg, sample_poses, q_cur, ana, 1.1) != planning::WeldPathPlanStatus::OK) { out_err = IpcErrorCode::PREFLIGHT_FAILED; out_det = "path_config_analysis_failed"; return false; }
    const robotcore::trajectory::CartesianPose app_pose{{s_pose.xyz_mm[0] + app_off[0], s_pose.xyz_mm[1] + app_off[1], s_pose.xyz_mm[2] + app_off[2]}, s_pose.quat_wxyz};
    const robotcore::trajectory::CartesianPose ret_pose{{cur_p.xyz_mm[0] + ret_off[0], cur_p.xyz_mm[1] + ret_off[1], cur_p.xyz_mm[2] + ret_off[2]}, cur_p.quat_wxyz};
    const auto& lim = is_t1 ? runner_.T1Limits() : runner_.AutoLimits();
    const double pl_v = std::min(def_v, is_t1 ? 80.0 : 120.0);
    const robotcore::safety::SafetyShield shield(pkg.safety, planning::BuildPackageSafetyModel(pkg));
    auto shield_ok = [&](const jobs::DiscreteStepTrajectory& sg) {
        auto ok_q = [&](const std::array<double, 6>& q) { robotcore::safety::SafetyInput in{}; in.estop_active = false; in.timestamp_ns = in.last_feedback_ns = in.command_ts_ns = 1000000ULL; for (std::size_t i = 0; i < 6u; ++i) in.current_q[i] = in.target_q[i] = q[i]; return shield.Verify(in).verdict == robotcore::safety::Verdict::ACCEPT; };
        const std::size_t st = std::min<std::size_t>(16u, std::max<std::size_t>(1u, sg.q_steps.size() / 16u));
        for (std::size_t k = 0; k < sg.q_steps.size(); k += st) if (!ok_q(sg.q_steps[k])) return false;
        return sg.q_steps.empty() || ok_q(sg.q_steps.back());
    };
    std::vector<jobs::DiscreteStepTrajectory> all_segs; double eff_psi = 0.0; bool did_switch = false;
    auto try_build = [&](double c_psi, const std::array<double, 6>& c_seed, std::string& det) {
        robotcore::kinematics::FkTransform ab_tf{}, a_tf{}; std::array<double, 6> ik_q{};
        if (!robotcore::kinematics::PoseToFkTransform(app_pose.xyz_mm[0], app_pose.xyz_mm[1], app_pose.xyz_mm[2], app_pose.quat_wxyz[0], app_pose.quat_wxyz[1], app_pose.quat_wxyz[2], app_pose.quat_wxyz[3], ab_tf) ||
            !robotcore::kinematics::RotateTargetAroundToolZ(ab_tf, c_psi, a_tf) ||
            !planning::SolvePackageNearestIk6(pkg, a_tf, act_tool.tcp_xyz_mm, act_tool.tcp_rpy_rad, c_seed, ik_q)) { det = "approach_ik_failed"; return false; }
        jobs::DiscreteStepTrajectory s0{}, s1{}, s2{}, s3{};
        if (!BuildPtpDiscreteSeg(pkg.safety, lim, q_cur, ik_q, is_t1, s0) || !shield_ok(s0) || jobs::ValidateDiscreteTrajectoryForMode(pkg, s0, q_cur, is_t1) != jobs::MotionStatus::OK) { det = "approach_ptp_failed"; return false; }
        if (std::hypot(app_off[0], std::hypot(app_off[1], app_off[2])) <= 1e-6) s1 = {{ik_q}, {{}}, ik_q, pkg.safety.cycle_ns, true, true};
        else { planning::ContinuousWeldTrajectory cp{}; if (planning::PlanContinuousWeldPath(pkg, app_pose, {{planning::WeldSegKind::MOVE_L, s_pose, {}, pl_v, 180.0, 1200.0, 0.0}}, ik_q, is_t1, c_psi, cp) != planning::WeldPathPlanStatus::OK) { det = "plunge_plan_failed"; return false; } s1 = {std::move(cp.q_steps), std::move(cp.qd_steps), ik_q, pkg.safety.cycle_ns, is_t1, true}; AppendZeroVelSettleTail(pkg.safety, s1); }
        planning::ContinuousWeldTrajectory cs{};
        if (planning::PlanContinuousWeldPath(pkg, s_pose, exp_segs, s1.q_steps.back(), is_t1, c_psi, cs) != planning::WeldPathPlanStatus::OK) { det = "seam_continuous_plan_failed"; return false; }
        s2 = {std::move(cs.q_steps), std::move(cs.qd_steps), s1.q_steps.back(), pkg.safety.cycle_ns, is_t1, true}; AppendZeroVelSettleTail(pkg.safety, s2);
        if (std::hypot(ret_off[0], std::hypot(ret_off[1], ret_off[2])) <= 1e-6) s3 = {{s2.q_steps.back()}, {{}}, s2.q_steps.back(), pkg.safety.cycle_ns, true, true};
        else { planning::ContinuousWeldTrajectory cr{}; if (planning::PlanContinuousWeldPath(pkg, cur_p, {{planning::WeldSegKind::MOVE_L, ret_pose, {}, pl_v, 180.0, 1200.0, 0.0}}, s2.q_steps.back(), is_t1, c_psi, cr) != planning::WeldPathPlanStatus::OK) { det = "retract_plan_failed"; return false; } s3 = {std::move(cr.q_steps), std::move(cr.qd_steps), s2.q_steps.back(), pkg.safety.cycle_ns, is_t1, true}; AppendZeroVelSettleTail(pkg.safety, s3); }
        if (jobs::ValidateDiscreteTrajectoryForMode(pkg, s1, s0.q_steps.back(), is_t1) != jobs::MotionStatus::OK || jobs::ValidateDiscreteTrajectoryForMode(pkg, s2, s1.q_steps.back(), is_t1) != jobs::MotionStatus::OK || jobs::ValidateDiscreteTrajectoryForMode(pkg, s3, s2.q_steps.back(), is_t1) != jobs::MotionStatus::OK) { det = "segment_discrete_validation_failed"; return false; }
        all_segs = {std::move(s0), std::move(s1), std::move(s2), std::move(s3)}; eff_psi = c_psi; return true;
    };
    if (ana.switch_recommended && try_build(ana.best_psi_rad, ana.optimal_start_q, out_det)) did_switch = true;
    else if (!try_build(0.0, q_cur, out_det)) { out_err = IpcErrorCode::PREFLIGHT_FAILED; return false; }
    if (check_col) {
        planning::CollisionCheckConfig ccfg{}; ccfg.max_scene_age_ns = recheck_saved_scene ? 30000000000ULL : 5000000000ULL;
        const auto crep = planning::CheckStepTrajectoryCollisionFree(pkg, act_tool, all_segs, {false, true, true, true}, scene, now_ns, ccfg);
        if (crep.verdict == planning::CollisionVerdict::SCENE_STALE) { out_err = IpcErrorCode::PREFLIGHT_STALE; out_det = "collision_scene_stale"; return false; }
        if (crep.verdict != planning::CollisionVerdict::CLEAR) { out_err = IpcErrorCode::PREFLIGHT_FAILED; out_det = std::string("collision:") + planning::ToString(crep.verdict) + ":" + crep.colliding_id; return false; }
    }
    if (const auto js = jobs_.LoadContinuousSegmentsJob(jid, pkg.kinematics.name, act_tool.tcp_id, all_segs, cid); js != jobs::JobStatus::OK) { out_err = MapJobError(js); out_det = jobs::ToString(js); return false; }
    imported_job_ = {}; imported_job_.waypoint_job.job_id = jid; imported_job_.waypoint_job.robot_name = pkg.kinematics.name; imported_job_.waypoint_job.tcp_id = act_tool.tcp_id; imported_job_.provenance.content_hash = "cont_" + jid; imported_job_.segment_weld_active = {false, true, false};
    if (!recheck_saved_scene) { cont_job_req_ = p; has_cont_scene_ = check_col; cont_scene_ = scene; }
    has_imported_job_ = true; has_continuous_job_ = true; pub_dirty_ = true;
    if (out_ack != nullptr) *out_ack = {{"job_id", jid}, {"total_segments", 4u}, {"weld_segments", 1u}, {"seam_steps", all_segs[2].q_steps.size()}, {"config_switch_recommended", did_switch}, {"best_psi_rad", eff_psi}};
    return true;
}
bool WeldWorkflowCoordinator::RevalidateImportedJob(const welding::WeaveConfig& wv, const std::string& cid, bool clear_on_load_fail, IpcErrorCode& out_err, std::string& out_det) {
    if (has_continuous_job_) { if (BuildAndLoadContinuousJob(cont_job_req_, wv, cid, true, out_err, out_det)) return true; if (jobs_.State() != jobs::JobState::PREFLIGHT_OK || out_err == IpcErrorCode::PREFLIGHT_STALE) ClearImportedJob(true); return false; }
    adapters::ConvertedWeldJob re{};
    const auto ims = adapters::ImportCypWeldJobJson(imported_raw_json_, runner_.Package().kinematics.name, jobs_.ActiveToolSnapshot().tcp_id, runner_.Package().safety, wv, jobs::RequiresT1SpeedCap(runner_.Mode()), re);
    if (ims != adapters::WeldJobImportStatus::OK) { out_err = MapImportErr(ims); out_det = std::move(re.diagnostic); return false; }
    if (const auto js = jobs_.LoadAndPreflightJob(re.waypoint_job, cid); js != jobs::JobStatus::OK) { if (clear_on_load_fail) ClearImportedJob(true); out_err = MapJobError(js); out_det = jobs::ToString(js); return false; }
    imported_job_ = std::move(re); return true;
}
bool WeldWorkflowCoordinator::ApplyWeaveConfig(const welding::WeaveConfig& wv, const std::string& cid, IpcErrorCode& out_err, std::string& out_det) {
    auto fail = [&](IpcErrorCode c, std::string d) { out_err = c; out_det = std::move(d); return false; };
    if (d3_log_faulted_) return fail(IpcErrorCode::LOG_ERROR, "weld_log_faulted");
    if (!runner_.IsConfigured()) return fail(IpcErrorCode::NOT_READY, "unconfigured");
    if (runner_.State() == jobs::RunnerState::FAULT_LATCHED || IsWeldFaultLatched()) return fail(IpcErrorCode::FAULT_LATCHED, "FAULT_LATCHED");
    if (!weld_ctrl_.IsRecipeConfigured()) return fail(IpcErrorCode::NOT_READY, "weld_recipe_not_configured");
    if (runner_.State() != jobs::RunnerState::IDLE || IsActiveJob(jobs_.State())) return fail(IpcErrorCode::BUSY, "motion_or_job_active");
    if (has_transactional_stage_ && !stage_store_.ActiveStage().stale) return fail(IpcErrorCode::PREFLIGHT_STALE, "transactional_stage_process_immutable_restage_required");
    const auto prev_wv = weld_ctrl_.ActiveWeave();
    if (const auto ws = weld_ctrl_.ConfigureWeave(wv, runner_.Package().safety); ws != welding::WeldStatus::OK) return fail(MapWeldErr(ws), welding::ToString(ws));
    try {
        if (has_imported_job_ && !RevalidateImportedJob(wv, cid, true, out_err, out_det)) { (void)weld_ctrl_.ConfigureWeave(prev_wv, runner_.Package().safety); return false; }
        if (logger_ != nullptr && logger_->IsOpen() && logger_->LogOperatorEvent({0, "weave_configured", "", has_imported_job_ ? imported_job_.waypoint_job.job_id : "", "set_weave", welding::ToString(wv.pattern), cid, -1, 0.0}) != dataplane::LogStatus::OK) {
            (void)weld_ctrl_.ConfigureWeave(prev_wv, runner_.Package().safety); if (has_imported_job_) ClearImportedJob(true); return fail(IpcErrorCode::LOG_ERROR, "operator_event_log_failed");
        }
        pub_dirty_ = true; out_err = IpcErrorCode::NONE; out_det.clear(); return true;
    } catch (...) { (void)weld_ctrl_.ConfigureWeave(prev_wv, runner_.Package().safety); if (has_imported_job_) ClearImportedJob(true); return fail(IpcErrorCode::IO_ERROR, "weave_apply_exception"); }
}
bool WeldWorkflowCoordinator::TryInterceptCommand(const IpcEnvelope& req, const std::string& active_model_id, int64_t ts_ms, IpcEnvelope& out_resp, IpcErrorCode& out_err) {
    const auto& p = req.payload; const auto& cid = req.correlation_id;
    auto fail = [&](IpcErrorCode c, const std::string& d) { out_err = c; out_resp = {"ipc/1.0", "ERROR", cid, ts_ms, {{"ok", false}, {"error_code", ToString(c)}, {"detail", d}}}; return true; };
    auto fail_stage = [&](StageStoreStatus st, const std::string& d) {
        out_err = MapStageStoreErr(st, d);
        nlohmann::json body = {{"ok", false}, {"error_code", ToString(out_err)}, {"stage_status", ToString(st)}, {"detail", d}};
        if (st == StageStoreStatus::STALE_CELL_BINDING) body["active_cell_snapshot"] = stage_store_.BuildActiveCellSnapshotPayload(cell_tokens_);
        out_resp = {"ipc/1.0", "ERROR", cid, ts_ms, std::move(body)};
        return true;
    };
    auto ok_env = [&](const char* t, nlohmann::json body) { out_err = IpcErrorCode::NONE; body["ok"] = true; out_resp = {"ipc/1.0", t, cid, ts_ms, std::move(body)}; return true; };
    auto log_op = [&](const char* ev, const char* act, const std::string& rsn) {
        return logger_ == nullptr || !logger_->IsOpen() || logger_->LogOperatorEvent({0, ev, "", has_imported_job_ ? imported_job_.waypoint_job.job_id : "", act, rsn, cid, -1, 0.0}) == dataplane::LogStatus::OK;
    };
    if (req.type == "QUERY_STAGE_RECEIPT" || req.type == "GET_STAGE_RECEIPT") {
        nlohmann::json rcpt{}; std::string det;
        const auto st = stage_store_.QueryStageReceipt(p, jobs::ToString(jobs_.State()), rcpt, det);
        return (st == StageStoreStatus::OK) ? ok_env("STAGE_RECEIPT", std::move(rcpt)) : fail_stage(st, det);
    }
    if (req.type == "QUERY_EXECUTION_RECEIPT" || req.type == "GET_EXECUTION_RECEIPT") {
        nlohmann::json rcpt{}; std::string det;
        const auto st = stage_store_.QueryExecutionReceipt(p, rcpt, det);
        return (st == StageStoreStatus::OK) ? ok_env("EXECUTION_RECEIPT", std::move(rcpt)) : fail_stage(st, det);
    }
    if (d3_log_faulted_) return fail(IpcErrorCode::LOG_ERROR, "weld_log_faulted");
    if (req.type == "GET_WELD_STATE") { out_err = IpcErrorCode::NONE; out_resp = BuildWeldStateEnvelope(cid, ts_ms); return true; }
    if (req.type == "GET_STAGED_WELD_JOB") { out_err = IpcErrorCode::NONE; out_resp = BuildStagedWeldJobEnvelope(cid, active_model_id, ts_ms); return true; }
    if (req.type == "WELD_ARC_STOP") {
        manual_arc_inhibited_ = true; ExtinguishArcControlled(false);
        if (d3_log_faulted_ || !log_op("weld_arc_stopped", "arc_stop", "manual_ipc")) { d3_log_faulted_ = true; return fail(IpcErrorCode::LOG_ERROR, "operator_event_log_failed"); }
        out_err = IpcErrorCode::NONE; out_resp = BuildWeldStateEnvelope(cid, ts_ms); return true;
    }
    if (req.type == "ACKNOWLEDGE_SAFETY_FAULT" && runner_.State() != jobs::RunnerState::FAULT_LATCHED && IsWeldFaultLatched()) {
        bool confirmed = false;
        if (!p.contains("operator_confirmed") || !OptBool(p, "operator_confirmed", false, confirmed) || !confirmed) return fail(IpcErrorCode::INVALID_PAYLOAD, "operator_confirmation_required");
        if (!runner_.IsConfigured()) return fail(IpcErrorCode::NOT_READY, "unconfigured");
        if (runner_.State() != jobs::RunnerState::IDLE || IsActiveJob(jobs_.State())) return fail(IpcErrorCode::BUSY, "motion_or_job_active");
        const uint64_t t_ack = AdvanceWeldClockNs();
        if (weld_ctrl_.ClearFaultWhenSafe(t_ack, CurrentMotionContext(false)) != welding::WeldStatus::OK) return fail(IpcErrorCode::FAULT_LATCHED, "weld_fault_source_still_active");
        if (!AppendD3Now(t_ack, true) || !log_op("weld_fault_acknowledged", "ack_weld_fault", "")) { d3_log_faulted_ = true; return fail(IpcErrorCode::LOG_ERROR, "operator_event_log_failed"); }
        pub_dirty_ = true;
        return ok_env("FAULT_ACKNOWLEDGED", {{"runner_state", jobs::ToString(runner_.State())}, {"job_state", jobs::ToString(jobs_.State())}, {"is_homed", runner_.IsHomed()}, {"weld_state", welding::ToString(weld_ctrl_.State())}});
    }
    const bool is_weld_cmd = (req.type == "STAGE_PREPARE" || req.type == "SET_WELD_RECIPE" || req.type == "WEAVE_CONFIG" ||
                              req.type == "IMPORT_WELD_JOB" || req.type == "PLAN_CONTINUOUS_WELD_JOB" || req.type == "WELD_ARC_START");
    const bool block_faulted_job = IsWeldFaultLatched() && (req.type == "START_JOB" || req.type == "RESUME_JOB");
    if (!is_weld_cmd && !block_faulted_job && !(req.type == "START_JOB" && has_imported_job_ && jobs_.State() != jobs::JobState::EMPTY)) return false;
    if (!runner_.IsConfigured() || active_model_id.empty()) return fail(IpcErrorCode::NOT_READY, "unconfigured");
    if (runner_.State() == jobs::RunnerState::IDLE) {
        if (const auto hw = runner_.StepCycle(); hw != jobs::MotionStatus::OK) { SyncFaultLatchToJobs(runner_, jobs_); return fail((hw == jobs::MotionStatus::LOG_ERROR) ? IpcErrorCode::LOG_ERROR : IpcErrorCode::FAULT_LATCHED, jobs::ToString(hw)); }
    }
    if (runner_.State() == jobs::RunnerState::FAULT_LATCHED || IsWeldFaultLatched()) return fail(IpcErrorCode::FAULT_LATCHED, "FAULT_LATCHED");
    if (req.type == "STAGE_PREPARE") {
        if (runner_.State() != jobs::RunnerState::IDLE || IsActiveJob(jobs_.State()) || weld_ctrl_.State() != welding::WeldState::IDLE) return fail(IpcErrorCode::BUSY, "motion_or_job_active");
        jobs::PreflightSnapshot pf{};
        if (const auto ps = jobs_.CapturePreflightSnapshot(pf); ps != jobs::JobStatus::OK) return fail(MapJobError(ps), jobs::ToString(ps));
        const uint64_t now_ns = (mono_now_ns_ > 0ULL) ? mono_now_ns_ : ((logger_ != nullptr) ? logger_->NowNs() : dataplane::DefaultMonotonicNowNs());
        StagePrepareOutput out{}; std::string det;
        const auto st = stage_store_.PrepareStage(p, cell_tokens_, pf, runner_.Package().safety, now_ns, out, det);
        if (st != StageStoreStatus::OK) return fail_stage(st, std::string(ToString(st)) + ":" + det);
        return ok_env("STAGE_PREPARED", std::move(out.response_payload));
    }
    if (req.type == "SET_WELD_RECIPE") {
        if (IsActiveJob(jobs_.State())) return fail(IpcErrorCode::BUSY, "job_active");
        if (has_transactional_stage_ && !stage_store_.ActiveStage().stale) return fail(IpcErrorCode::PREFLIGHT_STALE, "transactional_stage_process_immutable_restage_required");
        welding::WeldRecipe r{};
        if (!ReqStr(p, "recipe_id", r.recipe_id) || !IsSafeIpcId(r.recipe_id) || !ReqFinite(p, "wire_feed_mm_min", r.wire_feed_mm_min) ||
            !ReqFinite(p, "voltage_v", r.voltage_v) || !ReqFinite(p, "current_a", r.current_a) || !ReqFinite(p, "travel_speed_mm_s", r.travel_speed_mm_s) ||
            !OptFinite(p, "crater_wire_feed_mm_min", 0.0, r.crater_wire_feed_mm_min) || !OptFinite(p, "crater_voltage_v", 0.0, r.crater_voltage_v) ||
            !OptDurationNs(p, "preflow_ms", "preflow_ns", 5000000ULL, r.preflow_ns) || !OptDurationNs(p, "ignition_timeout_ms", "ignition_timeout_ns", 50000000ULL, r.ignition_timeout_ns) ||
            !OptDurationNs(p, "arc_loss_timeout_ms", "arc_loss_timeout_ns", 0ULL, r.arc_loss_timeout_ns) || !OptDurationNs(p, "crater_fill_ms", "crater_fill_ns", 0ULL, r.crater_fill_ns) ||
            !OptDurationNs(p, "postflow_ms", "postflow_ns", 5000000ULL, r.postflow_ns) || !OptDurationNs(p, "stale_feedback_ms", "stale_feedback_ns", 15000000ULL, r.stale_feedback_ns)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_weld_recipe_args");
        if (const auto ws = weld_ctrl_.ConfigureRecipe(r, runner_.Package().safety); ws != welding::WeldStatus::OK) return fail(MapWeldErr(ws), welding::ToString(ws));
        if (!log_op("weld_recipe_configured", "set_recipe", r.recipe_id)) return fail(IpcErrorCode::LOG_ERROR, "operator_event_log_failed");
        pub_dirty_ = true;
        return ok_env("WELD_RECIPE_ACK", {{"recipe_id", r.recipe_id}, {"wire_feed_mm_min", r.wire_feed_mm_min}, {"voltage_v", r.voltage_v}, {"current_a", r.current_a}, {"travel_speed_mm_s", r.travel_speed_mm_s}});
    }
    if (req.type == "WEAVE_CONFIG") {
        if (!weld_ctrl_.IsRecipeConfigured()) return fail(IpcErrorCode::NOT_READY, "weld_recipe_not_configured");
        if (runner_.State() != jobs::RunnerState::IDLE || IsActiveJob(jobs_.State())) return fail(IpcErrorCode::BUSY, "motion_or_job_active");
        std::string pat_s; welding::WeaveConfig wv{};
        if (!ReqStr(p, "pattern", pat_s) || !ParseWeavePatternStr(pat_s, wv.pattern)) return fail(IpcErrorCode::INVALID_PAYLOAD, "unknown_weave_pattern");
        if ((wv.pattern == welding::WeavePattern::NONE ? !OptFinite(p, "amplitude_mm", 0.0, wv.amplitude_mm) : !ReqFinite(p, "amplitude_mm", wv.amplitude_mm)) ||
            (wv.pattern == welding::WeavePattern::NONE ? !OptFinite(p, "wavelength_mm", 10.0, wv.wavelength_mm) : !ReqFinite(p, "wavelength_mm", wv.wavelength_mm)) ||
            !OptFinite(p, "figure8_ratio", 0.5, wv.figure8_ratio)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_weave_dimensions");
        wv.lateral_dir_base = {1.0, 0.0, 0.0};
        if (p.contains("lateral_dir_base") && !ReqFiniteArr<3>(p, "lateral_dir_base", wv.lateral_dir_base)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_lateral_dir_base");
        IpcErrorCode we = IpcErrorCode::NONE; std::string wd;
        if (!ApplyWeaveConfig(wv, cid, we, wd)) return fail(we, wd);
        return ok_env("WEAVE_ACK", {{"pattern", pat_s}, {"amplitude_mm", wv.amplitude_mm}, {"wavelength_mm", wv.wavelength_mm}, {"figure8_ratio", wv.figure8_ratio}});
    }
    if (req.type == "PLAN_CONTINUOUS_WELD_JOB") {
        if (runner_.State() != jobs::RunnerState::IDLE || IsActiveJob(jobs_.State())) return fail(IpcErrorCode::BUSY, "motion_or_job_active");
        std::string leg_det; if (!stage_store_.CanLegacyImportProceed(leg_det)) return fail_stage(StageStoreStatus::CROSS_OLP_CONFLICT, leg_det);
        IpcErrorCode pe = IpcErrorCode::NONE; std::string pd; nlohmann::json ack{};
        if (!BuildAndLoadContinuousJob(p, weld_ctrl_.ActiveWeave(), cid, false, pe, pd, &ack)) return fail(pe, pd);
        has_transactional_stage_ = false;
        if (!log_op("continuous_weld_planned", "plan_continuous_weld", imported_job_.waypoint_job.job_id)) { ClearImportedJob(true); return fail(IpcErrorCode::LOG_ERROR, "operator_event_log_failed"); }
        return ok_env("CONTINUOUS_WELD_JOB_PLANNED", std::move(ack));
    }
    if (req.type == "IMPORT_WELD_JOB") {
        if (runner_.State() != jobs::RunnerState::IDLE || IsActiveJob(jobs_.State()) || weld_ctrl_.State() != welding::WeldState::IDLE) return fail(IpcErrorCode::BUSY, "motion_or_job_active");
        const bool is_tx = p.is_object() && (p.contains("prepared_stage_id") || (p.contains("schema") && p["schema"].is_string() && p["schema"].get<std::string>() == "robotcontroller.stage_commit/1"));
        if (is_tx) {
            jobs::PreflightSnapshot pf{};
            if (const auto ps = jobs_.CapturePreflightSnapshot(pf); ps != jobs::JobStatus::OK) return fail(MapJobError(ps), jobs::ToString(ps));
            if (!planning::MatchesCertifiedSafetyTcp(pf.active_tool.tcp_xyz_mm, pf.active_tool.tcp_rpy_rad, runner_.Package().safety)) return fail(IpcErrorCode::PREFLIGHT_FAILED, "TOOL_MISMATCH");
            const uint64_t now_ns = (mono_now_ns_ > 0ULL) ? mono_now_ns_ : ((logger_ != nullptr) ? logger_->NowNs() : dataplane::DefaultMonotonicNowNs());
            bool is_replay = false; StageCommitMaterial mat{}; std::string det;
            const auto st = stage_store_.CommitStage(p, cell_tokens_, pf, runner_.Package().safety, now_ns, ts_ms, is_replay, mat, det);
            if (st != StageStoreStatus::OK) return fail_stage(st, (st == StageStoreStatus::MASTERSHIP_HELD) ? "CONTROL_AUTHORITY_MASTERSHIP_HELD" : (std::string(ToString(st)) + ":" + det));
            if (!is_replay) {
                const auto& sc = runner_.Package().safety;
                if (weld_ctrl_.ActiveWeave().pattern != welding::WeavePattern::NONE) {
                    auto safe_r = mat.recipe;
                    safe_r.travel_speed_mm_s = std::max(1.0e-3, std::min(mat.recipe.travel_speed_mm_s, sc.travel_speed_max_mm_s / 256.0));
                    (void)weld_ctrl_.ConfigureRecipe(safe_r, sc);
                    (void)weld_ctrl_.ConfigureWeave(welding::WeaveConfig{}, sc);
                }
                (void)weld_ctrl_.ConfigureRecipe(mat.recipe, sc);
                (void)weld_ctrl_.ConfigureWeave(mat.weave, sc);
                const auto cs = jobs_.CommitPreparedJob(std::move(mat.prepared_job), true, cid);
                imported_job_ = std::move(mat.converted_job); imported_raw_json_ = std::move(mat.raw_weld_job_json);
                cont_job_req_ = {}; cont_scene_ = {}; has_continuous_job_ = false; has_cont_scene_ = false;
                has_imported_job_ = true; has_transactional_stage_ = true; active_weld_run_ = false; manual_arc_inhibited_ = false; seam_end_dwell_ = false; pub_dirty_ = true;
                const std::string rcpt_id = mat.receipt_payload.value("stage_receipt_id", std::string{});
                if (cs == jobs::JobStatus::LOG_ERROR) stage_store_.MarkReceiptAuditDegraded(rcpt_id, "job_event_log_failed", mat.receipt_payload);
                else if (!log_op("weld_job_imported", "stage_commit", rcpt_id)) stage_store_.MarkReceiptAuditDegraded(rcpt_id, "operator_event_log_failed", mat.receipt_payload);
            }
            return ok_env("WELD_JOB_IMPORTED", std::move(mat.receipt_payload));
        }
        std::string leg_det; if (!stage_store_.CanLegacyImportProceed(leg_det)) return fail_stage(StageStoreStatus::CROSS_OLP_CONFLICT, leg_det);
        std::string raw_json, jid;
        if (p.contains("job_id") && !p.contains("weld_job") && !p.contains("weld_job_json")) {
            if (!ReqStr(p, "job_id", jid) || !IsSafeIpcId(jid)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_job_id");
            if (!ReadBoundedFileUtf8(workspace_.jobs_dir / (jid + ".json"), raw_json)) return fail(IpcErrorCode::IO_ERROR, "weld_job_file_read_failed");
        } else if (p.contains("weld_job") && p["weld_job"].is_object() && !p.contains("job_id") && !p.contains("weld_job_json")) {
            raw_json = p["weld_job"].dump(-1, ' ', false, nlohmann::json::error_handler_t::replace);
        } else if (p.contains("weld_job_json") && !p.contains("job_id") && !p.contains("weld_job")) {
            if (!ReqStr(p, "weld_job_json", raw_json)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_weld_job_json");
        } else return fail(IpcErrorCode::INVALID_PAYLOAD, "specify_exactly_one_of_job_id_or_weld_job");
        adapters::ConvertedWeldJob conv{};
        const auto ims = adapters::ImportCypWeldJobJson(raw_json, runner_.Package().kinematics.name, jobs_.ActiveToolSnapshot().tcp_id, runner_.Package().safety, weld_ctrl_.ActiveWeave(), jobs::RequiresT1SpeedCap(runner_.Mode()), conv);
        if (ims != adapters::WeldJobImportStatus::OK) return fail(MapImportErr(ims), conv.diagnostic);
        jobs::PreflightSnapshot pf{};
        if (const auto ps = jobs_.CapturePreflightSnapshot(pf); ps != jobs::JobStatus::OK) return fail(MapJobError(ps), jobs::ToString(ps));
        jobs::PreparedJobArtifact prep_job{};
        if (const auto js = jobs::JobManager::PrepareJob(conv.waypoint_job, pf, &conv.segment_weld_active, prep_job); js != jobs::JobStatus::OK) return fail(MapJobError(js), jobs::ToString(js));
        if (const auto cs = jobs_.CommitPreparedJob(std::move(prep_job), false, cid); cs != jobs::JobStatus::OK) return fail(MapJobError(cs), jobs::ToString(cs));
        const std::size_t w_segs = static_cast<std::size_t>(std::count(conv.segment_weld_active.begin(), conv.segment_weld_active.end(), true));
        imported_job_ = std::move(conv); imported_raw_json_ = std::move(raw_json);
        cont_job_req_ = {}; cont_scene_ = {}; has_continuous_job_ = false; has_cont_scene_ = false;
        has_imported_job_ = true; has_transactional_stage_ = false; active_weld_run_ = false; manual_arc_inhibited_ = false; seam_end_dwell_ = false; pub_dirty_ = true;
        if (!log_op("weld_job_imported", "import_weld_job", imported_job_.provenance.content_hash)) { ClearImportedJob(true); return fail(IpcErrorCode::LOG_ERROR, "operator_event_log_failed"); }
        return ok_env("WELD_JOB_IMPORTED", {{"job_id", imported_job_.waypoint_job.job_id}, {"total_segments", jobs_.Progress().total_segments}, {"weld_segments", w_segs},
                                            {"content_hash", imported_job_.provenance.content_hash}, {"scan_revision", imported_job_.provenance.scan_revision}, {"upstream_ik_checked", imported_job_.provenance.upstream_ik_checked},
                                            {"weave_ownership", adapters::ToString(imported_job_.provenance.weave_ownership)}, {"trajectory_contains_weave", imported_job_.provenance.trajectory_contains_weave}});
    }
    if (req.type == "WELD_ARC_START") {
        bool dry_run = false; if (!OptBool(p, "dry_run", false, dry_run)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_dry_run_flag");
        if ((has_transactional_stage_ || jobs_.IsCommittedDryRunOnly() || (active_weld_run_ && active_dry_run_)) && !dry_run) return fail(IpcErrorCode::MODE_FORBIDDEN, "transactional_stage_dry_run_only");
        if (!weld_ctrl_.IsRecipeConfigured()) return fail(IpcErrorCode::NOT_READY, "weld_recipe_not_configured");
        if (!runner_.IsModeMotionPermitted()) return fail(IpcErrorCode::MODE_FORBIDDEN, "weld_mode_forbidden");
        const uint64_t t_st = AdvanceWeldClockNs();
        if (const auto ws = weld_ctrl_.RequestArcStart(t_st, CurrentMotionContext(dry_run)); ws != welding::WeldStatus::OK) {
            if (IsWeldFaultLatched() && !HandleLatchedWeldFault(cid, t_st)) return fail(IpcErrorCode::LOG_ERROR, "weld_fault_log_failed");
            return fail(MapWeldErr(ws), welding::ToString(ws));
        }
        manual_arc_inhibited_ = false; manual_arc_active_ = true; active_dry_run_ = dry_run; pub_dirty_ = true;
        if (!AppendD3Now(t_st, true) || !log_op("weld_arc_started", "arc_start", dry_run ? "dry_run" : "live")) { ExtinguishArcControlled(true); d3_log_faulted_ = true; return fail(IpcErrorCode::LOG_ERROR, "operator_event_log_failed"); }
        out_err = IpcErrorCode::NONE; out_resp = BuildWeldStateEnvelope(cid, ts_ms); return true;
    }
    bool t1_dr = false, exp_dr = false; const bool has_dr = p.contains("dry_run");
    if (!OptBool(p, "allow_t1_dry_run", false, t1_dr) || (has_dr && !OptBool(p, "dry_run", false, exp_dr))) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_allow_t1_dry_run");
    const bool dry_run = has_dr ? (exp_dr && (!p.contains("allow_t1_dry_run") || t1_dr)) : t1_dr;
    std::string att_id, t_det; uint64_t op_gen = 0ULL;
    if ((p.contains("execution_attempt_id") && (!ReqStr(p, "execution_attempt_id", att_id) || !IsSafeIpcId(att_id))) || !OptU53(p, "operation_generation", op_gen))
        return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_start_attempt_metadata");
    if (stage_store_.IsStartCancelledByTombstone(cell_tokens_.controller_boot_id, att_id, op_gen, t_det)) return fail(IpcErrorCode::PREFLIGHT_STALE, t_det);
    if (!weld_ctrl_.IsRecipeConfigured()) return fail(IpcErrorCode::NOT_READY, "weld_recipe_not_configured");
    if (runner_.State() != jobs::RunnerState::IDLE || IsActiveJob(jobs_.State())) return fail(IpcErrorCode::BUSY, "motion_or_job_active");
    if (has_transactional_stage_ && !dry_run) return fail(IpcErrorCode::MODE_FORBIDDEN, "transactional_stage_dry_run_only");
    if (!jobs::AllowsJobStart(runner_.Mode(), dry_run, runner_.Interlocks()) || !runner_.IsModeMotionPermitted() || (!dry_run && !jobs::AllowsLiveWeldArc(runner_.Mode()))) return fail(IpcErrorCode::MODE_FORBIDDEN, "weld_mode_forbidden");
    if (has_transactional_stage_) {
        if (!stage_store_.ActiveStage().active || stage_store_.ActiveStage().stale) return fail(IpcErrorCode::PREFLIGHT_STALE, "transactional_stage_stale");
    } else {
        IpcErrorCode re_err = IpcErrorCode::NONE; std::string re_det;
        if (!RevalidateImportedJob(weld_ctrl_.ActiveWeave(), cid, false, re_err, re_det)) return fail(re_err, re_det);
    }
    if (const auto js = jobs_.StartJob(dry_run, cid); js != jobs::JobStatus::OK) {
        if (js == jobs::JobStatus::PREFLIGHT_STALE || jobs_.State() == jobs::JobState::EMPTY) InvalidateTransactionalStage("PREFLIGHT_STALE");
        return fail(MapJobError(js), jobs::ToString(js));
    }
    active_attempt_id_ = att_id; active_op_gen_ = op_gen; active_stage_rcpt_id_ = has_transactional_stage_ ? stage_store_.ActiveStage().stage_receipt_id : "";
    if (!att_id.empty()) stage_store_.RecordExecutionAttemptState(att_id, active_stage_rcpt_id_, jobs_.Progress().job_id, jobs::ToString(jobs_.State()), jobs::ToString(runner_.State()), op_gen, false, ts_ms);
    active_weld_run_ = true; active_dry_run_ = dry_run; manual_arc_active_ = false; manual_arc_inhibited_ = false; seam_end_dwell_ = false; pub_dirty_ = true;
    return has_transactional_stage_
               ? ok_env("JOB_STARTED", {{"job_id", jobs_.Progress().job_id}, {"stage_receipt_id", active_stage_rcpt_id_}, {"execution_attempt_id", att_id}, {"dry_run", true}})
               : ok_env("JOB_STARTED", {{"job_id", jobs_.Progress().job_id}});
}
bool WeldWorkflowCoordinator::OnPostCommandAccepted(const std::string& req_type, const nlohmann::json& payload, int64_t ts_ms) noexcept {
    try {
        const bool cat_act = (req_type == "WELD_RECIPE_CATALOG_UPSERT" && payload.is_object() &&
                              payload.contains("activate") && payload["activate"].is_boolean() && payload["activate"].get<bool>());
        if (cat_act || req_type == "RESTORE_CONTROLLER_BACKUP" || req_type == "PUBLISH_CALIBRATION_SET") InvalidateTransactionalStage(req_type.c_str());
        if (req_type == "LOAD_JOB" || req_type == "SELECT_ROBOT_MODEL" ||
            (has_imported_job_ && jobs_.State() == jobs::JobState::EMPTY)) { ClearImportedJob(false); ExtinguishArcControlled(false); }
        else if (req_type == "STOP_JOB" || req_type == "JOG_STOP" || req_type == "PAUSE_JOB") {
            if (req_type != "PAUSE_JOB") {
                active_weld_run_ = false;
                if (!active_attempt_id_.empty()) {
                    const auto jst = jobs_.State(); const bool term = (jst == jobs::JobState::COMPLETED || jst == jobs::JobState::ABORTED || jst == jobs::JobState::FAULTED);
                    stage_store_.RecordExecutionAttemptState(active_attempt_id_, active_stage_rcpt_id_, jobs_.Progress().job_id, jobs::ToString(jst), jobs::ToString(runner_.State()), active_op_gen_, term, ts_ms);
                    if (term) active_attempt_id_.clear();
                }
            }
            ExtinguishArcControlled(false);
        }
        else if (req_type == "RESUME_JOB" && has_imported_job_) { active_weld_run_ = true; manual_arc_inhibited_ = false; seam_end_dwell_ = false; }
        else if (req_type == "ACKNOWLEDGE_SAFETY_FAULT" && IsWeldFaultLatched()) {
            const uint64_t t_ack = AdvanceWeldClockNs();
            if (weld_ctrl_.ClearFaultWhenSafe(t_ack, CurrentMotionContext(false)) == welding::WeldStatus::OK) { (void)AppendD3Now(t_ack, true); pub_dirty_ = true; }
        } else if (((req_type == "SET_SPEED_OVERRIDE" && runner_.SpeedOverride() <= 0.0) || ((req_type == "JOG_KEEPALIVE" || req_type == "STEP_AUT_EXT_PLC_IO") && !runner_.IsModeMotionPermitted())) && weld_ctrl_.State() != welding::WeldState::IDLE && weld_ctrl_.State() != welding::WeldState::FAULT_LATCHED) (void)StepWeldCycle();
        return !d3_log_faulted_;
    } catch (...) { d3_log_faulted_ = true; return false; }
}
void WeldWorkflowCoordinator::SafeStopOnShutdown(bool flush_postflow) noexcept { active_weld_run_ = false; ExtinguishArcControlled(flush_postflow); }
dataplane::LogStatus WeldWorkflowCoordinator::StepWeldCycle(uint64_t log_ts_hint_ns) noexcept {
    if (d3_log_faulted_) return dataplane::LogStatus::IO_ERROR;
    try {
        const uint64_t now_ns = AdvanceWeldClockNs();
        const auto prev_st = weld_ctrl_.State(); const auto prog = jobs_.Progress(); const bool job_running = (prog.state == jobs::JobState::RUNNING);
        const bool dry = (prev_st != welding::WeldState::IDLE && prev_st != welding::WeldState::FAULT_LATCHED)
                             ? (weld_ctrl_.IsDryRunActive() || has_transactional_stage_ || jobs_.IsCommittedDryRunOnly())
                             : (active_dry_run_ || has_transactional_stage_ || jobs_.IsCommittedDryRunOnly());
        auto ctx = CurrentMotionContext(dry);
        if (manual_arc_active_ && ctx.runner_state != jobs::RunnerState::TRAJECTORY_ACTIVE) manual_arc_active_ = false;
        const bool il_ok = runner_.IsModeMotionPermitted(), want_weld = il_ok && !manual_arc_inhibited_ && ((active_weld_run_ && job_running && IsJobSegmentWeld(prog.current_segment)) || (manual_arc_active_ && ctx.runner_state == jobs::RunnerState::TRAJECTORY_ACTIVE));
        const bool healthy_motion = il_ok && !ctx.estop_active && !ctx.drive_fault_active && ctx.runner_state != jobs::RunnerState::FAULT_LATCHED && ctx.speed_override > 0.0;
        if (want_weld && prev_st == welding::WeldState::IDLE) { seam_end_dwell_ = false; (void)weld_ctrl_.RequestArcStart(now_ns, ctx); }
        else if (!want_weld && (prev_st == welding::WeldState::PREFLOW || prev_st == welding::WeldState::IGNITING || prev_st == welding::WeldState::ARC_ACTIVE) && healthy_motion) {
            seam_end_dwell_ = true; (void)weld_ctrl_.RequestArcStop(now_ns);
        }
        if (!il_ok && ctx.runner_state == jobs::RunnerState::TRAJECTORY_ACTIVE) ctx.runner_state = jobs::RunnerState::STOPPING_HOLD; else if (seam_end_dwell_ && healthy_motion && ctx.runner_state == jobs::RunnerState::IDLE) ctx.runner_state = jobs::RunnerState::TRAJECTORY_ACTIVE;
        (void)weld_ctrl_.StepCycle(now_ns, ctx);
        const auto cur_st = weld_ctrl_.State();
        if (cur_st != welding::WeldState::CRATER_FILL && cur_st != welding::WeldState::POSTFLOW) seam_end_dwell_ = false;
        if (!job_running && prog.state != jobs::JobState::PAUSING && prog.state != jobs::JobState::PAUSED && !seam_end_dwell_) active_weld_run_ = false;
        if (!active_attempt_id_.empty() && (prog.state == jobs::JobState::COMPLETED || prog.state == jobs::JobState::ABORTED || prog.state == jobs::JobState::FAULTED)) {
            stage_store_.RecordExecutionAttemptState(active_attempt_id_, active_stage_rcpt_id_, prog.job_id, jobs::ToString(prog.state), jobs::ToString(runner_.State()), active_op_gen_, true, static_cast<int64_t>(now_ns / 1000000ULL));
            active_attempt_id_.clear();
        }
        if (cur_st == welding::WeldState::FAULT_LATCHED && prev_st != welding::WeldState::FAULT_LATCHED) return HandleLatchedWeldFault("weld-cycle", now_ns, log_ts_hint_ns) ? dataplane::LogStatus::OK : dataplane::LogStatus::IO_ERROR;
        if (cur_st != prev_st) pub_dirty_ = true;
        return AppendD3Now(now_ns, cur_st != prev_st, log_ts_hint_ns) ? dataplane::LogStatus::OK : dataplane::LogStatus::IO_ERROR;
    } catch (...) { d3_log_faulted_ = true; return dataplane::LogStatus::IO_ERROR; }
}
dataplane::LogStatus WeldWorkflowCoordinator::RecordBurstWeldSample(const exec::OrchestratorSnapshot& snap, const welding::WeldRecipe& active_recipe,
                                                                    const welding::WeldProcessFeedback& fb, uint64_t sim_now_ns,
                                                                    bool force, uint64_t log_ts_hint_ns) noexcept {
    if (d3_log_faulted_) return dataplane::LogStatus::IO_ERROR;
    if (d3_logger_ == nullptr) return dataplane::LogStatus::OK;
    try {
        welding::WeldState st = snap.weld_state; welding::WeldFaultCode fc = snap.weld_fault_code;
        if (st == welding::WeldState::IDLE && snap.state == exec::OrchestratorState::FAULTED) {
            if (fc != welding::WeldFaultCode::NONE || (!snap.dry_run && !fb.gas_pressure_ok) || fb.power_source_fault) {
                st = welding::WeldState::FAULT_LATCHED;
                if (fc == welding::WeldFaultCode::NONE) fc = (!snap.dry_run && !fb.gas_pressure_ok) ? welding::WeldFaultCode::GAS_LOSS : welding::WeldFaultCode::POWER_SOURCE_FAULT;
            }
        }
        const bool gas_on = !snap.dry_run && (st == welding::WeldState::PREFLOW || st == welding::WeldState::IGNITING || st == welding::WeldState::ARC_ACTIVE || st == welding::WeldState::CRATER_FILL || st == welding::WeldState::POSTFLOW || snap.arc_enable_cmd || snap.postflow_gas_active);
        const bool had_weld = (last_burst_d3_state_ != welding::WeldState::IDLE || last_burst_d3_arc_);
        const bool active_weld = gas_on || snap.arc_enable_cmd || snap.postflow_gas_active || fb.arc_established || (st == welding::WeldState::FAULT_LATCHED && fc != welding::WeldFaultCode::NONE);
        if (st == welding::WeldState::IDLE && !had_weld && !active_weld) return dataplane::LogStatus::OK;
        const bool state_chg = (st != last_burst_d3_state_) || (fb.arc_established != last_burst_d3_arc_);
        const bool sim_due = (last_burst_d3_sim_ns_ == 0ULL) || (sim_now_ns >= last_burst_d3_sim_ns_ && (sim_now_ns - last_burst_d3_sim_ns_) >= 10000000ULL);
        if (!force && !state_chg && !(active_weld && sim_due)) return dataplane::LogStatus::OK;
        const uint64_t dt_ns = (last_burst_d3_sim_ns_ == 0ULL || sim_now_ns <= last_burst_d3_sim_ns_) ? 1000000ULL : std::min<uint64_t>(10000000ULL, sim_now_ns - last_burst_d3_sim_ns_);
        const uint64_t raw_mono = (log_ts_hint_ns > 0ULL) ? log_ts_hint_ns : ((logger_ != nullptr) ? logger_->NowNs() : dataplane::DefaultMonotonicNowNs());
        const uint64_t log_ts = std::max(last_d3_mono_ns_, std::max<uint64_t>(1ULL, raw_mono));
        auto clean_nn = [](double v) noexcept { return (std::isfinite(v) && v >= 0.0) ? v : 0.0; };
        auto clean_f = [](double v) noexcept { return std::isfinite(v) ? v : 0.0; };
        const bool is_cr = (st == welding::WeldState::CRATER_FILL);
        const dataplane::WeldProcessRecord rec{
            log_ts, ++burst_d3_seq_, st, fc, fb.arc_established, gas_on, false, snap.dry_run,
            snap.arc_enable_cmd ? clean_f(is_cr ? active_recipe.crater_wire_feed_mm_min : active_recipe.wire_feed_mm_min) : 0.0, clean_f(fb.measured_wire_feed_mm_min),
            snap.arc_enable_cmd ? clean_f(is_cr ? active_recipe.crater_voltage_v : active_recipe.voltage_v) : 0.0, clean_f(fb.measured_voltage_v),
            snap.arc_enable_cmd ? clean_f(is_cr ? active_recipe.current_a * 0.7 : active_recipe.current_a) : 0.0, clean_f(fb.measured_current_a),
            (snap.arc_enable_cmd || st == welding::WeldState::PREFLOW) ? clean_nn(active_recipe.travel_speed_mm_s) : 0.0, 0.0};
        if (d3_logger_->AppendRecord(rec, dt_ns) != dataplane::LogStatus::OK) { d3_log_faulted_ = true; return dataplane::LogStatus::IO_ERROR; }
        last_burst_d3_sim_ns_ = sim_now_ns; last_d3_mono_ns_ = log_ts; last_burst_d3_arc_ = fb.arc_established; last_burst_d3_state_ = st;
        if (!active_recipe.recipe_id.empty()) last_burst_recipe_id_ = active_recipe.recipe_id;
        if (!snap.program_id.empty()) last_burst_program_id_ = snap.program_id;
        return dataplane::LogStatus::OK;
    } catch (...) { d3_log_faulted_ = true; return dataplane::LogStatus::IO_ERROR; }
}
dataplane::LogStatus WeldWorkflowCoordinator::FinalizeSessionReport(const std::string& session_id) noexcept {
    if (d3_logger_ == nullptr || report_written_) return dataplane::LogStatus::OK;
    try {
        report_written_ = true;
        const std::string rid = weld_ctrl_.IsRecipeConfigured() ? weld_ctrl_.ActiveRecipe().recipe_id : last_burst_recipe_id_;
        const std::string jid = has_imported_job_ ? imported_job_.waypoint_job.job_id : last_burst_program_id_;
        const std::string phash = has_imported_job_ ? imported_job_.provenance.content_hash : (last_burst_program_id_.empty() ? "" : ("burst_" + last_burst_program_id_));
        const auto st = d3_logger_->WriteSessionReport(session_id, rid, jid, phash);
        d3_logger_->Close();
        return st;
    } catch (...) { d3_logger_->Close(); return dataplane::LogStatus::IO_ERROR; }
}
}  // namespace robotcontroller::ipc

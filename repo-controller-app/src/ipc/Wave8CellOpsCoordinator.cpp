#include "robotcontroller/ipc/Wave8CellOpsCoordinator.hpp"
#include "robotcontroller/ipc/PositionerRtcpCoordinator.hpp"
#include "robotcontroller/ipc/SplineMultipassCellCoordinator.hpp"
#include "robotcontroller/ipc/WeldWorkflowCoordinator.hpp"
#include "robotcontroller/adapters/WeldJobAdapter.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <utility>
namespace robotcontroller::ipc { namespace {
constexpr double kMaxCoordMm = 1.0e6;
constexpr robotcore::kinematics::FkTransform kId4{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
bool IsActiveJob(jobs::JobState s) noexcept { return s == jobs::JobState::RUNNING || s == jobs::JobState::PAUSING || s == jobs::JobState::PAUSED || s == jobs::JobState::STOPPING; }
bool IsPrintVer(const std::string& s) noexcept { if (s.empty() || s.size() > 64u) return false; for (unsigned char c : s) if (c < 0x21u || c > 0x7Eu) return false; return true; }
bool IsSafeMsg(const std::string& s, std::size_t cap) noexcept { if (s.empty() || s.size() > cap) return false; for (unsigned char c : s) if (c < 0x20u || c == 0x7Fu) return false; return true; }
bool ReqStr(const nlohmann::json& j, const char* k, std::string& o) { const auto it = j.find(k); return it != j.end() && it->is_string() && (o = it->get<std::string>(), true); }
bool OptSafeStr(const nlohmann::json& j, const char* k, const char* def, std::string& o) { const auto it = j.find(k); return (it == j.end()) ? (o = def, true) : (it->is_string() && (o = it->get<std::string>(), IsSafeIpcId(o))); }
bool ReqBool(const nlohmann::json& j, const char* k, bool& o) noexcept { const auto it = j.find(k); return it != j.end() && it->is_boolean() && (o = it->get<bool>(), true); }
bool OptBool(const nlohmann::json& j, const char* k, bool def, bool& o) noexcept { const auto it = j.find(k); return (it == j.end()) ? (o = def, true) : (it->is_boolean() && (o = it->get<bool>(), true)); }
bool ReqFin(const nlohmann::json& j, const char* k, double& o) noexcept { const auto it = j.find(k); return it != j.end() && it->is_number() && (o = it->get<double>(), std::isfinite(o)); }
bool OptFin(const nlohmann::json& j, const char* k, double def, double& o) noexcept { return (j.find(k) == j.end()) ? (o = def, true) : ReqFin(j, k, o); }
bool ReqU64(const nlohmann::json& j, const char* k, uint64_t& o) noexcept {
    const auto it = j.find(k); return it != j.end() && it->is_number_integer() && (it->is_number_unsigned() ? (o = it->get<uint64_t>(), true) : (it->get<int64_t>() >= 0 && (o = static_cast<uint64_t>(it->get<int64_t>()), true)));
}
template <std::size_t N> bool ReqArr(const nlohmann::json& j, const char* k, std::array<double, N>& o) noexcept {
    const auto it = j.find(k); if (it == j.end() || !it->is_array() || it->size() != N) return false;
    for (std::size_t i = 0; i < N; ++i) { if (!(*it)[i].is_number() || !std::isfinite((*it)[i].get<double>())) return false; o[i] = (*it)[i].get<double>(); } return true;
}
template <std::size_t N> bool ReqArrSeq(const nlohmann::json& j, const char* k, std::size_t lo, std::size_t hi, std::vector<std::array<double, N>>& o) {
    const auto it = j.find(k); if (it == j.end() || !it->is_array() || it->size() < lo || it->size() > hi) return false;
    o.clear(); o.reserve(it->size()); for (const auto& e : *it) { std::array<double, N> a{}; if (!ReqArr<N>(nlohmann::json{{"v", e}}, "v", a)) return false; o.push_back(a); } return true;
}
double MaxDiff11(const std::array<double, 11>& a, const std::array<double, 11>& b) noexcept { double m = 0.0; for (std::size_t i = 0; i < 11u; ++i) m = std::max(m, std::fabs(a[i] - b[i])); return m; }
bool ParseLogType(const std::string& s, planning::LogbookMessageType& o) noexcept {
    static const char* const k[] = {"STATUS", "NOTIFICATION", "ACKNOWLEDGEMENT", "WAIT", "DIALOG", "ERROR_MSG"};
    for (unsigned i = 0; i < 6u; ++i) if (s == k[i]) { o = static_cast<planning::LogbookMessageType>(i); return true; } return false;
}
bool ParseLogClass(const std::string& s, planning::LogbookUserClass& o) noexcept { return (s == "USER" && (o = planning::LogbookUserClass::USER, true)) || (s == "EXPERT" && (o = planning::LogbookUserClass::EXPERT, true)) || (s == "INTERNAL" && (o = planning::LogbookUserClass::INTERNAL, true)); }
bool ParseSubmitOp(const std::string& s, planning::SubmitRuleOp& o) noexcept {
    static const char* const k[] = {"COPY_IN", "NOT_IN", "AND_IN", "OR_IN", "SET_CONST", "REQUEST_ROB_STOP"};
    for (unsigned i = 0; i < 6u; ++i) if (s == k[i]) { o = static_cast<planning::SubmitRuleOp>(i); return true; } return false;
}
bool ParseStopMode(const std::string& s, planning::SubmitStopMode& o) noexcept { return (s == "NONE" && (o = planning::SubmitStopMode::NONE, true)) || (s == "RAMP_DOWN" && (o = planning::SubmitStopMode::RAMP_DOWN, true)) || (s == "PATH_MAINTAINING" && (o = planning::SubmitStopMode::PATH_MAINTAINING, true)); }
bool ParseSkillKind(const std::string& s, planning::TypedSkillKind& o) noexcept { return (s == "MACHINE_TEND_PICK_PLACE" && (o = planning::TypedSkillKind::MACHINE_TEND_PICK_PLACE, true)) || (s == "POSTWELD_LASER_INSPECT_SWEEP" && (o = planning::TypedSkillKind::POSTWELD_LASER_INSPECT_SWEEP, true)) || (s == "APPROVED_CAP_REWORK_PASS" && (o = planning::TypedSkillKind::APPROVED_CAP_REWORK_PASS, true)); }
IpcErrorCode MapMotErr(jobs::MotionStatus s) noexcept {
    if (s == jobs::MotionStatus::UNCONFIGURED) return IpcErrorCode::NOT_READY; if (s == jobs::MotionStatus::BUSY) return IpcErrorCode::BUSY;
    if (s == jobs::MotionStatus::UNSUPPORTED_MODE || s == jobs::MotionStatus::MODE_FORBIDDEN) return IpcErrorCode::MODE_FORBIDDEN;
    if (s == jobs::MotionStatus::IK_FAILED || s == jobs::MotionStatus::PLAN_FAILED || s == jobs::MotionStatus::SAFETY_REJECTED) return IpcErrorCode::PREFLIGHT_FAILED;
    return (s == jobs::MotionStatus::FAULT_LATCHED) ? IpcErrorCode::FAULT_LATCHED : ((s == jobs::MotionStatus::LOG_ERROR) ? IpcErrorCode::LOG_ERROR : IpcErrorCode::INVALID_PAYLOAD);
}
std::string FixedPodStr(const char* p, std::size_t n) { std::size_t l = 0; while (l < n && p[l] != '\0') ++l; return std::string(p, l); }
bool InvalidatesBeadOrSkill(const std::string& r) noexcept {
    static const char* const k[] = {"SELECT_ACTIVE_TOOL", "UPSERT_TOOL", "CONFIGURE_TOOL_PAYLOAD", "FINISH_CALIBRATION", "CALIBRATE_TCP_ORIENTATION_ABC", "CALIBRATE_BASE_INDIRECT_4PT", "FINISH_BASE_CALIBRATION", "CALIBRATE_EXTERNAL_ROOT_4PIN", "START_POSITIONER_CALIB", "FINISH_POSITIONER_CALIB", "CONFIGURE_WORKSPACE_ZONES", "REVIEW_WORKPIECE_POSE", "SCAN_START", "LOCATE_WORKPIECE_6D", "EXTRACT_CAD_WELD_SEAMS", "ANALYZE_CURVED_WELD_GROOVE", "LOAD_JOB", "IMPORT_WELD_JOB", "PLAN_CONTINUOUS_WELD_JOB", "PLAN_RTCP_WELD_JOB", "OPTIMIZE_RTCP_WELD_JOB", "PLAN_MULTISEAM_WELD_JOB", "PLAN_SPLINE_MULTIPASS_WELD_JOB"};
    for (const char* s : k) if (r == s) return true; return false;
}
}  // namespace
Wave8CellOpsCoordinator::Wave8CellOpsCoordinator(CellSharedContext& ctx) : ctx_(ctx) { (void)robotcore::safety::InitCycleTimingWindow(rt_win_, 1000000ULL); }
void Wave8CellOpsCoordinator::ClearBeadState() noexcept { has_bead_proposal_ = has_accepted_rework_ = bead_reject_latched_ = false; pending_bead_ = {}; accepted_bead_ = {}; bead_review_status_ = "none"; }
void Wave8CellOpsCoordinator::CancelActiveSkill(bool preflighted_only) noexcept {
    const auto st = skill_runner_.Snapshot().state;
    if (st == planning::SkillLifecycleState::PREFLIGHTED || (!preflighted_only && (st == planning::SkillLifecycleState::RUNNING || st == planning::SkillLifecycleState::PAUSED_PATH_BRAKE))) { (void)skill_runner_.CancelSkill(); rework_rtcp_skill_ = false; }
    if (!preflighted_only && active_skill_out_mask64_ != 0ULL) { active_skill_out_mask64_ = 0ULL; (void)submit_.UpdateRobotJobOutMask(0ULL); }
}
void Wave8CellOpsCoordinator::NotifyJobEnded() noexcept {
    rework_rtcp_skill_ = false; if (skill_runner_.Snapshot().state == planning::SkillLifecycleState::RUNNING) (void)skill_runner_.MarkCompleted();
    if (active_skill_out_mask64_ != 0ULL) { active_skill_out_mask64_ = 0ULL; (void)submit_.UpdateRobotJobOutMask(0ULL); }
}
void Wave8CellOpsCoordinator::CutActiveMotionOnGateDrop(const char* reason) noexcept { ctx_.CutCellMotion(reason, 0); CancelActiveSkill(false); }
void Wave8CellOpsCoordinator::SyncModelLogbookAndTiming(const std::string& active_model_id) noexcept try {
    auto wb = ctx_.AccessWave8(active_model_id);
    if (!wb.configured) { synced_model_id_.clear(); logbook_corrupt_ = false; if (rt_win_.count == 0u) (void)robotcore::safety::RecordCycleTimingNs(rt_win_, 1000000ULL, 15000ULL, false); return; }
    const auto io = wb.runner.ReadIoState();
    const bool faulted = wb.runner.State() == jobs::RunnerState::FAULT_LATCHED || io.estop_active || io.drive_fault_active || io.drive_fault_pin_active || io.drive_fault_latched || (wb.weld != nullptr && wb.weld->IsWeldFaultLatched());
    const bool rtcp_halted = rework_rtcp_skill_ && wb.pos != nullptr && (wb.pos->JobState() == RtcpJobState::STOPPED || wb.pos->JobState() == RtcpJobState::ABORTED);
    if (faulted || rtcp_halted) CancelActiveSkill(false);
    else if (wb.runner.State() == jobs::RunnerState::IDLE && (wb.pos == nullptr || !wb.pos->IsRtcpJobActive())) NotifyJobEnded();
    const uint64_t cyc_ns = std::max<uint64_t>(100000ULL, wb.runner.Package().safety.cycle_ns);
    if (rt_win_.target_period_ns != cyc_ns) (void)robotcore::safety::InitCycleTimingWindow(rt_win_, cyc_ns);
    const uint64_t t0 = (wb.logger != nullptr) ? wb.logger->NowNs() : dataplane::DefaultMonotonicNowNs();
    (void)robotcore::rt::ProbeRtPlatform();
    const uint64_t t1 = (wb.logger != nullptr) ? wb.logger->NowNs() : dataplane::DefaultMonotonicNowNs();
    if (t1 != last_timing_sample_ns_) { (void)robotcore::safety::RecordCycleTimingNs(rt_win_, cyc_ns, std::clamp<uint64_t>((t1 >= t0) ? (t1 - t0) : 500ULL, 200ULL, cyc_ns / 2ULL), false); last_timing_sample_ns_ = t1; }
    if (active_model_id == synced_model_id_) return;
    synced_model_id_ = active_model_id; logbook_corrupt_ = false; last_log_code_.clear(); last_log_msg_.clear();
    const auto lbp = wb.tools_root / "logbook" / active_model_id / "logbook_v1.json"; std::error_code ec;
    if (!std::filesystem::exists(lbp, ec)) { if (ec) logbook_corrupt_ = true; else logbook_ = planning::StructuredLogbookEngine(512); return; }
    planning::StructuredLogbookEngine loaded(512);
    if (loaded.LoadFromDisk(lbp) != planning::LogbookStatus::OK) { logbook_corrupt_ = true; return; }
    logbook_ = std::move(loaded); const auto q = logbook_.Query(nullptr, 1u); if (!q.empty()) { last_log_code_ = q.back().code; last_log_msg_ = q.back().message; }
} catch (...) { logbook_corrupt_ = true; synced_model_id_.clear(); }

bool Wave8CellOpsCoordinator::SyncAndCheckLogbookHealthy(const std::string& active_model_id) noexcept try {
    SyncModelLogbookAndTiming(active_model_id);
    if (logbook_corrupt_) return false;
    const auto wb = ctx_.AccessWave8(active_model_id);
    if (!wb.configured) return false;
    const auto lbp = wb.tools_root / "logbook" / active_model_id / "logbook_v1.json";
    std::error_code ec;
    if (!std::filesystem::exists(lbp, ec)) { if (ec) { logbook_corrupt_ = true; return false; } return true; }
    const bool is_reg = std::filesystem::is_regular_file(lbp, ec);
    if (ec) { logbook_corrupt_ = true; return false; }
    if (is_reg) {
        planning::StructuredLogbookEngine chk(512);
        if (chk.LoadFromDisk(lbp) != planning::LogbookStatus::OK) { logbook_corrupt_ = true; return false; }
        logbook_ = std::move(chk);
        const auto q = logbook_.Query(nullptr, 1u);
        if (!q.empty()) { last_log_code_ = q.back().code; last_log_msg_ = q.back().message; }
    }
    return true;
} catch (...) { logbook_corrupt_ = true; return false; }

bool Wave8CellOpsCoordinator::PreflightMotionAndJobGate(const std::string& active_model_id, bool, IpcErrorCode& out_err, std::string& out_det) {
    SyncModelLogbookAndTiming(active_model_id);
    if (logbook_corrupt_) { out_err = IpcErrorCode::IO_ERROR; out_det = "corrupt_structured_logbook"; return false; }
    const auto& ss = submit_.Snapshot();
    if (ss.rob_stopped) { out_err = IpcErrorCode::PREFLIGHT_FAILED; out_det = "submit_rob_stop_latched"; return false; }
    if (ss.has_output_conflict) { out_err = IpcErrorCode::PREFLIGHT_FAILED; out_det = "submit_output_conflict"; return false; }
    if (cia402_armed_ && !cia402_.Snapshot().operation_enabled) { out_err = IpcErrorCode::PREFLIGHT_FAILED; out_det = "cia402_drive_not_operation_enabled"; return false; }
    if (bead_reject_latched_) { out_err = IpcErrorCode::PREFLIGHT_FAILED; out_det = "bead_reject_defect_unacknowledged"; return false; }
    if (has_bead_proposal_) { out_err = IpcErrorCode::PREFLIGHT_FAILED; out_det = "bead_inspection_pending_operator_review"; return false; }
    return true;
}

void Wave8CellOpsCoordinator::OnPostCommandAccepted(const std::string& req_type) noexcept {
    try {
        if (req_type == "SELECT_ROBOT_MODEL") { synced_model_id_.clear(); ClearBeadState(); cia402_armed_ = false; cia402_ = {}; CancelActiveSkill(false); }
        else if (req_type == "JOG_STOP" || req_type == "STOP_JOB" || req_type == "WELD_ARC_STOP") CancelActiveSkill(false);
        else if (InvalidatesBeadOrSkill(req_type)) {
            CancelActiveSkill(true);
            if (!bead_reject_latched_) { has_bead_proposal_ = has_accepted_rework_ = false; pending_bead_ = {}; accepted_bead_ = {}; if (bead_review_status_ == "proposal") bead_review_status_ = "none"; }
        }
    } catch (...) {}
}

bool Wave8CellOpsCoordinator::TryInterceptCommand(const IpcEnvelope& req, const std::string& active_model_id, int64_t ts_ms, IpcEnvelope& out_resp, IpcErrorCode& out_err) {
    try {
        const auto& t = req.type; const auto& p = req.payload; const auto& cid = req.correlation_id;
        if (t != "GET_WAVE8_CELL_OPS_STATE" && t != "QUERY_LOGBOOK" && t != "CONFIGURE_LOGBOOK_FILTER" && t != "CONFIGURE_SUBMIT_TASK" && t != "CONTROL_SUBMIT_STATE" &&
            t != "STEP_CIA402_DRIVE_STATE" && t != "GET_RT_QUALIFICATION_SNAPSHOT" && t != "INSPECT_POSTWELD_BEAD" && t != "REVIEW_BEAD_INSPECTION" && t != "EXECUTE_TYPED_SKILL" && t != "STOP_JOB") return false;
        SyncModelLogbookAndTiming(active_model_id); auto wb = ctx_.AccessWave8(active_model_id);
        const auto cur_sk = skill_runner_.Snapshot().state;
        if (t == "STOP_JOB" && (rework_rtcp_skill_ || (cur_sk != planning::SkillLifecycleState::PREFLIGHTED && cur_sk != planning::SkillLifecycleState::RUNNING && cur_sk != planning::SkillLifecycleState::PAUSED_PATH_BRAKE))) return false;
        const bool cell_idle = wb.runner.State() == jobs::RunnerState::IDLE && !IsActiveJob(wb.jobs.State()) && (wb.pos == nullptr || !wb.pos->IsRtcpJobActive()) && (wb.weld == nullptr || wb.weld->ProcessController().State() == welding::WeldState::IDLE);
        auto fail = [&](IpcErrorCode c, const std::string& d) { out_err = c; out_resp = {"ipc/1.0", "ERROR", cid, ts_ms, {{"ok", false}, {"error_code", ToString(c)}, {"detail", d}}}; return true; };
        auto ok_env = [&](const char* tp, nlohmann::json body) { out_err = IpcErrorCode::NONE; body["ok"] = true; out_resp = {"ipc/1.0", tp, cid, ts_ms, std::move(body)}; return true; };
        auto log_op = [&](const char* ev, const char* act, const std::string& rsn, double delta = 0.0) { return wb.logger == nullptr || !wb.logger->IsOpen() || wb.logger->LogOperatorEvent({0, ev, "", "", act, rsn, cid, -1, delta}) == dataplane::LogStatus::OK; };
        auto append_lb = [&](planning::LogbookMessageType tp, planning::LogbookUserClass cls, const std::string& code, const std::string& mod, const std::string& msg, bool prot) {
            if (logbook_corrupt_ || !wb.configured) return true;
            const auto ls = logbook_.Append(std::max<int64_t>(0, ts_ms), tp, cls, code, mod, msg, prot);
            if (ls == planning::LogbookStatus::BUFFER_FULL_PROTECTED) return true;
            if (ls != planning::LogbookStatus::OK) return false;
            last_log_code_ = code; last_log_msg_ = msg; return logbook_.SaveToDisk(wb.tools_root / "logbook" / active_model_id / "logbook_v1.json") == planning::LogbookStatus::OK;
        };
        const auto plat = robotcore::rt::ProbeRtPlatform();
        robotcore::safety::RtCycleTimingStatsPod rt_stats{}; (void)robotcore::safety::ComputeCycleTimingStats(rt_win_, rt_stats);
        robotcore::rt::RtQualificationGatePod rt_gate{}; rt_gate.require_preempt_rt_host = true;
        const auto rt_verdict = robotcore::rt::EvaluateRtQualificationGate(plat, rt_stats, rt_gate);

        if (t == "GET_WAVE8_CELL_OPS_STATE") {
            const auto& ss = submit_.Snapshot(); const auto& cs = cia402_.Snapshot(); const auto& sk = skill_runner_.Snapshot();
            const auto& br = (has_bead_proposal_ || bead_reject_latched_) ? pending_bead_ : accepted_bead_;
            return ok_env("WAVE8_CELL_OPS_STATE", {{"configured", wb.configured}, {"perception_configured", !wb.perception_ep.empty()}, {"perception_online", wb.perception_online}, {"logbook_corrupt", logbook_corrupt_}, {"logbook_size", logbook_.Size()}, {"logbook_protected_count", logbook_.ProtectedCount()}, {"logbook_evicted_count", logbook_.EvictedNonErrorCount()},
                {"logbook_overrun_rejected_count", logbook_.OverrunRejectedCount()}, {"logbook_filter_mask", logbook_.Filter().enabled_mask}, {"logbook_revision", logbook_.Revision()}, {"last_logbook_code", last_log_code_}, {"last_logbook_message", last_log_msg_}, {"submit_state", planning::ToString(ss.state)}, {"submit_rule_count", submit_.Rules().size()}, {"rob_stop_latched", ss.rob_stopped}, {"latched_stop_mode", planning::ToString(ss.latched_stop_mode)},
                {"submit_has_conflict", ss.has_output_conflict}, {"submit_conflict_mask64", ss.conflict_out_mask64}, {"submit_out_values_mask64", ss.out_values_mask64}, {"submit_cycle_count", ss.cycle_count}, {"cia402_armed", cia402_armed_}, {"cia402_state", planning::ToString(cs.state)}, {"cia402_statusword", cs.statusword_0x6041}, {"cia402_controlword", cs.last_controlword_0x6040}, {"cia402_operation_enabled", cs.operation_enabled}, {"cia402_fault_latched", cs.fault_latched},
                {"host_os", FixedPodStr(plat.host_os.data(), plat.host_os.size())}, {"preempt_rt_detected", plat.preempt_rt_detected}, {"hard_rt_qualified", rt_verdict.hard_rt_qualified}, {"timing_tier_passed", rt_verdict.timing_tier_passed}, {"rt_qual_failure_mask", rt_verdict.failure_mask}, {"rt_total_cycles", rt_stats.total_cycles}, {"rt_p99_jitter_ns", rt_stats.p99_jitter_ns}, {"rt_max_jitter_ns", rt_stats.max_jitter_ns},
                {"has_bead_proposal", has_bead_proposal_}, {"bead_review_status", bead_review_status_}, {"bead_reject_latched", bead_reject_latched_}, {"bead_proposal_id", br.proposal_id}, {"bead_seam_id", br.seam_id}, {"bead_workpiece_frame_id", br.workpiece_frame_id}, {"bead_quality_class", br.quality_class}, {"bead_rework_permitted", has_bead_proposal_ ? br.rework_permitted : has_accepted_rework_},
                {"bead_defect_reason", br.defect_reason}, {"bead_travel_trim_ratio", br.rework_travel_trim_ratio}, {"bead_wire_trim_ratio", br.rework_wire_trim_ratio}, {"bead_confidence", br.confidence}, {"active_skill_id", sk.skill_id}, {"active_skill_kind", planning::ToString(sk.kind)}, {"skill_lifecycle_state", planning::ToString(sk.state)}, {"skill_arc_enabled", sk.arc_enabled && jobs::AllowsLiveWeldArc(wb.runner.Mode())}, {"skill_trim_clamped", sk.trim_clamped}, {"skill_total_steps", sk.total_steps}, {"skill_max_tcp_speed_mm_s", sk.max_tcp_speed_mm_s}});
        }
        if (t == "GET_RT_QUALIFICATION_SNAPSHOT") {
            robotcore::rt::RtQualificationGatePod qg = rt_gate;
            if ((p.contains("min_total_cycles") && (!ReqU64(p, "min_total_cycles", qg.min_total_cycles) || qg.min_total_cycles == 0ULL)) || (p.contains("max_p99_jitter_ns") && (!ReqU64(p, "max_p99_jitter_ns", qg.max_p99_jitter_ns) || qg.max_p99_jitter_ns == 0ULL))) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_rt_gate_args");
            qg.require_preempt_rt_host = true; const auto qv = robotcore::rt::EvaluateRtQualificationGate(plat, rt_stats, qg);
            return ok_env("RT_QUALIFICATION_SNAPSHOT", {{"host_os", FixedPodStr(plat.host_os.data(), plat.host_os.size())}, {"kernel_release", FixedPodStr(plat.kernel_release.data(), plat.kernel_release.size())}, {"preempt_rt_detected", plat.preempt_rt_detected}, {"mlockall_active", plat.mlockall_active}, {"rt_priority_active", plat.rt_priority_active}, {"hard_rt_qualified", qv.hard_rt_qualified},
                {"timing_tier_passed", qv.timing_tier_passed}, {"failure_mask", qv.failure_mask}, {"failure_count", qv.failure_count}, {"total_cycles", rt_stats.total_cycles}, {"sample_count", rt_stats.sample_count}, {"overrun_cycles", rt_stats.overrun_cycles}, {"p50_period_ns", rt_stats.p50_period_ns}, {"p99_period_ns", rt_stats.p99_period_ns}, {"p99_jitter_ns", rt_stats.p99_jitter_ns}, {"max_jitter_ns", rt_stats.max_jitter_ns}, {"p99_work_ns", rt_stats.p99_work_ns}, {"max_work_ns", rt_stats.max_work_ns}});
        }
        if (!wb.configured) return fail(IpcErrorCode::NOT_READY, "unconfigured");
        if (t == "STOP_JOB") { const std::string sid = skill_runner_.Snapshot().skill_id; CutActiveMotionOnGateDrop("stop_skill"); if (!log_op("skill_stopped", "stop_job", sid)) return fail(IpcErrorCode::LOG_ERROR, "operator_event_log_failed"); return ok_env("JOB_STOPPED", {{"job_id", sid}, {"job_state", "STOPPED"}}); }
        if (t == "QUERY_LOGBOOK") {
            if (logbook_corrupt_) return fail(IpcErrorCode::IO_ERROR, "corrupt_structured_logbook");
            uint64_t max_r = 64ULL, fmask = logbook_.Filter().enabled_mask;
            if ((p.contains("max_results") && (!ReqU64(p, "max_results", max_r) || max_r == 0ULL || max_r > 256ULL)) || (p.contains("filter_mask") && (!ReqU64(p, "filter_mask", fmask) || fmask > 0x3FFFFULL))) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_query_logbook_args");
            planning::LogbookFilter6x3 cf{static_cast<uint32_t>(fmask)}; const auto rows = logbook_.Query(p.contains("filter_mask") ? &cf : nullptr, static_cast<std::size_t>(max_r));
            nlohmann::json arr = nlohmann::json::array();
            for (const auto& e : rows) arr.push_back({{"seq", e.seq}, {"epoch_ms", e.epoch_ms}, {"kss_timestamp", e.kss_timestamp}, {"type", planning::ToString(e.type)}, {"user_class", planning::ToString(e.user_class)}, {"code", e.code}, {"module_name", e.module_name}, {"message", e.message}, {"safety_protected", e.safety_protected}});
            return ok_env("LOGBOOK_ENTRIES", {{"entries", std::move(arr)}, {"total_size", logbook_.Size()}, {"protected_count", logbook_.ProtectedCount()}, {"filter_mask", fmask}});
        }
        if (t == "CONFIGURE_LOGBOOK_FILTER") {
            if (logbook_corrupt_) return fail(IpcErrorCode::IO_ERROR, "corrupt_structured_logbook");
            if (!p.contains("enabled_mask") && !p.contains("append_entry")) return fail(IpcErrorCode::INVALID_PAYLOAD, "missing_logbook_filter_or_entry");
            uint64_t fmask = logbook_.Filter().enabled_mask;
            if (p.contains("enabled_mask") && (!ReqU64(p, "enabled_mask", fmask) || fmask > 0x3FFFFULL)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_enabled_mask");
            if (p.contains("append_entry")) {
                const auto& ae = p["append_entry"]; std::string ts_s, cs_s, code, mod, msg; planning::LogbookMessageType ltp{}; planning::LogbookUserClass lcls{}; bool prot = false;
                if (!ae.is_object() || !ReqStr(ae, "type", ts_s) || !ParseLogType(ts_s, ltp) || !ReqStr(ae, "user_class", cs_s) || !ParseLogClass(cs_s, lcls) || !ReqStr(ae, "code", code) || !IsSafeIpcId(code) || !ReqStr(ae, "module_name", mod) || !IsSafeIpcId(mod) || !ReqStr(ae, "message", msg) || !IsSafeMsg(msg, 240u) || !OptBool(ae, "safety_protected", false, prot)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_append_entry");
                if (const auto ls = logbook_.Append(std::max<int64_t>(0, ts_ms), ltp, lcls, code, mod, msg, prot); ls != planning::LogbookStatus::OK) return fail((ls == planning::LogbookStatus::INVALID_ARGUMENT) ? IpcErrorCode::INVALID_PAYLOAD : IpcErrorCode::PREFLIGHT_FAILED, planning::ToString(ls));
                last_log_code_ = code; last_log_msg_ = msg;
            }
            if (p.contains("enabled_mask")) logbook_.SetFilter({static_cast<uint32_t>(fmask)});
            if (logbook_.SaveToDisk(wb.tools_root / "logbook" / active_model_id / "logbook_v1.json") != planning::LogbookStatus::OK) return fail(IpcErrorCode::IO_ERROR, "logbook_save_failed");
            if (!log_op("logbook_filter_configured", "configure_logbook_filter", last_log_code_, static_cast<double>(logbook_.Filter().enabled_mask))) return fail(IpcErrorCode::LOG_ERROR, "operator_event_log_failed");
            return ok_env("LOGBOOK_FILTER_CONFIGURED", {{"filter_mask", logbook_.Filter().enabled_mask}, {"total_size", logbook_.Size()}, {"protected_count", logbook_.ProtectedCount()}, {"revision", logbook_.Revision()}});
        }
        if (t == "CONTROL_SUBMIT_STATE") {
            std::string act; if (!ReqStr(p, "action", act)) return fail(IpcErrorCode::INVALID_PAYLOAD, "missing_submit_action");
            if (act == "start") { if (submit_.Snapshot().has_output_conflict || submit_.Start() != planning::SubmitStatus::OK) return fail(IpcErrorCode::PREFLIGHT_FAILED, submit_.Snapshot().has_output_conflict ? "submit_output_conflict" : "submit_cannot_start_in_error_state"); }
            else if (act == "stop") submit_.Stop();
            else if (act == "deselect" || act == "clear_error") {
                if (wb.runner.Mode() != jobs::OperationMode::MANUAL_T1) return fail(IpcErrorCode::MODE_FORBIDDEN, "submit_reset_requires_manual_t1");
                if (!cell_idle) return fail(IpcErrorCode::BUSY, "submit_reset_requires_cell_idle");
                if (act == "deselect") submit_.Deselect(); else submit_.ClearError();
            } else if (act == "step") {
                uint64_t din = 0ULL; std::string sm_s = "NONE"; planning::SubmitStopMode plc_sm = planning::SubmitStopMode::NONE;
                if (!ReqU64(p, "digital_in_mask64", din) || (p.contains("plc_stop_req") && (!ReqStr(p, "plc_stop_req", sm_s) || !ParseStopMode(sm_s, plc_sm)))) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_submit_step_args");
                if (const auto st = submit_.StepCycle(din, plc_sm); st != planning::SubmitStatus::OK && st != planning::SubmitStatus::NOT_RUNNING) return fail(IpcErrorCode::PREFLIGHT_FAILED, planning::ToString(st));
                if (submit_.Snapshot().rob_stopped) { CutActiveMotionOnGateDrop("submit_rob_stop"); (void)append_lb(planning::LogbookMessageType::STATUS, planning::LogbookUserClass::USER, "SPS_ROB_STOP", "SUBMIT", "RobStopLatch asserted", false); }
            } else return fail(IpcErrorCode::INVALID_PAYLOAD, "unknown_submit_action");
            if (!log_op("submit_state_updated", "control_submit_state", act)) return fail(IpcErrorCode::LOG_ERROR, "operator_event_log_failed");
            const auto& ss = submit_.Snapshot();
            return ok_env("SUBMIT_STATE_UPDATED", {{"submit_state", planning::ToString(ss.state)}, {"rob_stop_latched", ss.rob_stopped}, {"latched_stop_mode", planning::ToString(ss.latched_stop_mode)}, {"submit_out_values_mask64", ss.out_values_mask64}, {"cycle_count", ss.cycle_count}});
        }
        if (t == "STEP_CIA402_DRIVE_STATE") {
            uint64_t cw = 0ULL; bool dc_ok = true, arm = true, sim_flt = false;
            if (!ReqU64(p, "controlword_0x6040", cw) || cw > 65535ULL || !OptBool(p, "dc_bus_ready", true, dc_ok) || !OptBool(p, "arm_supervision", true, arm) || !OptBool(p, "sim_hw_fault_pin", false, sim_flt)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_cia402_args");
            const auto io = wb.runner.ReadIoState(); const bool hw_flt = io.drive_fault_pin_active || io.drive_fault_active || sim_flt;
            if (!arm) {
                if (wb.runner.Mode() != jobs::OperationMode::MANUAL_T1 || cia402_.Snapshot().fault_latched || hw_flt || io.estop_active) return fail(IpcErrorCode::MODE_FORBIDDEN, "disarm_cia402_requires_t1_idle_unfaulted");
                if (!cell_idle) return fail(IpcErrorCode::BUSY, "disarm_cia402_requires_cell_idle");
            }
            const auto sn = cia402_.Step(static_cast<uint16_t>(cw), hw_flt, io.estop_active, dc_ok);
            cia402_armed_ = arm; if (cia402_armed_ && !sn.operation_enabled) CutActiveMotionOnGateDrop("cia402_not_op_enabled");
            if (sn.fault_latched) (void)append_lb(planning::LogbookMessageType::ERROR_MSG, planning::LogbookUserClass::USER, "CIA402_FAULT", "DRIVE", "CiA-402 drive fault latched", true);
            if (!log_op("cia402_drive_stepped", "step_cia402_drive", planning::ToString(sn.state), static_cast<double>(sn.statusword_0x6041))) return fail(IpcErrorCode::LOG_ERROR, "operator_event_log_failed");
            return ok_env("CIA402_DRIVE_STEPPED", {{"cia402_armed", cia402_armed_}, {"state", planning::ToString(sn.state)}, {"statusword_0x6041", sn.statusword_0x6041}, {"operation_enabled", sn.operation_enabled}, {"fault_latched", sn.fault_latched}, {"shortcut_rejected", sn.shortcut_rejected}, {"reset_edge_accepted", sn.reset_edge_accepted}});
        }

        if (wb.runner.State() == jobs::RunnerState::IDLE) {
            if (const auto hw = wb.runner.StepCycle(); hw != jobs::MotionStatus::OK) { SyncFaultLatchToJobs(wb.runner, wb.jobs); return fail((hw == jobs::MotionStatus::LOG_ERROR) ? IpcErrorCode::LOG_ERROR : IpcErrorCode::FAULT_LATCHED, jobs::ToString(hw)); }
        }
        if (wb.runner.State() == jobs::RunnerState::FAULT_LATCHED || (wb.weld != nullptr && wb.weld->IsWeldFaultLatched())) return fail(IpcErrorCode::FAULT_LATCHED, "FAULT_LATCHED");
        if (!cell_idle) return fail(IpcErrorCode::BUSY, "motion_job_or_weld_active");
        if (logbook_corrupt_ || wb.any_corrupt_reg) return fail(IpcErrorCode::IO_ERROR, logbook_corrupt_ ? "corrupt_structured_logbook" : "corrupt_cell_registry");
        if (!wb.runner.IsHomed()) return fail(IpcErrorCode::NOT_READY, "homing_required");

        if (t == "CONFIGURE_SUBMIT_TASK") {
            if (wb.runner.Mode() != jobs::OperationMode::MANUAL_T1) return fail(IpcErrorCode::MODE_FORBIDDEN, "submit_config_requires_manual_t1");
            if (!p.contains("rules") || !p["rules"].is_array() || p["rules"].size() > 32u) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_submit_rules");
            uint64_t job_mask = active_skill_out_mask64_; if (p.contains("robot_job_out_mask64") && !ReqU64(p, "robot_job_out_mask64", job_mask)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_job_out_mask");
            std::vector<planning::SubmitIoRule> rules; rules.reserve(p["rules"].size());
            for (const auto& jr : p["rules"]) {
                planning::SubmitIoRule r{}; std::string ops, sms = "NONE"; uint64_t ia = 1, ib = 1;
                if (!jr.is_object() || !ReqStr(jr, "rule_id", r.rule_id) || !ReqStr(jr, "raw_statement", r.raw_statement) || !ReqStr(jr, "op", ops) || !ParseSubmitOp(ops, r.op) || !OptBool(jr, "const_val", false, r.const_val)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_submit_rule_entry");
                uint64_t op_pin = (r.op == planning::SubmitRuleOp::REQUEST_ROB_STOP) ? 0ULL : 1ULL;
                if ((jr.contains("in_a") && (!ReqU64(jr, "in_a", ia) || ia > 64ULL)) || (jr.contains("in_b") && (!ReqU64(jr, "in_b", ib) || ib > 64ULL)) || (jr.contains("target_out_pin") && (!ReqU64(jr, "target_out_pin", op_pin) || op_pin > 64ULL)) ||
                    (jr.contains("stop_mode") && (!ReqStr(jr, "stop_mode", sms) || !ParseStopMode(sms, r.stop_mode)))) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_submit_rule_entry");
                r.in_a = static_cast<uint8_t>(ia); r.in_b = static_cast<uint8_t>(ib); r.target_out_pin = static_cast<uint8_t>(op_pin); rules.push_back(std::move(r));
            }
            const auto st = submit_.ConfigureProgram(rules, job_mask);
            if (st == planning::SubmitStatus::FORBIDDEN_MOTION_OR_SAFETY_WRITE) { (void)append_lb(planning::LogbookMessageType::ERROR_MSG, planning::LogbookUserClass::USER, "SPS_FORBIDDEN", "SUBMIT", "Forbidden motion/safety write in SPS.SUB", true); return fail(IpcErrorCode::MODE_FORBIDDEN, planning::ToString(st)); }
            if (st == planning::SubmitStatus::OUTPUT_CONFLICT) { CancelActiveSkill(true); (void)append_lb(planning::LogbookMessageType::ERROR_MSG, planning::LogbookUserClass::USER, "SPS_OUT_CONFLICT", "SUBMIT", "Shared $OUT conflict in SPS.SUB", true); return fail(IpcErrorCode::PREFLIGHT_FAILED, planning::ToString(st)); }
            if (st != planning::SubmitStatus::OK) return fail(IpcErrorCode::INVALID_PAYLOAD, planning::ToString(st));
            if (!log_op("submit_task_configured", "configure_submit_task", std::to_string(rules.size()), static_cast<double>(submit_.Snapshot().submit_out_mask64))) return fail(IpcErrorCode::LOG_ERROR, "operator_event_log_failed");
            return ok_env("SUBMIT_TASK_CONFIGURED", {{"rule_count", rules.size()}, {"submit_out_mask64", submit_.Snapshot().submit_out_mask64}, {"submit_state", planning::ToString(submit_.Snapshot().state)}});
        }
        if (!jobs::AllowsProgramPreflight(wb.runner.Mode())) return fail(IpcErrorCode::MODE_FORBIDDEN, "unsupported_mode");

        if (t == "INSPECT_POSTWELD_BEAD") {
            if (bead_reject_latched_) return fail(IpcErrorCode::PREFLIGHT_FAILED, "bead_reject_defect_unacknowledged");
            std::string wpf, sid, preset; double st_cnt = 7.0, slen = 120.0, sp_rat = 0.20, nsig = 0.03; bool use_can = false;
            if (!ReqStr(p, "workpiece_frame_id", wpf) || !IsSafeIpcId(wpf) || wpf == "base" || !OptSafeStr(p, "seam_id", "weld_seam_01", sid) || !OptSafeStr(p, "bead_preset", "iso5817_pass", preset) ||
                !OptFin(p, "station_count", 7.0, st_cnt) || std::floor(st_cnt) != st_cnt || st_cnt < 3.0 || st_cnt > 32.0 || !OptFin(p, "seam_length_mm", 120.0, slen) || slen < 10.0 || slen > 5000.0 ||
                !OptFin(p, "spatter_outlier_ratio", 0.20, sp_rat) || sp_rat < 0.0 || sp_rat > 0.45 || !OptFin(p, "noise_sigma_mm", 0.03, nsig) || nsig < 0.0 || nsig > 50.0 || !OptBool(p, "use_canary", false, use_can)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_inspect_bead_args");
            nlohmann::json obstacles = nlohmann::json::array(); if (p.contains("fixture_obstacles")) { if (!p["fixture_obstacles"].is_array() || p["fixture_obstacles"].size() > 64u) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_fixture_obstacles"); obstacles = p["fixture_obstacles"]; }
            if (wb.perception_ep.empty()) { wb.perception_online = false; return fail(IpcErrorCode::NOT_READY, "perception_endpoint_unconfigured"); }
            std::vector<planning::CalibratedFrameEntry> frames; if (const auto fs = wb.frame_reg.ListFrames(frames); fs != planning::CalibrationStatus::OK) return fail(IpcErrorCode::IO_ERROR, planning::ToString(fs));
            bool found_wpf = false; std::array<double, 16> auth_tf = kId4; nlohmann::json farr = nlohmann::json::array();
            for (const auto& f : frames) { if (f.frame_id == wpf && f.parent_id == "base") { found_wpf = true; auth_tf = f.transform_parent_to_frame; } farr.push_back({{"frame_id", f.frame_id}, {"parent_id", f.parent_id}, {"transform_parent_to_frame", f.transform_parent_to_frame}}); }
            if (!found_wpf) return fail(IpcErrorCode::PREFLIGHT_FAILED, "uncalibrated_workpiece_frame");
            const uint64_t cap_ns = std::max<uint64_t>(1ULL, (wb.logger != nullptr) ? wb.logger->NowNs() : dataplane::DefaultMonotonicNowNs());
            const nlohmann::json world_doc = {{"schema_version", "world-snapshot/0.1"}, {"ts_ns", cap_ns}, {"scene_revision", ++wb.job_seq}, {"producer", "robotcontroller"}, {"units", {{"length", "mm"}, {"angle", "rad"}}}, {"frames", std::move(farr)}, {"obstacles", obstacles}};
            planning::ValidatedSceneView pre_scene{}; if (planning::ParseWorldSnapshotForPlanning(world_doc.dump(-1, ' ', false, nlohmann::json::error_handler_t::replace), pre_scene) != planning::CollisionVerdict::CLEAR) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_scene_or_fixture_obstacles");
            ClearBeadState(); CancelActiveSkill(true); ctx_.ResetAllProposalsAndRtcp(ts_ms);
            const auto t0 = std::chrono::steady_clock::now(); auto rem_ms = [&]() { return static_cast<int>(wb.perception_timeout_ms) - static_cast<int>(std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t0).count()); };
            nlohmann::json w_rep, b_rep, b_req{{"workpiece_frame_id", wpf}, {"seam_id", sid}, {"bead_preset", preset}, {"station_count", static_cast<int>(st_cnt)}, {"seam_length_mm", slen}, {"spatter_outlier_ratio", sp_rat}, {"noise_sigma_mm", nsig}, {"use_canary", use_can}};
            if (p.contains("stations")) b_req["stations"] = p["stations"];
            if (!ctx_.CallPerceptionIpc("SET_WORLD_SNAPSHOT", cid + "-ws", ts_ms, {{"world_snapshot", world_doc}}, rem_ms(), w_rep) || w_rep.value("type", "") != "WORLD_SNAPSHOT_ACK") return fail(w_rep.empty() ? IpcErrorCode::IO_ERROR : IpcErrorCode::PREFLIGHT_FAILED, w_rep.empty() ? "perception_unavailable" : "perception_rejected_world_snapshot");
            if (!ctx_.CallPerceptionIpc("INSPECT_WELD_BEAD", cid, ts_ms, b_req, rem_ms(), b_rep)) return fail(IpcErrorCode::IO_ERROR, "perception_unavailable");
            if (b_rep.value("type", "") != "WELD_BEAD_INSPECTION" || !b_rep["payload"].contains("weld_bead_inspection") || !b_rep["payload"]["weld_bead_inspection"].is_object() || !b_rep["payload"].contains("world_snapshot") || !b_rep["payload"]["world_snapshot"].is_object()) return fail(IpcErrorCode::PREFLIGHT_FAILED, "perception_inspect_bead_failed");
            const auto& bp = b_rep["payload"]["weld_bead_inspection"]; std::string rst; BeadInspectionRecord rec{}; std::array<double, 16> inv_tf{}; double inv_err = 0.0; std::vector<std::array<double, 3>> kw, kb, rkb;
            if (!ReqStr(bp, "review_status", rst) || rst != "proposal" || !ReqStr(bp, "proposal_id", rec.proposal_id) || !IsSafeIpcId(rec.proposal_id) || !ReqStr(bp, "seam_id", rec.seam_id) || !IsSafeIpcId(rec.seam_id) || !ReqStr(bp, "workpiece_frame_id", rec.workpiece_frame_id) || rec.workpiece_frame_id != wpf ||
                !ReqStr(bp, "quality_class", rec.quality_class) || (rec.quality_class != "PASS_QUALITY" && rec.quality_class != "REWORK_CAP_PROPOSAL" && rec.quality_class != "REJECT_DEFECT") ||
                !ReqBool(bp, "rework_permitted", rec.rework_permitted) || !OptBool(bp, "trim_clamped", false, rec.trim_clamped) || !ReqStr(bp, "defect_reason", rec.defect_reason) || !IsSafeMsg(rec.defect_reason, 240u) ||
                !ReqStr(bp, "model_id", rec.model_id) || !IsSafeIpcId(rec.model_id) || !ReqStr(bp, "model_version", rec.model_version) || !IsPrintVer(rec.model_version) || !ReqU64(bp, "ts_ns", rec.ts_ns) || rec.ts_ns == 0ULL ||
                !ReqU64(bp, "scene_revision", rec.scene_revision) || rec.scene_revision != pre_scene.scene_revision || !ReqFin(bp, "total_arc_length_mm", rec.total_arc_length_mm) || rec.total_arc_length_mm < 2.0 ||
                !ReqFin(bp, "rework_travel_trim_ratio", rec.rework_travel_trim_ratio) || !ReqFin(bp, "rework_wire_trim_ratio", rec.rework_wire_trim_ratio) || std::fabs(rec.rework_travel_trim_ratio) > 0.20 + 1.0e-9 || std::fabs(rec.rework_wire_trim_ratio) > 0.20 + 1.0e-9 ||
                !ReqFin(bp, "confidence", rec.confidence) || rec.confidence < 0.0 || rec.confidence > 1.0 || !ReqArr<16>(bp, "T_base_workpiece", rec.t_base_workpiece) || !adapters::VerifyRigidTransformAndInverse(rec.t_base_workpiece, inv_tf, inv_err) ||
                !ReqArrSeq<3>(bp, "spline_knots_wp_mm", 3u, 64u, kw) || !ReqArrSeq<3>(bp, "spline_knots_base_mm", kw.size(), kw.size(), kb)) return fail(IpcErrorCode::PREFLIGHT_FAILED, "invalid_or_untrusted_bead_inspection");
            for (std::size_t i = 0; i < 16u; ++i) if (std::fabs(rec.t_base_workpiece[i] - auth_tf[i]) > 1.0e-3) return fail(IpcErrorCode::PREFLIGHT_FAILED, "bead_frame_mismatch");
            auto chk_pts = [&](const std::vector<std::array<double, 3>>& vwp, const std::vector<std::array<double, 3>>& vbs) {
                const auto& tf = rec.t_base_workpiece;
                for (std::size_t i = 0; i < vwp.size(); ++i) { const auto& pw = vwp[i]; const auto& pb = vbs[i]; if (std::hypot(pw[0], std::hypot(pw[1], pw[2])) > kMaxCoordMm || std::hypot(pb[0], std::hypot(pb[1], pb[2])) > kMaxCoordMm || std::hypot(tf[0] * pw[0] + tf[1] * pw[1] + tf[2] * pw[2] + tf[3] - pb[0], std::hypot(tf[4] * pw[0] + tf[5] * pw[1] + tf[6] * pw[2] + tf[7] - pb[1], tf[8] * pw[0] + tf[9] * pw[1] + tf[10] * pw[2] + tf[11] - pb[2])) > 1.0e-2) return false; }
                return true;
            };
            if (!chk_pts(kw, kb)) return fail(IpcErrorCode::PREFLIGHT_FAILED, "bead_knot_transform_mismatch");
            if (rec.quality_class == "REWORK_CAP_PROPOSAL") {
                if (!rec.rework_permitted || !ReqArrSeq<3>(bp, "rework_knots_wp_mm", 4u, 64u, rec.rework_knots_wp_mm) || !ReqArrSeq<3>(bp, "rework_knots_base_mm", rec.rework_knots_wp_mm.size(), rec.rework_knots_wp_mm.size(), rkb) || !chk_pts(rec.rework_knots_wp_mm, rkb))
                    return fail(IpcErrorCode::PREFLIGHT_FAILED, "invalid_rework_cap_proposal_knots");
            } else if (rec.rework_permitted) return fail(IpcErrorCode::PREFLIGHT_FAILED, "rework_permitted_on_non_rework_class");
            if (bp.contains("stations") && bp["stations"].is_array() && !bp["stations"].empty()) {
                std::array<double, 3> nsum{}; for (const auto& st : bp["stations"]) { std::array<double, 3> nv{}; if (st.is_object() && ReqArr<3>(st, "surface_normal_wp", nv)) { nsum[0] += nv[0]; nsum[1] += nv[1]; nsum[2] += nv[2]; } }
                const double nl = std::hypot(nsum[0], std::hypot(nsum[1], nsum[2])); if (nl > 1.0e-6) rec.seam_normal_wp = {nsum[0] / nl, nsum[1] / nl, nsum[2] / nl};
            }
            planning::ValidatedSceneView rep_scene{};
            if (planning::ParseWorldSnapshotForPlanning(b_rep["payload"]["world_snapshot"].dump(-1, ' ', false, nlohmann::json::error_handler_t::replace), rep_scene) != planning::CollisionVerdict::CLEAR || rep_scene.scene_revision != pre_scene.scene_revision)
                return fail(IpcErrorCode::PREFLIGHT_FAILED, "invalid_reply_world_snapshot");
            pre_scene.ts_ns = cap_ns; rec.scene = pre_scene; rec.scan_q11 = wb.runner.CurrentAllJointPositions();
            if (rec.quality_class == "REJECT_DEFECT") {
                pending_bead_ = std::move(rec); bead_reject_latched_ = true; has_bead_proposal_ = false; bead_review_status_ = "proposal";
                (void)append_lb(planning::LogbookMessageType::ERROR_MSG, planning::LogbookUserClass::USER, "BEAD_REJECT", "BEAD_QA", pending_bead_.defect_reason, true);
                if (wb.logger != nullptr && wb.logger->IsOpen() && wb.logger->LogSafetyEvent({0, "ERROR", "BEAD_REJECT_DEFECT", "LATCH_DEFECT", "Acknowledge defect in T1", cid, 98u, -1, 0.0, 1.0}) != dataplane::LogStatus::OK) return fail(IpcErrorCode::LOG_ERROR, "safety_event_log_failed");
                if (!log_op("postweld_bead_inspected", "inspect_postweld_bead", pending_bead_.proposal_id, -1.0)) return fail(IpcErrorCode::LOG_ERROR, "operator_event_log_failed");
                return ok_env("POSTWELD_BEAD_INSPECTED", {{"proposal_id", pending_bead_.proposal_id}, {"seam_id", pending_bead_.seam_id}, {"workpiece_frame_id", pending_bead_.workpiece_frame_id}, {"quality_class", "REJECT_DEFECT"}, {"review_status", "proposal"}, {"rework_permitted", false}, {"defect_reason", pending_bead_.defect_reason}, {"confidence", pending_bead_.confidence}});
            }
            if (rec.quality_class == "REWORK_CAP_PROPOSAL") {
                (void)append_lb(planning::LogbookMessageType::NOTIFICATION, planning::LogbookUserClass::USER, "BEAD_REWORK_PROP", "BEAD_QA", rec.defect_reason, false);
                pending_bead_ = std::move(rec); has_bead_proposal_ = true; bead_reject_latched_ = false; bead_review_status_ = "proposal";
                if (!log_op("postweld_bead_inspected", "inspect_postweld_bead", pending_bead_.proposal_id, pending_bead_.rework_wire_trim_ratio)) return fail(IpcErrorCode::LOG_ERROR, "operator_event_log_failed");
                return ok_env("POSTWELD_BEAD_INSPECTED", {{"proposal_id", pending_bead_.proposal_id}, {"seam_id", pending_bead_.seam_id}, {"workpiece_frame_id", pending_bead_.workpiece_frame_id}, {"quality_class", "REWORK_CAP_PROPOSAL"}, {"review_status", "proposal"}, {"rework_permitted", true}, {"defect_reason", pending_bead_.defect_reason}, {"rework_travel_trim_ratio", pending_bead_.rework_travel_trim_ratio}, {"rework_wire_trim_ratio", pending_bead_.rework_wire_trim_ratio}, {"confidence", pending_bead_.confidence}});
            }
            (void)append_lb(planning::LogbookMessageType::STATUS, planning::LogbookUserClass::USER, "BEAD_PASS", "BEAD_QA", "ISO 5817 Level B PASS", false);
            accepted_bead_ = std::move(rec); has_bead_proposal_ = has_accepted_rework_ = bead_reject_latched_ = false; bead_review_status_ = "accepted";
            if (!log_op("postweld_bead_inspected", "inspect_postweld_bead", accepted_bead_.proposal_id, 1.0)) return fail(IpcErrorCode::LOG_ERROR, "operator_event_log_failed");
            return ok_env("POSTWELD_BEAD_INSPECTED", {{"proposal_id", accepted_bead_.proposal_id}, {"seam_id", accepted_bead_.seam_id}, {"workpiece_frame_id", accepted_bead_.workpiece_frame_id}, {"quality_class", "PASS_QUALITY"}, {"review_status", "accepted"}, {"rework_permitted", false}, {"defect_reason", "NONE"}, {"confidence", accepted_bead_.confidence}});
        }

        if (t == "REVIEW_BEAD_INSPECTION") {
            if (!has_bead_proposal_ && !bead_reject_latched_) return fail(IpcErrorCode::NOT_READY, "no_pending_bead_inspection");
            std::string pid, dec; bool ok_conf = false;
            if (!ReqStr(p, "proposal_id", pid) || !IsSafeIpcId(pid) || !ReqStr(p, "decision", dec) || (dec != "accept" && dec != "reject" && dec != "ack_defect")) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_bead_review_args");
            if (pid != pending_bead_.proposal_id) return fail(IpcErrorCode::PREFLIGHT_STALE, "proposal_id_mismatch");
            if (bead_reject_latched_) {
                if (dec != "ack_defect") return fail(IpcErrorCode::PREFLIGHT_FAILED, "reject_defect_cannot_be_accepted_for_rework");
                if (wb.runner.Mode() != jobs::OperationMode::MANUAL_T1) return fail(IpcErrorCode::MODE_FORBIDDEN, "ack_defect_requires_manual_t1");
                if (!ReqBool(p, "operator_confirmed", ok_conf) || !ok_conf) return fail(IpcErrorCode::INVALID_PAYLOAD, "operator_confirmation_required");
                (void)append_lb(planning::LogbookMessageType::ACKNOWLEDGEMENT, planning::LogbookUserClass::USER, "BEAD_DEFECT_ACK", "BEAD_QA", pid, false);
                if (!log_op("bead_defect_acknowledged", "ack_bead_defect", pid)) return fail(IpcErrorCode::LOG_ERROR, "operator_event_log_failed");
                accepted_bead_ = std::move(pending_bead_); pending_bead_ = {}; bead_reject_latched_ = false; has_accepted_rework_ = false; bead_review_status_ = "defect_acked";
                return ok_env("BEAD_INSPECTION_REVIEWED", {{"proposal_id", pid}, {"decision", "ack_defect"}, {"review_status", "defect_acked"}, {"rework_armed", false}});
            }
            if (dec == "ack_defect") return fail(IpcErrorCode::INVALID_PAYLOAD, "ack_defect_only_for_reject_defect");
            if (dec == "reject") {
                if (!log_op("operator_reject", "reject_bead_rework", pid)) return fail(IpcErrorCode::LOG_ERROR, "operator_event_log_failed");
                has_bead_proposal_ = has_accepted_rework_ = false; pending_bead_ = {}; bead_review_status_ = "rejected";
                return ok_env("BEAD_INSPECTION_REVIEWED", {{"proposal_id", pid}, {"decision", "reject"}, {"review_status", "rejected"}, {"rework_armed", false}});
            }
            if (MaxDiff11(wb.runner.CurrentAllJointPositions(), pending_bead_.scan_q11) > 1.0e-6) { ClearBeadState(); return fail(IpcErrorCode::PREFLIGHT_STALE, "post_inspect_pose_changed"); }
            if (!log_op("operator_accept", "accept_bead_rework", pid, pending_bead_.rework_wire_trim_ratio)) return fail(IpcErrorCode::LOG_ERROR, "operator_event_log_failed");
            accepted_bead_ = std::move(pending_bead_); pending_bead_ = {}; has_bead_proposal_ = false; has_accepted_rework_ = true; bead_review_status_ = "accepted";
            return ok_env("BEAD_INSPECTION_REVIEWED", {{"proposal_id", pid}, {"decision", "accept"}, {"review_status", "accepted"}, {"rework_armed", true}});
        }

        if (wb.has_other_pending || HasPendingBeadGate()) return fail(IpcErrorCode::PREFLIGHT_FAILED, "proposal_or_defect_pending_operator_review");
        IpcErrorCode ge = IpcErrorCode::NONE; std::string gd; const bool is_t1 = jobs::RequiresT1SpeedCap(wb.runner.Mode()), is_man = jobs::IsManualMode(wb.runner.Mode());
        if (ctx_.Wave7() != nullptr && !ctx_.Wave7()->PreflightRtcpJobGate(active_model_id, is_man, ge, gd)) return fail(ge, gd);
        std::string sk_id, sk_kind_s; planning::TypedSkillRequest sreq{}; bool auto_start = true;
        if (!OptSafeStr(p, "skill_id", "skill_01", sk_id) || !ReqStr(p, "skill_kind", sk_kind_s) || !ParseSkillKind(sk_kind_s, sreq.kind) || !OptBool(p, "auto_start", true, auto_start)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_typed_skill_args");
        sreq.skill_id = sk_id; sreq.spline_cfg.payload_velocity_scale = wb.payload_vel_scale; sreq.spline_cfg.payload_accel_jerk_scale = wb.payload_aj_scale;
        const planning::ValidatedSceneView* scene_ptr = nullptr;
        if (sreq.kind == planning::TypedSkillKind::MACHINE_TEND_PICK_PLACE) {
            uint64_t dom = 0ULL, ig_m = 0ULL;
            if ((p.contains("digital_out_mask64") && !ReqU64(p, "digital_out_mask64", dom)) || (p.contains("external_axis_ignore_mask") && (!ReqU64(p, "external_axis_ignore_mask", ig_m) || ig_m > 255ULL)) ||
                !OptFin(p, "speed_scale", 0.50, sreq.joint_spline.speed_scale) || !OptBool(p, "use_time_blocks", false, sreq.joint_spline.use_time_blocks) || !ReqArrSeq<11>(p, "q_knots_rad", 2u, robotcore::trajectory::MAX_SPLINE_KNOTS, sreq.joint_spline.q_knots_rad))
                return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_machine_tend_args");
            if (sreq.joint_spline.use_time_blocks) {
                if (!p.contains("segment_time_block_s") || !p["segment_time_block_s"].is_array() || p["segment_time_block_s"].size() != sreq.joint_spline.q_knots_rad.size() - 1u) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_time_blocks");
                for (const auto& tv : p["segment_time_block_s"]) { if (!tv.is_number() || !std::isfinite(tv.get<double>())) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_time_block_val"); sreq.joint_spline.segment_time_block_s.push_back(tv.get<double>()); }
            }
            sreq.digital_out_mask64 = dom; sreq.joint_spline.external_axis_ignore_mask = static_cast<uint8_t>(ig_m);
            sreq.joint_spline.payload_velocity_scale = wb.payload_vel_scale; sreq.joint_spline.payload_accel_jerk_scale = wb.payload_aj_scale;
        } else if (sreq.kind == planning::TypedSkillKind::POSTWELD_LASER_INSPECT_SWEEP) {
            if (!ReqArrSeq<3>(p, "inspect_knots_mm", 4u, 64u, sreq.inspect_knots_mm) || !ReqArr<3>(p, "inspect_normal", sreq.inspect_normal) || !OptFin(p, "inspect_speed_mm_s", 45.0, sreq.inspect_speed_mm_s) || !OptFin(p, "inspect_standoff_mm", 40.0, sreq.inspect_standoff_mm))
                return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_laser_sweep_args");
        } else {
            if (!has_accepted_rework_ || accepted_bead_.quality_class != "REWORK_CAP_PROPOSAL" || !accepted_bead_.rework_permitted) return fail(IpcErrorCode::PREFLIGHT_FAILED, "no_accepted_bead_rework_proposal");
            robotcore::kinematics::FkTransform tf = accepted_bead_.t_base_workpiece;
            if (wb.opt_pos_cfg != nullptr && robotcore::kinematics::TransformRobotBasePoseToWorkpiece(*wb.opt_pos_cfg, kId4, accepted_bead_.t_base_workpiece, accepted_bead_.scan_q11[6], accepted_bead_.scan_q11[7], tf) != robotcore::kinematics::PositionerStatus::OK)
                return fail(IpcErrorCode::PREFLIGHT_FAILED, "bead_to_positioner_transform_failed");
            sreq.rework = {accepted_bead_.proposal_id, "accepted", "REWORK_CAP_PROPOSAL", true, accepted_bead_.rework_travel_trim_ratio, accepted_bead_.rework_wire_trim_ratio,
                           (wb.weld != nullptr && wb.weld->ProcessController().IsRecipeConfigured()) ? wb.weld->ProcessController().ActiveRecipe().travel_speed_mm_s : 35.0, 1.2, {}, {0.0, 0.0, 1.0}};
            if (!OptFin(p, "cap_weave_amplitude_mm", 1.2, sreq.rework.cap_weave_amplitude_mm)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_cap_weave_amplitude");
            for (const auto& kw : accepted_bead_.rework_knots_wp_mm) sreq.rework.rework_knots_mm.push_back({tf[0] * kw[0] + tf[1] * kw[1] + tf[2] * kw[2] + tf[3], tf[4] * kw[0] + tf[5] * kw[1] + tf[6] * kw[2] + tf[7], tf[8] * kw[0] + tf[9] * kw[1] + tf[10] * kw[2] + tf[11]});
            const std::array<double, 3> rn{tf[0] * accepted_bead_.seam_normal_wp[0] + tf[1] * accepted_bead_.seam_normal_wp[1] + tf[2] * accepted_bead_.seam_normal_wp[2], tf[4] * accepted_bead_.seam_normal_wp[0] + tf[5] * accepted_bead_.seam_normal_wp[1] + tf[6] * accepted_bead_.seam_normal_wp[2], tf[8] * accepted_bead_.seam_normal_wp[0] + tf[9] * accepted_bead_.seam_normal_wp[1] + tf[10] * accepted_bead_.seam_normal_wp[2]};
            const double nl = std::hypot(rn[0], std::hypot(rn[1], rn[2])); if (nl > 1.0e-9) sreq.rework.seam_normal = {rn[0] / nl, rn[1] / nl, rn[2] / nl};
            if (accepted_bead_.scene.valid) scene_ptr = &accepted_bead_.scene;
        }
        const uint64_t now_ns = std::max<uint64_t>(1ULL, (wb.logger != nullptr) ? wb.logger->NowNs() : dataplane::DefaultMonotonicNowNs());
        planning::CollisionCheckConfig col_cfg{}; col_cfg.max_scene_age_ns = 30000000000ULL;
        CancelActiveSkill(false);
        if (const auto ms = skill_runner_.PreflightSkill(wb.runner.Package(), wb.jobs.ActiveToolSnapshot(), wb.opt_pos_cfg, wb.runner.CurrentAllJointPositions(), is_t1, sreq, submit_.Rules(), scene_ptr, now_ns, col_cfg, wb.opt_zones); ms != jobs::MotionStatus::OK)
            return fail(MapMotErr(ms), jobs::ToString(ms));
        const auto& sk_snap = skill_runner_.Snapshot();
        if (auto_start && !wb.runner.IsModeMotionPermitted()) { CancelActiveSkill(false); return fail(IpcErrorCode::MODE_FORBIDDEN, "MODE_FORBIDDEN"); }
        if (sreq.kind == planning::TypedSkillKind::APPROVED_CAP_REWORK_PASS) {
            if (wb.pos != nullptr) {
                wb.pos->ClearRtcpJob(); if (ctx_.Wave7() != nullptr) ctx_.Wave7()->ClearRestartState();
                if (wb.weld != nullptr && wb.weld->HasImportedWeldJob()) (void)wb.weld->OnPostCommandAccepted("LOAD_JOB", nlohmann::json::object(), 0);
                if (wb.jobs.State() != jobs::JobState::EMPTY) (void)wb.jobs.LoadAndPreflightJob({}, "rtcp_clear");
                wb.pos->ArmWindowedRtcpPlan(sk_id, skill_runner_.ActiveTrajectory(), skill_runner_.ActiveSeamWindows(), 0.0, sk_snap.max_tcp_speed_mm_s, 0.0, false, true, scene_ptr);
            }
            rework_rtcp_skill_ = true;
            if (auto_start && wb.pos != nullptr) {
                IpcEnvelope sr{}; IpcErrorCode se = IpcErrorCode::NONE;
                if (!wb.pos->TryInterceptCommand({"ipc/1.0", "START_JOB", cid + "-rw", ts_ms, {{"allow_t1_dry_run", is_man}}}, active_model_id, ts_ms, sr, se) || se != IpcErrorCode::NONE) { ctx_.ResetAllProposalsAndRtcp(ts_ms); CancelActiveSkill(false); return fail((se == IpcErrorCode::NONE) ? IpcErrorCode::PREFLIGHT_FAILED : se, "rework_start_failed"); }
                (void)skill_runner_.StartSkill();
            }
            has_accepted_rework_ = false;
        } else if (auto_start) {
            if (sreq.digital_out_mask64 != 0ULL && submit_.UpdateRobotJobOutMask(sreq.digital_out_mask64) != planning::SubmitStatus::OK) { CancelActiveSkill(false); return fail(IpcErrorCode::PREFLIGHT_FAILED, "submit_output_conflict"); }
            active_skill_out_mask64_ = sreq.digital_out_mask64;
            if (const auto rs = wb.runner.StartMultiAxisDiscreteTrajectory(skill_runner_.ActiveTrajectory(), cid); rs != jobs::MotionStatus::OK) { CancelActiveSkill(false); return fail(MapMotErr(rs), jobs::ToString(rs)); }
            (void)skill_runner_.StartSkill();
        }
        if (!log_op("typed_skill_executed", "execute_typed_skill", sk_kind_s, sk_snap.max_tcp_speed_mm_s)) { CutActiveMotionOnGateDrop("typed_skill_log_failed"); return fail(IpcErrorCode::LOG_ERROR, "operator_event_log_failed"); }
        return ok_env("TYPED_SKILL_EXECUTED", {{"skill_id", sk_id}, {"skill_kind", sk_kind_s}, {"lifecycle_state", planning::ToString(skill_runner_.Snapshot().state)},
            {"arc_enabled", sk_snap.arc_enabled && jobs::AllowsLiveWeldArc(wb.runner.Mode())}, {"trim_clamped", sk_snap.trim_clamped}, {"applied_travel_trim_ratio", sk_snap.applied_travel_trim_ratio},
            {"applied_wire_trim_ratio", sk_snap.applied_wire_trim_ratio}, {"total_steps", sk_snap.total_steps}, {"max_tcp_speed_mm_s", sk_snap.max_tcp_speed_mm_s}});
    } catch (...) { out_err = IpcErrorCode::INVALID_PAYLOAD; out_resp = {"ipc/1.0", "ERROR", req.correlation_id, ts_ms, {{"ok", false}, {"error_code", "INVALID_PAYLOAD"}, {"detail", "wave8_coordinator_exception"}}}; return true; }
}
}  // namespace robotcontroller::ipc

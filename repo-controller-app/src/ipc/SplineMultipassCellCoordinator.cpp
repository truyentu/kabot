#include "robotcontroller/ipc/SplineMultipassCellCoordinator.hpp"
#include "robotcontroller/ipc/MultiSeamCadZoneCoordinator.hpp"
#include "robotcontroller/ipc/PositionerRtcpCoordinator.hpp"
#include "robotcontroller/ipc/Wave8CellOpsCoordinator.hpp"
#include "robotcontroller/adapters/WeldJobAdapter.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <utility>
namespace robotcontroller::ipc { namespace {
constexpr double kMaxCoordMm = 1.0e6;
constexpr robotcore::kinematics::FkTransform kId4{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
constexpr planning::AutExtPlcInputs kTripPlc{false, false, true, true, false, true, false, 0};
bool IsActiveJob(jobs::JobState s) noexcept { return s == jobs::JobState::RUNNING || s == jobs::JobState::PAUSING || s == jobs::JobState::PAUSED || s == jobs::JobState::STOPPING; }
bool IsPrintVer(const std::string& s) noexcept { if (s.empty() || s.size() > 64u) return false; for (unsigned char c : s) if (c < 0x21u || c > 0x7Eu) return false; return true; }
bool ReqStr(const nlohmann::json& j, const char* k, std::string& out) { const auto it = j.find(k); return it != j.end() && it->is_string() && (out = it->get<std::string>(), true); }
bool OptSafeStr(const nlohmann::json& j, const char* k, const char* def, std::string& out) { const auto it = j.find(k); return (it == j.end()) ? (out = def, true) : (it->is_string() && (out = it->get<std::string>(), IsSafeIpcId(out))); }
bool ReqBool(const nlohmann::json& j, const char* k, bool& out) noexcept { const auto it = j.find(k); return it != j.end() && it->is_boolean() && (out = it->get<bool>(), true); }
bool OptBool(const nlohmann::json& j, const char* k, bool def, bool& out) noexcept { const auto it = j.find(k); return (it == j.end()) ? (out = def, true) : (it->is_boolean() && (out = it->get<bool>(), true)); }
bool ReqFin(const nlohmann::json& j, const char* k, double& out) noexcept { const auto it = j.find(k); return it != j.end() && it->is_number() && (out = it->get<double>(), std::isfinite(out)); }
bool OptFin(const nlohmann::json& j, const char* k, double def, double& out) noexcept { return (j.find(k) == j.end()) ? (out = def, true) : ReqFin(j, k, out); }
bool ReqU64(const nlohmann::json& j, const char* k, uint64_t& out) noexcept { const auto it = j.find(k); return it != j.end() && it->is_number_integer() && (it->is_number_unsigned() ? (out = it->get<uint64_t>(), true) : (it->get<int64_t>() >= 0 && (out = static_cast<uint64_t>(it->get<int64_t>()), true))); }
template <std::size_t N> bool ReqArr(const nlohmann::json& j, const char* k, std::array<double, N>& out) noexcept {
    const auto it = j.find(k); if (it == j.end() || !it->is_array() || it->size() != N) return false;
    for (std::size_t i = 0; i < N; ++i) { if (!(*it)[i].is_number() || !std::isfinite((*it)[i].get<double>())) return false; out[i] = (*it)[i].get<double>(); } return true;
}
template <std::size_t N> bool ReqArrSeq(const nlohmann::json& j, const char* k, std::size_t lo, std::size_t hi, std::vector<std::array<double, N>>& out) {
    const auto it = j.find(k); if (it == j.end() || !it->is_array() || it->size() < lo || it->size() > hi) return false;
    out.clear(); out.reserve(it->size()); for (const auto& e : *it) { std::array<double, N> a{}; if (!ReqArr<N>(nlohmann::json{{"v", e}}, "v", a)) return false; out.push_back(a); } return true;
}
bool ParseRole(const std::string& s, planning::GrooveLayerRole& o) noexcept { return (s == "ROOT" && (o = planning::GrooveLayerRole::ROOT, true)) || (s == "FILL" && (o = planning::GrooveLayerRole::FILL, true)) || (s == "CAP" && (o = planning::GrooveLayerRole::CAP, true)); }
bool ParsePgnoType(const std::string& s, planning::PgnoType& o) noexcept { return (s == "BINARY" && (o = planning::PgnoType::BINARY, true)) || (s == "BCD" && (o = planning::PgnoType::BCD, true)) || (s == "ONE_OF_N" && (o = planning::PgnoType::ONE_OF_N, true)); }
bool ParseParity(const std::string& s, planning::PgnoParityMode& o) noexcept { return (s == "NONE" && (o = planning::PgnoParityMode::NONE, true)) || (s == "EVEN" && (o = planning::PgnoParityMode::EVEN, true)) || (s == "ODD" && (o = planning::PgnoParityMode::ODD, true)); }
double MaxDiff11(const std::array<double, 11>& a, const std::array<double, 11>& b) noexcept { double m = 0.0; for (std::size_t i = 0; i < 11u; ++i) m = std::max(m, std::fabs(a[i] - b[i])); return m; }
bool AnyFault(jobs::MotionSimRunner& r, WeldWorkflowCoordinator* w) noexcept { const auto io = r.ReadIoState(); return io.estop_active || io.drive_fault_active || io.drive_fault_pin_active || io.drive_fault_latched || r.State() == jobs::RunnerState::FAULT_LATCHED || (w != nullptr && w->IsWeldFaultLatched()); }
IpcErrorCode MapMotErr(jobs::MotionStatus s) noexcept {
    if (s == jobs::MotionStatus::UNCONFIGURED) return IpcErrorCode::NOT_READY; if (s == jobs::MotionStatus::BUSY) return IpcErrorCode::BUSY;
    if (s == jobs::MotionStatus::UNSUPPORTED_MODE || s == jobs::MotionStatus::MODE_FORBIDDEN) return IpcErrorCode::MODE_FORBIDDEN;
    if (s == jobs::MotionStatus::IK_FAILED || s == jobs::MotionStatus::PLAN_FAILED || s == jobs::MotionStatus::SAFETY_REJECTED) return IpcErrorCode::PREFLIGHT_FAILED;
    return (s == jobs::MotionStatus::FAULT_LATCHED) ? IpcErrorCode::FAULT_LATCHED : ((s == jobs::MotionStatus::LOG_ERROR) ? IpcErrorCode::LOG_ERROR : IpcErrorCode::INVALID_PAYLOAD);
}
}  // namespace
SplineMultipassCellCoordinator::SplineMultipassCellCoordinator(CellSharedContext& ctx) : ctx_(ctx) { payload_eval_.verdict = robotcore::safety::PayloadVerdict::VALID; payload_eval_.velocity_scale = payload_eval_.accel_jerk_scale = 1.0; }
SplineMultipassCellCoordinator::~SplineMultipassCellCoordinator() = default;
void SplineMultipassCellCoordinator::ClearGrooveState() noexcept { has_groove_proposal_ = has_accepted_groove_ = false; pending_groove_ = {}; accepted_groove_ = {}; groove_review_status_ = "none"; }
void SplineMultipassCellCoordinator::ClearRestartState() noexcept { source_traj_ = {}; source_windows_.clear(); spline_job_id_.clear(); spline_arc_len_mm_ = approx_halt_tau_ = last_retrace_mm_ = 0.0; halted_step_ = overlap_step_ = 0; interrupted_ = backward_warning_acked_ = retrace_done_ = overlap_ready_ = false; }
void SplineMultipassCellCoordinator::NotifySplineInterrupted(double tau_steps) noexcept { if (source_traj_.valid && tau_steps > 2.0) { interrupted_ = true; approx_halt_tau_ = tau_steps; backward_warning_acked_ = retrace_done_ = overlap_ready_ = false; } }
void SplineMultipassCellCoordinator::NotifyJobEnded() noexcept { aut_ext_.NotifyJobEnded(); if (ctx_.Wave8() != nullptr) ctx_.Wave8()->NotifyJobEnded(); interrupted_ = backward_warning_acked_ = retrace_done_ = overlap_ready_ = false; }
void SplineMultipassCellCoordinator::SyncPayloadState(const std::string& active_model_id) noexcept try {
    auto ac = ctx_.AccessCell();
    if (!ac.runner.IsConfigured() || active_model_id.empty() || ac.pos == nullptr) {
        synced_model_id_.clear(); synced_tcp_id_.clear(); payload_staged_ = payload_corrupt_ = payload_overload_latched_ = false; payload_gate_ok_ = true;
        payload_status_ = planning::PayloadRegistryStatus::NOT_FOUND; payload_revision_ = 0; active_payload_ = {}; payload_eval_ = {}; payload_eval_.verdict = robotcore::safety::PayloadVerdict::VALID; payload_eval_.velocity_scale = payload_eval_.accel_jerk_scale = 1.0; return;
    }
    if (aut_ext_.Snapshot().pro_act && !aut_ext_starting_ && !IsActiveJob(ac.jobs.State()) && !ac.pos->IsRtcpJobActive() && ac.runner.State() != jobs::RunnerState::TRAJECTORY_ACTIVE && !ctx_.IsBurstSteppingActive()) aut_ext_.NotifyJobEnded();
    auto sync_ae_flt = [&]() noexcept { const bool pb = payload_corrupt_ || !payload_gate_ok_ || payload_overload_latched_, flt = AnyFault(ac.runner, ac.weld); if (pb || flt) { ac.runner.SetAutExtMotionPermitted(false); if (aut_ext_.Snapshot().configured && (aut_ext_.Snapshot().peri_rdy || !aut_ext_.Snapshot().stopmess)) (void)aut_ext_.StepPlcHandshake(jobs::OperationMode::EXT, {user_saf_closed_, false, flt, !pb, 0.0}, kTripPlc, false); } }; sync_ae_flt();
    const std::string tid = ac.jobs.ActiveToolSnapshot().tcp_id; if (active_model_id == synced_model_id_ && tid == synced_tcp_id_) return;
    synced_model_id_ = active_model_id; synced_tcp_id_ = tid; payload_overload_latched_ = false;
    payload_reg_.ConfigurePath((ac.pos->Workspace().tools_dir.empty() ? (ac.pos->Workspace().jobs_dir / "tools") : ac.pos->Workspace().tools_dir) / "payloads");
    robotcore::safety::RatedPayloadEnvelopePod env{}; planning::ToolPayloadRecord rec{}; robotcore::safety::PayloadEvaluationPod ev{}; uint64_t rev = 0;
    const auto st = payload_reg_.EvaluateToolFromDisk(active_model_id, tid, env, rec, ev, &rev); payload_status_ = st; payload_revision_ = rev;
    if (st == planning::PayloadRegistryStatus::NOT_FOUND) { payload_staged_ = payload_corrupt_ = false; payload_gate_ok_ = true; active_payload_ = {}; payload_eval_ = {}; payload_eval_.verdict = robotcore::safety::PayloadVerdict::VALID; payload_eval_.velocity_scale = payload_eval_.accel_jerk_scale = 1.0; }
    else if (st == planning::PayloadRegistryStatus::OK) { payload_staged_ = true; payload_corrupt_ = false; payload_gate_ok_ = (ev.verdict == robotcore::safety::PayloadVerdict::VALID && rec.payload.load_verified); active_payload_ = rec.payload; payload_eval_ = ev; }
    else if (st == planning::PayloadRegistryStatus::UNVERIFIED_LOAD || st == planning::PayloadRegistryStatus::PAYLOAD_OVERLOAD) { payload_staged_ = true; payload_corrupt_ = false; payload_gate_ok_ = false; active_payload_ = rec.payload; payload_eval_ = ev; }
    else { payload_staged_ = false; payload_corrupt_ = true; payload_gate_ok_ = false; }
    sync_ae_flt();
} catch (...) { payload_corrupt_ = true; payload_gate_ok_ = false; synced_model_id_.clear(); ctx_.runner.SetAutExtMotionPermitted(false); if (aut_ext_.Snapshot().configured) (void)aut_ext_.StepPlcHandshake(jobs::OperationMode::EXT, {user_saf_closed_, false, AnyFault(ctx_.runner, ctx_.weld), false, 0.0}, kTripPlc, false); }
bool SplineMultipassCellCoordinator::ResolveHaltedStep(const std::array<double, 11>& q_now, int nj, std::size_t& out_step) const noexcept {
    if (!interrupted_ || !source_traj_.valid || source_traj_.num_joints != nj || source_traj_.q_steps.size() < 8u) return false;
    double best = 1.0e9; std::size_t k_best = 0u;
    for (std::size_t k = 1u; k < source_traj_.q_steps.size(); ++k) {
        double d = 0.0; for (int j = 0; j < nj && j < 11; ++j) d = std::max(d, std::fabs(q_now[static_cast<std::size_t>(j)] - source_traj_.q_steps[k][static_cast<std::size_t>(j)]));
        const double tie = d + 1.0e-9 * std::fabs(static_cast<double>(k) - approx_halt_tau_); if (tie < best) { best = tie; k_best = k; }
    }
    return k_best > 0u && best <= 1.0e-3 && (out_step = k_best, true);
}
bool SplineMultipassCellCoordinator::PreflightRtcpJobGate(const std::string& active_model_id, bool dry_run, IpcErrorCode& out_err, std::string& out_det) {
    SyncPayloadState(active_model_id); auto ac = ctx_.AccessCell();
    if (ac.pos == nullptr) { out_err = IpcErrorCode::NOT_READY; out_det = "unconfigured"; return false; }
    ac.pos->SyncPackageCalibrationState(active_model_id);
    if (ctx_.Wave8() != nullptr && !ctx_.Wave8()->PreflightMotionAndJobGate(active_model_id, true, out_err, out_det)) return false;
    if (payload_corrupt_ || ac.pos->ZoneCorrupt() || (ac.pos->HasExtAxes() && ac.pos->CalibCorrupt())) {
        out_err = IpcErrorCode::IO_ERROR;
        out_det = payload_corrupt_ ? "corrupt_tool_payload_registry" : (ac.pos->ZoneCorrupt() ? "corrupt_workspace_zone_registry" : "corrupt_positioner_calib_registry");
        return false;
    }
    if (!payload_gate_ok_ || payload_overload_latched_) { out_err = IpcErrorCode::PREFLIGHT_FAILED; out_det = "payload_unverified_or_overload"; return false; }
    const auto mode = ac.runner.Mode();
    if (!dry_run || jobs::RequiresUserSafClosed(mode)) {
        if (!user_saf_closed_ || !ac.runner.Interlocks().user_saf_closed) { out_err = IpcErrorCode::PREFLIGHT_FAILED; out_det = "user_saf_open"; return false; }
        if ((mode == jobs::OperationMode::EXT || (mode == jobs::OperationMode::AUTO && aut_ext_enabled_)) && !aut_ext_starting_) {
            const auto gv = aut_ext_.EvaluateMotionGate(jobs::OperationMode::EXT, {user_saf_closed_, false, AnyFault(ac.runner, ac.weld), true, 0.0});
            if (gv != planning::CellGateVerdict::PERMITTED || (mode == jobs::OperationMode::EXT && !ac.runner.Interlocks().aut_ext_motion_permitted)) {
                out_err = IpcErrorCode::PREFLIGHT_FAILED; out_det = std::string("aut_ext_gate:") + planning::ToString(gv != planning::CellGateVerdict::PERMITTED ? gv : planning::CellGateVerdict::AUT_EXT_NOT_READY); return false;
            }
        }
    }
    return true;
}
bool SplineMultipassCellCoordinator::PreflightNonRtcpCellGate(const std::string& req_type, const nlohmann::json& payload, const std::string& active_model_id, IpcErrorCode& out_err, std::string& out_det) {
    if (req_type != "JOG_JOINT" && req_type != "JOG_CARTESIAN" && req_type != "START_HOMING" && req_type != "START_JOB" && req_type != "RESUME_JOB" && req_type != "SET_POSITIONER_ANGLE" && req_type != "PLAN_MULTISEAM_WELD_JOB") return true;
    if (ctx_.Wave8() != nullptr && !ctx_.Wave8()->PreflightMotionAndJobGate(active_model_id, req_type == "START_JOB" || req_type == "RESUME_JOB" || req_type == "PLAN_MULTISEAM_WELD_JOB", out_err, out_det)) return false;
    if (req_type == "START_JOB" || req_type == "RESUME_JOB") {
        bool dr = (req_type == "RESUME_JOB") ? jobs::IsManualMode(ctx_.runner.Mode()) : false;
        if (req_type == "START_JOB" && payload.is_object()) (void)OptBool(payload, "allow_t1_dry_run", false, dr);
        return PreflightRtcpJobGate(active_model_id, dr, out_err, out_det);
    }
    SyncPayloadState(active_model_id);
    if (payload_corrupt_) { out_err = IpcErrorCode::IO_ERROR; out_det = "corrupt_tool_payload_registry"; return false; }
    return (payload_gate_ok_ && !payload_overload_latched_) || (out_err = IpcErrorCode::PREFLIGHT_FAILED, out_det = "payload_unverified_or_overload", false);
}
void SplineMultipassCellCoordinator::OnPostCommandAccepted(const std::string& req_type) noexcept {
    try {
        auto trip_ae = [&](bool trip_plc) { ctx_.runner.SetAutExtMotionPermitted(false); if (trip_plc && aut_ext_.Snapshot().configured) (void)aut_ext_.StepPlcHandshake(jobs::OperationMode::EXT, {user_saf_closed_, false, AnyFault(ctx_.runner, ctx_.weld), payload_gate_ok_ && !payload_overload_latched_ && !payload_corrupt_, 0.0}, kTripPlc, false); };
        if (req_type == "SELECT_ROBOT_MODEL") { synced_model_id_.clear(); synced_tcp_id_.clear(); payload_overload_latched_ = false; ClearGrooveState(); ClearRestartState(); ctx_.runner.SetUserSafClosed(user_saf_closed_); trip_ae(!aut_ext_enabled_); }
        else if (req_type == "SELECT_ACTIVE_TOOL" || req_type == "UPSERT_TOOL") { synced_tcp_id_.clear(); ClearRestartState(); }
        else if (req_type == "SET_OPERATION_MODE") { backward_warning_acked_ = false; trip_ae(ctx_.runner.Mode() == jobs::OperationMode::EXT || !aut_ext_enabled_); }
        else if (req_type == "ACKNOWLEDGE_SAFETY_FAULT" || req_type == "AUT_EXT_RESET") { backward_warning_acked_ = false; trip_ae(true); }
        else if (req_type == "JOG_JOINT" || req_type == "JOG_CARTESIAN" || req_type == "JOG_RTCP_COORDINATED" || req_type == "SET_POSITIONER_ANGLE" || req_type == "START_HOMING") backward_warning_acked_ = interrupted_ = retrace_done_ = overlap_ready_ = false;
        else if (req_type == "LOAD_JOB" || req_type == "IMPORT_WELD_JOB" || req_type == "PLAN_CONTINUOUS_WELD_JOB" || req_type == "PLAN_RTCP_WELD_JOB" || req_type == "OPTIMIZE_RTCP_WELD_JOB" || req_type == "PLAN_MULTISEAM_WELD_JOB" ||
                 req_type == "FINISH_CALIBRATION" || req_type == "CALIBRATE_TCP_ORIENTATION_ABC" || req_type == "CALIBRATE_EXTERNAL_ROOT_4PIN" || req_type == "START_POSITIONER_CALIB" || req_type == "FINISH_POSITIONER_CALIB" || req_type == "CALIBRATE_BASE_INDIRECT_4PT" || req_type == "FINISH_BASE_CALIBRATION") ClearRestartState();
    } catch (...) {}
}
bool SplineMultipassCellCoordinator::TryInterceptCommand(const IpcEnvelope& req, const std::string& active_model_id, int64_t ts_ms, IpcEnvelope& out_resp, IpcErrorCode& out_err) {
    try {
        auto ac = ctx_.AccessCell(); const auto& p = req.payload; const auto& cid = req.correlation_id;
        auto fail = [&](IpcErrorCode c, const std::string& d) { out_err = c; out_resp = {"ipc/1.0", "ERROR", cid, ts_ms, {{"ok", false}, {"error_code", ToString(c)}, {"detail", d}}}; return true; };
        auto ok_env = [&](const char* t, nlohmann::json body) { out_err = IpcErrorCode::NONE; body["ok"] = true; out_resp = {"ipc/1.0", t, cid, ts_ms, std::move(body)}; return true; };
        auto log_op = [&](const char* ev, const char* act, const std::string& rsn, double delta = 0.0) { return ac.logger == nullptr || !ac.logger->IsOpen() || ac.logger->LogOperatorEvent({0, ev, "", "", act, rsn, cid, -1, delta}) == dataplane::LogStatus::OK; };
        const bool cfgd = ac.runner.IsConfigured() && !active_model_id.empty() && ac.pos != nullptr;
        const auto troot = cfgd ? (ac.pos->Workspace().tools_dir.empty() ? (ac.pos->Workspace().jobs_dir / "tools") : ac.pos->Workspace().tools_dir) : std::filesystem::path{};
        if (cfgd) SyncPayloadState(active_model_id);
        if (req.type == "GET_WAVE7_CELL_SPLINE_STATE") {
            const auto& asn = aut_ext_.Snapshot(); const bool sp_arm = cfgd && ac.pos->IsSplineMultipassArmed(); const auto& gr = has_groove_proposal_ ? pending_groove_ : accepted_groove_;
            std::size_t h_st = halted_step_; const bool can_rtr = cfgd && ac.runner.State() == jobs::RunnerState::IDLE && ResolveHaltedStep(ac.runner.CurrentAllJointPositions(), ac.runner.Package().safety.num_joints, h_st);
            return ok_env("WAVE7_CELL_SPLINE_STATE", {{"configured", cfgd}, {"perception_configured", !ac.perception_ep.empty()}, {"perception_online", ac.perception_online}, {"active_tcp_id", cfgd ? ac.jobs.ActiveToolSnapshot().tcp_id : ""},
                {"payload_staged", payload_staged_}, {"payload_corrupt", payload_corrupt_}, {"payload_verified", payload_staged_ && active_payload_.load_verified}, {"payload_gate_ok", payload_gate_ok_ && !payload_overload_latched_},
                {"payload_status", payload_overload_latched_ ? "PAYLOAD_OVERLOAD" : planning::ToString(payload_status_)}, {"payload_revision", payload_revision_}, {"payload_mass_kg", active_payload_.mass_kg}, {"payload_velocity_scale", payload_eval_.velocity_scale}, {"payload_accel_jerk_scale", payload_eval_.accel_jerk_scale},
                {"user_saf_closed", user_saf_closed_}, {"deadman_held", ac.runner.Interlocks().deadman_held}, {"aut_ext_motion_permitted", ac.runner.Interlocks().aut_ext_motion_permitted}, {"mode_motion_permitted", ac.runner.IsModeMotionPermitted()}, {"aut_ext_enabled", aut_ext_enabled_}, {"aut_ext_configured", asn.configured}, {"aut_ext_fault_code", planning::ToString(asn.fault_code)}, {"peri_rdy", asn.peri_rdy}, {"stopmess", asn.stopmess}, {"pro_act", asn.pro_act}, {"pgno_req", asn.pgno_req}, {"decoded_pgno", asn.decoded_pgno}, {"selected_job_id", asn.selected_job_id},
                {"has_groove_proposal", has_groove_proposal_}, {"groove_review_status", groove_review_status_}, {"groove_proposal_id", gr.proposal_id}, {"groove_seam_id", gr.seam_id}, {"groove_workpiece_frame_id", gr.workpiece_frame_id}, {"groove_pass_count", gr.passes.size()}, {"groove_arc_length_mm", gr.total_arc_length_mm}, {"groove_max_root_gap_mm", gr.max_root_gap_mm},
                {"spline_multipass_armed", sp_arm}, {"spline_job_id", sp_arm ? ac.pos->RtcpJobId() : spline_job_id_}, {"spline_window_count", sp_arm ? ac.pos->MultiSeamWindows().size() : 0u}, {"spline_arc_length_mm", sp_arm ? spline_arc_len_mm_ : 0.0},
                {"can_retrace_or_restart", can_rtr || retrace_done_}, {"halted_step", can_rtr ? h_st : halted_step_}, {"overlap_step", overlap_step_}, {"backward_warning_acked", backward_warning_acked_}, {"overlap_ready", overlap_ready_}, {"last_retrace_mm", last_retrace_mm_}, {"last_bundle_id", last_bundle_id_}, {"last_bundle_manifest_sha256", last_bundle_sha256_}});
        }
        if (req.type == "EXPORT_SUPPORT_BUNDLE") {
            if (!cfgd) return fail(IpcErrorCode::NOT_READY, "unconfigured");
            if (ac.runner.State() != jobs::RunnerState::IDLE && ac.runner.State() != jobs::RunnerState::FAULT_LATCHED) return fail(IpcErrorCode::BUSY, "motion_active");
            std::string bid; if (!OptSafeStr(p, "bundle_id", "bundle_01", bid)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_bundle_id");
            const auto bdir = (troot.parent_path().empty() ? ac.pos->Workspace().jobs_dir : troot.parent_path()) / "bundles" / bid;
            planning::SupportBundleInput bi{}; bi.bundle_id = bid; bi.robot_model_id = active_model_id; bi.active_tcp_id = ac.jobs.ActiveToolSnapshot().tcp_id;
            bi.exported_ts_ns = std::max<uint64_t>(1ULL, (ac.logger != nullptr) ? ac.logger->NowNs() : dataplane::DefaultMonotonicNowNs());
            bi.payload_revision = payload_revision_; bi.mode = ac.runner.Mode(); bi.user_saf_closed = user_saf_closed_;
            bi.aut_ext_cfg = aut_ext_.Config(); bi.aut_ext_snap = aut_ext_.Snapshot(); bi.active_payload = active_payload_; bi.payload_eval = payload_eval_;
            if (ac.logger != nullptr) { bi.session_dir = ac.logger->SessionDir(); bi.data_root = ac.logger->CriticalSafetyLogPath().parent_path(); }
            if (const auto es = planning::SupportBundleExporter::ExportBundle(bdir, bi); es != planning::PayloadRegistryStatus::OK) return fail((es == planning::PayloadRegistryStatus::INVALID_ARGUMENT) ? IpcErrorCode::INVALID_PAYLOAD : IpcErrorCode::IO_ERROR, planning::ToString(es));
            if (planning::SupportBundleExporter::VerifyBundleManifest(bdir) != planning::PayloadRegistryStatus::OK) return fail(IpcErrorCode::IO_ERROR, "bundle_manifest_verify_failed");
            std::ifstream mf(bdir / "manifest.json", std::ios::binary); std::string mraw((std::istreambuf_iterator<char>(mf)), std::istreambuf_iterator<char>());
            if (mraw.empty()) return fail(IpcErrorCode::IO_ERROR, "empty_bundle_manifest");
            last_bundle_id_ = bid; last_bundle_sha256_ = planning::ComputeSha256Hex(mraw.data(), mraw.size());
            if (!log_op("support_bundle_exported", "export_support_bundle", bid)) return fail(IpcErrorCode::LOG_ERROR, "operator_event_log_failed");
            const auto u8p = bdir.u8string(); return ok_env("SUPPORT_BUNDLE_EXPORTED", {{"bundle_id", bid}, {"bundle_dir", std::string(u8p.begin(), u8p.end())}, {"manifest_verified", true}, {"manifest_sha256", last_bundle_sha256_}});
        }
        if (req.type == "STEP_AUT_EXT_PLC_IO") {
            if (!cfgd) return fail(IpcErrorCode::NOT_READY, "unconfigured");
            planning::AutExtPlcInputs plc{}; uint64_t pbits = 0; bool usaf = user_saf_closed_;
            if (!OptBool(p, "user_saf_closed", user_saf_closed_, usaf) || !ReqBool(p, "move_enable", plc.move_enable) || !ReqBool(p, "drives_off_n", plc.drives_off_n) || !ReqBool(p, "drives_on", plc.drives_on) ||
                !ReqBool(p, "conf_mess", plc.conf_mess) || !ReqBool(p, "pgno_valid", plc.pgno_valid) || !ReqBool(p, "ext_start", plc.ext_start) || !OptBool(p, "pgno_parity_bit", false, plc.pgno_parity_bit) || !ReqU64(p, "pgno_bits", pbits) || pbits > 65535ULL) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_aut_ext_plc_io");
            plc.pgno_bits = static_cast<uint16_t>(pbits); user_saf_closed_ = usaf; ac.runner.SetUserSafClosed(user_saf_closed_);
            const auto rmode = ac.runner.Mode();
            const bool is_ext_eff = (rmode == jobs::OperationMode::EXT) || (rmode == jobs::OperationMode::AUTO && aut_ext_enabled_);
            const bool saf_stop = jobs::RequiresUserSafClosed(rmode) && !user_saf_closed_;
            const bool plc_stop = is_ext_eff && ((aut_ext_.Config().check_move_enable && !plc.move_enable) || !plc.drives_off_n);
            if (plc_stop && rmode == jobs::OperationMode::EXT) ac.runner.SetAutExtMotionPermitted(false);
            bool job_run = IsActiveJob(ac.jobs.State()) || ac.pos->IsRtcpJobActive() || ac.runner.State() == jobs::RunnerState::TRAJECTORY_ACTIVE || ctx_.IsBurstSteppingActive();
            const bool weld_act = ac.weld != nullptr && ac.weld->ProcessController().State() != welding::WeldState::IDLE && ac.weld->ProcessController().State() != welding::WeldState::FAULT_LATCHED;
            if ((saf_stop || plc_stop) && (job_run || weld_act)) {
                ctx_.CutCellMotion("cell_safety_stop", ts_ms); if (ctx_.Wave8() != nullptr) ctx_.Wave8()->CancelActiveSkill();
                job_run = IsActiveJob(ac.jobs.State()) || ac.pos->IsRtcpJobActive() || ac.runner.State() == jobs::RunnerState::TRAJECTORY_ACTIVE || ctx_.IsBurstSteppingActive();
            }
            const jobs::OperationMode eff_m = is_ext_eff ? jobs::OperationMode::EXT : rmode;
            const planning::CellSafetyInputs csi{user_saf_closed_, false, AnyFault(ac.runner, ac.weld), payload_gate_ok_ && !payload_overload_latched_ && !payload_corrupt_, 0.0};
            auto plc_in = plc; if (!saf_stop && !plc_stop && is_ext_eff && ac.runner.State() == jobs::RunnerState::STOPPING_HOLD) plc_in.drives_off_n = false;
            const auto& sn = aut_ext_.StepPlcHandshake(eff_m, csi, plc_in, job_run);
            const bool want_ae = rmode == jobs::OperationMode::EXT && user_saf_closed_ && sn.configured && sn.peri_rdy && !sn.stopmess && sn.fault_code == planning::AutExtFaultCode::NONE;
            ac.runner.SetAutExtMotionPermitted(want_ae);
            if (want_ae && !ac.runner.Interlocks().aut_ext_motion_permitted) { auto pt = plc; pt.drives_off_n = false; (void)aut_ext_.StepPlcHandshake(eff_m, csi, pt, job_run); }
            bool started = false;
            if (sn.start_triggered) {
                struct ScopedStart { SplineMultipassCellCoordinator& s; bool& ok; ~ScopedStart() { s.aut_ext_starting_ = false; if (!ok) s.aut_ext_.NotifyJobEnded(); } } guard{*this, started};
                aut_ext_starting_ = true;
                if (AnyFault(ac.runner, ac.weld)) return fail(IpcErrorCode::FAULT_LATCHED, "FAULT_LATCHED");
                if (job_run || ac.runner.State() != jobs::RunnerState::IDLE || (ac.weld != nullptr && ac.weld->ProcessController().State() != welding::WeldState::IDLE)) return fail(IpcErrorCode::BUSY, "motion_job_or_weld_active");
                if (!ac.runner.IsHomed()) return fail(IpcErrorCode::NOT_READY, "homing_required");
                if (ac.runner.SpeedOverride() <= 0.0 || ctx_.HasAnyPendingGate()) return fail(IpcErrorCode::PREFLIGHT_FAILED, (ac.runner.SpeedOverride() <= 0.0) ? "zero_speed_override" : "proposal_pending_operator_review");
                IpcErrorCode se = IpcErrorCode::NONE; std::string sd; IpcEnvelope sr{};
                if (ac.pos->HasArmedRtcpJob() && ac.pos->JobState() == RtcpJobState::PREFLIGHT_OK && ac.pos->RtcpJobId() == sn.selected_job_id) {
                    if (!ac.pos->TryInterceptCommand({"ipc/1.0", "START_JOB", cid + "-ext", ts_ms, {{"allow_t1_dry_run", false}}}, active_model_id, ts_ms, sr, se) || se != IpcErrorCode::NONE) return fail(se == IpcErrorCode::NONE ? IpcErrorCode::PREFLIGHT_FAILED : se, "aut_ext_rtcp_start_failed");
                } else {
                    const IpcEnvelope st_req{"ipc/1.0", "START_JOB", cid + "-ext", ts_ms, {{"allow_t1_dry_run", false}}};
                    if (!MultiSeamCadZoneCoordinator::PreflightNonRtcpZones(*ac.pos, st_req, active_model_id, se, sd)) return fail(se, sd);
                    if (ac.weld != nullptr && ac.weld->HasImportedWeldJob() && ac.jobs.Progress().job_id == sn.selected_job_id) {
                        if (!ac.weld->TryInterceptCommand(st_req, active_model_id, ts_ms, sr, se) || se != IpcErrorCode::NONE) return fail(se == IpcErrorCode::NONE ? IpcErrorCode::PREFLIGHT_FAILED : se, "aut_ext_weld_start_failed");
                    } else {
                        const IpcEnvelope im_req{"ipc/1.0", "IMPORT_WELD_JOB", cid + "-imp", ts_ms, {{"job_id", sn.selected_job_id}}};
                        if (!MultiSeamCadZoneCoordinator::PreflightNonRtcpZones(*ac.pos, im_req, active_model_id, se, sd)) return fail(se, sd);
                        if (ac.weld != nullptr && ac.weld->TryInterceptCommand(im_req, active_model_id, ts_ms, sr, se) && se == IpcErrorCode::NONE) {
                            ac.pos->ClearRtcpJob();
                            if (!ac.weld->TryInterceptCommand(st_req, active_model_id, ts_ms, sr, se) || se != IpcErrorCode::NONE) return fail(se == IpcErrorCode::NONE ? IpcErrorCode::PREFLIGHT_FAILED : se, "aut_ext_weld_start_failed");
                        } else {
                            if (!MultiSeamCadZoneCoordinator::PreflightNonRtcpZones(*ac.pos, {"ipc/1.0", "LOAD_JOB", cid + "-ld", ts_ms, {{"job_id", sn.selected_job_id}}}, active_model_id, se, sd)) return fail(se, sd);
                            ac.pos->ClearRtcpJob(); if (ac.weld != nullptr && ac.weld->HasImportedWeldJob()) (void)ac.weld->OnPostCommandAccepted("LOAD_JOB", nlohmann::json::object(), ts_ms);
                            if (const auto js = ac.jobs.LoadAndPreflightJobFromFile(ac.pos->Workspace().jobs_dir / (sn.selected_job_id + ".json"), cid + "-ld"); js != jobs::JobStatus::OK) return fail(MapJobError(js), jobs::ToString(js));
                            if (const auto js = ac.jobs.StartJob(false, cid + "-ext"); js != jobs::JobStatus::OK) return fail(MapJobError(js), jobs::ToString(js));
                        }
                    }
                }
                if (!log_op("aut_ext_job_started", "aut_ext_start", sn.selected_job_id, static_cast<double>(sn.decoded_pgno))) return fail(IpcErrorCode::LOG_ERROR, "operator_event_log_failed");
                started = true;
            }
            const auto& fsn = aut_ext_.Snapshot();
            return ok_env("AUT_EXT_PLC_STEPPED", {{"user_saf_closed", user_saf_closed_}, {"aut_ext_fault_code", planning::ToString(fsn.fault_code)}, {"peri_rdy", fsn.peri_rdy}, {"stopmess", fsn.stopmess}, {"pro_act", fsn.pro_act}, {"pgno_req", fsn.pgno_req}, {"start_triggered", started}, {"decoded_pgno", fsn.decoded_pgno}, {"selected_job_id", fsn.selected_job_id}, {"aut_ext_motion_permitted", ac.runner.Interlocks().aut_ext_motion_permitted}});
        }
        const bool is_t1_only = (req.type == "CONFIGURE_TOOL_PAYLOAD" || req.type == "ACK_BACKWARD_WARNING" || req.type == "STEP_BACKWARD_ON_PATH");
        const bool is_ops = (req.type == "CONFIGURE_AUT_EXT_CELL" || req.type == "ANALYZE_CURVED_WELD_GROOVE" || req.type == "REVIEW_CURVED_GROOVE_PROPOSAL" || req.type == "PLAN_SPLINE_MULTIPASS_WELD_JOB" || req.type == "PREPARE_SEAM_OVERLAP_RESTART");
        if (!is_t1_only && !is_ops) return false;
        if (!cfgd) return fail(IpcErrorCode::NOT_READY, "unconfigured");
        if (ac.runner.State() == jobs::RunnerState::IDLE) { if (const auto hw = ac.runner.StepCycle(); hw != jobs::MotionStatus::OK) { SyncFaultLatchToJobs(ac.runner, ac.jobs); return fail((hw == jobs::MotionStatus::LOG_ERROR) ? IpcErrorCode::LOG_ERROR : IpcErrorCode::FAULT_LATCHED, jobs::ToString(hw)); } }
        if (ac.runner.State() == jobs::RunnerState::FAULT_LATCHED || (ac.weld != nullptr && ac.weld->IsWeldFaultLatched())) return fail(IpcErrorCode::FAULT_LATCHED, "FAULT_LATCHED");
        if (ac.runner.State() != jobs::RunnerState::IDLE || IsActiveJob(ac.jobs.State()) || ac.pos->IsRtcpJobActive() || (ac.weld != nullptr && ac.weld->ProcessController().State() != welding::WeldState::IDLE)) return fail(IpcErrorCode::BUSY, "motion_job_or_weld_active");
        if (req.type == "CONFIGURE_TOOL_PAYLOAD" && payload_corrupt_) return fail(IpcErrorCode::IO_ERROR, "corrupt_tool_payload_registry");
        if ((req.type == "PLAN_SPLINE_MULTIPASS_WELD_JOB" || req.type == "STEP_BACKWARD_ON_PATH" || req.type == "PREPARE_SEAM_OVERLAP_RESTART") && (payload_corrupt_ || ac.pos->ZoneCorrupt() || (ac.pos->HasExtAxes() && ac.pos->CalibCorrupt())))
            return fail(IpcErrorCode::IO_ERROR, payload_corrupt_ ? "corrupt_tool_payload_registry" : (ac.pos->ZoneCorrupt() ? "corrupt_workspace_zone_registry" : "corrupt_positioner_calib_registry"));
        if (!ac.runner.IsHomed()) return fail(IpcErrorCode::NOT_READY, "homing_required");
        if (is_t1_only && !jobs::AllowsManualTeachOrJog(ac.runner.Mode())) return fail(IpcErrorCode::MODE_FORBIDDEN, "command_requires_manual_t1");
        if (is_ops && !jobs::AllowsProgramPreflight(ac.runner.Mode())) return fail(IpcErrorCode::MODE_FORBIDDEN, "unsupported_mode");
        if (req.type == "CONFIGURE_TOOL_PAYLOAD") {
            std::string tid; planning::ToolPayloadRecord rec{}; robotcore::safety::RatedPayloadEnvelopePod env{};
            const bool has_cog = p.contains("cog_xyz_mm") ? ReqArr<3>(p, "cog_xyz_mm", rec.payload.cog_xyz_mm) : ReqArr<3>(p, "com_xyz_mm", rec.payload.cog_xyz_mm);
            const bool has_in = p.contains("principal_inertia_kgm2") ? ReqArr<3>(p, "principal_inertia_kgm2", rec.payload.principal_inertia_kgm2) : ReqArr<3>(p, "inertia_kgm2", rec.payload.principal_inertia_kgm2);
            if (!OptSafeStr(p, "tcp_id", ac.jobs.ActiveToolSnapshot().tcp_id.c_str(), tid) || !ReqFin(p, "mass_kg", rec.payload.mass_kg) || !has_cog || !has_in || !ReqBool(p, "load_verified", rec.payload.load_verified) ||
                !OptFin(p, "rated_mass_kg", env.rated_mass_kg, env.rated_mass_kg) || !OptFin(p, "max_static_moment_nm", env.max_static_moment_nm, env.max_static_moment_nm) || !OptFin(p, "max_flange_inertia_kgm2", env.max_flange_inertia_kgm2, env.max_flange_inertia_kgm2)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_tool_payload_args");
            rec.tcp_id = tid; robotcore::safety::PayloadEvaluationPod ev{}; uint64_t rev = 0; payload_reg_.ConfigurePath(troot / "payloads");
            const auto st = payload_reg_.UpsertToolPayload(active_model_id, env, rec, ev, &rev);
            if (st == planning::PayloadRegistryStatus::PAYLOAD_OVERLOAD) { payload_overload_latched_ = true; payload_gate_ok_ = false; payload_status_ = st; ac.pos->ClearRtcpJob(); ClearRestartState(); return fail(IpcErrorCode::PREFLIGHT_FAILED, "PAYLOAD_OVERLOAD"); }
            if (st == planning::PayloadRegistryStatus::CORRUPT_REGISTRY || st == planning::PayloadRegistryStatus::UNSUPPORTED_VERSION || st == planning::PayloadRegistryStatus::IO_ERROR) { payload_corrupt_ = true; payload_gate_ok_ = false; synced_model_id_.clear(); ac.pos->ClearRtcpJob(); ClearRestartState(); return fail(IpcErrorCode::IO_ERROR, planning::ToString(st)); }
            if (st != planning::PayloadRegistryStatus::OK && st != planning::PayloadRegistryStatus::UNVERIFIED_LOAD) return fail(IpcErrorCode::INVALID_PAYLOAD, planning::ToString(st));
            if (tid == ac.jobs.ActiveToolSnapshot().tcp_id) { payload_staged_ = true; payload_overload_latched_ = false; payload_status_ = st; payload_revision_ = rev; active_payload_ = rec.payload; payload_eval_ = ev; payload_gate_ok_ = (st == planning::PayloadRegistryStatus::OK && ev.verdict == robotcore::safety::PayloadVerdict::VALID && rec.payload.load_verified); }
            ac.pos->ClearRtcpJob(); ClearRestartState(); ctx_.ResetProposalsUpToWave6(ts_ms);
            if (!log_op("tool_payload_configured", "configure_tool_payload", tid, rec.payload.mass_kg)) return fail(IpcErrorCode::LOG_ERROR, "operator_event_log_failed");
            return ok_env("TOOL_PAYLOAD_CONFIGURED", {{"tcp_id", tid}, {"revision", rev}, {"status", planning::ToString(st)}, {"payload_gate_ok", payload_gate_ok_}, {"velocity_scale", ev.velocity_scale}, {"accel_jerk_scale", ev.accel_jerk_scale}});
        }
        if (req.type == "CONFIGURE_AUT_EXT_CELL") {
            planning::AutExtConfig cfg = aut_ext_.Config(); uint64_t me_idx = cfg.move_enable_input_index, plen = cfg.pgno_length; std::string pt_s = "BINARY", pp_s = "EVEN";
            bool usaf = user_saf_closed_, ae_en = aut_ext_enabled_;
            const bool has_ae_fields = p.contains("move_enable_input_index") || p.contains("check_move_enable") || p.contains("pgno_type") || p.contains("pgno_length") || p.contains("pgno_parity") || p.contains("allowlist");
            if (!OptBool(p, "user_saf_closed", user_saf_closed_, usaf) || !OptBool(p, "aut_ext_enabled", aut_ext_enabled_, ae_en) ||
                (p.contains("move_enable_input_index") && (!ReqU64(p, "move_enable_input_index", me_idx) || me_idx == 0ULL || me_idx > 4096ULL)) || !OptBool(p, "check_move_enable", cfg.check_move_enable, cfg.check_move_enable) ||
                (p.contains("pgno_type") && (!ReqStr(p, "pgno_type", pt_s) || !ParsePgnoType(pt_s, cfg.pgno_type))) || (p.contains("pgno_length") && (!ReqU64(p, "pgno_length", plen) || plen < 1ULL || plen > 16ULL)) ||
                (p.contains("pgno_parity") && (!ReqStr(p, "pgno_parity", pp_s) || !ParseParity(pp_s, cfg.pgno_parity)))) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_aut_ext_config");
            cfg.move_enable_input_index = static_cast<uint16_t>(me_idx); cfg.pgno_length = static_cast<uint8_t>(plen);
            if (p.contains("allowlist")) {
                if (!p["allowlist"].is_array() || p["allowlist"].size() > 32u) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_allowlist");
                cfg.allowlist.clear(); for (const auto& sl : p["allowlist"]) { uint64_t pg = 0; std::string jid; if (!sl.is_object() || !ReqU64(sl, "pgno", pg) || pg == 0ULL || pg > 65535ULL || !ReqStr(sl, "job_id", jid) || !IsSafeIpcId(jid)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_allowlist_slot"); cfg.allowlist.push_back({static_cast<uint16_t>(pg), std::move(jid)}); }
            }
            auto next_ae = aut_ext_;
            const bool reconf = has_ae_fields || (ae_en && !next_ae.Snapshot().configured);
            if (reconf) { if (cfg.allowlist.empty() && !p.contains("allowlist")) cfg.allowlist.push_back({1u, "default_cell_job"}); if (next_ae.Configure(cfg) == planning::AutExtFaultCode::INVALID_CONFIG) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_aut_ext_pgno_or_allowlist"); }
            if ((!usaf || reconf || ae_en != aut_ext_enabled_) && next_ae.Snapshot().configured) (void)next_ae.StepPlcHandshake(jobs::OperationMode::EXT, {usaf, false, AnyFault(ac.runner, ac.weld), payload_gate_ok_ && !payload_overload_latched_ && !payload_corrupt_, 0.0}, kTripPlc, false);
            if (!log_op("aut_ext_cell_configured", "configure_aut_ext", planning::ToString(next_ae.Snapshot().fault_code))) return fail(IpcErrorCode::LOG_ERROR, "operator_event_log_failed");
            aut_ext_ = std::move(next_ae); user_saf_closed_ = usaf; aut_ext_enabled_ = ae_en; ac.runner.SetUserSafClosed(user_saf_closed_);
            if (!user_saf_closed_ || !aut_ext_.Snapshot().peri_rdy || aut_ext_.Snapshot().stopmess || aut_ext_.Snapshot().fault_code != planning::AutExtFaultCode::NONE) ac.runner.SetAutExtMotionPermitted(false);
            const auto& sn = aut_ext_.Snapshot();
            return ok_env("AUT_EXT_CELL_CONFIGURED", {{"user_saf_closed", user_saf_closed_}, {"aut_ext_enabled", aut_ext_enabled_}, {"aut_ext_configured", sn.configured}, {"aut_ext_fault_code", planning::ToString(sn.fault_code)}, {"peri_rdy", sn.peri_rdy}, {"stopmess", sn.stopmess}, {"aut_ext_motion_permitted", ac.runner.Interlocks().aut_ext_motion_permitted}});
        }
        if (req.type == "ANALYZE_CURVED_WELD_GROOVE") {
            std::string wpf, sid, preset; double st_cnt = 7.0, rad = 180.0, swp = 45.0, bdep = 8.0, bgap = 1.6, nba = 14.0; bool use_can = false;
            if (!ReqStr(p, "workpiece_frame_id", wpf) || !IsSafeIpcId(wpf) || wpf == "base" || !OptSafeStr(p, "seam_id", "curved_groove_01", sid) || !OptSafeStr(p, "groove_preset", "curved_pipe_v_groove", preset) ||
                !OptFin(p, "station_count", 7.0, st_cnt) || !OptFin(p, "radius_mm", 180.0, rad) || !OptFin(p, "sweep_deg", 45.0, swp) || !OptFin(p, "base_depth_mm", 8.0, bdep) || !OptFin(p, "base_gap_mm", 1.6, bgap) || !OptFin(p, "nominal_bead_area_mm2", 14.0, nba) || !OptBool(p, "use_canary", false, use_can) || st_cnt < 3.0 || st_cnt > 32.0) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_analyze_groove_args");
            nlohmann::json obstacles = nlohmann::json::array(); if (p.contains("fixture_obstacles")) { if (!p["fixture_obstacles"].is_array() || p["fixture_obstacles"].size() > 64u) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_fixture_obstacles"); obstacles = p["fixture_obstacles"]; }
            ClearGrooveState(); ctx_.ResetProposalsUpToWave6(ts_ms);
            if (ac.perception_ep.empty()) { ac.perception_online = false; return fail(IpcErrorCode::NOT_READY, "perception_endpoint_unconfigured"); }
            std::vector<planning::CalibratedFrameEntry> frames; if (const auto fs = ac.frame_reg.ListFrames(frames); fs != planning::CalibrationStatus::OK) return fail(IpcErrorCode::IO_ERROR, planning::ToString(fs));
            bool found_wpf = false; std::array<double, 16> auth_tf = kId4; nlohmann::json farr = nlohmann::json::array();
            for (const auto& f : frames) { if (f.frame_id == wpf && f.parent_id == "base") { found_wpf = true; auth_tf = f.transform_parent_to_frame; } farr.push_back({{"frame_id", f.frame_id}, {"parent_id", f.parent_id}, {"transform_parent_to_frame", f.transform_parent_to_frame}}); }
            if (!found_wpf) return fail(IpcErrorCode::PREFLIGHT_FAILED, "uncalibrated_workpiece_frame");
            const uint64_t cap_ns = std::max<uint64_t>(1ULL, (ac.logger != nullptr) ? ac.logger->NowNs() : dataplane::DefaultMonotonicNowNs());
            const nlohmann::json world_doc = {{"schema_version", "world-snapshot/0.1"}, {"ts_ns", cap_ns}, {"scene_revision", ++ac.job_seq}, {"producer", "robotcontroller"}, {"units", {{"length", "mm"}, {"angle", "rad"}}}, {"frames", std::move(farr)}, {"obstacles", obstacles}};
            planning::ValidatedSceneView pre_scene{}; if (planning::ParseWorldSnapshotForPlanning(world_doc.dump(-1, ' ', false, nlohmann::json::error_handler_t::replace), pre_scene) != planning::CollisionVerdict::CLEAR) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_scene_or_fixture_obstacles");
            const auto t0 = std::chrono::steady_clock::now(); auto rem_ms = [&]() { return static_cast<int>(ac.perception_timeout_ms) - static_cast<int>(std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t0).count()); };
            nlohmann::json w_rep, g_rep, g_req{{"workpiece_frame_id", wpf}, {"seam_id", sid}, {"groove_preset", preset}, {"station_count", st_cnt}, {"radius_mm", rad}, {"sweep_deg", swp}, {"base_depth_mm", bdep}, {"base_gap_mm", bgap}, {"nominal_bead_area_mm2", nba}, {"use_canary", use_can}};
            if (p.contains("stations")) g_req["stations"] = p["stations"];
            if (!ctx_.CallPerceptionIpc("SET_WORLD_SNAPSHOT", cid + "-ws", ts_ms, {{"world_snapshot", world_doc}}, rem_ms(), w_rep) || w_rep.value("type", "") != "WORLD_SNAPSHOT_ACK") return fail(w_rep.empty() ? IpcErrorCode::IO_ERROR : IpcErrorCode::PREFLIGHT_FAILED, w_rep.empty() ? "perception_unavailable" : "perception_rejected_world_snapshot");
            if (!ctx_.CallPerceptionIpc("ANALYZE_CURVED_GROOVE", cid, ts_ms, g_req, rem_ms(), g_rep)) return fail(IpcErrorCode::IO_ERROR, "perception_unavailable");
            if (g_rep.value("type", "") != "CURVED_GROOVE_PROPOSAL" || !g_rep["payload"].contains("curved_groove_proposal") || !g_rep["payload"]["curved_groove_proposal"].is_object() || !g_rep["payload"].contains("world_snapshot") || !g_rep["payload"]["world_snapshot"].is_object()) return fail(IpcErrorCode::PREFLIGHT_FAILED, "perception_analyze_groove_failed");
            const auto& gp = g_rep["payload"]["curved_groove_proposal"]; std::string rst; PendingGrooveProposal prop{}; std::array<double, 16> inv_tf{}; double inv_err = 0.0; std::vector<std::array<double, 3>> kbase;
            if (!ReqStr(gp, "review_status", rst) || rst != "proposal" || !ReqStr(gp, "proposal_id", prop.proposal_id) || !IsSafeIpcId(prop.proposal_id) || !ReqStr(gp, "seam_id", prop.seam_id) || !IsSafeIpcId(prop.seam_id) || !ReqStr(gp, "workpiece_frame_id", prop.workpiece_frame_id) || prop.workpiece_frame_id != wpf ||
                !ReqStr(gp, "model_id", prop.model_id) || !IsSafeIpcId(prop.model_id) || !ReqStr(gp, "model_version", prop.model_version) || !IsPrintVer(prop.model_version) || !ReqU64(gp, "ts_ns", prop.ts_ns) || prop.ts_ns == 0ULL || !ReqU64(gp, "scene_revision", prop.scene_revision) || prop.scene_revision != pre_scene.scene_revision ||
                !ReqFin(gp, "total_arc_length_mm", prop.total_arc_length_mm) || prop.total_arc_length_mm < 2.0 || !ReqFin(gp, "max_root_gap_mm", prop.max_root_gap_mm) || !ReqFin(gp, "confidence", prop.confidence) || !ReqArr<16>(gp, "T_base_workpiece", prop.t_base_workpiece) || !adapters::VerifyRigidTransformAndInverse(prop.t_base_workpiece, inv_tf, inv_err) ||
                !ReqArrSeq<3>(gp, "spline_knots_wp_mm", 4u, 64u, prop.spline_knots_wp_mm) || !ReqArrSeq<3>(gp, "spline_knots_base_mm", prop.spline_knots_wp_mm.size(), prop.spline_knots_wp_mm.size(), kbase) || !gp.contains("passes") || !gp["passes"].is_array() || gp["passes"].empty() || gp["passes"].size() > 8u) return fail(IpcErrorCode::PREFLIGHT_FAILED, "invalid_or_untrusted_groove_proposal");
            for (std::size_t i = 0; i < 16u; ++i) if (std::fabs(prop.t_base_workpiece[i] - auth_tf[i]) > 1.0e-3) return fail(IpcErrorCode::PREFLIGHT_FAILED, "groove_proposal_frame_mismatch");
            for (std::size_t i = 0; i < prop.spline_knots_wp_mm.size(); ++i) {
                const auto& pw = prop.spline_knots_wp_mm[i]; const auto& pb = kbase[i]; const auto& tf = prop.t_base_workpiece;
                if (std::hypot(pw[0], std::hypot(pw[1], pw[2])) > kMaxCoordMm || std::hypot(pb[0], std::hypot(pb[1], pb[2])) > kMaxCoordMm ||
                    std::hypot(tf[0] * pw[0] + tf[1] * pw[1] + tf[2] * pw[2] + tf[3] - pb[0], std::hypot(tf[4] * pw[0] + tf[5] * pw[1] + tf[6] * pw[2] + tf[7] - pb[1], tf[8] * pw[0] + tf[9] * pw[1] + tf[10] * pw[2] + tf[11] - pb[2])) > 1.0e-2) return fail(IpcErrorCode::PREFLIGHT_FAILED, "groove_knot_transform_mismatch");
            }
            if (gp.contains("stations") && gp["stations"].is_array() && !gp["stations"].empty()) {
                std::array<double, 3> nsum{}; for (const auto& st : gp["stations"]) { std::array<double, 3> nv{}; if (st.is_object() && ReqArr<3>(st, "surface_normal_wp", nv)) { nsum[0] += nv[0]; nsum[1] += nv[1]; nsum[2] += nv[2]; } }
                const double nl = std::hypot(nsum[0], std::hypot(nsum[1], nsum[2])); if (nl > 1.0e-6) prop.seam_normal_wp = {nsum[0] / nl, nsum[1] / nl, nsum[2] / nl};
            }
            planning::ValidatedSceneView rep_scene{}; if (planning::ParseWorldSnapshotForPlanning(g_rep["payload"]["world_snapshot"].dump(-1, ' ', false, nlohmann::json::error_handler_t::replace), rep_scene) != planning::CollisionVerdict::CLEAR || rep_scene.scene_revision != pre_scene.scene_revision) return fail(IpcErrorCode::PREFLIGHT_FAILED, "invalid_reply_world_snapshot");
            uint64_t prev_pidx = 0;
            for (std::size_t i = 0; i < gp["passes"].size(); ++i) {
                const auto& jp = gp["passes"][i]; std::string prs, rstr; uint64_t pidx = 0; planning::GroovePassSpec ps{};
                if (!jp.is_object() || !ReqStr(jp, "review_status", prs) || prs != "proposal" || !ReqU64(jp, "pass_index", pidx) || (i > 0u && pidx <= prev_pidx) || !ReqStr(jp, "role", rstr) || !ParseRole(rstr, ps.role) ||
                    !ReqFin(jp, "delta_y_mm", ps.delta_y_mm) || !ReqFin(jp, "delta_z_mm", ps.delta_z_mm) || !ReqFin(jp, "weave_amplitude_mm", ps.weave_amplitude_mm) || !ReqFin(jp, "travel_speed_trim_ratio", ps.travel_speed_trim_ratio) || !ReqFin(jp, "wire_feed_trim_ratio", ps.wire_feed_trim_ratio) ||
                    std::fabs(ps.travel_speed_trim_ratio) > 0.20 + 1.0e-9 || std::fabs(ps.wire_feed_trim_ratio) > 0.20 + 1.0e-9) return fail(IpcErrorCode::PREFLIGHT_FAILED, "invalid_groove_pass_entry");
                prev_pidx = pidx; ps.pass_index = static_cast<uint8_t>(i + 1u); ps.reverse_direction = (i % 2u == 1u); prop.passes.push_back(ps);
            }
            if (prop.passes.front().role != planning::GrooveLayerRole::ROOT) return fail(IpcErrorCode::PREFLIGHT_FAILED, "groove_missing_root_pass");
            if (!log_op("curved_groove_proposal_received", "analyze_curved_groove", prop.proposal_id, static_cast<double>(prop.passes.size()))) return fail(IpcErrorCode::LOG_ERROR, "operator_event_log_failed");
            pre_scene.ts_ns = cap_ns; prop.scene = pre_scene; prop.scan_q11 = ac.runner.CurrentAllJointPositions(); pending_groove_ = std::move(prop); has_groove_proposal_ = true; groove_review_status_ = "proposal";
            return ok_env("CURVED_GROOVE_PROPOSAL_READY", {{"proposal_id", pending_groove_.proposal_id}, {"seam_id", pending_groove_.seam_id}, {"workpiece_frame_id", pending_groove_.workpiece_frame_id}, {"review_status", "proposal"}, {"pass_count", pending_groove_.passes.size()}, {"total_arc_length_mm", pending_groove_.total_arc_length_mm}, {"max_root_gap_mm", pending_groove_.max_root_gap_mm}, {"confidence", pending_groove_.confidence}});
        }
        if (req.type == "REVIEW_CURVED_GROOVE_PROPOSAL") {
            if (!has_groove_proposal_ || groove_review_status_ != "proposal") return fail(IpcErrorCode::NOT_READY, "no_pending_groove_proposal");
            std::string pid, dec; if (!ReqStr(p, "proposal_id", pid) || !IsSafeIpcId(pid) || !ReqStr(p, "decision", dec) || (dec != "accept" && dec != "reject")) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_groove_review_args");
            if (pid != pending_groove_.proposal_id) return fail(IpcErrorCode::PREFLIGHT_STALE, "proposal_id_mismatch");
            if (dec == "reject") {
                if (!log_op("operator_reject", "reject_curved_groove", pid)) return fail(IpcErrorCode::LOG_ERROR, "operator_event_log_failed");
                has_groove_proposal_ = false; pending_groove_ = {}; groove_review_status_ = "rejected";
                return ok_env("CURVED_GROOVE_PROPOSAL_REVIEWED", {{"proposal_id", pid}, {"decision", "reject"}, {"review_status", "rejected"}, {"accepted_pass_count", 0u}});
            }
            if (MaxDiff11(ac.runner.CurrentAllJointPositions(), pending_groove_.scan_q11) > 1.0e-6) { ClearGrooveState(); return fail(IpcErrorCode::PREFLIGHT_STALE, "post_analyze_pose_changed"); }
            if (!log_op("operator_accept", "accept_curved_groove", pid, static_cast<double>(pending_groove_.passes.size()))) return fail(IpcErrorCode::LOG_ERROR, "operator_event_log_failed");
            accepted_groove_ = std::move(pending_groove_); pending_groove_ = {}; has_groove_proposal_ = false; has_accepted_groove_ = true; groove_review_status_ = "accepted";
            return ok_env("CURVED_GROOVE_PROPOSAL_REVIEWED", {{"proposal_id", pid}, {"decision", "accept"}, {"review_status", "accepted"}, {"accepted_pass_count", accepted_groove_.passes.size()}});
        }
        if (req.type == "PLAN_SPLINE_MULTIPASS_WELD_JOB") {
            if (ctx_.HasAnyPendingGate()) return fail(IpcErrorCode::PREFLIGHT_FAILED, "proposal_pending_operator_review");
            IpcErrorCode ce = IpcErrorCode::NONE; std::string cd; if (!PreflightRtcpJobGate(active_model_id, jobs::IsManualMode(ac.runner.Mode()), ce, cd)) return fail(ce, cd);
            std::string jid; planning::CurvedSplinePlannerConfig scfg{}; uint64_t min_br = 200ULL;
            if (!ReqStr(p, "job_id", jid) || !IsSafeIpcId(jid) || !OptFin(p, "standoff_mm", 28.0, scfg.standoff_mm) || !OptFin(p, "bridge_clearance_mm", 75.0, scfg.bridge_clearance_mm) ||
                (p.contains("min_interpass_bridge_steps") && (!ReqU64(p, "min_interpass_bridge_steps", min_br) || min_br < 20ULL || min_br > 5000ULL))) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_spline_plan_args");
            scfg.min_interpass_bridge_steps = static_cast<std::size_t>(min_br);
            if (payload_staged_) { scfg.payload_velocity_scale = payload_eval_.velocity_scale; scfg.payload_accel_jerk_scale = payload_eval_.accel_jerk_scale; }
            const double def_v = (ac.weld != nullptr && ac.weld->ProcessController().IsRecipeConfigured()) ? ac.weld->ProcessController().ActiveRecipe().travel_speed_mm_s : 40.0;
            double v_mm_s = def_v; if (!OptFin(p, "travel_speed_mm_s", def_v, v_mm_s) || v_mm_s <= 0.0) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_travel_speed_mm_s");
            const bool use_8 = ac.pos->HasExtAxes() && ac.runner.Package().safety.num_joints == 8;
            std::vector<std::array<double, 3>> knots; std::array<double, 3> nrm{0.0, 0.0, 1.0}; std::vector<planning::GroovePassSpec> passes;
            if (p.contains("seam_knots_mm")) {
                if (!ReqArrSeq<3>(p, "seam_knots_mm", 4u, 64u, knots) || !ReqArr<3>(p, "seam_normal", nrm)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_seam_knots_or_normal");
                if (p.contains("passes")) {
                    if (!p["passes"].is_array() || p["passes"].size() > 8u) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_passes_array");
                    for (std::size_t i = 0; i < p["passes"].size(); ++i) { const auto& jp = p["passes"][i]; std::string rs; planning::GroovePassSpec ps{}; if (!jp.is_object() || !ReqStr(jp, "role", rs) || !ParseRole(rs, ps.role) || !OptFin(jp, "delta_y_mm", 0.0, ps.delta_y_mm) || !OptFin(jp, "delta_z_mm", 0.0, ps.delta_z_mm) || !OptFin(jp, "weave_amplitude_mm", 0.0, ps.weave_amplitude_mm) || !OptFin(jp, "travel_speed_trim_ratio", 0.0, ps.travel_speed_trim_ratio) || !OptFin(jp, "wire_feed_trim_ratio", 0.0, ps.wire_feed_trim_ratio) || !OptBool(jp, "reverse_direction", i % 2u == 1u, ps.reverse_direction)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_pass_spec"); ps.pass_index = static_cast<uint8_t>(i + 1u); passes.push_back(ps); }
                }
            } else if (has_accepted_groove_) {
                robotcore::kinematics::FkTransform tf = accepted_groove_.t_base_workpiece;
                if (use_8 && robotcore::kinematics::TransformRobotBasePoseToWorkpiece(ac.pos->Calib().Config(), kId4, accepted_groove_.t_base_workpiece, accepted_groove_.scan_q11[6], accepted_groove_.scan_q11[7], tf) != robotcore::kinematics::PositionerStatus::OK) return fail(IpcErrorCode::PREFLIGHT_FAILED, "groove_to_positioner_transform_failed");
                for (const auto& kw : accepted_groove_.spline_knots_wp_mm) knots.push_back({tf[0] * kw[0] + tf[1] * kw[1] + tf[2] * kw[2] + tf[3], tf[4] * kw[0] + tf[5] * kw[1] + tf[6] * kw[2] + tf[7], tf[8] * kw[0] + tf[9] * kw[1] + tf[10] * kw[2] + tf[11]});
                const std::array<double, 3> rn{tf[0] * accepted_groove_.seam_normal_wp[0] + tf[1] * accepted_groove_.seam_normal_wp[1] + tf[2] * accepted_groove_.seam_normal_wp[2], tf[4] * accepted_groove_.seam_normal_wp[0] + tf[5] * accepted_groove_.seam_normal_wp[1] + tf[6] * accepted_groove_.seam_normal_wp[2], tf[8] * accepted_groove_.seam_normal_wp[0] + tf[9] * accepted_groove_.seam_normal_wp[1] + tf[10] * accepted_groove_.seam_normal_wp[2]};
                const double nl = std::hypot(rn[0], std::hypot(rn[1], rn[2])); if (nl > 1.0e-9) nrm = {rn[0] / nl, rn[1] / nl, rn[2] / nl}; passes = accepted_groove_.passes;
            } else return fail(IpcErrorCode::NOT_READY, "no_accepted_groove_or_payload_knots");
            const planning::ValidatedSceneView* scene_ptr = (!p.contains("seam_knots_mm") && has_accepted_groove_ && accepted_groove_.scene.valid) ? &accepted_groove_.scene : nullptr;
            const uint64_t now_ns = std::max<uint64_t>(1ULL, (ac.logger != nullptr) ? ac.logger->NowNs() : dataplane::DefaultMonotonicNowNs());
            planning::CollisionCheckConfig col_cfg{}; col_cfg.max_scene_age_ns = 30000000000ULL;
            const auto wv = (ac.weld != nullptr) ? ac.weld->ProcessController().ActiveWeave() : welding::WeaveConfig{};
            const auto* pos_ptr = use_8 ? &ac.pos->Calib().Config() : nullptr; const auto* zn_ptr = ac.pos->HasActiveZones() ? &ac.pos->ActiveZones() : nullptr;
            planning::MultiPassGroovePlanOutput mp_out{}; jobs::MotionStatus ms = jobs::MotionStatus::OK;
            if (!passes.empty()) ms = planning::PlanMultiPassGrooveWeldJob(ac.runner.Package(), ac.jobs.ActiveToolSnapshot(), pos_ptr, knots, nrm, passes, wv, ac.runner.CurrentAllJointPositions(), v_mm_s, jobs::RequiresT1SpeedCap(ac.runner.Mode()), scfg, mp_out, scene_ptr, now_ns, col_cfg, zn_ptr);
            else { planning::CurvedSplinePlanOutput sp_out{}; ms = planning::PlanCurvedSplineWeldJob(ac.runner.Package(), ac.jobs.ActiveToolSnapshot(), pos_ptr, knots, nrm, wv, ac.runner.CurrentAllJointPositions(), v_mm_s, jobs::RequiresT1SpeedCap(ac.runner.Mode()), scfg, sp_out, scene_ptr, now_ns, col_cfg, zn_ptr); mp_out = {std::move(sp_out.trajectory), {{"spline_01", 0, sp_out.seam_start_step, sp_out.seam_end_step, false}}, {}, sp_out.spline_arc_length_mm, sp_out.max_gravity_residual_deg, sp_out.max_tcp_speed_mm_s, sp_out.collision, sp_out.zone_report}; }
            ac.pos->LastZoneReport() = mp_out.zone_report; ac.pos->LastCollision() = mp_out.collision;
            if (ms != jobs::MotionStatus::OK) { if (mp_out.zone_report.verdict != robotcore::safety::ZoneVerdict::CLEAR) return fail(IpcErrorCode::PREFLIGHT_FAILED, "zone_violation"); return fail(MapMotErr(ms), jobs::ToString(ms)); }
            ac.pos->ClearRtcpJob(); ClearRestartState();
            if (ac.weld != nullptr && ac.weld->HasImportedWeldJob()) (void)ac.weld->OnPostCommandAccepted("LOAD_JOB", nlohmann::json::object(), 0);
            if (ac.jobs.State() != jobs::JobState::EMPTY) (void)ac.jobs.LoadAndPreflightJob({}, "rtcp_clear");
            source_traj_ = mp_out.trajectory; source_windows_ = mp_out.seam_windows; spline_job_id_ = jid; spline_arc_len_mm_ = mp_out.spline_arc_length_mm;
            ac.pos->ArmWindowedRtcpPlan(jid, std::move(mp_out.trajectory), std::move(mp_out.seam_windows), mp_out.max_gravity_residual_deg, mp_out.max_tcp_speed_mm_s, 0.0, false, true, scene_ptr);
            if (!log_op("spline_multipass_weld_planned", "plan_spline_multipass", jid, spline_arc_len_mm_)) { ac.pos->ClearRtcpJob(); ClearRestartState(); return fail(IpcErrorCode::LOG_ERROR, "operator_event_log_failed"); }
            return ok_env("SPLINE_MULTIPASS_WELD_JOB_PLANNED", {{"job_id", jid}, {"total_steps", source_traj_.q_steps.size()}, {"window_count", source_windows_.size()}, {"spline_arc_length_mm", spline_arc_len_mm_}, {"max_gravity_residual_deg", mp_out.max_gravity_residual_deg}, {"max_tcp_speed_mm_s", mp_out.max_tcp_speed_mm_s}});
        }
        if (req.type == "ACK_BACKWARD_WARNING") {
            if (ctx_.HasAnyPendingGate()) return fail(IpcErrorCode::PREFLIGHT_FAILED, "proposal_pending_operator_review");
            bool ok_c = false; if (!ReqBool(p, "operator_confirmed", ok_c) || !ok_c) return fail(IpcErrorCode::INVALID_PAYLOAD, "operator_confirmation_required");
            std::size_t h_st = 0; if (!ResolveHaltedStep(ac.runner.CurrentAllJointPositions(), ac.runner.Package().safety.num_joints, h_st)) return fail(IpcErrorCode::NOT_READY, "no_halted_spline_pose");
            if (!log_op("backward_warning_acknowledged", "ack_backward_warning", spline_job_id_, static_cast<double>(h_st))) return fail(IpcErrorCode::LOG_ERROR, "operator_event_log_failed");
            halted_step_ = h_st; backward_warning_acked_ = true;
            return ok_env("BACKWARD_WARNING_ACKED", {{"job_id", spline_job_id_}, {"halted_step", halted_step_}, {"backward_warning_acked", true}});
        }
        if (req.type == "STEP_BACKWARD_ON_PATH") {
            const bool acked = std::exchange(backward_warning_acked_, false);
            if (ctx_.HasAnyPendingGate()) return fail(IpcErrorCode::PREFLIGHT_FAILED, "proposal_pending_operator_review");
            IpcErrorCode ce = IpcErrorCode::NONE; std::string cd; if (!PreflightRtcpJobGate(active_model_id, true, ce, cd)) return fail(ce, cd);
            planning::BackwardRetraceRequest breq{}; breq.warning_acknowledged = acked; breq.arc_is_off = true;
            if (!OptFin(p, "retrace_distance_mm", 15.0, breq.retrace_distance_mm) || !OptFin(p, "t1_retrace_speed_mm_s", 40.0, breq.t1_retrace_speed_mm_s)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_backward_args");
            if (!acked) return fail(IpcErrorCode::MODE_FORBIDDEN, "backward_warning_ack_required");
            std::size_t h_st = 0; if (!ResolveHaltedStep(ac.runner.CurrentAllJointPositions(), ac.runner.Package().safety.num_joints, h_st)) return fail(IpcErrorCode::NOT_READY, "no_halted_spline_pose");
            breq.halted_step = h_st; planning::BackwardRetraceOutput bout{}; const bool use_8 = ac.pos->HasExtAxes() && ac.runner.Package().safety.num_joints == 8;
            const auto ms = planning::PlanBackwardOnSeamPath(ac.runner.Package(), ac.jobs.ActiveToolSnapshot(), source_traj_, ac.runner.CurrentAllJointPositions(), true, breq, bout, use_8 ? &ac.pos->Calib().Config() : nullptr, ac.pos->HasActiveZones() ? &ac.pos->ActiveZones() : nullptr);
            if (ms != jobs::MotionStatus::OK) return fail(MapMotErr(ms), jobs::ToString(ms));
            if (const auto rs = ac.runner.StartMultiAxisDiscreteTrajectory(bout.retrace_trajectory, cid); rs != jobs::MotionStatus::OK) return fail(MapMotErr(rs), jobs::ToString(rs));
            halted_step_ = bout.halted_step; overlap_step_ = bout.overlap_step; last_retrace_mm_ = bout.actual_retrace_mm; retrace_done_ = true; interrupted_ = false;
            if (!log_op("backward_on_path_started", "step_backward_on_path", spline_job_id_, last_retrace_mm_)) return fail(IpcErrorCode::LOG_ERROR, "operator_event_log_failed");
            return ok_env("BACKWARD_ON_PATH_STARTED", {{"job_id", spline_job_id_}, {"halted_step", halted_step_}, {"overlap_step", overlap_step_}, {"actual_retrace_mm", last_retrace_mm_}, {"total_steps", bout.retrace_trajectory.q_steps.size()}});
        }
        if (ctx_.HasAnyPendingGate()) return fail(IpcErrorCode::PREFLIGHT_FAILED, "proposal_pending_operator_review");
        IpcErrorCode ce = IpcErrorCode::NONE; std::string cd; if (!PreflightRtcpJobGate(active_model_id, jobs::IsManualMode(ac.runner.Mode()), ce, cd)) return fail(ce, cd);
        if (!retrace_done_) return fail(IpcErrorCode::NOT_READY, "backward_retrace_not_completed");
        const bool use_8 = ac.pos->HasExtAxes() && ac.runner.Package().safety.num_joints == 8; planning::SeamOverlapRestartOutput rout{};
        const auto ms = planning::BuildSeamOverlapRestartPlan(ac.runner.Package(), ac.jobs.ActiveToolSnapshot(), source_traj_, source_windows_, halted_step_, overlap_step_, ac.runner.CurrentAllJointPositions(), rout, use_8 ? &ac.pos->Calib().Config() : nullptr, ac.pos->HasActiveZones() ? &ac.pos->ActiveZones() : nullptr);
        if (ms != jobs::MotionStatus::OK) return fail(MapMotErr(ms), jobs::ToString(ms));
        source_traj_ = rout.restart_trajectory; source_windows_ = rout.shifted_windows; retrace_done_ = false; overlap_ready_ = true;
        ac.pos->ArmWindowedRtcpPlan(spline_job_id_, std::move(rout.restart_trajectory), std::move(rout.shifted_windows), 0.0, rout.max_tcp_speed_mm_s, 0.0, false, true, nullptr);
        if (!log_op("seam_overlap_restart_prepared", "prepare_overlap_restart", spline_job_id_, rout.overlap_distance_mm)) { ac.pos->ClearRtcpJob(); ClearRestartState(); return fail(IpcErrorCode::LOG_ERROR, "operator_event_log_failed"); }
        return ok_env("SEAM_OVERLAP_RESTART_PREPARED", {{"job_id", spline_job_id_}, {"overlap_step", overlap_step_}, {"overlap_distance_mm", rout.overlap_distance_mm}, {"shifted_window_count", source_windows_.size()}, {"total_steps", source_traj_.q_steps.size()}});
    } catch (...) { out_err = IpcErrorCode::INVALID_PAYLOAD; out_resp = {"ipc/1.0", "ERROR", req.correlation_id, ts_ms, {{"ok", false}, {"error_code", "INVALID_PAYLOAD"}, {"detail", "wave7_coordinator_exception"}}}; return true; }
}
}  // namespace robotcontroller::ipc

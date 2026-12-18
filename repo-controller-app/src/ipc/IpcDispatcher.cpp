#include "robotcontroller/ipc/IpcEnvelope.hpp"
#include "robotcontroller/ipc/CellSharedContext.hpp"
#include "robotcontroller/ipc/FlywheelIpcCoordinator.hpp"
#include "robotcontroller/ipc/ScanToWeldCoordinator.hpp"
#include "robotcontroller/planning/NdofCellSupport.hpp"
#include <algorithm>
#include <cmath>
#include <limits>

namespace robotcontroller::ipc {
namespace {
bool IsDosDeviceName(const std::string& s) noexcept {
    if (s.size() != 3u && s.size() != 4u) return false;
    std::string u = s;
    for (char& c : u) if (c >= 'a' && c <= 'z') c = static_cast<char>(c - 32);
    if (u.size() == 3u) return u == "CON" || u == "PRN" || u == "AUX" || u == "NUL";
    return (u.compare(0, 3, "COM") == 0 || u.compare(0, 3, "LPT") == 0) && u[3] >= '1' && u[3] <= '9';
}
bool IsSafeId(const std::string& s) noexcept {
    if (s.empty() || s.size() > 128u || IsDosDeviceName(s)) return false;
    for (unsigned char c : s) if (!((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '_' || c == '-')) return false;
    return true;
}
bool IsUpperSnake(const std::string& s) noexcept {
    if (s.empty() || s.size() > 64u || !(s[0] >= 'A' && s[0] <= 'Z')) return false;
    for (unsigned char c : s) if (!((c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '_')) return false;
    return true;
}
bool IsPrintableId(const std::string& s) noexcept {
    if (s.empty() || s.size() > 128u) return false;
    for (unsigned char c : s) if (c < 0x21u || c > 0x7Eu) return false;
    return true;
}
std::string SanitizeCorrStr(const std::string& raw) {
    std::string out;
    for (unsigned char c : raw) if (out.size() < 128u && c >= 0x21u && c <= 0x7Eu) out.push_back(static_cast<char>(c));
    return out;
}
IpcErrorCode CheckSchemaVersion(const std::string& ver) noexcept {
    if (ver.size() < 7u || ver.compare(0, 4, "ipc/") != 0) return IpcErrorCode::INVALID_SCHEMA_VERSION;
    const std::size_t dot = ver.find('.', 4);
    if (dot == std::string::npos || dot == 4u || dot + 1u >= ver.size() || (dot - 4u) > 6u || (ver.size() - dot - 1u) > 6u) return IpcErrorCode::INVALID_SCHEMA_VERSION;
    unsigned major = 0;
    for (std::size_t i = 4; i < dot; ++i) {
        if (ver[i] < '0' || ver[i] > '9') return IpcErrorCode::INVALID_SCHEMA_VERSION;
        major = major * 10u + static_cast<unsigned>(ver[i] - '0');
    }
    for (std::size_t i = dot + 1u; i < ver.size(); ++i) if (ver[i] < '0' || ver[i] > '9') return IpcErrorCode::INVALID_SCHEMA_VERSION;
    return (major == 1u) ? IpcErrorCode::NONE : IpcErrorCode::UNSUPPORTED_SCHEMA_VERSION;
}
bool IsActiveJob(jobs::JobState s) noexcept {
    return s == jobs::JobState::RUNNING || s == jobs::JobState::PAUSING || s == jobs::JobState::PAUSED || s == jobs::JobState::STOPPING;
}
bool IsSafetyOverrideAttempt(const std::string& t) noexcept {
    return t.find("ESTOP") != std::string::npos || t.find("E_STOP") != std::string::npos || t.find("FAULT") != std::string::npos ||
           t.find("BYPASS") != std::string::npos || t.find("SHIELD") != std::string::npos || t == "OVERRIDE_SAFETY";
}
bool ReqStr(const nlohmann::json& j, const char* k, std::string& out) {
    const auto it = j.find(k); return it != j.end() && it->is_string() && (out = it->get<std::string>(), true);
}
bool OptSafeId(const nlohmann::json& j, const char* k, const char* def, std::string& out) {
    const auto it = j.find(k); return (it == j.end()) ? (out = def, true) : (it->is_string() && (out = it->get<std::string>(), IsSafeId(out)));
}
bool OptBool(const nlohmann::json& j, const char* k, bool def, bool& out) {
    const auto it = j.find(k); return (it == j.end()) ? (out = def, true) : (it->is_boolean() && (out = it->get<bool>(), true));
}
bool ReqIntRange(const nlohmann::json& j, const char* k, int lo, int hi, int& out) {
    const auto it = j.find(k);
    if (it == j.end() || !it->is_number_integer()) return false;
    if (it->is_number_unsigned()) { const uint64_t u = it->get<uint64_t>(); return u <= static_cast<uint64_t>(hi) && (out = static_cast<int>(u), out >= lo); }
    const int64_t v = it->get<int64_t>();
    return v >= lo && v <= hi && (out = static_cast<int>(v), true);
}
bool ReqFinite(const nlohmann::json& j, const char* k, double& out) {
    const auto it = j.find(k);
    if (it == j.end() || !it->is_number()) return false;
    const double v = it->get<double>(); return std::isfinite(v) && (out = v, true);
}
bool ParseJogScale(const nlohmann::json& p, double t1_qd_cap, double& out) {
    if (p.contains("speed_scale")) return ReqFinite(p, "speed_scale", out) && out > 0.0 && out <= 1.0;
    if (!p.contains("max_speed_rad_s")) { out = jobs::MotionSimRunner::kManualT1MaxScale; return true; }
    double max_spd = 0.0;
    if (!ReqFinite(p, "max_speed_rad_s", max_spd) || max_spd <= 0.0) return false;
    const double full_qd = (t1_qd_cap > 1e-9) ? (t1_qd_cap / jobs::MotionSimRunner::kManualT1MaxScale) : 1.0;
    return (out = std::min(jobs::MotionSimRunner::kManualT1MaxScale, max_spd / full_qd)) > 0.0;
}
bool ReqArr3(const nlohmann::json& j, const char* k, std::array<double, 3>& out) {
    const auto it = j.find(k);
    if (it == j.end() || !it->is_array() || it->size() != 3u) return false;
    for (std::size_t i = 0; i < 3u; ++i) {
        if (!(*it)[i].is_number() || !std::isfinite((*it)[i].get<double>())) return false;
        out[i] = (*it)[i].get<double>();
    }
    return true;
}
IpcErrorCode MapCatalogError(planning::CatalogStatus s) noexcept {
    if (s == planning::CatalogStatus::OK) return IpcErrorCode::NONE;
    if (s == planning::CatalogStatus::IO_ERROR) return IpcErrorCode::IO_ERROR;
    if (s == planning::CatalogStatus::UNSUPPORTED_VERSION || s == planning::CatalogStatus::UNSUPPORTED_FRAME || s == planning::CatalogStatus::TOOL_MISMATCH) {
        return IpcErrorCode::PREFLIGHT_FAILED;
    }
    return IpcErrorCode::INVALID_PAYLOAD;
}
IpcErrorCode MapMotionError(jobs::MotionStatus s) noexcept {
    if (s == jobs::MotionStatus::OK) return IpcErrorCode::NONE;
    if (s == jobs::MotionStatus::UNCONFIGURED) return IpcErrorCode::NOT_READY;
    if (s == jobs::MotionStatus::BUSY) return IpcErrorCode::BUSY;
    if (s == jobs::MotionStatus::UNSUPPORTED_MODE || s == jobs::MotionStatus::MODE_FORBIDDEN) return IpcErrorCode::MODE_FORBIDDEN;
    if (s == jobs::MotionStatus::IK_FAILED || s == jobs::MotionStatus::PLAN_FAILED) return IpcErrorCode::PREFLIGHT_FAILED;
    if (s == jobs::MotionStatus::SAFETY_REJECTED || s == jobs::MotionStatus::FAULT_LATCHED) return IpcErrorCode::FAULT_LATCHED;
    return (s == jobs::MotionStatus::LOG_ERROR) ? IpcErrorCode::LOG_ERROR : IpcErrorCode::INVALID_PAYLOAD;
}
}  // namespace

bool IsSafeIpcId(const std::string& s) noexcept { return IsSafeId(s); }
IpcErrorCode MapJobError(jobs::JobStatus s) noexcept {
    if (s == jobs::JobStatus::OK) return IpcErrorCode::NONE;
    if (s == jobs::JobStatus::NOT_READY) return IpcErrorCode::NOT_READY;
    if (s == jobs::JobStatus::BUSY) return IpcErrorCode::BUSY;
    if (s == jobs::JobStatus::IO_ERROR) return IpcErrorCode::IO_ERROR;
    if (s == jobs::JobStatus::MODE_FORBIDDEN) return IpcErrorCode::MODE_FORBIDDEN;
    if (s == jobs::JobStatus::PREFLIGHT_STALE) return IpcErrorCode::PREFLIGHT_STALE;
    if (s == jobs::JobStatus::FAULT_LATCHED) return IpcErrorCode::FAULT_LATCHED;
    if (s == jobs::JobStatus::LOG_ERROR) return IpcErrorCode::LOG_ERROR;
    return (s == jobs::JobStatus::UNSUPPORTED_VERSION || s == jobs::JobStatus::UNSUPPORTED_FRAME ||
            s == jobs::JobStatus::ROBOT_MISMATCH || s == jobs::JobStatus::TOOL_MISMATCH || s == jobs::JobStatus::PREFLIGHT_FAILED)
               ? IpcErrorCode::PREFLIGHT_FAILED : IpcErrorCode::INVALID_PAYLOAD;
}
void SyncFaultLatchToJobs(jobs::MotionSimRunner& runner, jobs::JobManager& jobs) noexcept {
    if (runner.State() == jobs::RunnerState::FAULT_LATCHED && (jobs.State() == jobs::JobState::PREFLIGHT_OK || IsActiveJob(jobs.State()))) (void)jobs.StopJob();
}
const char* ToString(IpcErrorCode c) noexcept {
    static constexpr const char* k[] = {"NONE", "PAYLOAD_TOO_LARGE", "MALFORMED_JSON", "INVALID_ENVELOPE",
        "MISSING_SCHEMA_VERSION", "INVALID_SCHEMA_VERSION", "UNSUPPORTED_SCHEMA_VERSION", "INVALID_TIMESTAMP",
        "UNSUPPORTED_COMMAND", "FORBIDDEN_SAFETY_OVERRIDE", "INVALID_PAYLOAD", "NOT_READY", "BUSY",
        "MODE_FORBIDDEN", "PREFLIGHT_FAILED", "PREFLIGHT_STALE", "FAULT_LATCHED", "IO_ERROR", "LOG_ERROR",
        "CONTROL_AUTHORITY_DENIED", "IDENTITY_MISMATCH"};
    return static_cast<std::size_t>(c) < (sizeof(k) / sizeof(k[0])) ? k[static_cast<std::size_t>(c)] : "UNKNOWN";
}
namespace detail {
void ScrubEnvelopeDeep(IpcEnvelope& env) noexcept;
bool IsSafetyOverrideVerb(const std::string& t) noexcept { return t != "ACKNOWLEDGE_SAFETY_FAULT" && IsSafetyOverrideAttempt(t); }
bool IsTeachingRpc(const std::string& t) noexcept { return IsTeachingProposalAllowedCommand(t) || IsPrivilegedTeachingHmiCommand(t); }
IpcErrorCode ValidateFlatHeader(bool root_obj, uint16_t seen, uint16_t ok, const std::string& sv, const std::string& type, const std::string& cid, std::string* best_corr) noexcept try {
    if (!root_obj) { return IpcErrorCode::INVALID_ENVELOPE; }
    if (best_corr != nullptr && (ok & (1u << 3u)) != 0u) { *best_corr = SanitizeCorrStr(cid); }
    if ((seen & (1u << 1u)) == 0u) { return IpcErrorCode::MISSING_SCHEMA_VERSION; }
    if ((ok & (1u << 1u)) == 0u) { return IpcErrorCode::INVALID_SCHEMA_VERSION; }
    if (const auto vc = CheckSchemaVersion(sv); vc != IpcErrorCode::NONE) { return vc; }
    if ((ok & (1u << 2u)) == 0u || !IsUpperSnake(type) || (ok & (1u << 3u)) == 0u || !IsPrintableId(cid)) { return IpcErrorCode::INVALID_ENVELOPE; }
    if ((ok & (1u << 4u)) == 0u) { return IpcErrorCode::INVALID_TIMESTAMP; }
    return ((ok & (1u << 5u)) != 0u) ? IpcErrorCode::NONE : IpcErrorCode::INVALID_ENVELOPE;
} catch (...) { return IpcErrorCode::INVALID_ENVELOPE; }
}  // namespace detail
std::string SerializeEnvelope(const IpcEnvelope& env) {
    nlohmann::json j = {{"schema_version", env.schema_version.empty() ? kIpcSchemaV10 : env.schema_version}, {"type", env.type}, {"correlation_id", env.correlation_id}, {"ts_ms", env.ts_ms}, {"payload", env.payload}};
    struct JsonWiper { nlohmann::json& o; ~JsonWiper() noexcept { WipeJsonSecrets(o); } } jw{j}; return j.dump(-1, ' ', false, nlohmann::json::error_handler_t::replace);
}
IpcDispatcher::IpcDispatcher(jobs::MotionSimRunner& runner, jobs::JobManager& jobs, IpcWorkspaceConfig workspace,
                             dataplane::SessionEventLogger* logger, HmiSessionVerifierFn hmi_verifier)
    : runner_(runner), jobs_(jobs), workspace_(std::move(workspace)),
      catalog_(workspace_.packages_dir, workspace_.tools_dir.empty() ? (workspace_.jobs_dir / "tools") : workspace_.tools_dir),
      logger_(logger), hmi_verifier_(std::move(hmi_verifier)) {}
int64_t IpcDispatcher::NextMonotonicMs() noexcept {
    const uint64_t ns = (logger_ != nullptr) ? logger_->NowNs() : dataplane::DefaultMonotonicNowNs();
    return (last_ts_ms_ = std::max(last_ts_ms_, static_cast<int64_t>(ns / 1000000ULL)));
}
IpcEnvelope IpcDispatcher::MakeErrorEnvelope(const std::string& corr_id, IpcErrorCode code, const std::string& detail) {
    return {"ipc/1.0", "ERROR", corr_id, NextMonotonicMs(), {{"ok", false}, {"error_code", ToString(code)}, {"detail", detail}}};
}
bool IpcDispatcher::AuditUiEvent(const std::string& type, const std::string& corr_id, bool accepted, const std::string& detail) {
    if (logger_ == nullptr || !logger_->IsOpen()) return true;
    return logger_->LogUiEvent({0, "ipc_request", type.empty() ? "INVALID_REQUEST" : type, corr_id, accepted ? "ACCEPT" : "REJECT", detail}) == dataplane::LogStatus::OK;
}
std::string IpcDispatcher::RejectTransportError(IpcErrorCode code, const char* detail) {
    return AuditUiEvent("INVALID_REQUEST", "", false, detail) ? SerializeEnvelope(MakeErrorEnvelope("", code, detail))
                                                              : SerializeEnvelope(MakeErrorEnvelope("", IpcErrorCode::LOG_ERROR, "ui_event_log_failed"));
}
bool IpcDispatcher::CheckMastershipExpiry(bool* out_audit_ok) noexcept {
    return authority_.CheckAndExpireLease({&runner_, &jobs_, weld_, cell_ctx_, logger_, workspace_.tools_dir.empty() ? (workspace_.jobs_dir / "tools") : workspace_.tools_dir}, NextMonotonicMs(), out_audit_ok);
}
std::string IpcDispatcher::FinalizeDispatched(IpcEnvelope& req, bool exp_audit_ok) {
    struct SecretWiper { IpcEnvelope& e; ~SecretWiper() noexcept { detail::ScrubEnvelopeDeep(e); } };
    IpcErrorCode de = IpcErrorCode::NONE; const bool was_ext = (runner_.Mode() == jobs::OperationMode::EXT); const std::string prev_mid = (req.type == "SELECT_ROBOT_MODEL") ? active_model_id_ : std::string{};
    IpcEnvelope resp = DispatchEnvelope(req, de); SecretWiper resp_wiper{resp};
    const std::string rver = NegotiateSchemaV1Version(req.schema_version);
    SyncFaultLatchToJobs(runner_, jobs_);
    bool ok = (de == IpcErrorCode::NONE);
    if (ok && weld_ != nullptr && !weld_->OnPostCommandAccepted(req.type, req.payload, NextMonotonicMs())) {
        if (req.type == "SELECT_ROBOT_MODEL") { active_model_id_.clear(); } if (req.type == "ACQUIRE_CONTROL_MASTERSHIP") { authority_.RevokeUnpublishedLease(); } detail::ScrubEnvelopeDeep(resp); de = IpcErrorCode::LOG_ERROR; ok = false; resp = MakeErrorEnvelope(req.correlation_id, de, "weld_post_cmd_log_failed");
    }
    if (ok && cell_ctx_ != nullptr) { cell_ctx_->NotifyPostCommandAccepted(req.type); if ((was_ext && (req.type == "SET_OPERATION_MODE" || req.type == "SELECT_ROBOT_MODEL")) || (req.type == "SELECT_ROBOT_MODEL" && !prev_mid.empty() && prev_mid != active_model_id_)) cell_ctx_->NotifyPostCommandAccepted("AUT_EXT_RESET"); if (req.type == "FINISH_CALIBRATION" || req.type == "CALIBRATE_TCP_ORIENTATION_ABC") (void)catalog_.LoadToolsFromDisk(); }
    else if (ok && scan_ != nullptr) { scan_->OnPostCommandAccepted(req.type); if (req.type == "FINISH_CALIBRATION" || req.type == "CALIBRATE_TCP_ORIENTATION_ABC") (void)catalog_.LoadToolsFromDisk(); }
    if (ok && resp.type == "STATUS") AugmentStatusWithBackendIdentity(resp.payload, backend_desc_);
    resp.schema_version = rver;
    if (!AuditUiEvent(req.type, req.correlation_id, ok, ok ? "OK" : ToString(de))) {
        if (ok && req.type == "SELECT_ROBOT_MODEL") { active_model_id_.clear(); } if (ok && req.type == "ACQUIRE_CONTROL_MASTERSHIP") { authority_.RevokeUnpublishedLease(); } detail::ScrubEnvelopeDeep(resp); auto le = MakeErrorEnvelope(req.correlation_id, IpcErrorCode::LOG_ERROR, "ui_event_log_failed"); le.schema_version = rver; return SerializeEnvelope(le);
    }
    if (!exp_audit_ok) { detail::ScrubEnvelopeDeep(resp); auto le = MakeErrorEnvelope(req.correlation_id, IpcErrorCode::LOG_ERROR, "mastership_expiry_log_failed"); le.schema_version = rver; return SerializeEnvelope(le); }
    return SerializeEnvelope(resp);
}
IpcEnvelope IpcDispatcher::BuildStatusEnvelope(const std::string& cid) noexcept {
    if (emit_weld_pub_ && weld_ != nullptr) { emit_weld_pub_ = false; try { return weld_->BuildWeldStateEnvelope(cid, NextMonotonicMs()); } catch (...) {} }
    SyncFaultLatchToJobs(runner_, jobs_); const auto prog = jobs_.Progress();
    nlohmann::json pl = {{"ok", true}, {"configured", runner_.IsConfigured()}, {"is_homed", runner_.IsHomed()},
             {"speed_override", runner_.SpeedOverride()}, {"runner_state", jobs::ToString(runner_.State())},
             {"operation_mode", jobs::ToString(runner_.Mode())}, {"job_state", jobs::ToString(prog.state)}, {"job_id", prog.job_id},
             {"current_segment", prog.current_segment}, {"total_segments", prog.total_segments},
             {"recorded_waypoints", jobs_.RecordedWaypointCount()}, {"last_violation_code", runner_.LastViolationCode()}};
    if (cell_ctx_ != nullptr) cell_ctx_->AugmentStatusPayload(pl);
    AugmentStatusWithBackendIdentity(pl, backend_desc_);
    return {kIpcSchemaV10, "STATUS", cid, NextMonotonicMs(), std::move(pl)};
}
IpcEnvelope IpcDispatcher::BuildIoStateEnvelope(const std::string& cid) noexcept {
    const auto io = runner_.ReadIoState();
    return {"ipc/1.0", "IO_STATE", cid, NextMonotonicMs(), {{"ok", true}, {"configured", runner_.IsConfigured()}, {"is_homed", runner_.IsHomed()},
             {"estop_active", io.estop_active}, {"drive_fault_active", io.drive_fault_active}, {"drive_fault_pin_active", io.drive_fault_pin_active},
             {"drive_fault_latched", io.drive_fault_latched}, {"drive_running", io.drive_running}, {"status_flags", io.status_flags},
             {"last_feedback_seq", io.last_feedback_seq}, {"last_cmd_seq", io.last_cmd_seq}, {"last_feedback_ts_ns", io.last_feedback_ts_ns},
             {"safety_verdict", io.safety_verdict}, {"violation_code", io.violation_code}}};
}
IpcEnvelope IpcDispatcher::BuildHomingStateEnvelope(const std::string& cid) noexcept {
    return {"ipc/1.0", "HOMING_STATE", cid, NextMonotonicMs(), {{"ok", true}, {"is_homed", runner_.IsHomed()}, {"homing_active", runner_.State() == jobs::RunnerState::HOMING}, {"runner_state", jobs::ToString(runner_.State())}}};
}
void IpcDispatcher::ResetBroadcastTracking() noexcept { pub_homed_tracked_ = true; emit_weld_pub_ = false; last_pub_homed_ = runner_.IsHomed(); }
bool IpcDispatcher::ConsumeHomingStateChanged(jobs::RunnerState prev_runner) noexcept {
    const bool cur_homed = runner_.IsHomed();
    const bool cur_homing = (runner_.State() == jobs::RunnerState::HOMING);
    const bool prev_homing = (prev_runner == jobs::RunnerState::HOMING);
    const bool changed = (pub_homed_tracked_ && cur_homed != last_pub_homed_) || (cur_homing != prev_homing);
    last_pub_homed_ = cur_homed;
    pub_homed_tracked_ = true;
    return changed;
}
IpcEnvelope IpcDispatcher::BuildJobProgressEnvelope(const std::string& cid) noexcept {
    const auto p = jobs_.Progress();
    return {"ipc/1.0", "JOB_PROGRESS", cid, NextMonotonicMs(),
            {{"ok", true}, {"job_id", p.job_id}, {"state", jobs::ToString(p.state)}, {"current_segment", p.current_segment}, {"total_segments", p.total_segments}}};
}
IpcEnvelope IpcDispatcher::BuildSafetyEventEnvelope(uint16_t code, const std::string& cid) noexcept {
    const char* name = robotcore::safety::ToString(static_cast<robotcore::safety::ViolationCode>(code));
    const char* sev = (code == RT_V_ESTOP || code == RT_V_SERVO_FAULT) ? "CRITICAL" : "ERROR";
    return {"ipc/1.0", "SAFETY_EVENT", cid, NextMonotonicMs(),
            {{"severity", sev}, {"code", (name && name[0]) ? name : "UNKNOWN_VIOLATION"}, {"violation_code", code},
             {"action_taken", "HOLD"}, {"recovery_hint", "Verify physical safety state, clear fault source, then reset"}}};
}
IpcEnvelope IpcDispatcher::DispatchEnvelope(const IpcEnvelope& req, IpcErrorCode& out_err) {
    out_err = IpcErrorCode::NONE;
    const auto& p = req.payload;
    const auto& cid = req.correlation_id;
    auto fail = [&](IpcErrorCode c, const std::string& d) { out_err = c; return MakeErrorEnvelope(cid, c, d); };
    auto ok_env = [&](const char* t, nlohmann::json body) { body["ok"] = true; return IpcEnvelope{"ipc/1.0", t, cid, NextMonotonicMs(), std::move(body)}; };
    if (detail::IsSafetyOverrideVerb(req.type)) {
        return fail(IpcErrorCode::FORBIDDEN_SAFETY_OVERRIDE, "hardware_safety_owned");
    }
    { IpcEnvelope ar{}; if (authority_.PreCheckAndHandle(req, {&runner_, &jobs_, weld_, cell_ctx_, logger_, workspace_.tools_dir.empty() ? (workspace_.jobs_dir / "tools") : workspace_.tools_dir}, NextMonotonicMs(), ar, out_err)) return ar; }
    if (detail::IsTeachingRpc(req.type)) return fail(IpcErrorCode::UNSUPPORTED_COMMAND, req.type);
    if (cell_ctx_ != nullptr) { IpcEnvelope r{}; if (cell_ctx_->TryDispatchTwoPhase(req, active_model_id_, NextMonotonicMs(), r, out_err)) return r; }
    if (flywheel_ != nullptr) { IpcEnvelope r{}; if (flywheel_->TryInterceptCommand(req, active_model_id_, NextMonotonicMs(), r, out_err)) return r; }
    if (scan_ != nullptr) { IpcEnvelope r{}; if (scan_->TryInterceptCommand(req, active_model_id_, NextMonotonicMs(), r, out_err)) return r; }
    if (weld_ != nullptr) { IpcEnvelope r{}; if (weld_->TryInterceptCommand(req, active_model_id_, NextMonotonicMs(), r, out_err)) return r; }
    if (req.type == "PING") return ok_env("PONG", {{"status", "PONG"}});
    if (req.type == "HELLO") return ok_env("HELLO_ACK", BuildHelloAckPayload(req.schema_version, {&runner_, weld_, cell_ctx_, active_model_id_, backend_desc_, &authority_}));
    if (req.type == "GET_CONTROLLER_CAPABILITIES") return ok_env("CONTROLLER_CAPABILITIES", BuildControllerCapabilitiesPayload({&runner_, weld_, cell_ctx_, active_model_id_, backend_desc_, &authority_}));
    if (req.type == "GET_STATUS") return BuildStatusEnvelope(cid);
    if (req.type == "GET_IO_STATE") {
        return runner_.IsConfigured() ? BuildIoStateEnvelope(cid) : fail(IpcErrorCode::NOT_READY, "unconfigured");
    }
    if (req.type == "GET_ROBOT_CATALOG") {
        std::vector<planning::RobotCatalogEntry> models;
        if (const auto cs = catalog_.ScanRobotCatalog(models); cs != planning::CatalogStatus::OK) return fail(MapCatalogError(cs), planning::ToString(cs));
        nlohmann::json arr = nlohmann::json::array();
        for (const auto& m : models) {
            arr.push_back({{"model_id", m.model_id}, {"robot_name", m.robot_name}, {"num_joints", m.num_joints},
                           {"arm_dof", m.arm_dof}, {"num_external_axes", m.num_external_axes}, {"joint_kind_mask11", m.joint_kind_mask11},
                           {"has_jerk_limits", m.has_jerk_limits}, {"default_tcp_xyz_mm", m.default_tcp_xyz_mm}, {"default_tcp_rpy_rad", m.default_tcp_rpy_rad}});
        }
        return ok_env("ROBOT_CATALOG", {{"active_model_id", runner_.IsConfigured() ? active_model_id_ : ""}, {"models", std::move(arr)}});
    }
    if (req.type == "GET_TOOL_LIST") {
        std::vector<planning::ToolEntry> tools;
        if (const auto cs = catalog_.ListTools(tools); cs != planning::CatalogStatus::OK) return fail(MapCatalogError(cs), planning::ToString(cs));
        const bool act_valid = runner_.IsConfigured() && !active_model_id_.empty();
        const std::string act_tcp = act_valid ? jobs_.ActiveToolSnapshot().tcp_id : "";
        nlohmann::json arr = nlohmann::json::array();
        for (const auto& t : tools) {
            const bool compat = act_valid && planning::MatchesCertifiedSafetyTcp(t.tcp_xyz_mm, t.tcp_rpy_rad, runner_.Package().safety);
            arr.push_back({{"tcp_id", t.tcp_id}, {"frame_id", t.frame_id}, {"description", t.description}, {"tcp_xyz_mm", t.tcp_xyz_mm},
                           {"tcp_rpy_rad", t.tcp_rpy_rad}, {"is_active", compat && t.tcp_id == act_tcp}, {"compatible_with_active_robot", compat}});
        }
        return ok_env("TOOL_LIST", {{"revision", catalog_.Revision()}, {"active_tcp_id", act_tcp}, {"tools", std::move(arr)}});
    }
    if (req.type == "GET_JOINT_POSITIONS") {
        if (!runner_.IsConfigured() || active_model_id_.empty()) return fail(IpcErrorCode::NOT_READY, "unconfigured");
        const auto q11 = runner_.CurrentAllJointPositions();
        const auto& act_tool = jobs_.ActiveToolSnapshot();
        std::array<double, 3> tcp_xyz{}, tcp_rpy{};
        if (!planning::ComputeAuthoritativeTcpPose11(runner_.Package(), act_tool, q11, tcp_xyz, tcp_rpy)) return fail(IpcErrorCode::PREFLIGHT_FAILED, "fk_compute_failed");
        return ok_env("JOINT_POSITIONS", planning::BuildJointPositionsPayloadJson(runner_.Package(), act_tool, q11, runner_.CurrentAllJointVelocities(), tcp_xyz, tcp_rpy, jobs::ToString(runner_.State())));
    }
    if (req.type == "GET_ACTIVE_ROBOT") {
        return (runner_.IsConfigured() && !active_model_id_.empty())
                   ? ok_env("ACTIVE_ROBOT", planning::BuildActiveRobotPayloadJson(active_model_id_, runner_.Package(), jobs_.ActiveToolSnapshot()))
                   : fail(IpcErrorCode::NOT_READY, "unconfigured");
    }
    if (req.type == "ACKNOWLEDGE_SAFETY_FAULT") {
        const auto oc_it = p.find("operator_confirmed");
        if (oc_it == p.end() || !oc_it->is_boolean() || !oc_it->get<bool>()) {
            return fail(IpcErrorCode::INVALID_PAYLOAD, "operator_confirmation_required");
        }
        if (!runner_.IsConfigured()) return fail(IpcErrorCode::NOT_READY, "unconfigured");
        if (runner_.State() != jobs::RunnerState::FAULT_LATCHED) {
            return fail((runner_.State() == jobs::RunnerState::IDLE) ? IpcErrorCode::NOT_READY : IpcErrorCode::BUSY, "no_fault_latched");
        }
        SyncFaultLatchToJobs(runner_, jobs_);
        if (const auto ms = runner_.ResetFaultWhenHardwareSafe(); ms != jobs::MotionStatus::OK) {
            return fail(MapMotionError(ms), jobs::ToString(ms));
        }
        if (logger_ != nullptr && logger_->IsOpen() &&
            logger_->LogOperatorEvent({0, "safety_fault_acknowledged", "", "", "ack_fault", "", cid, -1, 0.0}) != dataplane::LogStatus::OK) {
            return fail(IpcErrorCode::LOG_ERROR, "operator_event_log_failed");
        }
        return ok_env("FAULT_ACKNOWLEDGED", {{"runner_state", jobs::ToString(runner_.State())},
                                             {"job_state", jobs::ToString(jobs_.State())},
                                             {"is_homed", runner_.IsHomed()}});
    }
    if (req.type == "SELECT_ROBOT_MODEL") {
        std::string model_id, tcp_id;
        if (!ReqStr(p, "model_id", model_id) || !IsSafeId(model_id) || !OptSafeId(p, "tcp_id", "welding_torch", tcp_id)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_model_or_tcp_id");
        if (IsActiveJob(jobs_.State()) || jobs_.RecordedWaypointCount() > 0u) return fail(IpcErrorCode::BUSY, "active_job_or_teach_buffer");
        const auto yaml_path = workspace_.packages_dir / (model_id + ".yaml");
        if (const auto pcs = catalog_.VerifyPersistedToolMatchesPackage(yaml_path, tcp_id); pcs != planning::CatalogStatus::OK) return fail(MapCatalogError(pcs), planning::ToString(pcs));
        const auto yaml_u8 = yaml_path.u8string();
        if (const auto ms = runner_.LoadRobotPackageFromFile(std::string(yaml_u8.begin(), yaml_u8.end())); ms != jobs::MotionStatus::OK) {
            if (runner_.State() == jobs::RunnerState::FAULT_LATCHED) active_model_id_.clear();
            return fail(MapMotionError(ms), jobs::ToString(ms));
        }
        const jobs::ToolFrameSnapshot tool{tcp_id, "base", runner_.Package().safety.tcp_xyz_mm, runner_.Package().safety.tcp_rpy_rad};
        if (const auto js = jobs_.SetActiveToolSnapshot(tool); js != jobs::JobStatus::OK) { active_model_id_.clear(); return fail(MapJobError(js), jobs::ToString(js)); }
        catalog_.SyncCertifiedDefaultTool(tool);
        active_model_id_ = model_id;
        return ok_env("SELECT_ROBOT_MODEL_ACK", {{"model_id", model_id}, {"robot_name", runner_.Package().kinematics.name}, {"tcp_id", tcp_id}});
    }
    if (runner_.IsConfigured() && runner_.State() == jobs::RunnerState::IDLE &&
        req.type != "JOG_STOP" && req.type != "STOP_JOB" && req.type != "STOP_HOMING") {
        if (const auto hw = runner_.StepCycle(); hw != jobs::MotionStatus::OK) { SyncFaultLatchToJobs(runner_, jobs_); return fail(MapMotionError(hw), jobs::ToString(hw)); }
    }
    if (req.type == "UPSERT_TOOL") {
        if (runner_.State() == jobs::RunnerState::FAULT_LATCHED) return fail(IpcErrorCode::FAULT_LATCHED, "FAULT_LATCHED");
        if ((runner_.IsConfigured() && runner_.State() != jobs::RunnerState::IDLE) ||
            IsActiveJob(jobs_.State()) || jobs_.RecordedWaypointCount() > 0u) return fail(IpcErrorCode::BUSY, "active_motion_or_job");
        planning::ToolEntry te{};
        if (!ReqStr(p, "tcp_id", te.tcp_id) || !IsSafeId(te.tcp_id) || !ReqArr3(p, "tcp_xyz_mm", te.tcp_xyz_mm) || !ReqArr3(p, "tcp_rpy_rad", te.tcp_rpy_rad)) {
            return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_tool_args");
        }
        if (p.contains("frame_id") && !ReqStr(p, "frame_id", te.frame_id)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_frame_id");
        if (p.contains("description") && (!ReqStr(p, "description", te.description) || te.description.size() > 256u)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_description");
        if (runner_.IsConfigured() && te.tcp_id == jobs_.ActiveToolSnapshot().tcp_id &&
            !planning::MatchesCertifiedSafetyTcp(te.tcp_xyz_mm, te.tcp_rpy_rad, runner_.Package().safety)) return fail(IpcErrorCode::PREFLIGHT_FAILED, "active_tool_safety_tcp_mismatch");
        if (const auto cs = catalog_.UpsertTool(te); cs != planning::CatalogStatus::OK) return fail(MapCatalogError(cs), planning::ToString(cs));
        if (logger_ != nullptr && logger_->IsOpen() && logger_->LogOperatorEvent({0, "tool_catalog_updated", "", "", "upsert_tool", te.tcp_id, cid, -1, 0.0}) != dataplane::LogStatus::OK) {
            return fail(IpcErrorCode::LOG_ERROR, "operator_event_log_failed");
        }
        return ok_env("TOOL_SAVED", {{"tcp_id", te.tcp_id}, {"revision", catalog_.Revision()}});
    }
    if (req.type == "SELECT_ACTIVE_TOOL") {
        std::string tcp_id;
        if (!ReqStr(p, "tcp_id", tcp_id) || !IsSafeId(tcp_id)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_tcp_id");
        if (!runner_.IsConfigured() || active_model_id_.empty()) return fail(IpcErrorCode::NOT_READY, "unconfigured");
        if (runner_.State() == jobs::RunnerState::FAULT_LATCHED) return fail(IpcErrorCode::FAULT_LATCHED, "FAULT_LATCHED");
        if (runner_.State() != jobs::RunnerState::IDLE || IsActiveJob(jobs_.State()) || jobs_.RecordedWaypointCount() > 0u) return fail(IpcErrorCode::BUSY, "active_motion_or_job");
        planning::ToolEntry te{};
        if (const auto cs = catalog_.FindTool(tcp_id, te); cs != planning::CatalogStatus::OK) return fail(MapCatalogError(cs), planning::ToString(cs));
        if (const auto js = jobs_.SetActiveToolSnapshot({te.tcp_id, te.frame_id, te.tcp_xyz_mm, te.tcp_rpy_rad}); js != jobs::JobStatus::OK) return fail(MapJobError(js), jobs::ToString(js));
        if (logger_ != nullptr && logger_->IsOpen() && logger_->LogOperatorEvent({0, "active_tool_selected", "", "", "select_tool", te.tcp_id, cid, -1, 0.0}) != dataplane::LogStatus::OK) {
            return fail(IpcErrorCode::LOG_ERROR, "operator_event_log_failed");
        }
        return ok_env("ACTIVE_TOOL_SELECTED", {{"tcp_id", te.tcp_id}, {"frame_id", te.frame_id}, {"tcp_xyz_mm", te.tcp_xyz_mm},
                                               {"tcp_rpy_rad", te.tcp_rpy_rad}, {"job_state", jobs::ToString(jobs_.State())}});
    }
    if (req.type == "SET_SPEED_OVERRIDE") {
        double ovr = 1.0;
        if (!ReqFinite(p, "override_pct", ovr) || ovr < 0.0 || ovr > 1.0) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_override_pct");
        if (ovr == 0.0) ovr = 0.0;
        if (const auto ms = runner_.SetSpeedOverride(ovr, cid); ms != jobs::MotionStatus::OK) return fail(MapMotionError(ms), jobs::ToString(ms));
        return ok_env("SPEED_OVERRIDE_ACK", {{"override_pct", runner_.SpeedOverride()}});
    }
    if (req.type == "START_HOMING") {
        double scale = jobs::MotionSimRunner::kManualT1MaxScale;
        if (p.contains("speed_scale") && (!ReqFinite(p, "speed_scale", scale) || scale <= 0.0 || scale > 1.0)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_homing_speed_scale");
        if (IsActiveJob(jobs_.State())) return fail(IpcErrorCode::BUSY, "job_active");
        if (const auto ms = runner_.StartHoming(scale, cid); ms != jobs::MotionStatus::OK) return fail(MapMotionError(ms), jobs::ToString(ms));
        return BuildHomingStateEnvelope(cid);
    }
    if (req.type == "STOP_HOMING") {
        if (!runner_.IsConfigured()) return fail(IpcErrorCode::NOT_READY, "unconfigured");
        if (runner_.State() == jobs::RunnerState::FAULT_LATCHED) return fail(IpcErrorCode::FAULT_LATCHED, "FAULT_LATCHED");
        if (IsActiveJob(jobs_.State()) || runner_.State() == jobs::RunnerState::JOGGING || runner_.State() == jobs::RunnerState::TRAJECTORY_ACTIVE) {
            return fail(IpcErrorCode::BUSY, "not_homing");
        }
        if (runner_.State() == jobs::RunnerState::HOMING) {
            if (const auto ms = runner_.RequestHoldStop("ipc_stop_homing"); ms != jobs::MotionStatus::OK) return fail(MapMotionError(ms), jobs::ToString(ms));
        }
        return BuildHomingStateEnvelope(cid);
    }
    if (req.type == "SET_OPERATION_MODE") {
        std::string m_str;
        if (!ReqStr(p, "mode", m_str)) return fail(IpcErrorCode::INVALID_PAYLOAD, "missing_mode");
        if (IsActiveJob(jobs_.State())) return fail(IpcErrorCode::BUSY, "job_active");
        jobs::OperationMode m = jobs::OperationMode::MANUAL_T1;
        if (m_str == "MANUAL_T1" || m_str == "T1") m = jobs::OperationMode::MANUAL_T1;
        else if (m_str == "AUTO" || m_str == "AUT") m = jobs::OperationMode::AUTO;
        else if (m_str == "MANUAL_T2" || m_str == "T2") m = jobs::OperationMode::MANUAL_T2;
        else if (m_str == "EXT" || m_str == "AUT_EXT") m = jobs::OperationMode::EXT;
        else return fail(IpcErrorCode::INVALID_PAYLOAD, "unknown_mode");
        if (const auto ms = runner_.SetOperationMode(m); ms != jobs::MotionStatus::OK) return fail(MapMotionError(ms), jobs::ToString(ms));
        return ok_env("OPERATION_MODE_CHANGED", {{"operation_mode", jobs::ToString(runner_.Mode())}});
    }
    if (req.type == "JOG_JOINT") {
        const int max_j = runner_.IsConfigured() ? std::max(0, runner_.Package().safety.num_joints - 1) : 5;
        int joint_idx = -1; double delta = 0.0, scale = 0.25;
        if (!ReqIntRange(p, "joint_idx", 0, max_j, joint_idx) || !ReqFinite(p, "delta_rad", delta) ||
            !ParseJogScale(p, runner_.IsConfigured() ? runner_.T1LimitsN().qd_max_rad_s[static_cast<std::size_t>(joint_idx)] : 1.0, scale)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_jog_joint_args");
        if (IsActiveJob(jobs_.State())) return fail(IpcErrorCode::BUSY, "job_active");
        if (runner_.IsConfigured() && runner_.State() == jobs::RunnerState::IDLE) {
            auto q_goal = runner_.CurrentAllJointPositions(), q_mid = q_goal;
            q_goal[static_cast<std::size_t>(joint_idx)] += delta; q_mid[static_cast<std::size_t>(joint_idx)] += 0.5 * delta;
            if (!planning::VerifyPoseShield11Pkg(runner_.Package(), q_mid) || !planning::VerifyPoseShield11Pkg(runner_.Package(), q_goal)) return fail(IpcErrorCode::PREFLIGHT_FAILED, "jog_shield_rejected");
        }
        if (const auto ms = runner_.StartJogJoint(joint_idx, delta, scale, cid); ms != jobs::MotionStatus::OK) return fail(MapMotionError(ms), jobs::ToString(ms));
        return ok_env("JOG_JOINT_ACK", {{"joint_idx", joint_idx}, {"applied_delta_rad", delta}, {"safety_verdict", "ACCEPT"}});
    }
    if (req.type == "JOG_CARTESIAN") {
        double dx = 0.0, dy = 0.0, dz = 0.0, scale = 0.25;
        if (!ReqFinite(p, "dx_mm", dx) || !ReqFinite(p, "dy_mm", dy) || !ReqFinite(p, "dz_mm", dz) ||
            !ParseJogScale(p, runner_.IsConfigured() ? runner_.T1LimitsN().qd_max_rad_s[0] : 1.0, scale)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_jog_cartesian_args");
        if (IsActiveJob(jobs_.State())) return fail(IpcErrorCode::BUSY, "job_active");
        if (const auto ms = runner_.StartJogCartesian(dx, dy, dz, scale, cid); ms != jobs::MotionStatus::OK) return fail(MapMotionError(ms), jobs::ToString(ms));
        return ok_env("JOG_CARTESIAN_ACK", {{"dx_mm", dx}, {"dy_mm", dy}, {"dz_mm", dz}, {"safety_verdict", "ACCEPT"}});
    }
    if (req.type == "JOG_KEEPALIVE") {
        bool held = true; if (!OptBool(p, "deadman_held", true, held)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_deadman_held");
        if (!jobs::IsManualMode(runner_.Mode())) return fail(IpcErrorCode::MODE_FORBIDDEN, "not_manual_mode");
        if (runner_.Mode() == jobs::OperationMode::MANUAL_T2) runner_.SetDeadmanHeld(held);
        const auto ms = held ? runner_.RefreshJogKeepalive() : runner_.RequestHoldStop(runner_.Mode() == jobs::OperationMode::MANUAL_T2 ? "t2_deadman_released" : "deadman_released");
        return (ms != jobs::MotionStatus::OK) ? fail(MapMotionError(ms), jobs::ToString(ms)) : ok_env("JOG_KEEPALIVE_ACK", {{"deadman_held", held}});
    }
    if (req.type == "JOG_STOP") {
        if (IsActiveJob(jobs_.State())) { if (const auto js = jobs_.StopJob(cid); js != jobs::JobStatus::OK) return fail(MapJobError(js), jobs::ToString(js)); }
        else if (const auto ms = runner_.RequestHoldStop("ipc_jog_stop"); ms != jobs::MotionStatus::OK) return fail(MapMotionError(ms), jobs::ToString(ms));
        return ok_env("JOG_STOP_ACK", {{"runner_state", jobs::ToString(runner_.State())}});
    }
    if (req.type == "RECORD_WAYPOINT") {
        std::string kind_s; double scale = 0.25;
        if (!ReqStr(p, "kind", kind_s) || (p.contains("speed_scale") && (!ReqFinite(p, "speed_scale", scale) || scale <= 0.0 || scale > 1.0))) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_waypoint_args");
        if (kind_s != "JOINT" && kind_s != "CARTESIAN") return fail(IpcErrorCode::INVALID_PAYLOAD, "unknown_waypoint_kind");
        if (const auto js = jobs_.RecordCurrentWaypoint((kind_s == "JOINT") ? jobs::WaypointKind::JOINT : jobs::WaypointKind::CARTESIAN, scale, cid); js != jobs::JobStatus::OK) return fail(MapJobError(js), jobs::ToString(js));
        return ok_env("WAYPOINT_RECORDED", {{"recorded_waypoints", jobs_.RecordedWaypointCount()}});
    }
    if (req.type == "SAVE_TEACH_PATH") {
        std::string job_id; bool clear_after = false;
        if (!ReqStr(p, "job_id", job_id) || !IsSafeId(job_id) || !OptBool(p, "clear_after_save", false, clear_after)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_save_teach_args");
        if (const auto js = jobs_.SaveRecordedTeachJob(job_id, workspace_.jobs_dir / (job_id + ".json")); js != jobs::JobStatus::OK) return fail(MapJobError(js), jobs::ToString(js));
        if (clear_after) jobs_.ClearRecordedWaypoints();
        return ok_env("TEACH_PATH_SAVED", {{"job_id", job_id}});
    }
    if (req.type == "LOAD_JOB") {
        std::string job_id;
        if (!ReqStr(p, "job_id", job_id) || !IsSafeId(job_id)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_job_id");
        if (const auto js = jobs_.LoadAndPreflightJobFromFile(workspace_.jobs_dir / (job_id + ".json"), cid); js != jobs::JobStatus::OK) return fail(MapJobError(js), jobs::ToString(js));
        return ok_env("JOB_LOADED", {{"job_id", job_id}, {"total_segments", jobs_.Progress().total_segments}});
    }
    if (req.type == "START_JOB") {
        bool dry_run = false;
        if (!OptBool(p, "allow_t1_dry_run", false, dry_run)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_allow_t1_dry_run");
        if (const auto js = jobs_.StartJob(dry_run, cid); js != jobs::JobStatus::OK) return fail(MapJobError(js), jobs::ToString(js));
        return ok_env("JOB_STARTED", {{"job_id", jobs_.Progress().job_id}});
    }
    if (req.type == "PAUSE_JOB" || req.type == "RESUME_JOB" || req.type == "STOP_JOB") {
        const auto js = (req.type == "PAUSE_JOB") ? jobs_.PauseJob(cid) : (req.type == "RESUME_JOB" ? jobs_.ResumeJob(cid) : jobs_.StopJob(cid));
        if (js != jobs::JobStatus::OK) return fail(MapJobError(js), jobs::ToString(js));
        return ok_env((req.type == "PAUSE_JOB") ? "JOB_PAUSED" : (req.type == "RESUME_JOB" ? "JOB_RESUMED" : "JOB_STOPPED"), {{"job_state", jobs::ToString(jobs_.State())}});
    }
    return fail(IpcErrorCode::UNSUPPORTED_COMMAND, req.type);
}
}  // namespace robotcontroller::ipc

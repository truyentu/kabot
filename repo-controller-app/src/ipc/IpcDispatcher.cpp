#include "robotcontroller/ipc/IpcEnvelope.hpp"
#include "robotcontroller/exec/HybridBurstOrchestrator.hpp"
#include "robotcontroller/ipc/CellSharedContext.hpp"
#include "robotcontroller/ipc/FlywheelIpcCoordinator.hpp"
#include "robotcontroller/ipc/PositionerRtcpCoordinator.hpp"
#include "robotcontroller/ipc/ScanToWeldCoordinator.hpp"
#include "robotcontroller/ipc/StageTransactionStore.hpp"
#include "robotcontroller/ipc/WeldWorkflowCoordinator.hpp"
#include "robotcontroller/planning/NdofCellSupport.hpp"
#include "robotcontroller/planning/TeachingArtifactHasher.hpp"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <vector>

namespace robotcontroller::planning { std::string ComputeSha256Hex(const void* data, std::size_t size); }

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
bool IsCellCalibOrConfigMutationCmd(const std::string& t) noexcept {
    return t == "FINISH_CALIBRATION" || t == "CALIBRATE_TCP_ORIENTATION_ABC" || t == "PUBLISH_CALIBRATION_SET" ||
           t == "CALIBRATE_HAND_EYE" || t == "FINISH_POSITIONER_CALIB" || t == "CALIBRATE_EXTERNAL_ROOT_4PIN" ||
           t == "CONFIGURE_WORKSPACE_ZONES" || t == "CONFIGURE_TOOL_PAYLOAD" || t == "FINISH_BASE_CALIBRATION" ||
           t == "UPSERT_FRAME" || t == "REVIEW_WORKPIECE_POSE";
}
uint64_t CurrentToolRev(const planning::ToolCatalogRegistry& cat, CellSharedContext* ctx, ScanToWeldCoordinator* scan) noexcept {
    uint64_t r = cat.Revision();
    if (ctx != nullptr) r = std::max(r, ctx->tool_reg.Revision());
    if (scan != nullptr) r = std::max(r, scan->ToolReg().Revision());
    return r;
}
uint64_t CurrentFrameRev(CellSharedContext* ctx, ScanToWeldCoordinator* scan) noexcept {
    uint64_t r = 0ULL;
    if (ctx != nullptr) r = std::max(r, ctx->frame_reg.Revision());
    if (scan != nullptr) r = std::max(r, scan->FrameReg().Revision());
    return r;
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
bool OptU53(const nlohmann::json& j, const char* k, uint64_t& out) {
    const auto it = j.find(k); if (it == j.end()) return (out = 0ULL, true);
    if (!it->is_number_integer()) return false;
    if (it->is_number_unsigned()) return (out = it->get<uint64_t>()) <= 9007199254740991ULL;
    const int64_t v = it->get<int64_t>(); return v >= 0 && static_cast<uint64_t>(v) <= 9007199254740991ULL && (out = static_cast<uint64_t>(v), true);
}
bool IsHex64Str(const std::string& s) noexcept {
    if (s.size() != 64u) return false;
    for (unsigned char c : s) if (!((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f'))) return false;
    return true;
}
std::string ComputeActiveBindingKey(bool cfgd, const std::string& active_model_id) {
    const std::string z64(64u, '0');
    const std::string ser_pre = "sim-serial:" + active_model_id;
    const std::string serial_sha = cfgd ? planning::ComputeSha256Hex(ser_pre.data(), ser_pre.size()) : z64;
    const std::string bkey = planning::ComputeInstanceBindingKeySha256("robot_0", serial_sha, 1ULL);
    return bkey.size() == 64u ? bkey : z64;
}
CellBindingTokens MakeCellBindingTokens(jobs::MotionSimRunner& runner, jobs::JobManager& jobs, planning::ToolCatalogRegistry& catalog,
                                        const planning::CalibrationSetRegistry& calib_set, CellSharedContext* cell_ctx,
                                        ScanToWeldCoordinator* scan, const ControlAuthorityManager& authority,
                                        const std::string& boot_id, uint64_t tel_epoch, uint64_t rcfg_rev, uint64_t cell_rev,
                                        const std::string& active_model_id, const std::string& cell_ctx_sha) noexcept {
    CellBindingTokens t{};
    try {
        const bool cfgd = runner.IsConfigured() && !active_model_id.empty();
        const std::string z64(64u, '0');
        const uint64_t trev = CurrentToolRev(catalog, cell_ctx, scan), frev = CurrentFrameRev(cell_ctx, scan);
        t.controller_boot_id = boot_id; t.telemetry_epoch = tel_epoch;
        t.robot_config_revision = rcfg_rev; t.cell_revision = cell_rev;
        t.cell_context_sha256 = cell_ctx_sha;
        const std::string cell_pre = "cell_default:" + (cfgd ? active_model_id : std::string("unconfigured")) + ":" + std::to_string(cell_rev);
        t.cell_digest = planning::ComputeSha256Hex(cell_pre.data(), cell_pre.size());
        t.binding_key_sha256 = ComputeActiveBindingKey(cfgd, active_model_id);
        t.active_model_id = cfgd ? active_model_id : "unconfigured";
        if (cfgd) {
            const auto& rname = runner.Package().kinematics.name;
            t.robot_model_digest = planning::ComputeSha256Hex(rname.data(), rname.size());
            const std::string pkg_pre = active_model_id + ":" + rname + ":" + std::to_string(runner.Package().safety.num_joints);
            t.robot_package_digest = planning::ComputeSha256Hex(pkg_pre.data(), pkg_pre.size());
            t.active_tcp_id = jobs.ActiveToolSnapshot().tcp_id;
        }
        t.tool_catalog_revision = trev; t.frame_revision = frev;
        t.setup_revision = std::max<uint64_t>(1ULL, rcfg_rev);
        const std::string live_tc_sha = catalog.ContentSha256();
        t.tool_catalog_sha256 = (live_tc_sha.size() == 64u) ? live_tc_sha : z64;
        planning::CalibrationSetHead chead{};
        if (calib_set.LoadHead(t.binding_key_sha256, chead) == planning::CalibrationPublishStatus::OK && chead.content_sha256.size() == 64u) {
            t.calibration_revision = chead.revision;
            t.calibration_digest = chead.content_sha256;
        } else {
            t.calibration_revision = 0ULL;
            t.calibration_digest = z64;
        }
        t.runner_state = jobs::ToString(runner.State());
        const auto as = authority.Snapshot();
        t.mastership_active = as.mastership_active;
        t.mastership_client_kind = as.mastership_active ? as.client_kind : std::string{};
    } catch (...) {}
    return t;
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
      calib_set_(workspace_.tools_dir.empty() ? (workspace_.jobs_dir / "tools") : workspace_.tools_dir),
      logger_(logger), hmi_verifier_(std::move(hmi_verifier)) {
    std::string boot_hex;
    if (ControlAuthorityManager::GenerateCsprngTokenHex32(boot_hex) && boot_hex.size() == 32u) {
        controller_boot_id_ = "boot-" + boot_hex;
    } else {
        controller_boot_id_ = "boot-00000000000000000000000000000001";
    }
    backend_desc_.controller_boot_id = controller_boot_id_;
    try { (void)catalog_.LoadToolsFromDisk(); } catch (...) {}
    last_tool_rev_ = catalog_.Revision();
}
void IpcDispatcher::SetScanCoordinator(ScanToWeldCoordinator* scan) noexcept {
    scan_ = scan; cell_ctx_dirty_ = true;
    try {
        (void)catalog_.LoadToolsFromDisk();
        if (scan != nullptr) { (void)scan->ToolReg().LoadToolsFromDisk(); (void)scan->FrameReg().LoadFromDisk(); }
    } catch (...) {}
    last_tool_rev_ = CurrentToolRev(catalog_, cell_ctx_, scan_);
    last_frame_rev_ = CurrentFrameRev(cell_ctx_, scan_);
}
void IpcDispatcher::SetCellContext(CellSharedContext* ctx) noexcept {
    cell_ctx_ = ctx; cell_ctx_dirty_ = true;
    try {
        (void)catalog_.LoadToolsFromDisk();
        if (ctx != nullptr) { (void)ctx->tool_reg.LoadToolsFromDisk(); (void)ctx->frame_reg.LoadFromDisk(); }
    } catch (...) {}
    last_tool_rev_ = CurrentToolRev(catalog_, cell_ctx_, scan_);
    last_frame_rev_ = CurrentFrameRev(cell_ctx_, scan_);
}
void IpcDispatcher::SetBackendDescriptor(BackendDescriptor desc) noexcept {
    try {
        backend_desc_ = NormalizeBackendDescriptor(desc);
        if (!backend_desc_.controller_boot_id.empty()) {
            controller_boot_id_ = backend_desc_.controller_boot_id;
        } else {
            backend_desc_.controller_boot_id = controller_boot_id_;
        }
        if (weld_ != nullptr) weld_->BindBootIdentity(controller_boot_id_);
    } catch (...) {}
}
uint64_t IpcDispatcher::NowMonotonicNs() const noexcept {
    const uint64_t raw = (logger_ != nullptr) ? logger_->NowNs() : dataplane::DefaultMonotonicNowNs();
    const uint64_t max_i64 = static_cast<uint64_t>(std::numeric_limits<int64_t>::max());
    return std::max<uint64_t>(1ULL, std::min<uint64_t>(raw, max_i64));
}
void IpcDispatcher::BumpTelemetryAndCellRevision(bool bump_robot_cfg) noexcept {
    ++telemetry_epoch_;
    ++cell_rev_;
    if (bump_robot_cfg) ++robot_config_rev_;
    cell_ctx_dirty_ = true;
}
std::string IpcDispatcher::ComputeCellContextSha256() const noexcept {
    try {
        const bool cfgd = runner_.IsConfigured() && !active_model_id_.empty();
        const uint64_t tool_rev = CurrentToolRev(catalog_, cell_ctx_, scan_);
        const uint64_t frame_rev = CurrentFrameRev(cell_ctx_, scan_);
        if (!cell_ctx_dirty_ && cached_cell_ctx_sha256_.size() == 64u &&
            cached_cfgd_ == cfgd && cached_tool_rev_ == tool_rev && cached_frame_rev_ == frame_rev) {
            return cached_cell_ctx_sha256_;
        }
        planning::CalibrationSetHead chead{};
        const std::string bkey = ComputeActiveBindingKey(cfgd, active_model_id_);
        const bool chead_ok = (calib_set_.LoadHead(bkey, chead) == planning::CalibrationPublishStatus::OK && chead.content_sha256.size() == 64u);
        const uint64_t calib_rev = chead_ok ? chead.revision : 0ULL;
        const auto& tool = jobs_.ActiveToolSnapshot();
        auto clean_d = [](double v) noexcept { return (std::isfinite(v) && v != 0.0) ? v : 0.0; };
        const nlohmann::json preimage = {
            {"domain", "robotcontroller.cell-context/1"},
            {"configured", cfgd},
            {"active_model_id", cfgd ? active_model_id_ : std::string{}},
            {"robot_name", cfgd ? runner_.Package().kinematics.name : std::string{}},
            {"robot_config_revision", robot_config_rev_},
            {"cell_revision", cell_rev_},
            {"active_tcp_id", cfgd ? tool.tcp_id : std::string{}},
            {"tcp_xyz_mm", cfgd ? nlohmann::json{clean_d(tool.tcp_xyz_mm[0]), clean_d(tool.tcp_xyz_mm[1]), clean_d(tool.tcp_xyz_mm[2])}
                                : nlohmann::json{0.0, 0.0, 0.0}},
            {"tcp_rpy_rad", cfgd ? nlohmann::json{clean_d(tool.tcp_rpy_rad[0]), clean_d(tool.tcp_rpy_rad[1]), clean_d(tool.tcp_rpy_rad[2])}
                                 : nlohmann::json{0.0, 0.0, 0.0}},
            {"tool_catalog_revision", tool_rev},
            {"frame_catalog_revision", frame_rev},
            {"calibration_revision", calib_rev},
            {"calibration_digest", chead_ok ? chead.content_sha256 : std::string(64u, '0')}
        };
        std::string canon, sha;
        if (planning::CanonicalizeTeachingJsonStrict(preimage.dump(-1, ' ', false, nlohmann::json::error_handler_t::replace), canon, &sha) ==
                planning::TeachingHashStatus::OK &&
            sha.size() == 64u) {
            cached_cell_ctx_sha256_ = sha;
            cached_cfgd_ = cfgd; cached_tool_rev_ = tool_rev; cached_frame_rev_ = frame_rev; cached_calib_rev_ = calib_rev;
            cell_ctx_dirty_ = !chead_ok;
            return sha;
        }
    } catch (...) {}
    return std::string(64u, '0');
}
bool IpcDispatcher::StampTelemetryPayload(nlohmann::json& pl, uint64_t topic_seq, uint64_t sample_ts_ns) const noexcept {
    try {
        if (!pl.is_object()) return false;
        const std::string ctx_sha = ComputeCellContextSha256();
        if (ctx_sha.size() != 64u) return false;
        const uint64_t clamped_ts = std::min<uint64_t>(
            std::max<uint64_t>(1ULL, sample_ts_ns), static_cast<uint64_t>(std::numeric_limits<int64_t>::max()));
        pl["controller_boot_id"] = controller_boot_id_;
        pl["telemetry_epoch"] = telemetry_epoch_;
        pl["epoch"] = telemetry_epoch_;
        pl["topic_sequence"] = topic_seq;
        pl["seq"] = topic_seq;
        pl["sample_timestamp_ns"] = static_cast<int64_t>(clamped_ts);
        pl["robot_config_revision"] = robot_config_rev_;
        pl["cell_revision"] = cell_rev_;
        pl["cell_context_sha256"] = ctx_sha;
        return true;
    } catch (...) {
        return false;
    }
}
IpcEnvelope IpcDispatcher::BuildWeldStatePubEnvelope(const std::string& cid) noexcept {
    if (weld_ != nullptr) {
        try {
            IpcEnvelope env = weld_->BuildWeldStateEnvelope(cid, NextMonotonicMs());
            env.payload["producer_epoch"] = telemetry_epoch_;
            return env;
        } catch (...) {}
    }
    return BuildStatusEnvelope(cid);
}
int64_t IpcDispatcher::NextMonotonicMs() noexcept {
    const uint64_t ns = NowMonotonicNs();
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
    return authority_.CheckAndExpireLease({&runner_, &jobs_, weld_, cell_ctx_, logger_, workspace_.tools_dir.empty() ? (workspace_.jobs_dir / "tools") : workspace_.tools_dir, IsPositiveLocalSilBackend(backend_desc_)}, NextMonotonicMs(), out_audit_ok);
}
std::string IpcDispatcher::FinalizeDispatched(IpcEnvelope& req, bool exp_audit_ok) {
    struct SecretWiper { IpcEnvelope& e; ~SecretWiper() noexcept { detail::ScrubEnvelopeDeep(e); } };
    IpcErrorCode de = IpcErrorCode::NONE; const bool was_ext = (runner_.Mode() == jobs::OperationMode::EXT); const std::string prev_mid = (req.type == "SELECT_ROBOT_MODEL") ? active_model_id_ : std::string{};
    IpcEnvelope resp = DispatchEnvelope(req, de); SecretWiper resp_wiper{resp};
    const std::string rver = NegotiateSchemaV1Version(req.schema_version);
    SyncFaultLatchToJobs(runner_, jobs_);
    bool ok = (de == IpcErrorCode::NONE);
    const std::string rcpt_st = (ok && resp.type == "WELD_JOB_IMPORTED" && resp.payload.is_object()) ? resp.payload.value("receipt_status", std::string{}) : std::string{};
    const bool committed_tx_stage = (weld_ != nullptr && resp.payload.is_object() && resp.payload.contains("stage_receipt_id") &&
                                    (rcpt_st == "COMMITTED" || rcpt_st == "COMMITTED_AUDIT_DEGRADED")) ||
                                    (ok && resp.payload.is_object() && (resp.type == "CALIBRATION_SET_PUBLISHED" || (resp.type == "TOOL_SAVED" && resp.payload.contains("idempotent_replay"))));
    auto degrade_tx_once = [&](const char* rsn) {
        if (resp.type == "CALIBRATION_SET_PUBLISHED" || resp.type == "TOOL_SAVED") {
            resp.payload["audit_degraded"] = true;
            if (!resp.payload.contains("audit_detail")) resp.payload["audit_detail"] = rsn;
            return;
        }
        if (resp.payload.value("receipt_status", std::string{}) == "COMMITTED") {
            weld_->StageStore().MarkReceiptAuditDegraded(resp.payload.value("stage_receipt_id", std::string{}), rsn, resp.payload);
        }
    };
    const bool is_idem_replay = ok && resp.payload.is_object() && resp.payload.value("idempotent_replay", false);
    if (ok && !is_idem_replay && weld_ != nullptr && !weld_->OnPostCommandAccepted(req.type, req.payload, NextMonotonicMs())) {
        if (committed_tx_stage) {
            degrade_tx_once("weld_post_cmd_log_failed");
        } else {
            if (req.type == "SELECT_ROBOT_MODEL") { active_model_id_.clear(); cell_ctx_dirty_ = true; }
            if (req.type == "ACQUIRE_CONTROL_MASTERSHIP") { authority_.RevokeUnpublishedLease(); }
            detail::ScrubEnvelopeDeep(resp); de = IpcErrorCode::LOG_ERROR; ok = false; resp = MakeErrorEnvelope(req.correlation_id, de, "weld_post_cmd_log_failed");
        }
    }
    if (ok && !is_idem_replay && cell_ctx_ != nullptr) { cell_ctx_->NotifyPostCommandAccepted(req.type); if ((was_ext && (req.type == "SET_OPERATION_MODE" || req.type == "SELECT_ROBOT_MODEL")) || (req.type == "SELECT_ROBOT_MODEL" && !prev_mid.empty() && prev_mid != active_model_id_)) cell_ctx_->NotifyPostCommandAccepted("AUT_EXT_RESET"); }
    else if (ok && !is_idem_replay && scan_ != nullptr) { scan_->OnPostCommandAccepted(req.type); }
    if (ok && !is_idem_replay && (cell_ctx_ != nullptr || scan_ != nullptr)) {
        const uint64_t cur_trev = CurrentToolRev(catalog_, cell_ctx_, scan_), cur_frev = CurrentFrameRev(cell_ctx_, scan_);
        const bool already_bumped = (req.type == "SELECT_ROBOT_MODEL" || req.type == "UPSERT_TOOL" || req.type == "SELECT_ACTIVE_TOOL" || req.type == "PUBLISH_CALIBRATION_SET");
        if (!already_bumped && (cur_trev != last_tool_rev_ || cur_frev != last_frame_rev_ || IsCellCalibOrConfigMutationCmd(req.type))) {
            try { (void)catalog_.LoadToolsFromDisk(); if (cell_ctx_ != nullptr) (void)cell_ctx_->tool_reg.LoadToolsFromDisk(); if (scan_ != nullptr) (void)scan_->ToolReg().LoadToolsFromDisk(); } catch (...) {}
            last_tool_rev_ = CurrentToolRev(catalog_, cell_ctx_, scan_); last_frame_rev_ = CurrentFrameRev(cell_ctx_, scan_);
            BumpTelemetryAndCellRevision(false);
            if (weld_ != nullptr) weld_->InvalidateTransactionalStage(req.type.c_str());
        } else { last_tool_rev_ = cur_trev; last_frame_rev_ = cur_frev; }
    }
    if (ok && resp.type == "STATUS") AugmentStatusWithBackendIdentity(resp.payload, backend_desc_);
    resp.schema_version = rver;
    if (!AuditUiEvent(req.type, req.correlation_id, ok, ok ? "OK" : ToString(de))) {
        if (committed_tx_stage) {
            degrade_tx_once("ui_event_log_failed");
        } else {
            if (ok && req.type == "SELECT_ROBOT_MODEL") { active_model_id_.clear(); cell_ctx_dirty_ = true; }
            if (ok && req.type == "ACQUIRE_CONTROL_MASTERSHIP") { authority_.RevokeUnpublishedLease(); }
            detail::ScrubEnvelopeDeep(resp); auto le = MakeErrorEnvelope(req.correlation_id, IpcErrorCode::LOG_ERROR, "ui_event_log_failed"); le.schema_version = rver; return SerializeEnvelope(le);
        }
    }
    if (!exp_audit_ok) {
        if (committed_tx_stage) {
            degrade_tx_once("mastership_expiry_log_failed");
        } else {
            detail::ScrubEnvelopeDeep(resp); auto le = MakeErrorEnvelope(req.correlation_id, IpcErrorCode::LOG_ERROR, "mastership_expiry_log_failed"); le.schema_version = rver; return SerializeEnvelope(le);
        }
    }
    if (ok && req.type == "ACKNOWLEDGE_SAFETY_FAULT") ++telemetry_epoch_;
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
    { IpcEnvelope ar{}; if (authority_.PreCheckAndHandle(req, {&runner_, &jobs_, weld_, cell_ctx_, logger_, workspace_.tools_dir.empty() ? (workspace_.jobs_dir / "tools") : workspace_.tools_dir, IsPositiveLocalSilBackend(backend_desc_)}, NextMonotonicMs(), ar, out_err)) return ar; }
    if (detail::IsTeachingRpc(req.type)) return fail(IpcErrorCode::UNSUPPORTED_COMMAND, req.type);
    auto build_tokens = [&]() noexcept {
        return MakeCellBindingTokens(runner_, jobs_, catalog_, calib_set_, cell_ctx_, scan_, authority_, controller_boot_id_,
                                     telemetry_epoch_, robot_config_rev_, cell_rev_, active_model_id_, ComputeCellContextSha256());
    };
    if (weld_ != nullptr) weld_->SyncDispatcherContext(build_tokens(), NowMonotonicNs());
    if (cell_ctx_ != nullptr) { IpcEnvelope r{}; if (cell_ctx_->TryDispatchTwoPhase(req, active_model_id_, NextMonotonicMs(), r, out_err)) return r; }
    if (flywheel_ != nullptr) { IpcEnvelope r{}; if (flywheel_->TryInterceptCommand(req, active_model_id_, NextMonotonicMs(), r, out_err)) return r; }
    if (scan_ != nullptr) { IpcEnvelope r{}; if (scan_->TryInterceptCommand(req, active_model_id_, NextMonotonicMs(), r, out_err)) return r; }
    if (weld_ != nullptr) { IpcEnvelope r{}; if (weld_->TryInterceptCommand(req, active_model_id_, NextMonotonicMs(), r, out_err)) return r; }
    if (req.type == "GET_ACTIVE_CELL_SNAPSHOT") {
        const auto tok = build_tokens();
        if (weld_ != nullptr) return ok_env("ACTIVE_CELL_SNAPSHOT", weld_->StageStore().BuildActiveCellSnapshotPayload(tok));
        StageTransactionStore tmp({});
        return ok_env("ACTIVE_CELL_SNAPSHOT", tmp.BuildActiveCellSnapshotPayload(tok));
    }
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
        const std::string cat_sha = catalog_.ContentSha256();
        nlohmann::json arr = nlohmann::json::array();
        for (const auto& t : tools) {
            const bool compat = act_valid && planning::MatchesCertifiedSafetyTcp(t.tcp_xyz_mm, t.tcp_rpy_rad, runner_.Package().safety);
            arr.push_back({{"tcp_id", t.tcp_id}, {"frame_id", t.frame_id}, {"description", t.description}, {"tcp_xyz_mm", t.tcp_xyz_mm},
                           {"tcp_rpy_rad", t.tcp_rpy_rad}, {"is_active", compat && t.tcp_id == act_tcp}, {"compatible_with_active_robot", compat},
                           {"tool_revision", t.tool_revision}, {"tool_content_sha256", planning::ComputeToolEntrySha256(t)},
                           {"orientation_known", t.orientation_known}, {"orientation_source_sha256", t.orientation_source_sha256}});
        }
        return ok_env("TOOL_LIST", {{"revision", catalog_.Revision()}, {"content_sha256", cat_sha},
                                    {"binding_key_sha256", ComputeActiveBindingKey(act_valid, active_model_id_)},
                                    {"active_tcp_id", act_tcp}, {"tools", std::move(arr)}});
    }
    if (req.type == "QUERY_CALIBRATION_RECEIPT") {
        std::string cmd_id, bkey;
        if (!ReqStr(p, "command_id", cmd_id) || !IsSafeId(cmd_id)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_command_id");
        if (p.contains("binding_key_sha256")) { if (!ReqStr(p, "binding_key_sha256", bkey) || !IsHex64Str(bkey)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_binding_key_sha256"); }
        else bkey = ComputeActiveBindingKey(HasActiveModel(), active_model_id_);
        planning::CalibrationPublishReceipt rec{}; std::string det;
        const auto qs = calib_set_.QueryReceipt(bkey, cmd_id, rec, &det);
        if (qs == planning::CalibrationPublishStatus::NOT_FOUND) return ok_env("CALIBRATION_RECEIPT", {{"found", false}, {"command_id", cmd_id}, {"binding_key_sha256", bkey}});
        if (qs != planning::CalibrationPublishStatus::OK) return fail((qs == planning::CalibrationPublishStatus::INVALID_PAYLOAD) ? IpcErrorCode::INVALID_PAYLOAD : IpcErrorCode::IO_ERROR, std::string(planning::ToString(qs)) + ":" + det);
        return ok_env("CALIBRATION_RECEIPT", {{"found", true}, {"command_id", rec.command_id}, {"binding_key_sha256", rec.binding_key_sha256},
                                              {"revision", rec.revision}, {"content_sha256", rec.content_sha256},
                                              {"receipt", nlohmann::json::parse(rec.receipt_json, nullptr, false)}});
    }
    if (req.type == "PUBLISH_CALIBRATION_SET") {
        const auto auth_snap = authority_.Snapshot();
        if (!auth_snap.mastership_active) return fail(IpcErrorCode::CONTROL_AUTHORITY_DENIED, "mastership_required");
        std::string req_lid;
        if (!ReqStr(p, "mastership_lease_id", req_lid) || req_lid.empty()) return fail(IpcErrorCode::INVALID_PAYLOAD, "missing_mastership_lease_id");
        const auto tok_it = p.find("mastership_token");
        const bool is_bearer = (!req.mastership_token.empty() && req_lid == req.mastership_token) ||
                               (tok_it != p.end() && tok_it->is_string() && req_lid == tok_it->get_ref<const std::string&>());
        if (is_bearer) return fail(IpcErrorCode::INVALID_PAYLOAD, "mastership_lease_id_must_not_be_bearer_token");
        const std::string expected_lid = "lease-epoch-" + std::to_string(auth_snap.mastership_epoch);
        if (req_lid != expected_lid) return fail(IpcErrorCode::CONTROL_AUTHORITY_DENIED, "mastership_lease_id_mismatch");
        if (!HasActiveModel()) return fail(IpcErrorCode::NOT_READY, "unconfigured");
        if (runner_.State() == jobs::RunnerState::IDLE) {
            if (const auto hw = runner_.StepCycle(); hw != jobs::MotionStatus::OK) { SyncFaultLatchToJobs(runner_, jobs_); return fail(MapMotionError(hw), jobs::ToString(hw)); }
        }
        if (runner_.State() == jobs::RunnerState::FAULT_LATCHED || (weld_ != nullptr && weld_->IsWeldFaultLatched())) return fail(IpcErrorCode::FAULT_LATCHED, "FAULT_LATCHED");
        if (cell_ctx_ != nullptr) {
            const auto osn = cell_ctx_->Orchestrator().Snapshot();
            if (osn.state == exec::OrchestratorState::FAULTED || osn.weld_state == welding::WeldState::FAULT_LATCHED) return fail(IpcErrorCode::FAULT_LATCHED, "orchestrator_fault_latched");
            if (cell_ctx_->IsBurstSteppingActive() || cell_ctx_->IsVlaStreamActive() || osn.state == exec::OrchestratorState::PAUSED ||
                osn.paused_in_seam || osn.postflow_gas_active || osn.arc_enable_cmd || osn.weld_state != welding::WeldState::IDLE ||
                (cell_ctx_->Positioner() != nullptr && cell_ctx_->Positioner()->IsRtcpJobActive()))
                return fail(IpcErrorCode::BUSY, "cell_ops_or_weld_active");
        }
        if (runner_.State() != jobs::RunnerState::IDLE || IsActiveJob(jobs_.State()) || jobs_.RecordedWaypointCount() > 0u ||
            (weld_ != nullptr && weld_->ProcessController().State() != welding::WeldState::IDLE)) return fail(IpcErrorCode::BUSY, "motion_job_or_weld_active");
        if (!runner_.IsHomed()) return fail(IpcErrorCode::NOT_READY, "homing_required");
        if (!jobs::AllowsManualTeachOrJog(runner_.Mode())) return fail(IpcErrorCode::MODE_FORBIDDEN, "calibration_requires_manual_t1");
        if (const auto lts = catalog_.LoadToolsFromDisk(); lts != planning::CatalogStatus::OK) return fail(MapCatalogError(lts), planning::ToString(lts));
        const auto tok = build_tokens();
        planning::CalibrationPreconditions pre{tok.binding_key_sha256, tok.tool_catalog_sha256, tok.cell_digest, jobs_.ActiveToolSnapshot().tcp_id,
                                               catalog_.Revision(), tok.setup_revision, tok.maintenance_revision, runner_.Package().safety, true};
        nlohmann::json pub_pl = nlohmann::json::object();
        for (auto it = p.begin(); it != p.end(); ++it) {
            if (it.key() != "client_id" && it.key() != "client_kind" && it.key() != "mastership_token") pub_pl[it.key()] = it.value();
        }
        planning::CalibrationPublishMutation mut{}; planning::CalibrationPublishReceipt rec{}; planning::CalibrationSetHead cur_head{}; std::string det;
        const auto ps = calib_set_.PublishFromJson(pub_pl.dump(-1, ' ', false, nlohmann::json::error_handler_t::replace), pre, &catalog_, mut, rec, cur_head, det);
        if (ps != planning::CalibrationPublishStatus::OK) {
            using PSt = planning::CalibrationPublishStatus;
            const std::string fdet = std::string(planning::ToString(ps)) + (det.empty() ? "" : (":" + det));
            if (ps == PSt::REVISION_CONFLICT) {
                out_err = IpcErrorCode::PREFLIGHT_STALE;
                return {"ipc/1.0", "ERROR", cid, NextMonotonicMs(), {{"ok", false}, {"error_code", ToString(out_err)}, {"detail", fdet},
                                                                     {"current_revision", cur_head.revision}, {"current_content_sha256", cur_head.content_sha256}}};
            }
            if (ps == PSt::SAFETY_LOCK_VIOLATION) return fail(IpcErrorCode::FORBIDDEN_SAFETY_OVERRIDE, fdet);
            if (ps == PSt::SAFETY_TCP_MISMATCH) return fail(IpcErrorCode::PREFLIGHT_FAILED, fdet);
            if (ps == PSt::BINDING_MISMATCH || ps == PSt::DEPENDENCY_STALE) return fail(IpcErrorCode::PREFLIGHT_STALE, fdet);
            if (ps == PSt::CORRUPT_REGISTRY || ps == PSt::IO_ERROR) return fail(IpcErrorCode::IO_ERROR, fdet);
            return fail(IpcErrorCode::INVALID_PAYLOAD, fdet);
        }
        bool audit_degraded = false, projection_degraded = false; std::string audit_detail;
        if (!rec.idempotent_replay) {
            BumpTelemetryAndCellRevision(false);
            if (weld_ != nullptr) weld_->InvalidateTransactionalStage("PUBLISH_CALIBRATION_SET");
            try {
                if (mut.updates_tool) {
                    planning::ToolUpsertCasReceipt trec{};
                    if (catalog_.UpsertToolCas(mut.tool, pre.tool_catalog_revision, pre.tool_catalog_sha256, "", trec) != planning::CatalogStatus::OK) projection_degraded = true;
                    if (cell_ctx_ != nullptr && cell_ctx_->tool_reg.LoadToolsFromDisk() != planning::CatalogStatus::OK) projection_degraded = true;
                    if (scan_ != nullptr && scan_->ToolReg().LoadToolsFromDisk() != planning::CatalogStatus::OK) projection_degraded = true;
                }
                if (mut.updates_frame) {
                    if (cell_ctx_ != nullptr) {
                        if (cell_ctx_->frame_reg.UpsertFrame(mut.frame) != planning::CalibrationStatus::OK) projection_degraded = true;
                        if (cell_ctx_->Scan() != nullptr) cell_ctx_->Scan()->ClearObservedWorkpiecePose();
                    } else if (scan_ != nullptr) {
                        if (scan_->FrameReg().UpsertFrame(mut.frame) != planning::CalibrationStatus::OK) projection_degraded = true;
                    } else {
                        planning::FrameCatalogRegistry freg(calib_set_.ToolsRoot() / "frames");
                        if (freg.UpsertFrame(mut.frame) != planning::CalibrationStatus::OK) projection_degraded = true;
                    }
                    if (scan_ != nullptr) scan_->ClearObservedWorkpiecePose();
                }
                if (mut.updates_sensor) {
                    planning::SensorCalibRegistry sreg(calib_set_.ToolsRoot() / "sensors" / active_model_id_);
                    if (sreg.Save(mut.sensor) != planning::CalibrationStatus::OK) projection_degraded = true;
                }
                last_tool_rev_ = CurrentToolRev(catalog_, cell_ctx_, scan_);
                last_frame_rev_ = CurrentFrameRev(cell_ctx_, scan_);
                cell_ctx_dirty_ = true;
            } catch (...) { projection_degraded = true; }
            if (projection_degraded) { audit_degraded = true; audit_detail = "projection_sync_failed"; }
            try {
                if (logger_ != nullptr && logger_->IsOpen() && logger_->LogOperatorEvent({0, "calibration_set_published", "", "", "publish_calib", rec.command_id, cid, -1, 0.0}) != dataplane::LogStatus::OK) {
                    audit_degraded = true; if (audit_detail.empty()) audit_detail = "operator_event_log_failed";
                }
            } catch (...) { audit_degraded = true; if (audit_detail.empty()) audit_detail = "operator_event_log_failed"; }
        }
        nlohmann::json body = {{"idempotent_replay", rec.idempotent_replay}, {"binding_key_sha256", rec.binding_key_sha256},
                               {"revision", rec.revision}, {"content_sha256", rec.content_sha256}, {"artifact_sha256", rec.artifact_sha256},
                               {"tool_catalog_revision", catalog_.Revision()}, {"tool_catalog_sha256", catalog_.ContentSha256()},
                               {"cell_context_sha256", ComputeCellContextSha256()}, {"receipt", nlohmann::json::parse(rec.receipt_json, nullptr, false)}};
        if (projection_degraded) body["projection_degraded"] = true;
        if (audit_degraded) { body["audit_degraded"] = true; body["audit_detail"] = audit_detail; }
        return ok_env("CALIBRATION_SET_PUBLISHED", std::move(body));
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
        const bool had_active = HasActiveModel();
        const auto yaml_u8 = yaml_path.u8string();
        if (const auto ms = runner_.LoadRobotPackageFromFile(std::string(yaml_u8.begin(), yaml_u8.end())); ms != jobs::MotionStatus::OK) {
            if (runner_.State() == jobs::RunnerState::FAULT_LATCHED) {
                active_model_id_.clear(); cell_ctx_dirty_ = true;
                if (had_active) BumpTelemetryAndCellRevision(true);
                if (weld_ != nullptr) weld_->InvalidateTransactionalStage("SELECT_ROBOT_MODEL");
            }
            return fail(MapMotionError(ms), jobs::ToString(ms));
        }
        const jobs::ToolFrameSnapshot tool{tcp_id, "base", runner_.Package().safety.tcp_xyz_mm, runner_.Package().safety.tcp_rpy_rad};
        if (const auto js = jobs_.SetActiveToolSnapshot(tool); js != jobs::JobStatus::OK) {
            active_model_id_.clear(); cell_ctx_dirty_ = true;
            if (had_active) BumpTelemetryAndCellRevision(true);
            if (weld_ != nullptr) weld_->InvalidateTransactionalStage("SELECT_ROBOT_MODEL");
            return fail(MapJobError(js), jobs::ToString(js));
        }
        catalog_.SyncCertifiedDefaultTool(tool);
        if (cell_ctx_ != nullptr) cell_ctx_->tool_reg.SyncCertifiedDefaultTool(tool);
        if (scan_ != nullptr) scan_->ToolReg().SyncCertifiedDefaultTool(tool);
        last_tool_rev_ = CurrentToolRev(catalog_, cell_ctx_, scan_);
        active_model_id_ = model_id;
        BumpTelemetryAndCellRevision(true);
        return ok_env("SELECT_ROBOT_MODEL_ACK", {{"model_id", model_id}, {"robot_name", runner_.Package().kinematics.name}, {"tcp_id", tcp_id}});
    }
    if (runner_.IsConfigured() && runner_.State() == jobs::RunnerState::IDLE &&
        req.type != "JOG_STOP" && req.type != "STOP_JOB" && req.type != "STOP_HOMING") {
        if (const auto hw = runner_.StepCycle(); hw != jobs::MotionStatus::OK) { SyncFaultLatchToJobs(runner_, jobs_); return fail(MapMotionError(hw), jobs::ToString(hw)); }
    }
    if (req.type == "UPSERT_TOOL") {
        if (runner_.State() == jobs::RunnerState::FAULT_LATCHED || (weld_ != nullptr && weld_->IsWeldFaultLatched())) return fail(IpcErrorCode::FAULT_LATCHED, "FAULT_LATCHED");
        if ((runner_.IsConfigured() && runner_.State() != jobs::RunnerState::IDLE) ||
            IsActiveJob(jobs_.State()) || jobs_.RecordedWaypointCount() > 0u ||
            (weld_ != nullptr && weld_->ProcessController().State() != welding::WeldState::IDLE)) return fail(IpcErrorCode::BUSY, "active_motion_or_job");
        planning::ToolEntry te{};
        if (!ReqStr(p, "tcp_id", te.tcp_id) || !IsSafeId(te.tcp_id) || !ReqArr3(p, "tcp_xyz_mm", te.tcp_xyz_mm) || !ReqArr3(p, "tcp_rpy_rad", te.tcp_rpy_rad)) {
            return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_tool_args");
        }
        for (double v : te.tcp_xyz_mm) if (std::abs(v) > 5000.0) return fail(IpcErrorCode::INVALID_PAYLOAD, "tcp_xyz_out_of_bounds");
        for (double v : te.tcp_rpy_rad) if (std::abs(v) > 12.566370614359173) return fail(IpcErrorCode::INVALID_PAYLOAD, "tcp_rpy_out_of_bounds");
        if (p.contains("frame_id") && !ReqStr(p, "frame_id", te.frame_id)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_frame_id");
        if (p.contains("description") && (!ReqStr(p, "description", te.description) || te.description.size() > 256u)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_description");
        if (p.contains("orientation_known") && !OptBool(p, "orientation_known", true, te.orientation_known)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_orientation_known");
        if (p.contains("orientation_source_sha256") && (!ReqStr(p, "orientation_source_sha256", te.orientation_source_sha256) || (!te.orientation_source_sha256.empty() && !IsHex64Str(te.orientation_source_sha256))))
            return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_orientation_source_sha256");
        if (!te.orientation_known && !te.orientation_source_sha256.empty()) return fail(IpcErrorCode::INVALID_PAYLOAD, "orientation_source_requires_known_orientation");
        if (runner_.IsConfigured() && te.tcp_id == jobs_.ActiveToolSnapshot().tcp_id &&
            !planning::MatchesCertifiedSafetyTcp(te.tcp_xyz_mm, te.tcp_rpy_rad, runner_.Package().safety)) return fail(IpcErrorCode::PREFLIGHT_FAILED, "active_tool_safety_tcp_mismatch");
        const bool is_cas = p.contains("expected_revision") || p.contains("expected_content_sha256") || p.contains("command_id") || p.contains("binding_key_sha256") || p.contains("expected_tool_sha256");
        if (is_cas) {
            uint64_t exp_rev = 0; std::string exp_sha, cmd_id, req_bkey, exp_tsha;
            if (!p.contains("expected_revision") || !OptU53(p, "expected_revision", exp_rev) ||
                !ReqStr(p, "expected_content_sha256", exp_sha) || !IsHex64Str(exp_sha) ||
                (p.contains("command_id") && (!ReqStr(p, "command_id", cmd_id) || !IsSafeId(cmd_id))) ||
                (p.contains("binding_key_sha256") && (!ReqStr(p, "binding_key_sha256", req_bkey) || !IsHex64Str(req_bkey))) ||
                (p.contains("expected_tool_sha256") && (!ReqStr(p, "expected_tool_sha256", exp_tsha) || !IsHex64Str(exp_tsha))))
                return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_tool_dual_cas_args");
            if (!req_bkey.empty() && req_bkey != ComputeActiveBindingKey(HasActiveModel(), active_model_id_))
                return fail(IpcErrorCode::PREFLIGHT_STALE, "BINDING_MISMATCH");
            if (!exp_tsha.empty()) {
                planning::ToolUpsertCasReceipt idem_probe{};
                const bool already_committed = !cmd_id.empty() && catalog_.QueryUpsertReceipt(cmd_id, idem_probe) == planning::CatalogStatus::OK;
                if (!already_committed) {
                    planning::ToolEntry cur_te{};
                    const auto lts = catalog_.LoadToolsFromDisk();
                    if (lts != planning::CatalogStatus::OK) return fail(MapCatalogError(lts), planning::ToString(lts));
                    const auto fts = catalog_.FindTool(te.tcp_id, cur_te);
                    if (fts != planning::CatalogStatus::OK || planning::ComputeToolEntrySha256(cur_te) != exp_tsha) {
                        out_err = IpcErrorCode::PREFLIGHT_STALE;
                        return {"ipc/1.0", "ERROR", cid, NextMonotonicMs(), {{"ok", false}, {"error_code", ToString(out_err)}, {"detail", "TOOL_SHA_CONFLICT"},
                                                                             {"current_revision", catalog_.Revision()}, {"current_content_sha256", catalog_.ContentSha256()}}};
                    }
                }
            }
            planning::ToolUpsertCasReceipt trec{};
            const auto cs = catalog_.UpsertToolCas(te, exp_rev, exp_sha, cmd_id, trec);
            if (cs == planning::CatalogStatus::REVISION_CONFLICT) {
                out_err = IpcErrorCode::PREFLIGHT_STALE;
                return {"ipc/1.0", "ERROR", cid, NextMonotonicMs(), {{"ok", false}, {"error_code", ToString(out_err)}, {"detail", "REVISION_CONFLICT"},
                                                                     {"current_revision", trec.revision}, {"current_content_sha256", trec.content_sha256}}};
            }
            if (cs != planning::CatalogStatus::OK) return fail(MapCatalogError(cs), planning::ToString(cs));
            if (!trec.idempotent_replay) {
                try { if (cell_ctx_ != nullptr) (void)cell_ctx_->tool_reg.LoadToolsFromDisk(); if (scan_ != nullptr) (void)scan_->ToolReg().LoadToolsFromDisk(); } catch (...) {}
                last_tool_rev_ = CurrentToolRev(catalog_, cell_ctx_, scan_);
                BumpTelemetryAndCellRevision(false);
                if (weld_ != nullptr) weld_->InvalidateTransactionalStage("UPSERT_TOOL");
                if (logger_ != nullptr && logger_->IsOpen() && logger_->LogOperatorEvent({0, "tool_catalog_updated", "", "", "upsert_tool_cas", te.tcp_id, cid, -1, 0.0}) != dataplane::LogStatus::OK) {
                    return ok_env("TOOL_SAVED", {{"tcp_id", te.tcp_id}, {"revision", trec.revision}, {"tool_revision", trec.tool_revision},
                                                 {"content_sha256", trec.content_sha256}, {"tool_content_sha256", trec.tool_content_sha256},
                                                 {"idempotent_replay", false}, {"audit_degraded", true}, {"audit_detail", "operator_event_log_failed"}});
                }
            }
            return ok_env("TOOL_SAVED", {{"tcp_id", te.tcp_id}, {"revision", trec.revision}, {"tool_revision", trec.tool_revision},
                                         {"content_sha256", trec.content_sha256}, {"tool_content_sha256", trec.tool_content_sha256},
                                         {"idempotent_replay", trec.idempotent_replay}});
        }
        if (const auto cs = catalog_.UpsertTool(te); cs != planning::CatalogStatus::OK) return fail(MapCatalogError(cs), planning::ToString(cs));
        try { if (cell_ctx_ != nullptr) (void)cell_ctx_->tool_reg.LoadToolsFromDisk(); if (scan_ != nullptr) (void)scan_->ToolReg().LoadToolsFromDisk(); } catch (...) {}
        last_tool_rev_ = CurrentToolRev(catalog_, cell_ctx_, scan_);
        BumpTelemetryAndCellRevision(false);
        if (weld_ != nullptr) weld_->InvalidateTransactionalStage("UPSERT_TOOL");
        if (logger_ != nullptr && logger_->IsOpen() && logger_->LogOperatorEvent({0, "tool_catalog_updated", "", "", "upsert_tool", te.tcp_id, cid, -1, 0.0}) != dataplane::LogStatus::OK) {
            return fail(IpcErrorCode::LOG_ERROR, "operator_event_log_failed");
        }
        return ok_env("TOOL_SAVED", {{"tcp_id", te.tcp_id}, {"revision", catalog_.Revision()},
                                     {"content_sha256", catalog_.ContentSha256()}, {"tool_content_sha256", planning::ComputeToolEntrySha256(te)}});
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
        BumpTelemetryAndCellRevision(false);
        if (weld_ != nullptr) weld_->InvalidateTransactionalStage("SELECT_ACTIVE_TOOL");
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
        const auto prev_m = runner_.Mode();
        if (const auto ms = runner_.SetOperationMode(m); ms != jobs::MotionStatus::OK) return fail(MapMotionError(ms), jobs::ToString(ms));
        if (prev_m != runner_.Mode() && weld_ != nullptr) weld_->InvalidateTransactionalStage("SET_OPERATION_MODE");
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
        bool dry_run = false; std::string att_id, t_det; uint64_t op_gen = 0ULL;
        if (!OptBool(p, "allow_t1_dry_run", false, dry_run) ||
            (p.contains("execution_attempt_id") && (!ReqStr(p, "execution_attempt_id", att_id) || !IsSafeId(att_id))) ||
            !OptU53(p, "operation_generation", op_gen)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_allow_t1_dry_run");
        if (weld_ != nullptr && weld_->StageStore().IsStartCancelledByTombstone(controller_boot_id_, att_id, op_gen, t_det))
            return fail(IpcErrorCode::PREFLIGHT_STALE, t_det);
        if (const auto js = jobs_.StartJob(dry_run, cid); js != jobs::JobStatus::OK) {
            if ((js == jobs::JobStatus::PREFLIGHT_STALE || jobs_.State() == jobs::JobState::EMPTY) && weld_ != nullptr) weld_->InvalidateTransactionalStage("PREFLIGHT_STALE");
            return fail(MapJobError(js), jobs::ToString(js));
        }
        return ok_env("JOB_STARTED", {{"job_id", jobs_.Progress().job_id}});
    }
    if (req.type == "PAUSE_JOB" || req.type == "RESUME_JOB" || req.type == "STOP_JOB") {
        if (req.type == "STOP_JOB") {
            std::string att_id; uint64_t cancel_gen = 0ULL, op_gen = 0ULL; bool tomb_ok = true;
            if (const auto ait = p.find("execution_attempt_id"); ait != p.end() && !ait->is_null()) {
                if (!ait->is_string()) tomb_ok = false;
                else { att_id = ait->get<std::string>(); if (!att_id.empty() && !IsSafeId(att_id)) tomb_ok = false; }
            }
            auto opt_u53_null = [&](const char* k, uint64_t& out) {
                const auto it = p.find(k); return (it == p.end() || it->is_null()) ? (out = 0ULL, true) : OptU53(p, k, out);
            };
            if (!opt_u53_null("cancel_through_generation", cancel_gen) || !opt_u53_null("operation_generation", op_gen)) tomb_ok = false;
            cancel_gen = std::max(cancel_gen, op_gen);
            const bool has_tomb = tomb_ok && (!att_id.empty() || cancel_gen > 0ULL);
            if (has_tomb && weld_ != nullptr) {
                (void)weld_->StageStore().RegisterStopCancellationTombstone(controller_boot_id_, att_id, cancel_gen, weld_->StageStore().ActiveStage().stage_receipt_id);
            }
            const auto cur_jst = jobs_.State();
            if (cur_jst == jobs::JobState::PREFLIGHT_OK || IsActiveJob(cur_jst)) {
                if (cur_jst != jobs::JobState::STOPPING) {
                    if (const auto js = jobs_.StopJob(cid); js != jobs::JobStatus::OK) return fail(MapJobError(js), jobs::ToString(js));
                }
                return ok_env("JOB_STOPPED", {{"job_state", jobs::ToString(jobs_.State())}, {"tombstone_registered", has_tomb}});
            }
            if (!tomb_ok) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_stop_tombstone_args");
            if (has_tomb) return ok_env("JOB_STOPPED", {{"job_state", jobs::ToString(cur_jst)}, {"tombstone_registered", true}});
        }
        const auto js = (req.type == "PAUSE_JOB") ? jobs_.PauseJob(cid) : (req.type == "RESUME_JOB" ? jobs_.ResumeJob(cid) : jobs_.StopJob(cid));
        if (js != jobs::JobStatus::OK) return fail(MapJobError(js), jobs::ToString(js));
        return ok_env((req.type == "PAUSE_JOB") ? "JOB_PAUSED" : (req.type == "RESUME_JOB" ? "JOB_RESUMED" : "JOB_STOPPED"), {{"job_state", jobs::ToString(jobs_.State())}});
    }
    return fail(IpcErrorCode::UNSUPPORTED_COMMAND, req.type);
}
}  // namespace robotcontroller::ipc

#include "robotperception/policy/PerceptionDaemonHost.hpp"
#include "robotperception/policy/PolicyCanaryScorer.hpp"
#include "robotperception/laser/LaserSeamTracker.hpp"
#include <nlohmann/json.hpp>
#include <zmq.hpp>
#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <fstream>
#include <unordered_map>
#ifdef _WIN32
#include <process.h>
#else
#include <unistd.h>
#endif

namespace robotperception::policy {
namespace {
constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
uint64_t CurrentPid() noexcept {
#ifdef _WIN32
    return static_cast<uint64_t>(_getpid());
#else
    return static_cast<uint64_t>(getpid());
#endif
}
uint64_t MonotonicNowNs(uint64_t& last_ns) noexcept {
    const auto raw = static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count());
    return (last_ns = std::max(last_ns + 1ULL, raw));
}
bool CheckReadyFree(const std::filesystem::path& rf) {
    if (rf.empty()) return true;
    std::error_code ec; auto tmp = rf; tmp += ".tmp";
    return !rf.filename().empty() && !std::filesystem::exists(rf, ec) && !ec && !std::filesystem::exists(tmp, ec) && !ec;
}
bool WriteReadyStaged(const std::filesystem::path& rf, const std::string& rep_ep) {
    if (rf.empty()) return true;
    std::error_code ec;
    if (const auto p = rf.parent_path(); !p.empty()) { std::filesystem::create_directories(p, ec); if (ec || !std::filesystem::is_directory(p, ec)) return false; }
    if (!CheckReadyFree(rf)) return false;
    auto tmp = rf; tmp += ".tmp";
    const std::string body = nlohmann::json{{"schema_version", "perception-ready/0.1"}, {"rep_endpoint", rep_ep}, {"pid", CurrentPid()}}.dump(2, ' ', false, nlohmann::json::error_handler_t::replace);
    { std::ofstream out(tmp, std::ios::binary | std::ios::trunc); if (!out.is_open()) return false; out << body << '\n'; out.flush(); if (!out.good()) return false; }
    std::filesystem::rename(tmp, rf, ec); return !ec;
}
std::string MakeReply(const std::string& type, const std::string& cid, int64_t ts_ms, nlohmann::json payload) {
    return nlohmann::json{{"schema_version", contracts::kPerceptionIpcSchema}, {"type", type}, {"correlation_id", cid}, {"ts_ms", ts_ms}, {"payload", std::move(payload)}}.dump(-1, ' ', false, nlohmann::json::error_handler_t::replace);
}
bool OptStr(const nlohmann::json& j, const char* k, const char* def_v, std::string& out) {
    const auto it = j.find(k); return (it == j.end()) ? (out = def_v, true) : (it->is_string() && (out = it->get<std::string>(), true));
}
bool OptBool(const nlohmann::json& j, const char* k, bool def_v, bool& out) noexcept {
    const auto it = j.find(k); return (it == j.end()) ? (out = def_v, true) : (it->is_boolean() && (out = it->get<bool>(), true));
}
bool OptFinite(const nlohmann::json& j, const char* k, double def_v, double& out) noexcept {
    const auto it = j.find(k); return (it == j.end()) ? (out = def_v, true) : (it->is_number() && (out = it->get<double>(), std::isfinite(out)));
}
bool ReqStr(const nlohmann::json& j, const char* k, std::string& out) {
    const auto it = j.find(k); return it != j.end() && it->is_string() && (out = it->get<std::string>(), true);
}
bool ReqFinite(const nlohmann::json& j, const char* k, double& out) noexcept {
    const auto it = j.find(k); return it != j.end() && it->is_number() && (out = it->get<double>(), std::isfinite(out));
}
bool ReqU64(const nlohmann::json& j, const char* k, uint64_t& out) noexcept {
    const auto it = j.find(k); if (it == j.end() || !it->is_number_integer()) return false;
    if (it->is_number_unsigned()) { out = it->get<uint64_t>(); return true; }
    const int64_t v = it->get<int64_t>(); return v >= 0 && (out = static_cast<uint64_t>(v), true);
}
bool ReqStrictPosU64(const nlohmann::json& j, const char* k, uint64_t& out) noexcept {
    const auto it = j.find(k); if (it == j.end() || it->is_boolean() || !it->is_number_integer()) return false;
    if (it->is_number_unsigned()) { const uint64_t v = it->get<uint64_t>(); return v >= 1ULL && (out = v, true); }
    const int64_t v = it->get<int64_t>(); return v >= 1 && (out = static_cast<uint64_t>(v), true);
}
struct StrictNoDupJsonSax final : nlohmann::json_sax<nlohmann::json> {
    static constexpr std::size_t kMaxDepth = 64u;
    struct Frame { nlohmann::json* node = nullptr; nlohmann::json* val = nullptr; bool is_obj = false; };
    nlohmann::json root{}; std::array<Frame, kMaxDepth> st{}; std::size_t depth = 0u; bool has_root = false, failed = false;
    nlohmann::json* Attach(nlohmann::json v) {
        if (failed) return nullptr;
        if (depth == 0u) { if (has_root) { failed = true; return nullptr; } has_root = true; root = std::move(v); return &root; }
        auto& top = st[depth - 1u];
        if (top.is_obj) { if (!top.val) { failed = true; return nullptr; } *top.val = std::move(v); auto* s = top.val; top.val = nullptr; return s; }
        top.node->push_back(std::move(v)); return &top.node->back();
    }
    bool Open(bool obj) { if (failed || depth >= kMaxDepth) { failed = true; return false; } auto* s = Attach(obj ? nlohmann::json::object() : nlohmann::json::array()); return s ? (st[depth++] = Frame{s, nullptr, obj}, true) : false; }
    bool Close(bool obj) { if (failed || depth == 0u || st[depth - 1u].is_obj != obj || (obj && st[depth - 1u].val)) { failed = true; return false; } --depth; return true; }
    bool null() override { return Attach(nullptr) != nullptr; } bool boolean(bool v) override { return Attach(v) != nullptr; }
    bool number_integer(number_integer_t v) override { return Attach(v) != nullptr; } bool number_unsigned(number_unsigned_t v) override { return Attach(v) != nullptr; }
    bool number_float(number_float_t v, const string_t&) override { return std::isfinite(v) ? (Attach((v == 0.0) ? 0.0 : v) != nullptr) : (failed = true, false); }
    bool string(string_t& v) override { return (v.find('\0') == std::string::npos) ? (Attach(std::move(v)) != nullptr) : (failed = true, false); }
    bool binary(binary_t&) override { failed = true; return false; }
    bool start_object(std::size_t) override { return Open(true); } bool end_object() override { return Close(true); }
    bool start_array(std::size_t) override { return Open(false); } bool end_array() override { return Close(false); }
    bool key(string_t& v) override {
        if (failed || depth == 0u || !st[depth - 1u].is_obj || st[depth - 1u].val || v.find('\0') != std::string::npos) { failed = true; return false; }
        auto [it, ins] = st[depth - 1u].node->emplace(std::move(v), nlohmann::json(nullptr));
        return ins ? (st[depth - 1u].val = &it.value(), true) : (failed = true, false);
    }
    bool parse_error(std::size_t, const std::string&, const nlohmann::detail::exception&) override { failed = true; return false; }
};
bool ParseStrictNoDupJson(const std::string& raw, nlohmann::json& out) {
    if (raw.empty() || raw.size() > 262144u || !contracts::IsValidUtf8NoNul(raw) ||
        (raw.size() >= 3u && static_cast<unsigned char>(raw[0]) == 0xEFu && static_cast<unsigned char>(raw[1]) == 0xBBu && static_cast<unsigned char>(raw[2]) == 0xBFu)) return false;
    StrictNoDupJsonSax sax{};
    if (!nlohmann::json::sax_parse(raw, &sax) || sax.failed || !sax.has_root || sax.depth != 0u) return false;
    out = std::move(sax.root); return true;
}
struct TeachingWorldSyncState {
    bool has_teaching_world = false, belief_world_active = false;
    std::string world_id, snapshot_sha256, canonical_snapshot_json;
    uint64_t scene_revision = 0ULL, calibration_revision = 0ULL;
};
std::mutex g_world_sync_mtx;
std::unordered_map<const PerceptionDaemonHost*, TeachingWorldSyncState> g_world_sync_states;
bool HasClosedWorldSnapshotKeys(const nlohmann::json& ws) noexcept {
    if (!ws.is_object() || ws.size() != 7u || !ws.contains("units") || !ws["units"].is_object() || ws["units"].size() != 2u ||
        !ws.contains("frames") || !ws["frames"].is_array() || !ws.contains("obstacles") || !ws["obstacles"].is_array()) return false;
    for (const char* k : {"schema_version", "ts_ns", "scene_revision", "producer", "units", "frames", "obstacles"}) if (!ws.contains(k)) return false;
    if (!ws["units"].contains("length") || !ws["units"].contains("angle")) return false;
    for (const auto& f : ws["frames"]) {
        if (!f.is_object() || f.size() != 3u || !f.contains("frame_id") || !f.contains("parent_id") || !f.contains("transform_parent_to_frame") ||
            !f["transform_parent_to_frame"].is_array() || f["transform_parent_to_frame"].size() != 16u) return false;
        for (const auto& v : f["transform_parent_to_frame"]) if (v.is_boolean() || !v.is_number()) return false;
    }
    for (const auto& o : ws["obstacles"])
        if (!o.is_object() || o.size() != 6u || !o.contains("obstacle_id") || !o.contains("frame_id") || !o.contains("kind") || !o.contains("center_mm") || !o.contains("half_extents_mm") || !o.contains("quat_wxyz")) return false;
    return true;
}
bool HasOnlyAllowedTeachingSyncKeys(const nlohmann::json& spl) noexcept {
    static const char* const kAllow[] = {"world_id", "expected_world_id", "calibration_revision", "expected_calibration_revision", "scene_revision", "expected_scene_revision",
        "snapshot_sha256", "expected_snapshot_sha256", "freeze_timestamp", "world_snapshot", "world_snapshot_json", "world_kind", "clock_domain", "teaching_sync", "session_id"};
    for (auto it = spl.begin(); it != spl.end(); ++it) { bool ok = false; for (const char* a : kAllow) if (it.key() == a) { ok = true; break; } if (!ok) return false; }
    return true;
}
nlohmann::json CurrentWorldJsonForReply(const PerceptionDaemonHost* self, const scene_graph::WorldSnapshot& cur) {
    std::string ws_src;
    { std::lock_guard<std::mutex> lk(g_world_sync_mtx); if (const auto it = g_world_sync_states.find(self); it != g_world_sync_states.end() && it->second.has_teaching_world) ws_src = it->second.canonical_snapshot_json; }
    return nlohmann::json::parse(ws_src.empty() ? cur.ToJsonString() : ws_src);
}
nlohmann::json ModelSummaryJson(const ModelCard& c) {
    return {{"model_id", c.model_id}, {"model_version", c.model_version}, {"lane", c.lane},
            {"manifest_sha256", c.manifest_sha256}, {"validation_report_sha256", c.validation_report_sha256},
            {"safety_regression_passed", c.safety_regression_passed},
            {"holdout_rms_mm", c.holdout_rms_mm}, {"holdout_intervention_rate", c.holdout_intervention_rate}};
}
nlohmann::json ShadowStateJson(const ShadowCanaryStats& ss, bool hc) {
    return {{"ok", true}, {"enabled", ss.enabled}, {"shadow_canary_enabled", ss.enabled}, {"budget_ms", ss.budget_ms}, {"has_canary", hc}, {"completed_count", ss.completed_count}, {"dropped_count", ss.dropped_count}, {"timeout_count", ss.timeout_count}, {"failure_count", ss.failure_count}};
}
nlohmann::json RegistryPayloadJson(const ModelRegistry& reg, const ShadowCanaryStats& ss) {
    return {{"ok", true}, {"revision", reg.Revision()}, {"active", ModelSummaryJson(reg.ActiveModel())}, {"has_canary", reg.HasCanary()}, {"canary", reg.HasCanary() ? ModelSummaryJson(reg.CanaryModel()) : nlohmann::json(nullptr)},
            {"has_previous", reg.HasPreviousActive()}, {"previous", reg.HasPreviousActive() ? ModelSummaryJson(reg.PreviousActiveModel()) : nlohmann::json(nullptr)},
            {"shadow_canary_enabled", ss.enabled}, {"shadow_budget_ms", ss.budget_ms}, {"shadow_completed_count", ss.completed_count}, {"shadow_dropped_count", ss.dropped_count}, {"shadow_timeout_count", ss.timeout_count}, {"shadow_failure_count", ss.failure_count}};
}
std::mutex g_laser_mtx;
std::unordered_map<const PerceptionDaemonHost*, laser::LaserSeamTracker> g_laser_trackers;
thread_local std::string g_req_session_id;
struct ScopedReqSessionId {
    explicit ScopedReqSessionId(std::string sid) noexcept { g_req_session_id = std::move(sid); }
    ~ScopedReqSessionId() noexcept { g_req_session_id.clear(); }
};
bool OptSessionId(const nlohmann::json& j, std::string& out) {
    out.clear();
    const auto it = j.find("session_id");
    if (it == j.end()) return true;
    if (!it->is_string()) return false;
    out = it->get<std::string>();
    return out.empty() || contracts::IsSafePerceptionId(out);
}
template <std::size_t N>
bool OptFiniteArr(const nlohmann::json& j, const char* k, std::array<double, N>& out) noexcept {
    const auto it = j.find(k); if (it == j.end()) return true;
    if (!it->is_array() || it->size() != N) return false;
    for (std::size_t i = 0; i < N; ++i) { if (!(*it)[i].is_number()) return false; out[i] = (*it)[i].get<double>(); if (!std::isfinite(out[i])) return false; }
    return true;
}
std::array<double, 16> PoseFromXyzRpyDeg(const std::array<double, 3>& xyz, const std::array<double, 3>& rpy_deg) noexcept {
    const double cr = std::cos(rpy_deg[0] * kDegToRad), sr = std::sin(rpy_deg[0] * kDegToRad), cp = std::cos(rpy_deg[1] * kDegToRad);
    const double sp = std::sin(rpy_deg[1] * kDegToRad), cy = std::cos(rpy_deg[2] * kDegToRad), sy = std::sin(rpy_deg[2] * kDegToRad);
    return {cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, xyz[0], sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, xyz[1], -sp, cp * sr, cp * cr, xyz[2], 0.0, 0.0, 0.0, 1.0};
}
bool ParsePts3(const nlohmann::json& arr, std::vector<std::array<double, 3>>& out) {
    if (!arr.is_array() || arr.size() > 262144u) return false;
    out.clear(); out.reserve(arr.size());
    for (const auto& pt : arr) {
        if (!pt.is_array() || pt.size() != 3u || !pt[0].is_number() || !pt[1].is_number() || !pt[2].is_number()) return false;
        const std::array<double, 3> p{pt[0].get<double>(), pt[1].get<double>(), pt[2].get<double>()};
        if (!std::isfinite(p[0]) || !std::isfinite(p[1]) || !std::isfinite(p[2])) return false;
        out.push_back(p);
    }
    return true;
}
}  // namespace

const char* ToString(PerceptionDaemonStatus s) noexcept {
    static const char* const k[] = {"OK", "INVALID_CONFIG", "ALREADY_RUNNING", "BIND_FAILED", "READY_FILE_ERROR", "LOG_ERROR"};
    return static_cast<unsigned>(s) < 6u ? k[static_cast<unsigned>(s)] : "UNKNOWN";
}
PerceptionDaemonHost::PerceptionDaemonHost(PerceptionDaemonConfig cfg) : cfg_(std::move(cfg)) {}
PerceptionDaemonHost::~PerceptionDaemonHost() noexcept { (void)Stop(); try { { std::lock_guard<std::mutex> lk(g_laser_mtx); g_laser_trackers.erase(this); } std::lock_guard<std::mutex> wk(g_world_sync_mtx); g_world_sync_states.erase(this); } catch (...) {} }
std::string PerceptionDaemonHost::BoundRepEndpoint() const { std::lock_guard<std::mutex> lk(state_mtx_); return bound_rep_; }

bool PerceptionDaemonHost::AppendD9PredictionRecord(const contracts::SeamProposal& prop) {
    if (cfg_.data_dir.empty()) return true;
    nlohmann::json rec = {{"schema_version", contracts::kAiPredictionSchema}, {"ts_ns", prop.ts_ns}, {"role", prop.rollout_lane}, {"model", prop.model_id},
        {"model_version", prop.model_version}, {"model_sha256", prop.model_sha256}, {"rollout_lane", prop.rollout_lane},
        {"proposal_id", prop.proposal_id}, {"workpiece_frame_id", prop.workpiece_frame_id}, {"scene_revision", prop.scene_revision},
        {"confidence", prop.confidence}, {"inlier_ratio", prop.inlier_ratio}, {"rms_residual_mm", prop.rms_residual_mm}, {"icp_rms_mm", prop.rms_residual_mm},
        {"inference_ms", prop.inference_ms}, {"latency_ms", prop.inference_ms},
        {"seam_candidates", nlohmann::json::array({{{"seam_id", prop.seam_id}, {"polyline_mm", prop.seam_points_wp_mm}, {"confidence", prop.confidence}}})}};
    if (!g_req_session_id.empty()) rec["session_id"] = g_req_session_id;
    return shadow_runner_.AppendD9RecordSync(rec.dump(-1, ' ', false, nlohmann::json::error_handler_t::replace));
}
bool PerceptionDaemonHost::AppendD9PoseRecord(const pose_est::WorkpiecePoseProposal& prop) {
    contracts::SeamProposal rec{}; rec.proposal_id = prop.proposal_id; rec.workpiece_frame_id = prop.workpiece_frame_id;
    rec.seam_id = "wp_pose_6d"; rec.model_id = prop.model_id; rec.model_version = prop.model_version; rec.model_sha256 = prop.model_sha256;
    rec.rollout_lane = prop.rollout_lane; rec.ts_ns = prop.ts_ns; rec.scene_revision = prop.scene_revision;
    rec.confidence = prop.confidence; rec.inlier_ratio = prop.inlier_ratio; rec.rms_residual_mm = prop.rms_residual_mm; rec.inference_ms = prop.inference_ms;
    rec.T_base_workpiece = prop.T_base_workpiece; rec.seam_points_wp_mm = prop.seam_points_wp_mm; return AppendD9PredictionRecord(rec);
}
bool PerceptionDaemonHost::AppendD9CadRecord(const pose_est::CadSeamProposalBatch& b) {
    if (cfg_.data_dir.empty()) return true;
    nlohmann::json cands = nlohmann::json::array(); double conf = 0.0;
    for (const auto& s : b.seams) { conf = std::max(conf, s.confidence); cands.push_back({{"seam_id", s.seam_id}, {"polyline_mm", s.points_wp_mm}, {"confidence", s.confidence}, {"is_accessible", s.is_accessible}}); }
    nlohmann::json rec = {{"schema_version", contracts::kAiPredictionSchema}, {"ts_ns", b.ts_ns}, {"role", b.rollout_lane}, {"model", b.model_id}, {"model_version", b.model_version},
        {"model_sha256", b.model_sha256}, {"rollout_lane", b.rollout_lane}, {"proposal_id", b.proposal_id}, {"workpiece_frame_id", b.workpiece_frame_id},
        {"scene_revision", b.scene_revision}, {"confidence", conf}, {"rms_residual_mm", 0.0}, {"inference_ms", b.inference_ms}, {"seam_candidates", std::move(cands)}};
    if (!g_req_session_id.empty()) rec["session_id"] = g_req_session_id;
    return shadow_runner_.AppendD9RecordSync(rec.dump(-1, ' ', false, nlohmann::json::error_handler_t::replace));
}

std::string PerceptionDaemonHost::HandleRawIpcMessage(const std::string& raw_utf8, bool& out_log_ok) {
    out_log_ok = true;
    const uint64_t now_ns = MonotonicNowNs(last_mono_ns_);
    const auto ts_ms = static_cast<int64_t>(now_ns / 1000000ULL);
    auto err_rep = [&](const std::string& cid, const char* code, const std::string& detail) {
        return MakeReply("ERROR", cid, ts_ms, {{"ok", false}, {"error_code", code}, {"detail", detail}});
    };
    try {
        nlohmann::json j{};
        if (!ParseStrictNoDupJson(raw_utf8, j) || !j.is_object()) return err_rep("", "MALFORMED_JSON", "invalid_or_not_json_object");
        const std::string cid = (j.contains("correlation_id") && j["correlation_id"].is_string()) ? j["correlation_id"].get<std::string>() : "";
        if (!j.contains("schema_version") || !j["schema_version"].is_string() || j["schema_version"].get<std::string>() != contracts::kPerceptionIpcSchema)
            return err_rep(cid, "UNSUPPORTED_SCHEMA", "expected_perception_ipc_0_1");
        if (!j.contains("type") || !j["type"].is_string() || !j.contains("payload") || !j["payload"].is_object())
            return err_rep(cid, "INVALID_ENVELOPE", "missing_type_or_payload");
        const std::string type = j["type"].get<std::string>();
        const auto& pl = j["payload"];
        std::string req_sid;
        if (!OptSessionId(pl, req_sid)) return err_rep(cid, "INVALID_PAYLOAD", "invalid_session_id");
        ScopedReqSessionId scoped_sid(req_sid);
        if (cfg_.simulated_delay_ms > 0u) std::this_thread::sleep_for(std::chrono::milliseconds(cfg_.simulated_delay_ms));
        if (type == "PING") return MakeReply("PONG", cid, ts_ms, {{"ok", true}, {"status", "PONG"}});
        if (type == "GET_WORLD_SNAPSHOT") {
            bool keep_ts = false;
            if (!OptBool(pl, "preserve_timestamp", false, keep_ts)) return err_rep(cid, "INVALID_PAYLOAD", "invalid_preserve_timestamp");
            if (!keep_ts && !freeze_world_ts_ && current_world_.IsValid())
                (void)scene_graph::WorldSnapshot::BuildValidated(now_ns, current_world_.SceneRevision(), current_world_.Producer(), current_world_.Frames(), current_world_.Obstacles(), current_world_);
            nlohmann::json body = {{"ok", true}, {"world_snapshot", CurrentWorldJsonForReply(this, current_world_)}};
            { std::lock_guard<std::mutex> lk(g_world_sync_mtx); if (const auto it = g_world_sync_states.find(this); it != g_world_sync_states.end() && it->second.has_teaching_world) { body["world_id"] = it->second.world_id; body["calibration_revision"] = it->second.calibration_revision; body["snapshot_sha256"] = it->second.snapshot_sha256; } }
            return MakeReply("WORLD_SNAPSHOT", cid, ts_ms, std::move(body));
        }
        if (type == "SET_WORLD_SNAPSHOT") {
            const bool has_teach_keys = pl.contains("world_id") || pl.contains("expected_world_id") || pl.contains("calibration_revision") || pl.contains("expected_calibration_revision") ||
                pl.contains("snapshot_sha256") || pl.contains("expected_snapshot_sha256") || pl.contains("expected_scene_revision") ||
                pl.contains("scene_revision") || pl.contains("teaching_sync") || pl.contains("clock_domain");
            std::string world_kind;
            if (pl.contains("world_kind")) {
                if (!ReqStr(pl, "world_kind", world_kind) || (world_kind != "sim" && world_kind != "belief")) return err_rep(cid, "INVALID_PAYLOAD", "invalid_world_kind");
                if (has_teach_keys && world_kind == "belief") return err_rep(cid, "BELIEF_WORLD_WRITE_FORBIDDEN", "teaching_belief_world_write_forbidden");
            }
            bool belief_locked = false;
            { std::lock_guard<std::mutex> lk(g_world_sync_mtx); if (const auto it = g_world_sync_states.find(this); it != g_world_sync_states.end()) belief_locked = it->second.belief_world_active; }
            if (belief_locked && world_kind != "belief") return err_rep(cid, "BELIEF_WORLD_WRITE_FORBIDDEN", "cannot_overwrite_active_belief_world");
            if (has_teach_keys || world_kind == "sim") {
                if (!HasOnlyAllowedTeachingSyncKeys(pl)) return err_rep(cid, "INVALID_PAYLOAD", "unknown_teaching_sync_field");
                bool t_flag = true, freeze_ts = true; std::string world_id, exp_wid, clk_dom; uint64_t cal_rev = 0ULL, exp_cal = 0ULL, ws_ts = 0ULL, ws_rev = 0ULL;
                if (pl.contains("teaching_sync") && (!OptBool(pl, "teaching_sync", true, t_flag) || !t_flag)) return err_rep(cid, "INVALID_PAYLOAD", "invalid_teaching_sync_flag");
                if (pl.contains("clock_domain")) { if (!ReqStr(pl, "clock_domain", clk_dom) || (clk_dom != "SIMULATION" && clk_dom != "MONOTONIC")) return err_rep(cid, "INVALID_PAYLOAD", "invalid_clock_domain"); if (world_kind == "sim" && clk_dom != "SIMULATION") return err_rep(cid, "WORLD_CLOCK_MISMATCH", "sim_world_requires_simulation_clock_domain"); }
                if (!OptBool(pl, "freeze_timestamp", true, freeze_ts) || !freeze_ts) return err_rep(cid, "INVALID_PAYLOAD", "teaching_world_requires_freeze_timestamp");
                if (!ReqStr(pl, "world_id", world_id) || !contracts::IsSafePerceptionId(world_id)) return err_rep(cid, "INVALID_PAYLOAD", "invalid_world_id");
                if (pl.contains("expected_world_id")) { if (!ReqStr(pl, "expected_world_id", exp_wid) || !contracts::IsSafePerceptionId(exp_wid)) return err_rep(cid, "INVALID_PAYLOAD", "invalid_expected_world_id"); if (exp_wid != world_id) return err_rep(cid, "WORLD_ID_MISMATCH", "world_id_mismatch"); }
                if (!ReqStrictPosU64(pl, "calibration_revision", cal_rev)) return err_rep(cid, "INVALID_PAYLOAD", "invalid_calibration_revision");
                if (pl.contains("expected_calibration_revision")) { if (!ReqStrictPosU64(pl, "expected_calibration_revision", exp_cal)) return err_rep(cid, "INVALID_PAYLOAD", "invalid_expected_calibration_revision"); if (exp_cal != cal_rev) return err_rep(cid, "CALIBRATION_REVISION_MISMATCH", "calibration_revision_mismatch"); }
                const bool has_obj = pl.contains("world_snapshot"), has_str = pl.contains("world_snapshot_json");
                if (has_obj == has_str) return err_rep(cid, "INVALID_PAYLOAD", "exact_one_world_snapshot_field_required");
                nlohmann::json ws_parsed{}; const nlohmann::json* ws_ptr = nullptr;
                if (has_obj) { if (!pl["world_snapshot"].is_object()) return err_rep(cid, "INVALID_PAYLOAD", "world_snapshot_not_object"); ws_ptr = &pl["world_snapshot"]; }
                else if (!pl["world_snapshot_json"].is_string() || !ParseStrictNoDupJson(pl["world_snapshot_json"].get<std::string>(), ws_parsed) || !ws_parsed.is_object()) return err_rep(cid, "MALFORMED_JSON", "invalid_world_snapshot_json");
                else ws_ptr = &ws_parsed;
                const auto& ws_obj = *ws_ptr;
                if (!HasClosedWorldSnapshotKeys(ws_obj) || !ReqStrictPosU64(ws_obj, "ts_ns", ws_ts) || !ReqStrictPosU64(ws_obj, "scene_revision", ws_rev)) return err_rep(cid, "INVALID_PAYLOAD", "invalid_teaching_world_snapshot_schema");
                if (ws_obj["obstacles"].empty()) return err_rep(cid, "EMPTY_WORLD_OBSTACLES", "teaching_world_requires_non_empty_obstacles");
                for (const char* rk : {"scene_revision", "expected_scene_revision"}) { if (!pl.contains(rk)) continue; uint64_t exp_rev = 0ULL; if (!ReqStrictPosU64(pl, rk, exp_rev)) return err_rep(cid, "INVALID_PAYLOAD", "invalid_expected_scene_revision"); if (exp_rev != ws_rev) return err_rep(cid, "SCENE_REVISION_MISMATCH", "scene_revision_mismatch"); }
                for (const char* sk : {"snapshot_sha256", "expected_snapshot_sha256"}) { if (!pl.contains(sk)) continue; std::string exp_sha; if (!ReqStr(pl, sk, exp_sha) || !ModelRegistry::IsValidSha256Hex(exp_sha)) return err_rep(cid, "INVALID_PAYLOAD", "invalid_expected_snapshot_sha256"); }
                std::string canon_ws = ws_obj.dump(-1, ' ', false, nlohmann::json::error_handler_t::strict);
                const std::string snap_sha = ComputeSha256Hex(canon_ws);
                for (const char* sk : {"snapshot_sha256", "expected_snapshot_sha256"}) { if (pl.contains(sk) && pl[sk].get_ref<const std::string&>() != snap_sha) return err_rep(cid, "SNAPSHOT_HASH_MISMATCH", "world_snapshot_sha256_mismatch"); }
                scene_graph::WorldSnapshot next{};
                if (const auto st = scene_graph::WorldSnapshot::FromJsonString(canon_ws, next); st != contracts::PerceptionStatus::OK) return err_rep(cid, contracts::ToString(st), "world_snapshot_validation_failed");
                TeachingWorldSyncState next_st{true, false, world_id, snap_sha, std::move(canon_ws), next.SceneRevision(), cal_rev};
                { std::lock_guard<std::mutex> lk(g_world_sync_mtx); g_world_sync_states[this] = std::move(next_st); }
                current_world_ = std::move(next); freeze_world_ts_ = true;
                return MakeReply("WORLD_SNAPSHOT_ACK", cid, ts_ms, {{"ok", true}, {"world_id", world_id}, {"scene_revision", current_world_.SceneRevision()}, {"snapshot_sha256", snap_sha}, {"calibration_revision", cal_rev}});
            }
            const bool is_belief = (world_kind == "belief");
            bool freeze_ts = is_belief; std::string ws_str;
            if (!OptBool(pl, "freeze_timestamp", is_belief, freeze_ts) || (is_belief && !freeze_ts)) return err_rep(cid, "INVALID_PAYLOAD", "invalid_freeze_timestamp");
            if (pl.contains("world_snapshot") && pl["world_snapshot"].is_object() && !pl.contains("world_snapshot_json")) ws_str = pl["world_snapshot"].dump();
            else if (pl.contains("world_snapshot_json") && pl["world_snapshot_json"].is_string() && !pl.contains("world_snapshot")) {
                if (is_belief) { nlohmann::json bws{}; if (!ParseStrictNoDupJson(pl["world_snapshot_json"].get<std::string>(), bws) || !bws.is_object()) return err_rep(cid, "MALFORMED_JSON", "invalid_world_snapshot_json"); ws_str = bws.dump(); }
                else ws_str = pl["world_snapshot_json"].get<std::string>();
            } else return err_rep(cid, "INVALID_PAYLOAD", "missing_world_snapshot");
            scene_graph::WorldSnapshot next{};
            if (const auto st = scene_graph::WorldSnapshot::FromJsonString(ws_str, next); st != contracts::PerceptionStatus::OK)
                return err_rep(cid, contracts::ToString(st), "world_snapshot_validation_failed");
            if (is_belief && next.Producer() == "sim_fixture") return err_rep(cid, "BELIEF_WORLD_WRITE_FORBIDDEN", "sim_fixture_cannot_write_belief_world");
            TeachingWorldSyncState next_st{false, belief_locked || is_belief, {}, {}, {}, next.SceneRevision(), 0ULL};
            { std::lock_guard<std::mutex> lk(g_world_sync_mtx); g_world_sync_states[this] = std::move(next_st); }
            current_world_ = std::move(next); freeze_world_ts_ = freeze_ts;
            return MakeReply("WORLD_SNAPSHOT_ACK", cid, ts_ms, {{"ok", true}, {"scene_revision", current_world_.SceneRevision()}});
        }
        if (type == "SET_SENSOR_CALIBRATION") {
            std::array<double, 16> t_fs{}, inv_tmp{}; double err = 0.0; std::string cal_id;
            if (!pl.contains("T_flange_sensor") || !OptFiniteArr<16>(pl, "T_flange_sensor", t_fs) || !OptStr(pl, "calibration_id", "handeye_active", cal_id) || !contracts::IsSafePerceptionId(cal_id))
                return err_rep(cid, "INVALID_PAYLOAD", "invalid_sensor_calibration_payload");
            if (!scene_graph::VerifyRigidTransformSE3(t_fs, inv_tmp, err))
                return err_rep(cid, "INVALID_TRANSFORM", "T_flange_sensor_not_proper_se3");
            sensor_calib_T_flange_sensor_ = t_fs; sensor_calib_id_ = cal_id; ++sensor_calib_rev_;
            { std::lock_guard<std::mutex> lk(g_laser_mtx); laser::LaserTrackerConfig lcfg{}; lcfg.T_flange_sensor = t_fs; (void)g_laser_trackers[this].Configure(lcfg); }
            return MakeReply("SENSOR_CALIBRATION_ACK", cid, ts_ms, {{"ok", true}, {"calibration_id", sensor_calib_id_}, {"revision", sensor_calib_rev_}, {"T_flange_sensor", sensor_calib_T_flange_sensor_}});
        }
        if (type == "GET_SENSOR_CALIBRATION")
            return MakeReply("SENSOR_CALIBRATION", cid, ts_ms, {{"ok", true}, {"calibration_id", sensor_calib_id_}, {"revision", sensor_calib_rev_}, {"T_flange_sensor", sensor_calib_T_flange_sensor_}});
        if (type == "ANALYZE_CURVED_GROOVE") {
            return shadow_runner_.WithD9Lock(now_ns, [&](uint64_t d9_ts) {
                last_mono_ns_ = std::max(last_mono_ns_, d9_ts);
                return pose_est::HandleAnalyzeCurvedGrooveIpc(pl.dump(-1, ' ', false, nlohmann::json::error_handler_t::replace), cid, ts_ms, d9_ts, cfg_.data_dir, sensor_calib_T_flange_sensor_, sensor_calib_id_, registry_, freeze_world_ts_, current_world_, proposal_seq_, out_log_ok);
            });
        }
        if (type == "INSPECT_WELD_BEAD") {
            return shadow_runner_.WithD9Lock(now_ns, [&](uint64_t d9_ts) {
                last_mono_ns_ = std::max(last_mono_ns_, d9_ts);
                return pose_est::HandleInspectWeldBeadIpc(pl.dump(-1, ' ', false, nlohmann::json::error_handler_t::replace), cid, ts_ms, d9_ts, cfg_.data_dir, sensor_calib_T_flange_sensor_, sensor_calib_id_, registry_, freeze_world_ts_, current_world_, proposal_seq_, out_log_ok);
            });
        }
        if (type == "EXTRACT_CAD_SEAMS") {
            std::string wp_frame; bool keep_ts = false, use_canary = false;
            if (!OptStr(pl, "workpiece_frame_id", "workpiece", wp_frame) || !OptBool(pl, "preserve_world_ts", false, keep_ts) || !OptBool(pl, "use_canary", false, use_canary))
                return err_rep(cid, "INVALID_PAYLOAD", "invalid_extract_cad_seams_args");
            if (!contracts::IsSafePerceptionId(wp_frame) || wp_frame == "base") return err_rep(cid, "INVALID_FRAME_GRAPH", "invalid_workpiece_frame_id");
            if (use_canary && !registry_.HasCanary()) return err_rep(cid, "NOT_FOUND", "no_canary_model_registered");
            const ModelCard& card = use_canary ? registry_.CanaryModel() : registry_.ActiveModel();
            std::array<double, 16> t_base_wp{};
            if (!current_world_.ResolveTransformFromBase(wp_frame, t_base_wp)) return err_rep(cid, "INVALID_FRAME_GRAPH", "workpiece_frame_not_in_world_snapshot");
            pose_est::CadSeamProposalBatch batch{}; std::string rep_json, ec, ed;
            const auto stl_dir = cfg_.data_dir.empty() ? std::filesystem::path{} : (cfg_.data_dir / "cad_assets");
            if (!pose_est::HandleExtractCadSeamsPayload(pl.dump(-1, ' ', false, nlohmann::json::error_handler_t::replace), stl_dir, t_base_wp, now_ns, current_world_.SceneRevision(), proposal_seq_ + 1ULL, wp_frame, card.model_version, card.manifest_sha256, use_canary ? "canary" : "active", batch, rep_json, ec, ed))
                return err_rep(cid, ec.c_str(), ed);
            const auto rep_doc = nlohmann::json::parse(rep_json, nullptr, false);
            if (rep_doc.is_discarded()) return err_rep(cid, "PARSE_ERROR", "cad_proposal_serialize_failed");
            ++proposal_seq_; if (!keep_ts && !freeze_world_ts_) (void)scene_graph::WorldSnapshot::BuildValidated(now_ns, current_world_.SceneRevision(), current_world_.Producer(), current_world_.Frames(), current_world_.Obstacles(), current_world_);
            if (!AppendD9CadRecord(batch)) { out_log_ok = false; return err_rep(cid, "LOG_ERROR", "d9_log_write_failed"); }
            return MakeReply("CAD_SEAM_PROPOSALS", cid, ts_ms, {{"ok", true}, {"cad_seam_proposals", rep_doc}, {"world_snapshot", CurrentWorldJsonForReply(this, current_world_)}});
        }
        if (type == "LOCATE_WORKPIECE_6D") {
            std::string wp_frame; bool keep_ts = false, use_canary = false;
            double cad_l = 120.0, cad_w = 80.0, cad_h = 60.0, spec_ratio = 0.20, noise_sig = 0.08;
            std::array<double, 3> syn_xyz{0.0, 0.0, 0.0}, syn_rpy{0.0, 0.0, 0.0};
            if (!OptStr(pl, "workpiece_frame_id", "workpiece", wp_frame) || !OptBool(pl, "preserve_world_ts", false, keep_ts) ||
                !OptBool(pl, "use_canary", false, use_canary) || !OptFinite(pl, "cad_length_mm", 120.0, cad_l) ||
                !OptFinite(pl, "cad_width_mm", 80.0, cad_w) || !OptFinite(pl, "cad_height_mm", 60.0, cad_h) ||
                cad_l < 20.0 || cad_l > 1000.0 || cad_w < 20.0 || cad_w > 1000.0 || cad_h < 20.0 || cad_h > 1000.0 ||
                !OptFinite(pl, "specular_outlier_ratio", 0.20, spec_ratio) || spec_ratio < 0.0 || spec_ratio > 0.45 ||
                !OptFinite(pl, "noise_sigma_mm", 0.08, noise_sig) || noise_sig < 0.0 || noise_sig > 50.0 ||
                !OptFiniteArr<3>(pl, "synthetic_offset_xyz_mm", syn_xyz) || !OptFiniteArr<3>(pl, "synthetic_offset_rpy_deg", syn_rpy))
                return err_rep(cid, "INVALID_PAYLOAD", "invalid_locate_workpiece_6d_args");
            if (!contracts::IsSafePerceptionId(wp_frame) || wp_frame == "base") return err_rep(cid, "INVALID_FRAME_GRAPH", "invalid_workpiece_frame_id");
            if (use_canary && !registry_.HasCanary()) return err_rep(cid, "NOT_FOUND", "no_canary_model_registered");
            const ModelCard& card = use_canary ? registry_.CanaryModel() : registry_.ActiveModel();
            std::array<double, 16> t_base_wp_init{};
            if (!current_world_.ResolveTransformFromBase(wp_frame, t_base_wp_init)) return err_rep(cid, "INVALID_FRAME_GRAPH", "workpiece_frame_not_in_world_snapshot");
            if (!keep_ts && !freeze_world_ts_)
                (void)scene_graph::WorldSnapshot::BuildValidated(now_ns, current_world_.SceneRevision(), current_world_.Producer(), current_world_.Frames(), current_world_.Obstacles(), current_world_);
            const auto cad = pose_est::BuildDefaultLBracketCadModel(cad_l, cad_w, cad_h);
            if (cad.empty()) return err_rep(cid, "INVALID_PAYLOAD", "invalid_cad_dimensions");
            std::vector<std::array<double, 3>> ref_seam{{15.0, 0.0, 0.0}, {std::max(25.0, cad_l - 15.0), 0.0, 0.0}};
            if (pl.contains("reference_seam_wp_mm") && (!ParsePts3(pl["reference_seam_wp_mm"], ref_seam) || ref_seam.size() < 2u))
                return err_rep(cid, "INVALID_PAYLOAD", "invalid_reference_seam_wp_mm");
            std::vector<std::array<double, 3>> scan_pts;
            if (pl.contains("scan_points_base_mm")) {
                if (!ParsePts3(pl["scan_points_base_mm"], scan_pts)) return err_rep(cid, "INVALID_PAYLOAD", "invalid_scan_points_base_mm");
            } else if (pl.contains("laser_profiles") || pl.contains("T_base_flange_seq")) {
                if (!pl.contains("laser_profiles") || !pl["laser_profiles"].is_array() || !pl.contains("T_base_flange_seq") || !pl["T_base_flange_seq"].is_array() ||
                    pl["laser_profiles"].size() != pl["T_base_flange_seq"].size() || pl["laser_profiles"].empty() || pl["laser_profiles"].size() > 512u)
                    return err_rep(cid, "INVALID_PAYLOAD", "invalid_laser_profiles_seq");
                std::vector<laser::LaserProfile2D> lprofs(pl["laser_profiles"].size());
                std::vector<std::array<double, 16>> lseq(pl["laser_profiles"].size());
                for (std::size_t i = 0; i < lprofs.size(); ++i) {
                    const auto& mf = pl["T_base_flange_seq"][i];
                    if (!pl["laser_profiles"][i].is_array() || !mf.is_array() || mf.size() != 16u) return err_rep(cid, "INVALID_PAYLOAD", "bad_flange_or_profile");
                    for (std::size_t m = 0; m < 16u; ++m) { if (!mf[m].is_number() || !std::isfinite(mf[m].get<double>())) return err_rep(cid, "INVALID_PAYLOAD", "bad_flange_pose"); lseq[i][m] = mf[m].get<double>(); }
                    for (const auto& xz : pl["laser_profiles"][i]) {
                        if (!xz.is_array() || xz.size() != 2u || !xz[0].is_number() || !xz[1].is_number()) return err_rep(cid, "INVALID_PAYLOAD", "bad_laser_pt");
                        lprofs[i].points.push_back({xz[0].get<double>(), xz[1].get<double>(), 1.0, true});
                    }
                }
                const auto sst = pose_est::StitchCalibratedLaserProfiles(lprofs, lseq, sensor_calib_T_flange_sensor_, scan_pts);
                if (sst != contracts::PerceptionStatus::OK) return err_rep(cid, contracts::ToString(sst), "stitch_profiles_failed");
            } else {
                const auto t_true = scene_graph::MultiplySE3(t_base_wp_init, PoseFromXyzRpyDeg(syn_xyz, syn_rpy));
                scan_pts = pose_est::GenerateSyntheticWorkpieceScan6D(cad, t_true, noise_sig, spec_ratio, 0xB16030ULL + proposal_seq_);
            }
            pose_est::WorkpiecePoseConfig pcfg{}; pcfg.voxel_size_mm = 1.0;
            pose_est::WorkpiecePoseProposal prop{};
            prop.proposal_id = "wp6d_" + std::to_string(++proposal_seq_); prop.workpiece_frame_id = wp_frame;
            prop.ts_ns = now_ns; prop.scene_revision = current_world_.SceneRevision();
            prop.model_id = use_canary ? card.model_id : "icp_point_to_plane_6d_v1";
            prop.model_version = card.model_version; prop.model_sha256 = card.manifest_sha256; prop.rollout_lane = use_canary ? "canary" : "active";
            const auto st = pose_est::EstimateWorkpiecePose6D(cad, scan_pts, t_base_wp_init, ref_seam, pcfg, prop);
            if (st != contracts::PerceptionStatus::OK) return err_rep(cid, contracts::ToString(st), "workpiece_pose_6d_failed");
            if (!AppendD9PoseRecord(prop)) { out_log_ok = false; return err_rep(cid, "LOG_ERROR", "d9_log_write_failed"); }
            if (!use_canary && shadow_runner_.IsEnabled() && registry_.HasCanary()) (void)shadow_runner_.SubmitPose6D({shadow_runner_.CurrentEpoch(), current_world_.SceneRevision(), prop.proposal_id, wp_frame, req_sid, card, registry_.CanaryModel(), prop.T_base_workpiece, t_base_wp_init, cad, scan_pts, ref_seam});
            return MakeReply("WORKPIECE_POSE_PROPOSAL", cid, ts_ms, {{"ok", true}, {"workpiece_pose_proposal", {
                {"proposal_id", prop.proposal_id}, {"workpiece_frame_id", prop.workpiece_frame_id}, {"review_status", "proposal"}, {"model_id", prop.model_id}, {"model_version", prop.model_version}, {"model_sha256", prop.model_sha256},
                {"rollout_lane", prop.rollout_lane}, {"ts_ns", prop.ts_ns}, {"scene_revision", prop.scene_revision}, {"sensor_calibration_id", sensor_calib_id_}, {"T_base_workpiece", prop.T_base_workpiece},
                {"rms_residual_mm", prop.rms_residual_mm}, {"icp_rms_mm", prop.rms_residual_mm}, {"inlier_ratio", prop.inlier_ratio}, {"confidence", prop.confidence}, {"inference_ms", prop.inference_ms}, {"latency_ms", prop.inference_ms},
                {"iterations_used", prop.iterations_used}, {"seam_points_wp_mm", prop.seam_points_wp_mm}, {"localized_seam_base_mm", prop.localized_seam_base_mm}}}, {"world_snapshot", CurrentWorldJsonForReply(this, current_world_)}});
        }
        if (type == "SCAN_EXTRACT_SEAM") {
            std::vector<std::array<double, 3>> cloud; std::string preset = "fillet_clean"; double seam_len = 24.0;
            const bool is_laser_preset = !pl.contains("points_wp_mm") && OptStr(pl, "fixture_preset", "fillet_clean", preset) &&
                                         (preset == "laser_v_groove" || preset == "laser_fillet" || preset == "laser_lap");
            if (pl.contains("points_wp_mm")) {
                if (!ParsePts3(pl["points_wp_mm"], cloud)) return err_rep(cid, "INVALID_PAYLOAD", "malformed_points_wp_mm");
            } else if (!is_laser_preset) {
                if (!OptStr(pl, "fixture_preset", "fillet_clean", preset) || !OptFinite(pl, "seam_length_mm", 24.0, seam_len) || seam_len < 5.0 || seam_len > 5000.0)
                    return err_rep(cid, "INVALID_PAYLOAD", "invalid_scan_preset_args");
                if (preset == "fillet_clean") cloud = pose_est::GenerateSyntheticFilletScan(seam_len, 0.12, 52, 8, 0x5CA101ULL + proposal_seq_);
                else if (preset == "degenerate_flat") { for (int k = 0; k < 48; ++k) cloud.push_back({static_cast<double>(k), 5.0, 0.0}); }
                else return err_rep(cid, "INVALID_PAYLOAD", "unknown_fixture_preset");
            } else if (!OptFinite(pl, "seam_length_mm", 24.0, seam_len) || seam_len < 5.0 || seam_len > 5000.0) {
                return err_rep(cid, "INVALID_PAYLOAD", "invalid_laser_scan_length");
            }
            std::string wp_frame; bool keep_ts = false, use_canary = false;
            if (!OptStr(pl, "workpiece_frame_id", "workpiece", wp_frame) || !OptBool(pl, "preserve_world_ts", false, keep_ts) || !OptBool(pl, "use_canary", false, use_canary))
                return err_rep(cid, "INVALID_PAYLOAD", "invalid_workpiece_frame_args");
            if (!contracts::IsSafePerceptionId(wp_frame) || wp_frame == "base") return err_rep(cid, "INVALID_FRAME_GRAPH", "invalid_workpiece_frame_id");
            if (use_canary && !registry_.HasCanary()) return err_rep(cid, "NOT_FOUND", "no_canary_model_registered");
            const ModelCard& card = use_canary ? registry_.CanaryModel() : registry_.ActiveModel();
            std::array<double, 16> t_base_wp{}, inv_fs{}; double err_fs = 0.0;
            if (!current_world_.ResolveTransformFromBase(wp_frame, t_base_wp)) return err_rep(cid, "INVALID_FRAME_GRAPH", "workpiece_frame_not_in_world_snapshot");
            (void)scene_graph::VerifyRigidTransformSE3(sensor_calib_T_flange_sensor_, inv_fs, err_fs);
            if (!keep_ts && !freeze_world_ts_)
                (void)scene_graph::WorldSnapshot::BuildValidated(now_ns, current_world_.SceneRevision(), current_world_.Producer(), current_world_.Frames(), current_world_.Obstacles(), current_world_);
            contracts::SeamProposal prop{};
            prop.proposal_id = "prop_" + std::to_string(++proposal_seq_); prop.workpiece_frame_id = wp_frame; prop.ts_ns = now_ns;
            prop.scene_revision = current_world_.SceneRevision(); prop.scan_revision = proposal_seq_; prop.T_base_workpiece = t_base_wp;
            prop.model_id = is_laser_preset ? "laser_profile_ransac_v1" : card.model_id;
            prop.model_version = card.model_version; prop.model_sha256 = card.manifest_sha256; prop.rollout_lane = use_canary ? "canary" : "active";
            contracts::PerceptionStatus st = contracts::PerceptionStatus::OK;
            if (is_laser_preset) {
                const auto jt = (preset == "laser_lap") ? laser::LaserJointType::LAP_JOINT
                              : ((preset == "laser_fillet") ? laser::LaserJointType::FILLET_JOINT : laser::LaserJointType::V_GROOVE);
                laser::LaserTrackerConfig lcfg{}; lcfg.expected_joint = jt; lcfg.rng_seed = card.params.rng_seed + proposal_seq_; lcfg.T_flange_sensor = sensor_calib_T_flange_sensor_;
                std::vector<laser::LaserProfile2D> profs; std::vector<std::array<double, 16>> t_bfs;
                for (int s = 0; s < 6; ++s) {
                    profs.push_back(laser::GenerateSyntheticLaserProfile(jt, now_ns + static_cast<uint64_t>(s) * 1000000ULL, 0.0, 0.0, 0.05, 0x700ULL + s));
                    const auto t_bs = scene_graph::MultiplySE3(t_base_wp, {1, 0, 0, 0.0, 0, 1, 0, seam_len * static_cast<double>(s) / 5.0, 0, 0, 1, 0.0, 0, 0, 0, 1});
                    t_bfs.push_back(scene_graph::MultiplySE3(t_bs, inv_fs));
                }
                st = laser::BuildSeamProposalFromLaserScan(profs, t_bfs, t_base_wp, lcfg, prop);
            } else {
                st = pose_est::ExtractPlanarFilletSeam(cloud, card.params, prop);
            }
            if (st != contracts::PerceptionStatus::OK) return err_rep(cid, contracts::ToString(st), "seam_extraction_failed");
            if (!AppendD9PredictionRecord(prop)) { out_log_ok = false; return err_rep(cid, "LOG_ERROR", "d9_log_write_failed"); }
            if (!use_canary && !is_laser_preset && shadow_runner_.IsEnabled() && registry_.HasCanary()) (void)shadow_runner_.SubmitSeam({shadow_runner_.CurrentEpoch(), current_world_.SceneRevision(), prop.proposal_id, wp_frame, req_sid, card, registry_.CanaryModel(), t_base_wp, prop, cloud});
            auto sp_json = nlohmann::json::parse(pose_est::SerializeSeamProposalJson(prop));
            sp_json["model_sha256"] = prop.model_sha256; sp_json["rollout_lane"] = prop.rollout_lane;
            return MakeReply("SEAM_PROPOSAL", cid, ts_ms, {{"ok", true}, {"seam_proposal", std::move(sp_json)},
                                                           {"world_snapshot", CurrentWorldJsonForReply(this, current_world_)}});
        }
        if (type == "LASER_PROFILE_TRACK") {
            uint64_t prof_ts = now_ns;
            if (pl.contains("ts_ns") && (!ReqU64(pl, "ts_ns", prof_ts) || prof_ts == 0ULL || prof_ts > 0x7FFFFFFFFFFFFFFFULL))
                return err_rep(cid, "INVALID_PAYLOAD", "invalid_ts_ns");
            double rx = 0.0, rz = 0.0, nom_x = 0.0, nom_z = 0.0; bool do_reset = false; std::string jpreset;
            std::array<double, 16> t_bf{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
            if (!OptFinite(pl, "root_x_mm", 0.0, rx) || !OptFinite(pl, "root_z_mm", 0.0, rz) ||
                !OptFinite(pl, "nominal_x_mm", 0.0, nom_x) || !OptFinite(pl, "nominal_z_mm", 0.0, nom_z) ||
                std::abs(rx) > 1.0e5 || std::abs(rz) > 1.0e5 || std::abs(nom_x) > 1.0e5 || std::abs(nom_z) > 1.0e5 ||
                !OptBool(pl, "reset_tracker", false, do_reset) || !OptStr(pl, "joint_preset", "v_groove", jpreset) ||
                (jpreset != "v_groove" && jpreset != "lap" && jpreset != "fillet" && jpreset != "auto") || !OptFiniteArr<16>(pl, "T_base_flange", t_bf))
                return err_rep(cid, "INVALID_PAYLOAD", "invalid_laser_track_args");
            const auto jt = (jpreset == "auto") ? laser::LaserJointType::AUTO
                          : ((jpreset == "lap") ? laser::LaserJointType::LAP_JOINT
                                                : ((jpreset == "fillet") ? laser::LaserJointType::FILLET_JOINT : laser::LaserJointType::V_GROOVE));
            laser::LaserProfile2D prof{prof_ts, "laser_sensor", {}};
            if (pl.contains("points_xz_mm")) {
                if (!pl["points_xz_mm"].is_array() || pl["points_xz_mm"].size() > 65536u) return err_rep(cid, "INVALID_PAYLOAD", "points_xz_mm_not_array");
                for (const auto& pt : pl["points_xz_mm"]) {
                    if (!pt.is_array() || (pt.size() != 2u && pt.size() != 3u) || !pt[0].is_number() || !pt[1].is_number() || (pt.size() == 3u && !pt[2].is_number()))
                        return err_rep(cid, "INVALID_PAYLOAD", "bad_profile_point");
                    const double px = pt[0].get<double>(), pz = pt[1].get<double>(), pi = (pt.size() == 3u) ? pt[2].get<double>() : 1.0;
                    if (!std::isfinite(px) || !std::isfinite(pz) || !std::isfinite(pi) || std::abs(px) > 1.0e5 || std::abs(pz) > 1.0e5 || pi < 0.0 || pi > 1.0e6)
                        return err_rep(cid, "INVALID_PAYLOAD", "nonfinite_profile_point");
                    prof.points.push_back({px, pz, pi, true});
                }
            } else {
                prof = laser::GenerateSyntheticLaserProfile((jt == laser::LaserJointType::AUTO) ? laser::LaserJointType::V_GROOVE : jt, prof_ts, rx, rz, 0.05, 0x880ULL + proposal_seq_);
            }
            laser::BoundedSeamOffsetProposal out_p{}; contracts::PerceptionStatus st;
            { std::lock_guard<std::mutex> lk(g_laser_mtx); auto& trk = g_laser_trackers[this]; if (do_reset) trk.Reset(); (void)trk.SetExpectedJoint(jt); st = trk.Step(prof, t_bf, nom_x, nom_z, out_p); }
            if (st != contracts::PerceptionStatus::OK) return err_rep(cid, contracts::ToString(st), "laser_track_step_failed");
            contracts::SeamProposal d9{}; d9.proposal_id = "ltrk_" + std::to_string(++proposal_seq_); d9.ts_ns = now_ns; d9.workpiece_frame_id = "base";
            d9.scene_revision = current_world_.SceneRevision(); d9.model_id = "laser_kalman_tracker_v1"; d9.model_version = registry_.ActiveModel().model_version;
            d9.model_sha256 = registry_.ActiveModel().manifest_sha256; d9.confidence = out_p.confidence; d9.seam_points_wp_mm = {out_p.seam_point_base_mm};
            if (!AppendD9PredictionRecord(d9)) { out_log_ok = false; return err_rep(cid, "LOG_ERROR", "d9_log_write_failed"); }
            return MakeReply("LASER_TRACK_PROPOSAL", cid, ts_ms, {{"ok", true}, {"proposal", {
                {"ts_ns", out_p.ts_ns}, {"valid", out_p.valid}, {"tracking_lost", out_p.tracking_lost}, {"clamped", out_p.clamped},
                {"review_status", out_p.review_status}, {"lateral_offset_mm", out_p.lateral_offset_mm}, {"height_offset_mm", out_p.height_offset_mm},
                {"vel_x_mm_s", out_p.vel_x_mm_s}, {"vel_z_mm_s", out_p.vel_z_mm_s}, {"seam_point_base_mm", out_p.seam_point_base_mm},
                {"confidence", out_p.confidence}, {"lost_frames", out_p.lost_frames}}}});
        }
        if (type == "GET_MODEL_REGISTRY") return MakeReply("MODEL_REGISTRY", cid, ts_ms, RegistryPayloadJson(registry_, shadow_runner_.Stats()));
        if (type == "GET_CANARY_SHADOW_STATE") return MakeReply("CANARY_SHADOW_STATE", cid, ts_ms, ShadowStateJson(shadow_runner_.Stats(), registry_.HasCanary()));
        if (type == "SET_CANARY_SHADOW_MODE") {
            if (!pl.contains("enabled") || !pl["enabled"].is_boolean()) return err_rep(cid, "INVALID_PAYLOAD", "missing_enabled_bool");
            uint64_t bms = shadow_runner_.Stats().budget_ms;
            if ((pl.contains("budget_ms") && !ReqU64(pl, "budget_ms", bms)) || !shadow_runner_.SetMode(pl["enabled"].get<bool>(), bms)) return err_rep(cid, "INVALID_PAYLOAD", "invalid_budget_ms");
            return MakeReply("CANARY_SHADOW_MODE_UPDATED", cid, ts_ms, ShadowStateJson(shadow_runner_.Stats(), registry_.HasCanary()));
        }
        if (type == "SUBMIT_SHADOW_POLICY_CHUNK") {
            return HandleSubmitShadowPolicyChunkIpc(
                pl.dump(-1, ' ', false, nlohmann::json::error_handler_t::replace),
                cid, ts_ms, current_world_.SceneRevision(), req_sid, shadow_runner_);
        }
        if (type == "REGISTER_CANARY_MODEL") {
            ModelCard c{}; uint64_t min_inl = 0, iters = 0, seed = 0;
            if (!ReqStr(pl, "model_id", c.model_id) || !ReqStr(pl, "model_version", c.model_version) || !ReqStr(pl, "manifest_sha256", c.manifest_sha256) || !ReqStr(pl, "validation_report_sha256", c.validation_report_sha256) ||
                !pl.contains("safety_regression_passed") || !pl["safety_regression_passed"].is_boolean() || !ReqFinite(pl, "holdout_rms_mm", c.holdout_rms_mm) || !ReqFinite(pl, "holdout_intervention_rate", c.holdout_intervention_rate) ||
                !pl.contains("params") || !pl["params"].is_object() || !ReqFinite(pl["params"], "inlier_threshold_mm", c.params.inlier_threshold_mm) || !ReqFinite(pl["params"], "min_dihedral_deg", c.params.min_dihedral_deg) ||
                !ReqFinite(pl["params"], "min_seam_length_mm", c.params.min_seam_length_mm) || !ReqU64(pl["params"], "min_plane_inliers", min_inl) || !ReqU64(pl["params"], "ransac_iterations", iters) ||
                !ReqU64(pl["params"], "rng_seed", seed) || iters > 0xFFFFFFFFULL || min_inl > 65536ULL)
                return err_rep(cid, "INVALID_PAYLOAD", "invalid_canary_model_card");
            c.safety_regression_passed = pl["safety_regression_passed"].get<bool>(); c.params.min_plane_inliers = static_cast<std::size_t>(min_inl); c.params.ransac_iterations = static_cast<uint32_t>(iters); c.params.rng_seed = seed;
            if (const auto rs = registry_.RegisterCanary(c); rs != RegistryStatus::OK) return err_rep(cid, ToString(rs), "register_canary_failed");
            shadow_runner_.BumpEpochAndDiscardPending(); return MakeReply("CANARY_MODEL_REGISTERED", cid, ts_ms, RegistryPayloadJson(registry_, shadow_runner_.Stats()));
        }
        if (type == "PROMOTE_CANARY_MODEL") {
            double max_rms = 0.5, max_int = 0.20;
            if (!OptFinite(pl, "max_holdout_rms_mm", 0.5, max_rms) || !OptFinite(pl, "max_intervention_rate", 0.20, max_int)) return err_rep(cid, "INVALID_PAYLOAD", "invalid_promote_thresholds");
            if (const auto rs = registry_.PromoteCanary(max_rms, max_int); rs != RegistryStatus::OK) return err_rep(cid, ToString(rs), "promote_canary_failed");
            shadow_runner_.BumpEpochAndDiscardPending(); return MakeReply("MODEL_PROMOTED", cid, ts_ms, RegistryPayloadJson(registry_, shadow_runner_.Stats()));
        }
        if (type == "ROLLBACK_MODEL") {
            if (const auto rs = registry_.RollbackToPrevious(); rs != RegistryStatus::OK) return err_rep(cid, ToString(rs), "rollback_model_failed");
            shadow_runner_.BumpEpochAndDiscardPending(); return MakeReply("MODEL_ROLLED_BACK", cid, ts_ms, RegistryPayloadJson(registry_, shadow_runner_.Stats()));
        }
        return err_rep(cid, "UNSUPPORTED_COMMAND", type);
    } catch (...) { return err_rep("", "MALFORMED_JSON", "ipc_handler_exception"); }
}

PerceptionDaemonStatus PerceptionDaemonHost::ExecuteOwned() {
    auto signal_init = [&](PerceptionDaemonStatus st) {
        { std::lock_guard<std::mutex> lk(state_mtx_); init_status_ = st; init_done_ = true; }
        init_cv_.notify_all(); return st;
    };
    if (cfg_.rep_endpoint.empty() || cfg_.simulated_delay_ms > 10000u) return signal_init(PerceptionDaemonStatus::INVALID_CONFIG);
    if (!CheckReadyFree(cfg_.ready_file)) return signal_init(PerceptionDaemonStatus::READY_FILE_ERROR);
    const auto reg_dir = !cfg_.registry_dir.empty() ? cfg_.registry_dir : (cfg_.data_dir.empty() ? std::filesystem::path{} : (cfg_.data_dir / "models"));
    registry_ = ModelRegistry(reg_dir);
    if (registry_.LoadOrInitDefault() != RegistryStatus::OK) return signal_init(PerceptionDaemonStatus::LOG_ERROR);
    sensor_calib_T_flange_sensor_ = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    sensor_calib_id_ = "default_identity"; sensor_calib_rev_ = 0;
    { std::lock_guard<std::mutex> lk(g_laser_mtx); g_laser_trackers[this] = laser::LaserSeamTracker{}; }
    { std::lock_guard<std::mutex> lk(g_world_sync_mtx); g_world_sync_states[this] = TeachingWorldSyncState{}; }
    freeze_world_ts_ = false;
    contracts::FrameEdge wp{"workpiece", "base", {1, 0, 0, 520.0, 0, 1, 0, 0.0, 0, 0, 1, 220.0, 0, 0, 0, 1}};
    (void)scene_graph::WorldSnapshot::BuildValidated(MonotonicNowNs(last_mono_ns_), 1ULL, "robotperception", {wp}, {}, current_world_);
    zmq::context_t ctx(1); zmq::socket_t rep(ctx, zmq::socket_type::rep);
    try {
        rep.set(zmq::sockopt::linger, 0); rep.set(zmq::sockopt::maxmsgsize, static_cast<int64_t>(524288));
        rep.bind(cfg_.rep_endpoint);
        const std::string ep = rep.get(zmq::sockopt::last_endpoint);
        shadow_runner_.Start(cfg_.data_dir);
        if (!WriteReadyStaged(cfg_.ready_file, ep)) { shadow_runner_.Stop(0u); return signal_init(PerceptionDaemonStatus::READY_FILE_ERROR); }
        { std::lock_guard<std::mutex> lk(state_mtx_); bound_rep_ = ep; }
        running_.store(true, std::memory_order_release); (void)signal_init(PerceptionDaemonStatus::OK);
    } catch (...) { shadow_runner_.Stop(0u); running_.store(false, std::memory_order_release); return signal_init(PerceptionDaemonStatus::BIND_FAILED); }
    const auto t0 = std::chrono::steady_clock::now();
    bool log_ok = true;
    while (!stop_requested_.load(std::memory_order_acquire)) {
        try {
            if (cfg_.max_runtime_ms > 0ULL && static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t0).count()) >= cfg_.max_runtime_ms) break;
            if (!cfg_.stop_file.empty()) { std::error_code ec; if (std::filesystem::exists(cfg_.stop_file, ec) && !ec) break; }
            zmq::pollitem_t item{rep.handle(), 0, ZMQ_POLLIN, 0};
            zmq::poll(&item, 1, std::chrono::milliseconds(5));
            if ((item.revents & ZMQ_POLLIN) == 0) continue;
            zmq::message_t msg;
            if (!rep.recv(msg, zmq::recv_flags::dontwait)) continue;
            bool more = msg.more(); const bool multipart = more;
            while (more) { zmq::message_t extra; if (!rep.recv(extra, zmq::recv_flags::dontwait)) break; more = extra.more(); }
            std::string reply = multipart
                ? MakeReply("ERROR", "", static_cast<int64_t>(MonotonicNowNs(last_mono_ns_) / 1000000ULL), {{"ok", false}, {"error_code", "INVALID_ENVELOPE"}, {"detail", "multipart_rejected"}})
                : HandleRawIpcMessage(std::string(static_cast<const char*>(msg.data()), msg.size()), log_ok);
            rep.send(zmq::buffer(reply), zmq::send_flags::none);
            handled_requests_.fetch_add(1ULL, std::memory_order_release);
            if (!log_ok) break;
        } catch (const zmq::error_t& e) { if (e.num() == EINTR || stop_requested_.load(std::memory_order_acquire)) break; }
        catch (...) { break; }
    }
    shadow_runner_.Stop(120u);
    running_.store(false, std::memory_order_release);
    return log_ok ? PerceptionDaemonStatus::OK : PerceptionDaemonStatus::LOG_ERROR;
}

PerceptionDaemonStatus PerceptionDaemonHost::RunBlocking() {
    { std::lock_guard<std::mutex> lk(state_mtx_); if (active_) return PerceptionDaemonStatus::ALREADY_RUNNING; active_ = true; init_done_ = false; stop_requested_.store(false, std::memory_order_release); }
    const auto st = ExecuteOwned();
    { std::lock_guard<std::mutex> lk(state_mtx_); active_ = false; final_status_ = st; }
    return st;
}
PerceptionDaemonStatus PerceptionDaemonHost::StartAsync() {
    std::unique_lock<std::mutex> lk(state_mtx_);
    if (active_) return PerceptionDaemonStatus::ALREADY_RUNNING;
    active_ = true; init_done_ = false; stop_requested_.store(false, std::memory_order_release);
    worker_ = std::thread([this]() { const auto st = ExecuteOwned(); std::lock_guard<std::mutex> glk(state_mtx_); final_status_ = st; });
    init_cv_.wait(lk, [this] { return init_done_; });
    const auto st = init_status_;
    if (st != PerceptionDaemonStatus::OK) { std::thread t = std::move(worker_); lk.unlock(); if (t.joinable()) t.join(); lk.lock(); active_ = false; }
    return st;
}
PerceptionDaemonStatus PerceptionDaemonHost::Stop() noexcept {
    stop_requested_.store(true, std::memory_order_release); std::thread t;
    { std::lock_guard<std::mutex> lk(state_mtx_); if (!worker_.joinable()) return final_status_; t = std::move(worker_); }
    if (t.joinable()) t.join();
    std::lock_guard<std::mutex> lk(state_mtx_); active_ = false; return final_status_;
}
}  // namespace robotperception::policy

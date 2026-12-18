#include "robotcontroller/ipc/ScanToWeldCoordinator.hpp"
#include "robotcontroller/ipc/PositionerRtcpCoordinator.hpp"
#include "robotcontroller/ipc/SeamTrackingIpcCoordinator.hpp"
#include "robotcontroller/ipc/WorkcellPoseCalibCoordinator.hpp"
#include "robotcontroller/planning/NdofCellSupport.hpp"
#include "robotcontroller/planning/TeachingArtifactHasher.hpp"
#include <robotcore/kinematics/AnalyticalPieperIK.hpp>  // PoseToFkTransform (IWYU)
#include <robotcore/kinematics/ForwardKinematics.hpp>
#include <robotcore/kinematics/WeldTorchOrientation.hpp>
#include <robotcore/safety/SafetyShield.hpp>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>

namespace robotcontroller::ipc {
namespace {
constexpr double kMaxCoordMm = 1.0e6;
std::array<double, 3> Mat16ToRpyZyx(const std::array<double, 16>& tf) noexcept {
    auto cz = [](double v) noexcept { return (v == 0.0) ? 0.0 : v; };
    const double cp = std::hypot(tf[0], tf[4]), pitch = std::atan2(-tf[8], cp);
    const double yaw = (cp > 1.0e-15) ? std::atan2(tf[4], tf[0]) : 0.0, cy = std::cos(yaw), sy = std::sin(yaw);
    const double roll = std::atan2(sy * tf[2] - cy * tf[6], cy * tf[5] - sy * tf[1]);
    return {cz(roll), cz(pitch), cz(yaw)};
}
bool HashProposalJson(const nlohmann::json& j, std::string& out_sha) noexcept {
    try {
        std::string c;
        return planning::CanonicalizeTeachingJsonStrict(j.dump(-1, ' ', false, nlohmann::json::error_handler_t::strict), c, &out_sha) ==
                   planning::TeachingHashStatus::OK && out_sha.size() == 64u;
    } catch (...) { return false; }
}
bool IsActiveJob(jobs::JobState s) noexcept { return s == jobs::JobState::RUNNING || s == jobs::JobState::PAUSING || s == jobs::JobState::PAUSED || s == jobs::JobState::STOPPING; }
bool IsPrintableVer(const std::string& s) noexcept { if (s.empty() || s.size() > 64u) return false; for (unsigned char c : s) if (c < 0x21u || c > 0x7Eu) return false; return true; }
bool ReqStr(const nlohmann::json& j, const char* k, std::string& out) { const auto it = j.find(k); return it != j.end() && it->is_string() && (out = it->get<std::string>(), true); }
bool OptSafeStr(const nlohmann::json& j, const char* k, const char* def, std::string& out) { const auto it = j.find(k); return (it == j.end()) ? (out = def, true) : (it->is_string() && (out = it->get<std::string>(), IsSafeIpcId(out))); }
bool ReqFinite(const nlohmann::json& j, const char* k, double& out) noexcept { const auto it = j.find(k); return it != j.end() && it->is_number() && (out = it->get<double>(), std::isfinite(out)); }
bool OptFinite(const nlohmann::json& j, const char* k, double def, double& out) noexcept { return (j.find(k) == j.end()) ? (out = def, true) : ReqFinite(j, k, out); }
bool ReqPosU64(const nlohmann::json& j, const char* k, uint64_t& out) noexcept {
    const auto it = j.find(k); if (it == j.end() || !it->is_number_integer()) return false;
    if (it->is_number_unsigned()) return (out = it->get<uint64_t>()) > 0ULL;
    const int64_t v = it->get<int64_t>(); return v > 0 && (out = static_cast<uint64_t>(v), true);
}
template <std::size_t N> bool ReqFiniteArr(const nlohmann::json& j, const char* k, std::array<double, N>& out) noexcept {
    const auto it = j.find(k); if (it == j.end() || !it->is_array() || it->size() != N) return false;
    for (std::size_t i = 0; i < N; ++i) { if (!(*it)[i].is_number() || !std::isfinite((*it)[i].get<double>())) return false; out[i] = (*it)[i].get<double>(); }
    return true;
}
double MaxDiff11(const std::array<double, 11>& a, const std::array<double, 11>& b) noexcept { double m = 0.0; for (std::size_t i = 0; i < 11u; ++i) m = std::max(m, std::fabs(a[i] - b[i])); return m; }
std::array<double, 16> Mul4x4(const std::array<double, 16>& a, const std::array<double, 16>& b) noexcept {
    std::array<double, 16> c{}; for (std::size_t r = 0; r < 4; ++r) for (std::size_t k = 0; k < 4; ++k) c[r * 4 + k] = a[r * 4] * b[k] + a[r * 4 + 1] * b[4 + k] + a[r * 4 + 2] * b[8 + k] + a[r * 4 + 3] * b[12 + k];
    return c;
}
std::array<double, 4> RotToQuatXyzw(const std::array<double, 16>& tf) noexcept {
    const double r00 = tf[0], r01 = tf[1], r02 = tf[2], r10 = tf[4], r11 = tf[5], r12 = tf[6], r20 = tf[8], r21 = tf[9], r22 = tf[10], tr = r00 + r11 + r22;
    double qw = 1.0, qx = 0.0, qy = 0.0, qz = 0.0;
    if (tr > 0.0) { const double s = 0.5 / std::sqrt(tr + 1.0); qw = 0.25 / s; qx = (r21 - r12) * s; qy = (r02 - r20) * s; qz = (r10 - r01) * s; }
    else if (r00 > r11 && r00 > r22) { const double s = 2.0 * std::sqrt(1.0 + r00 - r11 - r22); qw = (r21 - r12) / s; qx = 0.25 * s; qy = (r01 + r10) / s; qz = (r02 + r20) / s; }
    else if (r11 > r22) { const double s = 2.0 * std::sqrt(1.0 + r11 - r00 - r22); qw = (r02 - r20) / s; qx = (r01 + r10) / s; qy = 0.25 * s; qz = (r12 + r21) / s; }
    else { const double s = 2.0 * std::sqrt(1.0 + r22 - r00 - r11); qw = (r10 - r01) / s; qx = (r02 + r20) / s; qy = (r12 + r21) / s; qz = 0.25 * s; }
    const double n = std::hypot(std::hypot(qw, qx), std::hypot(qy, qz));
    return (n > 1e-12) ? std::array<double, 4>{qx / n, qy / n, qz / n, qw / n} : std::array<double, 4>{0, 0, 0, 1};
}
bool VerifyPoseShield(const robotcore::safety::SafetyShield& shield, const std::array<double, 6>& q) noexcept {
    robotcore::safety::SafetyInput in{}; in.estop_active = false; in.timestamp_ns = in.last_feedback_ns = in.command_ts_ns = 1000000ULL;
    for (std::size_t i = 0; i < 6; ++i) in.current_q[i] = in.target_q[i] = q[i];
    return shield.Verify(in).verdict == robotcore::safety::Verdict::ACCEPT;
}
bool ParseWeavePat(const std::string& s, welding::WeavePattern& out) noexcept {
    if (s == "NONE") { out = welding::WeavePattern::NONE; return true; }
    if (s == "TRIANGULAR") { out = welding::WeavePattern::TRIANGULAR; return true; }
    if (s == "SINUSOIDAL") { out = welding::WeavePattern::SINUSOIDAL; return true; }
    if (s == "LINEAR") { out = welding::WeavePattern::LINEAR; return true; }
    if (s == "CIRCULAR") { out = welding::WeavePattern::CIRCULAR; return true; }
    if (s == "FIGURE8") { out = welding::WeavePattern::FIGURE8; return true; }
    if (s == "CRESCENT") { out = welding::WeavePattern::CRESCENT; return true; }
    return false;
}
std::array<double, 4> BuildDarbouxTorchQuatXyzw(const std::array<double, 3>& p0_wp, const std::array<double, 3>& p1_wp, const std::array<double, 3>& n_wp) noexcept {
    robotcore::kinematics::SeamFramePod sf{}; robotcore::kinematics::WeldTorchPosePod tp{};
    if (robotcore::kinematics::BuildSeamFrame(p0_wp, p0_wp, p1_wp, n_wp, sf) != robotcore::kinematics::TorchOrientStatus::OK ||
        robotcore::kinematics::ApplySeamFrameTorchAngles(sf, {0.0, 0.0, 0.0, 0.0}, tp) != robotcore::kinematics::TorchOrientStatus::OK) return {0, 0, 0, 1};
    return {tp.quat_wxyz[1], tp.quat_wxyz[2], tp.quat_wxyz[3], tp.quat_wxyz[0]};
}
std::array<double, 4> BuildSeamAlignedQuatXyzw(const std::array<double, 3>& t_wp, const std::array<double, 3>& n_wp, const std::array<double, 16>& t_wp_b, const std::array<double, 3>& wn_b) noexcept {
    const std::array<double, 3> wn{t_wp_b[0] * wn_b[0] + t_wp_b[1] * wn_b[1] + t_wp_b[2] * wn_b[2], t_wp_b[4] * wn_b[0] + t_wp_b[5] * wn_b[1] + t_wp_b[6] * wn_b[2], t_wp_b[8] * wn_b[0] + t_wp_b[9] * wn_b[1] + t_wp_b[10] * wn_b[2]};
    std::array<double, 3> z{0.65 * wn[0] - 0.35 * n_wp[0], 0.65 * wn[1] - 0.35 * n_wp[1], 0.65 * wn[2] - 0.35 * n_wp[2]};
    const double zn = std::hypot(z[0], std::hypot(z[1], z[2])); if (zn <= 1e-6) return {0, 0, 0, 1};
    for (double& c : z) c /= zn;
    std::array<double, 3> y{z[1] * t_wp[2] - z[2] * t_wp[1], z[2] * t_wp[0] - z[0] * t_wp[2], z[0] * t_wp[1] - z[1] * t_wp[0]};
    const double yn = std::hypot(y[0], std::hypot(y[1], y[2])); if (yn <= 1e-6) return {0, 0, 0, 1};
    for (double& c : y) c /= yn;
    const std::array<double, 3> x{y[1] * z[2] - y[2] * z[1], y[2] * z[0] - y[0] * z[2], y[0] * z[1] - y[1] * z[0]};
    return RotToQuatXyzw({x[0], y[0], z[0], 0, x[1], y[1], z[1], 0, x[2], y[2], z[2], 0, 0, 0, 0, 1});
}
IpcErrorCode MapFrameErr(planning::CalibrationStatus s) noexcept { return (s == planning::CalibrationStatus::IO_ERROR) ? IpcErrorCode::IO_ERROR : IpcErrorCode::PREFLIGHT_FAILED; }
inline double CleanZero(double v) noexcept { return (v == 0.0) ? 0.0 : v; }
bool ValidateObservedPoseOverlay(const ScanToWeldCoordinator::ObservedWorkpiecePoseOverlay& obs, uint64_t live_nom_rev, uint64_t obs_seq, std::array<double, 16>& out_tf, const char*& out_err) noexcept {
    if (!planning::IsSafeCatalogId(obs.frame_id) || obs.frame_id == "base") { out_err = "invalid_observed_frame_id"; return false; }
    if ((!obs.proposal_id.empty() && !planning::IsSafeCatalogId(obs.proposal_id)) || (!obs.sensor_calibration_id.empty() && !planning::IsSafeCatalogId(obs.sensor_calibration_id))) { out_err = "invalid_observed_metadata_id"; return false; }
    if (obs.ts_ns == 0ULL) { out_err = "invalid_observed_ts_ns"; return false; }
    if (!std::isfinite(obs.confidence) || obs.confidence <= 0.0 || obs.confidence > 1.0 || !std::isfinite(obs.rms_residual_mm) || obs.rms_residual_mm < 0.0) { out_err = "invalid_observed_quality_metrics"; return false; }
    if (obs.nominal_calibration_revision != 0ULL && obs.nominal_calibration_revision != live_nom_rev) { out_err = "nominal_calibration_revision_mismatch"; return false; }
    if (obs_seq == UINT64_MAX) { out_err = "observation_revision_overflow"; return false; }
    for (std::size_t i = 0; i < 16u; ++i) { if (!std::isfinite(obs.t_base_workpiece_observed[i])) { out_err = "invalid_observed_transform"; return false; } out_tf[i] = CleanZero(obs.t_base_workpiece_observed[i]); }
    if (std::hypot(out_tf[3], std::hypot(out_tf[7], out_tf[11])) > kMaxCoordMm) { out_err = "observed_transform_out_of_bounds"; return false; }
    std::array<double, 16> inv_tf{}; double inv_err = 0.0;
    if (!adapters::VerifyRigidTransformAndInverse(out_tf, inv_tf, inv_err)) { out_err = "invalid_observed_transform"; return false; }
    return true;
}
}  // namespace

ScanToWeldCoordinator::ScanToWeldCoordinator(jobs::MotionSimRunner& runner, jobs::JobManager& jobs, WeldWorkflowCoordinator* weld, IpcWorkspaceConfig workspace,
                                             std::string perception_rep_endpoint, dataplane::SessionEventLogger* logger, uint32_t perception_timeout_ms)
    : runner_(runner), jobs_(jobs), weld_(weld), workspace_(std::move(workspace)),
      tool_reg_(workspace_.packages_dir, workspace_.tools_dir.empty() ? (workspace_.jobs_dir / "tools") : workspace_.tools_dir),
      frame_reg_((workspace_.tools_dir.empty() ? (workspace_.jobs_dir / "tools") : workspace_.tools_dir) / "frames"),
      logger_(logger), perception_ep_(std::move(perception_rep_endpoint)), perception_timeout_ms_(std::clamp<uint32_t>(perception_timeout_ms, 20u, 450u)) { try { (void)frame_reg_.LoadFromDisk(); } catch (...) {} }
ScanToWeldCoordinator::~ScanToWeldCoordinator() = default;

planning::TeachingWorldStatus ScanToWeldCoordinator::CaptureVerifiedWorldSnapshot(std::string_view raw_semantic_world_json, uint64_t cap_ns, const planning::TeachingWorldValidationPolicy& policy, std::string* out_detail) noexcept {
    try {
        planning::TeachingWorldHandle candidate{};
        const auto st = planning::BuildVerifiedTeachingWorldSnapshot(raw_semantic_world_json, cap_ns, policy, candidate, out_detail);
        if (st != planning::TeachingWorldStatus::OK || !candidate || !candidate->collision_view.valid || candidate->collision_view.obstacles_base.empty())
            return (st != planning::TeachingWorldStatus::OK) ? st : planning::TeachingWorldStatus::WORLD_REQUIRED;
        std::atomic_store_explicit(&verified_world_, std::move(candidate), std::memory_order_release); return planning::TeachingWorldStatus::OK;
    } catch (...) { if (out_detail != nullptr) { try { *out_detail = "capture_verified_world_exception"; } catch (...) { out_detail->clear(); } } return planning::TeachingWorldStatus::PARSE_ERROR; }
}
planning::TeachingWorldHandle ScanToWeldCoordinator::LastVerifiedWorldSnapshot() const noexcept { return std::atomic_load_explicit(&verified_world_, std::memory_order_acquire); }
void ScanToWeldCoordinator::ClearVerifiedWorldSnapshot() noexcept { std::atomic_store_explicit(&verified_world_, planning::TeachingWorldHandle{}, std::memory_order_release); }
bool ScanToWeldCoordinator::RecordObservedWorkpiecePose(const ObservedWorkpiecePoseOverlay& obs, std::string* out_detail) noexcept {
    try {
        std::vector<planning::CalibratedFrameEntry> frames;
        if (const auto fs = frame_reg_.ListFrames(frames); fs != planning::CalibrationStatus::OK) { if (out_detail != nullptr) *out_detail = planning::ToString(fs); return false; }
        std::array<double, 16> clean_tf{}; const char* err = nullptr; const uint64_t live_nom_rev = frame_reg_.Revision();
        if (!ValidateObservedPoseOverlay(obs, live_nom_rev, observation_revision_seq_, clean_tf, err)) { if (out_detail != nullptr) *out_detail = err; return false; }
        ObservedWorkpiecePoseOverlay next{obs.frame_id, obs.proposal_id, obs.sensor_calibration_id, clean_tf, observation_revision_seq_ + 1ULL, live_nom_rev, obs.scene_revision, obs.ts_ns, CleanZero(obs.confidence), CleanZero(obs.rms_residual_mm), true};
        ++observation_revision_seq_; observed_pose_overlay_ = std::move(next); if (out_detail != nullptr) out_detail->clear(); return true;
    } catch (...) { if (out_detail != nullptr) { try { *out_detail = "record_observed_pose_exception"; } catch (...) { out_detail->clear(); } } return false; }
}

void ScanToWeldCoordinator::ClearAcceptedScanJob(int64_t ts_ms) noexcept {
    try {
        accepted_scan_job_active_ = false; accepted_raw_doc_.clear(); accepted_scene_rev_ = 0; if (review_state_ == "accepted") review_state_ = "none";
        if (runner_.State() == jobs::RunnerState::IDLE && !IsActiveJob(jobs_.State())) {
            if (weld_ != nullptr && weld_->HasImportedWeldJob()) (void)weld_->OnPostCommandAccepted("LOAD_JOB", nlohmann::json::object(), ts_ms);
            if (jobs_.State() == jobs::JobState::PREFLIGHT_OK) (void)jobs_.LoadAndPreflightJob({}, "scan_clear");
        }
    } catch (...) {}
}

void ScanToWeldCoordinator::OnPostCommandAccepted(const std::string& req_type) noexcept {
    try {
        if (ctx_ != nullptr && !ctx_->IsDispatchingPostAccepted()) { ctx_->NotifyPostCommandAccepted(req_type); return; }
        if (req_type == "SELECT_ROBOT_MODEL") {
            tcp_calib_active_ = false; last_tcp_valid_ = false; last_tcp_res_ = {}; base_calib_active_ = false; tcp_samples_.clear(); base_points_.clear();
            ClearVerifiedWorldSnapshot(); ClearObservedWorkpiecePose();
            last_scene_ = {}; scene_captured_ns_ = 0; last_collision_ = {planning::CollisionVerdict::CLEAR, "", 0, -1, 0.0};
            has_pending_proposal_ = false; pending_ = {}; accepted_scan_job_active_ = false; accepted_raw_doc_.clear(); review_state_ = "none";
        } else if (req_type == "SELECT_ACTIVE_TOOL") {
            base_calib_active_ = false; base_points_.clear(); has_pending_proposal_ = false; pending_ = {}; accepted_scan_job_active_ = false; accepted_raw_doc_.clear(); review_state_ = "none";
        } else if (req_type == "LOAD_JOB" || req_type == "IMPORT_WELD_JOB" || req_type == "PLAN_CONTINUOUS_WELD_JOB" || req_type == "PLAN_RTCP_WELD_JOB" ||
                   req_type == "OPTIMIZE_RTCP_WELD_JOB" || req_type == "CALIBRATE_BASE_INDIRECT_4PT" || req_type == "FINISH_BASE_CALIBRATION" || req_type == "SET_POSITIONER_ANGLE" || req_type == "START_POSITIONER_CALIB" || req_type == "PUBLISH_CALIBRATION_SET") {
            if (req_type == "CALIBRATE_BASE_INDIRECT_4PT" || req_type == "FINISH_BASE_CALIBRATION" || req_type == "SET_POSITIONER_ANGLE" || req_type == "PUBLISH_CALIBRATION_SET") ClearObservedWorkpiecePose();
            if (req_type == "PUBLISH_CALIBRATION_SET") (void)frame_reg_.LoadFromDisk();
            if (accepted_scan_job_active_) ClearAcceptedScanJob(0);
            has_pending_proposal_ = false; pending_ = {}; accepted_scan_job_active_ = false; accepted_raw_doc_.clear(); review_state_ = "none";
        } else if (req_type == "SET_WELD_RECIPE" && accepted_scan_job_active_) { ClearAcceptedScanJob(0); review_state_ = "none"; }
        if (ctx_ == nullptr) { if (pos_ != nullptr) pos_->OnPostCommandAccepted(req_type); if (seam_ != nullptr) seam_->OnPostCommandAccepted(req_type); }
    } catch (...) {}
}

bool ScanToWeldCoordinator::CallPerceptionIpc(const std::string& type, const std::string& cid, int64_t ts_ms, const nlohmann::json& payload, int timeout_ms, nlohmann::json& out_reply) {
    out_reply = nlohmann::json::object();
    if (perception_ep_.empty() || timeout_ms < 15) { perception_online_ = false; return false; }
    try {
        const int tmo = std::clamp(timeout_ms, 15, 450);
        zmq::socket_t req(zmq_ctx_, zmq::socket_type::req);
        req.set(zmq::sockopt::linger, 0); req.set(zmq::sockopt::sndtimeo, tmo); req.set(zmq::sockopt::rcvtimeo, tmo); req.set(zmq::sockopt::maxmsgsize, static_cast<int64_t>(524288));
        req.connect(perception_ep_);
        nlohmann::json wire_pl = payload;
        if (wire_pl.is_object() && !wire_pl.contains("session_id") && logger_ != nullptr && logger_->IsOpen()) {
            const std::string sid = logger_->SessionDir().filename().string();
            if (!sid.empty()) wire_pl["session_id"] = sid;
        }
        const std::string raw = nlohmann::json{{"schema_version", "perception-ipc/0.1"}, {"type", type}, {"correlation_id", cid}, {"ts_ms", ts_ms}, {"payload", std::move(wire_pl)}}.dump(-1, ' ', false, nlohmann::json::error_handler_t::replace);
        if (!req.send(zmq::buffer(raw), zmq::send_flags::none)) { perception_online_ = false; return false; }
        zmq::message_t rep;
        if (!req.recv(rep, zmq::recv_flags::none) || rep.more() || rep.size() == 0u || rep.size() > 524288u) { perception_online_ = false; return false; }
        auto j = nlohmann::json::parse(rep.to_string(), nullptr, false); std::string sv, rcid, rtype;
        if (!j.is_object() || !ReqStr(j, "schema_version", sv) || sv != "perception-ipc/0.1" || !ReqStr(j, "correlation_id", rcid) || rcid != cid || !ReqStr(j, "type", rtype) || !j.contains("payload") || !j["payload"].is_object()) {
            perception_online_ = false; return false;
        }
        perception_online_ = true; out_reply = std::move(j); return true;
    } catch (...) { perception_online_ = false; return false; }
}

bool ScanToWeldCoordinator::VerifyWeldDocPlansAndCollision(const std::string& raw_weld_json, const welding::WeaveConfig& weave, uint64_t scene_rev, uint64_t max_age_ns, IpcErrorCode& out_err, std::string& out_detail) {
    const uint64_t now_ns = (logger_ != nullptr) ? logger_->NowNs() : dataplane::DefaultMonotonicNowNs();
    if (!last_scene_.valid || last_scene_.scene_revision != scene_rev || now_ns < scene_captured_ns_ || (now_ns - scene_captured_ns_) > max_age_ns) {
        last_collision_ = {planning::CollisionVerdict::SCENE_STALE, "", 0, -1, 0.0}; out_err = IpcErrorCode::PREFLIGHT_STALE; out_detail = "scan_scene_stale_or_revision_mismatch"; return false;
    }
    const auto& pkg = runner_.Package(); const auto& act_tool = jobs_.ActiveToolSnapshot(); const bool is_t1 = jobs::RequiresT1SpeedCap(runner_.Mode());
    if (!planning::IsLegacy6rStandardDh(pkg) && !planning::IsArm6Package(pkg)) {
        out_err = IpcErrorCode::PREFLIGHT_FAILED; out_detail = "unsupported_kinematics_for_scan_to_weld"; return false;
    }
    adapters::ConvertedWeldJob conv{};
    if (adapters::ImportCypWeldJobJson(raw_weld_json, pkg.kinematics.name, act_tool.tcp_id, pkg.safety, weave, is_t1, conv) != adapters::WeldJobImportStatus::OK) {
        out_err = IpcErrorCode::PREFLIGHT_FAILED; out_detail = conv.diagnostic.empty() ? "weld_import_failed" : conv.diagnostic; return false;
    }
    const auto& lim = is_t1 ? runner_.T1Limits() : runner_.AutoLimits();
    const robotcore::safety::SafetyShield shield(pkg.safety, planning::BuildPackageSafetyModel(pkg));
    auto q_prev = runner_.CurrentJointPositions();
    if (!VerifyPoseShield(shield, q_prev)) { out_err = IpcErrorCode::PREFLIGHT_FAILED; out_detail = "start_pose_shield_rejected"; return false; }
    std::vector<robotcore::trajectory::JointPtp6Plan> plans; plans.reserve(conv.waypoint_job.waypoints.size());
    for (const auto& wp : conv.waypoint_job.waypoints) {
        robotcore::kinematics::FkTransform tf{}; std::array<double, 6> ik_q{}; robotcore::trajectory::JointPtp6Plan pl{};
        if (!robotcore::kinematics::PoseToFkTransform(wp.pos_mm[0], wp.pos_mm[1], wp.pos_mm[2], wp.quat_wxyz[0], wp.quat_wxyz[1], wp.quat_wxyz[2], wp.quat_wxyz[3], tf) ||
            !planning::SolvePackageNearestIk6(pkg, tf, act_tool.tcp_xyz_mm, act_tool.tcp_rpy_rad, q_prev, ik_q) || !VerifyPoseShield(shield, ik_q) ||
            robotcore::trajectory::PlanJointPtp6(lim, {q_prev, ik_q, std::min(0.99, wp.speed_scale)}, pl) != robotcore::trajectory::Ptp6PlanStatus::OK) {
            out_err = IpcErrorCode::PREFLIGHT_FAILED; out_detail = "ik_or_ptp_preflight_failed"; return false;
        }
        for (int s = 1; s < 16; ++s) {
            robotcore::trajectory::JointPtp6Sample mid{};
            if (robotcore::trajectory::SampleJointPtp6(pl, (pl.total_duration * s) / 16.0, mid) != robotcore::trajectory::SampleStatus::OK || !VerifyPoseShield(shield, mid.q)) {
                out_err = IpcErrorCode::PREFLIGHT_FAILED; out_detail = "shield_substep_rejected"; return false;
            }
        }
        plans.push_back(pl); q_prev = ik_q;
    }
    std::vector<bool> seg_weld(plans.size(), true); if (!seg_weld.empty()) seg_weld[0] = false;
    planning::CollisionCheckConfig col_cfg{}; col_cfg.max_scene_age_ns = max_age_ns;
    last_collision_ = planning::CheckPlansCollisionFree(pkg, act_tool, plans, seg_weld, last_scene_, now_ns, col_cfg);
    if (last_collision_.verdict == planning::CollisionVerdict::SCENE_STALE) { out_err = IpcErrorCode::PREFLIGHT_STALE; out_detail = "collision_scene_stale"; return false; }
    if (last_collision_.verdict != planning::CollisionVerdict::CLEAR) { out_err = IpcErrorCode::PREFLIGHT_FAILED; out_detail = std::string("collision:") + planning::ToString(last_collision_.verdict) + ":" + last_collision_.colliding_id; return false; }
    out_err = IpcErrorCode::NONE; out_detail.clear(); return true;
}

bool ScanToWeldCoordinator::BuildAndPreflightAcceptedWeldJob(const std::string& active_model_id, const std::string& cid, int64_t ts_ms, uint64_t max_age_ns,
                                                             IpcEnvelope& out_resp, IpcErrorCode& out_err, bool is_workpiece_pose, bool mutate_nominal_frame) {
    auto fail = [&](IpcErrorCode c, const std::string& d) { out_err = c; out_resp = {"ipc/1.0", "ERROR", cid, ts_ms, {{"ok", false}, {"error_code", ToString(c)}, {"detail", d}}}; return true; };
    const auto& pkg = runner_.Package(); const auto& act_tool = jobs_.ActiveToolSnapshot(); const auto q_start = runner_.CurrentJointPositions();
    if (!planning::IsLegacy6rStandardDh(pkg) && !planning::IsArm6Package(pkg)) return fail(IpcErrorCode::PREFLIGHT_FAILED, "unsupported_kinematics_for_scan_to_weld");
    robotcore::kinematics::FkTransform fk_cur{}; std::array<double, 16> t_wp_base{}; double inv_err = 0.0;
    if (!planning::ComputePackageFk6(pkg, q_start, act_tool.tcp_xyz_mm, act_tool.tcp_rpy_rad, fk_cur) ||
        !adapters::VerifyRigidTransformAndInverse(pending_.t_base_workpiece, t_wp_base, inv_err)) return fail(IpcErrorCode::PREFLIGHT_FAILED, "fk_or_workpiece_transform_invalid");
    ObservedWorkpiecePoseOverlay obs_cand{};
    if (is_workpiece_pose) {
        std::vector<planning::CalibratedFrameEntry> nom_frames;
        if (const auto fs = frame_reg_.ListFrames(nom_frames); fs != planning::CalibrationStatus::OK) return fail(MapFrameErr(fs), planning::ToString(fs));
        obs_cand = {pending_.workpiece_frame_id, pending_.proposal_id, pending_.sensor_calibration_id, pending_.t_base_workpiece, 0ULL, 0ULL, pending_.scene_revision, pending_.ts_ns, pending_.confidence, pending_.rms_residual_mm, false};
        std::array<double, 16> clean_obs_tf{}; const char* obs_err = nullptr;
        if (!ValidateObservedPoseOverlay(obs_cand, frame_reg_.Revision(), observation_revision_seq_, clean_obs_tf, obs_err)) return fail(IpcErrorCode::PREFLIGHT_FAILED, obs_err);
    }
    const auto& p0 = pending_.seam_points_wp_mm.front(); const auto& p1 = pending_.seam_points_wp_mm.back(); const auto& n_wp = pending_.surface_normal_wp;
    const std::array<double, 4> cands[3] = {RotToQuatXyzw(Mul4x4(t_wp_base, fk_cur)), BuildDarbouxTorchQuatXyzw(p0, p1, n_wp), BuildSeamAlignedQuatXyzw(pending_.seam_tangent_wp, pending_.surface_normal_wp, t_wp_base, pkg.safety.work_normal)};
    const double spd = weld_->ProcessController().ActiveRecipe().travel_speed_mm_s;
    const std::string jid = (is_workpiece_pose ? "pose6d_weld_" : "scan_weld_") + std::to_string(++job_seq_);
    const std::array<double, 3> app_pt{p0[0] + 30.0 * n_wp[0], p0[1] + 30.0 * n_wp[1], p0[2] + 30.0 * n_wp[2]}, ret_pt{p1[0] + 30.0 * n_wp[0], p1[1] + 30.0 * n_wp[1], p1[2] + 30.0 * n_wp[2]};
    IpcErrorCode best_err = IpcErrorCode::PREFLIGHT_FAILED; std::string best_det = "seam_ik_or_shield_preflight_failed";
    planning::CollisionReport saved_col{}; bool has_col = false;
    for (const auto& q_xyzw : cands) {
        auto mk = [&](const std::array<double, 3>& pt, bool app, bool ret) { return nlohmann::json{{"position_mm", pt}, {"orientation", {{"format", "xyzw"}, {"value", q_xyzw}}}, {"approach", app}, {"retract", ret}, {"process", {{"travel_speed_mm_s", spd}}}}; };
        nlohmann::json samples = nlohmann::json::array({mk(app_pt, true, false)});
        for (const auto& sp : pending_.seam_points_wp_mm) samples.push_back(mk({sp[0] + 2.0 * n_wp[0], sp[1] + 2.0 * n_wp[1], sp[2] + 2.0 * n_wp[2]}, false, false));
        samples.push_back(mk(ret_pt, false, true));
        nlohmann::json doc = {{"schema_version", "weld-job/0.1"}, {"job_id", jid},
                              {"source_provenance", {{"project_id", pending_.project_id}, {"scan_asset_id", pending_.scan_asset_id}, {"producer", pending_.model_id}, {"producer_version", pending_.model_version}, {"scan_revision", pending_.scan_revision}, {"content_hash", "accept_" + pending_.proposal_id}}},
                              {"units", {{"length", "mm"}, {"angle", "rad"}, {"feed", "mm_s"}}}, {"workpiece_frame", {{"frame_id", pending_.workpiece_frame_id}, {"parent", "base"}, {"transform_parent_to_frame", pending_.t_base_workpiece}}},
                              {"seams", nlohmann::json::array({{{"seam_id", pending_.seam_id}, {"review_status", "accepted"}, {"geometry", {{"type", "polyline3d"}, {"frame_id", pending_.workpiece_frame_id}, {"points", pending_.seam_points_wp_mm}}}}})},
                              {"robot_requirements", {{"robot_package_id", pkg.kinematics.name}, {"tcp_id", act_tool.tcp_id}, {"external_axes", nlohmann::json::array()}}},
                              {"validation", {{"geometry_checked", true}, {"ik_checked", true}, {"collision_checked", true}}}, {"torch_path", {{"status", "validated"}, {"frame_id", pending_.workpiece_frame_id}, {"samples", std::move(samples)}}}};
        const std::string raw_doc = doc.dump(-1, ' ', false, nlohmann::json::error_handler_t::replace);
        IpcErrorCode verr = IpcErrorCode::NONE; std::string vdet;
        if (!VerifyWeldDocPlansAndCollision(raw_doc, weld_->ProcessController().ActiveWeave(), pending_.scene_revision, max_age_ns, verr, vdet)) {
            if (verr == IpcErrorCode::PREFLIGHT_STALE) return fail(verr, vdet);
            if (!has_col && last_collision_.verdict != planning::CollisionVerdict::CLEAR) { saved_col = last_collision_; has_col = true; best_err = verr; best_det = vdet; }
            continue;
        }
        IpcEnvelope imp_resp{}; IpcErrorCode imp_err = IpcErrorCode::NONE;
        if (!weld_->TryInterceptCommand({"ipc/1.0", "IMPORT_WELD_JOB", cid, ts_ms, {{"weld_job", std::move(doc)}}}, active_model_id, ts_ms, imp_resp, imp_err) || imp_err != IpcErrorCode::NONE) {
            out_err = (imp_err == IpcErrorCode::NONE) ? IpcErrorCode::PREFLIGHT_FAILED : imp_err; out_resp = std::move(imp_resp); return true;
        }
        if (is_workpiece_pose && mutate_nominal_frame) {
            if (const auto fs = frame_reg_.UpsertFrame({pending_.workpiece_frame_id, "base", "6D ICP localized workpiece", pending_.t_base_workpiece}); fs != planning::CalibrationStatus::OK) { ClearAcceptedScanJob(ts_ms); return fail(MapFrameErr(fs), planning::ToString(fs)); }
            ClearObservedWorkpiecePose();
        }
        if (logger_ != nullptr && logger_->IsOpen() && logger_->LogOperatorEvent({0, "operator_accept", "", jid, is_workpiece_pose ? (mutate_nominal_frame ? "accept_workpiece_pose" : "accept_workpiece_pose_overlay") : "accept_seam", pending_.proposal_id, cid, -1, 0.0}) != dataplane::LogStatus::OK) {
            ClearAcceptedScanJob(ts_ms); return fail(IpcErrorCode::LOG_ERROR, "operator_event_log_failed");
        }
        if (is_workpiece_pose) { std::string obs_det; if (!RecordObservedWorkpiecePose(obs_cand, &obs_det)) { ClearAcceptedScanJob(ts_ms); return fail(IpcErrorCode::PREFLIGHT_FAILED, obs_det); } }
        const std::string accepted_pid = pending_.proposal_id, accepted_wpf = pending_.workpiece_frame_id;
        const auto accepted_tf = pending_.t_base_workpiece;
        accepted_scan_job_active_ = true; accepted_raw_doc_ = raw_doc; accepted_q_ = runner_.CurrentAllJointPositions(); accepted_scene_rev_ = pending_.scene_revision;
        has_pending_proposal_ = false; review_state_ = "accepted"; pending_ = {}; out_err = IpcErrorCode::NONE;
        nlohmann::json body{{"ok", true}, {"proposal_id", accepted_pid}, {"decision", "accept"}, {"review_status", "accepted"}, {"job_id", jid}, {"total_segments", imp_resp.payload["total_segments"]}, {"weld_segments", imp_resp.payload["weld_segments"]}, {"collision_verdict", "CLEAR"}, {"min_clearance_mm", last_collision_.min_clearance_mm}};
        if (is_workpiece_pose) { body["workpiece_frame_id"] = accepted_wpf; body["T_base_workpiece"] = accepted_tf; body["T_base_workpiece_observed"] = observed_pose_overlay_.t_base_workpiece_observed; body["frame_revision"] = frame_reg_.Revision(); body["observation_revision"] = observed_pose_overlay_.observation_revision; body["nominal_calibration_preserved"] = !mutate_nominal_frame; }
        out_resp = {"ipc/1.0", is_workpiece_pose ? "WORKPIECE_POSE_REVIEWED" : "SEAM_PROPOSAL_REVIEWED", cid, ts_ms, std::move(body)};
        return true;
    }
    if (has_col) last_collision_ = saved_col;
    return fail(best_err, best_det);
}

bool ScanToWeldCoordinator::AcceptLocalizedPoseAsWeldJob(PendingProposal in, planning::ValidatedSceneView scene, const std::string& active_model_id, const std::string& cid, int64_t ts_ms, uint64_t max_age_ns, IpcEnvelope& out_resp, IpcErrorCode& out_err, bool mutate_nominal_frame) {
    struct RollbackGuard { ScanToWeldCoordinator& self; planning::ValidatedSceneView prev; bool armed = true; ~RollbackGuard() noexcept { if (armed) { self.last_scene_ = std::move(prev); self.pending_ = {}; } } } guard{*this, last_scene_, true};
    last_scene_ = std::move(scene); pending_ = std::move(in);
    (void)BuildAndPreflightAcceptedWeldJob(active_model_id, cid, ts_ms, max_age_ns, out_resp, out_err, true, mutate_nominal_frame);
    if (out_err == IpcErrorCode::NONE) guard.armed = false;
    return true;
}
bool ScanToWeldCoordinator::TryInterceptPre(const IpcEnvelope& req, const std::string&, int64_t ts_ms, IpcEnvelope& out_resp, IpcErrorCode& out_err) {
    try {
        const auto& cid = req.correlation_id;
        auto fail = [&](IpcErrorCode c, const std::string& d) { out_err = c; out_resp = {"ipc/1.0", "ERROR", cid, ts_ms, {{"ok", false}, {"error_code", ToString(c)}, {"detail", d}}}; return true; };
        auto ok_env = [&](const char* t, nlohmann::json body) { out_err = IpcErrorCode::NONE; body["ok"] = true; out_resp = {"ipc/1.0", t, cid, ts_ms, std::move(body)}; return true; };
        if (req.type == "GET_CALIBRATION_STATE") {
            std::vector<planning::CalibratedFrameEntry> frames;
            if (const auto fs = frame_reg_.ListFrames(frames); fs != planning::CalibrationStatus::OK) return fail(MapFrameErr(fs), planning::ToString(fs));
            nlohmann::json farr = nlohmann::json::array();
            for (const auto& f : frames) farr.push_back({{"frame_id", f.frame_id}, {"parent_id", f.parent_id}, {"transform_parent_to_frame", f.transform_parent_to_frame}});
            return ok_env("CALIBRATION_STATE", {{"configured", runner_.IsConfigured()}, {"tcp_active", tcp_calib_active_}, {"tcp_id", tcp_calib_id_}, {"tcp_points_recorded", tcp_samples_.size()}, {"last_tcp_valid", last_tcp_valid_}, {"last_tcp_xyz_mm", last_tcp_res_.tcp_xyz_mm}, {"last_tcp_rms_mm", last_tcp_res_.rms_residual_mm}, {"base_active", base_calib_active_}, {"base_frame_id", base_frame_id_}, {"base_points_recorded", base_points_.size()}, {"frame_revision", frame_reg_.Revision()}, {"frames", std::move(farr)}});
        }
        if (req.type == "GET_SCAN_STATE") {
            const auto vw = LastVerifiedWorldSnapshot();
            return ok_env("SCAN_STATE", {{"configured", runner_.IsConfigured()}, {"perception_configured", !perception_ep_.empty()}, {"perception_online", perception_online_}, {"has_proposal", has_pending_proposal_}, {"review_status", review_state_}, {"proposal_id", has_pending_proposal_ ? pending_.proposal_id : ""}, {"workpiece_frame_id", has_pending_proposal_ ? pending_.workpiece_frame_id : ""}, {"confidence", has_pending_proposal_ ? pending_.confidence : 0.0}, {"rms_residual_mm", has_pending_proposal_ ? pending_.rms_residual_mm : 0.0}, {"scene_revision", last_scene_.valid ? last_scene_.scene_revision : 0ULL}, {"seam_points_wp_mm", has_pending_proposal_ ? nlohmann::json(pending_.seam_points_wp_mm) : nlohmann::json::array()}, {"last_collision_verdict", planning::ToString(last_collision_.verdict)}, {"last_colliding_id", last_collision_.colliding_id}, {"has_verified_world", vw != nullptr}, {"verified_world_id", vw ? vw->world_id : ""}, {"verified_world_revision", vw ? vw->revision : 0ULL}, {"verified_world_sha256", vw ? vw->world_sha256 : ""}, {"has_observed_pose_overlay", observed_pose_overlay_.valid}, {"observation_revision", observed_pose_overlay_.valid ? observed_pose_overlay_.observation_revision : 0ULL}, {"nominal_calibration_revision", frame_reg_.Revision()}});
        }
        if ((req.type == "START_JOB" || req.type == "RESUME_JOB") && (has_pending_proposal_ || (ctx_ != nullptr && ctx_->HasAnyPendingGate(this))))
            return fail(IpcErrorCode::PREFLIGHT_FAILED, has_pending_proposal_ ? "seam_proposal_pending_operator_review" : "workpiece_pose_pending_operator_review");
        return false;
    } catch (...) { out_err = IpcErrorCode::INVALID_PAYLOAD; out_resp = {"ipc/1.0", "ERROR", req.correlation_id, ts_ms, {{"ok", false}, {"error_code", "INVALID_PAYLOAD"}, {"detail", "coordinator_exception"}}}; return true; }
}
bool ScanToWeldCoordinator::TryInterceptCommand(const IpcEnvelope& req, const std::string& active_model_id, int64_t ts_ms, IpcEnvelope& out_resp, IpcErrorCode& out_err) {
    try {
        if (ctx_ == nullptr && (TryInterceptPre(req, active_model_id, ts_ms, out_resp, out_err) || (pos_ && pos_->TryInterceptCommand(req, active_model_id, ts_ms, out_resp, out_err)) || (seam_ && seam_->TryInterceptCommand(req, active_model_id, ts_ms, out_resp, out_err)))) return true;
        const auto& p = req.payload; const auto& cid = req.correlation_id;
        auto fail = [&](IpcErrorCode c, const std::string& d) { out_err = c; out_resp = {"ipc/1.0", "ERROR", cid, ts_ms, {{"ok", false}, {"error_code", ToString(c)}, {"detail", d}}}; return true; };
        auto ok_env = [&](const char* t, nlohmann::json body) { out_err = IpcErrorCode::NONE; body["ok"] = true; out_resp = {"ipc/1.0", t, cid, ts_ms, std::move(body)}; return true; };
        auto log_op = [&](const char* ev, const char* act, const std::string& rsn) { return logger_ == nullptr || !logger_->IsOpen() || logger_->LogOperatorEvent({0, ev, "", "", act, rsn, cid, -1, 0.0}) == dataplane::LogStatus::OK; };
        if (accepted_scan_job_active_ && weld_ != nullptr && (req.type == "START_JOB" || req.type == "WEAVE_CONFIG")) {
            const auto io = runner_.ReadIoState(); welding::WeaveConfig cand_wv = weld_->ProcessController().ActiveWeave();
            if (!runner_.IsConfigured() || active_model_id.empty() || runner_.State() != jobs::RunnerState::IDLE || IsActiveJob(jobs_.State()) ||
                io.estop_active || io.drive_fault_active || io.drive_fault_pin_active || io.drive_fault_latched || weld_->IsWeldFaultLatched() || !weld_->ProcessController().IsRecipeConfigured()) return false;
            if (req.type == "WEAVE_CONFIG") {
                std::string pat_s; if (!ReqStr(p, "pattern", pat_s) || !ParseWeavePat(pat_s, cand_wv.pattern)) return false;
                if ((cand_wv.pattern == welding::WeavePattern::NONE ? !OptFinite(p, "amplitude_mm", 0.0, cand_wv.amplitude_mm) : !ReqFinite(p, "amplitude_mm", cand_wv.amplitude_mm)) ||
                    (cand_wv.pattern == welding::WeavePattern::NONE ? !OptFinite(p, "wavelength_mm", 10.0, cand_wv.wavelength_mm) : !ReqFinite(p, "wavelength_mm", cand_wv.wavelength_mm)) ||
                    !OptFinite(p, "figure8_ratio", 0.5, cand_wv.figure8_ratio)) return false;
                cand_wv.lateral_dir_base = {1.0, 0.0, 0.0}; if (p.contains("lateral_dir_base") && !ReqFiniteArr<3>(p, "lateral_dir_base", cand_wv.lateral_dir_base)) return false;
                if (welding::ValidateWeaveConfig(cand_wv, weld_->ProcessController().ActiveRecipe().travel_speed_mm_s, runner_.Package().safety, false) != welding::WeldStatus::OK) return false;
            } else {
                if (p.contains("allow_t1_dry_run") && !p["allow_t1_dry_run"].is_boolean()) return false;
                const bool dry = p.value("allow_t1_dry_run", false);
                if (!jobs::AllowsJobStart(runner_.Mode(), dry, runner_.Interlocks()) || !runner_.IsModeMotionPermitted() || (!dry && !jobs::AllowsLiveWeldArc(runner_.Mode()))) return false;
            }
            if (MaxDiff11(runner_.CurrentAllJointPositions(), accepted_q_) > 1e-6) { ClearAcceptedScanJob(ts_ms); return fail(IpcErrorCode::PREFLIGHT_STALE, "post_accept_pose_changed"); }
            IpcErrorCode ve = IpcErrorCode::NONE; std::string vd;
            if (!VerifyWeldDocPlansAndCollision(accepted_raw_doc_, cand_wv, accepted_scene_rev_, 30000000000ULL, ve, vd)) { if (req.type == "START_JOB" || ve == IpcErrorCode::PREFLIGHT_STALE) ClearAcceptedScanJob(ts_ms); return fail(ve, vd); }
            return false;
        }
        const bool is_cal = (req.type == "START_TCP_CALIBRATION" || req.type == "RECORD_CALIBRATION_POINT" || req.type == "FINISH_CALIBRATION" ||
                             req.type == "SOLVE_TCP_XYZ_PROPOSAL" || req.type == "START_BASE_CALIBRATION" || req.type == "RECORD_BASE_POINT" ||
                             req.type == "FINISH_BASE_CALIBRATION" || req.type == "SOLVE_BASE_3PT_PROPOSAL");
        const bool is_scn = (req.type == "SCAN_START" || req.type == "REVIEW_SEAM_PROPOSAL");
        if (!is_cal && !is_scn) return false;
        if (!runner_.IsConfigured() || active_model_id.empty()) return fail(IpcErrorCode::NOT_READY, "unconfigured");
        if (runner_.State() == jobs::RunnerState::IDLE) {
            if (const auto hw = runner_.StepCycle(); hw != jobs::MotionStatus::OK) { SyncFaultLatchToJobs(runner_, jobs_); return fail((hw == jobs::MotionStatus::LOG_ERROR) ? IpcErrorCode::LOG_ERROR : IpcErrorCode::FAULT_LATCHED, jobs::ToString(hw)); }
        }
        if (runner_.State() == jobs::RunnerState::FAULT_LATCHED || (weld_ != nullptr && weld_->IsWeldFaultLatched())) return fail(IpcErrorCode::FAULT_LATCHED, "FAULT_LATCHED");
        if (runner_.State() != jobs::RunnerState::IDLE || IsActiveJob(jobs_.State()) || (weld_ != nullptr && weld_->ProcessController().State() != welding::WeldState::IDLE)) return fail(IpcErrorCode::BUSY, "motion_job_or_weld_active");
        if (!runner_.IsHomed()) return fail(IpcErrorCode::NOT_READY, "homing_required");
        if (is_cal && !jobs::AllowsManualTeachOrJog(runner_.Mode())) return fail(IpcErrorCode::MODE_FORBIDDEN, "calibration_requires_manual_t1");
        if (is_scn && !jobs::AllowsProgramPreflight(runner_.Mode())) return fail(IpcErrorCode::MODE_FORBIDDEN, "unsupported_mode");

        if (req.type == "START_TCP_CALIBRATION") {
            std::string tid; double max_rms = 2.0;
            if (!OptSafeStr(p, "tcp_id", "tcp_calibrated", tid) || !OptFinite(p, "max_rms_mm", 2.0, max_rms) || max_rms <= 0.0 || max_rms > 20.0) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_tcp_calib_args");
            if (!log_op("tcp_calibration_started", "start_tcp_calib", tid)) return fail(IpcErrorCode::LOG_ERROR, "operator_event_log_failed");
            tcp_calib_id_ = tid; tcp_max_rms_mm_ = max_rms; tcp_samples_.clear(); tcp_calib_active_ = true;
            return ok_env("TCP_CALIBRATION_STARTED", {{"tcp_id", tid}, {"points_recorded", 0u}});
        }
        if (req.type == "RECORD_CALIBRATION_POINT") {
            if (!tcp_calib_active_) return fail(IpcErrorCode::NOT_READY, "tcp_calibration_not_started");
            if (tcp_samples_.size() >= 64u) return fail(IpcErrorCode::INVALID_PAYLOAD, "too_many_calibration_points");
            std::array<double, 6> q = runner_.CurrentJointPositions();
            if (p.contains("q_rad")) {
                if (!ReqFiniteArr<6>(p, "q_rad", q)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_q_rad");
                const auto& sc = runner_.Package().safety;
                for (std::size_t i = 0; i < 6u; ++i) if (q[i] < sc.q_min[i] || q[i] > sc.q_max[i]) return fail(IpcErrorCode::INVALID_PAYLOAD, "q_rad_out_of_limits");
            }
            if (!log_op("tcp_calibration_point_recorded", "record_tcp_pt", tcp_calib_id_)) return fail(IpcErrorCode::LOG_ERROR, "operator_event_log_failed");
            tcp_samples_.push_back(q); return ok_env("CALIBRATION_POINT_RECORDED", {{"tcp_id", tcp_calib_id_}, {"points_recorded", tcp_samples_.size()}});
        }
        if (req.type == "SOLVE_TCP_XYZ_PROPOSAL") {
            std::string tid = tcp_calib_id_; double max_rms = tcp_max_rms_mm_;
            std::vector<std::array<double, 6>> samples;
            if (p.contains("joint_samples_rad")) {
                if (!OptSafeStr(p, "tcp_id", "tcp_calibrated", tid) || !OptFinite(p, "max_rms_mm", 2.0, max_rms) || max_rms <= 0.0 || max_rms > 20.0 ||
                    !p["joint_samples_rad"].is_array() || p["joint_samples_rad"].size() < 4u || p["joint_samples_rad"].size() > 64u)
                    return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_tcp_xyz_proposal_args");
                const auto& sc = runner_.Package().safety; samples.reserve(p["joint_samples_rad"].size());
                for (const auto& item : p["joint_samples_rad"]) {
                    std::array<double, 6> q{};
                    if (!ReqFiniteArr<6>(nlohmann::json{{"q", item}}, "q", q)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_joint_sample");
                    for (std::size_t i = 0; i < 6u; ++i) if (q[i] < sc.q_min[i] || q[i] > sc.q_max[i]) return fail(IpcErrorCode::INVALID_PAYLOAD, "q_rad_out_of_limits");
                    samples.push_back(q);
                }
            } else {
                if (!tcp_calib_active_) return fail(IpcErrorCode::NOT_READY, "tcp_calibration_not_started");
                if (p.contains("tcp_id") && !OptSafeStr(p, "tcp_id", tcp_calib_id_.c_str(), tid)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_tcp_id");
                if (p.contains("max_rms_mm") && (!OptFinite(p, "max_rms_mm", tcp_max_rms_mm_, max_rms) || max_rms <= 0.0 || max_rms > 20.0)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_max_rms_mm");
                samples = tcp_samples_;
            }
            planning::TcpCalibrationResult res{};
            if (const auto cs = planning::SolveTcpPivotCalibration(runner_.Package(), samples, max_rms, res); cs != planning::CalibrationStatus::OK) return fail(IpcErrorCode::PREFLIGHT_FAILED, planning::ToString(cs));
            if (const auto lts = tool_reg_.LoadToolsFromDisk(); lts != planning::CatalogStatus::OK) {
                return fail(lts == planning::CatalogStatus::IO_ERROR ? IpcErrorCode::IO_ERROR : IpcErrorCode::PREFLIGHT_FAILED, planning::ToString(lts));
            }
            planning::ToolEntry base_te{};
            const auto fts = tool_reg_.FindTool(tid, base_te);
            if (fts != planning::CatalogStatus::OK && fts != planning::CatalogStatus::NOT_FOUND) {
                return fail(fts == planning::CatalogStatus::IO_ERROR ? IpcErrorCode::IO_ERROR : IpcErrorCode::PREFLIGHT_FAILED, planning::ToString(fts));
            }
            const bool found_base = (fts == planning::CatalogStatus::OK);
            const std::string base_sha = found_base ? planning::ComputeToolEntrySha256(base_te) : std::string{};
            nlohmann::json pp = {{"subject_id", tid}, {"frame_id", "base"}, {"translation_mm", res.tcp_xyz_mm},
                                 {"rms_error_mm", res.rms_residual_mm}, {"max_error_mm", res.max_residual_mm}, {"sample_count", samples.size()}};
            if (found_base && base_sha.size() == 64u) pp["base_tool_sha256"] = base_sha;
            if (found_base && !base_te.orientation_source_sha256.empty()) pp["orientation_source_sha256"] = base_te.orientation_source_sha256;
            std::string psha; if (!HashProposalJson(pp, psha)) return fail(IpcErrorCode::IO_ERROR, "proposal_hash_failed");
            return ok_env("TCP_XYZ_PROPOSAL", {{"persisted", false}, {"calibration_kind", "TCP_XYZ_4PT"}, {"mount_frame", "flange"},
                {"proposal_id", "prop-xyz-" + psha.substr(0u, 16u)}, {"proposal_content_sha256", psha}, {"proposal_payload", std::move(pp)},
                {"tcp_id", tid}, {"tcp_xyz_mm", res.tcp_xyz_mm}, {"pivot_base_mm", res.pivot_base_mm},
                {"rms_residual_mm", res.rms_residual_mm}, {"max_residual_mm", res.max_residual_mm}, {"condition_number", res.condition_number},
                {"base_tool_found", found_base}, {"base_tool_sha256", base_sha},
                {"preserved_tcp_rpy_rad", found_base ? nlohmann::json(base_te.tcp_rpy_rad) : nlohmann::json(nullptr)},
                {"orientation_known", found_base ? base_te.orientation_known : false},
                {"orientation_source_sha256", found_base ? base_te.orientation_source_sha256 : std::string{}}});
        }
        if (req.type == "FINISH_CALIBRATION") {
            if (!tcp_calib_active_) return fail(IpcErrorCode::NOT_READY, "tcp_calibration_not_started");
            planning::TcpCalibrationResult res{};
            if (const auto cs = planning::SolveTcpPivotCalibration(runner_.Package(), tcp_samples_, tcp_max_rms_mm_, res); cs != planning::CalibrationStatus::OK) return fail(IpcErrorCode::PREFLIGHT_FAILED, planning::ToString(cs));
            if (tcp_calib_id_ == jobs_.ActiveToolSnapshot().tcp_id && !planning::MatchesCertifiedSafetyTcp(res.tcp_xyz_mm, jobs_.ActiveToolSnapshot().tcp_rpy_rad, runner_.Package().safety)) return fail(IpcErrorCode::PREFLIGHT_FAILED, "cannot_overwrite_certified_active_tcp");
            const auto ts = tool_reg_.UpsertTool({tcp_calib_id_, "base", "SVD 4-pt+ calibrated TCP", res.tcp_xyz_mm, jobs_.ActiveToolSnapshot().tcp_rpy_rad});
            if (ts != planning::CatalogStatus::OK) return fail(ts == planning::CatalogStatus::IO_ERROR ? IpcErrorCode::IO_ERROR : IpcErrorCode::PREFLIGHT_FAILED, planning::ToString(ts));
            if (!log_op("tcp_calibration_finished", "finish_tcp_calib", tcp_calib_id_)) return fail(IpcErrorCode::LOG_ERROR, "operator_event_log_failed");
            last_tcp_res_ = res; last_tcp_valid_ = true; tcp_calib_active_ = false;
            return ok_env("TCP_CALIBRATION_FINISHED", {{"tcp_id", tcp_calib_id_}, {"tcp_xyz_mm", res.tcp_xyz_mm}, {"pivot_base_mm", res.pivot_base_mm}, {"rms_residual_mm", res.rms_residual_mm}, {"max_residual_mm", res.max_residual_mm}, {"condition_number", res.condition_number}, {"tool_revision", tool_reg_.Revision()}});
        }
        if (req.type == "START_BASE_CALIBRATION") {
            std::string fid;
            if (!ReqStr(p, "frame_id", fid) || !IsSafeIpcId(fid) || fid == "base") return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_base_frame_id");
            if (!log_op("base_calibration_started", "start_base_calib", fid)) return fail(IpcErrorCode::LOG_ERROR, "operator_event_log_failed");
            base_frame_id_ = fid; base_points_.clear(); base_calib_active_ = true; return ok_env("BASE_CALIBRATION_STARTED", {{"frame_id", fid}, {"points_recorded", 0u}});
        }
        if (req.type == "RECORD_BASE_POINT") {
            if (!base_calib_active_) return fail(IpcErrorCode::NOT_READY, "base_calibration_not_started");
            if (base_points_.size() >= 3u) return fail(IpcErrorCode::INVALID_PAYLOAD, "already_recorded_three_points");
            std::array<double, 3> pt{}, rpy{};
            if (p.contains("point_base_mm")) { if (!ReqFiniteArr<3>(p, "point_base_mm", pt) || std::hypot(pt[0], std::hypot(pt[1], pt[2])) > kMaxCoordMm) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_point_base_mm"); }
            else if (!planning::ComputeAuthoritativeTcpPose11(runner_.Package(), jobs_.ActiveToolSnapshot(), runner_.CurrentAllJointPositions(), pt, rpy)) return fail(IpcErrorCode::PREFLIGHT_FAILED, "fk_pose_failed");
            if (!log_op("base_calibration_point_recorded", "record_base_pt", base_frame_id_)) return fail(IpcErrorCode::LOG_ERROR, "operator_event_log_failed");
            base_points_.push_back(pt); return ok_env("BASE_POINT_RECORDED", {{"frame_id", base_frame_id_}, {"points_recorded", base_points_.size()}, {"point_base_mm", pt}});
        }
        if (req.type == "SOLVE_BASE_3PT_PROPOSAL") {
            std::string fid = base_frame_id_; std::vector<std::array<double, 3>> pts;
            if (p.contains("points_base_mm")) {
                if (!ReqStr(p, "frame_id", fid) || !IsSafeIpcId(fid) || fid == "base" ||
                    !p["points_base_mm"].is_array() || p["points_base_mm"].size() != 3u) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_base_3pt_proposal_args");
                for (const auto& item : p["points_base_mm"]) {
                    std::array<double, 3> pt{};
                    if (!ReqFiniteArr<3>(nlohmann::json{{"p", item}}, "p", pt) || std::hypot(pt[0], std::hypot(pt[1], pt[2])) > kMaxCoordMm) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_point_base_mm");
                    pts.push_back(pt);
                }
            } else {
                if (!base_calib_active_) return fail(IpcErrorCode::NOT_READY, "base_calibration_not_started");
                if (base_points_.size() != 3u) return fail(IpcErrorCode::PREFLIGHT_FAILED, "three_base_points_required");
                pts = base_points_;
            }
            planning::CalibratedFrameEntry fe{};
            if (const auto cs = planning::SolveWorkpieceFrame3Point(fid, pts[0], pts[1], pts[2], fe); cs != planning::CalibrationStatus::OK) return fail(IpcErrorCode::PREFLIGHT_FAILED, planning::ToString(cs));
            const std::array<double, 3> xyz{fe.transform_parent_to_frame[3], fe.transform_parent_to_frame[7], fe.transform_parent_to_frame[11]};
            const std::array<double, 3> rpy = Mat16ToRpyZyx(fe.transform_parent_to_frame);
            nlohmann::json pp = {{"subject_id", fe.frame_id}, {"frame_id", "base"}, {"translation_mm", xyz}, {"rpy_rad", rpy}, {"sample_count", 3ULL}};
            std::string psha; if (!HashProposalJson(pp, psha)) return fail(IpcErrorCode::IO_ERROR, "proposal_hash_failed");
            return ok_env("BASE_3PT_PROPOSAL", {{"persisted", false}, {"calibration_kind", "BASE_4PT"}, {"mount_frame", "flange"},
                {"proposal_id", "prop-b3-" + psha.substr(0u, 16u)}, {"proposal_content_sha256", psha}, {"proposal_payload", std::move(pp)},
                {"frame_id", fe.frame_id}, {"parent_id", fe.parent_id}, {"transform_parent_to_frame", fe.transform_parent_to_frame},
                {"base_xyz_mm", xyz}, {"base_rpy_rad", rpy}});
        }
        if (req.type == "FINISH_BASE_CALIBRATION") {
            if (!base_calib_active_) return fail(IpcErrorCode::NOT_READY, "base_calibration_not_started");
            if (base_points_.size() != 3u) return fail(IpcErrorCode::PREFLIGHT_FAILED, "three_base_points_required");
            planning::CalibratedFrameEntry fe{};
            if (const auto cs = planning::SolveWorkpieceFrame3Point(base_frame_id_, base_points_[0], base_points_[1], base_points_[2], fe); cs != planning::CalibrationStatus::OK) return fail(IpcErrorCode::PREFLIGHT_FAILED, planning::ToString(cs));
            if (const auto fs = frame_reg_.UpsertFrame(fe); fs != planning::CalibrationStatus::OK) return fail(MapFrameErr(fs), planning::ToString(fs));
            ClearObservedWorkpiecePose();
            if (!log_op("base_calibration_finished", "finish_base_calib", fe.frame_id)) return fail(IpcErrorCode::LOG_ERROR, "operator_event_log_failed");
            base_calib_active_ = false; return ok_env("BASE_CALIBRATION_FINISHED", {{"frame_id", fe.frame_id}, {"parent_id", fe.parent_id}, {"transform_parent_to_frame", fe.transform_parent_to_frame}, {"frame_revision", frame_reg_.Revision()}});
        }
        if (req.type == "SCAN_START") {
            std::string wpf, proj_id, asset_id, seam_id, preset, jtype; double seam_len = 30.0;
            if (!ReqStr(p, "workpiece_frame_id", wpf) || !IsSafeIpcId(wpf) || wpf == "base" || !OptSafeStr(p, "project_id", "proj_scan", proj_id) || !OptSafeStr(p, "scan_asset_id", "scan_live", asset_id) || !OptSafeStr(p, "seam_id", "seam_01", seam_id) || !OptFinite(p, "seam_length_mm", 30.0, seam_len) || seam_len < 5.0 || seam_len > 2000.0) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_scan_start_args");
            if ((p.contains("fixture_preset") && (!ReqStr(p, "fixture_preset", preset) || !IsSafeIpcId(preset))) || (p.contains("joint_type") && (!ReqStr(p, "joint_type", jtype) || !IsSafeIpcId(jtype)))) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_scan_preset_or_joint_type");
            if (!jtype.empty()) {
                const char* mapped = (jtype == "V_GROOVE") ? "laser_v_groove" : ((jtype == "LAP_JOINT") ? "laser_lap" : ((jtype == "FILLET_JOINT") ? "laser_fillet" : nullptr));
                if (mapped == nullptr || (!preset.empty() && preset != mapped)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_or_conflicting_joint_type");
                if (preset.empty()) preset = mapped;
            }
            nlohmann::json obstacles = nlohmann::json::array();
            if (p.contains("fixture_obstacles")) { if (!p["fixture_obstacles"].is_array() || p["fixture_obstacles"].size() > 64u) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_fixture_obstacles"); obstacles = p["fixture_obstacles"]; }
            has_pending_proposal_ = false; pending_ = {}; review_state_ = "none"; if (ctx_ != nullptr) ctx_->NotifyPostCommandAccepted("SCAN_START");
            if (accepted_scan_job_active_) ClearAcceptedScanJob(ts_ms);
            if (perception_ep_.empty()) { perception_online_ = false; return fail(IpcErrorCode::NOT_READY, "perception_endpoint_unconfigured"); }
            std::vector<planning::CalibratedFrameEntry> frames;
            if (const auto fs = frame_reg_.ListFrames(frames); fs != planning::CalibrationStatus::OK) return fail(MapFrameErr(fs), planning::ToString(fs));
            std::array<double, 16> exp_tf{}; bool found_wpf = false; nlohmann::json farr = nlohmann::json::array();
            for (const auto& f : frames) { if (f.frame_id == wpf) { found_wpf = true; exp_tf = f.transform_parent_to_frame; } farr.push_back({{"frame_id", f.frame_id}, {"parent_id", f.parent_id}, {"transform_parent_to_frame", f.transform_parent_to_frame}}); }
            if (!found_wpf) return fail(IpcErrorCode::PREFLIGHT_FAILED, "uncalibrated_workpiece_frame");
            const uint64_t cap_ns = std::max<uint64_t>(1ULL, (logger_ != nullptr) ? logger_->NowNs() : dataplane::DefaultMonotonicNowNs());
            const nlohmann::json world_doc = {{"schema_version", "world-snapshot/0.1"}, {"ts_ns", cap_ns}, {"scene_revision", ++job_seq_}, {"producer", "robotcontroller"}, {"units", {{"length", "mm"}, {"angle", "rad"}}}, {"frames", std::move(farr)}, {"obstacles", std::move(obstacles)}};
            planning::ValidatedSceneView pre_scene{};
            if (planning::ParseWorldSnapshotForPlanning(world_doc.dump(-1, ' ', false, nlohmann::json::error_handler_t::replace), pre_scene) != planning::CollisionVerdict::CLEAR) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_scene_or_fixture_obstacles");
            const auto rpc_t0 = std::chrono::steady_clock::now(); nlohmann::json w_rep, s_rep;
            if (!CallPerceptionIpc("SET_WORLD_SNAPSHOT", cid + "-ws", ts_ms, {{"world_snapshot", world_doc}}, static_cast<int>(perception_timeout_ms_), w_rep)) return fail(IpcErrorCode::IO_ERROR, "perception_unavailable");
            if (w_rep["type"].get<std::string>() != "WORLD_SNAPSHOT_ACK") return fail(IpcErrorCode::PREFLIGHT_FAILED, "perception_rejected_world_snapshot");
            const int rem_ms = static_cast<int>(perception_timeout_ms_) - static_cast<int>(std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - rpc_t0).count());
            nlohmann::json ex_req{{"project_id", proj_id}, {"scan_asset_id", asset_id}, {"workpiece_frame_id", wpf}, {"seam_id", seam_id}, {"seam_length_mm", seam_len}};
            if (!preset.empty()) ex_req["fixture_preset"] = preset;
            if (!jtype.empty()) ex_req["joint_type"] = jtype;
            if (!CallPerceptionIpc("SCAN_EXTRACT_SEAM", cid, ts_ms, ex_req, rem_ms, s_rep)) return fail(IpcErrorCode::IO_ERROR, "perception_unavailable");
            if (s_rep["type"].get<std::string>() != "SEAM_PROPOSAL" || !s_rep["payload"].contains("seam_proposal") || !s_rep["payload"]["seam_proposal"].is_object() || !s_rep["payload"].contains("world_snapshot") || !s_rep["payload"]["world_snapshot"].is_object()) return fail(IpcErrorCode::PREFLIGHT_FAILED, "perception_scan_failed");
            const auto& sp = s_rep["payload"]["seam_proposal"]; std::string sv, rev_st, len_u, ang_u; PendingProposal prop{};
            if (!ReqStr(sp, "schema_version", sv) || sv != "seam-proposal/0.1" || !ReqStr(sp, "review_status", rev_st) || rev_st != "proposal" || !ReqStr(sp, "proposal_id", prop.proposal_id) || !IsSafeIpcId(prop.proposal_id) ||
                !ReqStr(sp, "project_id", prop.project_id) || !IsSafeIpcId(prop.project_id) || !ReqStr(sp, "scan_asset_id", prop.scan_asset_id) || !IsSafeIpcId(prop.scan_asset_id) || !ReqStr(sp, "workpiece_frame_id", prop.workpiece_frame_id) || prop.workpiece_frame_id != wpf ||
                !ReqStr(sp, "seam_id", prop.seam_id) || !IsSafeIpcId(prop.seam_id) || !ReqStr(sp, "model_id", prop.model_id) || !IsSafeIpcId(prop.model_id) || !ReqStr(sp, "model_version", prop.model_version) || !IsPrintableVer(prop.model_version) ||
                !ReqPosU64(sp, "ts_ns", prop.ts_ns) || !ReqPosU64(sp, "scene_revision", prop.scene_revision) || !ReqPosU64(sp, "scan_revision", prop.scan_revision) || !ReqFinite(sp, "confidence", prop.confidence) || prop.confidence <= 0.0 || prop.confidence > 1.0 ||
                !ReqFinite(sp, "rms_residual_mm", prop.rms_residual_mm) || prop.rms_residual_mm < 0.0 || !sp.contains("units") || !sp["units"].is_object() || !ReqStr(sp["units"], "length", len_u) || !ReqStr(sp["units"], "angle", ang_u) || len_u != "mm" || ang_u != "rad" ||
                !ReqFiniteArr<16>(sp, "T_base_workpiece", prop.t_base_workpiece) || !ReqFiniteArr<3>(sp, "surface_normal_wp", prop.surface_normal_wp) || !ReqFiniteArr<3>(sp, "seam_tangent_wp", prop.seam_tangent_wp) ||
                !sp.contains("seam_points_wp_mm") || !sp["seam_points_wp_mm"].is_array() || sp["seam_points_wp_mm"].size() < 2u || sp["seam_points_wp_mm"].size() > 128u) return fail(IpcErrorCode::PREFLIGHT_FAILED, "invalid_or_untrusted_seam_proposal");
            std::array<double, 16> inv_tf{}; double inv_err = 0.0;
            if (!adapters::VerifyRigidTransformAndInverse(prop.t_base_workpiece, inv_tf, inv_err)) return fail(IpcErrorCode::PREFLIGHT_FAILED, "invalid_proposal_transform");
            for (std::size_t i = 0; i < 16u; ++i) if (std::fabs(prop.t_base_workpiece[i] - exp_tf[i]) > 1e-4) return fail(IpcErrorCode::PREFLIGHT_FAILED, "proposal_transform_mismatch");
            const double nn = std::hypot(prop.surface_normal_wp[0], std::hypot(prop.surface_normal_wp[1], prop.surface_normal_wp[2])), tn = std::hypot(prop.seam_tangent_wp[0], std::hypot(prop.seam_tangent_wp[1], prop.seam_tangent_wp[2]));
            const double nt_dot = prop.surface_normal_wp[0] * prop.seam_tangent_wp[0] + prop.surface_normal_wp[1] * prop.seam_tangent_wp[1] + prop.surface_normal_wp[2] * prop.seam_tangent_wp[2];
            if (std::fabs(nn - 1.0) > 1e-3 || std::fabs(tn - 1.0) > 1e-3 || std::fabs(nt_dot) > 1e-3) return fail(IpcErrorCode::PREFLIGHT_FAILED, "invalid_proposal_basis");
            for (const auto& item : sp["seam_points_wp_mm"]) {
                std::array<double, 3> pt{};
                if (!ReqFiniteArr<3>(nlohmann::json{{"p", item}}, "p", pt) || std::hypot(pt[0], std::hypot(pt[1], pt[2])) > kMaxCoordMm) return fail(IpcErrorCode::PREFLIGHT_FAILED, "invalid_seam_point");
                prop.seam_points_wp_mm.push_back(pt);
            }
            const auto& a = prop.seam_points_wp_mm.front(); const auto& b = prop.seam_points_wp_mm.back();
            if (std::hypot(b[0] - a[0], std::hypot(b[1] - a[1], b[2] - a[2])) < 1.0) return fail(IpcErrorCode::PREFLIGHT_FAILED, "degenerate_seam_length");
            planning::ValidatedSceneView rep_scene{};
            if (planning::ParseWorldSnapshotForPlanning(s_rep["payload"]["world_snapshot"].dump(-1, ' ', false, nlohmann::json::error_handler_t::replace), rep_scene) != planning::CollisionVerdict::CLEAR ||
                rep_scene.scene_revision != pre_scene.scene_revision || prop.scene_revision != pre_scene.scene_revision || rep_scene.obstacles_base.size() != pre_scene.obstacles_base.size()) return fail(IpcErrorCode::PREFLIGHT_FAILED, "invalid_reply_world_snapshot");
            if (!log_op("scan_proposal_received", "scan_start", prop.proposal_id)) return fail(IpcErrorCode::LOG_ERROR, "operator_event_log_failed");
            prop.scan_q11 = runner_.CurrentAllJointPositions();
            pre_scene.ts_ns = cap_ns; scene_captured_ns_ = cap_ns; last_scene_ = std::move(pre_scene); pending_ = std::move(prop); has_pending_proposal_ = true; review_state_ = "proposal"; last_collision_ = {planning::CollisionVerdict::CLEAR, "", 0, -1, 0.0};
            return ok_env("SCAN_PROPOSAL_READY", {{"proposal_id", pending_.proposal_id}, {"workpiece_frame_id", pending_.workpiece_frame_id}, {"review_status", "proposal"}, {"confidence", pending_.confidence}, {"rms_residual_mm", pending_.rms_residual_mm}, {"scene_revision", pending_.scene_revision}, {"scan_revision", pending_.scan_revision}, {"seam_points_wp_mm", pending_.seam_points_wp_mm}, {"surface_normal_wp", pending_.surface_normal_wp}});
        }
        if (!has_pending_proposal_ || review_state_ != "proposal") return fail(IpcErrorCode::NOT_READY, "no_pending_seam_proposal");
        std::string pid, decision; double max_age_ms = 30000.0;
        if (!ReqStr(p, "proposal_id", pid) || !IsSafeIpcId(pid) || !ReqStr(p, "decision", decision) || (decision != "accept" && decision != "reject") || !OptFinite(p, "max_scene_age_ms", 30000.0, max_age_ms) || max_age_ms <= 0.0 || max_age_ms > 600000.0) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_review_args");
        if (pid != pending_.proposal_id) return fail(IpcErrorCode::PREFLIGHT_STALE, "proposal_id_mismatch");
        if (decision == "reject") {
            if (!log_op("operator_reject", "reject_seam", pid)) return fail(IpcErrorCode::LOG_ERROR, "operator_event_log_failed");
            has_pending_proposal_ = false; pending_ = {}; review_state_ = "rejected"; return ok_env("SEAM_PROPOSAL_REVIEWED", {{"proposal_id", pid}, {"decision", "reject"}, {"review_status", "rejected"}});
        }
        if (MaxDiff11(runner_.CurrentAllJointPositions(), pending_.scan_q11) > 1e-6) { has_pending_proposal_ = false; pending_ = {}; review_state_ = "none"; return fail(IpcErrorCode::PREFLIGHT_STALE, "post_scan_pose_changed"); }
        if (weld_ == nullptr || !weld_->ProcessController().IsRecipeConfigured()) return fail(IpcErrorCode::NOT_READY, "weld_recipe_not_configured");
        return BuildAndPreflightAcceptedWeldJob(active_model_id, cid, ts_ms, std::max<uint64_t>(1ULL, static_cast<uint64_t>(std::llround(max_age_ms * 1000000.0))), out_resp, out_err);
    } catch (...) {
        out_err = IpcErrorCode::INVALID_PAYLOAD;
        out_resp = {"ipc/1.0", "ERROR", req.correlation_id, ts_ms, {{"ok", false}, {"error_code", "INVALID_PAYLOAD"}, {"detail", "coordinator_exception"}}};
        return true;
    }
}
}  // namespace robotcontroller::ipc

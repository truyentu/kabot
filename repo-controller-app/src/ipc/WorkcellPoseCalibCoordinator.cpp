#include "robotcontroller/ipc/WorkcellPoseCalibCoordinator.hpp"
#include "robotcontroller/ipc/MultiSeamCadZoneCoordinator.hpp"
#include "robotcontroller/ipc/PositionerRtcpCoordinator.hpp"
#include "robotcontroller/ipc/ScanToWeldCoordinator.hpp"
#include "robotcontroller/planning/CalibrationSetRegistry.hpp"
#include "robotcontroller/planning/TeachingArtifactHasher.hpp"
#include <algorithm>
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
bool OptBool(const nlohmann::json& j, const char* k, bool def, bool& out) noexcept { const auto it = j.find(k); return (it == j.end()) ? (out = def, true) : (it->is_boolean() && (out = it->get<bool>(), true)); }
bool ReqFinite(const nlohmann::json& j, const char* k, double& out) noexcept { const auto it = j.find(k); return it != j.end() && it->is_number() && (out = it->get<double>(), std::isfinite(out)); }
bool OptFinite(const nlohmann::json& j, const char* k, double def, double& out) noexcept { return (j.find(k) == j.end()) ? (out = def, true) : ReqFinite(j, k, out); }
bool ReqPosU64(const nlohmann::json& j, const char* k, uint64_t& out) noexcept {
    const auto it = j.find(k); if (it == j.end() || !it->is_number_integer()) return false;
    return it->is_number_unsigned() ? ((out = it->get<uint64_t>()) > 0ULL) : (it->get<int64_t>() > 0 && (out = static_cast<uint64_t>(it->get<int64_t>()), true));
}
template <std::size_t N> bool ReqFiniteArr(const nlohmann::json& j, const char* k, std::array<double, N>& out) noexcept {
    const auto it = j.find(k); if (it == j.end() || !it->is_array() || it->size() != N) return false;
    for (std::size_t i = 0; i < N; ++i) { if (!(*it)[i].is_number() || !std::isfinite((*it)[i].get<double>())) return false; out[i] = (*it)[i].get<double>(); }
    return true;
}
template <std::size_t N> bool ReqArrSeq(const nlohmann::json& j, const char* k, std::size_t min_n, std::size_t max_n, std::vector<std::array<double, N>>& out) {
    const auto it = j.find(k); if (it == j.end() || !it->is_array() || it->size() < min_n || it->size() > max_n) return false;
    out.clear(); out.reserve(it->size());
    for (const auto& elem : *it) {
        std::array<double, N> a{}; if (!elem.is_array() || elem.size() != N) return false;
        for (std::size_t i = 0; i < N; ++i) { if (!elem[i].is_number() || !std::isfinite(elem[i].get<double>())) return false; a[i] = elem[i].get<double>(); }
        out.push_back(a);
    }
    return true;
}
double MaxDiff11(const std::array<double, 11>& a, const std::array<double, 11>& b) noexcept { double m = 0.0; for (std::size_t i = 0; i < 11u; ++i) m = std::max(m, std::fabs(a[i] - b[i])); return m; }
bool InQ6(const robotcore::safety::SafetyConfig& sc, const std::array<double, 6>& q) noexcept { for (std::size_t j = 0; j < 6u; ++j) if (q[j] < sc.q_min[j] || q[j] > sc.q_max[j]) return false; return true; }
IpcErrorCode MapCalibErr(planning::CalibrationStatus s) noexcept {
    return (s == planning::CalibrationStatus::IO_ERROR) ? IpcErrorCode::IO_ERROR : ((s == planning::CalibrationStatus::INVALID_ARGUMENT || s == planning::CalibrationStatus::INSUFFICIENT_POINTS) ? IpcErrorCode::INVALID_PAYLOAD : IpcErrorCode::PREFLIGHT_FAILED);
}
}  // namespace

WorkcellPoseCalibCoordinator::WorkcellPoseCalibCoordinator(CellSharedContext& ctx) : ctx_(ctx) {}
WorkcellPoseCalibCoordinator::~WorkcellPoseCalibCoordinator() = default;
void WorkcellPoseCalibCoordinator::ClearPoseProposal() noexcept {
    has_pose_proposal_ = false; pending_pose_ = {}; if (pose_review_status_ == "proposal") pose_review_status_ = "none";
}

void WorkcellPoseCalibCoordinator::SyncSensorCalibrationState(const std::string& active_model_id) noexcept {
    try {
        if (!ctx_.perception_online) sensor_synced_to_perception_ = false;
        if (!ctx_.runner.IsConfigured() || active_model_id.empty()) {
            synced_model_id_.clear(); sensor_reg_.ConfigurePath({}); sensor_calib_ = {}; sensor_calib_corrupt_ = sensor_synced_to_perception_ = has_pose_proposal_ = dp_armed_ = false; return;
        }
        if (active_model_id == synced_model_id_) return;
        synced_model_id_ = active_model_id; sensor_calib_ = {}; sensor_calib_corrupt_ = sensor_synced_to_perception_ = false;
        sensor_reg_.ConfigurePath((ctx_.workspace.tools_dir.empty() ? (ctx_.workspace.jobs_dir / "tools") : ctx_.workspace.tools_dir) / "sensors" / active_model_id);
        planning::PersistedSensorCalib loaded{}; const auto ls = sensor_reg_.LoadLatest(loaded);
        if (ls == planning::CalibrationStatus::OK) sensor_calib_ = loaded; else if (ls != planning::CalibrationStatus::NOT_FOUND) sensor_calib_corrupt_ = true;
    } catch (...) { sensor_calib_corrupt_ = true; sensor_synced_to_perception_ = false; }
}

bool WorkcellPoseCalibCoordinator::SyncSensorToPerception(const std::string& cid, int64_t ts_ms, int timeout_ms, IpcErrorCode& out_err, std::string& out_det) {
    if (sensor_calib_.mount_frame != "flange") {
        sensor_synced_to_perception_ = false; out_err = IpcErrorCode::PREFLIGHT_FAILED; out_det = "sensor_mount_frame_not_flange"; return false;
    }
    nlohmann::json rep;
    if (!ctx_.CallPerceptionIpc("SET_SENSOR_CALIBRATION", cid + "-sc", ts_ms, {{"calibration_id", sensor_calib_.sensor_id}, {"T_flange_sensor", sensor_calib_.T_flange_sensor}}, timeout_ms, rep)) {
        sensor_synced_to_perception_ = false; out_err = IpcErrorCode::IO_ERROR; out_det = "perception_unavailable"; return false;
    }
    if (rep.value("type", "") != "SENSOR_CALIBRATION_ACK") { sensor_synced_to_perception_ = false; out_err = IpcErrorCode::PREFLIGHT_FAILED; out_det = "perception_rejected_sensor_calibration"; return false; }
    return (sensor_synced_to_perception_ = true);
}

void WorkcellPoseCalibCoordinator::OnPostCommandAccepted(const std::string& req_type) noexcept {
    try {
        if (req_type == "SELECT_ROBOT_MODEL") {
            synced_model_id_.clear(); last_abc_valid_ = last_base4_valid_ = has_pose_proposal_ = dp_armed_ = false; pending_pose_ = {}; pose_review_status_ = "none"; accepted_pose_id_.clear(); accepted_wp_frame_id_.clear();
            accepted_t_base_wp_ = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1}; accepted_pose_rms_mm_ = accepted_inlier_ratio_ = accepted_confidence_ = 0.0;
        } else if (req_type == "SELECT_ACTIVE_TOOL" || req_type == "UPSERT_TOOL" || req_type == "CALIBRATE_TCP_ORIENTATION_ABC" || req_type == "PUBLISH_CALIBRATION_SET") {
            if (req_type == "UPSERT_TOOL" || req_type == "PUBLISH_CALIBRATION_SET") (void)ctx_.tool_reg.LoadToolsFromDisk();
            if (req_type == "PUBLISH_CALIBRATION_SET") { synced_model_id_.clear(); sensor_synced_to_perception_ = false; }
            has_pose_proposal_ = dp_armed_ = false; pending_pose_ = {}; if (pose_review_status_ != "none") pose_review_status_ = "none";
        } else if (req_type == "LOAD_JOB" || req_type == "IMPORT_WELD_JOB" || req_type == "PLAN_CONTINUOUS_WELD_JOB" || req_type == "PLAN_RTCP_WELD_JOB" || req_type == "SCAN_START" ||
                   req_type == "REVIEW_SEAM_PROPOSAL" || req_type == "CALIBRATE_BASE_INDIRECT_4PT" || req_type == "FINISH_BASE_CALIBRATION" || req_type == "SET_POSITIONER_ANGLE" || req_type == "START_POSITIONER_CALIB" || req_type == "PLAN_MULTISEAM_WELD_JOB" || req_type == "CALIBRATE_EXTERNAL_ROOT_4PIN" || req_type == "CONFIGURE_WORKSPACE_ZONES") {
            has_pose_proposal_ = dp_armed_ = false; pending_pose_ = {}; pose_review_status_ = "none";
        }
    } catch (...) {}
}

bool WorkcellPoseCalibCoordinator::TryInterceptCommand(const IpcEnvelope& req, const std::string& active_model_id, int64_t ts_ms, IpcEnvelope& out_resp, IpcErrorCode& out_err) {
    try {
        SyncSensorCalibrationState(active_model_id);
        const auto& p = req.payload; const auto& cid = req.correlation_id;
        auto* pos = ctx_.Positioner(); auto* scan = ctx_.Scan();
        auto fail = [&](IpcErrorCode c, const std::string& d) { out_err = c; out_resp = {"ipc/1.0", "ERROR", cid, ts_ms, {{"ok", false}, {"error_code", ToString(c)}, {"detail", d}}}; return true; };
        auto ok_env = [&](const char* t, nlohmann::json body) { out_err = IpcErrorCode::NONE; body["ok"] = true; out_resp = {"ipc/1.0", t, cid, ts_ms, std::move(body)}; return true; };
        auto log_op = [&](const char* ev, const char* act, const std::string& rsn, double delta = 0.0) { return ctx_.logger == nullptr || !ctx_.logger->IsOpen() || ctx_.logger->LogOperatorEvent({0, ev, "", "", act, rsn, cid, -1, delta}) == dataplane::LogStatus::OK; };
        const bool cfgd = ctx_.runner.IsConfigured() && !active_model_id.empty(), he_synced = sensor_synced_to_perception_ && ctx_.perception_online;
        if (req.type == "GET_HAND_EYE_STATE") {
            return ok_env("HAND_EYE_STATE", {{"configured", cfgd}, {"sensor_id", sensor_calib_.sensor_id}, {"mount_frame", sensor_calib_.mount_frame}, {"calibrated", sensor_calib_.calibrated && !sensor_calib_corrupt_}, {"corrupt", sensor_calib_corrupt_}, {"synced_to_perception", he_synced}, {"revision", sensor_reg_.Revision()}, {"sample_count", sensor_calib_.sample_count}, {"rms_residual_mm", sensor_calib_.rms_residual_mm}, {"max_residual_mm", sensor_calib_.max_residual_mm}, {"max_rot_residual_deg", sensor_calib_.max_rot_residual_deg}, {"condition_number", sensor_calib_.condition_number}, {"T_flange_sensor", sensor_calib_.T_flange_sensor}});
        }
        if (req.type == "GET_WORKCELL_6D_STATE") {
            const bool dp_ok = dp_armed_ && pos != nullptr && pos->HasArmedRtcpJob() && !pos->IsMultiSeamArmed();
            const auto col = (scan != nullptr) ? scan->LastCollision() : planning::CollisionReport{planning::CollisionVerdict::CLEAR, "", 0, -1, 0.0};
            const auto* obs = (scan != nullptr) ? &scan->ObservedWorkpiecePose() : nullptr;
            const std::array<double, 16> id16{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
            return ok_env("WORKCELL_6D_STATE", {{"configured", cfgd}, {"perception_configured", !ctx_.perception_ep.empty()}, {"perception_online", ctx_.perception_online}, {"sensor_id", sensor_calib_.sensor_id}, {"hand_eye_calibrated", sensor_calib_.calibrated && !sensor_calib_corrupt_}, {"hand_eye_corrupt", sensor_calib_corrupt_}, {"hand_eye_synced", he_synced}, {"hand_eye_revision", sensor_reg_.Revision()}, {"hand_eye_rms_mm", sensor_calib_.rms_residual_mm}, {"hand_eye_rot_deg", sensor_calib_.max_rot_residual_deg}, {"T_flange_sensor", sensor_calib_.T_flange_sensor}, {"last_abc_valid", last_abc_valid_}, {"last_abc_tcp_id", last_abc_tcp_id_}, {"last_abc_rpy_rad", last_abc_.tcp_rpy_rad}, {"last_base4_valid", last_base4_valid_}, {"last_base4_frame_id", last_base4_.frame.frame_id}, {"last_base4_rms_mm", last_base4_.rms_error_mm}, {"has_pose_proposal", has_pose_proposal_}, {"pose_review_status", pose_review_status_}, {"pose_proposal_id", has_pose_proposal_ ? pending_pose_.proposal_id : accepted_pose_id_}, {"workpiece_frame_id", has_pose_proposal_ ? pending_pose_.workpiece_frame_id : accepted_wp_frame_id_}, {"pose_rms_mm", has_pose_proposal_ ? pending_pose_.rms_residual_mm : accepted_pose_rms_mm_}, {"pose_inlier_ratio", has_pose_proposal_ ? pending_pose_.inlier_ratio : accepted_inlier_ratio_}, {"pose_confidence", has_pose_proposal_ ? pending_pose_.confidence : accepted_confidence_}, {"T_base_workpiece", has_pose_proposal_ ? pending_pose_.t_base_workpiece : accepted_t_base_wp_}, {"has_verified_world", scan != nullptr && scan->LastVerifiedWorldSnapshot() != nullptr}, {"has_observed_pose_overlay", obs != nullptr && obs->valid}, {"observed_workpiece_frame_id", (obs != nullptr && obs->valid) ? obs->frame_id : ""}, {"observation_revision", (obs != nullptr && obs->valid) ? obs->observation_revision : 0ULL}, {"observed_nominal_calibration_revision", (obs != nullptr && obs->valid) ? obs->nominal_calibration_revision : 0ULL}, {"T_base_workpiece_observed", (obs != nullptr && obs->valid) ? obs->t_base_workpiece_observed : id16}, {"dp_armed", dp_ok}, {"last_dp_cost", last_dp_cost_}, {"last_dp_max_gravity_deg", last_dp_max_grav_deg_}, {"last_dp_min_sigma", last_dp_min_sigma_}, {"last_dp_used_numerical_ik", last_dp_used_num_ik_}, {"last_collision_verdict", planning::ToString(col.verdict)}, {"last_colliding_id", col.colliding_id}});
        }

        const bool is_cal = (req.type == "CALIBRATE_TCP_ORIENTATION_ABC" || req.type == "CALIBRATE_BASE_INDIRECT_4PT" || req.type == "CALIBRATE_HAND_EYE" ||
                             req.type == "SOLVE_TCP_ABC_PROPOSAL" || req.type == "SOLVE_BASE_4PT_PROPOSAL" || req.type == "SOLVE_HAND_EYE_PROPOSAL");
        const bool is_ops = (req.type == "LOCATE_WORKPIECE_6D" || req.type == "REVIEW_WORKPIECE_POSE" || req.type == "OPTIMIZE_RTCP_WELD_JOB");
        if (!is_cal && !is_ops) return false;
        if (!cfgd) return fail(IpcErrorCode::NOT_READY, "unconfigured");
        if (ctx_.runner.State() == jobs::RunnerState::IDLE) {
            if (const auto hw = ctx_.runner.StepCycle(); hw != jobs::MotionStatus::OK) { SyncFaultLatchToJobs(ctx_.runner, ctx_.jobs); return fail((hw == jobs::MotionStatus::LOG_ERROR) ? IpcErrorCode::LOG_ERROR : IpcErrorCode::FAULT_LATCHED, jobs::ToString(hw)); }
        }
        if (ctx_.runner.State() == jobs::RunnerState::FAULT_LATCHED || (ctx_.weld != nullptr && ctx_.weld->IsWeldFaultLatched())) return fail(IpcErrorCode::FAULT_LATCHED, "FAULT_LATCHED");
        if (ctx_.runner.State() != jobs::RunnerState::IDLE || IsActiveJob(ctx_.jobs.State()) || (pos != nullptr && pos->IsRtcpJobActive()) ||
            (ctx_.weld != nullptr && ctx_.weld->ProcessController().State() != welding::WeldState::IDLE)) return fail(IpcErrorCode::BUSY, "motion_job_or_weld_active");
        if (!ctx_.runner.IsHomed()) return fail(IpcErrorCode::NOT_READY, "homing_required");
        if (is_cal && !jobs::AllowsManualTeachOrJog(ctx_.runner.Mode())) return fail(IpcErrorCode::MODE_FORBIDDEN, "calibration_requires_manual_t1");
        if (is_ops && !jobs::AllowsProgramPreflight(ctx_.runner.Mode())) return fail(IpcErrorCode::MODE_FORBIDDEN, "unsupported_mode");

        if (req.type == "CALIBRATE_TCP_ORIENTATION_ABC" || req.type == "SOLVE_TCP_ABC_PROPOSAL") {
            const bool proposal_only = (req.type == "SOLVE_TCP_ABC_PROPOSAL");
            std::string tid; std::array<double, 6> qr{}, qx{}, qy{}; planning::TcpOrientationAbcPolicy pol{}; const auto& sc = ctx_.runner.Package().safety;
            if (!OptSafeStr(p, "tcp_id", "tcp_calibrated", tid) || !ReqFiniteArr<6>(p, "q_ref_rad", qr) || !ReqFiniteArr<6>(p, "q_negx_rad", qx) || !ReqFiniteArr<6>(p, "q_negy_rad", qy) ||
                !InQ6(sc, qr) || !InQ6(sc, qx) || !InQ6(sc, qy) || !OptFinite(p, "min_baseline_mm", 10.0, pol.min_baseline_mm) || !OptFinite(p, "min_xy_angle_deg", 15.0, pol.min_xy_angle_deg))
                return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_tcp_abc_args");
            std::array<double, 3> xyz{};
            planning::ToolEntry ex{};
            const auto lts = ctx_.tool_reg.LoadToolsFromDisk();
            if (lts != planning::CatalogStatus::OK) {
                return fail(lts == planning::CatalogStatus::IO_ERROR ? IpcErrorCode::IO_ERROR : IpcErrorCode::PREFLIGHT_FAILED, planning::ToString(lts));
            }
            const auto fts = ctx_.tool_reg.FindTool(tid, ex);
            if (fts != planning::CatalogStatus::OK && fts != planning::CatalogStatus::NOT_FOUND) {
                return fail(fts == planning::CatalogStatus::IO_ERROR ? IpcErrorCode::IO_ERROR : IpcErrorCode::PREFLIGHT_FAILED, planning::ToString(fts));
            }
            const bool found_base = (fts == planning::CatalogStatus::OK);
            if (p.contains("preserved_tcp_xyz_mm")) { if (!ReqFiniteArr<3>(p, "preserved_tcp_xyz_mm", xyz) || std::hypot(xyz[0], std::hypot(xyz[1], xyz[2])) > kMaxCoordMm) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_preserved_tcp_xyz_mm"); }
            else if (found_base) xyz = ex.tcp_xyz_mm;
            else if (!proposal_only) xyz = ctx_.jobs.ActiveToolSnapshot().tcp_xyz_mm;
            else return fail(IpcErrorCode::NOT_READY, "preserved_tcp_xyz_required_for_unknown_tool");
            planning::TcpOrientationAbcResult res{};
            if (const auto cs = planning::SolveTcpOrientationAbc2Point(ctx_.runner.Package(), xyz, qr, qx, qy, res, pol); cs != planning::CalibrationStatus::OK) return fail(MapCalibErr(cs), planning::ToString(cs));
            if (proposal_only) {
                const std::string base_sha = found_base ? planning::ComputeToolEntrySha256(ex) : std::string{};
                nlohmann::json pp = {{"subject_id", tid}, {"frame_id", "base"}, {"translation_mm", res.preserved_tcp_xyz_mm}, {"rpy_rad", res.tcp_rpy_rad}, {"sample_count", 3ULL}};
                if (found_base && base_sha.size() == 64u) pp["base_tool_sha256"] = base_sha;
                std::string psha; if (!HashProposalJson(pp, psha)) return fail(IpcErrorCode::IO_ERROR, "proposal_hash_failed");
                return ok_env("TCP_ABC_PROPOSAL", {{"persisted", false}, {"calibration_kind", "TCP_ABC_ORIENT"}, {"mount_frame", "flange"},
                    {"proposal_id", "prop-abc-" + psha.substr(0u, 16u)}, {"proposal_content_sha256", psha}, {"proposal_payload", std::move(pp)},
                    {"tcp_id", tid}, {"preserved_tcp_xyz_mm", res.preserved_tcp_xyz_mm}, {"tcp_rpy_rad", res.tcp_rpy_rad}, {"r_flange_tcp", res.r_flange_tcp},
                    {"baseline_x_mm", res.baseline_x_mm}, {"baseline_y_mm", res.baseline_y_mm}, {"xy_angle_deg", res.xy_angle_deg},
                    {"roundtrip_frobenius", res.roundtrip_frobenius}, {"base_tool_found", found_base}, {"base_tool_sha256", base_sha}});
            }
            if (tid == ctx_.jobs.ActiveToolSnapshot().tcp_id && !planning::MatchesCertifiedSafetyTcp(res.preserved_tcp_xyz_mm, res.tcp_rpy_rad, sc))
                return fail(IpcErrorCode::PREFLIGHT_FAILED, "cannot_overwrite_certified_active_tcp");
            const auto ts = ctx_.tool_reg.UpsertTool({tid, "base", "6D 2-point ABC calibrated TCP", res.preserved_tcp_xyz_mm, res.tcp_rpy_rad});
            if (ts != planning::CatalogStatus::OK) return fail(ts == planning::CatalogStatus::IO_ERROR ? IpcErrorCode::IO_ERROR : IpcErrorCode::PREFLIGHT_FAILED, planning::ToString(ts));
            if (!log_op("tcp_abc_calibration_finished", "finish_tcp_abc", tid, res.xy_angle_deg)) return fail(IpcErrorCode::LOG_ERROR, "operator_event_log_failed");
            last_abc_ = res; last_abc_tcp_id_ = tid; last_abc_valid_ = true;
            return ok_env("TCP_ORIENTATION_ABC_CALIBRATED", {{"tcp_id", tid}, {"preserved_tcp_xyz_mm", res.preserved_tcp_xyz_mm}, {"tcp_rpy_rad", res.tcp_rpy_rad}, {"r_flange_tcp", res.r_flange_tcp}, {"baseline_x_mm", res.baseline_x_mm}, {"baseline_y_mm", res.baseline_y_mm}, {"xy_angle_deg", res.xy_angle_deg}, {"roundtrip_frobenius", res.roundtrip_frobenius}, {"tool_revision", ctx_.tool_reg.Revision()}});
        }

        if (req.type == "CALIBRATE_BASE_INDIRECT_4PT" || req.type == "SOLVE_BASE_4PT_PROPOSAL") {
            const bool proposal_only = (req.type == "SOLVE_BASE_4PT_PROPOSAL");
            std::string fid; std::vector<std::array<double, 3>> cad_pts, tcp_pts; planning::BaseIndirectPolicy pol{};
            if (!ReqStr(p, "frame_id", fid) || !IsSafeIpcId(fid) || fid == "base" || !ReqArrSeq<3>(p, "cad_points_wp_mm", 4u, 64u, cad_pts) ||
                !OptFinite(p, "max_error_mm", 1.5, pol.max_error_mm) || !OptFinite(p, "min_pairwise_distance_mm", 20.0, pol.min_pairwise_distance_mm))
                return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_base_indirect_args");
            if (p.contains("tcp_points_base_mm")) {
                if (!ReqArrSeq<3>(p, "tcp_points_base_mm", cad_pts.size(), cad_pts.size(), tcp_pts)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_tcp_points_base_mm");
            } else {
                std::vector<std::array<double, 6>> qs;
                if (!ReqArrSeq<6>(p, "joint_samples_rad", cad_pts.size(), cad_pts.size(), qs)) return fail(IpcErrorCode::INVALID_PAYLOAD, "missing_tcp_or_joint_samples");
                const auto& sc = ctx_.runner.Package().safety; tcp_pts.reserve(qs.size());
                for (const auto& q : qs) {
                    if (!InQ6(sc, q)) return fail(IpcErrorCode::INVALID_PAYLOAD, "q_out_of_limits");
                    std::array<double, 3> pt{}, rpy{};
                    if (!planning::ComputeAuthoritativeTcpPose(ctx_.runner.Package(), ctx_.jobs.ActiveToolSnapshot(), q, pt, rpy)) return fail(IpcErrorCode::PREFLIGHT_FAILED, "fk_pose_failed");
                    tcp_pts.push_back(pt);
                }
            }
            planning::BaseIndirectResult res{};
            if (const auto cs = planning::SolveBaseIndirectKabsch(fid, cad_pts, tcp_pts, res, pol); cs != planning::CalibrationStatus::OK) return fail(MapCalibErr(cs), planning::ToString(cs));
            if (proposal_only) {
                nlohmann::json pp = {{"subject_id", fid}, {"frame_id", "base"}, {"translation_mm", res.base_xyz_mm}, {"rpy_rad", res.base_rpy_rad},
                                     {"rms_error_mm", res.rms_error_mm}, {"max_error_mm", res.max_error_mm}, {"sample_count", cad_pts.size()}};
                std::string psha; if (!HashProposalJson(pp, psha)) return fail(IpcErrorCode::IO_ERROR, "proposal_hash_failed");
                return ok_env("BASE_4PT_PROPOSAL", {{"persisted", false}, {"calibration_kind", "BASE_4PT"}, {"mount_frame", "flange"},
                    {"proposal_id", "prop-b4-" + psha.substr(0u, 16u)}, {"proposal_content_sha256", psha}, {"proposal_payload", std::move(pp)},
                    {"frame_id", fid}, {"parent_id", "base"}, {"transform_parent_to_frame", res.frame.transform_parent_to_frame},
                    {"base_xyz_mm", res.base_xyz_mm}, {"base_rpy_rad", res.base_rpy_rad}, {"rms_error_mm", res.rms_error_mm},
                    {"max_error_mm", res.max_error_mm}, {"condition_number", res.condition_number}});
            }
            if (const auto fs = ctx_.frame_reg.UpsertFrame(res.frame); fs != planning::CalibrationStatus::OK) return fail(MapCalibErr(fs), planning::ToString(fs));
            if (scan != nullptr) scan->ClearObservedWorkpiecePose();
            if (!log_op("base_indirect_calibration_finished", "finish_base_indirect", fid, res.rms_error_mm)) return fail(IpcErrorCode::LOG_ERROR, "operator_event_log_failed");
            last_base4_ = res; last_base4_valid_ = true; if (scan != nullptr) scan->ClearAcceptedScanJob(ts_ms);
            return ok_env("BASE_INDIRECT_CALIBRATED", {{"frame_id", fid}, {"parent_id", "base"}, {"transform_parent_to_frame", res.frame.transform_parent_to_frame},
                                                       {"base_xyz_mm", res.base_xyz_mm}, {"base_rpy_rad", res.base_rpy_rad}, {"rms_error_mm", res.rms_error_mm},
                                                       {"max_error_mm", res.max_error_mm}, {"condition_number", res.condition_number}, {"frame_revision", ctx_.frame_reg.Revision()}});
        }

        if (req.type == "CALIBRATE_HAND_EYE" || req.type == "SOLVE_HAND_EYE_PROPOSAL") {
            const bool proposal_only = (req.type == "SOLVE_HAND_EYE_PROPOSAL");
            if (!proposal_only && sensor_calib_corrupt_) return fail(IpcErrorCode::IO_ERROR, "corrupt_sensor_calib_registry");
            std::string sid, mframe = "flange"; std::vector<std::array<double, 16>> b_seq, a_seq; std::vector<std::array<double, 6>> qs; planning::HandEyePolicy pol{}; bool sync_perc = !proposal_only && !ctx_.perception_ep.empty();
            if (!OptSafeStr(p, "sensor_id", "seam_laser_01", sid) || !OptSafeStr(p, "mount_frame", "flange", mframe) || !planning::IsSupportedMountFrame(mframe) ||
                !ReqArrSeq<16>(p, "T_sensor_target_seq", 4u, 64u, b_seq) || !OptFinite(p, "max_rms_mm", 1.0, pol.max_rms_mm) ||
                !OptFinite(p, "max_rot_residual_deg", 1.5, pol.max_rot_residual_deg) || (!proposal_only && !OptBool(p, "sync_to_perception", !ctx_.perception_ep.empty(), sync_perc)))
                return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_hand_eye_args");
            if (!proposal_only && sync_perc && ctx_.perception_ep.empty()) return fail(IpcErrorCode::NOT_READY, "perception_endpoint_unconfigured");
            planning::PersistedSensorCalib cal{}; cal.mount_frame = mframe; planning::CalibrationStatus cs = planning::CalibrationStatus::INVALID_ARGUMENT;
            if (p.contains("joint_samples_rad")) {
                if (!ReqArrSeq<6>(p, "joint_samples_rad", b_seq.size(), b_seq.size(), qs)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_joint_samples_rad");
                for (const auto& q : qs) if (!InQ6(ctx_.runner.Package().safety, q)) return fail(IpcErrorCode::INVALID_PAYLOAD, "q_out_of_limits");
                cs = planning::SolveHandEyeAxXbFromJoints(ctx_.runner.Package(), sid, qs, b_seq, cal, pol);
            } else if (ReqArrSeq<16>(p, "T_base_flange_seq", b_seq.size(), b_seq.size(), a_seq)) {
                cs = planning::SolveHandEyeAxXb(sid, a_seq, b_seq, cal, pol);
            } else return fail(IpcErrorCode::INVALID_PAYLOAD, "missing_flange_or_joint_samples");
            if (cs != planning::CalibrationStatus::OK) return fail(MapCalibErr(cs), planning::ToString(cs));
            if (proposal_only) {
                const std::array<double, 3> xyz{cal.T_flange_sensor[3], cal.T_flange_sensor[7], cal.T_flange_sensor[11]};
                const std::array<double, 3> rpy = Mat16ToRpyZyx(cal.T_flange_sensor);
                nlohmann::json pp = {{"subject_id", cal.sensor_id}, {"frame_id", cal.mount_frame}, {"translation_mm", xyz}, {"rpy_rad", rpy},
                                     {"rms_error_mm", cal.rms_residual_mm}, {"max_error_mm", cal.max_residual_mm}, {"sample_count", cal.sample_count}};
                std::string psha; if (!HashProposalJson(pp, psha)) return fail(IpcErrorCode::IO_ERROR, "proposal_hash_failed");
                return ok_env("HAND_EYE_PROPOSAL", {{"persisted", false}, {"calibration_kind", "HAND_EYE_AX_XB"}, {"mount_frame", cal.mount_frame},
                    {"proposal_id", "prop-he-" + psha.substr(0u, 16u)}, {"proposal_content_sha256", psha}, {"proposal_payload", std::move(pp)},
                    {"sensor_id", cal.sensor_id}, {"sample_count", cal.sample_count}, {"rms_residual_mm", cal.rms_residual_mm},
                    {"max_residual_mm", cal.max_residual_mm}, {"max_rot_residual_deg", cal.max_rot_residual_deg},
                    {"condition_number", cal.condition_number}, {"T_flange_sensor", cal.T_flange_sensor}});
            }
            if (const auto ss = sensor_reg_.Save(cal); ss != planning::CalibrationStatus::OK) { sensor_calib_corrupt_ = true; return fail(MapCalibErr(ss), planning::ToString(ss)); }
            sensor_calib_ = cal; sensor_synced_to_perception_ = false;
            if (sync_perc) {
                IpcErrorCode se = IpcErrorCode::NONE; std::string sd;
                if (!SyncSensorToPerception(cid, ts_ms, static_cast<int>(ctx_.perception_timeout_ms), se, sd)) return fail(se, sd);
            }
            if (!log_op("hand_eye_calibration_finished", "finish_hand_eye", sid, cal.rms_residual_mm)) return fail(IpcErrorCode::LOG_ERROR, "operator_event_log_failed");
            return ok_env("HAND_EYE_CALIBRATED", {{"sensor_id", cal.sensor_id}, {"mount_frame", cal.mount_frame}, {"revision", sensor_reg_.Revision()}, {"sample_count", cal.sample_count},
                                                  {"rms_residual_mm", cal.rms_residual_mm}, {"max_residual_mm", cal.max_residual_mm}, {"max_rot_residual_deg", cal.max_rot_residual_deg},
                                                  {"condition_number", cal.condition_number}, {"T_flange_sensor", cal.T_flange_sensor}, {"synced_to_perception", sensor_synced_to_perception_}});
        }

        if (req.type == "LOCATE_WORKPIECE_6D") {
            if (sensor_calib_corrupt_) return fail(IpcErrorCode::IO_ERROR, "corrupt_sensor_calib_registry");
            std::string wpf, proj_id, asset_id, seam_id; double cad_l = 120.0, cad_w = 80.0, cad_h = 60.0, out_rat = 0.12, noise_mm = 0.08;
            if (!ReqStr(p, "workpiece_frame_id", wpf) || !IsSafeIpcId(wpf) || wpf == "base" || !OptSafeStr(p, "project_id", "proj_6d", proj_id) ||
                !OptSafeStr(p, "scan_asset_id", "scan_6d", asset_id) || !OptSafeStr(p, "seam_id", "seam_6d_01", seam_id) ||
                !OptFinite(p, "cad_length_mm", 120.0, cad_l) || !OptFinite(p, "cad_width_mm", 80.0, cad_w) || !OptFinite(p, "cad_height_mm", 60.0, cad_h) ||
                !OptFinite(p, "specular_outlier_ratio", 0.12, out_rat) || !OptFinite(p, "noise_sigma_mm", 0.08, noise_mm) ||
                cad_l < 20.0 || cad_l > 1000.0 || cad_w < 20.0 || cad_w > 1000.0 || cad_h < 20.0 || cad_h > 1000.0 || out_rat < 0.0 || out_rat > 0.45 || noise_mm < 0.0 || noise_mm > 5.0)
                return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_locate_6d_args");
            std::array<double, 3> n_wp{0, 0, 1}, off_xyz{0, 0, 0}, off_rpy{0, 0, 0};
            if ((p.contains("surface_normal_wp") && (!ReqFiniteArr<3>(p, "surface_normal_wp", n_wp) || std::fabs(std::hypot(n_wp[0], std::hypot(n_wp[1], n_wp[2])) - 1.0) > 1e-2)) ||
                (p.contains("synthetic_offset_xyz_mm") && (!ReqFiniteArr<3>(p, "synthetic_offset_xyz_mm", off_xyz) || std::hypot(off_xyz[0], std::hypot(off_xyz[1], off_xyz[2])) > 2000.0)) ||
                (p.contains("synthetic_offset_rpy_deg") && (!ReqFiniteArr<3>(p, "synthetic_offset_rpy_deg", off_rpy) || std::hypot(off_rpy[0], std::hypot(off_rpy[1], off_rpy[2])) > 180.0)))
                return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_locate_6d_vectors");
            std::vector<std::array<double, 3>> ref_seam{{15.0, 0.0, 0.0}, {std::max(25.0, cad_l - 15.0), 0.0, 0.0}};
            if (p.contains("reference_seam_wp_mm") && !ReqArrSeq<3>(p, "reference_seam_wp_mm", 2u, 128u, ref_seam)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_reference_seam_wp_mm");
            nlohmann::json obstacles = nlohmann::json::array();
            if (p.contains("fixture_obstacles")) { if (!p["fixture_obstacles"].is_array() || p["fixture_obstacles"].size() > 64u) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_fixture_obstacles"); obstacles = p["fixture_obstacles"]; }
            has_pose_proposal_ = false; pending_pose_ = {}; pose_review_status_ = "none"; if (scan != nullptr) { scan->ClearPendingProposalOnly(); scan->ClearAcceptedScanJob(ts_ms); }
            if (ctx_.perception_ep.empty()) { ctx_.perception_online = false; sensor_synced_to_perception_ = false; return fail(IpcErrorCode::NOT_READY, "perception_endpoint_unconfigured"); }
            std::vector<planning::CalibratedFrameEntry> frames;
            if (const auto fs = ctx_.frame_reg.ListFrames(frames); fs != planning::CalibrationStatus::OK) return fail(MapCalibErr(fs), planning::ToString(fs));
            bool found_wpf = false; nlohmann::json farr = nlohmann::json::array();
            for (const auto& f : frames) { if (f.frame_id == wpf) found_wpf = true; farr.push_back({{"frame_id", f.frame_id}, {"parent_id", f.parent_id}, {"transform_parent_to_frame", f.transform_parent_to_frame}}); }
            if (!found_wpf) return fail(IpcErrorCode::PREFLIGHT_FAILED, "uncalibrated_workpiece_frame");
            const uint64_t cap_ns = std::max<uint64_t>(1ULL, (ctx_.logger != nullptr) ? ctx_.logger->NowNs() : dataplane::DefaultMonotonicNowNs());
            const nlohmann::json world_doc = {{"schema_version", "world-snapshot/0.1"}, {"ts_ns", cap_ns}, {"scene_revision", ++ctx_.job_seq}, {"producer", "robotcontroller"}, {"units", {{"length", "mm"}, {"angle", "rad"}}}, {"frames", std::move(farr)}, {"obstacles", obstacles}};
            planning::ValidatedSceneView pre_scene{};
            if (planning::ParseWorldSnapshotForPlanning(world_doc.dump(-1, ' ', false, nlohmann::json::error_handler_t::replace), pre_scene) != planning::CollisionVerdict::CLEAR)
                return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_scene_or_fixture_obstacles");
            const auto t0 = std::chrono::steady_clock::now();
            auto rem_ms = [&]() { return static_cast<int>(ctx_.perception_timeout_ms) - static_cast<int>(std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t0).count()); };
            if (sensor_calib_.calibrated && sensor_calib_.mount_frame != "flange") {
                sensor_synced_to_perception_ = false; return fail(IpcErrorCode::PREFLIGHT_FAILED, "sensor_mount_frame_not_flange");
            }
            if (sensor_calib_.calibrated && (!sensor_synced_to_perception_ || !ctx_.perception_online)) {
                IpcErrorCode se = IpcErrorCode::NONE; std::string sd;
                if (!SyncSensorToPerception(cid, ts_ms, rem_ms(), se, sd)) return fail(se, sd);
            }
            nlohmann::json w_rep, l_rep;
            if (!ctx_.CallPerceptionIpc("SET_WORLD_SNAPSHOT", cid + "-ws6", ts_ms, {{"world_snapshot", world_doc}}, rem_ms(), w_rep)) { sensor_synced_to_perception_ = false; return fail(IpcErrorCode::IO_ERROR, "perception_unavailable"); }
            if (w_rep.value("type", "") != "WORLD_SNAPSHOT_ACK") return fail(IpcErrorCode::PREFLIGHT_FAILED, "perception_rejected_world_snapshot");
            nlohmann::json l_req{{"workpiece_frame_id", wpf}, {"cad_length_mm", cad_l}, {"cad_width_mm", cad_w}, {"cad_height_mm", cad_h}, {"specular_outlier_ratio", out_rat},
                                 {"noise_sigma_mm", noise_mm}, {"synthetic_offset_xyz_mm", off_xyz}, {"synthetic_offset_rpy_deg", off_rpy}, {"reference_seam_wp_mm", ref_seam}};
            if (p.contains("scan_points_base_mm")) l_req["scan_points_base_mm"] = p["scan_points_base_mm"];
            if (p.contains("laser_profiles")) l_req["laser_profiles"] = p["laser_profiles"];
            if (p.contains("T_base_flange_seq")) l_req["T_base_flange_seq"] = p["T_base_flange_seq"];
            if (!ctx_.CallPerceptionIpc("LOCATE_WORKPIECE_6D", cid, ts_ms, l_req, rem_ms(), l_rep)) { sensor_synced_to_perception_ = false; return fail(IpcErrorCode::IO_ERROR, "perception_unavailable"); }
            if (l_rep.value("type", "") != "WORKPIECE_POSE_PROPOSAL" || !l_rep["payload"].contains("workpiece_pose_proposal") || !l_rep["payload"]["workpiece_pose_proposal"].is_object() ||
                !l_rep["payload"].contains("world_snapshot") || !l_rep["payload"]["world_snapshot"].is_object()) return fail(IpcErrorCode::PREFLIGHT_FAILED, "perception_locate_6d_failed");
            const auto& wp = l_rep["payload"]["workpiece_pose_proposal"]; std::string rev_st; PendingPose6D prop{};
            prop.project_id = proj_id; prop.scan_asset_id = asset_id; prop.seam_id = seam_id; prop.surface_normal_wp = n_wp; prop.obstacles_json = std::move(obstacles);
            if (!ReqStr(wp, "review_status", rev_st) || rev_st != "proposal" || !ReqStr(wp, "proposal_id", prop.proposal_id) || !IsSafeIpcId(prop.proposal_id) ||
                !ReqStr(wp, "workpiece_frame_id", prop.workpiece_frame_id) || prop.workpiece_frame_id != wpf || !ReqStr(wp, "model_id", prop.model_id) || !IsSafeIpcId(prop.model_id) ||
                !ReqStr(wp, "model_version", prop.model_version) || !IsPrintableVer(prop.model_version) || !OptSafeStr(wp, "sensor_calibration_id", "uncalibrated", prop.sensor_calib_id) ||
                !ReqPosU64(wp, "ts_ns", prop.ts_ns) || !ReqPosU64(wp, "scene_revision", prop.scene_revision) || !ReqFinite(wp, "rms_residual_mm", prop.rms_residual_mm) || prop.rms_residual_mm < 0.0 ||
                !ReqFinite(wp, "inlier_ratio", prop.inlier_ratio) || prop.inlier_ratio <= 0.0 || prop.inlier_ratio > 1.0 || !ReqFinite(wp, "confidence", prop.confidence) || prop.confidence <= 0.0 || prop.confidence > 1.0 ||
                !ReqFiniteArr<16>(wp, "T_base_workpiece", prop.t_base_workpiece) || !ReqArrSeq<3>(wp, "seam_points_wp_mm", 2u, 128u, prop.seam_points_wp_mm) ||
                !ReqArrSeq<3>(wp, "localized_seam_base_mm", prop.seam_points_wp_mm.size(), prop.seam_points_wp_mm.size(), prop.localized_seam_base_mm))
                return fail(IpcErrorCode::PREFLIGHT_FAILED, "invalid_or_untrusted_workpiece_pose_proposal");
            if (sensor_calib_.calibrated && prop.sensor_calib_id != sensor_calib_.sensor_id) { sensor_synced_to_perception_ = false; return fail(IpcErrorCode::PREFLIGHT_FAILED, "perception_sensor_calib_mismatch"); }
            std::array<double, 16> inv_tf{}; double inv_err = 0.0;
            if (!adapters::VerifyRigidTransformAndInverse(prop.t_base_workpiece, inv_tf, inv_err)) return fail(IpcErrorCode::PREFLIGHT_FAILED, "invalid_proposal_transform");
            const auto& tf = prop.t_base_workpiece;
            for (std::size_t i = 0; i < prop.seam_points_wp_mm.size(); ++i) {
                const auto& pw = prop.seam_points_wp_mm[i]; const auto& pb = prop.localized_seam_base_mm[i];
                if (std::hypot(pw[0], std::hypot(pw[1], pw[2])) > kMaxCoordMm || std::hypot(pb[0], std::hypot(pb[1], pb[2])) > kMaxCoordMm) return fail(IpcErrorCode::PREFLIGHT_FAILED, "seam_point_out_of_bounds");
                const double ex = tf[0] * pw[0] + tf[1] * pw[1] + tf[2] * pw[2] + tf[3] - pb[0], ey = tf[4] * pw[0] + tf[5] * pw[1] + tf[6] * pw[2] + tf[7] - pb[1], ez = tf[8] * pw[0] + tf[9] * pw[1] + tf[10] * pw[2] + tf[11] - pb[2];
                if (!std::isfinite(ex) || !std::isfinite(ey) || !std::isfinite(ez) || std::hypot(ex, std::hypot(ey, ez)) > 1.0e-2) return fail(IpcErrorCode::PREFLIGHT_FAILED, "localized_seam_transform_mismatch");
            }
            const auto& sa = prop.seam_points_wp_mm.front(); const auto& sb = prop.seam_points_wp_mm.back();
            std::array<double, 3> tg{sb[0] - sa[0], sb[1] - sa[1], sb[2] - sa[2]};
            if (std::hypot(tg[0], std::hypot(tg[1], tg[2])) < 1.0) return fail(IpcErrorCode::PREFLIGHT_FAILED, "degenerate_seam_length");
            const double td = tg[0] * n_wp[0] + tg[1] * n_wp[1] + tg[2] * n_wp[2];
            tg = {tg[0] - td * n_wp[0], tg[1] - td * n_wp[1], tg[2] - td * n_wp[2]};
            const double tgn = std::hypot(tg[0], std::hypot(tg[1], tg[2]));
            prop.seam_tangent_wp = (tgn > 1e-6) ? std::array<double, 3>{tg[0] / tgn, tg[1] / tgn, tg[2] / tgn} : std::array<double, 3>{1, 0, 0};
            planning::ValidatedSceneView rep_scene{};
            if (planning::ParseWorldSnapshotForPlanning(l_rep["payload"]["world_snapshot"].dump(-1, ' ', false, nlohmann::json::error_handler_t::replace), rep_scene) != planning::CollisionVerdict::CLEAR ||
                rep_scene.scene_revision != pre_scene.scene_revision || prop.scene_revision != pre_scene.scene_revision)
                return fail(IpcErrorCode::PREFLIGHT_FAILED, "invalid_reply_world_snapshot");
            if (!log_op("workpiece_pose_proposal_received", "locate_workpiece_6d", prop.proposal_id, prop.rms_residual_mm)) return fail(IpcErrorCode::LOG_ERROR, "operator_event_log_failed");
            prop.scan_q11 = ctx_.runner.CurrentAllJointPositions();
            pre_scene.ts_ns = cap_ns; if (scan != nullptr) scan->CaptureSceneSnapshot(std::move(pre_scene), cap_ns);
            pending_pose_ = std::move(prop); has_pose_proposal_ = true; pose_review_status_ = "proposal";
            return ok_env("WORKPIECE_POSE_PROPOSAL_READY", {{"proposal_id", pending_pose_.proposal_id}, {"workpiece_frame_id", pending_pose_.workpiece_frame_id}, {"review_status", "proposal"},
                                                            {"T_base_workpiece", pending_pose_.t_base_workpiece}, {"rms_residual_mm", pending_pose_.rms_residual_mm},
                                                            {"inlier_ratio", pending_pose_.inlier_ratio}, {"confidence", pending_pose_.confidence}, {"scene_revision", pending_pose_.scene_revision},
                                                            {"sensor_calibration_id", pending_pose_.sensor_calib_id}, {"seam_points_wp_mm", pending_pose_.seam_points_wp_mm},
                                                            {"localized_seam_base_mm", pending_pose_.localized_seam_base_mm}});
        }

        if (req.type == "REVIEW_WORKPIECE_POSE") {
            if (!has_pose_proposal_ || pose_review_status_ != "proposal") return fail(IpcErrorCode::NOT_READY, "no_pending_workpiece_pose_proposal");
            std::string pid, decision; double max_age_ms = 30000.0; bool obs_only = false;
            if (!ReqStr(p, "proposal_id", pid) || !IsSafeIpcId(pid) || !ReqStr(p, "decision", decision) || (decision != "accept" && decision != "reject") ||
                !OptFinite(p, "max_scene_age_ms", 30000.0, max_age_ms) || max_age_ms <= 0.0 || max_age_ms > 600000.0 || !OptBool(p, "observation_only", false, obs_only))
                return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_pose_review_args");
            if (pid != pending_pose_.proposal_id) return fail(IpcErrorCode::PREFLIGHT_STALE, "proposal_id_mismatch");
            if (decision == "reject") {
                if (!log_op("operator_reject", "reject_workpiece_pose", pid)) return fail(IpcErrorCode::LOG_ERROR, "operator_event_log_failed");
                has_pose_proposal_ = false; pending_pose_ = {}; pose_review_status_ = "rejected";
                return ok_env("WORKPIECE_POSE_REVIEWED", {{"proposal_id", pid}, {"decision", "reject"}, {"review_status", "rejected"}});
            }
            if (MaxDiff11(ctx_.runner.CurrentAllJointPositions(), pending_pose_.scan_q11) > 1e-6) {
                has_pose_proposal_ = false; pending_pose_ = {}; pose_review_status_ = "none"; return fail(IpcErrorCode::PREFLIGHT_STALE, "post_locate_pose_changed");
            }
            if (ctx_.weld == nullptr || !ctx_.weld->ProcessController().IsRecipeConfigured() || scan == nullptr) return fail(IpcErrorCode::NOT_READY, "weld_recipe_not_configured");
            std::vector<planning::CalibratedFrameEntry> frames;
            if (const auto fs = ctx_.frame_reg.ListFrames(frames); fs != planning::CalibrationStatus::OK) return fail(MapCalibErr(fs), planning::ToString(fs));
            nlohmann::json farr = nlohmann::json::array();
            for (const auto& f : frames) farr.push_back({{"frame_id", f.frame_id}, {"parent_id", f.parent_id}, {"transform_parent_to_frame", (f.frame_id == pending_pose_.workpiece_frame_id) ? pending_pose_.t_base_workpiece : f.transform_parent_to_frame}});
            const nlohmann::json loc_world = {{"schema_version", "world-snapshot/0.1"}, {"ts_ns", std::max<uint64_t>(1ULL, scan->SceneCapturedNs())}, {"scene_revision", pending_pose_.scene_revision}, {"producer", "robotcontroller"}, {"units", {{"length", "mm"}, {"angle", "rad"}}}, {"frames", std::move(farr)}, {"obstacles", pending_pose_.obstacles_json}};
            planning::ValidatedSceneView loc_scene{};
            if (planning::ParseWorldSnapshotForPlanning(loc_world.dump(-1, ' ', false, nlohmann::json::error_handler_t::replace), loc_scene) != planning::CollisionVerdict::CLEAR)
                return fail(IpcErrorCode::PREFLIGHT_FAILED, "localized_scene_invalid");
            const uint64_t max_age_ns = std::max<uint64_t>(1ULL, static_cast<uint64_t>(std::llround(max_age_ms * 1000000.0)));
            (void)scan->AcceptLocalizedPoseAsWeldJob({pending_pose_.proposal_id, pending_pose_.project_id, pending_pose_.scan_asset_id, pending_pose_.workpiece_frame_id, pending_pose_.seam_id, pending_pose_.model_id, pending_pose_.model_version, pending_pose_.ts_ns, pending_pose_.scene_revision, ++pose_seq_, pending_pose_.confidence, pending_pose_.rms_residual_mm, pending_pose_.t_base_workpiece, pending_pose_.seam_points_wp_mm, pending_pose_.surface_normal_wp, pending_pose_.seam_tangent_wp, pending_pose_.scan_q11, pending_pose_.sensor_calib_id}, std::move(loc_scene), active_model_id, cid, ts_ms, max_age_ns, out_resp, out_err, !obs_only);
            if (out_err != IpcErrorCode::NONE) return true;
            accepted_pose_id_ = pending_pose_.proposal_id; accepted_wp_frame_id_ = pending_pose_.workpiece_frame_id; accepted_t_base_wp_ = pending_pose_.t_base_workpiece;
            accepted_pose_rms_mm_ = pending_pose_.rms_residual_mm; accepted_inlier_ratio_ = pending_pose_.inlier_ratio; accepted_confidence_ = pending_pose_.confidence;
            has_pose_proposal_ = false; pending_pose_ = {}; pose_review_status_ = "accepted"; dp_armed_ = false;
            return true;
        }

        if (ctx_.HasAnyPendingGate()) return fail(IpcErrorCode::PREFLIGHT_FAILED, "proposal_pending_operator_review");
        if (pos == nullptr) return fail(IpcErrorCode::NOT_READY, "positioner_coordinator_unavailable");
        IpcErrorCode pe = IpcErrorCode::NONE; std::string pd; nlohmann::json ack{};
        if (!pos->ArmExternalRtcpPlan(active_model_id, p, pe, pd, ack)) return fail(pe, pd);
        if (!log_op("dp_rtcp_weld_optimized", "optimize_rtcp_dp", ack.value("job_id", ""), ack.value("total_dp_cost", 0.0))) {
            pos->OnPostCommandAccepted("LOAD_JOB"); return fail(IpcErrorCode::LOG_ERROR, "operator_event_log_failed");
        }
        if (scan != nullptr) scan->ClearAcceptedScanJob(ts_ms);
        dp_armed_ = true; last_dp_cost_ = ack.value("total_dp_cost", 0.0); last_dp_max_grav_deg_ = ack.value("max_knot_gravity_deg", 0.0);
        last_dp_min_sigma_ = ack.value("min_sigma_min", 0.0); last_dp_used_num_ik_ = ack.value("used_numerical_ik", false);
        return ok_env("DP_RTCP_WELD_JOB_OPTIMIZED", std::move(ack));
    } catch (...) {
        out_err = IpcErrorCode::INVALID_PAYLOAD;
        out_resp = {"ipc/1.0", "ERROR", req.correlation_id, ts_ms, {{"ok", false}, {"error_code", "INVALID_PAYLOAD"}, {"detail", "workcell_6d_coordinator_exception"}}};
        return true;
    }
}
}  // namespace robotcontroller::ipc

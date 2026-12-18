#include "robotcontroller/ipc/PositionerRtcpCoordinator.hpp"
#include "robotcontroller/ipc/MultiSeamCadZoneCoordinator.hpp"
#include "robotcontroller/ipc/SplineMultipassCellCoordinator.hpp"
#include "robotcontroller/planning/NdofCellSupport.hpp"
#include "robotcontroller/planning/OfflineRtcpDpOptimizer.hpp"
#include "robotcontroller/planning/ToolCatalogRegistry.hpp"
#include <robotcore/trajectory/JointPtpN.hpp>
#include <algorithm>
#include <cmath>
namespace robotcontroller::ipc {
namespace {
constexpr double kMaxCoordMm = 1.0e6;
bool IsActiveJob(jobs::JobState s) noexcept { return s == jobs::JobState::RUNNING || s == jobs::JobState::PAUSING || s == jobs::JobState::PAUSED || s == jobs::JobState::STOPPING; }
std::string PathUtf8(const std::filesystem::path& p) { const auto u = p.u8string(); return std::string(u.begin(), u.end()); }
bool ReqStr(const nlohmann::json& j, const char* k, std::string& out) { const auto it = j.find(k); return it != j.end() && it->is_string() && (out = it->get<std::string>(), true); }
bool OptBool(const nlohmann::json& j, const char* k, bool def, bool& out) noexcept { const auto it = j.find(k); return (it == j.end()) ? (out = def, true) : (it->is_boolean() && (out = it->get<bool>(), true)); }
bool ReqFinite(const nlohmann::json& j, const char* k, double& out) noexcept { const auto it = j.find(k); return it != j.end() && it->is_number() && (out = it->get<double>(), std::isfinite(out)); }
bool OptFinite(const nlohmann::json& j, const char* k, double def, double& out) noexcept { return (j.find(k) == j.end()) ? (out = def, true) : ReqFinite(j, k, out); }
bool ReqIntRange(const nlohmann::json& j, const char* k, int lo, int hi, int& out) noexcept {
    const auto it = j.find(k); if (it == j.end() || !it->is_number_integer()) return false;
    if (it->is_number_unsigned()) { const uint64_t u = it->get<uint64_t>(); return u <= static_cast<uint64_t>(hi) && (out = static_cast<int>(u), out >= lo); }
    const int64_t v = it->get<int64_t>(); return v >= lo && v <= hi && (out = static_cast<int>(v), true);
}
template <std::size_t N> bool ReqFiniteArr(const nlohmann::json& j, const char* k, std::array<double, N>& out) noexcept {
    const auto it = j.find(k); if (it == j.end() || !it->is_array() || it->size() != N) return false;
    for (std::size_t i = 0; i < N; ++i) { if (!(*it)[i].is_number() || !std::isfinite((*it)[i].get<double>())) return false; out[i] = (*it)[i].get<double>(); }
    return true;
}
bool ParseWeavePat(const std::string& s, welding::WeavePattern& out) noexcept {
    static const char* const k[] = {"NONE", "TRIANGULAR", "SINUSOIDAL", "LINEAR", "CIRCULAR", "FIGURE8", "CRESCENT"};
    for (std::size_t i = 0; i < 7u; ++i) if (s == k[i]) { out = static_cast<welding::WeavePattern>(i); return true; }
    return false;
}
bool ParseJogScaleN(const nlohmann::json& p, double t1_qd_cap, double& out) noexcept {
    if (p.contains("speed_scale")) return ReqFinite(p, "speed_scale", out) && out > 0.0 && out <= 1.0;
    if (!p.contains("max_speed_rad_s")) { out = jobs::MotionSimRunner::kManualT1MaxScale; return true; }
    double max_spd = 0.0; if (!ReqFinite(p, "max_speed_rad_s", max_spd) || max_spd <= 0.0) return false;
    return (out = std::min(jobs::MotionSimRunner::kManualT1MaxScale, max_spd / ((t1_qd_cap > 1e-9) ? (t1_qd_cap / jobs::MotionSimRunner::kManualT1MaxScale) : 1.0))) > 0.0;
}
IpcErrorCode MapMotionErr(jobs::MotionStatus s) noexcept {
    if (s == jobs::MotionStatus::OK) return IpcErrorCode::NONE;
    if (s == jobs::MotionStatus::UNCONFIGURED) return IpcErrorCode::NOT_READY;
    if (s == jobs::MotionStatus::BUSY) return IpcErrorCode::BUSY;
    if (s == jobs::MotionStatus::UNSUPPORTED_MODE || s == jobs::MotionStatus::MODE_FORBIDDEN) return IpcErrorCode::MODE_FORBIDDEN;
    if (s == jobs::MotionStatus::IK_FAILED || s == jobs::MotionStatus::PLAN_FAILED) return IpcErrorCode::PREFLIGHT_FAILED;
    if (s == jobs::MotionStatus::SAFETY_REJECTED || s == jobs::MotionStatus::FAULT_LATCHED) return IpcErrorCode::FAULT_LATCHED;
    return (s == jobs::MotionStatus::LOG_ERROR) ? IpcErrorCode::LOG_ERROR : IpcErrorCode::INVALID_PAYLOAD;
}
const char* PhaseStr(planning::PosCalibPhase p) noexcept { static const char* const k[] = {"IDLE", "POSITIONER_BASE", "WORKPIECE_FRAME", "VERIFICATION"}; return static_cast<unsigned>(p) < 4u ? k[static_cast<unsigned>(p)] : "IDLE"; }
const char* CalStateStr(planning::PosCalibState s) noexcept { static const char* const k[] = {"IDLE", "IN_PROGRESS", "COMPLETED", "CALIB_ERROR"}; return static_cast<unsigned>(s) < 4u ? k[static_cast<unsigned>(s)] : "IDLE"; }
bool IsMutatingNonRtcpCmd(const std::string& t) noexcept {
    return t == "SELECT_ROBOT_MODEL" || t == "UPSERT_TOOL" || t == "SELECT_ACTIVE_TOOL" || t == "START_HOMING" || t == "STOP_HOMING" ||
           t == "SET_OPERATION_MODE" || t == "JOG_JOINT" || t == "JOG_CARTESIAN" || t == "RECORD_WAYPOINT" || t == "SAVE_TEACH_PATH" ||
           t == "LOAD_JOB" || t == "IMPORT_WELD_JOB" || t == "PLAN_CONTINUOUS_WELD_JOB" || t == "PLAN_RTCP_WELD_JOB" || t == "OPTIMIZE_RTCP_WELD_JOB" ||
           t == "SET_WELD_RECIPE" || t == "WEAVE_CONFIG" || t == "WELD_ARC_START" || t == "START_POSITIONER_CALIB" || t == "RECORD_POSITIONER_POINT" ||
           t == "FINISH_POSITIONER_CALIB" || t == "SET_POSITIONER_ANGLE" || t == "SCAN_START" || t == "REVIEW_SEAM_PROPOSAL" ||
           t == "CALIBRATE_TCP_ORIENTATION_ABC" || t == "CALIBRATE_BASE_INDIRECT_4PT" || t == "CALIBRATE_HAND_EYE" ||
           t == "LOCATE_WORKPIECE_6D" || t == "REVIEW_WORKPIECE_POSE" ||
           t == "START_TCP_CALIBRATION" || t == "RECORD_CALIBRATION_POINT" || t == "FINISH_CALIBRATION" ||
           t == "START_BASE_CALIBRATION" || t == "RECORD_BASE_POINT" || t == "FINISH_BASE_CALIBRATION" || t == "ACKNOWLEDGE_SAFETY_FAULT";
}
}  // namespace
const char* ToString(RtcpJobState s) noexcept {
    static const char* const k[] = {"EMPTY", "PREFLIGHT_OK", "RUNNING", "PAUSED", "COMPLETED", "STOPPED", "ABORTED"};
    return static_cast<unsigned>(s) < 7u ? k[static_cast<unsigned>(s)] : "UNKNOWN";
}
PositionerRtcpCoordinator::PositionerRtcpCoordinator(jobs::MotionSimRunner& runner, jobs::JobManager& jobs, WeldWorkflowCoordinator* weld,
                                                     IpcWorkspaceConfig workspace, dataplane::SessionEventLogger* logger)
    : runner_(runner), jobs_(jobs), weld_(weld), workspace_(std::move(workspace)), logger_(logger) {}
void PositionerRtcpCoordinator::ClearRtcpJob() noexcept {
    active_plan_ = {}; multi_seam_windows_.clear(); saved_scene_ = {}; saved_plan_req_ = {}; rtcp_job_id_.clear(); rtcp_tau_steps_ = 0.0; paused_override_ = 1.0; multi_seam_air_mm_ = 0.0;
    last_ignited_win_ = -1; rtcp_job_state_ = RtcpJobState::EMPTY; has_saved_scene_ = multi_seam_armed_ = spline_multipass_armed_ = rtcp_dry_run_ = rtcp_arc_started_ = rtcp_arc_stopped_ = pause_hold_active_ = false;
}
void PositionerRtcpCoordinator::ArmWindowedRtcpPlan(const std::string& job_id, planning::MultiAxisStepTrajectory traj, std::vector<planning::SeamStepWindow> wins, double max_grav_deg, double max_spd_mm_s, double air_mm, bool multiseam, bool spline, const planning::ValidatedSceneView* scene_ptr) {
    const std::size_t s0 = wins.empty() ? 0u : wins.front().start_step, s1 = wins.empty() ? (traj.q_steps.empty() ? 0u : traj.q_steps.size() - 1u) : wins.back().end_step;
    active_plan_ = {std::move(traj), s0, s1, max_grav_deg, max_spd_mm_s, last_collision_, 0}; multi_seam_windows_ = std::move(wins); multi_seam_air_mm_ = air_mm; multi_seam_armed_ = multiseam; spline_multipass_armed_ = spline; rtcp_job_id_ = job_id; has_saved_scene_ = (scene_ptr != nullptr); if (scene_ptr != nullptr) saved_scene_ = *scene_ptr; rtcp_job_state_ = RtcpJobState::PREFLIGHT_OK;
}
void PositionerRtcpCoordinator::StopActiveRtcpForGate(const char* reason) noexcept {
    if (!IsRtcpJobActive()) return;
    if (pause_hold_active_) { pause_hold_active_ = false; (void)runner_.SetSpeedOverride(std::max(0.05, paused_override_), reason); } if (spline_multipass_armed_ && wave7_ != nullptr) wave7_->NotifySplineInterrupted(rtcp_tau_steps_); rtcp_job_state_ = RtcpJobState::STOPPED;
}
void PositionerRtcpCoordinator::SyncPackageCalibrationState(const std::string& active_model_id) noexcept try {
    if (!runner_.IsConfigured() || active_model_id.empty()) {
        if (!synced_model_id_.empty() || HasArmedRtcpJob()) { ClearRtcpJob(); synced_model_id_.clear(); calib_ = {}; calib_reg_.ConfigurePath({}); zone_reg_.ConfigurePath({}); active_zones_ = {}; has_ext_axes_ = calib_corrupt_ = zone_corrupt_ = false; last_collision_ = {planning::CollisionVerdict::CLEAR, "", 0, -1, 0.0}; }
        return;
    }
    if (active_model_id == synced_model_id_) return;
    ClearRtcpJob(); synced_model_id_ = active_model_id; calib_ = {}; active_zones_ = {}; calib_corrupt_ = zone_corrupt_ = false; last_collision_ = {planning::CollisionVerdict::CLEAR, "", 0, -1, 0.0};
    zone_reg_.ConfigurePath((workspace_.tools_dir.empty() ? (workspace_.jobs_dir / "tools") : workspace_.tools_dir) / "zones" / active_model_id);
    const auto& pkg = runner_.Package();
    if (const auto zs = zone_reg_.LoadLatest(pkg.safety, active_zones_, planning::OptionalNdofChainPtr(pkg)); zs != planning::CalibrationStatus::OK && zs != planning::CalibrationStatus::NOT_FOUND) zone_corrupt_ = true;
    has_ext_axes_ = (pkg.safety.num_external_axes >= 1);
    if (!has_ext_axes_ || !planning::IsLegacy6rStandardDh(pkg) || pkg.safety.num_joints != 8) { calib_reg_.ConfigurePath({}); return; }
    if (calib_.Reset(pkg) != planning::CalibrationStatus::OK) { has_ext_axes_ = false; calib_reg_.ConfigurePath({}); return; }
    calib_reg_.ConfigurePath((workspace_.tools_dir.empty() ? (workspace_.jobs_dir / "tools") : workspace_.tools_dir) / "positioner" / active_model_id);
    planning::PersistedPositionerCalib persisted{}; const auto ls = calib_reg_.LoadLatest(persisted);
    if (ls == planning::CalibrationStatus::OK) { if (calib_.ApplyPersisted(persisted) != planning::CalibrationStatus::OK) calib_corrupt_ = true; }
    else if (ls != planning::CalibrationStatus::NOT_FOUND) calib_corrupt_ = true;
} catch (...) { zone_corrupt_ = calib_corrupt_ = true; synced_model_id_.clear(); }
void PositionerRtcpCoordinator::OnPostCommandAccepted(const std::string& req_type) noexcept {
    try {
        if (req_type == "WELD_ARC_STOP" && IsRtcpJobActive()) rtcp_arc_stopped_ = true;
        else if (req_type == "SELECT_ROBOT_MODEL") { synced_model_id_.clear(); ClearRtcpJob(); }
        else if ((req_type == "SELECT_ACTIVE_TOOL" || req_type == "UPSERT_TOOL" || req_type == "LOAD_JOB" || req_type == "IMPORT_WELD_JOB" ||
                  req_type == "PLAN_CONTINUOUS_WELD_JOB" || req_type == "SCAN_START" || req_type == "REVIEW_SEAM_PROPOSAL" ||
                  req_type == "CALIBRATE_TCP_ORIENTATION_ABC" || req_type == "CALIBRATE_BASE_INDIRECT_4PT" || req_type == "PUBLISH_CALIBRATION_SET" ||
                  req_type == "LOCATE_WORKPIECE_6D" || req_type == "REVIEW_WORKPIECE_POSE" || req_type == "EXTRACT_CAD_WELD_SEAMS" || req_type == "REVIEW_CAD_SEAM_PROPOSALS" || req_type == "ANALYZE_CURVED_WELD_GROOVE" || req_type == "REVIEW_CURVED_GROOVE_PROPOSAL" || (req_type == "WEAVE_CONFIG" && (multi_seam_armed_ || spline_multipass_armed_))) && !IsRtcpJobActive()) ClearRtcpJob();
    } catch (...) {}
}
nlohmann::json PositionerRtcpCoordinator::BuildExternalAxesPayload(bool configured) const {
    nlohmann::json axes = nlohmann::json::array(); int ext_n = 0;
    if (configured && has_ext_axes_) {
        const auto& pkg = runner_.Package();
        axes = planning::BuildExternalAxesListJson(pkg, runner_.CurrentAllJointPositions(), runner_.CurrentAllJointVelocities());
        ext_n = static_cast<int>(axes.size());
    }
    const auto& cs = calib_.Status();
    return {{"configured", configured}, {"ext_axis_count", ext_n}, {"axes", std::move(axes)}, {"calib_phase", PhaseStr(cs.phase)},
            {"calib_state", calib_corrupt_ ? "CALIB_ERROR" : CalStateStr(cs.state)}, {"calib_corrupt", calib_corrupt_},
            {"points_recorded", cs.points_recorded}, {"points_required", cs.points_required}, {"base_calibrated", cs.base_calibrated},
            {"workpiece_calibrated", cs.workpiece_calibrated}, {"verified", cs.verified}, {"max_verify_deviation_mm", cs.max_verify_deviation_mm},
            {"calib_revision", calib_reg_.Revision()}, {"rtcp_job_state", ToString(rtcp_job_state_)}, {"rtcp_job_id", rtcp_job_id_},
            {"max_gravity_residual_deg", HasArmedRtcpJob() ? active_plan_.max_gravity_residual_deg : 0.0},
            {"last_collision_verdict", planning::ToString(last_collision_.verdict)}, {"last_colliding_id", last_collision_.colliding_id}};
}
bool PositionerRtcpCoordinator::CheckZones11(const std::vector<std::array<double, 11>>& steps, const std::array<double, 11>* start_q, IpcErrorCode& out_err, std::string& out_det) {
    if (zone_corrupt_) { out_err = IpcErrorCode::IO_ERROR; out_det = "corrupt_workspace_zone_registry"; return false; }
    if (!HasActiveZones()) { last_zone_rep_ = {robotcore::safety::ZoneVerdict::CLEAR, 0, robotcore::safety::MonitoredPointKind::NONE, -1, 0, 0.0}; return true; }
    const auto& pkg = runner_.Package();
    last_zone_rep_ = planning::CheckTrajectoryWorkspaceZones(pkg.safety, jobs_.ActiveToolSnapshot(), active_zones_, steps, start_q, planning::OptionalNdofChainPtr(pkg));
    return (last_zone_rep_.verdict == robotcore::safety::ZoneVerdict::CLEAR) || (out_err = IpcErrorCode::PREFLIGHT_FAILED, out_det = std::string("zone_violation:") + robotcore::safety::ToString(last_zone_rep_.verdict) + ":" + std::to_string(last_zone_rep_.violated_zone_id), false);
}
bool PositionerRtcpCoordinator::BuildAndPlanRtcpJob(const nlohmann::json& p, const welding::WeaveConfig* override_wv, bool recheck_saved_scene,
                                                    IpcErrorCode& out_err, std::string& out_det, nlohmann::json* out_ack) {
    const auto& pkg = runner_.Package(); const auto& act_tool = jobs_.ActiveToolSnapshot();
    if (!planning::MatchesCertifiedSafetyTcp(act_tool.tcp_xyz_mm, act_tool.tcp_rpy_rad, pkg.safety)) { out_err = IpcErrorCode::PREFLIGHT_FAILED; out_det = "tool_mismatch"; return false; }
    bool use_dp = false;
    if (!OptBool(p, "use_dp_optimizer", false, use_dp)) { out_err = IpcErrorCode::INVALID_PAYLOAD; out_det = "invalid_use_dp_optimizer"; return false; }
    std::string jid; std::array<double, 3> seam_nrm{};
    if (!ReqStr(p, "job_id", jid) || !IsSafeIpcId(jid) || !ReqFiniteArr<3>(p, "seam_normal_wp", seam_nrm) || !p.contains("seam_points_wp_mm") ||
        !p["seam_points_wp_mm"].is_array() || p["seam_points_wp_mm"].size() < 2u || p["seam_points_wp_mm"].size() > 256u) { out_err = IpcErrorCode::INVALID_PAYLOAD; out_det = "invalid_rtcp_weld_args"; return false; }
    const double nlen = std::hypot(seam_nrm[0], std::hypot(seam_nrm[1], seam_nrm[2]));
    if (!std::isfinite(nlen) || std::fabs(nlen - 1.0) > 1e-2) { out_err = IpcErrorCode::INVALID_PAYLOAD; out_det = "invalid_seam_normal_wp"; return false; }
    std::vector<std::array<double, 3>> pts, pt_nrms; pts.reserve(p["seam_points_wp_mm"].size()); const std::vector<std::array<double, 3>>* opt_nrms = nullptr;
    for (const auto& it : p["seam_points_wp_mm"]) {
        std::array<double, 3> pt{}; if (!ReqFiniteArr<3>(nlohmann::json{{"p", it}}, "p", pt) || std::hypot(pt[0], std::hypot(pt[1], pt[2])) > 1.0e5) { out_err = IpcErrorCode::INVALID_PAYLOAD; out_det = "invalid_seam_point_wp_mm"; return false; }
        pts.push_back(pt);
    }
    if (p.contains("point_normals_wp")) {
        if (!p["point_normals_wp"].is_array() || p["point_normals_wp"].size() != pts.size()) { out_err = IpcErrorCode::INVALID_PAYLOAD; out_det = "invalid_point_normals_wp"; return false; }
        pt_nrms.reserve(pts.size());
        for (const auto& it : p["point_normals_wp"]) {
            std::array<double, 3> nv{}; if (!ReqFiniteArr<3>(nlohmann::json{{"n", it}}, "n", nv) || std::fabs(std::hypot(nv[0], std::hypot(nv[1], nv[2])) - 1.0) > 1e-2) { out_err = IpcErrorCode::INVALID_PAYLOAD; out_det = "invalid_point_normal_entry"; return false; }
            pt_nrms.push_back(nv);
        }
        opt_nrms = &pt_nrms;
    }
    const double def_v = (weld_ != nullptr && weld_->ProcessController().IsRecipeConfigured()) ? weld_->ProcessController().ActiveRecipe().travel_speed_mm_s : 35.0;
    double v_mm_s = def_v; if (!OptFinite(p, "travel_speed_mm_s", def_v, v_mm_s) || v_mm_s <= 0.0) { out_err = IpcErrorCode::INVALID_PAYLOAD; out_det = "invalid_travel_speed_mm_s"; return false; }
    planning::DpRtcpOptimizerConfig dp_cfg{};
    if (use_dp && (!OptFinite(p, "max_gravity_deviation_deg", 60.0, dp_cfg.max_gravity_deviation_deg) || !OptFinite(p, "standoff_mm", 28.0, dp_cfg.standoff_mm) ||
                   !OptFinite(p, "w_gravity", 0.35, dp_cfg.w_gravity) || !OptFinite(p, "w_singularity", 0.08, dp_cfg.w_singularity))) {
        out_err = IpcErrorCode::INVALID_PAYLOAD; out_det = "invalid_dp_optimizer_config"; return false;
    }
    planning::ValidatedSceneView scene{}; bool check_col = false;
    const uint64_t now_ns = std::max<uint64_t>(1ULL, (logger_ != nullptr) ? logger_->NowNs() : dataplane::DefaultMonotonicNowNs());
    if (!recheck_saved_scene && p.contains("world_snapshot")) {
        const std::string ws_raw = p["world_snapshot"].is_string() ? p["world_snapshot"].get<std::string>() : p["world_snapshot"].dump(-1, ' ', false, nlohmann::json::error_handler_t::replace);
        if (planning::ParseWorldSnapshotForPlanning(ws_raw, scene) != planning::CollisionVerdict::CLEAR) { out_err = IpcErrorCode::INVALID_PAYLOAD; out_det = "invalid_world_snapshot"; return false; }
        check_col = true;
    } else if (recheck_saved_scene && has_saved_scene_) { scene = saved_scene_; check_col = true; }
    planning::CollisionCheckConfig col_cfg{}; col_cfg.max_scene_age_ns = recheck_saved_scene ? 30000000000ULL : 5000000000ULL;
    const auto wv = (override_wv != nullptr) ? *override_wv : ((weld_ != nullptr) ? weld_->ProcessController().ActiveWeave() : welding::WeaveConfig{});
    planning::RtcpWeldPlanOutput plan_out{}; planning::DpRtcpPlanDiagnostics dp_diag{};
    const auto ms = use_dp ? planning::OptimizeRtcpWeldPathDp(pkg, act_tool, calib_.Config(), pts, seam_nrm, wv, runner_.CurrentAllJointPositions(), v_mm_s,
                                                              jobs::RequiresT1SpeedCap(runner_.Mode()), plan_out, dp_cfg, &dp_diag, check_col ? &scene : nullptr, now_ns, col_cfg, opt_nrms)
                           : planning::PlanRtcpContinuousWeld(pkg, act_tool, calib_.Config(), pts, seam_nrm, wv, runner_.CurrentAllJointPositions(), v_mm_s,
                                                              jobs::RequiresT1SpeedCap(runner_.Mode()), plan_out, check_col ? &scene : nullptr, now_ns, col_cfg, opt_nrms);
    if (ms != jobs::MotionStatus::OK) {
        if (check_col && plan_out.collision.verdict != planning::CollisionVerdict::CLEAR) {
            last_collision_ = plan_out.collision;
            if (plan_out.collision.verdict == planning::CollisionVerdict::SCENE_STALE) { out_err = IpcErrorCode::PREFLIGHT_STALE; out_det = "collision_scene_stale"; return false; }
            out_err = IpcErrorCode::PREFLIGHT_FAILED; out_det = std::string("collision:") + planning::ToString(plan_out.collision.verdict) + ":" + plan_out.collision.colliding_id; return false;
        }
        out_err = (ms == jobs::MotionStatus::SAFETY_REJECTED) ? IpcErrorCode::PREFLIGHT_FAILED : MapMotionErr(ms); out_det = jobs::ToString(ms); return false;
    }
    if (!CheckZones11(plan_out.trajectory.q_steps, &plan_out.trajectory.start_q, out_err, out_det)) return false;
    last_collision_ = plan_out.collision; active_plan_ = std::move(plan_out); rtcp_job_id_ = jid;
    if (!recheck_saved_scene) { saved_plan_req_ = p; has_saved_scene_ = check_col; saved_scene_ = scene; rtcp_job_state_ = RtcpJobState::PREFLIGHT_OK; }
    if (out_ack != nullptr) {
        *out_ack = {{"job_id", jid}, {"total_steps", active_plan_.trajectory.q_steps.size()}, {"seam_start_step", active_plan_.seam_start_step},
                    {"seam_end_step", active_plan_.seam_end_step}, {"max_gravity_residual_deg", active_plan_.max_gravity_residual_deg},
                    {"max_tcp_speed_mm_s", active_plan_.max_tcp_speed_mm_s}, {"wrist_override_steps", active_plan_.wrist_override_steps},
                    {"collision_verdict", planning::ToString(last_collision_.verdict)}, {"min_clearance_mm", last_collision_.min_clearance_mm}};
        if (use_dp) {
            (*out_ack)["plunge_start_step"] = dp_diag.plunge_start_step; (*out_ack)["crater_start_step"] = dp_diag.crater_start_step;
            (*out_ack)["retract_end_step"] = dp_diag.retract_end_step; (*out_ack)["knot_count"] = dp_diag.knots.size();
            (*out_ack)["total_dp_cost"] = dp_diag.total_dp_cost; (*out_ack)["max_knot_gravity_deg"] = dp_diag.max_knot_gravity_deg;
            (*out_ack)["min_sigma_min"] = dp_diag.min_sigma_min; (*out_ack)["used_numerical_ik"] = dp_diag.used_numerical_ik;
        }
    }
    return true;
}
bool PositionerRtcpCoordinator::ArmExternalRtcpPlan(const std::string& active_model_id, const nlohmann::json& plan_req,
                                                    IpcErrorCode& out_err, std::string& out_det, nlohmann::json& out_ack) {
    SyncPackageCalibrationState(active_model_id);
    if (!has_ext_axes_ || !planning::IsLegacy6rStandardDh(runner_.Package()) || runner_.Package().safety.num_joints != 8) { out_err = IpcErrorCode::PREFLIGHT_FAILED; out_det = "external_axes_unavailable"; return false; }
    if (calib_corrupt_) { out_err = IpcErrorCode::IO_ERROR; out_det = "corrupt_positioner_calib_registry"; return false; }
    ClearRtcpJob();
    if (weld_ != nullptr && weld_->HasImportedWeldJob()) (void)weld_->OnPostCommandAccepted("LOAD_JOB", nlohmann::json::object(), 0);
    if (jobs_.State() != jobs::JobState::EMPTY) (void)jobs_.LoadAndPreflightJob({}, "rtcp_clear");
    nlohmann::json dp_req = plan_req.is_object() ? plan_req : nlohmann::json::object();
    dp_req["use_dp_optimizer"] = true;
    return BuildAndPlanRtcpJob(dp_req, nullptr, false, out_err, out_det, &out_ack);
}
bool PositionerRtcpCoordinator::TryInterceptCommand(const IpcEnvelope& req, const std::string& active_model_id, int64_t ts_ms, IpcEnvelope& out_resp, IpcErrorCode& out_err) {
    try {
        SyncPackageCalibrationState(active_model_id);
        const auto& p = req.payload; const auto& cid = req.correlation_id;
        auto fail = [&](IpcErrorCode c, const std::string& d) { out_err = c; out_resp = {"ipc/1.0", "ERROR", cid, ts_ms, {{"ok", false}, {"error_code", ToString(c)}, {"detail", d}}}; return true; };
        auto ok_env = [&](const char* t, nlohmann::json body) { out_err = IpcErrorCode::NONE; body["ok"] = true; out_resp = {"ipc/1.0", t, cid, ts_ms, std::move(body)}; return true; };
        auto log_op = [&](const char* ev, const std::string& jid, const char* act, const std::string& rsn, double delta = 0.0) {
            return logger_ == nullptr || !logger_->IsOpen() || logger_->LogOperatorEvent({0, ev, "", jid, act, rsn, cid, -1, delta}) == dataplane::LogStatus::OK;
        };
        auto reset_non_rtcp_jobs = [&]() {
            if (weld_ != nullptr && weld_->HasImportedWeldJob()) (void)weld_->OnPostCommandAccepted("LOAD_JOB", nlohmann::json::object(), ts_ms);
            if (jobs_.State() != jobs::JobState::EMPTY) (void)jobs_.LoadAndPreflightJob({}, "rtcp_clear");
        };
        if (req.type == "GET_ROBOT_CATALOG") {
            std::error_code ec; if (workspace_.packages_dir.empty() || !std::filesystem::is_directory(workspace_.packages_dir, ec) || ec) return fail(IpcErrorCode::IO_ERROR, "IO_ERROR");
            std::vector<std::pair<std::string, std::filesystem::path>> cands;
            for (std::filesystem::directory_iterator it(workspace_.packages_dir, ec), end; !ec && it != end; it.increment(ec)) {
                if (!it->is_regular_file(ec) || ec || PathUtf8(it->path().extension()) != ".yaml") continue;
                const std::string stem = PathUtf8(it->path().stem()); if (planning::IsSafeCatalogId(stem)) cands.emplace_back(stem, it->path());
            }
            if (ec) return fail(IpcErrorCode::IO_ERROR, "IO_ERROR");
            std::sort(cands.begin(), cands.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
            nlohmann::json arr = nlohmann::json::array();
            for (const auto& [mid, yp] : cands) {
                robotcore::config::RobotPackage pkg{};
                if (!robotcore::config::LoadRobotPackage(PathUtf8(yp), pkg).ok || !planning::IsSupportedControllerPackage(pkg)) continue;
                arr.push_back(planning::BuildRobotCatalogEntryJson(mid, pkg));
            }
            return ok_env("ROBOT_CATALOG", {{"active_model_id", runner_.IsConfigured() ? active_model_id : ""}, {"models", std::move(arr)}});
        }
        if (req.type == "GET_ACTIVE_ROBOT" && runner_.IsConfigured() && !active_model_id.empty()) {
            return ok_env("ACTIVE_ROBOT", planning::BuildActiveRobotPayloadJson(active_model_id, runner_.Package(), jobs_.ActiveToolSnapshot()));
        }
        if (req.type == "GET_EXTERNAL_AXES") return ok_env("EXTERNAL_AXES_STATE", BuildExternalAxesPayload(runner_.IsConfigured() && !active_model_id.empty()));

        if (IsRtcpJobActive()) {
            if (req.type == "SET_SPEED_OVERRIDE" && rtcp_job_state_ == RtcpJobState::PAUSED) {
                double ovr = 1.0; if (!ReqFinite(p, "override_pct", ovr) || ovr < 0.0 || ovr > 1.0) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_override_pct");
                if (ovr == 0.0) ovr = 0.0;
                if (!log_op("operator_intervention", rtcp_job_id_, "set_speed_override", "paused_stage", ovr)) return fail(IpcErrorCode::LOG_ERROR, "operator_event_log_failed");
                paused_override_ = ovr; return ok_env("SPEED_OVERRIDE_ACK", {{"override_pct", ovr}, {"held_paused", true}});
            }
            if (req.type == "JOG_STOP") {
                if (weld_ != nullptr && !weld_->OnPostCommandAccepted("STOP_JOB", p, ts_ms)) return fail(IpcErrorCode::LOG_ERROR, "weld_stop_log_failed");
                if (pause_hold_active_) { pause_hold_active_ = false; (void)runner_.SetSpeedOverride(std::max(0.05, paused_override_), cid); }
                if (runner_.State() != jobs::RunnerState::IDLE && runner_.State() != jobs::RunnerState::FAULT_LATCHED) {
                    if (const auto ms = runner_.RequestHoldStop("ipc_jog_stop"); ms != jobs::MotionStatus::OK) return fail(MapMotionErr(ms), jobs::ToString(ms));
                }
                if (spline_multipass_armed_ && wave7_ != nullptr) wave7_->NotifySplineInterrupted(rtcp_tau_steps_);
                rtcp_job_state_ = RtcpJobState::STOPPED; return ok_env("JOG_STOP_ACK", {{"runner_state", jobs::ToString(runner_.State())}});
            }
            if (IsMutatingNonRtcpCmd(req.type)) return fail(IpcErrorCode::BUSY, "rtcp_job_active");
        }
        if (HasArmedRtcpJob() && jobs_.State() == jobs::JobState::EMPTY) {
            if (req.type == "GET_STATUS") {
                if (IsRtcpJobActive() && (runner_.State() == jobs::RunnerState::FAULT_LATCHED || (weld_ != nullptr && weld_->IsWeldFaultLatched()))) { pause_hold_active_ = false; rtcp_job_state_ = RtcpJobState::ABORTED; }
                const bool win_armed = multi_seam_armed_ || spline_multipass_armed_;
                std::size_t seg = 0u, tot_seg = win_armed ? (2u * multi_seam_windows_.size() + 1u) : 3u;
                if (!win_armed) seg = (rtcp_tau_steps_ >= static_cast<double>(active_plan_.seam_end_step)) ? 2u : ((rtcp_tau_steps_ >= static_cast<double>(active_plan_.seam_start_step)) ? 1u : 0u);
                else for (std::size_t wi = 0; wi < multi_seam_windows_.size(); ++wi) { if (rtcp_tau_steps_ >= static_cast<double>(multi_seam_windows_[wi].start_step)) seg = 2u * wi + 1u; if (rtcp_tau_steps_ >= static_cast<double>(multi_seam_windows_[wi].end_step)) seg = 2u * wi + 2u; }
                return ok_env("STATUS", {{"configured", runner_.IsConfigured()}, {"is_homed", runner_.IsHomed()}, {"speed_override", runner_.SpeedOverride()},
                                         {"runner_state", jobs::ToString(runner_.State())}, {"operation_mode", jobs::ToString(runner_.Mode())}, {"job_state", ToString(rtcp_job_state_)},
                                         {"job_id", rtcp_job_id_}, {"current_segment", seg}, {"total_segments", tot_seg}, {"recorded_waypoints", jobs_.RecordedWaypointCount()}, {"last_violation_code", runner_.LastViolationCode()}});
            }
            if (req.type == "GET_WELD_STATE" && weld_ != nullptr && !weld_->HasImportedWeldJob()) {
                out_resp = weld_->BuildWeldStateEnvelope(cid, ts_ms); out_err = IpcErrorCode::NONE;
                out_resp.payload["has_weld_job"] = true; out_resp.payload["job_id"] = rtcp_job_id_; out_resp.payload["provenance_hash"] = "rtcp_" + rtcp_job_id_; return true;
            }
            if (req.type == "WEAVE_CONFIG" && !multi_seam_armed_ && !spline_multipass_armed_ && rtcp_job_state_ == RtcpJobState::PREFLIGHT_OK && weld_ != nullptr && weld_->ProcessController().IsRecipeConfigured() && runner_.State() == jobs::RunnerState::IDLE) {
                std::string pat_s; welding::WeaveConfig wv{};
                if (!ReqStr(p, "pattern", pat_s) || !ParseWeavePat(pat_s, wv.pattern) || (wv.pattern == welding::WeavePattern::NONE ? !OptFinite(p, "amplitude_mm", 0.0, wv.amplitude_mm) : !ReqFinite(p, "amplitude_mm", wv.amplitude_mm)) ||
                    (wv.pattern == welding::WeavePattern::NONE ? !OptFinite(p, "wavelength_mm", 10.0, wv.wavelength_mm) : !ReqFinite(p, "wavelength_mm", wv.wavelength_mm)) ||
                    !OptFinite(p, "figure8_ratio", 0.5, wv.figure8_ratio) || (p.contains("lateral_dir_base") && !ReqFiniteArr<3>(p, "lateral_dir_base", wv.lateral_dir_base))) return false;
                if (welding::ValidateWeaveConfig(wv, weld_->ProcessController().ActiveRecipe().travel_speed_mm_s, runner_.Package().safety, false) != welding::WeldStatus::OK) return false;
                IpcErrorCode pe = IpcErrorCode::NONE; std::string pd;
                if (!BuildAndPlanRtcpJob(saved_plan_req_, &wv, true, pe, pd)) { if (pe == IpcErrorCode::PREFLIGHT_STALE) ClearRtcpJob(); return fail(pe, pd); }
                return weld_->TryInterceptCommand(req, active_model_id, ts_ms, out_resp, out_err);
            }
            if (req.type == "START_JOB") {
                bool dry_run = false; if (!OptBool(p, "allow_t1_dry_run", false, dry_run)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_allow_t1_dry_run");
                if (!runner_.IsConfigured() || active_model_id.empty()) return fail(IpcErrorCode::NOT_READY, "unconfigured");
                if (runner_.State() == jobs::RunnerState::IDLE) { if (const auto hw = runner_.StepCycle(); hw != jobs::MotionStatus::OK) { SyncFaultLatchToJobs(runner_, jobs_); return fail(MapMotionErr(hw), jobs::ToString(hw)); } }
                if (runner_.State() == jobs::RunnerState::FAULT_LATCHED || (weld_ != nullptr && weld_->IsWeldFaultLatched())) return fail(IpcErrorCode::FAULT_LATCHED, "FAULT_LATCHED");
                if (runner_.State() != jobs::RunnerState::IDLE || (weld_ != nullptr && weld_->ProcessController().State() != welding::WeldState::IDLE)) return fail(IpcErrorCode::BUSY, "motion_or_weld_active");
                if (!runner_.IsHomed()) return fail(IpcErrorCode::NOT_READY, "homing_required");
                if (!jobs::AllowsJobStart(runner_.Mode(), dry_run, runner_.Interlocks()) || !runner_.IsModeMotionPermitted() || (!dry_run && !jobs::AllowsLiveWeldArc(runner_.Mode()))) return fail(IpcErrorCode::MODE_FORBIDDEN, "rtcp_weld_mode_forbidden");
                if (!dry_run && (weld_ == nullptr || !weld_->ProcessController().IsRecipeConfigured())) return fail(IpcErrorCode::NOT_READY, "weld_recipe_not_configured");
                if (runner_.SpeedOverride() <= 0.0) return fail(IpcErrorCode::PREFLIGHT_FAILED, "zero_speed_override");
                if (zone_corrupt_ || (has_ext_axes_ && calib_corrupt_)) return fail(IpcErrorCode::IO_ERROR, zone_corrupt_ ? "corrupt_workspace_zone_registry" : "corrupt_positioner_calib_registry");
                IpcErrorCode pe = IpcErrorCode::NONE; std::string pd;
                if (wave7_ != nullptr && !wave7_->PreflightRtcpJobGate(active_model_id, dry_run, pe, pd)) return fail(pe, pd);
                if (multi_seam_armed_ || spline_multipass_armed_) {
                    const auto q_now = runner_.CurrentAllJointPositions(); double md = 0.0; for (std::size_t i = 0; i < 11u; ++i) md = std::max(md, std::fabs(q_now[i] - active_plan_.trajectory.start_q[i]));
                    const uint64_t now_ns = std::max<uint64_t>(1ULL, (logger_ != nullptr) ? logger_->NowNs() : dataplane::DefaultMonotonicNowNs());
                    if (md > 1.0e-6 || (has_saved_scene_ && (now_ns < saved_scene_.ts_ns || (now_ns - saved_scene_.ts_ns) > 30000000000ULL))) { ClearRtcpJob(); return fail(IpcErrorCode::PREFLIGHT_STALE, "multiseam_plan_or_scene_stale"); }
                    if (!CheckZones11(active_plan_.trajectory.q_steps, &active_plan_.trajectory.start_q, pe, pd)) return fail(pe, pd);
                    planning::MultiAxisStepExecutor ex{}; if (const auto es = ex.Init(runner_.Package(), active_plan_.trajectory, q_now, jobs::RequiresT1SpeedCap(runner_.Mode()), 1.0); es != jobs::MotionStatus::OK) return fail(MapMotionErr(es), jobs::ToString(es));
                } else if (!BuildAndPlanRtcpJob(saved_plan_req_, nullptr, true, pe, pd)) { if (pe == IpcErrorCode::PREFLIGHT_STALE) ClearRtcpJob(); return fail(pe, pd); }
                if (!log_op("job_state_change", rtcp_job_id_, "start_rtcp_job", dry_run ? "dry_run" : "live")) return fail(IpcErrorCode::LOG_ERROR, "operator_event_log_failed");
                if (const auto ms = runner_.StartMultiAxisDiscreteTrajectory(active_plan_.trajectory, cid); ms != jobs::MotionStatus::OK) return fail(MapMotionErr(ms), jobs::ToString(ms));
                rtcp_job_state_ = RtcpJobState::RUNNING; rtcp_dry_run_ = dry_run; rtcp_tau_steps_ = 0.0; last_ignited_win_ = -1; rtcp_arc_started_ = rtcp_arc_stopped_ = pause_hold_active_ = false; paused_override_ = runner_.SpeedOverride();
                return ok_env("JOB_STARTED", {{"job_id", rtcp_job_id_}, {"dry_run", dry_run}, {"total_steps", active_plan_.trajectory.q_steps.size()}});
            }
            if (req.type == "PAUSE_JOB") {
                if (runner_.State() == jobs::RunnerState::FAULT_LATCHED || (weld_ != nullptr && weld_->IsWeldFaultLatched())) { pause_hold_active_ = false; rtcp_job_state_ = RtcpJobState::ABORTED; return fail(IpcErrorCode::FAULT_LATCHED, "FAULT_LATCHED"); }
                if (rtcp_job_state_ != RtcpJobState::RUNNING || runner_.State() != jobs::RunnerState::TRAJECTORY_ACTIVE) return fail(IpcErrorCode::NOT_READY, "rtcp_job_not_running");
                if (weld_ != nullptr && !weld_->OnPostCommandAccepted("PAUSE_JOB", p, ts_ms)) return fail(IpcErrorCode::LOG_ERROR, "weld_pause_log_failed");
                paused_override_ = (runner_.SpeedOverride() > 1e-3) ? runner_.SpeedOverride() : 1.0;
                if (const auto ms = runner_.SetSpeedOverride(0.0, cid); ms != jobs::MotionStatus::OK) return fail(MapMotionErr(ms), jobs::ToString(ms));
                if (!log_op("job_state_change", rtcp_job_id_, "pause_rtcp_job", "")) return fail(IpcErrorCode::LOG_ERROR, "operator_event_log_failed");
                if (spline_multipass_armed_ && wave7_ != nullptr) wave7_->NotifySplineInterrupted(rtcp_tau_steps_);
                pause_hold_active_ = true; rtcp_job_state_ = RtcpJobState::PAUSED; return ok_env("JOB_PAUSED", {{"job_id", rtcp_job_id_}, {"job_state", "PAUSED"}});
            }
            if (req.type == "RESUME_JOB") {
                if (runner_.State() == jobs::RunnerState::FAULT_LATCHED || (weld_ != nullptr && weld_->IsWeldFaultLatched())) { pause_hold_active_ = false; rtcp_job_state_ = RtcpJobState::ABORTED; return fail(IpcErrorCode::FAULT_LATCHED, "FAULT_LATCHED"); }
                if (rtcp_job_state_ != RtcpJobState::PAUSED || runner_.State() != jobs::RunnerState::TRAJECTORY_ACTIVE) return fail(IpcErrorCode::NOT_READY, "rtcp_job_not_paused");
                if (zone_corrupt_ || (has_ext_axes_ && calib_corrupt_)) return fail(IpcErrorCode::IO_ERROR, zone_corrupt_ ? "corrupt_workspace_zone_registry" : "corrupt_positioner_calib_registry");
                if (!runner_.IsModeMotionPermitted() || (!rtcp_dry_run_ && !jobs::AllowsLiveWeldArc(runner_.Mode()))) return fail(IpcErrorCode::MODE_FORBIDDEN, "rtcp_weld_mode_forbidden");
                IpcErrorCode pe = IpcErrorCode::NONE; std::string pd; if (wave7_ != nullptr && !wave7_->PreflightRtcpJobGate(active_model_id, rtcp_dry_run_, pe, pd)) return fail(pe, pd);
                if (paused_override_ <= 0.0) return fail(IpcErrorCode::PREFLIGHT_FAILED, "zero_speed_override_on_resume");
                if (const auto ms = runner_.SetSpeedOverride(paused_override_, cid); ms != jobs::MotionStatus::OK) return fail(MapMotionErr(ms), jobs::ToString(ms));
                if (!log_op("job_state_change", rtcp_job_id_, "resume_rtcp_job", "")) return fail(IpcErrorCode::LOG_ERROR, "operator_event_log_failed");
                pause_hold_active_ = false; rtcp_arc_started_ = false; last_ignited_win_ = -1; rtcp_job_state_ = RtcpJobState::RUNNING; return ok_env("JOB_RESUMED", {{"job_id", rtcp_job_id_}, {"job_state", "RUNNING"}});
            }
            if (req.type == "STOP_JOB") {
                if (rtcp_job_state_ != RtcpJobState::RUNNING && rtcp_job_state_ != RtcpJobState::PAUSED && rtcp_job_state_ != RtcpJobState::PREFLIGHT_OK) return fail(IpcErrorCode::NOT_READY, "rtcp_job_not_active");
                if (weld_ != nullptr && !weld_->OnPostCommandAccepted("STOP_JOB", p, ts_ms)) return fail(IpcErrorCode::LOG_ERROR, "weld_stop_log_failed");
                if (pause_hold_active_) { pause_hold_active_ = false; (void)runner_.SetSpeedOverride(std::max(0.05, paused_override_), cid); }
                if (runner_.State() != jobs::RunnerState::IDLE && runner_.State() != jobs::RunnerState::FAULT_LATCHED) {
                    if (const auto ms = runner_.RequestHoldStop("rtcp_job_stop"); ms != jobs::MotionStatus::OK) return fail(MapMotionErr(ms), jobs::ToString(ms));
                }
                if (!log_op("job_state_change", rtcp_job_id_, "stop_rtcp_job", "")) return fail(IpcErrorCode::LOG_ERROR, "operator_event_log_failed");
                if (spline_multipass_armed_ && wave7_ != nullptr) wave7_->NotifySplineInterrupted(rtcp_tau_steps_);
                rtcp_job_state_ = RtcpJobState::STOPPED; return ok_env("JOB_STOPPED", {{"job_id", rtcp_job_id_}, {"job_state", "STOPPED"}});
            }
        }
        { IpcErrorCode ze = IpcErrorCode::NONE; std::string zd; if (!MultiSeamCadZoneCoordinator::PreflightNonRtcpZones(*this, req, active_model_id, ze, zd)) return fail(ze, zd); }
        if (req.type == "JOG_JOINT" && runner_.IsConfigured() && !active_model_id.empty() && (!planning::IsLegacy6rStandardDh(runner_.Package()) || runner_.Package().safety.num_joints != 6)) {
            if (runner_.State() == jobs::RunnerState::IDLE) { if (const auto hw = runner_.StepCycle(); hw != jobs::MotionStatus::OK) { SyncFaultLatchToJobs(runner_, jobs_); return fail(MapMotionErr(hw), jobs::ToString(hw)); } }
            const auto& pkg = runner_.Package(); const int nj = pkg.safety.num_joints; int joint_idx = -1; double delta = 0.0, scale = 0.25;
            if (!ReqIntRange(p, "joint_idx", 0, nj - 1, joint_idx) || !ReqFinite(p, "delta_rad", delta) ||
                !ParseJogScaleN(p, runner_.T1LimitsN().qd_max_rad_s[static_cast<std::size_t>(joint_idx)], scale)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_jog_joint_args");
            if (IsActiveJob(jobs_.State())) return fail(IpcErrorCode::BUSY, "job_active");
            if (runner_.State() == jobs::RunnerState::IDLE) {
                auto q_goal = runner_.CurrentAllJointPositions(), q_mid = q_goal; q_goal[static_cast<std::size_t>(joint_idx)] += delta; q_mid[static_cast<std::size_t>(joint_idx)] += 0.5 * delta;
                if (!planning::VerifyPoseShield11Pkg(pkg, q_mid) || !planning::VerifyPoseShield11Pkg(pkg, q_goal)) return fail(IpcErrorCode::PREFLIGHT_FAILED, "jog_shield_rejected");
            }
            if (const auto ms = runner_.StartJogJoint(joint_idx, delta, scale, cid); ms != jobs::MotionStatus::OK) return fail(MapMotionErr(ms), jobs::ToString(ms));
            if (joint_idx >= ((pkg.ndof_urdf.configured == 1u) ? static_cast<int>(pkg.ndof_urdf.arm_dof) : 6)) { ClearRtcpJob(); reset_non_rtcp_jobs(); }
            return ok_env("JOG_JOINT_ACK", {{"joint_idx", joint_idx}, {"applied_delta_rad", delta}, {"safety_verdict", "ACCEPT"}});
        }
        const bool is_pos = (req.type == "SET_POSITIONER_ANGLE" || req.type == "START_POSITIONER_CALIB" || req.type == "RECORD_POSITIONER_POINT" || req.type == "FINISH_POSITIONER_CALIB");
        const bool is_rtcp = (req.type == "PLAN_RTCP_WELD_JOB");
        if (!is_pos && !is_rtcp) return false;
        if (!runner_.IsConfigured() || active_model_id.empty()) return fail(IpcErrorCode::NOT_READY, "unconfigured");
        if (!has_ext_axes_ || !planning::IsLegacy6rStandardDh(runner_.Package()) || runner_.Package().safety.num_joints != 8) return fail(IpcErrorCode::PREFLIGHT_FAILED, "external_axes_unavailable");
        if (calib_corrupt_) return fail(IpcErrorCode::IO_ERROR, "corrupt_positioner_calib_registry");
        if (runner_.State() == jobs::RunnerState::IDLE) { if (const auto hw = runner_.StepCycle(); hw != jobs::MotionStatus::OK) { SyncFaultLatchToJobs(runner_, jobs_); return fail(MapMotionErr(hw), jobs::ToString(hw)); } }
        if (runner_.State() == jobs::RunnerState::FAULT_LATCHED || (weld_ != nullptr && weld_->IsWeldFaultLatched())) return fail(IpcErrorCode::FAULT_LATCHED, "FAULT_LATCHED");
        if (runner_.State() != jobs::RunnerState::IDLE || IsActiveJob(jobs_.State()) || (weld_ != nullptr && weld_->ProcessController().State() != welding::WeldState::IDLE)) return fail(IpcErrorCode::BUSY, "motion_job_or_weld_active");
        if (!runner_.IsHomed()) return fail(IpcErrorCode::NOT_READY, "homing_required");
        if (is_pos && !jobs::AllowsManualTeachOrJog(runner_.Mode())) return fail(IpcErrorCode::MODE_FORBIDDEN, "positioner_command_requires_manual_t1");
        if (is_rtcp && !jobs::AllowsProgramPreflight(runner_.Mode())) return fail(IpcErrorCode::MODE_FORBIDDEN, "unsupported_mode");

        if (req.type == "SET_POSITIONER_ANGLE") {
            double e1 = 0.0, e2 = 0.0, scale = 0.20;
            if (!ReqFinite(p, "e1_rad", e1) || !ReqFinite(p, "e2_rad", e2) || !OptFinite(p, "speed_scale", 0.20, scale) || scale <= 0.0 || scale > 1.0) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_positioner_angle_args");
            if (scale > jobs::MotionSimRunner::kManualT1MaxScale) return fail(IpcErrorCode::MODE_FORBIDDEN, "t1_speed_scale_exceeded");
            const auto& pkg = runner_.Package(); const auto& sc = pkg.safety; if (e1 < sc.q_min[6] || e1 > sc.q_max[6] || e2 < sc.q_min[7] || e2 > sc.q_max[7]) return fail(IpcErrorCode::PREFLIGHT_FAILED, "positioner_angle_out_of_limits");
            const auto q_cur = runner_.CurrentAllJointPositions(); auto q_goal = q_cur, q_mid = q_cur; q_goal[6] = e1; q_goal[7] = e2; q_mid[6] = 0.5 * (q_cur[6] + e1); q_mid[7] = 0.5 * (q_cur[7] + e2);
            std::vector<std::array<double, 11>> zsub(16); for (int zs = 1; zs <= 16; ++zs) { zsub[static_cast<std::size_t>(zs - 1)] = q_cur; zsub[static_cast<std::size_t>(zs - 1)][6] += (zs / 16.0) * (e1 - q_cur[6]); zsub[static_cast<std::size_t>(zs - 1)][7] += (zs / 16.0) * (e2 - q_cur[7]); }
            IpcErrorCode ze = IpcErrorCode::NONE; std::string zd; if ((wave7_ != nullptr && !wave7_->PreflightNonRtcpCellGate(req.type, p, active_model_id, ze, zd)) || !CheckZones11(zsub, &q_cur, ze, zd)) return fail(ze, zd);
            if (!planning::VerifyPoseShield11Pkg(pkg, q_mid) || !planning::VerifyPoseShield11Pkg(pkg, q_goal)) return fail(IpcErrorCode::PREFLIGHT_FAILED, "positioner_shield_rejected");
            const double diff = std::max(std::fabs(q_cur[6] - e1), std::fabs(q_cur[7] - e2)); robotcore::trajectory::JointPtpNPlan pl{};
            if (diff > 1e-7) {
                if (robotcore::trajectory::PlanJointPtpN(runner_.T1LimitsN(), {q_cur, q_goal, std::min(0.99, scale / jobs::MotionSimRunner::kManualT1MaxScale), 8, {}}, pl) != robotcore::trajectory::PtpNPlanStatus::OK) return fail(IpcErrorCode::PREFLIGHT_FAILED, "positioner_ptp_plan_failed");
                pl.plan_speed_scale = scale;
                for (int s = 1; s < 16; ++s) { robotcore::trajectory::JointPtpNSample smp{}; if (robotcore::trajectory::SampleJointPtpN(pl, (pl.total_duration * s) / 16.0, smp) != robotcore::trajectory::SampleStatus::OK || !planning::VerifyPoseShield11Pkg(pkg, smp.q)) return fail(IpcErrorCode::PREFLIGHT_FAILED, "positioner_substep_shield_rejected"); }
            }
            if (!log_op("positioner_angle_commanded", "", "set_positioner_angle", "")) return fail(IpcErrorCode::LOG_ERROR, "operator_event_log_failed");
            if (diff > 1e-7) { if (const auto ms = runner_.StartPlannedMultiAxisTrajectory(pl, cid); ms != jobs::MotionStatus::OK) return fail(MapMotionErr(ms), jobs::ToString(ms)); }
            ClearRtcpJob(); reset_non_rtcp_jobs();
            return ok_env("POSITIONER_ANGLE_SET", {{"e1_rad", e1}, {"e2_rad", e2}, {"moving", diff > 1e-7}});
        }
        if (req.type == "START_POSITIONER_CALIB") {
            std::string ph_s; double tol_mm = 1.0; int v_pts = 3;
            if (!ReqStr(p, "phase", ph_s) || !OptFinite(p, "verify_tolerance_mm", 1.0, tol_mm) || tol_mm <= 0.0 || tol_mm > 50.0 ||
                (p.contains("verify_points") && !ReqIntRange(p, "verify_points", 2, 32, v_pts))) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_positioner_calib_args");
            planning::PosCalibPhase ph = (ph_s == "POSITIONER_BASE") ? planning::PosCalibPhase::POSITIONER_BASE : ((ph_s == "WORKPIECE_FRAME") ? planning::PosCalibPhase::WORKPIECE_FRAME : ((ph_s == "VERIFICATION") ? planning::PosCalibPhase::VERIFICATION : planning::PosCalibPhase::IDLE));
            if (ph == planning::PosCalibPhase::IDLE || calib_.StartPhase(ph, tol_mm, static_cast<std::size_t>(v_pts)) != planning::CalibrationStatus::OK) return fail(IpcErrorCode::INVALID_PAYLOAD, "unknown_or_invalid_positioner_calib_phase");
            ClearRtcpJob(); reset_non_rtcp_jobs();
            if (!log_op("positioner_calib_started", "", "start_pos_calib", ph_s)) return fail(IpcErrorCode::LOG_ERROR, "operator_event_log_failed");
            return ok_env("POSITIONER_CALIB_STARTED", {{"phase", ph_s}, {"points_required", calib_.Status().points_required}, {"verify_tolerance_mm", tol_mm}});
        }
        if (req.type == "RECORD_POSITIONER_POINT") {
            if (calib_.Status().state != planning::PosCalibState::IN_PROGRESS) return fail(IpcErrorCode::NOT_READY, "positioner_calib_not_started");
            std::array<double, 3> tcp_pt{}, rpy{};
            if (p.contains("tcp_base_mm")) { if (!ReqFiniteArr<3>(p, "tcp_base_mm", tcp_pt) || std::hypot(tcp_pt[0], std::hypot(tcp_pt[1], tcp_pt[2])) > kMaxCoordMm) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_tcp_base_mm"); }
            else if (!planning::ComputeAuthoritativeTcpPose(runner_.Package(), jobs_.ActiveToolSnapshot(), runner_.CurrentJointPositions(), tcp_pt, rpy)) return fail(IpcErrorCode::PREFLIGHT_FAILED, "fk_pose_failed");
            const auto q11 = runner_.CurrentAllJointPositions(); const auto& sc = runner_.Package().safety; double e1 = q11[6], e2 = q11[7];
            if ((p.contains("e1_rad") || p.contains("e2_rad")) && (!OptFinite(p, "e1_rad", q11[6], e1) || !OptFinite(p, "e2_rad", q11[7], e2) || e1 < sc.q_min[6] || e1 > sc.q_max[6] || e2 < sc.q_min[7] || e2 > sc.q_max[7])) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_ext_angles_rad");
            if (const auto cs = calib_.RecordPoint(tcp_pt, e1, e2); cs != planning::CalibrationStatus::OK) return fail((cs == planning::CalibrationStatus::INVALID_ARGUMENT) ? IpcErrorCode::INVALID_PAYLOAD : IpcErrorCode::PREFLIGHT_FAILED, planning::ToString(cs));
            if (!log_op("positioner_calib_point_recorded", "", "record_pos_pt", PhaseStr(calib_.Status().phase))) return fail(IpcErrorCode::LOG_ERROR, "operator_event_log_failed");
            return ok_env("POSITIONER_POINT_RECORDED", {{"phase", PhaseStr(calib_.Status().phase)}, {"points_recorded", calib_.Status().points_recorded}, {"points_required", calib_.Status().points_required}, {"tcp_base_mm", tcp_pt}, {"e1_rad", e1}, {"e2_rad", e2}});
        }
        if (req.type == "FINISH_POSITIONER_CALIB") {
            if (calib_.Status().state != planning::PosCalibState::IN_PROGRESS) return fail(IpcErrorCode::NOT_READY, "positioner_calib_not_started");
            planning::PersistedPositionerCalib persisted{}; if (const auto cs = calib_.FinishPhase(&persisted); cs != planning::CalibrationStatus::OK) return fail(IpcErrorCode::PREFLIGHT_FAILED, planning::ToString(cs));
            if (const auto ss = calib_reg_.Save(persisted); ss != planning::CalibrationStatus::OK) { calib_corrupt_ = true; synced_model_id_.clear(); return fail((ss == planning::CalibrationStatus::IO_ERROR) ? IpcErrorCode::IO_ERROR : IpcErrorCode::PREFLIGHT_FAILED, planning::ToString(ss)); }
            if (!log_op("positioner_calib_finished", "", "finish_pos_calib", PhaseStr(calib_.Status().phase))) return fail(IpcErrorCode::LOG_ERROR, "operator_event_log_failed");
            return ok_env("POSITIONER_CALIB_FINISHED", {{"phase", PhaseStr(calib_.Status().phase)}, {"base_calibrated", persisted.base_calibrated}, {"workpiece_calibrated", persisted.workpiece_calibrated}, {"verified", persisted.verified},
                                                        {"max_verify_deviation_mm", calib_.Status().max_verify_deviation_mm}, {"avg_verify_deviation_mm", calib_.Status().avg_verify_deviation_mm}, {"calib_revision", calib_reg_.Revision()}});
        }
        ClearRtcpJob(); reset_non_rtcp_jobs(); IpcErrorCode pe = IpcErrorCode::NONE; std::string pd; nlohmann::json ack{};
        if (!BuildAndPlanRtcpJob(p, nullptr, false, pe, pd, &ack)) return fail(pe, pd);
        if (!log_op("rtcp_weld_planned", rtcp_job_id_, "plan_rtcp_weld", "")) { ClearRtcpJob(); return fail(IpcErrorCode::LOG_ERROR, "operator_event_log_failed"); }
        return ok_env("RTCP_WELD_JOB_PLANNED", std::move(ack));
    } catch (...) {
        out_err = IpcErrorCode::INVALID_PAYLOAD; out_resp = {"ipc/1.0", "ERROR", req.correlation_id, ts_ms, {{"ok", false}, {"error_code", "INVALID_PAYLOAD"}, {"detail", "positioner_rtcp_coordinator_exception"}}}; return true;
    }
}
dataplane::LogStatus PositionerRtcpCoordinator::StepRtcpJobCycle() noexcept {
    try {
        if (HasActiveZones() && (runner_.State() == jobs::RunnerState::JOGGING || runner_.State() == jobs::RunnerState::TRAJECTORY_ACTIVE || runner_.State() == jobs::RunnerState::HOMING)) {
            IpcErrorCode ze = IpcErrorCode::NONE; std::string zd;
            if (!CheckZones11({runner_.CurrentAllJointPositions()}, nullptr, ze, zd)) { if (weld_ != nullptr && !weld_->OnPostCommandAccepted("STOP_JOB", nlohmann::json::object(), 0)) return dataplane::LogStatus::IO_ERROR; if (IsActiveJob(jobs_.State())) (void)jobs_.StopJob("zone_violation"); (void)runner_.RequestHoldStop("zone_violation"); if (IsRtcpJobActive()) { if (spline_multipass_armed_ && wave7_ != nullptr) wave7_->NotifySplineInterrupted(rtcp_tau_steps_); rtcp_job_state_ = RtcpJobState::ABORTED; } return dataplane::LogStatus::OK; }
        }
        if (rtcp_job_state_ != RtcpJobState::RUNNING && rtcp_job_state_ != RtcpJobState::PAUSED) return dataplane::LogStatus::OK;
        const auto io = runner_.ReadIoState();
        if (runner_.State() == jobs::RunnerState::FAULT_LATCHED || io.estop_active || io.drive_fault_active || io.drive_fault_pin_active || io.drive_fault_latched || (weld_ != nullptr && weld_->IsWeldFaultLatched())) {
            if (pause_hold_active_) { pause_hold_active_ = false; (void)runner_.SetSpeedOverride(std::max(0.05, paused_override_), "rtcp_fault"); }
            if (runner_.State() == jobs::RunnerState::TRAJECTORY_ACTIVE || runner_.State() == jobs::RunnerState::JOGGING) (void)runner_.RequestHoldStop("rtcp_fault_stop");
            if (spline_multipass_armed_ && wave7_ != nullptr) wave7_->NotifySplineInterrupted(rtcp_tau_steps_);
            rtcp_job_state_ = RtcpJobState::ABORTED; return dataplane::LogStatus::OK;
        }
        if (rtcp_job_state_ == RtcpJobState::PAUSED) { if (runner_.State() != jobs::RunnerState::TRAJECTORY_ACTIVE) StopActiveRtcpForGate("rtcp_pause_abort"); return dataplane::LogStatus::OK; }
        if (runner_.State() == jobs::RunnerState::TRAJECTORY_ACTIVE && runner_.SpeedOverride() > 0.0) {
            rtcp_tau_steps_ += runner_.SpeedOverride();
            if ((multi_seam_armed_ || spline_multipass_armed_) && weld_ != nullptr && weld_->ProcessController().IsRecipeConfigured()) {
                int aw = -1; for (std::size_t wi = 0; wi < multi_seam_windows_.size(); ++wi) if (rtcp_tau_steps_ >= static_cast<double>(multi_seam_windows_[wi].start_step) && rtcp_tau_steps_ + 2.0 < static_cast<double>(multi_seam_windows_[wi].end_step)) { aw = static_cast<int>(wi); break; }
                auto wst = weld_->ProcessController().State();
                if (aw >= 0 && !rtcp_arc_stopped_ && last_ignited_win_ != aw) {
                    if (wst == welding::WeldState::POSTFLOW) { weld_->SafeStopOnShutdown(true); if (weld_->IsD3LogFaulted()) return dataplane::LogStatus::IO_ERROR; wst = weld_->ProcessController().State(); }
                    if (wst == welding::WeldState::IDLE) {
                        IpcEnvelope wresp{}; IpcErrorCode werr = IpcErrorCode::NONE; (void)weld_->TryInterceptCommand({"ipc/1.0", "WELD_ARC_START", "ms-arc-on", 0, {{"dry_run", rtcp_dry_run_}}}, synced_model_id_, 0, wresp, werr);
                        if (werr == IpcErrorCode::LOG_ERROR || weld_->IsD3LogFaulted()) return dataplane::LogStatus::IO_ERROR;
                        if (werr == IpcErrorCode::NONE) { last_ignited_win_ = aw; rtcp_arc_started_ = true; } else if (weld_->IsWeldFaultLatched()) { (void)runner_.RequestHoldStop("rtcp_arc_start_fault"); rtcp_job_state_ = RtcpJobState::ABORTED; }
                    }
                } else if (aw < 0 && (wst == welding::WeldState::PREFLOW || wst == welding::WeldState::IGNITING || wst == welding::WeldState::ARC_ACTIVE)) {
                    IpcEnvelope wresp{}; IpcErrorCode werr = IpcErrorCode::NONE; (void)weld_->TryInterceptCommand({"ipc/1.0", "WELD_ARC_STOP", "ms-arc-off", 0, nlohmann::json::object()}, synced_model_id_, 0, wresp, werr);
                    if (werr == IpcErrorCode::LOG_ERROR || weld_->IsD3LogFaulted()) return dataplane::LogStatus::IO_ERROR;
                }
            } else if (!rtcp_arc_started_ && !rtcp_arc_stopped_ && weld_ != nullptr && weld_->ProcessController().IsRecipeConfigured() && weld_->ProcessController().State() == welding::WeldState::IDLE &&
                       rtcp_tau_steps_ >= static_cast<double>(active_plan_.seam_start_step) && rtcp_tau_steps_ + 2.0 < static_cast<double>(active_plan_.seam_end_step)) {
                IpcEnvelope wresp{}; IpcErrorCode werr = IpcErrorCode::NONE;
                (void)weld_->TryInterceptCommand({"ipc/1.0", "WELD_ARC_START", "rtcp-arc-on", 0, {{"dry_run", rtcp_dry_run_}}}, synced_model_id_, 0, wresp, werr);
                if (werr == IpcErrorCode::LOG_ERROR || weld_->IsD3LogFaulted()) return dataplane::LogStatus::IO_ERROR;
                if (werr == IpcErrorCode::NONE) rtcp_arc_started_ = true;
                else if (weld_->IsWeldFaultLatched()) { (void)runner_.RequestHoldStop("rtcp_arc_start_fault"); rtcp_job_state_ = RtcpJobState::ABORTED; }
            }
            return dataplane::LogStatus::OK;
        }
        if (runner_.State() == jobs::RunnerState::STOPPING_HOLD) { rtcp_job_state_ = RtcpJobState::STOPPED; return dataplane::LogStatus::OK; }
        if (runner_.State() == jobs::RunnerState::IDLE && (weld_ == nullptr || weld_->ProcessController().State() == welding::WeldState::IDLE)) {
            const auto& qs = active_plan_.trajectory.q_steps; double ee = qs.empty() ? 1.0 : 0.0; const auto qn = runner_.CurrentAllJointPositions(); for (int j = 0; !qs.empty() && j < std::min(11, active_plan_.trajectory.num_joints); ++j) ee = std::max(ee, std::fabs(qn[static_cast<std::size_t>(j)] - qs.back()[static_cast<std::size_t>(j)]));
            if (!runner_.IsModeMotionPermitted() || ee > 1.0e-3 || (qs.size() > 2u && rtcp_tau_steps_ <= 0.0)) { StopActiveRtcpForGate("rtcp_interrupted_idle"); return dataplane::LogStatus::OK; }
            rtcp_job_state_ = RtcpJobState::COMPLETED; if (wave7_ != nullptr) wave7_->NotifyJobEnded();
            if (logger_ != nullptr && logger_->IsOpen() && logger_->LogOperatorEvent({0, "job_state_change", "", rtcp_job_id_, "rtcp_job_completed", "", "rtcp-complete", -1, 0.0}) != dataplane::LogStatus::OK) return dataplane::LogStatus::IO_ERROR;
        }
        return dataplane::LogStatus::OK;
    } catch (...) { return dataplane::LogStatus::IO_ERROR; }
}
void PositionerRtcpCoordinator::SafeStopOnShutdown() noexcept {
    try { if (IsRtcpJobActive()) { if (pause_hold_active_) { pause_hold_active_ = false; (void)runner_.SetSpeedOverride(std::max(0.05, paused_override_), "daemon_shutdown"); } rtcp_job_state_ = RtcpJobState::STOPPED; } } catch (...) {}
}
}  // namespace robotcontroller::ipc

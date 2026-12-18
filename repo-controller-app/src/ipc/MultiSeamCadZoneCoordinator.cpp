#include "robotcontroller/ipc/MultiSeamCadZoneCoordinator.hpp"
#include "robotcontroller/ipc/PositionerRtcpCoordinator.hpp"
#include "robotcontroller/ipc/ScanToWeldCoordinator.hpp"
#include "robotcontroller/ipc/SplineMultipassCellCoordinator.hpp"
#include "robotcontroller/ipc/WorkcellPoseCalibCoordinator.hpp"
#include "robotcontroller/adapters/WeldJobAdapter.hpp"
#include "robotcontroller/planning/NdofCellSupport.hpp"
#include <robotcore/kinematics/AnalyticalPieperIK.hpp>
#include <robotcore/kinematics/NumericalIk6.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
namespace robotcontroller::ipc { namespace {
constexpr double kMaxCoordMm = 1.0e6;
constexpr robotcore::kinematics::FkTransform kId4{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
bool IsActiveJob(jobs::JobState s) noexcept { return s == jobs::JobState::RUNNING || s == jobs::JobState::PAUSING || s == jobs::JobState::PAUSED || s == jobs::JobState::STOPPING; }
bool IsPrintVer(const std::string& s) noexcept { if (s.empty() || s.size() > 64u) return false; for (unsigned char c : s) if (c < 0x21u || c > 0x7Eu) return false; return true; }
bool ReqStr(const nlohmann::json& j, const char* k, std::string& out) { const auto it = j.find(k); return it != j.end() && it->is_string() && (out = it->get<std::string>(), true); }
bool OptSafeStr(const nlohmann::json& j, const char* k, const char* def, std::string& out) { const auto it = j.find(k); return (it == j.end()) ? (out = def, true) : (it->is_string() && (out = it->get<std::string>(), IsSafeIpcId(out))); }
bool OptBool(const nlohmann::json& j, const char* k, bool def, bool& out) { const auto it = j.find(k); return (it == j.end()) ? (out = def, true) : (it->is_boolean() && (out = it->get<bool>(), true)); }
bool ReqFin(const nlohmann::json& j, const char* k, double& out) { const auto it = j.find(k); return it != j.end() && it->is_number() && (out = it->get<double>(), std::isfinite(out)); }
bool OptFin(const nlohmann::json& j, const char* k, double def, double& out) { return (j.find(k) == j.end()) ? (out = def, true) : ReqFin(j, k, out); }
bool ReqU64(const nlohmann::json& j, const char* k, uint64_t& out) { const auto it = j.find(k); return it != j.end() && it->is_number_integer() && (it->is_number_unsigned() ? (out = it->get<uint64_t>(), true) : (it->get<int64_t>() >= 0 && (out = static_cast<uint64_t>(it->get<int64_t>()), true))); }
template <std::size_t N> bool ReqArr(const nlohmann::json& j, const char* k, std::array<double, N>& out) {
    const auto it = j.find(k); if (it == j.end() || !it->is_array() || it->size() != N) return false;
    for (std::size_t i = 0; i < N; ++i) { if (!(*it)[i].is_number() || !std::isfinite((*it)[i].get<double>())) return false; out[i] = (*it)[i].get<double>(); } return true;
}
template <std::size_t N> bool ReqArrSeq(const nlohmann::json& j, const char* k, std::size_t lo, std::size_t hi, std::vector<std::array<double, N>>& out) {
    const auto it = j.find(k); if (it == j.end() || !it->is_array() || it->size() < lo || it->size() > hi) return false;
    out.clear(); out.reserve(it->size());
    for (const auto& e : *it) { std::array<double, N> a{}; if (!ReqArr<N>(nlohmann::json{{"v", e}}, "v", a)) return false; out.push_back(a); } return true;
}
bool ParseZoneMode(const std::string& s, robotcore::safety::ZoneMode& o) noexcept { return (s == "DISABLED" && (o = robotcore::safety::ZoneMode::DISABLED, true)) || (s == "INSIDE_STOP" && (o = robotcore::safety::ZoneMode::INSIDE_STOP, true)) || (s == "OUTSIDE_STOP" && (o = robotcore::safety::ZoneMode::OUTSIDE_STOP, true)) || (s == "INSIDE_PERMITTED" && (o = robotcore::safety::ZoneMode::INSIDE_PERMITTED, true)); }
double MaxDiff11(const std::array<double, 11>& a, const std::array<double, 11>& b) noexcept { double m = 0.0; for (std::size_t i = 0; i < 11u; ++i) m = std::max(m, std::fabs(a[i] - b[i])); return m; }
IpcErrorCode MapCalErr(planning::CalibrationStatus s) noexcept { return (s == planning::CalibrationStatus::IO_ERROR) ? IpcErrorCode::IO_ERROR : ((s == planning::CalibrationStatus::INVALID_ARGUMENT || s == planning::CalibrationStatus::INSUFFICIENT_POINTS) ? IpcErrorCode::INVALID_PAYLOAD : IpcErrorCode::PREFLIGHT_FAILED); }
IpcErrorCode MapMotErr(jobs::MotionStatus s) noexcept {
    if (s == jobs::MotionStatus::UNCONFIGURED) return IpcErrorCode::NOT_READY; if (s == jobs::MotionStatus::BUSY) return IpcErrorCode::BUSY;
    if (s == jobs::MotionStatus::UNSUPPORTED_MODE || s == jobs::MotionStatus::MODE_FORBIDDEN) return IpcErrorCode::MODE_FORBIDDEN;
    if (s == jobs::MotionStatus::IK_FAILED || s == jobs::MotionStatus::PLAN_FAILED || s == jobs::MotionStatus::SAFETY_REJECTED) return IpcErrorCode::PREFLIGHT_FAILED;
    return (s == jobs::MotionStatus::FAULT_LATCHED) ? IpcErrorCode::FAULT_LATCHED : ((s == jobs::MotionStatus::LOG_ERROR) ? IpcErrorCode::LOG_ERROR : IpcErrorCode::INVALID_PAYLOAD);
}
}  // namespace
MultiSeamCadZoneCoordinator::MultiSeamCadZoneCoordinator(CellSharedContext& ctx) : ctx_(ctx) {}
MultiSeamCadZoneCoordinator::~MultiSeamCadZoneCoordinator() = default;
void MultiSeamCadZoneCoordinator::ClearCadProposals() noexcept {
    has_cad_proposal_ = has_accepted_cad_seams_ = has_accepted_scene_ = false; pending_cad_ = {}; accepted_seams_.clear(); accepted_scene_ = {}; cad_review_status_ = "none";
}
bool MultiSeamCadZoneCoordinator::PreflightNonRtcpZones(PositionerRtcpCoordinator& pos, const IpcEnvelope& req, const std::string& active_model_id, IpcErrorCode& out_err, std::string& out_det) {
    auto& rnr = pos.Runner(); auto& jbs = pos.Jobs();
    if (!rnr.IsConfigured() || active_model_id.empty()) return true;
    const auto& t = req.type; const auto& p = req.payload;
    if (t != "JOG_JOINT" && t != "JOG_CARTESIAN" && t != "START_HOMING" && t != "START_JOB" && t != "RESUME_JOB" &&
        t != "LOAD_JOB" && t != "IMPORT_WELD_JOB" && t != "PLAN_CONTINUOUS_WELD_JOB" && t != "REVIEW_SEAM_PROPOSAL" && t != "REVIEW_WORKPIECE_POSE") return true;
    if (pos.Wave7() != nullptr && !pos.Wave7()->PreflightNonRtcpCellGate(t, p, active_model_id, out_err, out_det)) return false;
    if (pos.ZoneCorrupt()) { out_err = IpcErrorCode::IO_ERROR; out_det = "corrupt_workspace_zone_registry"; return false; }
    if (!pos.HasActiveZones() || rnr.State() != jobs::RunnerState::IDLE) return true;
    const auto q0 = rnr.CurrentAllJointPositions(); const auto q6 = rnr.CurrentJointPositions(); const std::array<double, 5> ext5{q0[6], q0[7], q0[8], q0[9], q0[10]};
    const auto& pkg = rnr.Package(); const auto& tl = jbs.ActiveToolSnapshot(); const bool is_t1 = jobs::RequiresT1SpeedCap(rnr.Mode()), allow_jog = jobs::AllowsManualTeachOrJog(rnr.Mode());
    auto chk6 = [&](const std::vector<std::array<double, 6>>& qs, const std::array<double, 6>* sq) {
        pos.LastZoneReport() = planning::CheckTrajectoryWorkspaceZones6(pkg.safety, tl, pos.ActiveZones(), qs, sq, &ext5);
        if (pos.LastZoneReport().verdict == robotcore::safety::ZoneVerdict::CLEAR) return true;
        out_err = IpcErrorCode::PREFLIGHT_FAILED; out_det = std::string("zone_violation:") + robotcore::safety::ToString(pos.LastZoneReport().verdict) + ":" + std::to_string(pos.LastZoneReport().violated_zone_id); return false;
    };
    auto solve6 = [&](const std::array<double, 3>& xyz, const std::array<double, 4>& qw, const std::array<double, 6>& seed, std::array<double, 6>& qo) {
        robotcore::kinematics::FkTransform tf{}; if (!robotcore::kinematics::PoseToFkTransform(xyz[0], xyz[1], xyz[2], qw[0], qw[1], qw[2], qw[3], tf)) return false;
        if (robotcore::kinematics::IsPieperSphericalWristCompatible(pkg.kinematics)) { robotcore::kinematics::PieperIkSolutionSet iks{}; robotcore::kinematics::PieperIkSolution b{}; if (robotcore::kinematics::SolvePieperIk6(pkg.kinematics, tf, tl.tcp_xyz_mm, tl.tcp_rpy_rad, iks) == robotcore::kinematics::PieperIkStatus::OK && robotcore::kinematics::SelectNearestPieperSolution(iks, seed, b) == robotcore::kinematics::PieperIkStatus::OK) { qo = b.q; return true; } }
        robotcore::kinematics::NumericalIkSolutionPod nik{}; return robotcore::kinematics::SolveNumericalIk6(pkg.kinematics, tf, tl.tcp_xyz_mm, tl.tcp_rpy_rad, seed, nik) == robotcore::kinematics::PieperIkStatus::OK && (qo = nik.q, true);
    };
    auto chk_wjob = [&](const jobs::WaypointJob& wj) {
        if (!planning::IsLegacy6rStandardDh(pkg)) {
            auto qp = q0; std::vector<std::array<double, 11>> zs; const std::size_t nj = static_cast<std::size_t>(std::min(6, pkg.safety.num_joints));
            for (const auto& wp : wj.waypoints) {
                auto qt = qp;
                if (wp.kind == jobs::WaypointKind::JOINT) for (std::size_t j = 0; j < nj; ++j) qt[j] = wp.joint_q_rad[j];
                else {
                    robotcore::kinematics::FkTransform tf{};
                    if (!robotcore::kinematics::PoseToFkTransform(wp.pos_mm[0], wp.pos_mm[1], wp.pos_mm[2], wp.quat_wxyz[0], wp.quat_wxyz[1], wp.quat_wxyz[2], wp.quat_wxyz[3], tf)) return true;
                    if (planning::IsArm6Package(pkg)) {
                        std::array<double, 6> q6_sol{};
                        if (!planning::SolvePackageNearestIk6(pkg, tf, tl.tcp_xyz_mm, tl.tcp_rpy_rad, {qp[0], qp[1], qp[2], qp[3], qp[4], qp[5]}, q6_sol)) return true;
                        for (std::size_t j = 0; j < 6u; ++j) qt[j] = q6_sol[j];
                    } else {
                        robotcore::kinematics::NdofIkSolutionSetPod iks{};
                        if (robotcore::kinematics::SolveNdofArmIk(pkg.ndof_urdf, tf, tl.tcp_xyz_mm, tl.tcp_rpy_rad, qp, iks) != robotcore::kinematics::NdofStatus::OK || iks.count == 0u) return true;
                        qt = iks.solutions[0].q;
                    }
                }
                for (int s = 1; s <= 16; ++s) { std::array<double, 11> qm = qp; for (std::size_t j = 0; j < 11u; ++j) qm[j] = qp[j] + (s / 16.0) * (qt[j] - qp[j]); zs.push_back(qm); }
                qp = qt;
            }
            return zs.empty() || pos.CheckZones11(zs, &q0, out_err, out_det);
        }
        auto qp = q6; std::vector<std::array<double, 6>> qs;
        for (const auto& wp : wj.waypoints) { std::array<double, 6> qt = wp.joint_q_rad; if (wp.kind == jobs::WaypointKind::CARTESIAN && !solve6(wp.pos_mm, wp.quat_wxyz, qp, qt)) return true; for (int s = 1; s <= 16; ++s) { std::array<double, 6> qm{}; for (std::size_t j = 0; j < 6u; ++j) qm[j] = qp[j] + (s / 16.0) * (qt[j] - qp[j]); qs.push_back(qm); } qp = qt; }
        return qs.empty() || chk6(qs, &q6);
    };
    if ((t == "START_JOB" || t == "RESUME_JOB" || t == "REVIEW_SEAM_PROPOSAL" || t == "REVIEW_WORKPIECE_POSE") && !pos.CheckZones11({q0}, &q0, out_err, out_det)) return false;
    if (t == "START_HOMING" && allow_jog) {
        const auto qh = planning::BuildPackageHomeJoints11(pkg);
        std::vector<std::array<double, 11>> zs(16); for (int s = 1; s <= 16; ++s) for (std::size_t j = 0; j < 11u; ++j) zs[static_cast<std::size_t>(s - 1)][j] = q0[j] + (s / 16.0) * (qh[j] - q0[j]);
        return pos.CheckZones11(zs, &q0, out_err, out_det);
    }
    if (t == "JOG_JOINT" && allow_jog) {
        uint64_t jx = 99; double dj = 0.0;
        if (ReqU64(p, "joint_idx", jx) && jx < static_cast<uint64_t>(pkg.safety.num_joints) && ReqFin(p, "delta_rad", dj)) {
            const int nsub = std::clamp(static_cast<int>(std::ceil(std::fabs(dj) / 0.02)), 16, 256); std::vector<std::array<double, 11>> zs(static_cast<std::size_t>(nsub));
            for (int s = 1; s <= nsub; ++s) { zs[static_cast<std::size_t>(s - 1)] = q0; zs[static_cast<std::size_t>(s - 1)][static_cast<std::size_t>(jx)] += (static_cast<double>(s) / nsub) * dj; }
            return pos.CheckZones11(zs, &q0, out_err, out_det);
        }
    } else if (t == "JOG_CARTESIAN" && allow_jog) {
        if (!pos.CheckZones11({q0}, &q0, out_err, out_det)) return false;
        double dx = 0.0, dy = 0.0, dz = 0.0, sc = 0.25;
        if (!ReqFin(p, "dx_mm", dx) || !ReqFin(p, "dy_mm", dy) || !ReqFin(p, "dz_mm", dz) || !OptFin(p, "speed_scale", 0.25, sc) || sc <= 0.0 || sc > 0.25) return true;
        if (planning::IsLegacy6rStandardDh(pkg)) {
            jobs::DiscreteStepTrajectory jtraj{}; auto pkg6 = pkg; pkg6.safety.num_joints = 6; pkg6.safety.num_external_axes = 0;
            for (std::size_t k = 6u; k < 11u; ++k) pkg6.safety.q_min[k] = pkg6.safety.q_max[k] = pkg6.safety.qd_max[k] = pkg6.safety.qdd_max[k] = 0.0;
            if (jobs::PlanTwaCartesianJog(pkg6, rnr.T1Limits(), q6, dx, dy, dz, sc, jtraj) == jobs::MotionStatus::OK) return chk6(jtraj.q_steps, &jtraj.start_q);
        } else if (planning::IsArm6Package(pkg)) {
            jobs::DiscreteStepTrajectory jtraj{};
            if (jobs::PlanTwaCartesianJog(pkg, rnr.T1Limits(), q6, dx, dy, dz, sc, jtraj) == jobs::MotionStatus::OK) {
                std::vector<std::array<double, 11>> zs; zs.reserve(jtraj.q_steps.size());
                for (const auto& q : jtraj.q_steps) zs.push_back({q[0], q[1], q[2], q[3], q[4], q[5]});
                return zs.empty() || pos.CheckZones11(zs, &q0, out_err, out_det);
            }
        } else {
            robotcore::trajectory::JointPtpNPlan pn{};
            if (planning::PlanNdofCartesianJog(pkg, rnr.T1LimitsN(), q0, dx, dy, dz, sc, pn) != jobs::MotionStatus::OK) return true;
            std::vector<std::array<double, 11>> zs(16, q0);
            for (int s = 1; s <= 16; ++s) { robotcore::trajectory::JointPtpNSample smp{}; if (robotcore::trajectory::SampleJointPtpN(pn, (pn.total_duration * s) / 16.0, smp) == robotcore::trajectory::SampleStatus::OK) zs[static_cast<std::size_t>(s - 1)] = smp.q; }
            return pos.CheckZones11(zs, &q0, out_err, out_det);
        }
    } else if (t == "LOAD_JOB") {
        std::string jid; jobs::WaypointJob wj{}; if (ReqStr(p, "job_id", jid) && IsSafeIpcId(jid) && jobs::JobManager::ReadJobFromFile(pos.Workspace().jobs_dir / (jid + ".json"), wj) == jobs::JobStatus::OK) return chk_wjob(wj);
    } else if (t == "IMPORT_WELD_JOB") {
        adapters::ConvertedWeldJob cj{}; const auto wv = (pos.Weld() != nullptr) ? pos.Weld()->ProcessController().ActiveWeave() : welding::WeaveConfig{}; std::string jid;
        if (p.contains("job_id") && !p.contains("weld_job") && !p.contains("weld_job_json")) {
            if (ReqStr(p, "job_id", jid) && IsSafeIpcId(jid) && adapters::ImportCypWeldJobFile(pos.Workspace().jobs_dir / (jid + ".json"), pkg.kinematics.name, tl.tcp_id, pkg.safety, wv, is_t1, cj) == adapters::WeldJobImportStatus::OK) return chk_wjob(cj.waypoint_job);
        } else if (p.contains("weld_job") && p["weld_job"].is_object() && !p.contains("job_id") && !p.contains("weld_job_json")) {
            if (adapters::ImportCypWeldJobJson(p["weld_job"].dump(-1, ' ', false, nlohmann::json::error_handler_t::replace), pkg.kinematics.name, tl.tcp_id, pkg.safety, wv, is_t1, cj) == adapters::WeldJobImportStatus::OK) return chk_wjob(cj.waypoint_job);
        } else if (p.contains("weld_job_json") && p["weld_job_json"].is_string() && !p.contains("job_id") && !p.contains("weld_job")) {
            if (adapters::ImportCypWeldJobJson(p["weld_job_json"].get<std::string>(), pkg.kinematics.name, tl.tcp_id, pkg.safety, wv, is_t1, cj) == adapters::WeldJobImportStatus::OK) return chk_wjob(cj.waypoint_job);
        }
    } else if (t == "PLAN_CONTINUOUS_WELD_JOB" && p.contains("seam_start_pose") && p.contains("segments") && p["segments"].is_array()) {
        std::array<double, 3> sp{}, ao{0, 0, 30}, ro{0, 0, 30}; std::array<double, 4> sq{}; jobs::WaypointJob wj{};
        if (p["seam_start_pose"].is_object() && ReqArr<3>(p["seam_start_pose"], "pos_mm", sp) && ReqArr<4>(p["seam_start_pose"], "quat_wxyz", sq)) {
            (void)ReqArr<3>(p, "approach_offset_mm", ao); (void)ReqArr<3>(p, "retract_offset_mm", ro);
            wj.waypoints.push_back({jobs::WaypointKind::CARTESIAN, {}, {sp[0] + ao[0], sp[1] + ao[1], sp[2] + ao[2]}, sq, 0.25}); wj.waypoints.push_back({jobs::WaypointKind::CARTESIAN, {}, sp, sq, 0.25}); auto lp = sp; auto lq = sq;
            for (const auto& it : p["segments"]) {
                if (it.is_object() && it.contains("via_pose") && it["via_pose"].is_object()) { std::array<double, 3> vp{}; std::array<double, 4> vq{}; if (ReqArr<3>(it["via_pose"], "pos_mm", vp) && ReqArr<4>(it["via_pose"], "quat_wxyz", vq)) wj.waypoints.push_back({jobs::WaypointKind::CARTESIAN, {}, vp, vq, 0.25}); }
                if (it.is_object() && it.contains("target_pose") && it["target_pose"].is_object() && ReqArr<3>(it["target_pose"], "pos_mm", lp) && ReqArr<4>(it["target_pose"], "quat_wxyz", lq)) wj.waypoints.push_back({jobs::WaypointKind::CARTESIAN, {}, lp, lq, 0.25});
            }
            wj.waypoints.push_back({jobs::WaypointKind::CARTESIAN, {}, {lp[0] + ro[0], lp[1] + ro[1], lp[2] + ro[2]}, lq, 0.25}); return chk_wjob(wj);
        }
    }
    return true;
}
void MultiSeamCadZoneCoordinator::OnPostCommandAccepted(const std::string& req_type) noexcept {
    try {
        if (req_type == "SELECT_ROBOT_MODEL") {
            ext_root_4pin_valid_ = has_cad_proposal_ = has_accepted_cad_seams_ = has_accepted_scene_ = false; last_ext4_ = {};
            pending_cad_ = {}; accepted_seams_.clear(); accepted_scene_ = {}; cad_review_status_ = "none"; accepted_cad_prop_id_.clear(); accepted_assembly_id_.clear(); accepted_wp_frame_.clear();
        } else if (req_type == "SELECT_ACTIVE_TOOL" || req_type == "UPSERT_TOOL" || req_type == "FINISH_CALIBRATION" || req_type == "CALIBRATE_TCP_ORIENTATION_ABC" ||
                   req_type == "CALIBRATE_BASE_INDIRECT_4PT" || req_type == "CALIBRATE_EXTERNAL_ROOT_4PIN" || req_type == "FINISH_BASE_CALIBRATION" ||
                   req_type == "START_POSITIONER_CALIB" || req_type == "FINISH_POSITIONER_CALIB" || req_type == "SET_POSITIONER_ANGLE" || req_type == "LOAD_JOB" ||
                   req_type == "IMPORT_WELD_JOB" || req_type == "PLAN_CONTINUOUS_WELD_JOB" || req_type == "PLAN_RTCP_WELD_JOB" || req_type == "OPTIMIZE_RTCP_WELD_JOB" || req_type == "SCAN_START" || req_type == "LOCATE_WORKPIECE_6D" || req_type == "PLAN_SPLINE_MULTIPASS_WELD_JOB") {
            has_cad_proposal_ = has_accepted_cad_seams_ = has_accepted_scene_ = false; pending_cad_ = {}; accepted_seams_.clear(); accepted_scene_ = {}; cad_review_status_ = "none";
            if (ctx_.Wave7() != nullptr && req_type != "PLAN_SPLINE_MULTIPASS_WELD_JOB") ctx_.Wave7()->ClearGrooveState();
        }
    } catch (...) {}
}
bool MultiSeamCadZoneCoordinator::TryInterceptCommand(const IpcEnvelope& req, const std::string& active_model_id, int64_t ts_ms, IpcEnvelope& out_resp, IpcErrorCode& out_err) {
    try {
        auto ac = ctx_.AccessCell(); auto* wave7 = ctx_.Wave7(); const auto& p = req.payload; const auto& cid = req.correlation_id;
        auto fail = [&](IpcErrorCode c, const std::string& d) { out_err = c; out_resp = {"ipc/1.0", "ERROR", cid, ts_ms, {{"ok", false}, {"error_code", ToString(c)}, {"detail", d}}}; return true; };
        auto ok_env = [&](const char* t, nlohmann::json body) { out_err = IpcErrorCode::NONE; body["ok"] = true; out_resp = {"ipc/1.0", t, cid, ts_ms, std::move(body)}; return true; };
        auto log_op = [&](const char* ev, const char* act, const std::string& rsn, double delta = 0.0) { return ac.logger == nullptr || !ac.logger->IsOpen() || ac.logger->LogOperatorEvent({0, ev, "", "", act, rsn, cid, -1, delta}) == dataplane::LogStatus::OK; };
        const bool cfgd = ac.runner.IsConfigured() && !active_model_id.empty();
        if (ac.pos != nullptr) ac.pos->SyncPackageCalibrationState(active_model_id);
        if (req.type == "GET_WORKSPACE_ZONES") {
            nlohmann::json cz = nlohmann::json::array(), az = nlohmann::json::array();
            if (cfgd && ac.pos != nullptr) {
                for (uint8_t i = 0; i < ac.pos->ActiveZones().cartesian_count; ++i) { const auto& c = ac.pos->ActiveZones().cartesian[i]; cz.push_back({{"id", c.id}, {"mode", robotcore::safety::ToString(c.mode)}, {"check_flange_and_wrist", c.check_flange_and_wrist}, {"origin_xyz_mm", c.origin_xyz_mm}, {"origin_rpy_rad", c.origin_rpy_rad}, {"min_xyz_mm", c.min_xyz_mm}, {"max_xyz_mm", c.max_xyz_mm}}); }
                for (uint8_t i = 0; i < ac.pos->ActiveZones().axis_count; ++i) { const auto& a = ac.pos->ActiveZones().axis[i]; az.push_back({{"id", a.id}, {"mode", robotcore::safety::ToString(a.mode)}, {"axis_mask", a.axis_mask}, {"min_rad", a.min_rad}, {"max_rad", a.max_rad}}); }
            }
            return ok_env("WORKSPACE_ZONES_STATE", {{"configured", cfgd}, {"revision", (cfgd && ac.pos) ? ac.pos->ZoneReg().Revision() : 0ULL}, {"corrupt", (cfgd && ac.pos) ? ac.pos->ZoneCorrupt() : false}, {"cartesian_zones", std::move(cz)}, {"axis_zones", std::move(az)}});
        }
        if (req.type == "GET_MULTISEAM_CAD_ZONE_STATE") {
            const bool ms_ok = cfgd && ac.pos != nullptr && ac.pos->IsMultiSeamArmed();
            return ok_env("MULTISEAM_CAD_ZONE_STATE", {{"configured", cfgd}, {"perception_configured", !ac.perception_ep.empty()}, {"perception_online", ac.perception_online}, {"zone_revision", (cfgd && ac.pos) ? ac.pos->ZoneReg().Revision() : 0ULL}, {"zone_corrupt", (cfgd && ac.pos) ? ac.pos->ZoneCorrupt() : false}, {"cartesian_zone_count", (cfgd && ac.pos) ? ac.pos->ActiveZones().cartesian_count : 0u}, {"axis_zone_count", (cfgd && ac.pos) ? ac.pos->ActiveZones().axis_count : 0u},
                {"last_zone_verdict", (cfgd && ac.pos) ? robotcore::safety::ToString(ac.pos->LastZoneReport().verdict) : "CLEAR"}, {"last_violated_zone_id", (cfgd && ac.pos) ? ac.pos->LastZoneReport().violated_zone_id : 0u}, {"ext_root_4pin_calibrated", ext_root_4pin_valid_}, {"ext_root_rms_mm", last_ext4_.rms_error_mm}, {"ext_root_max_err_mm", last_ext4_.max_error_mm}, {"ext_root_pin_faceplate_mm", last_ext4_.pin_faceplate_mm}, {"T_base_posroot", last_ext4_.T_base_posroot},
                {"has_cad_proposal", has_cad_proposal_}, {"cad_review_status", cad_review_status_}, {"cad_proposal_id", has_cad_proposal_ ? pending_cad_.proposal_id : accepted_cad_prop_id_}, {"cad_assembly_id", has_cad_proposal_ ? pending_cad_.assembly_id : accepted_assembly_id_}, {"cad_workpiece_frame_id", has_cad_proposal_ ? pending_cad_.workpiece_frame_id : accepted_wp_frame_},
                {"cad_total_candidates", has_cad_proposal_ ? pending_cad_.total_candidates : static_cast<uint32_t>(accepted_seams_.size())}, {"cad_accessible_count", has_cad_proposal_ ? pending_cad_.accessible_count : static_cast<uint32_t>(accepted_seams_.size())}, {"cad_occluded_count", has_cad_proposal_ ? pending_cad_.occluded_count : 0u}, {"accepted_seam_count", accepted_seams_.size()}, {"multiseam_armed", ms_ok},
                {"multiseam_job_id", ms_ok ? ac.pos->RtcpJobId() : ""}, {"multiseam_window_count", ms_ok ? ac.pos->MultiSeamWindows().size() : 0u}, {"multiseam_air_travel_mm", ms_ok ? ac.pos->MultiSeamAirMm() : 0.0}, {"multiseam_max_gravity_deg", ms_ok ? ac.pos->ActivePlan().max_gravity_residual_deg : 0.0}, {"last_jog_locked_err_mm", last_jog_locked_err_mm_}, {"last_jog_max_tcp_mm_s", last_jog_max_tcp_mm_s_}});
        }
        const bool is_t1_only = (req.type == "CONFIGURE_WORKSPACE_ZONES" || req.type == "CALIBRATE_EXTERNAL_ROOT_4PIN" || req.type == "JOG_RTCP_COORDINATED");
        const bool is_ops = (req.type == "EXTRACT_CAD_WELD_SEAMS" || req.type == "REVIEW_CAD_SEAM_PROPOSALS" || req.type == "PLAN_MULTISEAM_WELD_JOB");
        if (!is_t1_only && !is_ops) return false;
        if (!cfgd || ac.pos == nullptr) return fail(IpcErrorCode::NOT_READY, "unconfigured");
        if (ac.runner.State() == jobs::RunnerState::IDLE) { if (const auto hw = ac.runner.StepCycle(); hw != jobs::MotionStatus::OK) { SyncFaultLatchToJobs(ac.runner, ac.jobs); return fail((hw == jobs::MotionStatus::LOG_ERROR) ? IpcErrorCode::LOG_ERROR : IpcErrorCode::FAULT_LATCHED, jobs::ToString(hw)); } }
        if (ac.runner.State() == jobs::RunnerState::FAULT_LATCHED || (ac.weld != nullptr && ac.weld->IsWeldFaultLatched())) return fail(IpcErrorCode::FAULT_LATCHED, "FAULT_LATCHED");
        if (ac.runner.State() != jobs::RunnerState::IDLE || IsActiveJob(ac.jobs.State()) || ac.pos->IsRtcpJobActive() || (ac.weld != nullptr && ac.weld->ProcessController().State() != welding::WeldState::IDLE)) return fail(IpcErrorCode::BUSY, "motion_job_or_weld_active");
        if (!ac.runner.IsHomed()) return fail(IpcErrorCode::NOT_READY, "homing_required");
        if (is_t1_only && !jobs::AllowsManualTeachOrJog(ac.runner.Mode())) return fail(IpcErrorCode::MODE_FORBIDDEN, "command_requires_manual_t1");
        if (is_ops && !jobs::AllowsProgramPreflight(ac.runner.Mode())) return fail(IpcErrorCode::MODE_FORBIDDEN, "unsupported_mode");
        if (req.type == "CONFIGURE_WORKSPACE_ZONES") {
            if (ac.pos->ZoneCorrupt()) return fail(IpcErrorCode::IO_ERROR, "corrupt_workspace_zone_registry");
            if (!p.contains("cartesian_zones") && !p.contains("axis_zones")) return fail(IpcErrorCode::INVALID_PAYLOAD, "missing_zone_arrays");
            robotcore::safety::WorkspaceZoneSetPod zs{};
            if (p.contains("cartesian_zones")) {
                if (!p["cartesian_zones"].is_array() || p["cartesian_zones"].size() > robotcore::safety::MAX_WORKSPACE_ZONES) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_cartesian_zones");
                zs.cartesian_count = static_cast<uint8_t>(p["cartesian_zones"].size());
                for (uint8_t i = 0; i < zs.cartesian_count; ++i) {
                    const auto& jz = p["cartesian_zones"][i]; uint64_t zid = 0; std::string ms; auto& c = zs.cartesian[i];
                    if (!jz.is_object() || !ReqU64(jz, "id", zid) || zid == 0ULL || zid > 255ULL || !ReqStr(jz, "mode", ms) || !ParseZoneMode(ms, c.mode) || !OptBool(jz, "check_flange_and_wrist", true, c.check_flange_and_wrist) || !ReqArr<3>(jz, "origin_xyz_mm", c.origin_xyz_mm) || !ReqArr<3>(jz, "origin_rpy_rad", c.origin_rpy_rad) || !ReqArr<3>(jz, "min_xyz_mm", c.min_xyz_mm) || !ReqArr<3>(jz, "max_xyz_mm", c.max_xyz_mm)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_cartesian_zone_entry");
                    c.id = static_cast<uint8_t>(zid);
                }
            }
            if (p.contains("axis_zones")) {
                if (!p["axis_zones"].is_array() || p["axis_zones"].size() > robotcore::safety::MAX_WORKSPACE_ZONES) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_axis_zones");
                zs.axis_count = static_cast<uint8_t>(p["axis_zones"].size());
                for (uint8_t i = 0; i < zs.axis_count; ++i) {
                    const auto& jz = p["axis_zones"][i]; uint64_t zid = 0, mask = 0; std::string ms; auto& a = zs.axis[i];
                    if (!jz.is_object() || !ReqU64(jz, "id", zid) || zid == 0ULL || zid > 255ULL || !ReqStr(jz, "mode", ms) || !ParseZoneMode(ms, a.mode) || !ReqU64(jz, "axis_mask", mask) || mask > 0x7FFULL || !ReqArr<11>(jz, "min_rad", a.min_rad) || !ReqArr<11>(jz, "max_rad", a.max_rad)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_axis_zone_entry");
                    a.id = static_cast<uint8_t>(zid); a.axis_mask = static_cast<uint16_t>(mask);
                }
            }
            if (const auto st = ac.pos->ZoneReg().Save(ac.runner.Package().safety, zs, planning::OptionalNdofChainPtr(ac.runner.Package())); st != planning::CalibrationStatus::OK) { if (st != planning::CalibrationStatus::INVALID_ARGUMENT) { ac.pos->ZoneCorrupt() = true; ac.pos->ClearSyncedModel(); return fail(IpcErrorCode::IO_ERROR, planning::ToString(st)); } return fail(IpcErrorCode::INVALID_PAYLOAD, planning::ToString(st)); }
            ac.pos->ActiveZones() = zs; ac.pos->LastZoneReport() = {robotcore::safety::ZoneVerdict::CLEAR, 0, robotcore::safety::MonitoredPointKind::NONE, -1, 0, 0.0}; ac.pos->ClearRtcpJob(); if (ctx_.Scan()) ctx_.Scan()->ClearAcceptedScanJob(ts_ms);
            if (!log_op("workspace_zones_configured", "configure_zones", active_model_id, static_cast<double>(zs.cartesian_count + zs.axis_count))) return fail(IpcErrorCode::LOG_ERROR, "operator_event_log_failed");
            return ok_env("WORKSPACE_ZONES_CONFIGURED", {{"revision", ac.pos->ZoneReg().Revision()}, {"cartesian_count", zs.cartesian_count}, {"axis_count", zs.axis_count}});
        }
        if (req.type == "CALIBRATE_EXTERNAL_ROOT_4PIN") {
            const auto& pkg = ac.runner.Package();
            if (!ac.pos->HasExtAxes() || !planning::IsLegacy6rStandardDh(pkg) || pkg.safety.num_joints != 8) return fail(IpcErrorCode::PREFLIGHT_FAILED, "external_axes_unavailable");
            if (ac.pos->CalibCorrupt()) return fail(IpcErrorCode::IO_ERROR, "corrupt_positioner_calib_registry");
            planning::ExternalRoot4PinPolicy pol{};
            if (!OptFin(p, "max_rms_mm", 1.0, pol.max_rms_mm) || !OptFin(p, "max_error_mm", 2.0, pol.max_error_mm) || !OptFin(p, "min_pairwise_distance_mm", 20.0, pol.min_pairwise_distance_mm)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_ext_root_4pin_policy");
            planning::ExternalRoot4PinResult res{}; planning::CalibrationStatus cs = planning::CalibrationStatus::INVALID_ARGUMENT;
            if (p.contains("joint8_samples_rad")) { std::vector<std::array<double, 8>> q8s; if (!ReqArrSeq<8>(p, "joint8_samples_rad", 4u, 32u, q8s)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_joint8_samples_rad"); cs = planning::SolveExternalRoot4PinFromJoints(pkg, ac.jobs.ActiveToolSnapshot(), ac.pos->Calib().Config(), q8s, res, pol); }
            else { std::vector<std::array<double, 3>> tpts; std::vector<std::array<double, 2>> exts; if (!ReqArrSeq<3>(p, "tcp_samples_base_mm", 4u, 32u, tpts) || !ReqArrSeq<2>(p, "ext_samples_rad", tpts.size(), tpts.size(), exts)) return fail(IpcErrorCode::INVALID_PAYLOAD, "missing_joint8_or_tcp_ext_samples"); std::vector<planning::ExternalRoot4PinSample> smps(tpts.size()); for (std::size_t i = 0; i < tpts.size(); ++i) smps[i] = {tpts[i], exts[i][0], exts[i][1]}; cs = planning::SolveExternalRoot4Pin(ac.pos->Calib().Config(), smps, res, pol); }
            if (cs != planning::CalibrationStatus::OK) return fail(MapCalErr(cs), planning::ToString(cs));
            ac.pos->Calib().Cancel(); planning::PersistedPositionerCalib per{res.base_xyz_mm, res.base_rpy_rad, kId4, res.max_error_mm, true, false, false};
            if (ac.pos->Calib().ApplyPersisted(per) != planning::CalibrationStatus::OK) return fail(IpcErrorCode::PREFLIGHT_FAILED, "invalid_4pin_transform");
            if (const auto ss = ac.pos->CalibReg().Save(per); ss != planning::CalibrationStatus::OK) { ac.pos->CalibCorrupt() = true; ac.pos->ClearSyncedModel(); return fail(IpcErrorCode::IO_ERROR, planning::ToString(ss)); }
            ac.pos->ClearRtcpJob(); if (ctx_.Scan()) ctx_.Scan()->ClearAcceptedScanJob(ts_ms);
            if (!log_op("external_root_4pin_calibrated", "calibrate_ext_root_4pin", active_model_id, res.rms_error_mm)) return fail(IpcErrorCode::LOG_ERROR, "operator_event_log_failed");
            last_ext4_ = res; ext_root_4pin_valid_ = true;
            return ok_env("EXTERNAL_ROOT_4PIN_CALIBRATED", {{"base_xyz_mm", res.base_xyz_mm}, {"base_rpy_rad", res.base_rpy_rad}, {"pin_faceplate_mm", res.pin_faceplate_mm}, {"T_base_posroot", res.T_base_posroot}, {"rms_error_mm", res.rms_error_mm}, {"max_error_mm", res.max_error_mm}, {"condition_number", res.condition_number}, {"sample_count", res.sample_count}, {"calib_revision", ac.pos->CalibReg().Revision()}});
        }
        if (req.type == "EXTRACT_CAD_WELD_SEAMS") {
            std::string wpf, preset; double scale = 1.0, min_len = 12.0, min_open = 35.0; bool only_acc = false;
            if (!ReqStr(p, "workpiece_frame_id", wpf) || !IsSafeIpcId(wpf) || wpf == "base" || !OptSafeStr(p, "cad_preset", "gusset_box", preset) || !OptFin(p, "cad_scale", 1.0, scale) || !OptFin(p, "min_seam_length_mm", 12.0, min_len) || !OptFin(p, "min_openness_deg", 35.0, min_open) || !OptBool(p, "only_accessible", false, only_acc) || scale < 0.1 || scale > 5.0 || min_len < 2.0 || min_len > 500.0 || min_open < 5.0 || min_open > 89.0) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_extract_cad_args");
            nlohmann::json obstacles = nlohmann::json::array();
            if (p.contains("fixture_obstacles")) { if (!p["fixture_obstacles"].is_array() || p["fixture_obstacles"].size() > 64u) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_fixture_obstacles"); obstacles = p["fixture_obstacles"]; }
            if (wave7 != nullptr) wave7->ClearGrooveState();
            ctx_.ResetProposalsUpToWave6(ts_ms);
            if (ac.perception_ep.empty()) { ac.perception_online = false; return fail(IpcErrorCode::NOT_READY, "perception_endpoint_unconfigured"); }
            std::vector<planning::CalibratedFrameEntry> frames; if (const auto fs = ac.frame_reg.ListFrames(frames); fs != planning::CalibrationStatus::OK) return fail(MapCalErr(fs), planning::ToString(fs));
            bool found_wpf = false; std::array<double, 16> auth_tf = kId4; nlohmann::json farr = nlohmann::json::array();
            for (const auto& f : frames) { if (f.frame_id == wpf && f.parent_id == "base") { found_wpf = true; auth_tf = f.transform_parent_to_frame; } farr.push_back({{"frame_id", f.frame_id}, {"parent_id", f.parent_id}, {"transform_parent_to_frame", f.transform_parent_to_frame}}); }
            if (!found_wpf) return fail(IpcErrorCode::PREFLIGHT_FAILED, "uncalibrated_workpiece_frame");
            const uint64_t cap_ns = std::max<uint64_t>(1ULL, (ac.logger != nullptr) ? ac.logger->NowNs() : dataplane::DefaultMonotonicNowNs());
            const nlohmann::json world_doc = {{"schema_version", "world-snapshot/0.1"}, {"ts_ns", cap_ns}, {"scene_revision", ++ac.job_seq}, {"producer", "robotcontroller"}, {"units", {{"length", "mm"}, {"angle", "rad"}}}, {"frames", std::move(farr)}, {"obstacles", obstacles}};
            planning::ValidatedSceneView pre_scene{};
            if (planning::ParseWorldSnapshotForPlanning(world_doc.dump(-1, ' ', false, nlohmann::json::error_handler_t::replace), pre_scene) != planning::CollisionVerdict::CLEAR) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_scene_or_fixture_obstacles");
            const auto t0 = std::chrono::steady_clock::now();
            auto rem_ms = [&]() { return static_cast<int>(ac.perception_timeout_ms) - static_cast<int>(std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t0).count()); };
            nlohmann::json w_rep, c_rep, c_req{{"workpiece_frame_id", wpf}, {"cad_preset", preset}, {"cad_scale", scale}, {"min_seam_length_mm", min_len}, {"min_openness_deg", min_open}, {"only_accessible", only_acc}};
            if (p.contains("cad_assembly")) c_req["cad_assembly"] = p["cad_assembly"];
            if (!ctx_.CallPerceptionIpc("SET_WORLD_SNAPSHOT", cid + "-wsc", ts_ms, {{"world_snapshot", world_doc}}, rem_ms(), w_rep) || w_rep.value("type", "") != "WORLD_SNAPSHOT_ACK") return fail(w_rep.empty() ? IpcErrorCode::IO_ERROR : IpcErrorCode::PREFLIGHT_FAILED, w_rep.empty() ? "perception_unavailable" : "perception_rejected_world_snapshot");
            if (!ctx_.CallPerceptionIpc("EXTRACT_CAD_SEAMS", cid, ts_ms, c_req, rem_ms(), c_rep)) return fail(IpcErrorCode::IO_ERROR, "perception_unavailable");
            if (c_rep.value("type", "") != "CAD_SEAM_PROPOSALS" || !c_rep["payload"].contains("cad_seam_proposals") || !c_rep["payload"]["cad_seam_proposals"].is_object() || !c_rep["payload"].contains("world_snapshot") || !c_rep["payload"]["world_snapshot"].is_object()) return fail(IpcErrorCode::PREFLIGHT_FAILED, "perception_extract_cad_failed");
            const auto& cp = c_rep["payload"]["cad_seam_proposals"]; std::string rst; PendingCadBatch batch{}; uint64_t tc = 0, acn = 0, ocn = 0; std::array<double, 16> inv_tf{}; double inv_err = 0.0;
            if (!ReqStr(cp, "review_status", rst) || rst != "proposal" || !ReqStr(cp, "proposal_id", batch.proposal_id) || !IsSafeIpcId(batch.proposal_id) || !ReqStr(cp, "assembly_id", batch.assembly_id) || !IsSafeIpcId(batch.assembly_id) || !ReqStr(cp, "workpiece_frame_id", batch.workpiece_frame_id) || batch.workpiece_frame_id != wpf || !ReqStr(cp, "model_id", batch.model_id) || !IsSafeIpcId(batch.model_id) || !ReqStr(cp, "model_version", batch.model_version) || !IsPrintVer(batch.model_version) || !ReqU64(cp, "ts_ns", batch.ts_ns) || batch.ts_ns == 0ULL || !ReqU64(cp, "scene_revision", batch.scene_revision) || batch.scene_revision != pre_scene.scene_revision || !ReqU64(cp, "total_candidates", tc) || !ReqU64(cp, "accessible_count", acn) || !ReqU64(cp, "occluded_count", ocn) || !ReqArr<16>(cp, "T_base_workpiece", batch.t_base_workpiece) || !adapters::VerifyRigidTransformAndInverse(batch.t_base_workpiece, inv_tf, inv_err) || !cp.contains("seams") || !cp["seams"].is_array() || cp["seams"].empty() || cp["seams"].size() > 64u) return fail(IpcErrorCode::PREFLIGHT_FAILED, "invalid_or_untrusted_cad_seam_proposals");
            for (std::size_t i = 0; i < 16u; ++i) if (std::fabs(batch.t_base_workpiece[i] - auth_tf[i]) > 1.0e-3) return fail(IpcErrorCode::PREFLIGHT_FAILED, "cad_proposal_frame_mismatch");
            batch.total_candidates = static_cast<uint32_t>(tc); batch.accessible_count = static_cast<uint32_t>(acn); batch.occluded_count = static_cast<uint32_t>(ocn);
            planning::ValidatedSceneView rep_scene{};
            if (planning::ParseWorldSnapshotForPlanning(c_rep["payload"]["world_snapshot"].dump(-1, ' ', false, nlohmann::json::error_handler_t::replace), rep_scene) != planning::CollisionVerdict::CLEAR || rep_scene.scene_revision != pre_scene.scene_revision) return fail(IpcErrorCode::PREFLIGHT_FAILED, "invalid_reply_world_snapshot");
            nlohmann::json out_seams = nlohmann::json::array();
            for (const auto& js : cp["seams"]) {
                CadSeamEntry se{}; std::string srs; std::vector<std::array<double, 3>> lbase;
                if (!js.is_object() || !ReqStr(js, "review_status", srs) || srs != "proposal" || !ReqStr(js, "seam_id", se.seam_id) || !IsSafeIpcId(se.seam_id) || std::find_if(batch.seams.begin(), batch.seams.end(), [&](const CadSeamEntry& x) { return x.seam_id == se.seam_id; }) != batch.seams.end() || !ReqStr(js, "joint_kind", se.joint_kind) || !ReqFin(js, "length_mm", se.length_mm) || se.length_mm < 2.0 || !ReqFin(js, "spatial_openness_deg", se.openness_deg) || !ReqFin(js, "confidence", se.confidence) || !js.contains("is_accessible") || !js["is_accessible"].is_boolean() || !ReqArr<3>(js, "surface_normal_wp", se.surface_normal_wp) || std::fabs(std::hypot(se.surface_normal_wp[0], std::hypot(se.surface_normal_wp[1], se.surface_normal_wp[2])) - 1.0) > 1.0e-2 || !ReqArrSeq<3>(js, "points_wp_mm", 2u, 128u, se.points_wp_mm) || !ReqArrSeq<3>(js, "localized_base_mm", se.points_wp_mm.size(), se.points_wp_mm.size(), lbase)) return fail(IpcErrorCode::PREFLIGHT_FAILED, "invalid_cad_seam_candidate");
                se.is_accessible = js["is_accessible"].get<bool>(); const auto& tf = batch.t_base_workpiece;
                for (std::size_t i = 0; i < se.points_wp_mm.size(); ++i) {
                    const auto& pw = se.points_wp_mm[i]; const auto& pb = lbase[i];
                    if (std::hypot(pw[0], std::hypot(pw[1], pw[2])) > kMaxCoordMm || std::hypot(pb[0], std::hypot(pb[1], pb[2])) > kMaxCoordMm) return fail(IpcErrorCode::PREFLIGHT_FAILED, "cad_seam_point_out_of_bounds");
                    const double ex = tf[0] * pw[0] + tf[1] * pw[1] + tf[2] * pw[2] + tf[3] - pb[0], ey = tf[4] * pw[0] + tf[5] * pw[1] + tf[6] * pw[2] + tf[7] - pb[1], ez = tf[8] * pw[0] + tf[9] * pw[1] + tf[10] * pw[2] + tf[11] - pb[2];
                    if (!std::isfinite(ex) || !std::isfinite(ey) || !std::isfinite(ez) || std::hypot(ex, std::hypot(ey, ez)) > 1.0e-2) return fail(IpcErrorCode::PREFLIGHT_FAILED, "cad_seam_transform_mismatch");
                }
                out_seams.push_back({{"seam_id", se.seam_id}, {"joint_kind", se.joint_kind}, {"length_mm", se.length_mm}, {"spatial_openness_deg", se.openness_deg}, {"is_accessible", se.is_accessible}, {"confidence", se.confidence}, {"points_wp_mm", se.points_wp_mm}, {"surface_normal_wp", se.surface_normal_wp}});
                batch.seams.push_back(std::move(se));
            }
            if (!log_op("cad_seam_proposals_received", "extract_cad_seams", batch.proposal_id, static_cast<double>(batch.accessible_count))) return fail(IpcErrorCode::LOG_ERROR, "operator_event_log_failed");
            pre_scene.ts_ns = cap_ns; batch.scene = pre_scene; batch.scan_q11 = ac.runner.CurrentAllJointPositions(); pending_cad_ = std::move(batch); has_cad_proposal_ = true; cad_review_status_ = "proposal";
            return ok_env("CAD_SEAM_PROPOSALS_READY", {{"proposal_id", pending_cad_.proposal_id}, {"assembly_id", pending_cad_.assembly_id}, {"workpiece_frame_id", pending_cad_.workpiece_frame_id}, {"review_status", "proposal"}, {"total_candidates", pending_cad_.total_candidates}, {"accessible_count", pending_cad_.accessible_count}, {"occluded_count", pending_cad_.occluded_count}, {"seams", std::move(out_seams)}});
        }
        if (req.type == "REVIEW_CAD_SEAM_PROPOSALS") {
            if (!has_cad_proposal_ || cad_review_status_ != "proposal") return fail(IpcErrorCode::NOT_READY, "no_pending_cad_seam_proposals");
            std::string pid, dec;
            if (!ReqStr(p, "proposal_id", pid) || !IsSafeIpcId(pid) || !ReqStr(p, "decision", dec) || (dec != "accept" && dec != "reject")) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_cad_review_args");
            if (pid != pending_cad_.proposal_id) return fail(IpcErrorCode::PREFLIGHT_STALE, "proposal_id_mismatch");
            if (dec == "reject") {
                if (!log_op("operator_reject", "reject_cad_seams", pid)) return fail(IpcErrorCode::LOG_ERROR, "operator_event_log_failed");
                has_cad_proposal_ = false; pending_cad_ = {}; cad_review_status_ = "rejected";
                return ok_env("CAD_SEAM_PROPOSALS_REVIEWED", {{"proposal_id", pid}, {"decision", "reject"}, {"review_status", "rejected"}, {"accepted_seam_count", 0u}});
            }
            if (MaxDiff11(ac.runner.CurrentAllJointPositions(), pending_cad_.scan_q11) > 1.0e-6) { has_cad_proposal_ = false; pending_cad_ = {}; cad_review_status_ = "none"; return fail(IpcErrorCode::PREFLIGHT_STALE, "post_extract_pose_changed"); }
            std::vector<std::string> sel_ids;
            if (p.contains("selected_seam_ids")) {
                if (!p["selected_seam_ids"].is_array() || p["selected_seam_ids"].size() < 2u || p["selected_seam_ids"].size() > 12u) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_selected_seam_ids");
                for (const auto& v : p["selected_seam_ids"]) { std::string s; if (!v.is_string() || !IsSafeIpcId(s = v.get<std::string>()) || std::find(sel_ids.begin(), sel_ids.end(), s) != sel_ids.end()) return fail(IpcErrorCode::INVALID_PAYLOAD, "bad_or_duplicate_selected_seam_id"); sel_ids.push_back(std::move(s)); }
            }
            robotcore::kinematics::FkTransform t_pw = kId4;
            if (ac.pos->HasExtAxes() && planning::IsLegacy6rStandardDh(ac.runner.Package()) && ac.runner.Package().safety.num_joints == 8) (void)robotcore::kinematics::TransformRobotBasePoseToWorkpiece(ac.pos->Calib().Config(), kId4, pending_cad_.t_base_workpiece, pending_cad_.scan_q11[6], pending_cad_.scan_q11[7], t_pw);
            std::vector<planning::MultiSeamSpec> acc;
            if (!sel_ids.empty()) {
                for (const auto& sid : sel_ids) {
                    const auto it = std::find_if(pending_cad_.seams.begin(), pending_cad_.seams.end(), [&](const CadSeamEntry& e) { return e.seam_id == sid; });
                    if (it == pending_cad_.seams.end() || !it->is_accessible) return fail(IpcErrorCode::PREFLIGHT_FAILED, "selected_seam_missing_or_occluded");
                    acc.push_back({it->seam_id, it->points_wp_mm, it->surface_normal_wp, true});
                }
            } else for (const auto& e : pending_cad_.seams) if (e.is_accessible && (t_pw[8] * e.surface_normal_wp[0] + t_pw[9] * e.surface_normal_wp[1] + t_pw[10] * e.surface_normal_wp[2]) >= -0.05 && acc.size() < 12u) acc.push_back({e.seam_id, e.points_wp_mm, e.surface_normal_wp, true});
            if (acc.size() < 2u) return fail(IpcErrorCode::PREFLIGHT_FAILED, "insufficient_accessible_cad_seams");
            if (!log_op("operator_accept", "accept_cad_seams", pid, static_cast<double>(acc.size()))) return fail(IpcErrorCode::LOG_ERROR, "operator_event_log_failed");
            accepted_cad_prop_id_ = pending_cad_.proposal_id; accepted_assembly_id_ = pending_cad_.assembly_id; accepted_wp_frame_ = pending_cad_.workpiece_frame_id;
            accepted_t_base_wp_ = pending_cad_.t_base_workpiece; accepted_scan_e12_ = {pending_cad_.scan_q11[6], pending_cad_.scan_q11[7]};
            accepted_seams_ = std::move(acc); accepted_scene_ = pending_cad_.scene; has_accepted_scene_ = accepted_scene_.valid; has_accepted_cad_seams_ = true; has_cad_proposal_ = false; pending_cad_ = {}; cad_review_status_ = "accepted";
            return ok_env("CAD_SEAM_PROPOSALS_REVIEWED", {{"proposal_id", pid}, {"decision", "accept"}, {"review_status", "accepted"}, {"accepted_seam_count", accepted_seams_.size()}});
        }
        if (req.type == "PLAN_MULTISEAM_WELD_JOB") {
            if (ctx_.HasAnyPendingGate()) return fail(IpcErrorCode::PREFLIGHT_FAILED, "proposal_pending_operator_review");
            { IpcErrorCode ce = IpcErrorCode::NONE; std::string cd; if (wave7 != nullptr && !wave7->PreflightNonRtcpCellGate(req.type, p, active_model_id, ce, cd)) return fail(ce, cd); }
            if (!ac.pos->HasExtAxes() || ac.runner.Package().safety.num_joints != 8) return fail(IpcErrorCode::PREFLIGHT_FAILED, "external_axes_unavailable");
            if (ac.pos->CalibCorrupt() || ac.pos->ZoneCorrupt()) return fail(IpcErrorCode::IO_ERROR, ac.pos->ZoneCorrupt() ? "corrupt_workspace_zone_registry" : "corrupt_positioner_calib_registry");
            std::string jid, smode_s; planning::MultiSeamPlannerConfig mcfg{}; uint64_t min_br = 220ULL;
            if (!ReqStr(p, "job_id", jid) || !IsSafeIpcId(jid) || !OptSafeStr(p, "sequence_mode", "OPTIMAL_TSP", smode_s) || (smode_s != "OPTIMAL_TSP" && smode_s != "SYMMETRIC_ALTERNATING") || !OptFin(p, "bridge_clearance_mm", 75.0, mcfg.bridge_clearance_mm) || !OptFin(p, "standoff_mm", 28.0, mcfg.standoff_mm) || !OptFin(p, "tilt_weight_mm_per_rad", 60.0, mcfg.tilt_weight_mm_per_rad) || !OptBool(p, "use_dp_per_seam", false, mcfg.use_dp_per_seam) || (p.contains("min_bridge_steps") && (!ReqU64(p, "min_bridge_steps", min_br) || min_br < 20ULL || min_br > 5000ULL))) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_multiseam_plan_args");
            mcfg.sequence_mode = (smode_s == "SYMMETRIC_ALTERNATING") ? planning::MultiSeamSequenceMode::SYMMETRIC_ALTERNATING : planning::MultiSeamSequenceMode::OPTIMAL_TSP; mcfg.min_bridge_steps = static_cast<std::size_t>(min_br);
            if (!p.contains("min_bridge_steps") && ac.weld != nullptr && ac.weld->ProcessController().IsRecipeConfigured()) { const uint64_t cyc = std::max<uint64_t>(1ULL, ac.runner.Package().safety.cycle_ns), pf = (ac.weld->ProcessController().ActiveRecipe().postflow_ns + cyc - 1ULL) / cyc + 4ULL; mcfg.min_bridge_steps = std::max(mcfg.min_bridge_steps, static_cast<std::size_t>(std::min<uint64_t>(5000ULL, pf))); }
            const double def_v = (ac.weld != nullptr && ac.weld->ProcessController().IsRecipeConfigured()) ? ac.weld->ProcessController().ActiveRecipe().travel_speed_mm_s : 35.0;
            double v_mm_s = def_v; if (!OptFin(p, "travel_speed_mm_s", def_v, v_mm_s) || v_mm_s <= 0.0) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_travel_speed_mm_s");
            std::vector<planning::MultiSeamSpec> specs;
            if (p.contains("seams")) {
                if (!p["seams"].is_array() || p["seams"].size() < 2u || p["seams"].size() > 12u) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_seams_array");
                for (const auto& js : p["seams"]) { planning::MultiSeamSpec s{}; if (!js.is_object() || !ReqStr(js, "seam_id", s.seam_id) || !IsSafeIpcId(s.seam_id) || !ReqArrSeq<3>(js, "points_wp_mm", 2u, 128u, s.points_wp_mm) || !ReqArr<3>(js, "surface_normal_wp", s.surface_normal_wp) || !OptBool(js, "reversible", true, s.reversible)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_seam_spec"); specs.push_back(std::move(s)); }
            } else if (has_accepted_cad_seams_) {
                robotcore::kinematics::FkTransform t_pw{}; if (robotcore::kinematics::TransformRobotBasePoseToWorkpiece(ac.pos->Calib().Config(), kId4, accepted_t_base_wp_, accepted_scan_e12_[0], accepted_scan_e12_[1], t_pw) != robotcore::kinematics::PositionerStatus::OK) return fail(IpcErrorCode::PREFLIGHT_FAILED, "cad_to_positioner_transform_failed");
                specs = accepted_seams_;
                for (auto& sp : specs) {
                    for (auto& pt : sp.points_wp_mm) pt = {t_pw[0] * pt[0] + t_pw[1] * pt[1] + t_pw[2] * pt[2] + t_pw[3], t_pw[4] * pt[0] + t_pw[5] * pt[1] + t_pw[6] * pt[2] + t_pw[7], t_pw[8] * pt[0] + t_pw[9] * pt[1] + t_pw[10] * pt[2] + t_pw[11]};
                    const std::array<double, 3> rn{t_pw[0] * sp.surface_normal_wp[0] + t_pw[1] * sp.surface_normal_wp[1] + t_pw[2] * sp.surface_normal_wp[2], t_pw[4] * sp.surface_normal_wp[0] + t_pw[5] * sp.surface_normal_wp[1] + t_pw[6] * sp.surface_normal_wp[2], t_pw[8] * sp.surface_normal_wp[0] + t_pw[9] * sp.surface_normal_wp[1] + t_pw[10] * sp.surface_normal_wp[2]};
                    const double nl = std::hypot(rn[0], std::hypot(rn[1], rn[2])); if (nl > 1.0e-9) sp.surface_normal_wp = {rn[0] / nl, rn[1] / nl, rn[2] / nl};
                }
            } else return fail(IpcErrorCode::NOT_READY, "no_accepted_seams_or_payload_seams");
            const planning::ValidatedSceneView* scene_ptr = nullptr; planning::ValidatedSceneView parsed_scene{};
            if (p.contains("world_snapshot")) {
                const std::string ws_raw = p["world_snapshot"].is_string() ? p["world_snapshot"].get<std::string>() : p["world_snapshot"].dump(-1, ' ', false, nlohmann::json::error_handler_t::replace);
                if (planning::ParseWorldSnapshotForPlanning(ws_raw, parsed_scene) != planning::CollisionVerdict::CLEAR) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_world_snapshot");
                scene_ptr = &parsed_scene;
            } else if (!p.contains("seams") && has_accepted_scene_) scene_ptr = &accepted_scene_;
            ac.pos->ClearRtcpJob();
            if (ac.weld != nullptr && ac.weld->HasImportedWeldJob()) (void)ac.weld->OnPostCommandAccepted("LOAD_JOB", nlohmann::json::object(), 0);
            if (ac.jobs.State() != jobs::JobState::EMPTY) (void)ac.jobs.LoadAndPreflightJob({}, "rtcp_clear");
            const uint64_t now_ns = std::max<uint64_t>(1ULL, (ac.logger != nullptr) ? ac.logger->NowNs() : dataplane::DefaultMonotonicNowNs());
            planning::CollisionCheckConfig col_cfg{}; col_cfg.max_scene_age_ns = 30000000000ULL;
            const auto wv = (ac.weld != nullptr) ? ac.weld->ProcessController().ActiveWeave() : welding::WeaveConfig{};
            planning::MultiSeamPlanOutput ms_out{};
            const auto ms = planning::PlanMultiSeamWeldJob(ac.runner.Package(), ac.jobs.ActiveToolSnapshot(), ac.pos->Calib().Config(), specs, wv, ac.runner.CurrentAllJointPositions(), v_mm_s, jobs::RequiresT1SpeedCap(ac.runner.Mode()), mcfg, ms_out, scene_ptr, now_ns, col_cfg, ac.pos->HasActiveZones() ? &ac.pos->ActiveZones() : nullptr);
            ac.pos->LastZoneReport() = ms_out.zone_report; ac.pos->LastCollision() = ms_out.collision;
            if (ms != jobs::MotionStatus::OK) {
                if (ms_out.zone_report.verdict != robotcore::safety::ZoneVerdict::CLEAR) return fail(IpcErrorCode::PREFLIGHT_FAILED, std::string("zone_violation:") + robotcore::safety::ToString(ms_out.zone_report.verdict));
                if (scene_ptr != nullptr && ms_out.collision.verdict != planning::CollisionVerdict::CLEAR) return fail((ms_out.collision.verdict == planning::CollisionVerdict::SCENE_STALE) ? IpcErrorCode::PREFLIGHT_STALE : IpcErrorCode::PREFLIGHT_FAILED, std::string("collision:") + planning::ToString(ms_out.collision.verdict) + ":" + ms_out.collision.colliding_id);
                return fail(MapMotErr(ms), jobs::ToString(ms));
            }
            ac.pos->ArmWindowedRtcpPlan(jid, std::move(ms_out.trajectory), std::move(ms_out.seam_windows), ms_out.max_gravity_residual_deg, ms_out.max_tcp_speed_mm_s, ms_out.total_air_travel_mm, true, false, scene_ptr);
            if (!log_op("multiseam_weld_planned", "plan_multiseam_weld", jid, ac.pos->MultiSeamAirMm())) { ac.pos->ClearRtcpJob(); return fail(IpcErrorCode::LOG_ERROR, "operator_event_log_failed"); }
            if (ctx_.Scan()) ctx_.Scan()->ClearAcceptedScanJob(ts_ms);
            nlohmann::json warr = nlohmann::json::array(), sids = nlohmann::json::array();
            for (const auto& w : ac.pos->MultiSeamWindows()) { sids.push_back(w.seam_id); warr.push_back({{"seam_id", w.seam_id}, {"start_step", w.start_step}, {"end_step", w.end_step}, {"reversed", w.reversed}}); }
            return ok_env("MULTISEAM_WELD_JOB_PLANNED", {{"job_id", jid}, {"total_steps", ac.pos->ActivePlan().trajectory.q_steps.size()}, {"ordered_seam_ids", std::move(sids)}, {"seam_windows", std::move(warr)}, {"total_air_travel_mm", ac.pos->MultiSeamAirMm()}, {"max_gravity_residual_deg", ac.pos->ActivePlan().max_gravity_residual_deg}, {"max_tcp_speed_mm_s", ac.pos->ActivePlan().max_tcp_speed_mm_s}, {"collision_verdict", planning::ToString(ac.pos->LastCollision().verdict)}, {"zone_verdict", robotcore::safety::ToString(ac.pos->LastZoneReport().verdict)}});
        }
        if (!ac.pos->HasExtAxes() || ac.runner.Package().safety.num_joints != 8) return fail(IpcErrorCode::PREFLIGHT_FAILED, "external_axes_unavailable");
        if (ac.pos->CalibCorrupt() || ac.pos->ZoneCorrupt()) return fail(IpcErrorCode::IO_ERROR, ac.pos->ZoneCorrupt() ? "corrupt_workspace_zone_registry" : "corrupt_positioner_calib_registry");
        { IpcErrorCode ce = IpcErrorCode::NONE; std::string cd; if (wave7 != nullptr && !wave7->PreflightNonRtcpCellGate("JOG_JOINT", p, active_model_id, ce, cd)) return fail(ce, cd); }
        std::string jmode_s; planning::CoordinatedRtcpJogRequest jreq{};
        if (!OptSafeStr(p, "mode", "LOCKED_TCP_POSITIONER", jmode_s) || (jmode_s != "LOCKED_TCP_POSITIONER" && jmode_s != "WORKPIECE_TWIST") || !OptFin(p, "delta_e1_rad", 0.0, jreq.delta_e1_rad) || !OptFin(p, "delta_e2_rad", 0.0, jreq.delta_e2_rad) || !OptFin(p, "duration_s", 0.35, jreq.duration_s) || !OptFin(p, "speed_scale", 0.20, jreq.speed_scale) || (p.contains("twist_wp_mm_rad_s") && !ReqArr<6>(p, "twist_wp_mm_rad_s", jreq.twist_wp_mm_rad_s)) || (p.contains("seam_normal_wp") && !ReqArr<3>(p, "seam_normal_wp", jreq.seam_normal_wp))) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_coordinated_jog_args");
        jreq.mode = (jmode_s == "WORKPIECE_TWIST") ? planning::CoordinatedRtcpJogMode::WORKPIECE_TWIST : planning::CoordinatedRtcpJogMode::LOCKED_TCP_POSITIONER;
        planning::CoordinatedRtcpJogOutput jout{};
        const auto ms = planning::PlanQpCoordinatedRtcpJogStep(ac.runner.Package(), ac.jobs.ActiveToolSnapshot(), ac.pos->Calib().Config(), ac.runner.CurrentAllJointPositions(), true, jreq, jout, ac.pos->HasActiveZones() ? &ac.pos->ActiveZones() : nullptr);
        ac.pos->LastZoneReport() = jout.zone_report;
        if (ms != jobs::MotionStatus::OK) { if (jout.zone_report.verdict != robotcore::safety::ZoneVerdict::CLEAR) return fail(IpcErrorCode::PREFLIGHT_FAILED, "zone_violation"); return fail(MapMotErr(ms), jobs::ToString(ms)); }
        ac.pos->ClearRtcpJob();
        if (ac.weld != nullptr && ac.weld->HasImportedWeldJob()) (void)ac.weld->OnPostCommandAccepted("LOAD_JOB", nlohmann::json::object(), 0);
        if (ac.jobs.State() != jobs::JobState::EMPTY) (void)ac.jobs.LoadAndPreflightJob({}, "rtcp_clear");
        has_accepted_cad_seams_ = has_accepted_scene_ = false; accepted_seams_.clear(); accepted_scene_ = {}; if (ctx_.Scan()) ctx_.Scan()->ClearAcceptedScanJob(ts_ms);
        if (!log_op("rtcp_coordinated_jog_started", "jog_rtcp_coordinated", jmode_s, jout.max_locked_tcp_pos_err_mm)) return fail(IpcErrorCode::LOG_ERROR, "operator_event_log_failed");
        if (const auto rs = ac.runner.StartMultiAxisDiscreteTrajectory(jout.trajectory, cid); rs != jobs::MotionStatus::OK) return fail(MapMotErr(rs), jobs::ToString(rs));
        last_jog_locked_err_mm_ = jout.max_locked_tcp_pos_err_mm; last_jog_max_tcp_mm_s_ = jout.max_base_tcp_speed_mm_s;
        return ok_env("RTCP_COORDINATED_JOG_STARTED", {{"mode", jmode_s}, {"total_steps", jout.trajectory.q_steps.size()}, {"target_q_rad", jout.target_q11}, {"max_base_tcp_speed_mm_s", jout.max_base_tcp_speed_mm_s}, {"max_wp_tcp_speed_mm_s", jout.max_wp_tcp_speed_mm_s}, {"max_locked_tcp_pos_err_mm", jout.max_locked_tcp_pos_err_mm}});
    } catch (...) { out_err = IpcErrorCode::INVALID_PAYLOAD; out_resp = {"ipc/1.0", "ERROR", req.correlation_id, ts_ms, {{"ok", false}, {"error_code", "INVALID_PAYLOAD"}, {"detail", "multiseam_cad_zone_coordinator_exception"}}}; return true; }
}
}  // namespace robotcontroller::ipc

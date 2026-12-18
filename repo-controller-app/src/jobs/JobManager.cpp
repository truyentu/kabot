#include "robotcontroller/jobs/JobManager.hpp"
#include "robotcontroller/planning/NdofCellSupport.hpp"
#include "robotcontroller/planning/TeachingArtifactHasher.hpp"
#include <nlohmann/json.hpp>
#include <robotcore/safety/SafetyShield.hpp>
#include <algorithm>
#include <cmath>
#include <fstream>

namespace robotcontroller::jobs {
namespace {
constexpr double kPoseMatchTol = 1e-6;
constexpr double kTcpMatchTol = 1e-9;

bool IsValidId(const std::string& id) noexcept {
    if (id.empty() || id.size() > 128u) return false;
    for (unsigned char c : id) {
        if (!((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
              (c >= '0' && c <= '9') || c == '_' || c == '-')) return false;
    }
    return true;
}
double MaxDiff6(const std::array<double, 6>& a, const std::array<double, 6>& b) noexcept {
    double m = 0.0;
    for (std::size_t i = 0; i < 6; ++i) m = std::max(m, std::fabs(a[i] - b[i]));
    return m;
}
bool SameTcpParams(const std::array<double, 3>& a_xyz, const std::array<double, 3>& a_rpy,
                   const std::array<double, 3>& b_xyz, const std::array<double, 3>& b_rpy) noexcept {
    for (std::size_t i = 0; i < 3; ++i) {
        if (!std::isfinite(a_xyz[i]) || !std::isfinite(a_rpy[i]) ||
            std::fabs(a_xyz[i] - b_xyz[i]) > kTcpMatchTol || std::fabs(a_rpy[i] - b_rpy[i]) > kTcpMatchTol) return false;
    }
    return true;
}
bool MatchesRunnerTcp(const ToolFrameSnapshot& t, const robotcore::safety::SafetyConfig& sc) noexcept {
    return SameTcpParams(t.tcp_xyz_mm, t.tcp_rpy_rad, sc.tcp_xyz_mm, sc.tcp_rpy_rad);
}
bool SameToolSnapshot(const ToolFrameSnapshot& a, const ToolFrameSnapshot& b) noexcept {
    return a.tcp_id == b.tcp_id && a.frame_id == b.frame_id &&
           SameTcpParams(a.tcp_xyz_mm, a.tcp_rpy_rad, b.tcp_xyz_mm, b.tcp_rpy_rad);
}
std::array<double, 4> RotToUnitQuatWxyz(const robotcore::kinematics::FkTransform& tf) noexcept {
    const double r00 = tf[0], r01 = tf[1], r02 = tf[2], r10 = tf[4], r11 = tf[5], r12 = tf[6];
    const double r20 = tf[8], r21 = tf[9], r22 = tf[10], tr = r00 + r11 + r22;
    double qw = 1.0, qx = 0.0, qy = 0.0, qz = 0.0;
    if (tr > 0.0) {
        const double s = 0.5 / std::sqrt(tr + 1.0);
        qw = 0.25 / s; qx = (r21 - r12) * s; qy = (r02 - r20) * s; qz = (r10 - r01) * s;
    } else if (r00 > r11 && r00 > r22) {
        const double s = 2.0 * std::sqrt(1.0 + r00 - r11 - r22);
        qw = (r21 - r12) / s; qx = 0.25 * s; qy = (r01 + r10) / s; qz = (r02 + r20) / s;
    } else if (r11 > r22) {
        const double s = 2.0 * std::sqrt(1.0 + r11 - r00 - r22);
        qw = (r02 - r20) / s; qx = (r01 + r10) / s; qy = 0.25 * s; qz = (r12 + r21) / s;
    } else {
        const double s = 2.0 * std::sqrt(1.0 + r22 - r00 - r11);
        qw = (r10 - r01) / s; qx = (r02 + r20) / s; qy = (r12 + r21) / s; qz = 0.25 * s;
    }
    const double n = std::sqrt(qw * qw + qx * qx + qy * qy + qz * qz);
    return (n > 1e-12) ? std::array<double, 4>{qw / n, qx / n, qy / n, qz / n} : std::array<double, 4>{1, 0, 0, 0};
}
bool ReqStr(const nlohmann::json& j, const char* k, std::string& out) {
    const auto it = j.find(k);
    if (it == j.end() || !it->is_string()) return false;
    out = it->get<std::string>();
    return true;
}
bool ReqFinite(const nlohmann::json& j, const char* k, double& out) {
    const auto it = j.find(k);
    if (it == j.end() || !it->is_number()) return false;
    const double v = it->get<double>();
    if (!std::isfinite(v)) return false;
    out = v;
    return true;
}
template <std::size_t N>
bool ReqFiniteArr(const nlohmann::json& j, const char* k, std::array<double, N>& out) {
    const auto it = j.find(k);
    if (it == j.end() || !it->is_array() || it->size() != N) return false;
    for (std::size_t i = 0; i < N; ++i) {
        if (!(*it)[i].is_number()) return false;
        const double v = (*it)[i].get<double>();
        if (!std::isfinite(v)) return false;
        out[i] = v;
    }
    return true;
}
bool VerifyStaticPoseThroughShield(const robotcore::safety::SafetyShield& shield, const std::array<double, 6>& q_rad) noexcept {
    robotcore::safety::SafetyInput in{};
    in.estop_active = false;
    in.timestamp_ns = in.last_feedback_ns = in.command_ts_ns = 1000000ULL;
    for (std::size_t i = 0; i < 6; ++i) in.current_q[i] = in.target_q[i] = q_rad[i];
    return shield.Verify(in).verdict == robotcore::safety::Verdict::ACCEPT;
}
JobStatus LogJobEvent(dataplane::SessionEventLogger* logger, const char* ev_name, const std::string& job_id,
                      const char* action, const std::string& corr_id) {
    if (logger == nullptr || !logger->IsOpen()) return JobStatus::OK;
    const dataplane::OperatorEvent ev{0, ev_name, "", job_id, action, "", corr_id, -1, 0.0};
    return (logger->LogOperatorEvent(ev) == dataplane::LogStatus::OK) ? JobStatus::OK : JobStatus::LOG_ERROR;
}
bool IsActiveJobState(JobState s) noexcept {
    return s == JobState::RUNNING || s == JobState::PAUSING || s == JobState::PAUSED || s == JobState::STOPPING;
}
nlohmann::json QuantizeJoint6E7(const std::array<double, 6>& q) {
    nlohmann::json arr = nlohmann::json::array();
    for (double v : q) arr.push_back(static_cast<int64_t>(std::llround(v * 10000000.0)));
    return arr;
}
bool HashCanonicalObj(const nlohmann::json& obj, std::string& out_sha) noexcept {
    try {
        std::string canon;
        return planning::CanonicalizeTeachingJsonStrict(
                   obj.dump(-1, ' ', false, nlohmann::json::error_handler_t::strict), canon, &out_sha) ==
                   planning::TeachingHashStatus::OK &&
               out_sha.size() == 64u;
    } catch (...) {
        return false;
    }
}
}  // namespace

const char* ToString(JobState s) noexcept {
    static const char* const k[] = {"EMPTY", "PREFLIGHT_OK", "RUNNING", "PAUSING", "PAUSED", "STOPPING", "COMPLETED", "ABORTED", "FAULTED"};
    return static_cast<unsigned>(s) < 9u ? k[static_cast<unsigned>(s)] : "UNKNOWN";
}
const char* ToString(JobStatus s) noexcept {
    static const char* const k[] = {"OK", "NOT_READY", "BUSY", "INVALID_ARGUMENT", "IO_ERROR", "PARSE_ERROR",
        "UNSUPPORTED_VERSION", "UNSUPPORTED_FRAME", "ROBOT_MISMATCH", "TOOL_MISMATCH",
        "MODE_FORBIDDEN", "PREFLIGHT_FAILED", "PREFLIGHT_STALE", "FAULT_LATCHED", "LOG_ERROR"};
    return static_cast<unsigned>(s) < 15u ? k[static_cast<unsigned>(s)] : "UNKNOWN";
}
JobManager::JobManager(MotionSimRunner& runner) : runner_(runner) {}
void JobManager::ResetLoadedJob() noexcept {
    loaded_job_ = {}; resolved_targets_.clear(); segment_plans_.clear(); cont_segments_.clear(); active_corr_id_.clear();
    seg_idx_ = 0; paused_cont_step_ = 0; using_cont_segments_ = false; committed_dry_run_only_ = false; state_ = JobState::EMPTY;
}
JobStatus JobManager::CheckIdleReady(bool need_tool) const noexcept {
    if (!runner_.IsConfigured() || (need_tool && !tool_synced_)) return JobStatus::NOT_READY;
    if (runner_.State() == RunnerState::FAULT_LATCHED) return JobStatus::FAULT_LATCHED;
    return (runner_.State() != RunnerState::IDLE || IsActiveJobState(state_)) ? JobStatus::BUSY : JobStatus::OK;
}
bool JobManager::LatchIfFaulted() noexcept {
    if (runner_.State() != RunnerState::FAULT_LATCHED && state_ != JobState::FAULTED) return false;
    state_ = JobState::FAULTED;
    return true;
}
bool JobManager::MatchesLoadedProvenance() const noexcept {
    return runner_.Mode() == preflight_mode_ && runner_.Package().kinematics.name == loaded_job_.robot_name &&
           synced_robot_name_ == loaded_job_.robot_name && active_tool_.tcp_id == loaded_job_.tcp_id &&
           MatchesRunnerTcp(active_tool_, runner_.Package().safety);
}
void JobManager::ClearRecordedWaypoints() noexcept {
    teach_waypoints_.clear(); teach_robot_name_.clear(); teach_tool_ = {};
}
JobStatus JobManager::SetActiveToolSnapshot(const ToolFrameSnapshot& tool) {
    if (const auto s = CheckIdleReady(false); s != JobStatus::OK) return s;
    if (!IsValidId(tool.tcp_id)) return JobStatus::INVALID_ARGUMENT;
    if (tool.frame_id != "base") return JobStatus::UNSUPPORTED_FRAME;
    if (!MatchesRunnerTcp(tool, runner_.Package().safety)) return JobStatus::TOOL_MISMATCH;
    if (!teach_waypoints_.empty() &&
        (runner_.Package().kinematics.name != teach_robot_name_ || !SameToolSnapshot(tool, teach_tool_))) return JobStatus::BUSY;
    active_tool_ = tool;
    synced_robot_name_ = runner_.Package().kinematics.name;
    tool_synced_ = true;
    if (state_ == JobState::PREFLIGHT_OK) ResetLoadedJob();
    return JobStatus::OK;
}
JobStatus JobManager::RecordCurrentWaypoint(WaypointKind kind, double speed_scale, const std::string& correlation_id) {
    if (!runner_.IsConfigured() || !tool_synced_) return JobStatus::NOT_READY;
    if (runner_.State() == RunnerState::FAULT_LATCHED) return JobStatus::FAULT_LATCHED;
    if (!AllowsManualTeachOrJog(runner_.Mode())) return JobStatus::MODE_FORBIDDEN;
    if (runner_.State() != RunnerState::IDLE || IsActiveJobState(state_)) return JobStatus::BUSY;
    if (runner_.Package().kinematics.name != synced_robot_name_) return JobStatus::ROBOT_MISMATCH;
    if (!MatchesRunnerTcp(active_tool_, runner_.Package().safety)) return JobStatus::TOOL_MISMATCH;
    if (!teach_waypoints_.empty() &&
        (synced_robot_name_ != teach_robot_name_ || !SameToolSnapshot(active_tool_, teach_tool_))) return JobStatus::TOOL_MISMATCH;
    if (!std::isfinite(speed_scale) || speed_scale <= 0.0 || speed_scale > 1.0 ||
        teach_waypoints_.size() >= kMaxWaypoints) return JobStatus::INVALID_ARGUMENT;
    WaypointSpec wp{kind, {}, {}, {1.0, 0.0, 0.0, 0.0}, speed_scale};
    const auto q_cur = runner_.CurrentJointPositions();
    if (kind == WaypointKind::JOINT) {
        wp.joint_q_rad = q_cur;
    } else if (kind == WaypointKind::CARTESIAN) {
        robotcore::kinematics::FkTransform fk{}, check_tf{};
        if (!planning::ComputePackageFk6(
                runner_.Package(), q_cur, active_tool_.tcp_xyz_mm, active_tool_.tcp_rpy_rad, fk)) return JobStatus::PREFLIGHT_FAILED;
        wp.pos_mm = {fk[3], fk[7], fk[11]};
        wp.quat_wxyz = RotToUnitQuatWxyz(fk);
        if (!robotcore::kinematics::PoseToFkTransform(
                wp.pos_mm[0], wp.pos_mm[1], wp.pos_mm[2],
                wp.quat_wxyz[0], wp.quat_wxyz[1], wp.quat_wxyz[2], wp.quat_wxyz[3], check_tf)) return JobStatus::PREFLIGHT_FAILED;
    } else {
        return JobStatus::INVALID_ARGUMENT;
    }
    if (LogJobEvent(runner_.Logger(), "waypoint_recorded", "", "record_wp", correlation_id) != JobStatus::OK) return JobStatus::LOG_ERROR;
    if (teach_waypoints_.empty()) { teach_robot_name_ = synced_robot_name_; teach_tool_ = active_tool_; }
    teach_waypoints_.push_back(wp);
    return JobStatus::OK;
}
JobStatus JobManager::SaveRecordedTeachJob(const std::string& job_id, const std::filesystem::path& path) const {
    if (!runner_.IsConfigured() || !tool_synced_ || teach_waypoints_.empty()) return JobStatus::NOT_READY;
    if (runner_.Package().kinematics.name != synced_robot_name_ || synced_robot_name_ != teach_robot_name_) return JobStatus::ROBOT_MISMATCH;
    if (!MatchesRunnerTcp(active_tool_, runner_.Package().safety) || !SameToolSnapshot(active_tool_, teach_tool_)) return JobStatus::TOOL_MISMATCH;
    return SaveJobToFile({job_id, teach_robot_name_, teach_tool_.tcp_id, teach_tool_.frame_id, teach_waypoints_}, path);
}
JobStatus JobManager::SaveJobToFile(const WaypointJob& job, const std::filesystem::path& path) {
    if (path.empty() || !path.has_filename() || !IsValidId(job.job_id) || job.robot_name.empty() ||
        !IsValidId(job.tcp_id) || job.waypoints.empty() || job.waypoints.size() > kMaxWaypoints) return JobStatus::INVALID_ARGUMENT;
    if (job.frame_id != "base") return JobStatus::UNSUPPORTED_FRAME;
    nlohmann::json wps = nlohmann::json::array();
    for (const auto& wp : job.waypoints) {
        if (!std::isfinite(wp.speed_scale) || wp.speed_scale <= 0.0 || wp.speed_scale > 1.0) return JobStatus::INVALID_ARGUMENT;
        if (wp.kind == WaypointKind::JOINT) {
            for (double q : wp.joint_q_rad) if (!std::isfinite(q)) return JobStatus::INVALID_ARGUMENT;
            wps.push_back({{"kind", "JOINT"}, {"q_rad", wp.joint_q_rad}, {"speed_scale", wp.speed_scale}});
        } else if (wp.kind == WaypointKind::CARTESIAN) {
            robotcore::kinematics::FkTransform dummy{};
            if (!robotcore::kinematics::PoseToFkTransform(
                    wp.pos_mm[0], wp.pos_mm[1], wp.pos_mm[2],
                    wp.quat_wxyz[0], wp.quat_wxyz[1], wp.quat_wxyz[2], wp.quat_wxyz[3], dummy)) return JobStatus::INVALID_ARGUMENT;
            wps.push_back({{"kind", "CARTESIAN"}, {"pos_mm", wp.pos_mm}, {"quat_wxyz", wp.quat_wxyz}, {"speed_scale", wp.speed_scale}});
        } else {
            return JobStatus::INVALID_ARGUMENT;
        }
    }
    const nlohmann::json doc{
        {"schema_version", "waypoint-job/0.1"}, {"job_id", job.job_id}, {"robot_name", job.robot_name},
        {"tcp_id", job.tcp_id}, {"frame_id", job.frame_id},
        {"units", {{"length", "mm"}, {"angle", "rad"}}}, {"waypoints", std::move(wps)}};
    const std::string dumped = doc.dump(2, ' ', false, nlohmann::json::error_handler_t::replace);
    std::error_code ec;
    if (const auto parent = path.parent_path(); !parent.empty()) {
        std::filesystem::create_directories(parent, ec);
        if (ec || !std::filesystem::is_directory(parent, ec)) return JobStatus::IO_ERROR;
    }
    auto tmp_path = path; tmp_path += ".tmp";
    if (const bool ex = std::filesystem::exists(path, ec); ec || ex) return JobStatus::IO_ERROR;
    if (const bool ex = std::filesystem::exists(tmp_path, ec); ec || ex) return JobStatus::IO_ERROR;
    {
        std::ofstream out(tmp_path, std::ios::binary | std::ios::trunc);
        if (!out.is_open()) return JobStatus::IO_ERROR;
        out << dumped << '\n'; out.flush();
        if (!out.good()) return JobStatus::IO_ERROR;
    }
    std::filesystem::rename(tmp_path, path, ec);
    return ec ? JobStatus::IO_ERROR : JobStatus::OK;
}
JobStatus JobManager::ReadJobFromFile(const std::filesystem::path& path, WaypointJob& out) {
    std::ifstream in(path, std::ios::binary);
    if (!in.is_open()) return JobStatus::IO_ERROR;
    const auto j = nlohmann::json::parse(in, nullptr, false);
    if (in.bad()) return JobStatus::IO_ERROR;
    if (j.is_discarded() || !j.is_object()) return JobStatus::PARSE_ERROR;
    std::string schema_ver;
    if (!ReqStr(j, "schema_version", schema_ver)) return JobStatus::PARSE_ERROR;
    if (schema_ver != "waypoint-job/0.1") return JobStatus::UNSUPPORTED_VERSION;
    WaypointJob parsed{};
    if (!ReqStr(j, "job_id", parsed.job_id) || !IsValidId(parsed.job_id) ||
        !ReqStr(j, "robot_name", parsed.robot_name) || parsed.robot_name.empty() ||
        !ReqStr(j, "tcp_id", parsed.tcp_id) || !IsValidId(parsed.tcp_id) ||
        !ReqStr(j, "frame_id", parsed.frame_id)) return JobStatus::PARSE_ERROR;
    if (parsed.frame_id != "base") return JobStatus::UNSUPPORTED_FRAME;
    const auto u_it = j.find("units");
    std::string len_u, ang_u;
    if (u_it == j.end() || !u_it->is_object() || !ReqStr(*u_it, "length", len_u) ||
        !ReqStr(*u_it, "angle", ang_u) || len_u != "mm" || ang_u != "rad") return JobStatus::PARSE_ERROR;
    const auto wp_it = j.find("waypoints");
    if (wp_it == j.end() || !wp_it->is_array() || wp_it->empty() || wp_it->size() > kMaxWaypoints) return JobStatus::PARSE_ERROR;
    for (const auto& item : *wp_it) {
        if (!item.is_object()) return JobStatus::PARSE_ERROR;
        std::string kind_str;
        WaypointSpec wp{};
        if (!ReqStr(item, "kind", kind_str) || !ReqFinite(item, "speed_scale", wp.speed_scale) ||
            wp.speed_scale <= 0.0 || wp.speed_scale > 1.0) return JobStatus::PARSE_ERROR;
        if (kind_str == "JOINT") {
            wp.kind = WaypointKind::JOINT;
            if (!ReqFiniteArr(item, "q_rad", wp.joint_q_rad)) return JobStatus::PARSE_ERROR;
        } else if (kind_str == "CARTESIAN") {
            wp.kind = WaypointKind::CARTESIAN;
            robotcore::kinematics::FkTransform dummy{};
            if (!ReqFiniteArr(item, "pos_mm", wp.pos_mm) || !ReqFiniteArr(item, "quat_wxyz", wp.quat_wxyz) ||
                !robotcore::kinematics::PoseToFkTransform(
                    wp.pos_mm[0], wp.pos_mm[1], wp.pos_mm[2],
                    wp.quat_wxyz[0], wp.quat_wxyz[1], wp.quat_wxyz[2], wp.quat_wxyz[3], dummy)) return JobStatus::PARSE_ERROR;
        } else {
            return JobStatus::PARSE_ERROR;
        }
        parsed.waypoints.push_back(wp);
    }
    out = std::move(parsed);
    return JobStatus::OK;
}
JobStatus JobManager::CapturePreflightSnapshot(PreflightSnapshot& out) const noexcept {
    try {
        if (const auto s = CheckIdleReady(true); s != JobStatus::OK) return s;
        out = {&runner_.Package(), active_tool_, synced_robot_name_, runner_.Mode(), runner_.T1Limits(), runner_.AutoLimits(), runner_.CurrentJointPositions()};
        return JobStatus::OK;
    } catch (...) { return JobStatus::IO_ERROR; }
}
JobStatus JobManager::PrepareJob(const WaypointJob& job, const PreflightSnapshot& snap,
                                 const std::vector<bool>* opt_weld_mask, PreparedJobArtifact& out) {
    out = {};
    if (snap.package == nullptr) return JobStatus::NOT_READY;
    if (!AllowsProgramPreflight(snap.mode)) return JobStatus::MODE_FORBIDDEN;
    if (!IsValidId(job.job_id) || job.waypoints.empty() || job.waypoints.size() > kMaxWaypoints) return JobStatus::INVALID_ARGUMENT;
    if (job.frame_id != "base") return JobStatus::UNSUPPORTED_FRAME;
    if (job.robot_name != snap.package->kinematics.name || snap.synced_robot_name != snap.package->kinematics.name) {
        return JobStatus::ROBOT_MISMATCH;
    }
    if (job.tcp_id != snap.active_tool.tcp_id || !MatchesRunnerTcp(snap.active_tool, snap.package->safety)) {
        return JobStatus::TOOL_MISMATCH;
    }
    const auto& lim = RequiresT1SpeedCap(snap.mode) ? snap.t1_limits : snap.auto_limits;
    const robotcore::safety::SafetyShield shield(snap.package->safety, planning::BuildPackageSafetyModel(*snap.package));
    if (!VerifyStaticPoseThroughShield(shield, snap.start_q_rad)) return JobStatus::PREFLIGHT_FAILED;
    std::vector<std::array<double, 6>> targets;
    std::vector<robotcore::trajectory::JointPtp6Plan> plans;
    targets.reserve(job.waypoints.size()); plans.reserve(job.waypoints.size());
    auto q_prev = snap.start_q_rad;
    for (const auto& wp : job.waypoints) {
        if (!std::isfinite(wp.speed_scale) || wp.speed_scale <= 0.0 || wp.speed_scale > 1.0) return JobStatus::INVALID_ARGUMENT;
        if (RequiresT1SpeedCap(snap.mode) && wp.speed_scale > MotionSimRunner::kManualT1MaxScale) return JobStatus::MODE_FORBIDDEN;
        std::array<double, 6> q_goal{};
        if (wp.kind == WaypointKind::JOINT) {
            for (double q : wp.joint_q_rad) if (!std::isfinite(q)) return JobStatus::INVALID_ARGUMENT;
            q_goal = wp.joint_q_rad;
        } else if (wp.kind == WaypointKind::CARTESIAN) {
            robotcore::kinematics::FkTransform tf{};
            if (!robotcore::kinematics::PoseToFkTransform(
                    wp.pos_mm[0], wp.pos_mm[1], wp.pos_mm[2],
                    wp.quat_wxyz[0], wp.quat_wxyz[1], wp.quat_wxyz[2], wp.quat_wxyz[3], tf) ||
                !planning::SolvePackageNearestIk6(
                    *snap.package, tf, snap.active_tool.tcp_xyz_mm, snap.active_tool.tcp_rpy_rad, q_prev, q_goal)) {
                return JobStatus::PREFLIGHT_FAILED;
            }
        } else {
            return JobStatus::INVALID_ARGUMENT;
        }
        robotcore::trajectory::JointPtp6Plan plan{};
        if (!VerifyStaticPoseThroughShield(shield, q_goal) ||
            robotcore::trajectory::PlanJointPtp6(lim, {q_prev, q_goal, std::min(0.99, wp.speed_scale)}, plan) !=
                robotcore::trajectory::Ptp6PlanStatus::OK) return JobStatus::PREFLIGHT_FAILED;
        for (int s = 1; s < 16; ++s) {
            robotcore::trajectory::JointPtp6Sample mid{};
            if (robotcore::trajectory::SampleJointPtp6(plan, (plan.total_duration * s) / 16.0, mid) !=
                    robotcore::trajectory::SampleStatus::OK || !VerifyStaticPoseThroughShield(shield, mid.q)) {
                return JobStatus::PREFLIGHT_FAILED;
            }
        }
        targets.push_back(q_goal); plans.push_back(plan); q_prev = q_goal;
    }
    nlohmann::json targets_e7 = nlohmann::json::array(), weld_arr = nlohmann::json::array(), segs_json = nlohmann::json::array();
    for (std::size_t k = 0; k < targets.size(); ++k) {
        targets_e7.push_back(QuantizeJoint6E7(targets[k]));
        const bool w_on = (k > 0u && opt_weld_mask != nullptr && (k - 1u) < opt_weld_mask->size()) && (*opt_weld_mask)[k - 1u];
        weld_arr.push_back(w_on);
        const int64_t sc_e6 = static_cast<int64_t>(std::llround(std::min(0.99, job.waypoints[k].speed_scale) * 1000000.0));
        segs_json.push_back({{"index", k}, {"speed_scale_e6", sc_e6}, {"weld_active", w_on}});
    }
    std::string sp_sha, rjp_sha, sm_sha, mp_sha;
    if (!HashCanonicalObj({{"domain", "robotcontroller.start-pose/1"}, {"q_rad_e7", QuantizeJoint6E7(snap.start_q_rad)},
                           {"robot_name", job.robot_name}, {"tcp_id", job.tcp_id}}, sp_sha) ||
        !HashCanonicalObj({{"domain", "robotcontroller.resolved-joint-path/1"}, {"robot_name", job.robot_name},
                           {"start_q_e7", QuantizeJoint6E7(snap.start_q_rad)}, {"targets_q_e7", std::move(targets_e7)},
                           {"tcp_id", job.tcp_id}}, rjp_sha) ||
        !HashCanonicalObj({{"domain", "robotcontroller.segment-map/1"}, {"segment_count", targets.size()},
                           {"weld_active", std::move(weld_arr)}}, sm_sha) ||
        !HashCanonicalObj({{"domain", "robotcontroller.motion-plan/1"}, {"interpolation", "JOINT_PTP6"},
                           {"operation_mode", ToString(snap.mode)}, {"resolved_joint_path_digest", rjp_sha},
                           {"robot_name", job.robot_name}, {"segment_map_digest", sm_sha}, {"segments", std::move(segs_json)},
                           {"start_pose_digest", sp_sha}, {"tcp_id", job.tcp_id}}, mp_sha)) {
        return JobStatus::PREFLIGHT_FAILED;
    }
    out = {job, std::move(targets), std::move(plans), snap.active_tool, snap.mode, snap.start_q_rad,
           std::move(rjp_sha), std::move(mp_sha), std::move(sp_sha), std::move(sm_sha)};
    return JobStatus::OK;
}
JobStatus JobManager::CommitPreparedJob(PreparedJobArtifact&& prepared, bool dry_run_only, const std::string& correlation_id) {
    if (const auto s = CheckIdleReady(true); s != JobStatus::OK) return s;
    if (!AllowsProgramPreflight(runner_.Mode()) || runner_.Mode() != prepared.preflight_mode) return JobStatus::MODE_FORBIDDEN;
    if (prepared.job.robot_name != runner_.Package().kinematics.name || synced_robot_name_ != runner_.Package().kinematics.name) {
        return JobStatus::ROBOT_MISMATCH;
    }
    if (prepared.job.tcp_id != active_tool_.tcp_id || !SameToolSnapshot(active_tool_, prepared.tool) ||
        !MatchesRunnerTcp(active_tool_, runner_.Package().safety)) return JobStatus::TOOL_MISMATCH;
    if (prepared.segment_plans.empty() || prepared.resolved_targets.size() != prepared.segment_plans.size()) return JobStatus::INVALID_ARGUMENT;
    if (MaxDiff6(runner_.CurrentJointPositions(), prepared.start_q_rad) > kPoseMatchTol) return JobStatus::PREFLIGHT_STALE;
    const JobStatus log_st = LogJobEvent(runner_.Logger(), "job_state_change", prepared.job.job_id, "preflight_ok", correlation_id);
    if (!dry_run_only && log_st != JobStatus::OK) return JobStatus::LOG_ERROR;
    loaded_job_ = std::move(prepared.job);
    resolved_targets_ = std::move(prepared.resolved_targets);
    segment_plans_ = std::move(prepared.segment_plans);
    cont_segments_.clear();
    preflight_start_q_ = prepared.start_q_rad;
    preflight_mode_ = prepared.preflight_mode;
    active_corr_id_ = correlation_id;
    seg_idx_ = 0; paused_cont_step_ = 0; using_cont_segments_ = false;
    committed_dry_run_only_ = dry_run_only;
    state_ = JobState::PREFLIGHT_OK;
    return (log_st == JobStatus::OK) ? JobStatus::OK : JobStatus::LOG_ERROR;
}
JobStatus JobManager::LoadAndPreflightJobFromFile(const std::filesystem::path& path, const std::string& correlation_id) {
    if (const auto s = CheckIdleReady(true); s != JobStatus::OK) return s;
    WaypointJob job{};
    const JobStatus rd = ReadJobFromFile(path, job);
    if (rd != JobStatus::OK) return rd;
    return LoadAndPreflightJob(job, correlation_id);
}
JobStatus JobManager::LoadAndPreflightJob(const WaypointJob& job, const std::string& correlation_id) {
    if (job.job_id.empty() && job.robot_name.empty() && job.waypoints.empty()) {
        if (const auto s = CheckIdleReady(true); s != JobStatus::OK) return s;
        ClearLoadedJob();
        return AllowsProgramPreflight(runner_.Mode()) ? JobStatus::INVALID_ARGUMENT : JobStatus::MODE_FORBIDDEN;
    }
    PreflightSnapshot snap{};
    if (const auto cs = CapturePreflightSnapshot(snap); cs != JobStatus::OK) return cs;
    PreparedJobArtifact prep{};
    if (const auto ps = PrepareJob(job, snap, nullptr, prep); ps != JobStatus::OK) return ps;
    return CommitPreparedJob(std::move(prep), false, correlation_id);
}
JobStatus JobManager::LoadContinuousSegmentsJob(const std::string& job_id, const std::string& robot_name,
                                                const std::string& tcp_id,
                                                const std::vector<DiscreteStepTrajectory>& segments,
                                                const std::string& correlation_id) {
    if (const auto s = CheckIdleReady(true); s != JobStatus::OK) return s;
    const OperationMode pf_mode = runner_.Mode();
    if (!AllowsProgramPreflight(pf_mode)) { ResetLoadedJob(); return JobStatus::MODE_FORBIDDEN; }
    if (!IsValidId(job_id) || !IsValidId(tcp_id) || segments.empty() || segments.size() > kMaxWaypoints) { ResetLoadedJob(); return JobStatus::INVALID_ARGUMENT; }
    if (robot_name != runner_.Package().kinematics.name || synced_robot_name_ != runner_.Package().kinematics.name) { ResetLoadedJob(); return JobStatus::ROBOT_MISMATCH; }
    if (tcp_id != active_tool_.tcp_id || !MatchesRunnerTcp(active_tool_, runner_.Package().safety)) { ResetLoadedJob(); return JobStatus::TOOL_MISMATCH; }
    const robotcore::safety::SafetyShield shield(runner_.Package().safety, planning::BuildPackageSafetyModel(runner_.Package()));
    const auto start_q = runner_.CurrentJointPositions();
    if (!VerifyStaticPoseThroughShield(shield, start_q)) { ResetLoadedJob(); return JobStatus::PREFLIGHT_FAILED; }
    std::vector<std::array<double, 6>> targets; targets.reserve(segments.size()); auto q_prev = start_q;
    for (const auto& seg : segments) {
        const MotionStatus vs = ValidateDiscreteTrajectoryForMode(runner_.Package(), seg, q_prev, RequiresT1SpeedCap(pf_mode));
        if (vs != MotionStatus::OK) { ResetLoadedJob(); return (vs == MotionStatus::MODE_FORBIDDEN) ? JobStatus::MODE_FORBIDDEN : JobStatus::PREFLIGHT_FAILED; }
        const std::size_t stride = std::min<std::size_t>(16u, std::max<std::size_t>(1u, seg.q_steps.size() / 16u));
        for (std::size_t k = 0; k < seg.q_steps.size(); k += stride) if (!VerifyStaticPoseThroughShield(shield, seg.q_steps[k])) { ResetLoadedJob(); return JobStatus::PREFLIGHT_FAILED; }
        if (!VerifyStaticPoseThroughShield(shield, seg.q_steps.back())) { ResetLoadedJob(); return JobStatus::PREFLIGHT_FAILED; }
        q_prev = seg.q_steps.back(); targets.push_back(q_prev);
    }
    if (LogJobEvent(runner_.Logger(), "job_state_change", job_id, "preflight_ok", correlation_id) != JobStatus::OK) { ResetLoadedJob(); return JobStatus::LOG_ERROR; }
    loaded_job_ = {job_id, robot_name, tcp_id, "base", {}}; resolved_targets_ = std::move(targets); segment_plans_.clear(); cont_segments_ = segments;
    preflight_start_q_ = start_q; preflight_mode_ = pf_mode; active_corr_id_ = correlation_id;
    seg_idx_ = 0; paused_cont_step_ = 0; using_cont_segments_ = true; committed_dry_run_only_ = false; state_ = JobState::PREFLIGHT_OK;
    return JobStatus::OK;
}
JobStatus JobManager::StartJob(bool allow_t1_dry_run, const std::string& correlation_id) {
    if (LatchIfFaulted()) return JobStatus::FAULT_LATCHED;
    const std::size_t n_segs = using_cont_segments_ ? cont_segments_.size() : segment_plans_.size();
    if (state_ != JobState::PREFLIGHT_OK || n_segs == 0u) return JobStatus::NOT_READY;
    if (committed_dry_run_only_ && !allow_t1_dry_run) return JobStatus::MODE_FORBIDDEN;
    if (!AllowsJobStart(runner_.Mode(), allow_t1_dry_run, runner_.Interlocks())) return JobStatus::MODE_FORBIDDEN;
    if (runner_.State() != RunnerState::IDLE) return JobStatus::BUSY;
    if (!MatchesLoadedProvenance() || MaxDiff6(runner_.CurrentJointPositions(), preflight_start_q_) > kPoseMatchTol) {
        ResetLoadedJob(); return JobStatus::PREFLIGHT_STALE;
    }
    if (!correlation_id.empty()) active_corr_id_ = correlation_id;
    if (LogJobEvent(runner_.Logger(), "job_state_change", loaded_job_.job_id, "start_job", active_corr_id_) != JobStatus::OK) return JobStatus::LOG_ERROR;
    seg_idx_ = 0; paused_cont_step_ = 0;
    const MotionStatus ms = using_cont_segments_ ? runner_.StartDiscreteTrajectory(cont_segments_[0], active_corr_id_)
                                                 : runner_.StartPlannedTrajectory(segment_plans_[0], active_corr_id_);
    if (ms != MotionStatus::OK) { state_ = JobState::FAULTED; return JobStatus::FAULT_LATCHED; }
    state_ = JobState::RUNNING;
    return JobStatus::OK;
}
JobStatus JobManager::StepJob() {
    if (LatchIfFaulted()) return JobStatus::FAULT_LATCHED;
    if (state_ == JobState::RUNNING) {
        if (runner_.State() == RunnerState::STOPPING_HOLD || !runner_.IsModeMotionPermitted()) state_ = JobState::STOPPING;
        else if (runner_.State() != RunnerState::TRAJECTORY_ACTIVE) { state_ = JobState::FAULTED; return JobStatus::FAULT_LATCHED; }
    } else if (state_ == JobState::PAUSING || state_ == JobState::STOPPING) {
        if (runner_.State() != RunnerState::STOPPING_HOLD && runner_.State() != RunnerState::IDLE) {
            state_ = JobState::FAULTED; return JobStatus::FAULT_LATCHED;
        }
    } else {
        return JobStatus::NOT_READY;
    }
    const MotionStatus st = runner_.StepCycle();
    if (st != MotionStatus::OK) {
        state_ = JobState::FAULTED;
        return (st == MotionStatus::LOG_ERROR) ? JobStatus::LOG_ERROR : JobStatus::FAULT_LATCHED;
    }
    if (state_ == JobState::RUNNING && !runner_.IsModeMotionPermitted()) state_ = JobState::STOPPING;
    if (runner_.State() != RunnerState::IDLE) return JobStatus::OK;
    if (state_ == JobState::PAUSING) { paused_q_ = runner_.CurrentJointPositions(); state_ = JobState::PAUSED; return JobStatus::OK; }
    if (state_ == JobState::STOPPING) { state_ = JobState::ABORTED; return JobStatus::OK; }
    if (seg_idx_ >= resolved_targets_.size() || MaxDiff6(runner_.CurrentJointPositions(), resolved_targets_[seg_idx_]) > kPoseMatchTol) {
        state_ = JobState::FAULTED; return JobStatus::FAULT_LATCHED;
    }
    const std::size_t n_segs = using_cont_segments_ ? cont_segments_.size() : segment_plans_.size();
    paused_cont_step_ = 0;
    if (++seg_idx_ >= n_segs) {
        state_ = JobState::COMPLETED;
        return LogJobEvent(runner_.Logger(), "job_state_change", loaded_job_.job_id, "job_completed", active_corr_id_);
    }
    const MotionStatus ms = using_cont_segments_ ? runner_.StartDiscreteTrajectory(cont_segments_[seg_idx_], active_corr_id_)
                                                 : runner_.StartPlannedTrajectory(segment_plans_[seg_idx_], active_corr_id_);
    if (ms != MotionStatus::OK) { state_ = JobState::FAULTED; return JobStatus::FAULT_LATCHED; }
    return JobStatus::OK;
}
JobStatus JobManager::RunJobUntilHalted(uint64_t max_cycles) {
    if (LatchIfFaulted()) return JobStatus::FAULT_LATCHED;
    for (uint64_t c = 0; c < max_cycles; ++c) {
        if (state_ != JobState::RUNNING && state_ != JobState::PAUSING && state_ != JobState::STOPPING) return JobStatus::OK;
        if (const JobStatus st = StepJob(); st != JobStatus::OK) return st;
    }
    return (state_ == JobState::RUNNING || state_ == JobState::PAUSING || state_ == JobState::STOPPING) ? JobStatus::BUSY : JobStatus::OK;
}
JobStatus JobManager::PauseJob(const std::string& correlation_id) {
    if (LatchIfFaulted()) return JobStatus::FAULT_LATCHED;
    if (state_ != JobState::RUNNING) return JobStatus::NOT_READY;
    if (runner_.State() != RunnerState::TRAJECTORY_ACTIVE || (using_cont_segments_ && !runner_.DiscreteExecutor().IsInitialized())) {
        state_ = JobState::FAULTED; return JobStatus::FAULT_LATCHED;
    }
    if (!correlation_id.empty()) active_corr_id_ = correlation_id;
    paused_cont_step_ = using_cont_segments_ ? runner_.DiscreteExecutor().RemainingStepIndex() : 0u;
    const MotionStatus st = runner_.RequestHoldStop("job_pause");
    if (st != MotionStatus::OK && st != MotionStatus::LOG_ERROR) { state_ = JobState::FAULTED; return JobStatus::FAULT_LATCHED; }
    if (runner_.State() == RunnerState::IDLE) { paused_q_ = runner_.CurrentJointPositions(); state_ = JobState::PAUSED; }
    else state_ = JobState::PAUSING;
    return (st == MotionStatus::LOG_ERROR)
               ? JobStatus::LOG_ERROR : LogJobEvent(runner_.Logger(), "job_state_change", loaded_job_.job_id, "pause_job", active_corr_id_);
}
JobStatus JobManager::ResumeJob(const std::string& correlation_id) {
    if (LatchIfFaulted()) return JobStatus::FAULT_LATCHED;
    if (state_ != JobState::PAUSED || seg_idx_ >= resolved_targets_.size()) return JobStatus::NOT_READY;
    if (runner_.State() != RunnerState::IDLE) return JobStatus::BUSY;
    if (!AllowsJobStart(runner_.Mode(), IsManualMode(runner_.Mode()), runner_.Interlocks())) return JobStatus::MODE_FORBIDDEN;
    if (!MatchesLoadedProvenance() || MaxDiff6(runner_.CurrentJointPositions(), paused_q_) > kPoseMatchTol) { state_ = JobState::ABORTED; return JobStatus::PREFLIGHT_STALE; }
    if (!correlation_id.empty()) active_corr_id_ = correlation_id;
    const auto& lim = RequiresT1SpeedCap(preflight_mode_) ? runner_.T1Limits() : runner_.AutoLimits();
    if (using_cont_segments_) {
        DiscreteStepTrajectory rem{}; const bool is_t1 = RequiresT1SpeedCap(preflight_mode_);
        if (BuildResumedDiscreteTrajectory(runner_.Package(), lim, cont_segments_[seg_idx_], paused_q_, paused_cont_step_, is_t1, rem) != MotionStatus::OK ||
            ValidateDiscreteTrajectoryForMode(runner_.Package(), rem, paused_q_, is_t1) != MotionStatus::OK) { state_ = JobState::FAULTED; return JobStatus::PREFLIGHT_FAILED; }
        if (LogJobEvent(runner_.Logger(), "job_state_change", loaded_job_.job_id, "resume_job", active_corr_id_) != JobStatus::OK) return JobStatus::LOG_ERROR;
        if (runner_.StartDiscreteTrajectory(rem, active_corr_id_) != MotionStatus::OK) { state_ = JobState::FAULTED; return JobStatus::FAULT_LATCHED; }
        cont_segments_[seg_idx_] = std::move(rem); paused_cont_step_ = 0; state_ = JobState::RUNNING; return JobStatus::OK;
    }
    robotcore::trajectory::JointPtp6Plan rem_plan{};
    if (robotcore::trajectory::PlanJointPtp6(
            lim, {paused_q_, resolved_targets_[seg_idx_], std::min(0.99, loaded_job_.waypoints[seg_idx_].speed_scale)},
            rem_plan) != robotcore::trajectory::Ptp6PlanStatus::OK) {
        state_ = JobState::FAULTED; return JobStatus::PREFLIGHT_FAILED;
    }
    if (LogJobEvent(runner_.Logger(), "job_state_change", loaded_job_.job_id, "resume_job", active_corr_id_) != JobStatus::OK) return JobStatus::LOG_ERROR;
    if (runner_.StartPlannedTrajectory(rem_plan, active_corr_id_) != MotionStatus::OK) {
        state_ = JobState::FAULTED; return JobStatus::FAULT_LATCHED;
    }
    state_ = JobState::RUNNING;
    return JobStatus::OK;
}
JobStatus JobManager::StopJob(const std::string& correlation_id) {
    if (LatchIfFaulted()) return JobStatus::FAULT_LATCHED;
    if (!correlation_id.empty()) active_corr_id_ = correlation_id;
    if (state_ == JobState::PREFLIGHT_OK || state_ == JobState::PAUSED) {
        state_ = JobState::ABORTED;
        return LogJobEvent(runner_.Logger(), "job_state_change", loaded_job_.job_id, "stop_job", active_corr_id_);
    }
    if (state_ == JobState::RUNNING || state_ == JobState::PAUSING) {
        const MotionStatus st = runner_.RequestHoldStop("job_stop");
        if (st != MotionStatus::OK && st != MotionStatus::LOG_ERROR) { state_ = JobState::FAULTED; return JobStatus::FAULT_LATCHED; }
        state_ = (runner_.State() == RunnerState::IDLE) ? JobState::ABORTED : JobState::STOPPING;
        return (st == MotionStatus::LOG_ERROR)
                   ? JobStatus::LOG_ERROR : LogJobEvent(runner_.Logger(), "job_state_change", loaded_job_.job_id, "stop_job", active_corr_id_);
    }
    return JobStatus::NOT_READY;
}
JobProgress JobManager::Progress() const { return {loaded_job_.job_id, state_, seg_idx_, using_cont_segments_ ? cont_segments_.size() : segment_plans_.size()}; }
}  // namespace robotcontroller::jobs

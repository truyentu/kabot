#include "robotcontroller/planning/RtcpWeldPlanner.hpp"
#include "robotcontroller/adapters/WeldJobAdapter.hpp"
#include <nlohmann/json.hpp>
#include <robotcore/kinematics/AnalyticalPieperIK.hpp>
#include <robotcore/kinematics/ForwardKinematics.hpp>
#include <robotcore/kinematics/WeldTorchOrientation.hpp>
#include <robotcore/kinematics/WristSingularityHandler.hpp>
#include <robotcore/rt/RtCycle.hpp>
#include <robotcore/safety/SafetyShield.hpp>
#include <robotcore/trajectory/DoubleSScalar.hpp>
#include <robotcore/trajectory/JointPtpN.hpp>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <limits>
namespace robotcontroller::planning { namespace {
constexpr double kPi = 3.14159265358979323846, kIsoT1MaxTcpMmS = 250.0, kVelMargin = 0.999, kAccMargin = 0.995, kStartTol = 1e-6;
constexpr std::size_t kMaxSteps = 200000u, kMaxCalibBytes = 262144u; constexpr uint64_t kMaxCalibRev = 999999ULL;
using robotcore::kinematics::FkTransform; constexpr FkTransform kId4{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
bool Fin(double v) noexcept { return std::isfinite(v); } bool Fin3(const std::array<double, 3>& a, double cap = 1.0e6) noexcept { return Fin(a[0]) && Fin(a[1]) && Fin(a[2]) && std::hypot(a[0], std::hypot(a[1], a[2])) <= cap; }
std::string PathU8(const std::filesystem::path& p) { const auto u = p.u8string(); return std::string(u.begin(), u.end()); }
FkTransform InvSe3(const FkTransform& t) noexcept { return {t[0], t[4], t[8], -(t[0] * t[3] + t[4] * t[7] + t[8] * t[11]), t[1], t[5], t[9], -(t[1] * t[3] + t[5] * t[7] + t[9] * t[11]), t[2], t[6], t[10], -(t[2] * t[3] + t[6] * t[7] + t[10] * t[11]), 0, 0, 0, 1}; }
FkTransform MulSe3(const FkTransform& a, const FkTransform& b) noexcept { FkTransform c{}; for (int r = 0; r < 4; ++r) for (int col = 0; col < 4; ++col) for (int k = 0; k < 4; ++k) c[4 * r + col] += a[4 * r + k] * b[4 * k + col]; return c; }
std::array<double, 3> XformPt(const FkTransform& t, const std::array<double, 3>& p) noexcept { return {t[0] * p[0] + t[1] * p[1] + t[2] * p[2] + t[3], t[4] * p[0] + t[5] * p[1] + t[6] * p[2] + t[7], t[8] * p[0] + t[9] * p[1] + t[10] * p[2] + t[11]}; }
std::array<double, 3> MatToRpyZyx(const FkTransform& t) noexcept { const double sp = std::clamp(-t[8], -1.0, 1.0), cp = std::hypot(t[0], t[4]), pitch = std::atan2(sp, cp); return (cp > 1e-7) ? std::array<double, 3>{std::atan2(t[9], t[10]), pitch, std::atan2(t[4], t[0])} : std::array<double, 3>{std::atan2(-t[6], t[5]), pitch, 0.0}; }
std::array<double, 4> SlerpQuatWxyz(const std::array<double, 4>& qa, const std::array<double, 4>& qb_in, double u) noexcept {
    std::array<double, 4> qb = qb_in, r{}; double dot = qa[0] * qb[0] + qa[1] * qb[1] + qa[2] * qb[2] + qa[3] * qb[3]; if (dot < 0.0) { dot = -dot; for (double& v : qb) v = -v; }
    if (dot > 0.9995) { for (int i = 0; i < 4; ++i) r[i] = qa[i] + u * (qb[i] - qa[i]); } else { const double th = std::acos(std::clamp(dot, -1.0, 1.0)), sth = std::sin(th), wa = std::sin((1.0 - u) * th) / sth, wb = std::sin(u * th) / sth; for (int i = 0; i < 4; ++i) r[i] = wa * qa[i] + wb * qb[i]; }
    const double n = std::hypot(std::hypot(r[0], r[1]), std::hypot(r[2], r[3])); return (n > 1e-12) ? std::array<double, 4>{r[0] / n, r[1] / n, r[2] / n, r[3] / n} : std::array<double, 4>{1, 0, 0, 0};
}
bool ValidSafetyBoundsN(const robotcore::safety::SafetyConfig& sc) noexcept {
    if (sc.num_joints < 6 || sc.num_joints > 11 || sc.num_external_axes < 0 || sc.num_external_axes > 5 || sc.num_joints != 6 + sc.num_external_axes || sc.cycle_ns == 0ULL || sc.cycle_ns > 1000000000ULL || sc.stale_command_ns == 0ULL || sc.stale_feedback_ns == 0ULL || !Fin3(sc.tcp_xyz_mm) || !Fin3(sc.tcp_rpy_rad, 100.0)) return false;
    if (sc.check_process && (!Fin(sc.travel_speed_max_mm_s) || sc.travel_speed_max_mm_s <= 0.0 || !Fin(sc.torch_angle_max_deg) || sc.torch_angle_max_deg <= 0.0 || !Fin3(sc.work_normal, 1.0e3) || std::hypot(sc.work_normal[0], std::hypot(sc.work_normal[1], sc.work_normal[2])) <= 1e-9)) return false;
    for (int i = 0; i < sc.num_joints; ++i) { const auto u = static_cast<std::size_t>(i); if (!Fin(sc.q_min[u]) || !Fin(sc.q_max[u]) || sc.q_min[u] >= sc.q_max[u] || !Fin(sc.qd_max[u]) || sc.qd_max[u] <= 0.0 || !Fin(sc.qdd_max[u]) || sc.qdd_max[u] <= 0.0) return false; }
    for (int i = sc.num_joints; i < 11; ++i) { const auto u = static_cast<std::size_t>(i); if (!Fin(sc.q_min[u]) || !Fin(sc.q_max[u]) || !Fin(sc.qd_max[u]) || !Fin(sc.qdd_max[u])) return false; }
    return true;
}
bool ParsePosRev(const std::string& fn, uint64_t& rev) noexcept {
    if (fn.size() <= 26u || fn.compare(0, 21u, "positioner_calib_rev_") != 0 || fn.compare(fn.size() - 5u, 5u, ".json") != 0 || fn.size() > 38u) return false;
    uint64_t v = 0; for (std::size_t i = 21u; i + 5u < fn.size(); ++i) { if (fn[i] < '0' || fn[i] > '9') return false; v = v * 10ULL + static_cast<uint64_t>(fn[i] - '0'); } return v > 0ULL && v <= kMaxCalibRev && (rev = v, true);
}
void SampleHermiteN(const MultiAxisStepTrajectory& tr, int nj, double dt_s, double tau_s, std::array<double, 11>& q, std::array<double, 11>& qd, std::array<double, 11>& qdd) noexcept {
    q.fill(0.0); qd.fill(0.0); qdd.fill(0.0); const std::size_t n = tr.q_steps.size(); const double uc = std::clamp(tau_s, 0.0, static_cast<double>(n) * dt_s) / dt_s; const std::size_t k = std::min(n - 1u, static_cast<std::size_t>(uc));
    const double s = std::clamp(uc - static_cast<double>(k), 0.0, 1.0), s2 = s * s, s3 = s2 * s; const auto& q0 = (k == 0u) ? tr.start_q : tr.q_steps[k - 1u]; const auto& q1 = tr.q_steps[k];
    for (int j = 0; j < nj; ++j) {
        const auto u = static_cast<std::size_t>(j); const double v0 = (k == 0u) ? 0.0 : 0.5 * (tr.qd_steps[k - 1u][u] + tr.qd_steps[k][u]), v1 = (k + 1u >= n) ? 0.0 : 0.5 * (tr.qd_steps[k][u] + tr.qd_steps[k + 1u][u]);
        q[u] = (2.0 * s3 - 3.0 * s2 + 1.0) * q0[u] + (s3 - 2.0 * s2 + s) * dt_s * v0 + (-2.0 * s3 + 3.0 * s2) * q1[u] + (s3 - s2) * dt_s * v1;
        qd[u] = ((6.0 * s2 - 6.0 * s) * (q0[u] - q1[u]) + (3.0 * s2 - 4.0 * s + 1.0) * dt_s * v0 + (3.0 * s2 - 2.0 * s) * dt_s * v1) / dt_s;
        qdd[u] = ((12.0 * s - 6.0) * (q0[u] - q1[u]) + (6.0 * s - 4.0) * dt_s * v0 + (6.0 * s - 2.0) * dt_s * v1) / (dt_s * dt_s);
    }
}
bool CheckCandN(const MultiAxisStepTrajectory& tr, int nj, double tau_b, double tot_s, double dt_s, double a_try, bool exact, std::size_t n_idx, const std::array<double, 11>& fb_q, const std::array<double, 11>& fb_qd, const std::array<double, 11>& q_min, const std::array<double, 11>& q_max, const std::array<double, 11>& qd_max, const std::array<double, 11>& qdd_max, double& out_tau, std::array<double, 11>& out_q, std::array<double, 11>& out_qd) noexcept {
    if (!Fin(a_try) || a_try < 0.0 || a_try > 1.0) return false;
    double tc = exact ? ((n_idx >= tr.q_steps.size()) ? tot_s : static_cast<double>(n_idx) * dt_s) : (tau_b + a_try * dt_s); if (!Fin(tc) || tc < tau_b) return false; if (tc >= tot_s - 1e-13 && a_try > 0.0) tc = tot_s;
    std::array<double, 11> sq{}, sqd{}, sqdd{}, cqd{}; if (exact && n_idx >= 1u && n_idx <= tr.q_steps.size()) sq = tr.q_steps[n_idx - 1u]; else SampleHermiteN(tr, nj, dt_s, tc, sq, sqd, sqdd);
    for (int j = 0; j < nj; ++j) { const auto u = static_cast<std::size_t>(j); const double w = (sq[u] - fb_q[u]) / dt_s; if (!Fin(sq[u]) || sq[u] < q_min[u] || sq[u] > q_max[u] || !Fin(w) || std::fabs(w) > kVelMargin * qd_max[u] || std::fabs(w - fb_qd[u]) > kAccMargin * qdd_max[u] * dt_s) return false; cqd[u] = w; }
    for (std::size_t u = static_cast<std::size_t>(nj); u < 11u; ++u) sq[u] = cqd[u] = 0.0; out_tau = tc; out_q = sq; out_qd = cqd; return true;
}
bool CheckPoseFkSafety(const robotcore::safety::SafetyConfig& sc, const FkTransform& fk) noexcept {
    if (sc.check_cartesian && (fk[3] < sc.workspace_x_min || fk[3] > sc.workspace_x_max || fk[7] < sc.workspace_y_min || fk[7] > sc.workspace_y_max || fk[11] < sc.workspace_z_min || fk[11] > sc.workspace_z_max)) return false;
    if (!sc.check_process) return true; const double wn = std::hypot(sc.work_normal[0], std::hypot(sc.work_normal[1], sc.work_normal[2]));
    return wn > 1e-9 && std::acos(std::clamp((fk[2] * sc.work_normal[0] + fk[6] * sc.work_normal[1] + fk[10] * sc.work_normal[2]) / wn, -1.0, 1.0)) * (180.0 / kPi) <= sc.torch_angle_max_deg;
}
}  // namespace
bool BuildPositionerConfigFromPackage(const robotcore::config::RobotPackage& pkg, robotcore::kinematics::PositionerConfigPod& out) noexcept {
    if (pkg.kinematics.num_joints != 6 || pkg.safety.num_joints != 8 || pkg.safety.num_external_axes != 2 || pkg.external_axes.size() != 2u || !pkg.positioner_frame.configured || !ValidSafetyBoundsN(pkg.safety)) return false;
    robotcore::kinematics::PositionerConfigPod c{}; c.mode = robotcore::kinematics::PositionerChainMode::URDF_CHAIN; c.base_xyz_mm = pkg.positioner_frame.base_xyz_mm; c.base_rpy_rad = pkg.positioner_frame.base_rpy_rad; c.faceplate_xyz_mm = pkg.positioner_frame.faceplate_xyz_mm; c.faceplate_rpy_rad = pkg.positioner_frame.faceplate_rpy_rad;
    c.e1 = {pkg.external_axes[0].origin_xyz_mm, pkg.external_axes[0].origin_rpy_rad, pkg.external_axes[0].axis, pkg.external_axes[0].q_min_rad, pkg.external_axes[0].q_max_rad}; c.e2 = {pkg.external_axes[1].origin_xyz_mm, pkg.external_axes[1].origin_rpy_rad, pkg.external_axes[1].axis, pkg.external_axes[1].q_min_rad, pkg.external_axes[1].q_max_rad};
    robotcore::kinematics::PositionerFkResultPod fk{}; return robotcore::kinematics::ComputePositionerFk(c, pkg.external_axes[0].home_rad, pkg.external_axes[1].home_rad, fk, true) == robotcore::kinematics::PositionerStatus::OK && (out = c, true);
}
CalibrationStatus PositionerCalibrationSession::Reset(const robotcore::config::RobotPackage& pkg) {
    if (!BuildPositionerConfigFromPackage(pkg, pos_cfg_)) return CalibrationStatus::INVALID_ARGUMENT;
    status_ = {}; pts_base_.clear(); pts_ext_.clear(); verify_pts_.clear(); verify_ref_fp_ = {}; configured_ = true; return CalibrationStatus::OK;
}
CalibrationStatus PositionerCalibrationSession::ApplyPersisted(const PersistedPositionerCalib& p) {
    std::array<double, 16> inv{}; double err = 1.0; if (!configured_ || !Fin3(p.base_xyz_mm) || !Fin3(p.base_rpy_rad, 100.0) || !Fin(p.max_verify_deviation_mm) || p.max_verify_deviation_mm < 0.0) return CalibrationStatus::INVALID_ARGUMENT;
    if (!adapters::VerifyRigidTransformAndInverse(p.workpiece_mount, inv, err)) return CalibrationStatus::INVALID_TRANSFORM;
    auto cand = pos_cfg_; cand.base_xyz_mm = p.base_xyz_mm; cand.base_rpy_rad = p.base_rpy_rad; cand.workpiece_mount = p.workpiece_mount; robotcore::kinematics::PositionerFkResultPod fk{};
    if (robotcore::kinematics::ComputePositionerFk(cand, 0.5 * (cand.e1.q_min_rad + cand.e1.q_max_rad), 0.5 * (cand.e2.q_min_rad + cand.e2.q_max_rad), fk, true) != robotcore::kinematics::PositionerStatus::OK) return CalibrationStatus::INVALID_TRANSFORM;
    pos_cfg_ = cand; status_.base_calibrated = p.base_calibrated; status_.workpiece_calibrated = p.workpiece_calibrated; status_.verified = p.verified; status_.max_verify_deviation_mm = p.max_verify_deviation_mm; return CalibrationStatus::OK;
}
CalibrationStatus PositionerCalibrationSession::StartPhase(PosCalibPhase phase, double verify_tol_mm, std::size_t verify_pts) {
    if (!configured_ || phase == PosCalibPhase::IDLE || (phase == PosCalibPhase::VERIFICATION && (!Fin(verify_tol_mm) || verify_tol_mm <= 0.0 || verify_tol_mm > 50.0 || verify_pts < 2u || verify_pts > 32u))) return CalibrationStatus::INVALID_ARGUMENT;
    pts_base_.clear(); pts_ext_.clear(); verify_pts_.clear(); verify_ref_fp_ = {}; status_.phase = phase; status_.state = PosCalibState::IN_PROGRESS; status_.points_recorded = 0; status_.points_required = (phase == PosCalibPhase::VERIFICATION) ? verify_pts : 3u; status_.verify_tolerance_mm = verify_tol_mm; return CalibrationStatus::OK;
}
CalibrationStatus PositionerCalibrationSession::RecordPoint(const std::array<double, 3>& tcp_base_mm, double e1_rad, double e2_rad) {
    if (!configured_ || status_.state != PosCalibState::IN_PROGRESS || !Fin3(tcp_base_mm) || !Fin(e1_rad) || !Fin(e2_rad)) return CalibrationStatus::INVALID_ARGUMENT;
    robotcore::kinematics::PositionerFkResultPod fk{}; if (robotcore::kinematics::ComputePositionerFk(pos_cfg_, e1_rad, e2_rad, fk, true) != robotcore::kinematics::PositionerStatus::OK) return CalibrationStatus::FK_FAILED;
    if (status_.phase != PosCalibPhase::VERIFICATION) { if (pts_base_.size() >= 3u) return CalibrationStatus::INVALID_ARGUMENT; pts_base_.push_back(tcp_base_mm); pts_ext_.push_back({e1_rad, e2_rad}); status_.points_recorded = pts_base_.size(); return CalibrationStatus::OK; }
    if (verify_pts_.size() >= 32u) return CalibrationStatus::INVALID_ARGUMENT;
    if (verify_pts_.empty()) verify_ref_fp_ = XformPt(InvSe3(fk.world_to_faceplate), tcp_base_mm);
    const auto pred = XformPt(fk.world_to_faceplate, verify_ref_fp_); verify_pts_.push_back({e1_rad, e2_rad, std::hypot(tcp_base_mm[0] - pred[0], std::hypot(tcp_base_mm[1] - pred[1], tcp_base_mm[2] - pred[2])), tcp_base_mm, pred}); status_.points_recorded = verify_pts_.size(); return CalibrationStatus::OK;
}
CalibrationStatus PositionerCalibrationSession::FinishPhase(PersistedPositionerCalib* out_persisted) {
    if (!configured_ || status_.state != PosCalibState::IN_PROGRESS) return CalibrationStatus::INVALID_ARGUMENT;
    if (status_.points_recorded < status_.points_required) { status_.state = PosCalibState::CALIB_ERROR; return CalibrationStatus::INSUFFICIENT_POINTS; }
    CalibratedFrameEntry fe{};
    if (status_.phase == PosCalibPhase::POSITIONER_BASE) {
        if (const auto st = SolveWorkpieceFrame3Point("pos_base", pts_base_[0], pts_base_[1], pts_base_[2], fe); st != CalibrationStatus::OK) { status_.state = PosCalibState::CALIB_ERROR; return st; }
        pos_cfg_.base_xyz_mm = {fe.transform_parent_to_frame[3], fe.transform_parent_to_frame[7], fe.transform_parent_to_frame[11]}; pos_cfg_.base_rpy_rad = MatToRpyZyx(fe.transform_parent_to_frame); pos_cfg_.workpiece_mount = kId4; status_.base_calibrated = true; status_.workpiece_calibrated = false; status_.verified = false; status_.max_verify_deviation_mm = 0.0; status_.avg_verify_deviation_mm = 0.0;
    } else if (status_.phase == PosCalibPhase::WORKPIECE_FRAME) {
        std::array<std::array<double, 3>, 3> p_fp{};
        for (std::size_t k = 0; k < 3u; ++k) { robotcore::kinematics::PositionerFkResultPod fk{}; if (robotcore::kinematics::ComputePositionerFk(pos_cfg_, pts_ext_[k][0], pts_ext_[k][1], fk, true) != robotcore::kinematics::PositionerStatus::OK) { status_.state = PosCalibState::CALIB_ERROR; return CalibrationStatus::FK_FAILED; } p_fp[k] = XformPt(InvSe3(fk.world_to_faceplate), pts_base_[k]); }
        if (const auto st = SolveWorkpieceFrame3Point("wp_mount", p_fp[0], p_fp[1], p_fp[2], fe); st != CalibrationStatus::OK) { status_.state = PosCalibState::CALIB_ERROR; return st; }
        pos_cfg_.workpiece_mount = fe.transform_parent_to_frame; status_.workpiece_calibrated = true; status_.verified = false;
    } else {
        double mx = 0.0, sm = 0.0, sp = 0.0; for (const auto& s : verify_pts_) { mx = std::max(mx, s.deviation_mm); sm += s.deviation_mm; sp = std::max(sp, std::hypot(s.e1_rad - verify_pts_[0].e1_rad, s.e2_rad - verify_pts_[0].e2_rad)); }
        status_.max_verify_deviation_mm = mx; status_.avg_verify_deviation_mm = sm / static_cast<double>(verify_pts_.size());
        if (sp < 1e-2 || mx > status_.verify_tolerance_mm) { status_.state = PosCalibState::CALIB_ERROR; return (sp < 1e-2) ? CalibrationStatus::DEGENERATE_POSES : CalibrationStatus::HIGH_RESIDUAL; }
        status_.verified = true;
    }
    status_.state = PosCalibState::COMPLETED; if (out_persisted) *out_persisted = {pos_cfg_.base_xyz_mm, pos_cfg_.base_rpy_rad, pos_cfg_.workpiece_mount, status_.max_verify_deviation_mm, status_.base_calibrated, status_.workpiece_calibrated, status_.verified};
    return CalibrationStatus::OK;
}
void PositionerCalibrationSession::Cancel() noexcept { status_.phase = PosCalibPhase::IDLE; status_.state = PosCalibState::IDLE; pts_base_.clear(); pts_ext_.clear(); verify_pts_.clear(); }
PositionerCalibRegistry::PositionerCalibRegistry(std::filesystem::path d) : dir_(std::move(d)) {}
void PositionerCalibRegistry::ConfigurePath(std::filesystem::path d) { dir_ = std::move(d); revision_ = 0; }
CalibrationStatus PositionerCalibRegistry::LoadLatest(PersistedPositionerCalib& out) {
    if (dir_.empty()) return CalibrationStatus::INVALID_ARGUMENT;
    std::error_code ec; if (!std::filesystem::exists(dir_, ec)) return ec ? CalibrationStatus::IO_ERROR : CalibrationStatus::NOT_FOUND;
    uint64_t max_r = 0; std::filesystem::path max_p; std::vector<uint64_t> seen;
    for (std::filesystem::directory_iterator it(dir_, ec), end; !ec && it != end; it.increment(ec)) {
        if (!it->is_regular_file(ec) || ec) continue;
        const std::string fn = PathU8(it->path().filename()); if (fn.size() >= 4u && fn.compare(fn.size() - 4u, 4u, ".tmp") == 0) continue;
        uint64_t rv = 0; if (!ParsePosRev(fn, rv) || std::find(seen.begin(), seen.end(), rv) != seen.end()) return CalibrationStatus::PARSE_ERROR;
        seen.push_back(rv); if (rv > max_r) { max_r = rv; max_p = it->path(); }
    }
    if (ec || max_r == 0ULL) return ec ? CalibrationStatus::IO_ERROR : CalibrationStatus::NOT_FOUND;
    const auto fbytes = std::filesystem::file_size(max_p, ec); if (ec || fbytes == 0u || fbytes > kMaxCalibBytes) return ec ? CalibrationStatus::IO_ERROR : CalibrationStatus::PARSE_ERROR;
    std::ifstream in(max_p, std::ios::binary); if (!in.is_open()) return CalibrationStatus::IO_ERROR;
    try {
        const auto j = nlohmann::json::parse(in, nullptr, false); if (in.bad()) return CalibrationStatus::IO_ERROR;
        if (j.is_discarded() || !j.is_object() || !j.contains("schema_version") || !j["schema_version"].is_string() || j["schema_version"].get<std::string>() != "positioner-calib/0.1" || !j.contains("revision") || !j["revision"].is_number_unsigned() || j["revision"].get<uint64_t>() != max_r || !j.contains("units") || !j["units"].is_object() || !j["units"].contains("length") || !j["units"]["length"].is_string() || j["units"]["length"].get<std::string>() != "mm" || !j["units"].contains("angle") || !j["units"]["angle"].is_string() || j["units"]["angle"].get<std::string>() != "rad" || !j.contains("base_xyz_mm") || !j["base_xyz_mm"].is_array() || j["base_xyz_mm"].size() != 3u || !j.contains("base_rpy_rad") || !j["base_rpy_rad"].is_array() || j["base_rpy_rad"].size() != 3u || !j.contains("workpiece_mount") || !j["workpiece_mount"].is_array() || j["workpiece_mount"].size() != 16u || !j.contains("max_verify_deviation_mm") || !j["max_verify_deviation_mm"].is_number() || !j.contains("verified") || !j["verified"].is_boolean() || (j.contains("base_calibrated") && !j["base_calibrated"].is_boolean()) || (j.contains("workpiece_calibrated") && !j["workpiece_calibrated"].is_boolean())) return CalibrationStatus::PARSE_ERROR;
        PersistedPositionerCalib c{};
        for (std::size_t i = 0; i < 3u; ++i) { if (!j["base_xyz_mm"][i].is_number() || !j["base_rpy_rad"][i].is_number()) return CalibrationStatus::PARSE_ERROR; c.base_xyz_mm[i] = j["base_xyz_mm"][i].get<double>(); c.base_rpy_rad[i] = j["base_rpy_rad"][i].get<double>(); }
        for (std::size_t i = 0; i < 16u; ++i) { if (!j["workpiece_mount"][i].is_number()) return CalibrationStatus::PARSE_ERROR; c.workpiece_mount[i] = j["workpiece_mount"][i].get<double>(); }
        c.max_verify_deviation_mm = j["max_verify_deviation_mm"].get<double>(); c.verified = j["verified"].get<bool>(); c.base_calibrated = j.contains("base_calibrated") ? j["base_calibrated"].get<bool>() : false; c.workpiece_calibrated = j.contains("workpiece_calibrated") ? j["workpiece_calibrated"].get<bool>() : false;
        std::array<double, 16> inv{}; double err = 1.0; if (!Fin3(c.base_xyz_mm) || !Fin3(c.base_rpy_rad, 100.0) || !Fin(c.max_verify_deviation_mm) || c.max_verify_deviation_mm < 0.0 || !adapters::VerifyRigidTransformAndInverse(c.workpiece_mount, inv, err)) return CalibrationStatus::INVALID_TRANSFORM;
        revision_ = max_r; out = c; return CalibrationStatus::OK;
    } catch (...) { return CalibrationStatus::PARSE_ERROR; }
}
CalibrationStatus PositionerCalibRegistry::Save(const PersistedPositionerCalib& e) {
    std::array<double, 16> inv{}; double err = 1.0;
    if (dir_.empty() || !Fin3(e.base_xyz_mm) || !Fin3(e.base_rpy_rad, 100.0) || !Fin(e.max_verify_deviation_mm) || e.max_verify_deviation_mm < 0.0) return CalibrationStatus::INVALID_ARGUMENT;
    if (!adapters::VerifyRigidTransformAndInverse(e.workpiece_mount, inv, err)) return CalibrationStatus::INVALID_TRANSFORM;
    PersistedPositionerCalib cur{}; if (const auto ls = LoadLatest(cur); ls != CalibrationStatus::OK && ls != CalibrationStatus::NOT_FOUND) return ls;
    std::error_code ec; std::filesystem::create_directories(dir_, ec); if (ec) return CalibrationStatus::IO_ERROR;
    uint64_t rev = revision_ + 1ULL; std::filesystem::path fp, tp;
    for (; rev <= kMaxCalibRev; ++rev) { char buf[64]{}; std::snprintf(buf, sizeof(buf), "positioner_calib_rev_%06llu.json", static_cast<unsigned long long>(rev)); fp = dir_ / buf; tp = fp; tp += ".tmp"; if (!std::filesystem::exists(fp, ec) && !ec && !std::filesystem::exists(tp, ec) && !ec) break; if (ec) return CalibrationStatus::IO_ERROR; }
    if (rev > kMaxCalibRev) return CalibrationStatus::IO_ERROR;
    const std::string body = nlohmann::json{{"schema_version", "positioner-calib/0.1"}, {"revision", rev}, {"units", {{"length", "mm"}, {"angle", "rad"}}}, {"base_xyz_mm", e.base_xyz_mm}, {"base_rpy_rad", e.base_rpy_rad}, {"workpiece_mount", e.workpiece_mount}, {"max_verify_deviation_mm", e.max_verify_deviation_mm}, {"base_calibrated", e.base_calibrated}, {"workpiece_calibrated", e.workpiece_calibrated}, {"verified", e.verified}}.dump(2);
    { std::ofstream out(tp, std::ios::binary); if (!out.is_open()) return CalibrationStatus::IO_ERROR; out << body << '\n'; out.flush(); if (!out.good()) return CalibrationStatus::IO_ERROR; }
    std::filesystem::rename(tp, fp, ec); return ec ? CalibrationStatus::IO_ERROR : (revision_ = rev, CalibrationStatus::OK);
}
jobs::MotionStatus MultiAxisStepExecutor::Init(const robotcore::config::RobotPackage& pkg, MultiAxisStepTrajectory traj, const std::array<double, 11>& current_q, bool is_t1_mode, double initial_override) noexcept {
    const auto& sc = pkg.safety; const int nj = sc.num_joints;
    if (pkg.kinematics.num_joints != 6 || !ValidSafetyBoundsN(sc)) return jobs::MotionStatus::INVALID_CONFIG;
    if (!Fin(initial_override) || initial_override < 0.0 || initial_override > 1.0 || !traj.valid || traj.num_joints != nj || traj.cycle_ns != sc.cycle_ns || traj.q_steps.empty() || traj.q_steps.size() > kMaxSteps || traj.q_steps.size() != traj.qd_steps.size()) return jobs::MotionStatus::INVALID_ARGUMENT;
    if (is_t1_mode && !traj.is_t1_compatible) return jobs::MotionStatus::MODE_FORBIDDEN;
    const double dt_s = static_cast<double>(sc.cycle_ns) * 1.0e-9;
    for (int j = 0; j < 11; ++j) { const auto u = static_cast<std::size_t>(j); if (!Fin(current_q[u]) || !Fin(traj.start_q[u]) || (j >= nj && (current_q[u] != 0.0 || traj.start_q[u] != 0.0)) || (j < nj && (current_q[u] < sc.q_min[u] || current_q[u] > sc.q_max[u] || std::fabs(traj.start_q[u] - current_q[u]) > kStartTol))) return jobs::MotionStatus::INVALID_ARGUMENT; }
    std::array<double, 11> pq = traj.start_q, pqd{};
    for (std::size_t k = 0; k < traj.q_steps.size(); ++k) {
        for (int j = 0; j < 11; ++j) { const auto u = static_cast<std::size_t>(j); const double q = traj.q_steps[k][u], qd = traj.qd_steps[k][u]; if (!Fin(q) || !Fin(qd) || (j >= nj && (q != 0.0 || qd != 0.0)) || (j < nj && (q < sc.q_min[u] || q > sc.q_max[u] || std::fabs(qd - (q - pq[u]) / dt_s) > 1e-4 || std::fabs(qd) > kVelMargin * sc.qd_max[u] || std::fabs(qd - pqd[u]) > kAccMargin * sc.qdd_max[u] * dt_s))) return jobs::MotionStatus::INVALID_ARGUMENT; }
        pq = traj.q_steps[k]; pqd = traj.qd_steps[k];
    }
    for (double v : traj.qd_steps.back()) if (v != 0.0) return jobs::MotionStatus::INVALID_ARGUMENT;
    if (is_t1_mode || sc.check_process) {
        FkTransform pfk{}; if (!robotcore::kinematics::ComputeForwardKinematics(pkg.kinematics, {traj.start_q[0], traj.start_q[1], traj.start_q[2], traj.start_q[3], traj.start_q[4], traj.start_q[5]}, sc.tcp_xyz_mm, sc.tcp_rpy_rad, pfk)) return jobs::MotionStatus::INVALID_ARGUMENT;
        for (const auto& qs : traj.q_steps) {
            FkTransform fk{}; if (!robotcore::kinematics::ComputeForwardKinematics(pkg.kinematics, {qs[0], qs[1], qs[2], qs[3], qs[4], qs[5]}, sc.tcp_xyz_mm, sc.tcp_rpy_rad, fk)) return jobs::MotionStatus::INVALID_ARGUMENT;
            const double vt = std::hypot(fk[3] - pfk[3], std::hypot(fk[7] - pfk[7], fk[11] - pfk[11])) / dt_s;
            if (!Fin(vt) || (is_t1_mode && vt > kIsoT1MaxTcpMmS + 1e-5)) return is_t1_mode ? jobs::MotionStatus::MODE_FORBIDDEN : jobs::MotionStatus::INVALID_ARGUMENT;
            if (sc.check_process && vt > sc.travel_speed_max_mm_s + 1e-5) return jobs::MotionStatus::INVALID_ARGUMENT;
            pfk = fk;
        }
    }
    MultiAxisStepExecutor c{}; c.q_min_ = sc.q_min; c.q_max_ = sc.q_max; c.qd_max_ = sc.qd_max; c.qdd_max_ = sc.qdd_max; c.dt_s_ = dt_s; c.total_s_ = static_cast<double>(traj.q_steps.size()) * dt_s;
    c.expected_q_ = current_q; c.end_q_ = traj.q_steps.back(); c.alpha_ = initial_override; c.lockstep_ = (initial_override == 1.0); c.traj_ = std::move(traj); c.initialized_ = true; *this = std::move(c); return jobs::MotionStatus::OK;
}
robotcore::rt::TrackerStatus MultiAxisStepExecutor::Step(const std::array<double, 11>& fb_q, const std::array<double, 11>& fb_qd, double target_override, robotcore::rt::TrackerStepOutputN& out) noexcept {
    if (!initialized_ || faulted_) return !initialized_ ? robotcore::rt::TrackerStatus::NOT_INITIALIZED : robotcore::rt::TrackerStatus::FAULTED;
    if (!Fin(target_override) || target_override < 0.0 || target_override > 1.0) { faulted_ = true; return robotcore::rt::TrackerStatus::INVALID_OVERRIDE; }
    const int nj = traj_.num_joints;
    for (int j = 0; j < 11; ++j) {
        const auto u = static_cast<std::size_t>(j);
        if (!Fin(fb_q[u]) || !Fin(fb_qd[u]) || (j >= nj && (fb_q[u] != 0.0 || fb_qd[u] != 0.0)) || (j < nj && (fb_q[u] < q_min_[u] || fb_q[u] > q_max_[u] || std::fabs(fb_qd[u]) > qd_max_[u] + 1e-6))) { faulted_ = true; return robotcore::rt::TrackerStatus::INVALID_FEEDBACK; }
        if (j < nj && (std::fabs(fb_q[u] - expected_q_[u]) > 1e-4 || std::fabs(fb_qd[u] - expected_qd_[u]) > std::max(1e-3, 0.25 * qdd_max_[u] * dt_s_))) { faulted_ = true; return robotcore::rt::TrackerStatus::FEEDBACK_DIVERGED; }
    }
    if (target_override != 1.0) lockstep_ = false;
    if (tau_s_ >= total_s_) {
        bool cz = true; std::array<double, 11> rq = end_q_, rqd{};
        for (int j = 0; j < nj; ++j) { const auto u = static_cast<std::size_t>(j); const double w = (end_q_[u] - fb_q[u]) / dt_s_; if (!Fin(w) || std::fabs(w) > kVelMargin * qd_max_[u] || std::fabs(w - fb_qd[u]) > kAccMargin * qdd_max_[u] * dt_s_) { faulted_ = true; return robotcore::rt::TrackerStatus::NUMERICAL_FAULT; } if (std::fabs(end_q_[u] - fb_q[u]) > 1e-12) { cz = false; rqd[u] = w; } }
        tau_s_ = total_s_; alpha_ = 0.0; expected_q_ = rq; expected_qd_ = rqd; finished_ = cz; out = {rq, rqd, total_s_, 0.0, nj, cz, true, {}}; return robotcore::rt::TrackerStatus::OK;
    }
    if (target_override == 0.0) {
        bool h_ok = true; for (int j = 0; j < nj; ++j) if (std::fabs(fb_qd[static_cast<std::size_t>(j)]) > 0.90 * qdd_max_[static_cast<std::size_t>(j)] * dt_s_) h_ok = false;
        if (h_ok) { alpha_ = 0.0; expected_q_ = fb_q; expected_qd_.fill(0.0); out = {fb_q, {}, tau_s_, 0.0, nj, false, true, {}}; return robotcore::rt::TrackerStatus::OK; }
    }
    std::array<double, 11> cq{}, cqd{}, cqdd{}; SampleHermiteN(traj_, nj, dt_s_, tau_s_, cq, cqd, cqdd); double a_cand = alpha_;
    if (target_override != alpha_) {
        double mda = 4.0 * dt_s_; const double ar = std::max(alpha_, target_override);
        for (int j = 0; j < nj; ++j) { const auto u = static_cast<std::size_t>(j); const double vp = std::fabs(cqd[u]), av = std::max(0.004 * qdd_max_[u], 0.985 * qdd_max_[u] - std::fabs(cqdd[u]) * ar * ar); if (vp > 1e-9) mda = std::min(mda, (av * dt_s_) / vp); }
        a_cand = std::clamp(alpha_ + std::clamp(target_override - alpha_, -mda, mda), 0.0, 1.0);
    }
    const bool ul = (lockstep_ && a_cand == 1.0); const std::size_t nx = nominal_idx_ + 1u; double ch_t = tau_s_, ch_a = a_cand; std::array<double, 11> tq{}, tqd{};
    if (!CheckCandN(traj_, nj, tau_s_, total_s_, dt_s_, a_cand, ul, nx, fb_q, fb_qd, q_min_, q_max_, qd_max_, qdd_max_, ch_t, tq, tqd)) {
        lockstep_ = false; double sa = -1.0, dc = 0.02; for (int j = 0; j < nj; ++j) if (std::fabs(fb_qd[static_cast<std::size_t>(j)]) > 1e-6) dc = std::min(dc, (0.45 * qdd_max_[static_cast<std::size_t>(j)] * dt_s_) / std::fabs(fb_qd[static_cast<std::size_t>(j)]));
        for (double anc : {alpha_, std::clamp(alpha_ - dc, 0.0, 1.0), std::clamp(alpha_ + dc, 0.0, 1.0), 0.0}) if (CheckCandN(traj_, nj, tau_s_, total_s_, dt_s_, anc, false, 0u, fb_q, fb_qd, q_min_, q_max_, qd_max_, qdd_max_, ch_t, tq, tqd)) { sa = anc; break; }
        if (sa < 0.0) { faulted_ = true; return robotcore::rt::TrackerStatus::NUMERICAL_FAULT; }
        double ba = a_cand; ch_a = sa;
        for (int it = 0; it < 12; ++it) { const double mid = 0.5 * (ch_a + ba); double mt = tau_s_; std::array<double, 11> mq{}, mqd{}; if (CheckCandN(traj_, nj, tau_s_, total_s_, dt_s_, mid, false, 0u, fb_q, fb_qd, q_min_, q_max_, qd_max_, qdd_max_, mt, mq, mqd)) { ch_a = mid; ch_t = mt; tq = mq; tqd = mqd; } else ba = mid; }
    } else if (ul) { nominal_idx_ = nx; }
    tau_s_ = ch_t; alpha_ = ch_a; expected_q_ = tq; expected_qd_ = tqd; out = {tq, tqd, ch_t, ch_a, nj, false, true, {}}; return robotcore::rt::TrackerStatus::OK;
}
std::size_t MultiAxisStepExecutor::CurrentStepIndex() const noexcept { return (!initialized_ || traj_.q_steps.empty() || dt_s_ <= 0.0) ? 0u : std::min(traj_.q_steps.size() - 1u, static_cast<std::size_t>(std::max(0.0, tau_s_ / dt_s_))); }
CollisionReport CheckRtcpTrajectoryCollisionFree(const robotcore::config::RobotPackage& pkg, const jobs::ToolFrameSnapshot& tool, const robotcore::kinematics::PositionerConfigPod& pos_cfg, const MultiAxisStepTrajectory& traj, std::size_t weld_start_step, std::size_t weld_end_step, const ValidatedSceneView& scene, uint64_t now_ns, const CollisionCheckConfig& cfg) noexcept {
    const auto& sc = pkg.safety; robotcore::kinematics::PositionerFkResultPod fk0{};
    if (pkg.kinematics.num_joints != 6 || sc.num_joints != 8 || pkg.external_axes.size() != 2u || !ValidSafetyBoundsN(sc) || !traj.valid || traj.num_joints != 8 || traj.cycle_ns != sc.cycle_ns || traj.q_steps.empty() || traj.q_steps.size() > kMaxSteps || traj.q_steps.size() != traj.qd_steps.size() || weld_start_step > weld_end_step || weld_end_step >= traj.q_steps.size() || cfg.substeps_per_segment < 2u || cfg.substeps_per_segment > 512u || robotcore::kinematics::ComputePositionerFk(pos_cfg, pkg.external_axes[0].home_rad, pkg.external_axes[1].home_rad, fk0, true) != robotcore::kinematics::PositionerStatus::OK) return {CollisionVerdict::INVALID_INPUT, "", 0, -1, 0.0};
    auto valid_q11 = [&](const std::array<double, 11>& q, const std::array<double, 11>& qd) noexcept { for (int j = 0; j < 11; ++j) { const auto u = static_cast<std::size_t>(j); if (!Fin(q[u]) || !Fin(qd[u]) || (j >= 8 && (q[u] != 0.0 || qd[u] != 0.0)) || (j < 8 && (q[u] < sc.q_min[u] || q[u] > sc.q_max[u]))) return false; } return true; };
    if (!valid_q11(traj.start_q, {})) return {CollisionVerdict::INVALID_INPUT, "", 0, -1, 0.0};
    for (std::size_t k = 0; k < traj.q_steps.size(); ++k) if (!valid_q11(traj.q_steps[k], traj.qd_steps[k])) return {CollisionVerdict::INVALID_INPUT, "", k, -1, 0.0};
    const FkTransform inv_fp0 = InvSe3(fk0.world_to_faceplate); const auto& qw0 = traj.q_steps[weld_start_step];
    FkTransform fk_w0{}; if (!robotcore::kinematics::ComputeForwardKinematics(pkg.kinematics, {qw0[0], qw0[1], qw0[2], qw0[3], qw0[4], qw0[5]}, sc.tcp_xyz_mm, sc.tcp_rpy_rad, fk_w0)) return {CollisionVerdict::INVALID_INPUT, "", 0, -1, 0.0};
    auto is_weld_q = [&](const std::array<double, 11>& q11, std::size_t idx, bool is_start) noexcept {
        if ((weld_start_step == 0u && is_start) || (!is_start && idx >= weld_start_step && idx <= weld_end_step)) return true;
        if (is_start) return false;
        FkTransform fki{}; return robotcore::kinematics::ComputeForwardKinematics(pkg.kinematics, {q11[0], q11[1], q11[2], q11[3], q11[4], q11[5]}, sc.tcp_xyz_mm, sc.tcp_rpy_rad, fki) && std::hypot(fki[3] - fk_w0[3], std::hypot(fki[7] - fk_w0[7], fki[11] - fk_w0[11])) <= 42.0;
    };
    auto eval_step = [&](const std::array<double, 11>& q11, std::size_t idx, bool is_weld) noexcept -> CollisionReport {
        robotcore::kinematics::PositionerFkResultPod fks{}; if (robotcore::kinematics::ComputePositionerFk(pos_cfg, q11[6], q11[7], fks, true) != robotcore::kinematics::PositionerStatus::OK) return {CollisionVerdict::INVALID_INPUT, "positioner", idx, -1, 0.0};
        const FkTransform dt = MulSe3(fks.world_to_faceplate, inv_fp0); ValidatedSceneView dyn = scene;
        for (auto& obb : dyn.obstacles_base) {
            if (obb.kind != "workpiece" && obb.obstacle_id.rfind("pos_", 0) != 0 && obb.obstacle_id.rfind("faceplate", 0) != 0) continue;
            obb.center_base_mm = XformPt(dt, obb.center_base_mm); std::array<double, 9> nr{};
            for (int r = 0; r < 3; ++r) for (int c = 0; c < 3; ++c) nr[3 * r + c] = dt[4 * r] * obb.rot_base_from_local[c] + dt[4 * r + 1] * obb.rot_base_from_local[3 + c] + dt[4 * r + 2] * obb.rot_base_from_local[6 + c];
            obb.rot_base_from_local = nr;
        }
        auto rep = CheckPoseCollisionFree(pkg, tool, {q11[0], q11[1], q11[2], q11[3], q11[4], q11[5]}, dyn, now_ns, cfg, is_weld); rep.segment_index = idx; return rep;
    };
    const auto r0 = eval_step(traj.start_q, 0u, is_weld_q(traj.start_q, 0u, true)); if (r0.verdict != CollisionVerdict::CLEAR) return r0;
    double min_c = r0.min_clearance_mm; const std::size_t stride = std::min<std::size_t>(16u, std::max<std::size_t>(1u, traj.q_steps.size() / cfg.substeps_per_segment));
    for (std::size_t k = 0; k < traj.q_steps.size(); k += stride) { const auto rk = eval_step(traj.q_steps[k], k, is_weld_q(traj.q_steps[k], k, false)); if (rk.verdict != CollisionVerdict::CLEAR) return rk; min_c = std::min(min_c, rk.min_clearance_mm); }
    for (std::size_t key : {weld_start_step, weld_end_step, traj.q_steps.size() - 1u}) { const auto rk = eval_step(traj.q_steps[key], key, is_weld_q(traj.q_steps[key], key, false)); if (rk.verdict != CollisionVerdict::CLEAR) return rk; min_c = std::min(min_c, rk.min_clearance_mm); }
    return {CollisionVerdict::CLEAR, "", 0, -1, min_c};
}
jobs::MotionStatus PlanRtcpContinuousWeld(const robotcore::config::RobotPackage& pkg, const jobs::ToolFrameSnapshot& tool, const robotcore::kinematics::PositionerConfigPod& pos_cfg, const std::vector<std::array<double, 3>>& seam_points_wp_mm, const std::array<double, 3>& seam_normal_wp, const welding::WeaveConfig& weave, const std::array<double, 11>& start_q11, double travel_speed_mm_s, bool is_t1_mode, RtcpWeldPlanOutput& out, const ValidatedSceneView* optional_scene, uint64_t now_ns, const CollisionCheckConfig& col_cfg, const std::vector<std::array<double, 3>>* optional_point_normals_wp) {
    const auto& sc = pkg.safety; robotcore::kinematics::PositionerConfigPod chk{};
    if (!BuildPositionerConfigFromPackage(pkg, chk) || !pkg.motion.has_jerk_limits || !robotcore::kinematics::IsPieperSphericalWristCompatible(pkg.kinematics)) return jobs::MotionStatus::INVALID_CONFIG;
    if (tool.frame_id != "base" || seam_points_wp_mm.size() < 2u || seam_points_wp_mm.size() > 256u || !Fin(travel_speed_mm_s) || travel_speed_mm_s <= 0.0 || (optional_point_normals_wp != nullptr && optional_point_normals_wp->size() != seam_points_wp_mm.size())) return jobs::MotionStatus::INVALID_ARGUMENT;
    for (int a = 0; a < 3; ++a) if (std::fabs(tool.tcp_xyz_mm[a] - sc.tcp_xyz_mm[a]) > 1e-6 || std::fabs(tool.tcp_rpy_rad[a] - sc.tcp_rpy_rad[a]) > 1e-6) return jobs::MotionStatus::INVALID_ARGUMENT;
    auto eff_pos = pos_cfg; eff_pos.e1.q_min_rad = std::max(eff_pos.e1.q_min_rad, sc.q_min[6]); eff_pos.e1.q_max_rad = std::min(eff_pos.e1.q_max_rad, sc.q_max[6]); eff_pos.e2.q_min_rad = std::max(eff_pos.e2.q_min_rad, sc.q_min[7]); eff_pos.e2.q_max_rad = std::min(eff_pos.e2.q_max_rad, sc.q_max[7]);
    std::array<double, 16> wp_inv{}; double wp_err = 1.0; robotcore::kinematics::PositionerFkResultPod pfk_mid{};
    if (!Fin(eff_pos.e1.q_min_rad) || !Fin(eff_pos.e1.q_max_rad) || eff_pos.e1.q_min_rad >= eff_pos.e1.q_max_rad || !Fin(eff_pos.e2.q_min_rad) || !Fin(eff_pos.e2.q_max_rad) || eff_pos.e2.q_min_rad >= eff_pos.e2.q_max_rad || !adapters::VerifyRigidTransformAndInverse(eff_pos.workpiece_mount, wp_inv, wp_err) || robotcore::kinematics::ComputePositionerFk(eff_pos, 0.5 * (eff_pos.e1.q_min_rad + eff_pos.e1.q_max_rad), 0.5 * (eff_pos.e2.q_min_rad + eff_pos.e2.q_max_rad), pfk_mid, true) != robotcore::kinematics::PositionerStatus::OK) return jobs::MotionStatus::INVALID_ARGUMENT;
    const double n_len = std::hypot(seam_normal_wp[0], std::hypot(seam_normal_wp[1], seam_normal_wp[2])); if (!Fin3(seam_normal_wp, 10.0) || std::fabs(n_len - 1.0) > 1e-2) return jobs::MotionStatus::INVALID_ARGUMENT;
    const std::array<double, 3> n_wp_def{seam_normal_wp[0] / n_len, seam_normal_wp[1] / n_len, seam_normal_wp[2] / n_len};
    for (int j = 0; j < 11; ++j) { const auto u = static_cast<std::size_t>(j); if (!Fin(start_q11[u]) || (j >= 8 && start_q11[u] != 0.0) || (j < 8 && (start_q11[u] < sc.q_min[u] || start_q11[u] > sc.q_max[u]))) return jobs::MotionStatus::INVALID_ARGUMENT; }
    const double proc_cap = sc.check_process ? sc.travel_speed_max_mm_s : 1e9, max_tcp = is_t1_mode ? std::min(proc_cap, kIsoT1MaxTcpMmS) : proc_cap;
    if (travel_speed_mm_s > max_tcp) return (is_t1_mode && travel_speed_mm_s > kIsoT1MaxTcpMmS) ? jobs::MotionStatus::MODE_FORBIDDEN : jobs::MotionStatus::SAFETY_REJECTED;
    if (const auto wv_st = welding::ValidateWeaveConfig(weave, travel_speed_mm_s, sc, is_t1_mode); wv_st != welding::WeldStatus::OK) return (wv_st == welding::WeldStatus::MODE_FORBIDDEN) ? jobs::MotionStatus::MODE_FORBIDDEN : ((wv_st == welding::WeldStatus::SAFETY_LIMIT_EXCEEDED) ? (is_t1_mode ? jobs::MotionStatus::MODE_FORBIDDEN : jobs::MotionStatus::SAFETY_REJECTED) : jobs::MotionStatus::INVALID_ARGUMENT);
    std::vector<std::array<double, 3>> pts, v_norms; std::vector<double> cum_s;
    for (std::size_t idx = 0; idx < seam_points_wp_mm.size(); ++idx) {
        const auto& p = seam_points_wp_mm[idx]; if (!Fin3(p, 1.0e5)) return jobs::MotionStatus::INVALID_ARGUMENT;
        std::array<double, 3> nv = n_wp_def; if (optional_point_normals_wp != nullptr) { const auto& rn = (*optional_point_normals_wp)[idx]; const double rl = std::hypot(rn[0], std::hypot(rn[1], rn[2])); if (!Fin3(rn, 10.0) || std::fabs(rl - 1.0) > 1e-2) return jobs::MotionStatus::INVALID_ARGUMENT; nv = {rn[0] / rl, rn[1] / rl, rn[2] / rl}; }
        if (!pts.empty() && std::hypot(p[0] - pts.back()[0], std::hypot(p[1] - pts.back()[1], p[2] - pts.back()[2])) <= 1e-6) continue;
        cum_s.push_back(pts.empty() ? 0.0 : cum_s.back() + std::hypot(p[0] - pts.back()[0], std::hypot(p[1] - pts.back()[1], p[2] - pts.back()[2]))); pts.push_back(p); v_norms.push_back(nv);
    }
    if (pts.size() < 2u || cum_s.back() <= 1e-3) return jobs::MotionStatus::INVALID_ARGUMENT;
    const double total_len = cum_s.back(), dt_s = static_cast<double>(sc.cycle_ns) * 1.0e-9;
    std::vector<robotcore::kinematics::SeamFramePod> v_sf(pts.size()); std::vector<robotcore::kinematics::WeldTorchPosePod> v_tp(pts.size());
    if (robotcore::kinematics::BuildSeamFramesFromPath(pts.data(), v_norms.data(), pts.size(), v_sf.data(), v_sf.size()) != robotcore::kinematics::TorchOrientStatus::OK) return jobs::MotionStatus::INVALID_ARGUMENT;
    for (std::size_t i = 0; i < pts.size(); ++i) if (robotcore::kinematics::ApplySeamFrameTorchAngles(v_sf[i], {}, v_tp[i]) != robotcore::kinematics::TorchOrientStatus::OK) return jobs::MotionStatus::INVALID_ARGUMENT;
    robotcore::kinematics::PositionerIkConfigPod ik_cfg{}; ik_cfg.e1_max_vel_rad_s = sc.qd_max[6]; ik_cfg.e2_max_vel_rad_s = sc.qd_max[7];
    std::vector<double> ve1(pts.size(), 0.0), ve2(pts.size(), 0.0); robotcore::kinematics::PositionerIkSolutionPod psol0{};
    if (robotcore::kinematics::SolvePositionerGravityBest(eff_pos, v_norms[0], start_q11[6], start_q11[7], ik_cfg, psol0) != robotcore::kinematics::PositionerStatus::OK || !psol0.within_limits) return jobs::MotionStatus::IK_FAILED;
    ve1[0] = psol0.e1_rad; ve2[0] = psol0.e2_rad; double max_grav = psol0.residual_rad * (180.0 / kPi);
    for (std::size_t i = 1u; i < pts.size(); ++i) {
        const double seg_dt = std::max(dt_s, (cum_s[i] - cum_s[i - 1u]) / std::max(1.0, std::min(travel_speed_mm_s, max_tcp)));
        const int sub_n = std::clamp(static_cast<int>(std::ceil(seg_dt / 0.005)), 1, 240); double ce1 = ve1[i - 1u], ce2 = ve2[i - 1u]; robotcore::kinematics::PositionerIkSolutionPod pstep{};
        for (int s = 0; s < sub_n; ++s) { if (robotcore::kinematics::SolveConstrainedPositionerStep(eff_pos, v_norms[i], ce1, ce2, seg_dt / static_cast<double>(sub_n), ik_cfg, pstep) != robotcore::kinematics::PositionerStatus::OK || !pstep.within_limits) return jobs::MotionStatus::IK_FAILED; ce1 = pstep.e1_rad; ce2 = pstep.e2_rad; }
        ve1[i] = ce1; ve2[i] = ce2; max_grav = std::max(max_grav, pstep.residual_rad * (180.0 / kPi));
    }
    auto eval_rtcp_target = [&](double s_mm, double& out_e1, double& out_e2, FkTransform& out_base_tf) noexcept -> bool {
        const double sc_mm = std::clamp(s_mm, 0.0, total_len); std::size_t sg = 0; while (sg + 2u < pts.size() && cum_s[sg + 1u] < sc_mm) ++sg;
        const double ds = std::max(1e-9, cum_s[sg + 1u] - cum_s[sg]), f = std::clamp((sc_mm - cum_s[sg]) / ds, 0.0, 1.0), uf = f * f * f * (10.0 - 15.0 * f + 6.0 * f * f);
        out_e1 = ve1[sg] + uf * (ve1[sg + 1u] - ve1[sg]); out_e2 = ve2[sg] + uf * (ve2[sg + 1u] - ve2[sg]);
        std::array<double, 3> p_wp{pts[sg][0] + f * (pts[sg + 1u][0] - pts[sg][0]), pts[sg][1] + f * (pts[sg + 1u][1] - pts[sg][1]), pts[sg][2] + f * (pts[sg + 1u][2] - pts[sg][2])};
        if (weave.pattern != welding::WeavePattern::NONE && weave.amplitude_mm > 1e-9 && weave.wavelength_mm > 1e-6) {
            const double w = std::max(1e-3, std::min(0.25 * total_len, 0.5 * weave.wavelength_mm)), r = std::clamp(std::min(sc_mm, total_len - sc_mm) / w, 0.0, 1.0), env = r * r * r * (10.0 - 15.0 * r + 6.0 * r * r), ph = 2.0 * kPi * (sc_mm / weave.wavelength_mm);
            double dy = std::sin(ph), dx = (weave.pattern == welding::WeavePattern::CIRCULAR) ? 0.35 * (1.0 - std::cos(ph)) : ((weave.pattern == welding::WeavePattern::FIGURE8) ? weave.figure8_ratio * std::sin(2.0 * ph) : ((weave.pattern == welding::WeavePattern::CRESCENT) ? 0.25 * std::sin(ph) * std::sin(ph) : 0.0));
            if (weave.pattern == welding::WeavePattern::TRIANGULAR || weave.pattern == welding::WeavePattern::LINEAR) dy = (8.0 / (kPi * kPi)) * (std::sin(ph) - (1.0 / 9.0) * std::sin(3.0 * ph));
            for (int a = 0; a < 3; ++a) p_wp[a] += weave.amplitude_mm * env * (dy * (v_sf[sg].binormal[a] + uf * (v_sf[sg + 1u].binormal[a] - v_sf[sg].binormal[a])) + dx * (v_sf[sg].tangent[a] + uf * (v_sf[sg + 1u].tangent[a] - v_sf[sg].tangent[a])));
        }
        const auto q_wp = SlerpQuatWxyz(v_tp[sg].quat_wxyz, v_tp[sg + 1u].quat_wxyz, uf); FkTransform wp_tf{};
        return robotcore::kinematics::PoseToFkTransform(p_wp[0], p_wp[1], p_wp[2], q_wp[0], q_wp[1], q_wp[2], q_wp[3], wp_tf) && robotcore::kinematics::TransformWorkpiecePoseToRobotBase(eff_pos, kId4, wp_tf, out_e1, out_e2, out_base_tf) == robotcore::kinematics::PositionerStatus::OK;
    };
    std::array<FkTransform, 5> chk_b{}; double d_e1 = 0.0, d_e2 = 0.0; for (int m = 0; m < 5; ++m) if (!eval_rtcp_target(total_len * (0.25 * m), d_e1, d_e2, chk_b[m])) return jobs::MotionStatus::IK_FAILED;
    const std::array<double, 6> ref6{start_q11[0], start_q11[1], start_q11[2], start_q11[3], start_q11[4], start_q11[5]};
    robotcore::kinematics::WeldingPieperIkResult wik0{}; const bool has_wik0 = (robotcore::kinematics::SolveWeldingPieperIk6(pkg.kinematics, chk_b[0], sc.tcp_xyz_mm, sc.tcp_rpy_rad, ref6, wik0, 0.1) == robotcore::kinematics::PieperIkStatus::OK && wik0.valid);
    std::vector<double> psi_cands; if (has_wik0) psi_cands.push_back(wik0.psi_rad); for (int ps = -6; ps <= 6; ++ps) psi_cands.push_back(ps * (kPi / 6.0));
    double best_cost = std::numeric_limits<double>::infinity(), best_psi = 0.0; std::array<double, 6> best_q0{}, best_qend{}; bool found_psi = false;
    for (double psi : psi_cands) {
        FkTransform r0{}; robotcore::kinematics::PieperIkSolutionSet s0{};
        if (!robotcore::kinematics::RotateTargetAroundToolZ(chk_b[0], psi, r0) || robotcore::kinematics::SolvePieperIk6(pkg.kinematics, r0, sc.tcp_xyz_mm, sc.tcp_rpy_rad, s0, &ref6) != robotcore::kinematics::PieperIkStatus::OK) continue;
        for (uint8_t b = 0; b < s0.count; ++b) {
            if (!s0.solutions[b].valid) continue;
            auto qcur = s0.solutions[b].q; double cost = ((has_wik0 && std::fabs(psi - wik0.psi_rad) < 1e-9) ? -0.05 : 0.0) + ((qcur[4] * ref6[4] < 0.0) ? 8.0 : 0.0); bool ok = true;
            for (std::size_t j = 0; j < 6u; ++j) { if (qcur[j] < sc.q_min[j] || qcur[j] > sc.q_max[j]) ok = false; const double d = qcur[j] - ref6[j]; cost += d * d; }
            for (int m = 1; ok && m < 5; ++m) {
                FkTransform rm{}; robotcore::kinematics::PieperIkSolutionSet sm{}; robotcore::kinematics::PieperIkSolution sl{};
                if (!robotcore::kinematics::RotateTargetAroundToolZ(chk_b[m], psi, rm) || robotcore::kinematics::SolvePieperIk6(pkg.kinematics, rm, sc.tcp_xyz_mm, sc.tcp_rpy_rad, sm, &qcur) != robotcore::kinematics::PieperIkStatus::OK || robotcore::kinematics::SelectNearestPieperSolution(sm, qcur, sl) != robotcore::kinematics::PieperIkStatus::OK) { ok = false; break; }
                for (std::size_t j = 0; j < 6u; ++j) { if (sl.q[j] < sc.q_min[j] || sl.q[j] > sc.q_max[j] || std::fabs(sl.q[j] - qcur[j]) > 1.2) ok = false; cost += 0.1 * (sl.q[j] - qcur[j]) * (sl.q[j] - qcur[j]); }
                qcur = sl.q;
            }
            if (ok && cost < best_cost) { best_cost = cost; best_psi = psi; best_q0 = s0.solutions[b].q; best_qend = qcur; found_psi = true; }
        }
    }
    if (!found_psi) return jobs::MotionStatus::IK_FAILED;
    robotcore::kinematics::WristSingularityPlan wrist_plan{}; if (robotcore::kinematics::PrepareWristSingularityAdaptive(best_q0, best_qend, wrist_plan) != robotcore::kinematics::WristSingularityStatus::OK) return jobs::MotionStatus::PLAN_FAILED;
    const double vr = is_t1_mode ? jobs::MotionSimRunner::kManualT1MaxScale : 0.90, ar = is_t1_mode ? 0.50 : 0.75;
    robotcore::trajectory::JointMotionCapN cap_n{}; for (std::size_t j = 0; j < 8u; ++j) { cap_n.qd_max_rad_s[j] = vr * sc.qd_max[j]; cap_n.qdd_max_rad_s2[j] = ar * sc.qdd_max[j]; }
    robotcore::trajectory::JointMotionLimitsN lim_n{}; if (robotcore::trajectory::BuildJointMotionLimitsN(sc, pkg.motion.all_max_jerk_rad_s3, lim_n, &cap_n) != robotcore::trajectory::LimitsStatus::OK) return jobs::MotionStatus::INVALID_CONFIG;
    std::array<double, 11> seam_q0{best_q0[0], best_q0[1], best_q0[2], best_q0[3], best_q0[4], best_q0[5], ve1[0], ve2[0], 0, 0, 0};
    MultiAxisStepTrajectory app{{}, {}, start_q11, sc.cycle_ns, 8, is_t1_mode, true}; double diff0 = 0.0, app_max_vtcp = 0.0;
    for (std::size_t j = 0; j < 8u; ++j) diff0 = std::max(diff0, std::fabs(start_q11[j] - seam_q0[j]));
    if (diff0 > 1e-7) {
        double app_scale = 0.90; bool app_ok = false;
        for (int a_it = 0; a_it < 6; ++a_it) {
            app.q_steps.clear(); app.qd_steps.clear(); robotcore::trajectory::JointPtpNPlan ptp{};
            if (robotcore::trajectory::PlanJointPtpN(lim_n, {start_q11, seam_q0, app_scale, 8, {}}, ptp) != robotcore::trajectory::PtpNPlanStatus::OK || ptp.num_steps > kMaxSteps / 2u) return jobs::MotionStatus::PLAN_FAILED;
            auto pq = start_q11; std::array<double, 11> pqd{}, end_qd{}; FkTransform pfk{}; double app_vtcp = 0.0; bool kin_ok = true;
            if (!robotcore::kinematics::ComputeForwardKinematics(pkg.kinematics, {pq[0], pq[1], pq[2], pq[3], pq[4], pq[5]}, sc.tcp_xyz_mm, sc.tcp_rpy_rad, pfk) || !CheckPoseFkSafety(sc, pfk)) return jobs::MotionStatus::SAFETY_REJECTED;
            for (uint64_t s = 1; s <= ptp.num_steps; ++s) {
                robotcore::trajectory::JointPtpNSample smp{}; if (robotcore::trajectory::SampleJointPtpN(ptp, std::min(ptp.total_duration, static_cast<double>(s) * dt_s), smp) != robotcore::trajectory::SampleStatus::OK) return jobs::MotionStatus::PLAN_FAILED;
                std::array<double, 11> qd{}; for (std::size_t j = 0; j < 8u; ++j) { qd[j] = (smp.q[j] - pq[j]) / dt_s; if (std::fabs(qd[j]) > 0.95 * sc.qd_max[j] || std::fabs(qd[j] - pqd[j]) > 0.92 * sc.qdd_max[j] * dt_s) kin_ok = false; }
                FkTransform fk{}; if (!robotcore::kinematics::ComputeForwardKinematics(pkg.kinematics, {smp.q[0], smp.q[1], smp.q[2], smp.q[3], smp.q[4], smp.q[5]}, sc.tcp_xyz_mm, sc.tcp_rpy_rad, fk) || !CheckPoseFkSafety(sc, fk)) return jobs::MotionStatus::SAFETY_REJECTED;
                app_vtcp = std::max(app_vtcp, std::hypot(fk[3] - pfk[3], std::hypot(fk[7] - pfk[7], fk[11] - pfk[11])) / dt_s); app.q_steps.push_back(smp.q); app.qd_steps.push_back(qd); pq = smp.q; pqd = qd; pfk = fk;
            }
            for (std::size_t j = 0; j < 8u; ++j) { end_qd[j] = (seam_q0[j] - pq[j]) / dt_s; if (std::fabs(seam_q0[j] - pq[j]) > 1e-4 || std::fabs(end_qd[j]) > 0.50 * sc.qdd_max[j] * dt_s || std::fabs(end_qd[j] - pqd[j]) > 0.92 * sc.qdd_max[j] * dt_s) kin_ok = false; }
            if (!kin_ok || app_vtcp > 0.95 * max_tcp) { app_scale = std::max(0.02, app_scale * std::min(0.75, (0.88 * max_tcp) / std::max(1.0, app_vtcp))); continue; }
            app.q_steps.push_back(seam_q0); app.qd_steps.push_back(end_qd); app.q_steps.push_back(seam_q0); app.qd_steps.push_back({}); app_max_vtcp = app_vtcp; app_ok = true; break;
        }
        if (!app_ok) return jobs::MotionStatus::PLAN_FAILED;
    }
    auto eff_sc = sc; eff_sc.strictness = robotcore::safety::Strictness::HARD_REJECT; if (is_t1_mode && eff_sc.check_process) eff_sc.travel_speed_max_mm_s = std::min(eff_sc.travel_speed_max_mm_s, kIsoT1MaxTcpMmS);
    double v_eff = std::min(travel_speed_mm_s, 0.90 * max_tcp), a_eff = std::max(20.0, 2.5 * v_eff), j_eff = std::max(120.0, 8.0 * a_eff);
    if (wrist_plan.active && total_len > 1e-6) {
        const double k4 = std::fabs(wrist_plan.end_j4_rad - wrist_plan.start_j4_rad) / total_len, k6 = std::fabs(wrist_plan.end_j6_rad - wrist_plan.start_j6_rad) / total_len;
        if (k4 > 1e-9) { v_eff = std::min(v_eff, 0.75 * sc.qd_max[3] / k4); a_eff = std::min(a_eff, 0.65 * sc.qdd_max[3] / k4); }
        if (k6 > 1e-9) { v_eff = std::min(v_eff, 0.75 * sc.qd_max[5] / k6); a_eff = std::min(a_eff, 0.65 * sc.qdd_max[5] / k6); }
    }
    for (int att = 0; att < 6; ++att) {
        robotcore::trajectory::DoubleSScalarPlan sp{}; if (robotcore::trajectory::PlanRestToRest({0.0, total_len, v_eff, a_eff, j_eff}, sp) != robotcore::trajectory::PlanStatus::OK || sp.total_duration <= 0.0) return jobs::MotionStatus::PLAN_FAILED;
        const std::size_t n_st = static_cast<std::size_t>(std::ceil(sp.total_duration / dt_s)); if (app.q_steps.size() + n_st + 2u > kMaxSteps) return jobs::MotionStatus::PLAN_FAILED;
        MultiAxisStepTrajectory cand = app; const std::size_t seam_s = cand.q_steps.size(); cand.q_steps.reserve(seam_s + n_st + 2u); cand.qd_steps.reserve(seam_s + n_st + 2u);
        auto prev_q = seam_q0; std::array<double, 11> prev_qd{}; std::array<double, 6> seed6 = best_q0; double max_vtcp = app_max_vtcp, ratio = 1.0; std::size_t wrist_steps = 0;
        FkTransform prev_fk{}; if (!robotcore::kinematics::ComputeForwardKinematics(pkg.kinematics, seed6, sc.tcp_xyz_mm, sc.tcp_rpy_rad, prev_fk) || !CheckPoseFkSafety(eff_sc, prev_fk)) return jobs::MotionStatus::SAFETY_REJECTED;
        for (std::size_t k = 1; k <= n_st; ++k) {
            robotcore::trajectory::DoubleSScalarSample ss{}; if (robotcore::trajectory::Sample(sp, std::min(sp.total_duration, static_cast<double>(k) * dt_s), ss) != robotcore::trajectory::SampleStatus::OK) return jobs::MotionStatus::PLAN_FAILED;
            double e1_k = 0.0, e2_k = 0.0; FkTransform base_tf{}, rtk{}, fk{}; robotcore::kinematics::PieperIkSolutionSet iks{}; robotcore::kinematics::PieperIkSolution sol{};
            if (!eval_rtcp_target(ss.q, e1_k, e2_k, base_tf) || !robotcore::kinematics::RotateTargetAroundToolZ(base_tf, best_psi, rtk) || robotcore::kinematics::SolvePieperIk6(pkg.kinematics, rtk, sc.tcp_xyz_mm, sc.tcp_rpy_rad, iks, &seed6) != robotcore::kinematics::PieperIkStatus::OK || robotcore::kinematics::SelectNearestPieperSolution(iks, seed6, sol) != robotcore::kinematics::PieperIkStatus::OK) return jobs::MotionStatus::IK_FAILED;
            seed6 = sol.q; const double u_s = std::clamp(ss.q / total_len, 0.0, 1.0); if (robotcore::kinematics::ShouldApplyWristOverride(wrist_plan, u_s)) ++wrist_steps;
            if (robotcore::kinematics::ApplyWristSingularityOverride(wrist_plan, u_s, sol.q) != robotcore::kinematics::WristSingularityStatus::OK) return jobs::MotionStatus::PLAN_FAILED;
            std::array<double, 11> nq{sol.q[0], sol.q[1], sol.q[2], sol.q[3], sol.q[4], sol.q[5], e1_k, e2_k, 0, 0, 0}, nqd{};
            for (std::size_t j = 0; j < 8u; ++j) { if (nq[j] < sc.q_min[j] || nq[j] > sc.q_max[j]) return jobs::MotionStatus::IK_FAILED; nqd[j] = (nq[j] - prev_q[j]) / dt_s; ratio = std::max({ratio, std::fabs(nqd[j]) / (0.90 * sc.qd_max[j]), std::sqrt(std::fabs(nqd[j] - prev_qd[j]) / (0.85 * sc.qdd_max[j] * dt_s))}); }
            if (!robotcore::kinematics::ComputeForwardKinematics(pkg.kinematics, sol.q, sc.tcp_xyz_mm, sc.tcp_rpy_rad, fk) || !CheckPoseFkSafety(eff_sc, fk)) return jobs::MotionStatus::SAFETY_REJECTED;
            const double sv = std::hypot(fk[3] - prev_fk[3], std::hypot(fk[7] - prev_fk[7], fk[11] - prev_fk[11])) / dt_s;
            max_vtcp = std::max(max_vtcp, sv); ratio = std::max(ratio, sv / (0.95 * max_tcp)); prev_fk = fk; prev_q = nq; prev_qd = nqd; cand.q_steps.push_back(nq); cand.qd_steps.push_back(nqd);
        }
        for (std::size_t j = 0; j < 8u; ++j) ratio = std::max(ratio, std::sqrt(std::fabs(prev_qd[j]) / (0.85 * sc.qdd_max[j] * dt_s)));
        if (ratio > 1.0) { const double d = 1.08 * ratio; v_eff = std::max(1.0, v_eff / d); a_eff = std::max(5.0, a_eff / (d * d)); j_eff = std::max(25.0, j_eff / (d * d * d)); continue; }
        cand.q_steps.push_back(prev_q); cand.qd_steps.push_back({}); const std::size_t seam_e = cand.q_steps.size() - 1u;
        robotcore::rt::RtCycle rt_cycle(eff_sc); auto cur_q = cand.start_q; std::array<double, 11> cur_qd{}; uint64_t ts_ns = 10000000ULL; uint32_t seq = 0; bool rt_ok = true; uint16_t vcode = RT_V_NONE;
        for (std::size_t k = 0; k < cand.q_steps.size(); ++k) {
            ts_ns += eff_sc.cycle_ns; ++seq;
            RtCommandV1 cmd{}; cmd.header = {RT_MAGIC_V1, RT_ABI_VERSION_V1, sizeof(cmd), 0}; cmd.seq = seq; cmd.opcode = RT_OP_SETPOINT; cmd.ts_ns = ts_ns; cmd.override_pct = 1.0f;
            RtFeedbackV1 fb{}; fb.header = {RT_MAGIC_V1, RT_ABI_VERSION_V1, sizeof(fb), 0}; fb.seq = seq; fb.status_flags = RT_STATUS_RUNNING; fb.ts_ns = ts_ns;
            for (std::size_t j = 0; j < 8u; ++j) { cmd.q[j] = cand.q_steps[k][j]; cmd.qd[j] = cand.qd_steps[k][j]; fb.q[j] = cur_q[j]; fb.qd[j] = cur_qd[j]; }
            const auto prep = rt_cycle.Prepare(cmd, fb, ts_ns);
            if (!prep.publish || prep.safety.verdict != RT_VERDICT_ACCEPT) { rt_ok = false; vcode = prep.safety.violation_code; break; }
            for (std::size_t j = 0; j < 8u; ++j) { cur_q[j] = prep.command.q[j]; cur_qd[j] = prep.command.qd[j]; }
        }
        if (!rt_ok) { if (att < 5 && (vcode == RT_V_VELOCITY || vcode == RT_V_ACCELERATION || vcode == RT_V_PROCESS)) { v_eff = std::max(1.0, 0.80 * v_eff); a_eff = std::max(5.0, 0.64 * a_eff); j_eff = std::max(25.0, 0.51 * j_eff); continue; } return jobs::MotionStatus::SAFETY_REJECTED; }
        CollisionReport crep{CollisionVerdict::CLEAR, "", 0, -1, 0.0};
        if (optional_scene != nullptr) { crep = CheckRtcpTrajectoryCollisionFree(pkg, tool, eff_pos, cand, seam_s, seam_e, *optional_scene, now_ns, col_cfg); if (crep.verdict != CollisionVerdict::CLEAR) { out.collision = crep; return jobs::MotionStatus::PLAN_FAILED; } }
        out = {std::move(cand), seam_s, seam_e, max_grav, max_vtcp, crep, wrist_steps}; return jobs::MotionStatus::OK;
    }
    return jobs::MotionStatus::PLAN_FAILED;
}
}  // namespace robotcontroller::planning

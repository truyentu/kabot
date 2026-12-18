#include "BurstTrajectoryBuildersInternal.hpp"
#include "robotcontroller/adapters/WeldJobAdapter.hpp"
#include "robotcontroller/planning/NdofCellSupport.hpp"
#include "robotcontroller/welding/WeldProcessController.hpp"
#include <robotcore/kinematics/AnalyticalPieperIK.hpp>
#include <robotcore/trajectory/CartesianInterpolator.hpp>
#include <robotcore/trajectory/CartesianSplineInterpolator.hpp>
#include <robotcore/trajectory/JointSplinePlannerN.hpp>
#include <robotcore/trajectory/VelocityLookAhead.hpp>
#include <algorithm>
#include <cmath>
#include <limits>
namespace robotcontroller::exec::detail {
namespace {
using namespace robotcore::kinematics; using namespace robotcore::trajectory;
using Stage = BurstPreflightStage; using St = BurstPreflightStatus; using Vec3 = std::array<double, 3>; using Quat4 = std::array<double, 4>;
constexpr double kPi = 3.14159265358979323846; constexpr std::size_t kMaxBurstSamples = 32768u;
double Norm3(const Vec3& a) noexcept { return std::hypot(a[0], std::hypot(a[1], a[2])); } double Dot3(const Vec3& a, const Vec3& b) noexcept { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
Vec3 Sub3(const Vec3& a, const Vec3& b) noexcept { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; } std::size_t StepsForDur(double dur, double dt) noexcept { return std::max<std::size_t>(2u, static_cast<std::size_t>(std::ceil(std::max(dt, dur) / dt)) + 1u); }
bool ValidQ11(const std::array<double, 11>& a, int nj) noexcept { for (int i = 0; i < 11; ++i) if (!std::isfinite(a[static_cast<std::size_t>(i)]) || (i >= nj && std::fabs(a[static_cast<std::size_t>(i)]) > 1.0e-9)) return false; return true; }
St Fail(PreflightError& e, Stage stg, St st, const SourceSpanPod& sp, const char* code, const std::string& det, uint64_t mask = 0ULL) { e = {stg, st, sp, code, det, mask}; return st; }
FkTransform MulSe3(const FkTransform& a, const FkTransform& b) noexcept { FkTransform c{}; for (int r = 0; r < 4; ++r) for (int col = 0; col < 4; ++col) for (int k = 0; k < 4; ++k) c[4 * r + col] += a[4 * r + k] * b[4 * k + col]; return c; }
FkTransform InvSe3(const FkTransform& t) noexcept { return {t[0], t[4], t[8], -(t[0] * t[3] + t[4] * t[7] + t[8] * t[11]), t[1], t[5], t[9], -(t[1] * t[3] + t[5] * t[7] + t[9] * t[11]), t[2], t[6], t[10], -(t[2] * t[3] + t[6] * t[7] + t[10] * t[11]), 0, 0, 0, 1}; }
void ExtractRpy(const FkTransform& tf, Vec3& xyz, Vec3& rpy) noexcept { xyz = {tf[3], tf[7], tf[11]}; const double cp = std::hypot(tf[0], tf[4]), p = std::atan2(-tf[8], cp); rpy = (cp > 1.0e-7) ? Vec3{std::atan2(tf[9], tf[10]), p, std::atan2(tf[4], tf[0])} : Vec3{0.0, p, std::atan2(-tf[1], tf[5])}; }
Quat4 FkToQuat(const FkTransform& t) noexcept {
    const double tr = t[0] + t[5] + t[10]; Quat4 q{};
    if (tr > 0.0) { const double s = std::sqrt(tr + 1.0) * 2.0; q = {0.25 * s, (t[9] - t[6]) / s, (t[2] - t[8]) / s, (t[4] - t[1]) / s}; } else if (t[0] > t[5] && t[0] > t[10]) { const double s = std::sqrt(1.0 + t[0] - t[5] - t[10]) * 2.0; q = {(t[9] - t[6]) / s, 0.25 * s, (t[1] + t[4]) / s, (t[2] + t[8]) / s}; }
    else if (t[5] > t[10]) { const double s = std::sqrt(1.0 + t[5] - t[0] - t[10]) * 2.0; q = {(t[2] - t[8]) / s, (t[1] + t[4]) / s, 0.25 * s, (t[6] + t[9]) / s}; } else { const double s = std::sqrt(1.0 + t[10] - t[0] - t[5]) * 2.0; q = {(t[4] - t[1]) / s, (t[2] + t[8]) / s, (t[6] + t[9]) / s, 0.25 * s}; }
    const double n = std::hypot(std::hypot(q[0], q[1]), std::hypot(q[2], q[3])); return (n > 1.0e-12) ? Quat4{q[0] / n, q[1] / n, q[2] / n, q[3] / n} : Quat4{1, 0, 0, 0};
}
Quat4 RpyToQuat(const Vec3& r) noexcept { const double cr = std::cos(0.5 * r[0]), sr = std::sin(0.5 * r[0]), cp = std::cos(0.5 * r[1]), sp = std::sin(0.5 * r[1]), cy = std::cos(0.5 * r[2]), sy = std::sin(0.5 * r[2]); return {cy * cp * cr + sy * sp * sr, cy * cp * sr - sy * sp * cr, cy * sp * cr + sy * cp * sr, sy * cp * cr - cy * sp * sr}; }
FkTransform PoseToTf(const CartesianPose& p) noexcept { FkTransform tf{}; (void)PoseToFkTransform(p.xyz_mm[0], p.xyz_mm[1], p.xyz_mm[2], p.quat_wxyz[0], p.quat_wxyz[1], p.quat_wxyz[2], p.quat_wxyz[3], tf, 1.0e-3); return tf; }
FkTransform MakeTf(const Vec3& p, const Vec3& r) noexcept { return PoseToTf({p, RpyToQuat(r)}); }
bool ComputeWorkpieceAndTrackTf(const BurstWorkcellRuntime& rt, const std::array<double, 11>& q, FkTransform& out_wp, FkTransform* out_trk = nullptr) noexcept {
    FkTransform wp_f{}, w_f{}, a_f{}; NdofJacobian6x11 jr{};
    if (ComputeNdofWorkcellRelativeFkAndJacobian(rt.chain, q, {0, 0, 0}, {0, 0, 0}, wp_f, jr, &w_f) != NdofStatus::OK) return false;
    out_wp = MulSe3(w_f, InvSe3(wp_f)); if (out_trk == nullptr) return true;
    if (rt.track_dof <= 0) { *out_trk = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1}; return true; }
    if (ComputeNdofArmFk(rt.chain, q, {0, 0, 0}, {0, 0, 0}, a_f) != NdofStatus::OK) return false; *out_trk = MulSe3(w_f, InvSe3(a_f)); return true;
}
double SpeedCap(const BurstWorkcellRuntime& rt) noexcept { return rt.is_t1 ? (rt.sc_tool.check_process ? std::min(247.0, rt.sc_tool.travel_speed_max_mm_s * 0.94) : 247.0) : (rt.sc_tool.check_process ? (rt.sc_tool.travel_speed_max_mm_s * 0.95) : 2000.0); }
double ExtDurForMove(const BurstWorkcellRuntime& rt, const std::array<double, 11>& a, const std::array<double, 11>& b, double vs) noexcept { double d = 0.0; for (int e = 0; e < rt.ext_dof; ++e) { const auto u = static_cast<std::size_t>(rt.arm_dof + e); const double dq = std::fabs(b[u] - a[u]); if (dq <= 1.0e-9) continue; d = std::max({d, 1.875 * dq / std::max(1.0e-6, 0.90 * rt.jlim.qd_max_rad_s[u] * vs), std::sqrt(5.774 * dq / std::max(1.0e-6, 0.88 * rt.jlim.qdd_max_rad_s2[u] * vs * vs))}); } return d; }
std::array<double, 11> InterpExtQ(const BurstWorkcellRuntime& rt, const std::array<double, 11>& a, const std::array<double, 11>& b, double uf) noexcept { std::array<double, 11> q = a; for (int e = 0; e < rt.ext_dof; ++e) { const auto u = static_cast<std::size_t>(rt.arm_dof + e); q[u] = a[u] + uf * (b[u] - a[u]); } return q; }
void CopyExtTarget(const BurstWorkcellRuntime& rt, const MotionSegmentIr& seg, uint8_t ign, std::array<double, 11>& io_ext) noexcept { if (seg.has_ext_axes) for (int e = 0; e < rt.ext_dof; ++e) if ((ign & static_cast<uint8_t>(1u << e)) == 0u) io_ext[static_cast<std::size_t>(rt.arm_dof + e)] = seg.target_q_rad[static_cast<std::size_t>(rt.arm_dof + e)]; }
bool ComputeTfRt(const BurstWorkcellRuntime& rt, const std::array<double, 11>& q, bool use_rtcp, FkTransform& out_tf, FkTransform* out_w = nullptr) noexcept {
    if (use_rtcp && rt.ext_dof > 0) { NdofJacobian6x11 jr{}; return ComputeNdofWorkcellRelativeFkAndJacobian(rt.chain, q, rt.sc_tool.tcp_xyz_mm, rt.sc_tool.tcp_rpy_rad, out_tf, jr, out_w) == NdofStatus::OK; }
    if (rt.use_pieper_6r) { const bool ok = ComputeForwardKinematics(rt.pkg->kinematics, {q[0], q[1], q[2], q[3], q[4], q[5]}, rt.sc_tool.tcp_xyz_mm, rt.sc_tool.tcp_rpy_rad, out_tf); if (ok && out_w) *out_w = out_tf; return ok; }
    FkTransform wp{}; NdofJacobian6x11 jr{}; if (ComputeNdofWorkcellRelativeFkAndJacobian(rt.chain, q, rt.sc_tool.tcp_xyz_mm, rt.sc_tool.tcp_rpy_rad, wp, jr, &out_tf) != NdofStatus::OK) return false; if (out_w) *out_w = out_tf; return true;
}
bool ComputeTcpPoseRt(const BurstWorkcellRuntime& rt, const std::array<double, 11>& q, bool use_rtcp, CartesianPose& out_pose) noexcept { FkTransform tf{}; if (!ComputeTfRt(rt, q, use_rtcp, tf)) return false; out_pose = {{tf[3], tf[7], tf[11]}, FkToQuat(tf)}; return true; }
bool AccumTcpRatio(const BurstWorkcellRuntime& rt, const std::array<double, 11>& q, bool er, Vec3& pb, Vec3& pw, bool step, double& io_cs, double& io_mtr) noexcept {
    Vec3 cb{}, cw{}; if (!ComputeBaseAndWpPositionsRt(rt, q, er, cb, cw)) return false;
    if (step) { const double db = Norm3(Sub3(cb, pb)), dw = er ? Norm3(Sub3(cw, pw)) : db, vb = db / rt.dt, vw = dw / rt.dt; io_cs += db; if (rt.is_t1) io_mtr = std::max(io_mtr, std::max(vb, vw) / 245.0); if (rt.sc_tool.check_process && rt.sc_tool.travel_speed_max_mm_s > 0.0) io_mtr = std::max(io_mtr, vb / (0.94 * rt.sc_tool.travel_speed_max_mm_s)); } pb = cb; pw = cw; return true;
}
template <typename SolPtr>
St PickNearestArm(const BurstWorkcellRuntime& rt, SolPtr sols, uint8_t cnt, int dof, bool is_ptp, const std::array<double, 11>& seed, std::array<double, 11>& out_q, double max_step = 1.0e9) noexcept {
    double best_c = 1.0e9, best_r = 1.0e9; bool found = false;
    for (uint8_t b = 0; b < cnt && b < 8u; ++b) {
        if (!sols[b].valid) continue; double c = 0.0, r = 0.0; bool ok = true;
        for (int j = 0; j < dof; ++j) { const auto u = static_cast<std::size_t>(j); const double qv = sols[b].q[u]; if (!std::isfinite(qv) || qv < rt.sc_tool.q_min[u] - 1.0e-5 || qv > rt.sc_tool.q_max[u] + 1.0e-5) { ok = false; break; } const double dq = std::fabs(qv - seed[u]); c = std::max(c, dq); if ((rt.pris_mask & static_cast<uint16_t>(1u << j)) == 0u) r = std::max(r, dq); }
        if (ok && c < best_c && c <= max_step) { best_c = c; best_r = r; found = true; for (int j = 0; j < dof; ++j) { const auto u = static_cast<std::size_t>(j); out_q[u] = std::clamp(sols[b].q[u], rt.sc_tool.q_min[u], rt.sc_tool.q_max[u]); } }
    }
    return (found && (is_ptp || best_r <= 2.4)) ? St::OK : St::IK_UNREACHABLE_OR_DISCONTINUOUS;
}
bool PolishSe3Ik(const BurstWorkcellRuntime& rt, bool wc, const FkTransform& tgt, std::array<double, 11>& q, int max_it = 6) noexcept {
    if ((wc ? rt.chain : rt.arm_only_chain).task_mask != TaskSpaceMask::SE3_6DOF) return false;
    const int n = wc ? rt.nj : rt.arm_dof; std::array<double, 11> cur = q;
    for (int it = 0; it <= max_it; ++it) {
        FkTransform tf{}; NdofJacobian6x11 jr{};
        if ((wc ? ComputeNdofWorkcellRelativeFkAndJacobian(rt.chain, cur, rt.sc_tool.tcp_xyz_mm, rt.sc_tool.tcp_rpy_rad, tf, jr) : ComputeNdofArmJacobian(rt.arm_only_chain, cur, rt.sc_tool.tcp_xyz_mm, rt.sc_tool.tcp_rpy_rad, jr, &tf)) != NdofStatus::OK) return false;
        double e[6]{(tgt[3] - tf[3]) * 1e-3, (tgt[7] - tf[7]) * 1e-3, (tgt[11] - tf[11]) * 1e-3, 0, 0, 0}, re[9]{};
        for (int r = 0; r < 3; ++r) for (int c = 0; c < 3; ++c) re[3 * r + c] = tgt[4 * r] * tf[4 * c] + tgt[4 * r + 1] * tf[4 * c + 1] + tgt[4 * r + 2] * tf[4 * c + 2];
        const Vec3 v{0.5 * (re[7] - re[5]), 0.5 * (re[2] - re[6]), 0.5 * (re[3] - re[1])};
        const double sv = Norm3(v), cv = std::clamp(0.5 * (re[0] + re[4] + re[8] - 1.0), -1.0, 1.0), th = std::atan2(sv, cv), ks = (sv > 1e-12) ? (th / sv) : 1.0, pe = Norm3({e[0], e[1], e[2]}) * 1000.0;
        e[3] = v[0] * ks; e[4] = v[1] * ks; e[5] = v[2] * ks;
        if (pe <= 1.0e-8 && th <= 1.0e-10) { q = cur; return true; } if (it == max_it) { if (pe <= 1.0e-6 && th <= 1.0e-8) { q = cur; return true; } return false; } if (it == 0 && (pe > 15.0 || th > 0.25)) return false;
        double Js[6][11]{}, A[6][6]{}, L[6][6]{}, y[6]{}, z[6]{}, mdq = 0.0;
        for (int c = 0; c < n; ++c) { for (int r = 0; r < 3; ++r) Js[r][c] = jr[11u * r + c] * 1e-3; for (int r = 3; r < 6; ++r) Js[r][c] = jr[11u * r + c]; }
        for (int r = 0; r < 6; ++r) for (int c = 0; c <= r; ++c) { double s = (r == c) ? 1.0e-10 : 0.0; for (int j = 0; j < n; ++j) s += ((wc && j >= rt.arm_dof) ? 0.35 : 1.0) * Js[r][j] * Js[c][j]; A[r][c] = A[c][r] = s; }
        for (int r = 0; r < 6; ++r) for (int c = 0; c <= r; ++c) { double s = A[r][c]; for (int k = 0; k < c; ++k) s -= L[r][k] * L[c][k]; if (r == c) { if (!(s > 1e-18)) return false; L[r][r] = std::sqrt(s); } else L[r][c] = s / L[c][c]; }
        for (int r = 0; r < 6; ++r) { double s = e[r]; for (int k = 0; k < r; ++k) s -= L[r][k] * z[k]; z[r] = s / L[r][r]; } for (int r = 5; r >= 0; --r) { double s = z[r]; for (int k = r + 1; k < 6; ++k) s -= L[k][r] * y[k]; y[r] = s / L[r][r]; }
        for (int j = 0; j < n; ++j) { double dq = 0.0; const double w = (wc && j >= rt.arm_dof) ? 0.35 : 1.0; for (int r = 0; r < 6; ++r) dq += w * Js[r][j] * y[r]; const auto u = static_cast<std::size_t>(j); if (!std::isfinite(dq) || cur[u] + dq < rt.sc_tool.q_min[u] - 1e-5 || cur[u] + dq > rt.sc_tool.q_max[u] + 1e-5) return false; cur[u] = std::clamp(cur[u] + dq, rt.sc_tool.q_min[u], rt.sc_tool.q_max[u]); mdq = std::max(mdq, std::fabs(dq)); }
        if (mdq > 0.25) return false;
    } return false;
}
St SolveArmIkOnly(const BurstWorkcellRuntime& rt, const FkTransform& target_arm_tf, bool is_ptp, const std::array<double, 11>& seed_q, bool fast_warm, std::array<double, 11>& out_q) noexcept {
    if (rt.use_pieper_6r) { std::array<double, 6> s6{seed_q[0], seed_q[1], seed_q[2], seed_q[3], seed_q[4], seed_q[5]}; PieperIkSolutionSet pset{}; return (SolvePieperIk6(rt.pkg->kinematics, target_arm_tf, rt.sc_tool.tcp_xyz_mm, rt.sc_tool.tcp_rpy_rad, pset, &s6) == PieperIkStatus::OK && pset.count > 0u) ? PickNearestArm(rt, pset.solutions.data(), pset.count, 6, is_ptp, seed_q, out_q) : St::IK_UNREACHABLE_OR_DISCONTINUOUS; }
    std::array<double, 11> sa{}; for (int j = 0; j < rt.arm_dof; ++j) sa[static_cast<std::size_t>(j)] = seed_q[static_cast<std::size_t>(j)];
    if (fast_warm) { std::array<double, 11> pq = sa; if (PolishSe3Ik(rt, false, target_arm_tf, pq)) { out_q = pq; return St::OK; } NdofIkSolutionPod ws{}; if (SolveNdofWorkcellIk(rt.arm_only_chain, target_arm_tf, rt.sc_tool.tcp_xyz_mm, rt.sc_tool.tcp_rpy_rad, sa, ws) == NdofStatus::OK && PickNearestArm(rt, &ws, 1u, rt.arm_dof, is_ptp, sa, out_q, 0.35) == St::OK) { (void)PolishSe3Ik(rt, false, target_arm_tf, out_q); return St::OK; } }
    NdofIkSolutionSetPod ns{}; if (SolveNdofArmIk(rt.arm_only_chain, target_arm_tf, rt.sc_tool.tcp_xyz_mm, rt.sc_tool.tcp_rpy_rad, sa, ns) != NdofStatus::OK || ns.count == 0u || PickNearestArm(rt, ns.solutions.data(), ns.count, rt.arm_dof, is_ptp, sa, out_q) != St::OK) return St::IK_UNREACHABLE_OR_DISCONTINUOUS;
    (void)PolishSe3Ik(rt, false, target_arm_tf, out_q); return St::OK;
}
St SolveCartesianIkRt(const BurstWorkcellRuntime& rt, const FkTransform& target_tf, bool is_ptp, bool use_rtcp, bool has_ext, const std::array<double, 11>& ext_in, uint8_t ign_mask, const std::array<double, 11>& seed_q, bool fast_warm, std::array<double, 11>& out_q, const char*& out_code) noexcept {
    out_code = "CART_IK_UNREACHABLE"; std::array<double, 11> solved{}; const bool eff_rtcp = use_rtcp && (rt.ext_dof > 0);
    const uint8_t all_ext = (rt.ext_dof > 0) ? static_cast<uint8_t>((1u << rt.ext_dof) - 1u) : 0u, eff_ign = static_cast<uint8_t>(ign_mask & all_ext);
    if (eff_rtcp && !has_ext) {
        if (eff_ign != 0u && eff_ign != all_ext) { out_code = "RTCP_PARTIAL_EXT_IGNORE_UNSUPPORTED"; return St::INVALID_CONFIG; }
        if (eff_ign == 0u) {
            if (fast_warm) { solved = seed_q; if (PolishSe3Ik(rt, true, target_tf, solved)) { out_q = solved; return St::OK; } }
            NdofIkSolutionPod sol{}; if (SolveNdofWorkcellIk(rt.chain, target_tf, rt.sc_tool.tcp_xyz_mm, rt.sc_tool.tcp_rpy_rad, seed_q, sol) != NdofStatus::OK || PickNearestArm(rt, &sol, 1u, rt.nj, is_ptp, seed_q, solved) != St::OK) return St::IK_UNREACHABLE_OR_DISCONTINUOUS;
            (void)PolishSe3Ik(rt, true, target_tf, solved); out_q = solved; return St::OK;
        }
    }
    std::array<double, 11> q_ext = seed_q;
    for (int e = 0; e < rt.ext_dof; ++e) { const auto u = static_cast<std::size_t>(rt.arm_dof + e); const double qv = (has_ext && (eff_ign & static_cast<uint8_t>(1u << e)) == 0u) ? ext_in[u] : seed_q[u]; if (!std::isfinite(qv) || qv < rt.sc_tool.q_min[u] - 1.0e-5 || qv > rt.sc_tool.q_max[u] + 1.0e-5) return St::IK_UNREACHABLE_OR_DISCONTINUOUS; q_ext[u] = std::clamp(qv, rt.sc_tool.q_min[u], rt.sc_tool.q_max[u]); }
    FkTransform wp_tf{}, trk_tf{}, w_tf = target_tf;
    if (eff_rtcp || rt.track_dof > 0) { if (!ComputeWorkpieceAndTrackTf(rt, q_ext, wp_tf, rt.track_dof > 0 ? &trk_tf : nullptr)) return St::IK_UNREACHABLE_OR_DISCONTINUOUS; if (eff_rtcp) w_tf = MulSe3(wp_tf, target_tf); }
    if (SolveArmIkOnly(rt, (rt.track_dof > 0) ? MulSe3(InvSe3(trk_tf), w_tf) : w_tf, is_ptp, seed_q, fast_warm, solved) != St::OK) return St::IK_UNREACHABLE_OR_DISCONTINUOUS;
    for (int e = 0; e < rt.ext_dof; ++e) { const auto u = static_cast<std::size_t>(rt.arm_dof + e); solved[u] = q_ext[u]; } out_q = solved; return St::OK;
}
bool ResolveTargetPose(const BurstWorkcellRuntime& rt, const MotionSegmentIr& seg, const std::array<double, 11>& base_q, uint8_t ign, const CartesianPose& prev_p, CartesianPose& out_p) noexcept {
    if (seg.space == TargetSpaceKind::JOINT_RAD) {
        if (!ValidQ11(seg.target_q_rad, rt.nj)) return false;
        std::array<double, 11> qt{}; const bool rel = (seg.kind == MotionPrimitiveKind::PTP_REL || seg.kind == MotionPrimitiveKind::LIN_REL);
        for (int j = 0; j < rt.nj; ++j) { const auto u = static_cast<std::size_t>(j); qt[u] = (rel ? base_q[u] : 0.0) + seg.target_q_rad[u]; }
        for (int e = 0; e < rt.ext_dof; ++e) if ((ign & static_cast<uint8_t>(1u << e)) != 0u) qt[static_cast<std::size_t>(rt.arm_dof + e)] = base_q[static_cast<std::size_t>(rt.arm_dof + e)];
        return ComputeTcpPoseRt(rt, qt, seg.use_rtcp, out_p);
    }
    for (double v : seg.target_xyz_rpy_mm_rad) if (!std::isfinite(v)) return false;
    Vec3 xyz{seg.target_xyz_rpy_mm_rad[0], seg.target_xyz_rpy_mm_rad[1], seg.target_xyz_rpy_mm_rad[2]}, rpy{seg.target_xyz_rpy_mm_rad[3], seg.target_xyz_rpy_mm_rad[4], seg.target_xyz_rpy_mm_rad[5]};
    if (seg.kind == MotionPrimitiveKind::LIN_REL || seg.kind == MotionPrimitiveKind::PTP_REL) { Vec3 cx{}, cr{}; ExtractRpy(PoseToTf(prev_p), cx, cr); for (std::size_t a = 0; a < 3u; ++a) { xyz[a] += cx[a]; rpy[a] += cr[a]; } }
    out_p = {xyz, RpyToQuat(rpy)}; return true;
}
St ResolveCartKnotsAndPrecheck(const BurstWorkcellRuntime& rt, const std::vector<MotionSegmentIr>& segs, std::size_t s_i, std::size_t m, bool use_rtcp, bool has_ext, uint8_t ign, const std::array<double, 11>& cur_q, std::vector<CartesianPose>& poses, std::vector<std::array<double, 11>>& ext_k, PreflightError& out_err) {
    poses.resize(m + 1u); ext_k.assign(m + 1u, cur_q); std::array<double, 11> q_chk = cur_q;
    if (!ComputeTcpPoseRt(rt, cur_q, use_rtcp, poses[0])) return Fail(out_err, Stage::P1_IK_AND_WEAVE, St::IK_UNREACHABLE_OR_DISCONTINUOUS, segs[s_i].span, "CART_IK_UNREACHABLE", "start_fk_failed");
    for (std::size_t i = 0; i < m; ++i) {
        const auto& seg = segs[s_i + i]; const char* code = "CART_IK_UNREACHABLE"; std::array<double, 11> q_next{};
        if (!ResolveTargetPose(rt, seg, q_chk, ign, poses[i], poses[i + 1u])) return Fail(out_err, Stage::P1_IK_AND_WEAVE, St::IK_UNREACHABLE_OR_DISCONTINUOUS, seg.span, code, "non_finite_pose");
        ext_k[i + 1u] = ext_k[i]; CopyExtTarget(rt, seg, ign, ext_k[i + 1u]);
        if (const auto ik = SolveCartesianIkRt(rt, PoseToTf(poses[i + 1u]), true, use_rtcp, has_ext, ext_k[i + 1u], ign, q_chk, false, q_next, code); ik != St::OK) return Fail(out_err, Stage::P1_IK_AND_WEAVE, ik, seg.span, code, "endpoint_ik_failed");
        q_chk = q_next;
    }
    return St::OK;
}
template <typename FillFn>
St PushSamplesAndTriggers(const BurstPreflightContext& ctx, const std::vector<MotionSegmentIr>& segs, std::size_t s_base, std::size_t m, const std::vector<int16_t>& sw, std::size_t n_pts, double add_s, double& io_cum_s, std::vector<BurstTrajectorySamplePod>& samples, std::vector<uint8_t>& sample_rtcp, FillFn&& fill_fn, PreflightError& out_err) {
    const std::size_t base_idx = samples.size(); std::vector<std::size_t> si0(m, std::numeric_limits<std::size_t>::max()), si1(m, samples.empty() ? 0u : samples.size() - 1u); std::vector<double> ss0(m, io_cum_s), ss1(m, io_cum_s);
    for (std::size_t k = samples.empty() ? 0u : 1u; k < n_pts; ++k) {
        BurstTrajectorySamplePod smp{}; std::size_t loc = 0u; uint8_t rtcp_f = 0u; fill_fn(k, smp, loc, rtcp_f);
        const auto& seg = segs[s_base + loc]; smp.span = seg.span; if (seg.kind == MotionPrimitiveKind::PTP_REL || seg.kind == MotionPrimitiveKind::LIN_REL) smp.span.flags |= kSpanFlagRelativeMotion;
        const std::size_t oi = samples.size(); samples.push_back(smp); sample_rtcp.push_back(rtcp_f);
        if (si0[loc] == std::numeric_limits<std::size_t>::max()) { si0[loc] = oi; ss0[loc] = smp.path_s_mm; } si1[loc] = oi; ss1[loc] = smp.path_s_mm;
    }
    std::size_t prev_i1 = (base_idx == 0u) ? 0u : (base_idx - 1u);
    for (std::size_t loc = 0; loc < m; ++loc) {
        const bool has_s = (si0[loc] != std::numeric_limits<std::size_t>::max());
        const std::size_t gi = s_base + loc, i0 = has_s ? si0[loc] : prev_i1, i1 = has_s ? std::min(samples.size() - 1u, std::max(i0, si1[loc])) : prev_i1; prev_i1 = i1;
        if (sw[gi] >= 0) samples[i1].arc_switch_idx = sw[gi];
        for (const auto& tr : segs[gi].triggers) {
            if (tr.out_pin == 0u || tr.out_pin > 64u) return Fail(out_err, Stage::P3_SUBMIT_IO_CONFLICT, St::SUBMIT_IO_CONFLICT, tr.span, "INVALID_TRIGGER_PIN", "trigger_pin_out_of_range_1_64");
            if (!std::isfinite(tr.path_mm) || tr.path_mm < 0.0) return Fail(out_err, Stage::P3_SUBMIT_IO_CONFLICT, St::INVALID_CONFIG, tr.span, "INVALID_TRIGGER_PATH", "trigger_path_mm_non_finite_or_negative");
            const uint64_t bit = 1ULL << (tr.out_pin - 1u);
            if (ctx.submit_rules != nullptr && !ctx.submit_rules->empty()) { const uint64_t c = planning::AuditSharedOutputConflicts(bit, *ctx.submit_rules); if (c != 0ULL) return Fail(out_err, Stage::P3_SUBMIT_IO_CONFLICT, St::SUBMIT_IO_CONFLICT, tr.span, "SUBMIT_IO_CONFLICT", "trigger_conflicts_with_sps_sub", c); }
            std::size_t tidx = i1; if (!tr.at_end) { const double ws = ss0[loc] + std::clamp(tr.path_mm, 0.0, std::max(0.0, ss1[loc] - ss0[loc])); for (std::size_t k = i0; k <= i1 && k < samples.size(); ++k) if (samples[k].path_s_mm + 1.0e-9 >= ws) { tidx = k; break; } }
            if (tr.out_val) samples[tidx].trigger_set_mask64 |= bit; else samples[tidx].trigger_clr_mask64 |= bit;
        }
    }
    io_cum_s += add_s; return St::OK;
}
struct CartPt { CartesianPose pose{}; std::array<double, 11> ext_q{}; double s_mm = 0.0; std::size_t seg_i = 0u; };
template <typename GenFn>
St EmitCartesianGroup(const BurstPreflightContext& ctx, const BurstWorkcellRuntime& rt, const std::vector<MotionSegmentIr>& segs, std::size_t s_i, std::size_t e_i, const std::vector<int16_t>& sw, bool use_rtcp, bool has_ext, uint8_t ign_mask, std::array<double, 11>& io_cur_q, double& io_cum_s, std::vector<BurstTrajectorySamplePod>& samples, std::vector<uint8_t>& sample_rtcp, GenFn&& gen_fn, PreflightError& out_err) {
    const bool eff_rtcp = use_rtcp && (rt.ext_dof > 0); double v_scale = 1.0; std::vector<CartPt> pts; std::vector<std::array<double, 11>> q_s, qd_s, qdd_s;
    for (int att = 0; att < 6; ++att) {
        pts.clear(); if (const auto st = gen_fn(v_scale, pts, out_err); st != St::OK) return st;
        if (pts.size() < 2u) return Fail(out_err, Stage::P1_IK_AND_WEAVE, St::IK_UNREACHABLE_OR_DISCONTINUOUS, segs[s_i].span, "EMPTY_CART_PLAN", "insufficient_samples");
        if (samples.size() + (samples.empty() ? pts.size() : (pts.size() - 1u)) > kMaxBurstSamples) return Fail(out_err, Stage::P2_VELOCITY_AND_T1, St::VELOCITY_OR_T1_EXCEEDED, segs[s_i].span, "STEP_BUDGET_EXCEEDED", "exceeds_32768_samples");
        q_s.resize(pts.size()); qd_s.assign(pts.size(), {}); qdd_s.assign(pts.size(), {}); q_s[0] = io_cur_q; double mvr = 0.0, mar = 0.0, mtr = 0.0, cs_tmp = 0.0; Vec3 pb{}, pw{};
        if ((rt.is_t1 || rt.sc_tool.check_process) && !AccumTcpRatio(rt, q_s[0], eff_rtcp, pb, pw, false, cs_tmp, mtr)) return Fail(out_err, Stage::P1_IK_AND_WEAVE, St::IK_UNREACHABLE_OR_DISCONTINUOUS, segs[s_i].span, "FK_FAILED", "tcp_fk_failed");
        for (std::size_t k = 1u; k < pts.size(); ++k) {
            const char* code = "CART_IK_UNREACHABLE"; const auto ist = SolveCartesianIkRt(rt, PoseToTf(pts[k].pose), false, use_rtcp, has_ext, pts[k].ext_q, ign_mask, q_s[k - 1u], k + 1u < pts.size(), q_s[k], code);
            if (ist != St::OK) return Fail(out_err, Stage::P1_IK_AND_WEAVE, ist, segs[pts[k].seg_i].span, (segs[pts[k].seg_i].kind == MotionPrimitiveKind::CIRC && std::string(code) == "CART_IK_UNREACHABLE") ? "CIRC_IK_UNREACHABLE" : code, "ik_failed");
            for (int j = 0; j < rt.nj; ++j) { const auto u = static_cast<std::size_t>(j); qd_s[k][u] = (q_s[k][u] - q_s[k - 1u][u]) / rt.dt; qdd_s[k][u] = (qd_s[k][u] - qd_s[k - 1u][u]) / rt.dt; mvr = std::max(mvr, std::fabs(qd_s[k][u]) / std::max(1.0e-6, 0.92 * rt.sc_tool.qd_max[u])); mar = std::max(mar, std::fabs(qdd_s[k][u]) / std::max(1.0e-6, 0.85 * rt.sc_tool.qdd_max[u])); }
            if ((rt.is_t1 || rt.sc_tool.check_process) && !AccumTcpRatio(rt, q_s[k], eff_rtcp, pb, pw, true, cs_tmp, mtr)) return Fail(out_err, Stage::P1_IK_AND_WEAVE, St::IK_UNREACHABLE_OR_DISCONTINUOUS, segs[pts[k].seg_i].span, "FK_FAILED", "tcp_fk_failed");
        }
        for (int j = 0; j < rt.nj; ++j) mar = std::max(mar, std::fabs(qd_s.back()[static_cast<std::size_t>(j)] / rt.dt) / std::max(1.0e-6, 0.85 * rt.sc_tool.qdd_max[static_cast<std::size_t>(j)]));
        const double worst = std::max({mvr, std::sqrt(std::max(0.0, mar)), mtr}); if (worst <= 1.0) break;
        if (att == 5) return Fail(out_err, Stage::P2_VELOCITY_AND_T1, St::VELOCITY_OR_T1_EXCEEDED, segs[s_i].span, "VELOCITY_OR_T1_EXCEEDED", "kinematic_rate_exceeds_safety_bounds");
        v_scale *= std::clamp(0.88 / worst, 0.12, 0.90);
    }
    auto fill = [&](std::size_t k, BurstTrajectorySamplePod& smp, std::size_t& loc, uint8_t& rtcp_f) { smp.path_s_mm = io_cum_s + pts[k].s_mm; loc = pts[k].seg_i - s_i; rtcp_f = eff_rtcp ? 1u : 0u; const bool last = (k + 1u == pts.size()); for (int j = 0; j < rt.nj; ++j) { const auto u = static_cast<std::size_t>(j); smp.q_rad[j] = q_s[k][u]; smp.qd_rad_s[j] = last ? 0.0 : qd_s[k][u]; smp.qdd_rad_s2[j] = last ? 0.0 : qdd_s[k][u]; } };
    if (const auto st = PushSamplesAndTriggers(ctx, segs, s_i, e_i - s_i, sw, pts.size(), pts.back().s_mm, io_cum_s, samples, sample_rtcp, fill, out_err); st != St::OK) return st;
    io_cur_q = q_s.back(); return St::OK;
}
St AppendJointGroup(const BurstPreflightContext& ctx, const BurstWorkcellRuntime& rt, const std::vector<MotionSegmentIr>& segs, std::size_t s_i, std::size_t e_i, const std::vector<int16_t>& sw, std::array<double, 11>& io_cur_q, double& io_cum_s, std::vector<BurstTrajectorySamplePod>& samples, std::vector<uint8_t>& sample_rtcp, PreflightError& out_err) {
    const std::size_t count = e_i - s_i; std::vector<std::array<double, 11>> qk(count + 1u); qk[0] = io_cur_q;
    const uint8_t all_ext = (rt.ext_dof > 0) ? static_cast<uint8_t>((1u << rt.ext_dof) - 1u) : 0u, ign = static_cast<uint8_t>(segs[s_i].ex_ax_ignore_mask & all_ext); double min_vs = 1.0;
    for (std::size_t loc = 0; loc < count; ++loc) {
        const auto& seg = segs[s_i + loc]; min_vs = std::min(min_vs, seg.vel_scale);
        if (seg.space == TargetSpaceKind::JOINT_RAD) {
            if (!ValidQ11(seg.target_q_rad, rt.nj)) return Fail(out_err, Stage::P1_IK_AND_WEAVE, St::IK_UNREACHABLE_OR_DISCONTINUOUS, seg.span, "INVALID_TARGET_Q11", "target_q_non_finite_or_inactive_nonzero");
            std::array<double, 11> qt{}; const bool rel = (seg.kind == MotionPrimitiveKind::PTP_REL || seg.kind == MotionPrimitiveKind::LIN_REL);
            for (int j = 0; j < rt.nj; ++j) { const auto u = static_cast<std::size_t>(j); qt[u] = (rel ? qk[loc][u] : 0.0) + seg.target_q_rad[u]; }
            for (int e = 0; e < rt.ext_dof; ++e) if ((ign & static_cast<uint8_t>(1u << e)) != 0u) qt[static_cast<std::size_t>(rt.arm_dof + e)] = qk[0][static_cast<std::size_t>(rt.arm_dof + e)];
            for (int j = 0; j < rt.nj; ++j) { const auto u = static_cast<std::size_t>(j); if (qt[u] < rt.sc_tool.q_min[u] - 1.0e-5 || qt[u] > rt.sc_tool.q_max[u] + 1.0e-5) return Fail(out_err, Stage::P1_IK_AND_WEAVE, St::IK_UNREACHABLE_OR_DISCONTINUOUS, seg.span, "TARGET_Q_OUT_OF_LIMITS", "joint_limit_exceeded"); qt[u] = std::clamp(qt[u], rt.sc_tool.q_min[u], rt.sc_tool.q_max[u]); }
            qk[loc + 1u] = qt;
        } else {
            CartesianPose pp{}, tp{}; const char* code = "CART_IK_UNREACHABLE";
            if (!ComputeTcpPoseRt(rt, qk[loc], seg.use_rtcp, pp) || !ResolveTargetPose(rt, seg, qk[loc], ign, pp, tp)) return Fail(out_err, Stage::P1_IK_AND_WEAVE, St::IK_UNREACHABLE_OR_DISCONTINUOUS, seg.span, code, "invalid_ptp_cart_target");
            if (const auto st = SolveCartesianIkRt(rt, PoseToTf(tp), true, seg.use_rtcp, seg.has_ext_axes, seg.target_q_rad, ign, qk[loc], false, qk[loc + 1u], code); st != St::OK) return Fail(out_err, Stage::P1_IK_AND_WEAVE, st, seg.span, code, "ptp_cart_ik_failed");
        }
    }
    const double vs0 = std::clamp(min_vs, 0.01, 1.0); const bool use_sp = (segs[s_i].kind == MotionPrimitiveKind::PTP_SPLINE || count >= 2u);
    for (std::size_t off = 0u; off < count;) {
        const std::size_t m = use_sp ? std::min<std::size_t>(count - off, MAX_SPLINE_SEGMENTS) : 1u;
        double min_dur = 0.0, last_dur = 0.0, vs = vs0, mtr = 0.0; bool fallback = false;
        std::vector<JointPtpNSample> jss; std::vector<std::size_t> locs; std::vector<double> cum_d;
        for (int att = 0; att < 5; ++att) {
            std::size_t n_pts = 0u; JointSplinePlanN spl{}; JointPtpNPlan ppl{};
            if (use_sp) {
                if (att > 0) min_dur = std::max(last_dur * (mtr * 1.12), min_dur + 0.05);
                JointSplineRequestN req{}; req.num_joints = rt.nj; req.arm_dof = static_cast<uint8_t>(rt.arm_dof); req.knot_count = static_cast<uint8_t>(m + 1u); req.external_axis_ignore_mask = ign; req.plan_speed_scale = vs0; req.accel_jerk_scale = 1.0; req.min_total_duration_s = min_dur;
                for (std::size_t k = 0; k <= m; ++k) req.q_knots_rad[k] = qk[off + k];
                const auto pst = PlanJointSplineN(rt.jlim, req, spl);
                if (pst != JointSplineStatus::OK) { if (segs[s_i + off].kind == MotionPrimitiveKind::PTP_SPLINE) return Fail(out_err, Stage::P1_IK_AND_WEAVE, St::IK_UNREACHABLE_OR_DISCONTINUOUS, segs[s_i + off].span, pst == JointSplineStatus::DEGENERATE_KNOTS ? "DEGENERATE_KNOTS" : "JOINT_SPLINE_PLAN_FAILED", ToString(pst)); fallback = true; break; }
                last_dur = spl.total_duration_s; n_pts = static_cast<std::size_t>(spl.num_steps) + 1u;
            } else {
                if (att > 0) vs = std::max(0.005, vs * std::clamp(0.88 / mtr, 0.12, 0.90));
                if (PlanJointPtpN(rt.jlim, {qk[off], qk[off + 1u], vs, rt.nj, {}}, ppl) != PtpNPlanStatus::OK) return Fail(out_err, Stage::P1_IK_AND_WEAVE, St::IK_UNREACHABLE_OR_DISCONTINUOUS, segs[s_i + off].span, "JOINT_PTP_PLAN_FAILED", "ptp_n_plan_failed");
                n_pts = static_cast<std::size_t>(ppl.num_steps) + 1u;
            }
            if (samples.size() + (samples.empty() ? n_pts : (n_pts - 1u)) > kMaxBurstSamples) return Fail(out_err, Stage::P2_VELOCITY_AND_T1, St::VELOCITY_OR_T1_EXCEEDED, segs[s_i + off].span, "STEP_BUDGET_EXCEEDED", "exceeds_32768_samples");
            jss.resize(n_pts); locs.assign(n_pts, 0u); cum_d.resize(n_pts); Vec3 pb{}, pw{}; double cs = 0.0; mtr = 0.0;
            for (std::size_t k = 0; k < n_pts; ++k) {
                if (use_sp) {
                    const double t = std::min(static_cast<double>(k) * rt.dt, spl.total_duration_s);
                    if (SampleJointSplineN(spl, t, jss[k]) != SampleStatus::OK) return Fail(out_err, Stage::P1_IK_AND_WEAVE, St::IK_UNREACHABLE_OR_DISCONTINUOUS, segs[s_i + off].span, "JOINT_SPLINE_SAMPLE_FAILED", "sample_failed");
                    DoubleSScalarSample us{}; if (Sample(spl.u_profile, (t >= spl.total_duration_s) ? spl.u_profile.total_duration : std::clamp((spl.u_profile.total_duration / spl.total_duration_s) * t, 0.0, spl.u_profile.total_duration), us) != SampleStatus::OK) return Fail(out_err, Stage::P1_IK_AND_WEAVE, St::IK_UNREACHABLE_OR_DISCONTINUOUS, segs[s_i + off].span, "JOINT_SPLINE_SAMPLE_FAILED", "u_profile_sample_failed");
                    locs[k] = m - 1u; for (std::size_t s = 0; s < m; ++s) if (us.q <= spl.segments[s].u1 + 1.0e-9) { locs[k] = s; break; }
                } else if (SampleJointPtpNStep(ppl, static_cast<uint64_t>(k), jss[k]) != SampleStatus::OK) return Fail(out_err, Stage::P1_IK_AND_WEAVE, St::IK_UNREACHABLE_OR_DISCONTINUOUS, segs[s_i + off].span, "JOINT_PTP_SAMPLE_FAILED", "ptp_n_sample_failed");
                if (!AccumTcpRatio(rt, jss[k].q, segs[s_i + off + locs[k]].use_rtcp && rt.ext_dof > 0, pb, pw, k > 0u, cs, mtr)) return Fail(out_err, Stage::P1_IK_AND_WEAVE, St::IK_UNREACHABLE_OR_DISCONTINUOUS, segs[s_i + off + locs[k]].span, "FK_FAILED", "joint_tcp_fk_failed"); cum_d[k] = cs;
            }
            if (mtr <= 1.0) break;
            if (att == 4) return Fail(out_err, Stage::P2_VELOCITY_AND_T1, St::VELOCITY_OR_T1_EXCEEDED, segs[s_i + off].span, "T1_TCP_SPEED_EXCEEDED", "joint_tcp_speed_exceeded");
        }
        if (fallback) { for (std::size_t l = off; l < off + m; ++l) if (const auto r = AppendJointGroup(ctx, rt, segs, s_i + l, s_i + l + 1u, sw, io_cur_q, io_cum_s, samples, sample_rtcp, out_err); r != St::OK) return r; }
        else { auto fill = [&](std::size_t k, BurstTrajectorySamplePod& smp, std::size_t& loc, uint8_t& rtcp_f) { smp.path_s_mm = io_cum_s + cum_d[k]; loc = locs[k]; rtcp_f = (segs[s_i + off + loc].use_rtcp && rt.ext_dof > 0) ? 1u : 0u; for (int j = 0; j < rt.nj; ++j) { const auto u = static_cast<std::size_t>(j); smp.q_rad[j] = jss[k].q[u]; smp.qd_rad_s[j] = jss[k].qd[u]; smp.qdd_rad_s2[j] = jss[k].qdd[u]; } }; if (const auto st = PushSamplesAndTriggers(ctx, segs, s_i + off, m, sw, jss.size(), cum_d.back(), io_cum_s, samples, sample_rtcp, fill, out_err); st != St::OK) return st; io_cur_q = qk[off + m]; }
        off += m;
    }
    return St::OK;
}
St AppendLinLookahead(const BurstPreflightContext& ctx, const BurstWorkcellRuntime& rt, const std::vector<MotionSegmentIr>& segs, std::size_t s_i, std::size_t e_i, const std::vector<int16_t>& sw, std::array<double, 11>& io_cur_q, double& io_cum_s, std::vector<BurstTrajectorySamplePod>& samples, std::vector<uint8_t>& sample_rtcp, PreflightError& out_err) {
    const std::size_t m = e_i - s_i; const bool use_rtcp = segs[s_i].use_rtcp, has_ext = segs[s_i].has_ext_axes; const uint8_t ign = segs[s_i].ex_ax_ignore_mask;
    std::vector<CartesianPose> poses; std::vector<std::array<double, 11>> ext_k;
    if (const auto st = ResolveCartKnotsAndPrecheck(rt, segs, s_i, m, use_rtcp, has_ext, ign, io_cur_q, poses, ext_k, out_err); st != St::OK) return st;
    std::vector<double> L(m, 0.0), dc(m + 1u, 0.0), tc(m + 1u, 0.0); std::vector<Vec3> U(m);
    for (std::size_t i = 0; i < m; ++i) { const Vec3 dp = Sub3(poses[i + 1u].xyz_mm, poses[i].xyz_mm); L[i] = Norm3(dp); U[i] = (L[i] >= 1.0e-9) ? Vec3{dp[0] / L[i], dp[1] / L[i], dp[2] / L[i]} : Vec3{1, 0, 0}; }
    for (std::size_t k = 1u; k < m; ++k) { const double dot = std::clamp(Dot3(U[k - 1u], U[k]), -1.0, 1.0); tc[k] = std::acos(dot); if (segs[s_i + k - 1u].c_dis_mm > 1.0e-6 && dot > -1.0 + 2.0e-5 && L[k - 1u] >= 0.01 && L[k] >= 0.01) { dc[k] = std::min(segs[s_i + k - 1u].c_dis_mm, 0.48 * std::min(L[k - 1u], L[k])); if (dc[k] < 1.0e-4) dc[k] = 0.0; } }
    auto gen = [&](double vs, std::vector<CartPt>& pts, PreflightError& err) -> St {
        const double vc = SpeedCap(rt), am = std::max(10.0, rt.cart_a_max * vs * vs), jm = std::max(50.0, rt.cart_j_max * vs * vs * vs);
        std::vector<double> vmax(m), vj(m + 1u, 0.0); for (std::size_t i = 0; i < m; ++i) { vmax[i] = std::max(0.5, std::min(vc, segs[s_i + i].speed_mm_s * rt.payload_v) * vs); if (has_ext && L[i] >= 1.0e-3) { const double ed = ExtDurForMove(rt, ext_k[i], ext_k[i + 1u], vs); if (ed > 1.0e-6) vmax[i] = std::min(vmax[i], std::max(0.5, L[i] / ed)); } }
        std::vector<CartesianBlendPlan> bl(m + 1u); std::vector<bool> hb(m + 1u, false);
        if (m > 1u || L[0] >= 1.0e-3) {
            std::vector<double> dc_eff = dc, le_eff(m, 0.0); std::vector<LookAheadSegment> la(m);
            for (std::size_t pass = 0u; pass <= m; ++pass) {
                double mdev = 0.0; for (std::size_t i = 0; i < m; ++i) { le_eff[i] = std::max(0.0, L[i] - dc_eff[i] - dc_eff[i + 1u]) * (1.0 - 1.0e-6); la[i] = {le_eff[i], U[i][0], U[i][1], U[i][2], vmax[i], am, jm, 0, 0, 0}; if (i > 0u && dc_eff[i] > 0.0) mdev = std::max(mdev, 0.5 * dc_eff[i] * std::sin(0.5 * tc[i])); }
                if (OptimizeVelocityLookAhead(la.data(), m, 0.0, 0.0, mdev) != LookAheadStatus::OK) return Fail(err, Stage::P2_VELOCITY_AND_T1, St::VELOCITY_OR_T1_EXCEEDED, segs[s_i].span, "LOOKAHEAD_FAILED", "velocity_lookahead_failed");
                std::fill(vj.begin(), vj.end(), 0.0); std::fill(hb.begin(), hb.end(), false);
                for (std::size_t k = 1u; k < m; ++k) { if (dc_eff[k] <= 0.0) continue; const double h = 0.5 * tc[k], sh = std::sin(h), ch = std::cos(h), vb = (sh > 1.0e-7) ? std::sqrt(std::max(0.0, 0.88 * am * dc_eff[k] * ch * ch / sh)) : std::min(vmax[k - 1u], vmax[k]); vj[k] = std::min({la[k - 1u].v_end, vb, MaxCornerVelocity(tc[k], am, jm, std::max(1.0e-6, 0.5 * dc_eff[k] * sh)), vmax[k - 1u], vmax[k]}); }
                for (std::size_t r = m; r > 0u; --r) { const std::size_t i = r - 1u; vj[i] = std::min({vj[i], vmax[i], MaxReachableVelocity(vj[i + 1u], le_eff[i], am, jm)}); }
                for (std::size_t i = 0; i < m; ++i) vj[i + 1u] = std::min({vj[i + 1u], vmax[i], MaxReachableVelocity(vj[i], le_eff[i], am, jm)});
                bool chg = false; for (std::size_t k = 1u; k < m; ++k) if (dc_eff[k] > 0.0) { if (vj[k] <= 1.0e-3 || PlanCartesianCornerBlend(poses[k - 1u], poses[k], poses[k + 1u], dc_eff[k], {vj[k], vj[k], vj[k], am, jm}, bl[k]) != CartesianInterpStatus::OK) { dc_eff[k] = 0.0; vj[k] = 0.0; chg = true; } else hb[k] = true; }
                if (!chg) break;
            }
        }
        struct Pc { bool blend = false; std::size_t si = 0u; double t0 = 0, t1 = 0, dur = 0, s0 = 0; MoveLPlan ml{}; CartesianBlendPlan b{}; };
        std::vector<Pc> pcs; pcs.reserve(2u * m); double tc_s = 0.0, sc_m = 0.0;
        for (std::size_t i = 0; i < m; ++i) {
            Pc p{false, i, tc_s, 0, 0, sc_m, {}, {}}; if (PlanMoveL(hb[i] ? bl[i].p2 : poses[i], hb[i + 1u] ? bl[i + 1u].p0 : poses[i + 1u], {vj[i], vj[i + 1u], vmax[i], am, jm}, p.ml) != CartesianInterpStatus::OK) return Fail(err, Stage::P2_VELOCITY_AND_T1, St::VELOCITY_OR_T1_EXCEEDED, segs[s_i + i].span, "MOVEL_PLAN_FAILED", "movel_failed");
            p.dur = (!hb[i] && !hb[i + 1u] && has_ext) ? std::max(p.ml.profile.total_duration, ExtDurForMove(rt, ext_k[i], ext_k[i + 1u], vs)) : p.ml.profile.total_duration; tc_s += p.dur; sc_m += p.ml.orientation_only ? 0.0 : p.ml.path_length_mm; p.t1 = tc_s; pcs.push_back(p);
            if (hb[i + 1u]) { Pc bp{true, i, tc_s, tc_s + bl[i + 1u].profile.total_duration, bl[i + 1u].profile.total_duration, sc_m, {}, bl[i + 1u]}; tc_s = bp.t1; sc_m += bp.b.approx_arc_mm; pcs.push_back(bp); }
        }
        const std::size_t steps = StepsForDur(tc_s, rt.dt); if (samples.size() + steps > kMaxBurstSamples) return Fail(err, Stage::P2_VELOCITY_AND_T1, St::VELOCITY_OR_T1_EXCEEDED, segs[s_i].span, "STEP_BUDGET_EXCEEDED", "exceeds_32768_samples");
        pts.reserve(steps); std::size_t pi = 0u;
        for (std::size_t k = 0; k < steps; ++k) {
            const double t = std::min(static_cast<double>(k) * rt.dt, tc_s); while (pi + 1u < pcs.size() && t > pcs[pi].t1) ++pi;
            const auto& p = pcs[pi]; const double tl = std::clamp(t - p.t0, 0.0, p.dur); CartesianSample cs{};
            if ((p.blend ? SampleCartesianCornerBlend(p.b, tl, cs) : SampleMoveL(p.ml, std::min(tl, p.ml.profile.total_duration), cs)) != SampleStatus::OK) return Fail(err, Stage::P1_IK_AND_WEAVE, St::IK_UNREACHABLE_OR_DISCONTINUOUS, segs[s_i + p.si].span, "CART_SAMPLE_FAILED", "sample_failed");
            const double f = (p.dur > 1.0e-12) ? std::clamp(tl / p.dur, 0.0, 1.0) : 1.0, uf = p.blend ? 1.0 : (f * f * f * (10.0 - 15.0 * f + 6.0 * f * f));
            pts.push_back({cs.pose, InterpExtQ(rt, ext_k[p.si], ext_k[p.si + 1u], uf), p.s0 + ((!p.blend && p.ml.orientation_only) ? 0.0 : cs.path_s_mm), s_i + p.si});
        }
        return St::OK;
    };
    return EmitCartesianGroup(ctx, rt, segs, s_i, e_i, sw, use_rtcp, has_ext, ign, io_cur_q, io_cum_s, samples, sample_rtcp, gen, out_err);
}
St AppendCircOrWeave(const BurstPreflightContext& ctx, const BurstWorkcellRuntime& rt, const std::vector<MotionSegmentIr>& segs, std::size_t s_i, const std::vector<int16_t>& sw, std::array<double, 11>& io_cur_q, double& io_cum_s, std::vector<BurstTrajectorySamplePod>& samples, std::vector<uint8_t>& sample_rtcp, PreflightError& out_err) {
    const auto& seg = segs[s_i]; const bool is_c = (seg.kind == MotionPrimitiveKind::CIRC); std::vector<CartesianPose> poses; std::vector<std::array<double, 11>> ext_k; CartesianPose p_via{};
    if (const auto st = ResolveCartKnotsAndPrecheck(rt, segs, s_i, 1u, seg.use_rtcp, seg.has_ext_axes, seg.ex_ax_ignore_mask, io_cur_q, poses, ext_k, out_err); st != St::OK) { if (is_c && out_err.code == "CART_IK_UNREACHABLE") out_err.code = "CIRC_IK_UNREACHABLE"; return st; }
    if (is_c) {
        for (double v : seg.aux_xyz_rpy_mm_rad) if (!std::isfinite(v)) return Fail(out_err, Stage::P1_IK_AND_WEAVE, St::IK_UNREACHABLE_OR_DISCONTINUOUS, seg.span, "CIRC_IK_UNREACHABLE", "non_finite_aux");
        p_via = {{seg.aux_xyz_rpy_mm_rad[0], seg.aux_xyz_rpy_mm_rad[1], seg.aux_xyz_rpy_mm_rad[2]}, RpyToQuat({seg.aux_xyz_rpy_mm_rad[3], seg.aux_xyz_rpy_mm_rad[4], seg.aux_xyz_rpy_mm_rad[5]})};
        std::array<double, 11> qv{}; const char* code = "CIRC_IK_UNREACHABLE"; if (const auto st = SolveCartesianIkRt(rt, PoseToTf(p_via), true, seg.use_rtcp, seg.has_ext_axes, InterpExtQ(rt, io_cur_q, ext_k[1], 0.5), seg.ex_ax_ignore_mask, io_cur_q, false, qv, code); st != St::OK) return Fail(out_err, Stage::P1_IK_AND_WEAVE, st, seg.span, "CIRC_IK_UNREACHABLE", "circ_aux_ik_failed");
    }
    auto apply_wv = [&](double s_mm, double len, const Vec3& t_hat, const Vec3& lat_u, Vec3& xyz) noexcept {
        if (!seg.has_weave || seg.weave.pattern == welding::WeavePattern::NONE || seg.weave.amplitude_mm <= 1.0e-9 || len <= 1.0e-6) return;
        const double w = std::max(1.0e-3, std::min(0.25 * len, 0.5 * seg.weave.wavelength_mm)), r = std::clamp(std::min(s_mm, len - s_mm) / w, 0.0, 1.0), env = r * r * r * (10.0 - 15.0 * r + 6.0 * r * r), ph = 2.0 * kPi * (s_mm / std::max(2.0, seg.weave.wavelength_mm));
        double lat = std::sin(ph), lon = 0.0;
        if (seg.weave.pattern == welding::WeavePattern::TRIANGULAR || seg.weave.pattern == welding::WeavePattern::LINEAR) lat = (8.0 / (kPi * kPi)) * (std::sin(ph) - (1.0 / 9.0) * std::sin(3.0 * ph));
        else if (seg.weave.pattern == welding::WeavePattern::CIRCULAR) lon = 0.5 * (1.0 - std::cos(ph)); else if (seg.weave.pattern == welding::WeavePattern::FIGURE8) lon = 0.5 * seg.weave.figure8_ratio * std::sin(2.0 * ph); else if (seg.weave.pattern == welding::WeavePattern::CRESCENT) lon = 0.3 * (1.0 - std::cos(2.0 * ph));
        for (int a = 0; a < 3; ++a) xyz[a] += seg.weave.amplitude_mm * env * (lat * lat_u[a] + lon * t_hat[a]);
    };
    auto gen = [&](double vs, std::vector<CartPt>& pts, PreflightError& err) -> St {
        const double am = std::max(10.0, rt.cart_a_max * vs * vs), jm = std::max(50.0, rt.cart_j_max * vs * vs * vs);
        double vm = std::max(0.5, std::min(SpeedCap(rt), seg.speed_mm_s * rt.payload_v) * vs);
        if (seg.has_weave && seg.weave.pattern != welding::WeavePattern::NONE && seg.weave.amplitude_mm > 1.0e-6) { const double om = 2.0 * kPi / std::max(2.0, seg.weave.wavelength_mm); vm = std::min(vm, std::sqrt(std::max(1.0, 0.85 * am / (om * om * seg.weave.amplitude_mm)))); }
        MoveCPlan plc{}; MoveLPlan pll{}; Vec3 lat_u{0, 1, 0}; double dur = 0.0;
        if (is_c) { MoveCPlan pr{}; if (PlanMoveC(poses[0], p_via, poses[1], {0, 0, vm, am, jm}, pr) != CartesianInterpStatus::OK || PlanMoveC(poses[0], p_via, poses[1], {0, 0, std::max(0.5, std::min(vm, std::sqrt(std::max(1.0, 0.88 * am * pr.radius_mm)))), am, jm}, plc) != CartesianInterpStatus::OK) return Fail(err, Stage::P1_IK_AND_WEAVE, St::IK_UNREACHABLE_OR_DISCONTINUOUS, seg.span, "CIRC_DEGENERATE_ARC", "plan_movec_failed"); dur = plc.profile.total_duration; }
        else { if (PlanMoveL(poses[0], poses[1], {0, 0, vm, am, jm}, pll) != CartesianInterpStatus::OK) return Fail(err, Stage::P1_IK_AND_WEAVE, St::IK_UNREACHABLE_OR_DISCONTINUOUS, seg.span, "MOVEL_PLAN_FAILED", "weave_movel_failed"); dur = pll.profile.total_duration; if (!pll.stationary && !pll.orientation_only) { const Vec3& th = pll.unit_dir; const double bn = Norm3(seg.weave.lateral_dir_base); Vec3 b = (bn > 1.0e-6) ? Vec3{seg.weave.lateral_dir_base[0] / bn, seg.weave.lateral_dir_base[1] / bn, seg.weave.lateral_dir_base[2] / bn} : Vec3{0, 1, 0}; double pr = Dot3(b, th); lat_u = {b[0] - pr * th[0], b[1] - pr * th[1], b[2] - pr * th[2]}; if (Norm3(lat_u) <= 1.0e-2) { b = (std::fabs(th[2]) < 0.9) ? Vec3{0, 0, 1} : Vec3{1, 0, 0}; pr = Dot3(b, th); lat_u = {b[0] - pr * th[0], b[1] - pr * th[1], b[2] - pr * th[2]}; } const double un = Norm3(lat_u); for (double& c : lat_u) c /= std::max(1.0e-9, un); } }
        const double base_dur = dur; if (seg.has_ext_axes) dur = std::max(dur, ExtDurForMove(rt, io_cur_q, ext_k[1], vs));
        const std::size_t steps = StepsForDur(dur, rt.dt); if (samples.size() + steps > kMaxBurstSamples) return Fail(err, Stage::P2_VELOCITY_AND_T1, St::VELOCITY_OR_T1_EXCEEDED, seg.span, "STEP_BUDGET_EXCEEDED", "exceeds_32768_samples");
        pts.reserve(steps);
        for (std::size_t k = 0; k < steps; ++k) {
            const double t = std::min(static_cast<double>(k) * rt.dt, dur), tb = std::min(t, base_dur); CartesianSample cs{};
            if ((is_c ? SampleMoveC(plc, tb, cs) : SampleMoveL(pll, tb, cs)) != SampleStatus::OK) return Fail(err, Stage::P1_IK_AND_WEAVE, St::IK_UNREACHABLE_OR_DISCONTINUOUS, seg.span, "CART_SAMPLE_FAILED", "sample_failed");
            if (is_c) { const double vn = Norm3(cs.linear_vel_mm_s); apply_wv(cs.path_s_mm, plc.arc_length_mm, (vn > 1.0e-9) ? Vec3{cs.linear_vel_mm_s[0] / vn, cs.linear_vel_mm_s[1] / vn, cs.linear_vel_mm_s[2] / vn} : Vec3{1, 0, 0}, plc.normal, cs.pose.xyz_mm); } else if (!pll.stationary && !pll.orientation_only) apply_wv(cs.path_s_mm, pll.path_length_mm, pll.unit_dir, lat_u, cs.pose.xyz_mm);
            const double f = (dur > 1.0e-12) ? std::clamp(t / dur, 0.0, 1.0) : 1.0, uf = f * f * f * (10.0 - 15.0 * f + 6.0 * f * f);
            pts.push_back({cs.pose, InterpExtQ(rt, io_cur_q, ext_k[1], uf), (!is_c && pll.orientation_only) ? 0.0 : cs.path_s_mm, s_i});
        }
        return St::OK;
    };
    return EmitCartesianGroup(ctx, rt, segs, s_i, s_i + 1u, sw, seg.use_rtcp, seg.has_ext_axes, seg.ex_ax_ignore_mask, io_cur_q, io_cum_s, samples, sample_rtcp, gen, out_err);
}
St AppendCartesianSpline(const BurstPreflightContext& ctx, const BurstWorkcellRuntime& rt, const std::vector<MotionSegmentIr>& segs, std::size_t s_i, std::size_t e_i, const std::vector<int16_t>& sw, std::array<double, 11>& io_cur_q, double& io_cum_s, std::vector<BurstTrajectorySamplePod>& samples, std::vector<uint8_t>& sample_rtcp, PreflightError& out_err) {
    const bool use_rtcp = segs[s_i].use_rtcp, has_ext = segs[s_i].has_ext_axes; const uint8_t ign = segs[s_i].ex_ax_ignore_mask;
    for (std::size_t cur = s_i; cur < e_i;) {
        const std::size_t cend = std::min(e_i, cur + MAX_SPLINE_SEGMENTS), m = cend - cur; std::vector<CartesianPose> knots; std::vector<std::array<double, 11>> ext_k;
        if (const auto st = ResolveCartKnotsAndPrecheck(rt, segs, cur, m, use_rtcp, has_ext, ign, io_cur_q, knots, ext_k, out_err); st != St::OK) return st;
        double min_spd = SpeedCap(rt); for (std::size_t i = 0; i < m; ++i) min_spd = std::min(min_spd, segs[cur + i].speed_mm_s * rt.payload_v);
        auto gen = [&](double vs, std::vector<CartPt>& pts, PreflightError& err) -> St {
            CartesianSplineRequest req{}; req.knot_count = static_cast<uint8_t>(m + 1u); for (std::size_t k = 0; k <= m; ++k) req.knots[k] = knots[k];
            const double am = std::max(10.0, rt.cart_a_max * vs * vs), jm = std::max(50.0, rt.cart_j_max * vs * vs * vs); req.limits = {0, 0, std::max(0.5, min_spd * vs), am, jm}; req.max_centripetal_acc_mm_s2 = 0.85 * am;
            CartesianSplinePlan pl{}; const auto st = PlanCartesianSpline(req, pl);
            if (st != CartesianInterpStatus::OK) return Fail(err, Stage::P1_IK_AND_WEAVE, St::IK_UNREACHABLE_OR_DISCONTINUOUS, segs[cur].span, st == CartesianInterpStatus::DEGENERATE_CORNER ? "DEGENERATE_CORNER" : "CART_SPLINE_PLAN_FAILED", ToString(st));
            const std::size_t steps = StepsForDur(pl.profile.total_duration, rt.dt); if (samples.size() + steps > kMaxBurstSamples) return Fail(err, Stage::P2_VELOCITY_AND_T1, St::VELOCITY_OR_T1_EXCEEDED, segs[cur].span, "STEP_BUDGET_EXCEEDED", "exceeds_32768_samples");
            pts.reserve(steps);
            for (std::size_t k = 0; k < steps; ++k) {
                const double t = std::min(static_cast<double>(k) * rt.dt, pl.profile.total_duration); CartesianSample cs{};
                if (SampleCartesianSpline(pl, t, cs) != SampleStatus::OK) return Fail(err, Stage::P1_IK_AND_WEAVE, St::IK_UNREACHABLE_OR_DISCONTINUOUS, segs[cur].span, "CART_SPLINE_SAMPLE_FAILED", "sample_failed");
                std::size_t loc = m - 1u; for (std::size_t s = 0; s < m; ++s) if (cs.path_s_mm <= pl.lut_s_mm[(s + 1u) * SPLINE_LUT_SUBDIVS] + 1.0e-6) { loc = s; break; }
                const double sa = pl.lut_s_mm[loc * SPLINE_LUT_SUBDIVS], sb = pl.lut_s_mm[(loc + 1u) * SPLINE_LUT_SUBDIVS], f = (sb > sa + 1.0e-9) ? std::clamp((cs.path_s_mm - sa) / (sb - sa), 0.0, 1.0) : 1.0;
                pts.push_back({cs.pose, InterpExtQ(rt, ext_k[loc], ext_k[loc + 1u], f), cs.path_s_mm, cur + loc});
            }
            return St::OK;
        };
        if (const auto st = EmitCartesianGroup(ctx, rt, segs, cur, cend, sw, use_rtcp, has_ext, ign, io_cur_q, io_cum_s, samples, sample_rtcp, gen, out_err); st != St::OK) return st; cur = cend;
    }
    return St::OK;
}
bool IsZeroArcSwitch(const MotionSegmentIr& seg) noexcept { if (seg.kind != MotionPrimitiveKind::ARC_SWITCH) return false; for (double v : seg.target_q_rad) if (std::fabs(v) > 1.0e-12) return false; for (double v : seg.target_xyz_rpy_mm_rad) if (std::fabs(v) > 1.0e-12) return false; return true; }
bool IsJointPrim(MotionPrimitiveKind k) noexcept { return k == MotionPrimitiveKind::PTP || k == MotionPrimitiveKind::PTP_REL || k == MotionPrimitiveKind::PTP_SPLINE; }
bool IsLinPrim(const MotionSegmentIr& s) noexcept { return (s.kind == MotionPrimitiveKind::LIN || s.kind == MotionPrimitiveKind::LIN_REL || (s.kind == MotionPrimitiveKind::ARC_SWITCH && !IsZeroArcSwitch(s))) && s.space == TargetSpaceKind::CARTESIAN_MM_RPY_RAD && !s.has_weave; }
}  // namespace

BurstPreflightStatus BuildBurstWorkcellRuntime(const BurstPreflightContext& ctx, BurstWorkcellRuntime& out_rt, PreflightError& out_err) {
    out_rt = {}; out_rt.pkg = &ctx.pkg; out_rt.active_tool = ctx.active_tool; out_rt.sc_tool = ctx.pkg.safety; out_rt.sc_tool.tcp_xyz_mm = ctx.active_tool.tcp_xyz_mm; out_rt.sc_tool.tcp_rpy_rad = ctx.active_tool.tcp_rpy_rad;
    out_rt.nj = out_rt.sc_tool.num_joints; out_rt.is_t1 = ctx.is_t1_mode; out_rt.payload_v = ctx.payload_velocity_scale; out_rt.payload_aj = ctx.payload_accel_jerk_scale; out_rt.dt = static_cast<double>(out_rt.sc_tool.cycle_ns) * 1.0e-9; out_rt.pris_mask = planning::ComputeJointKindMask11(ctx.pkg);
    UrdfChain11Pod ch = ctx.pkg.ndof_urdf;
    if (ch.configured != 1u && planning::IsLegacy6rStandardDh(ctx.pkg)) {
        if (!BuildUrdfChain11FromStandardDh6(ctx.pkg.kinematics, ch)) return Fail(out_err, Stage::P1_IK_AND_WEAVE, St::INVALID_CONFIG, {}, "DH_CHAIN_BUILD_FAILED", "dh_to_chain11_failed");
        ch.ext_dof = static_cast<uint8_t>(ctx.pkg.external_axes.size()); if (ch.ext_dof > 0u) ch.family = KinematicFamily::EXT_TRACK_AND_POSITIONER;
        ch.positioner_configured = ctx.pkg.positioner_frame.configured ? 1u : 0u; ch.positioner_base_xyz_mm = ctx.pkg.positioner_frame.base_xyz_mm; ch.positioner_base_rpy_rad = ctx.pkg.positioner_frame.base_rpy_rad; ch.positioner_faceplate_xyz_mm = ctx.pkg.positioner_frame.faceplate_xyz_mm; ch.positioner_faceplate_rpy_rad = ctx.pkg.positioner_frame.faceplate_rpy_rad;
        for (std::size_t k = 0; k < ctx.pkg.external_axes.size(); ++k) { const auto& ea = ctx.pkg.external_axes[k]; ch.joints[6u + k] = {ea.origin_xyz_mm, ea.origin_rpy_rad, ea.axis, 1.0, ea.q_min_rad, ea.q_max_rad, (ea.kind == robotcore::config::ExternalAxisKind::PRISMATIC) ? JointKind::PRISMATIC : JointKind::REVOLUTE, {}}; }
    }
    if (!IsValidUrdfChain11(ch)) return Fail(out_err, Stage::P1_IK_AND_WEAVE, St::INVALID_CONFIG, {}, "INVALID_CHAIN11", "invalid_urdf_chain11");
    if (ctx.optional_pos_cfg != nullptr) {
        const auto& pc = *ctx.optional_pos_cfg; const int pn = static_cast<int>(ch.ext_dof) - static_cast<int>(ch.ext_track_count); std::array<double, 16> inv_m{}; double inv_err = 1.0;
        if (ch.positioner_configured == 0u || pn != 2 || pc.mode != PositionerChainMode::URDF_CHAIN || !adapters::VerifyRigidTransformAndInverse(pc.workpiece_mount, inv_m, inv_err) || !std::isfinite(pc.e1.q_min_rad) || !std::isfinite(pc.e1.q_max_rad) || !std::isfinite(pc.e2.q_min_rad) || !std::isfinite(pc.e2.q_max_rad) || pc.e1.q_min_rad >= pc.e1.q_max_rad || pc.e2.q_min_rad >= pc.e2.q_max_rad) return Fail(out_err, Stage::P1_IK_AND_WEAVE, St::INVALID_CONFIG, {}, "INVALID_POSITIONER_CONFIG", "invalid_or_non_rigid_positioner_config");
        const std::size_t p0 = static_cast<std::size_t>(ch.arm_dof + ch.ext_track_count), p1 = p0 + 1u; auto eff = pc; PositionerFkResultPod pfk{};
        eff.e1.q_min_rad = std::max(pc.e1.q_min_rad, out_rt.sc_tool.q_min[p0]); eff.e1.q_max_rad = std::min(pc.e1.q_max_rad, out_rt.sc_tool.q_max[p0]); eff.e2.q_min_rad = std::max(pc.e2.q_min_rad, out_rt.sc_tool.q_min[p1]); eff.e2.q_max_rad = std::min(pc.e2.q_max_rad, out_rt.sc_tool.q_max[p1]);
        if (eff.e1.q_min_rad >= eff.e1.q_max_rad || eff.e2.q_min_rad >= eff.e2.q_max_rad || ComputePositionerFk(eff, 0.5 * (eff.e1.q_min_rad + eff.e1.q_max_rad), 0.5 * (eff.e2.q_min_rad + eff.e2.q_max_rad), pfk, true) != PositionerStatus::OK) return Fail(out_err, Stage::P1_IK_AND_WEAVE, St::INVALID_CONFIG, {}, "INVALID_POSITIONER_CONFIG", "positioner_fk_or_limits_invalid");
        const FkTransform fp_eff = MulSe3(MakeTf(eff.faceplate_xyz_mm, eff.faceplate_rpy_rad), eff.workpiece_mount); Vec3 fp_xyz{}, fp_rpy{}; ExtractRpy(fp_eff, fp_xyz, fp_rpy); const FkTransform fp_chk = MakeTf(fp_xyz, fp_rpy);
        for (std::size_t k = 0; k < 12u; ++k) if (std::fabs(fp_chk[k] - fp_eff[k]) > 1.0e-5) return Fail(out_err, Stage::P1_IK_AND_WEAVE, St::INVALID_CONFIG, {}, "INVALID_POSITIONER_CONFIG", "workpiece_mount_rpy_roundtrip_failed");
        ch.positioner_base_xyz_mm = eff.base_xyz_mm; ch.positioner_base_rpy_rad = eff.base_rpy_rad; ch.positioner_faceplate_xyz_mm = fp_xyz; ch.positioner_faceplate_rpy_rad = fp_rpy;
        ch.joints[p0] = {eff.e1.origin_xyz_mm, eff.e1.origin_rpy_rad, eff.e1.axis, 1.0, eff.e1.q_min_rad, eff.e1.q_max_rad, JointKind::REVOLUTE, {}}; ch.joints[p1] = {eff.e2.origin_xyz_mm, eff.e2.origin_rpy_rad, eff.e2.axis, 1.0, eff.e2.q_min_rad, eff.e2.q_max_rad, JointKind::REVOLUTE, {}};
        out_rt.sc_tool.q_min[p0] = eff.e1.q_min_rad; out_rt.sc_tool.q_max[p0] = eff.e1.q_max_rad; out_rt.sc_tool.q_min[p1] = eff.e2.q_min_rad; out_rt.sc_tool.q_max[p1] = eff.e2.q_max_rad;
        if (!IsValidUrdfChain11(ch)) return Fail(out_err, Stage::P1_IK_AND_WEAVE, St::INVALID_CONFIG, {}, "INVALID_POSITIONER_CONFIG", "merged_chain11_invalid");
    }
    out_rt.chain = ch; out_rt.arm_dof = static_cast<int>(ch.arm_dof); out_rt.ext_dof = static_cast<int>(ch.ext_dof); out_rt.track_dof = static_cast<int>(ch.ext_track_count); out_rt.pos_dof = out_rt.ext_dof - out_rt.track_dof;
    out_rt.arm_only_chain = ch; out_rt.arm_only_chain.ext_dof = out_rt.arm_only_chain.ext_track_count = out_rt.arm_only_chain.positioner_configured = 0u; if (out_rt.arm_only_chain.family == KinematicFamily::EXT_TRACK_AND_POSITIONER) out_rt.arm_only_chain.family = (ch.arm_dof == 7u) ? KinematicFamily::COBOT_7R : KinematicFamily::SERIAL_6R;
    out_rt.use_pieper_6r = planning::IsLegacy6rStandardDh(ctx.pkg) && IsPieperSphericalWristCompatible(ctx.pkg.kinematics); out_rt.has_dynamic_pos = (ch.positioner_configured != 0u || out_rt.pos_dof > 0);
    if (out_rt.has_dynamic_pos) { auto hq = planning::BuildPackageHomeJoints11(ctx.pkg); for (int j = 0; j < out_rt.nj; ++j) { const auto u = static_cast<std::size_t>(j); hq[u] = std::clamp(hq[u], out_rt.sc_tool.q_min[u], out_rt.sc_tool.q_max[u]); } FkTransform hwp{}; if (!ComputeWorkpieceAndTrackTf(out_rt, hq, hwp)) return Fail(out_err, Stage::P1_IK_AND_WEAVE, St::INVALID_CONFIG, {}, "HOME_WORKPIECE_FK_FAILED", "home_workpiece_fk_failed"); out_rt.inv_home_fp = InvSe3(hwp); }
    out_rt.cart_a_max = 650.0 * out_rt.payload_aj; out_rt.cart_j_max = 3500.0 * out_rt.payload_aj; JointMotionCapN cap{}; auto jmax = ctx.pkg.motion.all_max_jerk_rad_s3;
    for (int j = 0; j < out_rt.nj; ++j) { const auto u = static_cast<std::size_t>(j); const bool pris = (out_rt.pris_mask & static_cast<uint16_t>(1u << j)) != 0u; cap.qd_max_rad_s[u] = 0.90 * out_rt.sc_tool.qd_max[u] * out_rt.payload_v; if (pris && out_rt.is_t1) cap.qd_max_rad_s[u] = std::min(cap.qd_max_rad_s[u], 0.245); cap.qdd_max_rad_s2[u] = 0.85 * out_rt.sc_tool.qdd_max[u] * out_rt.payload_aj; jmax[u] *= out_rt.payload_aj; if (pris && j < out_rt.arm_dof) { out_rt.cart_a_max = std::min(out_rt.cart_a_max, 750.0 * out_rt.sc_tool.qdd_max[u] * out_rt.payload_aj); out_rt.cart_j_max = std::min(out_rt.cart_j_max, 750.0 * jmax[u]); } }
    for (int j = out_rt.nj; j < 11; ++j) cap.qd_max_rad_s[static_cast<std::size_t>(j)] = cap.qdd_max_rad_s2[static_cast<std::size_t>(j)] = jmax[static_cast<std::size_t>(j)] = 0.0;
    out_rt.cart_a_max = std::max(25.0, out_rt.cart_a_max); out_rt.cart_j_max = std::max(100.0, out_rt.cart_j_max);
    return (BuildJointMotionLimitsN(out_rt.sc_tool, jmax, out_rt.jlim, &cap) == LimitsStatus::OK) ? St::OK : Fail(out_err, Stage::P1_IK_AND_WEAVE, St::INVALID_CONFIG, {}, "JOINT_LIMITS_BUILD_FAILED", "joint_motion_limits_n_failed");
}
bool ComputeBaseAndWpPositionsRt(const BurstWorkcellRuntime& rt, const std::array<double, 11>& q, bool use_rtcp, Vec3& out_b, Vec3& out_w) noexcept { FkTransform tf{}, wtf{}; if (!ComputeTfRt(rt, q, use_rtcp, tf, &wtf)) return false; out_b = {wtf[3], wtf[7], wtf[11]}; out_w = (use_rtcp && rt.ext_dof > 0) ? Vec3{tf[3], tf[7], tf[11]} : out_b; return true; }
bool TransformSceneForPositionerPose(const BurstWorkcellRuntime& rt, const std::array<double, 11>& q, const planning::ValidatedSceneView& base_scene, planning::ValidatedSceneView& io_dyn_scene) noexcept {
    FkTransform wpt{}; if (!ComputeWorkpieceAndTrackTf(rt, q, wpt)) return false; const FkTransform dt = MulSe3(wpt, rt.inv_home_fp);
    for (std::size_t i = 0; i < base_scene.obstacles_base.size(); ++i) {
        const auto& s = base_scene.obstacles_base[i]; if (s.kind != "workpiece" && s.obstacle_id.rfind("pos_", 0) != 0 && s.obstacle_id.rfind("faceplate", 0) != 0) continue;
        auto& d = io_dyn_scene.obstacles_base[i]; const auto& p = s.center_base_mm; d.center_base_mm = {dt[0] * p[0] + dt[1] * p[1] + dt[2] * p[2] + dt[3], dt[4] * p[0] + dt[5] * p[1] + dt[6] * p[2] + dt[7], dt[8] * p[0] + dt[9] * p[1] + dt[10] * p[2] + dt[11]};
        for (int r = 0; r < 3; ++r) for (int c = 0; c < 3; ++c) d.rot_base_from_local[static_cast<std::size_t>(3 * r + c)] = dt[4 * r] * s.rot_base_from_local[static_cast<std::size_t>(c)] + dt[4 * r + 1] * s.rot_base_from_local[static_cast<std::size_t>(3 + c)] + dt[4 * r + 2] * s.rot_base_from_local[static_cast<std::size_t>(6 + c)];
    } return true;
}
BurstPreflightStatus GenerateBurstSamples(const BurstPreflightContext& ctx, const BurstWorkcellRuntime& rt, const std::vector<MotionSegmentIr>& segs, const std::vector<int16_t>& sw, std::vector<BurstTrajectorySamplePod>& samples, std::vector<uint8_t>& sample_rtcp, PreflightError& out_err) {
    std::array<double, 11> cur_q{}; for (int j = 0; j < rt.nj; ++j) cur_q[static_cast<std::size_t>(j)] = ctx.start_q11[static_cast<std::size_t>(j)]; double cum_s = 0.0;
    for (std::size_t i = 0; i < segs.size();) {
        const auto& seg = segs[i]; St st = St::OK; std::size_t j = i + 1u;
        if (IsZeroArcSwitch(seg)) {
            if (samples.size() + (samples.empty() ? 2u : 1u) > kMaxBurstSamples) return Fail(out_err, Stage::P2_VELOCITY_AND_T1, St::VELOCITY_OR_T1_EXCEEDED, seg.span, "ARC_SWITCH_PUSH_FAILED", "step_budget_exceeded");
            auto fill = [&](std::size_t, BurstTrajectorySamplePod& smp, std::size_t& loc, uint8_t& rtcp_f) { smp.path_s_mm = cum_s; loc = 0u; rtcp_f = (seg.use_rtcp && rt.ext_dof > 0) ? 1u : 0u; for (int k = 0; k < rt.nj; ++k) smp.q_rad[k] = cur_q[static_cast<std::size_t>(k)]; };
            st = PushSamplesAndTriggers(ctx, segs, i, 1u, sw, 2u, 0.0, cum_s, samples, sample_rtcp, fill, out_err);
        } else if (seg.kind == MotionPrimitiveKind::SLIN) {
            while (j < segs.size() && segs[j].kind == MotionPrimitiveKind::SLIN && segs[j].use_rtcp == seg.use_rtcp && segs[j].has_ext_axes == seg.has_ext_axes && segs[j].ex_ax_ignore_mask == seg.ex_ax_ignore_mask) ++j;
            st = AppendCartesianSpline(ctx, rt, segs, i, j, sw, cur_q, cum_s, samples, sample_rtcp, out_err);
        } else if (seg.kind == MotionPrimitiveKind::CIRC || seg.has_weave) { st = AppendCircOrWeave(ctx, rt, segs, i, sw, cur_q, cum_s, samples, sample_rtcp, out_err); }
        else if (IsJointPrim(seg.kind) || seg.space == TargetSpaceKind::JOINT_RAD) {
            if (seg.kind == MotionPrimitiveKind::PTP_SPLINE) while (j < segs.size() && segs[j].kind == MotionPrimitiveKind::PTP_SPLINE && segs[j].use_rtcp == seg.use_rtcp && segs[j].ex_ax_ignore_mask == seg.ex_ax_ignore_mask) ++j;
            else if (IsJointPrim(seg.kind) && seg.c_dis_mm > 0.0) while (j < segs.size() && (segs[j].kind == MotionPrimitiveKind::PTP || segs[j].kind == MotionPrimitiveKind::PTP_REL) && segs[j].use_rtcp == seg.use_rtcp && segs[j].ex_ax_ignore_mask == seg.ex_ax_ignore_mask && segs[j - 1u].c_dis_mm > 0.0) ++j;
            st = AppendJointGroup(ctx, rt, segs, i, j, sw, cur_q, cum_s, samples, sample_rtcp, out_err);
        } else if (IsLinPrim(seg)) {
            CartesianPose pa{};
            if (seg.c_dis_mm > 0.0 && ComputeTcpPoseRt(rt, cur_q, seg.use_rtcp, pa)) {
                auto nxt = [&](const MotionSegmentIr& s, const Vec3& p) -> Vec3 { return (s.kind == MotionPrimitiveKind::LIN_REL) ? Vec3{p[0] + s.target_xyz_rpy_mm_rad[0], p[1] + s.target_xyz_rpy_mm_rad[1], p[2] + s.target_xyz_rpy_mm_rad[2]} : Vec3{s.target_xyz_rpy_mm_rad[0], s.target_xyz_rpy_mm_rad[1], s.target_xyz_rpy_mm_rad[2]}; };
                Vec3 pxyz = nxt(seg, pa.xyz_mm); const double d0 = Norm3(Sub3(pxyz, pa.xyz_mm));
                if (std::isfinite(d0) && d0 >= 1.0e-3) while (j < segs.size() && (j - i) < MAX_LOOKAHEAD_SEGMENTS && IsLinPrim(segs[j]) && segs[j - 1u].c_dis_mm > 0.0 && segs[j].use_rtcp == seg.use_rtcp && segs[j].has_ext_axes == seg.has_ext_axes && segs[j].ex_ax_ignore_mask == seg.ex_ax_ignore_mask) { const Vec3 nxyz = nxt(segs[j], pxyz); const double dj = Norm3(Sub3(nxyz, pxyz)); if (!std::isfinite(dj) || dj < 1.0e-3) break; pxyz = nxyz; ++j; }
            }
            st = AppendLinLookahead(ctx, rt, segs, i, j, sw, cur_q, cum_s, samples, sample_rtcp, out_err);
        } else return Fail(out_err, Stage::P1_IK_AND_WEAVE, St::INVALID_CONFIG, seg.span, "UNSUPPORTED_SEGMENT_KIND", "unsupported_motion_primitive");
        if (st != St::OK) return st; i = j;
    }
    return St::OK;
}
}  // namespace robotcontroller::exec::detail

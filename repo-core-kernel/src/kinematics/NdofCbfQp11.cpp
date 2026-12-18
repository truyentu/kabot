#include "robotcore/kinematics/NdofCbfQp11.hpp"
#include "kinematics/GoldfarbIdnaniQp11.hpp"
#include "kinematics/NdofSolverInternal.hpp"
#include "robotcore/kinematics/NdofKinematics.hpp"
#include "robotcore/safety/SafetyDynamicLimits.hpp"
#include "robotcore/safety/WorkspaceZoneMonitor.hpp"
#include <cmath>
#include <limits>
namespace robotcore::kinematics {
namespace {
using namespace robotcore::safety;
using namespace detail;
using Vec3 = std::array<double, 3>;
constexpr std::size_t kN = kCbfMaxJoints; constexpr double kInf = std::numeric_limits<double>::infinity();
std::size_t Sz(int i) noexcept { return static_cast<std::size_t>(i); }
bool Fin(double v) noexcept { return std::isfinite(v); }
bool Fin3(const Vec3& v, double c = 1.0e7) noexcept { return Fin(v[0]) && Fin(v[1]) && Fin(v[2]) && std::abs(v[0]) <= c && std::abs(v[1]) <= c && std::abs(v[2]) <= c && (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]) <= c * c; }
double MaxD(double a, double b) noexcept { return (a > b) ? a : b; }
double MinD(double a, double b) noexcept { return (a < b) ? a : b; }
double ClampD(double v, double lo, double hi) noexcept { return (v < lo) ? lo : ((v > hi) ? hi : v); }
double Dot3(const Vec3& a, const Vec3& b) noexcept { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
Vec3 Cross3(const Vec3& a, const Vec3& b) noexcept { return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]}; }
double Ulp(double v) noexcept { const double m = std::abs(v); return MaxD(m - std::nextafter(m, 0.0), std::numeric_limits<double>::denorm_min()); }
template <std::size_t K> bool AllZeroU8(const uint8_t (&a)[K]) noexcept { uint8_t x = 0u; for (std::size_t i = 0; i < K; ++i) x |= a[i]; return x == 0u; }
bool ReconstructedVelValid(double prev, double pos, double vel, double app, double dt, double sc) noexcept {
    const double e = std::abs(app - vel), b = 8.0 * ((Ulp(prev) + Ulp(pos) + Ulp(vel * dt)) / dt + Ulp(vel));
    return Fin(e) && Fin(b) && e <= b && e <= 0x1p-26 * MaxD(sc, MaxD(std::abs(vel), std::abs(app)));
}
bool CholeskyM(int m, const std::array<double, 36>& A, std::array<double, 36>& L, double min_piv) noexcept {
    L.fill(0.0);
    for (int i = 0; i < m; ++i) for (int j = 0; j <= i; ++j) {
        double s = A[6u * Sz(i) + Sz(j)]; for (int k = 0; k < j; ++k) s -= L[6u * Sz(i) + Sz(k)] * L[6u * Sz(j) + Sz(k)];
        if (i == j) { if (!Fin(s) || s <= min_piv) return false; L[6u * Sz(i) + Sz(i)] = std::sqrt(s); }
        else { L[6u * Sz(i) + Sz(j)] = s / L[6u * Sz(j) + Sz(j)]; if (!Fin(L[6u * Sz(i) + Sz(j)])) return false; }
    }
    return true;
}
bool EvalOmega(double q0, double v0, double dt, double ql, double qh, double am, double jm, double ms, double v, double& ux, double& ld) noexcept {
    const double q1 = q0 + v * dt, a1 = (v - v0) / dt; JerkStoppingEnvelopePod env{};
    if (!Fin(q1) || !Fin(a1) || !ComputeJerkLimitedStoppingEnvelope(v, a1, am, jm, ms, env)) return false;
    ux = (q1 + env.max_delta_q) - qh; ld = ql - (q1 + env.min_delta_q); return Fin(ux) && Fin(ld);
}
bool SolveOmegaRoot(bool up, double q0, double v0, double dt, double ql, double qh, double am, double jm, double ms, double a, double fa, double b, double fb, double& out_v) noexcept {
    double wfa = fa, wfb = fb; int ls = 0; bool fb_f = false;
    for (int it = 0; it < 64; ++it) {
        if (b <= std::nextafter(a, b)) break;
        const double w = b - a; if (w <= 1.0e-13 * MaxD(1.0, MaxD(std::abs(a), std::abs(b))) && std::abs(up ? fa : fb) <= 1.0e-12) break;
        const double mid = a + 0.5 * w, den = wfb - wfa; double x = mid;
        if (!fb_f && Fin(den) && den > 0.0) { const double s = a - wfa * (w / den); if (Fin(s) && s > a + 0.02 * w && s < b - 0.02 * w) x = s; }
        if (!(x > a && x < b)) x = mid; if (!(x > a && x < b)) break;
        double ux = 0.0, lx = 0.0; if (!EvalOmega(q0, v0, dt, ql, qh, am, jm, ms, x, ux, lx)) return false;
        const double fx = up ? ux : -lx;
        if (up ? (fx <= 0.0) : (fx < 0.0)) { a = x; fa = wfa = fx; if (ls == 1) wfb *= 0.5; ls = 1; }
        else { b = x; fb = wfb = fx; if (ls == -1) wfa *= 0.5; ls = -1; }
        if (fx == 0.0) break; fb_f = ((b - a) > 0.5 * w);
    }
    out_v = up ? a : b; return Fin(out_v);
}
int TightenOmegaSide(bool up, double q0, double v0, double dt, double ql, double qh, double am, double jm, double ms, double& lo_i, double& hi_i) noexcept {
    double ue = 0.0, le = 0.0, uo = 0.0, lo = 0.0, root = 0.0;
    if (!EvalOmega(q0, v0, dt, ql, qh, am, jm, ms, up ? hi_i : lo_i, ue, le)) return -1;
    if ((up ? ue : le) <= 0.0) return 1;
    if (!EvalOmega(q0, v0, dt, ql, qh, am, jm, ms, up ? lo_i : hi_i, uo, lo)) return -1;
    const double vo = up ? uo : lo; if (vo > 0.0) return 0;
    if (vo == 0.0) { if (up) hi_i = lo_i; else lo_i = hi_i; return 1; }
    if (!SolveOmegaRoot(up, q0, v0, dt, ql, qh, am, jm, ms, lo_i, up ? uo : -le, hi_i, up ? ue : -lo, root)) return -1;
    if (up) hi_i = root; else lo_i = root; return (lo_i <= hi_i) ? 1 : 0;
}
struct WorldChainState { std::array<Rigid34, NDOF_MAX_ARM_JOINTS> tf_link{}; Rigid34 tf_wrist{}, tf_flange{}, tf_tcp{}; std::array<Vec3, kN> orig{}, ax{}; int wi = 0; };
bool StepJointWorld(const UrdfJoint11Pod& j, double qi, Rigid34& tf, Vec3& o_orig, Vec3& o_w, Rigid34& o_pre) noexcept {
    o_pre = MulRigid34(tf, MakeRpyPose(j.origin_xyz_mm, j.origin_rpy_rad));
    const double inv_n = 1.0 / std::hypot(j.axis[0], std::hypot(j.axis[1], j.axis[2]));
    const Vec3 u{j.axis[0] * inv_n, j.axis[1] * inv_n, j.axis[2] * inv_n}, us{j.sign * u[0], j.sign * u[1], j.sign * u[2]};
    o_orig = {o_pre.p[0], o_pre.p[1], o_pre.p[2]};
    o_w = {o_pre.r[0] * us[0] + o_pre.r[1] * us[1] + o_pre.r[2] * us[2], o_pre.r[3] * us[0] + o_pre.r[4] * us[1] + o_pre.r[5] * us[2], o_pre.r[6] * us[0] + o_pre.r[7] * us[1] + o_pre.r[8] * us[2]};
    if (!Fin3(o_orig, 1.0e9) || !Fin3(o_w, 2.0)) return false;
    if (j.kind == JointKind::REVOLUTE) {
        const double a = j.sign * qi;
        if (a == 0.0) tf = o_pre;
        else { const double c = std::cos(a), s = std::sin(a), v = 1.0 - c, ux = u[0], uy = u[1], uz = u[2]; tf = MulRigid34(o_pre, {{c + ux * ux * v, ux * uy * v - uz * s, ux * uz * v + uy * s, uy * ux * v + uz * s, c + uy * uy * v, uy * uz * v - ux * s, uz * ux * v - uy * s, uz * uy * v + ux * s, c + uz * uz * v}, {0, 0, 0}}); }
    } else { const double d = 1000.0 * qi; tf = o_pre; for (int r = 0; r < 3; ++r) tf.p[r] += d * o_w[Sz(r)]; }
    return Fin3({tf.p[0], tf.p[1], tf.p[2]}, 1.0e9);
}
bool EvalWorldChain(const UrdfChain11Pod& ch, const std::array<double, kN>& q, const Vec3& xyz, const Vec3& rpy, WorldChainState& ws) noexcept {
    const int arm = static_cast<int>(ch.arm_dof), trk = static_cast<int>(ch.ext_track_count); ws.wi = (arm >= 5) ? (arm - 2) : (arm - 1); Rigid34 tf{}, pre{};
    for (int k = 0; k < trk; ++k) if (!StepJointWorld(ch.joints[Sz(arm + k)], q[Sz(arm + k)], tf, ws.orig[Sz(arm + k)], ws.ax[Sz(arm + k)], pre)) return false;
    for (int i = 0; i < arm; ++i) { if (!StepJointWorld(ch.joints[Sz(i)], q[Sz(i)], tf, ws.orig[Sz(i)], ws.ax[Sz(i)], pre)) return false; if (i == ws.wi) ws.tf_wrist = pre; ws.tf_link[Sz(i)] = tf; }
    ws.tf_flange = MulRigid34(tf, MakeRpyPose(ch.flange_xyz_mm, ch.flange_rpy_rad)); ws.tf_tcp = MulRigid34(ws.tf_flange, MakeRpyPose(xyz, rpy));
    return Fin3({ws.tf_flange.p[0], ws.tf_flange.p[1], ws.tf_flange.p[2]}, 1.0e9) && Fin3({ws.tf_tcp.p[0], ws.tf_tcp.p[1], ws.tf_tcp.p[2]}, 1.0e9);
}
void EvalAnchorPointAndJac(const UrdfChain11Pod& ch, const WorldChainState& ws, CbfAnchorKind kind, uint8_t lidx, const Vec3& off, Vec3& p_out, std::array<double, 3u * kN>& jp) noexcept {
    jp.fill(0.0); if (kind == CbfAnchorKind::WORLD_STATIC) { p_out = off; return; }
    const int arm = static_cast<int>(ch.arm_dof), trk = static_cast<int>(ch.ext_track_count);
    const Rigid34* tf = (kind == CbfAnchorKind::ARM_LINK) ? &ws.tf_link[lidx] : ((kind == CbfAnchorKind::WRIST_CENTER) ? &ws.tf_wrist : ((kind == CbfAnchorKind::FLANGE) ? &ws.tf_flange : &ws.tf_tcp));
    const int aend = (kind == CbfAnchorKind::ARM_LINK) ? (static_cast<int>(lidx) + 1) : ((kind == CbfAnchorKind::WRIST_CENTER) ? ws.wi : arm);
    for (int r = 0; r < 3; ++r) p_out[Sz(r)] = tf->p[r] + tf->r[3 * r] * off[0] + tf->r[3 * r + 1] * off[1] + tf->r[3 * r + 2] * off[2];
    auto col = [&](int idx) noexcept {
        const auto u = Sz(idx);
        const Vec3 v = (ch.joints[u].kind == JointKind::REVOLUTE) ? Cross3(ws.ax[u], {p_out[0] - ws.orig[u][0], p_out[1] - ws.orig[u][1], p_out[2] - ws.orig[u][2]}) : Vec3{1000.0 * ws.ax[u][0], 1000.0 * ws.ax[u][1], 1000.0 * ws.ax[u][2]};
        jp[u] = v[0]; jp[kN + u] = v[1]; jp[2u * kN + u] = v[2];
    };
    for (int k = 0; k < trk; ++k) col(arm + k); for (int i = 0; i < aend; ++i) col(i);
}
void ProjectTaskRows(const UrdfChain11Pod& ch, const NdofJacobian6x11& jr, const FkTransform& tf_ref, int cols, double inv_l,
                     bool homog_prism, const std::array<double, 6>* tw, const std::array<double, 6>* w_in,
                     std::array<double, 66>& jt, std::array<double, 6>* bt, std::array<double, 6>* wt) noexcept {
    jt.fill(0.0);
    for (int c = 0; c < cols; ++c) {
        const auto u = Sz(c); const double lm = (homog_prism && ch.joints[u].kind == JointKind::PRISMATIC) ? 1.0e-3 : inv_l;
        for (std::size_t r = 0; r < 3u; ++r) jt[kN * r + u] = jr[kN * r + u] * lm;
        if (ch.task_mask == TaskSpaceMask::XYZ_YAW_4DOF) jt[3u * kN + u] = jr[5u * kN + u];
        else if (ch.task_mask == TaskSpaceMask::SE3_6DOF) for (std::size_t r = 3u; r < 6u; ++r) jt[kN * r + u] = jr[kN * r + u];
    }
    if (tw && bt) for (std::size_t r = 0; r < 3u; ++r) (*bt)[r] = (*tw)[r] * inv_l;
    if (w_in && wt) for (std::size_t r = 0; r < 3u; ++r) (*wt)[r] = (*w_in)[r];
    if (ch.task_mask == TaskSpaceMask::XYZ_YAW_4DOF) { if (tw && bt) (*bt)[3] = (*tw)[5]; if (w_in && wt) (*wt)[3] = (*w_in)[5]; }
    else if (ch.task_mask == TaskSpaceMask::XYZ_TOOL_AXIS_5DOF) {
        Vec3 u1{}, u2{}; BuildPerpBasis({tf_ref[2], tf_ref[6], tf_ref[10]}, u1, u2);
        if (tw && bt) { const Vec3 t3{(*tw)[3], (*tw)[4], (*tw)[5]}; (*bt)[3] = Dot3(u1, t3); (*bt)[4] = Dot3(u2, t3); }
        if (w_in && wt) (*wt)[3] = (*wt)[4] = (*w_in)[3];
        for (int c = 0; c < cols; ++c) { const auto u = Sz(c); const Vec3 jw{jr[3u * kN + u], jr[4u * kN + u], jr[5u * kN + u]}; jt[3u * kN + u] = Dot3(u1, jw); jt[4u * kN + u] = Dot3(u2, jw); }
    } else if (ch.task_mask == TaskSpaceMask::SE3_6DOF) {
        for (std::size_t r = 3u; r < 6u; ++r) { if (tw && bt) (*bt)[r] = (*tw)[r]; if (w_in && wt) (*wt)[r] = (*w_in)[r]; }
    }
}
bool EvalManipulability(const UrdfChain11Pod& ch, const std::array<double, kN>& q, const Vec3& xyz, const Vec3& rpy, double lsc, double& out_mu) noexcept {
    NdofJacobian6x11 jr{}; FkTransform tm{}; if (ComputeNdofArmJacobian(ch, q, xyz, rpy, jr, &tm) != NdofStatus::OK) return false;
    const int arm = static_cast<int>(ch.arm_dof), m = static_cast<int>(ch.task_mask);
    std::array<double, 66> rows{}; ProjectTaskRows(ch, jr, tm, arm, 1.0 / lsc, true, nullptr, nullptr, rows, nullptr, nullptr);
    std::array<double, 36> G{}, L{};
    for (int r = 0; r < m; ++r) for (int s = r; s < m; ++s) {
        double acc = 0.0; for (int c = 0; c < arm; ++c) acc += rows[kN * Sz(r) + Sz(c)] * rows[kN * Sz(s) + Sz(c)];
        if (!Fin(acc)) return false; G[6u * Sz(r) + Sz(s)] = G[6u * Sz(s) + Sz(r)] = acc;
    }
    if (!CholeskyM(m, G, L, 0.0)) { out_mu = 0.0; return true; }
    double prod = 1.0; for (int r = 0; r < m; ++r) prod *= L[7u * Sz(r)];
    out_mu = Fin(prod) ? prod : 0.0; return Fin(prod);
}
bool ValidZones(int nj, const WorkspaceZoneSetPod& zones) noexcept {
    if (zones.cartesian_count > MAX_WORKSPACE_ZONES || zones.axis_count > MAX_WORKSPACE_ZONES) return false;
    for (std::size_t i = 0; i < zones.cartesian_count; ++i) {
        const auto& z = zones.cartesian[i]; if (static_cast<uint8_t>(z.mode) > 3u) return false;
        if (z.mode != ZoneMode::DISABLED && (!Fin3(z.origin_xyz_mm, 1.0e6) || !Fin3(z.origin_rpy_rad, 100.0) || !Fin3(z.min_xyz_mm, 1.0e6) || !Fin3(z.max_xyz_mm, 1.0e6) ||
            z.min_xyz_mm[0] >= z.max_xyz_mm[0] || z.min_xyz_mm[1] >= z.max_xyz_mm[1] || z.min_xyz_mm[2] >= z.max_xyz_mm[2])) return false;
    }
    const uint16_t vm = static_cast<uint16_t>((1u << static_cast<unsigned>(nj)) - 1u);
    for (std::size_t i = 0; i < zones.axis_count; ++i) {
        const auto& z = zones.axis[i]; if (static_cast<uint8_t>(z.mode) > 3u) return false;
        if (z.mode == ZoneMode::DISABLED) continue;
        if (z.axis_mask == 0u || (z.axis_mask & static_cast<uint16_t>(~vm)) != 0u) return false;
        for (std::size_t u = 0; u < kN; ++u) {
            if (!Fin(z.min_rad[u]) || !Fin(z.max_rad[u]) || std::abs(z.min_rad[u]) > 1.0e4 || std::abs(z.max_rad[u]) > 1.0e4) return false;
            if (u < Sz(nj) && (((z.axis_mask >> static_cast<unsigned>(u)) & 1u) != 0u) && z.min_rad[u] >= z.max_rad[u]) return false;
        }
    }
    return true;
}
Vec3 ToZoneLocal(const Rigid34& oz, const Vec3& p) noexcept { const double dx = p[0] - oz.p[0], dy = p[1] - oz.p[1], dz = p[2] - oz.p[2]; return {oz.r[0] * dx + oz.r[3] * dy + oz.r[6] * dz, oz.r[1] * dx + oz.r[4] * dy + oz.r[7] * dz, oz.r[2] * dx + oz.r[5] * dy + oz.r[8] * dz}; }
double SignedCartBoxDist(const CartesianZonePod& z, const Rigid34& oz, const Vec3& p) noexcept { const Vec3 l = ToZoneLocal(oz, p); return MaxD(MaxD(l[0] - z.max_xyz_mm[0], z.min_xyz_mm[0] - l[0]), MaxD(MaxD(l[1] - z.max_xyz_mm[1], z.min_xyz_mm[1] - l[1]), MaxD(l[2] - z.max_xyz_mm[2], z.min_xyz_mm[2] - l[2]))); }
double AxisZoneMaxDist(int nj, const AxisZonePod& z, const std::array<double, kN>& q) noexcept { double md = -kInf; for (int j = 0; j < nj; ++j) if (((z.axis_mask >> static_cast<unsigned>(j)) & 1u) != 0u) md = MaxD(md, MaxD(q[Sz(j)] - z.max_rad[Sz(j)], z.min_rad[Sz(j)] - q[Sz(j)])); return md; }
bool AxisZonesClear(int nj, const WorkspaceZoneSetPod& zones, const std::array<double, kN>& q) noexcept {
    for (int j = 0; j < nj; ++j) if (std::abs(q[Sz(j)]) > 1.0e4) return false;
    bool hp = false; double bp = kInf;
    for (std::size_t i = 0; i < zones.axis_count; ++i) {
        const auto& z = zones.axis[i]; if (z.mode == ZoneMode::DISABLED) continue;
        const double md = AxisZoneMaxDist(nj, z, q);
        if (z.mode == ZoneMode::INSIDE_STOP) { if (md <= 0.0) return false; } else if (z.mode == ZoneMode::OUTSIDE_STOP) { if (md > 0.0) return false; } else if (!hp || md < bp) { hp = true; bp = md; }
    }
    return !hp || bp <= 0.0;
}
bool CartZonesClear(const WorldChainState& ws, const WorkspaceZoneSetPod& zones) noexcept {
    const std::array<Vec3, 3> pts{{{ws.tf_tcp.p[0], ws.tf_tcp.p[1], ws.tf_tcp.p[2]}, {ws.tf_flange.p[0], ws.tf_flange.p[1], ws.tf_flange.p[2]}, {ws.tf_wrist.p[0], ws.tf_wrist.p[1], ws.tf_wrist.p[2]}}};
    bool hp = false; double bp = kInf;
    for (std::size_t i = 0; i < zones.cartesian_count; ++i) {
        const auto& z = zones.cartesian[i]; if (z.mode == ZoneMode::DISABLED) continue;
        const Rigid34 oz = MakeRpyPose(z.origin_xyz_mm, z.origin_rpy_rad); const std::size_t np = z.check_flange_and_wrist ? 3u : 1u;
        if (z.mode == ZoneMode::INSIDE_PERMITTED) { double zd = -kInf; for (std::size_t pi = 0; pi < np; ++pi) zd = MaxD(zd, SignedCartBoxDist(z, oz, pts[pi])); if (!hp || zd < bp) { hp = true; bp = zd; } }
        else for (std::size_t pi = 0; pi < np; ++pi) { const double d = SignedCartBoxDist(z, oz, pts[pi]); if (z.mode == ZoneMode::INSIDE_STOP ? (d <= 0.0) : (d > 0.0)) return false; }
    }
    return !hp || bp <= 0.0;
}
int AnchorBodyId(CbfAnchorKind k, uint8_t li, int arm) noexcept { return (k == CbfAnchorKind::WORLD_STATIC) ? -1 : ((k == CbfAnchorKind::ARM_LINK) ? static_cast<int>(li) : ((k == CbfAnchorKind::WRIST_CENTER) ? (((arm >= 5) ? (arm - 2) : (arm - 1)) - 1) : (arm - 1))); }
bool ValidCollisionPairs(const UrdfChain11Pod& ch, const NdofCbfInputPod& in) noexcept {
    if (in.collision_pair_count > kMaxCbfCollisionPairs) return false;
    const int arm = static_cast<int>(ch.arm_dof);
    for (std::size_t i = 0; i < kMaxCbfCollisionPairs; ++i) {
        const auto& p = in.collision_pairs[i];
        if (i >= in.collision_pair_count) {
            if (p.offset_a_mm[0] != 0.0 || p.offset_a_mm[1] != 0.0 || p.offset_a_mm[2] != 0.0 || p.offset_b_mm[0] != 0.0 || p.offset_b_mm[1] != 0.0 || p.offset_b_mm[2] != 0.0 ||
                p.radius_a_mm != 0.0 || p.radius_b_mm != 0.0 || p.anchor_a != CbfAnchorKind::WORLD_STATIC || p.anchor_b != CbfAnchorKind::WORLD_STATIC || p.link_index_a != 0u || p.link_index_b != 0u || p.enabled != 0u || !AllZeroU8(p.reserved)) return false;
            continue;
        }
        if (p.enabled > 1u || !AllZeroU8(p.reserved) || static_cast<uint8_t>(p.anchor_a) > 4u || static_cast<uint8_t>(p.anchor_b) > 4u ||
            !Fin3(p.offset_a_mm, 1.0e6) || !Fin3(p.offset_b_mm, 1.0e6) || !Fin(p.radius_a_mm) || !Fin(p.radius_b_mm)) return false;
        if (p.enabled == 0u) continue;
        if (p.radius_a_mm < 0.0 || p.radius_b_mm < 0.0 || p.radius_a_mm > 1.0e6 || p.radius_b_mm > 1.0e6 || !(p.radius_a_mm + p.radius_b_mm > 0.0) || (p.anchor_a == CbfAnchorKind::WORLD_STATIC && p.anchor_b == CbfAnchorKind::WORLD_STATIC)) return false;
        if ((p.anchor_a == CbfAnchorKind::ARM_LINK ? (p.link_index_a >= ch.arm_dof) : (p.link_index_a != 0u)) || (p.anchor_b == CbfAnchorKind::ARM_LINK ? (p.link_index_b >= ch.arm_dof) : (p.link_index_b != 0u))) return false;
        if (AnchorBodyId(p.anchor_a, p.link_index_a, arm) == AnchorBodyId(p.anchor_b, p.link_index_b, arm)) return false;
    }
    return true;
}
void ProjNormalJac(int nj, const Vec3& n, const std::array<double, 3u * kN>& jp, std::array<double, kN>& g) noexcept { g.fill(0.0); for (int c = 0; c < nj; ++c) g[Sz(c)] = n[0] * jp[Sz(c)] + n[1] * jp[kN + Sz(c)] + n[2] * jp[2u * kN + Sz(c)]; }
NdofCbfStatus CommitBackupBraking(int nj, const NdofQpLimitsPod& lim, const SafetyDynamicLimitsPod& dyn, const NdofCbfConfigPod& cfg,
                                  const NdofCbfInputPod& in, CbfBackupReason reason, double mu_0, double eps_mm, uint8_t tcbf, double min_h, bool have_h, NdofCbfSolutionPod& out) noexcept {
    NdofCbfSolutionPod cand{}; const double dt = cfg.dt_s;
    for (int i = 0; i < nj; ++i) {
        const auto u = Sz(i); const double q0 = in.current_q[u], v0 = in.current_qd[u], a0 = (in.has_current_qdd != 0u) ? in.current_qdd[u] : 0.0;
        const double vm = lim.qd_max[u], am = lim.qdd_max[u], jm = dyn.j_max[u]; double a_tgt = 0.0;
        if (v0 != 0.0) {
            const double av = std::abs(v0), dj = jm * dt, rad = dj * dj + 8.0 * jm * av; if (!Fin(rad) || rad < 0.0) return NdofCbfStatus::NUMERICAL_FAULT;
            const double a_mag = MinD((4.0 * jm * av) / (dj + std::sqrt(rad)), av / dt); a_tgt = (v0 > 0.0) ? -a_mag : a_mag;
        }
        const double dag = 8.0 * MaxD(MaxD(MaxD(Ulp(am), Ulp(a0)), MaxD(Ulp(v0) / dt, Ulp(jm) * dt)), Ulp(MaxD(std::abs(q0), 1.0)) / (dt * dt));
        const double dvg = 8.0 * MaxD(Ulp(vm), Ulp(MaxD(std::abs(q0), 1.0)) / dt), vlim = (vm > 2.0 * dvg) ? (vm - dvg) : vm;
        double jl = a0 - jm * dt, jh = a0 + jm * dt, al = -am, ah = am;
        if (jh - jl > 2.0 * dag) { jl += dag; jh -= dag; } if (ah - al > 2.0 * dag) { al += dag; ah -= dag; }
        const double ac = (v0 == 0.0 && jl <= 0.0 && jh >= 0.0) ? 0.0 : ((jl <= ah && jh >= al) ? ClampD(a_tgt, MaxD(al, jl), MinD(ah, jh)) : ClampD(ClampD(a_tgt, al, ah), jl, jh));
        double vc = (v0 == 0.0 && ac == 0.0) ? 0.0 : ClampD(v0 + ac * dt, -vlim, vlim);
        const double qn = ClampD(q0 + vc * dt, lim.q_min[u], lim.q_max[u]);
        if (qn == lim.q_min[u] || qn == lim.q_max[u]) vc = ClampD((qn - q0) / dt, -vlim, vlim);
        const double ae = (vc - v0) / dt; if (!Fin(vc) || !Fin(qn) || !Fin(ae)) return NdofCbfStatus::NUMERICAL_FAULT;
        cand.dq_dt[u] = vc; cand.next_q[u] = qn; cand.next_qdd[u] = ae;
    }
    cand.min_barrier_h = have_h ? min_h : 0.0; cand.manipulability_mu = mu_0; cand.effective_margin_mm = eps_mm;
    cand.total_cbf_constraints = tcbf; cand.backup_active = 1u; cand.backup_reason = reason; cand.cbf_intervened = 1u;
    out = cand; return NdofCbfStatus::BACKUP_BRAKING;
}
}  // namespace
const char* ToString(NdofCbfStatus s) noexcept { static constexpr const char* k[] = {"OK", "BACKUP_BRAKING", "INVALID_MODEL", "INVALID_CONFIG", "INVALID_INPUT", "OUT_OF_LIMITS", "NUMERICAL_FAULT"}; return static_cast<unsigned>(s) < 7u ? k[static_cast<unsigned>(s)] : "UNKNOWN"; }
const char* ToString(CbfBackupReason r) noexcept { static constexpr const char* k[] = {"NONE", "EMPTY_BOX_OR_OMEGA", "QP_INFEASIBLE", "QP_MAX_ITERS", "QP_NUMERICAL_FAIL", "DEGENERATE_BARRIER", "POSTCHECK_FAILED", "CONSTRAINT_OVERFLOW"}; return static_cast<unsigned>(r) < 8u ? k[static_cast<unsigned>(r)] : "UNKNOWN"; }
bool IsValidNdofCbfConfig(const UrdfChain11Pod& ch, const NdofQpLimitsPod& lim, const SafetyDynamicLimitsPod& dyn, const NdofCbfConfigPod& cfg) noexcept {
    if (!IsValidUrdfChain11(ch)) return false;
    const int arm = static_cast<int>(ch.arm_dof), nj = arm + static_cast<int>(ch.ext_dof), m = static_cast<int>(ch.task_mask);
    if (lim.num_joints != nj || dyn.enabled != 1u || dyn.num_joints != nj || !AllZeroU8(dyn.reserved) || !Fin(dyn.braking_margin_scale) || dyn.braking_margin_scale < 1.0) return false;
    if (!AllZeroU8(cfg.reserved) || cfg.enforce_singularity > 1u || cfg.enforce_braking_omega > 1u || cfg.enforce_jerk > 1u || cfg.max_qp_iters == 0u || (arm < m && cfg.enforce_singularity == 1u)) return false;
    if (!Fin(cfg.dt_s) || cfg.dt_s <= 0.0 || cfg.dt_s > 1.0 || !Fin(cfg.linear_scale_mm) || cfg.linear_scale_mm <= 0.0 || !Fin(cfg.task_weight) || cfg.task_weight <= 0.0 ||
        !Fin(cfg.nullspace_limit_gain) || cfg.nullspace_limit_gain < 0.0 || !Fin(cfg.dls_lambda) || cfg.dls_lambda <= 0.0 || !Fin(cfg.tikhonov_eps) || cfg.tikhonov_eps < 0.0 ||
        !Fin(cfg.cbf_margin_eps) || cfg.cbf_margin_eps < 0.0 || !Fin(cfg.eps_teb_mm) || !Fin(cfg.eps_max_mm) || cfg.eps_teb_mm < 0.0 || cfg.eps_teb_mm > cfg.eps_max_mm || cfg.eps_max_mm > 1.0e5 ||
        !Fin(cfg.joint_teb_rad) || cfg.joint_teb_rad < 0.0 || cfg.joint_teb_rad > 10.0 || !Fin(cfg.joint_teb_m) || cfg.joint_teb_m < 0.0 || cfg.joint_teb_m > 10.0 ||
        !Fin(cfg.mu_min) || cfg.mu_min < 0.0 || (cfg.enforce_singularity == 1u && cfg.mu_min <= 0.0)) return false;
    for (double gm : {cfg.gamma_zone, cfg.gamma_collision, cfg.gamma_singularity, cfg.gamma_joint}) if (!Fin(gm) || !(gm * cfg.dt_s > 0.0) || !(gm * cfg.dt_s < 1.0)) return false;
    for (std::size_t i = 0; i < 6u; ++i) if (!Fin(cfg.task_vel_weights[i]) || cfg.task_vel_weights[i] <= 0.0) return false;
    if (ch.task_mask == TaskSpaceMask::XYZ_TOOL_AXIS_5DOF && (cfg.task_vel_weights[3] != cfg.task_vel_weights[4] || cfg.task_vel_weights[4] != cfg.task_vel_weights[5])) return false;
    for (int i = 0; i < static_cast<int>(kN); ++i) {
        const auto u = Sz(i);
        if (!Fin(lim.q_min[u]) || !Fin(lim.q_max[u]) || !Fin(lim.qd_max[u]) || !Fin(lim.qdd_max[u]) || !Fin(dyn.j_max[u]) || !Fin(cfg.joint_vel_weights[u])) return false;
        if (i < nj) { if (!(lim.q_min[u] < lim.q_max[u]) || !(lim.qd_max[u] > 0.0) || !(lim.qdd_max[u] > 0.0) || !(dyn.j_max[u] > 0.0) || !(cfg.joint_vel_weights[u] > 0.0)) return false; }
        else if (dyn.j_max[u] != 0.0) return false;
    }
    return true;
}

NdofCbfStatus SolveNdofCbfQp11(const UrdfChain11Pod& ch, const NdofQpLimitsPod& lim, const SafetyDynamicLimitsPod& dyn,
                               const NdofCbfConfigPod& cfg, const NdofCbfInputPod& in, NdofCbfSolutionPod& out, const WorkspaceZoneSetPod* zones) noexcept {
    if (!IsValidUrdfChain11(ch)) return NdofCbfStatus::INVALID_MODEL;
    if (!IsValidNdofCbfConfig(ch, lim, dyn, cfg)) return NdofCbfStatus::INVALID_CONFIG;
    if (in.mode == NdofCbfObjectiveMode::NOMINAL_JOINT_VEL_OSCBF && !(cfg.tikhonov_eps > 0.0)) return NdofCbfStatus::INVALID_CONFIG;
    const int arm = static_cast<int>(ch.arm_dof), ext = static_cast<int>(ch.ext_dof), nj = arm + ext, m = static_cast<int>(ch.task_mask);
    if (zones != nullptr && !ValidZones(nj, *zones)) return NdofCbfStatus::INVALID_CONFIG;
    if (static_cast<uint8_t>(in.mode) > 1u || in.has_current_qdd > 1u || !AllZeroU8(in.reserved) || (cfg.enforce_jerk == 1u && in.has_current_qdd == 0u) ||
        !Fin3(in.tcp_xyz_mm) || !Fin3(in.tcp_rpy_rad, 1.0e3) || !Fin(in.adaptive_margin_mm) || in.adaptive_margin_mm < 0.0 || !ValidCollisionPairs(ch, in)) return NdofCbfStatus::INVALID_INPUT;
    for (double tw : in.desired_twist_wp) if (!Fin(tw)) return NdofCbfStatus::INVALID_INPUT;
    for (int i = 0; i < static_cast<int>(kN); ++i) {
        const auto u = Sz(i);
        if (!Fin(in.current_q[u]) || !Fin(in.current_qd[u]) || !Fin(in.current_qdd[u]) || !Fin(in.nominal_qd[u])) return NdofCbfStatus::INVALID_INPUT;
        if (i >= nj && (in.current_q[u] != 0.0 || in.current_qd[u] != 0.0 || in.current_qdd[u] != 0.0 || in.nominal_qd[u] != 0.0)) return NdofCbfStatus::INVALID_INPUT;
    }
    for (int i = 0; i < nj; ++i) if (in.current_q[Sz(i)] < lim.q_min[Sz(i)] || in.current_q[Sz(i)] > lim.q_max[Sz(i)]) return NdofCbfStatus::OUT_OF_LIMITS;

    const double dt = cfg.dt_s, eps_mm = ClampD(in.adaptive_margin_mm, cfg.eps_teb_mm, cfg.eps_max_mm);
    WorldChainState ws{}; if (!EvalWorldChain(ch, in.current_q, in.tcp_xyz_mm, in.tcp_rpy_rad, ws)) return NdofCbfStatus::NUMERICAL_FAULT;
    double mu_0 = 0.0; if (arm >= m && !EvalManipulability(ch, in.current_q, in.tcp_xyz_mm, in.tcp_rpy_rad, cfg.linear_scale_mm, mu_0)) return NdofCbfStatus::NUMERICAL_FAULT;

    // 1. Task Jacobian J_t & Objective (H, g).
    NdofJacobian6x11 j_raw{}; FkTransform tf_ref{};
    const bool use_wc = (in.mode == NdofCbfObjectiveMode::DESIRED_TWIST_WORKCELL) || (ext > 0) || (ch.positioner_configured != 0u);
    if ((use_wc ? ComputeNdofWorkcellRelativeFkAndJacobian(ch, in.current_q, in.tcp_xyz_mm, in.tcp_rpy_rad, tf_ref, j_raw)
                : ComputeNdofArmJacobian(ch, in.current_q, in.tcp_xyz_mm, in.tcp_rpy_rad, j_raw, &tf_ref)) != NdofStatus::OK) return NdofCbfStatus::NUMERICAL_FAULT;
    std::array<double, 66> jt{}; std::array<double, 6> bt{}, wt{};
    ProjectTaskRows(ch, j_raw, tf_ref, nj, 1.0 / cfg.linear_scale_mm, false, &in.desired_twist_wp, &cfg.task_vel_weights, jt, &bt, &wt);
    GiProblem11 qp{}; qp.n = nj; qp.max_iters = cfg.max_qp_iters;
    std::array<double, kN> g_lim{};
    for (int i = 0; i < nj; ++i) { const auto u = Sz(i); const double sp = MaxD(1.0e-6, lim.q_max[u] - lim.q_min[u]); g_lim[u] = -cfg.nullspace_limit_gain * ((in.current_q[u] - 0.5 * (lim.q_min[u] + lim.q_max[u])) / (sp * sp)); }
    if (in.mode == NdofCbfObjectiveMode::NOMINAL_JOINT_VEL_OSCBF) {
        std::array<double, 36> Am{}, Lm{};
        for (int r = 0; r < m; ++r) for (int s = r; s < m; ++s) {
            double acc = (r == s) ? (cfg.dls_lambda * cfg.dls_lambda) : 0.0;
            for (int c = 0; c < nj; ++c) acc += jt[kN * Sz(r) + Sz(c)] * jt[kN * Sz(s) + Sz(c)];
            Am[6u * Sz(r) + Sz(s)] = Am[6u * Sz(s) + Sz(r)] = acc;
        }
        if (!CholeskyM(m, Am, Lm, 1.0e-18)) return NdofCbfStatus::NUMERICAL_FAULT;
        std::array<double, 66> jp{}; std::array<double, kN * kN> Np{};
        for (int c = 0; c < nj; ++c) {
            std::array<double, 6> w{}, y{};
            for (int r = 0; r < m; ++r) { double s = jt[kN * Sz(r) + Sz(c)]; for (int k = 0; k < r; ++k) s -= Lm[6u * Sz(r) + Sz(k)] * w[Sz(k)]; w[Sz(r)] = s / Lm[7u * Sz(r)]; }
            for (int r = m - 1; r >= 0; --r) { double s = w[Sz(r)]; for (int k = r + 1; k < m; ++k) s -= Lm[6u * Sz(k) + Sz(r)] * y[Sz(k)]; y[Sz(r)] = s / Lm[7u * Sz(r)]; jp[6u * Sz(c) + Sz(r)] = y[Sz(r)]; }
        }
        for (int i = 0; i < nj; ++i) for (int j = 0; j < nj; ++j) { double s = (i == j) ? 1.0 : 0.0; for (int r = 0; r < m; ++r) s -= jp[6u * Sz(i) + Sz(r)] * jt[kN * Sz(r) + Sz(j)]; Np[kN * Sz(i) + Sz(j)] = s; }
        for (int i = 0; i < nj; ++i) for (int j = 0; j < nj; ++j) {
            double hij = (i == j) ? cfg.tikhonov_eps : 0.0;
            for (int k = 0; k < nj; ++k) hij += Np[kN * Sz(k) + Sz(i)] * cfg.joint_vel_weights[Sz(k)] * Np[kN * Sz(k) + Sz(j)];
            for (int r = 0; r < m; ++r) hij += cfg.task_weight * wt[Sz(r)] * jt[kN * Sz(r) + Sz(i)] * jt[kN * Sz(r) + Sz(j)];
            qp.H[kN * Sz(i) + Sz(j)] = hij;
        }
        for (int i = 0; i < nj; ++i) { double gi = 0.0; for (int j = 0; j < nj; ++j) gi -= qp.H[kN * Sz(i) + Sz(j)] * in.nominal_qd[Sz(j)] + Np[kN * Sz(j) + Sz(i)] * g_lim[Sz(j)]; qp.g[Sz(i)] = gi; }
    } else {
        for (int i = 0; i < nj; ++i) { qp.H[kN * Sz(i) + Sz(i)] = cfg.joint_vel_weights[Sz(i)] + cfg.tikhonov_eps; qp.g[Sz(i)] = -g_lim[Sz(i)]; }
        for (int r = 0; r < m; ++r) { const double we = cfg.task_weight * wt[Sz(r)]; for (int i = 0; i < nj; ++i) { const double jri = jt[kN * Sz(r) + Sz(i)]; qp.g[Sz(i)] -= we * jri * bt[Sz(r)]; for (int k = 0; k < nj; ++k) qp.H[kN * Sz(i) + Sz(k)] += we * jri * jt[kN * Sz(r) + Sz(k)]; } }
    }

    // 2. Family (a) AxisZonePod + Barrier accumulator.
    double min_h = kInf; bool have_h = false;
    auto push_cbf = [&](const std::array<double, kN>& g, double hv, double gm) noexcept -> bool {
        if (qp.m >= static_cast<int>(kMaxCbfConstraints)) return false;
        const auto um = Sz(qp.m); for (int c = 0; c < nj; ++c) qp.C[kN * um + Sz(c)] = g[Sz(c)];
        qp.d[um] = -gm * hv + cfg.cbf_margin_eps; ++qp.m; if (!have_h || hv < min_h) { min_h = hv; have_h = true; } return true;
    };
    auto fail_backup = [&](CbfBackupReason r) noexcept { return CommitBackupBraking(nj, lim, dyn, cfg, in, r, mu_0, eps_mm, static_cast<uint8_t>(qp.m), min_h, have_h, out); };
    const bool q0_ax_clr = (zones != nullptr && zones->axis_count > 0u) && AxisZonesClear(nj, *zones, in.current_q);
    const bool q0_ca_clr = (zones != nullptr && zones->cartesian_count > 0u) && CartZonesClear(ws, *zones);
    std::array<double, kN> q_eff_min = lim.q_min, q_eff_max = lim.q_max;
    if (zones != nullptr) {
        int bpa = -1; double bpd = kInf;
        for (std::size_t i = 0; i < zones->axis_count; ++i) { const auto& z = zones->axis[i]; if (z.mode != ZoneMode::INSIDE_PERMITTED) continue; const double md = AxisZoneMaxDist(nj, z, in.current_q); if (md < bpd) { bpd = md; bpa = static_cast<int>(i); } }
        auto isect = [&](const AxisZonePod& z) noexcept { for (int j = 0; j < nj; ++j) if (((z.axis_mask >> static_cast<unsigned>(j)) & 1u) != 0u) { q_eff_min[Sz(j)] = MaxD(q_eff_min[Sz(j)], z.min_rad[Sz(j)]); q_eff_max[Sz(j)] = MinD(q_eff_max[Sz(j)], z.max_rad[Sz(j)]); } };
        if (bpa >= 0) isect(zones->axis[Sz(bpa)]);
        for (std::size_t i = 0; i < zones->axis_count; ++i) {
            const auto& z = zones->axis[i]; if (z.mode == ZoneMode::OUTSIDE_STOP) { isect(z); continue; } else if (z.mode != ZoneMode::INSIDE_STOP) continue;
            int cnt = 0, sgl = -1; for (int j = 0; j < nj; ++j) if (((z.axis_mask >> static_cast<unsigned>(j)) & 1u) != 0u) { ++cnt; sgl = j; }
            if (cnt == 1) {
                const auto u = Sz(sgl);
                if (in.current_q[u] < z.min_rad[u] || (in.current_q[u] <= z.max_rad[u] && (in.current_q[u] - z.min_rad[u]) <= (z.max_rad[u] - in.current_q[u]))) q_eff_max[u] = MinD(q_eff_max[u], std::nextafter(z.min_rad[u], -kInf));
                else q_eff_min[u] = MaxD(q_eff_min[u], std::nextafter(z.max_rad[u], +kInf));
            } else if (cnt >= 2) {
                std::array<double, kN> e{}, gr{}; double em = 0.0, hv = 0.0;
                for (int j = 0; j < nj; ++j) if (((z.axis_mask >> static_cast<unsigned>(j)) & 1u) != 0u) { const auto u = Sz(j); e[u] = (in.current_q[u] > z.max_rad[u]) ? (in.current_q[u] - z.max_rad[u]) : ((in.current_q[u] < z.min_rad[u]) ? (in.current_q[u] - z.min_rad[u]) : 0.0); em = MaxD(em, std::abs(e[u])); }
                if (em > 0.0) {
                    double s2 = 0.0, t2 = 0.0; for (int j = 0; j < nj; ++j) if (e[Sz(j)] != 0.0) { const double r = e[Sz(j)] / em; s2 += r * r; }
                    const double sc = std::sqrt(s2);
                    for (int j = 0; j < nj; ++j) if (((z.axis_mask >> static_cast<unsigned>(j)) & 1u) != 0u) { const auto u = Sz(j); gr[u] = (e[u] / em) / sc; const double tj = (ch.joints[u].kind == JointKind::PRISMATIC) ? cfg.joint_teb_m : cfg.joint_teb_rad; t2 += gr[u] * gr[u] * tj * tj; }
                    hv = em * sc - std::sqrt(t2);
                } else {
                    double dp = kInf, bs = 1.0; int bj = -1;
                    for (int j = 0; j < nj; ++j) if (((z.axis_mask >> static_cast<unsigned>(j)) & 1u) != 0u) { const auto u = Sz(j); const double dl = in.current_q[u] - z.min_rad[u], du = z.max_rad[u] - in.current_q[u]; if (dl < dp) { dp = dl; bj = j; bs = -1.0; } if (du < dp) { dp = du; bj = j; bs = +1.0; } }
                    gr[Sz(bj)] = bs; hv = -dp - ((ch.joints[Sz(bj)].kind == JointKind::PRISMATIC) ? cfg.joint_teb_m : cfg.joint_teb_rad);
                }
                if (!push_cbf(gr, hv, cfg.gamma_zone)) return fail_backup(CbfBackupReason::CONSTRAINT_OVERFLOW);
            }
        }
    }

    // 3. Family (e) Hard Omega box + soft TEB ZCBF transition + inward ULP guard.
    std::array<double, kN> lo_hard{}, hi_hard{}, dv_ulp{};
    for (int i = 0; i < nj; ++i) {
        const auto u = Sz(i); if (!(q_eff_min[u] < q_eff_max[u])) return fail_backup(CbfBackupReason::EMPTY_BOX_OR_OMEGA);
        const double q0 = in.current_q[u], v0 = in.current_qd[u], a0 = (in.has_current_qdd != 0u) ? in.current_qdd[u] : 0.0;
        const double vm = lim.qd_max[u], am = lim.qdd_max[u], jm = dyn.j_max[u], ms = dyn.braking_margin_scale;
        double li = MaxD(-vm, (q_eff_min[u] - q0) / dt), hi = MinD(+vm, (q_eff_max[u] - q0) / dt);
        if (lim.enforce_acceleration) { li = MaxD(li, v0 - am * dt); hi = MinD(hi, v0 + am * dt); }
        if (cfg.enforce_jerk == 1u) { li = MaxD(li, v0 + (a0 - jm * dt) * dt); hi = MinD(hi, v0 + (a0 + jm * dt) * dt); }
        if (!Fin(li) || !Fin(hi) || li > hi) return fail_backup(CbfBackupReason::EMPTY_BOX_OR_OMEGA);
        if (cfg.enforce_braking_omega == 1u) {
            const int ru = TightenOmegaSide(true, q0, v0, dt, q_eff_min[u], q_eff_max[u], am, jm, ms, li, hi);
            if (ru < 0) return NdofCbfStatus::NUMERICAL_FAULT; if (ru == 0) return fail_backup(CbfBackupReason::EMPTY_BOX_OR_OMEGA);
            const int rl = TightenOmegaSide(false, q0, v0, dt, q_eff_min[u], q_eff_max[u], am, jm, ms, li, hi);
            if (rl < 0) return NdofCbfStatus::NUMERICAL_FAULT; if (rl == 0) return fail_backup(CbfBackupReason::EMPTY_BOX_OR_OMEGA);
        }
        lo_hard[u] = li; hi_hard[u] = hi;
        const double teb = (ch.joints[u].kind == JointKind::PRISMATIC) ? cfg.joint_teb_m : cfg.joint_teb_rad, qht = q_eff_max[u] - teb, qlt = q_eff_min[u] + teb;
        if (teb > 0.0 && qlt < qht && (cfg.enforce_braking_omega == 1u || cfg.gamma_joint * (qht - qlt) > 2.0 * cfg.cbf_margin_eps)) {
            double lu = li, hu = hi, ll = li, hl = hi; bool u_fail = false, l_fail = false;
            if (q0 < qht && cfg.enforce_braking_omega == 1u) { const int rtu = TightenOmegaSide(true, q0, v0, dt, q_eff_min[u], qht, am, jm, ms, lu, hu); if (rtu < 0) return NdofCbfStatus::NUMERICAL_FAULT; u_fail = (rtu == 0); }
            else hu = cfg.gamma_joint * (qht - q0) - cfg.cbf_margin_eps;
            if (q0 > qlt && cfg.enforce_braking_omega == 1u) { const int rtl = TightenOmegaSide(false, q0, v0, dt, qlt, q_eff_max[u], am, jm, ms, ll, hl); if (rtl < 0) return NdofCbfStatus::NUMERICAL_FAULT; l_fail = (rtl == 0); }
            else ll = -cfg.gamma_joint * (q0 - qlt) + cfg.cbf_margin_eps;
            const bool u_bel = u_fail || (hu < li), l_abv = l_fail || (ll > hi);
            const double hc = u_bel ? li : MinD(hi, hu), lc = l_abv ? hi : MaxD(li, ll);
            if (!(u_bel && l_abv) && lc <= hc) { li = lc; hi = hc; }
        }
        double dv = MaxD(MaxD(Ulp(MaxD(std::abs(v0), vm)), Ulp(MaxD(std::abs(q0), MaxD(std::abs(lim.q_min[u]), std::abs(lim.q_max[u])))) / dt), MaxD(Ulp(am), Ulp(a0)) * dt);
        if (cfg.enforce_jerk == 1u) dv = MaxD(dv, Ulp(jm) * dt * dt);
        dv_ulp[u] = dv; if (hi - li > 16.0 * dv) { li += 8.0 * dv; hi -= 8.0 * dv; }
        qp.lo[u] = li; qp.hi[u] = hi;
    }

    // 4. Family (b) CartesianZonePod.
    if (zones != nullptr && zones->cartesian_count > 0u) {
        std::array<Vec3, 3> pts{}; std::array<std::array<double, 3u * kN>, 3> jpts{};
        EvalAnchorPointAndJac(ch, ws, CbfAnchorKind::TCP, 0u, {0, 0, 0}, pts[0], jpts[0]); EvalAnchorPointAndJac(ch, ws, CbfAnchorKind::FLANGE, 0u, {0, 0, 0}, pts[1], jpts[1]); EvalAnchorPointAndJac(ch, ws, CbfAnchorKind::WRIST_CENTER, 0u, {0, 0, 0}, pts[2], jpts[2]);
        auto emit6 = [&](const CartesianZonePod& z, const Rigid34& oz) noexcept -> bool {
            for (std::size_t pi = 0; pi < (z.check_flange_and_wrist ? 3u : 1u); ++pi) {
                const Vec3 l = ToZoneLocal(oz, pts[pi]);
                for (int k = 0; k < 3; ++k) {
                    std::array<double, kN> gl{}, gu{}; ProjNormalJac(nj, {oz.r[k], oz.r[3 + k], oz.r[6 + k]}, jpts[pi], gl); for (int c = 0; c < nj; ++c) gu[Sz(c)] = -gl[Sz(c)];
                    if (!push_cbf(gl, (l[Sz(k)] - z.min_xyz_mm[Sz(k)]) - eps_mm, cfg.gamma_zone) || !push_cbf(gu, (z.max_xyz_mm[Sz(k)] - l[Sz(k)]) - eps_mm, cfg.gamma_zone)) return false;
                }
            }
            return true;
        };
        int bp = -1; double bpd = kInf; Rigid34 boz{};
        for (std::size_t i = 0; i < zones->cartesian_count; ++i) {
            const auto& z = zones->cartesian[i]; if (z.mode == ZoneMode::DISABLED) continue;
            const Rigid34 oz = MakeRpyPose(z.origin_xyz_mm, z.origin_rpy_rad); const std::size_t np = z.check_flange_and_wrist ? 3u : 1u;
            if (z.mode == ZoneMode::INSIDE_PERMITTED) {
                double zd = -kInf; for (std::size_t pi = 0; pi < np; ++pi) zd = MaxD(zd, SignedCartBoxDist(z, oz, pts[pi]));
                if (zd < bpd) { bpd = zd; bp = static_cast<int>(i); boz = oz; }
            } else if (z.mode == ZoneMode::OUTSIDE_STOP) { if (!emit6(z, oz)) return fail_backup(CbfBackupReason::CONSTRAINT_OVERFLOW); }
            else for (std::size_t pi = 0; pi < np; ++pi) {
                const Vec3 l = ToZoneLocal(oz, pts[pi]); Vec3 e{0, 0, 0}, nl{0, 0, 0};
                for (std::size_t k = 0; k < 3u; ++k) e[k] = (l[k] > z.max_xyz_mm[k]) ? (l[k] - z.max_xyz_mm[k]) : ((l[k] < z.min_xyz_mm[k]) ? (l[k] - z.min_xyz_mm[k]) : 0.0);
                const double de = std::hypot(e[0], std::hypot(e[1], e[2])); double hv = 0.0;
                if (de > 0.0) { nl = {e[0] / de, e[1] / de, e[2] / de}; hv = de - eps_mm; }
                else { double dp = kInf; for (std::size_t k = 0; k < 3u; ++k) { const double dl = l[k] - z.min_xyz_mm[k], du = z.max_xyz_mm[k] - l[k]; if (dl < dp) { dp = dl; nl = {0, 0, 0}; nl[k] = -1.0; } if (du < dp) { dp = du; nl = {0, 0, 0}; nl[k] = +1.0; } } hv = -dp - eps_mm; }
                std::array<double, kN> gr{}; ProjNormalJac(nj, {oz.r[0] * nl[0] + oz.r[1] * nl[1] + oz.r[2] * nl[2], oz.r[3] * nl[0] + oz.r[4] * nl[1] + oz.r[5] * nl[2], oz.r[6] * nl[0] + oz.r[7] * nl[1] + oz.r[8] * nl[2]}, jpts[pi], gr);
                if (!push_cbf(gr, hv, cfg.gamma_zone)) return fail_backup(CbfBackupReason::CONSTRAINT_OVERFLOW);
            }
        }
        if (bp >= 0 && !emit6(zones->cartesian[Sz(bp)], boz)) return fail_backup(CbfBackupReason::CONSTRAINT_OVERFLOW);
    }

    // 5. Family (c) Collision spheres & Family (d) Singularity manipulability barrier.
    for (uint8_t k = 0; k < in.collision_pair_count; ++k) {
        const auto& pr = in.collision_pairs[k]; if (pr.enabled == 0u) continue;
        Vec3 pa{}, pb{}; std::array<double, 3u * kN> ja{}, jb{}, jd{};
        EvalAnchorPointAndJac(ch, ws, pr.anchor_a, pr.link_index_a, pr.offset_a_mm, pa, ja);
        EvalAnchorPointAndJac(ch, ws, pr.anchor_b, pr.link_index_b, pr.offset_b_mm, pb, jb);
        const Vec3 df{pa[0] - pb[0], pa[1] - pb[1], pa[2] - pb[2]}; const double ds = std::hypot(df[0], std::hypot(df[1], df[2]));
        if (!Fin(ds) || ds <= 1.0e-9) return fail_backup(CbfBackupReason::DEGENERATE_BARRIER);
        for (std::size_t t = 0; t < 3u * kN; ++t) jd[t] = ja[t] - jb[t];
        std::array<double, kN> gr{}; ProjNormalJac(nj, {df[0] / ds, df[1] / ds, df[2] / ds}, jd, gr);
        if (!push_cbf(gr, ds - (pr.radius_a_mm + pr.radius_b_mm) - eps_mm, cfg.gamma_collision)) return fail_backup(CbfBackupReason::CONSTRAINT_OVERFLOW);
    }
    if (cfg.enforce_singularity == 1u) {
        std::array<double, kN> gr{}; constexpr double hfd = 1.0e-6;
        for (int c = 0; c < arm; ++c) {
            auto qp_q = in.current_q, qm_q = in.current_q; qp_q[Sz(c)] += hfd; qm_q[Sz(c)] -= hfd; double mp = 0.0, mm = 0.0;
            if (!EvalManipulability(ch, qp_q, in.tcp_xyz_mm, in.tcp_rpy_rad, cfg.linear_scale_mm, mp) || !EvalManipulability(ch, qm_q, in.tcp_xyz_mm, in.tcp_rpy_rad, cfg.linear_scale_mm, mm)) return NdofCbfStatus::NUMERICAL_FAULT;
            gr[Sz(c)] = (mp - mm) / (2.0 * hfd);
        }
        if (!push_cbf(gr, mu_0 - cfg.mu_min, cfg.gamma_singularity)) return fail_backup(CbfBackupReason::CONSTRAINT_OVERFLOW);
    }

    // 6. Solve QP & Round-trip post-check matching SafetyShield::Verify v2.
    GiSolution11 sol{}; const GiStatus gst = SolveGoldfarbIdnani11(qp, sol);
    if (gst != GiStatus::OK) return fail_backup(gst == GiStatus::INFEASIBLE ? CbfBackupReason::QP_INFEASIBLE : (gst == GiStatus::MAX_ITERS ? CbfBackupReason::QP_MAX_ITERS : CbfBackupReason::QP_NUMERICAL_FAIL));
    auto check_rt = [&](int i, double vc, double& qn, double& qrt, double& qddn) noexcept -> bool {
        const auto u = Sz(i); const double q0 = in.current_q[u], v0 = in.current_qd[u], a0 = (in.has_current_qdd != 0u) ? in.current_qdd[u] : 0.0;
        if (!Fin(vc) || std::abs(vc) > lim.qd_max[u]) return false;
        qn = ClampD(q0 + vc * dt, lim.q_min[u], lim.q_max[u]); if (!Fin(qn) || qn < q_eff_min[u] || qn > q_eff_max[u]) return false;
        const double wanted = (qn - q0) / dt;
        if (!Fin(wanted) || std::abs(wanted) > lim.qd_max[u] || !ReconstructedVelValid(q0, qn, vc, wanted, dt, lim.qd_max[u])) return false;
        qrt = ClampD(q0 + wanted * dt, lim.q_min[u], lim.q_max[u]); const double qdrt = (qrt - q0) / dt; qddn = (qdrt - v0) / dt;
        if (!Fin(qrt) || qrt < q_eff_min[u] || qrt > q_eff_max[u] || !Fin(qdrt) || std::abs(qdrt) > lim.qd_max[u] || !Fin(qddn) || !ReconstructedVelValid(q0, qrt, wanted, qdrt, dt, lim.qd_max[u])) return false;
        if (lim.enforce_acceleration && (wanted < v0 - lim.qdd_max[u] * dt || wanted > v0 + lim.qdd_max[u] * dt || std::abs(qddn) > lim.qdd_max[u])) return false;
        if (cfg.enforce_jerk == 1u && (wanted < v0 + (a0 - dyn.j_max[u] * dt) * dt || wanted > v0 + (a0 + dyn.j_max[u] * dt) * dt || !Fin((qddn - a0) / dt) || std::abs((qddn - a0) / dt) > dyn.j_max[u])) return false;
        if (cfg.enforce_braking_omega == 1u) {
            double u1 = 0.0, l1 = 0.0; JerkStoppingEnvelopePod env{};
            if (!EvalOmega(q0, v0, dt, q_eff_min[u], q_eff_max[u], lim.qdd_max[u], dyn.j_max[u], dyn.braking_margin_scale, wanted, u1, l1) || u1 > 0.0 || l1 > 0.0) return false;
            if (!ComputeJerkLimitedStoppingEnvelope(qdrt, qddn, lim.qdd_max[u], dyn.j_max[u], dyn.braking_margin_scale, env) || !(qrt + env.max_delta_q <= q_eff_max[u]) || !(qrt + env.min_delta_q >= q_eff_min[u])) return false;
        }
        return true;
    };
    NdofCbfSolutionPod cand{}; std::array<double, kN> q_rt_arr{}; bool nudged = false;
    for (int i = 0; i < nj; ++i) {
        const auto u = Sz(i); double qn = 0.0, qrt = 0.0, qddn = 0.0, vc = sol.x[u];
        if (!check_rt(i, vc, qn, qrt, qddn)) {
            bool fixed = false; const double mid = 0.5 * (lo_hard[u] + hi_hard[u]), d1 = (vc > mid) ? -1.0 : 1.0;
            for (double mult : {1.0, 2.0, 4.0, 8.0, 16.0, 32.0}) { for (double dir : {d1, -d1}) { const double vt = ClampD(vc + dir * mult * dv_ulp[u], lo_hard[u], hi_hard[u]); if (check_rt(i, vt, qn, qrt, qddn)) { vc = vt; fixed = true; nudged = true; break; } } if (fixed) break; }
            if (!fixed) return fail_backup(CbfBackupReason::POSTCHECK_FAILED);
        }
        cand.dq_dt[u] = vc; cand.next_q[u] = qn; cand.next_qdd[u] = qddn; q_rt_arr[u] = qrt;
    }
    if (nudged) for (int r = 0; r < qp.m; ++r) {
        double cx = 0.0, n2 = 0.0; for (int c = 0; c < nj; ++c) { const double v = qp.C[kN * Sz(r) + Sz(c)]; cx += v * cand.dq_dt[Sz(c)]; n2 += v * v; }
        if (cx < qp.d[Sz(r)] - 1.0e-5 * MaxD(1.0, std::sqrt(n2))) return fail_backup(CbfBackupReason::POSTCHECK_FAILED);
    }
    if (q0_ax_clr && (!AxisZonesClear(nj, *zones, cand.next_q) || !AxisZonesClear(nj, *zones, q_rt_arr))) return fail_backup(CbfBackupReason::POSTCHECK_FAILED);
    if (q0_ca_clr) { WorldChainState wsn{}; if (!EvalWorldChain(ch, q_rt_arr, in.tcp_xyz_mm, in.tcp_rpy_rad, wsn) || !CartZonesClear(wsn, *zones) || (cand.next_q != q_rt_arr && (!EvalWorldChain(ch, cand.next_q, in.tcp_xyz_mm, in.tcp_rpy_rad, wsn) || !CartZonesClear(wsn, *zones)))) return fail_backup(CbfBackupReason::POSTCHECK_FAILED); }
    cand.objective_cost = sol.cost; cand.kkt_residual = sol.kkt_residual; cand.min_barrier_h = have_h ? min_h : 0.0; cand.manipulability_mu = mu_0; cand.effective_margin_mm = eps_mm;
    cand.qp_iterations = sol.iterations; cand.total_cbf_constraints = static_cast<uint8_t>(qp.m); cand.active_cbf_constraints = sol.active_cbf; cand.active_box_constraints = sol.active_box; cand.cbf_intervened = (sol.unconstrained == 0u || nudged) ? 1u : 0u;
    out = cand; return NdofCbfStatus::OK;
}
}  // namespace robotcore::kinematics

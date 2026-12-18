#include "robotcore/kinematics/WeldTorchOrientation.hpp"
#include <algorithm>
#include <cmath>

namespace robotcore::kinematics {
namespace {

constexpr double kPi = 3.14159265358979323846, kEps = 1e-10, kMaxCoordMm = 1.0e7;
using Vec3 = std::array<double, 3>;
using Mat3 = std::array<double, 9>;

bool Finite3(const Vec3& v) noexcept { return std::isfinite(v[0]) && std::isfinite(v[1]) && std::isfinite(v[2]); }
bool BoundedCoord3(const Vec3& p, double margin_mm = 0.0) noexcept {
    return Finite3(p) && std::abs(p[0]) + margin_mm <= kMaxCoordMm &&
           std::abs(p[1]) + margin_mm <= kMaxCoordMm && std::abs(p[2]) + margin_mm <= kMaxCoordMm;
}
double Dot3(const Vec3& a, const Vec3& b) noexcept { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
Vec3 Cross3(const Vec3& a, const Vec3& b) noexcept {
    return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
}
double Norm3(const Vec3& v) noexcept {
    const double s2 = Dot3(v, v);
    return std::isfinite(s2) ? std::sqrt(s2) : std::hypot(v[0], std::hypot(v[1], v[2]));
}
Vec3 Scale3(const Vec3& v, double s) noexcept { return {v[0] * s, v[1] * s, v[2] * s}; }
Vec3 Sub3(const Vec3& a, const Vec3& b) noexcept { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }
Vec3 Add3(const Vec3& a, const Vec3& b) noexcept { return {a[0] + b[0], a[1] + b[1], a[2] + b[2]}; }

TorchOrientStatus NormalizeVec3(const Vec3& v, Vec3& out, double eps = kEps) noexcept {
    if (!Finite3(v)) return TorchOrientStatus::INVALID_INPUT;
    const double n = Norm3(v);
    if (!std::isfinite(n)) return TorchOrientStatus::INVALID_INPUT;
    if (!(n > eps)) return TorchOrientStatus::DEGENERATE_GEOMETRY;
    out = Scale3(v, 1.0 / n);
    return Finite3(out) ? TorchOrientStatus::OK : TorchOrientStatus::INVALID_INPUT;
}

bool ValidTorchAngles(const TorchAngleSpec& a) noexcept {
    return std::isfinite(a.work_angle_rad) && std::isfinite(a.travel_angle_rad) &&
           std::isfinite(a.spin_angle_rad) && std::isfinite(a.stickout_mm) &&
           a.stickout_mm >= 0.0 && a.stickout_mm <= 1.0e5;
}

bool IsValidSO3(const Mat3& r, double tol = 1e-6) noexcept {
    for (double v : r) if (!std::isfinite(v)) return false;
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            const double d = r[i] * r[j] + r[3 + i] * r[3 + j] + r[6 + i] * r[6 + j];
            if (!std::isfinite(d) || std::abs(d - (i == j ? 1.0 : 0.0)) > tol) return false;
        }
    }
    const double det = r[0] * (r[4] * r[8] - r[5] * r[7]) - r[1] * (r[3] * r[8] - r[5] * r[6]) +
                       r[2] * (r[3] * r[7] - r[4] * r[6]);
    return std::isfinite(det) && std::abs(det - 1.0) <= tol;
}

Vec3 Rodrigues(const Vec3& v, const Vec3& k_unit, double theta) noexcept {
    const double ct = std::cos(theta), st = std::sin(theta), kd = Dot3(k_unit, v);
    const Vec3 kv = Cross3(k_unit, v);
    return {v[0] * ct + kv[0] * st + k_unit[0] * kd * (1.0 - ct),
            v[1] * ct + kv[1] * st + k_unit[1] * kd * (1.0 - ct),
            v[2] * ct + kv[2] * st + k_unit[2] * kd * (1.0 - ct)};
}

Mat3 Mul3x3(const Mat3& a, const Mat3& b) noexcept {
    Mat3 c{};
    for (int r = 0; r < 3; ++r)
        for (int col = 0; col < 3; ++col)
            c[3 * r + col] = a[3 * r] * b[col] + a[3 * r + 1] * b[3 + col] + a[3 * r + 2] * b[6 + col];
    return c;
}

Mat3 BuildTorchFrameCols(const Vec3& approach_dir, const Vec3& travel_dir) noexcept {
    Vec3 z{}, t_unit{};
    if (NormalizeVec3(approach_dir, z) != TorchOrientStatus::OK) return {};
    const bool has_t = (NormalizeVec3(travel_dir, t_unit) == TorchOrientStatus::OK);
    Vec3 x = has_t ? Sub3(t_unit, Scale3(z, Dot3(t_unit, z))) : Vec3{0.0, 0.0, 0.0};
    const double xl = Norm3(x);
    if (!(xl >= kEps) || !std::isfinite(xl)) {
        const Vec3 arb = (std::abs(z[0]) > 0.9) ? Vec3{0.0, 1.0, 0.0} : Vec3{1.0, 0.0, 0.0};
        x = Cross3(z, arb);
        x = Scale3(x, 1.0 / Norm3(x));
    } else {
        x = Scale3(x, 1.0 / xl);
    }
    const Vec3 y_raw = Cross3(z, x);
    const Vec3 y = Scale3(y_raw, 1.0 / Norm3(y_raw));
    return {x[0], y[0], z[0], x[1], y[1], z[1], x[2], y[2], z[2]};
}

void ApplyLocalRz(Mat3& r, double rz_rad) noexcept {
    if (std::abs(rz_rad) <= kEps) return;
    const double cz = std::cos(rz_rad), sz = std::sin(rz_rad);
    for (int row = 0; row < 3; ++row) {
        const double x = r[3 * row + 0], y = r[3 * row + 1];
        r[3 * row + 0] = cz * x + sz * y;
        r[3 * row + 1] = -sz * x + cz * y;
    }
}

std::array<double, 4> RotToQuatWxyz(const Mat3& r) noexcept {
    const double tr = r[0] + r[4] + r[8];
    double qw = 1.0, qx = 0.0, qy = 0.0, qz = 0.0;
    if (tr > 0.0) {
        const double s = 0.5 / std::sqrt(tr + 1.0);
        qw = 0.25 / s; qx = (r[7] - r[5]) * s; qy = (r[2] - r[6]) * s; qz = (r[3] - r[1]) * s;
    } else if (r[0] > r[4] && r[0] > r[8]) {
        const double s = 2.0 * std::sqrt(1.0 + r[0] - r[4] - r[8]);
        qw = (r[7] - r[5]) / s; qx = 0.25 * s; qy = (r[1] + r[3]) / s; qz = (r[2] + r[6]) / s;
    } else if (r[4] > r[8]) {
        const double s = 2.0 * std::sqrt(1.0 + r[4] - r[0] - r[8]);
        qw = (r[2] - r[6]) / s; qx = (r[1] + r[3]) / s; qy = 0.25 * s; qz = (r[5] + r[7]) / s;
    } else {
        const double s = 2.0 * std::sqrt(1.0 + r[8] - r[0] - r[4]);
        qw = (r[3] - r[1]) / s; qx = (r[2] + r[6]) / s; qy = (r[5] + r[7]) / s; qz = 0.25 * s;
    }
    const double n = std::sqrt(qw * qw + qx * qx + qy * qy + qz * qz);
    if (!(n > 1e-12) || !std::isfinite(n)) return {1.0, 0.0, 0.0, 0.0};
    const double inv = (qw < 0.0) ? (-1.0 / n) : (1.0 / n);
    return {qw * inv, qx * inv, qy * inv, qz * inv};
}

Mat3 QuatWxyzToRot(const std::array<double, 4>& q) noexcept {
    const double w = q[0], x = q[1], y = q[2], z = q[3];
    const double xx = x * x, yy = y * y, zz = z * z, xy = x * y, xz = x * z, yz = y * z;
    const double wx = w * x, wy = w * y, wz = w * z;
    return {1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz),       2.0 * (xz + wy),
            2.0 * (xy + wz),       1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx),
            2.0 * (xz - wy),       2.0 * (yz + wx),       1.0 - 2.0 * (xx + yy)};
}

Vec3 RotToRpyZyx(const Mat3& r) noexcept {
    const double cp = std::hypot(r[0], r[3]);
    if (cp <= 1e-12) {
        return (r[6] < 0.0) ? Vec3{std::atan2(r[1], r[2]), 0.5 * kPi, 0.0}
                            : Vec3{std::atan2(-r[1], -r[2]), -0.5 * kPi, 0.0};
    }
    return {std::atan2(r[7], r[8]), std::atan2(-r[6], cp), std::atan2(r[3], r[0])};
}

WeldTorchPosePod PackTorchPose(const Vec3& tcp_pos, const Mat3& r) noexcept {
    return {tcp_pos, RotToQuatWxyz(r), RotToRpyZyx(r), {r[2], r[5], r[8]},
            {r[0], r[1], r[2], tcp_pos[0], r[3], r[4], r[5], tcp_pos[1],
             r[6], r[7], r[8], tcp_pos[2], 0.0, 0.0, 0.0, 1.0}, true, {}};
}

TorchOrientStatus ComputeOutwardDirFromAngles(const WeldSeamPointSpec& sp, double work_rad,
                                              double travel_rad, Vec3& out_dir, Vec3& out_tan) noexcept {
    if (!BoundedCoord3(sp.position_mm)) return TorchOrientStatus::INVALID_INPUT;
    const auto ts = NormalizeVec3(sp.tangent, out_tan);
    if (ts != TorchOrientStatus::OK) return ts;
    Vec3 bis{};
    const auto bs = ComputeSeamBisector(sp.normal_a, sp.normal_b, bis);
    if (bs != TorchOrientStatus::OK) return bs;
    Vec3 d = (std::abs(travel_rad) > kEps) ? Rodrigues(bis, out_tan, travel_rad) : bis;
    if (std::abs(work_rad) > kEps) {
        Vec3 wa_u{};
        if (NormalizeVec3(Cross3(out_tan, d), wa_u) == TorchOrientStatus::OK) d = Rodrigues(d, wa_u, work_rad);
    }
    return NormalizeVec3(d, out_dir);
}

}  // namespace

const char* ToString(TorchOrientStatus status) noexcept {
    static const char* const kNames[] = {"OK", "INVALID_INPUT", "DEGENERATE_GEOMETRY", "BUFFER_TOO_SMALL"};
    return static_cast<unsigned>(status) < 4u ? kNames[static_cast<unsigned>(status)] : "UNKNOWN";
}

TorchOrientStatus BuildSeamFramesFromPath(const std::array<double, 3>* points_mm,
    const std::array<double, 3>* normals, std::size_t count, SeamFramePod* out_frames, std::size_t out_capacity) noexcept {
    if (points_mm == nullptr || normals == nullptr || out_frames == nullptr || count < 2u) return TorchOrientStatus::INVALID_INPUT;
    if (out_capacity < count) return TorchOrientStatus::BUFFER_TOO_SMALL;
    Vec3 nrm_chk{};
    for (std::size_t i = 0; i < count; ++i) {
        if (!BoundedCoord3(points_mm[i])) return TorchOrientStatus::INVALID_INPUT;
        if (const auto ns = NormalizeVec3(normals[i], nrm_chk); ns != TorchOrientStatus::OK) return ns;
    }
    Vec3 prev_tan{1.0, 0.0, 0.0};
    for (std::size_t i = 0; i < count; ++i) {
        const Vec3 raw_t = (i == 0u) ? Sub3(points_mm[1], points_mm[0])
                         : ((i + 1u == count) ? Sub3(points_mm[count - 1u], points_mm[count - 2u]) : Sub3(points_mm[i + 1u], points_mm[i - 1u]));
        Vec3 tan{}, nrm{};
        (void)NormalizeVec3(normals[i], nrm);
        if (NormalizeVec3(raw_t, tan) != TorchOrientStatus::OK) tan = (i > 0u) ? prev_tan : Vec3{1.0, 0.0, 0.0};
        if (NormalizeVec3(Sub3(tan, Scale3(nrm, Dot3(tan, nrm))), tan) != TorchOrientStatus::OK) {
            const Vec3 perp = (std::abs(nrm[0]) < 0.9) ? Vec3{1.0, 0.0, 0.0} : Vec3{0.0, 1.0, 0.0};
            (void)NormalizeVec3(Sub3(perp, Scale3(nrm, Dot3(perp, nrm))), tan);
        }
        const Vec3 bin = Cross3(nrm, tan);
        prev_tan = tan;
        out_frames[i] = {points_mm[i], tan, bin, nrm, {tan[0], bin[0], nrm[0], tan[1], bin[1], nrm[1], tan[2], bin[2], nrm[2]}, true, {}};
    }
    return TorchOrientStatus::OK;
}

TorchOrientStatus BuildSeamFrame(const std::array<double, 3>& prev_mm, const std::array<double, 3>& curr_mm,
    const std::array<double, 3>& next_mm, const std::array<double, 3>& surface_normal, SeamFramePod& out_frame) noexcept {
    const std::array<Vec3, 3> pts{prev_mm, curr_mm, next_mm}, nrms{surface_normal, surface_normal, surface_normal};
    std::array<SeamFramePod, 3> frames{};
    if (const auto st = BuildSeamFramesFromPath(pts.data(), nrms.data(), 3u, frames.data(), 3u); st != TorchOrientStatus::OK) return st;
    out_frame = frames[1];
    return TorchOrientStatus::OK;
}

TorchOrientStatus ApplySeamFrameTorchAngles(const SeamFramePod& seam_frame, const TorchAngleSpec& angles, WeldTorchPosePod& out_pose) noexcept {
    if (!seam_frame.valid || !ValidTorchAngles(angles) || !BoundedCoord3(seam_frame.origin_mm, angles.stickout_mm) || !IsValidSO3(seam_frame.rotation))
        return TorchOrientStatus::INVALID_INPUT;
    const double cu = std::cos(angles.work_angle_rad), su = std::sin(angles.work_angle_rad);
    const double cv = std::cos(angles.travel_angle_rad), sv = std::sin(angles.travel_angle_rad);
    const double cw = std::cos(angles.spin_angle_rad), sw = std::sin(angles.spin_angle_rad);
    Mat3 r_ts = Mul3x3(Mul3x3({1.0, 0.0, 0.0, 0.0, cu, -su, 0.0, su, cu}, {cv, 0.0, sv, 0.0, 1.0, 0.0, -sv, 0.0, cv}),
                       {cw, -sw, 0.0, sw, cw, 0.0, 0.0, 0.0, 1.0});
    for (int row = 0; row < 3; ++row) { r_ts[3 * row + 1] = -r_ts[3 * row + 1]; r_ts[3 * row + 2] = -r_ts[3 * row + 2]; }
    const Mat3 r_w = Mul3x3(seam_frame.rotation, r_ts);
    if (!IsValidSO3(r_w, 1e-5)) return TorchOrientStatus::DEGENERATE_GEOMETRY;
    out_pose = PackTorchPose(Sub3(seam_frame.origin_mm, Scale3({r_w[2], r_w[5], r_w[8]}, angles.stickout_mm)), r_w);
    return TorchOrientStatus::OK;
}

TorchOrientStatus ComputeSeamBisector(const std::array<double, 3>& normal_a, const std::array<double, 3>& normal_b,
    std::array<double, 3>& out_bisector, const std::array<double, 3>& tangent_hint) noexcept {
    if (!Finite3(tangent_hint) || !std::isfinite(Norm3(tangent_hint))) return TorchOrientStatus::INVALID_INPUT;
    Vec3 na{}, nb{};
    if (const auto sa = NormalizeVec3(normal_a, na); sa != TorchOrientStatus::OK) return sa;
    if (const auto sb = NormalizeVec3(normal_b, nb); sb != TorchOrientStatus::OK) return sb;
    Vec3 bis{};
    if (NormalizeVec3(Add3(na, nb), bis) == TorchOrientStatus::OK) { out_bisector = bis; return TorchOrientStatus::OK; }
    Vec3 th_u{};
    if (NormalizeVec3(tangent_hint, th_u) == TorchOrientStatus::OK &&
        NormalizeVec3(Cross3(th_u, na), bis) == TorchOrientStatus::OK) {
        out_bisector = bis;
        return TorchOrientStatus::OK;
    }
    const Vec3 perp = Cross3(na, (std::abs(na[0]) > 0.9) ? Vec3{0.0, 1.0, 0.0} : Vec3{1.0, 0.0, 0.0});
    return NormalizeVec3(perp, out_bisector);
}

TorchOrientStatus ComputeWeldTorchPose(const WeldSeamPointSpec& seam_pt, const TorchAngleSpec& angles,
                                       WeldTorchPosePod& out_pose) noexcept {
    if (!ValidTorchAngles(angles) || !BoundedCoord3(seam_pt.position_mm, angles.stickout_mm)) {
        return TorchOrientStatus::INVALID_INPUT;
    }
    Vec3 out_dir{}, tan{};
    const auto st = ComputeOutwardDirFromAngles(seam_pt, angles.work_angle_rad, angles.travel_angle_rad, out_dir, tan);
    if (st != TorchOrientStatus::OK) return st;
    Mat3 r = BuildTorchFrameCols(Scale3(out_dir, -1.0), tan);
    ApplyLocalRz(r, angles.spin_angle_rad);
    if (!IsValidSO3(r, 1e-5)) return TorchOrientStatus::DEGENERATE_GEOMETRY;
    out_pose = PackTorchPose(Add3(seam_pt.position_mm, Scale3(out_dir, angles.stickout_mm)), r);
    return TorchOrientStatus::OK;
}

TorchOrientStatus ComputeWeldTorchPathWithOverride(
    const WeldSeamPointSpec* seam_pts, std::size_t count, const TorchAngleSpec& angles,
    const std::array<double, 3>& start_outward_override, const std::array<double, 3>& end_outward_override,
    WeldTorchPosePod* out_poses, std::size_t out_capacity) noexcept {
    if (seam_pts == nullptr || out_poses == nullptr || count == 0u || !ValidTorchAngles(angles) ||
        !Finite3(start_outward_override) || !Finite3(end_outward_override)) {
        return TorchOrientStatus::INVALID_INPUT;
    }
    const double s_ov_n = Norm3(start_outward_override), e_ov_n = Norm3(end_outward_override);
    if (!std::isfinite(s_ov_n) || !std::isfinite(e_ov_n)) return TorchOrientStatus::INVALID_INPUT;
    if (out_capacity < count) return TorchOrientStatus::BUFFER_TOO_SMALL;

    double total_len = 0.0;
    Vec3 start_tan{}, end_tan{}, tmp_u{};
    for (std::size_t i = 0; i < count; ++i) {
        if (!BoundedCoord3(seam_pts[i].position_mm, angles.stickout_mm) ||
            !Finite3(seam_pts[i].normal_a) || !Finite3(seam_pts[i].normal_b) ||
            !std::isfinite(Norm3(seam_pts[i].normal_a)) || !std::isfinite(Norm3(seam_pts[i].normal_b))) {
            return TorchOrientStatus::INVALID_INPUT;
        }
        const auto ts = NormalizeVec3(seam_pts[i].tangent, tmp_u);
        if (ts != TorchOrientStatus::OK) return ts;
        if (i == 0u) start_tan = tmp_u;
        if (i + 1u == count) end_tan = tmp_u;
        if (i > 0u) total_len += Norm3(Sub3(seam_pts[i].position_mm, seam_pts[i - 1u].position_mm));
    }
    if (!std::isfinite(total_len)) return TorchOrientStatus::INVALID_INPUT;

    Vec3 s_dir{}, e_dir{}, dummy_t{};
    if (s_ov_n > 1e-5) s_dir = Scale3(start_outward_override, 1.0 / s_ov_n);
    else if (const auto st = ComputeOutwardDirFromAngles(seam_pts[0], angles.work_angle_rad, angles.travel_angle_rad, s_dir, dummy_t);
             st != TorchOrientStatus::OK) return st;
    if (e_ov_n > 1e-5) e_dir = Scale3(end_outward_override, 1.0 / e_ov_n);
    else if (const auto st = ComputeOutwardDirFromAngles(seam_pts[count - 1u], angles.work_angle_rad, angles.travel_angle_rad, e_dir, dummy_t);
             st != TorchOrientStatus::OK) return st;

    Mat3 r_start = BuildTorchFrameCols(Scale3(s_dir, -1.0), start_tan);
    Mat3 r_end = BuildTorchFrameCols(Scale3(e_dir, -1.0), end_tan);
    ApplyLocalRz(r_start, angles.spin_angle_rad);
    ApplyLocalRz(r_end, angles.spin_angle_rad);
    if (!IsValidSO3(r_start, 1e-5) || !IsValidSO3(r_end, 1e-5)) return TorchOrientStatus::DEGENERATE_GEOMETRY;

    const auto q0 = RotToQuatWxyz(r_start);
    auto q1 = RotToQuatWxyz(r_end);
    double dot = q0[0] * q1[0] + q0[1] * q1[1] + q0[2] * q1[2] + q0[3] * q1[3];
    if (dot < 0.0) { for (double& c : q1) c = -c; dot = -dot; }
    const double d_clamped = std::clamp(dot, -1.0, 1.0), theta = std::acos(d_clamped), sin_th = std::sin(theta);

    double cum_len = 0.0;
    for (std::size_t i = 0; i < count; ++i) {
        if (i > 0u) cum_len += Norm3(Sub3(seam_pts[i].position_mm, seam_pts[i - 1u].position_mm));
        const double u = (total_len > kEps) ? std::clamp(cum_len / total_len, 0.0, 1.0) : 0.0;
        const double w0 = (d_clamped < 1.0 - 1e-7 && sin_th > 1e-9) ? (std::sin((1.0 - u) * theta) / sin_th) : (1.0 - u);
        const double w1 = (d_clamped < 1.0 - 1e-7 && sin_th > 1e-9) ? (std::sin(u * theta) / sin_th) : u;
        std::array<double, 4> qi{w0 * q0[0] + w1 * q1[0], w0 * q0[1] + w1 * q1[1],
                                 w0 * q0[2] + w1 * q1[2], w0 * q0[3] + w1 * q1[3]};
        const double qn = std::sqrt(qi[0] * qi[0] + qi[1] * qi[1] + qi[2] * qi[2] + qi[3] * qi[3]);
        for (double& c : qi) c /= qn;
        const Mat3 ri = QuatWxyzToRot(qi);
        out_poses[i] = PackTorchPose(Add3(seam_pts[i].position_mm, Scale3({-ri[2], -ri[5], -ri[8]}, angles.stickout_mm)), ri);
    }
    return TorchOrientStatus::OK;
}

}  // namespace robotcore::kinematics

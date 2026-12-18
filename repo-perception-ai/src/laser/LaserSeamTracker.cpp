#include "robotperception/laser/LaserSeamTracker.hpp"
#include <Eigen/Dense>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <random>

namespace robotperception::laser {
namespace {
constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;
struct LineFit2D { double slope = 0.0, intercept = 0.0, r2 = 0.0; std::size_t inliers = 0; bool valid = false; };
bool BoundedFinite(double v, double max_abs = 1.0e5) noexcept { return std::isfinite(v) && std::abs(v) <= max_abs; }
bool InRoi(double x, double z, const LaserTrackerConfig& c) noexcept {
    return BoundedFinite(x) && BoundedFinite(z) && x >= c.roi_x_min_mm && x <= c.roi_x_max_mm && z >= c.roi_z_min_mm && z <= c.roi_z_max_mm;
}

double ComputeMedian(std::vector<double>& vals) {
    if (vals.empty()) return 0.0;
    const std::size_t n = vals.size(), mid = n / 2u;
    std::nth_element(vals.begin(), vals.begin() + static_cast<std::ptrdiff_t>(mid), vals.end());
    const double m1 = vals[mid];
    if ((n & 1u) != 0u) return m1;
    std::nth_element(vals.begin(), vals.begin() + static_cast<std::ptrdiff_t>(mid - 1u), vals.end());
    return 0.5 * (m1 + vals[mid - 1u]);
}
LineFit2D FitLeastSquares(const std::vector<LaserPoint2D>& pts) noexcept {
    LineFit2D out{}; if (pts.size() < 2u) return out;
    double sx = 0.0, sz = 0.0, num = 0.0, den = 0.0, ss_res = 0.0, ss_tot = 0.0;
    for (const auto& p : pts) { sx += p.x_mm; sz += p.z_mm; }
    const double mx = sx / static_cast<double>(pts.size()), mz = sz / static_cast<double>(pts.size());
    for (const auto& p : pts) { const double dx = p.x_mm - mx; num += dx * (p.z_mm - mz); den += dx * dx; }
    if (!(den > 1.0e-6)) return out;
    out.slope = num / den; out.intercept = mz - out.slope * mx;
    for (const auto& p : pts) { const double err = p.z_mm - (out.slope * p.x_mm + out.intercept); ss_res += err * err; ss_tot += (p.z_mm - mz) * (p.z_mm - mz); }
    out.r2 = (ss_tot > 1.0e-6) ? std::clamp(1.0 - ss_res / ss_tot, 0.0, 1.0) : 0.85;
    out.inliers = pts.size(); out.valid = BoundedFinite(out.slope, 1.0e4) && BoundedFinite(out.intercept, 1.0e6);
    return out;
}
LineFit2D FitRansacLine(const std::vector<LaserPoint2D>& pts, const LaserTrackerConfig& cfg, std::mt19937_64& rng) {
    LineFit2D best{}; const std::size_t min_inl = std::min(cfg.ransac_min_inliers, std::max<std::size_t>(3u, pts.size() / 2u));
    if (pts.size() < min_inl) return best;
    std::uniform_int_distribution<std::size_t> dist(0u, pts.size() - 1u);
    std::vector<LaserPoint2D> best_pts, cur_pts; cur_pts.reserve(pts.size());
    for (uint32_t it = 0; it < cfg.ransac_iterations; ++it) {
        const std::size_t i1 = dist(rng), i2 = dist(rng);
        if (i1 == i2 || std::abs(pts[i2].x_mm - pts[i1].x_mm) < 0.05) continue;
        const double m = (pts[i2].z_mm - pts[i1].z_mm) / (pts[i2].x_mm - pts[i1].x_mm), b = pts[i1].z_mm - m * pts[i1].x_mm, inv_n = 1.0 / std::hypot(m, 1.0);
        cur_pts.clear();
        for (const auto& p : pts) if (std::abs(-m * p.x_mm + p.z_mm - b) * inv_n <= cfg.ransac_threshold_mm) cur_pts.push_back(p);
        if (cur_pts.size() >= min_inl && cur_pts.size() > best_pts.size()) best_pts = cur_pts;
    }
    if (!best_pts.empty()) { best = FitLeastSquares(best_pts); best.inliers = best_pts.size(); }
    return best;
}
void KalmanPredict1D(double dt_s, double qp, double qv, std::array<double, 2>& x, std::array<double, 4>& p) noexcept {
    x[0] += x[1] * dt_s;
    const double p00 = p[0] + 2.0 * dt_s * p[1] + dt_s * dt_s * p[3] + qp * dt_s, p01 = p[1] + dt_s * p[3];
    p = {p00, p01, p01, p[3] + qv * dt_s};
}
void KalmanUpdate1D(double meas, double r_var, std::array<double, 2>& x, std::array<double, 4>& p) noexcept {
    const double s = p[0] + r_var, k0 = p[0] / s, k1 = p[1] / s, r_over_s = r_var / s, innov = meas - x[0];
    x[0] += k0 * innov; x[1] += k1 * innov;
    const double p00 = std::max(1.0e-9, r_over_s * p[0]), p11 = std::max(1.0e-9, p[3] - k1 * p[1]);
    const double p01_cap = 0.999 * std::sqrt(p00 * p11), p01 = std::clamp(r_over_s * p[1], -p01_cap, p01_cap);
    p = {p00, p01, p01, p11};
}
}  // namespace
const char* ToString(LaserJointType type) noexcept {
    static const char* const kNames[] = {"AUTO", "V_GROOVE", "LAP_JOINT", "FILLET_JOINT"};
    return static_cast<unsigned>(type) < 4u ? kNames[static_cast<unsigned>(type)] : "UNKNOWN";
}

bool ValidateLaserTrackerConfig(const LaserTrackerConfig& cfg) noexcept {
    std::array<double, 16> inv{}; double se3_err = 0.0;
    return BoundedFinite(cfg.roi_x_min_mm) && BoundedFinite(cfg.roi_x_max_mm) && cfg.roi_x_min_mm < cfg.roi_x_max_mm &&
           BoundedFinite(cfg.roi_z_min_mm) && BoundedFinite(cfg.roi_z_max_mm) && cfg.roi_z_min_mm < cfg.roi_z_max_mm &&
           cfg.median_window >= 1u && cfg.median_window <= 31u && ((cfg.median_window & 1u) == 1u) &&
           BoundedFinite(cfg.outlier_sigma_k, 20.0) && cfg.outlier_sigma_k >= 0.5 &&
           BoundedFinite(cfg.steger_sigma, 20.0) && cfg.steger_sigma >= 0.05 &&
           static_cast<unsigned>(cfg.expected_joint) < 4u && cfg.ransac_iterations >= 4u && cfg.ransac_iterations <= 4096u &&
           BoundedFinite(cfg.ransac_threshold_mm, 50.0) && cfg.ransac_threshold_mm > 0.0 &&
           cfg.ransac_min_inliers >= 2u && cfg.ransac_min_inliers <= 4096u &&
           BoundedFinite(cfg.min_step_mm, 500.0) && BoundedFinite(cfg.max_step_mm, 500.0) &&
           cfg.min_step_mm > 0.0 && cfg.min_step_mm <= cfg.max_step_mm &&
           BoundedFinite(cfg.process_noise_pos, 1.0e4) && cfg.process_noise_pos >= 0.0 &&
           BoundedFinite(cfg.process_noise_vel, 1.0e4) && cfg.process_noise_vel >= 0.0 &&
           BoundedFinite(cfg.measurement_noise_mm2, 1.0e4) && cfg.measurement_noise_mm2 > 1.0e-9 &&
           BoundedFinite(cfg.latency_lookahead_s, 0.5) && cfg.latency_lookahead_s >= 0.0 &&
           BoundedFinite(cfg.tracking_timeout_s, 10.0) && cfg.tracking_timeout_s > 0.0 &&
           cfg.max_lost_frames >= 1u && cfg.max_lost_frames <= 1000u &&
           BoundedFinite(cfg.max_lateral_offset_mm, 50.0) && cfg.max_lateral_offset_mm > 0.0 &&
           BoundedFinite(cfg.max_height_offset_mm, 50.0) && cfg.max_height_offset_mm > 0.0 &&
           BoundedFinite(cfg.max_step_rate_mm_s, 1000.0) && cfg.max_step_rate_mm_s > 0.0 &&
           scene_graph::VerifyRigidTransformSE3(cfg.T_flange_sensor, inv, se3_err);
}

std::vector<LaserPoint2D> PreprocessLaserProfile(const LaserProfile2D& raw, const LaserTrackerConfig& cfg) {
    if (!ValidateLaserTrackerConfig(cfg) || raw.points.size() > 65536u) return {};
    std::vector<LaserPoint2D> pts; pts.reserve(raw.points.size());
    for (const auto& p : raw.points) {
        if (p.valid && InRoi(p.x_mm, p.z_mm, cfg) && BoundedFinite(p.intensity, 1.0e6) && p.intensity >= 0.0) pts.push_back(p);
    }
    std::sort(pts.begin(), pts.end(), [](const LaserPoint2D& a, const LaserPoint2D& b) { return a.x_mm < b.x_mm; });
    if (pts.size() >= 10u) {
        std::vector<double> zs, devs; zs.reserve(pts.size());
        for (const auto& p : pts) zs.push_back(p.z_mm);
        const double z_med = ComputeMedian(zs); devs.reserve(pts.size());
        for (const auto& p : pts) devs.push_back(std::abs(p.z_mm - z_med));
        const double mad_sigma = 1.4826 * ComputeMedian(devs);
        if (mad_sigma > 0.05) {
            pts.erase(std::remove_if(pts.begin(), pts.end(), [&](const LaserPoint2D& p) {
                          return std::abs(p.z_mm - z_med) > std::max(12.0, cfg.outlier_sigma_k * 3.5 * mad_sigma);
                      }), pts.end());
        }
    }
    if (cfg.median_window >= 3u && pts.size() >= 7u) {
        const std::size_t hk = std::max<std::size_t>(3u, cfg.median_window / 2u);
        if (pts.size() > 2u * hk) {
            std::vector<LaserPoint2D> clean; clean.reserve(pts.size());
            std::vector<double> win, ad;
            for (std::size_t i = 0u; i < pts.size(); ++i) {
                const std::size_t lo = (i > hk) ? (i - hk) : 0u, hi = std::min(pts.size() - 1u, i + hk);
                win.clear(); for (std::size_t j = lo; j <= hi; ++j) win.push_back(pts[j].z_mm);
                const double med_z = ComputeMedian(win);
                ad.clear(); for (double v : win) ad.push_back(std::abs(v - med_z));
                const double loc_sig = std::max(0.45, 1.4826 * ComputeMedian(ad));
                if (std::abs(pts[i].z_mm - med_z) <= std::max(2.2, cfg.outlier_sigma_k * loc_sig)) clean.push_back(pts[i]);
            }
            pts = std::move(clean);
        }
    }
    if (cfg.enable_steger && pts.size() >= 7u) {
        const int hk = std::clamp(static_cast<int>(std::ceil(2.0 * cfg.steger_sigma)), 1, 6);
        std::vector<LaserPoint2D> sm = pts;
        for (std::size_t i = static_cast<std::size_t>(hk); i + static_cast<std::size_t>(hk) < pts.size(); ++i) {
            double sw = 0.0, swz = 0.0;
            for (int k = -hk; k <= hk; ++k) {
                const auto& q = pts[static_cast<std::size_t>(static_cast<int>(i) + k)];
                const double dx = q.x_mm - pts[i].x_mm;
                const double w = std::exp(-0.5 * (dx * dx) / (cfg.steger_sigma * cfg.steger_sigma)) * std::max(0.1, q.intensity);
                sw += w; swz += w * q.z_mm;
            }
            if (sw > 0.0) sm[i].z_mm = swz / sw;
        }
        pts = std::move(sm);
    }
    return pts;
}

contracts::PerceptionStatus DetectLaserJoint(const LaserProfile2D& raw, const LaserTrackerConfig& cfg,
                                             LaserJointFeature& out_feature) noexcept {
    try {
        if (!ValidateLaserTrackerConfig(cfg)) return contracts::PerceptionStatus::INVALID_ARGUMENT;
        const auto pts = PreprocessLaserProfile(raw, cfg);
        if (pts.size() < 20u) return contracts::PerceptionStatus::INSUFFICIENT_INLIERS;
        std::mt19937_64 rng(cfg.rng_seed);

        std::size_t min_idx = 0u, step_idx = 4u;
        for (std::size_t i = 1u; i < pts.size(); ++i) if (pts[i].z_mm < pts[min_idx].z_mm) min_idx = i;
        double max_step = 0.0;
        for (std::size_t i = 4u; i + 4u < pts.size(); ++i) {
            const double s = std::abs(pts[i + 1u].z_mm - pts[i - 1u].z_mm);
            if (s > max_step) { max_step = s; step_idx = i; }
        }
        std::vector<double> l_ed, r_ed;
        for (std::size_t i = 0u; i < 5u; ++i) { l_ed.push_back(pts[i].z_mm); r_ed.push_back(pts[pts.size() - 1u - i].z_mm); }
        const double left_sh = ComputeMedian(l_ed), right_sh = ComputeMedian(r_ed);
        const double shoulder_z = 0.5 * (left_sh + right_sh), both_valley = std::min(left_sh, right_sh) - pts[min_idx].z_mm;

        LaserJointType jtype = cfg.expected_joint;
        if (jtype == LaserJointType::AUTO) {
            const double frac = static_cast<double>(min_idx) / static_cast<double>(pts.size());
            if (frac > 0.15 && frac < 0.85 && both_valley > 1.2) {
                jtype = LaserJointType::V_GROOVE;
            } else if (max_step >= cfg.min_step_mm) {
                const std::vector<LaserPoint2D> l_tmp(pts.begin(), pts.begin() + static_cast<std::ptrdiff_t>(step_idx));
                const std::vector<LaserPoint2D> r_tmp(pts.begin() + static_cast<std::ptrdiff_t>(step_idx + 1u), pts.end());
                const auto ls = FitLeastSquares(l_tmp), rs = FitLeastSquares(r_tmp);
                jtype = (ls.valid && rs.valid && std::abs(ls.slope - rs.slope) < 0.25) ? LaserJointType::LAP_JOINT : LaserJointType::FILLET_JOINT;
            } else {
                jtype = LaserJointType::FILLET_JOINT;
            }
        }

        LaserJointFeature feat{}; feat.joint_type = jtype;
        if (jtype == LaserJointType::V_GROOVE) {
            const double valley_depth = shoulder_z - pts[min_idx].z_mm;
            if (min_idx < 4u || min_idx + 4u >= pts.size() || both_valley < 0.8) return contracts::PerceptionStatus::INSUFFICIENT_INLIERS;
            const double wall_z_cap = pts[min_idx].z_mm + 0.85 * valley_depth;
            std::vector<LaserPoint2D> left, right;
            for (std::size_t i = 0u; i < min_idx; ++i) if (pts[i].z_mm <= wall_z_cap) left.push_back(pts[i]);
            for (std::size_t i = min_idx + 1u; i < pts.size(); ++i) if (pts[i].z_mm <= wall_z_cap) right.push_back(pts[i]);
            const auto lf = FitRansacLine(left, cfg, rng), rf = FitRansacLine(right, cfg, rng);
            if (!lf.valid || !rf.valid || !(lf.slope < -0.05) || !(rf.slope > 0.05)) return contracts::PerceptionStatus::OUTLIER_DOMINATED;
            feat.root_x_mm = (rf.intercept - lf.intercept) / (lf.slope - rf.slope);
            feat.root_z_mm = lf.slope * feat.root_x_mm + lf.intercept;
            feat.left_angle_deg = std::atan(lf.slope) * kRadToDeg; feat.right_angle_deg = std::atan(rf.slope) * kRadToDeg;
            feat.gap_width_mm = std::abs(right.back().x_mm - left.front().x_mm);
            feat.depth_mm = std::max(0.0, shoulder_z - feat.root_z_mm);
            feat.confidence = std::clamp(0.5 * (lf.r2 + rf.r2), 0.0, 1.0);
            feat.valid = feat.confidence >= 0.3 && InRoi(feat.root_x_mm, feat.root_z_mm, cfg);
        } else if (jtype == LaserJointType::LAP_JOINT) {
            if (max_step < cfg.min_step_mm) return contracts::PerceptionStatus::OUTLIER_DOMINATED;
            const std::vector<LaserPoint2D> left(pts.begin(), pts.begin() + static_cast<std::ptrdiff_t>(step_idx));
            const std::vector<LaserPoint2D> right(pts.begin() + static_cast<std::ptrdiff_t>(step_idx + 1u), pts.end());
            const auto lf = FitRansacLine(left, cfg, rng), rf = FitRansacLine(right, cfg, rng);
            if (!lf.valid || !rf.valid) return contracts::PerceptionStatus::OUTLIER_DOMINATED;
            const double sx = pts[step_idx].x_mm, zl = lf.slope * sx + lf.intercept, zr = rf.slope * sx + rf.intercept;
            const double step_h = std::abs(zr - zl);
            if (!(step_h >= cfg.min_step_mm && step_h <= cfg.max_step_mm)) return contracts::PerceptionStatus::OUTLIER_DOMINATED;
            feat.root_x_mm = sx; feat.root_z_mm = std::min(zl, zr); feat.depth_mm = step_h;
            feat.left_angle_deg = std::atan(lf.slope) * kRadToDeg; feat.right_angle_deg = std::atan(rf.slope) * kRadToDeg;
            feat.confidence = std::clamp(0.5 * (lf.r2 + rf.r2), 0.35, 1.0);
            feat.valid = InRoi(feat.root_x_mm, feat.root_z_mm, cfg);
        } else {
            double best_curv = 0.0; std::size_t c_idx = 0u;
            for (std::size_t i = 5u; i + 5u < pts.size(); ++i) {
                if ((pts[i].x_mm - pts[i - 4u].x_mm) < 0.05 || (pts[i + 4u].x_mm - pts[i].x_mm) < 0.05) continue;
                const double a1 = std::atan2(pts[i].z_mm - pts[i - 4u].z_mm, pts[i].x_mm - pts[i - 4u].x_mm);
                const double a2 = std::atan2(pts[i + 4u].z_mm - pts[i].z_mm, pts[i + 4u].x_mm - pts[i].x_mm);
                const double c = std::abs(a2 - a1);
                if (c > best_curv) { best_curv = c; c_idx = i; }
            }
            if (c_idx < 5u || best_curv < 0.25) return contracts::PerceptionStatus::OUTLIER_DOMINATED;
            const std::vector<LaserPoint2D> left(pts.begin(), pts.begin() + static_cast<std::ptrdiff_t>(c_idx));
            const std::vector<LaserPoint2D> right(pts.begin() + static_cast<std::ptrdiff_t>(c_idx), pts.end());
            const auto lf = FitRansacLine(left, cfg, rng), rf = FitRansacLine(right, cfg, rng);
            if (!lf.valid || !rf.valid || !(std::abs(lf.slope - rf.slope) > 0.2)) return contracts::PerceptionStatus::OUTLIER_DOMINATED;
            feat.root_x_mm = (rf.intercept - lf.intercept) / (lf.slope - rf.slope);
            feat.root_z_mm = lf.slope * feat.root_x_mm + lf.intercept;
            feat.left_angle_deg = std::atan(lf.slope) * kRadToDeg; feat.right_angle_deg = std::atan(rf.slope) * kRadToDeg;
            feat.confidence = std::clamp(0.5 * (lf.r2 + rf.r2), 0.35, 1.0);
            feat.valid = InRoi(feat.root_x_mm, feat.root_z_mm, cfg);
        }
        if (!feat.valid) return contracts::PerceptionStatus::OUTLIER_DOMINATED;
        out_feature = feat;
        return contracts::PerceptionStatus::OK;
    } catch (...) { return contracts::PerceptionStatus::OUTLIER_DOMINATED; }
}

LaserProfile2D GenerateSyntheticLaserProfile(LaserJointType type, uint64_t ts_ns, double root_x_mm,
                                             double root_z_mm, double spatter_ratio, uint64_t seed) {
    LaserProfile2D prof{ts_ns, "laser_sensor", {}};
    if (!BoundedFinite(root_x_mm) || !BoundedFinite(root_z_mm)) return prof;
    const double sr = std::isfinite(spatter_ratio) ? std::clamp(spatter_ratio, 0.0, 0.45) : 0.0;
    std::mt19937_64 rng(seed);
    std::normal_distribution<double> noise(0.0, 0.05);
    std::uniform_real_distribution<double> u01(0.0, 1.0), spat(15.0, 35.0);
    constexpr int kCount = 81;
    prof.points.reserve(kCount);
    for (int i = 0; i < kCount; ++i) {
        const double x = -25.0 + 50.0 * static_cast<double>(i) / static_cast<double>(kCount - 1), dx = x - root_x_mm;
        double z = (type == LaserJointType::LAP_JOINT) ? ((dx < 0.0) ? root_z_mm : (root_z_mm + 4.0))
                 : ((type == LaserJointType::FILLET_JOINT) ? ((dx < 0.0) ? root_z_mm : (root_z_mm + 0.9 * dx))
                                                           : std::min(root_z_mm + 8.0, root_z_mm + 0.75 * std::abs(dx)));
        z += noise(rng);
        if (u01(rng) < sr) z += spat(rng);
        prof.points.push_back({x, z, 1.0, true});
    }
    return prof;
}

contracts::PerceptionStatus BuildSeamProposalFromLaserScan(
    const std::vector<LaserProfile2D>& profiles, const std::vector<std::array<double, 16>>& T_base_flange_seq,
    const std::array<double, 16>& T_base_workpiece, const LaserTrackerConfig& cfg, contracts::SeamProposal& io_proposal) {
    const auto t0 = std::chrono::steady_clock::now();
    std::array<double, 16> t_wp_base{}, inv_tmp{}; double err = 0.0;
    if (!ValidateLaserTrackerConfig(cfg) || profiles.size() < 4u || profiles.size() > 256u ||
        profiles.size() != T_base_flange_seq.size() || !scene_graph::VerifyRigidTransformSE3(T_base_workpiece, t_wp_base, err)) {
        return contracts::PerceptionStatus::INVALID_ARGUMENT;
    }
    std::vector<std::array<double, 3>> wp_pts; wp_pts.reserve(profiles.size());
    double conf_sum = 0.0;
    for (std::size_t i = 0; i < profiles.size(); ++i) {
        if (!scene_graph::VerifyRigidTransformSE3(T_base_flange_seq[i], inv_tmp, err)) return contracts::PerceptionStatus::INVALID_TRANSFORM;
        LaserJointFeature feat{};
        if (DetectLaserJoint(profiles[i], cfg, feat) != contracts::PerceptionStatus::OK) continue;
        const auto pt_wp = scene_graph::TransformPointSE3(t_wp_base, scene_graph::TransformPointSE3(scene_graph::MultiplySE3(T_base_flange_seq[i], cfg.T_flange_sensor), {feat.root_x_mm, 0.0, feat.root_z_mm}));
        if (!BoundedFinite(pt_wp[0], 1.0e6) || !BoundedFinite(pt_wp[1], 1.0e6) || !BoundedFinite(pt_wp[2], 1.0e6)) return contracts::PerceptionStatus::INVALID_TRANSFORM;
        wp_pts.push_back(pt_wp); conf_sum += feat.confidence;
    }
    if (wp_pts.size() < 4u) return contracts::PerceptionStatus::INSUFFICIENT_INLIERS;
    const auto p0 = wp_pts.front(), p1 = wp_pts.back();
    const Eigen::Vector3d d(p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]);
    if (!(d.norm() >= 3.0)) return contracts::PerceptionStatus::INSUFFICIENT_INLIERS;
    const Eigen::Vector3d tan = d.normalized();
    const Eigen::Vector3d ref = (std::abs(tan.z()) < 0.9) ? Eigen::Vector3d(0.0, 0.0, 1.0) : Eigen::Vector3d(1.0, 0.0, 0.0);
    const Eigen::Vector3d nrm = (ref - ref.dot(tan) * tan).normalized();
    double sq_err = 0.0;
    for (const auto& p : wp_pts) { const Eigen::Vector3d v(p[0] - p0[0], p[1] - p0[1], p[2] - p0[2]); sq_err += (v - v.dot(tan) * tan).squaredNorm(); }
    contracts::SeamProposal cand = io_proposal;
    cand.review_status = "proposal";
    cand.seam_points_wp_mm = std::move(wp_pts);
    cand.seam_tangent_wp = {tan.x(), tan.y(), tan.z()};
    cand.surface_normal_wp = {nrm.x(), nrm.y(), nrm.z()};
    cand.confidence = std::clamp(conf_sum / static_cast<double>(cand.seam_points_wp_mm.size()), 0.0, 1.0);
    cand.inlier_ratio = std::clamp(static_cast<double>(cand.seam_points_wp_mm.size()) / static_cast<double>(profiles.size()), 0.0, 1.0);
    cand.rms_residual_mm = std::sqrt(sq_err / static_cast<double>(cand.seam_points_wp_mm.size()));
    cand.inference_ms = std::max(0.001, std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count());
    cand.T_base_workpiece = T_base_workpiece;
    io_proposal = std::move(cand);
    return contracts::PerceptionStatus::OK;
}

contracts::PerceptionStatus LaserSeamTracker::Configure(const LaserTrackerConfig& cfg) noexcept {
    if (!ValidateLaserTrackerConfig(cfg)) return contracts::PerceptionStatus::INVALID_ARGUMENT;
    cfg_ = cfg; Reset(); return contracts::PerceptionStatus::OK;
}
bool LaserSeamTracker::SetExpectedJoint(LaserJointType jt) noexcept {
    return static_cast<unsigned>(jt) < 4u && (cfg_.expected_joint = jt, true);
}
void LaserSeamTracker::Reset() noexcept {
    x_state_ = {0.0, 0.0}; z_state_ = {0.0, 0.0}; px_ = {1.0, 0.0, 0.0, 10.0}; pz_ = {1.0, 0.0, 0.0, 10.0};
    last_ts_ns_ = 0; prev_lat_mm_ = 0.0; prev_hgt_mm_ = 0.0; lost_frames_ = 0; initialized_ = false;
}
contracts::PerceptionStatus LaserSeamTracker::Step(const LaserProfile2D& profile,
    const std::array<double, 16>& T_base_flange, double nominal_x_mm, double nominal_z_mm,
    BoundedSeamOffsetProposal& out_proposal) {
    std::array<double, 16> inv_tmp{}; double se3_err = 0.0;
    if (!ValidateLaserTrackerConfig(cfg_) || !BoundedFinite(nominal_x_mm) || !BoundedFinite(nominal_z_mm) ||
        profile.ts_ns == 0ULL || (last_ts_ns_ > 0ULL && profile.ts_ns <= last_ts_ns_)) {
        return contracts::PerceptionStatus::INVALID_ARGUMENT;
    }
    if (!scene_graph::VerifyRigidTransformSE3(T_base_flange, inv_tmp, se3_err)) return contracts::PerceptionStatus::INVALID_TRANSFORM;
    const double dt_s = initialized_ ? (static_cast<double>(profile.ts_ns - last_ts_ns_) * 1.0e-9) : 0.0;
    const bool timed_out = initialized_ && (dt_s > cfg_.tracking_timeout_s);
    if (initialized_ && !timed_out) {
        KalmanPredict1D(dt_s, cfg_.process_noise_pos, cfg_.process_noise_vel, x_state_, px_);
        KalmanPredict1D(dt_s, cfg_.process_noise_pos, cfg_.process_noise_vel, z_state_, pz_);
    }

    LaserJointFeature feat{};
    const bool det_ok = (DetectLaserJoint(profile, cfg_, feat) == contracts::PerceptionStatus::OK && feat.valid);
    BoundedSeamOffsetProposal prop{};
    prop.ts_ns = profile.ts_ns; prop.review_status = "proposal";
    const auto t_bs = scene_graph::MultiplySE3(T_base_flange, cfg_.T_flange_sensor);

    if (det_ok) {
        if (!initialized_ || timed_out) {
            x_state_ = {feat.root_x_mm, 0.0}; z_state_ = {feat.root_z_mm, 0.0};
            px_ = {1.0, 0.0, 0.0, 10.0}; pz_ = {1.0, 0.0, 0.0, 10.0};
        } else {
            KalmanUpdate1D(feat.root_x_mm, cfg_.measurement_noise_mm2, x_state_, px_);
            KalmanUpdate1D(feat.root_z_mm, cfg_.measurement_noise_mm2, z_state_, pz_);
        }
        const double pred_x = x_state_[0] + x_state_[1] * cfg_.latency_lookahead_s;
        const double pred_z = z_state_[0] + z_state_[1] * cfg_.latency_lookahead_s;
        double lat = pred_x - nominal_x_mm, hgt = pred_z - nominal_z_mm;
        bool was_clamped = false;
        if (initialized_ && !timed_out) {
            const double max_step = cfg_.max_step_rate_mm_s * dt_s;
            if (std::abs(lat - prev_lat_mm_) > max_step) { lat = prev_lat_mm_ + std::copysign(max_step, lat - prev_lat_mm_); was_clamped = true; }
            if (std::abs(hgt - prev_hgt_mm_) > max_step) { hgt = prev_hgt_mm_ + std::copysign(max_step, hgt - prev_hgt_mm_); was_clamped = true; }
        }
        if (std::abs(lat) > cfg_.max_lateral_offset_mm) { lat = std::clamp(lat, -cfg_.max_lateral_offset_mm, cfg_.max_lateral_offset_mm); was_clamped = true; }
        if (std::abs(hgt) > cfg_.max_height_offset_mm) { hgt = std::clamp(hgt, -cfg_.max_height_offset_mm, cfg_.max_height_offset_mm); was_clamped = true; }
        prop.seam_point_base_mm = scene_graph::TransformPointSE3(t_bs, {nominal_x_mm + lat, 0.0, nominal_z_mm + hgt});
        prop.filtered_x_mm = x_state_[0]; prop.filtered_z_mm = z_state_[0];
        prop.vel_x_mm_s = x_state_[1]; prop.vel_z_mm_s = z_state_[1];
        prop.lateral_offset_mm = lat; prop.height_offset_mm = hgt; prop.confidence = feat.confidence;
        prop.lost_frames = 0; prop.valid = true; prop.tracking_lost = false; prop.clamped = was_clamped;
        prev_lat_mm_ = lat; prev_hgt_mm_ = hgt; lost_frames_ = 0; initialized_ = true; last_ts_ns_ = profile.ts_ns;
    } else {
        ++lost_frames_; last_ts_ns_ = profile.ts_ns; prop.lost_frames = lost_frames_;
        if (!initialized_ || timed_out || lost_frames_ >= cfg_.max_lost_frames) {
            initialized_ = false;
            prop.valid = false; prop.tracking_lost = true;
            prop.lateral_offset_mm = 0.0; prop.height_offset_mm = 0.0; prev_lat_mm_ = 0.0; prev_hgt_mm_ = 0.0;
        } else {
            prop.valid = true; prop.tracking_lost = false;
            const double max_step = cfg_.max_step_rate_mm_s * dt_s;
            double lat = 0.8 * prev_lat_mm_, hgt = 0.8 * prev_hgt_mm_;
            if (std::abs(lat - prev_lat_mm_) > max_step) { lat = prev_lat_mm_ + std::copysign(max_step, lat - prev_lat_mm_); prop.clamped = true; }
            if (std::abs(hgt - prev_hgt_mm_) > max_step) { hgt = prev_hgt_mm_ + std::copysign(max_step, hgt - prev_hgt_mm_); prop.clamped = true; }
            prop.seam_point_base_mm = scene_graph::TransformPointSE3(t_bs, {nominal_x_mm + lat, 0.0, nominal_z_mm + hgt});
            prop.filtered_x_mm = x_state_[0]; prop.filtered_z_mm = z_state_[0];
            prop.vel_x_mm_s = x_state_[1]; prop.vel_z_mm_s = z_state_[1];
            prop.lateral_offset_mm = lat; prop.height_offset_mm = hgt;
            prev_lat_mm_ = lat; prev_hgt_mm_ = hgt;
        }
    }
    out_proposal = std::move(prop);
    return contracts::PerceptionStatus::OK;
}

}  // namespace robotperception::laser

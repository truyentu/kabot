#include "robotperception/pose_est/WorkpiecePoseEstimator6D.hpp"
#include <Eigen/Dense>
#include <Eigen/Eigenvalues>
#include <Eigen/SVD>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <random>
#include <tuple>

namespace robotperception::pose_est {
namespace {
constexpr double kPi = 3.14159265358979323846, kMaxCoordMm = 1.0e6;

bool Finite3(const std::array<double, 3>& v, double lim = kMaxCoordMm) noexcept {
    return std::isfinite(v[0]) && std::isfinite(v[1]) && std::isfinite(v[2]) &&
           std::abs(v[0]) <= lim && std::abs(v[1]) <= lim && std::abs(v[2]) <= lim;
}
Eigen::Matrix3d RotFromSE3(const std::array<double, 16>& t) noexcept {
    Eigen::Matrix3d r; r << t[0], t[1], t[2], t[4], t[5], t[6], t[8], t[9], t[10]; return r;
}
Eigen::Vector3d TransFromSE3(const std::array<double, 16>& t) noexcept { return {t[3], t[7], t[11]}; }
std::array<double, 16> PackSE3(const Eigen::Matrix3d& r, const Eigen::Vector3d& p) noexcept {
    return {r(0, 0), r(0, 1), r(0, 2), p.x(), r(1, 0), r(1, 1), r(1, 2), p.y(), r(2, 0), r(2, 1), r(2, 2), p.z(), 0.0, 0.0, 0.0, 1.0};
}
Eigen::Matrix3d ExpSO3(const Eigen::Vector3d& w) noexcept {
    const double th = w.norm();
    Eigen::Matrix3d skew; skew << 0.0, -w.z(), w.y(), w.z(), 0.0, -w.x(), -w.y(), w.x(), 0.0;
    if (th < 1.0e-8) return Eigen::Matrix3d::Identity() + skew + 0.5 * skew * skew;
    return Eigen::Matrix3d::Identity() + (std::sin(th) / th) * skew + ((1.0 - std::cos(th)) / (th * th)) * (skew * skew);
}
Eigen::Matrix3d ProjectProperSO3(const Eigen::Matrix3d& m) noexcept {
    Eigen::JacobiSVD<Eigen::Matrix3d> svd(m, Eigen::ComputeFullU | Eigen::ComputeFullV);
    Eigen::Matrix3d u = svd.matrixU(), v = svd.matrixV(), d = Eigen::Matrix3d::Identity();
    if ((u * v.transpose()).determinant() < 0.0) d(2, 2) = -1.0;
    return u * d * v.transpose();
}
double CoordMedian(std::vector<double>& vals) {
    if (vals.empty()) return 0.0;
    const std::size_t mid = vals.size() / 2u;
    std::nth_element(vals.begin(), vals.begin() + static_cast<std::ptrdiff_t>(mid), vals.end());
    return vals[mid];
}

struct IcpTrialResult {
    Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
    Eigen::Vector3d t = Eigen::Vector3d::Zero();
    std::size_t inliers = 0;
    double rms_mm = 1.0e9, huber_cost = 1.0e12, min_normal_eig = 0.0;
    uint32_t iters = 0;
    bool valid = false;
};

IcpTrialResult RunPointToPlaneHuberIcp(
    const std::vector<Eigen::Vector3d>& cad_p, const std::vector<Eigen::Vector3d>& cad_n,
    const std::vector<Eigen::Vector3d>& scan_p, const Eigen::Vector3d& center,
    Eigen::Matrix3d R, Eigen::Vector3d t, const WorkpiecePoseConfig& cfg, uint32_t max_iters, double cell_bound_mm) {
    IcpTrialResult out{};
    const std::size_t n_cad = cad_p.size(), n_scan = scan_p.size();
    std::vector<Eigen::Vector3d> mod_p(n_cad), mod_n(n_cad);
    const double tight_euclid = std::max(cell_bound_mm, 3.0 * cfg.trim_inlier_dist_mm);
    const double start_gate = std::max(cfg.corr_max_dist_mm, tight_euclid);

    for (uint32_t it = 0; it < max_iters; ++it) {
        out.iters = it + 1u;
        const double alpha = (max_iters > 1u) ? static_cast<double>(it) / static_cast<double>(max_iters - 1u) : 1.0;
        const double gate_d = (1.0 - alpha) * start_gate + alpha * tight_euclid, gate_d2 = gate_d * gate_d;
        for (std::size_t j = 0; j < n_cad; ++j) { mod_p[j] = R * cad_p[j] + t; mod_n[j] = R * cad_n[j]; }

        Eigen::Matrix<double, 6, 6> H = 1.0e-6 * Eigen::Matrix<double, 6, 6>::Identity();
        Eigen::Matrix<double, 6, 1> g = Eigen::Matrix<double, 6, 1>::Zero();
        std::size_t used = 0;
        for (std::size_t i = 0; i < n_scan; ++i) {
            double best_d2 = gate_d2; std::size_t best_j = n_cad;
            for (std::size_t j = 0; j < n_cad; ++j) {
                const double d2 = (scan_p[i] - mod_p[j]).squaredNorm();
                if (d2 <= best_d2) { best_d2 = d2; best_j = j; }
            }
            if (best_j == n_cad) continue;
            const double r_plane = mod_n[best_j].dot(mod_p[best_j] - scan_p[i]), abs_r = std::abs(r_plane);
            if (alpha > 0.65 && abs_r > 2.5 * cfg.trim_inlier_dist_mm) continue;
            const double w = (abs_r <= cfg.huber_delta_mm) ? 1.0 : (cfg.huber_delta_mm / abs_r);
            Eigen::Matrix<double, 6, 1> J;
            J.head<3>() = (mod_p[best_j] - center).cross(mod_n[best_j]);
            J.tail<3>() = mod_n[best_j];
            H.noalias() += w * (J * J.transpose());
            g.noalias() -= w * r_plane * J;
            ++used;
        }
        if (used < 12u) break;
        const Eigen::Matrix<double, 6, 1> dx = H.ldlt().solve(g);
        if (!dx.allFinite()) break;
        const Eigen::Vector3d dw = dx.head<3>(), dv = dx.tail<3>();
        const Eigen::Matrix3d dR = ExpSO3(dw);
        R = ProjectProperSO3(dR * R);
        t = dR * (t - center) + center + dv;
        if (dw.norm() < 1.0e-6 && dv.norm() < 1.0e-4) break;
    }

    for (std::size_t j = 0; j < n_cad; ++j) { mod_p[j] = R * cad_p[j] + t; mod_n[j] = R * cad_n[j]; }
    const double inl_d2 = tight_euclid * tight_euclid;
    double sq_sum = 0.0, huber_sum = 0.0;
    Eigen::Matrix3d n_cov = Eigen::Matrix3d::Zero();
    for (std::size_t i = 0; i < n_scan; ++i) {
        double best_d2 = inl_d2; std::size_t best_j = n_cad;
        for (std::size_t j = 0; j < n_cad; ++j) {
            const double d2 = (scan_p[i] - mod_p[j]).squaredNorm();
            if (d2 <= best_d2) { best_d2 = d2; best_j = j; }
        }
        if (best_j == n_cad) { huber_sum += 2.0 * cfg.huber_delta_mm * cfg.trim_inlier_dist_mm; continue; }
        const double r = mod_n[best_j].dot(mod_p[best_j] - scan_p[i]), ar = std::abs(r);
        huber_sum += (ar <= cfg.huber_delta_mm) ? (0.5 * r * r) : (cfg.huber_delta_mm * (ar - 0.5 * cfg.huber_delta_mm));
        if (ar <= cfg.trim_inlier_dist_mm) {
            ++out.inliers; sq_sum += r * r;
            n_cov.noalias() += mod_n[best_j] * mod_n[best_j].transpose();
        }
    }
    out.R = R; out.t = t; out.huber_cost = huber_sum;
    if (out.inliers >= 12u) {
        out.rms_mm = std::sqrt(sq_sum / static_cast<double>(out.inliers));
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(n_cov / static_cast<double>(out.inliers));
        if (es.info() == Eigen::Success) out.min_normal_eig = es.eigenvalues()(0);
        out.valid = true;
    }
    return out;
}
}  // namespace

bool ValidateWorkpiecePoseConfig(const WorkpiecePoseConfig& cfg) noexcept {
    if (!Finite3(cfg.aabb_min_mm) || !Finite3(cfg.aabb_max_mm)) return false;
    for (int k = 0; k < 3; ++k) if (!(cfg.aabb_min_mm[k] < cfg.aabb_max_mm[k])) return false;
    return std::isfinite(cfg.voxel_size_mm) && cfg.voxel_size_mm > 0.05 && cfg.voxel_size_mm <= 50.0 &&
           std::isfinite(cfg.corr_max_dist_mm) && cfg.corr_max_dist_mm >= 2.0 && cfg.corr_max_dist_mm <= 500.0 &&
           std::isfinite(cfg.huber_delta_mm) && cfg.huber_delta_mm > 0.01 && cfg.huber_delta_mm <= 50.0 &&
           std::isfinite(cfg.trim_inlier_dist_mm) && cfg.trim_inlier_dist_mm >= 0.1 && cfg.trim_inlier_dist_mm <= 50.0 &&
           std::isfinite(cfg.min_inlier_ratio) && cfg.min_inlier_ratio >= 0.20 && cfg.min_inlier_ratio <= 0.95 &&
           std::isfinite(cfg.max_rms_mm) && cfg.max_rms_mm > 0.01 && cfg.max_rms_mm <= 20.0 &&
           cfg.max_icp_iterations >= 4u && cfg.max_icp_iterations <= 250u &&
           cfg.coarse_yaw_starts >= 1u && cfg.coarse_yaw_starts <= 72u;
}

std::vector<std::array<double, 3>> CropAndVoxelDownsample(
    const std::vector<std::array<double, 3>>& raw_base_mm, const WorkpiecePoseConfig& cfg) {
    if (!ValidateWorkpiecePoseConfig(cfg) || raw_base_mm.empty() || raw_base_mm.size() > 262144u) return {};
    struct VoxelItem { int64_t ix, iy, iz; std::array<double, 3> pt; };
    std::vector<VoxelItem> items; items.reserve(raw_base_mm.size());
    const double inv_v = 1.0 / cfg.voxel_size_mm;
    for (const auto& p : raw_base_mm) {
        if (!Finite3(p) || p[0] < cfg.aabb_min_mm[0] || p[0] > cfg.aabb_max_mm[0] ||
            p[1] < cfg.aabb_min_mm[1] || p[1] > cfg.aabb_max_mm[1] ||
            p[2] < cfg.aabb_min_mm[2] || p[2] > cfg.aabb_max_mm[2]) continue;
        items.push_back({static_cast<int64_t>(std::floor((p[0] - cfg.aabb_min_mm[0]) * inv_v)),
                         static_cast<int64_t>(std::floor((p[1] - cfg.aabb_min_mm[1]) * inv_v)),
                         static_cast<int64_t>(std::floor((p[2] - cfg.aabb_min_mm[2]) * inv_v)), p});
    }
    std::stable_sort(items.begin(), items.end(), [](const VoxelItem& a, const VoxelItem& b) {
        return std::tie(a.ix, a.iy, a.iz) < std::tie(b.ix, b.iy, b.iz);
    });
    std::vector<std::array<double, 3>> out;
    for (std::size_t i = 0, j = 0; i < items.size(); i = j) {
        j = i + 1u;
        double sx = items[i].pt[0], sy = items[i].pt[1], sz = items[i].pt[2];
        while (j < items.size() && items[j].ix == items[i].ix && items[j].iy == items[i].iy && items[j].iz == items[i].iz) {
            sx += items[j].pt[0]; sy += items[j].pt[1]; sz += items[j].pt[2]; ++j;
        }
        const double inv_n = 1.0 / static_cast<double>(j - i);
        out.push_back({sx * inv_n, sy * inv_n, sz * inv_n});
    }
    return out;
}

contracts::PerceptionStatus StitchCalibratedLaserProfiles(
    const std::vector<laser::LaserProfile2D>& profiles, const std::vector<std::array<double, 16>>& T_base_flange_seq,
    const std::array<double, 16>& T_flange_sensor, std::vector<std::array<double, 3>>& out_cloud_base_mm) {
    if (profiles.empty() || profiles.size() > 1024u || profiles.size() != T_base_flange_seq.size()) return contracts::PerceptionStatus::INVALID_ARGUMENT;
    std::array<double, 16> inv_tmp{}; double err = 0.0;
    if (!scene_graph::VerifyRigidTransformSE3(T_flange_sensor, inv_tmp, err)) return contracts::PerceptionStatus::INVALID_TRANSFORM;
    std::vector<std::array<double, 3>> cloud;
    for (std::size_t i = 0; i < profiles.size(); ++i) {
        if (!scene_graph::VerifyRigidTransformSE3(T_base_flange_seq[i], inv_tmp, err)) return contracts::PerceptionStatus::INVALID_TRANSFORM;
        const auto t_bs = scene_graph::MultiplySE3(T_base_flange_seq[i], T_flange_sensor);
        for (const auto& pt : profiles[i].points) {
            if (!pt.valid || !std::isfinite(pt.x_mm) || !std::isfinite(pt.z_mm) || std::abs(pt.x_mm) > 1.0e5 || std::abs(pt.z_mm) > 1.0e5) continue;
            const auto pb = scene_graph::TransformPointSE3(t_bs, {pt.x_mm, 0.0, pt.z_mm});
            if (!Finite3(pb)) return contracts::PerceptionStatus::INVALID_TRANSFORM;
            cloud.push_back(pb);
        }
    }
    if (cloud.empty()) return contracts::PerceptionStatus::INSUFFICIENT_INLIERS;
    out_cloud_base_mm = std::move(cloud);
    return contracts::PerceptionStatus::OK;
}

std::vector<OrientedPoint3D> BuildDefaultLBracketCadModel(double length_mm, double width_mm, double height_mm) {
    std::vector<OrientedPoint3D> cad;
    if (!(std::isfinite(length_mm) && std::isfinite(width_mm) && std::isfinite(height_mm) &&
          length_mm >= 20.0 && length_mm <= 1000.0 && width_mm >= 20.0 && width_mm <= 1000.0 &&
          height_mm >= 20.0 && height_mm <= 1000.0)) return cad;
    const int nx = static_cast<int>(std::clamp(std::round(length_mm / 8.0), 6.0, 125.0));
    const int ny = static_cast<int>(std::clamp(std::round(width_mm / 8.0), 6.0, 125.0));
    const int nz = static_cast<int>(std::clamp(std::round(height_mm / 8.0), 5.0, 125.0));
    for (int ix = 0; ix < nx; ++ix) {
        const double x = length_mm * (static_cast<double>(ix) + 0.5) / static_cast<double>(nx);
        for (int iy = 0; iy < ny; ++iy) cad.push_back({{x, width_mm * (static_cast<double>(iy) + 0.5) / static_cast<double>(ny), 0.0}, {0.0, 0.0, 1.0}});
        for (int iz = 0; iz < nz; ++iz) cad.push_back({{x, 0.0, height_mm * (static_cast<double>(iz) + 0.5) / static_cast<double>(nz)}, {0.0, 1.0, 0.0}});
    }
    for (int iy = 0; iy < ny; ++iy) {
        const double fy = (static_cast<double>(iy) + 0.5) / static_cast<double>(ny);
        for (int iz = 0; iz < nz; ++iz) {
            const double fz = (static_cast<double>(iz) + 0.5) / static_cast<double>(nz);
            if (fy + fz <= 0.95) cad.push_back({{0.0, fy * width_mm, fz * height_mm}, {1.0, 0.0, 0.0}});
        }
    }
    return cad;
}

std::vector<std::array<double, 3>> GenerateSyntheticWorkpieceScan6D(
    const std::vector<OrientedPoint3D>& cad_model_wp, const std::array<double, 16>& true_T_base_wp,
    double noise_sigma_mm, double specular_outlier_ratio, uint64_t seed) {
    std::vector<std::array<double, 3>> out;
    std::array<double, 16> inv_tmp{}; double err = 0.0;
    if (cad_model_wp.empty() || !scene_graph::VerifyRigidTransformSE3(true_T_base_wp, inv_tmp, err) ||
        !std::isfinite(noise_sigma_mm) || noise_sigma_mm < 0.0 || !std::isfinite(specular_outlier_ratio)) return out;
    const double sr = std::clamp(specular_outlier_ratio, 0.0, 0.45);
    const std::size_t n_spec = static_cast<std::size_t>(std::llround(static_cast<double>(cad_model_wp.size()) * sr / std::max(0.05, 1.0 - sr)));
    out.reserve(cad_model_wp.size() + n_spec);
    std::mt19937_64 rng(seed);
    std::normal_distribution<double> noise(0.0, noise_sigma_mm > 0.0 ? noise_sigma_mm : 1.0e-12);
    std::uniform_real_distribution<double> sp_ang(-kPi, kPi), sp_dist(25.0, 65.0);
    for (const auto& cp : cad_model_wp) {
        auto pb = scene_graph::TransformPointSE3(true_T_base_wp, cp.pos_mm);
        if (noise_sigma_mm > 0.0) { pb[0] += noise(rng); pb[1] += noise(rng); pb[2] += noise(rng); }
        out.push_back(pb);
    }
    for (std::size_t k = 0; k < n_spec; ++k) {
        auto pb = scene_graph::TransformPointSE3(true_T_base_wp, cad_model_wp[k % cad_model_wp.size()].pos_mm);
        const double d = sp_dist(rng), a = sp_ang(rng);
        out.push_back({pb[0] + d * std::cos(a), pb[1] + d * std::sin(a), pb[2] + d});
    }
    return out;
}

contracts::PerceptionStatus EstimateWorkpiecePose6D(
    const std::vector<OrientedPoint3D>& cad_model_wp, const std::vector<std::array<double, 3>>& scan_base_mm,
    const std::array<double, 16>& initial_T_base_wp, const std::vector<std::array<double, 3>>& ref_seam_wp_mm,
    const WorkpiecePoseConfig& cfg, WorkpiecePoseProposal& io_proposal) noexcept {
    try {
        const auto t0 = std::chrono::steady_clock::now();
        std::array<double, 16> inv_tmp{}; double err = 0.0;
        if (!ValidateWorkpiecePoseConfig(cfg) || cad_model_wp.size() < 18u || cad_model_wp.size() > 16384u ||
            scan_base_mm.size() < 18u || scan_base_mm.size() > 262144u || ref_seam_wp_mm.size() > 512u) return contracts::PerceptionStatus::INVALID_ARGUMENT;
        if (!scene_graph::VerifyRigidTransformSE3(initial_T_base_wp, inv_tmp, err)) return contracts::PerceptionStatus::INVALID_TRANSFORM;
        for (const auto& sp : ref_seam_wp_mm) if (!Finite3(sp)) return contracts::PerceptionStatus::INVALID_ARGUMENT;

        std::vector<Eigen::Vector3d> cad_p, cad_n;
        cad_p.reserve(cad_model_wp.size()); cad_n.reserve(cad_model_wp.size());
        Eigen::Vector3d mean_cad = Eigen::Vector3d::Zero();
        for (const auto& c : cad_model_wp) {
            if (!Finite3(c.pos_mm) || !Finite3(c.normal, 10.0)) return contracts::PerceptionStatus::INVALID_ARGUMENT;
            const Eigen::Vector3d n(c.normal[0], c.normal[1], c.normal[2]), p(c.pos_mm[0], c.pos_mm[1], c.pos_mm[2]);
            const double nn = n.norm();
            if (!(nn > 1.0e-3)) return contracts::PerceptionStatus::INVALID_ARGUMENT;
            cad_p.push_back(p); cad_n.push_back(n / nn); mean_cad += p;
        }
        mean_cad /= static_cast<double>(cad_p.size());

        const auto ds = CropAndVoxelDownsample(scan_base_mm, cfg);
        if (ds.size() < 18u) return contracts::PerceptionStatus::INSUFFICIENT_INLIERS;
        std::vector<Eigen::Vector3d> scan_p; scan_p.reserve(ds.size());
        std::vector<double> xs, ys, zs; xs.reserve(ds.size()); ys.reserve(ds.size()); zs.reserve(ds.size());
        for (const auto& p : ds) { scan_p.emplace_back(p[0], p[1], p[2]); xs.push_back(p[0]); ys.push_back(p[1]); zs.push_back(p[2]); }
        const Eigen::Vector3d med_scan(CoordMedian(xs), CoordMedian(ys), CoordMedian(zs));

        Eigen::Vector3d cad_min = cad_p.front(), cad_max = cad_p.front();
        for (const auto& cp : cad_p) { cad_min = cad_min.cwiseMin(cp); cad_max = cad_max.cwiseMax(cp); }
        const double max_span = (cad_max - cad_min).maxCoeff();
        const double cell_bound = std::clamp(1.6 * max_span / std::sqrt(static_cast<double>(cad_p.size())), 10.0, 35.0);
        const Eigen::Matrix3d R_init = RotFromSE3(initial_T_base_wp);
        IcpTrialResult best = RunPointToPlaneHuberIcp(cad_p, cad_n, scan_p, med_scan, R_init, TransFromSE3(initial_T_base_wp), cfg, 8u, cell_bound);
        for (uint32_t k = 0; k < cfg.coarse_yaw_starts; ++k) {
            const double yaw = (2.0 * kPi * static_cast<double>(k)) / static_cast<double>(cfg.coarse_yaw_starts);
            Eigen::Matrix3d Rz = Eigen::Matrix3d::Identity();
            Rz(0, 0) = std::cos(yaw); Rz(0, 1) = -std::sin(yaw); Rz(1, 0) = std::sin(yaw); Rz(1, 1) = std::cos(yaw);
            const Eigen::Matrix3d Rk = Rz * R_init;
            const auto cand = RunPointToPlaneHuberIcp(cad_p, cad_n, scan_p, med_scan, Rk, med_scan - Rk * mean_cad, cfg, 8u, cell_bound);
            if (cand.inliers > best.inliers + 3u || (cand.inliers + 3u >= best.inliers && cand.huber_cost < best.huber_cost)) best = cand;
        }

        const auto refined = RunPointToPlaneHuberIcp(cad_p, cad_n, scan_p, med_scan, best.R, best.t, cfg, cfg.max_icp_iterations, cell_bound);
        const double inl_ratio = static_cast<double>(refined.inliers) / static_cast<double>(scan_p.size());
        if (!refined.valid || inl_ratio < cfg.min_inlier_ratio) return contracts::PerceptionStatus::OUTLIER_DOMINATED;
        if (refined.min_normal_eig < 0.03 || refined.rms_mm > cfg.max_rms_mm) return contracts::PerceptionStatus::INSUFFICIENT_INLIERS;
        const auto T_est = PackSE3(refined.R, refined.t);
        if (!scene_graph::VerifyRigidTransformSE3(T_est, inv_tmp, err)) return contracts::PerceptionStatus::INVALID_TRANSFORM;

        WorkpiecePoseProposal out = io_proposal;
        if (out.proposal_id.empty()) out.proposal_id = "wp6d_01";
        if (out.workpiece_frame_id.empty()) out.workpiece_frame_id = "workpiece";
        out.review_status = "proposal"; out.T_base_workpiece = T_est; out.rms_residual_mm = refined.rms_mm;
        out.inlier_ratio = inl_ratio; out.confidence = std::clamp(inl_ratio * std::exp(-0.35 * refined.rms_mm / cfg.max_rms_mm), 0.0, 1.0);
        out.iterations_used = refined.iters; out.seam_points_wp_mm = ref_seam_wp_mm;
        out.localized_seam_base_mm.clear(); out.localized_seam_base_mm.reserve(ref_seam_wp_mm.size());
        for (const auto& sp : ref_seam_wp_mm) out.localized_seam_base_mm.push_back(scene_graph::TransformPointSE3(T_est, sp));
        out.inference_ms = std::max(0.001, std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count());
        out.valid = true; io_proposal = std::move(out);
        return contracts::PerceptionStatus::OK;
    } catch (...) { return contracts::PerceptionStatus::INVALID_ARGUMENT; }
}
}  // namespace robotperception::pose_est

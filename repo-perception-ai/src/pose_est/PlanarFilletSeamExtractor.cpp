#include "robotperception/pose_est/PlanarFilletSeamExtractor.hpp"
#include <Eigen/Dense>
#include <Eigen/Eigenvalues>
#include <nlohmann/json.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <random>

namespace robotperception::pose_est {
namespace {
constexpr double kMaxPtCoordMm = 1.0e6, kDegToRad = 3.14159265358979323846 / 180.0;
struct PlaneFit {
    Eigen::Vector3d centroid = Eigen::Vector3d::Zero(), normal = Eigen::Vector3d::UnitZ();
    std::vector<std::size_t> inliers;
    double sum_sq_err = 0.0;
};
bool FitPlaneRansacPca(const std::vector<Eigen::Vector3d>& pts, const std::vector<uint8_t>& available,
                       const PlanarFilletExtractorConfig& cfg, std::mt19937_64& rng,
                       const Eigen::Vector3d* prev_normal, double max_abs_dot, PlaneFit& out) noexcept {
    std::vector<std::size_t> pool, best_inliers, cur_inliers;
    pool.reserve(pts.size()); cur_inliers.reserve(pts.size());
    for (std::size_t i = 0; i < pts.size(); ++i) if (available[i] != 0u) pool.push_back(i);
    if (pool.size() < cfg.min_plane_inliers || pool.size() < 3u) return false;
    for (uint32_t iter = 0; iter < cfg.ransac_iterations; ++iter) {
        const std::size_t ia = pool[rng() % pool.size()], ib = pool[rng() % pool.size()], ic = pool[rng() % pool.size()];
        if (ia == ib || ia == ic || ib == ic) continue;
        const Eigen::Vector3d n_raw = (pts[ib] - pts[ia]).cross(pts[ic] - pts[ia]);
        const double nn = n_raw.norm();
        if (!std::isfinite(nn) || nn <= 1e-3) continue;
        const Eigen::Vector3d n = n_raw / nn;
        if (prev_normal != nullptr && std::fabs(n.dot(*prev_normal)) > max_abs_dot) continue;
        cur_inliers.clear();
        for (std::size_t idx : pool) if (std::fabs(n.dot(pts[idx] - pts[ia])) <= cfg.inlier_threshold_mm) cur_inliers.push_back(idx);
        if (cur_inliers.size() > best_inliers.size()) best_inliers = cur_inliers;
    }
    if (best_inliers.size() < cfg.min_plane_inliers) return false;
    Eigen::Vector3d mean = Eigen::Vector3d::Zero(), rn_vec = Eigen::Vector3d::UnitZ();
    std::vector<std::size_t> cur = best_inliers;
    const double thr2 = cfg.inlier_threshold_mm * cfg.inlier_threshold_mm;
    for (int pass = 0; pass < 3; ++pass) {
        if (pass > 0) {
            cur.clear();
            for (std::size_t idx : pool) if (std::fabs(rn_vec.dot(pts[idx] - mean)) <= cfg.inlier_threshold_mm) cur.push_back(idx);
            if (cur.size() < cfg.min_plane_inliers) return false;
        }
        mean.setZero();
        for (std::size_t idx : cur) mean += pts[idx];
        mean /= static_cast<double>(cur.size());
        Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
        for (std::size_t idx : cur) { const Eigen::Vector3d d = pts[idx] - mean; cov.noalias() += d * d.transpose(); }
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(cov);
        if (eig.info() != Eigen::Success) return false;
        const double ev0 = std::max(0.0, eig.eigenvalues()(0)), ev1 = eig.eigenvalues()(1);
        if (!std::isfinite(ev1) || ev1 < static_cast<double>(cur.size()) * 0.25 * thr2 || ev1 <= 9.0 * ev0) return false;
        rn_vec = eig.eigenvectors().col(0);
        const double rn = rn_vec.norm();
        if (!std::isfinite(rn) || rn <= 1e-9) return false;
        rn_vec /= rn;
    }
    if (prev_normal != nullptr && std::fabs(rn_vec.dot(*prev_normal)) > max_abs_dot) return false;
    out.inliers = std::move(cur); out.sum_sq_err = 0.0;
    for (std::size_t idx : out.inliers) { const double e = rn_vec.dot(pts[idx] - mean); out.sum_sq_err += e * e; }
    out.centroid = mean; out.normal = rn_vec;
    return true;
}
bool ReqStr(const nlohmann::json& j, const char* k, std::string& out) {
    const auto it = j.find(k); return it != j.end() && it->is_string() && (out = it->get<std::string>(), true);
}
bool ReqUint64(const nlohmann::json& j, const char* k, uint64_t& out) noexcept {
    const auto it = j.find(k);
    if (it == j.end() || !it->is_number_integer()) return false;
    return it->is_number_unsigned() ? (out = it->get<uint64_t>(), true)
                                    : (it->get<int64_t>() >= 0 && (out = static_cast<uint64_t>(it->get<int64_t>()), true));
}
bool ReqFinite(const nlohmann::json& j, const char* k, double& out) noexcept {
    const auto it = j.find(k);
    if (it == j.end() || !it->is_number()) return false;
    const double v = it->get<double>(); return std::isfinite(v) && (out = (v == 0.0 ? 0.0 : v), true);
}
template <std::size_t N>
bool ReqFiniteArr(const nlohmann::json& j, const char* k, std::array<double, N>& out) noexcept {
    const auto it = j.find(k);
    if (it == j.end() || !it->is_array() || it->size() != N) return false;
    for (std::size_t i = 0; i < N; ++i) {
        if (!(*it)[i].is_number() || !std::isfinite((*it)[i].get<double>())) return false;
        const double v = (*it)[i].get<double>(); out[i] = (v == 0.0) ? 0.0 : v;
    }
    return true;
}
bool NormalizeIdOrDefault(std::string& id, const char* def_val) {
    if (id.empty()) id = def_val;
    return contracts::IsSafePerceptionId(id);
}
}  // namespace

std::vector<std::array<double, 3>> GenerateSyntheticFilletScan(
    double seam_len_mm, double noise_sigma_mm, std::size_t points_per_plane, std::size_t outlier_count, uint64_t seed) {
    std::vector<std::array<double, 3>> cloud;
    if (!std::isfinite(seam_len_mm) || seam_len_mm <= 0.0 || !std::isfinite(noise_sigma_mm) || noise_sigma_mm < 0.0 || points_per_plane < 2u) return cloud;
    cloud.reserve(points_per_plane * 2u + outlier_count);
    std::mt19937_64 rng(seed);
    std::normal_distribution<double> gauss(0.0, noise_sigma_mm > 0.0 ? noise_sigma_mm : 1e-12);
    std::uniform_real_distribution<double> span_leg(2.5, 32.0), out_pos(-45.0, 65.0), out_off(15.0, 55.0);
    for (std::size_t i = 0; i < points_per_plane; ++i) {
        const double x = seam_len_mm * (static_cast<double>(i) / static_cast<double>(points_per_plane - 1u));
        const double l1 = span_leg(rng), n1 = (noise_sigma_mm > 0.0) ? gauss(rng) : 0.0;
        const double n2 = (noise_sigma_mm > 0.0) ? gauss(rng) : 0.0, l2 = span_leg(rng);
        cloud.push_back({x, l1, n1}); cloud.push_back({x, n2, l2});
    }
    for (std::size_t i = 0; i < outlier_count; ++i) cloud.push_back({out_pos(rng), -out_off(rng), -out_off(rng)});
    return cloud;
}

contracts::PerceptionStatus ExtractPlanarFilletSeam(
    const std::vector<std::array<double, 3>>& points_wp_mm, const PlanarFilletExtractorConfig& cfg,
    contracts::SeamProposal& io_proposal) noexcept {
    using contracts::PerceptionStatus;
    try {
        const auto t_start = std::chrono::steady_clock::now();
        if (!std::isfinite(cfg.inlier_threshold_mm) || cfg.inlier_threshold_mm <= 0.0 || cfg.min_plane_inliers < 4u ||
            cfg.min_plane_inliers > 32768u || !std::isfinite(cfg.min_dihedral_deg) || cfg.min_dihedral_deg < 10.0 ||
            cfg.min_dihedral_deg > 85.0 || !std::isfinite(cfg.min_seam_length_mm) || cfg.min_seam_length_mm <= 0.0 ||
            cfg.ransac_iterations < 8u || points_wp_mm.size() > 65536u) return PerceptionStatus::INVALID_ARGUMENT;
        contracts::SeamProposal cand = io_proposal;
        if (!NormalizeIdOrDefault(cand.proposal_id, "seam_prop_01") || !NormalizeIdOrDefault(cand.project_id, "scan_proj") ||
            !NormalizeIdOrDefault(cand.scan_asset_id, "scan_asset") || !NormalizeIdOrDefault(cand.workpiece_frame_id, "workpiece") ||
            cand.workpiece_frame_id == "base" || !NormalizeIdOrDefault(cand.seam_id, "seam_01")) return PerceptionStatus::INVALID_ARGUMENT;
        for (const auto& p : points_wp_mm)
            if (!std::isfinite(p[0]) || !std::isfinite(p[1]) || !std::isfinite(p[2]) || std::hypot(p[0], std::hypot(p[1], p[2])) > kMaxPtCoordMm)
                return PerceptionStatus::INVALID_ARGUMENT;
        if (points_wp_mm.size() < 2u * cfg.min_plane_inliers) return PerceptionStatus::INSUFFICIENT_INLIERS;
        std::vector<Eigen::Vector3d> pts; pts.reserve(points_wp_mm.size());
        for (const auto& p : points_wp_mm) pts.emplace_back(p[0], p[1], p[2]);
        std::vector<uint8_t> avail(pts.size(), 1u);
        std::mt19937_64 rng(cfg.rng_seed);
        PlaneFit pf1{}, pf2{};
        if (!FitPlaneRansacPca(pts, avail, cfg, rng, nullptr, 1.0, pf1)) return PerceptionStatus::INSUFFICIENT_INLIERS;
        for (std::size_t idx : pf1.inliers) avail[idx] = 0u;
        if (!FitPlaneRansacPca(pts, avail, cfg, rng, &pf1.normal, std::cos(cfg.min_dihedral_deg * kDegToRad), pf2)) return PerceptionStatus::INSUFFICIENT_INLIERS;

        const std::size_t total_inliers = pf1.inliers.size() + pf2.inliers.size();
        const double inlier_ratio = static_cast<double>(total_inliers) / static_cast<double>(pts.size());
        if (inlier_ratio < 0.50) return PerceptionStatus::OUTLIER_DOMINATED;
        if (pf1.normal.dot(pf2.centroid - pf1.centroid) < 0.0) pf1.normal = -pf1.normal;
        if (pf2.normal.dot(pf1.centroid - pf2.centroid) < 0.0) pf2.normal = -pf2.normal;
        Eigen::Vector3d bisector = pf1.normal + pf2.normal, tangent = pf1.normal.cross(pf2.normal);
        const double bn = bisector.norm(), tn = tangent.norm();
        if (!std::isfinite(bn) || bn <= 1e-6 || !std::isfinite(tn) || tn <= 1e-6) return PerceptionStatus::INSUFFICIENT_INLIERS;
        bisector /= bn; tangent /= tn;
        int dom = (std::fabs(tangent[1]) > std::fabs(tangent[0])) ? 1 : 0;
        if (std::fabs(tangent[2]) > std::fabs(tangent[dom])) dom = 2;
        if (tangent[dom] < 0.0) tangent = -tangent;

        const double d1 = pf1.normal.dot(pf1.centroid), d2 = pf2.normal.dot(pf2.centroid), c12 = pf1.normal.dot(pf2.normal), denom = 1.0 - c12 * c12;
        if (!std::isfinite(denom) || denom <= 1e-6) return PerceptionStatus::INSUFFICIENT_INLIERS;
        const Eigen::Vector3d p_line = ((d1 - d2 * c12) * pf1.normal + (d2 - d1 * c12) * pf2.normal) / denom;
        double s_min = std::numeric_limits<double>::infinity(), s_max = -std::numeric_limits<double>::infinity();
        for (std::size_t idx : pf1.inliers) { const double s = (pts[idx] - p_line).dot(tangent); s_min = std::min(s_min, s); s_max = std::max(s_max, s); }
        for (std::size_t idx : pf2.inliers) { const double s = (pts[idx] - p_line).dot(tangent); s_min = std::min(s_min, s); s_max = std::max(s_max, s); }
        if (!std::isfinite(s_min) || !std::isfinite(s_max) || (s_max - s_min) < cfg.min_seam_length_mm) return PerceptionStatus::INSUFFICIENT_INLIERS;

        const Eigen::Vector3d p_start = p_line + s_min * tangent, p_end = p_line + s_max * tangent;
        const double rms = std::sqrt((pf1.sum_sq_err + pf2.sum_sq_err) / static_cast<double>(total_inliers));
        const double conf = std::clamp(inlier_ratio * std::exp(-0.35 * rms / cfg.inlier_threshold_mm), 0.0, 1.0);
        const double elapsed_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t_start).count();
        cand.review_status = "proposal"; cand.confidence = conf; cand.rms_residual_mm = rms; cand.inlier_ratio = inlier_ratio; cand.inference_ms = std::max(0.001, elapsed_ms);
        cand.seam_points_wp_mm = {{p_start.x(), p_start.y(), p_start.z()}, {p_end.x(), p_end.y(), p_end.z()}};
        cand.surface_normal_wp = {bisector.x(), bisector.y(), bisector.z()};
        cand.seam_tangent_wp = {tangent.x(), tangent.y(), tangent.z()};
        io_proposal = std::move(cand);
        return PerceptionStatus::OK;
    } catch (...) { return PerceptionStatus::INVALID_ARGUMENT; }
}

std::string SerializeSeamProposalJson(const contracts::SeamProposal& p) {
    return nlohmann::json{
        {"schema_version", contracts::kSeamProposalSchema}, {"proposal_id", p.proposal_id}, {"project_id", p.project_id},
        {"scan_asset_id", p.scan_asset_id}, {"workpiece_frame_id", p.workpiece_frame_id}, {"seam_id", p.seam_id},
        {"weld_side", p.weld_side}, {"review_status", "proposal"}, {"model_id", p.model_id}, {"model_version", p.model_version},
        {"ts_ns", p.ts_ns}, {"scene_revision", p.scene_revision}, {"scan_revision", p.scan_revision},
        {"confidence", p.confidence}, {"inlier_ratio", p.inlier_ratio}, {"rms_residual_mm", p.rms_residual_mm},
        {"icp_rms_mm", p.rms_residual_mm}, {"inference_ms", p.inference_ms}, {"latency_ms", p.inference_ms},
        {"units", {{"length", "mm"}, {"angle", "rad"}}}, {"T_base_workpiece", p.T_base_workpiece},
        {"seam_points_wp_mm", p.seam_points_wp_mm}, {"surface_normal_wp", p.surface_normal_wp},
        {"seam_tangent_wp", p.seam_tangent_wp}}.dump(-1, ' ', false, nlohmann::json::error_handler_t::replace);
}

contracts::PerceptionStatus ParseSeamProposalJson(const std::string& json_utf8, contracts::SeamProposal& out) {
    using contracts::PerceptionStatus;
    if (json_utf8.empty() || json_utf8.size() > 262144u || !contracts::IsValidUtf8NoNul(json_utf8)) return PerceptionStatus::PARSE_ERROR;
    const auto j = nlohmann::json::parse(json_utf8, nullptr, false);
    if (j.is_discarded() || !j.is_object()) return PerceptionStatus::PARSE_ERROR;
    std::string sv, len_u, ang_u;
    if (!ReqStr(j, "schema_version", sv)) return PerceptionStatus::PARSE_ERROR;
    if (sv != contracts::kSeamProposalSchema) return PerceptionStatus::UNSUPPORTED_VERSION;
    if (!j.contains("units") || !j["units"].is_object() || !ReqStr(j["units"], "length", len_u) ||
        !ReqStr(j["units"], "angle", ang_u) || len_u != "mm" || ang_u != "rad") return PerceptionStatus::MISSING_OR_INVALID_UNITS;
    contracts::SeamProposal c{};
    if (!ReqStr(j, "proposal_id", c.proposal_id) || !contracts::IsSafePerceptionId(c.proposal_id) ||
        !ReqStr(j, "project_id", c.project_id) || !contracts::IsSafePerceptionId(c.project_id) ||
        !ReqStr(j, "scan_asset_id", c.scan_asset_id) || !contracts::IsSafePerceptionId(c.scan_asset_id) ||
        !ReqStr(j, "workpiece_frame_id", c.workpiece_frame_id) || !contracts::IsSafePerceptionId(c.workpiece_frame_id) ||
        c.workpiece_frame_id == "base" || !ReqStr(j, "seam_id", c.seam_id) || !contracts::IsSafePerceptionId(c.seam_id) ||
        !ReqStr(j, "weld_side", c.weld_side) || !ReqStr(j, "review_status", c.review_status) ||
        !ReqStr(j, "model_id", c.model_id) || !ReqStr(j, "model_version", c.model_version) ||
        !ReqUint64(j, "ts_ns", c.ts_ns) || !ReqUint64(j, "scene_revision", c.scene_revision) ||
        !ReqUint64(j, "scan_revision", c.scan_revision) || !ReqFinite(j, "confidence", c.confidence) ||
        !ReqFinite(j, "rms_residual_mm", c.rms_residual_mm) || !ReqFinite(j, "inference_ms", c.inference_ms) ||
        !ReqFiniteArr<16>(j, "T_base_workpiece", c.T_base_workpiece) || !ReqFiniteArr<3>(j, "surface_normal_wp", c.surface_normal_wp) ||
        !ReqFiniteArr<3>(j, "seam_tangent_wp", c.seam_tangent_wp)) return PerceptionStatus::PARSE_ERROR;
    const double n_norm = std::hypot(c.surface_normal_wp[0], std::hypot(c.surface_normal_wp[1], c.surface_normal_wp[2]));
    const double t_norm = std::hypot(c.seam_tangent_wp[0], std::hypot(c.seam_tangent_wp[1], c.seam_tangent_wp[2]));
    const double nt_dot = c.surface_normal_wp[0] * c.seam_tangent_wp[0] + c.surface_normal_wp[1] * c.seam_tangent_wp[1] + c.surface_normal_wp[2] * c.seam_tangent_wp[2];
    if (c.review_status != "proposal" || c.ts_ns == 0ULL || c.scene_revision == 0ULL || c.scan_revision == 0ULL ||
        c.confidence < 0.0 || c.confidence > 1.0 || c.rms_residual_mm < 0.0 || c.inference_ms < 0.0 ||
        std::fabs(n_norm - 1.0) > 1e-3 || std::fabs(t_norm - 1.0) > 1e-3 || std::fabs(nt_dot) > 1e-3) return PerceptionStatus::INVALID_ARGUMENT;
    std::array<double, 16> inv{}; double err = 1.0;
    if (!scene_graph::VerifyRigidTransformSE3(c.T_base_workpiece, inv, err)) return PerceptionStatus::INVALID_TRANSFORM;
    const auto pts_it = j.find("seam_points_wp_mm");
    if (pts_it == j.end() || !pts_it->is_array() || pts_it->size() < 2u || pts_it->size() > 256u) return PerceptionStatus::PARSE_ERROR;
    for (const auto& pj : *pts_it) {
        if (!pj.is_array() || pj.size() != 3u) return PerceptionStatus::PARSE_ERROR;
        std::array<double, 3> pt{};
        for (std::size_t k = 0; k < 3u; ++k) {
            if (!pj[k].is_number() || !std::isfinite(pj[k].get<double>())) return PerceptionStatus::PARSE_ERROR;
            pt[k] = pj[k].get<double>();
        }
        if (std::hypot(pt[0], std::hypot(pt[1], pt[2])) > kMaxPtCoordMm) return PerceptionStatus::INVALID_ARGUMENT;
        c.seam_points_wp_mm.push_back(pt);
    }
    if (j.contains("inlier_ratio") && (!ReqFinite(j, "inlier_ratio", c.inlier_ratio) || c.inlier_ratio < 0.0 || c.inlier_ratio > 1.0))
        return PerceptionStatus::INVALID_ARGUMENT;
    out = std::move(c);
    return PerceptionStatus::OK;
}
}  // namespace robotperception::pose_est

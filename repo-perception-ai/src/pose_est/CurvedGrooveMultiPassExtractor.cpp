#include "robotperception/pose_est/CurvedGrooveMultiPassExtractor.hpp"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <random>

namespace robotperception::pose_est {
namespace {
constexpr double kPi = 3.14159265358979323846, kDegToRad = kPi / 180.0;

std::string MakeIpcReply(const char* type, const std::string& cid, int64_t ts_ms, nlohmann::json payload) {
    return nlohmann::json{{"schema_version", contracts::kPerceptionIpcSchema}, {"type", type}, {"correlation_id", cid},
                          {"ts_ms", ts_ms}, {"payload", std::move(payload)}}.dump(-1, ' ', false, nlohmann::json::error_handler_t::replace);
}
bool OptStr(const nlohmann::json& j, const char* k, const char* def_v, std::string& out) {
    const auto it = j.find(k); return (it == j.end()) ? ((out = def_v), true) : (it->is_string() && contracts::IsValidUtf8NoNul(out = it->get<std::string>()));
}
bool OptBool(const nlohmann::json& j, const char* k, bool def_v, bool& out) {
    const auto it = j.find(k); return (it == j.end()) ? ((out = def_v), true) : (it->is_boolean() && ((out = it->get<bool>()), true));
}
bool OptNum(const nlohmann::json& j, const char* k, double def_v, double& out) {
    const auto it = j.find(k); return (it == j.end()) ? ((out = def_v), true) : (it->is_number() && std::isfinite(out = it->get<double>()));
}
double MedianSlice(std::vector<double> vals) {
    if (vals.empty()) return 0.0;
    const auto mid = vals.begin() + static_cast<std::ptrdiff_t>(vals.size() / 2u);
    std::nth_element(vals.begin(), mid, vals.end()); return *mid;
}
std::array<double, 3> NormalizeVec3(const std::array<double, 3>& v, const std::array<double, 3>& fb) noexcept {
    const double n = std::hypot(v[0], std::hypot(v[1], v[2]));
    return (std::isfinite(n) && n > 1.0e-9) ? std::array<double, 3>{v[0] / n, v[1] / n, v[2] / n} : fb;
}
bool AppendD9GrooveRecord(const std::filesystem::path& data_dir, const CurvedGrooveProposal& prop) {
    if (data_dir.empty()) return true;
    std::error_code ec; std::filesystem::create_directories(data_dir, ec);
    if (ec || !std::filesystem::is_directory(data_dir, ec)) return false;
    std::ofstream out(data_dir / "ai_predictions.jsonl", std::ios::binary | std::ios::app);
    if (!out.is_open()) return false;
    out << nlohmann::json{{"schema_version", contracts::kAiPredictionSchema}, {"ts_ns", prop.ts_ns}, {"model", prop.model_id},
        {"model_version", prop.model_version}, {"model_sha256", prop.model_sha256}, {"rollout_lane", prop.rollout_lane},
        {"proposal_id", prop.proposal_id}, {"workpiece_frame_id", prop.workpiece_frame_id}, {"scene_revision", prop.scene_revision},
        {"confidence", prop.confidence}, {"rms_residual_mm", 0.0}, {"inference_ms", prop.inference_ms},
        {"seam_candidates", nlohmann::json::array({{{"seam_id", prop.seam_id}, {"polyline_mm", prop.spline_knots_wp_mm},
                                                    {"confidence", prop.confidence}, {"pass_count", prop.passes.size()}}})}}
        .dump(-1, ' ', false, nlohmann::json::error_handler_t::replace) << '\n';
    out.flush(); return out.good();
}
}  // namespace

const char* ToString(GroovePassRole role) noexcept {
    static const char* const k[] = {"ROOT", "FILL", "CAP"};
    return static_cast<unsigned>(role) < 3u ? k[static_cast<unsigned>(role)] : "ROOT";
}

std::vector<CurvedGrooveProfileStation> BuildSyntheticCurvedVGrooveScan(
    const std::array<double, 16>& T_base_workpiece, const std::array<double, 16>& T_flange_sensor,
    std::size_t station_count, double radius_mm, double sweep_deg,
    double base_depth_mm, double base_gap_mm, double noise_sigma_mm, uint64_t seed) {
    std::array<double, 16> inv_bw{}, inv_fs{}; double err_bw = 0.0, err_fs = 0.0;
    if (station_count < kMinGrooveStations || station_count > kMaxGrooveStations ||
        !std::isfinite(radius_mm) || radius_mm <= 10.0 || !std::isfinite(sweep_deg) || sweep_deg <= 1.0 || sweep_deg > 175.0 ||
        !std::isfinite(base_depth_mm) || base_depth_mm <= 1.0 || !std::isfinite(base_gap_mm) || base_gap_mm < 0.0 ||
        !std::isfinite(noise_sigma_mm) || noise_sigma_mm < 0.0 || noise_sigma_mm > 50.0 ||
        !scene_graph::VerifyRigidTransformSE3(T_base_workpiece, inv_bw, err_bw) ||
        !scene_graph::VerifyRigidTransformSE3(T_flange_sensor, inv_fs, err_fs)) return {};
    std::mt19937_64 rng(seed); std::normal_distribution<double> nz(0.0, noise_sigma_mm > 0.0 ? noise_sigma_mm : 1.0e-12);
    const double sweep_rad = sweep_deg * kDegToRad, tan_bevel = 0.5773502691896257;
    std::vector<CurvedGrooveProfileStation> out(station_count);
    for (std::size_t k = 0; k < station_count; ++k) {
        const double u = static_cast<double>(k) / static_cast<double>(station_count - 1u), th = u * sweep_rad, c = std::cos(th), s = std::sin(th);
        const double depth_k = base_depth_mm * (1.0 + 0.08 * std::sin(kPi * u)), gap_k = base_gap_mm * (1.0 + 0.12 * std::sin(kPi * u)), hilo_k = 0.25 * std::sin(2.0 * kPi * u);
        const std::array<double, 3> root_wp{radius_mm * s, radius_mm * (1.0 - c), 12.0 * s};
        const std::array<double, 16> t_wp_s{s, c, 0.0, root_wp[0], -c, s, 0.0, root_wp[1], 0.0, 0.0, 1.0, root_wp[2] + depth_k, 0.0, 0.0, 0.0, 1.0};
        out[k].ts_ns = 1000000000ULL + static_cast<uint64_t>(k) * 20000000ULL;
        out[k].T_base_flange = scene_graph::MultiplySE3(scene_graph::MultiplySE3(T_base_workpiece, t_wp_s), inv_fs);
        const double half_g = 0.5 * gap_k, half_top = half_g + depth_k * tan_bevel;
        out[k].points_xz_mm.reserve(81);
        for (int i = -40; i <= 40; ++i) {
            const double x = 0.35 * static_cast<double>(i), ax = std::fabs(x), z_sh = (x < 0.0) ? (-0.5 * hilo_k) : (0.5 * hilo_k);
            double z = (ax <= half_g) ? (z_sh - depth_k) : ((ax < half_top) ? (z_sh - depth_k * ((half_top - ax) / (half_top - half_g))) : z_sh);
            if (noise_sigma_mm > 0.0) z += nz(rng);
            out[k].points_xz_mm.push_back({x, z});
        }
    }
    return out;
}

contracts::PerceptionStatus AnalyzeCurvedGrooveMultiPass(
    const std::vector<CurvedGrooveProfileStation>& stations, const std::array<double, 16>& T_base_workpiece,
    const CurvedGrooveConfig& cfg, CurvedGrooveProposal& io_proposal) {
    const auto t0 = std::chrono::steady_clock::now();
    if (stations.size() < kMinGrooveStations || stations.size() > kMaxGrooveStations ||
        !std::isfinite(cfg.min_depth_mm) || !std::isfinite(cfg.max_depth_mm) || !std::isfinite(cfg.max_root_gap_mm) ||
        !std::isfinite(cfg.max_hi_lo_mm) || !std::isfinite(cfg.nominal_bead_area_mm2) || !std::isfinite(cfg.root_standoff_mm) ||
        cfg.min_depth_mm < 0.5 || cfg.max_depth_mm <= cfg.min_depth_mm || cfg.max_depth_mm > 200.0 ||
        cfg.max_root_gap_mm <= 0.0 || cfg.max_root_gap_mm > 50.0 || cfg.max_hi_lo_mm <= 0.0 || cfg.max_hi_lo_mm > 25.0 ||
        cfg.nominal_bead_area_mm2 < 1.0 || cfg.nominal_bead_area_mm2 > 500.0 ||
        cfg.root_standoff_mm < 0.0 || cfg.root_standoff_mm > 20.0 || cfg.root_standoff_mm >= cfg.max_depth_mm ||
        cfg.max_passes == 0u || cfg.max_passes > 16u)
        return contracts::PerceptionStatus::INVALID_ARGUMENT;
    std::array<double, 16> t_wp_base{}, inv_fs{}; double err_bw = 0.0, err_fs = 0.0;
    if (!scene_graph::VerifyRigidTransformSE3(T_base_workpiece, t_wp_base, err_bw) ||
        !scene_graph::VerifyRigidTransformSE3(cfg.T_flange_sensor, inv_fs, err_fs))
        return contracts::PerceptionStatus::INVALID_TRANSFORM;

    CurvedGrooveProposal cand = io_proposal;
    cand.review_status = "proposal"; cand.T_base_workpiece = T_base_workpiece;
    cand.stations.assign(stations.size(), GrooveStationMeasurement{});
    double area_sum = 0.0, depth_sum = 0.0, width_sum = 0.0, max_gap = 0.0, max_hilo = 0.0;

    for (std::size_t k = 0; k < stations.size(); ++k) {
        const auto& st = stations[k];
        std::array<double, 16> inv_bf{}; double err_bf = 0.0;
        if (!scene_graph::VerifyRigidTransformSE3(st.T_base_flange, inv_bf, err_bf)) return contracts::PerceptionStatus::INVALID_TRANSFORM;
        if (st.points_xz_mm.size() < 25u || st.points_xz_mm.size() > 4096u) return contracts::PerceptionStatus::INVALID_ARGUMENT;
        std::vector<std::array<double, 2>> pts = st.points_xz_mm;
        for (const auto& p : pts) if (!std::isfinite(p[0]) || !std::isfinite(p[1]) || std::fabs(p[0]) > 500.0 || std::fabs(p[1]) > 500.0) return contracts::PerceptionStatus::INVALID_ARGUMENT;
        std::sort(pts.begin(), pts.end(), [](const auto& a, const auto& b) { return a[0] < b[0]; });
        const std::size_t n_pts = pts.size(), sh_n = std::max<std::size_t>(4u, n_pts / 6u);
        if ((pts.back()[0] - pts.front()[0]) < 6.0) return contracts::PerceptionStatus::INVALID_ARGUMENT;
        std::vector<double> lx, lz, rx, rz;
        for (std::size_t i = 0; i < sh_n; ++i) { lx.push_back(pts[i][0]); lz.push_back(pts[i][1]); rx.push_back(pts[n_pts - 1u - i][0]); rz.push_back(pts[n_pts - 1u - i][1]); }
        const double xl = MedianSlice(std::move(lx)), zl = MedianSlice(std::move(lz)), xr = MedianSlice(std::move(rx)), zr = MedianSlice(std::move(rz));
        if (!(xr > xl + 2.0)) return contracts::PerceptionStatus::INVALID_ARGUMENT;
        const double hilo = std::fabs(zr - zl);
        if (hilo > cfg.max_hi_lo_mm) return contracts::PerceptionStatus::OUTLIER_DOMINATED;

        std::vector<double> z_f(n_pts, 0.0), dep(n_pts, 0.0);
        z_f[0] = MedianSlice({pts[0][1], pts[1][1], pts[2][1]});
        z_f[n_pts - 1u] = MedianSlice({pts[n_pts - 3u][1], pts[n_pts - 2u][1], pts[n_pts - 1u][1]});
        for (std::size_t i = 1u; i + 1u < n_pts; ++i) z_f[i] = MedianSlice({pts[i - 1u][1], pts[i][1], pts[i + 1u][1]});
        for (std::size_t i = 0; i < n_pts; ++i) dep[i] = (zl + ((pts[i][0] - xl) / (xr - xl)) * (zr - zl)) - z_f[i];
        const auto pk_it = std::max_element(dep.begin(), dep.end());
        const std::size_t pk = static_cast<std::size_t>(pk_it - dep.begin());
        const double depth = *pk_it;
        if (depth < cfg.min_depth_mm) return contracts::PerceptionStatus::INSUFFICIENT_INLIERS;
        if (depth > cfg.max_depth_mm) return contracts::PerceptionStatus::OUTLIER_DOMINATED;

        std::size_t m_lo = pk, m_hi = pk, r_lo = pk, r_hi = pk, h_lo = pk, h_hi = pk;
        while (m_lo > 0u && dep[m_lo - 1u] >= 0.15 * depth) --m_lo;
        while (m_hi + 1u < n_pts && dep[m_hi + 1u] >= 0.15 * depth) ++m_hi;
        while (r_lo > m_lo && dep[r_lo - 1u] >= 0.88 * depth) --r_lo;
        while (r_hi < m_hi && dep[r_hi + 1u] >= 0.88 * depth) ++r_hi;
        const double half_d_l = 0.5 * (zl - z_f[pk]), half_d_r = 0.5 * (zr - z_f[pk]);
        while (h_lo > m_lo && (zl - z_f[h_lo]) > half_d_l) --h_lo;
        while (h_hi < m_hi && (zr - z_f[h_hi]) > half_d_r) ++h_hi;
        auto interp_x = [&](std::size_t i0, std::size_t i1, double z_ref, double target_d) {
            const double d0 = z_ref - z_f[i0], d1 = z_ref - z_f[i1], den = d1 - d0;
            return (std::fabs(den) > 1.0e-9) ? (pts[i0][0] + std::clamp((target_d - d0) / den, 0.0, 1.0) * (pts[i1][0] - pts[i0][0])) : pts[i0][0];
        };
        const double x_wl = (h_lo < pk) ? interp_x(h_lo, h_lo + 1u, zl, half_d_l) : pts[r_lo][0];
        const double x_wr = (h_hi > pk) ? interp_x(h_hi - 1u, h_hi, zr, half_d_r) : pts[r_hi][0];
        const double xm_l = pts[m_lo][0], xm_r = pts[m_hi][0], xr_l = pts[r_lo][0], xr_r = pts[r_hi][0], x_root = 0.5 * (x_wl + x_wr);
        double w_sum = 0.0, wz_sum = 0.0;
        for (std::size_t i = r_lo; i <= r_hi; ++i) if (dep[i] >= 0.94 * depth) { w_sum += dep[i]; wz_sum += dep[i] * z_f[i]; }
        if (!(xm_r > xm_l + 1.0) || w_sum <= 1.0e-6) return contracts::PerceptionStatus::INSUFFICIENT_INLIERS;
        const double root_gap = std::max(0.0, xr_r - xr_l);
        if (root_gap > cfg.max_root_gap_mm) return contracts::PerceptionStatus::OUTLIER_DOMINATED;
        double area = 0.0;
        for (std::size_t i = m_lo; i < m_hi; ++i)
            area += 0.5 * (std::max(0.0, dep[i]) + std::max(0.0, dep[i + 1u])) * (pts[i + 1u][0] - pts[i][0]);
        if (area < 0.5) return contracts::PerceptionStatus::INSUFFICIENT_INLIERS;

        const std::array<double, 3> p_root_s{x_root, 0.0, wz_sum / w_sum};
        const auto t_base_s = scene_graph::MultiplySE3(st.T_base_flange, cfg.T_flange_sensor), t_wp_s = scene_graph::MultiplySE3(t_wp_base, t_base_s);
        auto& m = cand.stations[k];
        m.root_gap_mm = root_gap; m.depth_mm = depth; m.top_width_mm = xm_r - xm_l; m.area_mm2 = area; m.hi_lo_mismatch_mm = hilo;
        m.root_wp_mm = scene_graph::TransformPointSE3(t_wp_s, p_root_s); m.root_base_mm = scene_graph::TransformPointSE3(t_base_s, p_root_s);
        m.surface_normal_wp = NormalizeVec3({t_wp_s[2], t_wp_s[6], t_wp_s[10]}, {0.0, 0.0, 1.0});
        area_sum += area; depth_sum += depth; width_sum += m.top_width_mm; max_gap = std::max(max_gap, root_gap); max_hilo = std::max(max_hilo, hilo);
    }

    const std::size_t n_st = cand.stations.size();
    std::vector<std::array<double, 3>> d2(n_st, {0.0, 0.0, 0.0});
    for (std::size_t k = 1u; k + 1u < n_st; ++k) for (int a = 0; a < 3; ++a)
        d2[k][a] = cand.stations[k - 1u].root_wp_mm[a] - 2.0 * cand.stations[k].root_wp_mm[a] + cand.stations[k + 1u].root_wp_mm[a];
    d2[0] = d2[1]; d2[n_st - 1u] = d2[n_st - 2u];
    cand.spline_knots_wp_mm.resize(n_st); cand.spline_knots_base_mm.resize(n_st);
    for (std::size_t k = 0; k < n_st; ++k) {
        if (k == 0u || k + 1u == n_st) cand.spline_knots_wp_mm[k] = cand.stations[k].root_wp_mm;
        else for (int a = 0; a < 3; ++a)
            cand.spline_knots_wp_mm[k][a] = cand.stations[k].root_wp_mm[a] - 0.0625 * (d2[k - 1u][a] - 2.0 * d2[k][a] + d2[k + 1u][a]);
        cand.spline_knots_base_mm[k] = scene_graph::TransformPointSE3(T_base_workpiece, cand.spline_knots_wp_mm[k]);
        cand.stations[k].smoothed_knot_wp_mm = cand.spline_knots_wp_mm[k]; cand.stations[k].smoothed_knot_base_mm = cand.spline_knots_base_mm[k];
    }
    std::vector<std::array<double, 3>> chords(n_st - 1u); std::vector<double> ds_vec(n_st - 1u, 0.0);
    double cum_s = 0.0; cand.stations[0].arc_s_mm = 0.0;
    for (std::size_t k = 0; k + 1u < n_st; ++k) {
        const auto& p0 = cand.spline_knots_wp_mm[k]; const auto& p1 = cand.spline_knots_wp_mm[k + 1u];
        chords[k] = {p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]};
        ds_vec[k] = std::hypot(chords[k][0], std::hypot(chords[k][1], chords[k][2]));
        if (!(ds_vec[k] >= 1.0)) return contracts::PerceptionStatus::INVALID_ARGUMENT;
        if (k > 0u && ((chords[k - 1u][0] * chords[k][0] + chords[k - 1u][1] * chords[k][1] + chords[k - 1u][2] * chords[k][2]) < 0.0))
            return contracts::PerceptionStatus::INVALID_ARGUMENT;
        cum_s += ds_vec[k]; cand.stations[k + 1u].arc_s_mm = cum_s;
    }
    for (std::size_t k = 0; k < n_st; ++k) {
        std::array<double, 3> raw_t = (k == 0u) ? chords[0] : ((k + 1u == n_st) ? chords[n_st - 2u] : std::array<double, 3>{});
        if (k > 0u && k + 1u < n_st) {
            const double d0 = ds_vec[k - 1u], d1 = ds_vec[k], w0 = d1 / (d0 * (d0 + d1)), w1 = d0 / (d1 * (d0 + d1));
            raw_t = {w0 * chords[k - 1u][0] + w1 * chords[k][0], w0 * chords[k - 1u][1] + w1 * chords[k][1], w0 * chords[k - 1u][2] + w1 * chords[k][2]};
        }
        const auto tan = NormalizeVec3(raw_t, {1.0, 0.0, 0.0});
        const auto& n0 = cand.stations[k].surface_normal_wp;
        const double ndt = n0[0] * tan[0] + n0[1] * tan[1] + n0[2] * tan[2];
        if (std::fabs(ndt) > 0.85) return contracts::PerceptionStatus::INVALID_TRANSFORM;
        cand.stations[k].seam_tangent_wp = tan;
        cand.stations[k].surface_normal_wp = NormalizeVec3({n0[0] - ndt * tan[0], n0[1] - ndt * tan[1], n0[2] - ndt * tan[2]}, {0.0, 0.0, 1.0});
    }

    const double mean_area = area_sum / static_cast<double>(n_st), mean_depth = depth_sum / static_cast<double>(n_st), mean_width = width_sum / static_cast<double>(n_st);
    bool any_clamped = false;
    for (auto& m : cand.stations) {
        const double rel = (m.area_mm2 - mean_area) / std::max(1.0, mean_area), raw_v = -0.55 * rel, raw_w = 0.55 * rel;
        m.trim_clamped = (std::fabs(raw_v) > kMaxGrooveAdaptiveTrimRatio) || (std::fabs(raw_w) > kMaxGrooveAdaptiveTrimRatio);
        m.travel_speed_trim_ratio = std::clamp(raw_v, -kMaxGrooveAdaptiveTrimRatio, kMaxGrooveAdaptiveTrimRatio);
        m.wire_feed_trim_ratio = std::clamp(raw_w, -kMaxGrooveAdaptiveTrimRatio, kMaxGrooveAdaptiveTrimRatio);
        any_clamped = any_clamped || m.trim_clamped;
    }

    const uint32_t n_passes = std::clamp<uint32_t>(static_cast<uint32_t>(std::ceil(mean_area / cfg.nominal_bead_area_mm2)), 1u, cfg.max_passes);
    const double z_root = std::min(cfg.root_standoff_mm, 0.35 * mean_depth);
    const double z_cap = std::max(z_root + 0.25 * mean_depth, mean_depth - std::min(0.6, 0.12 * mean_depth));
    cand.passes.clear(); cand.passes.reserve(n_passes);
    for (uint32_t p = 0; p < n_passes; ++p) {
        GroovePassProposal gp{}; gp.pass_index = p; gp.pass_id = (p + 1u < 10u ? "pass_0" : "pass_") + std::to_string(p + 1u); gp.review_status = "proposal";
        if (p == 0u) {
            gp.role = GroovePassRole::ROOT; gp.delta_y_mm = 0.0; gp.delta_z_mm = z_root;
            gp.weave_amplitude_mm = std::clamp(0.35 * max_gap, 0.0, 1.5); gp.travel_speed_trim_ratio = -0.05; gp.wire_feed_trim_ratio = -0.05;
        } else if (p + 1u == n_passes) {
            gp.role = GroovePassRole::CAP; gp.delta_y_mm = 0.0; gp.delta_z_mm = z_cap;
            gp.weave_amplitude_mm = std::clamp(0.28 * mean_width, 1.0, 4.5); gp.travel_speed_trim_ratio = -0.08; gp.wire_feed_trim_ratio = 0.06;
        } else {
            gp.role = GroovePassRole::FILL; const double frac = static_cast<double>(p) / static_cast<double>(n_passes - 1u), lat = 0.18 * frac * mean_width;
            gp.delta_z_mm = z_root + frac * (z_cap - z_root);
            gp.delta_y_mm = (n_passes <= 3u) ? 0.0 : (((p % 2u) == 1u) ? -lat : lat);
            gp.weave_amplitude_mm = std::clamp(0.18 * frac * mean_width, 0.5, 3.2); gp.travel_speed_trim_ratio = 0.0; gp.wire_feed_trim_ratio = 0.05;
        }
        gp.travel_speed_trim_ratio = std::clamp(gp.travel_speed_trim_ratio, -kMaxGrooveAdaptiveTrimRatio, kMaxGrooveAdaptiveTrimRatio);
        gp.wire_feed_trim_ratio = std::clamp(gp.wire_feed_trim_ratio, -kMaxGrooveAdaptiveTrimRatio, kMaxGrooveAdaptiveTrimRatio);
        gp.trim_clamped = any_clamped; cand.passes.push_back(std::move(gp));
    }

    cand.total_arc_length_mm = cum_s; cand.mean_area_mm2 = mean_area; cand.max_root_gap_mm = max_gap; cand.max_hi_lo_mm = max_hilo;
    cand.confidence = std::clamp(0.96 - 0.06 * (max_hilo / cfg.max_hi_lo_mm) - 0.04 * (max_gap / cfg.max_root_gap_mm), 0.55, 0.99);
    cand.inference_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    io_proposal = std::move(cand); return contracts::PerceptionStatus::OK;
}

std::string HandleAnalyzeCurvedGrooveIpc(
    const std::string& req_payload_json, const std::string& cid, int64_t ts_ms, uint64_t now_ns,
    const std::filesystem::path& data_dir, const std::array<double, 16>& T_flange_sensor,
    const std::string& sensor_calib_id, const policy::ModelRegistry& registry, bool freeze_world_ts,
    scene_graph::WorldSnapshot& io_world, uint64_t& io_proposal_seq, bool& out_log_ok) {
    out_log_ok = true;
    auto err = [&](const char* code, const std::string& det) { return MakeIpcReply("ERROR", cid, ts_ms, {{"ok", false}, {"error_code", code}, {"detail", det}}); };
    try { if (req_payload_json.empty() || req_payload_json.size() > 262144u || !contracts::IsValidUtf8NoNul(req_payload_json) ||
        now_ns == 0ULL || now_ns > 0x7FFFFFFFFFFFFFFFULL) return err("INVALID_PAYLOAD", "bad_groove_envelope");
    const auto pl = nlohmann::json::parse(req_payload_json, nullptr, false);
    if (pl.is_discarded() || !pl.is_object()) return err("INVALID_PAYLOAD", "bad_groove_payload");
    std::string wp_frame, preset, seam_id; bool keep_ts = false, use_canary = false;
    CurvedGrooveConfig cfg{}; cfg.T_flange_sensor = T_flange_sensor;
    double st_cnt = 7.0, rad = 180.0, swp = 45.0, bdep = 8.0, bgap = 1.6, nsig = 0.03;
    if (!OptStr(pl, "workpiece_frame_id", "workpiece", wp_frame) || !OptStr(pl, "seam_id", "curved_groove_01", seam_id) ||
        !OptBool(pl, "preserve_world_ts", false, keep_ts) || !OptBool(pl, "use_canary", false, use_canary) ||
        !OptNum(pl, "nominal_bead_area_mm2", cfg.nominal_bead_area_mm2, cfg.nominal_bead_area_mm2) ||
        !OptNum(pl, "max_hi_lo_mm", cfg.max_hi_lo_mm, cfg.max_hi_lo_mm) || !contracts::IsSafePerceptionId(seam_id))
        return err("INVALID_PAYLOAD", "invalid_groove_args");
    if (!contracts::IsSafePerceptionId(wp_frame) || wp_frame == "base") return err("INVALID_FRAME_GRAPH", "invalid_workpiece_frame_id");
    if (use_canary && !registry.HasCanary()) return err("NOT_FOUND", "no_canary_model_registered");
    const auto& card = use_canary ? registry.CanaryModel() : registry.ActiveModel();
    std::array<double, 16> t_base_wp{};
    if (!io_world.ResolveTransformFromBase(wp_frame, t_base_wp)) return err("INVALID_FRAME_GRAPH", "workpiece_frame_not_in_world_snapshot");

    std::vector<CurvedGrooveProfileStation> stations;
    if (pl.contains("stations")) {
        if (!pl["stations"].is_array() || pl["stations"].size() < kMinGrooveStations || pl["stations"].size() > kMaxGrooveStations)
            return err("INVALID_PAYLOAD", "invalid_stations_array");
        for (const auto& sj : pl["stations"]) {
            if (!sj.is_object() || !sj.contains("T_base_flange") || !sj["T_base_flange"].is_array() || sj["T_base_flange"].size() != 16u ||
                !sj.contains("points_xz_mm") || !sj["points_xz_mm"].is_array() ||
                sj["points_xz_mm"].size() < 25u || sj["points_xz_mm"].size() > 4096u) return err("INVALID_PAYLOAD", "bad_station_entry");
            CurvedGrooveProfileStation st{}; st.ts_ns = now_ns; st.points_xz_mm.reserve(sj["points_xz_mm"].size());
            for (std::size_t m = 0; m < 16u; ++m) {
                if (!sj["T_base_flange"][m].is_number() || !std::isfinite(sj["T_base_flange"][m].get<double>())) return err("INVALID_PAYLOAD", "bad_station_tf");
                st.T_base_flange[m] = sj["T_base_flange"][m].get<double>();
            }
            for (const auto& pt : sj["points_xz_mm"]) {
                if (!pt.is_array() || pt.size() != 2u || !pt[0].is_number() || !pt[1].is_number() ||
                    !std::isfinite(pt[0].get<double>()) || !std::isfinite(pt[1].get<double>())) return err("INVALID_PAYLOAD", "bad_station_pt");
                st.points_xz_mm.push_back({pt[0].get<double>(), pt[1].get<double>()});
            }
            stations.push_back(std::move(st));
        }
    } else {
        if (!OptStr(pl, "groove_preset", "curved_pipe_v_groove", preset) || preset != "curved_pipe_v_groove" ||
            !OptNum(pl, "station_count", 7.0, st_cnt) || !OptNum(pl, "radius_mm", 180.0, rad) ||
            !OptNum(pl, "sweep_deg", 45.0, swp) || !OptNum(pl, "base_depth_mm", 8.0, bdep) ||
            !OptNum(pl, "base_gap_mm", 1.6, bgap) || !OptNum(pl, "noise_sigma_mm", 0.03, nsig) ||
            st_cnt < 3.0 || st_cnt > 32.0 || std::floor(st_cnt) != st_cnt)
            return err("INVALID_PAYLOAD", "invalid_groove_preset_args");
        stations = BuildSyntheticCurvedVGrooveScan(t_base_wp, T_flange_sensor, static_cast<std::size_t>(st_cnt), rad, swp, bdep, bgap, nsig, 0xB18030ULL + io_proposal_seq);
    }

    CurvedGrooveProposal prop{};
    prop.proposal_id = "cgroove_" + std::to_string(io_proposal_seq + 1ULL); prop.seam_id = seam_id; prop.workpiece_frame_id = wp_frame;
    prop.ts_ns = now_ns; prop.scene_revision = io_world.SceneRevision();
    prop.model_id = use_canary ? card.model_id : "curved_groove_multipass_v1";
    prop.model_version = card.model_version; prop.model_sha256 = card.manifest_sha256;
    prop.rollout_lane = use_canary ? "canary" : "active"; prop.sensor_calibration_id = sensor_calib_id;
    const auto st = AnalyzeCurvedGrooveMultiPass(stations, t_base_wp, cfg, prop);
    if (st != contracts::PerceptionStatus::OK) return err(contracts::ToString(st), "curved_groove_analysis_failed");
    if (!AppendD9GrooveRecord(data_dir, prop)) { out_log_ok = false; return err("LOG_ERROR", "d9_log_write_failed"); }
    ++io_proposal_seq;
    if (!keep_ts && !freeze_world_ts)
        (void)scene_graph::WorldSnapshot::BuildValidated(now_ns, io_world.SceneRevision(), io_world.Producer(), io_world.Frames(), io_world.Obstacles(), io_world);

    nlohmann::json st_arr = nlohmann::json::array(), ps_arr = nlohmann::json::array();
    for (const auto& s : prop.stations) st_arr.push_back({{"arc_s_mm", s.arc_s_mm}, {"root_gap_mm", s.root_gap_mm}, {"depth_mm", s.depth_mm},
        {"top_width_mm", s.top_width_mm}, {"area_mm2", s.area_mm2}, {"hi_lo_mismatch_mm", s.hi_lo_mismatch_mm},
        {"travel_speed_trim_ratio", s.travel_speed_trim_ratio}, {"wire_feed_trim_ratio", s.wire_feed_trim_ratio}, {"trim_clamped", s.trim_clamped},
        {"smoothed_knot_wp_mm", s.smoothed_knot_wp_mm}, {"smoothed_knot_base_mm", s.smoothed_knot_base_mm},
        {"surface_normal_wp", s.surface_normal_wp}, {"seam_tangent_wp", s.seam_tangent_wp}});
    for (const auto& p : prop.passes) ps_arr.push_back({{"pass_index", p.pass_index}, {"pass_id", p.pass_id}, {"role", ToString(p.role)},
        {"review_status", "proposal"}, {"delta_y_mm", p.delta_y_mm}, {"delta_z_mm", p.delta_z_mm}, {"weave_amplitude_mm", p.weave_amplitude_mm},
        {"travel_speed_trim_ratio", p.travel_speed_trim_ratio}, {"wire_feed_trim_ratio", p.wire_feed_trim_ratio}, {"trim_clamped", p.trim_clamped}});
    return MakeIpcReply("CURVED_GROOVE_PROPOSAL", cid, ts_ms, {{"ok", true}, {"curved_groove_proposal", {
        {"proposal_id", prop.proposal_id}, {"seam_id", prop.seam_id}, {"workpiece_frame_id", prop.workpiece_frame_id}, {"review_status", "proposal"},
        {"model_id", prop.model_id}, {"model_version", prop.model_version}, {"model_sha256", prop.model_sha256}, {"rollout_lane", prop.rollout_lane},
        {"sensor_calibration_id", prop.sensor_calibration_id}, {"ts_ns", prop.ts_ns}, {"scene_revision", prop.scene_revision},
        {"T_base_workpiece", prop.T_base_workpiece}, {"total_arc_length_mm", prop.total_arc_length_mm}, {"mean_area_mm2", prop.mean_area_mm2},
        {"max_root_gap_mm", prop.max_root_gap_mm}, {"max_hi_lo_mm", prop.max_hi_lo_mm}, {"confidence", prop.confidence}, {"inference_ms", prop.inference_ms},
        {"spline_knots_wp_mm", prop.spline_knots_wp_mm}, {"spline_knots_base_mm", prop.spline_knots_base_mm},
        {"stations", std::move(st_arr)}, {"passes", std::move(ps_arr)}}}, {"world_snapshot", nlohmann::json::parse(io_world.ToJsonString())}});
    } catch (...) { return err("INVALID_PAYLOAD", "ipc_exception"); }
}

}  // namespace robotperception::pose_est

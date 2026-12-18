#include "robotperception/pose_est/PostWeldBeadInspector.hpp"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <random>
namespace robotperception::pose_est {
namespace {
constexpr double kPi = 3.14159265358979323846, kRadToDeg = 180.0 / kPi;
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
double MedianVal(std::vector<double> v) {
    if (v.empty()) return 0.0;
    const auto m = v.begin() + static_cast<std::ptrdiff_t>(v.size() / 2u);
    std::nth_element(v.begin(), m, v.end());
    return *m;
}
std::array<double, 3> Normalize3(const std::array<double, 3>& v, const std::array<double, 3>& fb) noexcept {
    const double n = std::hypot(v[0], std::hypot(v[1], v[2]));
    return (std::isfinite(n) && n > 1.0e-9) ? std::array<double, 3>{v[0] / n, v[1] / n, v[2] / n} : fb;
}
bool FitHuberWing(const std::vector<std::array<double, 2>>& pts, std::size_t i0, std::size_t i1, double& b0, double& b1) noexcept {
    if (i1 <= i0 + 3u) return false;
    std::vector<double> xs, zs;
    for (std::size_t i = i0; i < i1; ++i) { xs.push_back(pts[i][0]); zs.push_back(pts[i][1]); }
    const double xm = MedianVal(std::move(xs)), zm = MedianVal(std::move(zs));
    b1 = 0.0; b0 = zm;
    for (int iter = 0; iter < 5; ++iter) {
        double sw = 0.0, sx = 0.0, sz = 0.0, sxx = 0.0, sxz = 0.0;
        for (std::size_t i = i0; i < i1; ++i) {
            const double x = pts[i][0], z = pts[i][1], r = std::fabs(z - (b0 + b1 * x));
            const double w = (r <= 0.25) ? 1.0 : (0.25 / r);
            sw += w; sx += w * x; sz += w * z; sxx += w * x * x; sxz += w * x * z;
        }
        const double det = sw * sxx - sx * sx;
        if (!(std::isfinite(det) && det > 1.0e-6)) { b0 = zm - b1 * xm; return false; }
        b0 = (sxx * sz - sx * sxz) / det; b1 = (sw * sxz - sx * sz) / det;
    }
    return std::isfinite(b0) && std::isfinite(b1);
}
bool AppendD9BeadRecord(const std::filesystem::path& data_dir, const PostWeldBeadProposal& prop) {
    if (data_dir.empty()) return true;
    std::error_code ec; std::filesystem::create_directories(data_dir, ec);
    if (ec || !std::filesystem::is_directory(data_dir, ec)) return false;
    std::ofstream out(data_dir / "ai_predictions.jsonl", std::ios::binary | std::ios::app);
    if (!out.is_open()) return false;
    out << nlohmann::json{{"schema_version", contracts::kAiPredictionSchema}, {"ts_ns", prop.ts_ns}, {"model", prop.model_id},
        {"model_version", prop.model_version}, {"model_sha256", prop.model_sha256}, {"rollout_lane", prop.rollout_lane},
        {"proposal_id", prop.proposal_id}, {"workpiece_frame_id", prop.workpiece_frame_id}, {"scene_revision", prop.scene_revision},
        {"confidence", prop.confidence}, {"rms_residual_mm", prop.max_undercut_mm}, {"inference_ms", prop.inference_ms},
        {"seam_candidates", nlohmann::json::array({{{"seam_id", prop.seam_id}, {"polyline_mm", prop.spline_knots_wp_mm},
            {"confidence", prop.confidence}, {"quality_class", ToString(prop.quality_class)}, {"rework_permitted", prop.rework_permitted}}})}}
        .dump(-1, ' ', false, nlohmann::json::error_handler_t::replace) << '\n';
    out.flush(); return out.good();
}
}  // namespace
const char* ToString(BeadQualityClass cls) noexcept {
    static const char* const k[] = {"PASS_QUALITY", "REWORK_CAP_PROPOSAL", "REJECT_DEFECT"};
    return static_cast<unsigned>(cls) < 3u ? k[static_cast<unsigned>(cls)] : "REJECT_DEFECT";
}
std::vector<BeadProfileStation> BuildSyntheticPostWeldBeadScan(
    const std::array<double, 16>& T_base_workpiece, const std::array<double, 16>& T_flange_sensor,
    const std::string& preset, std::size_t station_count, double seam_length_mm,
    double spatter_outlier_ratio, double noise_sigma_mm, uint64_t seed) {
    std::array<double, 16> inv_bw{}, inv_fs{}; double err_bw = 0.0, err_fs = 0.0;
    const bool ok_preset = (preset == "iso5817_pass" || preset == "underfill_rework" ||
                            preset == "undercut_reject" || preset == "cold_lap_reject");
    if (!ok_preset || station_count < kMinBeadStations || station_count > kMaxBeadStations ||
        !std::isfinite(seam_length_mm) || seam_length_mm < 10.0 || seam_length_mm > 5000.0 ||
        !std::isfinite(spatter_outlier_ratio) || spatter_outlier_ratio < 0.0 || spatter_outlier_ratio > 0.45 ||
        !std::isfinite(noise_sigma_mm) || noise_sigma_mm < 0.0 || noise_sigma_mm > 50.0 ||
        !scene_graph::VerifyRigidTransformSE3(T_base_workpiece, inv_bw, err_bw) ||
        !scene_graph::VerifyRigidTransformSE3(T_flange_sensor, inv_fs, err_fs)) return {};
    std::mt19937_64 rng(seed);
    std::normal_distribution<double> nz(0.0, noise_sigma_mm > 0.0 ? noise_sigma_mm : 1.0e-12);
    constexpr int kHalfPts = 50, kNumPts = 2 * kHalfPts + 1;
    std::vector<BeadProfileStation> out(station_count);
    for (std::size_t k = 0; k < station_count; ++k) {
        const double u = static_cast<double>(k) / static_cast<double>(station_count - 1u), s_mm = u * seam_length_mm;
        const double lat = std::min(6.0, 0.05 * seam_length_mm), ang = std::atan2(lat * kPi * std::cos(kPi * u), seam_length_mm), ca = std::cos(ang), sa = std::sin(ang);
        const std::array<double, 3> p_wp{20.0 + s_mm, lat * std::sin(kPi * u), 0.0};
        const std::array<double, 16> t_wp_s{sa, ca, 0.0, p_wp[0], -ca, sa, 0.0, p_wp[1], 0.0, 0.0, 1.0, p_wp[2], 0.0, 0.0, 0.0, 1.0};
        out[k].ts_ns = 1000000000ULL + static_cast<uint64_t>(k) * 20000000ULL;
        out[k].T_base_flange = scene_graph::MultiplySE3(scene_graph::MultiplySE3(T_base_workpiece, t_wp_s), inv_fs);
        out[k].points_xz_mm.resize(kNumPts);
        const bool in_rework = (preset == "underfill_rework") && (k >= 1u && k + 1u < station_count);
        const double hw = (preset == "cold_lap_reject") ? 4.18 : 4.2;
        for (int i = -kHalfPts; i <= kHalfPts; ++i) {
            double x = 0.28 * static_cast<double>(i);
            const double ax = std::fabs(x);
            double z = 0.02 * x;
            if (in_rework) {
                if (ax <= hw) z += -0.95 * (1.0 - (x * x) / (hw * hw));
            } else if (preset == "cold_lap_reject") {
                if (ax <= hw) { if (hw - ax < 0.30) x = (x < 0.0) ? -4.12 : 4.12; z += 2.95; }
            } else {
                if (ax <= hw) z += 1.60 * (1.0 - (x * x) / (hw * hw));
                if (preset == "undercut_reject" && x >= -hw - 1.3 && x <= -hw + 0.15) {
                    const double d = (x + hw + 0.48) / 0.42;
                    z -= 0.88 * std::exp(-d * d);
                }
            }
            if (noise_sigma_mm > 0.0) z += nz(rng);
            out[k].points_xz_mm[static_cast<std::size_t>(i + kHalfPts)] = {x, z};
        }
        const std::size_t n_sp = static_cast<std::size_t>(std::llround(spatter_outlier_ratio * kNumPts));
        if (n_sp > 0u) {
            std::vector<std::size_t> idxs;
            if (n_sp <= kNumPts / 3u) {
                const double stride = static_cast<double>(kNumPts - 4) / static_cast<double>(n_sp);
                for (std::size_t m = 0; m < n_sp; ++m) {
                    const std::size_t idx = std::clamp<std::size_t>(2u + static_cast<std::size_t>(std::floor((static_cast<double>(m) + 0.5) * stride)), 2u, kNumPts - 3u);
                    if (preset == "cold_lap_reject" && std::fabs(out[k].points_xz_mm[idx][0]) >= hw - 0.8 && std::fabs(out[k].points_xz_mm[idx][0]) <= hw + 0.8) continue;
                    idxs.push_back(idx);
                }
            } else {
                for (std::size_t m = 0; m < kNumPts; ++m) idxs.push_back(m);
                std::shuffle(idxs.begin(), idxs.end(), rng); idxs.resize(std::min<std::size_t>(n_sp, kNumPts));
            }
            for (std::size_t s = 0; s < idxs.size(); ++s) out[k].points_xz_mm[idxs[s]][1] += ((s % 4u) == 0u) ? -5.2 : (5.5 + 0.6 * static_cast<double>(s % 5u));
        }
    }
    return out;
}
contracts::PerceptionStatus InspectPostWeldBead(
    const std::vector<BeadProfileStation>& stations, const std::array<double, 16>& T_base_workpiece,
    const PostWeldBeadConfig& cfg, PostWeldBeadProposal& io_proposal) {
    const auto t0 = std::chrono::steady_clock::now();
    if (stations.size() < kMinBeadStations || stations.size() > kMaxBeadStations ||
        !std::isfinite(cfg.min_bead_width_mm) || !std::isfinite(cfg.max_bead_width_mm) ||
        !std::isfinite(cfg.min_reinforcement_mm) || !std::isfinite(cfg.max_reinforcement_mm) ||
        !std::isfinite(cfg.max_undercut_mm) || !std::isfinite(cfg.min_toe_angle_deg) ||
        !std::isfinite(cfg.max_pass_concavity_mm) || !std::isfinite(cfg.max_rework_concavity_mm) ||
        !std::isfinite(cfg.max_hi_lo_mm) || !std::isfinite(cfg.max_spatter_outlier_ratio) ||
        !std::isfinite(cfg.target_cap_reinforcement_mm) ||
        cfg.min_bead_width_mm < 1.0 || cfg.max_bead_width_mm <= cfg.min_bead_width_mm || cfg.max_bead_width_mm > 100.0 ||
        cfg.min_reinforcement_mm < 0.0 || cfg.max_reinforcement_mm <= cfg.min_reinforcement_mm || cfg.max_reinforcement_mm > 25.0 ||
        cfg.max_undercut_mm <= 0.0 || cfg.max_undercut_mm > 10.0 || cfg.min_toe_angle_deg < 80.0 || cfg.min_toe_angle_deg > 175.0 ||
        cfg.max_pass_concavity_mm < 0.0 || cfg.max_rework_concavity_mm <= cfg.max_pass_concavity_mm || cfg.max_rework_concavity_mm > 15.0 ||
        cfg.max_hi_lo_mm <= 0.0 || cfg.max_hi_lo_mm > 25.0 || cfg.max_spatter_outlier_ratio <= 0.0 || cfg.max_spatter_outlier_ratio > 0.50 ||
        cfg.target_cap_reinforcement_mm <= 0.0 || cfg.target_cap_reinforcement_mm > cfg.max_reinforcement_mm)
        return contracts::PerceptionStatus::INVALID_ARGUMENT;
    std::array<double, 16> t_wp_base{}, inv_fs{}; double err_bw = 0.0, err_fs = 0.0;
    if (!scene_graph::VerifyRigidTransformSE3(T_base_workpiece, t_wp_base, err_bw) ||
        !scene_graph::VerifyRigidTransformSE3(cfg.T_flange_sensor, inv_fs, err_fs))
        return contracts::PerceptionStatus::INVALID_TRANSFORM;
    PostWeldBeadProposal cand = io_proposal;
    cand.review_status = "proposal"; cand.defect_reason = "NONE"; cand.T_base_workpiece = T_base_workpiece;
    cand.stations.assign(stations.size(), BeadStationMetrics{});
    cand.rework_knots_wp_mm.clear(); cand.rework_knots_base_mm.clear();
    double width_sum = 0.0, min_reinf = 1.0e9, max_reinf = 0.0, max_uc = 0.0, max_conc = 0.0, min_toe = 180.0, max_sp_ratio = 0.0;
    bool any_reject = false, any_rework = false;
    std::string first_reject_reason = "NONE", first_rework_reason = "NONE";
    for (std::size_t k = 0; k < stations.size(); ++k) {
        const auto& st = stations[k];
        std::array<double, 16> inv_bf{}; double err_bf = 0.0;
        if (!scene_graph::VerifyRigidTransformSE3(st.T_base_flange, inv_bf, err_bf)) return contracts::PerceptionStatus::INVALID_TRANSFORM;
        if (st.points_xz_mm.size() < 33u || st.points_xz_mm.size() > 4096u) return contracts::PerceptionStatus::INVALID_ARGUMENT;
        std::vector<std::array<double, 2>> pts = st.points_xz_mm;
        for (const auto& p : pts) if (!std::isfinite(p[0]) || !std::isfinite(p[1]) || std::fabs(p[0]) > 500.0 || std::fabs(p[1]) > 500.0) return contracts::PerceptionStatus::INVALID_ARGUMENT;
        std::sort(pts.begin(), pts.end(), [](const auto& a, const auto& b) { return a[0] < b[0]; });
        const std::size_t n_pts = pts.size(), wing_n = std::max<std::size_t>(6u, n_pts / 4u);
        if ((pts.back()[0] - pts.front()[0]) < cfg.min_bead_width_mm + 6.0) return contracts::PerceptionStatus::INVALID_ARGUMENT;
        double b0_l = 0.0, b1_l = 0.0, b0_r = 0.0, b1_r = 0.0;
        if (!FitHuberWing(pts, 0u, wing_n, b0_l, b1_l) || !FitHuberWing(pts, n_pts - wing_n, n_pts, b0_r, b1_r))
            return contracts::PerceptionStatus::INSUFFICIENT_INLIERS;
        const double xl = pts[wing_n / 2u][0], xr = pts[n_pts - 1u - wing_n / 2u][0];
        const double c1 = 0.5 * (b1_l + b1_r), z0_l = (b0_l + b1_l * xl) - c1 * xl, z0_r = (b0_r + b1_r * xr) - c1 * xr;
        const double hilo = std::fabs(z0_r - z0_l);
        if (hilo > cfg.max_hi_lo_mm) return contracts::PerceptionStatus::OUTLIER_DOMINATED;
        std::size_t wing_inliers = 0;
        for (std::size_t i = 0; i < n_pts; ++i) {
            if (i < wing_n && std::fabs(pts[i][1] - (z0_l + c1 * pts[i][0])) <= 0.85) ++wing_inliers;
            else if (i + wing_n >= n_pts && std::fabs(pts[i][1] - (z0_r + c1 * pts[i][0])) <= 0.85) ++wing_inliers;
        }
        if (wing_inliers * 100u < 2u * wing_n * 52u) return contracts::PerceptionStatus::OUTLIER_DOMINATED;
        std::vector<bool> outlier(n_pts, false); std::vector<double> z_clean(n_pts, 0.0); uint32_t spatter_cnt = 0;
        for (std::size_t i = 0; i < n_pts; ++i) {
            const std::size_t lo = (i >= 4u) ? (i - 4u) : 0u, hi = std::min(n_pts - 1u, i + 4u);
            std::vector<double> win, dev;
            for (std::size_t j = lo; j <= hi; ++j) win.push_back(pts[j][1] - c1 * pts[j][0]);
            const double med = MedianVal(win);
            for (double v : win) dev.push_back(std::fabs(v - med));
            const double mad = 1.4826 * MedianVal(std::move(dev)), dt_raw = pts[i][1] - c1 * pts[i][0];
            const bool wing_spike = (i + 4u < wing_n && std::fabs(pts[i][1] - (z0_l + c1 * pts[i][0])) > 1.20) ||
                                    (i > n_pts - wing_n + 3u && std::fabs(pts[i][1] - (z0_r + c1 * pts[i][0])) > 1.20);
            const double d_prev = (i > 0u) ? (dt_raw - (pts[i - 1u][1] - c1 * pts[i - 1u][0])) : 0.0;
            const double d_next = (i + 1u < n_pts) ? (dt_raw - (pts[i + 1u][1] - c1 * pts[i + 1u][0])) : 0.0;
            const bool comb_spike = (d_prev * d_next > 0.0) && (std::min(std::fabs(d_prev), std::fabs(d_next)) > 1.50);
            if (std::fabs(dt_raw - med) > std::max(1.10, 3.8 * mad) || wing_spike || comb_spike) { outlier[i] = true; ++spatter_cnt; }
            z_clean[i] = pts[i][1];
        }
        const double sp_ratio = static_cast<double>(spatter_cnt) / static_cast<double>(n_pts);
        if (sp_ratio > cfg.max_spatter_outlier_ratio) return contracts::PerceptionStatus::OUTLIER_DOMINATED;
        for (std::size_t i = 0; i < n_pts; ++i) {
            if (!outlier[i]) continue;
            std::size_t L = i, R = i;
            while (L > 0u && outlier[L]) --L;
            while (R + 1u < n_pts && outlier[R]) ++R;
            if (!outlier[L] && !outlier[R] && R > L) {
                const double a = std::clamp((pts[i][0] - pts[L][0]) / std::max(1.0e-9, pts[R][0] - pts[L][0]), 0.0, 1.0);
                z_clean[i] = pts[L][1] + a * (pts[R][1] - pts[L][1]);
            } else if (!outlier[L]) z_clean[i] = pts[L][1];
            else if (!outlier[R]) z_clean[i] = pts[R][1];
            else return contracts::PerceptionStatus::OUTLIER_DOMINATED;
        }
        std::vector<double> hl(n_pts, 0.0), hr(n_pts, 0.0);
        for (std::size_t i = 0; i < n_pts; ++i) {
            hl[i] = z_clean[i] - (z0_l + c1 * pts[i][0]);
            hr[i] = z_clean[i] - (z0_r + c1 * pts[i][0]);
        }
        const std::size_t c_lo = wing_n / 2u, c_hi = n_pts - 1u - c_lo;
        std::size_t p_first = n_pts, p_last = n_pts, t_first = n_pts, t_last = n_pts;
        for (std::size_t i = c_lo; i <= c_hi; ++i) {
            if (hl[i] >= 0.25 && p_first == n_pts) p_first = i;
            if (hr[i] >= 0.25) p_last = i;
            if (i <= n_pts / 2u && hl[i] <= -0.18 && t_first == n_pts) t_first = i;
            if (i >= n_pts / 2u && hr[i] <= -0.18) t_last = i;
        }
        std::size_t i_l = 0u, i_r = 0u;
        double toe_l_deg = 165.0, toe_r_deg = 165.0, uc_l = 0.0, uc_r = 0.0;
        const bool has_crown = (p_first != n_pts && p_last != n_pts && p_last >= p_first);
        if (has_crown) {
            i_l = p_first; i_r = p_last;
            while (i_l > 2u && hl[i_l - 1u] > 0.10) --i_l;
            while (i_r + 3u < n_pts && hr[i_r + 1u] > 0.10) ++i_r;
            if (i_l > 0u && hl[i_l - 1u] <= 0.10) --i_l;
            if (i_r + 1u < n_pts && hr[i_r + 1u] <= 0.10) ++i_r;
            std::size_t pk_l = p_first, pk_r = p_last;
            for (std::size_t i = i_l; i <= (i_l + i_r) / 2u; ++i) if (hl[i] > hl[pk_l]) pk_l = i;
            for (std::size_t i = (i_l + i_r) / 2u; i <= i_r; ++i) if (hr[i] > hr[pk_r]) pk_r = i;
            const double th_l = std::min(0.65 * std::max(0.0, hl[pk_l]), 1.50), th_r = std::min(0.65 * std::max(0.0, hr[pk_r]), 1.50);
            std::size_t fl_l = i_l, fl_r = i_r;
            while (fl_l < pk_l && hl[fl_l] < th_l) ++fl_l;
            while (fl_r > pk_r && hr[fl_r] < th_r) --fl_r;
            toe_l_deg = 180.0 - std::atan2(std::max(0.0, hl[fl_l] - std::max(0.0, hl[i_l])), std::max(1.0e-3, pts[fl_l][0] - pts[i_l][0])) * kRadToDeg;
            toe_r_deg = 180.0 - std::atan2(std::max(0.0, hr[fl_r] - std::max(0.0, hr[i_r])), std::max(1.0e-3, pts[i_r][0] - pts[fl_r][0])) * kRadToDeg;
            for (std::size_t i = 0; i < n_pts; ++i) {
                if (pts[i][0] >= pts[i_l][0] - 2.4 && pts[i][0] <= pts[i_l][0] + 0.35) uc_l = std::max(uc_l, std::max(0.0, -hl[i]));
                if (pts[i][0] >= pts[i_r][0] - 0.35 && pts[i][0] <= pts[i_r][0] + 2.4) uc_r = std::max(uc_r, std::max(0.0, -hr[i]));
            }
        } else if (t_first != n_pts || t_last != n_pts) {
            i_l = (t_first != n_pts) ? t_first : t_last;
            i_r = (t_last != n_pts) ? t_last : t_first;
            while (i_l > 2u && hl[i_l - 1u] < -0.10) --i_l;
            while (i_r + 3u < n_pts && hr[i_r + 1u] < -0.10) ++i_r;
            for (std::size_t i = 0; i < n_pts; ++i) {
                if (pts[i][0] >= pts[i_l][0] - 2.4 && pts[i][0] <= pts[i_l][0] - 0.35) uc_l = std::max(uc_l, std::max(0.0, -hl[i]));
                if (pts[i][0] >= pts[i_r][0] + 0.35 && pts[i][0] <= pts[i_r][0] + 2.4) uc_r = std::max(uc_r, std::max(0.0, -hr[i]));
            }
        } else return contracts::PerceptionStatus::INSUFFICIENT_INLIERS;
        const double width = pts[i_r][0] - pts[i_l][0];
        if (i_r <= i_l + 3u || width < cfg.min_bead_width_mm || width > cfg.max_bead_width_mm) return contracts::PerceptionStatus::INSUFFICIENT_INLIERS;
        const double z_tl = z0_l + c1 * pts[i_l][0], z_tr = z0_r + c1 * pts[i_r][0];
        double reinf = 0.0, concav = 0.0;
        const std::size_t in_l = i_l + (i_r - i_l) / 5u, in_r = i_r - (i_r - i_l) / 5u;
        for (std::size_t i = i_l; i <= i_r; ++i) {
            const double z_ch = z_tl + ((pts[i][0] - pts[i_l][0]) / width) * (z_tr - z_tl);
            const double hb = z_clean[i] - z_ch;
            reinf = std::max(reinf, std::max(0.0, hb));
            if (i >= in_l && i <= in_r) concav = std::max(concav, std::max(0.0, -hb));
        }
        const double x_ctr = 0.5 * (pts[i_l][0] + pts[i_r][0]), z_ctr = 0.5 * (z_tl + z_tr);
        const auto t_base_s = scene_graph::MultiplySE3(st.T_base_flange, cfg.T_flange_sensor), t_wp_s = scene_graph::MultiplySE3(t_wp_base, t_base_s);
        auto& m = cand.stations[k];
        m.bead_width_mm = width; m.reinforcement_height_mm = reinf; m.concavity_mm = concav;
        m.undercut_left_mm = uc_l; m.undercut_right_mm = uc_r;
        m.toe_angle_left_deg = toe_l_deg; m.toe_angle_right_deg = toe_r_deg; m.hi_lo_mismatch_mm = hilo;
        m.spatter_outlier_count = spatter_cnt; m.spatter_outlier_ratio = sp_ratio;
        m.center_wp_mm = scene_graph::TransformPointSE3(t_wp_s, {x_ctr, 0.0, z_ctr});
        m.center_base_mm = scene_graph::TransformPointSE3(t_base_s, {x_ctr, 0.0, z_ctr});
        m.surface_normal_wp = Normalize3({t_wp_s[2], t_wp_s[6], t_wp_s[10]}, {0.0, 0.0, 1.0});
        const double st_uc = std::max(uc_l, uc_r), st_toe = std::min(toe_l_deg, toe_r_deg);
        if (st_uc > cfg.max_undercut_mm || reinf > cfg.max_reinforcement_mm || st_toe < cfg.min_toe_angle_deg || concav > cfg.max_rework_concavity_mm) {
            m.station_class = BeadQualityClass::REJECT_DEFECT; any_reject = true;
            if (first_reject_reason == "NONE")
                first_reject_reason = (st_uc > cfg.max_undercut_mm) ? "ISO5817_UNDERCUT_EXCEEDED"
                                    : ((st_toe < cfg.min_toe_angle_deg) ? "ISO5817_TOE_ANGLE_COLD_LAP"
                                    : ((reinf > cfg.max_reinforcement_mm) ? "ISO5817_EXCESS_REINFORCEMENT" : "ISO5817_EXCESS_UNDERFILL"));
        } else if (concav > cfg.max_pass_concavity_mm || reinf < cfg.min_reinforcement_mm) {
            m.station_class = BeadQualityClass::REWORK_CAP_PROPOSAL; any_rework = true;
            if (first_rework_reason == "NONE") first_rework_reason = "ISO5817_UNDERFILL_REWORKABLE";
        } else m.station_class = BeadQualityClass::PASS_QUALITY;
        width_sum += width; min_reinf = std::min(min_reinf, reinf); max_reinf = std::max(max_reinf, reinf);
        max_uc = std::max(max_uc, st_uc); max_conc = std::max(max_conc, concav);
        min_toe = std::min(min_toe, st_toe); max_sp_ratio = std::max(max_sp_ratio, sp_ratio);
    }
    const std::size_t n_st = cand.stations.size();
    cand.spline_knots_wp_mm.resize(n_st); cand.spline_knots_base_mm.resize(n_st);
    std::vector<std::array<double, 3>> chords(n_st - 1u); std::vector<double> ds_v(n_st - 1u, 0.0); double cum_s = 0.0;
    for (std::size_t k = 0; k < n_st; ++k) {
        cand.spline_knots_wp_mm[k] = cand.stations[k].center_wp_mm;
        cand.spline_knots_base_mm[k] = scene_graph::TransformPointSE3(T_base_workpiece, cand.spline_knots_wp_mm[k]);
        if (k > 0u) {
            const auto& p0 = cand.spline_knots_wp_mm[k - 1u]; const auto& p1 = cand.spline_knots_wp_mm[k];
            chords[k - 1u] = {p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]};
            ds_v[k - 1u] = std::hypot(chords[k - 1u][0], std::hypot(chords[k - 1u][1], chords[k - 1u][2]));
            if (!(ds_v[k - 1u] >= 1.0)) return contracts::PerceptionStatus::INVALID_ARGUMENT;
            if (k > 1u && (chords[k - 2u][0] * chords[k - 1u][0] + chords[k - 2u][1] * chords[k - 1u][1] + chords[k - 2u][2] * chords[k - 1u][2]) < 0.0)
                return contracts::PerceptionStatus::INVALID_ARGUMENT;
            cum_s += ds_v[k - 1u];
        }
        cand.stations[k].arc_s_mm = cum_s;
    }
    if (!(cum_s >= 4.5)) return contracts::PerceptionStatus::INVALID_ARGUMENT;
    for (std::size_t k = 0; k < n_st; ++k) {
        std::array<double, 3> rt = (k == 0u) ? chords[0] : ((k + 1u == n_st) ? chords[n_st - 2u] : std::array<double, 3>{});
        if (k > 0u && k + 1u < n_st) {
            const double d0 = ds_v[k - 1u], d1 = ds_v[k], w0 = d1 / (d0 * (d0 + d1)), w1 = d0 / (d1 * (d0 + d1));
            rt = {w0 * chords[k - 1u][0] + w1 * chords[k][0], w0 * chords[k - 1u][1] + w1 * chords[k][1], w0 * chords[k - 1u][2] + w1 * chords[k][2]};
        }
        const auto tan = Normalize3(rt, {1.0, 0.0, 0.0}); const auto& n0 = cand.stations[k].surface_normal_wp;
        const double ndt = n0[0] * tan[0] + n0[1] * tan[1] + n0[2] * tan[2];
        if (std::fabs(ndt) > 0.85) return contracts::PerceptionStatus::INVALID_TRANSFORM;
        cand.stations[k].surface_normal_wp = Normalize3({n0[0] - ndt * tan[0], n0[1] - ndt * tan[1], n0[2] - ndt * tan[2]}, {0.0, 0.0, 1.0});
    }
    cand.total_arc_length_mm = cum_s; cand.mean_bead_width_mm = width_sum / static_cast<double>(n_st);
    cand.min_reinforcement_mm = (min_reinf < 1.0e8) ? min_reinf : 0.0; cand.max_reinforcement_mm = max_reinf;
    cand.max_undercut_mm = max_uc; cand.max_concavity_mm = max_conc; cand.min_toe_angle_deg = min_toe; cand.max_spatter_outlier_ratio = max_sp_ratio;
    cand.rework_permitted = false; cand.trim_clamped = false; cand.rework_start_s_mm = 0.0; cand.rework_end_s_mm = 0.0;
    cand.rework_travel_trim_ratio = 0.0; cand.rework_wire_trim_ratio = 0.0;
    if (any_reject) {
        cand.quality_class = BeadQualityClass::REJECT_DEFECT; cand.defect_reason = first_reject_reason;
    } else if (any_rework) {
        cand.quality_class = BeadQualityClass::REWORK_CAP_PROPOSAL; cand.defect_reason = first_rework_reason; cand.rework_permitted = true;
        std::size_t first_rw = n_st, last_rw = 0u;
        for (std::size_t k = 0; k < n_st; ++k) if (cand.stations[k].station_class == BeadQualityClass::REWORK_CAP_PROPOSAL) { first_rw = std::min(first_rw, k); last_rw = std::max(last_rw, k); }
        const std::size_t s0 = (first_rw > 0u) ? (first_rw - 1u) : 0u, s1 = std::min(n_st - 1u, last_rw + 1u);
        const double min_span = std::min(cum_s, 4.5);
        double rw_s = cand.stations[s0].arc_s_mm, rw_e = cand.stations[s1].arc_s_mm;
        if (rw_e - rw_s < min_span) { rw_e = std::min(cum_s, rw_s + min_span); rw_s = std::max(0.0, rw_e - min_span); }
        cand.rework_start_s_mm = rw_s; cand.rework_end_s_mm = rw_e;
        if (s1 - s0 + 1u >= 4u && (cand.stations[s1].arc_s_mm - cand.stations[s0].arc_s_mm) >= min_span) {
            for (std::size_t k = s0; k <= s1; ++k) { cand.rework_knots_wp_mm.push_back(cand.spline_knots_wp_mm[k]); cand.rework_knots_base_mm.push_back(cand.spline_knots_base_mm[k]); }
        } else {
            for (int j = 0; j < 4; ++j) {
                const double s_q = rw_s + (static_cast<double>(j) / 3.0) * (rw_e - rw_s);
                std::size_t seg = 0u;
                while (seg + 2u < n_st && cand.stations[seg + 1u].arc_s_mm < s_q) ++seg;
                const double t = std::clamp((s_q - cand.stations[seg].arc_s_mm) / std::max(1.0e-6, cand.stations[seg + 1u].arc_s_mm - cand.stations[seg].arc_s_mm), 0.0, 1.0);
                const auto& a = cand.spline_knots_wp_mm[seg]; const auto& b = cand.spline_knots_wp_mm[seg + 1u];
                const std::array<double, 3> pw{a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]), a[2] + t * (b[2] - a[2])};
                cand.rework_knots_wp_mm.push_back(pw); cand.rework_knots_base_mm.push_back(scene_graph::TransformPointSE3(T_base_workpiece, pw));
            }
        }
        const double deficit_mm = max_conc + std::max(0.0, cfg.target_cap_reinforcement_mm - cand.min_reinforcement_mm);
        const double raw_wire = 0.45 * (deficit_mm / std::max(0.25, cfg.target_cap_reinforcement_mm));
        const double raw_trav = -0.35 * (deficit_mm / std::max(0.25, cfg.target_cap_reinforcement_mm));
        cand.trim_clamped = (std::fabs(raw_wire) > kMaxBeadReworkTrimRatio) || (std::fabs(raw_trav) > kMaxBeadReworkTrimRatio);
        cand.rework_wire_trim_ratio = std::clamp(raw_wire, -kMaxBeadReworkTrimRatio, kMaxBeadReworkTrimRatio);
        cand.rework_travel_trim_ratio = std::clamp(raw_trav, -kMaxBeadReworkTrimRatio, kMaxBeadReworkTrimRatio);
    } else {
        cand.quality_class = BeadQualityClass::PASS_QUALITY; cand.defect_reason = "NONE";
    }
    cand.confidence = std::clamp(0.97 - 0.15 * max_sp_ratio, 0.60, 0.99);
    cand.inference_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    io_proposal = std::move(cand);
    return contracts::PerceptionStatus::OK;
}
std::string HandleInspectWeldBeadIpc(
    const std::string& req_payload_json, const std::string& cid, int64_t ts_ms, uint64_t now_ns,
    const std::filesystem::path& data_dir, const std::array<double, 16>& T_flange_sensor,
    const std::string& sensor_calib_id, const policy::ModelRegistry& registry, bool freeze_world_ts,
    scene_graph::WorldSnapshot& io_world, uint64_t& io_proposal_seq, bool& out_log_ok) {
    out_log_ok = true;
    auto err = [&](const char* code, const std::string& det) { return MakeIpcReply("ERROR", cid, ts_ms, {{"ok", false}, {"error_code", code}, {"detail", det}}); };
    try {
        if (req_payload_json.empty() || req_payload_json.size() > 262144u || !contracts::IsValidUtf8NoNul(req_payload_json) ||
            now_ns == 0ULL || now_ns > 0x7FFFFFFFFFFFFFFFULL) return err("INVALID_PAYLOAD", "bad_bead_envelope");
        const auto pl = nlohmann::json::parse(req_payload_json, nullptr, false);
        if (pl.is_discarded() || !pl.is_object()) return err("INVALID_PAYLOAD", "bad_bead_payload");
        std::string wp_frame, preset, seam_id; bool keep_ts = false, use_canary = false;
        PostWeldBeadConfig cfg{}; cfg.T_flange_sensor = T_flange_sensor;
        double st_cnt = 7.0, slen = 120.0, sp_rat = 0.20, nsig = 0.03;
        if (!OptStr(pl, "workpiece_frame_id", "workpiece", wp_frame) || !OptStr(pl, "seam_id", "weld_seam_01", seam_id) ||
            !OptBool(pl, "preserve_world_ts", false, keep_ts) || !OptBool(pl, "use_canary", false, use_canary) ||
            !OptNum(pl, "min_reinforcement_mm", cfg.min_reinforcement_mm, cfg.min_reinforcement_mm) ||
            !OptNum(pl, "max_reinforcement_mm", cfg.max_reinforcement_mm, cfg.max_reinforcement_mm) ||
            !OptNum(pl, "max_undercut_mm", cfg.max_undercut_mm, cfg.max_undercut_mm) ||
            !OptNum(pl, "min_toe_angle_deg", cfg.min_toe_angle_deg, cfg.min_toe_angle_deg) ||
            !OptNum(pl, "max_pass_concavity_mm", cfg.max_pass_concavity_mm, cfg.max_pass_concavity_mm) ||
            !OptNum(pl, "max_rework_concavity_mm", cfg.max_rework_concavity_mm, cfg.max_rework_concavity_mm) ||
            !OptNum(pl, "max_hi_lo_mm", cfg.max_hi_lo_mm, cfg.max_hi_lo_mm) || !contracts::IsSafePerceptionId(seam_id))
            return err("INVALID_PAYLOAD", "invalid_bead_args");
        cfg.target_cap_reinforcement_mm = std::min(cfg.target_cap_reinforcement_mm, cfg.max_reinforcement_mm);
        if (!OptNum(pl, "target_cap_reinforcement_mm", cfg.target_cap_reinforcement_mm, cfg.target_cap_reinforcement_mm))
            return err("INVALID_PAYLOAD", "invalid_target_cap_reinforcement");
        if (!contracts::IsSafePerceptionId(wp_frame) || wp_frame == "base") return err("INVALID_FRAME_GRAPH", "invalid_workpiece_frame_id");
        if (use_canary && !registry.HasCanary()) return err("NOT_FOUND", "no_canary_model_registered");
        const auto& card = use_canary ? registry.CanaryModel() : registry.ActiveModel();
        std::array<double, 16> t_base_wp{};
        if (!io_world.ResolveTransformFromBase(wp_frame, t_base_wp)) return err("INVALID_FRAME_GRAPH", "workpiece_frame_not_in_world_snapshot");
        std::vector<BeadProfileStation> stations;
        if (pl.contains("stations")) {
            if (!pl["stations"].is_array() || pl["stations"].size() < kMinBeadStations || pl["stations"].size() > kMaxBeadStations)
                return err("INVALID_PAYLOAD", "invalid_stations_array");
            for (const auto& sj : pl["stations"]) {
                if (!sj.is_object() || !sj.contains("T_base_flange") || !sj["T_base_flange"].is_array() || sj["T_base_flange"].size() != 16u ||
                    !sj.contains("points_xz_mm") || !sj["points_xz_mm"].is_array() || sj["points_xz_mm"].size() < 33u || sj["points_xz_mm"].size() > 4096u)
                    return err("INVALID_PAYLOAD", "bad_station_entry");
                BeadProfileStation st{}; st.ts_ns = now_ns; st.points_xz_mm.reserve(sj["points_xz_mm"].size());
                for (std::size_t m = 0; m < 16u; ++m) {
                    if (!sj["T_base_flange"][m].is_number() || !std::isfinite(sj["T_base_flange"][m].get<double>())) return err("INVALID_PAYLOAD", "bad_station_tf");
                    st.T_base_flange[m] = sj["T_base_flange"][m].get<double>();
                }
                for (const auto& pt : sj["points_xz_mm"]) {
                    if (!pt.is_array() || pt.size() != 2u || !pt[0].is_number() || !pt[1].is_number() || !std::isfinite(pt[0].get<double>()) || !std::isfinite(pt[1].get<double>()))
                        return err("INVALID_PAYLOAD", "bad_station_pt");
                    st.points_xz_mm.push_back({pt[0].get<double>(), pt[1].get<double>()});
                }
                stations.push_back(std::move(st));
            }
        } else {
            if (!OptStr(pl, "bead_preset", "iso5817_pass", preset) ||
                (preset != "iso5817_pass" && preset != "underfill_rework" && preset != "undercut_reject" && preset != "cold_lap_reject") ||
                !OptNum(pl, "station_count", 7.0, st_cnt) || !OptNum(pl, "seam_length_mm", 120.0, slen) ||
                !OptNum(pl, "spatter_outlier_ratio", 0.20, sp_rat) || !OptNum(pl, "noise_sigma_mm", 0.03, nsig) ||
                st_cnt < 3.0 || st_cnt > 32.0 || std::floor(st_cnt) != st_cnt)
                return err("INVALID_PAYLOAD", "invalid_bead_preset_args");
            stations = BuildSyntheticPostWeldBeadScan(t_base_wp, T_flange_sensor, preset, static_cast<std::size_t>(st_cnt), slen, sp_rat, nsig, 0xB19030ULL + io_proposal_seq);
            if (stations.empty()) return err("INVALID_PAYLOAD", "invalid_bead_scan_generation");
        }
        PostWeldBeadProposal prop{};
        prop.proposal_id = "beadqa_" + std::to_string(io_proposal_seq + 1ULL); prop.seam_id = seam_id; prop.workpiece_frame_id = wp_frame;
        prop.ts_ns = now_ns; prop.scene_revision = io_world.SceneRevision();
        prop.model_id = use_canary ? card.model_id : "postweld_bead_inspector_v1";
        prop.model_version = card.model_version; prop.model_sha256 = card.manifest_sha256;
        prop.rollout_lane = use_canary ? "canary" : "active"; prop.sensor_calibration_id = sensor_calib_id;
        const auto st = InspectPostWeldBead(stations, t_base_wp, cfg, prop);
        if (st != contracts::PerceptionStatus::OK) return err(contracts::ToString(st), "postweld_bead_inspect_failed");
        if (!AppendD9BeadRecord(data_dir, prop)) { out_log_ok = false; return err("LOG_ERROR", "d9_log_write_failed"); }
        ++io_proposal_seq;
        if (!keep_ts && !freeze_world_ts)
            (void)scene_graph::WorldSnapshot::BuildValidated(now_ns, io_world.SceneRevision(), io_world.Producer(), io_world.Frames(), io_world.Obstacles(), io_world);
        nlohmann::json st_arr = nlohmann::json::array();
        for (const auto& s : prop.stations) st_arr.push_back({{"arc_s_mm", s.arc_s_mm}, {"bead_width_mm", s.bead_width_mm},
            {"reinforcement_height_mm", s.reinforcement_height_mm}, {"concavity_mm", s.concavity_mm},
            {"undercut_left_mm", s.undercut_left_mm}, {"undercut_right_mm", s.undercut_right_mm},
            {"toe_angle_left_deg", s.toe_angle_left_deg},
            {"toe_angle_right_deg", s.toe_angle_right_deg}, {"hi_lo_mismatch_mm", s.hi_lo_mismatch_mm},
            {"spatter_outlier_count", s.spatter_outlier_count}, {"spatter_outlier_ratio", s.spatter_outlier_ratio},
            {"station_class", ToString(s.station_class)}, {"center_wp_mm", s.center_wp_mm},
            {"center_base_mm", s.center_base_mm}, {"surface_normal_wp", s.surface_normal_wp}});
        return MakeIpcReply("WELD_BEAD_INSPECTION", cid, ts_ms, {{"ok", true}, {"weld_bead_inspection", {
            {"proposal_id", prop.proposal_id}, {"seam_id", prop.seam_id}, {"workpiece_frame_id", prop.workpiece_frame_id},
            {"review_status", "proposal"}, {"quality_class", ToString(prop.quality_class)},
            {"rework_permitted", prop.rework_permitted}, {"trim_clamped", prop.trim_clamped}, {"defect_reason", prop.defect_reason},
            {"model_id", prop.model_id}, {"model_version", prop.model_version}, {"model_sha256", prop.model_sha256},
            {"rollout_lane", prop.rollout_lane}, {"sensor_calibration_id", prop.sensor_calibration_id},
            {"ts_ns", prop.ts_ns}, {"scene_revision", prop.scene_revision}, {"T_base_workpiece", prop.T_base_workpiece},
            {"total_arc_length_mm", prop.total_arc_length_mm}, {"rework_start_s_mm", prop.rework_start_s_mm},
            {"rework_end_s_mm", prop.rework_end_s_mm}, {"mean_bead_width_mm", prop.mean_bead_width_mm},
            {"min_reinforcement_mm", prop.min_reinforcement_mm}, {"max_reinforcement_mm", prop.max_reinforcement_mm},
            {"max_concavity_mm", prop.max_concavity_mm}, {"max_undercut_mm", prop.max_undercut_mm},
            {"min_toe_angle_deg", prop.min_toe_angle_deg}, {"max_spatter_outlier_ratio", prop.max_spatter_outlier_ratio},
            {"rework_travel_trim_ratio", prop.rework_travel_trim_ratio}, {"rework_wire_trim_ratio", prop.rework_wire_trim_ratio},
            {"confidence", prop.confidence}, {"inference_ms", prop.inference_ms},
            {"spline_knots_wp_mm", prop.spline_knots_wp_mm}, {"spline_knots_base_mm", prop.spline_knots_base_mm},
            {"rework_knots_wp_mm", prop.rework_knots_wp_mm}, {"rework_knots_base_mm", prop.rework_knots_base_mm},
            {"stations", std::move(st_arr)}}}, {"world_snapshot", nlohmann::json::parse(io_world.ToJsonString())}});
    } catch (...) { return err("INVALID_PAYLOAD", "ipc_exception"); }
}
}  // namespace robotperception::pose_est

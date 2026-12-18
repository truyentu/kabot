#include "robotcontroller/planning/FrameCalibrationSolver.hpp"
#include "robotcontroller/planning/NdofCellSupport.hpp"
#include "robotcontroller/adapters/WeldJobAdapter.hpp"
#include <nlohmann/json.hpp>
#include <robotcore/kinematics/ForwardKinematics.hpp>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>

namespace robotcontroller::planning {
namespace {
constexpr std::uintmax_t kMaxFrameRegBytes = 262144u;
constexpr uint64_t kMaxFrameRev = 999999999999ULL;

double CleanZero(double v) noexcept { return (v == 0.0) ? 0.0 : v; }
std::string PathU8(const std::filesystem::path& p) { const auto u = p.u8string(); return std::string(u.begin(), u.end()); }
bool Finite3(const std::array<double, 3>& a) noexcept {
    return std::isfinite(a[0]) && std::isfinite(a[1]) && std::isfinite(a[2]) && std::hypot(a[0], std::hypot(a[1], a[2])) <= 1.0e6;
}
bool SolveSym3x3Jacobi(std::array<double, 9> a, std::array<double, 3>& evals, std::array<double, 9>& evecs) noexcept {
    evecs = {1, 0, 0, 0, 1, 0, 0, 0, 1};
    for (int sw = 0; sw < 24; ++sw)
        for (int p = 0; p < 2; ++p)
            for (int q = p + 1; q < 3; ++q) {
                const double apq = a[static_cast<std::size_t>(3 * p + q)];
                if (std::fabs(apq) <= 1e-15) continue;
                const double phi = 0.5 * std::atan2(2.0 * apq, a[static_cast<std::size_t>(4 * q)] - a[static_cast<std::size_t>(4 * p)]);
                const double c = std::cos(phi), s = std::sin(phi);
                for (int r = 0; r < 3; ++r) {
                    const double arp = a[static_cast<std::size_t>(3 * r + p)], arq = a[static_cast<std::size_t>(3 * r + q)];
                    a[static_cast<std::size_t>(3 * r + p)] = c * arp - s * arq; a[static_cast<std::size_t>(3 * r + q)] = s * arp + c * arq;
                }
                for (int r = 0; r < 3; ++r) {
                    const double apr = a[static_cast<std::size_t>(3 * p + r)], aqr = a[static_cast<std::size_t>(3 * q + r)];
                    a[static_cast<std::size_t>(3 * p + r)] = c * apr - s * aqr; a[static_cast<std::size_t>(3 * q + r)] = s * apr + c * aqr;
                    const double vrp = evecs[static_cast<std::size_t>(3 * r + p)], vrq = evecs[static_cast<std::size_t>(3 * r + q)];
                    evecs[static_cast<std::size_t>(3 * r + p)] = c * vrp - s * vrq; evecs[static_cast<std::size_t>(3 * r + q)] = s * vrp + c * vrq;
                }
                a[static_cast<std::size_t>(3 * p + q)] = a[static_cast<std::size_t>(3 * q + p)] = 0.0;
            }
    evals = {a[0], a[4], a[8]};
    return std::isfinite(evals[0]) && std::isfinite(evals[1]) && std::isfinite(evals[2]);
}
bool ParseFrameRevFile(const std::string& name, uint64_t& out_rev) noexcept {
    constexpr std::size_t kPL = 19u, kSL = 5u;
    if (name.size() <= kPL + kSL || name.compare(0, kPL, "frame_registry_rev_") != 0 || name.compare(name.size() - kSL, kSL, ".json") != 0) return false;
    const std::size_t digits = name.size() - kPL - kSL;
    if (digits == 0u || digits > 12u) return false;
    uint64_t val = 0;
    for (std::size_t i = 0; i < digits; ++i) {
        const char c = name[kPL + i]; if (c < '0' || c > '9') return false;
        val = val * 10ULL + static_cast<uint64_t>(c - '0');
    }
    return val > 0ULL && (out_rev = val, true);
}
std::string FormatFrameRevFile(uint64_t rev) {
    char buf[64]{}; std::snprintf(buf, sizeof(buf), "frame_registry_rev_%06llu.json", static_cast<unsigned long long>(rev)); return std::string(buf);
}
bool ReqStr(const nlohmann::json& j, const char* k, std::string& out) {
    const auto it = j.find(k); return it != j.end() && it->is_string() && (out = it->get<std::string>(), true);
}
}  // namespace

const char* ToString(CalibrationStatus s) noexcept {
    static const char* const k[] = {"OK", "INVALID_ARGUMENT", "INSUFFICIENT_POINTS", "FK_FAILED", "DEGENERATE_POSES",
                                    "HIGH_RESIDUAL", "INVALID_TRANSFORM", "IO_ERROR", "PARSE_ERROR", "UNSUPPORTED_VERSION", "NOT_FOUND"};
    return static_cast<unsigned>(s) < 11u ? k[static_cast<unsigned>(s)] : "UNKNOWN";
}

CalibrationStatus SolveTcpPivotCalibration(const robotcore::config::RobotPackage& pkg,
                                           const std::vector<std::array<double, 6>>& joint_samples_rad,
                                           double max_rms_residual_mm, TcpCalibrationResult& out) noexcept {
    try {
        if (!std::isfinite(max_rms_residual_mm) || max_rms_residual_mm <= 0.0 || max_rms_residual_mm > 50.0 || joint_samples_rad.size() > 256u) return CalibrationStatus::INVALID_ARGUMENT;
        if (joint_samples_rad.size() < 4u) return CalibrationStatus::INSUFFICIENT_POINTS;
        const std::size_t n = joint_samples_rad.size();
        std::vector<robotcore::kinematics::FkTransform> fks(n);
        std::array<double, 9> r_mean{}, h_mat{}, evecs{};
        std::array<double, 3> t_mean{}, g_vec{}, evals{}, tcp{}, pivot{};
        for (std::size_t k = 0; k < n; ++k) {
            for (double qv : joint_samples_rad[k]) if (!std::isfinite(qv)) return CalibrationStatus::INVALID_ARGUMENT;
            if (!ComputePackageFk6(pkg, joint_samples_rad[k], {0, 0, 0}, {0, 0, 0}, fks[k])) return CalibrationStatus::FK_FAILED;
            for (int r = 0; r < 3; ++r) {
                t_mean[static_cast<std::size_t>(r)] += fks[k][static_cast<std::size_t>(4 * r + 3)];
                for (int c = 0; c < 3; ++c) r_mean[static_cast<std::size_t>(3 * r + c)] += fks[k][static_cast<std::size_t>(4 * r + c)];
            }
        }
        const double inv_n = 1.0 / static_cast<double>(n);
        for (double& v : r_mean) v *= inv_n;
        for (double& v : t_mean) v *= inv_n;
        for (std::size_t k = 0; k < n; ++k) {
            std::array<double, 9> dr{}; std::array<double, 3> dt{};
            for (int r = 0; r < 3; ++r) {
                dt[static_cast<std::size_t>(r)] = fks[k][static_cast<std::size_t>(4 * r + 3)] - t_mean[static_cast<std::size_t>(r)];
                for (int c = 0; c < 3; ++c) dr[static_cast<std::size_t>(3 * r + c)] = fks[k][static_cast<std::size_t>(4 * r + c)] - r_mean[static_cast<std::size_t>(3 * r + c)];
            }
            for (int i = 0; i < 3; ++i) {
                for (int r = 0; r < 3; ++r) g_vec[static_cast<std::size_t>(i)] -= dr[static_cast<std::size_t>(3 * r + i)] * dt[static_cast<std::size_t>(r)];
                for (int j = 0; j < 3; ++j)
                    for (int r = 0; r < 3; ++r) h_mat[static_cast<std::size_t>(3 * i + j)] += dr[static_cast<std::size_t>(3 * r + i)] * dr[static_cast<std::size_t>(3 * r + j)];
            }
        }
        if (!SolveSym3x3Jacobi(h_mat, evals, evecs)) return CalibrationStatus::DEGENERATE_POSES;
        const double l_min = std::min({evals[0], evals[1], evals[2]}), l_max = std::max({evals[0], evals[1], evals[2]});
        if (l_min <= 1e-3 || l_max <= 0.0) return CalibrationStatus::DEGENERATE_POSES;
        const double cond = std::sqrt(l_max / l_min);
        if (!std::isfinite(cond) || cond > 80.0) return CalibrationStatus::DEGENERATE_POSES;
        for (int k = 0; k < 3; ++k) {
            const double vg = (evecs[static_cast<std::size_t>(k)] * g_vec[0] + evecs[static_cast<std::size_t>(3 + k)] * g_vec[1] + evecs[static_cast<std::size_t>(6 + k)] * g_vec[2]) / evals[static_cast<std::size_t>(k)];
            for (int r = 0; r < 3; ++r) tcp[static_cast<std::size_t>(r)] += evecs[static_cast<std::size_t>(3 * r + k)] * vg;
        }
        if (!Finite3(tcp) || std::hypot(tcp[0], std::hypot(tcp[1], tcp[2])) > 5000.0) return CalibrationStatus::INVALID_TRANSFORM;
        for (int r = 0; r < 3; ++r)
            pivot[static_cast<std::size_t>(r)] = t_mean[static_cast<std::size_t>(r)] + r_mean[static_cast<std::size_t>(3 * r)] * tcp[0] + r_mean[static_cast<std::size_t>(3 * r + 1)] * tcp[1] + r_mean[static_cast<std::size_t>(3 * r + 2)] * tcp[2];
        double sum_sq = 0.0, max_err = 0.0;
        for (std::size_t k = 0; k < n; ++k) {
            double e2 = 0.0;
            for (int r = 0; r < 3; ++r) {
                const double pk = fks[k][static_cast<std::size_t>(4 * r + 3)] + fks[k][static_cast<std::size_t>(4 * r)] * tcp[0] + fks[k][static_cast<std::size_t>(4 * r + 1)] * tcp[1] + fks[k][static_cast<std::size_t>(4 * r + 2)] * tcp[2];
                const double d = pk - pivot[static_cast<std::size_t>(r)]; e2 += d * d;
            }
            sum_sq += e2; max_err = std::max(max_err, std::sqrt(e2));
        }
        const double rms = std::sqrt(sum_sq * inv_n);
        if (!std::isfinite(rms) || rms > max_rms_residual_mm || max_err > 2.5 * max_rms_residual_mm) return CalibrationStatus::HIGH_RESIDUAL;
        out = {{CleanZero(tcp[0]), CleanZero(tcp[1]), CleanZero(tcp[2])}, {CleanZero(pivot[0]), CleanZero(pivot[1]), CleanZero(pivot[2])}, rms, max_err, cond};
        return CalibrationStatus::OK;
    } catch (...) { return CalibrationStatus::INVALID_ARGUMENT; }
}

CalibrationStatus SolveWorkpieceFrame3Point(const std::string& frame_id, const std::array<double, 3>& o, const std::array<double, 3>& px, const std::array<double, 3>& pxy, CalibratedFrameEntry& out) {
    if (!IsSafeCatalogId(frame_id) || frame_id == "base" || !Finite3(o) || !Finite3(px) || !Finite3(pxy)) return CalibrationStatus::INVALID_ARGUMENT;
    const std::array<double, 3> vx{px[0] - o[0], px[1] - o[1], px[2] - o[2]}, vxy{pxy[0] - o[0], pxy[1] - o[1], pxy[2] - o[2]};
    const double nx = std::hypot(vx[0], std::hypot(vx[1], vx[2])), nxy = std::hypot(vxy[0], std::hypot(vxy[1], vxy[2]));
    if (nx < 1.0 || nxy < 1.0) return CalibrationStatus::DEGENERATE_POSES;
    const std::array<double, 3> ex{vx[0] / nx, vx[1] / nx, vx[2] / nx};
    const std::array<double, 3> zr{ex[1] * vxy[2] - ex[2] * vxy[1], ex[2] * vxy[0] - ex[0] * vxy[2], ex[0] * vxy[1] - ex[1] * vxy[0]};
    const double nz = std::hypot(zr[0], std::hypot(zr[1], zr[2]));
    if (nz < 1.0 || (nz / nxy) < 0.05) return CalibrationStatus::DEGENERATE_POSES;
    const std::array<double, 3> ez{zr[0] / nz, zr[1] / nz, zr[2] / nz}, ey{ez[1] * ex[2] - ez[2] * ex[1], ez[2] * ex[0] - ez[0] * ex[2], ez[0] * ex[1] - ez[1] * ex[0]};
    const std::array<double, 16> tf{CleanZero(ex[0]), CleanZero(ey[0]), CleanZero(ez[0]), CleanZero(o[0]),
                                    CleanZero(ex[1]), CleanZero(ey[1]), CleanZero(ez[1]), CleanZero(o[1]),
                                    CleanZero(ex[2]), CleanZero(ey[2]), CleanZero(ez[2]), CleanZero(o[2]), 0.0, 0.0, 0.0, 1.0};
    std::array<double, 16> inv{}; double err = 1.0;
    if (!adapters::VerifyRigidTransformAndInverse(tf, inv, err)) return CalibrationStatus::INVALID_TRANSFORM;
    out = {frame_id, "base", "3-point calibrated frame", tf};
    return CalibrationStatus::OK;
}

FrameCatalogRegistry::FrameCatalogRegistry(std::filesystem::path dir) : frames_dir_(std::move(dir)) {}
void FrameCatalogRegistry::ConfigurePath(std::filesystem::path dir) { frames_dir_ = std::move(dir); frames_.clear(); revision_ = 0; loaded_ = false; }

CalibrationStatus FrameCatalogRegistry::LoadFromDisk() {
    loaded_ = false;
    if (frames_dir_.empty()) return CalibrationStatus::INVALID_ARGUMENT;
    std::error_code ec;
    if (!std::filesystem::exists(frames_dir_, ec)) { if (ec) return CalibrationStatus::IO_ERROR; frames_.clear(); revision_ = 0; loaded_ = true; return CalibrationStatus::OK; }
    if (!std::filesystem::is_directory(frames_dir_, ec) || ec) return CalibrationStatus::IO_ERROR;
    uint64_t max_rev = 0; std::filesystem::path max_path; std::vector<uint64_t> seen;
    for (std::filesystem::directory_iterator it(frames_dir_, ec), end; !ec && it != end; it.increment(ec)) {
        if (!it->is_regular_file(ec) || ec) continue;
        const std::string fn = PathU8(it->path().filename());
        if (fn.size() >= 4u && fn.compare(fn.size() - 4u, 4u, ".tmp") == 0) continue;
        uint64_t rv = 0;
        if (!ParseFrameRevFile(fn, rv) || std::find(seen.begin(), seen.end(), rv) != seen.end()) return CalibrationStatus::PARSE_ERROR;
        seen.push_back(rv); if (rv > max_rev) { max_rev = rv; max_path = it->path(); }
    }
    if (ec) return CalibrationStatus::IO_ERROR;
    if (max_rev == 0ULL) { frames_.clear(); revision_ = 0; loaded_ = true; return CalibrationStatus::OK; }
    if (const auto sz = std::filesystem::file_size(max_path, ec); ec || sz > kMaxFrameRegBytes) return CalibrationStatus::IO_ERROR;
    std::ifstream in(max_path, std::ios::binary); if (!in.is_open()) return CalibrationStatus::IO_ERROR;
    const auto doc = nlohmann::json::parse(in, nullptr, false);
    if (in.bad()) return CalibrationStatus::IO_ERROR;
    if (doc.is_discarded() || !doc.is_object()) return CalibrationStatus::PARSE_ERROR;
    std::string sv, lu, au;
    if (!ReqStr(doc, "schema_version", sv)) return CalibrationStatus::PARSE_ERROR;
    if (sv != "frame-registry/0.1") return (sv.compare(0, 15, "frame-registry/") == 0) ? CalibrationStatus::UNSUPPORTED_VERSION : CalibrationStatus::PARSE_ERROR;
    const auto r_it = doc.find("revision"), u_it = doc.find("units"), f_it = doc.find("frames");
    if (r_it == doc.end() || !r_it->is_number_integer()) return CalibrationStatus::PARSE_ERROR;
    const uint64_t f_rev = r_it->is_number_unsigned() ? r_it->get<uint64_t>() : (r_it->get<int64_t>() > 0 ? static_cast<uint64_t>(r_it->get<int64_t>()) : 0ULL);
    if (f_rev != max_rev || u_it == doc.end() || !u_it->is_object() || !ReqStr(*u_it, "length", lu) || !ReqStr(*u_it, "angle", au) || lu != "mm" || au != "rad" || f_it == doc.end() || !f_it->is_array() || f_it->size() > kMaxFrames) return CalibrationStatus::PARSE_ERROR;
    std::vector<CalibratedFrameEntry> parsed;
    for (const auto& item : *f_it) {
        if (!item.is_object() || !item.contains("transform_parent_to_frame") || !item["transform_parent_to_frame"].is_array() || item["transform_parent_to_frame"].size() != 16u) return CalibrationStatus::PARSE_ERROR;
        CalibratedFrameEntry fe{};
        if (!ReqStr(item, "frame_id", fe.frame_id) || !IsSafeCatalogId(fe.frame_id) || fe.frame_id == "base" || !ReqStr(item, "parent_id", fe.parent_id) || fe.parent_id != "base") return CalibrationStatus::PARSE_ERROR;
        if (item.contains("description") && (!ReqStr(item, "description", fe.description) || fe.description.size() > 256u)) return CalibrationStatus::PARSE_ERROR;
        for (std::size_t i = 0; i < 16u; ++i) { if (!item["transform_parent_to_frame"][i].is_number()) return CalibrationStatus::PARSE_ERROR; fe.transform_parent_to_frame[i] = CleanZero(item["transform_parent_to_frame"][i].get<double>()); }
        std::array<double, 16> inv{}; double err = 1.0;
        if (!adapters::VerifyRigidTransformAndInverse(fe.transform_parent_to_frame, inv, err)) return CalibrationStatus::INVALID_TRANSFORM;
        if (std::any_of(parsed.begin(), parsed.end(), [&](const auto& x) { return x.frame_id == fe.frame_id; })) return CalibrationStatus::PARSE_ERROR;
        parsed.push_back(std::move(fe));
    }
    frames_ = std::move(parsed); revision_ = max_rev; loaded_ = true; return CalibrationStatus::OK;
}

CalibrationStatus FrameCatalogRegistry::UpsertFrame(const CalibratedFrameEntry& entry) {
    if (!IsSafeCatalogId(entry.frame_id) || entry.frame_id == "base" || entry.parent_id != "base" || entry.description.size() > 256u) return CalibrationStatus::INVALID_ARGUMENT;
    std::array<double, 16> inv{}; double err = 1.0;
    if (!adapters::VerifyRigidTransformAndInverse(entry.transform_parent_to_frame, inv, err)) return CalibrationStatus::INVALID_TRANSFORM;
    if (const auto ls = LoadFromDisk(); ls != CalibrationStatus::OK) return ls;
    auto next = frames_;
    auto it = std::find_if(next.begin(), next.end(), [&](const auto& x) { return x.frame_id == entry.frame_id; });
    if (it != next.end()) *it = entry;
    else if (next.size() >= kMaxFrames) return CalibrationStatus::INVALID_ARGUMENT;
    else next.push_back(entry);
    std::error_code ec; std::filesystem::create_directories(frames_dir_, ec);
    if (ec || !std::filesystem::is_directory(frames_dir_, ec)) return CalibrationStatus::IO_ERROR;
    uint64_t rev = revision_ + 1ULL; std::filesystem::path fp, tp;
    for (unsigned s = 0; s <= 1024u; ++s, ++rev) {
        if (rev == 0ULL || rev > kMaxFrameRev) return CalibrationStatus::IO_ERROR;
        fp = frames_dir_ / FormatFrameRevFile(rev); tp = fp; tp += ".tmp";
        const bool fe = std::filesystem::exists(fp, ec); if (ec) return CalibrationStatus::IO_ERROR;
        const bool te = std::filesystem::exists(tp, ec); if (ec) return CalibrationStatus::IO_ERROR;
        if (!fe && !te) break;
        if (s == 1024u) return CalibrationStatus::IO_ERROR;
    }
    nlohmann::json arr = nlohmann::json::array();
    for (const auto& f : next) arr.push_back({{"frame_id", f.frame_id}, {"parent_id", f.parent_id}, {"description", f.description}, {"transform_parent_to_frame", f.transform_parent_to_frame}});
    const std::string body = nlohmann::json{{"schema_version", "frame-registry/0.1"}, {"revision", rev}, {"units", {{"length", "mm"}, {"angle", "rad"}}}, {"frames", std::move(arr)}}.dump(2, ' ', false, nlohmann::json::error_handler_t::replace);
    { std::ofstream out(tp, std::ios::binary | std::ios::trunc); if (!out.is_open()) return CalibrationStatus::IO_ERROR; out << body << '\n'; out.flush(); if (!out.good()) return CalibrationStatus::IO_ERROR; }
    std::filesystem::rename(tp, fp, ec); if (ec) return CalibrationStatus::IO_ERROR;
    frames_ = std::move(next); revision_ = rev; loaded_ = true; return CalibrationStatus::OK;
}
CalibrationStatus FrameCatalogRegistry::ListFrames(std::vector<CalibratedFrameEntry>& out) {
    if (!loaded_) { if (const auto ls = LoadFromDisk(); ls != CalibrationStatus::OK) return ls; }
    out = frames_; return CalibrationStatus::OK;
}
CalibrationStatus FrameCatalogRegistry::FindFrame(const std::string& frame_id, CalibratedFrameEntry& out) {
    if (!IsSafeCatalogId(frame_id)) return CalibrationStatus::INVALID_ARGUMENT;
    if (!loaded_) { if (const auto ls = LoadFromDisk(); ls != CalibrationStatus::OK) return ls; }
    const auto it = std::find_if(frames_.begin(), frames_.end(), [&](const auto& f) { return f.frame_id == frame_id; });
    return (it == frames_.end()) ? CalibrationStatus::NOT_FOUND : (out = *it, CalibrationStatus::OK);
}
}  // namespace robotcontroller::planning

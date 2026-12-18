#include "robotcontroller/planning/CollisionPreflightChecker.hpp"
#include "CollisionInternal.hpp"
#include "robotcontroller/adapters/WeldJobAdapter.hpp"
#include "robotcontroller/planning/ToolCatalogRegistry.hpp"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <string>
#include <string_view>
#include <vector>

namespace robotcontroller::planning {
namespace {
bool ValidRadiusMm(double v) noexcept { return std::isfinite(v) && v >= CapsuleRadiiConfig::kMinRadiusMm && v <= CapsuleRadiiConfig::kMaxRadiusMm; }

std::string_view TrimSv(std::string_view s) noexcept {
    while (!s.empty() && (s.front() == ' ' || s.front() == '\t' || s.front() == '\r')) s.remove_prefix(1u);
    while (!s.empty() && (s.back() == ' ' || s.back() == '\t' || s.back() == '\r')) s.remove_suffix(1u);
    return s;
}

bool ParseStrictDouble(std::string_view sv, double& out) noexcept {
    sv = TrimSv(sv);
    if (sv.empty() || sv.size() > 64u) return false;
    bool dig = false;
    for (char c : sv) { if (c >= '0' && c <= '9') dig = true; else if (c != '+' && c != '-' && c != '.' && c != 'e' && c != 'E') return false; }
    if (!dig) return false;
    char buf[65]{}; std::copy(sv.begin(), sv.end(), buf);
    char* end = nullptr; const double v = std::strtod(buf, &end);
    return end == buf + sv.size() && std::isfinite(v) && ((out = v), true);
}

bool IsValidUtf8NoNul(const std::string& s) noexcept {
    const auto* b = reinterpret_cast<const unsigned char*>(s.data());
    for (std::size_t i = 0, n = s.size(); i < n;) {
        const unsigned char c0 = b[i]; if (c0 == 0u) return false;
        if (c0 < 0x80u) { ++i; continue; }
        if (c0 >= 0xC2u && c0 <= 0xDFu) { if (i + 1u >= n || (b[i + 1u] & 0xC0u) != 0x80u) return false; i += 2u; }
        else if (c0 >= 0xE0u && c0 <= 0xEFu) {
            if (i + 2u >= n || (b[i + 1u] & 0xC0u) != 0x80u || (b[i + 2u] & 0xC0u) != 0x80u || (c0 == 0xE0u && b[i + 1u] < 0xA0u) || (c0 == 0xEDu && b[i + 1u] >= 0xA0u)) return false;
            i += 3u;
        } else if (c0 >= 0xF0u && c0 <= 0xF4u) {
            if (i + 3u >= n || (b[i + 1u] & 0xC0u) != 0x80u || (b[i + 2u] & 0xC0u) != 0x80u || (b[i + 3u] & 0xC0u) != 0x80u || (c0 == 0xF0u && b[i + 1u] < 0x90u) || (c0 == 0xF4u && b[i + 1u] > 0x8Fu)) return false;
            i += 4u;
        } else return false;
    }
    return true;
}

bool ReqPosU64(const nlohmann::json& j, const char* k, uint64_t& out) noexcept {
    const auto it = j.find(k);
    if (it == j.end() || !it->is_number_integer()) return false;
    return it->is_number_unsigned() ? ((out = it->get<uint64_t>()) > 0ULL) : (it->get<int64_t>() > 0 && (out = static_cast<uint64_t>(it->get<int64_t>())) > 0ULL);
}

bool QuatToRot3x3(const std::array<double, 4>& q, std::array<double, 9>& r) noexcept {
    const double n2 = q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3];
    if (!std::isfinite(n2) || std::fabs(std::sqrt(n2) - 1.0) > 1e-3) return false;
    const double inv = 1.0 / std::sqrt(n2), w = q[0] * inv, x = q[1] * inv, y = q[2] * inv, z = q[3] * inv;
    r = {1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z), 2.0 * (x * z + w * y),
         2.0 * (x * y + w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x),
         2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y)};
    return true;
}
}  // namespace

bool ValidateCapsuleRadiiConfig(const CapsuleRadiiConfig& r, std::size_t n_arm) noexcept {
    if (n_arm < 1u || n_arm > 11u || !ValidRadiusMm(r.track_radius_mm) || !ValidRadiusMm(r.flange_radius_mm) || !ValidRadiusMm(r.torch_radius_mm)) return false;
    if (r.has_explicit_radii || r.link_count > 0u) {
        if (r.link_count != n_arm) return false;
        for (std::size_t i = 0; i < n_arm; ++i) if (!ValidRadiusMm(r.link_radii_mm[i])) return false;
        for (std::size_t i = n_arm; i < 11u; ++i) if (!std::isfinite(r.link_radii_mm[i]) || r.link_radii_mm[i] != 0.0) return false;
        return true;
    }
    for (double v : r.link_radii_mm) if (!std::isfinite(v) || v != 0.0) return false;
    return true;
}

CollisionVerdict ParsePackageCapsuleRadiiYaml(const std::string& raw, std::size_t n_arm, CapsuleRadiiConfig& out_radii) {
    out_radii = {};
    if (n_arm < 1u || n_arm > 11u || raw.empty() || raw.size() > 524288u || !IsValidUtf8NoNul(raw)) return CollisionVerdict::INVALID_INPUT;
    std::size_t pos = (raw.size() >= 3u && static_cast<unsigned char>(raw[0]) == 0xEFu && static_cast<unsigned char>(raw[1]) == 0xBBu && static_cast<unsigned char>(raw[2]) == 0xBFu) ? 3u : 0u;
    bool in_col = false, saw_col = false, in_list = false, saw_any = false, s_lk = false, s_tr = false, s_fl = false, s_tc = false;
    std::size_t list_ind = 0u, lcnt = 0u; CapsuleRadiiConfig p{};
    auto fail = [&]() { out_radii = {}; return CollisionVerdict::INVALID_INPUT; };
    auto close_list = [&]() { if (!in_list) return true; if (lcnt != n_arm) return false; p.link_count = lcnt; p.has_explicit_radii = true; in_list = false; return true; };
    while (pos < raw.size()) {
        const std::size_t nl = raw.find('\n', pos);
        std::string_view ln = (nl == std::string::npos) ? std::string_view(raw).substr(pos) : std::string_view(raw).substr(pos, nl - pos);
        pos = (nl == std::string::npos) ? raw.size() : (nl + 1u);
        if (!ln.empty() && ln.back() == '\r') ln.remove_suffix(1u);
        if (const std::size_t h = ln.find('#'); h != std::string_view::npos) ln = ln.substr(0u, h);
        if (TrimSv(ln).empty()) continue;
        std::size_t ind = 0u; while (ind < ln.size() && ln[ind] == ' ') ++ind;
        if (ind < ln.size() && ln[ind] == '\t') { if (in_col || TrimSv(ln).substr(0u, 10u) == "collision:") return fail(); continue; }
        const std::string_view body = TrimSv(ln.substr(ind));
        if (ind == 0u) {
            if (!close_list()) return fail();
            in_col = false;
            if (body.size() >= 10u && body.substr(0u, 10u) == "collision:") { if (saw_col || !TrimSv(body.substr(10u)).empty()) return fail(); saw_col = in_col = true; }
            continue;
        }
        if (!in_col) continue;
        if (in_list && ind >= list_ind && body.size() >= 2u && body[0] == '-' && (body[1] == ' ' || body[1] == '\t')) {
            double v = 0.0; if (lcnt >= n_arm || !ParseStrictDouble(body.substr(1u), v) || !ValidRadiusMm(v)) return fail();
            p.link_radii_mm[lcnt++] = v; continue;
        }
        if (!close_list()) return fail();
        const std::size_t c = body.find(':'); if (c == std::string_view::npos) return fail();
        const std::string_view k = TrimSv(body.substr(0u, c)), val = TrimSv(body.substr(c + 1u));
        if (k == "capsule_radii_mm") {
            if (s_lk) return fail(); s_lk = saw_any = true;
            if (val.empty()) { in_list = true; list_ind = ind; lcnt = 0u; continue; }
            if (val.size() < 2u || val.front() != '[' || val.back() != ']') return fail();
            std::string_view inr = TrimSv(val.substr(1u, val.size() - 2u)); if (inr.empty()) return fail();
            std::size_t cnt = 0u;
            for (bool more = true; more;) {
                const std::size_t cm = inr.find(','); more = (cm != std::string_view::npos);
                double v = 0.0; if (cnt >= n_arm || !ParseStrictDouble(more ? inr.substr(0u, cm) : inr, v) || !ValidRadiusMm(v)) return fail();
                p.link_radii_mm[cnt++] = v; if (more) inr = inr.substr(cm + 1u);
            }
            if (cnt != n_arm) return fail();
            p.link_count = cnt; p.has_explicit_radii = true;
        } else if (k == "track_radius_mm" || k == "flange_radius_mm" || k == "torch_radius_mm") {
            bool& seen = (k == "track_radius_mm") ? s_tr : ((k == "flange_radius_mm") ? s_fl : s_tc);
            double& dst = (k == "track_radius_mm") ? p.track_radius_mm : ((k == "flange_radius_mm") ? p.flange_radius_mm : p.torch_radius_mm);
            double v = 0.0; if (seen || !ParseStrictDouble(val, v) || !ValidRadiusMm(v)) return fail();
            seen = saw_any = true; dst = v;
        } else return fail();
    }
    if (!close_list()) return fail();
    if (!saw_col) return CollisionVerdict::CLEAR;
    if (!saw_any || !ValidateCapsuleRadiiConfig(p, n_arm)) return fail();
    out_radii = p; return CollisionVerdict::CLEAR;
}

CollisionVerdict LoadPackageCapsuleRadiiFromYaml(const std::filesystem::path& path, std::size_t n_arm, CapsuleRadiiConfig& out_radii) {
    out_radii = {}; std::error_code ec;
    if (path.empty() || !std::filesystem::is_regular_file(path, ec) || ec) return CollisionVerdict::INVALID_INPUT;
    const auto sz = std::filesystem::file_size(path, ec); if (ec || sz == 0u || sz > 524288u) return CollisionVerdict::INVALID_INPUT;
    std::ifstream in(path, std::ios::binary); if (!in.is_open()) return CollisionVerdict::INVALID_INPUT;
    std::string raw(static_cast<std::size_t>(sz), '\0'); in.read(raw.data(), static_cast<std::streamsize>(sz));
    return (in.gcount() == static_cast<std::streamsize>(sz) && !in.bad()) ? ParsePackageCapsuleRadiiYaml(raw, n_arm, out_radii) : CollisionVerdict::INVALID_INPUT;
}

const char* ToString(CollisionVerdict v) noexcept {
    static const char* const k[] = {"CLEAR", "INVALID_INPUT", "SCENE_PARSE_ERROR", "SCENE_STALE", "FLOOR_COLLISION", "SELF_COLLISION", "OBB_COLLISION"};
    return static_cast<unsigned>(v) < 7u ? k[static_cast<unsigned>(v)] : "UNKNOWN";
}

CollisionVerdict ParseWorldSnapshotForPlanning(const std::string& raw, ValidatedSceneView& out_scene) {
    out_scene = {};
    if (raw.empty() || raw.size() > 524288u || !IsValidUtf8NoNul(raw)) return CollisionVerdict::SCENE_PARSE_ERROR;
    const std::size_t off = (raw.size() >= 3u && static_cast<unsigned char>(raw[0]) == 0xEFu && static_cast<unsigned char>(raw[1]) == 0xBBu && static_cast<unsigned char>(raw[2]) == 0xBFu) ? 3u : 0u;
    const auto j = nlohmann::json::parse(raw.begin() + static_cast<std::ptrdiff_t>(off), raw.end(), nullptr, false);
    uint64_t ts_ns = 0, rev = 0;
    if (j.is_discarded() || !j.is_object() || !j.contains("schema_version") || !j["schema_version"].is_string() || j["schema_version"].get<std::string>() != "world-snapshot/0.1" ||
        !ReqPosU64(j, "ts_ns", ts_ns) || !ReqPosU64(j, "scene_revision", rev) || !j.contains("producer") || !j["producer"].is_string() || j["producer"].get<std::string>().empty() ||
        !j.contains("units") || !j["units"].is_object() || !j["units"].contains("length") || !j["units"]["length"].is_string() || j["units"]["length"].get<std::string>() != "mm" ||
        !j["units"].contains("angle") || !j["units"]["angle"].is_string() || j["units"]["angle"].get<std::string>() != "rad" ||
        !j.contains("frames") || !j["frames"].is_array() || j["frames"].size() > 32u || !j.contains("obstacles") || !j["obstacles"].is_array() || j["obstacles"].size() > 64u)
        return CollisionVerdict::SCENE_PARSE_ERROR;
    struct FNode { std::string id, parent; std::array<double, 16> tf{}; };
    std::vector<FNode> frames;
    for (const auto& fj : j["frames"]) {
        if (!fj.is_object() || !fj.contains("frame_id") || !fj["frame_id"].is_string() || !fj.contains("parent_id") || !fj["parent_id"].is_string() ||
            !fj.contains("transform_parent_to_frame") || !fj["transform_parent_to_frame"].is_array() || fj["transform_parent_to_frame"].size() != 16u) return CollisionVerdict::SCENE_PARSE_ERROR;
        FNode fn{fj["frame_id"].get<std::string>(), fj["parent_id"].get<std::string>(), {}};
        if (!IsSafeCatalogId(fn.id) || fn.id == "base" || !IsSafeCatalogId(fn.parent) || fn.parent == fn.id ||
            std::any_of(frames.begin(), frames.end(), [&](const auto& x) { return x.id == fn.id; })) return CollisionVerdict::SCENE_PARSE_ERROR;
        for (std::size_t k = 0; k < 16u; ++k) { if (!fj["transform_parent_to_frame"][k].is_number()) return CollisionVerdict::SCENE_PARSE_ERROR; fn.tf[k] = fj["transform_parent_to_frame"][k].get<double>(); }
        std::array<double, 16> inv{}; double err = 1.0;
        if (!adapters::VerifyRigidTransformAndInverse(fn.tf, inv, err)) return CollisionVerdict::SCENE_PARSE_ERROR;
        frames.push_back(std::move(fn));
    }
    auto resolve_base = [&](const std::string& fid, std::array<double, 16>& out_tf) -> bool {
        out_tf = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1}; std::string cur = fid;
        for (std::size_t d = 0; d <= frames.size(); ++d) {
            if (cur == "base") return true;
            const auto it = std::find_if(frames.begin(), frames.end(), [&](const auto& x) { return x.id == cur; });
            if (it == frames.end()) return false;
            out_tf = detail::Mul4x4(it->tf, out_tf); cur = it->parent;
        }
        return false;
    };
    for (const auto& f : frames) { std::array<double, 16> tmp{}; if (!resolve_base(f.id, tmp)) return CollisionVerdict::SCENE_PARSE_ERROR; }
    ValidatedSceneView next{ts_ns, rev, {}, true};
    for (const auto& oj : j["obstacles"]) {
        if (!oj.is_object() || !oj.contains("obstacle_id") || !oj["obstacle_id"].is_string() || !oj.contains("frame_id") || !oj["frame_id"].is_string() ||
            !oj.contains("kind") || !oj["kind"].is_string() || !oj.contains("center_mm") || !oj["center_mm"].is_array() || oj["center_mm"].size() != 3u ||
            !oj.contains("half_extents_mm") || !oj["half_extents_mm"].is_array() || oj["half_extents_mm"].size() != 3u ||
            !oj.contains("quat_wxyz") || !oj["quat_wxyz"].is_array() || oj["quat_wxyz"].size() != 4u) return CollisionVerdict::SCENE_PARSE_ERROR;
        SceneObbInBase obb{oj["obstacle_id"].get<std::string>(), oj["kind"].get<std::string>()};
        const std::string oframe = oj["frame_id"].get<std::string>();
        if (!IsSafeCatalogId(obb.obstacle_id) || std::any_of(next.obstacles_base.begin(), next.obstacles_base.end(), [&](const auto& x) { return x.obstacle_id == obb.obstacle_id; }) ||
            (obb.kind != "table" && obb.kind != "fixture" && obb.kind != "workpiece" && obb.kind != "keepout")) return CollisionVerdict::SCENE_PARSE_ERROR;
        std::array<double, 3> c_loc{}; std::array<double, 4> qw{};
        for (std::size_t k = 0; k < 3u; ++k) {
            if (!oj["center_mm"][k].is_number() || !oj["half_extents_mm"][k].is_number()) return CollisionVerdict::SCENE_PARSE_ERROR;
            c_loc[k] = oj["center_mm"][k].get<double>(); obb.half_extents_mm[k] = oj["half_extents_mm"][k].get<double>();
            if (!std::isfinite(obb.half_extents_mm[k]) || obb.half_extents_mm[k] <= 0.0 || obb.half_extents_mm[k] > detail::kMaxHalfExtMm) return CollisionVerdict::SCENE_PARSE_ERROR;
        }
        if (!detail::BoundedPt(c_loc)) return CollisionVerdict::SCENE_PARSE_ERROR;
        for (std::size_t k = 0; k < 4u; ++k) { if (!oj["quat_wxyz"][k].is_number()) return CollisionVerdict::SCENE_PARSE_ERROR; qw[k] = oj["quat_wxyz"][k].get<double>(); }
        std::array<double, 9> r_loc{}; std::array<double, 16> t_bf{};
        if (!QuatToRot3x3(qw, r_loc) || !resolve_base(oframe, t_bf)) return CollisionVerdict::SCENE_PARSE_ERROR;
        for (int r = 0; r < 3; ++r) {
            obb.center_base_mm[static_cast<std::size_t>(r)] = t_bf[static_cast<std::size_t>(4 * r + 3)] + t_bf[static_cast<std::size_t>(4 * r)] * c_loc[0] + t_bf[static_cast<std::size_t>(4 * r + 1)] * c_loc[1] + t_bf[static_cast<std::size_t>(4 * r + 2)] * c_loc[2];
            for (int c = 0; c < 3; ++c)
                obb.rot_base_from_local[static_cast<std::size_t>(3 * r + c)] = t_bf[static_cast<std::size_t>(4 * r)] * r_loc[static_cast<std::size_t>(c)] + t_bf[static_cast<std::size_t>(4 * r + 1)] * r_loc[static_cast<std::size_t>(3 + c)] + t_bf[static_cast<std::size_t>(4 * r + 2)] * r_loc[static_cast<std::size_t>(6 + c)];
        }
        if (!detail::BoundedPt(obb.center_base_mm) || !detail::ValidRot3x3(obb.rot_base_from_local)) return CollisionVerdict::SCENE_PARSE_ERROR;
        next.obstacles_base.push_back(std::move(obb));
    }
    out_scene = std::move(next);
    return CollisionVerdict::CLEAR;
}

}  // namespace robotcontroller::planning

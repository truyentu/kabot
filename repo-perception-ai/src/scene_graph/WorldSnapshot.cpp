#include "robotperception/scene_graph/WorldSnapshot.hpp"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <cmath>
#include <utility>

namespace robotperception::contracts {
namespace {
bool IsDosDeviceName(const std::string& s) noexcept {
    if (s.size() != 3u && s.size() != 4u) return false;
    std::string u = s;
    for (char& c : u) if (c >= 'a' && c <= 'z') c = static_cast<char>(c - 32);
    if (u.size() == 3u) return u == "CON" || u == "PRN" || u == "AUX" || u == "NUL";
    return (u.compare(0, 3, "COM") == 0 || u.compare(0, 3, "LPT") == 0) && u[3] >= '1' && u[3] <= '9';
}
}  // namespace

const char* ToString(PerceptionStatus status) noexcept {
    static const char* const kNames[] = {
        "OK", "INVALID_ARGUMENT", "PARSE_ERROR", "UNSUPPORTED_VERSION",
        "MISSING_OR_INVALID_UNITS", "INVALID_FRAME_GRAPH", "INVALID_TRANSFORM",
        "INVALID_OBB", "STALE_SNAPSHOT", "INSUFFICIENT_INLIERS", "OUTLIER_DOMINATED", "IO_ERROR"};
    return static_cast<unsigned>(status) < 12u ? kNames[static_cast<unsigned>(status)] : "UNKNOWN";
}

bool IsSafePerceptionId(const std::string& s) noexcept {
    if (s.empty() || s.size() > 128u || IsDosDeviceName(s)) return false;
    for (unsigned char c : s) {
        if (!((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
              (c >= '0' && c <= '9') || c == '_' || c == '-')) return false;
    }
    return true;
}

bool IsValidUtf8NoNul(const std::string& s) noexcept {
    if (s.empty()) return false;
    const auto* b = reinterpret_cast<const unsigned char*>(s.data());
    for (std::size_t i = 0, n = s.size(); i < n;) {
        const unsigned char c0 = b[i];
        if (c0 == 0u) return false;
        if (c0 < 0x80u) { ++i; continue; }
        if (c0 >= 0xC2u && c0 <= 0xDFu) {
            if (i + 1u >= n || (b[i + 1u] & 0xC0u) != 0x80u) return false;
            i += 2u;
        } else if (c0 >= 0xE0u && c0 <= 0xEFu) {
            if (i + 2u >= n) return false;
            const unsigned char c1 = b[i + 1u], c2 = b[i + 2u];
            if ((c1 & 0xC0u) != 0x80u || (c2 & 0xC0u) != 0x80u ||
                (c0 == 0xE0u && c1 < 0xA0u) || (c0 == 0xEDu && c1 >= 0xA0u)) return false;
            i += 3u;
        } else if (c0 >= 0xF0u && c0 <= 0xF4u) {
            if (i + 3u >= n) return false;
            const unsigned char c1 = b[i + 1u], c2 = b[i + 2u], c3 = b[i + 3u];
            if ((c1 & 0xC0u) != 0x80u || (c2 & 0xC0u) != 0x80u || (c3 & 0xC0u) != 0x80u ||
                (c0 == 0xF0u && c1 < 0x90u) || (c0 == 0xF4u && c1 > 0x8Fu)) return false;
            i += 4u;
        } else {
            return false;
        }
    }
    return true;
}
}  // namespace robotperception::contracts

namespace robotperception::scene_graph {
namespace {
constexpr double kMaxCoordMm = 1.0e6;
constexpr double kMaxHalfExtentMm = 20000.0;

constexpr std::array<double, 16> IdentitySE3() noexcept {
    return {1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0,
            0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0};
}

bool IsAllowedObstacleKind(const std::string& k) noexcept {
    return k == "table" || k == "fixture" || k == "workpiece" || k == "keepout";
}

std::array<double, 9> MultiplyRot3x3(const std::array<double, 9>& a, const std::array<double, 9>& b) noexcept {
    std::array<double, 9> c{};
    for (std::size_t r = 0; r < 3u; ++r)
        for (std::size_t col = 0; col < 3u; ++col)
            c[r * 3u + col] = a[r * 3u + 0u] * b[0u * 3u + col] + a[r * 3u + 1u] * b[1u * 3u + col] + a[r * 3u + 2u] * b[2u * 3u + col];
    return c;
}
bool ReqStr(const nlohmann::json& j, const char* k, std::string& out) {
    const auto it = j.find(k); return it != j.end() && it->is_string() && (out = it->get<std::string>(), true);
}
bool ReqUint64(const nlohmann::json& j, const char* k, uint64_t& out) noexcept {
    const auto it = j.find(k);
    if (it == j.end() || !it->is_number_integer()) return false;
    if (it->is_number_unsigned()) { out = it->get<uint64_t>(); return true; }
    const int64_t sv = it->get<int64_t>(); return sv >= 0 && (out = static_cast<uint64_t>(sv), true);
}

template <std::size_t N>
bool ReqFiniteArr(const nlohmann::json& j, const char* k, std::array<double, N>& out) noexcept {
    const auto it = j.find(k);
    if (it == j.end() || !it->is_array() || it->size() != N) return false;
    for (std::size_t i = 0; i < N; ++i) {
        if (!(*it)[i].is_number()) return false;
        const double v = (*it)[i].get<double>();
        if (!std::isfinite(v)) return false;
        out[i] = (v == 0.0) ? 0.0 : v;
    }
    return true;
}

bool ParseTransform16(const nlohmann::json& obj, std::array<double, 16>& out) noexcept {
    if (ReqFiniteArr<16>(obj, "transform_parent_to_frame", out)) return true;
    const auto it = obj.find("transform_parent_to_frame");
    if (it == obj.end() || !it->is_array() || it->size() != 4u) return false;
    for (std::size_t r = 0; r < 4u; ++r) {
        if (!(*it)[r].is_array() || (*it)[r].size() != 4u) return false;
        for (std::size_t c = 0; c < 4u; ++c) {
            if (!(*it)[r][c].is_number()) return false;
            const double v = (*it)[r][c].get<double>();
            if (!std::isfinite(v)) return false;
            out[r * 4u + c] = (v == 0.0) ? 0.0 : v;
        }
    }
    return true;
}

const contracts::FrameEdge* FindEdge(const std::vector<contracts::FrameEdge>& frames,
                                     const std::string& frame_id) noexcept {
    for (const auto& e : frames) if (e.frame_id == frame_id) return &e;
    return nullptr;
}
}  // namespace

std::array<double, 16> MultiplySE3(const std::array<double, 16>& a, const std::array<double, 16>& b) noexcept {
    std::array<double, 16> c{};
    for (std::size_t r = 0; r < 4u; ++r) {
        for (std::size_t col = 0; col < 4u; ++col) {
            c[r * 4u + col] = a[r * 4u + 0u] * b[0u * 4u + col] + a[r * 4u + 1u] * b[1u * 4u + col] +
                              a[r * 4u + 2u] * b[2u * 4u + col] + a[r * 4u + 3u] * b[3u * 4u + col];
        }
    }
    return c;
}

std::array<double, 3> TransformPointSE3(const std::array<double, 16>& tf,
                                        const std::array<double, 3>& pt_mm) noexcept {
    return {tf[0] * pt_mm[0] + tf[1] * pt_mm[1] + tf[2] * pt_mm[2] + tf[3],
            tf[4] * pt_mm[0] + tf[5] * pt_mm[1] + tf[6] * pt_mm[2] + tf[7],
            tf[8] * pt_mm[0] + tf[9] * pt_mm[1] + tf[10] * pt_mm[2] + tf[11]};
}

bool VerifyRigidTransformSE3(const std::array<double, 16>& tf,
                             std::array<double, 16>& out_inv,
                             double& out_max_err) noexcept {
    out_inv = {};
    out_max_err = 1.0;
    for (double v : tf) if (!std::isfinite(v)) return false;
    if (std::hypot(tf[3], std::hypot(tf[7], tf[11])) > kMaxCoordMm ||
        std::fabs(tf[12]) > 1e-9 || std::fabs(tf[13]) > 1e-9 ||
        std::fabs(tf[14]) > 1e-9 || std::fabs(tf[15] - 1.0) > 1e-9) return false;
    for (std::size_t i = 0; i < 3u; ++i) {
        for (std::size_t j = 0; j < 3u; ++j) {
            const double dot = tf[0u * 4u + i] * tf[0u * 4u + j] +
                               tf[1u * 4u + i] * tf[1u * 4u + j] +
                               tf[2u * 4u + i] * tf[2u * 4u + j];
            if (!std::isfinite(dot) || std::fabs(dot - (i == j ? 1.0 : 0.0)) > 1e-6) return false;
        }
    }
    const double det = tf[0] * (tf[5] * tf[10] - tf[6] * tf[9]) -
                       tf[1] * (tf[4] * tf[10] - tf[6] * tf[8]) +
                       tf[2] * (tf[4] * tf[9] - tf[5] * tf[8]);
    if (!std::isfinite(det) || std::fabs(det - 1.0) > 1e-6) return false;
    out_inv = {tf[0], tf[4], tf[8],  -(tf[0] * tf[3] + tf[4] * tf[7] + tf[8] * tf[11]),
               tf[1], tf[5], tf[9],  -(tf[1] * tf[3] + tf[5] * tf[7] + tf[9] * tf[11]),
               tf[2], tf[6], tf[10], -(tf[2] * tf[3] + tf[6] * tf[7] + tf[10] * tf[11]),
               0.0,   0.0,   0.0,    1.0};
    const auto p1 = MultiplySE3(tf, out_inv);
    const auto p2 = MultiplySE3(out_inv, tf);
    double max_e = 0.0;
    for (std::size_t r = 0; r < 4u; ++r) {
        for (std::size_t c = 0; c < 4u; ++c) {
            const double exp_v = (r == c) ? 1.0 : 0.0;
            const double e1 = std::fabs(p1[r * 4u + c] - exp_v);
            const double e2 = std::fabs(p2[r * 4u + c] - exp_v);
            if (!std::isfinite(e1) || !std::isfinite(e2)) return false;
            max_e = std::max(max_e, std::max(e1, e2));
        }
    }
    out_max_err = max_e;
    return max_e <= 1e-6;
}

bool QuatWxyzToRotation3x3(const std::array<double, 4>& q, std::array<double, 9>& out_rot) noexcept {
    out_rot = {};
    for (double v : q) if (!std::isfinite(v)) return false;
    const double n = std::hypot(std::hypot(q[0], q[1]), std::hypot(q[2], q[3]));
    if (!std::isfinite(n) || std::fabs(n - 1.0) > 1e-3) return false;
    const double w = q[0] / n, x = q[1] / n, y = q[2] / n, z = q[3] / n;
    out_rot = {1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z),       2.0 * (x * z + w * y),
               2.0 * (x * y + w * z),       1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x),
               2.0 * (x * z - w * y),       2.0 * (y * z + w * x),       1.0 - 2.0 * (x * x + y * y)};
    return true;
}

std::array<double, 4> Rotation3x3ToQuatWxyz(const std::array<double, 9>& r) noexcept {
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
    const double n = std::hypot(std::hypot(qw, qx), std::hypot(qy, qz));
    return (std::isfinite(n) && n > 1e-12) ? std::array<double, 4>{qw / n, qx / n, qy / n, qz / n}
                                            : std::array<double, 4>{1.0, 0.0, 0.0, 0.0};
}

contracts::PerceptionStatus WorldSnapshot::BuildValidated(
    uint64_t ts_ns, uint64_t scene_revision, std::string producer,
    std::vector<contracts::FrameEdge> frames,
    std::vector<contracts::OrientedBoxObstacle> obstacles,
    WorldSnapshot& out) {
    using contracts::PerceptionStatus;
    if (ts_ns == 0ULL || scene_revision == 0ULL || !contracts::IsSafePerceptionId(producer) ||
        frames.size() > kMaxFrames || obstacles.size() > kMaxObstacles) {
        return PerceptionStatus::INVALID_ARGUMENT;
    }
    for (std::size_t i = 0; i < frames.size(); ++i) {
        const auto& f = frames[i];
        if (!contracts::IsSafePerceptionId(f.frame_id) || !contracts::IsSafePerceptionId(f.parent_id) ||
            f.frame_id == "base" || f.frame_id == f.parent_id) {
            return PerceptionStatus::INVALID_FRAME_GRAPH;
        }
        for (std::size_t j = 0; j < i; ++j) {
            if (frames[j].frame_id == f.frame_id) return PerceptionStatus::INVALID_FRAME_GRAPH;
        }
        std::array<double, 16> inv{};
        double err = 1.0;
        if (!VerifyRigidTransformSE3(f.transform_parent_to_frame, inv, err)) {
            return PerceptionStatus::INVALID_TRANSFORM;
        }
    }
    for (const auto& f : frames) {
        std::string cur = f.frame_id;
        std::size_t hops = 0;
        while (cur != "base") {
            const auto* edge = FindEdge(frames, cur);
            if (edge == nullptr || ++hops > frames.size()) return PerceptionStatus::INVALID_FRAME_GRAPH;
            cur = edge->parent_id;
        }
    }
    for (std::size_t i = 0; i < obstacles.size(); ++i) {
        auto& ob = obstacles[i];
        if (!contracts::IsSafePerceptionId(ob.obstacle_id) || !contracts::IsSafePerceptionId(ob.frame_id) ||
            !IsAllowedObstacleKind(ob.kind)) return PerceptionStatus::INVALID_OBB;
        if (ob.frame_id != "base" && FindEdge(frames, ob.frame_id) == nullptr) {
            return PerceptionStatus::INVALID_FRAME_GRAPH;
        }
        for (std::size_t j = 0; j < i; ++j) {
            if (obstacles[j].obstacle_id == ob.obstacle_id) return PerceptionStatus::INVALID_OBB;
        }
        if (std::hypot(ob.center_mm[0], std::hypot(ob.center_mm[1], ob.center_mm[2])) > kMaxCoordMm) {
            return PerceptionStatus::INVALID_OBB;
        }
        for (double c : ob.center_mm) if (!std::isfinite(c)) return PerceptionStatus::INVALID_OBB;
        for (double he : ob.half_extents_mm) {
            if (!std::isfinite(he) || he <= 0.0 || he > kMaxHalfExtentMm) return PerceptionStatus::INVALID_OBB;
        }
        std::array<double, 9> r_tmp{};
        if (!QuatWxyzToRotation3x3(ob.quat_wxyz, r_tmp)) return PerceptionStatus::INVALID_OBB;
        const double qn = std::hypot(std::hypot(ob.quat_wxyz[0], ob.quat_wxyz[1]),
                                     std::hypot(ob.quat_wxyz[2], ob.quat_wxyz[3]));
        for (double& qv : ob.quat_wxyz) qv /= qn;
    }
    WorldSnapshot cand{};
    cand.ts_ns_ = ts_ns;
    cand.scene_revision_ = scene_revision;
    cand.producer_ = std::move(producer);
    cand.frames_ = std::move(frames);
    cand.obstacles_ = std::move(obstacles);
    cand.valid_ = true;
    out = std::move(cand);
    return PerceptionStatus::OK;
}

contracts::PerceptionStatus WorldSnapshot::CheckFreshness(uint64_t now_ns, uint64_t max_age_ns) const noexcept {
    if (!valid_ || ts_ns_ == 0ULL || now_ns == 0ULL || max_age_ns == 0ULL ||
        now_ns < ts_ns_ || (now_ns - ts_ns_) > max_age_ns) {
        return contracts::PerceptionStatus::STALE_SNAPSHOT;
    }
    return contracts::PerceptionStatus::OK;
}

bool WorldSnapshot::ResolveTransformFromBase(const std::string& target_frame_id,
                                             std::array<double, 16>& out_T_base_target) const noexcept {
    if (!valid_ || !contracts::IsSafePerceptionId(target_frame_id)) return false;
    if (target_frame_id == "base") { out_T_base_target = IdentitySE3(); return true; }
    std::array<double, 16> acc = IdentitySE3();
    std::string cur = target_frame_id;
    std::size_t hops = 0;
    while (cur != "base") {
        const auto* edge = FindEdge(frames_, cur);
        if (edge == nullptr || ++hops > frames_.size()) return false;
        acc = MultiplySE3(edge->transform_parent_to_frame, acc);
        cur = edge->parent_id;
    }
    out_T_base_target = acc;
    return true;
}

bool WorldSnapshot::ResolveObstacleInBase(std::size_t idx,
                                          contracts::OrientedBoxObstacle& out_base_obb) const noexcept {
    if (!valid_ || idx >= obstacles_.size()) return false;
    const auto& ob = obstacles_[idx];
    std::array<double, 16> t_base_f{};
    std::array<double, 9> r_local{};
    if (!ResolveTransformFromBase(ob.frame_id, t_base_f) || !QuatWxyzToRotation3x3(ob.quat_wxyz, r_local)) {
        return false;
    }
    const std::array<double, 9> r_frame{t_base_f[0], t_base_f[1], t_base_f[2],
                                        t_base_f[4], t_base_f[5], t_base_f[6],
                                        t_base_f[8], t_base_f[9], t_base_f[10]};
    out_base_obb = ob;
    out_base_obb.frame_id = "base";
    out_base_obb.center_mm = TransformPointSE3(t_base_f, ob.center_mm);
    out_base_obb.quat_wxyz = Rotation3x3ToQuatWxyz(MultiplyRot3x3(r_frame, r_local));
    return true;
}

std::string WorldSnapshot::ToJsonString() const {
    if (!valid_) return {};
    nlohmann::json f_arr = nlohmann::json::array();
    for (const auto& f : frames_) {
        f_arr.push_back({{"frame_id", f.frame_id}, {"parent_id", f.parent_id},
                         {"transform_parent_to_frame", f.transform_parent_to_frame}});
    }
    nlohmann::json o_arr = nlohmann::json::array();
    for (const auto& o : obstacles_) {
        o_arr.push_back({{"obstacle_id", o.obstacle_id}, {"frame_id", o.frame_id}, {"kind", o.kind},
                         {"center_mm", o.center_mm}, {"half_extents_mm", o.half_extents_mm},
                         {"quat_wxyz", o.quat_wxyz}});
    }
    return nlohmann::json{
        {"schema_version", contracts::kWorldSnapshotSchema},
        {"ts_ns", ts_ns_},
        {"scene_revision", scene_revision_},
        {"producer", producer_},
        {"units", {{"length", "mm"}, {"angle", "rad"}}},
        {"frames", std::move(f_arr)},
        {"obstacles", std::move(o_arr)}}.dump(-1, ' ', false, nlohmann::json::error_handler_t::replace);
}

contracts::PerceptionStatus WorldSnapshot::FromJsonString(const std::string& json_utf8, WorldSnapshot& out) {
    using contracts::PerceptionStatus;
    if (json_utf8.empty() || json_utf8.size() > kMaxJsonBytes || !contracts::IsValidUtf8NoNul(json_utf8)) {
        return PerceptionStatus::PARSE_ERROR;
    }
    std::size_t off = 0;
    if (json_utf8.size() >= 3u && static_cast<unsigned char>(json_utf8[0]) == 0xEFu &&
        static_cast<unsigned char>(json_utf8[1]) == 0xBBu && static_cast<unsigned char>(json_utf8[2]) == 0xBFu) {
        off = 3u;
    }
    const auto j = nlohmann::json::parse(json_utf8.begin() + static_cast<std::ptrdiff_t>(off), json_utf8.end(), nullptr, false);
    if (j.is_discarded() || !j.is_object()) return PerceptionStatus::PARSE_ERROR;
    std::string schema_ver;
    if (!ReqStr(j, "schema_version", schema_ver)) return PerceptionStatus::PARSE_ERROR;
    if (schema_ver != contracts::kWorldSnapshotSchema) return PerceptionStatus::UNSUPPORTED_VERSION;

    const auto u_it = j.find("units");
    std::string len_u, ang_u;
    if (u_it == j.end() || !u_it->is_object() ||
        !ReqStr(*u_it, "length", len_u) || !ReqStr(*u_it, "angle", ang_u) ||
        len_u != "mm" || ang_u != "rad") {
        return PerceptionStatus::MISSING_OR_INVALID_UNITS;
    }
    uint64_t ts_ns = 0, rev = 0;
    std::string producer;
    if (!ReqUint64(j, "ts_ns", ts_ns) || !ReqUint64(j, "scene_revision", rev) || !ReqStr(j, "producer", producer)) {
        return PerceptionStatus::PARSE_ERROR;
    }
    const auto f_it = j.find("frames");
    const auto o_it = j.find("obstacles");
    if (f_it == j.end() || !f_it->is_array() || o_it == j.end() || !o_it->is_array()) {
        return PerceptionStatus::PARSE_ERROR;
    }
    if (f_it->size() > kMaxFrames || o_it->size() > kMaxObstacles) return PerceptionStatus::INVALID_ARGUMENT;

    std::vector<contracts::FrameEdge> frames;
    frames.reserve(f_it->size());
    for (const auto& fj : *f_it) {
        if (!fj.is_object()) return PerceptionStatus::PARSE_ERROR;
        contracts::FrameEdge fe{};
        if (!ReqStr(fj, "frame_id", fe.frame_id) || !ReqStr(fj, "parent_id", fe.parent_id) ||
            !ParseTransform16(fj, fe.transform_parent_to_frame)) {
            return PerceptionStatus::PARSE_ERROR;
        }
        frames.push_back(std::move(fe));
    }
    std::vector<contracts::OrientedBoxObstacle> obstacles;
    obstacles.reserve(o_it->size());
    for (const auto& oj : *o_it) {
        if (!oj.is_object()) return PerceptionStatus::PARSE_ERROR;
        contracts::OrientedBoxObstacle ob{};
        if (!ReqStr(oj, "obstacle_id", ob.obstacle_id) || !ReqStr(oj, "frame_id", ob.frame_id) ||
            !ReqStr(oj, "kind", ob.kind) || !ReqFiniteArr<3>(oj, "center_mm", ob.center_mm) ||
            !ReqFiniteArr<3>(oj, "half_extents_mm", ob.half_extents_mm) ||
            !ReqFiniteArr<4>(oj, "quat_wxyz", ob.quat_wxyz)) {
            return PerceptionStatus::PARSE_ERROR;
        }
        obstacles.push_back(std::move(ob));
    }
    return BuildValidated(ts_ns, rev, std::move(producer), std::move(frames), std::move(obstacles), out);
}

}  // namespace robotperception::scene_graph

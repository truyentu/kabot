#include "robotcontroller/adapters/WeldJobAdapter.hpp"
#include "robotcontroller/planning/ToolCatalogRegistry.hpp"
#include <nlohmann/json.hpp>
#include <robotcore/kinematics/AnalyticalPieperIK.hpp>
#include <algorithm>
#include <cmath>
#include <fstream>
#include <set>

namespace robotcontroller::adapters {
namespace {
constexpr std::uintmax_t kMaxWeldJobBytes = 1048576ULL;
constexpr double kMaxCoordMm = 1.0e6;

bool IsValidUtf8NoNul(const std::string& s) noexcept {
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
            if ((c1 & 0xC0u) != 0x80u || (c2 & 0xC0u) != 0x80u || (c0 == 0xE0u && c1 < 0xA0u) || (c0 == 0xEDu && c1 >= 0xA0u)) return false;
            i += 3u;
        } else if (c0 >= 0xF0u && c0 <= 0xF4u) {
            if (i + 3u >= n) return false;
            const unsigned char c1 = b[i + 1u], c2 = b[i + 2u], c3 = b[i + 3u];
            if ((c1 & 0xC0u) != 0x80u || (c2 & 0xC0u) != 0x80u || (c3 & 0xC0u) != 0x80u ||
                (c0 == 0xF0u && c1 < 0x90u) || (c0 == 0xF4u && c1 > 0x8Fu)) return false;
            i += 4u;
        } else { return false; }
    }
    return true;
}
std::array<double, 16> Mul4x4(const std::array<double, 16>& a, const std::array<double, 16>& b) noexcept {
    std::array<double, 16> c{};
    for (std::size_t r = 0; r < 4; ++r)
        for (std::size_t col = 0; col < 4; ++col)
            c[r * 4 + col] = a[r * 4 + 0] * b[0 * 4 + col] + a[r * 4 + 1] * b[1 * 4 + col] +
                             a[r * 4 + 2] * b[2 * 4 + col] + a[r * 4 + 3] * b[3 * 4 + col];
    return c;
}
std::array<double, 4> RotToUnitQuatWxyz(const std::array<double, 16>& tf) noexcept {
    const double r00 = tf[0], r01 = tf[1], r02 = tf[2], r10 = tf[4], r11 = tf[5], r12 = tf[6], r20 = tf[8], r21 = tf[9], r22 = tf[10];
    const double tr = r00 + r11 + r22;
    double qw = 1.0, qx = 0.0, qy = 0.0, qz = 0.0;
    if (tr > 0.0) {
        const double s = 0.5 / std::sqrt(tr + 1.0);
        qw = 0.25 / s; qx = (r21 - r12) * s; qy = (r02 - r20) * s; qz = (r10 - r01) * s;
    } else if (r00 > r11 && r00 > r22) {
        const double s = 2.0 * std::sqrt(1.0 + r00 - r11 - r22);
        qw = (r21 - r12) / s; qx = 0.25 * s; qy = (r01 + r10) / s; qz = (r02 + r20) / s;
    } else if (r11 > r22) {
        const double s = 2.0 * std::sqrt(1.0 + r11 - r00 - r22);
        qw = (r02 - r20) / s; qx = (r01 + r10) / s; qy = 0.25 * s; qz = (r12 + r21) / s;
    } else {
        const double s = 2.0 * std::sqrt(1.0 + r22 - r00 - r11);
        qw = (r10 - r01) / s; qx = (r02 + r20) / s; qy = (r12 + r21) / s; qz = 0.25 * s;
    }
    const double n = std::hypot(std::hypot(qw, qx), std::hypot(qy, qz));
    return (n > 1e-12) ? std::array<double, 4>{qw / n, qx / n, qy / n, qz / n} : std::array<double, 4>{1, 0, 0, 0};
}
bool ReqStr(const nlohmann::json& j, const char* k, std::string& out) {
    const auto it = j.find(k);
    if (it == j.end() || !it->is_string()) return false;
    out = it->get<std::string>(); return true;
}
bool ReqBool(const nlohmann::json& j, const char* k, bool& out) noexcept {
    const auto it = j.find(k);
    if (it == j.end() || !it->is_boolean()) return false;
    out = it->get<bool>(); return true;
}
bool ReqFinite(const nlohmann::json& j, const char* k, double& out) noexcept {
    const auto it = j.find(k);
    if (it == j.end() || !it->is_number()) return false;
    out = it->get<double>(); return std::isfinite(out);
}
template <std::size_t N>
bool ReqFiniteArr(const nlohmann::json& j, const char* k, std::array<double, N>& out) noexcept {
    const auto it = j.find(k);
    if (it == j.end() || !it->is_array() || it->size() != N) return false;
    for (std::size_t i = 0; i < N; ++i) {
        if (!(*it)[i].is_number()) return false;
        out[i] = (*it)[i].get<double>();
        if (!std::isfinite(out[i])) return false;
    }
    return true;
}
bool ParseTransform4x4(const nlohmann::json& wf, std::array<double, 16>& out) noexcept {
    if (ReqFiniteArr<16>(wf, "transform_parent_to_frame", out)) return true;
    const auto it = wf.find("transform_parent_to_frame");
    if (it == wf.end() || !it->is_array() || it->size() != 4u) return false;
    for (std::size_t r = 0; r < 4u; ++r) {
        if (!(*it)[r].is_array() || (*it)[r].size() != 4u) return false;
        for (std::size_t c = 0; c < 4u; ++c) {
            if (!(*it)[r][c].is_number()) return false;
            out[r * 4u + c] = (*it)[r][c].get<double>();
            if (!std::isfinite(out[r * 4u + c])) return false;
        }
    }
    return true;
}
WeldJobImportStatus Fail(ConvertedWeldJob& out, WeldJobImportStatus st, const char* msg) {
    out = {}; out.diagnostic = msg; return st;
}
bool ParseWeaveOwnershipToken(const std::string& s, WeaveOwnership& out) noexcept {
    if (s == "none") { out = WeaveOwnership::NONE; return true; }
    if (s == "upstream_preexpanded") { out = WeaveOwnership::UPSTREAM_PREEXPANDED; return true; }
    if (s == "controller_parametric") { out = WeaveOwnership::CONTROLLER_PARAMETRIC; return true; }
    return false;
}
}  // namespace

const char* ToString(WeldJobImportStatus s) noexcept {
    static const char* const k[] = {"OK", "IO_ERROR", "PARSE_ERROR", "UNSUPPORTED_VERSION", "INVALID_PROVENANCE",
        "MISSING_OR_INVALID_UNITS", "UNSUPPORTED_FRAME", "INVALID_TRANSFORM", "SEAM_NOT_ACCEPTED",
        "INVALID_TORCH_PATH", "INVALID_ORIENTATION", "UNSUPPORTED_EXTERNAL_AXES", "SAFETY_LIMIT_EXCEEDED",
        "ROBOT_OR_TOOL_MISMATCH", "CONFLICTING_WEAVE_OWNERSHIP"};
    return static_cast<unsigned>(s) < 15u ? k[static_cast<unsigned>(s)] : "UNKNOWN";
}

const char* ToString(WeaveOwnership ownership) noexcept {
    static const char* const k[] = {"unspecified", "none", "upstream_preexpanded", "controller_parametric"};
    return static_cast<unsigned>(ownership) < 4u ? k[static_cast<unsigned>(ownership)] : "unspecified";
}

bool VerifyRigidTransformAndInverse(const std::array<double, 16>& t, std::array<double, 16>& out_inv, double& out_max_err) noexcept {
    out_inv = {}; out_max_err = 1.0;
    for (double v : t) if (!std::isfinite(v)) return false;
    if (std::hypot(t[3], std::hypot(t[7], t[11])) > kMaxCoordMm ||
        std::fabs(t[12]) > 1e-9 || std::fabs(t[13]) > 1e-9 || std::fabs(t[14]) > 1e-9 || std::fabs(t[15] - 1.0) > 1e-9) return false;
    for (std::size_t i = 0; i < 3; ++i) {
        for (std::size_t j = 0; j < 3; ++j) {
            const double dot = t[0 * 4 + i] * t[0 * 4 + j] + t[1 * 4 + i] * t[1 * 4 + j] + t[2 * 4 + i] * t[2 * 4 + j];
            if (!std::isfinite(dot) || std::fabs(dot - (i == j ? 1.0 : 0.0)) > 1e-6) return false;
        }
    }
    const double det = t[0] * (t[5] * t[10] - t[6] * t[9]) - t[1] * (t[4] * t[10] - t[6] * t[8]) + t[2] * (t[4] * t[9] - t[5] * t[8]);
    if (!std::isfinite(det) || std::fabs(det - 1.0) > 1e-6) return false;
    out_inv = {t[0], t[4], t[8],  -(t[0] * t[3] + t[4] * t[7] + t[8] * t[11]),
               t[1], t[5], t[9],  -(t[1] * t[3] + t[5] * t[7] + t[9] * t[11]),
               t[2], t[6], t[10], -(t[2] * t[3] + t[6] * t[7] + t[10] * t[11]),
               0.0,  0.0,  0.0,   1.0};
    const auto p1 = Mul4x4(t, out_inv), p2 = Mul4x4(out_inv, t);
    double max_e = 0.0;
    for (std::size_t r = 0; r < 4; ++r) {
        for (std::size_t c = 0; c < 4; ++c) {
            const double exp_v = (r == c) ? 1.0 : 0.0;
            const double e1 = std::fabs(p1[r * 4 + c] - exp_v), e2 = std::fabs(p2[r * 4 + c] - exp_v);
            if (!std::isfinite(e1) || !std::isfinite(e2)) return false;
            max_e = std::max(max_e, std::max(e1, e2));
        }
    }
    out_max_err = max_e;
    return max_e <= 1e-6;
}

WeldJobImportStatus ImportCypWeldJobJson(const std::string& json_utf8, const std::string& target_robot_name,
                                         const std::string& expected_tcp_id, const robotcore::safety::SafetyConfig& safety_cfg,
                                         const welding::WeaveConfig& weave, bool is_t1_dry_run, ConvertedWeldJob& out_job) {
    if (target_robot_name.empty() || !planning::IsSafeCatalogId(expected_tcp_id)) {
        return Fail(out_job, WeldJobImportStatus::ROBOT_OR_TOOL_MISMATCH, "Invalid target robot or expected TCP id");
    }
    if (json_utf8.empty() || json_utf8.size() > kMaxWeldJobBytes || !IsValidUtf8NoNul(json_utf8)) {
        return Fail(out_job, WeldJobImportStatus::PARSE_ERROR, "Empty, oversized (>1 MiB), or invalid UTF-8 JSON payload");
    }
    bool dup_or_deep = false;
    std::vector<std::set<std::string>> key_stack;
    const auto j = nlohmann::json::parse(
        json_utf8,
        [&](int, nlohmann::json::parse_event_t ev, nlohmann::json& parsed) {
            if (ev == nlohmann::json::parse_event_t::object_start) {
                if (key_stack.size() >= 64u) dup_or_deep = true;
                key_stack.emplace_back();
            } else if (ev == nlohmann::json::parse_event_t::key) {
                if (key_stack.empty() || !parsed.is_string() ||
                    !key_stack.back().insert(parsed.get_ref<const std::string&>()).second) dup_or_deep = true;
            } else if (ev == nlohmann::json::parse_event_t::object_end && !key_stack.empty()) {
                key_stack.pop_back();
            }
            return true;
        },
        false);
    if (dup_or_deep || !j.is_object()) return Fail(out_job, WeldJobImportStatus::PARSE_ERROR, "Malformed JSON, duplicate key, or non-object root");
    std::string schema_ver, job_id;
    if (!ReqStr(j, "schema_version", schema_ver)) return Fail(out_job, WeldJobImportStatus::PARSE_ERROR, "Missing string schema_version");
    if (schema_ver != "weld-job/0.1") return Fail(out_job, WeldJobImportStatus::UNSUPPORTED_VERSION, "Unsupported weld-job schema_version");
    if (!ReqStr(j, "job_id", job_id) || !planning::IsSafeCatalogId(job_id)) return Fail(out_job, WeldJobImportStatus::PARSE_ERROR, "Invalid job_id");
    WeldProvenanceInfo prov{};
    const auto sp_it = j.find("source_provenance");
    if (sp_it == j.end() || !sp_it->is_object() ||
        !ReqStr(*sp_it, "project_id", prov.project_id) || prov.project_id.empty() ||
        !ReqStr(*sp_it, "scan_asset_id", prov.scan_asset_id) || prov.scan_asset_id.empty() ||
        !ReqStr(*sp_it, "producer", prov.producer) || prov.producer.empty() ||
        !ReqStr(*sp_it, "content_hash", prov.content_hash) || prov.content_hash.empty() ||
        !sp_it->contains("scan_revision") || !(*sp_it)["scan_revision"].is_number_unsigned()) {
        return Fail(out_job, WeldJobImportStatus::INVALID_PROVENANCE, "Missing or invalid source_provenance");
    }
    prov.scan_revision = (*sp_it)["scan_revision"].get<uint64_t>();
    if (sp_it->contains("producer_version") && !ReqStr(*sp_it, "producer_version", prov.producer_version)) {
        return Fail(out_job, WeldJobImportStatus::INVALID_PROVENANCE, "Invalid producer_version type");
    }
    std::string len_u, ang_u, feed_u;
    const auto u_it = j.find("units");
    if (u_it == j.end() || !u_it->is_object() || !ReqStr(*u_it, "length", len_u) || !ReqStr(*u_it, "angle", ang_u) ||
        !ReqStr(*u_it, "feed", feed_u) || len_u != "mm" || ang_u != "rad" || feed_u != "mm_s") {
        return Fail(out_job, WeldJobImportStatus::MISSING_OR_INVALID_UNITS, "Explicit units mm/rad/mm_s are required");
    }
    std::string wp_parent;
    const auto wf_it = j.find("workpiece_frame");
    if (wf_it == j.end() || !wf_it->is_object() || !ReqStr(*wf_it, "frame_id", prov.workpiece_frame_id) ||
        !planning::IsSafeCatalogId(prov.workpiece_frame_id) || prov.workpiece_frame_id == "base" ||
        !ReqStr(*wf_it, "parent", wp_parent) || wp_parent != "base") {
        return Fail(out_job, WeldJobImportStatus::UNSUPPORTED_FRAME, "workpiece_frame must declare distinct safe frame_id!='base' and parent=='base'");
    }
    std::array<double, 16> t_base_wp{}, t_wp_base{};
    double inv_err = 1.0;
    if (!ParseTransform4x4(*wf_it, t_base_wp) || !VerifyRigidTransformAndInverse(t_base_wp, t_wp_base, inv_err)) {
        return Fail(out_job, WeldJobImportStatus::INVALID_TRANSFORM, "workpiece_frame transform_parent_to_frame is not valid SE(3)");
    }
    const auto seams_it = j.find("seams");
    if (seams_it == j.end() || !seams_it->is_array() || seams_it->empty()) {
        return Fail(out_job, WeldJobImportStatus::INVALID_TORCH_PATH, "seams array must be non-empty");
    }
    for (const auto& sm : *seams_it) {
        std::string seam_id, rev_status, gtype;
        if (!sm.is_object() || !ReqStr(sm, "seam_id", seam_id) || seam_id.empty() || !ReqStr(sm, "review_status", rev_status)) {
            return Fail(out_job, WeldJobImportStatus::PARSE_ERROR, "Malformed seam entry");
        }
        if (rev_status != "accepted") return Fail(out_job, WeldJobImportStatus::SEAM_NOT_ACCEPTED, "All seams must have review_status=='accepted'");
        const auto git = sm.find("geometry");
        if (git == sm.end() || !git->is_object() || !ReqStr(*git, "type", gtype) || gtype != "polyline3d" ||
            !git->contains("points") || !(*git)["points"].is_array() || (*git)["points"].size() < 2u) {
            return Fail(out_job, WeldJobImportStatus::PARSE_ERROR, "Invalid seam polyline3d geometry");
        }
        if (git->contains("frame_id")) {
            std::string gframe;
            if (!ReqStr(*git, "frame_id", gframe) || (gframe != prov.workpiece_frame_id && gframe != "base")) {
                return Fail(out_job, WeldJobImportStatus::UNSUPPORTED_FRAME, "Unsupported seam geometry.frame_id");
            }
        }
        for (const auto& pt : (*git)["points"]) {
            if (!pt.is_array() || pt.size() != 3u) return Fail(out_job, WeldJobImportStatus::PARSE_ERROR, "Seam point must be [x,y,z]");
            for (const auto& coord : pt) if (!coord.is_number() || !std::isfinite(coord.get<double>())) return Fail(out_job, WeldJobImportStatus::PARSE_ERROR, "Non-finite seam point");
        }
        ++prov.accepted_seam_count;
    }

    const auto rr_it = j.find("robot_requirements");
    std::string req_tcp, req_pkg;
    if (rr_it == j.end() || !rr_it->is_object() || !ReqStr(*rr_it, "tcp_id", req_tcp) || req_tcp != expected_tcp_id) {
        return Fail(out_job, WeldJobImportStatus::ROBOT_OR_TOOL_MISMATCH, "robot_requirements.tcp_id mismatch");
    }
    if (rr_it->contains("robot_package_id")) {
        if (!ReqStr(*rr_it, "robot_package_id", req_pkg) || (!req_pkg.empty() && req_pkg != target_robot_name)) {
            return Fail(out_job, WeldJobImportStatus::ROBOT_OR_TOOL_MISMATCH, "robot_requirements.robot_package_id mismatch");
        }
    }
    if (rr_it->contains("external_axes")) {
        if (!(*rr_it)["external_axes"].is_array()) return Fail(out_job, WeldJobImportStatus::PARSE_ERROR, "external_axes must be an array");
        const auto& ext_arr = (*rr_it)["external_axes"];
        if (!ext_arr.empty()) {
            if (safety_cfg.num_joints <= 6 || safety_cfg.num_external_axes < 1 || safety_cfg.num_external_axes > 5 ||
                safety_cfg.num_joints != 6 + safety_cfg.num_external_axes ||
                ext_arr.size() != static_cast<std::size_t>(safety_cfg.num_external_axes)) {
                return Fail(out_job, WeldJobImportStatus::UNSUPPORTED_EXTERNAL_AXES, "External axes unsupported or count mismatch with package");
            }
            std::vector<std::string> seen_ext;
            for (const auto& ax : ext_arr) {
                std::string ax_id, ax_type;
                if (ax.is_string()) ax_id = ax.get<std::string>();
                else if (ax.is_object() && ReqStr(ax, "name", ax_id)) {
                    if (ax.contains("type")) {
                        if (!ReqStr(ax, "type", ax_type)) return Fail(out_job, WeldJobImportStatus::PARSE_ERROR, "Malformed external_axes.type");
                        if (ax_type != "rotary") return Fail(out_job, WeldJobImportStatus::UNSUPPORTED_EXTERNAL_AXES, "Only rotary external axes (rad) are supported");
                    }
                } else return Fail(out_job, WeldJobImportStatus::PARSE_ERROR, "Malformed external_axes entry");
                if (!planning::IsSafeCatalogId(ax_id) || std::find(seen_ext.begin(), seen_ext.end(), ax_id) != seen_ext.end()) {
                    return Fail(out_job, WeldJobImportStatus::PARSE_ERROR, "Invalid or duplicate external axis name");
                }
                seen_ext.push_back(std::move(ax_id));
            }
        }
    }
    const auto val_it = j.find("validation");
    if (val_it == j.end() || !val_it->is_object() ||
        !ReqBool(*val_it, "geometry_checked", prov.upstream_geometry_checked) ||
        !ReqBool(*val_it, "ik_checked", prov.upstream_ik_checked) ||
        !ReqBool(*val_it, "collision_checked", prov.upstream_collision_checked)) {
        return Fail(out_job, WeldJobImportStatus::PARSE_ERROR, "Missing boolean validation flags");
    }
    if (const auto wo_it = j.find("weave_ownership"); wo_it != j.end()) {
        if (!wo_it->is_string() || !ParseWeaveOwnershipToken(wo_it->get<std::string>(), prov.weave_ownership)) {
            return Fail(out_job, WeldJobImportStatus::PARSE_ERROR,
                        "Invalid weave_ownership; expected none, upstream_preexpanded, or controller_parametric");
        }
    }
    bool has_traj_weave = false, traj_weave = false;
    if (const auto tw_it = j.find("trajectory_contains_weave"); tw_it != j.end()) {
        if (!tw_it->is_boolean()) {
            return Fail(out_job, WeldJobImportStatus::PARSE_ERROR, "Invalid trajectory_contains_weave; expected boolean");
        }
        has_traj_weave = true;
        traj_weave = tw_it->get<bool>();
    }
    if ((prov.weave_ownership == WeaveOwnership::NONE && has_traj_weave && traj_weave) ||
        (prov.weave_ownership == WeaveOwnership::CONTROLLER_PARAMETRIC && has_traj_weave && traj_weave) ||
        (prov.weave_ownership == WeaveOwnership::UPSTREAM_PREEXPANDED && has_traj_weave && !traj_weave)) {
        return Fail(out_job, WeldJobImportStatus::CONFLICTING_WEAVE_OWNERSHIP,
                    "Conflicting weave_ownership and trajectory_contains_weave metadata");
    }
    prov.trajectory_contains_weave = has_traj_weave ? traj_weave : (prov.weave_ownership == WeaveOwnership::UPSTREAM_PREEXPANDED);
    if (weave.pattern != welding::WeavePattern::NONE &&
        (prov.weave_ownership == WeaveOwnership::NONE || prov.weave_ownership == WeaveOwnership::UPSTREAM_PREEXPANDED ||
         prov.trajectory_contains_weave)) {
        return Fail(out_job, WeldJobImportStatus::CONFLICTING_WEAVE_OWNERSHIP,
                    "Controller weave must be NONE for none/upstream_preexpanded/pre-woven jobs");
    }
    const auto tp_it = j.find("torch_path");
    std::string tp_status, tp_frame;
    if (tp_it == j.end() || !tp_it->is_object() || !ReqStr(*tp_it, "status", tp_status) ||
        (tp_status != "proposal" && tp_status != "validated")) {
        return Fail(out_job, WeldJobImportStatus::INVALID_TORCH_PATH, "torch_path.status must be proposal or validated");
    }
    if (!ReqStr(*tp_it, "frame_id", tp_frame) || (tp_frame != prov.workpiece_frame_id && tp_frame != "base")) {
        return Fail(out_job, WeldJobImportStatus::UNSUPPORTED_FRAME, "Explicit torch_path.frame_id matching workpiece or base is required");
    }
    const auto smp_it = tp_it->find("samples");
    if (smp_it == tp_it->end() || !smp_it->is_array() || smp_it->size() < 2u || smp_it->size() > jobs::JobManager::kMaxWaypoints) {
        return Fail(out_job, WeldJobImportStatus::INVALID_TORCH_PATH, "torch_path.samples must contain 2..256 samples");
    }
    struct ParsedSample { jobs::WaypointSpec wp{}; double speed_mm_s = 0.0; bool approach = false, retract = false; };
    std::vector<ParsedSample> samples;
    samples.reserve(smp_it->size());
    const bool use_wp_tf = (tp_frame != "base" && tp_frame == prov.workpiece_frame_id);
    for (const auto& s : *smp_it) {
        if (!s.is_object()) return Fail(out_job, WeldJobImportStatus::INVALID_TORCH_PATH, "Sample must be an object");
        std::array<double, 3> pos{};
        std::array<double, 4> q_xyzw{};
        std::string q_fmt;
        bool app = false, ret = false;
        double spd = 0.0;
        if (!ReqFiniteArr<3>(s, "position_mm", pos) || std::hypot(pos[0], std::hypot(pos[1], pos[2])) > kMaxCoordMm ||
            !ReqBool(s, "approach", app) || !ReqBool(s, "retract", ret) || (app && ret) ||
            !s.contains("process") || !s["process"].is_object() || !ReqFinite(s["process"], "travel_speed_mm_s", spd)) {
            return Fail(out_job, WeldJobImportStatus::INVALID_TORCH_PATH, "Invalid sample position, flags, or process.travel_speed_mm_s");
        }
        const auto o_it = s.find("orientation");
        if (o_it == s.end() || !o_it->is_object() || !ReqStr(*o_it, "format", q_fmt) || q_fmt != "xyzw" || !ReqFiniteArr<4>(*o_it, "value", q_xyzw)) {
            return Fail(out_job, WeldJobImportStatus::INVALID_ORIENTATION, "orientation must specify format=='xyzw' and 4 finite values");
        }
        const double qn = std::hypot(std::hypot(q_xyzw[0], q_xyzw[1]), std::hypot(q_xyzw[2], q_xyzw[3]));
        if (!std::isfinite(qn) || std::fabs(qn - 1.0) > 1e-3) {
            return Fail(out_job, WeldJobImportStatus::INVALID_ORIENTATION, "orientation quaternion must be unit-length");
        }
        robotcore::kinematics::FkTransform s_tf{}, check_tf{};
        if (!robotcore::kinematics::PoseToFkTransform(pos[0], pos[1], pos[2], q_xyzw[3] / qn, q_xyzw[0] / qn, q_xyzw[1] / qn, q_xyzw[2] / qn, s_tf)) {
            return Fail(out_job, WeldJobImportStatus::INVALID_ORIENTATION, "Sample pose failed SE(3) construction");
        }
        const auto b_tf = use_wp_tf ? Mul4x4(t_base_wp, s_tf) : s_tf;
        double scale = 0.25;
        const auto sc_st = welding::DeriveWeldSpeedScale(spd, safety_cfg, is_t1_dry_run, scale);
        if (sc_st == welding::WeldStatus::SAFETY_LIMIT_EXCEEDED) return Fail(out_job, WeldJobImportStatus::SAFETY_LIMIT_EXCEEDED, "Sample travel_speed_mm_s exceeds SafetyConfig");
        if (sc_st != welding::WeldStatus::OK) return Fail(out_job, WeldJobImportStatus::INVALID_TORCH_PATH, "Invalid sample travel_speed_mm_s");
        jobs::WaypointSpec wp{jobs::WaypointKind::CARTESIAN, {}, {b_tf[3], b_tf[7], b_tf[11]}, RotToUnitQuatWxyz(b_tf), scale};
        if (!robotcore::kinematics::PoseToFkTransform(wp.pos_mm[0], wp.pos_mm[1], wp.pos_mm[2], wp.quat_wxyz[0], wp.quat_wxyz[1], wp.quat_wxyz[2], wp.quat_wxyz[3], check_tf)) {
            return Fail(out_job, WeldJobImportStatus::INVALID_TRANSFORM, "Transformed base pose failed validation");
        }
        samples.push_back({wp, spd, app, ret});
    }

    ConvertedWeldJob res{};
    res.provenance = std::move(prov);
    res.waypoint_job = {job_id, target_robot_name, expected_tcp_id, "base", {samples.front().wp}};
    bool any_weld = false;
    for (std::size_t i = 0; i + 1u < samples.size(); ++i) {
        const bool weld_seg = !samples[i].approach && !samples[i].retract && !samples[i + 1u].approach && !samples[i + 1u].retract;
        any_weld |= weld_seg;
        if (weld_seg && weave.pattern != welding::WeavePattern::NONE) {
            std::vector<jobs::WaypointSpec> sub;
            const auto ws = welding::GenerateWeaveWaypoints(samples[i].wp, samples[i + 1u].wp, weave, safety_cfg, samples[i + 1u].speed_mm_s, is_t1_dry_run, sub);
            if (ws == welding::WeldStatus::SAFETY_LIMIT_EXCEEDED) return Fail(out_job, WeldJobImportStatus::SAFETY_LIMIT_EXCEEDED, "Weave combined TCP speed exceeds SafetyConfig");
            if (ws != welding::WeldStatus::OK || res.waypoint_job.waypoints.size() + sub.size() > jobs::JobManager::kMaxWaypoints) {
                return Fail(out_job, WeldJobImportStatus::INVALID_TORCH_PATH, "Weave expansion failed or exceeded kMaxWaypoints");
            }
            res.waypoint_job.waypoints.insert(res.waypoint_job.waypoints.end(), sub.begin(), sub.end());
            res.segment_weld_active.insert(res.segment_weld_active.end(), sub.size(), true);
        } else {
            if (res.waypoint_job.waypoints.size() + 1u > jobs::JobManager::kMaxWaypoints) {
                return Fail(out_job, WeldJobImportStatus::INVALID_TORCH_PATH, "Waypoint count exceeded kMaxWaypoints");
            }
            res.waypoint_job.waypoints.push_back(samples[i + 1u].wp);
            res.segment_weld_active.push_back(weld_seg);
        }
    }
    if (!any_weld) return Fail(out_job, WeldJobImportStatus::INVALID_TORCH_PATH, "weld-job must contain at least one active weld segment");
    out_job = std::move(res);
    return WeldJobImportStatus::OK;
}

WeldJobImportStatus ImportCypWeldJobFile(const std::filesystem::path& json_path, const std::string& target_robot_name,
                                         const std::string& expected_tcp_id, const robotcore::safety::SafetyConfig& safety_cfg,
                                         const welding::WeaveConfig& weave, bool is_t1_dry_run, ConvertedWeldJob& out_job) {
    std::error_code ec;
    if (json_path.empty() || !std::filesystem::exists(json_path, ec) || ec || !std::filesystem::is_regular_file(json_path, ec) || ec) {
        return Fail(out_job, WeldJobImportStatus::IO_ERROR, "weld-job file does not exist or is not a regular file");
    }
    const auto fsize = std::filesystem::file_size(json_path, ec);
    if (ec || fsize == 0u || fsize > kMaxWeldJobBytes) return Fail(out_job, WeldJobImportStatus::IO_ERROR, "weld-job file empty or exceeds 1 MiB cap");
    std::ifstream in(json_path, std::ios::binary);
    if (!in.is_open()) return Fail(out_job, WeldJobImportStatus::IO_ERROR, "Failed to open weld-job file");
    std::string raw(static_cast<std::size_t>(fsize), '\0');
    in.read(raw.data(), static_cast<std::streamsize>(fsize));
    if (in.gcount() != static_cast<std::streamsize>(fsize) || in.bad() || in.peek() != std::char_traits<char>::eof()) {
        return Fail(out_job, WeldJobImportStatus::IO_ERROR, "Partial or concurrent-modified read on weld-job file");
    }
    if (raw.size() >= 3u && static_cast<unsigned char>(raw[0]) == 0xEFu &&
        static_cast<unsigned char>(raw[1]) == 0xBBu && static_cast<unsigned char>(raw[2]) == 0xBFu) raw.erase(0u, 3u);
    return ImportCypWeldJobJson(raw, target_robot_name, expected_tcp_id, safety_cfg, weave, is_t1_dry_run, out_job);
}

}  // namespace robotcontroller::adapters

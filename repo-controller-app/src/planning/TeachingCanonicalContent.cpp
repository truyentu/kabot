// Strict canonical JSON serializer & authoritative package/calibration/policy hashers (AI-TEACH-01-CF07, R3).
#include "robotcontroller/planning/TeachingArtifactHasher.hpp"
#include "robotcontroller/adapters/WeldJobAdapter.hpp"
#include "robotcontroller/exec/TeachingPreviewContext.hpp"
#include "robotcontroller/planning/ApprovedSkillTemplateRegistry.hpp"
#include "robotcontroller/planning/CellSafetyPayloadAndBundle.hpp"
#include "robotcontroller/planning/CollisionPreflightChecker.hpp"
#include "robotcontroller/planning/NdofCellSupport.hpp"
#include <robotcore/safety/PayloadAndCycleTiming.hpp>
#include <nlohmann/json.hpp>
#include <algorithm>
#include <cmath>
#include <utility>
namespace robotcontroller::planning {
namespace detail { bool IsSafeTeachingCatalogId(std::string_view s) noexcept; }
namespace {
constexpr double kMaxTcpNormMm = 5000.0, kMaxTcpRpyRad = 12.566370614359173, kIsoT1LimitMmS = 250.0, kMaxEnvTransMm = 150.0, kMaxEnvRotDeg = 30.0;
constexpr std::size_t kMaxStringSetItems = 1024u, kMaxSensorTransforms = 32u, kMaxSubmitRules = 128u;
inline double Cz(double v) noexcept { return (v == 0.0) ? 0.0 : v; }
inline bool OkRng(double v, double lo, double hi) noexcept { return std::isfinite(v) && v >= lo && v <= hi; }
std::string DumpStrict(const nlohmann::json& j) { return j.dump(-1, ' ', false, nlohmann::json::error_handler_t::strict); }
struct JsonFinGuard {
    bool ok = true;
    double D(double v) noexcept { return std::isfinite(v) ? Cz(v) : (ok = false, 0.0); }
    nlohmann::json A(const double* p, std::size_t n) { nlohmann::json a = nlohmann::json::array(); for (std::size_t i = 0u; i < n; ++i) a.push_back(D(p[i])); return a; }
    template <std::size_t N> nlohmann::json A(const std::array<double, N>& v) { return A(v.data(), N); }
};
bool ValidateUtf8Bytes(std::string_view s, bool allow_empty, std::size_t max_b, TeachingHashStatus& st, const char*& err) noexcept {
    if (!allow_empty && s.empty()) return st = TeachingHashStatus::PARSE_ERROR, err = "empty_input", false;
    if (s.size() > max_b) return st = TeachingHashStatus::INVALID_INPUT, err = "input_exceeds_max_bytes", false;
    const auto* b = reinterpret_cast<const unsigned char*>(s.data());
    if (s.size() >= 3u && b[0] == 0xEFu && b[1] == 0xBBu && b[2] == 0xBFu) return st = TeachingHashStatus::INVALID_UTF8_OR_BOM, err = "utf8_bom_forbidden", false;
    auto cont = [](unsigned char c) noexcept { return (c & 0xC0u) == 0x80u; };
    for (std::size_t i = 0u, n = s.size(); i < n;) {
        const unsigned char c0 = b[i];
        if (c0 == 0u) return st = TeachingHashStatus::INVALID_UTF8_OR_BOM, err = "raw_nul_byte_forbidden", false;
        if (c0 < 0x80u) { ++i; continue; }
        const std::size_t len = (c0 >= 0xC2u && c0 <= 0xDFu) ? 2u : (c0 >= 0xE0u && c0 <= 0xEFu) ? 3u : (c0 >= 0xF0u && c0 <= 0xF4u) ? 4u : 0u;
        if (len == 0u || i + len > n || !cont(b[i + 1u]) || (len >= 3u && !cont(b[i + 2u])) || (len == 4u && !cont(b[i + 3u])) ||
            (c0 == 0xE0u && b[i + 1u] < 0xA0u) || (c0 == 0xEDu && b[i + 1u] >= 0xA0u) || (c0 == 0xF0u && b[i + 1u] < 0x90u) || (c0 == 0xF4u && b[i + 1u] > 0x8Fu))
            return st = TeachingHashStatus::INVALID_UTF8_OR_BOM, err = "invalid_utf8_sequence", false;
        i += len;
    }
    return true;
}
struct StrictCanonJsonSax final : nlohmann::json_sax<nlohmann::json> {
    struct Frame { nlohmann::json *node = nullptr, *cur_val = nullptr; bool is_object = false; };
    nlohmann::json root{}; std::array<Frame, kMaxCanonicalJsonDepth> frames{}; std::size_t depth = 0u;
    bool has_root = false, failed = false; TeachingHashStatus status = TeachingHashStatus::PARSE_ERROR; const char* reason = "json_parse_error";
    bool SetFail(TeachingHashStatus s, const char* r) noexcept { return failed = true, status = s, reason = r, false; }
    nlohmann::json* Attach(nlohmann::json val) {
        if (failed) return nullptr;
        if (depth == 0u) return has_root ? (SetFail(TeachingHashStatus::PARSE_ERROR, "multiple_root_values"), nullptr) : (has_root = true, root = std::move(val), &root);
        auto& top = frames[depth - 1u];
        if (!top.is_object) return top.node->push_back(std::move(val)), &top.node->back();
        if (top.cur_val == nullptr) return SetFail(TeachingHashStatus::PARSE_ERROR, "object_value_without_key"), nullptr;
        *top.cur_val = std::move(val); nlohmann::json* slot = top.cur_val; top.cur_val = nullptr; return slot;
    }
    bool StartC(bool obj) {
        if (failed) return false;
        if (depth >= kMaxCanonicalJsonDepth) return SetFail(TeachingHashStatus::PARSE_ERROR, "json_depth_exceeded");
        nlohmann::json* slot = Attach(obj ? nlohmann::json::object() : nlohmann::json::array());
        return (slot != nullptr) && (frames[depth++] = Frame{slot, nullptr, obj}, true);
    }
    bool EndC(bool obj) { return (failed || depth == 0u || frames[depth - 1u].is_object != obj || (obj && frames[depth - 1u].cur_val != nullptr)) ? (failed = true, false) : (--depth, true); }
    bool null() override { return Attach(nullptr) != nullptr; }
    bool boolean(bool v) override { return Attach(v) != nullptr; }
    bool number_integer(number_integer_t v) override { return Attach(v) != nullptr; }
    bool number_unsigned(number_unsigned_t v) override { return Attach(v) != nullptr; }
    bool number_float(number_float_t v, const string_t& raw) override {
        if (failed) return false;
        if (!std::isfinite(v)) return SetFail(TeachingHashStatus::NON_FINITE_OR_OUT_OF_RANGE, "non_finite_float_rejected");
        if (raw.find('.') == std::string::npos && raw.find('e') == std::string::npos && raw.find('E') == std::string::npos) return SetFail(TeachingHashStatus::NON_FINITE_OR_OUT_OF_RANGE, "integer_out_of_64bit_range");
        return Attach(Cz(v)) != nullptr;
    }
    bool string(string_t& v) override { return !failed && ((v.find('\0') != std::string::npos) ? SetFail(TeachingHashStatus::INVALID_UTF8_OR_BOM, "decoded_nul_in_string") : (Attach(std::move(v)) != nullptr)); }
    bool binary(binary_t&) override { return SetFail(TeachingHashStatus::PARSE_ERROR, "binary_json_forbidden"); }
    bool start_object(std::size_t) override { return StartC(true); }
    bool key(string_t& v) override {
        if (failed || depth == 0u || !frames[depth - 1u].is_object || frames[depth - 1u].cur_val != nullptr) return failed = true, false;
        if (v.find('\0') != std::string::npos) return SetFail(TeachingHashStatus::INVALID_UTF8_OR_BOM, "decoded_nul_in_key");
        auto [it, ins] = frames[depth - 1u].node->emplace(std::move(v), nlohmann::json(nullptr));
        return ins ? (frames[depth - 1u].cur_val = &it.value(), true) : SetFail(TeachingHashStatus::DUPLICATE_KEY, "duplicate_json_key");
    }
    bool end_object() override { return EndC(true); }
    bool start_array(std::size_t) override { return StartC(false); }
    bool end_array() override { return EndC(false); }
    bool parse_error(std::size_t, const std::string&, const nlohmann::detail::exception& ex) override {
        return !failed ? SetFail(ex.id == 406 ? TeachingHashStatus::NON_FINITE_OR_OUT_OF_RANGE : TeachingHashStatus::PARSE_ERROR, ex.id == 406 ? "number_out_of_range" : "json_syntax_error") : false;
    }
};
struct KeyedJsonItem { std::string key, dump; nlohmann::json obj; };
bool DeduplicateSortedKeyed(std::vector<KeyedJsonItem>& items, nlohmann::json& out_arr) {
    std::sort(items.begin(), items.end(), [](const auto& a, const auto& b) { return (a.key != b.key) ? (a.key < b.key) : (a.dump < b.dump); });
    out_arr = nlohmann::json::array();
    for (std::size_t i = 0u; i < items.size(); ++i) {
        if (i > 0u && items[i].key == items[i - 1u].key) { if (items[i].dump != items[i - 1u].dump) return false; continue; }
        out_arr.push_back(std::move(items[i].obj));
    }
    return true;
}
TeachingHashStatus SerializeCollisionRadiiJson(const exec::TeachingPreviewCollisionPolicy& cp, std::size_t arm_links, nlohmann::json& out_j, const char*& err) {
    if (!std::isfinite(cp.track_radius_mm) || !std::isfinite(cp.flange_radius_mm) || !std::isfinite(cp.torch_radius_mm)) return err = "non_finite_collision_radius", TeachingHashStatus::NON_FINITE_OR_OUT_OF_RANGE;
    if (!cp.has_explicit_radii && cp.link_count != 0u) return err = "unexpected_link_count_without_explicit_radii", TeachingHashStatus::INVALID_INPUT;
    if (cp.has_explicit_radii) for (std::size_t i = 0u; i < std::min<std::size_t>(cp.link_count, 11u); ++i) if (!std::isfinite(cp.link_radii_mm[i])) return err = "non_finite_link_radius", TeachingHashStatus::NON_FINITE_OR_OUT_OF_RANGE;
    CapsuleRadiiConfig r{}; for (std::size_t i = 0u; i < 11u; ++i) r.link_radii_mm[i] = Cz(cp.link_radii_mm[i]);
    r.link_count = cp.link_count; r.track_radius_mm = Cz(cp.track_radius_mm); r.flange_radius_mm = Cz(cp.flange_radius_mm); r.torch_radius_mm = Cz(cp.torch_radius_mm); r.has_explicit_radii = cp.has_explicit_radii;
    if (!ValidateCapsuleRadiiConfig(r, arm_links)) return err = "invalid_collision_radii_config", TeachingHashStatus::INVALID_INPUT;
    nlohmann::json lr = nlohmann::json::array(); if (r.has_explicit_radii) for (std::size_t i = 0u; i < r.link_count; ++i) lr.push_back(r.link_radii_mm[i]);
    out_j = {{"flange_radius_mm", r.flange_radius_mm}, {"has_explicit_radii", r.has_explicit_radii}, {"link_count", r.link_count}, {"link_radii_mm", std::move(lr)}, {"torch_radius_mm", r.torch_radius_mm}, {"track_radius_mm", r.track_radius_mm}};
    return TeachingHashStatus::OK;
}
}  // namespace

namespace detail {
TeachingHashStatus FailHash(TeachingHashStatus st, const char* msg, std::string* det) noexcept { if (det != nullptr) { try { *det = msg; } catch (...) { det->clear(); } } return st; }
TeachingHashStatus FinalizeCanonicalJsonString(std::string canon, std::string& out_sha, std::string* out_canon, std::string* det) noexcept {
    try {
        std::string sha = ComputeSha256Hex(canon.data(), canon.size());
        if (!IsValidTeachingSha256Hex64(sha)) return FailHash(TeachingHashStatus::INTEGRITY_MISMATCH, "digest_computation_failed", det);
        out_sha = std::move(sha); if (out_canon != nullptr) *out_canon = std::move(canon);
        return TeachingHashStatus::OK;
    } catch (...) { out_sha.clear(); if (out_canon != nullptr) out_canon->clear(); return FailHash(TeachingHashStatus::INTEGRITY_MISMATCH, "digest_exception", det); }
}
bool IsValidTeachingPolicyVersion(std::string_view s) noexcept {
    if (s.empty() || s.size() > 64u || s.find("..") != std::string_view::npos) return false;
    for (unsigned char c : s) if (!((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '-' || c == '_' || c == '/' || c == '.')) return false;
    return true;
}
bool IsSingularityCheckConfigured(const robotcore::safety::SafetyConfig& sc) noexcept {
    return sc.check_singularity && sc.kinematics_configured && std::isfinite(sc.sigma_min_threshold) && sc.sigma_min_threshold > 0.0 && std::isfinite(sc.jacobian_linear_scale_mm) && sc.jacobian_linear_scale_mm > 0.0;
}
bool VerifyRigidSe3Finite(const std::array<double, 16>& m, std::array<double, 16>& out_inv, TeachingHashStatus& st, const char*& err) noexcept {
    for (double v : m) if (!std::isfinite(v)) return st = TeachingHashStatus::NON_FINITE_OR_OUT_OF_RANGE, err = "non_finite_se3_matrix", false;
    double e = 1.0; return adapters::VerifyRigidTransformAndInverse(m, out_inv, e) ? true : (st = TeachingHashStatus::INVALID_INPUT, err = "non_rigid_se3_matrix", false);
}
}  // namespace detail

const char* ToString(TeachingHashStatus s) noexcept {
    static const char* const k[] = {"OK", "PARSE_ERROR", "INVALID_UTF8_OR_BOM", "DUPLICATE_KEY", "NON_FINITE_OR_OUT_OF_RANGE", "INVALID_INPUT", "INTEGRITY_MISMATCH", "POLICY_VIOLATION", "ACCEPTANCE_INVARIANT_FAILED"};
    return static_cast<unsigned>(s) < (sizeof(k) / sizeof(k[0])) ? k[static_cast<unsigned>(s)] : "UNKNOWN";
}
bool IsValidTeachingSha256Hex64(std::string_view hex) noexcept {
    if (hex.size() != 64u) return false;
    for (unsigned char c : hex) if (!((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f'))) return false;
    return true;
}
TeachingHashStatus CanonicalizeTeachingJsonStrict(std::string_view raw_json, std::string& out_canon, std::string* out_sha, std::string* det) noexcept {
    auto fail = [&](TeachingHashStatus s, const char* m) noexcept { out_canon.clear(); if (out_sha != nullptr) out_sha->clear(); return detail::FailHash(s, m, det); };
    try {
        TeachingHashStatus ust = TeachingHashStatus::OK; const char* uerr = nullptr;
        if (!ValidateUtf8Bytes(raw_json, false, kMaxCanonicalJsonBytes, ust, uerr)) return fail(ust, uerr);
        StrictCanonJsonSax sax{};
        if (!nlohmann::json::sax_parse(raw_json.begin(), raw_json.end(), &sax, nlohmann::json::input_format_t::json, true, false) || sax.failed || !sax.has_root || sax.depth != 0u)
            return fail(sax.failed ? sax.status : TeachingHashStatus::PARSE_ERROR, sax.failed ? sax.reason : "invalid_json_root");
        std::string sha; const auto fst = detail::FinalizeCanonicalJsonString(DumpStrict(sax.root), sha, &out_canon, det);
        if (fst != TeachingHashStatus::OK) return out_canon.clear(), (out_sha != nullptr ? out_sha->clear() : void()), fst;
        if (out_sha != nullptr) *out_sha = std::move(sha);
        if (det != nullptr) det->clear();
        return TeachingHashStatus::OK;
    } catch (...) { return fail(TeachingHashStatus::PARSE_ERROR, "internal_canonicalize_json_exception"); }
}
TeachingHashStatus CanonicalizeTeachingStringSet(const std::vector<std::string>& items, std::vector<std::string>& out_set, std::string* det) noexcept {
    try {
        if (det != nullptr) det->clear();
        if (items.size() > kMaxStringSetItems) return out_set.clear(), detail::FailHash(TeachingHashStatus::INVALID_INPUT, "string_set_exceeds_limit", det);
        std::vector<std::string> res; res.reserve(items.size());
        for (const auto& s : items) { TeachingHashStatus ust = TeachingHashStatus::OK; const char* uerr = nullptr; if (!ValidateUtf8Bytes(s, false, 1024u, ust, uerr)) return out_set.clear(), detail::FailHash(ust, uerr, det); res.push_back(s); }
        std::sort(res.begin(), res.end()); res.erase(std::unique(res.begin(), res.end()), res.end()); out_set = std::move(res); return TeachingHashStatus::OK;
    } catch (...) { return out_set.clear(), detail::FailHash(TeachingHashStatus::INVALID_INPUT, "internal_string_set_exception", det); }
}
TeachingHashStatus ComputeTeachingNativeSkillFlowHash(std::string_view raw_json, std::string& out_canon, std::string& out_sha, std::string* det) noexcept {
    auto fail = [&](TeachingHashStatus s, const char* m) noexcept { out_canon.clear(); out_sha.clear(); return detail::FailHash(s, m, det); };
    try {
        std::string sc, sdet, sfc, sfsha;
        if (const auto st = CanonicalizeTeachingJsonStrict(raw_json, sc, nullptr, &sdet); st != TeachingHashStatus::OK) { out_canon.clear(); out_sha.clear(); if (det != nullptr) *det = std::move(sdet); return st; }
        const auto doc = nlohmann::json::parse(sc, nullptr, false);
        if (doc.is_discarded() || !doc.is_object() || !doc.contains("schema_version") || !doc["schema_version"].is_string() || doc["schema_version"] != "skill-flow/1.0") return fail(TeachingHashStatus::INVALID_INPUT, "expected_native_skill_flow_schema_1_0");
        if (!CanonicalizeSkillFlowJson(sc, sfc, sfsha) || sfc != sc || !IsValidTeachingSha256Hex64(sfsha)) return fail(TeachingHashStatus::INTEGRITY_MISMATCH, "native_skill_flow_canonicalization_failed");
        if (det != nullptr) det->clear();
        return out_canon = std::move(sfc), out_sha = std::move(sfsha), TeachingHashStatus::OK;
    } catch (...) { return fail(TeachingHashStatus::PARSE_ERROR, "internal_native_skill_flow_hash_exception"); }
}

TeachingHashStatus ComputeTeachingRobotPackageHash(const robotcore::config::RobotPackage& pkg, const exec::TeachingPreviewCollisionPolicy& cp, std::string& out_sha, std::string* out_canon, std::string* det) noexcept {
    auto fail = [&](TeachingHashStatus s, const char* m) noexcept { out_sha.clear(); if (out_canon != nullptr) out_canon->clear(); return detail::FailHash(s, m, det); };
    try {
        if (!IsSupportedControllerPackage(pkg) || !detail::IsSafeTeachingCatalogId(pkg.kinematics.name)) return fail(TeachingHashStatus::INVALID_INPUT, "unsupported_or_invalid_robot_package");
        TeachingHashStatus ust = TeachingHashStatus::OK; const char* uerr = nullptr;
        if (!ValidateUtf8Bytes(pkg.kinematics.model_type, true, 128u, ust, uerr)) return fail(ust, uerr);
        nlohmann::json radii_j; const char* rerr = nullptr;
        if (const auto rst = SerializeCollisionRadiiJson(cp, (pkg.ndof_urdf.configured == 1u) ? static_cast<std::size_t>(pkg.ndof_urdf.arm_dof) : 6u, radii_j, rerr); rst != TeachingHashStatus::OK) return fail(rst, rerr);
        JsonFinGuard g; const auto& sc = pkg.safety; const auto& kn = pkg.kinematics;
        nlohmann::json sc_dh = nlohmann::json::array(), k_dh = nlohmann::json::array(), k_j = nlohmann::json::array(), ext_j = nlohmann::json::array();
        for (const auto& l : sc.dh) sc_dh.push_back({{"a_mm", g.D(l.a_mm)}, {"alpha_rad", g.D(l.alpha_rad)}, {"d_mm", g.D(l.d_mm)}, {"sign", g.D(l.sign)}, {"theta_offset_rad", g.D(l.theta_offset_rad)}});
        for (const auto& p : kn.dh_table.params) k_dh.push_back({{"a", g.D(p.a)}, {"alpha", g.D(p.alpha)}, {"d", g.D(p.d)}, {"q_max", g.D(p.q_max)}, {"q_min", g.D(p.q_min)}, {"sign", g.D(p.sign)}, {"theta_offset", g.D(p.theta_offset)}});
        for (const auto& jc : kn.joints) {
            if (!ValidateUtf8Bytes(jc.name, true, 128u, ust, uerr)) return fail(ust, uerr);
            k_j.push_back({{"axis", g.A(jc.axis, 3u)}, {"dh", {{"a", g.D(jc.dh.a)}, {"alpha", g.D(jc.dh.alpha)}, {"d", g.D(jc.dh.d)}, {"q_max", g.D(jc.dh.q_max)}, {"q_min", g.D(jc.dh.q_min)}, {"sign", g.D(jc.dh.sign)}, {"theta_offset", g.D(jc.dh.theta_offset)}}}, {"is_revolute", jc.is_revolute}, {"max_acceleration", g.D(jc.max_acceleration)}, {"max_limit", g.D(jc.max_limit)}, {"max_velocity", g.D(jc.max_velocity)}, {"min_limit", g.D(jc.min_limit)}, {"name", jc.name}, {"origin_rpy", g.A(jc.origin_rpy, 3u)}, {"origin_xyz", g.A(jc.origin_xyz, 3u)}});
        }
        nlohmann::json urdf_j{{"configured", pkg.urdf.configured}}, nd_j{{"configured", pkg.ndof_urdf.configured}}, mot_j{{"has_jerk_limits", pkg.motion.has_jerk_limits}}, posf_j{{"configured", pkg.positioner_frame.configured}};
        if (pkg.urdf.configured) {
            nlohmann::json uj = nlohmann::json::array();
            for (const auto& j : pkg.urdf.joints) uj.push_back({{"axis", g.A(j.axis)}, {"is_revolute", j.is_revolute}, {"origin_rpy_rad", g.A(j.origin_rpy_rad)}, {"origin_xyz_mm", g.A(j.origin_xyz_mm)}, {"q_max_rad", g.D(j.q_max_rad)}, {"q_min_rad", g.D(j.q_min_rad)}});
            urdf_j = {{"configured", true}, {"flange_rpy_rad", g.A(pkg.urdf.flange_rpy_rad)}, {"flange_xyz_mm", g.A(pkg.urdf.flange_xyz_mm)}, {"joints", std::move(uj)}};
        }
        if (pkg.ndof_urdf.configured != 0u) {
            const auto& nd = pkg.ndof_urdf; nlohmann::json nj = nlohmann::json::array();
            for (const auto& j : nd.joints) nj.push_back({{"axis", g.A(j.axis)}, {"kind", static_cast<unsigned>(j.kind)}, {"origin_rpy_rad", g.A(j.origin_rpy_rad)}, {"origin_xyz_mm", g.A(j.origin_xyz_mm)}, {"q_max", g.D(j.q_max)}, {"q_min", g.D(j.q_min)}, {"sign", g.D(j.sign)}});
            nd_j = {{"arm_dof", nd.arm_dof}, {"configured", nd.configured}, {"ext_dof", nd.ext_dof}, {"ext_track_count", nd.ext_track_count}, {"family", static_cast<unsigned>(nd.family)}, {"flange_rpy_rad", g.A(nd.flange_rpy_rad)}, {"flange_xyz_mm", g.A(nd.flange_xyz_mm)}, {"joints", std::move(nj)}, {"positioner_base_rpy_rad", g.A(nd.positioner_base_rpy_rad)}, {"positioner_base_xyz_mm", g.A(nd.positioner_base_xyz_mm)}, {"positioner_configured", nd.positioner_configured}, {"positioner_faceplate_rpy_rad", g.A(nd.positioner_faceplate_rpy_rad)}, {"positioner_faceplate_xyz_mm", g.A(nd.positioner_faceplate_xyz_mm)}, {"task_mask", static_cast<unsigned>(nd.task_mask)}};
        }
        if (pkg.motion.has_jerk_limits) { mot_j["all_max_jerk_rad_s3"] = g.A(pkg.motion.all_max_jerk_rad_s3); mot_j["max_jerk_rad_s3"] = g.A(pkg.motion.max_jerk_rad_s3); }
        for (const auto& ex : pkg.external_axes) {
            if (!ValidateUtf8Bytes(ex.name, true, 128u, ust, uerr)) return fail(ust, uerr);
            ext_j.push_back({{"axis", g.A(ex.axis)}, {"home_rad", g.D(ex.home_rad)}, {"kind", static_cast<unsigned>(ex.kind)}, {"max_acceleration_rad_s2", g.D(ex.max_acceleration_rad_s2)}, {"max_velocity_rad_s", g.D(ex.max_velocity_rad_s)}, {"name", ex.name}, {"origin_rpy_rad", g.A(ex.origin_rpy_rad)}, {"origin_xyz_mm", g.A(ex.origin_xyz_mm)}, {"q_max_rad", g.D(ex.q_max_rad)}, {"q_min_rad", g.D(ex.q_min_rad)}});
        }
        if (pkg.positioner_frame.configured) posf_j = {{"base_rpy_rad", g.A(pkg.positioner_frame.base_rpy_rad)}, {"base_xyz_mm", g.A(pkg.positioner_frame.base_xyz_mm)}, {"configured", true}, {"faceplate_rpy_rad", g.A(pkg.positioner_frame.faceplate_rpy_rad)}, {"faceplate_xyz_mm", g.A(pkg.positioner_frame.faceplate_xyz_mm)}};
        const nlohmann::json root{
            {"collision_radii", std::move(radii_j)}, {"external_axes", std::move(ext_j)},
            {"kinematics", {{"dh_table", {{"convention", static_cast<unsigned>(kn.dh_table.convention)}, {"num_joints", kn.dh_table.num_joints}, {"params", std::move(k_dh)}}}, {"home_position", g.A(kn.home_position.data(), kn.home_position.size())}, {"ik_solver", static_cast<unsigned>(kn.ik_solver)}, {"joints", std::move(k_j)}, {"model_type", kn.model_type}, {"name", kn.name}, {"num_joints", kn.num_joints}, {"tcp_offset", g.A(kn.tcp_offset, 3u)}, {"wrist_type", static_cast<unsigned>(kn.wrist_type)}}},
            {"motion", std::move(mot_j)}, {"ndof_urdf", std::move(nd_j)}, {"positioner_frame", std::move(posf_j)},
            {"safety", {{"allow_seam_offset", sc.allow_seam_offset}, {"check_acceleration", sc.check_acceleration}, {"check_cartesian", sc.check_cartesian}, {"check_process", sc.check_process}, {"check_singularity", sc.check_singularity}, {"check_velocity", sc.check_velocity}, {"cycle_ns", sc.cycle_ns}, {"dh", std::move(sc_dh)}, {"jacobian_linear_scale_mm", g.D(sc.jacobian_linear_scale_mm)}, {"kinematics_configured", sc.kinematics_configured}, {"num_external_axes", sc.num_external_axes}, {"num_joints", sc.num_joints}, {"q_max", g.A(sc.q_max)}, {"q_min", g.A(sc.q_min)}, {"qd_max", g.A(sc.qd_max)}, {"qdd_max", g.A(sc.qdd_max)}, {"sigma_min_threshold", g.D(sc.sigma_min_threshold)}, {"stale_command_ns", sc.stale_command_ns}, {"stale_feedback_ns", sc.stale_feedback_ns}, {"strictness", static_cast<unsigned>(sc.strictness)}, {"tcp_rpy_rad", g.A(sc.tcp_rpy_rad)}, {"tcp_xyz_mm", g.A(sc.tcp_xyz_mm)}, {"torch_angle_max_deg", g.D(sc.torch_angle_max_deg)}, {"travel_speed_max_mm_s", g.D(sc.travel_speed_max_mm_s)}, {"wire_feed_max_mm_min", g.D(sc.wire_feed_max_mm_min)}, {"work_normal", g.A(sc.work_normal)}, {"workspace_x_max", g.D(sc.workspace_x_max)}, {"workspace_x_min", g.D(sc.workspace_x_min)}, {"workspace_y_max", g.D(sc.workspace_y_max)}, {"workspace_y_min", g.D(sc.workspace_y_min)}, {"workspace_z_max", g.D(sc.workspace_z_max)}, {"workspace_z_min", g.D(sc.workspace_z_min)}}},
            {"schema", "teaching-robot-package/1.0"}, {"urdf", std::move(urdf_j)}
        };
        if (!g.ok) return fail(TeachingHashStatus::NON_FINITE_OR_OUT_OF_RANGE, "non_finite_robot_package_field");
        const auto st = detail::FinalizeCanonicalJsonString(DumpStrict(root), out_sha, out_canon, det);
        if (st == TeachingHashStatus::OK && det != nullptr) det->clear();
        return st;
    } catch (...) { return fail(TeachingHashStatus::INVALID_INPUT, "internal_robot_package_hash_exception"); }
}
TeachingHashStatus ComputeTeachingCalibrationContentHash(const TeachingCalibrationHashInput& in, std::string& out_sha, std::string* out_canon, std::string* det) noexcept {
    auto fail = [&](TeachingHashStatus s, const char* m) noexcept { out_sha.clear(); if (out_canon != nullptr) out_canon->clear(); return detail::FailHash(s, m, det); };
    try {
        if (!detail::IsSafeTeachingCatalogId(in.tcp_id) || (in.tcp_frame_id != "base" && in.tcp_frame_id != "flange") || in.tcp_revision == 0ULL ||
            !detail::IsSafeTeachingCatalogId(in.base_frame_id) || in.base_frame_revision == 0ULL || !detail::IsSafeTeachingCatalogId(in.workpiece_frame_id) ||
            in.workpiece_frame_id == "base" || in.workpiece_frame_revision == 0ULL || !detail::IsSafeTeachingCatalogId(in.sensor_calibration_id) ||
            in.sensor_calib_revision == 0ULL || in.sensor_transforms.size() > kMaxSensorTransforms) return fail(TeachingHashStatus::INVALID_INPUT, "invalid_calibration_identifier_or_revision");
        double tcp_sq = 0.0;
        for (std::size_t i = 0u; i < 3u; ++i) {
            if (!std::isfinite(in.tcp_xyz_mm[i]) || !OkRng(in.tcp_rpy_rad[i], -kMaxTcpRpyRad, kMaxTcpRpyRad)) return fail(TeachingHashStatus::NON_FINITE_OR_OUT_OF_RANGE, "invalid_tcp_calibration_values");
            tcp_sq += in.tcp_xyz_mm[i] * in.tcp_xyz_mm[i];
        }
        if (!std::isfinite(tcp_sq) || tcp_sq > (kMaxTcpNormMm * kMaxTcpNormMm)) return fail(TeachingHashStatus::NON_FINITE_OR_OUT_OF_RANGE, "tcp_xyz_out_of_bounds");
        std::array<double, 16> inv_b{}, inv_wp{}; TeachingHashStatus mst = TeachingHashStatus::OK; const char* merr = nullptr;
        if (!detail::VerifyRigidSe3Finite(in.nominal_T_world_base, inv_b, mst, merr) || !detail::VerifyRigidSe3Finite(in.nominal_T_base_workpiece, inv_wp, mst, merr)) return fail(mst, merr);
        JsonFinGuard g; std::vector<KeyedJsonItem> sensors; sensors.reserve(in.sensor_transforms.size());
        for (const auto& s : in.sensor_transforms) {
            if (!detail::IsSafeTeachingCatalogId(s.sensor_id) || !detail::IsSafeTeachingCatalogId(s.mount_frame)) return fail(TeachingHashStatus::INVALID_INPUT, "invalid_sensor_transform_id");
            std::array<double, 16> inv_s{}; if (!detail::VerifyRigidSe3Finite(s.T_mount_sensor, inv_s, mst, merr)) return fail(mst, merr);
            nlohmann::json sj{{"T_mount_sensor", g.A(s.T_mount_sensor)}, {"mount_frame", s.mount_frame}, {"sensor_id", s.sensor_id}};
            sensors.push_back({s.sensor_id, DumpStrict(sj), std::move(sj)});
        }
        nlohmann::json sensors_j; if (!DeduplicateSortedKeyed(sensors, sensors_j)) return fail(TeachingHashStatus::DUPLICATE_KEY, "conflicting_duplicate_sensor_transform");
        const nlohmann::json root{
            {"base", {{"frame_id", in.base_frame_id}, {"nominal_T_world_base", g.A(in.nominal_T_world_base)}, {"revision", in.base_frame_revision}}}, {"schema", "teaching-calibration-content/1.0"},
            {"sensor", {{"calibration_id", in.sensor_calibration_id}, {"revision", in.sensor_calib_revision}, {"transforms", std::move(sensors_j)}}},
            {"tcp", {{"frame_id", in.tcp_frame_id}, {"revision", in.tcp_revision}, {"tcp_id", in.tcp_id}, {"tcp_rpy_rad", g.A(in.tcp_rpy_rad)}, {"tcp_xyz_mm", g.A(in.tcp_xyz_mm)}}},
            {"workpiece_nominal", {{"frame_id", in.workpiece_frame_id}, {"nominal_T_base_workpiece", g.A(in.nominal_T_base_workpiece)}, {"revision", in.workpiece_frame_revision}}}
        };
        if (!g.ok) return fail(TeachingHashStatus::NON_FINITE_OR_OUT_OF_RANGE, "non_finite_calibration_field");
        const auto st = detail::FinalizeCanonicalJsonString(DumpStrict(root), out_sha, out_canon, det);
        if (st == TeachingHashStatus::OK && det != nullptr) det->clear();
        return st;
    } catch (...) { return fail(TeachingHashStatus::INVALID_INPUT, "internal_calibration_hash_exception"); }
}
TeachingHashStatus ComputeTeachingVerificationPolicyHash(const exec::TeachingPreviewContext& ctx, const TeachingVerificationPolicyExtras& extras, std::string& out_sha, std::string* out_canon, std::string* det) noexcept {
    auto fail = [&](TeachingHashStatus s, const char* m) noexcept { out_sha.clear(); if (out_canon != nullptr) out_canon->clear(); return detail::FailHash(s, m, det); };
    try {
        std::string idet;
        if (!exec::VerifyTeachingPreviewContextIntegrity(ctx, &idet)) return fail(TeachingHashStatus::INTEGRITY_MISMATCH, "preview_context_integrity_failed");
        if (!ctx.is_t1_mode || !ctx.require_verified_world || !ctx.hardware_isolated || !ctx.payload_verified || !ctx.pins.require_sim_phase1 || ctx.pins.execution_backend != kTeachingArtifactBackendSimOnly || !detail::IsSingularityCheckConfigured(ctx.package.safety))
            return fail(TeachingHashStatus::POLICY_VIOLATION, "phase1_verification_policy_violation");
        if (!detail::IsValidTeachingPolicyVersion(extras.verifier_version) || !detail::IsValidTeachingPolicyVersion(ctx.pins.policy_version)) return fail(TeachingHashStatus::INVALID_INPUT, "invalid_verifier_or_policy_version");
        const auto& cp = ctx.collision_policy; const auto& e = ctx.envelope;
        nlohmann::json radii_j; const char* rerr = nullptr;
        if (const auto rst = SerializeCollisionRadiiJson(cp, (ctx.package.ndof_urdf.configured == 1u) ? static_cast<std::size_t>(ctx.package.ndof_urdf.arm_dof) : 6u, radii_j, rerr); rst != TeachingHashStatus::OK) return fail(rst, rerr);
        if (!std::isfinite(cp.floor_z_mm) || !std::isfinite(cp.safety_margin_mm) || cp.safety_margin_mm < 0.0 || !std::isfinite(cp.workpiece_torch_clearance_mm) || cp.workpiece_torch_clearance_mm <= 0.0 ||
            !OkRng(cp.max_tcp_substep_mm, 1.0, 5000.0) || cp.max_scene_age_ns == 0ULL || cp.substeps_per_segment == 0u || cp.substeps_per_segment > 256u || !OkRng(ctx.payload_velocity_scale, 0.25, 1.0) || !OkRng(ctx.payload_accel_jerk_scale, 0.25, 1.0) ||
            !OkRng(e.dx_max_mm, 0.0, kMaxEnvTransMm) || !OkRng(e.dy_max_mm, 0.0, kMaxEnvTransMm) || !OkRng(e.dz_max_mm, 0.0, kMaxEnvTransMm) || !OkRng(e.droll_max_deg, 0.0, kMaxEnvRotDeg) || !OkRng(e.dpitch_max_deg, 0.0, kMaxEnvRotDeg) || !OkRng(e.dyaw_max_deg, 0.0, kMaxEnvRotDeg))
            return fail(TeachingHashStatus::NON_FINITE_OR_OUT_OF_RANGE, "invalid_policy_numeric_bounds");
        std::vector<std::string> req_objs;
        if (!ctx.pins.required_object_ids.empty()) {
            for (const auto& oid : ctx.pins.required_object_ids) if (!detail::IsSafeTeachingCatalogId(oid)) return fail(TeachingHashStatus::INVALID_INPUT, "invalid_required_object_id");
            if (const auto sst = CanonicalizeTeachingStringSet(ctx.pins.required_object_ids, req_objs, det); sst != TeachingHashStatus::OK) return sst;
        }
        if (ctx.zones.cartesian_count > robotcore::safety::MAX_WORKSPACE_ZONES || ctx.zones.axis_count > robotcore::safety::MAX_WORKSPACE_ZONES) return fail(TeachingHashStatus::INVALID_INPUT, "invalid_workspace_zone_count");
        auto sc_tool = ctx.package.safety; for (std::size_t i = 0u; i < 3u; ++i) { sc_tool.tcp_xyz_mm[i] = Cz(ctx.tool.tcp_xyz_mm[i]); sc_tool.tcp_rpy_rad[i] = Cz(ctx.tool.tcp_rpy_rad[i]); }
        const auto* ndc = OptionalNdofChainPtr(ctx.package);
        if (!((ndc != nullptr) ? robotcore::safety::IsValidWorkspaceZoneSet(sc_tool, *ndc, ctx.zones) : robotcore::safety::IsValidWorkspaceZoneSet(sc_tool, ctx.zones))) return fail(TeachingHashStatus::INVALID_INPUT, "invalid_workspace_zone_set");
        JsonFinGuard g; struct ZoneItem { uint32_t id; std::string dump; nlohmann::json obj; };
        std::vector<ZoneItem> czs, azs;
        for (uint8_t i = 0u; i < ctx.zones.cartesian_count; ++i) { const auto& z = ctx.zones.cartesian[i]; nlohmann::json zj{{"check_flange_and_wrist", z.check_flange_and_wrist}, {"id", z.id}, {"max_xyz_mm", g.A(z.max_xyz_mm)}, {"min_xyz_mm", g.A(z.min_xyz_mm)}, {"mode", static_cast<unsigned>(z.mode)}, {"origin_rpy_rad", g.A(z.origin_rpy_rad)}, {"origin_xyz_mm", g.A(z.origin_xyz_mm)}}; czs.push_back({z.id, DumpStrict(zj), std::move(zj)}); }
        for (uint8_t i = 0u; i < ctx.zones.axis_count; ++i) { const auto& z = ctx.zones.axis[i]; nlohmann::json zj{{"axis_mask", z.axis_mask}, {"id", z.id}, {"max_rad", g.A(z.max_rad)}, {"min_rad", g.A(z.min_rad)}, {"mode", static_cast<unsigned>(z.mode)}}; azs.push_back({z.id, DumpStrict(zj), std::move(zj)}); }
        auto sort_z = [](std::vector<ZoneItem>& v) { std::sort(v.begin(), v.end(), [](const auto& a, const auto& b) { return (a.id != b.id) ? (a.id < b.id) : (a.dump < b.dump); }); nlohmann::json a = nlohmann::json::array(); for (auto& x : v) a.push_back(std::move(x.obj)); return a; };
        if (ctx.submit_rules.size() > kMaxSubmitRules) return fail(TeachingHashStatus::INVALID_INPUT, "too_many_submit_rules");
        std::vector<KeyedJsonItem> ritems; ritems.reserve(ctx.submit_rules.size());
        for (const auto& r : ctx.submit_rules) {
            TeachingHashStatus ust = TeachingHashStatus::OK; const char* uerr = nullptr;
            if (!detail::IsSafeTeachingCatalogId(r.rule_id) || !ValidateUtf8Bytes(r.raw_statement, true, 512u, ust, uerr)) return fail(TeachingHashStatus::INVALID_INPUT, "invalid_submit_rule");
            nlohmann::json rj{{"const_val", r.const_val}, {"in_a", r.in_a}, {"in_b", r.in_b}, {"op", static_cast<unsigned>(r.op)}, {"raw_statement", r.raw_statement}, {"rule_id", r.rule_id}, {"stop_mode", static_cast<unsigned>(r.stop_mode)}, {"target_out_pin", r.target_out_pin}};
            ritems.push_back({r.rule_id, DumpStrict(rj), std::move(rj)});
        }
        nlohmann::json rules_j; if (!DeduplicateSortedKeyed(ritems, rules_j)) return fail(TeachingHashStatus::DUPLICATE_KEY, "conflicting_duplicate_submit_rule_id");
        nlohmann::json payload_j{{"accel_jerk_scale", g.D(ctx.payload_accel_jerk_scale)}, {"payload_id", ctx.pins.payload_id}, {"payload_revision", ctx.pins.payload_revision}, {"payload_verified", true}, {"velocity_scale", g.D(ctx.payload_velocity_scale)}};
        if (extras.optional_payload != nullptr) {
            const auto& tp = *extras.optional_payload;
            if (!tp.load_verified) return fail(TeachingHashStatus::POLICY_VIOLATION, "tool_payload_not_verified");
            if (robotcore::safety::EvaluateToolPayloadEnvelope({1.0e6, 1.0e6, 1.0e6, 1.0e6, 1.0e6, 0.25}, tp).verdict != robotcore::safety::PayloadVerdict::VALID) return fail(TeachingHashStatus::NON_FINITE_OR_OUT_OF_RANGE, "invalid_or_nonphysical_tool_payload");
            payload_j["tool_payload"] = {{"cog_xyz_mm", g.A(tp.cog_xyz_mm)}, {"load_verified", true}, {"mass_kg", g.D(tp.mass_kg)}, {"principal_inertia_kgm2", g.A(tp.principal_inertia_kgm2)}};
        }
        if (extras.optional_rated_envelope != nullptr) {
            const auto& re = *extras.optional_rated_envelope; robotcore::safety::ToolPayloadPod zp{}; zp.load_verified = true;
            if (!OkRng(re.min_derating_scale, 0.25, 1.0) || robotcore::safety::EvaluateToolPayloadEnvelope(re, zp).verdict != robotcore::safety::PayloadVerdict::VALID) return fail(TeachingHashStatus::NON_FINITE_OR_OUT_OF_RANGE, "invalid_rated_payload_envelope");
            if (extras.optional_payload != nullptr) {
                const auto pev = robotcore::safety::EvaluateToolPayloadEnvelope(re, *extras.optional_payload);
                if (pev.verdict != robotcore::safety::PayloadVerdict::VALID) return fail(TeachingHashStatus::POLICY_VIOLATION, "tool_payload_exceeds_rated_envelope");
                if (!(ctx.payload_velocity_scale <= pev.velocity_scale + 1.0e-9 && ctx.payload_accel_jerk_scale <= pev.accel_jerk_scale + 1.0e-9)) return fail(TeachingHashStatus::POLICY_VIOLATION, "payload_derating_scale_exceeds_envelope");
            }
            payload_j["rated_envelope"] = {{"max_axial_moment_nm", g.D(re.max_axial_moment_nm)}, {"max_flange_inertia_kgm2", g.D(re.max_flange_inertia_kgm2)}, {"max_radial_moment_nm", g.D(re.max_radial_moment_nm)}, {"max_static_moment_nm", g.D(re.max_static_moment_nm)}, {"min_derating_scale", g.D(re.min_derating_scale)}, {"rated_mass_kg", g.D(re.rated_mass_kg)}};
        }
        const nlohmann::json root{
            {"collision_policy", {{"floor_z_mm", g.D(cp.floor_z_mm)}, {"max_scene_age_ns", cp.max_scene_age_ns}, {"max_tcp_substep_mm", g.D(cp.max_tcp_substep_mm)}, {"radii", std::move(radii_j)}, {"safety_margin_mm", g.D(cp.safety_margin_mm)}, {"substeps_per_segment", cp.substeps_per_segment}, {"workpiece_torch_clearance_mm", g.D(cp.workpiece_torch_clearance_mm)}}},
            {"envelope", {{"corners_required", 64}, {"dpitch_max_deg", g.D(e.dpitch_max_deg)}, {"droll_max_deg", g.D(e.droll_max_deg)}, {"dx_max_mm", g.D(e.dx_max_mm)}, {"dy_max_mm", g.D(e.dy_max_mm)}, {"dyaw_max_deg", g.D(e.dyaw_max_deg)}, {"dz_max_mm", g.D(e.dz_max_mm)}}},
            {"execution_backend", kTeachingArtifactBackendSimOnly}, {"hardware_isolated", true}, {"max_world_age_ns", ctx.max_world_age_ns}, {"payload", std::move(payload_j)}, {"policy_version", ctx.pins.policy_version},
            {"require_clamp", ctx.pins.require_clamp}, {"require_fixture", ctx.pins.require_fixture}, {"require_sim_phase1", true}, {"require_verified_world", true}, {"required_object_ids", std::move(req_objs)},
            {"schema", "teaching-verification-policy/1.0"}, {"shield_accept_required", true}, {"singularity_check_required", true}, {"submit_rules", std::move(rules_j)}, {"t1_mode", true},
            {"t1_tcp_speed_limit_mm_s", kIsoT1LimitMmS}, {"verifier_version", extras.verifier_version}, {"workspace_zones", {{"axis", sort_z(azs)}, {"cartesian", sort_z(czs)}, {"revision", ctx.pins.workspace_zones_revision}}}
        };
        if (!g.ok) return fail(TeachingHashStatus::NON_FINITE_OR_OUT_OF_RANGE, "non_finite_verification_policy_field");
        const auto st = detail::FinalizeCanonicalJsonString(DumpStrict(root), out_sha, out_canon, det);
        if (st == TeachingHashStatus::OK && det != nullptr) det->clear();
        return st;
    } catch (...) { return fail(TeachingHashStatus::INVALID_INPUT, "internal_verification_policy_hash_exception"); }
}
}  // namespace robotcontroller::planning

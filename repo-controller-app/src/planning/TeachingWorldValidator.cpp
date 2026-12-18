// Strict semantic-world/1.0 SAX parser, geometry/graph/binding validator & provenance checks (AI-TEACH-01-CF01, R3).
#include "robotcontroller/planning/TeachingWorldSnapshot.hpp"
#include "CollisionInternal.hpp"
#include "robotcontroller/adapters/WeldJobAdapter.hpp"
#include "robotcontroller/planning/ApprovedSkillTemplateRegistry.hpp"
#include "robotcontroller/planning/ToolCatalogRegistry.hpp"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace robotcontroller::planning {
namespace {

constexpr std::size_t kMaxWorldJsonDepth = 64u, kMaxFrames = 32u, kMaxObstacles = 64u;
constexpr std::size_t kMaxWorkpieces = 16u, kMaxFixtures = 32u, kMaxClamps = 32u, kMaxSeams = 64u, kMaxRecipesPerSeam = 16u;

inline double CleanZero(double v) noexcept { return (v == 0.0) ? 0.0 : v; }

bool IsValidUtf8NoBomNoNul(std::string_view s, const char*& err) noexcept {
    if (s.empty()) { err = "empty_world_json"; return false; }
    if (s.size() > kMaxTeachingWorldJsonBytes) { err = "world_json_exceeds_max_bytes"; return false; }
    if (s.size() >= 3u && static_cast<unsigned char>(s[0]) == 0xEFu && static_cast<unsigned char>(s[1]) == 0xBBu && static_cast<unsigned char>(s[2]) == 0xBFu) {
        err = "utf8_bom_forbidden"; return false;
    }
    const auto* b = reinterpret_cast<const unsigned char*>(s.data());
    for (std::size_t i = 0u, n = s.size(); i < n;) {
        const unsigned char c0 = b[i];
        if (c0 == 0u) { err = "raw_nul_byte_forbidden"; return false; }
        if (c0 < 0x80u) { ++i; continue; }
        if (c0 >= 0xC2u && c0 <= 0xDFu) {
            if (i + 1u >= n || (b[i + 1u] & 0xC0u) != 0x80u) { err = "invalid_utf8_sequence"; return false; }
            i += 2u;
        } else if (c0 >= 0xE0u && c0 <= 0xEFu) {
            if (i + 2u >= n || (b[i + 1u] & 0xC0u) != 0x80u || (b[i + 2u] & 0xC0u) != 0x80u ||
                (c0 == 0xE0u && b[i + 1u] < 0xA0u) || (c0 == 0xEDu && b[i + 1u] >= 0xA0u)) { err = "invalid_utf8_sequence"; return false; }
            i += 3u;
        } else if (c0 >= 0xF0u && c0 <= 0xF4u) {
            if (i + 3u >= n || (b[i + 1u] & 0xC0u) != 0x80u || (b[i + 2u] & 0xC0u) != 0x80u || (b[i + 3u] & 0xC0u) != 0x80u ||
                (c0 == 0xF0u && b[i + 1u] < 0x90u) || (c0 == 0xF4u && b[i + 1u] > 0x8Fu)) { err = "invalid_utf8_sequence"; return false; }
            i += 4u;
        } else { err = "invalid_utf8_sequence"; return false; }
    }
    return true;
}

struct StrictWorldJsonSax final : nlohmann::json_sax<nlohmann::json> {
    struct Frame { nlohmann::json* node = nullptr; nlohmann::json* cur_val = nullptr; bool is_object = false; };
    nlohmann::json root{};
    std::array<Frame, kMaxWorldJsonDepth> frames{};
    std::size_t depth = 0u;
    bool has_root = false, failed = false;
    const char* reason = "json_parse_error";

    nlohmann::json* Attach(nlohmann::json val) {
        if (failed) { return nullptr; }
        if (depth == 0u) {
            if (has_root) { failed = true; reason = "multiple_root_values"; return nullptr; }
            has_root = true; root = std::move(val); return &root;
        }
        auto& top = frames[depth - 1u];
        if (top.is_object) {
            if (top.cur_val == nullptr) { failed = true; reason = "object_value_without_key"; return nullptr; }
            *top.cur_val = std::move(val); nlohmann::json* slot = top.cur_val; top.cur_val = nullptr; return slot;
        }
        top.node->push_back(std::move(val)); return &top.node->back();
    }
    bool StartContainer(bool is_obj) {
        if (failed) { return false; }
        if (depth >= kMaxWorldJsonDepth) { failed = true; reason = "json_depth_exceeded"; return false; }
        nlohmann::json* slot = Attach(is_obj ? nlohmann::json::object() : nlohmann::json::array());
        if (slot == nullptr) { return false; }
        frames[depth++] = Frame{slot, nullptr, is_obj}; return true;
    }
    bool EndContainer(bool is_obj) {
        if (failed || depth == 0u) { failed = true; return false; }
        const auto& top = frames[depth - 1u];
        if (top.is_object != is_obj || (is_obj && top.cur_val != nullptr)) { failed = true; return false; }
        --depth; return true;
    }
    bool null() override { return Attach(nullptr) != nullptr; }
    bool boolean(bool v) override { return Attach(v) != nullptr; }
    bool number_integer(number_integer_t v) override { return Attach(v) != nullptr; }
    bool number_unsigned(number_unsigned_t v) override { return Attach(v) != nullptr; }
    bool number_float(number_float_t v, const string_t&) override {
        if (!std::isfinite(v)) { failed = true; reason = "non_finite_float_rejected"; return false; }
        return Attach(CleanZero(v)) != nullptr;
    }
    bool string(string_t& v) override {
        if (v.find('\0') != std::string::npos) { failed = true; reason = "decoded_nul_in_string"; return false; }
        return Attach(std::move(v)) != nullptr;
    }
    bool binary(binary_t&) override { failed = true; reason = "binary_json_forbidden"; return false; }
    bool start_object(std::size_t) override { return StartContainer(true); }
    bool key(string_t& v) override {
        if (failed || depth == 0u) { failed = true; return false; }
        auto& top = frames[depth - 1u];
        if (!top.is_object || top.cur_val != nullptr) { failed = true; return false; }
        if (v.find('\0') != std::string::npos) { failed = true; reason = "decoded_nul_in_key"; return false; }
        auto [it, inserted] = top.node->emplace(std::move(v), nlohmann::json(nullptr));
        if (!inserted) { failed = true; reason = "duplicate_json_key"; return false; }
        top.cur_val = &it.value(); return true;
    }
    bool end_object() override { return EndContainer(true); }
    bool start_array(std::size_t) override { return StartContainer(false); }
    bool end_array() override { return EndContainer(false); }
    bool parse_error(std::size_t, const std::string&, const nlohmann::detail::exception&) override {
        failed = true; reason = "json_syntax_error"; return false;
    }
};

bool ReqStr(const nlohmann::json& j, const char* k, std::string& out) {
    const auto it = j.find(k); return it != j.end() && it->is_string() && ((out = it->get<std::string>()), true);
}
bool ReqSafeId(const nlohmann::json& j, const char* k, std::string& out) { return ReqStr(j, k, out) && IsSafeCatalogId(out); }
bool ReqStrictPosU64(const nlohmann::json& j, const char* k, uint64_t& out) noexcept {
    const auto it = j.find(k);
    if (it == j.end() || !it->is_number_integer()) { return false; }
    if (it->is_number_unsigned()) { const uint64_t v = it->get<uint64_t>(); return v >= 1ULL && ((out = v), true); }
    const int64_t s = it->get<int64_t>(); return s >= 1 && ((out = static_cast<uint64_t>(s)), true);
}
template <std::size_t N>
bool ReqFiniteArray(const nlohmann::json& j, const char* k, std::array<double, N>& out) noexcept {
    const auto it = j.find(k);
    if (it == j.end() || !it->is_array() || it->size() != N) { return false; }
    for (std::size_t i = 0u; i < N; ++i) {
        if (!(*it)[i].is_number()) { return false; }
        const double v = (*it)[i].get<double>();
        if (!std::isfinite(v)) { return false; }
        out[i] = CleanZero(v);
    }
    return true;
}
TeachingWorldStatus Fail(TeachingWorldSnapshot& out, std::string& out_detail, TeachingWorldStatus st, const char* msg) {
    out = {}; out_detail = msg; return st;
}
bool ContainsStr(const std::vector<std::string>& v, const std::string& k) noexcept {
    return std::find(v.begin(), v.end(), k) != v.end();
}

bool ValidateObjectList(const nlohmann::json& arr, std::size_t max_items, const char* expected_kind,
                        const std::vector<std::string>& known_frames, const std::vector<TeachingWorldObb>& obstacles,
                        std::vector<std::string>& seen_objs, std::vector<std::string>& seen_obs,
                        std::vector<TeachingWorldObject>& out_list, TeachingWorldStatus& err, const char*& msg) {
    if (!arr.is_array() || arr.size() > max_items) { err = TeachingWorldStatus::SCHEMA_INVALID; msg = "invalid_semantic_object_array"; return false; }
    out_list.reserve(arr.size());
    for (const auto& item : arr) {
        if (!item.is_object() || item.size() != 3u) { err = TeachingWorldStatus::SCHEMA_INVALID; msg = "invalid_semantic_object_shape"; return false; }
        TeachingWorldObject obj{};
        if (!ReqSafeId(item, "object_id", obj.object_id) || !ReqSafeId(item, "frame_id", obj.frame_id) || !ReqSafeId(item, "obstacle_id", obj.obstacle_id)) {
            err = TeachingWorldStatus::SCHEMA_INVALID; msg = "invalid_semantic_object_id"; return false;
        }
        if (ContainsStr(seen_objs, obj.object_id)) { err = TeachingWorldStatus::REFERENCE_INVALID; msg = "duplicate_semantic_object_id"; return false; }
        if (ContainsStr(seen_obs, obj.obstacle_id)) { err = TeachingWorldStatus::REFERENCE_INVALID; msg = "duplicate_obstacle_binding"; return false; }
        if (!ContainsStr(known_frames, obj.frame_id)) { err = TeachingWorldStatus::REFERENCE_INVALID; msg = "object_unknown_frame_id"; return false; }
        const auto oit = std::find_if(obstacles.begin(), obstacles.end(), [&](const TeachingWorldObb& o) { return o.obstacle_id == obj.obstacle_id; });
        if (oit == obstacles.end() || oit->kind != expected_kind || oit->frame_id != obj.frame_id) {
            err = TeachingWorldStatus::REFERENCE_INVALID; msg = "object_obstacle_kind_or_frame_mismatch"; return false;
        }
        seen_objs.push_back(obj.object_id); seen_obs.push_back(obj.obstacle_id); out_list.push_back(std::move(obj));
    }
    return true;
}

}  // namespace

namespace detail {

TeachingWorldStatus ParseAndValidateSemanticWorldJson(
    std::string_view raw_json, uint64_t captured_monotonic_ns,
    const TeachingWorldValidationPolicy& policy, TeachingWorldSnapshot& out_snap, std::string& out_detail) noexcept {
    try {
        out_snap = {}; out_detail.clear();
        if (!std::isfinite(policy.min_scan_confidence) || policy.min_scan_confidence < 0.0 || policy.min_scan_confidence > 1.0)
            return Fail(out_snap, out_detail, TeachingWorldStatus::WORLD_PROVENANCE_INVALID, "invalid_min_scan_confidence_policy");
        if (captured_monotonic_ns == 0ULL)
            return Fail(out_snap, out_detail, TeachingWorldStatus::WORLD_CLOCK_MISMATCH, "captured_monotonic_ns_must_be_positive");
        const char* utf8_err = nullptr;
        if (!IsValidUtf8NoBomNoNul(raw_json, utf8_err)) return Fail(out_snap, out_detail, TeachingWorldStatus::PARSE_ERROR, utf8_err);
        StrictWorldJsonSax sax{};
        const bool ok = nlohmann::json::sax_parse(raw_json.begin(), raw_json.end(), &sax, nlohmann::json::input_format_t::json, true, false);
        if (!ok || sax.failed || !sax.has_root || sax.depth != 0u || !sax.root.is_object())
            return Fail(out_snap, out_detail, TeachingWorldStatus::PARSE_ERROR, sax.failed ? sax.reason : "root_must_be_json_object");

        const auto& j = sax.root;
        if (j.size() != 11u) return Fail(out_snap, out_detail, TeachingWorldStatus::SCHEMA_INVALID, "root_key_count_mismatch");
        TeachingWorldSnapshot s{}; s.captured_ns = captured_monotonic_ns;
        std::string sv;
        if (!ReqStr(j, "schema_version", sv) || sv != kTeachingSemanticWorldSchemaV10)
            return Fail(out_snap, out_detail, TeachingWorldStatus::SCHEMA_INVALID, "unsupported_semantic_world_schema");
        if (!ReqSafeId(j, "world_id", s.world_id) || !ReqStr(j, "world_kind", s.world_kind) ||
            (s.world_kind != "static" && s.world_kind != "belief" && s.world_kind != "sim") ||
            !ReqStrictPosU64(j, "revision", s.revision) || !ReqStrictPosU64(j, "calibration_revision", s.calibration_revision))
            return Fail(out_snap, out_detail, TeachingWorldStatus::SCHEMA_INVALID, "invalid_root_world_fields");

        const auto pit = j.find("provenance");
        if (pit == j.end() || !pit->is_object()) return Fail(out_snap, out_detail, TeachingWorldStatus::SCHEMA_INVALID, "missing_provenance_object");
        const auto& prov = *pit; std::size_t prov_expected = 3u;
        if (!ReqStr(prov, "source", s.provenance_source) ||
            (s.provenance_source != "CAD" && s.provenance_source != "CALIBRATED_SCAN" && s.provenance_source != "SIM_FIXTURE") ||
            !ReqStr(prov, "clock_domain", s.clock_domain) || (s.clock_domain != "MONOTONIC" && s.clock_domain != "SIMULATION") ||
            !ReqSafeId(prov, "source_id", s.provenance_source_id))
            return Fail(out_snap, out_detail, TeachingWorldStatus::SCHEMA_INVALID, "invalid_provenance_fields");
        if (const auto cit = prov.find("confidence"); cit != prov.end()) {
            ++prov_expected;
            if (!cit->is_number()) return Fail(out_snap, out_detail, TeachingWorldStatus::SCHEMA_INVALID, "invalid_provenance_confidence_type");
            const double c = cit->get<double>();
            if (!std::isfinite(c) || c < 0.0 || c > 1.0) return Fail(out_snap, out_detail, TeachingWorldStatus::SCHEMA_INVALID, "invalid_provenance_confidence_range");
            s.has_provenance_confidence = true; s.provenance_confidence = CleanZero(c);
        }
        if (const auto mit = prov.find("model_sha256"); mit != prov.end()) {
            ++prov_expected;
            if (!mit->is_string() || !IsValidSha256Hex64(mit->get<std::string>()))
                return Fail(out_snap, out_detail, TeachingWorldStatus::SCHEMA_INVALID, "invalid_provenance_model_sha256");
            s.provenance_model_sha256 = mit->get<std::string>();
        }
        if (prov.size() != prov_expected) return Fail(out_snap, out_detail, TeachingWorldStatus::SCHEMA_INVALID, "unexpected_provenance_field");

        const auto sit = j.find("snapshot");
        if (sit == j.end() || !sit->is_object() || sit->size() != 7u)
            return Fail(out_snap, out_detail, TeachingWorldStatus::SCHEMA_INVALID, "invalid_inner_snapshot_object");
        const auto& snap = *sit; std::string snap_sv; uint64_t snap_rev = 0ULL;
        if (!ReqStr(snap, "schema_version", snap_sv) || snap_sv != kTeachingInnerSnapshotSchemaV01 ||
            !ReqStrictPosU64(snap, "ts_ns", s.snapshot_ts_ns) || !ReqStrictPosU64(snap, "scene_revision", snap_rev) || !ReqSafeId(snap, "producer", s.producer))
            return Fail(out_snap, out_detail, TeachingWorldStatus::SCHEMA_INVALID, "invalid_inner_snapshot_header");
        const auto uit = snap.find("units"); std::string u_len, u_ang;
        if (uit == snap.end() || !uit->is_object() || uit->size() != 2u ||
            !ReqStr(*uit, "length", u_len) || u_len != "mm" || !ReqStr(*uit, "angle", u_ang) || u_ang != "rad")
            return Fail(out_snap, out_detail, TeachingWorldStatus::SCHEMA_INVALID, "invalid_snapshot_units");
        const auto fit = snap.find("frames"), oit = snap.find("obstacles");
        if (fit == snap.end() || !fit->is_array() || fit->size() > kMaxFrames || oit == snap.end() || !oit->is_array() || oit->size() > kMaxObstacles)
            return Fail(out_snap, out_detail, TeachingWorldStatus::SCHEMA_INVALID, "invalid_snapshot_arrays");
        if (s.revision != snap_rev) return Fail(out_snap, out_detail, TeachingWorldStatus::WORLD_REVISION_MISMATCH, "world_revision_ne_scene_revision");
        if (oit->empty()) return Fail(out_snap, out_detail, TeachingWorldStatus::WORLD_EMPTY, "world_snapshot_has_zero_obstacles");

        std::vector<std::string> known_frames; known_frames.reserve(fit->size() + 1u); known_frames.push_back("base");
        s.frames.reserve(fit->size());
        for (const auto& fj : *fit) {
            if (!fj.is_object() || fj.size() != 3u) return Fail(out_snap, out_detail, TeachingWorldStatus::SCHEMA_INVALID, "invalid_frame_object");
            TeachingWorldFrame fr{};
            if (!ReqSafeId(fj, "frame_id", fr.frame_id) || !ReqSafeId(fj, "parent_id", fr.parent_id) || !ReqFiniteArray<16>(fj, "transform_parent_to_frame", fr.transform_parent_to_frame))
                return Fail(out_snap, out_detail, TeachingWorldStatus::SCHEMA_INVALID, "invalid_frame_fields");
            if (fr.frame_id == "base" || fr.frame_id == fr.parent_id || ContainsStr(known_frames, fr.frame_id))
                return Fail(out_snap, out_detail, TeachingWorldStatus::REFERENCE_INVALID, "invalid_or_duplicate_frame_id");
            std::array<double, 16> inv{}; double err = 1.0;
            if (!adapters::VerifyRigidTransformAndInverse(fr.transform_parent_to_frame, inv, err))
                return Fail(out_snap, out_detail, TeachingWorldStatus::GEOMETRY_INVALID, "invalid_frame_se3_transform");
            known_frames.push_back(fr.frame_id); s.frames.push_back(std::move(fr));
        }
        for (const auto& fr : s.frames) {
            std::string cur = fr.parent_id; std::size_t hops = 0u;
            while (cur != "base") {
                if (++hops > s.frames.size()) return Fail(out_snap, out_detail, TeachingWorldStatus::REFERENCE_INVALID, "cyclic_frame_graph");
                const auto it = std::find_if(s.frames.begin(), s.frames.end(), [&](const TeachingWorldFrame& x) { return x.frame_id == cur; });
                if (it == s.frames.end()) return Fail(out_snap, out_detail, TeachingWorldStatus::REFERENCE_INVALID, "orphan_frame_parent");
                cur = it->parent_id;
            }
        }

        s.obstacles.reserve(oit->size());
        for (const auto& oj : *oit) {
            if (!oj.is_object() || oj.size() != 6u) return Fail(out_snap, out_detail, TeachingWorldStatus::SCHEMA_INVALID, "invalid_obstacle_object");
            TeachingWorldObb ob{};
            if (!ReqSafeId(oj, "obstacle_id", ob.obstacle_id) || !ReqSafeId(oj, "frame_id", ob.frame_id) ||
                !ReqStr(oj, "kind", ob.kind) || (ob.kind != "table" && ob.kind != "fixture" && ob.kind != "workpiece" && ob.kind != "keepout") ||
                !ReqFiniteArray<3>(oj, "center_mm", ob.center_mm) || !ReqFiniteArray<3>(oj, "half_extents_mm", ob.half_extents_mm) || !ReqFiniteArray<4>(oj, "quat_wxyz", ob.quat_wxyz))
                return Fail(out_snap, out_detail, TeachingWorldStatus::SCHEMA_INVALID, "invalid_obstacle_fields");
            if (!ContainsStr(known_frames, ob.frame_id) || std::any_of(s.obstacles.begin(), s.obstacles.end(), [&](const TeachingWorldObb& x) { return x.obstacle_id == ob.obstacle_id; }))
                return Fail(out_snap, out_detail, TeachingWorldStatus::REFERENCE_INVALID, "duplicate_obstacle_or_unknown_frame");
            if (!detail::BoundedPt(ob.center_mm)) return Fail(out_snap, out_detail, TeachingWorldStatus::GEOMETRY_INVALID, "obstacle_center_out_of_bounds");
            for (double he : ob.half_extents_mm)
                if (he <= 0.0 || he > detail::kMaxHalfExtMm) return Fail(out_snap, out_detail, TeachingWorldStatus::GEOMETRY_INVALID, "obstacle_half_extent_invalid");
            const double qn = std::hypot(std::hypot(ob.quat_wxyz[0], ob.quat_wxyz[1]), std::hypot(ob.quat_wxyz[2], ob.quat_wxyz[3]));
            if (!std::isfinite(qn) || std::fabs(qn - 1.0) > 1e-3) return Fail(out_snap, out_detail, TeachingWorldStatus::GEOMETRY_INVALID, "obstacle_quat_norm_invalid");
            s.obstacles.push_back(std::move(ob));
        }

        const auto wpit = j.find("workpieces"), fxit = j.find("fixtures"), clit = j.find("clamps"), smit = j.find("seams");
        if (wpit == j.end() || !wpit->is_array() || fxit == j.end() || !fxit->is_array() ||
            clit == j.end() || !clit->is_array() || smit == j.end() || !smit->is_array() || smit->size() > kMaxSeams)
            return Fail(out_snap, out_detail, TeachingWorldStatus::SCHEMA_INVALID, "invalid_semantic_collection_arrays");
        if (wpit->empty() || smit->empty()) return Fail(out_snap, out_detail, TeachingWorldStatus::WORLD_REQUIRED_OBJECT_MISSING, "missing_mandatory_workpiece_or_seam");
        std::vector<std::string> seen_objs, seen_obs; TeachingWorldStatus obj_err = TeachingWorldStatus::OK; const char* obj_msg = "";
        if (!ValidateObjectList(*wpit, kMaxWorkpieces, "workpiece", known_frames, s.obstacles, seen_objs, seen_obs, s.workpieces, obj_err, obj_msg) ||
            !ValidateObjectList(*fxit, kMaxFixtures, "fixture", known_frames, s.obstacles, seen_objs, seen_obs, s.fixtures, obj_err, obj_msg) ||
            !ValidateObjectList(*clit, kMaxClamps, "keepout", known_frames, s.obstacles, seen_objs, seen_obs, s.clamps, obj_err, obj_msg))
            return Fail(out_snap, out_detail, obj_err, obj_msg);

        s.seams.reserve(smit->size());
        for (const auto& sj : *smit) {
            if (!sj.is_object() || sj.size() != 7u) return Fail(out_snap, out_detail, TeachingWorldStatus::SCHEMA_INVALID, "invalid_seam_object");
            TeachingWorldSeam sm{};
            if (!ReqSafeId(sj, "seam_id", sm.seam_id) || !ReqSafeId(sj, "workpiece_id", sm.workpiece_id) || !ReqSafeId(sj, "frame_id", sm.frame_id) ||
                !ReqSafeId(sj, "path_ref", sm.path_ref) || !ReqSafeId(sj, "entry_pose_ref", sm.entry_pose_ref) || !ReqSafeId(sj, "exit_pose_ref", sm.exit_pose_ref))
                return Fail(out_snap, out_detail, TeachingWorldStatus::SCHEMA_INVALID, "invalid_seam_fields");
            const auto rit = sj.find("approved_recipe_ids");
            if (rit == sj.end() || !rit->is_array() || rit->empty() || rit->size() > kMaxRecipesPerSeam)
                return Fail(out_snap, out_detail, TeachingWorldStatus::SCHEMA_INVALID, "invalid_seam_recipe_array");
            sm.approved_recipe_ids.reserve(rit->size());
            for (const auto& rj : *rit) {
                if (!rj.is_string()) return Fail(out_snap, out_detail, TeachingWorldStatus::SCHEMA_INVALID, "invalid_seam_recipe_type");
                const std::string rid = rj.get<std::string>();
                if (!IsSafeCatalogId(rid) || ContainsStr(sm.approved_recipe_ids, rid))
                    return Fail(out_snap, out_detail, TeachingWorldStatus::SCHEMA_INVALID, "invalid_or_duplicate_seam_recipe_id");
                sm.approved_recipe_ids.push_back(rid);
            }
            const auto wpi = std::find_if(s.workpieces.begin(), s.workpieces.end(), [&](const TeachingWorldObject& w) { return w.object_id == sm.workpiece_id; });
            if (wpi == s.workpieces.end() || wpi->frame_id != sm.frame_id || std::any_of(s.seams.begin(), s.seams.end(), [&](const TeachingWorldSeam& x) { return x.seam_id == sm.seam_id; }))
                return Fail(out_snap, out_detail, TeachingWorldStatus::REFERENCE_INVALID, "invalid_or_duplicate_seam_binding");
            s.seams.push_back(std::move(sm));
        }

        if ((s.world_kind == "sim") != (s.clock_domain == "SIMULATION"))
            return Fail(out_snap, out_detail, TeachingWorldStatus::WORLD_CLOCK_MISMATCH, "world_kind_clock_domain_mismatch");
        if (s.provenance_source == "SIM_FIXTURE" && s.world_kind != "sim")
            return Fail(out_snap, out_detail, TeachingWorldStatus::WORLD_PROVENANCE_INVALID, "sim_fixture_requires_sim_world");
        if (s.provenance_source == "CAD" && s.world_kind == "belief")
            return Fail(out_snap, out_detail, TeachingWorldStatus::WORLD_PROVENANCE_INVALID, "cad_source_cannot_be_belief_world");
        if (s.provenance_source == "CALIBRATED_SCAN" &&
            (s.world_kind != "belief" || !s.has_provenance_confidence || s.provenance_confidence < policy.min_scan_confidence || !IsValidSha256Hex64(s.provenance_model_sha256)))
            return Fail(out_snap, out_detail, TeachingWorldStatus::WORLD_PROVENANCE_INVALID, "calibrated_scan_provenance_quality_invalid");
        if (policy.require_sim_phase1 && s.world_kind != "sim")
            return Fail(out_snap, out_detail, TeachingWorldStatus::WORLD_PROVENANCE_INVALID, "phase1_requires_sim_world");
        if ((policy.require_fixture && s.fixtures.empty()) || (policy.require_clamp && s.clamps.empty()))
            return Fail(out_snap, out_detail, TeachingWorldStatus::WORLD_REQUIRED_OBJECT_MISSING, "missing_mandatory_fixture_or_clamp");
        for (const auto& req_id : policy.required_object_ids)
            if (!IsSafeCatalogId(req_id) || !ContainsStr(seen_objs, req_id))
                return Fail(out_snap, out_detail, TeachingWorldStatus::WORLD_REQUIRED_OBJECT_MISSING, "missing_required_named_object");

        s.canonical_world_json = j.dump(-1, ' ', false, nlohmann::json::error_handler_t::strict);
        s.canonical_snapshot_json = snap.dump(-1, ' ', false, nlohmann::json::error_handler_t::strict);
        out_snap = std::move(s);
        return TeachingWorldStatus::OK;
    } catch (...) {
        out_snap = {};
        try { out_detail = "internal_validator_exception"; } catch (...) { out_detail.clear(); }
        return TeachingWorldStatus::PARSE_ERROR;
    }
}

}  // namespace detail
}  // namespace robotcontroller::planning

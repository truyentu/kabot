// Strict semantic-skill-flow/1.0 SAX parser, closed schema & seam-group binding resolver (AI-TEACH-01-CF04, R2).
#include "robotcontroller/exec/SemanticSkillFlowResolver.hpp"
#include "robotcontroller/planning/ApprovedSkillTemplateRegistry.hpp"
#include "robotcontroller/planning/CellSafetyPayloadAndBundle.hpp"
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

namespace robotcontroller::exec {
namespace {
bool IsDosDeviceView(std::string_view s) noexcept {
    if (s.size() != 3u && s.size() != 4u) { return false; }
    char u[4]{};
    for (std::size_t i = 0u; i < s.size(); ++i) { u[i] = (s[i] >= 'a' && s[i] <= 'z') ? static_cast<char>(s[i] - 32) : s[i]; }
    const std::string_view sv(u, s.size());
    if (s.size() == 3u) { return sv == "CON" || sv == "PRN" || sv == "AUX" || sv == "NUL"; }
    return (sv.substr(0u, 3u) == "COM" || sv.substr(0u, 3u) == "LPT") && u[3] >= '1' && u[3] <= '9';
}
}  // namespace

namespace detail {

bool IsSafeExecId(std::string_view s) noexcept {
    if (s.empty() || s.size() > 128u || IsDosDeviceView(s)) { return false; }
    for (unsigned char c : s) {
        if (!((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '_' || c == '-')) { return false; }
    }
    return true;
}

bool IsValidSemanticNodeId(std::string_view s) noexcept {
    if (s.empty() || s.size() > kMaxSemanticNodeIdBytes || IsDosDeviceView(s)) { return false; }
    const unsigned char c0 = static_cast<unsigned char>(s[0]);
    if (!((c0 >= 'a' && c0 <= 'z') || (c0 >= 'A' && c0 <= 'Z'))) { return false; }
    for (std::size_t i = 1u; i < s.size(); ++i) {
        const unsigned char c = static_cast<unsigned char>(s[i]);
        if (!((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '_')) { return false; }
    }
    return true;
}

void ClearParsedFlow(ParsedSemanticSkillFlow& out) noexcept {
    out.schema_version.clear(); out.world_id.clear(); out.catalog_id.clear();
    out.canonical_semantic_json.clear(); out.semantic_sha256.clear();
    out.world_revision = 0ULL; out.catalog_revision = 0ULL;
    out.nodes.clear(); out.groups.clear();
}

}  // namespace detail

namespace {

constexpr std::size_t kMaxFlowJsonDepth = 64u;

inline SemanticResolveStatus SetFail(SemanticResolveStatus st, const char* msg, std::string* out_detail) {
    if (out_detail != nullptr) { *out_detail = msg; }
    return st;
}

bool IsValidUtf8NoBomNoNul(std::string_view s, const char*& err) noexcept {
    if (s.empty()) { err = "empty_semantic_flow_json"; return false; }
    if (s.size() > kMaxSemanticFlowJsonBytes) { err = "semantic_flow_json_exceeds_max_bytes"; return false; }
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

struct StrictFlowJsonSax final : nlohmann::json_sax<nlohmann::json> {
    struct Frame { nlohmann::json* node = nullptr; nlohmann::json* cur_val = nullptr; bool is_object = false; };
    nlohmann::json root{};
    std::array<Frame, kMaxFlowJsonDepth> frames{};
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
        if (depth >= kMaxFlowJsonDepth) { failed = true; reason = "json_depth_exceeded"; return false; }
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
        return Attach((v == 0.0) ? 0.0 : v) != nullptr;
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
        if (!failed) { failed = true; reason = "json_syntax_error"; }
        return false;
    }
};

bool ReqStr(const nlohmann::json& j, const char* k, std::string& out) {
    const auto it = j.find(k); return it != j.end() && it->is_string() && ((out = it->get<std::string>()), true);
}
bool ReqSafeId(const nlohmann::json& j, const char* k, std::string& out) {
    return ReqStr(j, k, out) && detail::IsSafeExecId(out);
}
bool ReqStrictPosU64(const nlohmann::json& j, const char* k, uint64_t& out) {
    const auto it = j.find(k);
    if (it == j.end() || !it->is_number_integer()) { return false; }
    if (it->is_number_unsigned()) { const uint64_t v = it->get<uint64_t>(); return v >= 1ULL && ((out = v), true); }
    const int64_t s = it->get<int64_t>(); return s >= 1 && ((out = static_cast<uint64_t>(s)), true);
}

bool ParseNodeObject(const nlohmann::json& nj, SemanticFlowNode& out, const char*& err) {
    if (!nj.is_object() || nj.size() != 4u) { err = "node_object_key_count_mismatch"; return false; }
    if (!ReqStr(nj, "node_id", out.node_id) || !detail::IsValidSemanticNodeId(out.node_id)) { err = "invalid_semantic_node_id"; return false; }
    if (!ReqStr(nj, "skill_id", out.skill_id) || !ReqStr(nj, "version", out.version) || out.version != planning::kTeachingSkillVersionV10) {
        err = "invalid_node_skill_or_version"; return false;
    }
    const auto ait = nj.find("args");
    if (ait == nj.end() || !ait->is_object()) { err = "node_args_not_object"; return false; }
    const auto& args = *ait;
    if (out.skill_id == "SelectSeam") {
        if (args.size() != 3u || !ReqSafeId(args, "workpiece_ref", out.workpiece_ref) ||
            !ReqSafeId(args, "seam_ref", out.seam_ref) || !ReqSafeId(args, "recipe_ref", out.recipe_ref)) {
            err = "invalid_select_seam_args"; return false;
        }
        return true;
    }
    if (out.skill_id == "MoveToApprovedPose") {
        if (args.size() != 1u || !ReqSafeId(args, "pose_ref", out.pose_ref)) { err = "invalid_move_pose_args"; return false; }
        return true;
    }
    if (out.skill_id == "FollowSeam") {
        if (args.size() != 1u || !ReqSafeId(args, "seam_ref", out.seam_ref)) { err = "invalid_follow_seam_args"; return false; }
        return true;
    }
    err = "unknown_semantic_skill_id";
    return false;
}

}  // namespace

const char* ToString(SemanticResolveStatus status) noexcept {
    static const char* const kNames[] = {
        "OK", "PARSE_ERROR", "SCHEMA_INVALID", "CONTEXT_INVALID", "CONTEXT_MISMATCH",
        "SEMANTIC_SEQUENCE_INVALID", "REFERENCE_INVALID", "LOWERING_ERROR", "NATIVE_IR_POLICY_VIOLATION"
    };
    const auto idx = static_cast<std::size_t>(status);
    return (idx < (sizeof(kNames) / sizeof(kNames[0]))) ? kNames[idx] : "UNKNOWN";
}

SemanticResolveStatus ResolveSemanticSkillFlow(
    std::string_view raw_semantic_flow_json, const planning::TeachingWorldSnapshot& world,
    const planning::TeachingSkillCatalog& catalog, const planning::TeachingApprovedAssets& assets,
    ParsedSemanticSkillFlow& out_flow, bool require_sim_phase1, std::string* out_detail) noexcept {
    try {
        detail::ClearParsedFlow(out_flow);
        if (out_detail != nullptr) { out_detail->clear(); }
        if (!planning::VerifyTeachingWorldDigestIntegrity(world)) return SetFail(SemanticResolveStatus::CONTEXT_INVALID, "world_integrity_invalid", out_detail);
        if (require_sim_phase1 && (world.world_kind != "sim" || world.clock_domain != "SIMULATION"))
            return SetFail(SemanticResolveStatus::CONTEXT_INVALID, "phase1_requires_sim_world", out_detail);
        if (!planning::VerifyTeachingSkillCatalogIntegrity(catalog)) return SetFail(SemanticResolveStatus::CONTEXT_INVALID, "catalog_integrity_invalid", out_detail);
        if (!planning::VerifyTeachingApprovedAssetsIntegrity(assets)) return SetFail(SemanticResolveStatus::CONTEXT_INVALID, "assets_integrity_invalid", out_detail);
        if (planning::VerifyWorldAssetBindings(world, assets) != planning::TeachingCatalogStatus::OK)
            return SetFail(SemanticResolveStatus::CONTEXT_INVALID, "world_asset_bindings_invalid", out_detail);

        const char* utf8_err = nullptr;
        if (!IsValidUtf8NoBomNoNul(raw_semantic_flow_json, utf8_err)) return SetFail(SemanticResolveStatus::PARSE_ERROR, utf8_err, out_detail);
        StrictFlowJsonSax sax{};
        if (!nlohmann::json::sax_parse(raw_semantic_flow_json.begin(), raw_semantic_flow_json.end(), &sax, nlohmann::json::input_format_t::json, true, false) ||
            sax.failed || !sax.has_root || sax.depth != 0u || !sax.root.is_object()) {
            return SetFail(SemanticResolveStatus::PARSE_ERROR, sax.failed ? sax.reason : "root_must_be_json_object", out_detail);
        }

        const auto& j = sax.root;
        ParsedSemanticSkillFlow f{};
        if (j.size() != 6u || !ReqStr(j, "schema_version", f.schema_version) || f.schema_version != kSemanticSkillFlowSchemaV10 ||
            !ReqSafeId(j, "world_id", f.world_id) || !ReqStrictPosU64(j, "world_revision", f.world_revision) ||
            !ReqSafeId(j, "catalog_id", f.catalog_id) || !ReqStrictPosU64(j, "catalog_revision", f.catalog_revision)) {
            return SetFail(SemanticResolveStatus::SCHEMA_INVALID, "invalid_semantic_flow_root", out_detail);
        }
        const auto nit = j.find("nodes");
        if (nit == j.end() || !nit->is_array() || nit->size() < kMinSemanticFlowNodes || nit->size() > kMaxSemanticFlowNodes) {
            return SetFail(SemanticResolveStatus::SCHEMA_INVALID, "invalid_semantic_nodes_array_bounds", out_detail);
        }
        f.nodes.reserve(nit->size());
        for (const auto& nj : *nit) {
            SemanticFlowNode nd{}; const char* nerr = nullptr;
            if (!ParseNodeObject(nj, nd, nerr)) return SetFail(SemanticResolveStatus::SCHEMA_INVALID, nerr, out_detail);
            f.nodes.push_back(std::move(nd));
        }

        if (f.world_id != world.world_id || f.world_revision != world.revision ||
            f.catalog_id != catalog.catalog_id || f.catalog_revision != catalog.revision) {
            return SetFail(SemanticResolveStatus::CONTEXT_MISMATCH, "world_or_catalog_binding_mismatch", out_detail);
        }
        if ((f.nodes.size() % 4u) != 0u) return SetFail(SemanticResolveStatus::SEMANTIC_SEQUENCE_INVALID, "node_count_not_multiple_of_4", out_detail);

        std::vector<std::string_view> seen_node_ids, seen_seams;
        seen_node_ids.reserve(f.nodes.size());
        seen_seams.reserve(f.nodes.size() / 4u);
        std::string_view bound_workpiece;
        f.groups.reserve(f.nodes.size() / 4u);
        for (std::size_t idx = 0u; idx < f.nodes.size(); idx += 4u) {
            const auto& n0 = f.nodes[idx + 0u]; const auto& n1 = f.nodes[idx + 1u];
            const auto& n2 = f.nodes[idx + 2u]; const auto& n3 = f.nodes[idx + 3u];
            const std::array<const SemanticFlowNode*, 4u> grp{&n0, &n1, &n2, &n3};
            constexpr std::array<const char*, 4u> kOrder{{"SelectSeam", "MoveToApprovedPose", "FollowSeam", "MoveToApprovedPose"}};
            for (std::size_t k = 0u; k < 4u; ++k) {
                if (std::find(seen_node_ids.begin(), seen_node_ids.end(), std::string_view(grp[k]->node_id)) != seen_node_ids.end())
                    return SetFail(SemanticResolveStatus::SEMANTIC_SEQUENCE_INVALID, "duplicate_semantic_node_id", out_detail);
                seen_node_ids.push_back(grp[k]->node_id);
                if (grp[k]->skill_id != kOrder[k]) return SetFail(SemanticResolveStatus::SEMANTIC_SEQUENCE_INVALID, "invalid_seam_group_skill_order", out_detail);
                const auto* sp = planning::FindTeachingSkill(catalog, grp[k]->skill_id);
                if (sp == nullptr || sp->version != grp[k]->version) return SetFail(SemanticResolveStatus::CONTEXT_INVALID, "skill_not_in_verified_catalog", out_detail);
            }
            const auto* seam = planning::FindTeachingWorldSeam(world, n0.seam_ref);
            if (seam == nullptr) return SetFail(SemanticResolveStatus::REFERENCE_INVALID, "unknown_seam_ref", out_detail);
            if (std::find(seen_seams.begin(), seen_seams.end(), std::string_view(seam->seam_id)) != seen_seams.end())
                return SetFail(SemanticResolveStatus::SEMANTIC_SEQUENCE_INVALID, "repeated_seam_forbidden", out_detail);
            if (seam->workpiece_id != n0.workpiece_ref) return SetFail(SemanticResolveStatus::SEMANTIC_SEQUENCE_INVALID, "seam_workpiece_mismatch", out_detail);
            if (!bound_workpiece.empty() && bound_workpiece != n0.workpiece_ref)
                return SetFail(SemanticResolveStatus::SEMANTIC_SEQUENCE_INVALID, "multi_workpiece_operation_forbidden", out_detail);
            if (n1.pose_ref != seam->entry_pose_ref || n2.seam_ref != seam->seam_id || n3.pose_ref != seam->exit_pose_ref)
                return SetFail(SemanticResolveStatus::SEMANTIC_SEQUENCE_INVALID, "seam_group_entry_follow_exit_mismatch", out_detail);

            planning::TeachingApprovedRecipeEntry rec_check{};
            if (planning::ResolveSeamExactRecipe(world, assets, seam->seam_id, n0.recipe_ref, rec_check) != planning::TeachingCatalogStatus::OK)
                return SetFail(SemanticResolveStatus::REFERENCE_INVALID, "unapproved_or_missing_seam_recipe", out_detail);
            if (planning::FindApprovedPose(assets, seam->entry_pose_ref) == nullptr ||
                planning::FindApprovedPose(assets, seam->exit_pose_ref) == nullptr ||
                planning::FindApprovedPath(assets, seam->path_ref) == nullptr) {
                return SetFail(SemanticResolveStatus::REFERENCE_INVALID, "missing_approved_pose_or_path", out_detail);
            }
            bound_workpiece = seam->workpiece_id;
            seen_seams.push_back(seam->seam_id);
            f.groups.push_back(SemanticSeamGroup{
                n0.node_id, n1.node_id, n2.node_id, n3.node_id,
                seam->workpiece_id, seam->seam_id, seam->frame_id, n0.recipe_ref,
                seam->entry_pose_ref, seam->exit_pose_ref, seam->path_ref
            });
        }

        f.canonical_semantic_json = j.dump(-1, ' ', false, nlohmann::json::error_handler_t::strict);
        f.semantic_sha256 = planning::ComputeSha256Hex(f.canonical_semantic_json.data(), f.canonical_semantic_json.size());
        if (!planning::IsValidSha256Hex64(f.semantic_sha256)) return SetFail(SemanticResolveStatus::PARSE_ERROR, "semantic_digest_computation_failed", out_detail);
        out_flow = std::move(f);
        return SemanticResolveStatus::OK;
    } catch (...) {
        detail::ClearParsedFlow(out_flow);
        if (out_detail != nullptr) { try { *out_detail = "internal_semantic_resolver_exception"; } catch (...) { out_detail->clear(); } }
        return SemanticResolveStatus::PARSE_ERROR;
    }
}

}  // namespace robotcontroller::exec

// Immutable skill-catalog/1.0 strict SAX parser, 3-skill MVP semantic validator & integrity verifier (AI-TEACH-01-CF03, R2).
#include "robotcontroller/planning/TeachingSkillCatalog.hpp"
#include "robotcontroller/planning/ApprovedSkillTemplateRegistry.hpp"
#include "robotcontroller/planning/CellSafetyPayloadAndBundle.hpp"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace robotcontroller::planning {
namespace detail {

bool IsSafeTeachingCatalogId(std::string_view s) noexcept {
    if (s.empty() || s.size() > 128u) { return false; }
    for (unsigned char c : s) {
        if (!((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '_' || c == '-')) { return false; }
    }
    if (s.size() == 3u || s.size() == 4u) {
        char u[4]{};
        for (std::size_t i = 0u; i < s.size(); ++i) { u[i] = (s[i] >= 'a' && s[i] <= 'z') ? static_cast<char>(s[i] - 32) : s[i]; }
        const std::string_view sv(u, s.size());
        if (s.size() == 3u && (sv == "CON" || sv == "PRN" || sv == "AUX" || sv == "NUL")) { return false; }
        if (s.size() == 4u && (sv.substr(0u, 3u) == "COM" || sv.substr(0u, 3u) == "LPT") && u[3] >= '1' && u[3] <= '9') { return false; }
    }
    return true;
}

}  // namespace detail

namespace {

constexpr std::size_t kMaxCatalogJsonDepth = 64u;
constexpr const char* kRecoveryPolicyStopAndReport = "STOP_AND_REPORT";

struct ExpectedSkillProfile {
    const char *skill_id, *input_schema, *output_schema;
    const char* const* caps; std::size_t caps_n; const char* const* resources; std::size_t resources_n;
    const char* const* preconds; std::size_t preconds_n; const char* const* effects; std::size_t effects_n;
};
constexpr const char* kCapsSelectSeam[] = {"SEMANTIC_WORLD"}; constexpr const char* kResSelectSeam[] = {"WORLD_READ"};
constexpr const char* kPreSelectSeam[] = {"WORLD_VALID", "SEAM_EXISTS", "RECIPE_APPROVED"}; constexpr const char* kEffSelectSeam[] = {"SEAM_BOUND"};
constexpr const char* kCapsMovePose[] = {"CARTESIAN_LIN", "COLLISION_PREFLIGHT"}; constexpr const char* kResMovePose[] = {"WORLD_READ", "SIM_ARM_EXCLUSIVE"};
constexpr const char* kPreMovePose[] = {"WORLD_VALID", "POSE_APPROVED"}; constexpr const char* kEffMovePose[] = {"POSE_REACHED"};
constexpr const char* kCapsFollowSeam[] = {"CARTESIAN_LIN", "WELD_TRACE", "COLLISION_PREFLIGHT"};
constexpr const char* kResFollowSeam[] = {"WORLD_READ", "SIM_ARM_EXCLUSIVE", "SIM_WELD_PROCESS_EXCLUSIVE"};
constexpr const char* kPreFollowSeam[] = {"SEAM_SELECTED", "AT_SEAM_ENTRY", "RECIPE_APPROVED"}; constexpr const char* kEffFollowSeam[] = {"SEAM_TRACE_GENERATED"};
constexpr std::array<ExpectedSkillProfile, 3u> kExpectedSkills{{
    {"SelectSeam", "SelectSeamArgs", "SeamBinding", kCapsSelectSeam, 1u, kResSelectSeam, 1u, kPreSelectSeam, 3u, kEffSelectSeam, 1u},
    {"MoveToApprovedPose", "MovePoseArgs", "PoseResult", kCapsMovePose, 2u, kResMovePose, 2u, kPreMovePose, 2u, kEffMovePose, 1u},
    {"FollowSeam", "FollowSeamArgs", "SeamTrace", kCapsFollowSeam, 3u, kResFollowSeam, 3u, kPreFollowSeam, 3u, kEffFollowSeam, 1u}
}};
constexpr std::array<const char*, 3u> kAllInputSchemas{{"SelectSeamArgs", "MovePoseArgs", "FollowSeamArgs"}};
constexpr std::array<const char*, 3u> kAllOutputSchemas{{"SeamBinding", "PoseResult", "SeamTrace"}};
constexpr std::array<const char*, 4u> kAllCaps{{"SEMANTIC_WORLD", "CARTESIAN_LIN", "WELD_TRACE", "COLLISION_PREFLIGHT"}};
constexpr std::array<const char*, 3u> kAllResources{{"WORLD_READ", "SIM_ARM_EXCLUSIVE", "SIM_WELD_PROCESS_EXCLUSIVE"}};
constexpr std::array<const char*, 6u> kAllPreconds{{"WORLD_VALID", "SEAM_EXISTS", "RECIPE_APPROVED", "POSE_APPROVED", "SEAM_SELECTED", "AT_SEAM_ENTRY"}};
constexpr std::array<const char*, 3u> kAllEffects{{"SEAM_BOUND", "POSE_REACHED", "SEAM_TRACE_GENERATED"}};

constexpr const char* kDefaultWeldingMvpCatalogJson =
    R"({"schema_version":"skill-catalog/1.0","catalog_id":"welding_mvp","revision":1,"skills":[)"
    R"({"skill_id":"SelectSeam","version":"1.0","input_schema":"SelectSeamArgs","output_schema":"SeamBinding","required_capabilities":["SEMANTIC_WORLD"],"resource_footprint":["WORLD_READ"],"preconditions":["WORLD_VALID","SEAM_EXISTS","RECIPE_APPROVED"],"expected_effects":["SEAM_BOUND"],"preview_required":true,"timeout_ms":1000,"recovery_policy":"STOP_AND_REPORT"},)"
    R"({"skill_id":"MoveToApprovedPose","version":"1.0","input_schema":"MovePoseArgs","output_schema":"PoseResult","required_capabilities":["CARTESIAN_LIN","COLLISION_PREFLIGHT"],"resource_footprint":["WORLD_READ","SIM_ARM_EXCLUSIVE"],"preconditions":["WORLD_VALID","POSE_APPROVED"],"expected_effects":["POSE_REACHED"],"preview_required":true,"timeout_ms":10000,"recovery_policy":"STOP_AND_REPORT"},)"
    R"({"skill_id":"FollowSeam","version":"1.0","input_schema":"FollowSeamArgs","output_schema":"SeamTrace","required_capabilities":["CARTESIAN_LIN","WELD_TRACE","COLLISION_PREFLIGHT"],"resource_footprint":["WORLD_READ","SIM_ARM_EXCLUSIVE","SIM_WELD_PROCESS_EXCLUSIVE"],"preconditions":["SEAM_SELECTED","AT_SEAM_ENTRY","RECIPE_APPROVED"],"expected_effects":["SEAM_TRACE_GENERATED"],"preview_required":true,"timeout_ms":30000,"recovery_policy":"STOP_AND_REPORT"}]})";

bool IsValidUtf8NoBomNoNul(std::string_view s, const char*& err) noexcept {
    if (s.empty()) { err = "empty_catalog_json"; return false; }
    if (s.size() > kMaxTeachingSkillCatalogJsonBytes) { err = "catalog_json_exceeds_max_bytes"; return false; }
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

struct StrictCatalogJsonSax final : nlohmann::json_sax<nlohmann::json> {
    struct Frame { nlohmann::json* node = nullptr; nlohmann::json* cur_val = nullptr; bool is_object = false; };
    nlohmann::json root{};
    std::array<Frame, kMaxCatalogJsonDepth> frames{};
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
        if (depth >= kMaxCatalogJsonDepth) { failed = true; reason = "json_depth_exceeded"; return false; }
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
        failed = true; reason = "json_syntax_error"; return false;
    }
};

bool ReqStr(const nlohmann::json& j, const char* k, std::string& out) {
    const auto it = j.find(k); return it != j.end() && it->is_string() && ((out = it->get<std::string>()), true);
}
bool ReqStrictPosU64(const nlohmann::json& j, const char* k, uint64_t& out) {
    const auto it = j.find(k);
    if (it == j.end() || !it->is_number_integer()) { return false; }
    if (it->is_number_unsigned()) { const uint64_t v = it->get<uint64_t>(); return v >= 1ULL && ((out = v), true); }
    const int64_t s = it->get<int64_t>(); return s >= 1 && ((out = static_cast<uint64_t>(s)), true);
}
template <std::size_t N>
bool InAllowedList(std::string_view v, const std::array<const char*, N>& allowed) noexcept {
    for (const char* item : allowed) { if (v == item) { return true; } }
    return false;
}
bool MatchesExpectedSet(const std::vector<std::string>& actual, const char* const* expected, std::size_t expected_n) noexcept {
    if (actual.size() != expected_n) { return false; }
    for (std::size_t i = 0u; i < expected_n; ++i) {
        if (std::find(actual.begin(), actual.end(), expected[i]) == actual.end()) { return false; }
    }
    return true;
}
template <std::size_t N>
TeachingCatalogStatus ParseEnumArrayField(
    const nlohmann::json& obj, const char* key, const std::array<const char*, N>& allowed,
    const char* const* expected, std::size_t expected_n, std::vector<std::string>& out, const char*& detail) {
    const auto it = obj.find(key);
    if (it == obj.end() || !it->is_array() || it->empty()) { detail = "invalid_skill_array_field"; return TeachingCatalogStatus::SCHEMA_INVALID; }
    out.clear(); out.reserve(it->size());
    for (const auto& elem : *it) {
        if (!elem.is_string()) { detail = "skill_array_item_not_string"; return TeachingCatalogStatus::SCHEMA_INVALID; }
        std::string s = elem.get<std::string>();
        if (!InAllowedList(s, allowed)) { detail = "skill_array_item_outside_enum"; return TeachingCatalogStatus::SCHEMA_INVALID; }
        if (std::find(out.begin(), out.end(), s) != out.end()) { detail = "duplicate_skill_array_item"; return TeachingCatalogStatus::DUPLICATE_BINDING; }
        out.push_back(std::move(s));
    }
    if (!MatchesExpectedSet(out, expected, expected_n)) { detail = "skill_semantic_mapping_mismatch"; return TeachingCatalogStatus::POLICY_INVALID; }
    return TeachingCatalogStatus::OK;
}

TeachingCatalogStatus ParseAndValidateCatalogJson(std::string_view raw_json, TeachingSkillCatalog& out_cat, std::string& out_detail) {
    out_cat = {}; out_detail.clear();
    const char* utf8_err = nullptr;
    if (!IsValidUtf8NoBomNoNul(raw_json, utf8_err)) { out_detail = utf8_err; return TeachingCatalogStatus::PARSE_ERROR; }
    StrictCatalogJsonSax sax{};
    if (!nlohmann::json::sax_parse(raw_json.begin(), raw_json.end(), &sax, nlohmann::json::input_format_t::json, true, false) ||
        sax.failed || !sax.has_root || sax.depth != 0u || !sax.root.is_object()) {
        out_detail = sax.failed ? sax.reason : "root_must_be_json_object"; return TeachingCatalogStatus::PARSE_ERROR;
    }
    const auto& j = sax.root;
    TeachingSkillCatalog cat{};
    if (j.size() != 4u || !ReqStr(j, "schema_version", cat.schema_version) || cat.schema_version != kTeachingSkillCatalogSchemaV10 ||
        !ReqStr(j, "catalog_id", cat.catalog_id) || !detail::IsSafeTeachingCatalogId(cat.catalog_id) || !ReqStrictPosU64(j, "revision", cat.revision)) {
        out_detail = "invalid_catalog_root_fields"; return TeachingCatalogStatus::SCHEMA_INVALID;
    }
    const auto sit = j.find("skills");
    if (sit == j.end() || !sit->is_array() || sit->size() != kTeachingMvpSkillCount) {
        out_detail = "skills_must_contain_exact_3_mvp_skills"; return TeachingCatalogStatus::SCHEMA_INVALID;
    }
    uint8_t seen_mask = 0u;
    cat.skills.reserve(kTeachingMvpSkillCount);
    for (const auto& sj : *sit) {
        TeachingSkillSpec sp{};
        if (!sj.is_object() || sj.size() != 11u || !ReqStr(sj, "skill_id", sp.skill_id)) {
            out_detail = "invalid_skill_object_shape"; return TeachingCatalogStatus::SCHEMA_INVALID;
        }
        std::size_t idx = kExpectedSkills.size();
        for (std::size_t k = 0u; k < kExpectedSkills.size(); ++k) { if (sp.skill_id == kExpectedSkills[k].skill_id) { idx = k; break; } }
        if (idx >= kExpectedSkills.size()) { out_detail = "unknown_mvp_skill_id"; return TeachingCatalogStatus::SCHEMA_INVALID; }
        const uint8_t bit = static_cast<uint8_t>(1u << idx);
        if ((seen_mask & bit) != 0u) { out_detail = "duplicate_skill_id"; return TeachingCatalogStatus::DUPLICATE_BINDING; }
        seen_mask = static_cast<uint8_t>(seen_mask | bit);
        const auto& exp = kExpectedSkills[idx];

        const auto pit = sj.find("preview_required");
        uint64_t timeout_u64 = 0ULL;
        if (!ReqStr(sj, "version", sp.version) || !ReqStr(sj, "input_schema", sp.input_schema) ||
            !ReqStr(sj, "output_schema", sp.output_schema) || !ReqStr(sj, "recovery_policy", sp.recovery_policy) ||
            !InAllowedList(sp.input_schema, kAllInputSchemas) || !InAllowedList(sp.output_schema, kAllOutputSchemas) ||
            pit == sj.end() || !pit->is_boolean() || !ReqStrictPosU64(sj, "timeout_ms", timeout_u64) ||
            timeout_u64 > static_cast<uint64_t>(kMaxTeachingSkillTimeoutMs)) {
            out_detail = "invalid_skill_scalar_fields"; return TeachingCatalogStatus::SCHEMA_INVALID;
        }
        sp.preview_required = pit->get<bool>();
        sp.timeout_ms = static_cast<uint32_t>(timeout_u64);
        const char* arr_det = nullptr;
        TeachingCatalogStatus ast = ParseEnumArrayField(sj, "required_capabilities", kAllCaps, exp.caps, exp.caps_n, sp.required_capabilities, arr_det);
        if (ast == TeachingCatalogStatus::OK) ast = ParseEnumArrayField(sj, "resource_footprint", kAllResources, exp.resources, exp.resources_n, sp.resource_footprint, arr_det);
        if (ast == TeachingCatalogStatus::OK) ast = ParseEnumArrayField(sj, "preconditions", kAllPreconds, exp.preconds, exp.preconds_n, sp.preconditions, arr_det);
        if (ast == TeachingCatalogStatus::OK) ast = ParseEnumArrayField(sj, "expected_effects", kAllEffects, exp.effects, exp.effects_n, sp.expected_effects, arr_det);
        if (ast != TeachingCatalogStatus::OK) { out_detail = arr_det; return ast; }
        if (sp.version != kTeachingSkillVersionV10 || !sp.preview_required || sp.recovery_policy != kRecoveryPolicyStopAndReport ||
            sp.input_schema != exp.input_schema || sp.output_schema != exp.output_schema) {
            out_detail = "skill_policy_or_schema_mapping_violation"; return TeachingCatalogStatus::POLICY_INVALID;
        }
        cat.skills.push_back(std::move(sp));
    }
    if (seen_mask != 0x7u) { out_detail = "missing_required_mvp_skill"; return TeachingCatalogStatus::SCHEMA_INVALID; }
    cat.canonical_json = j.dump(-1, ' ', false, nlohmann::json::error_handler_t::strict);
    cat.catalog_sha256 = ComputeSha256Hex(cat.canonical_json.data(), cat.canonical_json.size());
    if (!IsValidSha256Hex64(cat.catalog_sha256)) { out_detail = "catalog_digest_computation_failed"; return TeachingCatalogStatus::PARSE_ERROR; }
    out_cat = std::move(cat);
    return TeachingCatalogStatus::OK;
}

bool SameSkillSpec(const TeachingSkillSpec& a, const TeachingSkillSpec& b) noexcept {
    return a.skill_id == b.skill_id && a.version == b.version && a.input_schema == b.input_schema &&
           a.output_schema == b.output_schema && a.recovery_policy == b.recovery_policy &&
           a.required_capabilities == b.required_capabilities && a.resource_footprint == b.resource_footprint &&
           a.preconditions == b.preconditions && a.expected_effects == b.expected_effects &&
           a.preview_required == b.preview_required && a.timeout_ms == b.timeout_ms;
}

}  // namespace

const char* ToString(TeachingCatalogStatus status) noexcept {
    static const char* const kNames[] = {
        "OK", "PARSE_ERROR", "SCHEMA_INVALID", "POLICY_INVALID",
        "DUPLICATE_BINDING", "ASSET_INVALID", "SAFETY_LIMIT_EXCEEDED", "NOT_FOUND", "REFERENCE_INVALID"
    };
    const auto idx = static_cast<std::size_t>(status);
    return (idx < (sizeof(kNames) / sizeof(kNames[0]))) ? kNames[idx] : "UNKNOWN";
}

TeachingCatalogStatus BuildDefaultWeldingMvpCatalog(TeachingSkillCatalogHandle& out_catalog, std::string* out_detail) noexcept {
    return BuildVerifiedTeachingSkillCatalog(kDefaultWeldingMvpCatalogJson, out_catalog, out_detail);
}

TeachingCatalogStatus BuildVerifiedTeachingSkillCatalog(
    std::string_view raw_catalog_json, TeachingSkillCatalogHandle& out_catalog, std::string* out_detail) noexcept {
    try {
        out_catalog.reset(); if (out_detail != nullptr) { out_detail->clear(); }
        TeachingSkillCatalog cat{}; std::string detail;
        const TeachingCatalogStatus st = ParseAndValidateCatalogJson(raw_catalog_json, cat, detail);
        if (st != TeachingCatalogStatus::OK) { if (out_detail != nullptr) { *out_detail = std::move(detail); } return st; }
        out_catalog = std::make_shared<const TeachingSkillCatalog>(std::move(cat));
        return TeachingCatalogStatus::OK;
    } catch (...) {
        out_catalog.reset();
        if (out_detail != nullptr) { try { *out_detail = "internal_catalog_builder_exception"; } catch (...) { out_detail->clear(); } }
        return TeachingCatalogStatus::PARSE_ERROR;
    }
}

bool VerifyTeachingSkillCatalogIntegrity(const TeachingSkillCatalog& catalog) noexcept {
    try {
        if (catalog.schema_version != kTeachingSkillCatalogSchemaV10 || catalog.canonical_json.empty() ||
            catalog.canonical_json.size() > kMaxTeachingSkillCatalogJsonBytes || !IsValidSha256Hex64(catalog.catalog_sha256) ||
            ComputeSha256Hex(catalog.canonical_json.data(), catalog.canonical_json.size()) != catalog.catalog_sha256) { return false; }
        TeachingSkillCatalog re{}; std::string det;
        if (ParseAndValidateCatalogJson(catalog.canonical_json, re, det) != TeachingCatalogStatus::OK) { return false; }
        if (re.canonical_json != catalog.canonical_json || re.catalog_sha256 != catalog.catalog_sha256 ||
            re.schema_version != catalog.schema_version || re.catalog_id != catalog.catalog_id ||
            re.revision != catalog.revision || re.skills.size() != catalog.skills.size()) { return false; }
        for (std::size_t i = 0u; i < re.skills.size(); ++i) { if (!SameSkillSpec(re.skills[i], catalog.skills[i])) { return false; } }
        return true;
    } catch (...) { return false; }
}

const TeachingSkillSpec* FindTeachingSkill(const TeachingSkillCatalog& catalog, std::string_view skill_id) noexcept {
    if (skill_id.empty()) { return nullptr; }
    for (const auto& sp : catalog.skills) { if (sp.skill_id == skill_id) { return &sp; } }
    return nullptr;
}

}  // namespace robotcontroller::planning

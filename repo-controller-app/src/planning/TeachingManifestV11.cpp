// Non-RT Manifest v1.1 (skill-template/1.1) canonicalizer, strict closed-key codec & runtime pin verifier (AI-TEACH-01-SH08, R3).
#include "robotcontroller/planning/ApprovedSkillTemplateRegistry.hpp"
#include "robotcontroller/planning/CellSafetyPayloadAndBundle.hpp"
#include "robotcontroller/planning/ToolCatalogRegistry.hpp"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <fstream>
#include <limits>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace robotcontroller::planning {
namespace detail {
bool ValidateSkillTemplateBaseFields(const SkillTemplateManifest& m, std::string& out_reason);
bool AuditSkillTemplateIrAutonomyBudgets(const exec::BurstProgramIr& ir, const AutonomyLimits& lim, std::string& out_det);
bool ValidateTeachingManifestV11Fields(const SkillTemplateManifest& m, std::string& out_reason);
bool BuildCanonicalManifestV11Json(const SkillTemplateManifest& m, std::string& out_canonical);
TemplateGateStatus LoadTeachingManifestV11FromDisk(const std::filesystem::path& fp, const std::string& template_id, SkillTemplateRecord& out_record);
}  // namespace detail

namespace {
inline double Cz(double v) noexcept { return (v == 0.0) ? 0.0 : v; }

void SetDetailNoexcept(std::string* out, std::string_view msg) noexcept {
    if (out == nullptr) return;
    try {
        if (msg.empty()) out->clear();
        else out->assign(msg.data(), msg.size());
    } catch (...) { out->clear(); }
}

bool ValidateTeachingPinsStrict(const TeachingExecutionPins& p, std::string& out_reason) {
    if (!IsValidSha256Hex64(p.scene_geometry_hash)) { out_reason = "invalid_scene_geometry_hash"; return false; }
    if (!IsValidSha256Hex64(p.recipe_content_hash)) { out_reason = "invalid_recipe_content_hash"; return false; }
    if (!IsValidSha256Hex64(p.robot_package_hash)) { out_reason = "invalid_robot_package_hash"; return false; }
    if (!IsValidSha256Hex64(p.skill_catalog_hash)) { out_reason = "invalid_skill_catalog_hash"; return false; }
    if (!IsValidSha256Hex64(p.verification_policy_hash)) { out_reason = "invalid_verification_policy_hash"; return false; }
    if (!IsValidSha256Hex64(p.calibration_content_hash)) { out_reason = "invalid_calibration_content_hash"; return false; }
    if (p.execution_backend != kTeachingArtifactBackendSimOnly) { out_reason = "non_sim_execution_backend_forbidden"; return false; }
    return true;
}

nlohmann::json BuildV11CanonicalObject(const SkillTemplateManifest& m) {
    std::vector<std::string> hashes = m.approved_perception_model_hashes;
    std::sort(hashes.begin(), hashes.end());
    hashes.erase(std::unique(hashes.begin(), hashes.end()), hashes.end());
    const auto& e = m.allowed_pose_envelope; const auto& l = m.autonomy_limits; const auto& p = *m.teaching_pins;
    return nlohmann::json{
        {"schema", m.schema_version}, {"template_id", m.template_id}, {"skill_flow_canonical_sha256", m.skill_flow_canonical_sha256},
        {"robot_model_id", m.robot_model_id}, {"tcp_id", m.tcp_id}, {"tcp_revision", m.tcp_revision},
        {"workpiece_frame_id", m.workpiece_frame_id}, {"workpiece_frame_revision", m.workpiece_frame_revision},
        {"sensor_calibration_id", m.sensor_calibration_id}, {"sensor_calib_revision", m.sensor_calib_revision},
        {"workspace_zones_revision", m.workspace_zones_revision}, {"payload_id", m.payload_id}, {"payload_revision", m.payload_revision},
        {"approved_perception_model_hashes", std::move(hashes)},
        {"allowed_pose_envelope", {{"dx_max_mm", Cz(e.dx_max_mm)}, {"dy_max_mm", Cz(e.dy_max_mm)}, {"dz_max_mm", Cz(e.dz_max_mm)},
            {"droll_max_deg", Cz(e.droll_max_deg)}, {"dpitch_max_deg", Cz(e.dpitch_max_deg)}, {"dyaw_max_deg", Cz(e.dyaw_max_deg)}}},
        {"autonomy_limits", {{"max_online_trim_ratio", Cz(l.max_online_trim_ratio)}, {"max_scene_age_ms", l.max_scene_age_ms},
            {"min_confidence", Cz(l.min_confidence)}, {"min_inlier_ratio", Cz(l.min_inlier_ratio)}, {"max_icp_rms_mm", Cz(l.max_icp_rms_mm)},
            {"max_perception_retries", l.max_perception_retries}, {"max_loop_iterations", l.max_loop_iterations},
            {"max_autonomous_rework_passes", l.max_autonomous_rework_passes}, {"wait_timeout_ms", l.wait_timeout_ms}}},
        {"scene_geometry_hash", p.scene_geometry_hash}, {"recipe_content_hash", p.recipe_content_hash},
        {"robot_package_hash", p.robot_package_hash}, {"skill_catalog_hash", p.skill_catalog_hash},
        {"verification_policy_hash", p.verification_policy_hash}, {"calibration_content_hash", p.calibration_content_hash},
        {"execution_backend", p.execution_backend}
    };
}

bool ReqStr(const nlohmann::json& j, const char* k, std::string& o) {
    const auto it = j.find(k); return it != j.end() && it->is_string() && (o = it->get<std::string>(), true);
}
bool ReqStrictU64(const nlohmann::json& j, const char* k, uint64_t& o) noexcept {
    const auto it = j.find(k); if (it == j.end() || !it->is_number_integer()) return false;
    if (it->is_number_unsigned()) { o = it->get<uint64_t>(); return true; }
    const int64_t sv = it->get<int64_t>();
    return sv >= 0 && (o = static_cast<uint64_t>(sv), true);
}
bool ReqFin(const nlohmann::json& j, const char* k, double& o) noexcept {
    const auto it = j.find(k); if (it == j.end() || !it->is_number()) return false;
    const double v = it->get<double>();
    return std::isfinite(v) && (o = Cz(v), true);
}
bool IsStrictlySortedUniqueHashes(const std::vector<std::string>& hashes) noexcept {
    if (hashes.empty() || hashes.size() > 16u) return false;
    for (std::size_t i = 0u; i < hashes.size(); ++i) {
        if (!IsValidSha256Hex64(hashes[i])) return false;
        if (i > 0u && hashes[i] <= hashes[i - 1u]) return false;
    }
    return true;
}
}  // namespace

namespace detail {
bool ValidateTeachingManifestV11Fields(const SkillTemplateManifest& m, std::string& out_reason) {
    if (m.schema_version != kSkillTemplateSchemaV11) {
        out_reason = (m.schema_version == kSkillTemplateSchemaV10) ? "legacy_v10_auto_upgrade_forbidden" : "unsupported_template_schema";
        return false;
    }
    if (!m.teaching_pins.has_value()) { out_reason = "missing_teaching_execution_pins"; return false; }
    if (!ValidateSkillTemplateBaseFields(m, out_reason)) return false;
    return ValidateTeachingPinsStrict(*m.teaching_pins, out_reason);
}

bool BuildCanonicalManifestV11Json(const SkillTemplateManifest& m, std::string& out_canonical) {
    std::string reason;
    if (!ValidateTeachingManifestV11Fields(m, reason) || !IsValidSha256Hex64(m.skill_flow_canonical_sha256)) {
        out_canonical.clear(); return false;
    }
    const nlohmann::json doc = BuildV11CanonicalObject(m);
    if (!doc.is_object() || doc.size() != 23u) { out_canonical.clear(); return false; }
    std::string built = doc.dump(-1, ' ', false, nlohmann::json::error_handler_t::strict);
    if (built.empty() || built.size() > kMaxCanonicalJsonBytes) { out_canonical.clear(); return false; }
    out_canonical = std::move(built);
    return true;
}

TemplateGateStatus LoadTeachingManifestV11FromDisk(const std::filesystem::path& fp, const std::string& template_id, SkillTemplateRecord& out_record) {
    std::error_code ec;
    if (!std::filesystem::is_regular_file(fp, ec) || ec) return TemplateGateStatus::CORRUPT_TEMPLATE;
    const auto sz = std::filesystem::file_size(fp, ec);
    if (ec || sz == 0u || sz > kMaxCanonicalJsonBytes) return TemplateGateStatus::CORRUPT_TEMPLATE;
    std::ifstream in(fp, std::ios::binary);
    if (!in.is_open()) return TemplateGateStatus::IO_ERROR;
    std::string raw(static_cast<std::size_t>(sz), '\0');
    in.read(raw.data(), static_cast<std::streamsize>(sz));
    if ((!in.good() && !in.eof()) || static_cast<std::uintmax_t>(in.gcount()) != sz) return TemplateGateStatus::IO_ERROR;
    if (in.peek() != std::ifstream::traits_type::eof()) return TemplateGateStatus::CORRUPT_TEMPLATE;
    return ParseTeachingManifestV11RecordJson(raw, template_id, out_record);
}
}  // namespace detail

const char* ToString(TemplateStorageNamespace ns) noexcept {
    static const char* const k[] = {"LEGACY_AUTONOMY_V10", "TEACHING_SIM_V11"};
    return static_cast<unsigned>(ns) < 2u ? k[static_cast<unsigned>(ns)] : "UNKNOWN";
}

bool SerializeTeachingManifestV11RecordJson(const SkillTemplateRecord& rec, std::string& out_json, std::string* out_detail) noexcept {
    auto fail = [&](std::string_view msg) noexcept {
        if (out_detail != nullptr && out_detail != &out_json) SetDetailNoexcept(out_detail, msg);
        out_json.clear();
        return false;
    };
    try {
        std::string reason;
        if (rec.saved_revision == 0ULL) return fail("non_positive_saved_revision");
        if (!detail::ValidateTeachingManifestV11Fields(rec.manifest, reason)) return fail(reason);
        std::string canon_sf, sf_sha, sf_det;
        if (ComputeTeachingNativeSkillFlowHash(rec.manifest.skill_flow_json, canon_sf, sf_sha, &sf_det) != TeachingHashStatus::OK ||
            canon_sf != rec.manifest.skill_flow_json || sf_sha != rec.manifest.skill_flow_canonical_sha256)
            return fail(sf_det.empty() ? "skill_flow_canonical_sha256_mismatch" : sf_det);
        exec::BurstProgramIr ir{}; exec::CompileDiagnostic cdiag{};
        if (exec::CompileSkillFlowToBurstIr(canon_sf, ir, &cdiag) != exec::CompileStatus::OK) return fail("skill_flow_compile_failed");
        if (!detail::AuditSkillTemplateIrAutonomyBudgets(ir, rec.manifest.autonomy_limits, reason)) return fail(reason);
        if (rec.status == SkillTemplateStatus::DRAFT_PROPOSAL || rec.status == SkillTemplateStatus::VERIFIED_OFFLINE) {
            if (rec.approved_ts_ms != 0 || !rec.manifest.template_sha256.empty()) return fail("unapproved_record_must_have_zero_ts_and_empty_sha");
        } else if (rec.status == SkillTemplateStatus::APPROVED_FROZEN) {
            const std::string expected_sha = ComputeSkillTemplateSha256(rec.manifest);
            if (rec.approved_ts_ms <= 0 || !IsValidSha256Hex64(rec.manifest.template_sha256) || rec.manifest.template_sha256 != expected_sha)
                return fail("approved_record_timestamp_or_sha_invalid");
        } else return fail("invalid_record_status_for_persistence");
        nlohmann::json doc = BuildV11CanonicalObject(rec.manifest);
        doc["status"] = ToString(rec.status); doc["saved_revision"] = rec.saved_revision;
        doc["approved_ts_ms"] = rec.approved_ts_ms; doc["skill_flow_json"] = rec.manifest.skill_flow_json;
        doc["template_sha256"] = rec.manifest.template_sha256;
        if (doc.size() != 28u) return fail("unexpected_v11_record_key_count");
        std::string body = doc.dump(-1, ' ', false, nlohmann::json::error_handler_t::strict) + "\n";
        if (body.size() > kMaxCanonicalJsonBytes) return fail("v11_record_exceeds_max_bytes");
        if (out_detail != nullptr && out_detail != &out_json) out_detail->clear();
        out_json = std::move(body);
        return true;
    } catch (...) { return fail("serialize_v11_internal_exception"); }
}

TemplateGateStatus ParseTeachingManifestV11RecordJson(std::string_view raw_json, std::string_view expected_template_id,
                                                      SkillTemplateRecord& out_record, std::string* out_detail) noexcept {
    auto fail = [&](TemplateGateStatus st, std::string_view msg) noexcept {
        out_record = {};
        SetDetailNoexcept(out_detail, msg);
        return st;
    };
    try {
        // Copy/consume non-owning views before touching out_record or out_detail (self-aliasing safe).
        const std::string exp_tid = expected_template_id.empty() ? std::string{} : std::string(expected_template_id.data(), expected_template_id.size());
        if (!IsSafeCatalogId(exp_tid)) return fail(TemplateGateStatus::INVALID_ARGUMENT, "invalid_expected_template_id");
        if (raw_json.empty() || raw_json.size() > kMaxCanonicalJsonBytes) return fail(TemplateGateStatus::CORRUPT_TEMPLATE, "v11_file_empty_or_oversized");

        std::string canon_str, canon_det;
        if (CanonicalizeTeachingJsonStrict(raw_json, canon_str, nullptr, &canon_det) != TeachingHashStatus::OK)
            return fail(TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT, canon_det.empty() ? "strict_json_parse_failed" : canon_det);

        const nlohmann::json j = nlohmann::json::parse(canon_str, nullptr, false);
        if (j.is_discarded() || !j.is_object()) return fail(TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT, "root_not_json_object");

        std::string schema_peek;
        if (!ReqStr(j, "schema", schema_peek)) return fail(TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT, "missing_schema");
        if (schema_peek == kSkillTemplateSchemaV10) return fail(TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT, "legacy_v10_auto_upgrade_forbidden");
        if (schema_peek != kSkillTemplateSchemaV11) return fail(TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT, "unsupported_template_schema");
        if (j.size() != 28u) return fail(TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT, "unexpected_v11_top_level_key_count");

        SkillTemplateRecord rec{}; auto& m = rec.manifest; TeachingExecutionPins pins{}; std::string st_str;
        uint64_t srev = 0, ats = 0, age = 0, ret = 0, lit = 0, rwk = 0, wt = 0;
        if (!ReqStr(j, "schema", m.schema_version) || !ReqStr(j, "template_id", m.template_id) || m.template_id != exp_tid ||
            !ReqStr(j, "status", st_str) || !ReqStrictU64(j, "saved_revision", srev) || srev == 0ULL ||
            !ReqStrictU64(j, "approved_ts_ms", ats) || ats > static_cast<uint64_t>(std::numeric_limits<int64_t>::max()) ||
            !ReqStr(j, "skill_flow_json", m.skill_flow_json) || !ReqStr(j, "skill_flow_canonical_sha256", m.skill_flow_canonical_sha256) ||
            !ReqStr(j, "robot_model_id", m.robot_model_id) || !ReqStr(j, "tcp_id", m.tcp_id) || !ReqStrictU64(j, "tcp_revision", m.tcp_revision) ||
            !ReqStr(j, "workpiece_frame_id", m.workpiece_frame_id) || !ReqStrictU64(j, "workpiece_frame_revision", m.workpiece_frame_revision) ||
            !ReqStr(j, "sensor_calibration_id", m.sensor_calibration_id) || !ReqStrictU64(j, "sensor_calib_revision", m.sensor_calib_revision) ||
            !ReqStrictU64(j, "workspace_zones_revision", m.workspace_zones_revision) ||
            !ReqStr(j, "payload_id", m.payload_id) || !ReqStrictU64(j, "payload_revision", m.payload_revision) ||
            !ReqStr(j, "template_sha256", m.template_sha256) ||
            !ReqStr(j, "scene_geometry_hash", pins.scene_geometry_hash) || !ReqStr(j, "recipe_content_hash", pins.recipe_content_hash) ||
            !ReqStr(j, "robot_package_hash", pins.robot_package_hash) || !ReqStr(j, "skill_catalog_hash", pins.skill_catalog_hash) ||
            !ReqStr(j, "verification_policy_hash", pins.verification_policy_hash) || !ReqStr(j, "calibration_content_hash", pins.calibration_content_hash) ||
            !ReqStr(j, "execution_backend", pins.execution_backend) ||
            !j.contains("approved_perception_model_hashes") || !j["approved_perception_model_hashes"].is_array() ||
            !j.contains("allowed_pose_envelope") || !j["allowed_pose_envelope"].is_object() ||
            !j.contains("autonomy_limits") || !j["autonomy_limits"].is_object())
            return fail(TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT, "missing_or_invalid_v11_required_field");

        m.teaching_pins = std::move(pins);
        const auto& h_arr = j["approved_perception_model_hashes"];
        if (h_arr.empty() || h_arr.size() > 16u) return fail(TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT, "invalid_approved_model_hashes_count");
        for (const auto& h : h_arr) {
            if (!h.is_string()) return fail(TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT, "non_string_model_hash");
            m.approved_perception_model_hashes.push_back(h.get<std::string>());
        }
        if (!IsStrictlySortedUniqueHashes(m.approved_perception_model_hashes))
            return fail(TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT, "unsorted_or_duplicate_perception_model_hashes");

        const auto& ej = j["allowed_pose_envelope"]; const auto& lj = j["autonomy_limits"];
        if (ej.size() != 6u || lj.size() != 9u) return fail(TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT, "unexpected_nested_key_count");
        if (!ReqFin(ej, "dx_max_mm", m.allowed_pose_envelope.dx_max_mm) || !ReqFin(ej, "dy_max_mm", m.allowed_pose_envelope.dy_max_mm) ||
            !ReqFin(ej, "dz_max_mm", m.allowed_pose_envelope.dz_max_mm) || !ReqFin(ej, "droll_max_deg", m.allowed_pose_envelope.droll_max_deg) ||
            !ReqFin(ej, "dpitch_max_deg", m.allowed_pose_envelope.dpitch_max_deg) || !ReqFin(ej, "dyaw_max_deg", m.allowed_pose_envelope.dyaw_max_deg) ||
            !ReqFin(lj, "max_online_trim_ratio", m.autonomy_limits.max_online_trim_ratio) ||
            !ReqFin(lj, "min_confidence", m.autonomy_limits.min_confidence) || !ReqFin(lj, "min_inlier_ratio", m.autonomy_limits.min_inlier_ratio) ||
            !ReqFin(lj, "max_icp_rms_mm", m.autonomy_limits.max_icp_rms_mm) ||
            !ReqStrictU64(lj, "max_scene_age_ms", age) || !ReqStrictU64(lj, "max_perception_retries", ret) ||
            !ReqStrictU64(lj, "max_loop_iterations", lit) || !ReqStrictU64(lj, "max_autonomous_rework_passes", rwk) ||
            !ReqStrictU64(lj, "wait_timeout_ms", wt) ||
            age == 0ULL || age > 10000ULL || ret > 5ULL || lit == 0ULL || lit > 10000ULL || rwk > 1ULL || wt < 10ULL || wt > 60000ULL)
            return fail(TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT, "invalid_envelope_or_autonomy_limits");
        m.autonomy_limits.max_scene_age_ms = static_cast<uint32_t>(age); m.autonomy_limits.max_perception_retries = static_cast<uint32_t>(ret);
        m.autonomy_limits.max_loop_iterations = static_cast<uint32_t>(lit); m.autonomy_limits.max_autonomous_rework_passes = static_cast<uint32_t>(rwk);
        m.autonomy_limits.wait_timeout_ms = static_cast<uint32_t>(wt);

        std::string m_err, canon_sf, sf_sha, sf_det;
        if (!detail::ValidateTeachingManifestV11Fields(m, m_err)) return fail(TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT, m_err);
        if (ComputeTeachingNativeSkillFlowHash(m.skill_flow_json, canon_sf, sf_sha, &sf_det) != TeachingHashStatus::OK ||
            canon_sf != m.skill_flow_json || sf_sha != m.skill_flow_canonical_sha256)
            return fail(TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT, sf_det.empty() ? "skill_flow_canonical_sha256_mismatch" : sf_det);
        exec::BurstProgramIr ir{}; exec::CompileDiagnostic cdiag{};
        if (exec::CompileSkillFlowToBurstIr(canon_sf, ir, &cdiag) != exec::CompileStatus::OK) return fail(TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT, "skill_flow_compile_failed");
        if (!detail::AuditSkillTemplateIrAutonomyBudgets(ir, m.autonomy_limits, m_err)) return fail(TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT, m_err);

        if (st_str == "DRAFT_PROPOSAL" || st_str == "VERIFIED_OFFLINE") {
            if (ats != 0ULL || !m.template_sha256.empty()) return fail(TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT, "unapproved_must_have_zero_ts_and_empty_sha");
            rec.status = (st_str == "DRAFT_PROPOSAL") ? SkillTemplateStatus::DRAFT_PROPOSAL : SkillTemplateStatus::VERIFIED_OFFLINE;
        } else if (st_str == "APPROVED_FROZEN") {
            rec.status = SkillTemplateStatus::APPROVED_FROZEN;
            const std::string expected_sha = ComputeSkillTemplateSha256(m);
            if (ats == 0ULL || !IsValidSha256Hex64(m.template_sha256) || m.template_sha256 != expected_sha)
                return fail(TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT, "template_sha256_tampered");
        } else return fail(TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT, "unsupported_persisted_status");

        rec.saved_revision = srev; rec.approved_ts_ms = static_cast<int64_t>(ats);
        out_record = std::move(rec); SetDetailNoexcept(out_detail, "OK"); return TemplateGateStatus::OK;
    } catch (...) { return fail(TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT, "parse_v11_internal_exception"); }
}

TemplateGateStatus ApprovedSkillTemplateRegistry::VerifyTeachingRuntimeContext(
    const SkillTemplateRecord& rec, const SkillTemplateContextPin& live_ctx, std::string* out_drift_detail) {
    auto ret = [&](TemplateGateStatus st, std::string_view d) { SetDetailNoexcept(out_drift_detail, d); return st; };
    const auto& m = rec.manifest;
    if (m.schema_version != kSkillTemplateSchemaV11) return ret(TemplateGateStatus::MODE_FORBIDDEN, "legacy_or_unsupported_template_schema_for_teaching");
    if (!m.teaching_pins.has_value()) return ret(TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT, "missing_manifest_teaching_pins");
    if (!live_ctx.teaching_pins.has_value()) return ret(TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT, "missing_live_teaching_pins");
    if (m.teaching_pins->execution_backend != kTeachingArtifactBackendSimOnly || live_ctx.teaching_pins->execution_backend != kTeachingArtifactBackendSimOnly)
        return ret(TemplateGateStatus::MODE_FORBIDDEN, "non_sim_execution_backend_forbidden");
    if (rec.status != SkillTemplateStatus::APPROVED_FROZEN) return ret(TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT, "template_not_approved_frozen");
    if (rec.saved_revision == 0ULL) return ret(TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT, "non_positive_saved_revision");
    if (rec.approved_ts_ms <= 0) return ret(TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT, "missing_approval_timestamp");

    std::string m_err, canon_sf, sf_sha, sf_det;
    if (!detail::ValidateTeachingManifestV11Fields(m, m_err)) return ret(TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT, m_err);
    if (ComputeTeachingNativeSkillFlowHash(m.skill_flow_json, canon_sf, sf_sha, &sf_det) != TeachingHashStatus::OK ||
        canon_sf != m.skill_flow_json || sf_sha != m.skill_flow_canonical_sha256)
        return ret(TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT, sf_det.empty() ? "skill_flow_sha256_mismatch" : sf_det);
    if (!IsValidSha256Hex64(m.template_sha256) || m.template_sha256 != ComputeSkillTemplateSha256(m))
        return ret(TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT, "template_sha256_tampered");
    if (!live_ctx.payload_verified) return ret(TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT, "payload_not_verified");
    if (live_ctx.robot_model_id != m.robot_model_id) return ret(TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT, "robot_model_id_drift");
    if (live_ctx.tcp_id != m.tcp_id || live_ctx.tcp_revision != m.tcp_revision) return ret(TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT, "tcp_id_or_revision_drift");
    if (live_ctx.workpiece_frame_id != m.workpiece_frame_id || live_ctx.workpiece_frame_revision != m.workpiece_frame_revision)
        return ret(TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT, "workpiece_frame_or_revision_drift");
    if (live_ctx.sensor_calibration_id != m.sensor_calibration_id || live_ctx.sensor_calib_revision != m.sensor_calib_revision)
        return ret(TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT, "sensor_calib_or_revision_drift");
    if (live_ctx.workspace_zones_revision != m.workspace_zones_revision) return ret(TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT, "workspace_zones_revision_drift");
    if (live_ctx.payload_id != m.payload_id || live_ctx.payload_revision != m.payload_revision) return ret(TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT, "payload_id_or_revision_drift");
    if (!IsValidSha256Hex64(live_ctx.active_perception_model_sha256) ||
        std::find(m.approved_perception_model_hashes.begin(), m.approved_perception_model_hashes.end(),
                  live_ctx.active_perception_model_sha256) == m.approved_perception_model_hashes.end())
        return ret(TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT, "perception_model_hash_not_approved");

    std::string pin_field;
    const auto pst = VerifyTeachingExecutionPinsMatch(*m.teaching_pins, *live_ctx.teaching_pins, &pin_field);
    if (pst != TeachingHashStatus::OK) {
        if (pst == TeachingHashStatus::POLICY_VIOLATION) return ret(TemplateGateStatus::MODE_FORBIDDEN, "non_sim_execution_backend_forbidden");
        return ret(TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT, pin_field.empty() ? "teaching_execution_pins_drift" : ("teaching_pin_drift:" + pin_field));
    }
    return ret(TemplateGateStatus::OK, "OK");
}
}  // namespace robotcontroller::planning

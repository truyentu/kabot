// Immutable TeachingPreviewArtifact builder, §4.8.1 integrity verifier & bounded trace chunker (AI-TEACH-01-CF07B, R3).
#include "robotcontroller/exec/TeachingPreviewWorker.hpp"
#include "robotcontroller/exec/BurstPreflightPipeline.hpp"
#include "robotcontroller/exec/SemanticSkillFlowResolver.hpp"
#include "robotcontroller/exec/TeachingPreviewContext.hpp"
#include "robotcontroller/planning/ApprovedSkillTemplateRegistry.hpp"
#include "robotcontroller/planning/CellSafetyPayloadAndBundle.hpp"
#include "robotcontroller/planning/TeachingSkillCatalog.hpp"
#include "robotcontroller/planning/TeachingWorldSnapshot.hpp"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <utility>
namespace robotcontroller::exec {
struct TeachingPreviewTraceStore { std::vector<BurstTrajectorySamplePod> samples; std::vector<TeachingSimulationTimelineMarker> markers; std::string canonical_preimage_json; };
namespace {
constexpr double kClearanceSentinelMm = 1.0e9, kIsoT1LimitMmS = 250.0;
inline double Cz(double v) noexcept { return (v == 0.0) ? 0.0 : v; }
void SetStr(std::string* out, const char* msg) noexcept { if (out != nullptr) { try { *out = msg; } catch (...) { out->clear(); } } }
bool FailBool(std::string* det, const char* msg) noexcept { SetStr(det, msg); return false; }
std::string DumpStrict(const nlohmann::json& j) { return j.dump(-1, ' ', false, nlohmann::json::error_handler_t::strict); }
bool IsSafeId(std::string_view s) noexcept {
    if (s.empty() || s.size() > 128u) return false;
    for (unsigned char c : s) if (!((c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '_' || c == '-')) return false;
    if (s.size() != 3u && s.size() != 4u) return true;
    char u[4]{}; for (std::size_t i = 0u; i < s.size(); ++i) u[i] = (s[i] >= 'a' && s[i] <= 'z') ? static_cast<char>(s[i] - 32) : s[i];
    const std::string_view sv(u, s.size());
    return !((s.size() == 3u && (sv == "CON" || sv == "PRN" || sv == "AUX" || sv == "NUL")) || (s.size() == 4u && (sv.substr(0u, 3u) == "COM" || sv.substr(0u, 3u) == "LPT") && u[3] >= '1' && u[3] <= '9'));
}
std::string_view SafeSpanId(const SourceSpanPod& sp) noexcept { std::size_t n = 0u; while (n < sizeof(sp.node_id) && sp.node_id[n] != '\0') ++n; return (n > 0u && n < sizeof(sp.node_id) && IsSafeId({sp.node_id, n})) ? std::string_view(sp.node_id, n) : std::string_view{}; }
struct ArtSealBuf {
    std::vector<uint8_t> b;
    void Raw(const void* p, std::size_t n) { const std::size_t o = b.size(); b.resize(o + n); if (n > 0u) std::memcpy(b.data() + o, p, n); }
    void U8(uint8_t v) { b.push_back(v); } void U32(uint32_t v) { const uint8_t d[4] = {uint8_t(v), uint8_t(v >> 8u), uint8_t(v >> 16u), uint8_t(v >> 24u)}; Raw(d, 4u); }
    void U64(uint64_t v) { uint8_t d[8]; for (unsigned i = 0u; i < 8u; ++i) d[i] = uint8_t(v >> (8u * i)); Raw(d, 8u); }
    void F64(double v) { const double z = std::isfinite(v) ? Cz(v) : 0.0; uint64_t bits = 0ULL; std::memcpy(&bits, &z, 8u); U8(std::isfinite(v) ? 1u : 0u); U64(bits); }
    void Str(std::string_view s) { U32(static_cast<uint32_t>(s.size())); if (!s.empty()) Raw(s.data(), s.size()); }
};
std::string ComputeSeal(const TeachingPreviewArtifact& a) {
    ArtSealBuf s; s.b.reserve(2048u); s.Str("tpa-seal/1");
    for (const std::string* sp : {&a.schema_version, &a.operation_id, &a.world_id, &a.catalog_id, &a.execution_backend, &a.failed_stage, &a.diagnostic_code, &a.detail,
                                  &a.semantic_sha256, &a.native_skill_flow_sha256, &a.draft_sha256, &a.trajectory_digest_sha256, &a.preview_hash, &a.visual_trace_ref,
                                  &a.pins.scene_geometry_hash, &a.pins.recipe_content_hash, &a.pins.robot_package_hash, &a.pins.skill_catalog_hash, &a.pins.verification_policy_hash,
                                  &a.pins.calibration_content_hash, &a.pins.execution_backend, &a.hmi_diagnostic_json, &a.llm_diagnostic_json}) s.Str(*sp);
    s.U64(a.world_revision); s.U64(a.catalog_revision); s.U64(a.calibration_revision); s.U8(static_cast<uint8_t>(a.outcome));
    const uint8_t f = (a.envelope.nominal_checked ? 1u : 0u) | (a.envelope.all_clear ? 2u : 0u) | (a.envelope.has_min_clearance ? 4u : 0u) |
                      (a.envelope.has_max_tcp_speed ? 8u : 0u) | (a.has_preview_diagnostic ? 16u : 0u) | (a.repairable ? 32u : 0u) | (a.hardware_isolated ? 64u : 0u) | (a.is_t1_mode ? 128u : 0u);
    s.U8(f); s.U8(a.envelope.corners_checked); s.U32(static_cast<uint32_t>(a.envelope.failed_corner_index));
    s.F64(a.envelope.min_clearance_mm); s.F64(a.envelope.max_tcp_speed_mm_s); s.U64(static_cast<uint64_t>(a.envelope.nominal_bursts));
    s.U64(static_cast<uint64_t>(a.sample_count)); s.U64(static_cast<uint64_t>(a.marker_count)); s.U8(a.trace_store != nullptr ? 1u : 0u);
    if (a.trace_store != nullptr) { s.U64(static_cast<uint64_t>(a.trace_store->samples.size())); s.U64(static_cast<uint64_t>(a.trace_store->markers.size())); s.Str(a.trace_store->canonical_preimage_json); }
    return planning::ComputeSha256Hex(s.b.data(), s.b.size());
}
bool CheckDiagJson(const TeachingPreviewArtifact& a, const std::string& raw, bool is_llm, std::string* det) {
    std::string canon;
    if (planning::CanonicalizeTeachingJsonStrict(raw, canon) != planning::TeachingHashStatus::OK || canon != raw) return FailBool(det, "non_canonical_diagnostic_json");
    const auto j = nlohmann::json::parse(raw, nullptr, false);
    auto u64_eq = [](const nlohmann::json& o, const char* k, uint64_t v) { return o.contains(k) && o[k].is_number_unsigned() && o[k].get<uint64_t>() == v; };
    auto i64_eq = [](const nlohmann::json& o, const char* k, int64_t v) { return o.contains(k) && o[k].is_number_integer() && o[k].get<int64_t>() == v; };
    if (j.is_discarded() || !j.is_object() || j.value("schema_version", "") != "preview-diagnostic/1.0" || j.value("operation_id", "") != a.operation_id ||
        j.value("world_id", "") != a.world_id || !u64_eq(j, "world_revision", a.world_revision) || j.value("draft_sha256", "") != a.draft_sha256 ||
        j.value("failed_stage", "") != a.failed_stage || j.value("diagnostic_code", "") != a.diagnostic_code || !j.contains("repairable") || !j["repairable"].is_boolean() ||
        j["repairable"].get<bool>() != a.repairable || !j.contains("envelope") || !j["envelope"].is_object() ||
        !u64_eq(j["envelope"], "corners_checked", a.envelope.corners_checked) || !i64_eq(j["envelope"], "failed_corner_index", a.envelope.failed_corner_index) ||
        !j["envelope"].contains("nominal_checked") || !j["envelope"]["nominal_checked"].is_boolean() || j["envelope"]["nominal_checked"].get<bool>() != a.envelope.nominal_checked ||
        !j["envelope"].contains("all_clear") || !j["envelope"]["all_clear"].is_boolean()) return FailBool(det, "diagnostic_metadata_mismatch");
    if (is_llm && (!j.contains("visual_trace_ref") || !j["visual_trace_ref"].is_null() || (!a.visual_trace_ref.empty() && raw.find(a.visual_trace_ref) != std::string::npos))) return FailBool(det, "llm_diagnostic_leaked_visual_trace_ref");
    if (a.outcome == TeachingPreviewOutcome::PASS) {
        if (j.value("result", "") != "PASS" || !j.contains("preview_hash") || !j["preview_hash"].is_string() || j["preview_hash"].get<std::string>() != a.preview_hash) return FailBool(det, "pass_diagnostic_hash_mismatch");
        if (!is_llm && (!j.contains("visual_trace_ref") || !j["visual_trace_ref"].is_string() || j["visual_trace_ref"].get<std::string>() != a.visual_trace_ref)) return FailBool(det, "hmi_diagnostic_trace_ref_mismatch");
        if (!j.contains("checks") || !j["checks"].is_object() || !j.contains("collision") || !j["collision"].is_object() || !j.contains("shield") || !j["shield"].is_object() ||
            !j.contains("t1_velocity") || !j["t1_velocity"].is_object() || !j.contains("workspace_zone") || !j["workspace_zone"].is_object() || !j.contains("source") || !j["source"].is_object()) return FailBool(det, "pass_diagnostic_missing_sections");
        for (const char* k : {"ik", "reachability", "singularity", "collision", "workspace_zones", "t1_velocity", "submit_io", "shield"}) if (j["checks"].value(k, "") != "PASS") return FailBool(det, "pass_diagnostic_check_not_pass");
        const auto &col = j["collision"], &sh = j["shield"], &t1 = j["t1_velocity"], &wz = j["workspace_zone"], &src = j["source"];
        const bool ok_vc = sh.contains("violation_code") && (sh["violation_code"].is_null() || (sh["violation_code"].is_number_unsigned() && sh["violation_code"].get<uint64_t>() == 0ULL));
        const double mc = (col.contains("min_clearance_mm") && col["min_clearance_mm"].is_number()) ? col["min_clearance_mm"].get<double>() : -1.0;
        const double mv = (t1.contains("max_observed_mm_s") && t1["max_observed_mm_s"].is_number()) ? t1["max_observed_mm_s"].get<double>() : -1.0;
        if (col.value("verdict", "") != "CLEAR" || col.value("clearance_scope", "") != "FULL_TRAJECTORY" || !col.contains("obstacle_id") || !col["obstacle_id"].is_null() || !col.contains("link_index") || !col["link_index"].is_null() ||
            !std::isfinite(mc) || mc < 0.0 || mc >= kClearanceSentinelMm || !u64_eq(t1, "limit_mm_s", 250ULL) || !std::isfinite(mv) || mv < 0.0 || mv > kIsoT1LimitMmS ||
            sh.value("verdict", "") != "ACCEPT" || !ok_vc || !sh.contains("reason") || !sh["reason"].is_null() || !j["envelope"]["all_clear"].get<bool>() ||
            !wz.contains("zone_id") || !wz["zone_id"].is_null() || !wz.contains("axis_index") || !wz["axis_index"].is_null() || !wz.contains("violating_step") || !wz["violating_step"].is_null() ||
            !src.contains("semantic_node_id") || !src["semantic_node_id"].is_null() || !src.contains("native_node_id") || !src["native_node_id"].is_null() || !src.contains("sample_index") || !src["sample_index"].is_null())
            return FailBool(det, "pass_diagnostic_481_invariant_mismatch");
        return true;
    }
    const std::string exp_res = (a.outcome == TeachingPreviewOutcome::ERROR) ? "ERROR" : "REJECTED";
    return (j.value("result", "") == exp_res && !j["envelope"]["all_clear"].get<bool>() && j.contains("preview_hash") && j["preview_hash"].is_null() && j.contains("visual_trace_ref") && j["visual_trace_ref"].is_null()) ? true : FailBool(det, "non_pass_diagnostic_invariant_mismatch");
}
void AppendDouble(std::string& o, double v) { if (v == 0.0) o.append("0.0"); else o.append(nlohmann::json(v).dump()); }
void AppendArr11(std::string& o, const double a[11]) { o.push_back('['); for (std::size_t i = 0u; i < 11u; ++i) { if (i > 0u) o.push_back(','); AppendDouble(o, a[i]); } o.push_back(']'); }
void AppendSampleJson(std::string& o, std::size_t gi, const BurstTrajectorySamplePod& sm) {
    o.append("{\"index\":").append(std::to_string(gi)).append(",\"node_id\":\"").append(SafeSpanId(sm.span)).append("\",\"path_s_mm\":");
    AppendDouble(o, sm.path_s_mm); o.append(",\"q_rad\":"); AppendArr11(o, sm.q_rad); o.append(",\"qd_rad_s\":"); AppendArr11(o, sm.qd_rad_s);
    o.append(",\"span_flags\":").append(std::to_string(sm.span.flags)).push_back('}');
}
nlohmann::json MarkerJson(const TeachingSimulationTimelineMarker& m) {
    return {{"block_index", m.block_index}, {"kind", ToString(m.kind)}, {"native_node_id", m.native_node_id}, {"recipe_id", m.recipe_id}, {"sample_index", m.sample_index}, {"semantic_node_id", m.semantic_node_id}};
}
bool CheckCompactNoBom(std::string_view s) noexcept {
    if (s.empty() || s.size() > kMaxTeachingTraceChunkBytes || (s.size() >= 3u && uint8_t(s[0]) == 0xEFu && uint8_t(s[1]) == 0xBBu && uint8_t(s[2]) == 0xBFu)) return false;
    bool in_s = false;
    for (unsigned char c : s) {
        if (c < 0x20u || c == '\\') { return false; }
        if (c == '"') { in_s = !in_s; } else if (!in_s && c == ' ') { return false; }
    }
    return !in_s;
}
bool IsCanonFloat(double v, const std::string& raw) {
    if (!std::isfinite(v) || (v == 0.0 && std::signbit(v)) || (raw.find('.') == std::string::npos && raw.find('e') == std::string::npos && raw.find('E') == std::string::npos)) return false;
    return (v == 0.0) ? (raw == "0.0") : (raw == nlohmann::json(v).dump());
}
struct StrictChunkSax final : nlohmann::json_sax<nlohmann::json> {
    const TeachingTraceChunk& c; struct Fr { bool obj = false, hk = false; std::string pk, ck; std::size_t cnt = 0u; uint32_t sub = 0u; };
    std::array<Fr, 5u> st{}; std::size_t d = 0u; uint8_t ak = 0u; bool root = false, fail = false, hms = false; uint32_t seen = 0u; uint64_t pms = 0ULL;
    explicit StrictChunkSax(const TeachingTraceChunk& ch) : c(ch) {}
    bool Nv(bool arr = false, bool obj = false) {
        if (fail) return false;
        if (d == 0u) return (!root && obj) ? (root = true, true) : (fail = true, false);
        auto& f = st[d - 1u]; if (!f.obj) return (++f.cnt, true);
        if (f.ck.empty()) return (fail = true, false);
        if (d == 1u) { if (f.ck == "markers") return arr ? (ak = 1u, seen |= 2u, true) : (fail = true, false); if (f.ck == "samples") return arr ? (ak = 2u, seen |= 32u, true) : (fail = true, false); if (arr || obj) return (fail = true, false); }
        else if (d == 3u) { if (ak == 2u && (f.ck == "q_rad" || f.ck == "qd_rad_s")) return arr ? (f.sub |= (f.ck == "q_rad" ? 8u : 16u), true) : (fail = true, false); if (arr || obj) return (fail = true, false); }
        else if (arr || obj) return (fail = true, false);
        return true;
    }
    bool Clr() { if (d > 0u && st[d - 1u].obj) st[d - 1u].ck.clear(); return true; }
    bool null() override { return (fail = true, false); }
    bool boolean(bool v) override { return (!Nv() || d != 1u || st[0].ck != "is_final_chunk" || v != c.is_final_chunk) ? (fail = true, false) : (seen |= 1u, Clr()); }
    bool number_integer(number_integer_t v) override { return v >= 0 ? number_unsigned(static_cast<number_unsigned_t>(v)) : (fail = true, false); }
    bool number_unsigned(number_unsigned_t v) override {
        if (!Nv()) return false;
        if (d == 1u) { const auto& k = st[0].ck; if (k == "sample_count" && v == c.sample_count) seen |= 16u; else if (k == "start_sample_index" && v == c.start_sample_index) seen |= 128u; else if (k == "total_samples" && v == c.total_samples) seen |= 256u; else return (fail = true, false); }
        else if (d == 3u && ak == 1u) {
            const auto& k = st[2].ck;
            if (k == "block_index" && v <= 0xFFFFFFFFULL) st[2].sub |= 1u;
            else if (k == "sample_index" && (!hms || v >= pms) && ((v >= c.start_sample_index && v < c.start_sample_index + c.sample_count) || (c.is_final_chunk && v == c.total_samples))) { hms = true; pms = v; st[2].sub |= 16u; }
            else return (fail = true, false);
        } else if (d == 3u && ak == 2u) {
            const auto& k = st[2].ck;
            if (k == "index" && v == c.start_sample_index + (st[1].cnt - 1u)) st[2].sub |= 1u;
            else if (k == "span_flags" && v <= 255ULL) st[2].sub |= 32u;
            else return (fail = true, false);
        } else return (fail = true, false);
        return Clr();
    }
    bool number_float(number_float_t v, const string_t& raw) override {
        if (!Nv() || !IsCanonFloat(v, raw)) return (fail = true, false);
        if (d == 3u && ak == 2u && st[2].ck == "path_s_mm") { st[2].sub |= 4u; return Clr(); }
        return (d == 4u && ak == 2u) ? Clr() : (fail = true, false);
    }
    bool string(string_t& v) override {
        if (!Nv() || v.find('\0') != std::string::npos) return (fail = true, false);
        if (d == 1u) { const auto& k = st[0].ck; if (k == "operation_id" && v == c.operation_id) seen |= 4u; else if (k == "preview_hash" && v == c.preview_hash) seen |= 8u; else if (k == "schema_version" && v == kTeachingTraceChunkSchemaV10) seen |= 64u; else if (k == "trajectory_digest_sha256" && v == c.trajectory_digest_sha256) seen |= 512u; else return (fail = true, false); }
        else if (d == 3u && ak == 1u) { const auto& k = st[2].ck; if (k == "kind" && (v == "ARC_START_MARKER" || v == "ARC_END_MARKER")) st[2].sub |= 2u; else if (k == "native_node_id" && IsSafeId(v)) st[2].sub |= 4u; else if (k == "recipe_id" && IsSafeId(v)) st[2].sub |= 8u; else if (k == "semantic_node_id" && (v.empty() || IsSafeId(v))) st[2].sub |= 32u; else return (fail = true, false); }
        else if (d == 3u && ak == 2u && st[2].ck == "node_id" && (v.empty() || IsSafeId(v))) st[2].sub |= 2u;
        else return (fail = true, false);
        return Clr();
    }
    bool binary(binary_t&) override { return (fail = true, false); }
    bool start_object(std::size_t) override { if (!((d == 0u || d == 2u) && Nv(false, true))) return (fail = true, false); st[d++] = {true, false, {}, {}, 0u, 0u}; return true; }
    bool key(string_t& k) override { if (fail || d == 0u || !st[d - 1u].obj || !st[d - 1u].ck.empty() || k.empty() || k.find('\0') != std::string::npos) return (fail = true, false); auto& f = st[d - 1u]; if (f.hk && !(f.pk < k)) return (fail = true, false); f.hk = true; f.pk = k; f.ck = std::move(k); return true; }
    bool end_object() override { if (fail || d == 0u || !st[d - 1u].obj || !st[d - 1u].ck.empty()) return (fail = true, false); const uint32_t sub = st[--d].sub; return (d == 2u && sub != 0x3Fu) ? (fail = true, false) : Clr(); }
    bool start_array(std::size_t) override { if (!((d == 1u || d == 3u) && Nv(true, false))) return (fail = true, false); st[d++] = {false, false, {}, {}, 0u, 0u}; return true; }
    bool end_array() override { if (fail || d == 0u || st[d - 1u].obj) return (fail = true, false); const std::size_t cnt = st[--d].cnt; if (d == 1u && ak == 2u && cnt != c.sample_count) return (fail = true, false); if (d == 3u && cnt != 11u) return (fail = true, false); if (d == 1u) ak = 0u; return Clr(); }
    bool parse_error(std::size_t, const std::string&, const nlohmann::detail::exception&) override { return (fail = true, false); }
};
TeachingPreviewArtifactHandle SealArt(TeachingPreviewArtifact&& a) { auto p = std::make_shared<TeachingPreviewArtifact>(std::move(a)); p->artifact_integrity_sha256 = ComputeSeal(*p); return p; }
}  // namespace

namespace detail {
bool IsSafeTeachingPreviewOpId(std::string_view s) noexcept { return IsSafeId(s); }

TeachingPreviewArtifactHandle BuildNonPassPreviewArtifact(
    std::string_view op_id, const TeachingPreviewContext* ctx, TeachingPreviewOutcome oc, std::string_view stage, std::string_view code, std::string_view det,
    std::string_view sem_sha, std::string_view nat_sha, std::string_view draft_sha, const planning::TeachingExecutionPins* pins,
    const TeachingPreviewEnvelopeStats* env, const BurstPreflightResult* pf, const std::vector<SemanticSourceMapEntry>* smap, bool allow_rep) noexcept {
    try {
        TeachingPreviewArtifact a{}; a.operation_id = std::string(op_id);
        a.outcome = (oc == TeachingPreviewOutcome::PASS) ? TeachingPreviewOutcome::ERROR : oc;
        a.failed_stage = stage.empty() ? "WORLD_VALIDATION" : std::string(stage);
        a.diagnostic_code = code.empty() ? "INTERNAL_ERROR" : std::string(code); a.detail = std::string(det);
        if (ctx != nullptr) {
            if (ctx->world != nullptr) { a.world_id = ctx->world->world_id; a.world_revision = ctx->world->revision; a.calibration_revision = ctx->world->calibration_revision; }
            if (ctx->catalog != nullptr) { a.catalog_id = ctx->catalog->catalog_id; a.catalog_revision = ctx->catalog->revision; }
        }
        if (pins != nullptr) a.pins = *pins;
        if (env != nullptr) { a.envelope = *env; a.envelope.all_clear = false; }
        if (planning::IsValidTeachingSha256Hex64(sem_sha)) a.semantic_sha256 = std::string(sem_sha);
        if (planning::IsValidTeachingSha256Hex64(nat_sha)) a.native_skill_flow_sha256 = std::string(nat_sha);
        const bool has_draft = planning::IsValidTeachingSha256Hex64(draft_sha);
        if (a.outcome == TeachingPreviewOutcome::CANCELLED) { if (has_draft) a.draft_sha256 = std::string(draft_sha); a.failed_stage = "NONE"; a.diagnostic_code = "PREVIEW_CANCELLED"; return SealArt(std::move(a)); }
        if (has_draft && pf != nullptr && IsSafeId(a.world_id) && a.world_revision > 0ULL) {
            BurstPreflightResult pfc = *pf; pfc.samples.clear();
            TeachingDiagnosticBuildInput din{a.operation_id, a.world_id, a.world_revision, draft_sha, {}, {}, smap, {a.envelope.nominal_checked, a.envelope.corners_checked, a.envelope.failed_corner_index, false}, false, allow_rep, DiagnosticAudience::MACHINE_HMI};
            std::string hj, lj, eh, el; TeachingDiagnosticSummary hs{}, ls{};
            const bool ok_h = BuildTeachingPreviewDiagnosticJson(pfc, din, hj, &hs, &eh); din.audience = DiagnosticAudience::LLM_PROJECTION;
            const bool ok_l = BuildTeachingPreviewDiagnosticJson(pfc, din, lj, &ls, &el);
            if (ok_h && ok_l && hs.result != "PASS" && ls.result != "PASS" && lj.find("\"visual_trace_ref\":null") != std::string::npos) {
                a.draft_sha256 = std::string(draft_sha); a.outcome = (hs.result == "ERROR") ? TeachingPreviewOutcome::ERROR : TeachingPreviewOutcome::REJECTED;
                a.failed_stage = hs.failed_stage; a.diagnostic_code = hs.diagnostic_code; a.repairable = hs.repairable; a.has_preview_diagnostic = true; a.hmi_diagnostic_json = std::move(hj); a.llm_diagnostic_json = std::move(lj);
            } else { a.outcome = TeachingPreviewOutcome::ERROR; a.draft_sha256.clear(); a.detail += ";diag_err=" + (eh.empty() ? el : eh); }
        }
        return SealArt(std::move(a));
    } catch (...) { try { TeachingPreviewArtifact f{}; f.operation_id = IsSafeId(op_id) ? std::string(op_id) : "error_op"; f.outcome = TeachingPreviewOutcome::ERROR; f.failed_stage = "WORLD_VALIDATION"; f.diagnostic_code = "INTERNAL_ERROR"; f.detail = "artifact_build_exception"; return SealArt(std::move(f)); } catch (...) { return nullptr; } }
}
TeachingPreviewArtifactHandle BuildPassPreviewArtifact(std::string_view op_id, const TeachingPreviewContext& ctx, const LoweredTeachingProgram& prog, const BurstPreflightResult& agg, const planning::TeachingEnvelopeReport& env_rep, const std::vector<TeachingSimulationTimelineMarker>& markers, const planning::TeachingCalibrationHashInput* opt_calib, const planning::TeachingVerificationPolicyExtras& pex, const planning::TeachingExecutionPins& pre_pins, const planning::TeachingExecutionPins* opt_exp_pins) noexcept {
    try {
        TeachingPreviewEnvelopeStats est{env_rep.base.nominal_checked, env_rep.base.all_clear, env_rep.has_min_clearance, env_rep.has_max_tcp_speed, static_cast<uint8_t>(std::min<uint32_t>(env_rep.base.corners_checked, 64u)), env_rep.base.failed_corner_index, Cz(env_rep.min_clearance_mm), Cz(env_rep.max_tcp_speed_mm_s), env_rep.nominal_bursts};
        auto fail_post = [&](const char* stg, const char* code, std::string_view det) {
            BurstPreflightResult rpf{}; const bool is_w = (std::string_view(stg) == "WORLD_VALIDATION"); rpf.status = is_w ? BurstPreflightStatus::WORLD_REJECTED : BurstPreflightStatus::INVALID_CONFIG;
            rpf.failed_stage = is_w ? BurstPreflightStage::WORLD_VALIDATION : BurstPreflightStage::P6_SAFETY_SHIELD_DRY_RUN; rpf.diagnostic_code = code; rpf.detail = std::string(det); rpf.evidence.zones_configured = true; est.all_clear = false;
            return BuildNonPassPreviewArtifact(op_id, &ctx, TeachingPreviewOutcome::ERROR, stg, code, det, prog.semantic_flow.semantic_sha256, prog.native_skill_flow_sha256, prog.draft_sha256, &pre_pins, &est, &rpf, &prog.source_map, false);
        };
        if (!IsSafeId(op_id) || ctx.world == nullptr || ctx.catalog == nullptr) return fail_post("WORLD_VALIDATION", "INVALID_CONTEXT", "invalid_pass_context");
        planning::TeachingPreviewHashInput hin{&ctx, &prog, &agg, &env_rep, opt_calib, pex, &markers, &pre_pins};
        planning::TeachingPreviewHashResult hres{}; std::string preimage, hdet;
        if (planning::ComputeTeachingPreviewHash(hin, hres, &preimage, &hdet) != planning::TeachingHashStatus::OK) return fail_post("WORLD_VALIDATION", "WORLD_GEOMETRY_MISMATCH", hdet.empty() ? "compute_preview_hash_failed" : hdet);
        if (opt_exp_pins != nullptr && planning::VerifyTeachingExecutionPinsMatch(*opt_exp_pins, hres.pins, &hdet) != planning::TeachingHashStatus::OK) return fail_post("WORLD_VALIDATION", "WORLD_GEOMETRY_MISMATCH", hdet.empty() ? "expected_pins_mismatch" : hdet);
        const std::string tref = "trace_" + hres.preview_hash.substr(0u, 16u);
        TeachingDiagnosticBuildInput din{op_id, ctx.world->world_id, ctx.world->revision, hres.draft_sha256, hres.preview_hash, tref, &prog.source_map, {true, 64u, -1, true}, true, false, DiagnosticAudience::MACHINE_HMI};
        std::string hj, lj, eh, el; TeachingDiagnosticSummary hs{}, ls{};
        const bool ok_h = BuildTeachingPreviewDiagnosticJson(agg, din, hj, &hs, &eh); din.audience = DiagnosticAudience::LLM_PROJECTION; din.visual_trace_ref = {};
        const bool ok_l = BuildTeachingPreviewDiagnosticJson(agg, din, lj, &ls, &el);
        if (!ok_h || !ok_l || hs.result != "PASS" || ls.result != "PASS" || lj.find("\"visual_trace_ref\":null") == std::string::npos || lj.find(tref) != std::string::npos) return fail_post("P6_SAFETY_SHIELD_DRY_RUN", "PREVIEW_DIAGNOSTIC_FAILED", !eh.empty() ? eh : (!el.empty() ? el : "pass_diag_failed"));
        auto store = std::make_shared<TeachingPreviewTraceStore>(); store->samples = agg.samples; store->markers = markers; store->canonical_preimage_json = std::move(preimage);
        TeachingPreviewArtifact a{}; a.operation_id = std::string(op_id); a.world_id = ctx.world->world_id; a.catalog_id = ctx.catalog->catalog_id; a.world_revision = ctx.world->revision; a.catalog_revision = ctx.catalog->revision; a.calibration_revision = ctx.world->calibration_revision;
        a.outcome = TeachingPreviewOutcome::PASS; a.failed_stage = "NONE"; a.diagnostic_code = "PREVIEW_PASS"; a.semantic_sha256 = prog.semantic_flow.semantic_sha256; a.native_skill_flow_sha256 = prog.native_skill_flow_sha256;
        a.draft_sha256 = std::move(hres.draft_sha256); a.trajectory_digest_sha256 = std::move(hres.trajectory_digest_sha256); a.preview_hash = std::move(hres.preview_hash); a.visual_trace_ref = tref; a.pins = std::move(hres.pins); a.envelope = est;
        a.has_preview_diagnostic = true; a.repairable = false; a.hmi_diagnostic_json = std::move(hj); a.llm_diagnostic_json = std::move(lj); a.sample_count = store->samples.size(); a.marker_count = store->markers.size(); a.trace_store = std::move(store);
        auto sealed = SealArt(std::move(a)); std::string vdet; return VerifyTeachingPreviewArtifactIntegrity(*sealed, &vdet) ? sealed : fail_post("P6_SAFETY_SHIELD_DRY_RUN", "ARTIFACT_INTEGRITY_FAILED", vdet);
    } catch (...) { return BuildNonPassPreviewArtifact(op_id, &ctx, TeachingPreviewOutcome::ERROR, "WORLD_VALIDATION", "INTERNAL_ERROR", "pass_artifact_exception", "", "", "", nullptr, nullptr, nullptr, nullptr, false); }
}
}  // namespace detail

const char* ToString(TeachingPreviewOutcome o) noexcept { static const char* const k[] = {"PASS", "REJECTED", "ERROR", "CANCELLED"}; return static_cast<unsigned>(o) < 4u ? k[static_cast<unsigned>(o)] : "UNKNOWN"; }
const char* ToString(TeachingWorkerJobState s) noexcept { static const char* const k[] = {"NOT_FOUND", "QUEUED", "RUNNING", "CANCELLING", "COMPLETED_PASS", "COMPLETED_REJECTED", "COMPLETED_ERROR", "COMPLETED_CANCELLED"}; return static_cast<unsigned>(s) < 8u ? k[static_cast<unsigned>(s)] : "UNKNOWN"; }
const char* ToString(TeachingWorkerStatus s) noexcept { static const char* const k[] = {"OK", "ACCEPTED", "PREVIEW_BUSY", "CANCELLING", "ALREADY_TERMINAL", "NOT_FOUND", "INVALID_REQUEST", "WORKER_STOPPED", "TIMEOUT"}; return static_cast<unsigned>(s) < 9u ? k[static_cast<unsigned>(s)] : "UNKNOWN"; }
const char* ToString(TeachingTraceChunkStatus s) noexcept { static const char* const k[] = {"OK", "INVALID_ARGUMENT", "ARTIFACT_NOT_PASS", "INTEGRITY_MISMATCH", "PREVIEW_HASH_MISMATCH", "OUT_OF_RANGE", "CHUNK_BUDGET_TOO_SMALL"}; return static_cast<unsigned>(s) < 7u ? k[static_cast<unsigned>(s)] : "UNKNOWN"; }

bool VerifyTeachingPreviewArtifactIntegrity(const TeachingPreviewArtifact& a, std::string* det) noexcept {
    try {
        if (det != nullptr) det->clear();
        if (a.schema_version != kTeachingPreviewArtifactSchemaV10 || !IsSafeId(a.operation_id) || a.execution_backend != planning::kTeachingArtifactBackendSimOnly ||
            !a.hardware_isolated || !a.is_t1_mode || static_cast<uint8_t>(a.outcome) > static_cast<uint8_t>(TeachingPreviewOutcome::CANCELLED)) return FailBool(det, "invalid_artifact_header");
        if (!planning::IsValidTeachingSha256Hex64(a.artifact_integrity_sha256) || ComputeSeal(a) != a.artifact_integrity_sha256) return FailBool(det, "artifact_integrity_seal_mismatch");
        if (a.outcome == TeachingPreviewOutcome::PASS) {
            if (a.failed_stage != "NONE" || a.diagnostic_code != "PREVIEW_PASS" || !IsSafeId(a.world_id) || a.world_revision == 0ULL || !IsSafeId(a.catalog_id) || a.catalog_revision == 0ULL ||
                a.calibration_revision == 0ULL || a.repairable || !planning::IsValidTeachingSha256Hex64(a.semantic_sha256) || !planning::IsValidTeachingSha256Hex64(a.native_skill_flow_sha256) ||
                !planning::IsValidTeachingSha256Hex64(a.draft_sha256) || !planning::IsValidTeachingSha256Hex64(a.trajectory_digest_sha256) || !planning::IsValidTeachingSha256Hex64(a.preview_hash) ||
                !IsSafeId(a.visual_trace_ref) || planning::VerifyTeachingExecutionPinsMatch(a.pins, a.pins) != planning::TeachingHashStatus::OK) return FailBool(det, "invalid_pass_metadata_or_pins");
            const auto& e = a.envelope;
            if (!e.nominal_checked || !e.all_clear || e.corners_checked != 64u || e.failed_corner_index != -1 || e.nominal_bursts == 0u || !e.has_min_clearance || !std::isfinite(e.min_clearance_mm) ||
                e.min_clearance_mm < 0.0 || e.min_clearance_mm >= kClearanceSentinelMm || !e.has_max_tcp_speed || !std::isfinite(e.max_tcp_speed_mm_s) || e.max_tcp_speed_mm_s < 0.0 || e.max_tcp_speed_mm_s > kIsoT1LimitMmS)
                return FailBool(det, "pass_envelope_invariant_failed");
            if (a.sample_count == 0u || a.trace_store == nullptr || a.trace_store->samples.size() != a.sample_count || a.trace_store->markers.size() != a.marker_count ||
                a.trace_store->canonical_preimage_json.empty() || planning::ComputeSha256Hex(a.trace_store->canonical_preimage_json.data(), a.trace_store->canonical_preimage_json.size()) != a.preview_hash) return FailBool(det, "pass_trace_store_mismatch");
            std::string tsha;
            if (planning::ComputeTeachingTrajectoryDigest(a.trace_store->samples, &a.trace_store->markers, tsha) != planning::TeachingHashStatus::OK || tsha != a.trajectory_digest_sha256) return FailBool(det, "pass_trajectory_digest_mismatch");
            return (a.has_preview_diagnostic && !a.hmi_diagnostic_json.empty() && !a.llm_diagnostic_json.empty()) ? (CheckDiagJson(a, a.hmi_diagnostic_json, false, det) && CheckDiagJson(a, a.llm_diagnostic_json, true, det)) : FailBool(det, "pass_missing_diagnostic_json");
        }
        if (!a.preview_hash.empty() || !a.trajectory_digest_sha256.empty() || !a.visual_trace_ref.empty() || a.sample_count != 0u || a.marker_count != 0u || a.trace_store != nullptr || a.envelope.all_clear)
            return FailBool(det, "non_pass_must_have_empty_hash_and_zero_samples");
        if (a.outcome == TeachingPreviewOutcome::CANCELLED)
            return (!a.has_preview_diagnostic && a.hmi_diagnostic_json.empty() && a.llm_diagnostic_json.empty() && !a.repairable && (a.draft_sha256.empty() || planning::IsValidTeachingSha256Hex64(a.draft_sha256))) ? true : FailBool(det, "cancelled_invariant_failed");
        if (!a.has_preview_diagnostic) return (a.hmi_diagnostic_json.empty() && a.llm_diagnostic_json.empty() && a.draft_sha256.empty()) ? true : FailBool(det, "pre_draft_must_omit_diagnostic");
        return (planning::IsValidTeachingSha256Hex64(a.draft_sha256) && !a.hmi_diagnostic_json.empty() && !a.llm_diagnostic_json.empty()) ? (CheckDiagJson(a, a.hmi_diagnostic_json, false, det) && CheckDiagJson(a, a.llm_diagnostic_json, true, det)) : FailBool(det, "post_draft_missing_json");
    } catch (...) { return FailBool(det, "internal_artifact_verify_exception"); }
}

const BurstTrajectorySamplePod* PreviewArtifactSampleAt(const TeachingPreviewArtifact& a, std::size_t idx) noexcept { return (a.outcome == TeachingPreviewOutcome::PASS && a.trace_store != nullptr && a.trace_store->samples.size() == a.sample_count && idx < a.sample_count) ? &a.trace_store->samples[idx] : nullptr; }
const TeachingSimulationTimelineMarker* PreviewArtifactMarkerAt(const TeachingPreviewArtifact& a, std::size_t idx) noexcept { return (a.outcome == TeachingPreviewOutcome::PASS && a.trace_store != nullptr && a.trace_store->markers.size() == a.marker_count && idx < a.marker_count) ? &a.trace_store->markers[idx] : nullptr; }
TeachingTraceChunkStatus ReadTeachingPreviewTraceChunk(const TeachingPreviewArtifact& a, std::string_view exp_ph, std::size_t start_idx, std::size_t max_samples, std::size_t max_bytes, TeachingTraceChunk& out_chunk, std::string* det) noexcept {
    try {
        out_chunk = {}; if (det != nullptr) det->clear();
        if (max_samples == 0u || max_bytes == 0u || max_bytes > kMaxTeachingTraceChunkBytes || !planning::IsValidTeachingSha256Hex64(exp_ph)) return SetStr(det, "invalid_trace_chunk_request"), TeachingTraceChunkStatus::INVALID_ARGUMENT;
        if (a.outcome != TeachingPreviewOutcome::PASS) return SetStr(det, "artifact_not_pass"), TeachingTraceChunkStatus::ARTIFACT_NOT_PASS;
        std::string vdet; if (!VerifyTeachingPreviewArtifactIntegrity(a, &vdet)) { if (det != nullptr) *det = vdet; return TeachingTraceChunkStatus::INTEGRITY_MISMATCH; }
        if (a.preview_hash != exp_ph) return SetStr(det, "preview_hash_mismatch"), TeachingTraceChunkStatus::PREVIEW_HASH_MISMATCH;
        if (start_idx >= a.sample_count) return SetStr(det, "start_sample_out_of_range"), TeachingTraceChunkStatus::OUT_OF_RANGE;
        const auto& ts = *a.trace_store; const std::size_t hi = std::min(max_samples, a.sample_count - start_idx);
        std::vector<std::pair<uint64_t, std::string>> ms; ms.reserve(ts.markers.size());
        for (const auto& m : ts.markers) ms.emplace_back(m.sample_index, DumpStrict(MarkerJson(m)));
        const std::string mid = "],\"operation_id\":\"" + a.operation_id + "\",\"preview_hash\":\"" + a.preview_hash + "\",\"sample_count\":";
        const std::string tail = "],\"schema_version\":\"" + std::string(kTeachingTraceChunkSchemaV10) + "\",\"start_sample_index\":" + std::to_string(start_idx) + ",\"total_samples\":" + std::to_string(a.sample_count) + ",\"trajectory_digest_sha256\":\"" + a.trajectory_digest_sha256 + "\"}";
        std::string smps; smps.reserve(std::min<std::size_t>(max_bytes, hi * 512u)); std::size_t best_n = 0u;
        for (std::size_t i = 0u; i < hi; ++i) {
            const std::size_t prev_sz = smps.size(), nn = i + 1u, ei = start_idx + nn; const bool fin = (ei == a.sample_count);
            if (i > 0u) { smps.push_back(','); } AppendSampleJson(smps, start_idx + i, ts.samples[start_idx + i]);
            std::size_t mb = 0u, mc = 0u; for (const auto& mp : ms) if ((mp.first >= start_idx && mp.first < ei) || (fin && mp.first == a.sample_count)) { if (mc++ > 0u) ++mb; mb += mp.second.size(); }
            if ((fin ? 34u : 35u) + mb + mid.size() + std::to_string(nn).size() + 12u + smps.size() + tail.size() > max_bytes) { smps.resize(prev_sz); break; }
            best_n = nn;
        }
        if (best_n == 0u) return SetStr(det, "chunk_budget_too_small"), TeachingTraceChunkStatus::CHUNK_BUDGET_TOO_SMALL;
        const bool fin = (start_idx + best_n) == a.sample_count; std::string best_json; best_json.reserve(max_bytes);
        best_json.append(fin ? "{\"is_final_chunk\":true,\"markers\":[" : "{\"is_final_chunk\":false,\"markers\":[");
        bool mf = false; for (const auto& mp : ms) if ((mp.first >= start_idx && mp.first < start_idx + best_n) || (fin && mp.first == a.sample_count)) { if (mf) best_json.push_back(','); mf = true; best_json.append(mp.second); }
        best_json.append(mid).append(std::to_string(best_n)).append(",\"samples\":[").append(smps).append(tail);
        if (best_json.size() > max_bytes) return SetStr(det, "chunk_budget_too_small"), TeachingTraceChunkStatus::CHUNK_BUDGET_TOO_SMALL;
        const std::string csha = planning::ComputeSha256Hex(best_json.data(), best_json.size());
        if (!planning::IsValidTeachingSha256Hex64(csha)) return SetStr(det, "chunk_sha256_failed"), TeachingTraceChunkStatus::INTEGRITY_MISMATCH;
        out_chunk = {kTeachingTraceChunkSchemaV10, a.operation_id, a.preview_hash, a.trajectory_digest_sha256, start_idx, best_n, a.sample_count, (start_idx + best_n) == a.sample_count, std::move(best_json), csha};
        return TeachingTraceChunkStatus::OK;
    } catch (...) { out_chunk = {}; SetStr(det, "internal_trace_chunk_exception"); return TeachingTraceChunkStatus::INTEGRITY_MISMATCH; }
}

bool VerifyTeachingTraceChunkIntegrity(const TeachingTraceChunk& c, std::string_view exp_ph, std::string_view exp_td, std::string* det) noexcept {
    try {
        if (det != nullptr) det->clear();
        if (c.schema_version != kTeachingTraceChunkSchemaV10 || !IsSafeId(c.operation_id) || c.canonical_json.empty() || c.canonical_json.size() > kMaxTeachingTraceChunkBytes ||
            c.sample_count == 0u || c.total_samples == 0u || c.start_sample_index >= c.total_samples || c.sample_count > (c.total_samples - c.start_sample_index) ||
            c.is_final_chunk != ((c.start_sample_index + c.sample_count) == c.total_samples)) return FailBool(det, "invalid_trace_chunk_bounds");
        if (!planning::IsValidTeachingSha256Hex64(exp_ph) || !planning::IsValidTeachingSha256Hex64(exp_td) || c.preview_hash != exp_ph || c.trajectory_digest_sha256 != exp_td ||
            !planning::IsValidTeachingSha256Hex64(c.chunk_sha256) || planning::ComputeSha256Hex(c.canonical_json.data(), c.canonical_json.size()) != c.chunk_sha256) return FailBool(det, "trace_chunk_digest_mismatch");
        if (!CheckCompactNoBom(c.canonical_json)) return FailBool(det, "trace_chunk_non_canonical_json");
        StrictChunkSax sax(c);
        return (nlohmann::json::sax_parse(c.canonical_json, &sax, nlohmann::json::input_format_t::json, true) && !sax.fail && sax.root && sax.d == 0u && sax.seen == 0x3FFu)
                   ? true : FailBool(det, "trace_chunk_json_fields_mismatch");
    } catch (...) { return FailBool(det, "internal_trace_chunk_verify_exception"); }
}

bool SerializeTeachingPreviewArtifactSummaryJson(const TeachingPreviewArtifact& a, std::string& out_json, std::string* det) noexcept {
    try {
        out_json.clear(); if (det != nullptr) det->clear();
        if (!VerifyTeachingPreviewArtifactIntegrity(a, det)) return false;
        auto os = [](const std::string& s) -> nlohmann::json { return s.empty() ? nlohmann::json(nullptr) : nlohmann::json(s); };
        nlohmann::json mj = nlohmann::json::array(), hj = nullptr, lj = nullptr;
        if (a.trace_store != nullptr) for (const auto& m : a.trace_store->markers) mj.push_back(MarkerJson(m));
        if (a.has_preview_diagnostic) { hj = nlohmann::json::parse(a.hmi_diagnostic_json, nullptr, false); lj = nlohmann::json::parse(a.llm_diagnostic_json, nullptr, false); }
        out_json = DumpStrict({{"artifact_integrity_sha256", a.artifact_integrity_sha256}, {"calibration_revision", a.calibration_revision}, {"catalog_id", os(a.catalog_id)}, {"catalog_revision", a.catalog_revision}, {"detail", a.detail}, {"diagnostic_code", a.diagnostic_code}, {"draft_sha256", os(a.draft_sha256)},
            {"envelope", {{"all_clear", a.envelope.all_clear}, {"corners_checked", a.envelope.corners_checked}, {"failed_corner_index", a.envelope.failed_corner_index}, {"max_tcp_speed_mm_s", a.envelope.has_max_tcp_speed ? nlohmann::json(Cz(a.envelope.max_tcp_speed_mm_s)) : nlohmann::json(nullptr)}, {"min_clearance_mm", a.envelope.has_min_clearance ? nlohmann::json(Cz(a.envelope.min_clearance_mm)) : nlohmann::json(nullptr)}, {"nominal_bursts", a.envelope.nominal_bursts}, {"nominal_checked", a.envelope.nominal_checked}}},
            {"execution_backend", a.execution_backend}, {"failed_stage", a.failed_stage}, {"hardware_isolated", a.hardware_isolated}, {"has_preview_diagnostic", a.has_preview_diagnostic}, {"hmi_diagnostic", std::move(hj)}, {"is_t1_mode", a.is_t1_mode}, {"llm_diagnostic", std::move(lj)}, {"marker_count", a.marker_count}, {"markers", std::move(mj)},
            {"native_skill_flow_sha256", os(a.native_skill_flow_sha256)}, {"operation_id", a.operation_id}, {"outcome", ToString(a.outcome)},
            {"pins", {{"calibration_content_hash", os(a.pins.calibration_content_hash)}, {"execution_backend", a.pins.execution_backend}, {"recipe_content_hash", os(a.pins.recipe_content_hash)}, {"robot_package_hash", os(a.pins.robot_package_hash)}, {"scene_geometry_hash", os(a.pins.scene_geometry_hash)}, {"skill_catalog_hash", os(a.pins.skill_catalog_hash)}, {"verification_policy_hash", os(a.pins.verification_policy_hash)}}},
            {"preview_hash", os(a.preview_hash)}, {"repairable", a.repairable}, {"sample_count", a.sample_count}, {"schema_version", a.schema_version}, {"semantic_sha256", os(a.semantic_sha256)}, {"trajectory_digest_sha256", os(a.trajectory_digest_sha256)}, {"visual_trace_ref", os(a.visual_trace_ref)}, {"world_id", os(a.world_id)}, {"world_revision", a.world_revision}});
        return true;
    } catch (...) { out_json.clear(); return FailBool(det, "internal_artifact_serialize_exception"); }
}
}  // namespace robotcontroller::exec

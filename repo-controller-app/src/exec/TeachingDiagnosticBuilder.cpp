// Non-RT preview-diagnostic/1.0 canonical builder & HMI/LLM projection (AI-TEACH-01-CF05, R3).
#include "robotcontroller/exec/BurstPreflightPipeline.hpp"
#include "robotcontroller/exec/SemanticSkillFlowResolver.hpp"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>

namespace robotcontroller::exec {
namespace {
constexpr const char* kPreviewDiagnosticSchemaV10 = "preview-diagnostic/1.0";
constexpr double kClearanceSentinelLimitMm = 1.0e9;
constexpr double kT1LimitMmS = 250.0;
inline double CleanZero(double v) noexcept { return (v == 0.0) ? 0.0 : v; }
bool SetErr(std::string* out_error, const char* msg) { if (out_error != nullptr) *out_error = msg; return false; }
bool EqAsciiIgnoreCase(std::string_view a, std::string_view b) noexcept {
    if (a.size() != b.size()) return false;
    for (std::size_t i = 0u; i < a.size(); ++i) {
        unsigned char ca = static_cast<unsigned char>(a[i]), cb = static_cast<unsigned char>(b[i]);
        if (ca >= 'a' && ca <= 'z') ca = static_cast<unsigned char>(ca - 'a' + 'A');
        if (cb >= 'a' && cb <= 'z') cb = static_cast<unsigned char>(cb - 'a' + 'A');
        if (ca != cb) return false;
    }
    return true;
}
bool IsReservedDosDevice(std::string_view s) noexcept {
    static constexpr std::array<const char*, 22u> kDos = {
        "CON", "PRN", "AUX", "NUL", "COM1", "COM2", "COM3", "COM4", "COM5", "COM6", "COM7", "COM8", "COM9",
        "LPT1", "LPT2", "LPT3", "LPT4", "LPT5", "LPT6", "LPT7", "LPT8", "LPT9"
    };
    for (const char* d : kDos) if (EqAsciiIgnoreCase(s, d)) return true;
    return false;
}
bool IsSafeDiagnosticId(std::string_view s) noexcept {
    if (s.empty() || s.size() > 128u || IsReservedDosDevice(s)) return false;
    for (unsigned char c : s) {
        if (!((c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '_' || c == '-')) return false;
    }
    return true;
}
bool IsValidSha256Hex64(std::string_view s) noexcept {
    if (s.size() != 64u) return false;
    for (unsigned char c : s) if (!((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f'))) return false;
    return true;
}
bool IsValidDiagCode(std::string_view s) noexcept {
    if (s.empty() || s.size() > 96u) return false;
    for (unsigned char c : s) if (!((c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '_')) return false;
    return true;
}
bool IsFailureDiagnosticCode(std::string_view code) noexcept {
    static constexpr std::array<const char*, 14u> kTokens = {
        "REJECTED", "FAILED", "EXCEEDED", "CONFLICT", "UNREACHABLE", "INVALID", "EMPTY",
        "FORBIDDEN", "OUT_OF_LIMITS", "STALE", "MISSING", "MISMATCH", "UNAVAILABLE", "ERROR"
    };
    for (const char* tok : kTokens) if (code.find(tok) != std::string_view::npos) return true;
    return code == "WORLD_REQUIRED";
}
bool IsFatalNonRepairableCode(std::string_view code, std::string_view col_verdict, bool invalid_zone_cfg) noexcept {
    if (invalid_zone_cfg || code.rfind("WORLD_", 0u) == 0u || code.rfind("INVALID_", 0u) == 0u) return true;
    if (col_verdict == "SCENE_STALE" || col_verdict == "SCENE_PARSE_ERROR" || col_verdict == "INVALID_INPUT") return true;
    return code == "SAFETY_SHIELD_REJECTED" || code == "SINGULARITY_CHECK_UNAVAILABLE" || code == "SUBMIT_IO_CONFLICT" ||
           code == "START_Q_OUT_OF_LIMITS" || code == "EMPTY_BURST" || code == "FK_FAILED" ||
           code == "DYNAMIC_OBB_FK_FAILED" || code == "WORKSPACE_ZONE_CONFIG_MISSING" || code == "PREVIEW_HASH_MISSING";
}
std::string SanitizeShieldReason(std::string_view s) {
    std::string out; out.reserve(std::min<std::size_t>(s.size(), 96u));
    for (unsigned char c : s) {
        if (out.size() >= 96u) break;
        if (c >= 0x20u && c <= 0x7Eu) out.push_back(static_cast<char>(c));
    }
    return out;
}
std::string_view ExtractSafeSpanNodeId(const SourceSpanPod& sp) noexcept {
    std::size_t len = 0u;
    while (len < sizeof(sp.node_id) && sp.node_id[len] != '\0') ++len;
    if (len == 0u || len >= sizeof(sp.node_id)) return {};
    const std::string_view v(sp.node_id, len);
    return IsSafeDiagnosticId(v) ? v : std::string_view{};
}
const char* FallbackFailureCode(BurstPreflightStatus st, BurstPreflightStage stg) noexcept {
    switch (st) {
        case BurstPreflightStatus::INVALID_CONFIG: return "INVALID_CONFIG";
        case BurstPreflightStatus::EMPTY_BURST: return "EMPTY_BURST";
        case BurstPreflightStatus::WEAVE_FORBIDDEN_ON_SPLINE_OR_RTCP: return "WEAVE_FORBIDDEN_ON_SPLINE_OR_RTCP";
        case BurstPreflightStatus::IK_UNREACHABLE_OR_DISCONTINUOUS: return "IK_UNREACHABLE_OR_DISCONTINUOUS";
        case BurstPreflightStatus::VELOCITY_OR_T1_EXCEEDED: return "VELOCITY_OR_T1_EXCEEDED";
        case BurstPreflightStatus::SUBMIT_IO_CONFLICT: return "SUBMIT_IO_CONFLICT";
        case BurstPreflightStatus::COLLISION_REJECTED: return "COLLISION_REJECTED";
        case BurstPreflightStatus::WORKSPACE_ZONE_REJECTED: return "WORKSPACE_ZONE_REJECTED";
        case BurstPreflightStatus::SAFETY_SHIELD_REJECTED: return "SAFETY_SHIELD_REJECTED";
        case BurstPreflightStatus::WORLD_REJECTED: return "WORLD_REQUIRED";
        default: return (stg == BurstPreflightStage::WORLD_VALIDATION) ? "WORLD_REQUIRED" : "INVALID_CONFIG";
    }
}
void EnforceCodeCheckConsistency(std::string_view code, TeachingDiagnosticChecks& chk) noexcept {
    if (code == "SUBMIT_IO_CONFLICT") chk.submit_io = DiagnosticCheckState::FAIL;
    else if (code == "START_Q_OUT_OF_LIMITS") chk.ik = DiagnosticCheckState::FAIL;
    else if (code == "CART_IK_UNREACHABLE" || code == "CIRC_IK_UNREACHABLE") chk.reachability = DiagnosticCheckState::FAIL;
    else if (code == "T1_SPEED_LIMIT_EXCEEDED" || code == "T1_TCP_SPEED_EXCEEDED") chk.t1_velocity = DiagnosticCheckState::FAIL;
    else if (code == "WORKSPACE_ZONE_REJECTED") chk.workspace_zones = DiagnosticCheckState::FAIL;
    else if (code == "COLLISION_REJECTED") chk.collision = DiagnosticCheckState::FAIL;
    else if (code == "SAFETY_SHIELD_REJECTED") chk.shield = DiagnosticCheckState::FAIL;
    else if (code == "SINGULARITY_CHECK_UNAVAILABLE") chk.singularity = DiagnosticCheckState::UNAVAILABLE;
    else if (code == "IK_UNREACHABLE_OR_DISCONTINUOUS" && chk.ik != DiagnosticCheckState::FAIL && chk.reachability != DiagnosticCheckState::FAIL)
        chk.ik = DiagnosticCheckState::FAIL;
}
void AppendJsonStr(std::string& out, std::string_view s) {
    out.push_back('"');
    for (unsigned char c : s) {
        if (c == '"' || c == '\\') { out.push_back('\\'); out.push_back(static_cast<char>(c)); }
        else if (c >= 0x20u && c <= 0x7Eu) { out.push_back(static_cast<char>(c)); }
    }
    out.push_back('"');
}
void AppendNullableStr(std::string& out, std::string_view s) { if (s.empty()) out.append("null"); else AppendJsonStr(out, s); }
void AppendU64(std::string& out, uint64_t v) {
    char b[32]; const auto r = std::to_chars(b, b + sizeof(b), v);
    if (r.ec == std::errc{}) out.append(b, static_cast<std::size_t>(r.ptr - b));
}
void AppendI64(std::string& out, int64_t v) {
    char b[32]; const auto r = std::to_chars(b, b + sizeof(b), v);
    if (r.ec == std::errc{}) out.append(b, static_cast<std::size_t>(r.ptr - b));
}
void AppendNullableU64(std::string& out, bool has, uint64_t v) { if (!has) out.append("null"); else AppendU64(out, v); }
void AppendNullableNum(std::string& out, bool has, double v) { if (!has || !std::isfinite(v)) out.append("null"); else out.append(nlohmann::json(CleanZero(v)).dump()); }
void AppendBool(std::string& out, bool v) { out.append(v ? "true" : "false"); }
}  // namespace

bool BuildTeachingPreviewDiagnosticJson(const BurstPreflightResult& preflight, const TeachingDiagnosticBuildInput& input,
                                        std::string& out_canonical_json, TeachingDiagnosticSummary* out_summary,
                                        std::string* out_error) noexcept {
    try {
        out_canonical_json.clear();
        if (out_summary != nullptr) *out_summary = {};
        if (out_error != nullptr) out_error->clear();
        if (!IsSafeDiagnosticId(input.operation_id)) return SetErr(out_error, "invalid_operation_id");
        if (!IsSafeDiagnosticId(input.world_id)) return SetErr(out_error, "invalid_world_id");
        if (input.world_revision == 0ULL) return SetErr(out_error, "invalid_world_revision");
        if (!IsValidSha256Hex64(input.draft_sha256)) return SetErr(out_error, "invalid_draft_sha256");
        if (!input.preview_hash.empty() && !IsValidSha256Hex64(input.preview_hash)) return SetErr(out_error, "invalid_preview_hash");
        if (!input.visual_trace_ref.empty() && !IsSafeDiagnosticId(input.visual_trace_ref)) return SetErr(out_error, "invalid_visual_trace_ref");
        if (input.audience != DiagnosticAudience::MACHINE_HMI && input.audience != DiagnosticAudience::LLM_PROJECTION)
            return SetErr(out_error, "invalid_diagnostic_audience");
        if (input.envelope.corners_checked > 64u || input.envelope.failed_corner_index < -1 || input.envelope.failed_corner_index > 63)
            return SetErr(out_error, "invalid_envelope_summary");

        const auto& ev = preflight.evidence;
        if (static_cast<uint8_t>(preflight.status) > static_cast<uint8_t>(BurstPreflightStatus::WORLD_REJECTED) ||
            static_cast<uint8_t>(preflight.failed_stage) > static_cast<uint8_t>(BurstPreflightStage::WORLD_VALIDATION) ||
            static_cast<uint8_t>(ev.clearance_scope) > static_cast<uint8_t>(DiagnosticClearanceScope::FULL_TRAJECTORY))
            return SetErr(out_error, "invalid_preflight_enum");
        if (preflight.status != BurstPreflightStatus::OK && !preflight.samples.empty()) return SetErr(out_error, "rejected_preflight_contains_samples");
        if (preflight.status == BurstPreflightStatus::OK && preflight.failed_stage != BurstPreflightStage::NONE) return SetErr(out_error, "inconsistent_preflight_ok_with_failed_stage");
        if (preflight.status != BurstPreflightStatus::OK && preflight.failed_stage == BurstPreflightStage::NONE) return SetErr(out_error, "inconsistent_preflight_reject_without_failed_stage");
        if (ev.has_zone_report && !ev.zones_configured) return SetErr(out_error, "inconsistent_zone_evidence");

        TeachingDiagnosticChecks chk{};
        // 1. Collision evidence (strict clearance scope & non-sentinel invariants)
        std::string col_verdict = "NOT_RUN", col_scope = "NOT_COMPUTED", col_obs_id;
        bool col_has_link = false, col_has_clr = false; uint64_t col_link_idx = 0ULL; double col_clr = 0.0;
        if (ev.has_collision_report) {
            const auto cv_u = static_cast<uint8_t>(ev.collision.verdict);
            if (cv_u == static_cast<uint8_t>(planning::CollisionVerdict::CLEAR)) {
                const bool ok_clear = ev.has_clearance && ev.clearance_complete &&
                                      ev.clearance_scope == DiagnosticClearanceScope::FULL_TRAJECTORY &&
                                      std::isfinite(ev.min_clearance_mm) && ev.min_clearance_mm >= 0.0 &&
                                      ev.min_clearance_mm < kClearanceSentinelLimitMm &&
                                      preflight.status != BurstPreflightStatus::COLLISION_REJECTED &&
                                      preflight.failed_stage != BurstPreflightStage::P4_COLLISION;
                if (ok_clear) { col_verdict = "CLEAR"; col_scope = "FULL_TRAJECTORY"; col_has_clr = true; col_clr = CleanZero(ev.min_clearance_mm); chk.collision = DiagnosticCheckState::PASS; }
                else { col_verdict = "INVALID_INPUT"; chk.collision = DiagnosticCheckState::FAIL; }
            } else if (ev.collision.verdict == planning::CollisionVerdict::OBB_COLLISION ||
                       ev.collision.verdict == planning::CollisionVerdict::FLOOR_COLLISION ||
                       ev.collision.verdict == planning::CollisionVerdict::SELF_COLLISION) {
                const bool ok_hit = ev.has_clearance && !ev.clearance_complete &&
                                    ev.clearance_scope == DiagnosticClearanceScope::CHECKED_PREFIX &&
                                    std::isfinite(ev.min_clearance_mm) && ev.min_clearance_mm < 0.0 &&
                                    ev.min_clearance_mm > -kClearanceSentinelLimitMm;
                chk.collision = DiagnosticCheckState::FAIL;
                if (ok_hit) { col_verdict = planning::ToString(ev.collision.verdict); col_scope = "CHECKED_PREFIX"; col_has_clr = true; col_clr = CleanZero(ev.min_clearance_mm); }
                else { col_verdict = "INVALID_INPUT"; }
                if (IsSafeDiagnosticId(ev.collision.colliding_id)) col_obs_id = ev.collision.colliding_id;
                if (ev.collision.link_index >= 0) { col_has_link = true; col_link_idx = static_cast<uint64_t>(ev.collision.link_index); }
            } else {
                col_verdict = (cv_u <= static_cast<uint8_t>(planning::CollisionVerdict::OBB_COLLISION)) ? planning::ToString(ev.collision.verdict) : "INVALID_INPUT";
                chk.collision = DiagnosticCheckState::FAIL;
                if (IsSafeDiagnosticId(ev.collision.colliding_id)) col_obs_id = ev.collision.colliding_id;
                if (ev.collision.link_index >= 0) { col_has_link = true; col_link_idx = static_cast<uint64_t>(ev.collision.link_index); }
            }
        }

        // 2. Workspace zone, 3. T1 velocity observation, 4. SafetyShield evidence
        bool wz_has_id = false, wz_has_ax = false, wz_has_step = false;
        uint64_t wz_id = 0ULL, wz_ax = 0ULL, wz_step = 0ULL;
        const bool invalid_zone_cfg = ev.has_zone_report && (ev.zone.verdict == robotcore::safety::ZoneVerdict::INVALID_CONFIG ||
                                                             ev.zone.verdict == robotcore::safety::ZoneVerdict::INVALID_INPUT);
        if (ev.zones_configured && ev.has_zone_report) {
            if (ev.zone.verdict == robotcore::safety::ZoneVerdict::CLEAR && preflight.failed_stage != BurstPreflightStage::P5_WORKSPACE_ZONES) {
                chk.workspace_zones = DiagnosticCheckState::PASS;
            } else {
                chk.workspace_zones = DiagnosticCheckState::FAIL;
                if (ev.zone.verdict == robotcore::safety::ZoneVerdict::CARTESIAN_ZONE_VIOLATION ||
                    ev.zone.verdict == robotcore::safety::ZoneVerdict::AXIS_ZONE_VIOLATION) {
                    static_assert(sizeof(ev.zone.violated_zone_id) == 1u);
                    wz_has_id = true; wz_id = static_cast<uint64_t>(ev.zone.violated_zone_id);
                    if (ev.zone.verdict == robotcore::safety::ZoneVerdict::AXIS_ZONE_VIOLATION && ev.zone.violated_axis_index >= 0 && ev.zone.violated_axis_index <= 10) {
                        wz_has_ax = true; wz_ax = static_cast<uint64_t>(ev.zone.violated_axis_index);
                    }
                    wz_has_step = true; wz_step = ev.has_failed_sample ? ev.failed_sample_index : static_cast<uint64_t>(ev.zone.violating_step);
                }
            }
        }
        const bool t1_has_obs = ev.has_observed_tcp_speed && std::isfinite(preflight.max_tcp_speed_mm_s) && preflight.max_tcp_speed_mm_s >= 0.0;
        const double t1_obs = t1_has_obs ? CleanZero(preflight.max_tcp_speed_mm_s) : 0.0;
        std::string sh_verdict = "NOT_RUN", sh_reason; bool sh_has_code = false; uint64_t sh_code = 0ULL;
        const uint16_t kSingularityCode = static_cast<uint16_t>(robotcore::safety::ViolationCode::SINGULARITY);
        if (ev.has_shield_run) {
            const bool rejected_shield = (preflight.status == BurstPreflightStatus::SAFETY_SHIELD_REJECTED) ||
                                         (ev.shield_verdict != robotcore::safety::Verdict::ACCEPT) || (preflight.shield_violation_code != 0u);
            if (!rejected_shield) { sh_verdict = "ACCEPT"; chk.shield = DiagnosticCheckState::PASS; }
            else {
                sh_verdict = (ev.shield_verdict == robotcore::safety::Verdict::CLAMP) ? "CLAMP" : "REJECT";
                chk.shield = DiagnosticCheckState::FAIL; sh_has_code = true; sh_code = static_cast<uint64_t>(preflight.shield_violation_code);
                sh_reason = SanitizeShieldReason(preflight.detail);
                if (sh_reason.empty()) sh_reason = SanitizeShieldReason(robotcore::safety::ToString(static_cast<robotcore::safety::ViolationCode>(preflight.shield_violation_code)));
                if (preflight.shield_violation_code == kSingularityCode) chk.singularity = DiagnosticCheckState::FAIL;
            }
        }

        // 5. Stage classification & §2.4.6 / §4.8.1 PASS invariant
        std::string res_str = "REJECTED", stage_str = ToString(preflight.failed_stage), code_str;
        if (preflight.status != BurstPreflightStatus::OK) {
            code_str = (IsValidDiagCode(preflight.diagnostic_code) && IsFailureDiagnosticCode(preflight.diagnostic_code))
                           ? preflight.diagnostic_code : std::string(FallbackFailureCode(preflight.status, preflight.failed_stage));
            if ((sh_has_code && sh_code == kSingularityCode && code_str == "SINGULARITY_CHECK_UNAVAILABLE") ||
                (code_str == "COLLISION_REJECTED" && col_verdict == "CLEAR") ||
                (code_str == "SAFETY_SHIELD_REJECTED" && sh_verdict == "ACCEPT"))
                return SetErr(out_error, "inconsistent_preflight_diagnostic_code");
            if (preflight.status == BurstPreflightStatus::INVALID_CONFIG || invalid_zone_cfg || code_str == "FK_FAILED" || code_str == "DYNAMIC_OBB_FK_FAILED")
                res_str = "ERROR";
            switch (preflight.failed_stage) {
                case BurstPreflightStage::WORLD_VALIDATION: break;
                case BurstPreflightStage::P1_IK_AND_WEAVE:
                    if (code_str == "CART_IK_UNREACHABLE" || code_str == "CIRC_IK_UNREACHABLE") chk.reachability = DiagnosticCheckState::FAIL;
                    else if (preflight.status != BurstPreflightStatus::INVALID_CONFIG && preflight.status != BurstPreflightStatus::EMPTY_BURST) chk.ik = DiagnosticCheckState::FAIL;
                    break;
                case BurstPreflightStage::P2_VELOCITY_AND_T1:
                    chk.t1_velocity = DiagnosticCheckState::FAIL;
                    if (ev.has_collision_report || ev.has_zone_report || ev.has_observed_tcp_speed) chk.ik = chk.reachability = chk.submit_io = DiagnosticCheckState::PASS;
                    break;
                case BurstPreflightStage::P3_SUBMIT_IO_CONFLICT: chk.submit_io = DiagnosticCheckState::FAIL; break;
                case BurstPreflightStage::P4_COLLISION: chk.ik = chk.reachability = chk.submit_io = DiagnosticCheckState::PASS; chk.collision = DiagnosticCheckState::FAIL; break;
                case BurstPreflightStage::P5_WORKSPACE_ZONES: chk.ik = chk.reachability = chk.submit_io = DiagnosticCheckState::PASS; chk.workspace_zones = DiagnosticCheckState::FAIL; break;
                case BurstPreflightStage::P6_SAFETY_SHIELD_DRY_RUN:
                    chk.ik = chk.reachability = chk.submit_io = DiagnosticCheckState::PASS;
                    if (preflight.status == BurstPreflightStatus::SAFETY_SHIELD_REJECTED) {
                        chk.shield = DiagnosticCheckState::FAIL;
                        if (sh_verdict == "ACCEPT") sh_verdict = "REJECT";
                        if (preflight.shield_violation_code == kSingularityCode) chk.singularity = DiagnosticCheckState::FAIL;
                        else if (!ev.singularity_check_enabled) chk.singularity = DiagnosticCheckState::UNAVAILABLE;
                    } else { chk.ik = DiagnosticCheckState::FAIL; }
                    break;
                default: break;
            }
        } else {
            chk.ik = chk.reachability = chk.submit_io = DiagnosticCheckState::PASS;
            if (chk.singularity != DiagnosticCheckState::FAIL) chk.singularity = ev.singularity_check_enabled ? DiagnosticCheckState::PASS : DiagnosticCheckState::UNAVAILABLE;
            chk.t1_velocity = (t1_has_obs && t1_obs <= kT1LimitMmS) ? DiagnosticCheckState::PASS : (t1_has_obs ? DiagnosticCheckState::FAIL : DiagnosticCheckState::NOT_RUN);
            if (chk.collision != DiagnosticCheckState::PASS) {
                stage_str = (col_verdict == "NOT_RUN") ? "WORLD_VALIDATION" : "P4_COLLISION";
                code_str = (col_verdict == "NOT_RUN") ? "WORLD_REQUIRED" : "COLLISION_REJECTED";
                if (code_str == "COLLISION_REJECTED") chk.collision = DiagnosticCheckState::FAIL;
            } else if (chk.workspace_zones != DiagnosticCheckState::PASS) {
                stage_str = "P5_WORKSPACE_ZONES";
                code_str = (chk.workspace_zones == DiagnosticCheckState::FAIL) ? "WORKSPACE_ZONE_REJECTED" : "WORKSPACE_ZONE_CONFIG_MISSING";
                if (invalid_zone_cfg) res_str = "ERROR";
            } else if (chk.shield != DiagnosticCheckState::PASS || sh_verdict != "ACCEPT") {
                stage_str = "P6_SAFETY_SHIELD_DRY_RUN"; code_str = "SAFETY_SHIELD_REJECTED"; chk.shield = DiagnosticCheckState::FAIL;
                if (sh_verdict == "ACCEPT") sh_verdict = "REJECT";
            } else if (chk.singularity != DiagnosticCheckState::PASS) {
                stage_str = "P6_SAFETY_SHIELD_DRY_RUN";
                code_str = (chk.singularity == DiagnosticCheckState::FAIL) ? "SAFETY_SHIELD_REJECTED" : "SINGULARITY_CHECK_UNAVAILABLE";
            } else if (chk.t1_velocity != DiagnosticCheckState::PASS) {
                stage_str = "P2_VELOCITY_AND_T1"; code_str = "T1_TCP_SPEED_EXCEEDED"; chk.t1_velocity = DiagnosticCheckState::FAIL;
            } else if (!input.envelope.nominal_checked || input.envelope.corners_checked != 64u ||
                       input.envelope.failed_corner_index != -1 || !input.envelope.all_clear) {
                stage_str = "ENVELOPE_VERIFICATION"; code_str = "ENVELOPE_VERIFICATION_FAILED";
            } else if (!input.immutable_context_pins_match) {
                stage_str = "WORLD_VALIDATION"; code_str = "WORLD_GEOMETRY_MISMATCH";
            } else if (input.preview_hash.empty()) {
                res_str = "ERROR"; stage_str = "ENVELOPE_VERIFICATION"; code_str = "PREVIEW_HASH_MISSING";
            } else { res_str = "PASS"; stage_str = "NONE"; code_str = "PREVIEW_PASS"; }
        }
        if (res_str != "PASS") {
            EnforceCodeCheckConsistency(code_str, chk);
            if (sh_has_code && sh_code == kSingularityCode) { chk.singularity = DiagnosticCheckState::FAIL; chk.shield = DiagnosticCheckState::FAIL; }
        }
        const bool is_pass = (res_str == "PASS");

        // 6. Source span attribution & repairable guard
        std::string native_id, semantic_id; bool has_sample_idx = false; uint64_t sample_idx = 0ULL;
        if (!is_pass) {
            const std::string_view nview = ExtractSafeSpanNodeId(preflight.offending_span);
            if (!nview.empty()) native_id.assign(nview.data(), nview.size());
            if (input.source_map != nullptr) {
                const std::string_view sview = LookupSemanticNodeForSpan(*input.source_map, preflight.offending_span);
                if (IsSafeDiagnosticId(sview)) semantic_id.assign(sview.data(), sview.size());
            }
            if (ev.has_failed_sample) { has_sample_idx = true; sample_idx = ev.failed_sample_index; }
        }
        const bool repairable = (!is_pass && res_str == "REJECTED" && input.allow_repairable && !IsFatalNonRepairableCode(code_str, col_verdict, invalid_zone_cfg));

        // 7. Serialize canonical preview-diagnostic/1.0 JSON (exact RFC 8259 sorted-key format, zero DOM map overhead)
        out_canonical_json.reserve(960u);
        auto& o = out_canonical_json;
        o.append("{\"checks\":{\"collision\":\""); o.append(ToString(chk.collision)); o.append("\",\"ik\":\""); o.append(ToString(chk.ik));
        o.append("\",\"reachability\":\""); o.append(ToString(chk.reachability)); o.append("\",\"shield\":\""); o.append(ToString(chk.shield));
        o.append("\",\"singularity\":\""); o.append(ToString(chk.singularity)); o.append("\",\"submit_io\":\""); o.append(ToString(chk.submit_io));
        o.append("\",\"t1_velocity\":\""); o.append(ToString(chk.t1_velocity)); o.append("\",\"workspace_zones\":\""); o.append(ToString(chk.workspace_zones));
        o.append("\"},\"collision\":{\"clearance_scope\":\""); o.append(col_scope);
        o.append("\",\"link_index\":"); AppendNullableU64(o, col_has_link, col_link_idx);
        o.append(",\"min_clearance_mm\":"); AppendNullableNum(o, col_has_clr, col_clr);
        o.append(",\"obstacle_id\":"); AppendNullableStr(o, col_obs_id); o.append(",\"verdict\":\""); o.append(col_verdict);
        o.append("\"},\"diagnostic_code\":"); AppendJsonStr(o, code_str); o.append(",\"draft_sha256\":"); AppendJsonStr(o, input.draft_sha256);
        o.append(",\"envelope\":{\"all_clear\":"); AppendBool(o, input.envelope.all_clear);
        o.append(",\"corners_checked\":"); AppendU64(o, input.envelope.corners_checked);
        o.append(",\"failed_corner_index\":"); AppendI64(o, input.envelope.failed_corner_index);
        o.append(",\"nominal_checked\":"); AppendBool(o, input.envelope.nominal_checked);
        o.append("},\"failed_stage\":"); AppendJsonStr(o, stage_str); o.append(",\"operation_id\":"); AppendJsonStr(o, input.operation_id);
        o.append(",\"preview_hash\":"); AppendNullableStr(o, is_pass ? input.preview_hash : std::string_view{});
        o.append(",\"repairable\":"); AppendBool(o, repairable); o.append(",\"result\":"); AppendJsonStr(o, res_str);
        o.append(",\"schema_version\":\""); o.append(kPreviewDiagnosticSchemaV10);
        o.append("\",\"shield\":{\"reason\":"); AppendNullableStr(o, sh_reason); o.append(",\"verdict\":\""); o.append(sh_verdict);
        o.append("\",\"violation_code\":"); AppendNullableU64(o, sh_has_code, sh_code);
        o.append("},\"source\":{\"native_node_id\":"); AppendNullableStr(o, native_id);
        o.append(",\"sample_index\":"); AppendNullableU64(o, has_sample_idx, sample_idx); o.append(",\"semantic_node_id\":"); AppendNullableStr(o, semantic_id);
        o.append("},\"t1_velocity\":{\"limit_mm_s\":250,\"max_observed_mm_s\":"); AppendNullableNum(o, t1_has_obs, t1_obs);
        o.append("},\"visual_trace_ref\":"); AppendNullableStr(o, (input.audience == DiagnosticAudience::LLM_PROJECTION) ? std::string_view{} : input.visual_trace_ref);
        o.append(",\"workspace_zone\":{\"axis_index\":"); AppendNullableU64(o, wz_has_ax, wz_ax);
        o.append(",\"violating_step\":"); AppendNullableU64(o, wz_has_step, wz_step); o.append(",\"zone_id\":"); AppendNullableU64(o, wz_has_id, wz_id);
        o.append("},\"world_id\":"); AppendJsonStr(o, input.world_id); o.append(",\"world_revision\":"); AppendU64(o, input.world_revision); o.push_back('}');
        if (out_summary != nullptr) {
            *out_summary = {std::move(res_str), std::move(stage_str), std::move(code_str),
                            std::move(semantic_id), std::move(native_id), has_sample_idx, repairable, sample_idx, chk};
        }
        return true;
    } catch (...) {
        out_canonical_json.clear();
        if (out_summary != nullptr) *out_summary = {};
        if (out_error != nullptr) { try { *out_error = "internal_exception"; } catch (...) { out_error->clear(); } }
        return false;
    }
}
}  // namespace robotcontroller::exec

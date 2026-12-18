// Non-RT Bounded & Durable Teaching Operation Idempotency Store & Digest Engine (AI-TEACH-01-CF08B, R3).
#include "robotcontroller/exec/TeachingIdempotencyStore.hpp"
#include "robotcontroller/exec/TeachingPreviewContext.hpp"
#include "robotcontroller/planning/ApprovedSkillTemplateRegistry.hpp"
#include "robotcontroller/planning/TeachingSkillCatalog.hpp"
#include "robotcontroller/planning/TeachingTransactionJournal.hpp"
#include "robotcontroller/planning/TeachingWorldSnapshot.hpp"
#include <robotcore/safety/PayloadAndCycleTiming.hpp>
#include <nlohmann/json.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <functional>
#include <list>
#include <map>
#include <mutex>
#include <tuple>
#include <unordered_map>
#include <utility>

namespace robotcontroller::planning {
std::string ComputeSha256Hex(const void* data, std::size_t size);
namespace detail { bool IsPathSafeNonSymlink(const std::filesystem::path& raw_p, bool expect_dir, bool allow_missing) noexcept; }
}  // namespace robotcontroller::planning

namespace robotcontroller::exec {
namespace detail { void SetOutDetail(std::string* out_detail, std::string_view msg) noexcept; }
namespace {
using ISt = TeachingIdempotencyStatus; using ESt = TeachingIdempotencyEntryState; using OpSt = TeachingOperationStatus; using OpS = TeachingOperationState;
using Act = TeachingOperationAction; using Rk = TeachingOperationResultKind; using JSt = planning::TeachingJournalStatus; using JSg = planning::TeachingJournalStage;
using Princ = planning::TeachingHmiPrincipalKind; using InvR = planning::TeachingInvalidationReason;
enum class IdemEv : uint8_t { IDEM_BEGIN = 0, IDEM_COMMITTED = 1, IDEM_ABORTED = 2, IDEM_CONFLICT = 3, RECOVERY_QUARANTINE = 4, IDEM_EVICTED = 5 };
enum class KPh : uint8_t { OPEN = 0, COMMITTED = 1, ABORTED = 2, QUARANTINED = 3 };
struct KRec { KPh ph = KPh::OPEN; uint64_t order_seq = 0ULL; TeachingIdempotencyRecord rec{}; };
constexpr std::array<const char*, 14u> kIStNames{"OK", "ACQUIRED", "REPLAY_COMMITTED", "IN_PROGRESS", "CONFLICT", "NOT_RECOVERED", "RECOVERY_REQUIRED", "CORRUPT_JOURNAL", "SECRET_LEAK_BLOCKED", "CAPACITY_EXCEEDED", "IO_ERROR", "INVALID_ARGUMENT", "INTERNAL_ERROR", "NOT_FOUND"};
constexpr std::array<const char*, 4u> kEStNames{"IN_PROGRESS", "COMMITTED", "RECOVERED_COMMITTED", "RECOVERED_INCOMPLETE"};
constexpr std::array<const char*, 6u> kEvNames{"IDEM_BEGIN", "IDEM_COMMITTED", "IDEM_ABORTED", "IDEM_CONFLICT", "RECOVERY_QUARANTINE", "IDEM_EVICTED"};
constexpr std::size_t kIdemFrameKeyCount = 34u;
struct SecretWiper { std::string& s; ~SecretWiper() noexcept { planning::WipeTeachingApprovalSecret(s); } };
template <typename T> bool AliasesObj(const std::string* p, const T& o) noexcept { return p != nullptr && std::less_equal<const void*>{}(&o, p) && std::less<const void*>{}(p, reinterpret_cast<const char*>(&o) + sizeof(T)); }
template <typename T> std::string* SafeDet(std::string* d, const T& o) noexcept { return AliasesObj(d, o) ? nullptr : d; }
ISt Ret(std::string* d, ISt st, std::string_view m) noexcept { detail::SetOutDetail(d, m); return st; }

bool ContainsCi(std::string_view hay, std::string_view needle) noexcept {
    if (needle.empty() || hay.size() < needle.size()) { return false; }
    for (std::size_t i = 0u; i + needle.size() <= hay.size(); ++i) {
        std::size_t j = 0u; for (; j < needle.size(); ++j) { const unsigned char a = static_cast<unsigned char>(hay[i + j]); if (static_cast<unsigned char>((a >= 'A' && a <= 'Z') ? (a - 'A' + 'a') : a) != static_cast<unsigned char>(needle[j])) { break; } }
        if (j == needle.size()) { return true; }
    } return false;
}
bool ContainsForbiddenSecret(std::string_view sv) noexcept { static constexpr std::array<const char*, 9u> kBad{"one_time_challenge", "challenge_hash", "challenge_digest", "\"challenge\"", "mastership_token", "passcode", "password", "auth_token", "raw_semantic_flow_json"}; for (const char* k : kBad) { if (ContainsCi(sv, k)) { return true; } } return false; }
bool IsMutatingAction(Act a) noexcept { return static_cast<uint8_t>(a) <= static_cast<uint8_t>(Act::CANCEL) && a != Act::GET_STATE; }
bool IsSafeIdNoSecret(std::string_view s) noexcept { return planning::IsSafeTeachingApprovalId(s) && !ContainsForbiddenSecret(s); }
bool IsValidIdemKey(const TeachingIdempotencyKey& k) noexcept { return (k.principal == Princ::TEACHING_PROPOSAL_ONLY || IsMachineHmiPrincipal(k.principal)) && IsMutatingAction(k.action) && IsSafeIdNoSecret(k.client_id) && IsSafeIdNoSecret(k.session_id) && IsSafeIdNoSecret(k.idempotency_key); }
std::string EncodeMapKey(const TeachingIdempotencyKey& k) {
    std::string s; s.reserve(k.client_id.size() + k.session_id.size() + k.idempotency_key.size() + 32u);
    s.append(std::to_string(static_cast<unsigned>(k.principal))).push_back(':'); s.append(std::to_string(static_cast<unsigned>(k.action))).push_back(':');
    s.append(std::to_string(k.client_id.size())).push_back(':'); s.append(k.client_id).push_back(':'); s.append(std::to_string(k.session_id.size())).push_back(':'); s.append(k.session_id).push_back(':'); s.append(std::to_string(k.idempotency_key.size())).push_back(':'); s.append(k.idempotency_key); return s;
}
bool IsSafeOptId(std::string_view s) noexcept { return s.empty() || planning::IsSafeTeachingApprovalId(s); }
bool IsSafeOptHex(std::string_view s) noexcept { return s.empty() || planning::IsValidTeachingSha256Hex64(s); }
bool IsSafeDetailStr(std::string_view s) noexcept { if (s.size() > 256u || ContainsForbiddenSecret(s)) { return false; } for (unsigned char c : s) { if (c < 0x20u || c > 0x7Eu) { return false; } } return true; }
bool CachedHasSecret(const TeachingIdempotencyCachedResult& r) noexcept { return ContainsForbiddenSecret(r.operation_id) || ContainsForbiddenSecret(r.world_id) || ContainsForbiddenSecret(r.catalog_id) || ContainsForbiddenSecret(r.approval_id) || ContainsForbiddenSecret(r.audit_receipt_id) || ContainsForbiddenSecret(r.fault_code) || ContainsForbiddenSecret(r.detail); }
bool ValidateCachedResult(const TeachingIdempotencyCachedResult& r, const char*& err) noexcept {
    if (static_cast<std::size_t>(r.status) > static_cast<std::size_t>(OpSt::IDEMPOTENCY_CONFLICT) || static_cast<std::size_t>(r.execution_state) > static_cast<std::size_t>(OpS::FAULTED) || static_cast<std::size_t>(r.result_kind) > static_cast<std::size_t>(Rk::ERROR) || r.poll_after_ms > 60000u) { err = "invalid_cached_enum_or_poll"; return false; }
    if (CachedHasSecret(r)) { err = "forbidden_secret_in_cached_result"; return false; }
    if (!IsSafeOptId(r.operation_id) || !IsSafeOptId(r.world_id) || !IsSafeOptId(r.catalog_id) || !IsSafeOptId(r.approval_id) || !IsSafeOptId(r.audit_receipt_id) || !IsSafeOptId(r.fault_code)) { err = "invalid_cached_identifier"; return false; }
    if (!IsSafeOptHex(r.draft_sha256) || !IsSafeOptHex(r.preview_hash) || !IsSafeDetailStr(r.detail)) { err = "invalid_cached_hash_or_detail"; return false; } return true;
}
bool ReqStr(const nlohmann::json& j, const char* k, std::string& o) { const auto it = j.find(k); return it != j.end() && it->is_string() && (o = it->get<std::string>(), true); }
bool ReqBool(const nlohmann::json& j, const char* k, bool& o) { const auto it = j.find(k); return it != j.end() && it->is_boolean() && (o = it->get<bool>(), true); }
bool ReqU64(const nlohmann::json& j, const char* k, uint64_t& o) { const auto it = j.find(k); if (it == j.end() || !it->is_number_integer()) { return false; } return it->is_number_unsigned() ? (o = it->get<uint64_t>(), true) : (it->get<int64_t>() >= 0 && (o = static_cast<uint64_t>(it->get<int64_t>()), true)); }
template <typename E> bool ParseEnumName(std::string_view s, std::size_t n, E& out) noexcept { for (std::size_t i = 0u; i < n; ++i) { const auto e = static_cast<E>(i); if (s == ToString(e)) { out = e; return true; } } return false; }
bool ParseEvName(std::string_view s, IdemEv& out) noexcept { for (std::size_t i = 0u; i < kEvNames.size(); ++i) { if (s == kEvNames[i]) { out = static_cast<IdemEv>(i); return true; } } return false; }

bool BuildSignedIdemFrameLine(uint64_t seq, std::string_view prev_h, IdemEv ev, uint64_t boot, const TeachingIdempotencyKey& key,
                              std::string_view digest, const TeachingIdempotencyCachedResult& c, std::string& out_line, std::string& out_sha) noexcept {
    out_line.clear(); out_sha.clear();
    try {
        const bool is_rec = (ev == IdemEv::RECOVERY_QUARANTINE); const char* verr = nullptr;
        if (seq == 0ULL || boot == 0ULL || !planning::IsValidTeachingSha256Hex64(prev_h) || (!is_rec && (!IsValidIdemKey(key) || !planning::IsValidTeachingSha256Hex64(digest))) || !ValidateCachedResult(c, verr)) { return false; }
        nlohmann::json doc = {
            {"action", is_rec ? std::string{} : std::string(ToString(key.action))}, {"approval_id", c.approval_id}, {"audit_receipt_id", c.audit_receipt_id}, {"authority_epoch", c.authority_epoch}, {"cancel_acknowledged", c.cancel_acknowledged},
            {"catalog_id", c.catalog_id}, {"catalog_revision", c.catalog_revision}, {"client_id", is_rec ? std::string{} : key.client_id}, {"daemon_boot_epoch", boot}, {"detail", c.detail}, {"draft_revision", c.draft_revision},
            {"draft_sha256", c.draft_sha256}, {"event_type", std::string(kEvNames[static_cast<std::size_t>(ev)])}, {"execution_state", std::string(ToString(c.execution_state))}, {"fault_code", c.fault_code},
            {"idempotency_key", is_rec ? std::string{} : key.idempotency_key}, {"operation_id", c.operation_id}, {"poll_after_ms", static_cast<uint64_t>(c.poll_after_ms)}, {"prev_frame_sha256", std::string(prev_h)},
            {"preview_hash", c.preview_hash}, {"principal", is_rec ? std::string{} : std::string(planning::ToString(key.principal))}, {"request_digest_sha256", is_rec ? std::string{} : std::string(digest)},
            {"restricted_ir_valid", c.restricted_ir_valid}, {"result_kind", std::string(ToString(c.result_kind))}, {"result_status", std::string(ToString(c.status))}, {"schema", kTeachingIdempotencyFrameSchemaV10},
            {"seam_group_count", static_cast<uint64_t>(c.seam_group_count)}, {"semantic_node_count", static_cast<uint64_t>(c.semantic_node_count)}, {"seq", seq}, {"session_id", is_rec ? std::string{} : key.session_id},
            {"terminal", c.terminal}, {"world_id", c.world_id}, {"world_revision", c.world_revision}
        };
        if (doc.size() != kIdemFrameKeyCount - 1u) { return false; }
        const std::string uns = doc.dump(-1, ' ', false, nlohmann::json::error_handler_t::strict), sha = planning::ComputeSha256Hex(uns.data(), uns.size());
        if (!planning::IsValidTeachingSha256Hex64(sha)) { return false; }
        doc["frame_sha256"] = sha; std::string line = doc.dump(-1, ' ', false, nlohmann::json::error_handler_t::strict); line.push_back('\n');
        if (line.size() > kMaxTeachingIdempotencyFrameBytes || ContainsForbiddenSecret(line)) { return false; }
        out_line = std::move(line); out_sha = sha; return true;
    } catch (...) { out_line.clear(); out_sha.clear(); return false; }
}
struct ParsedIdemFrame { uint64_t seq = 0ULL, boot = 0ULL; IdemEv ev = IdemEv::RECOVERY_QUARANTINE; std::string prev_h, frame_sha, digest; TeachingIdempotencyKey key{}; TeachingIdempotencyCachedResult cached{}; };
ISt ParseIdemFrameLineStrict(std::string_view line, uint64_t exp_seq, std::string_view exp_prev, ParsedIdemFrame& f, std::string& err) {
    f = {}; err.clear();
    if (line.empty() || line.size() > kMaxTeachingIdempotencyFrameBytes) { err = "empty_or_oversized_idem_frame"; return ISt::CORRUPT_JOURNAL; }
    if (ContainsForbiddenSecret(line)) { err = "forbidden_secret_in_idem_frame"; return ISt::SECRET_LEAK_BLOCKED; }
    std::string canon, cdet;
    if (planning::CanonicalizeTeachingJsonStrict(line, canon, nullptr, &cdet) != planning::TeachingHashStatus::OK) { err = cdet.empty() ? "non_canonical_idem_frame" : cdet; return ISt::CORRUPT_JOURNAL; }
    if (ContainsForbiddenSecret(canon)) { err = "forbidden_secret_in_canonical_idem_frame"; return ISt::SECRET_LEAK_BLOCKED; }
    if (line != canon) { err = "non_canonical_idem_frame"; return ISt::CORRUPT_JOURNAL; }
    const nlohmann::json j = nlohmann::json::parse(canon, nullptr, false);
    if (j.is_discarded() || !j.is_object() || j.size() != kIdemFrameKeyCount) { err = "idem_frame_closed_key_count_invalid"; return ISt::CORRUPT_JOURNAL; }
    std::string schema, ev_s, pr_s, act_s, st_s, es_s, rk_s;
    if (!ReqStr(j, "schema", schema) || schema != kTeachingIdempotencyFrameSchemaV10 || !ReqStr(j, "frame_sha256", f.frame_sha) || !planning::IsValidTeachingSha256Hex64(f.frame_sha)) { err = "idem_frame_schema_or_hash_invalid"; return ISt::CORRUPT_JOURNAL; }
    nlohmann::json uj = j; uj.erase("frame_sha256"); const std::string us = uj.dump(-1, ' ', false, nlohmann::json::error_handler_t::strict);
    if (planning::ComputeSha256Hex(us.data(), us.size()) != f.frame_sha) { err = "idem_frame_sha256_mismatch"; return ISt::CORRUPT_JOURNAL; }
    if (!ReqU64(j, "seq", f.seq) || !ReqStr(j, "prev_frame_sha256", f.prev_h) || f.seq != exp_seq || f.prev_h != exp_prev || !ReqU64(j, "daemon_boot_epoch", f.boot) || f.boot == 0ULL) { err = "idem_frame_seq_or_chain_broken"; return ISt::CORRUPT_JOURNAL; }
    uint64_t poll_u = 0ULL, snc_u = 0ULL, sgc_u = 0ULL; auto& c = f.cached;
    if (!ReqStr(j, "event_type", ev_s) || !ParseEvName(ev_s, f.ev) || !ReqStr(j, "principal", pr_s) || !ReqStr(j, "action", act_s) || !ReqStr(j, "client_id", f.key.client_id) ||
        !ReqStr(j, "session_id", f.key.session_id) || !ReqStr(j, "idempotency_key", f.key.idempotency_key) || !ReqStr(j, "request_digest_sha256", f.digest) || !ReqStr(j, "result_status", st_s) ||
        !ReqStr(j, "execution_state", es_s) || !ReqStr(j, "result_kind", rk_s) || !ParseEnumName<OpSt>(st_s, 18u, c.status) || !ParseEnumName<OpS>(es_s, 16u, c.execution_state) ||
        !ParseEnumName<Rk>(rk_s, 4u, c.result_kind) || !ReqStr(j, "operation_id", c.operation_id) || !ReqStr(j, "world_id", c.world_id) || !ReqStr(j, "catalog_id", c.catalog_id) ||
        !ReqStr(j, "draft_sha256", c.draft_sha256) || !ReqStr(j, "preview_hash", c.preview_hash) || !ReqStr(j, "approval_id", c.approval_id) || !ReqStr(j, "audit_receipt_id", c.audit_receipt_id) ||
        !ReqStr(j, "fault_code", c.fault_code) || !ReqStr(j, "detail", c.detail) || !ReqU64(j, "world_revision", c.world_revision) || !ReqU64(j, "catalog_revision", c.catalog_revision) ||
        !ReqU64(j, "draft_revision", c.draft_revision) || !ReqU64(j, "authority_epoch", c.authority_epoch) || !ReqU64(j, "poll_after_ms", poll_u) || !ReqBool(j, "cancel_acknowledged", c.cancel_acknowledged) ||
        !ReqBool(j, "terminal", c.terminal) || !ReqBool(j, "restricted_ir_valid", c.restricted_ir_valid) || !ReqU64(j, "semantic_node_count", snc_u) || !ReqU64(j, "seam_group_count", sgc_u) || poll_u > 60000ULL) { err = "idem_frame_field_validation_failed"; return ISt::CORRUPT_JOURNAL; }
    c.poll_after_ms = static_cast<uint32_t>(poll_u); c.semantic_node_count = static_cast<std::size_t>(snc_u); c.seam_group_count = static_cast<std::size_t>(sgc_u); c.daemon_boot_epoch = f.boot; c.auto_replay_authorized = false;
    const char* verr = nullptr; if (!ValidateCachedResult(c, verr)) { err = verr; return ISt::CORRUPT_JOURNAL; }
    if (f.ev == IdemEv::RECOVERY_QUARANTINE) { if (!pr_s.empty() || !act_s.empty() || !f.key.client_id.empty() || !f.key.session_id.empty() || !f.key.idempotency_key.empty() || !f.digest.empty()) { err = "idem_recovery_frame_unexpected_key"; return ISt::CORRUPT_JOURNAL; } }
    else if (!ParseEnumName<Princ>(pr_s, 7u, f.key.principal) || !ParseEnumName<Act>(act_s, 9u, f.key.action) || !IsValidIdemKey(f.key) || !planning::IsValidTeachingSha256Hex64(f.digest)) { err = "idem_frame_invalid_key_or_digest"; return ISt::CORRUPT_JOURNAL; }
    return ISt::OK;
}
struct DigestBuf {
    std::string b;
    void Tag(std::string_view t) { b.append(t); b.push_back('\n'); }
    void Str(std::string_view s) { b.append(std::to_string(s.size())); b.push_back(':'); b.append(s); b.push_back('\n'); }
    void U64(uint64_t v) { b.append("u:"); b.append(std::to_string(v)); b.push_back('\n'); }
    void Bool(bool v) { b.append(v ? "b:1\n" : "b:0\n"); }
    void Dbl(double v) { if (std::isnan(v)) { b.append("d:nan\n"); return; } const double cz = (v == 0.0) ? 0.0 : v; uint64_t u = 0ULL; std::memcpy(&u, &cz, sizeof(u)); U64(u); }
    template <std::size_t N> void Arr(const std::array<double, N>& a) { for (double v : a) { Dbl(v); } }
    void Pins(const planning::TeachingExecutionPins& p) { Str(p.scene_geometry_hash); Str(p.recipe_content_hash); Str(p.robot_package_hash); Str(p.skill_catalog_hash); Str(p.verification_policy_hash); Str(p.calibration_content_hash); Str(p.execution_backend); }
    void TplRec(const planning::SkillTemplateRecord* rec) {
        Bool(rec != nullptr); if (!rec) { return; } std::string j; if (planning::SerializeTeachingManifestV11RecordJson(*rec, j, nullptr)) { Tag("V11"); Str(j); return; }
        const auto& m = rec->manifest; Tag("RAW_TPL"); U64(static_cast<uint64_t>(rec->status)); U64(rec->saved_revision); U64(static_cast<uint64_t>(rec->approved_ts_ms));
        Str(m.schema_version); Str(m.template_id); Str(m.skill_flow_json); Str(m.skill_flow_canonical_sha256); Str(m.template_sha256); Bool(m.teaching_pins.has_value()); if (m.teaching_pins) { Pins(*m.teaching_pins); }
    }
    std::string FinalHex() const { return planning::ComputeSha256Hex(b.data(), b.size()); }
};
bool HashContextBusinessImmutable(DigestBuf& d, const TeachingPreviewContext& ctx) {
    if (!ctx.world || !ctx.catalog) { return false; }
    std::string pkg_sha; const bool pkg_ok = (planning::ComputeTeachingRobotPackageHash(ctx.package, ctx.collision_policy, pkg_sha) == planning::TeachingHashStatus::OK);
    d.Str(ctx.world->world_id); d.U64(ctx.world->revision); d.Str(ctx.world->world_sha256); d.Str(ctx.world->snapshot_sha256); d.Str(ctx.world->scene_geometry_hash);
    d.Str(ctx.catalog->catalog_id); d.U64(ctx.catalog->revision); d.Str(ctx.catalog->catalog_sha256); d.Bool(ctx.assets != nullptr); if (ctx.assets) { d.Str(ctx.assets->assets_content_hash); d.Str(ctx.assets->recipe_content_hash); }
    d.Bool(pkg_ok); d.Str(pkg_sha); d.Str(ctx.tool.tcp_id); d.Str(ctx.tool.frame_id); d.Arr(ctx.tool.tcp_xyz_mm); d.Arr(ctx.tool.tcp_rpy_rad); d.Arr(ctx.start_q11); d.Arr(ctx.nominal_T_base_workpiece);
    const auto& cp = ctx.collision_policy; d.Dbl(cp.floor_z_mm); d.Dbl(cp.safety_margin_mm); d.Dbl(cp.workpiece_torch_clearance_mm); d.U64(cp.max_scene_age_ns); d.U64(cp.substeps_per_segment); d.Dbl(cp.max_tcp_substep_mm);
    d.U64(ctx.zones.cartesian_count); for (uint8_t i = 0u; i < ctx.zones.cartesian_count && i < ctx.zones.cartesian.size(); ++i) { const auto& z = ctx.zones.cartesian[i]; d.U64(z.id); d.U64(static_cast<uint64_t>(z.mode)); d.Bool(z.check_flange_and_wrist); d.Arr(z.origin_xyz_mm); d.Arr(z.origin_rpy_rad); d.Arr(z.min_xyz_mm); d.Arr(z.max_xyz_mm); }
    d.U64(ctx.zones.axis_count); for (uint8_t i = 0u; i < ctx.zones.axis_count && i < ctx.zones.axis.size(); ++i) { const auto& z = ctx.zones.axis[i]; d.U64(z.id); d.U64(static_cast<uint64_t>(z.mode)); d.U64(z.axis_mask); d.Arr(z.min_rad); d.Arr(z.max_rad); }
    d.U64(ctx.submit_rules.size()); for (const auto& r : ctx.submit_rules) { d.Str(r.rule_id); d.Str(r.raw_statement); d.U64(static_cast<uint64_t>(r.op)); d.U64(r.in_a); d.U64(r.in_b); d.U64(r.target_out_pin); d.U64(static_cast<uint64_t>(r.stop_mode)); d.Bool(r.const_val); }
    const auto& e = ctx.envelope; d.Dbl(e.dx_max_mm); d.Dbl(e.dy_max_mm); d.Dbl(e.dz_max_mm); d.Dbl(e.droll_max_deg); d.Dbl(e.dpitch_max_deg); d.Dbl(e.dyaw_max_deg);
    d.Dbl(ctx.payload_velocity_scale); d.Dbl(ctx.payload_accel_jerk_scale); d.Bool(ctx.payload_verified); d.U64(ctx.max_world_age_ns); d.Bool(ctx.is_t1_mode); d.Bool(ctx.require_verified_world); d.Bool(ctx.hardware_isolated);
    const auto& p = ctx.pins; d.Str(p.robot_model_id); d.Str(p.tcp_id); d.Str(p.workpiece_frame_id); d.Str(p.sensor_calibration_id); d.Str(p.payload_id); d.Str(p.policy_version); d.Str(p.execution_backend);
    d.U64(p.tcp_revision); d.U64(p.workpiece_frame_revision); d.U64(p.sensor_calib_revision); d.U64(p.workspace_zones_revision); d.U64(p.payload_revision); d.Bool(p.require_sim_phase1); d.Bool(p.require_fixture); d.Bool(p.require_clamp);
    d.U64(p.required_object_ids.size()); for (const auto& oid : p.required_object_ids) { d.Str(oid); } return true;
}
void FillViewFromCachedLocal(const TeachingIdempotencyCachedResult& c, std::string_view req_id, std::string_view idem_key, bool post_restart, TeachingOperationStateView& out_v) {
    out_v = {}; const bool inv = (post_restart && IsActiveTeachingOperationState(c.execution_state));
    out_v.operation_id = c.operation_id; out_v.request_id.assign(req_id); out_v.idempotency_key.assign(idem_key); out_v.world_id = c.world_id; out_v.catalog_id = c.catalog_id;
    out_v.world_revision = c.world_revision; out_v.catalog_revision = c.catalog_revision; out_v.draft_revision = c.draft_revision; out_v.authority_epoch = c.authority_epoch;
    out_v.draft_sha256 = c.draft_sha256; out_v.preview_hash = inv ? std::string{} : c.preview_hash; out_v.approval_id = c.approval_id; out_v.audit_receipt_id = c.audit_receipt_id;
    out_v.execution_state = inv ? OpS::INVALIDATED : c.execution_state; out_v.fault_code = inv ? "DAEMON_RESTART_NO_AUTO_REPLAY" : c.fault_code; out_v.result = c.result_kind;
    out_v.recovery_required = (out_v.execution_state == OpS::RECOVERY_REQUIRED); out_v.cancel_acknowledged = c.cancel_acknowledged; out_v.terminal = IsTerminalTeachingOperationState(out_v.execution_state);
    out_v.auto_replay_authorized = false; out_v.restricted_ir_valid = c.restricted_ir_valid; out_v.semantic_node_count = c.semantic_node_count; out_v.seam_group_count = c.seam_group_count;
}
void FillReconciledTxLocal(const TeachingIdempotencyRecord& ex, planning::TeachingApprovalState st, InvR inv_r, planning::TeachingApprovalTransaction& out_tx) {
    out_tx = {}; out_tx.approval_id = ex.cached.approval_id; out_tx.operation_id = ex.cached.operation_id; out_tx.draft_sha256 = ex.cached.draft_sha256; out_tx.preview_hash = ex.cached.preview_hash;
    out_tx.world_id = ex.cached.world_id; out_tx.world_revision = ex.cached.world_revision; out_tx.draft_revision = ex.cached.draft_revision; out_tx.mastership_epoch = ex.cached.authority_epoch;
    out_tx.daemon_boot_epoch = ex.cached.daemon_boot_epoch; out_tx.owner_client_id = ex.key.client_id; out_tx.operator_session_id = ex.key.session_id; out_tx.audit_receipt_id = ex.cached.audit_receipt_id;
    out_tx.state = st; out_tx.invalidation_reason = inv_r; if (st == planning::TeachingApprovalState::REJECTED) { out_tx.reject_reason_code = ex.cached.fault_code; }
}
bool CheckHmiEpochLocal(const TeachingIdempotencyRecord& ex, const planning::TeachingApprovalLiveSnapshot& live) noexcept {
    return ex.state != ESt::RECOVERED_COMMITTED && (ex.cached.authority_epoch == 0ULL || live.mastership_epoch == ex.cached.authority_epoch) && (ex.cached.daemon_boot_epoch == 0ULL || live.daemon_boot_epoch == ex.cached.daemon_boot_epoch);
}
}  // namespace

const char* ToString(ISt s) noexcept { return static_cast<std::size_t>(s) < kIStNames.size() ? kIStNames[static_cast<std::size_t>(s)] : "INTERNAL_ERROR"; }
const char* ToString(ESt s) noexcept { return static_cast<std::size_t>(s) < kEStNames.size() ? kEStNames[static_cast<std::size_t>(s)] : "RECOVERED_INCOMPLETE"; }

struct TeachingIdempotencyStore::Impl {
    std::filesystem::path store_dir; planning::ITeachingJournalStorageOps* storage = nullptr; std::size_t max_entries = kMaxRetainedTeachingIdempotencyEntries;
    mutable std::mutex mtx;
    struct Node { std::string mk; uint64_t tok = 0ULL; TeachingIdempotencyRecord rec{}; };
    std::list<Node> fifo; std::unordered_map<std::string, std::list<Node>::iterator> by_key; std::unordered_map<uint64_t, std::list<Node>::iterator> by_tok;
    uint64_t boot_epoch = 0ULL, next_tok = 1ULL, next_seq = 1ULL; std::string prev_h = kTeachingIdempotencyGenesisHash64;
    bool ready = false, recovery_required = false, journal_corrupt = false;
    TeachingIdempotencyStats stats{}; TeachingIdempotencyRecoveryReport last_rep{};
    std::filesystem::path JournalPath() const { return store_dir / "idempotency_journal.jsonl"; }
    std::filesystem::path QuarantineDir() const { return store_dir / "quarantine"; }
    bool IsDurable() const noexcept { return !store_dir.empty(); }
    ISt AppendDurableLocked(IdemEv ev, const TeachingIdempotencyKey& key, std::string_view digest, const TeachingIdempotencyCachedResult& c, JSg stage, uint64_t& out_seq, std::string& det) {
        out_seq = 0ULL; if (!IsDurable()) { return ISt::OK; }
        if (next_seq > kMaxTeachingIdempotencyFrames) { recovery_required = true; det = "idem_journal_max_frames_reached"; return ISt::RECOVERY_REQUIRED; }
        std::string line, sha; if (!BuildSignedIdemFrameLine(next_seq, prev_h, ev, boot_epoch, key, digest, c, line, sha)) { det = "idem_frame_build_or_secret_blocked"; return ISt::SECRET_LEAK_BLOCKED; }
        std::string sdet; const auto jst = storage->AppendAndSync(stage, JournalPath(), line, &sdet);
        if (jst != JSt::OK) { recovery_required = true; det = sdet.empty() ? std::string(planning::ToString(jst)) : sdet; return ISt::IO_ERROR; }
        out_seq = next_seq++; prev_h = std::move(sha); return ISt::OK;
    }
    bool EvictOldestCommittedLocked(bool persist_evict, std::string* det) {
        for (auto it = fifo.begin(); it != fifo.end(); ++it) {
            if (it->rec.state != ESt::COMMITTED && it->rec.state != ESt::RECOVERED_COMMITTED) { continue; }
            if (persist_evict && IsDurable()) {
                TeachingIdempotencyCachedResult ec{}; ec.status = OpSt::OK; ec.execution_state = it->rec.cached.execution_state; ec.result_kind = Rk::NONE; ec.operation_id = it->rec.cached.operation_id; ec.detail = "IDEM_EVICTED";
                uint64_t eseq = 0ULL; std::string edet; if (AppendDurableLocked(IdemEv::IDEM_EVICTED, it->rec.key, it->rec.request_digest_sha256, ec, JSg::APPEND_INVALIDATED, eseq, edet) != ISt::OK) { if (det) { *det = edet; } return false; }
            }
            by_key.erase(it->mk); fifo.erase(it); if (stats.committed_count > 0u) { --stats.committed_count; } if (stats.total_entries > 0u) { --stats.total_entries; } ++stats.evicted_count; return true;
        } return false;
    }
};

TeachingIdempotencyStore::TeachingIdempotencyStore(std::filesystem::path store_dir, planning::ITeachingJournalStorageOps* storage_ops, std::size_t max_entries) : impl_(std::make_unique<Impl>()) {
    impl_->store_dir = std::move(store_dir); impl_->max_entries = std::clamp<std::size_t>(max_entries, 1u, kMaxRetainedTeachingIdempotencyEntries);
    if (impl_->IsDurable()) { impl_->storage = (storage_ops != nullptr) ? storage_ops : &planning::TeachingTransactionJournal::DefaultOsStorageOps(); impl_->ready = false; impl_->recovery_required = true; impl_->last_rep.status = ISt::NOT_RECOVERED; impl_->last_rep.recovery_required = true; }
    else { impl_->boot_epoch = 1ULL; impl_->ready = true; impl_->recovery_required = false; impl_->last_rep.status = ISt::OK; impl_->last_rep.recovery_required = false; impl_->last_rep.detail = "OK"; }
}
TeachingIdempotencyStore::~TeachingIdempotencyStore() noexcept = default;
bool TeachingIdempotencyStore::IsDurable() const noexcept { return impl_ && impl_->IsDurable(); }
bool TeachingIdempotencyStore::IsReadyForMutation() const noexcept { if (!impl_) { return false; } try { std::lock_guard<std::mutex> lk(impl_->mtx); return impl_->ready && !impl_->recovery_required && !impl_->journal_corrupt; } catch (...) { return false; } }
bool TeachingIdempotencyStore::IsRecoveryRequired() const noexcept { if (!impl_) { return true; } try { std::lock_guard<std::mutex> lk(impl_->mtx); return !impl_->ready || impl_->recovery_required || impl_->journal_corrupt; } catch (...) { return true; } }
bool TeachingIdempotencyStore::IsJournalCorrupt() const noexcept { if (!impl_) { return true; } try { std::lock_guard<std::mutex> lk(impl_->mtx); return impl_->journal_corrupt; } catch (...) { return true; } }

ISt TeachingIdempotencyStore::Recover(uint64_t current_boot_epoch, TeachingIdempotencyRecoveryReport& out_report, std::string* out_detail) noexcept {
    std::string* sd = SafeDet(out_detail, out_report); out_report = {}; out_report.auto_replay_authorized = false;
    try {
        if (!impl_) { out_report.status = ISt::INTERNAL_ERROR; out_report.recovery_required = true; detail::SetOutDetail(&out_report.detail, "store_uninitialized"); return Ret(sd, ISt::INTERNAL_ERROR, "store_uninitialized"); }
        std::lock_guard<std::mutex> lk(impl_->mtx);
        auto fail = [&](ISt st, std::string_view m, bool corrupt) noexcept {
            out_report.status = st; out_report.recovery_required = true; out_report.journal_corrupt = corrupt; out_report.auto_replay_authorized = false; detail::SetOutDetail(&out_report.detail, m);
            impl_->ready = false; impl_->recovery_required = true; impl_->journal_corrupt = impl_->journal_corrupt || corrupt; try { impl_->last_rep = out_report; } catch (...) {} return Ret(sd, st, m);
        };
        if (current_boot_epoch == 0ULL) { return fail(ISt::INVALID_ARGUMENT, "invalid_boot_epoch", false); }
        if (!impl_->IsDurable()) {
            std::size_t inc = 0u, com = 0u;
            for (auto& n : impl_->fifo) {
                n.rec.cached.auto_replay_authorized = false;
                if (n.rec.state == ESt::IN_PROGRESS) { n.rec.state = ESt::RECOVERED_INCOMPLETE; impl_->by_tok.erase(n.tok); n.tok = 0ULL; if (impl_->stats.in_progress_count > 0u) { --impl_->stats.in_progress_count; } ++impl_->stats.incomplete_count; ++inc; }
                else if (n.rec.state == ESt::COMMITTED) { n.rec.state = ESt::RECOVERED_COMMITTED; ++com; } else if (n.rec.state == ESt::RECOVERED_COMMITTED) { ++com; } else { ++inc; }
            }
            impl_->boot_epoch = current_boot_epoch; impl_->ready = true; impl_->recovery_required = (inc > 0u); impl_->journal_corrupt = false;
            out_report = {inc ? ISt::RECOVERY_REQUIRED : ISt::OK, inc > 0u, false, false, false, 0ULL, {}, 0u, com, inc, impl_->stats.conflict_count, inc ? "in_memory_incomplete_entries_quarantined" : "OK"};
            impl_->last_rep = out_report; return Ret(sd, out_report.status, out_report.detail);
        }
        const auto jpath = impl_->JournalPath(), qdir = impl_->QuarantineDir();
        if (!planning::detail::IsPathSafeNonSymlink(impl_->store_dir, true, true) || !planning::detail::IsPathSafeNonSymlink(jpath, false, true) || !planning::detail::IsPathSafeNonSymlink(qdir, true, true)) { return fail(ISt::CORRUPT_JOURNAL, "idem_layout_symlink_or_type_error", true); }
        std::string raw_j, idet; const auto rst = impl_->storage->ReadRegularFile(jpath, kMaxTeachingIdempotencyFileBytes, raw_j, &idet);
        if (rst != JSt::OK && rst != JSt::NOT_FOUND) { const bool cor = (rst == JSt::CORRUPT_JOURNAL); return fail(cor ? ISt::CORRUPT_JOURNAL : ISt::IO_ERROR, idet.empty() ? "read_idem_journal_failed" : idet, cor); }
        if (raw_j.size() >= 3u && static_cast<unsigned char>(raw_j[0]) == 0xEFu && static_cast<unsigned char>(raw_j[1]) == 0xBBu && static_cast<unsigned char>(raw_j[2]) == 0xBFu) { return fail(ISt::CORRUPT_JOURNAL, "idem_journal_utf8_bom_forbidden", true); }
        if (raw_j.find('\0') != std::string::npos) { return fail(ISt::CORRUPT_JOURNAL, "idem_journal_nul_forbidden", true); }
        std::vector<std::tuple<std::size_t, std::size_t, bool>> lines;
        for (std::size_t p = 0u; p < raw_j.size();) { const std::size_t nl = raw_j.find('\n', p); if (nl == std::string::npos) { lines.emplace_back(p, raw_j.size() - p, false); break; } lines.emplace_back(p, nl - p, true); p = nl + 1u; }
        if (lines.size() > kMaxTeachingIdempotencyFrames) { return fail(ISt::CORRUPT_JOURNAL, "idem_journal_exceeds_max_frames", true); }
        std::map<std::string, KRec> kmap; uint64_t seq = 1ULL; std::string prev_h = kTeachingIdempotencyGenesisHash64; std::size_t pfx_end = 0u; bool torn = false;
        for (const auto& [off, len, has_nl] : lines) {
            if (!has_nl) { torn = true; break; }
            std::string_view sv(raw_j.data() + off, len); if (!sv.empty() && sv.back() == '\r') { sv.remove_suffix(1u); }
            ParsedIdemFrame f{}; std::string ferr; if (const auto pst = ParseIdemFrameLineStrict(sv, seq, prev_h, f, ferr); pst != ISt::OK) { return fail(pst, ferr, true); }
            if (f.ev == IdemEv::RECOVERY_QUARANTINE) { for (auto& kv : kmap) { if (kv.second.ph == KPh::OPEN) { kv.second.ph = KPh::QUARANTINED; kv.second.rec.state = ESt::RECOVERED_INCOMPLETE; kv.second.order_seq = f.seq; } } }
            else {
                const std::string mk = EncodeMapKey(f.key); auto it = kmap.find(mk);
                if (f.ev == IdemEv::IDEM_BEGIN) { if (it != kmap.end() && it->second.ph != KPh::ABORTED) { return fail(ISt::CORRUPT_JOURNAL, "duplicate_active_idem_begin", true); } kmap[mk] = KRec{KPh::OPEN, f.seq, TeachingIdempotencyRecord{f.key, f.digest, ESt::IN_PROGRESS, f.boot, f.seq, 0ULL, f.cached}}; }
                else if (f.ev == IdemEv::IDEM_COMMITTED) { if (it == kmap.end() || it->second.ph != KPh::OPEN || it->second.rec.request_digest_sha256 != f.digest) { return fail(ISt::CORRUPT_JOURNAL, "illegal_idem_committed_transition", true); } it->second.ph = KPh::COMMITTED; it->second.order_seq = f.seq; it->second.rec.state = ESt::RECOVERED_COMMITTED; it->second.rec.commit_seq = f.seq; it->second.rec.cached = f.cached; it->second.rec.cached.auto_replay_authorized = false; }
                else if (f.ev == IdemEv::IDEM_ABORTED) { if (it == kmap.end() || it->second.ph != KPh::OPEN || it->second.rec.request_digest_sha256 != f.digest) { return fail(ISt::CORRUPT_JOURNAL, "illegal_idem_aborted_transition", true); } it->second.ph = KPh::ABORTED; it->second.order_seq = f.seq; }
                else if (f.ev == IdemEv::IDEM_EVICTED) { if (it == kmap.end() || it->second.ph != KPh::COMMITTED || it->second.rec.request_digest_sha256 != f.digest) { return fail(ISt::CORRUPT_JOURNAL, "illegal_idem_evicted_transition", true); } it->second.ph = KPh::ABORTED; it->second.order_seq = f.seq; }
                else if (f.ev == IdemEv::IDEM_CONFLICT) { if (it == kmap.end() || it->second.ph == KPh::ABORTED || it->second.rec.request_digest_sha256 == f.digest) { return fail(ISt::CORRUPT_JOURNAL, "illegal_idem_conflict_frame", true); } ++out_report.conflict_audit_count; }
            }
            pfx_end = off + len + 1u; prev_h = f.frame_sha; ++seq; ++out_report.valid_frames_count;
        }
        bool new_inc = false; std::vector<std::pair<uint64_t, std::pair<std::string, TeachingIdempotencyRecord>>> loaded;
        for (auto& kv : kmap) {
            if (kv.second.ph == KPh::ABORTED) { continue; }
            if (kv.second.ph == KPh::OPEN) { kv.second.ph = KPh::QUARANTINED; kv.second.rec.state = ESt::RECOVERED_INCOMPLETE; new_inc = true; }
            kv.second.rec.cached.auto_replay_authorized = false; if (kv.second.ph == KPh::COMMITTED) { ++out_report.recovered_committed_count; } else { ++out_report.recovered_incomplete_count; }
            loaded.emplace_back(kv.second.order_seq, std::make_pair(kv.first, std::move(kv.second.rec)));
        }
        std::sort(loaded.begin(), loaded.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
        if (torn || new_inc) {
            if (seq > kMaxTeachingIdempotencyFrames) { return fail(ISt::CORRUPT_JOURNAL, "idem_max_frames_during_recovery", true); }
            TeachingIdempotencyCachedResult qc{}; qc.status = OpSt::RECOVERY_REQUIRED; qc.execution_state = OpS::RECOVERY_REQUIRED; qc.result_kind = Rk::ERROR; qc.fault_code = torn ? "TORN_TAIL_QUARANTINED" : "INCOMPLETE_BEGIN_QUARANTINED"; qc.detail = qc.fault_code;
            std::string ql, qh; if (!BuildSignedIdemFrameLine(seq, prev_h, IdemEv::RECOVERY_QUARANTINE, current_boot_epoch, {}, {}, qc, ql, qh)) { return fail(ISt::INTERNAL_ERROR, "build_idem_recovery_frame_failed", false); }
            if (torn) {
                const std::string qn = "corrupt_idem_tail_seq" + std::to_string(seq - 1ULL) + "_" + planning::ComputeSha256Hex(raw_j.data(), raw_j.size()).substr(0u, 8u) + ".jsonl";
                if (impl_->storage->WriteAtomicAndSync(JSg::QUARANTINE_MOVE, qdir / qn, raw_j, &idet) != JSt::OK) { return fail(ISt::IO_ERROR, idet.empty() ? "preserve_torn_idem_failed" : idet, false); }
                std::string reb = raw_j.substr(0u, pfx_end); reb += ql;
                if (impl_->storage->WriteAtomicAndSync(JSg::RECOVERY_ROTATE, jpath, reb, &idet) != JSt::OK) { return fail(ISt::IO_ERROR, idet.empty() ? "rotate_idem_journal_failed" : idet, false); }
            } else if (impl_->storage->AppendAndSync(JSg::RECOVERY_ROTATE, jpath, ql, &idet) != JSt::OK) { return fail(ISt::IO_ERROR, idet.empty() ? "append_idem_recovery_failed" : idet, false); }
            prev_h = qh; ++seq; ++out_report.valid_frames_count;
        }
        impl_->boot_epoch = current_boot_epoch; impl_->next_seq = seq; impl_->prev_h = prev_h;
        impl_->fifo.clear(); impl_->by_key.clear(); impl_->by_tok.clear(); impl_->stats = {}; impl_->stats.conflict_count = out_report.conflict_audit_count;
        const bool need_rec = torn || out_report.recovered_incomplete_count > 0u;
        for (auto& item : loaded) {
            if (impl_->fifo.size() >= impl_->max_entries) {
                std::string edet; if (!impl_->EvictOldestCommittedLocked(!need_rec, &edet)) { if (!need_rec && impl_->recovery_required) { return fail(ISt::IO_ERROR, edet.empty() ? "evict_on_recovery_failed" : edet, false); } if (item.second.second.state == ESt::RECOVERED_COMMITTED) { continue; } }
                else if (!need_rec) { ++out_report.valid_frames_count; }
            }
            const bool is_inc = (item.second.second.state == ESt::RECOVERED_INCOMPLETE); impl_->fifo.push_back(Impl::Node{item.second.first, 0ULL, std::move(item.second.second)}); auto it = std::prev(impl_->fifo.end()); impl_->by_key[it->mk] = it;
            ++impl_->stats.total_entries; if (is_inc) { ++impl_->stats.incomplete_count; } else { ++impl_->stats.committed_count; }
        }
        impl_->ready = true; impl_->journal_corrupt = false; impl_->recovery_required = need_rec;
        out_report.had_torn_tail = torn; out_report.last_valid_seq = impl_->next_seq - 1ULL; out_report.last_valid_frame_sha256 = impl_->prev_h; out_report.recovery_required = need_rec; out_report.journal_corrupt = false;
        out_report.status = need_rec ? ISt::RECOVERY_REQUIRED : ISt::OK; out_report.detail = need_rec ? "idem_recovery_quarantined_incomplete_or_torn_state" : "OK"; impl_->last_rep = out_report; return Ret(sd, out_report.status, out_report.detail);
    } catch (...) { out_report.status = ISt::INTERNAL_ERROR; out_report.recovery_required = true; out_report.auto_replay_authorized = false; detail::SetOutDetail(&out_report.detail, "idem_recovery_exception"); if (impl_) { try { std::lock_guard<std::mutex> lk(impl_->mtx); impl_->ready = false; impl_->recovery_required = true; impl_->last_rep = out_report; } catch (...) {} } return Ret(sd, ISt::INTERNAL_ERROR, "idem_recovery_exception"); }
}

ISt TeachingIdempotencyStore::Reserve(const TeachingIdempotencyKey& key, std::string_view request_digest_sha256, std::string_view optional_operation_id, TeachingIdempotencyRecord& out_existing, uint64_t& out_token, std::string* out_detail) noexcept {
    std::string* sd = SafeDet(out_detail, out_existing);
    try {
        const TeachingIdempotencyKey k_copy = key; const std::string dig_copy(request_digest_sha256), op_copy(optional_operation_id); out_existing = {}; out_token = 0ULL;
        if (!impl_) { return Ret(sd, ISt::INTERNAL_ERROR, "store_uninitialized"); }
        if (!IsValidIdemKey(k_copy) || !planning::IsValidTeachingSha256Hex64(dig_copy) || !IsSafeOptId(op_copy) || ContainsForbiddenSecret(op_copy)) { return Ret(sd, ISt::INVALID_ARGUMENT, "invalid_idempotency_key_or_digest"); }
        const std::string mk = EncodeMapKey(k_copy); std::lock_guard<std::mutex> lk(impl_->mtx);
        if (!impl_->ready) { return Ret(sd, ISt::NOT_RECOVERED, "idempotency_store_not_recovered"); }
        if (impl_->journal_corrupt) { return Ret(sd, ISt::CORRUPT_JOURNAL, "idempotency_journal_corrupt"); }
        if (auto it = impl_->by_key.find(mk); it != impl_->by_key.end()) {
            const auto& rec = it->second->rec; out_existing = rec;
            if (rec.request_digest_sha256 != dig_copy) {
                ++impl_->stats.conflict_count;
                if (!impl_->recovery_required && impl_->IsDurable()) { TeachingIdempotencyCachedResult cc{}; cc.status = OpSt::IDEMPOTENCY_CONFLICT; cc.execution_state = rec.cached.execution_state; cc.result_kind = Rk::REJECTED; cc.operation_id = rec.cached.operation_id; cc.fault_code = "IDEMPOTENCY_CONFLICT"; cc.detail = "IDEMPOTENCY_CONFLICT"; uint64_t cseq = 0ULL; std::string cdet; (void)impl_->AppendDurableLocked(IdemEv::IDEM_CONFLICT, k_copy, dig_copy, cc, JSg::APPEND_AUDIT, cseq, cdet); }
                return Ret(sd, ISt::CONFLICT, "IDEMPOTENCY_CONFLICT");
            }
            if (rec.state == ESt::RECOVERED_INCOMPLETE || impl_->recovery_required) { return Ret(sd, ISt::RECOVERY_REQUIRED, "idempotency_recovery_required"); }
            if (rec.state == ESt::IN_PROGRESS) { ++impl_->stats.in_progress_hit_count; return Ret(sd, ISt::IN_PROGRESS, "IDEMPOTENCY_IN_PROGRESS"); }
            ++impl_->stats.replay_hit_count; return Ret(sd, ISt::REPLAY_COMMITTED, "IDEMPOTENCY_REPLAY");
        }
        if (impl_->recovery_required) { return Ret(sd, ISt::RECOVERY_REQUIRED, "idempotency_store_recovery_required"); }
        if (impl_->fifo.size() >= impl_->max_entries) { std::string edet; if (!impl_->EvictOldestCommittedLocked(true, &edet)) { return Ret(sd, impl_->recovery_required ? ISt::IO_ERROR : ISt::CAPACITY_EXCEEDED, edet.empty() ? "idempotency_active_capacity_exceeded" : edet); } }
        TeachingIdempotencyCachedResult bc{}; bc.status = OpSt::ACCEPTED; bc.execution_state = OpS::CREATED; bc.result_kind = Rk::NONE; bc.operation_id = op_copy; bc.daemon_boot_epoch = impl_->boot_epoch; bc.detail = "IDEM_BEGIN";
        uint64_t bseq = 0ULL; std::string ddet; if (const auto ast = impl_->AppendDurableLocked(IdemEv::IDEM_BEGIN, k_copy, dig_copy, bc, JSg::APPEND_BEGIN, bseq, ddet); ast != ISt::OK) { return Ret(sd, ast, ddet); }
        const uint64_t tok = impl_->next_tok++; impl_->fifo.push_back(Impl::Node{mk, tok, TeachingIdempotencyRecord{k_copy, dig_copy, ESt::IN_PROGRESS, impl_->boot_epoch, bseq, 0ULL, std::move(bc)}});
        auto nit = std::prev(impl_->fifo.end());
        try { impl_->by_key.emplace(mk, nit); impl_->by_tok.emplace(tok, nit); } catch (...) { impl_->by_key.erase(mk); impl_->by_tok.erase(tok); impl_->fifo.erase(nit); impl_->recovery_required = impl_->IsDurable(); throw; }
        ++impl_->stats.total_entries; ++impl_->stats.in_progress_count; ++impl_->stats.acquired_count; out_token = tok; return Ret(sd, ISt::ACQUIRED, "ACQUIRED");
    } catch (...) { out_existing = {}; out_token = 0ULL; return Ret(sd, ISt::INTERNAL_ERROR, "idem_reserve_exception"); }
}
ISt TeachingIdempotencyStore::Complete(uint64_t token, const TeachingIdempotencyCachedResult& result, std::string* out_detail) noexcept {
    try {
        if (!impl_ || token == 0ULL) { return Ret(out_detail, ISt::INVALID_ARGUMENT, "invalid_idempotency_token"); }
        TeachingIdempotencyCachedResult clean = result; const char* verr = nullptr; const bool valid = ValidateCachedResult(clean, verr);
        std::lock_guard<std::mutex> lk(impl_->mtx); auto tit = impl_->by_tok.find(token); if (tit == impl_->by_tok.end()) { return Ret(out_detail, ISt::INVALID_ARGUMENT, "unknown_or_completed_idempotency_token"); }
        auto nit = tit->second; auto& rec = nit->rec; impl_->by_tok.erase(tit); nit->tok = 0ULL; if (impl_->stats.in_progress_count > 0u) { --impl_->stats.in_progress_count; }
        if (!valid) { rec.state = ESt::RECOVERED_INCOMPLETE; ++impl_->stats.incomplete_count; impl_->recovery_required = true; return Ret(out_detail, CachedHasSecret(clean) ? ISt::SECRET_LEAK_BLOCKED : ISt::INVALID_ARGUMENT, verr); }
        clean.auto_replay_authorized = false; if (clean.daemon_boot_epoch == 0ULL) { clean.daemon_boot_epoch = impl_->boot_epoch; }
        uint64_t cseq = 0ULL; std::string ddet;
        if (const auto ast = impl_->AppendDurableLocked(IdemEv::IDEM_COMMITTED, rec.key, rec.request_digest_sha256, clean, JSg::APPEND_COMMITTED_MARKER, cseq, ddet); ast != ISt::OK) { rec.state = ESt::RECOVERED_INCOMPLETE; ++impl_->stats.incomplete_count; impl_->recovery_required = true; return Ret(out_detail, ast, ddet); }
        rec.state = ESt::COMMITTED; rec.commit_seq = cseq; rec.cached = std::move(clean); ++impl_->stats.committed_count; return Ret(out_detail, ISt::OK, "OK");
    } catch (...) { return Ret(out_detail, ISt::INTERNAL_ERROR, "idem_complete_exception"); }
}
void TeachingIdempotencyStore::AbortWithoutSideEffect(uint64_t token) noexcept {
    if (!impl_ || token == 0ULL) { return; }
    try {
        std::lock_guard<std::mutex> lk(impl_->mtx); auto tit = impl_->by_tok.find(token); if (tit == impl_->by_tok.end()) { return; }
        auto nit = tit->second; impl_->by_tok.erase(tit); nit->tok = 0ULL; if (impl_->stats.in_progress_count > 0u) { --impl_->stats.in_progress_count; }
        TeachingIdempotencyCachedResult ac{}; ac.status = OpSt::INVALID_OPERATION_STATE; ac.execution_state = OpS::CREATED; ac.result_kind = Rk::NONE; ac.detail = "IDEM_ABORTED"; uint64_t aseq = 0ULL; std::string ddet;
        if (impl_->AppendDurableLocked(IdemEv::IDEM_ABORTED, nit->rec.key, nit->rec.request_digest_sha256, ac, JSg::APPEND_INVALIDATED, aseq, ddet) != ISt::OK) { nit->rec.state = ESt::RECOVERED_INCOMPLETE; ++impl_->stats.incomplete_count; impl_->recovery_required = true; return; }
        impl_->by_key.erase(nit->mk); impl_->fifo.erase(nit); if (impl_->stats.total_entries > 0u) { --impl_->stats.total_entries; } ++impl_->stats.aborted_count;
    } catch (...) {}
}
ISt TeachingIdempotencyStore::Lookup(const TeachingIdempotencyKey& key, TeachingIdempotencyRecord& out_record) const noexcept {
    try { const bool ok = (impl_ != nullptr && IsValidIdemKey(key)); const std::string mk = ok ? EncodeMapKey(key) : std::string{}; out_record = {}; if (!ok) { return ISt::INVALID_ARGUMENT; }
          std::lock_guard<std::mutex> lk(impl_->mtx); const auto it = impl_->by_key.find(mk); if (it == impl_->by_key.end()) { return ISt::NOT_FOUND; } out_record = it->second->rec; return ISt::OK;
    } catch (...) { out_record = {}; return ISt::INTERNAL_ERROR; }
}
TeachingIdempotencyStats TeachingIdempotencyStore::GetStats() const noexcept { if (!impl_) { return {}; } try { std::lock_guard<std::mutex> lk(impl_->mtx); return impl_->stats; } catch (...) { return {}; } }
TeachingIdempotencyRecoveryReport TeachingIdempotencyStore::LastRecoveryReport() const { if (!impl_) { return {}; } std::lock_guard<std::mutex> lk(impl_->mtx); return impl_->last_rep; }
std::vector<TeachingIdempotencyRecord> TeachingIdempotencyStore::ListRecords() const { std::vector<TeachingIdempotencyRecord> out; if (!impl_) { return out; } std::lock_guard<std::mutex> lk(impl_->mtx); out.reserve(impl_->fifo.size()); for (const auto& n : impl_->fifo) { out.push_back(n.rec); } return out; }

namespace detail {
TeachingIdempotencyKey MakeIdemKey(const TeachingOperationCaller& c, Act a, std::string_view ik) { return {c.principal, c.client_id, c.session_id, a, std::string(ik)}; }
OpSt MapIdemErrStatus(ISt ist) noexcept { return ist == ISt::CONFLICT ? OpSt::IDEMPOTENCY_CONFLICT : (ist == ISt::IN_PROGRESS ? OpSt::ACCEPTED : (ist == ISt::CAPACITY_EXCEEDED ? OpSt::CAPACITY_EXCEEDED : (ist == ISt::INVALID_ARGUMENT ? OpSt::INVALID_ARGUMENT : (ist == ISt::INTERNAL_ERROR ? OpSt::INTERNAL_ERROR : OpSt::RECOVERY_REQUIRED)))); }
bool LiveAllowsHmiReplay(const planning::TeachingApprovalLiveSnapshot& live, OpSt& out_st, std::string& out_det) noexcept {
    if (live.estop_active || live.safety_fault_active || live.live_arc_active) { SetOutDetail(&out_det, "safety_interlock_blocked_idempotent_replay"); out_st = OpSt::SAFETY_INTERLOCK_BLOCKED; return false; }
    if (!live.hmi_session_authenticated || !IsMachineHmiPrincipal(live.principal_kind) || live.operation_mode != jobs::OperationMode::MANUAL_T1 || !live.has_verified_role || live.user_role != ipc::AuthRole::EXPERT || live.role_auth_source != ipc::RoleAuthSource::CONFIGURED || !live.strict_mastership_policy || !live.mastership_active || live.mastership_remaining_ttl_ms == 0ULL || live.mastership_remaining_ttl_ms > planning::kMaxMastershipLeaseTtlMs || live.mastership_epoch == 0ULL || live.daemon_boot_epoch == 0ULL || live.mastership_owner_client_id != live.authenticated_client_id) { SetOutDetail(&out_det, "authority_revoked_idempotent_replay_denied"); out_st = OpSt::AUTHORITY_DENIED; return false; }
    return true;
}
bool ComputeCreateRequestDigest(const TeachingOperationCreateRequest& req, std::string& out_hex) noexcept {
    out_hex.clear(); try { if (!req.world || !req.catalog) { return false; } DigestBuf d; d.Tag("CF08B:CREATE:v1"); d.Str(req.world->world_id); d.U64(req.world->revision); d.Str(req.world->world_sha256); d.Str(req.catalog->catalog_id); d.U64(req.catalog->revision); d.Str(req.catalog->catalog_sha256); d.Str(req.raw_semantic_flow_json); out_hex = d.FinalHex(); return planning::IsValidTeachingSha256Hex64(out_hex); } catch (...) { out_hex.clear(); return false; }
}
bool ComputeValidateRequestDigest(const TeachingOperationValidateRequest& req, std::string& out_hex) noexcept {
    out_hex.clear(); try { if (!req.context) { return false; } DigestBuf d; d.Tag("CF08B:VALIDATE:v1"); d.Str(req.operation_id); d.Str(req.program_id); d.Str(req.module_name); if (!HashContextBusinessImmutable(d, *req.context)) { return false; } out_hex = d.FinalHex(); return planning::IsValidTeachingSha256Hex64(out_hex); } catch (...) { out_hex.clear(); return false; }
}
bool ComputePreviewRequestDigest(const TeachingOperationPreviewRequest& req, std::string& out_hex) noexcept {
    out_hex.clear();
    try {
        if (!req.context) { return false; } DigestBuf d; d.Tag("CF08B:PREVIEW:v1"); d.Str(req.operation_id); if (!HashContextBusinessImmutable(d, *req.context)) { return false; }
        d.Bool(req.has_calibration); d.Bool(req.has_expected_pins); d.Bool(req.allow_repairable); d.U64(req.poll_after_ms);
        if (req.has_calibration) { const auto& c = req.calibration; d.Str(c.tcp_id); d.Str(c.tcp_frame_id); d.U64(c.tcp_revision); d.Arr(c.tcp_xyz_mm); d.Arr(c.tcp_rpy_rad); d.Str(c.base_frame_id); d.U64(c.base_frame_revision); d.Arr(c.nominal_T_world_base); d.Str(c.workpiece_frame_id); d.U64(c.workpiece_frame_revision); d.Arr(c.nominal_T_base_workpiece); d.Str(c.sensor_calibration_id); d.U64(c.sensor_calib_revision); d.U64(c.sensor_transforms.size()); for (const auto& s : c.sensor_transforms) { d.Str(s.sensor_id); d.Str(s.mount_frame); d.Arr(s.T_mount_sensor); } }
        if (req.has_expected_pins) { d.Pins(req.expected_pins); }
        d.Bool(req.optional_payload != nullptr); if (req.optional_payload) { d.Dbl(req.optional_payload->mass_kg); d.Arr(req.optional_payload->cog_xyz_mm); d.Arr(req.optional_payload->principal_inertia_kgm2); d.Bool(req.optional_payload->load_verified); }
        d.Bool(req.optional_rated_envelope != nullptr); if (req.optional_rated_envelope) { const auto& r = *req.optional_rated_envelope; d.Dbl(r.rated_mass_kg); d.Dbl(r.max_radial_moment_nm); d.Dbl(r.max_axial_moment_nm); d.Dbl(r.max_static_moment_nm); d.Dbl(r.max_flange_inertia_kgm2); d.Dbl(r.min_derating_scale); }
        out_hex = d.FinalHex(); return planning::IsValidTeachingSha256Hex64(out_hex);
    } catch (...) { out_hex.clear(); return false; }
}
bool ComputeBeginApprovalRequestDigest(const TeachingOperationBeginApprovalRequest& req, std::string& out_hex) noexcept {
    out_hex.clear(); try { DigestBuf d; d.Tag("CF08B:BEGIN_APPROVAL:v1"); d.Str(req.operation_id); d.Str(req.template_id); d.Str(req.expected_preview_hash); d.U64(req.expected_draft_revision); d.U64(req.requested_ttl_ns); d.Bool(req.has_client_supplied_approval_identity); d.Bool(req.legacy_two_bool_freeze_attempted); d.TplRec(req.template_record); out_hex = d.FinalHex(); return planning::IsValidTeachingSha256Hex64(out_hex); } catch (...) { out_hex.clear(); return false; }
}
bool ComputeCommitApprovalRequestDigest(const TeachingOperationCaller& caller, const TeachingOperationCommitApprovalRequest& req, std::string& out_hex) noexcept {
    out_hex.clear(); try { DigestBuf cb; cb.b.reserve(req.approval_id.size() + req.operation_id.size() + caller.session_id.size() + req.one_time_challenge.size() + 96u); SecretWiper sw{cb.b}; cb.Tag("CF08B:CHALLENGE:v1"); cb.Str(req.approval_id); cb.Str(req.operation_id); cb.Str(caller.session_id); cb.Str(req.one_time_challenge); const std::string chash = cb.FinalHex(); DigestBuf d; d.Tag("CF08B:COMMIT_APPROVAL:v1"); d.Str(req.operation_id); d.Str(req.approval_id); d.Str(req.preview_hash); d.U64(req.expected_draft_revision); d.Bool(req.has_client_supplied_approval_identity); d.Bool(req.legacy_two_bool_freeze_attempted); d.TplRec(req.template_record); d.Str(chash); out_hex = d.FinalHex(); return planning::IsValidTeachingSha256Hex64(out_hex); } catch (...) { out_hex.clear(); return false; }
}
bool ComputeRejectApprovalRequestDigest(const TeachingOperationRejectApprovalRequest& req, std::string& out_hex) noexcept {
    out_hex.clear(); try { DigestBuf d; d.Tag("CF08B:REJECT_APPROVAL:v1"); d.Str(req.operation_id); d.Str(req.approval_id); d.Str(req.reason_code); out_hex = d.FinalHex(); return planning::IsValidTeachingSha256Hex64(out_hex); } catch (...) { out_hex.clear(); return false; }
}
bool ComputeStartSimRequestDigest(const TeachingOperationStartRequest& req, std::string& out_hex) noexcept {
    out_hex.clear(); try { DigestBuf d; d.Tag("CF08B:START_SIMULATION:v1"); d.Str(req.operation_id); d.Str(req.approval_id); d.Str(req.expected_preview_hash); out_hex = d.FinalHex(); return planning::IsValidTeachingSha256Hex64(out_hex); } catch (...) { out_hex.clear(); return false; }
}
bool ComputeCancelRequestDigest(const TeachingOperationCancelRequest& req, std::string& out_hex) noexcept {
    out_hex.clear(); try { DigestBuf d; d.Tag("CF08B:CANCEL:v1"); d.Str(req.operation_id); d.Str(req.reason_code); out_hex = d.FinalHex(); return planning::IsValidTeachingSha256Hex64(out_hex); } catch (...) { out_hex.clear(); return false; }
}
TeachingIdempotencyCachedResult BuildCachedFromView(OpSt st, const TeachingOperationStateView& v, uint64_t boot_epoch, uint32_t poll_ms, std::string_view det) {
    TeachingIdempotencyCachedResult c{}; c.status = st; c.execution_state = v.execution_state; c.result_kind = v.result; c.operation_id = v.operation_id; c.world_id = v.world_id; c.catalog_id = v.catalog_id;
    c.draft_sha256 = v.draft_sha256; c.preview_hash = v.preview_hash; c.approval_id = v.approval_id; c.audit_receipt_id = v.audit_receipt_id; c.fault_code = (IsSafeOptId(v.fault_code) && !ContainsForbiddenSecret(v.fault_code)) ? v.fault_code : std::string{};
    c.detail = IsSafeDetailStr(det) ? std::string(det) : std::string(ToString(st)); c.world_revision = v.world_revision; c.catalog_revision = v.catalog_revision; c.draft_revision = v.draft_revision;
    c.authority_epoch = v.authority_epoch; c.daemon_boot_epoch = boot_epoch; c.poll_after_ms = std::min<uint32_t>(poll_ms, 60000u); c.cancel_acknowledged = v.cancel_acknowledged; c.terminal = v.terminal;
    c.auto_replay_authorized = false; c.restricted_ir_valid = v.restricted_ir_valid; c.semantic_node_count = v.semantic_node_count; c.seam_group_count = v.seam_group_count; return c;
}
void ResolveCommittedIdemReplay(Act act, const TeachingIdempotencyRecord& ex, bool has_live_op, const TeachingOperationStateView& live_v, bool mgr_rec, std::string_view req_id, std::string_view ik,
                                const planning::TeachingApprovalLiveSnapshot* live, planning::TeachingApprovalTransactionManager* approval_mgr, TeachingOperationStateView* out_sv,
                                planning::TeachingApprovalTransaction* out_tx, TeachingOperationPreviewAccepted* out_acc, TeachingOperationCancelResult* out_can, OpSt& out_r, std::string& det) {
    const bool post_r = (ex.state == ESt::RECOVERED_COMMITTED); TeachingOperationStateView rv{}; if (has_live_op) { rv = live_v; } else { FillViewFromCachedLocal(ex.cached, req_id, ik, post_r, rv); }
    if (act == Act::CANCEL) { if (out_can) { *out_can = {rv.operation_id, rv.execution_state, true, IsTerminalTeachingOperationState(rv.execution_state)}; } out_r = (out_can && out_can->terminal) ? OpSt::OK : OpSt::ACCEPTED; det = post_r ? "IDEMPOTENCY_RECONCILED_POST_RESTART" : "IDEMPOTENCY_REPLAY"; return; }
    if (mgr_rec || (has_live_op && rv.execution_state == OpS::RECOVERY_REQUIRED)) { if (out_sv && has_live_op) { *out_sv = rv; } out_r = OpSt::RECOVERY_REQUIRED; det = "manager_recovery_required"; return; }
    if (live != nullptr && !LiveAllowsHmiReplay(*live, out_r, det)) { return; }
    if (act == Act::COMMIT_APPROVAL && post_r) { if (out_tx) { FillReconciledTxLocal(ex, planning::TeachingApprovalState::INVALIDATED, InvR::DAEMON_RESTART, *out_tx); } if (out_sv) { FillViewFromCachedLocal(ex.cached, req_id, ik, true, *out_sv); } out_r = OpSt::OK; det = "IDEMPOTENCY_RECONCILED_POST_RESTART"; return; }
    if (live != nullptr && act != Act::REJECT_APPROVAL && !CheckHmiEpochLocal(ex, *live)) { if (out_sv) { *out_sv = rv; } out_r = OpSt::AUTHORITY_DENIED; det = (act == Act::START_SIMULATION) ? "authority_revoked_or_restarted_no_auto_replay" : "authority_revoked_or_restarted_no_reissue"; return; }
    const bool drift_ok = (ex.cached.status == OpSt::WORLD_OR_CATALOG_DRIFT && rv.execution_state == OpS::INVALIDATED && (act == Act::VALIDATE || act == Act::PREVIEW));
    if (has_live_op && act != Act::CREATE && act != Act::REJECT_APPROVAL && !drift_ok && (rv.execution_state == OpS::INVALIDATED || rv.execution_state == OpS::CANCELLED || rv.execution_state == OpS::EXPIRED)) { if (out_sv) { *out_sv = rv; } out_r = (rv.execution_state == OpS::INVALIDATED) ? OpSt::SAFETY_INTERLOCK_BLOCKED : OpSt::INVALID_OPERATION_STATE; det = "idempotency_replay_operation_preempted"; return; }
    const std::string& aid = rv.approval_id.empty() ? ex.cached.approval_id : rv.approval_id;
    planning::TeachingApprovalTransaction ltx{}; const bool have_ltx = (approval_mgr != nullptr && !aid.empty() && approval_mgr->GetTransaction(aid, ltx) == planning::TeachingApprovalStatus::OK);
    if (!post_r && (act == Act::BEGIN_APPROVAL || act == Act::COMMIT_APPROVAL || act == Act::START_SIMULATION) && have_ltx && (ltx.state == planning::TeachingApprovalState::INVALIDATED || ltx.state == planning::TeachingApprovalState::EXPIRED)) {
        const bool inv = (ltx.state == planning::TeachingApprovalState::INVALIDATED); rv.execution_state = inv ? OpS::INVALIDATED : OpS::EXPIRED; rv.preview_hash.clear(); rv.terminal = true;
        if (out_sv) { *out_sv = rv; } out_r = inv ? OpSt::SAFETY_INTERLOCK_BLOCKED : OpSt::INVALID_OPERATION_STATE; det = inv ? "idempotency_replay_approval_invalidated" : "idempotency_replay_approval_expired"; return;
    }
    if (!has_live_op && !post_r && act != Act::CREATE && act != Act::REJECT_APPROVAL && !drift_ok && IsActiveTeachingOperationState(ex.cached.execution_state)) {
        rv.execution_state = OpS::INVALIDATED; rv.preview_hash.clear(); rv.terminal = true; if (out_sv) { *out_sv = rv; } if (out_acc) { *out_acc = {rv.operation_id, rv.draft_sha256, OpS::INVALIDATED, false, ex.cached.poll_after_ms}; }
        out_r = OpSt::INVALID_OPERATION_STATE; det = "idempotency_replay_evicted_terminal_operation"; return;
    }
    if (out_tx != nullptr) {
        const auto fb = (act == Act::REJECT_APPROVAL) ? planning::TeachingApprovalState::REJECTED : ((act == Act::COMMIT_APPROVAL) ? planning::TeachingApprovalState::APPROVED : planning::TeachingApprovalState::REVIEW_OPEN);
        if (have_ltx) { *out_tx = ltx; } else { FillReconciledTxLocal(ex, fb, InvR::NONE, *out_tx); }
        if (out_sv) { *out_sv = std::move(rv); } out_r = OpSt::OK; det = (act == Act::BEGIN_APPROVAL) ? "IDEMPOTENCY_REPLAY_NO_SECRET_CHALLENGE" : (post_r ? "IDEMPOTENCY_RECONCILED_POST_RESTART" : "IDEMPOTENCY_REPLAY"); return;
    }
    if (out_acc != nullptr) {
        if (drift_ok) { *out_acc = {rv.operation_id, rv.draft_sha256, OpS::INVALIDATED, false, ex.cached.poll_after_ms}; out_r = OpSt::WORLD_OR_CATALOG_DRIFT; }
        else { *out_acc = {rv.operation_id, rv.draft_sha256, post_r ? OpS::INVALIDATED : rv.execution_state, !post_r, ex.cached.poll_after_ms}; out_r = post_r ? OpSt::INVALID_OPERATION_STATE : OpSt::ACCEPTED; }
        det = post_r ? "IDEMPOTENCY_RECONCILED_POST_RESTART" : "IDEMPOTENCY_REPLAY"; return;
    }
    if (out_sv) { *out_sv = rv; } out_r = (act == Act::CREATE) ? OpSt::OK : ((act == Act::START_SIMULATION) ? (rv.execution_state == OpS::FAULTED ? OpSt::REPLAY_REJECTED : OpSt::OK) : ((post_r && ex.cached.status == OpSt::OK) ? OpSt::OK : ex.cached.status)); det = post_r ? "IDEMPOTENCY_RECONCILED_POST_RESTART" : "IDEMPOTENCY_REPLAY";
}
}  // namespace detail
}  // namespace robotcontroller::exec

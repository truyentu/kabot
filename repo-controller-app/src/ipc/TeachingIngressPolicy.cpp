// Non-RT trusted ingress binding, strict JSON duplicate-key guard & channel-policy enforcement (AI-TEACH-01-SH03, R3).
#include "robotcontroller/ipc/IpcEnvelope.hpp"
#include "robotcontroller/ipc/RoleAuthStore.hpp"
#include "robotcontroller/ipc/TeachingRestrictedEndpoint.hpp"
#include <array>
#include <cmath>
#include <limits>
#include <utility>

namespace robotcontroller::ipc {
namespace detail {
bool IsSafetyOverrideVerb(const std::string& t) noexcept;
IpcErrorCode ValidateFlatHeader(bool root_obj, uint16_t seen, uint16_t ok, const std::string& sv, const std::string& type, const std::string& cid, std::string* best_corr) noexcept;
void ScrubEnvelopeDeep(IpcEnvelope& env) noexcept;
IpcErrorCode EvaluateRestrictedTeachingIngress(AuthorityClientKind peer_kind, std::wstring_view principal_sid, std::string_view session_id, uint32_t process_id, std::string_view raw_json, IpcEnvelope& out_normalized, std::string& out_corr, std::string& out_type, std::string& out_ver, const char*& out_detail) noexcept;
}  // namespace detail

namespace {
constexpr std::size_t kMaxJsonDepth = 64u;
constexpr const char* kTeachingKindStr = "TEACHING_PROPOSAL_ONLY";
constexpr uint16_t RkBit(uint8_t rk) noexcept { return static_cast<uint16_t>(1u << rk); }

bool IsPrintableAsciiId(std::string_view s, std::size_t max_len) noexcept {
    if (s.empty() || s.size() > max_len) { return false; }
    for (unsigned char c : s) { if (c < 0x21u || c > 0x7Eu) { return false; } } return true;
}
bool IsLowerHex32(std::string_view s) noexcept {
    if (s.size() != 32u) { return false; }
    for (unsigned char c : s) { if (!((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f'))) { return false; } } return true;
}
bool StartsWithStudioPrefix(std::string_view cid) noexcept {
    if (cid.size() < 7u) { return false; }
    static constexpr const char kRef[] = "studio-";
    for (std::size_t i = 0u; i < 7u; ++i) { char c = cid[i]; if (c >= 'A' && c <= 'Z') { c = static_cast<char>(c + 32); } if (c != kRef[i]) { return false; } } return true;
}
bool IsMachineHmiKind(AuthorityClientKind k) noexcept { return k == AuthorityClientKind::HMI_PENDANT || k == AuthorityClientKind::HMI_KUKA || k == AuthorityClientKind::HMI_COBOT; }
bool IsMachineHmiKindStr(std::string_view s) noexcept { return s == "HMI_PENDANT" || s == "HMI_KUKA" || s == "HMI_COBOT"; }
bool IsIdentityMetaKey(std::string_view k) noexcept { return k == "client_kind" || k == "client_id" || k == "mastership_token"; }
bool IsGenericRoutingKey(std::string_view k) noexcept {
    static constexpr std::array<std::string_view, 6u> kK{"schema_version", "type", "correlation_id", "ts_ms", "payload", "deadman_held"};
    for (std::string_view a : kK) { if (k == a) { return true; } } return false;
}
bool IsReservedAuthorityKey(std::string_view k) noexcept {
    if (k.size() < 4u || k.size() > 19u) { return false; }
    static constexpr std::array<std::string_view, 19u> kRes{"operator_session_id", "role", "user_role", "passcode", "admin_passcode", "lease_token", "approval_principal", "trusted_ingress", "ingress", "principal_sid", "session_id", "hmi_session_id", "auth_source", "auth_token", "approval_challenge", "challenge", "client_principal", "owner_client_id", "operator_id"};
    for (std::string_view r : kRes) { if (k == r) { return true; } } return false;
}
uint8_t MapRootKey(std::string_view k) noexcept {
    if (k.size() == 4u) { return (k == "type") ? 2u : 9u; } if (k.size() == 5u) { return (k == "ts_ms") ? 4u : 9u; }
    if (k.size() == 7u) { return (k == "payload") ? 5u : 9u; } if (k.size() == 9u) { return (k == "client_id") ? 7u : 9u; }
    if (k.size() == 11u) { return (k == "client_kind") ? 6u : 9u; } if (k.size() == 12u) { return (k == "deadman_held") ? 10u : 9u; }
    if (k.size() == 14u) { return (k == "schema_version") ? 1u : ((k == "correlation_id") ? 3u : 9u); }
    return (k.size() == 16u && k == "mastership_token") ? 8u : 9u;
}
void WipeAllStringsInJson(nlohmann::json& node, std::size_t depth = 0u) noexcept {
    if (depth > kMaxJsonDepth + 2u) { return; }
    if (node.is_string()) { RoleAuthStore::WipeString(node.get_ref<std::string&>()); }
    else if (node.is_object()) { for (auto it = node.begin(); it != node.end(); ++it) { WipeAllStringsInJson(it.value(), depth + 1u); } }
    else if (node.is_array()) { for (auto& el : node) { WipeAllStringsInJson(el, depth + 1u); } }
}
void WipeSensitiveKeysInJson(nlohmann::json& node, std::size_t depth = 0u) noexcept {
    if (depth > kMaxJsonDepth + 2u) { return; }
    if (node.is_object()) {
        for (auto it = node.begin(); it != node.end(); ++it) {
            if (it.key() == "mastership_token" || IsReservedAuthorityKey(it.key())) { WipeAllStringsInJson(it.value(), depth + 1u); }
            else { WipeSensitiveKeysInJson(it.value(), depth + 1u); }
        }
    } else if (node.is_array()) { for (auto& el : node) { WipeSensitiveKeysInJson(el, depth + 1u); } }
}
struct PrincipalWiper { IngressPrincipal& p; ~PrincipalWiper() noexcept { RoleAuthStore::WipeString(p.session_id); RoleAuthStore::WipeString(p.client_id); p.kind = AuthorityClientKind::UNSPECIFIED_LEGACY; } };
struct EnvelopeScrubGuard { IpcEnvelope& e; ~EnvelopeScrubGuard() noexcept { detail::ScrubEnvelopeDeep(e); } };
struct ParsedEvidence {
    bool saw_teaching_claim = false, dup_identity_key = false, root_kind_bad = false, pl_kind_bad = false, root_id_bad = false, pl_id_bad = false, root_tok_bad = false, pl_tok_bad = false;
    bool saw_nonempty_token = false, saw_bad_token_type = false, saw_reserved_key = false, saw_unknown_root_key = false, saw_nested_id_key = false;
    std::string root_kind{}, pl_kind{}, root_id{}, pl_id{}, root_tok{}, pl_tok{};
    ~ParsedEvidence() noexcept { RoleAuthStore::WipeString(root_tok); RoleAuthStore::WipeString(pl_tok); RoleAuthStore::WipeString(root_id); RoleAuthStore::WipeString(pl_id); RoleAuthStore::WipeString(root_kind); RoleAuthStore::WipeString(pl_kind); }
};

struct StrictJsonSax final : nlohmann::json_sax<nlohmann::json> {
    struct Frame { nlohmann::json* node = nullptr; const std::string* cur_key = nullptr; nlohmann::json* cur_val = nullptr; uint8_t rk = 0u; bool is_object = false, is_direct_payload = false, has_key = false, dup_key = false; };
    bool strict_all_dups = false, failed = false, has_root = false, root_is_obj = false;
    uint16_t r_seen = 0u, r_ok = 0u;
    std::string r_sv{}, r_type{}, r_cid{}; int64_t r_ts = -1;
    nlohmann::json r_payload{}, r_extra{}, r_bad{};
    ParsedEvidence ev{}; std::array<Frame, kMaxJsonDepth> frames{}; std::size_t depth = 0u;

    explicit StrictJsonSax(bool strict_dups) noexcept : strict_all_dups(strict_dups) {}
    ~StrictJsonSax() noexcept override {
        RoleAuthStore::WipeString(r_sv); RoleAuthStore::WipeString(r_type); RoleAuthStore::WipeString(r_cid);
        if (!r_payload.is_null()) { WipeAllStringsInJson(r_payload); } if (!r_extra.is_null()) { WipeAllStringsInJson(r_extra); } if (!r_bad.is_null()) { WipeAllStringsInJson(r_bad); }
    }
    enum class ValKind : uint8_t { V_NULL, V_STRING, V_OTHER };
    void MarkFlatBad(uint8_t rk) noexcept { if (rk == 6u) { ev.root_kind_bad = true; } else if (rk == 7u) { ev.root_id_bad = true; } else if (rk == 8u) { ev.saw_bad_token_type = true; ev.root_tok_bad = true; } }
    nlohmann::json* AllocFlat(uint8_t rk, nlohmann::json empty_c) {
        if (rk == 9u && frames[0].cur_val != nullptr) { *frames[0].cur_val = std::move(empty_c); return frames[0].cur_val; }
        MarkFlatBad(rk); if (!strict_all_dups) { return nullptr; }
        if (!r_bad.is_array()) { r_bad = nlohmann::json::array(); }
        r_bad.push_back(std::move(empty_c)); return &r_bad.back();
    }
    void RecordNestedId(ValKind vk, std::string_view sv) {
        auto& top = frames[depth - 1u];
        if (!top.is_object || !top.has_key || top.cur_key == nullptr) { return; }
        const std::string& k = *top.cur_key; const std::size_t kn = k.size();
        if (kn != 9u && kn != 11u && kn != 16u) { return; }
        if (depth == 2u && top.is_direct_payload) {
            if (kn == 11u && k == "client_kind") { if (vk == ValKind::V_STRING) { if (sv == kTeachingKindStr) { ev.saw_teaching_claim = true; } RoleAuthStore::WipeString(ev.pl_kind); ev.pl_kind.assign(sv); } else if (vk != ValKind::V_NULL) { ev.pl_kind_bad = true; } }
            else if (kn == 9u && k == "client_id") { if (vk == ValKind::V_STRING) { RoleAuthStore::WipeString(ev.pl_id); ev.pl_id.assign(sv); } else if (vk != ValKind::V_NULL) { ev.pl_id_bad = true; } }
            else if (kn == 16u && k == "mastership_token") { if (vk == ValKind::V_STRING) { if (!sv.empty()) { ev.saw_nonempty_token = true; } RoleAuthStore::WipeString(ev.pl_tok); ev.pl_tok.assign(sv); } else if (vk != ValKind::V_NULL) { ev.saw_bad_token_type = true; ev.pl_tok_bad = true; } }
        } else if (strict_all_dups && kn == 16u && k == "mastership_token") {
            if (vk == ValKind::V_STRING && !sv.empty()) { ev.saw_nonempty_token = true; } else if (vk != ValKind::V_NULL && vk != ValKind::V_STRING) { ev.saw_bad_token_type = true; }
            ev.saw_nested_id_key = true;
        }
    }
    nlohmann::json* AttachNested(nlohmann::json val) {
        auto& top = frames[depth - 1u];
        if (top.node == nullptr) { if (top.is_object) { if (!top.has_key) { failed = true; return nullptr; } top.has_key = false; } if (val.is_string()) { RoleAuthStore::WipeString(val.get_ref<std::string&>()); } return nullptr; }
        if (top.is_object) {
            if (!top.has_key || top.cur_val == nullptr) { failed = true; return nullptr; }
            if (top.dup_key && !top.cur_val->is_null()) { WipeAllStringsInJson(*top.cur_val); }
            *top.cur_val = std::move(val); top.has_key = false; top.dup_key = false; return top.cur_val;
        }
        top.node->push_back(std::move(val)); return &top.node->back();
    }
    bool HandleScalar(bool is_null, bool is_ts_ok, int64_t ts_val, nlohmann::json val) {
        if (failed) { return false; } if (depth == 0u) { if (has_root) { failed = true; return false; } has_root = true; return true; }
        if (depth == 1u && root_is_obj) { if (!frames[0].has_key) { failed = true; return false; } const uint8_t rk = frames[0].rk; frames[0].has_key = false; if (rk == 4u && is_ts_ok) { r_ts = ts_val; r_ok |= RkBit(4u); } else if (!is_null) { MarkFlatBad(rk); } return true; }
        RecordNestedId(is_null ? ValKind::V_NULL : ValKind::V_OTHER, {}); (void)AttachNested(std::move(val)); return !failed;
    }
    bool StartContainer(bool is_obj) {
        if (failed || depth >= kMaxJsonDepth) { failed = true; return false; }
        if (depth == 0u) { if (has_root) { failed = true; return false; } has_root = true; root_is_obj = is_obj; frames[depth++] = Frame{(!is_obj && strict_all_dups) ? (r_bad = nlohmann::json::array(), &r_bad) : nullptr, nullptr, nullptr, 0u, is_obj, false, false, false}; return true; }
        if (depth == 1u && root_is_obj) {
            if (!frames[0].has_key) { failed = true; return false; } const uint8_t rk = frames[0].rk; frames[0].has_key = false;
            if (is_obj && rk == 5u) { r_payload = nlohmann::json::object(); r_ok |= RkBit(5u); frames[depth++] = Frame{&r_payload, nullptr, nullptr, 0u, true, true, false, false}; return true; }
            frames[depth++] = Frame{AllocFlat(rk, is_obj ? nlohmann::json::object() : nlohmann::json::array()), nullptr, nullptr, 0u, is_obj, false, false, false}; return true;
        }
        RecordNestedId(ValKind::V_OTHER, {}); nlohmann::json* slot = AttachNested(is_obj ? nlohmann::json::object() : nlohmann::json::array());
        if (failed) { return false; } frames[depth++] = Frame{slot, nullptr, nullptr, 0u, is_obj, false, false, false}; return true;
    }
    bool null() override { return HandleScalar(true, false, 0, nullptr); }
    bool boolean(bool v) override { return HandleScalar(false, false, 0, v); }
    bool number_integer(number_integer_t v) override { return HandleScalar(false, v >= 0, v, v); }
    bool number_unsigned(number_unsigned_t v) override { const bool ok = v <= static_cast<uint64_t>(std::numeric_limits<int64_t>::max()); return HandleScalar(false, ok, ok ? static_cast<int64_t>(v) : 0, v); }
    bool number_float(number_float_t v, const string_t&) override { if (!std::isfinite(v)) { failed = true; return false; } return HandleScalar(false, false, 0, v); }
    bool string(string_t& v) override {
        if (failed || (strict_all_dups && v.find('\0') != std::string::npos)) { RoleAuthStore::WipeString(v); failed = true; return false; }
        if (depth == 0u) { RoleAuthStore::WipeString(v); if (has_root) { failed = true; return false; } has_root = true; return true; }
        if (depth == 1u && root_is_obj) {
            if (!frames[0].has_key) { RoleAuthStore::WipeString(v); failed = true; return false; }
            const uint8_t rk = frames[0].rk; frames[0].has_key = false;
            if (rk == 1u) { r_sv = std::move(v); r_ok |= RkBit(1u); } else if (rk == 2u) { r_type = std::move(v); r_ok |= RkBit(2u); }
            else if (rk == 3u) { r_cid = std::move(v); r_ok |= RkBit(3u); }
            else if (rk == 6u) { if (v == kTeachingKindStr) { ev.saw_teaching_claim = true; } RoleAuthStore::WipeString(ev.root_kind); ev.root_kind = std::move(v); }
            else if (rk == 7u) { RoleAuthStore::WipeString(ev.root_id); ev.root_id = std::move(v); }
            else if (rk == 8u) { if (!v.empty()) { ev.saw_nonempty_token = true; } RoleAuthStore::WipeString(ev.root_tok); ev.root_tok = std::move(v); }
            else { RoleAuthStore::WipeString(v); }
            return true;
        }
        RecordNestedId(ValKind::V_STRING, v); (void)AttachNested(std::move(v)); return !failed;
    }
    bool binary(binary_t&) override { failed = true; return false; }
    bool start_object(std::size_t) override { return StartContainer(true); }
    bool start_array(std::size_t) override { return StartContainer(false); }
    bool key(string_t& k) override {
        if (failed || depth == 0u || !frames[depth - 1u].is_object || frames[depth - 1u].has_key) { failed = true; return false; }
        if (strict_all_dups && k.find('\0') != std::string::npos) { failed = true; return false; }
        auto& top = frames[depth - 1u];
        if (depth == 1u && root_is_obj) {
            const uint8_t rk = MapRootKey(k);
            if (rk <= 8u || (!strict_all_dups && rk == 10u)) {
                const uint16_t bit = RkBit(rk);
                if ((r_seen & bit) != 0u) { if (strict_all_dups || rk <= 5u || rk == 10u) { failed = true; return false; } ev.dup_identity_key = true; }
                r_seen |= bit; top.rk = rk; top.cur_key = nullptr; top.cur_val = nullptr; top.has_key = true; return true;
            }
            if (strict_all_dups) {
                ev.saw_unknown_root_key = true; if (IsReservedAuthorityKey(k)) { ev.saw_reserved_key = true; }
                if (!r_extra.is_object()) { r_extra = nlohmann::json::object(); }
                auto [it, ins] = r_extra.get_ref<nlohmann::json::object_t&>().emplace(std::move(k), nullptr);
                if (!ins) { failed = true; return false; }
                top.rk = 9u; top.cur_key = &it->first; top.cur_val = &it->second; top.has_key = true; return true;
            }
            top.rk = 9u; top.cur_key = nullptr; top.cur_val = nullptr; top.has_key = true; return true;
        }
        if (top.node == nullptr) { top.cur_key = nullptr; top.cur_val = nullptr; top.has_key = true; return true; }
        const bool is_pl_obj = (depth == 2u && top.is_direct_payload);
        auto [it, inserted] = top.node->get_ref<nlohmann::json::object_t&>().emplace(std::move(k), nullptr);
        const std::string& kr = it->first;
        if (!inserted) {
            if (strict_all_dups || (is_pl_obj && IsGenericRoutingKey(kr))) { failed = true; return false; }
            if (is_pl_obj && IsIdentityMetaKey(kr)) { ev.dup_identity_key = true; }
        }
        if (strict_all_dups) { if (IsReservedAuthorityKey(kr)) { ev.saw_reserved_key = true; } if (!is_pl_obj && IsIdentityMetaKey(kr)) { ev.saw_nested_id_key = true; } }
        top.cur_key = &kr; top.cur_val = &it->second; top.has_key = true; top.dup_key = !inserted; return true;
    }
    bool end_object() override { if (failed || depth == 0u || !frames[depth - 1u].is_object || frames[depth - 1u].has_key) { failed = true; return false; } --depth; return true; }
    bool end_array() override { if (failed || depth == 0u || frames[depth - 1u].is_object) { failed = true; return false; } --depth; return true; }
    bool parse_error(std::size_t, const std::string&, const nlohmann::detail::exception&) override { failed = true; return false; }
};

bool ParseWithStrictSax(std::string_view raw, StrictJsonSax& sax, bool skip_nul_scan = false) noexcept {
    try {
        if (raw.empty() || raw.size() > IpcDispatcher::kMaxMessageBytes) { return false; }
        if (sax.strict_all_dups && raw.size() >= 3u && static_cast<unsigned char>(raw[0]) == 0xEFu && static_cast<unsigned char>(raw[1]) == 0xBBu && static_cast<unsigned char>(raw[2]) == 0xBFu) { return false; }
        if (!skip_nul_scan && raw.find('\0') != std::string_view::npos) { return false; }
        return nlohmann::json::sax_parse(raw.begin(), raw.end(), &sax) && !sax.failed && sax.has_root && sax.depth == 0u;
    } catch (...) { sax.failed = true; return false; }
}
void ResetEnvelopeIngress(IpcEnvelope& out, bool wipe_all_payload = false) noexcept {
    RoleAuthStore::WipeString(out.mastership_token);
    if (!out.payload.is_null()) { if (wipe_all_payload) { WipeAllStringsInJson(out.payload); } else { WipeSensitiveKeysInJson(out.payload); } out.payload = nlohmann::json{}; }
    RoleAuthStore::WipeString(out.ingress.principal.session_id); RoleAuthStore::WipeString(out.ingress.principal.client_id);
    out.client_id.clear(); out.client_kind.clear(); out.identity_metadata_invalid = false; out.ingress = {};
}
struct FailResetGuard { IpcEnvelope& e; bool ok = false; ~FailResetGuard() noexcept { if (!ok) { ResetEnvelopeIngress(e, true); } } };
IpcErrorCode DecodeFlatEnvelope(StrictJsonSax& sax, IpcEnvelope& out, std::string* out_corr, bool apply_generic_id) noexcept try {
    FailResetGuard fg{out};
    if (const auto pe = detail::ValidateFlatHeader(sax.root_is_obj, sax.r_seen, sax.r_ok, sax.r_sv, sax.r_type, sax.r_cid, out_corr); pe != IpcErrorCode::NONE) { return pe; }
    out.schema_version = std::move(sax.r_sv); out.type = std::move(sax.r_type); out.correlation_id = std::move(sax.r_cid); out.ts_ms = sax.r_ts; out.payload = std::move(sax.r_payload);
    if (apply_generic_id && !IsEmergencyStopCommand(out.type, out.payload)) {
        const bool bad = sax.ev.dup_identity_key || sax.ev.root_id_bad || sax.ev.root_kind_bad || sax.ev.root_tok_bad || (!sax.ev.root_id.empty() && !IsSafeIpcId(sax.ev.root_id)) || (!sax.ev.root_kind.empty() && !IsPrintableAsciiId(sax.ev.root_kind, 64u)) || (!sax.ev.root_tok.empty() && !IsPrintableAsciiId(sax.ev.root_tok, 128u));
        if (bad) { out.identity_metadata_invalid = true; } else { out.client_id = sax.ev.root_id; out.client_kind = sax.ev.root_kind; out.mastership_token = sax.ev.root_tok; }
    }
    fg.ok = true; return IpcErrorCode::NONE;
} catch (...) { ResetEnvelopeIngress(out); return IpcErrorCode::INVALID_ENVELOPE; }

IpcErrorCode EvaluateGenericControlIngress(std::string_view raw_json, const HmiSessionVerifierFn& verifier, const ControlAuthoritySnapshot& auth_snap, IpcEnvelope& out_env, std::string& out_corr, std::string& out_type, std::string& out_ver, const char*& out_detail) noexcept try {
    out_corr.clear(); out_type.clear(); out_ver = kIpcSchemaV10; out_detail = nullptr; ResetEnvelopeIngress(out_env); FailResetGuard fg{out_env};
    if (raw_json.size() > IpcDispatcher::kMaxMessageBytes) { out_detail = ToString(IpcErrorCode::PAYLOAD_TOO_LARGE); return IpcErrorCode::PAYLOAD_TOO_LARGE; }
    StrictJsonSax sax(false);
    if (!ParseWithStrictSax(raw_json, sax)) { out_detail = ToString(IpcErrorCode::MALFORMED_JSON); return IpcErrorCode::MALFORMED_JSON; }
    if (const auto pe = DecodeFlatEnvelope(sax, out_env, &out_corr, true); pe != IpcErrorCode::NONE) { out_detail = ToString(pe); return pe; }
    out_corr = out_env.correlation_id; out_type = out_env.type; out_ver = NegotiateSchemaV1Version(out_env.schema_version);
    if (detail::IsSafetyOverrideVerb(out_env.type)) { out_detail = "hardware_safety_owned"; return IpcErrorCode::FORBIDDEN_SAFETY_OVERRIDE; }
    if (IsEmergencyStopCommand(out_env.type, out_env.payload)) { fg.ok = true; return IpcErrorCode::NONE; }
    if (sax.ev.saw_teaching_claim) { out_detail = "teaching_identity_forbidden_on_generic_channel"; return IpcErrorCode::IDENTITY_MISMATCH; }
    if (IsPrivilegedTeachingHmiCommand(out_env.type)) {
        if (!verifier) { out_detail = "authenticated_hmi_session_required"; return IpcErrorCode::IDENTITY_MISMATCH; }
        if (out_env.identity_metadata_invalid || sax.ev.dup_identity_key || sax.ev.root_kind_bad || sax.ev.pl_kind_bad || sax.ev.root_id_bad || sax.ev.pl_id_bad || sax.ev.root_tok_bad || sax.ev.pl_tok_bad || (!sax.ev.pl_tok.empty() && !IsPrintableAsciiId(sax.ev.pl_tok, 128u)) || StartsWithStudioPrefix(out_env.correlation_id)) { out_detail = "invalid_hmi_identity_metadata"; return IpcErrorCode::IDENTITY_MISMATCH; }
        if ((!sax.ev.root_kind.empty() && !sax.ev.pl_kind.empty() && sax.ev.root_kind != sax.ev.pl_kind) || (!sax.ev.root_id.empty() && !sax.ev.pl_id.empty() && sax.ev.root_id != sax.ev.pl_id) || (!sax.ev.root_tok.empty() && !sax.ev.pl_tok.empty() && sax.ev.root_tok != sax.ev.pl_tok)) { out_detail = "conflicting_hmi_identity_metadata"; return IpcErrorCode::IDENTITY_MISMATCH; }
        const std::string& wire_kind = !sax.ev.root_kind.empty() ? sax.ev.root_kind : sax.ev.pl_kind;
        const std::string& wire_id = !sax.ev.root_id.empty() ? sax.ev.root_id : sax.ev.pl_id;
        if (!wire_kind.empty() && !IsMachineHmiKindStr(wire_kind)) { out_detail = "hmi_client_kind_required"; return IpcErrorCode::IDENTITY_MISMATCH; }
        if (!wire_id.empty() && !IsSafeIpcId(wire_id)) { out_detail = "invalid_hmi_identity_metadata"; return IpcErrorCode::IDENTITY_MISMATCH; }
        IngressPrincipal proof{}; PrincipalWiper pw{proof}; bool v_ok = false;
        try { v_ok = verifier(out_env.type, out_env.correlation_id, proof); } catch (...) { v_ok = false; }
        if (!v_ok || !IsMachineHmiKind(proof.kind) || !IsSafeIpcId(proof.client_id) || !IsPrintableAsciiId(proof.session_id, 128u)) { out_detail = "authenticated_hmi_session_required"; return IpcErrorCode::IDENTITY_MISMATCH; }
        const std::string_view pkind = ToString(proof.kind);
        if (!wire_kind.empty() && wire_kind != pkind) { out_detail = "hmi_session_kind_mismatch"; return IpcErrorCode::IDENTITY_MISMATCH; }
        if (!wire_id.empty() && wire_id != proof.client_id) { out_detail = "hmi_session_client_id_mismatch"; return IpcErrorCode::IDENTITY_MISMATCH; }
        if (auth_snap.mastership_active && (auth_snap.client_kind != pkind || auth_snap.client_id != proof.client_id)) { out_detail = "hmi_lease_owner_mismatch"; return IpcErrorCode::IDENTITY_MISMATCH; }
        out_env.ingress = {IngressChannel::GENERIC_CONTROL, {proof.kind, proof.client_id, proof.session_id}};
        out_env.client_kind.assign(pkind); out_env.client_id = proof.client_id;
    }
    fg.ok = true; return IpcErrorCode::NONE;
} catch (...) { ResetEnvelopeIngress(out_env); out_detail = "generic_ingress_alloc_failed"; return IpcErrorCode::INVALID_ENVELOPE; }
}  // namespace

bool IsPrivilegedTeachingHmiCommand(const std::string& type) noexcept {
    static constexpr std::array<std::string_view, 6u> kPriv{"BEGIN_TEACHING_APPROVAL", "COMMIT_TEACHING_APPROVAL", "REJECT_TEACHING_APPROVAL", "START_TEACHING_SIMULATION", "CANCEL_TEACHING_OPERATION", "GET_TEACHING_TRACE_CHUNK"};
    for (std::string_view x : kPriv) { if (type == x) { return true; } } return false;
}
IpcErrorCode ParseRequestEnvelope(const std::string& raw_json, IpcEnvelope& out, std::string* best_effort_corr_id) noexcept try {
    ResetEnvelopeIngress(out); if (best_effort_corr_id != nullptr) { best_effort_corr_id->clear(); }
    if (raw_json.size() > IpcDispatcher::kMaxMessageBytes) { return IpcErrorCode::PAYLOAD_TOO_LARGE; }
    StrictJsonSax sax(false); if (!ParseWithStrictSax(raw_json, sax)) { return IpcErrorCode::MALFORMED_JSON; }
    return DecodeFlatEnvelope(sax, out, best_effort_corr_id, true);
} catch (...) { ResetEnvelopeIngress(out); return IpcErrorCode::MALFORMED_JSON; }
namespace detail {
void ScrubEnvelopeDeep(IpcEnvelope& env) noexcept {
    WipeEnvelopeSecrets(env); WipeSensitiveKeysInJson(env.payload);
    RoleAuthStore::WipeString(env.ingress.principal.session_id); RoleAuthStore::WipeString(env.ingress.principal.client_id); env.ingress.principal.kind = AuthorityClientKind::UNSPECIFIED_LEGACY;
}
IpcErrorCode EvaluateRestrictedTeachingIngress(AuthorityClientKind peer_kind, std::wstring_view principal_sid, std::string_view session_id, uint32_t process_id, std::string_view raw_json, IpcEnvelope& out_normalized, std::string& out_corr, std::string& out_type, std::string& out_ver, const char*& out_detail) noexcept try {
    out_corr.clear(); out_type.clear(); out_ver = kIpcSchemaV10; out_detail = nullptr; ResetEnvelopeIngress(out_normalized); FailResetGuard fg{out_normalized};
    if (peer_kind != AuthorityClientKind::TEACHING_PROPOSAL_ONLY || !TeachingRestrictedEndpoint::IsValidTeachingSidSyntax(principal_sid) || !IsLowerHex32(session_id) || process_id == 0u) { out_detail = "invalid_teaching_peer"; return IpcErrorCode::IDENTITY_MISMATCH; }
    if (raw_json.size() > IpcDispatcher::kMaxMessageBytes) { out_detail = ToString(IpcErrorCode::PAYLOAD_TOO_LARGE); return IpcErrorCode::PAYLOAD_TOO_LARGE; }
    if (!TeachingRestrictedEndpoint::ValidPayload(raw_json)) { out_detail = ToString(IpcErrorCode::MALFORMED_JSON); return IpcErrorCode::MALFORMED_JSON; }
    StrictJsonSax sax(true);
    if (!ParseWithStrictSax(raw_json, sax, true)) { out_detail = ToString(IpcErrorCode::MALFORMED_JSON); return IpcErrorCode::MALFORMED_JSON; }
    if (const auto pe = DecodeFlatEnvelope(sax, out_normalized, &out_corr, false); pe != IpcErrorCode::NONE) { out_detail = ToString(pe); return pe; }
    out_corr = out_normalized.correlation_id; out_type = out_normalized.type; out_ver = NegotiateSchemaV1Version(out_normalized.schema_version);
    if (IsSafetyOverrideVerb(out_normalized.type)) { out_detail = "hardware_safety_owned"; return IpcErrorCode::FORBIDDEN_SAFETY_OVERRIDE; }
    if (sax.ev.saw_nonempty_token) { out_detail = "teaching_mastership_token_forbidden"; return IpcErrorCode::CONTROL_AUTHORITY_DENIED; }
    const bool bad_kind = sax.ev.root_kind_bad || sax.ev.pl_kind_bad || (!sax.ev.root_kind.empty() && sax.ev.root_kind != kTeachingKindStr) || (!sax.ev.pl_kind.empty() && sax.ev.pl_kind != kTeachingKindStr);
    const bool bad_id = sax.ev.root_id_bad || sax.ev.pl_id_bad || !sax.ev.root_id.empty() || !sax.ev.pl_id.empty();
    if (sax.ev.saw_bad_token_type || bad_kind || bad_id || sax.ev.saw_nested_id_key || sax.ev.saw_reserved_key || sax.ev.saw_unknown_root_key || StartsWithStudioPrefix(out_normalized.correlation_id)) {
        out_detail = bad_kind ? "teaching_client_kind_mismatch" : (bad_id ? "teaching_client_id_forbidden" : (StartsWithStudioPrefix(out_normalized.correlation_id) ? "studio_correlation_kind_mismatch" : "teaching_identity_metadata_forbidden"));
        return IpcErrorCode::IDENTITY_MISMATCH;
    }
    if (!IsTeachingProposalAllowedCommand(out_normalized.type)) { out_detail = "teaching_command_not_allowed"; return IpcErrorCode::CONTROL_AUTHORITY_DENIED; }
    if (out_normalized.payload.is_object() && !out_normalized.payload.empty()) {
        for (const char* k : {"client_kind", "client_id", "mastership_token"}) { if (auto it = out_normalized.payload.find(k); it != out_normalized.payload.end()) { WipeAllStringsInJson(it.value()); out_normalized.payload.erase(it); } }
    }
    out_normalized.client_kind.assign(kTeachingKindStr); out_normalized.client_id.assign("teaching-"); out_normalized.client_id.append(session_id);
    RoleAuthStore::WipeString(out_normalized.mastership_token); out_normalized.identity_metadata_invalid = false; out_normalized.ingress = {};
    fg.ok = true; return IpcErrorCode::NONE;
} catch (...) { ResetEnvelopeIngress(out_normalized); out_detail = "teaching_ingress_alloc_failed"; return IpcErrorCode::IDENTITY_MISMATCH; }
}  // namespace detail
std::string IpcDispatcher::HandleRawRequest(const std::string& raw_json) { return HandleIngress(raw_json, nullptr); }
std::string IpcDispatcher::HandleTeachingRequest(const TeachingPeerIdentity& peer, std::string_view raw_json) { return HandleIngress(raw_json, &peer); }
std::string IpcDispatcher::HandleIngress(std::string_view raw_json, const TeachingPeerIdentity* peer) {
    bool exp_audit_ok = true; (void)CheckMastershipExpiry(&exp_audit_ok);
    IpcEnvelope req{}; EnvelopeScrubGuard scrub{req};
    std::string corr_guess, raw_type, rver = kIpcSchemaV10; const char* det = nullptr;
    const IpcErrorCode ie = (peer != nullptr) ? detail::EvaluateRestrictedTeachingIngress(TeachingPeerIdentity::client_kind, peer->principal_sid, peer->session_id, peer->process_id, raw_json, req, corr_guess, raw_type, rver, det) : EvaluateGenericControlIngress(raw_json, hmi_verifier_, authority_.Snapshot(), req, corr_guess, raw_type, rver, det);
    if (ie != IpcErrorCode::NONE) {
        const std::string audit_cmd = raw_type.empty() ? std::string("INVALID_REQUEST") : raw_type, err_det = (det != nullptr && det[0] != '\0') ? std::string(det) : std::string(ToString(ie));
        if (!AuditUiEvent(audit_cmd, corr_guess, false, err_det)) { auto le = MakeErrorEnvelope(corr_guess, IpcErrorCode::LOG_ERROR, "ui_event_log_failed"); le.schema_version = rver; return SerializeEnvelope(le); }
        if (!exp_audit_ok) { auto le = MakeErrorEnvelope(corr_guess, IpcErrorCode::LOG_ERROR, "mastership_expiry_log_failed"); le.schema_version = rver; return SerializeEnvelope(le); }
        auto err_env = MakeErrorEnvelope(corr_guess, ie, err_det); err_env.schema_version = rver; return SerializeEnvelope(err_env);
    }
    if (peer != nullptr) { req.ingress = {IngressChannel::RESTRICTED_TEACHING, {AuthorityClientKind::TEACHING_PROPOSAL_ONLY, req.client_id, std::string(peer->session_id)}}; }
    if (!exp_audit_ok && (peer != nullptr || !IsEmergencyStopCommand(req.type, req.payload))) { (void)AuditUiEvent(req.type, req.correlation_id, false, "mastership_expiry_log_failed"); auto le = MakeErrorEnvelope(req.correlation_id, IpcErrorCode::LOG_ERROR, "mastership_expiry_log_failed"); le.schema_version = rver; return SerializeEnvelope(le); }
    return FinalizeDispatched(req, exp_audit_ok);
}
}  // namespace robotcontroller::ipc

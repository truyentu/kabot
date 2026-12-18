// Non-RT Durable Teaching Approval Journal Recovery, Hash-Chain Verifier & Quarantine Engine (AI-TEACH-01-SH10, R3).
#include "robotcontroller/planning/TeachingTransactionJournal.hpp"
#include "robotcontroller/planning/ApprovedSkillTemplateRegistry.hpp"
#include "robotcontroller/planning/CellSafetyPayloadAndBundle.hpp"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <map>
#include <set>
#include <tuple>

namespace robotcontroller::planning {
using JSt = TeachingJournalStatus; using JEv = TeachingJournalEventType; using JSg = TeachingJournalStage; using RSt = TeachingRecoveredRecordState;
namespace detail {
void SetJournalDetailNoexcept(std::string* out, std::string_view msg) noexcept;
bool IsPathSafeNonSymlink(const std::filesystem::path& p, bool expect_dir, bool allow_missing) noexcept;
bool IsValidJournalInvalidationReason(TeachingInvalidationReason r) noexcept { const auto v = static_cast<uint8_t>(r); return v >= 1u && v <= static_cast<uint8_t>(TeachingInvalidationReason::PERSISTENCE_ERROR); }
bool ContainsForbiddenSecretKey(std::string_view sv) noexcept { return sv.find("\"one_time_challenge\"") != std::string_view::npos || sv.find("\"mastership_token\"") != std::string_view::npos || sv.find("\"passcode\"") != std::string_view::npos || sv.find("\"challenge_hash\"") != std::string_view::npos; }
bool AreJournalPinsValid(const TeachingExecutionPins& p) noexcept { return p.execution_backend == kTeachingArtifactBackendSimOnly && IsValidTeachingSha256Hex64(p.scene_geometry_hash) && IsValidTeachingSha256Hex64(p.recipe_content_hash) && IsValidTeachingSha256Hex64(p.robot_package_hash) && IsValidTeachingSha256Hex64(p.skill_catalog_hash) && IsValidTeachingSha256Hex64(p.verification_policy_hash) && IsValidTeachingSha256Hex64(p.calibration_content_hash); }
bool AreJournalRecCoreValid(const TeachingRecoveredApprovalRecord& r) noexcept { return IsSafeTeachingApprovalId(r.approval_id) && IsSafeTeachingApprovalId(r.operation_id) && IsSafeTeachingApprovalId(r.template_id) && IsSafeTeachingApprovalId(r.world_id) && IsSafeTeachingApprovalId(r.owner_client_id) && IsSafeTeachingApprovalId(r.operator_session_id) && IsValidTeachingSha256Hex64(r.draft_sha256) && IsValidTeachingSha256Hex64(r.preview_hash) && IsValidTeachingSha256Hex64(r.trajectory_digest_sha256) && AreJournalPinsValid(r.pins) && r.world_revision > 0ULL && r.draft_revision > 0ULL && r.mastership_epoch > 0ULL && r.daemon_boot_epoch > 0ULL; }
nlohmann::json JournalPinsToJson(const TeachingExecutionPins& p) { return {{"calibration_content_hash", p.calibration_content_hash}, {"execution_backend", p.execution_backend}, {"recipe_content_hash", p.recipe_content_hash}, {"robot_package_hash", p.robot_package_hash}, {"scene_geometry_hash", p.scene_geometry_hash}, {"skill_catalog_hash", p.skill_catalog_hash}, {"verification_policy_hash", p.verification_policy_hash}}; }
nlohmann::json BuildRecCommonJson(const TeachingRecoveredApprovalRecord& r) { return {{"approval_id", r.approval_id}, {"committed_at_monotonic_ns", r.committed_at_monotonic_ns}, {"daemon_boot_epoch", r.daemon_boot_epoch}, {"draft_revision", r.draft_revision}, {"draft_sha256", r.draft_sha256}, {"mastership_epoch", r.mastership_epoch}, {"operation_id", r.operation_id}, {"operator_session_id", r.operator_session_id}, {"owner_client_id", r.owner_client_id}, {"pins", JournalPinsToJson(r.pins)}, {"preview_hash", r.preview_hash}, {"template_id", r.template_id}, {"trajectory_digest_sha256", r.trajectory_digest_sha256}, {"world_id", r.world_id}, {"world_revision", r.world_revision}}; }
bool JournalRecordsBindMatch(const TeachingRecoveredApprovalRecord& a, const TeachingRecoveredApprovalRecord& b) noexcept { return a.approval_id == b.approval_id && a.operation_id == b.operation_id && a.template_id == b.template_id && a.world_id == b.world_id && a.owner_client_id == b.owner_client_id && a.operator_session_id == b.operator_session_id && a.draft_sha256 == b.draft_sha256 && a.preview_hash == b.preview_hash && a.trajectory_digest_sha256 == b.trajectory_digest_sha256 && a.world_revision == b.world_revision && a.draft_revision == b.draft_revision && a.mastership_epoch == b.mastership_epoch && a.daemon_boot_epoch == b.daemon_boot_epoch && VerifyTeachingExecutionPinsMatch(a.pins, b.pins, nullptr) == TeachingHashStatus::OK; }
bool BuildSignedJournalFrameLine(uint64_t, std::string_view, JEv, const TeachingRecoveredApprovalRecord&, uint64_t, std::string_view, const std::vector<std::string>&, std::string&, std::string&) noexcept;
}  // namespace detail

const char* ToString(JSt s) noexcept { static constexpr const char* k[] = {"OK", "NOT_RECOVERED", "INVALID_ARGUMENT", "IO_ERROR", "DISK_FULL", "CORRUPT_JOURNAL", "CHECKSUM_MISMATCH", "RECOVERY_REQUIRED", "CONFLICT", "NOT_FOUND", "SECRET_LEAK_BLOCKED", "INTERNAL_ERROR"}; return static_cast<std::size_t>(s) < 12u ? k[static_cast<std::size_t>(s)] : "UNKNOWN"; }
const char* ToString(JEv t) noexcept { static constexpr const char* k[] = {"APPROVAL_BEGIN", "APPROVAL_COMMIT_INTENT", "APPROVAL_AUDIT", "APPROVAL_COMMITTED", "APPROVAL_REJECTED", "APPROVAL_INVALIDATED", "RECOVERY_QUARANTINE"}; return static_cast<std::size_t>(t) < 7u ? k[static_cast<std::size_t>(t)] : "UNKNOWN"; }
const char* ToString(JSg s) noexcept { static constexpr const char* k[] = {"NONE", "APPEND_BEGIN", "APPEND_COMMIT_INTENT", "APPEND_AUDIT", "WRITE_FROZEN_RECORD", "WRITE_APPROVAL_RECEIPT", "APPEND_COMMITTED_MARKER", "APPEND_REJECTED", "APPEND_INVALIDATED", "RECOVERY_ROTATE", "QUARANTINE_MOVE"}; return static_cast<std::size_t>(s) < 11u ? k[static_cast<std::size_t>(s)] : "UNKNOWN"; }
const char* ToString(RSt s) noexcept { static constexpr const char* k[] = {"COMMITTED", "INVALIDATED", "REJECTED", "QUARANTINED_INCOMPLETE", "QUARANTINED_CORRUPT"}; return static_cast<std::size_t>(s) < 5u ? k[static_cast<std::size_t>(s)] : "UNKNOWN"; }

namespace {
bool ReqStr(const nlohmann::json& j, const char* k, std::string& o) { const auto it = j.find(k); return it != j.end() && it->is_string() && (o = it->get<std::string>(), true); }
bool ReqU64(const nlohmann::json& j, const char* k, uint64_t& o) { const auto it = j.find(k); if (it == j.end() || !it->is_number_integer()) return false; return it->is_number_unsigned() ? (o = it->get<uint64_t>(), true) : (it->get<int64_t>() >= 0 && (o = static_cast<uint64_t>(it->get<int64_t>()), true)); }
bool ParsePinsObj(const nlohmann::json& j, TeachingExecutionPins& p) { return j.is_object() && j.size() == 7u && ReqStr(j, "calibration_content_hash", p.calibration_content_hash) && ReqStr(j, "execution_backend", p.execution_backend) && ReqStr(j, "recipe_content_hash", p.recipe_content_hash) && ReqStr(j, "robot_package_hash", p.robot_package_hash) && ReqStr(j, "scene_geometry_hash", p.scene_geometry_hash) && ReqStr(j, "skill_catalog_hash", p.skill_catalog_hash) && ReqStr(j, "verification_policy_hash", p.verification_policy_hash) && detail::AreJournalPinsValid(p); }
bool ParseEv(std::string_view s, JEv& o) noexcept { for (uint8_t i = 0u; i < 7u; ++i) { if (s == ToString(static_cast<JEv>(i))) { o = static_cast<JEv>(i); return true; } } return false; }
bool ParseInv(std::string_view s, TeachingInvalidationReason& o) noexcept { for (uint8_t i = 1u; i <= static_cast<uint8_t>(TeachingInvalidationReason::PERSISTENCE_ERROR); ++i) { if (s == ToString(static_cast<TeachingInvalidationReason>(i))) { o = static_cast<TeachingInvalidationReason>(i); return true; } } return false; }
bool ParseCommonRec(const nlohmann::json& j, TeachingRecoveredApprovalRecord& r, bool req_cts) { return ReqStr(j, "approval_id", r.approval_id) && ReqStr(j, "operation_id", r.operation_id) && ReqStr(j, "template_id", r.template_id) && ReqStr(j, "world_id", r.world_id) && ReqStr(j, "owner_client_id", r.owner_client_id) && ReqStr(j, "operator_session_id", r.operator_session_id) && ReqStr(j, "draft_sha256", r.draft_sha256) && ReqStr(j, "preview_hash", r.preview_hash) && ReqStr(j, "trajectory_digest_sha256", r.trajectory_digest_sha256) && ReqU64(j, "world_revision", r.world_revision) && ReqU64(j, "draft_revision", r.draft_revision) && ReqU64(j, "mastership_epoch", r.mastership_epoch) && ReqU64(j, "daemon_boot_epoch", r.daemon_boot_epoch) && (!req_cts || ReqU64(j, "committed_at_monotonic_ns", r.committed_at_monotonic_ns)); }
bool CommonFieldsMatch(const nlohmann::json& j, const TeachingRecoveredApprovalRecord& e) { TeachingRecoveredApprovalRecord p{}; return ParseCommonRec(j, p, true) && j.contains("pins") && ParsePinsObj(j["pins"], p.pins) && detail::JournalRecordsBindMatch(p, e) && p.committed_at_monotonic_ns == e.committed_at_monotonic_ns; }
struct ParsedFrame { uint64_t seq = 0ULL, ts_ns = 0ULL; std::string prev_hash, frame_sha, detail_code; JEv ev = JEv::RECOVERY_QUARANTINE; TeachingRecoveredApprovalRecord rec{}; std::vector<std::string> qids; };
JSt ParseFrameLineStrict(std::string_view line, uint64_t exp_seq, std::string_view exp_prev, ParsedFrame& f, std::string& err) {
    f = {}; err.clear();
    if (line.empty() || line.size() > kMaxTeachingJournalFrameBytes) { err = "empty_or_oversized_frame"; return JSt::CORRUPT_JOURNAL; }
    if (detail::ContainsForbiddenSecretKey(line)) { err = "forbidden_secret_key_in_frame"; return JSt::SECRET_LEAK_BLOCKED; }
    std::string canon, cdet, schema, ev_s, fsha;
    if (CanonicalizeTeachingJsonStrict(line, canon, nullptr, &cdet) != TeachingHashStatus::OK) { err = cdet.empty() ? "frame_json_parse_failed" : cdet; return JSt::CORRUPT_JOURNAL; }
    if (line != canon) { err = "non_canonical_frame_bytes"; return JSt::CORRUPT_JOURNAL; }
    const nlohmann::json j = nlohmann::json::parse(canon, nullptr, false);
    if (j.is_discarded() || !j.is_object() || j.size() != 27u) { err = "frame_closed_key_count_invalid"; return JSt::CORRUPT_JOURNAL; }
    if (!ReqStr(j, "schema", schema) || schema != kTeachingJournalFrameSchemaV10 || !ReqStr(j, "frame_sha256", fsha) || !IsValidTeachingSha256Hex64(fsha)) { err = "frame_schema_or_hash_invalid"; return JSt::CHECKSUM_MISMATCH; }
    nlohmann::json uj = j; uj.erase("frame_sha256"); const std::string us = uj.dump(-1, ' ', false, nlohmann::json::error_handler_t::strict);
    if (ComputeSha256Hex(us.data(), us.size()) != fsha) { err = "frame_sha256_mismatch"; return JSt::CHECKSUM_MISMATCH; }
    if (!ReqU64(j, "seq", f.seq) || !ReqStr(j, "prev_frame_sha256", f.prev_hash) || f.seq != exp_seq || f.prev_hash != exp_prev) { err = "frame_seq_or_chain_broken"; return JSt::CHECKSUM_MISMATCH; }
    auto& r = f.rec;
    if (!ReqStr(j, "event_type", ev_s) || !ParseEv(ev_s, f.ev) || !ReqU64(j, "monotonic_ts_ns", f.ts_ns) || !ReqStr(j, "detail_code", f.detail_code) || (!f.detail_code.empty() && !IsSafeTeachingApprovalId(f.detail_code)) ||
        !ParseCommonRec(j, r, false) || !ReqStr(j, "audit_receipt_id", r.audit_receipt_id) || !ReqStr(j, "frozen_record_sha256", r.frozen_record_sha256) || !ReqStr(j, "receipt_sha256", r.receipt_sha256) ||
        !ReqU64(j, "intent_seq", r.intent_seq) || !ReqU64(j, "audit_seq", r.audit_seq) || !j.contains("pins") || !j["pins"].is_object() || !j.contains("quarantined_ids") || !j["quarantined_ids"].is_array() || r.daemon_boot_epoch == 0ULL) { err = "frame_field_validation_failed"; return JSt::CORRUPT_JOURNAL; }
    for (const auto& q : j["quarantined_ids"]) { if (!q.is_string() || !IsSafeTeachingApprovalId(q.get<std::string>())) { err = "invalid_quarantined_id"; return JSt::CORRUPT_JOURNAL; } f.qids.push_back(q.get<std::string>()); }
    if (f.ev == JEv::RECOVERY_QUARANTINE) {
        if (!r.approval_id.empty() || !r.operation_id.empty() || !r.template_id.empty() || !r.world_id.empty() || !r.owner_client_id.empty() || !r.operator_session_id.empty() || !r.draft_sha256.empty() || !r.preview_hash.empty() || !r.trajectory_digest_sha256.empty() || !r.audit_receipt_id.empty() || !r.frozen_record_sha256.empty() || !r.receipt_sha256.empty() || r.world_revision != 0ULL || r.draft_revision != 0ULL || r.mastership_epoch != 0ULL || r.intent_seq != 0ULL || r.audit_seq != 0ULL || !j["pins"].empty()) { err = "recovery_frame_unexpected_tx_fields"; return JSt::CORRUPT_JOURNAL; }
    } else if (!f.qids.empty() || !ParsePinsObj(j["pins"], r.pins) || !detail::AreJournalRecCoreValid(r)) { err = "non_recovery_frame_invalid_fields"; return JSt::CORRUPT_JOURNAL; }
    f.frame_sha = fsha; return JSt::OK;
}
enum class RPhase : uint8_t { BEGIN_ONLY = 0, INTENT_OPEN = 1, AUDIT_WRITTEN = 2, COMMITTED = 3, REJECTED = 4, INVALIDATED = 5, QUARANTINED = 6 };
struct REntry { RPhase ph = RPhase::BEGIN_ONLY; TeachingRecoveredApprovalRecord rec{}; };
bool OpHasOtherActiveOrFinal(const std::map<std::string, REntry>& ents, std::string_view op, std::string_view self_aid) noexcept {
    for (const auto& kv : ents) { if (kv.first != self_aid && kv.second.rec.operation_id == op && (kv.second.ph == RPhase::INTENT_OPEN || kv.second.ph == RPhase::AUDIT_WRITTEN || kv.second.ph == RPhase::COMMITTED || kv.second.ph == RPhase::QUARANTINED)) return true; }
    return false;
}
}  // namespace

namespace detail {
bool BuildSignedJournalFrameLine(uint64_t seq, std::string_view prev_hash, JEv ev, const TeachingRecoveredApprovalRecord& r, uint64_t ts_ns,
                                 std::string_view code, const std::vector<std::string>& qids, std::string& out_line, std::string& out_sha) noexcept {
    out_line.clear(); out_sha.clear();
    try {
        TeachingInvalidationReason ir = TeachingInvalidationReason::NONE; const bool is_rec = (ev == JEv::RECOVERY_QUARANTINE);
        if (seq == 0ULL || !IsValidTeachingSha256Hex64(prev_hash) || r.daemon_boot_epoch == 0ULL || (!code.empty() && !IsSafeTeachingApprovalId(code))) return false;
        if ((ev == JEv::APPROVAL_INVALIDATED && !ParseInv(code, ir)) || (ev == JEv::APPROVAL_REJECTED && (code.empty() || !IsSafeTeachingApprovalId(code)))) return false;
        if (!is_rec && !AreJournalRecCoreValid(r)) return false;
        for (const auto& q : qids) { if (!IsSafeTeachingApprovalId(q)) return false; }
        TeachingRecoveredApprovalRecord empty_rec{}; empty_rec.daemon_boot_epoch = r.daemon_boot_epoch;
        nlohmann::json doc = BuildRecCommonJson(is_rec ? empty_rec : r); doc.erase("committed_at_monotonic_ns");
        if (is_rec) doc["pins"] = nlohmann::json::object();
        doc["audit_receipt_id"] = r.audit_receipt_id; doc["audit_seq"] = r.audit_seq; doc["detail_code"] = std::string(code); doc["event_type"] = ToString(ev);
        doc["frozen_record_sha256"] = r.frozen_record_sha256; doc["intent_seq"] = r.intent_seq; doc["monotonic_ts_ns"] = ts_ns; doc["prev_frame_sha256"] = std::string(prev_hash);
        doc["quarantined_ids"] = qids; doc["receipt_sha256"] = r.receipt_sha256; doc["schema"] = kTeachingJournalFrameSchemaV10; doc["seq"] = seq;
        const std::string uns = doc.dump(-1, ' ', false, nlohmann::json::error_handler_t::strict), sha = ComputeSha256Hex(uns.data(), uns.size());
        if (doc.size() != 26u || !IsValidTeachingSha256Hex64(sha)) return false;
        doc["frame_sha256"] = sha; std::string line = doc.dump(-1, ' ', false, nlohmann::json::error_handler_t::strict); line.push_back('\n');
        if (line.size() > kMaxTeachingJournalFrameBytes || ContainsForbiddenSecretKey(line)) return false;
        out_line = std::move(line); out_sha = sha; return true;
    } catch (...) { out_line.clear(); out_sha.clear(); return false; }
}
JSt VerifyFrozenRecordJsonStrict(std::string_view raw, const TeachingRecoveredApprovalRecord& exp, std::string* d) noexcept {
    try {
        if (ContainsForbiddenSecretKey(raw)) { SetJournalDetailNoexcept(d, "forbidden_secret_key_in_frozen"); return JSt::SECRET_LEAK_BLOCKED; }
        std::string canon, cdet, schema;
        if (CanonicalizeTeachingJsonStrict(raw, canon, nullptr, &cdet) != TeachingHashStatus::OK) { SetJournalDetailNoexcept(d, cdet); return JSt::CORRUPT_JOURNAL; }
        const nlohmann::json j = nlohmann::json::parse(canon, nullptr, false);
        if (j.is_discarded() || !j.is_object() || !ReqStr(j, "schema", schema)) { SetJournalDetailNoexcept(d, "frozen_schema_missing"); return JSt::CORRUPT_JOURNAL; }
        if (schema == kSkillTemplateSchemaV11) {
            SkillTemplateRecord tpl{}; std::string pdet;
            if (ParseTeachingManifestV11RecordJson(raw, exp.template_id, tpl, &pdet) != TemplateGateStatus::OK || tpl.status != SkillTemplateStatus::APPROVED_FROZEN || !tpl.manifest.teaching_pins.has_value() || VerifyTeachingExecutionPinsMatch(*tpl.manifest.teaching_pins, exp.pins, nullptr) != TeachingHashStatus::OK) { SetJournalDetailNoexcept(d, pdet.empty() ? "frozen_v11_verify_failed" : pdet); return JSt::CHECKSUM_MISMATCH; }
            return JSt::OK;
        }
        if (schema == kTeachingApprovedRecordSchemaV10 && j.size() == 16u && CommonFieldsMatch(j, exp)) return JSt::OK;
        SetJournalDetailNoexcept(d, "frozen_record_schema_or_binding_mismatch"); return JSt::CHECKSUM_MISMATCH;
    } catch (...) { SetJournalDetailNoexcept(d, "verify_frozen_exception"); return JSt::CORRUPT_JOURNAL; }
}
JSt VerifyApprovalReceiptJsonStrict(std::string_view raw, const TeachingRecoveredApprovalRecord& exp, std::string* d) noexcept {
    try {
        if (ContainsForbiddenSecretKey(raw)) { SetJournalDetailNoexcept(d, "forbidden_secret_key_in_receipt"); return JSt::SECRET_LEAK_BLOCKED; }
        std::string canon, cdet, schema, rid, fsha;
        if (CanonicalizeTeachingJsonStrict(raw, canon, nullptr, &cdet) != TeachingHashStatus::OK) { SetJournalDetailNoexcept(d, cdet); return JSt::CORRUPT_JOURNAL; }
        const nlohmann::json j = nlohmann::json::parse(canon, nullptr, false);
        if (j.is_discarded() || !j.is_object() || j.size() != 18u || !ReqStr(j, "schema", schema) || schema != kTeachingApprovalReceiptSchemaV10 || !ReqStr(j, "audit_receipt_id", rid) || rid != exp.audit_receipt_id || !ReqStr(j, "frozen_record_sha256", fsha) || fsha != exp.frozen_record_sha256 || !CommonFieldsMatch(j, exp)) { SetJournalDetailNoexcept(d, "receipt_schema_or_binding_mismatch"); return JSt::CHECKSUM_MISMATCH; }
        return JSt::OK;
    } catch (...) { SetJournalDetailNoexcept(d, "verify_receipt_exception"); return JSt::CORRUPT_JOURNAL; }
}
JSt RunTeachingJournalRecovery(const std::filesystem::path& jdir, ITeachingJournalStorageOps& ops, uint64_t boot,
                               std::vector<TeachingRecoveredApprovalRecord>& out_recs, TeachingJournalRecoveryReport& rep, std::string* out_det) noexcept {
    out_recs.clear(); rep = {}; rep.auto_replay_authorized = false;
    auto fail = [&](JSt st, std::string_view m) noexcept { out_recs.clear(); rep.status = st; rep.recovery_required = true; rep.auto_replay_authorized = false; rep.journal_corrupt = (st == JSt::CORRUPT_JOURNAL || st == JSt::CHECKSUM_MISMATCH || st == JSt::SECRET_LEAK_BLOCKED); SetJournalDetailNoexcept(&rep.detail, m); SetJournalDetailNoexcept(out_det, m); return st; };
    try {
        const auto jpath = jdir / "approval_journal.jsonl", fdir = jdir / "frozen", rdir = jdir / "receipts", qdir = jdir / "quarantine";
        if (!IsPathSafeNonSymlink(jdir, true, true) || !IsPathSafeNonSymlink(jpath, false, true) || !IsPathSafeNonSymlink(fdir, true, true) || !IsPathSafeNonSymlink(rdir, true, true) || !IsPathSafeNonSymlink(qdir, true, true)) return fail(JSt::CORRUPT_JOURNAL, "journal_layout_symlink_or_type_error");
        std::string raw_j, idet; const auto rst = ops.ReadRegularFile(jpath, kMaxTeachingJournalFileBytes, raw_j, &idet);
        if (rst != JSt::OK && rst != JSt::NOT_FOUND) return fail(rst, idet.empty() ? "read_journal_failed" : idet);
        if (raw_j.size() >= 3u && static_cast<unsigned char>(raw_j[0]) == 0xEFu && static_cast<unsigned char>(raw_j[1]) == 0xBBu && static_cast<unsigned char>(raw_j[2]) == 0xBFu) return fail(JSt::CORRUPT_JOURNAL, "journal_utf8_bom_forbidden");
        if (raw_j.find('\0') != std::string::npos) return fail(JSt::CORRUPT_JOURNAL, "journal_nul_byte_forbidden");
        std::vector<std::tuple<std::size_t, std::size_t, bool>> lines;
        for (std::size_t p = 0u; p < raw_j.size();) { const std::size_t nl = raw_j.find('\n', p); if (nl == std::string::npos) { lines.emplace_back(p, raw_j.size() - p, false); break; } lines.emplace_back(p, nl - p, true); p = nl + 1u; }
        if (lines.size() > kMaxTeachingJournalFrames) return fail(JSt::CORRUPT_JOURNAL, "journal_exceeds_max_frames");
        std::vector<std::string> order; std::map<std::string, REntry> ents; uint64_t seq = 1ULL; std::string prev_h = kTeachingJournalGenesisHash64; std::size_t pfx_end = 0u; bool torn = false;
        for (std::size_t i = 0u; i < lines.size(); ++i) {
            const auto [off, len, has_nl] = lines[i]; if (!has_nl) { torn = true; break; }
            std::string_view sv(raw_j.data() + off, len); if (!sv.empty() && sv.back() == '\r') sv.remove_suffix(1u);
            ParsedFrame f{}; std::string ferr; if (const auto pst = ParseFrameLineStrict(sv, seq, prev_h, f, ferr); pst != JSt::OK) return fail(pst, ferr);
            if (f.ev == JEv::RECOVERY_QUARANTINE) {
                for (const auto& qid : f.qids) if (auto it = ents.find(qid); it != ents.end()) {
                    if (it->second.ph == RPhase::COMMITTED) return fail(JSt::CORRUPT_JOURNAL, "recovery_quarantine_targets_committed");
                    if (it->second.ph == RPhase::INTENT_OPEN || it->second.ph == RPhase::AUDIT_WRITTEN) { it->second.ph = RPhase::QUARANTINED; it->second.rec.state = RSt::QUARANTINED_INCOMPLETE; it->second.rec.quarantine_reason = "previously_quarantined"; }
                }
            } else {
                const std::string& aid = f.rec.approval_id; auto it = ents.find(aid);
                if (f.ev == JEv::APPROVAL_BEGIN) {
                    if (it != ents.end() || !f.rec.audit_receipt_id.empty() || !f.rec.frozen_record_sha256.empty() || !f.rec.receipt_sha256.empty() || f.rec.intent_seq != 0ULL || f.rec.audit_seq != 0ULL) return fail(JSt::CORRUPT_JOURNAL, "duplicate_or_malformed_approval_begin");
                    order.push_back(aid); ents.emplace(aid, REntry{RPhase::BEGIN_ONLY, f.rec});
                } else if (f.ev == JEv::APPROVAL_COMMIT_INTENT) {
                    if (f.ts_ns == 0ULL || f.rec.audit_seq != 0ULL || !IsSafeTeachingApprovalId(f.rec.audit_receipt_id) || !IsValidTeachingSha256Hex64(f.rec.frozen_record_sha256) || !IsValidTeachingSha256Hex64(f.rec.receipt_sha256) || f.rec.intent_seq != f.seq || OpHasOtherActiveOrFinal(ents, f.rec.operation_id, aid)) return fail(JSt::CORRUPT_JOURNAL, "malformed_or_duplicate_commit_intent");
                    if (it == ents.end()) { order.push_back(aid); REntry e{RPhase::INTENT_OPEN, f.rec}; e.rec.committed_at_monotonic_ns = f.ts_ns; ents.emplace(aid, std::move(e)); }
                    else if (it->second.ph == RPhase::BEGIN_ONLY && JournalRecordsBindMatch(it->second.rec, f.rec)) { it->second.ph = RPhase::INTENT_OPEN; it->second.rec = f.rec; it->second.rec.committed_at_monotonic_ns = f.ts_ns; }
                    else return fail(JSt::CORRUPT_JOURNAL, "illegal_commit_intent_transition");
                } else if (f.ev == JEv::APPROVAL_AUDIT) {
                    if (it == ents.end() || it->second.ph != RPhase::INTENT_OPEN || !JournalRecordsBindMatch(it->second.rec, f.rec) || f.rec.intent_seq != it->second.rec.intent_seq || f.rec.audit_seq != f.seq || f.rec.audit_receipt_id != it->second.rec.audit_receipt_id || f.rec.frozen_record_sha256 != it->second.rec.frozen_record_sha256 || f.rec.receipt_sha256 != it->second.rec.receipt_sha256 || f.ts_ns != it->second.rec.committed_at_monotonic_ns) return fail(JSt::CORRUPT_JOURNAL, "illegal_audit_transition");
                    it->second.ph = RPhase::AUDIT_WRITTEN; it->second.rec.audit_seq = f.seq;
                } else if (f.ev == JEv::APPROVAL_COMMITTED) {
                    if (f.ts_ns == 0ULL || it == ents.end() || it->second.ph != RPhase::AUDIT_WRITTEN || !JournalRecordsBindMatch(it->second.rec, f.rec) || f.rec.intent_seq != it->second.rec.intent_seq || f.rec.audit_seq != it->second.rec.audit_seq || f.rec.audit_receipt_id != it->second.rec.audit_receipt_id || f.rec.frozen_record_sha256 != it->second.rec.frozen_record_sha256 || f.rec.receipt_sha256 != it->second.rec.receipt_sha256 || f.ts_ns != it->second.rec.committed_at_monotonic_ns || OpHasOtherActiveOrFinal(ents, f.rec.operation_id, aid)) return fail(JSt::CORRUPT_JOURNAL, "illegal_committed_transition");
                    it->second.ph = RPhase::COMMITTED; it->second.rec.committed_seq = f.seq; it->second.rec.committed_at_monotonic_ns = f.ts_ns; it->second.rec.state = RSt::COMMITTED;
                } else if (f.ev == JEv::APPROVAL_REJECTED) {
                    if (!IsSafeTeachingApprovalId(f.detail_code)) return fail(JSt::CORRUPT_JOURNAL, "invalid_reject_detail_code");
                    if (it == ents.end()) { order.push_back(aid); REntry e{RPhase::REJECTED, f.rec}; e.rec.state = RSt::REJECTED; e.rec.reject_reason_code = f.detail_code; ents.emplace(aid, std::move(e)); }
                    else if (it->second.ph == RPhase::BEGIN_ONLY && JournalRecordsBindMatch(it->second.rec, f.rec)) { it->second.ph = RPhase::REJECTED; it->second.rec.state = RSt::REJECTED; it->second.rec.reject_reason_code = f.detail_code; }
                    else return fail(JSt::CORRUPT_JOURNAL, "illegal_rejected_transition");
                } else if (f.ev == JEv::APPROVAL_INVALIDATED) {
                    TeachingInvalidationReason ir = TeachingInvalidationReason::NONE;
                    if (!ParseInv(f.detail_code, ir) || it == ents.end() || !JournalRecordsBindMatch(it->second.rec, f.rec) || (it->second.ph != RPhase::BEGIN_ONLY && it->second.ph != RPhase::COMMITTED)) return fail(JSt::CORRUPT_JOURNAL, "illegal_invalidated_transition");
                    it->second.ph = RPhase::INVALIDATED; it->second.rec.state = RSt::INVALIDATED; it->second.rec.invalidation_reason = ir;
                }
            }
            pfx_end = off + len + 1u; prev_h = f.frame_sha; ++seq; ++rep.valid_frames_count;
        }
        std::set<std::string> vcomm, comm_ops; std::vector<std::string> newly_q;
        for (const auto& aid : order) {
            auto& e = ents.at(aid); e.rec.auto_replay_authorized = false; e.rec.live_permission_valid = false;
            if (e.ph == RPhase::COMMITTED) {
                if (!comm_ops.insert(e.rec.operation_id).second) return fail(JSt::CORRUPT_JOURNAL, "duplicate_committed_operation_id");
                std::string fb, rb, vd;
                if (ops.ReadRegularFile(fdir / (aid + ".frozen.json"), kMaxCanonicalJsonBytes, fb, &vd) != JSt::OK || ops.ReadRegularFile(rdir / (aid + ".receipt.json"), kMaxCanonicalJsonBytes, rb, &vd) != JSt::OK || ComputeSha256Hex(fb.data(), fb.size()) != e.rec.frozen_record_sha256 || ComputeSha256Hex(rb.data(), rb.size()) != e.rec.receipt_sha256 || VerifyFrozenRecordJsonStrict(fb, e.rec, &vd) != JSt::OK || VerifyApprovalReceiptJsonStrict(rb, e.rec, &vd) != JSt::OK)
                    return fail(JSt::CHECKSUM_MISMATCH, vd.empty() ? "committed_artifact_missing_or_tampered" : vd);
                vcomm.insert(aid); ++rep.committed_count;
            } else if (e.ph == RPhase::INTENT_OPEN || e.ph == RPhase::AUDIT_WRITTEN) {
                e.ph = RPhase::QUARANTINED; e.rec.state = RSt::QUARANTINED_INCOMPLETE; e.rec.quarantine_reason = "missing_committed_marker"; newly_q.push_back(aid); std::string qd;
                if (ops.MoveToQuarantine(fdir / (aid + ".frozen.json"), qdir / (aid + ".incomplete.frozen.json"), &qd) == JSt::OK) ++rep.orphan_files_quarantined;
                if (ops.MoveToQuarantine(rdir / (aid + ".receipt.json"), qdir / (aid + ".incomplete.receipt.json"), &qd) == JSt::OK) ++rep.orphan_files_quarantined;
            } else if (e.ph == RPhase::BEGIN_ONLY) { e.ph = RPhase::INVALIDATED; e.rec.state = RSt::INVALIDATED; e.rec.invalidation_reason = TeachingInvalidationReason::DAEMON_RESTART; }
            if (e.rec.state == RSt::INVALIDATED) ++rep.invalidated_count;
            else if (e.rec.state == RSt::REJECTED) ++rep.rejected_count;
            else if (e.rec.state == RSt::QUARANTINED_INCOMPLETE || e.rec.state == RSt::QUARANTINED_CORRUPT) {
                ++rep.quarantined_count; rep.quarantined_approval_ids.push_back(e.rec.approval_id);
                if (std::find(rep.quarantined_operation_ids.begin(), rep.quarantined_operation_ids.end(), e.rec.operation_id) == rep.quarantined_operation_ids.end()) rep.quarantined_operation_ids.push_back(e.rec.operation_id);
            }
            out_recs.push_back(e.rec);
        }
        auto sweep = [&](const std::filesystem::path& dir, const char* pfx, std::string_view ext, bool root_tmp) -> JSt {
            std::error_code ec; if (!std::filesystem::exists(dir, ec)) return ec ? JSt::IO_ERROR : JSt::OK;
            std::vector<std::filesystem::path> entries;
            for (auto it = std::filesystem::directory_iterator(dir, ec); !ec && it != std::filesystem::directory_iterator{}; it.increment(ec)) entries.push_back(it->path());
            if (ec) return JSt::IO_ERROR;
            std::sort(entries.begin(), entries.end());
            for (const auto& ep : entries) {
                const std::string fn = ep.filename().u8string();
                if (root_tmp && fn.rfind("approval_journal.jsonl.tmp.", 0u) != 0u) continue;
                if (!IsPathSafeNonSymlink(ep, false, false)) return JSt::CORRUPT_JOURNAL;
                const bool keep = !root_tmp && fn.size() > ext.size() && fn.compare(fn.size() - ext.size(), ext.size(), ext) == 0 && vcomm.count(fn.substr(0u, fn.size() - ext.size())) > 0u;
                if (!keep) { std::string qd; if (const auto ms = ops.MoveToQuarantine(ep, qdir / (std::string(pfx) + fn), &qd); ms != JSt::OK) return ms; ++rep.orphan_files_quarantined; }
            }
            return JSt::OK;
        };
        if (const auto s0 = sweep(jdir, "orphan_journal_tmp_", "", true); s0 != JSt::OK) return fail(s0, "sweep_root_tmp_failed");
        if (const auto s1 = sweep(fdir, "orphan_frozen_", ".frozen.json", false); s1 != JSt::OK) return fail(s1, "sweep_frozen_failed");
        if (const auto s2 = sweep(rdir, "orphan_receipt_", ".receipt.json", false); s2 != JSt::OK) return fail(s2, "sweep_receipt_failed");
        rep.had_torn_tail = torn; const bool act = torn || !newly_q.empty() || rep.orphan_files_quarantined > 0u;
        if (act) {
            if (seq > kMaxTeachingJournalFrames) return fail(JSt::CORRUPT_JOURNAL, "journal_max_frames_reached_during_recovery");
            TeachingRecoveredApprovalRecord qrec{}; qrec.daemon_boot_epoch = boot; std::string ql, qh;
            const char* qcode = torn ? "torn_tail_quarantined" : (!newly_q.empty() ? "incomplete_intent_quarantined" : "orphan_files_quarantined");
            if (!BuildSignedJournalFrameLine(seq, prev_h, JEv::RECOVERY_QUARANTINE, qrec, 0ULL, qcode, newly_q, ql, qh)) return fail(JSt::INTERNAL_ERROR, "build_recovery_frame_failed");
            if (torn) {
                const std::string qn = "corrupt_tail_seq" + std::to_string(seq - 1ULL) + "_" + ComputeSha256Hex(raw_j.data(), raw_j.size()).substr(0u, 8u) + ".jsonl";
                if (const auto bs = ops.WriteAtomicAndSync(JSg::QUARANTINE_MOVE, qdir / qn, raw_j, &idet); bs != JSt::OK) return fail(bs, idet.empty() ? "preserve_torn_journal_failed" : idet);
                std::string reb = raw_j.substr(0u, pfx_end); reb += ql;
                if (const auto ws = ops.WriteAtomicAndSync(JSg::RECOVERY_ROTATE, jpath, reb, &idet); ws != JSt::OK) return fail(ws, idet.empty() ? "rotate_journal_failed" : idet);
            } else if (const auto as = ops.AppendAndSync(JSg::RECOVERY_ROTATE, jpath, ql, &idet); as != JSt::OK) return fail(as, idet.empty() ? "append_recovery_frame_failed" : idet);
            prev_h = qh; ++seq; ++rep.valid_frames_count;
        }
        rep.last_valid_seq = seq - 1ULL; rep.last_valid_frame_sha256 = prev_h; rep.journal_corrupt = false; rep.recovery_required = act;
        rep.status = act ? JSt::RECOVERY_REQUIRED : JSt::OK; rep.detail = act ? "recovery_quarantined_incomplete_or_torn_state" : "OK";
        SetJournalDetailNoexcept(out_det, rep.detail); return rep.status;
    } catch (...) { return fail(JSt::INTERNAL_ERROR, "recovery_exception"); }
}
}  // namespace detail
}  // namespace robotcontroller::planning

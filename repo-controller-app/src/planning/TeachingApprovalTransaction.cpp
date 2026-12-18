// Non-RT Server-Side Teaching Approval Transaction Manager (AI-TEACH-01-SH09, R3).
// D2-A: 256-bit CSPRNG one-time challenge (never stored plaintext), domain-separated SHA-256, TTL <= 120s.
// D3-A: 2-phase mutex-protected CAS + unlocked ITeachingApprovalCommitSink hook for SH10 atomic journal.
#include "robotcontroller/planning/TeachingApprovalTransaction.hpp"
#include "robotcontroller/ipc/ControlAuthorityManager.hpp"
#include "robotcontroller/planning/CellSafetyPayloadAndBundle.hpp"
#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <mutex>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace robotcontroller::planning {
namespace detail {
void SetApprovalDetailNoexcept(std::string* out, std::string_view msg) noexcept;
bool IsCallerPrincipalValidBasic(const TeachingApprovalLiveSnapshot& live, std::string* out_detail) noexcept;
bool ComputeApprovalChallengeDigest(std::string_view approval_id, std::string_view operation_id, std::string_view operator_session_id,
                                    std::string_view challenge, std::string& out_hex) noexcept;
TeachingApprovalStatus EvaluateRejectAuthorityGuards(const TeachingApprovalTransaction& tx, const TeachingApprovalRejectRequest& req,
                                                     const TeachingApprovalLiveSnapshot& live, TeachingInvalidationReason* out_invalidation,
                                                     std::string* out_detail) noexcept;
bool IsLiveTeachingJournalSink(ITeachingApprovalCommitSink* sink) noexcept;
void DropJournalExpiredBegin(ITeachingApprovalCommitSink* sink, std::string_view approval_id) noexcept;
TeachingApprovalStatus CheckJournalReadyForTxOp(ITeachingApprovalCommitSink* sink, std::string_view operation_id, bool check_op_conflict, std::string* out_detail) noexcept;
TeachingApprovalStatus RecordJournalBeginFromTx(ITeachingApprovalCommitSink* sink, const TeachingApprovalTransaction& tx, std::string* out_detail) noexcept;
TeachingApprovalStatus PersistJournalCommitFromTx(ITeachingApprovalCommitSink* sink, const TeachingApprovalTransaction& tx, const SkillTemplateRecord* tpl,
                                                  std::string& out_receipt_id, std::string* out_detail) noexcept;
TeachingApprovalStatus RecordJournalRejectFromTx(ITeachingApprovalCommitSink* sink, const TeachingApprovalTransaction& tx, std::string* out_detail) noexcept;
void RecordJournalInvalidationBestEffort(ITeachingApprovalCommitSink* sink, const TeachingApprovalTransaction& tx, uint64_t now_monotonic_ns) noexcept;
}  // namespace detail

namespace {
struct StrWiper { std::string& s; ~StrWiper() noexcept { ipc::RoleAuthStore::WipeString(s); } };
template <typename T>
bool AliasesObject(const void* ptr, const T& obj) noexcept {
    if (ptr == nullptr) return false;
    const void* beg = static_cast<const void*>(&obj);
    const void* end = static_cast<const void*>(reinterpret_cast<const char*>(&obj) + sizeof(T));
    return std::less_equal<const void*>{}(beg, ptr) && std::less<const void*>{}(ptr, end);
}
TeachingInvalidationReason SanitizeReason(TeachingInvalidationReason r) noexcept {
    const auto v = static_cast<uint8_t>(r);
    return (v >= 1u && v <= static_cast<uint8_t>(TeachingInvalidationReason::PERSISTENCE_ERROR)) ? r : TeachingInvalidationReason::SAFETY_FAULT;
}
bool AlwaysInvalidatesApproved(TeachingInvalidationReason r) noexcept {
    return r == TeachingInvalidationReason::ESTOP_ASSERTED || r == TeachingInvalidationReason::SAFETY_FAULT || r == TeachingInvalidationReason::DAEMON_RESTART;
}
TeachingApprovalStatus MapCommitInvalidationStatus(TeachingInvalidationReason r) noexcept {
    switch (r) {
        case TeachingInvalidationReason::ESTOP_ASSERTED:
        case TeachingInvalidationReason::SAFETY_FAULT: return TeachingApprovalStatus::SAFETY_INTERLOCK_BLOCKED;
        case TeachingInvalidationReason::LEASE_EXPIRED:
        case TeachingInvalidationReason::LEASE_RELEASED:
        case TeachingInvalidationReason::LEASE_TAKEOVER: return TeachingApprovalStatus::MASTERSHIP_REQUIRED;
        case TeachingInvalidationReason::DAEMON_RESTART: return TeachingApprovalStatus::BOOT_EPOCH_MISMATCH;
        case TeachingInvalidationReason::MODE_CHANGED: return TeachingApprovalStatus::MODE_FORBIDDEN;
        case TeachingInvalidationReason::ROLE_CHANGED: return TeachingApprovalStatus::ROLE_FORBIDDEN;
        case TeachingInvalidationReason::WORLD_OR_PIN_DRIFT: return TeachingApprovalStatus::PREVIEW_INVALID_OR_DRIFT;
        default: return TeachingApprovalStatus::ILLEGAL_STATE_TRANSITION;
    }
}
bool GenerateCsprngHex64(std::string& out_hex64) noexcept {
    ipc::RoleAuthStore::WipeString(out_hex64);
    try {
        std::string lo, hi, combined; StrWiper w1{lo}, w2{hi}, w3{combined};
        if (!ipc::ControlAuthorityManager::GenerateCsprngTokenHex32(lo) || !ipc::ControlAuthorityManager::GenerateCsprngTokenHex32(hi) || lo.size() != 32u || hi.size() != 32u) return false;
        combined.reserve(64u); combined += lo; combined += hi;
        if (!IsValidTeachingSha256Hex64(combined)) return false;
        out_hex64 = std::move(combined); return true;
    } catch (...) { ipc::RoleAuthStore::WipeString(out_hex64); return false; }
}
bool GenerateServerApprovalId(std::string& out_id) noexcept {
    out_id.clear();
    try {
        std::string tok; StrWiper w_tok{tok};
        if (!ipc::ControlAuthorityManager::GenerateCsprngTokenHex32(tok) || tok.size() != 32u) return false;
        std::string id; id.reserve(37u); id += "appr_"; id += tok;
        if (!IsSafeTeachingApprovalId(id)) return false;
        out_id = std::move(id); return true;
    } catch (...) { out_id.clear(); return false; }
}
bool BuildDefaultAuditReceiptId(const TeachingApprovalTransaction& tx, uint64_t commit_ts_ns, std::string& out_receipt) noexcept {
    out_receipt.clear();
    try {
        std::string pre = "teaching-approval-receipt/1.0|";
        pre += tx.approval_id; pre.push_back('|'); pre += tx.operation_id; pre.push_back('|'); pre += tx.preview_hash;
        pre.push_back('|'); pre += std::to_string(tx.draft_revision); pre.push_back('|'); pre += std::to_string(commit_ts_ns);
        const std::string sha = ComputeSha256Hex(pre.data(), pre.size());
        if (!IsValidTeachingSha256Hex64(sha)) return false;
        out_receipt.assign("rcpt_"); out_receipt.append(sha.data(), 32u);
        return IsSafeTeachingApprovalId(out_receipt);
    } catch (...) { out_receipt.clear(); return false; }
}
struct PostUnlockSync {
    ITeachingApprovalCommitSink* s = nullptr; std::vector<std::string> exp; std::vector<TeachingApprovalTransaction> inv; uint64_t ts = 0ULL;
    void Flush() noexcept { for (const auto& id : exp) detail::DropJournalExpiredBegin(s, id); exp.clear(); for (const auto& r : inv) detail::RecordJournalInvalidationBestEffort(s, r, ts); inv.clear(); }
    ~PostUnlockSync() noexcept { Flush(); }
};
bool IsEvictableTerminal(TeachingApprovalState s) noexcept {
    return s == TeachingApprovalState::REJECTED || s == TeachingApprovalState::EXPIRED || s == TeachingApprovalState::INVALIDATED;
}
}  // namespace

struct TeachingApprovalTransactionManager::Impl {
    explicit Impl(ITeachingApprovalCommitSink* sink) noexcept : commit_sink(sink) {}
    mutable std::mutex mtx;
    ITeachingApprovalCommitSink* const commit_sink = nullptr;
    uint64_t last_observed_now_ns = 0ULL;
    struct PendingBegin { std::string aid, op; uint64_t exp = 0ULL; bool inv = false; TeachingInvalidationReason rsn = TeachingInvalidationReason::NONE; };
    std::deque<TeachingApprovalTransaction> records; std::vector<PendingBegin> pending_begins; std::vector<std::string> pending_rejects;
    bool IsPendingRejectLocked(std::string_view id) const noexcept { for (const auto& x : pending_rejects) { if (x == id) return true; } return false; }
    bool HasPendingBeginIdLocked(std::string_view id) const noexcept { for (const auto& p : pending_begins) { if (p.aid == id) return true; } return false; }
    bool AdvanceClockLocked(uint64_t now_ns) noexcept { if (now_ns == 0ULL || now_ns < last_observed_now_ns) return false; last_observed_now_ns = now_ns; return true; }
    std::size_t ExpireStaleLocked(uint64_t now_ns, std::vector<std::string>* out_exp = nullptr) noexcept {
        std::size_t n = 0u;
        for (auto& r : records) if (r.state == TeachingApprovalState::REVIEW_OPEN && !IsPendingRejectLocked(r.approval_id) && now_ns >= r.expires_at_monotonic_ns) { r.state = TeachingApprovalState::EXPIRED; r.challenge_consumed = true; ++n; if (out_exp != nullptr) { try { out_exp->push_back(r.approval_id); } catch (...) {} } }
        return n;
    }
    TeachingApprovalTransaction* FindByIdLocked(std::string_view id) noexcept { for (auto& r : records) if (r.approval_id == id) return &r; return nullptr; }
    bool HasActiveOrApprovedLocked(std::string_view op) const noexcept {
        for (const auto& r : records) if (r.operation_id == op && (r.state == TeachingApprovalState::REVIEW_OPEN || r.state == TeachingApprovalState::COMMITTING || r.state == TeachingApprovalState::APPROVED)) return true;
        for (const auto& p : pending_begins) if (!p.inv && p.op == op) return true;
        return false;
    }
    std::size_t CountInFlightLocked() const noexcept {
        std::size_t n = 0u; for (const auto& r : records) if (r.state == TeachingApprovalState::REVIEW_OPEN || r.state == TeachingApprovalState::COMMITTING) ++n;
        for (const auto& p : pending_begins) if (!p.inv) ++n;
        return n;
    }
    bool EnsureRetentionLocked() noexcept {
        if (records.size() < kMaxRetainedTeachingApprovals) return true;
        for (auto it = records.begin(); it != records.end(); ++it) if (IsEvictableTerminal(it->state)) { records.erase(it); return true; }
        return false;
    }
    std::size_t InvalidateMatchingLocked(std::string_view op_filter, bool filter_op, TeachingInvalidationReason reason, uint64_t now_ns, bool include_approved,
                                         std::vector<TeachingApprovalTransaction>* out_invalidated = nullptr, std::vector<std::string>* out_exp = nullptr) noexcept {
        if (now_ns > 0ULL && now_ns >= last_observed_now_ns) { last_observed_now_ns = now_ns; ExpireStaleLocked(now_ns, out_exp); }
        const auto eff = SanitizeReason(reason); const bool eff_inc = include_approved || AlwaysInvalidatesApproved(eff);
        std::size_t n = 0u;
        for (auto& p : pending_begins) if (!p.inv && (!filter_op || p.op == op_filter)) { p.inv = true; p.rsn = eff; ++n; }
        for (auto& r : records) {
            if (filter_op && r.operation_id != op_filter) continue;
            if (r.state == TeachingApprovalState::REVIEW_OPEN || r.state == TeachingApprovalState::COMMITTING || (eff_inc && r.state == TeachingApprovalState::APPROVED)) {
                if (r.state == TeachingApprovalState::COMMITTING) r.committed_at_monotonic_ns = 0ULL;
                r.state = TeachingApprovalState::INVALIDATED; r.invalidation_reason = eff; r.challenge_consumed = true; ++n;
                if (out_invalidated != nullptr) { try { out_invalidated->push_back(r); } catch (...) {} }
            }
        }
        return n;
    }
};

TeachingApprovalTransactionManager::TeachingApprovalTransactionManager(ITeachingApprovalCommitSink* commit_sink) : impl_(std::make_unique<Impl>(commit_sink)) {}
TeachingApprovalTransactionManager::~TeachingApprovalTransactionManager() noexcept = default;

TeachingApprovalStatus TeachingApprovalTransactionManager::BeginApproval(
    const TeachingApprovalBeginRequest& req, const TeachingApprovalLiveSnapshot& live, TeachingApprovalBeginResult& out_result, std::string* out_detail) noexcept {
    auto fail_begin = [&](TeachingApprovalStatus st, std::string_view det) noexcept {
        ipc::RoleAuthStore::WipeString(out_result.one_time_challenge); out_result.transaction = TeachingApprovalTransaction{};
        if (!AliasesObject(out_detail, out_result)) detail::SetApprovalDetailNoexcept(out_detail, det);
        return st;
    };
    try {
        const TeachingApprovalBeginRequest req_copy = req; const TeachingApprovalLiveSnapshot live_copy = live;
        ipc::RoleAuthStore::WipeString(out_result.one_time_challenge); out_result.transaction = TeachingApprovalTransaction{};
        std::string guard_det;
        if (const auto gst = EvaluateTeachingApprovalBeginGuards(req_copy, live_copy, &guard_det); gst != TeachingApprovalStatus::OK) return fail_begin(gst, guard_det);
        if (const auto jpre = detail::CheckJournalReadyForTxOp(impl_->commit_sink, req_copy.operation_id, true, &guard_det); jpre != TeachingApprovalStatus::OK) return fail_begin(jpre, guard_det);
        PostUnlockSync post{impl_->commit_sink, {}, {}, live_copy.now_monotonic_ns};
        const bool live_j = detail::IsLiveTeachingJournalSink(impl_->commit_sink);
        std::unique_lock<std::mutex> lk(impl_->mtx);
        if (!impl_->AdvanceClockLocked(live_copy.now_monotonic_ns)) return fail_begin(TeachingApprovalStatus::INTERNAL_ERROR, "monotonic_clock_regression");
        impl_->ExpireStaleLocked(live_copy.now_monotonic_ns, live_j ? &post.exp : nullptr);
        if (impl_->HasActiveOrApprovedLocked(req_copy.operation_id)) return fail_begin(TeachingApprovalStatus::REVISION_CAS_CONFLICT, "active_or_committed_approval_exists_for_operation");
        if (impl_->CountInFlightLocked() >= kMaxActiveTeachingApprovals) return fail_begin(TeachingApprovalStatus::REVISION_CAS_CONFLICT, "max_active_approvals_reached");
        if (!impl_->EnsureRetentionLocked()) return fail_begin(TeachingApprovalStatus::REVISION_CAS_CONFLICT, "approval_retention_capacity_exhausted");
        std::string approval_id;
        for (int tries = 0; tries < 4; ++tries) {
            if (!GenerateServerApprovalId(approval_id)) return fail_begin(TeachingApprovalStatus::INTERNAL_ERROR, "csprng_approval_id_failed");
            if (impl_->FindByIdLocked(approval_id) == nullptr && !impl_->HasPendingBeginIdLocked(approval_id)) break;
            approval_id.clear();
        }
        if (approval_id.empty()) return fail_begin(TeachingApprovalStatus::INTERNAL_ERROR, "approval_id_collision");
        std::string challenge, challenge_digest; StrWiper wipe_ch{challenge};
        if (!GenerateCsprngHex64(challenge)) return fail_begin(TeachingApprovalStatus::INTERNAL_ERROR, "csprng_challenge_failed");
        if (!detail::ComputeApprovalChallengeDigest(approval_id, req_copy.operation_id, live_copy.operator_session_id, challenge, challenge_digest))
            return fail_begin(TeachingApprovalStatus::INTERNAL_ERROR, "challenge_digest_compute_failed");
        TeachingApprovalTransaction tx{};
        tx.approval_id = std::move(approval_id); tx.operation_id = req_copy.operation_id; tx.template_id = req_copy.template_id;
        tx.draft_sha256 = req_copy.draft_sha256; tx.preview_hash = req_copy.preview_hash;
        tx.scene_geometry_hash = req_copy.expected_pins.scene_geometry_hash; tx.recipe_content_hash = req_copy.expected_pins.recipe_content_hash;
        tx.trajectory_digest_sha256 = req_copy.trajectory_digest_sha256; tx.world_id = req_copy.world_id;
        tx.world_revision = req_copy.world_revision; tx.draft_revision = req_copy.draft_revision;
        tx.mastership_epoch = live_copy.mastership_epoch; tx.daemon_boot_epoch = live_copy.daemon_boot_epoch;
        tx.created_at_monotonic_ns = live_copy.now_monotonic_ns; tx.expires_at_monotonic_ns = live_copy.now_monotonic_ns + req_copy.requested_ttl_ns;
        tx.operator_session_id = live_copy.operator_session_id; tx.owner_client_id = live_copy.authenticated_client_id;
        tx.challenge_digest = std::move(challenge_digest); tx.pins = req_copy.expected_pins;
        tx.state = TeachingApprovalState::REVIEW_OPEN; tx.challenge_consumed = false; tx.failed_challenge_attempts = 0u; tx.invalidation_reason = TeachingInvalidationReason::NONE;
        TeachingApprovalTransaction out_tx_copy = tx;
        if (live_j) {
            impl_->pending_begins.push_back({tx.approval_id, tx.operation_id, tx.expires_at_monotonic_ns, false, TeachingInvalidationReason::NONE});
            lk.unlock(); post.Flush();
            std::string jdet; const auto jst = detail::RecordJournalBeginFromTx(impl_->commit_sink, out_tx_copy, &jdet);
            lk.lock(); Impl::PendingBegin pb{}; bool found_pb = false;
            for (auto it = impl_->pending_begins.begin(); it != impl_->pending_begins.end(); ++it) { if (it->aid == out_tx_copy.approval_id) { pb = std::move(*it); impl_->pending_begins.erase(it); found_pb = true; break; } }
            if (jst != TeachingApprovalStatus::OK) return fail_begin(jst, jdet.empty() ? "begin_journal_persistence_failed" : jdet);
            if (!found_pb) return fail_begin(TeachingApprovalStatus::INTERNAL_ERROR, "pending_begin_missing");
            if (pb.inv) { out_tx_copy.state = TeachingApprovalState::INVALIDATED; out_tx_copy.invalidation_reason = pb.rsn; post.inv.push_back(out_tx_copy); return fail_begin(MapCommitInvalidationStatus(pb.rsn), "transaction_invalidated_during_begin"); }
            if (impl_->last_observed_now_ns >= pb.exp) { post.exp.push_back(pb.aid); return fail_begin(TeachingApprovalStatus::EXPIRED, "transaction_expired_during_begin"); }
            if (!impl_->EnsureRetentionLocked()) { post.exp.push_back(pb.aid); return fail_begin(TeachingApprovalStatus::REVISION_CAS_CONFLICT, "approval_retention_capacity_exhausted"); }
        }
        impl_->records.push_back(std::move(tx));
        out_result.transaction = std::move(out_tx_copy); out_result.one_time_challenge = std::move(challenge);
        if (!AliasesObject(out_detail, out_result)) detail::SetApprovalDetailNoexcept(out_detail, "OK");
        return TeachingApprovalStatus::OK;
    } catch (...) { return fail_begin(TeachingApprovalStatus::INTERNAL_ERROR, "begin_approval_exception"); }
}

TeachingApprovalStatus TeachingApprovalTransactionManager::CommitApproval(
    const TeachingApprovalCommitRequest& req, const TeachingApprovalLiveSnapshot& live, TeachingApprovalTransaction& out_approved, std::string* out_detail) noexcept {
    auto fail_commit = [&](TeachingApprovalStatus st, std::string_view det) noexcept {
        out_approved = TeachingApprovalTransaction{};
        if (!AliasesObject(out_detail, out_approved)) detail::SetApprovalDetailNoexcept(out_detail, det);
        return st;
    };
    try {
        TeachingApprovalCommitRequest req_copy = req; StrWiper wipe_req_ch{req_copy.one_time_challenge};
        const TeachingApprovalLiveSnapshot live_copy = live; out_approved = TeachingApprovalTransaction{};
        if (live_copy.now_monotonic_ns == 0ULL) return fail_commit(TeachingApprovalStatus::INVALID_ARGUMENT, "monotonic_clock_zero");
        if (!IsSafeTeachingApprovalId(req_copy.approval_id) || !IsSafeTeachingApprovalId(req_copy.operation_id)) return fail_commit(TeachingApprovalStatus::INVALID_ARGUMENT, "invalid_commit_request_ids");
        TeachingApprovalTransaction committing_copy{}; ITeachingApprovalCommitSink* sink = nullptr;
        {
            PostUnlockSync post{impl_->commit_sink, {}, {}, live_copy.now_monotonic_ns}; const bool live_j = detail::IsLiveTeachingJournalSink(impl_->commit_sink);
            std::lock_guard<std::mutex> lk(impl_->mtx);
            if (!impl_->AdvanceClockLocked(live_copy.now_monotonic_ns)) return fail_commit(TeachingApprovalStatus::INTERNAL_ERROR, "monotonic_clock_regression");
            impl_->ExpireStaleLocked(live_copy.now_monotonic_ns, live_j ? &post.exp : nullptr);
            TeachingApprovalTransaction* tx = impl_->FindByIdLocked(req_copy.approval_id);
            if (tx == nullptr) {
                if (req_copy.has_client_supplied_approval_identity) return fail_commit(TeachingApprovalStatus::UNAUTHENTICATED_PRINCIPAL, "client_supplied_approval_identity_forbidden");
                if (req_copy.legacy_two_bool_freeze_attempted) return fail_commit(TeachingApprovalStatus::ILLEGAL_STATE_TRANSITION, "legacy_two_boolean_freeze_forbidden");
                std::string pdet;
                if (!detail::IsCallerPrincipalValidBasic(live_copy, &pdet)) return fail_commit(TeachingApprovalStatus::UNAUTHENTICATED_PRINCIPAL, pdet);
                return fail_commit(TeachingApprovalStatus::NOT_FOUND, "approval_transaction_not_found");
            }
            if (impl_->IsPendingRejectLocked(tx->approval_id)) return fail_commit(TeachingApprovalStatus::ILLEGAL_STATE_TRANSITION, "reject_in_flight_for_approval");
            TeachingInvalidationReason inv = TeachingInvalidationReason::NONE; std::string guard_det;
            const auto gst = EvaluateTeachingApprovalCommitGuards(*tx, req_copy, live_copy, &inv, &guard_det);
            if (gst != TeachingApprovalStatus::OK) {
                if (tx->state == TeachingApprovalState::REVIEW_OPEN) {
                    if (gst == TeachingApprovalStatus::EXPIRED) { tx->state = TeachingApprovalState::EXPIRED; tx->challenge_consumed = true; if (live_j) post.exp.push_back(tx->approval_id); }
                    else if (inv != TeachingInvalidationReason::NONE) { tx->state = TeachingApprovalState::INVALIDATED; tx->invalidation_reason = inv; tx->challenge_consumed = true; if (live_j) post.inv.push_back(*tx); }
                    else if (gst == TeachingApprovalStatus::CHALLENGE_INVALID && ++tx->failed_challenge_attempts >= kMaxFailedApprovalChallengeAttempts) {
                        tx->state = TeachingApprovalState::INVALIDATED; tx->invalidation_reason = TeachingInvalidationReason::CHALLENGE_ATTEMPTS_EXCEEDED;
                        tx->challenge_consumed = true; guard_det = "challenge_attempts_exceeded_invalidated"; if (live_j) post.inv.push_back(*tx);
                    }
                }
                return fail_commit(gst, guard_det);
            }
            committing_copy = *tx;
            committing_copy.challenge_consumed = true; committing_copy.state = TeachingApprovalState::COMMITTING; committing_copy.committed_at_monotonic_ns = live_copy.now_monotonic_ns;
            tx->challenge_consumed = true; tx->state = TeachingApprovalState::COMMITTING; tx->committed_at_monotonic_ns = live_copy.now_monotonic_ns;
            sink = impl_->commit_sink;
        }
        std::string receipt_id, sink_det; const char* err_cstr = "commit_persistence_failed";
        TeachingApprovalStatus persist_st = TeachingApprovalStatus::OK; TeachingApprovalTransaction approved_copy{}, out_copy{};
        try {
            if (sink != nullptr) {
                persist_st = detail::PersistJournalCommitFromTx(sink, committing_copy, req_copy.template_record, receipt_id, &sink_det);
                if (persist_st == TeachingApprovalStatus::OK && !IsSafeTeachingApprovalId(receipt_id)) { persist_st = TeachingApprovalStatus::PERSISTENCE_FAILED; sink_det.clear(); err_cstr = "commit_sink_returned_invalid_receipt_id"; }
            } else if (!BuildDefaultAuditReceiptId(committing_copy, live_copy.now_monotonic_ns, receipt_id)) {
                persist_st = TeachingApprovalStatus::PERSISTENCE_FAILED; err_cstr = "default_receipt_generation_failed";
            }
            if (persist_st == TeachingApprovalStatus::OK) {
                approved_copy = committing_copy; approved_copy.state = TeachingApprovalState::APPROVED; approved_copy.audit_receipt_id = std::move(receipt_id);
                out_copy = approved_copy;
            }
        } catch (...) { persist_st = TeachingApprovalStatus::PERSISTENCE_FAILED; sink_det.clear(); err_cstr = "commit_persistence_or_alloc_exception"; }
        std::unique_lock<std::mutex> lk(impl_->mtx);
        TeachingApprovalTransaction* tx = impl_->FindByIdLocked(committing_copy.approval_id);
        if (tx == nullptr) return fail_commit(TeachingApprovalStatus::INTERNAL_ERROR, "transaction_missing_after_commit_phase");
        if (tx->state != TeachingApprovalState::COMMITTING) {
            const auto pre = *tx; lk.unlock();
            if (pre.state == TeachingApprovalState::INVALIDATED && pre.invalidation_reason != TeachingInvalidationReason::NONE) detail::RecordJournalInvalidationBestEffort(sink, pre, live_copy.now_monotonic_ns);
            return fail_commit(pre.state == TeachingApprovalState::EXPIRED ? TeachingApprovalStatus::EXPIRED : MapCommitInvalidationStatus(pre.invalidation_reason), "transaction_invalidated_during_commit");
        }
        if (persist_st != TeachingApprovalStatus::OK) {
            tx->state = TeachingApprovalState::INVALIDATED; tx->invalidation_reason = TeachingInvalidationReason::PERSISTENCE_ERROR;
            tx->audit_receipt_id.clear(); tx->committed_at_monotonic_ns = 0ULL;
            const auto ret_st = (persist_st == TeachingApprovalStatus::AUDIT_UNAVAILABLE || persist_st == TeachingApprovalStatus::REVISION_CAS_CONFLICT) ? persist_st : TeachingApprovalStatus::PERSISTENCE_FAILED;
            return fail_commit(ret_st, sink_det.empty() ? std::string_view(err_cstr) : std::string_view(sink_det));
        }
        *tx = std::move(approved_copy); out_approved = std::move(out_copy);
        if (!AliasesObject(out_detail, out_approved)) detail::SetApprovalDetailNoexcept(out_detail, "OK");
        return TeachingApprovalStatus::OK;
    } catch (...) { return fail_commit(TeachingApprovalStatus::INTERNAL_ERROR, "commit_approval_exception"); }
}

TeachingApprovalStatus TeachingApprovalTransactionManager::RejectApproval(
    const TeachingApprovalRejectRequest& req, const TeachingApprovalLiveSnapshot& live, TeachingApprovalTransaction& out_rejected, std::string* out_detail) noexcept {
    auto fail_reject = [&](TeachingApprovalStatus st, std::string_view det) noexcept {
        out_rejected = TeachingApprovalTransaction{};
        if (!AliasesObject(out_detail, out_rejected)) detail::SetApprovalDetailNoexcept(out_detail, det);
        return st;
    };
    try {
        const TeachingApprovalRejectRequest req_copy = req; const TeachingApprovalLiveSnapshot live_copy = live; out_rejected = TeachingApprovalTransaction{};
        if (live_copy.now_monotonic_ns == 0ULL) return fail_reject(TeachingApprovalStatus::INVALID_ARGUMENT, "monotonic_clock_zero");
        if (!IsSafeTeachingApprovalId(req_copy.approval_id) || !IsSafeTeachingApprovalId(req_copy.operation_id) || !IsSafeTeachingApprovalId(req_copy.reason_code))
            return fail_reject(TeachingApprovalStatus::INVALID_ARGUMENT, "invalid_reject_request_ids_or_reason");
        std::string pdet;
        if (!detail::IsCallerPrincipalValidBasic(live_copy, &pdet)) return fail_reject(TeachingApprovalStatus::UNAUTHENTICATED_PRINCIPAL, pdet);
        if (const auto jpre = detail::CheckJournalReadyForTxOp(impl_->commit_sink, req_copy.operation_id, false, &pdet); jpre != TeachingApprovalStatus::OK) return fail_reject(jpre, pdet);
        PostUnlockSync post{impl_->commit_sink, {}, {}, live_copy.now_monotonic_ns}; const bool live_j = detail::IsLiveTeachingJournalSink(impl_->commit_sink);
        std::unique_lock<std::mutex> lk(impl_->mtx);
        if (!impl_->AdvanceClockLocked(live_copy.now_monotonic_ns)) return fail_reject(TeachingApprovalStatus::INTERNAL_ERROR, "monotonic_clock_regression");
        impl_->ExpireStaleLocked(live_copy.now_monotonic_ns, live_j ? &post.exp : nullptr);
        TeachingApprovalTransaction* tx = impl_->FindByIdLocked(req_copy.approval_id);
        if (tx == nullptr) return fail_reject(TeachingApprovalStatus::NOT_FOUND, "approval_transaction_not_found");
        if (impl_->IsPendingRejectLocked(tx->approval_id)) return fail_reject(TeachingApprovalStatus::ILLEGAL_STATE_TRANSITION, "reject_already_in_flight");
        TeachingInvalidationReason inv = TeachingInvalidationReason::NONE; std::string guard_det;
        const auto gst = detail::EvaluateRejectAuthorityGuards(*tx, req_copy, live_copy, &inv, &guard_det);
        if (gst != TeachingApprovalStatus::OK) {
            if (tx->state == TeachingApprovalState::REVIEW_OPEN && inv != TeachingInvalidationReason::NONE) { tx->state = TeachingApprovalState::INVALIDATED; tx->invalidation_reason = inv; tx->challenge_consumed = true; if (live_j) post.inv.push_back(*tx); }
            return fail_reject(gst, guard_det);
        }
        TeachingApprovalTransaction rej_copy = *tx; rej_copy.state = TeachingApprovalState::REJECTED; rej_copy.challenge_consumed = true; rej_copy.reject_reason_code = req_copy.reason_code;
        TeachingApprovalTransaction out_copy = rej_copy;
        if (live_j) {
            impl_->pending_rejects.push_back(req_copy.approval_id);
            lk.unlock(); post.Flush();
            std::string jdet; const auto jst = detail::RecordJournalRejectFromTx(impl_->commit_sink, rej_copy, &jdet);
            lk.lock();
            for (auto it = impl_->pending_rejects.begin(); it != impl_->pending_rejects.end(); ++it) { if (*it == req_copy.approval_id) { impl_->pending_rejects.erase(it); break; } }
            tx = impl_->FindByIdLocked(req_copy.approval_id);
            if (tx == nullptr) return fail_reject(TeachingApprovalStatus::INTERNAL_ERROR, "transaction_missing_after_reject_journal");
            if (tx->state == TeachingApprovalState::INVALIDATED) return fail_reject(MapCommitInvalidationStatus(tx->invalidation_reason), "transaction_invalidated_during_reject");
            if (tx->state != TeachingApprovalState::REVIEW_OPEN) return fail_reject(tx->state == TeachingApprovalState::EXPIRED ? TeachingApprovalStatus::EXPIRED : TeachingApprovalStatus::ILLEGAL_STATE_TRANSITION, "transaction_state_changed_during_reject");
            if (jst != TeachingApprovalStatus::OK) { tx->state = TeachingApprovalState::INVALIDATED; tx->invalidation_reason = TeachingInvalidationReason::PERSISTENCE_ERROR; tx->challenge_consumed = true; tx->reject_reason_code.clear(); return fail_reject(jst, jdet.empty() ? "reject_journal_persistence_failed" : jdet); }
        }
        *tx = std::move(rej_copy); out_rejected = std::move(out_copy);
        if (!AliasesObject(out_detail, out_rejected)) detail::SetApprovalDetailNoexcept(out_detail, "OK");
        return TeachingApprovalStatus::OK;
    } catch (...) { return fail_reject(TeachingApprovalStatus::INTERNAL_ERROR, "reject_approval_exception"); }
}

std::size_t TeachingApprovalTransactionManager::ExpireStale(uint64_t now_monotonic_ns) noexcept {
    if (now_monotonic_ns == 0ULL) return 0u;
    PostUnlockSync post{impl_->commit_sink, {}, {}, now_monotonic_ns}; const bool live_j = detail::IsLiveTeachingJournalSink(impl_->commit_sink);
    std::lock_guard<std::mutex> lk(impl_->mtx);
    return impl_->AdvanceClockLocked(now_monotonic_ns) ? impl_->ExpireStaleLocked(now_monotonic_ns, live_j ? &post.exp : nullptr) : 0u;
}
std::size_t TeachingApprovalTransactionManager::InvalidateActiveForOperation(
    std::string_view operation_id, TeachingInvalidationReason reason, uint64_t now_monotonic_ns, bool include_approved) noexcept {
    if (!IsSafeTeachingApprovalId(operation_id)) return 0u;
    PostUnlockSync post{impl_->commit_sink, {}, {}, now_monotonic_ns}; const bool live_j = detail::IsLiveTeachingJournalSink(impl_->commit_sink);
    std::lock_guard<std::mutex> lk(impl_->mtx);
    return impl_->InvalidateMatchingLocked(operation_id, true, reason, now_monotonic_ns, include_approved, live_j ? &post.inv : nullptr, live_j ? &post.exp : nullptr);
}
std::size_t TeachingApprovalTransactionManager::InvalidateAllActive(
    TeachingInvalidationReason reason, uint64_t now_monotonic_ns, bool include_approved) noexcept {
    PostUnlockSync post{impl_->commit_sink, {}, {}, now_monotonic_ns}; const bool live_j = detail::IsLiveTeachingJournalSink(impl_->commit_sink);
    std::lock_guard<std::mutex> lk(impl_->mtx);
    return impl_->InvalidateMatchingLocked({}, false, reason, now_monotonic_ns, include_approved, live_j ? &post.inv : nullptr, live_j ? &post.exp : nullptr);
}
TeachingApprovalStatus TeachingApprovalTransactionManager::GetTransaction(std::string_view approval_id, TeachingApprovalTransaction& out_tx) const noexcept {
    try {
        const std::string id_copy = approval_id.empty() ? std::string{} : std::string(approval_id.data(), approval_id.size());
        out_tx = TeachingApprovalTransaction{}; if (!IsSafeTeachingApprovalId(id_copy)) return TeachingApprovalStatus::INVALID_ARGUMENT;
        std::lock_guard<std::mutex> lk(impl_->mtx);
        for (const auto& r : impl_->records) if (r.approval_id == id_copy) { out_tx = r; return TeachingApprovalStatus::OK; }
        return TeachingApprovalStatus::NOT_FOUND;
    } catch (...) { out_tx = TeachingApprovalTransaction{}; return TeachingApprovalStatus::INTERNAL_ERROR; }
}
TeachingApprovalStatus TeachingApprovalTransactionManager::FindLatestForOperation(std::string_view operation_id, TeachingApprovalTransaction& out_tx) const noexcept {
    try {
        const std::string op_copy = operation_id.empty() ? std::string{} : std::string(operation_id.data(), operation_id.size());
        out_tx = TeachingApprovalTransaction{}; if (!IsSafeTeachingApprovalId(op_copy)) return TeachingApprovalStatus::INVALID_ARGUMENT;
        std::lock_guard<std::mutex> lk(impl_->mtx);
        for (auto it = impl_->records.rbegin(); it != impl_->records.rend(); ++it) if (it->operation_id == op_copy) { out_tx = *it; return TeachingApprovalStatus::OK; }
        return TeachingApprovalStatus::NOT_FOUND;
    } catch (...) { out_tx = TeachingApprovalTransaction{}; return TeachingApprovalStatus::INTERNAL_ERROR; }
}
std::vector<TeachingApprovalTransaction> TeachingApprovalTransactionManager::ListTransactions() const {
    std::lock_guard<std::mutex> lk(impl_->mtx);
    return std::vector<TeachingApprovalTransaction>(impl_->records.begin(), impl_->records.end());
}
}  // namespace robotcontroller::planning

// Non-RT 16-state hardware-isolated TeachingOperationManager coordinator (AI-TEACH-01-CF08/CF08B, R3).
#include "robotcontroller/exec/TeachingOperationManager.hpp"
#include "robotcontroller/exec/SemanticSkillFlowResolver.hpp"
#include "robotcontroller/exec/TeachingIdempotencyStore.hpp"
#include "robotcontroller/exec/TeachingPreviewContext.hpp"
#include "robotcontroller/exec/TeachingTraceReplay.hpp"
#include "robotcontroller/planning/TeachingSkillCatalog.hpp"
#include "robotcontroller/planning/TeachingTransactionJournal.hpp"
#include "robotcontroller/planning/TeachingWorldSnapshot.hpp"
#include <array>
#include <cstdint>
#include <functional>
#include <mutex>
#include <utility>

namespace robotcontroller::exec {
namespace detail {
void SetOutDetail(std::string* out_detail, std::string_view msg) noexcept; bool IsSafeTeachingNoDotId(std::string_view s) noexcept;
planning::TeachingInvalidationReason SanitizeInterlockReason(planning::TeachingInvalidationReason r) noexcept;
TeachingOperationStatus CheckCallerBasicAndActionCapability(const TeachingOperationCaller& c, TeachingOperationAction a, std::string& det) noexcept;
TeachingOperationStatus CheckOperationSessionAndState(const TeachingOperationCaller& c, TeachingOperationAction a, TeachingOperationState st, std::string_view owner_session, std::string& det) noexcept;
TeachingOperationStatus CheckCallerMatchesLive(const TeachingOperationCaller& c, const planning::TeachingApprovalLiveSnapshot& live, std::string& det) noexcept;
TeachingOperationStatus ValidateCreateRequestInputs(const TeachingOperationCreateRequest& req, std::string& det) noexcept; TeachingOperationStatus MapApprovalStatus(planning::TeachingApprovalStatus st) noexcept;
void MapRecoveredJournalState(const planning::TeachingRecoveredApprovalRecord& r, TeachingOperationState& out_st, TeachingOperationResultKind& out_rk, std::string& out_fc, bool& out_rec) noexcept;
std::array<uint32_t, 2u> SampleOpIdWords() noexcept; std::string FormatSafeTeachingOpId(uint64_t seq, const std::array<uint32_t, 2u>& w) noexcept;
bool WorldAndCatalogMatch(const planning::TeachingWorldSnapshot& w, const planning::TeachingSkillCatalog& c, std::string_view wid, uint64_t wrev, std::string_view wsha, std::string_view cid, uint64_t crev, std::string_view csha) noexcept;
bool RunSemanticAndRestrictedIrValidation(std::string_view raw_json, const TeachingPreviewContext& ctx, std::string_view program_id, std::string_view module_name, LoweredTeachingProgram& out_lowered, std::string& out_draft_sha, std::string& out_fail_code, std::string& out_det) noexcept;
planning::TeachingApprovalStatus VerifyStartSimulationPermissions(const TeachingPreviewArtifact& art, std::string_view approval_id, std::string_view expected_preview_hash, const planning::TeachingApprovalLiveSnapshot& live, planning::TeachingApprovalTransactionManager& approval_mgr, planning::TeachingTransactionJournal* journal, planning::TeachingApprovalTransaction& out_live_tx, planning::TeachingInvalidationReason& out_inv_reason, bool& out_should_invalidate, std::string& out_det) noexcept;
TeachingIdempotencyKey MakeIdemKey(const TeachingOperationCaller&, TeachingOperationAction, std::string_view); TeachingOperationStatus MapIdemErrStatus(TeachingIdempotencyStatus) noexcept; bool LiveAllowsHmiReplay(const planning::TeachingApprovalLiveSnapshot&, TeachingOperationStatus&, std::string&) noexcept;
bool ComputeCreateRequestDigest(const TeachingOperationCreateRequest&, std::string&) noexcept; bool ComputeValidateRequestDigest(const TeachingOperationValidateRequest&, std::string&) noexcept; bool ComputePreviewRequestDigest(const TeachingOperationPreviewRequest&, std::string&) noexcept; bool ComputeBeginApprovalRequestDigest(const TeachingOperationBeginApprovalRequest&, std::string&) noexcept;
bool ComputeCommitApprovalRequestDigest(const TeachingOperationCaller&, const TeachingOperationCommitApprovalRequest&, std::string&) noexcept; bool ComputeRejectApprovalRequestDigest(const TeachingOperationRejectApprovalRequest&, std::string&) noexcept; bool ComputeStartSimRequestDigest(const TeachingOperationStartRequest&, std::string&) noexcept; bool ComputeCancelRequestDigest(const TeachingOperationCancelRequest&, std::string&) noexcept;
TeachingIdempotencyCachedResult BuildCachedFromView(TeachingOperationStatus, const TeachingOperationStateView&, uint64_t, uint32_t, std::string_view);
void ResolveCommittedIdemReplay(TeachingOperationAction, const TeachingIdempotencyRecord&, bool, const TeachingOperationStateView&, bool, std::string_view, std::string_view, const planning::TeachingApprovalLiveSnapshot*, planning::TeachingApprovalTransactionManager*, TeachingOperationStateView*, planning::TeachingApprovalTransaction*, TeachingOperationPreviewAccepted*, TeachingOperationCancelResult*, TeachingOperationStatus&, std::string&);
}  // namespace detail

namespace {
using St = TeachingOperationState; using Act = TeachingOperationAction; using Res = TeachingOperationStatus;
using Rk = TeachingOperationResultKind; using ApSt = planning::TeachingApprovalStatus; using InvR = planning::TeachingInvalidationReason;
struct SecretWiper { std::string& s; ~SecretWiper() noexcept { planning::WipeTeachingApprovalSecret(s); } };
template <typename T> bool AliasesObj(const std::string* p, const T& o) noexcept { return p != nullptr && std::less_equal<const void*>{}(&o, p) && std::less<const void*>{}(p, reinterpret_cast<const char*>(&o) + sizeof(T)); }
template <typename T> std::string* SafeDet(std::string* d, const T& o) noexcept { return AliasesObj(d, o) ? nullptr : d; }
template <typename A, typename B> std::string* SafeDet2(std::string* d, const A& a, const B* b) noexcept { return (AliasesObj(d, a) || (b != nullptr && AliasesObj(d, *b))) ? nullptr : d; }
struct OpEntry {
    std::string operation_id, owner_client_id, owner_session_id, request_id, idempotency_key, world_id, world_sha256, catalog_id, catalog_sha256, raw_semantic_flow_json;
    std::string program_id = "teach_sim_program", module_name = "TEACH_SIM", draft_sha256, preview_hash, approval_id, audit_receipt_id, fault_code;
    uint64_t world_revision = 0ULL, catalog_revision = 0ULL, draft_revision = 1ULL, authority_epoch = 0ULL, preview_gen = 0ULL, preview_submitted_gen = 0ULL, preview_completed_gen = 0ULL;
    std::size_t semantic_node_count = 0u, seam_group_count = 0u;
    bool restricted_ir_valid = false, has_approved_tx = false, recovery_required = false, cancel_acknowledged = false, in_flight = false, needs_worker_cancel = false, needs_replay_stop = false;
    InvR last_inv_reason = InvR::OPERATION_CANCELLED; planning::TeachingHmiPrincipalKind owner_principal = planning::TeachingHmiPrincipalKind::UNSPECIFIED_OR_UNAUTHENTICATED; uint64_t pose_obs_rev = 0ULL; std::shared_ptr<const LoweredTeachingProgram> lowered_program; std::shared_ptr<const TeachingPreviewRequest> approved_preview_req; std::shared_ptr<const planning::SkillTemplateRecord> approved_tpl; TeachingPreviewArtifactHandle preview_artifact, reverified_artifact; planning::TeachingApprovalTransaction approved_tx{}; St state = St::CREATED; Rk result = Rk::NONE;
};
TeachingOperationStateView MakeView(const OpEntry& e) {
    TeachingOperationStateView v{}; v.operation_id = e.operation_id; v.request_id = e.request_id; v.idempotency_key = e.idempotency_key; v.world_id = e.world_id; v.catalog_id = e.catalog_id;
    v.world_revision = e.world_revision; v.catalog_revision = e.catalog_revision; v.draft_revision = e.draft_revision; v.authority_epoch = e.authority_epoch; if (e.state != St::CREATED) { v.draft_sha256 = e.draft_sha256; }
    v.preview_hash = e.preview_hash; v.approval_id = e.approval_id; v.audit_receipt_id = e.audit_receipt_id; v.fault_code = e.fault_code; v.execution_state = e.state; v.result = e.result;
    v.recovery_required = (e.recovery_required || e.state == St::RECOVERY_REQUIRED); v.cancel_acknowledged = e.cancel_acknowledged; v.terminal = IsTerminalTeachingOperationState(e.state);
    v.auto_replay_authorized = false; v.restricted_ir_valid = e.restricted_ir_valid; v.semantic_node_count = e.semantic_node_count; v.seam_group_count = e.seam_group_count; return v;
}
bool MoveState(OpEntry& e, St to) noexcept {
    if (!IsValidTeachingOperationTransition(e.state, to)) { return false; }
    e.state = to; if (to == St::RECOVERY_REQUIRED) { e.recovery_required = true; }
    if (IsTerminalTeachingOperationState(to) || to == St::RECOVERY_REQUIRED) { e.needs_worker_cancel = false; e.needs_replay_stop = false; } return true;
}
bool FailState(OpEntry& e, St to, Rk rk, std::string_view code, bool clr = false) noexcept {
    if (!MoveState(e, to)) { return false; }
    e.result = rk; detail::SetOutDetail(&e.fault_code, code);
    if (clr || to == St::INVALIDATED || to == St::CANCELLED || to == St::EXPIRED || to == St::REJECTED || to == St::RECOVERY_REQUIRED) { e.preview_hash.clear(); e.reverified_artifact.reset(); e.approved_tpl.reset(); e.pose_obs_rev = 0ULL; if (e.preview_artifact && e.preview_artifact->outcome == TeachingPreviewOutcome::PASS) { e.preview_artifact.reset(); } } return true;
}
bool IsStaleReadState(St s) noexcept { return s == St::INVALIDATED || s == St::CANCELLED || s == St::EXPIRED || s == St::REJECTED; }
bool Safe3(std::string_view a, std::string_view b, std::string_view c) noexcept { return planning::IsSafeTeachingApprovalId(a) && planning::IsSafeTeachingApprovalId(b) && planning::IsSafeTeachingApprovalId(c); }
bool SafeOpt(std::string_view s) noexcept { return s.empty() || planning::IsSafeTeachingApprovalId(s); }
Res Ret(std::string* d, Res st, std::string_view m) noexcept { detail::SetOutDetail(d, m); return st; }
Res PreemptStatus(St s) noexcept { return s == St::RECOVERY_REQUIRED ? Res::RECOVERY_REQUIRED : (s == St::INVALIDATED ? Res::SAFETY_INTERLOCK_BLOCKED : Res::INVALID_OPERATION_STATE); }
void ResetBeginOut(planning::TeachingApprovalBeginResult& b) noexcept { planning::WipeTeachingApprovalSecret(b.one_time_challenge); b = {}; }
void CollectStopIds(const OpEntry& e, std::vector<std::string>& w_ids, std::vector<std::string>& r_ids) noexcept {
    if (e.state == St::PREVIEWING || e.needs_worker_cancel) { try { w_ids.push_back(e.operation_id); } catch (...) {} }
    if (e.state == St::REPLAYING || e.needs_replay_stop) { try { r_ids.push_back(e.operation_id); } catch (...) {} }
}
void TryCaptureView(const OpEntry& e, TeachingOperationStateView* dst, TeachingOperationStateView& out_v, bool& have_v) noexcept { if (dst != nullptr) { try { out_v = MakeView(e); have_v = true; } catch (...) {} } }
struct IdemOpGuard {
    TeachingIdempotencyStore* store = nullptr; uint64_t tok = 0ULL;
    IdemOpGuard() noexcept = default; IdemOpGuard(const IdemOpGuard&) = delete; IdemOpGuard& operator=(const IdemOpGuard&) = delete; ~IdemOpGuard() noexcept { if (store && tok) { const uint64_t t = tok; tok = 0ULL; store->AbortWithoutSideEffect(t); } }
    void Arm(TeachingIdempotencyStore* s, uint64_t t) noexcept { store = s; tok = t; }
    TeachingIdempotencyStatus Commit(const TeachingIdempotencyCachedResult& r, std::string* d) noexcept { if (!store || !tok) { return TeachingIdempotencyStatus::OK; } const uint64_t t = tok; tok = 0ULL; return store->Complete(t, r, d); }
};
}  // namespace

struct TeachingOperationManager::Impl {
    TeachingPreviewWorker* preview_worker = nullptr; planning::TeachingApprovalTransactionManager* approval_manager = nullptr;
    planning::TeachingTransactionJournal* journal = nullptr; ITeachingReplayBackend* replay_backend = nullptr; TeachingIdempotencyStore* idempotency_store = nullptr;
    mutable std::mutex mtx; std::vector<OpEntry> ops; uint64_t next_op_seq = 0ULL, next_preview_gen = 0ULL, last_invalidated_hmi_epoch = 0ULL; std::array<std::string, 64u> dead_teach_sess{}; std::size_t dead_teach_idx = 0u; bool recovery_required = false, shutting_down = false, safety_gate_blocked = false, hmi_authority_blocked = false; InvR safety_gate_reason = InvR::NONE;
    bool IsDeadTeachSess(const TeachingOperationCaller& c) const noexcept { if (c.principal != planning::TeachingHmiPrincipalKind::TEACHING_PROPOSAL_ONLY || c.session_id.empty()) { return false; } for (const auto& s : dead_teach_sess) { if (!s.empty() && s == c.session_id) { return true; } } return false; }
    void MarkDeadTeachSess(std::string_view sid) noexcept { if (sid.empty()) { return; } for (const auto& s : dead_teach_sess) { if (s == sid) { return; } } try { dead_teach_sess[dead_teach_idx++ % dead_teach_sess.size()].assign(sid.data(), sid.size()); } catch (...) {} } bool IsHmiPostGateBlocked(uint64_t ep, InvR& out_r, Res& out_st) const noexcept { if (safety_gate_blocked) { out_r = safety_gate_reason; out_st = Res::SAFETY_INTERLOCK_BLOCKED; return true; } if (hmi_authority_blocked || (ep > 0ULL && ep <= last_invalidated_hmi_epoch)) { out_r = (ep > 0ULL && ep <= last_invalidated_hmi_epoch) ? InvR::LEASE_EXPIRED : InvR::ROLE_CHANGED; out_st = Res::AUTHORITY_DENIED; return true; } return false; }
    Res CheckInterlockGatesLocked(const TeachingOperationCaller& c, Act act, const planning::TeachingApprovalLiveSnapshot* live, std::string& det) const noexcept { if (act == Act::CANCEL || act == Act::GET_STATE) { return Res::OK; } if (safety_gate_blocked) { detail::SetOutDetail(&det, "safety_interlock_gate_blocked"); return Res::SAFETY_INTERLOCK_BLOCKED; } if (IsDeadTeachSess(c)) { detail::SetOutDetail(&det, "disconnected_teaching_session_rejected"); return Res::AUTHORITY_DENIED; } if (hmi_authority_blocked && (live != nullptr || IsMachineHmiPrincipal(c.principal))) { detail::SetOutDetail(&det, "hmi_authority_gate_blocked"); return Res::AUTHORITY_DENIED; } if (live != nullptr && live->mastership_epoch > 0ULL && live->mastership_epoch <= last_invalidated_hmi_epoch) { detail::SetOutDetail(&det, "stale_invalidated_mastership_epoch"); return Res::AUTHORITY_DENIED; } return Res::OK; }
    OpEntry* Find(std::string_view id) noexcept { for (auto& e : ops) { if (e.operation_id == id) { return &e; } } return nullptr; }
    const OpEntry* Find(std::string_view id) const noexcept { for (const auto& e : ops) { if (e.operation_id == id) { return &e; } } return nullptr; }
    bool JournalRec() const noexcept { return journal != nullptr && journal->IsRecoveryRequired(); }
    bool IdemRec() const noexcept { return idempotency_store != nullptr && idempotency_store->IsRecoveryRequired(); }
    template <typename DigFn> bool GateIdem(const TeachingOperationCaller& c, Act act, std::string_view op_id, std::string_view req_id, std::string_view ik, const planning::TeachingApprovalLiveSnapshot* live, DigFn&& dfn, IdemOpGuard& g, TeachingOperationStateView* out_sv, planning::TeachingApprovalTransaction* out_tx, TeachingOperationPreviewAccepted* out_acc, TeachingOperationCancelResult* out_can, uint32_t poll_ms, Res& out_r, std::string& det) {
        if (idempotency_store == nullptr || (act == Act::CANCEL && idempotency_store->IsRecoveryRequired())) { return true; }
        std::string dig; if (!dfn(dig)) { out_r = Res::INTERNAL_ERROR; det = "request_digest_failed"; return false; }
        { std::lock_guard<std::mutex> lk(mtx); if (const auto gst = CheckInterlockGatesLocked(c, act, live, det); gst != Res::OK) { if (out_sv != nullptr && !op_id.empty() && IsMachineHmiPrincipal(c.principal)) { if (const auto* e = Find(op_id); e != nullptr) { *out_sv = MakeView(*e); } } out_r = gst; return false; }
          if (!op_id.empty() && c.principal == planning::TeachingHmiPrincipalKind::TEACHING_PROPOSAL_ONLY) { if (const auto* e = Find(op_id); e != nullptr && e->owner_session_id != c.session_id) { out_r = Res::OPERATION_NOT_ACCESSIBLE; det = "operation_belongs_to_different_session"; return false; } } }
        TeachingIdempotencyRecord ex{}; uint64_t tok = 0ULL; const auto ist = idempotency_store->Reserve(detail::MakeIdemKey(c, act, ik), dig, op_id, ex, tok, &det);
        if (ist == TeachingIdempotencyStatus::ACQUIRED) { g.Arm(idempotency_store, tok); return true; }
        if (ist == TeachingIdempotencyStatus::IN_PROGRESS) {
            if (act != Act::CANCEL) { std::lock_guard<std::mutex> lk(mtx); if (recovery_required) { out_r = Res::RECOVERY_REQUIRED; det = "manager_recovery_required"; return false; } }
            if (live != nullptr && !detail::LiveAllowsHmiReplay(*live, out_r, det)) { return false; }
            if (out_acc != nullptr) { *out_acc = {std::string(op_id), ex.cached.draft_sha256, St::PREVIEWING, true, poll_ms}; }
            else if (out_can != nullptr) { *out_can = {std::string(op_id), St::CANCELLING, true, false}; }
            else if (out_sv != nullptr) { std::lock_guard<std::mutex> lk(mtx); if (const auto* e = op_id.empty() ? nullptr : Find(op_id); e != nullptr) { *out_sv = MakeView(*e); } else { out_sv->operation_id.assign(op_id); out_sv->request_id.assign(req_id); out_sv->idempotency_key.assign(ik); out_sv->execution_state = St::CREATED; } }
            out_r = Res::ACCEPTED; det = "IDEMPOTENCY_IN_PROGRESS"; return false;
        }
        if (ist != TeachingIdempotencyStatus::REPLAY_COMMITTED) { if (act == Act::CANCEL && ist != TeachingIdempotencyStatus::CONFLICT) { return true; } out_r = detail::MapIdemErrStatus(ist); return false; }
        bool has_op = false, mgr_rec = false; TeachingOperationStateView lv{}; const std::string_view lid = op_id.empty() ? std::string_view(ex.cached.operation_id) : op_id;
        { std::lock_guard<std::mutex> lk(mtx); mgr_rec = recovery_required; if (const auto* e = lid.empty() ? nullptr : Find(lid); e != nullptr) { lv = MakeView(*e); has_op = true; } }
        detail::ResolveCommittedIdemReplay(act, ex, has_op, lv, mgr_rec, req_id, ik, live, approval_manager, out_sv, out_tx, out_acc, out_can, out_r, det); return false;
    }
    Res CommitIdem(IdemOpGuard& g, const TeachingIdempotencyCachedResult& cr, Res ok_res, std::string* sd, std::string_view ok_det, TeachingOperationStateView* sv = nullptr, bool keep = false) noexcept {
        std::string cdet; if (g.Commit(cr, &cdet) == TeachingIdempotencyStatus::OK) { return Ret(sd, ok_res, ok_det); }
        std::vector<std::string> w_ids, r_ids;
        try { std::lock_guard<std::mutex> lk(mtx); recovery_required = true;
              if (!keep && !cr.operation_id.empty()) { if (auto* e = Find(cr.operation_id); e != nullptr) { CollectStopIds(*e, w_ids, r_ids); if (IsActiveTeachingOperationState(e->state)) { (void)FailState(*e, St::RECOVERY_REQUIRED, Rk::ERROR, "IDEMPOTENCY_COMMIT_FAILED", true); } if (sv != nullptr) { *sv = MakeView(*e); } } }
        } catch (...) {}
        if (!keep) { StopCollectedUnlocked(w_ids, r_ids); if (sv != nullptr && !sv->recovery_required) { sv->execution_state = St::RECOVERY_REQUIRED; sv->recovery_required = true; } }
        return keep ? Ret(sd, ok_res, ok_det) : Ret(sd, Res::RECOVERY_REQUIRED, cdet.empty() ? "idempotency_commit_failed" : cdet);
    }
    bool EvictOldestTerminal() noexcept { for (auto it = ops.begin(); it != ops.end(); ++it) { if (IsTerminalTeachingOperationState(it->state) && !it->in_flight) { ops.erase(it); return true; } } return false; }
    void StopCollectedUnlocked(const std::vector<std::string>& w_ids, const std::vector<std::string>& r_ids) noexcept {
        if (preview_worker != nullptr) { for (const auto& id : w_ids) { (void)preview_worker->CancelPreview(id, nullptr); } }
        if (replay_backend != nullptr) { (void)replay_backend->AuthorizePoseReverifiedReplay({}, nullptr, nullptr, nullptr); for (const auto& id : r_ids) { (void)replay_backend->AuthorizePoseReverifiedReplay(id, nullptr, nullptr, nullptr); (void)replay_backend->RequestStopReplay(id, nullptr); } }
    }
    struct InFlightGuard {
        Impl* p = nullptr; std::string id; InFlightGuard() noexcept = default;
        InFlightGuard(const InFlightGuard&) = delete; InFlightGuard& operator=(const InFlightGuard&) = delete; InFlightGuard(InFlightGuard&&) = delete; InFlightGuard& operator=(InFlightGuard&&) = delete;
        void Arm(Impl* impl, std::string op_id) noexcept { p = impl; id = std::move(op_id); } void Release() noexcept { p = nullptr; }
        ~InFlightGuard() noexcept { if (p != nullptr) { try { std::lock_guard<std::mutex> lk(p->mtx); if (auto* e = p->Find(id); e != nullptr) { e->in_flight = false; } } catch (...) {} } }
    };
    void ArmOp(OpEntry& e, InFlightGuard& g) { std::string c = e.operation_id; e.in_flight = true; g.Arm(this, std::move(c)); }
    OpEntry* DoneOp(std::string_view id, InFlightGuard& g) noexcept { auto* e = Find(id); if (e != nullptr) { e->in_flight = false; } g.Release(); return e; }
    struct OpSnap { std::string wid, wsha, cid, csha; uint64_t wrev = 0ULL, crev = 0ULL; };
    static OpSnap SnapWorldCat(const OpEntry& e) { return {e.world_id, e.world_sha256, e.catalog_id, e.catalog_sha256, e.world_revision, e.catalog_revision}; }
    Res Precheck(const TeachingOperationCaller& c, Act act, const planning::TeachingApprovalLiveSnapshot* live, std::string_view op, std::string_view req, std::string_view idem, bool rec_free, std::string& det) const noexcept {
        if (const auto st = detail::CheckCallerBasicAndActionCapability(c, act, det); st != Res::OK) { return st; }
        if (live != nullptr) { if (const auto mst = detail::CheckCallerMatchesLive(c, *live, det); mst != Res::OK) { return mst; } }
        if (!Safe3(op, req, idem)) { detail::SetOutDetail(&det, "invalid_operation_or_request_identifiers"); return Res::INVALID_ARGUMENT; }
        if (rec_free && JournalRec()) { detail::SetOutDetail(&det, "journal_recovery_required"); return Res::RECOVERY_REQUIRED; } return Res::OK;
    }
    Res LockFind(const TeachingOperationCaller& c, Act act, std::string_view op, bool chk_rec, bool chk_fly, OpEntry*& out_e, std::string& det, const planning::TeachingApprovalLiveSnapshot* live = nullptr) noexcept {
        if (const auto gst = CheckInterlockGatesLocked(c, act, live, det); gst != Res::OK) { return gst; }
        if (chk_rec && recovery_required) { detail::SetOutDetail(&det, "manager_recovery_required"); return Res::RECOVERY_REQUIRED; }
        if ((out_e = Find(op)) == nullptr) { detail::SetOutDetail(&det, "operation_not_found"); return Res::NOT_FOUND; }
        if (const auto ast = detail::CheckOperationSessionAndState(c, act, out_e->state, out_e->owner_session_id, det); ast != Res::OK) { return ast; }
        if (chk_fly && out_e->in_flight) { detail::SetOutDetail(&det, "operation_in_flight"); return Res::INVALID_OPERATION_STATE; } return Res::OK;
    }
    Res FindForRead(const TeachingOperationCaller& c, std::string_view op, const OpEntry*& out_e, std::string& det) const noexcept {
        if (const auto cst = detail::CheckCallerBasicAndActionCapability(c, Act::GET_STATE, det); cst != Res::OK) { return cst; }
        if (!planning::IsSafeTeachingApprovalId(op)) { detail::SetOutDetail(&det, "invalid_operation_id"); return Res::INVALID_ARGUMENT; }
        if ((out_e = Find(op)) == nullptr) { detail::SetOutDetail(&det, "operation_not_found"); return Res::NOT_FOUND; }
        return detail::CheckOperationSessionAndState(c, Act::GET_STATE, out_e->state, out_e->owner_session_id, det);
    }
    Res SyncApprovalFailure(OpEntry& e, ApSt ast, bool j_rec, const planning::TeachingApprovalTransaction* txa) noexcept {
        if (ast == ApSt::PERSISTENCE_FAILED || j_rec) { recovery_required = true; (void)FailState(e, St::RECOVERY_REQUIRED, Rk::ERROR, "PERSISTENCE_FAILED", true); return Res::RECOVERY_REQUIRED; }
        if (e.state == St::REVIEW_OPEN) {
            if (ast == ApSt::EXPIRED || (txa != nullptr && txa->state == planning::TeachingApprovalState::EXPIRED)) { (void)FailState(e, St::EXPIRED, Rk::REJECTED, "APPROVAL_EXPIRED", true); }
            else if (txa != nullptr && txa->state == planning::TeachingApprovalState::INVALIDATED) { (void)FailState(e, St::INVALIDATED, Rk::REJECTED, planning::ToString(txa->invalidation_reason), true); }
        } return detail::MapApprovalStatus(ast);
    }
    template <typename OnOk, typename OnFail>
    Res FinishApproval(std::string_view op_id, std::string_view ap_id_lookup, St expect_st, ApSt ast, bool allow_rev, uint64_t now_ns, uint64_t live_epoch, InFlightGuard& ifg, TeachingOperationStateView* out_state, std::string* sd, std::string& adet, OnOk&& on_ok, OnFail&& on_fail) {
        planning::TeachingApprovalTransaction txa{}; const bool have_tx = (ast != ApSt::OK && !ap_id_lookup.empty() && approval_manager->GetTransaction(ap_id_lookup, txa) == ApSt::OK);
        const bool j_rec = JournalRec(); bool rev = false; InvR rev_r = InvR::OPERATION_CANCELLED; Res ret = Res::OK; TeachingOperationStateView view{}; bool have_v = false;
        { std::lock_guard<std::mutex> lk(mtx); auto* e = DoneOp(op_id, ifg); if (e == nullptr) { on_fail(); return Ret(sd, Res::INTERNAL_ERROR, "operation_missing_after_approval"); }
          if (ast == ApSt::OK && (recovery_required || j_rec)) { rev = allow_rev; rev_r = InvR::SAFETY_FAULT; detail::SetOutDetail(&adet, "recovery_required_during_approval"); ret = SyncApprovalFailure(*e, ApSt::PERSISTENCE_FAILED, true, nullptr); }
          else if (ast == ApSt::OK && IsHmiPostGateBlocked(live_epoch, rev_r, ret)) { rev = allow_rev; (void)FailState(*e, St::INVALIDATED, Rk::REJECTED, planning::ToString(rev_r), true); detail::SetOutDetail(&adet, ret == Res::SAFETY_INTERLOCK_BLOCKED ? "safety_interlock_preempted_approval" : "hmi_authority_preempted_approval"); }
          else if (ast == ApSt::OK && e->state != expect_st) { rev = allow_rev; rev_r = e->last_inv_reason; detail::SetOutDetail(&adet, "preempted_during_approval"); ret = PreemptStatus(e->state); }
          else if (ast != ApSt::OK || j_rec) { ret = SyncApprovalFailure(*e, ast, j_rec, have_tx ? &txa : nullptr); }
          if (ret == Res::OK) { on_ok(*e); adet = "OK"; } else { on_fail(); } TryCaptureView(*e, out_state, view, have_v); }
        if (rev) { (void)approval_manager->InvalidateActiveForOperation(op_id, rev_r, now_ns, true); }
        if (out_state != nullptr && have_v) { *out_state = std::move(view); } return Ret(sd, ret, adet);
    }
    Res CheckUnlockedCtx(const TeachingPreviewContext& ctx, const OpSnap& sn, std::string_view op_id, St expect_st, InFlightGuard& ifg, TeachingOperationStateView* out_sv, std::string& det) {
        if (!VerifyTeachingPreviewContextIntegrity(ctx, &det)) { std::lock_guard<std::mutex> lk(mtx); (void)DoneOp(op_id, ifg); if (det.empty()) { detail::SetOutDetail(&det, "invalid_preview_context"); } return Res::INVALID_ARGUMENT; }
        if (!detail::WorldAndCatalogMatch(*ctx.world, *ctx.catalog, sn.wid, sn.wrev, sn.wsha, sn.cid, sn.crev, sn.csha)) { std::lock_guard<std::mutex> lk(mtx); if (auto* e = DoneOp(op_id, ifg); e != nullptr) { if (e->state == expect_st) { (void)FailState(*e, St::INVALIDATED, Rk::REJECTED, "WORLD_OR_CATALOG_DRIFT", true); } if (out_sv != nullptr) { *out_sv = MakeView(*e); } } detail::SetOutDetail(&det, "world_or_catalog_drift_invalidated_operation"); return Res::WORLD_OR_CATALOG_DRIFT; }
        return Res::OK;
    }
    void SyncRecoveredRecords(const std::vector<planning::TeachingRecoveredApprovalRecord>& recs) {
        for (auto it = recs.rbegin(); it != recs.rend(); ++it) {
            const auto& r = *it; if (r.operation_id.empty() || Find(r.operation_id) != nullptr) { continue; }
            if (ops.size() >= kMaxRetainedTeachingOperations && !EvictOldestTerminal()) { break; }
            OpEntry e{}; e.operation_id = r.operation_id; e.owner_client_id = r.owner_client_id; e.owner_session_id = r.operator_session_id; e.owner_principal = planning::TeachingHmiPrincipalKind::HMI_PENDANT; e.world_id = r.world_id; e.world_revision = r.world_revision; e.draft_revision = r.draft_revision; e.authority_epoch = r.mastership_epoch; e.draft_sha256 = r.draft_sha256; e.preview_hash = r.preview_hash; e.approval_id = r.approval_id; e.audit_receipt_id = r.audit_receipt_id;
            detail::MapRecoveredJournalState(r, e.state, e.result, e.fault_code, e.recovery_required); ops.push_back(std::move(e));
        }
    }
    static void HandlePreviewDone(const std::weak_ptr<Impl>& wimpl, const std::string& op_id, uint64_t gen, const TeachingPreviewArtifactHandle& art) noexcept {
        try { auto sp = wimpl.lock(); if (!sp) { return; }
              std::string vdet; const bool art_intact = (art != nullptr && art->operation_id == op_id && VerifyTeachingPreviewArtifactIntegrity(*art, &vdet));
              const bool pass_shape = (art_intact && art->outcome == TeachingPreviewOutcome::PASS && planning::IsValidTeachingSha256Hex64(art->preview_hash) && art->sample_count > 0u);
              std::lock_guard<std::mutex> lk(sp->mtx); if (sp->shutting_down) { return; } auto* e = sp->Find(op_id); if (e == nullptr || e->preview_gen != gen) { return; }
              e->preview_completed_gen = gen; e->needs_worker_cancel = false;
              if (e->state == St::CANCELLING) { (void)FailState(*e, St::CANCELLED, Rk::REJECTED, e->fault_code.empty() ? "OPERATION_CANCELLED" : e->fault_code, true); e->cancel_acknowledged = true; return; }
              if (e->state == St::VALIDATED) { (void)MoveState(*e, St::PREVIEWING); }
              if (e->state != St::PREVIEWING) { return; }
              if (sp->safety_gate_blocked) { e->preview_artifact.reset(); (void)FailState(*e, St::INVALIDATED, Rk::REJECTED, planning::ToString(sp->safety_gate_reason), true); return; }
              const bool ctx_ok = (art_intact && art->world_id == e->world_id && art->world_revision == e->world_revision && art->catalog_id == e->catalog_id && art->catalog_revision == e->catalog_revision && (art->draft_sha256.empty() || art->draft_sha256 == e->draft_sha256));
              if (pass_shape && ctx_ok && art->draft_sha256 == e->draft_sha256) { e->preview_artifact = art; e->preview_hash = art->preview_hash; e->result = Rk::PASS; e->fault_code.clear(); (void)MoveState(*e, St::PREVIEW_READY); }
              else if (art != nullptr && art->outcome == TeachingPreviewOutcome::CANCELLED) { e->preview_artifact.reset(); (void)FailState(*e, St::CANCELLED, Rk::REJECTED, "PREVIEW_CANCELLED", true); e->cancel_acknowledged = true; }
              else { const bool np_ok = (ctx_ok && art != nullptr && art->outcome != TeachingPreviewOutcome::PASS); e->preview_artifact = np_ok ? art : TeachingPreviewArtifactHandle{}; (void)FailState(*e, St::VERIFICATION_FAILED, (art != nullptr && art->outcome == TeachingPreviewOutcome::REJECTED) ? Rk::REJECTED : Rk::ERROR, (np_ok && !art->diagnostic_code.empty()) ? art->diagnostic_code : "PREVIEW_VERIFICATION_FAILED", true); }
        } catch (...) {}
    }
};

TeachingOperationManager::TeachingOperationManager(TeachingPreviewWorker* pw, planning::TeachingApprovalTransactionManager* am, planning::TeachingTransactionJournal* j, ITeachingReplayBackend* rb, TeachingIdempotencyStore* is)
    : impl_(std::make_shared<Impl>()) { impl_->preview_worker = pw; impl_->approval_manager = am; impl_->journal = j; impl_->replay_backend = rb; impl_->idempotency_store = is; impl_->ops.reserve(kMaxRetainedTeachingOperations); }
TeachingOperationManager::~TeachingOperationManager() noexcept {
    if (!impl_) { return; } try { std::vector<std::string> w_ids, r_ids; { std::lock_guard<std::mutex> lk(impl_->mtx); impl_->shutting_down = true; for (const auto& e : impl_->ops) { CollectStopIds(e, w_ids, r_ids); } } impl_->StopCollectedUnlocked(w_ids, r_ids); } catch (...) {}
}
bool TeachingOperationManager::IsRecoveryRequired() const noexcept { if (!impl_ || impl_->JournalRec() || impl_->IdemRec()) { return true; } try { std::lock_guard<std::mutex> lk(impl_->mtx); return impl_->recovery_required; } catch (...) { return true; } }

TeachingOperationStatus TeachingOperationManager::CreateOperation(const TeachingOperationCaller& caller, const TeachingOperationCreateRequest& req, TeachingOperationStateView& out_state, std::string* out_detail) noexcept {
    std::string* sd = SafeDet(out_detail, out_state); std::string det;
    try { out_state = {};
          if (const auto cst = detail::CheckCallerBasicAndActionCapability(caller, Act::CREATE, det); cst != Res::OK) { return Ret(sd, cst, det); }
          if (const auto vst = detail::ValidateCreateRequestInputs(req, det); vst != Res::OK) { return Ret(sd, vst, det); }
          if (impl_->JournalRec()) { return Ret(sd, Res::RECOVERY_REQUIRED, "journal_recovery_required"); }
          IdemOpGuard ig{}; Res ires = Res::OK;
          if (!impl_->GateIdem(caller, Act::CREATE, {}, req.request_id, req.idempotency_key, nullptr, [&](std::string& d) { return detail::ComputeCreateRequestDigest(req, d); }, ig, &out_state, nullptr, nullptr, nullptr, kDefaultTeachingPreviewPollAfterMs, ires, det)) { return Ret(sd, ires, det); }
          const auto rnd = detail::SampleOpIdWords(); OpEntry e{}; e.owner_client_id = caller.client_id; e.owner_session_id = caller.session_id; e.owner_principal = caller.principal; e.request_id = req.request_id; e.idempotency_key = req.idempotency_key;
          e.world_id = req.world->world_id; e.world_revision = req.world->revision; e.world_sha256 = req.world->world_sha256; e.catalog_id = req.catalog->catalog_id; e.catalog_revision = req.catalog->revision; e.catalog_sha256 = req.catalog->catalog_sha256; e.raw_semantic_flow_json = req.raw_semantic_flow_json;
          TeachingOperationStateView view{};
          { std::lock_guard<std::mutex> lk(impl_->mtx); if (const auto gst = impl_->CheckInterlockGatesLocked(caller, Act::CREATE, nullptr, det); gst != Res::OK) { return Ret(sd, gst, det); } if (impl_->recovery_required) { return Ret(sd, Res::RECOVERY_REQUIRED, "manager_recovery_required"); }
            if (impl_->ops.size() >= kMaxRetainedTeachingOperations && !impl_->EvictOldestTerminal()) { return Ret(sd, Res::CAPACITY_EXCEEDED, "active_operation_capacity_exceeded"); }
            const std::string op_id = detail::FormatSafeTeachingOpId(++impl_->next_op_seq, rnd); if (op_id.empty() || !planning::IsSafeTeachingApprovalId(op_id) || impl_->Find(op_id) != nullptr) { return Ret(sd, Res::INTERNAL_ERROR, "operation_id_generation_failed"); }
            e.operation_id = op_id; view = MakeView(e); impl_->ops.push_back(std::move(e)); }
          const auto cr = detail::BuildCachedFromView(Res::OK, view, 0ULL, kDefaultTeachingPreviewPollAfterMs, "OK");
          out_state = std::move(view); return impl_->CommitIdem(ig, cr, Res::OK, sd, "OK", &out_state);
    } catch (...) { out_state = {}; return Ret(sd, Res::INTERNAL_ERROR, "create_exception"); }
}
TeachingOperationStatus TeachingOperationManager::ValidateOperation(const TeachingOperationCaller& caller, const TeachingOperationValidateRequest& req, TeachingOperationStateView& out_state, std::string* out_detail) noexcept {
    std::string* sd = SafeDet(out_detail, out_state); std::string det;
    try { out_state = {};
          if (const auto pst = impl_->Precheck(caller, Act::VALIDATE, nullptr, req.operation_id, req.request_id, req.idempotency_key, true, det); pst != Res::OK) { return Ret(sd, pst, det); }
          if (!detail::IsSafeTeachingNoDotId(req.program_id) || !detail::IsSafeTeachingNoDotId(req.module_name) || !req.context || !req.context->world || !req.context->catalog || !req.context->assets) { return Ret(sd, Res::INVALID_ARGUMENT, "invalid_validate_context"); }
          IdemOpGuard ig{}; Res ires = Res::OK;
          if (!impl_->GateIdem(caller, Act::VALIDATE, req.operation_id, req.request_id, req.idempotency_key, nullptr, [&](std::string& d) { return detail::ComputeValidateRequestDigest(req, d); }, ig, &out_state, nullptr, nullptr, nullptr, kDefaultTeachingPreviewPollAfterMs, ires, det)) { return Ret(sd, ires, det); }
          std::string raw_json; Impl::OpSnap sn{}; Impl::InFlightGuard ifg{};
          { std::lock_guard<std::mutex> lk(impl_->mtx); OpEntry* e = nullptr; if (const auto fst = impl_->LockFind(caller, Act::VALIDATE, req.operation_id, true, true, e, det); fst != Res::OK) { return Ret(sd, fst, det); } raw_json = e->raw_semantic_flow_json; sn = Impl::SnapWorldCat(*e); impl_->ArmOp(*e, ifg); }
          if (const auto cst = impl_->CheckUnlockedCtx(*req.context, sn, req.operation_id, St::CREATED, ifg, &out_state, det); cst != Res::OK) {
              return (cst == Res::WORLD_OR_CATALOG_DRIFT) ? impl_->CommitIdem(ig, detail::BuildCachedFromView(cst, out_state, 0ULL, kDefaultTeachingPreviewPollAfterMs, det), cst, sd, det, &out_state) : Ret(sd, cst, det);
          }
          auto lowered = std::make_shared<LoweredTeachingProgram>(); std::string ldet, draft_sha, fail_code; const bool ok = detail::RunSemanticAndRestrictedIrValidation(raw_json, *req.context, req.program_id, req.module_name, *lowered, draft_sha, fail_code, ldet);
          const bool j_rec = impl_->JournalRec(); Res vres = Res::OK; std::string vdet = "OK";
          { std::lock_guard<std::mutex> lk(impl_->mtx); auto* e = impl_->DoneOp(req.operation_id, ifg);
            if (e == nullptr) { return Ret(sd, Res::INTERNAL_ERROR, "operation_missing_after_validate"); }
            if (impl_->recovery_required || j_rec) { impl_->recovery_required = true; out_state = MakeView(*e); return Ret(sd, Res::RECOVERY_REQUIRED, "recovery_required_during_validate"); }
            if (impl_->safety_gate_blocked) { (void)FailState(*e, St::INVALIDATED, Rk::REJECTED, planning::ToString(impl_->safety_gate_reason), true); out_state = MakeView(*e); return Ret(sd, Res::SAFETY_INTERLOCK_BLOCKED, "safety_interlock_preempted_validate"); }
            if (e->state != St::CREATED) { out_state = MakeView(*e); return Ret(sd, PreemptStatus(e->state), "preempted_during_validate"); }
            if (!ok) { e->draft_sha256.clear(); e->lowered_program.reset(); e->restricted_ir_valid = false; e->result = Rk::REJECTED; detail::SetOutDetail(&e->fault_code, fail_code.empty() ? "VALIDATION_FAILED" : fail_code); out_state = MakeView(*e); vres = Res::VALIDATION_FAILED; vdet = ldet.empty() ? e->fault_code : ldet; }
            else { std::string p_id = req.program_id, m_id = req.module_name, r_id = req.request_id, i_k = req.idempotency_key;
                   e->lowered_program = std::move(lowered); e->draft_sha256 = std::move(draft_sha); e->semantic_node_count = e->lowered_program->semantic_flow.nodes.size(); e->seam_group_count = e->lowered_program->semantic_flow.groups.size();
                   e->restricted_ir_valid = true; e->program_id = std::move(p_id); e->module_name = std::move(m_id); e->request_id = std::move(r_id); e->idempotency_key = std::move(i_k); e->result = Rk::NONE; e->fault_code.clear(); (void)MoveState(*e, St::VALIDATED); out_state = MakeView(*e); } }
          return impl_->CommitIdem(ig, detail::BuildCachedFromView(vres, out_state, 0ULL, kDefaultTeachingPreviewPollAfterMs, vdet), vres, sd, vdet, &out_state);
    } catch (...) { out_state = {}; return Ret(sd, Res::INTERNAL_ERROR, "validate_exception"); }
}
TeachingOperationStatus TeachingOperationManager::PreviewOperation(const TeachingOperationCaller& caller, const TeachingOperationPreviewRequest& req, TeachingOperationPreviewAccepted& out_accepted, std::string* out_detail) noexcept {
    std::string* sd = SafeDet(out_detail, out_accepted); std::string det;
    try { out_accepted = {};
          if (const auto pst = impl_->Precheck(caller, Act::PREVIEW, nullptr, req.operation_id, req.request_id, req.idempotency_key, true, det); pst != Res::OK) { return Ret(sd, pst, det); }
          if (req.poll_after_ms < kMinTeachingPreviewPollAfterMs || req.poll_after_ms > kMaxTeachingPreviewPollAfterMs || !req.context || !req.context->world || !req.context->catalog) { return Ret(sd, Res::INVALID_ARGUMENT, "invalid_preview_request"); }
          if (impl_->preview_worker == nullptr) { return Ret(sd, Res::INTERNAL_ERROR, "preview_worker_unavailable"); }
          IdemOpGuard ig{}; Res ires = Res::OK;
          if (!impl_->GateIdem(caller, Act::PREVIEW, req.operation_id, req.request_id, req.idempotency_key, nullptr, [&](std::string& d) { return detail::ComputePreviewRequestDigest(req, d); }, ig, nullptr, nullptr, &out_accepted, nullptr, req.poll_after_ms, ires, det)) { return Ret(sd, ires, det); }
          Impl::OpSnap sn{}; Impl::InFlightGuard ifg{}; std::string op_id, draft_sha, prog_id, mod_name; std::shared_ptr<const LoweredTeachingProgram> lprog;
          { std::lock_guard<std::mutex> lk(impl_->mtx); OpEntry* e = nullptr; if (const auto fst = impl_->LockFind(caller, Act::PREVIEW, req.operation_id, true, true, e, det); fst != Res::OK) { return Ret(sd, fst, det); }
            if (!e->lowered_program || !planning::IsValidTeachingSha256Hex64(e->draft_sha256)) { return Ret(sd, Res::INVALID_OPERATION_STATE, "operation_missing_validated_draft"); }
            op_id = e->operation_id; draft_sha = e->draft_sha256; prog_id = e->program_id; mod_name = e->module_name; lprog = e->lowered_program; sn = Impl::SnapWorldCat(*e); impl_->ArmOp(*e, ifg); }
          TeachingOperationStateView drift_v{};
          if (const auto cst = impl_->CheckUnlockedCtx(*req.context, sn, op_id, St::VALIDATED, ifg, &drift_v, det); cst != Res::OK) {
              return (cst == Res::WORLD_OR_CATALOG_DRIFT) ? impl_->CommitIdem(ig, detail::BuildCachedFromView(cst, drift_v, 0ULL, req.poll_after_ms, det), cst, sd, det) : Ret(sd, cst, det);
          }
          TeachingPreviewRequest wreq{op_id, std::string{}, req.context, std::move(lprog), std::move(prog_id), std::move(mod_name), planning::kTeachingArtifactVerifierVersionV10, req.has_calibration, req.has_expected_pins, req.allow_repairable, req.calibration, req.expected_pins, req.optional_payload, req.optional_rated_envelope};
          uint64_t gen = 0ULL; std::weak_ptr<Impl> wimpl = impl_; TeachingPreviewWorker::CompletionCallback cb; const bool j_rec0 = impl_->JournalRec();
          { std::lock_guard<std::mutex> lk(impl_->mtx); auto* e = impl_->Find(op_id); if (e == nullptr) { ifg.Release(); return Ret(sd, Res::INTERNAL_ERROR, "operation_missing_before_preview"); }
            if (impl_->recovery_required || j_rec0) { impl_->recovery_required = true; (void)impl_->DoneOp(op_id, ifg); return Ret(sd, Res::RECOVERY_REQUIRED, "recovery_required_before_preview"); }
            if (impl_->safety_gate_blocked) { (void)FailState(*e, St::INVALIDATED, Rk::REJECTED, planning::ToString(impl_->safety_gate_reason), true); (void)impl_->DoneOp(op_id, ifg); return Ret(sd, Res::SAFETY_INTERLOCK_BLOCKED, "safety_interlock_before_preview"); }
            if (e->state != St::VALIDATED) { (void)impl_->DoneOp(op_id, ifg); return Ret(sd, PreemptStatus(e->state), "preempted_before_preview"); }
            for (const auto& o : impl_->ops) { if (o.state == St::PREVIEWING || o.needs_worker_cancel) { (void)impl_->DoneOp(op_id, ifg); return Ret(sd, Res::PREVIEW_BUSY, "workcell_preview_already_active"); } }
            gen = impl_->next_preview_gen + 1ULL; cb = [wimpl, op_id, gen](const TeachingPreviewArtifactHandle& a) { Impl::HandlePreviewDone(wimpl, op_id, gen, a); }; impl_->next_preview_gen = gen; e->preview_gen = gen; e->needs_worker_cancel = true; }
          std::string wdet; const auto ws = impl_->preview_worker->SubmitPreview(wreq, std::move(cb), &wdet); bool cancel_now = false; Res ret = Res::ACCEPTED; std::string rdet = "ACCEPTED"; TeachingOperationStateView snap_v{}; bool did_accept = false;
          { std::lock_guard<std::mutex> lk(impl_->mtx); auto* e = impl_->DoneOp(op_id, ifg); if (e == nullptr) { return Ret(sd, Res::INTERNAL_ERROR, "operation_missing_after_submit"); }
            if (ws == TeachingWorkerStatus::ACCEPTED) {
                e->preview_submitted_gen = gen; if (impl_->safety_gate_blocked && e->state == St::VALIDATED) { (void)FailState(*e, St::INVALIDATED, Rk::REJECTED, planning::ToString(impl_->safety_gate_reason), true); } else if (e->state == St::VALIDATED) { (void)MoveState(*e, St::PREVIEWING); }
                if (e->state == St::CANCELLING || e->state == St::CANCELLED || e->state == St::INVALIDATED || e->state == St::EXPIRED || e->state == St::RECOVERY_REQUIRED || e->state == St::FAULTED) { cancel_now = (e->preview_completed_gen < gen); rdet = "preempted_during_preview_submit"; ret = PreemptStatus(e->state); }
                else { e->approved_preview_req = std::make_shared<const TeachingPreviewRequest>(wreq); e->reverified_artifact.reset(); e->approved_tpl.reset(); e->pose_obs_rev = 0ULL; e->request_id = req.request_id; e->idempotency_key = req.idempotency_key; out_accepted = {op_id, draft_sha, e->state, true, req.poll_after_ms}; snap_v = MakeView(*e); did_accept = true; }
            } else { e->needs_worker_cancel = false;
                if (ws != TeachingWorkerStatus::PREVIEW_BUSY && e->state == St::VALIDATED) { (void)FailState(*e, St::FAULTED, Rk::ERROR, ToString(ws), true); }
                else if (e->state == St::CANCELLING) { (void)FailState(*e, St::CANCELLED, Rk::REJECTED, e->fault_code.empty() ? "OPERATION_CANCELLED" : e->fault_code, true); e->cancel_acknowledged = true; }
                ret = (ws == TeachingWorkerStatus::PREVIEW_BUSY) ? Res::PREVIEW_BUSY : ((ws == TeachingWorkerStatus::INVALID_REQUEST) ? Res::INVALID_ARGUMENT : Res::INTERNAL_ERROR); rdet = wdet.empty() ? std::string(ToString(ws)) : wdet;
            } }
          if (cancel_now) { const auto cw = impl_->preview_worker->CancelPreview(op_id, nullptr); if (cw == TeachingWorkerStatus::WORKER_STOPPED || cw == TeachingWorkerStatus::NOT_FOUND || cw == TeachingWorkerStatus::ALREADY_TERMINAL) { std::lock_guard<std::mutex> lk(impl_->mtx); if (auto* e = impl_->Find(op_id); e != nullptr && e->state == St::CANCELLING) { (void)FailState(*e, St::CANCELLED, Rk::REJECTED, e->fault_code.empty() ? "OPERATION_CANCELLED" : e->fault_code, true); e->cancel_acknowledged = true; } } }
          if (did_accept) { const auto cr = impl_->CommitIdem(ig, detail::BuildCachedFromView(Res::ACCEPTED, snap_v, 0ULL, req.poll_after_ms, rdet), ret, sd, rdet); if (cr == Res::RECOVERY_REQUIRED) { out_accepted.accepted = false; out_accepted.execution_state = St::RECOVERY_REQUIRED; } return cr; }
          return Ret(sd, ret, rdet);
    } catch (...) { out_accepted = {}; return Ret(sd, Res::INTERNAL_ERROR, "preview_exception"); }
}
TeachingOperationStatus TeachingOperationManager::BeginApproval(const TeachingOperationCaller& caller, const TeachingOperationBeginApprovalRequest& req, const planning::TeachingApprovalLiveSnapshot& live, planning::TeachingApprovalBeginResult& out_begin, TeachingOperationStateView* out_state, std::string* out_detail) noexcept {
    std::string* sd = SafeDet2(out_detail, out_begin, out_state); std::string det;
    try { ResetBeginOut(out_begin); if (out_state != nullptr) { *out_state = {}; }
          if (const auto pst = impl_->Precheck(caller, Act::BEGIN_APPROVAL, &live, req.operation_id, req.request_id, req.idempotency_key, true, det); pst != Res::OK) { return Ret(sd, pst, det); }
          if (!planning::IsSafeTeachingApprovalId(req.template_id) || !planning::IsValidTeachingSha256Hex64(req.expected_preview_hash) || req.expected_draft_revision == 0ULL) { return Ret(sd, Res::INVALID_ARGUMENT, "invalid_begin_approval_fields"); }
          if (impl_->approval_manager == nullptr) { return Ret(sd, Res::INTERNAL_ERROR, "approval_manager_unavailable"); }
          IdemOpGuard ig{}; Res ires = Res::OK;
          if (!impl_->GateIdem(caller, Act::BEGIN_APPROVAL, req.operation_id, req.request_id, req.idempotency_key, &live, [&](std::string& d) { return detail::ComputeBeginApprovalRequestDigest(req, d); }, ig, out_state, &out_begin.transaction, nullptr, nullptr, kDefaultTeachingPreviewPollAfterMs, ires, det)) { out_begin.one_time_challenge.clear(); return Ret(sd, ires, det); }
          planning::TeachingApprovalBeginRequest breq{}; TeachingPreviewArtifactHandle art; Impl::InFlightGuard ifg{};
          { std::lock_guard<std::mutex> lk(impl_->mtx); OpEntry* e = nullptr; if (const auto fst = impl_->LockFind(caller, Act::BEGIN_APPROVAL, req.operation_id, true, true, e, det, &live); fst != Res::OK) { return Ret(sd, fst, det); }
            if (!e->preview_artifact) { return Ret(sd, Res::INVALID_OPERATION_STATE, "missing_preview_artifact"); }
            if (req.expected_preview_hash != e->preview_hash || req.expected_draft_revision != e->draft_revision) { return Ret(sd, Res::WORLD_OR_CATALOG_DRIFT, "begin_approval_preview_or_draft_mismatch"); }
            art = e->preview_artifact; breq = {e->operation_id, req.template_id, e->draft_sha256, req.expected_preview_hash, art->trajectory_digest_sha256, e->world_id, e->world_revision, req.expected_draft_revision, req.requested_ttl_ns, art->pins, planning::TeachingApprovalState::PREVIEW_READY, (art->outcome == TeachingPreviewOutcome::PASS), req.has_client_supplied_approval_identity, req.legacy_two_bool_freeze_attempted, art.get(), req.template_record}; impl_->ArmOp(*e, ifg); }
          std::string adet; const auto ast = impl_->approval_manager->BeginApproval(breq, live, out_begin, &adet);
          TeachingOperationStateView sv{}; const auto fr = impl_->FinishApproval(req.operation_id, {}, St::PREVIEW_READY, ast, true, live.now_monotonic_ns, live.mastership_epoch, ifg, &sv, sd, adet, [&](OpEntry& e) { std::string ap_id = out_begin.transaction.approval_id, r_id = req.request_id, i_k = req.idempotency_key; e.approved_tpl = detail::CloneSkillTemplateRecord(req.template_record); e.approval_id = std::move(ap_id); e.authority_epoch = live.mastership_epoch; e.request_id = std::move(r_id); e.idempotency_key = std::move(i_k); (void)MoveState(e, St::REVIEW_OPEN); }, [&]() { ResetBeginOut(out_begin); });
          if (out_state != nullptr) { *out_state = sv; }
          if (fr == Res::OK) { const auto cr = impl_->CommitIdem(ig, detail::BuildCachedFromView(Res::OK, sv, live.daemon_boot_epoch, kDefaultTeachingPreviewPollAfterMs, "OK"), Res::OK, sd, "OK", out_state); if (cr != Res::OK) { ResetBeginOut(out_begin); (void)impl_->approval_manager->InvalidateActiveForOperation(req.operation_id, InvR::PERSISTENCE_ERROR, live.now_monotonic_ns, false); } return cr; }
          return fr;
    } catch (...) { ResetBeginOut(out_begin); if (out_state != nullptr) { *out_state = {}; } return Ret(sd, Res::INTERNAL_ERROR, "begin_approval_exception"); }
}
TeachingOperationStatus TeachingOperationManager::CommitApproval(const TeachingOperationCaller& caller, const TeachingOperationCommitApprovalRequest& req, const planning::TeachingApprovalLiveSnapshot& live, planning::TeachingApprovalTransaction& out_approved, TeachingOperationStateView* out_state, std::string* out_detail) noexcept {
    std::string* sd = SafeDet2(out_detail, out_approved, out_state); std::string det;
    try { out_approved = {}; if (out_state != nullptr) { *out_state = {}; }
          if (const auto pst = impl_->Precheck(caller, Act::COMMIT_APPROVAL, &live, req.operation_id, req.request_id, req.idempotency_key, true, det); pst != Res::OK) { return Ret(sd, pst, det); }
          if (!planning::IsSafeTeachingApprovalId(req.approval_id)) { return Ret(sd, Res::INVALID_ARGUMENT, "invalid_approval_id"); }
          if (impl_->approval_manager == nullptr) { return Ret(sd, Res::INTERNAL_ERROR, "approval_manager_unavailable"); }
          IdemOpGuard ig{}; Res ires = Res::OK;
          if (!impl_->GateIdem(caller, Act::COMMIT_APPROVAL, req.operation_id, req.request_id, req.idempotency_key, &live, [&](std::string& d) { return detail::ComputeCommitApprovalRequestDigest(caller, req, d); }, ig, out_state, &out_approved, nullptr, nullptr, kDefaultTeachingPreviewPollAfterMs, ires, det)) { return Ret(sd, ires, det); }
          planning::TeachingApprovalCommitRequest creq{}; SecretWiper sw{creq.one_time_challenge}; TeachingPreviewArtifactHandle art; Impl::InFlightGuard ifg{};
          { std::lock_guard<std::mutex> lk(impl_->mtx); OpEntry* e = nullptr; if (const auto fst = impl_->LockFind(caller, Act::COMMIT_APPROVAL, req.operation_id, true, true, e, det, &live); fst != Res::OK) { return Ret(sd, fst, det); }
            if (e->approval_id != req.approval_id || !e->preview_artifact) { return Ret(sd, Res::INVALID_OPERATION_STATE, "approval_id_mismatch"); }
            art = e->preview_artifact; creq = {req.approval_id, req.operation_id, req.preview_hash, req.one_time_challenge, req.expected_draft_revision, req.has_client_supplied_approval_identity, req.legacy_two_bool_freeze_attempted, art.get(), req.template_record}; impl_->ArmOp(*e, ifg); }
          std::string adet; const auto ast = impl_->approval_manager->CommitApproval(creq, live, out_approved, &adet);
          TeachingOperationStateView sv{}; const auto fr = impl_->FinishApproval(req.operation_id, req.approval_id, St::REVIEW_OPEN, ast, true, live.now_monotonic_ns, live.mastership_epoch, ifg, &sv, sd, adet, [&](OpEntry& e) { planning::TeachingApprovalTransaction tx_c = out_approved; std::string rcpt = out_approved.audit_receipt_id, r_id = req.request_id, i_k = req.idempotency_key; if (req.template_record != nullptr) { e.approved_tpl = detail::CloneSkillTemplateRecord(req.template_record); } e.approved_tx = std::move(tx_c); e.has_approved_tx = true; e.audit_receipt_id = std::move(rcpt); e.authority_epoch = live.mastership_epoch; e.request_id = std::move(r_id); e.idempotency_key = std::move(i_k); e.result = Rk::PASS; e.fault_code.clear(); (void)MoveState(e, St::APPROVED_SIM); }, [&]() { out_approved = {}; });
          if (out_state != nullptr) { *out_state = sv; }
          if (fr == Res::OK) { const auto cr = impl_->CommitIdem(ig, detail::BuildCachedFromView(Res::OK, sv, live.daemon_boot_epoch, kDefaultTeachingPreviewPollAfterMs, "OK"), Res::OK, sd, "OK", out_state); if (cr != Res::OK) { out_approved = {}; } return cr; }
          return fr;
    } catch (...) { out_approved = {}; if (out_state != nullptr) { *out_state = {}; } return Ret(sd, Res::INTERNAL_ERROR, "commit_approval_exception"); }
}
TeachingOperationStatus TeachingOperationManager::RejectApproval(const TeachingOperationCaller& caller, const TeachingOperationRejectApprovalRequest& req, const planning::TeachingApprovalLiveSnapshot& live, planning::TeachingApprovalTransaction& out_rejected, TeachingOperationStateView* out_state, std::string* out_detail) noexcept {
    std::string* sd = SafeDet2(out_detail, out_rejected, out_state); std::string det;
    try { out_rejected = {}; if (out_state != nullptr) { *out_state = {}; }
          if (const auto pst = impl_->Precheck(caller, Act::REJECT_APPROVAL, &live, req.operation_id, req.request_id, req.idempotency_key, true, det); pst != Res::OK) { return Ret(sd, pst, det); }
          if (!planning::IsSafeTeachingApprovalId(req.approval_id) || !planning::IsSafeTeachingApprovalId(req.reason_code)) { return Ret(sd, Res::INVALID_ARGUMENT, "invalid_reject_approval_fields"); }
          if (impl_->approval_manager == nullptr) { return Ret(sd, Res::INTERNAL_ERROR, "approval_manager_unavailable"); }
          IdemOpGuard ig{}; Res ires = Res::OK;
          if (!impl_->GateIdem(caller, Act::REJECT_APPROVAL, req.operation_id, req.request_id, req.idempotency_key, &live, [&](std::string& d) { return detail::ComputeRejectApprovalRequestDigest(req, d); }, ig, out_state, &out_rejected, nullptr, nullptr, kDefaultTeachingPreviewPollAfterMs, ires, det)) { return Ret(sd, ires, det); }
          Impl::InFlightGuard ifg{};
          { std::lock_guard<std::mutex> lk(impl_->mtx); OpEntry* e = nullptr; if (const auto fst = impl_->LockFind(caller, Act::REJECT_APPROVAL, req.operation_id, true, true, e, det, &live); fst != Res::OK) { return Ret(sd, fst, det); }
            if (e->approval_id != req.approval_id) { return Ret(sd, Res::INVALID_OPERATION_STATE, "approval_id_mismatch"); } impl_->ArmOp(*e, ifg); }
          std::string adet; const auto ast = impl_->approval_manager->RejectApproval({req.approval_id, req.operation_id, req.reason_code}, live, out_rejected, &adet);
          TeachingOperationStateView sv{}; const auto fr = impl_->FinishApproval(req.operation_id, req.approval_id, St::REVIEW_OPEN, ast, false, live.now_monotonic_ns, live.mastership_epoch, ifg, &sv, sd, adet, [&](OpEntry& e) { std::string r_id = req.request_id, i_k = req.idempotency_key; e.request_id = std::move(r_id); e.idempotency_key = std::move(i_k); (void)FailState(e, St::REJECTED, Rk::REJECTED, req.reason_code, true); }, [&]() { out_rejected = {}; });
          if (out_state != nullptr) { *out_state = sv; }
          if (fr == Res::OK) { const auto cr = impl_->CommitIdem(ig, detail::BuildCachedFromView(Res::OK, sv, live.daemon_boot_epoch, kDefaultTeachingPreviewPollAfterMs, "OK"), Res::OK, sd, "OK", out_state); if (cr != Res::OK) { out_rejected = {}; } return cr; }
          return fr;
    } catch (...) { out_rejected = {}; if (out_state != nullptr) { *out_state = {}; } return Ret(sd, Res::INTERNAL_ERROR, "reject_approval_exception"); }
}
TeachingOperationStatus TeachingOperationManager::StartSimulation(const TeachingOperationCaller& caller, const TeachingOperationStartRequest& req, const planning::TeachingApprovalLiveSnapshot& live, TeachingOperationStateView& out_state, std::string* out_detail) noexcept {
    std::string* sd = SafeDet(out_detail, out_state); std::string det;
    try { out_state = {};
          if (const auto pst = impl_->Precheck(caller, Act::START_SIMULATION, &live, req.operation_id, req.request_id, req.idempotency_key, true, det); pst != Res::OK) { return Ret(sd, pst, det); }
          if (!planning::IsSafeTeachingApprovalId(req.approval_id) || !planning::IsValidTeachingSha256Hex64(req.expected_preview_hash)) { return Ret(sd, Res::INVALID_ARGUMENT, "invalid_start_fields"); }
          if (impl_->approval_manager == nullptr) { return Ret(sd, Res::INTERNAL_ERROR, "approval_manager_unavailable"); }
          IdemOpGuard ig{}; Res ires = Res::OK;
          if (!impl_->GateIdem(caller, Act::START_SIMULATION, req.operation_id, req.request_id, req.idempotency_key, &live, [&](std::string& d) { return detail::ComputeStartSimRequestDigest(req, d); }, ig, &out_state, nullptr, nullptr, nullptr, kDefaultTeachingPreviewPollAfterMs, ires, det)) { return Ret(sd, ires, det); }
          TeachingPreviewArtifactHandle art, r_art; Impl::InFlightGuard ifg{};
          { std::lock_guard<std::mutex> lk(impl_->mtx); OpEntry* e = nullptr; if (const auto fst = impl_->LockFind(caller, Act::START_SIMULATION, req.operation_id, true, true, e, det, &live); fst != Res::OK) { return Ret(sd, fst, det); }
            if (!e->has_approved_tx || !e->preview_artifact || e->approval_id != req.approval_id || e->preview_hash != req.expected_preview_hash || (e->pose_obs_rev > 0ULL && (!e->reverified_artifact || e->reverified_artifact->preview_hash != e->preview_hash))) { const bool stale = (e->has_approved_tx && e->approval_id == req.approval_id && e->pose_obs_rev > 0ULL); return Ret(sd, stale ? Res::WORLD_OR_CATALOG_DRIFT : Res::APPROVAL_FAILED, stale ? "stale_pre_drift_preview_hash_rejected" : "approved_binding_mismatch"); } art = e->preview_artifact; r_art = e->reverified_artifact; impl_->ArmOp(*e, ifg); }
          planning::TeachingApprovalTransaction ltx{}; InvR inv_r = InvR::NONE; bool should_inv = false; std::string pdet;
          const auto pst = detail::VerifyAndPrepareStartSim(req.operation_id, art, r_art, req.approval_id, live, *impl_->approval_manager, impl_->journal, impl_->idempotency_store, impl_->replay_backend, ltx, inv_r, should_inv, pdet);
          if (pst != ApSt::OK) {
              if (should_inv && inv_r != InvR::NONE) { (void)impl_->approval_manager->InvalidateActiveForOperation(req.operation_id, inv_r, live.now_monotonic_ns, true); }
              std::lock_guard<std::mutex> lk(impl_->mtx); auto* e = impl_->DoneOp(req.operation_id, ifg); Res r = detail::MapApprovalStatus(pst);
              if (e != nullptr) { if (pst == ApSt::PERSISTENCE_FAILED) { impl_->recovery_required = true; (void)FailState(*e, St::RECOVERY_REQUIRED, Rk::ERROR, pdet, true); } else if (e->state != St::APPROVED_SIM) { r = PreemptStatus(e->state); } else if (should_inv) { (void)FailState(*e, St::INVALIDATED, Rk::REJECTED, pdet, true); } out_state = MakeView(*e); }
              return Ret(sd, r, pdet);
          }
          const bool j_rec = IsRecoveryRequired(); if (j_rec && impl_->replay_backend != nullptr) { (void)impl_->replay_backend->AuthorizePoseReverifiedReplay(req.operation_id, nullptr, nullptr, nullptr); }
          { std::lock_guard<std::mutex> lk(impl_->mtx); auto* e = impl_->Find(req.operation_id); if (e == nullptr) { ifg.Release(); return Ret(sd, Res::INTERNAL_ERROR, "operation_missing_before_replay"); }
            if (impl_->recovery_required || j_rec) { impl_->recovery_required = true; (void)impl_->DoneOp(req.operation_id, ifg); out_state = MakeView(*e); return Ret(sd, Res::RECOVERY_REQUIRED, "recovery_required_before_replay"); }
            { InvR gir = InvR::NONE; Res gr = Res::OK; if (impl_->IsHmiPostGateBlocked(live.mastership_epoch, gir, gr)) { e->last_inv_reason = gir; (void)FailState(*e, St::INVALIDATED, Rk::REJECTED, planning::ToString(gir), true); (void)impl_->DoneOp(req.operation_id, ifg); out_state = MakeView(*e); return Ret(sd, gr, "interlock_before_replay_start"); } }
            if (e->state != St::APPROVED_SIM) { (void)impl_->DoneOp(req.operation_id, ifg); out_state = MakeView(*e); return Ret(sd, PreemptStatus(e->state), "preempted_before_replay_start"); }
            std::string r_id = req.request_id, i_k = req.idempotency_key; e->authority_epoch = live.mastership_epoch; e->request_id = std::move(r_id); e->idempotency_key = std::move(i_k); e->needs_replay_stop = true; (void)MoveState(*e, St::REPLAYING); }
          std::string rdet; const auto rst = (impl_->replay_backend != nullptr) ? impl_->replay_backend->StartVerifiedReplay(req.operation_id, r_art ? r_art : art, ltx, &rdet) : Res::OK;
          bool stop_now = false; Res ret = Res::OK; std::string fdet = "OK"; TeachingOperationStateView view{}; bool have_v = false;
          { std::lock_guard<std::mutex> lk(impl_->mtx); auto* e = impl_->DoneOp(req.operation_id, ifg); if (e == nullptr) { return Ret(sd, Res::INTERNAL_ERROR, "operation_missing_after_replay_start"); }
            if (rst != Res::OK) { e->needs_replay_stop = false; if (e->state == St::REPLAYING) { (void)FailState(*e, St::FAULTED, Rk::ERROR, rdet.empty() ? "REPLAY_REJECTED" : rdet); ret = Res::REPLAY_REJECTED; fdet = rdet.empty() ? "REPLAY_REJECTED" : rdet; } else { if (e->state == St::CANCELLING) { (void)FailState(*e, St::CANCELLED, Rk::REJECTED, e->fault_code.empty() ? "OPERATION_CANCELLED" : e->fault_code, true); e->cancel_acknowledged = true; } ret = PreemptStatus(e->state); fdet = "preempted_during_replay_start"; } }
            else if (e->state == St::COMPLETED) { ret = Res::OK; fdet = "COMPLETED"; } else if (e->state == St::FAULTED) { ret = Res::REPLAY_REJECTED; fdet = e->fault_code.empty() ? "REPLAY_FAULTED" : e->fault_code; }
            else if (e->state != St::REPLAYING) { stop_now = (impl_->replay_backend != nullptr && e->state != St::CANCELLED); fdet = "preempted_during_replay_start"; ret = PreemptStatus(e->state); }
            else if (InvR gir = InvR::NONE; impl_->IsHmiPostGateBlocked(live.mastership_epoch, gir, ret)) { e->last_inv_reason = gir; (void)FailState(*e, St::INVALIDATED, Rk::REJECTED, planning::ToString(gir), true); stop_now = (impl_->replay_backend != nullptr); fdet = "interlock_during_replay_start"; }
            TryCaptureView(*e, &out_state, view, have_v); }
          if (stop_now) { (void)impl_->replay_backend->RequestStopReplay(req.operation_id, nullptr); }
          if (have_v) { out_state = std::move(view); }
          if (ret == Res::OK || ret == Res::REPLAY_REJECTED) { return impl_->CommitIdem(ig, detail::BuildCachedFromView(ret, out_state, live.daemon_boot_epoch, kDefaultTeachingPreviewPollAfterMs, fdet), ret, sd, fdet, &out_state); }
          return Ret(sd, ret, fdet);
    } catch (...) { out_state = {}; return Ret(sd, Res::INTERNAL_ERROR, "start_simulation_exception"); }
}
TeachingOperationStatus TeachingOperationManager::GetOperationState(const TeachingOperationCaller& caller, std::string_view operation_id, TeachingOperationStateView& out_state, std::string* out_detail) const noexcept {
    std::string* sd = SafeDet(out_detail, out_state); std::string det;
    try { const std::string id(operation_id); out_state = {}; std::lock_guard<std::mutex> lk(impl_->mtx); const OpEntry* e = nullptr; if (const auto st = impl_->FindForRead(caller, id, e, det); st != Res::OK) { return Ret(sd, st, det); } out_state = MakeView(*e); return Ret(sd, Res::OK, "OK"); } catch (...) { out_state = {}; return Ret(sd, Res::INTERNAL_ERROR, "get_state_exception"); }
}
TeachingOperationStatus TeachingOperationManager::GetDiagnosticProjection(const TeachingOperationCaller& caller, std::string_view operation_id, std::string& out_diagnostic_json, std::string* out_detail) const noexcept {
    std::string* sd = (out_detail == &out_diagnostic_json) ? nullptr : out_detail; std::string det;
    try { const std::string id(operation_id); out_diagnostic_json.clear(); std::lock_guard<std::mutex> lk(impl_->mtx); const OpEntry* e = nullptr; if (const auto st = impl_->FindForRead(caller, id, e, det); st != Res::OK) { return Ret(sd, st, det); }
          if (e->state == St::RECOVERY_REQUIRED) { return Ret(sd, Res::RECOVERY_REQUIRED, "operation_locked_recovery_required"); } if (IsStaleReadState(e->state)) { return Ret(sd, Res::INVALID_OPERATION_STATE, "diagnostic_invalidated_or_terminal"); }
          const auto& da = e->reverified_artifact ? e->reverified_artifact : e->preview_artifact; if (!da || !da->has_preview_diagnostic) { return Ret(sd, Res::NOT_FOUND, "preview_diagnostic_unavailable"); } out_diagnostic_json = (caller.principal == planning::TeachingHmiPrincipalKind::TEACHING_PROPOSAL_ONLY) ? da->llm_diagnostic_json : da->hmi_diagnostic_json;
          return out_diagnostic_json.empty() ? Ret(sd, Res::NOT_FOUND, "diagnostic_projection_empty") : Ret(sd, Res::OK, "OK");
    } catch (...) { out_diagnostic_json.clear(); return Ret(sd, Res::INTERNAL_ERROR, "get_diagnostic_exception"); }
}
TeachingOperationStatus TeachingOperationManager::GetPreviewArtifact(const TeachingOperationCaller& caller, std::string_view operation_id, TeachingPreviewArtifactHandle& out_artifact, std::string* out_detail) const noexcept {
    std::string det;
    try { const std::string id(operation_id); out_artifact.reset();
          if (const auto cst = detail::CheckCallerBasicAndActionCapability(caller, Act::CANCEL, det); cst != Res::OK) { return Ret(out_detail, cst, det); }
          if (!planning::IsSafeTeachingApprovalId(id)) { return Ret(out_detail, Res::INVALID_ARGUMENT, "invalid_operation_id"); }
          std::lock_guard<std::mutex> lk(impl_->mtx); const auto* e = impl_->Find(id); if (e == nullptr) { return Ret(out_detail, Res::NOT_FOUND, "operation_not_found"); }
          if (e->state == St::RECOVERY_REQUIRED) { return Ret(out_detail, Res::RECOVERY_REQUIRED, "operation_locked_recovery_required"); } if (IsStaleReadState(e->state)) { return Ret(out_detail, Res::INVALID_OPERATION_STATE, "preview_artifact_invalidated_or_terminal"); }
          const auto& pa = e->reverified_artifact ? e->reverified_artifact : e->preview_artifact; if (!pa) { return Ret(out_detail, Res::NOT_FOUND, "preview_artifact_not_ready"); } out_artifact = pa; return Ret(out_detail, Res::OK, "OK");
    } catch (...) { out_artifact.reset(); return Ret(out_detail, Res::INTERNAL_ERROR, "get_artifact_exception"); }
}
TeachingOperationStatus TeachingOperationManager::CancelOperation(const TeachingOperationCaller& caller, const TeachingOperationCancelRequest& req, TeachingOperationCancelResult& out_result, std::string* out_detail) noexcept {
    std::string* sd = SafeDet(out_detail, out_result); std::string det;
    try { out_result = {};
          if (const auto pst = impl_->Precheck(caller, Act::CANCEL, nullptr, req.operation_id, req.request_id, req.idempotency_key, false, det); pst != Res::OK) { return Ret(sd, pst, det); }
          if (!SafeOpt(req.reason_code)) { return Ret(sd, Res::INVALID_ARGUMENT, "invalid_cancel_reason_code"); }
          IdemOpGuard ig{}; Res ires = Res::OK;
          if (!impl_->GateIdem(caller, Act::CANCEL, req.operation_id, req.request_id, req.idempotency_key, nullptr, [&](std::string& d) { return detail::ComputeCancelRequestDigest(req, d); }, ig, nullptr, nullptr, nullptr, &out_result, kDefaultTeachingPreviewPollAfterMs, ires, det)) { return Ret(sd, ires, det); }
          bool stop_w = false, cancel_w = false, stop_r = false, revoke_a = false; uint64_t seen_gen = 0ULL; TeachingOperationStateView csnap{};
          { std::lock_guard<std::mutex> lk(impl_->mtx); OpEntry* e = nullptr; if (const auto fst = impl_->LockFind(caller, Act::CANCEL, req.operation_id, false, false, e, det); fst != Res::OK) { return Ret(sd, fst, det); }
            revoke_a = !e->approval_id.empty() || (e->in_flight && e->state == St::PREVIEW_READY); stop_w = (e->state == St::PREVIEWING); cancel_w = (stop_w || e->needs_worker_cancel); stop_r = (e->state == St::REPLAYING); seen_gen = e->preview_gen;
            e->request_id = req.request_id; e->idempotency_key = req.idempotency_key; e->cancel_acknowledged = true; e->last_inv_reason = InvR::OPERATION_CANCELLED;
            (void)FailState(*e, (stop_w || stop_r) ? St::CANCELLING : St::CANCELLED, Rk::REJECTED, req.reason_code.empty() ? "OPERATION_CANCELLED" : req.reason_code, !(stop_w || stop_r)); out_result = {e->operation_id, e->state, true, IsTerminalTeachingOperationState(e->state)}; csnap = MakeView(*e); }
          if (revoke_a && impl_->approval_manager != nullptr) { (void)impl_->approval_manager->InvalidateActiveForOperation(req.operation_id, InvR::OPERATION_CANCELLED, req.now_monotonic_ns, true); }
          TeachingWorkerStatus wcs = (cancel_w && impl_->preview_worker != nullptr) ? impl_->preview_worker->CancelPreview(req.operation_id, nullptr) : TeachingWorkerStatus::OK;
          if (impl_->replay_backend != nullptr) { (void)impl_->replay_backend->AuthorizePoseReverifiedReplay(req.operation_id, nullptr, nullptr, nullptr); if (stop_r) { (void)impl_->replay_backend->RequestStopReplay(req.operation_id, nullptr); } }
          { std::lock_guard<std::mutex> lk(impl_->mtx); if (auto* e = impl_->Find(req.operation_id); e != nullptr) { if (stop_w && e->state == St::CANCELLING && !e->in_flight && e->preview_submitted_gen == seen_gen && (wcs == TeachingWorkerStatus::WORKER_STOPPED || wcs == TeachingWorkerStatus::NOT_FOUND || wcs == TeachingWorkerStatus::ALREADY_TERMINAL)) { (void)FailState(*e, St::CANCELLED, Rk::REJECTED, e->fault_code.empty() ? "OPERATION_CANCELLED" : e->fault_code, true); } out_result.execution_state = e->state; out_result.terminal = IsTerminalTeachingOperationState(e->state); csnap = MakeView(*e); } }
          const Res cres = out_result.terminal ? Res::OK : Res::ACCEPTED;
          return impl_->CommitIdem(ig, detail::BuildCachedFromView(cres, csnap, 0ULL, kDefaultTeachingPreviewPollAfterMs, ToString(out_result.execution_state)), cres, sd, ToString(out_result.execution_state), nullptr, true);
    } catch (...) { out_result = {}; return Ret(sd, Res::INTERNAL_ERROR, "cancel_exception"); }
}
TeachingOperationStatus TeachingOperationManager::CompleteReplay(std::string_view operation_id, bool succeeded, std::string_view fault_code, std::string* out_detail) noexcept {
    try { const std::string id(operation_id), fc(fault_code); if (!planning::IsSafeTeachingApprovalId(id) || !SafeOpt(fc)) { return Ret(out_detail, Res::INVALID_ARGUMENT, "invalid_complete_replay_args"); }
          std::lock_guard<std::mutex> lk(impl_->mtx); auto* e = impl_->Find(id); if (e == nullptr) { return Ret(out_detail, Res::NOT_FOUND, "operation_not_found"); }
          if (e->state == St::CANCELLING && e->needs_replay_stop) { (void)FailState(*e, St::CANCELLED, Rk::REJECTED, e->fault_code.empty() ? "OPERATION_CANCELLED" : e->fault_code, true); e->cancel_acknowledged = true; return Ret(out_detail, Res::OK, "CANCELLED"); }
          if (e->state != St::REPLAYING) { return Ret(out_detail, Res::INVALID_OPERATION_STATE, "operation_not_replaying"); }
          if (succeeded) { (void)MoveState(*e, St::COMPLETED); e->result = Rk::PASS; e->fault_code.clear(); return Ret(out_detail, Res::OK, "COMPLETED"); }
          (void)FailState(*e, St::FAULTED, Rk::ERROR, fc.empty() ? "REPLAY_FAULTED" : fc); return Ret(out_detail, Res::OK, "FAULTED");
    } catch (...) { return Ret(out_detail, Res::INTERNAL_ERROR, "complete_replay_exception"); }
}
TeachingOperationStatus TeachingOperationManager::AcknowledgeReplayStopped(std::string_view operation_id, std::string* out_detail) noexcept {
    try { const std::string id(operation_id); if (!planning::IsSafeTeachingApprovalId(id)) { return Ret(out_detail, Res::INVALID_ARGUMENT, "invalid_operation_id"); }
          std::lock_guard<std::mutex> lk(impl_->mtx); auto* e = impl_->Find(id); if (e == nullptr) { return Ret(out_detail, Res::NOT_FOUND, "operation_not_found"); }
          if (e->state != St::CANCELLING || !e->needs_replay_stop) { return Ret(out_detail, Res::INVALID_OPERATION_STATE, "operation_not_cancelling_replay"); }
          (void)FailState(*e, St::CANCELLED, Rk::REJECTED, e->fault_code.empty() ? "OPERATION_CANCELLED" : e->fault_code, true); e->cancel_acknowledged = true; return Ret(out_detail, Res::OK, "CANCELLED");
    } catch (...) { return Ret(out_detail, Res::INTERNAL_ERROR, "ack_replay_stop_exception"); }
}
std::size_t TeachingOperationManager::OnSafetyInterlock(InvR reason, uint64_t now_monotonic_ns, std::string_view fault_code) noexcept {
    std::size_t affected = 0u;
    try { const InvR sr = detail::SanitizeInterlockReason(reason); std::vector<std::string> w_ids, r_ids; const std::string_view fc = (!fault_code.empty() && planning::IsSafeTeachingApprovalId(fault_code)) ? fault_code : std::string_view(planning::ToString(sr));
          { std::lock_guard<std::mutex> lk(impl_->mtx); for (auto& e : impl_->ops) { if (!IsActiveTeachingOperationState(e.state)) { continue; } CollectStopIds(e, w_ids, r_ids); e.last_inv_reason = sr; if (FailState(e, St::INVALIDATED, Rk::REJECTED, fc, true)) { ++affected; } } }
          if (impl_->approval_manager != nullptr) { (void)impl_->approval_manager->InvalidateAllActive(sr, now_monotonic_ns, true); } impl_->StopCollectedUnlocked(w_ids, r_ids); } catch (...) {} return affected;
}
std::size_t TeachingOperationManager::OnAuthorityInterlock(InvR reason, uint64_t now_monotonic_ns, uint64_t invalidated_epoch, std::string_view fault_code) noexcept {
    std::size_t affected = 0u; if (!impl_) { return 0u; } try { const InvR sr = detail::SanitizeInterlockReason(reason); std::vector<std::string> w_ids, r_ids; const std::string_view fc = (!fault_code.empty() && planning::IsSafeTeachingApprovalId(fault_code)) ? fault_code : std::string_view(planning::ToString(sr));
        { std::lock_guard<std::mutex> lk(impl_->mtx); if (invalidated_epoch > impl_->last_invalidated_hmi_epoch) { impl_->last_invalidated_hmi_epoch = invalidated_epoch; } for (auto& e : impl_->ops) { if (!IsActiveTeachingOperationState(e.state)) { continue; } const bool hmi_op = (e.state == St::REVIEW_OPEN || e.state == St::APPROVED_SIM || e.state == St::REPLAYING || !e.approval_id.empty() || (e.in_flight && e.state == St::PREVIEW_READY) || (e.state == St::CANCELLING && e.needs_replay_stop) || IsMachineHmiPrincipal(e.owner_principal)); if (!hmi_op || (invalidated_epoch > 0ULL && e.authority_epoch > invalidated_epoch)) { continue; } if (invalidated_epoch == 0ULL && sr != InvR::ROLE_CHANGED && e.authority_epoch > impl_->last_invalidated_hmi_epoch) { impl_->last_invalidated_hmi_epoch = e.authority_epoch; } CollectStopIds(e, w_ids, r_ids); e.last_inv_reason = sr; if (FailState(e, St::INVALIDATED, Rk::REJECTED, fc, true)) { ++affected; } } }
        if (impl_->approval_manager != nullptr) { (void)impl_->approval_manager->InvalidateAllActive(sr, now_monotonic_ns, true); } impl_->StopCollectedUnlocked(w_ids, r_ids); } catch (...) {} return affected;
}
std::size_t TeachingOperationManager::OnTeachingSessionDisconnected(std::string_view teaching_session_id, uint64_t now_monotonic_ns, std::string_view reason_code, bool cancel_unreviewed_preview_ready) noexcept {
    (void)now_monotonic_ns; std::size_t affected = 0u; if (!impl_) { return 0u; } try { if (!teaching_session_id.empty() && !planning::IsSafeTeachingApprovalId(teaching_session_id)) { return 0u; } std::vector<std::string> w_ids; const std::string_view fc = (!reason_code.empty() && planning::IsSafeTeachingApprovalId(reason_code)) ? reason_code : std::string_view("TEACHING_SESSION_DISCONNECTED");
        { std::lock_guard<std::mutex> lk(impl_->mtx); if (!teaching_session_id.empty()) { impl_->MarkDeadTeachSess(teaching_session_id); } for (auto& e : impl_->ops) { if (e.owner_principal != planning::TeachingHmiPrincipalKind::TEACHING_PROPOSAL_ONLY || (!teaching_session_id.empty() && e.owner_session_id != teaching_session_id)) { continue; } if (teaching_session_id.empty()) { impl_->MarkDeadTeachSess(e.owner_session_id); } const bool match_st = (e.state == St::CREATED || e.state == St::VALIDATED || e.state == St::PREVIEWING || (e.state == St::CANCELLING && e.needs_worker_cancel && !e.needs_replay_stop) || (cancel_unreviewed_preview_ready && e.state == St::PREVIEW_READY && e.approval_id.empty() && !e.in_flight)); if (!match_st) { continue; } if (e.state == St::PREVIEWING || e.needs_worker_cancel) { try { w_ids.push_back(e.operation_id); } catch (...) {} } e.last_inv_reason = InvR::OPERATION_CANCELLED; e.cancel_acknowledged = true; if (FailState(e, St::CANCELLED, Rk::REJECTED, fc, true)) { ++affected; } } }
        if (impl_->preview_worker != nullptr) { for (const auto& id : w_ids) { (void)impl_->preview_worker->CancelPreview(id, nullptr); } } } catch (...) {} return affected;
}
void TeachingOperationManager::SetSafetyGateBlocked(bool blocked, InvR active_reason, bool hmi_authority_blocked) noexcept { if (!impl_) { return; } try { const InvR sr = blocked ? detail::SanitizeInterlockReason(active_reason) : InvR::NONE; std::lock_guard<std::mutex> lk(impl_->mtx); impl_->safety_gate_blocked = blocked; impl_->safety_gate_reason = sr; impl_->hmi_authority_blocked = hmi_authority_blocked; } catch (...) {} }
std::size_t TeachingOperationManager::ExpireStale(uint64_t now_monotonic_ns) noexcept {
    std::size_t expired = 0u;
    try { if (impl_->approval_manager == nullptr) { return 0u; } (void)impl_->approval_manager->ExpireStale(now_monotonic_ns); std::vector<std::pair<std::string, std::string>> open_ops;
          { std::lock_guard<std::mutex> lk(impl_->mtx); for (const auto& e : impl_->ops) { if (e.state == St::REVIEW_OPEN && !e.approval_id.empty()) { open_ops.emplace_back(e.operation_id, e.approval_id); } } }
          for (const auto& kv : open_ops) { planning::TeachingApprovalTransaction tx{}; if (impl_->approval_manager->GetTransaction(kv.second, tx) != ApSt::OK || (tx.state != planning::TeachingApprovalState::EXPIRED && tx.state != planning::TeachingApprovalState::INVALIDATED)) { continue; } std::lock_guard<std::mutex> lk(impl_->mtx); if (auto* e = impl_->Find(kv.first); e != nullptr && e->state == St::REVIEW_OPEN) { const auto tgt = (tx.state == planning::TeachingApprovalState::EXPIRED) ? St::EXPIRED : St::INVALIDATED; if (FailState(*e, tgt, Rk::REJECTED, tgt == St::EXPIRED ? "APPROVAL_EXPIRED" : planning::ToString(tx.invalidation_reason), true)) { ++expired; } } }
    } catch (...) {} return expired;
}
TeachingOperationStatus TeachingOperationManager::ReconcileWithJournal(uint64_t current_boot_epoch, std::string* out_detail) noexcept {
    try { if (impl_->journal == nullptr && impl_->idempotency_store == nullptr) { return Ret(out_detail, Res::INVALID_ARGUMENT, "journal_not_configured"); } if (current_boot_epoch == 0ULL) { return Ret(out_detail, Res::INVALID_ARGUMENT, "invalid_boot_epoch"); }
          bool need_rec = false; std::string jdet; std::vector<planning::TeachingRecoveredApprovalRecord> recs;
          if (impl_->journal != nullptr) { planning::TeachingJournalRecoveryReport rep{}; const auto jst = impl_->journal->Recover(current_boot_epoch, rep, &jdet); recs = impl_->journal->ListRecords(); need_rec = (jst != planning::TeachingJournalStatus::OK || rep.recovery_required || rep.journal_corrupt); }
          if (impl_->idempotency_store != nullptr) { TeachingIdempotencyRecoveryReport irep{}; std::string idet; const auto ist = impl_->idempotency_store->Recover(current_boot_epoch, irep, &idet); if (ist != TeachingIdempotencyStatus::OK || irep.recovery_required || irep.journal_corrupt) { need_rec = true; if (jdet.empty() || jdet == "OK") { jdet = idet; } } }
          std::vector<std::string> w_ids, r_ids;
          { std::lock_guard<std::mutex> lk(impl_->mtx); impl_->recovery_required = need_rec;
            for (auto& e : impl_->ops) { if (!IsActiveTeachingOperationState(e.state)) { continue; } CollectStopIds(e, w_ids, r_ids); e.last_inv_reason = InvR::DAEMON_RESTART; (void)FailState(e, need_rec ? St::RECOVERY_REQUIRED : St::INVALIDATED, need_rec ? Rk::ERROR : Rk::REJECTED, "DAEMON_RESTART_RECONCILED", true); }
            impl_->SyncRecoveredRecords(recs); }
          if (impl_->approval_manager != nullptr) { (void)impl_->approval_manager->InvalidateAllActive(InvR::DAEMON_RESTART, 0ULL, true); }
          impl_->StopCollectedUnlocked(w_ids, r_ids); return Ret(out_detail, need_rec ? Res::RECOVERY_REQUIRED : Res::OK, jdet.empty() ? "OK" : jdet);
    } catch (...) { try { std::lock_guard<std::mutex> lk(impl_->mtx); impl_->recovery_required = true; } catch (...) {} return Ret(out_detail, Res::INTERNAL_ERROR, "reconcile_exception"); }
}
TeachingOperationStatus TeachingOperationManager::ReverifyApprovedPose(const TeachingOperationCaller& caller, std::string_view operation_id, const TeachingPoseObservation& observation, const planning::TeachingApprovalLiveSnapshot& live, TeachingPoseReverificationArtifact& out_reverified, TeachingOperationStateView* out_state, std::string* out_detail) noexcept {
    std::string* sd = SafeDet2(out_detail, out_reverified, out_state); std::string det; try { const std::string id(operation_id); const TeachingPoseObservation obs = observation; out_reverified = {}; if (out_state != nullptr) { *out_state = {}; } if (const auto pst = detail::PrecheckPoseReverifyArgs(caller, id, live, impl_->approval_manager, impl_->journal, impl_->idempotency_store, det); pst != Res::OK) { return Ret(sd, pst, det); } std::shared_ptr<const TeachingPreviewRequest> preq; std::shared_ptr<const planning::SkillTemplateRecord> tpl; TeachingPreviewArtifactHandle nom_art; std::string ap_id; uint64_t prev_rev = 0ULL; Impl::InFlightGuard ifg{}; { std::lock_guard<std::mutex> lk(impl_->mtx); OpEntry* e = nullptr; if (const auto fst = impl_->LockFind(caller, Act::START_SIMULATION, id, true, true, e, det, &live); fst != Res::OK) { return Ret(sd, fst, det); } if (!e->has_approved_tx || !e->preview_artifact || !e->approved_preview_req || e->approval_id.empty()) { return Ret(sd, Res::APPROVAL_FAILED, "missing_committed_approval_context"); } if (live.mastership_active && live.mastership_epoch == e->approved_tx.mastership_epoch && live.mastership_owner_client_id == e->approved_tx.owner_client_id && (caller.client_id != e->approved_tx.owner_client_id || caller.session_id != e->approved_tx.operator_session_id)) { return Ret(sd, Res::AUTHORITY_DENIED, "approval_belongs_to_different_hmi_owner"); } preq = e->approved_preview_req; tpl = e->approved_tpl; nom_art = e->preview_artifact; ap_id = e->approval_id; prev_rev = e->pose_obs_rev; impl_->ArmOp(*e, ifg); } InvR inv_r = InvR::NONE, late_r = InvR::SAFETY_FAULT; Res gate_r = Res::OK; bool should_inv = false, perm_ok = false, rev_g = false, inv_ap = false; TeachingPoseReverificationArtifact rev{}; Res r = detail::RunUnlockedPoseReverification(id, *preq, nom_art, tpl.get(), ap_id, prev_rev, obs, live, *impl_->approval_manager, impl_->journal, impl_->idempotency_store, impl_->replay_backend, inv_r, should_inv, perm_ok, rev, det); const bool p_rec = impl_->JournalRec() || impl_->IdemRec(); { std::lock_guard<std::mutex> lk(impl_->mtx); auto* e = impl_->DoneOp(id, ifg); if (e == nullptr) { return Ret(sd, Res::INTERNAL_ERROR, "operation_missing_after_pose_reverify"); } if (r == Res::RECOVERY_REQUIRED || impl_->recovery_required || p_rec) { impl_->recovery_required = true; rev_g = true; inv_ap = true; (void)FailState(*e, St::RECOVERY_REQUIRED, Rk::ERROR, det.empty() ? "PERSISTENCE_FAILED" : det, true); r = Res::RECOVERY_REQUIRED; } else if (impl_->IsHmiPostGateBlocked(live.mastership_epoch, late_r, gate_r)) { rev_g = true; inv_ap = true; e->last_inv_reason = late_r; (void)FailState(*e, St::INVALIDATED, Rk::REJECTED, planning::ToString(late_r), true); r = gate_r; det = "interlock_during_pose_reverify"; } else if (e->state != St::APPROVED_SIM) { rev_g = true; inv_ap = (r == Res::OK); late_r = e->last_inv_reason; r = PreemptStatus(e->state); det = "preempted_during_pose_reverify"; } else if (r == Res::OK) { e->reverified_artifact = rev.execution_artifact; e->preview_hash = rev.reverified_preview_hash; e->pose_obs_rev = rev.observation_revision; e->authority_epoch = live.mastership_epoch; out_reverified = std::move(rev); det = "OK"; } else if (should_inv) { (void)FailState(*e, St::INVALIDATED, Rk::REJECTED, det.empty() ? "WORLD_OR_PIN_DRIFT" : det, true); } if (out_state != nullptr) { *out_state = MakeView(*e); } } if (rev_g && impl_->replay_backend != nullptr) { (void)impl_->replay_backend->AuthorizePoseReverifiedReplay(id, nullptr, nullptr, nullptr); } if (inv_ap) { (void)impl_->approval_manager->InvalidateActiveForOperation(id, late_r, live.now_monotonic_ns, true); } return Ret(sd, r, det); } catch (...) { out_reverified = {}; if (out_state != nullptr) { *out_state = {}; } return Ret(sd, Res::INTERNAL_ERROR, "reverify_pose_exception"); } }
}  // namespace robotcontroller::exec

// Non-RT SIM-Only Hardware-Isolated Verified Trace Replay Backend (AI-TEACH-01-CF08C, R3).
// D1-A: Compile-time hardware-isolated (<=330L, 25 inline !IsComplete static_asserts, 0 nlohmann/windows/motion/weld/IPC).
// D3-A: Streams ONLY sealed PASS artifacts (nominal or pose-reverified), visual WELD_BARRIER markers only, 0 deadlock.
#include "robotcontroller/exec/TeachingTraceReplay.hpp"
#include "robotcontroller/exec/TeachingPreviewContext.hpp"
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <type_traits>
#include <utility>
#include <vector>
#if defined(NLOHMANN_JSON_VERSION_MAJOR)
#error "TeachingTraceReplay.cpp must not pull in nlohmann/json.hpp"
#endif
#if defined(_WINDOWS_) || defined(WIN32_LEAN_AND_MEAN)
#error "TeachingTraceReplay.cpp must not pull in Windows.h"
#endif
namespace robotcontroller::jobs { class MotionSimRunner; class JobManager; class IMotionFeedbackPort; }
namespace robotcontroller::exec { class HybridBurstOrchestrator; class BoundedAutonomyGateEngine; class VlaServoStreamEngine; class BurstStepTrackerN; }
namespace robotcontroller::ipc { struct CellSharedContext; class ControllerDaemonHost; class IpcDispatcher; class ZmqIpcServer; class ControlAuthorityManager; class AutonomyTemplateIpcModule; class ScanToWeldCoordinator; }
namespace robotcontroller::welding { class IWeldProcessPort; class WeldProcessController; }
namespace robotcontroller::planning { class ApprovedSkillTemplateRegistry; class FrameCatalogRegistry; class WorkspaceZoneRegistry; class ToolCatalogRegistry; class TeachingTransactionJournal; class ITeachingJournalStorageOps; }
namespace robotcontroller::adapters { class MailboxFeedbackPort; }
namespace robotcontroller::dataplane { class SessionEventLogger; class WeldProcessLogger; }
namespace {
template <typename T, typename = void> struct IsComplete : std::false_type {};
template <typename T> struct IsComplete<T, std::void_t<decltype(sizeof(T))>> : std::true_type {};
static_assert(!IsComplete<robotcontroller::jobs::MotionSimRunner>::value, "MotionSimRunner leaked");
static_assert(!IsComplete<robotcontroller::jobs::JobManager>::value, "JobManager leaked");
static_assert(!IsComplete<robotcontroller::jobs::IMotionFeedbackPort>::value, "IMotionFeedbackPort leaked");
static_assert(!IsComplete<robotcontroller::exec::HybridBurstOrchestrator>::value, "HybridBurstOrchestrator leaked");
static_assert(!IsComplete<robotcontroller::exec::BoundedAutonomyGateEngine>::value, "BoundedAutonomyGateEngine leaked");
static_assert(!IsComplete<robotcontroller::exec::VlaServoStreamEngine>::value, "VlaServoStreamEngine leaked");
static_assert(!IsComplete<robotcontroller::exec::BurstStepTrackerN>::value, "BurstStepTrackerN leaked");
static_assert(!IsComplete<robotcontroller::ipc::CellSharedContext>::value, "CellSharedContext leaked");
static_assert(!IsComplete<robotcontroller::ipc::ControllerDaemonHost>::value, "ControllerDaemonHost leaked");
static_assert(!IsComplete<robotcontroller::ipc::IpcDispatcher>::value, "IpcDispatcher leaked");
static_assert(!IsComplete<robotcontroller::ipc::ZmqIpcServer>::value, "ZmqIpcServer leaked");
static_assert(!IsComplete<robotcontroller::ipc::ControlAuthorityManager>::value, "ControlAuthorityManager leaked");
static_assert(!IsComplete<robotcontroller::ipc::AutonomyTemplateIpcModule>::value, "AutonomyTemplateIpcModule leaked");
static_assert(!IsComplete<robotcontroller::ipc::ScanToWeldCoordinator>::value, "ScanToWeldCoordinator leaked");
static_assert(!IsComplete<robotcontroller::welding::IWeldProcessPort>::value, "IWeldProcessPort leaked");
static_assert(!IsComplete<robotcontroller::welding::WeldProcessController>::value, "WeldProcessController leaked");
static_assert(!IsComplete<robotcontroller::planning::ApprovedSkillTemplateRegistry>::value, "ApprovedSkillTemplateRegistry leaked");
static_assert(!IsComplete<robotcontroller::planning::FrameCatalogRegistry>::value, "FrameCatalogRegistry leaked");
static_assert(!IsComplete<robotcontroller::planning::WorkspaceZoneRegistry>::value, "WorkspaceZoneRegistry leaked");
static_assert(!IsComplete<robotcontroller::planning::ToolCatalogRegistry>::value, "ToolCatalogRegistry leaked");
static_assert(!IsComplete<robotcontroller::planning::TeachingTransactionJournal>::value, "TeachingTransactionJournal leaked");
static_assert(!IsComplete<robotcontroller::planning::ITeachingJournalStorageOps>::value, "ITeachingJournalStorageOps leaked");
static_assert(!IsComplete<robotcontroller::adapters::MailboxFeedbackPort>::value, "MailboxFeedbackPort leaked");
static_assert(!IsComplete<robotcontroller::dataplane::SessionEventLogger>::value, "SessionEventLogger leaked");
static_assert(!IsComplete<robotcontroller::dataplane::WeldProcessLogger>::value, "WeldProcessLogger leaked");
}  // namespace
namespace robotcontroller::exec {
namespace detail { bool ExtractVerifiedReplaySampleView(const TeachingPreviewArtifact& art, std::size_t idx, TeachingReplaySampleView& out_smp) noexcept; }
namespace {
void SetDet(std::string* d, std::string_view m) noexcept { if (d != nullptr) { try { d->assign(m.data(), m.size()); } catch (...) {} } }
template <typename T> bool AliasesObj(const std::string* p, const T& o) noexcept { return p != nullptr && std::less_equal<const void*>{}(&o, p) && std::less<const void*>{}(p, reinterpret_cast<const char*>(&o) + sizeof(T)); }
bool ExtractVerifiedMarkers(const TeachingPreviewArtifact& art, std::vector<TeachingReplayMarkerEvent>& out_markers, const char*& err) {
    out_markers.clear(); out_markers.reserve(art.marker_count); bool arc_open = false; uint64_t prev_s = 0ULL; uint32_t prev_b = 0u;
    for (std::size_t i = 0u; i < art.marker_count; ++i) {
        const auto* m = PreviewArtifactMarkerAt(art, i);
        if (m == nullptr || m->sample_index > art.sample_count || (m->kind != SimulationMarkerKind::ARC_START_MARKER && m->kind != SimulationMarkerKind::ARC_END_MARKER) || !planning::IsSafeTeachingApprovalId(m->recipe_id) || !planning::IsSafeTeachingApprovalId(m->native_node_id) || !planning::IsSafeTeachingApprovalId(m->semantic_node_id)) { err = "invalid_replay_timeline_marker"; return false; }
        if (i > 0u && (m->sample_index < prev_s || (m->sample_index == prev_s && m->block_index <= prev_b))) { err = "non_monotonic_replay_timeline_marker"; return false; }
        const bool is_start = (m->kind == SimulationMarkerKind::ARC_START_MARKER);
        if (is_start == arc_open) { err = "unbalanced_or_nested_sim_arc_marker"; return false; }
        arc_open = is_start; prev_s = m->sample_index; prev_b = m->block_index;
        out_markers.push_back({m->block_index, m->sample_index, is_start, m->recipe_id, m->native_node_id, m->semantic_node_id});
    }
    if (arc_open) { err = "unclosed_sim_arc_marker"; return false; }
    return true;
}
struct PoseGrantEntry {
    std::string operation_id, approval_id, approved_preview_hash, reverified_preview_hash, reverified_trajectory_digest_sha256;
    uint64_t world_revision = 0ULL, observation_revision = 0ULL, mastership_epoch = 0ULL, daemon_boot_epoch = 0ULL;
    planning::TeachingExecutionPins pins{}; bool revoked = false;
};
struct ReplaySession {
    std::string operation_id, approval_id, preview_hash, trajectory_digest_sha256, active_sim_recipe_id, stop_or_fault_reason;
    TeachingPreviewArtifactHandle artifact; std::vector<TeachingReplaySampleView> samples; std::vector<TeachingReplayMarkerEvent> all_markers, emitted_markers;
    TeachingReplaySessionState state = TeachingReplaySessionState::NOT_FOUND; uint64_t world_revision = 0ULL, observation_revision = 0ULL, simulated_elapsed_ns = 0ULL;
    std::size_t cursor = 0u, marker_cursor = 0u, current_sample_index = 0u, samples_emitted = 0u; TeachingReplaySampleView current_sample{}; bool pose_reverified = false, sim_arc_visual_active = false;
};
TeachingReplaySnapshot BuildSnap(const ReplaySession& s) {
    TeachingReplaySnapshot r{}; r.operation_id = s.operation_id; r.approval_id = s.approval_id; r.preview_hash = s.preview_hash; r.trajectory_digest_sha256 = s.trajectory_digest_sha256;
    r.state = s.state; r.world_revision = s.world_revision; r.observation_revision = s.observation_revision; r.simulated_elapsed_ns = s.simulated_elapsed_ns;
    r.current_sample_index = s.current_sample_index; r.samples_emitted = s.samples_emitted; r.total_samples = s.samples.size(); r.emitted_marker_count = s.emitted_markers.size(); r.total_markers = s.all_markers.size();
    r.current_sample = s.current_sample; r.pose_reverified = s.pose_reverified; r.sim_arc_visual_active = s.sim_arc_visual_active; r.hardware_isolated = true;
    r.active_sim_recipe_id = s.active_sim_recipe_id; r.stop_or_fault_reason = s.stop_or_fault_reason; r.hardware_motion_commands_sent = 0ULL; r.welding_commands_sent = 0ULL; return r;
}
}  // namespace
const char* ToString(TeachingReplayClockMode mode) noexcept { return mode == TeachingReplayClockMode::ASYNC_SIM_CLOCK ? "ASYNC_SIM_CLOCK" : "MANUAL_STEP"; }
const char* ToString(TeachingReplaySessionState state) noexcept { static constexpr const char* k[] = {"NOT_FOUND", "REPLAYING", "COMPLETED", "STOPPED", "FAULTED"}; return static_cast<std::size_t>(state) < 5u ? k[static_cast<std::size_t>(state)] : "FAULTED"; }
struct TeachingSimTraceReplay::Impl {
    std::atomic<TeachingOperationManager*> manager{nullptr}; TeachingTraceReplayConfig cfg{}; mutable std::mutex mu; std::condition_variable cv_work, cv_done;
    std::vector<ReplaySession> sessions; std::vector<PoseGrantEntry> grants;
    std::array<std::string, kMaxRetainedReplaySessions> revoked_ring{}; std::size_t rev_head = 0u, rev_count = 0u;
    TeachingReplayStats stats{}; bool stop_requested = false, worker_running = false; std::thread worker; std::thread::id worker_tid{};
    ReplaySession* FindSession(std::string_view id) noexcept { for (auto& s : sessions) { if (s.operation_id == id) { return &s; } } return nullptr; }
    const ReplaySession* FindSession(std::string_view id) const noexcept { for (const auto& s : sessions) { if (s.operation_id == id) { return &s; } } return nullptr; }
    PoseGrantEntry* FindGrant(std::string_view id) noexcept { for (auto& g : grants) { if (g.operation_id == id) { return &g; } } return nullptr; }
    ReplaySession* FindActiveLocked() noexcept { for (auto& s : sessions) { if (s.state == TeachingReplaySessionState::REPLAYING) { return &s; } } return nullptr; }
    const ReplaySession* FindActiveLocked() const noexcept { for (const auto& s : sessions) { if (s.state == TeachingReplaySessionState::REPLAYING) { return &s; } } return nullptr; }
    bool IsRevokedLocked(std::string_view id) const noexcept { for (std::size_t i = 0u; i < rev_count; ++i) { if (revoked_ring[(rev_head + i) % kMaxRetainedReplaySessions] == id) { return true; } } return false; }
    void PushRevokedLocked(std::string_view id) {
        if (id.empty() || IsRevokedLocked(id)) { return; }
        const std::size_t slot = (rev_head + rev_count) % kMaxRetainedReplaySessions;
        if (rev_count == kMaxRetainedReplaySessions) { rev_head = (rev_head + 1u) % kMaxRetainedReplaySessions; } else { ++rev_count; }
        revoked_ring[slot].assign(id.data(), id.size());
    }
    bool EvictOldestInactiveSessionLocked() noexcept { for (auto it = sessions.begin(); it != sessions.end(); ++it) { if (it->state != TeachingReplaySessionState::REPLAYING) { sessions.erase(it); return true; } } return false; }
    bool EvictOldestInactiveGrantLocked() {
        for (auto it = grants.begin(); it != grants.end(); ++it) {
            const auto* s = FindSession(it->operation_id);
            if (it->revoked || (s != nullptr && s->state != TeachingReplaySessionState::REPLAYING)) { PushRevokedLocked(it->operation_id); grants.erase(it); return true; }
        }
        return false;
    }
    void ApplyMarkersAtLocked(ReplaySession& s, uint64_t target_sample_idx) {
        while (s.marker_cursor < s.all_markers.size() && s.all_markers[s.marker_cursor].sample_index == target_sample_idx) {
            const auto& m = s.all_markers[s.marker_cursor++]; s.sim_arc_visual_active = m.is_arc_start;
            if (m.is_arc_start) { s.active_sim_recipe_id = m.recipe_id; } else { s.active_sim_recipe_id.clear(); }
            s.emitted_markers.push_back(m); ++stats.markers_emitted_count;
        }
    }
    TeachingOperationStatus StepInternal(std::string_view op_id, std::size_t steps, TeachingReplaySnapshot* out_snap, std::string* sd) noexcept {
        bool completed_now = false; TeachingOperationManager* mgr = nullptr; std::string cid;
        try {
            if (steps == 0u || !planning::IsSafeTeachingApprovalId(op_id)) { SetDet(sd, "invalid_step_replay_args"); return TeachingOperationStatus::INVALID_ARGUMENT; }
            const uint64_t dt_ns = (cfg.sample_period_ns > 0ULL) ? cfg.sample_period_ns : kDefaultSimReplayTickPeriodNs;
            std::lock_guard<std::mutex> lk(mu); auto* s = FindSession(op_id);
            if (s == nullptr) { SetDet(sd, "replay_session_not_found"); return TeachingOperationStatus::NOT_FOUND; }
            if (s->state != TeachingReplaySessionState::REPLAYING) { if (out_snap != nullptr) { *out_snap = BuildSnap(*s); } SetDet(sd, "replay_session_not_active"); return TeachingOperationStatus::INVALID_OPERATION_STATE; }
            const std::size_t limit = std::min(steps, s->samples.size() - s->cursor);
            for (std::size_t k = 0u; k < limit && s->state == TeachingReplaySessionState::REPLAYING; ++k) {
                const std::size_t idx = s->cursor; ApplyMarkersAtLocked(*s, static_cast<uint64_t>(idx));
                s->current_sample = s->samples[idx]; s->current_sample_index = idx; ++s->cursor; ++s->samples_emitted; ++stats.samples_emitted_count;
                s->simulated_elapsed_ns = static_cast<uint64_t>(s->samples_emitted) * dt_ns;
                if (s->cursor == s->samples.size()) {
                    ApplyMarkersAtLocked(*s, static_cast<uint64_t>(s->samples.size())); s->state = TeachingReplaySessionState::COMPLETED;
                    s->sim_arc_visual_active = false; s->active_sim_recipe_id.clear(); ++stats.completed_count; completed_now = true;
                    cid = s->operation_id; mgr = manager.load(std::memory_order_acquire); cv_done.notify_all();
                }
            }
            if (out_snap != nullptr) { *out_snap = BuildSnap(*s); }
        } catch (...) { SetDet(sd, "step_replay_exception"); return TeachingOperationStatus::INTERNAL_ERROR; }
        if (completed_now && mgr != nullptr) { (void)mgr->CompleteReplay(cid, true); }
        SetDet(sd, completed_now ? "COMPLETED" : "OK"); return TeachingOperationStatus::OK;
    }
    void WorkerLoop() noexcept {
        const std::size_t batch = std::max<std::size_t>(1u, cfg.async_batch_samples);
        for (;;) {
            std::string active_id;
            { std::unique_lock<std::mutex> lk(mu); cv_work.wait(lk, [&]() { return stop_requested || FindActiveLocked() != nullptr; });
              if (stop_requested) { worker_running = false; stats.worker_thread_count = 0u; cv_done.notify_all(); return; }
              if (const auto* s = FindActiveLocked(); s != nullptr) { active_id = s->operation_id; } }
            if (!active_id.empty()) { (void)StepInternal(active_id, batch, nullptr, nullptr); }
            if (cfg.async_sleep_us > 0u) {
                std::unique_lock<std::mutex> lk(mu);
                if (!stop_requested && FindActiveLocked() != nullptr) { cv_work.wait_for(lk, std::chrono::microseconds(cfg.async_sleep_us), [&]() { return stop_requested || FindActiveLocked() == nullptr; }); }
            }
        }
    }
};
TeachingSimTraceReplay::TeachingSimTraceReplay(TeachingOperationManager* manager, TeachingTraceReplayConfig config) : impl_(std::make_unique<Impl>()) {
    impl_->manager.store(manager, std::memory_order_release); impl_->cfg = config; impl_->sessions.reserve(kMaxRetainedReplaySessions); impl_->grants.reserve(kMaxRetainedReplaySessions);
    if (config.clock_mode == TeachingReplayClockMode::ASYNC_SIM_CLOCK) {
        std::lock_guard<std::mutex> lk(impl_->mu); impl_->worker_running = true; impl_->stats.worker_thread_count = 1u;
        impl_->worker = std::thread([p = impl_.get()]() { p->WorkerLoop(); }); impl_->worker_tid = impl_->worker.get_id();
    }
}
TeachingSimTraceReplay::~TeachingSimTraceReplay() noexcept { Stop(); }
void TeachingSimTraceReplay::BindOperationManager(TeachingOperationManager* manager) noexcept { if (impl_) { impl_->manager.store(manager, std::memory_order_release); } }
TeachingOperationStatus TeachingSimTraceReplay::AuthorizePoseReverifiedReplay(std::string_view operation_id, const TeachingPoseReverificationArtifact* reverified, const planning::TeachingApprovalTransaction* approval, std::string* out_detail) noexcept {
    std::string* sd = ((reverified != nullptr && AliasesObj(out_detail, *reverified)) || (approval != nullptr && AliasesObj(out_detail, *approval))) ? nullptr : out_detail;
    try {
        const std::string id(operation_id);
        if (reverified == nullptr) {
            if (!id.empty() && !planning::IsSafeTeachingApprovalId(id)) { SetDet(sd, "invalid_operation_id"); return TeachingOperationStatus::INVALID_ARGUMENT; }
            std::lock_guard<std::mutex> lk(impl_->mu);
            if (id.empty()) { for (auto& g : impl_->grants) { g.revoked = true; impl_->PushRevokedLocked(g.operation_id); } if (const auto* act = impl_->FindActiveLocked(); act != nullptr) { impl_->PushRevokedLocked(act->operation_id); } }
            else { if (auto* g = impl_->FindGrant(id); g != nullptr) { g->revoked = true; } impl_->PushRevokedLocked(id); }
            SetDet(sd, "OK"); return TeachingOperationStatus::OK;
        }
        if (approval == nullptr || !planning::IsSafeTeachingApprovalId(id) || id != reverified->operation_id) { SetDet(sd, "invalid_pose_grant_arguments"); return TeachingOperationStatus::INVALID_ARGUMENT; }
        std::string vdet; if (!VerifyTeachingPoseReverificationArtifact(*reverified, *approval, &vdet)) { SetDet(sd, vdet.empty() ? "pose_reverification_artifact_invalid" : vdet); return TeachingOperationStatus::WORLD_OR_CATALOG_DRIFT; }
        PoseGrantEntry ng{id, approval->approval_id, approval->preview_hash, reverified->reverified_preview_hash, reverified->reverified_trajectory_digest_sha256, approval->world_revision, reverified->observation_revision, approval->mastership_epoch, approval->daemon_boot_epoch, reverified->pins, false};
        std::lock_guard<std::mutex> lk(impl_->mu);
        if (impl_->IsRevokedLocked(id)) { SetDet(sd, "pose_grant_operation_already_revoked"); return TeachingOperationStatus::WORLD_OR_CATALOG_DRIFT; }
        if (auto* ex = impl_->FindGrant(id); ex != nullptr) {
            if (ex->revoked || (ex->approval_id == approval->approval_id && ng.observation_revision <= ex->observation_revision)) { SetDet(sd, "revoked_or_non_monotonic_pose_grant_revision"); return TeachingOperationStatus::WORLD_OR_CATALOG_DRIFT; }
            *ex = std::move(ng); SetDet(sd, "OK"); return TeachingOperationStatus::OK;
        }
        if (impl_->grants.size() >= kMaxRetainedReplaySessions && !impl_->EvictOldestInactiveGrantLocked()) { SetDet(sd, "pose_grant_capacity_exceeded"); return TeachingOperationStatus::CAPACITY_EXCEEDED; }
        impl_->grants.push_back(std::move(ng)); SetDet(sd, "OK"); return TeachingOperationStatus::OK;
    } catch (...) { SetDet(sd, "authorize_pose_grant_exception"); return TeachingOperationStatus::INTERNAL_ERROR; }
}
TeachingOperationStatus TeachingSimTraceReplay::StartVerifiedReplay(std::string_view operation_id, const TeachingPreviewArtifactHandle& artifact, const planning::TeachingApprovalTransaction& approval, std::string* out_detail) noexcept {
    std::string* sd = (AliasesObj(out_detail, approval) || (artifact && AliasesObj(out_detail, *artifact))) ? nullptr : out_detail;
    auto reject = [&](std::string_view m) noexcept { try { std::lock_guard<std::mutex> lk(impl_->mu); ++impl_->stats.rejected_count; } catch (...) {} SetDet(sd, m); return TeachingOperationStatus::REPLAY_REJECTED; };
    try {
        const std::string id(operation_id); const auto art = artifact; const auto tx = approval;
        if (!planning::IsSafeTeachingApprovalId(id) || !art || art->operation_id != id || art->outcome != TeachingPreviewOutcome::PASS || art->execution_backend != planning::kTeachingArtifactBackendSimOnly || !art->hardware_isolated || !art->is_t1_mode || art->sample_count == 0u) { return reject("unverified_or_non_sim_replay_artifact"); }
        std::string vdet; if (!VerifyTeachingPreviewArtifactIntegrity(*art, &vdet)) { return reject(vdet.empty() ? "artifact_integrity_verification_failed" : vdet); }
        if (tx.state != planning::TeachingApprovalState::APPROVED || !tx.challenge_consumed || tx.invalidation_reason != planning::TeachingInvalidationReason::NONE || !planning::IsSafeTeachingApprovalId(tx.approval_id) || !planning::IsSafeTeachingApprovalId(tx.audit_receipt_id) || tx.operation_id != id || tx.world_id != art->world_id || tx.world_revision != art->world_revision || tx.draft_sha256 != art->draft_sha256 || art->pins.execution_backend != planning::kTeachingArtifactBackendSimOnly || planning::VerifyTeachingExecutionPinsMatch(tx.pins, art->pins) != planning::TeachingHashStatus::OK) { return reject("approval_transaction_or_pin_binding_invalid"); }
        std::vector<TeachingReplaySampleView> smps(art->sample_count);
        for (std::size_t i = 0u; i < art->sample_count; ++i) { if (!detail::ExtractVerifiedReplaySampleView(*art, i, smps[i])) { return reject("corrupt_or_hardware_trigger_sample_in_trace"); } }
        std::vector<TeachingReplayMarkerEvent> markers; const char* merr = nullptr;
        if (!ExtractVerifiedMarkers(*art, markers, merr)) { return reject(merr); }
        {
            std::lock_guard<std::mutex> lk(impl_->mu);
            if (impl_->stop_requested || impl_->IsRevokedLocked(id)) { ++impl_->stats.rejected_count; SetDet(sd, impl_->stop_requested ? "replay_backend_stopped" : "operation_replay_revoked_or_invalidated"); return TeachingOperationStatus::REPLAY_REJECTED; }
            if (impl_->FindActiveLocked() != nullptr) { ++impl_->stats.rejected_count; SetDet(sd, "workcell_replay_already_active"); return TeachingOperationStatus::REPLAY_REJECTED; }
            bool pose_rev = false; uint64_t obs_rev = 0ULL;
            if (const auto* g = impl_->FindGrant(id); g != nullptr) {
                if (g->revoked || g->approval_id != tx.approval_id || g->approved_preview_hash != tx.preview_hash || g->world_revision != tx.world_revision || g->mastership_epoch != tx.mastership_epoch || g->daemon_boot_epoch != tx.daemon_boot_epoch || art->preview_hash != g->reverified_preview_hash || art->trajectory_digest_sha256 != g->reverified_trajectory_digest_sha256 || planning::VerifyTeachingExecutionPinsMatch(g->pins, art->pins) != planning::TeachingHashStatus::OK) { ++impl_->stats.rejected_count; SetDet(sd, "stale_or_ungranted_pose_trajectory_rejected"); return TeachingOperationStatus::REPLAY_REJECTED; }
                pose_rev = true; obs_rev = g->observation_revision; ++impl_->stats.reverified_start_count;
            } else if (const auto* ps = impl_->FindSession(id); (ps != nullptr && ps->pose_reverified) || art->preview_hash != tx.preview_hash || art->trajectory_digest_sha256 != tx.trajectory_digest_sha256) { ++impl_->stats.rejected_count; SetDet(sd, "preview_hash_or_trajectory_digest_mismatch"); return TeachingOperationStatus::REPLAY_REJECTED; }
            ReplaySession* dst = impl_->FindSession(id);
            if (dst == nullptr) {
                if (impl_->sessions.size() >= kMaxRetainedReplaySessions && !impl_->EvictOldestInactiveSessionLocked()) { ++impl_->stats.rejected_count; SetDet(sd, "replay_session_capacity_exceeded"); return TeachingOperationStatus::REPLAY_REJECTED; }
                impl_->sessions.emplace_back(); dst = &impl_->sessions.back();
            }
            ReplaySession ns{}; ns.operation_id = id; ns.approval_id = tx.approval_id; ns.preview_hash = art->preview_hash; ns.trajectory_digest_sha256 = art->trajectory_digest_sha256;
            ns.artifact = art; ns.current_sample = smps.front(); ns.samples = std::move(smps); ns.all_markers = std::move(markers);
            ns.state = TeachingReplaySessionState::REPLAYING; ns.world_revision = art->world_revision; ns.observation_revision = obs_rev; ns.pose_reverified = pose_rev;
            *dst = std::move(ns); ++impl_->stats.started_count; if (impl_->worker_running) { impl_->cv_work.notify_one(); }
        }
        SetDet(sd, "OK"); return TeachingOperationStatus::OK;
    } catch (...) { return reject("start_verified_replay_exception"); }
}
TeachingOperationStatus TeachingSimTraceReplay::RequestStopReplay(std::string_view operation_id, std::string* out_detail) noexcept {
    try {
        const std::string id(operation_id); if (!planning::IsSafeTeachingApprovalId(id)) { SetDet(out_detail, "invalid_operation_id"); return TeachingOperationStatus::INVALID_ARGUMENT; }
        bool did_stop = false; TeachingOperationManager* mgr = nullptr;
        { std::lock_guard<std::mutex> lk(impl_->mu); auto* s = impl_->FindSession(id);
          if (s == nullptr) { SetDet(out_detail, "replay_session_not_found"); return TeachingOperationStatus::NOT_FOUND; }
          if (s->state == TeachingReplaySessionState::REPLAYING) {
              s->state = TeachingReplaySessionState::STOPPED; s->sim_arc_visual_active = false; s->active_sim_recipe_id.clear(); s->stop_or_fault_reason = "REPLAY_STOPPED";
              ++impl_->stats.stopped_count; did_stop = true; mgr = impl_->manager.load(std::memory_order_acquire); impl_->cv_work.notify_all(); impl_->cv_done.notify_all();
          } }
        if (did_stop && mgr != nullptr) { (void)mgr->AcknowledgeReplayStopped(id); }
        SetDet(out_detail, did_stop ? "STOPPED" : "ALREADY_TERMINAL"); return TeachingOperationStatus::OK;
    } catch (...) { SetDet(out_detail, "stop_replay_exception"); return TeachingOperationStatus::INTERNAL_ERROR; }
}
TeachingOperationStatus TeachingSimTraceReplay::StepReplay(std::string_view operation_id, std::size_t sample_steps, TeachingReplaySnapshot* out_snapshot, std::string* out_detail) noexcept {
    std::string* sd = (out_snapshot != nullptr && AliasesObj(out_detail, *out_snapshot)) ? nullptr : out_detail;
    const std::string id(operation_id); return impl_->StepInternal(id, sample_steps, out_snapshot, sd);
}
TeachingOperationStatus TeachingSimTraceReplay::GetReplaySnapshot(std::string_view operation_id, TeachingReplaySnapshot& out_snapshot, std::string* out_detail) const noexcept {
    std::string* sd = AliasesObj(out_detail, out_snapshot) ? nullptr : out_detail;
    try {
        const std::string id(operation_id); out_snapshot = {}; if (!planning::IsSafeTeachingApprovalId(id)) { SetDet(sd, "invalid_operation_id"); return TeachingOperationStatus::INVALID_ARGUMENT; }
        std::lock_guard<std::mutex> lk(impl_->mu); const auto* s = impl_->FindSession(id); if (s == nullptr) { SetDet(sd, "replay_session_not_found"); return TeachingOperationStatus::NOT_FOUND; }
        out_snapshot = BuildSnap(*s); SetDet(sd, "OK"); return TeachingOperationStatus::OK;
    } catch (...) { out_snapshot = {}; SetDet(sd, "get_replay_snapshot_exception"); return TeachingOperationStatus::INTERNAL_ERROR; }
}
TeachingOperationStatus TeachingSimTraceReplay::GetEmittedTimelineMarkers(std::string_view operation_id, std::vector<TeachingReplayMarkerEvent>& out_markers, std::string* out_detail) const noexcept {
    try {
        const std::string id(operation_id); out_markers.clear(); if (!planning::IsSafeTeachingApprovalId(id)) { SetDet(out_detail, "invalid_operation_id"); return TeachingOperationStatus::INVALID_ARGUMENT; }
        std::lock_guard<std::mutex> lk(impl_->mu); const auto* s = impl_->FindSession(id); if (s == nullptr) { SetDet(out_detail, "replay_session_not_found"); return TeachingOperationStatus::NOT_FOUND; }
        out_markers = s->emitted_markers; SetDet(out_detail, "OK"); return TeachingOperationStatus::OK;
    } catch (...) { out_markers.clear(); SetDet(out_detail, "get_replay_markers_exception"); return TeachingOperationStatus::INTERNAL_ERROR; }
}
TeachingTraceChunkStatus TeachingSimTraceReplay::ReadVerifiedReplayChunk(std::string_view operation_id, std::size_t start_sample_index, std::size_t max_samples, std::size_t max_chunk_bytes, TeachingTraceChunk& out_chunk, std::string* out_detail) const noexcept {
    std::string* sd = AliasesObj(out_detail, out_chunk) ? nullptr : out_detail;
    try {
        const std::string id(operation_id); out_chunk = {}; if (!planning::IsSafeTeachingApprovalId(id)) { SetDet(sd, "invalid_operation_id"); return TeachingTraceChunkStatus::INVALID_ARGUMENT; }
        TeachingPreviewArtifactHandle art; std::string exp_ph, exp_td;
        { std::lock_guard<std::mutex> lk(impl_->mu); const auto* s = impl_->FindSession(id);
          if (s == nullptr) { SetDet(sd, "replay_session_not_found"); return TeachingTraceChunkStatus::INVALID_ARGUMENT; }
          if (s->state == TeachingReplaySessionState::STOPPED || s->state == TeachingReplaySessionState::FAULTED || !s->artifact) { SetDet(sd, "replay_session_stopped_or_invalidated"); return TeachingTraceChunkStatus::ARTIFACT_NOT_PASS; }
          art = s->artifact; exp_ph = s->preview_hash; exp_td = s->trajectory_digest_sha256; }
        const auto st = ReadTeachingPreviewTraceChunk(*art, exp_ph, start_sample_index, max_samples, max_chunk_bytes, out_chunk, sd);
        if (st != TeachingTraceChunkStatus::OK) { return st; }
        if (!VerifyTeachingTraceChunkIntegrity(out_chunk, exp_ph, exp_td, sd)) { out_chunk = {}; return TeachingTraceChunkStatus::INTEGRITY_MISMATCH; }
        return TeachingTraceChunkStatus::OK;
    } catch (...) { out_chunk = {}; SetDet(sd, "read_replay_chunk_exception"); return TeachingTraceChunkStatus::INTEGRITY_MISMATCH; }
}
TeachingOperationStatus TeachingSimTraceReplay::WaitForReplayTerminal(std::string_view operation_id, uint32_t timeout_ms, TeachingReplaySnapshot& out_snapshot) noexcept {
    try {
        const std::string id(operation_id); out_snapshot = {}; if (!planning::IsSafeTeachingApprovalId(id)) { return TeachingOperationStatus::INVALID_ARGUMENT; }
        std::unique_lock<std::mutex> lk(impl_->mu);
        if (impl_->worker_running && std::this_thread::get_id() == impl_->worker_tid) { return TeachingOperationStatus::INTERNAL_ERROR; }
        if (impl_->FindSession(id) == nullptr) { return TeachingOperationStatus::NOT_FOUND; }
        const bool done = impl_->cv_done.wait_for(lk, std::chrono::milliseconds(timeout_ms), [&]() { const auto* s = impl_->FindSession(id); return s == nullptr || s->state != TeachingReplaySessionState::REPLAYING; });
        const auto* s = impl_->FindSession(id); if (s == nullptr) { return TeachingOperationStatus::NOT_FOUND; }
        out_snapshot = BuildSnap(*s); return done ? TeachingOperationStatus::OK : TeachingOperationStatus::INVALID_OPERATION_STATE;
    } catch (...) { out_snapshot = {}; return TeachingOperationStatus::INTERNAL_ERROR; }
}
bool TeachingSimTraceReplay::IsReplayActive() const noexcept { try { std::lock_guard<std::mutex> lk(impl_->mu); return impl_->FindActiveLocked() != nullptr; } catch (...) { return false; } }
TeachingReplayStats TeachingSimTraceReplay::GetStats() const noexcept { try { std::lock_guard<std::mutex> lk(impl_->mu); return impl_->stats; } catch (...) { return {}; } }
void TeachingSimTraceReplay::Stop() noexcept {
    if (!impl_) { return; }
    std::string stopped_id; TeachingOperationManager* mgr = nullptr; std::thread to_join; bool wait_other = false;
    try {
        { std::lock_guard<std::mutex> lk(impl_->mu); impl_->stop_requested = true;
          if (auto* s = impl_->FindActiveLocked(); s != nullptr) {
              s->state = TeachingReplaySessionState::STOPPED; s->sim_arc_visual_active = false; s->active_sim_recipe_id.clear(); s->stop_or_fault_reason = "BACKEND_STOP";
              ++impl_->stats.stopped_count; stopped_id = s->operation_id; mgr = impl_->manager.load(std::memory_order_acquire);
          }
          const bool is_self = (std::this_thread::get_id() == impl_->worker_tid);
          if (!is_self && impl_->worker.joinable()) { to_join = std::move(impl_->worker); }
          else if (!is_self && impl_->worker_running) { wait_other = true; }
          impl_->cv_work.notify_all(); impl_->cv_done.notify_all(); }
        if (to_join.joinable()) { to_join.join(); }
        else if (wait_other) { std::unique_lock<std::mutex> lk(impl_->mu); impl_->cv_done.wait(lk, [&]() { return !impl_->worker_running; }); }
        if (!stopped_id.empty() && mgr != nullptr) { (void)mgr->AcknowledgeReplayStopped(stopped_id); }
    } catch (...) {}
}
}  // namespace robotcontroller::exec

#include "robotperception/policy/ShadowCanaryRunner.hpp"
#include "robotperception/policy/PolicyCanaryScorer.hpp"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <utility>

namespace robotperception::policy {
namespace {
constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;

uint64_t SteadyNowNs() noexcept {
    return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count());
}

std::array<double, 16> SeamFrameFromProposal(const contracts::SeamProposal& p) noexcept {
    std::array<double, 3> mid{0.0, 0.0, 0.0};
    if (!p.seam_points_wp_mm.empty()) {
        for (const auto& pt : p.seam_points_wp_mm) { mid[0] += pt[0]; mid[1] += pt[1]; mid[2] += pt[2]; }
        const double inv = 1.0 / static_cast<double>(p.seam_points_wp_mm.size());
        mid[0] *= inv; mid[1] *= inv; mid[2] *= inv;
    }
    auto norm3 = [](const std::array<double, 3>& v) noexcept { return std::hypot(v[0], std::hypot(v[1], v[2])); };
    std::array<double, 3> ex = p.seam_tangent_wp, ez = p.surface_normal_wp;
    const double nx = norm3(ex), nz = norm3(ez);
    if (nx > 1.0e-6) { ex[0] /= nx; ex[1] /= nx; ex[2] /= nx; } else ex = {1.0, 0.0, 0.0};
    if (nz > 1.0e-6) { ez[0] /= nz; ez[1] /= nz; ez[2] /= nz; } else ez = {0.0, 0.0, 1.0};
    std::array<double, 3> ey{ez[1] * ex[2] - ez[2] * ex[1], ez[2] * ex[0] - ez[0] * ex[2], ez[0] * ex[1] - ez[1] * ex[0]};
    double ny = norm3(ey);
    if (ny <= 1.0e-6) {
        const std::array<double, 3> ref = (std::fabs(ex[0]) < 0.9) ? std::array<double, 3>{1.0, 0.0, 0.0} : std::array<double, 3>{0.0, 1.0, 0.0};
        ey = {ref[1] * ex[2] - ref[2] * ex[1], ref[2] * ex[0] - ref[0] * ex[2], ref[0] * ex[1] - ref[1] * ex[0]};
        ny = norm3(ey);
    }
    if (ny > 1.0e-6) { ey[0] /= ny; ey[1] /= ny; ey[2] /= ny; } else ey = {0.0, 1.0, 0.0};
    ez = {ex[1] * ey[2] - ex[2] * ey[1], ex[2] * ey[0] - ex[0] * ey[2], ex[0] * ey[1] - ex[1] * ey[0]};
    const std::array<double, 16> t_wp_seam{
        ex[0], ey[0], ez[0], mid[0],
        ex[1], ey[1], ez[1], mid[1],
        ex[2], ey[2], ez[2], mid[2],
        0.0, 0.0, 0.0, 1.0};
    return scene_graph::MultiplySE3(p.T_base_workpiece, t_wp_seam);
}

nlohmann::json BuildShadowD9Json(const std::string& session_id, const std::string& proposal_id, const std::string& wp_frame,
                                 uint64_t scene_rev, const ModelCard& active_card, const ModelCard& canary_card,
                                 const std::array<double, 16>& active_pose, const std::array<double, 16>& canary_pose,
                                 const ShadowPoseDelta& delta, double latency_ms, bool budget_exceeded,
                                 const char* status_str, double conf, double inlier_ratio, double rms_mm) {
    nlohmann::json j{
        {"schema_version", contracts::kAiPredictionSchema},
        {"ts_ns", 1ULL},
        {"role", "shadow_canary"},
        {"rollout_lane", "shadow_canary"},
        {"model", canary_card.model_id},
        {"model_version", canary_card.model_version},
        {"model_sha256", canary_card.manifest_sha256},
        {"active_model_id", active_card.model_id},
        {"active_model_version", active_card.model_version},
        {"active_model_sha256", active_card.manifest_sha256},
        {"proposal_id", proposal_id},
        {"workpiece_frame_id", wp_frame},
        {"scene_revision", scene_rev},
        {"active_pose", active_pose},
        {"canary_pose", canary_pose},
        {"delta_mm", delta.valid ? delta.delta_mm : 0.0},
        {"delta_deg", delta.valid ? delta.delta_deg : 0.0},
        {"canary_latency_ms", latency_ms},
        {"latency_ms", latency_ms},
        {"inference_ms", latency_ms},
        {"budget_exceeded", budget_exceeded},
        {"canary_status", status_str},
        {"confidence", std::isfinite(conf) ? std::clamp(conf, 0.0, 1.0) : 0.0},
        {"inlier_ratio", std::isfinite(inlier_ratio) ? std::clamp(inlier_ratio, 0.0, 1.0) : 0.0},
        {"icp_rms_mm", (std::isfinite(rms_mm) && rms_mm >= 0.0) ? rms_mm : 0.0},
        {"rms_residual_mm", (std::isfinite(rms_mm) && rms_mm >= 0.0) ? rms_mm : 0.0},
        {"seam_candidates", nlohmann::json::array()}};
    if (!session_id.empty()) j["session_id"] = session_id;
    return j;
}

struct BoundedExecState {
    std::array<double, 16> pose{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    double conf = 0.0, inl = 0.0, rms = 0.0;
    bool ok = false, finished = false;
    std::string status = "OK";
    std::shared_ptr<std::atomic<bool>> done = std::make_shared<std::atomic<bool>>(false);
};

template <typename QueueT, typename BuildFn>
bool EnqueueShadowTask(const std::atomic<bool>& enabled, const std::atomic<bool>& running,
                       const std::atomic<bool>& stop_req, std::mutex& mtx, std::condition_variable& cv,
                       QueueT& q, std::size_t max_depth, std::atomic<uint64_t>& dropped, BuildFn&& build) noexcept {
    if (!enabled.load(std::memory_order_acquire) || !running.load(std::memory_order_acquire)) return false;
    try {
        std::lock_guard<std::mutex> lk(mtx);
        if (stop_req.load(std::memory_order_acquire) || q.size() >= max_depth) { dropped.fetch_add(1ULL, std::memory_order_relaxed); return false; }
        q.push_back(build());
    } catch (...) { dropped.fetch_add(1ULL, std::memory_order_relaxed); return false; }
    cv.notify_one(); return true;
}

template <typename SlotVec, typename ActiveFn>
bool WaitBoundedAndTrack(std::thread& thr, SlotVec& in_flight, const std::shared_ptr<std::atomic<bool>>& done,
                         std::mutex& hub_mtx, std::condition_variable& hub_cv, const bool& finished_flag,
                         std::chrono::steady_clock::time_point deadline, ActiveFn&& active_ok) {
    struct ThrGuard {
        std::thread& t; SlotVec& slots; std::shared_ptr<std::atomic<bool>> dn;
        ~ThrGuard() noexcept { if (t.joinable()) { if (slots.size() < slots.capacity()) slots.push_back({std::move(t), std::move(dn)}); else t.join(); } }
    } tg{thr, in_flight, done};
    bool fin = false;
    { std::unique_lock<std::mutex> wlk(hub_mtx); hub_cv.wait_until(wlk, deadline, [&]() { return finished_flag || !active_ok(); }); fin = finished_flag; }
    if (fin) thr.join(); else in_flight.push_back({std::move(thr), done});
    return fin;
}
}  // namespace

ShadowPoseDelta ComputePoseDeltaSe3(const std::array<double, 16>& a, const std::array<double, 16>& c) noexcept {
    ShadowPoseDelta out{};
    std::array<double, 16> inv_a{}, inv_c{};
    double ea = 0.0, ec = 0.0;
    if (!scene_graph::VerifyRigidTransformSE3(a, inv_a, ea) || !scene_graph::VerifyRigidTransformSE3(c, inv_c, ec))
        return out;
    const double dx = c[3] - a[3], dy = c[7] - a[7], dz = c[11] - a[11];
    const double dmm = std::hypot(dx, std::hypot(dy, dz));
    // trace(R_a^T * R_c) = sum_{i,j} R_a(i,j) * R_c(i,j)
    const double tr = a[0] * c[0] + a[1] * c[1] + a[2] * c[2] +
                      a[4] * c[4] + a[5] * c[5] + a[6] * c[6] +
                      a[8] * c[8] + a[9] * c[9] + a[10] * c[10];
    const double cos_th = std::clamp((tr - 1.0) * 0.5, -1.0, 1.0);
    const double ddeg = std::acos(cos_th) * kRadToDeg;
    if (!std::isfinite(dmm) || !std::isfinite(ddeg)) return out;
    out.delta_mm = dmm;
    out.delta_deg = ddeg;
    out.valid = true;
    return out;
}

ShadowCanaryRunner::ShadowCanaryRunner() : wait_hub_(std::make_shared<WaitHub>()) {
    in_flight_.reserve(kMaxInFlight);
}
ShadowCanaryRunner::~ShadowCanaryRunner() noexcept { Stop(120u); }

void ShadowCanaryRunner::CloseD9StreamLocked() noexcept {
    try {
        if (d9_stream_.is_open()) {
            d9_stream_.flush();
            d9_stream_.close();
        }
    } catch (...) {}
}

void ShadowCanaryRunner::ReapInFlight(bool wait_all) noexcept {
    try {
        for (auto it = in_flight_.begin(); it != in_flight_.end();) {
            if (wait_all || (it->done && it->done->load(std::memory_order_acquire))) {
                if (it->thr.joinable()) it->thr.join();
                it = in_flight_.erase(it);
            } else {
                ++it;
            }
        }
    } catch (...) {}
}

void ShadowCanaryRunner::Start(std::filesystem::path data_dir) {
    Stop(0u);
    {
        std::lock_guard<std::mutex> dlk(d9_mtx_);
        CloseD9StreamLocked();
        data_dir_ = std::move(data_dir);
        last_d9_ts_ns_ = 0ULL;
    }
    completed_.store(0ULL, std::memory_order_release);
    dropped_.store(0ULL, std::memory_order_release);
    timeouts_.store(0ULL, std::memory_order_release);
    failures_.store(0ULL, std::memory_order_release);
    stop_requested_.store(false, std::memory_order_release);
    running_.store(true, std::memory_order_release);
    try {
        worker_ = std::thread([this]() { WorkerLoop(); });
    } catch (...) {
        running_.store(false, std::memory_order_release);
        throw;
    }
}

void ShadowCanaryRunner::Stop(uint32_t graceful_drain_ms) noexcept {
    if (graceful_drain_ms > 0u && running_.load(std::memory_order_acquire)) (void)DrainIdle(graceful_drain_ms);
    {
        std::lock_guard<std::mutex> wlk(wait_hub_->mtx);
        stop_requested_.store(true, std::memory_order_release);
    }
    wait_hub_->cv.notify_all();
    {
        std::lock_guard<std::mutex> lk(queue_mtx_);
        queue_.clear();
    }
    queue_cv_.notify_all();
    if (worker_.joinable()) worker_.join();
    ReapInFlight(true);
    {
        std::lock_guard<std::mutex> dlk(d9_mtx_);
        CloseD9StreamLocked();
    }
    running_.store(false, std::memory_order_release);
}

bool ShadowCanaryRunner::SetMode(bool enabled, uint64_t budget_ms) {
    if (budget_ms < kMinBudgetMs || budget_ms > kMaxBudgetMs) return false;
    budget_ms_.store(budget_ms, std::memory_order_release);
    enabled_.store(enabled, std::memory_order_release);
    if (!enabled) BumpEpochAndDiscardPending();
    return true;
}

void ShadowCanaryRunner::BumpEpochAndDiscardPending() noexcept {
    {
        std::lock_guard<std::mutex> wlk(wait_hub_->mtx);
        epoch_.fetch_add(1ULL, std::memory_order_acq_rel);
    }
    wait_hub_->cv.notify_all();
    std::lock_guard<std::mutex> lk(queue_mtx_);
    queue_.clear();
}

bool ShadowCanaryRunner::DrainIdle(uint32_t timeout_ms) noexcept {
    try {
        std::unique_lock<std::mutex> lk(queue_mtx_);
        return idle_cv_.wait_for(lk, std::chrono::milliseconds(timeout_ms),
                                 [this]() { return queue_.empty() && !busy_.load(std::memory_order_acquire); });
    } catch (...) { return false; }
}

void ShadowCanaryRunner::SetTestHook(ShadowCanaryTestHook hook) {
    std::lock_guard<std::mutex> lk(hook_mtx_);
    test_hook_ = std::move(hook);
}

ShadowCanaryStats ShadowCanaryRunner::Stats() const noexcept {
    return {enabled_.load(std::memory_order_acquire), budget_ms_.load(std::memory_order_acquire),
            completed_.load(std::memory_order_acquire), dropped_.load(std::memory_order_acquire),
            timeouts_.load(std::memory_order_acquire), failures_.load(std::memory_order_acquire)};
}

bool ShadowCanaryRunner::SubmitPose6D(ShadowPose6DJob job) noexcept {
    return EnqueueShadowTask(enabled_, running_, stop_requested_, queue_mtx_, queue_cv_, queue_, kMaxQueueDepth, dropped_,
                             [&]() { QueuedTask t{}; t.kind = 0u; t.pose6d = std::move(job); return t; });
}
bool ShadowCanaryRunner::SubmitSeam(ShadowSeamJob job) noexcept {
    return EnqueueShadowTask(enabled_, running_, stop_requested_, queue_mtx_, queue_cv_, queue_, kMaxQueueDepth, dropped_,
                             [&]() { QueuedTask t{}; t.kind = 1u; t.seam = std::move(job); return t; });
}
bool ShadowCanaryRunner::SubmitPolicyChunk(ShadowPolicyChunkJob job) noexcept {
    return EnqueueShadowTask(enabled_, running_, stop_requested_, queue_mtx_, queue_cv_, queue_, kMaxQueueDepth, dropped_,
                             [&]() { QueuedTask t{}; t.kind = 2u; t.policy = std::make_shared<ShadowPolicyChunkJob>(std::move(job)); return t; });
}

uint64_t ShadowCanaryRunner::ReserveMonotonicD9TsLocked(uint64_t min_ts_ns) noexcept {
    const uint64_t ts = std::max(SteadyNowNs(), min_ts_ns);
    last_d9_ts_ns_ = std::max(last_d9_ts_ns_ + 1ULL, ts);
    return last_d9_ts_ns_;
}

bool ShadowCanaryRunner::WriteD9LineLocked(const std::string& json_utf8, bool stamp_monotonic_ts) noexcept {
    try {
        if (data_dir_.empty()) return true;
        auto doc = nlohmann::json::parse(json_utf8, nullptr, false);
        if (doc.is_discarded() || !doc.is_object()) return false;
        uint64_t hint_ts = 0ULL;
        if (!stamp_monotonic_ts && doc.contains("ts_ns") && doc["ts_ns"].is_number_unsigned())
            hint_ts = doc["ts_ns"].get<uint64_t>();
        doc["ts_ns"] = ReserveMonotonicD9TsLocked(hint_ts);
        if (!d9_stream_.is_open()) {
            std::error_code ec;
            std::filesystem::create_directories(data_dir_, ec);
            if (ec || !std::filesystem::is_directory(data_dir_, ec)) return false;
            d9_stream_.open(data_dir_ / "ai_predictions.jsonl", std::ios::binary | std::ios::app);
            if (!d9_stream_.is_open()) return false;
        }
        const std::string dump = doc.dump(-1, ' ', false, nlohmann::json::error_handler_t::replace);
        d9_stream_.write(dump.data(), static_cast<std::streamsize>(dump.size()));
        d9_stream_.put('\n');
        d9_stream_.flush();
        if (!d9_stream_.good()) { CloseD9StreamLocked(); return false; }
        return true;
    } catch (...) { CloseD9StreamLocked(); return false; }
}

bool ShadowCanaryRunner::AppendD9RecordSync(const std::string& json_object_utf8) noexcept {
    std::lock_guard<std::mutex> lk(d9_mtx_);
    return WriteD9LineLocked(json_object_utf8, false);
}

void ShadowCanaryRunner::WorkerLoop() noexcept {
    while (true) {
        QueuedTask task{};
        {
            std::unique_lock<std::mutex> lk(queue_mtx_);
            queue_cv_.wait(lk, [this]() { return stop_requested_.load(std::memory_order_acquire) || !queue_.empty(); });
            if (stop_requested_.load(std::memory_order_acquire) && queue_.empty()) break;
            if (queue_.empty()) continue;
            task = std::move(queue_.front());
            queue_.pop_front();
            busy_.store(true, std::memory_order_release);
        }
        try {
            if (task.kind == 0u) ExecutePose6D(task.pose6d);
            else if (task.kind == 1u) ExecuteSeam(task.seam);
            else if (task.policy) ExecutePolicyChunk(*task.policy);
        } catch (...) { failures_.fetch_add(1ULL, std::memory_order_relaxed); }
        {
            std::lock_guard<std::mutex> lk(queue_mtx_);
            busy_.store(false, std::memory_order_release);
            if (queue_.empty()) idle_cv_.notify_all();
        }
    }
}

void ShadowCanaryRunner::ExecutePose6D(const ShadowPose6DJob& job) noexcept {
    ReapInFlight(false);
    if (job.epoch != epoch_.load(std::memory_order_acquire) || !enabled_.load(std::memory_order_acquire) ||
        stop_requested_.load(std::memory_order_acquire)) return;
    if (in_flight_.size() >= kMaxInFlight) { dropped_.fetch_add(1ULL, std::memory_order_relaxed); return; }
    const auto t0 = std::chrono::steady_clock::now();
    const uint64_t bms = budget_ms_.load(std::memory_order_acquire);
    try {
        ShadowCanaryTestHook hook;
        { std::lock_guard<std::mutex> lk(hook_mtx_); hook = test_hook_; }
        auto st = std::make_shared<BoundedExecState>();
        auto hub = wait_hub_;
        bool finished = false, ok = false; std::string status = "OK";
        std::array<double, 16> can_pose{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
        double conf = 0.0, inl = 0.0, rms = 0.0;
        std::thread thr([job, hook = std::move(hook), st, hub]() noexcept {
            std::array<double, 16> cp{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
            double c_v = 0.0, i_v = 0.0, r_v = 0.0; bool ok_v = false; std::string st_v = "OK";
            try {
                if (hook) {
                    cp = job.active_pose; c_v = 0.95; i_v = 0.90; r_v = 0.12;
                    ok_v = hook(job.proposal_id, job.canary_card, cp, c_v, i_v, r_v);
                    if (!ok_v) st_v = "HOOK_REJECTED";
                } else {
                    pose_est::WorkpiecePoseConfig pcfg{}; pcfg.voxel_size_mm = 1.0;
                    pcfg.huber_delta_mm = std::clamp(job.canary_card.params.inlier_threshold_mm, 0.2, 10.0);
                    pcfg.trim_inlier_dist_mm = std::clamp(job.canary_card.params.inlier_threshold_mm * 1.5, 0.5, 10.0);
                    pcfg.max_icp_iterations = std::clamp<uint32_t>(job.canary_card.params.ransac_iterations / 10u, 15u, 60u);
                    pose_est::WorkpiecePoseProposal cprop{}; cprop.proposal_id = job.proposal_id + "_shadow";
                    cprop.workpiece_frame_id = job.workpiece_frame_id;
                    const auto est = pose_est::EstimateWorkpiecePose6D(
                        job.cad_model, job.scan_pts_base_mm, job.initial_T_base_wp, job.ref_seam_wp_mm, pcfg, cprop);
                    ok_v = (est == contracts::PerceptionStatus::OK);
                    if (ok_v) { cp = cprop.T_base_workpiece; c_v = cprop.confidence; i_v = cprop.inlier_ratio; r_v = cprop.rms_residual_mm; }
                    else st_v = contracts::ToString(est);
                }
            } catch (...) { ok_v = false; st_v = "EXCEPTION"; }
            { std::lock_guard<std::mutex> wlk(hub->mtx); st->pose = cp; st->conf = c_v; st->inl = i_v; st->rms = r_v; st->ok = ok_v; st->status = std::move(st_v); st->finished = true; }
            st->done->store(true, std::memory_order_release);
            hub->cv.notify_all();
        });
        auto active_ok = [&]() noexcept {
            return job.epoch == epoch_.load(std::memory_order_acquire) &&
                   enabled_.load(std::memory_order_acquire) && !stop_requested_.load(std::memory_order_acquire);
        };
        finished = WaitBoundedAndTrack(thr, in_flight_, st->done, hub->mtx, hub->cv, st->finished,
                                       t0 + std::chrono::milliseconds(bms), active_ok);
        if (finished) { can_pose = st->pose; conf = st->conf; inl = st->inl; rms = st->rms; ok = st->ok; status = std::move(st->status); }
        if (!active_ok()) return;
        const double lat_ms = std::max(0.001, std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count());
        const bool over_budget = !finished || lat_ms > static_cast<double>(bms);
        const ShadowPoseDelta delta = (finished && ok) ? ComputePoseDeltaSe3(job.active_pose, can_pose) : ShadowPoseDelta{};
        const bool failed = finished && (!ok || !delta.valid);
        if (failed) { if (ok && !delta.valid) status = "INVALID_SE3"; can_pose = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1}; }
        if (over_budget && !failed) status = "TIMEOUT_BUDGET_EXCEEDED";
        const auto rec = BuildShadowD9Json(job.session_id, job.proposal_id, job.workpiece_frame_id, job.scene_revision,
                                           job.active_card, job.canary_card, job.active_pose, can_pose,
                                           delta, lat_ms, over_budget, status.c_str(), conf, inl, rms);
        const std::string line = rec.dump(-1, ' ', false, nlohmann::json::error_handler_t::replace);
        std::lock_guard<std::mutex> dlk(d9_mtx_);
        if (job.epoch == epoch_.load(std::memory_order_acquire) && enabled_.load(std::memory_order_acquire)) {
            if (over_budget) timeouts_.fetch_add(1ULL, std::memory_order_relaxed);
            if (failed) failures_.fetch_add(1ULL, std::memory_order_relaxed);
            if (WriteD9LineLocked(line, true)) completed_.fetch_add(1ULL, std::memory_order_relaxed);
        }
    } catch (...) {
        if (job.epoch == epoch_.load(std::memory_order_acquire) && enabled_.load(std::memory_order_acquire))
            failures_.fetch_add(1ULL, std::memory_order_relaxed);
    }
}

void ShadowCanaryRunner::ExecuteSeam(const ShadowSeamJob& job) noexcept {
    ReapInFlight(false);
    if (job.epoch != epoch_.load(std::memory_order_acquire) || !enabled_.load(std::memory_order_acquire) ||
        stop_requested_.load(std::memory_order_acquire)) return;
    if (in_flight_.size() >= kMaxInFlight) { dropped_.fetch_add(1ULL, std::memory_order_relaxed); return; }
    const auto t0 = std::chrono::steady_clock::now();
    const uint64_t bms = budget_ms_.load(std::memory_order_acquire);
    const auto active_pose = SeamFrameFromProposal(job.active_proposal);
    try {
        ShadowCanaryTestHook hook;
        { std::lock_guard<std::mutex> lk(hook_mtx_); hook = test_hook_; }
        auto st = std::make_shared<BoundedExecState>();
        auto hub = wait_hub_;
        bool finished = false, ok = false; std::string status = "OK";
        std::array<double, 16> can_pose{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
        double conf = 0.0, inl = 0.0, rms = 0.0;
        std::thread thr([job, active_pose, hook = std::move(hook), st, hub]() noexcept {
            std::array<double, 16> cp = active_pose;
            double c_v = 0.0, i_v = 0.0, r_v = 0.0; bool ok_v = false; std::string st_v = "OK";
            try {
                if (hook) {
                    c_v = job.active_proposal.confidence; i_v = job.active_proposal.inlier_ratio; r_v = job.active_proposal.rms_residual_mm;
                    ok_v = hook(job.proposal_id, job.canary_card, cp, c_v, i_v, r_v);
                    if (!ok_v) st_v = "HOOK_REJECTED";
                } else {
                    contracts::SeamProposal cprop{}; cprop.proposal_id = job.proposal_id + "_shadow";
                    cprop.workpiece_frame_id = job.workpiece_frame_id; cprop.T_base_workpiece = job.T_base_workpiece;
                    const auto est = pose_est::ExtractPlanarFilletSeam(job.cloud_wp_mm, job.canary_card.params, cprop);
                    ok_v = (est == contracts::PerceptionStatus::OK);
                    if (ok_v) { cp = SeamFrameFromProposal(cprop); c_v = cprop.confidence; i_v = cprop.inlier_ratio; r_v = cprop.rms_residual_mm; }
                    else st_v = contracts::ToString(est);
                }
            } catch (...) { ok_v = false; st_v = "EXCEPTION"; }
            { std::lock_guard<std::mutex> wlk(hub->mtx); st->pose = cp; st->conf = c_v; st->inl = i_v; st->rms = r_v; st->ok = ok_v; st->status = std::move(st_v); st->finished = true; }
            st->done->store(true, std::memory_order_release);
            hub->cv.notify_all();
        });
        auto active_ok = [&]() noexcept {
            return job.epoch == epoch_.load(std::memory_order_acquire) &&
                   enabled_.load(std::memory_order_acquire) && !stop_requested_.load(std::memory_order_acquire);
        };
        finished = WaitBoundedAndTrack(thr, in_flight_, st->done, hub->mtx, hub->cv, st->finished,
                                       t0 + std::chrono::milliseconds(bms), active_ok);
        if (finished) { can_pose = st->pose; conf = st->conf; inl = st->inl; rms = st->rms; ok = st->ok; status = std::move(st->status); }
        if (!active_ok()) return;
        const double lat_ms = std::max(0.001, std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count());
        const bool over_budget = !finished || lat_ms > static_cast<double>(bms);
        const ShadowPoseDelta delta = (finished && ok) ? ComputePoseDeltaSe3(active_pose, can_pose) : ShadowPoseDelta{};
        const bool failed = finished && (!ok || !delta.valid);
        if (failed) { if (ok && !delta.valid) status = "INVALID_SE3"; can_pose = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1}; }
        if (over_budget && !failed) status = "TIMEOUT_BUDGET_EXCEEDED";
        const auto rec = BuildShadowD9Json(job.session_id, job.proposal_id, job.workpiece_frame_id, job.scene_revision,
                                           job.active_card, job.canary_card, active_pose, can_pose,
                                           delta, lat_ms, over_budget, status.c_str(), conf, inl, rms);
        const std::string line = rec.dump(-1, ' ', false, nlohmann::json::error_handler_t::replace);
        std::lock_guard<std::mutex> dlk(d9_mtx_);
        if (job.epoch == epoch_.load(std::memory_order_acquire) && enabled_.load(std::memory_order_acquire)) {
            if (over_budget) timeouts_.fetch_add(1ULL, std::memory_order_relaxed);
            if (failed) failures_.fetch_add(1ULL, std::memory_order_relaxed);
            if (WriteD9LineLocked(line, true)) completed_.fetch_add(1ULL, std::memory_order_relaxed);
        }
    } catch (...) {
        if (job.epoch == epoch_.load(std::memory_order_acquire) && enabled_.load(std::memory_order_acquire))
            failures_.fetch_add(1ULL, std::memory_order_relaxed);
    }
}

void ShadowCanaryRunner::ExecutePolicyChunk(const ShadowPolicyChunkJob& job) noexcept {
    ReapInFlight(false);
    auto active_ok = [&]() noexcept { return job.epoch == epoch_.load(std::memory_order_acquire) && enabled_.load(std::memory_order_acquire) && !stop_requested_.load(std::memory_order_acquire); };
    if (!active_ok()) return;
    if (in_flight_.size() >= kMaxInFlight) { dropped_.fetch_add(1ULL, std::memory_order_relaxed); return; }
    const auto t0 = std::chrono::steady_clock::now();
    const uint64_t bms = budget_ms_.load(std::memory_order_acquire);
    try {
        ShadowCanaryTestHook hook; { std::lock_guard<std::mutex> lk(hook_mtx_); hook = test_hook_; }
        auto st = std::make_shared<PolicyExecState>(); auto hub = wait_hub_;
        std::thread thr([job, hook = std::move(hook), st, hub]() noexcept {
            RunShadowPolicyChunkWork(job, hook, *st);
            { std::lock_guard<std::mutex> wlk(hub->mtx); st->finished = true; }
            st->done->store(true, std::memory_order_release); hub->cv.notify_all();
        });
        const bool finished = WaitBoundedAndTrack(thr, in_flight_, st->done, hub->mtx, hub->cv, st->finished, t0 + std::chrono::milliseconds(bms), active_ok);
        if (!active_ok()) return;
        const double lat_ms = std::max(0.001, std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count());
        const bool over_budget = !finished || lat_ms > static_cast<double>(bms), failed = finished && !st->ok;
        const char* st_str = failed ? st->status : (over_budget ? "TIMEOUT_BUDGET_EXCEEDED" : "OK");
        const std::string line = BuildShadowPolicyD9Line(job, finished ? st->result : PolicyEnergyScoreResult{}, lat_ms, over_budget, st_str);
        std::lock_guard<std::mutex> dlk(d9_mtx_);
        if (job.epoch == epoch_.load(std::memory_order_acquire) && enabled_.load(std::memory_order_acquire)) {
            if (over_budget) timeouts_.fetch_add(1ULL, std::memory_order_relaxed);
            if (failed) failures_.fetch_add(1ULL, std::memory_order_relaxed);
            if (WriteD9LineLocked(line, true)) completed_.fetch_add(1ULL, std::memory_order_relaxed);
        }
    } catch (...) { if (job.epoch == epoch_.load(std::memory_order_acquire) && enabled_.load(std::memory_order_acquire)) failures_.fetch_add(1ULL, std::memory_order_relaxed); }
}

}  // namespace robotperception::policy

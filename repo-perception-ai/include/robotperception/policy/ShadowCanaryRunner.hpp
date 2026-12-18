// Non-blocking SHADOW_CANARY inference runner & monotonic D9 audit writer (ADR-010, B22-U1).
// Zero robot control authority; canary failures/timeouts/exceptions never impact Active path (< 500 ms).
#pragma once
#include "robotperception/policy/ModelRegistry.hpp"
#include "robotperception/pose_est/WorkpiecePoseEstimator6D.hpp"
#include <array>
#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <filesystem>
#include <fstream>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>
namespace robotperception::policy {
struct ShadowPoseDelta { double delta_mm = 0.0, delta_deg = 0.0; bool valid = false; };
struct ShadowCanaryStats {
    bool enabled = true;
    uint64_t budget_ms = 120, completed_count = 0, dropped_count = 0, timeout_count = 0, failure_count = 0;
};
struct ShadowPose6DJob {
    uint64_t epoch = 0, scene_revision = 0;
    std::string proposal_id, workpiece_frame_id, session_id;
    ModelCard active_card{}, canary_card{};
    std::array<double, 16> active_pose{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    std::array<double, 16> initial_T_base_wp{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    std::vector<pose_est::OrientedPoint3D> cad_model;
    std::vector<std::array<double, 3>> scan_pts_base_mm, ref_seam_wp_mm;
};
struct ShadowSeamJob {
    uint64_t epoch = 0, scene_revision = 0;
    std::string proposal_id, workpiece_frame_id, session_id;
    ModelCard active_card{}, canary_card{};
    std::array<double, 16> T_base_workpiece{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    contracts::SeamProposal active_proposal{};
    std::vector<std::array<double, 3>> cloud_wp_mm;
};
// C++ test-only hook (never exposed over IPC) to inject deterministic canary latency/errors/poses.
using ShadowCanaryTestHook = std::function<bool(const std::string&, const ModelCard&, std::array<double, 16>&, double&, double&, double&)>;
struct ShadowPolicyChunkJob;
ShadowPoseDelta ComputePoseDeltaSe3(const std::array<double, 16>& active_pose, const std::array<double, 16>& canary_pose) noexcept;
class ShadowCanaryRunner {
public:
    static constexpr std::size_t kMaxQueueDepth = 4u, kMaxInFlight = 4u;
    static constexpr uint64_t kMinBudgetMs = 10ULL, kMaxBudgetMs = 450ULL;
    ShadowCanaryRunner();
    ~ShadowCanaryRunner() noexcept;
    ShadowCanaryRunner(const ShadowCanaryRunner&) = delete;
    ShadowCanaryRunner& operator=(const ShadowCanaryRunner&) = delete;
    void Start(std::filesystem::path data_dir);
    void Stop(uint32_t graceful_drain_ms = 120u) noexcept;
    bool SetMode(bool enabled, uint64_t budget_ms);
    void BumpEpochAndDiscardPending() noexcept;
    bool DrainIdle(uint32_t timeout_ms = 500u) noexcept;
    bool SubmitPose6D(ShadowPose6DJob job) noexcept;
    bool SubmitSeam(ShadowSeamJob job) noexcept;
    bool SubmitPolicyChunk(ShadowPolicyChunkJob job) noexcept;
    bool AppendD9RecordSync(const std::string& json_object_utf8) noexcept;
    template <typename Fn>
    auto WithD9Lock(uint64_t min_ts_ns, Fn&& fn) -> decltype(fn(uint64_t{})) {
        std::lock_guard<std::mutex> lk(d9_mtx_);
        CloseD9StreamLocked();
        return fn(ReserveMonotonicD9TsLocked(min_ts_ns));
    }
    void SetTestHook(ShadowCanaryTestHook hook);
    bool IsEnabled() const noexcept { return enabled_.load(std::memory_order_acquire); }
    uint64_t CurrentEpoch() const noexcept { return epoch_.load(std::memory_order_acquire); }
    ShadowCanaryStats Stats() const noexcept;

private:
    struct QueuedTask { uint8_t kind = 0u; ShadowPose6DJob pose6d{}; ShadowSeamJob seam{}; std::shared_ptr<ShadowPolicyChunkJob> policy{}; };
    struct WaitHub { std::mutex mtx; std::condition_variable cv; };
    struct InFlightSlot { std::thread thr; std::shared_ptr<std::atomic<bool>> done; };
    void WorkerLoop() noexcept;
    void ExecutePose6D(const ShadowPose6DJob& job) noexcept;
    void ExecuteSeam(const ShadowSeamJob& job) noexcept;
    void ExecutePolicyChunk(const ShadowPolicyChunkJob& job) noexcept;
    void ReapInFlight(bool wait_all) noexcept;
    void CloseD9StreamLocked() noexcept;
    uint64_t ReserveMonotonicD9TsLocked(uint64_t min_ts_ns) noexcept;
    bool WriteD9LineLocked(const std::string& json_utf8, bool stamp_monotonic_ts) noexcept;
    std::filesystem::path data_dir_;
    std::ofstream d9_stream_;
    mutable std::mutex queue_mtx_, d9_mtx_, hook_mtx_;
    std::condition_variable queue_cv_, idle_cv_;
    std::deque<QueuedTask> queue_;
    std::thread worker_;
    std::shared_ptr<WaitHub> wait_hub_;
    std::vector<InFlightSlot> in_flight_;
    ShadowCanaryTestHook test_hook_;
    std::atomic<bool> running_{false}, stop_requested_{false}, enabled_{true}, busy_{false};
    std::atomic<uint64_t> epoch_{1ULL}, budget_ms_{120ULL}, completed_{0ULL}, dropped_{0ULL}, timeouts_{0ULL}, failures_{0ULL};
    uint64_t last_d9_ts_ns_ = 0ULL;
};
}  // namespace robotperception::policy

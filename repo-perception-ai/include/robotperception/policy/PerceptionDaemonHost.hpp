// Isolated Non-RT perception daemon host & D9 ai_predictions.jsonl logger (M-PER; F065, F068).
#pragma once
#include "robotperception/policy/ModelRegistry.hpp"
#include "robotperception/policy/ShadowCanaryRunner.hpp"
#include "robotperception/pose_est/CadMeshSeamExtractor.hpp"
#include "robotperception/pose_est/CurvedGrooveMultiPassExtractor.hpp"
#include "robotperception/pose_est/PostWeldBeadInspector.hpp"
#include "robotperception/pose_est/WorkpiecePoseEstimator6D.hpp"
#include <array>
#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <filesystem>
#include <mutex>
#include <string>
#include <thread>

namespace robotperception::policy {
enum class PerceptionDaemonStatus : uint8_t {
    OK = 0, INVALID_CONFIG = 1, ALREADY_RUNNING = 2, BIND_FAILED = 3, READY_FILE_ERROR = 4, LOG_ERROR = 5
};
const char* ToString(PerceptionDaemonStatus status) noexcept;
struct PerceptionDaemonConfig {
    std::string rep_endpoint = "tcp://127.0.0.1:5570";
    std::filesystem::path data_dir{}, ready_file{}, stop_file{};
    uint64_t max_runtime_ms = 0;
    uint32_t simulated_delay_ms = 0;
    std::filesystem::path registry_dir{};
};
class PerceptionDaemonHost {
public:
    explicit PerceptionDaemonHost(PerceptionDaemonConfig cfg);
    ~PerceptionDaemonHost() noexcept;
    PerceptionDaemonHost(const PerceptionDaemonHost&) = delete;
    PerceptionDaemonHost& operator=(const PerceptionDaemonHost&) = delete;
    PerceptionDaemonStatus RunBlocking();
    PerceptionDaemonStatus StartAsync();
    PerceptionDaemonStatus Stop() noexcept;
    void RequestStop() noexcept { stop_requested_.store(true, std::memory_order_release); }
    bool IsRunning() const noexcept { return running_.load(std::memory_order_acquire); }
    std::string BoundRepEndpoint() const;
    uint64_t HandledRequests() const noexcept { return handled_requests_.load(std::memory_order_acquire); }
    void SetShadowCanaryTestHook(ShadowCanaryTestHook hook) { shadow_runner_.SetTestHook(std::move(hook)); }
    bool DrainShadowCanary(uint32_t timeout_ms = 500u) noexcept { return shadow_runner_.DrainIdle(timeout_ms); }
    ShadowCanaryStats ShadowStats() const noexcept { return shadow_runner_.Stats(); }
private:
    PerceptionDaemonStatus ExecuteOwned();
    std::string HandleRawIpcMessage(const std::string& raw_utf8, bool& out_log_ok);
    bool AppendD9PredictionRecord(const contracts::SeamProposal& prop);
    bool AppendD9PoseRecord(const pose_est::WorkpiecePoseProposal& prop);
    bool AppendD9CadRecord(const pose_est::CadSeamProposalBatch& batch);
    PerceptionDaemonConfig cfg_;
    scene_graph::WorldSnapshot current_world_{};
    ModelRegistry registry_{};
    ShadowCanaryRunner shadow_runner_{};
    std::array<double, 16> sensor_calib_T_flange_sensor_{
        1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0};
    std::string sensor_calib_id_ = "default_identity";
    uint64_t sensor_calib_rev_ = 0;
    mutable std::mutex state_mtx_;
    std::condition_variable init_cv_;
    std::string bound_rep_;
    std::thread worker_;
    std::atomic<bool> running_{false}, stop_requested_{false};
    std::atomic<uint64_t> handled_requests_{0};
    uint64_t proposal_seq_ = 0, last_mono_ns_ = 0;
    PerceptionDaemonStatus init_status_ = PerceptionDaemonStatus::OK, final_status_ = PerceptionDaemonStatus::OK;
    bool active_ = false, init_done_ = false, freeze_world_ts_ = false;
};
}  // namespace robotperception::policy

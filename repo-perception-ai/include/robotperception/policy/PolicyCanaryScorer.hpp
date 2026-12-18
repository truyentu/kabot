// Non-RT SHADOW_CANARY policy action-chunk Energy Score OOD scorer (HIL-UMI Eq. 4-6; ADR-011, V6-U6B).
// Zero robot control authority; zero dependency on robotcontracts, robot_hardware_sim, or robotcore_kernel.
#pragma once
#include "robotperception/policy/ShadowCanaryRunner.hpp"
#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace robotperception::policy {

inline constexpr std::size_t kMaxPolicySamples = 16u;
inline constexpr std::size_t kMaxPolicyHorizon = 64u;
inline constexpr uint8_t kMinPolicyJoints = 3u;
inline constexpr uint8_t kMaxPolicyJoints = 11u;
inline constexpr std::size_t kMaxPolicyIpcBytes = 262144u;
inline constexpr double kDefaultOodEnergyThreshold = 5.0;

enum class PolicyActionSpace : uint8_t { JOINT = 0, SE3 = 1 };

enum class PolicyScoreStatus : uint8_t {
    OK = 0,
    INVALID_ARGUMENT = 1,
    INVALID_DIMENSIONS = 2,
    NON_FINITE = 3,
    NON_ZERO_TAIL = 4,
    INVALID_SE3 = 5,
    TOO_LARGE = 6
};

const char* ToString(PolicyActionSpace space) noexcept;
const char* ToString(PolicyScoreStatus status) noexcept;

struct PolicyActionChunk {
    // JOINT: [0..active_joints-1] in SI rad/m (ADR-009), [active_joints..15] MUST be 0.0.
    // SE3: row-major 4x4 rigid transform (16 finite doubles passing VerifyRigidTransformSE3).
    std::vector<std::array<double, 16>> steps;
};

struct ShadowPolicyChunkJob {
    uint64_t epoch = 0;
    uint64_t scene_revision = 0;
    std::string policy_id;
    std::string policy_version;
    std::string policy_sha256;
    std::string proposal_id;
    std::string session_id;
    std::string workpiece_frame_id = "base";
    PolicyActionSpace space = PolicyActionSpace::JOINT;
    uint8_t active_joints = 6u;
    bool position_unit_is_mm = true;
    double rotation_weight = 1.0;
    double ood_energy_threshold = kDefaultOodEnergyThreshold;
    std::array<double, 11> joint_weights{1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1};
    std::vector<PolicyActionChunk> samples;
    bool has_eval_chunk = false;
    PolicyActionChunk eval_chunk{};
};

struct PolicyEnergyScoreResult {
    PolicyScoreStatus status = PolicyScoreStatus::INVALID_ARGUMENT;
    std::size_t sample_count = 0;
    std::size_t horizon = 0;
    double ood_energy_score = 0.0;
    double mean_eval_distance = 0.0;
    double mean_pairwise_spread = 0.0;
    double delta_mm = 0.0;
    double delta_deg = 0.0;
    bool ood_triggered = false;
};

struct PolicyExecState {
    PolicyEnergyScoreResult result{};
    bool ok = false;
    bool finished = false;
    const char* status = "OK";
    std::shared_ptr<std::atomic<bool>> done = std::make_shared<std::atomic<bool>>(false);
};

bool ValidatePolicyIdentity(const ShadowPolicyChunkJob& job) noexcept;
PolicyScoreStatus ComputePolicyEnergyScore(const ShadowPolicyChunkJob& job, PolicyEnergyScoreResult& out) noexcept;
void RunShadowPolicyChunkWork(const ShadowPolicyChunkJob& job, const ShadowCanaryTestHook& hook, PolicyExecState& out_state) noexcept;
std::string BuildShadowPolicyD9Line(const ShadowPolicyChunkJob& job, const PolicyEnergyScoreResult& res,
                                    double latency_ms, bool budget_exceeded, const char* status_str);
std::string HandleSubmitShadowPolicyChunkIpc(const std::string& payload_json_utf8, const std::string& correlation_id,
                                             int64_t ts_ms, uint64_t scene_revision, const std::string& req_session_id,
                                             ShadowCanaryRunner& shadow_runner);

}  // namespace robotperception::policy

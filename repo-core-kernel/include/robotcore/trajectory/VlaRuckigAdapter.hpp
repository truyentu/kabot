/**
 * Hard-RT 0-heap Type-V OTG adapter for SERVO_STREAM_VLA (ADR-009/ADR-011).
 * Hides vendored Ruckig<11> MIT behind alignas(64) opaque storage (<= 48 KiB):
 * zero Ruckig includes, zero <chrono>, zero heap allocation, zero exceptions.
 */
#pragma once
#include <array>
#include <cstddef>
#include <cstdint>
#include <type_traits>
#include <robotcontracts/abi_vla_v1.h>
#include "robotcore/safety/SafetyConfig.hpp"
#include "robotcore/safety/SafetyDynamicLimits.hpp"

namespace robotcore::trajectory {

constexpr std::size_t kVlaRuckigStorageBytes = 40960u;  // 40 KiB <= 48 KiB opaque storage
static_assert(kVlaRuckigStorageBytes <= 49152u);

enum class VlaRuckigStatus : uint8_t {
    OK = 0, STOP2_ACTIVE = 1, STOP2_STANDSTILL = 2, NOT_CONFIGURED = 3,
    INVALID_CONFIG = 4, INVALID_PACKET = 5, INVALID_STATE = 6, CALCULATION_FAILED = 7
};

enum class VlaRuckigMode : uint8_t {
    IDLE = 0, TRACKING = 1, TAIL_BRAKE = 2, STOP2_VELOCITY = 3, STOP2_POSITION = 4
};

const char* ToString(VlaRuckigStatus status) noexcept;
const char* ToString(VlaRuckigMode mode) noexcept;

struct VlaRuckigConfigPod {
    double stop2_boundary_eps = 1.0e-4;
    uint64_t max_obs_age_ns = 250000000ULL;
    uint8_t trusted_authority_cap_pct = 100u;
    uint8_t reserved[7]{};
};

struct VlaRuckigStepOutputPod {
    std::array<double, safety::MAX_JOINTS> q{}, qd{}, qdd{}, qddd{}, clamped_target_af{};
    double trajectory_duration_s = 0.0;
    uint16_t target_waypoint_idx = 0u;
    VlaRuckigMode mode = VlaRuckigMode::IDLE;
    uint8_t outside_braking_set = 0u;
    uint8_t new_calculation = 0u;
    uint8_t reserved[3]{};
};

// Two-sided overflow-safe & ULP-verified target acceleration clamp.
double ClampTargetAccelerationTwoSided(
    double af_wanted, double vf, double v_min, double v_max, double a_max, double j_max) noexcept;

class VlaRuckigAdapter {
public:
    VlaRuckigAdapter() noexcept;
    ~VlaRuckigAdapter() noexcept;
    VlaRuckigAdapter(const VlaRuckigAdapter&) = delete;
    VlaRuckigAdapter& operator=(const VlaRuckigAdapter&) = delete;
    VlaRuckigAdapter(VlaRuckigAdapter&&) = delete;
    VlaRuckigAdapter& operator=(VlaRuckigAdapter&&) = delete;

    VlaRuckigStatus Configure(
        const safety::SafetyConfig& safety_cfg, const safety::SafetyDynamicLimitsPod& dyn_limits,
        const std::array<double, safety::MAX_JOINTS>& init_q,
        const VlaRuckigConfigPod& adapter_cfg = {}) noexcept;

    VlaRuckigStatus SyncFromFeedback(
        const std::array<double, safety::MAX_JOINTS>& fb_q,
        const std::array<double, safety::MAX_JOINTS>& fb_qd,
        const std::array<double, safety::MAX_JOINTS>& fb_qdd = {}) noexcept;

    VlaRuckigStatus StepFromChunk(
        const VlaChunkPacketV1& pkt, uint64_t now_ns, VlaRuckigStepOutputPod& out) noexcept;
    VlaRuckigStatus StepStop2(VlaRuckigStepOutputPod& out) noexcept;

    bool IsConfigured() const noexcept;
    int32_t ActiveJoints() const noexcept;

private:
    alignas(64) uint8_t storage_[kVlaRuckigStorageBytes]{};
};

static_assert(std::is_trivially_copyable_v<VlaRuckigConfigPod> && std::is_standard_layout_v<VlaRuckigConfigPod> &&
              std::is_trivially_copyable_v<VlaRuckigStepOutputPod> && std::is_standard_layout_v<VlaRuckigStepOutputPod>);
static_assert(!std::is_copy_constructible_v<VlaRuckigAdapter> && !std::is_copy_assignable_v<VlaRuckigAdapter> &&
              !std::is_move_constructible_v<VlaRuckigAdapter> && !std::is_move_assignable_v<VlaRuckigAdapter>);
static_assert(alignof(VlaRuckigAdapter) == 64 && sizeof(VlaRuckigAdapter) <= 49152u);

}  // namespace robotcore::trajectory

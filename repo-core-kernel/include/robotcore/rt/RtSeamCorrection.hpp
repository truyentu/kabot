/**
 * Hard-RT 1 kHz seam-offset Jacobian adapter & ADR-004 20% residual authority limiter.
 * Fixed-size POD, noexcept, zero-heap (#define EIGEN_NO_MALLOC), zero prohibited RT tokens.
 * Resolves RtCommandV1::seam_offset into bounded joint superposition BEFORE SafetyShield::Verify.
 */
#pragma once
#include "robotcore/safety/SafetyShield.hpp"
#include <array>
#include <cstdint>
#include <type_traits>
#include <utility>

namespace robotcore::rt {

constexpr double kMaxRtSeamPosOffsetMm = 5.0;
constexpr double kMaxRtSeamOriOffsetRad = 0.08726646259971647;  // 5.0 deg in rad
constexpr double kMaxRtResidualAuthorityRatio = 0.20;           // ADR-004 <= 20% residual authority
constexpr double kMaxSeamJointOffsetRad = 0.35;                 // REVOLUTE cumulative cap (rad)
constexpr double kMaxSeamJointOffsetM = 0.010;                  // PRISMATIC cumulative cap (10 mm in SI m, ADR-009)

struct RtSeamStatePod {
    std::array<double, safety::MAX_ROBOT_JOINTS> active_dq_rad{};
    std::array<double, safety::MAX_ROBOT_JOINTS> active_dqd_rad_s{};
    double active_dq_j7 = 0.0;
    double active_dqd_j7_s = 0.0;
    bool active = false;
    bool clamped_20pct = false;
    uint8_t reserved[6]{};

    double ActiveArmDq(std::size_t i) const noexcept {
        return (i < 6u) ? active_dq_rad[i] : ((i == 6u) ? active_dq_j7 : 0.0);
    }
};

class RtSeamCorrector {
public:
    RtSeamCorrector() noexcept = default;

    void Reset() noexcept;
    void HaltVelocityKeepOffset() noexcept;
    const RtSeamStatePod& State() const noexcept { return state_; }

    static uint16_t ValidateCommandSeamFields(const safety::SafetyConfig& cfg,
                                              const RtCommandV1& cmd,
                                              const safety::SafetyKinematicsModelPod* model = nullptr) noexcept;

    static bool ComputeDesiredSeamJointOffset(const safety::SafetyConfig& cfg,
                                              const std::array<double, safety::MAX_ROBOT_JOINTS>& ref_q_rad,
                                              const float (&seam_offset)[6],
                                              std::array<double, safety::MAX_ROBOT_JOINTS>& out_dq_rad) noexcept;

    static bool ComputeDesiredSeamJointOffsetNdof(const safety::SafetyConfig& cfg,
                                                  const safety::SafetyKinematicsModelPod& model,
                                                  const std::array<double, safety::MAX_JOINTS>& ref_q,
                                                  const float (&seam_offset)[6],
                                                  std::array<double, safety::MAX_JOINTS>& out_dq) noexcept;

    uint16_t StepSuperposition(const safety::SafetyConfig& cfg,
                               const RtCommandV1& cmd,
                               const RtFeedbackV1& fb,
                               std::array<double, safety::MAX_JOINTS>& out_target_q,
                               std::array<double, safety::MAX_JOINTS>& out_target_qd,
                               const safety::SafetyKinematicsModelPod* model = nullptr) noexcept;

private:
    RtSeamStatePod state_{};
};

static_assert(std::is_trivially_copyable_v<RtSeamStatePod> && std::is_standard_layout_v<RtSeamStatePod>);
static_assert(std::is_trivially_copyable_v<RtSeamCorrector> && std::is_standard_layout_v<RtSeamCorrector>);
static_assert(noexcept(RtSeamCorrector::ValidateCommandSeamFields(
    std::declval<const safety::SafetyConfig&>(), std::declval<const RtCommandV1&>())));

}  // namespace robotcore::rt

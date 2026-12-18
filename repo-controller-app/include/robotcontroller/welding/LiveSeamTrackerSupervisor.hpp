// Non-RT Live Seam Tracker Supervisor (Wave 4: F033, F034, F051; B15-U4).
// Transforms bounded sensor lateral/height seam proposals along the active Darboux seam frame
// into base-frame RtCommandV1::seam_offset with fail-closed freshness, slew, and decay-to-zero.
#pragma once

#include <array>
#include <cstdint>

namespace robotcontroller::welding {

enum class SeamTrackSupervisorState : uint8_t {
    OFF = 0, ARMED = 1, TRACKING = 2, LOST_DECAY = 3, PERCEPTION_OFFLINE = 4, FAULT_ABORTED = 5
};

const char* ToString(SeamTrackSupervisorState s) noexcept;

struct SeamTrackSupervisorConfig {
    bool enabled = false, require_arc_on = true;
    double max_lateral_mm = 5.0, max_height_mm = 5.0, max_step_rate_mm_s = 15.0;
    uint64_t max_stale_ns = 150000000ULL;
};

struct SeamSensorProposalInput {
    uint64_t ts_ns = 0;
    double lateral_offset_mm = 0.0, height_offset_mm = 0.0, confidence = 0.0;
    uint32_t lost_frames = 0;
    bool valid = false, tracking_lost = false, perception_online = true;
};

struct SeamSupervisorDecision {
    SeamTrackSupervisorState state = SeamTrackSupervisorState::OFF;
    bool apply_rt_offset = false, clamped_envelope = false;
    std::array<float, 6> base_offset_mm_rad{};
    double applied_lateral_mm = 0.0, applied_height_mm = 0.0, confidence = 0.0;
    uint32_t lost_frames = 0;
};

class LiveSeamTrackerSupervisor {
public:
    static constexpr double kHardMaxOffsetMm = 5.0, kHardMaxStepRateMmS = 50.0;
    static constexpr uint64_t kMinStaleNs = 1000000ULL, kMaxStaleNs = 1000000000ULL;

    bool Configure(const SeamTrackSupervisorConfig& cfg, bool allow_seam_offset) noexcept;
    void Reset() noexcept;
    void LatchFaultAbort() noexcept;
    void IngestProposal(const SeamSensorProposalInput& prop) noexcept;

    SeamSupervisorDecision Evaluate(uint64_t now_ns, bool trajectory_active, bool arc_on,
                                    const std::array<double, 3>& seam_tangent_base,
                                    const std::array<double, 3>& surface_normal_base) noexcept;

    const SeamTrackSupervisorConfig& Config() const noexcept { return cfg_; }
    SeamTrackSupervisorState State() const noexcept { return state_; }
    const SeamSupervisorDecision& LastDecision() const noexcept { return last_decision_; }

private:
    SeamTrackSupervisorConfig cfg_{};
    SeamSensorProposalInput prop_{};
    SeamSupervisorDecision last_decision_{};
    uint64_t last_eval_ns_ = 0;
    double cmd_lat_mm_ = 0.0, cmd_hgt_mm_ = 0.0;
    SeamTrackSupervisorState state_ = SeamTrackSupervisorState::OFF;
    bool has_prop_ = false;
};

}  // namespace robotcontroller::welding

// Internal Non-RT Burst Trajectory Builders (Lookahead, Bezier, CIRC, SLIN, PTP_SPLINE, 6R+2 RTCP).
#pragma once
#include "robotcontroller/exec/BurstPreflightPipeline.hpp"
#include <robotcore/kinematics/NdofKinematics.hpp>
#include <robotcore/trajectory/JointPtpN.hpp>
#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace robotcontroller::exec::detail {
struct PreflightError {
    BurstPreflightStage stage = BurstPreflightStage::NONE; BurstPreflightStatus status = BurstPreflightStatus::OK;
    SourceSpanPod span{}; std::string code, detail; uint64_t conflict_out_mask64 = 0ULL;
};
struct BurstWorkcellRuntime {
    const robotcore::config::RobotPackage* pkg = nullptr; jobs::ToolFrameSnapshot active_tool{}; robotcore::safety::SafetyConfig sc_tool{};
    robotcore::kinematics::UrdfChain11Pod chain{}, arm_only_chain{}; robotcore::trajectory::JointMotionLimitsN jlim{};
    robotcore::kinematics::FkTransform inv_home_fp{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    double dt = 0.001, payload_v = 1.0, payload_aj = 1.0, cart_a_max = 650.0, cart_j_max = 3500.0;
    uint16_t pris_mask = 0u; int nj = 6, arm_dof = 6, ext_dof = 0, track_dof = 0, pos_dof = 0;
    bool is_t1 = true, use_pieper_6r = false, has_dynamic_pos = false;
};
BurstPreflightStatus BuildBurstWorkcellRuntime(const BurstPreflightContext& ctx, BurstWorkcellRuntime& out_rt, PreflightError& out_err);
bool ComputeBaseAndWpPositionsRt(const BurstWorkcellRuntime& rt, const std::array<double, 11>& q, bool use_rtcp, std::array<double, 3>& out_b, std::array<double, 3>& out_w) noexcept;
bool TransformSceneForPositionerPose(const BurstWorkcellRuntime& rt, const std::array<double, 11>& q, const planning::ValidatedSceneView& base_scene, planning::ValidatedSceneView& io_dyn_scene) noexcept;
BurstPreflightStatus GenerateBurstSamples(const BurstPreflightContext& ctx, const BurstWorkcellRuntime& rt, const std::vector<MotionSegmentIr>& burst_segments, const std::vector<int16_t>& sw_indices, std::vector<BurstTrajectorySamplePod>& out_samples, std::vector<uint8_t>& out_sample_rtcp, PreflightError& out_err);
}  // namespace robotcontroller::exec::detail

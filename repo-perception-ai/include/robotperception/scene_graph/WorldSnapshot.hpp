// Immutable calibrated WorldSnapshot, SE(3) frame graph & OBB resolver (M-WORLD; F066, F080).
#pragma once

#include "robotperception/contracts/PerceptionContracts.hpp"
#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace robotperception::scene_graph {

bool VerifyRigidTransformSE3(const std::array<double, 16>& tf,
                             std::array<double, 16>& out_inv,
                             double& out_max_err) noexcept;

std::array<double, 16> MultiplySE3(const std::array<double, 16>& a,
                                   const std::array<double, 16>& b) noexcept;

std::array<double, 3> TransformPointSE3(const std::array<double, 16>& tf,
                                        const std::array<double, 3>& pt_mm) noexcept;

bool QuatWxyzToRotation3x3(const std::array<double, 4>& quat_wxyz,
                           std::array<double, 9>& out_rot) noexcept;

std::array<double, 4> Rotation3x3ToQuatWxyz(const std::array<double, 9>& rot) noexcept;

class WorldSnapshot {
public:
    static constexpr std::size_t kMaxFrames = 32;
    static constexpr std::size_t kMaxObstacles = 64;
    static constexpr std::size_t kMaxJsonBytes = 524288;

    WorldSnapshot() = default;

    static contracts::PerceptionStatus BuildValidated(
        uint64_t ts_ns,
        uint64_t scene_revision,
        std::string producer,
        std::vector<contracts::FrameEdge> frames,
        std::vector<contracts::OrientedBoxObstacle> obstacles,
        WorldSnapshot& out);

    bool IsValid() const noexcept { return valid_; }
    uint64_t TimestampNs() const noexcept { return ts_ns_; }
    uint64_t SceneRevision() const noexcept { return scene_revision_; }
    const std::string& Producer() const noexcept { return producer_; }
    const std::vector<contracts::FrameEdge>& Frames() const noexcept { return frames_; }
    const std::vector<contracts::OrientedBoxObstacle>& Obstacles() const noexcept { return obstacles_; }

    contracts::PerceptionStatus CheckFreshness(uint64_t now_ns, uint64_t max_age_ns) const noexcept;
    bool ResolveTransformFromBase(const std::string& target_frame_id,
                                  std::array<double, 16>& out_T_base_target) const noexcept;
    bool ResolveObstacleInBase(std::size_t idx,
                               contracts::OrientedBoxObstacle& out_base_obb) const noexcept;

    std::string ToJsonString() const;
    static contracts::PerceptionStatus FromJsonString(const std::string& json_utf8, WorldSnapshot& out);

private:
    uint64_t ts_ns_ = 0;
    uint64_t scene_revision_ = 0;
    std::string producer_;
    std::vector<contracts::FrameEdge> frames_;
    std::vector<contracts::OrientedBoxObstacle> obstacles_;
    bool valid_ = false;
};

}  // namespace robotperception::scene_graph

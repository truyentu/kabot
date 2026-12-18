// Deterministic RANSAC + PCA two-plane fillet seam extractor & seam-proposal/0.1 codec (M-PER; F064).
#pragma once
#include "robotperception/scene_graph/WorldSnapshot.hpp"
#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace robotperception::pose_est {
struct PlanarFilletExtractorConfig {
    double inlier_threshold_mm = 1.5, min_dihedral_deg = 25.0, min_seam_length_mm = 5.0;
    std::size_t min_plane_inliers = 16;
    uint32_t ransac_iterations = 512;
    uint64_t rng_seed = 0xE502BEEFULL;
};
contracts::PerceptionStatus ExtractPlanarFilletSeam(
    const std::vector<std::array<double, 3>>& points_wp_mm, const PlanarFilletExtractorConfig& cfg,
    contracts::SeamProposal& io_proposal) noexcept;
std::vector<std::array<double, 3>> GenerateSyntheticFilletScan(
    double seam_len_mm, double noise_sigma_mm, std::size_t points_per_plane = 48,
    std::size_t outlier_count = 12, uint64_t seed = 0x5CA11001ULL);
std::string SerializeSeamProposalJson(const contracts::SeamProposal& proposal);
contracts::PerceptionStatus ParseSeamProposalJson(const std::string& json_utf8, contracts::SeamProposal& out);
}  // namespace robotperception::pose_est

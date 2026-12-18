// Clean-room Multi-Body CAD Mesh Seam Extractor & 3D Ray-Cast Accessibility Checker (M-PER; F060, F067; B17-U3).
// Zero OpenCASCADE / repo-core-kernel / repo-hardware dependency; always emits review_status="proposal" (ADR-004).
#pragma once
#include "robotperception/scene_graph/WorldSnapshot.hpp"
#include <array>
#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

namespace robotperception::pose_est {

inline constexpr const char* kCadAssemblySchema = "cad-mesh-assembly/0.1";

enum class CadSeamJointKind : uint8_t { BUTT = 0, FILLET = 1, LAP = 2, V_GROOVE = 3, CORNER = 4 };
const char* ToString(CadSeamJointKind kind) noexcept;

struct CadTriangle3D {
    std::array<std::array<double, 3>, 3> v{};
    std::array<double, 3> normal{0.0, 0.0, 1.0};
};

struct CadMeshBody {
    std::string body_id = "part_01";
    std::vector<CadTriangle3D> triangles;
};

struct CadMeshAssembly {
    std::string assembly_id = "cad_asm_01";
    std::vector<CadMeshBody> bodies;
};

struct CadSeamExtractorConfig {
    double proximity_gap_mm = 3.0, min_seam_length_mm = 12.0;
    double torch_ray_length_mm = 160.0, min_openness_deg = 35.0;
    uint32_t cone_rays = 16;
};

struct CadSeamCandidate {
    std::string seam_id, body_a, body_b, review_status = "proposal";
    CadSeamJointKind joint_kind = CadSeamJointKind::FILLET;
    double dihedral_deg = 90.0, length_mm = 0.0, spatial_openness_deg = 90.0, confidence = 0.9;
    bool is_accessible = true;
    std::vector<std::array<double, 3>> points_wp_mm, localized_base_mm;
    std::array<double, 3> surface_normal_wp{0.0, 0.0, 1.0}, seam_tangent_wp{1.0, 0.0, 0.0};
};

struct CadSeamProposalBatch {
    std::string proposal_id = "cad_prop_01", assembly_id = "cad_asm_01", workpiece_frame_id = "workpiece";
    std::string review_status = "proposal", model_id = "cad_mesh_seam_extractor_v1";
    std::string model_version = "0.1.0", model_sha256{}, rollout_lane = "active";
    uint64_t ts_ns = 0, scene_revision = 0;
    std::array<double, 16> T_base_workpiece{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    double inference_ms = 0.0;
    uint32_t total_candidates = 0, accessible_count = 0, occluded_count = 0;
    std::vector<CadSeamCandidate> seams;
};

bool IsSafeRelativeStlPath(const std::filesystem::path& allowed_dir, const std::string& rel_utf8,
                           std::filesystem::path& out_path) noexcept;
contracts::PerceptionStatus LoadStlMeshBounded(
    const std::filesystem::path& stl_path, const std::string& body_id, CadMeshBody& out_body);
contracts::PerceptionStatus ParseCadAssemblyJson(
    const std::string& json_utf8, const std::filesystem::path& allowed_stl_dir, CadMeshAssembly& out_asm);
CadMeshAssembly BuildDefaultGussetBoxCadAssembly(double scale = 1.0);
contracts::PerceptionStatus ExtractCadMeshSeams(
    const CadMeshAssembly& assembly, const std::array<double, 16>& T_base_workpiece,
    const CadSeamExtractorConfig& cfg, CadSeamProposalBatch& io_batch);
bool HandleExtractCadSeamsPayload(
    const std::string& req_payload_json, const std::filesystem::path& allowed_stl_dir,
    const std::array<double, 16>& T_base_workpiece, uint64_t ts_ns, uint64_t scene_rev, uint64_t seq,
    const std::string& wp_frame, const std::string& model_ver, const std::string& model_sha,
    const std::string& lane, CadSeamProposalBatch& out_batch, std::string& out_json,
    std::string& out_err_code, std::string& out_err_detail);

}  // namespace robotperception::pose_est

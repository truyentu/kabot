// Non-RT canonical content serializer & deterministic artifact hasher (AI-TEACH-01-CF07, R3).
// Compile-time hardware isolation: pure C++17 stdlib + forward declarations only.
// D1: Structural pins exclude observed poses. D2: Zero self-hash & §4.8.1 fail-closed. D3: 13/13 WeldRecipe parity.
#pragma once
#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>
namespace robotcore::config { struct RobotPackage; }
namespace robotcore::safety { struct SafetyConfig; struct ToolPayloadPod; struct RatedPayloadEnvelopePod; }
namespace robotcontroller::welding { struct WeldRecipe; }
namespace robotcontroller::exec {
struct BurstPreflightResult; struct BurstTrajectorySamplePod; struct LoweredTeachingProgram;
struct TeachingPreviewCollisionPolicy; struct TeachingPreviewContext; struct TeachingSimulationTimelineMarker;
}
namespace robotcontroller::planning {
struct TeachingApprovedAssets; struct TeachingEnvelopeReport; struct TeachingSkillCatalog; struct TeachingWorldSnapshot;
inline constexpr std::size_t kMaxCanonicalJsonBytes = 262144u, kMaxCanonicalJsonDepth = 64u;
inline constexpr const char* kTeachingArtifactVerifierVersionV10 = "teaching-verifier/1.0";
inline constexpr const char* kTeachingArtifactBackendSimOnly = "SIM_ONLY";
enum class TeachingHashStatus : uint8_t {
    OK = 0, PARSE_ERROR = 1, INVALID_UTF8_OR_BOM = 2, DUPLICATE_KEY = 3,
    NON_FINITE_OR_OUT_OF_RANGE = 4, INVALID_INPUT = 5, INTEGRITY_MISMATCH = 6,
    POLICY_VIOLATION = 7, ACCEPTANCE_INVARIANT_FAILED = 8
};
const char* ToString(TeachingHashStatus status) noexcept;
bool IsValidTeachingSha256Hex64(std::string_view hex) noexcept;
struct TeachingExecutionPins {
    std::string scene_geometry_hash, recipe_content_hash, robot_package_hash;
    std::string skill_catalog_hash, verification_policy_hash, calibration_content_hash;
    std::string execution_backend = kTeachingArtifactBackendSimOnly;
};
struct TeachingSensorTransformPin {
    std::string sensor_id, mount_frame = "flange";
    std::array<double, 16> T_mount_sensor{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
};
struct TeachingCalibrationHashInput {
    std::string tcp_id, tcp_frame_id = "base"; uint64_t tcp_revision = 0ULL;
    std::array<double, 3> tcp_xyz_mm{}, tcp_rpy_rad{};
    std::string base_frame_id = "base"; uint64_t base_frame_revision = 1ULL;
    std::array<double, 16> nominal_T_world_base{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    std::string workpiece_frame_id; uint64_t workpiece_frame_revision = 0ULL;
    std::array<double, 16> nominal_T_base_workpiece{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    std::string sensor_calibration_id; uint64_t sensor_calib_revision = 0ULL;
    std::vector<TeachingSensorTransformPin> sensor_transforms;
};
struct TeachingVerificationPolicyExtras {
    std::string verifier_version = kTeachingArtifactVerifierVersionV10;
    const robotcore::safety::ToolPayloadPod* optional_payload = nullptr;
    const robotcore::safety::RatedPayloadEnvelopePod* optional_rated_envelope = nullptr;
};
struct TeachingPreviewHashInput {
    const exec::TeachingPreviewContext* context = nullptr;
    const exec::LoweredTeachingProgram* lowered_program = nullptr;
    const exec::BurstPreflightResult* preflight = nullptr;
    const TeachingEnvelopeReport* envelope = nullptr;
    const TeachingCalibrationHashInput* optional_calibration = nullptr;
    TeachingVerificationPolicyExtras policy_extras{};
    const std::vector<exec::TeachingSimulationTimelineMarker>* optional_markers = nullptr;
    const TeachingExecutionPins* optional_expected_pins = nullptr;
};
struct TeachingPreviewHashResult {
    TeachingExecutionPins pins{}; std::string draft_sha256, trajectory_digest_sha256, preview_hash;
};
TeachingHashStatus CanonicalizeTeachingJsonStrict(std::string_view raw_json, std::string& out_canonical_json, std::string* out_sha256 = nullptr, std::string* out_detail = nullptr) noexcept;
TeachingHashStatus CanonicalizeTeachingStringSet(const std::vector<std::string>& items, std::vector<std::string>& out_sorted_unique, std::string* out_detail = nullptr) noexcept;
TeachingHashStatus ComputeTeachingNativeSkillFlowHash(std::string_view raw_native_skill_flow_json, std::string& out_canonical_json, std::string& out_sha256, std::string* out_detail = nullptr) noexcept;
TeachingHashStatus ComputeTeachingRecipeContentHash(const std::vector<welding::WeldRecipe>& recipes, std::string& out_sha256,
    std::string* out_canonical_json = nullptr, const robotcore::safety::SafetyConfig* optional_safety_cfg = nullptr, std::string* out_detail = nullptr) noexcept;
TeachingHashStatus ComputeTeachingSceneGeometryHash(const TeachingWorldSnapshot& world, const TeachingApprovedAssets& assets, std::string_view workpiece_frame_id,
    const std::array<double, 16>& nominal_T_base_workpiece, std::string& out_sha256, std::string* out_canonical_json = nullptr, std::string* out_detail = nullptr) noexcept;
TeachingHashStatus ComputeTeachingRobotPackageHash(const robotcore::config::RobotPackage& package, const exec::TeachingPreviewCollisionPolicy& collision_policy,
    std::string& out_sha256, std::string* out_canonical_json = nullptr, std::string* out_detail = nullptr) noexcept;
TeachingHashStatus ComputeTeachingCalibrationContentHash(const TeachingCalibrationHashInput& input,
    std::string& out_sha256, std::string* out_canonical_json = nullptr, std::string* out_detail = nullptr) noexcept;
TeachingHashStatus ComputeTeachingVerificationPolicyHash(const exec::TeachingPreviewContext& context, const TeachingVerificationPolicyExtras& extras,
    std::string& out_sha256, std::string* out_canonical_json = nullptr, std::string* out_detail = nullptr) noexcept;
TeachingHashStatus ComputeTeachingDraftSha256(const exec::LoweredTeachingProgram& program, const TeachingWorldSnapshot& world, const TeachingSkillCatalog& catalog,
    const TeachingApprovedAssets& assets, std::string& out_sha256, std::string* out_canonical_json = nullptr, std::string* out_detail = nullptr) noexcept;
TeachingHashStatus ComputeTeachingTrajectoryDigest(const std::vector<exec::BurstTrajectorySamplePod>& samples,
    const std::vector<exec::TeachingSimulationTimelineMarker>* optional_markers, std::string& out_sha256, std::string* out_detail = nullptr) noexcept;
TeachingHashStatus BuildTeachingExecutionPins(const exec::TeachingPreviewContext& context, const std::vector<std::string>& resolved_recipe_ids,
    TeachingExecutionPins& out_pins, const TeachingCalibrationHashInput* optional_calibration = nullptr,
    const TeachingVerificationPolicyExtras& policy_extras = {}, std::string* out_detail = nullptr) noexcept;
TeachingHashStatus ComputeTeachingPreviewHash(const TeachingPreviewHashInput& input, TeachingPreviewHashResult& out_result,
    std::string* out_canonical_preimage_json = nullptr, std::string* out_detail = nullptr) noexcept;
TeachingHashStatus VerifyTeachingExecutionPinsMatch(const TeachingExecutionPins& expected, const TeachingExecutionPins& actual, std::string* out_mismatch_field = nullptr) noexcept;
}  // namespace robotcontroller::planning

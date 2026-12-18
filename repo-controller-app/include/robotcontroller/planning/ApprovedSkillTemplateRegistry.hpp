// Non-RT Human Gate: ApprovedSkillTemplateRegistry (v1.0/v1.1) & 64-Corner Verifier (ADR-010, B22-U2, SH07, SH08).
#pragma once
#include "robotcontroller/exec/BurstFrontendCompilers.hpp"
#include "robotcontroller/exec/BurstPreflightPipeline.hpp"
#include "robotcontroller/jobs/MotionSimRunner.hpp"
#include "robotcontroller/planning/TeachingArtifactHasher.hpp"
#include <array>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>
namespace robotcontroller::exec { struct TeachingPreviewContext; }
namespace robotcontroller::planning {
inline constexpr const char* kSkillTemplateSchemaV10 = "skill-template/1.0"; inline constexpr const char* kSkillTemplateSchemaV11 = "skill-template/1.1";
enum class TemplateStorageNamespace : uint8_t { LEGACY_AUTONOMY_V10 = 0, TEACHING_SIM_V11 = 1 };
enum class SkillTemplateStatus : uint8_t { DRAFT_PROPOSAL = 0, VERIFIED_OFFLINE = 1, APPROVED_FROZEN = 2, INVALIDATED_DRIFT = 3 };
enum class TemplateGateStatus : uint8_t {
    OK = 0, INVALID_ARGUMENT = 1, COMPILE_FAILED = 2, PAYLOAD_UNVERIFIED = 3, ENVELOPE_VERIFICATION_FAILED = 4,
    HUMAN_APPROVAL_REQUIRED = 5, MODE_FORBIDDEN = 6, TEMPLATE_CONTEXT_DRIFT = 7, NOT_FOUND = 8, IO_ERROR = 9, CORRUPT_TEMPLATE = 10
};
const char* ToString(TemplateStorageNamespace ns) noexcept; const char* ToString(SkillTemplateStatus s) noexcept; const char* ToString(TemplateGateStatus s) noexcept;
struct AllowedPoseEnvelope { double dx_max_mm = 15.0, dy_max_mm = 15.0, dz_max_mm = 8.0, droll_max_deg = 3.0, dpitch_max_deg = 3.0, dyaw_max_deg = 5.0; };
struct AutonomyLimits {
    double max_online_trim_ratio = 0.20, min_confidence = 0.88, min_inlier_ratio = 0.75, max_icp_rms_mm = 0.60;
    uint32_t max_scene_age_ms = 1500, max_perception_retries = 2, max_loop_iterations = 100, max_autonomous_rework_passes = 1, wait_timeout_ms = 5000;
};
struct SkillTemplateContextPin {
    std::string robot_model_id, tcp_id, workpiece_frame_id, sensor_calibration_id, payload_id;
    uint64_t tcp_revision = 0, workpiece_frame_revision = 0, sensor_calib_revision = 0, workspace_zones_revision = 0, payload_revision = 0;
    bool payload_verified = false; std::string active_perception_model_sha256;
    std::optional<TeachingExecutionPins> teaching_pins{};
};
struct SkillTemplateManifest {
    std::string schema_version = kSkillTemplateSchemaV10, template_id, skill_flow_json, skill_flow_canonical_sha256;
    std::string robot_model_id, tcp_id, workpiece_frame_id, sensor_calibration_id, payload_id;
    uint64_t tcp_revision = 0, workpiece_frame_revision = 0, sensor_calib_revision = 0, workspace_zones_revision = 0, payload_revision = 0;
    std::vector<std::string> approved_perception_model_hashes;
    AllowedPoseEnvelope allowed_pose_envelope{}; AutonomyLimits autonomy_limits{}; std::string template_sha256;
    std::optional<TeachingExecutionPins> teaching_pins{};
};
struct SkillTemplateRecord {
    SkillTemplateStatus status = SkillTemplateStatus::DRAFT_PROPOSAL; SkillTemplateManifest manifest{};
    uint64_t saved_revision = 0; int64_t approved_ts_ms = 0;
};
struct EnvelopeVerificationContext {
    const robotcore::config::RobotPackage& pkg; jobs::ToolFrameSnapshot active_tool{}; std::array<double, 11> start_q11{};
    std::array<double, 16> nominal_T_base_workpiece{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    bool payload_verified = false; double payload_velocity_scale = 1.0, payload_accel_jerk_scale = 1.0;
    const std::vector<SubmitIoRule>* submit_rules = nullptr; const ValidatedSceneView* optional_scene = nullptr;
    uint64_t now_ns = 0ULL; CollisionCheckConfig col_cfg{}; const robotcore::safety::WorkspaceZoneSetPod* optional_zones = nullptr;
    bool is_t1_mode = true; exec::SceneRequirement scene_requirement = exec::SceneRequirement::LEGACY_OPTIONAL;
    TeachingWorldHandle verified_world{}; TeachingWorldRuntimeCheck world_check{};
};
struct EnvelopeVerificationReport {
    TemplateGateStatus status = TemplateGateStatus::INVALID_ARGUMENT; bool nominal_checked = false, all_clear = false;
    uint32_t corners_checked = 0; int32_t failed_corner_index = -1;
    exec::BurstPreflightStage failed_stage = exec::BurstPreflightStage::NONE; std::string diagnostic_code, detail;
};
struct TeachingEnvelopeReport {
    EnvelopeVerificationReport base{}; exec::SourceSpanPod offending_span{};
    bool has_min_clearance = false, has_max_tcp_speed = false; double min_clearance_mm = 0.0, max_tcp_speed_mm_s = 0.0;
    std::size_t nominal_bursts = 0u, nominal_samples = 0u; std::vector<std::string> verified_recipe_ids;
};
bool IsValidSha256Hex64(const std::string& hex) noexcept;
bool CanonicalizeSkillFlowJson(const std::string& raw_json, std::string& out_canonical, std::string& out_sha256);
bool ValidateEnvelopeAndLimits(const AllowedPoseEnvelope& env, const AutonomyLimits& lim) noexcept;
bool BuildCanonicalSkillTemplateJson(const SkillTemplateManifest& manifest, std::string& out_canonical_json);
std::string ComputeSkillTemplateSha256(const SkillTemplateManifest& manifest);
bool SerializeTeachingManifestV11RecordJson(const SkillTemplateRecord& rec, std::string& out_json, std::string* out_detail = nullptr) noexcept;
TemplateGateStatus ParseTeachingManifestV11RecordJson(std::string_view raw_json, std::string_view expected_template_id, SkillTemplateRecord& out_record, std::string* out_detail = nullptr) noexcept;
bool CanExecuteTemplateInMode(const SkillTemplateRecord& rec, jobs::OperationMode mode) noexcept;
bool ApplyWorkpiecePoseShiftToIr(const exec::BurstProgramIr& nominal_ir, const robotcore::config::RobotPackage& pkg, const jobs::ToolFrameSnapshot& tool, const std::array<double, 16>& T_base_wp_nom, const std::array<double, 16>& T_base_wp_target, exec::BurstProgramIr& out_ir);
bool BuildShiftedTeachingCornerWorld(const TeachingWorldSnapshot& nominal_world, std::string_view workpiece_frame_id, const std::array<double, 16>& nominal_T_base_workpiece, const std::array<double, 16>& corner_T_base_workpiece, const TeachingWorldValidationPolicy& policy, TeachingWorldHandle& out_corner_world, std::string* out_detail = nullptr) noexcept;
TemplateGateStatus VerifyTemplateEnvelopeOffline(const EnvelopeVerificationContext& ctx, const SkillTemplateManifest& manifest, EnvelopeVerificationReport& out_report);
TemplateGateStatus VerifyTeachingEnvelopeOffline(const std::shared_ptr<const exec::TeachingPreviewContext>& ctx, const exec::BurstProgramIr& nominal_ir, const std::vector<exec::SemanticSourceMapEntry>* optional_source_map, TeachingEnvelopeReport& out_report, exec::BurstPreflightResult* out_preflight = nullptr) noexcept;
class ApprovedSkillTemplateRegistry {
public:
    explicit ApprovedSkillTemplateRegistry(std::filesystem::path templates_dir = {}, TemplateStorageNamespace ns = TemplateStorageNamespace::LEGACY_AUTONOMY_V10);
    void ConfigurePath(std::filesystem::path templates_dir); void ConfigurePath(std::filesystem::path templates_dir, TemplateStorageNamespace ns);
    TemplateStorageNamespace StorageNamespace() const noexcept { return ns_; }
    std::filesystem::path ResolveStoragePath(const std::string& template_id) const;
    TemplateGateStatus RegisterDraft(const SkillTemplateManifest& draft_manifest, SkillTemplateRecord& out_record);
    TemplateGateStatus VerifyAndFreezeTemplate(const std::string& template_id, const EnvelopeVerificationContext& vctx, bool preview_3d_confirmed, bool operator_freeze_confirmed, int64_t ts_ms, SkillTemplateRecord& out_record, EnvelopeVerificationReport& out_report);
    TemplateGateStatus LoadFromDisk(const std::string& template_id, SkillTemplateRecord& out_record);
    TemplateGateStatus GetTemplate(const std::string& template_id, SkillTemplateRecord& out_record) const;
    std::vector<SkillTemplateRecord> ListTemplates() const;
    static TemplateGateStatus VerifyRuntimeContext(const SkillTemplateRecord& rec, const SkillTemplateContextPin& live_ctx, std::string* out_drift_detail = nullptr);
    static TemplateGateStatus VerifyTeachingRuntimeContext(const SkillTemplateRecord& rec, const SkillTemplateContextPin& live_ctx, std::string* out_drift_detail = nullptr);
private:
    TemplateGateStatus SaveAtomic(const SkillTemplateRecord& rec);
    std::filesystem::path templates_dir_; std::vector<SkillTemplateRecord> records_; uint64_t io_nonce_ = 1; TemplateStorageNamespace ns_ = TemplateStorageNamespace::LEGACY_AUTONOMY_V10;
};
}  // namespace robotcontroller::planning

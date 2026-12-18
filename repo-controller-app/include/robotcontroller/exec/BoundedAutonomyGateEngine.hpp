// Non-RT Run-Time 8-Gate Bounded Autonomy Engine (G1..G8) integrated with HybridBurstOrchestrator
// & 1 kHz SafetyShield (zero bypass; ADR-004, ADR-010, B22-U3).
#pragma once
#include "robotcontroller/dataplane/SessionEventLogger.hpp"
#include "robotcontroller/exec/HybridBurstOrchestrator.hpp"
#include "robotcontroller/planning/ApprovedSkillTemplateRegistry.hpp"
#include "robotcontroller/planning/CellLogbookSubmitAndDrive.hpp"
#include <array>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <string>
#include <vector>

namespace robotcontroller::exec {
enum class GateCheckVerdict : uint8_t { NOT_EVALUATED = 0, PASS = 1, FAIL = 2 };
enum class BeadQaVerdict : uint8_t { PASS_QUALITY = 0, REWORK_ELIGIBLE = 1, REJECT_DEFECT = 2, INSPECTION_ERROR = 3 };
enum class AutonomyCycleStatus : uint8_t {
    OK = 0, MODE_FORBIDDEN = 1, TEMPLATE_CONTEXT_DRIFT = 2, POSE_OUTSIDE_APPROVED_ENVELOPE = 3,
    PERCEPTION_QUALITY_OR_TIMEOUT = 4, TRIM_OR_OFFSET_EXCEEDED = 5, LIVE_PREFLIGHT_BLOCKED = 6,
    BEAD_REJECT_LATCHED_T1_REQUIRED = 7, REWORK_BUDGET_EXHAUSTED_T1_REQUIRED = 8,
    EXECUTION_BUDGET_EXCEEDED = 9, SAFETY_SHIELD_VETO = 10, HUMAN_APPROVAL_REQUIRED = 11, INVALID_ARGUMENT = 12, LOG_ERROR = 13
};
const char* ToString(GateCheckVerdict v) noexcept;
const char* ToString(BeadQaVerdict v) noexcept;
const char* ToString(AutonomyCycleStatus s) noexcept;

struct PoseDelta6D { double dx_mm = 0, dy_mm = 0, dz_mm = 0, droll_deg = 0, dpitch_deg = 0, dyaw_deg = 0; };
struct PerceptionObservation {
    bool ok = false; std::array<double, 16> measured_T_base_workpiece{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    double confidence = 0.0, inlier_ratio = 0.0, icp_rms_mm = 999.0, ipc_latency_ms = 999.0;
    uint64_t scene_age_ms = 999999ULL; std::string model_sha256, detail;
};
struct OnlineTrimAndOffsetRequest {
    double wire_feed_trim = 0.0, voltage_trim = 0.0, travel_speed_trim = 0.0;
    std::array<double, 3> seam_offset_xyz_mm{0.0, 0.0, 0.0}; std::array<double, 11> joint_correction_delta{};
};
struct BeadInspectionResult {
    BeadQaVerdict verdict = BeadQaVerdict::PASS_QUALITY;
    double max_undercut_mm = 0.0, min_throat_mm = 3.0; std::string iso5817_level = "B", detail;
};
using LogbookSaveFn = std::function<bool(const planning::StructuredLogbookEngine&)>;
struct AutonomyExecutionContext {
    jobs::MotionSimRunner& runner; HybridBurstOrchestrator& orchestrator; const planning::SkillTemplateRecord& template_record;
    planning::SkillTemplateContextPin live_pin{}; jobs::ToolFrameSnapshot active_tool{};
    std::array<double, 16> nominal_T_base_workpiece{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    double payload_velocity_scale = 1.0, payload_accel_jerk_scale = 1.0;
    const std::vector<planning::SubmitIoRule>* submit_rules = nullptr; const planning::ValidatedSceneView* optional_scene = nullptr;
    uint64_t scene_now_ns = 0ULL; planning::CollisionCheckConfig col_cfg{}; const robotcore::safety::WorkspaceZoneSetPod* optional_zones = nullptr;
    OnlineTrimAndOffsetRequest trim_req{}; planning::StructuredLogbookEngine* logbook = nullptr;
    dataplane::SessionEventLogger* event_logger = nullptr; std::filesystem::path optional_d9_path{};
    std::string correlation_id; int64_t now_epoch_ms = 0; uint64_t max_cycle_ticks = 25000ULL;
    std::function<PerceptionObservation(uint32_t attempt_idx)> perception_cb;
    std::function<BeadInspectionResult(uint32_t pass_idx)> bead_qa_cb;
    std::function<bool(const std::string&, welding::WeldRecipe&)> recipe_resolver;
    LogbookSaveFn save_logbook_cb;
};
struct AutonomyCycleReport {
    AutonomyCycleStatus status = AutonomyCycleStatus::INVALID_ARGUMENT; std::array<GateCheckVerdict, 8> gates{};
    PoseDelta6D measured_pose_delta{}; double applied_wire_feed_trim = 0.0, applied_voltage_trim = 0.0, applied_travel_speed_trim = 0.0;
    bool trim_clamped = false, motion_started = false, arc_cut_safe = false, bead_reject_latched = false;
    uint32_t perception_attempts = 0, rework_passes_used = 0; uint16_t shield_violation_code = 0;
    uint64_t audit_ts_ns = 0; double logbook_audit_us = 0.0, audit_write_us = 0.0;
    std::string template_id, template_sha256, intervention_code, detail;
};

bool ComputeRelativePoseDeltaSe3(const std::array<double, 16>& T_nom, const std::array<double, 16>& T_meas,
                                 PoseDelta6D& out_delta, double* out_se3_err = nullptr) noexcept;
bool IsPoseDeltaWithinEnvelope(const PoseDelta6D& delta, const planning::AllowedPoseEnvelope& env) noexcept;
bool EvaluateGateG3Observation(const PerceptionObservation& obs, const planning::AutonomyLimits& lim,
                               std::string* out_reason = nullptr) noexcept;
bool EvaluateGateG4TrimAndOffset(const OnlineTrimAndOffsetRequest& req, const planning::AutonomyLimits& lim,
                                 uint16_t prismatic_mask11, int num_joints, double& out_wf_trim, double& out_v_trim,
                                 double& out_trv_trim, bool& out_trim_clamped, std::string* out_reason = nullptr) noexcept;

class BoundedAutonomyGateEngine {
public:
    AutonomyCycleStatus ExecuteApprovedCycle(const AutonomyExecutionContext& ctx, AutonomyCycleReport& out_report);
    AutonomyCycleStatus AcknowledgeBeadRejectInT1(jobs::OperationMode current_mode, bool visual_inspection_confirmed,
                                                  bool operator_reset_confirmed, int64_t ts_ms,
                                                  planning::StructuredLogbookEngine* logbook = nullptr,
                                                  dataplane::SessionEventLogger* event_logger = nullptr,
                                                  const std::string& correlation_id = "",
                                                  LogbookSaveFn save_logbook_cb = {});
    bool IsBeadRejectLatched() const noexcept { return bead_reject_latched_; }
    const std::string& BeadRejectReason() const noexcept { return bead_reject_reason_; }
    uint64_t TotalCyclesExecuted() const noexcept { return total_cycles_; }
    uint64_t AutonomousPassesCompleted() const noexcept { return autonomous_passes_; }
    uint64_t LastD9TimestampNs() const noexcept { return last_d9_ts_ns_; }
private:
    bool bead_reject_latched_ = false; std::string bead_reject_reason_;
    uint64_t total_cycles_ = 0, autonomous_passes_ = 0, last_d9_ts_ns_ = 0;
};
}  // namespace robotcontroller::exec

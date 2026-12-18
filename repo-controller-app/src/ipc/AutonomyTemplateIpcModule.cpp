#include "robotcontroller/ipc/AutonomyTemplateIpcModule.hpp"
#include "robotcontroller/ipc/FlywheelIpcCoordinator.hpp"
#include "robotcontroller/ipc/NabotWeldAndDiagIpcModule.hpp"
#include "robotcontroller/ipc/PositionerRtcpCoordinator.hpp"
#include "robotcontroller/ipc/ScanToWeldCoordinator.hpp"
#include "robotcontroller/ipc/SplineMultipassCellCoordinator.hpp"
#include "robotcontroller/ipc/Wave8CellOpsCoordinator.hpp"
#include "robotcontroller/ipc/WorkcellPoseCalibCoordinator.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <utility>
#include <vector>

namespace robotcontroller::ipc {
namespace {
bool IsActiveJob(jobs::JobState s) noexcept { return s == jobs::JobState::RUNNING || s == jobs::JobState::PAUSING || s == jobs::JobState::PAUSED || s == jobs::JobState::STOPPING; }
bool ReqStr(const nlohmann::json& j, const char* k, std::string& o) { const auto it = j.find(k); return it != j.end() && it->is_string() && (o = it->get<std::string>(), !o.empty()); }
bool OptStr(const nlohmann::json& j, const char* k, const std::string& def, std::string& o) { const auto it = j.find(k); return (it == j.end()) ? (o = def, true) : (it->is_string() && (o = it->get<std::string>(), true)); }
bool ReqBool(const nlohmann::json& j, const char* k, bool& o) noexcept { const auto it = j.find(k); return it != j.end() && it->is_boolean() && (o = it->get<bool>(), true); }
bool OptFin(const nlohmann::json& j, const char* k, double def, double& o) noexcept { const auto it = j.find(k); return (it == j.end()) ? (o = def, true) : (it->is_number() && (o = it->get<double>(), std::isfinite(o))); }
bool OptU64(const nlohmann::json& j, const char* k, uint64_t def, uint64_t& o) noexcept {
    const auto it = j.find(k); if (it == j.end()) { o = def; return true; }
    if (!it->is_number_integer()) return false;
    return it->is_number_unsigned() ? (o = it->get<uint64_t>(), true) : (it->get<int64_t>() >= 0 && (o = static_cast<uint64_t>(it->get<int64_t>()), true));
}
bool ReqStrictPosU64(const nlohmann::json& j, const char* k, uint64_t& o) {
    const auto it = j.find(k);
    if (it == j.end() || it->is_boolean() || !it->is_number_integer()) return false;
    if (it->is_number_unsigned()) { const uint64_t v = it->get<uint64_t>(); return v >= 1ULL && ((o = v), true); }
    const int64_t s = it->get<int64_t>();
    return s >= 1 && ((o = static_cast<uint64_t>(s)), true);
}
bool VerifyTeachingWorldAck(const nlohmann::json& ack, const planning::TeachingWorldSnapshot& w, std::string& out_err) {
    bool ok = false;
    if (!ReqBool(ack, "ok", ok) || !ok) { out_err = "world_ack_not_ok"; return false; }
    std::string wid, sha; uint64_t srev = 0ULL, crev = 0ULL;
    if (!ReqStr(ack, "world_id", wid) || wid != w.world_id) { out_err = "world_ack_world_id_mismatch"; return false; }
    if (!ReqStrictPosU64(ack, "scene_revision", srev) || srev != w.revision) { out_err = "world_ack_scene_revision_mismatch"; return false; }
    if (!ReqStr(ack, "snapshot_sha256", sha) || !planning::IsValidSha256Hex64(sha) || sha != w.snapshot_sha256) { out_err = "world_ack_snapshot_sha256_mismatch"; return false; }
    if (!ReqStrictPosU64(ack, "calibration_revision", crev) || crev != w.calibration_revision) { out_err = "world_ack_calibration_revision_mismatch"; return false; }
    return true;
}
planning::TeachingWorldRuntimeCheck BuildHardenedWorldCheck(const planning::TeachingWorldSnapshot& w, uint64_t now_mono_ns, uint32_t max_age_ms) {
    planning::TeachingWorldRuntimeCheck c{};
    c.require_sim_phase1 = true; c.require_fixture = true; c.require_clamp = true;
    c.now_monotonic_ns = now_mono_ns; c.max_age_ns = static_cast<uint64_t>(max_age_ms) * 1000000ULL;
    c.expected_world_id = w.world_id; c.expected_revision = w.revision; c.expected_calibration_revision = w.calibration_revision;
    c.expected_world_sha256 = w.world_sha256; c.expected_snapshot_sha256 = w.snapshot_sha256; c.expected_scene_geometry_hash = w.scene_geometry_hash;
    return c;
}
struct ScopedWorldPolicyRestore {
    exec::HybridBurstOrchestrator& orch; bool active = false;
    ~ScopedWorldPolicyRestore() noexcept { if (active) orch.ClearVerifiedWorldPolicy(); }
};
template <std::size_t N>
bool OptFinArr(const nlohmann::json& j, const char* k, std::array<double, N>& o) noexcept {
    const auto it = j.find(k); if (it == j.end()) return true;
    if (!it->is_array() || it->size() != N) return false;
    for (std::size_t i = 0; i < N; ++i) { if (!(*it)[i].is_number() || !std::isfinite(o[i] = (*it)[i].get<double>())) return false; }
    return true;
}

nlohmann::json PinToJson(const planning::SkillTemplateContextPin& p) {
    return {{"robot_model_id", p.robot_model_id}, {"tcp_id", p.tcp_id}, {"tcp_revision", p.tcp_revision},
            {"workpiece_frame_id", p.workpiece_frame_id}, {"workpiece_frame_revision", p.workpiece_frame_revision},
            {"sensor_calibration_id", p.sensor_calibration_id}, {"sensor_calib_revision", p.sensor_calib_revision},
            {"workspace_zones_revision", p.workspace_zones_revision}, {"payload_id", p.payload_id},
            {"payload_revision", p.payload_revision}, {"payload_verified", p.payload_verified},
            {"active_perception_model_sha256", p.active_perception_model_sha256}};
}

nlohmann::json RecordToJson(const planning::SkillTemplateRecord& r) {
    const auto& m = r.manifest; const auto& e = m.allowed_pose_envelope; const auto& l = m.autonomy_limits;
    return {{"schema", m.schema_version}, {"template_id", m.template_id}, {"status", planning::ToString(r.status)},
            {"saved_revision", r.saved_revision}, {"approved_ts_ms", r.approved_ts_ms},
            {"template_sha256", m.template_sha256}, {"skill_flow_canonical_sha256", m.skill_flow_canonical_sha256},
            {"robot_model_id", m.robot_model_id}, {"tcp_id", m.tcp_id}, {"tcp_revision", m.tcp_revision},
            {"workpiece_frame_id", m.workpiece_frame_id}, {"workpiece_frame_revision", m.workpiece_frame_revision},
            {"sensor_calibration_id", m.sensor_calibration_id}, {"sensor_calib_revision", m.sensor_calib_revision},
            {"workspace_zones_revision", m.workspace_zones_revision}, {"payload_id", m.payload_id}, {"payload_revision", m.payload_revision},
            {"approved_perception_model_hashes", m.approved_perception_model_hashes},
            {"allowed_pose_envelope", {{"dx_max_mm", e.dx_max_mm}, {"dy_max_mm", e.dy_max_mm}, {"dz_max_mm", e.dz_max_mm},
                {"droll_max_deg", e.droll_max_deg}, {"dpitch_max_deg", e.dpitch_max_deg}, {"dyaw_max_deg", e.dyaw_max_deg}}},
            {"autonomy_limits", {{"max_online_trim_ratio", l.max_online_trim_ratio}, {"max_scene_age_ms", l.max_scene_age_ms},
                {"min_confidence", l.min_confidence}, {"min_inlier_ratio", l.min_inlier_ratio}, {"max_icp_rms_mm", l.max_icp_rms_mm},
                {"max_perception_retries", l.max_perception_retries}, {"max_loop_iterations", l.max_loop_iterations},
                {"max_autonomous_rework_passes", l.max_autonomous_rework_passes}, {"wait_timeout_ms", l.wait_timeout_ms}}}};
}

nlohmann::json ReportToJson(const exec::AutonomyCycleReport& rep) {
    return {{"status", exec::ToString(rep.status)}, {"template_id", rep.template_id}, {"template_sha256", rep.template_sha256},
            {"intervention_code", rep.intervention_code}, {"detail", rep.detail},
            {"gates", {exec::ToString(rep.gates[0]), exec::ToString(rep.gates[1]), exec::ToString(rep.gates[2]), exec::ToString(rep.gates[3]),
                       exec::ToString(rep.gates[4]), exec::ToString(rep.gates[5]), exec::ToString(rep.gates[6]), exec::ToString(rep.gates[7])}},
            {"measured_pose_delta", {{"dx_mm", rep.measured_pose_delta.dx_mm}, {"dy_mm", rep.measured_pose_delta.dy_mm}, {"dz_mm", rep.measured_pose_delta.dz_mm},
                                     {"droll_deg", rep.measured_pose_delta.droll_deg}, {"dpitch_deg", rep.measured_pose_delta.dpitch_deg}, {"dyaw_deg", rep.measured_pose_delta.dyaw_deg}}},
            {"applied_wire_feed_trim", rep.applied_wire_feed_trim}, {"applied_voltage_trim", rep.applied_voltage_trim},
            {"applied_travel_speed_trim", rep.applied_travel_speed_trim}, {"trim_clamped", rep.trim_clamped},
            {"motion_started", rep.motion_started}, {"arc_cut_safe", rep.arc_cut_safe}, {"bead_reject_latched", rep.bead_reject_latched},
            {"perception_attempts", rep.perception_attempts}, {"rework_passes_used", rep.rework_passes_used},
            {"shield_violation_code", rep.shield_violation_code}, {"audit_ts_ns", rep.audit_ts_ns}, {"logbook_audit_us", rep.logbook_audit_us}};
}

IpcErrorCode MapGateErr(planning::TemplateGateStatus s) noexcept {
    switch (s) {
        case planning::TemplateGateStatus::INVALID_ARGUMENT: case planning::TemplateGateStatus::HUMAN_APPROVAL_REQUIRED: return IpcErrorCode::INVALID_PAYLOAD;
        case planning::TemplateGateStatus::MODE_FORBIDDEN: return IpcErrorCode::MODE_FORBIDDEN;
        case planning::TemplateGateStatus::NOT_FOUND: return IpcErrorCode::NOT_READY;
        case planning::TemplateGateStatus::IO_ERROR: return IpcErrorCode::IO_ERROR;
        default: return IpcErrorCode::PREFLIGHT_FAILED;
    }
}
IpcErrorCode MapCycleErr(exec::AutonomyCycleStatus s) noexcept {
    switch (s) {
        case exec::AutonomyCycleStatus::MODE_FORBIDDEN: return IpcErrorCode::MODE_FORBIDDEN;
        case exec::AutonomyCycleStatus::SAFETY_SHIELD_VETO: return IpcErrorCode::FAULT_LATCHED;
        case exec::AutonomyCycleStatus::INVALID_ARGUMENT: case exec::AutonomyCycleStatus::HUMAN_APPROVAL_REQUIRED: return IpcErrorCode::INVALID_PAYLOAD;
        case exec::AutonomyCycleStatus::PERCEPTION_QUALITY_OR_TIMEOUT: return IpcErrorCode::IO_ERROR;
        case exec::AutonomyCycleStatus::LOG_ERROR: return IpcErrorCode::LOG_ERROR;
        default: return IpcErrorCode::PREFLIGHT_FAILED;
    }
}
bool IsValidBeadPreset(const std::string& s) noexcept { return s == "iso5817_pass" || s == "underfill_rework" || s == "undercut_reject" || s == "cold_lap_reject"; }
bool HasWeldInCompiledIr(const std::string& sf_json) noexcept try {
    exec::BurstProgramIr ir{};
    if (exec::CompileSkillFlowToBurstIr(sf_json, ir) != exec::CompileStatus::OK) return true;
    auto scan = [](const std::vector<exec::IrBlock>& blks) noexcept {
        for (const auto& b : blks) {
            if (b.kind == exec::IrBlockKind::WELD_BARRIER && b.weld.op == exec::WeldBarrierOpKind::ARC_START) return true;
            if (b.kind == exec::IrBlockKind::MOTION_BURST) for (const auto& s : b.motion_segments) if (s.kind == exec::MotionPrimitiveKind::ARC_SWITCH) return true;
        }
        return false;
    };
    if (scan(ir.blocks)) return true;
    for (const auto& sub : ir.isr_subroutines) if (scan(sub.blocks)) return true;
    return false;
} catch (...) { return true; }
bool MatchesLivePinForFreeze(const planning::SkillTemplateManifest& m, const planning::SkillTemplateContextPin& pin, bool require_model) noexcept {
    if (!pin.payload_verified || m.robot_model_id != pin.robot_model_id || m.tcp_id != pin.tcp_id || m.tcp_revision != pin.tcp_revision ||
        m.workpiece_frame_id != pin.workpiece_frame_id || m.workpiece_frame_revision != pin.workpiece_frame_revision ||
        m.sensor_calibration_id != pin.sensor_calibration_id || m.sensor_calib_revision != pin.sensor_calib_revision ||
        m.workspace_zones_revision != pin.workspace_zones_revision || m.payload_id != pin.payload_id || m.payload_revision != pin.payload_revision)
        return false;
    if (!require_model) return true;
    return planning::IsValidSha256Hex64(pin.active_perception_model_sha256) &&
           std::find(m.approved_perception_model_hashes.begin(), m.approved_perception_model_hashes.end(),
                     pin.active_perception_model_sha256) != m.approved_perception_model_hashes.end();
}
}  // namespace

AutonomyTemplateIpcModule::AutonomyTemplateIpcModule(CellSharedContext& ctx) : ctx_(ctx) {}

void AutonomyTemplateIpcModule::SyncTemplatesPath(const std::string& active_model_id) noexcept try {
    if (active_model_id.empty() || active_model_id == synced_model_id_) return;
    const auto base = ctx_.workspace.jobs_dir.empty() ? ctx_.ToolsRoot().parent_path() : ctx_.workspace.jobs_dir;
    if (!base.empty()) reg_.ConfigurePath(base / "skill_templates" / active_model_id);
    synced_model_id_ = active_model_id;
} catch (...) {}

planning::SkillTemplateContextPin AutonomyTemplateIpcModule::BuildLiveContextPin(
    const std::string& active_model_id, const std::string& wp_frame_id, const std::string& cid, int64_t ts_ms) {
    ctx_.SyncOrchestratorContext(active_model_id);
    const auto tst = ctx_.tool_reg.LoadToolsFromDisk();
    const auto fst = ctx_.frame_reg.LoadFromDisk();
    const bool tool_ok = (tst == planning::CatalogStatus::OK) || (ctx_.tool_reg.ToolsDir().empty() && tst == planning::CatalogStatus::INVALID_ARGUMENT);
    const bool frame_ok = (fst == planning::CalibrationStatus::OK) || (fst == planning::CalibrationStatus::INVALID_ARGUMENT);
    if (ctx_.Workcell6D() != nullptr) ctx_.Workcell6D()->SyncSensorCalibrationState(active_model_id);
    planning::SkillTemplateContextPin pin{};
    pin.robot_model_id = active_model_id;
    const auto tool = ctx_.jobs.ActiveToolSnapshot();
    pin.tcp_id = tool.tcp_id.empty() ? "default_tcp" : tool.tcp_id;
    pin.tcp_revision = tool_ok ? (ctx_.tool_reg.Revision() + 1ULL) : 0ULL;
    pin.workpiece_frame_id = wp_frame_id;
    pin.workpiece_frame_revision = frame_ok ? (ctx_.frame_reg.Revision() + 1ULL) : 0ULL;
    pin.sensor_calibration_id = ctx_.Workcell6D() ? ctx_.Workcell6D()->SensorCalibId() : "seam_laser_01";
    pin.sensor_calib_revision = ctx_.Workcell6D() ? (ctx_.Workcell6D()->SensorCalibCorrupt() ? 0ULL : ctx_.Workcell6D()->SensorCalibRevision()) : 1ULL;
    pin.workspace_zones_revision = ctx_.Positioner() ? (ctx_.Positioner()->ZoneCorrupt() ? 0ULL : (ctx_.Positioner()->ZoneReg().Revision() + 1ULL)) : 1ULL;
    pin.payload_id = ctx_.Wave7() ? ctx_.Wave7()->PayloadId() : "default_payload";
    pin.payload_revision = ctx_.Wave7() ? (ctx_.Wave7()->PayloadCorrupt() ? 0ULL : ctx_.Wave7()->PayloadRevision()) : 1ULL;
    pin.payload_verified = ctx_.Wave7() ? ctx_.Wave7()->PayloadVerified() : false;
    if (ctx_.Flywheel() != nullptr) {
        const bool synced = ctx_.perception_ep.empty() || ctx_.Flywheel()->EnsureRegistrySynced(cid + "-reg", ts_ms);
        if (synced) pin.active_perception_model_sha256 = ctx_.Flywheel()->ActiveModelSha256();
    }
    return pin;
}

bool AutonomyTemplateIpcModule::ResolveWorkpieceFrame(const std::string& wp_frame_id, std::array<double, 16>& out_T) const {
    planning::CalibratedFrameEntry fe{};
    if (ctx_.frame_reg.FindFrame(wp_frame_id, fe) != planning::CalibrationStatus::OK) return false;
    out_T = fe.transform_parent_to_frame;
    return true;
}

void AutonomyTemplateIpcModule::SyncD1AuditTimestamp(uint64_t) noexcept {}

void AutonomyTemplateIpcModule::OnPostCommandAccepted(const std::string& req_type) noexcept {
    if (req_type == "SELECT_ROBOT_MODEL") synced_model_id_.clear();
}

bool AutonomyTemplateIpcModule::TryInterceptCommand(const IpcEnvelope& req, const std::string& active_model_id,
                                                    int64_t ts_ms, IpcEnvelope& out_resp, IpcErrorCode& out_err) {
    try {
        const auto& t = req.type;
        if (t != "REGISTER_SKILL_TEMPLATE" && t != "VERIFY_SKILL_TEMPLATE_ENVELOPE" && t != "FREEZE_SKILL_TEMPLATE" &&
            t != "GET_SKILL_TEMPLATE_STATE" && t != "RUN_APPROVED_SKILL_AUTONOMOUS" && t != "ACK_AUTONOMY_BEAD_REJECT")
            return false;

        const auto& p = req.payload; const auto& cid = req.correlation_id;
        auto fail = [&](IpcErrorCode c, const std::string& d, nlohmann::json extra = nlohmann::json::object()) {
            out_err = c; extra["ok"] = false; extra["error_code"] = ToString(c); extra["detail"] = d;
            out_resp = {"ipc/1.0", "ERROR", cid, ts_ms, std::move(extra)}; return true;
        };
        auto ok_env = [&](const char* rtype, nlohmann::json body) {
            out_err = IpcErrorCode::NONE; body["ok"] = true;
            out_resp = {"ipc/1.0", rtype, cid, ts_ms, std::move(body)}; return true;
        };

        if (!ctx_.runner.IsConfigured() || active_model_id.empty()) return fail(IpcErrorCode::NOT_READY, "unconfigured");
        SyncTemplatesPath(active_model_id);
        if (t == "ACK_AUTONOMY_BEAD_REJECT") {
            if (ctx_.logger == nullptr || !ctx_.logger->IsOpen()) return fail(IpcErrorCode::LOG_ERROR, "session_logger_closed");
            bool vis = false, rst = false;
            if (!ReqBool(p, "visual_inspection_confirmed", vis) || !ReqBool(p, "operator_reset_confirmed", rst)) return fail(IpcErrorCode::INVALID_PAYLOAD, "two_step_ack_flags_required");
            if (ctx_.Wave8() != nullptr && !ctx_.Wave8()->SyncAndCheckLogbookHealthy(active_model_id)) return fail(IpcErrorCode::IO_ERROR, "corrupt_structured_logbook");
            auto* lb = ctx_.Wave8() ? &ctx_.Wave8()->Logbook() : nullptr;
            const auto lbp = ctx_.ToolsRoot() / "logbook" / active_model_id / "logbook_v1.json";
            exec::LogbookSaveFn save_cb;
            if (lb != nullptr) save_cb = [lbp](const planning::StructuredLogbookEngine& staged) { return staged.SaveToDisk(lbp) == planning::LogbookStatus::OK; };
            const auto st = gate_engine_.AcknowledgeBeadRejectInT1(ctx_.runner.Mode(), vis, rst, ts_ms, lb, ctx_.logger, cid, std::move(save_cb));
            if (st != exec::AutonomyCycleStatus::OK) return fail(MapCycleErr(st), exec::ToString(st));
            SyncD1AuditTimestamp(ctx_.logger->NowNs());
            return ok_env("AUTONOMY_BEAD_REJECT_ACKED", {{"bead_reject_latched", gate_engine_.IsBeadRejectLatched()}});
        }

        if (t == "GET_SKILL_TEMPLATE_STATE") {
            std::string tid, wpf;
            if (!OptStr(p, "template_id", "", tid) || !OptStr(p, "workpiece_frame_id", "workpiece", wpf) || wpf.empty())
                return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_query_args");
            nlohmann::json arr = nlohmann::json::array();
            if (!tid.empty()) {
                planning::SkillTemplateRecord rec{};
                if (reg_.GetTemplate(tid, rec) == planning::TemplateGateStatus::OK || reg_.LoadFromDisk(tid, rec) == planning::TemplateGateStatus::OK) { arr.push_back(RecordToJson(rec)); wpf = rec.manifest.workpiece_frame_id; }
            } else { for (const auto& r : reg_.ListTemplates()) arr.push_back(RecordToJson(r)); }
            const auto pin = BuildLiveContextPin(active_model_id, wpf, cid, ts_ms);
            return ok_env("SKILL_TEMPLATE_STATE", {{"templates", std::move(arr)}, {"bead_reject_latched", gate_engine_.IsBeadRejectLatched()}, {"bead_reject_reason", gate_engine_.BeadRejectReason()}, {"total_cycles", gate_engine_.TotalCyclesExecuted()}, {"autonomous_passes", gate_engine_.AutonomousPassesCompleted()}, {"context_pin", PinToJson(pin)}});
        }

        if (t == "REGISTER_SKILL_TEMPLATE") {
            std::string tid, sf_json, wpf;
            if (!ReqStr(p, "template_id", tid) || !ReqStr(p, "skill_flow_json", sf_json) || !ReqStr(p, "workpiece_frame_id", wpf))
                return fail(IpcErrorCode::INVALID_PAYLOAD, "missing_template_id_skill_flow_or_workpiece_frame");
            const auto pin = BuildLiveContextPin(active_model_id, wpf, cid, ts_ms);
            std::array<double, 16> nom_T{};
            if (!ResolveWorkpieceFrame(wpf, nom_T)) return fail(IpcErrorCode::PREFLIGHT_FAILED, "uncalibrated_workpiece_frame");
            planning::SkillTemplateManifest m{};
            m.schema_version = planning::kSkillTemplateSchemaV10; m.template_id = tid; m.skill_flow_json = sf_json;
            m.robot_model_id = pin.robot_model_id; m.tcp_id = pin.tcp_id; m.tcp_revision = pin.tcp_revision;
            m.workpiece_frame_id = wpf; m.workpiece_frame_revision = pin.workpiece_frame_revision;
            m.sensor_calibration_id = pin.sensor_calibration_id; m.sensor_calib_revision = pin.sensor_calib_revision;
            m.workspace_zones_revision = pin.workspace_zones_revision; m.payload_id = pin.payload_id; m.payload_revision = pin.payload_revision;
            if (p.contains("approved_perception_model_hashes")) {
                if (!p["approved_perception_model_hashes"].is_array()) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_model_hashes");
                for (const auto& h : p["approved_perception_model_hashes"]) {
                    if (!h.is_string()) return fail(IpcErrorCode::INVALID_PAYLOAD, "non_string_model_hash");
                    m.approved_perception_model_hashes.push_back(h.get<std::string>());
                }
            } else if (planning::IsValidSha256Hex64(pin.active_perception_model_sha256)) {
                m.approved_perception_model_hashes.push_back(pin.active_perception_model_sha256);
            }
            if (p.contains("allowed_pose_envelope")) {
                if (!p["allowed_pose_envelope"].is_object()) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_allowed_pose_envelope");
                const auto& ej = p["allowed_pose_envelope"];
                if (!OptFin(ej, "dx_max_mm", m.allowed_pose_envelope.dx_max_mm, m.allowed_pose_envelope.dx_max_mm) ||
                    !OptFin(ej, "dy_max_mm", m.allowed_pose_envelope.dy_max_mm, m.allowed_pose_envelope.dy_max_mm) ||
                    !OptFin(ej, "dz_max_mm", m.allowed_pose_envelope.dz_max_mm, m.allowed_pose_envelope.dz_max_mm) ||
                    !OptFin(ej, "droll_max_deg", m.allowed_pose_envelope.droll_max_deg, m.allowed_pose_envelope.droll_max_deg) ||
                    !OptFin(ej, "dpitch_max_deg", m.allowed_pose_envelope.dpitch_max_deg, m.allowed_pose_envelope.dpitch_max_deg) ||
                    !OptFin(ej, "dyaw_max_deg", m.allowed_pose_envelope.dyaw_max_deg, m.allowed_pose_envelope.dyaw_max_deg))
                    return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_allowed_pose_envelope");
            }
            if (p.contains("autonomy_limits")) {
                if (!p["autonomy_limits"].is_object()) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_autonomy_limits");
                const auto& lj = p["autonomy_limits"]; uint64_t age = m.autonomy_limits.max_scene_age_ms, ret = m.autonomy_limits.max_perception_retries,
                    lit = m.autonomy_limits.max_loop_iterations, rwk = m.autonomy_limits.max_autonomous_rework_passes, wt = m.autonomy_limits.wait_timeout_ms;
                if (!OptFin(lj, "max_online_trim_ratio", m.autonomy_limits.max_online_trim_ratio, m.autonomy_limits.max_online_trim_ratio) ||
                    !OptFin(lj, "min_confidence", m.autonomy_limits.min_confidence, m.autonomy_limits.min_confidence) ||
                    !OptFin(lj, "min_inlier_ratio", m.autonomy_limits.min_inlier_ratio, m.autonomy_limits.min_inlier_ratio) ||
                    !OptFin(lj, "max_icp_rms_mm", m.autonomy_limits.max_icp_rms_mm, m.autonomy_limits.max_icp_rms_mm) ||
                    !OptU64(lj, "max_scene_age_ms", age, age) || !OptU64(lj, "max_perception_retries", ret, ret) ||
                    !OptU64(lj, "max_loop_iterations", lit, lit) || !OptU64(lj, "max_autonomous_rework_passes", rwk, rwk) || !OptU64(lj, "wait_timeout_ms", wt, wt))
                    return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_autonomy_limits");
                if (age == 0ULL || age > 10000ULL || ret > 5ULL || lit == 0ULL || lit > 10000ULL || rwk > 1ULL || wt == 0ULL || wt > 60000ULL)
                    return fail(IpcErrorCode::INVALID_PAYLOAD, "autonomy_limits_out_of_range");
                m.autonomy_limits.max_scene_age_ms = static_cast<uint32_t>(age); m.autonomy_limits.max_perception_retries = static_cast<uint32_t>(ret);
                m.autonomy_limits.max_loop_iterations = static_cast<uint32_t>(lit); m.autonomy_limits.max_autonomous_rework_passes = static_cast<uint32_t>(rwk);
                m.autonomy_limits.wait_timeout_ms = static_cast<uint32_t>(wt);
            }
            planning::SkillTemplateRecord rec{};
            const auto st = reg_.RegisterDraft(m, rec);
            if (st != planning::TemplateGateStatus::OK) return fail(MapGateErr(st), planning::ToString(st));
            return ok_env("SKILL_TEMPLATE_REGISTERED", {{"template", RecordToJson(rec)}, {"context_pin", PinToJson(pin)}});
        }

        // Common lookup + readiness checks for VERIFY / FREEZE / RUN
        std::string tid;
        if (!ReqStr(p, "template_id", tid)) return fail(IpcErrorCode::INVALID_PAYLOAD, "missing_template_id");
        if (!ctx_.runner.IsHomed()) return fail(IpcErrorCode::NOT_READY, "robot_not_homed");
        if (ctx_.runner.State() == jobs::RunnerState::IDLE) {
            const auto hw = ctx_.runner.StepCycle();
            SyncFaultLatchToJobs(ctx_.runner, ctx_.jobs);
            if (hw == jobs::MotionStatus::LOG_ERROR) return fail(IpcErrorCode::LOG_ERROR, jobs::ToString(hw));
        }
        const auto io_now = ctx_.runner.ReadIoState();
        const bool runner_fault = ctx_.runner.State() == jobs::RunnerState::FAULT_LATCHED || io_now.estop_active ||
                                  io_now.drive_fault_active || io_now.drive_fault_pin_active || io_now.drive_fault_latched;
        const bool weld_fault = (ctx_.weld != nullptr && ctx_.weld->IsWeldFaultLatched());
        if (weld_fault || (t != "RUN_APPROVED_SKILL_AUTONOMOUS" && runner_fault))
            return fail(IpcErrorCode::FAULT_LATCHED, weld_fault ? "weld_fault_latched" : "FAULT_LATCHED");
        const auto osn = ctx_.Orchestrator().Snapshot();
        const bool orch_busy = ctx_.IsBurstSteppingActive() || osn.state == exec::OrchestratorState::PAUSED || osn.paused_in_seam || osn.postflow_gas_active;
        if ((!runner_fault && ctx_.runner.State() != jobs::RunnerState::IDLE) || IsActiveJob(ctx_.jobs.State()) ||
            (ctx_.Positioner() != nullptr && ctx_.Positioner()->IsRtcpJobActive()) || orch_busy ||
            (ctx_.weld != nullptr && ctx_.weld->ProcessController().State() != welding::WeldState::IDLE))
            return fail(IpcErrorCode::BUSY, "motion_job_or_weld_active");
        planning::SkillTemplateRecord rec{};
        if (reg_.GetTemplate(tid, rec) != planning::TemplateGateStatus::OK && reg_.LoadFromDisk(tid, rec) != planning::TemplateGateStatus::OK)
            return fail(IpcErrorCode::NOT_READY, "skill_template_not_found");
        const auto pin = BuildLiveContextPin(active_model_id, rec.manifest.workpiece_frame_id, cid, ts_ms);
        std::array<double, 16> nom_T{};
        if (!ResolveWorkpieceFrame(rec.manifest.workpiece_frame_id, nom_T)) return fail(IpcErrorCode::PREFLIGHT_FAILED, "uncalibrated_workpiece_frame");
        const bool reg_corrupt = (ctx_.Positioner() && ctx_.Positioner()->ZoneCorrupt()) || (ctx_.Workcell6D() && ctx_.Workcell6D()->SensorCalibCorrupt()) || (ctx_.Wave7() && ctx_.Wave7()->PayloadCorrupt());
        const auto* zones = (ctx_.Positioner() && ctx_.Positioner()->HasActiveZones()) ? &ctx_.Positioner()->ActiveZones() : nullptr;
        const auto* sub_rules = !ctx_.SubmitRules().empty() ? &ctx_.SubmitRules() : nullptr;
        const auto scan_world = (ctx_.Scan() != nullptr) ? ctx_.Scan()->LastVerifiedWorldSnapshot() : planning::TeachingWorldHandle{};
        const auto orch_req = ctx_.Orchestrator().GetSceneRequirement();
        const auto orch_world = ctx_.Orchestrator().VerifiedWorld();
        const bool orch_hardened = (orch_req != exec::SceneRequirement::LEGACY_OPTIONAL || orch_world != nullptr);
        const bool hardened = orch_hardened || (scan_world != nullptr);
        const planning::TeachingWorldHandle active_world = orch_hardened ? orch_world : scan_world;
        const uint64_t mono_now_ns = std::max<uint64_t>(1ULL, ctx_.logger ? ctx_.logger->NowNs() : dataplane::DefaultMonotonicNowNs());
        const auto* opt_scene = hardened
            ? (active_world ? &active_world->collision_view : nullptr)
            : ((ctx_.Scan() != nullptr && ctx_.Scan()->SceneCapturedNs() > 0ULL && ctx_.Scan()->LastScene().valid) ? &ctx_.Scan()->LastScene() : nullptr);
        const uint64_t sc_now_ns = hardened ? (active_world ? active_world->collision_view.ts_ns : 0ULL) : ((opt_scene != nullptr) ? mono_now_ns : 0ULL);
        const double pv = ctx_.Wave7() ? ctx_.Wave7()->PayloadVelocityScale() : 1.0, paj = ctx_.Wave7() ? ctx_.Wave7()->PayloadAccelJerkScale() : 1.0;

        if (t == "VERIFY_SKILL_TEMPLATE_ENVELOPE" || t == "FREEZE_SKILL_TEMPLATE") {
            if (reg_corrupt) return fail(IpcErrorCode::IO_ERROR, "corrupt_zone_sensor_or_payload_registry");
            if (hardened) {
                if ((orch_req != exec::SceneRequirement::LEGACY_OPTIONAL && orch_req != exec::SceneRequirement::REQUIRED_VERIFIED_WORLD) ||
                    (orch_req == exec::SceneRequirement::LEGACY_OPTIONAL && orch_world != nullptr))
                    return fail(IpcErrorCode::PREFLIGHT_FAILED, "INVALID_SCENE_REQUIREMENT");
                const auto wchk = orch_hardened
                    ? ctx_.Orchestrator().EffectiveWorldCheck()
                    : (active_world ? BuildHardenedWorldCheck(*active_world, mono_now_ns, rec.manifest.autonomy_limits.max_scene_age_ms) : planning::TeachingWorldRuntimeCheck{});
                const auto wst = planning::VerifyTeachingWorldHandle(active_world, wchk);
                if (wst != planning::TeachingWorldStatus::OK) return fail(IpcErrorCode::PREFLIGHT_FAILED, planning::ToString(wst));
                if (!planning::VerifyTeachingWorldDigestIntegrity(*active_world))
                    return fail(IpcErrorCode::PREFLIGHT_FAILED, planning::ToString(planning::TeachingWorldStatus::WORLD_GEOMETRY_MISMATCH));
            }
            const planning::EnvelopeVerificationContext vctx{
                ctx_.runner.Package(), ctx_.jobs.ActiveToolSnapshot(), ctx_.runner.CurrentAllJointPositions(), nom_T,
                pin.payload_verified, pv, paj, sub_rules, opt_scene, sc_now_ns, ctx_.Orchestrator().CollisionCheckConfig(), zones};
            planning::EnvelopeVerificationReport vrep{};
            if (t == "VERIFY_SKILL_TEMPLATE_ENVELOPE") {
                if (!MatchesLivePinForFreeze(rec.manifest, pin, false)) return fail(IpcErrorCode::PREFLIGHT_FAILED, "TEMPLATE_CONTEXT_DRIFT");
                const auto vst = planning::VerifyTemplateEnvelopeOffline(vctx, rec.manifest, vrep);
                nlohmann::json vr = {{"nominal_checked", vrep.nominal_checked}, {"all_clear", vrep.all_clear},
                    {"corners_checked", vrep.corners_checked}, {"failed_corner_index", vrep.failed_corner_index},
                    {"diagnostic_code", vrep.diagnostic_code}, {"detail", vrep.detail}};
                if (vst != planning::TemplateGateStatus::OK) return fail(MapGateErr(vst), vrep.diagnostic_code, {{"verification", std::move(vr)}});
                return ok_env("SKILL_TEMPLATE_ENVELOPE_VERIFIED", {{"template_id", tid}, {"verification", std::move(vr)}});
            }
            bool p3d = false, opf = false;
            if (!ReqBool(p, "preview_3d_confirmed", p3d) || !ReqBool(p, "operator_freeze_confirmed", opf))
                return fail(IpcErrorCode::INVALID_PAYLOAD, "two_step_freeze_flags_required");
            if (!MatchesLivePinForFreeze(rec.manifest, pin, !ctx_.perception_ep.empty() || !pin.active_perception_model_sha256.empty()))
                return fail(IpcErrorCode::PREFLIGHT_FAILED, "TEMPLATE_CONTEXT_DRIFT");
            if (ctx_.logger == nullptr || !ctx_.logger->IsOpen()) return fail(IpcErrorCode::LOG_ERROR, "session_logger_closed");
            planning::SkillTemplateRecord frozen{};
            const auto fst = reg_.VerifyAndFreezeTemplate(tid, vctx, p3d, opf, ts_ms, frozen, vrep);
            if (fst != planning::TemplateGateStatus::OK)
                return fail(MapGateErr(fst), vrep.diagnostic_code.empty() ? planning::ToString(fst) : vrep.diagnostic_code,
                            {{"corners_checked", vrep.corners_checked}, {"failed_corner_index", vrep.failed_corner_index}});
            const uint64_t lts = std::max<uint64_t>(1ULL, ctx_.logger->NowNs());
            if (ctx_.logger->LogOperatorEvent({lts, "skill_template_frozen", "", tid, "freeze_template", frozen.manifest.template_sha256, cid, -1, 0.0}) != dataplane::LogStatus::OK)
                return fail(IpcErrorCode::LOG_ERROR, "operator_event_log_failed");
            SyncD1AuditTimestamp(lts);
            return ok_env("SKILL_TEMPLATE_FROZEN", {{"template", RecordToJson(frozen)}, {"corners_checked", vrep.corners_checked}, {"all_clear", vrep.all_clear}});
        }

        // RUN_APPROVED_SKILL_AUTONOMOUS (G1..G8 via BoundedAutonomyGateEngine)
        std::array<double, 3> syn_xyz{0.0, 0.0, 0.0}, syn_rpy{0.0, 0.0, 0.0};
        if (!OptFinArr<3>(p, "synthetic_offset_xyz_mm", syn_xyz) || !OptFinArr<3>(p, "synthetic_offset_rpy_deg", syn_rpy))
            return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_synthetic_offset");
        exec::OnlineTrimAndOffsetRequest trim_req{};
        if (p.contains("trim_request")) {
            if (!p["trim_request"].is_object()) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_trim_request");
            const auto& tj = p["trim_request"];
            if (!OptFin(tj, "wire_feed_trim", 0.0, trim_req.wire_feed_trim) || !OptFin(tj, "voltage_trim", 0.0, trim_req.voltage_trim) ||
                !OptFin(tj, "travel_speed_trim", 0.0, trim_req.travel_speed_trim) ||
                !OptFinArr<3>(tj, "seam_offset_xyz_mm", trim_req.seam_offset_xyz_mm) ||
                !OptFinArr<11>(tj, "joint_correction_delta", trim_req.joint_correction_delta))
                return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_trim_request");
        }
        if (p.contains("bead_qa_verdicts")) return fail(IpcErrorCode::INVALID_PAYLOAD, "bead_qa_verdicts_forbidden_in_production_ipc");
        if (p.contains("bead_qa_preset") && p.contains("bead_qa_presets")) return fail(IpcErrorCode::INVALID_PAYLOAD, "conflicting_bead_qa_preset_fields");
        std::vector<std::string> bead_presets{"iso5817_pass"};
        if (p.contains("bead_qa_preset")) {
            std::string bp;
            if (!OptStr(p, "bead_qa_preset", "iso5817_pass", bp) || !IsValidBeadPreset(bp)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_bead_qa_preset");
            bead_presets = {std::move(bp)};
        } else if (p.contains("bead_qa_presets")) {
            if (!p["bead_qa_presets"].is_array() || p["bead_qa_presets"].empty() || p["bead_qa_presets"].size() > 2u)
                return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_bead_qa_presets");
            bead_presets.clear();
            for (const auto& v : p["bead_qa_presets"]) {
                if (!v.is_string() || !IsValidBeadPreset(v.get<std::string>())) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_bead_qa_preset");
                bead_presets.push_back(v.get<std::string>());
            }
        }
        uint64_t max_ticks = 25000ULL;
        if (!OptU64(p, "max_cycle_ticks", 25000ULL, max_ticks)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_max_cycle_ticks");
        if (ctx_.logger == nullptr || !ctx_.logger->IsOpen()) return fail(IpcErrorCode::LOG_ERROR, "session_logger_closed");
        if (ctx_.HasAnyPendingGate(this)) return fail(IpcErrorCode::PREFLIGHT_FAILED, "proposal_or_defect_pending_operator_review");
        if (ctx_.Wave8() != nullptr && !ctx_.Wave8()->SyncAndCheckLogbookHealthy(active_model_id)) return fail(IpcErrorCode::IO_ERROR, "corrupt_structured_logbook");
        IpcErrorCode ge = IpcErrorCode::NONE; std::string gd;
        if (ctx_.Wave8() != nullptr && !ctx_.Wave8()->PreflightMotionAndJobGate(active_model_id, true, ge, gd)) return fail(ge, gd);
        const auto cur_m = ctx_.runner.Mode();
        if (!runner_fault && !gate_engine_.IsBeadRejectLatched() && rec.status == planning::SkillTemplateStatus::APPROVED_FROZEN &&
            (cur_m == jobs::OperationMode::AUTO || cur_m == jobs::OperationMode::EXT) && pin.payload_verified &&
            ctx_.Wave7() != nullptr && !ctx_.Wave7()->PreflightRtcpJobGate(active_model_id, false, ge, gd)) return fail(ge, gd);
        ScopedWorldPolicyRestore world_restore{ctx_.Orchestrator(), false};
        if (!orch_hardened && scan_world != nullptr) {
            ctx_.Orchestrator().SetVerifiedWorldPolicy(
                exec::SceneRequirement::REQUIRED_VERIFIED_WORLD, scan_world,
                BuildHardenedWorldCheck(*scan_world, mono_now_ns, rec.manifest.autonomy_limits.max_scene_age_ms));
            world_restore.active = true;
        }
        exec::AutonomyExecutionContext ectx{
            ctx_.runner, ctx_.Orchestrator(), rec, {}, {}, {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1},
            1.0, 1.0, nullptr, nullptr, 0ULL, {}, nullptr, {}, nullptr, nullptr, {}, {}, 0, 25000ULL, {}, {}, {}, {}};
        ectx.live_pin = pin; ectx.active_tool = ctx_.jobs.ActiveToolSnapshot(); ectx.nominal_T_base_workpiece = nom_T;
        ectx.payload_velocity_scale = pv; ectx.payload_accel_jerk_scale = paj; ectx.submit_rules = sub_rules;
        ectx.optional_scene = opt_scene; ectx.scene_now_ns = sc_now_ns; ectx.col_cfg = ctx_.Orchestrator().CollisionCheckConfig(); ectx.optional_zones = zones;
        ectx.trim_req = trim_req; ectx.logbook = ctx_.Wave8() ? &ctx_.Wave8()->Logbook() : nullptr;
        if (ectx.logbook != nullptr) { const auto lbp = ctx_.ToolsRoot() / "logbook" / active_model_id / "logbook_v1.json"; ectx.save_logbook_cb = [lbp](const planning::StructuredLogbookEngine& staged) { return staged.SaveToDisk(lbp) == planning::LogbookStatus::OK; }; }
        ectx.event_logger = ctx_.logger;
        ectx.optional_d9_path = ctx_.logger->SessionDir() / "ai_predictions.jsonl";
        ectx.correlation_id = cid; ectx.now_epoch_ms = ts_ms; ectx.max_cycle_ticks = max_ticks;
        ectx.recipe_resolver = [this](const std::string& key, welding::WeldRecipe& out) {
            if (auto* nw = ctx_.NabotWeldMod(); nw != nullptr && nw->ResolveBurstRecipe(key, out)) return true;
            if (ctx_.weld != nullptr && ctx_.weld->ProcessController().IsRecipeConfigured()) {
                const auto& ar = ctx_.weld->ProcessController().ActiveRecipe();
                if (key.empty() || ar.recipe_id == key) { out = ar; return true; }
            }
            return false;
        };
        ectx.perception_cb = [&](uint32_t att) -> exec::PerceptionObservation {
            exec::PerceptionObservation obs{};
            if (ctx_.perception_ep.empty()) { obs.detail = "perception_endpoint_unconfigured"; return obs; }
            const auto t0 = std::chrono::steady_clock::now();
            auto rem = [&]() { return static_cast<int>(ctx_.perception_timeout_ms) - static_cast<int>(std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t0).count()); };
            nlohmann::json w_rep, l_rep;
            if (hardened) {
                if (!active_world) { obs.detail = "WORLD_REQUIRED"; return obs; }
                const nlohmann::json ws_doc = nlohmann::json::parse(active_world->canonical_snapshot_json, nullptr, false);
                if (ws_doc.is_discarded() || !ws_doc.is_object()) { obs.detail = "WORLD_GEOMETRY_MISMATCH"; return obs; }
                const nlohmann::json set_ws_pl = {
                    {"world_id", active_world->world_id}, {"calibration_revision", active_world->calibration_revision},
                    {"freeze_timestamp", true}, {"world_snapshot", ws_doc}};
                if (!ctx_.CallPerceptionIpc("SET_WORLD_SNAPSHOT", cid + "-aw" + std::to_string(att), ts_ms, set_ws_pl, rem(), w_rep) ||
                    !w_rep.is_object() || w_rep.value("type", "") != "WORLD_SNAPSHOT_ACK" ||
                    !w_rep.contains("payload") || !w_rep["payload"].is_object()) { obs.detail = "perception_world_sync_failed"; return obs; }
                std::string ack_err;
                if (!VerifyTeachingWorldAck(w_rep["payload"], *active_world, ack_err)) { obs.detail = std::move(ack_err); return obs; }
            } else {
                std::vector<planning::CalibratedFrameEntry> frames;
                if (ctx_.frame_reg.ListFrames(frames) != planning::CalibrationStatus::OK) { obs.detail = "frame_reg_error"; return obs; }
                nlohmann::json farr = nlohmann::json::array();
                for (const auto& f : frames) farr.push_back({{"frame_id", f.frame_id}, {"parent_id", f.parent_id}, {"transform_parent_to_frame", f.transform_parent_to_frame}});
                const uint64_t cap_ns = std::max<uint64_t>(1ULL, ctx_.logger->NowNs());
                const nlohmann::json world_doc = {{"schema_version", "world-snapshot/0.1"}, {"ts_ns", cap_ns}, {"scene_revision", ++ctx_.job_seq},
                    {"producer", "robotcontroller"}, {"units", {{"length", "mm"}, {"angle", "rad"}}}, {"frames", std::move(farr)}, {"obstacles", nlohmann::json::array()}};
                if (!ctx_.CallPerceptionIpc("SET_WORLD_SNAPSHOT", cid + "-aw" + std::to_string(att), ts_ms, {{"world_snapshot", world_doc}}, rem(), w_rep) ||
                    !w_rep.is_object() || w_rep.value("type", "") != "WORLD_SNAPSHOT_ACK") { obs.detail = "perception_world_sync_failed"; return obs; }
            }
            nlohmann::json l_req = {{"workpiece_frame_id", rec.manifest.workpiece_frame_id}, {"cad_length_mm", 120.0}, {"cad_width_mm", 80.0}, {"cad_height_mm", 60.0},
                {"specular_outlier_ratio", 0.05}, {"noise_sigma_mm", 0.04}, {"synthetic_offset_xyz_mm", syn_xyz}, {"synthetic_offset_rpy_deg", syn_rpy}};
            if (hardened) l_req["preserve_world_ts"] = true;
            if (!ctx_.CallPerceptionIpc("LOCATE_WORKPIECE_6D", cid + "-al" + std::to_string(att), ts_ms, l_req, rem(), l_rep) ||
                !l_rep.is_object() || l_rep.value("type", "") != "WORKPIECE_POSE_PROPOSAL" ||
                !l_rep.contains("payload") || !l_rep["payload"].is_object() || !l_rep["payload"].contains("workpiece_pose_proposal") ||
                !l_rep["payload"]["workpiece_pose_proposal"].is_object()) { obs.detail = "perception_locate_6d_failed"; return obs; }
            const auto& wp = l_rep["payload"]["workpiece_pose_proposal"];
            std::string wrev, wpf_ret; uint64_t prop_ts = 0ULL; double rms_fb = 999.0; (void)OptFin(wp, "rms_residual_mm", 999.0, rms_fb);
            if (!OptFinArr<16>(wp, "T_base_workpiece", obs.measured_T_base_workpiece) || !wp.contains("T_base_workpiece") ||
                !ReqStr(wp, "review_status", wrev) || wrev != "proposal" || !ReqStr(wp, "workpiece_frame_id", wpf_ret) || wpf_ret != rec.manifest.workpiece_frame_id ||
                !wp.contains("ts_ns") || !OptU64(wp, "ts_ns", 0ULL, prop_ts) || prop_ts == 0ULL ||
                !OptFin(wp, "confidence", 0.0, obs.confidence) || !OptFin(wp, "inlier_ratio", 0.0, obs.inlier_ratio) ||
                !OptFin(wp, "icp_rms_mm", rms_fb, obs.icp_rms_mm) || !OptStr(wp, "model_sha256", "", obs.model_sha256)) {
                obs.detail = "malformed_workpiece_pose_metrics"; return obs;
            }
            const double wall_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
            const uint64_t now_ns2 = dataplane::DefaultMonotonicNowNs();
            uint64_t age_ms = static_cast<uint64_t>(std::max(0.0, wall_ms));
            auto fold_ts = [&](uint64_t ts_val) -> bool {
                if (ts_val == 0ULL) return true;
                if (now_ns2 >= ts_val) { age_ms = std::max(age_ms, (now_ns2 - ts_val) / 1000000ULL); return true; }
                return (ts_val - now_ns2) <= 5000000000ULL;
            };
            if (!fold_ts(prop_ts)) { obs.detail = "perception_future_timestamp"; return obs; }
            if (hardened) {
                uint64_t p_rev = 0ULL;
                if (wp.contains("scene_revision") && (!ReqStrictPosU64(wp, "scene_revision", p_rev) || p_rev != active_world->revision)) {
                    obs.detail = "workpiece_pose_revision_mismatch"; return obs;
                }
                if (!l_rep["payload"].contains("world_snapshot") || !l_rep["payload"]["world_snapshot"].is_object()) {
                    obs.detail = "world_snapshot_invalid"; return obs;
                }
                const auto& rws = l_rep["payload"]["world_snapshot"]; uint64_t ws_ts = 0ULL, ws_rev = 0ULL;
                if (!ReqStrictPosU64(rws, "ts_ns", ws_ts) || ws_ts != active_world->snapshot_ts_ns ||
                    (active_world->clock_domain != "SIMULATION" && !fold_ts(ws_ts))) {
                    obs.detail = "world_snapshot_invalid_timestamp"; return obs;
                }
                if (!ReqStrictPosU64(rws, "scene_revision", ws_rev) || ws_rev != active_world->revision) {
                    obs.detail = "world_snapshot_revision_mismatch"; return obs;
                }
            } else if (l_rep["payload"].contains("world_snapshot") && l_rep["payload"]["world_snapshot"].is_object()) {
                uint64_t ws_ts = 0ULL;
                if (l_rep["payload"]["world_snapshot"].contains("ts_ns") && (!OptU64(l_rep["payload"]["world_snapshot"], "ts_ns", 0ULL, ws_ts) || !fold_ts(ws_ts))) {
                    obs.detail = "world_snapshot_invalid_timestamp"; return obs;
                }
            }
            obs.ipc_latency_ms = wall_ms; obs.scene_age_ms = age_ms; obs.ok = true; obs.detail = "OK";
            return obs;
        };
        if (HasWeldInCompiledIr(rec.manifest.skill_flow_json)) {
            ectx.bead_qa_cb = [&](uint32_t pass_idx) -> exec::BeadInspectionResult {
                if (ctx_.perception_ep.empty()) return {exec::BeadQaVerdict::INSPECTION_ERROR, 0.0, 0.0, "D", "perception_endpoint_unconfigured"};
                const std::string& active_preset = bead_presets[std::min<std::size_t>(pass_idx, bead_presets.size() - 1u)];
                const auto tb0 = std::chrono::steady_clock::now();
                nlohmann::json b_rep;
                const nlohmann::json b_req = {{"workpiece_frame_id", rec.manifest.workpiece_frame_id}, {"seam_id", "autonomy_bead_01"},
                    {"bead_preset", active_preset}, {"station_count", 7}, {"seam_length_mm", 120.0}, {"spatter_outlier_ratio", 0.10}, {"noise_sigma_mm", 0.03}};
                if (!ctx_.CallPerceptionIpc("INSPECT_WELD_BEAD", cid + "-qa" + std::to_string(pass_idx), ts_ms, b_req, static_cast<int>(ctx_.perception_timeout_ms), b_rep) ||
                    std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - tb0).count() >= 500.0 ||
                    !b_rep.is_object() || b_rep.value("type", "") != "WELD_BEAD_INSPECTION" ||
                    !b_rep.contains("payload") || !b_rep["payload"].is_object() || !b_rep["payload"].contains("weld_bead_inspection") ||
                    !b_rep["payload"]["weld_bead_inspection"].is_object())
                    return {exec::BeadQaVerdict::INSPECTION_ERROR, 0.0, 0.0, "D", "perception_inspect_weld_bead_failed"};
                const auto& bp = b_rep["payload"]["weld_bead_inspection"];
                std::string qcls, drsn, bsha, brev, bwp; bool rwp = false; double uc = 0.0; uint64_t bts = 0ULL;
                if (!ReqStr(bp, "quality_class", qcls) || !ReqBool(bp, "rework_permitted", rwp) ||
                    !ReqStr(bp, "review_status", brev) || brev != "proposal" || !ReqStr(bp, "workpiece_frame_id", bwp) || bwp != rec.manifest.workpiece_frame_id ||
                    !bp.contains("ts_ns") || !OptU64(bp, "ts_ns", 0ULL, bts) || bts == 0ULL ||
                    !OptStr(bp, "defect_reason", qcls, drsn) || !ReqStr(bp, "model_sha256", bsha) || !OptFin(bp, "max_undercut_mm", 0.0, uc))
                    return {exec::BeadQaVerdict::INSPECTION_ERROR, 0.0, 0.0, "D", "malformed_bead_inspection_payload"};
                const uint64_t now_b = dataplane::DefaultMonotonicNowNs();
                if ((now_b >= bts && (now_b - bts) / 1000000ULL > static_cast<uint64_t>(rec.manifest.autonomy_limits.max_scene_age_ms)) ||
                    (bts > now_b && (bts - now_b) > 5000000000ULL))
                    return {exec::BeadQaVerdict::INSPECTION_ERROR, uc, 0.0, "D", "stale_or_future_bead_inspection_ts"};
                if (!planning::IsValidSha256Hex64(bsha) || std::find(rec.manifest.approved_perception_model_hashes.begin(), rec.manifest.approved_perception_model_hashes.end(), bsha) == rec.manifest.approved_perception_model_hashes.end())
                    return {exec::BeadQaVerdict::INSPECTION_ERROR, uc, 0.0, "D", "bead_qa_unapproved_or_missing_model_sha256"};
                if (qcls == "PASS_QUALITY") return {exec::BeadQaVerdict::PASS_QUALITY, uc, 3.0, "B", drsn};
                if (qcls == "REWORK_CAP_PROPOSAL" && rwp) return {exec::BeadQaVerdict::REWORK_ELIGIBLE, uc, 2.5, "C", drsn};
                if (qcls == "REJECT_DEFECT") return {exec::BeadQaVerdict::REJECT_DEFECT, uc, 0.0, "D", drsn};
                return {exec::BeadQaVerdict::INSPECTION_ERROR, uc, 0.0, "D", "unrecognized_bead_quality_class"};
            };
        }
        struct RestoreResolver { CellSharedContext& c; ~RestoreResolver() noexcept { if (auto* nw = c.NabotWeldMod()) c.Orchestrator().SetRecipeResolver([nw](const std::string& k, welding::WeldRecipe& o) { return nw->ResolveBurstRecipe(k, o); }); } } rres{ctx_};
        exec::AutonomyCycleReport rep{};
        const auto cst = gate_engine_.ExecuteApprovedCycle(ectx, rep);
        SyncD1AuditTimestamp(rep.audit_ts_ns);
        if (cst != exec::AutonomyCycleStatus::OK) return fail(MapCycleErr(cst), rep.intervention_code, {{"autonomy_report", ReportToJson(rep)}});
        return ok_env("APPROVED_SKILL_AUTONOMOUS_RESULT", {{"autonomy_report", ReportToJson(rep)}, {"autonomous_passes", gate_engine_.AutonomousPassesCompleted()}, {"total_cycles", gate_engine_.TotalCyclesExecuted()}});
    } catch (...) {
        out_err = IpcErrorCode::INVALID_PAYLOAD;
        out_resp = {"ipc/1.0", "ERROR", req.correlation_id, ts_ms, {{"ok", false}, {"error_code", "INVALID_PAYLOAD"}, {"detail", "autonomy_template_module_exception"}}};
        return true;
    }
}
}  // namespace robotcontroller::ipc

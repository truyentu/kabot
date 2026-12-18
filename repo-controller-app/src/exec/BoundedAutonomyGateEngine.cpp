#include "robotcontroller/exec/BoundedAutonomyGateEngine.hpp"
#include "robotcontroller/adapters/WeldJobAdapter.hpp"
#include "robotcontroller/planning/NdofCellSupport.hpp"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <thread>
#include <unordered_map>
#include <utility>

namespace robotcontroller::exec {
namespace {
constexpr double kRadToDeg = 180.0 / 3.14159265358979323846, kMaxIpcLatencyMs = 500.0, kMaxAdr004TrimRatio = 0.20;
constexpr double kMaxSeamOffsetMm = 5.0, kMaxRevoluteJointCorrRad = 0.35, kMaxPrismaticJointCorrM = 0.010, kTol = 1.0e-9;

std::array<double, 16> MulSe3(const std::array<double, 16>& a, const std::array<double, 16>& b) noexcept {
    std::array<double, 16> c{};
    for (std::size_t r = 0; r < 4u; ++r) for (std::size_t k = 0; k < 4u; ++k) for (std::size_t j = 0; j < 4u; ++j) c[r * 4u + j] += a[r * 4u + k] * b[k * 4u + j];
    c[12] = c[13] = c[14] = 0.0; c[15] = 1.0; return c;
}
bool AuditIrRuntimeBudgets(const BurstProgramIr& ir, const planning::AutonomyLimits& lim, std::string& out_det) {
    auto chk = [&](const std::vector<IrBlock>& blks) -> bool {
        for (const auto& b : blks) {
            if (b.kind == IrBlockKind::FLOW_BRANCH && b.branch.op == BranchOpKind::WHILE_HEAD && (b.branch.max_loop_iterations == 0u || b.branch.max_loop_iterations > lim.max_loop_iterations)) { out_det = "while_loop_exceeds_max_loop_iterations"; return false; }
            if (b.kind == IrBlockKind::IO_SYNC_BARRIER && b.io_sync.op == IoSyncOpKind::WAIT_FOR_IN && (!std::isfinite(b.io_sync.timeout_sec) || b.io_sync.timeout_sec * 1000.0 > static_cast<double>(lim.wait_timeout_ms) + 1.0e-6)) { out_det = "wait_in_exceeds_wait_timeout_ms"; return false; }
        }
        return true;
    };
    if (!chk(ir.blocks)) return false;
    for (const auto& s : ir.isr_subroutines) if (!chk(s.blocks)) return false;
    return true;
}
bool ApplyBoundedTrimAndJointCorr(BurstProgramIr& ir, const robotcore::config::RobotPackage& pkg, double wf_trim, double v_trim, double trv_trim,
                                  const std::array<double, 11>& jcorr, int nj, const std::function<bool(const std::string&, welding::WeldRecipe&)>& resolver,
                                  std::unordered_map<std::string, welding::WeldRecipe>& out_switches) {
    out_switches.clear();
    auto scale_recipe = [&](const std::string& rid, bool has_inl, welding::WeldRecipe& r) -> bool {
        if (!has_inl && (!resolver || !resolver(rid, r))) return false;
        if (!std::isfinite(r.wire_feed_mm_min) || !std::isfinite(r.voltage_v) || !std::isfinite(r.travel_speed_mm_s)) return false;
        r.wire_feed_mm_min *= (1.0 + wf_trim); r.voltage_v *= (1.0 + v_trim); r.travel_speed_mm_s *= (1.0 + trv_trim);
        if (r.wire_feed_mm_min <= 0.0 || r.voltage_v <= 0.0 || r.travel_speed_mm_s <= 0.0) return false;
        return !pkg.safety.check_process || welding::ValidateWeldRecipe(r, pkg.safety) == welding::WeldStatus::OK;
    };
    auto apply_blks = [&](std::vector<IrBlock>& blks) -> bool {
        for (auto& blk : blks) {
            if (blk.kind == IrBlockKind::WELD_BARRIER && blk.weld.op == WeldBarrierOpKind::ARC_START) {
                if (!scale_recipe(blk.weld.recipe_id, blk.weld.has_inline_recipe, blk.weld.inline_recipe)) return false;
                blk.weld.has_inline_recipe = true;
            }
            if (blk.kind != IrBlockKind::MOTION_BURST) continue;
            for (auto& seg : blk.motion_segments) {
                if (seg.kind == MotionPrimitiveKind::ARC_SWITCH) { welding::WeldRecipe sw{}; if (!scale_recipe(seg.recipe_id, false, sw)) return false; out_switches[seg.recipe_id] = std::move(sw); continue; }
                const bool is_ptp = (seg.kind == MotionPrimitiveKind::PTP || seg.kind == MotionPrimitiveKind::PTP_REL || seg.kind == MotionPrimitiveKind::PTP_SPLINE);
                const bool is_rel = (seg.kind == MotionPrimitiveKind::PTP_REL || seg.kind == MotionPrimitiveKind::LIN_REL);
                if (std::fabs(trv_trim) > 1.0e-12) { if (is_ptp) seg.vel_scale = std::clamp(seg.vel_scale * (1.0 + trv_trim), 0.01, 1.0); else seg.speed_mm_s = std::max(0.5, seg.speed_mm_s * (1.0 + trv_trim)); }
                if (seg.space == TargetSpaceKind::JOINT_RAD && !is_rel) for (int j = 0; j < nj; ++j) seg.target_q_rad[static_cast<std::size_t>(j)] += jcorr[static_cast<std::size_t>(j)];
            }
        }
        return true;
    };
    if (!apply_blks(ir.blocks)) return false;
    for (auto& s : ir.isr_subroutines) if (!apply_blks(s.blocks)) return false;
    return true;
}
void ApplyCartesianSeamOffsetToIr(BurstProgramIr& ir, const std::array<double, 3>& off_mm) noexcept {
    auto shift_blks = [&](std::vector<IrBlock>& blks) {
        for (auto& blk : blks) {
            if (blk.kind != IrBlockKind::MOTION_BURST) continue;
            for (auto& seg : blk.motion_segments) {
                if (seg.kind == MotionPrimitiveKind::ARC_SWITCH || seg.kind == MotionPrimitiveKind::PTP_REL || seg.kind == MotionPrimitiveKind::LIN_REL || seg.space != TargetSpaceKind::CARTESIAN_MM_RPY_RAD) continue;
                for (std::size_t a = 0; a < 3u; ++a) seg.target_xyz_rpy_mm_rad[a] += off_mm[a];
                if (seg.kind == MotionPrimitiveKind::CIRC) for (std::size_t a = 0; a < 3u; ++a) seg.aux_xyz_rpy_mm_rad[a] += off_mm[a];
            }
        }
    };
    shift_blks(ir.blocks); for (auto& s : ir.isr_subroutines) shift_blks(s.blocks);
}
struct RecipeResolverGuard {
    HybridBurstOrchestrator& orch; planning::CollisionCheckConfig prev_col{}; bool active = false, restore_col = false;
    ~RecipeResolverGuard() noexcept { if (active) orch.SetRecipeResolver({}); if (restore_col) orch.SetCollisionCheckConfig(prev_col); }
};
bool HasHwFault(const jobs::IoStateSnapshot& io) noexcept { return io.estop_active || io.drive_fault_active || io.drive_fault_pin_active || io.drive_fault_latched; }
bool IrHasWeld(const BurstProgramIr& ir) noexcept {
    auto scan = [](const std::vector<IrBlock>& blks) noexcept {
        for (const auto& b : blks) {
            if (b.kind == IrBlockKind::WELD_BARRIER && b.weld.op == WeldBarrierOpKind::ARC_START) return true;
            if (b.kind == IrBlockKind::MOTION_BURST) for (const auto& s : b.motion_segments) if (s.kind == MotionPrimitiveKind::ARC_SWITCH) return true;
        }
        return false;
    };
    if (scan(ir.blocks)) return true;
    for (const auto& sub : ir.isr_subroutines) if (scan(sub.blocks)) return true;
    return false;
}
double Round3(double v) noexcept { return std::isfinite(v) ? (std::round(std::clamp(v, -1.0e12, 1.0e12) * 1000.0) / 1000.0) : 0.0; }
std::string TruncAscii(const std::string& s, std::size_t cap) {
    std::string out; out.reserve(std::min(s.size(), cap));
    for (unsigned char c : s) { if (out.size() >= cap) break; if (c >= 0x20u && c <= 0x7Eu) out.push_back((c == '"' || c == '\\') ? '_' : static_cast<char>(c)); }
    return out;
}
}  // namespace
const char* ToString(GateCheckVerdict v) noexcept { static const char* const k[] = {"NOT_EVALUATED", "PASS", "FAIL"}; return static_cast<unsigned>(v) < 3u ? k[static_cast<unsigned>(v)] : "UNKNOWN"; }
const char* ToString(BeadQaVerdict v) noexcept { static const char* const k[] = {"PASS_QUALITY", "REWORK_ELIGIBLE", "REJECT_DEFECT", "INSPECTION_ERROR"}; return static_cast<unsigned>(v) < 4u ? k[static_cast<unsigned>(v)] : "UNKNOWN"; }
const char* ToString(AutonomyCycleStatus s) noexcept {
    static const char* const k[] = {
        "OK", "MODE_FORBIDDEN", "TEMPLATE_CONTEXT_DRIFT", "POSE_OUTSIDE_APPROVED_ENVELOPE",
        "PERCEPTION_QUALITY_OR_TIMEOUT", "TRIM_OR_OFFSET_EXCEEDED", "LIVE_PREFLIGHT_BLOCKED",
        "BEAD_REJECT_LATCHED_T1_REQUIRED", "REWORK_BUDGET_EXHAUSTED_T1_REQUIRED",
        "EXECUTION_BUDGET_EXCEEDED", "SAFETY_SHIELD_VETO", "HUMAN_APPROVAL_REQUIRED", "INVALID_ARGUMENT", "LOG_ERROR"
    };
    return static_cast<unsigned>(s) < 14u ? k[static_cast<unsigned>(s)] : "UNKNOWN";
}

bool ComputeRelativePoseDeltaSe3(const std::array<double, 16>& T_nom, const std::array<double, 16>& T_meas,
                                 PoseDelta6D& out_delta, double* out_se3_err) noexcept {
    out_delta = {};
    std::array<double, 16> inv_nom{}, inv_meas{};
    double err_n = 0.0, err_m = 0.0;
    const bool ok_n = adapters::VerifyRigidTransformAndInverse(T_nom, inv_nom, err_n);
    const bool ok_m = adapters::VerifyRigidTransformAndInverse(T_meas, inv_meas, err_m);
    if (out_se3_err != nullptr) *out_se3_err = std::max(err_n, err_m);
    if (!ok_n || !ok_m) return false;
    const auto d = MulSe3(inv_nom, T_meas);
    out_delta.dx_mm = d[3]; out_delta.dy_mm = d[7]; out_delta.dz_mm = d[11];
    const double pitch = std::asin(std::clamp(-d[8], -1.0, 1.0));
    double roll = 0.0, yaw = 0.0;
    if (std::fabs(std::cos(pitch)) > 1.0e-6) { roll = std::atan2(d[9], d[10]); yaw = std::atan2(d[4], d[0]); }
    else yaw = std::atan2(-d[1], d[5]);
    out_delta.droll_deg = roll * kRadToDeg; out_delta.dpitch_deg = pitch * kRadToDeg; out_delta.dyaw_deg = yaw * kRadToDeg;
    const bool fin = std::isfinite(out_delta.dx_mm) && std::isfinite(out_delta.dy_mm) && std::isfinite(out_delta.dz_mm) &&
                     std::isfinite(out_delta.droll_deg) && std::isfinite(out_delta.dpitch_deg) && std::isfinite(out_delta.dyaw_deg);
    if (!fin) { out_delta = {}; } return fin;
}

bool IsPoseDeltaWithinEnvelope(const PoseDelta6D& d, const planning::AllowedPoseEnvelope& e) noexcept {
    if (!std::isfinite(d.dx_mm) || !std::isfinite(d.dy_mm) || !std::isfinite(d.dz_mm) ||
        !std::isfinite(d.droll_deg) || !std::isfinite(d.dpitch_deg) || !std::isfinite(d.dyaw_deg)) return false;
    return std::fabs(d.dx_mm) <= e.dx_max_mm + kTol && std::fabs(d.dy_mm) <= e.dy_max_mm + kTol &&
           std::fabs(d.dz_mm) <= e.dz_max_mm + kTol && std::fabs(d.droll_deg) <= e.droll_max_deg + kTol &&
           std::fabs(d.dpitch_deg) <= e.dpitch_max_deg + kTol && std::fabs(d.dyaw_deg) <= e.dyaw_max_deg + kTol;
}

bool EvaluateGateG3Observation(const PerceptionObservation& obs, const planning::AutonomyLimits& lim, std::string* out_reason) noexcept {
    auto fail = [&](const char* r) { if (out_reason != nullptr) *out_reason = r; return false; };
    if (!obs.ok) return fail(obs.detail.empty() ? "perception_failed" : obs.detail.c_str());
    if (!std::isfinite(obs.ipc_latency_ms) || obs.ipc_latency_ms < 0.0 || obs.ipc_latency_ms >= kMaxIpcLatencyMs) return fail("perception_ipc_latency_exceeded_500ms");
    if (obs.scene_age_ms > static_cast<uint64_t>(lim.max_scene_age_ms)) return fail("perception_scene_stale");
    if (!std::isfinite(obs.confidence) || obs.confidence < lim.min_confidence - kTol || obs.confidence > 1.0 + kTol) return fail("perception_confidence_below_min");
    if (!std::isfinite(obs.inlier_ratio) || obs.inlier_ratio < lim.min_inlier_ratio - kTol || obs.inlier_ratio > 1.0 + kTol) return fail("perception_inlier_ratio_below_min");
    if (!std::isfinite(obs.icp_rms_mm) || obs.icp_rms_mm < 0.0 || obs.icp_rms_mm > lim.max_icp_rms_mm + kTol) return fail("perception_icp_rms_above_max");
    if (out_reason != nullptr) *out_reason = "OK";
    return true;
}

bool EvaluateGateG4TrimAndOffset(const OnlineTrimAndOffsetRequest& req, const planning::AutonomyLimits& lim,
                                 uint16_t prismatic_mask11, int num_joints, double& out_wf, double& out_v,
                                 double& out_trv, bool& out_clamped, std::string* out_reason) noexcept {
    out_wf = out_v = out_trv = 0.0; out_clamped = false;
    auto fail = [&](const char* r) { if (out_reason != nullptr) *out_reason = r; return false; };
    if (num_joints < 1 || num_joints > 11) return fail("invalid_num_joints");
    if (!std::isfinite(lim.max_online_trim_ratio) || lim.max_online_trim_ratio < 0.0) return fail("invalid_trim_limit");
    const double cap = std::min(kMaxAdr004TrimRatio, lim.max_online_trim_ratio);
    auto clamp_trim = [&](double raw, double& out) -> bool {
        if (!std::isfinite(raw)) return false;
        if (std::fabs(raw) > cap + kTol) { out_clamped = true; out = std::clamp(raw, -cap, cap); }
        else { out = raw; }
        return true;
    };
    if (!clamp_trim(req.wire_feed_trim, out_wf) || !clamp_trim(req.voltage_trim, out_v) || !clamp_trim(req.travel_speed_trim, out_trv))
        return fail("non_finite_trim_ratio");
    for (double o : req.seam_offset_xyz_mm) {
        if (!std::isfinite(o) || std::fabs(o) > kMaxSeamOffsetMm + kTol) return fail("cartesian_seam_offset_exceeds_5mm");
    }
    for (int j = 0; j < 11; ++j) {
        const double d = req.joint_correction_delta[static_cast<std::size_t>(j)];
        if (!std::isfinite(d)) return fail("non_finite_joint_correction");
        if (j >= num_joints) { if (std::fabs(d) > kTol) return fail("inactive_joint_correction_nonzero"); continue; }
        const bool is_pris = (prismatic_mask11 & static_cast<uint16_t>(1u << j)) != 0u;
        const double jcap = is_pris ? kMaxPrismaticJointCorrM : kMaxRevoluteJointCorrRad;
        if (std::fabs(d) > jcap + kTol) return fail(is_pris ? "prismatic_joint_correction_exceeds_10mm" : "revolute_joint_correction_exceeds_0p35rad");
    }
    if (out_reason != nullptr) *out_reason = out_clamped ? "TRIM_CLAMPED" : "OK";
    return true;
}

AutonomyCycleStatus BoundedAutonomyGateEngine::ExecuteApprovedCycle(const AutonomyExecutionContext& ctx, AutonomyCycleReport& out_report) {
    out_report = {};
    out_report.template_id = ctx.template_record.manifest.template_id;
    out_report.template_sha256 = ctx.template_record.manifest.template_sha256;
    ++total_cycles_;

    auto finish = [&](AutonomyCycleStatus st, const char* code, const std::string& det) -> AutonomyCycleStatus {
        out_report.status = st; out_report.intervention_code = code; out_report.detail = det; out_report.bead_reject_latched = bead_reject_latched_;
        const auto t_aud0 = std::chrono::steady_clock::now();
        auto clk_now = [&]() noexcept -> uint64_t { return (ctx.event_logger != nullptr) ? ctx.event_logger->NowNs() : dataplane::DefaultMonotonicNowNs(); };
        uint64_t audit_ts = clk_now();
        for (int sp = 0; sp < 64 && audit_ts <= last_d9_ts_ns_; ++sp) { std::this_thread::yield(); audit_ts = clk_now(); }
        if (ctx.event_logger == nullptr && audit_ts <= last_d9_ts_ns_) audit_ts = last_d9_ts_ns_ + 1ULL;
        last_d9_ts_ns_ = std::max(last_d9_ts_ns_, audit_ts); out_report.audit_ts_ns = audit_ts;
        const bool is_err = (st != AutonomyCycleStatus::OK);
        const std::string cid = ctx.correlation_id.empty() ? ("b22_" + std::to_string(total_cycles_)) : ctx.correlation_id;
        char gcode[9]{};
        for (std::size_t gi = 0; gi < 8u; ++gi) gcode[gi] = (out_report.gates[gi] == GateCheckVerdict::PASS) ? 'P' : ((out_report.gates[gi] == GateCheckVerdict::FAIL) ? 'F' : '-');
        const nlohmann::json d6_full = {out_report.measured_pose_delta.dx_mm, out_report.measured_pose_delta.dy_mm, out_report.measured_pose_delta.dz_mm, out_report.measured_pose_delta.droll_deg, out_report.measured_pose_delta.dpitch_deg, out_report.measured_pose_delta.dyaw_deg};
        bool audit_ok = true, lb_save_ok = true, measured_lb = false;
        if (ctx.logbook != nullptr) {
            std::string lb_str;
            try {
                const nlohmann::json lb_msg = {
                    {"tid", TruncAscii(out_report.template_id, 48u)}, {"sha", TruncAscii(out_report.template_sha256, 64u)}, {"ts", audit_ts},
                    {"st", ToString(st)}, {"code", code}, {"tc", out_report.trim_clamped}, {"rw", out_report.rework_passes_used}, {"lat", out_report.bead_reject_latched}, {"g", gcode}, {"det", TruncAscii(det, 64u)},
                    {"d6", {Round3(out_report.measured_pose_delta.dx_mm), Round3(out_report.measured_pose_delta.dy_mm), Round3(out_report.measured_pose_delta.dz_mm), Round3(out_report.measured_pose_delta.droll_deg), Round3(out_report.measured_pose_delta.dpitch_deg), Round3(out_report.measured_pose_delta.dyaw_deg)}}};
                lb_str = lb_msg.dump(-1, ' ', false, nlohmann::json::error_handler_t::replace);
                if (lb_str.size() > 512u) lb_str = nlohmann::json{{"tid", TruncAscii(out_report.template_id, 32u)}, {"sha", TruncAscii(out_report.template_sha256, 64u)}, {"ts", audit_ts}, {"st", ToString(st)}, {"code", code}, {"g", gcode}}.dump(-1, ' ', false, nlohmann::json::error_handler_t::replace);
            } catch (...) { audit_ok = false; }
            const auto ltype = is_err ? planning::LogbookMessageType::ERROR_MSG : planning::LogbookMessageType::STATUS;
            const bool prot = is_err || out_report.trim_clamped || bead_reject_latched_;
            if (audit_ok && ctx.save_logbook_cb) {
                planning::StructuredLogbookEngine staged = *ctx.logbook;
                if (staged.Append(std::max<int64_t>(0, ctx.now_epoch_ms), ltype, planning::LogbookUserClass::USER, code, "BOUNDED_AUTONOMY", lb_str, prot) != planning::LogbookStatus::OK) audit_ok = false;
                else {
                    out_report.logbook_audit_us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t_aud0).count(); measured_lb = true;
                    try { lb_save_ok = ctx.save_logbook_cb(staged); } catch (...) { lb_save_ok = false; }
                    if (lb_save_ok) *ctx.logbook = std::move(staged);
                }
            } else if (audit_ok && ctx.logbook->Append(std::max<int64_t>(0, ctx.now_epoch_ms), ltype, planning::LogbookUserClass::USER, code, "BOUNDED_AUTONOMY", lb_str, prot) != planning::LogbookStatus::OK) audit_ok = false;
        }
        if (!measured_lb) out_report.logbook_audit_us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t_aud0).count();
        if (!audit_ok || !lb_save_ok) {
            if (st == AutonomyCycleStatus::OK) {
                st = AutonomyCycleStatus::LOG_ERROR; code = "LOG_ERROR"; out_report.status = st; out_report.intervention_code = code;
                out_report.detail = (!audit_ok && !lb_save_ok) ? "audit_log_write_failed|logbook_save_failed" : (audit_ok ? "logbook_save_failed" : "audit_log_write_failed");
            } else { if (!audit_ok) out_report.detail += "|audit_log_write_failed"; if (!lb_save_ok) out_report.detail += "|logbook_save_failed"; }
        }
        const bool eff_err = (st != AutonomyCycleStatus::OK); bool d_audit_ok = true;
        if (ctx.event_logger != nullptr) {
            if (!ctx.event_logger->IsOpen()) d_audit_ok = false;
            else {
                if ((eff_err || out_report.trim_clamped) && ctx.event_logger->LogSafetyEvent({audit_ts, eff_err ? "ERROR" : "WARN", code, eff_err ? "AUTONOMY_VETO" : "TRIM_CLAMPED", out_report.detail, cid, out_report.shield_violation_code}) != dataplane::LogStatus::OK) d_audit_ok = false;
                if (!eff_err && ctx.event_logger->LogOperatorEvent({audit_ts, "AUTONOMY_CYCLE_COMPLETED", "bounded_autonomy", out_report.template_id, code, out_report.detail, cid}) != dataplane::LogStatus::OK) d_audit_ok = false;
            }
        }
        if (!ctx.optional_d9_path.empty()) {
            try {
                const nlohmann::json d9 = {
                    {"schema_version", "ai-d9/0.1"}, {"ts_ns", audit_ts}, {"role", "autonomy_gate_audit"}, {"template_id", out_report.template_id}, {"template_sha256", out_report.template_sha256},
                    {"status", ToString(st)}, {"intervention_code", code}, {"trim_clamped", out_report.trim_clamped}, {"measured_pose_delta", d6_full},
                    {"gates", {ToString(out_report.gates[0]), ToString(out_report.gates[1]), ToString(out_report.gates[2]), ToString(out_report.gates[3]), ToString(out_report.gates[4]), ToString(out_report.gates[5]), ToString(out_report.gates[6]), ToString(out_report.gates[7])}}};
                std::ofstream out(ctx.optional_d9_path, std::ios::binary | std::ios::app);
                if (!out.is_open()) d_audit_ok = false;
                else { out << d9.dump(-1, ' ', false, nlohmann::json::error_handler_t::replace) << "\n"; out.flush(); if (!out.good()) d_audit_ok = false; }
            } catch (...) { d_audit_ok = false; }
        }
        out_report.audit_write_us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t_aud0).count();
        if (!d_audit_ok) {
            if (st == AutonomyCycleStatus::OK) { out_report.status = AutonomyCycleStatus::LOG_ERROR; out_report.intervention_code = "LOG_ERROR"; out_report.detail = "audit_log_write_failed"; return AutonomyCycleStatus::LOG_ERROR; }
            if (audit_ok) out_report.detail += "|audit_log_write_failed";
        }
        return st;
    };

    if (!ctx.runner.IsConfigured() || !ctx.runner.IsHomed())
        return finish(AutonomyCycleStatus::INVALID_ARGUMENT, "RUNNER_NOT_READY", "runner_unconfigured_or_unhomed");
    if (ctx.event_logger != nullptr && !ctx.event_logger->IsOpen())
        return finish(AutonomyCycleStatus::LOG_ERROR, "LOG_ERROR", "session_logger_closed");
    const auto mode = ctx.runner.Mode();
    if (mode != jobs::OperationMode::AUTO && mode != jobs::OperationMode::EXT) {
        out_report.gates[0] = GateCheckVerdict::FAIL;
        return finish(AutonomyCycleStatus::MODE_FORBIDDEN, "MODE_FORBIDDEN", "bounded_autonomy_requires_AUTO_or_EXT");
    }
    if (ctx.orchestrator.Snapshot().dry_run) {
        out_report.gates[0] = GateCheckVerdict::FAIL;
        return finish(AutonomyCycleStatus::MODE_FORBIDDEN, "MODE_FORBIDDEN", "dry_run_active_must_disable_before_autonomy");
    }
    if (bead_reject_latched_) {
        out_report.gates[5] = GateCheckVerdict::FAIL;
        return finish(AutonomyCycleStatus::BEAD_REJECT_LATCHED_T1_REQUIRED, "BEAD_REJECT_LATCHED_T1_REQUIRED", bead_reject_reason_);
    }
    if (ctx.runner.State() == jobs::RunnerState::FAULT_LATCHED || HasHwFault(ctx.runner.ReadIoState())) {
        out_report.gates[7] = GateCheckVerdict::FAIL;
        out_report.shield_violation_code = ctx.runner.LastViolationCode();
        return finish(AutonomyCycleStatus::SAFETY_SHIELD_VETO, "SAFETY_SHIELD_VETO", "estop_or_runner_fault_active");
    }

    // G1: Context integrity, SHA-256, pinned revisions, payload_verified, approved model hash
    std::string g1_det;
    if (!planning::CanExecuteTemplateInMode(ctx.template_record, mode) ||
        planning::ApprovedSkillTemplateRegistry::VerifyRuntimeContext(ctx.template_record, ctx.live_pin, &g1_det) != planning::TemplateGateStatus::OK) {
        out_report.gates[0] = GateCheckVerdict::FAIL;
        return finish(AutonomyCycleStatus::TEMPLATE_CONTEXT_DRIFT, "TEMPLATE_CONTEXT_DRIFT", g1_det.empty() ? "mode_or_context_drift" : g1_det);
    }
    out_report.gates[0] = GateCheckVerdict::PASS;

    const SceneRequirement entry_scene_req = ctx.orchestrator.GetSceneRequirement();
    const planning::TeachingWorldHandle entry_verified_world = ctx.orchestrator.VerifiedWorld();
    const uint64_t entry_policy_gen = ctx.orchestrator.WorldPolicyGeneration();
    const bool entry_hardened = (entry_scene_req != SceneRequirement::LEGACY_OPTIONAL || entry_verified_world != nullptr);
    auto validate_hardened_world = [&](SceneRequirement& out_req, planning::TeachingWorldHandle& out_world,
                                       planning::TeachingWorldRuntimeCheck& out_chk, bool& out_hard, std::string& err) -> bool {
        out_req = ctx.orchestrator.GetSceneRequirement();
        out_world = ctx.orchestrator.VerifiedWorld();
        out_hard = entry_hardened || (out_req != SceneRequirement::LEGACY_OPTIONAL) || (out_world != nullptr);
        if (entry_hardened && (ctx.orchestrator.WorldPolicyGeneration() != entry_policy_gen || out_req != entry_scene_req || out_world.get() != entry_verified_world.get())) {
            err = "WORLD_POLICY_DROPPED:orchestrator_world_policy_mutated_mid_cycle"; return false;
        }
        if (!out_hard) return true;
        if (out_req != SceneRequirement::LEGACY_OPTIONAL && out_req != SceneRequirement::REQUIRED_VERIFIED_WORLD) {
            err = "INVALID_SCENE_REQUIREMENT:unknown_scene_requirement_policy"; return false;
        }
        if (out_req == SceneRequirement::LEGACY_OPTIONAL && out_world != nullptr) {
            err = "INVALID_SCENE_REQUIREMENT:verified_world_requires_required_scene_policy"; return false;
        }
        if (!out_world) {
            err = std::string(planning::ToString(planning::TeachingWorldStatus::WORLD_REQUIRED)) + ":verified_world_missing_or_invalid"; return false;
        }
        out_chk = ctx.orchestrator.EffectiveWorldCheck();
        const auto wst = planning::VerifyTeachingWorldHandle(out_world, out_chk);
        if (wst != planning::TeachingWorldStatus::OK) { err = std::string(planning::ToString(wst)) + ":verified_world_rejected"; return false; }
        if (ctx.optional_scene != nullptr && ctx.optional_scene != &out_world->collision_view) {
            err = "WORLD_GEOMETRY_MISMATCH:conflicting_optional_scene_pointer"; return false;
        }
        if (!planning::VerifyTeachingWorldDigestIntegrity(*out_world)) {
            err = "WORLD_GEOMETRY_MISMATCH:world_digest_integrity_failed"; return false;
        }
        return true;
    };
    if (entry_hardened) {
        SceneRequirement w_req{}; planning::TeachingWorldHandle w_h{}; planning::TeachingWorldRuntimeCheck w_chk{}; bool w_hard = false; std::string w_err;
        if (!validate_hardened_world(w_req, w_h, w_chk, w_hard, w_err)) {
            out_report.gates[4] = GateCheckVerdict::FAIL;
            return finish(AutonomyCycleStatus::LIVE_PREFLIGHT_BLOCKED, "LIVE_PREFLIGHT_BLOCKED", w_err);
        }
    }

    // G3: Perception acquisition with retry budget + <500ms F068 latency + quality/freshness
    const auto& man = ctx.template_record.manifest;
    const auto& lim = man.autonomy_limits;
    if (!ctx.perception_cb) {
        out_report.gates[2] = GateCheckVerdict::FAIL;
        return finish(AutonomyCycleStatus::PERCEPTION_QUALITY_OR_TIMEOUT, "PERCEPTION_QUALITY_OR_TIMEOUT", "missing_perception_callback");
    }
    PerceptionObservation best_obs{};
    bool g3_ok = false; std::string g3_err = "perception_failed";
    const uint32_t max_att = 1u + std::min<uint32_t>(lim.max_perception_retries, 5u);
    for (uint32_t att = 0u; att < max_att; ++att) {
        const auto tp0 = std::chrono::steady_clock::now();
        PerceptionObservation obs{};
        try { obs = ctx.perception_cb(att); } catch (...) { obs.ok = false; obs.detail = "perception_callback_exception"; }
        const double wall_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - tp0).count();
        obs.ipc_latency_ms = std::isfinite(obs.ipc_latency_ms) ? std::max(obs.ipc_latency_ms, wall_ms) : wall_ms;
        out_report.perception_attempts = att + 1u;
        if (obs.ok && (!planning::IsValidSha256Hex64(obs.model_sha256) ||
            std::find(man.approved_perception_model_hashes.begin(), man.approved_perception_model_hashes.end(), obs.model_sha256) == man.approved_perception_model_hashes.end())) {
            out_report.gates[0] = GateCheckVerdict::FAIL;
            return finish(AutonomyCycleStatus::TEMPLATE_CONTEXT_DRIFT, "TEMPLATE_CONTEXT_DRIFT", "observed_model_sha256_missing_or_unapproved");
        }
        if (EvaluateGateG3Observation(obs, lim, &g3_err)) { best_obs = std::move(obs); g3_ok = true; break; }
    }
    if (!g3_ok) {
        out_report.gates[2] = GateCheckVerdict::FAIL;
        return finish(AutonomyCycleStatus::PERCEPTION_QUALITY_OR_TIMEOUT, "PERCEPTION_QUALITY_OR_TIMEOUT", g3_err);
    }
    out_report.gates[2] = GateCheckVerdict::PASS;

    // G2: Rigid SE(3) verification & 6-DOF pose delta inside AllowedPoseEnvelope
    double se3_err = 0.0;
    if (!ComputeRelativePoseDeltaSe3(ctx.nominal_T_base_workpiece, best_obs.measured_T_base_workpiece, out_report.measured_pose_delta, &se3_err) ||
        !IsPoseDeltaWithinEnvelope(out_report.measured_pose_delta, man.allowed_pose_envelope)) {
        out_report.gates[1] = GateCheckVerdict::FAIL;
        return finish(AutonomyCycleStatus::POSE_OUTSIDE_APPROVED_ENVELOPE, "POSE_OUTSIDE_APPROVED_ENVELOPE", "pose_se3_or_envelope_violation");
    }
    out_report.gates[1] = GateCheckVerdict::PASS;

    // G4: Bounded ADR-004 Trim [-0.20, +0.20] (clamped + audit) & Seam/Joint Offset Caps
    const auto& pkg = ctx.runner.Package();
    const uint16_t pris_mask = planning::ComputeJointKindMask11(pkg);
    const int nj = pkg.safety.num_joints;
    std::string g4_err;
    if (!EvaluateGateG4TrimAndOffset(ctx.trim_req, lim, pris_mask, nj, out_report.applied_wire_feed_trim,
                                     out_report.applied_voltage_trim, out_report.applied_travel_speed_trim,
                                     out_report.trim_clamped, &g4_err)) {
        out_report.gates[3] = GateCheckVerdict::FAIL;
        return finish(AutonomyCycleStatus::TRIM_OR_OFFSET_EXCEEDED, "TRIM_OR_OFFSET_EXCEEDED", g4_err);
    }
    out_report.gates[3] = GateCheckVerdict::PASS;

    // Compile SkillFlow, verify G7 static budgets, shift IR to live pose, apply bounded trim/corr
    BurstProgramIr nom_ir{}, shifted_ir{}; CompileDiagnostic cdiag{};
    if (CompileSkillFlowToBurstIr(man.skill_flow_json, nom_ir, &cdiag) != CompileStatus::OK) {
        out_report.gates[4] = GateCheckVerdict::FAIL;
        return finish(AutonomyCycleStatus::LIVE_PREFLIGHT_BLOCKED, "LIVE_PREFLIGHT_BLOCKED", cdiag.message);
    }
    if (IrHasWeld(nom_ir) && !ctx.bead_qa_cb) {
        out_report.gates[5] = GateCheckVerdict::FAIL;
        return finish(AutonomyCycleStatus::INVALID_ARGUMENT, "MISSING_BEAD_QA_CALLBACK", "weld_template_requires_bead_qa_cb");
    }
    std::string g7_err;
    if (ctx.max_cycle_ticks == 0ULL || !AuditIrRuntimeBudgets(nom_ir, lim, g7_err)) {
        out_report.gates[6] = GateCheckVerdict::FAIL;
        return finish(AutonomyCycleStatus::EXECUTION_BUDGET_EXCEEDED, "EXECUTION_BUDGET_EXCEEDED", g7_err.empty() ? "zero_cycle_budget" : g7_err);
    }
    if (!planning::ApplyWorkpiecePoseShiftToIr(nom_ir, pkg, ctx.active_tool, ctx.nominal_T_base_workpiece, best_obs.measured_T_base_workpiece, shifted_ir)) {
        out_report.gates[4] = GateCheckVerdict::FAIL;
        return finish(AutonomyCycleStatus::LIVE_PREFLIGHT_BLOCKED, "LIVE_PREFLIGHT_BLOCKED", "apply_workpiece_pose_shift_failed");
    }
    std::unordered_map<std::string, welding::WeldRecipe> trimmed_switches;
    if (!ApplyBoundedTrimAndJointCorr(shifted_ir, pkg, out_report.applied_wire_feed_trim, out_report.applied_voltage_trim,
                                      out_report.applied_travel_speed_trim, ctx.trim_req.joint_correction_delta, nj, ctx.recipe_resolver, trimmed_switches)) {
        out_report.gates[3] = GateCheckVerdict::FAIL;
        return finish(AutonomyCycleStatus::TRIM_OR_OFFSET_EXCEEDED, "TRIM_OR_OFFSET_EXCEEDED", "weld_recipe_unresolved_or_exceeds_safety_config");
    }
    const auto& off_mm = ctx.trim_req.seam_offset_xyz_mm;
    const bool has_seam_off = (std::fabs(off_mm[0]) > 1.0e-9 || std::fabs(off_mm[1]) > 1.0e-9 || std::fabs(off_mm[2]) > 1.0e-9);
    BurstProgramIr exec_ir = shifted_ir;
    if (has_seam_off) ApplyCartesianSeamOffsetToIr(exec_ir, off_mm);
    auto run_g5_ir = [&](const BurstProgramIr& target_ir, std::string& pf_err) -> bool {
        SceneRequirement w_req{}; planning::TeachingWorldHandle w_h{}; planning::TeachingWorldRuntimeCheck w_chk{}; bool w_hard = false;
        if (!validate_hardened_world(w_req, w_h, w_chk, w_hard, pf_err)) return false;
        auto chk = [&](const std::vector<IrBlock>& blks) -> bool {
            std::array<double, 11> cur_q = ctx.runner.CurrentAllJointPositions();
            for (const auto& blk : blks) {
                if (blk.kind != IrBlockKind::MOTION_BURST) continue;
                BurstPreflightContext pctx{pkg, ctx.active_tool, cur_q, false, ctx.payload_velocity_scale, ctx.payload_accel_jerk_scale,
                                           ctx.submit_rules, ctx.optional_scene, w_hard ? 0ULL : ctx.scene_now_ns, ctx.col_cfg, ctx.optional_zones};
                if (w_hard) { pctx.scene_requirement = w_req; pctx.verified_world = w_h; pctx.world_check = w_chk; }
                BurstPreflightResult pf{};
                if (RunBurstPreflightPipeline(pctx, blk.motion_segments, pf) != BurstPreflightStatus::OK) { pf_err = pf.diagnostic_code + ":" + pf.detail; return false; }
                for (int j = 0; j < nj; ++j) cur_q[static_cast<std::size_t>(j)] = pf.samples.back().q_rad[j];
            }
            return true;
        };
        if (!chk(target_ir.blocks)) return false;
        for (const auto& sub : target_ir.isr_subroutines) if (!chk(sub.blocks)) return false;
        return true;
    };

    auto run_pass = [&](std::string& fail_det) -> AutonomyCycleStatus {
        const auto cur_m = ctx.runner.Mode();
        if (cur_m != jobs::OperationMode::AUTO && cur_m != jobs::OperationMode::EXT) {
            out_report.gates[0] = GateCheckVerdict::FAIL; fail_det = "mode_changed_before_pass"; return AutonomyCycleStatus::MODE_FORBIDDEN;
        }
        if (ctx.orchestrator.Snapshot().dry_run) {
            out_report.gates[0] = GateCheckVerdict::FAIL; fail_det = "dry_run_active_must_disable_before_autonomy"; return AutonomyCycleStatus::MODE_FORBIDDEN;
        }
        if (ctx.runner.State() == jobs::RunnerState::FAULT_LATCHED || HasHwFault(ctx.runner.ReadIoState())) {
            out_report.gates[7] = GateCheckVerdict::FAIL; out_report.shield_violation_code = ctx.runner.LastViolationCode();
            fail_det = "estop_or_runner_fault_active"; return AutonomyCycleStatus::SAFETY_SHIELD_VETO;
        }
        if (!run_g5_ir(exec_ir, fail_det)) { out_report.gates[4] = GateCheckVerdict::FAIL; return AutonomyCycleStatus::LIVE_PREFLIGHT_BLOCKED; }
        out_report.gates[4] = GateCheckVerdict::PASS;
        RecipeResolverGuard rguard{ctx.orchestrator, ctx.orchestrator.CollisionCheckConfig(), false, true};
        if (!trimmed_switches.empty() || ctx.recipe_resolver) {
            ctx.orchestrator.SetRecipeResolver([&trimmed_switches, &ctx](const std::string& rid, welding::WeldRecipe& out) {
                if (const auto it = trimmed_switches.find(rid); it != trimmed_switches.end()) { out = it->second; return true; }
                return ctx.recipe_resolver ? ctx.recipe_resolver(rid, out) : false;
            });
            rguard.active = true;
        }
        const auto pass_req = ctx.orchestrator.GetSceneRequirement();
        const auto pass_world = ctx.orchestrator.VerifiedWorld();
        const bool pass_hard = entry_hardened || (pass_req != SceneRequirement::LEGACY_OPTIONAL) || (pass_world != nullptr);
        ctx.orchestrator.SetCollisionCheckConfig(ctx.col_cfg);
        ctx.orchestrator.SetToolSnapshot(ctx.active_tool);
        ctx.orchestrator.SetPayloadDerating(ctx.payload_velocity_scale, ctx.payload_accel_jerk_scale);
        ctx.orchestrator.SetSceneAndZones(pass_hard ? nullptr : ctx.optional_scene, pass_hard ? 0ULL : ctx.scene_now_ns, ctx.optional_zones);
        if (ctx.submit_rules != nullptr) ctx.orchestrator.SetSubmitRules(*ctx.submit_rules);
        auto abort_pass = [&](std::size_t g_idx, AutonomyCycleStatus st, const std::string& d) {
            ctx.orchestrator.RequestArcStopSafe(false); ctx.orchestrator.StopAndResetJob(); out_report.arc_cut_safe = true;
            out_report.gates[g_idx] = GateCheckVerdict::FAIL; fail_det = d; return st;
        };
        if (ctx.orchestrator.SetStepMode(StepExecMode::GO) != OrchestratorStatus::OK ||
            ctx.orchestrator.LoadAndSelectProgram(exec_ir, true) != OrchestratorStatus::OK)
            return abort_pass(4u, AutonomyCycleStatus::LIVE_PREFLIGHT_BLOCKED, "orchestrator_load_failed");
        if (const auto sst = ctx.orchestrator.StartProgram(); sst != OrchestratorStatus::OK) {
            if (sst == OrchestratorStatus::MOTION_OR_WELD_FAULT || HasHwFault(ctx.runner.ReadIoState())) {
                out_report.shield_violation_code = ctx.runner.LastViolationCode();
                return abort_pass(7u, AutonomyCycleStatus::SAFETY_SHIELD_VETO, ctx.orchestrator.Snapshot().fault_detail.empty() ? "safety_shield_or_weld_fault" : ctx.orchestrator.Snapshot().fault_detail);
            }
            if (sst == OrchestratorStatus::LOOP_LIMIT_EXCEEDED || sst == OrchestratorStatus::IO_WAIT_TIMEOUT)
                return abort_pass(6u, AutonomyCycleStatus::EXECUTION_BUDGET_EXCEEDED, ctx.orchestrator.Snapshot().fault_code.empty() ? ToString(sst) : ctx.orchestrator.Snapshot().fault_code);
            const auto s_snap = ctx.orchestrator.Snapshot();
            return abort_pass(4u, AutonomyCycleStatus::LIVE_PREFLIGHT_BLOCKED,
                              s_snap.fault_code.empty() ? "orchestrator_start_failed" : (s_snap.fault_code + ":" + s_snap.fault_detail));
        }
        out_report.motion_started = true;
        const auto ost = ctx.orchestrator.RunUntilBlockedOrDone(ctx.max_cycle_ticks);
        const auto snap = ctx.orchestrator.Snapshot();
        if (ost == OrchestratorStatus::MOTION_OR_WELD_FAULT || ctx.runner.State() == jobs::RunnerState::FAULT_LATCHED ||
            ctx.runner.LastViolationCode() != RT_V_NONE || HasHwFault(ctx.runner.ReadIoState())) {
            out_report.shield_violation_code = ctx.runner.LastViolationCode();
            return abort_pass(7u, AutonomyCycleStatus::SAFETY_SHIELD_VETO, snap.fault_detail.empty() ? "safety_shield_or_estop_veto" : snap.fault_detail);
        }
        if (ost == OrchestratorStatus::LOOP_LIMIT_EXCEEDED || ost == OrchestratorStatus::IO_WAIT_TIMEOUT ||
            snap.state == OrchestratorState::RUNNING_BURST || snap.state == OrchestratorState::WAITING_IO ||
            snap.state == OrchestratorState::ISR_BRAKING || snap.state == OrchestratorState::ISR_ACTIVE || snap.postflow_gas_active)
            return abort_pass(6u, AutonomyCycleStatus::EXECUTION_BUDGET_EXCEEDED, snap.fault_code.empty() ? "cycle_tick_budget_exceeded" : snap.fault_code);
        if (ost != OrchestratorStatus::OK || snap.state != OrchestratorState::COMPLETED)
            return abort_pass(4u, AutonomyCycleStatus::LIVE_PREFLIGHT_BLOCKED, snap.fault_code.empty() ? ToString(ost) : snap.fault_code);
        out_report.gates[6] = out_report.gates[7] = GateCheckVerdict::PASS;
        return AutonomyCycleStatus::OK;
    };

    std::string pass_err;
    if (const auto pst = run_pass(pass_err); pst != AutonomyCycleStatus::OK) return finish(pst, ToString(pst), pass_err);

    // G6: ISO 5817 Bead QA & Single-Shot Rework <= 1 pass + Hard T1 Latch
    auto finish_ok = [&](const char* det) {
        out_report.gates[5] = GateCheckVerdict::PASS;
        const auto st = finish(AutonomyCycleStatus::OK, "OK", det);
        if (st == AutonomyCycleStatus::OK) ++autonomous_passes_;
        return st;
    };
    if (!ctx.bead_qa_cb) return finish_ok("autonomous_cycle_completed");
    auto safe_qa = [&](uint32_t pass_idx) -> BeadInspectionResult {
        try { return ctx.bead_qa_cb(pass_idx); }
        catch (...) { return {BeadQaVerdict::INSPECTION_ERROR, 0.0, 0.0, "D", "bead_qa_callback_exception"}; }
    };
    auto latch_fail = [&](AutonomyCycleStatus st, const std::string& reason) {
        bead_reject_latched_ = true; bead_reject_reason_ = reason; out_report.gates[5] = GateCheckVerdict::FAIL;
        return finish(st, ToString(st), bead_reject_reason_);
    };
    const auto qa0 = safe_qa(0u);
    if (qa0.verdict == BeadQaVerdict::PASS_QUALITY) return finish_ok("bead_qa_pass_first_shot");
    if (qa0.verdict != BeadQaVerdict::REWORK_ELIGIBLE) return latch_fail(AutonomyCycleStatus::BEAD_REJECT_LATCHED_T1_REQUIRED, qa0.detail.empty() ? ToString(qa0.verdict) : qa0.detail);
    if (lim.max_autonomous_rework_passes == 0u) return latch_fail(AutonomyCycleStatus::REWORK_BUDGET_EXHAUSTED_T1_REQUIRED, "rework_budget_zero_t1_required");
    out_report.rework_passes_used = 1u;
    if (const auto rst = run_pass(pass_err); rst != AutonomyCycleStatus::OK) return latch_fail(rst, "rework_pass_1_aborted:" + pass_err);
    const auto qa1 = safe_qa(1u);
    if (qa1.verdict == BeadQaVerdict::PASS_QUALITY) return finish_ok("bead_qa_pass_after_single_rework");
    return latch_fail(AutonomyCycleStatus::REWORK_BUDGET_EXHAUSTED_T1_REQUIRED, qa1.detail.empty() ? "rework_pass_1_failed_t1_required" : qa1.detail);
}

AutonomyCycleStatus BoundedAutonomyGateEngine::AcknowledgeBeadRejectInT1(
    jobs::OperationMode current_mode, bool visual_inspection_confirmed, bool operator_reset_confirmed, int64_t ts_ms,
    planning::StructuredLogbookEngine* logbook, dataplane::SessionEventLogger* event_logger, const std::string& correlation_id, LogbookSaveFn save_logbook_cb) {
    if (current_mode != jobs::OperationMode::MANUAL_T1) return AutonomyCycleStatus::MODE_FORBIDDEN;
    if (!visual_inspection_confirmed || !operator_reset_confirmed) return AutonomyCycleStatus::HUMAN_APPROVAL_REQUIRED;
    if (event_logger != nullptr && !event_logger->IsOpen()) return AutonomyCycleStatus::LOG_ERROR;
    planning::StructuredLogbookEngine staged;
    if (logbook != nullptr) {
        staged = *logbook;
        if (staged.Append(std::max<int64_t>(0, ts_ms), planning::LogbookMessageType::ACKNOWLEDGEMENT, planning::LogbookUserClass::USER, "BEAD_REJECT_ACKED_T1", "BOUNDED_AUTONOMY", "two_step_manual_t1_ack_cleared_latch", true) != planning::LogbookStatus::OK) return AutonomyCycleStatus::LOG_ERROR;
        if (save_logbook_cb) { bool saved = false; try { saved = save_logbook_cb(staged); } catch (...) { saved = false; } if (!saved) return AutonomyCycleStatus::LOG_ERROR; }
    }
    if (event_logger != nullptr && event_logger->LogOperatorEvent({0, "AUTONOMY_BEAD_REJECT_ACKED_T1", "operator_t1", "", "CLEAR_BEAD_LATCH", "two_step_t1_confirmation", correlation_id}) != dataplane::LogStatus::OK) return AutonomyCycleStatus::LOG_ERROR;
    if (logbook != nullptr) *logbook = std::move(staged);
    bead_reject_latched_ = false; bead_reject_reason_.clear();
    return AutonomyCycleStatus::OK;
}
}  // namespace robotcontroller::exec

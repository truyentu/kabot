#include "robotcontroller/exec/BurstPreflightPipeline.hpp"
#include "BurstTrajectoryBuildersInternal.hpp"
#include "robotcontroller/planning/NdofCellSupport.hpp"
#include "robotcontroller/welding/WeldProcessController.hpp"
#include <algorithm>
#include <cmath>
#include <limits>

namespace robotcontroller::exec {
namespace {
using Vec3 = std::array<double, 3>;
constexpr double kClearanceSentinelLimitMm = 1.0e9;
inline double CleanZero(double v) noexcept { return (v == 0.0) ? 0.0 : v; }
bool ValidActiveAndZeroTail11(const std::array<double, 11>& a, int nj) noexcept {
    for (int i = 0; i < 11; ++i) {
        const double v = a[static_cast<std::size_t>(i)];
        if (!std::isfinite(v) || (i >= nj && std::fabs(v) > 1.0e-9)) return false;
    }
    return true;
}
double Norm3(const Vec3& a) noexcept { return std::hypot(a[0], std::hypot(a[1], a[2])); }
bool IsJointPrimitive(MotionPrimitiveKind k) noexcept { return k == MotionPrimitiveKind::PTP || k == MotionPrimitiveKind::PTP_REL || k == MotionPrimitiveKind::PTP_SPLINE; }
bool HasDynamicObstacles(const planning::ValidatedSceneView& scene) noexcept { for (const auto& o : scene.obstacles_base) if (o.kind == "workpiece" || o.obstacle_id.rfind("pos_", 0) == 0 || o.obstacle_id.rfind("faceplate", 0) == 0) return true; return false; }
bool IsSingularityCheckEnabled(const robotcore::safety::SafetyConfig& sc) noexcept {
    return sc.check_singularity && sc.kinematics_configured &&
           std::isfinite(sc.sigma_min_threshold) && sc.sigma_min_threshold > 0.0 &&
           std::isfinite(sc.jacobian_linear_scale_mm) && sc.jacobian_linear_scale_mm > 0.0;
}
const char* WorldStatusDetail(planning::TeachingWorldStatus st) noexcept {
    switch (st) {
        case planning::TeachingWorldStatus::WORLD_REQUIRED: return "verified_world_missing_or_invalid";
        case planning::TeachingWorldStatus::WORLD_EMPTY: return "verified_world_has_no_obstacles";
        case planning::TeachingWorldStatus::WORLD_STALE: return "verified_world_stale_or_clock_rollback";
        case planning::TeachingWorldStatus::WORLD_REVISION_MISMATCH: return "verified_world_revision_mismatch";
        case planning::TeachingWorldStatus::WORLD_PROVENANCE_INVALID: return "verified_world_provenance_or_sim_policy_invalid";
        case planning::TeachingWorldStatus::WORLD_CLOCK_MISMATCH: return "verified_world_clock_domain_mismatch";
        case planning::TeachingWorldStatus::WORLD_GEOMETRY_MISMATCH: return "verified_world_hash_mismatch";
        case planning::TeachingWorldStatus::WORLD_CALIBRATION_MISMATCH: return "verified_world_calibration_revision_mismatch";
        case planning::TeachingWorldStatus::WORLD_REQUIRED_OBJECT_MISSING: return "verified_world_missing_mandatory_object";
        default: return "verified_world_rejected";
    }
}
}  // namespace

const char* ToString(BurstPreflightStage stage) noexcept {
    static const char* const k[] = {"NONE", "P1_IK_AND_WEAVE", "P2_VELOCITY_AND_T1", "P3_SUBMIT_IO_CONFLICT", "P4_COLLISION", "P5_WORKSPACE_ZONES", "P6_SAFETY_SHIELD_DRY_RUN", "WORLD_VALIDATION"};
    return static_cast<unsigned>(stage) < (sizeof(k) / sizeof(k[0])) ? k[static_cast<unsigned>(stage)] : "UNKNOWN";
}
const char* ToString(BurstPreflightStatus status) noexcept {
    static const char* const k[] = {"OK", "INVALID_CONFIG", "EMPTY_BURST", "WEAVE_FORBIDDEN_ON_SPLINE_OR_RTCP", "IK_UNREACHABLE_OR_DISCONTINUOUS",
                                    "VELOCITY_OR_T1_EXCEEDED", "SUBMIT_IO_CONFLICT", "COLLISION_REJECTED", "WORKSPACE_ZONE_REJECTED", "SAFETY_SHIELD_REJECTED", "WORLD_REJECTED"};
    return static_cast<unsigned>(status) < (sizeof(k) / sizeof(k[0])) ? k[static_cast<unsigned>(status)] : "UNKNOWN";
}
const char* ToString(SceneRequirement req) noexcept {
    static const char* const k[] = {"LEGACY_OPTIONAL", "REQUIRED_VERIFIED_WORLD"};
    return static_cast<unsigned>(req) < (sizeof(k) / sizeof(k[0])) ? k[static_cast<unsigned>(req)] : "UNKNOWN";
}
const char* ToString(DiagnosticClearanceScope scope) noexcept {
    static const char* const k[] = {"NOT_COMPUTED", "CHECKED_PREFIX", "FULL_TRAJECTORY"};
    return static_cast<unsigned>(scope) < (sizeof(k) / sizeof(k[0])) ? k[static_cast<unsigned>(scope)] : "UNKNOWN";
}
const char* ToString(DiagnosticCheckState state) noexcept {
    static const char* const k[] = {"NOT_RUN", "PASS", "FAIL", "UNAVAILABLE"};
    return static_cast<unsigned>(state) < (sizeof(k) / sizeof(k[0])) ? k[static_cast<unsigned>(state)] : "UNKNOWN";
}

BurstPreflightStatus RunBurstPreflightPipeline(const BurstPreflightContext& ctx, const std::vector<MotionSegmentIr>& burst_segments, BurstPreflightResult& out) {
    out = {};
    auto reject = [&](BurstPreflightStage stg, BurstPreflightStatus st, SourceSpanPod sp, const char* code, const std::string& det, uint64_t mask = 0ULL) {
        out.failed_stage = stg; out.status = st; out.offending_span = sp; out.diagnostic_code = code; out.detail = det; out.conflict_out_mask64 = mask; out.samples.clear(); return st;
    };
    const SourceSpanPod first_sp = burst_segments.empty() ? SourceSpanPod{} : burst_segments.front().span;
    if (ctx.scene_requirement != SceneRequirement::LEGACY_OPTIONAL && ctx.scene_requirement != SceneRequirement::REQUIRED_VERIFIED_WORLD) {
        out.world_status = planning::TeachingWorldStatus::WORLD_REQUIRED;
        return reject(BurstPreflightStage::WORLD_VALIDATION, BurstPreflightStatus::INVALID_CONFIG, first_sp, "INVALID_SCENE_REQUIREMENT", "unknown_scene_requirement_policy");
    }
    if (ctx.scene_requirement == SceneRequirement::LEGACY_OPTIONAL && ctx.verified_world != nullptr) {
        out.world_status = planning::TeachingWorldStatus::WORLD_REQUIRED;
        return reject(BurstPreflightStage::WORLD_VALIDATION, BurstPreflightStatus::INVALID_CONFIG, first_sp, "INVALID_SCENE_REQUIREMENT", "verified_world_requires_required_scene_policy");
    }
    if (!planning::IsSupportedControllerPackage(ctx.pkg)) return reject(BurstPreflightStage::P1_IK_AND_WEAVE, BurstPreflightStatus::INVALID_CONFIG, first_sp, "INVALID_CONFIG", "unsupported_robot_package");
    out.evidence.singularity_check_enabled = IsSingularityCheckEnabled(ctx.pkg.safety);
    if (burst_segments.empty()) return reject(BurstPreflightStage::P1_IK_AND_WEAVE, BurstPreflightStatus::EMPTY_BURST, first_sp, "EMPTY_BURST", "no_motion_segments");
    const planning::TeachingWorldHandle pinned_world = ctx.verified_world;
    const planning::ValidatedSceneView* active_scene = ctx.optional_scene;
    uint64_t scene_now_ns = ctx.now_ns;
    if (ctx.scene_requirement == SceneRequirement::REQUIRED_VERIFIED_WORLD) {
        const auto wst = planning::VerifyTeachingWorldHandle(pinned_world, ctx.world_check);
        if (wst != planning::TeachingWorldStatus::OK) {
            out.world_status = wst;
            return reject(BurstPreflightStage::WORLD_VALIDATION, BurstPreflightStatus::WORLD_REJECTED, first_sp, planning::ToString(wst), WorldStatusDetail(wst));
        }
        if (ctx.optional_scene != nullptr && ctx.optional_scene != &pinned_world->collision_view) {
            out.world_status = planning::TeachingWorldStatus::WORLD_GEOMETRY_MISMATCH;
            return reject(BurstPreflightStage::WORLD_VALIDATION, BurstPreflightStatus::WORLD_REJECTED, first_sp, planning::ToString(out.world_status), "conflicting_optional_scene_pointer");
        }
        if (!planning::VerifyTeachingWorldDigestIntegrity(*pinned_world)) {
            out.world_status = planning::TeachingWorldStatus::WORLD_GEOMETRY_MISMATCH;
            return reject(BurstPreflightStage::WORLD_VALIDATION, BurstPreflightStatus::WORLD_REJECTED, first_sp, planning::ToString(out.world_status), "world_digest_integrity_failed");
        }
        active_scene = &pinned_world->collision_view;
        scene_now_ns = active_scene->ts_ns;
    }
    const int nj = ctx.pkg.safety.num_joints;
    if (!ValidActiveAndZeroTail11(ctx.start_q11, nj)) return reject(BurstPreflightStage::P1_IK_AND_WEAVE, BurstPreflightStatus::INVALID_CONFIG, first_sp, "INVALID_START_Q11", "start_q11_non_finite_or_inactive_nonzero");
    if (!std::isfinite(ctx.payload_velocity_scale) || ctx.payload_velocity_scale < 0.25 || ctx.payload_velocity_scale > 1.0 ||
        !std::isfinite(ctx.payload_accel_jerk_scale) || ctx.payload_accel_jerk_scale < 0.25 || ctx.payload_accel_jerk_scale > 1.0)
        return reject(BurstPreflightStage::P2_VELOCITY_AND_T1, BurstPreflightStatus::VELOCITY_OR_T1_EXCEEDED, first_sp, "INVALID_PAYLOAD_DERATING", "payload_derating_outside_0_25_1_0");

    detail::BurstWorkcellRuntime rt{}; detail::PreflightError err{};
    if (const auto st = detail::BuildBurstWorkcellRuntime(ctx, rt, err); st != BurstPreflightStatus::OK)
        return reject(err.stage, st, first_sp, err.code.c_str(), err.detail);
    const robotcore::safety::SafetyConfig& sc_tool = rt.sc_tool;
    out.evidence.singularity_check_enabled = IsSingularityCheckEnabled(sc_tool);
    const double dt = rt.dt;
    for (int j = 0; j < nj; ++j) {
        const auto u = static_cast<std::size_t>(j);
        if (ctx.start_q11[u] < sc_tool.q_min[u] - 1.0e-6 || ctx.start_q11[u] > sc_tool.q_max[u] + 1.0e-6)
            return reject(BurstPreflightStage::P1_IK_AND_WEAVE, BurstPreflightStatus::IK_UNREACHABLE_OR_DISCONTINUOUS, first_sp, "START_Q_OUT_OF_LIMITS", "start_q_exceeds_joint_bounds");
    }

    std::vector<int16_t> sw_indices(burst_segments.size(), static_cast<int16_t>(-1));
    int16_t next_sw_idx = 0;
    for (std::size_t i = 0; i < burst_segments.size(); ++i) {
        const auto& seg = burst_segments[i];
        if (seg.has_weave) {
            if (IsJointPrimitive(seg.kind) || seg.kind == MotionPrimitiveKind::SLIN || seg.use_rtcp)
                return reject(BurstPreflightStage::P1_IK_AND_WEAVE, BurstPreflightStatus::WEAVE_FORBIDDEN_ON_SPLINE_OR_RTCP, seg.span, "WEAVE_FORBIDDEN_ON_SPLINE_OR_RTCP", "weave_forbidden_on_ptp_spline_or_rtcp");
            if (welding::ValidateWeaveConfig(seg.weave, std::max(1.0, seg.speed_mm_s * ctx.payload_velocity_scale), sc_tool, ctx.is_t1_mode) != welding::WeldStatus::OK)
                return reject(BurstPreflightStage::P1_IK_AND_WEAVE, BurstPreflightStatus::WEAVE_FORBIDDEN_ON_SPLINE_OR_RTCP, seg.span, "INVALID_WEAVE_CONFIG", "weave_validation_failed");
            if (seg.c_dis_mm > 0.0) out.weave_cdis_suppressed_exact_stop = true;
        }
        const bool is_ptp = IsJointPrimitive(seg.kind) || (seg.space == TargetSpaceKind::JOINT_RAD && seg.kind != MotionPrimitiveKind::SLIN && seg.kind != MotionPrimitiveKind::CIRC && !seg.has_weave);
        if (!std::isfinite(seg.c_dis_mm) || seg.c_dis_mm < 0.0 || !std::isfinite(seg.speed_mm_s) || !std::isfinite(seg.vel_scale) ||
            (!is_ptp && seg.speed_mm_s < 0.5) || (is_ptp && (seg.vel_scale < 0.01 || seg.vel_scale > 1.0)))
            return reject(BurstPreflightStage::P2_VELOCITY_AND_T1, BurstPreflightStatus::VELOCITY_OR_T1_EXCEEDED, seg.span, "INVALID_SEGMENT_SPEED", "non_positive_or_invalid_speed");
        if (ctx.is_t1_mode && ((!is_ptp && seg.speed_mm_s * ctx.payload_velocity_scale > 250.0 + 1.0e-9) ||
                               (is_ptp && seg.vel_scale * ctx.payload_velocity_scale > jobs::MotionSimRunner::kManualT1MaxScale + 1.0e-9)))
            return reject(BurstPreflightStage::P2_VELOCITY_AND_T1, BurstPreflightStatus::VELOCITY_OR_T1_EXCEEDED, seg.span, "T1_SPEED_LIMIT_EXCEEDED", "exceeds_iso10218_t1_cap");
        if (seg.kind == MotionPrimitiveKind::ARC_SWITCH) { if (next_sw_idx == std::numeric_limits<int16_t>::max()) return reject(BurstPreflightStage::P2_VELOCITY_AND_T1, BurstPreflightStatus::VELOCITY_OR_T1_EXCEEDED, seg.span, "ARC_SWITCH_LIMIT_EXCEEDED", "too_many_arc_switches"); sw_indices[i] = next_sw_idx++; }
    }

    std::vector<uint8_t> sample_rtcp;
    if (const auto st = detail::GenerateBurstSamples(ctx, rt, burst_segments, sw_indices, out.samples, sample_rtcp, err); st != BurstPreflightStatus::OK)
        return reject(err.stage, st, err.span, err.code.c_str(), err.detail, err.conflict_out_mask64);
    if (out.samples.empty()) return reject(BurstPreflightStage::P1_IK_AND_WEAVE, BurstPreflightStatus::EMPTY_BURST, first_sp, "EMPTY_BURST", "no_trajectory_samples");

    auto capture_failed_sample = [&](std::size_t idx) noexcept {
        if (idx >= out.samples.size()) return;
        out.evidence.has_failed_sample = true;
        out.evidence.failed_sample_index = static_cast<uint64_t>(idx);
        out.evidence.failed_sample_path_s_mm = std::isfinite(out.samples[idx].path_s_mm) ? CleanZero(out.samples[idx].path_s_mm) : 0.0;
        for (int j = 0; j < 11; ++j) {
            const double qv = out.samples[idx].q_rad[j];
            out.evidence.failed_sample_q11[static_cast<std::size_t>(j)] = (j < nj && std::isfinite(qv)) ? CleanZero(qv) : 0.0;
        }
    };

    std::vector<std::array<double, 11>> q_vec(out.samples.size());
    const bool dyn_obb = (active_scene != nullptr && rt.has_dynamic_pos && HasDynamicObstacles(*active_scene));
    planning::ValidatedSceneView dyn_scene{}; if (dyn_obb) dyn_scene = *active_scene;
    double min_clr = std::numeric_limits<double>::infinity();
    bool any_clr = false, all_clr = true;
    for (std::size_t i = 0; i < out.samples.size(); ++i) {
        for (int j = 0; j < nj; ++j) q_vec[i][static_cast<std::size_t>(j)] = out.samples[i].q_rad[j];
        if (active_scene != nullptr) {
            if (dyn_obb && !detail::TransformSceneForPositionerPose(rt, q_vec[i], *active_scene, dyn_scene)) {
                out.evidence.has_collision_report = true;
                out.evidence.collision = {planning::CollisionVerdict::INVALID_INPUT, "positioner_fk", i, -1, 0.0};
                out.evidence.has_clearance = false; out.evidence.clearance_complete = false;
                out.evidence.clearance_scope = DiagnosticClearanceScope::NOT_COMPUTED;
                out.evidence.total_samples_checked = static_cast<uint64_t>(i + 1u);
                capture_failed_sample(i);
                return reject(BurstPreflightStage::P4_COLLISION, BurstPreflightStatus::COLLISION_REJECTED, out.samples[i].span, "DYNAMIC_OBB_FK_FAILED", "positioner_fk_failed");
            }
            auto cr = planning::CheckPoseCollisionFree11(ctx.pkg, ctx.active_tool, q_vec[i], dyn_obb ? dyn_scene : *active_scene, scene_now_ns, ctx.col_cfg, (out.samples[i].span.flags & kSpanFlagInsideSeam) != 0u);
            cr.segment_index = i;
            const bool cr_clr_valid = std::isfinite(cr.min_clearance_mm) && std::fabs(cr.min_clearance_mm) < kClearanceSentinelLimitMm;
            if (cr.verdict != planning::CollisionVerdict::CLEAR) {
                const bool confirmed_hit = (cr.verdict == planning::CollisionVerdict::OBB_COLLISION ||
                                            cr.verdict == planning::CollisionVerdict::FLOOR_COLLISION ||
                                            cr.verdict == planning::CollisionVerdict::SELF_COLLISION);
                if (confirmed_hit && cr_clr_valid && cr.min_clearance_mm < 0.0) {
                    const double eff_clr = CleanZero(any_clr ? std::min(min_clr, cr.min_clearance_mm) : cr.min_clearance_mm);
                    cr.min_clearance_mm = eff_clr;
                    out.evidence.has_clearance = true; out.evidence.min_clearance_mm = eff_clr;
                    out.evidence.clearance_complete = false; out.evidence.clearance_scope = DiagnosticClearanceScope::CHECKED_PREFIX;
                } else {
                    cr.min_clearance_mm = 0.0;
                    out.evidence.has_clearance = false; out.evidence.min_clearance_mm = 0.0;
                    out.evidence.clearance_complete = false; out.evidence.clearance_scope = DiagnosticClearanceScope::NOT_COMPUTED;
                }
                out.evidence.has_collision_report = true; out.evidence.collision = cr;
                out.evidence.total_samples_checked = static_cast<uint64_t>(i + 1u);
                capture_failed_sample(i);
                return reject(BurstPreflightStage::P4_COLLISION, BurstPreflightStatus::COLLISION_REJECTED, out.samples[i].span, "COLLISION_REJECTED", planning::ToString(cr.verdict));
            }
            if (cr_clr_valid) { min_clr = any_clr ? std::min(min_clr, cr.min_clearance_mm) : cr.min_clearance_mm; any_clr = true; } else { all_clr = false; }
        }
    }
    if (active_scene != nullptr) {
        out.evidence.has_collision_report = true;
        out.evidence.total_samples_checked = static_cast<uint64_t>(out.samples.size());
        if (any_clr && all_clr && std::isfinite(min_clr) && min_clr >= 0.0 && min_clr < kClearanceSentinelLimitMm) {
            const double clean_clr = CleanZero(min_clr);
            out.evidence.collision = {planning::CollisionVerdict::CLEAR, "", 0u, -1, clean_clr};
            out.evidence.has_clearance = true; out.evidence.min_clearance_mm = clean_clr;
            out.evidence.clearance_complete = true; out.evidence.clearance_scope = DiagnosticClearanceScope::FULL_TRAJECTORY;
        } else {
            out.evidence.collision = {planning::CollisionVerdict::CLEAR, "", 0u, -1, 0.0};
            out.evidence.has_clearance = false; out.evidence.min_clearance_mm = 0.0;
            out.evidence.clearance_complete = false; out.evidence.clearance_scope = DiagnosticClearanceScope::NOT_COMPUTED;
        }
    }
    std::array<double, 11> start_q_zero = ctx.start_q11;
    for (int j = nj; j < 11; ++j) start_q_zero[static_cast<std::size_t>(j)] = 0.0;
    if (ctx.optional_zones != nullptr) {
        out.evidence.zones_configured = true;
        const auto zr = planning::CheckTrajectoryWorkspaceZones(sc_tool, ctx.active_tool, *ctx.optional_zones, q_vec, &start_q_zero, planning::OptionalNdofChainPtr(ctx.pkg));
        out.evidence.has_zone_report = true; out.evidence.zone = zr;
        if (zr.verdict != robotcore::safety::ZoneVerdict::CLEAR) {
            const bool has_step = (zr.verdict == robotcore::safety::ZoneVerdict::CARTESIAN_ZONE_VIOLATION ||
                                   zr.verdict == robotcore::safety::ZoneVerdict::AXIS_ZONE_VIOLATION);
            const std::size_t idx = has_step ? std::min(out.samples.size() - 1u, zr.violating_step) : 0u;
            out.evidence.total_samples_checked = has_step ? static_cast<uint64_t>(idx + 1u) : static_cast<uint64_t>(out.samples.size());
            if (has_step) capture_failed_sample(idx);
            return reject(BurstPreflightStage::P5_WORKSPACE_ZONES, BurstPreflightStatus::WORKSPACE_ZONE_REJECTED, out.samples[idx].span, "WORKSPACE_ZONE_REJECTED", robotcore::safety::ToString(zr.verdict));
        }
    }

    const robotcore::safety::SafetyShield shield(sc_tool, planning::BuildPackageSafetyModel(ctx.pkg));
    std::array<double, 11> prev_q = start_q_zero, prev_qd{}; Vec3 prev_b{}, prev_w{};
    bool prev_rtcp = !sample_rtcp.empty() && (sample_rtcp[0] != 0u);
    if (!detail::ComputeBaseAndWpPositionsRt(rt, prev_q, prev_rtcp, prev_b, prev_w)) {
        out.evidence.total_samples_checked = 1ULL; capture_failed_sample(0u);
        return reject(BurstPreflightStage::P6_SAFETY_SHIELD_DRY_RUN, BurstPreflightStatus::IK_UNREACHABLE_OR_DISCONTINUOUS, out.samples.front().span, "FK_FAILED", "tcp_pose_fk_failed");
    }
    uint64_t ts_ns = 1000000ULL;
    for (std::size_t i = 0; i < out.samples.size(); ++i) {
        ts_ns += sc_tool.cycle_ns;
        robotcore::safety::SafetyInput sin{}; sin.estop_active = false; sin.timestamp_ns = sin.last_feedback_ns = sin.command_ts_ns = ts_ns; sin.current_q = prev_q; sin.current_qd = prev_qd;
        for (int j = 0; j < nj; ++j) { const auto u = static_cast<std::size_t>(j); sin.target_q[u] = out.samples[i].q_rad[j]; sin.target_qd[u] = (sin.target_q[u] - prev_q[u]) / dt; }
        const auto sv = shield.Verify(sin);
        if (sv.verdict != robotcore::safety::Verdict::ACCEPT) {
            out.shield_violation_code = static_cast<uint16_t>(sv.primary_violation);
            out.evidence.has_shield_run = true; out.evidence.shield_verdict = sv.verdict;
            out.evidence.total_samples_checked = static_cast<uint64_t>(i + 1u);
            capture_failed_sample(i);
            return reject(BurstPreflightStage::P6_SAFETY_SHIELD_DRY_RUN, BurstPreflightStatus::SAFETY_SHIELD_REJECTED,
                          out.samples[i].span, "SAFETY_SHIELD_REJECTED", robotcore::safety::ToString(sv.primary_violation));
        }
        const bool cur_rtcp = sample_rtcp[i] != 0u;
        if (cur_rtcp != prev_rtcp) {
            if (!detail::ComputeBaseAndWpPositionsRt(rt, prev_q, cur_rtcp, prev_b, prev_w)) {
                out.evidence.total_samples_checked = static_cast<uint64_t>(i + 1u); capture_failed_sample(i);
                return reject(BurstPreflightStage::P6_SAFETY_SHIELD_DRY_RUN, BurstPreflightStatus::IK_UNREACHABLE_OR_DISCONTINUOUS, out.samples[i].span, "FK_FAILED", "tcp_pose_fk_failed");
            }
            prev_rtcp = cur_rtcp;
        }
        Vec3 cur_b{}, cur_w{};
        if (!detail::ComputeBaseAndWpPositionsRt(rt, sv.clamped_q, cur_rtcp, cur_b, cur_w)) {
            out.evidence.total_samples_checked = static_cast<uint64_t>(i + 1u); capture_failed_sample(i);
            return reject(BurstPreflightStage::P6_SAFETY_SHIELD_DRY_RUN, BurstPreflightStatus::IK_UNREACHABLE_OR_DISCONTINUOUS, out.samples[i].span, "FK_FAILED", "tcp_pose_fk_failed");
        }
        const double v_b = Norm3({cur_b[0] - prev_b[0], cur_b[1] - prev_b[1], cur_b[2] - prev_b[2]}) / dt;
        const double v_w = cur_rtcp ? (Norm3({cur_w[0] - prev_w[0], cur_w[1] - prev_w[1], cur_w[2] - prev_w[2]}) / dt) : v_b;
        const bool v_ok = std::isfinite(v_b) && std::isfinite(v_w);
        const double v_tcp = v_ok ? std::max(v_b, v_w) : std::numeric_limits<double>::quiet_NaN();
        if (v_ok && v_tcp >= 0.0) { out.max_tcp_speed_mm_s = CleanZero(std::max(out.max_tcp_speed_mm_s, v_tcp)); out.evidence.has_observed_tcp_speed = true; }
        if (ctx.is_t1_mode && (!v_ok || v_tcp > 250.0 + 1.0e-3)) {
            out.evidence.total_samples_checked = static_cast<uint64_t>(i + 1u); capture_failed_sample(i);
            return reject(BurstPreflightStage::P2_VELOCITY_AND_T1, BurstPreflightStatus::VELOCITY_OR_T1_EXCEEDED, out.samples[i].span, "T1_TCP_SPEED_EXCEEDED", "tcp_speed_exceeds_250_mm_s");
        }
        prev_b = cur_b; prev_w = cur_w;
        prev_q = sv.clamped_q; prev_qd = sv.clamped_qd;
    }
    out.evidence.has_shield_run = true; out.evidence.shield_verdict = robotcore::safety::Verdict::ACCEPT;
    out.evidence.total_samples_checked = static_cast<uint64_t>(out.samples.size());
    out.status = BurstPreflightStatus::OK; out.failed_stage = BurstPreflightStage::NONE;
    out.is_t1_compatible = (out.max_tcp_speed_mm_s <= 250.0 + 1.0e-3);
    out.diagnostic_code = out.weave_cdis_suppressed_exact_stop ? "WEAVE_CDIS_SUPPRESSED_EXACT_STOP" : "OK";
    return BurstPreflightStatus::OK;
}
}  // namespace robotcontroller::exec

// Non-RT Post-Approval Workpiece Pose Drift Reverification & Structural Drift Classifier (AI-TEACH-01-CF08C, R3).
// D2-A: Enforces §1.a.6 & G5-03/G5-04: separates structural/calibration/recipe/fixture/clamp drift (INVALIDATED_DRIFT)
// from valid pose drift inside approved envelope, shifts IR + workpiece OBBs (fixtures/clamps fixed), reruns full
// 6-stage T1 preflight + continuity + branch-flip checks, and seals a new execution artifact bound to observation_revision.
#include "robotcontroller/exec/TeachingTraceReplay.hpp"
#include "robotcontroller/adapters/WeldJobAdapter.hpp"
#include "robotcontroller/exec/BurstPreflightPipeline.hpp"
#include "robotcontroller/exec/SemanticSkillFlowResolver.hpp"
#include "robotcontroller/exec/TeachingIdempotencyStore.hpp"
#include "robotcontroller/exec/TeachingPreviewContext.hpp"
#include "robotcontroller/planning/ApprovedSkillTemplateRegistry.hpp"
#include "robotcontroller/planning/CellSafetyPayloadAndBundle.hpp"
#include "robotcontroller/planning/NdofCellSupport.hpp"
#include "robotcontroller/planning/TeachingSkillCatalog.hpp"
#include "robotcontroller/planning/TeachingTransactionJournal.hpp"
#include "robotcontroller/planning/TeachingWorldSnapshot.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <functional>
#include <limits>
#include <string>
#include <string_view>
#include <utility>
#include <vector>
namespace robotcontroller::exec {
namespace detail {
TeachingPreviewArtifactHandle BuildPassPreviewArtifact(std::string_view op_id, const TeachingPreviewContext& ctx, const LoweredTeachingProgram& prog, const BurstPreflightResult& agg, const planning::TeachingEnvelopeReport& env_rep, const std::vector<TeachingSimulationTimelineMarker>& markers, const planning::TeachingCalibrationHashInput* opt_calib, const planning::TeachingVerificationPolicyExtras& pex, const planning::TeachingExecutionPins& pre_pins, const planning::TeachingExecutionPins* opt_exp_pins) noexcept;
TeachingOperationStatus CheckCallerBasicAndActionCapability(const TeachingOperationCaller& c, TeachingOperationAction a, std::string& det) noexcept; TeachingOperationStatus CheckCallerMatchesLive(const TeachingOperationCaller& c, const planning::TeachingApprovalLiveSnapshot& live, std::string& det) noexcept; TeachingOperationStatus MapApprovalStatus(planning::TeachingApprovalStatus st) noexcept;
planning::TeachingApprovalStatus VerifyStartSimulationPermissions(const TeachingPreviewArtifact& art, std::string_view approval_id, std::string_view expected_preview_hash, const planning::TeachingApprovalLiveSnapshot& live, planning::TeachingApprovalTransactionManager& approval_mgr, planning::TeachingTransactionJournal* journal, planning::TeachingApprovalTransaction& out_live_tx, planning::TeachingInvalidationReason& out_inv_reason, bool& out_should_invalidate, std::string& out_det) noexcept;
bool ExtractVerifiedReplaySampleView(const TeachingPreviewArtifact& art, std::size_t idx, TeachingReplaySampleView& out_smp) noexcept;
}  // namespace detail
namespace {
constexpr double kRadToDeg = 180.0 / 3.14159265358979323846, kMaxBranchFlipRad = 1.8, kClearanceSentinelMm = 1.0e9, kIsoT1LimitMmS = 250.0;
constexpr double kEnvTolMm = 1.0e-7, kEnvTolDeg = 1.0e-7, kSe3ReconTol = 1.0e-6, kFixedObbTol = 1.0e-12, kShiftCenterTolMm = 1.0e-4, kShiftRotTol = 1.0e-6;
inline double Cz(double v) noexcept { return (v == 0.0) ? 0.0 : v; }
void SetDet(std::string* d, std::string_view m) noexcept { if (d != nullptr) { try { d->assign(m.data(), m.size()); } catch (...) {} } }
template <typename T> bool AliasesObj(const std::string* p, const T& o) noexcept { return p != nullptr && std::less_equal<const void*>{}(&o, p) && std::less<const void*>{}(p, reinterpret_cast<const char*>(&o) + sizeof(T)); }
bool IsSafeSpanId(const SourceSpanPod& sp, std::string& out_id) {
    std::size_t n = 0u; while (n < sizeof(sp.node_id) && sp.node_id[n] != '\0') { ++n; }
    if (n >= sizeof(sp.node_id)) { return false; }
    const std::string_view sv(sp.node_id, n); if (!sv.empty() && (!planning::IsSafeTeachingApprovalId(sv) || sv.find('.') != std::string_view::npos)) { return false; }
    out_id.assign(sv.data(), sv.size()); return true;
}
std::array<double, 16> MakeSe3(const std::array<double, 3>& xyz, const std::array<double, 3>& rpy) noexcept {
    const double cr = std::cos(rpy[0]), sr = std::sin(rpy[0]), cp = std::cos(rpy[1]), sp = std::sin(rpy[1]), cy = std::cos(rpy[2]), sy = std::sin(rpy[2]);
    return {Cz(cy * cp), Cz(cy * sp * sr - sy * cr), Cz(cy * sp * cr + sy * sr), Cz(xyz[0]), Cz(sy * cp), Cz(sy * sp * sr + cy * cr), Cz(sy * sp * cr - cy * sr), Cz(xyz[1]), Cz(-sp), Cz(cp * sr), Cz(cp * cr), Cz(xyz[2]), 0.0, 0.0, 0.0, 1.0};
}
std::array<double, 16> MulSe3(const std::array<double, 16>& a, const std::array<double, 16>& b) noexcept {
    std::array<double, 16> c{}; for (std::size_t r = 0u; r < 4u; ++r) for (std::size_t k = 0u; k < 4u; ++k) for (std::size_t j = 0u; j < 4u; ++j) c[r * 4u + j] += a[r * 4u + k] * b[k * 4u + j];
    for (std::size_t i = 0u; i < 12u; ++i) { c[i] = Cz(c[i]); } return c[12] = c[13] = c[14] = 0.0, c[15] = 1.0, c;
}
bool IsValidBottomRow(const std::array<double, 16>& m) noexcept {
    for (double v : m) { if (!std::isfinite(v)) { return false; } }
    return std::fabs(m[12]) <= 1.0e-12 && std::fabs(m[13]) <= 1.0e-12 && std::fabs(m[14]) <= 1.0e-12 && std::fabs(m[15] - 1.0) <= 1.0e-12;
}
bool ExtractLocalDeltaXyzRpy(const std::array<double, 16>& d_tf, std::array<double, 3>& out_xyz_mm, std::array<double, 3>& out_rpy_rad) noexcept {
    if (!IsValidBottomRow(d_tf)) { return false; }
    out_xyz_mm = {Cz(d_tf[3]), Cz(d_tf[7]), Cz(d_tf[11])};
    const double cp = std::hypot(d_tf[0], d_tf[4]), cp_r = std::hypot(d_tf[9], d_tf[10]), pitch = Cz(std::atan2(-d_tf[8], cp));
    const double roll = (cp > 1.0e-6 && cp_r > 1.0e-6) ? Cz(std::atan2(d_tf[9], d_tf[10])) : 0.0, yaw = (cp > 1.0e-6 && cp_r > 1.0e-6) ? Cz(std::atan2(d_tf[4], d_tf[0])) : Cz(std::atan2(-d_tf[1], d_tf[5]));
    out_rpy_rad = {roll, pitch, yaw}; const auto recon = MakeSe3(out_xyz_mm, out_rpy_rad);
    for (std::size_t i = 0u; i < 16u; ++i) { if (!std::isfinite(recon[i]) || !(std::fabs(recon[i] - d_tf[i]) <= kSe3ReconTol)) { return false; } }
    return true;
}
bool IsFrameInSubtree(const planning::TeachingWorldSnapshot& w, std::string_view fid, std::string_view root_fid) noexcept {
    std::string_view cur = fid;
    for (std::size_t h = 0u; h <= w.frames.size(); ++h) {
        if (cur == root_fid) { return true; } if (cur == "base") { return false; }
        const planning::TeachingWorldFrame* fr = nullptr; for (const auto& cand : w.frames) { if (cand.frame_id == cur) { fr = &cand; break; } }
        if (fr == nullptr) { return false; } cur = fr->parent_id;
    }
    return false;
}
bool VerifyObservedWorldFixedAndShiftedObbs(const planning::TeachingWorldSnapshot& nom, const planning::TeachingWorldSnapshot& obs_w, std::string_view wp_fid, const std::array<double, 16>& ts) noexcept {
    if (obs_w.world_id != nom.world_id || obs_w.world_kind != nom.world_kind || obs_w.clock_domain != nom.clock_domain || obs_w.revision != nom.revision || obs_w.calibration_revision != nom.calibration_revision || obs_w.obstacles.size() != nom.obstacles.size() || obs_w.collision_view.obstacles_base.size() != nom.obstacles.size() || nom.collision_view.obstacles_base.size() != nom.obstacles.size()) { return false; }
    for (std::size_t i = 0u; i < nom.obstacles.size(); ++i) {
        const auto &nb = nom.collision_view.obstacles_base[i], &ob = obs_w.collision_view.obstacles_base[i];
        if (obs_w.obstacles[i].obstacle_id != nom.obstacles[i].obstacle_id || ob.obstacle_id != nb.obstacle_id || ob.kind != nb.kind) { return false; }
        for (std::size_t k = 0u; k < 3u; ++k) { if (!(std::fabs(ob.half_extents_mm[k] - nb.half_extents_mm[k]) <= kFixedObbTol)) { return false; } }
        if (!IsFrameInSubtree(nom, nom.obstacles[i].frame_id, wp_fid)) {
            for (std::size_t k = 0u; k < 3u; ++k) { if (!(std::fabs(ob.center_base_mm[k] - nb.center_base_mm[k]) <= kFixedObbTol)) { return false; } }
            for (std::size_t k = 0u; k < 9u; ++k) { if (!(std::fabs(ob.rot_base_from_local[k] - nb.rot_base_from_local[k]) <= kFixedObbTol)) { return false; } }
        } else {
            for (std::size_t r = 0u; r < 3u; ++r) {
                const double ec = ts[4u * r + 3u] + ts[4u * r] * nb.center_base_mm[0] + ts[4u * r + 1u] * nb.center_base_mm[1] + ts[4u * r + 2u] * nb.center_base_mm[2];
                if (!(std::fabs(ob.center_base_mm[r] - ec) <= kShiftCenterTolMm)) { return false; }
                for (std::size_t c = 0u; c < 3u; ++c) { const double er = ts[4u * r] * nb.rot_base_from_local[c] + ts[4u * r + 1u] * nb.rot_base_from_local[3u + c] + ts[4u * r + 2u] * nb.rot_base_from_local[6u + c]; if (!(std::fabs(ob.rot_base_from_local[3u * r + c] - er) <= kShiftRotTol)) { return false; } }
            }
        }
    }
    return true;
}
planning::CollisionCheckConfig ToColCfg(const TeachingPreviewCollisionPolicy& p) noexcept {
    planning::CollisionCheckConfig c{}; c.floor_z_mm = Cz(p.floor_z_mm); c.safety_margin_mm = Cz(p.safety_margin_mm); c.workpiece_torch_clearance_mm = Cz(p.workpiece_torch_clearance_mm);
    c.max_scene_age_ns = p.max_scene_age_ns; c.substeps_per_segment = p.substeps_per_segment; c.max_tcp_substep_mm = Cz(p.max_tcp_substep_mm);
    for (std::size_t i = 0u; i < 11u; ++i) { c.capsule_radii.link_radii_mm[i] = Cz(p.link_radii_mm[i]); }
    c.capsule_radii.link_count = p.link_count; c.capsule_radii.track_radius_mm = Cz(p.track_radius_mm); c.capsule_radii.flange_radius_mm = Cz(p.flange_radius_mm);
    c.capsule_radii.torch_radius_mm = Cz(p.torch_radius_mm); c.capsule_radii.has_explicit_radii = p.has_explicit_radii; return c;
}
jobs::ToolFrameSnapshot ToToolSnap(const TeachingPreviewToolFrame& t) { return {t.tcp_id, t.frame_id, {Cz(t.tcp_xyz_mm[0]), Cz(t.tcp_xyz_mm[1]), Cz(t.tcp_xyz_mm[2])}, {Cz(t.tcp_rpy_rad[0]), Cz(t.tcp_rpy_rad[1]), Cz(t.tcp_rpy_rad[2])}}; }
bool SameWeldBarriers(const BurstProgramIr& a, const BurstProgramIr& b) noexcept {
    if (!b.isr_subroutines.empty() || b.blocks.size() != a.blocks.size()) { return false; }
    for (std::size_t i = 0u; i < a.blocks.size(); ++i) {
        if (a.blocks[i].kind != b.blocks[i].kind) { return false; }
        if (a.blocks[i].kind == IrBlockKind::WELD_BARRIER && (a.blocks[i].weld.op != b.blocks[i].weld.op || a.blocks[i].weld.recipe_id != b.blocks[i].weld.recipe_id || a.blocks[i].weld.has_inline_recipe != b.blocks[i].weld.has_inline_recipe)) { return false; }
        if (a.blocks[i].kind == IrBlockKind::MOTION_BURST && a.blocks[i].motion_segments.size() != b.blocks[i].motion_segments.size()) { return false; }
    }
    return true;
}
bool HasPassEvidence(const BurstPreflightResult& pf) noexcept {
    return !pf.samples.empty() && !pf.evidence.has_failed_sample && pf.conflict_out_mask64 == 0ULL && pf.shield_violation_code == 0u &&
           pf.evidence.has_collision_report && pf.evidence.collision.verdict == planning::CollisionVerdict::CLEAR && pf.evidence.has_clearance && pf.evidence.clearance_complete &&
           pf.evidence.clearance_scope == DiagnosticClearanceScope::FULL_TRAJECTORY && std::isfinite(pf.evidence.min_clearance_mm) && pf.evidence.min_clearance_mm >= 0.0 && pf.evidence.min_clearance_mm < kClearanceSentinelMm &&
           pf.evidence.has_zone_report && pf.evidence.zone.verdict == robotcore::safety::ZoneVerdict::CLEAR && pf.evidence.has_shield_run && pf.evidence.shield_verdict == robotcore::safety::Verdict::ACCEPT &&
           pf.evidence.singularity_check_enabled && pf.evidence.has_observed_tcp_speed && std::isfinite(pf.max_tcp_speed_mm_s) && pf.max_tcp_speed_mm_s >= 0.0 && pf.max_tcp_speed_mm_s <= kIsoT1LimitMmS && pf.is_t1_compatible;
}
using BurstCkpts5 = std::array<std::array<double, 11>, 5>;
bool CheckBoundaryAndCkpts(const robotcore::config::RobotPackage& pkg, uint16_t pmask, const std::array<double, 11>& prev_q, const std::vector<BurstTrajectorySamplePod>& smps, bool rec_nom, std::size_t b_idx, std::vector<BurstCkpts5>& nom_ck, std::array<double, 11>& next_q, const char*& err) {
    if (smps.empty()) { err = "empty_reverified_burst_samples"; return false; }
    const auto& sc = pkg.safety; const int nj = sc.num_joints; const double dt = (sc.cycle_ns > 0ULL) ? (static_cast<double>(sc.cycle_ns) * 1.0e-9) : 0.0;
    if (!std::isfinite(dt) || dt <= 0.0) { err = "invalid_cycle_ns"; return false; }
    const auto &qf = smps.front().q_rad, &ql = smps.back().q_rad;
    for (int j = 0; j < 11; ++j) {
        const auto u = static_cast<std::size_t>(j);
        if (!std::isfinite(qf[u]) || !std::isfinite(ql[u])) { err = "non_finite_boundary_joint"; return false; }
        if (j >= nj) { if (!(std::fabs(qf[u]) <= 1.0e-9) || !(std::fabs(ql[u]) <= 1.0e-9)) { err = "inactive_tail_nonzero"; return false; } continue; }
        if (!std::isfinite(sc.q_min[u]) || !std::isfinite(sc.q_max[u]) || qf[u] < sc.q_min[u] - 1.0e-6 || qf[u] > sc.q_max[u] + 1.0e-6 || ql[u] < sc.q_min[u] - 1.0e-6 || ql[u] > sc.q_max[u] + 1.0e-6) { err = "boundary_joint_out_of_limits"; return false; }
        const double max_s = (std::isfinite(sc.qd_max[u]) && sc.qd_max[u] > 0.0) ? (sc.qd_max[u] * dt + 1.0e-5) : 0.0;
        if (!(std::fabs(qf[u] - prev_q[u]) <= max_s)) { err = "inter_burst_joint_jump"; return false; }
    }
    BurstCkpts5 ck{}; const std::size_t ns = smps.size(), idxs[5] = {0u, (ns - 1u) / 4u, (ns - 1u) / 2u, ((ns - 1u) * 3u) / 4u, ns - 1u};
    for (std::size_t c = 0u; c < 5u; ++c) for (int j = 0; j < nj; ++j) { const double qv = smps[idxs[c]].q_rad[static_cast<std::size_t>(j)]; if (!std::isfinite(qv)) { err = "non_finite_checkpoint"; return false; } ck[c][static_cast<std::size_t>(j)] = qv; }
    if (rec_nom) { nom_ck.push_back(ck); }
    else {
        if (b_idx >= nom_ck.size()) { err = "reverified_burst_count_mismatch"; return false; }
        for (std::size_t c = 0u; c < 5u; ++c) for (int j = 0; j < nj; ++j) if ((pmask & static_cast<uint16_t>(1u << j)) == 0u && !(std::fabs(ck[c][static_cast<std::size_t>(j)] - nom_ck[b_idx][c][static_cast<std::size_t>(j)]) <= kMaxBranchFlipRad)) { err = "branch_flip_at_observed_pose"; return false; }
    }
    for (int j = 0; j < 11; ++j) { next_q[static_cast<std::size_t>(j)] = (j < nj) ? Cz(ck[4][static_cast<std::size_t>(j)]) : 0.0; }
    return true;
}
struct GrantSealBuf {
    std::vector<uint8_t> b;
    void Raw(const void* p, std::size_t n) { const std::size_t o = b.size(); b.resize(o + n); if (n > 0u) { std::memcpy(b.data() + o, p, n); } }
    void U8(uint8_t v) { b.push_back(v); } void U32(uint32_t v) { const uint8_t d[4] = {uint8_t(v), uint8_t(v >> 8u), uint8_t(v >> 16u), uint8_t(v >> 24u)}; Raw(d, 4u); }
    void U64(uint64_t v) { uint8_t d[8]; for (unsigned i = 0u; i < 8u; ++i) { d[i] = uint8_t(v >> (8u * i)); } Raw(d, 8u); }
    void F64(double v) { const double z = std::isfinite(v) ? Cz(v) : 0.0; uint64_t bits = 0ULL; std::memcpy(&bits, &z, 8u); U8(std::isfinite(v) ? 1u : 0u); U64(bits); }
    void Str(std::string_view s) { U32(static_cast<uint32_t>(s.size())); if (!s.empty()) { Raw(s.data(), s.size()); } }
};
std::string ComputePoseGrantSeal(const TeachingPoseReverificationArtifact& a) {
    GrantSealBuf s; s.b.reserve(1536u); s.Str("cf08c-pose-grant/1");
    for (const std::string* sp : {&a.schema_version, &a.operation_id, &a.approval_id, &a.world_id, &a.draft_sha256, &a.approved_preview_hash, &a.approved_trajectory_digest_sha256, &a.reverified_preview_hash, &a.reverified_trajectory_digest_sha256, &a.pins.scene_geometry_hash, &a.pins.recipe_content_hash, &a.pins.robot_package_hash, &a.pins.skill_catalog_hash, &a.pins.verification_policy_hash, &a.pins.calibration_content_hash, &a.pins.execution_backend}) { s.Str(*sp); }
    s.Str(a.execution_artifact != nullptr ? std::string_view(a.execution_artifact->artifact_integrity_sha256) : std::string_view{});
    s.U64(a.world_revision); s.U64(a.nominal_calibration_revision); s.U64(a.observation_revision); s.U64(a.mastership_epoch); s.U64(a.daemon_boot_epoch);
    for (double v : a.nominal_T_base_workpiece) { s.F64(v); } for (double v : a.observed_T_base_workpiece) { s.F64(v); }
    for (double v : a.pose_delta_xyz_mm) { s.F64(v); } for (double v : a.pose_delta_rpy_deg) { s.F64(v); }
    s.F64(a.min_clearance_mm); s.F64(a.max_tcp_speed_mm_s); s.U64(static_cast<uint64_t>(a.sample_count)); s.U64(static_cast<uint64_t>(a.marker_count));
    return planning::ComputeSha256Hex(s.b.data(), s.b.size());
}
bool HasApprovedModelHash(const std::vector<std::string>& allow, std::string_view target) noexcept {
    if (allow.empty() || allow.size() > 16u || !planning::IsValidTeachingSha256Hex64(target)) { return false; }
    bool hit = false; for (const auto& h : allow) { if (!planning::IsValidTeachingSha256Hex64(h)) { return false; } if (h == target) { hit = true; } } return hit;
}
TeachingPoseReverifyStatus ValidateObservationProvenanceAndFreshness(const TeachingPreviewContext& ctx, const TeachingPoseObservation& obs, uint64_t prev_rev, const planning::SkillTemplateRecord* tpl, const char*& err) noexcept {
    if (obs.observation_revision == 0ULL || obs.observation_revision <= prev_rev) { err = "non_monotonic_observation_revision"; return TeachingPoseReverifyStatus::INVALID_ARGUMENT; }
    if (!planning::IsSafeTeachingApprovalId(obs.source_id)) { err = "invalid_observation_source_id"; return TeachingPoseReverifyStatus::OBSERVATION_PROVENANCE_INVALID; }
    if (obs.observed_ts_ns == 0ULL) { err = "observation_timestamp_zero"; return TeachingPoseReverifyStatus::OBSERVATION_STALE; }
    uint64_t age_cap = (obs.max_observation_age_ns > 0ULL && ctx.collision_policy.max_scene_age_ns > 0ULL) ? std::min(obs.max_observation_age_ns, ctx.collision_policy.max_scene_age_ns) : (obs.max_observation_age_ns > 0ULL ? obs.max_observation_age_ns : ctx.collision_policy.max_scene_age_ns);
    if (tpl != nullptr) { if (tpl->manifest.autonomy_limits.max_scene_age_ms == 0u) { err = "invalid_template_max_scene_age"; return TeachingPoseReverifyStatus::OBSERVATION_PROVENANCE_INVALID; } const uint64_t ta = static_cast<uint64_t>(tpl->manifest.autonomy_limits.max_scene_age_ms) * 1000000ULL; age_cap = (age_cap > 0ULL) ? std::min(age_cap, ta) : ta; }
    const bool fresh = (age_cap > 0ULL && obs.now_observation_ns > 0ULL && obs.now_observation_ns >= obs.observed_ts_ns && (obs.now_observation_ns - obs.observed_ts_ns) <= age_cap);
    if (obs.provenance_source == "SIM_FIXTURE") { return obs.clock_domain != "SIMULATION" ? (err = "sim_fixture_requires_simulation_clock", TeachingPoseReverifyStatus::OBSERVATION_PROVENANCE_INVALID) : (fresh ? TeachingPoseReverifyStatus::OK : (err = "sim_observation_stale_or_future", TeachingPoseReverifyStatus::OBSERVATION_STALE)); }
    if (obs.provenance_source != "CALIBRATED_SCAN" || obs.clock_domain != "MONOTONIC") { err = "unsupported_observation_provenance_or_clock"; return TeachingPoseReverifyStatus::OBSERVATION_PROVENANCE_INVALID; }
    double req_conf = obs.min_required_confidence, max_rms = obs.max_allowed_rms_mm;
    if (!std::isfinite(req_conf) || req_conf < kDefaultMinPoseScanConfidence || req_conf > 1.0 || (tpl != nullptr && (!std::isfinite(tpl->manifest.autonomy_limits.min_confidence) || tpl->manifest.autonomy_limits.min_confidence < kDefaultMinPoseScanConfidence || tpl->manifest.autonomy_limits.min_confidence > 1.0 || (req_conf = std::max(req_conf, tpl->manifest.autonomy_limits.min_confidence), false))) || !std::isfinite(obs.confidence) || obs.confidence < req_conf || obs.confidence > 1.0) { err = "scan_observation_confidence_below_policy"; return TeachingPoseReverifyStatus::OBSERVATION_PROVENANCE_INVALID; }
    if (!std::isfinite(max_rms) || max_rms <= 0.0 || max_rms > kDefaultMaxPoseIcpRmsMm || (tpl != nullptr && (!std::isfinite(tpl->manifest.autonomy_limits.max_icp_rms_mm) || tpl->manifest.autonomy_limits.max_icp_rms_mm <= 0.0 || tpl->manifest.autonomy_limits.max_icp_rms_mm > kDefaultMaxPoseIcpRmsMm || (max_rms = std::min(max_rms, tpl->manifest.autonomy_limits.max_icp_rms_mm), false))) || !std::isfinite(obs.rms_residual_mm) || obs.rms_residual_mm < 0.0 || obs.rms_residual_mm > max_rms) { err = "scan_observation_icp_rms_exceeded"; return TeachingPoseReverifyStatus::OBSERVATION_PROVENANCE_INVALID; }
    if (!HasApprovedModelHash(obs.approved_perception_model_hashes, obs.perception_model_sha256) || (tpl != nullptr && !HasApprovedModelHash(tpl->manifest.approved_perception_model_hashes, obs.perception_model_sha256))) { err = "perception_model_hash_not_in_approved_set"; return TeachingPoseReverifyStatus::OBSERVATION_PROVENANCE_INVALID; }
    return fresh ? TeachingPoseReverifyStatus::OK : (err = "calibrated_scan_observation_stale", TeachingPoseReverifyStatus::OBSERVATION_STALE);
}
}  // namespace
const char* ToString(TeachingPoseReverifyStatus status) noexcept {
    static constexpr const char* kNames[] = {"OK", "INVALID_ARGUMENT", "STRUCTURAL_OR_CALIBRATION_DRIFT", "OBSERVATION_PROVENANCE_INVALID", "OBSERVATION_STALE", "INVALID_OBSERVED_SE3", "POSE_OUTSIDE_ENVELOPE", "IR_SHIFT_OR_POLICY_REJECTED", "PREFLIGHT_VERIFICATION_REJECTED", "ARTIFACT_SEAL_FAILED"};
    return static_cast<std::size_t>(status) < 10u ? kNames[static_cast<std::size_t>(status)] : "ARTIFACT_SEAL_FAILED";
}
TeachingPoseReverifyStatus ReverifyTeachingApprovedPose(const TeachingPoseReverifyInput& input, TeachingPoseReverificationArtifact& out_artifact, std::string* out_detail) noexcept {
    std::string* sd = AliasesObj(out_detail, out_artifact) ? nullptr : out_detail;
    auto fail = [&](TeachingPoseReverifyStatus st, std::string_view m) noexcept { out_artifact = {}; SetDet(sd, m); return st; };
    try {
        const TeachingPoseReverifyInput in = input; out_artifact = {};
        if (!planning::IsSafeTeachingApprovalId(in.operation_id) || !in.approved_context || !in.lowered_program || !in.approved_artifact) { return fail(TeachingPoseReverifyStatus::INVALID_ARGUMENT, "null_or_invalid_reverify_input"); }
        const auto& ctx = *in.approved_context; const auto& prog = *in.lowered_program; const auto& nom_art = *in.approved_artifact; const auto& tx = in.approval; const auto& obs = in.observation;
        std::string det;
        if (!ctx.world || !ctx.catalog || !ctx.assets || !VerifyTeachingPreviewContextIntegrity(ctx, &det)) { return fail(TeachingPoseReverifyStatus::STRUCTURAL_OR_CALIBRATION_DRIFT, det.empty() ? "approved_context_integrity_failed" : det); }
        if (nom_art.outcome != TeachingPreviewOutcome::PASS || nom_art.sample_count == 0u || !planning::IsValidTeachingSha256Hex64(nom_art.artifact_integrity_sha256)) { return fail(TeachingPoseReverifyStatus::INVALID_ARGUMENT, "approved_artifact_invalid"); }
        if (tx.state != planning::TeachingApprovalState::APPROVED || !tx.challenge_consumed || !planning::IsSafeTeachingApprovalId(tx.approval_id) || !planning::IsSafeTeachingApprovalId(tx.audit_receipt_id) || tx.invalidation_reason != planning::TeachingInvalidationReason::NONE) { return fail(TeachingPoseReverifyStatus::INVALID_ARGUMENT, "approval_transaction_not_committed"); }
        if (in.operation_id != tx.operation_id || in.operation_id != nom_art.operation_id || tx.preview_hash != nom_art.preview_hash || tx.trajectory_digest_sha256 != nom_art.trajectory_digest_sha256 || tx.draft_sha256 != nom_art.draft_sha256 || tx.draft_sha256 != prog.draft_sha256 || tx.world_id != ctx.world->world_id || tx.world_revision != ctx.world->revision || planning::VerifyTeachingExecutionPinsMatch(tx.pins, nom_art.pins, &det) != planning::TeachingHashStatus::OK) { return fail(TeachingPoseReverifyStatus::STRUCTURAL_OR_CALIBRATION_DRIFT, "approval_artifact_context_binding_mismatch"); }
        if (obs.world_id != ctx.world->world_id || obs.base_world_revision != ctx.world->revision || obs.workpiece_frame_id != ctx.pins.workpiece_frame_id || obs.nominal_calibration_revision != ctx.world->calibration_revision || obs.nominal_calibration_revision != ctx.pins.sensor_calib_revision) { return fail(TeachingPoseReverifyStatus::STRUCTURAL_OR_CALIBRATION_DRIFT, "world_or_nominal_calibration_revision_drift"); }
        const auto* tpl = in.optional_template_record;
        if (tpl != nullptr && (tpl->manifest.schema_version != planning::kSkillTemplateSchemaV11 || !tpl->manifest.teaching_pins.has_value() || planning::VerifyTeachingExecutionPinsMatch(tx.pins, *tpl->manifest.teaching_pins, &det) != planning::TeachingHashStatus::OK)) { return fail(TeachingPoseReverifyStatus::STRUCTURAL_OR_CALIBRATION_DRIFT, "approved_template_record_drift"); }
        const char* perr = nullptr;
        if (const auto pst = ValidateObservationProvenanceAndFreshness(ctx, obs, in.previous_observation_revision, tpl, perr); pst != TeachingPoseReverifyStatus::OK) { return fail(pst, perr); }
        std::array<double, 16> inv_nom{}, inv_obs{}, obs_clean{}; double err_n = 1.0, err_o = 1.0;
        for (std::size_t i = 0u; i < 16u; ++i) { obs_clean[i] = Cz(obs.t_base_workpiece_observed[i]); }
        if (!IsValidBottomRow(obs_clean) || !adapters::VerifyRigidTransformAndInverse(ctx.nominal_T_base_workpiece, inv_nom, err_n) || !adapters::VerifyRigidTransformAndInverse(obs_clean, inv_obs, err_o)) { return fail(TeachingPoseReverifyStatus::INVALID_OBSERVED_SE3, "non_rigid_observed_workpiece_se3"); }
        std::array<double, 3> d_xyz{}, d_rpy_rad{}, d_rpy_deg{};
        if (!ExtractLocalDeltaXyzRpy(MulSe3(inv_nom, obs_clean), d_xyz, d_rpy_rad)) { return fail(TeachingPoseReverifyStatus::INVALID_OBSERVED_SE3, "improper_or_non_se3_pose_delta"); }
        for (std::size_t i = 0u; i < 3u; ++i) { d_rpy_deg[i] = Cz(d_rpy_rad[i] * kRadToDeg); }
        const auto& env = ctx.envelope; const auto* te = (tpl != nullptr) ? &tpl->manifest.allowed_pose_envelope : nullptr;
        const double dx_m = te ? std::min(env.dx_max_mm, te->dx_max_mm) : env.dx_max_mm, dy_m = te ? std::min(env.dy_max_mm, te->dy_max_mm) : env.dy_max_mm, dz_m = te ? std::min(env.dz_max_mm, te->dz_max_mm) : env.dz_max_mm;
        const double dr_m = te ? std::min(env.droll_max_deg, te->droll_max_deg) : env.droll_max_deg, dp_m = te ? std::min(env.dpitch_max_deg, te->dpitch_max_deg) : env.dpitch_max_deg, dyw_m = te ? std::min(env.dyaw_max_deg, te->dyaw_max_deg) : env.dyaw_max_deg;
        if (std::fabs(d_xyz[0]) > dx_m + kEnvTolMm || std::fabs(d_xyz[1]) > dy_m + kEnvTolMm || std::fabs(d_xyz[2]) > dz_m + kEnvTolMm || std::fabs(d_rpy_deg[0]) > dr_m + kEnvTolDeg || std::fabs(d_rpy_deg[1]) > dp_m + kEnvTolDeg || std::fabs(d_rpy_deg[2]) > dyw_m + kEnvTolDeg) { return fail(TeachingPoseReverifyStatus::POSE_OUTSIDE_ENVELOPE, "observed_workpiece_pose_outside_approved_envelope"); }
        if (!VerifyTeachingPreviewArtifactIntegrity(nom_art, &det)) { return fail(TeachingPoseReverifyStatus::INVALID_ARGUMENT, det.empty() ? "approved_artifact_invalid" : det); }
        if (!planning::VerifyTeachingWorldDigestIntegrity(*ctx.world) || !planning::VerifyTeachingSkillCatalogIntegrity(*ctx.catalog) || !planning::VerifyTeachingApprovedAssetsIntegrity(*ctx.assets) || planning::VerifyWorldAssetBindings(*ctx.world, *ctx.assets, &det) != planning::TeachingCatalogStatus::OK) { return fail(TeachingPoseReverifyStatus::STRUCTURAL_OR_CALIBRATION_DRIFT, "world_catalog_or_assets_integrity_drift"); }
        std::string draft_sha; planning::TeachingExecutionPins live_pins{};
        if (planning::ComputeTeachingDraftSha256(prog, *ctx.world, *ctx.catalog, *ctx.assets, draft_sha, nullptr, &det) != planning::TeachingHashStatus::OK || draft_sha != tx.draft_sha256) { return fail(TeachingPoseReverifyStatus::STRUCTURAL_OR_CALIBRATION_DRIFT, "structural_draft_sha256_drift"); }
        if (planning::BuildTeachingExecutionPins(ctx, prog.resolved_recipe_ids, live_pins, in.optional_calibration, in.policy_extras, &det) != planning::TeachingHashStatus::OK || live_pins.recipe_content_hash != prog.recipe_content_hash || planning::VerifyTeachingExecutionPinsMatch(tx.pins, live_pins, &det) != planning::TeachingHashStatus::OK || planning::VerifyTeachingExecutionPinsMatch(nom_art.pins, live_pins, &det) != planning::TeachingHashStatus::OK) { return fail(TeachingPoseReverifyStatus::STRUCTURAL_OR_CALIBRATION_DRIFT, "structural_execution_pins_drift"); }
        const auto t_shift = MulSe3(obs_clean, inv_nom);
        if (obs.optional_observed_world != nullptr) {
            std::string obs_geom_sha;
            if (!planning::VerifyTeachingWorldDigestIntegrity(*obs.optional_observed_world) || planning::ComputeTeachingSceneGeometryHash(*obs.optional_observed_world, *ctx.assets, ctx.pins.workpiece_frame_id, ctx.nominal_T_base_workpiece, obs_geom_sha, nullptr, &det) != planning::TeachingHashStatus::OK || obs_geom_sha != tx.pins.scene_geometry_hash || !VerifyObservedWorldFixedAndShiftedObbs(*ctx.world, *obs.optional_observed_world, ctx.pins.workpiece_frame_id, t_shift)) return fail(TeachingPoseReverifyStatus::STRUCTURAL_OR_CALIBRATION_DRIFT, "observed_world_structural_or_fixed_fixture_drift");
        }
        const auto tool_snap = ToToolSnap(ctx.tool); const auto col_cfg = ToColCfg(ctx.collision_policy);
        RestrictedIrReport nom_ir_rep{}, sh_ir_rep{}; BurstProgramIr sh_ir{};
        if (ValidateTeachingRestrictedIr(prog.burst_ir, ctx, &prog.source_map, nom_ir_rep) != RestrictedIrStatus::OK || !planning::ApplyWorkpiecePoseShiftToIr(prog.burst_ir, ctx.package, tool_snap, ctx.nominal_T_base_workpiece, obs_clean, sh_ir) || !SameWeldBarriers(prog.burst_ir, sh_ir) || ValidateTeachingRestrictedIr(sh_ir, ctx, &prog.source_map, sh_ir_rep) != RestrictedIrStatus::OK) return fail(TeachingPoseReverifyStatus::IR_SHIFT_OR_POLICY_REJECTED, "shifted_ir_restricted_validation_failed");
        const planning::TeachingWorldValidationPolicy wpol{true, ctx.pins.require_fixture, ctx.pins.require_clamp, 0.0, ctx.pins.required_object_ids};
        planning::TeachingWorldHandle sh_world{};
        if (!planning::BuildShiftedTeachingCornerWorld(*ctx.world, ctx.pins.workpiece_frame_id, ctx.nominal_T_base_workpiece, obs_clean, wpol, sh_world, &det) || !sh_world) { return fail(TeachingPoseReverifyStatus::STRUCTURAL_OR_CALIBRATION_DRIFT, det.empty() ? "shifted_world_build_failed" : det); }
        const planning::TeachingWorldRuntimeCheck nom_wchk{true, ctx.pins.require_fixture, ctx.pins.require_clamp, ctx.now_monotonic_ns, ctx.max_world_age_ns, ctx.world->revision, ctx.world->calibration_revision, ctx.world->world_id, ctx.world->world_sha256, ctx.world->snapshot_sha256, ctx.world->scene_geometry_hash, ctx.pins.required_object_ids};
        auto sh_wchk = nom_wchk; sh_wchk.expected_world_sha256 = sh_world->world_sha256; sh_wchk.expected_snapshot_sha256 = sh_world->snapshot_sha256; sh_wchk.expected_scene_geometry_hash = sh_world->scene_geometry_hash;
        const uint16_t pmask = planning::ComputeJointKindMask11(ctx.package);
        std::vector<BurstCkpts5> nom_ck; nom_ck.reserve(prog.burst_ir.blocks.size());
        { std::array<double, 11> cur_q = ctx.start_q11; std::size_t b_idx = 0u;
          for (const auto& blk : prog.burst_ir.blocks) {
              if (blk.kind != IrBlockKind::MOTION_BURST) { continue; }
              BurstPreflightContext pctx{ctx.package, tool_snap, cur_q, true, ctx.payload_velocity_scale, ctx.payload_accel_jerk_scale, ctx.submit_rules.empty() ? nullptr : &ctx.submit_rules, nullptr, 0ULL, col_cfg, &ctx.zones, nullptr, SceneRequirement::REQUIRED_VERIFIED_WORLD, ctx.world, nom_wchk};
              BurstPreflightResult pf{}; const char* berr = nullptr; std::array<double, 11> next_q{};
              if (RunBurstPreflightPipeline(pctx, blk.motion_segments, pf) != BurstPreflightStatus::OK || !HasPassEvidence(pf) || !CheckBoundaryAndCkpts(ctx.package, pmask, cur_q, pf.samples, true, b_idx, nom_ck, next_q, berr)) { return fail(TeachingPoseReverifyStatus::PREFLIGHT_VERIFICATION_REJECTED, berr != nullptr ? berr : "nominal_baseline_checkpoint_failed"); }
              cur_q = next_q; ++b_idx;
          } }
        std::vector<BurstTrajectorySamplePod> sh_samples; std::vector<TeachingSimulationTimelineMarker> sh_markers = sh_ir_rep.simulation_markers;
        double min_clr = std::numeric_limits<double>::infinity(), max_v = 0.0; bool has_c = false, has_v = false; std::size_t sh_bursts = 0u, m_cur = 0u; uint64_t s_cur = 0ULL;
        { std::array<double, 11> cur_q = ctx.start_q11;
          for (std::size_t bi = 0u; bi < sh_ir.blocks.size(); ++bi) {
              const auto& blk = sh_ir.blocks[bi];
              if (blk.kind == IrBlockKind::WELD_BARRIER) { if (m_cur < sh_markers.size() && sh_markers[m_cur].block_index == static_cast<uint32_t>(bi)) { sh_markers[m_cur++].sample_index = s_cur; } continue; }
              BurstPreflightContext pctx{ctx.package, tool_snap, cur_q, true, ctx.payload_velocity_scale, ctx.payload_accel_jerk_scale, ctx.submit_rules.empty() ? nullptr : &ctx.submit_rules, nullptr, 0ULL, col_cfg, &ctx.zones, nullptr, SceneRequirement::REQUIRED_VERIFIED_WORLD, sh_world, sh_wchk};
              BurstPreflightResult pf{}; const char* berr = nullptr; std::array<double, 11> next_q{};
              if (RunBurstPreflightPipeline(pctx, blk.motion_segments, pf) != BurstPreflightStatus::OK) { return fail(TeachingPoseReverifyStatus::PREFLIGHT_VERIFICATION_REJECTED, pf.diagnostic_code.empty() ? "shifted_preflight_rejected" : pf.diagnostic_code); }
              if (!HasPassEvidence(pf) || !CheckBoundaryAndCkpts(ctx.package, pmask, cur_q, pf.samples, false, sh_bursts, nom_ck, next_q, berr)) { return fail(TeachingPoseReverifyStatus::PREFLIGHT_VERIFICATION_REJECTED, berr != nullptr ? berr : "shifted_pass_evidence_or_continuity_failed"); }
              min_clr = has_c ? std::min(min_clr, pf.evidence.min_clearance_mm) : pf.evidence.min_clearance_mm; has_c = true;
              max_v = has_v ? std::max(max_v, pf.max_tcp_speed_mm_s) : pf.max_tcp_speed_mm_s; has_v = true;
              sh_samples.insert(sh_samples.end(), pf.samples.begin(), pf.samples.end()); s_cur += static_cast<uint64_t>(pf.samples.size()); cur_q = next_q; ++sh_bursts;
          } }
        if (sh_bursts == 0u || sh_samples.empty() || !has_c || !has_v) { return fail(TeachingPoseReverifyStatus::PREFLIGHT_VERIFICATION_REJECTED, "shifted_program_produced_zero_samples"); }
        BurstPreflightResult agg{}; agg.status = BurstPreflightStatus::OK; agg.failed_stage = BurstPreflightStage::NONE; agg.diagnostic_code = "OK"; agg.max_tcp_speed_mm_s = Cz(max_v); agg.is_t1_compatible = true; agg.samples = std::move(sh_samples);
        agg.evidence.has_collision_report = agg.evidence.has_clearance = agg.evidence.clearance_complete = agg.evidence.zones_configured = agg.evidence.has_zone_report = agg.evidence.has_shield_run = agg.evidence.singularity_check_enabled = agg.evidence.has_observed_tcp_speed = true;
        agg.evidence.collision = {planning::CollisionVerdict::CLEAR, "", 0u, -1, Cz(min_clr)}; agg.evidence.min_clearance_mm = Cz(min_clr); agg.evidence.clearance_scope = DiagnosticClearanceScope::FULL_TRAJECTORY;
        agg.evidence.zone.verdict = robotcore::safety::ZoneVerdict::CLEAR; agg.evidence.shield_verdict = robotcore::safety::Verdict::ACCEPT; agg.evidence.total_samples_checked = static_cast<uint64_t>(agg.samples.size());
        planning::TeachingEnvelopeReport env_rep{{planning::TemplateGateStatus::OK, true, true, 64u, -1, BurstPreflightStage::NONE, "OK", ""}, {}, true, true, Cz(std::min(nom_art.envelope.min_clearance_mm, min_clr)), Cz(std::max(nom_art.envelope.max_tcp_speed_mm_s, max_v)), sh_bursts, agg.samples.size(), nom_ir_rep.resolved_recipe_ids};
        auto exec_art = detail::BuildPassPreviewArtifact(in.operation_id, ctx, prog, agg, env_rep, sh_markers, in.optional_calibration, in.policy_extras, live_pins, &tx.pins);
        if (!exec_art || exec_art->outcome != TeachingPreviewOutcome::PASS || !VerifyTeachingPreviewArtifactIntegrity(*exec_art, &det)) { return fail(TeachingPoseReverifyStatus::ARTIFACT_SEAL_FAILED, det.empty() ? "reverified_artifact_build_failed" : det); }
        TeachingPoseReverificationArtifact built{}; built.operation_id = in.operation_id; built.approval_id = tx.approval_id; built.world_id = tx.world_id; built.draft_sha256 = tx.draft_sha256;
        built.approved_preview_hash = tx.preview_hash; built.approved_trajectory_digest_sha256 = tx.trajectory_digest_sha256; built.reverified_preview_hash = exec_art->preview_hash; built.reverified_trajectory_digest_sha256 = exec_art->trajectory_digest_sha256;
        built.world_revision = tx.world_revision; built.nominal_calibration_revision = obs.nominal_calibration_revision; built.observation_revision = obs.observation_revision; built.mastership_epoch = tx.mastership_epoch; built.daemon_boot_epoch = tx.daemon_boot_epoch;
        built.pins = exec_art->pins; built.nominal_T_base_workpiece = ctx.nominal_T_base_workpiece; built.observed_T_base_workpiece = obs_clean; built.pose_delta_xyz_mm = d_xyz; built.pose_delta_rpy_deg = d_rpy_deg;
        built.min_clearance_mm = Cz(min_clr); built.max_tcp_speed_mm_s = Cz(max_v); built.sample_count = exec_art->sample_count; built.marker_count = exec_art->marker_count; built.execution_artifact = std::move(exec_art); built.grant_integrity_sha256 = ComputePoseGrantSeal(built);
        if (!VerifyTeachingPoseReverificationArtifact(built, tx, &det)) { return fail(TeachingPoseReverifyStatus::ARTIFACT_SEAL_FAILED, det.empty() ? "pose_grant_verify_failed" : det); }
        out_artifact = std::move(built); SetDet(sd, "OK"); return TeachingPoseReverifyStatus::OK;
    } catch (...) { return fail(TeachingPoseReverifyStatus::ARTIFACT_SEAL_FAILED, "reverify_pose_internal_exception"); }
}
bool VerifyTeachingPoseReverificationArtifact(const TeachingPoseReverificationArtifact& a, const planning::TeachingApprovalTransaction& tx, std::string* out_detail) noexcept {
    std::string* sd = (AliasesObj(out_detail, a) || AliasesObj(out_detail, tx) || (a.execution_artifact && AliasesObj(out_detail, *a.execution_artifact))) ? nullptr : out_detail;
    try {
        if (a.schema_version != kTeachingPoseReverifySchemaV10 || a.observation_revision == 0ULL || a.sample_count == 0u || !a.execution_artifact) { SetDet(sd, "invalid_pose_grant_header"); return false; }
        std::array<double, 16> in1{}, in2{}; double e1 = 1.0, e2 = 1.0;
        if (!std::isfinite(a.min_clearance_mm) || a.min_clearance_mm < 0.0 || a.min_clearance_mm >= kClearanceSentinelMm || !std::isfinite(a.max_tcp_speed_mm_s) || a.max_tcp_speed_mm_s < 0.0 || a.max_tcp_speed_mm_s > kIsoT1LimitMmS || !IsValidBottomRow(a.nominal_T_base_workpiece) || !IsValidBottomRow(a.observed_T_base_workpiece) || !adapters::VerifyRigidTransformAndInverse(a.nominal_T_base_workpiece, in1, e1) || !adapters::VerifyRigidTransformAndInverse(a.observed_T_base_workpiece, in2, e2)) { SetDet(sd, "invalid_pose_grant_kinematic_or_se3_fields"); return false; }
        if (tx.state != planning::TeachingApprovalState::APPROVED || !tx.challenge_consumed || tx.invalidation_reason != planning::TeachingInvalidationReason::NONE) { SetDet(sd, "approval_not_active_approved"); return false; }
        if (!planning::IsValidTeachingSha256Hex64(a.grant_integrity_sha256) || ComputePoseGrantSeal(a) != a.grant_integrity_sha256) { SetDet(sd, "pose_grant_seal_mismatch"); return false; }
        if (!VerifyTeachingPreviewArtifactIntegrity(*a.execution_artifact, sd) || a.execution_artifact->outcome != TeachingPreviewOutcome::PASS) { return false; }
        const auto& ea = *a.execution_artifact;
        if (a.operation_id != tx.operation_id || a.operation_id != ea.operation_id || a.approval_id != tx.approval_id || a.world_id != tx.world_id || a.world_id != ea.world_id || a.world_revision != tx.world_revision || a.world_revision != ea.world_revision || a.draft_sha256 != tx.draft_sha256 || a.draft_sha256 != ea.draft_sha256 || a.approved_preview_hash != tx.preview_hash || a.approved_trajectory_digest_sha256 != tx.trajectory_digest_sha256 || a.mastership_epoch != tx.mastership_epoch || a.daemon_boot_epoch != tx.daemon_boot_epoch || a.reverified_preview_hash != ea.preview_hash || a.reverified_trajectory_digest_sha256 != ea.trajectory_digest_sha256 || a.sample_count != ea.sample_count || a.marker_count != ea.marker_count || a.nominal_calibration_revision != ea.calibration_revision || planning::VerifyTeachingExecutionPinsMatch(tx.pins, a.pins) != planning::TeachingHashStatus::OK || planning::VerifyTeachingExecutionPinsMatch(a.pins, ea.pins) != planning::TeachingHashStatus::OK) { SetDet(sd, "pose_grant_approval_binding_mismatch"); return false; }
        SetDet(sd, "OK"); return true;
    } catch (...) { SetDet(sd, "pose_grant_verify_exception"); return false; }
}
namespace detail {
std::shared_ptr<const planning::SkillTemplateRecord> CloneSkillTemplateRecord(const planning::SkillTemplateRecord* rec) noexcept { if (!rec) { return nullptr; } try { return std::make_shared<const planning::SkillTemplateRecord>(*rec); } catch (...) { return nullptr; } }
bool ExtractVerifiedReplaySampleView(const TeachingPreviewArtifact& art, std::size_t idx, TeachingReplaySampleView& out_smp) noexcept {
    try { out_smp = {}; const auto* p = PreviewArtifactSampleAt(art, idx);
          if (p == nullptr || p->trigger_set_mask64 != 0ULL || p->trigger_clr_mask64 != 0ULL || p->arc_switch_idx >= 0 || p->span.dialect != SourceDialect::SKILL_FLOW_JSON || !std::isfinite(p->path_s_mm)) { return false; }
          std::string nid; if (!IsSafeSpanId(p->span, nid)) { return false; }
          for (std::size_t i = 0u; i < 11u; ++i) { if (!std::isfinite(p->q_rad[i]) || !std::isfinite(p->qd_rad_s[i]) || !std::isfinite(p->qdd_rad_s2[i])) { return false; } out_smp.q_rad[i] = Cz(p->q_rad[i]); out_smp.qd_rad_s[i] = Cz(p->qd_rad_s[i]); out_smp.qdd_rad_s2[i] = Cz(p->qdd_rad_s2[i]); }
          out_smp.sample_index = idx; out_smp.path_s_mm = Cz(p->path_s_mm); out_smp.span_flags = p->span.flags; out_smp.node_id = std::move(nid); return true;
    } catch (...) { out_smp = {}; return false; }
}
planning::TeachingApprovalStatus VerifyAndPrepareStartSim(std::string_view op_id, const TeachingPreviewArtifactHandle& nom_art, const TeachingPreviewArtifactHandle& rev_art, std::string_view approval_id, const planning::TeachingApprovalLiveSnapshot& live, planning::TeachingApprovalTransactionManager& approval_mgr, planning::TeachingTransactionJournal* journal, const TeachingIdempotencyStore* idem_store, ITeachingReplayBackend* replay_backend, planning::TeachingApprovalTransaction& out_ltx, planning::TeachingInvalidationReason& out_inv_r, bool& out_should_inv, std::string& out_det) noexcept {
    auto revoke = [&]() noexcept { if (replay_backend != nullptr) { (void)replay_backend->AuthorizePoseReverifiedReplay(op_id, nullptr, nullptr, nullptr); } };
    if ((journal != nullptr && journal->IsRecoveryRequired()) || (idem_store != nullptr && idem_store->IsRecoveryRequired())) { revoke(); SetDet(&out_det, "persistence_recovery_required"); return planning::TeachingApprovalStatus::PERSISTENCE_FAILED; }
    const auto pst = (rev_art && !VerifyTeachingPreviewArtifactIntegrity(*rev_art, &out_det)) ? (out_inv_r = planning::TeachingInvalidationReason::WORLD_OR_PIN_DRIFT, out_should_inv = true, planning::TeachingApprovalStatus::PREVIEW_INVALID_OR_DRIFT) : VerifyStartSimulationPermissions(*nom_art, approval_id, nom_art->preview_hash, live, approval_mgr, journal, out_ltx, out_inv_r, out_should_inv, out_det);
    if (pst != planning::TeachingApprovalStatus::OK && ((out_should_inv && out_inv_r != planning::TeachingInvalidationReason::NONE) || pst == planning::TeachingApprovalStatus::PERSISTENCE_FAILED)) { revoke(); }
    return pst;
}
TeachingOperationStatus PrecheckPoseReverifyArgs(const TeachingOperationCaller& caller, std::string_view op_id, const planning::TeachingApprovalLiveSnapshot& live, const planning::TeachingApprovalTransactionManager* approval_mgr, const planning::TeachingTransactionJournal* journal, const TeachingIdempotencyStore* idem_store, std::string& out_det) noexcept {
    if (const auto cst = CheckCallerBasicAndActionCapability(caller, TeachingOperationAction::START_SIMULATION, out_det); cst != TeachingOperationStatus::OK) { return cst; }
    if (const auto mst = CheckCallerMatchesLive(caller, live, out_det); mst != TeachingOperationStatus::OK) { return mst; }
    if (!planning::IsSafeTeachingApprovalId(op_id)) { SetDet(&out_det, "invalid_operation_id"); return TeachingOperationStatus::INVALID_ARGUMENT; }
    if (approval_mgr == nullptr) { SetDet(&out_det, "approval_manager_unavailable"); return TeachingOperationStatus::INTERNAL_ERROR; }
    return ((journal != nullptr && journal->IsRecoveryRequired()) || (idem_store != nullptr && idem_store->IsRecoveryRequired())) ? (SetDet(&out_det, "persistence_recovery_required"), TeachingOperationStatus::RECOVERY_REQUIRED) : TeachingOperationStatus::OK;
}
TeachingOperationStatus RunUnlockedPoseReverification(std::string_view op_id, const TeachingPreviewRequest& preq, const TeachingPreviewArtifactHandle& nom_art, const planning::SkillTemplateRecord* opt_tpl, std::string_view approval_id, uint64_t prev_obs_rev, const TeachingPoseObservation& obs, const planning::TeachingApprovalLiveSnapshot& live, planning::TeachingApprovalTransactionManager& approval_mgr, planning::TeachingTransactionJournal* journal, const TeachingIdempotencyStore* idem_store, ITeachingReplayBackend* replay_backend, planning::TeachingInvalidationReason& out_inv_r, bool& out_should_inv, bool& out_perm_ok, TeachingPoseReverificationArtifact& out_rev, std::string& out_det) noexcept {
    out_inv_r = planning::TeachingInvalidationReason::NONE; out_should_inv = false; out_perm_ok = false; out_rev = {}; planning::TeachingApprovalTransaction ltx{};
    auto revoke_grant = [&]() noexcept { if (replay_backend != nullptr) { (void)replay_backend->AuthorizePoseReverifiedReplay(op_id, nullptr, nullptr, nullptr); } };
    if ((journal != nullptr && journal->IsRecoveryRequired()) || (idem_store != nullptr && idem_store->IsRecoveryRequired())) { revoke_grant(); SetDet(&out_det, "persistence_recovery_required"); return TeachingOperationStatus::RECOVERY_REQUIRED; }
    const auto pst = VerifyStartSimulationPermissions(*nom_art, approval_id, nom_art->preview_hash, live, approval_mgr, journal, ltx, out_inv_r, out_should_inv, out_det);
    if (pst != planning::TeachingApprovalStatus::OK) { if ((out_should_inv && out_inv_r != planning::TeachingInvalidationReason::NONE) || pst == planning::TeachingApprovalStatus::PERSISTENCE_FAILED) { revoke_grant(); if (out_should_inv && out_inv_r != planning::TeachingInvalidationReason::NONE) { (void)approval_mgr.InvalidateActiveForOperation(op_id, out_inv_r, live.now_monotonic_ns, true); } } return MapApprovalStatus(pst); }
    out_perm_ok = true;
    const TeachingPoseReverifyInput rin{std::string(op_id), preq.context, preq.lowered_program, nom_art, ltx, obs, prev_obs_rev, preq.has_calibration ? &preq.calibration : nullptr, {preq.verifier_version, preq.optional_payload.get(), preq.optional_rated_envelope.get()}, opt_tpl};
    const auto rst = ReverifyTeachingApprovedPose(rin, out_rev, &out_det);
    if (rst != TeachingPoseReverifyStatus::OK) { out_inv_r = planning::TeachingInvalidationReason::WORLD_OR_PIN_DRIFT; out_should_inv = true; revoke_grant(); (void)approval_mgr.InvalidateActiveForOperation(op_id, out_inv_r, live.now_monotonic_ns, true); if (out_det.empty()) { SetDet(&out_det, ToString(rst)); } return (rst == TeachingPoseReverifyStatus::PREFLIGHT_VERIFICATION_REJECTED || rst == TeachingPoseReverifyStatus::IR_SHIFT_OR_POLICY_REJECTED) ? TeachingOperationStatus::REPLAY_REJECTED : TeachingOperationStatus::WORLD_OR_CATALOG_DRIFT; }
    if (replay_backend != nullptr) { const auto bst = replay_backend->AuthorizePoseReverifiedReplay(op_id, &out_rev, &ltx, &out_det); if (bst != TeachingOperationStatus::OK) { out_inv_r = planning::TeachingInvalidationReason::WORLD_OR_PIN_DRIFT; out_should_inv = true; revoke_grant(); (void)approval_mgr.InvalidateActiveForOperation(op_id, out_inv_r, live.now_monotonic_ns, true); return bst; } }
    return TeachingOperationStatus::OK;
}
}  // namespace detail
}  // namespace robotcontroller::exec

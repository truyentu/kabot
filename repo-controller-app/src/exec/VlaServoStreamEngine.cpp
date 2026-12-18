#include "robotcontroller/exec/VlaServoStreamEngine.hpp"
#include "robotcontroller/planning/NdofCellSupport.hpp"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <thread>
namespace robotcontroller::exec { namespace {
using namespace robotcore::kinematics; using namespace robotcore::rt; using namespace robotcore::trajectory;
using simulator::VlaLeaseState; using simulator::VlaRejectReason;
constexpr uint64_t kMinPolicyNs = 10000000ULL, kMaxPolicyNs = 1000000000ULL;
constexpr double kZeroVelTol = 1.0e-9;
uint64_t SatAdd(uint64_t a, uint64_t b) noexcept { constexpr uint64_t kMax = std::numeric_limits<uint64_t>::max(); return (a > kMax - b) ? kMax : (a + b); }
bool ValidFeedback(const RtFeedbackV1& fb, int nj) noexcept {
    if (fb.header.magic != RT_MAGIC_V1 || fb.header.abi_version != RT_ABI_VERSION_V1 || fb.header.struct_size != sizeof(RtFeedbackV1) || fb.header.reserved != 0u ||
        (fb.status_flags & (RT_STATUS_ESTOP | RT_STATUS_FAULT)) != 0u || fb.safety.verdict == RT_VERDICT_REJECT || fb.safety.verdict == RT_VERDICT_UNKNOWN) return false;
    for (int i = 0; i < RT_MAX_JOINTS; ++i) if (!std::isfinite(fb.q[i]) || !std::isfinite(fb.qd[i]) || (i >= nj && (fb.q[i] != 0.0 || fb.qd[i] != 0.0))) return false;
    return true;
}
double MaxAbsN(const std::array<double, 11>& a, int nj) noexcept { double m = 0.0; for (int i = 0; i < nj; ++i) m = std::max(m, std::fabs(a[static_cast<std::size_t>(i)])); return m; }
VlaRejectReason MapFdccReject(FdccStatus s) noexcept { return (s == FdccStatus::FT_OVERLOAD || s == FdccStatus::FT_FAULT) ? VlaRejectReason::FtFaultOrOverload : ((s == FdccStatus::FT_STALE) ? VlaRejectReason::FtStaleOrFuture : VlaRejectReason::InvalidWaypoint); }
void MarkFdccFtFault(FtWrenchFeedbackV1& ft, FdccStatus fst) noexcept {
    if (fst == FdccStatus::FT_STALE || fst == FdccStatus::FT_FAULT || fst == FdccStatus::FT_OVERLOAD)
        ft.status_flags = (ft.status_flags & static_cast<uint32_t>(FT_STATUS_MASK & ~FT_STATUS_VALID)) | FT_STATUS_FAULT | ((fst == FdccStatus::FT_OVERLOAD) ? FT_STATUS_OVERLOAD : 0u);
}
void CopyReason(char (&dst)[64], const char* src) noexcept { const char* s = (src && src[0]) ? src : "none"; std::size_t n = 0; while (n + 1u < 64u && s[n] != '\0') { dst[n] = s[n]; ++n; } dst[n] = '\0'; }
using Mat3 = std::array<double, 9>;
Mat3 WorldToWpRot(const FkTransform& w, const FkTransform& wp) noexcept { Mat3 r{}; for (std::size_t i = 0; i < 3u; ++i) for (std::size_t j = 0; j < 3u; ++j) r[3u * i + j] = w[4u * i] * wp[4u * j] + w[4u * i + 1u] * wp[4u * j + 1u] + w[4u * i + 2u] * wp[4u * j + 2u]; return r; }
std::array<double, 3> RotT3(const Mat3& r, const std::array<double, 3>& v) noexcept { return {r[0] * v[0] + r[3] * v[1] + r[6] * v[2], r[1] * v[0] + r[4] * v[1] + r[7] * v[2], r[2] * v[0] + r[5] * v[1] + r[8] * v[2]}; }
void RotT6InPlace(const Mat3& r, double w[6]) noexcept { const auto f = RotT3(r, {w[0], w[1], w[2]}), m = RotT3(r, {w[3], w[4], w[5]}); for (std::size_t k = 0; k < 3u; ++k) { w[k] = f[k]; w[k + 3u] = m[k]; } }
}  // namespace

const char* ToString(VlaExecutionLane l) noexcept { static const char* const k[] = {"DISARMED", "SHADOW_CANARY", "ACTIVE_LEAF_SKILL"}; return static_cast<unsigned>(l) < 3u ? k[static_cast<unsigned>(l)] : "UNKNOWN"; }
const char* ToString(VlaControlBranch b) noexcept { static const char* const k[] = {"BRANCH_5A_CARTESIAN_FDCC_CBF", "BRANCH_5B_JOINT_FDCC_OSCBF"}; return static_cast<unsigned>(b) < 2u ? k[static_cast<unsigned>(b)] : "UNKNOWN"; }
const char* ToString(VlaStreamPhase p) noexcept { static const char* const k[] = {"IDLE", "SHADOW_ONLY", "WAITING_FIRST_CHUNK", "STREAMING", "STOPPING_STOP2", "STANDSTILL", "FAULTED"}; return static_cast<unsigned>(p) < 7u ? k[static_cast<unsigned>(p)] : "UNKNOWN"; }
const char* ToString(VlaRejectReason r) noexcept {
    static const char* const k[] = {"NONE", "INVALID_POLICY", "CORRUPTED_RING", "INVALID_HEADER", "INVALID_RESERVED", "CRC_MISMATCH",
        "EPOCH_MISMATCH", "NON_MONOTONIC_CHUNK_ID", "INVALID_TIMESTAMP", "OBSERVATION_TOO_OLD", "LEASE_EXPIRED",
        "INVALID_ACTION_DT", "INVALID_HORIZON", "INVALID_ACTIVE_JOINTS", "INVALID_COORD_MODE", "AUTHORITY_EXCEEDED",
        "INVALID_WAYPOINT", "NON_ZERO_INACTIVE_TAIL", "NON_ZERO_UNUSED_WAYPOINT",
        "FT_INVALID_HEADER", "FT_INVALID_FLAGS", "FT_NON_FINITE", "FT_STALE_OR_FUTURE", "FT_FAULT_OR_OVERLOAD"};
    return static_cast<unsigned>(r) < 24u ? k[static_cast<unsigned>(r)] : "UNKNOWN";
}

bool VlaRingWriterGate::TryWriteChunk(const VlaChunkPacketV1& pkt) noexcept {
    in_write_.fetch_add(1u, std::memory_order_seq_cst);
    if (lane_.load(std::memory_order_seq_cst) != static_cast<uint8_t>(VlaExecutionLane::ACTIVE_LEAF_SKILL)) { blocked_shadow_writes_.fetch_add(1ULL, std::memory_order_relaxed); in_write_.fetch_sub(1u, std::memory_order_release); return false; }
    const bool ok = ring_.TryPush(pkt); if (ok) pushed_chunks_.fetch_add(1ULL, std::memory_order_relaxed); else ring_full_drops_.fetch_add(1ULL, std::memory_order_relaxed);
    in_write_.fetch_sub(1u, std::memory_order_release); return ok;
}
void VlaRingWriterGate::WaitIdleWriters() noexcept { while (in_write_.load(std::memory_order_seq_cst) != 0u) std::this_thread::yield(); }
void VlaRingWriterGate::ResetCounters() noexcept { blocked_shadow_writes_.store(0ULL, std::memory_order_release); pushed_chunks_.store(0ULL, std::memory_order_release); ring_full_drops_.store(0ULL, std::memory_order_release); }

VlaServoStreamEngine::VlaServoStreamEngine() noexcept : watchdog_(simulator::VlaConsumerPolicy{}), contact_wall_(simulator::ContactWallConfig::HardSteel()) {}
VlaServoStreamEngine::~VlaServoStreamEngine() noexcept { if (detach_cb_) { auto cb = detach_cb_; auto cx = detach_ctx_; detach_cb_ = nullptr; detach_ctx_ = nullptr; cb(cx, this); } Disarm(); }
void VlaServoStreamEngine::OnRtRollbackThunk(void* ctx, const RtRollbackEventPod& ev) noexcept { if (ctx) static_cast<VlaServoStreamEngine*>(ctx)->OnRtRollback(ev); }
void VlaServoStreamEngine::OnRtRollback(const RtRollbackEventPod& ev) noexcept {
    ++rt_rollbacks_; rolled_back_this_tick_ = true;
    const bool use_clamped = (ev.publish != 0u && ev.output_opcode == RT_OP_SETPOINT);
    fdcc_.Rollback(use_clamped ? ev.clamped_q : ev.ref_q, use_clamped ? ev.clamped_qd : ev.ref_qd, ev.fb_valid, ev.hard_halt);
}
void VlaServoStreamEngine::EnterStop2(VlaRejectReason reject, const char* reason, bool fault_immediate) noexcept {
    writer_gate_.SetLane(VlaExecutionLane::DISARMED);
    if (!watchdog_.IsStopped()) session_epoch_ = watchdog_.TriggerSafetyStop(writer_gate_.Ring(), reject);
    if (reject != VlaRejectReason::None && last_reject_reason_ == VlaRejectReason::None) last_reject_reason_ = reject;
    if (reason && reason[0] && (fault_immediate || phase_ != VlaStreamPhase::STOPPING_STOP2 || !last_stop_reason_[0] || std::strcmp(last_stop_reason_, "none") == 0)) CopyReason(last_stop_reason_, reason);
    if (phase_ != VlaStreamPhase::STOPPING_STOP2) stop2_otg_synced_ = false;
    phase_ = fault_immediate ? VlaStreamPhase::FAULTED : VlaStreamPhase::STOPPING_STOP2;
}

bool VlaServoStreamEngine::Arm(const robotcore::config::RobotPackage& pkg, const VlaStreamConfig& cfg,
                               const std::array<double, 11>& init_q11, const robotcore::safety::WorkspaceZoneSetPod* opt_zones) noexcept {
    const uint8_t max_cap = cfg.weld_arc_locked_off ? 100u : 20u; const int nj = pkg.safety.num_joints;
    if (attached_ || !planning::IsSupportedControllerPackage(pkg) || !cfg.policy.require_crc32 ||
        (cfg.lane != VlaExecutionLane::SHADOW_CANARY && cfg.lane != VlaExecutionLane::ACTIVE_LEAF_SKILL) ||
        (cfg.branch != VlaControlBranch::BRANCH_5A_CARTESIAN_FDCC_CBF && cfg.branch != VlaControlBranch::BRANCH_5B_JOINT_FDCC_OSCBF) ||
        cfg.policy.trusted_authority_cap_pct == 0u || cfg.policy.trusted_authority_cap_pct > max_cap ||
        cfg.first_chunk_timeout_ns < VlaStreamConfig::kMinFirstChunkTimeoutNs || cfg.first_chunk_timeout_ns > VlaStreamConfig::kMaxFirstChunkTimeoutNs ||
        cfg.policy.max_lease_ns < kMinPolicyNs || cfg.policy.max_lease_ns > kMaxPolicyNs ||
        cfg.policy.max_silence_ns < kMinPolicyNs || cfg.policy.max_silence_ns > kMaxPolicyNs ||
        cfg.policy.max_obs_age_ns < kMinPolicyNs || cfg.policy.max_obs_age_ns > kMaxPolicyNs ||
        !std::isfinite(cfg.braking_margin_scale) || cfg.braking_margin_scale < 1.0 || cfg.braking_margin_scale > 5.0 ||
        !std::isfinite(cfg.payload_velocity_scale) || cfg.payload_velocity_scale <= 0.0 || cfg.payload_velocity_scale > 1.0 ||
        !std::isfinite(cfg.payload_accel_jerk_scale) || cfg.payload_accel_jerk_scale <= 0.0 || cfg.payload_accel_jerk_scale > 1.0 ||
        nj < 3 || nj > 11 || pkg.safety.cycle_ns < 100000ULL || pkg.safety.cycle_ns > 200000000ULL) return false;
    for (int i = 0; i < 11; ++i) {
        const auto u = static_cast<std::size_t>(i);
        if (!std::isfinite(init_q11[u]) || (i < nj ? (init_q11[u] < pkg.safety.q_min[u] || init_q11[u] > pkg.safety.q_max[u]) : (init_q11[u] != 0.0))) return false;
    }
    UrdfChain11Pod ch{};
    if (pkg.ndof_urdf.configured == 1u && IsValidUrdfChain11(pkg.ndof_urdf)) ch = pkg.ndof_urdf;
    else if (!BuildUrdfChain11FromStandardDh6(pkg.kinematics, ch) || !IsValidUrdfChain11(ch)) return false;
    if (static_cast<int>(ch.arm_dof) + static_cast<int>(ch.ext_dof) != nj) return false;
    robotcore::config::RobotPackage pkg_eff = pkg;
    for (int i = 0; i < nj; ++i) { const auto u = static_cast<std::size_t>(i); pkg_eff.safety.qd_max[u] *= cfg.payload_velocity_scale; pkg_eff.safety.qdd_max[u] *= cfg.payload_accel_jerk_scale; pkg_eff.motion.all_max_jerk_rad_s3[u] *= cfg.payload_accel_jerk_scale; if (i < 6) pkg_eff.motion.max_jerk_rad_s3[u] *= cfg.payload_accel_jerk_scale; }
    robotcore::safety::SafetyDynamicLimitsPod dyn{};
    if (robotcore::safety::BuildSafetyDynamicLimits(pkg_eff, dyn, cfg.braking_margin_scale) != robotcore::safety::DynamicLimitsStatus::OK) return false;
    if (opt_zones != nullptr && (!robotcore::safety::IsValidWorkspaceZoneSet(pkg_eff.safety, ch, *opt_zones) ||
        (planning::IsLegacy6rStandardDh(pkg_eff) && !robotcore::safety::IsValidWorkspaceZoneSet(pkg_eff.safety, *opt_zones)) ||
        robotcore::safety::EvaluateWorkspaceZones(pkg_eff.safety, ch, *opt_zones, init_q11).verdict != robotcore::safety::ZoneVerdict::CLEAR)) return false;
    NdofQpLimitsPod qlim{pkg_eff.safety.q_min, pkg_eff.safety.q_max, pkg_eff.safety.qd_max, pkg_eff.safety.qdd_max, nj, true, {}};
    NdofCbfConfigPod ccfg = cfg.use_custom_cbf ? cfg.cbf_cfg : NdofCbfConfigPod{};
    if (!cfg.use_custom_cbf) {
        ccfg.dt_s = static_cast<double>(pkg_eff.safety.cycle_ns) * 1.0e-9; ccfg.linear_scale_mm = std::max(100.0, pkg_eff.safety.jacobian_linear_scale_mm); ccfg.task_weight = (cfg.branch == VlaControlBranch::BRANCH_5A_CARTESIAN_FDCC_CBF) ? 1.0e4 : 100.0;
        ccfg.enforce_singularity = (static_cast<int>(ch.arm_dof) >= static_cast<int>(ch.task_mask)) ? 1u : 0u;
        ccfg.nullspace_limit_gain = (nj > static_cast<int>(ch.task_mask)) ? 0.25 : 0.0; ccfg.enforce_braking_omega = 1u; ccfg.enforce_jerk = 1u; ccfg.mu_min = 1.0e-4;
    }
    if (!IsValidNdofCbfConfig(ch, qlim, dyn, ccfg) || std::fabs(ccfg.dt_s - static_cast<double>(pkg_eff.safety.cycle_ns) * 1.0e-9) > 1.0e-12) return false;
    FkTransform wp0{}, w0{}; NdofJacobian6x11 j0{};
    if (ComputeNdofWorkcellRelativeFkAndJacobian(ch, init_q11, pkg_eff.safety.tcp_xyz_mm, pkg_eff.safety.tcp_rpy_rad, wp0, j0, &w0) != NdofStatus::OK) return false;
    simulator::ContactWallBench cw_cand(cfg.contact_wall);
    if (cfg.enable_contact_wall && cw_cand.IsConfigFault()) return false;
    const bool use_wp = (ch.positioner_configured != 0u || ch.ext_dof > ch.ext_track_count);
    FdccConfigPod fcfg = cfg.use_custom_fdcc ? cfg.fdcc_cfg : FdccConfigPod{};
    if (!cfg.use_custom_fdcc) {
        fcfg.task_mask = ch.task_mask; if (use_wp) { fcfg.working_frame = VLA_FRAME_WORKPIECE; fcfg.ft_wrench_frame = VLA_FRAME_WORKPIECE; }
        for (int i = 0; i < nj; ++i) {
            const auto u = static_cast<std::size_t>(i); fcfg.joint_kinds[u] = ch.joints[u].kind;
            fcfg.max_delta_q[u] = (ch.joints[u].kind == JointKind::PRISMATIC) ? 0.010 : 0.35;
        }
        if (cfg.enable_contact_wall) {
            const auto wn_eff = use_wp ? RotT3(WorldToWpRot(w0, wp0), cfg.contact_wall.wall_normal) : cfg.contact_wall.wall_normal;
            double jg = 1.0; if (!ComputeNormalJacobianGainSq(j0, nj, wn_eff, jg) || jg < 1.0) jg = 1.0;
            FdccStabilityQueryPod sq{cfg.contact_wall.stiffness_n_per_m, cfg.contact_wall.damping_ns_per_m, 0.0, static_cast<double>(pkg_eff.safety.cycle_ns) * 1.0e-9, 30.0, 2.0, 1.2, 150.0, 1.5, jg, cfg.contact_wall.delay_ticks, 0u};
            FdccStableParamsPod sp{}; if (!ComputeStableFdccParams(sq, sp)) return false;
            fcfg.lpf_cutoff_hz = 30.0; fcfg.deadband_n_nm = {0.5, 0.5, 0.5, 0.1, 0.1, 0.1}; fcfg.k_virt_nm_nmrad.fill(0.0);
            const double dv = 2.5 * sp.d_v_min_ns_per_m, mv = std::min(0.4, sp.m_v_max_kg);
            fcfg.d_virt_nsm_nmsrad = {dv, dv, dv, 40.0, 40.0, 40.0}; fcfg.m_virt_kg_kgm2 = {mv, mv, mv, 0.05, 0.05, 0.05};
            fcfg.d_joint_si.fill(sp.d_q_min_si); fcfg.h_joint_si.fill(std::min(0.4, sp.h_q_max_si));
        }
    }

    writer_gate_.SetLane(VlaExecutionLane::DISARMED); writer_gate_.WaitIdleWriters();
    VlaChunkPacketV1 drain{}; (void)writer_gate_.Ring().TryPopLatest(drain, nullptr); writer_gate_.ResetCounters();
    VlaStreamConfig norm = cfg;
    norm.policy.cycle_ns = pkg_eff.safety.cycle_ns; norm.policy.active_joints = static_cast<uint8_t>(nj); norm.policy.require_crc32 = true;
    VlaRuckigConfigPod rcfg{};
    rcfg.max_obs_age_ns = SatAdd(norm.policy.max_obs_age_ns, std::min(norm.policy.max_lease_ns, norm.policy.max_silence_ns));
    rcfg.trusted_authority_cap_pct = norm.policy.trusted_authority_cap_pct;
    if (otg_.Configure(pkg_eff.safety, dyn, init_q11, rcfg) != VlaRuckigStatus::OK || fdcc_.Configure(pkg_eff.safety, fcfg, init_q11) != FdccStatus::OK) { Disarm(); return false; }
    cfg_ = norm; safety_cfg_ = pkg_eff.safety; chain_ = ch; dyn_limits_ = dyn; qp_limits_ = qlim; cbf_cfg_ = ccfg; fdcc_cfg_ = fcfg;
    has_zones_ = (opt_zones != nullptr); zones_ = has_zones_ ? *opt_zones : robotcore::safety::WorkspaceZoneSetPod{};
    contact_wall_ = cw_cand; init_q_ = otg_q_ = otg_step_q_ = init_q11; cur_qdd_.fill(0.0); otg_qd_.fill(0.0); otg_qdd_.fill(0.0); otg_step_qd_.fill(0.0);
    tcp_xyz_ = pkg.safety.tcp_xyz_mm; tcp_rpy_ = pkg.safety.tcp_rpy_rad;
    prev_tcp_m_ = {w0[3] * 1.0e-3, w0[7] * 1.0e-3, w0[11] * 1.0e-3}; has_prev_tcp_m_ = true; dt_s_ = static_cast<double>(pkg.safety.cycle_ns) * 1.0e-9;
    last_cbf_sol_ = {}; last_v2_diag_ = {}; last_contact_res_ = {}; last_ft_ = {}; active_chunk_ = {};
    has_active_chunk_ = external_ft_active_ = rolled_back_this_tick_ = stop2_otg_synced_ = fdcc_active_this_tick_ = false;
    arm_now_ns_ = last_chunk_id_ = effective_expiry_ns_ = accepted_chunks_ = dropped_chunks_ = accept_ticks_ = clamp_ticks_ = reject_ticks_ = cbf_intervened_ticks_ = cbf_backup_ticks_ = rt_rollbacks_ = 0ULL;
    synthetic_ft_seq_ = 0u; last_violation_code_ = RT_V_NONE; last_verdict_ = RT_VERDICT_ACCEPT; last_reject_reason_ = VlaRejectReason::None; CopyReason(last_stop_reason_, "none");
    watchdog_ = simulator::VlaLeaseWatchdog(cfg_.policy);
    if (cfg_.lane == VlaExecutionLane::SHADOW_CANARY) {
        session_epoch_ = writer_gate_.Ring().AdvanceSessionEpoch(); writer_gate_.SetLane(VlaExecutionLane::SHADOW_CANARY);
        phase_ = VlaStreamPhase::SHADOW_ONLY; armed_ = true; return true;
    }
    session_epoch_ = watchdog_.ArmSession(writer_gate_.Ring());
    if (session_epoch_ == 0ULL) { Disarm(); return false; }
    phase_ = VlaStreamPhase::WAITING_FIRST_CHUNK; armed_ = true; return true;
}

bool VlaServoStreamEngine::AttachToRtCycle(RtCycle& rt_cycle, uint64_t now_ns, const std::array<double, 11>& start_q11) noexcept {
    if (!IsArmedActive() || attached_) return false;
    for (int i = 0; i < 11; ++i) {
        const auto u = static_cast<std::size_t>(i);
        if (!std::isfinite(start_q11[u]) || (i < safety_cfg_.num_joints ? (std::fabs(start_q11[u] - init_q_[u]) > 1.0e-3) : (start_q11[u] != 0.0))) return false;
    }
    auto fail_rt = [&]() noexcept { (void)rt_cycle.UpdateV2Policy({}); rt_cycle.ClearRollbackHooks(); rt_cycle.ResetAccelerationTracking(); Disarm(); return false; };
    FkTransform wp_s{}, w_s{}; NdofJacobian6x11 j_s{};
    if (ComputeNdofWorkcellRelativeFkAndJacobian(chain_, start_q11, tcp_xyz_, tcp_rpy_, wp_s, j_s, &w_s) != NdofStatus::OK || otg_.SyncFromFeedback(start_q11, {}, {}) != VlaRuckigStatus::OK) return false;
    rt_cycle.ClearRollbackHooks(); rt_cycle.ResetAccelerationTracking();
    if (!rt_cycle.UpdateDynamicLimits(dyn_limits_) || (has_zones_ && !rt_cycle.UpdateWorkspaceZones(zones_)) ||
        !rt_cycle.UpdateV2Policy({1u, 1u, has_zones_ ? 1u : 0u, {}}) || !rt_cycle.SetInitialAcceleration({}) ||
        !rt_cycle.RegisterRollbackHook(&VlaServoStreamEngine::OnRtRollbackThunk, this)) return fail_rt();
    init_q_ = otg_q_ = otg_step_q_ = start_q11; otg_qd_.fill(0.0); otg_qdd_.fill(0.0); otg_step_qd_.fill(0.0); prev_tcp_m_ = {w_s[3] * 1.0e-3, w_s[7] * 1.0e-3, w_s[11] * 1.0e-3}; has_prev_tcp_m_ = true; fdcc_.Rollback(start_q11, {}, 1u, 0u);
    arm_now_ns_ = now_ns; attached_ = true; writer_gate_.SetLane(VlaExecutionLane::ACTIVE_LEAF_SKILL); return true;
}

void VlaServoStreamEngine::RequestStop2(const char* reason) noexcept {
    if (!armed_) return;
    if (cfg_.lane == VlaExecutionLane::SHADOW_CANARY) { Disarm(); return; }
    if (phase_ == VlaStreamPhase::STANDSTILL || phase_ == VlaStreamPhase::FAULTED || phase_ == VlaStreamPhase::IDLE) return;
    EnterStop2(VlaRejectReason::None, (reason && reason[0]) ? reason : "stop_requested", false);
}
void VlaServoStreamEngine::Disarm() noexcept {
    writer_gate_.SetLane(VlaExecutionLane::DISARMED);
    if (!watchdog_.IsStopped()) session_epoch_ = watchdog_.TriggerSafetyStop(writer_gate_.Ring(), VlaRejectReason::EpochMismatch);
    else if (armed_) session_epoch_ = writer_gate_.Ring().AdvanceSessionEpoch();
    armed_ = attached_ = has_active_chunk_ = external_ft_active_ = false;
    cfg_.lane = VlaExecutionLane::DISARMED; cfg_.weld_arc_locked_off = false; phase_ = VlaStreamPhase::IDLE;
}
void VlaServoStreamEngine::NotifyDetached(bool faulted) noexcept {
    detach_cb_ = nullptr; detach_ctx_ = nullptr; writer_gate_.SetLane(VlaExecutionLane::DISARMED);
    if (!watchdog_.IsStopped()) session_epoch_ = watchdog_.TriggerSafetyStop(writer_gate_.Ring(), VlaRejectReason::EpochMismatch);
    attached_ = armed_ = false; cfg_.lane = VlaExecutionLane::DISARMED;
    if (faulted) { phase_ = VlaStreamPhase::FAULTED; if (!last_stop_reason_[0] || std::strcmp(last_stop_reason_, "none") == 0) CopyReason(last_stop_reason_, "safety_rejected"); }
    else if (phase_ != VlaStreamPhase::FAULTED) phase_ = VlaStreamPhase::STANDSTILL;
}

void VlaServoStreamEngine::Step1ms(const RtFeedbackV1& fb, uint64_t now_ns, uint32_t seq, RtCommandV1& out_cmd, bool& out_finished) noexcept {
    out_finished = false; out_cmd = {};
    out_cmd.header = {RT_MAGIC_V1, RT_ABI_VERSION_V1, static_cast<uint32_t>(sizeof(out_cmd)), 0u};
    out_cmd.seq = seq; out_cmd.ts_ns = now_ns; out_cmd.opcode = RT_OP_HOLD; out_cmd.override_pct = 1.0f;
    const int nj = safety_cfg_.num_joints;
    const bool live_ph = (phase_ == VlaStreamPhase::WAITING_FIRST_CHUNK || phase_ == VlaStreamPhase::STREAMING || phase_ == VlaStreamPhase::STOPPING_STOP2);
    if (!armed_ || !attached_ || !live_ph || nj < 3 || nj > 11 || !ValidFeedback(fb, nj)) { out_cmd.opcode = RT_OP_NONE; EnterStop2(VlaRejectReason::EpochMismatch, "invalid_rt_feedback", true); return; }
    std::array<double, 11> fb_q{}, fb_qd{};
    for (int i = 0; i < nj; ++i) { fb_q[static_cast<std::size_t>(i)] = fb.q[i]; fb_qd[static_cast<std::size_t>(i)] = fb.qd[i]; }
    FkTransform wp_to_tcp{}, world_to_tcp{}; NdofJacobian6x11 j_rel{};
    if (ComputeNdofWorkcellRelativeFkAndJacobian(chain_, fb_q, tcp_xyz_, tcp_rpy_, wp_to_tcp, j_rel, &world_to_tcp) != NdofStatus::OK) { out_cmd.opcode = RT_OP_NONE; EnterStop2(VlaRejectReason::InvalidWaypoint, "fk_jacobian_failed", true); return; }
    const double tcp_p_m[3] = {world_to_tcp[3] * 1.0e-3, world_to_tcp[7] * 1.0e-3, world_to_tcp[11] * 1.0e-3};
    double tcp_v_mps[3]{};
    if (chain_.ext_dof == 0u && chain_.positioner_configured == 0u) for (int r = 0; r < 3; ++r) for (int c = 0; c < nj; ++c) tcp_v_mps[r] += 1.0e-3 * j_rel[11u * static_cast<std::size_t>(r) + static_cast<std::size_t>(c)] * fb_qd[static_cast<std::size_t>(c)];
    else if (has_prev_tcp_m_ && dt_s_ > 0.0) for (int r = 0; r < 3; ++r) tcp_v_mps[r] = (tcp_p_m[r] - prev_tcp_m_[static_cast<std::size_t>(r)]) / dt_s_;
    prev_tcp_m_ = {tcp_p_m[0], tcp_p_m[1], tcp_p_m[2]}; has_prev_tcp_m_ = true;
    FtWrenchFeedbackV1 ft_fb{};
    if (external_ft_active_) ft_fb = injected_ft_;
    else if (cfg_.enable_contact_wall) { last_contact_res_ = contact_wall_.Step(tcp_p_m, tcp_v_mps, now_ns); ft_fb = last_contact_res_.feedback; }
    else { ft_fb.header = {FT_MAGIC_V1, VLA_ABI_VERSION_V1, static_cast<uint32_t>(sizeof(ft_fb)), 0u}; ft_fb.seq = ++synthetic_ft_seq_; ft_fb.status_flags = FT_STATUS_VALID; ft_fb.ts_ns = now_ns; }
    const auto ft_rr = simulator::ValidateFtWrenchFeedback(ft_fb, now_ns, fdcc_cfg_.max_ft_age_ns, true);
    if ((cfg_.enable_contact_wall && contact_wall_.IsOverloadLatched()) || ft_rr != VlaRejectReason::None) {
        const auto rr = (ft_rr != VlaRejectReason::None) ? ft_rr : VlaRejectReason::FtFaultOrOverload;
        EnterStop2(rr, (rr == VlaRejectReason::FtFaultOrOverload) ? "ft_overload_or_fault" : ToString(rr), false);
    }
    last_ft_ = ft_fb;
    bool had_non_finite = false;
    for (int k = 0; k < 6; ++k) {
        if (!std::isfinite(last_ft_.wrench_tcp_comp_n_nm[k])) { last_ft_.wrench_tcp_comp_n_nm[k] = 0.0; had_non_finite = true; }
        if (!std::isfinite(last_ft_.wrench_sensor_n_nm[k])) { last_ft_.wrench_sensor_n_nm[k] = 0.0; had_non_finite = true; }
    }
    const bool ft_stale = (ft_fb.ts_ns > now_ns) || ((now_ns - ft_fb.ts_ns) > fdcc_cfg_.max_ft_age_ns);
    if (had_non_finite || ft_stale || (last_ft_.status_flags & FT_STATUS_FAULT) != 0u || ft_rr == VlaRejectReason::FtNonFinite || ft_rr == VlaRejectReason::FtStaleOrFuture || ft_rr == VlaRejectReason::FtInvalidHeader || ft_rr == VlaRejectReason::FtInvalidFlags || (ft_rr != VlaRejectReason::None && (last_ft_.status_flags & (FT_STATUS_SATURATED | FT_STATUS_OVERLOAD | FT_STATUS_FAULT)) == 0u))
        last_ft_.status_flags = (last_ft_.status_flags & static_cast<uint32_t>(FT_STATUS_MASK & ~FT_STATUS_VALID)) | FT_STATUS_FAULT;
    if (cfg_.enable_contact_wall && contact_wall_.IsOverloadLatched()) last_ft_.status_flags |= FT_STATUS_OVERLOAD;
    if (external_ft_active_ || cfg_.enable_contact_wall) ++ft_sample_count_;
    if (phase_ == VlaStreamPhase::WAITING_FIRST_CHUNK || phase_ == VlaStreamPhase::STREAMING) {
        VlaChunkPacketV1 incoming{}; const auto pr = watchdog_.Poll(writer_gate_.Ring(), now_ns, incoming); dropped_chunks_ += pr.dropped_chunks;
        if (pr.state == VlaLeaseState::Active) {
            if (pr.new_chunk) { active_chunk_ = incoming; has_active_chunk_ = true; ++accepted_chunks_; last_chunk_id_ = incoming.meta.chunk_id; }
            effective_expiry_ns_ = pr.effective_expiry_ns; phase_ = VlaStreamPhase::STREAMING;
        } else if (pr.state == VlaLeaseState::WaitingFirstChunk) {
            if (now_ns < arm_now_ns_) EnterStop2(VlaRejectReason::InvalidTimestamp, "clock_backward", false);
            else if ((now_ns - arm_now_ns_) > cfg_.first_chunk_timeout_ns) EnterStop2(VlaRejectReason::LeaseExpired, "first_chunk_timeout", false);
            else { out_cmd.opcode = RT_OP_SETPOINT; for (int i = 0; i < nj; ++i) { out_cmd.q[i] = fb_q[static_cast<std::size_t>(i)]; out_cmd.qd[i] = 0.0; } return; }
        } else EnterStop2(pr.reject, ToString(pr.reject), false);
    }
    VlaRuckigStepOutputPod oout{}; VlaRuckigStatus ost = VlaRuckigStatus::CALCULATION_FAILED; otg_step_q_ = otg_q_; otg_step_qd_ = otg_qd_;
    if (phase_ == VlaStreamPhase::STREAMING && has_active_chunk_) {
        ost = otg_.StepFromChunk(active_chunk_, now_ns, oout);
        if (ost != VlaRuckigStatus::OK && ost != VlaRuckigStatus::STOP2_ACTIVE && ost != VlaRuckigStatus::STOP2_STANDSTILL) EnterStop2(VlaRejectReason::InvalidWaypoint, "ruckig_step_failed", false); else { otg_q_ = oout.q; otg_qd_ = oout.qd; otg_qdd_ = oout.qdd; }
    }
    NdofCbfInputPod cbf_in{}; cbf_in.current_q = fb_q; cbf_in.current_qd = fb_qd; cbf_in.current_qdd = cur_qdd_; cbf_in.has_current_qdd = 1u; cbf_in.tcp_xyz_mm = tcp_xyz_; cbf_in.tcp_rpy_rad = tcp_rpy_; fdcc_active_this_tick_ = false;
    if (phase_ == VlaStreamPhase::STREAMING && has_active_chunk_) {
        const bool use_wp = (chain_.positioner_configured != 0u || chain_.ext_dof > chain_.ext_track_count);
        const Mat3 r_w_wp = use_wp ? WorldToWpRot(world_to_tcp, wp_to_tcp) : Mat3{1, 0, 0, 0, 1, 0, 0, 0, 1};
        FtWrenchFeedbackV1 ft_fdcc = ft_fb; if (use_wp && fdcc_cfg_.ft_wrench_frame == VLA_FRAME_WORKPIECE) RotT6InPlace(r_w_wp, ft_fdcc.wrench_tcp_comp_n_nm);
        const auto& wp = active_chunk_.wp[std::min<uint16_t>(oout.target_waypoint_idx, static_cast<uint16_t>(active_chunk_.meta.horizon - 1u))];
        const bool use_w = (ost == VlaRuckigStatus::OK) && ((wp.flags & (VLA_WP_HAS_WRENCH | VLA_WP_COMPLIANCE_EN)) != 0u);
        std::array<double, 6> f_des{}; if (use_w) for (std::size_t k = 0; k < 6u; ++k) f_des[k] = static_cast<double>(wp.wrench_d_n_nm[k]);
        const uint8_t fmask = use_w ? wp.force_axis_mask : 0u; uint8_t wframe = use_w ? wp.wrench_frame : fdcc_cfg_.working_frame;
        if (use_w && use_wp && fdcc_cfg_.working_frame == VLA_FRAME_WORKPIECE && wframe == VLA_FRAME_BASE) { RotT6InPlace(r_w_wp, f_des.data()); wframe = VLA_FRAME_WORKPIECE; }
        if (cfg_.branch == VlaControlBranch::BRANCH_5A_CARTESIAN_FDCC_CBF) {
            FdccCartesianInputPod cin{};
            for (int r = 0; r < 6; ++r) { double tw = 0.0; for (int c = 0; c < nj; ++c) tw += j_rel[11u * static_cast<std::size_t>(r) + static_cast<std::size_t>(c)] * oout.qd[static_cast<std::size_t>(c)]; cin.xd_nom_mps_rads[static_cast<std::size_t>(r)] = (r < 3) ? (tw * 1.0e-3) : tw; }
            cin.f_desired_n_nm = f_des; cin.work_to_tcp = wp_to_tcp; cin.force_axis_mask = fmask; cin.desired_wrench_frame = wframe;
            FdccCartesianOutputPod cout{}; const FdccStatus fst = fdcc_.StepCartesian(cin, ft_fdcc, now_ns, cout);
            if (fst != FdccStatus::OK) { MarkFdccFtFault(last_ft_, fst); EnterStop2(MapFdccReject(fst), robotcore::rt::ToString(fst), false); }
            else { cbf_in.mode = NdofCbfObjectiveMode::DESIRED_TWIST_WORKCELL; cbf_in.desired_twist_wp = cout.xd_cmd_qp_mmps_rads; for (double v : cout.delta_xd_mps_rads) if (std::fabs(v) > kZeroVelTol) fdcc_active_this_tick_ = true; }
        } else {
            FdccJointInputPod jin{oout.q, oout.qd, j_rel, wp_to_tcp, f_des, fmask, wframe, {}};
            FdccJointOutputPod jout{}; const FdccStatus fst = fdcc_.StepJoint(jin, ft_fdcc, now_ns, jout);
            if (fst != FdccStatus::OK) { MarkFdccFtFault(last_ft_, fst); EnterStop2(MapFdccReject(fst), robotcore::rt::ToString(fst), false); }
            else { cbf_in.mode = NdofCbfObjectiveMode::NOMINAL_JOINT_VEL_OSCBF; cbf_in.nominal_qd = jout.qd_virt; if (MaxAbsN(jout.delta_qd, nj) > kZeroVelTol) fdcc_active_this_tick_ = true; }
        }
    }
    NdofCbfConfigPod step_cbf_cfg = cbf_cfg_;
    if (phase_ == VlaStreamPhase::STOPPING_STOP2) {
        if (!stop2_otg_synced_) { if (otg_.SyncFromFeedback(fb_q, fb_qd, cur_qdd_) != VlaRuckigStatus::OK) { out_cmd.opcode = RT_OP_NONE; EnterStop2(VlaRejectReason::InvalidWaypoint, "ruckig_stop2_sync_failed", true); return; } otg_q_ = otg_step_q_ = fb_q; otg_qd_ = otg_step_qd_ = fb_qd; otg_qdd_ = cur_qdd_; stop2_otg_synced_ = true; }
        ost = otg_.StepStop2(oout);
        if (ost != VlaRuckigStatus::STOP2_ACTIVE && ost != VlaRuckigStatus::STOP2_STANDSTILL) { out_cmd.opcode = RT_OP_NONE; EnterStop2(VlaRejectReason::InvalidWaypoint, "ruckig_stop2_failed", true); return; }
        otg_q_ = oout.q; otg_qd_ = oout.qd; otg_qdd_ = oout.qdd; cbf_in.mode = NdofCbfObjectiveMode::NOMINAL_JOINT_VEL_OSCBF; cbf_in.nominal_qd = oout.qd; step_cbf_cfg.nullspace_limit_gain = 0.0;
    }

    NdofCbfSolutionPod sol{};
    const NdofCbfStatus cst = SolveNdofCbfQp11(chain_, qp_limits_, dyn_limits_, step_cbf_cfg, cbf_in, sol, has_zones_ ? &zones_ : nullptr);
    if (cst != NdofCbfStatus::OK && cst != NdofCbfStatus::BACKUP_BRAKING) { out_cmd.opcode = RT_OP_NONE; EnterStop2(VlaRejectReason::InvalidWaypoint, "cbf_qp_failed", true); return; }
    if (cst == NdofCbfStatus::BACKUP_BRAKING) ++cbf_backup_ticks_; if (sol.cbf_intervened != 0u) ++cbf_intervened_ticks_;
    last_cbf_sol_ = sol; out_cmd.opcode = RT_OP_SETPOINT;
    for (int i = 0; i < nj; ++i) { out_cmd.q[i] = sol.next_q[static_cast<std::size_t>(i)]; out_cmd.qd[i] = sol.dq_dt[static_cast<std::size_t>(i)]; }
    if (phase_ == VlaStreamPhase::STOPPING_STOP2 && ost == VlaRuckigStatus::STOP2_STANDSTILL && MaxAbsN(sol.dq_dt, nj) <= kZeroVelTol) out_finished = true;
}

void VlaServoStreamEngine::OnPostPrepare(const PreparedCycle& prep, const RtCycle& rt_cycle) noexcept {
    last_verdict_ = prep.safety.verdict; last_violation_code_ = prep.safety.violation_code; last_v2_diag_ = rt_cycle.GetLastV2Diagnostics();
    if (prep.safety.verdict == RT_VERDICT_ACCEPT) ++accept_ticks_; else if (prep.safety.verdict == RT_VERDICT_CLAMP) ++clamp_ticks_; else ++reject_ticks_;
    cur_qdd_ = rt_cycle.GetLastAppliedAcceleration();
    const bool hard_fb = rolled_back_this_tick_ || last_cbf_sol_.active_cbf_constraints != 0u || last_cbf_sol_.backup_active != 0u || prep.safety.verdict != RT_VERDICT_ACCEPT;
    if ((hard_fb || last_cbf_sol_.cbf_intervened != 0u || last_cbf_sol_.active_box_constraints != 0u) && prep.publish && prep.command.opcode == RT_OP_SETPOINT) {
        std::array<double, 11> sq{}, sqd{}, oq{}, oqd{}, oqdd{};
        const bool dec_otg = fdcc_active_this_tick_ && !rolled_back_this_tick_ && prep.safety.verdict == RT_VERDICT_ACCEPT; bool otg_chg = !dec_otg;
        for (int i = 0; i < safety_cfg_.num_joints && i < 11; ++i) {
            const auto u = static_cast<std::size_t>(i); sq[u] = prep.command.q[i]; sqd[u] = prep.command.qd[i];
            if (!dec_otg) { oq[u] = sq[u]; oqd[u] = sqd[u]; oqdd[u] = cur_qdd_[u]; continue; }
            const double vn = otg_qd_[u], ve = (vn >= 0.0) ? std::clamp(sqd[u], 0.0, vn) : std::clamp(sqd[u], vn, 0.0);
            if (std::fabs(ve - vn) > 1.0e-3 * std::max(0.05, std::fabs(vn))) { otg_chg = true; oqd[u] = ve; oq[u] = std::clamp(otg_step_q_[u] + 0.5 * (otg_step_qd_[u] + ve) * dt_s_, safety_cfg_.q_min[u], safety_cfg_.q_max[u]); oqdd[u] = (dt_s_ > 0.0) ? std::clamp((ve - otg_step_qd_[u]) / dt_s_, -safety_cfg_.qdd_max[u], safety_cfg_.qdd_max[u]) : 0.0; }
            else { oq[u] = otg_q_[u]; oqd[u] = otg_qd_[u]; oqdd[u] = otg_qdd_[u]; }
        }
        if (otg_chg && otg_.SyncFromFeedback(oq, oqd, oqdd) == VlaRuckigStatus::OK) { otg_q_ = oq; otg_qd_ = oqd; otg_qdd_ = oqdd; }
        if (!rolled_back_this_tick_ && (!fdcc_active_this_tick_ || hard_fb)) fdcc_.Rollback(sq, sqd, 1u, 0u);
    }
    rolled_back_this_tick_ = false;
}

const char* VlaServoStreamEngine::FtWrenchFrameName() const noexcept {
    if (!external_ft_active_) return "base";
    if (fdcc_cfg_.ft_wrench_frame == VLA_FRAME_TCP) return "tcp";
    if (fdcc_cfg_.ft_wrench_frame == VLA_FRAME_WORKPIECE) {
        const bool use_wp = (chain_.positioner_configured != 0u || chain_.ext_dof > chain_.ext_track_count);
        return use_wp ? "base" : "workpiece";
    }
    return "base";
}

VlaStreamTelemetry VlaServoStreamEngine::Telemetry() const noexcept {
    VlaStreamTelemetry t{};
    t.lane = writer_gate_.Lane(); t.branch = cfg_.branch; t.phase = phase_; t.session_epoch = session_epoch_; t.last_chunk_id = last_chunk_id_;
    t.effective_expiry_ns = effective_expiry_ns_; t.max_lease_ns = cfg_.policy.max_lease_ns; t.accepted_chunks = accepted_chunks_; t.dropped_chunks = dropped_chunks_;
    t.blocked_shadow_writes = writer_gate_.BlockedShadowWrites(); t.pushed_chunks = writer_gate_.PushedChunks(); t.ring_full_drops = writer_gate_.RingFullDrops();
    t.accept_ticks = accept_ticks_; t.clamp_ticks = clamp_ticks_; t.reject_ticks = reject_ticks_; t.cbf_intervened_ticks = cbf_intervened_ticks_;
    t.cbf_backup_ticks = cbf_backup_ticks_; t.rt_rollbacks = rt_rollbacks_; t.active_joints = cfg_.policy.active_joints; t.trusted_authority_cap_pct = cfg_.policy.trusted_authority_cap_pct;
    t.last_verdict = last_verdict_; t.last_violation_code = last_violation_code_; t.last_reject_reason = last_reject_reason_; t.last_v2_reason = last_v2_diag_.reason;
    CopyReason(t.last_stop_reason, last_stop_reason_); t.weld_arc_locked_off = cfg_.weld_arc_locked_off; t.contact_in_contact = last_contact_res_.in_contact;
    t.contact_overload_latched = contact_wall_.IsOverloadLatched(); t.contact_normal_force_n = last_contact_res_.unclamped_normal_force_n; t.tank_energy_j = fdcc_.TankEnergyJ();
    for (std::size_t i = 0; i < 6u; ++i) t.ft_wrench_tcp_n_nm[i] = last_ft_.wrench_tcp_comp_n_nm[i];
    t.ft_status_flags = last_ft_.status_flags; return t;
}
}  // namespace robotcontroller::exec

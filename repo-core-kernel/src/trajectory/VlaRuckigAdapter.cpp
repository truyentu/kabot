#ifndef _USE_MATH_DEFINES
#define _USE_MATH_DEFINES
#endif
#include "robotcore/trajectory/VlaRuckigAdapter.hpp"
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <memory>
#include <new>
#include <numeric>
#include <optional>

#if defined(_MSC_VER)
#pragma warning(push)
#pragma warning(disable : 4100 4127 4244 4245 4324 4458 4702)
#elif defined(__GNUC__) || defined(__clang__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-parameter"
#pragma GCC diagnostic ignored "-Wsign-compare"
#endif
#include <ruckig/calculator_target.hpp>
#if defined(_MSC_VER)
#pragma warning(pop)
#elif defined(__GNUC__) || defined(__clang__)
#pragma GCC diagnostic pop
#endif

namespace robotcore::trajectory {
namespace {

constexpr std::size_t kDofs = static_cast<std::size_t>(safety::MAX_JOINTS);
constexpr uint64_t kMaxActionDtNs = 200000000ULL;
constexpr double kStandstillEps = 1.0e-12;
constexpr double kTimeEps = 1.0e-12;

bool Finite(double v) noexcept { return std::isfinite(v); }
double CleanZero(double v) noexcept { return (v == 0.0) ? 0.0 : v; }
bool AllZeroBytes(const uint8_t* ptr, std::size_t len) noexcept {
    uint8_t acc = 0u;
    for (std::size_t i = 0; i < len; ++i) acc |= ptr[i];
    return acc == 0u;
}
bool ValidAdapterConfig(const VlaRuckigConfigPod& c) noexcept {
    return Finite(c.stop2_boundary_eps) && c.stop2_boundary_eps >= 0.0 && c.max_obs_age_ns > 0ULL &&
           c.trusted_authority_cap_pct <= 100u && AllZeroBytes(c.reserved, sizeof(c.reserved));
}

struct VlaRuckigImpl {
    ruckig::TargetCalculator<kDofs> calculator;
    ruckig::InputParameter<kDofs> input;
    ruckig::Trajectory<kDofs> trajs[2];
    safety::SafetyConfig safety_cfg{};
    safety::SafetyDynamicLimitsPod dyn_limits{};
    VlaRuckigConfigPod adapter_cfg{};
    double dt_s = 0.0, traj_time_s = 0.0;
    std::array<double, kDofs> cur_q{}, cur_qd{}, cur_qdd{}, last_clamped_af{};
    uint64_t cached_epoch = 0ULL, cached_chunk_id = 0ULL, cached_t_obs_ns = 0ULL, cached_t_publish_ns = 0ULL, last_now_ns = 0ULL;
    uint64_t tail_brake_epoch = 0ULL, tail_brake_chunk_id = 0ULL;
    uint16_t cached_target_idx = 0u;
    VlaRuckigMode mode = VlaRuckigMode::IDLE;
    uint8_t outside_braking_set = 0u, active_traj = 0u;
    bool configured = false, traj_valid = false, has_last_now = false, has_last_chunk = false, tail_brake_latched = false;
};

static_assert(sizeof(VlaRuckigImpl) <= kVlaRuckigStorageBytes && alignof(VlaRuckigImpl) <= 64u);
VlaRuckigImpl* ImplPtr(uint8_t* s) noexcept { return std::launder(reinterpret_cast<VlaRuckigImpl*>(s)); }
const VlaRuckigImpl* ImplPtr(const uint8_t* s) noexcept { return std::launder(reinterpret_cast<const VlaRuckigImpl*>(s)); }

bool ValidateChunkPacket(const VlaRuckigImpl& impl, const VlaChunkPacketV1& pkt, uint64_t now_ns) noexcept {
    const auto& m = pkt.meta;
    const int n = impl.safety_cfg.num_joints;
    const bool same_active_chunk = impl.has_last_chunk &&
        m.session_epoch == impl.cached_epoch && m.chunk_id == impl.cached_chunk_id &&
        m.t_obs_ns == impl.cached_t_obs_ns && m.t_publish_ns == impl.cached_t_publish_ns;
    if (m.header.magic != VLA_MAGIC_V1 || m.header.abi_version != VLA_ABI_VERSION_V1 ||
        m.header.struct_size != sizeof(VlaChunkPacketV1) || m.header.reserved != 0u ||
        !AllZeroBytes(m.reserved_flags, sizeof(m.reserved_flags)) || !AllZeroBytes(m.reserved, sizeof(m.reserved)) ||
        m.session_epoch == 0ULL || m.chunk_id == 0ULL ||
        (impl.has_last_chunk && (m.session_epoch < impl.cached_epoch ||
            (m.session_epoch == impl.cached_epoch && m.chunk_id < impl.cached_chunk_id))) ||
        m.t_obs_ns > m.t_publish_ns || m.t_publish_ns > now_ns || now_ns > m.lease_expiry_ns ||
        m.t_publish_ns - m.t_obs_ns > impl.adapter_cfg.max_obs_age_ns ||
        (!same_active_chunk && now_ns - m.t_obs_ns > impl.adapter_cfg.max_obs_age_ns) ||
        static_cast<uint64_t>(m.action_dt_ns) < impl.safety_cfg.cycle_ns ||
        static_cast<uint64_t>(m.action_dt_ns) > kMaxActionDtNs ||
        m.horizon < 1u || m.horizon > VLA_MAX_HORIZON ||
        m.execute_horizon_s < 1u || m.execute_horizon_s > m.horizon || m.est_delay_d > m.horizon ||
        static_cast<int>(m.active_joints) != n || m.coord_mode > VLA_COORD_HYBRID_COMPLIANCE ||
        m.authority_pct > impl.adapter_cfg.trusted_authority_cap_pct) return false;
    for (uint16_t k = 0; k < m.horizon; ++k) {
        const auto& w = pkt.wp[k];
        if ((w.flags & ~VLA_WP_FLAGS_MASK) != 0u || (w.force_axis_mask & ~VLA_FORCE_MASK_VALID) != 0u ||
            w.wrench_frame > VLA_FRAME_WORKPIECE || !AllZeroBytes(w.reserved, sizeof(w.reserved))) return false;
        const bool hv = (w.flags & VLA_WP_HAS_VEL) != 0u, ha = (w.flags & VLA_WP_HAS_ACC) != 0u,
                   hw = (w.flags & VLA_WP_HAS_WRENCH) != 0u;
        for (int j = 0; j < safety::MAX_JOINTS; ++j) {
            const auto u = static_cast<std::size_t>(j);
            if (!Finite(w.q[j]) || !Finite(w.qd[j]) || !Finite(w.qdd[j])) return false;
            if (j >= n ? (w.q[j] != 0.0 || w.qd[j] != 0.0 || w.qdd[j] != 0.0)
                       : (w.q[j] < impl.safety_cfg.q_min[u] || w.q[j] > impl.safety_cfg.q_max[u] ||
                          (!hv && w.qd[j] != 0.0) || (!ha && w.qdd[j] != 0.0))) return false;
        }
        for (int a = 0; a < 6; ++a)
            if (!std::isfinite(w.wrench_d_n_nm[a]) || (!hw && w.wrench_d_n_nm[a] != 0.0f)) return false;
    }
    for (uint16_t k = m.horizon; k < VLA_MAX_HORIZON; ++k)
        if (!AllZeroBytes(reinterpret_cast<const uint8_t*>(&pkt.wp[k]), sizeof(VlaActionWaypointV1))) return false;
    return true;
}

void PrepareLimitsAndCurrent(const VlaRuckigImpl& impl, ruckig::InputParameter<kDofs>& inp) noexcept {
    inp.duration_discretization = ruckig::DurationDiscretization::Continuous;
    inp.per_dof_control_interface = std::nullopt; inp.per_dof_synchronization = std::nullopt;
    inp.min_velocity = inp.min_acceleration = std::nullopt; inp.minimum_duration = std::nullopt;
    const std::size_t n = static_cast<std::size_t>(impl.safety_cfg.num_joints);
    for (std::size_t i = 0; i < kDofs; ++i) {
        const bool act = (i < n);
        inp.enabled[i] = act;
        inp.current_position[i] = act ? impl.cur_q[i] : 0.0;
        inp.current_velocity[i] = act ? impl.cur_qd[i] : 0.0;
        inp.current_acceleration[i] = act ? impl.cur_qdd[i] : 0.0;
        inp.target_position[i] = inp.target_velocity[i] = inp.target_acceleration[i] = 0.0;
        inp.max_velocity[i] = act ? impl.safety_cfg.qd_max[i] : 1.0;
        inp.max_acceleration[i] = act ? impl.safety_cfg.qdd_max[i] : 1.0;
        inp.max_jerk[i] = act ? impl.dyn_limits.j_max[i] : 1.0;
    }
}

bool IsAtStandstill(const VlaRuckigImpl& impl) noexcept {
    for (std::size_t i = 0, n = static_cast<std::size_t>(impl.safety_cfg.num_joints); i < n; ++i)
        if (std::abs(impl.cur_qd[i]) > kStandstillEps || std::abs(impl.cur_qdd[i]) > kStandstillEps) return false;
    return true;
}

bool SampleAndCommitStep(
    VlaRuckigImpl& impl, const ruckig::Trajectory<kDofs>& traj, double next_t,
    VlaRuckigMode mode, uint16_t target_idx, const std::array<double, kDofs>& clamped_af,
    uint8_t outside_omega, uint8_t new_calc, bool snap_stop, VlaRuckigStepOutputPod& out) noexcept {
    const double dur = traj.get_duration();
    if (!Finite(dur) || dur < 0.0 || !Finite(next_t) || next_t < 0.0) return false;
    const bool at_end = (next_t >= dur - kTimeEps);
    const double eval_t = (dur == 0.0) ? 0.0 : std::min(next_t, dur);
    std::array<double, kDofs> p{}, v{}, a{}, j{}; std::size_t sec = 0u;
    traj.at_time(eval_t, p, v, a, j, sec);
    VlaRuckigStepOutputPod cand{};
    cand.trajectory_duration_s = CleanZero(dur); cand.target_waypoint_idx = target_idx;
    cand.mode = mode; cand.outside_braking_set = outside_omega; cand.new_calculation = new_calc;
    for (std::size_t i = 0, n = static_cast<std::size_t>(impl.safety_cfg.num_joints); i < n; ++i) {
        if (!Finite(p[i]) || !Finite(v[i]) || !Finite(a[i]) || !Finite(j[i])) return false;
        const bool snap = snap_stop && at_end && std::abs(v[i]) <= 1.0e-7 && std::abs(a[i]) <= 1.0e-7;
        const bool rest = snap || (snap_stop && std::abs(v[i]) <= kStandstillEps &&
                                   std::abs(a[i]) <= kStandstillEps && std::abs(j[i]) <= kStandstillEps);
        double q_i = p[i];
        if (rest) {
            const double q_lo = impl.safety_cfg.q_min[i], q_hi = impl.safety_cfg.q_max[i];
            const double q_tol = std::max(1.0e-12, 16.0 * std::numeric_limits<double>::epsilon() *
                std::max(1.0, std::max(std::abs(q_lo), std::abs(q_hi))));
            if (q_i > q_hi && q_i - q_hi <= q_tol) q_i = q_hi;
            else if (q_i < q_lo && q_lo - q_i <= q_tol) q_i = q_lo;
        }
        cand.q[i] = CleanZero(q_i); cand.qd[i] = snap ? 0.0 : CleanZero(v[i]);
        cand.qdd[i] = snap ? 0.0 : CleanZero(a[i]); cand.qddd[i] = snap ? 0.0 : CleanZero(j[i]);
        cand.clamped_target_af[i] = CleanZero(clamped_af[i]);
    }
    impl.cur_q = cand.q; impl.cur_qd = cand.qd; impl.cur_qdd = cand.qdd;
    impl.last_clamped_af = cand.clamped_target_af;
    impl.traj_time_s = eval_t; impl.mode = mode; impl.outside_braking_set = outside_omega;
    out = cand;
    return true;
}

VlaRuckigStatus ExecuteStop2(VlaRuckigImpl& impl, VlaRuckigStepOutputPod& out, bool tail_brake, uint16_t target_idx) noexcept {
    const std::size_t n = static_cast<std::size_t>(impl.safety_cfg.num_joints);
    const double eps = impl.adapter_cfg.stop2_boundary_eps;
    if (IsAtStandstill(impl)) {
        VlaRuckigStepOutputPod cand{};
        bool near_b = false, out_w = false;
        for (std::size_t i = 0; i < n; ++i) {
            impl.cur_qd[i] = impl.cur_qdd[i] = 0.0;
            cand.q[i] = CleanZero(impl.cur_q[i]);
            if (impl.cur_q[i] < impl.safety_cfg.q_min[i] + eps || impl.cur_q[i] > impl.safety_cfg.q_max[i] - eps) near_b = true;
            if (impl.cur_q[i] < impl.safety_cfg.q_min[i] || impl.cur_q[i] > impl.safety_cfg.q_max[i]) out_w = true;
        }
        const bool was_stop2 = (impl.mode == VlaRuckigMode::STOP2_POSITION || impl.mode == VlaRuckigMode::STOP2_VELOCITY);
        const bool was_brake = was_stop2 || impl.mode == VlaRuckigMode::TAIL_BRAKE;
        cand.target_waypoint_idx = target_idx;
        cand.mode = tail_brake ? VlaRuckigMode::TAIL_BRAKE
            : (was_stop2 ? impl.mode : (near_b ? VlaRuckigMode::STOP2_POSITION : VlaRuckigMode::STOP2_VELOCITY));
        cand.outside_braking_set = ((was_brake && impl.outside_braking_set != 0u) || out_w) ? 1u : 0u;
        impl.mode = cand.mode; impl.outside_braking_set = cand.outside_braking_set;
        impl.traj_valid = false; out = cand;
        return VlaRuckigStatus::STOP2_STANDSTILL;
    }
    const bool active_stop = impl.traj_valid && (impl.mode == VlaRuckigMode::STOP2_VELOCITY ||
        impl.mode == VlaRuckigMode::STOP2_POSITION || (tail_brake && impl.mode == VlaRuckigMode::TAIL_BRAKE));
    const std::array<double, kDofs> zero_af{};
    if (!active_stop) {
        std::array<safety::JerkStoppingEnvelopePod, kDofs> envs{};
        bool near_boundary = false, outside_omega = false;
        for (std::size_t i = 0; i < n; ++i) {
            safety::JerkStoppingEnvelopePod env_ex{};
            if (!safety::ComputeJerkLimitedStoppingEnvelope(impl.cur_qd[i], impl.cur_qdd[i],
                    impl.safety_cfg.qdd_max[i], impl.dyn_limits.j_max[i], impl.dyn_limits.braking_margin_scale, envs[i]) ||
                !safety::ComputeJerkLimitedStoppingEnvelope(impl.cur_qd[i], impl.cur_qdd[i],
                    impl.safety_cfg.qdd_max[i], impl.dyn_limits.j_max[i], 1.0, env_ex)) return VlaRuckigStatus::CALCULATION_FAILED;
            if (impl.cur_q[i] + envs[i].min_delta_q < impl.safety_cfg.q_min[i] + eps ||
                impl.cur_q[i] + envs[i].max_delta_q > impl.safety_cfg.q_max[i] - eps) near_boundary = true;
            if (impl.cur_q[i] + env_ex.min_delta_q < impl.safety_cfg.q_min[i] ||
                impl.cur_q[i] + env_ex.max_delta_q > impl.safety_cfg.q_max[i]) outside_omega = true;
        }
        PrepareLimitsAndCurrent(impl, impl.input);
        impl.input.synchronization = ruckig::Synchronization::None;
        impl.input.control_interface = near_boundary ? ruckig::ControlInterface::Position : ruckig::ControlInterface::Velocity;
        for (std::size_t i = 0; i < n; ++i) {
            impl.input.target_position[i] = std::clamp(
                impl.cur_q[i] + envs[i].final_delta_q, impl.safety_cfg.q_min[i], impl.safety_cfg.q_max[i]);
        }
        const uint8_t next_slot = static_cast<uint8_t>(impl.active_traj ^ 1u);
        auto& cand_traj = impl.trajs[next_slot];
        bool interrupted = false;
        if (!impl.input.validate<false>(false, true) ||
            impl.calculator.calculate<false>(impl.input, cand_traj, impl.dt_s, interrupted) != ruckig::Result::Working) {
            return VlaRuckigStatus::CALCULATION_FAILED;
        }
        const VlaRuckigMode sm = tail_brake ? VlaRuckigMode::TAIL_BRAKE
            : (near_boundary ? VlaRuckigMode::STOP2_POSITION : VlaRuckigMode::STOP2_VELOCITY);
        if (!SampleAndCommitStep(impl, cand_traj, impl.dt_s, sm, target_idx,
                                 zero_af, outside_omega ? 1u : 0u, 1u, true, out)) return VlaRuckigStatus::CALCULATION_FAILED;
        impl.active_traj = next_slot;
    } else if (!SampleAndCommitStep(impl, impl.trajs[impl.active_traj], impl.traj_time_s + impl.dt_s, impl.mode,
                                    target_idx, zero_af, impl.outside_braking_set, 0u, true, out)) {
        return VlaRuckigStatus::CALCULATION_FAILED;
    }
    impl.traj_valid = (impl.traj_time_s < impl.trajs[impl.active_traj].get_duration() - kTimeEps);
    return IsAtStandstill(impl) ? VlaRuckigStatus::STOP2_STANDSTILL : VlaRuckigStatus::STOP2_ACTIVE;
}

VlaRuckigStatus CommitTailStop(
    VlaRuckigImpl& impl, const VlaChunkHeaderV1& m, uint16_t idx, uint64_t now_ns, VlaRuckigStepOutputPod& out) noexcept {
    const VlaRuckigStatus st = ExecuteStop2(impl, out, true, idx);
    if (st == VlaRuckigStatus::STOP2_ACTIVE || st == VlaRuckigStatus::STOP2_STANDSTILL) {
        impl.cached_epoch = m.session_epoch; impl.cached_chunk_id = m.chunk_id;
        impl.cached_t_obs_ns = m.t_obs_ns; impl.cached_t_publish_ns = m.t_publish_ns;
        impl.cached_target_idx = idx; impl.has_last_chunk = true;
        impl.tail_brake_epoch = m.session_epoch; impl.tail_brake_chunk_id = m.chunk_id;
        impl.tail_brake_latched = true; impl.has_last_now = true; impl.last_now_ns = now_ns;
    }
    return st;
}

}  // namespace

const char* ToString(VlaRuckigStatus status) noexcept {
    static constexpr const char* kNames[] = {"OK", "STOP2_ACTIVE", "STOP2_STANDSTILL", "NOT_CONFIGURED",
        "INVALID_CONFIG", "INVALID_PACKET", "INVALID_STATE", "CALCULATION_FAILED"};
    const auto idx = static_cast<std::size_t>(status);
    return (idx < sizeof(kNames) / sizeof(kNames[0])) ? kNames[idx] : "UNKNOWN";
}
const char* ToString(VlaRuckigMode mode) noexcept {
    static constexpr const char* kNames[] = {"IDLE", "TRACKING", "TAIL_BRAKE", "STOP2_VELOCITY", "STOP2_POSITION"};
    const auto idx = static_cast<std::size_t>(mode);
    return (idx < sizeof(kNames) / sizeof(kNames[0])) ? kNames[idx] : "UNKNOWN";
}

double ClampTargetAccelerationTwoSided(
    double af_wanted, double vf, double v_min, double v_max, double a_max, double j_max) noexcept {
    if (!Finite(af_wanted) || !Finite(vf) || !Finite(v_min) || !Finite(v_max) ||
        !Finite(a_max) || !Finite(j_max) || !(a_max > 0.0) || !(j_max > 0.0) ||
        !(v_min <= v_max) || vf < v_min || vf > v_max) return 0.0;
    constexpr double kInvSqrt2 = 0.70710678118654752440, kSqrt2 = 1.41421356237309504880;
    const double dv_safe = std::min(
        std::max(0.0, std::nextafter(v_max, vf) - vf), std::max(0.0, vf - std::nextafter(v_min, vf)));
    if (!Finite(dv_safe) || dv_safe <= 0.0) return 0.0;

    const double s_j = std::sqrt(j_max), s_dv = std::sqrt(dv_safe), lim = (a_max * kInvSqrt2) / s_dv;
    const double a_bound = (!Finite(lim) || s_j < lim) ? std::min(a_max, (s_j * s_dv) * kSqrt2) : a_max;
    if (!Finite(a_bound) || a_bound <= 0.0) return 0.0;

    double af = std::clamp(af_wanted, -a_bound, a_bound);
    const auto violates = [&](double a_cand) noexcept -> bool {
        if (a_cand == 0.0) return false;
        const double abs_a = std::abs(a_cand), dv_eval = (abs_a / j_max) * (0.5 * abs_a);
        // Unabsorbed + strict interior ULP check prevents negative/zero-boundary Step 1 failures.
        if (!Finite(dv_eval) || dv_eval >= dv_safe || vf + dv_eval >= v_max || vf - dv_eval <= v_min) return true;
        const double a2 = a_cand * a_cand, two_j = 2.0 * j_max;
        if (Finite(a2) && Finite(two_j) && two_j > 0.0) {
            const double dv_r = a2 / two_j, two_j_dv = two_j * dv_safe;
            if (!Finite(dv_r) || dv_r >= dv_safe || (Finite(two_j_dv) && a2 >= two_j_dv) ||
                vf + dv_r >= v_max || vf - dv_r <= v_min) return true;
        }
        return false;
    };
    for (int iter = 0; iter < 32 && violates(af); ++iter) af = std::nextafter(af, 0.0);
    return CleanZero(violates(af) ? 0.0 : af);
}

VlaRuckigAdapter::VlaRuckigAdapter() noexcept {
    std::allocator<VlaRuckigImpl> alloc;
    std::allocator_traits<std::allocator<VlaRuckigImpl>>::construct(alloc, reinterpret_cast<VlaRuckigImpl*>(storage_));
}
VlaRuckigAdapter::~VlaRuckigAdapter() noexcept {
    std::allocator<VlaRuckigImpl> alloc;
    std::allocator_traits<std::allocator<VlaRuckigImpl>>::destroy(alloc, ImplPtr(storage_));
}

VlaRuckigStatus VlaRuckigAdapter::Configure(
    const safety::SafetyConfig& safety_cfg, const safety::SafetyDynamicLimitsPod& dyn_limits,
    const std::array<double, safety::MAX_JOINTS>& init_q, const VlaRuckigConfigPod& adapter_cfg) noexcept {
    if (!safety::IsValidSafetyDynamicLimits(safety_cfg, dyn_limits) || !ValidAdapterConfig(adapter_cfg) ||
        safety_cfg.cycle_ns > kMaxActionDtNs) return VlaRuckigStatus::INVALID_CONFIG;
    const double dt_s = static_cast<double>(safety_cfg.cycle_ns) * 1.0e-9;
    if (!Finite(dt_s) || !(dt_s > 0.0)) return VlaRuckigStatus::INVALID_CONFIG;
    const std::size_t n = static_cast<std::size_t>(safety_cfg.num_joints);
    for (std::size_t i = 0; i < kDofs; ++i)
        if (!Finite(init_q[i]) || (i < n ? (init_q[i] < safety_cfg.q_min[i] || init_q[i] > safety_cfg.q_max[i]) : (init_q[i] != 0.0)))
            return VlaRuckigStatus::INVALID_STATE;
    auto& impl = *ImplPtr(storage_);
    impl.safety_cfg = safety_cfg; impl.dyn_limits = dyn_limits; impl.adapter_cfg = adapter_cfg;
    impl.dt_s = dt_s; impl.cur_q = init_q;
    impl.cur_qd.fill(0.0); impl.cur_qdd.fill(0.0); impl.last_clamped_af.fill(0.0);
    impl.traj_time_s = 0.0; impl.cached_epoch = impl.cached_chunk_id = impl.cached_t_obs_ns = 0ULL;
    impl.cached_t_publish_ns = impl.last_now_ns = impl.tail_brake_epoch = impl.tail_brake_chunk_id = 0ULL;
    impl.cached_target_idx = 0u; impl.mode = VlaRuckigMode::IDLE; impl.outside_braking_set = impl.active_traj = 0u;
    impl.configured = true; impl.traj_valid = impl.has_last_now = impl.has_last_chunk = impl.tail_brake_latched = false;
    return VlaRuckigStatus::OK;
}

VlaRuckigStatus VlaRuckigAdapter::SyncFromFeedback(
    const std::array<double, safety::MAX_JOINTS>& fb_q, const std::array<double, safety::MAX_JOINTS>& fb_qd,
    const std::array<double, safety::MAX_JOINTS>& fb_qdd) noexcept {
    auto& impl = *ImplPtr(storage_);
    if (!impl.configured) return VlaRuckigStatus::NOT_CONFIGURED;
    const std::size_t n = static_cast<std::size_t>(impl.safety_cfg.num_joints);
    for (std::size_t i = 0; i < kDofs; ++i) {
        if (!Finite(fb_q[i]) || !Finite(fb_qd[i]) || !Finite(fb_qdd[i])) return VlaRuckigStatus::INVALID_STATE;
        if (i < n ? (fb_q[i] < impl.safety_cfg.q_min[i] || fb_q[i] > impl.safety_cfg.q_max[i])
                  : (fb_q[i] != 0.0 || fb_qd[i] != 0.0 || fb_qdd[i] != 0.0)) return VlaRuckigStatus::INVALID_STATE;
    }
    for (std::size_t i = 0; i < kDofs; ++i) {
        impl.cur_q[i] = (i < n) ? CleanZero(fb_q[i]) : 0.0;
        impl.cur_qd[i] = (i < n) ? CleanZero(fb_qd[i]) : 0.0;
        impl.cur_qdd[i] = (i < n) ? CleanZero(fb_qdd[i]) : 0.0;
    }
    impl.traj_valid = false; impl.traj_time_s = 0.0; impl.mode = VlaRuckigMode::IDLE; impl.outside_braking_set = 0u;
    return VlaRuckigStatus::OK;
}

VlaRuckigStatus VlaRuckigAdapter::StepFromChunk(
    const VlaChunkPacketV1& pkt, uint64_t now_ns, VlaRuckigStepOutputPod& out) noexcept {
    auto& impl = *ImplPtr(storage_);
    if (!impl.configured) return VlaRuckigStatus::NOT_CONFIGURED;
    if ((impl.has_last_now && now_ns < impl.last_now_ns) || !ValidateChunkPacket(impl, pkt, now_ns))
        return VlaRuckigStatus::INVALID_PACKET;
    const auto& m = pkt.meta;
    const uint64_t dt_wp_ns = static_cast<uint64_t>(m.action_dt_ns), elapsed_ns = now_ns - m.t_obs_ns;
    const uint64_t idx_u64 = elapsed_ns / dt_wp_ns, last_idx_u64 = static_cast<uint64_t>(m.horizon - 1u);
    const uint64_t span_ns = last_idx_u64 * dt_wp_ns;
    const uint16_t target_idx = static_cast<uint16_t>((idx_u64 >= last_idx_u64) ? last_idx_u64 : (idx_u64 + 1u));
    const bool latched_tail = impl.tail_brake_latched &&
        m.session_epoch == impl.tail_brake_epoch && m.chunk_id == impl.tail_brake_chunk_id;
    if (latched_tail || (elapsed_ns >= span_ns && m.horizon > 1u))
        return CommitTailStop(impl, m, (elapsed_ns >= span_ns) ? static_cast<uint16_t>(last_idx_u64) : target_idx, now_ns, out);

    const std::size_t n = static_cast<std::size_t>(impl.safety_cfg.num_joints);
    if (idx_u64 >= static_cast<uint64_t>(m.execute_horizon_s)) {
        const double t_rem_s = static_cast<double>(span_ns > elapsed_ns ? span_ns - elapsed_ns : 0ULL) * 1.0e-9;
        double max_stop_s = 0.0;
        for (std::size_t i = 0; i < n; ++i) {
            safety::JerkStoppingEnvelopePod env{};
            if (!safety::ComputeJerkLimitedStoppingEnvelope(impl.cur_qd[i], impl.cur_qdd[i],
                    impl.safety_cfg.qdd_max[i], impl.dyn_limits.j_max[i], impl.dyn_limits.braking_margin_scale, env))
                return VlaRuckigStatus::CALCULATION_FAILED;
            max_stop_s = std::max(max_stop_s, env.stopping_time_s);
        }
        if (t_rem_s <= max_stop_s + impl.dt_s) return CommitTailStop(impl, m, target_idx, now_ns, out);
    }

    const auto& active_traj = impl.trajs[impl.active_traj];
    if (impl.traj_valid && impl.mode == VlaRuckigMode::TRACKING &&
        impl.cached_epoch == m.session_epoch && impl.cached_chunk_id == m.chunk_id &&
        impl.cached_target_idx == target_idx && impl.traj_time_s + impl.dt_s <= active_traj.get_duration() + kTimeEps) {
        if (!SampleAndCommitStep(impl, active_traj, impl.traj_time_s + impl.dt_s, VlaRuckigMode::TRACKING,
                                 target_idx, impl.last_clamped_af, 0u, 0u, false, out))
            return VlaRuckigStatus::CALCULATION_FAILED;
        impl.has_last_now = true; impl.last_now_ns = now_ns;
        return VlaRuckigStatus::OK;
    }

    const auto& wp = pkt.wp[target_idx];
    const bool has_vel = (wp.flags & VLA_WP_HAS_VEL) != 0u, has_acc = (wp.flags & VLA_WP_HAS_ACC) != 0u;
    const double action_dt_s = static_cast<double>(dt_wp_ns) * 1.0e-9;
    PrepareLimitsAndCurrent(impl, impl.input);
    impl.input.control_interface = ruckig::ControlInterface::Position;
    impl.input.synchronization = ruckig::Synchronization::Time;
    const uint64_t target_rel_ns = static_cast<uint64_t>(target_idx) * dt_wp_ns;
    if (target_rel_ns > elapsed_ns) {
        const double min_dur_s = static_cast<double>(target_rel_ns - elapsed_ns) * 1.0e-9;
        if (Finite(min_dur_s) && min_dur_s > 0.0) impl.input.minimum_duration = min_dur_s;
    }

    std::array<double, kDofs> clamped_af{};
    for (std::size_t i = 0; i < n; ++i) {
        const double vmax = impl.safety_cfg.qd_max[i], amax = impl.safety_cfg.qdd_max[i], jmax = impl.dyn_limits.j_max[i];
        impl.input.target_position[i] = wp.q[i];
        double vf = 0.0;
        if (has_vel) {
            vf = std::clamp(wp.qd[i], -vmax, vmax);
        } else if (target_idx > 0u && static_cast<uint16_t>(target_idx + 1u) < m.horizon) {
            const double q_next = pkt.wp[target_idx + 1u].q[i], q_prev = pkt.wp[target_idx - 1u].q[i];
            const double dq = q_next - q_prev, raw_v = Finite(dq) ? (dq / (2.0 * action_dt_s)) : dq;
            vf = Finite(raw_v) ? std::clamp(raw_v, -vmax, vmax) : ((q_next >= q_prev) ? vmax : -vmax);
        }
        impl.input.target_velocity[i] = CleanZero(vf);
        clamped_af[i] = ClampTargetAccelerationTwoSided(has_acc ? wp.qdd[i] : 0.0, vf, -vmax, vmax, amax, jmax);
        impl.input.target_acceleration[i] = clamped_af[i];
    }

    const uint8_t next_slot = static_cast<uint8_t>(impl.active_traj ^ 1u);
    auto& cand_traj = impl.trajs[next_slot];
    bool interrupted = false;
    if (!impl.input.validate<false>(false, true)) return VlaRuckigStatus::CALCULATION_FAILED;
    ruckig::Result rc = impl.calculator.calculate<false>(impl.input, cand_traj, impl.dt_s, interrupted);
    if (rc != ruckig::Result::Working && impl.input.minimum_duration.has_value()) {
        impl.input.minimum_duration = std::nullopt;
        rc = impl.calculator.calculate<false>(impl.input, cand_traj, impl.dt_s, interrupted);
    }
    if (rc != ruckig::Result::Working ||
        !SampleAndCommitStep(impl, cand_traj, impl.dt_s, VlaRuckigMode::TRACKING,
                             target_idx, clamped_af, 0u, 1u, false, out)) return VlaRuckigStatus::CALCULATION_FAILED;
    impl.active_traj = next_slot; impl.tail_brake_latched = false;
    impl.cached_epoch = m.session_epoch; impl.cached_chunk_id = m.chunk_id;
    impl.cached_t_obs_ns = m.t_obs_ns; impl.cached_t_publish_ns = m.t_publish_ns;
    impl.cached_target_idx = target_idx;
    impl.traj_valid = impl.has_last_now = impl.has_last_chunk = true; impl.last_now_ns = now_ns;
    return VlaRuckigStatus::OK;
}

VlaRuckigStatus VlaRuckigAdapter::StepStop2(VlaRuckigStepOutputPod& out) noexcept {
    auto& impl = *ImplPtr(storage_);
    return impl.configured ? ExecuteStop2(impl, out, false, impl.cached_target_idx) : VlaRuckigStatus::NOT_CONFIGURED;
}
bool VlaRuckigAdapter::IsConfigured() const noexcept { return ImplPtr(storage_)->configured; }
int32_t VlaRuckigAdapter::ActiveJoints() const noexcept {
    const auto& impl = *ImplPtr(storage_);
    return impl.configured ? impl.safety_cfg.num_joints : 0;
}

}  // namespace robotcore::trajectory

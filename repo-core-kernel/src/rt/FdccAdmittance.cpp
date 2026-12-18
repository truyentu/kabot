#include "robotcore/rt/FdccAdmittance.hpp"
#include <cmath>
#include <cstring>
#include <limits>
namespace robotcore::rt {
namespace {
constexpr std::size_t kMaxJ = static_cast<std::size_t>(safety::MAX_JOINTS);
constexpr double kPi = 3.14159265358979323846, kSqrt2 = 1.41421356237309504880;
constexpr uint64_t kMaxCycleNs = 100000000ULL;
bool Fin(double v) noexcept { return std::isfinite(v); }
double CleanZero(double v) noexcept { return (v == 0.0) ? 0.0 : v; }
double MinD(double a, double b) noexcept { return (a < b) ? a : b; }
double MaxD(double a, double b) noexcept { return (a > b) ? a : b; }
double ClampD(double v, double lo, double hi) noexcept { return (v < lo) ? lo : ((v > hi) ? hi : v); }
template <std::size_t N> bool AllFin(const std::array<double, N>& a) noexcept { for (double v : a) if (!Fin(v)) return false; return true; }
template <std::size_t N> bool AllRange(const std::array<double, N>& a, std::size_t n, bool pos) noexcept {
    for (std::size_t i = 0; i < n; ++i) if (!Fin(a[i]) || (pos ? !(a[i] > 0.0) : (a[i] < 0.0))) return false;
    return true;
}
bool AllZeroBytes(const uint8_t* p, std::size_t n) noexcept { uint8_t acc = 0u; for (std::size_t i = 0; i < n; ++i) acc |= p[i]; return acc == 0u; }
double Dot6(const std::array<double, 6>& a, const std::array<double, 6>& b) noexcept { double s = 0.0; for (std::size_t i = 0; i < 6u; ++i) s += a[i] * b[i]; return s; }
bool ValidWorkToTcp(const std::array<double, 16>& t) noexcept {
    if (!AllFin(t) || std::abs(t[12]) > 1.0e-9 || std::abs(t[13]) > 1.0e-9 || std::abs(t[14]) > 1.0e-9 || std::abs(t[15] - 1.0) > 1.0e-9) return false;
    for (int r = 0; r < 3; ++r) for (int c = r; c < 3; ++c) {
        const auto rr = static_cast<std::size_t>(4 * r), cc = static_cast<std::size_t>(4 * c);
        const double d = t[rr] * t[cc] + t[rr + 1u] * t[cc + 1u] + t[rr + 2u] * t[cc + 2u];
        if (!Fin(d) || std::abs(d - (r == c ? 1.0 : 0.0)) > 1.0e-5) return false;
    }
    const double det = t[0] * (t[5] * t[10] - t[6] * t[9]) - t[1] * (t[4] * t[10] - t[6] * t[8]) + t[2] * (t[4] * t[9] - t[5] * t[8]);
    return Fin(det) && std::abs(det - 1.0) <= 1.0e-5;
}
FdccStatus RotateWrenchToWorking(uint8_t src_frame, uint8_t work_frame, const std::array<double, 16>& t, const double in_w[6], std::array<double, 6>& out_w) noexcept {
    if (src_frame > VLA_FRAME_WORKPIECE) return FdccStatus::INVALID_INPUT;
    if (src_frame != VLA_FRAME_TCP && src_frame != work_frame) return FdccStatus::FRAME_MISMATCH;
    if (src_frame == work_frame) { for (std::size_t i = 0; i < 6u; ++i) out_w[i] = in_w[i]; }
    else for (int r = 0; r < 3; ++r) {
        const auto rr = static_cast<std::size_t>(4 * r);
        out_w[static_cast<std::size_t>(r)] = t[rr] * in_w[0] + t[rr + 1u] * in_w[1] + t[rr + 2u] * in_w[2];
        out_w[static_cast<std::size_t>(r + 3)] = t[rr] * in_w[3] + t[rr + 1u] * in_w[4] + t[rr + 2u] * in_w[5];
    }
    return AllFin(out_w) ? FdccStatus::OK : FdccStatus::INVALID_INPUT;
}
void ProjectTaskMask(uint8_t tm, const std::array<double, 16>& t, std::array<double, 6>& v) noexcept {
    if (tm == 3u) { v[3] = v[4] = v[5] = 0.0; }
    else if (tm == 4u) { v[3] = v[4] = 0.0; }
    else if (tm == 5u) {
        const double zx = t[2], zy = t[6], zz = t[10], z2 = zx * zx + zy * zy + zz * zz;
        if (z2 > 1.0e-12) { const double p = (zx * v[3] + zy * v[4] + zz * v[5]) / z2; v[3] -= p * zx; v[4] -= p * zy; v[5] -= p * zz; }
    }
}
void ScaleAngularUniform(std::array<double, 6>& v, const std::array<double, 6>& lim) noexcept {
    double s = 1.0;
    for (std::size_t i = 3u; i < 6u; ++i) { const double av = std::abs(v[i]); if (av > lim[i] && av > 0.0) s = MinD(s, lim[i] / av); }
    if (s < 1.0) for (std::size_t i = 3u; i < 6u; ++i) v[i] *= s;
}
void ProjectAndClampCartVel(uint8_t tm, const std::array<double, 16>& t, const std::array<double, 6>& vmax, std::array<double, 6>& v) noexcept {
    ProjectTaskMask(tm, t, v);
    for (std::size_t i = 0; i < 3u; ++i) v[i] = ClampD(v[i], -vmax[i], vmax[i]);
    if (tm == 5u) ScaleAngularUniform(v, vmax);
    else for (std::size_t i = 3u; i < 6u; ++i) v[i] = ClampD(v[i], -vmax[i], vmax[i]);
}
struct FdccImpl {
    std::array<double, kMaxJ> q_min{}, q_max{}, qd_max{}, qdd_max{};
    FdccConfigPod cfg{};
    double dt_s = 0.001, tank_energy_j = 0.0, e_obs_j = 0.0, impact_timer_s = 0.0, prev_step_tank_energy_j = 0.0, prev_step_e_obs_j = 0.0;
    double lpf_b0 = 1.0, lpf_b1 = 0.0, lpf_b2 = 0.0, lpf_a1 = 0.0, lpf_a2 = 0.0;
    std::array<double, 6> lpf_z1{}, lpf_z2{}, delta_x{}, delta_xd{}, k_prev_cart{}, force_integral{}, last_ft_raw{}, last_ft_sensor{};
    std::array<double, kMaxJ> delta_q{}, delta_qd{}, q_virt{}, qd_virt{}, last_q_nom{}, k_prev_joint{};
    uint64_t last_now_ns = 0ULL, last_ft_ts_ns = 0ULL;
    int32_t num_joints = 0;
    uint32_t last_ft_seq = 0u, last_ft_flags = 0u, rollback_count = 0u;
    uint8_t configured = 0u, lpf_enabled = 0u, has_last_now = 0u, has_last_ft = 0u, in_contact = 0u, has_pending_step = 0u, active_branch = 0u, pad = 0u;
};
static_assert(std::is_trivially_copyable_v<FdccImpl> && std::is_standard_layout_v<FdccImpl> &&
              sizeof(FdccImpl) <= kFdccStorageBytes && alignof(FdccImpl) <= 64u);
FdccImpl LoadImpl(const uint8_t* storage) noexcept { FdccImpl st{}; std::memcpy(&st, storage, sizeof(st)); return st; }
void StoreImpl(uint8_t* storage, const FdccImpl& st) noexcept { std::memcpy(storage, &st, sizeof(st)); }

FdccStatus ValidateConfig(const safety::SafetyConfig& sc, const FdccConfigPod& c, double& out_dt_s) noexcept {
    if (sc.num_joints < 1 || sc.num_joints > safety::MAX_JOINTS || sc.num_external_axes < 0 ||
        sc.num_external_axes > safety::MAX_EXTERNAL_AXES || sc.cycle_ns == 0ULL || sc.cycle_ns > kMaxCycleNs) return FdccStatus::INVALID_CONFIG;
    const double dt_s = static_cast<double>(sc.cycle_ns) * 1.0e-9;
    const auto nj = static_cast<std::size_t>(sc.num_joints);
    if (!Fin(dt_s) || !(dt_s > 0.0) || dt_s > 0.1 || !AllFin(sc.q_min) || !AllFin(sc.q_max) ||
        !AllFin(sc.qd_max) || !AllFin(sc.qdd_max) || !AllRange(sc.qd_max, nj, true) || !AllRange(sc.qdd_max, nj, true)) return FdccStatus::INVALID_CONFIG;
    for (std::size_t i = 0; i < nj; ++i) if (!(sc.q_min[i] < sc.q_max[i])) return FdccStatus::INVALID_CONFIG;
    if (c.working_frame != VLA_FRAME_BASE && c.working_frame != VLA_FRAME_WORKPIECE) return FdccStatus::INVALID_CONFIG;
    if (c.ft_wrench_frame > VLA_FRAME_WORKPIECE) return FdccStatus::INVALID_CONFIG;
    if (c.ft_wrench_frame != VLA_FRAME_TCP && c.ft_wrench_frame != c.working_frame) return FdccStatus::FRAME_MISMATCH;
    const uint8_t tm = static_cast<uint8_t>(c.task_mask);
    if (tm < 3u || tm > 6u || c.rollback_resets_deviation > 1u || c.enable_series_pc > 1u || c.max_ft_age_ns == 0ULL) return FdccStatus::INVALID_CONFIG;
    if (!AllRange(c.m_virt_kg_kgm2, 6u, true) || !AllRange(c.d_virt_nsm_nmsrad, 6u, true) || !AllRange(c.k_virt_nm_nmrad, 6u, false) ||
        !AllRange(c.k_i_force_inv_s, 6u, false) || !AllRange(c.i_max_n_nm, 6u, false) || !AllRange(c.deadband_n_nm, 6u, false) ||
        !AllRange(c.max_delta_x_m_rad, 6u, true) || !AllRange(c.max_delta_xd_mps_rads, 6u, true) || !AllRange(c.h_joint_si, kMaxJ, false) ||
        !AllRange(c.d_joint_si, kMaxJ, false) || !AllRange(c.k_joint_si, kMaxJ, false) || !AllRange(c.max_delta_q, kMaxJ, false) ||
        !AllRange(c.max_delta_qd, kMaxJ, false) || !AllRange(c.h_joint_si, nj, true) || !AllRange(c.d_joint_si, nj, true) ||
        !AllRange(c.max_delta_q, nj, true) || !AllRange(c.max_delta_qd, nj, true)) return FdccStatus::INVALID_CONFIG;
    if (tm == 5u && (c.m_virt_kg_kgm2[3] != c.m_virt_kg_kgm2[4] || c.m_virt_kg_kgm2[4] != c.m_virt_kg_kgm2[5] ||
                     c.d_virt_nsm_nmsrad[3] != c.d_virt_nsm_nmsrad[4] || c.d_virt_nsm_nmsrad[4] != c.d_virt_nsm_nmsrad[5] ||
                     c.k_virt_nm_nmrad[3] != c.k_virt_nm_nmrad[4] || c.k_virt_nm_nmrad[4] != c.k_virt_nm_nmrad[5])) return FdccStatus::INVALID_CONFIG;
    if (!Fin(c.lpf_cutoff_hz) || c.lpf_cutoff_hz < 0.0 || (c.lpf_cutoff_hz > 0.0 && c.lpf_cutoff_hz > 0.45 / dt_s) ||
        !Fin(c.impact_contact_force_n) || c.impact_contact_force_n < 0.0 || !Fin(c.impact_damping_scale) || c.impact_damping_scale < 1.0 ||
        !Fin(c.impact_boost_duration_s) || c.impact_boost_duration_s < 0.0 || !Fin(c.tank_e_min_j) || c.tank_e_min_j < 0.0 ||
        !Fin(c.tank_e_max_j) || !(c.tank_e_max_j > 0.0) || c.tank_e_max_j < c.tank_e_min_j || !Fin(c.tank_e_init_j) ||
        c.tank_e_init_j < c.tank_e_min_j || c.tank_e_init_j > c.tank_e_max_j || !Fin(c.tank_damping_harvest_ratio) ||
        c.tank_damping_harvest_ratio < 0.0 || c.tank_damping_harvest_ratio > 1.0) return FdccStatus::INVALID_CONFIG;
    for (std::size_t i = 0; i < 6u; ++i)
        if (!Fin(c.m_virt_kg_kgm2[i] / dt_s) || !Fin(c.m_virt_kg_kgm2[i] / dt_s + c.d_virt_nsm_nmsrad[i] * c.impact_damping_scale + c.k_virt_nm_nmrad[i] * dt_s)) return FdccStatus::INVALID_CONFIG;
    for (std::size_t i = 0; i < kMaxJ; ++i) {
        const uint8_t jk = static_cast<uint8_t>(c.joint_kinds[i]);
        if (jk > 1u || (i < nj && (c.max_delta_q[i] > ((jk == 1u) ? 0.010 : 0.35) + 1.0e-12 || !Fin(c.h_joint_si[i] / dt_s) ||
            !Fin(c.h_joint_si[i] / dt_s + c.d_joint_si[i] * c.impact_damping_scale + c.k_joint_si[i] * dt_s)))) return FdccStatus::INVALID_CONFIG;
    }
    out_dt_s = dt_s; return FdccStatus::OK;
}

FdccStatus PrepareWrenchAndFt(FdccImpl& st, const std::array<double, 16>& work_to_tcp, const std::array<double, 6>& f_des,
                              uint8_t des_frame, uint8_t force_mask, const FtWrenchFeedbackV1& ft, uint64_t now_ns,
                              std::array<double, 6>& out_f_d, std::array<double, 6>& out_f_ext, uint8_t& out_ft_sat,
                              double& out_imp_scale, uint8_t& out_imp_act) noexcept {
    const uint8_t tm = static_cast<uint8_t>(st.cfg.task_mask);
    if (tm == 5u && (force_mask & 0x38u) != 0u && (force_mask & 0x38u) != 0x38u) return FdccStatus::INVALID_INPUT;
    const FdccStatus fd_st = RotateWrenchToWorking(des_frame, st.cfg.working_frame, work_to_tcp, f_des.data(), out_f_d);
    if (fd_st != FdccStatus::OK) return fd_st;
    ProjectTaskMask(tm, work_to_tcp, out_f_d);
    if (st.has_last_now != 0u && now_ns < st.last_now_ns) return FdccStatus::INVALID_INPUT;
    if (ft.header.magic != FT_MAGIC_V1 || ft.header.abi_version != VLA_ABI_VERSION_V1 ||
        ft.header.struct_size != sizeof(FtWrenchFeedbackV1) || ft.header.reserved != 0u ||
        (ft.status_flags & ~FT_STATUS_MASK) != 0u || (ft.status_flags & FT_STATUS_VALID) == 0u ||
        (ft.status_flags & FT_STATUS_FAULT) != 0u) return FdccStatus::FT_FAULT;
    for (int i = 0; i < 6; ++i) if (!Fin(ft.wrench_sensor_n_nm[i]) || !Fin(ft.wrench_tcp_comp_n_nm[i])) return FdccStatus::FT_FAULT;
    if ((ft.status_flags & FT_STATUS_OVERLOAD) != 0u) return FdccStatus::FT_OVERLOAD;
    if (ft.ts_ns > now_ns || (now_ns - ft.ts_ns) > st.cfg.max_ft_age_ns) return FdccStatus::FT_STALE;
    if (st.has_last_ft != 0u) {
        const uint32_t dseq = ft.seq - st.last_ft_seq;
        if (ft.ts_ns < st.last_ft_ts_ns || dseq >= UINT32_C(0x80000000)) return FdccStatus::FT_STALE;
        if (dseq == 0u) {
            if (ft.ts_ns != st.last_ft_ts_ns || ft.status_flags != st.last_ft_flags) return FdccStatus::FT_STALE;
            for (std::size_t i = 0; i < 6u; ++i)
                if (ft.wrench_tcp_comp_n_nm[i] != st.last_ft_raw[i] || ft.wrench_sensor_n_nm[i] != st.last_ft_sensor[i]) return FdccStatus::FT_STALE;
        }
    }
    std::array<double, 6> w_work{};
    const FdccStatus rot_st = RotateWrenchToWorking(st.cfg.ft_wrench_frame, st.cfg.working_frame, work_to_tcp, ft.wrench_tcp_comp_n_nm, w_work);
    if (rot_st != FdccStatus::OK) return rot_st;
    for (std::size_t i = 0; i < 6u; ++i) {
        double y = w_work[i];
        if (st.lpf_enabled != 0u) {
            const double u = y; y = st.lpf_b0 * u + st.lpf_z1[i];
            st.lpf_z1[i] = st.lpf_b1 * u - st.lpf_a1 * y + st.lpf_z2[i]; st.lpf_z2[i] = st.lpf_b2 * u - st.lpf_a2 * y;
            if (!Fin(y) || !Fin(st.lpf_z1[i]) || !Fin(st.lpf_z2[i])) return FdccStatus::FT_FAULT;
        }
        const double db = ((force_mask & (1u << i)) != 0u) ? 0.0 : st.cfg.deadband_n_nm[i], ay = std::abs(y);
        out_f_ext[i] = (ay <= db) ? 0.0 : std::copysign(ay - db, y);
    }
    ProjectTaskMask(tm, work_to_tcp, out_f_ext);
    if (!AllFin(out_f_ext)) return FdccStatus::FT_FAULT;
    const double f_lin = std::hypot(out_f_ext[0], std::hypot(out_f_ext[1], out_f_ext[2]));
    if (st.in_contact == 0u && st.cfg.impact_contact_force_n > 0.0 && f_lin > st.cfg.impact_contact_force_n) { st.in_contact = 1u; st.impact_timer_s = st.cfg.impact_boost_duration_s; }
    else if (st.in_contact != 0u && f_lin <= 0.5 * st.cfg.impact_contact_force_n) { st.in_contact = 0u; }
    out_imp_scale = 1.0; out_imp_act = 0u;
    if (st.impact_timer_s > 0.0 && st.cfg.impact_boost_duration_s > 0.0 && st.cfg.impact_damping_scale > 1.0) {
        out_imp_scale = 1.0 + (st.cfg.impact_damping_scale - 1.0) * ClampD(st.impact_timer_s / st.cfg.impact_boost_duration_s, 0.0, 1.0);
        st.impact_timer_s = MaxD(0.0, st.impact_timer_s - st.dt_s); out_imp_act = 1u;
    }
    out_ft_sat = ((ft.status_flags & FT_STATUS_SATURATED) != 0u) ? 1u : 0u;
    st.last_ft_seq = ft.seq; st.last_ft_ts_ns = ft.ts_ns; st.last_ft_flags = ft.status_flags;
    for (std::size_t i = 0; i < 6u; ++i) { st.last_ft_raw[i] = ft.wrench_tcp_comp_n_nm[i]; st.last_ft_sensor[i] = ft.wrench_sensor_n_nm[i]; }
    st.has_last_ft = 1u; st.last_now_ns = now_ns; st.has_last_now = 1u;
    return FdccStatus::OK;
}
}  // namespace

const char* ToString(FdccStatus status) noexcept {
    static constexpr const char* kNames[] = {"OK", "NOT_CONFIGURED", "INVALID_CONFIG", "INVALID_INPUT", "FRAME_MISMATCH", "FT_STALE", "FT_FAULT", "FT_OVERLOAD"};
    const auto idx = static_cast<std::size_t>(status);
    return (idx < sizeof(kNames) / sizeof(kNames[0])) ? kNames[idx] : "UNKNOWN";
}
bool ComputeNormalJacobianGainSq(const std::array<double, 66>& jac_raw_6x11, int32_t num_joints, const std::array<double, 3>& wall_normal, double& out_gain_sq) noexcept {
    if (num_joints < 1 || num_joints > safety::MAX_JOINTS || !AllFin(jac_raw_6x11) || !AllFin(wall_normal)) return false;
    const double n_norm = std::hypot(wall_normal[0], std::hypot(wall_normal[1], wall_normal[2]));
    if (!Fin(n_norm) || n_norm <= 1.0e-9) return false;
    const double nx = wall_normal[0] / n_norm, ny = wall_normal[1] / n_norm, nz = wall_normal[2] / n_norm;
    double sum_sq = 0.0;
    for (int j = 0; j < num_joints; ++j) {
        const auto u = static_cast<std::size_t>(j);
        const double gj = (jac_raw_6x11[u] * nx + jac_raw_6x11[11u + u] * ny + jac_raw_6x11[22u + u] * nz) * 1.0e-3;
        sum_sq += gj * gj;
    }
    if (!Fin(sum_sq)) return false;
    out_gain_sq = CleanZero(sum_sq); return true;
}
bool ComputeStableFdccParams(const FdccStabilityQueryPod& q, FdccStableParamsPod& out) noexcept {
    if (q.reserved != 0u || q.delay_ticks > 64u || !Fin(q.k_env_n_per_m) || !(q.k_env_n_per_m > 0.0) || !Fin(q.b_env_ns_per_m) ||
        q.b_env_ns_per_m < 0.0 || !Fin(q.k_virt_n_per_m) || q.k_virt_n_per_m < 0.0 || !Fin(q.dt_s) || !(q.dt_s > 0.0) || q.dt_s > 0.1 ||
        !Fin(q.lpf_cutoff_hz) || q.lpf_cutoff_hz < 0.0 || (q.lpf_cutoff_hz > 0.0 && q.lpf_cutoff_hz > 0.45 / q.dt_s) ||
        !Fin(q.c_d_factor) || q.c_d_factor < 1.8 || q.c_d_factor > 2.0 || !Fin(q.min_damping_ratio) || q.min_damping_ratio < 1.0 ||
        !Fin(q.f_limit_n) || !(q.f_limit_n > 0.0) || !Fin(q.impact_damping_scale) || q.impact_damping_scale < 1.0 || !Fin(q.j_tn_norm_sq) || !(q.j_tn_norm_sq > 0.0)) return false;
    const double tau_lpf = (q.lpf_cutoff_hz > 0.0) ? (kSqrt2 / (2.0 * kPi * q.lpf_cutoff_hz)) : 0.0;
    const double tau_eff = static_cast<double>(q.delay_ticks + 1u) * q.dt_s + tau_lpf;
    const double d_v = q.c_d_factor * q.k_env_n_per_m * tau_eff, four_z2 = 4.0 * q.min_damping_ratio * q.min_damping_ratio;
    const double d_q = d_v * q.j_tn_norm_sq, m_v_den = four_z2 * (q.k_virt_n_per_m + q.k_env_n_per_m), h_q_den = m_v_den * q.j_tn_norm_sq;
    if (!Fin(tau_eff) || !(tau_eff > 0.0) || !Fin(d_v) || !(d_v > 0.0) || !Fin(d_q) || !(d_q > 0.0) || !Fin(m_v_den) || !(m_v_den > 0.0) || !Fin(h_q_den) || !(h_q_den > 0.0)) return false;
    const double m_v_z = (d_v / m_v_den) * d_v, h_q_z = (d_q / h_q_den) * d_q;
    const double m_v = Fin(m_v_z) ? MinD(m_v_z, 0.25 * d_v * tau_eff) : -1.0, h_q = Fin(h_q_z) ? MinD(h_q_z, 0.25 * d_q * tau_eff) : -1.0;
    const double v_max = (0.5 * q.f_limit_n) / (q.impact_damping_scale * d_v + q.b_env_ns_per_m + q.k_env_n_per_m * tau_eff);
    if (!Fin(m_v) || !(m_v > 0.0) || !Fin(h_q) || !(h_q > 0.0) || !Fin(v_max) || !(v_max > 0.0)) return false;
    out = {d_v, m_v, d_q, h_q, v_max, tau_eff}; return true;
}

FdccAdmittance::FdccAdmittance() noexcept { const FdccImpl init{}; StoreImpl(storage_, init); }
FdccAdmittance::~FdccAdmittance() noexcept = default;
FdccStatus FdccAdmittance::Configure(const safety::SafetyConfig& safety_cfg, const FdccConfigPod& cfg, const std::array<double, safety::MAX_JOINTS>& init_q) noexcept {
    double dt_s = 0.0;
    const FdccStatus cfg_st = ValidateConfig(safety_cfg, cfg, dt_s);
    if (cfg_st != FdccStatus::OK) return cfg_st;
    const int n = safety_cfg.num_joints;
    for (int i = 0; i < safety::MAX_JOINTS; ++i) {
        const auto u = static_cast<std::size_t>(i);
        if (!Fin(init_q[u]) || (i < n ? (init_q[u] < safety_cfg.q_min[u] || init_q[u] > safety_cfg.q_max[u]) : (init_q[u] != 0.0))) return FdccStatus::INVALID_INPUT;
    }
    FdccImpl st{};
    st.q_min = safety_cfg.q_min; st.q_max = safety_cfg.q_max; st.qd_max = safety_cfg.qd_max; st.qdd_max = safety_cfg.qdd_max;
    st.num_joints = n; st.cfg = cfg; st.dt_s = dt_s; st.tank_energy_j = cfg.tank_e_init_j; st.prev_step_tank_energy_j = cfg.tank_e_init_j;
    st.k_prev_cart = cfg.k_virt_nm_nmrad; st.k_prev_joint = cfg.k_joint_si; st.q_virt = init_q; st.last_q_nom = init_q;
    if (cfg.lpf_cutoff_hz > 0.0) {
        const double k = std::tan(kPi * cfg.lpf_cutoff_hz * dt_s), k2 = k * k, norm = 1.0 / (1.0 + kSqrt2 * k + k2);
        st.lpf_b0 = k2 * norm; st.lpf_b1 = 2.0 * st.lpf_b0; st.lpf_b2 = st.lpf_b0;
        st.lpf_a1 = 2.0 * (k2 - 1.0) * norm; st.lpf_a2 = (1.0 - kSqrt2 * k + k2) * norm;
        if (!Fin(st.lpf_b0) || !Fin(st.lpf_a1) || !Fin(st.lpf_a2)) return FdccStatus::INVALID_CONFIG;
        st.lpf_enabled = 1u;
    }
    st.configured = 1u; StoreImpl(storage_, st); return FdccStatus::OK;
}

FdccStatus FdccAdmittance::StepCartesian(const FdccCartesianInputPod& in, const FtWrenchFeedbackV1& ft, uint64_t now_ns, FdccCartesianOutputPod& out) noexcept {
    FdccImpl st = LoadImpl(storage_);
    if (st.configured == 0u) return FdccStatus::NOT_CONFIGURED;
    if (st.active_branch == 2u || !AllZeroBytes(in.reserved, sizeof(in.reserved)) || (in.force_axis_mask & ~VLA_FORCE_MASK_VALID) != 0u ||
        !AllFin(in.xd_nom_mps_rads) || !AllFin(in.f_desired_n_nm) || !ValidWorkToTcp(in.work_to_tcp)) return FdccStatus::INVALID_INPUT;
    const double t_pre_step = st.tank_energy_j, e_pre_step = st.e_obs_j;
    std::array<double, 6> f_d_work{}, f_ext{}; uint8_t ft_sat = 0u, imp_act = 0u; double imp_scale = 1.0;
    const FdccStatus pre_st = PrepareWrenchAndFt(st, in.work_to_tcp, in.f_desired_n_nm, in.desired_wrench_frame, in.force_axis_mask, ft, now_ns, f_d_work, f_ext, ft_sat, imp_scale, imp_act);
    if (pre_st != FdccStatus::OK) return pre_st;
    const uint8_t tm = static_cast<uint8_t>(st.cfg.task_mask);
    std::array<double, 6> k_req{}, f_d_eff{}, i_f_cand{}, f_act_full{};
    for (std::size_t i = 0; i < 6u; ++i) {
        if ((in.force_axis_mask & (1u << i)) != 0u) {
            f_d_eff[i] = f_d_work[i]; const double ef = f_ext[i] - f_d_eff[i];
            if (!Fin(ef)) return FdccStatus::INVALID_INPUT;
            const bool sat = (ft_sat != 0u) || (st.delta_x[i] >= st.cfg.max_delta_x_m_rad[i] && ef > 0.0) || (st.delta_x[i] <= -st.cfg.max_delta_x_m_rad[i] && ef < 0.0);
            i_f_cand[i] = sat ? st.force_integral[i] : ClampD(st.force_integral[i] + st.cfg.k_i_force_inv_s[i] * ef * st.dt_s, -st.cfg.i_max_n_nm[i], st.cfg.i_max_n_nm[i]);
        } else { k_req[i] = st.cfg.k_virt_nm_nmrad[i]; }
    }
    ProjectTaskMask(tm, in.work_to_tcp, i_f_cand);
    if (tm == 5u) ScaleAngularUniform(i_f_cand, st.cfg.i_max_n_nm);
    for (std::size_t i = 0; i < 6u; ++i) {
        f_act_full[i] = -f_d_eff[i] + i_f_cand[i];
        if (!Fin(f_act_full[i]) || !Fin(f_ext[i] + f_act_full[i])) return FdccStatus::INVALID_INPUT;
    }
    bool pure_comp = (st.cfg.enable_series_pc != 0u && in.force_axis_mask == 0u);
    for (std::size_t i = 0; pure_comp && i < 6u; ++i) if (in.f_desired_n_nm[i] != 0.0 || in.xd_nom_mps_rads[i] != 0.0) pure_comp = false;

    auto solve_pass = [&](double alpha, const std::array<double, 6>& k_use, std::array<double, 6>& out_dx,
                          std::array<double, 6>& out_dxd, double& out_t_cand, double& out_e_obs, uint8_t& out_pc) noexcept -> bool {
        out_pc = 0u; out_e_obs = st.e_obs_j; std::array<double, 6> f_act{}, v_raw_arr{}, v_step{};
        for (std::size_t i = 0; i < 6u; ++i) {
            f_act[i] = alpha * f_act_full[i];
            const double d_eff = imp_scale * st.cfg.d_virt_nsm_nmsrad[i], m_dt = st.cfg.m_virt_kg_kgm2[i] / st.dt_s;
            const double vr = (m_dt * st.delta_xd[i] - k_use[i] * st.delta_x[i] + f_ext[i] + f_act[i]) / (m_dt + d_eff + k_use[i] * st.dt_s);
            if (!Fin(vr)) return false;
            v_raw_arr[i] = vr; v_step[i] = vr;
        }
        ProjectAndClampCartVel(tm, in.work_to_tcp, st.cfg.max_delta_xd_mps_rads, v_step);
        if (pure_comp) {
            const double e_pre = st.e_obs_j + st.dt_s * Dot6(f_ext, v_step), f2_dt = st.dt_s * Dot6(f_ext, f_ext);
            if (!Fin(e_pre) || !Fin(f2_dt)) return false;
            if (e_pre < 0.0 && f2_dt > 1.0e-15) {
                const double beta = (-e_pre) / f2_dt;
                if (!Fin(beta)) return false;
                for (std::size_t i = 0; i < 6u; ++i) { v_step[i] += beta * f_ext[i]; if (!Fin(v_step[i])) return false; }
                ProjectAndClampCartVel(tm, in.work_to_tcp, st.cfg.max_delta_xd_mps_rads, v_step); out_pc = 1u;
            }
        }
        if (tm == 5u) {
            double s = 1.0;
            for (std::size_t i = 3u; i < 6u; ++i) {
                if (v_step[i] > 0.0) s = MinD(s, MaxD(0.0, (st.cfg.max_delta_x_m_rad[i] - st.delta_x[i]) / st.dt_s) / v_step[i]);
                else if (v_step[i] < 0.0) s = MinD(s, MaxD(0.0, (st.delta_x[i] + st.cfg.max_delta_x_m_rad[i]) / st.dt_s) / (-v_step[i]));
            }
            if (s < 1.0) for (std::size_t i = 3u; i < 6u; ++i) v_step[i] *= s;
        }
        for (std::size_t i = 0; i < 6u; ++i) {
            const double x_raw = st.delta_x[i] + st.dt_s * v_step[i];
            if (!Fin(x_raw)) return false;
            out_dx[i] = ClampD(x_raw, -st.cfg.max_delta_x_m_rad[i], st.cfg.max_delta_x_m_rad[i]);
            out_dxd[i] = (tm == 5u && i >= 3u) ? v_step[i] : ((out_dx[i] != x_raw) ? ((out_dx[i] - st.delta_x[i]) / st.dt_s) : v_step[i]);
            if (!Fin(out_dxd[i])) return false;
        }
        if (pure_comp) { const double ec = st.e_obs_j + st.dt_s * Dot6(f_ext, out_dxd); if (!Fin(ec)) return false; out_e_obs = MinD(st.cfg.tank_e_max_j, ec); }
        double harvest = 0.0, w_stiff = 0.0;
        for (std::size_t i = 0; i < 6u; ++i) {
            if (out_pc == 0u) {
                const double vh = (tm == 5u && i >= 3u) ? std::abs(out_dxd[i]) : ((out_dxd[i] * v_raw_arr[i] > 0.0) ? MinD(std::abs(out_dxd[i]), std::abs(v_raw_arr[i])) : 0.0);
                harvest += (imp_scale * st.cfg.d_virt_nsm_nmsrad[i]) * vh * vh;
            }
            w_stiff += 0.5 * (k_use[i] - st.k_prev_cart[i]) * st.delta_x[i] * st.delta_x[i];
        }
        const double p_act_dt = st.dt_s * Dot6(out_dxd, f_act);
        if (!Fin(harvest) || !Fin(w_stiff) || !Fin(p_act_dt)) return false;
        out_t_cand = st.tank_energy_j + st.cfg.tank_damping_harvest_ratio * st.dt_s * harvest - MaxD(0.0, p_act_dt) - MaxD(0.0, w_stiff);
        return Fin(out_t_cand);
    };
    std::array<double, 6> k_use = k_req, dx_next{}, dxd_next{}; double t_cand = 0.0, e_obs_next = st.e_obs_j; uint8_t pc_act = 0u, pass2 = 0u;
    bool ok = solve_pass(1.0, k_use, dx_next, dxd_next, t_cand, e_obs_next, pc_act);
    if (!ok || t_cand < st.cfg.tank_e_min_j) {
        pass2 = 1u; for (std::size_t i = 0; i < 6u; ++i) k_use[i] = MinD(k_req[i], st.k_prev_cart[i]);
        ok = solve_pass(0.0, k_use, dx_next, dxd_next, t_cand, e_obs_next, pc_act);
        for (std::size_t i = 0; i < 6u; ++i) i_f_cand[i] = ((in.force_axis_mask & (1u << i)) != 0u) ? st.force_integral[i] : 0.0;
    }
    if (!ok || !Fin(e_obs_next) || !AllFin(dx_next) || !AllFin(dxd_next) || !AllFin(i_f_cand)) return FdccStatus::INVALID_INPUT;
    FdccCartesianOutputPod cand{};
    for (std::size_t i = 0; i < 6u; ++i) {
        cand.delta_x_m_rad[i] = CleanZero(dx_next[i]); cand.delta_xd_mps_rads[i] = CleanZero(dxd_next[i]);
        cand.xd_cmd_mps_rads[i] = CleanZero(in.xd_nom_mps_rads[i] + dxd_next[i]);
        cand.xd_cmd_qp_mmps_rads[i] = CleanZero((i < 3u) ? (1000.0 * cand.xd_cmd_mps_rads[i]) : cand.xd_cmd_mps_rads[i]);
        cand.f_ext_filtered_n_nm[i] = CleanZero(f_ext[i]); cand.force_integral_n_nm[i] = CleanZero(i_f_cand[i]);
    }
    if (!AllFin(cand.xd_cmd_mps_rads) || !AllFin(cand.xd_cmd_qp_mmps_rads)) return FdccStatus::INVALID_INPUT;
    cand.tank_energy_j = ClampD(t_cand, st.cfg.tank_e_min_j, st.cfg.tank_e_max_j); cand.e_obs_j = CleanZero(e_obs_next);
    cand.tank_pass2_active = pass2; cand.series_pc_active = pc_act; cand.ft_saturated = ft_sat; cand.impact_boost_active = imp_act;
    st.delta_x = cand.delta_x_m_rad; st.delta_xd = cand.delta_xd_mps_rads; st.k_prev_cart = k_use; st.force_integral = cand.force_integral_n_nm;
    st.prev_step_tank_energy_j = t_pre_step; st.prev_step_e_obs_j = e_pre_step; st.tank_energy_j = cand.tank_energy_j; st.e_obs_j = cand.e_obs_j;
    st.has_pending_step = 1u; st.active_branch = 1u; StoreImpl(storage_, st); out = cand; return FdccStatus::OK;
}

FdccStatus FdccAdmittance::StepJoint(const FdccJointInputPod& in, const FtWrenchFeedbackV1& ft, uint64_t now_ns, FdccJointOutputPod& out) noexcept {
    FdccImpl st = LoadImpl(storage_);
    if (st.configured == 0u) return FdccStatus::NOT_CONFIGURED;
    const int n = st.num_joints;
    if (st.active_branch == 1u || !AllZeroBytes(in.reserved, sizeof(in.reserved)) || (in.force_axis_mask & ~VLA_FORCE_MASK_VALID) != 0u ||
        !AllFin(in.q_nom) || !AllFin(in.qd_nom) || !AllFin(in.jac_raw_6x11) || !AllFin(in.f_desired_n_nm) || !ValidWorkToTcp(in.work_to_tcp)) return FdccStatus::INVALID_INPUT;
    for (int j = 0; j < safety::MAX_JOINTS; ++j) {
        const auto u = static_cast<std::size_t>(j);
        if (j < n ? (in.q_nom[u] < st.q_min[u] || in.q_nom[u] > st.q_max[u]) : (in.q_nom[u] != 0.0 || in.qd_nom[u] != 0.0)) return FdccStatus::INVALID_INPUT;
    }
    const double t_pre_step = st.tank_energy_j, e_pre_step = st.e_obs_j;
    std::array<double, 6> f_d_work{}, f_ext{}; uint8_t ft_sat = 0u, imp_act = 0u; double imp_scale = 1.0;
    const FdccStatus pre_st = PrepareWrenchAndFt(st, in.work_to_tcp, in.f_desired_n_nm, in.desired_wrench_frame, in.force_axis_mask, ft, now_ns, f_d_work, f_ext, ft_sat, imp_scale, imp_act);
    if (pre_st != FdccStatus::OK) return pre_st;
    const uint8_t tm = static_cast<uint8_t>(st.cfg.task_mask);
    double j_si[6][kMaxJ]{};
    for (int r = 0; r < 6; ++r) for (int j = 0; j < n; ++j)
        j_si[r][static_cast<std::size_t>(j)] = in.jac_raw_6x11[static_cast<std::size_t>(11 * r + j)] * ((r < 3) ? 1.0e-3 : 1.0);
    std::array<double, 6> f_d_eff{}, i_f_cand{};
    for (std::size_t r = 0; r < 6u; ++r) {
        if ((in.force_axis_mask & (1u << r)) != 0u) {
            f_d_eff[r] = f_d_work[r]; const double ef = f_ext[r] - f_d_eff[r];
            if (!Fin(ef)) return FdccStatus::INVALID_INPUT;
            bool sat = (ft_sat != 0u);
            for (int j = 0; !sat && j < n; ++j) {
                const auto u = static_cast<std::size_t>(j); const double push = j_si[r][u] * ef;
                if (!Fin(push)) return FdccStatus::INVALID_INPUT;
                if ((st.delta_q[u] >= st.cfg.max_delta_q[u] && push > 0.0) || (st.delta_q[u] <= -st.cfg.max_delta_q[u] && push < 0.0) ||
                    (st.q_virt[u] >= st.q_max[u] && push > 0.0) || (st.q_virt[u] <= st.q_min[u] && push < 0.0)) sat = true;
            }
            i_f_cand[r] = sat ? st.force_integral[r] : ClampD(st.force_integral[r] + st.cfg.k_i_force_inv_s[r] * ef * st.dt_s, -st.cfg.i_max_n_nm[r], st.cfg.i_max_n_nm[r]);
        }
    }
    ProjectTaskMask(tm, in.work_to_tcp, i_f_cand);
    if (tm == 5u) ScaleAngularUniform(i_f_cand, st.cfg.i_max_n_nm);
    std::array<double, kMaxJ> tau_ext{}, tau_act_full{}, k_req{};
    for (int j = 0; j < n; ++j) {
        const auto u = static_cast<std::size_t>(j); double te = 0.0, ta = 0.0, pos_n2 = 0.0, all_n2 = 0.0;
        for (std::size_t r = 0; r < 6u; ++r) {
            const double jr = j_si[r][u], j2 = jr * jr;
            te += jr * f_ext[r]; ta += jr * (-f_d_eff[r] + i_f_cand[r]); all_n2 += j2;
            if ((in.force_axis_mask & (1u << r)) == 0u) pos_n2 += j2;
        }
        if (!Fin(te) || !Fin(ta) || !Fin(all_n2) || !Fin(pos_n2) || !Fin(te + ta)) return FdccStatus::INVALID_INPUT;
        tau_ext[u] = te; tau_act_full[u] = ta;
        k_req[u] = st.cfg.k_joint_si[u] * ((in.force_axis_mask == 0u || all_n2 <= 1.0e-12) ? 1.0 : (pos_n2 / all_n2));
        if (!Fin(k_req[u])) return FdccStatus::INVALID_INPUT;
    }
    auto solve_pass = [&](double alpha, const std::array<double, kMaxJ>& k_use, std::array<double, kMaxJ>& out_dq,
                          std::array<double, kMaxJ>& out_dqd, std::array<double, kMaxJ>& out_qv, std::array<double, kMaxJ>& out_qdv, double& out_t_cand) noexcept -> bool {
        out_dq.fill(0.0); out_dqd.fill(0.0); out_qv.fill(0.0); out_qdv.fill(0.0);
        double harvest = 0.0, w_act = 0.0, w_stiff = 0.0;
        for (int j = 0; j < n; ++j) {
            const auto u = static_cast<std::size_t>(j);
            const double ta = alpha * tau_act_full[u], d_eff = imp_scale * st.cfg.d_joint_si[u], h_dt = st.cfg.h_joint_si[u] / st.dt_s;
            const double v_raw = (h_dt * st.delta_qd[u] - k_use[u] * st.delta_q[u] + tau_ext[u] + ta) / (h_dt + d_eff + k_use[u] * st.dt_s);
            if (!Fin(v_raw)) return false;
            const double v_cl = ClampD(v_raw, -st.cfg.max_delta_qd[u], st.cfg.max_delta_qd[u]), dq_raw = st.delta_q[u] + st.dt_s * v_cl;
            const double lo = MaxD(-st.cfg.max_delta_q[u], st.q_min[u] - in.q_nom[u]), hi = MinD(st.cfg.max_delta_q[u], st.q_max[u] - in.q_nom[u]);
            out_dq[u] = (lo <= hi) ? ClampD(dq_raw, lo, hi) : 0.0;
            const double dqd_raw = (out_dq[u] != dq_raw) ? ((out_dq[u] - st.delta_q[u]) / st.dt_s) : v_cl;
            if (!Fin(dqd_raw)) return false;
            out_dqd[u] = ClampD(dqd_raw, -st.cfg.max_delta_qd[u], st.cfg.max_delta_qd[u]);
            out_qv[u] = ClampD(in.q_nom[u] + out_dq[u], st.q_min[u], st.q_max[u]);
            out_qdv[u] = ClampD(in.qd_nom[u] + out_dqd[u], -st.qd_max[u], st.qd_max[u]);
            const double v_harv = (out_dqd[u] * v_cl > 0.0) ? MinD(std::abs(out_dqd[u]), std::abs(v_cl)) : 0.0;
            const double v_dyn = (out_dqd[u] * v_cl > 0.0) ? std::copysign(v_harv, v_cl) : 0.0, p_act = out_dqd[u] * ta;
            harvest += d_eff * v_harv * v_harv; w_act += (p_act >= 0.0) ? p_act : (v_dyn * ta);
            w_stiff += 0.5 * (k_use[u] - st.k_prev_joint[u]) * st.delta_q[u] * st.delta_q[u];
        }
        if (!Fin(harvest) || !Fin(w_act) || !Fin(w_stiff)) return false;
        out_t_cand = st.tank_energy_j + st.cfg.tank_damping_harvest_ratio * st.dt_s * harvest - MaxD(0.0, st.dt_s * w_act) - MaxD(0.0, w_stiff);
        return Fin(out_t_cand);
    };
    std::array<double, kMaxJ> k_use = k_req, dq_n{}, dqd_n{}, qv_n{}, qdv_n{}; double t_cand = 0.0; uint8_t pass2 = 0u;
    bool ok = solve_pass(1.0, k_use, dq_n, dqd_n, qv_n, qdv_n, t_cand);
    if (!ok || t_cand < st.cfg.tank_e_min_j) {
        pass2 = 1u; for (int j = 0; j < n; ++j) k_use[static_cast<std::size_t>(j)] = MinD(k_req[static_cast<std::size_t>(j)], st.k_prev_joint[static_cast<std::size_t>(j)]);
        ok = solve_pass(0.0, k_use, dq_n, dqd_n, qv_n, qdv_n, t_cand);
        for (std::size_t r = 0; r < 6u; ++r) i_f_cand[r] = ((in.force_axis_mask & (1u << r)) != 0u) ? st.force_integral[r] : 0.0;
    }
    if (!ok || !AllFin(dq_n) || !AllFin(dqd_n) || !AllFin(qv_n) || !AllFin(qdv_n) || !AllFin(i_f_cand)) return FdccStatus::INVALID_INPUT;
    FdccJointOutputPod cand{};
    for (int j = 0; j < n; ++j) {
        const auto u = static_cast<std::size_t>(j);
        cand.delta_q[u] = CleanZero(dq_n[u]); cand.delta_qd[u] = CleanZero(dqd_n[u]); cand.q_virt[u] = CleanZero(qv_n[u]); cand.qd_virt[u] = CleanZero(qdv_n[u]);
    }
    for (std::size_t r = 0; r < 6u; ++r) { cand.f_ext_filtered_n_nm[r] = CleanZero(f_ext[r]); cand.force_integral_n_nm[r] = CleanZero(i_f_cand[r]); }
    cand.tank_energy_j = ClampD(t_cand, st.cfg.tank_e_min_j, st.cfg.tank_e_max_j);
    cand.tank_pass2_active = pass2; cand.ft_saturated = ft_sat; cand.impact_boost_active = imp_act;
    st.delta_q = cand.delta_q; st.delta_qd = cand.delta_qd; st.q_virt = cand.q_virt; st.qd_virt = cand.qd_virt;
    st.last_q_nom = in.q_nom; st.k_prev_joint = k_use; st.force_integral = cand.force_integral_n_nm;
    st.prev_step_tank_energy_j = t_pre_step; st.prev_step_e_obs_j = e_pre_step; st.tank_energy_j = cand.tank_energy_j;
    st.has_pending_step = 1u; st.active_branch = 2u; StoreImpl(storage_, st); out = cand; return FdccStatus::OK;
}

void FdccAdmittance::Rollback(const std::array<double, safety::MAX_JOINTS>& ref_q, const std::array<double, safety::MAX_JOINTS>& ref_qd, uint8_t fb_valid, uint8_t hard_halt) noexcept {
    FdccImpl st = LoadImpl(storage_);
    if (st.configured == 0u) return;
    st.delta_xd.fill(0.0); st.delta_qd.fill(0.0); st.force_integral.fill(0.0); st.impact_timer_s = 0.0;
    bool fb_ok = (fb_valid != 0u); const int n = st.num_joints;
    for (int i = 0; fb_ok && i < safety::MAX_JOINTS; ++i) {
        const auto u = static_cast<std::size_t>(i);
        if (!Fin(ref_q[u]) || !Fin(ref_qd[u]) || (i >= n && (ref_q[u] != 0.0 || ref_qd[u] != 0.0))) fb_ok = false;
    }
    if (!fb_ok) { st.qd_virt.fill(0.0); }
    else {
        st.q_virt.fill(0.0); st.qd_virt.fill(0.0);
        for (int i = 0; i < n; ++i) {
            const auto u = static_cast<std::size_t>(i);
            st.q_virt[u] = CleanZero(ClampD(ref_q[u], st.q_min[u], st.q_max[u]));
            st.qd_virt[u] = (hard_halt != 0u) ? 0.0 : CleanZero(ClampD(ref_qd[u], -st.qd_max[u], st.qd_max[u]));
        }
        st.delta_q.fill(0.0);
        if (st.cfg.rollback_resets_deviation != 0u) { st.delta_x.fill(0.0); st.last_q_nom = st.q_virt; }
        else for (int i = 0; i < n; ++i) {
            const auto u = static_cast<std::size_t>(i);
            st.delta_q[u] = CleanZero(ClampD(st.q_virt[u] - st.last_q_nom[u], -st.cfg.max_delta_q[u], st.cfg.max_delta_q[u]));
        }
    }
    if (st.has_pending_step != 0u) {
        st.tank_energy_j = MinD(st.prev_step_tank_energy_j, st.tank_energy_j);
        st.e_obs_j = MinD(st.prev_step_e_obs_j, st.e_obs_j); st.has_pending_step = 0u;
    }
    st.tank_energy_j = ClampD(st.tank_energy_j, st.cfg.tank_e_min_j, st.cfg.tank_e_max_j); ++st.rollback_count;
    StoreImpl(storage_, st);
}
FdccStateSnapshotPod FdccAdmittance::StateSnapshot() const noexcept {
    const FdccImpl st = LoadImpl(storage_); FdccStateSnapshotPod s{};
    s.delta_x_m_rad = st.delta_x; s.delta_xd_mps_rads = st.delta_xd; s.force_integral_n_nm = st.force_integral;
    s.delta_q = st.delta_q; s.delta_qd = st.delta_qd; s.q_virt = st.q_virt; s.qd_virt = st.qd_virt;
    s.tank_energy_j = st.tank_energy_j; s.e_obs_j = st.e_obs_j; s.rollback_count = st.rollback_count; s.configured = st.configured;
    return s;
}
bool FdccAdmittance::IsConfigured() const noexcept { return LoadImpl(storage_).configured != 0u; }
double FdccAdmittance::TankEnergyJ() const noexcept { return LoadImpl(storage_).tank_energy_j; }
}  // namespace robotcore::rt

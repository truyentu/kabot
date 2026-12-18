#define EIGEN_NO_MALLOC
#include "robotcore/rt/RtSeamCorrection.hpp"
#include <Eigen/Cholesky>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>

namespace robotcore::rt {
namespace {
using Matrix6 = Eigen::Matrix<double, 6, 6>;
using Vector6 = Eigen::Matrix<double, 6, 1>;
using Matrix3 = Eigen::Matrix3d;
using Vector3 = Eigen::Vector3d;

constexpr double kMinDamping = 1.0e-4;
constexpr double kMaxDamping = 5.0e-2;
constexpr double kManipThresholdSq = 5.0e-4;

bool ValidKinematicsForSeam(const safety::SafetyConfig& c) noexcept {
    if (!c.kinematics_configured || c.num_external_axes < 0 || c.num_external_axes > safety::MAX_EXTERNAL_AXES ||
        c.num_joints != safety::MAX_ROBOT_JOINTS + c.num_external_axes ||
        c.cycle_ns == 0 || c.cycle_ns > 1000000000ULL) {
        return false;
    }
    for (int i = 0; i < safety::MAX_ROBOT_JOINTS; ++i) {
        const auto& d = c.dh[static_cast<std::size_t>(i)];
        if (!std::isfinite(d.a_mm) || !std::isfinite(d.alpha_rad) || !std::isfinite(d.d_mm) ||
            !std::isfinite(d.theta_offset_rad) || (d.sign != 1.0 && d.sign != -1.0) ||
            !std::isfinite(c.qd_max[static_cast<std::size_t>(i)]) || c.qd_max[static_cast<std::size_t>(i)] <= 0.0 ||
            !std::isfinite(c.qdd_max[static_cast<std::size_t>(i)]) || c.qdd_max[static_cast<std::size_t>(i)] <= 0.0) {
            return false;
        }
    }
    for (int k = 0; k < 3; ++k) {
        if (!std::isfinite(c.tcp_xyz_mm[static_cast<std::size_t>(k)]) ||
            !std::isfinite(c.tcp_rpy_rad[static_cast<std::size_t>(k)])) {
            return false;
        }
    }
    return true;
}

bool ValidNdofForSeam(const safety::SafetyConfig& c, const safety::SafetyKinematicsModelPod& m) noexcept {
    const int tm = static_cast<int>(m.task_mask);
    if (m.enabled != 1u || !c.kinematics_configured || c.cycle_ns == 0 || c.cycle_ns > 1000000000ULL ||
        c.num_external_axes < 0 || c.num_external_axes > safety::MAX_EXTERNAL_AXES ||
        !kinematics::IsValidUrdfChain11(m.chain11) || m.arm_dof != m.chain11.arm_dof ||
        m.ext_dof != m.chain11.ext_dof || static_cast<int>(m.ext_dof) != c.num_external_axes ||
        static_cast<int>(m.arm_dof) + static_cast<int>(m.ext_dof) != c.num_joints || tm < 3 || tm > 6) {
        return false;
    }
    for (uint8_t b : m.reserved) if (b != 0u) return false;
    for (int i = 0; i < c.num_joints; ++i) {
        const auto u = static_cast<std::size_t>(i);
        if (m.joint_kinds[u] != m.chain11.joints[u].kind ||
            !std::isfinite(c.qd_max[u]) || c.qd_max[u] <= 0.0 ||
            !std::isfinite(c.qdd_max[u]) || c.qdd_max[u] <= 0.0) {
            return false;
        }
    }
    for (int k = 0; k < 3; ++k) {
        if (!std::isfinite(c.tcp_xyz_mm[static_cast<std::size_t>(k)]) ||
            !std::isfinite(c.tcp_rpy_rad[static_cast<std::size_t>(k)])) {
            return false;
        }
    }
    return true;
}

bool EvalJacobianSiFast(const safety::SafetyConfig& c,
                        const std::array<double, safety::MAX_ROBOT_JOINTS>& q,
                        double inv_linear_scale_mm,
                        Matrix6& out_jac_si) noexcept {
    Matrix3 rot = Matrix3::Identity();
    Vector3 pos = Vector3::Zero();
    std::array<Vector3, 6> origins{}, axes{};
    for (std::size_t i = 0; i < 6; ++i) {
        origins[i] = pos;
        axes[i] = rot.col(2) * c.dh[i].sign;
        const auto& d = c.dh[i];
        const double theta = q[i] * d.sign + d.theta_offset_rad;
        if (!std::isfinite(theta)) return false;
        const double ct = std::cos(theta), st = std::sin(theta);
        const double ca = std::cos(d.alpha_rad), sa = std::sin(d.alpha_rad);
        Matrix3 r_link;
        r_link << ct, -st * ca,  st * sa,
                  st,  ct * ca, -ct * sa,
                 0.0,       sa,       ca;
        pos += rot * Vector3(d.a_mm * ct, d.a_mm * st, d.d_mm);
        rot = (rot * r_link).eval();
    }
    const Vector3 tip = pos + rot * Vector3(c.tcp_xyz_mm[0], c.tcp_xyz_mm[1], c.tcp_xyz_mm[2]);
    if (!tip.allFinite()) return false;
    for (std::size_t i = 0; i < 6; ++i) {
        out_jac_si.block<3, 1>(0, static_cast<Eigen::Index>(i)) =
            axes[i].cross(tip - origins[i]) * inv_linear_scale_mm;
        out_jac_si.block<3, 1>(3, static_cast<Eigen::Index>(i)) = axes[i];
    }
    return out_jac_si.allFinite();
}

void BuildPerp2(const Vector3& z_in, Vector3& u1, Vector3& u2) noexcept {
    const double zn = z_in.norm();
    const Vector3 z = (zn > 1.0e-12) ? (z_in / zn).eval() : Vector3::UnitZ();
    const Vector3 ref = (std::abs(z.x()) < 0.9) ? Vector3::UnitX() : Vector3::UnitY();
    u1 = z.cross(ref).normalized();
    u2 = z.cross(u1);
}

template <int M>
bool SolveDlsRows(const Eigen::Matrix<double, M, 7>& j_task, int arm,
                  const Eigen::Matrix<double, M, 1>& e_task, Eigen::Matrix<double, 7, 1>& out_dq_tilde) noexcept {
    if (!j_task.allFinite() || !e_task.allFinite()) return false;
    Eigen::Matrix<double, M, M> g = Eigen::Matrix<double, M, M>::Zero();
    for (int c = 0; c < arm; ++c) g.noalias() += j_task.col(c) * j_task.col(c).transpose();
    const double det_g = std::max(0.0, g.determinant());
    const double lam_sq = (det_g < kManipThresholdSq)
                              ? (kMaxDamping * kMaxDamping * (1.0 - det_g / kManipThresholdSq) + kMinDamping * kMinDamping)
                              : (kMinDamping * kMinDamping);
    g.diagonal().array() += lam_sq;
    const Eigen::LDLT<Eigen::Matrix<double, M, M>> ldlt(g);
    if (ldlt.info() != Eigen::Success) return false;
    const Eigen::Matrix<double, M, 1> y = ldlt.solve(e_task);
    if (!y.allFinite()) return false;
    out_dq_tilde.setZero();
    for (int c = 0; c < arm; ++c) out_dq_tilde(c) = j_task.col(c).dot(y);
    return out_dq_tilde.allFinite();
}
}  // namespace

void RtSeamCorrector::Reset() noexcept { state_ = RtSeamStatePod{}; }

void RtSeamCorrector::HaltVelocityKeepOffset() noexcept {
    state_.active_dqd_rad_s.fill(0.0);
    state_.active_dqd_j7_s = 0.0;
    state_.clamped_20pct = false;
}

uint16_t RtSeamCorrector::ValidateCommandSeamFields(const safety::SafetyConfig& cfg,
                                                    const RtCommandV1& cmd,
                                                    const safety::SafetyKinematicsModelPod* model) noexcept {
    if (cmd.seam_offset_enabled > 1u) return RT_V_INVALID_INPUT;
    for (float x : cmd.seam_offset) {
        if (!std::isfinite(x)) return RT_V_INVALID_INPUT;
    }
    if (cmd.seam_offset_enabled == 0u) {
        for (float x : cmd.seam_offset) {
            if (x != 0.0f) return RT_V_INVALID_INPUT;
        }
        return RT_V_NONE;
    }
    const bool use_ndof = (model != nullptr && model->enabled != 0u);
    const bool valid_kin = use_ndof ? ValidNdofForSeam(cfg, *model) : ValidKinematicsForSeam(cfg);
    if (!cfg.allow_seam_offset || cmd.opcode != RT_OP_SETPOINT || !valid_kin) {
        return RT_V_INVALID_INPUT;
    }
    for (int k = 0; k < 3; ++k) {
        if (std::abs(static_cast<double>(cmd.seam_offset[k])) > kMaxRtSeamPosOffsetMm) return RT_V_PROCESS;
    }
    for (int k = 3; k < 6; ++k) {
        if (std::abs(static_cast<double>(cmd.seam_offset[k])) > kMaxRtSeamOriOffsetRad) return RT_V_PROCESS;
    }
    return RT_V_NONE;
}

bool RtSeamCorrector::ComputeDesiredSeamJointOffset(
    const safety::SafetyConfig& cfg,
    const std::array<double, safety::MAX_ROBOT_JOINTS>& ref_q_rad,
    const float (&seam_offset)[6],
    std::array<double, safety::MAX_ROBOT_JOINTS>& out_dq_rad) noexcept {
    out_dq_rad.fill(0.0);
    if (!ValidKinematicsForSeam(cfg)) return false;
    for (double q : ref_q_rad) {
        if (!std::isfinite(q)) return false;
    }
    const double scale_mm = (std::isfinite(cfg.jacobian_linear_scale_mm) && cfg.jacobian_linear_scale_mm > 0.0)
                                ? cfg.jacobian_linear_scale_mm
                                : 1000.0;
    const double inv_scale = 1.0 / scale_mm;
    Matrix6 jac_si;
    if (!EvalJacobianSiFast(cfg, ref_q_rad, inv_scale, jac_si)) return false;

    Vector6 err_si;
    err_si << static_cast<double>(seam_offset[0]) * inv_scale,
              static_cast<double>(seam_offset[1]) * inv_scale,
              static_cast<double>(seam_offset[2]) * inv_scale,
              static_cast<double>(seam_offset[3]),
              static_cast<double>(seam_offset[4]),
              static_cast<double>(seam_offset[5]);
    if (!err_si.allFinite()) return false;

    const Matrix6 jjt = jac_si * jac_si.transpose();
    const double det_jjt = std::max(0.0, jjt.determinant());
    const double lam_sq = (det_jjt < kManipThresholdSq)
                              ? (kMaxDamping * kMaxDamping * (1.0 - det_jjt / kManipThresholdSq) +
                                 kMinDamping * kMinDamping)
                              : (kMinDamping * kMinDamping);
    Matrix6 lhs = jjt;
    lhs.diagonal().array() += lam_sq;
    const Eigen::LDLT<Matrix6> ldlt(lhs);
    if (ldlt.info() != Eigen::Success) return false;
    const Vector6 dq_vec = jac_si.transpose() * ldlt.solve(err_si);
    if (!dq_vec.allFinite()) return false;

    for (std::size_t i = 0; i < 6; ++i) {
        const double dq = std::clamp(dq_vec(static_cast<Eigen::Index>(i)),
                                     -kMaxSeamJointOffsetRad, kMaxSeamJointOffsetRad);
        if (!std::isfinite(dq)) return false;
        out_dq_rad[i] = dq;
    }
    return true;
}

bool RtSeamCorrector::ComputeDesiredSeamJointOffsetNdof(
    const safety::SafetyConfig& cfg,
    const safety::SafetyKinematicsModelPod& model,
    const std::array<double, safety::MAX_JOINTS>& ref_q,
    const float (&seam_offset)[6],
    std::array<double, safety::MAX_JOINTS>& out_dq) noexcept {
    out_dq.fill(0.0);
    if (!ValidNdofForSeam(cfg, model)) return false;
    const int arm = static_cast<int>(model.arm_dof);
    std::array<double, safety::MAX_JOINTS> q_clean{};
    for (int i = 0; i < cfg.num_joints; ++i) {
        const auto u = static_cast<std::size_t>(i);
        if (!std::isfinite(ref_q[u])) return false;
        q_clean[u] = ref_q[u];
    }
    kinematics::NdofJacobian6x11 jr{};
    kinematics::FkTransform tm{};
    if (kinematics::ComputeNdofArmJacobian(model.chain11, q_clean, cfg.tcp_xyz_mm, cfg.tcp_rpy_rad, jr, &tm) !=
        kinematics::NdofStatus::OK) {
        return false;
    }
    const double scale_mm = (std::isfinite(cfg.jacobian_linear_scale_mm) && cfg.jacobian_linear_scale_mm > 0.0)
                                ? cfg.jacobian_linear_scale_mm
                                : 1000.0;
    const double inv_scale = 1.0 / scale_mm;
    Eigen::Matrix<double, 6, 7> jh = Eigen::Matrix<double, 6, 7>::Zero();
    for (int c = 0; c < arm; ++c) {
        const auto u = static_cast<std::size_t>(c);
        const double lm = (model.joint_kinds[u] == kinematics::JointKind::PRISMATIC) ? 1.0e-3 : inv_scale;
        for (int r = 0; r < 3; ++r) {
            jh(r, c) = jr[11u * static_cast<std::size_t>(r) + u] * lm;
            jh(r + 3, c) = jr[11u * static_cast<std::size_t>(r + 3) + u];
        }
    }
    Vector6 e6;
    e6 << static_cast<double>(seam_offset[0]) * inv_scale,
          static_cast<double>(seam_offset[1]) * inv_scale,
          static_cast<double>(seam_offset[2]) * inv_scale,
          static_cast<double>(seam_offset[3]),
          static_cast<double>(seam_offset[4]),
          static_cast<double>(seam_offset[5]);
    if (!e6.allFinite()) return false;

    Eigen::Matrix<double, 7, 1> dq_tilde = Eigen::Matrix<double, 7, 1>::Zero();
    bool ok = false;
    if (model.task_mask == kinematics::TaskSpaceMask::XYZ_3DOF) {
        ok = SolveDlsRows<3>(jh.topRows<3>(), arm, e6.head<3>(), dq_tilde);
    } else if (model.task_mask == kinematics::TaskSpaceMask::XYZ_YAW_4DOF) {
        Eigen::Matrix<double, 4, 7> j4 = Eigen::Matrix<double, 4, 7>::Zero();
        j4.topRows<3>() = jh.topRows<3>();
        j4.row(3) = jh.row(5);
        Eigen::Matrix<double, 4, 1> e4;
        e4 << e6(0), e6(1), e6(2), e6(5);
        ok = SolveDlsRows<4>(j4, arm, e4, dq_tilde);
    } else if (model.task_mask == kinematics::TaskSpaceMask::XYZ_TOOL_AXIS_5DOF) {
        Vector3 u1, u2;
        BuildPerp2(Vector3(tm[2], tm[6], tm[10]), u1, u2);
        Eigen::Matrix<double, 5, 7> j5 = Eigen::Matrix<double, 5, 7>::Zero();
        j5.topRows<3>() = jh.topRows<3>();
        for (int c = 0; c < arm; ++c) {
            j5(3, c) = u1.dot(jh.block<3, 1>(3, c));
            j5(4, c) = u2.dot(jh.block<3, 1>(3, c));
        }
        Eigen::Matrix<double, 5, 1> e5;
        e5 << e6(0), e6(1), e6(2), u1.dot(e6.tail<3>()), u2.dot(e6.tail<3>());
        ok = SolveDlsRows<5>(j5, arm, e5, dq_tilde);
    } else {
        ok = SolveDlsRows<6>(jh, arm, e6, dq_tilde);
    }
    if (!ok) return false;

    const double pris_scale = scale_mm * 1.0e-3;
    for (int i = 0; i < arm; ++i) {
        const auto u = static_cast<std::size_t>(i);
        const bool is_pris = (model.joint_kinds[u] == kinematics::JointKind::PRISMATIC);
        const double raw_dq = is_pris ? (dq_tilde(i) * pris_scale) : dq_tilde(i);
        const double cap = is_pris ? kMaxSeamJointOffsetM : kMaxSeamJointOffsetRad;
        const double dq = std::clamp(raw_dq, -cap, cap);
        if (!std::isfinite(dq)) return false;
        out_dq[u] = dq;
    }
    return true;
}

uint16_t RtSeamCorrector::StepSuperposition(
    const safety::SafetyConfig& cfg,
    const RtCommandV1& cmd,
    const RtFeedbackV1& fb,
    std::array<double, safety::MAX_JOINTS>& out_target_q,
    std::array<double, safety::MAX_JOINTS>& out_target_qd,
    const safety::SafetyKinematicsModelPod* model) noexcept {
    if ((cmd.opcode != RT_OP_SETPOINT && cmd.opcode != RT_OP_HOLD) ||
        !std::isfinite(cmd.override_pct) || cmd.override_pct < 0.0f || cmd.override_pct > 1.0f) {
        return RT_V_INVALID_INPUT;
    }
    for (int i = 0; i < RT_MAX_JOINTS; ++i) {
        if (!std::isfinite(cmd.q[i]) || !std::isfinite(cmd.qd[i]) ||
            !std::isfinite(fb.q[i]) || !std::isfinite(fb.qd[i])) {
            return RT_V_INVALID_INPUT;
        }
    }
    const uint16_t field_status = ValidateCommandSeamFields(cfg, cmd, model);
    if (field_status != RT_V_NONE) return field_status;

    if (cmd.opcode == RT_OP_HOLD) {
        for (int i = 0; i < RT_MAX_JOINTS; ++i) {
            out_target_q[static_cast<std::size_t>(i)] = fb.q[i];
            out_target_qd[static_cast<std::size_t>(i)] = 0.0;
        }
        return RT_V_NONE;
    }

    const double ovr = static_cast<double>(cmd.override_pct);
    if (!state_.active && cmd.seam_offset_enabled == 0u) {
        for (int i = 0; i < RT_MAX_JOINTS; ++i) {
            const auto idx = static_cast<std::size_t>(i);
            out_target_q[idx] = fb.q[i] + (cmd.q[i] - fb.q[i]) * ovr;
            out_target_qd[idx] = cmd.qd[i] * ovr;
        }
        return RT_V_NONE;
    }

    const bool use_ndof = (model != nullptr && model->enabled != 0u);
    if (!(use_ndof ? ValidNdofForSeam(cfg, *model) : ValidKinematicsForSeam(cfg))) return RT_V_INVALID_INPUT;
    const int arm = use_ndof ? static_cast<int>(model->arm_dof) : safety::MAX_ROBOT_JOINTS;
    const double dt = static_cast<double>(cfg.cycle_ns) * 1.0e-9;

    std::array<double, safety::MAX_JOINTS> q_nom_prev{}, q_nom_next{}, dq_des{};
    for (int i = 0; i < arm; ++i) {
        const auto u = static_cast<std::size_t>(i);
        const double act_dq = (i < 6) ? state_.active_dq_rad[u] : state_.active_dq_j7;
        const double act_dqd = (i < 6) ? state_.active_dqd_rad_s[u] : state_.active_dqd_j7_s;
        if (!std::isfinite(act_dq) || !std::isfinite(act_dqd)) return RT_V_INVALID_INPUT;
        q_nom_prev[u] = fb.q[i] - act_dq;
        q_nom_next[u] = q_nom_prev[u] + (cmd.q[i] - q_nom_prev[u]) * ovr;
    }
    for (int i = arm; i < cfg.num_joints && i < RT_MAX_JOINTS; ++i) {
        q_nom_next[static_cast<std::size_t>(i)] = fb.q[i] + (cmd.q[i] - fb.q[i]) * ovr;
    }

    if (cmd.seam_offset_enabled == 1u) {
        if (use_ndof) {
            if (!ComputeDesiredSeamJointOffsetNdof(cfg, *model, q_nom_next, cmd.seam_offset, dq_des)) {
                return RT_V_INVALID_INPUT;
            }
        } else {
            std::array<double, safety::MAX_ROBOT_JOINTS> ref6{}, dq6{};
            for (std::size_t i = 0; i < 6; ++i) ref6[i] = q_nom_next[i];
            if (!ComputeDesiredSeamJointOffset(cfg, ref6, cmd.seam_offset, dq6)) return RT_V_INVALID_INPUT;
            for (std::size_t i = 0; i < 6; ++i) dq_des[i] = dq6[i];
        }
    }

    bool any_clamped = false;
    bool still_active = (cmd.seam_offset_enabled == 1u);
    for (int i = 0; i < arm; ++i) {
        const auto u = static_cast<std::size_t>(i);
        const double v_cap = kMaxRtResidualAuthorityRatio * cfg.qd_max[u];
        const double a_cap = kMaxRtResidualAuthorityRatio * cfg.qdd_max[u];
        const double dv_cap = a_cap * dt;

        const double prev_dq = (i < 6) ? state_.active_dq_rad[u] : state_.active_dq_j7;
        const double raw_prev_dqd = (i < 6) ? state_.active_dqd_rad_s[u] : state_.active_dqd_j7_s;
        const double prev_dqd = std::clamp(raw_prev_dqd, -v_cap, v_cap);
        const double err = dq_des[u] - prev_dq;
        const double v_raw = err / dt;

        if (std::abs(v_raw) > v_cap + 1.0e-12 || std::abs(v_raw - prev_dqd) > dv_cap + 1.0e-12) {
            any_clamped = true;
        }

        const double rem = std::abs(err);
        double v_des = v_raw;
        if (dv_cap > 0.0 && rem > dv_cap * dt) {
            const double m = 0.5 * (-1.0 + std::sqrt(1.0 + (8.0 * rem) / (dv_cap * dt)));
            v_des = std::copysign(m * dv_cap, err);
        }

        const double v_lo = std::max(-v_cap, prev_dqd - dv_cap);
        const double v_hi = std::min( v_cap, prev_dqd + dv_cap);
        double v_seam = std::clamp(v_des, v_lo, v_hi);
        double next_dq = prev_dq + v_seam * dt;

        if (cmd.seam_offset_enabled == 0u && std::abs(next_dq) <= 1.0e-9 && std::abs(v_seam) <= 1.0e-6 &&
            std::abs(prev_dqd) <= dv_cap + 1.0e-12) {
            next_dq = 0.0;
            v_seam = 0.0;
        }
        if (next_dq != 0.0 || v_seam != 0.0) still_active = true;

        if (i < 6) {
            state_.active_dq_rad[u] = next_dq;
            state_.active_dqd_rad_s[u] = v_seam;
        } else {
            state_.active_dq_j7 = next_dq;
            state_.active_dqd_j7_s = v_seam;
        }
        out_target_q[u] = q_nom_next[u] + next_dq;
        out_target_qd[u] = cmd.qd[i] * ovr + v_seam;
    }
    for (int i = arm; i < 6; ++i) {
        state_.active_dq_rad[static_cast<std::size_t>(i)] = 0.0;
        state_.active_dqd_rad_s[static_cast<std::size_t>(i)] = 0.0;
    }
    if (arm < 7) {
        state_.active_dq_j7 = 0.0;
        state_.active_dqd_j7_s = 0.0;
    }
    state_.active = still_active;
    state_.clamped_20pct = any_clamped;

    for (int i = arm; i < RT_MAX_JOINTS; ++i) {
        const auto idx = static_cast<std::size_t>(i);
        if (i < cfg.num_joints) {
            out_target_q[idx] = fb.q[i] + (cmd.q[i] - fb.q[i]) * ovr;
            out_target_qd[idx] = cmd.qd[i] * ovr;
        } else {
            out_target_q[idx] = 0.0;
            out_target_qd[idx] = 0.0;
        }
    }
    return RT_V_NONE;
}

}  // namespace robotcore::rt

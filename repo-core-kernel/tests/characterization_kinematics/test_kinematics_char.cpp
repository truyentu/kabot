#include "robotcore/kinematics/AnalyticalPieperIK.hpp"
#include "robotcore/kinematics/ForwardKinematics.hpp"
#include "robotcore/kinematics/GeometricJacobian.hpp"
#include "robotcore/kinematics/KinematicsTypes.hpp"
#include "robotcore/kinematics/WristSingularityHandler.hpp"
#include "robotcore/kinematics/WeldTorchOrientation.hpp"
#include "robotcore/kinematics/TwistDecomposition.hpp"
#include "robotcore/kinematics/PositionerKinematics.hpp"
#include "AnalyticalKinematics.hpp"
#include "WristSingularityHandler.hpp"
#include "kinematics/SeamFrameBuilder.hpp"
#include "kinematics/TwistDecomposition.hpp"
#include "kinematics/PositionerKinematics.hpp"
#include "kinematics/PositionerInverseKinematics.hpp"
#include "kinematics/GravityConstraintSolver.hpp"
#include "cad/TorchOrientationComputer.hpp"

#include <Eigen/Dense>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <limits>
#include <random>
#include <sstream>
#include <string>
#include <vector>

namespace core_kin = robotcore::kinematics;
namespace legacy_kin = robot_controller::kinematics::analytical;

namespace {

constexpr double PI_VAL = 3.14159265358979323846, D2R = PI_VAL / 180.0;
constexpr double EPS_POS_FK = 1e-9, EPS_ROT_FK = 1e-12;  // mm, matrix/orthogonality
constexpr double EPS_JAC = 1e-9, EPS_JAC_FD = 1e-5;      // mm/rad & rad/rad, FD tol
constexpr double EPS_IK_POS = 1e-6, EPS_IK_ORI = 1e-9;   // mm, rad

struct Counters {
    int oracle_checks = 0, oracle_fails = 0, fk_checks = 0, fk_fails = 0;
    int jac_checks = 0, jac_fails = 0, ik_checks = 0, ik_fails = 0;
    int domain_checks = 0, domain_fails = 0, observations = 0;
};

void Check(bool ok, int& count, int& fails, const char* tag, const std::string& detail = {}) {
    ++count;
    if (!ok) { ++fails; std::cerr << "[FAIL] " << tag << (detail.empty() ? "" : (": " + detail)) << "\n"; }
}
void Observe(Counters& c, const char* tag, const std::string& detail) {
    ++c.observations; std::cout << "[OBS] " << tag << ": " << detail << "\n";
}

using Mat4 = std::array<double, 16>; using Mat6 = std::array<double, 36>;
using Vec6 = std::array<double, 6>;  using Vec3 = std::array<double, 3>;

Mat4 Mat4Mul(const Mat4& a, const Mat4& b) {
    Mat4 out{};
    for (int r = 0; r < 4; ++r)
        for (int c = 0; c < 4; ++c) {
            double s = 0.0;
            for (int k = 0; k < 4; ++k) s += a[4 * r + k] * b[4 * k + c];
            out[4 * r + c] = s;
        }
    return out;
}

// Independent Standard-DH FK oracle: T_i = Rz(sign*q+off)*Tz(d)*Tx(a)*Rx(alpha), tool = ZYX.
Mat4 OracleFK(const core_kin::RobotKinConfig& cfg, const Vec6& q, const Vec3& tcp_xyz, const Vec3& tcp_rpy) {
    Mat4 T{1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1};
    for (int i = 0; i < 6; ++i) {
        const auto& dh = cfg.dh_table.params[i];
        const double th = dh.sign * q[i] + dh.theta_offset;
        const double ct = std::cos(th), st = std::sin(th), ca = std::cos(dh.alpha), sa = std::sin(dh.alpha);
        T = Mat4Mul(T, {ct, -st * ca, st * sa, dh.a * ct,
                        st,  ct * ca,-ct * sa, dh.a * st,
                         0,       sa,      ca, dh.d,
                         0,        0,       0, 1});
    }
    const double cr = std::cos(tcp_rpy[0]), sr = std::sin(tcp_rpy[0]);
    const double cp = std::cos(tcp_rpy[1]), sp = std::sin(tcp_rpy[1]);
    const double cy = std::cos(tcp_rpy[2]), sy = std::sin(tcp_rpy[2]);
    return Mat4Mul(T, {cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, tcp_xyz[0],
                       sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, tcp_xyz[1],
                           -sp,                cp * sr,                cp * cr, tcp_xyz[2],
                             0,                      0,                      0, 1});
}

Mat6 OracleJacobian(const core_kin::RobotKinConfig& cfg, const Vec6& q, const Vec3& tcp_xyz, const Vec3& tcp_rpy) {
    Mat4 T{1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1};
    std::array<Vec3, 6> orig{}, zaxis{};
    for (int i = 0; i < 6; ++i) {
        const auto& dh = cfg.dh_table.params[i];
        orig[i] = {T[3], T[7], T[11]};
        zaxis[i] = {dh.sign * T[2], dh.sign * T[6], dh.sign * T[10]};
        const double th = dh.sign * q[i] + dh.theta_offset;
        const double ct = std::cos(th), st = std::sin(th), ca = std::cos(dh.alpha), sa = std::sin(dh.alpha);
        T = Mat4Mul(T, {ct, -st * ca, st * sa, dh.a * ct,
                        st,  ct * ca,-ct * sa, dh.a * st,
                         0,       sa,      ca, dh.d,
                         0,        0,       0, 1});
    }
    const Mat4 tcp = OracleFK(cfg, q, tcp_xyz, tcp_rpy);
    const Vec3 p_tip{tcp[3], tcp[7], tcp[11]};
    Mat6 J{};
    for (int i = 0; i < 6; ++i) {
        const double rx = p_tip[0] - orig[i][0], ry = p_tip[1] - orig[i][1], rz = p_tip[2] - orig[i][2];
        const auto& z = zaxis[i];
        J[0 * 6 + i] = z[1] * rz - z[2] * ry;
        J[1 * 6 + i] = z[2] * rx - z[0] * rz;
        J[2 * 6 + i] = z[0] * ry - z[1] * rx;
        J[3 * 6 + i] = z[0]; J[4 * 6 + i] = z[1]; J[5 * 6 + i] = z[2];
    }
    return J;
}

Mat6 OracleFiniteDiffJacobian(const core_kin::RobotKinConfig& cfg, const Vec6& q,
                              const Vec3& tcp_xyz, const Vec3& tcp_rpy) {
    constexpr double h = 1e-6;
    const Mat4 T0 = OracleFK(cfg, q, tcp_xyz, tcp_rpy);
    Eigen::Matrix3d R0;
    for (int r = 0; r < 3; ++r) for (int c = 0; c < 3; ++c) R0(r, c) = T0[4 * r + c];
    Mat6 J{};
    for (int j = 0; j < 6; ++j) {
        Vec6 qp = q, qm = q; qp[j] += h; qm[j] -= h;
        const Mat4 Tp = OracleFK(cfg, qp, tcp_xyz, tcp_rpy), Tm = OracleFK(cfg, qm, tcp_xyz, tcp_rpy);
        J[0 * 6 + j] = (Tp[3] - Tm[3]) / (2.0 * h);
        J[1 * 6 + j] = (Tp[7] - Tm[7]) / (2.0 * h);
        J[2 * 6 + j] = (Tp[11] - Tm[11]) / (2.0 * h);
        Eigen::Matrix3d Rp, Rm;
        for (int r = 0; r < 3; ++r) for (int c = 0; c < 3; ++c) { Rp(r, c) = Tp[4 * r + c]; Rm(r, c) = Tm[4 * r + c]; }
        const Eigen::Matrix3d skew = ((Rp - Rm) / (2.0 * h)) * R0.transpose();
        J[3 * 6 + j] = 0.5 * (skew(2, 1) - skew(1, 2));
        J[4 * 6 + j] = 0.5 * (skew(0, 2) - skew(2, 0));
        J[5 * 6 + j] = 0.5 * (skew(1, 0) - skew(0, 1));
    }
    return J;
}

double MaxErr(double a, double b) {
    return (std::isfinite(a) && std::isfinite(b)) ? (a < b ? b : a) : std::numeric_limits<double>::quiet_NaN();
}

double PosErrMm(const Mat4& a, const Mat4& b) {
    const double dx = a[3] - b[3], dy = a[7] - b[7], dz = a[11] - b[11];
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}

double MaxRotMatErr(const Mat4& a, const Mat4& b) {
    double m = 0.0;
    for (int r = 0; r < 3; ++r) for (int c = 0; c < 3; ++c) m = MaxErr(m, std::abs(a[4 * r + c] - b[4 * r + c]));
    return m;
}

// Uniformly conditioned SO(3) geodesic angle over [0, pi], NaN-propagating.
double OriAngleErrRad(const Mat4& a, const Mat4& b) {
    double R[3][3]{};
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            for (int k = 0; k < 3; ++k) R[i][j] += a[4 * k + i] * b[4 * k + j];
    const double sx = 0.5 * (R[2][1] - R[1][2]), sy = 0.5 * (R[0][2] - R[2][0]), sz = 0.5 * (R[1][0] - R[0][1]);
    return std::atan2(std::sqrt(sx * sx + sy * sy + sz * sz), 0.5 * (R[0][0] + R[1][1] + R[2][2] - 1.0));
}

bool IsRigidSO3(const Mat4& T, double tol) {
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j) {
            double dot = 0.0;
            for (int k = 0; k < 3; ++k) dot += T[4 * k + i] * T[4 * k + j];
            if (!(std::abs(dot - (i == j ? 1.0 : 0.0)) <= tol)) return false;
        }
    const double det = T[0] * (T[5] * T[10] - T[6] * T[9]) - T[1] * (T[4] * T[10] - T[6] * T[8]) +
                       T[2] * (T[4] * T[9] - T[5] * T[8]);
    return (std::abs(det - 1.0) <= tol) && T[12] == 0.0 && T[13] == 0.0 && T[14] == 0.0 && T[15] == 1.0;
}

Mat4 EigenToMat4(const Eigen::Matrix4d& M) {
    Mat4 out{};
    for (int r = 0; r < 4; ++r) for (int c = 0; c < 4; ++c) out[4 * r + c] = M(r, c);
    return out;
}

core_kin::RobotKinConfig BuildConfig(const char* name, const std::array<core_kin::DHParam, 6>& p) {
    core_kin::RobotKinConfig cfg;
    cfg.name = name; cfg.num_joints = 6;
    cfg.dh_table.convention = core_kin::DHConvention::STANDARD_DH;
    cfg.dh_table.num_joints = 6; cfg.dh_table.params = p; cfg.joints.resize(6);
    for (int i = 0; i < 6; ++i) { cfg.joints[i].is_revolute = true; cfg.joints[i].dh = p[i]; }
    return cfg;
}

core_kin::RobotKinConfig BuildMA2010Config() {
    return BuildConfig("ma2010_fixture", {{
        {150.0, -90.0 * D2R,  505.0,   0.0,       +1.0, -3.1416, 3.1416},
        {760.0,   0.0,          0.0, -90.0 * D2R, +1.0, -1.8326, 2.7052},
        {200.0, -90.0 * D2R,    0.0,   0.0,       -1.0, -1.5009, 2.7925},
        {  0.0,  90.0 * D2R, 1082.0,   0.0,       -1.0, -2.6180, 2.6180},
        {  0.0, -90.0 * D2R,    0.0,   0.0,       -1.0, -2.3562, 1.5708},
        {  0.0,   0.0,        100.0,   0.0,       -1.0, -3.6652, 3.6652},
    }});
}

core_kin::RobotKinConfig BuildGeneric6RConfig() {
    return BuildConfig("generic_6axis_fixture", {{
        {150.0, -90.0 * D2R, 505.0,   0.0,       +1.0, -PI_VAL, PI_VAL},
        {760.0,   0.0,         0.0, -90.0 * D2R, +1.0, -120.0 * D2R, 120.0 * D2R},
        {  0.0,  90.0 * D2R,   0.0,   0.0,       +1.0, -150.0 * D2R, 150.0 * D2R},
        {  0.0, -90.0 * D2R, 900.0,   0.0,       +1.0, -PI_VAL, PI_VAL},
        {  0.0,  90.0 * D2R,   0.0,   0.0,       +1.0, -120.0 * D2R, 120.0 * D2R},
        {  0.0,   0.0,       100.0,   0.0,       -1.0, -2.0 * PI_VAL, 2.0 * PI_VAL},
    }});
}

bool RunOraclePreFlight(Counters& c, const core_kin::RobotKinConfig& ma2010,
                        const core_kin::RobotKinConfig& gen6) {
    const Mat4 m0 = OracleFK(ma2010, {0,0,0,0,0,0}, {0,0,0}, {0,0,0});
    const Mat4 m0_exp{0,0,1,1332, 0,-1,0,0, 1,0,0,1465, 0,0,0,1};
    Check(PosErrMm(m0, m0_exp) <= EPS_POS_FK, c.oracle_checks, c.oracle_fails, "oracle_ma2010_home_pos");
    Check(MaxRotMatErr(m0, m0_exp) <= EPS_ROT_FK, c.oracle_checks, c.oracle_fails, "oracle_ma2010_home_rot");
    Check(IsRigidSO3(m0, EPS_ROT_FK), c.oracle_checks, c.oracle_fails, "oracle_ma2010_home_so3");

    const Mat4 g0 = OracleFK(gen6, {0,0,0,0,0,0}, {0,0,100}, {0,0,0});
    const Mat4 g0_exp{0,0,-1,-950, 0,1,0,0, 1,0,0,1265, 0,0,0,1};
    Check(PosErrMm(g0, g0_exp) <= EPS_POS_FK, c.oracle_checks, c.oracle_fails, "oracle_gen6_home_pos");
    Check(MaxRotMatErr(g0, g0_exp) <= EPS_ROT_FK, c.oracle_checks, c.oracle_fails, "oracle_gen6_home_rot");

    core_kin::RobotKinConfig plan_cfg = gen6;
    for (int i = 0; i < 6; ++i) plan_cfg.dh_table.params[i] = {0, 0, 0, 0, 1.0, -PI_VAL, PI_VAL};
    plan_cfg.dh_table.params[0] = {100.0, 0.0, 50.0, 0.0, +1.0, -PI_VAL, PI_VAL};
    plan_cfg.dh_table.params[1] = {200.0, 0.0,  0.0, 0.0, -1.0, -PI_VAL, PI_VAL};
    const Mat4 pq = OracleFK(plan_cfg, {0.5 * PI_VAL, -0.5 * PI_VAL, 0, 0, 0, 0}, {0,0,0}, {0,0,0});
    const Mat4 pq_exp{-1,0,0,-200, 0,-1,0,100, 0,0,1,50, 0,0,0,1};
    Check(PosErrMm(pq, pq_exp) <= EPS_POS_FK && MaxRotMatErr(pq, pq_exp) <= EPS_ROT_FK,
          c.oracle_checks, c.oracle_fails, "oracle_planar_quarter_turn_signed");

    core_kin::RobotKinConfig id_cfg = gen6;
    for (int i = 0; i < 6; ++i) id_cfg.dh_table.params[i] = {0, 0, 0, 0, 1.0, -PI_VAL, PI_VAL};
    const Mat4 t306090 = OracleFK(id_cfg, {0,0,0,0,0,0}, {1,2,3}, {PI_VAL / 6.0, PI_VAL / 3.0, PI_VAL / 2.0});
    const double r3 = std::sqrt(3.0);
    const Mat4 t_exp{0, -r3 / 2.0, 0.5, 1, 0.5, r3 / 4.0, 0.75, 2, -r3 / 2.0, 0.25, r3 / 4.0, 3, 0,0,0,1};
    Check(PosErrMm(t306090, t_exp) <= EPS_POS_FK && MaxRotMatErr(t306090, t_exp) <= EPS_ROT_FK,
          c.oracle_checks, c.oracle_fails, "oracle_zyx_30_60_90");

    const Vec6 q_ref{0.35, -0.45, 0.55, -0.7, 0.85, -0.4};
    auto check_fd_jac = [&](const core_kin::RobotKinConfig& cfg, const Vec3& xyz, const Vec3& rpy, const char* tag) {
        const Mat6 j_ana = OracleJacobian(cfg, q_ref, xyz, rpy), j_fd = OracleFiniteDiffJacobian(cfg, q_ref, xyz, rpy);
        double max_j = 0.0;
        for (int i = 0; i < 36; ++i) max_j = MaxErr(max_j, std::abs(j_ana[i] - j_fd[i]));
        Check(max_j <= EPS_JAC_FD, c.oracle_checks, c.oracle_fails, tag);
    };
    check_fd_jac(ma2010, {0,0,0}, {0,0,0}, "oracle_jac_vs_fd");
    check_fd_jac(gen6, {15,-25,110}, {0.3,-0.5,0.8}, "oracle_jac_tcp_vs_fd");

    const Mat4 id4{1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1};
    const double tiny = 1e-12, near_pi = PI_VAL - tiny;
    const Mat4 rz_t{std::cos(tiny),-std::sin(tiny),0,0, std::sin(tiny),std::cos(tiny),0,0, 0,0,1,0, 0,0,0,1};
    const Mat4 rz_90{0,-1,0,0, 1,0,0,0, 0,0,1,0, 0,0,0,1};
    const Mat4 rz_pi{std::cos(near_pi),-std::sin(near_pi),0,0, std::sin(near_pi),std::cos(near_pi),0,0, 0,0,1,0, 0,0,0,1};
    Check(OriAngleErrRad(id4, id4) == 0.0 && std::abs(OriAngleErrRad(id4, rz_t) - tiny) <= 1e-15 &&
          std::abs(OriAngleErrRad(id4, rz_90) - 0.5 * PI_VAL) <= 1e-15 &&
          std::abs(OriAngleErrRad(id4, rz_pi) - near_pi) <= 1e-15,
          c.oracle_checks, c.oracle_fails, "oracle_geodesic_angle_metric");
    return c.oracle_fails == 0;
}

}  // namespace

int main() {
    Counters c{};
    const auto ma2010 = BuildMA2010Config();
    const auto gen6 = BuildGeneric6RConfig();
    if (!RunOraclePreFlight(c, ma2010, gen6)) {
        std::cerr << "FATAL: Oracle pre-flight self-checks failed (" << c.oracle_fails << ")\n";
        return 2;
    }

    const legacy_kin::AnalyticalKinematics legacy{};
    const Vec3 zero3{0.0, 0.0, 0.0};
    const std::vector<Vec6> poses = {
        {0.0, 0.0, 0.0, 0.0, 0.0, 0.0},           {0.3, -0.4, 0.5, -0.6, 0.7, -0.8},
        {-0.8, 0.6, -0.4, 1.1, -0.9, 1.4},        {1.2, -0.9, 0.8, -1.5, 0.4, -2.0},
        {-1.5, 0.3, 1.1, 0.8, -1.2, 0.5},         {0.15, 0.85, -0.75, -0.35, -0.65, 2.5},
        {-2.2, -0.2, 0.2, 1.8, 0.9, -1.1},        {0.6, 1.2, -1.1, -0.9, -1.5, 0.3},
        {2.5, -1.1, 1.6, 2.0, -0.3, -3.0},        {-0.4, 0.1, -0.2, 0.5, 1.1, 0.9},
        {0.7, -0.5, 0.9, -0.2, -0.8, -0.4},       {-1.0, 0.5, 0.4, 1.3, 0.6, 1.7},
    };

    // --- 1. 3-Way FK & Geometric Jacobian (MA2010, mm/rad, Standard-DH, signs, offsets) ---
    double max_fk_core_pos = 0.0, max_fk_leg_pos = 0.0, max_fk_rot = 0.0;
    double max_jac_core = 0.0, max_jac_leg = 0.0, max_jac_cross = 0.0;
    for (const auto& q : poses) {
        const Mat4 t_ora = OracleFK(ma2010, q, zero3, zero3);
        core_kin::FkTransform t_core{};
        const bool ok_core = core_kin::ComputeForwardKinematics(ma2010, q, zero3, zero3, t_core);
        legacy_kin::JointAngles lq; lq.q = q;
        const Mat4 t_leg = EigenToMat4(legacy.computeFK(lq).toTransform());
        const Mat4 t_leg_raw = EigenToMat4(legacy.computeAllTransforms(lq)[6]);

        const double e_cp = PosErrMm(t_core, t_ora), e_lp = PosErrMm(t_leg, t_ora);
        const double e_cr = MaxRotMatErr(t_core, t_ora), e_lr = MaxRotMatErr(t_leg, t_ora);
        const double e_raw = MaxRotMatErr(t_leg_raw, t_ora);
        max_fk_core_pos = MaxErr(max_fk_core_pos, e_cp);
        max_fk_leg_pos = MaxErr(max_fk_leg_pos, e_lp);
        max_fk_rot = MaxErr(max_fk_rot, MaxErr(e_cr, MaxErr(e_lr, e_raw)));

        Check(ok_core && e_cp <= EPS_POS_FK && e_cr <= EPS_ROT_FK && IsRigidSO3(t_core, EPS_ROT_FK),
              c.fk_checks, c.fk_fails, "core_fk_vs_oracle");
        Check(e_lp <= EPS_POS_FK && e_lr <= EPS_ROT_FK && e_raw <= EPS_ROT_FK && IsRigidSO3(t_leg, EPS_ROT_FK),
              c.fk_checks, c.fk_fails, "legacy_fk_vs_oracle");
        Check(PosErrMm(t_core, t_leg) <= EPS_POS_FK && MaxRotMatErr(t_core, t_leg) <= EPS_ROT_FK,
              c.fk_checks, c.fk_fails, "core_fk_vs_legacy");

        const Mat6 j_ora = OracleJacobian(ma2010, q, zero3, zero3);
        core_kin::GeometricJacobian j_core{};
        const bool ok_j = core_kin::ComputeGeometricJacobian(ma2010, q, zero3, zero3, j_core);
        const auto j_leg_e = legacy.computeJacobian(lq);
        double ec = 0.0, el = 0.0, ex = 0.0;
        for (int r = 0; r < 6; ++r)
            for (int col = 0; col < 6; ++col) {
                const int k = 6 * r + col;
                ec = MaxErr(ec, std::abs(j_core[k] - j_ora[k]));
                el = MaxErr(el, std::abs(j_leg_e(r, col) - j_ora[k]));
                ex = MaxErr(ex, std::abs(j_core[k] - j_leg_e(r, col)));
            }
        max_jac_core = MaxErr(max_jac_core, ec);
        max_jac_leg = MaxErr(max_jac_leg, el);
        max_jac_cross = MaxErr(max_jac_cross, ex);
        Check(ok_j && ec <= EPS_JAC, c.jac_checks, c.jac_fails, "core_jac_vs_oracle");
        Check(el <= EPS_JAC, c.jac_checks, c.jac_fails, "legacy_jac_vs_oracle");
        Check(ex <= EPS_JAC, c.jac_checks, c.jac_fails, "core_jac_vs_legacy");
    }

    // --- 2. Config-Driven Generic 6R + Non-Zero ZYX TCP (Core vs Oracle) ---
    const Vec3 tcp_xyz{15.0, -25.0, 110.0}, tcp_rpy{0.3, -0.5, 0.8};
    for (size_t idx = 0; idx < 6; ++idx) {
        const auto& q = poses[idx];
        const Mat4 t_ora = OracleFK(gen6, q, tcp_xyz, tcp_rpy);
        core_kin::FkTransform t_core{};
        const bool ok = core_kin::ComputeForwardKinematics(gen6, q, tcp_xyz, tcp_rpy, t_core);
        const double ep = PosErrMm(t_core, t_ora), er = MaxRotMatErr(t_core, t_ora);
        max_fk_core_pos = MaxErr(max_fk_core_pos, ep); max_fk_rot = MaxErr(max_fk_rot, er);
        Check(ok && ep <= EPS_POS_FK && er <= EPS_ROT_FK && IsRigidSO3(t_core, EPS_ROT_FK),
              c.fk_checks, c.fk_fails, "core_gen6_tcp_zyx_fk");
        const Mat6 j_ora = OracleJacobian(gen6, q, tcp_xyz, tcp_rpy);
        core_kin::GeometricJacobian j_core{};
        const bool okj = core_kin::ComputeGeometricJacobian(gen6, q, tcp_xyz, tcp_rpy, j_core);
        double mj = 0.0;
        for (int k = 0; k < 36; ++k) mj = MaxErr(mj, std::abs(j_core[k] - j_ora[k]));
        max_jac_core = MaxErr(max_jac_core, mj);
        Check(okj && mj <= EPS_JAC, c.jac_checks, c.jac_fails, "core_gen6_tcp_jac");
    }

    // --- 3. Legacy Analytical IK Multi-Branch Round-Trip (Oracle & Core FK Cross-Check) ---
    size_t max_branches = 0;
    double max_ik_pos_err = 0.0, max_ik_ori_err = 0.0;
    for (size_t idx = 1; idx < poses.size(); ++idx) {
        const auto& q = poses[idx];
        const Mat4 target_T = OracleFK(ma2010, q, zero3, zero3);
        legacy_kin::JointAngles lq; lq.q = q;
        const auto ik = legacy.computeIK(legacy.computeFK(lq));
        max_branches = std::max(max_branches, ik.count());
        Check(ik.hasSolution() && ik.count() <= 8, c.ik_checks, c.ik_fails, "ik_has_1_to_8_solutions");

        bool matched_seed = false;
        for (const auto& sol : ik.solutions) {
            Check(legacy.isWithinJointLimits(sol), c.ik_checks, c.ik_fails, "ik_sol_within_limits");
            core_kin::FkTransform fk_c{};
            const bool ok_c = core_kin::ComputeForwardKinematics(ma2010, sol.q, zero3, zero3, fk_c);
            const Mat4 fk_o = OracleFK(ma2010, sol.q, zero3, zero3);
            const double ep = MaxErr(PosErrMm(fk_c, target_T), PosErrMm(fk_o, target_T));
            const double eo = MaxErr(OriAngleErrRad(fk_c, target_T), OriAngleErrRad(fk_o, target_T));
            max_ik_pos_err = MaxErr(max_ik_pos_err, ep);
            max_ik_ori_err = MaxErr(max_ik_ori_err, eo);
            Check(ok_c && ep <= EPS_IK_POS && eo <= EPS_IK_ORI, c.ik_checks, c.ik_fails, "ik_roundtrip_oracle_and_core");
            double max_dq = 0.0;
            for (int j = 0; j < 6; ++j) max_dq = MaxErr(max_dq, std::abs(sol.q[j] - q[j]));
            if (max_dq <= 1e-7) matched_seed = true;
        }
        Check(matched_seed, c.ik_checks, c.ik_fails, "ik_recovers_generating_branch");
    }
    Check(max_branches >= 4, c.ik_checks, c.ik_fails, "ik_multi_branch_at_least_4");

    // computeIKNearest branch continuity & computeWeldingIK non-trivial tool-Z spin psi != 0.
    {
        legacy_kin::JointAngles q_prev{poses[1]}, q_next{poses[1]};
        for (int j = 0; j < 6; ++j) q_next.q[j] += 0.03;
        const auto near = legacy.computeIKNearest(legacy.computeFK(q_next), q_prev);
        double max_dq = 999.0;
        if (near.has_value()) {
            max_dq = 0.0;
            for (int j = 0; j < 6; ++j) max_dq = MaxErr(max_dq, std::abs(near->q[j] - q_next.q[j]));
        }
        Check(near.has_value() && max_dq <= 1e-7, c.ik_checks, c.ik_fails, "ik_nearest_continuity");

        auto tgt = legacy.computeFK(q_prev);
        tgt.orientation = Eigen::Quaterniond(tgt.rotationMatrix() * Eigen::AngleAxisd(0.7, Eigen::Vector3d::UnitZ()));
        const Mat4 tgt_T = EigenToMat4(tgt.toTransform());
        const auto wres = legacy.computeWeldingIK(tgt, q_prev);
        core_kin::FkTransform wfk{};
        const bool ok_w = wres.valid && core_kin::ComputeForwardKinematics(ma2010, wres.joints.q, zero3, zero3, wfk);
        const double w_pos = ok_w ? PosErrMm(wfk, tgt_T) : 999.0;
        const double z_dot = ok_w ? (wfk[2] * tgt_T[2] + wfk[6] * tgt_T[6] + wfk[10] * tgt_T[10]) : -1.0;
        Check(ok_w && legacy.isWithinJointLimits(wres.joints) && w_pos <= EPS_IK_POS && z_dot >= 1.0 - 1e-12 &&
              std::isfinite(wres.psi) && std::abs(wres.psi) > 0.1,
              c.ik_checks, c.ik_fails, "welding_ik_tool_z_preservation");
    }

    // --- 4. Domain Checks: Unreachable, Joint-Limit Rejection, Core Nonfinite Fail-Closed ---
    {
        legacy_kin::Pose far_p; far_p.position = Eigen::Vector3d(5000.0, 0.0, 500.0);
        Check(!legacy.computeIK(far_p).hasSolution() && !legacy.computeIKRaw(far_p).hasSolution(),
              c.domain_checks, c.domain_fails, "unreachable_beyond_max_reach");

        legacy_kin::Pose inner_p; inner_p.position = Eigen::Vector3d(150.0, 0.0, 605.0);
        Check(!legacy.computeIK(inner_p).hasSolution() && !legacy.computeIKRaw(inner_p).hasSolution(),
              c.domain_checks, c.domain_fails, "unreachable_inner_deadzone");

        legacy_kin::JointAngles q_out{{0.2, -1.9, 0.3, 0.1, 0.5, -0.2}};
        const auto p_out = legacy.computeFK(q_out);
        const auto raw_out = legacy.computeIKRaw(p_out), filt_out = legacy.computeIK(p_out);
        bool all_in_lim = true;
        for (const auto& s : filt_out.solutions) if (!legacy.isWithinJointLimits(s)) all_in_lim = false;
        Check(raw_out.count() > filt_out.count() && all_in_lim, c.domain_checks, c.domain_fails,
              "joint_limit_filter_no_silent_clamp");

        const auto p_all_out = legacy.computeFK(legacy_kin::JointAngles{{0.0, 3.0, 1.2, 0.0, 0.5, 0.0}});
        Check(legacy.computeIKRaw(p_all_out).count() > 0 && legacy.computeIK(p_all_out).count() == 0,
              c.domain_checks, c.domain_fails, "unreachable_with_limits_all_branches_rejected");

        const double nan_v = std::numeric_limits<double>::quiet_NaN();
        const double inf_v = std::numeric_limits<double>::infinity();
        core_kin::FkTransform fk_sent; fk_sent.fill(42.0);
        core_kin::GeometricJacobian j_sent; j_sent.fill(-7.0);
        for (double bad : {nan_v, inf_v, -inf_v}) {
            Vec6 bq{bad, 0, 0, 0, 0, 0};
            auto fk_o = fk_sent; auto j_o = j_sent;
            Check(!core_kin::ComputeForwardKinematics(ma2010, bq, zero3, zero3, fk_o) && fk_o == fk_sent,
                  c.domain_checks, c.domain_fails, "core_fk_nonfinite_fail_closed");
            Check(!core_kin::ComputeGeometricJacobian(ma2010, bq, zero3, zero3, j_o) && j_o == j_sent,
                  c.domain_checks, c.domain_fails, "core_jac_nonfinite_fail_closed");
        }
    }

    // --- 5. Singularity & Legacy Nonfinite Observations ([OBS] separated from pass/fail) ---
    auto observe_sing = [&](const char* name, const Vec6& q_sing, bool use_ref) {
        legacy_kin::JointAngles lq{q_sing};
        const auto tgt = legacy.computeFK(lq);
        const Mat4 tgt_T = OracleFK(ma2010, q_sing, zero3, zero3);
        const Eigen::Vector3d wc = tgt.position - 100.0 * tgt.rotationMatrix().col(2);
        const double wc_rxy = std::hypot(wc.x(), wc.y());
        const auto ik = use_ref ? legacy.computeIKRaw(tgt, &lq) : legacy.computeIK(tgt);
        double best_p = 1e9, best_o = 1e9, best_score = 1e18, worst_p = 0.0;
        for (const auto& s : ik.solutions) {
            const Mat4 fk_o = OracleFK(ma2010, s.q, zero3, zero3);
            const double ep = PosErrMm(fk_o, tgt_T), eo = OriAngleErrRad(fk_o, tgt_T);
            worst_p = MaxErr(worst_p, ep);
            if (ep + 1000.0 * eo < best_score) { best_score = ep + 1000.0 * eo; best_p = ep; best_o = eo; }
        }
        std::ostringstream oss;
        oss << std::scientific << std::setprecision(3) << "sols=" << ik.count() << " wc_rxy_mm=" << wc_rxy
            << " best_pos_mm=" << best_p << " best_ori_rad=" << best_o << " worst_pos_mm=" << worst_p
            << " legacy_isSingularity=" << (legacy.isSingularity(lq) ? "true" : "false");
        Observe(c, name, oss.str());
    };
    const double q2_overhead = std::acos(-150.0 / std::hypot(960.0, 1082.0)) - std::atan2(1082.0, 960.0) + 0.5 * PI_VAL;
    const double q3_extended = std::atan2(1082.0, 200.0);  // th3 = -q3 = -zeta => cos_elbow = -1
    observe_sing("sing_wrist_q5_zero", {0.2, -0.3, 0.4, 0.5, 0.0, -0.3}, false);
    observe_sing("sing_wrist_q5_zero_with_ref", {0.2, -0.3, 0.4, 0.5, 0.0, -0.3}, true);
    observe_sing("sing_wrist_q5_1e-6", {0.2, -0.3, 0.4, 0.5, 1e-6, -0.3}, false);
    observe_sing("sing_shoulder_overhead_exact", {0.3, q2_overhead, 0.0, 0.2, 0.7, -0.1}, false);
    observe_sing("sing_elbow_extended_exact", {0.1, 0.2, q3_extended, 0.0, 0.6, 0.0}, false);

    // Nonfinite legacy observations (±Inf omitted to avoid documented infinite loop in normalizeAngle).
    {
        auto obs_ik = [&](const char* tag, const legacy_kin::Pose& p) {
            const auto r = legacy.computeIK(p); size_t nonfinite = 0;
            for (const auto& s : r.solutions) for (double v : s.q) if (!std::isfinite(v)) { ++nonfinite; break; }
            Observe(c, tag, "sols=" + std::to_string(r.count()) + " nonfinite_sols=" + std::to_string(nonfinite));
        };
        const double nan_v = std::numeric_limits<double>::quiet_NaN();
        legacy_kin::Pose p1, p2, p3;
        p1.position = Eigen::Vector3d(nan_v, 0.0, 1000.0); obs_ik("legacy_ik_nan_pos", p1);
        p2.position = p3.position = Eigen::Vector3d(1332.0, 0.0, 1465.0);
        p2.orientation = Eigen::Quaterniond(nan_v, 0, 0, 0); obs_ik("legacy_ik_nan_quat", p2);
        p3.orientation = Eigen::Quaterniond(0, 0, 0, 0); obs_ik("legacy_ik_zero_quat", p3);
    }

    // --- 6. B12-U1 1-1 Differential Cross-Checks (1,000 MA2010 IK + 100 WeldingIK + 200 WristSingularity) ---
    {
        std::array<core_kin::DHParam, 6> exact_dh{};
        for (std::size_t i = 0; i < 6; ++i) {
            const auto& d = legacy.dhParams()[i];
            exact_dh[i] = {d.a, d.alpha, d.d, d.theta_offset, d.sign, d.q_min, d.q_max};
        }
        const auto ma2010_exact = BuildConfig("ma2010_exact", exact_dh);
        std::mt19937_64 rng(0xB12C01ULL);
        for (int p = 0; p < 1000; ++p) {
            Vec6 qg{};
            for (std::size_t j = 0; j < 6; ++j)
                qg[j] = std::uniform_real_distribution<double>(exact_dh[j].q_min + 0.05, exact_dh[j].q_max - 0.05)(rng);
            if (std::abs(qg[4]) < 0.03) qg[4] = (qg[4] >= 0.0) ? 0.05 : -0.05;
            const auto pose_leg = legacy.computeFK(legacy_kin::JointAngles{qg});
            const Mat4 tgt_T = EigenToMat4(pose_leg.toTransform());
            const auto ik_leg = legacy.computeIK(pose_leg);
            core_kin::PieperIkSolutionSet ik_core{};
            const auto st = core_kin::SolvePieperIk6(ma2010_exact, tgt_T, zero3, zero3, ik_core, nullptr);
            bool ok_pair = (st == core_kin::PieperIkStatus::OK) && (ik_core.count > 0);
            for (uint8_t k = 0; k < ik_core.count; ++k) {
                bool matched = false;
                for (const auto& ls : ik_leg.solutions) {
                    double md = 0.0;
                    for (std::size_t j = 0; j < 6; ++j)
                        md = std::max(md, std::abs(std::remainder(ik_core.solutions[k].q[j] - ls.q[j], 2.0 * PI_VAL)));
                    if (md <= 1e-6) { matched = true; break; }
                }
                if (!matched) ok_pair = false;
            }
            for (const auto& ls : ik_leg.solutions) {
                bool strictly_in = std::abs(ls.q[4]) > 1e-4;
                for (std::size_t j = 0; j < 6; ++j)
                    if (ls.q[j] < exact_dh[j].q_min + 1e-5 || ls.q[j] > exact_dh[j].q_max - 1e-5) strictly_in = false;
                if (!strictly_in) continue;
                bool matched = false;
                for (uint8_t k = 0; k < ik_core.count; ++k) {
                    double md = 0.0;
                    for (std::size_t j = 0; j < 6; ++j)
                        md = std::max(md, std::abs(std::remainder(ik_core.solutions[k].q[j] - ls.q[j], 2.0 * PI_VAL)));
                    if (md <= 1e-6) { matched = true; break; }
                }
                if (!matched) ok_pair = false;
            }
            Check(ok_pair, c.ik_checks, c.ik_fails, "diff_1000_pieper_vs_legacy");
        }
        int weld_exact_matches = 0;
        for (int w = 0; w < 100; ++w) {
            Vec6 qc{0.2, -0.3, 0.4, 0.2, -0.6, 0.3};
            for (std::size_t j = 0; j < 6; ++j) qc[j] += std::uniform_real_distribution<double>(-0.25, 0.25)(rng);
            auto tgt = legacy.computeFK(legacy_kin::JointAngles{qc});
            const double spin = 0.053 * static_cast<double>(w - 50);  // avoids exact 15 deg tie midpoints
            tgt.orientation = Eigen::Quaterniond(tgt.rotationMatrix() * Eigen::AngleAxisd(spin, Eigen::Vector3d::UnitZ()));
            const Mat4 tgt_T = EigenToMat4(tgt.toTransform());
            const auto wl = legacy.computeWeldingIK(tgt, legacy_kin::JointAngles{qc});
            core_kin::WeldingPieperIkResult wc{};
            const auto wst = core_kin::SolveWeldingPieperIk6(ma2010_exact, tgt_T, zero3, zero3, qc, wc, 0.1);
            core_kin::FkTransform fk_wc{};
            const bool ok_fk = (wst == core_kin::PieperIkStatus::OK) && wc.valid &&
                               core_kin::ComputeForwardKinematics(ma2010_exact, wc.solution.q, zero3, zero3, fk_wc);
            const double z_dot = ok_fk ? (fk_wc[2] * tgt_T[2] + fk_wc[6] * tgt_T[6] + fk_wc[10] * tgt_T[10]) : -1.0;
            bool cost_and_sol_ok = wl.valid && ok_fk && (wc.total_cost <= wl.jointLimitCost + 1e-9);
            bool leg_no_wrap = (std::abs(wl.joints.q[4]) > 1e-3);
            for (std::size_t j = 0; j < 6; ++j)
                if (std::abs(wl.joints.q[j] - qc[j]) >= PI_VAL - 1e-3) leg_no_wrap = false;
            if (leg_no_wrap) {
                const bool same_psi = std::abs(std::remainder(wc.psi_rad - wl.psi, 2.0 * PI_VAL)) <= 1e-9;
                const bool same_cost = std::abs(wc.total_cost - wl.jointLimitCost) <= 1e-9;
                double max_dq = 0.0;
                for (std::size_t j = 0; j < 6; ++j) max_dq = std::max(max_dq, std::abs(wc.solution.q[j] - wl.joints.q[j]));
                if (same_psi && same_cost && max_dq <= 1e-6) ++weld_exact_matches;
                else cost_and_sol_ok = false;
            }
            Check(cost_and_sol_ok && PosErrMm(fk_wc, tgt_T) <= EPS_IK_POS && z_dot >= 1.0 - 1e-11,
                  c.ik_checks, c.ik_fails, "diff_100_welding_ik_vs_legacy");
        }
        Check(weld_exact_matches >= 90, c.ik_checks, c.ik_fails, "diff_welding_ik_exact_parity_majority");
        constexpr double R2D = 180.0 / PI_VAL;
        for (int s = 0; s < 200; ++s) {
            Vec6 qs{}, qe{}, qi{}, qs_d{}, qe_d{};
            for (std::size_t j = 0; j < 6; ++j) {
                qs[j] = std::uniform_real_distribution<double>(-0.4, 0.4)(rng);
                qe[j] = std::uniform_real_distribution<double>(-0.4, 0.4)(rng);
                qi[j] = std::uniform_real_distribution<double>(-0.5, 0.5)(rng);
                qs_d[j] = qs[j] * R2D; qe_d[j] = qe[j] * R2D;
            }
            core_kin::WristSingularityPlan p1{}, p2{};
            robot_controller::kinematics::WristSingularityHandler l1(10.0), l2(10.0);
            const bool a1 = l1.prepare(qs_d, qe_d), a2 = l2.prepareAdaptive(qs_d, qe_d);
            bool ok_w = (core_kin::PrepareWristSingularity(qs, qe, p1) == core_kin::WristSingularityStatus::OK) &&
                        (core_kin::PrepareWristSingularityAdaptive(qs, qe, p2) == core_kin::WristSingularityStatus::OK) &&
                        (p1.active == a1) && (p2.active == a2) && (p2.mid_segment == l2.isMidSegment());
            for (double u : {0.0, 0.2, 0.4, 0.5, 0.75, 1.0}) {
                Vec6 qc1 = qi, qc2 = qi, ql1_d{}, ql2_d{};
                for (std::size_t j = 0; j < 6; ++j) ql1_d[j] = ql2_d[j] = qi[j] * R2D;
                (void)core_kin::ApplyWristSingularityOverride(p1, u, qc1); l1.applyWristOverride(ql1_d, u);
                (void)core_kin::ApplyWristSingularityOverride(p2, u, qc2); l2.applyAdaptiveOverride(ql2_d, u);
                if (core_kin::ShouldApplyWristOverride(p2, u) != l2.shouldOverride(u)) ok_w = false;
                for (std::size_t j = 0; j < 6; ++j)
                    if (std::abs(qc1[j] - ql1_d[j] * D2R) > 1e-12 || std::abs(qc2[j] - ql2_d[j] * D2R) > 1e-12) ok_w = false;
            }
            Check(ok_w, c.domain_checks, c.domain_fails, "diff_200_wrist_singularity_vs_legacy");
        }

        // --- 7. B13-U1 1-1 Differential Cross-Checks (SeamFrameBuilder & TorchOrientationComputer) ---
        for (int t = 0; t < 150; ++t) {
            std::vector<Eigen::Vector3d> l_pts(4), l_nrms(4);
            std::array<Vec3, 4> c_pts{}, c_nrms{};
            for (int k = 0; k < 4; ++k) {
                const double ang = 0.25 * static_cast<double>(k) + 0.02 * static_cast<double>(t);
                c_pts[k] = {120.0 * std::cos(ang), 120.0 * std::sin(ang), 10.0 * static_cast<double>(k)};
                c_nrms[k] = {0.1 * std::sin(ang), -0.1 * std::cos(ang), 1.0};
                l_pts[k] = Eigen::Vector3d(c_pts[k][0], c_pts[k][1], c_pts[k][2]);
                l_nrms[k] = Eigen::Vector3d(c_nrms[k][0], c_nrms[k][1], c_nrms[k][2]);
            }
            const auto l_frames = robot_controller::kinematics::SeamFrameBuilder::buildFromPath(l_pts, l_nrms);
            std::array<core_kin::SeamFramePod, 4> c_frames{};
            bool ok_sf = (core_kin::BuildSeamFramesFromPath(c_pts.data(), c_nrms.data(), 4, c_frames.data(), 4) ==
                          core_kin::TorchOrientStatus::OK) && (l_frames.size() == 4u);
            const auto l_single = robot_controller::kinematics::SeamFrameBuilder::buildSingle(l_pts[0], l_pts[1], l_pts[2], l_nrms[1]);
            core_kin::SeamFramePod c_single{};
            if (core_kin::BuildSeamFrame(c_pts[0], c_pts[1], c_pts[2], c_nrms[1], c_single) != core_kin::TorchOrientStatus::OK) ok_sf = false;
            for (int r = 0; ok_sf && r < 3; ++r)
                for (int col = 0; col < 3; ++col)
                    if (std::abs(c_single.rotation[3 * r + col] - l_single.rotation(r, col)) > 1e-12) ok_sf = false;
            for (int k = 0; ok_sf && k < 4; ++k) {
                for (int r = 0; r < 3; ++r)
                    for (int col = 0; col < 3; ++col)
                        if (std::abs(c_frames[k].rotation[3 * r + col] - l_frames[k].rotation(r, col)) > 1e-12) ok_sf = false;
                robot_controller::kinematics::TorchAngleParams lp{12.0, -7.5, 18.0, 15.0, 0.0};
                const Eigen::Matrix3d l_rot = robot_controller::kinematics::SeamFrameBuilder::applyTorchAngles(l_frames[k], lp).toRotationMatrix();
                const Eigen::Vector3d l_inward_tcp = robot_controller::kinematics::SeamFrameBuilder::computeTCPPosition(l_frames[k], lp);
                core_kin::WeldTorchPosePod cp{};
                if (core_kin::ApplySeamFrameTorchAngles(c_frames[k], {12.0 * D2R, -7.5 * D2R, 18.0 * D2R, 15.0}, cp) !=
                    core_kin::TorchOrientStatus::OK) ok_sf = false;
                for (int r = 0; r < 3; ++r)
                    for (int col = 0; col < 3; ++col)
                        if (std::abs(cp.pose_matrix[4 * r + col] - l_rot(r, col)) > 1e-11) ok_sf = false;
                // Legacy computeTCPPosition added +15*torchZ (inward); ours retreats -15*torchZ (exact opposite around origin).
                const Eigen::Vector3d expected_safe_tcp = 2.0 * l_frames[k].origin - l_inward_tcp;
                if (std::hypot(cp.tcp_xyz_mm[0] - expected_safe_tcp.x(),
                               std::hypot(cp.tcp_xyz_mm[1] - expected_safe_tcp.y(), cp.tcp_xyz_mm[2] - expected_safe_tcp.z())) > 1e-11) ok_sf = false;
            }
            Check(ok_sf, c.domain_checks, c.domain_fails, "diff_150_seam_frame_and_ghariblu_torch");

            // 1-1 parity vs TorchOrientationComputer::computeTorchPose & computePathOrientationsWithOverride
            robot_controller::cad::SeamPoint lsp{};
            lsp.position = Eigen::Vector3d(400.0 + t, -80.0 + 0.5 * t, 250.0);
            lsp.normalA = Eigen::Vector3d(0.1, 0.2, 0.95).normalized();
            lsp.normalB = (t % 10 == 0) ? (-lsp.normalA) : Eigen::Vector3d(0.0, -0.85, 0.52).normalized();
            lsp.tangent = Eigen::Vector3d(1.0, 0.15, -0.05).normalized();
            const double w_rad = 0.18 - 0.002 * t, tr_rad = -0.12 + 0.0015 * t, rz_rad = 0.25, stick = 16.0;
            const auto l_pose = robot_controller::cad::TorchOrientationComputer::computeTorchPose(lsp, w_rad, tr_rad, stick, rz_rad);
            const auto l_rpy = robot_controller::cad::TorchOrientationComputer::rotationToRPY(l_pose.block<3, 3>(0, 0));
            core_kin::WeldSeamPointSpec csp{
                {lsp.position.x(), lsp.position.y(), lsp.position.z()},
                {lsp.normalA.x(), lsp.normalA.y(), lsp.normalA.z()},
                {lsp.normalB.x(), lsp.normalB.y(), lsp.normalB.z()},
                {lsp.tangent.x(), lsp.tangent.y(), lsp.tangent.z()}};
            core_kin::WeldTorchPosePod ctp{};
            bool ok_tc = (core_kin::ComputeWeldTorchPose(csp, {w_rad, tr_rad, rz_rad, stick}, ctp) == core_kin::TorchOrientStatus::OK);
            for (int r = 0; ok_tc && r < 4; ++r)
                for (int col = 0; col < 4; ++col)
                    if (std::abs(ctp.pose_matrix[4 * r + col] - l_pose(r, col)) > 1e-11) ok_tc = false;
            for (int a = 0; ok_tc && a < 3; ++a)
                if (std::abs(ctp.rpy_zyx_rad[a] - l_rpy(a)) > 1e-11) ok_tc = false;
            Check(ok_tc, c.domain_checks, c.domain_fails, "diff_150_torch_orientation_computer_1to1");
        }
        {
            std::vector<robot_controller::cad::SeamPoint> l_path(5);
            std::array<core_kin::WeldSeamPointSpec, 5> c_path{};
            for (int i = 0; i < 5; ++i) {
                l_path[i].position = Eigen::Vector3d(300.0 + 20.0 * i, 10.0 * i, 200.0);
                l_path[i].normalA = Eigen::Vector3d(0, 0, 1);
                l_path[i].normalB = Eigen::Vector3d(0, -1, 0);
                l_path[i].tangent = Eigen::Vector3d(1.0, 0.5, 0.0).normalized();
                c_path[i] = {{l_path[i].position.x(), l_path[i].position.y(), l_path[i].position.z()},
                             {0, 0, 1}, {0, -1, 0}, {l_path[i].tangent.x(), l_path[i].tangent.y(), l_path[i].tangent.z()}};
            }
            const Eigen::Vector3d s_ovr(0.0, -0.3, 0.95), e_ovr(0.1, -0.5, 0.85);
            const auto l_wps = robot_controller::cad::TorchOrientationComputer::computePathOrientationsWithOverride(
                l_path, s_ovr, e_ovr, 15.0, 0.2, 0.1, -0.1);
            std::array<core_kin::WeldTorchPosePod, 5> c_wps{};
            bool ok_ov = (core_kin::ComputeWeldTorchPathWithOverride(
                              c_path.data(), 5, {0.1, -0.1, 0.2, 15.0},
                              {s_ovr.x(), s_ovr.y(), s_ovr.z()}, {e_ovr.x(), e_ovr.y(), e_ovr.z()}, c_wps.data(), 5) ==
                          core_kin::TorchOrientStatus::OK) && (l_wps.size() == 5u);
            for (std::size_t i = 0; ok_ov && i < 5; ++i)
                for (int r = 0; r < 4; ++r)
                    for (int col = 0; col < 4; ++col)
                        if (std::abs(c_wps[i].pose_matrix[4 * r + col] - l_wps[i].poseMatrix(r, col)) > 1e-11) ok_ov = false;
            Check(ok_ov, c.domain_checks, c.domain_fails, "diff_override_slerp_path_1to1");
        }

        // --- 8. B13-U2 1-1 Differential Cross-Checks (TwistDecomposition TWA & DLS under P=[0,I3;I3,0]) ---
        for (int t = 0; t < 150; ++t) {
            Vec6 q_rad{}, q_entry{};
            for (std::size_t j = 0; j < 6; ++j) {
                std::uniform_real_distribution<double> qd(ma2010_exact.dh_table.params[j].q_min,
                                                          ma2010_exact.dh_table.params[j].q_max);
                q_rad[j] = qd(rng);
                q_entry[j] = qd(rng);
            }
            if (t % 5 == 0) q_rad[4] = (t - 75) * 0.001;  // Sweep right through wrist singularity J5 ~ 0
            core_kin::GeometricJacobian j_mm{};
            bool ok_twa = core_kin::ComputeGeometricJacobian(ma2010_exact, q_rad, zero3, zero3, j_mm);
            robot_controller::kinematics::Jacobian j_kdl;
            for (int col = 0; col < 6; ++col) {
                for (int r = 0; r < 3; ++r) {
                    j_kdl(r, col) = j_mm[static_cast<std::size_t>(6 * (r + 3) + col)];
                    j_kdl(r + 3, col) = j_mm[static_cast<std::size_t>(6 * r + col)] * 1.0e-3;
                }
            }
            const Eigen::Vector3d ax = Eigen::Vector3d(0.2 + 0.01 * t, -0.3, 0.9).normalized();
            const auto l_proj = robot_controller::kinematics::TwistDecomposition::computeTwistProjector(ax);
            core_kin::GeometricJacobian c_proj{};
            if (core_kin::ComputeTwistProjector({ax.x(), ax.y(), ax.z()}, c_proj) != core_kin::TwaStatus::OK) ok_twa = false;
            for (int r = 0; ok_twa && r < 6; ++r) {
                const int lr = (r < 3) ? (r + 3) : (r - 3);
                for (int col = 0; col < 6; ++col) {
                    const int lc = (col < 3) ? (col + 3) : (col - 3);
                    if (std::abs(c_proj[static_cast<std::size_t>(6 * r + col)] - l_proj(lr, lc)) > 1e-12) ok_twa = false;
                }
            }
            const double l_ps = robot_controller::kinematics::TwistDecomposition::computePS(j_kdl);
            double c_ps = 0.0;
            if (core_kin::ComputePsIndex(j_mm, 1.0e-3, c_ps) != core_kin::TwaStatus::OK) ok_twa = false;
            if (std::abs(c_ps - std::min(1.0e6, l_ps)) > 1e-9 * std::max(1.0, c_ps)) ok_twa = false;

            robot_controller::kinematics::TWAConfig l_cfg;
            l_cfg.psThreshold = 0.3; l_cfg.psThresholdExit = 0.2; l_cfg.velocityScaleMin = 0.25; l_cfg.dlsLambdaMax = 0.1;
            core_kin::TwaConfigPod c_cfg{};
            c_cfg.ps_enter = 0.3; c_cfg.ps_exit = 0.2; c_cfg.velocity_scale_min = 0.25; c_cfg.dls_lambda_max = 0.1;
            for (std::size_t j = 0; j < 6; ++j) {
                l_cfg.jointMinLimits[j] = c_cfg.joint_min_rad[j] = ma2010_exact.dh_table.params[j].q_min;
                l_cfg.jointMaxLimits[j] = c_cfg.joint_max_rad[j] = ma2010_exact.dh_table.params[j].q_max;
                l_cfg.jointMidPositions[j] = c_cfg.joint_mid_rad[j] = 0.5 * (c_cfg.joint_min_rad[j] + c_cfg.joint_max_rad[j]);
            }
            Eigen::Matrix<double, 6, 1> l_tw; l_tw << 0.05, -0.02, 0.08, 0.12, -0.06, 0.04;
            const std::array<double, 6> c_tw{120.0, -60.0, 40.0, 0.05, -0.02, 0.08};
            const auto l_res = robot_controller::kinematics::TwistDecomposition::computeSafeVelocity(
                j_kdl, ax, l_tw, q_rad, q_entry, l_cfg);
            core_kin::TwaResultPod c_res{};
            if (core_kin::ComputeSafeTwaVelocity(j_mm, {ax.x(), ax.y(), ax.z()}, c_tw, q_rad, q_entry, c_cfg, false, c_res) !=
                core_kin::TwaStatus::OK) ok_twa = false;
            if (c_res.singularity_active != l_res.singularityActive || c_res.critical_joint != l_res.criticalJoint ||
                std::abs(c_res.velocity_scale - l_res.velocityScale) > 1e-11) ok_twa = false;
            double max_qd_diff = 0.0, max_qd_mag = 1.0;
            if (c_ps < 1.0e5) {
                for (std::size_t j = 0; j < 6; ++j) {
                    max_qd_diff = std::max(max_qd_diff, std::abs(c_res.joint_delta_or_vel[j] - l_res.jointDisplacement[j]));
                    max_qd_mag = std::max(max_qd_mag, std::abs(l_res.jointDisplacement[j]));
                }
                if (max_qd_diff > 1e-9 * max_qd_mag) ok_twa = false;
            }
            const auto l_dls = robot_controller::kinematics::TwistDecomposition::dampedLeastSquares(j_kdl, l_tw, 0.1);
            std::array<double, 6> c_dls{};
            if (core_kin::SolveDampedLeastSquares(j_mm, c_tw, 0.1, 1.0e-3, c_dls) != core_kin::TwaStatus::OK) ok_twa = false;
            for (std::size_t j = 0; j < 6; ++j) if (std::abs(c_dls[j] - l_dls[j]) > 1e-11) ok_twa = false;
            std::ostringstream oss;
            if (!ok_twa) oss << "t=" << t << " c_ps=" << c_ps << " l_ps=" << l_ps << " max_qd_diff=" << max_qd_diff
                             << " v_sc=" << c_res.velocity_scale << "/" << l_res.velocityScale;
            Check(ok_twa, c.domain_checks, c.domain_fails, "diff_150_twist_decomposition_1to1", oss.str());
        }
        {
            core_kin::GeometricJacobian j_band{};
            for (std::size_t i = 0; i < 6; ++i) j_band[7 * i] = 1.65;  // sigma=1.65 -> PS = 1.65^(-2.5) = 0.28595 in [0.2, 0.3]
            core_kin::GeometricJacobian t_band{};
            core_kin::TwaConfigPod h_cfg{}; h_cfg.ps_enter = 0.3; h_cfg.ps_exit = 0.2; h_cfg.velocity_scale_min = 0.25; h_cfg.linear_scale = 1.0;
            core_kin::TwaResultPod r_off{}, r_on{};
            const bool ok_h = (core_kin::ComputeTwistProjector({0, 0, 1}, t_band) == core_kin::TwaStatus::OK) &&
                              (core_kin::ComputeSafeTwaVelocity(j_band, {0, 0, 1}, {4.0, 0, 0, 0, 0, 0}, {}, {}, h_cfg, false, r_off) == core_kin::TwaStatus::OK) &&
                              (core_kin::ComputeSafeTwaVelocity(j_band, {0, 0, 1}, {4.0, 0, 0, 0, 0, 0}, {}, {}, h_cfg, true, r_on) == core_kin::TwaStatus::OK) &&
                              !r_off.singularity_active && r_on.singularity_active &&
                              r_on.ps_index > 0.2 && r_on.ps_index < 0.3 && std::abs(r_on.velocity_scale - 1.0) < 1e-12;
            Check(ok_h, c.domain_checks, c.domain_fails, "diff_twa_hysteresis_velocity_clamp_no_amplification");
        }
        // B14-U2 differential parity: PositionerKinematics (URDF & Pashkevich FK, SI Jacobian, PA/1G Gravity, RTCP)
        {
            robot_controller::kinematics::PositionerConfig l_u{};
            l_u.T_world_to_posBase(0, 3) = 1500.0;
            robot_controller::kinematics::PositionerKinematics l_pos_u(l_u);
            robot_controller::kinematics::WorkpieceMounting l_mnt{};
            l_mnt.T_faceplate_to_workpiece.block<3, 3>(0, 0) =
                Eigen::AngleAxisd(0.2, Eigen::Vector3d::UnitZ()).toRotationMatrix();
            l_mnt.T_faceplate_to_workpiece(0, 3) = 45.0;
            l_pos_u.setWorkpieceMounting(l_mnt);

            core_kin::PositionerConfigPod c_u = core_kin::MakeDefaultD500PositionerConfig();
            c_u.e2.q_min_rad = -2.0 * PI_VAL; c_u.e2.q_max_rad = 2.0 * PI_VAL;
            for (int r = 0; r < 4; ++r)
                for (int col = 0; col < 4; ++col)
                    c_u.workpiece_mount[static_cast<size_t>(4 * r + col)] = l_mnt.T_faceplate_to_workpiece(r, col);

            robot_controller::kinematics::PositionerConfig l_p{};
            l_p.useUrdfChain = false; l_p.a1 = 1500.0; l_p.d1 = 80.0; l_p.alpha = PI_VAL * 0.5; l_p.a2 = 25.0; l_p.d2 = 380.0;
            robot_controller::kinematics::PositionerKinematics l_pos_p(l_p);
            core_kin::PositionerConfigPod c_p = c_u;
            c_p.mode = core_kin::PositionerChainMode::PASHKEVICH;
            c_p.base_xyz_mm = {0.0, 0.0, 0.0}; c_p.workpiece_mount = {1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1};
            c_p.pash_a1_mm = 1500.0; c_p.pash_d1_mm = 80.0; c_p.pash_alpha_rad = PI_VAL * 0.5; c_p.pash_a2_mm = 25.0; c_p.pash_d2_mm = 380.0;

            robot_controller::kinematics::GravityConstraintConfig g_cfg{};
            robot_controller::kinematics::GravityConstraintSolver l_grav(g_cfg);
            auto l_pos_ptr = std::make_shared<robot_controller::kinematics::PositionerKinematics>(l_u);
            robot_controller::kinematics::PositionerInverseKinematics l_pik(l_pos_ptr);
            core_kin::PositionerIkConfigPod ik_cfg{};
            double max_jac_fd_diff = 0.0, max_leg_pik_err_deg = 0.0;

            for (int t = 0; t < 60; ++t) {
                const double e1_deg = -100.0 + 3.3 * t, e2_deg = -170.0 + 5.6 * t;
                const auto lu_fk = l_pos_u.computeFK(e1_deg, e2_deg);
                const auto lp_fk = l_pos_p.computeFK(e1_deg, e2_deg);
                core_kin::PositionerFkResultPod cu_fk{}, cp_fk{};
                bool ok_p = (core_kin::ComputePositionerFk(c_u, e1_deg * D2R, e2_deg * D2R, cu_fk) == core_kin::PositionerStatus::OK) &&
                            (core_kin::ComputePositionerFk(c_p, e1_deg * D2R, e2_deg * D2R, cp_fk) == core_kin::PositionerStatus::OK);
                for (int r = 0; ok_p && r < 4; ++r)
                    for (int col = 0; col < 4; ++col) {
                        if (std::abs(cu_fk.world_to_workpiece[static_cast<size_t>(4 * r + col)] - lu_fk.T_world_to_workpiece(r, col)) > 1e-9 ||
                            std::abs(cp_fk.world_to_faceplate[static_cast<size_t>(4 * r + col)] - lp_fk.T_world_to_faceplate(r, col)) > 1e-9) ok_p = false;
                    }
                const auto lj_deg = l_pos_u.computeJacobian(e1_deg, e2_deg);
                core_kin::PositionerJacobian6x2 cj_rad{};
                if (core_kin::ComputePositionerJacobian(c_u, e1_deg * D2R, e2_deg * D2R, cj_rad) != core_kin::PositionerStatus::OK) ok_p = false;
                for (int r = 0; r < 6; ++r)
                    for (int col = 0; col < 2; ++col) {
                        const double diff = std::abs(cj_rad[static_cast<size_t>(2 * r + col)] - lj_deg(r, col) / D2R);
                        max_jac_fd_diff = std::max(max_jac_fd_diff, diff);
                        if (diff > 5e-3) ok_p = false;
                    }
                Eigen::Vector3d n_local = Eigen::Vector3d(std::cos(0.1 * t) * 0.6, std::sin(0.1 * t) * 0.6, 0.8).normalized();
                core_kin::PositionerConfigPod c_u_id = c_u;
                c_u_id.workpiece_mount = {1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1};
                const auto lg = l_grav.solveNearSeed(n_local, 0.0, 0.0);
                const auto lpik = l_pik.solveBest(n_local, 0.0, 0.0);
                max_leg_pik_err_deg = std::max(max_leg_pik_err_deg, lpik.residualErrorDeg);
                core_kin::PositionerIkSolutionPod cg{};
                if (core_kin::SolvePositionerGravityBest(c_u_id, {n_local.x(), n_local.y(), n_local.z()}, 0.0, 0.0, ik_cfg, cg) !=
                    core_kin::PositionerStatus::OK || cg.residual_rad > 1e-8 || !lg.isValid || lg.residualDeg > 1e-4) ok_p = false;
                Eigen::Matrix4d T_rb = Eigen::Matrix4d::Identity(), T_wp_pt = Eigen::Matrix4d::Identity();
                T_rb(0, 3) = 120.0; T_wp_pt(0, 3) = -80.0; T_wp_pt(2, 3) = 40.0;
                core_kin::FkTransform fk_rb{}, fk_wp{}, out_rb{}, out_wp{};
                for (int k = 0; k < 16; ++k) { fk_rb[k] = T_rb(k / 4, k % 4); fk_wp[k] = T_wp_pt(k / 4, k % 4); }
                const Eigen::Matrix4d exp_rb = T_rb.inverse() * lu_fk.T_world_to_workpiece * T_wp_pt;
                if (core_kin::TransformWorkpiecePoseToRobotBase(c_u, fk_rb, fk_wp, e1_deg * D2R, e2_deg * D2R, out_rb) != core_kin::PositionerStatus::OK ||
                    core_kin::TransformRobotBasePoseToWorkpiece(c_u, fk_rb, out_rb, e1_deg * D2R, e2_deg * D2R, out_wp) != core_kin::PositionerStatus::OK) ok_p = false;
                for (int k = 0; ok_p && k < 16; ++k)
                    if (std::abs(out_rb[k] - exp_rb(k / 4, k % 4)) > 1e-9 || std::abs(out_wp[k] - fk_wp[k]) > 1e-9) ok_p = false;
                Check(ok_p, c.domain_checks, c.domain_fails, "diff_60_positioner_fk_jac_gravity_rtcp");
            }
            Observe(c, "legacy_positioner_jac_deg_fd_and_pik_urdf_defect",
                    "max_jac_si_vs_legacy_fd=" + std::to_string(max_jac_fd_diff) +
                    " legacy_pik_urdf_err_deg=" + std::to_string(max_leg_pik_err_deg));
        }
    }

    std::cout << std::scientific << std::setprecision(3)
              << "SUMMARY oracle=" << c.oracle_checks << " (fail=" << c.oracle_fails << ")"
              << " fk=" << c.fk_checks << " (fail=" << c.fk_fails << ") jac=" << c.jac_checks << " (fail=" << c.jac_fails << ")"
              << " ik=" << c.ik_checks << " (fail=" << c.ik_fails << ") domain=" << c.domain_checks << " (fail=" << c.domain_fails << ")"
              << " obs=" << c.observations << "\n"
              << "MAX_ERR fk_core_pos_mm=" << max_fk_core_pos << " fk_leg_pos_mm=" << max_fk_leg_pos
              << " fk_rot=" << max_fk_rot << " jac_core=" << max_jac_core << " jac_leg=" << max_jac_leg
              << " jac_cross=" << max_jac_cross << " ik_pos_mm=" << max_ik_pos_err << " ik_ori_rad=" << max_ik_ori_err
              << " max_branches=" << max_branches << "\n";
    return (c.oracle_fails + c.fk_fails + c.jac_fails + c.ik_fails + c.domain_fails) == 0 ? 0 : 1;
}

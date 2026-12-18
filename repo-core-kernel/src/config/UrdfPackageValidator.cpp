#include "config/UrdfPackageValidator.hpp"
#include <cmath>
#include <type_traits>
#include <utility>

namespace robotcore::config::detail {
namespace {
bool UnquotedNumber(const YAML::Node& f, double& out) {
    if (!f || f.IsNull() || !f.IsScalar() || f.Tag() == "!" || f.Tag() == "tag:yaml.org,2002:str") return false;
    try { out = f.as<double>(); }
    catch (const YAML::BadConversion&) { return false; }
    return std::isfinite(out);
}

bool ParseVec3(const YAML::Node& node, const char* key, std::array<double, 3>& out, bool deg_to_rad) {
    const YAML::Node f = node[key];
    if (!f || !f.IsSequence() || f.size() != 3u) return false;
    for (std::size_t i = 0; i < 3u; ++i) {
        double v = 0.0;
        if (!UnquotedNumber(f[i], v)) return false;
        out[i] = deg_to_rad ? kinematics::DegToRad(v) : v;
        if (!std::isfinite(out[i])) return false;
    }
    return true;
}

LoadStatus Fail(LoadError e, const char* m) noexcept { return {false, e, m}; }
bool Map(const YAML::Node& n) noexcept { return n && n.IsMap(); }
bool Text(const YAML::Node& n, const char* k, std::string& out) {
    const YAML::Node f = n[k];
    if (!f || !f.IsScalar()) return false;
    out = f.as<std::string>(); return !out.empty();
}
bool ParseGeom(const YAML::Node& jn, kinematics::UrdfJoint11Pod& uj) {
    const YAML::Node g = Map(jn["urdf"]) ? jn["urdf"] : jn;
    if (!g["axis"] || !ParseVec3(g, "axis", uj.axis, false)) return false;
    if (g["origin_xyz_mm"] && !ParseVec3(g, "origin_xyz_mm", uj.origin_xyz_mm, false)) return false;
    if (g["origin_rpy_deg"] && !ParseVec3(g, "origin_rpy_deg", uj.origin_rpy_rad, true)) return false;
    if (g["sign"] && (!UnquotedNumber(g["sign"], uj.sign) || (uj.sign != 1.0 && uj.sign != -1.0))) return false;
    const double an = std::hypot(uj.axis[0], std::hypot(uj.axis[1], uj.axis[2]));
    return std::isfinite(an) && std::abs(an - 1.0) <= 1.0e-6;
}
bool ParseLim(const YAML::Node& lim, bool rev, double& qmin, double& qmax, double& vmax, double& amax, bool& hj, double& jmax) {
    if (!Map(lim)) return false;
    const double s = rev ? kinematics::DegToRad(1.0) : 1.0e-3;
    if (rev && (lim["q_min_mm"] || lim["q_max_mm"] || lim["max_velocity_mm_s"] || lim["max_acceleration_mm_s2"] || lim["max_jerk_mm_s3"])) return false;
    if (!rev && (lim["q_min_deg"] || lim["q_max_deg"] || lim["max_velocity_deg_s"] || lim["max_acceleration_deg_s2"] || lim["max_jerk_deg_s3"])) return false;
    const char* k0 = rev ? "q_min_deg" : "q_min_mm", *k1 = rev ? "q_max_deg" : "q_max_mm";
    const char* kv = rev ? "max_velocity_deg_s" : "max_velocity_mm_s", *ka = rev ? "max_acceleration_deg_s2" : "max_acceleration_mm_s2";
    const char* kj = rev ? "max_jerk_deg_s3" : "max_jerk_mm_s3";
    if (!UnquotedNumber(lim[k0], qmin) || !UnquotedNumber(lim[k1], qmax) || !UnquotedNumber(lim[kv], vmax) || !UnquotedNumber(lim[ka], amax)) return false;
    qmin *= s; qmax *= s; vmax *= s; amax *= s;
    if (!std::isfinite(qmin) || !std::isfinite(qmax) || !std::isfinite(vmax) || !std::isfinite(amax) || !(qmin < qmax) || !(vmax > 0.0) || !(amax > 0.0)) return false;
    hj = false; jmax = 0.0;
    if (lim[kj]) { if (!UnquotedNumber(lim[kj], jmax) || !(jmax > 0.0) || !std::isfinite(jmax *= s) || !(jmax > 0.0)) return false; hj = true; }
    return true;
}
}  // namespace

bool IsValidUtf8PathNoNul(const std::string& s) noexcept {
    if (s.empty()) return false;
    for (std::size_t i = 0, n = s.size(); i < n;) {
        const auto b0 = static_cast<unsigned char>(s[i]);
        if (b0 == 0x00u) return false;
        if (b0 <= 0x7Fu) { ++i; continue; }
        if (b0 >= 0xC2u && b0 <= 0xDFu) {
            if (i + 1u >= n || (static_cast<unsigned char>(s[i + 1u]) & 0xC0u) != 0x80u) return false;
            i += 2u;
        } else if (b0 >= 0xE0u && b0 <= 0xEFu) {
            if (i + 2u >= n) return false;
            const auto b1 = static_cast<unsigned char>(s[i + 1u]), b2 = static_cast<unsigned char>(s[i + 2u]);
            if ((b1 & 0xC0u) != 0x80u || (b2 & 0xC0u) != 0x80u || (b0 == 0xE0u && b1 < 0xA0u) || (b0 == 0xEDu && b1 >= 0xA0u)) return false;
            i += 3u;
        } else if (b0 >= 0xF0u && b0 <= 0xF4u) {
            if (i + 3u >= n) return false;
            const auto b1 = static_cast<unsigned char>(s[i + 1u]), b2 = static_cast<unsigned char>(s[i + 2u]), b3 = static_cast<unsigned char>(s[i + 3u]);
            if ((b1 & 0xC0u) != 0x80u || (b2 & 0xC0u) != 0x80u || (b3 & 0xC0u) != 0x80u || (b0 == 0xF0u && b1 < 0x90u) || (b0 == 0xF4u && b1 >= 0x90u)) return false;
            i += 4u;
        } else return false;
    }
    return true;
}

LoadStatus ValidateOptionalUrdfBlock(const YAML::Node& kinematics_node, RobotPackage& candidate) {
    const YAML::Node top_urdf = kinematics_node["urdf"];
    const YAML::Node joints = kinematics_node["joints"];
    std::size_t joint_urdf_count = 0;
    for (std::size_t i = 0; i < joints.size(); ++i) {
        if (joints[i]["urdf"]) ++joint_urdf_count;
    }
    if (!top_urdf && joint_urdf_count == 0u) {
        candidate.urdf = {};
        return {true, LoadError::NONE, ""};
    }
    if (joint_urdf_count != static_cast<std::size_t>(kinematics::MAX_ROBOT_JOINTS)) {
        return {false, LoadError::MISSING_FIELD, "urdf joint origins/axes must be specified for all six joints"};
    }
    kinematics::UrdfChain6Pod chain{};
    chain.configured = true;
    kinematics::UrdfDhParityConfigPod parity_cfg{};
    if (top_urdf) {
        if (!top_urdf.IsMap()) return {false, LoadError::INVALID_VALUE, "kinematics.urdf must be a map"};
        if (top_urdf["flange_xyz_mm"] && !ParseVec3(top_urdf, "flange_xyz_mm", chain.flange_xyz_mm, false)) {
            return {false, LoadError::INVALID_VALUE, "invalid urdf.flange_xyz_mm"};
        }
        if (top_urdf["flange_rpy_deg"] && !ParseVec3(top_urdf, "flange_rpy_deg", chain.flange_rpy_rad, true)) {
            return {false, LoadError::INVALID_VALUE, "invalid urdf.flange_rpy_deg"};
        }
        if (top_urdf["pos_tol_mm"]) {
            if (!UnquotedNumber(top_urdf["pos_tol_mm"], parity_cfg.pos_tol_mm) ||
                !(parity_cfg.pos_tol_mm > 0.0 && parity_cfg.pos_tol_mm <= 1.0)) {
                return {false, LoadError::INVALID_VALUE, "invalid urdf.pos_tol_mm"};
            }
        }
        if (top_urdf["ori_tol_rad"]) {
            if (!UnquotedNumber(top_urdf["ori_tol_rad"], parity_cfg.ori_tol_rad) ||
                !(parity_cfg.ori_tol_rad > 0.0 && parity_cfg.ori_tol_rad <= 1.0e-2)) {
                return {false, LoadError::INVALID_VALUE, "invalid urdf.ori_tol_rad"};
            }
        }
    }
    for (std::size_t i = 0; i < static_cast<std::size_t>(kinematics::MAX_ROBOT_JOINTS); ++i) {
        const YAML::Node u = joints[i]["urdf"];
        if (!u || !u.IsMap()) return {false, LoadError::INVALID_VALUE, "joint.urdf must be a map"};
        auto& uj = chain.joints[i];
        if (!ParseVec3(u, "origin_xyz_mm", uj.origin_xyz_mm, false) ||
            !ParseVec3(u, "origin_rpy_deg", uj.origin_rpy_rad, true) ||
            !ParseVec3(u, "axis", uj.axis, false)) {
            return {false, LoadError::INVALID_VALUE, "invalid or missing joint.urdf vector"};
        }
        const double an = std::hypot(uj.axis[0], std::hypot(uj.axis[1], uj.axis[2]));
        if (!std::isfinite(an) || std::abs(an - 1.0) > 1.0e-6) {
            return {false, LoadError::INVALID_VALUE, "joint.urdf.axis must be unit length"};
        }
        uj.q_min_rad = candidate.kinematics.dh_table.params[i].q_min;
        uj.q_max_rad = candidate.kinematics.dh_table.params[i].q_max;
        uj.is_revolute = true;
        for (std::size_t k = 0; k < 3u; ++k) {
            candidate.kinematics.joints[i].origin_xyz[k] = uj.origin_xyz_mm[k];
            candidate.kinematics.joints[i].origin_rpy[k] = uj.origin_rpy_rad[k];
            candidate.kinematics.joints[i].axis[k] = uj.axis[k];
        }
    }
    kinematics::UrdfDhParityReportPod report{};
    if (!kinematics::VerifyDhAgainstUrdf6(candidate.kinematics, chain, candidate.safety.tcp_xyz_mm,
                                          candidate.safety.tcp_rpy_rad, report, parity_cfg)) {
        return {false, LoadError::INVALID_VALUE, "DH kinematics mismatch against URDF reference"};
    }
    candidate.urdf = chain;
    return {true, LoadError::NONE, ""};
}

void PopulateStandardDhNdofChain(RobotPackage& c) noexcept {
    kinematics::UrdfChain11Pod ch{};
    if (!kinematics::BuildUrdfChain11FromStandardDh6(c.kinematics, ch)) return;
    ch.ext_dof = static_cast<uint8_t>(c.external_axes.size());
    if (ch.ext_dof > 0u) ch.family = kinematics::KinematicFamily::EXT_TRACK_AND_POSITIONER;
    ch.positioner_configured = c.positioner_frame.configured ? 1u : 0u;
    ch.positioner_base_xyz_mm = c.positioner_frame.base_xyz_mm; ch.positioner_base_rpy_rad = c.positioner_frame.base_rpy_rad;
    ch.positioner_faceplate_xyz_mm = c.positioner_frame.faceplate_xyz_mm; ch.positioner_faceplate_rpy_rad = c.positioner_frame.faceplate_rpy_rad;
    for (std::size_t k = 0; k < c.external_axes.size(); ++k) {
        const auto& ea = c.external_axes[k];
        ch.joints[6u + k] = {ea.origin_xyz_mm, ea.origin_rpy_rad, ea.axis, 1.0, ea.q_min_rad, ea.q_max_rad,
                             (ea.kind == ExternalAxisKind::PRISMATIC) ? kinematics::JointKind::PRISMATIC : kinematics::JointKind::REVOLUTE, {}};
    }
    if (kinematics::IsValidUrdfChain11(ch)) c.ndof_urdf = ch;
}

LoadStatus ParseUrdfNdofPackage(const YAML::Node& root, const std::string& name, const YAML::Node& kn, RobotPackage& package) {
    RobotPackage cand; cand.kinematics.name = name; cand.kinematics.dh_table.num_joints = 0; cand.safety.dh[0].sign = 0.0;
    cand.kinematics.ik_solver = kinematics::IKSolverType::NUMERICAL; cand.kinematics.wrist_type = kinematics::WristType::NON_SPHERICAL;
    if (kn["ik_solver"]) {
        std::string sv; if (!Text(kn, "ik_solver", sv) || (sv != "auto" && sv != "numerical")) return Fail(LoadError::UNSUPPORTED, "unsupported ik_solver");
        cand.kinematics.ik_solver = (sv == "auto") ? kinematics::IKSolverType::AUTO : kinematics::IKSolverType::NUMERICAL;
    }
    if (!ParseVec3(kn, "tcp_xyz_mm", cand.safety.tcp_xyz_mm, false) || !ParseVec3(kn, "tcp_rpy_deg", cand.safety.tcp_rpy_rad, true))
        return Fail(LoadError::MISSING_FIELD, "TCP vectors are required");
    for (std::size_t i = 0; i < 3u; ++i) cand.kinematics.tcp_offset[i] = cand.safety.tcp_xyz_mm[i];
    auto& ch = cand.ndof_urdf; ch.configured = 1u;
    if (kn["urdf"]) {
        if (!Map(kn["urdf"])) return Fail(LoadError::INVALID_VALUE, "kinematics.urdf must be a map");
        if (kn["urdf"]["flange_xyz_mm"] && !ParseVec3(kn["urdf"], "flange_xyz_mm", ch.flange_xyz_mm, false)) return Fail(LoadError::INVALID_VALUE, "invalid flange_xyz_mm");
        if (kn["urdf"]["flange_rpy_deg"] && !ParseVec3(kn["urdf"], "flange_rpy_deg", ch.flange_rpy_rad, true)) return Fail(LoadError::INVALID_VALUE, "invalid flange_rpy_deg");
    }
    const YAML::Node joints = kn["joints"];
    if (!joints || !joints.IsSequence() || joints.size() == 0u) return Fail(LoadError::INVALID_VALUE, "joints must be a non-empty sequence");
    const std::size_t arm_n = joints.size();
    if (arm_n < 3u || arm_n > 7u) return Fail(LoadError::UNSUPPORTED, "urdf_ndof arm joint count must be in [3, 7]");
    ch.arm_dof = static_cast<uint8_t>(arm_n); cand.kinematics.num_joints = static_cast<int>(arm_n);
    std::array<double, safety::MAX_JOINTS> home_q{}; std::size_t jerk_cnt = 0; bool any_pris = false;
    for (std::size_t i = 0; i < arm_n; ++i) {
        const YAML::Node j = joints[i]; if (!Map(j)) return Fail(LoadError::INVALID_VALUE, "joint must be a map");
        std::string jname, jtype; bool rev = true;
        if (!Text(j, "name", jname)) return Fail(LoadError::MISSING_FIELD, "joint name is required");
        for (const auto& prev : cand.kinematics.joints) if (prev.name == jname) return Fail(LoadError::INVALID_VALUE, "duplicate joint name");
        if (j["type"]) {
            if (!Text(j, "type", jtype)) return Fail(LoadError::INVALID_VALUE, "invalid joint type");
            if (jtype == "revolute") rev = true; else if (jtype == "prismatic") rev = false; else return Fail(LoadError::UNSUPPORTED, "unsupported joint type");
        } else if (j["revolute"] && j["revolute"].IsScalar()) {
            try { rev = j["revolute"].as<bool>(); } catch (const YAML::BadConversion&) { return Fail(LoadError::INVALID_VALUE, "invalid revolute flag"); }
        } else return Fail(LoadError::MISSING_FIELD, "joint type or revolute flag is required");
        any_pris = any_pris || !rev;
        auto& uj = ch.joints[i]; uj.kind = rev ? kinematics::JointKind::REVOLUTE : kinematics::JointKind::PRISMATIC;
        bool hj = false; double jmax = 0, qmin = 0, qmax = 0, vmax = 0, amax = 0;
        if (!ParseGeom(j, uj) || !ParseLim(j["limits"], rev, qmin, qmax, vmax, amax, hj, jmax)) return Fail(LoadError::INVALID_VALUE, "invalid joint geometry/limits");
        uj.q_min = qmin; uj.q_max = qmax;
        if (hj) { if (i < 6u) cand.motion.max_jerk_rad_s3[i] = jmax; cand.motion.all_max_jerk_rad_s3[i] = jmax; ++jerk_cnt; }
        home_q[i] = (qmin <= 0.0 && 0.0 <= qmax) ? 0.0 : 0.5 * (qmin + qmax);
        if (j[rev ? "home_mm" : "home_deg"]) return Fail(LoadError::INVALID_VALUE, "mismatched joint home unit");
        if (const char* hk = rev ? "home_deg" : "home_mm"; j[hk]) {
            double hv = 0.0; if (!UnquotedNumber(j[hk], hv)) return Fail(LoadError::INVALID_VALUE, "invalid joint home");
            home_q[i] = hv * (rev ? kinematics::DegToRad(1.0) : 1.0e-3);
        }
        kinematics::JointConfig jc{}; jc.name = jname; jc.is_revolute = rev; jc.min_limit = qmin; jc.max_limit = qmax; jc.max_velocity = vmax; jc.max_acceleration = amax;
        for (int k = 0; k < 3; ++k) { jc.origin_xyz[k] = uj.origin_xyz_mm[static_cast<std::size_t>(k)]; jc.origin_rpy[k] = uj.origin_rpy_rad[static_cast<std::size_t>(k)]; jc.axis[k] = uj.axis[static_cast<std::size_t>(k)]; }
        cand.kinematics.joints.push_back(jc);
        cand.safety.q_min[i] = qmin; cand.safety.q_max[i] = qmax; cand.safety.qd_max[i] = vmax; cand.safety.qdd_max[i] = amax;
    }
    if (kn["home_position"]) {
        const YAML::Node hp = kn["home_position"]; if (!hp.IsSequence() || hp.size() != arm_n) return Fail(LoadError::INVALID_VALUE, "invalid home_position");
        for (std::size_t i = 0; i < arm_n; ++i) {
            double v = 0.0; if (!UnquotedNumber(hp[i], v)) return Fail(LoadError::INVALID_VALUE, "invalid home_position scalar");
            home_q[i] = v * ((ch.joints[i].kind == kinematics::JointKind::REVOLUTE) ? kinematics::DegToRad(1.0) : 1.0e-3);
        }
    }
    cand.kinematics.home_position.assign(home_q.begin(), home_q.begin() + static_cast<std::ptrdiff_t>(arm_n));
    for (std::size_t i = 0; i < arm_n; ++i) if (!std::isfinite(home_q[i]) || !(home_q[i] >= ch.joints[i].q_min && home_q[i] <= ch.joints[i].q_max))
        return Fail(LoadError::INVALID_VALUE, "home_position outside joint limits");
    if (const YAML::Node ext = root["external_axes"]) {
        if (!Map(ext)) return Fail(LoadError::INVALID_VALUE, "external_axes must be a map");
        for (const auto& f : {std::pair{"base_xyz_mm", &cand.positioner_frame.base_xyz_mm}, std::pair{"faceplate_xyz_mm", &cand.positioner_frame.faceplate_xyz_mm}})
            if (ext[f.first] && (!ParseVec3(ext, f.first, *f.second, false) || !(cand.positioner_frame.configured = true))) return Fail(LoadError::INVALID_VALUE, "invalid external frame");
        for (const auto& f : {std::pair{"base_rpy_deg", &cand.positioner_frame.base_rpy_rad}, std::pair{"faceplate_rpy_deg", &cand.positioner_frame.faceplate_rpy_rad}})
            if (ext[f.first] && (!ParseVec3(ext, f.first, *f.second, true) || !(cand.positioner_frame.configured = true))) return Fail(LoadError::INVALID_VALUE, "invalid external frame");
        const YAML::Node ej_seq = ext["joints"];
        if (!ej_seq || !ej_seq.IsSequence() || ej_seq.size() == 0u || ej_seq.size() > static_cast<std::size_t>(safety::MAX_EXTERNAL_AXES)) return Fail(LoadError::INVALID_VALUE, "invalid external axis count");
        if (arm_n + ej_seq.size() > static_cast<std::size_t>(safety::MAX_JOINTS)) return Fail(LoadError::UNSUPPORTED, "total joints exceed ABI v1 max 11");
        bool seen_pos = false;
        for (std::size_t k = 0; k < ej_seq.size(); ++k) {
            const YAML::Node ej = ej_seq[k]; if (!Map(ej)) return Fail(LoadError::INVALID_VALUE, "external joint must be a map");
            std::string ename, etype, erole;
            if (!Text(ej, "name", ename) || !Text(ej, "type", etype)) return Fail(LoadError::MISSING_FIELD, "external joint name/type required");
            for (const auto& aj : cand.kinematics.joints) if (aj.name == ename) return Fail(LoadError::INVALID_VALUE, "duplicate joint name");
            for (const auto& pe : cand.external_axes) if (pe.name == ename) return Fail(LoadError::INVALID_VALUE, "duplicate external joint name");
            if (etype != "rotary" && etype != "prismatic") return Fail(LoadError::UNSUPPORTED, "unsupported external axis type");
            const bool rev = (etype == "rotary"), is_trk = ej["role"] ? (Text(ej, "role", erole) && erole == "track") : !rev;
            if ((ej["role"] && erole != "track" && erole != "positioner") || (is_trk && seen_pos)) return Fail(LoadError::INVALID_VALUE, "invalid external role/order");
            if (is_trk) ++ch.ext_track_count; else seen_pos = true;
            const std::size_t slot = arm_n + k; auto& uj = ch.joints[slot]; uj.kind = rev ? kinematics::JointKind::REVOLUTE : kinematics::JointKind::PRISMATIC;
            bool hj = false; double jmax = 0, qmin = 0, qmax = 0, vmax = 0, amax = 0;
            if (!ParseGeom(ej, uj) || !ParseLim(ej["limits"], rev, qmin, qmax, vmax, amax, hj, jmax)) return Fail(LoadError::INVALID_VALUE, "invalid external joint");
            uj.q_min = qmin; uj.q_max = qmax; if (hj) { cand.motion.all_max_jerk_rad_s3[slot] = jmax; ++jerk_cnt; }
            double hv = (qmin <= 0.0 && 0.0 <= qmax) ? 0.0 : 0.5 * (qmin + qmax);
            if (ej[rev ? "home_mm" : "home_deg"]) return Fail(LoadError::INVALID_VALUE, "mismatched external home unit");
            if (const char* hk = rev ? "home_deg" : "home_mm"; ej[hk]) {
                if (!UnquotedNumber(ej[hk], hv)) return Fail(LoadError::INVALID_VALUE, "invalid external home");
                hv *= (rev ? kinematics::DegToRad(1.0) : 1.0e-3);
            }
            if (!std::isfinite(hv) || !(hv >= qmin && hv <= qmax)) return Fail(LoadError::INVALID_VALUE, "external home outside limits");
            home_q[slot] = hv;
            cand.external_axes.push_back({ename, rev ? ExternalAxisKind::ROTARY : ExternalAxisKind::PRISMATIC, uj.origin_xyz_mm, uj.origin_rpy_rad, uj.axis, qmin, qmax, vmax, amax, hv});
            cand.safety.q_min[slot] = qmin; cand.safety.q_max[slot] = qmax; cand.safety.qd_max[slot] = vmax; cand.safety.qdd_max[slot] = amax;
        }
        ch.ext_dof = static_cast<uint8_t>(cand.external_axes.size());
        if (ch.ext_track_count > 3u) return Fail(LoadError::INVALID_VALUE, "ext_track_count exceeds 3");
        ch.positioner_configured = cand.positioner_frame.configured ? 1u : 0u;
        ch.positioner_base_xyz_mm = cand.positioner_frame.base_xyz_mm; ch.positioner_base_rpy_rad = cand.positioner_frame.base_rpy_rad;
        ch.positioner_faceplate_xyz_mm = cand.positioner_frame.faceplate_xyz_mm; ch.positioner_faceplate_rpy_rad = cand.positioner_frame.faceplate_rpy_rad;
    }
    ch.family = (ch.ext_dof > 0u) ? kinematics::KinematicFamily::EXT_TRACK_AND_POSITIONER : ((arm_n == 7u) ? kinematics::KinematicFamily::COBOT_7R
              : ((arm_n == 4u && any_pris) ? kinematics::KinematicFamily::SCARA_4DOF : ((arm_n <= 5u && any_pris) ? kinematics::KinematicFamily::GANTRY_CARTESIAN_3_TO_5 : kinematics::KinematicFamily::SERIAL_6R)));
    if (kn["family"]) {
        std::string fm; if (!Text(kn, "family", fm)) return Fail(LoadError::INVALID_VALUE, "invalid family");
        if (fm == "serial_6r") ch.family = kinematics::KinematicFamily::SERIAL_6R;
        else if (fm == "cobot_7r") ch.family = kinematics::KinematicFamily::COBOT_7R;
        else if (fm == "scara_4dof") ch.family = kinematics::KinematicFamily::SCARA_4DOF;
        else if (fm == "gantry_cartesian") ch.family = kinematics::KinematicFamily::GANTRY_CARTESIAN_3_TO_5;
        else if (fm == "ext_track_and_positioner") ch.family = kinematics::KinematicFamily::EXT_TRACK_AND_POSITIONER;
        else return Fail(LoadError::UNSUPPORTED, "unsupported kinematic family");
    }
    ch.task_mask = (arm_n == 3u) ? kinematics::TaskSpaceMask::XYZ_3DOF : ((arm_n == 4u) ? kinematics::TaskSpaceMask::XYZ_YAW_4DOF
                 : ((arm_n == 5u) ? kinematics::TaskSpaceMask::XYZ_TOOL_AXIS_5DOF : kinematics::TaskSpaceMask::SE3_6DOF));
    if (kn["task_space_mask"]) {
        std::string tm; if (!Text(kn, "task_space_mask", tm)) return Fail(LoadError::INVALID_VALUE, "invalid task_space_mask");
        if (tm == "xyz_3dof") ch.task_mask = kinematics::TaskSpaceMask::XYZ_3DOF;
        else if (tm == "xyz_yaw_4dof") ch.task_mask = kinematics::TaskSpaceMask::XYZ_YAW_4DOF;
        else if (tm == "xyz_tool_axis_5dof") ch.task_mask = kinematics::TaskSpaceMask::XYZ_TOOL_AXIS_5DOF;
        else if (tm == "se3_6dof") ch.task_mask = kinematics::TaskSpaceMask::SE3_6DOF;
        else return Fail(LoadError::INVALID_VALUE, "unsupported task_space_mask");
    }
    const std::size_t tot = arm_n + cand.external_axes.size();
    if (jerk_cnt == tot) cand.motion.has_jerk_limits = true;
    else if (jerk_cnt != 0u) return Fail(LoadError::MISSING_FIELD, "jerk limits must be all-or-none");
    if (const auto ss = ParseSafetyProfile(root["safety"], cand.safety); !ss.ok) return ss;
    cand.safety.num_external_axes = static_cast<int>(cand.external_axes.size());
    cand.safety.num_joints = static_cast<int>(tot); cand.safety.kinematics_configured = true;
    kinematics::FkTransform wp_tcp{}, w_tcp{}; kinematics::NdofJacobian6x11 jr{};
    if (!kinematics::IsValidUrdfChain11(ch) || kinematics::ComputeNdofWorkcellRelativeFkAndJacobian(ch, home_q, cand.safety.tcp_xyz_mm, cand.safety.tcp_rpy_rad, wp_tcp, jr, &w_tcp) != kinematics::NdofStatus::OK ||
        !(w_tcp[3] >= cand.safety.workspace_x_min && w_tcp[3] <= cand.safety.workspace_x_max && w_tcp[7] >= cand.safety.workspace_y_min && w_tcp[7] <= cand.safety.workspace_y_max && w_tcp[11] >= cand.safety.workspace_z_min && w_tcp[11] <= cand.safety.workspace_z_max))
        return Fail(LoadError::INVALID_VALUE, "invalid urdf_ndof chain or home TCP outside workspace");
    package = std::move(cand);
    return {true, LoadError::NONE, ""};
}
}  // namespace robotcore::config::detail

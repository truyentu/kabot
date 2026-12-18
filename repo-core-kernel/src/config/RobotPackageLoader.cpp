#include "robotcore/config/RobotPackageLoader.hpp"
#include "config/UrdfPackageValidator.hpp"
#include "robotcore/kinematics/AnalyticalPieperIK.hpp"
#include "robotcore/kinematics/ForwardKinematics.hpp"
#include <yaml-cpp/yaml.h>
#include <array>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <type_traits>
#include <utility>

namespace robotcore::config {
namespace {
using kinematics::DHParam;
using kinematics::DegToRad;

LoadStatus Fail(LoadError error, const char* message) noexcept {
    return {false, error, message};
}

LoadStatus Success() noexcept { return {true, LoadError::NONE, ""}; }

bool Map(const YAML::Node& node) noexcept { return node && node.IsMap(); }

bool Text(const YAML::Node& node, const char* key, std::string& value) {
    const YAML::Node field = node[key];
    if (!field || !field.IsScalar()) return false;
    value = field.as<std::string>();
    return !value.empty();
}

bool Number(const YAML::Node& node, const char* key, double& value) {
    const YAML::Node field = node[key];
    if (!field || !field.IsScalar()) return false;
    try { value = field.as<double>(); }
    catch (const YAML::BadConversion&) { return false; }
    return std::isfinite(value);
}

bool UnquotedFiniteScalar(const YAML::Node& field, double& value) {
    if (!field || field.IsNull() || !field.IsScalar() ||
        field.Tag() == "!" || field.Tag() == "tag:yaml.org,2002:str") {
        return false;
    }
    try { value = field.as<double>(); }
    catch (const YAML::BadConversion&) { return false; }
    return std::isfinite(value);
}

bool Flag(const YAML::Node& node, const char* key, bool& value) {
    const YAML::Node field = node[key];
    if (!field || !field.IsScalar()) return false;
    try { value = field.as<bool>(); }
    catch (const YAML::BadConversion&) { return false; }
    return true;
}

template <size_t N>
bool ParseVector(const YAML::Node& node, const char* key, double* values, bool degrees, bool rejectQuoted) {
    const YAML::Node field = node[key];
    if (!field || !field.IsSequence() || field.size() != N) return false;
    for (size_t i = 0; i < N; ++i) {
        if (!field[i].IsScalar()) return false;
        if (rejectQuoted && (field[i].Tag() == "!" || field[i].Tag() == "tag:yaml.org,2002:str")) return false;
        try { values[i] = field[i].as<double>(); }
        catch (const YAML::BadConversion&) { return false; }
        if (!std::isfinite(values[i])) return false;
        if (degrees) values[i] = DegToRad(values[i]);
    }
    return true;
}

bool Vector3(const YAML::Node& node, const char* key, double (&values)[3], bool degrees) {
    return ParseVector<3>(node, key, values, degrees, false);
}

LoadStatus ValidateHomeAndWorkspace(const YAML::Node& kinematicsNode, RobotPackage& candidate) {
    std::array<double, kinematics::MAX_ROBOT_JOINTS> homeRad{};
    if (kinematicsNode["home_position_deg"]) {
        if (!ParseVector<kinematics::MAX_ROBOT_JOINTS>(
                kinematicsNode, "home_position_deg", homeRad.data(), true, true)) {
            return Fail(LoadError::INVALID_VALUE, "invalid home_position_deg");
        }
    }
    for (size_t i = 0; i < homeRad.size(); ++i) {
        const double q = homeRad[i];
        const double qMin = candidate.kinematics.dh_table.params[i].q_min;
        const double qMax = candidate.kinematics.dh_table.params[i].q_max;
        if (!std::isfinite(q) || !(q >= qMin && q <= qMax)) {
            return Fail(LoadError::INVALID_VALUE, "home_position outside joint limits");
        }
    }
    candidate.kinematics.home_position.assign(homeRad.begin(), homeRad.end());
    kinematics::FkTransform homeTcp{};
    if (!kinematics::ComputeForwardKinematics(
            candidate.kinematics, homeRad,
            candidate.safety.tcp_xyz_mm, candidate.safety.tcp_rpy_rad, homeTcp)) {
        return Fail(LoadError::INVALID_VALUE, "home_position forward kinematics failed");
    }
    const double x = homeTcp[3], y = homeTcp[7], z = homeTcp[11];
    const auto& s = candidate.safety;
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) ||
        !(x >= s.workspace_x_min && x <= s.workspace_x_max) ||
        !(y >= s.workspace_y_min && y <= s.workspace_y_max) ||
        !(z >= s.workspace_z_min && z <= s.workspace_z_max)) {
        return Fail(LoadError::INVALID_VALUE, "home_position TCP outside workspace");
    }
    return Success();
}

bool ParseSolver(const std::string& value, kinematics::IKSolverType& solver) noexcept {
    if (value == "auto") solver = kinematics::IKSolverType::AUTO;
    else if (value == "analytical") solver = kinematics::IKSolverType::ANALYTICAL;
    else if (value == "numerical") solver = kinematics::IKSolverType::NUMERICAL;
    else return false;
    return true;
}

bool ParseWrist(const std::string& value, kinematics::WristType& wrist) noexcept {
    if (value == "spherical") wrist = kinematics::WristType::SPHERICAL;
    else if (value == "offset") wrist = kinematics::WristType::OFFSET;
    else if (value == "non_spherical") wrist = kinematics::WristType::NON_SPHERICAL;
    else return false;
    return true;
}

LoadStatus ParseSafety(const YAML::Node& node, safety::SafetyConfig& config) {
    if (!node) return Fail(LoadError::MISSING_FIELD, "safety profile is required");
    if (!Map(node)) return Fail(LoadError::INVALID_VALUE, "safety must be a map");
    // This initial profile supports all protections enabled and hard rejection only.
    const std::pair<const char*, bool*> flags[] = {
        {"check_velocity", &config.check_velocity}, {"check_acceleration", &config.check_acceleration},
        {"check_cartesian", &config.check_cartesian}, {"check_singularity", &config.check_singularity},
        {"check_process", &config.check_process}};
    for (const auto& flag : flags) {
        if (!node[flag.first]) return Fail(LoadError::MISSING_FIELD, flag.first);
        if (!Flag(node, flag.first, *flag.second) || !*flag.second)
            return Fail(LoadError::INVALID_VALUE, "safety checks must be enabled");
    }
    std::string strictness;
    if (!node["strictness"]) return Fail(LoadError::MISSING_FIELD, "strictness");
    if (!Text(node, "strictness", strictness) || strictness != "hard_reject")
        return Fail(LoadError::INVALID_VALUE, "only hard_reject is supported");
    config.strictness = safety::Strictness::HARD_REJECT;
    const std::pair<const char*, uint64_t*> timings[] = {
        {"cycle_ns", &config.cycle_ns}, {"stale_feedback_ns", &config.stale_feedback_ns},
        {"stale_command_ns", &config.stale_command_ns}};
    for (const auto& timing : timings) {
        const auto field = node[timing.first];
        if (!field) return Fail(LoadError::MISSING_FIELD, timing.first);
        if (!field.IsScalar() || field.Scalar().empty() ||
            field.Scalar().find_first_not_of("0123456789") != std::string::npos)
            return Fail(LoadError::INVALID_VALUE, "timing must be unsigned integer nanoseconds");
        try { *timing.second = field.as<uint64_t>(); }
        catch (const YAML::BadConversion&) { return Fail(LoadError::INVALID_VALUE, "invalid timing"); }
    }
    if (config.cycle_ns == 0 || config.cycle_ns > 1000000000 ||
        config.stale_feedback_ns < config.cycle_ns || config.stale_command_ns < config.cycle_ns)
        return Fail(LoadError::INVALID_VALUE, "invalid cycle or stale timing");
    const std::pair<const char*, double*> numbers[] = {
        {"workspace_x_min", &config.workspace_x_min}, {"workspace_x_max", &config.workspace_x_max},
        {"workspace_y_min", &config.workspace_y_min}, {"workspace_y_max", &config.workspace_y_max},
        {"workspace_z_min", &config.workspace_z_min}, {"workspace_z_max", &config.workspace_z_max},
        {"sigma_min_threshold", &config.sigma_min_threshold},
        {"jacobian_linear_scale_mm", &config.jacobian_linear_scale_mm},
        {"torch_angle_max_deg", &config.torch_angle_max_deg},
        {"travel_speed_max_mm_s", &config.travel_speed_max_mm_s},
        {"wire_feed_max_mm_min", &config.wire_feed_max_mm_min}};
    for (const auto& number : numbers) {
        if (!node[number.first]) return Fail(LoadError::MISSING_FIELD, number.first);
        if (!Number(node, number.first, *number.second)) return Fail(LoadError::INVALID_VALUE, number.first);
    }
    if (config.workspace_x_min >= config.workspace_x_max || config.workspace_y_min >= config.workspace_y_max ||
        config.workspace_z_min >= config.workspace_z_max || config.sigma_min_threshold < 1e-6 ||
        config.sigma_min_threshold > 1.0 ||
        config.jacobian_linear_scale_mm <= 0 || config.torch_angle_max_deg < 0 || config.torch_angle_max_deg > 180 ||
        config.travel_speed_max_mm_s <= 0 || config.wire_feed_max_mm_min <= 0)
        return Fail(LoadError::INVALID_VALUE, "invalid workspace, singularity or process limits");
    if (!node["work_normal"]) return Fail(LoadError::MISSING_FIELD, "work_normal");
    double normal[3]{};
    if (!Vector3(node, "work_normal", normal, false)) return Fail(LoadError::INVALID_VALUE, "invalid work normal");
    double norm = 0;
    for (size_t i = 0; i < 3; ++i) { config.work_normal[i] = normal[i]; norm += normal[i] * normal[i]; }
    if (!std::isfinite(norm) || std::abs(norm - 1.0) > 1e-6)
        return Fail(LoadError::INVALID_VALUE, "work normal must be a unit vector");
    config.allow_seam_offset = false;
    if (node["allow_seam_offset"] && !Flag(node, "allow_seam_offset", config.allow_seam_offset))
        return Fail(LoadError::INVALID_VALUE, "allow_seam_offset must be boolean");
    return Success();
}

LoadStatus Parse(const YAML::Node& root, RobotPackage& package) {
    if (!Map(root)) return Fail(LoadError::INVALID_VALUE, "root must be a map");

    RobotPackage candidate;
    std::string name;
    if (!Text(root, "name", name)) return Fail(LoadError::MISSING_FIELD, "name is required");
    const YAML::Node kinematicsNode = root["kinematics"];
    if (!Map(kinematicsNode)) return Fail(LoadError::MISSING_FIELD, "kinematics is required");

    std::string convention, solverText, wristText;
    if (!Text(kinematicsNode, "convention", convention))
        return Fail(LoadError::MISSING_FIELD, "kinematics.convention is required");
    if (convention == "urdf_ndof")
        return detail::ParseUrdfNdofPackage(root, name, kinematicsNode, package);
    if (convention != "standard_dh") return Fail(LoadError::UNSUPPORTED, "only standard_dh or urdf_ndof is supported");
    if (!Text(kinematicsNode, "ik_solver", solverText) || !Text(kinematicsNode, "wrist_type", wristText))
        return Fail(LoadError::MISSING_FIELD, "solver fields are required");

    candidate.kinematics.name = name;
    candidate.kinematics.dh_table.convention = kinematics::DHConvention::STANDARD_DH;
    if (!ParseSolver(solverText, candidate.kinematics.ik_solver) ||
        !ParseWrist(wristText, candidate.kinematics.wrist_type)) {
        return Fail(LoadError::UNSUPPORTED, "unsupported solver selection");
    }

    double tcp[3]{};
    double rpy[3]{};
    if (!Vector3(kinematicsNode, "tcp_xyz_mm", tcp, false) ||
        !Vector3(kinematicsNode, "tcp_rpy_deg", rpy, true)) {
        return Fail(LoadError::MISSING_FIELD, "TCP vectors are required");
    }
    for (size_t i = 0; i < 3; ++i) {
        candidate.kinematics.tcp_offset[i] = tcp[i];
        candidate.safety.tcp_xyz_mm[i] = tcp[i];
        candidate.safety.tcp_rpy_rad[i] = rpy[i];
    }

    const YAML::Node joints = kinematicsNode["joints"];
    if (!joints || !joints.IsSequence()) return Fail(LoadError::INVALID_VALUE, "joints must be a sequence");
    const auto jointCount = joints.size();
    if (jointCount != kinematics::MAX_ROBOT_JOINTS) {
        if (jointCount == 0 || jointCount > kinematics::MAX_JOINTS)
            return Fail(LoadError::INVALID_VALUE, "joint count outside platform capacity");
        return Fail(LoadError::UNSUPPORTED, "only six revolute joints support safety geometry");
    }
    candidate.kinematics.num_joints = static_cast<int>(jointCount);
    candidate.kinematics.dh_table.num_joints = static_cast<int>(jointCount);

    size_t jerkCount = 0;
    for (size_t i = 0; i < joints.size(); ++i) {
        const YAML::Node joint = joints[i];
        if (!Map(joint)) return Fail(LoadError::INVALID_VALUE, "joint must be a map");
        std::string jointName;
        bool revolute = false;
        if (!Text(joint, "name", jointName) || !joint["revolute"]) {
            return Fail(LoadError::MISSING_FIELD, "joint fields are required");
        }
        if (!Flag(joint, "revolute", revolute)) return Fail(LoadError::INVALID_VALUE, "invalid revolute flag");
        if (!revolute) return Fail(LoadError::UNSUPPORTED, "only revolute joints are supported");

        const YAML::Node dhNode = joint["dh"];
        const YAML::Node limitsNode = joint["limits"];
        if (!Map(dhNode) || !Map(limitsNode)) return Fail(LoadError::MISSING_FIELD, "DH and limits are required");
        DHParam dh;
        double a = 0, alpha = 0, d = 0, thetaOffset = 0, sign = 0;
        double qMin = 0, qMax = 0, velocity = 0, acceleration = 0;
        if (!Number(dhNode, "a_mm", a) || !Number(dhNode, "alpha_deg", alpha) ||
            !Number(dhNode, "d_mm", d) || !Number(dhNode, "theta_offset_deg", thetaOffset) ||
            !Number(dhNode, "sign", sign) || !Number(limitsNode, "q_min_deg", qMin) ||
            !Number(limitsNode, "q_max_deg", qMax) || !Number(limitsNode, "max_velocity_deg_s", velocity) ||
            !Number(limitsNode, "max_acceleration_deg_s2", acceleration)) {
            return Fail(LoadError::INVALID_VALUE, "non-finite or missing numeric field");
        }
        if (qMin >= qMax || velocity <= 0 || acceleration <= 0 || (sign != 1.0 && sign != -1.0)) {
            return Fail(LoadError::INVALID_VALUE, "invalid joint limits");
        }

        const YAML::Node jerkField = limitsNode["max_jerk_deg_s3"];
        if (jerkField) {
            double jerkDeg = 0.0;
            if (!UnquotedFiniteScalar(jerkField, jerkDeg) || !(jerkDeg > 0.0)) {
                return Fail(LoadError::INVALID_VALUE, "invalid max_jerk_deg_s3");
            }
            const double jerkRad = DegToRad(jerkDeg);
            if (!std::isfinite(jerkRad) || !(jerkRad > 0.0)) {
                return Fail(LoadError::INVALID_VALUE, "invalid max_jerk_deg_s3");
            }
            candidate.motion.max_jerk_rad_s3[i] = jerkRad;
            candidate.motion.all_max_jerk_rad_s3[i] = jerkRad;
            ++jerkCount;
        }

        dh.a = a;
        dh.alpha = DegToRad(alpha);
        dh.d = d;
        dh.theta_offset = DegToRad(thetaOffset);
        dh.sign = sign;
        dh.q_min = DegToRad(qMin);
        dh.q_max = DegToRad(qMax);
        kinematics::JointConfig config;
        config.name = jointName;
        config.is_revolute = true;
        config.dh = dh;
        config.min_limit = dh.q_min;
        config.max_limit = dh.q_max;
        config.max_velocity = DegToRad(velocity);
        config.max_acceleration = DegToRad(acceleration);
        candidate.kinematics.joints.push_back(config);
        candidate.kinematics.dh_table.params[i] = dh;

        candidate.safety.q_min[i] = dh.q_min;
        candidate.safety.q_max[i] = dh.q_max;
        candidate.safety.qd_max[i] = config.max_velocity;
        candidate.safety.qdd_max[i] = config.max_acceleration;
        candidate.safety.dh[i] = {dh.a, dh.alpha, dh.d, dh.theta_offset, dh.sign};
    }
    if (candidate.kinematics.ik_solver == kinematics::IKSolverType::ANALYTICAL &&
        !kinematics::IsPieperSphericalWristCompatible(candidate.kinematics)) {
        return Fail(LoadError::INVALID_VALUE, "analytical ik_solver requires spherical Pieper-compatible DH");
    }

    if (const YAML::Node extNode = root["external_axes"]) {
        if (!Map(extNode)) return Fail(LoadError::INVALID_VALUE, "external_axes must be a map");
        const std::pair<const char*, std::pair<std::array<double, 3>*, bool>> frames[] = {
            {"base_xyz_mm", {&candidate.positioner_frame.base_xyz_mm, false}},
            {"base_rpy_deg", {&candidate.positioner_frame.base_rpy_rad, true}},
            {"faceplate_xyz_mm", {&candidate.positioner_frame.faceplate_xyz_mm, false}},
            {"faceplate_rpy_deg", {&candidate.positioner_frame.faceplate_rpy_rad, true}}};
        for (const auto& f : frames) {
            if (extNode[f.first]) {
                if (!ParseVector<3>(extNode, f.first, f.second.first->data(), f.second.second, true)) {
                    return Fail(LoadError::INVALID_VALUE, "invalid external_axes frame vector");
                }
                candidate.positioner_frame.configured = true;
            }
        }
        const YAML::Node extJoints = extNode["joints"];
        if (!extJoints) return Fail(LoadError::MISSING_FIELD, "external_axes.joints is required");
        if (!extJoints.IsSequence()) return Fail(LoadError::INVALID_VALUE, "external_axes.joints must be a sequence");
        const size_t extCount = extJoints.size();
        if (extCount == 0 || extCount > static_cast<size_t>(safety::MAX_EXTERNAL_AXES)) {
            return Fail(LoadError::INVALID_VALUE, "external axis count outside supported [1, 5]");
        }
        candidate.external_axes.reserve(extCount);
        for (size_t k = 0; k < extCount; ++k) {
            const size_t slot = jointCount + k;
            const YAML::Node ej = extJoints[k];
            if (!Map(ej)) return Fail(LoadError::INVALID_VALUE, "external joint must be a map");
            std::string extName, extType;
            if (!Text(ej, "name", extName) || !Text(ej, "type", extType)) {
                return Fail(LoadError::MISSING_FIELD, "external joint name and type are required");
            }
            for (const auto& aj : candidate.kinematics.joints) {
                if (aj.name == extName) return Fail(LoadError::INVALID_VALUE, "duplicate joint name");
            }
            for (const auto& prev : candidate.external_axes) {
                if (prev.name == extName) return Fail(LoadError::INVALID_VALUE, "duplicate external joint name");
            }
            if (extType != "rotary") {
                return Fail(LoadError::UNSUPPORTED, "only rotary external axes are supported in ABI v1");
            }
            ExternalAxisConfig extCfg;
            extCfg.name = extName;
            extCfg.kind = ExternalAxisKind::ROTARY;
            if (ej["origin_xyz_mm"] && !ParseVector<3>(ej, "origin_xyz_mm", extCfg.origin_xyz_mm.data(), false, true)) {
                return Fail(LoadError::INVALID_VALUE, "invalid external origin_xyz_mm");
            }
            if (ej["origin_rpy_deg"] && !ParseVector<3>(ej, "origin_rpy_deg", extCfg.origin_rpy_rad.data(), true, true)) {
                return Fail(LoadError::INVALID_VALUE, "invalid external origin_rpy_deg");
            }
            if (!ej["axis"]) return Fail(LoadError::MISSING_FIELD, "external joint axis is required");
            if (!ParseVector<3>(ej, "axis", extCfg.axis.data(), false, true)) {
                return Fail(LoadError::INVALID_VALUE, "invalid external joint axis");
            }
            const double axisNormSq = extCfg.axis[0] * extCfg.axis[0] +
                                      extCfg.axis[1] * extCfg.axis[1] +
                                      extCfg.axis[2] * extCfg.axis[2];
            if (!std::isfinite(axisNormSq) || std::abs(std::sqrt(axisNormSq) - 1.0) > 1e-6) {
                return Fail(LoadError::INVALID_VALUE, "external joint axis must be unit length");
            }
            double homeDeg = 0.0;
            if (ej["home_deg"] && !UnquotedFiniteScalar(ej["home_deg"], homeDeg)) {
                return Fail(LoadError::INVALID_VALUE, "invalid external home_deg");
            }
            extCfg.home_rad = DegToRad(homeDeg);
            const YAML::Node limNode = ej["limits"];
            if (!Map(limNode)) return Fail(LoadError::MISSING_FIELD, "external joint limits are required");
            double qMin = 0, qMax = 0, velocity = 0, acceleration = 0;
            if (!UnquotedFiniteScalar(limNode["q_min_deg"], qMin) ||
                !UnquotedFiniteScalar(limNode["q_max_deg"], qMax) ||
                !UnquotedFiniteScalar(limNode["max_velocity_deg_s"], velocity) ||
                !UnquotedFiniteScalar(limNode["max_acceleration_deg_s2"], acceleration)) {
                return Fail(LoadError::INVALID_VALUE, "non-finite or missing external joint limit");
            }
            extCfg.q_min_rad = DegToRad(qMin);
            extCfg.q_max_rad = DegToRad(qMax);
            extCfg.max_velocity_rad_s = DegToRad(velocity);
            extCfg.max_acceleration_rad_s2 = DegToRad(acceleration);
            if (!(extCfg.q_min_rad < extCfg.q_max_rad) ||
                !(extCfg.max_velocity_rad_s > 0.0) || !(extCfg.max_acceleration_rad_s2 > 0.0)) {
                return Fail(LoadError::INVALID_VALUE, "invalid external joint limits");
            }
            if (!std::isfinite(extCfg.home_rad) ||
                !(extCfg.home_rad >= extCfg.q_min_rad && extCfg.home_rad <= extCfg.q_max_rad)) {
                return Fail(LoadError::INVALID_VALUE, "external home_deg outside joint limits");
            }
            if (const YAML::Node jerkField = limNode["max_jerk_deg_s3"]) {
                double jerkDeg = 0.0;
                if (!UnquotedFiniteScalar(jerkField, jerkDeg) || !(jerkDeg > 0.0)) {
                    return Fail(LoadError::INVALID_VALUE, "invalid external max_jerk_deg_s3");
                }
                const double jerkRad = DegToRad(jerkDeg);
                if (!std::isfinite(jerkRad) || !(jerkRad > 0.0)) {
                    return Fail(LoadError::INVALID_VALUE, "invalid external max_jerk_deg_s3");
                }
                candidate.motion.all_max_jerk_rad_s3[slot] = jerkRad;
                ++jerkCount;
            }
            candidate.external_axes.push_back(extCfg);
            candidate.safety.q_min[slot] = extCfg.q_min_rad;
            candidate.safety.q_max[slot] = extCfg.q_max_rad;
            candidate.safety.qd_max[slot] = extCfg.max_velocity_rad_s;
            candidate.safety.qdd_max[slot] = extCfg.max_acceleration_rad_s2;
        }
    }

    const size_t totalJoints = jointCount + candidate.external_axes.size();
    if (jerkCount == totalJoints) {
        candidate.motion.has_jerk_limits = true;
    } else if (jerkCount != 0) {
        return Fail(LoadError::MISSING_FIELD, "max_jerk_deg_s3 must be specified for all joints or none");
    } else {
        candidate.motion.max_jerk_rad_s3.fill(0.0);
        candidate.motion.all_max_jerk_rad_s3.fill(0.0);
        candidate.motion.has_jerk_limits = false;
    }
    for (size_t i = totalJoints; i < static_cast<size_t>(safety::MAX_JOINTS); ++i) {
        candidate.safety.q_min[i] = 0.0;
        candidate.safety.q_max[i] = 0.0;
        candidate.safety.qd_max[i] = 0.0;
        candidate.safety.qdd_max[i] = 0.0;
        candidate.motion.all_max_jerk_rad_s3[i] = 0.0;
    }
    const auto safetyStatus = ParseSafety(root["safety"], candidate.safety);
    if (!safetyStatus.ok) return safetyStatus;
    candidate.safety.num_external_axes = static_cast<int>(candidate.external_axes.size());
    candidate.safety.num_joints = static_cast<int>(totalJoints);
    candidate.safety.kinematics_configured = true;
    const auto urdfStatus = detail::ValidateOptionalUrdfBlock(kinematicsNode, candidate);
    if (!urdfStatus.ok) return urdfStatus;
    const auto homeStatus = ValidateHomeAndWorkspace(kinematicsNode, candidate);
    if (!homeStatus.ok) return homeStatus;
    detail::PopulateStandardDhNdofChain(candidate);
    static_assert(std::is_nothrow_move_assignable<RobotPackage>::value, "publish configuration atomically on success");
    package = std::move(candidate);
    return Success();
}
}  // namespace

namespace detail {
LoadStatus ParseSafetyProfile(const YAML::Node& node, safety::SafetyConfig& config) {
    return ParseSafety(node, config);
}
}  // namespace detail

LoadStatus LoadRobotPackage(const std::string& path, RobotPackage& out) noexcept {
    constexpr std::uintmax_t kMaxPackageFileBytes = 1048576u;
    constexpr const char* kIoErr = "cannot read RobotPackage file";
    try {
        if (!detail::IsValidUtf8PathNoNul(path)) return Fail(LoadError::IO, kIoErr);
        const std::filesystem::path fsPath = std::filesystem::u8path(path);
        std::error_code ec;
        if (!std::filesystem::is_regular_file(fsPath, ec) || ec) return Fail(LoadError::IO, kIoErr);
        const std::uintmax_t fileBytes = std::filesystem::file_size(fsPath, ec);
        if (ec || fileBytes > kMaxPackageFileBytes) return Fail(LoadError::IO, kIoErr);
        std::ifstream stream(fsPath, std::ios::binary);
        if (!stream.is_open()) return Fail(LoadError::IO, kIoErr);
        std::string content(static_cast<std::size_t>(fileBytes), '\0');
        if (fileBytes > 0u) {
            stream.read(&content[0], static_cast<std::streamsize>(fileBytes));
            if (stream.bad() || static_cast<std::uintmax_t>(stream.gcount()) != fileBytes) return Fail(LoadError::IO, kIoErr);
        }
        if (const int extra = stream.peek(); stream.bad() || extra != std::char_traits<char>::eof()) return Fail(LoadError::IO, kIoErr);
        if (content.size() >= 3u && static_cast<unsigned char>(content[0]) == 0xEFu &&
            static_cast<unsigned char>(content[1]) == 0xBBu && static_cast<unsigned char>(content[2]) == 0xBFu) content.erase(0u, 3u);
        return Parse(YAML::Load(content), out);
    } catch (const YAML::BadFile&) { return Fail(LoadError::IO, kIoErr); }
    catch (const YAML::Exception&) { return Fail(LoadError::YAML, "invalid YAML"); }
    catch (...) { return Fail(LoadError::IO, kIoErr); }
}
}  // namespace robotcore::config

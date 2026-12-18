#include <gtest/gtest.h>
#include "robotcore/config/RobotPackageLoader.hpp"
#include "robotcore/kinematics/ForwardKinematics.hpp"
#include "robotcore/safety/SafetyShield.hpp"
#include <array>
#include <filesystem>
#include <fstream>
#include <random>
#include <stdexcept>
#include <string>
#include <utility>

using robotcore::config::LoadError;
using robotcore::config::LoadRobotPackage;
using robotcore::config::RobotPackage;

namespace {
std::string Fixture(const char* name) {
    return std::string(ROBOT_PACKAGE_FIXTURE_DIR) + "/" + name;
}

std::string Read(const std::string& path) {
    std::ifstream input(path);
    return {std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>()};
}

void ReplaceOnce(std::string& text, const std::string& from, const std::string& to) {
    const auto pos = text.find(from);
    ASSERT_NE(pos, std::string::npos);
    text.replace(pos, from.size(), to);
}

// Atomic directory creation prevents parallel runs from sharing a file.
class TempYaml {
public:
    explicit TempYaml(const char* suffix) {
        std::random_device random;
        for (int attempt = 0; attempt < 16; ++attempt) {
            const auto dir = std::filesystem::temp_directory_path() /
                ("m2-01-" + std::to_string(random()) + "-" + std::to_string(random()));
            if (std::filesystem::create_directory(dir)) { directory_ = dir; path = dir / suffix; return; }
        }
        throw std::runtime_error("cannot reserve unique test directory");
    }
    ~TempYaml() {
        std::error_code error;
        EXPECT_TRUE(std::filesystem::remove(path, error));
        EXPECT_FALSE(error) << error.message();
        EXPECT_TRUE(std::filesystem::remove(directory_, error));
        EXPECT_FALSE(error) << error.message();
    }
    bool Write(const std::string& content) const {
        std::ofstream output(path);
        output << content;
        output.close();
        return !output.fail();
    }
    std::filesystem::path path;
private:
    std::filesystem::path directory_;
};

void ExpectInvalid(const std::string& content, const char* suffix, LoadError error) {
    RobotPackage package;
    package.kinematics.name = "sentinel";
    package.kinematics.home_position = {1.25, -2.5};
    package.safety.num_joints = 3;
    package.motion.has_jerk_limits = true;
    package.motion.max_jerk_rad_s3.fill(7.5);
    TempYaml file(suffix);
    ASSERT_TRUE(file.Write(content));
    const auto status = LoadRobotPackage(file.path.string(), package);
    EXPECT_FALSE(status.ok);
    EXPECT_EQ(status.error, error);
    EXPECT_EQ(package.kinematics.name, "sentinel");
    EXPECT_EQ(package.kinematics.home_position, (robotcore::kinematics::JointVector{1.25, -2.5}));
    EXPECT_EQ(package.safety.num_joints, 3);
    EXPECT_TRUE(package.motion.has_jerk_limits);
    for (double j : package.motion.max_jerk_rad_s3) EXPECT_DOUBLE_EQ(j, 7.5);
}

void ExpectReplacement(const std::string& from, const std::string& to, LoadError error) {
    std::string text = Read(Fixture("robot_package_valid.yaml"));
    ASSERT_NO_FATAL_FAILURE(ReplaceOnce(text, from, to));
    ExpectInvalid(text, "input.yaml", error);
}
}  // namespace

TEST(RobotPackageLoader, LoadsValidatedStandardDhAndSafetyLimits) {
    RobotPackage package;
    const auto status = LoadRobotPackage(Fixture("robot_package_valid.yaml"), package);

    ASSERT_TRUE(status.ok);
    EXPECT_EQ(package.kinematics.name, "generic_6axis");
    EXPECT_EQ(package.kinematics.num_joints, 6);
    EXPECT_EQ(package.kinematics.dh_table.num_joints, 6);
    EXPECT_EQ(package.kinematics.joints.size(), 6u);
    EXPECT_NEAR(package.kinematics.dh_table.params[0].a, 150.0, 1e-12);
    EXPECT_NEAR(package.kinematics.dh_table.params[0].alpha, -robotcore::kinematics::PI / 2.0, 1e-12);
    EXPECT_NEAR(package.kinematics.joints[1].min_limit, -2.0 * robotcore::kinematics::PI / 3.0, 1e-12);
    EXPECT_NEAR(package.safety.q_min[1], package.kinematics.joints[1].min_limit, 1e-12);
    EXPECT_NEAR(package.safety.qd_max[0], robotcore::kinematics::PI, 1e-12);
    EXPECT_NEAR(package.safety.dh[5].sign, -1.0, 1e-12);
    EXPECT_NEAR(package.safety.tcp_xyz_mm[2], 100.0, 1e-12);
    EXPECT_TRUE(package.safety.kinematics_configured);
    ASSERT_EQ(package.kinematics.home_position.size(), 6u);
    for (double q : package.kinematics.home_position) EXPECT_DOUBLE_EQ(q, 0.0);
    EXPECT_TRUE(package.motion.has_jerk_limits);
    const double expected_jerk_deg[6] = {1800, 1500, 1500, 2400, 2400, 3000};
    for (size_t i = 0; i < 6; ++i) {
        EXPECT_NEAR(package.motion.max_jerk_rad_s3[i], robotcore::kinematics::DegToRad(expected_jerk_deg[i]), 1e-12);
    }
}

TEST(RobotPackageLoader, RejectsEmptyJointListAndPreservesOutput) {
    ExpectInvalid(Read(Fixture("robot_package_invalid.yaml")), "m2_01_empty.yaml", LoadError::INVALID_VALUE);
}

TEST(RobotPackageLoader, RejectsMissingFieldNonfiniteAndInvertedLimits) {
    ExpectReplacement("name: generic_6axis\n", "", LoadError::MISSING_FIELD);
    ExpectReplacement("q_max_deg: 180", "q_max_deg: .nan", LoadError::INVALID_VALUE);
    ExpectReplacement("q_min_deg: -180", "q_min_deg: 200", LoadError::INVALID_VALUE);
}

TEST(RobotPackageLoader, RejectsUnsupportedConventionAndAxis) {
    ExpectReplacement("convention: standard_dh", "convention: made_up", LoadError::UNSUPPORTED);
    ExpectReplacement("revolute: true", "revolute: false", LoadError::UNSUPPORTED);
}

TEST(RobotPackageLoader, RejectsMoreThanElevenJoints) {
    std::string oversized = Read(Fixture("robot_package_valid.yaml"));
    const std::string extra =
        "    - name: extra\n"
        "      revolute: true\n"
        "      dh: {a_mm: 0, alpha_deg: 0, d_mm: 0, theta_offset_deg: 0, sign: 1}\n"
        "      limits: {q_min_deg: -1, q_max_deg: 1, max_velocity_deg_s: 1, max_acceleration_deg_s2: 1}\n";
    const auto pos = oversized.rfind("    - name: j6");
    ASSERT_NE(pos, std::string::npos);
    const auto end = oversized.find("\n", pos);
    ASSERT_NE(end, std::string::npos);
    oversized.insert(end + 1, extra + extra + extra + extra + extra + extra);
    ExpectInvalid(oversized, "m2_01_count.yaml", LoadError::INVALID_VALUE);
}

TEST(RobotPackageLoader, ClassifiesEveryUnsupportedJointCount) {
    const std::string valid = Read(Fixture("robot_package_valid.yaml"));
    const auto start = valid.find("    - name: j1");
    const auto end = valid.find("    - name: j2");
    ASSERT_NE(start, std::string::npos); ASSERT_NE(end, std::string::npos);
    const auto safety = valid.find("safety:\n");
    ASSERT_NE(safety, std::string::npos);
    for (int count = 0; count <= 12; ++count) {
        if (count == 6) continue;
        SCOPED_TRACE(count);
        std::string input = valid.substr(0, start);
        if (count == 0) input += "    []\n";
        for (int i = 0; i < count; ++i) input += valid.substr(start, end - start);
        input += valid.substr(safety);
        ExpectInvalid(input, "count.yaml", count == 0 || count > 11 ? LoadError::INVALID_VALUE : LoadError::UNSUPPORTED);
    }
}

TEST(RobotPackageLoader, ClassifiesBadNumericAndBooleanValues) {
    for (const char* value : {"abc", "[1, 2]", "{bad: type}", ".inf"}) {
        SCOPED_TRACE(value);
        ExpectReplacement("q_min_deg: -180", std::string("q_min_deg: ") + value, LoadError::INVALID_VALUE);
    }
    for (const char* value : {"1", "abc", "[true]", "{bad: type}"}) {
        SCOPED_TRACE(value);
        ExpectReplacement("revolute: true", std::string("revolute: ") + value, LoadError::INVALID_VALUE);
    }
}

TEST(RobotPackageLoader, RejectsMissingInvalidOrDisabledSafetyFields) {
    const char* flags[] = {"check_cartesian", "check_singularity", "check_process", "check_velocity", "check_acceleration"};
    for (const auto flag : flags) {
        const std::string field = std::string("  ") + flag + ": true\n";
        SCOPED_TRACE(flag);
        ExpectReplacement(field, "", LoadError::MISSING_FIELD);
        ExpectReplacement(field, std::string("  ") + flag + ": false\n", LoadError::INVALID_VALUE);
    }
    const char* fields[] = {"workspace_x_min", "workspace_x_max", "workspace_y_min", "workspace_y_max",
        "workspace_z_min", "workspace_z_max", "sigma_min_threshold", "jacobian_linear_scale_mm",
        "torch_angle_max_deg", "travel_speed_max_mm_s", "wire_feed_max_mm_min", "cycle_ns", "stale_feedback_ns", "stale_command_ns"};
    const std::string valid = Read(Fixture("robot_package_valid.yaml"));
    for (const auto field : fields) {
        SCOPED_TRACE(field);
        const std::string key = std::string("  ") + field + ": ";
        const auto pos = valid.find(key); ASSERT_NE(pos, std::string::npos);
        const auto line = valid.substr(pos, valid.find('\n', pos) - pos + 1);
        ExpectReplacement(line, "", LoadError::MISSING_FIELD);
        ExpectReplacement(line, key + "abc\n", LoadError::INVALID_VALUE);
        ExpectReplacement(line, key + ".nan\n", LoadError::INVALID_VALUE);
    }
    const std::pair<const char*, const char*> invalid[] = {
        {"cycle_ns: 1000000", "cycle_ns: 0"}, {"cycle_ns: 1000000", "cycle_ns: 1000000001"},
        {"cycle_ns: 1000000", "cycle_ns: -1"}, {"stale_command_ns: 2000000", "stale_command_ns: 0"},
        {"stale_feedback_ns: 5000000", "stale_feedback_ns: 0"},
        {"workspace_x_min: -3000", "workspace_x_min: 4000"},
        {"sigma_min_threshold: 0.001", "sigma_min_threshold: 0"},
        {"jacobian_linear_scale_mm: 1000", "jacobian_linear_scale_mm: -1"},
        {"torch_angle_max_deg: 90", "torch_angle_max_deg: 181"},
        {"travel_speed_max_mm_s: 100", "travel_speed_max_mm_s: 0"},
        {"wire_feed_max_mm_min: 12000", "wire_feed_max_mm_min: -1"},
        {"work_normal: [0, 0, 1]", "work_normal: [0, 0, 2]"},
        {"strictness: hard_reject", "strictness: unknown"}};
    for (const auto& entry : invalid) ExpectReplacement(entry.first, entry.second, LoadError::INVALID_VALUE);
    ExpectReplacement("  work_normal: [0, 0, 1]\n", "", LoadError::MISSING_FIELD);
    ExpectReplacement("  strictness: hard_reject\n", "", LoadError::MISSING_FIELD);
}

TEST(RobotPackageLoader, LoadedShieldEnforcesGeometryProcessAndTiming) {
    RobotPackage package;
    ASSERT_TRUE(LoadRobotPackage(Fixture("robot_package_valid.yaml"), package).ok);
    using namespace robotcore::safety;
    SafetyShield shield(package.safety);
    const auto& config = shield.GetConfig();
    EXPECT_TRUE(config.check_velocity); EXPECT_TRUE(config.check_acceleration);
    EXPECT_TRUE(config.check_cartesian); EXPECT_TRUE(config.check_singularity); EXPECT_TRUE(config.check_process);
    EXPECT_EQ(config.strictness, Strictness::HARD_REJECT);
    EXPECT_EQ(config.cycle_ns, 1000000u); EXPECT_EQ(config.stale_command_ns, 2000000u);
    EXPECT_EQ(config.stale_feedback_ns, 5000000u);
    SafetyInput input; input.estop_active = false;
    input.timestamp_ns = input.command_ts_ns = input.last_feedback_ns = 10000000;
    input.current_q[1] = input.target_q[1] = 0.4;
    input.current_q[4] = input.target_q[4] = 0.5;
    ASSERT_EQ(shield.Verify(input).verdict, Verdict::ACCEPT);
    input.command_ts_ns = input.timestamp_ns - config.stale_command_ns - 1;
    EXPECT_EQ(shield.Verify(input).primary_violation, ViolationCode::STALE_COMMAND);
    input.command_ts_ns = input.timestamp_ns;
    input.last_feedback_ns = input.timestamp_ns - config.stale_feedback_ns - 1;
    EXPECT_EQ(shield.Verify(input).primary_violation, ViolationCode::STALE_FEEDBACK);
    input.last_feedback_ns = input.timestamp_ns;
    input.wire_feed_mm_min = config.wire_feed_max_mm_min + 1;
    EXPECT_EQ(shield.Verify(input).primary_violation, ViolationCode::PROCESS_LIMIT);
    input.wire_feed_mm_min = 0;
    // Same loaded geometry, deliberately restrictive profile: each gate must reject.
    auto limited = config; limited.workspace_x_min = 2999;
    EXPECT_EQ(SafetyShield(limited).Verify(input).primary_violation, ViolationCode::CARTESIAN_LIMIT);
    limited = config; limited.sigma_min_threshold = 100;
    EXPECT_EQ(SafetyShield(limited).Verify(input).primary_violation, ViolationCode::SINGULARITY);
    input.estop_active = true;
    EXPECT_EQ(shield.Verify(input).primary_violation, ViolationCode::E_STOP);
}

TEST(RobotPackageLoader, SigmaThresholdRequiresFinitePolicyRange) {
    for (const char* value : {"1e-300", "0.0000009999999", "1.0000001", "2.0", ".nan", ".inf"}) {
        SCOPED_TRACE(value);
        ExpectReplacement("sigma_min_threshold: 0.001", std::string("sigma_min_threshold: ") + value,
                          LoadError::INVALID_VALUE);
    }
    const std::pair<const char*, double> boundaries[] = {{"1e-6", 1e-6}, {"1.0", 1.0}};
    for (const auto& boundary : boundaries) {
        SCOPED_TRACE(boundary.first);
        std::string input = Read(Fixture("robot_package_valid.yaml"));
        ASSERT_NO_FATAL_FAILURE(ReplaceOnce(input, "sigma_min_threshold: 0.001",
            std::string("sigma_min_threshold: ") + boundary.first));
        TempYaml file("sigma.yaml");
        ASSERT_TRUE(file.Write(input));
        RobotPackage package;
        ASSERT_TRUE(LoadRobotPackage(file.path.string(), package).ok);
        EXPECT_NEAR(package.safety.sigma_min_threshold, boundary.second, 1e-15);
    }
}

namespace {
std::string WithWorkspace(std::string text,
                          const char* xmin, const char* xmax,
                          const char* ymin, const char* ymax,
                          const char* zmin, const char* zmax) {
    ReplaceOnce(text, "workspace_x_min: -3000", std::string("workspace_x_min: ") + xmin);
    ReplaceOnce(text, "workspace_x_max: 3000", std::string("workspace_x_max: ") + xmax);
    ReplaceOnce(text, "workspace_y_min: -3000", std::string("workspace_y_min: ") + ymin);
    ReplaceOnce(text, "workspace_y_max: 3000", std::string("workspace_y_max: ") + ymax);
    ReplaceOnce(text, "workspace_z_min: -3000", std::string("workspace_z_min: ") + zmin);
    ReplaceOnce(text, "workspace_z_max: 3000", std::string("workspace_z_max: ") + zmax);
    return text;
}

std::string WithHomeLine(std::string text, const std::string& homeYamlLine) {
    const std::string anchor = "  tcp_rpy_deg: [0, 0, 0]\n";
    ReplaceOnce(text, anchor, anchor + "  " + homeYamlLine + "\n");
    return text;
}
}  // namespace

TEST(RobotPackageLoader, AcceptsHomeTcpInsideNonOriginWorkspaceAndExactBoundaries) {
    const std::string base = Read(Fixture("robot_package_valid.yaml"));
    // Default q=0 has golden TCP (-950, 0, 1265) mm. Workspace excludes origin (0,0,0).
    {
        const std::string nonOrigin = WithWorkspace(base, "-1500", "-500", "-100", "100", "1000", "1500");
        TempYaml file("home_non_origin.yaml");
        ASSERT_TRUE(file.Write(nonOrigin));
        RobotPackage pkg;
        ASSERT_TRUE(LoadRobotPackage(file.path.string(), pkg).ok);
        ASSERT_EQ(pkg.kinematics.home_position.size(), 6u);
        for (double q : pkg.kinematics.home_position) EXPECT_DOUBLE_EQ(q, 0.0);
        EXPECT_LT(pkg.safety.workspace_x_max, 0.0);
        EXPECT_GT(pkg.safety.workspace_z_min, 0.0);
    }
    // Exact inclusive AABB boundaries (zero-angle planar DH has bit-exact cos(0)=1, sin(0)=0).
    // At q=0 with a1=150, a2=760, d1=505, d4=900, d6=100, tcp_z=100 -> TCP = (910, 0, 1605) exact.
    {
        std::string exact = base;
        ReplaceOnce(exact, "alpha_deg: -90, d_mm: 505", "alpha_deg: 0, d_mm: 505");
        ReplaceOnce(exact, "theta_offset_deg: -90", "theta_offset_deg: 0");
        ReplaceOnce(exact, "alpha_deg: 90, d_mm: 0", "alpha_deg: 0, d_mm: 0");
        ReplaceOnce(exact, "alpha_deg: -90, d_mm: 900", "alpha_deg: 0, d_mm: 900");
        ReplaceOnce(exact, "alpha_deg: 90, d_mm: 0", "alpha_deg: 0, d_mm: 0");
        const std::string onMin = WithWorkspace(exact, "910", "911", "0", "1", "1605", "1606");
        TempYaml fileMin("home_on_min.yaml");
        ASSERT_TRUE(fileMin.Write(onMin));
        RobotPackage pkgMin;
        EXPECT_TRUE(LoadRobotPackage(fileMin.path.string(), pkgMin).ok);
        const std::string onMax = WithWorkspace(exact, "909", "910", "-1", "0", "1604", "1605");
        TempYaml fileMax("home_on_max.yaml");
        ASSERT_TRUE(fileMax.Write(onMax));
        RobotPackage pkgMax;
        EXPECT_TRUE(LoadRobotPackage(fileMax.path.string(), pkgMax).ok);
    }
    // Custom home_position_deg: J1=+90 deg rotates TCP (-950,0,1265) -> (0,-950,1265).
    {
        std::string custom = WithHomeLine(base, "home_position_deg: [90, 0, 0, 0, 0, 0]");
        custom = WithWorkspace(custom, "-50", "50", "-1000", "-900", "1200", "1300");
        TempYaml file("home_custom.yaml");
        ASSERT_TRUE(file.Write(custom));
        RobotPackage pkg;
        ASSERT_TRUE(LoadRobotPackage(file.path.string(), pkg).ok);
        ASSERT_EQ(pkg.kinematics.home_position.size(), 6u);
        EXPECT_NEAR(pkg.kinematics.home_position[0], robotcore::kinematics::PI / 2.0, 1e-12);
        for (size_t i = 1; i < 6; ++i) EXPECT_DOUBLE_EQ(pkg.kinematics.home_position[i], 0.0);
        std::array<double, 6> qHome{};
        for (size_t i = 0; i < 6; ++i) qHome[i] = pkg.kinematics.home_position[i];
        robotcore::kinematics::FkTransform tf{};
        ASSERT_TRUE(robotcore::kinematics::ComputeForwardKinematics(
            pkg.kinematics, qHome, pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad, tf));
        EXPECT_NEAR(tf[3], 0.0, 1e-9);
        EXPECT_NEAR(tf[7], -950.0, 1e-9);
        EXPECT_NEAR(tf[11], 1265.0, 1e-9);
    }
    // Inclusive exact joint limits on all 6 joints (min and max, incl. J6 sign=-1) and
    // strict torch_angle_max_deg=0 at home (D2: loader does not check torch angle/singularity at home).
    {
        std::string atMin = WithHomeLine(base, "home_position_deg: [-180, -120, -150, -180, -120, -360]");
        ReplaceOnce(atMin, "torch_angle_max_deg: 90", "torch_angle_max_deg: 0");
        TempYaml fileMin("home_qmin_exact.yaml");
        ASSERT_TRUE(fileMin.Write(atMin));
        RobotPackage pkgMin;
        ASSERT_TRUE(LoadRobotPackage(fileMin.path.string(), pkgMin).ok);
        ASSERT_EQ(pkgMin.kinematics.home_position.size(), 6u);
        for (size_t i = 0; i < 6; ++i) {
            EXPECT_DOUBLE_EQ(pkgMin.kinematics.home_position[i], pkgMin.safety.q_min[i]);
        }
        const std::string atMax = WithHomeLine(base, "home_position_deg: [180, 120, 150, 180, 120, 360]");
        TempYaml fileMax("home_qmax_exact.yaml");
        ASSERT_TRUE(fileMax.Write(atMax));
        RobotPackage pkgMax;
        ASSERT_TRUE(LoadRobotPackage(fileMax.path.string(), pkgMax).ok);
        ASSERT_EQ(pkgMax.kinematics.home_position.size(), 6u);
        for (size_t i = 0; i < 6; ++i) {
            EXPECT_DOUBLE_EQ(pkgMax.kinematics.home_position[i], pkgMax.safety.q_max[i]);
        }
    }
}

TEST(RobotPackageLoader, RejectsHomeOutsideWorkspaceOrJointLimitsAndPreservesOutput) {
    const std::string base = Read(Fixture("robot_package_valid.yaml"));
    // Default home (-950, 0, 1265) outside each of the 6 AABB faces.
    ExpectInvalid(WithWorkspace(base, "-949.999", "3000", "-3000", "3000", "-3000", "3000"),
                  "ws_xmin.yaml", LoadError::INVALID_VALUE);
    ExpectInvalid(WithWorkspace(base, "-3000", "-950.001", "-3000", "3000", "-3000", "3000"),
                  "ws_xmax.yaml", LoadError::INVALID_VALUE);
    ExpectInvalid(WithWorkspace(base, "-3000", "3000", "0.001", "3000", "-3000", "3000"),
                  "ws_ymin.yaml", LoadError::INVALID_VALUE);
    ExpectInvalid(WithWorkspace(base, "-3000", "3000", "-3000", "-0.001", "-3000", "3000"),
                  "ws_ymax.yaml", LoadError::INVALID_VALUE);
    ExpectInvalid(WithWorkspace(base, "-3000", "3000", "-3000", "3000", "1265.001", "3000"),
                  "ws_zmin.yaml", LoadError::INVALID_VALUE);
    ExpectInvalid(WithWorkspace(base, "-3000", "3000", "-3000", "3000", "-3000", "1264.999"),
                  "ws_zmax.yaml", LoadError::INVALID_VALUE);

    // Custom home TCP (0,-950,1265) outside AABB that only contains q=0 TCP (-950,0,1265).
    {
        std::string customOut = WithHomeLine(base, "home_position_deg: [90, 0, 0, 0, 0, 0]");
        customOut = WithWorkspace(customOut, "-1200", "-700", "-200", "200", "1000", "1500");
        ExpectInvalid(customOut, "custom_out.yaml", LoadError::INVALID_VALUE);
    }

    // Custom home outside joint limits (j2 limits are [-120, 120] deg).
    ExpectInvalid(WithHomeLine(base, "home_position_deg: [0, 120.001, 0, 0, 0, 0]"),
                  "home_qmax.yaml", LoadError::INVALID_VALUE);
    ExpectInvalid(WithHomeLine(base, "home_position_deg: [0, -120.001, 0, 0, 0, 0]"),
                  "home_qmin.yaml", LoadError::INVALID_VALUE);

    // Missing home_position_deg fails closed when 0 deg is outside joint limits; explicit home passes.
    {
        std::string shifted = base;
        ReplaceOnce(shifted, "q_min_deg: -120, q_max_deg: 120", "q_min_deg: 10, q_max_deg: 120");
        ExpectInvalid(shifted, "default_home_oob.yaml", LoadError::INVALID_VALUE);
        std::string shiftedWithHome = WithHomeLine(shifted, "home_position_deg: [0, 15, 0, 0, 0, 0]");
        TempYaml file("explicit_home_in_range.yaml");
        ASSERT_TRUE(file.Write(shiftedWithHome));
        RobotPackage pkg;
        ASSERT_TRUE(LoadRobotPackage(file.path.string(), pkg).ok);
        EXPECT_NEAR(pkg.kinematics.home_position[1], robotcore::kinematics::DegToRad(15.0), 1e-12);
    }

    // Malformed, wrong-length, null, quoted, or nonfinite home_position_deg fails closed.
    const char* badHomes[] = {
        "home_position_deg:",
        "home_position_deg: null",
        "home_position_deg: abc",
        "home_position_deg: []",
        "home_position_deg: {a: 1}",
        "home_position_deg: [0, 0, 0]",
        "home_position_deg: [0, 0, 0, 0, 0, 0, 0]",
        "home_position_deg: [0, null, 0, 0, 0, 0]",
        "home_position_deg: [0, true, 0, 0, 0, 0]",
        "home_position_deg: [0, [0], 0, 0, 0, 0]",
        "home_position_deg: [\"0\", 0, 0, 0, 0, 0]",
        "home_position_deg: [0, .nan, 0, 0, 0, 0]",
        "home_position_deg: [0, .inf, 0, 0, 0, 0]",
        "home_position_deg: [0, -.inf, 0, 0, 0, 0]",
        "home_position_deg: [0, bad, 0, 0, 0, 0]"
    };
    for (const char* line : badHomes) {
        SCOPED_TRACE(line);
        ExpectInvalid(WithHomeLine(base, line), "bad_home.yaml", LoadError::INVALID_VALUE);
    }

    // Collinear +Z overflow during home FK (J1 d_mm + J2 a_mm along +Z -> +inf) with huge finite AABB
    // proves the FK failure branch itself triggers fail-closed and preserves output.
    {
        std::string overflow = WithWorkspace(base, "-1.5e308", "1.5e308", "-1.5e308", "1.5e308", "-1.5e308", "1.5e308");
        ReplaceOnce(overflow, "d_mm: 505", "d_mm: 1e308");
        ReplaceOnce(overflow, "a_mm: 760", "a_mm: 1e308");
        RobotPackage pkg;
        pkg.kinematics.name = "sentinel";
        pkg.kinematics.home_position = {1.25, -2.5};
        pkg.safety.num_joints = 3;
        TempYaml file("home_fk_overflow.yaml");
        ASSERT_TRUE(file.Write(overflow));
        const auto status = LoadRobotPackage(file.path.string(), pkg);
        EXPECT_FALSE(status.ok);
        EXPECT_EQ(status.error, LoadError::INVALID_VALUE);
        EXPECT_STREQ(status.message, "home_position forward kinematics failed");
        EXPECT_EQ(pkg.kinematics.name, "sentinel");
        EXPECT_EQ(pkg.kinematics.home_position, (robotcore::kinematics::JointVector{1.25, -2.5}));
        EXPECT_EQ(pkg.safety.num_joints, 3);
    }
}

TEST(RobotPackageLoader, HandlesAllOrNoneJerkLimitsAndRejectsPartialOrInvalidJerk) {
    const std::string base = Read(Fixture("robot_package_valid.yaml"));
    auto strip_all_jerk = [](std::string text) {
        const char* entries[] = {
            ", max_jerk_deg_s3: 1800", ", max_jerk_deg_s3: 1500", ", max_jerk_deg_s3: 1500",
            ", max_jerk_deg_s3: 2400", ", max_jerk_deg_s3: 2400", ", max_jerk_deg_s3: 3000"};
        for (const char* e : entries) ReplaceOnce(text, e, "");
        return text;
    };
    // 0/6 jerk fields: backward-compatible for SDK 0.1.0, zero-filled, no hardcoded defaults.
    {
        const std::string legacy = strip_all_jerk(base);
        TempYaml file("legacy_no_jerk.yaml");
        ASSERT_TRUE(file.Write(legacy));
        RobotPackage pkg;
        pkg.motion.has_jerk_limits = true;
        pkg.motion.max_jerk_rad_s3.fill(99.0);
        ASSERT_TRUE(LoadRobotPackage(file.path.string(), pkg).ok);
        EXPECT_FALSE(pkg.motion.has_jerk_limits);
        for (double j : pkg.motion.max_jerk_rad_s3) EXPECT_DOUBLE_EQ(j, 0.0);
    }
    // Partial jerk declarations (missing j1, missing j6, or only j1 present) fail-closed MISSING_FIELD.
    {
        std::string miss_j1 = base; ReplaceOnce(miss_j1, ", max_jerk_deg_s3: 1800", "");
        ExpectInvalid(miss_j1, "partial_j1.yaml", LoadError::MISSING_FIELD);
        std::string miss_j6 = base; ReplaceOnce(miss_j6, ", max_jerk_deg_s3: 3000", "");
        ExpectInvalid(miss_j6, "partial_j6.yaml", LoadError::MISSING_FIELD);
        std::string only_j1 = strip_all_jerk(base);
        ReplaceOnce(only_j1, "max_acceleration_deg_s2: 360}", "max_acceleration_deg_s2: 360, max_jerk_deg_s3: 1800}");
        ExpectInvalid(only_j1, "only_j1.yaml", LoadError::MISSING_FIELD);
    }
    // Invalid jerk values (zero, negative, nonfinite, quoted, !!str, null/~, bool, seq, map, underflow-to-zero).
    const char* bad_jerks[] = {
        "0", "-1", ".nan", ".inf", "-.inf", "\"1800\"", "'1800'", "!!str 1800",
        "null", "~", "true", "[1800]", "{a: 1}", "abc", "1e-323"};
    for (const char* bad : bad_jerks) {
        SCOPED_TRACE(bad);
        ExpectReplacement("max_jerk_deg_s3: 1800", std::string("max_jerk_deg_s3: ") + bad, LoadError::INVALID_VALUE);
    }
    ExpectReplacement("max_jerk_deg_s3: 3000", "max_jerk_deg_s3: -5", LoadError::INVALID_VALUE);
}

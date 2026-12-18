#include "robotcore/config/RobotPackageLoader.hpp"
#include <gtest/gtest.h>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <random>
#include <string>
#include <vector>

namespace {

constexpr const char* kValidYaml = R"YAML(name: unicode_6axis_weld
kinematics:
  convention: standard_dh
  ik_solver: auto
  wrist_type: spherical
  tcp_xyz_mm: [0, 0, 150]
  tcp_rpy_deg: [0, 0, 0]
  home_position_deg: [0, -20, 35, 0, 45, 0]
  joints:
    - name: j1
      revolute: true
      dh: {a_mm: 150, alpha_deg: -90, d_mm: 505, theta_offset_deg: 0, sign: 1}
      limits: {q_min_deg: -180, q_max_deg: 180, max_velocity_deg_s: 180, max_acceleration_deg_s2: 360, max_jerk_deg_s3: 1800}
    - name: j2
      revolute: true
      dh: {a_mm: 760, alpha_deg: 0, d_mm: 0, theta_offset_deg: -90, sign: 1}
      limits: {q_min_deg: -120, q_max_deg: 120, max_velocity_deg_s: 150, max_acceleration_deg_s2: 300, max_jerk_deg_s3: 1500}
    - name: j3
      revolute: true
      dh: {a_mm: 0, alpha_deg: 90, d_mm: 0, theta_offset_deg: 0, sign: 1}
      limits: {q_min_deg: -150, q_max_deg: 150, max_velocity_deg_s: 150, max_acceleration_deg_s2: 300, max_jerk_deg_s3: 1500}
    - name: j4
      revolute: true
      dh: {a_mm: 0, alpha_deg: -90, d_mm: 900, theta_offset_deg: 0, sign: 1}
      limits: {q_min_deg: -180, q_max_deg: 180, max_velocity_deg_s: 240, max_acceleration_deg_s2: 480, max_jerk_deg_s3: 2400}
    - name: j5
      revolute: true
      dh: {a_mm: 0, alpha_deg: 90, d_mm: 0, theta_offset_deg: 0, sign: 1}
      limits: {q_min_deg: -120, q_max_deg: 120, max_velocity_deg_s: 240, max_acceleration_deg_s2: 480, max_jerk_deg_s3: 2400}
    - name: j6
      revolute: true
      dh: {a_mm: 0, alpha_deg: 0, d_mm: 100, theta_offset_deg: 0, sign: -1}
      limits: {q_min_deg: -360, q_max_deg: 360, max_velocity_deg_s: 300, max_acceleration_deg_s2: 600, max_jerk_deg_s3: 3000}
safety:
  cycle_ns: 1000000
  stale_feedback_ns: 5000000
  stale_command_ns: 2000000
  strictness: hard_reject
  check_velocity: true
  check_acceleration: true
  check_cartesian: true
  check_singularity: true
  check_process: true
  workspace_x_min: -3000
  workspace_x_max: 3000
  workspace_y_min: -3000
  workspace_y_max: 3000
  workspace_z_min: -3000
  workspace_z_max: 3000
  sigma_min_threshold: 0.001
  jacobian_linear_scale_mm: 1000
  torch_angle_max_deg: 90
  travel_speed_max_mm_s: 100
  wire_feed_max_mm_min: 12000
  work_normal: [0, 0, 1]
)YAML";

std::string PathToUtf8(const std::filesystem::path& p) {
    const auto u8 = p.u8string();
    return std::string(u8.begin(), u8.end());
}

// Uses build-tree local scratch directory with atomic create_directory retry (zero global %TEMP% pollution, zero file deletion per workspace rule).
std::filesystem::path UniqueScratchRoot(const char* tag) {
    static std::atomic<uint64_t> seq{0};
    const auto base = std::filesystem::current_path() / "u1_unicode_test_scratch";
    std::error_code ec;
    std::filesystem::create_directories(base, ec);
    const auto ticks = static_cast<uint64_t>(std::chrono::steady_clock::now().time_since_epoch().count());
    for (uint64_t attempt = 0; attempt < 1024u; ++attempt) {
        auto cand = base / (std::string(tag) + "_" + std::to_string(ticks) + "_" + std::to_string(seq.fetch_add(1u)));
        if (std::filesystem::create_directory(cand, ec) && !ec) return cand;
    }
    return base;
}

bool WriteBytes(const std::filesystem::path& path, const std::string& bytes) {
    std::error_code ec;
    std::filesystem::create_directories(path.parent_path(), ec);
    if (ec) return false;
    std::ofstream out(path, std::ios::binary | std::ios::trunc);
    if (!out.is_open()) return false;
    if (!bytes.empty()) out.write(bytes.data(), static_cast<std::streamsize>(bytes.size()));
    out.flush();
    return out.good();
}

robotcore::config::RobotPackage MakeSentinelPackage() {
    robotcore::config::RobotPackage s{};
    s.kinematics.name = "SENTINEL_UNCHANGED";
    s.kinematics.num_joints = 6;
    s.safety.cycle_ns = 777777ULL;
    s.motion.has_jerk_limits = true;
    s.motion.max_jerk_rad_s3[0] = 42.5;
    return s;
}

void ExpectSentinelUnchanged(const robotcore::config::RobotPackage& pkg) {
    EXPECT_EQ(pkg.kinematics.name, "SENTINEL_UNCHANGED");
    EXPECT_EQ(pkg.kinematics.num_joints, 6);
    EXPECT_EQ(pkg.safety.cycle_ns, 777777ULL);
    EXPECT_TRUE(pkg.motion.has_jerk_limits);
    EXPECT_DOUBLE_EQ(pkg.motion.max_jerk_rad_s3[0], 42.5);
}

void ExpectPackagesIdentical(const robotcore::config::RobotPackage& a, const robotcore::config::RobotPackage& b) {
    EXPECT_EQ(a.kinematics.name, b.kinematics.name);
    EXPECT_EQ(a.kinematics.num_joints, b.kinematics.num_joints);
    EXPECT_EQ(a.kinematics.dh_table.num_joints, b.kinematics.dh_table.num_joints);
    EXPECT_EQ(a.kinematics.dh_table.convention, b.kinematics.dh_table.convention);
    EXPECT_EQ(a.kinematics.ik_solver, b.kinematics.ik_solver);
    EXPECT_EQ(a.kinematics.wrist_type, b.kinematics.wrist_type);
    ASSERT_EQ(a.kinematics.joints.size(), b.kinematics.joints.size());
    ASSERT_EQ(a.kinematics.home_position.size(), b.kinematics.home_position.size());
    for (std::size_t i = 0; i < 6u; ++i) {
        EXPECT_DOUBLE_EQ(a.kinematics.home_position[i], b.kinematics.home_position[i]);
        const auto& da = a.kinematics.dh_table.params[i]; const auto& db = b.kinematics.dh_table.params[i];
        EXPECT_DOUBLE_EQ(da.a, db.a); EXPECT_DOUBLE_EQ(da.alpha, db.alpha); EXPECT_DOUBLE_EQ(da.d, db.d);
        EXPECT_DOUBLE_EQ(da.theta_offset, db.theta_offset); EXPECT_DOUBLE_EQ(da.sign, db.sign);
        EXPECT_DOUBLE_EQ(da.q_min, db.q_min); EXPECT_DOUBLE_EQ(da.q_max, db.q_max);
        EXPECT_EQ(a.kinematics.joints[i].name, b.kinematics.joints[i].name);
        EXPECT_EQ(a.kinematics.joints[i].is_revolute, b.kinematics.joints[i].is_revolute);
        EXPECT_DOUBLE_EQ(a.kinematics.joints[i].min_limit, b.kinematics.joints[i].min_limit);
        EXPECT_DOUBLE_EQ(a.kinematics.joints[i].max_limit, b.kinematics.joints[i].max_limit);
        EXPECT_DOUBLE_EQ(a.kinematics.joints[i].max_velocity, b.kinematics.joints[i].max_velocity);
        EXPECT_DOUBLE_EQ(a.kinematics.joints[i].max_acceleration, b.kinematics.joints[i].max_acceleration);
        EXPECT_DOUBLE_EQ(a.safety.dh[i].a_mm, b.safety.dh[i].a_mm);
        EXPECT_DOUBLE_EQ(a.safety.dh[i].alpha_rad, b.safety.dh[i].alpha_rad);
        EXPECT_DOUBLE_EQ(a.safety.dh[i].d_mm, b.safety.dh[i].d_mm);
        EXPECT_DOUBLE_EQ(a.safety.dh[i].theta_offset_rad, b.safety.dh[i].theta_offset_rad);
        EXPECT_DOUBLE_EQ(a.safety.dh[i].sign, b.safety.dh[i].sign);
        EXPECT_DOUBLE_EQ(a.motion.max_jerk_rad_s3[i], b.motion.max_jerk_rad_s3[i]);
    }
    for (std::size_t i = 0; i < robotcore::safety::MAX_JOINTS; ++i) {
        EXPECT_DOUBLE_EQ(a.safety.q_min[i], b.safety.q_min[i]); EXPECT_DOUBLE_EQ(a.safety.q_max[i], b.safety.q_max[i]);
        EXPECT_DOUBLE_EQ(a.safety.qd_max[i], b.safety.qd_max[i]); EXPECT_DOUBLE_EQ(a.safety.qdd_max[i], b.safety.qdd_max[i]);
    }
    for (std::size_t i = 0; i < 3u; ++i) {
        EXPECT_DOUBLE_EQ(a.kinematics.tcp_offset[i], b.kinematics.tcp_offset[i]);
        EXPECT_DOUBLE_EQ(a.safety.tcp_xyz_mm[i], b.safety.tcp_xyz_mm[i]);
        EXPECT_DOUBLE_EQ(a.safety.tcp_rpy_rad[i], b.safety.tcp_rpy_rad[i]);
        EXPECT_DOUBLE_EQ(a.safety.work_normal[i], b.safety.work_normal[i]);
    }
    EXPECT_EQ(a.safety.num_joints, b.safety.num_joints); EXPECT_EQ(a.safety.cycle_ns, b.safety.cycle_ns);
    EXPECT_EQ(a.safety.stale_feedback_ns, b.safety.stale_feedback_ns); EXPECT_EQ(a.safety.stale_command_ns, b.safety.stale_command_ns);
    EXPECT_DOUBLE_EQ(a.safety.workspace_x_min, b.safety.workspace_x_min); EXPECT_DOUBLE_EQ(a.safety.workspace_x_max, b.safety.workspace_x_max);
    EXPECT_DOUBLE_EQ(a.safety.workspace_y_min, b.safety.workspace_y_min); EXPECT_DOUBLE_EQ(a.safety.workspace_y_max, b.safety.workspace_y_max);
    EXPECT_DOUBLE_EQ(a.safety.workspace_z_min, b.safety.workspace_z_min); EXPECT_DOUBLE_EQ(a.safety.workspace_z_max, b.safety.workspace_z_max);
    EXPECT_DOUBLE_EQ(a.safety.sigma_min_threshold, b.safety.sigma_min_threshold);
    EXPECT_DOUBLE_EQ(a.safety.jacobian_linear_scale_mm, b.safety.jacobian_linear_scale_mm);
    EXPECT_DOUBLE_EQ(a.safety.torch_angle_max_deg, b.safety.torch_angle_max_deg);
    EXPECT_DOUBLE_EQ(a.safety.travel_speed_max_mm_s, b.safety.travel_speed_max_mm_s);
    EXPECT_DOUBLE_EQ(a.safety.wire_feed_max_mm_min, b.safety.wire_feed_max_mm_min);
    EXPECT_EQ(a.motion.has_jerk_limits, b.motion.has_jerk_limits);
}
}  // namespace

TEST(UnicodeLoaderR3Test, UnitVietnameseCjkBomSizeCapAndInvalidPaths) {
    const auto root = UniqueScratchRoot("unit");
    const auto vnPath = root / std::filesystem::u8path("x\xC6\xB0\xE1\xBB\x9Fng_h\xC3\xA0n_vi\xE1\xBB\x87t/g\xC3\xB3i_robot_6_tr\xE1\xBB\xA5" "c.yaml");
    const auto cjkPath = root / std::filesystem::u8path("\xE6\xBA\xB6\xE6\x8E\xA5\xE3\x83\xAD\xE3\x83\x9C\xE3\x83\x83\xE3\x83\x88/\xE6\xA7\x8B\xE6\x88\x90.yaml");
    const auto bomPath = root / std::filesystem::u8path("x\xC6\xB0\xE1\xBB\x9Fng_bom/robot_bom_vi\xE1\xBB\x87t.yaml");
    ASSERT_TRUE(WriteBytes(vnPath, kValidYaml));
    ASSERT_TRUE(WriteBytes(cjkPath, kValidYaml));
    ASSERT_TRUE(WriteBytes(bomPath, std::string("\xEF\xBB\xBF") + kValidYaml));

    robotcore::config::RobotPackage vnPkg{}, cjkPkg{}, bomPkg{}, maxCapPkg{};
    ASSERT_TRUE(robotcore::config::LoadRobotPackage(PathToUtf8(vnPath), vnPkg).ok);
    ASSERT_TRUE(robotcore::config::LoadRobotPackage(PathToUtf8(cjkPath), cjkPkg).ok);
    ASSERT_TRUE(robotcore::config::LoadRobotPackage(PathToUtf8(bomPath), bomPkg).ok);
    ExpectPackagesIdentical(vnPkg, cjkPkg);
    ExpectPackagesIdentical(vnPkg, bomPkg);

    // Exact 1 MiB (1048576 B) valid file passes; 1048577 B fails closed with LoadError::IO; 0 B and BOM-only fail with INVALID_VALUE
    std::string exact1M = std::string(kValidYaml) + "\n#";
    exact1M.append(1048576u - exact1M.size(), 'x');
    const auto exactPath = root / std::filesystem::u8path("bi\xC3\xAAn_1mib.yaml");
    const auto overPath = root / std::filesystem::u8path("qu\xC3\xA1_1mib.yaml");
    const auto emptyPath = root / std::filesystem::u8path("r\xE1\xBB\x97ng_0b.yaml");
    const auto bomOnlyPath = root / std::filesystem::u8path("ch\xE1\xBB\x89_bom.yaml");
    ASSERT_TRUE(WriteBytes(exactPath, exact1M));
    ASSERT_TRUE(WriteBytes(overPath, exact1M + "y"));
    ASSERT_TRUE(WriteBytes(emptyPath, ""));
    ASSERT_TRUE(WriteBytes(bomOnlyPath, "\xEF\xBB\xBF"));
    ASSERT_TRUE(robotcore::config::LoadRobotPackage(PathToUtf8(exactPath), maxCapPkg).ok);
    ExpectPackagesIdentical(vnPkg, maxCapPkg);

    auto sentinel = MakeSentinelPackage();
    EXPECT_EQ(robotcore::config::LoadRobotPackage(PathToUtf8(overPath), sentinel).error, robotcore::config::LoadError::IO);
    EXPECT_EQ(robotcore::config::LoadRobotPackage(PathToUtf8(emptyPath), sentinel).error, robotcore::config::LoadError::INVALID_VALUE);
    EXPECT_EQ(robotcore::config::LoadRobotPackage(PathToUtf8(bomOnlyPath), sentinel).error, robotcore::config::LoadError::INVALID_VALUE);
    EXPECT_EQ(robotcore::config::LoadRobotPackage("", sentinel).error, robotcore::config::LoadError::IO);
    EXPECT_EQ(robotcore::config::LoadRobotPackage(PathToUtf8(vnPath) + std::string("\0extra.yaml", 11), sentinel).error, robotcore::config::LoadError::IO);
    EXPECT_EQ(robotcore::config::LoadRobotPackage(PathToUtf8(vnPath.parent_path()), sentinel).error, robotcore::config::LoadError::IO);
    EXPECT_EQ(robotcore::config::LoadRobotPackage(PathToUtf8(vnPath) + "_missing", sentinel).error, robotcore::config::LoadError::IO);
    ExpectSentinelUnchanged(sentinel);
}

TEST(UnicodeLoaderR3Test, PropertyMultilingualEquivalenceAndOutPreserved) {
    const auto root = UniqueScratchRoot("prop");
    const auto asciiPath = root / "ascii_baseline.yaml";
    ASSERT_TRUE(WriteBytes(asciiPath, kValidYaml));
    robotcore::config::RobotPackage asciiPkg{};
    ASSERT_TRUE(robotcore::config::LoadRobotPackage(PathToUtf8(asciiPath), asciiPkg).ok);

    const char* prefixes[] = {"d\xE1\xBB\xAF_li\xE1\xBB\x87u_", "\xCE\xB4\xCE\xBF\xCE\xBA\xCE\xB9\xCE\xBC_",
                              "\xD1\x80\xD0\xBE\xD0\xB1\xD0\xBE\xD1\x82_", "astral_\xF0\x9F\xA4\x96_"};
    for (int i = 0; i < 100; ++i) {
        const auto p = root / std::filesystem::u8path(std::string(prefixes[i % 4]) + std::to_string(i)) /
                       std::filesystem::u8path("m\xC3\xA1y_" + std::to_string(i) + ".yaml");
        ASSERT_TRUE(WriteBytes(p, kValidYaml));
        robotcore::config::RobotPackage loaded{};
        const auto st = robotcore::config::LoadRobotPackage(PathToUtf8(p), loaded);
        ASSERT_TRUE(st.ok) << "iter " << i << ": " << st.message;
        ExpectPackagesIdentical(asciiPkg, loaded);
    }

    const auto badYamlPath = root / std::filesystem::u8path("l\xE1\xBB\x97i_yaml/bad.yaml");
    ASSERT_TRUE(WriteBytes(badYamlPath, "name: [unterminated\n"));
    auto sentinel = MakeSentinelPackage();
    EXPECT_EQ(robotcore::config::LoadRobotPackage(PathToUtf8(badYamlPath), sentinel).error, robotcore::config::LoadError::YAML);
    ExpectSentinelUnchanged(sentinel);
}

TEST(UnicodeLoaderR3Test, FuzzMalformedUtf8AndCorruptedYamlNeverCrash) {
    const auto root = UniqueScratchRoot("fuzz");
    const auto validFile = root / "valid.yaml";
    const auto fffdFile = root / std::filesystem::u8path("\xEF\xBF\xBD.yaml");
    ASSERT_TRUE(WriteBytes(validFile, kValidYaml));
    ASSERT_TRUE(WriteBytes(fffdFile, kValidYaml));
    robotcore::config::RobotPackage chk{};
    ASSERT_TRUE(robotcore::config::LoadRobotPackage(PathToUtf8(fffdFile), chk).ok);

    const std::string rootU8 = PathToUtf8(root);
    // 1) Overlong '/' between existing dir and existing valid.yaml; 2) truncated sequences at exact string end; 3) U+FFFD/WTF-8 bait
    const std::string deterministicBadPaths[] = {
        rootU8 + "\xC0\xAF" + "valid.yaml", rootU8 + "\xE0\x80\xAF" + "valid.yaml", rootU8 + "\xF0\x80\x80\xAF" + "valid.yaml",
        rootU8 + "/valid.yaml\xC3", rootU8 + "/valid.yaml\xE1\xBB", rootU8 + "/valid.yaml\xF0\x9F\xA4",
        rootU8 + "/\x80.yaml", rootU8 + "/\xED\xA0\x80.yaml", rootU8 + "/\xED\xBF\xBF.yaml",
        rootU8 + "/\xF4\x90\x80\x80.yaml", rootU8 + "/\xFF.yaml"
    };
    for (const auto& bad : deterministicBadPaths) {
        auto sentinel = MakeSentinelPackage();
        EXPECT_EQ(robotcore::config::LoadRobotPackage(bad, sentinel).error, robotcore::config::LoadError::IO);
        ExpectSentinelUnchanged(sentinel);
    }

    std::mt19937 rng(0xE401B8u);
    std::uniform_int_distribution<int> byteDist(0, 255), lenDist(1, 96);
    for (int iter = 0; iter < 2000; ++iter) {
        std::string raw(static_cast<std::size_t>(lenDist(rng)), '\0');
        for (char& c : raw) c = static_cast<char>(byteDist(rng));
        auto sentinel = MakeSentinelPackage();
        EXPECT_FALSE(robotcore::config::LoadRobotPackage(raw, sentinel).ok);
        ExpectSentinelUnchanged(sentinel);
        if (iter < 100) {
            const auto fuzzFile = root / std::filesystem::u8path("fuzz_vi\xE1\xBB\x87t_" + std::to_string(iter) + ".yaml");
            ASSERT_TRUE(WriteBytes(fuzzFile, raw));
            auto s2 = MakeSentinelPackage();
            if (!robotcore::config::LoadRobotPackage(PathToUtf8(fuzzFile), s2).ok) ExpectSentinelUnchanged(s2);
        }
    }
}

TEST(UnicodeLoaderR3Test, TimingUnicodeLoadLatency) {
    const auto vnPath = UniqueScratchRoot("timing") / std::filesystem::u8path("hi\xE1\xBB\x87u_n\xC4\x83ng_vi\xE1\xBB\x87t/robot.yaml");
    ASSERT_TRUE(WriteBytes(vnPath, kValidYaml));
    const std::string u8 = PathToUtf8(vnPath);
    std::vector<double> us(500);
    for (double& sample : us) {
        robotcore::config::RobotPackage pkg{};
        const auto t0 = std::chrono::steady_clock::now();
        const auto st = robotcore::config::LoadRobotPackage(u8, pkg);
        const auto t1 = std::chrono::steady_clock::now();
        ASSERT_TRUE(st.ok);
        sample = std::chrono::duration<double, std::micro>(t1 - t0).count();
    }
    std::sort(us.begin(), us.end());
    std::printf("[UNICODE_LOADER_US] count=%zu p50_us=%.1f p99_us=%.1f\n", us.size(), us[250], us[495]);
    EXPECT_LT(us[495], 50000.0);
}

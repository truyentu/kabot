#include <gtest/gtest.h>
#include "robotcore/config/RobotPackageLoader.hpp"
#include "robotcore/kinematics/ForwardKinematics.hpp"
#include "robotcore/rt/RtCycle.hpp"
#include "robotcore/safety/SafetyShield.hpp"
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <random>
#include <string>
#include <type_traits>
#include <vector>

namespace {
using robotcore::config::ExternalAxisKind;
using robotcore::config::LoadError;
using robotcore::config::LoadRobotPackage;
using robotcore::config::RobotPackage;
using robotcore::kinematics::DegToRad;
using robotcore::rt::RtCycle;
using robotcore::safety::MAX_EXTERNAL_AXES;
using robotcore::safety::MAX_JOINTS;
using robotcore::safety::MAX_ROBOT_JOINTS;
using robotcore::safety::SafetyConfig;
using robotcore::safety::SafetyInput;
using robotcore::safety::SafetyShield;
using robotcore::safety::Strictness;
using robotcore::safety::Verdict;
using robotcore::safety::ViolationCode;

static_assert(MAX_ROBOT_JOINTS == 6 && MAX_EXTERNAL_AXES == 5 && MAX_JOINTS == 11);
static_assert(sizeof(SafetyConfig) == 792, "SafetyConfig ABI size must remain 792 bytes");
static_assert(offsetof(SafetyConfig, num_joints) == 352);
static_assert(offsetof(SafetyConfig, num_external_axes) == 356);
static_assert(offsetof(SafetyConfig, cycle_ns) == 360);
static_assert(std::is_standard_layout_v<SafetyConfig> && std::is_trivially_copyable_v<SafetyConfig>);
static_assert(std::is_nothrow_move_assignable_v<RobotPackage>);

std::filesystem::path FixturePath(const char* name) {
    return std::filesystem::path(__FILE__).parent_path() / "fixtures" / name;
}

std::string ReadText(const std::filesystem::path& p) {
    std::ifstream in(p, std::ios::binary);
    return {std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
}

class TempYamlFile {
public:
    explicit TempYamlFile(const char* name) {
        std::random_device rd;
        for (int i = 0; i < 16; ++i) {
            const auto d = std::filesystem::temp_directory_path() /
                           ("b14-u1-" + std::to_string(rd()) + "-" + std::to_string(rd()));
            if (std::filesystem::create_directory(d)) { dir_ = d; path = d / name; return; }
        }
    }
    ~TempYamlFile() {
        std::error_code ec;
        if (!path.empty()) std::filesystem::remove(path, ec);
        if (!dir_.empty()) std::filesystem::remove(dir_, ec);
    }
    bool Write(const std::string& s) const {
        std::ofstream out(path, std::ios::binary);
        out << s;
        return out.good();
    }
    std::filesystem::path path;
private:
    std::filesystem::path dir_;
};

RobotPackage MakeSentinel() {
    RobotPackage p;
    p.kinematics.name = "sentinel_model";
    p.safety.num_joints = 4;
    p.safety.num_external_axes = 3;
    p.motion.has_jerk_limits = true;
    p.motion.all_max_jerk_rad_s3.fill(42.0);
    p.positioner_frame.configured = true;
    p.positioner_frame.base_xyz_mm = {9.0, 8.0, 7.0};
    return p;
}

void ExpectLoadFailurePreservesSentinel(const std::string& yaml, LoadError expected) {
    RobotPackage pkg = MakeSentinel();
    TempYamlFile f("invalid.yaml");
    ASSERT_TRUE(f.Write(yaml));
    const auto st = LoadRobotPackage(f.path.u8string(), pkg);
    EXPECT_FALSE(st.ok);
    EXPECT_EQ(st.error, expected) << st.message;
    EXPECT_EQ(pkg.kinematics.name, "sentinel_model");
    EXPECT_EQ(pkg.safety.num_joints, 4);
    EXPECT_EQ(pkg.safety.num_external_axes, 3);
    EXPECT_TRUE(pkg.motion.has_jerk_limits);
    EXPECT_DOUBLE_EQ(pkg.motion.all_max_jerk_rad_s3[10], 42.0);
    EXPECT_TRUE(pkg.positioner_frame.configured);
    EXPECT_DOUBLE_EQ(pkg.positioner_frame.base_xyz_mm[0], 9.0);
}

SafetyInput NonsingularPose8() {
    SafetyInput s{};
    s.estop_active = false;
    s.timestamp_ns = s.last_feedback_ns = s.command_ts_ns = 10000000ULL;
    s.current_q = {0.2, 0.35, -0.25, 0.15, 0.55, -0.1, 0.3, -0.5, 0.0, 0.0, 0.0};
    s.target_q = s.current_q;
    return s;
}

RtCommandV1 BaseCmd(uint32_t seq, uint64_t ts_ns) {
    RtCommandV1 c{};
    c.header = {RT_MAGIC_V1, RT_ABI_VERSION_V1, sizeof(RtCommandV1), 0};
    c.seq = seq; c.ts_ns = ts_ns; c.opcode = RT_OP_SETPOINT; c.override_pct = 1.0f;
    return c;
}

RtFeedbackV1 BaseFb(uint32_t seq, uint64_t ts_ns) {
    RtFeedbackV1 f{};
    f.header = {RT_MAGIC_V1, RT_ABI_VERSION_V1, sizeof(RtFeedbackV1), 0};
    f.seq = seq; f.ts_ns = ts_ns; f.status_flags = RT_STATUS_IDLE;
    f.safety.verdict = RT_VERDICT_ACCEPT;
    return f;
}
}  // namespace

TEST(M2Debt02Unit, LoadsValid8AxisAnd6AxisPackagesWithZeroFilledInactiveSlots) {
    RobotPackage pkg8;
    const auto st8 = LoadRobotPackage(FixturePath("robot_package_8axis_valid.yaml").u8string(), pkg8);
    ASSERT_TRUE(st8.ok) << st8.message;
    EXPECT_EQ(pkg8.kinematics.name, "ma2010_d500_8axis");
    EXPECT_EQ(pkg8.kinematics.num_joints, 6);
    EXPECT_EQ(pkg8.safety.num_joints, 8);
    EXPECT_EQ(pkg8.safety.num_external_axes, 2);
    ASSERT_EQ(pkg8.external_axes.size(), 2u);
    EXPECT_EQ(pkg8.external_axes[0].name, "E1");
    EXPECT_EQ(pkg8.external_axes[0].kind, ExternalAxisKind::ROTARY);
    EXPECT_NEAR(pkg8.external_axes[0].origin_xyz_mm[2], 380.0, 1e-12);
    EXPECT_NEAR(pkg8.external_axes[0].axis[1], -1.0, 1e-12);
    EXPECT_NEAR(pkg8.external_axes[0].q_max_rad, DegToRad(135.0), 1e-12);
    EXPECT_NEAR(pkg8.safety.q_max[6], DegToRad(135.0), 1e-12);
    EXPECT_NEAR(pkg8.safety.qd_max[6], DegToRad(80.0), 1e-12);
    EXPECT_NEAR(pkg8.safety.qdd_max[6], DegToRad(240.0), 1e-12);
    EXPECT_EQ(pkg8.external_axes[1].name, "E2");
    EXPECT_NEAR(pkg8.safety.q_min[7], DegToRad(-200.0), 1e-12);
    EXPECT_NEAR(pkg8.safety.qd_max[7], DegToRad(160.0), 1e-12);
    EXPECT_TRUE(pkg8.positioner_frame.configured);
    EXPECT_NEAR(pkg8.positioner_frame.base_xyz_mm[0], 1500.0, 1e-12);
    EXPECT_NEAR(pkg8.positioner_frame.faceplate_xyz_mm[2], 150.0, 1e-12);
    EXPECT_TRUE(pkg8.motion.has_jerk_limits);
    EXPECT_NEAR(pkg8.motion.all_max_jerk_rad_s3[6], DegToRad(1200.0), 1e-12);
    EXPECT_NEAR(pkg8.motion.all_max_jerk_rad_s3[7], DegToRad(2400.0), 1e-12);
    for (int i = 8; i < MAX_JOINTS; ++i) {
        EXPECT_DOUBLE_EQ(pkg8.safety.q_min[i], 0.0);
        EXPECT_DOUBLE_EQ(pkg8.safety.q_max[i], 0.0);
        EXPECT_DOUBLE_EQ(pkg8.safety.qd_max[i], 0.0);
        EXPECT_DOUBLE_EQ(pkg8.safety.qdd_max[i], 0.0);
        EXPECT_DOUBLE_EQ(pkg8.motion.all_max_jerk_rad_s3[i], 0.0);
    }
    robotcore::kinematics::FkTransform tf{};
    std::array<double, 6> q6{};
    EXPECT_TRUE(robotcore::kinematics::ComputeForwardKinematics(
        pkg8.kinematics, q6, pkg8.safety.tcp_xyz_mm, pkg8.safety.tcp_rpy_rad, tf));

    RobotPackage pkg6 = MakeSentinel();
    ASSERT_TRUE(LoadRobotPackage(FixturePath("robot_package_valid.yaml").u8string(), pkg6).ok);
    EXPECT_EQ(pkg6.safety.num_joints, 6);
    EXPECT_EQ(pkg6.safety.num_external_axes, 0);
    EXPECT_TRUE(pkg6.external_axes.empty());
    EXPECT_FALSE(pkg6.positioner_frame.configured);
    for (int i = 0; i < 6; ++i) EXPECT_DOUBLE_EQ(pkg6.motion.all_max_jerk_rad_s3[i], pkg6.motion.max_jerk_rad_s3[i]);
    for (int i = 6; i < MAX_JOINTS; ++i) EXPECT_DOUBLE_EQ(pkg6.motion.all_max_jerk_rad_s3[i], 0.0);
}

TEST(M2Debt02Unit, LoaderValidatesCountsTypesUnitsJerkAndPreservesSentinel) {
    const std::string base = ReadText(FixturePath("robot_package_8axis_valid.yaml"));
    auto repl = [&](const std::string& from, const std::string& to) {
        std::string s = base;
        const auto p = s.find(from);
        EXPECT_NE(p, std::string::npos);
        if (p != std::string::npos) s.replace(p, from.size(), to);
        return s;
    };
    ExpectLoadFailurePreservesSentinel(repl("type: rotary", "type: prismatic"), LoadError::UNSUPPORTED);
    ExpectLoadFailurePreservesSentinel(repl("type: rotary", "type: linear"), LoadError::UNSUPPORTED);
    ExpectLoadFailurePreservesSentinel(repl("axis: [0, -1, 0]", "axis: [0, -2, 0]"), LoadError::INVALID_VALUE);
    ExpectLoadFailurePreservesSentinel(repl("axis: [0, -1, 0]", "axis: [0, 0, 0]"), LoadError::INVALID_VALUE);
    ExpectLoadFailurePreservesSentinel(repl("name: E1", "name: j1"), LoadError::INVALID_VALUE);
    ExpectLoadFailurePreservesSentinel(repl("name: E2", "name: E1"), LoadError::INVALID_VALUE);
    ExpectLoadFailurePreservesSentinel(repl("home_deg: 0", "home_deg: 140"), LoadError::INVALID_VALUE);
    ExpectLoadFailurePreservesSentinel(repl("home_deg: 0", "home_deg: \"0\""), LoadError::INVALID_VALUE);
    ExpectLoadFailurePreservesSentinel(repl(", max_jerk_deg_s3: 1200", ""), LoadError::MISSING_FIELD);
    ExpectLoadFailurePreservesSentinel(repl("base_xyz_mm: [1500, 0, 0]", "base_xyz_mm: [1500, .nan, 0]"), LoadError::INVALID_VALUE);
    ExpectLoadFailurePreservesSentinel(repl("max_velocity_deg_s: 80", "max_velocity_deg_s: 1e-323"), LoadError::INVALID_VALUE);
    ExpectLoadFailurePreservesSentinel(repl("max_velocity_deg_s: 80", "max_velocity_deg_s: \"80\""), LoadError::INVALID_VALUE);
    ExpectLoadFailurePreservesSentinel(ReadText(FixturePath("robot_package_valid.yaml")) + "\nexternal_axes: ~\n", LoadError::INVALID_VALUE);

    const std::string one_ext =
        "    - name: E_EXTRA\n      type: rotary\n      axis: [0, 0, 1]\n"
        "      limits: {q_min_deg: -90, q_max_deg: 90, max_velocity_deg_s: 60, max_acceleration_deg_s2: 180, max_jerk_deg_s3: 900}\n";
    // 2 + 3 = 5 external axes (total 11 joints) succeeds; 2 + 4 = 6 external axes (12 joints) fails closed.
    {
        std::string s11 = base;
        const auto p = s11.find("# Synthetic 8-axis");
        ASSERT_NE(p, std::string::npos);
        std::string three;
        for (int k = 3; k <= 5; ++k) {
            std::string item = one_ext;
            item.replace(item.find("E_EXTRA"), 7, "E" + std::to_string(k));
            three += item;
        }
        s11.insert(p, three);
        TempYamlFile f11("ok11.yaml");
        ASSERT_TRUE(f11.Write(s11));
        RobotPackage pkg11;
        ASSERT_TRUE(LoadRobotPackage(f11.path.u8string(), pkg11).ok);
        EXPECT_EQ(pkg11.safety.num_joints, 11);
        EXPECT_EQ(pkg11.safety.num_external_axes, 5);

        std::string s12 = s11;
        std::string sixth = one_ext;
        sixth.replace(sixth.find("E_EXTRA"), 7, "E6");
        s12.insert(s12.find("# Synthetic 8-axis"), sixth);
        ExpectLoadFailurePreservesSentinel(s12, LoadError::INVALID_VALUE);
    }
}

TEST(M2Debt02Unit, SafetyShieldEnforcesExternalAxisLimitsGeometryAndZeroInactiveSlots) {
    RobotPackage pkg8;
    ASSERT_TRUE(LoadRobotPackage(FixturePath("robot_package_8axis_valid.yaml").u8string(), pkg8).ok);
    SafetyShield shield(pkg8.safety);
    const SafetyInput ok = NonsingularPose8();
    ASSERT_EQ(shield.Verify(ok).verdict, Verdict::ACCEPT);

    // Every non-zero inactive slot (8, 9, 10) across all 4 input arrays must fail closed with INVALID_INPUT.
    for (int slot = 8; slot < MAX_JOINTS; ++slot) {
        for (int arr = 0; arr < 4; ++arr) {
            SafetyInput bad = ok;
            std::array<double, MAX_JOINTS>* ptrs[] = {&bad.target_q, &bad.target_qd, &bad.current_q, &bad.current_qd};
            (*ptrs[arr])[slot] = (arr % 2 == 0) ? 1e-9 : -1e-9;
            const auto v = shield.Verify(bad);
            EXPECT_EQ(v.verdict, Verdict::REJECT) << "slot=" << slot << " arr=" << arr;
            EXPECT_EQ(v.primary_violation, ViolationCode::INVALID_INPUT);
        }
    }

    // External axis E1 (index 6) and E2 (index 7) position/velocity/acceleration checks.
    {
        SafetyInput pos_bad = ok;
        pos_bad.target_q[6] = DegToRad(140.0);
        const auto hr = shield.Verify(pos_bad);
        EXPECT_EQ(hr.verdict, Verdict::REJECT);
        EXPECT_EQ(hr.primary_violation, ViolationCode::JOINT_POS_LIMIT);

        SafetyConfig soft = pkg8.safety;
        soft.strictness = Strictness::MIXED;
        soft.check_velocity = soft.check_acceleration = false;
        const auto cl = SafetyShield(soft).Verify(pos_bad);
        EXPECT_EQ(cl.verdict, Verdict::CLAMP);
        EXPECT_NEAR(cl.clamped_q[6], DegToRad(135.0), 1e-12);
        for (int i = 8; i < MAX_JOINTS; ++i) EXPECT_DOUBLE_EQ(cl.clamped_q[i], 0.0);

        SafetyInput acc_bad = ok;
        acc_bad.target_q[7] = acc_bad.current_q[7] + 0.05;
        const auto ar = shield.Verify(acc_bad);
        EXPECT_EQ(ar.verdict, Verdict::REJECT);
        EXPECT_TRUE(ar.primary_violation == ViolationCode::JOINT_VEL_LIMIT ||
                    ar.primary_violation == ViolationCode::JOINT_ACC_LIMIT);
    }

    // Mismatched num_joints vs 6 + num_external_axes or NaN in inactive config slot fails closed INVALID_CONFIG.
    {
        SafetyConfig bad_cfg = pkg8.safety;
        bad_cfg.num_external_axes = 1;  // num_joints=8 != 6+1
        EXPECT_EQ(SafetyShield(bad_cfg).Verify(ok).primary_violation, ViolationCode::INVALID_CONFIG);
        bad_cfg = pkg8.safety;
        bad_cfg.num_external_axes = -1;
        EXPECT_EQ(SafetyShield(bad_cfg).Verify(ok).primary_violation, ViolationCode::INVALID_CONFIG);
        for (int fld = 0; fld < 4; ++fld) {
            bad_cfg = pkg8.safety;
            std::array<double, MAX_JOINTS>* cfgs[] = {&bad_cfg.q_min, &bad_cfg.q_max, &bad_cfg.qd_max, &bad_cfg.qdd_max};
            (*cfgs[fld])[9] = std::numeric_limits<double>::quiet_NaN();
            EXPECT_EQ(SafetyShield(bad_cfg).Verify(ok).primary_violation, ViolationCode::INVALID_CONFIG);
        }
        SafetyInput neg_zero = ok;
        neg_zero.target_q[8] = -0.0;
        EXPECT_EQ(shield.Verify(neg_zero).verdict, Verdict::ACCEPT);
    }
}

TEST(M2Debt02Unit, RtCycleRejectsNonZeroInactiveCommandAndFeedbackAcrossAllModes) {
    RobotPackage pkg8;
    ASSERT_TRUE(LoadRobotPackage(FixturePath("robot_package_8axis_valid.yaml").u8string(), pkg8).ok);
    const SafetyInput pose = NonsingularPose8();
    const uint64_t t0 = 1000000000ULL;

    RtFeedbackV1 fb = BaseFb(1u, t0);
    RtCommandV1 cmd = BaseCmd(1u, t0);
    for (int i = 0; i < 8; ++i) { fb.q[i] = pose.current_q[i]; cmd.q[i] = pose.target_q[i]; }

    {
        RtCycle cycle(pkg8.safety);
        const auto ok = cycle.Prepare(cmd, fb, t0);
        ASSERT_TRUE(ok.publish);
        EXPECT_EQ(ok.safety.verdict, RT_VERDICT_ACCEPT);
        for (int i = 8; i < RT_MAX_JOINTS; ++i) {
            EXPECT_DOUBLE_EQ(ok.command.q[i], 0.0);
            EXPECT_DOUBLE_EQ(ok.command.qd[i], 0.0);
        }
    }

    // Non-zero inactive command slot (q or qd) must reject even when override_pct == 0 or opcode == RT_OP_HOLD.
    for (int mode = 0; mode < 4; ++mode) {
        RtCycle cycle(pkg8.safety);
        RtCommandV1 bad_cmd = cmd;
        if (mode == 1) bad_cmd.override_pct = 0.0f;
        if (mode == 2) bad_cmd.opcode = RT_OP_HOLD;
        if (mode == 3) bad_cmd.qd[9] = -0.15; else bad_cmd.q[9] = 0.25;
        const auto r = cycle.Prepare(bad_cmd, fb, t0);
        ASSERT_TRUE(r.publish);
        EXPECT_EQ(r.safety.verdict, RT_VERDICT_REJECT) << "mode=" << mode;
        EXPECT_EQ(r.safety.violation_code, RT_V_INVALID_INPUT);
        EXPECT_EQ(r.command.opcode, RT_OP_HOLD);
        for (int i = 8; i < RT_MAX_JOINTS; ++i) {
            EXPECT_DOUBLE_EQ(r.command.q[i], 0.0);
            EXPECT_DOUBLE_EQ(r.command.qd[i], 0.0);
        }
    }

    // Non-zero inactive feedback slot (q or qd) rejects without publishing.
    for (int which = 0; which < 2; ++which) {
        RtCycle cycle(pkg8.safety);
        RtFeedbackV1 bad_fb = fb;
        if (which == 0) bad_fb.q[10] = -0.01; else bad_fb.qd[10] = 0.01;
        const auto r = cycle.Prepare(cmd, bad_fb, t0);
        EXPECT_FALSE(r.publish);
        EXPECT_EQ(r.safety.verdict, RT_VERDICT_REJECT);
        EXPECT_EQ(r.safety.violation_code, RT_V_INVALID_INPUT);
    }
}

TEST(M2Debt02Property, MultiAxis6To11BoundsAndInactiveZeroInvariants) {
    RobotPackage pkg8;
    ASSERT_TRUE(LoadRobotPackage(FixturePath("robot_package_8axis_valid.yaml").u8string(), pkg8).ok);
    const SafetyInput ref = NonsingularPose8();
    uint32_t seed = 20261125u;
    auto next_u = [&]() { seed = 1664525u * seed + 1013904223u; return static_cast<double>(seed) / UINT32_MAX; };

    for (int m = 0; m <= MAX_EXTERNAL_AXES; ++m) {
        SafetyConfig cfg = pkg8.safety;
        cfg.strictness = Strictness::MIXED;
        cfg.check_cartesian = cfg.check_singularity = cfg.check_process = true;
        cfg.num_external_axes = m;
        cfg.num_joints = 6 + m;
        for (int i = 6; i < cfg.num_joints; ++i) {
            cfg.q_min[i] = -2.0; cfg.q_max[i] = 2.0; cfg.qd_max[i] = 1.5; cfg.qdd_max[i] = 8.0;
        }
        for (int i = cfg.num_joints; i < MAX_JOINTS; ++i) {
            cfg.q_min[i] = cfg.q_max[i] = cfg.qd_max[i] = cfg.qdd_max[i] = 0.0;
        }
        SafetyShield shield(cfg);
        for (int trial = 0; trial < 200; ++trial) {
            SafetyInput in = ref;
            for (int i = 6; i < cfg.num_joints; ++i) {
                in.current_q[i] = (next_u() - 0.5) * 2.0;
                in.target_q[i] = in.current_q[i] + (next_u() - 0.5) * 0.1;
            }
            for (int i = cfg.num_joints; i < MAX_JOINTS; ++i) {
                in.current_q[i] = in.target_q[i] = in.current_qd[i] = in.target_qd[i] = 0.0;
            }
            const auto v = shield.Verify(in);
            ASSERT_NE(v.verdict, Verdict::REJECT);
            for (int i = 0; i < cfg.num_joints; ++i) {
                EXPECT_GE(v.clamped_q[i], cfg.q_min[i]);
                EXPECT_LE(v.clamped_q[i], cfg.q_max[i]);
                EXPECT_LE(std::abs(v.clamped_qd[i]), cfg.qd_max[i] + 1e-12);
            }
            for (int i = cfg.num_joints; i < MAX_JOINTS; ++i) {
                EXPECT_DOUBLE_EQ(v.clamped_q[i], 0.0);
                EXPECT_DOUBLE_EQ(v.clamped_qd[i], 0.0);
            }
            if (cfg.num_joints < MAX_JOINTS) {
                SafetyInput dirty = in;
                dirty.target_q[cfg.num_joints] = 1e-6;
                const auto vr = shield.Verify(dirty);
                EXPECT_EQ(vr.verdict, Verdict::REJECT);
                EXPECT_EQ(vr.primary_violation, ViolationCode::INVALID_INPUT);
            }
        }
    }
}

TEST(M2Debt02Fuzz, TenThousandAdversarialMultiAxisConfigsAndInputsNeverCrash) {
    RobotPackage pkg8;
    ASSERT_TRUE(LoadRobotPackage(FixturePath("robot_package_8axis_valid.yaml").u8string(), pkg8).ok);
    uint64_t state = 0xB1401DCAFEBABE01ULL;
    auto rng = [&]() { state ^= state >> 12; state ^= state << 25; state ^= state >> 27; return state * 2685821657736338717ULL; };

    for (int n = 0; n < 10000; ++n) {
        SafetyConfig cfg = pkg8.safety;
        cfg.num_joints = static_cast<int>(rng() % 14ULL) - 1;
        cfg.num_external_axes = static_cast<int>(rng() % 9ULL) - 1;
        SafetyInput in = NonsingularPose8();
        for (int i = 0; i < MAX_JOINTS; ++i) {
            if ((rng() & 7ULL) == 0ULL) {
                const uint64_t bits = rng();
                std::memcpy(&in.target_q[i], &bits, sizeof(double));
            }
        }
        const auto v = SafetyShield(cfg).Verify(in);
        EXPECT_TRUE(v.verdict == Verdict::ACCEPT || v.verdict == Verdict::CLAMP || v.verdict == Verdict::REJECT);
        if (v.verdict == Verdict::REJECT) {
            for (int i = 0; i < MAX_JOINTS; ++i) {
                EXPECT_DOUBLE_EQ(v.clamped_q[i], 0.0);
                EXPECT_DOUBLE_EQ(v.clamped_qd[i], 0.0);
            }
        }
    }
}

TEST(M2Debt02Timing, EightAxisFullGeometryShieldVerifyUnder50UsP99) {
    RobotPackage pkg8;
    ASSERT_TRUE(LoadRobotPackage(FixturePath("robot_package_8axis_valid.yaml").u8string(), pkg8).ok);
    SafetyShield shield(pkg8.safety);
    SafetyInput s = NonsingularPose8();
    std::vector<int64_t> ns;
    ns.reserve(100000);
    uint32_t accepted = 0;
    for (int n = 0; n < 100000; ++n) {
        const double d = static_cast<double>(n & 15) * 1e-4;
        s.current_q[6] = s.target_q[6] = 0.3 + d;
        s.current_q[7] = s.target_q[7] = -0.5 - d;
        const auto t0 = std::chrono::steady_clock::now();
        const auto v = shield.Verify(s);
        const auto t1 = std::chrono::steady_clock::now();
        accepted += (v.verdict == Verdict::ACCEPT) ? 1u : 0u;
        ns.push_back(std::chrono::duration_cast<std::chrono::nanoseconds>(t1 - t0).count());
    }
    ASSERT_EQ(accepted, 100000u);
    std::sort(ns.begin(), ns.end());
    std::cout << "SHIELD_8AXIS_NS p50=" << ns[50000] << " p99=" << ns[99000]
              << " p999=" << ns[99900] << " max=" << ns.back() << std::endl;
    EXPECT_LT(ns[50000], 10000);
    EXPECT_LT(ns[99000], 50000);
}

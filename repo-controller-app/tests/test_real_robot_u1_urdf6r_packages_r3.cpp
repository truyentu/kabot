// R3 4-Group Verification (Unit / Property / Fuzz / Timing) for REAL-ROBOT-U1:
// 6R urdf_ndof package-level support across MotionSimRunner, JobManager, ContinuousMotionExecutor,
// WeldPathConfigPlanner, WeldWorkflowCoordinator/IPC, plus 3 normalized real robot packages
// (yaskawa_ma2010, kuka_kr10r1420, yaskawa_gp110) and generic_6axis_e2 non-regression.
#include "robotcontroller/ipc/ControllerDaemonHost.hpp"
#include "robotcontroller/jobs/ContinuousMotionExecutor.hpp"
#include "robotcontroller/jobs/JobManager.hpp"
#include "robotcontroller/jobs/MotionSimRunner.hpp"
#include "robotcontroller/planning/NdofCellSupport.hpp"
#include "robotcontroller/planning/ToolCatalogRegistry.hpp"
#include "robotcontroller/planning/WeldPathConfigPlanner.hpp"
#include <gtest/gtest.h>
#include <robotcore/config/RobotPackageLoader.hpp>
#include <robotcore/kinematics/AnalyticalPieperIK.hpp>
#include <robotcore/kinematics/ForwardKinematics.hpp>
#include <robotcore/safety/SafetyShield.hpp>
#include <algorithm>
#include <array>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <random>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

namespace {
using namespace robotcontroller::dataplane;
using namespace robotcontroller::ipc;
using namespace robotcontroller::jobs;
using namespace robotcontroller::planning;
using robotcore::config::LoadRobotPackage;
using robotcore::config::RobotPackage;
using robotcore::kinematics::FkTransform;
using robotcore::kinematics::IKSolverType;
using robotcore::kinematics::KinematicFamily;
using robotcore::kinematics::PieperIkSolutionSet;
using robotcore::safety::SafetyShield;
using robotcore::trajectory::CartesianPose;

constexpr std::array<const char*, 3> kRealRobotIds = {
    "yaskawa_ma2010", "kuka_kr10r1420", "yaskawa_gp110"};

std::atomic<uint64_t> g_rru1_seq{1ULL};

std::filesystem::path RealRobotsDir() {
    return std::filesystem::path(ROBOTCONTROLLER_FIXTURE_DIR).parent_path().parent_path() / "config" / "robots";
}

std::filesystem::path MakeScratch(const char* tag) {
    return std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) /
           ("rru1_" + std::string(tag) + "_" + std::to_string(DefaultMonotonicNowNs()) + "_" +
            std::to_string(g_rru1_seq.fetch_add(1ULL)));
}

std::array<double, 4> FkToQuatWxyz(const FkTransform& fk) {
    const double r00 = fk[0], r01 = fk[1], r02 = fk[2];
    const double r10 = fk[4], r11 = fk[5], r12 = fk[6];
    const double r20 = fk[8], r21 = fk[9], r22 = fk[10];
    const double tr = r00 + r11 + r22;
    double w = 1.0, x = 0.0, y = 0.0, z = 0.0;
    if (tr > 0.0) {
        const double s = std::sqrt(tr + 1.0) * 2.0;
        w = 0.25 * s; x = (r21 - r12) / s; y = (r02 - r20) / s; z = (r10 - r01) / s;
    } else if (r00 > r11 && r00 > r22) {
        const double s = std::sqrt(1.0 + r00 - r11 - r22) * 2.0;
        w = (r21 - r12) / s; x = 0.25 * s; y = (r01 + r10) / s; z = (r02 + r20) / s;
    } else if (r11 > r22) {
        const double s = std::sqrt(1.0 + r11 - r00 - r22) * 2.0;
        w = (r02 - r20) / s; x = (r01 + r10) / s; y = 0.25 * s; z = (r12 + r21) / s;
    } else {
        const double s = std::sqrt(1.0 + r22 - r00 - r11) * 2.0;
        w = (r10 - r01) / s; x = (r02 + r20) / s; y = (r12 + r21) / s; z = 0.25 * s;
    }
    const double inv = 1.0 / std::sqrt(w * w + x * x + y * y + z * z);
    return {w * inv, x * inv, y * inv, z * inv};
}

CartesianPose FkToCartesianPose(const FkTransform& fk) {
    CartesianPose cp{};
    cp.xyz_mm = {fk[3], fk[7], fk[11]};
    cp.quat_wxyz = FkToQuatWxyz(fk);
    return cp;
}

std::array<double, 6> PackageHome6(const RobotPackage& pkg) {
    const auto h11 = BuildPackageHomeJoints11(pkg);
    return {h11[0], h11[1], h11[2], h11[3], h11[4], h11[5]};
}

ToolFrameSnapshot CertifiedToolOf(const RobotPackage& pkg) {
    ToolFrameSnapshot t{};
    t.tcp_id = "welding_torch";
    t.frame_id = "base";
    t.tcp_xyz_mm = pkg.safety.tcp_xyz_mm;
    t.tcp_rpy_rad = pkg.safety.tcp_rpy_rad;
    return t;
}

// Compact FIPS 180-4 SHA-256 for verifying ROBOT_MESHES_SHA256.txt without external crypto deps.
std::string Sha256Hex(const std::vector<uint8_t>& msg) {
    static constexpr uint32_t kK[64] = {
        0x428a2f98u, 0x71374491u, 0xb5c0fbcfu, 0xe9b5dba5u, 0x3956c25bu, 0x59f111f1u, 0x923f82a4u, 0xab1c5ed5u,
        0xd807aa98u, 0x12835b01u, 0x243185beu, 0x550c7dc3u, 0x72be5d74u, 0x80deb1feu, 0x9bdc06a7u, 0xc19bf174u,
        0xe49b69c1u, 0xefbe4786u, 0x0fc19dc6u, 0x240ca1ccu, 0x2de92c6fu, 0x4a7484aau, 0x5cb0a9dcu, 0x76f988dau,
        0x983e5152u, 0xa831c66du, 0xb00327c8u, 0xbf597fc7u, 0xc6e00bf3u, 0xd5a79147u, 0x06ca6351u, 0x14292967u,
        0x27b70a85u, 0x2e1b2138u, 0x4d2c6dfcu, 0x53380d13u, 0x650a7354u, 0x766a0abbu, 0x81c2c92eu, 0x92722c85u,
        0xa2bfe8a1u, 0xa81a664bu, 0xc24b8b70u, 0xc76c51a3u, 0xd192e819u, 0xd6990624u, 0xf40e3585u, 0x106aa070u,
        0x19a4c116u, 0x1e376c08u, 0x2748774cu, 0x34b0bcb5u, 0x391c0cb3u, 0x4ed8aa4au, 0x5b9cca4fu, 0x682e6ff3u,
        0x748f82eeu, 0x78a5636fu, 0x84c87814u, 0x8cc70208u, 0x90befffau, 0xa4506cebu, 0xbef9a3f7u, 0xc67178f2u
    };
    auto rotr = [](uint32_t x, uint32_t n) noexcept -> uint32_t { return (x >> n) | (x << (32u - n)); };
    uint32_t h[8] = {0x6a09e667u, 0xbb67ae85u, 0x3c6ef372u, 0xa54ff53au,
                     0x510e527fu, 0x9b05688cu, 0x1f83d9abu, 0x5be0cd19u};
    std::vector<uint8_t> buf = msg;
    const uint64_t bit_len = static_cast<uint64_t>(msg.size()) * 8ULL;
    buf.push_back(0x80u);
    while ((buf.size() % 64u) != 56u) buf.push_back(0u);
    for (int i = 7; i >= 0; --i) buf.push_back(static_cast<uint8_t>((bit_len >> (i * 8)) & 0xFFu));

    for (std::size_t off = 0; off < buf.size(); off += 64u) {
        uint32_t w[64]{};
        for (int i = 0; i < 16; ++i) {
            const std::size_t p = off + static_cast<std::size_t>(i) * 4u;
            w[i] = (static_cast<uint32_t>(buf[p]) << 24u) | (static_cast<uint32_t>(buf[p + 1u]) << 16u) |
                   (static_cast<uint32_t>(buf[p + 2u]) << 8u) | static_cast<uint32_t>(buf[p + 3u]);
        }
        for (int i = 16; i < 64; ++i) {
            const uint32_t s0 = rotr(w[i - 15], 7u) ^ rotr(w[i - 15], 18u) ^ (w[i - 15] >> 3u);
            const uint32_t s1 = rotr(w[i - 2], 17u) ^ rotr(w[i - 2], 19u) ^ (w[i - 2] >> 10u);
            w[i] = w[i - 16] + s0 + w[i - 7] + s1;
        }
        uint32_t a = h[0], b = h[1], c = h[2], d = h[3], e = h[4], f = h[5], g = h[6], hh = h[7];
        for (int i = 0; i < 64; ++i) {
            const uint32_t S1 = rotr(e, 6u) ^ rotr(e, 11u) ^ rotr(e, 25u);
            const uint32_t ch = (e & f) ^ ((~e) & g);
            const uint32_t t1 = hh + S1 + ch + kK[i] + w[i];
            const uint32_t S0 = rotr(a, 2u) ^ rotr(a, 13u) ^ rotr(a, 22u);
            const uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
            const uint32_t t2 = S0 + maj;
            hh = g; g = f; f = e; e = d + t1; d = c; c = b; b = a; a = t1 + t2;
        }
        h[0] += a; h[1] += b; h[2] += c; h[3] += d; h[4] += e; h[5] += f; h[6] += g; h[7] += hh;
    }
    std::ostringstream oss;
    oss << std::hex << std::setfill('0');
    for (uint32_t v : h) oss << std::setw(8) << v;
    return oss.str();
}

std::vector<uint8_t> ReadAllBytes(const std::filesystem::path& p) {
    std::ifstream ifs(p, std::ios::binary | std::ios::ate);
    if (!ifs.is_open()) return {};
    const auto sz = ifs.tellg();
    if (sz < 0) return {};
    std::vector<uint8_t> out(static_cast<std::size_t>(sz));
    ifs.seekg(0, std::ios::beg);
    if (!out.empty()) ifs.read(reinterpret_cast<char*>(out.data()), sz);
    return out;
}

std::string ReadAllText(const std::filesystem::path& p) {
    std::ifstream ifs(p, std::ios::binary);
    std::ostringstream oss;
    oss << ifs.rdbuf();
    return oss.str();
}

struct StlSummary {
    uint32_t tri_count = 0;
    std::size_t byte_size = 0;
    bool header_not_solid = false;
    bool finite_verts = false;
    bool non_degenerate_tris = false;
    bool unit_normals = false;
    std::array<float, 3> bb_min{}, bb_max{};
};

bool InspectBinaryStl(const std::filesystem::path& p, StlSummary& out) {
    const auto bytes = ReadAllBytes(p);
    if (bytes.size() < 84u || bytes.size() > 16u * 1024u * 1024u) return false;
    uint32_t n = 0;
    std::memcpy(&n, bytes.data() + 80u, sizeof(uint32_t));
    if (n < 1u || n > 65536u) return false;
    if (bytes.size() != 84u + static_cast<std::size_t>(n) * 50u) return false;
    std::string hdr(reinterpret_cast<const char*>(bytes.data()), 80u);
    std::size_t pos = 0;
    while (pos < hdr.size() && std::isspace(static_cast<unsigned char>(hdr[pos]))) ++pos;
    std::string prefix = hdr.substr(pos, 5u);
    for (char& ch : prefix) ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
    out.header_not_solid = (prefix != "solid");
    out.tri_count = n;
    out.byte_size = bytes.size();
    out.bb_min = {std::numeric_limits<float>::infinity(), std::numeric_limits<float>::infinity(), std::numeric_limits<float>::infinity()};
    out.bb_max = {-std::numeric_limits<float>::infinity(), -std::numeric_limits<float>::infinity(), -std::numeric_limits<float>::infinity()};
    out.finite_verts = true;
    out.non_degenerate_tris = true;
    out.unit_normals = true;
    for (uint32_t i = 0; i < n; ++i) {
        const std::size_t base = 84u + static_cast<std::size_t>(i) * 50u;
        float vals[12]{};
        std::memcpy(vals, bytes.data() + base, sizeof(vals));
        for (int k = 0; k < 12; ++k) {
            if (!std::isfinite(vals[k])) { out.finite_verts = false; return false; }
        }
        const double nn = std::hypot(static_cast<double>(vals[0]),
                                     std::hypot(static_cast<double>(vals[1]), static_cast<double>(vals[2])));
        if (!std::isfinite(nn) || std::fabs(nn - 1.0) >= 1.0e-3) out.unit_normals = false;
        const double e1x = static_cast<double>(vals[6]) - static_cast<double>(vals[3]);
        const double e1y = static_cast<double>(vals[7]) - static_cast<double>(vals[4]);
        const double e1z = static_cast<double>(vals[8]) - static_cast<double>(vals[5]);
        const double e2x = static_cast<double>(vals[9]) - static_cast<double>(vals[3]);
        const double e2y = static_cast<double>(vals[10]) - static_cast<double>(vals[4]);
        const double e2z = static_cast<double>(vals[11]) - static_cast<double>(vals[5]);
        const double cx = e1y * e2z - e1z * e2y;
        const double cy = e1z * e2x - e1x * e2z;
        const double cz = e1x * e2y - e1y * e2x;
        const double cn = std::hypot(cx, std::hypot(cy, cz));
        if (!std::isfinite(cn) || cn <= 1.0e-10) out.non_degenerate_tris = false;
        else if (std::isfinite(nn) && nn > 1.0e-6) {
            const double dot = (static_cast<double>(vals[0]) * cx + static_cast<double>(vals[1]) * cy + static_cast<double>(vals[2]) * cz) / (nn * cn);
            if (!std::isfinite(dot) || dot < 0.99) out.unit_normals = false;
        }
        for (int v = 0; v < 3; ++v) {
            for (int c = 0; c < 3; ++c) {
                const float x = vals[3 + v * 3 + c];
                out.bb_min[static_cast<std::size_t>(c)] = std::min(out.bb_min[static_cast<std::size_t>(c)], x);
                out.bb_max[static_cast<std::size_t>(c)] = std::max(out.bb_max[static_cast<std::size_t>(c)], x);
            }
        }
    }
    return true;
}

nlohmann::json SendIpc(zmq::socket_t& req, const std::string& type, const std::string& cid, int64_t& ts,
                       nlohmann::json payload = nlohmann::json::object()) {
    const std::string raw = nlohmann::json{
        {"schema_version", "ipc/1.0"}, {"type", type}, {"correlation_id", cid}, {"ts_ms", ts++},
        {"payload", std::move(payload)}}.dump();
    req.send(zmq::buffer(raw), zmq::send_flags::none);
    zmq::message_t rep;
    EXPECT_TRUE(req.recv(rep, zmq::recv_flags::none).has_value());
    return nlohmann::json::parse(rep.to_string(), nullptr, false);
}

// ============================================================================
// GROUP 1: UNIT — Packages, Kinematics, 21 Binary STLs, SHA-256, Notices, Fail-Closed
// ============================================================================
TEST(RealRobotU1PackagesR3, Unit_PackagesKinematicsMeshesSha256NoticesAndFailClosed) {
    // Self-check SHA-256 implementation against NIST FIPS 180-4 vector ("abc").
    EXPECT_EQ(Sha256Hex({'a', 'b', 'c'}), "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");

    const auto robots_dir = RealRobotsDir();
    ASSERT_TRUE(std::filesystem::exists(robots_dir)) << robots_dir;

    // Catalog scan discovers all 3 normalized packages with zero errors.
    ToolCatalogRegistry reg(robots_dir, MakeScratch("cat") / "tools");
    std::vector<RobotCatalogEntry> catalog;
    ASSERT_EQ(reg.ScanRobotCatalog(catalog), CatalogStatus::OK);
    ASSERT_EQ(catalog.size(), 3u);
    for (const char* id : kRealRobotIds) {
        const auto it = std::find_if(catalog.begin(), catalog.end(),
                                     [&](const RobotCatalogEntry& e) { return e.model_id == id; });
        ASSERT_NE(it, catalog.end()) << "Missing catalog entry: " << id;
        EXPECT_EQ(it->num_joints, 6);
        EXPECT_EQ(it->arm_dof, 6);
        EXPECT_EQ(it->num_external_axes, 0);
        EXPECT_EQ(it->joint_kind_mask11, 0u);
    }

    // Load and validate each real robot package + exact URDF parameters + fail-closed J5=0 singularity.
    for (const char* id : kRealRobotIds) {
        RobotPackage pkg{};
        const auto ls = LoadRobotPackage((robots_dir / (std::string(id) + ".yaml")).string(), pkg);
        ASSERT_TRUE(ls.ok) << id << ": " << ls.message;
        EXPECT_EQ(pkg.kinematics.num_joints, 6) << id;
        EXPECT_EQ(pkg.kinematics.ik_solver, IKSolverType::NUMERICAL) << id;
        EXPECT_NE(pkg.ndof_urdf.configured, 0u) << id;
        EXPECT_EQ(pkg.ndof_urdf.arm_dof, 6u) << id;
        EXPECT_EQ(pkg.ndof_urdf.ext_dof, 0u) << id;
        EXPECT_EQ(pkg.ndof_urdf.family, KinematicFamily::SERIAL_6R) << id;
        EXPECT_TRUE(IsSupportedControllerPackage(pkg)) << id;
        EXPECT_TRUE(IsArm6Package(pkg)) << id;
        EXPECT_FALSE(IsLegacy6rStandardDh(pkg)) << id;
        // REAL-ROBOT-U1-DEBT-01 (D1=A): seam tracking migrated to ComputePackageFk6 fail-closed -> allow_seam_offset enabled.
        EXPECT_TRUE(pkg.safety.allow_seam_offset) << id;
        // MINOR #4: 6R urdf_ndof with positioner_configured != 0 MUST be rejected by IsArm6Package.
        auto pos_pkg = pkg;
        pos_pkg.ndof_urdf.positioner_configured = 1u;
        EXPECT_FALSE(IsArm6Package(pos_pkg)) << id;

        // Home pose MUST be safe (non-singular) under SafetyShield with BuildPackageSafetyModel.
        const auto home11 = BuildPackageHomeJoints11(pkg);
        EXPECT_TRUE(VerifyPoseShield11Pkg(pkg, home11)) << id;

        // J5 = 0 wrist singularity MUST fail-closed under SafetyShield!
        SafetyShield shield(pkg.safety, BuildPackageSafetyModel(pkg));
        robotcore::safety::SafetyInput sin{};
        sin.timestamp_ns = 1000000ULL;
        sin.last_feedback_ns = 1000000ULL;
        sin.command_ts_ns = 1000000ULL;
        sin.estop_active = false;
        for (std::size_t i = 0; i < 6u; ++i) {
            const double q = (i == 4u) ? 0.0 : home11[i];
            sin.target_q[i] = q;
            sin.current_q[i] = q;
        }
        const auto res = shield.Verify(sin);
        EXPECT_EQ(res.verdict, robotcore::safety::Verdict::REJECT) << id;
        EXPECT_EQ(res.primary_violation, robotcore::safety::ViolationCode::SINGULARITY) << id;

        if (std::string(id) == "kuka_kr10r1420") {
            const auto& c = pkg.ndof_urdf;
            // Exact ROS-Industrial kuka_kr10_support KR10 R1420 (NOT KR6 R900 25/400/560/25/515/90).
            EXPECT_NEAR(c.joints[0].origin_xyz_mm[2], 450.0, 1e-6);
            EXPECT_NEAR(c.joints[0].axis[2], -1.0, 1e-6);
            EXPECT_NEAR(c.joints[1].origin_xyz_mm[0], 150.0, 1e-6);
            EXPECT_NEAR(c.joints[2].origin_xyz_mm[0], 610.0, 1e-6);
            EXPECT_NEAR(c.joints[3].origin_xyz_mm[2], 20.0, 1e-6);
            EXPECT_NEAR(c.joints[4].origin_xyz_mm[0], 660.0, 1e-6);
            EXPECT_NEAR(c.joints[5].origin_xyz_mm[0], 80.0, 1e-6);
            EXPECT_NEAR(c.joints[1].origin_xyz_mm[0] + c.joints[2].origin_xyz_mm[0] + c.joints[4].origin_xyz_mm[0],
                        1420.0, 1e-6);
            // Verify KR10 R1420 home pose is collision-free (20 mm J3->J4 elbow stub does not trigger false self-collision),
            // has a watertight zero-gap capsule chain (caps[k].p1 == caps[k+1].p0), and genuinely self-colliding folded pose
            // (forearm/torch driven into base column) STILL triggers SELF_COLLISION.
            const ValidatedSceneView empty_sc{1000ULL, 1ULL, {}, true};
            CollisionCheckConfig ccfg{};
            EXPECT_EQ(CheckPoseCollisionFree11(pkg, CertifiedToolOf(pkg), home11, empty_sc, 1500ULL, ccfg, false).verdict,
                      CollisionVerdict::CLEAR);
            {
                std::array<NdofCapsule3D, 16> caps{}; std::size_t n_caps = 0;
                ASSERT_TRUE(BuildNdofCapsules11(pkg, CertifiedToolOf(pkg), home11, caps, n_caps, &ccfg.capsule_radii));
                ASSERT_GE(n_caps, 5u);
                for (std::size_t k = 0; k + 1u < n_caps; ++k) {
                    const double gap = std::hypot(caps[k + 1u].p0[0] - caps[k].p1[0],
                                                  std::hypot(caps[k + 1u].p0[1] - caps[k].p1[1],
                                                             caps[k + 1u].p0[2] - caps[k].p1[2]));
                    EXPECT_LE(gap, 1e-6) << "Disconnected capsule gap between cap " << k << " and " << (k + 1u);
                }
                // Regression: custom joint_a6 radius > 80 mm must NOT silently drop the 80 mm wrist segment into an unprotected hole.
                CollisionCheckConfig big_wrist_cfg{};
                big_wrist_cfg.capsule_radii.has_explicit_radii = true;
                big_wrist_cfg.capsule_radii.link_count = 6u;
                big_wrist_cfg.capsule_radii.link_radii_mm = {48.0, 44.0, 40.0, 36.0, 32.0, 90.0};
                EXPECT_EQ(CheckPoseCollisionFree11(pkg, CertifiedToolOf(pkg), home11, empty_sc, 1500ULL, big_wrist_cfg, false).verdict,
                          CollisionVerdict::CLEAR);
                ValidatedSceneView wrist_sc{1000ULL, 1ULL, {}, true};
                // Box [845..855, 25..35, 1075..1085]: misses forearm end (43 > 40) and torch start (43 > 26), hits bridged wrist (25 < 34).
                wrist_sc.obstacles_base.push_back({"wrist_probe_obb", "fixture", {850.0, 30.0, 1080.0}, {5.0, 5.0, 5.0}, {1, 0, 0, 0, 1, 0, 0, 0, 1}});
                EXPECT_EQ(CheckPoseCollisionFree11(pkg, CertifiedToolOf(pkg), home11, wrist_sc, 1500ULL, big_wrist_cfg, false).verdict,
                          CollisionVerdict::OBB_COLLISION);

                // Regression: consecutive sub-radius static offsets (25 + 25 + 25 = 75 mm) must bridge continuously
                // with zero false self-collision and zero collision hole.
                RobotPackage chain_pkg = pkg;
                chain_pkg.ndof_urdf.joints[3].origin_xyz_mm = {25.0, 0.0, 0.0};
                chain_pkg.ndof_urdf.joints[4].origin_xyz_mm = {25.0, 0.0, 0.0};
                chain_pkg.ndof_urdf.joints[5].origin_xyz_mm = {25.0, 0.0, 0.0};
                chain_pkg.ndof_urdf.flange_xyz_mm = {400.0, 0.0, 0.0};
                const std::array<double, 11> q_home_chain{0.0, -1.5707963267948966, 1.5707963267948966, 0.0, 0.0, 0.0};
                std::array<NdofCapsule3D, 16> c2{}; std::size_t n2 = 0;
                ASSERT_TRUE(BuildNdofCapsules11(chain_pkg, CertifiedToolOf(chain_pkg), q_home_chain, c2, n2, &ccfg.capsule_radii));
                ASSERT_GE(n2, 4u);
                for (std::size_t k = 0; k + 1u < n2; ++k) {
                    const double gap = std::hypot(c2[k + 1u].p0[0] - c2[k].p1[0],
                                                  std::hypot(c2[k + 1u].p0[1] - c2[k].p1[1],
                                                             c2[k + 1u].p0[2] - c2[k].p1[2]));
                    EXPECT_LE(gap, 1e-6) << "Consecutive sub-radius offsets left capsule gap at k=" << k;
                }
                EXPECT_EQ(CheckPoseCollisionFree11(chain_pkg, CertifiedToolOf(chain_pkg), q_home_chain, empty_sc, 1500ULL, ccfg, false).verdict,
                          CollisionVerdict::CLEAR);
                ValidatedSceneView mid_sc{1000ULL, 1ULL, {}, true};
                // Place obstacle centered at x = 150 + 55 = 205 mm, y = 0, z = 1060 mm (right inside the 75 mm chained offset).
                mid_sc.obstacles_base.push_back({"chain_hole_probe", "fixture", {205.0, 0.0, 1060.0}, {5.0, 5.0, 5.0}, {1, 0, 0, 0, 1, 0, 0, 0, 1}});
                EXPECT_EQ(CheckPoseCollisionFree11(chain_pkg, CertifiedToolOf(chain_pkg), q_home_chain, mid_sc, 1500ULL, ccfg, false).verdict,
                          CollisionVerdict::OBB_COLLISION);
            }
            // Within joint limits (A2=0 deg, A3=160 deg, A5=0 deg): torch runs from (65,0,217) to (-76,0,165),
            // piercing directly through the base column (0,0,0)->(0,0,450) -> MUST trigger SELF_COLLISION.
            const std::array<double, 11> q_fold{0.0, 0.0, 2.79, 0.0, 0.0, 0.0};
            EXPECT_EQ(CheckPoseCollisionFree11(pkg, CertifiedToolOf(pkg), q_fold, empty_sc, 1500ULL, ccfg, false).verdict,
                      CollisionVerdict::SELF_COLLISION);
        } else if (std::string(id) == "yaskawa_gp110") {
            EXPECT_NEAR(pkg.ndof_urdf.flange_xyz_mm[0], 200.0, 1e-6);
            EXPECT_NEAR(pkg.ndof_urdf.flange_xyz_mm[1], 0.0, 1e-6);
            EXPECT_NEAR(pkg.ndof_urdf.flange_xyz_mm[2], 0.0, 1e-6);
        }
    }

    // Verify ROBOT_MESHES_SHA256.txt covers all 21 Binary STLs with exact SHA-256, size/tri caps & mm scale.
    const auto sha_file = robots_dir / "ROBOT_MESHES_SHA256.txt";
    ASSERT_TRUE(std::filesystem::exists(sha_file));
    std::ifstream sfs(sha_file);
    std::string line;
    int stl_count = 0;
    while (std::getline(sfs, line)) {
        if (!line.empty() && line.back() == '\r') line.pop_back();
        if (line.empty()) continue;
        ASSERT_GT(line.size(), 66u) << line;
        const std::string expected_hex = line.substr(0, 64u);
        ASSERT_EQ(line.substr(64u, 2u), "  ") << line;
        const std::string rel = line.substr(66u);
        const auto mesh_path = robots_dir / rel;
        ASSERT_TRUE(std::filesystem::exists(mesh_path)) << mesh_path;

        StlSummary st{};
        ASSERT_TRUE(InspectBinaryStl(mesh_path, st)) << rel;
        EXPECT_TRUE(st.header_not_solid) << rel;
        EXPECT_TRUE(st.finite_verts) << rel;
        EXPECT_TRUE(st.non_degenerate_tris) << "Degenerate triangle (||cross||<=1e-10) in " << rel;
        EXPECT_TRUE(st.unit_normals) << "Non-unit normal (|norm-1|>=1e-3) in " << rel;
        EXPECT_GE(st.tri_count, 1u) << rel;
        EXPECT_LE(st.tri_count, 65536u) << rel;
        if (rel == "meshes/kuka_kr10r1420/base_link.stl") {
            EXPECT_LE(st.tri_count, 32000u) << "Decimated KR10 R1420 base_link exceeds 32,000 tris";
        }
        const float span_max = std::max({st.bb_max[0] - st.bb_min[0],
                                         st.bb_max[1] - st.bb_min[1],
                                         st.bb_max[2] - st.bb_min[2]});
        EXPECT_GE(span_max, 15.0f) << "Mesh appears still in meters, not mm: " << rel;
        EXPECT_LE(span_max, 3000.0f) << rel;
        if (rel == "meshes/yaskawa_gp110/link_6_t.stl") {
            EXPECT_NEAR(st.bb_max[0], 200.0f, 0.5f) << "GP110 link_6_t.stl flange must sit at x=200mm";
        }
        const std::string actual_hex = Sha256Hex(ReadAllBytes(mesh_path));
        EXPECT_EQ(actual_hex, expected_hex) << "SHA-256 mismatch for " << rel;
        ++stl_count;
    }
    EXPECT_EQ(stl_count, 21);

    // Verify THIRD_PARTY_NOTICES.md and zero leaks of local paths / legacy project tokens across config/robots/.
    const std::string notices = ReadAllText(robots_dir / "THIRD_PARTY_NOTICES.md");
    EXPECT_NE(notices.find("BSD-3-Clause"), std::string::npos);
    EXPECT_NE(notices.find("motoman_ma2010_support"), std::string::npos);
    EXPECT_NE(notices.find("kuka_kr10_support"), std::string::npos);
    EXPECT_NE(notices.find("motoman_gp110_support"), std::string::npos);

    for (const auto& entry : std::filesystem::directory_iterator(robots_dir)) {
        if (!entry.is_regular_file()) continue;
        const std::string ext = entry.path().extension().string();
        if (ext != ".yaml" && ext != ".md" && ext != ".txt") continue;
        const std::string txt = ReadAllText(entry.path());
        EXPECT_EQ(txt.find("Robot_controller"), std::string::npos) << entry.path();
        EXPECT_EQ(txt.find("E:\\"), std::string::npos) << entry.path();
        EXPECT_EQ(txt.find("C:\\"), std::string::npos) << entry.path();
        EXPECT_EQ(txt.find("E:/"), std::string::npos) << entry.path();
        EXPECT_EQ(txt.find("C:/"), std::string::npos) << entry.path();
    }

    // Fail-closed: 7R cobot MUST be rejected by 6R helpers.
    RobotPackage cobot7{};
    ASSERT_TRUE(LoadRobotPackage((std::filesystem::path(ROBOTCONTROLLER_FIXTURE_DIR) / "ndof_cobot_7r.yaml").string(), cobot7).ok);
    EXPECT_FALSE(IsArm6Package(cobot7));
    FkTransform dummy_fk{};
    PieperIkSolutionSet dummy_set{};
    std::array<double, 6> dummy_q{};
    EXPECT_FALSE(ComputePackageFk6(cobot7, dummy_q, cobot7.safety.tcp_xyz_mm, cobot7.safety.tcp_rpy_rad, dummy_fk));
    EXPECT_FALSE(SolvePackageIk6(cobot7, dummy_fk, cobot7.safety.tcp_xyz_mm, cobot7.safety.tcp_rpy_rad, dummy_q, dummy_set));
    EXPECT_FALSE(SolvePackageNearestIk6(cobot7, dummy_fk, cobot7.safety.tcp_xyz_mm, cobot7.safety.tcp_rpy_rad, dummy_q, dummy_q));
}

// ============================================================================
// GROUP 2: PROPERTY — Full 6R Controller Stack (MotionSimRunner, JobManager,
// WeldPathConfigPlanner, ControllerDaemonHost IPC) + generic_6axis_e2 Non-Regression
// ============================================================================
TEST(RealRobotU1PackagesR3, Property_FullControllerStackForAllThreeRealRobotsAndLegacyE2) {
    const auto robots_dir = RealRobotsDir();

    for (const char* id : kRealRobotIds) {
        const auto yaml_path = robots_dir / (std::string(id) + ".yaml");
        RobotPackage pkg{};
        ASSERT_TRUE(LoadRobotPackage(yaml_path.string(), pkg).ok) << id;
        const auto home_q = PackageHome6(pkg);
        FkTransform home_fk{};
        ASSERT_TRUE(ComputePackageFk6(pkg, home_q, pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad, home_fk)) << id;

        // 1) MotionSimRunner: load, home, joint jog, Cartesian jog.
        SimulatedFeedbackPort fb;
        MotionSimRunner runner(fb);
        ASSERT_EQ(runner.LoadRobotPackageFromFile(yaml_path.string()), MotionStatus::OK) << id;
        runner.SetDeadmanHeld(true);
        ASSERT_EQ(runner.StartHoming(0.25, "u1-home"), MotionStatus::OK) << id;
        ASSERT_EQ(runner.RunUntilSettled(120000ULL), MotionStatus::OK) << id;
        ASSERT_TRUE(runner.IsHomed()) << id;

        ASSERT_EQ(runner.StartJogJoint(0, 0.04, 0.25, "u1-jjog"), MotionStatus::OK) << id;
        for (int cy = 0; cy < 120000 && runner.State() != RunnerState::IDLE; ++cy) {
            ASSERT_EQ(runner.RefreshJogKeepalive(), MotionStatus::OK) << id;
            ASSERT_EQ(runner.StepCycle(), MotionStatus::OK) << id;
        }
        ASSERT_EQ(runner.State(), RunnerState::IDLE) << id;
        EXPECT_NEAR(runner.CurrentJointPositions()[0], home_q[0] + 0.04, 1e-6) << id;

        FkTransform before_cjog{};
        ASSERT_TRUE(ComputePackageFk6(pkg, runner.CurrentJointPositions(), pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad, before_cjog));
        ASSERT_EQ(runner.StartJogCartesian(15.0, -10.0, 12.0, 0.25, "u1-cjog"), MotionStatus::OK) << id;
        for (int cy = 0; cy < 120000 && runner.State() != RunnerState::IDLE; ++cy) {
            ASSERT_EQ(runner.RefreshJogKeepalive(), MotionStatus::OK) << id;
            ASSERT_EQ(runner.StepCycle(), MotionStatus::OK) << id;
        }
        ASSERT_EQ(runner.State(), RunnerState::IDLE) << id;
        FkTransform after_cjog{};
        ASSERT_TRUE(ComputePackageFk6(pkg, runner.CurrentJointPositions(), pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad, after_cjog));
        EXPECT_NEAR(after_cjog[3] - before_cjog[3], 15.0, 1e-2) << id;
        EXPECT_NEAR(after_cjog[7] - before_cjog[7], -10.0, 1e-2) << id;
        EXPECT_NEAR(after_cjog[11] - before_cjog[11], 12.0, 1e-2) << id;

        // Safety regression (MAJOR #2): verify Cartesian jog straightness (<= 5.0 mm) & orientation (<= 0.05 rad)
        // along dense samples, AND verify large bowed jog exceeding deviation guard fails closed (PLAN_FAILED, empty plan).
        {
            const auto home11 = BuildPackageHomeJoints11(pkg);
            robotcore::trajectory::JointPtpNPlan ok_plan{};
            const double jdx = 25.0, jdy = -18.0, jdz = 15.0;
            const double jdist = std::hypot(jdx, std::hypot(jdy, jdz));
            ASSERT_EQ(PlanNdofCartesianJog(pkg, runner.T1LimitsN(), home11, jdx, jdy, jdz, 0.25, ok_plan), MotionStatus::OK) << id;
            ASSERT_TRUE(ok_plan.valid) << id;
            for (int k = 0; k <= 100; ++k) {
                robotcore::trajectory::JointPtpNSample smp{};
                ASSERT_EQ(robotcore::trajectory::SampleJointPtpN(ok_plan, (ok_plan.total_duration * k) / 100.0, smp),
                          robotcore::trajectory::SampleStatus::OK) << id;
                EXPECT_TRUE(VerifyPoseShield11Pkg(pkg, smp.q)) << id << " k=" << k;
                for (std::size_t s = 6u; s < 11u; ++s) EXPECT_DOUBLE_EQ(smp.q[s], 0.0) << id;
                FkTransform sfk{};
                ASSERT_TRUE(ComputePackageFk6(pkg, {smp.q[0], smp.q[1], smp.q[2], smp.q[3], smp.q[4], smp.q[5]},
                                              pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad, sfk)) << id;
                const double vx = sfk[3] - home_fk[3], vy = sfk[7] - home_fk[7], vz = sfk[11] - home_fk[11];
                const double u = std::clamp((vx * jdx + vy * jdy + vz * jdz) / (jdist * jdist), 0.0, 1.0);
                const double dev_mm = std::hypot(vx - u * jdx, std::hypot(vy - u * jdy, vz - u * jdz));
                double tr = 0.0;
                for (int r = 0; r < 3; ++r)
                    for (int c = 0; c < 3; ++c)
                        tr += home_fk[static_cast<std::size_t>(4 * r + c)] * sfk[static_cast<std::size_t>(4 * r + c)];
                const double ori_rad = std::acos(std::clamp(0.5 * (tr - 1.0), -1.0, 1.0));
                EXPECT_LE(dev_mm, 5.0) << id << " k=" << k;
                EXPECT_LE(ori_rad, 0.05) << id << " k=" << k;
                EXPECT_GE(tr, 2.9975) << id << " k=" << k;
            }
            // Large lateral jog (450 mm Y) causes J1 arc bowing > 5 mm under joint-space PTP -> MUST fail closed PLAN_FAILED!
            robotcore::trajectory::JointPtpNPlan bowed_plan{};
            bowed_plan.valid = true;
            bowed_plan.total_duration = 9.9;
            EXPECT_EQ(PlanNdofCartesianJog(pkg, runner.T1LimitsN(), home11, 0.0, 450.0, 0.0, 0.25, bowed_plan),
                      MotionStatus::PLAN_FAILED) << id << " large bowed jog must be rejected";
            EXPECT_FALSE(bowed_plan.valid) << id;
            EXPECT_DOUBLE_EQ(bowed_plan.total_duration, 0.0) << id;
            // Non-zero inactive slot in start_q11 MUST fail closed on 6R urdf_ndof Cartesian jog.
            auto dirty_q11 = home11; dirty_q11[6] = 0.01;
            robotcore::trajectory::JointPtpNPlan dirty_plan{};
            EXPECT_NE(PlanNdofCartesianJog(pkg, runner.T1LimitsN(), dirty_q11, 10.0, 0.0, 0.0, 0.25, dirty_plan), MotionStatus::OK) << id;
            EXPECT_FALSE(dirty_plan.valid) << id;
            // Singular start pose (J5 == 0) MUST fail closed at k=0 shield check (SAFETY_REJECTED / non-OK, empty plan).
            auto sing_q11 = home11; sing_q11[4] = 0.0;
            robotcore::trajectory::JointPtpNPlan sing_plan{};
            EXPECT_NE(PlanNdofCartesianJog(pkg, runner.T1LimitsN(), sing_q11, 10.0, 0.0, 0.0, 0.25, sing_plan), MotionStatus::OK) << id;
            EXPECT_FALSE(sing_plan.valid) << id;
        }

        // Safety regression: PlanNdofCartesianJog MUST NOT wraparound 358 deg or flip wrist 180 deg
        // when jogging near joint limits or near wrist singularity J5 ~= 0.
        {
            const auto home11 = BuildPackageHomeJoints11(pkg);
            for (int jlim : {0, 3, 5}) {
                auto q_edge = home11;
                q_edge[static_cast<std::size_t>(jlim)] = pkg.safety.q_max[static_cast<std::size_t>(jlim)] - 0.01;
                if (!VerifyPoseShield11Pkg(pkg, q_edge)) continue;
                for (const auto& d : std::array<std::array<double, 3>, 4>{{{0, -40, 0}, {0, 40, 0}, {0, 0, -40}, {40, 0, 0}}}) {
                    robotcore::trajectory::JointPtpNPlan jplan{};
                    const auto jst = PlanNdofCartesianJog(pkg, runner.T1LimitsN(), q_edge, d[0], d[1], d[2], 0.25, jplan);
                    if (jst == MotionStatus::OK) {
                        robotcore::trajectory::JointPtpNSample jend{};
                        ASSERT_EQ(robotcore::trajectory::SampleJointPtpN(jplan, jplan.total_duration, jend),
                                  robotcore::trajectory::SampleStatus::OK);
                        for (std::size_t j = 0; j < 6u; ++j) {
                            EXPECT_LE(std::fabs(jend.q[j] - q_edge[j]), 0.8)
                                << id << " limit-edge jog branch jump on J" << (j + 1);
                        }
                    }
                }
            }
            for (double j5_deg : {-1.5, 1.5}) {
                auto q_sing = home11;
                q_sing[4] = j5_deg * 3.14159265358979323846 / 180.0;
                robotcore::trajectory::JointPtpNPlan jplan{};
                const auto jst = PlanNdofCartesianJog(pkg, runner.T1LimitsN(), q_sing, 20.0, 20.0, -20.0, 0.25, jplan);
                if (jst == MotionStatus::OK) {
                    robotcore::trajectory::JointPtpNSample jend{};
                    ASSERT_EQ(robotcore::trajectory::SampleJointPtpN(jplan, jplan.total_duration, jend),
                              robotcore::trajectory::SampleStatus::OK);
                    for (std::size_t j = 0; j < 6u; ++j) {
                        EXPECT_LE(std::fabs(jend.q[j] - q_sing[j]), 0.8)
                            << id << " near-singularity jog branch jump on J" << (j + 1);
                    }
                }
            }
        }

        // Return home, switch to AUTO + UserSafClosed, execute mixed JOINT + CARTESIAN JobManager job w/ Pause/Resume.
        ASSERT_EQ(runner.StartHoming(0.25, "u1-rehome"), MotionStatus::OK) << id;
        ASSERT_EQ(runner.RunUntilSettled(120000ULL), MotionStatus::OK) << id;
        ASSERT_EQ(runner.SetOperationMode(OperationMode::AUTO), MotionStatus::OK) << id;
        runner.SetUserSafClosed(true);

        JobManager jobs(runner);
        ASSERT_EQ(jobs.SetActiveToolSnapshot(CertifiedToolOf(pkg)), JobStatus::OK) << id;

        WaypointJob wj{};
        wj.job_id = std::string("job_") + id;
        wj.robot_name = pkg.kinematics.name;
        wj.tcp_id = "welding_torch";
        wj.frame_id = "base";
        WaypointSpec wp_joint{};
        wp_joint.kind = WaypointKind::JOINT;
        wp_joint.joint_q_rad = home_q;
        wp_joint.joint_q_rad[0] += 0.06;
        wp_joint.speed_scale = 0.25;
        WaypointSpec wp_cart{};
        wp_cart.kind = WaypointKind::CARTESIAN;
        FkTransform fk_shift = home_fk;
        fk_shift[3] += 25.0;
        fk_shift[7] += 20.0;
        fk_shift[11] -= 15.0;
        wp_cart.pos_mm = {fk_shift[3], fk_shift[7], fk_shift[11]};
        wp_cart.quat_wxyz = FkToQuatWxyz(fk_shift);
        wp_cart.speed_scale = 0.25;
        wj.waypoints = {wp_joint, wp_cart};

        const auto scratch = MakeScratch(id);
        std::filesystem::create_directories(scratch);
        const auto job_file = scratch / (wj.job_id + ".json");
        ASSERT_EQ(JobManager::SaveJobToFile(wj, job_file), JobStatus::OK) << id;
        ASSERT_EQ(jobs.LoadAndPreflightJobFromFile(job_file, "u1-load"), JobStatus::OK) << id;
        ASSERT_EQ(jobs.StartJob(false, "u1-start"), JobStatus::OK) << id;
        for (int s = 0; s < 40; ++s) ASSERT_EQ(jobs.StepJob(), JobStatus::OK) << id;
        ASSERT_EQ(jobs.PauseJob("u1-pause"), JobStatus::OK) << id;
        for (int s = 0; s < 5000 && jobs.State() == JobState::PAUSING; ++s) ASSERT_EQ(jobs.StepJob(), JobStatus::OK);
        ASSERT_EQ(jobs.State(), JobState::PAUSED) << id;
        ASSERT_EQ(jobs.ResumeJob("u1-resume"), JobStatus::OK) << id;
        ASSERT_EQ(jobs.RunJobUntilHalted(250000ULL), JobStatus::OK) << id;
        EXPECT_EQ(jobs.State(), JobState::COMPLETED) << id;

        // 2) WeldPathConfigPlanner: Analyze + PlanContinuousWeldPath (MoveL + corner blend + MoveC) in AUTO & T1,
        //    plus JobManager LoadContinuousSegmentsJob Pause/Resume end-to-end.
        const CartesianPose p0 = FkToCartesianPose(home_fk);
        CartesianPose p1 = p0; p1.xyz_mm[1] += 30.0;
        CartesianPose p2 = p1; p2.xyz_mm[0] += 22.0;
        CartesianPose pv = p2; pv.xyz_mm[0] += 8.0; pv.xyz_mm[1] -= 8.0;
        CartesianPose p3 = p2; p3.xyz_mm[1] -= 16.0;

        PathConfigAnalysis analysis{};
        ASSERT_EQ(AnalyzeWeldPathConfig(pkg, {p0, p1, p2, p3}, home_q, analysis), WeldPathPlanStatus::OK) << id;
        EXPECT_TRUE(analysis.valid) << id;

        const std::vector<WeldPathSegmentSpec> segs = {
            {WeldSegKind::MOVE_L, p1, {}, 40.0, 180.0, 1200.0, 5.0},
            {WeldSegKind::MOVE_L, p2, {}, 40.0, 180.0, 1200.0, 0.0},
            {WeldSegKind::MOVE_C, p3, pv, 32.0, 160.0, 1000.0, 0.0}
        };
        DiscreteStepTrajectory auto_dtraj{};
        for (bool is_t1 : {false, true}) {
            ContinuousWeldTrajectory traj{};
            ASSERT_EQ(PlanContinuousWeldPath(pkg, p0, segs, home_q, is_t1, 0.0, traj), WeldPathPlanStatus::OK)
                << id << " is_t1=" << is_t1;
            ASSERT_TRUE(traj.valid) << id;
            ASSERT_GE(traj.q_steps.size(), 20u) << id;
            DiscreteStepTrajectory dtraj{};
            dtraj.q_steps = traj.q_steps;
            dtraj.qd_steps = traj.qd_steps;
            dtraj.start_q = home_q;
            dtraj.cycle_ns = 1000000ULL;
            dtraj.is_t1_compatible = is_t1;
            dtraj.valid = true;
            EXPECT_EQ(ValidateDiscreteTrajectoryForMode(pkg, dtraj, home_q, is_t1), MotionStatus::OK)
                << id << " is_t1=" << is_t1;
            if (!is_t1) auto_dtraj = std::move(dtraj);
        }
        // Return home and run ContinuousSegmentsJob with Pause/Resume in AUTO.
        ASSERT_EQ(runner.SetOperationMode(OperationMode::MANUAL_T1), MotionStatus::OK) << id;
        ASSERT_EQ(runner.StartHoming(0.25, "u1-rehome2"), MotionStatus::OK) << id;
        ASSERT_EQ(runner.RunUntilSettled(120000ULL), MotionStatus::OK) << id;
        ASSERT_EQ(runner.SetOperationMode(OperationMode::AUTO), MotionStatus::OK) << id;
        runner.SetUserSafClosed(true);
        ASSERT_EQ(jobs.LoadContinuousSegmentsJob(std::string("cjob_") + id, pkg.kinematics.name, "welding_torch", {auto_dtraj}, "u1-cload"), JobStatus::OK) << id;
        ASSERT_EQ(jobs.StartJob(false, "u1-cstart"), JobStatus::OK) << id;
        for (int s = 0; s < 120; ++s) ASSERT_EQ(jobs.StepJob(), JobStatus::OK) << id;
        ASSERT_EQ(jobs.PauseJob("u1-cpause"), JobStatus::OK) << id;
        for (int s = 0; s < 5000 && jobs.State() == JobState::PAUSING; ++s) ASSERT_EQ(jobs.StepJob(), JobStatus::OK);
        ASSERT_EQ(jobs.State(), JobState::PAUSED) << id;
        ASSERT_EQ(jobs.ResumeJob("u1-cresume"), JobStatus::OK) << id;
        ASSERT_EQ(jobs.RunJobUntilHalted(250000ULL), JobStatus::OK) << id;
        EXPECT_EQ(jobs.State(), JobState::COMPLETED) << id;
    }

    // 3) Full in-process ControllerDaemonHost + ZeroMQ IPC across all 3 real robots (SELECT -> HOME -> RECIPE -> WEAVE -> PLAN_CONTINUOUS_WELD_JOB -> START_JOB -> COMPLETED).
    {
        const auto base = MakeScratch("daemon_3robots");
        const auto jobs_dir = base / "jobs", data_dir = base / "data";
        std::filesystem::create_directories(jobs_dir);
        ControllerDaemonConfig cfg{};
        cfg.rep_endpoint = "tcp://127.0.0.1:0";
        cfg.pub_endpoint = "tcp://127.0.0.1:0";
        cfg.packages_dir = robots_dir;
        cfg.jobs_dir = jobs_dir;
        cfg.data_root = data_dir;
        cfg.session_id = "sess_rru1_ipc";
        cfg.cycle_sleep_us = 200;
        cfg.pub_heartbeat_cycles = 40;

        ControllerDaemonHost host(cfg);
        ASSERT_EQ(host.StartAsync(), DaemonStatus::OK);
        zmq::context_t ctx(1);
        zmq::socket_t req(ctx, zmq::socket_type::req);
        req.set(zmq::sockopt::linger, 0);
        req.set(zmq::sockopt::rcvtimeo, 5000);
        req.connect(host.BoundRepEndpoint());

        int64_t ts = 1;
        const auto cat = SendIpc(req, "GET_ROBOT_CATALOG", "cat", ts);
        ASSERT_EQ(cat.value("type", ""), "ROBOT_CATALOG");
        ASSERT_EQ(cat["payload"]["models"].size(), 3u);

        for (const char* id : kRealRobotIds) {
            ASSERT_TRUE(SendIpc(req, "SELECT_ROBOT_MODEL", std::string("sel-") + id, ts, {{"model_id", id}})["payload"].value("ok", false)) << id;
            ASSERT_TRUE(SendIpc(req, "START_HOMING", std::string("hm-") + id, ts)["payload"].value("ok", false)) << id;
            for (int i = 0; i < 400; ++i) {
                if (SendIpc(req, "GET_STATUS", "hst", ts)["payload"].value("is_homed", false)) break;
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
            }
            ASSERT_TRUE(SendIpc(req, "GET_STATUS", "hst-ok", ts)["payload"].value("is_homed", false)) << id;

            const auto jp = SendIpc(req, "GET_JOINT_POSITIONS", std::string("jp-") + id, ts);
            ASSERT_EQ(jp.value("type", ""), "JOINT_POSITIONS") << id;
            ASSERT_EQ(jp["payload"]["q_rad"].size(), 6u) << id;
            EXPECT_EQ(jp["payload"].value("active_joints", 0), 6) << id;
            EXPECT_EQ(jp["payload"].value("arm_dof", 0), 6) << id;
            ASSERT_EQ(jp["payload"]["tcp_xyz_mm"].size(), 3u) << id;

            // REAL-ROBOT-U1-DEBT-01 (D1=A): seam tracking migrated to ComputePackageFk6 fail-closed; verify AUTO enable & clean disable before weld job.
            const auto st_state0 = SendIpc(req, "GET_SEAM_TRACKING_STATE", std::string("sts0-") + id, ts);
            ASSERT_EQ(st_state0.value("type", ""), "SEAM_TRACKING_STATE") << id;
            EXPECT_TRUE(st_state0["payload"].value("allow_seam_offset", false)) << id;
            EXPECT_FALSE(st_state0["payload"].value("enabled", true)) << id;
            ASSERT_TRUE(SendIpc(req, "SET_OPERATION_MODE", std::string("mauto-") + id, ts, {{"mode", "AUTO"}})["payload"].value("ok", false)) << id;
            const auto st_en = SendIpc(req, "CONFIGURE_SEAM_TRACKING", std::string("sten-") + id, ts, {{"enabled", true}});
            ASSERT_EQ(st_en.value("type", ""), "SEAM_TRACKING_CONFIG_ACK") << id << ": " << st_en.dump();
            EXPECT_TRUE(st_en["payload"].value("enabled", false)) << id;
            const auto st_dis = SendIpc(req, "CONFIGURE_SEAM_TRACKING", std::string("stdis-") + id, ts, {{"enabled", false}});
            ASSERT_EQ(st_dis.value("type", ""), "SEAM_TRACKING_CONFIG_ACK") << id << ": " << st_dis.dump();
            const auto st_state1 = SendIpc(req, "GET_SEAM_TRACKING_STATE", std::string("sts1-") + id, ts);
            EXPECT_FALSE(st_state1["payload"].value("enabled", true)) << id;
            ASSERT_TRUE(SendIpc(req, "SET_OPERATION_MODE", std::string("mt1-") + id, ts, {{"mode", "MANUAL_T1"}})["payload"].value("ok", false)) << id;

            ASSERT_EQ(SendIpc(req, "SET_WELD_RECIPE", std::string("rec-") + id, ts, {
                {"recipe_id", "mig_u1"}, {"wire_feed_mm_min", 6500.0}, {"voltage_v", 21.5}, {"current_a", 185.0},
                {"travel_speed_mm_s", 40.0}, {"crater_wire_feed_mm_min", 4000.0}, {"crater_voltage_v", 18.0},
                {"preflow_ms", 2.0}, {"crater_fill_ms", 5.0}, {"postflow_ms", 6.0}}).value("type", ""), "WELD_RECIPE_ACK") << id;
            ASSERT_EQ(SendIpc(req, "WEAVE_CONFIG", std::string("wv-") + id, ts, {
                {"pattern", "SINUSOIDAL"}, {"amplitude_mm", 0.6}, {"wavelength_mm", 14.0},
                {"lateral_dir_base", {1.0, 0.0, 0.0}}}).value("type", ""), "WEAVE_ACK") << id;

            RobotPackage pkg{};
            ASSERT_TRUE(LoadRobotPackage((robots_dir / (std::string(id) + ".yaml")).string(), pkg).ok);
            FkTransform hfk{};
            ASSERT_TRUE(ComputePackageFk6(pkg, PackageHome6(pkg), pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad, hfk));
            const auto hq = FkToQuatWxyz(hfk);
            const std::array<double, 3> p0{hfk[3], hfk[7] + 10.0, hfk[11]};
            const std::array<double, 3> p1{hfk[3], hfk[7] + 34.0, hfk[11]};
            auto make_scene = [](uint64_t ts_ns, nlohmann::json obstacles) {
                return nlohmann::json{
                    {"schema_version", "world-snapshot/0.1"}, {"ts_ns", ts_ns}, {"scene_revision", 1u},
                    {"producer", "rru1_test"}, {"units", {{"length", "mm"}, {"angle", "rad"}}},
                    {"frames", nlohmann::json::array()}, {"obstacles", std::move(obstacles)}};
            };
            auto make_plan_req = [&](const std::string& jname, nlohmann::json world_snapshot) {
                return nlohmann::json{
                    {"job_id", jname},
                    {"seam_start_pose", {{"pos_mm", p0}, {"quat_wxyz", hq}}},
                    {"segments", nlohmann::json::array({{
                        {"kind", "MOVE_L"},
                        {"target_pose", {{"pos_mm", p1}, {"quat_wxyz", hq}}},
                        {"v_max_mm_s", 36.0}, {"a_max_mm_s2", 180.0}, {"j_max_mm_s3", 1200.0}}})},
                    {"world_snapshot", std::move(world_snapshot)}};
            };
            // MAJOR #1 (c): stale world_snapshot MUST fail closed with PREFLIGHT_STALE.
            const auto stale_rep = SendIpc(req, "PLAN_CONTINUOUS_WELD_JOB", std::string("pl-stale-") + id, ts,
                                           make_plan_req(std::string("stale_") + id, make_scene(1ULL, nlohmann::json::array())));
            ASSERT_EQ(stale_rep.value("type", ""), "ERROR") << id << ": " << stale_rep.dump();
            EXPECT_EQ(stale_rep["payload"].value("error_code", ""), "PREFLIGHT_STALE") << id;
            EXPECT_EQ(stale_rep["payload"].value("detail", ""), "collision_scene_stale") << id;

            // MAJOR #1 (b): fresh world_snapshot with fixture intersecting torch/seam MUST fail closed with PREFLIGHT_FAILED (collision:OBB_COLLISION).
            const uint64_t fresh_blk_ts = std::max<uint64_t>(1ULL, DefaultMonotonicNowNs() - 1000000ULL);
            const nlohmann::json blk_obs = nlohmann::json::array({{
                {"obstacle_id", "fixture_block_u1"}, {"frame_id", "base"}, {"kind", "fixture"},
                {"center_mm", {hfk[3], hfk[7] + 22.0, hfk[11]}},
                {"half_extents_mm", {40.0, 40.0, 40.0}}, {"quat_wxyz", {1.0, 0.0, 0.0, 0.0}}}});
            const auto blk_rep = SendIpc(req, "PLAN_CONTINUOUS_WELD_JOB", std::string("pl-blk-") + id, ts,
                                         make_plan_req(std::string("blk_") + id, make_scene(fresh_blk_ts, blk_obs)));
            ASSERT_EQ(blk_rep.value("type", ""), "ERROR") << id << ": " << blk_rep.dump();
            EXPECT_EQ(blk_rep["payload"].value("error_code", ""), "PREFLIGHT_FAILED") << id;
            EXPECT_EQ(blk_rep["payload"].value("detail", ""), "collision:OBB_COLLISION:fixture_block_u1") << id;

            // MAJOR #1 (a) + workpiece proximity parity (s > 0u): workpiece 10 mm below the seam end
            // (> 1.5 mm workpiece_torch_clearance_mm, < 26 mm torch_radius+margin, > 30 mm from s0 approach)
            // MUST succeed when clear and MUST fail closed when shifted to 0.5 mm (< 1.5 mm) of the seam!
            const uint64_t fresh_wp_ts = std::max<uint64_t>(1ULL, DefaultMonotonicNowNs() - 1000000ULL);
            const nlohmann::json wp_too_close = nlohmann::json::array({{
                {"obstacle_id", "wp_plate_u1"}, {"frame_id", "base"}, {"kind", "workpiece"},
                {"center_mm", {hfk[3], hfk[7] + 34.0, hfk[11] - 10.5}},
                {"half_extents_mm", {15.0, 5.0, 10.0}}, {"quat_wxyz", {1.0, 0.0, 0.0, 0.0}}}});
            const auto wp_fail_rep = SendIpc(req, "PLAN_CONTINUOUS_WELD_JOB", std::string("pl-wp-fail-") + id, ts,
                                             make_plan_req(std::string("wpf_") + id, make_scene(fresh_wp_ts, wp_too_close)));
            ASSERT_EQ(wp_fail_rep.value("type", ""), "ERROR") << id << ": " << wp_fail_rep.dump();
            EXPECT_EQ(wp_fail_rep["payload"].value("error_code", ""), "PREFLIGHT_FAILED") << id;
            EXPECT_EQ(wp_fail_rep["payload"].value("detail", ""), "collision:OBB_COLLISION:wp_plate_u1") << id;

            // Fresh CLEAR world_snapshot with both a valid workpiece (10 mm below seam end) AND a nearby side fixture
            // (29 mm laterally off seam -> CLEAR with 0.6 mm weave, COLLIDES when WEAVE_CONFIG widens to 6.0 mm!).
            const uint64_t fresh_clr_ts = std::max<uint64_t>(1ULL, DefaultMonotonicNowNs() - 1000000ULL);
            const nlohmann::json clr_obs = nlohmann::json::array({
                {{"obstacle_id", "wp_plate_u1"}, {"frame_id", "base"}, {"kind", "workpiece"},
                 {"center_mm", {hfk[3], hfk[7] + 34.0, hfk[11] - 20.0}},
                 {"half_extents_mm", {15.0, 5.0, 10.0}}, {"quat_wxyz", {1.0, 0.0, 0.0, 0.0}}},
                {{"obstacle_id", "side_clamp_u1"}, {"frame_id", "base"}, {"kind", "fixture"},
                 {"center_mm", {hfk[3] + 39.0, hfk[7] + 22.0, hfk[11]}},
                 {"half_extents_mm", {10.0, 20.0, 10.0}}, {"quat_wxyz", {1.0, 0.0, 0.0, 0.0}}}});
            const auto plan_rep = SendIpc(req, "PLAN_CONTINUOUS_WELD_JOB", std::string("pl-") + id, ts,
                                          make_plan_req(std::string("cont_") + id, make_scene(fresh_clr_ts, clr_obs)));
            ASSERT_EQ(plan_rep.value("type", ""), "CONTINUOUS_WELD_JOB_PLANNED") << id << ": " << plan_rep.dump();

            // recheck_saved_scene == true regression: widening weave into side_clamp_u1 MUST fail closed and roll back weave!
            const auto wv_hit = SendIpc(req, "WEAVE_CONFIG", std::string("wv-hit-") + id, ts, {
                {"pattern", "SINUSOIDAL"}, {"amplitude_mm", 6.0}, {"wavelength_mm", 14.0},
                {"lateral_dir_base", {1.0, 0.0, 0.0}}});
            ASSERT_EQ(wv_hit.value("type", ""), "ERROR") << id << ": " << wv_hit.dump();
            EXPECT_EQ(wv_hit["payload"].value("error_code", ""), "PREFLIGHT_FAILED") << id;
            EXPECT_EQ(wv_hit["payload"].value("detail", ""), "collision:OBB_COLLISION:side_clamp_u1") << id;

            ASSERT_EQ(SendIpc(req, "START_JOB", std::string("go-") + id, ts, {{"allow_t1_dry_run", true}}).value("type", ""), "JOB_STARTED") << id;
            for (int i = 0; i < 600; ++i) {
                if (SendIpc(req, "GET_STATUS", "jst", ts)["payload"].value("job_state", "") == "COMPLETED") break;
                std::this_thread::sleep_for(std::chrono::milliseconds(15));
            }
            ASSERT_EQ(SendIpc(req, "GET_STATUS", "jst-ok", ts)["payload"].value("job_state", ""), "COMPLETED") << id;
        }
        host.Stop();
    }

    // 4) Non-regression on generic_6axis_e2 (standard_dh): exact parity with legacy FK/Pieper IK.
    {
        RobotPackage e2{};
        ASSERT_TRUE(LoadRobotPackage((std::filesystem::path(ROBOTCONTROLLER_FIXTURE_DIR) / "robot_package_e2_valid.yaml").string(), e2).ok);
        EXPECT_TRUE(IsLegacy6rStandardDh(e2));
        EXPECT_TRUE(IsArm6Package(e2));
        const std::array<double, 6> q_e2{0.10, -0.30, 0.25, 0.05, 0.60, -0.20};
        FkTransform fk_pkg{}, fk_dh{};
        ASSERT_TRUE(ComputePackageFk6(e2, q_e2, e2.safety.tcp_xyz_mm, e2.safety.tcp_rpy_rad, fk_pkg));
        ASSERT_TRUE(robotcore::kinematics::ComputeForwardKinematics(e2.kinematics, q_e2, e2.safety.tcp_xyz_mm, e2.safety.tcp_rpy_rad, fk_dh));
        for (int i = 0; i < 16; ++i) EXPECT_NEAR(fk_pkg[static_cast<std::size_t>(i)], fk_dh[static_cast<std::size_t>(i)], 1e-12);
        std::array<double, 6> q_sol{};
        ASSERT_TRUE(SolvePackageNearestIk6(e2, fk_pkg, e2.safety.tcp_xyz_mm, e2.safety.tcp_rpy_rad, q_e2, q_sol));
        for (int i = 0; i < 6; ++i) EXPECT_NEAR(q_sol[static_cast<std::size_t>(i)], q_e2[static_cast<std::size_t>(i)], 1e-6);
    }
}

// ============================================================================
// GROUP 3: FUZZ — 3,000 Adversarial Inputs (NaN/Inf/Unreachable/Corrupt)
// ============================================================================
TEST(RealRobotU1PackagesR3, Fuzz_AdversarialPackageHelpersFailClosedWithoutCrash) {
    const auto robots_dir = RealRobotsDir();
    std::array<RobotPackage, 3> pkgs{};
    for (std::size_t r = 0; r < 3u; ++r) {
        ASSERT_TRUE(LoadRobotPackage((robots_dir / (std::string(kRealRobotIds[r]) + ".yaml")).string(), pkgs[r]).ok);
    }

    std::mt19937_64 rng(0x5252553146555A5AULL);
    std::uniform_real_distribution<double> huge(-50000.0, 50000.0);
    std::uniform_int_distribution<int> kind_dist(0, 4);
    const double qnan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();

    for (int iter = 0; iter < 3000; ++iter) {
        const auto& pkg = pkgs[static_cast<std::size_t>(iter % 3)];
        const int mode = kind_dist(rng);

        std::array<double, 6> q{};
        std::array<double, 3> tcp = pkg.safety.tcp_xyz_mm, rpy = pkg.safety.tcp_rpy_rad;
        FkTransform tf{1, 0, 0, 0,  0, 1, 0, 0,  0, 0, 1, 0,  0, 0, 0, 1};
        if (mode == 0) {
            for (double& v : q) v = qnan;
            tf[3] = qnan;
        } else if (mode == 1) {
            for (double& v : q) v = inf;
            tf[7] = -inf;
        } else if (mode == 2) {
            // Unreachable 50-meter target
            tf[3] = 50000.0; tf[7] = -50000.0; tf[11] = 50000.0;
            q = PackageHome6(pkg);
        } else if (mode == 3) {
            // Degenerate zero rotation block
            tf.fill(0.0); tf[15] = 1.0;
            q = PackageHome6(pkg);
        } else {
            for (double& v : q) v = huge(rng);
            tcp[0] = (iter % 2 == 0) ? qnan : huge(rng);
            tf[3] = huge(rng); tf[7] = huge(rng); tf[11] = huge(rng);
        }

        FkTransform fk_out{};
        const bool fk_ok = ComputePackageFk6(pkg, q, tcp, rpy, fk_out);
        if (mode == 0 || mode == 1 || (mode == 4 && iter % 2 == 0)) {
            EXPECT_FALSE(fk_ok);
        }
        std::array<double, 6> ik_q{};
        const bool ik_ok = SolvePackageNearestIk6(pkg, tf, tcp, rpy, q, ik_q);
        EXPECT_FALSE(ik_ok);

        if ((iter % 10) == 0) {
            DiscreteStepTrajectory bad_traj{};
            bad_traj.valid = true;
            bad_traj.cycle_ns = 1000000ULL;
            bad_traj.start_q = q;
            bad_traj.q_steps = {q};
            bad_traj.qd_steps = {q};
            EXPECT_NE(ValidateDiscreteTrajectoryForMode(pkg, bad_traj, PackageHome6(pkg), true), MotionStatus::OK);

            PathConfigAnalysis pca{};
            std::vector<CartesianPose> bad_poses(1);
            bad_poses[0].xyz_mm = {tf[3], tf[7], tf[11]};
            bad_poses[0].quat_wxyz = {qnan, 0.0, 0.0, 0.0};
            EXPECT_NE(AnalyzeWeldPathConfig(pkg, bad_poses, PackageHome6(pkg), pca), WeldPathPlanStatus::OK);
        }
    }
}

// ============================================================================
// GROUP 4: TIMING — Package FK, Shield11 Verification, and Local Nearest IK
// ============================================================================
TEST(RealRobotU1PackagesR3, Timing_FkShieldAndLocalNearestIkBoundedLatency) {
    const auto robots_dir = RealRobotsDir();
    using Clock = std::chrono::steady_clock;

    for (const char* id : kRealRobotIds) {
        RobotPackage pkg{};
        ASSERT_TRUE(LoadRobotPackage((robots_dir / (std::string(id) + ".yaml")).string(), pkg).ok) << id;
        const auto home_q = PackageHome6(pkg);
        const auto home11 = BuildPackageHomeJoints11(pkg);

        FkTransform base_fk{};
        ASSERT_TRUE(ComputePackageFk6(pkg, home_q, pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad, base_fk));

        std::vector<double> fk_us, shield_us, ik_us;
        fk_us.reserve(500); shield_us.reserve(500); ik_us.reserve(100);

        for (int i = 0; i < 500; ++i) {
            std::array<double, 6> q = home_q;
            q[0] += 0.0005 * static_cast<double>(i - 250);
            FkTransform fk{};
            const auto t0 = Clock::now();
            ASSERT_TRUE(ComputePackageFk6(pkg, q, pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad, fk));
            const auto t1 = Clock::now();
            fk_us.push_back(std::chrono::duration<double, std::micro>(t1 - t0).count());

            std::array<double, 11> q11 = home11;
            q11[0] = q[0];
            const auto s0 = Clock::now();
            ASSERT_TRUE(VerifyPoseShield11Pkg(pkg, q11));
            const auto s1 = Clock::now();
            shield_us.push_back(std::chrono::duration<double, std::micro>(s1 - s0).count());
        }

        for (int i = 0; i < 100; ++i) {
            FkTransform tgt = base_fk;
            tgt[3] += 0.2 * static_cast<double>(i - 50);
            tgt[7] += 0.15 * static_cast<double>(i - 50);
            std::array<double, 6> q_sol{};
            const auto k0 = Clock::now();
            ASSERT_TRUE(SolvePackageNearestIk6(pkg, tgt, pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad, home_q, q_sol));
            const auto k1 = Clock::now();
            ik_us.push_back(std::chrono::duration<double, std::micro>(k1 - k0).count());
        }

        auto pct = [](std::vector<double>& v, double p) {
            std::sort(v.begin(), v.end());
            const std::size_t idx = std::min(v.size() - 1u, static_cast<std::size_t>(p * static_cast<double>(v.size())));
            return v[idx];
        };
        const double fk_p50 = pct(fk_us, 0.50), fk_p99 = pct(fk_us, 0.99);
        const double sh_p50 = pct(shield_us, 0.50), sh_p99 = pct(shield_us, 0.99);
        const double ik_p50 = pct(ik_us, 0.50), ik_p99 = pct(ik_us, 0.99);
        std::cout << "[REAL_ROBOT_U1_APP_TIMING] " << id
                  << " fk_us(p50=" << fk_p50 << ",p99=" << fk_p99 << ")"
                  << " shield_us(p50=" << sh_p50 << ",p99=" << sh_p99 << ")"
                  << " local_ik_us(p50=" << ik_p50 << ",p99=" << ik_p99 << ")\n";
        EXPECT_LT(fk_p99, 200.0) << id;
        EXPECT_LT(sh_p99, 200.0) << id;
        EXPECT_LT(ik_p99, 1000.0) << id;
    }
}

}  // namespace

// R3 4-Group Verification (Unit / Property / Fuzz >= 10k / Timing) for REAL-ROBOT-U1-DEBT-01:
// Complete 6R urdf_ndof parity for 3 real welding robots (yaskawa_ma2010, kuka_kr10r1420, yaskawa_gp110):
// Track 1: SeamTracking FK fail-closed + allow_seam_offset=true + live offset & perception hot-kill
// Track 2: Swept capsule collision (CheckPose/Plans/StepTrajectory) + WeldWorkflow unified preflight + #5 watertight flange gap closure
// Track 3: ScanToWeld + 6D Workpiece Pose + TCP Pivot/ABC/Base 3pt/Base Indirect 4pt/Hand-Eye calibration solvers
// Track 4: Long straight Cartesian jog (200..500 mm) via sigma_min-gated 6D CLIK + WorkspaceZones CheckZones11
#include "robotcontroller/ipc/ControllerDaemonHost.hpp"
#include "robotcontroller/ipc/SeamTrackingIpcCoordinator.hpp"
#include "robotcontroller/jobs/ContinuousMotionExecutor.hpp"
#include "robotcontroller/jobs/JobManager.hpp"
#include "robotcontroller/jobs/MotionSimRunner.hpp"
#include "robotcontroller/planning/AdvancedCalibrationSolvers.hpp"
#include "robotcontroller/planning/CollisionPreflightChecker.hpp"
#include "robotcontroller/planning/ExternalCalibAndZoneRegistry.hpp"
#include "robotcontroller/planning/FrameCalibrationSolver.hpp"
#include "robotcontroller/planning/NdofCellSupport.hpp"
#include "robotcontroller/planning/ToolCatalogRegistry.hpp"
#include "robotcontroller/planning/WeldPathConfigPlanner.hpp"
#include <gtest/gtest.h>
#include <nlohmann/json.hpp>
#include <robotcore/config/RobotPackageLoader.hpp>
#include <robotcore/kinematics/ForwardKinematics.hpp>
#include <robotcore/kinematics/NdofKinematics.hpp>
#include <robotcore/safety/SafetyShield.hpp>
#include <zmq.hpp>
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <random>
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
using robotcore::safety::SafetyShield;

constexpr std::array<const char*, 3> kRealRobots = {
    "yaskawa_ma2010", "kuka_kr10r1420", "yaskawa_gp110"};
constexpr double kPi = 3.14159265358979323846;

std::atomic<uint64_t> g_debt01_seq{1ULL};

std::filesystem::path RealRobotsDir() {
    return std::filesystem::path(ROBOTCONTROLLER_FIXTURE_DIR).parent_path().parent_path() / "config" / "robots";
}

std::filesystem::path MakeScratch(const char* tag) {
    const auto p = std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) /
                   ("rru1_d01_" + std::string(tag) + "_" +
                    std::to_string(DefaultMonotonicNowNs()) + "_" +
                    std::to_string(g_debt01_seq.fetch_add(1ULL)));
    std::filesystem::create_directories(p);
    return p;
}

DiskSpaceSample HealthyDisk(const std::filesystem::path&) noexcept { return {100ULL << 30, 60ULL << 30, true}; }

RobotPackage LoadRealPkg(const char* id) {
    RobotPackage pkg{};
    const auto st = LoadRobotPackage((RealRobotsDir() / (std::string(id) + ".yaml")).string(), pkg);
    EXPECT_TRUE(st.ok) << id << ": " << st.message;
    return pkg;
}

std::array<double, 6> Home6Of(const RobotPackage& pkg) {
    const auto h11 = BuildPackageHomeJoints11(pkg);
    return {h11[0], h11[1], h11[2], h11[3], h11[4], h11[5]};
}

ToolFrameSnapshot CertifiedToolOf(const RobotPackage& pkg) {
    return {"welding_torch", "base", pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad};
}

double RotationErrorRad(const FkTransform& a, const FkTransform& b) noexcept {
    double tr = 0.0;
    for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c) {
            tr += a[static_cast<std::size_t>(4 * r + c)] * b[static_cast<std::size_t>(4 * r + c)];
        }
    }
    return std::acos(std::clamp(0.5 * (tr - 1.0), -1.0, 1.0));
}

std::array<double, 4> FkToQuatWxyz(const FkTransform& tf) noexcept {
    const double tr = tf[0] + tf[5] + tf[10];
    double qw = 1.0, qx = 0.0, qy = 0.0, qz = 0.0;
    if (tr > 0.0) { const double s = 0.5 / std::sqrt(tr + 1.0); qw = 0.25 / s; qx = (tf[9] - tf[6]) * s; qy = (tf[2] - tf[8]) * s; qz = (tf[4] - tf[1]) * s; }
    else if (tf[0] > tf[5] && tf[0] > tf[10]) { const double s = 2.0 * std::sqrt(1.0 + tf[0] - tf[5] - tf[10]); qw = (tf[9] - tf[6]) / s; qx = 0.25 * s; qy = (tf[1] + tf[4]) / s; qz = (tf[2] + tf[8]) / s; }
    else if (tf[5] > tf[10]) { const double s = 2.0 * std::sqrt(1.0 + tf[5] - tf[0] - tf[10]); qw = (tf[2] - tf[8]) / s; qx = (tf[1] + tf[4]) / s; qy = 0.25 * s; qz = (tf[6] + tf[9]) / s; }
    else { const double s = 2.0 * std::sqrt(1.0 + tf[10] - tf[0] - tf[5]); qw = (tf[4] - tf[1]) / s; qx = (tf[2] + tf[8]) / s; qy = (tf[6] + tf[9]) / s; qz = 0.25 * s; }
    const double n = std::hypot(std::hypot(qw, qx), std::hypot(qy, qz));
    return (n > 1e-12) ? std::array<double, 4>{qw / n, qx / n, qy / n, qz / n} : std::array<double, 4>{1, 0, 0, 0};
}

double Dist3(const std::array<double, 3>& a, const std::array<double, 3>& b) noexcept {
    return std::hypot(b[0] - a[0], std::hypot(b[1] - a[1], b[2] - a[2]));
}

nlohmann::json SendRaw(zmq::socket_t& req, const std::string& raw) {
    req.send(zmq::buffer(raw), zmq::send_flags::none);
    zmq::message_t rep;
    return req.recv(rep, zmq::recv_flags::none) ? nlohmann::json::parse(rep.to_string(), nullptr, false) : nlohmann::json::object();
}

nlohmann::json SendIpc(zmq::socket_t& req, const std::string& type, const std::string& cid, int64_t& ts, nlohmann::json payload = nlohmann::json::object()) {
    return SendRaw(req, nlohmann::json{{"schema_version", "ipc/1.0"}, {"type", type}, {"correlation_id", cid},
                                       {"ts_ms", ts++}, {"payload", payload.is_null() ? nlohmann::json::object() : std::move(payload)}}.dump());
}

bool WaitHomed(zmq::socket_t& req, int64_t& ts) {
    for (int i = 0; i < 400; ++i) {
        if (SendIpc(req, "GET_STATUS", "wh", ts)["payload"].value("is_homed", false)) return true;
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return false;
}

bool WaitRunnerIdle(zmq::socket_t& req, int64_t& ts, int max_iters = 600) {
    for (int i = 0; i < max_iters; ++i) {
        const auto st = SendIpc(req, "GET_STATUS", "wi", ts)["payload"];
        if (st.value("runner_state", "") == "IDLE") return true;
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return false;
}

void CopyRealRobotYamls(const std::filesystem::path& dst) {
    std::filesystem::create_directories(dst);
    for (const char* id : kRealRobots) {
        std::filesystem::copy_file(RealRobotsDir() / (std::string(id) + ".yaml"),
                                   dst / (std::string(id) + ".yaml"),
                                   std::filesystem::copy_options::overwrite_existing);
    }
}

void WriteMixed5DofPlus1eYaml(const std::filesystem::path& dst) {
    std::filesystem::create_directories(dst.parent_path());
    std::ifstream src(std::filesystem::path(ROBOTCONTROLLER_FIXTURE_DIR) / "ndof_gantry_ppprr_5dof.yaml", std::ios::binary);
    std::string content((std::istreambuf_iterator<char>(src)), std::istreambuf_iterator<char>());
    const auto pos = content.find("safety:");
    ASSERT_NE(pos, std::string::npos);
    const std::string ext_block =
        "external_axes:\n"
        "  base_xyz_mm: [1200, 0, 300]\n"
        "  base_rpy_deg: [0, 0, 0]\n"
        "  faceplate_xyz_mm: [0, 0, 100]\n"
        "  faceplate_rpy_deg: [0, 0, 0]\n"
        "  joints:\n"
        "    - name: pos_rot\n"
        "      type: rotary\n"
        "      role: positioner\n"
        "      home_deg: 0.0\n"
        "      urdf: {origin_xyz_mm: [0, 0, 100], origin_rpy_deg: [0, 0, 0], axis: [0, 0, 1], sign: 1}\n"
        "      limits: {q_min_deg: -180, q_max_deg: 180, max_velocity_deg_s: 120, max_acceleration_deg_s2: 240, max_jerk_deg_s3: 1200}\n";
    content.insert(pos, ext_block);
    std::ofstream out_f(dst, std::ios::binary | std::ios::trunc);
    out_f << content;
}

void VerifyStraightJogMetrics(const RobotPackage& pkg, const DiscreteStepTrajectory& traj,
                              double dx, double dy, double dz,
                              double& out_max_lat_mm, double& out_max_ori_rad, double& out_max_tcp_v) {
    FkTransform fk0{};
    ASSERT_TRUE(ComputePackageFk6(pkg, traj.start_q, pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad, fk0));
    const double len = std::hypot(dx, std::hypot(dy, dz));
    const double inv_l2 = (len > 1e-9) ? (1.0 / (len * len)) : 0.0;
    const double dt_s = static_cast<double>(pkg.safety.cycle_ns) * 1.0e-9;
    out_max_lat_mm = 0.0; out_max_ori_rad = 0.0; out_max_tcp_v = 0.0;
    FkTransform prev_fk = fk0;
    for (std::size_t k = 0; k < traj.q_steps.size(); ++k) {
        FkTransform fk{};
        ASSERT_TRUE(ComputePackageFk6(pkg, traj.q_steps[k], pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad, fk));
        const double vx = fk[3] - fk0[3], vy = fk[7] - fk0[7], vz = fk[11] - fk0[11];
        const double u = std::clamp((vx * dx + vy * dy + vz * dz) * inv_l2, 0.0, 1.0);
        const double lat = std::hypot(vx - u * dx, std::hypot(vy - u * dy, vz - u * dz));
        out_max_lat_mm = std::max(out_max_lat_mm, lat);
        out_max_ori_rad = std::max(out_max_ori_rad, RotationErrorRad(fk0, fk));
        const double v_tcp = Dist3({prev_fk[3], prev_fk[7], prev_fk[11]}, {fk[3], fk[7], fk[11]}) / dt_s;
        out_max_tcp_v = std::max(out_max_tcp_v, v_tcp);
        prev_fk = fk;
    }
    EXPECT_NEAR(prev_fk[3] - fk0[3], dx, 1e-3);
    EXPECT_NEAR(prev_fk[7] - fk0[7], dy, 1e-3);
    EXPECT_NEAR(prev_fk[11] - fk0[11], dz, 1e-3);
}

// Track 2: Swept capsule collision + #5 watertight flange gap closure
TEST(RealRobotU1Debt01R3Test, Unit_Track2_SweptCollisionAndWatertightFlangeClosure) {
    const ValidatedSceneView empty_sc{1000ULL, 1ULL, {}, true};
    for (const char* id : kRealRobots) {
        const auto pkg = LoadRealPkg(id);
        const auto tool = CertifiedToolOf(pkg);
        const auto qh = Home6Of(pkg);
        const std::array<double, 11> qh11{qh[0], qh[1], qh[2], qh[3], qh[4], qh[5]};
        CollisionCheckConfig ccfg{};

        // 1) CheckPoseCollisionFree MUST support 6R urdf_ndof (not INVALID_INPUT!)
        EXPECT_EQ(CheckPoseCollisionFree(pkg, tool, qh, empty_sc, 1500ULL, ccfg, false).verdict,
                  CollisionVerdict::CLEAR) << id;

        // 2) #5 regression: large custom flange_radius_mm MUST NOT drop slot 24 or open a discontinuity gap!
        std::array<NdofCapsule3D, 16> caps{}; std::size_t n_caps = 0;
        CollisionCheckConfig custom_fl{};
        if (std::string(id) == "yaskawa_ma2010") {
            custom_fl.capsule_radii.flange_radius_mm = 70.0;
        } else if (std::string(id) == "yaskawa_gp110") {
            custom_fl.capsule_radii.flange_radius_mm = 170.0;
        } else {
            // KR10 R1420: big joint_a6 radius (90 mm) + big flange radius (50 mm) -> 80 mm wrist MUST still emit slot 24!
            custom_fl.capsule_radii.has_explicit_radii = true;
            custom_fl.capsule_radii.link_count = 6u;
            custom_fl.capsule_radii.link_radii_mm = {48.0, 44.0, 40.0, 36.0, 32.0, 90.0};
            custom_fl.capsule_radii.flange_radius_mm = 50.0;
        }
        ASSERT_TRUE(BuildNdofCapsules11(pkg, tool, qh11, caps, n_caps, &custom_fl.capsule_radii)) << id;
        ASSERT_GE(n_caps, 5u) << id;
        bool has_slot24 = false;
        std::array<double, 3> fl_mid{};
        for (std::size_t k = 0; k < n_caps; ++k) {
            if (caps[k].slot_id == 24u) {
                has_slot24 = true;
                fl_mid = {0.5 * (caps[k].p0[0] + caps[k].p1[0]),
                          0.5 * (caps[k].p0[1] + caps[k].p1[1]),
                          0.5 * (caps[k].p0[2] + caps[k].p1[2])};
            }
            if (k + 1u < n_caps) {
                EXPECT_LE(Dist3(caps[k].p1, caps[k + 1u].p0), 1e-6) << id << " gap between cap " << k << " and " << (k + 1u);
            }
        }
        EXPECT_TRUE(has_slot24) << id << " dropped flange slot 24 with custom flange_radius_mm!";
        EXPECT_EQ(CheckPoseCollisionFree(pkg, tool, qh, empty_sc, 1500ULL, custom_fl, false).verdict,
                  CollisionVerdict::CLEAR) << id;
        ValidatedSceneView fl_blk{1000ULL, 1ULL, {{"fl_probe", "fixture", fl_mid, {5.0, 5.0, 5.0}, {1, 0, 0, 0, 1, 0, 0, 0, 1}}}, true};
        EXPECT_EQ(CheckPoseCollisionFree(pkg, tool, qh, fl_blk, 1500ULL, custom_fl, false).verdict,
                  CollisionVerdict::OBB_COLLISION) << id;

        // 3) CheckPlansCollisionFree & CheckStepTrajectoryCollisionFree swept mid-step detection on 6R urdf_ndof!
        auto q_end = qh; q_end[0] += 0.25;
        SimulatedFeedbackPort fb; MotionSimRunner runner(fb);
        ASSERT_EQ(runner.LoadRobotPackageFromFile((RealRobotsDir() / (std::string(id) + ".yaml")).string()), MotionStatus::OK);
        robotcore::trajectory::JointPtp6Plan ptp{};
        ASSERT_EQ(robotcore::trajectory::PlanJointPtp6(runner.T1Limits(), {qh, q_end, 0.90}, ptp),
                  robotcore::trajectory::Ptp6PlanStatus::OK) << id;
        EXPECT_EQ(CheckPlansCollisionFree(pkg, tool, {ptp}, {false}, empty_sc, 1500ULL, ccfg).verdict,
                  CollisionVerdict::CLEAR) << id;

        // Place a thin obstacle strictly at the midpoint of the J1 sweep (misses start and end poses!)
        auto q_mid = qh; q_mid[0] += 0.125;
        FkTransform fk_mid{};
        ASSERT_TRUE(ComputePackageFk6(pkg, q_mid, tool.tcp_xyz_mm, tool.tcp_rpy_rad, fk_mid));
        ValidatedSceneView mid_sc{1000ULL, 1ULL, {{"mid_pin", "fixture", {fk_mid[3], fk_mid[7], fk_mid[11]}, {6.0, 6.0, 6.0}, {1, 0, 0, 0, 1, 0, 0, 0, 1}}}, true};
        EXPECT_EQ(CheckPoseCollisionFree(pkg, tool, qh, mid_sc, 1500ULL, ccfg, false).verdict, CollisionVerdict::CLEAR) << id;
        EXPECT_EQ(CheckPoseCollisionFree(pkg, tool, q_end, mid_sc, 1500ULL, ccfg, false).verdict, CollisionVerdict::CLEAR) << id;
        EXPECT_EQ(CheckPlansCollisionFree(pkg, tool, {ptp}, {false}, mid_sc, 1500ULL, ccfg).verdict,
                  CollisionVerdict::OBB_COLLISION) << id;

        // Build discrete step trajectory (1 ms samples) from ptp and check swept CheckStepTrajectoryCollisionFree
        DiscreteStepTrajectory dtr{}; dtr.start_q = qh; dtr.cycle_ns = pkg.safety.cycle_ns; dtr.is_t1_compatible = true; dtr.valid = true;
        const double dt_s = static_cast<double>(pkg.safety.cycle_ns) * 1.0e-9;
        auto prev_q = qh;
        for (uint64_t s = 1; s <= ptp.num_steps; ++s) {
            robotcore::trajectory::JointPtp6Sample smp{};
            ASSERT_EQ(robotcore::trajectory::SampleJointPtp6(ptp, std::min(ptp.total_duration, static_cast<double>(s) * dt_s), smp),
                      robotcore::trajectory::SampleStatus::OK);
            std::array<double, 6> qd{};
            for (std::size_t j = 0; j < 6u; ++j) qd[j] = (smp.q[j] - prev_q[j]) / dt_s;
            dtr.q_steps.push_back(smp.q); dtr.qd_steps.push_back(qd); prev_q = smp.q;
        }
        dtr.q_steps.push_back(q_end); dtr.qd_steps.push_back({});
        EXPECT_EQ(CheckStepTrajectoryCollisionFree(pkg, tool, {dtr}, {false}, empty_sc, 1500ULL, ccfg).verdict,
                  CollisionVerdict::CLEAR) << id;
        EXPECT_EQ(CheckStepTrajectoryCollisionFree(pkg, tool, {dtr}, {false}, mid_sc, 1500ULL, ccfg).verdict,
                  CollisionVerdict::OBB_COLLISION) << id;
    }

    // 4) Ultra-short flange (20 mm < fl_min_sep = 58 mm): MUST NOT false SELF_COLLISION, MUST have 0.0 mm gap (torch starts at prev),
    //    and MUST catch workpiece obstacle in the 20 mm stub even with allow_workpiece_proximity=true!
    auto short_pkg = LoadRealPkg("yaskawa_ma2010");
    short_pkg.ndof_urdf.flange_xyz_mm = {20.0, 0.0, 0.0};
    const auto qh = Home6Of(short_pkg);
    const std::array<double, 11> qh11{qh[0], qh[1], qh[2], qh[3], qh[4], qh[5]};
    const auto tool = CertifiedToolOf(short_pkg);
    std::array<NdofCapsule3D, 16> scaps{}; std::size_t sn = 0;
    ASSERT_TRUE(BuildNdofCapsules11(short_pkg, tool, qh11, scaps, sn, nullptr));
    ASSERT_GE(sn, 5u);
    for (std::size_t k = 0; k + 1u < sn; ++k) {
        EXPECT_LE(Dist3(scaps[k].p1, scaps[k + 1u].p0), 1e-6) << "Ultra-short flange left discontinuity gap!";
    }
    CollisionCheckConfig ccfg{};
    EXPECT_EQ(CheckPoseCollisionFree(short_pkg, tool, qh, empty_sc, 1500ULL, ccfg, true).verdict, CollisionVerdict::CLEAR);
    // Stub midpoint lies 10 mm from prev along torch start
    const auto& tcap = scaps[sn - 1u];
    ASSERT_TRUE(tcap.is_torch);
    const double tlen = Dist3(tcap.p0, tcap.p1);
    ASSERT_GT(tlen, 155.0);  // 20 mm stub + 150 mm torch bridged continuously
    const std::array<double, 3> stub_pt{
        tcap.p0[0] + (10.0 / tlen) * (tcap.p1[0] - tcap.p0[0]),
        tcap.p0[1] + (10.0 / tlen) * (tcap.p1[1] - tcap.p0[1]),
        tcap.p0[2] + (10.0 / tlen) * (tcap.p1[2] - tcap.p0[2])};
    ValidatedSceneView wp_sc{1000ULL, 1ULL, {{"wp_stub", "workpiece", stub_pt, {2.0, 2.0, 2.0}, {1, 0, 0, 0, 1, 0, 0, 0, 1}}}, true};
    EXPECT_EQ(CheckPoseCollisionFree(short_pkg, tool, qh, wp_sc, 1500ULL, ccfg, true).verdict, CollisionVerdict::OBB_COLLISION);
}

// Track 3: Direct unit verification of calibration solvers on all 3 real 6R urdf_ndof robots (D3=A)
TEST(RealRobotU1Debt01R3Test, Unit_Track3_CalibrationSolversOn6rUrdfRobots) {
    for (const char* id : kRealRobots) {
        const auto pkg = LoadRealPkg(id);
        const auto qh = Home6Of(pkg);
        const auto tool = CertifiedToolOf(pkg);

        // 1) ComputeAuthoritativeTcpPose matches ComputePackageFk6
        std::array<double, 3> xyz{}, rpy{};
        ASSERT_TRUE(ComputeAuthoritativeTcpPose(pkg, tool, qh, xyz, rpy)) << id;
        FkTransform fk_ref{};
        ASSERT_TRUE(ComputePackageFk6(pkg, qh, tool.tcp_xyz_mm, tool.tcp_rpy_rad, fk_ref)) << id;
        EXPECT_NEAR(xyz[0], fk_ref[3], 1e-6) << id;
        EXPECT_NEAR(xyz[1], fk_ref[7], 1e-6) << id;
        EXPECT_NEAR(xyz[2], fk_ref[11], 1e-6) << id;

        // 2) SolveTcpPivotCalibration (4-pt SVD TCP Pivot)
        const std::array<double, 3> true_tcp{12.0, -8.0, 145.0};
        FkTransform fk_p0{};
        ASSERT_TRUE(ComputePackageFk6(pkg, qh, true_tcp, {0.0, 0.0, 0.0}, fk_p0)) << id;
        const std::array<double, 3> piv{fk_p0[3], fk_p0[7], fk_p0[11]};
        std::vector<std::array<double, 6>> piv_qs;
        const std::array<std::array<double, 3>, 5> tilts = {{{0.0, 0.0, 0.0}, {0.22, 0.15, 0.10}, {-0.20, 0.18, -0.12}, {0.15, -0.22, 0.18}, {-0.18, -0.16, -0.20}}};
        for (const auto& t : tilts) {
            const double cr = std::cos(t[0]), sr = std::sin(t[0]), cp = std::cos(t[1]), sp = std::sin(t[1]), cy = std::cos(t[2]), sy = std::sin(t[2]);
            const std::array<double, 9> dr{cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr,
                                           sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr,
                                           -sp, cp * sr, cp * cr};
            FkTransform tgt = fk_p0;
            for (int r = 0; r < 3; ++r) {
                for (int c = 0; c < 3; ++c) {
                    double s = 0.0;
                    for (int k = 0; k < 3; ++k) s += dr[static_cast<std::size_t>(3 * r + k)] * fk_p0[static_cast<std::size_t>(4 * k + c)];
                    tgt[static_cast<std::size_t>(4 * r + c)] = s;
                }
            }
            tgt[3] = piv[0]; tgt[7] = piv[1]; tgt[11] = piv[2];
            std::array<double, 6> qs{};
            ASSERT_TRUE(SolvePackageNearestIk6(pkg, tgt, true_tcp, {0.0, 0.0, 0.0}, qh, qs)) << id;
            piv_qs.push_back(qs);
        }
        TcpCalibrationResult tcp_res{};
        ASSERT_EQ(SolveTcpPivotCalibration(pkg, piv_qs, 1.0, tcp_res), CalibrationStatus::OK) << id;
        EXPECT_NEAR(tcp_res.tcp_xyz_mm[0], true_tcp[0], 0.1) << id;
        EXPECT_NEAR(tcp_res.tcp_xyz_mm[1], true_tcp[1], 0.1) << id;
        EXPECT_NEAR(tcp_res.tcp_xyz_mm[2], true_tcp[2], 0.1) << id;

        // 3) SolveTcpOrientationAbc2Point (TCP ABC)
        FkTransform fk_ref_tcp{};
        ASSERT_TRUE(ComputePackageFk6(pkg, qh, tool.tcp_xyz_mm, {0.0, 0.0, 0.0}, fk_ref_tcp)) << id;
        auto make_shift_q = [&](double dx, double dy, double dz) {
            FkTransform tgt = fk_ref_tcp;
            tgt[3] += dx; tgt[7] += dy; tgt[11] += dz;
            std::array<double, 6> qo{};
            EXPECT_TRUE(SolvePackageNearestIk6(pkg, tgt, tool.tcp_xyz_mm, {0.0, 0.0, 0.0}, qh, qo)) << id;
            return qo;
        };
        const auto q_negx = make_shift_q(40.0 * fk_ref_tcp[0], 40.0 * fk_ref_tcp[4], 40.0 * fk_ref_tcp[8]);
        const auto q_negy = make_shift_q(40.0 * fk_ref_tcp[1], 40.0 * fk_ref_tcp[5], 40.0 * fk_ref_tcp[9]);
        TcpOrientationAbcResult abc_res{};
        ASSERT_EQ(SolveTcpOrientationAbc2Point(pkg, tool.tcp_xyz_mm, qh, q_negx, q_negy, abc_res), CalibrationStatus::OK) << id;
        EXPECT_LT(abc_res.roundtrip_frobenius, 1e-6) << id;
        EXPECT_NEAR(abc_res.xy_angle_deg, 90.0, 0.2) << id;

        // 4) SolveHandEyeAxXbFromJoints (Hand-Eye AX=XB)
        // True T_flange_sensor = translate(35, -20, 45) * rotZ(15 deg); fixed target in base = translate(900, 150, 700)
        const double cz = std::cos(0.25), sz = std::sin(0.25);
        const std::array<double, 16> x_true{cz, -sz, 0, 35.0, sz, cz, 0, -20.0, 0, 0, 1, 45.0, 0, 0, 0, 1};
        const std::array<double, 16> t_bt{1, 0, 0, 900.0, 0, 1, 0, 150.0, 0, 0, 1, 700.0, 0, 0, 0, 1};
        auto inv_se3 = [](const std::array<double, 16>& m) {
            std::array<double, 16> inv{0,0,0,0, 0,0,0,0, 0,0,0,0, 0,0,0,1};
            for (int r = 0; r < 3; ++r) {
                for (int c = 0; c < 3; ++c) inv[static_cast<std::size_t>(4 * r + c)] = m[static_cast<std::size_t>(4 * c + r)];
                inv[static_cast<std::size_t>(4 * r + 3)] = -(inv[static_cast<std::size_t>(4 * r)] * m[3] +
                                                            inv[static_cast<std::size_t>(4 * r + 1)] * m[7] +
                                                            inv[static_cast<std::size_t>(4 * r + 2)] * m[11]);
            }
            return inv;
        };
        auto mul_se3 = [](const std::array<double, 16>& a, const std::array<double, 16>& b) {
            std::array<double, 16> c{};
            for (int r = 0; r < 4; ++r)
                for (int col = 0; col < 4; ++col)
                    for (int k = 0; k < 4; ++k) c[static_cast<std::size_t>(4 * r + col)] += a[static_cast<std::size_t>(4 * r + k)] * b[static_cast<std::size_t>(4 * k + col)];
            return c;
        };
        std::vector<std::array<double, 6>> he_qs = {
            qh,
            {qh[0] + 0.30, qh[1] + 0.10, qh[2] - 0.12, qh[3] + 0.45, qh[4] - 0.25, qh[5] + 0.30},
            {qh[0] - 0.25, qh[1] - 0.12, qh[2] + 0.15, qh[3] - 0.40, qh[4] + 0.20, qh[5] - 0.45},
            {qh[0] + 0.18, qh[1] + 0.15, qh[2] + 0.10, qh[3] + 0.35, qh[4] + 0.30, qh[5] + 0.50},
            {qh[0] - 0.32, qh[1] + 0.08, qh[2] - 0.14, qh[3] - 0.50, qh[4] - 0.20, qh[5] - 0.35}};
        std::vector<std::array<double, 16>> b_seq;
        for (const auto& q : he_qs) {
            FkTransform bf{};
            ASSERT_TRUE(ComputePackageFk6(pkg, q, {0, 0, 0}, {0, 0, 0}, bf)) << id;
            b_seq.push_back(mul_se3(inv_se3(mul_se3(bf, x_true)), t_bt));
        }
        PersistedSensorCalib he_out{};
        ASSERT_EQ(SolveHandEyeAxXbFromJoints(pkg, "laser_u1", he_qs, b_seq, he_out), CalibrationStatus::OK) << id;
        EXPECT_NEAR(he_out.T_flange_sensor[3], 35.0, 0.2) << id;
        EXPECT_NEAR(he_out.T_flange_sensor[7], -20.0, 0.2) << id;
        EXPECT_NEAR(he_out.T_flange_sensor[11], 45.0, 0.2) << id;
    }

    // 5) REAL-ROBOT-U1-DEBT-02 #6: Non-6R packages (5-DOF PPPRR gantry, 9-DOF track/positioner, and synthetic 6-DOF mixed 5-DOF+1E)
    //    MUST fail closed across ComputeAuthoritativeTcpPose and all 6R calibration solvers without mutating outputs!
    const auto mixed_cal_dir = MakeScratch("non6r_calib");
    const auto mixed_cal_path = mixed_cal_dir / "gantry_5dof_plus_1e.yaml";
    WriteMixed5DofPlus1eYaml(mixed_cal_path);
    const std::vector<std::filesystem::path> non6r_paths = {
        std::filesystem::path(ROBOTCONTROLLER_FIXTURE_DIR) / "ndof_gantry_ppprr_5dof.yaml",
        std::filesystem::path(ROBOTCONTROLLER_FIXTURE_DIR) / "ndof_workcell_6r_track_pos_9dof.yaml",
        mixed_cal_path};
    for (const auto& non6r_path : non6r_paths) {
        const std::string tag = non6r_path.filename().string();
        RobotPackage npkg{};
        ASSERT_TRUE(LoadRobotPackage(non6r_path.string(), npkg).ok) << tag;
        ASSERT_FALSE(IsArm6Package(npkg)) << tag;
        const auto tool = CertifiedToolOf(npkg);
        const std::array<double, 6> qz{};
        std::array<double, 3> xyz{11.0, 22.0, 33.0}, rpy{0.1, 0.2, 0.3};
        EXPECT_FALSE(ComputeAuthoritativeTcpPose(npkg, tool, qz, xyz, rpy)) << tag;
        EXPECT_DOUBLE_EQ(xyz[0], 11.0) << tag;
        EXPECT_DOUBLE_EQ(rpy[2], 0.3) << tag;

        const std::vector<std::array<double, 6>> four_qs(4u, qz);
        TcpCalibrationResult tcp_neg{};
        EXPECT_EQ(SolveTcpPivotCalibration(npkg, four_qs, 2.0, tcp_neg), CalibrationStatus::FK_FAILED) << tag;
        TcpOrientationAbcResult abc_neg{};
        EXPECT_EQ(SolveTcpOrientationAbc2Point(npkg, tool.tcp_xyz_mm, qz, qz, qz, abc_neg), CalibrationStatus::FK_FAILED) << tag;
        const std::array<double, 16> id4{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
        PersistedSensorCalib he_neg{};
        EXPECT_EQ(SolveHandEyeAxXbFromJoints(npkg, "laser_neg", four_qs, std::vector<std::array<double, 16>>(4u, id4), he_neg),
                  CalibrationStatus::FK_FAILED) << tag;
    }
}

// Track 4: Long straight Cartesian jog (200..500 mm) + near-singularity + hard-singularity fail-closed
TEST(RealRobotU1Debt01R3Test, Unit_Track4_LongStraightCartesianJogAndSingularityOn3RealRobots) {
    struct Scenario { double dx, dy, dz, sc; };
    const std::array<Scenario, 4> cases = {{
        {0.0, 450.0, 0.0, 0.25},
        {0.0, 500.0, 0.0, 0.05},
        {0.0, 300.0, -200.0, 0.20},
        {300.0, 0.0, 0.0, 0.25}
    }};

    for (const char* id : kRealRobots) {
        const auto yaml = (RealRobotsDir() / (std::string(id) + ".yaml")).string();
        SimulatedFeedbackPort fb; MotionSimRunner runner(fb, nullptr, 500000000ULL);
        ASSERT_EQ(runner.LoadRobotPackageFromFile(yaml), MotionStatus::OK) << id;
        ASSERT_EQ(runner.StartHoming(), MotionStatus::OK) << id;
        ASSERT_EQ(runner.RunUntilSettled(), MotionStatus::OK) << id;
        const auto& pkg = runner.Package();
        const auto qh = runner.CurrentJointPositions();

        // Verify ComputePackageJacobian6 matches central finite-difference of ComputePackageFk6 (full 6x6 rows 0..5!)
        robotcore::kinematics::GeometricJacobian jac{};
        ASSERT_TRUE(ComputePackageJacobian6(pkg, qh, pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad, jac)) << id;
        FkTransform f0{};
        ASSERT_TRUE(ComputePackageFk6(pkg, qh, pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad, f0)) << id;
        const double eps = 1.0e-6;
        for (std::size_t j = 0; j < 6u; ++j) {
            auto qp = qh, qm = qh; qp[j] += eps; qm[j] -= eps;
            FkTransform fp{}, fm{};
            ASSERT_TRUE(ComputePackageFk6(pkg, qp, pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad, fp));
            ASSERT_TRUE(ComputePackageFk6(pkg, qm, pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad, fm));
            EXPECT_NEAR(jac[j], (fp[3] - fm[3]) / (2.0 * eps), 1e-3) << id << " lin x j=" << j;
            EXPECT_NEAR(jac[6u + j], (fp[7] - fm[7]) / (2.0 * eps), 1e-3) << id << " lin y j=" << j;
            EXPECT_NEAR(jac[12u + j], (fp[11] - fm[11]) / (2.0 * eps), 1e-3) << id << " lin z j=" << j;
            // Spatial angular velocity [omega_j]_x = ((R_p - R_m) / (2*eps)) * R_0^T
            double s[3][3]{};
            for (int r = 0; r < 3; ++r) {
                for (int c = 0; c < 3; ++c) {
                    double acc = 0.0;
                    for (int k = 0; k < 3; ++k) {
                        const double dr = (fp[static_cast<std::size_t>(4 * r + k)] - fm[static_cast<std::size_t>(4 * r + k)]) / (2.0 * eps);
                        acc += dr * f0[static_cast<std::size_t>(4 * c + k)];
                    }
                    s[r][c] = acc;
                }
            }
            const double wx = 0.5 * (s[2][1] - s[1][2]), wy = 0.5 * (s[0][2] - s[2][0]), wz = 0.5 * (s[1][0] - s[0][1]);
            EXPECT_NEAR(jac[18u + j], wx, 1e-4) << id << " ang x j=" << j;
            EXPECT_NEAR(jac[24u + j], wy, 1e-4) << id << " ang y j=" << j;
            EXPECT_NEAR(jac[30u + j], wz, 1e-4) << id << " ang z j=" << j;
        }

        for (std::size_t ci = 0; ci < cases.size(); ++ci) {
            const auto& c = cases[ci];
            DiscreteStepTrajectory traj{}; TwaJogDiagnostics diag{};
            ASSERT_EQ(PlanTwaCartesianJog(pkg, runner.T1Limits(), qh, c.dx, c.dy, c.dz, c.sc, traj, &diag),
                      MotionStatus::OK) << id << " case " << ci;
            EXPECT_EQ(diag.singularity_steps, 0u) << id << " case " << ci;
            EXPECT_GT(traj.q_steps.size(), 1000u) << id << " case " << ci;

            double max_lat = 0.0, max_ori = 0.0, max_v = 0.0;
            VerifyStraightJogMetrics(pkg, traj, c.dx, c.dy, c.dz, max_lat, max_ori, max_v);
            EXPECT_LT(max_lat, 0.1) << id << " case " << ci << " lat=" << max_lat;
            EXPECT_LT(max_ori, 0.01) << id << " case " << ci << " ori_rad=" << max_ori;
            EXPECT_LE(max_v, 250.0 + 1e-3) << id << " case " << ci;
            EXPECT_EQ(ValidateDiscreteTrajectoryForMode(pkg, traj, qh, true), MotionStatus::OK) << id << " case " << ci;
        }

        // Execute live via MotionSimRunner::StartJogCartesian (+350 mm Y) through RtCycle/SafetyShield!
        FkTransform fk_s{};
        ASSERT_TRUE(ComputePackageFk6(pkg, qh, pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad, fk_s));
        ASSERT_EQ(runner.StartJogCartesian(0.0, 350.0, 0.0, 0.25, "long-y-350"), MotionStatus::OK) << id;
        double live_max_lat = 0.0, live_max_ori = 0.0;
        while (runner.State() != RunnerState::IDLE) {
            ASSERT_EQ(runner.RefreshJogKeepalive(), MotionStatus::OK) << id;
            ASSERT_EQ(runner.StepCycle(), MotionStatus::OK) << id;
            FkTransform fkc{};
            ASSERT_TRUE(ComputePackageFk6(pkg, runner.CurrentJointPositions(), pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad, fkc));
            const double vy = fkc[7] - fk_s[7];
            const double u = std::clamp(vy / 350.0, 0.0, 1.0);
            live_max_lat = std::max(live_max_lat, std::hypot(fkc[3] - fk_s[3], std::hypot(vy - u * 350.0, fkc[11] - fk_s[11])));
            live_max_ori = std::max(live_max_ori, RotationErrorRad(fk_s, fkc));
        }
        FkTransform fk_e{};
        ASSERT_TRUE(ComputePackageFk6(pkg, runner.CurrentJointPositions(), pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad, fk_e));
        EXPECT_NEAR(fk_e[7] - fk_s[7], 350.0, 1e-3) << id;
        EXPECT_LT(live_max_lat, 0.1) << id;
        EXPECT_LT(live_max_ori, 0.01) << id;

        // Hard singularity (J5 = 0) MUST fail closed with SAFETY_REJECTED and zero out_traj mutation!
        auto q_sing0 = qh; q_sing0[4] = 0.0;
        DiscreteStepTrajectory sentinel{}; sentinel.cycle_ns = 999ULL;
        EXPECT_EQ(PlanTwaCartesianJog(pkg, runner.T1Limits(), q_sing0, 20.0, 0.0, 0.0, 0.20, sentinel),
                  MotionStatus::SAFETY_REJECTED) << id;
        EXPECT_EQ(sentinel.cycle_ns, 999ULL) << id;

        // Near-singularity (0.005 < sigma_min < 0.05, e.g., J5 = 3.0 deg) MUST engage smooth SolveArm3Dls + velocity scaling!
        auto q_near = qh;
        q_near[4] = (qh[4] < 0.0) ? (-3.0 * kPi / 180.0) : (3.0 * kPi / 180.0);
        double sv_near = 0.0;
        ASSERT_EQ(robotcore::kinematics::ComputeNdofHomogeneousTaskSigmaMin(
                      pkg.ndof_urdf, {q_near[0], q_near[1], q_near[2], q_near[3], q_near[4], q_near[5]},
                      pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad, 1000.0, sv_near),
                  robotcore::kinematics::NdofStatus::OK) << id;
        ASSERT_GT(sv_near, pkg.safety.sigma_min_threshold) << id << " sv_near=" << sv_near;
        ASSERT_LT(sv_near, 0.05) << id << " sv_near=" << sv_near;
        DiscreteStepTrajectory near_tr{}; TwaJogDiagnostics near_dg{};
        ASSERT_EQ(PlanTwaCartesianJog(pkg, runner.T1Limits(), q_near, 0.0, 15.0, 0.0, 0.20, near_tr, &near_dg),
                  MotionStatus::OK) << id;
        EXPECT_GT(near_dg.singularity_steps, 0u) << id;
        EXPECT_GT(near_dg.dls_steps, 0u) << id;
        EXPECT_LT(near_dg.min_velocity_scale, 1.0) << id;
        EXPECT_EQ(ValidateDiscreteTrajectoryForMode(pkg, near_tr, q_near, true), MotionStatus::OK) << id;

        // REAL-ROBOT-U1-DEBT-02 #2: WeldPathConfigPlanner on 6R urdf_ndof (incl. KR10 R1420 joints[5].origin_xyz_mm=[80,0,0], flange=[0,0,0])
        FkTransform wp_fk0{};
        ASSERT_TRUE(ComputePackageFk6(pkg, qh, pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad, wp_fk0)) << id;
        const auto wp_q0 = FkToQuatWxyz(wp_fk0);
        const robotcore::trajectory::CartesianPose p_start{{wp_fk0[3], wp_fk0[7], wp_fk0[11]}, wp_q0};
        const robotcore::trajectory::CartesianPose p_goal{{wp_fk0[3], wp_fk0[7] + 40.0, wp_fk0[11]}, wp_q0};
        const std::vector<WeldPathSegmentSpec> wsegs = {{WeldSegKind::MOVE_L, p_goal, {}, 25.0, 150.0, 900.0, 0.0}};
        ContinuousWeldTrajectory wtraj{};
        EXPECT_EQ(PlanContinuousWeldPath(pkg, p_start, wsegs, qh, true, 0.0, wtraj), WeldPathPlanStatus::OK) << id;
        EXPECT_GT(wtraj.q_steps.size(), 100u) << id;
    }

    // REAL-ROBOT-U1-DEBT-02 #1: jacobian_linear_scale_mm < 100.0 (e.g. 50.0) MUST match SafetyShield without clamping to 100.0!
    {
        auto pkg50 = LoadRealPkg("yaskawa_ma2010");
        SimulatedFeedbackPort fb50; MotionSimRunner runner50(fb50);
        ASSERT_EQ(runner50.LoadRobotPackageFromFile((RealRobotsDir() / "yaskawa_ma2010.yaml").string()), MotionStatus::OK);
        // Find a valid joint pose near arm reach boundary where sigma_min(50 mm) > sigma_min(100 mm)
        std::array<double, 6> q_scale = Home6Of(pkg50);
        double sv50 = 0.0, sv100 = 0.0;
        bool found_sep = false;
        for (double j3_deg : {68.0, 72.0, 75.0, 77.0, 79.0}) {
            auto cand = Home6Of(pkg50);
            cand[1] = 0.0; cand[2] = j3_deg * kPi / 180.0; cand[4] = -55.0 * kPi / 180.0;
            const std::array<double, 11> c11{cand[0], cand[1], cand[2], cand[3], cand[4], cand[5]};
            double a50 = 0.0, a100 = 0.0;
            if (robotcore::kinematics::ComputeNdofHomogeneousTaskSigmaMin(pkg50.ndof_urdf, c11, pkg50.safety.tcp_xyz_mm, pkg50.safety.tcp_rpy_rad, 50.0, a50) == robotcore::kinematics::NdofStatus::OK &&
                robotcore::kinematics::ComputeNdofHomogeneousTaskSigmaMin(pkg50.ndof_urdf, c11, pkg50.safety.tcp_xyz_mm, pkg50.safety.tcp_rpy_rad, 100.0, a100) == robotcore::kinematics::NdofStatus::OK &&
                a50 > a100 + 1.0e-3) {
                q_scale = cand; sv50 = a50; sv100 = a100; found_sep = true; break;
            }
        }
        ASSERT_TRUE(found_sep) << "Expected pose separating sigma_min(50mm) vs sigma_min(100mm)";
        pkg50.safety.jacobian_linear_scale_mm = 50.0;
        pkg50.safety.sigma_min_threshold = 0.5 * (sv50 + sv100);
        DiscreteStepTrajectory tr50{};
        EXPECT_EQ(PlanTwaCartesianJog(pkg50, runner50.T1Limits(), q_scale, 0.0, 5.0, 0.0, 0.20, tr50), MotionStatus::OK)
            << "sv50=" << sv50 << " sv100=" << sv100 << " thresh=" << pkg50.safety.sigma_min_threshold;
        EXPECT_EQ(ValidateDiscreteTrajectoryForMode(pkg50, tr50, q_scale, true), MotionStatus::OK);
    }
}

// Track 1 + Track 3 + Track 4 IPC E2E on all 3 real robots:
// SeamTracking live offset + T_base_flange parity + hot-kill + ScanToWeld + Pose6D + WorkspaceZones JOG_CARTESIAN
TEST(RealRobotU1Debt01R3Test, Unit_IpcE2E_SeamTrackingScanToWeldPose6DAndZonesOn3RealRobots) {
    const auto base = MakeScratch("ipc_e2e");
    const auto pkg_dir = base / "pkgs", jobs_dir = base / "jobs", tools_dir = base / "tools",
               data_dir = base / "data", pin_dir = base / "pins";
    CopyRealRobotYamls(pkg_dir);
    std::filesystem::copy_file(std::filesystem::path(ROBOTCONTROLLER_FIXTURE_DIR) / "ndof_gantry_ppprr_5dof.yaml",
                               pkg_dir / "ndof_gantry_ppprr_5dof.yaml", std::filesystem::copy_options::overwrite_existing);
    std::filesystem::copy_file(std::filesystem::path(ROBOTCONTROLLER_FIXTURE_DIR) / "ndof_workcell_6r_track_pos_9dof.yaml",
                               pkg_dir / "ndof_workcell_6r_track_pos_9dof.yaml", std::filesystem::copy_options::overwrite_existing);
    WriteMixed5DofPlus1eYaml(pkg_dir / "gantry_5dof_plus_1e.yaml");
    std::filesystem::create_directories(jobs_dir);
    std::filesystem::create_directories(tools_dir);
    std::filesystem::create_directories(pin_dir);

    zmq::context_t ctx(1);
    zmq::socket_t perc_rep(ctx, zmq::socket_type::rep);
    perc_rep.set(zmq::sockopt::linger, 0);
    perc_rep.bind("tcp://127.0.0.1:0");
    const std::string perc_ep = perc_rep.get(zmq::sockopt::last_endpoint);

    std::atomic<bool> stop_perc{false}, drop_perc{false};
    std::atomic<uint64_t> track_polls{0ULL};
    std::atomic<bool> saw_non_identity_flange{false};
    nlohmann::json mock_world = nlohmann::json::object();
    uint64_t prop_seq = 0;

    std::thread perc_thr([&]() {
        while (!stop_perc.load(std::memory_order_acquire)) {
            zmq::pollitem_t it{perc_rep.handle(), 0, ZMQ_POLLIN, 0};
            zmq::poll(&it, 1, std::chrono::milliseconds(5));
            if ((it.revents & ZMQ_POLLIN) == 0) continue;
            zmq::message_t m;
            if (!perc_rep.recv(m, zmq::recv_flags::dontwait)) continue;
            if (drop_perc.load(std::memory_order_acquire)) {
                // Hold silence past timeout so controller enters PERCEPTION_OFFLINE
                for (int w = 0; w < 20 && !stop_perc.load(); ++w) std::this_thread::sleep_for(std::chrono::milliseconds(5));
                continue;
            }
            const auto r = nlohmann::json::parse(m.to_string(), nullptr, false);
            const std::string cid = r.value("correlation_id", ""), t = r.value("type", "");
            nlohmann::json reply;
            if (t == "SET_WORLD_SNAPSHOT") {
                mock_world = r["payload"]["world_snapshot"];
                reply = {{"schema_version", "perception-ipc/0.1"}, {"type", "WORLD_SNAPSHOT_ACK"}, {"correlation_id", cid}, {"ts_ms", 10}, {"payload", {{"ok", true}, {"scene_revision", mock_world["scene_revision"]}}}};
            } else if (t == "SCAN_EXTRACT_SEAM") {
                const std::string wpf = r["payload"].value("workpiece_frame_id", "");
                std::array<double, 16> tf{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
                for (const auto& f : mock_world["frames"]) if (f.value("frame_id", "") == wpf) tf = f["transform_parent_to_frame"].get<std::array<double, 16>>();
                nlohmann::json sp = {
                    {"schema_version", "seam-proposal/0.1"}, {"proposal_id", "prop_" + std::to_string(++prop_seq)},
                    {"project_id", "p_d01"}, {"scan_asset_id", "s_d01"}, {"workpiece_frame_id", wpf}, {"seam_id", "sm_01"},
                    {"weld_side", "center"}, {"review_status", "proposal"},
                    {"model_id", "ransac_v1"}, {"model_version", "0.1.0"}, {"ts_ns", 2000000000ULL + prop_seq},
                    {"scene_revision", mock_world["scene_revision"]}, {"scan_revision", prop_seq}, {"confidence", 0.94},
                    {"rms_residual_mm", 0.12}, {"inference_ms", 1.1}, {"units", {{"length", "mm"}, {"angle", "rad"}}},
                    {"T_base_workpiece", tf}, {"seam_points_wp_mm", {{0.0, 0.0, 0.0}, {24.0, 0.0, 0.0}}},
                    {"surface_normal_wp", {0.0, 0.0, 1.0}}, {"seam_tangent_wp", {1.0, 0.0, 0.0}}};
                reply = {{"schema_version", "perception-ipc/0.1"}, {"type", "SEAM_PROPOSAL"}, {"correlation_id", cid}, {"ts_ms", 10}, {"payload", {{"ok", true}, {"seam_proposal", std::move(sp)}, {"world_snapshot", mock_world}}}};
            } else if (t == "LOCATE_WORKPIECE_6D") {
                const std::string wpf = r["payload"].value("workpiece_frame_id", "");
                std::array<double, 16> tf{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
                for (const auto& f : mock_world["frames"]) if (f.value("frame_id", "") == wpf) tf = f["transform_parent_to_frame"].get<std::array<double, 16>>();
                const std::array<std::array<double, 3>, 2> wp_pts = {{{0.0, 0.0, 0.0}, {20.0, 0.0, 0.0}}};
                nlohmann::json base_pts = nlohmann::json::array();
                for (const auto& pw : wp_pts) {
                    base_pts.push_back({tf[0] * pw[0] + tf[1] * pw[1] + tf[2] * pw[2] + tf[3],
                                        tf[4] * pw[0] + tf[5] * pw[1] + tf[6] * pw[2] + tf[7],
                                        tf[8] * pw[0] + tf[9] * pw[1] + tf[10] * pw[2] + tf[11]});
                }
                nlohmann::json pp = {
                    {"schema_version", "workpiece-pose/0.1"}, {"proposal_id", "wp6d_" + std::to_string(++prop_seq)},
                    {"workpiece_frame_id", wpf}, {"review_status", "proposal"},
                    {"model_id", "icp_6d_v1"}, {"model_version", "0.1.0"},
                    {"ts_ns", 3000000000ULL + prop_seq}, {"scene_revision", mock_world["scene_revision"]},
                    {"confidence", 0.96}, {"rms_residual_mm", 0.10}, {"inlier_ratio", 0.92},
                    {"T_base_workpiece", tf}, {"seam_points_wp_mm", wp_pts}, {"localized_seam_base_mm", std::move(base_pts)}};
                reply = {{"schema_version", "perception-ipc/0.1"}, {"type", "WORKPIECE_POSE_PROPOSAL"}, {"correlation_id", cid}, {"ts_ms", 10}, {"payload", {{"ok", true}, {"workpiece_pose_proposal", std::move(pp)}, {"world_snapshot", mock_world}}}};
            } else if (t == "LASER_PROFILE_TRACK") {
                const auto& pl = r["payload"];
                if (pl.contains("T_base_flange") && pl["T_base_flange"].is_array() && pl["T_base_flange"].size() == 16u) {
                    const double tx = pl["T_base_flange"][3].get<double>();
                    const double tz = pl["T_base_flange"][11].get<double>();
                    if (std::hypot(tx, tz) > 200.0) saw_non_identity_flange.store(true, std::memory_order_release);
                }
                track_polls.fetch_add(1ULL, std::memory_order_relaxed);
                const uint64_t pts = pl.value("ts_ns", 1ULL);
                const double rx = pl.value("root_x_mm", 0.0), rz = pl.value("root_z_mm", 0.0);
                nlohmann::json pr = {
                    {"schema_version", "seam-track-proposal/0.1"}, {"review_status", "proposal"},
                    {"ts_ns", pts}, {"valid", true}, {"tracking_lost", false},
                    {"lateral_offset_mm", rx}, {"height_offset_mm", rz}, {"confidence", 0.95}, {"lost_frames", 0u}};
                reply = {{"schema_version", "perception-ipc/0.1"}, {"type", "LASER_TRACK_PROPOSAL"}, {"correlation_id", cid}, {"ts_ms", 10}, {"payload", {{"ok", true}, {"proposal", std::move(pr)}}}};
            } else {
                reply = {{"schema_version", "perception-ipc/0.1"}, {"type", "PONG"}, {"correlation_id", cid}, {"ts_ms", 10}, {"payload", {{"ok", true}}}};
            }
            perc_rep.send(zmq::buffer(reply.dump()), zmq::send_flags::none);
        }
    });
    struct Guard { std::atomic<bool>& f; std::thread& t; ~Guard() { f.store(true); if (t.joinable()) t.join(); } } g{stop_perc, perc_thr};

    ControllerDaemonConfig cfg{};
    cfg.rep_endpoint = "tcp://127.0.0.1:0"; cfg.pub_endpoint = "tcp://127.0.0.1:0";
    cfg.perception_rep_endpoint = perc_ep; cfg.packages_dir = pkg_dir; cfg.jobs_dir = jobs_dir;
    cfg.tools_dir = tools_dir; cfg.data_root = data_dir; cfg.sim_pin_dir = pin_dir;
    cfg.session_id = "debt01_ipc"; cfg.cycle_sleep_us = 300; cfg.disk_probe_fn = &HealthyDisk;
    ControllerDaemonHost host(cfg);
    ASSERT_EQ(host.StartAsync(), DaemonStatus::OK);

    zmq::socket_t req(ctx, zmq::socket_type::req);
    req.set(zmq::sockopt::linger, 0); req.set(zmq::sockopt::rcvtimeo, 4000);
    req.connect(host.BoundRepEndpoint());
    int64_t ts = 1;

    for (const char* id : kRealRobots) {
        ASSERT_EQ(SendIpc(req, "SELECT_ROBOT_MODEL", std::string("sel-") + id, ts, {{"model_id", id}}).value("type", ""), "SELECT_ROBOT_MODEL_ACK") << id;
        ASSERT_EQ(SendIpc(req, "START_HOMING", std::string("hm-") + id, ts).value("type", ""), "HOMING_STATE") << id;
        ASSERT_TRUE(WaitHomed(req, ts)) << id;

        // Track 1: allow_seam_offset == true on all 3 real robots
        const auto st0 = SendIpc(req, "GET_SEAM_TRACKING_STATE", std::string("st0-") + id, ts)["payload"];
        EXPECT_TRUE(st0.value("allow_seam_offset", false)) << id;
        EXPECT_EQ(st0.value("active_ik_solver", ""), "NUMERICAL") << id;

        const auto jp0 = SendIpc(req, "GET_JOINT_POSITIONS", std::string("jp-") + id, ts)["payload"];
        const auto home_xyz = jp0["tcp_xyz_mm"].get<std::array<double, 3>>();

        // Track 3: Base 3pt calibration using live FK (no point_base_mm on first point!), then ScanToWeld + Pose6D!
        const std::string wpf = std::string("wp_") + id;
        ASSERT_EQ(SendIpc(req, "START_BASE_CALIBRATION", "bc0", ts, {{"frame_id", wpf}}).value("type", ""), "BASE_CALIBRATION_STARTED") << id;
        ASSERT_EQ(SendIpc(req, "RECORD_BASE_POINT", "bp0", ts).value("type", ""), "BASE_POINT_RECORDED") << id;
        ASSERT_EQ(SendIpc(req, "RECORD_BASE_POINT", "bp1", ts, {{"point_base_mm", {home_xyz[0], home_xyz[1] + 60.0, home_xyz[2]}}}).value("type", ""), "BASE_POINT_RECORDED") << id;
        ASSERT_EQ(SendIpc(req, "RECORD_BASE_POINT", "bp2", ts, {{"point_base_mm", {home_xyz[0] + 60.0, home_xyz[1], home_xyz[2]}}}).value("type", ""), "BASE_POINT_RECORDED") << id;
        ASSERT_EQ(SendIpc(req, "FINISH_BASE_CALIBRATION", "bcf", ts).value("type", ""), "BASE_CALIBRATION_FINISHED") << id;

        // Track 3 (#6): Direct IPC CALIBRATE_BASE_INDIRECT_4PT using joint_samples_rad on all 3 real 6R urdf_ndof robots!
        {
            const auto pkg_i = LoadRealPkg(id);
            const auto qh_i = Home6Of(pkg_i);
            FkTransform fk_i{};
            ASSERT_TRUE(ComputePackageFk6(pkg_i, qh_i, pkg_i.safety.tcp_xyz_mm, pkg_i.safety.tcp_rpy_rad, fk_i)) << id;
            const std::array<std::array<double, 3>, 4> cad4 = {{{0.0, 0.0, 0.0}, {80.0, 0.0, 0.0}, {0.0, 80.0, 0.0}, {40.0, 40.0, 50.0}}};
            nlohmann::json j_samples = nlohmann::json::array();
            for (const auto& cp : cad4) {
                FkTransform tgt = fk_i;
                tgt[3] += cp[0]; tgt[7] += cp[1]; tgt[11] += cp[2];
                std::array<double, 6> qs{};
                ASSERT_TRUE(SolvePackageNearestIk6(pkg_i, tgt, pkg_i.safety.tcp_xyz_mm, pkg_i.safety.tcp_rpy_rad, qh_i, qs)) << id;
                j_samples.push_back(qs);
            }
            const auto b4_rep = SendIpc(req, "CALIBRATE_BASE_INDIRECT_4PT", std::string("b4-") + id, ts, {
                {"frame_id", std::string("wp4_") + id}, {"cad_points_wp_mm", cad4}, {"joint_samples_rad", j_samples}});
            ASSERT_EQ(b4_rep.value("type", ""), "BASE_INDIRECT_CALIBRATED") << id << ": " << b4_rep.dump();
            EXPECT_LT(b4_rep["payload"].value("rms_error_mm", 99.0), 0.2) << id;
            const auto b4_xyz = b4_rep["payload"]["base_xyz_mm"].get<std::array<double, 3>>();
            EXPECT_NEAR(b4_xyz[0], fk_i[3], 0.2) << id;
            EXPECT_NEAR(b4_xyz[1], fk_i[7], 0.2) << id;
            EXPECT_NEAR(b4_xyz[2], fk_i[11], 0.2) << id;
        }

        ASSERT_EQ(SendIpc(req, "SET_WELD_RECIPE", "rec", ts, {
            {"recipe_id", "mig_d01"}, {"wire_feed_mm_min", 6500.0}, {"voltage_v", 21.5}, {"current_a", 185.0},
            {"travel_speed_mm_s", 35.0}, {"crater_wire_feed_mm_min", 4000.0}, {"crater_voltage_v", 18.0},
            {"preflow_ms", 2.0}, {"crater_fill_ms", 2.0}, {"postflow_ms", 2.0}}).value("type", ""), "WELD_RECIPE_ACK") << id;

        // ScanToWeld: clear scene -> accept OK
        const auto sc_ok = SendIpc(req, "SCAN_START", "sc0", ts, {{"workpiece_frame_id", wpf}, {"seam_length_mm", 24.0}});
        ASSERT_EQ(sc_ok.value("type", ""), "SCAN_PROPOSAL_READY") << id << ": " << sc_ok.dump();
        const auto rv_ok = SendIpc(req, "REVIEW_SEAM_PROPOSAL", "rv0", ts, {{"proposal_id", sc_ok["payload"]["proposal_id"]}, {"decision", "accept"}});
        ASSERT_EQ(rv_ok.value("type", ""), "SEAM_PROPOSAL_REVIEWED") << id << ": " << rv_ok.dump();
        EXPECT_EQ(rv_ok["payload"].value("collision_verdict", ""), "CLEAR") << id;

        // ScanToWeld: fixture blocking seam -> swept collision rejects!
        const auto sc_blk = SendIpc(req, "SCAN_START", "sc1", ts, {
            {"workpiece_frame_id", wpf}, {"seam_length_mm", 24.0},
            {"fixture_obstacles", nlohmann::json::array({{
                {"obstacle_id", "seam_clamp"}, {"frame_id", wpf}, {"kind", "fixture"},
                {"center_mm", {12.0, 0.0, 2.0}}, {"half_extents_mm", {20.0, 20.0, 20.0}},
                {"quat_wxyz", {1.0, 0.0, 0.0, 0.0}}}})}});
        ASSERT_EQ(sc_blk.value("type", ""), "SCAN_PROPOSAL_READY") << id;
        const auto rv_blk = SendIpc(req, "REVIEW_SEAM_PROPOSAL", "rv1", ts, {{"proposal_id", sc_blk["payload"]["proposal_id"]}, {"decision", "accept"}});
        ASSERT_EQ(rv_blk.value("type", ""), "ERROR") << id << ": " << rv_blk.dump();
        EXPECT_EQ(rv_blk["payload"].value("error_code", ""), "PREFLIGHT_FAILED") << id;
        EXPECT_EQ(rv_blk["payload"].value("detail", ""), "collision:OBB_COLLISION:seam_clamp") << id;
        ASSERT_EQ(SendIpc(req, "REVIEW_SEAM_PROPOSAL", "rv1r", ts, {{"proposal_id", sc_blk["payload"]["proposal_id"]}, {"decision", "reject"}}).value("type", ""), "SEAM_PROPOSAL_REVIEWED") << id;

        // 6D Workpiece Pose accept
        const auto p6d = SendIpc(req, "LOCATE_WORKPIECE_6D", "l6d", ts, {{"workpiece_frame_id", wpf}});
        ASSERT_EQ(p6d.value("type", ""), "WORKPIECE_POSE_PROPOSAL_READY") << id << ": " << p6d.dump();
        const auto p6d_rv = SendIpc(req, "REVIEW_WORKPIECE_POSE", "r6d", ts, {{"proposal_id", p6d["payload"]["proposal_id"]}, {"decision", "accept"}});
        ASSERT_EQ(p6d_rv.value("type", ""), "WORKPIECE_POSE_REVIEWED") << id << ": " << p6d_rv.dump();

        // Track 4: WorkspaceZone preflight on JOG_CARTESIAN via PlanTwaCartesianJog + CheckZones11
        ASSERT_EQ(SendIpc(req, "CONFIGURE_WORKSPACE_ZONES", "zset", ts, {
            {"cartesian_zones", nlohmann::json::array({{
                {"id", 1u}, {"mode", "INSIDE_STOP"}, {"check_flange_and_wrist", true},
                {"origin_xyz_mm", {0.0, 0.0, 0.0}}, {"origin_rpy_rad", {0.0, 0.0, 0.0}},
                {"min_xyz_mm", {home_xyz[0] - 50.0, home_xyz[1] + 100.0, home_xyz[2] - 200.0}},
                {"max_xyz_mm", {home_xyz[0] + 50.0, home_xyz[1] + 200.0, home_xyz[2] + 200.0}}}})}}).value("type", ""), "WORKSPACE_ZONES_CONFIGURED") << id;
        // Jog +250 mm Y passes through keepout zone [+100..+200 Y] -> MUST fail closed BEFORE motion!
        const auto jz_blk = SendIpc(req, "JOG_CARTESIAN", "jzblk", ts, {{"dx_mm", 0.0}, {"dy_mm", 250.0}, {"dz_mm", 0.0}, {"speed_scale", 0.25}});
        ASSERT_EQ(jz_blk.value("type", ""), "ERROR") << id << ": " << jz_blk.dump();
        EXPECT_EQ(jz_blk["payload"].value("error_code", ""), "PREFLIGHT_FAILED") << id;
        EXPECT_NE(jz_blk["payload"].value("detail", "").find("zone_violation"), std::string::npos) << id;

        // Track 4 (REAL-ROBOT-U1-DEBT-02 #3): Thin 0.70 mm INSIDE_STOP slab placed strictly between stride=8 (1.6 mm) grid samples
        // MUST STILL be caught fail-closed by stride=1 parity!
        {
            SimulatedFeedbackPort fb_z; MotionSimRunner r_z(fb_z);
            ASSERT_EQ(r_z.LoadRobotPackageFromFile((RealRobotsDir() / (std::string(id) + ".yaml")).string()), MotionStatus::OK) << id;
            DiscreteStepTrajectory ref_j{};
            ASSERT_EQ(PlanTwaCartesianJog(r_z.Package(), r_z.T1Limits(), Home6Of(r_z.Package()), 0.0, 250.0, 0.0, 0.25, ref_j), MotionStatus::OK) << id;
            const std::size_t k0 = (ref_j.q_steps.size() / 2u) & ~std::size_t{7u};
            ASSERT_LT(k0 + 8u, ref_j.q_steps.size()) << id;
            FkTransform fk_a{}, fk_b{}, fk_m{};
            ASSERT_TRUE(ComputePackageFk6(r_z.Package(), ref_j.q_steps[k0], r_z.Package().safety.tcp_xyz_mm, r_z.Package().safety.tcp_rpy_rad, fk_a));
            ASSERT_TRUE(ComputePackageFk6(r_z.Package(), ref_j.q_steps[k0 + 8u], r_z.Package().safety.tcp_xyz_mm, r_z.Package().safety.tcp_rpy_rad, fk_b));
            ASSERT_TRUE(ComputePackageFk6(r_z.Package(), ref_j.q_steps[k0 + 4u], r_z.Package().safety.tcp_xyz_mm, r_z.Package().safety.tcp_rpy_rad, fk_m));
            ASSERT_GT(fk_b[7] - fk_a[7], 1.2) << id;  // stride=8 step > 1.2 mm
            const double ym = fk_m[7];
            ASSERT_GT(ym - 0.35, fk_a[7] + 0.05) << id;  // k0 strictly outside slab
            ASSERT_LT(ym + 0.35, fk_b[7] - 0.05) << id;  // k0+8 strictly outside slab
            ASSERT_EQ(SendIpc(req, "CONFIGURE_WORKSPACE_ZONES", "zthin", ts, {
                {"cartesian_zones", nlohmann::json::array({{
                    {"id", 2u}, {"mode", "INSIDE_STOP"}, {"check_flange_and_wrist", false},
                    {"origin_xyz_mm", {0.0, 0.0, 0.0}}, {"origin_rpy_rad", {0.0, 0.0, 0.0}},
                    {"min_xyz_mm", {home_xyz[0] - 50.0, ym - 0.35, home_xyz[2] - 200.0}},
                    {"max_xyz_mm", {home_xyz[0] + 50.0, ym + 0.35, home_xyz[2] + 200.0}}}})}}).value("type", ""), "WORKSPACE_ZONES_CONFIGURED") << id;
            const auto jz_thin = SendIpc(req, "JOG_CARTESIAN", "jzthin", ts, {{"dx_mm", 0.0}, {"dy_mm", 250.0}, {"dz_mm", 0.0}, {"speed_scale", 0.25}});
            ASSERT_EQ(jz_thin.value("type", ""), "ERROR") << id << " stride=1 must block thin 0.70mm zone: " << jz_thin.dump();
            EXPECT_EQ(jz_thin["payload"].value("error_code", ""), "PREFLIGHT_FAILED") << id;
            EXPECT_NE(jz_thin["payload"].value("detail", "").find("zone_violation"), std::string::npos) << id;
        }
        // Clear zone & jog -220 mm Y -> OK (with keepalive pumping while jogging!)
        ASSERT_EQ(SendIpc(req, "CONFIGURE_WORKSPACE_ZONES", "zclr", ts, {
            {"cartesian_zones", nlohmann::json::array()}}).value("type", ""), "WORKSPACE_ZONES_CONFIGURED") << id;
        ASSERT_EQ(SendIpc(req, "JOG_CARTESIAN", "jzok", ts, {{"dx_mm", 0.0}, {"dy_mm", -220.0}, {"dz_mm", 0.0}, {"speed_scale", 0.25}}).value("type", ""), "JOG_CARTESIAN_ACK") << id;
        for (int w = 0; w < 600; ++w) {
            (void)SendIpc(req, "JOG_KEEPALIVE", "jka", ts);
            if (SendIpc(req, "GET_STATUS", "jst", ts)["payload"].value("runner_state", "") == "IDLE") break;
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        ASSERT_TRUE(WaitRunnerIdle(req, ts, 200)) << id;
        const auto jp_after = SendIpc(req, "GET_JOINT_POSITIONS", "jpa", ts)["payload"];
        const auto after_xyz = jp_after["tcp_xyz_mm"].get<std::array<double, 3>>();
        EXPECT_NEAR(after_xyz[1] - home_xyz[1], -220.0, 1.0) << id;
    }

    // Track 3 (#6): Direct IPC negative tests — ScanToWeld MUST fail closed with unsupported_kinematics_for_scan_to_weld
    // on all 3 non-6R package families (5-DOF PPPRR gantry, 9-DOF track/positioner, and synthetic 6-DOF mixed 5-DOF+1E)!
    for (const char* ng_id : {"ndof_gantry_ppprr_5dof", "ndof_workcell_6r_track_pos_9dof", "gantry_5dof_plus_1e"}) {
        ASSERT_EQ(SendIpc(req, "SELECT_ROBOT_MODEL", std::string("ng-sel-") + ng_id, ts, {{"model_id", ng_id}}).value("type", ""), "SELECT_ROBOT_MODEL_ACK") << ng_id;
        ASSERT_EQ(SendIpc(req, "START_HOMING", std::string("ng-hm-") + ng_id, ts).value("type", ""), "HOMING_STATE") << ng_id;
        ASSERT_TRUE(WaitHomed(req, ts)) << ng_id;
        ASSERT_EQ(SendIpc(req, "SET_WELD_RECIPE", std::string("ng-rec-") + ng_id, ts, {
            {"recipe_id", "mig_ng"}, {"wire_feed_mm_min", 6500.0}, {"voltage_v", 21.5}, {"current_a", 185.0},
            {"travel_speed_mm_s", 35.0}, {"crater_wire_feed_mm_min", 4000.0}, {"crater_voltage_v", 18.0},
            {"preflow_ms", 2.0}, {"crater_fill_ms", 2.0}, {"postflow_ms", 2.0}}).value("type", ""), "WELD_RECIPE_ACK") << ng_id;
        const std::string wp_ng = std::string("wp_") + ng_id;
        ASSERT_EQ(SendIpc(req, "START_BASE_CALIBRATION", "ng-bc0", ts, {{"frame_id", wp_ng}}).value("type", ""), "BASE_CALIBRATION_STARTED") << ng_id;
        ASSERT_EQ(SendIpc(req, "RECORD_BASE_POINT", "ng-bp0", ts, {{"point_base_mm", {200.0, 200.0, 200.0}}}).value("type", ""), "BASE_POINT_RECORDED") << ng_id;
        ASSERT_EQ(SendIpc(req, "RECORD_BASE_POINT", "ng-bp1", ts, {{"point_base_mm", {200.0, 260.0, 200.0}}}).value("type", ""), "BASE_POINT_RECORDED") << ng_id;
        ASSERT_EQ(SendIpc(req, "RECORD_BASE_POINT", "ng-bp2", ts, {{"point_base_mm", {260.0, 200.0, 200.0}}}).value("type", ""), "BASE_POINT_RECORDED") << ng_id;
        ASSERT_EQ(SendIpc(req, "FINISH_BASE_CALIBRATION", "ng-bcf", ts).value("type", ""), "BASE_CALIBRATION_FINISHED") << ng_id;
        const auto ng_sc = SendIpc(req, "SCAN_START", "ng-sc", ts, {{"workpiece_frame_id", wp_ng}, {"seam_length_mm", 24.0}});
        ASSERT_EQ(ng_sc.value("type", ""), "SCAN_PROPOSAL_READY") << ng_id << ": " << ng_sc.dump();
        const auto ng_rv = SendIpc(req, "REVIEW_SEAM_PROPOSAL", "ng-rv", ts, {{"proposal_id", ng_sc["payload"]["proposal_id"]}, {"decision", "accept"}});
        ASSERT_EQ(ng_rv.value("type", ""), "ERROR") << ng_id << ": " << ng_rv.dump();
        EXPECT_EQ(ng_rv["payload"].value("error_code", ""), "PREFLIGHT_FAILED") << ng_id;
        EXPECT_EQ(ng_rv["payload"].value("detail", ""), "unsupported_kinematics_for_scan_to_weld") << ng_id;
        ASSERT_EQ(SendIpc(req, "REVIEW_SEAM_PROPOSAL", "ng-rvr", ts, {{"proposal_id", ng_sc["payload"]["proposal_id"]}, {"decision", "reject"}}).value("type", ""), "SEAM_PROPOSAL_REVIEWED") << ng_id;
    }

    // Track 1 Live SeamTracking + real non-identity T_base_flange + applied_offset_base_mm + perception hot-kill on yaskawa_ma2010
    ASSERT_EQ(SendIpc(req, "SELECT_ROBOT_MODEL", "st-sel", ts, {{"model_id", "yaskawa_ma2010"}}).value("type", ""), "SELECT_ROBOT_MODEL_ACK");
    ASSERT_EQ(SendIpc(req, "START_HOMING", "st-hm", ts).value("type", ""), "HOMING_STATE");
    ASSERT_TRUE(WaitHomed(req, ts));
    ASSERT_EQ(SendIpc(req, "SET_OPERATION_MODE", "st-auto", ts, {{"mode", "AUTO"}}).value("type", ""), "OPERATION_MODE_CHANGED");
    ASSERT_EQ(SendIpc(req, "SET_WELD_RECIPE", "st-rec", ts, {
        {"recipe_id", "mig_st"}, {"wire_feed_mm_min", 6500.0}, {"voltage_v", 21.5}, {"current_a", 185.0},
        {"travel_speed_mm_s", 20.0}, {"crater_wire_feed_mm_min", 4000.0}, {"crater_voltage_v", 18.0},
        {"preflow_ms", 2.0}, {"crater_fill_ms", 2.0}, {"postflow_ms", 2.0}}).value("type", ""), "WELD_RECIPE_ACK");
    ASSERT_EQ(SendIpc(req, "CONFIGURE_SEAM_TRACKING", "st-en", ts, {
        {"enabled", true}, {"joint_preset", "v_groove"}, {"max_lateral_mm", 4.0}, {"max_height_mm", 4.0},
        {"max_step_rate_mm_s", 15.0}, {"max_stale_ms", 150.0}, {"require_arc_on", true},
        {"seam_tangent_base", {0.0, 1.0, 0.0}}, {"surface_normal_base", {0.0, 0.0, 1.0}}}).value("type", ""), "SEAM_TRACKING_CONFIG_ACK");

    const auto pkg_ma = LoadRealPkg("yaskawa_ma2010");
    FkTransform hfk{};
    ASSERT_TRUE(ComputePackageFk6(pkg_ma, Home6Of(pkg_ma), pkg_ma.safety.tcp_xyz_mm, pkg_ma.safety.tcp_rpy_rad, hfk));
    const auto hq = FkToQuatWxyz(hfk);
    ASSERT_EQ(SendIpc(req, "PLAN_CONTINUOUS_WELD_JOB", "st-plan", ts, {
        {"job_id", "seam_live_ma"},
        {"seam_start_pose", {{"pos_mm", {hfk[3], hfk[7] + 10.0, hfk[11]}}, {"quat_wxyz", hq}}},
        {"segments", nlohmann::json::array({{
            {"kind", "MOVE_L"},
            {"target_pose", {{"pos_mm", {hfk[3], hfk[7] + 140.0, hfk[11]}}, {"quat_wxyz", hq}}},
            {"v_max_mm_s", 20.0}, {"a_max_mm_s2", 180.0}, {"j_max_mm_s3", 1200.0}}})}}).value("type", ""), "CONTINUOUS_WELD_JOB_PLANNED");

    { std::ofstream pf(pin_dir / "seam_drift.txt", std::ios::binary | std::ios::trunc); pf << "2.5 1.2\n"; }
    track_polls.store(0ULL); saw_non_identity_flange.store(false);
    ASSERT_EQ(SendIpc(req, "START_JOB", "st-run", ts, {{"allow_t1_dry_run", false}}).value("type", ""), "JOB_STARTED");

    bool saw_tracking = false, saw_applied_offset = false;
    for (int i = 0; i < 300; ++i) {
        const auto s = SendIpc(req, "GET_SEAM_TRACKING_STATE", "st-poll", ts)["payload"];
        if (s.value("tracking_state", "") == "TRACKING") {
            saw_tracking = true;
            const auto app = s["applied_offset_base_mm"].get<std::array<double, 3>>();
            if (std::hypot(app[0], std::hypot(app[1], app[2])) > 0.3) { saw_applied_offset = true; break; }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(15));
    }
    EXPECT_TRUE(saw_tracking);
    EXPECT_TRUE(saw_applied_offset);
    EXPECT_GT(track_polls.load(), 0ULL);
    EXPECT_TRUE(saw_non_identity_flange.load());

    // Hot-kill perception while welding -> controller MUST degrade to PERCEPTION_OFFLINE without faulting motion!
    drop_perc.store(true, std::memory_order_release);
    bool saw_offline = false;
    for (int i = 0; i < 120; ++i) {
        const auto s = SendIpc(req, "GET_SEAM_TRACKING_STATE", "st-off", ts)["payload"];
        if (s.value("tracking_state", "") == "PERCEPTION_OFFLINE") { saw_offline = true; break; }
        std::this_thread::sleep_for(std::chrono::milliseconds(15));
    }
    EXPECT_TRUE(saw_offline);
    const auto st_after_kill = SendIpc(req, "GET_STATUS", "st-alive", ts)["payload"];
    EXPECT_NE(st_after_kill.value("runner_state", ""), "FAULT_LATCHED");
    (void)SendIpc(req, "STOP_JOB", "st-stop", ts);
    EXPECT_EQ(host.Stop(), DaemonStatus::OK);
}

// Track 1 direct unit test:
// (a) Non-Arm6 6-DOF mixed package (5-DOF PPPRR + 1 rotary ext, num_joints==6, allow_seam_offset=true) MUST be blocked by IsArm6Package.
// (b) FK failure inside StepTrackingCycle MUST fail-closed into LOST_DECAY without polling perception!
TEST(RealRobotU1Debt01R3Test, Unit_Track1_SeamTrackingArm6GateAndFkFailureFailClosed) {
    // (a) Synthetic 6-DOF mixed package (5-DOF gantry + 1 rotary ext -> num_joints == 6, NOT 6R arm)
    const auto sc_dir = MakeScratch("non_arm6_6dof");
    const auto mixed6_path = sc_dir / "gantry_5dof_plus_1e.yaml";
    WriteMixed5DofPlus1eYaml(mixed6_path);
    {
        SimulatedFeedbackPort fb_m; MotionSimRunner runner_m(fb_m);
        ASSERT_EQ(runner_m.LoadRobotPackageFromFile(mixed6_path.string()), MotionStatus::OK);
        ASSERT_EQ(runner_m.Package().safety.num_joints, 6);
        ASSERT_TRUE(runner_m.Package().safety.allow_seam_offset);
        ASSERT_FALSE(IsArm6Package(runner_m.Package()));
        ASSERT_EQ(runner_m.SetOperationMode(OperationMode::AUTO), MotionStatus::OK);
        JobManager jm_m(runner_m);
        SeamTrackingIpcCoordinator seam_m(runner_m, jm_m, nullptr, "tcp://127.0.0.1:1");
        IpcEnvelope resp{}; IpcErrorCode err = IpcErrorCode::NONE;
        ASSERT_TRUE(seam_m.TryInterceptCommand({"ipc/1.0", "GET_SEAM_TRACKING_STATE", "m0", 1, nlohmann::json::object()}, "gantry_5dof_plus_1e", 1, resp, err));
        EXPECT_FALSE(resp.payload.value("allow_seam_offset", true));
        EXPECT_EQ(resp.payload.value("active_ik_solver", ""), "UNCONFIGURED");
        ASSERT_TRUE(seam_m.TryInterceptCommand({"ipc/1.0", "CONFIGURE_SEAM_TRACKING", "m1", 2, {{"enabled", true}}}, "gantry_5dof_plus_1e", 2, resp, err));
        EXPECT_EQ(err, IpcErrorCode::PREFLIGHT_FAILED);
        EXPECT_EQ(resp.payload.value("detail", ""), "seam_offset_not_allowed_for_package");
    }

    // (b) 6R urdf_ndof: FK failure in StepTrackingCycle MUST enter LOST_DECAY without polling perception!
    SimulatedFeedbackPort fb; MotionSimRunner runner(fb);
    ASSERT_EQ(runner.LoadRobotPackageFromFile((RealRobotsDir() / "yaskawa_ma2010.yaml").string()), MotionStatus::OK);
    ASSERT_EQ(runner.StartHoming(), MotionStatus::OK);
    ASSERT_EQ(runner.RunUntilSettled(), MotionStatus::OK);
    ASSERT_EQ(runner.SetOperationMode(OperationMode::AUTO), MotionStatus::OK);

    JobManager jm(runner);
    ASSERT_EQ(jm.SetActiveToolSnapshot(CertifiedToolOf(runner.Package())), JobStatus::OK);
    SeamTrackingIpcCoordinator seam(runner, jm, nullptr, "tcp://127.0.0.1:1");

    IpcEnvelope resp{}; IpcErrorCode err = IpcErrorCode::NONE;
    ASSERT_TRUE(seam.TryInterceptCommand(
        {"ipc/1.0", "CONFIGURE_SEAM_TRACKING", "c1", 1, {{"enabled", true}, {"require_arc_on", false}}},
        "yaskawa_ma2010", 1, resp, err));
    ASSERT_EQ(err, IpcErrorCode::NONE);

    auto qg = runner.CurrentJointPositions(); qg[0] += 0.12;
    robotcore::trajectory::JointPtp6Plan pl{};
    ASSERT_EQ(robotcore::trajectory::PlanJointPtp6(runner.AutoLimits(), {runner.CurrentJointPositions(), qg, 0.4}, pl),
              robotcore::trajectory::Ptp6PlanStatus::OK);
    ASSERT_EQ(runner.StartPlannedTrajectory(pl, "t1"), MotionStatus::OK);

    ASSERT_TRUE(seam.TryInterceptCommand({"ipc/1.0", "GET_SEAM_TRACKING_STATE", "c2", 2, nlohmann::json::object()}, "yaskawa_ma2010", 2, resp, err));
    EXPECT_TRUE(resp.payload.value("allow_seam_offset", false));
    EXPECT_TRUE(seam.WillPollPerceptionNextCycle());

    // Simulate FK failure cleanly via noexcept DI SeamTrackingIpcCoordinator::SetFkEvaluator (zero const_cast!):
    // (b1) TCP FK fails while flange FK succeeds (no explicit tangent -> tcp_ok == false -> LOST_DECAY, 0 perception polls)
    auto fail_tcp_fk = [](const RobotPackage& p, const std::array<double, 6>& q,
                          const std::array<double, 3>& tcp_xyz, const std::array<double, 3>& tcp_rpy,
                          FkTransform& out) noexcept -> bool {
        if (std::hypot(tcp_xyz[0], std::hypot(tcp_xyz[1], tcp_xyz[2])) > 1e-9) return false;
        return ComputePackageFk6(p, q, tcp_xyz, tcp_rpy, out);
    };
    seam.SetFkEvaluator(fail_tcp_fk);
    bool polled = true;
    EXPECT_EQ(seam.StepTrackingCycle({}, polled), LogStatus::OK);
    EXPECT_FALSE(polled);
    EXPECT_FALSE(runner.ActiveSeamState().active);
    ASSERT_TRUE(seam.TryInterceptCommand({"ipc/1.0", "GET_SEAM_TRACKING_STATE", "c3", 3, nlohmann::json::object()}, "yaskawa_ma2010", 3, resp, err));
    EXPECT_EQ(resp.payload.value("tracking_state", ""), "LOST_DECAY");

    // (b2) Reset back to ARMED, then fail ONLY flange FK while TCP FK succeeds (bf_ok == false, tcp_ok == true -> LOST_DECAY, 0 perception polls)
    seam.SetFkEvaluator(nullptr);
    ASSERT_TRUE(seam.TryInterceptCommand({"ipc/1.0", "RESET_SEAM_TRACKING", "c3r", 4, nlohmann::json::object()}, "yaskawa_ma2010", 4, resp, err));
    ASSERT_EQ(err, IpcErrorCode::NONE);
    ASSERT_EQ(resp.payload.value("tracking_state", ""), "ARMED");
    ASSERT_TRUE(seam.WillPollPerceptionNextCycle());
    auto fail_flange_only_fk = [](const RobotPackage& p, const std::array<double, 6>& q,
                                  const std::array<double, 3>& tcp_xyz, const std::array<double, 3>& tcp_rpy,
                                  FkTransform& out) noexcept -> bool {
        if (std::hypot(tcp_xyz[0], std::hypot(tcp_xyz[1], tcp_xyz[2])) <= 1e-9) return false;
        return ComputePackageFk6(p, q, tcp_xyz, tcp_rpy, out);
    };
    seam.SetFkEvaluator(fail_flange_only_fk);
    polled = true;
    EXPECT_EQ(seam.StepTrackingCycle({}, polled), LogStatus::OK);
    seam.SetFkEvaluator(nullptr);
    EXPECT_FALSE(polled);
    EXPECT_FALSE(runner.ActiveSeamState().active);
    ASSERT_TRUE(seam.TryInterceptCommand({"ipc/1.0", "GET_SEAM_TRACKING_STATE", "c4", 5, nlohmann::json::object()}, "yaskawa_ma2010", 5, resp, err));
    EXPECT_EQ(resp.payload.value("tracking_state", ""), "LOST_DECAY");
    seam.SafeStopOnShutdown();
}

// Group 2: Property tests (random straight Cartesian jogs + random large flange radii across all 3 real robots)
TEST(RealRobotU1Debt01R3Test, Property_RandomLongJogsAndCustomCapsuleRadiiAcrossAll3RealRobots) {
    std::mt19937_64 rng(0xDE8701A1ULL);
    std::uniform_real_distribution<double> dy_dist(-350.0, 350.0), dz_dist(-180.0, 180.0), dx_dist(-120.0, 180.0),
                                           sc_dist(0.08, 0.25), fl_r_dist(20.0, 220.0), lk_r_dist(22.0, 95.0);
    const ValidatedSceneView empty_sc{1000ULL, 1ULL, {}, true};

    for (const char* id : kRealRobots) {
        const auto yaml = (RealRobotsDir() / (std::string(id) + ".yaml")).string();
        SimulatedFeedbackPort fb; MotionSimRunner runner(fb);
        ASSERT_EQ(runner.LoadRobotPackageFromFile(yaml), MotionStatus::OK) << id;
        const auto& pkg = runner.Package();
        const auto qh = runner.CurrentJointPositions();
        const std::array<double, 11> qh11{qh[0], qh[1], qh[2], qh[3], qh[4], qh[5]};
        const auto tool = CertifiedToolOf(pkg);

        int jog_ok = 0;
        for (int t = 0; t < 12; ++t) {
            const double dx = dx_dist(rng), dy = dy_dist(rng), dz = dz_dist(rng), sc = sc_dist(rng);
            if (std::hypot(dx, std::hypot(dy, dz)) < 180.0) continue;
            DiscreteStepTrajectory tr{};
            const auto st = PlanTwaCartesianJog(pkg, runner.T1Limits(), qh, dx, dy, dz, sc, tr);
            if (st != MotionStatus::OK) continue;
            ++jog_ok;
            double mlat = 0.0, mori = 0.0, mv = 0.0;
            VerifyStraightJogMetrics(pkg, tr, dx, dy, dz, mlat, mori, mv);
            EXPECT_LT(mlat, 0.1) << id << " trial " << t;
            EXPECT_LT(mori, 0.01) << id << " trial " << t;
            EXPECT_LE(mv, 250.0 + 1e-3) << id << " trial " << t;
            EXPECT_EQ(ValidateDiscreteTrajectoryForMode(pkg, tr, qh, true), MotionStatus::OK) << id;
        }
        EXPECT_GE(jog_ok, 4) << id;

        // 30 random custom flange & link radii: 0.0 mm capsule chain continuity invariant
        for (int t = 0; t < 30; ++t) {
            CollisionCheckConfig cfg{};
            cfg.capsule_radii.has_explicit_radii = true;
            cfg.capsule_radii.link_count = 6u;
            for (std::size_t j = 0; j < 6u; ++j) cfg.capsule_radii.link_radii_mm[j] = lk_r_dist(rng);
            cfg.capsule_radii.flange_radius_mm = fl_r_dist(rng);
            std::array<NdofCapsule3D, 16> caps{}; std::size_t n = 0;
            ASSERT_TRUE(BuildNdofCapsules11(pkg, tool, qh11, caps, n, &cfg.capsule_radii)) << id;
            ASSERT_GE(n, 2u) << id;
            EXPECT_TRUE(caps[n - 1u].is_torch) << id;
            for (std::size_t k = 0; k + 1u < n; ++k) {
                EXPECT_LE(Dist3(caps[k].p1, caps[k + 1u].p0), 1e-6) << id << " trial " << t;
            }
            const auto rep = CheckPoseCollisionFree(pkg, tool, qh, empty_sc, 1500ULL, cfg, false);
            EXPECT_NE(rep.verdict, CollisionVerdict::INVALID_INPUT) << id;
        }
    }
}

// Group 3: Fuzz >= 10,000 adversarial inputs fail-closed with zero mutation
TEST(RealRobotU1Debt01R3Test, Fuzz_10000AdversarialInputsFailClosedWithoutMutation) {
    SimulatedFeedbackPort fb; MotionSimRunner runner(fb);
    ASSERT_EQ(runner.LoadRobotPackageFromFile((RealRobotsDir() / "yaskawa_ma2010.yaml").string()), MotionStatus::OK);
    const auto& pkg = runner.Package();
    const auto qh = runner.CurrentJointPositions();
    const auto tool = CertifiedToolOf(pkg);
    const ValidatedSceneView empty_sc{1000ULL, 1ULL, {}, true};

    std::mt19937_64 rng(0xDE8701F3ULL);
    const double weird[8] = {
        0.0, -0.5, 50000.0, 1.0e300, -1.0e300,
        std::numeric_limits<double>::quiet_NaN(),
        std::numeric_limits<double>::infinity(),
        -std::numeric_limits<double>::infinity()};

    DiscreteStepTrajectory sentinel{}; sentinel.cycle_ns = 123456ULL;
    for (int i = 0; i < 10000; ++i) {
        const double a = weird[rng() & 7ULL], b = weird[(rng() >> 3) & 7ULL],
                     c = weird[(rng() >> 6) & 7ULL], s = weird[(rng() >> 9) & 7ULL];
        DiscreteStepTrajectory out = sentinel;
        auto q_in = qh;
        if ((i & 3) == 0) q_in[static_cast<std::size_t>(i % 6)] = a;
        if (PlanTwaCartesianJog(pkg, runner.T1Limits(), q_in, a, b, c, s, out) != MotionStatus::OK) {
            EXPECT_EQ(out.cycle_ns, 123456ULL);
        }

        // Fuzz CheckPoseCollisionFree with adversarial joints/config
        CollisionCheckConfig ccfg{};
        if ((i & 1) == 0) ccfg.safety_margin_mm = a;
        if ((i & 2) == 0) ccfg.capsule_radii.flange_radius_mm = b;
        const auto crep = CheckPoseCollisionFree(pkg, tool, q_in, empty_sc, 1500ULL, ccfg, (i & 4) != 0);
        if (!std::isfinite(ccfg.safety_margin_mm) || ccfg.safety_margin_mm < 0.0 ||
            !std::isfinite(ccfg.capsule_radii.flange_radius_mm) || ccfg.capsule_radii.flange_radius_mm <= 0.0) {
            EXPECT_EQ(crep.verdict, CollisionVerdict::INVALID_INPUT);
        }

        // Fuzz calibration FK with non-finite joints
        std::array<double, 3> xyz{7.0, 8.0, 9.0}, rpy{1.0, 2.0, 3.0};
        auto q_bad = qh; q_bad[static_cast<std::size_t>(i % 6)] = weird[5 + (i % 3)];
        EXPECT_FALSE(ComputeAuthoritativeTcpPose(pkg, tool, q_bad, xyz, rpy));
        EXPECT_DOUBLE_EQ(xyz[0], 7.0);
    }
}

// Group 4: Timing — worst-case 500 mm jog @ speed_scale=0.05 (~13,100 steps) < 150 ms,
// stride=1 CheckTrajectoryWorkspaceZones over full ~13,100 steps < 25 ms, & collision preflight < 100 us.
// Note (Windows Non-RT): run under High process priority when host CPU is loaded to avoid OS scheduler spikes;
// thresholds (<150 ms, <25 ms, <100 us) are never relaxed.
TEST(RealRobotU1Debt01R3Test, Timing_Long500mmJogPlanningAndCollisionLatency) {
    const ValidatedSceneView empty_sc{1000ULL, 1ULL, {}, true};
    CollisionCheckConfig ccfg{};
    for (const char* id : kRealRobots) {
        SimulatedFeedbackPort fb; MotionSimRunner runner(fb);
        ASSERT_EQ(runner.LoadRobotPackageFromFile((RealRobotsDir() / (std::string(id) + ".yaml")).string()), MotionStatus::OK) << id;
        const auto& pkg = runner.Package();
        const auto qh = runner.CurrentJointPositions();
        const auto tool = CertifiedToolOf(pkg);

        // Warmup + measure 500 mm @ speed_scale = 0.05
        DiscreteStepTrajectory tr{};
        const auto t0 = std::chrono::steady_clock::now();
        ASSERT_EQ(PlanTwaCartesianJog(pkg, runner.T1Limits(), qh, 0.0, 500.0, 0.0, 0.05, tr), MotionStatus::OK) << id;
        const double plan_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        std::cout << "[TIMING] " << id << " PlanTwaCartesianJog(500mm, s=0.05, steps=" << tr.q_steps.size()
                  << ") = " << plan_ms << " ms\n";
        EXPECT_LT(plan_ms, 150.0) << id;

        // Measure stride=1 CheckTrajectoryWorkspaceZones across all ~13,100 steps (REAL-ROBOT-U1-DEBT-02 #3)
        std::vector<std::array<double, 11>> q11_steps;
        q11_steps.reserve(tr.q_steps.size());
        for (const auto& q6 : tr.q_steps) q11_steps.push_back({q6[0], q6[1], q6[2], q6[3], q6[4], q6[5]});
        const std::array<double, 11> qh11{qh[0], qh[1], qh[2], qh[3], qh[4], qh[5]};
        robotcore::safety::WorkspaceZoneSetPod zset{};
        zset.cartesian_count = 1u;
        zset.cartesian[0].id = 1u;
        zset.cartesian[0].mode = robotcore::safety::ZoneMode::INSIDE_STOP;
        zset.cartesian[0].check_flange_and_wrist = true;
        zset.cartesian[0].min_xyz_mm = {-3500.0, -3500.0, -3500.0};
        zset.cartesian[0].max_xyz_mm = {-3000.0, -3000.0, -3000.0};
        const auto zt0 = std::chrono::steady_clock::now();
        const auto zrep = CheckTrajectoryWorkspaceZones(pkg.safety, tool, zset, q11_steps, &qh11, OptionalNdofChainPtr(pkg));
        const double zone_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - zt0).count();
        ASSERT_EQ(zrep.verdict, robotcore::safety::ZoneVerdict::CLEAR) << id;
        std::cout << "[TIMING] " << id << " CheckTrajectoryWorkspaceZones(stride=1, steps=" << q11_steps.size()
                  << ") = " << zone_ms << " ms\n";
        EXPECT_LT(zone_ms, 25.0) << id;

        std::vector<double> col_us; col_us.reserve(500);
        for (int k = 0; k < 500; ++k) {
            const auto c0 = std::chrono::steady_clock::now();
            const auto rep = CheckPoseCollisionFree(pkg, tool, qh, empty_sc, 1500ULL, ccfg, false);
            col_us.push_back(std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - c0).count());
            ASSERT_EQ(rep.verdict, CollisionVerdict::CLEAR) << id;
        }
        std::sort(col_us.begin(), col_us.end());
        const double p50 = col_us[col_us.size() / 2], p99 = col_us[(col_us.size() * 99) / 100];
        std::cout << "[TIMING] " << id << " CheckPoseCollisionFree p50=" << p50 << " us, p99=" << p99 << " us\n";
        EXPECT_LT(p99, 100.0) << id;
    }
}
}  // namespace

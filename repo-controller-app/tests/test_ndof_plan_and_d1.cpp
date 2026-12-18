#include "robotcontroller/dataplane/JointStateLogger.hpp"
#include "robotcontroller/ipc/ControllerDaemonHost.hpp"
#include "robotcontroller/planning/CollisionPreflightChecker.hpp"
#include "robotcontroller/planning/ExternalCalibAndZoneRegistry.hpp"
#include "robotcontroller/planning/NdofCellSupport.hpp"
#include <gtest/gtest.h>
#include <zmq.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <random>
#include <string>
#include <thread>
#include <vector>

namespace {
using namespace robotcontroller;

std::filesystem::path MakeScratch(const std::string& tag) {
    static uint64_t seq = 0;
    const auto now_ns = static_cast<uint64_t>(std::chrono::steady_clock::now().time_since_epoch().count());
    const auto p = std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) /
                   ("b20_u4_" + tag + "_" + std::to_string(now_ns) + "_" + std::to_string(++seq));
    std::error_code ec;
    std::filesystem::create_directories(p, ec);
    return p;
}

std::string FixPath(const char* name) {
    const auto u = (std::filesystem::path(ROBOTCONTROLLER_FIXTURE_DIR) / name).u8string();
    return std::string(u.begin(), u.end());
}

dataplane::DiskSpaceSample HealthyDiskProbe(const std::filesystem::path&) noexcept {
    return {100ULL << 30, 50ULL << 30, true};
}

nlohmann::json CallRep(zmq::socket_t& req, const std::string& type, const std::string& cid,
                       int64_t& ts_ms, nlohmann::json payload = nlohmann::json::object()) {
    const std::string raw = nlohmann::json{{"schema_version", "ipc/1.0"}, {"type", type},
                                           {"correlation_id", cid}, {"ts_ms", ++ts_ms},
                                           {"payload", std::move(payload)}}.dump();
    req.send(zmq::buffer(raw), zmq::send_flags::none);
    zmq::message_t rep;
    if (!req.recv(rep, zmq::recv_flags::none)) return nlohmann::json{};
    return nlohmann::json::parse(std::string(static_cast<const char*>(rep.data()), rep.size()), nullptr, false);
}

bool WaitIdleAndHomed(zmq::socket_t& req, int64_t& ts_ms, bool need_homed = false) {
    for (int i = 0; i < 400; ++i) {
        (void)CallRep(req, "JOG_KEEPALIVE", "ka-" + std::to_string(i), ts_ms);
        const auto st = CallRep(req, "GET_STATUS", "st-" + std::to_string(i), ts_ms);
        if (st.value("type", "") == "STATUS" && st["payload"].value("runner_state", "") == "IDLE" &&
            (!need_homed || st["payload"].value("is_homed", false))) {
            return true;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    return false;
}

TEST(NdofPlanAndD1Test, Unit_FourNdofMorphologiesLoadT1PrismaticCapCollisionZonesAndD1Schema) {
    struct ExpectSpec {
        const char* file;
        int nj;
        int arm_dof;
        int ext_dof;
        uint16_t mask;
    };
    const ExpectSpec specs[4] = {
        {"ndof_scara_4dof.yaml", 4, 4, 0, 0x0008u},
        {"ndof_gantry_ppprr_5dof.yaml", 5, 5, 0, 0x0007u},
        {"ndof_cobot_7r.yaml", 7, 7, 0, 0x0000u},
        {"ndof_workcell_6r_track_pos_9dof.yaml", 9, 6, 3, 0x0040u},
    };

    for (const auto& sp : specs) {
        jobs::SimulatedFeedbackPort fb;
        jobs::MotionSimRunner runner(fb);
        ASSERT_EQ(runner.LoadRobotPackageFromFile(FixPath(sp.file)), jobs::MotionStatus::OK) << sp.file;
        const auto& pkg = runner.Package();
        EXPECT_EQ(pkg.safety.num_joints, sp.nj);
        EXPECT_EQ(pkg.ndof_urdf.arm_dof, sp.arm_dof);
        EXPECT_EQ(pkg.safety.num_external_axes, sp.ext_dof);
        EXPECT_EQ(planning::ComputeJointKindMask11(pkg), sp.mask);
        EXPECT_TRUE(planning::VerifyPoseShield11Pkg(pkg, runner.CurrentAllJointPositions())) << sp.file;

        for (int j = 0; j < sp.nj; ++j) {
            if (((sp.mask >> static_cast<unsigned>(j)) & 1u) != 0u) {
                EXPECT_LE(runner.T1LimitsN().qd_max_rad_s[static_cast<std::size_t>(j)],
                          planning::kIsoT1MaxPrismaticVelMPerS + 1.0e-12) << sp.file << " j=" << j;
            }
        }
        ASSERT_EQ(runner.StartHoming(0.25, "u-home"), jobs::MotionStatus::OK);
        ASSERT_EQ(runner.RunUntilSettled(), jobs::MotionStatus::OK);
        EXPECT_TRUE(runner.IsHomed());
    }

    // Gantry 5-DOF PPPRR: verify AUTO prismatic cap > 0.250 m/s while MANUAL_T1 rejects fast AUTO plan
    {
        jobs::SimulatedFeedbackPort fb;
        jobs::MotionSimRunner runner(fb);
        ASSERT_EQ(runner.LoadRobotPackageFromFile(FixPath("ndof_gantry_ppprr_5dof.yaml")), jobs::MotionStatus::OK);
        EXPECT_GT(runner.AutoLimitsN().qd_max_rad_s[0], 0.50);
        EXPECT_LE(runner.T1LimitsN().qd_max_rad_s[0], 0.250);
        const auto q0 = runner.CurrentAllJointPositions();
        auto q1 = q0;
        q1[0] += 0.30;  // +300 mm bridge stroke in SI m
        robotcore::trajectory::JointPtpNPlan auto_plan{};
        ASSERT_EQ(robotcore::trajectory::PlanJointPtpN(runner.AutoLimitsN(), {q0, q1, 0.90, 5, {}}, auto_plan),
                  robotcore::trajectory::PtpNPlanStatus::OK);
        EXPECT_EQ(runner.StartPlannedMultiAxisTrajectory(auto_plan, "reject-t1"), jobs::MotionStatus::MODE_FORBIDDEN);

        // Capsule OBB collision on prismatic Z extension + floor collision
        const jobs::ToolFrameSnapshot tool{"welding_torch", "base", runner.Package().safety.tcp_xyz_mm, runner.Package().safety.tcp_rpy_rad};
        std::array<double, 3> tcp_xyz{}, tcp_rpy{};
        ASSERT_TRUE(planning::ComputeAuthoritativeTcpPose11(runner.Package(), tool, q0, tcp_xyz, tcp_rpy));
        const nlohmann::json ws_doc = {
            {"schema_version", "world-snapshot/0.1"}, {"ts_ns", 1000ULL}, {"scene_revision", 1},
            {"producer", "test"}, {"units", {{"length", "mm"}, {"angle", "rad"}}}, {"frames", nlohmann::json::array()},
            {"obstacles", nlohmann::json::array({{{"obstacle_id", "pillar_z"}, {"kind", "fixture"}, {"frame_id", "base"},
                {"center_mm", {tcp_xyz[0], tcp_xyz[1], tcp_xyz[2] - 180.0}}, {"quat_wxyz", {1.0, 0.0, 0.0, 0.0}}, {"half_extents_mm", {90, 90, 60}}}})}
        };
        planning::ValidatedSceneView scene{};
        ASSERT_EQ(planning::ParseWorldSnapshotForPlanning(ws_doc.dump(), scene), planning::CollisionVerdict::CLEAR);
        planning::CollisionCheckConfig ccfg{};
        EXPECT_EQ(planning::CheckPoseCollisionFree11(runner.Package(), tool, q0, scene, 1200ULL, ccfg).verdict,
                  planning::CollisionVerdict::CLEAR);
        auto q_ext = q0;
        q_ext[2] += 0.200;  // +200 mm downward mast extension into pillar_z
        const auto crep = planning::CheckPoseCollisionFree11(runner.Package(), tool, q_ext, scene, 1200ULL, ccfg);
        EXPECT_EQ(crep.verdict, planning::CollisionVerdict::OBB_COLLISION);
        EXPECT_EQ(crep.colliding_id, "pillar_z");

        robotcore::trajectory::JointPtpNPlan ext_plan{};
        ASSERT_EQ(robotcore::trajectory::PlanJointPtpN(runner.T1LimitsN(), {q0, q_ext, 0.80, 5, {}}, ext_plan),
                  robotcore::trajectory::PtpNPlanStatus::OK);
        EXPECT_EQ(planning::CheckPlansCollisionFreeN(runner.Package(), tool, {ext_plan}, {false}, scene, 1200ULL, ccfg).verdict,
                  planning::CollisionVerdict::OBB_COLLISION);

        // N-DOF WorkspaceZoneRegistry + trajectory zone check
        const auto zdir = MakeScratch("zones_gantry");
        planning::WorkspaceZoneRegistry zreg(zdir);
        robotcore::safety::WorkspaceZoneSetPod zset{};
        zset.cartesian_count = 1u;
        auto& cz0 = zset.cartesian[0];
        cz0.id = 1u;
        cz0.mode = robotcore::safety::ZoneMode::INSIDE_STOP;
        cz0.check_flange_and_wrist = true;
        cz0.origin_xyz_mm = {tcp_xyz[0], tcp_xyz[1], tcp_xyz[2] - 180.0};
        cz0.origin_rpy_rad = {0.0, 0.0, 0.0};
        cz0.min_xyz_mm = {-80.0, -80.0, -80.0};
        cz0.max_xyz_mm = {80.0, 80.0, 80.0};
        ASSERT_EQ(zreg.Save(runner.Package().safety, zset, planning::OptionalNdofChainPtr(runner.Package())),
                  planning::CalibrationStatus::OK);
        robotcore::safety::WorkspaceZoneSetPod zloaded{};
        ASSERT_EQ(zreg.LoadLatest(runner.Package().safety, zloaded, planning::OptionalNdofChainPtr(runner.Package())),
                  planning::CalibrationStatus::OK);
        EXPECT_EQ(planning::CheckTrajectoryWorkspaceZones(runner.Package().safety, tool, zloaded, {q0}, &q0,
                                                          planning::OptionalNdofChainPtr(runner.Package())).verdict,
                  robotcore::safety::ZoneVerdict::CLEAR);
        const auto zrep = planning::CheckTrajectoryWorkspaceZones(runner.Package().safety, tool, zloaded, {q_ext}, &q0,
                                                                  planning::OptionalNdofChainPtr(runner.Package()));
        EXPECT_EQ(zrep.verdict, robotcore::safety::ZoneVerdict::CARTESIAN_ZONE_VIOLATION);
        EXPECT_EQ(zrep.violated_zone_id, 1u);

        // Multi-axis simultaneous T1 homing from corner (-0.6, -0.6, 0.7) must keep 3D TCP speed <= 250 mm/s
        fb.SyncInitialJoints11({-0.6, -0.6, 0.7, -0.5, 0.5, 0, 0, 0, 0, 0, 0}, 5000000ULL);
        jobs::MotionSimRunner h_run(fb);
        ASSERT_EQ(h_run.LoadRobotPackageFromFile(FixPath("ndof_gantry_ppprr_5dof.yaml")), jobs::MotionStatus::OK);
        ASSERT_EQ(h_run.StartJogJoint(0, -0.05, 0.25, "j0"), jobs::MotionStatus::OK); ASSERT_EQ(h_run.RunUntilSettled(), jobs::MotionStatus::OK);
        ASSERT_EQ(h_run.StartJogJoint(1, -0.05, 0.25, "j1"), jobs::MotionStatus::OK); ASSERT_EQ(h_run.RunUntilSettled(), jobs::MotionStatus::OK);
        ASSERT_EQ(h_run.StartJogJoint(2, 0.05, 0.25, "j2"), jobs::MotionStatus::OK); ASSERT_EQ(h_run.RunUntilSettled(), jobs::MotionStatus::OK);
        ASSERT_EQ(h_run.StartHoming(0.25, "h-3d"), jobs::MotionStatus::OK);
        std::array<double, 3> prev_tcp{}, cur_tcp{}, tmp_rpy{};
        ASSERT_TRUE(planning::ComputeAuthoritativeTcpPose11(h_run.Package(), tool, h_run.CurrentAllJointPositions(), prev_tcp, tmp_rpy));
        double max_t1_tcp_mm_s = 0.0;
        while (h_run.State() != jobs::RunnerState::IDLE) {
            ASSERT_EQ(h_run.RefreshJogKeepalive(), jobs::MotionStatus::OK);
            ASSERT_EQ(h_run.StepCycle(), jobs::MotionStatus::OK);
            ASSERT_TRUE(planning::ComputeAuthoritativeTcpPose11(h_run.Package(), tool, h_run.CurrentAllJointPositions(), cur_tcp, tmp_rpy));
            max_t1_tcp_mm_s = std::max(max_t1_tcp_mm_s, std::hypot(cur_tcp[0] - prev_tcp[0], std::hypot(cur_tcp[1] - prev_tcp[1], cur_tcp[2] - prev_tcp[2])) * 1000.0);
            prev_tcp = cur_tcp;
        }
        EXPECT_LE(max_t1_tcp_mm_s, 250.0);
        EXPECT_TRUE(h_run.IsHomed());
    }

    // D1 JointStateLogger backward-compatible + N-DOF round-trip + fail-closed validation
    {
        const auto sdir = MakeScratch("d1_ndof");
        dataplane::JointStateLogger d1(sdir, {}, HealthyDiskProbe);
        dataplane::JointStateRecord rec{};
        rec.ts_ns = 100000ULL;
        rec.seq = 7u;
        rec.active_joints = 5u;
        rec.joint_kind_mask11 = 0x0007u;
        rec.q11 = {0.400, 0.200, 0.300, 0.26, 0.43, 0, 0, 0, 0, 0, 0};
        rec.qd11 = {0.120, -0.050, 0.010, 0.30, -0.20, 0, 0, 0, 0, 0, 0};
        rec.cmd_q11 = rec.q11;
        for (std::size_t i = 0; i < 5u; ++i) {
            rec.q_rad[i] = rec.q11[i];
            rec.qd_rad_s[i] = rec.qd11[i];
            rec.cmd_q_rad[i] = rec.cmd_q11[i];
        }
        ASSERT_EQ(d1.AppendSample(rec), dataplane::LogStatus::OK);

        auto bad_tail = rec;
        bad_tail.ts_ns = 200000ULL;
        bad_tail.q11[7] = 0.01;  // inactive slot non-zero -> fail-closed
        EXPECT_EQ(d1.AppendSample(bad_tail), dataplane::LogStatus::INVALID_ARGUMENT);

        auto bad_mask = rec;
        bad_mask.ts_ns = 200000ULL;
        bad_mask.joint_kind_mask11 = 0x0040u;  // bit 6 set when active_joints == 5 -> fail-closed
        EXPECT_EQ(d1.AppendSample(bad_mask), dataplane::LogStatus::INVALID_ARGUMENT);
        d1.Close();

        std::ifstream raw_in(d1.JsonlPath());
        std::string raw_line;
        ASSERT_TRUE(std::getline(raw_in, raw_line));
        const auto jline = nlohmann::json::parse(raw_line);
        EXPECT_EQ(jline["num_joints"].get<int>(), 6);
        EXPECT_EQ(jline["q"].size(), 6u);
        EXPECT_EQ(jline["active_joints"].get<int>(), 5);
        EXPECT_EQ(jline["joint_kind_mask11"].get<int>(), 7);
        EXPECT_EQ(jline["q11"].size(), 11u);

        std::vector<dataplane::JointStateRecord> out;
        ASSERT_EQ(dataplane::JointStateLogger::ReadRecordsJsonl(d1.JsonlPath(), out), dataplane::LogStatus::OK);
        ASSERT_EQ(out.size(), 1u);
        EXPECT_EQ(out[0].active_joints, 5u);
        EXPECT_EQ(out[0].joint_kind_mask11, 7u);
        EXPECT_NEAR(out[0].q11[0], 0.400, 1e-12);
        EXPECT_NEAR(out[0].q11[4], 0.43, 1e-12);
    }
}

TEST(NdofPlanAndD1Test, Unit_ZmqDaemonIpcFullNdofMixedUnitsAnd9DofExternalAxes) {
    const auto base = MakeScratch("daemon_ipc");
    ipc::ControllerDaemonConfig cfg{};
    cfg.rep_endpoint = "tcp://127.0.0.1:0";
    cfg.pub_endpoint = "tcp://127.0.0.1:0";
    cfg.packages_dir = ROBOTCONTROLLER_FIXTURE_DIR;
    cfg.jobs_dir = base / "jobs";
    cfg.tools_dir = base / "tools";
    cfg.data_root = base / "data";
    cfg.session_id = "sess_b20_u4";
    cfg.operator_id = "op_b20";
    cfg.cycle_sleep_us = 250;
    cfg.disk_probe_fn = HealthyDiskProbe;
    std::filesystem::create_directories(cfg.jobs_dir);
    std::filesystem::create_directories(cfg.tools_dir);

    ipc::ControllerDaemonHost host(cfg);
    ASSERT_EQ(host.StartAsync(), ipc::DaemonStatus::OK);

    zmq::context_t ctx(1);
    zmq::socket_t req(ctx, zmq::socket_type::req);
    req.set(zmq::sockopt::rcvtimeo, 5000);
    req.connect(host.BoundRepEndpoint());
    int64_t ts = 10;

    const auto cat = CallRep(req, "GET_ROBOT_CATALOG", "cat", ts);
    ASSERT_EQ(cat.value("type", ""), "ROBOT_CATALOG");
    auto find_model = [&](const std::string& id) -> nlohmann::json {
        for (const auto& m : cat["payload"]["models"]) if (m.value("model_id", "") == id) return m;
        return nlohmann::json{};
    };
    const auto m_scara = find_model("ndof_scara_4dof");
    const auto m_gantry = find_model("ndof_gantry_ppprr_5dof");
    const auto m_cobot = find_model("ndof_cobot_7r");
    const auto m_wc9 = find_model("ndof_workcell_6r_track_pos_9dof");
    ASSERT_FALSE(m_scara.empty()); ASSERT_FALSE(m_gantry.empty()); ASSERT_FALSE(m_cobot.empty()); ASSERT_FALSE(m_wc9.empty());
    EXPECT_EQ(m_scara["num_joints"].get<int>(), 4); EXPECT_EQ(m_scara["joint_kind_mask11"].get<int>(), 8);
    EXPECT_EQ(m_gantry["num_joints"].get<int>(), 5); EXPECT_EQ(m_gantry["joint_kind_mask11"].get<int>(), 7);
    EXPECT_EQ(m_cobot["num_joints"].get<int>(), 7); EXPECT_EQ(m_cobot["joint_kind_mask11"].get<int>(), 0);
    EXPECT_EQ(m_wc9["num_joints"].get<int>(), 9); EXPECT_EQ(m_wc9["arm_dof"].get<int>(), 6);
    EXPECT_EQ(m_wc9["num_external_axes"].get<int>(), 3); EXPECT_EQ(m_wc9["joint_kind_mask11"].get<int>(), 64);

    // 5-DOF PPPRR gantry: select -> home -> mixed-unit JOG_JOINT (SI m + rad) -> JOG_CARTESIAN
    ASSERT_EQ(CallRep(req, "SELECT_ROBOT_MODEL", "sel-g", ts, {{"model_id", "ndof_gantry_ppprr_5dof"}}).value("type", ""),
              "SELECT_ROBOT_MODEL_ACK");
    ASSERT_EQ(CallRep(req, "START_HOMING", "hm-g", ts, {{"speed_scale", 0.25}}).value("type", ""), "HOMING_STATE");
    ASSERT_TRUE(WaitIdleAndHomed(req, ts, true));

    const auto jp0 = CallRep(req, "GET_JOINT_POSITIONS", "jp0", ts)["payload"];
    EXPECT_EQ(jp0["active_joints"].get<int>(), 5);
    EXPECT_EQ(jp0["joint_kind_mask11"].get<int>(), 7);
    const double x0_mm = jp0["tcp_xyz_mm"][0].get<double>();

    EXPECT_EQ(CallRep(req, "JOG_JOINT", "bad-j5", ts, {{"joint_idx", 5}, {"delta_rad", 0.01}, {"speed_scale", 0.2}}).value("type", ""),
              "ERROR");
    ASSERT_EQ(CallRep(req, "JOG_JOINT", "jg-x", ts, {{"joint_idx", 0}, {"delta_rad", 0.025}, {"speed_scale", 0.25}}).value("type", ""),
              "JOG_JOINT_ACK");
    ASSERT_TRUE(WaitIdleAndHomed(req, ts, true));
    const auto jp1 = CallRep(req, "GET_JOINT_POSITIONS", "jp1", ts)["payload"];
    EXPECT_NEAR(jp1["q11"][0].get<double>(), 0.425, 1e-4);
    EXPECT_NEAR(jp1["tcp_xyz_mm"][0].get<double>() - x0_mm, 25.0, 0.2);

    ASSERT_EQ(CallRep(req, "JOG_CARTESIAN", "jc-g", ts, {{"dx_mm", 12.0}, {"dy_mm", -8.0}, {"dz_mm", -6.0}, {"speed_scale", 0.20}}).value("type", ""),
              "JOG_CARTESIAN_ACK");
    ASSERT_TRUE(WaitIdleAndHomed(req, ts, true));
    const auto jp2 = CallRep(req, "GET_JOINT_POSITIONS", "jp2", ts)["payload"];
    EXPECT_NEAR(jp2["tcp_xyz_mm"][0].get<double>() - (x0_mm + 25.0), 12.0, 0.5);

    jobs::WaypointJob zjob{"gantry_zone_hit", "ndof_gantry_ppprr_5dof", "pkg_default", "base",
                           {{jobs::WaypointKind::JOINT, {0.600, 0.200, 0.300, 0.0, 0.0, 0.0}, {}, {1, 0, 0, 0}, 0.20}}};
    ASSERT_EQ(jobs::JobManager::SaveJobToFile(zjob, cfg.jobs_dir / "gantry_zone_hit.json"), jobs::JobStatus::OK);
    const nlohmann::json g_cz = nlohmann::json::array({{{"id", 2}, {"mode", "INSIDE_STOP"}, {"check_flange_and_wrist", true},
        {"origin_xyz_mm", {x0_mm + 200.0, jp2["tcp_xyz_mm"][1].get<double>(), jp2["tcp_xyz_mm"][2].get<double>()}},
        {"origin_rpy_rad", {0, 0, 0}}, {"min_xyz_mm", {-40, -40, -40}}, {"max_xyz_mm", {40, 40, 40}}}});
    ASSERT_EQ(CallRep(req, "CONFIGURE_WORKSPACE_ZONES", "gz1", ts, {{"cartesian_zones", g_cz}, {"axis_zones", nlohmann::json::array()}}).value("type", ""),
              "WORKSPACE_ZONES_CONFIGURED");
    const auto lj_blk = CallRep(req, "LOAD_JOB", "lj-gz", ts, {{"job_id", "gantry_zone_hit"}});
    EXPECT_EQ(lj_blk.value("type", ""), "ERROR");
    EXPECT_EQ(lj_blk["payload"].value("error_code", ""), "PREFLIGHT_FAILED");
    ASSERT_EQ(CallRep(req, "CONFIGURE_WORKSPACE_ZONES", "gz0", ts, {{"cartesian_zones", nlohmann::json::array()}, {"axis_zones", nlohmann::json::array()}}).value("type", ""),
              "WORKSPACE_ZONES_CONFIGURED");

    // 9-DOF workcell (6R + prismatic track + 2R positioner): select -> home -> external axes -> jog track & positioner
    ASSERT_EQ(CallRep(req, "SELECT_ROBOT_MODEL", "sel-9", ts, {{"model_id", "ndof_workcell_6r_track_pos_9dof"}}).value("type", ""),
              "SELECT_ROBOT_MODEL_ACK");
    ASSERT_EQ(CallRep(req, "START_HOMING", "hm-9", ts, {{"speed_scale", 0.25}}).value("type", ""), "HOMING_STATE");
    ASSERT_TRUE(WaitIdleAndHomed(req, ts, true));

    const auto ar9 = CallRep(req, "GET_ACTIVE_ROBOT", "ar9", ts)["payload"];
    EXPECT_EQ(ar9["num_joints"].get<int>(), 9);
    EXPECT_EQ(ar9["arm_dof"].get<int>(), 6);
    EXPECT_EQ(ar9["num_external_axes"].get<int>(), 3);
    EXPECT_EQ(ar9["joint_kind_mask11"].get<int>(), 64);
    EXPECT_EQ(ar9["joint_names"].size(), 9u);

    const auto ea0 = CallRep(req, "GET_EXTERNAL_AXES", "ea0", ts)["payload"];
    EXPECT_FALSE(ea0["calib_corrupt"].get<bool>());
    ASSERT_EQ(ea0["ext_axis_count"].get<int>(), 3);
    EXPECT_EQ(ea0["axes"][0]["type"].get<std::string>(), "prismatic");
    EXPECT_NEAR(ea0["axes"][0]["q_mm"].get<double>(), 250.0, 1e-3);
    EXPECT_EQ(ea0["axes"][1]["type"].get<std::string>(), "rotary");
    EXPECT_NEAR(ea0["axes"][1]["q_deg"].get<double>(), 15.0, 1e-3);

    ASSERT_EQ(CallRep(req, "JOG_JOINT", "jg-trk", ts, {{"joint_idx", 6}, {"delta_rad", 0.040}, {"speed_scale", 0.25}}).value("type", ""),
              "JOG_JOINT_ACK");
    ASSERT_TRUE(WaitIdleAndHomed(req, ts, true));
    const auto ea1 = CallRep(req, "GET_EXTERNAL_AXES", "ea1", ts)["payload"];
    EXPECT_NEAR(ea1["axes"][0]["q_mm"].get<double>(), 290.0, 0.1);

    req.close();
    ASSERT_EQ(host.Stop(), ipc::DaemonStatus::OK);

    // Verify emitted session D1 joint_states.jsonl contains 9-DOF records with active_joints=9, mask=64
    std::filesystem::path d1_file;
    for (const auto& entry : std::filesystem::recursive_directory_iterator(cfg.data_root)) {
        if (entry.path().filename() == "joint_states.jsonl") d1_file = entry.path();
    }
    ASSERT_FALSE(d1_file.empty());
    std::vector<dataplane::JointStateRecord> recs;
    ASSERT_EQ(dataplane::JointStateLogger::ReadRecordsJsonl(d1_file, recs), dataplane::LogStatus::OK);
    ASSERT_FALSE(recs.empty());
    EXPECT_EQ(recs.back().active_joints, 9u);
    EXPECT_EQ(recs.back().joint_kind_mask11, 64u);
    EXPECT_NEAR(recs.back().q11[6], 0.290, 1e-3);
}

TEST(NdofPlanAndD1Test, Property_RandomPosesAuthoritativeTcpCollisionAndQpCartesianJog) {
    const char* files[4] = {"ndof_scara_4dof.yaml", "ndof_gantry_ppprr_5dof.yaml",
                            "ndof_cobot_7r.yaml", "ndof_workcell_6r_track_pos_9dof.yaml"};
    std::mt19937 rng(0xB2040001u);
    std::uniform_real_distribution<double> u_small(-0.04, 0.04);

    for (const char* fn : files) {
        jobs::SimulatedFeedbackPort fb;
        jobs::MotionSimRunner runner(fb);
        ASSERT_EQ(runner.LoadRobotPackageFromFile(FixPath(fn)), jobs::MotionStatus::OK);
        const auto& pkg = runner.Package();
        const jobs::ToolFrameSnapshot tool{"welding_torch", "base", pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad};
        const auto home = runner.CurrentAllJointPositions();

        for (int iter = 0; iter < 50; ++iter) {
            auto q = home;
            for (int j = 0; j < pkg.safety.num_joints; ++j) {
                const auto u = static_cast<std::size_t>(j);
                q[u] = std::clamp(home[u] + u_small(rng), pkg.safety.q_min[u] + 1e-3, pkg.safety.q_max[u] - 1e-3);
            }
            std::array<double, 3> xyz{}, rpy{};
            ASSERT_TRUE(planning::ComputeAuthoritativeTcpPose11(pkg, tool, q, xyz, rpy));
            robotcore::kinematics::FkTransform wp{}, w_fk{};
            robotcore::kinematics::NdofJacobian6x11 jr{};
            ASSERT_EQ(robotcore::kinematics::ComputeNdofWorkcellRelativeFkAndJacobian(
                          pkg.ndof_urdf, q, tool.tcp_xyz_mm, tool.tcp_rpy_rad, wp, jr, &w_fk),
                      robotcore::kinematics::NdofStatus::OK);
            EXPECT_NEAR(xyz[0], w_fk[3], 1e-10);
            EXPECT_NEAR(xyz[1], w_fk[7], 1e-10);
            EXPECT_NEAR(xyz[2], w_fk[11], 1e-10);

            std::array<planning::NdofCapsule3D, 16> caps{};
            std::size_t n_caps = 0;
            ASSERT_TRUE(planning::BuildNdofCapsules11(pkg, tool, q, caps, n_caps));
            ASSERT_GE(n_caps, 1u);
            EXPECT_TRUE(caps[n_caps - 1u].is_torch);
            EXPECT_NEAR(caps[n_caps - 1u].p1[0], xyz[0], 1e-9);
            EXPECT_NEAR(caps[n_caps - 1u].p1[1], xyz[1], 1e-9);
            EXPECT_NEAR(caps[n_caps - 1u].p1[2], xyz[2], 1e-9);
        }

        robotcore::trajectory::JointPtpNPlan jog_plan{};
        ASSERT_EQ(planning::PlanNdofCartesianJog(pkg, runner.T1LimitsN(), home, 6.0, -4.0, 5.0, 0.20, jog_plan),
                  jobs::MotionStatus::OK);
        EXPECT_TRUE(jog_plan.valid);
    }
}

TEST(NdofPlanAndD1Test, FuzzAndTiming_AdversarialInputsFailClosedAndBoundedLatency) {
    jobs::SimulatedFeedbackPort fb;
    jobs::MotionSimRunner runner(fb);
    ASSERT_EQ(runner.LoadRobotPackageFromFile(FixPath("ndof_gantry_ppprr_5dof.yaml")), jobs::MotionStatus::OK);
    const auto& pkg = runner.Package();
    const jobs::ToolFrameSnapshot tool{"welding_torch", "base", pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad};
    const auto q0 = runner.CurrentAllJointPositions();

    const double qnan = std::numeric_limits<double>::quiet_NaN();
    const double qinf = std::numeric_limits<double>::infinity();
    robotcore::trajectory::JointPtpNPlan pl{};
    EXPECT_EQ(planning::PlanNdofCartesianJog(pkg, runner.T1LimitsN(), q0, qnan, 0.0, 0.0, 0.2, pl),
              jobs::MotionStatus::INVALID_ARGUMENT);
    EXPECT_EQ(planning::PlanNdofCartesianJog(pkg, runner.T1LimitsN(), q0, 600.0, 0.0, 0.0, 0.2, pl),
              jobs::MotionStatus::INVALID_ARGUMENT);
    EXPECT_EQ(planning::PlanNdofCartesianJog(pkg, runner.T1LimitsN(), q0, 5.0, 0.0, 0.0, 0.5, pl),
              jobs::MotionStatus::INVALID_ARGUMENT);

    const auto fdir = MakeScratch("fuzz_d1");
    std::mt19937 rng(0xB204F022u);
    for (int i = 0; i < 500; ++i) {
        const auto p = fdir / ("bad_" + std::to_string(i) + ".jsonl");
        {
            std::ofstream out(p, std::ios::binary);
            if (i % 4 == 0) out << R"({"schema_version":"joint-state-d1/0.1","ts_ns":1,"seq":1,"num_joints":6,"active_joints":12,"q":[0,0,0,0,0,0],"qd":[0,0,0,0,0,0],"cmd_q":[0,0,0,0,0,0],"safety_verdict":0,"violation_code":0})" << "\n";
            else if (i % 4 == 1) out << R"({"schema_version":"joint-state-d1/0.1","ts_ns":1,"seq":1,"num_joints":6,"active_joints":4,"joint_kind_mask11":32,"q":[0,0,0,0,0,0],"qd":[0,0,0,0,0,0],"cmd_q":[0,0,0,0,0,0],"safety_verdict":0,"violation_code":0})" << "\n";
            else if (i % 4 == 2) out << R"({"schema_version":"joint-state-d1/0.1","ts_ns":1,"seq":1,"num_joints":6,"active_joints":4,"q":[0,0,0,0,0,0],"qd":[0,0,0,0,0,0],"cmd_q":[0,0,0,0,0,0],"q11":[0,0,0,0,1,0,0,0,0,0,0],"safety_verdict":0,"violation_code":0})" << "\n";
            else out << "{\"corrupt\":" << (rng() % 9999) << "}\n";
        }
        std::vector<dataplane::JointStateRecord> recs;
        EXPECT_EQ(dataplane::JointStateLogger::ReadRecordsJsonl(p, recs), dataplane::LogStatus::PARSE_ERROR);
        auto q_bad = q0;
        q_bad[static_cast<std::size_t>(i % 5)] = (i & 1) ? qnan : qinf;
        std::array<double, 3> x{}, r{};
        EXPECT_FALSE(planning::ComputeAuthoritativeTcpPose11(pkg, tool, q_bad, x, r));
    }

    // Timing benchmark: CheckPoseCollisionFree11 & PlanNdofCartesianJog
    const nlohmann::json ws_doc = {
        {"schema_version", "world-snapshot/0.1"}, {"ts_ns", 1000ULL}, {"scene_revision", 1},
        {"producer", "test"}, {"units", {{"length", "mm"}, {"angle", "rad"}}}, {"frames", nlohmann::json::array()},
        {"obstacles", nlohmann::json::array({{{"obstacle_id", "obs1"}, {"kind", "fixture"}, {"frame_id", "base"},
            {"center_mm", {900.0, 400.0, 200.0}}, {"quat_wxyz", {1.0, 0.0, 0.0, 0.0}}, {"half_extents_mm", {100, 100, 100}}}})}
    };
    planning::ValidatedSceneView scene{};
    ASSERT_EQ(planning::ParseWorldSnapshotForPlanning(ws_doc.dump(), scene), planning::CollisionVerdict::CLEAR);
    planning::CollisionCheckConfig ccfg{};

    std::vector<uint64_t> col_ns(400), jog_ns(100);
    for (std::size_t i = 0; i < col_ns.size(); ++i) {
        const auto t0 = std::chrono::steady_clock::now();
        const auto rep = planning::CheckPoseCollisionFree11(pkg, tool, q0, scene, 1200ULL, ccfg);
        const auto t1 = std::chrono::steady_clock::now();
        ASSERT_EQ(rep.verdict, planning::CollisionVerdict::CLEAR);
        col_ns[i] = static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(t1 - t0).count());
    }
    for (std::size_t i = 0; i < jog_ns.size(); ++i) {
        const auto t0 = std::chrono::steady_clock::now();
        ASSERT_EQ(planning::PlanNdofCartesianJog(pkg, runner.T1LimitsN(), q0, 8.0, -5.0, 4.0, 0.20, pl), jobs::MotionStatus::OK);
        const auto t1 = std::chrono::steady_clock::now();
        jog_ns[i] = static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(t1 - t0).count());
    }
    std::sort(col_ns.begin(), col_ns.end());
    std::sort(jog_ns.begin(), jog_ns.end());
    std::cout << "[B20_U4_TIMING_NS] col11_p50=" << col_ns[col_ns.size() / 2]
              << " col11_p99=" << col_ns[(col_ns.size() * 99) / 100]
              << " qp_jog_p50=" << jog_ns[jog_ns.size() / 2] << "\n";
    EXPECT_LT(col_ns[col_ns.size() / 2], 50000ULL);
    EXPECT_LT(jog_ns[jog_ns.size() / 2], 2000000ULL);
}

}  // namespace

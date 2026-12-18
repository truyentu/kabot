#include "robotcontroller/ipc/ControllerDaemonHost.hpp"
#include <gtest/gtest.h>
#include <atomic>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <string>
#include <thread>
#include <vector>

namespace {
using namespace robotcontroller::dataplane;
using namespace robotcontroller::ipc;
using namespace robotcontroller::jobs;

std::atomic<uint64_t> g_u2_seq{1ULL};

std::filesystem::path MakeScratch(const char* tag) {
    return std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) /
           ("studio_u2_" + std::string(tag) + "_" + std::to_string(DefaultMonotonicNowNs()) + "_" +
            std::to_string(g_u2_seq.fetch_add(1ULL)));
}

std::string MakeReq(const std::string& type, const std::string& cid, int64_t ts_ms,
                    const nlohmann::json& payload = nlohmann::json::object(),
                    const char* schema = kIpcSchemaV11) {
    return nlohmann::json{{"schema_version", schema}, {"type", type}, {"correlation_id", cid},
                          {"ts_ms", ts_ms}, {"payload", payload}}
        .dump();
}

std::string SendReqRaw(zmq::socket_t& req, const std::string& raw) {
    req.send(zmq::buffer(raw), zmq::send_flags::none);
    zmq::message_t rep;
    const auto res = req.recv(rep, zmq::recv_flags::none);
    EXPECT_TRUE(res.has_value());
    return res.has_value() ? rep.to_string() : std::string{};
}

nlohmann::json SendReq(zmq::socket_t& req, const std::string& raw) {
    const std::string s = SendReqRaw(req, raw);
    return s.empty() ? nlohmann::json{} : nlohmann::json::parse(s, nullptr, false);
}

nlohmann::json BuildWeldJobJson(const std::string& job_id, const std::array<double, 3>& hm,
                                const std::array<double, 4>& hq, const std::string& rname,
                                bool nested_4x4 = false) {
    // Workpiece frame is Rz(+90 deg) at hm: p_base = [hm0 - y_wp, hm1 + x_wp, hm2 + z_wp].
    const double c = 0.70710678118654752440, s = -0.70710678118654752440;
    const double qw = c * hq[0] - s * hq[3];
    const double qx = c * hq[1] - s * hq[2];
    const double qy = c * hq[2] + s * hq[1];
    const double qz = c * hq[3] + s * hq[0];
    nlohmann::json tf_json = nested_4x4
        ? nlohmann::json{{0.0, -1.0, 0.0, hm[0]}, {1.0, 0.0, 0.0, hm[1]}, {0.0, 0.0, 1.0, hm[2]}, {0.0, 0.0, 0.0, 1.0}}
        : nlohmann::json{0.0, -1.0, 0.0, hm[0], 1.0, 0.0, 0.0, hm[1], 0.0, 0.0, 1.0, hm[2], 0.0, 0.0, 0.0, 1.0};
    return nlohmann::json{
        {"schema_version", "weld-job/0.1"},
        {"job_id", job_id},
        {"source_provenance",
         {{"project_id", "proj_studio_u2"},
          {"scan_asset_id", "scan_u2"},
          {"scan_revision", 7},
          {"producer", "RobotController.Studio"},
          {"producer_version", "1.0.0"},
          {"content_hash", "sha256:0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef"}}},
        {"units", {{"length", "mm"}, {"angle", "rad"}, {"feed", "mm_s"}}},
        {"workpiece_frame",
         {{"frame_id", "wp_rot90"},
          {"parent", "base"},
          {"transform_parent_to_frame", std::move(tf_json)}}},
        {"seams",
         nlohmann::json::array({{{"seam_id", "seam_fillet_01"},
                                 {"review_status", "accepted"},
                                 {"geometry",
                                  {{"type", "polyline3d"},
                                   {"frame_id", "wp_rot90"},
                                   {"points", {{0.0, 0.0, 0.0}, {24.0, -10.0, 5.0}}}}}},
                                {{"seam_id", "seam_base_02"},
                                 {"review_status", "accepted"},
                                 {"geometry",
                                  {{"type", "polyline3d"},
                                   {"frame_id", "base"},
                                   {"points", {{hm[0], hm[1], hm[2]}, {hm[0] + 10.0, hm[1] + 24.0, hm[2] + 5.0}}}}}},
                                {{"seam_id", "seam_default_wp_03"},
                                 {"review_status", "accepted"},
                                 {"geometry",
                                  {{"type", "polyline3d"},
                                   {"points", {{0.0, 0.0, 0.0}, {6.0, 4.0, -2.0}}}}}}})},
        {"torch_path",
         {{"status", "validated"},
          {"frame_id", "wp_rot90"},
          {"samples",
           nlohmann::json::array(
               {{{"position_mm", {0.0, 0.0, 10.0}},
                 {"orientation", {{"format", "xyzw"}, {"value", {qx, qy, qz, qw}}}},
                 {"approach", true},
                 {"retract", false},
                 {"process", {{"travel_speed_mm_s", 160.0}}}},
                {{"position_mm", {0.0, 0.0, 0.0}},
                 {"orientation", {{"format", "xyzw"}, {"value", {qx, qy, qz, qw}}}},
                 {"approach", false},
                 {"retract", false},
                 {"process", {{"travel_speed_mm_s", 160.0}}}},
                {{"position_mm", {24.0, 0.0, 0.0}},
                 {"orientation", {{"format", "xyzw"}, {"value", {qx, qy, qz, qw}}}},
                 {"approach", false},
                 {"retract", false},
                 {"process", {{"travel_speed_mm_s", 160.0}}}},
                {{"position_mm", {24.0, 0.0, 10.0}},
                 {"orientation", {{"format", "xyzw"}, {"value", {qx, qy, qz, qw}}}},
                 {"approach", false},
                 {"retract", true},
                 {"process", {{"travel_speed_mm_s", 160.0}}}}})}}},
        {"robot_requirements",
         {{"tcp_id", "welding_torch"}, {"robot_package_id", rname}, {"external_axes", nlohmann::json::array()}}},
        {"validation", {{"geometry_checked", true}, {"ik_checked", true}, {"collision_checked", true}}},
        {"weave_ownership", "none"},
        {"trajectory_contains_weave", false}};
}

struct DaemonHarness {
    std::filesystem::path root;
    std::unique_ptr<ControllerDaemonHost> host;

    explicit DaemonHarness(const char* tag, const std::string& model_id = "robot_package_e2_valid") : root(MakeScratch(tag)) {
        const auto pkgs = root / "pkgs";
        std::filesystem::create_directories(pkgs);
        std::filesystem::create_directories(root / "jobs");
        std::filesystem::create_directories(root / "tools");
        std::filesystem::create_directories(root / "data");
        std::filesystem::create_directories(root / "pins");
        for (const auto& entry : std::filesystem::directory_iterator(ROBOTCONTROLLER_FIXTURE_DIR)) {
            if (entry.path().extension() == ".yaml") {
                std::filesystem::copy_file(entry.path(), pkgs / entry.path().filename(),
                                           std::filesystem::copy_options::overwrite_existing);
            }
        }
        ControllerDaemonConfig cfg{};
        cfg.rep_endpoint = "tcp://127.0.0.1:0";
        cfg.pub_endpoint = "tcp://127.0.0.1:0";
        cfg.packages_dir = pkgs;
        cfg.jobs_dir = root / "jobs";
        cfg.tools_dir = root / "tools";
        cfg.data_root = root / "data";
        cfg.sim_pin_dir = root / "pins";
        cfg.initial_model_id = model_id;
        cfg.session_id = std::string("sess_") + tag;
        cfg.operator_id = "op_u2";
        cfg.pub_heartbeat_cycles = 5u;
        cfg.pub_joint_telemetry_cycles = 5u;
        cfg.cycle_sleep_us = 100u;
        cfg.max_runtime_ms = 60000ULL;
        host = std::make_unique<ControllerDaemonHost>(std::move(cfg));
        EXPECT_EQ(host->StartAsync(), DaemonStatus::OK);
    }

    ~DaemonHarness() {
        if (host) (void)host->Stop();
        std::error_code ec;
        std::filesystem::remove_all(root, ec);
    }
};

WaypointJob HomeAndSeedWaypoint(zmq::socket_t& req, const std::filesystem::path& jobs_dir, int64_t& ts) {
    EXPECT_TRUE(SendReq(req, MakeReq("START_HOMING", "hm1", ts++))["payload"].value("ok", false));
    bool homed = false;
    for (int i = 0; i < 300 && !homed; ++i) {
        if (SendReq(req, MakeReq("GET_STATUS", "hmq", ts++))["payload"].value("is_homed", false)) { homed = true; break; }
        std::this_thread::sleep_for(std::chrono::milliseconds(15));
    }
    EXPECT_TRUE(homed);
    EXPECT_TRUE(SendReq(req, MakeReq("RECORD_WAYPOINT", "rw1", ts++, {{"kind", "CARTESIAN"}, {"speed_scale", 0.25}}))["payload"].value("ok", false));
    EXPECT_TRUE(SendReq(req, MakeReq("SAVE_TEACH_PATH", "sv1", ts++, {{"job_id", "seed_u2"}, {"clear_after_save", true}}))["payload"].value("ok", false));
    WaypointJob seed{};
    EXPECT_EQ(JobManager::ReadJobFromFile(jobs_dir / "seed_u2.json", seed), JobStatus::OK);
    return seed;
}

nlohmann::json WaitForPubJointTelemetry(zmq::socket_t& sub, int max_tries = 120) {
    for (int i = 0; i < max_tries; ++i) {
        zmq::message_t msg;
        if (sub.recv(msg, zmq::recv_flags::none).has_value()) {
            const auto j = nlohmann::json::parse(msg.to_string(), nullptr, false);
            if (!j.is_discarded() && j.value("type", "") == "JOINT_TELEMETRY") return j;
        }
    }
    return {};
}

nlohmann::json StripG07PubTelemetryStamps(nlohmann::json p) {
    for (const char* k : {"controller_boot_id", "telemetry_epoch", "epoch", "topic_sequence", "seq",
                          "sample_timestamp_ns", "robot_config_revision", "cell_revision", "cell_context_sha256"}) {
        p.erase(k);
    }
    return p;
}

TEST(StudioUnifyIpcTest, PubJointTelemetryEmitsStudioAliases6DofAnd9Dof) {
    struct Case { const char* tag; const char* model; std::size_t exp_ext; };
    for (const Case c : {Case{"pub6", "robot_package_e2_valid", 0u}, Case{"pub9", "ndof_workcell_6r_track_pos_9dof", 3u}}) {
        DaemonHarness h(c.tag, c.model);
        zmq::context_t zctx(1);
        zmq::socket_t sub(zctx, zmq::socket_type::sub);
        sub.set(zmq::sockopt::linger, 0);
        sub.set(zmq::sockopt::rcvtimeo, 250);
        sub.set(zmq::sockopt::subscribe, "");
        sub.connect(h.host->BoundPubEndpoint());

        const auto env = WaitForPubJointTelemetry(sub);
        ASSERT_TRUE(env.is_object()) << "Did not receive JOINT_TELEMETRY PUB for " << c.model;
        ASSERT_EQ(env.value("type", ""), "JOINT_TELEMETRY");
        const auto& p = env["payload"];
        ASSERT_TRUE(p.value("ok", false));
        ASSERT_TRUE(p.contains("q_rad") && p["q_rad"].is_array() && p["q_rad"].size() == 6u);
        ASSERT_TRUE(p.contains("q11") && p["q11"].is_array() && p["q11"].size() == 11u);
        ASSERT_TRUE(p.contains("joints_rad") && p["joints_rad"].is_array() && p["joints_rad"].size() == 6u);
        for (std::size_t i = 0; i < 6u; ++i) {
            EXPECT_NEAR(p["joints_rad"][i].get<double>(), p["q_rad"][i].get<double>(), 1e-12);
        }
        ASSERT_TRUE(p.contains("external_axes_rad") && p["external_axes_rad"].is_array());
        ASSERT_EQ(p["external_axes_rad"].size(), c.exp_ext);
        for (std::size_t k = 0; k < c.exp_ext; ++k) {
            EXPECT_NEAR(p["external_axes_rad"][k].get<double>(), p["q11"][6u + k].get<double>(), 1e-12);
        }
        ASSERT_TRUE(p.contains("runner_state") && p["runner_state"].is_string());
        EXPECT_FALSE(p["runner_state"].get<std::string>().empty());

        zmq::socket_t req(zctx, zmq::socket_type::req);
        req.set(zmq::sockopt::linger, 0);
        req.set(zmq::sockopt::rcvtimeo, 2000);
        req.connect(h.host->BoundRepEndpoint());
        const auto jp_rep = SendReq(req, MakeReq("GET_JOINT_POSITIONS", "jp-par", 500));
        ASSERT_EQ(jp_rep.value("type", ""), "JOINT_POSITIONS");
        EXPECT_TRUE(p.contains("controller_boot_id") && p.contains("topic_sequence") && p.contains("sample_timestamp_ns"));
        EXPECT_EQ(jp_rep["payload"], StripG07PubTelemetryStamps(p));
    }
}

TEST(StudioUnifyIpcTest, GetStagedWeldJobRoundTripNested4x4DryRunFaultAndInvalidation) {
    DaemonHarness h("staged", "robot_package_e2_valid");
    zmq::context_t zctx(1);
    zmq::socket_t req(zctx, zmq::socket_type::req);
    req.set(zmq::sockopt::linger, 0);
    req.set(zmq::sockopt::rcvtimeo, 3000);
    req.set(zmq::sockopt::sndtimeo, 3000);
    req.connect(h.host->BoundRepEndpoint());

    int64_t ts = 1000;
    const auto empty_rep = SendReq(req, MakeReq("GET_STAGED_WELD_JOB", "st0", ts++));
    ASSERT_EQ(empty_rep.value("type", ""), "STAGED_WELD_JOB");
    ASSERT_TRUE(empty_rep["payload"].value("ok", false));
    EXPECT_FALSE(empty_rep["payload"].value("has_staged_job", true));
    EXPECT_EQ(empty_rep["payload"].value("source_kind", ""), "NONE");
    EXPECT_TRUE(empty_rep["payload"]["workpiece_frame"].is_null());
    EXPECT_TRUE(empty_rep["payload"]["seams"].is_array() && empty_rep["payload"]["seams"].empty());

    const WaypointJob seed = HomeAndSeedWaypoint(req, h.root / "jobs", ts);
    const auto hm = seed.waypoints.front().pos_mm;
    const auto hq = seed.waypoints.front().quat_wxyz;
    const auto weld_doc = BuildWeldJobJson("studio_job_001", hm, hq, seed.robot_name, true);

    const auto imp = SendReq(req, MakeReq("IMPORT_WELD_JOB", "imp1", ts++, {{"weld_job", weld_doc}}));
    ASSERT_EQ(imp.value("type", ""), "WELD_JOB_IMPORTED") << imp.dump();

    const auto staged = SendReq(req, MakeReq("GET_STAGED_WELD_JOB", "st1", ts++));
    ASSERT_EQ(staged.value("type", ""), "STAGED_WELD_JOB") << staged.dump();
    const auto& sp = staged["payload"];
    ASSERT_TRUE(sp.value("ok", false));
    EXPECT_TRUE(sp.value("has_staged_job", false));
    EXPECT_EQ(sp.value("source_kind", ""), "WELD_JOB_V01");
    EXPECT_EQ(sp.value("job_id", ""), "studio_job_001");
    EXPECT_EQ(sp.value("project_id", ""), "proj_studio_u2");
    EXPECT_EQ(sp.value("scan_asset_id", ""), "scan_u2");
    EXPECT_EQ(sp.value("scan_revision", 0ULL), 7ULL);
    EXPECT_EQ(sp.value("producer", ""), "RobotController.Studio");
    EXPECT_EQ(sp.value("producer_version", ""), "1.0.0");
    EXPECT_EQ(sp.value("content_hash", ""), "sha256:0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef");
    EXPECT_EQ(sp.value("workpiece_frame_id", ""), "wp_rot90");
    EXPECT_EQ(sp.value("robot_package_id", ""), seed.robot_name);
    EXPECT_EQ(sp.value("tcp_id", ""), "welding_torch");
    EXPECT_EQ(sp.value("total_segments", 0), 4);
    EXPECT_GE(sp.value("weld_segments", 0), 1);
    EXPECT_EQ(sp.value("accepted_seam_count", 0), 3);
    EXPECT_EQ(sp.value("torch_path_count", 0), 4);
    EXPECT_EQ(sp.value("weave_ownership", ""), "none");
    EXPECT_FALSE(sp.value("trajectory_contains_weave", true));
    EXPECT_TRUE(sp["upstream_validation"].value("geometry_checked", false));
    EXPECT_TRUE(sp["upstream_validation"].value("ik_checked", false));
    EXPECT_TRUE(sp["upstream_validation"].value("collision_checked", false));
    EXPECT_TRUE(sp.value("controller_preflight_verified", false));
    EXPECT_EQ(sp.value("job_state", ""), "PREFLIGHT_OK");
    EXPECT_EQ(sp.value("runner_state", ""), "IDLE");
    EXPECT_EQ(sp.value("weld_state", ""), "IDLE");
    EXPECT_FALSE(sp.value("recipe_configured", true));
    EXPECT_FALSE(sp.value("geometry_truncated", true));

    ASSERT_TRUE(sp["workpiece_frame"].is_object());
    EXPECT_EQ(sp["workpiece_frame"].value("frame_id", ""), "wp_rot90");
    EXPECT_EQ(sp["workpiece_frame"].value("parent", ""), "base");
    ASSERT_EQ(sp["workpiece_frame"]["transform_parent_to_frame"].size(), 16u);
    EXPECT_NEAR(sp["workpiece_frame"]["transform_parent_to_frame"][3].get<double>(), hm[0], 1e-6);

    ASSERT_EQ(sp["seams"].size(), 3u);
    // Seam 0 (wp_rot90): [24, -10, 5] -> [hm0 + 10, hm1 + 24, hm2 + 5]
    EXPECT_NEAR(sp["seams"][0]["points_base_mm"][1][0].get<double>(), hm[0] + 10.0, 1e-4);
    EXPECT_NEAR(sp["seams"][0]["points_base_mm"][1][1].get<double>(), hm[1] + 24.0, 1e-4);
    EXPECT_NEAR(sp["seams"][0]["points_base_mm"][1][2].get<double>(), hm[2] + 5.0, 1e-4);
    // Seam 1 (base): [hm0 + 10, hm1 + 24, hm2 + 5] -> inv -> [24, -10, 5]
    EXPECT_NEAR(sp["seams"][1]["points_wp_mm"][1][0].get<double>(), 24.0, 1e-4);
    EXPECT_NEAR(sp["seams"][1]["points_wp_mm"][1][1].get<double>(), -10.0, 1e-4);
    EXPECT_NEAR(sp["seams"][1]["points_wp_mm"][1][2].get<double>(), 5.0, 1e-4);
    // Seam 2 (omitted frame_id defaults to wp_rot90): [6, 4, -2] -> [hm0 - 4, hm1 + 6, hm2 - 2]
    EXPECT_EQ(sp["seams"][2].value("frame_id", ""), "wp_rot90");
    EXPECT_NEAR(sp["seams"][2]["points_base_mm"][1][0].get<double>(), hm[0] - 4.0, 1e-4);
    EXPECT_NEAR(sp["seams"][2]["points_base_mm"][1][1].get<double>(), hm[1] + 6.0, 1e-4);
    EXPECT_NEAR(sp["seams"][2]["points_base_mm"][1][2].get<double>(), hm[2] - 2.0, 1e-4);

    // Configure recipe & execute T1 dry-run to COMPLETED, then verify E-stop fail-closes controller_preflight_verified
    ASSERT_TRUE(SendReq(req, MakeReq("SET_WELD_RECIPE", "rc1", ts++,
                                     {{"recipe_id", "mig_u2"}, {"wire_feed_mm_min", 6000.0}, {"voltage_v", 22.0}, {"current_a", 180.0}, {"travel_speed_mm_s", 10.0}}))["payload"].value("ok", false));
    ASSERT_TRUE(SendReq(req, MakeReq("START_JOB", "run1", ts++, {{"allow_t1_dry_run", true}}))["payload"].value("ok", false));
    bool completed = false;
    for (int i = 0; i < 1500 && !completed; ++i) {
        const auto cur = SendReq(req, MakeReq("GET_STAGED_WELD_JOB", "st_run", ts++))["payload"];
        if (cur.value("job_state", "") == "COMPLETED") {
            EXPECT_TRUE(cur.value("recipe_configured", false));
            EXPECT_EQ(cur.value("active_recipe_id", ""), "mig_u2");
            EXPECT_TRUE(cur.value("controller_preflight_verified", false));
            completed = true;
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(15));
    }
    ASSERT_TRUE(completed);

    // Trigger E-stop pin after COMPLETED -> controller_preflight_verified MUST become false (fail-closed)
    { std::ofstream pin(h.root / "pins" / "estop_assert", std::ios::binary); pin << "1\n"; }
    bool faulted = false;
    for (int i = 0; i < 100 && !faulted; ++i) {
        const auto st = SendReq(req, MakeReq("GET_STAGED_WELD_JOB", "st_flt", ts++))["payload"];
        if (st.value("runner_state", "") == "FAULT_LATCHED") {
            EXPECT_FALSE(st.value("controller_preflight_verified", true));
            faulted = true;
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(15));
    }
    ASSERT_TRUE(faulted);
    { std::ofstream pin(h.root / "pins" / "estop_release", std::ios::binary); pin << "1\n"; }
    bool acked = false;
    for (int i = 0; i < 100 && !acked; ++i) {
        if (SendReq(req, MakeReq("ACKNOWLEDGE_SAFETY_FAULT", "ack1", ts++, {{"operator_confirmed", true}}))["payload"].value("ok", false)) {
            acked = true;
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(15));
    }
    ASSERT_TRUE(acked);

    // Re-import -> SELECT_ACTIVE_TOOL resets JobManager to EMPTY -> GET_STAGED_WELD_JOB MUST fail-close
    ASSERT_TRUE(SendReq(req, MakeReq("IMPORT_WELD_JOB", "imp2", ts++, {{"weld_job", weld_doc}}))["payload"].value("ok", false));
    ASSERT_TRUE(SendReq(req, MakeReq("GET_STAGED_WELD_JOB", "st2", ts++))["payload"].value("has_staged_job", false));
    ASSERT_TRUE(SendReq(req, MakeReq("SELECT_ACTIVE_TOOL", "sat1", ts++, {{"tcp_id", "welding_torch"}}))["payload"].value("ok", false));
    const auto after_tool = SendReq(req, MakeReq("GET_STAGED_WELD_JOB", "st3", ts++))["payload"];
    EXPECT_FALSE(after_tool.value("has_staged_job", true));
    EXPECT_EQ(after_tool.value("weld_segments", -1), 0);

    // Re-import -> failed candidate LOAD_JOB preserves committed JobManager stage (G-06 08-D §4.2)
    ASSERT_TRUE(SendReq(req, MakeReq("IMPORT_WELD_JOB", "imp3", ts++, {{"weld_job", weld_doc}}))["payload"].value("ok", false));
    EXPECT_FALSE(SendReq(req, MakeReq("LOAD_JOB", "lj_bad", ts++, {{"job_id", "nonexistent_job_xyz"}}))["payload"].value("ok", true));
    const auto after_bad_load = SendReq(req, MakeReq("GET_STAGED_WELD_JOB", "st4", ts++))["payload"];
    EXPECT_TRUE(after_bad_load.value("has_staged_job", false));
    EXPECT_EQ(after_bad_load.value("weld_segments", -1), 1);

    // Re-import -> invalid IMPORT_WELD_JOB preserves previously staged job (FI-01), while SELECT_ROBOT_MODEL clears it
    ASSERT_TRUE(SendReq(req, MakeReq("IMPORT_WELD_JOB", "imp4", ts++, {{"weld_job", weld_doc}}))["payload"].value("ok", false));
    EXPECT_FALSE(SendReq(req, MakeReq("IMPORT_WELD_JOB", "imp_bad", ts++, {{"weld_job", {{"schema_version", "bad"}}}}))["payload"].value("ok", true));
    EXPECT_TRUE(SendReq(req, MakeReq("GET_STAGED_WELD_JOB", "st5", ts++))["payload"].value("has_staged_job", false));

    ASSERT_TRUE(SendReq(req, MakeReq("IMPORT_WELD_JOB", "imp5", ts++, {{"weld_job", weld_doc}}))["payload"].value("ok", false));
    ASSERT_TRUE(SendReq(req, MakeReq("SELECT_ROBOT_MODEL", "sel1", ts++, {{"model_id", "robot_package_e2_valid"}}))["payload"].value("ok", false));
    EXPECT_FALSE(SendReq(req, MakeReq("GET_STAGED_WELD_JOB", "st6", ts++))["payload"].value("has_staged_job", true));
}

TEST(StudioUnifyIpcTest, ContinuousWeldJobMetadataAndOversizedWireBudget) {
    DaemonHarness h("cont_wire", "robot_package_e2_valid");
    zmq::context_t zctx(1);
    zmq::socket_t req(zctx, zmq::socket_type::req);
    req.set(zmq::sockopt::linger, 0);
    req.set(zmq::sockopt::rcvtimeo, 3000);
    req.set(zmq::sockopt::sndtimeo, 3000);
    req.connect(h.host->BoundRepEndpoint());

    int64_t ts = 5000;
    const WaypointJob seed = HomeAndSeedWaypoint(req, h.root / "jobs", ts);
    const auto hm = seed.waypoints.front().pos_mm;
    const auto hq = seed.waypoints.front().quat_wxyz;

    // 1) PLAN_CONTINUOUS_WELD_JOB populates authoritative robot_package_id, tcp_id, and base polyline seams[]
    const nlohmann::json cont_req{
        {"job_id", "cont_studio_u2"},
        {"seam_start_pose", {{"pos_mm", {hm[0], hm[1], hm[2]}}, {"quat_wxyz", {hq[0], hq[1], hq[2], hq[3]}}}},
        {"segments", nlohmann::json::array({{{"kind", "MOVE_L"},
                                             {"target_pose", {{"pos_mm", {hm[0], hm[1] + 20.0, hm[2]}}, {"quat_wxyz", {hq[0], hq[1], hq[2], hq[3]}}}},
                                             {"speed_mm_s", 20.0}}})}};
    const auto c_rep = SendReq(req, MakeReq("PLAN_CONTINUOUS_WELD_JOB", "pc1", ts++, cont_req));
    ASSERT_EQ(c_rep.value("type", ""), "CONTINUOUS_WELD_JOB_PLANNED") << c_rep.dump();

    const auto cst = SendReq(req, MakeReq("GET_STAGED_WELD_JOB", "cst1", ts++))["payload"];
    EXPECT_TRUE(cst.value("has_staged_job", false));
    EXPECT_EQ(cst.value("source_kind", ""), "CONTINUOUS_WELD_JOB");
    EXPECT_EQ(cst.value("job_id", ""), "cont_studio_u2");
    EXPECT_EQ(cst.value("robot_package_id", ""), seed.robot_name);
    EXPECT_EQ(cst.value("tcp_id", ""), "welding_torch");
    EXPECT_EQ(cst.value("workpiece_frame_id", ""), "base");
    EXPECT_TRUE(cst["workpiece_frame"].is_null());
    EXPECT_EQ(cst.value("accepted_seam_count", 0), 1);
    EXPECT_EQ(cst.value("torch_path_count", 0), 2);
    ASSERT_EQ(cst["seams"].size(), 1u);
    ASSERT_EQ(cst["seams"][0]["points_base_mm"].size(), 2u);
    EXPECT_NEAR(cst["seams"][0]["points_base_mm"][1][1].get<double>(), hm[1] + 20.0, 1e-4);

    // 2) Oversized weld-job/0.1 imported from file (70 seams x 300 pts) stays strictly <= 65,536 B wire limit
    auto big_doc = BuildWeldJobJson("studio_big_70x300", hm, hq, seed.robot_name, false);
    nlohmann::json many_seams = nlohmann::json::array();
    for (int si = 0; si < 70; ++si) {
        nlohmann::json pts = nlohmann::json::array();
        for (int pi = 0; pi < 300; ++pi) {
            pts.push_back({static_cast<double>(pi) * 0.1, static_cast<double>(si) * 0.5, 0.0});
        }
        many_seams.push_back({{"seam_id", "s_" + std::to_string(si)},
                              {"review_status", "accepted"},
                              {"geometry", {{"type", "polyline3d"}, {"frame_id", "wp_rot90"}, {"points", std::move(pts)}}}});
    }
    big_doc["seams"] = std::move(many_seams);
    {
        std::ofstream ofs(h.root / "jobs" / "studio_big_70x300.json", std::ios::binary);
        ofs << big_doc.dump();
    }
    const auto big_imp = SendReq(req, MakeReq("IMPORT_WELD_JOB", "imp_big", ts++, {{"job_id", "studio_big_70x300"}}));
    ASSERT_EQ(big_imp.value("type", ""), "WELD_JOB_IMPORTED") << big_imp.dump();

    const std::string raw_reply = SendReqRaw(req, MakeReq("GET_STAGED_WELD_JOB", "st_big", ts++));
    ASSERT_FALSE(raw_reply.empty());
    EXPECT_LE(raw_reply.size(), static_cast<std::size_t>(IpcDispatcher::kMaxMessageBytes));
    const auto big_st = nlohmann::json::parse(raw_reply, nullptr, false);
    ASSERT_EQ(big_st.value("type", ""), "STAGED_WELD_JOB");
    const auto& bp = big_st["payload"];
    EXPECT_TRUE(bp.value("has_staged_job", false));
    EXPECT_TRUE(bp.value("geometry_truncated", false));
    EXPECT_LE(bp["seams"].size(), 64u);
    ASSERT_FALSE(bp["seams"].empty());
    const auto& first_pts = bp["seams"][0]["points_wp_mm"];
    ASSERT_GE(first_pts.size(), 2u);
    EXPECT_NEAR(first_pts.front()[0].get<double>(), 0.0, 1e-6);
    EXPECT_NEAR(first_pts.back()[0].get<double>(), 29.9, 1e-6);
}

void WriteSynthetic5DofPlusE1Yaml(const std::filesystem::path& dst) {
    std::ifstream src(std::filesystem::path(ROBOTCONTROLLER_FIXTURE_DIR) / "ndof_gantry_ppprr_5dof.yaml", std::ios::binary);
    ASSERT_TRUE(src.is_open());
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
    std::string content;
    std::string line;
    bool inserted = false;
    while (std::getline(src, line)) {
        if (!line.empty() && line.back() == '\r') line.pop_back();
        if (!inserted && line == "safety:") {
            content += ext_block;
            inserted = true;
        }
        content += line;
        content.push_back('\n');
    }
    ASSERT_TRUE(inserted);
    std::ofstream out_f(dst, std::ios::binary | std::ios::trunc);
    ASSERT_TRUE(out_f.is_open());
    out_f << content;
    out_f.flush();
    ASSERT_TRUE(out_f.good());
}

nlohmann::json WaitForPubJointTelemetryArmDof(zmq::socket_t& sub, int expected_arm_dof, int max_tries = 180) {
    for (int i = 0; i < max_tries; ++i) {
        zmq::message_t msg;
        if (sub.recv(msg, zmq::recv_flags::none).has_value()) {
            const auto j = nlohmann::json::parse(msg.to_string(), nullptr, false);
            if (!j.is_discarded() && j.is_object() && j.value("type", "") == "JOINT_TELEMETRY" &&
                j.contains("payload") && j["payload"].is_object() &&
                j["payload"].value("arm_dof", -1) == expected_arm_dof) {
                return j;
            }
        }
    }
    return {};
}

// KABOT-IPC-CAPS-U1 characterization: prove 5-DOF+E1 (6 total joints) is strictly distinguishable from 6R (6 total joints)
// across catalog, active robot, external axes, joint positions, and PUB telemetry, plus document legacy 8-DOF ext-axis gate.
TEST(StudioUnifyIpcTest, KabotIpcCapsU1_Morphology6RVs5DofPlusE1CatalogActiveJointsAndPub) {
    constexpr double kU1DegToRad = 3.14159265358979323846 / 180.0;
    DaemonHarness h("u1_morph", "robot_package_e2_valid");
    ASSERT_NO_FATAL_FAILURE(WriteSynthetic5DofPlusE1Yaml(h.root / "pkgs" / "kabot_synth_5dof_e1.yaml"));

    zmq::context_t zctx(1);
    zmq::socket_t req(zctx, zmq::socket_type::req);
    req.set(zmq::sockopt::linger, 0);
    req.set(zmq::sockopt::rcvtimeo, 3000);
    req.set(zmq::sockopt::sndtimeo, 3000);
    req.connect(h.host->BoundRepEndpoint());

    int64_t ts = 7000;

    // 1. Catalog distinguishes 6R (arm_dof=6, ext=0, mask=0) vs 5-DOF+E1 (arm_dof=5, ext=1, mask=0x07) despite equal num_joints=6.
    const auto cat = SendReq(req, MakeReq("GET_ROBOT_CATALOG", "cat1", ts++));
    ASSERT_EQ(cat.value("type", ""), "ROBOT_CATALOG") << cat.dump();
    EXPECT_EQ(cat["payload"].value("active_model_id", ""), "robot_package_e2_valid");
    ASSERT_TRUE(cat["payload"]["models"].is_array());
    nlohmann::json m6r, m5e1, m9dof;
    for (const auto& m : cat["payload"]["models"]) {
        const std::string id = m.value("model_id", "");
        if (id == "robot_package_e2_valid") m6r = m;
        else if (id == "kabot_synth_5dof_e1") m5e1 = m;
        else if (id == "ndof_workcell_6r_track_pos_9dof") m9dof = m;
    }
    ASSERT_TRUE(m6r.is_object());
    ASSERT_TRUE(m5e1.is_object());
    ASSERT_TRUE(m9dof.is_object());

    EXPECT_EQ(m6r.value("num_joints", -1), 6);
    EXPECT_EQ(m6r.value("arm_dof", -1), 6);
    EXPECT_EQ(m6r.value("num_external_axes", -1), 0);
    EXPECT_EQ(m6r.value("joint_kind_mask11", 999u), 0u);

    EXPECT_EQ(m5e1.value("num_joints", -1), 6);
    EXPECT_EQ(m5e1.value("arm_dof", -1), 5);
    EXPECT_EQ(m5e1.value("num_external_axes", -1), 1);
    EXPECT_EQ(m5e1.value("joint_kind_mask11", 999u), 0x07u);  // bits 0..2 prismatic (gx/gy/gz), bits 3..4 revolute, bit 5 rotary E1

    EXPECT_EQ(m9dof.value("num_joints", -1), 9);
    EXPECT_EQ(m9dof.value("arm_dof", -1), 6);
    EXPECT_EQ(m9dof.value("num_external_axes", -1), 3);

    // 2. Verify 6R active robot, external axes, and joint positions baseline.
    const auto ar6_rep = SendReq(req, MakeReq("GET_ACTIVE_ROBOT", "ar6", ts++));
    ASSERT_EQ(ar6_rep.value("type", ""), "ACTIVE_ROBOT") << ar6_rep.dump();
    const auto& ar6 = ar6_rep["payload"];
    EXPECT_EQ(ar6.value("num_joints", -1), 6);
    EXPECT_EQ(ar6.value("arm_dof", -1), 6);
    EXPECT_EQ(ar6.value("num_external_axes", -1), 0);
    EXPECT_EQ(ar6.value("joint_kind_mask11", 999u), 0u);
    EXPECT_EQ(ar6["joint_names"].size(), 6u);
    const auto ext6_rep = SendReq(req, MakeReq("GET_EXTERNAL_AXES", "ext6", ts++));
    ASSERT_EQ(ext6_rep.value("type", ""), "EXTERNAL_AXES_STATE") << ext6_rep.dump();
    const auto& ext6 = ext6_rep["payload"];
    EXPECT_EQ(ext6.value("ext_axis_count", -1), 0);
    EXPECT_TRUE(ext6["axes"].is_array() && ext6["axes"].empty());
    const auto jp6_rep = SendReq(req, MakeReq("GET_JOINT_POSITIONS", "jp6", ts++));
    ASSERT_EQ(jp6_rep.value("type", ""), "JOINT_POSITIONS") << jp6_rep.dump();
    const auto& jp6 = jp6_rep["payload"];
    EXPECT_EQ(jp6.value("active_joints", -1), 6);
    EXPECT_EQ(jp6.value("arm_dof", -1), 6);
    EXPECT_EQ(jp6["joints_rad"].size(), 6u);
    EXPECT_EQ(jp6["external_axes_rad"].size(), 0u);

    // 3. Switch to synthetic 5-DOF+E1, home, and verify REP + PUB morphology & mixed SI units parity.
    const auto sel = SendReq(req, MakeReq("SELECT_ROBOT_MODEL", "sel5e1", ts++, {{"model_id", "kabot_synth_5dof_e1"}}));
    ASSERT_EQ(sel.value("type", ""), "SELECT_ROBOT_MODEL_ACK") << sel.dump();
    ASSERT_TRUE(SendReq(req, MakeReq("START_HOMING", "hm5e1", ts++))["payload"].value("ok", false));
    bool homed = false;
    for (int i = 0; i < 300 && !homed; ++i) {
        if (SendReq(req, MakeReq("GET_STATUS", "st5e1", ts++))["payload"].value("is_homed", false)) { homed = true; break; }
        std::this_thread::sleep_for(std::chrono::milliseconds(15));
    }
    ASSERT_TRUE(homed);

    const auto ar5_rep = SendReq(req, MakeReq("GET_ACTIVE_ROBOT", "ar5", ts++));
    ASSERT_EQ(ar5_rep.value("type", ""), "ACTIVE_ROBOT") << ar5_rep.dump();
    const auto& ar5 = ar5_rep["payload"];
    EXPECT_EQ(ar5.value("model_id", ""), "kabot_synth_5dof_e1");
    EXPECT_EQ(ar5.value("num_joints", -1), 6);
    EXPECT_EQ(ar5.value("arm_dof", -1), 5);
    EXPECT_EQ(ar5.value("num_external_axes", -1), 1);
    EXPECT_EQ(ar5.value("joint_kind_mask11", 999u), 0x07u);
    EXPECT_EQ(ar5["joint_names"], nlohmann::json::array({"gx_bridge", "gy_carriage", "gz_mast", "w_yaw", "w_pitch", "pos_rot"}));
    EXPECT_EQ(ar5["q_min11"].size(), 11u);
    EXPECT_EQ(ar5["q_max11"].size(), 11u);

    // GET_EXTERNAL_AXES uses base = arm_dof = 5 (NOT hardcoded 6).
    const auto ext5_rep = SendReq(req, MakeReq("GET_EXTERNAL_AXES", "ext5", ts++));
    ASSERT_EQ(ext5_rep.value("type", ""), "EXTERNAL_AXES_STATE") << ext5_rep.dump();
    const auto& ext5 = ext5_rep["payload"];
    EXPECT_TRUE(ext5.value("configured", false));
    EXPECT_EQ(ext5.value("ext_axis_count", -1), 1);
    ASSERT_EQ(ext5["axes"].size(), 1u);
    EXPECT_EQ(ext5["axes"][0].value("index", -1), 5);
    EXPECT_EQ(ext5["axes"][0].value("name", ""), "pos_rot");
    EXPECT_EQ(ext5["axes"][0].value("type", ""), "rotary");

    // Subscribe after homing settles so PUB emits clean settled 5-DOF+E1 JOINT_TELEMETRY matching REP 1:1.
    zmq::socket_t sub(zctx, zmq::socket_type::sub);
    sub.set(zmq::sockopt::linger, 0);
    sub.set(zmq::sockopt::rcvtimeo, 250);
    sub.set(zmq::sockopt::subscribe, "");
    sub.connect(h.host->BoundPubEndpoint());

    const auto pub5 = WaitForPubJointTelemetryArmDof(sub, 5);
    ASSERT_TRUE(pub5.is_object()) << "Did not receive 5-DOF+E1 JOINT_TELEMETRY PUB";
    const auto jp5_rep = SendReq(req, MakeReq("GET_JOINT_POSITIONS", "jp5", ts++));
    ASSERT_EQ(jp5_rep.value("type", ""), "JOINT_POSITIONS");
    EXPECT_TRUE(pub5["payload"].contains("controller_boot_id") && pub5["payload"].contains("topic_sequence"));
    EXPECT_EQ(jp5_rep["payload"], StripG07PubTelemetryStamps(pub5["payload"]));

    const auto& p5 = jp5_rep["payload"];
    EXPECT_EQ(p5.value("active_joints", -1), 6);
    EXPECT_EQ(p5.value("arm_dof", -1), 5);
    EXPECT_EQ(p5.value("joint_kind_mask11", 999u), 0x07u);
    ASSERT_EQ(p5["joints_rad"].size(), 5u);
    ASSERT_EQ(p5["external_axes_rad"].size(), 1u);
    ASSERT_EQ(p5["q_rad"].size(), 6u);
    ASSERT_EQ(p5["q11"].size(), 11u);
    ASSERT_EQ(p5["qd11"].size(), 11u);
    // Mixed SI units in joints_rad: [0..2] prismatic m (400/200/300 mm), [3..4] revolute rad (15/25 deg), E1=0 rad.
    EXPECT_NEAR(p5["joints_rad"][0].get<double>(), 0.400, 1e-4);
    EXPECT_NEAR(p5["joints_rad"][1].get<double>(), 0.200, 1e-4);
    EXPECT_NEAR(p5["joints_rad"][2].get<double>(), 0.300, 1e-4);
    EXPECT_NEAR(p5["joints_rad"][3].get<double>(), 15.0 * kU1DegToRad, 1e-4);
    EXPECT_NEAR(p5["joints_rad"][4].get<double>(), 25.0 * kU1DegToRad, 1e-4);
    EXPECT_NEAR(p5["external_axes_rad"][0].get<double>(), 0.0, 1e-6);
    for (std::size_t i = 0; i < 5u; ++i) EXPECT_NEAR(p5["q_rad"][i].get<double>(), p5["joints_rad"][i].get<double>(), 1e-12);
    EXPECT_NEAR(p5["q_rad"][5].get<double>(), p5["external_axes_rad"][0].get<double>(), 1e-12);
    for (std::size_t i = 6u; i < 11u; ++i) {
        EXPECT_DOUBLE_EQ(p5["q11"][i].get<double>(), 0.0);
        EXPECT_DOUBLE_EQ(p5["qd11"][i].get<double>(), 0.0);
    }

    // Current boundary characterization: legacy 6R+2 positioner command SET_POSITIONER_ANGLE (SI rad wire args)
    // rejects 5+1 because legacy positioner coordinator currently requires 8-DOF legacy DH.
    const auto pos_rej = SendReq(req, MakeReq("SET_POSITIONER_ANGLE", "pa5", ts++, {{"e1_rad", 10.0 * kU1DegToRad}, {"e2_rad", 0.0}}));
    EXPECT_EQ(pos_rej.value("type", ""), "ERROR");
    EXPECT_EQ(pos_rej["payload"].value("error_code", ""), "PREFLIGHT_FAILED");
    EXPECT_EQ(pos_rej["payload"].value("detail", ""), "external_axes_unavailable");
}

// KABOT-CONTROL-AUTH-U1 regression: verifies with two independent ZMQ REQ clients that (a) compat-idle role &
// operation mode gates remain active, and (b) STUDIO_READONLY is fail-closed denied for motion/job execution
// while retaining read-only queries and unconditional JOG_STOP.
TEST(StudioUnifyIpcTest, KabotIpcCapsU1_DualClientAuthorityGlobalRoleAndStudioAllowlistGap) {
    DaemonHarness h("u1_auth_gap", "robot_package_e2_valid");
    zmq::context_t zctx(1);
    zmq::socket_t req_hmi(zctx, zmq::socket_type::req);
    zmq::socket_t req_studio(zctx, zmq::socket_type::req);
    for (zmq::socket_t* sock : {&req_hmi, &req_studio}) {
        sock->set(zmq::sockopt::linger, 0);
        sock->set(zmq::sockopt::rcvtimeo, 3000);
        sock->set(zmq::sockopt::sndtimeo, 3000);
        sock->connect(h.host->BoundRepEndpoint());
    }

    int64_t ts = 9000;
    ASSERT_TRUE(SendReq(req_hmi, MakeReq("START_HOMING", "hm-auth", ts++))["payload"].value("ok", false));
    bool homed = false;
    for (int i = 0; i < 300 && !homed; ++i) {
        if (SendReq(req_hmi, MakeReq("GET_STATUS", "st-hm", ts++))["payload"].value("is_homed", false)) { homed = true; break; }
        std::this_thread::sleep_for(std::chrono::milliseconds(15));
    }
    ASSERT_TRUE(homed);

    // 1. Daemon-global user_role_ characterization: role change from client_hmi immediately elevates client_studio.
    EXPECT_EQ(SendReq(req_hmi, MakeReq("GET_STATUS", "r0-hmi", ts++))["payload"].value("user_role", ""), "OPERATOR");
    EXPECT_EQ(SendReq(req_studio, MakeReq("GET_STATUS", "r0-stu", ts++))["payload"].value("user_role", ""), "OPERATOR");
    ASSERT_EQ(SendReq(req_hmi, MakeReq("CREATE_CONTROLLER_BACKUP", "bk0", ts++, {{"backup_id", "bk_u1_auth"}})).value("type", ""), "CONTROLLER_BACKUP_CREATED");
    EXPECT_EQ(SendReq(req_studio, MakeReq("RESTORE_CONTROLLER_BACKUP", "rst0", ts++, {{"backup_id", "bk_u1_auth"}}))["payload"].value("error_code", ""), "MODE_FORBIDDEN");

    const auto sw_exp = SendReq(req_hmi, MakeReq("AUTH_SWITCH_USER_ROLE", "sw1", ts++, {{"role", "EXPERT"}, {"passcode", "kuka_expert"}}));
    ASSERT_EQ(sw_exp.value("type", ""), "USER_ROLE_SWITCHED");
    EXPECT_EQ(sw_exp["payload"].value("user_role", ""), "EXPERT");
    // Second independent client immediately observes AND inherits EXPERT privilege!
    EXPECT_EQ(SendReq(req_studio, MakeReq("GET_STATUS", "r1-stu", ts++))["payload"].value("user_role", ""), "EXPERT");
    EXPECT_EQ(SendReq(req_studio, MakeReq("RESTORE_CONTROLLER_BACKUP", "rst1", ts++, {{"backup_id", "bk_u1_auth"}})).value("type", ""), "CONTROLLER_BACKUP_RESTORED");

    ASSERT_EQ(SendReq(req_hmi, MakeReq("AUTH_SWITCH_USER_ROLE", "sw2", ts++, {{"role", "OPERATOR"}}))["payload"].value("user_role", ""), "OPERATOR");
    EXPECT_EQ(SendReq(req_studio, MakeReq("GET_STATUS", "r2-stu", ts++))["payload"].value("user_role", ""), "OPERATOR");
    EXPECT_EQ(SendReq(req_studio, MakeReq("RESTORE_CONTROLLER_BACKUP", "rst2", ts++, {{"backup_id", "bk_u1_auth"}}))["payload"].value("error_code", ""), "MODE_FORBIDDEN");

    // 2. Existing server-enforced operation mode gates remain active across all clients.
    ASSERT_EQ(SendReq(req_hmi, MakeReq("SET_OPERATION_MODE", "m-auto", ts++, {{"mode", "AUTO"}})).value("type", ""), "OPERATION_MODE_CHANGED");
    EXPECT_EQ(SendReq(req_studio, MakeReq("JOG_JOINT", "jg-auto", ts++, {{"joint_idx", 0}, {"delta_rad", 0.01}, {"speed_scale", 0.15}}))["payload"].value("error_code", ""), "MODE_FORBIDDEN");
    ASSERT_EQ(SendReq(req_hmi, MakeReq("SET_OPERATION_MODE", "m-t1", ts++, {{"mode", "MANUAL_T1"}})).value("type", ""), "OPERATION_MODE_CHANGED");

    // Seed a teach job and verify MANUAL_T1 blocks START_JOB without allow_t1_dry_run=true.
    ASSERT_EQ(SendReq(req_hmi, MakeReq("RECORD_WAYPOINT", "rw-a", ts++, {{"kind", "JOINT"}, {"speed_scale", 0.20}})).value("type", ""), "WAYPOINT_RECORDED");
    ASSERT_EQ(SendReq(req_hmi, MakeReq("JOG_JOINT", "jg-a", ts++, {{"joint_idx", 0}, {"delta_rad", 0.02}, {"speed_scale", 0.15}})).value("type", ""), "JOG_JOINT_ACK");
    bool jog_a_settled = false;
    for (int i = 0; i < 200 && !jog_a_settled; ++i) {
        if (SendReq(req_hmi, MakeReq("GET_STATUS", "st-jga", ts++))["payload"].value("runner_state", "") == "IDLE") { jog_a_settled = true; break; }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    ASSERT_TRUE(jog_a_settled);
    ASSERT_EQ(SendReq(req_hmi, MakeReq("RECORD_WAYPOINT", "rw-b", ts++, {{"kind", "JOINT"}, {"speed_scale", 0.20}})).value("type", ""), "WAYPOINT_RECORDED");
    ASSERT_EQ(SendReq(req_hmi, MakeReq("SAVE_TEACH_PATH", "sv-auth", ts++, {{"job_id", "u1_auth_job"}, {"clear_after_save", true}})).value("type", ""), "TEACH_PATH_SAVED");
    ASSERT_EQ(SendReq(req_hmi, MakeReq("LOAD_JOB", "ld-auth", ts++, {{"job_id", "u1_auth_job"}})).value("type", ""), "JOB_LOADED");
    const auto deny_omitted = SendReq(req_hmi, MakeReq("START_JOB", "stj-deny", ts++));
    EXPECT_EQ(deny_omitted.value("type", ""), "ERROR");
    EXPECT_EQ(deny_omitted["payload"].value("error_code", ""), "MODE_FORBIDDEN");
    EXPECT_EQ(SendReq(req_hmi, MakeReq("START_JOB", "stj-deny2", ts++, {{"allow_t1_dry_run", false}}))["payload"].value("error_code", ""), "MODE_FORBIDDEN");

    // 3. Post-KABOT-CONTROL-AUTH-U1 enforcement: STUDIO_READONLY is fail-closed denied for motion/job execution,
    // while unmodified compat HMI can still jog/execute and Studio retains read-only + unconditional JOG_STOP.
    const std::string studio_jog_raw = nlohmann::json{
        {"schema_version", kIpcSchemaV11},
        {"type", "JOG_JOINT"},
        {"correlation_id", "stu-jog-deny"},
        {"ts_ms", ts++},
        {"client_id", "studio_pc_01"},
        {"client_kind", "STUDIO_READONLY"},
        {"payload", {{"joint_idx", 0}, {"delta_rad", -0.01}, {"speed_scale", 0.15}, {"client_kind", "STUDIO_READONLY"}}}
    }.dump();
    const auto stu_jog_rep = SendReq(req_studio, studio_jog_raw);
    EXPECT_EQ(stu_jog_rep.value("type", ""), "ERROR");
    EXPECT_EQ(stu_jog_rep["payload"].value("error_code", ""), "CONTROL_AUTHORITY_DENIED");

    const std::string studio_start_raw = nlohmann::json{
        {"schema_version", kIpcSchemaV11},
        {"type", "START_JOB"},
        {"correlation_id", "stu-start-deny"},
        {"ts_ms", ts++},
        {"client_id", "studio_pc_01"},
        {"client_kind", "STUDIO_READONLY"},
        {"payload", {{"allow_t1_dry_run", true}, {"client_kind", "STUDIO_READONLY"}}}
    }.dump();
    const auto stu_start_rep = SendReq(req_studio, studio_start_raw);
    EXPECT_EQ(stu_start_rep.value("type", ""), "ERROR");
    EXPECT_EQ(stu_start_rep["payload"].value("error_code", ""), "CONTROL_AUTHORITY_DENIED");

    // Legacy compat HMI (no lease active) can still jog and run dry-run job; Studio retains read-only & JOG_STOP.
    ASSERT_EQ(SendReq(req_hmi, MakeReq("JOG_JOINT", "hmi-jog-ok", ts++, {{"joint_idx", 0}, {"delta_rad", -0.01}, {"speed_scale", 0.15}})).value("type", ""), "JOG_JOINT_ACK");
    bool jog_h_settled = false;
    for (int i = 0; i < 200 && !jog_h_settled; ++i) {
        if (SendReq(req_studio, MakeReq("GET_STATUS", "studio-poll-st", ts++))["payload"].value("runner_state", "") == "IDLE") { jog_h_settled = true; break; }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    ASSERT_TRUE(jog_h_settled);
    EXPECT_EQ(SendReq(req_hmi, MakeReq("START_JOB", "hmi-start-stale", ts++, {{"allow_t1_dry_run", true}}))["payload"].value("error_code", ""), "PREFLIGHT_STALE");
    ASSERT_EQ(SendReq(req_hmi, MakeReq("LOAD_JOB", "ld-auth2", ts++, {{"job_id", "u1_auth_job"}})).value("type", ""), "JOB_LOADED");
    const auto hmi_start_rep = SendReq(req_hmi, MakeReq("START_JOB", "hmi-start-ok", ts++, {{"allow_t1_dry_run", true}}));
    ASSERT_EQ(hmi_start_rep.value("type", ""), "JOB_STARTED") << hmi_start_rep.dump();
    bool done = false;
    for (int i = 0; i < 300 && !done; ++i) {
        if (SendReq(req_hmi, MakeReq("GET_STATUS", "st-done", ts++))["payload"].value("job_state", "") == "COMPLETED") { done = true; break; }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    EXPECT_TRUE(done);
}

}  // namespace

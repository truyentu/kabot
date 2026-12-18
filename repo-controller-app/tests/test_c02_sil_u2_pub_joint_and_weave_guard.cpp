#include "robotcontroller/adapters/WeldJobAdapter.hpp"
#include "robotcontroller/ipc/ControllerDaemonHost.hpp"
#include "robotcontroller/ipc/NabotWeldAndDiagIpcModule.hpp"
#include <gtest/gtest.h>
#include <robotcore/config/RobotPackageLoader.hpp>
#include <robotcore/kinematics/AnalyticalPieperIK.hpp>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <random>
#include <string>
#include <thread>
#include <vector>
#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif

namespace {
using namespace robotcontroller::adapters;
using namespace robotcontroller::dataplane;
using namespace robotcontroller::ipc;
using namespace robotcontroller::jobs;
using namespace robotcontroller::welding;

std::atomic<uint64_t> g_c02_u2_seq{1ULL};

std::filesystem::path MakeScratch(const char* tag) {
    return std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) /
           ("c02u2_" + std::string(tag) + "_" + std::to_string(DefaultMonotonicNowNs()) + "_" +
            std::to_string(g_c02_u2_seq.fetch_add(1ULL)));
}

std::string MakeReq(const std::string& type, const std::string& cid, int64_t ts_ms,
                    const nlohmann::json& payload = nlohmann::json::object(),
                    const char* schema = kIpcSchemaV11) {
    return nlohmann::json{{"schema_version", schema}, {"type", type}, {"correlation_id", cid},
                          {"ts_ms", ts_ms}, {"payload", payload}}
        .dump();
}

nlohmann::json SendReq(zmq::socket_t& req, const std::string& raw) {
    req.send(zmq::buffer(raw), zmq::send_flags::none);
    zmq::message_t rep;
    const auto res = req.recv(rep, zmq::recv_flags::none);
    EXPECT_TRUE(res.has_value());
    return res.has_value() ? nlohmann::json::parse(rep.to_string(), nullptr, false) : nlohmann::json{};
}

nlohmann::json BuildWeldJobJson(const std::string& job_id, const std::array<double, 3>& hm,
                                const std::array<double, 4>& hq, const std::string& rname) {
    const double c = 0.70710678118654752440, s = -0.70710678118654752440;
    const double qw = c * hq[0] - s * hq[3];
    const double qx = c * hq[1] - s * hq[2];
    const double qy = c * hq[2] + s * hq[1];
    const double qz = c * hq[3] + s * hq[0];
    return nlohmann::json{
        {"schema_version", "weld-job/0.1"},
        {"job_id", job_id},
        {"source_provenance",
         {{"project_id", "p_c02"},
          {"scan_asset_id", "s_c02"},
          {"scan_revision", 2},
          {"producer", "weldstudio"},
          {"producer_version", "0.8.0"},
          {"content_hash", "sha256:c02u2beef"}}},
        {"units", {{"length", "mm"}, {"angle", "rad"}, {"feed", "mm_s"}}},
        {"workpiece_frame",
         {{"frame_id", "wp_c02"},
          {"parent", "base"},
          {"transform_parent_to_frame",
           {0.0, -1.0, 0.0, hm[0], 1.0, 0.0, 0.0, hm[1], 0.0, 0.0, 1.0, hm[2], 0.0, 0.0, 0.0, 1.0}}}},
        {"seams",
         nlohmann::json::array({{{"seam_id", "sm1"},
                                 {"review_status", "accepted"},
                                 {"geometry",
                                  {{"type", "polyline3d"},
                                   {"frame_id", "wp_c02"},
                                   {"points", {{0.0, 0.0, 0.0}, {24.0, 0.0, 0.0}}}}}}})},
        {"torch_path",
         {{"status", "validated"},
          {"frame_id", "wp_c02"},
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
        {"validation", {{"geometry_checked", true}, {"ik_checked", true}, {"collision_checked", true}}}};
}

nlohmann::json CommissionAndSeedWeldDoc(zmq::socket_t& req, const std::filesystem::path& jobs_dir,
                                        const std::string& job_id, int64_t& ts) {
    EXPECT_TRUE(SendReq(req, MakeReq("SELECT_ROBOT_MODEL", "cm1", ts++, {{"model_id", "robot_package_e2_valid"}}))["payload"].value("ok", false));
    EXPECT_TRUE(SendReq(req, MakeReq("START_HOMING", "cm2", ts++))["payload"].value("ok", false));
    bool homed = false;
    for (int i = 0; i < 300 && !homed; ++i) {
        if (SendReq(req, MakeReq("GET_STATUS", "cmh", ts++))["payload"].value("is_homed", false)) { homed = true; break; }
        std::this_thread::sleep_for(std::chrono::milliseconds(15));
    }
    EXPECT_TRUE(homed);
    EXPECT_TRUE(SendReq(req, MakeReq("RECORD_WAYPOINT", "cmw", ts++, {{"kind", "CARTESIAN"}, {"speed_scale", 0.25}}))["payload"].value("ok", false));
    EXPECT_TRUE(SendReq(req, MakeReq("SAVE_TEACH_PATH", "cms", ts++, {{"job_id", "seed_" + job_id}, {"clear_after_save", true}}))["payload"].value("ok", false));
    WaypointJob seed{};
    EXPECT_EQ(JobManager::ReadJobFromFile(jobs_dir / ("seed_" + job_id + ".json"), seed), JobStatus::OK);
    return BuildWeldJobJson(job_id, seed.waypoints.front().pos_mm, seed.waypoints.front().quat_wxyz, seed.robot_name);
}

#ifdef _WIN32
struct SubprocessHandle {
    PROCESS_INFORMATION pi{};
    bool started = false;
    ~SubprocessHandle() {
        if (started) {
            if (WaitForSingleObject(pi.hProcess, 0) == WAIT_TIMEOUT) {
                TerminateProcess(pi.hProcess, 99);
                WaitForSingleObject(pi.hProcess, 5000);
            }
            CloseHandle(pi.hThread);
            CloseHandle(pi.hProcess);
        }
    }
};

bool SpawnDaemonWin32(const std::wstring& cmdline, SubprocessHandle& out) {
    STARTUPINFOW si{};
    si.cb = sizeof(si);
    std::vector<wchar_t> cmd(cmdline.begin(), cmdline.end());
    cmd.push_back(L'\0');
    return CreateProcessW(nullptr, cmd.data(), nullptr, nullptr, FALSE, CREATE_NO_WINDOW, nullptr, nullptr, &si, &out.pi) &&
           (out.started = true);
}
#endif

TEST(C02SilU2PubJointAndWeaveGuardTest, WeaveOwnershipUnitMatrixAndBackwardCompat) {
    const auto yaml_u8 = (std::filesystem::path(ROBOTCONTROLLER_FIXTURE_DIR) / "robot_package_e2_valid.yaml").u8string();
    robotcore::config::RobotPackage pkg{};
    ASSERT_TRUE(robotcore::config::LoadRobotPackage(std::string(yaml_u8.begin(), yaml_u8.end()), pkg).ok);

    EXPECT_STREQ(ToString(WeldJobImportStatus::CONFLICTING_WEAVE_OWNERSHIP), "CONFLICTING_WEAVE_OWNERSHIP");
    EXPECT_STREQ(ToString(WeaveOwnership::UNSPECIFIED), "unspecified");
    EXPECT_STREQ(ToString(WeaveOwnership::NONE), "none");
    EXPECT_STREQ(ToString(WeaveOwnership::UPSTREAM_PREEXPANDED), "upstream_preexpanded");
    EXPECT_STREQ(ToString(WeaveOwnership::CONTROLLER_PARAMETRIC), "controller_parametric");

    const nlohmann::json base_doc = BuildWeldJobJson("job_u2_mat", {450.0, 0.0, 420.0}, {1.0, 0.0, 0.0, 0.0}, pkg.kinematics.name);
    const WeaveConfig wv_none{};
    const WeaveConfig wv_tri{WeavePattern::TRIANGULAR, 1.0, 12.0, {1.0, 0.0, 0.0}, 0.5};

    // 1. Omitted fields remain 100% backward-compatible for NONE and active weave.
    {
        ConvertedWeldJob out_none{}, out_tri{};
        ASSERT_EQ(ImportCypWeldJobJson(base_doc.dump(), pkg.kinematics.name, "welding_torch", pkg.safety, wv_none, true, out_none),
                  WeldJobImportStatus::OK);
        EXPECT_EQ(out_none.provenance.weave_ownership, WeaveOwnership::UNSPECIFIED);
        EXPECT_FALSE(out_none.provenance.trajectory_contains_weave);
        EXPECT_EQ(out_none.waypoint_job.waypoints.size(), 4u);

        ASSERT_EQ(ImportCypWeldJobJson(base_doc.dump(), pkg.kinematics.name, "welding_torch", pkg.safety, wv_tri, true, out_tri),
                  WeldJobImportStatus::OK);
        EXPECT_EQ(out_tri.provenance.weave_ownership, WeaveOwnership::UNSPECIFIED);
        EXPECT_GT(out_tri.waypoint_job.waypoints.size(), 4u);
    }

    // 2. weave_ownership == "none": OK with NONE, fail-closed with active weave or trajectory_contains_weave=true.
    {
        auto doc = base_doc;
        doc["weave_ownership"] = "none";
        ConvertedWeldJob out{};
        ASSERT_EQ(ImportCypWeldJobJson(doc.dump(), pkg.kinematics.name, "welding_torch", pkg.safety, wv_none, true, out),
                  WeldJobImportStatus::OK);
        EXPECT_EQ(out.provenance.weave_ownership, WeaveOwnership::NONE);
        EXPECT_FALSE(out.provenance.trajectory_contains_weave);

        ConvertedWeldJob bad{};
        EXPECT_EQ(ImportCypWeldJobJson(doc.dump(), pkg.kinematics.name, "welding_torch", pkg.safety, wv_tri, true, bad),
                  WeldJobImportStatus::CONFLICTING_WEAVE_OWNERSHIP);
        EXPECT_TRUE(bad.waypoint_job.waypoints.empty());
        EXPECT_FALSE(bad.diagnostic.empty());

        doc["trajectory_contains_weave"] = true;
        EXPECT_EQ(ImportCypWeldJobJson(doc.dump(), pkg.kinematics.name, "welding_torch", pkg.safety, wv_none, true, bad),
                  WeldJobImportStatus::CONFLICTING_WEAVE_OWNERSHIP);
    }

    // 3. weave_ownership == "upstream_preexpanded": OK with NONE (omitted or true flag), fail-closed with active weave or false flag.
    {
        auto doc = base_doc;
        doc["weave_ownership"] = "upstream_preexpanded";
        ConvertedWeldJob out{};
        ASSERT_EQ(ImportCypWeldJobJson(doc.dump(), pkg.kinematics.name, "welding_torch", pkg.safety, wv_none, true, out),
                  WeldJobImportStatus::OK);
        EXPECT_EQ(out.provenance.weave_ownership, WeaveOwnership::UPSTREAM_PREEXPANDED);
        EXPECT_TRUE(out.provenance.trajectory_contains_weave);
        EXPECT_EQ(out.waypoint_job.waypoints.size(), 4u);

        ConvertedWeldJob bad{};
        EXPECT_EQ(ImportCypWeldJobJson(doc.dump(), pkg.kinematics.name, "welding_torch", pkg.safety, wv_tri, true, bad),
                  WeldJobImportStatus::CONFLICTING_WEAVE_OWNERSHIP);
        EXPECT_TRUE(bad.waypoint_job.waypoints.empty());

        doc["trajectory_contains_weave"] = false;
        EXPECT_EQ(ImportCypWeldJobJson(doc.dump(), pkg.kinematics.name, "welding_torch", pkg.safety, wv_none, true, bad),
                  WeldJobImportStatus::CONFLICTING_WEAVE_OWNERSHIP);

        // File importer path enforces the exact same anti-double-weave guard.
        const auto dir = MakeScratch("file_wv");
        std::filesystem::create_directories(dir);
        doc["trajectory_contains_weave"] = true;
        const auto jf = dir / "preexp.json";
        { std::ofstream f(jf, std::ios::binary); f << doc.dump(); }
        EXPECT_EQ(ImportCypWeldJobFile(jf, pkg.kinematics.name, "welding_torch", pkg.safety, wv_tri, true, bad),
                  WeldJobImportStatus::CONFLICTING_WEAVE_OWNERSHIP);
        EXPECT_EQ(ImportCypWeldJobFile(jf, pkg.kinematics.name, "welding_torch", pkg.safety, wv_none, true, out),
                  WeldJobImportStatus::OK);
    }

    // 4. weave_ownership == "controller_parametric": OK with NONE or active weave, fail-closed if trajectory_contains_weave=true.
    {
        auto doc = base_doc;
        doc["weave_ownership"] = "controller_parametric";
        ConvertedWeldJob out_n{}, out_w{}, bad{};
        ASSERT_EQ(ImportCypWeldJobJson(doc.dump(), pkg.kinematics.name, "welding_torch", pkg.safety, wv_none, true, out_n),
                  WeldJobImportStatus::OK);
        EXPECT_EQ(out_n.provenance.weave_ownership, WeaveOwnership::CONTROLLER_PARAMETRIC);
        EXPECT_FALSE(out_n.provenance.trajectory_contains_weave);

        ASSERT_EQ(ImportCypWeldJobJson(doc.dump(), pkg.kinematics.name, "welding_torch", pkg.safety, wv_tri, true, out_w),
                  WeldJobImportStatus::OK);
        EXPECT_GT(out_w.waypoint_job.waypoints.size(), 4u);

        doc["trajectory_contains_weave"] = true;
        EXPECT_EQ(ImportCypWeldJobJson(doc.dump(), pkg.kinematics.name, "welding_torch", pkg.safety, wv_none, true, bad),
                  WeldJobImportStatus::CONFLICTING_WEAVE_OWNERSHIP);
    }

    // 5. trajectory_contains_weave == true alone blocks active controller weave.
    {
        auto doc = base_doc;
        doc["trajectory_contains_weave"] = true;
        ConvertedWeldJob out{}, bad{};
        ASSERT_EQ(ImportCypWeldJobJson(doc.dump(), pkg.kinematics.name, "welding_torch", pkg.safety, wv_none, true, out),
                  WeldJobImportStatus::OK);
        EXPECT_EQ(out.provenance.weave_ownership, WeaveOwnership::UNSPECIFIED);
        EXPECT_TRUE(out.provenance.trajectory_contains_weave);
        EXPECT_EQ(ImportCypWeldJobJson(doc.dump(), pkg.kinematics.name, "welding_torch", pkg.safety, wv_tri, true, bad),
                  WeldJobImportStatus::CONFLICTING_WEAVE_OWNERSHIP);
    }

    // 6. Malformed or unknown types/values fail-closed with PARSE_ERROR.
    const std::vector<nlohmann::json> bad_owners = {"", "NONE", "unspecified", "both", "UPSTREAM_PREEXPANDED", 123, true, nullptr, nlohmann::json::object()};
    for (const auto& bv : bad_owners) {
        auto doc = base_doc;
        doc["weave_ownership"] = bv;
        ConvertedWeldJob bad{};
        EXPECT_EQ(ImportCypWeldJobJson(doc.dump(), pkg.kinematics.name, "welding_torch", pkg.safety, wv_none, true, bad),
                  WeldJobImportStatus::PARSE_ERROR) << bv.dump();
    }
    const std::vector<nlohmann::json> bad_flags = {"true", "false", 1, 0, nullptr, nlohmann::json::array()};
    for (const auto& bf : bad_flags) {
        auto doc = base_doc;
        doc["trajectory_contains_weave"] = bf;
        ConvertedWeldJob bad{};
        const auto bad_bf = ImportCypWeldJobJson(doc.dump(), pkg.kinematics.name, "welding_torch", pkg.safety, wv_none, true, bad);
        EXPECT_EQ(bad_bf, WeldJobImportStatus::PARSE_ERROR) << bf.dump();
    }

    // 7. Duplicate JSON keys (last-key-wins bypass attempt) fail-closed PARSE_ERROR & wipe stale out_job!
    {
        auto valid_doc = base_doc;
        valid_doc["weave_ownership"] = "controller_parametric";
        ConvertedWeldJob stale{};
        ASSERT_EQ(ImportCypWeldJobJson(valid_doc.dump(), pkg.kinematics.name, "welding_torch", pkg.safety, wv_tri, true, stale),
                  WeldJobImportStatus::OK);
        ASSERT_GT(stale.waypoint_job.waypoints.size(), 4u);
        ASSERT_FALSE(stale.segment_weld_active.empty());

        std::string raw_dup_owner = base_doc.dump();
        ASSERT_FALSE(raw_dup_owner.empty());
        raw_dup_owner.pop_back();
        raw_dup_owner += R"(,"weave_ownership":"upstream_preexpanded","weave_ownership":"controller_parametric"})";
        EXPECT_EQ(ImportCypWeldJobJson(raw_dup_owner, pkg.kinematics.name, "welding_torch", pkg.safety, wv_tri, true, stale),
                  WeldJobImportStatus::PARSE_ERROR);
        EXPECT_TRUE(stale.waypoint_job.waypoints.empty());
        EXPECT_TRUE(stale.segment_weld_active.empty());
        EXPECT_EQ(stale.provenance.weave_ownership, WeaveOwnership::UNSPECIFIED);
        EXPECT_FALSE(stale.diagnostic.empty());

        // Re-populate stale out_job, then fail with CONFLICTING_WEAVE_OWNERSHIP -> must wipe stale out_job cleanly.
        ASSERT_EQ(ImportCypWeldJobJson(valid_doc.dump(), pkg.kinematics.name, "welding_torch", pkg.safety, wv_tri, true, stale),
                  WeldJobImportStatus::OK);
        auto pre_doc = base_doc;
        pre_doc["weave_ownership"] = "upstream_preexpanded";
        EXPECT_EQ(ImportCypWeldJobJson(pre_doc.dump(), pkg.kinematics.name, "welding_torch", pkg.safety, wv_tri, true, stale),
                  WeldJobImportStatus::CONFLICTING_WEAVE_OWNERSHIP);
        EXPECT_TRUE(stale.waypoint_job.waypoints.empty());
        EXPECT_TRUE(stale.segment_weld_active.empty());
        EXPECT_EQ(stale.provenance.weave_ownership, WeaveOwnership::UNSPECIFIED);
        EXPECT_FALSE(stale.diagnostic.empty());

        // Duplicate trajectory_contains_weave & nested duplicate key inside validation -> PARSE_ERROR.
        std::string raw_dup_flag = base_doc.dump();
        raw_dup_flag.pop_back();
        raw_dup_flag += R"(,"trajectory_contains_weave":true,"trajectory_contains_weave":false})";
        EXPECT_EQ(ImportCypWeldJobJson(raw_dup_flag, pkg.kinematics.name, "welding_torch", pkg.safety, wv_tri, true, stale),
                  WeldJobImportStatus::PARSE_ERROR);

        std::string raw_dup_nested = base_doc.dump();
        const auto pos = raw_dup_nested.find(R"("ik_checked":true)");
        ASSERT_NE(pos, std::string::npos);
        raw_dup_nested.replace(pos, 17u, R"("ik_checked":true,"ik_checked":false)");
        EXPECT_EQ(ImportCypWeldJobJson(raw_dup_nested, pkg.kinematics.name, "welding_torch", pkg.safety, wv_none, true, stale),
                  WeldJobImportStatus::PARSE_ERROR);

        // UTF-8 BOM on disk via ImportCypWeldJobFile with weave_ownership.
        const auto bom_dir = MakeScratch("file_bom");
        std::filesystem::create_directories(bom_dir);
        const auto bom_file = bom_dir / "bom_preexp.json";
        {
            std::ofstream f(bom_file, std::ios::binary);
            const unsigned char bom[3] = {0xEFu, 0xBBu, 0xBFu};
            f.write(reinterpret_cast<const char*>(bom), 3);
            f << pre_doc.dump();
        }
        ConvertedWeldJob bom_out{};
        EXPECT_EQ(ImportCypWeldJobFile(bom_file, pkg.kinematics.name, "welding_torch", pkg.safety, wv_tri, true, bom_out),
                  WeldJobImportStatus::CONFLICTING_WEAVE_OWNERSHIP);
        EXPECT_EQ(ImportCypWeldJobFile(bom_file, pkg.kinematics.name, "welding_torch", pkg.safety, wv_none, true, bom_out),
                  WeldJobImportStatus::OK);
        EXPECT_EQ(bom_out.provenance.weave_ownership, WeaveOwnership::UPSTREAM_PREEXPANDED);
    }
}

TEST(C02SilU2PubJointAndWeaveGuardTest, WeaveOwnershipDaemonIpcPreflightAndWeaveConfigRollback) {
    const auto base = MakeScratch("ipc_wv"), jobs_dir = base / "jobs", data_dir = base / "data";
    std::filesystem::create_directories(jobs_dir);
    ControllerDaemonConfig cfg{};
    cfg.rep_endpoint = "tcp://127.0.0.1:0";
    cfg.pub_endpoint = "tcp://127.0.0.1:0";
    cfg.packages_dir = ROBOTCONTROLLER_FIXTURE_DIR;
    cfg.jobs_dir = jobs_dir;
    cfg.data_root = data_dir;
    cfg.session_id = "sess_c02_wv";
    cfg.cycle_sleep_us = 200;
    cfg.pub_heartbeat_cycles = 40;
    ControllerDaemonHost host(cfg);
    ASSERT_EQ(host.StartAsync(), DaemonStatus::OK);

    zmq::context_t ctx(1);
    zmq::socket_t req(ctx, zmq::socket_type::req);
    req.set(zmq::sockopt::linger, 0);
    req.set(zmq::sockopt::rcvtimeo, 3000);
    req.connect(host.BoundRepEndpoint());
    int64_t ts = 1;

    const nlohmann::json base_doc = CommissionAndSeedWeldDoc(req, jobs_dir, "c02_wv_01", ts);
    ASSERT_EQ(SendReq(req, MakeReq("SET_WELD_RECIPE", "rec", ts++,
                                   {{"recipe_id", "mig_c02"},
                                    {"wire_feed_mm_min", 6000.0},
                                    {"voltage_v", 20.5},
                                    {"current_a", 175.0},
                                    {"travel_speed_mm_s", 160.0},
                                    {"crater_wire_feed_mm_min", 3800.0},
                                    {"crater_voltage_v", 17.5},
                                    {"preflow_ms", 2.0},
                                    {"crater_fill_ms", 3.0},
                                    {"postflow_ms", 2.0}}))["type"],
              "WELD_RECIPE_ACK");

    // 1. Legacy omitted weave_ownership -> ack reports "unspecified" and false.
    {
        const auto r = SendReq(req, MakeReq("IMPORT_WELD_JOB", "imp-leg", ts++, {{"weld_job", base_doc}}));
        ASSERT_EQ(r["type"], "WELD_JOB_IMPORTED") << r.dump();
        EXPECT_EQ(r["payload"].value("weave_ownership", ""), "unspecified");
        EXPECT_FALSE(r["payload"].value("trajectory_contains_weave", true));
    }

    // 2. upstream_preexpanded via job_id file succeeds with NONE, then post-import WEAVE_CONFIG fails PREFLIGHT_FAILED and rolls back!
    {
        auto pre_doc = base_doc;
        pre_doc["job_id"] = "c02_preexp_file";
        pre_doc["weave_ownership"] = "upstream_preexpanded";
        pre_doc["trajectory_contains_weave"] = true;
        { std::ofstream f(jobs_dir / "c02_preexp_file.json", std::ios::binary); f << pre_doc.dump(2); }

        const auto r = SendReq(req, MakeReq("IMPORT_WELD_JOB", "imp-pre", ts++, {{"job_id", "c02_preexp_file"}}));
        ASSERT_EQ(r["type"], "WELD_JOB_IMPORTED") << r.dump();
        EXPECT_EQ(r["payload"].value("weave_ownership", ""), "upstream_preexpanded");
        EXPECT_TRUE(r["payload"].value("trajectory_contains_weave", false));
        const std::size_t segs_before = r["payload"].value("total_segments", 0u);

        const auto wv_err = SendReq(req, MakeReq("WEAVE_CONFIG", "wv-blk", ts++,
                                                 {{"pattern", "TRIANGULAR"}, {"amplitude_mm", 1.0}, {"wavelength_mm", 14.0}}));
        ASSERT_EQ(wv_err["type"], "ERROR") << wv_err.dump();
        EXPECT_EQ(wv_err["payload"].value("error_code", ""), "PREFLIGHT_FAILED");

        const auto ws = SendReq(req, MakeReq("GET_WELD_STATE", "ws-rb", ts++))["payload"];
        EXPECT_EQ(ws.value("weave_pattern", ""), "NONE");
        EXPECT_TRUE(ws.value("has_weld_job", false));
        EXPECT_EQ(SendReq(req, MakeReq("GET_STATUS", "st-rb", ts++))["payload"].value("total_segments", 0u), segs_before);

        // Dry-run T1 start still runs cleanly to COMPLETED after rejected WEAVE_CONFIG.
        ASSERT_EQ(SendReq(req, MakeReq("START_JOB", "run-pre", ts++, {{"allow_t1_dry_run", true}}))["type"], "JOB_STARTED");
        for (int i = 0; i < 1500; ++i) {
            const auto st_now = SendReq(req, MakeReq("GET_STATUS", "st-w", ts++))["payload"];
            if (st_now.value("job_state", "") == "COMPLETED" && st_now.value("runner_state", "") == "IDLE") break;
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        EXPECT_EQ(SendReq(req, MakeReq("GET_STATUS", "st-done", ts++))["payload"].value("job_state", ""), "COMPLETED");
    }

    // 3. Active weave ON first -> blocks upstream_preexpanded and none, allows controller_parametric with expansion.
    {
        ASSERT_EQ(SendReq(req, MakeReq("WEAVE_CONFIG", "wv-clr", ts++, {{"pattern", "NONE"}}))["type"], "WEAVE_ACK");
        // Clear current job first via invalid import or select; simpler: configure weave after loading parametric or directly when idle.
        auto param_doc = base_doc;
        param_doc["job_id"] = "c02_param_01";
        param_doc["weave_ownership"] = "controller_parametric";
        ASSERT_EQ(SendReq(req, MakeReq("IMPORT_WELD_JOB", "imp-p0", ts++, {{"weld_job", param_doc}}))["type"], "WELD_JOB_IMPORTED");
        ASSERT_EQ(SendReq(req, MakeReq("WEAVE_CONFIG", "wv-sin", ts++,
                                       {{"pattern", "SINUSOIDAL"}, {"amplitude_mm", 0.8}, {"wavelength_mm", 16.0}}))["type"],
                  "WEAVE_ACK");

        auto pre_doc = base_doc;
        pre_doc["weave_ownership"] = "upstream_preexpanded";
        const auto e1 = SendReq(req, MakeReq("IMPORT_WELD_JOB", "imp-pre-blk", ts++, {{"weld_job", pre_doc}}));
        ASSERT_EQ(e1["type"], "ERROR");
        EXPECT_EQ(e1["payload"].value("error_code", ""), "PREFLIGHT_FAILED");
        // G-06 / FI-01: failed candidate IMPORT_WELD_JOB preserves prior staged job c02_param_01
        EXPECT_TRUE(SendReq(req, MakeReq("GET_WELD_STATE", "ws-clr1", ts++))["payload"].value("has_weld_job", false));

        auto none_doc = base_doc;
        none_doc["weave_ownership"] = "none";
        const auto e2 = SendReq(req, MakeReq("IMPORT_WELD_JOB", "imp-none-blk", ts++, {{"weld_job", none_doc}}));
        ASSERT_EQ(e2["type"], "ERROR");
        EXPECT_EQ(e2["payload"].value("error_code", ""), "PREFLIGHT_FAILED");

        const auto ok_p = SendReq(req, MakeReq("IMPORT_WELD_JOB", "imp-p1", ts++, {{"weld_job", param_doc}}));
        ASSERT_EQ(ok_p["type"], "WELD_JOB_IMPORTED") << ok_p.dump();
        EXPECT_EQ(ok_p["payload"].value("weave_ownership", ""), "controller_parametric");
        EXPECT_GT(ok_p["payload"].value("total_segments", 0u), 3u);

        // Contradictory metadata -> PREFLIGHT_FAILED; unknown token -> INVALID_PAYLOAD.
        auto contra = param_doc;
        contra["trajectory_contains_weave"] = true;
        const auto ec = SendReq(req, MakeReq("IMPORT_WELD_JOB", "imp-contra", ts++, {{"weld_job", contra}}));
        ASSERT_EQ(ec["type"], "ERROR");
        EXPECT_EQ(ec["payload"].value("error_code", ""), "PREFLIGHT_FAILED");

        auto bogus = base_doc;
        bogus["weave_ownership"] = "BOGUS";
        const auto eb = SendReq(req, MakeReq("IMPORT_WELD_JOB", "imp-bogus", ts++, {{"weld_job", bogus}}));
        ASSERT_EQ(eb["type"], "ERROR");
        EXPECT_EQ(eb["payload"].value("error_code", ""), "INVALID_PAYLOAD");

        // 4. weld_job_json string form + immediate WELD_WEAVE_CATALOG_UPSERT(activate=true) preflight rejection & atomic rollback.
        ASSERT_EQ(SendReq(req, MakeReq("WEAVE_CONFIG", "wv-off2", ts++, {{"pattern", "NONE"}}))["type"], "WEAVE_ACK");
        auto pre_str_doc = base_doc;
        pre_str_doc["job_id"] = "c02_pre_str";
        pre_str_doc["weave_ownership"] = "upstream_preexpanded";
        const auto r_str = SendReq(req, MakeReq("IMPORT_WELD_JOB", "imp-str", ts++, {{"weld_job_json", pre_str_doc.dump()}}));
        ASSERT_EQ(r_str["type"], "WELD_JOB_IMPORTED") << r_str.dump();
        EXPECT_EQ(r_str["payload"].value("weave_ownership", ""), "upstream_preexpanded");
        EXPECT_TRUE(r_str["payload"].value("trajectory_contains_weave", false));

        // Duplicate key over weld_job_json -> fail-closed INVALID_PAYLOAD.
        std::string dup_str = pre_str_doc.dump();
        dup_str.pop_back();
        dup_str += R"(,"weave_ownership":"controller_parametric"})";
        const auto r_dup = SendReq(req, MakeReq("IMPORT_WELD_JOB", "imp-dup-str", ts++, {{"weld_job_json", dup_str}}));
        ASSERT_EQ(r_dup["type"], "ERROR");
        EXPECT_EQ(r_dup["payload"].value("error_code", ""), "INVALID_PAYLOAD");

        // Re-import clean upstream_preexpanded, verify WELD_WEAVE_CATALOG_UPSERT(activate=true) rejects PREFLIGHT_FAILED immediately
        // and rolls back both ActiveWeave and catalog slot/revision atomically without breaking the imported job!
        const auto r_str2 = SendReq(req, MakeReq("IMPORT_WELD_JOB", "imp-str2", ts++, {{"weld_job_json", pre_str_doc.dump()}}));
        ASSERT_EQ(r_str2["type"], "WELD_JOB_IMPORTED") << r_str2.dump();
        const std::size_t segs_pre = r_str2["payload"].value("total_segments", 0u);
        const auto list_before = SendReq(req, MakeReq("WELD_WEAVE_CATALOG_LIST", "wvl-0", ts++));
        ASSERT_EQ(list_before["type"], "WELD_WEAVE_CATALOG");
        EXPECT_EQ(list_before["payload"].value("revision", 999ULL), 0ULL);
        EXPECT_TRUE(list_before["payload"]["weaves"].empty());

        const auto cat_blk = SendReq(req, MakeReq("WELD_WEAVE_CATALOG_UPSERT", "wv-cat-blk", ts++,
                                                  {{"slot", 1}, {"weave_id", "wv_tri_blk"}, {"pattern", "TRIANGULAR"}, {"amplitude_mm", 1.0}, {"wavelength_mm", 14.0}, {"lateral_dir_base", {1.0, 0.0, 0.0}}, {"activate", true}}));
        ASSERT_EQ(cat_blk["type"], "ERROR") << cat_blk.dump();
        EXPECT_EQ(cat_blk["payload"].value("error_code", ""), "PREFLIGHT_FAILED");

        const auto ws_cat_rb = SendReq(req, MakeReq("GET_WELD_STATE", "ws-cat-rb", ts++))["payload"];
        EXPECT_EQ(ws_cat_rb.value("weave_pattern", ""), "NONE");
        EXPECT_TRUE(ws_cat_rb.value("has_weld_job", false));
        EXPECT_EQ(SendReq(req, MakeReq("GET_STATUS", "st-cat-rb", ts++))["payload"].value("total_segments", 0u), segs_pre);
        const auto list_after = SendReq(req, MakeReq("WELD_WEAVE_CATALOG_LIST", "wvl-1", ts++));
        ASSERT_EQ(list_after["type"], "WELD_WEAVE_CATALOG");
        EXPECT_EQ(list_after["payload"].value("revision", 999ULL), 0ULL);
        EXPECT_TRUE(list_after["payload"]["weaves"].empty());
        EXPECT_EQ(SendReq(req, MakeReq("WELD_WEAVE_CATALOG_GET", "wvg-1", ts++, {{"slot", 1}}))["type"], "ERROR");

        // Offline catalog save (activate=false) still succeeds while upstream_preexpanded job is loaded and does not mutate ActiveWeave.
        const auto cat_off = SendReq(req, MakeReq("WELD_WEAVE_CATALOG_UPSERT", "wv-cat-off", ts++,
                                                  {{"slot", 1}, {"weave_id", "wv_tri_off"}, {"pattern", "TRIANGULAR"}, {"amplitude_mm", 1.0}, {"wavelength_mm", 14.0}, {"activate", false}}));
        ASSERT_EQ(cat_off["type"], "WELD_WEAVE_UPSERTED") << cat_off.dump();
        EXPECT_EQ(SendReq(req, MakeReq("GET_WELD_STATE", "ws-cat-off", ts++))["payload"].value("weave_pattern", ""), "NONE");

        // Overwriting an already-populated slot (saved_revision=1, catalog revision=1) with activate=true on upstream_preexpanded
        // MUST also reject PREFLIGHT_FAILED and preserve the existing slot & revision both in RAM and on disk.
        const auto cat_ovw_blk = SendReq(req, MakeReq("WELD_WEAVE_CATALOG_UPSERT", "wv-cat-ovw-blk", ts++,
                                                      {{"slot", 1}, {"weave_id", "wv_sin_should_rb"}, {"pattern", "SINUSOIDAL"}, {"amplitude_mm", 1.2},
                                                       {"wavelength_mm", 16.0}, {"lateral_dir_base", {1.0, 0.0, 0.0}}, {"activate", true}}));
        ASSERT_EQ(cat_ovw_blk["type"], "ERROR") << cat_ovw_blk.dump();
        EXPECT_EQ(cat_ovw_blk["payload"].value("error_code", ""), "PREFLIGHT_FAILED");
        const auto get_s1 = SendReq(req, MakeReq("WELD_WEAVE_CATALOG_GET", "wvg-s1-rb", ts++, {{"slot", 1}}));
        ASSERT_EQ(get_s1["type"], "WELD_WEAVE_ENTRY");
        EXPECT_EQ(get_s1["payload"].value("weave_id", ""), "wv_tri_off");
        EXPECT_EQ(get_s1["payload"].value("pattern", ""), "TRIANGULAR");
        EXPECT_EQ(get_s1["payload"].value("saved_revision", 0ULL), 1ULL);
        EXPECT_EQ(SendReq(req, MakeReq("WELD_WEAVE_CATALOG_LIST", "wvl-s1-rb", ts++))["payload"].value("revision", 999ULL), 1ULL);
        {
            std::ifstream wdisk(jobs_dir / "tools" / "nabot" / "weaves_v1.json", std::ios::binary);
            ASSERT_TRUE(wdisk.is_open());
            const auto wj = nlohmann::json::parse(wdisk, nullptr, false);
            ASSERT_TRUE(wj.is_object());
            EXPECT_EQ(wj.value("revision", 999ULL), 1ULL);
            ASSERT_TRUE(wj.contains("slots") && wj["slots"].is_array() && wj["slots"].size() == 1u);
            EXPECT_EQ(wj["slots"][0].value("weave_id", ""), "wv_tri_off");
            EXPECT_EQ(wj["slots"][0].value("saved_revision", 0ULL), 1ULL);
        }

        // The untouched upstream_preexpanded job still executes cleanly to COMPLETED.
        ASSERT_EQ(SendReq(req, MakeReq("START_JOB", "sj-ok-pre", ts++, {{"allow_t1_dry_run", true}}))["type"], "JOB_STARTED");
        for (int i = 0; i < 1500; ++i) {
            const auto st_now = SendReq(req, MakeReq("GET_STATUS", "st-pw", ts++))["payload"];
            if (st_now.value("job_state", "") == "COMPLETED" && st_now.value("runner_state", "") == "IDLE") break;
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        EXPECT_EQ(SendReq(req, MakeReq("GET_STATUS", "st-pdone", ts++))["payload"].value("job_state", ""), "COMPLETED");

        // Valid activate=true on controller_parametric job succeeds, expands segments, updates WELD_STATE, and persists slot 2.
        ASSERT_EQ(SendReq(req, MakeReq("IMPORT_WELD_JOB", "imp-p2", ts++, {{"weld_job", param_doc}}))["type"], "WELD_JOB_IMPORTED");
        const auto cat_ok = SendReq(req, MakeReq("WELD_WEAVE_CATALOG_UPSERT", "wv-cat-ok", ts++,
                                                 {{"slot", 2}, {"weave_id", "wv_tri_ok"}, {"pattern", "TRIANGULAR"}, {"amplitude_mm", 1.0}, {"wavelength_mm", 14.0}, {"lateral_dir_base", {1.0, 0.0, 0.0}}, {"activate", true}}));
        ASSERT_EQ(cat_ok["type"], "WELD_WEAVE_UPSERTED") << cat_ok.dump();
        const auto ws_cat_ok = SendReq(req, MakeReq("GET_WELD_STATE", "ws-cat-ok", ts++))["payload"];
        EXPECT_EQ(ws_cat_ok.value("weave_pattern", ""), "TRIANGULAR");
        EXPECT_NEAR(ws_cat_ok.value("weave_amplitude_mm", 0.0), 1.0, 1e-9);
        EXPECT_GT(SendReq(req, MakeReq("GET_STATUS", "st-cat-ok", ts++))["payload"].value("total_segments", 0u), 3u);
    }

    req.close();
    ASSERT_EQ(host.Stop(), DaemonStatus::OK);
}

TEST(C02SilU2PubJointAndWeaveGuardTest, ZmqIpcServerPublishJointTelemetryUnitAndConfigBounds) {
    // 1. Default D1 config value & upper-bound config validation.
    {
        ControllerDaemonConfig def_cfg{};
        EXPECT_EQ(def_cfg.pub_joint_telemetry_cycles, 25u);

        const auto base = MakeScratch("cfg_bad"), jobs_dir = base / "jobs";
        std::filesystem::create_directories(jobs_dir);
        ControllerDaemonConfig bad_cfg{};
        bad_cfg.rep_endpoint = "tcp://127.0.0.1:0";
        bad_cfg.pub_endpoint = "tcp://127.0.0.1:0";
        bad_cfg.packages_dir = ROBOTCONTROLLER_FIXTURE_DIR;
        bad_cfg.jobs_dir = jobs_dir;
        bad_cfg.pub_joint_telemetry_cycles = 1000001u;
        ControllerDaemonHost bad_host(bad_cfg);
        EXPECT_EQ(bad_host.StartAsync(), DaemonStatus::INVALID_CONFIG);
    }

    // 2. Direct ZmqIpcServer::PublishJointTelemetrySnapshot unit parity & fail-closed checks.
    const auto base = MakeScratch("zmq_jpub"), jobs_dir = base / "jobs";
    std::filesystem::create_directories(jobs_dir);
    robotcontroller::adapters::MailboxFeedbackPort fb;
    ASSERT_TRUE(fb.StartWorker());
    MotionSimRunner runner(fb);
    JobManager jobs(runner);
    IpcDispatcher disp(runner, jobs, {ROBOTCONTROLLER_FIXTURE_DIR, jobs_dir, {}});
    zmq::context_t ctx(1);
    ZmqIpcServer srv(disp, &ctx);

    // Not running -> false.
    EXPECT_FALSE(srv.PublishJointTelemetrySnapshot("not-started"));

    ASSERT_TRUE(srv.Start("tcp://127.0.0.1:0", "tcp://127.0.0.1:0"));
    zmq::socket_t req(ctx, zmq::socket_type::req), sub(ctx, zmq::socket_type::sub);
    req.set(zmq::sockopt::linger, 0);
    req.set(zmq::sockopt::rcvtimeo, 2000);
    sub.set(zmq::sockopt::linger, 0);
    sub.set(zmq::sockopt::subscribe, "");
    req.connect(srv.BoundRepEndpoint());
    sub.connect(srv.BoundPubEndpoint());

    // Synchronize SUB with PUB via status heartbeat.
    bool synced = false;
    for (int i = 0; i < 60 && !synced; ++i) {
        (void)srv.PublishStatusSnapshot("sync-" + std::to_string(i));
        zmq::pollitem_t item{sub.handle(), 0, ZMQ_POLLIN, 0};
        zmq::poll(&item, 1, std::chrono::milliseconds(10));
        if (item.revents & ZMQ_POLLIN) {
            zmq::message_t m;
            while (sub.recv(m, zmq::recv_flags::dontwait).has_value()) {}
            synced = true;
        }
    }
    ASSERT_TRUE(synced);

    // Unconfigured robot -> fail-closed returns false and emits zero JOINT_TELEMETRY.
    EXPECT_FALSE(srv.PublishJointTelemetrySnapshot("unconf-1"));
    std::this_thread::sleep_for(std::chrono::milliseconds(15));
    {
        zmq::message_t m;
        while (sub.recv(m, zmq::recv_flags::dontwait).has_value()) {
            const auto j = nlohmann::json::parse(m.to_string(), nullptr, false);
            EXPECT_NE(j.value("type", ""), "JOINT_TELEMETRY");
        }
    }

    int64_t ts = 1;
    auto send_srv = [&](const std::string& raw) {
        req.send(zmq::buffer(raw), zmq::send_flags::none);
        EXPECT_TRUE(srv.PollOnce(200));
        zmq::message_t rep;
        EXPECT_TRUE(req.recv(rep, zmq::recv_flags::none).has_value());
        return nlohmann::json::parse(rep.to_string(), nullptr, false);
    };

    // MAJOR-1 regression (boot-time E-stop): SELECT_ROBOT_MODEL fails FAULT_LATCHED leaving runner.IsConfigured()==true,
    // GET_JOINT_POSITIONS returns NOT_READY, and PublishJointTelemetrySnapshot MUST fail-closed (false, 0 frames).
    fb.SetHardwareEstop(true);
    const auto estop_sel = send_srv(MakeReq("SELECT_ROBOT_MODEL", "sel-est", ts++, {{"model_id", "robot_package_e2_valid"}}));
    ASSERT_EQ(estop_sel["type"], "ERROR");
    ASSERT_TRUE(runner.IsConfigured());
    const auto estop_jp = send_srv(MakeReq("GET_JOINT_POSITIONS", "jp-est", ts++));
    ASSERT_EQ(estop_jp["type"], "ERROR");
    EXPECT_EQ(estop_jp["payload"].value("error_code", ""), "NOT_READY");
    {
        zmq::message_t m;
        while (sub.recv(m, zmq::recv_flags::dontwait).has_value()) {}
    }
    EXPECT_FALSE(srv.PublishJointTelemetrySnapshot("estop-fail-1"));
    std::this_thread::sleep_for(std::chrono::milliseconds(15));
    {
        zmq::message_t m;
        while (sub.recv(m, zmq::recv_flags::dontwait).has_value()) {
            const auto j = nlohmann::json::parse(m.to_string(), nullptr, false);
            EXPECT_NE(j.value("type", ""), "JOINT_TELEMETRY");
        }
    }
    fb.SetHardwareEstop(false);
    ASSERT_TRUE(send_srv(MakeReq("ACKNOWLEDGE_SAFETY_FAULT", "ack-est", ts++, {{"operator_confirmed", true}}))["payload"].value("ok", false));

    // Select robot model via REQ -> PublishJointTelemetrySnapshot succeeds and matches GET_JOINT_POSITIONS 1:1.
    ASSERT_TRUE(send_srv(MakeReq("SELECT_ROBOT_MODEL", "sel1", ts++, {{"model_id", "robot_package_e2_valid"}}))["payload"].value("ok", false));
    const auto jp_rep = send_srv(MakeReq("GET_JOINT_POSITIONS", "jp1", ts++));
    ASSERT_EQ(jp_rep["type"], "JOINT_POSITIONS");

    // Drain any transition frames before measuring exact JOINT_TELEMETRY frame.
    {
        zmq::message_t m;
        while (sub.recv(m, zmq::recv_flags::dontwait).has_value()) {}
    }

    ASSERT_TRUE(srv.PublishJointTelemetrySnapshot("pub-joint-unit-1"));
    nlohmann::json pub_env{};
    for (int i = 0; i < 40 && !pub_env.is_object(); ++i) {
        zmq::pollitem_t item{sub.handle(), 0, ZMQ_POLLIN, 0};
        zmq::poll(&item, 1, std::chrono::milliseconds(10));
        if (item.revents & ZMQ_POLLIN) {
            zmq::message_t m;
            while (sub.recv(m, zmq::recv_flags::dontwait).has_value()) {
                auto parsed = nlohmann::json::parse(m.to_string(), nullptr, false);
                if (parsed.is_object() && parsed.value("type", "") == "JOINT_TELEMETRY") {
                    pub_env = std::move(parsed);
                }
            }
        }
    }
    ASSERT_TRUE(pub_env.is_object());
    EXPECT_EQ(pub_env.value("schema_version", ""), kIpcSchemaV11);
    EXPECT_EQ(pub_env.value("type", ""), "JOINT_TELEMETRY");
    EXPECT_EQ(pub_env.value("correlation_id", ""), "pub-joint-unit-1");
    EXPECT_GT(pub_env.value("ts_ms", int64_t{0}), 0);
    EXPECT_TRUE(pub_env["payload"].contains("controller_boot_id") && pub_env["payload"].contains("topic_sequence") &&
                pub_env["payload"].contains("sample_timestamp_ns") && pub_env["payload"].contains("cell_context_sha256"));
    nlohmann::json pub_kin = pub_env["payload"];
    for (const char* k : {"controller_boot_id", "telemetry_epoch", "epoch", "topic_sequence", "seq",
                          "sample_timestamp_ns", "robot_config_revision", "cell_revision", "cell_context_sha256"}) {
        pub_kin.erase(k);
    }
    EXPECT_EQ(pub_kin, jp_rep["payload"]);

    // Empty / invalid-char / >128B correlation_ids all fall back cleanly to wire-valid "pub-joint".
    for (const std::string& bad_cid : {std::string(""), std::string("bad cid"), std::string("bad\ncid"), std::string(129u, 'a')}) {
        ASSERT_TRUE(srv.PublishJointTelemetrySnapshot(bad_cid));
        std::string got_cid;
        for (int i = 0; i < 40 && got_cid.empty(); ++i) {
            zmq::pollitem_t item{sub.handle(), 0, ZMQ_POLLIN, 0};
            zmq::poll(&item, 1, std::chrono::milliseconds(10));
            if (item.revents & ZMQ_POLLIN) {
                zmq::message_t m;
                while (sub.recv(m, zmq::recv_flags::dontwait).has_value()) {
                    auto parsed = nlohmann::json::parse(m.to_string(), nullptr, false);
                    if (parsed.is_object() && parsed.value("type", "") == "JOINT_TELEMETRY") {
                        got_cid = parsed.value("correlation_id", "");
                    }
                }
            }
        }
        EXPECT_EQ(got_cid, "pub-joint");
    }

    // Normal runtime E-stop after valid SELECT_ROBOT_MODEL_ACK keeps reporting stopped pose (parity with GET_JOINT_POSITIONS),
    // whereas a subsequent failed SELECT_ROBOT_MODEL clears active model and fails closed.
    fb.SetHardwareEstop(true);
    (void)srv.StepControllerCycle();
    ASSERT_EQ(send_srv(MakeReq("GET_JOINT_POSITIONS", "jp-rt-est", ts++))["type"], "JOINT_POSITIONS");
    EXPECT_TRUE(srv.PublishJointTelemetrySnapshot("rt-estop-still-active"));
    ASSERT_EQ(send_srv(MakeReq("SELECT_ROBOT_MODEL", "sel-est2", ts++, {{"model_id", "robot_package_e2_valid"}}))["type"], "ERROR");
    ASSERT_EQ(send_srv(MakeReq("GET_JOINT_POSITIONS", "jp-est2", ts++))["payload"].value("error_code", ""), "NOT_READY");
    EXPECT_FALSE(srv.PublishJointTelemetrySnapshot("post-failed-reselect"));
    fb.SetHardwareEstop(false);

    sub.close();
    req.close();
    srv.Stop();
    fb.StopWorker();

    // 3. Direct runner.LoadRobotPackageFromFile without syncing JobManager tool -> Start() & Publish fail-closed.
    {
        robotcontroller::adapters::MailboxFeedbackPort fb2;
        ASSERT_TRUE(fb2.StartWorker());
        MotionSimRunner r2(fb2);
        JobManager j2(r2);
        const auto yaml_u8 = (std::filesystem::path(ROBOTCONTROLLER_FIXTURE_DIR) / "robot_package_e2_valid.yaml").u8string();
        ASSERT_EQ(r2.LoadRobotPackageFromFile(std::string(yaml_u8.begin(), yaml_u8.end())), MotionStatus::OK);
        IpcDispatcher d2(r2, j2, {ROBOTCONTROLLER_FIXTURE_DIR, jobs_dir, {}});
        ZmqIpcServer s2(d2, &ctx);
        ASSERT_TRUE(s2.Start("tcp://127.0.0.1:0", "tcp://127.0.0.1:0"));
        EXPECT_FALSE(s2.PublishJointTelemetrySnapshot("unsynced-tool"));
        s2.Stop();
        fb2.StopWorker();
    }
}

TEST(C02SilU2PubJointAndWeaveGuardTest, LiveSubprocessDualClientSubJointTelemetryParityAndCliFlags) {
#ifdef _WIN32
    const auto base = MakeScratch("subproc_live");
    const auto jobs_dir = base / "jobs";
    const auto data_dir = base / "data";
    std::filesystem::create_directories(jobs_dir);

    // 1. Invalid CLI --pub-joint-cycles exits with code 2.
    for (const wchar_t* bad_arg : {L"1000001", L"-1", L"abc"}) {
        const std::wstring bad_cmd = L"\"" + std::filesystem::path(ROBOTCONTROLLER_DAEMON_EXE).wstring() + L"\"" +
                                     L" --packages-dir \"" + std::filesystem::path(ROBOTCONTROLLER_FIXTURE_DIR).wstring() + L"\"" +
                                     L" --jobs-dir \"" + jobs_dir.wstring() + L"\" --pub-joint-cycles " + bad_arg;
        SubprocessHandle bad_proc{};
        ASSERT_TRUE(SpawnDaemonWin32(bad_cmd, bad_proc));
        ASSERT_EQ(WaitForSingleObject(bad_proc.pi.hProcess, 5000), WAIT_OBJECT_0);
        DWORD exit_code = 0;
        ASSERT_TRUE(GetExitCodeProcess(bad_proc.pi.hProcess, &exit_code));
        EXPECT_EQ(exit_code, 2u);
    }

    // 2. --pub-joint-cycles 0 disables JOINT_TELEMETRY while STATUS heartbeats continue.
    {
        const auto ready_off = base / "ready_off.json";
        const auto stop_off = base / "stop_off.flag";
        const std::wstring cmd_off = L"\"" + std::filesystem::path(ROBOTCONTROLLER_DAEMON_EXE).wstring() + L"\"" +
                                     L" --rep tcp://127.0.0.1:0 --pub tcp://127.0.0.1:0 --packages-dir \"" +
                                     std::filesystem::path(ROBOTCONTROLLER_FIXTURE_DIR).wstring() + L"\" --jobs-dir \"" +
                                     jobs_dir.wstring() + L"\" --ready-file \"" + ready_off.wstring() + L"\" --stop-file \"" +
                                     stop_off.wstring() + L"\" --cycle-sleep-us 250 --pub-heartbeat-cycles 20 --pub-joint-cycles 0";
        SubprocessHandle proc_off{};
        ASSERT_TRUE(SpawnDaemonWin32(cmd_off, proc_off));
        nlohmann::json rdoc;
        for (int i = 0; i < 400; ++i) {
            if (std::filesystem::exists(ready_off)) {
                std::ifstream in(ready_off, std::ios::binary);
                auto j = nlohmann::json::parse(in, nullptr, false);
                if (j.is_object() && j.contains("rep_endpoint")) { rdoc = std::move(j); break; }
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        ASSERT_TRUE(rdoc.is_object());
        zmq::context_t ctx(1);
        zmq::socket_t req(ctx, zmq::socket_type::req), sub(ctx, zmq::socket_type::sub);
        req.set(zmq::sockopt::linger, 0);
        req.set(zmq::sockopt::rcvtimeo, 3000);
        sub.set(zmq::sockopt::linger, 0);
        sub.set(zmq::sockopt::subscribe, "");
        req.connect(rdoc["rep_endpoint"].get<std::string>());
        sub.connect(rdoc["pub_endpoint"].get<std::string>());
        std::this_thread::sleep_for(std::chrono::milliseconds(40));
        int64_t ts = 1;
        ASSERT_TRUE(SendReq(req, MakeReq("SELECT_ROBOT_MODEL", "off-sel", ts++, {{"model_id", "robot_package_e2_valid"}}))["payload"].value("ok", false));
        int status_cnt = 0, joint_cnt = 0;
        const auto sync_dl = std::chrono::steady_clock::now() + std::chrono::milliseconds(1500);
        while (status_cnt < 2 && std::chrono::steady_clock::now() < sync_dl) {
            zmq::message_t m;
            while (sub.recv(m, zmq::recv_flags::dontwait).has_value()) {
                const auto j = nlohmann::json::parse(m.to_string(), nullptr, false);
                if (j.is_object()) {
                    const std::string t = j.value("type", "");
                    if (t == "STATUS") ++status_cnt;
                    else if (t == "JOINT_TELEMETRY") ++joint_cnt;
                }
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        const auto hold_dl = std::chrono::steady_clock::now() + std::chrono::milliseconds(80);
        while (std::chrono::steady_clock::now() < hold_dl) {
            zmq::message_t m;
            while (sub.recv(m, zmq::recv_flags::dontwait).has_value()) {
                const auto j = nlohmann::json::parse(m.to_string(), nullptr, false);
                if (j.is_object()) {
                    const std::string t = j.value("type", "");
                    if (t == "STATUS") ++status_cnt;
                    else if (t == "JOINT_TELEMETRY") ++joint_cnt;
                }
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        EXPECT_GE(status_cnt, 2);
        EXPECT_EQ(joint_cnt, 0);
        sub.close();
        req.close();
        { std::ofstream(stop_off, std::ios::binary) << "stop"; }
        ASSERT_EQ(WaitForSingleObject(proc_off.pi.hProcess, 5000), WAIT_OBJECT_0);
        DWORD ec = 99;
        ASSERT_TRUE(GetExitCodeProcess(proc_off.pi.hProcess, &ec));
        EXPECT_EQ(ec, 0u);
    }

    // 3. Default D1 (25 cycles, NO --pub-joint-cycles passed): 2 independent SUB clients receive live ipc/1.1 JOINT_TELEMETRY with exact parity.
    {
        const auto ready_live = base / "ready_live.json";
        const auto stop_live = base / "stop_live.flag";
        const std::wstring cmd_live = L"\"" + std::filesystem::path(ROBOTCONTROLLER_DAEMON_EXE).wstring() + L"\"" +
                                      L" --rep tcp://127.0.0.1:0 --pub tcp://127.0.0.1:0 --packages-dir \"" +
                                      std::filesystem::path(ROBOTCONTROLLER_FIXTURE_DIR).wstring() + L"\" --jobs-dir \"" +
                                      jobs_dir.wstring() + L"\" --data-root \"" + data_dir.wstring() +
                                      L"\" --session-id sess_c02_live --ready-file \"" + ready_live.wstring() +
                                      L"\" --stop-file \"" + stop_live.wstring() + L"\" --cycle-sleep-us 200 --pub-heartbeat-cycles 40";
        SubprocessHandle proc_live{};
        ASSERT_TRUE(SpawnDaemonWin32(cmd_live, proc_live));
        nlohmann::json rdoc;
        for (int i = 0; i < 400; ++i) {
            if (std::filesystem::exists(ready_live)) {
                std::ifstream in(ready_live, std::ios::binary);
                auto j = nlohmann::json::parse(in, nullptr, false);
                if (j.is_object() && j.contains("rep_endpoint")) { rdoc = std::move(j); break; }
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        ASSERT_TRUE(rdoc.is_object());

        zmq::context_t ctx(1);
        zmq::socket_t req(ctx, zmq::socket_type::req);
        zmq::socket_t sub_ws(ctx, zmq::socket_type::sub), sub_studio(ctx, zmq::socket_type::sub);
        req.set(zmq::sockopt::linger, 0);
        req.set(zmq::sockopt::rcvtimeo, 3000);
        sub_ws.set(zmq::sockopt::linger, 0);
        sub_ws.set(zmq::sockopt::subscribe, "");
        sub_studio.set(zmq::sockopt::linger, 0);
        sub_studio.set(zmq::sockopt::subscribe, "");
        req.connect(rdoc["rep_endpoint"].get<std::string>());
        sub_ws.connect(rdoc["pub_endpoint"].get<std::string>());
        sub_studio.connect(rdoc["pub_endpoint"].get<std::string>());

        // Wait up to 1500 ms until both SUB clients observe >= 2 STATUS heartbeats while unconfigured, then drain 80 ms -> 0 JOINT_TELEMETRY!
        int pre_st_a = 0, pre_st_b = 0, pre_jt_a = 0, pre_jt_b = 0;
        auto drain_unconf = [&]() {
            zmq::message_t m;
            while (sub_ws.recv(m, zmq::recv_flags::dontwait).has_value()) {
                const auto j = nlohmann::json::parse(m.to_string(), nullptr, false);
                if (j.is_object()) {
                    if (j.value("type", "") == "STATUS") ++pre_st_a;
                    else if (j.value("type", "") == "JOINT_TELEMETRY") ++pre_jt_a;
                }
            }
            while (sub_studio.recv(m, zmq::recv_flags::dontwait).has_value()) {
                const auto j = nlohmann::json::parse(m.to_string(), nullptr, false);
                if (j.is_object()) {
                    if (j.value("type", "") == "STATUS") ++pre_st_b;
                    else if (j.value("type", "") == "JOINT_TELEMETRY") ++pre_jt_b;
                }
            }
        };
        const auto pre_sync_dl = std::chrono::steady_clock::now() + std::chrono::milliseconds(1500);
        while ((pre_st_a < 2 || pre_st_b < 2) && std::chrono::steady_clock::now() < pre_sync_dl) {
            drain_unconf();
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        const auto pre_hold_dl = std::chrono::steady_clock::now() + std::chrono::milliseconds(80);
        while (std::chrono::steady_clock::now() < pre_hold_dl) {
            drain_unconf();
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        EXPECT_GE(pre_st_a, 2);
        EXPECT_GE(pre_st_b, 2);
        EXPECT_EQ(pre_jt_a, 0);
        EXPECT_EQ(pre_jt_b, 0);

        int64_t ts = 1;
        auto job_doc = CommissionAndSeedWeldDoc(req, jobs_dir, "c02_live_01", ts);
        job_doc["weave_ownership"] = "upstream_preexpanded";
        job_doc["trajectory_contains_weave"] = true;

        ASSERT_EQ(SendReq(req, MakeReq("SET_WELD_RECIPE", "lrec", ts++,
                                       {{"recipe_id", "mig_live"},
                                        {"wire_feed_mm_min", 6000.0},
                                        {"voltage_v", 20.5},
                                        {"current_a", 175.0},
                                        {"travel_speed_mm_s", 160.0},
                                        {"crater_wire_feed_mm_min", 3800.0},
                                        {"crater_voltage_v", 17.5},
                                        {"preflow_ms", 2.0},
                                        {"crater_fill_ms", 3.0},
                                        {"postflow_ms", 2.0}}))["type"],
                  "WELD_RECIPE_ACK");
        const auto imp_r = SendReq(req, MakeReq("IMPORT_WELD_JOB", "limp", ts++, {{"weld_job", job_doc}}));
        ASSERT_EQ(imp_r["type"], "WELD_JOB_IMPORTED") << imp_r.dump();
        EXPECT_EQ(imp_r["payload"].value("weave_ownership", ""), "upstream_preexpanded");

        // Anti-double-weave check on live subprocess daemon.
        const auto wv_blk = SendReq(req, MakeReq("WEAVE_CONFIG", "lwv", ts++,
                                                 {{"pattern", "TRIANGULAR"}, {"amplitude_mm", 1.0}, {"wavelength_mm", 14.0}}));
        ASSERT_EQ(wv_blk["type"], "ERROR");
        EXPECT_EQ(wv_blk["payload"].value("error_code", ""), "PREFLIGHT_FAILED");

        // Capture initial pose before running dry-run weld job.
        const auto jp_start = SendReq(req, MakeReq("GET_JOINT_POSITIONS", "ljp0", ts++))["payload"];
        ASSERT_EQ(SendReq(req, MakeReq("START_JOB", "lrun", ts++, {{"allow_t1_dry_run", true}}))["type"], "JOB_STARTED");

        struct SubTracker {
            int count = 0;
            int64_t last_ts = 0;
            bool monotonic_ok = true;
            double max_motion_rad = 0.0;
            nlohmann::json last_payload{};
            void Drain(zmq::socket_t& s, const nlohmann::json& q_ref) {
                zmq::message_t m;
                while (s.recv(m, zmq::recv_flags::dontwait).has_value()) {
                    const auto j = nlohmann::json::parse(m.to_string(), nullptr, false);
                    if (!j.is_object() || j.value("type", "") != "JOINT_TELEMETRY") continue;
                    EXPECT_EQ(j.value("schema_version", ""), kIpcSchemaV11);
                    const int64_t t = j.value("ts_ms", int64_t{0});
                    if (count > 0 && t < last_ts) monotonic_ok = false;
                    last_ts = t;
                    ++count;
                    const auto& p = j["payload"];
                    EXPECT_TRUE(p.value("ok", false));
                    if (p.contains("q11") && p["q11"].is_array() && p["q11"].size() == 11u) {
                        for (std::size_t k = 0; k < 6u; ++k) {
                            const double v = p["q11"][k].get<double>();
                            EXPECT_TRUE(std::isfinite(v));
                            max_motion_rad = std::max(max_motion_rad, std::fabs(v - q_ref["q11"][k].get<double>()));
                        }
                    }
                    last_payload = p;
                }
            }
        } tr_ws{}, tr_studio{};

        for (int i = 0; i < 1500; ++i) {
            tr_ws.Drain(sub_ws, jp_start);
            tr_studio.Drain(sub_studio, jp_start);
            const auto st_now = SendReq(req, MakeReq("GET_STATUS", "lst", ts++))["payload"];
            if (st_now.value("job_state", "") == "COMPLETED" && st_now.value("runner_state", "") == "IDLE") break;
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        const auto st_fin = SendReq(req, MakeReq("GET_STATUS", "lfin", ts++))["payload"];
        ASSERT_EQ(st_fin.value("job_state", ""), "COMPLETED");
        ASSERT_EQ(st_fin.value("runner_state", ""), "IDLE");

        // Flush until both SUB clients observe at least one fresh JOINT_TELEMETRY frame after standstill.
        const int ws_at_done = tr_ws.count;
        const int st_at_done = tr_studio.count;
        for (int i = 0; i < 100 && (tr_ws.count <= ws_at_done || tr_studio.count <= st_at_done); ++i) {
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
            tr_ws.Drain(sub_ws, jp_start);
            tr_studio.Drain(sub_studio, jp_start);
        }
        const auto jp_end = SendReq(req, MakeReq("GET_JOINT_POSITIONS", "ljpf", ts++))["payload"];

        EXPECT_GE(tr_ws.count, 5);
        EXPECT_GE(tr_studio.count, 5);
        EXPECT_TRUE(tr_ws.monotonic_ok);
        EXPECT_TRUE(tr_studio.monotonic_ok);
        EXPECT_GT(tr_ws.max_motion_rad, 1e-4);
        EXPECT_GT(tr_studio.max_motion_rad, 1e-4);
        ASSERT_TRUE(tr_ws.last_payload.is_object());
        ASSERT_TRUE(tr_studio.last_payload.is_object());

        auto expect_parity = [&](const nlohmann::json& pub_p) {
            EXPECT_TRUE(pub_p.value("ok", false));
            EXPECT_EQ(pub_p.value("active_joints", 0), jp_end.value("active_joints", -1));
            EXPECT_EQ(pub_p.value("arm_dof", 0), jp_end.value("arm_dof", -1));
            EXPECT_EQ(pub_p.value("joint_kind_mask11", 999u), jp_end.value("joint_kind_mask11", 998u));
            EXPECT_EQ(pub_p.value("tcp_id", ""), jp_end.value("tcp_id", ""));
            EXPECT_EQ(pub_p.value("frame_id", ""), jp_end.value("frame_id", ""));
            for (std::size_t k = 0; k < 6u; ++k) {
                EXPECT_NEAR(pub_p["q_rad"][k].get<double>(), jp_end["q_rad"][k].get<double>(), 1e-9);
                EXPECT_NEAR(pub_p["qd_rad_s"][k].get<double>(), jp_end["qd_rad_s"][k].get<double>(), 1e-9);
            }
            for (std::size_t k = 0; k < 11u; ++k) {
                EXPECT_NEAR(pub_p["q11"][k].get<double>(), jp_end["q11"][k].get<double>(), 1e-9);
                EXPECT_NEAR(pub_p["qd11"][k].get<double>(), jp_end["qd11"][k].get<double>(), 1e-9);
                EXPECT_NEAR(pub_p["q_min11"][k].get<double>(), jp_end["q_min11"][k].get<double>(), 1e-9);
                EXPECT_NEAR(pub_p["q_max11"][k].get<double>(), jp_end["q_max11"][k].get<double>(), 1e-9);
            }
            for (std::size_t k = 0; k < 3u; ++k) {
                EXPECT_NEAR(pub_p["tcp_xyz_mm"][k].get<double>(), jp_end["tcp_xyz_mm"][k].get<double>(), 1e-9);
                EXPECT_NEAR(pub_p["tcp_rpy_rad"][k].get<double>(), jp_end["tcp_rpy_rad"][k].get<double>(), 1e-9);
            }
        };
        expect_parity(tr_ws.last_payload);
        expect_parity(tr_studio.last_payload);

        sub_studio.close();
        sub_ws.close();
        req.close();
        { std::ofstream(stop_live, std::ios::binary) << "stop"; }
        ASSERT_EQ(WaitForSingleObject(proc_live.pi.hProcess, 5000), WAIT_OBJECT_0);
        DWORD ec = 99;
        ASSERT_TRUE(GetExitCodeProcess(proc_live.pi.hProcess, &ec));
        EXPECT_EQ(ec, 0u);
    }
#else
    GTEST_SKIP() << "Win32 subprocess test";
#endif
}

TEST(C02SilU2PubJointAndWeaveGuardTest, AdversarialFuzzWeaveOwnership300Inputs) {
    const auto yaml_u8 = (std::filesystem::path(ROBOTCONTROLLER_FIXTURE_DIR) / "robot_package_e2_valid.yaml").u8string();
    robotcore::config::RobotPackage pkg{};
    ASSERT_TRUE(robotcore::config::LoadRobotPackage(std::string(yaml_u8.begin(), yaml_u8.end()), pkg).ok);
    const nlohmann::json base_doc = BuildWeldJobJson("job_u2_fz", {450.0, 0.0, 420.0}, {1.0, 0.0, 0.0, 0.0}, pkg.kinematics.name);
    const WeaveConfig wv_none{};
    const WeaveConfig wv_active{WeavePattern::SINUSOIDAL, 0.8, 16.0, {1.0, 0.0, 0.0}, 0.5};

    std::mt19937 rng(0xC0200002u);
    for (int i = 0; i < 300; ++i) {
        auto doc = base_doc;
        const uint32_t owner_sel = rng() % 7u;
        const uint32_t flag_sel = rng() % 5u;
        const bool active_weave = (rng() % 2u) == 1u;

        bool malformed = false;
        if (owner_sel == 1u) doc["weave_ownership"] = "none";
        else if (owner_sel == 2u) doc["weave_ownership"] = "upstream_preexpanded";
        else if (owner_sel == 3u) doc["weave_ownership"] = "controller_parametric";
        else if (owner_sel == 4u) { doc["weave_ownership"] = "bogus_" + std::to_string(i); malformed = true; }
        else if (owner_sel == 5u) { doc["weave_ownership"] = 42; malformed = true; }
        else if (owner_sel == 6u) { doc["weave_ownership"] = nullptr; malformed = true; }

        if (flag_sel == 1u) doc["trajectory_contains_weave"] = false;
        else if (flag_sel == 2u) doc["trajectory_contains_weave"] = true;
        else if (flag_sel == 3u) { doc["trajectory_contains_weave"] = "yes"; malformed = true; }
        else if (flag_sel == 4u) { doc["trajectory_contains_weave"] = 1; malformed = true; }

        ConvertedWeldJob out{};
        const auto st = ImportCypWeldJobJson(doc.dump(), pkg.kinematics.name, "welding_torch", pkg.safety,
                                             active_weave ? wv_active : wv_none, true, out);

        if (malformed) {
            EXPECT_EQ(st, WeldJobImportStatus::PARSE_ERROR) << doc.dump();
            continue;
        }
        const bool has_t = (flag_sel == 2u);
        const bool has_f = (flag_sel == 1u);
        const bool contra = (owner_sel == 1u && has_t) || (owner_sel == 2u && has_f) || (owner_sel == 3u && has_t);
        const bool double_weave = active_weave && (owner_sel == 1u || owner_sel == 2u || has_t);
        if (contra || double_weave) {
            EXPECT_EQ(st, WeldJobImportStatus::CONFLICTING_WEAVE_OWNERSHIP) << doc.dump();
            EXPECT_TRUE(out.waypoint_job.waypoints.empty());
        } else {
            EXPECT_EQ(st, WeldJobImportStatus::OK) << doc.dump();
        }
    }
}

namespace {
std::atomic<uint64_t> g_debt01_clock_ns{1000000000ULL};
uint64_t TestControllableClockNs() noexcept { return g_debt01_clock_ns.load(std::memory_order_acquire); }

class CorruptAbiFeedbackPort final : public IMotionFeedbackPort {
public:
    void ConfigureFromSafety11(const robotcore::safety::SafetyConfig& sc, const std::array<double, 11>& q) noexcept override {
        inner_.ConfigureFromSafety11(sc, q);
    }
    void SyncInitialJoints(const std::array<double, 6>& h, uint64_t now_ns) noexcept override { inner_.SyncInitialJoints(h, now_ns); }
    void SyncInitialJoints11(const std::array<double, 11>& h, uint64_t now_ns) noexcept override {
        inner_.SyncInitialJoints11(h, now_ns);
        if (corrupt_next_post_sync_) {
            corrupt_read_ = true;
            corrupt_next_post_sync_ = false;
        }
    }
    RtFeedbackV1 ReadFeedback(uint64_t now_ns) noexcept override {
        RtFeedbackV1 fb = inner_.ReadFeedback(now_ns);
        if (corrupt_read_) {
            fb.header.magic = 0u;
            corrupt_read_ = false;
        }
        return fb;
    }
    void ApplyPreparedCommand(const robotcore::rt::PreparedCycle& prep, uint64_t now_ns) noexcept override {
        inner_.ApplyPreparedCommand(prep, now_ns);
    }
    bool TryResetHardwareFaultWhenSafe() noexcept override { return inner_.TryResetHardwareFaultWhenSafe(); }
    IoStateSnapshot ReadIoSnapshot() const noexcept override { return inner_.ReadIoSnapshot(); }
    void ArmCorruptNextPostSync() noexcept { corrupt_next_post_sync_ = true; }
private:
    SimulatedFeedbackPort inner_{};
    bool corrupt_next_post_sync_ = false, corrupt_read_ = false;
};
}  // namespace

TEST(C02SilU2PubJointAndWeaveGuardTest, Debt01ZmqIpcServerHasActiveModelEdgeCases) {
    const auto base = MakeScratch("debt01_has_active");
    const auto jobs_dir = base / "jobs", tools_dir = base / "tools";
    std::filesystem::create_directories(jobs_dir);
    std::filesystem::create_directories(tools_dir);
    zmq::context_t ctx(1);

    // 1. Unicode-escape "SELECT_ROBOT_\u004DODEL" during E-stop MUST fail-closed PublishJointTelemetrySnapshot.
    {
        robotcontroller::adapters::MailboxFeedbackPort fb;
        ASSERT_TRUE(fb.StartWorker());
        MotionSimRunner runner(fb);
        JobManager jobs(runner);
        IpcDispatcher disp(runner, jobs, {ROBOTCONTROLLER_FIXTURE_DIR, jobs_dir, tools_dir});
        ZmqIpcServer srv(disp, &ctx);
        ASSERT_TRUE(srv.Start("tcp://127.0.0.1:0", "tcp://127.0.0.1:0"));
        zmq::socket_t req(ctx, zmq::socket_type::req);
        req.set(zmq::sockopt::linger, 0);
        req.set(zmq::sockopt::rcvtimeo, 2000);
        req.connect(srv.BoundRepEndpoint());
        int64_t ts = 1;
        auto send_raw = [&](const std::string& raw) {
            req.send(zmq::buffer(raw), zmq::send_flags::none);
            EXPECT_TRUE(srv.PollOnce(200));
            zmq::message_t rep;
            EXPECT_TRUE(req.recv(rep, zmq::recv_flags::none).has_value());
            return nlohmann::json::parse(rep.to_string(), nullptr, false);
        };
        ASSERT_EQ(send_raw(MakeReq("SELECT_ROBOT_MODEL", "u-sel1", ts++, {{"model_id", "robot_package_e2_valid"}}))["type"],
                  "SELECT_ROBOT_MODEL_ACK");
        EXPECT_TRUE(disp.HasActiveModel());
        EXPECT_TRUE(srv.PublishJointTelemetrySnapshot("u-ok"));

        fb.SetHardwareEstop(true);
        (void)srv.StepControllerCycle();
        EXPECT_TRUE(disp.HasActiveModel());
        EXPECT_TRUE(srv.PublishJointTelemetrySnapshot("u-rt-estop"));

        const std::string raw_unicode_sel =
            R"({"schema_version":"ipc/1.1","type":"SELECT_ROBOT_\u004DODEL","correlation_id":"u-esc","ts_ms":)" +
            std::to_string(ts++) + R"(,"payload":{"model_id":"robot_package_e2_valid"}})";
        const auto esc_rep = send_raw(raw_unicode_sel);
        ASSERT_EQ(esc_rep["type"], "ERROR");
        EXPECT_EQ(esc_rep["payload"].value("error_code", ""), "FAULT_LATCHED");
        EXPECT_FALSE(disp.HasActiveModel());
        EXPECT_EQ(send_raw(MakeReq("GET_JOINT_POSITIONS", "u-jp", ts++))["payload"].value("error_code", ""), "NOT_READY");
        EXPECT_FALSE(srv.PublishJointTelemetrySnapshot("u-after-esc"));

        fb.SetHardwareEstop(false);
        req.close();
        srv.Stop();
        fb.StopWorker();
    }

    // 2. Mock IMotionFeedbackPort corrupt ABI header returning INVALID_CONFIG on re-select MUST fail-closed PublishJointTelemetrySnapshot.
    {
        CorruptAbiFeedbackPort fb;
        MotionSimRunner runner(fb);
        JobManager jobs(runner);
        IpcDispatcher disp(runner, jobs, {ROBOTCONTROLLER_FIXTURE_DIR, jobs_dir, tools_dir});
        ZmqIpcServer srv(disp, &ctx);
        ASSERT_TRUE(srv.Start("tcp://127.0.0.1:0", "tcp://127.0.0.1:0"));
        zmq::socket_t req(ctx, zmq::socket_type::req);
        req.set(zmq::sockopt::linger, 0);
        req.set(zmq::sockopt::rcvtimeo, 2000);
        req.connect(srv.BoundRepEndpoint());
        int64_t ts = 1;
        auto send_raw = [&](const std::string& raw) {
            req.send(zmq::buffer(raw), zmq::send_flags::none);
            EXPECT_TRUE(srv.PollOnce(200));
            zmq::message_t rep;
            EXPECT_TRUE(req.recv(rep, zmq::recv_flags::none).has_value());
            return nlohmann::json::parse(rep.to_string(), nullptr, false);
        };
        ASSERT_EQ(send_raw(MakeReq("SELECT_ROBOT_MODEL", "abi-1", ts++, {{"model_id", "robot_package_e2_valid"}}))["type"],
                  "SELECT_ROBOT_MODEL_ACK");
        EXPECT_TRUE(disp.HasActiveModel());
        EXPECT_TRUE(srv.PublishJointTelemetrySnapshot("abi-ok"));

        fb.ArmCorruptNextPostSync();
        const auto bad_re = send_raw(MakeReq("SELECT_ROBOT_MODEL", "abi-2", ts++, {{"model_id", "robot_package_e2_valid"}}));
        ASSERT_EQ(bad_re["type"], "ERROR");
        EXPECT_EQ(bad_re["payload"].value("detail", ""), "INVALID_CONFIG");
        EXPECT_EQ(runner.State(), RunnerState::FAULT_LATCHED);
        EXPECT_FALSE(disp.HasActiveModel());
        EXPECT_EQ(send_raw(MakeReq("GET_JOINT_POSITIONS", "abi-jp", ts++))["payload"].value("error_code", ""), "NOT_READY");
        EXPECT_FALSE(srv.PublishJointTelemetrySnapshot("abi-after-corrupt"));
        req.close();
        srv.Stop();
    }

    // 3. Direct C++ LoadRobotPackageFromFile bypassing IpcDispatcher on a zero-TCP {0,0,0} robot MUST fail-closed (parity with GET_JOINT_POSITIONS).
    {
        const auto zero_pkg_dir = base / "pkgs_zero_tcp";
        std::filesystem::create_directories(zero_pkg_dir);
        std::string yaml_txt;
        {
            std::ifstream in(std::filesystem::path(ROBOTCONTROLLER_FIXTURE_DIR) / "robot_package_e2_valid.yaml", std::ios::binary);
            yaml_txt.assign((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
        }
        const auto tcp_pos = yaml_txt.find("tcp_xyz_mm: [0, 0, 100]");
        ASSERT_NE(tcp_pos, std::string::npos);
        yaml_txt.replace(tcp_pos, 23u, "tcp_xyz_mm: [0, 0, 0]");
        const auto zero_yaml = zero_pkg_dir / "robot_zero_tcp.yaml";
        { std::ofstream out(zero_yaml, std::ios::binary); out << yaml_txt; }

        SimulatedFeedbackPort fb;
        MotionSimRunner runner(fb);
        JobManager jobs(runner);
        const auto z_u8 = zero_yaml.u8string();
        ASSERT_EQ(runner.LoadRobotPackageFromFile(std::string(z_u8.begin(), z_u8.end())), MotionStatus::OK);
        IpcDispatcher disp(runner, jobs, {zero_pkg_dir, jobs_dir, tools_dir});
        ZmqIpcServer srv(disp, &ctx);
        ASSERT_TRUE(srv.Start("tcp://127.0.0.1:0", "tcp://127.0.0.1:0"));
        const auto jp_err = nlohmann::json::parse(disp.HandleRawRequest(MakeReq("GET_JOINT_POSITIONS", "z-jp", 1)), nullptr, false);
        EXPECT_FALSE(disp.HasActiveModel());
        EXPECT_EQ(jp_err["payload"].value("error_code", ""), "NOT_READY");
        EXPECT_FALSE(srv.PublishJointTelemetrySnapshot("z-bypass"));
        srv.Stop();
    }

    // 4. D1=A: Post-dispatch LOG_ERROR on SELECT_ROBOT_MODEL (both AuditUiEvent and weld OnPostCommandAccepted) MUST clear active model.
    {
        const auto data_dir = base / "data_log_err";
        g_debt01_clock_ns.store(2000000000ULL, std::memory_order_release);
        SessionEventLogger logger(data_dir, TestControllableClockNs);
        ASSERT_EQ(logger.OpenSession({"sess_d1_ui", "unconfigured", "welding_torch", "op", "", 0, false}), LogStatus::OK);
        SimulatedFeedbackPort fb;
        SimulatedWeldProcessPort wp;
        MotionSimRunner runner(fb, &logger);
        JobManager jobs(runner);
        const IpcWorkspaceConfig wsc{ROBOTCONTROLLER_FIXTURE_DIR, jobs_dir, tools_dir};
        WeldWorkflowCoordinator weld(runner, jobs, wp, wsc, &logger);
        IpcDispatcher disp(runner, jobs, wsc, &logger);
        disp.SetWeldCoordinator(&weld);
        ZmqIpcServer srv(disp, &ctx);
        ASSERT_TRUE(srv.Start("tcp://127.0.0.1:0", "tcp://127.0.0.1:0"));

        // 4a. AuditUiEvent non-monotonic LOG_ERROR on SELECT_ROBOT_MODEL -> clears active_model_id_.
        g_debt01_clock_ns.store(1000000000ULL, std::memory_order_release);
        const auto rep_ui = nlohmann::json::parse(
            disp.HandleRawRequest(MakeReq("SELECT_ROBOT_MODEL", "d1-ui", 1, {{"model_id", "robot_package_e2_valid"}})), nullptr, false);
        ASSERT_EQ(rep_ui["type"], "ERROR");
        EXPECT_EQ(rep_ui["payload"].value("error_code", ""), "LOG_ERROR");
        EXPECT_EQ(rep_ui["payload"].value("detail", ""), "ui_event_log_failed");
        EXPECT_FALSE(disp.HasActiveModel());
        EXPECT_FALSE(srv.PublishJointTelemetrySnapshot("d1-after-ui-log-err"));

        // Restore clock -> GET_JOINT_POSITIONS must also report NOT_READY (parity with PublishJointTelemetrySnapshot).
        g_debt01_clock_ns.store(3000000000ULL, std::memory_order_release);
        const auto jp_after_ui = nlohmann::json::parse(disp.HandleRawRequest(MakeReq("GET_JOINT_POSITIONS", "d1-jp1", 2)), nullptr, false);
        EXPECT_EQ(jp_after_ui["payload"].value("error_code", ""), "NOT_READY");

        // 4a-extra (MINOR-2): Pre-load rejected SELECT_ROBOT_MODEL (ok=false) followed by AuditUiEvent LOG_ERROR MUST NOT clear an already active model.
        ASSERT_EQ(nlohmann::json::parse(disp.HandleRawRequest(MakeReq("SELECT_ROBOT_MODEL", "d1-ok", 3, {{"model_id", "robot_package_e2_valid"}})), nullptr, false)["type"],
                  "SELECT_ROBOT_MODEL_ACK");
        ASSERT_TRUE(disp.HasActiveModel());
        g_debt01_clock_ns.store(1000000000ULL, std::memory_order_release);
        const auto rep_pre_reject = nlohmann::json::parse(
            disp.HandleRawRequest(MakeReq("SELECT_ROBOT_MODEL", "d1-bad-id", 4, {{"model_id", "../bad"}})), nullptr, false);
        ASSERT_EQ(rep_pre_reject["type"], "ERROR");
        EXPECT_EQ(rep_pre_reject["payload"].value("error_code", ""), "LOG_ERROR");
        EXPECT_TRUE(disp.HasActiveModel());
        EXPECT_TRUE(srv.PublishJointTelemetrySnapshot("d1-preserved-after-preload-reject"));

        srv.Stop();
        (void)logger.CloseSession();
    }

    // 4b. D1=A exact coverage of IpcDispatcher.cpp:203 (weld_->OnPostCommandAccepted("SELECT_ROBOT_MODEL") returning false -> "weld_post_cmd_log_failed").
    {
        const auto data_dir2 = base / "data_wpost_err";
        SessionEventLogger logger2(data_dir2);
        ASSERT_EQ(logger2.OpenSession({"sess_d1_wpost", "unconfigured", "welding_torch", "op", "", 0, false}), LogStatus::OK);
        // Block lazy-open of weld_process.jsonl with a directory of the same name so AppendD3Now fails inside OnPostCommandAccepted.
        std::filesystem::create_directories(logger2.SessionDir() / "weld_process.jsonl");

        SimulatedFeedbackPort fb2;
        SimulatedWeldProcessPort wp2;
        wp2.SetGasPressureOk(true);
        MotionSimRunner runner2(fb2, &logger2);
        JobManager jobs2(runner2);
        const IpcWorkspaceConfig wsc2{ROBOTCONTROLLER_FIXTURE_DIR, jobs_dir, tools_dir};
        WeldWorkflowCoordinator weld2(runner2, jobs2, wp2, wsc2, &logger2);
        IpcDispatcher disp2(runner2, jobs2, wsc2, &logger2);
        disp2.SetWeldCoordinator(&weld2);
        ZmqIpcServer srv2(disp2, &ctx);
        ASSERT_TRUE(srv2.Start("tcp://127.0.0.1:0", "tcp://127.0.0.1:0"));

        ASSERT_EQ(nlohmann::json::parse(disp2.HandleRawRequest(MakeReq("SELECT_ROBOT_MODEL", "wp-s1", 1, {{"model_id", "robot_package_e2_valid"}})), nullptr, false)["type"],
                  "SELECT_ROBOT_MODEL_ACK");
        ASSERT_TRUE(disp2.HasActiveModel());
        ASSERT_TRUE(srv2.PublishJointTelemetrySnapshot("wp-pre"));
        ASSERT_EQ(nlohmann::json::parse(disp2.HandleRawRequest(MakeReq("SET_WELD_RECIPE", "wp-rec", 2,
                                                                       {{"recipe_id", "mig_wp"}, {"wire_feed_mm_min", 6000.0},
                                                                        {"voltage_v", 20.5}, {"current_a", 175.0}, {"travel_speed_mm_s", 160.0},
                                                                        {"preflow_ms", 10.0}, {"postflow_ms", 5.0}})),
                                        nullptr, false)["type"],
                  "WELD_RECIPE_ACK");
        // Move weld controller directly to PREFLOW without touching D3 yet (d3_log_faulted_ remains false).
        ASSERT_EQ(weld2.ProcessController().RequestArcStart(
                      1000000000ULL, {OperationMode::AUTO, RunnerState::TRAJECTORY_ACTIVE, 1.0, false, false, false}),
                  WeldStatus::OK);
        ASSERT_FALSE(weld2.IsD3LogFaulted());

        const auto rep_wpost = nlohmann::json::parse(
            disp2.HandleRawRequest(MakeReq("SELECT_ROBOT_MODEL", "wp-s2", 3, {{"model_id", "robot_package_e2_valid"}})), nullptr, false);
        ASSERT_EQ(rep_wpost["type"], "ERROR") << rep_wpost.dump();
        EXPECT_EQ(rep_wpost["payload"].value("error_code", ""), "LOG_ERROR");
        EXPECT_EQ(rep_wpost["payload"].value("detail", ""), "weld_post_cmd_log_failed");
        EXPECT_TRUE(weld2.IsD3LogFaulted());
        EXPECT_FALSE(disp2.HasActiveModel());
        EXPECT_FALSE(srv2.PublishJointTelemetrySnapshot("wp-after-wpost-log-err"));

        srv2.Stop();
        (void)logger2.CloseSession();
    }
}

TEST(C02SilU2PubJointAndWeaveGuardTest, Debt01NabotWeaveActivateRollbackAndStartJobDefenseInDepth) {
    const auto base = MakeScratch("debt01_nabot_did");
    const auto jobs_dir = base / "jobs", tools_dir = base / "tools", data_dir = base / "data";
    std::filesystem::create_directories(jobs_dir);
    std::filesystem::create_directories(tools_dir);
    SessionEventLogger logger(data_dir);
    ASSERT_EQ(logger.OpenSession({"sess_d01_did", "unconfigured", "welding_torch", "op", "", 0, false}), LogStatus::OK);

    SimulatedFeedbackPort fb{};
    SimulatedWeldProcessPort wp{};
    wp.SetGasPressureOk(true);
    wp.SetIgnitionDelayNs(2000000ULL);
    MotionSimRunner runner(fb, &logger);
    JobManager jobs(runner);
    const IpcWorkspaceConfig wsc{ROBOTCONTROLLER_FIXTURE_DIR, jobs_dir, tools_dir};
    WeldWorkflowCoordinator weld(runner, jobs, wp, wsc, &logger);
    CellSharedContext cell(runner, jobs, &weld, wsc, "", &logger, 150u, nullptr, "sess_d01_did", true, &wp);
    IpcDispatcher disp(runner, jobs, wsc, &logger);
    disp.SetWeldCoordinator(&weld);
    disp.SetCellContext(&cell);
    int64_t ts = 1;
    auto call11 = [&](const std::string& type, nlohmann::json pl = nlohmann::json::object()) {
        return nlohmann::json::parse(disp.HandleRawRequest(MakeReq(type, "did-" + std::to_string(ts), ts++, pl, kIpcSchemaV11)), nullptr, false);
    };

    // 1. Before recipe is configured: WELD_WEAVE_CATALOG_UPSERT(activate=true) -> NOT_READY, 0 slot persisted, 0 revision drift!
    ASSERT_EQ(call11("SELECT_ROBOT_MODEL", {{"model_id", "robot_package_e2_valid"}})["type"], "SELECT_ROBOT_MODEL_ACK");
    ASSERT_EQ(call11("START_HOMING")["type"], "HOMING_STATE");
    ASSERT_EQ(runner.RunUntilSettled(20000ULL), MotionStatus::OK);
    const auto no_rec = call11("WELD_WEAVE_CATALOG_UPSERT",
                               {{"slot", 1}, {"weave_id", "wv_norec"}, {"pattern", "TRIANGULAR"}, {"amplitude_mm", 1.0}, {"wavelength_mm", 14.0}, {"activate", true}});
    ASSERT_EQ(no_rec["type"], "ERROR");
    EXPECT_EQ(no_rec["payload"].value("error_code", ""), "NOT_READY");
    EXPECT_EQ(call11("WELD_WEAVE_CATALOG_LIST")["payload"].value("revision", 999ULL), 0ULL);
    EXPECT_TRUE(call11("WELD_WEAVE_CATALOG_LIST")["payload"]["weaves"].empty());

    // Configure recipe & seed a valid weld job anchored at home pose.
    ASSERT_EQ(call11("SET_WELD_RECIPE", {{"recipe_id", "mig_did"}, {"wire_feed_mm_min", 6000.0}, {"voltage_v", 20.5},
                                         {"current_a", 175.0}, {"travel_speed_mm_s", 160.0}, {"preflow_ms", 2.0}, {"postflow_ms", 2.0}})["type"],
              "WELD_RECIPE_ACK");
    ASSERT_EQ(call11("RECORD_WAYPOINT", {{"kind", "CARTESIAN"}, {"speed_scale", 0.25}})["type"], "WAYPOINT_RECORDED");
    ASSERT_EQ(call11("SAVE_TEACH_PATH", {{"job_id", "seed_did"}, {"clear_after_save", true}})["type"], "TEACH_PATH_SAVED");
    WaypointJob seed{};
    ASSERT_EQ(JobManager::ReadJobFromFile(jobs_dir / "seed_did.json", seed), JobStatus::OK);
    const auto hm = seed.waypoints.front().pos_mm;
    const auto hq = seed.waypoints.front().quat_wxyz;

    // 2. Separate defense-in-depth verification for START_JOB:
    //    Import clean upstream_preexpanded job with ActiveWeave=NONE, mutate ProcessController().ConfigureWeave(...) directly in C++,
    //    then confirm START_JOB independently rejects PREFLIGHT_FAILED without starting motion!
    auto pre_doc = BuildWeldJobJson("job_did_pre", hm, hq, seed.robot_name);
    pre_doc["weave_ownership"] = "upstream_preexpanded";
    pre_doc["trajectory_contains_weave"] = true;
    ASSERT_EQ(call11("IMPORT_WELD_JOB", {{"weld_job", pre_doc}})["type"], "WELD_JOB_IMPORTED");
    ASSERT_EQ(weld.ProcessController().ConfigureWeave({WeavePattern::TRIANGULAR, 1.0, 14.0, {1.0, 0.0, 0.0}, 0.5}, runner.Package().safety),
              WeldStatus::OK);
    const auto sj_did = call11("START_JOB", {{"allow_t1_dry_run", true}});
    ASSERT_EQ(sj_did["type"], "ERROR") << sj_did.dump();
    EXPECT_EQ(sj_did["payload"].value("error_code", ""), "PREFLIGHT_FAILED");
    EXPECT_NE(jobs.State(), JobState::RUNNING);
    EXPECT_EQ(runner.State(), RunnerState::IDLE);
    ASSERT_EQ(weld.ProcessController().ConfigureWeave({WeavePattern::NONE, 0.0, 10.0, {1.0, 0.0, 0.0}, 0.5}, runner.Package().safety),
              WeldStatus::OK);

    // 3. Hardware E-stop while IDLE -> WELD_WEAVE_CATALOG_UPSERT(activate=true) catches fault via StepCycle() and returns FAULT_LATCHED with 0 catalog write.
    fb.SetHardwareEstop(true);
    const auto est_wv = call11("WELD_WEAVE_CATALOG_UPSERT",
                               {{"slot", 1}, {"weave_id", "wv_est"}, {"pattern", "TRIANGULAR"}, {"amplitude_mm", 1.0}, {"wavelength_mm", 14.0}, {"activate", true}});
    ASSERT_EQ(est_wv["type"], "ERROR");
    EXPECT_EQ(est_wv["payload"].value("error_code", ""), "FAULT_LATCHED");
    EXPECT_EQ(call11("WELD_WEAVE_CATALOG_LIST")["payload"].value("revision", 999ULL), 0ULL);
    fb.SetHardwareEstop(false);
    ASSERT_EQ(call11("ACKNOWLEDGE_SAFETY_FAULT", {{"operator_confirmed", true}})["type"], "FAULT_ACKNOWLEDGED");
    ASSERT_EQ(call11("START_HOMING")["type"], "HOMING_STATE");
    ASSERT_EQ(runner.RunUntilSettled(20000ULL), MotionStatus::OK);

    // 4. Continuous weld job with lateral obstacle -> WELD_WEAVE_CATALOG_UPSERT(activate=true) rejects OBB_COLLISION,
    //    rolls back ActiveWeave + catalog slot/revision; smaller weave succeeds, sets PUB dirty, and writes D7 "weave_configured".
    robotcore::kinematics::FkTransform fk_h{};
    ASSERT_TRUE(robotcore::kinematics::PoseToFkTransform(hm[0], hm[1], hm[2], hq[0], hq[1], hq[2], hq[3], fk_h));
    const std::array<double, 3> z_tcp{fk_h[2], fk_h[6], fk_h[10]}, ret_dir{-30.0 * z_tcp[0], -30.0 * z_tcp[1], -30.0 * z_tcp[2]};
    const std::array<double, 3> p0{hm[0], hm[1] + 35.0, hm[2] - 15.0}, p1{hm[0], hm[1] + 59.0, hm[2] - 15.0}, p2{hm[0] + 18.0, hm[1] + 59.0, hm[2] - 15.0};
    auto mk_pose = [](const std::array<double, 3>& pos, const std::array<double, 4>& q) {
        return nlohmann::json{{"pos_mm", pos}, {"quat_wxyz", q}};
    };
    const nlohmann::json cont_segs = nlohmann::json::array({
        {{"kind", "MOVE_L"}, {"target_pose", mk_pose(p1, hq)}, {"v_max_mm_s", 38.0}, {"a_max_mm_s2", 180.0}, {"j_max_mm_s3", 1200.0}, {"blend_radius_mm", 5.0}},
        {{"kind", "MOVE_L"}, {"target_pose", mk_pose(p2, hq)}, {"v_max_mm_s", 38.0}, {"a_max_mm_s2", 180.0}, {"j_max_mm_s3", 1200.0}, {"blend_radius_mm", 0.0}}});
    const nlohmann::json col_world{
        {"schema_version", "world-snapshot/0.1"}, {"ts_ns", logger.NowNs()}, {"scene_revision", 1}, {"producer", "test"},
        {"units", {{"length", "mm"}, {"angle", "rad"}}}, {"frames", nlohmann::json::array()},
        {"obstacles", nlohmann::json::array({{{"obstacle_id", "clamp_lat"}, {"frame_id", "base"}, {"kind", "fixture"},
                                               {"center_mm", {hm[0] + 9.0, hm[1] + 86.5, hm[2] - 15.0}},
                                               {"half_extents_mm", {8.0, 1.0, 8.0}}, {"quat_wxyz", {1, 0, 0, 0}}}})}};
    ASSERT_EQ(call11("PLAN_CONTINUOUS_WELD_JOB", {{"job_id", "cont_d01"}, {"seam_start_pose", mk_pose(p0, hq)}, {"segments", cont_segs},
                                                  {"approach_offset_mm", ret_dir}, {"retract_offset_mm", ret_dir}, {"world_snapshot", col_world}})["type"],
              "CONTINUOUS_WELD_JOB_PLANNED");
    (void)weld.ConsumePubBroadcastNeeded();

    const auto col_err = call11("WELD_WEAVE_CATALOG_UPSERT",
                                {{"slot", 3}, {"weave_id", "wv_col_big"}, {"pattern", "FIGURE8"}, {"amplitude_mm", 2.5},
                                 {"wavelength_mm", 12.0}, {"figure8_ratio", 0.5}, {"lateral_dir_base", {0.7071, 0.7071, 0.0}}, {"activate", true}});
    ASSERT_EQ(col_err["type"], "ERROR") << col_err.dump();
    EXPECT_EQ(col_err["payload"].value("error_code", ""), "PREFLIGHT_FAILED");
    EXPECT_NE(col_err["payload"].value("detail", "").find("OBB_COLLISION:clamp_lat"), std::string::npos) << col_err.dump();
    EXPECT_EQ(weld.ProcessController().ActiveWeave().pattern, WeavePattern::NONE);
    EXPECT_EQ(call11("WELD_WEAVE_CATALOG_LIST")["payload"].value("revision", 999ULL), 0ULL);
    EXPECT_TRUE(call11("WELD_WEAVE_CATALOG_LIST")["payload"]["weaves"].empty());
    ASSERT_TRUE(cell.NabotWeldMod() != nullptr && cell.NabotWeldMod()->ReloadFromDisk());
    EXPECT_EQ(call11("WELD_WEAVE_CATALOG_LIST")["payload"].value("revision", 999ULL), 0ULL);
    EXPECT_TRUE(call11("WELD_WEAVE_CATALOG_LIST")["payload"]["weaves"].empty());

    const auto ok_small = call11("WELD_WEAVE_CATALOG_UPSERT",
                                 {{"slot", 3}, {"weave_id", "wv_col_ok"}, {"pattern", "FIGURE8"}, {"amplitude_mm", 0.3},
                                  {"wavelength_mm", 12.0}, {"figure8_ratio", 0.5}, {"lateral_dir_base", {0.7071, 0.7071, 0.0}}, {"activate", true}});
    ASSERT_EQ(ok_small["type"], "WELD_WEAVE_UPSERTED") << ok_small.dump();
    EXPECT_EQ(weld.ProcessController().ActiveWeave().pattern, WeavePattern::FIGURE8);
    EXPECT_TRUE(weld.ConsumePubBroadcastNeeded());
    EXPECT_EQ(call11("WELD_WEAVE_CATALOG_LIST")["payload"].value("revision", 0ULL), 1ULL);

    // 5. Burst orchestrator PAUSED -> WELD_WEAVE_CATALOG_UPSERT(activate=true) fails BUSY with 0 catalog write/revision drift.
    ASSERT_EQ(call11("WELD_WEAVE_CATALOG_UPSERT", {{"slot", 3}, {"weave_id", "wv_col_ok"}, {"pattern", "NONE"}, {"activate", true}})["type"],
              "WELD_WEAVE_UPSERTED");
    const uint64_t rev_pre_burst = call11("WELD_WEAVE_CATALOG_LIST")["payload"].value("revision", 0ULL);
    ASSERT_EQ(call11("STOP_JOB")["type"], "JOB_STOPPED");
    ASSERT_EQ(call11("SELECT_PROGRAM_BCO", {{"program_id", "burst_p"}, {"src_source", "DEF B()\n  PTP_REL {A1 4.0, A2 0.0, A3 0.0, A4 0.0, A5 0.0, A6 0.0}\nEND\n"}, {"bco_confirmed", true}})["type"],
              "PROGRAM_BCO_SELECTED");
    ASSERT_EQ(call11("START_JOB", {{"allow_t1_dry_run", true}})["type"], "JOB_STARTED");
    for (int k = 0; k < 5; ++k) ASSERT_TRUE(cell.StepOrchestratorCycle());
    ASSERT_EQ(call11("PAUSE_JOB")["type"], "JOB_PAUSED");
    for (int k = 0; k < 400 && call11("GET_STATUS")["payload"].value("orchestrator_state", "") != "PAUSED"; ++k) ASSERT_TRUE(cell.StepOrchestratorCycle());
    ASSERT_EQ(call11("GET_STATUS")["payload"].value("orchestrator_state", ""), "PAUSED");
    const auto burst_busy = call11("WELD_WEAVE_CATALOG_UPSERT",
                                   {{"slot", 4}, {"weave_id", "wv_bp"}, {"pattern", "TRIANGULAR"}, {"amplitude_mm", 1.0}, {"wavelength_mm", 14.0}, {"activate", true}});
    ASSERT_EQ(burst_busy["type"], "ERROR") << burst_busy.dump();
    EXPECT_EQ(burst_busy["payload"].value("error_code", ""), "BUSY");
    EXPECT_EQ(call11("WELD_WEAVE_CATALOG_LIST")["payload"].value("revision", 999ULL), rev_pre_burst);
    ASSERT_EQ(call11("STOP_JOB")["type"], "JOB_STOPPED");

    // Verify D7 operator_events.jsonl recorded "weave_configured" for the accepted catalog activations.
    ASSERT_EQ(logger.CloseSession(), LogStatus::OK);
    std::vector<OperatorEvent> op_evs;
    ASSERT_EQ(SessionEventLogger::ReadOperatorEventsJsonl(data_dir / "sessions" / "sess_d01_did" / "operator_events.jsonl", op_evs), LogStatus::OK);
    int wv_cfg_hits = 0;
    for (const auto& ev : op_evs) if (ev.event == "weave_configured" && ev.reason == "FIGURE8") ++wv_cfg_hits;
    EXPECT_EQ(wv_cfg_hits, 1);
}

}  // namespace

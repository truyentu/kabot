#include "robotcontroller/adapters/MailboxFeedbackPort.hpp"
#include "robotcontroller/ipc/ZmqIpcServer.hpp"
#include "robotcontroller/planning/ToolCatalogRegistry.hpp"
#include <robotcore/kinematics/ForwardKinematics.hpp>
#include <gtest/gtest.h>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <random>
#include <string>
#include <vector>

namespace {
using robotcontroller::adapters::MailboxFeedbackPort;
using robotcontroller::dataplane::OperatorEvent;
using robotcontroller::dataplane::SessionEventLogger;
using namespace robotcontroller::ipc;
using namespace robotcontroller::jobs;
using namespace robotcontroller::planning;

std::atomic<uint64_t> g_u6_seq{1ULL};
std::filesystem::path MakeScratchDir(const std::string& tag) {
    return std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) /
           ("e3u6_" + tag + "_" + std::to_string(robotcontroller::dataplane::DefaultMonotonicNowNs()) +
            "_" + std::to_string(g_u6_seq.fetch_add(1ULL)));
}
std::string MakeReq(const std::string& type, const std::string& cid, int64_t ts_ms,
                    const nlohmann::json& payload = nlohmann::json::object()) {
    return nlohmann::json{{"schema_version", "ipc/1.0"}, {"type", type},
                          {"correlation_id", cid}, {"ts_ms", ts_ms}, {"payload", payload}}.dump();
}
nlohmann::json SendRaw(IpcDispatcher& disp, const std::string& raw) {
    return nlohmann::json::parse(disp.HandleRawRequest(raw), nullptr, false);
}
nlohmann::json SendOk(IpcDispatcher& disp, const std::string& raw) {
    auto r = SendRaw(disp, raw);
    EXPECT_TRUE(r["payload"].value("ok", false)) << r.dump();
    return r;
}
void ExpectErr(IpcDispatcher& disp, const std::string& raw, const char* code) {
    const auto r = SendRaw(disp, raw);
    EXPECT_EQ(r["payload"].value("error_code", ""), code) << r.dump();
}
std::array<double, 9> RpyZyxToMatrix(double roll, double pitch, double yaw) {
    const double cr = std::cos(roll), sr = std::sin(roll), cp = std::cos(pitch), sp = std::sin(pitch);
    const double cy = std::cos(yaw), sy = std::sin(yaw);
    return {cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr,
            sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr,
            -sp,     cp * sr,                cp * cr};
}

TEST(CatalogToolIpcTest, RobotCatalogScanStagedToolPersistencePreflightInvalidationAndCrashRecovery) {
    const auto dir = MakeScratchDir("cat_tool");
    const auto pkgs_dir = dir / "packages", jobs_dir = dir / "jobs", tools_dir = dir / "tools";
    std::filesystem::create_directories(pkgs_dir);
    std::filesystem::create_directories(tools_dir);

    // Valid fixture + broken YAML + unsafe stem file in pkgs_dir (DOS device IDs verified via IPC below)
    std::filesystem::copy_file(std::filesystem::path(ROBOTCONTROLLER_FIXTURE_DIR) / "robot_package_e2_valid.yaml",
                               pkgs_dir / "cell_robot_a.yaml");
    { std::ofstream(pkgs_dir / "broken_robot.yaml", std::ios::binary) << "kinematics:\n  name: broken\n  num_joints: 3\n"; }
    { std::ofstream(pkgs_dir / "unsafe name!.yaml", std::ios::binary) << "kinematics:\n  name: bad\n"; }
    // Realistic crash orphan at slot rev 1: UpsertTool MUST skip 000001.tmp without deleting it and commit rev 2!
    { std::ofstream(tools_dir / "registry_rev_000001.json.tmp", std::ios::binary) << "{crash_at_rev1"; }

    MailboxFeedbackPort mb;
    SessionEventLogger logger(dir / "logs");
    ASSERT_EQ(logger.OpenSession({"e3u6_s1", "generic_6axis_e2", "welding_torch", "op1", "", 0, true}),
              robotcontroller::dataplane::LogStatus::OK);
    MotionSimRunner runner(mb, &logger);
    JobManager jobs(runner);
    IpcDispatcher disp(runner, jobs, {pkgs_dir, jobs_dir, tools_dir}, &logger);

    const auto cat0 = SendOk(disp, MakeReq("GET_ROBOT_CATALOG", "c-cat0", 1));
    EXPECT_EQ(cat0["type"], "ROBOT_CATALOG");
    EXPECT_EQ(cat0["payload"]["active_model_id"], "");
    ASSERT_EQ(cat0["payload"]["models"].size(), 1u);
    EXPECT_EQ(cat0["payload"]["models"][0]["model_id"], "cell_robot_a");
    EXPECT_FALSE(runner.IsConfigured());

    SendOk(disp, MakeReq("SELECT_ROBOT_MODEL", "c-sel", 2, {{"model_id", "cell_robot_a"}}));
    EXPECT_EQ(SendOk(disp, MakeReq("GET_ROBOT_CATALOG", "c-cat1", 3))["payload"]["active_model_id"], "cell_robot_a");
    const auto tl0 = SendOk(disp, MakeReq("GET_TOOL_LIST", "c-tl0", 4));
    EXPECT_EQ(tl0["payload"]["active_tcp_id"], "welding_torch");
    ASSERT_EQ(tl0["payload"]["tools"].size(), 1u);
    EXPECT_TRUE(tl0["payload"]["tools"][0]["is_active"].get<bool>());
    EXPECT_TRUE(tl0["payload"]["tools"][0]["compatible_with_active_robot"].get<bool>());

    const auto cert_xyz = runner.Package().safety.tcp_xyz_mm;
    const auto cert_rpy = runner.Package().safety.tcp_rpy_rad;
    const auto up1 = SendOk(disp, MakeReq("UPSERT_TOOL", "c-up1", 5, {
        {"tcp_id", "torch_nozzle_b"}, {"frame_id", "base"}, {"description", "Short nozzle same TCP"},
        {"tcp_xyz_mm", cert_xyz}, {"tcp_rpy_rad", cert_rpy}
    }));
    EXPECT_EQ(up1["type"], "TOOL_SAVED");
    EXPECT_EQ(up1["payload"]["revision"], 2u);
    EXPECT_TRUE(std::filesystem::exists(tools_dir / "registry_rev_000001.json.tmp"));
    EXPECT_TRUE(std::filesystem::exists(tools_dir / "registry_rev_000002.json"));

    const auto up2 = SendOk(disp, MakeReq("UPSERT_TOOL", "c-up2", 6, {
        {"tcp_id", "long_lance_uncert"}, {"frame_id", "base"}, {"description", "Different TCP"},
        {"tcp_xyz_mm", {cert_xyz[0], cert_xyz[1], cert_xyz[2] + 45.0}}, {"tcp_rpy_rad", cert_rpy}
    }));
    EXPECT_EQ(up2["payload"]["revision"], 3u);

    // BLOCKER-1 regression: SELECT_ROBOT_MODEL with persisted incompatible tcp_id MUST fail closed!
    ExpectErr(disp, MakeReq("SELECT_ROBOT_MODEL", "c-sel-mismatch", 6,
                            {{"model_id", "cell_robot_a"}, {"tcp_id", "long_lance_uncert"}}), "PREFLIGHT_FAILED");
    EXPECT_EQ(jobs.ActiveToolSnapshot().tcp_id, "welding_torch");

    ToolCatalogRegistry fresh_reg(pkgs_dir, tools_dir);
    std::vector<ToolEntry> disk_tools;
    ASSERT_EQ(fresh_reg.ListTools(disk_tools), CatalogStatus::OK);
    EXPECT_EQ(fresh_reg.Revision(), 3u);
    EXPECT_EQ(disk_tools.size(), 2u);

    SendOk(disp, MakeReq("RECORD_WAYPOINT", "c-wp1", 7, {{"kind", "JOINT"}, {"speed_scale", 0.25}}));
    ExpectErr(disp, MakeReq("SELECT_ACTIVE_TOOL", "c-sel-busy", 8, {{"tcp_id", "torch_nozzle_b"}}), "BUSY");
    SendOk(disp, MakeReq("SAVE_TEACH_PATH", "c-sav1", 9, {{"job_id", "job_tool_check"}, {"clear_after_save", true}}));
    SendOk(disp, MakeReq("SET_OPERATION_MODE", "c-auto", 10, {{"mode", "AUTO"}}));
    SendOk(disp, MakeReq("LOAD_JOB", "c-ld1", 11, {{"job_id", "job_tool_check"}}));
    EXPECT_EQ(jobs.State(), JobState::PREFLIGHT_OK);

    ExpectErr(disp, MakeReq("SELECT_ACTIVE_TOOL", "c-sel-uncert", 12, {{"tcp_id", "long_lance_uncert"}}), "PREFLIGHT_FAILED");
    EXPECT_EQ(jobs.ActiveToolSnapshot().tcp_id, "welding_torch");
    EXPECT_EQ(jobs.State(), JobState::PREFLIGHT_OK);

    const auto st_sel = SendOk(disp, MakeReq("SELECT_ACTIVE_TOOL", "c-sel-ok", 13, {{"tcp_id", "torch_nozzle_b"}}));
    EXPECT_EQ(st_sel["payload"]["tcp_id"], "torch_nozzle_b");
    EXPECT_EQ(jobs.State(), JobState::EMPTY);
    ExpectErr(disp, MakeReq("START_JOB", "c-run-stale", 14), "NOT_READY");

    // Unpolled hardware E-stop while IDLE latches fault before UPSERT_TOOL
    mb.SetHardwareEstop(true);
    ExpectErr(disp, MakeReq("UPSERT_TOOL", "c-up-estop", 15, {
        {"tcp_id", "torch_c"}, {"tcp_xyz_mm", cert_xyz}, {"tcp_rpy_rad", cert_rpy}
    }), "FAULT_LATCHED");
    EXPECT_EQ(SendRaw(disp, MakeReq("GET_JOINT_POSITIONS", "c-jp-ok", 15))["type"], "JOINT_POSITIONS");
    mb.SetHardwareEstop(false);

    // Unsupported version & corrupt JSON fail closed (including via IPC GET_TOOL_LIST)
    { std::ofstream(tools_dir / "registry_rev_000004.json", std::ios::binary) << R"({"schema_version":"tool-registry/9.9","revision":4,"tools":[]})"; }
    EXPECT_EQ(ToolCatalogRegistry(pkgs_dir, tools_dir).LoadToolsFromDisk(), CatalogStatus::UNSUPPORTED_VERSION);
    { std::ofstream(tools_dir / "registry_rev_000005.json", std::ios::binary) << "{corrupt_json"; }
    IpcDispatcher bad_disp(runner, jobs, {pkgs_dir, jobs_dir, tools_dir}, nullptr);
    ExpectErr(bad_disp, MakeReq("GET_TOOL_LIST", "c-tl-corrupt", 16), "INVALID_PAYLOAD");

    ASSERT_EQ(logger.CloseSession(), robotcontroller::dataplane::LogStatus::OK);
    std::vector<OperatorEvent> op_evs;
    ASSERT_EQ(SessionEventLogger::ReadOperatorEventsJsonl(logger.SessionDir() / "operator_events.jsonl", op_evs),
              robotcontroller::dataplane::LogStatus::OK);
    bool saw_upsert = false, saw_select = false;
    for (const auto& ev : op_evs) {
        if (ev.event == "tool_catalog_updated") saw_upsert = true;
        if (ev.event == "active_tool_selected") saw_select = true;
    }
    EXPECT_TRUE(saw_upsert);
    EXPECT_TRUE(saw_select);
}

TEST(CatalogToolIpcTest, Property500FkZyxGimbalLockNaN1e309Fuzz1000AndTiming) {
    const auto dir = MakeScratchDir("prop_fuzz");
    MailboxFeedbackPort mb;
    MotionSimRunner runner(mb, nullptr);
    JobManager jobs(runner);
    IpcDispatcher disp(runner, jobs, {ROBOTCONTROLLER_FIXTURE_DIR, dir / "jobs", dir / "tools"}, nullptr);
    SendOk(disp, MakeReq("SELECT_ROBOT_MODEL", "p-sel", 1, {{"model_id", "robot_package_e2_valid"}}));

    const auto& pkg = runner.Package();
    const auto& tool = jobs.ActiveToolSnapshot();
    const double qnan = std::numeric_limits<double>::quiet_NaN();
    std::array<double, 3> xyz{}, rpy{};
    EXPECT_FALSE(ComputeAuthoritativeTcpPose(pkg, tool, {qnan, 0, 0, 0, 0, 0}, xyz, rpy));
    ToolFrameSnapshot bad_tool = tool; bad_tool.tcp_xyz_mm[2] += 10.0;
    EXPECT_FALSE(ComputeAuthoritativeTcpPose(pkg, bad_tool, {0, 0, 0, 0, 0, 0}, xyz, rpy));
    ToolCatalogRegistry nan_reg(ROBOTCONTROLLER_FIXTURE_DIR, dir / "tools_nan");
    EXPECT_EQ(nan_reg.UpsertTool({"t_nan", "base", "", {qnan, 0, 0}, {0, 0, 0}}), CatalogStatus::INVALID_ARGUMENT);

    // Property (500 poses; i=0 hits pitch=-pi/2 gimbal lock cp=0, i=1 hits pitch=+pi/2 gimbal lock cp=0)
    std::mt19937 rng(0xE306B701u);
    std::uniform_real_distribution<double> q_dist(-1.4, 1.4);
    constexpr double kPi = 3.14159265358979323846;
    for (int i = 0; i < 500; ++i) {
        std::array<double, 6> q{};
        for (double& v : q) v = q_dist(rng);
        if (i == 0) q = {0.35, 0.0, 0.0, 0.0, 0.0, 0.0};
        else if (i == 1) q = {0.35, 0.0, 0.0, 0.0, 0.0, kPi};
        ASSERT_TRUE(ComputeAuthoritativeTcpPose(pkg, tool, q, xyz, rpy));
        if (i < 2) EXPECT_NEAR(std::fabs(rpy[1]), 0.5 * kPi, 1e-11);
        robotcore::kinematics::FkTransform fk{};
        ASSERT_TRUE(robotcore::kinematics::ComputeForwardKinematics(
            pkg.kinematics, q, tool.tcp_xyz_mm, tool.tcp_rpy_rad, fk));
        EXPECT_NEAR(xyz[0], fk[3], 1e-11);
        EXPECT_NEAR(xyz[1], fk[7], 1e-11);
        EXPECT_NEAR(xyz[2], fk[11], 1e-11);
        const auto rot = RpyZyxToMatrix(rpy[0], rpy[1], rpy[2]);
        for (int r = 0; r < 3; ++r)
            for (int c = 0; c < 3; ++c)
                EXPECT_NEAR(rot[static_cast<std::size_t>(3 * r + c)], fk[static_cast<std::size_t>(4 * r + c)], 1e-11);
    }

    ASSERT_TRUE(ComputeAuthoritativeTcpPose(pkg, tool, runner.CurrentJointPositions(), xyz, rpy));
    const auto jp = SendOk(disp, MakeReq("GET_JOINT_POSITIONS", "p-jp", 2));
    EXPECT_EQ(jp["payload"]["tcp_id"], "welding_torch");
    EXPECT_EQ(jp["payload"]["frame_id"], "base");
    for (std::size_t k = 0; k < 3u; ++k) {
        EXPECT_NEAR(jp["payload"]["tcp_xyz_mm"][k].get<double>(), xyz[k], 1e-11);
        EXPECT_NEAR(jp["payload"]["tcp_rpy_rad"][k].get<double>(), rpy[k], 1e-11);
    }

    // Adversarial DOS/traversal/frame/1e309 overflow & 1,000-iteration Fuzz
    ExpectErr(disp, MakeReq("UPSERT_TOOL", "fz-dos", 3, {{"tcp_id", "CON"}, {"tcp_xyz_mm", {0, 0, 150}}, {"tcp_rpy_rad", {0, 0, 0}}}), "INVALID_PAYLOAD");
    ExpectErr(disp, MakeReq("UPSERT_TOOL", "fz-trav", 3, {{"tcp_id", "../esc"}, {"tcp_xyz_mm", {0, 0, 150}}, {"tcp_rpy_rad", {0, 0, 0}}}), "INVALID_PAYLOAD");
    ExpectErr(disp, MakeReq("UPSERT_TOOL", "fz-frm", 3, {{"tcp_id", "t_frm"}, {"frame_id", "world"}, {"tcp_xyz_mm", {0, 0, 150}}, {"tcp_rpy_rad", {0, 0, 0}}}), "PREFLIGHT_FAILED");
    const auto ovf = SendRaw(disp, R"({"schema_version":"ipc/1.0","type":"UPSERT_TOOL","correlation_id":"fz-1e309","ts_ms":4,"payload":{"tcp_id":"t_ovf","tcp_xyz_mm":[0,0,1e309],"tcp_rpy_rad":[0,0,0]}})");
    EXPECT_EQ(ovf["type"], "ERROR");

    const char* const kCmds[4] = {"GET_ROBOT_CATALOG", "GET_TOOL_LIST", "UPSERT_TOOL", "SELECT_ACTIVE_TOOL"};
    for (int i = 0; i < 1000; ++i) {
        const std::string cmd = kCmds[i % 4];
        nlohmann::json p = (i % 3 == 0) ? nlohmann::json{{"tcp_id", "COM1"}, {"tcp_xyz_mm", {1, 2}}}
                                        : ((i % 3 == 1) ? nlohmann::json{{"tcp_id", ""}, {"tcp_xyz_mm", "bad"}}
                                                        : nlohmann::json{{"tcp_id", "missing_tool"}, {"frame_id", 9}});
        const auto rep = SendRaw(disp, MakeReq(cmd, "fz-" + std::to_string(i), 10 + i, p));
        ASSERT_TRUE(rep.is_object());
        if (cmd == "UPSERT_TOOL" || cmd == "SELECT_ACTIVE_TOOL") EXPECT_EQ(rep["type"], "ERROR");
    }

    std::vector<uint64_t> lat_ns(400);
    for (std::size_t i = 0; i < lat_ns.size(); ++i) {
        const std::string raw = MakeReq((i & 1u) ? "GET_JOINT_POSITIONS" : "GET_TOOL_LIST", "bm-" + std::to_string(i), static_cast<int64_t>(2000 + i));
        const auto t0 = std::chrono::steady_clock::now();
        (void)SendOk(disp, raw);
        const auto t1 = std::chrono::steady_clock::now();
        lat_ns[i] = static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(t1 - t0).count());
    }
    std::sort(lat_ns.begin(), lat_ns.end());
    std::cout << "[E3U6_DISPATCH_NS] p50=" << lat_ns[lat_ns.size() / 2] << " p99=" << lat_ns[(lat_ns.size() * 99) / 100] << "\n";
    EXPECT_LT(lat_ns[lat_ns.size() / 2], 1000000ULL);
}
}  // namespace

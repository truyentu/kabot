#include "robotcontroller/ipc/CellSharedContext.hpp"
#include "robotcontroller/ipc/ControlAuthorityManager.hpp"
#include "robotcontroller/ipc/ControllerDaemonHost.hpp"
#include "robotcontroller/ipc/IpcEnvelope.hpp"
#include "robotcontroller/ipc/NabotWeldAndDiagIpcModule.hpp"
#include "robotcontroller/ipc/RoleAuthStore.hpp"
#include "robotcontroller/ipc/WeldWorkflowCoordinator.hpp"
#include <gtest/gtest.h>
#include <nlohmann/json.hpp>
#include <zmq.hpp>
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <random>
#include <set>
#include <string>
#include <thread>
#include <vector>

namespace {
using namespace robotcontroller;
using namespace robotcontroller::ipc;
using namespace robotcontroller::jobs;

std::atomic<uint64_t> g_r3_scratch_seq{1ULL};
std::atomic<uint64_t> g_test_clock_ns{10000000000ULL};

uint64_t TestClockNowNs() noexcept { return g_test_clock_ns.load(std::memory_order_relaxed); }

struct ScopedEnvVar {
    std::string key;
    bool had_prev = false;
    std::string prev_val;
    ScopedEnvVar(std::string k, const char* v) : key(std::move(k)) {
#ifdef _WIN32
        char* buf = nullptr; std::size_t len = 0u;
        if (_dupenv_s(&buf, &len, key.c_str()) == 0 && buf != nullptr) { had_prev = true; prev_val.assign(buf); std::free(buf); }
        (void)_putenv_s(key.c_str(), v ? v : "");
#else
        if (const char* old = std::getenv(key.c_str())) { had_prev = true; prev_val.assign(old); }
        if (v) setenv(key.c_str(), v, 1); else unsetenv(key.c_str());
#endif
    }
    ~ScopedEnvVar() {
#ifdef _WIN32
        (void)_putenv_s(key.c_str(), had_prev ? prev_val.c_str() : "");
#else
        if (had_prev) setenv(key.c_str(), prev_val.c_str(), 1); else unsetenv(key.c_str());
#endif
    }
};

std::filesystem::path MakeScratch(const char* tag) {
    const auto d = std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) /
                   ("kabot_ctrl_auth_r3_" + std::string(tag) + "_" +
                    std::to_string(dataplane::DefaultMonotonicNowNs()) + "_" +
                    std::to_string(g_r3_scratch_seq.fetch_add(1ULL)));
    for (const char* sub : {"pkgs", "jobs", "tools", "data", "pins"}) std::filesystem::create_directories(d / sub);
    for (const auto& e : std::filesystem::directory_iterator(ROBOTCONTROLLER_FIXTURE_DIR)) {
        if (e.path().extension() == ".yaml") {
            std::filesystem::copy_file(e.path(), d / "pkgs" / e.path().filename(), std::filesystem::copy_options::overwrite_existing);
        }
    }
    return d;
}

nlohmann::json BuildReqJson(const char* ver, const std::string& type, const std::string& cid, int64_t ts,
                            nlohmann::json payload = nlohmann::json::object(),
                            const std::string& client_id = "", const std::string& client_kind = "",
                            const std::string& token = "") {
    nlohmann::json j = {{"schema_version", ver}, {"type", type}, {"correlation_id", cid}, {"ts_ms", ts}, {"payload", std::move(payload)}};
    if (!client_id.empty()) j["client_id"] = client_id;
    if (!client_kind.empty()) j["client_kind"] = client_kind;
    if (!token.empty()) j["mastership_token"] = token;
    return j;
}

struct InMemR3Harness;
void WriteStagedWeldJobFile(InMemR3Harness& h, const std::string& job_id);

void AssertNoSecretInDirectory(const std::filesystem::path& dir, const std::vector<std::string>& secrets) {
    if (!std::filesystem::exists(dir)) return;
    for (const auto& entry : std::filesystem::recursive_directory_iterator(dir)) {
        if (!entry.is_regular_file()) continue;
        std::ifstream in(entry.path(), std::ios::binary);
        std::string content((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
        for (const auto& sec : secrets) {
            if (!sec.empty()) EXPECT_EQ(content.find(sec), std::string::npos) << "Secret leaked in " << entry.path().string();
        }
    }
}

struct InMemR3Harness {
    std::filesystem::path base;
    dataplane::SessionEventLogger logger;
    SimulatedFeedbackPort fb{};
    welding::SimulatedWeldProcessPort wp{};
    MotionSimRunner runner;
    JobManager jobs;
    IpcWorkspaceConfig ws;
    WeldWorkflowCoordinator weld;
    CellSharedContext ctx;
    IpcDispatcher disp;
    int64_t ts = 10;

    explicit InMemR3Harness(const char* tag, bool open_log = false)
        : base(MakeScratch(tag)), logger(base / "data"), runner(fb, open_log ? &logger : nullptr), jobs(runner),
          ws{base / "pkgs", base / "jobs", base / "tools"},
          weld(runner, jobs, wp, ws, open_log ? &logger : nullptr),
          ctx(runner, jobs, &weld, ws, "", open_log ? &logger : nullptr, 150u, nullptr, "sess_r3", true, &wp),
          disp(runner, jobs, ws, open_log ? &logger : nullptr) {
        if (open_log) {
            EXPECT_EQ(logger.OpenSession({"sess_r3", "robot_package_e2_valid", "welding_torch", "op_r3", "", 0, true}), dataplane::LogStatus::OK);
        }
        wp.SetGasPressureOk(true);
        disp.SetWeldCoordinator(&weld);
        disp.SetCellContext(&ctx);
    }
    ~InMemR3Harness() {
        if (logger.IsOpen()) (void)logger.CloseSession();
        std::error_code ec;
        std::filesystem::remove_all(base, ec);
    }

    nlohmann::json CallRaw(const std::string& raw) { return nlohmann::json::parse(disp.HandleRawRequest(raw), nullptr, false); }
    nlohmann::json Call(const std::string& type, nlohmann::json pl = nlohmann::json::object(),
                        const std::string& cid_prefix = "hmi", const std::string& client_id = "",
                        const std::string& client_kind = "", const std::string& token = "", const char* ver = kIpcSchemaV12) {
        ++ts;
        return CallRaw(BuildReqJson(ver, type, cid_prefix + "-" + std::to_string(ts), ts, std::move(pl), client_id, client_kind, token).dump());
    }
    void LoadAndHomeDefault() {
        ASSERT_EQ(Call("SELECT_ROBOT_MODEL", {{"model_id", "robot_package_e2_valid"}}).value("type", ""), "SELECT_ROBOT_MODEL_ACK");
        ASSERT_EQ(Call("START_HOMING").value("type", ""), "HOMING_STATE");
        ASSERT_EQ(runner.RunUntilSettled(20000ULL), MotionStatus::OK);
    }
};

void WriteStagedWeldJobFile(InMemR3Harness& h, const std::string& job_id) {
    ASSERT_EQ(h.Call("RECORD_WAYPOINT", {{"kind", "CARTESIAN"}, {"speed_scale", 0.25}}).value("type", ""), "WAYPOINT_RECORDED");
    ASSERT_EQ(h.Call("SAVE_TEACH_PATH", {{"job_id", "seed_r3"}, {"clear_after_save", true}}).value("type", ""), "TEACH_PATH_SAVED");
    WaypointJob seed{};
    ASSERT_EQ(JobManager::ReadJobFromFile(h.base / "jobs" / "seed_r3.json", seed), JobStatus::OK);
    ASSERT_FALSE(seed.waypoints.empty());
    const auto hm = seed.waypoints[0].pos_mm;
    const auto hq = seed.waypoints[0].quat_wxyz;
    const double c = 0.70710678118654752440, s = -0.70710678118654752440;
    const double qw = c * hq[0] - s * hq[3], qx = c * hq[1] - s * hq[2], qy = c * hq[2] + s * hq[1], qz = c * hq[3] + s * hq[0];
    const nlohmann::json doc = {
        {"schema_version", "weld-job/0.1"}, {"job_id", job_id},
        {"source_provenance", {{"project_id", "proj_r3"}, {"scan_asset_id", "scan_r3"}, {"scan_revision", 1},
                               {"producer", "RobotController.Studio"}, {"producer_version", "1.0.0"},
                               {"content_hash", "sha256:0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef"}}},
        {"units", {{"length", "mm"}, {"angle", "rad"}, {"feed", "mm_s"}}},
        {"workpiece_frame", {{"frame_id", "wp_rot90"}, {"parent", "base"},
                             {"transform_parent_to_frame", {0.0, -1.0, 0.0, hm[0], 1.0, 0.0, 0.0, hm[1], 0.0, 0.0, 1.0, hm[2], 0.0, 0.0, 0.0, 1.0}}}},
        {"seams", nlohmann::json::array({{{"seam_id", "seam_01"}, {"review_status", "accepted"},
                                          {"geometry", {{"type", "polyline3d"}, {"frame_id", "wp_rot90"}, {"points", {{0.0, 0.0, 0.0}, {16.0, 0.0, 0.0}}}}}}})},
        {"torch_path", {{"status", "validated"}, {"frame_id", "wp_rot90"},
                        {"samples", nlohmann::json::array({
                            {{"position_mm", {0.0, 0.0, 10.0}}, {"orientation", {{"format", "xyzw"}, {"value", {qx, qy, qz, qw}}}}, {"approach", true}, {"retract", false}, {"process", {{"travel_speed_mm_s", 160.0}}}},
                            {{"position_mm", {0.0, 0.0, 0.0}}, {"orientation", {{"format", "xyzw"}, {"value", {qx, qy, qz, qw}}}}, {"approach", false}, {"retract", false}, {"process", {{"travel_speed_mm_s", 160.0}}}},
                            {{"position_mm", {16.0, 0.0, 0.0}}, {"orientation", {{"format", "xyzw"}, {"value", {qx, qy, qz, qw}}}}, {"approach", false}, {"retract", false}, {"process", {{"travel_speed_mm_s", 160.0}}}},
                            {{"position_mm", {16.0, 0.0, 10.0}}, {"orientation", {{"format", "xyzw"}, {"value", {qx, qy, qz, qw}}}}, {"approach", false}, {"retract", true}, {"process", {{"travel_speed_mm_s", 160.0}}}}
                        })}}},
        {"robot_requirements", {{"tcp_id", "welding_torch"}, {"robot_package_id", h.runner.Package().kinematics.name}, {"external_axes", nlohmann::json::array()}}},
        {"validation", {{"geometry_checked", true}, {"ik_checked", true}, {"collision_checked", true}}},
        {"weave_ownership", "none"}, {"trajectory_contains_weave", false}
    };
    std::ofstream out(h.base / "jobs" / (job_id + ".json"), std::ios::binary | std::ios::trunc);
    ASSERT_TRUE(out.is_open());
    out << doc.dump(2);
    ASSERT_TRUE(out.good());
}

nlohmann::json SendZmq(zmq::socket_t& sock, const nlohmann::json& j) {
    const std::string raw = j.dump();
    sock.send(zmq::buffer(raw), zmq::send_flags::none);
    zmq::message_t rep;
    const auto ok = sock.recv(rep, zmq::recv_flags::none);
    EXPECT_TRUE(ok.has_value());
    return ok.has_value() ? nlohmann::json::parse(rep.to_string(), nullptr, false) : nlohmann::json{};
}

// ============================================================================
// GROUP 1: UNIT TESTS
// ============================================================================

TEST(KabotControlAuthR3Test, Unit_CompatVsStrictPolicyAndDaemonBootAndInvalidTtl) {
    {
        ScopedEnvVar env(ControlAuthorityManager::kStrictEnvVar, "0");
        InMemR3Harness h("compat_default");
        const auto caps = h.Call("GET_CONTROLLER_CAPABILITIES");
        ASSERT_EQ(caps.value("type", ""), "CONTROLLER_CAPABILITIES");
        const auto& ca = caps["payload"]["capabilities"]["control_authority"];
        EXPECT_EQ(ca.value("role_model", ""), "DAEMON_GLOBAL_ROLE");
        EXPECT_FALSE(ca.value("exclusive_mastership_enforced", true));
        EXPECT_TRUE(ca.value("studio_allowlist_server_enforced", false));
        EXPECT_TRUE(ca.value("mastership_lease_supported", false));
        EXPECT_FALSE(ca.value("mastership_strict_mode", true));
        EXPECT_FALSE(ca.value("mastership_active", true));
        EXPECT_TRUE(ca.value("hardware_safety_owned", false));

        // Legacy ipc/1.1 HMI works unmodified in compat idle mode.
        EXPECT_EQ(h.Call("SELECT_ROBOT_MODEL", {{"model_id", "robot_package_e2_valid"}}, "leg", "", "", "", kIpcSchemaV11).value("type", ""), "SELECT_ROBOT_MODEL_ACK");
        EXPECT_EQ(h.Call("START_HOMING", nlohmann::json::object(), "leg", "", "", "", kIpcSchemaV11).value("type", ""), "HOMING_STATE");
        ASSERT_EQ(h.runner.RunUntilSettled(20000ULL), MotionStatus::OK);
        EXPECT_EQ(h.Call("SET_SPEED_OVERRIDE", {{"override_pct", 0.5}}, "leg", "", "", "", kIpcSchemaV11).value("type", ""), "SPEED_OVERRIDE_ACK");
    }
    {
        ScopedEnvVar env(ControlAuthorityManager::kStrictEnvVar, "1");
        EXPECT_TRUE(ControlAuthorityManager::IsStrictEnvEnabled());
        InMemR3Harness h("strict_env");
        const auto st = h.Call("GET_CONTROL_AUTHORITY_STATE");
        ASSERT_EQ(st.value("type", ""), "CONTROL_AUTHORITY_STATE");
        EXPECT_EQ(st["payload"].value("policy_mode", ""), "STRICT_MASTERSHIP_REQUIRED");
        EXPECT_TRUE(st["payload"].value("exclusive_mastership_enforced", false));
        EXPECT_TRUE(st["payload"].value("mastership_strict_mode", false));
        EXPECT_EQ(st["payload"].value("role_model", ""), "LEASE_SCOPED_ROLE");

        // Unauthenticated mutators blocked from cycle 0; read-only & emergency stops still work.
        const auto deny_sel = h.Call("SELECT_ROBOT_MODEL", {{"model_id", "robot_package_e2_valid"}});
        EXPECT_EQ(deny_sel.value("type", ""), "ERROR");
        EXPECT_EQ(deny_sel["payload"].value("error_code", ""), "CONTROL_AUTHORITY_DENIED");
        EXPECT_EQ(h.Call("PING").value("type", ""), "PONG");
        EXPECT_EQ(h.Call("HELLO").value("type", ""), "HELLO_ACK");
        EXPECT_EQ(h.Call("GET_STATUS").value("type", ""), "STATUS");
    }

    // ControllerDaemonHost validates mastership_ttl_ms bounds and boots --initial-model cleanly with require_mastership=true.
    const auto base = MakeScratch("daemon_strict_cfg");
    {
        ControllerDaemonConfig bad{};
        bad.rep_endpoint = "tcp://127.0.0.1:0"; bad.pub_endpoint = "tcp://127.0.0.1:0";
        bad.packages_dir = base / "pkgs"; bad.jobs_dir = base / "jobs"; bad.tools_dir = base / "tools";
        bad.mastership_ttl_ms = 249u;
        ControllerDaemonHost h_bad(bad);
        EXPECT_EQ(h_bad.StartAsync(), DaemonStatus::INVALID_CONFIG);
        bad.mastership_ttl_ms = 10001u;
        ControllerDaemonHost h_bad2(bad);
        EXPECT_EQ(h_bad2.StartAsync(), DaemonStatus::INVALID_CONFIG);
    }
    {
        ControllerDaemonConfig cfg{};
        cfg.rep_endpoint = "tcp://127.0.0.1:0"; cfg.pub_endpoint = "tcp://127.0.0.1:0";
        cfg.packages_dir = base / "pkgs"; cfg.jobs_dir = base / "jobs"; cfg.tools_dir = base / "tools";
        cfg.initial_model_id = "robot_package_e2_valid";
        cfg.require_mastership = true;
        cfg.mastership_ttl_ms = 1500u;
        cfg.cycle_sleep_us = 250u;
        ControllerDaemonHost host(std::move(cfg));
        ASSERT_EQ(host.StartAsync(), DaemonStatus::OK);
        zmq::context_t zctx(1); zmq::socket_t req(zctx, zmq::socket_type::req);
        req.set(zmq::sockopt::linger, 0); req.set(zmq::sockopt::rcvtimeo, 2500); req.connect(host.BoundRepEndpoint());
        const auto st = SendZmq(req, BuildReqJson(kIpcSchemaV12, "GET_STATUS", "s1", 1));
        ASSERT_EQ(st.value("type", ""), "STATUS");
        EXPECT_TRUE(st["payload"].value("configured", false));
        const auto deny = SendZmq(req, BuildReqJson(kIpcSchemaV12, "SET_SPEED_OVERRIDE", "s2", 2, {{"override_pct", 0.4}}));
        EXPECT_EQ(deny.value("type", ""), "ERROR");
        EXPECT_EQ(deny["payload"].value("error_code", ""), "CONTROL_AUTHORITY_DENIED");
        req.close();
        ASSERT_EQ(host.Stop(), DaemonStatus::OK);
    }
    std::error_code ec; std::filesystem::remove_all(base, ec);
}

TEST(KabotControlAuthR3Test, Unit_MastershipLifecycleCsprngTtlBoundsRoleResetAndZeroLeak) {
    g_test_clock_ns.store(50000000000ULL, std::memory_order_relaxed);
    InMemR3Harness h("lease_life", true);
    h.disp.ControlAuthority().SetClockForTest(&TestClockNowNs);
    h.LoadAndHomeDefault();

    // TTL boundary validation (no silent clamp) & missing/invalid client_id.
    EXPECT_EQ(h.Call("ACQUIRE_CONTROL_MASTERSHIP", nlohmann::json::object())["payload"].value("error_code", ""), "INVALID_PAYLOAD");
    EXPECT_EQ(h.Call("ACQUIRE_CONTROL_MASTERSHIP", {{"client_id", "CON"}})["payload"].value("error_code", ""), "CONTROL_AUTHORITY_DENIED");
    for (const nlohmann::json bad_ttl : {nlohmann::json(0), nlohmann::json(-1), nlohmann::json(249), nlohmann::json(10001), nlohmann::json(500.5), nlohmann::json("2000")}) {
        const auto r = h.Call("ACQUIRE_CONTROL_MASTERSHIP", {{"client_id", "hmi_kuka_1"}, {"client_kind", "HMI_KUKA"}, {"lease_ttl_ms", bad_ttl}});
        EXPECT_EQ(r.value("type", ""), "ERROR") << bad_ttl.dump();
        EXPECT_EQ(r["payload"].value("error_code", ""), "INVALID_PAYLOAD") << bad_ttl.dump();
    }

    // 16 distinct 128-bit CSPRNG hex32 tokens + zero secret leakage across responses & disk audit logs.
    std::set<std::string> seen_tokens;
    std::vector<std::string> all_secrets{"kuka_admin", "kuka_expert"};
    for (int i = 0; i < 16; ++i) {
        const auto acq = h.Call("ACQUIRE_CONTROL_MASTERSHIP", {{"client_id", "hmi_kuka_1"}, {"client_kind", "HMI_KUKA"}, {"lease_ttl_ms", 250}});
        ASSERT_EQ(acq.value("type", ""), "CONTROL_MASTERSHIP_ACQUIRED");
        const std::string tok = acq["payload"].value("lease_token", "");
        ASSERT_EQ(tok.size(), 32u);
        for (char c : tok) EXPECT_TRUE((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f'));
        EXPECT_TRUE(seen_tokens.insert(tok).second);
        all_secrets.push_back(tok);
        const auto rel = h.Call("RELEASE_CONTROL_MASTERSHIP", nlohmann::json::object(), "hmi", "hmi_kuka_1", "HMI_KUKA", tok);
        ASSERT_EQ(rel.value("type", ""), "CONTROL_MASTERSHIP_RELEASED");
        EXPECT_EQ(rel.dump().find(tok), std::string::npos);
    }

    // Active lease lifecycle: acquire -> anti-hijack -> elevate role -> renew -> release cuts motion & resets role.
    const auto acq = h.Call("ACQUIRE_CONTROL_MASTERSHIP", {{"client_id", "hmi_1"}, {"client_kind", "HMI_PENDANT"}, {"lease_ttl_ms", 1000}});
    ASSERT_EQ(acq.value("type", ""), "CONTROL_MASTERSHIP_ACQUIRED");
    const std::string tok1 = acq["payload"].value("lease_token", "");
    all_secrets.push_back(tok1);
    const uint64_t ep1 = acq["payload"].value("lease_epoch", 0ULL);

    // Zero token leak in HELLO_ACK, CONTROLLER_CAPABILITIES, CONTROL_AUTHORITY_STATE, STATUS.
    for (const char* q : {"HELLO", "GET_CONTROLLER_CAPABILITIES", "GET_CONTROL_AUTHORITY_STATE", "GET_STATUS"}) {
        const auto r = h.Call(q);
        EXPECT_EQ(r.dump().find(tok1), std::string::npos) << q;
    }
    const auto caps_act = h.Call("GET_CONTROLLER_CAPABILITIES")["payload"]["capabilities"]["control_authority"];
    EXPECT_TRUE(caps_act.value("exclusive_mastership_enforced", false));
    EXPECT_TRUE(caps_act.value("mastership_active", false));
    EXPECT_EQ(caps_act.value("role_model", ""), "LEASE_SCOPED_ROLE");
    EXPECT_EQ(caps_act.value("mastership_client_id", ""), "hmi_1");
    EXPECT_EQ(caps_act.value("mastership_client_kind", ""), "HMI_PENDANT");
    EXPECT_EQ(caps_act.value("mastership_epoch", 0ULL), ep1);

    // Anti-hijack: second client AND same client_id without force cannot steal lease; non-master read-only HMI still works.
    EXPECT_EQ(h.Call("ACQUIRE_CONTROL_MASTERSHIP", {{"client_id", "hmi_2"}})["payload"].value("error_code", ""), "CONTROL_AUTHORITY_DENIED");
    EXPECT_EQ(h.Call("ACQUIRE_CONTROL_MASTERSHIP", {{"client_id", "hmi_1"}})["payload"].value("error_code", ""), "CONTROL_AUTHORITY_DENIED");
    EXPECT_EQ(h.Call("SET_SPEED_OVERRIDE", {{"override_pct", 0.3}}, "h2", "hmi_2", "HMI_COBOT")["payload"].value("error_code", ""), "CONTROL_AUTHORITY_DENIED");
    EXPECT_EQ(h.Call("SET_SPEED_OVERRIDE", {{"override_pct", 0.3}}, "h2", "hmi_2", "HMI_COBOT", tok1)["payload"].value("error_code", ""), "CONTROL_AUTHORITY_DENIED");
    EXPECT_EQ(h.Call("GET_IO_STATE", nlohmann::json::object(), "h2", "hmi_2", "HMI_COBOT").value("type", ""), "IO_STATE");
    EXPECT_EQ(h.Call("QUERY_LOGBOOK", nlohmann::json::object(), "h2", "hmi_2", "HMI_COBOT").value("type", ""), "LOGBOOK_ENTRIES");

    // Master elevates role, starts jog, renews at +800 ms, then releases -> motion cut + role reset to OPERATOR.
    ASSERT_EQ(h.Call("AUTH_SWITCH_USER_ROLE", {{"role", "EXPERT"}, {"passcode", "kuka_expert"}}, "h1", "hmi_1", "HMI_PENDANT", tok1).value("type", ""), "USER_ROLE_SWITCHED");
    ASSERT_EQ(h.Call("JOG_JOINT", {{"joint_idx", 0}, {"delta_rad", 0.15}, {"speed_scale", 0.2}}, "h1", "hmi_1", "HMI_PENDANT", tok1).value("type", ""), "JOG_JOINT_ACK");
    EXPECT_EQ(h.runner.State(), RunnerState::JOGGING);

    g_test_clock_ns.fetch_add(800000000ULL, std::memory_order_relaxed);
    const auto ren = h.Call("RENEW_CONTROL_MASTERSHIP", {{"lease_ttl_ms", 1500}}, "h1", "hmi_1", "HMI_PENDANT", tok1);
    ASSERT_EQ(ren.value("type", ""), "CONTROL_MASTERSHIP_RENEWED");
    EXPECT_EQ(ren.dump().find(tok1), std::string::npos);
    EXPECT_EQ(ren["payload"].value("lease_ttl_ms", 0u), 1500u);

    g_test_clock_ns.fetch_add(1200000000ULL, std::memory_order_relaxed);  // +2000ms since acquire, still alive due to renew!
    EXPECT_TRUE(h.Call("GET_CONTROL_AUTHORITY_STATE")["payload"].value("mastership_active", false));

    const auto rel = h.Call("RELEASE_CONTROL_MASTERSHIP", nlohmann::json::object(), "h1", "hmi_1", "HMI_PENDANT", tok1);
    ASSERT_EQ(rel.value("type", ""), "CONTROL_MASTERSHIP_RELEASED");
    EXPECT_EQ(rel["payload"].value("role_reset_to", ""), "OPERATOR");
    EXPECT_NE(h.runner.State(), RunnerState::JOGGING);
    EXPECT_EQ(h.ctx.NabotWeldMod()->UserRole(), ControllerUserRole::OPERATOR);
    EXPECT_EQ(h.Call("RENEW_CONTROL_MASTERSHIP", nlohmann::json::object(), "h1", "hmi_1", "HMI_PENDANT", tok1)["payload"].value("error_code", ""), "CONTROL_AUTHORITY_DENIED");

    ASSERT_EQ(h.logger.CloseSession(), dataplane::LogStatus::OK);
    AssertNoSecretInDirectory(h.base / "data", all_secrets);
}

TEST(KabotControlAuthR3Test, Unit_StudioAllowlistD2aStagingBusyMastershipAndSpoofGuards) {
    g_test_clock_ns.store(80000000000ULL, std::memory_order_relaxed);
    InMemR3Harness h("studio_d2a");
    h.disp.ControlAuthority().SetClockForTest(&TestClockNowNs);
    h.LoadAndHomeDefault();
    WriteStagedWeldJobFile(h, "r3_studio_job");

    // 1. All 10 Studio read-only commands allowed via explicit client_kind AND legacy "studio-" / "STUDIO-" correlation_id.
    for (const char* ro : {"PING", "HELLO", "GET_CONTROLLER_CAPABILITIES", "GET_CONTROL_AUTHORITY_STATE", "GET_STATUS",
                           "GET_JOINT_POSITIONS", "GET_ROBOT_CATALOG", "GET_ACTIVE_ROBOT", "GET_TOOL_LIST", "GET_STAGED_WELD_JOB"}) {
        EXPECT_NE(h.Call(ro, nlohmann::json::object(), "st", "studio_1", "STUDIO_READONLY").value("type", ""), "ERROR") << ro;
        EXPECT_NE(h.Call(ro, nlohmann::json::object(), "StUdIo").value("type", ""), "ERROR") << ro;
    }

    // 2. Non-Studio read-only queries & ALL mutators DENIED for Studio (both explicit & legacy "studio-" prefix).
    for (const char* blocked : {"GET_IO_STATE", "QUERY_LOGBOOK", "GET_VLA_STREAM_STATE", "JOG_JOINT", "JOG_CARTESIAN",
                                "START_JOB", "PAUSE_JOB", "RESUME_JOB", "START_HOMING", "WELD_ARC_START",
                                "SET_OPERATION_MODE", "SET_SPEED_OVERRIDE", "SET_DIGITAL_OUTPUT_SAFE",
                                "AUTH_SWITCH_USER_ROLE", "ACKNOWLEDGE_SAFETY_FAULT", "CREATE_CONTROLLER_BACKUP",
                                "RESTORE_CONTROLLER_BACKUP", "STEP_CIA402_DRIVE_STATE",
                                "ACQUIRE_CONTROL_MASTERSHIP", "RENEW_CONTROL_MASTERSHIP", "RELEASE_CONTROL_MASTERSHIP"}) {
        EXPECT_EQ(h.Call(blocked, nlohmann::json::object(), "st", "studio_1", "STUDIO_READONLY")["payload"].value("error_code", ""), "CONTROL_AUTHORITY_DENIED") << blocked;
        EXPECT_EQ(h.Call(blocked, nlohmann::json::object(), "studio")["payload"].value("error_code", ""), "CONTROL_AUTHORITY_DENIED") << blocked;
    }

    // 3. Spoofing & conflict guards fail closed.
    EXPECT_EQ(h.Call("GET_STATUS", nlohmann::json::object(), "studio", "spoof1", "HMI_PENDANT")["payload"].value("error_code", ""), "CONTROL_AUTHORITY_DENIED");
    EXPECT_EQ(h.Call("GET_STATUS", {{"client_kind", "STUDIO_READONLY"}}, "h1", "spoof2", "HMI_PENDANT")["payload"].value("error_code", ""), "CONTROL_AUTHORITY_DENIED");
    EXPECT_EQ(h.Call("GET_STATUS", {{"client_id", "other"}}, "h1", "hmi_1", "HMI_PENDANT")["payload"].value("error_code", ""), "CONTROL_AUTHORITY_DENIED");
    EXPECT_EQ(h.Call("GET_STATUS", nlohmann::json::object(), "h1", "rogue", "ROGUE_CLIENT")["payload"].value("error_code", ""), "CONTROL_AUTHORITY_DENIED");

    // 4. D2-A Staging matrix:
    // (a) No mastership + idle -> Studio can SELECT_ROBOT_MODEL, SET_WELD_RECIPE, IMPORT_WELD_JOB.
    EXPECT_EQ(h.Call("SELECT_ROBOT_MODEL", {{"model_id", "robot_package_e2_valid"}}, "studio").value("type", ""), "SELECT_ROBOT_MODEL_ACK");
    ASSERT_EQ(h.Call("START_HOMING").value("type", ""), "HOMING_STATE");
    ASSERT_EQ(h.runner.RunUntilSettled(20000ULL), MotionStatus::OK);
    EXPECT_EQ(h.Call("SET_WELD_RECIPE", {{"recipe_id", "st_r1"}, {"wire_feed_mm_min", 6000.0}, {"voltage_v", 21.0}, {"current_a", 180.0}, {"travel_speed_mm_s", 35.0}}, "studio").value("type", ""), "WELD_RECIPE_ACK");
    EXPECT_EQ(h.Call("IMPORT_WELD_JOB", {{"job_id", "r3_studio_job"}}, "studio").value("type", ""), "WELD_JOB_IMPORTED");

    // (b) ADR-015 / DA-08-04: HMI holds active mastership + idle -> Studio STAGE_PREPARE ALLOWED,
    //     active mutations (SET_WELD_RECIPE, IMPORT_WELD_JOB commit, SELECT_ROBOT_MODEL) BLOCKED!
    const auto acq = h.Call("ACQUIRE_CONTROL_MASTERSHIP", {{"client_id", "hmi_kuka"}, {"client_kind", "HMI_KUKA"}, {"lease_ttl_ms", 2000}});
    ASSERT_EQ(acq.value("type", ""), "CONTROL_MASTERSHIP_ACQUIRED");
    const std::string tok = acq["payload"].value("lease_token", "");
    EXPECT_NE(h.Call("STAGE_PREPARE", nlohmann::json::object(), "st", "studio_1", "STUDIO_READONLY")["payload"].value("error_code", ""), "CONTROL_AUTHORITY_DENIED");
    const auto deny_rec = h.Call("SET_WELD_RECIPE", {{"recipe_id", "st_r2"}, {"wire_feed_mm_min", 6200.0}, {"voltage_v", 21.5}, {"current_a", 185.0}, {"travel_speed_mm_s", 35.0}}, "st", "studio_1", "STUDIO_READONLY");
    EXPECT_EQ(deny_rec["payload"].value("error_code", ""), "CONTROL_AUTHORITY_DENIED");
    EXPECT_EQ(deny_rec["payload"].value("detail", ""), "CONTROL_AUTHORITY_MASTERSHIP_HELD");
    const auto deny_imp = h.Call("IMPORT_WELD_JOB", {{"job_id", "r3_studio_job"}}, "st", "studio_1", "STUDIO_READONLY");
    EXPECT_EQ(deny_imp["payload"].value("error_code", ""), "CONTROL_AUTHORITY_DENIED");
    EXPECT_EQ(deny_imp["payload"].value("detail", ""), "CONTROL_AUTHORITY_MASTERSHIP_HELD");
    const auto deny_sel = h.Call("SELECT_ROBOT_MODEL", {{"model_id", "robot_package_e2_valid"}}, "st", "studio_1", "STUDIO_READONLY");
    EXPECT_EQ(deny_sel.value("type", ""), "ERROR");
    EXPECT_EQ(deny_sel["payload"].value("error_code", ""), "CONTROL_AUTHORITY_DENIED");

    // (c) Cell BUSY (HMI jogging) -> Studio IMPORT_WELD_JOB & SET_WELD_RECIPE BLOCKED with BUSY!
    ASSERT_EQ(h.Call("JOG_JOINT", {{"joint_idx", 0}, {"delta_rad", 0.12}, {"speed_scale", 0.2}}, "h1", "hmi_kuka", "HMI_KUKA", tok).value("type", ""), "JOG_JOINT_ACK");
    EXPECT_EQ(h.Call("SET_WELD_RECIPE", {{"recipe_id", "st_r3"}, {"wire_feed_mm_min", 6000.0}, {"voltage_v", 21.0}, {"current_a", 180.0}, {"travel_speed_mm_s", 35.0}}, "studio")["payload"].value("error_code", ""), "BUSY");
    EXPECT_EQ(h.Call("IMPORT_WELD_JOB", {{"job_id", "r3_studio_job"}}, "studio")["payload"].value("error_code", ""), "BUSY");

    // (d) DIAGNOSTIC_READONLY denied even for staging when idle.
    ASSERT_EQ(h.Call("JOG_STOP", nlohmann::json::object(), "diag", "d1", "DIAGNOSTIC_READONLY").value("type", ""), "JOG_STOP_ACK");
    ASSERT_EQ(h.runner.RunUntilSettled(20000ULL), MotionStatus::OK);
    EXPECT_EQ(h.Call("GET_STATUS", nlohmann::json::object(), "diag", "d1", "DIAGNOSTIC_READONLY").value("type", ""), "STATUS");
    EXPECT_EQ(h.Call("SET_WELD_RECIPE", {{"recipe_id", "d_r"}, {"wire_feed_mm_min", 6000.0}, {"voltage_v", 21.0}, {"current_a", 180.0}, {"travel_speed_mm_s", 35.0}}, "diag", "d1", "DIAGNOSTIC_READONLY")["payload"].value("error_code", ""), "CONTROL_AUTHORITY_DENIED");
}

TEST(KabotControlAuthR3Test, Unit_EmergencyStopUnconditionalAndSafetyOverridePrecedence) {
    g_test_clock_ns.store(90000000000ULL, std::memory_order_relaxed);
    InMemR3Harness h("estop_prec");
    h.disp.ControlAuthority().SetClockForTest(&TestClockNowNs);
    h.LoadAndHomeDefault();
    h.disp.SetControlAuthorityPolicy({ControlAuthorityPolicyMode::STRICT_MASTERSHIP_REQUIRED, 2000u});

    const auto acq = h.Call("ACQUIRE_CONTROL_MASTERSHIP", {{"client_id", "hmi_master"}, {"client_kind", "HMI_KUKA"}, {"lease_ttl_ms", 2000}});
    ASSERT_EQ(acq.value("type", ""), "CONTROL_MASTERSHIP_ACQUIRED");
    const std::string tok = acq["payload"].value("lease_token", "");

    // Safety override attempts ALWAYS fail with FORBIDDEN_SAFETY_OVERRIDE before authority/Studio checks.
    for (const char* ov : {"ESTOP_CLEAR", "BYPASS_SHIELD", "OVERRIDE_SAFETY", "CLEAR_FAULT"}) {
        EXPECT_EQ(h.Call(ov, nlohmann::json::object(), "h1", "hmi_master", "HMI_KUKA", tok)["payload"].value("error_code", ""), "FORBIDDEN_SAFETY_OVERRIDE") << ov;
        EXPECT_EQ(h.Call(ov, nlohmann::json::object(), "studio", "s1", "STUDIO_READONLY")["payload"].value("error_code", ""), "FORBIDDEN_SAFETY_OVERRIDE") << ov;
    }

    // All 6 emergency-stop commands NEVER blocked by mastership, Studio, Diagnostic, bogus token, or unknown client_kind.
    struct Caller { const char* cid; const char* id; const char* kind; const char* tok; };
    const std::array<Caller, 5> callers{{
        {"h2", "hmi_other", "HMI_COBOT", ""},
        {"h2", "hmi_other", "HMI_COBOT", "deadbeefdeadbeefdeadbeefdeadbeef"},
        {"studio", "studio_pc", "STUDIO_READONLY", ""},
        {"diag", "diag_1", "DIAGNOSTIC_READONLY", ""},
        {"unk", "x1", "UNKNOWN_KIND", "bad"}
    }};
    for (const auto& c : callers) {
        ASSERT_EQ(h.Call("JOG_JOINT", {{"joint_idx", 0}, {"delta_rad", 0.05}, {"speed_scale", 0.2}}, "h1", "hmi_master", "HMI_KUKA", tok).value("type", ""), "JOG_JOINT_ACK");
        EXPECT_EQ(h.Call("JOG_STOP", nlohmann::json::object(), c.cid, c.id, c.kind, c.tok).value("type", ""), "JOG_STOP_ACK");
        ASSERT_EQ(h.runner.RunUntilSettled(20000ULL), MotionStatus::OK);
        EXPECT_NE(h.Call("STOP_JOB", nlohmann::json::object(), c.cid, c.id, c.kind, c.tok)["payload"].value("error_code", ""), "CONTROL_AUTHORITY_DENIED");
        EXPECT_EQ(h.Call("STOP_HOMING", nlohmann::json::object(), c.cid, c.id, c.kind, c.tok).value("type", ""), "HOMING_STATE");
        EXPECT_NE(h.Call("WELD_ARC_STOP", nlohmann::json::object(), c.cid, c.id, c.kind, c.tok)["payload"].value("error_code", ""), "CONTROL_AUTHORITY_DENIED");
        EXPECT_NE(h.Call("DISARM_VLA_STREAM", nlohmann::json::object(), c.cid, c.id, c.kind, c.tok)["payload"].value("error_code", ""), "CONTROL_AUTHORITY_DENIED");
        EXPECT_EQ(h.Call("JOG_KEEPALIVE", {{"deadman_held", false}}, c.cid, c.id, c.kind, c.tok).value("type", ""), "JOG_KEEPALIVE_ACK");
    }

    // JOG_KEEPALIVE with deadman_held=true, omitted, or malformed MUST still be blocked for Studio and non-master HMI!
    for (const nlohmann::json pl : {nlohmann::json{{"deadman_held", true}}, nlohmann::json::object(), nlohmann::json{{"deadman_held", "false"}}}) {
        EXPECT_EQ(h.Call("JOG_KEEPALIVE", pl, "studio", "s1", "STUDIO_READONLY")["payload"].value("error_code", ""), "CONTROL_AUTHORITY_DENIED");
        EXPECT_EQ(h.Call("JOG_KEEPALIVE", pl, "h2", "hmi_other", "HMI_COBOT")["payload"].value("error_code", ""), "CONTROL_AUTHORITY_DENIED");
    }
}

TEST(KabotControlAuthR3Test, Unit_ForceTakeoverAdminAuthMotionCutRoleResetAndStrictAuthConfig) {
    g_test_clock_ns.store(120000000000ULL, std::memory_order_relaxed);
    InMemR3Harness h("force_takeover", true);
    h.disp.ControlAuthority().SetClockForTest(&TestClockNowNs);
    h.LoadAndHomeDefault();

    const auto acq1 = h.Call("ACQUIRE_CONTROL_MASTERSHIP", {{"client_id", "hmi_1"}, {"client_kind", "HMI_KUKA"}, {"lease_ttl_ms", 2000}});
    ASSERT_EQ(acq1.value("type", ""), "CONTROL_MASTERSHIP_ACQUIRED");
    const std::string tok1 = acq1["payload"].value("lease_token", "");
    ASSERT_EQ(h.Call("CREATE_CONTROLLER_BACKUP", {{"backup_id", "bk_r3"}}, "h1", "hmi_1", "HMI_KUKA", tok1).value("type", ""), "CONTROLLER_BACKUP_CREATED");
    ASSERT_EQ(h.Call("AUTH_SWITCH_USER_ROLE", {{"role", "EXPERT"}, {"passcode", "kuka_expert"}}, "h1", "hmi_1", "HMI_KUKA", tok1).value("type", ""), "USER_ROLE_SWITCHED");
    ASSERT_EQ(h.Call("JOG_JOINT", {{"joint_idx", 0}, {"delta_rad", 0.15}, {"speed_scale", 0.2}}, "h1", "hmi_1", "HMI_KUKA", tok1).value("type", ""), "JOG_JOINT_ACK");
    ASSERT_EQ(h.runner.State(), RunnerState::JOGGING);

    // Studio DENIED force takeover even with valid ADMIN passcode (checked before passcode verify!).
    EXPECT_EQ(h.Call("ACQUIRE_CONTROL_MASTERSHIP", {{"client_id", "studio_1"}, {"client_kind", "STUDIO_READONLY"}, {"force", true}, {"admin_passcode", "kuka_admin"}})["payload"].value("error_code", ""), "CONTROL_AUTHORITY_DENIED");
    // HMI-2 DENIED force takeover with missing or wrong passcode -> HMI-1 remains active!
    EXPECT_EQ(h.Call("ACQUIRE_CONTROL_MASTERSHIP", {{"client_id", "hmi_2"}, {"force", true}})["payload"].value("error_code", ""), "CONTROL_AUTHORITY_DENIED");
    EXPECT_EQ(h.Call("ACQUIRE_CONTROL_MASTERSHIP", {{"client_id", "hmi_2"}, {"force", true}, {"admin_passcode", "wrong_pw"}})["payload"].value("error_code", ""), "CONTROL_AUTHORITY_DENIED");
    EXPECT_EQ(h.Call("GET_CONTROL_AUTHORITY_STATE")["payload"].value("mastership_client_id", ""), "hmi_1");

    // HMI-2 force takeover with valid ADMIN passcode -> cuts motion, resets role to OPERATOR, invalidates tok1!
    const auto acq2 = h.Call("ACQUIRE_CONTROL_MASTERSHIP", {{"client_id", "hmi_2"}, {"client_kind", "HMI_COBOT"}, {"force", true}, {"admin_passcode", "kuka_admin"}, {"lease_ttl_ms", 1500}});
    ASSERT_EQ(acq2.value("type", ""), "CONTROL_MASTERSHIP_ACQUIRED");
    EXPECT_TRUE(acq2["payload"].value("force_takeover", false));
    EXPECT_EQ(acq2["payload"].value("previous_client_id", ""), "hmi_1");
    const std::string tok2 = acq2["payload"].value("lease_token", "");
    EXPECT_NE(tok2, tok1);
    EXPECT_NE(h.runner.State(), RunnerState::JOGGING);
    ASSERT_EQ(h.runner.RunUntilSettled(20000ULL), MotionStatus::OK);
    EXPECT_EQ(h.ctx.NabotWeldMod()->UserRole(), ControllerUserRole::OPERATOR);
    EXPECT_EQ(h.Call("RESTORE_CONTROLLER_BACKUP", {{"backup_id", "bk_r3"}}, "h2", "hmi_2", "HMI_COBOT", tok2)["payload"].value("error_code", ""), "MODE_FORBIDDEN");
    EXPECT_EQ(h.Call("SET_SPEED_OVERRIDE", {{"override_pct", 0.5}}, "h1", "hmi_1", "HMI_KUKA", tok1)["payload"].value("error_code", ""), "CONTROL_AUTHORITY_DENIED");
    EXPECT_EQ(h.Call("SET_SPEED_OVERRIDE", {{"override_pct", 0.5}}, "h2", "hmi_2", "HMI_COBOT", tok2).value("type", ""), "SPEED_OVERRIDE_ACK");

    // Strict configured auth store: force takeover MUST fail closed with PREFLIGHT_FAILED when auth_roles.json is missing.
    h.ctx.NabotWeldMod()->AuthStore().SetRequireConfiguredAuth(true);
    const auto cfg_req = h.Call("ACQUIRE_CONTROL_MASTERSHIP", {{"client_id", "hmi_3"}, {"force", true}, {"admin_passcode", "kuka_admin"}});
    EXPECT_EQ(cfg_req.value("type", ""), "ERROR");
    EXPECT_EQ(cfg_req["payload"].value("error_code", ""), "PREFLIGHT_FAILED");

    ASSERT_EQ(h.logger.CloseSession(), dataplane::LogStatus::OK);
    AssertNoSecretInDirectory(h.base / "data", {tok1, tok2, "kuka_admin", "kuka_expert"});
}

// ============================================================================
// GROUP 2: PROPERTY TEST (600 deterministic state-machine transitions)
// ============================================================================

TEST(KabotControlAuthR3Test, Property_StateMachineInvariants600Transitions) {
    g_test_clock_ns.store(200000000000ULL, std::memory_order_relaxed);
    InMemR3Harness h("prop_600");
    h.disp.ControlAuthority().SetClockForTest(&TestClockNowNs);
    h.LoadAndHomeDefault();
    h.disp.SetControlAuthorityPolicy({ControlAuthorityPolicyMode::STRICT_MASTERSHIP_REQUIRED, 1000u});

    std::mt19937_64 rng(0xC0A7A071ULL);
    bool exp_active = false;
    std::string exp_client, exp_tok;
    uint64_t exp_expires_ns = 0ULL;
    uint64_t last_epoch = 0ULL;
    std::vector<std::string> issued_tokens;

    const std::array<std::pair<const char*, const char*>, 4> actors{{
        {"hmi_a", "HMI_KUKA"}, {"hmi_b", "HMI_COBOT"}, {"studio_pc", "STUDIO_READONLY"}, {"diag_1", "DIAGNOSTIC_READONLY"}
    }};

    for (int step = 0; step < 600; ++step) {
        const uint64_t dt_ms = 50ULL + (rng() % 550ULL);
        g_test_clock_ns.fetch_add(dt_ms * 1000000ULL, std::memory_order_relaxed);
        const uint64_t now_ns = g_test_clock_ns.load(std::memory_order_relaxed);
        const bool should_expire = exp_active && (now_ns >= exp_expires_ns);
        if (should_expire) { exp_active = false; exp_client.clear(); exp_tok.clear(); exp_expires_ns = 0ULL; }

        const auto& actor = actors[static_cast<std::size_t>(rng() % actors.size())];
        const bool is_hmi = (std::string(actor.second) == "HMI_KUKA" || std::string(actor.second) == "HMI_COBOT");
        const bool is_master = exp_active && (exp_client == actor.first);
        const std::string use_tok = (is_master && (rng() % 5 != 0)) ? exp_tok : (rng() % 2 == 0 ? "" : "00112233445566778899aabbccddeeff");
        const int op = static_cast<int>(rng() % 8);
        nlohmann::json rep;
        bool expect_secret_in_reply = false;

        if (op == 0) {  // ACQUIRE (normal)
            const uint32_t ttl = 250u + static_cast<uint32_t>(rng() % 1500u);
            rep = h.Call("ACQUIRE_CONTROL_MASTERSHIP", {{"client_id", actor.first}, {"client_kind", actor.second}, {"lease_ttl_ms", ttl}});
            if (is_hmi && !exp_active) {
                ASSERT_EQ(rep.value("type", ""), "CONTROL_MASTERSHIP_ACQUIRED") << step;
                exp_active = true; exp_client = actor.first; exp_tok = rep["payload"].value("lease_token", "");
                exp_expires_ns = now_ns + static_cast<uint64_t>(ttl) * 1000000ULL;
                issued_tokens.push_back(exp_tok); expect_secret_in_reply = true;
            } else {
                EXPECT_EQ(rep["payload"].value("error_code", ""), "CONTROL_AUTHORITY_DENIED") << step;
            }
        } else if (op == 1) {  // ACQUIRE (force takeover)
            const bool good_pw = (rng() % 2 == 0);
            const uint32_t ttl = 300u + static_cast<uint32_t>(rng() % 1200u);
            rep = h.Call("ACQUIRE_CONTROL_MASTERSHIP", {{"client_id", actor.first}, {"client_kind", actor.second}, {"force", true}, {"admin_passcode", good_pw ? "kuka_admin" : "bad"}, {"lease_ttl_ms", ttl}});
            if (is_hmi && good_pw) {
                ASSERT_EQ(rep.value("type", ""), "CONTROL_MASTERSHIP_ACQUIRED") << step;
                exp_active = true; exp_client = actor.first; exp_tok = rep["payload"].value("lease_token", "");
                exp_expires_ns = now_ns + static_cast<uint64_t>(ttl) * 1000000ULL;
                issued_tokens.push_back(exp_tok); expect_secret_in_reply = true;
                EXPECT_EQ(h.ctx.NabotWeldMod()->UserRole(), ControllerUserRole::OPERATOR);
            } else {
                EXPECT_EQ(rep["payload"].value("error_code", ""), "CONTROL_AUTHORITY_DENIED") << step;
            }
        } else if (op == 2) {  // RENEW
            const uint32_t ttl = 250u + static_cast<uint32_t>(rng() % 1500u);
            rep = h.Call("RENEW_CONTROL_MASTERSHIP", {{"lease_ttl_ms", ttl}}, "rn", actor.first, actor.second, use_tok);
            if (is_hmi && is_master && use_tok == exp_tok) {
                ASSERT_EQ(rep.value("type", ""), "CONTROL_MASTERSHIP_RENEWED") << step;
                exp_expires_ns = now_ns + static_cast<uint64_t>(ttl) * 1000000ULL;
            } else {
                EXPECT_EQ(rep["payload"].value("error_code", ""), "CONTROL_AUTHORITY_DENIED") << step;
            }
        } else if (op == 3) {  // RELEASE
            rep = h.Call("RELEASE_CONTROL_MASTERSHIP", nlohmann::json::object(), "rl", actor.first, actor.second, use_tok);
            if (is_hmi && is_master && use_tok == exp_tok) {
                ASSERT_EQ(rep.value("type", ""), "CONTROL_MASTERSHIP_RELEASED") << step;
                exp_active = false; exp_client.clear(); exp_tok.clear(); exp_expires_ns = 0ULL;
                EXPECT_EQ(h.ctx.NabotWeldMod()->UserRole(), ControllerUserRole::OPERATOR);
            } else {
                EXPECT_EQ(rep["payload"].value("error_code", ""), "CONTROL_AUTHORITY_DENIED") << step;
            }
        } else if (op == 4) {  // Mutator: SET_SPEED_OVERRIDE
            rep = h.Call("SET_SPEED_OVERRIDE", {{"override_pct", 0.5}}, "mt", actor.first, actor.second, use_tok);
            if (is_hmi && is_master && use_tok == exp_tok) EXPECT_EQ(rep.value("type", ""), "SPEED_OVERRIDE_ACK") << step;
            else EXPECT_EQ(rep["payload"].value("error_code", ""), "CONTROL_AUTHORITY_DENIED") << step;
        } else if (op == 5) {  // Role switch to EXPERT
            rep = h.Call("AUTH_SWITCH_USER_ROLE", {{"role", "EXPERT"}, {"passcode", "kuka_expert"}}, "sw", actor.first, actor.second, use_tok);
            if (is_hmi && is_master && use_tok == exp_tok) EXPECT_EQ(rep.value("type", ""), "USER_ROLE_SWITCHED") << step;
            else EXPECT_EQ(rep["payload"].value("error_code", ""), "CONTROL_AUTHORITY_DENIED") << step;
        } else if (op == 6) {  // Emergency stop (ALWAYS allowed)
            rep = h.Call("JOG_STOP", nlohmann::json::object(), "es", actor.first, actor.second, use_tok);
            EXPECT_EQ(rep.value("type", ""), "JOG_STOP_ACK") << step;
        } else {  // Read-only state check
            rep = h.Call("GET_CONTROL_AUTHORITY_STATE", nlohmann::json::object(), "ro", actor.first, actor.second, use_tok);
            EXPECT_EQ(rep.value("type", ""), "CONTROL_AUTHORITY_STATE") << step;
        }

        if (should_expire) EXPECT_EQ(h.ctx.NabotWeldMod()->UserRole(), ControllerUserRole::OPERATOR);

        const std::string rep_s = rep.dump();
        EXPECT_EQ(rep_s.find("kuka_admin"), std::string::npos);
        if (!expect_secret_in_reply) {
            for (const auto& t : issued_tokens) EXPECT_EQ(rep_s.find(t), std::string::npos) << "Token leaked at step " << step;
        }

        const auto st = h.Call("GET_CONTROL_AUTHORITY_STATE")["payload"];
        EXPECT_EQ(st.value("mastership_active", !exp_active), exp_active) << step;
        EXPECT_EQ(st.value("mastership_client_id", ""), exp_client) << step;
        EXPECT_TRUE(st.value("hardware_safety_owned", false));
        EXPECT_TRUE(st.value("studio_allowlist_server_enforced", false));
        const uint64_t cur_ep = st.value("mastership_epoch", 0ULL);
        EXPECT_GE(cur_ep, last_epoch);
        last_epoch = cur_ep;
    }
}

// ============================================================================
// GROUP 3: FUZZ TEST (>= 10,000 deterministic mutated requests)
// ============================================================================

TEST(KabotControlAuthR3Test, Fuzz_10000MutatedRequestsFailClosedZeroCrash) {
    g_test_clock_ns.store(300000000000ULL, std::memory_order_relaxed);
    InMemR3Harness h("fuzz_10k");
    h.disp.ControlAuthority().SetClockForTest(&TestClockNowNs);
    h.LoadAndHomeDefault();
    h.disp.SetControlAuthorityPolicy({ControlAuthorityPolicyMode::STRICT_MASTERSHIP_REQUIRED, 10000u});

    const auto acq = h.Call("ACQUIRE_CONTROL_MASTERSHIP", {{"client_id", "hmi_master"}, {"client_kind", "HMI_KUKA"}, {"lease_ttl_ms", 10000}});
    ASSERT_EQ(acq.value("type", ""), "CONTROL_MASTERSHIP_ACQUIRED");
    const std::string valid_tok = acq["payload"].value("lease_token", "");

    std::mt19937_64 rng(0xF02210000ULL);
    int unauthorized_mutator_accepts = 0;
    const std::array<const char*, 8> mut_cmds{
        "SET_SPEED_OVERRIDE", "JOG_JOINT", "START_JOB", "SET_OPERATION_MODE",
        "AUTH_SWITCH_USER_ROLE", "SELECT_ROBOT_MODEL", "RESTORE_CONTROLLER_BACKUP", "UNKNOWN_MUTATOR_XYZ"
    };

    for (int i = 0; i < 10000; ++i) {
        std::string raw;
        const int mode = i % 10;
        if (mode == 0) {  // 1-bit flipped token
            std::string bad_tok = valid_tok;
            const std::size_t idx = static_cast<std::size_t>(rng() % 32u);
            bad_tok[idx] = (bad_tok[idx] == 'a') ? 'b' : 'a';
            raw = BuildReqJson(kIpcSchemaV12, mut_cmds[static_cast<std::size_t>(i % 8)], "fz-" + std::to_string(i), i + 1,
                               {{"override_pct", 0.5}}, "hmi_master", "HMI_KUKA", bad_tok).dump();
        } else if (mode == 1) {  // Conflicting top-level vs payload client_kind
            raw = BuildReqJson(kIpcSchemaV12, mut_cmds[static_cast<std::size_t>(i % 8)], "fz-" + std::to_string(i), i + 1,
                               {{"client_kind", "STUDIO_READONLY"}, {"override_pct", 0.5}}, "hmi_master", "HMI_KUKA", valid_tok).dump();
        } else if (mode == 2) {  // studio- prefix spoofing with HMI kind
            raw = BuildReqJson(kIpcSchemaV12, mut_cmds[static_cast<std::size_t>(i % 8)], "StUdIo-" + std::to_string(i), i + 1,
                               {{"override_pct", 0.5}}, "hmi_master", "HMI_KUKA", valid_tok).dump();
        } else if (mode == 3) {  // Malformed non-string identity types
            nlohmann::json j = {{"schema_version", kIpcSchemaV12}, {"type", "SET_SPEED_OVERRIDE"}, {"correlation_id", "fz-" + std::to_string(i)},
                                {"ts_ms", i + 1}, {"client_id", i}, {"client_kind", true}, {"mastership_token", nlohmann::json::array({1, 2})},
                                {"payload", {{"override_pct", 0.5}}}};
            raw = j.dump();
        } else if (mode == 4) {  // Control chars / DOS names / oversized token
            const std::string nasty = (i % 3 == 0) ? "CON" : ((i % 3 == 1) ? std::string(140u, 'a') : "bad\x01id");
            raw = BuildReqJson(kIpcSchemaV12, "ACQUIRE_CONTROL_MASTERSHIP", "fz-" + std::to_string(i), i + 1,
                               {{"client_id", nasty}, {"lease_ttl_ms", (i % 2 == 0) ? -5 : 99999}}).dump();
        } else if (mode == 5) {  // Malformed JOG_KEEPALIVE deadman_held
            raw = BuildReqJson(kIpcSchemaV12, "JOG_KEEPALIVE", "studio-" + std::to_string(i), i + 1,
                               {{"deadman_held", (i % 3 == 0) ? nlohmann::json("false") : ((i % 3 == 1) ? nlohmann::json(0) : nlohmann::json(true))}}).dump();
        } else if (mode == 6) {  // Corrupted / truncated JSON
            raw = "{\"schema_version\":\"ipc/1.2\",\"type\":\"JOG_JOINT\",\"ts_ms\":" + std::to_string(i);
        } else if (mode == 7) {  // Studio force takeover attempts
            raw = BuildReqJson(kIpcSchemaV12, "ACQUIRE_CONTROL_MASTERSHIP", "studio-" + std::to_string(i), i + 1,
                               {{"client_id", "st"}, {"force", true}, {"admin_passcode", "kuka_admin"}}).dump();
        } else if (mode == 8) {  // Wrong client_id with stolen valid_tok
            raw = BuildReqJson(kIpcSchemaV12, "SET_SPEED_OVERRIDE", "fz-" + std::to_string(i), i + 1,
                               {{"override_pct", 0.4}}, "hmi_attacker", "HMI_COBOT", valid_tok).dump();
        } else {  // Malformed force / admin_passcode types
            raw = BuildReqJson(kIpcSchemaV12, "ACQUIRE_CONTROL_MASTERSHIP", "fz-" + std::to_string(i), i + 1,
                               {{"client_id", "hmi_x"}, {"force", "true"}, {"admin_passcode", 12345}}).dump();
        }

        const std::string rep_s = h.disp.HandleRawRequest(raw);
        const auto rep = nlohmann::json::parse(rep_s, nullptr, false);
        ASSERT_FALSE(rep.is_discarded()) << "Malformed reply at fuzz iter " << i;
        if (rep.value("type", "") != "ERROR") ++unauthorized_mutator_accepts;
        EXPECT_EQ(rep_s.find(valid_tok), std::string::npos);
    }

    EXPECT_EQ(unauthorized_mutator_accepts, 0);
    // Active master lease remains completely intact after 10,000 fuzz attacks!
    const auto st = h.Call("GET_CONTROL_AUTHORITY_STATE")["payload"];
    EXPECT_TRUE(st.value("mastership_active", false));
    EXPECT_EQ(st.value("mastership_client_id", ""), "hmi_master");
    EXPECT_EQ(h.Call("SET_SPEED_OVERRIDE", {{"override_pct", 0.5}}, "ok", "hmi_master", "HMI_KUKA", valid_tok).value("type", ""), "SPEED_OVERRIDE_ACK");
}

// ============================================================================
// GROUP 4: TIMING & LIVE ZMQ 2-CLIENT + STUDIO TEST
// ============================================================================

TEST(KabotControlAuthR3Test, Timing_PreCheckLatencyAndLiveZmqExpiryAndEmergencyStop) {
    // Part A: 50,000-sample micro-benchmark of ControlAuthorityManager::PreCheckAndHandle.
    {
        g_test_clock_ns.store(400000000000ULL, std::memory_order_relaxed);
        ControlAuthorityManager mgr;
        mgr.SetClockForTest(&TestClockNowNs);
        mgr.SetPolicy({ControlAuthorityPolicyMode::STRICT_MASTERSHIP_REQUIRED, 10000u});
        const ControlAuthorityContext empty_ctx{};
        IpcEnvelope resp{}; IpcErrorCode err = IpcErrorCode::NONE;
        const IpcEnvelope acq_req{kIpcSchemaV12, "ACQUIRE_CONTROL_MASTERSHIP", "bm-acq", 1,
                                  {{"client_id", "hmi_bm"}, {"client_kind", "HMI_KUKA"}, {"lease_ttl_ms", 10000}}};
        ASSERT_TRUE(mgr.PreCheckAndHandle(acq_req, empty_ctx, 1, resp, err));
        ASSERT_EQ(err, IpcErrorCode::NONE);
        const std::string tok = resp.payload.value("lease_token", "");

        const IpcEnvelope ok_mut{kIpcSchemaV12, "SET_SPEED_OVERRIDE", "bm-ok", 2, {{"override_pct", 0.5}}, "hmi_bm", "HMI_KUKA", tok};
        const IpcEnvelope deny_mut{kIpcSchemaV12, "JOG_JOINT", "bm-deny", 3, {{"joint_idx", 0}}, "hmi_2", "HMI_COBOT", ""};
        const IpcEnvelope estop_req{kIpcSchemaV12, "JOG_STOP", "studio-bm", 4, nlohmann::json::object(), "st", "STUDIO_READONLY", ""};
        const IpcEnvelope studio_ro{kIpcSchemaV12, "GET_STATUS", "studio-ro", 5, nlohmann::json::object(), "st", "STUDIO_READONLY", ""};

        constexpr int kSamples = 50000;
        std::vector<double> lat_us;
        lat_us.reserve(kSamples);
        for (int i = 0; i < kSamples; ++i) {
            const IpcEnvelope& r = (i % 4 == 0) ? ok_mut : ((i % 4 == 1) ? deny_mut : ((i % 4 == 2) ? estop_req : studio_ro));
            const auto t0 = std::chrono::steady_clock::now();
            (void)mgr.PreCheckAndHandle(r, empty_ctx, 10 + i, resp, err);
            const auto t1 = std::chrono::steady_clock::now();
            lat_us.push_back(std::chrono::duration<double, std::micro>(t1 - t0).count());
        }
        std::sort(lat_us.begin(), lat_us.end());
        const double p50 = lat_us[kSamples / 2];
        const double p95 = lat_us[static_cast<std::size_t>(kSamples * 95 / 100)];
        const double p99 = lat_us[static_cast<std::size_t>(kSamples * 99 / 100)];
        std::cout << "[CONTROL-AUTH-R3 TIMING] n=" << kSamples << " p50=" << p50 << "us p95=" << p95
                  << "us p99=" << p99 << "us max=" << lat_us.back() << "us\n";
        EXPECT_LT(p50, 5.0);
        EXPECT_LT(p99, 50.0);
    }

    // Part B: Live ZeroMQ ControllerDaemonHost with 2 HMIs + Studio + PUB + disk audit zero-leak verification.
    const auto base = MakeScratch("live_zmq_r3");
    ControllerDaemonConfig cfg{};
    cfg.rep_endpoint = "tcp://127.0.0.1:0"; cfg.pub_endpoint = "tcp://127.0.0.1:0";
    cfg.packages_dir = base / "pkgs"; cfg.jobs_dir = base / "jobs"; cfg.tools_dir = base / "tools";
    cfg.data_root = base / "data"; cfg.sim_pin_dir = base / "pins";
    cfg.initial_model_id = "robot_package_e2_valid";
    cfg.session_id = "sess_r3_live"; cfg.operator_id = "op_r3";
    cfg.cycle_sleep_us = 1000u; cfg.pub_heartbeat_cycles = 50u; cfg.pub_joint_telemetry_cycles = 25u;
    cfg.max_runtime_ms = 60000ULL;
    cfg.disk_probe_fn = [](const std::filesystem::path&) noexcept -> dataplane::DiskSpaceSample {
        return {1000000000ULL, 500000000ULL, true};
    };

    ControllerDaemonHost host(std::move(cfg));
    ASSERT_EQ(host.StartAsync(), DaemonStatus::OK);

    zmq::context_t zctx(1);
    zmq::socket_t req_h1(zctx, zmq::socket_type::req), req_h2(zctx, zmq::socket_type::req), req_st(zctx, zmq::socket_type::req);
    for (auto* s : {&req_h1, &req_h2, &req_st}) {
        s->set(zmq::sockopt::linger, 0); s->set(zmq::sockopt::rcvtimeo, 3000); s->set(zmq::sockopt::sndtimeo, 3000);
        s->connect(host.BoundRepEndpoint());
    }
    zmq::socket_t sub(zctx, zmq::socket_type::sub);
    sub.set(zmq::sockopt::linger, 0); sub.set(zmq::sockopt::rcvtimeo, 100); sub.set(zmq::sockopt::subscribe, "");
    sub.connect(host.BoundPubEndpoint());

    int64_t ts = 100;
    ASSERT_EQ(SendZmq(req_h1, BuildReqJson(kIpcSchemaV12, "START_HOMING", "hm1", ts++)).value("type", ""), "HOMING_STATE");
    bool homed = false;
    for (int i = 0; i < 200 && !homed; ++i) {
        if (SendZmq(req_h1, BuildReqJson(kIpcSchemaV12, "GET_STATUS", "st-hm", ts++))["payload"].value("is_homed", false)) { homed = true; break; }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    ASSERT_TRUE(homed);

    // 1. HMI-1 acquires 300 ms lease, elevates to EXPERT, starts jog -> HMI-2 & Studio blocked -> TTL expires -> motion cut + role OPERATOR + PUB event!
    const auto acq1 = SendZmq(req_h1, BuildReqJson(kIpcSchemaV12, "ACQUIRE_CONTROL_MASTERSHIP", "acq1", ts++,
                                                   {{"client_id", "hmi_kuka_1"}, {"client_kind", "HMI_KUKA"}, {"lease_ttl_ms", 300}}));
    ASSERT_EQ(acq1.value("type", ""), "CONTROL_MASTERSHIP_ACQUIRED");
    const std::string tok1 = acq1["payload"].value("lease_token", "");
    ASSERT_EQ(SendZmq(req_h1, BuildReqJson(kIpcSchemaV12, "AUTH_SWITCH_USER_ROLE", "sw1", ts++,
                                           {{"role", "EXPERT"}, {"passcode", "kuka_expert"}}, "hmi_kuka_1", "HMI_KUKA", tok1)).value("type", ""), "USER_ROLE_SWITCHED");
    ASSERT_EQ(SendZmq(req_h1, BuildReqJson(kIpcSchemaV12, "JOG_JOINT", "jg1", ts++,
                                           {{"joint_idx", 0}, {"delta_rad", 0.20}, {"speed_scale", 0.2}}, "hmi_kuka_1", "HMI_KUKA", tok1)).value("type", ""), "JOG_JOINT_ACK");

    EXPECT_EQ(SendZmq(req_h2, BuildReqJson(kIpcSchemaV12, "JOG_JOINT", "jg2-deny", ts++,
                                           {{"joint_idx", 0}, {"delta_rad", 0.05}, {"speed_scale", 0.2}}, "hmi_cobot_2", "HMI_COBOT"))["payload"].value("error_code", ""), "CONTROL_AUTHORITY_DENIED");
    EXPECT_EQ(SendZmq(req_st, BuildReqJson(kIpcSchemaV12, "SELECT_ROBOT_MODEL", "studio-sel", ts++,
                                           {{"model_id", "robot_package_e2_valid"}}))["payload"].value("error_code", ""), "CONTROL_AUTHORITY_DENIED");

    // Wait for automatic 1 ms daemon loop lease expiry (> 300 ms) without sending any renew.
    bool saw_exp_pub = false;
    const auto t_wait0 = std::chrono::steady_clock::now();
    while (std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t_wait0).count() < 1500) {
        zmq::message_t m;
        if (sub.recv(m, zmq::recv_flags::none).has_value()) {
            const auto env = nlohmann::json::parse(m.to_string(), nullptr, false);
            EXPECT_EQ(m.to_string().find(tok1), std::string::npos);
            if (env.is_object() && env.value("type", "") == "STATUS" && env.value("correlation_id", "").rfind("evt-auth-exp-", 0) == 0) {
                saw_exp_pub = true; break;
            }
        }
    }
    EXPECT_TRUE(saw_exp_pub);

    const auto post_exp = SendZmq(req_h2, BuildReqJson(kIpcSchemaV12, "GET_CONTROL_AUTHORITY_STATE", "st-exp", ts++))["payload"];
    EXPECT_FALSE(post_exp.value("mastership_active", true));
    EXPECT_GE(post_exp.value("expiry_count", 0ULL), 1ULL);
    EXPECT_EQ(post_exp.value("current_user_role", ""), "OPERATOR");
    bool settled_after_exp = false;
    for (int i = 0; i < 100 && !settled_after_exp; ++i) {
        if (SendZmq(req_h2, BuildReqJson(kIpcSchemaV12, "GET_STATUS", "st-idle", ts++))["payload"].value("runner_state", "") == "IDLE") { settled_after_exp = true; break; }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    EXPECT_TRUE(settled_after_exp);

    // 2. Re-acquire lease on HMI-1, start jog, then unauthenticated Studio sends JOG_STOP -> RTT <= 50 ms & halts motion!
    const auto acq2 = SendZmq(req_h1, BuildReqJson(kIpcSchemaV12, "ACQUIRE_CONTROL_MASTERSHIP", "acq2", ts++,
                                                   {{"client_id", "hmi_kuka_1"}, {"client_kind", "HMI_KUKA"}, {"lease_ttl_ms", 2000}}));
    ASSERT_EQ(acq2.value("type", ""), "CONTROL_MASTERSHIP_ACQUIRED");
    const std::string tok2 = acq2["payload"].value("lease_token", "");
    ASSERT_EQ(SendZmq(req_h1, BuildReqJson(kIpcSchemaV12, "JOG_JOINT", "jg3", ts++,
                                           {{"joint_idx", 0}, {"delta_rad", -0.15}, {"speed_scale", 0.2}}, "hmi_kuka_1", "HMI_KUKA", tok2)).value("type", ""), "JOG_JOINT_ACK");
    const auto t_es0 = std::chrono::steady_clock::now();
    const auto es_rep = SendZmq(req_st, BuildReqJson(kIpcSchemaV12, "JOG_STOP", "studio-estop", ts++, nlohmann::json::object(), "studio_pc", "STUDIO_READONLY"));
    const double es_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t_es0).count();
    ASSERT_EQ(es_rep.value("type", ""), "JOG_STOP_ACK");
    EXPECT_LE(es_ms, 50.0);
    std::cout << "[CONTROL-AUTH-R3 LIVE ZMQ] Studio unconditional JOG_STOP RTT=" << es_ms << " ms\n";

    // 3. MAJOR-2 regression: IDLE voluntary RELEASE & IDLE force_takeover MUST emit PUB STATUS with user_role==OPERATOR & zero secret leak!
    auto wait_pub_prefix = [&](const std::string& pfx, const std::vector<std::string>& secrets) {
        const auto t0 = std::chrono::steady_clock::now();
        while (std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t0).count() < 1500) {
            zmq::message_t m;
            if (sub.recv(m, zmq::recv_flags::none).has_value()) {
                const std::string ms = m.to_string();
                for (const auto& sec : secrets) if (!sec.empty()) EXPECT_EQ(ms.find(sec), std::string::npos);
                const auto env = nlohmann::json::parse(ms, nullptr, false);
                if (env.is_object() && env.value("type", "") == "STATUS" && env.value("correlation_id", "").rfind(pfx, 0) == 0) {
                    EXPECT_EQ(env["payload"].value("user_role", ""), "OPERATOR");
                    return true;
                }
            }
        }
        return false;
    };
    bool idle_before_rel = false;
    for (int i = 0; i < 100 && !idle_before_rel; ++i) {
        if (SendZmq(req_h1, BuildReqJson(kIpcSchemaV12, "GET_STATUS", "st-r", ts++))["payload"].value("runner_state", "") == "IDLE") { idle_before_rel = true; break; }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    ASSERT_TRUE(idle_before_rel);
    ASSERT_EQ(SendZmq(req_h1, BuildReqJson(kIpcSchemaV12, "AUTH_SWITCH_USER_ROLE", "sw-rel", ts++,
                                           {{"role", "EXPERT"}, {"passcode", "kuka_expert"}}, "hmi_kuka_1", "HMI_KUKA", tok2)).value("type", ""), "USER_ROLE_SWITCHED");
    ASSERT_EQ(SendZmq(req_h1, BuildReqJson(kIpcSchemaV12, "RELEASE_CONTROL_MASTERSHIP", "rel-idle", ts++,
                                           nlohmann::json::object(), "hmi_kuka_1", "HMI_KUKA", tok2)).value("type", ""), "CONTROL_MASTERSHIP_RELEASED");
    EXPECT_TRUE(wait_pub_prefix("evt-auth-rel-", {tok1, tok2, "kuka_admin", "kuka_expert"}));

    const auto acq3 = SendZmq(req_h1, BuildReqJson(kIpcSchemaV12, "ACQUIRE_CONTROL_MASTERSHIP", "acq3", ts++,
                                                   {{"client_id", "hmi_kuka_1"}, {"client_kind", "HMI_KUKA"}, {"lease_ttl_ms", 2000}}));
    ASSERT_EQ(acq3.value("type", ""), "CONTROL_MASTERSHIP_ACQUIRED");
    const std::string tok3 = acq3["payload"].value("lease_token", "");
    ASSERT_EQ(SendZmq(req_h1, BuildReqJson(kIpcSchemaV12, "AUTH_SWITCH_USER_ROLE", "sw-tk", ts++,
                                           {{"role", "EXPERT"}, {"passcode", "kuka_expert"}}, "hmi_kuka_1", "HMI_KUKA", tok3)).value("type", ""), "USER_ROLE_SWITCHED");
    const auto acq4 = SendZmq(req_h2, BuildReqJson(kIpcSchemaV12, "ACQUIRE_CONTROL_MASTERSHIP", "acq4-tk", ts++,
                                                   {{"client_id", "hmi_cobot_2"}, {"client_kind", "HMI_COBOT"}, {"force", true}, {"admin_passcode", "kuka_admin"}, {"lease_ttl_ms", 300}}));
    ASSERT_EQ(acq4.value("type", ""), "CONTROL_MASTERSHIP_ACQUIRED");
    const std::string tok4 = acq4["payload"].value("lease_token", "");
    EXPECT_TRUE(wait_pub_prefix("evt-auth-takeover-", {tok1, tok2, tok3, tok4, "kuka_admin", "kuka_expert"}));

    // 4. Spec MINOR-1 #6: Live lease expiry cuts an ACTIVE JOB (not only JOG) cleanly!
    ASSERT_EQ(SendZmq(req_h2, BuildReqJson(kIpcSchemaV12, "RECORD_WAYPOINT", "jrw1", ts++, {{"kind", "JOINT"}, {"speed_scale", 0.2}}, "hmi_cobot_2", "HMI_COBOT", tok4)).value("type", ""), "WAYPOINT_RECORDED");
    ASSERT_EQ(SendZmq(req_h2, BuildReqJson(kIpcSchemaV12, "RENEW_CONTROL_MASTERSHIP", "jrn1", ts++, {{"lease_ttl_ms", 2000}}, "hmi_cobot_2", "HMI_COBOT", tok4)).value("type", ""), "CONTROL_MASTERSHIP_RENEWED");
    ASSERT_EQ(SendZmq(req_h2, BuildReqJson(kIpcSchemaV12, "JOG_JOINT", "jjg", ts++, {{"joint_idx", 0}, {"delta_rad", 0.18}, {"speed_scale", 0.2}}, "hmi_cobot_2", "HMI_COBOT", tok4)).value("type", ""), "JOG_JOINT_ACK");
    bool jg_done = false;
    for (int i = 0; i < 200 && !jg_done; ++i) {
        if (SendZmq(req_h2, BuildReqJson(kIpcSchemaV12, "GET_STATUS", "jst", ts++))["payload"].value("runner_state", "") == "IDLE") { jg_done = true; break; }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    ASSERT_TRUE(jg_done);
    ASSERT_EQ(SendZmq(req_h2, BuildReqJson(kIpcSchemaV12, "RECORD_WAYPOINT", "jrw2", ts++, {{"kind", "JOINT"}, {"speed_scale", 0.2}}, "hmi_cobot_2", "HMI_COBOT", tok4)).value("type", ""), "WAYPOINT_RECORDED");
    ASSERT_EQ(SendZmq(req_h2, BuildReqJson(kIpcSchemaV12, "SAVE_TEACH_PATH", "jsv", ts++, {{"job_id", "r3_exp_job"}, {"clear_after_save", true}}, "hmi_cobot_2", "HMI_COBOT", tok4)).value("type", ""), "TEACH_PATH_SAVED");
    ASSERT_EQ(SendZmq(req_h2, BuildReqJson(kIpcSchemaV12, "LOAD_JOB", "jld", ts++, {{"job_id", "r3_exp_job"}}, "hmi_cobot_2", "HMI_COBOT", tok4)).value("type", ""), "JOB_LOADED");
    ASSERT_EQ(SendZmq(req_h2, BuildReqJson(kIpcSchemaV12, "RENEW_CONTROL_MASTERSHIP", "jrn2", ts++, {{"lease_ttl_ms", 250}}, "hmi_cobot_2", "HMI_COBOT", tok4)).value("type", ""), "CONTROL_MASTERSHIP_RENEWED");
    ASSERT_EQ(SendZmq(req_h2, BuildReqJson(kIpcSchemaV12, "START_JOB", "jstart", ts++, {{"allow_t1_dry_run", true}}, "hmi_cobot_2", "HMI_COBOT", tok4)).value("type", ""), "JOB_STARTED");
    EXPECT_TRUE(wait_pub_prefix("evt-auth-exp-", {tok1, tok2, tok3, tok4, "kuka_admin", "kuka_expert"}));
    bool job_stopped = false;
    for (int i = 0; i < 150 && !job_stopped; ++i) {
        const auto s = SendZmq(req_h1, BuildReqJson(kIpcSchemaV12, "GET_STATUS", "jst2", ts++))["payload"];
        if (s.value("runner_state", "") == "IDLE" && s.value("job_state", "") != "RUNNING") { job_stopped = true; break; }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    EXPECT_TRUE(job_stopped);

    sub.close(); req_st.close(); req_h2.close(); req_h1.close();
    ASSERT_EQ(host.Stop(), DaemonStatus::OK);
    AssertNoSecretInDirectory(base / "data", {tok1, tok2, tok3, tok4, "kuka_admin", "kuka_expert"});
    std::error_code ec; std::filesystem::remove_all(base, ec);
}

// ============================================================================
// ROUND-1 DUAL REVIEW REGRESSION TESTS (BLOCKER-1, BLOCKER-2, MAJOR-1/2/4, MINOR-1)
// ============================================================================

TEST(KabotControlAuthR3Test, Unit_Blocker1_MalformedTopLevelIdentityNeverBlocksEmergencyStopOrSafetyOverride) {
    g_test_clock_ns.store(500000000000ULL, std::memory_order_relaxed);
    InMemR3Harness h("blocker1_estop");
    h.disp.ControlAuthority().SetClockForTest(&TestClockNowNs);
    h.LoadAndHomeDefault();
    h.disp.SetControlAuthorityPolicy({ControlAuthorityPolicyMode::STRICT_MASTERSHIP_REQUIRED, 2000u});

    const auto acq = h.Call("ACQUIRE_CONTROL_MASTERSHIP", {{"client_id", "hmi_1"}, {"client_kind", "HMI_KUKA"}, {"lease_ttl_ms", 2000}});
    ASSERT_EQ(acq.value("type", ""), "CONTROL_MASTERSHIP_ACQUIRED");
    const std::string tok = acq["payload"].value("lease_token", "");

    const std::vector<nlohmann::json> bad_meta = {
        {{"client_id", "CON"}, {"client_kind", "HMI_KUKA"}, {"mastership_token", "bad\x01tok"}},
        {{"client_id", "hmi.local 1"}, {"client_kind", true}, {"mastership_token", nlohmann::json::array({1, 2})}},
        {{"client_id", 12345}, {"client_kind", std::string(80u, 'k')}, {"mastership_token", std::string(140u, 't')}}
    };
    for (const auto& bm : bad_meta) {
        // 1. FORBIDDEN_SAFETY_OVERRIDE takes precedence even with malformed top-level identity metadata.
        for (const char* ov : {"ESTOP_CLEAR", "BYPASS_SHIELD", "OVERRIDE_SAFETY"}) {
            nlohmann::json j = {{"schema_version", kIpcSchemaV12}, {"type", ov}, {"correlation_id", "b1-ov"}, {"ts_ms", ++h.ts}, {"payload", nlohmann::json::object()}};
            for (auto it = bm.begin(); it != bm.end(); ++it) j[it.key()] = it.value();
            const auto rep = h.CallRaw(j.dump());
            EXPECT_EQ(rep["payload"].value("error_code", ""), "FORBIDDEN_SAFETY_OVERRIDE") << ov << " " << bm.dump();
        }
        // 2. All 6 EMERGENCY_STOP commands MUST NEVER be blocked by malformed top-level identity metadata!
        ASSERT_EQ(h.Call("JOG_JOINT", {{"joint_idx", 0}, {"delta_rad", 0.08}, {"speed_scale", 0.2}}, "h1", "hmi_1", "HMI_KUKA", tok).value("type", ""), "JOG_JOINT_ACK");
        {
            nlohmann::json j = {{"schema_version", kIpcSchemaV12}, {"type", "JOG_STOP"}, {"correlation_id", "b1-js"}, {"ts_ms", ++h.ts}, {"payload", nlohmann::json::object()}};
            for (auto it = bm.begin(); it != bm.end(); ++it) j[it.key()] = it.value();
            EXPECT_EQ(h.CallRaw(j.dump()).value("type", ""), "JOG_STOP_ACK") << bm.dump();
            ASSERT_EQ(h.runner.RunUntilSettled(20000ULL), MotionStatus::OK);
        }
        for (const auto& ep : std::array<std::pair<const char*, nlohmann::json>, 5>{{
                 {"STOP_JOB", nlohmann::json::object()}, {"STOP_HOMING", nlohmann::json::object()},
                 {"WELD_ARC_STOP", nlohmann::json::object()}, {"DISARM_VLA_STREAM", nlohmann::json::object()},
                 {"JOG_KEEPALIVE", {{"deadman_held", false}}}}}) {
            nlohmann::json j = {{"schema_version", kIpcSchemaV12}, {"type", ep.first}, {"correlation_id", "b1-es"}, {"ts_ms", ++h.ts}, {"payload", ep.second}};
            for (auto it = bm.begin(); it != bm.end(); ++it) j[it.key()] = it.value();
            const auto rep = h.CallRaw(j.dump());
            EXPECT_NE(rep["payload"].value("error_code", ""), "INVALID_ENVELOPE") << ep.first << " " << bm.dump();
            EXPECT_NE(rep["payload"].value("error_code", ""), "CONTROL_AUTHORITY_DENIED") << ep.first << " " << bm.dump();
        }
        // 3. Non-emergency commands with malformed top-level identity metadata MUST fail closed with INVALID_ENVELOPE.
        for (const char* cmd : {"GET_STATUS", "SET_SPEED_OVERRIDE"}) {
            nlohmann::json j = {{"schema_version", kIpcSchemaV12}, {"type", cmd}, {"correlation_id", "b1-rej"}, {"ts_ms", ++h.ts}, {"payload", {{"override_pct", 0.5}}}};
            for (auto it = bm.begin(); it != bm.end(); ++it) j[it.key()] = it.value();
            EXPECT_EQ(h.CallRaw(j.dump())["payload"].value("error_code", ""), "INVALID_ENVELOPE") << cmd;
        }
    }
}

TEST(KabotControlAuthR3Test, Unit_Blocker2AndMajor4_CompatToLeaseResetT2DeadmanAndFaultedStudioStaging) {
    g_test_clock_ns.store(550000000000ULL, std::memory_order_relaxed);
    InMemR3Harness h("blocker2_major4");
    h.disp.ControlAuthority().SetClockForTest(&TestClockNowNs);
    h.LoadAndHomeDefault();
    WriteStagedWeldJobFile(h, "r3_fault_job");

    // 1. BLOCKER-2: Compat HMI-1 creates backup, elevates to EXPERT, starts JOG_JOINT in MANUAL_T1.
    ASSERT_EQ(h.Call("CREATE_CONTROLLER_BACKUP", {{"backup_id", "bk_b2"}}).value("type", ""), "CONTROLLER_BACKUP_CREATED");
    ASSERT_EQ(h.Call("AUTH_SWITCH_USER_ROLE", {{"role", "EXPERT"}, {"passcode", "kuka_expert"}}).value("type", ""), "USER_ROLE_SWITCHED");
    ASSERT_EQ(h.Call("JOG_JOINT", {{"joint_idx", 0}, {"delta_rad", 0.15}, {"speed_scale", 0.2}}).value("type", ""), "JOG_JOINT_ACK");
    ASSERT_EQ(h.runner.State(), RunnerState::JOGGING);

    // Unprivileged HMI-2 calls ACQUIRE_CONTROL_MASTERSHIP(force=false) -> MUST cut motion & reset role to OPERATOR!
    const auto acq = h.Call("ACQUIRE_CONTROL_MASTERSHIP", {{"client_id", "hmi_2"}, {"client_kind", "HMI_COBOT"}, {"lease_ttl_ms", 2000}});
    ASSERT_EQ(acq.value("type", ""), "CONTROL_MASTERSHIP_ACQUIRED");
    EXPECT_FALSE(acq["payload"].value("force_takeover", true));
    const std::string tok2 = acq["payload"].value("lease_token", "");
    EXPECT_NE(h.runner.State(), RunnerState::JOGGING);
    EXPECT_EQ(h.ctx.NabotWeldMod()->UserRole(), ControllerUserRole::OPERATOR);
    ASSERT_EQ(h.runner.RunUntilSettled(20000ULL), MotionStatus::OK);
    EXPECT_EQ(h.Call("RESTORE_CONTROLLER_BACKUP", {{"backup_id", "bk_b2"}}, "h2", "hmi_2", "HMI_COBOT", tok2)["payload"].value("error_code", ""), "MODE_FORBIDDEN");
    EXPECT_EQ(h.Call("GET_CONTROL_AUTHORITY_STATE")["payload"].value("takeover_count", 99ULL), 0ULL);

    // 1b. MAJOR-4: In MANUAL_T2 with deadman_held=true, RELEASE_CONTROL_MASTERSHIP MUST clear deadman_held immediately!
    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "MANUAL_T2"}}, "h2", "hmi_2", "HMI_COBOT", tok2).value("type", ""), "OPERATION_MODE_CHANGED");
    ASSERT_EQ(h.Call("JOG_KEEPALIVE", {{"deadman_held", true}}, "h2", "hmi_2", "HMI_COBOT", tok2).value("type", ""), "JOG_KEEPALIVE_ACK");
    ASSERT_TRUE(h.runner.IsModeMotionPermitted());
    ASSERT_EQ(h.Call("RELEASE_CONTROL_MASTERSHIP", nlohmann::json::object(), "h2", "hmi_2", "HMI_COBOT", tok2).value("type", ""), "CONTROL_MASTERSHIP_RELEASED");
    EXPECT_FALSE(h.runner.IsModeMotionPermitted());
    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "MANUAL_T1"}}).value("type", ""), "OPERATION_MODE_CHANGED");

    // 2. MAJOR-4: Hardware E-stop fault latches runner -> Studio IMPORT_WELD_JOB MUST fail with FAULT_LATCHED (never clear fault).
    h.fb.SetHardwareEstop(true);
    (void)h.runner.StepCycle();
    ASSERT_EQ(h.runner.State(), RunnerState::FAULT_LATCHED);
    const auto stu_flt = h.Call("IMPORT_WELD_JOB", {{"job_id", "r3_fault_job"}}, "studio");
    EXPECT_EQ(stu_flt["payload"].value("error_code", ""), "FAULT_LATCHED");
    EXPECT_EQ(h.runner.State(), RunnerState::FAULT_LATCHED);
    h.fb.SetHardwareEstop(false);
}

TEST(KabotControlAuthR3Test, Unit_Major1AndSpecMinor1_StrictStudioStagingPayloadOnlyRenewAndStrictAuthEnv) {
    g_test_clock_ns.store(600000000000ULL, std::memory_order_relaxed);
    InMemR3Harness h("spec_minor1");
    h.disp.ControlAuthority().SetClockForTest(&TestClockNowNs);
    h.LoadAndHomeDefault();
    WriteStagedWeldJobFile(h, "r3_strict_job");

    // 1. STRICT_MASTERSHIP_REQUIRED with NO active lease: Studio SELECT_ROBOT_MODEL blocked, IMPORT_WELD_JOB & SET_WELD_RECIPE allowed when idle!
    h.disp.SetControlAuthorityPolicy({ControlAuthorityPolicyMode::STRICT_MASTERSHIP_REQUIRED, 2000u});
    EXPECT_EQ(h.Call("SELECT_ROBOT_MODEL", {{"model_id", "robot_package_e2_valid"}}, "studio")["payload"].value("error_code", ""), "CONTROL_AUTHORITY_DENIED");
    EXPECT_EQ(h.Call("SET_WELD_RECIPE", {{"recipe_id", "st_strict"}, {"wire_feed_mm_min", 6000.0}, {"voltage_v", 21.0}, {"current_a", 180.0}, {"travel_speed_mm_s", 35.0}}, "studio").value("type", ""), "WELD_RECIPE_ACK");
    EXPECT_EQ(h.Call("IMPORT_WELD_JOB", {{"job_id", "r3_strict_job"}}, "studio").value("type", ""), "WELD_JOB_IMPORTED");

    // 2. Payload-only client_kind=="STUDIO_READONLY" (non-"studio-" correlation_id, no top-level client_kind) enforced!
    EXPECT_EQ(h.Call("GET_STATUS", {{"client_kind", "STUDIO_READONLY"}}, "pc").value("type", ""), "STATUS");
    EXPECT_EQ(h.Call("JOG_JOINT", {{"client_kind", "STUDIO_READONLY"}, {"joint_idx", 0}, {"delta_rad", 0.02}, {"speed_scale", 0.2}}, "pc")["payload"].value("error_code", ""), "CONTROL_AUTHORITY_DENIED");

    // 3. RENEW_CONTROL_MASTERSHIP rejects out-of-range TTLs and preserves current TTL when omitted.
    const auto acq = h.Call("ACQUIRE_CONTROL_MASTERSHIP", {{"client_id", "hmi_r"}, {"client_kind", "HMI_KUKA"}, {"lease_ttl_ms", 750}});
    ASSERT_EQ(acq.value("type", ""), "CONTROL_MASTERSHIP_ACQUIRED");
    const std::string tok = acq["payload"].value("lease_token", "");
    for (const nlohmann::json bad : {nlohmann::json(249), nlohmann::json(10001), nlohmann::json("500"), nlohmann::json(500.5)}) {
        EXPECT_EQ(h.Call("RENEW_CONTROL_MASTERSHIP", {{"lease_ttl_ms", bad}}, "rn", "hmi_r", "HMI_KUKA", tok)["payload"].value("error_code", ""), "INVALID_PAYLOAD");
    }
    const auto ren_omit = h.Call("RENEW_CONTROL_MASTERSHIP", nlohmann::json::object(), "rn", "hmi_r", "HMI_KUKA", tok);
    ASSERT_EQ(ren_omit.value("type", ""), "CONTROL_MASTERSHIP_RENEWED");
    EXPECT_EQ(ren_omit["payload"].value("lease_ttl_ms", 0u), 750u);

    // 4. GRC_REQUIRE_AUTH_CONFIG=1 env var + corrupt auth_roles.json on force_takeover.
    {
        ScopedEnvVar strict_auth(RoleAuthStore::kStrictEnvVar, "1");
        EXPECT_EQ(h.Call("ACQUIRE_CONTROL_MASTERSHIP", {{"client_id", "hmi_env"}, {"force", true}, {"admin_passcode", "kuka_admin"}})["payload"].value("error_code", ""), "PREFLIGHT_FAILED");
        std::filesystem::create_directories(h.base / "tools" / "auth");
        { std::ofstream out(h.base / "tools" / "auth" / "auth_roles.json", std::ios::binary | std::ios::trunc); out << "{corrupt_json"; }
        const auto cor = h.Call("ACQUIRE_CONTROL_MASTERSHIP", {{"client_id", "hmi_cor"}, {"force", true}, {"admin_passcode", "kuka_admin"}});
        EXPECT_EQ(cor["payload"].value("error_code", ""), "PREFLIGHT_FAILED");
        EXPECT_EQ(cor["payload"].value("detail", ""), "auth_config_corrupt");
    }

    // 5. MAJOR-1: RevokeUnpublishedLease clears lease cleanly without leaving an orphan (simulated post-acquire log failure).
    EXPECT_TRUE(h.Call("GET_CONTROL_AUTHORITY_STATE")["payload"].value("mastership_active", false));
    h.disp.ControlAuthority().RevokeUnpublishedLease();
    const auto post_rev = h.Call("GET_CONTROL_AUTHORITY_STATE")["payload"];
    EXPECT_FALSE(post_rev.value("mastership_active", true));
    EXPECT_EQ(post_rev.value("last_transition_reason", ""), "audit_failed_revoked");
    EXPECT_EQ(h.Call("SET_SPEED_OVERRIDE", {{"override_pct", 0.5}}, "h1", "hmi_r", "HMI_KUKA", tok)["payload"].value("error_code", ""), "CONTROL_AUTHORITY_DENIED");
}
}  // namespace

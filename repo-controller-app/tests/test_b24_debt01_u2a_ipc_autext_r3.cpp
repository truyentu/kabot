// B24-DEBT01-U2A-CORE-IPC-AUTEXT-SYNC (R3): 4-group safety tests (Unit, Property, Fuzz, Timing)
// covering Decision D1 (JOG_KEEPALIVE T2 deadman_held + SET_OPERATION_MODE "AUT_EXT") and
// full IPC/AUT_EXT/Weld/Burst interlock synchronization across all 4 ISO 10218-1 modes.
#include <gtest/gtest.h>
#include "robotcontroller/ipc/BurstProgramAndIoIpcModule.hpp"
#include "robotcontroller/ipc/CellSharedContext.hpp"
#include "robotcontroller/ipc/ControllerDaemonHost.hpp"
#include "robotcontroller/ipc/SplineMultipassCellCoordinator.hpp"
#include "robotcontroller/ipc/VlaStreamIpcModule.hpp"
#include "robotcontroller/planning/NdofCellSupport.hpp"
#include <nlohmann/json.hpp>
#include <zmq.hpp>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <random>
#include <string>
#include <thread>
#include <vector>

namespace {
using namespace robotcontroller;
constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
std::atomic<uint64_t> g_u2a_seq{1ULL};

std::filesystem::path MakeScratch(const char* tag) {
    const auto d = std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) /
                   ("b24u2a_" + std::string(tag) + "_" + std::to_string(dataplane::DefaultMonotonicNowNs()) + "_" +
                    std::to_string(g_u2a_seq.fetch_add(1ULL)));
    for (const char* sub : {"jobs", "tools", "data", "pins"}) std::filesystem::create_directories(d / sub);
    return d;
}

std::string MakeEnv(const char* ver, const std::string& type, int64_t& ts, nlohmann::json pl = nlohmann::json::object()) {
    ++ts;
    return nlohmann::json{{"schema_version", ver}, {"type", type}, {"correlation_id", "u2a-" + std::to_string(ts)},
                          {"ts_ms", ts}, {"payload", std::move(pl)}}.dump();
}

dataplane::DiskSpaceSample HealthyDisk(const std::filesystem::path&) noexcept { return {100ULL << 30, 60ULL << 30, true}; }

nlohmann::json SendZmq(zmq::socket_t& req, const std::string& type, int64_t& ts, nlohmann::json pl = nlohmann::json::object()) {
    const auto raw = MakeEnv("ipc/1.1", type, ts, std::move(pl));
    req.send(zmq::buffer(raw), zmq::send_flags::none);
    zmq::message_t rep;
    const auto ok = req.recv(rep, zmq::recv_flags::none);
    EXPECT_TRUE(ok.has_value());
    return ok.has_value() ? nlohmann::json::parse(rep.to_string(), nullptr, false) : nlohmann::json::object();
}

struct SpyWeldPort final : public welding::IWeldProcessPort {
    welding::SimulatedWeldProcessPort inner{};
    welding::WeldCommandOutput last_cmd{};
    bool ever_arc_enabled = false;
    bool ever_gas_enabled = false;
    void ResetLatches() noexcept { ever_arc_enabled = false; ever_gas_enabled = false; }
    void SetGasPressureOk(bool ok) noexcept { inner.SetGasPressureOk(ok); }
    void SetIgnitionDelayNs(uint64_t ns) noexcept { inner.SetIgnitionDelayNs(ns); }
    welding::WeldProcessFeedback ReadProcessFeedback(uint64_t now_ns) noexcept override { return inner.ReadProcessFeedback(now_ns); }
    void ApplyWeldCommand(const welding::WeldCommandOutput& cmd, uint64_t now_ns) noexcept override {
        last_cmd = cmd;
        if (cmd.arc_enable_cmd) ever_arc_enabled = true;
        if (cmd.gas_valve_cmd) ever_gas_enabled = true;
        inner.ApplyWeldCommand(cmd, now_ns);
    }
    const welding::WeldCommandOutput& LastCommand() const noexcept { return last_cmd; }
};

struct U2aHarness {
    std::filesystem::path base;
    dataplane::SessionEventLogger logger;
    jobs::SimulatedFeedbackPort fb{};
    SpyWeldPort wp{};
    jobs::MotionSimRunner runner;
    jobs::JobManager jobs;
    ipc::IpcWorkspaceConfig ws;
    ipc::WeldWorkflowCoordinator weld;
    ipc::CellSharedContext ctx;
    ipc::IpcDispatcher disp;
    int64_t ts = 1;

    explicit U2aHarness(const char* tag, uint64_t wd_ns = 30000000ULL, bool open_log = false)
        : base(MakeScratch(tag)),
          logger(base / "data"),
          runner(fb, open_log ? &logger : nullptr, wd_ns),
          jobs(runner),
          ws{ROBOTCONTROLLER_FIXTURE_DIR, base / "jobs", base / "tools"},
          weld(runner, jobs, wp, ws, open_log ? &logger : nullptr),
          ctx(runner, jobs, &weld, ws, "", open_log ? &logger : nullptr, 150u, nullptr, "", true, &wp),
          disp(runner, jobs, ws, open_log ? &logger : nullptr) {
        if (open_log) {
            EXPECT_EQ(logger.OpenSession({std::string("u2a_") + tag, "robot_package_e2_valid", "welding_torch", "op1", "", 0, true}),
                      dataplane::LogStatus::OK);
        }
        wp.SetGasPressureOk(true);
        wp.SetIgnitionDelayNs(2000000ULL);
        disp.SetWeldCoordinator(&weld);
        disp.SetCellContext(&ctx);
    }

    nlohmann::json Call(const std::string& t, nlohmann::json pl = nlohmann::json::object(), const char* ver = "ipc/1.1") {
        return nlohmann::json::parse(disp.HandleRawRequest(MakeEnv(ver, t, ts, std::move(pl))), nullptr, false);
    }

    void SelectAndHome() {
        ASSERT_EQ(Call("SELECT_ROBOT_MODEL", {{"model_id", "robot_package_e2_valid"}})["type"], "SELECT_ROBOT_MODEL_ACK");
        ASSERT_EQ(Call("START_HOMING", {{"speed_scale", 0.25}})["type"], "HOMING_STATE");
        ASSERT_EQ(runner.RunUntilSettled(2000ULL), jobs::MotionStatus::OK);
        ASSERT_TRUE(runner.IsHomed());
    }

    void ConfigureRecipe(double travel_mm_s = 40.0) {
        ASSERT_EQ(Call("SET_WELD_RECIPE", {{"recipe_id", "mig_u2a"}, {"wire_feed_mm_min", 6000.0}, {"voltage_v", 21.0},
                                           {"current_a", 175.0}, {"travel_speed_mm_s", travel_mm_s},
                                           {"preflow_ms", 2.0}, {"postflow_ms", 5.0}})["type"],
                  "WELD_RECIPE_ACK");
    }

    void SaveWaypointJob(const std::string& job_id, double delta_j0 = 0.22, double speed_scale = 0.80) {
        const auto q0 = runner.CurrentJointPositions();
        auto q1 = q0;
        q1[0] += delta_j0;
        jobs::WaypointJob job{job_id, runner.Package().kinematics.name, jobs.ActiveToolSnapshot().tcp_id, "base",
                              {{jobs::WaypointKind::JOINT, q1, {}, {1, 0, 0, 0}, speed_scale},
                               {jobs::WaypointKind::JOINT, q0, {}, {1, 0, 0, 0}, speed_scale}}};
        ASSERT_EQ(jobs::JobManager::SaveJobToFile(job, base / "jobs" / (job_id + ".json")), jobs::JobStatus::OK);
    }

    nlohmann::json SaveCypWeldJob(const std::string& job_id, double travel_mm_s = 40.0, bool include_retract = true) {
        const auto q0 = runner.CurrentAllJointPositions();
        std::array<double, 3> xyz{}, rpy{};
        EXPECT_TRUE(planning::ComputeAuthoritativeTcpPose11(runner.Package(), jobs.ActiveToolSnapshot(), q0, xyz, rpy));
        // Compute current orientation quaternion from FK via RecordCurrentWaypoint snapshot
        const double cr = std::cos(rpy[0] * 0.5), sr = std::sin(rpy[0] * 0.5);
        const double cp = std::cos(rpy[1] * 0.5), sp = std::sin(rpy[1] * 0.5);
        const double cy = std::cos(rpy[2] * 0.5), sy = std::sin(rpy[2] * 0.5);
        const double qw = cr * cp * cy + sr * sp * sy;
        const double qx = sr * cp * cy - cr * sp * sy;
        const double qy = cr * sp * cy + sr * cp * sy;
        const double qz = cr * cp * sy - sr * sp * cy;
        auto smp = [&](double x, double z, bool ap, bool rt) {
            return nlohmann::json{{"position_mm", {x, 0.0, z}},
                                  {"orientation", {{"format", "xyzw"}, {"value", {qx, qy, qz, qw}}}},
                                  {"approach", ap}, {"retract", rt}, {"process", {{"travel_speed_mm_s", travel_mm_s}}}};
        };
        nlohmann::json samples = nlohmann::json::array({smp(0.0, 8.0, true, false), smp(0.0, 0.0, false, false),
                                                        smp(18.0, 0.0, false, false)});
        if (include_retract) samples.push_back(smp(18.0, 8.0, false, true));
        nlohmann::json doc{
            {"schema_version", "weld-job/0.1"}, {"job_id", job_id},
            {"source_provenance", {{"project_id", "u2a"}, {"scan_asset_id", "s1"}, {"scan_revision", 1},
                                   {"producer", "cypweld"}, {"producer_version", "0.1.0"}, {"content_hash", "sha256:u2a"}}},
            {"units", {{"length", "mm"}, {"angle", "rad"}, {"feed", "mm_s"}}},
            {"workpiece_frame", {{"frame_id", "wp_u2a"}, {"parent", "base"},
                                 {"transform_parent_to_frame", {1.0, 0.0, 0.0, xyz[0], 0.0, 1.0, 0.0, xyz[1], 0.0, 0.0, 1.0, xyz[2], 0.0, 0.0, 0.0, 1.0}}}},
            {"seams", nlohmann::json::array({{{"seam_id", "sm1"}, {"review_status", "accepted"},
                                              {"geometry", {{"type", "polyline3d"}, {"frame_id", "wp_u2a"},
                                                            {"points", {{0.0, 0.0, 0.0}, {18.0, 0.0, 0.0}}}}}}})},
            {"torch_path", {{"status", "proposal"}, {"frame_id", "wp_u2a"}, {"samples", std::move(samples)}}},
            {"robot_requirements", {{"tcp_id", jobs.ActiveToolSnapshot().tcp_id},
                                    {"robot_package_id", runner.Package().kinematics.name},
                                    {"external_axes", nlohmann::json::array()}}},
            {"validation", {{"geometry_checked", true}, {"ik_checked", false}, {"collision_checked", false}}}};
        std::ofstream(base / "jobs" / (job_id + ".json"), std::ios::binary | std::ios::trunc) << doc.dump();
        return doc;
    }

    std::string BuildWeldKrlSource() {
        auto q_reach = runner.CurrentAllJointPositions();
        q_reach[0] += 0.08;
        q_reach[1] -= 0.04;
        std::array<double, 3> xyz{}, rpy{};
        EXPECT_TRUE(planning::ComputeAuthoritativeTcpPose11(runner.Package(), jobs.ActiveToolSnapshot(), q_reach, xyz, rpy));
        char buf[512]{};
        std::snprintf(buf, sizeof(buf),
                      "DEF U2A_WELD()\n  $VEL.CP = 0.060\n  ArcStart(\"#3\")\n"
                      "  LIN {X %.3f, Y %.3f, Z %.3f, A %.3f, B %.3f, C %.3f}\n  ArcEnd()\nEND\n",
                      xyz[0], xyz[1], xyz[2], rpy[2] / kDegToRad, rpy[1] / kDegToRad, rpy[0] / kDegToRad);
        return std::string(buf);
    }

    void StepAll1ms() {
        if (ctx.IsBurstSteppingActive()) {
            (void)ctx.StepOrchestratorCycle();
        } else if (jobs.State() == jobs::JobState::RUNNING || jobs.State() == jobs::JobState::PAUSING ||
                   jobs.State() == jobs::JobState::STOPPING) {
            if (!weld.IsHoldingMotionForSeamEnd()) (void)jobs.StepJob();
            (void)weld.StepWeldCycle();
        } else {
            (void)runner.StepCycle();
            (void)weld.StepWeldCycle();
        }
    }

    void SettleAll(int max_steps = 2000) {
        for (int i = 0; i < max_steps; ++i) {
            const auto jst = jobs.State();
            const bool j_act = (jst == jobs::JobState::RUNNING || jst == jobs::JobState::PAUSING || jst == jobs::JobState::STOPPING);
            if (runner.State() == jobs::RunnerState::IDLE && !j_act && !ctx.IsBurstSteppingActive() &&
                weld.ProcessController().State() != welding::WeldState::POSTFLOW &&
                weld.ProcessController().State() != welding::WeldState::CRATER_FILL) return;
            StepAll1ms();
        }
    }

    void CompleteAutExtHandshake() {
        ASSERT_EQ(Call("STEP_AUT_EXT_PLC_IO", {{"user_saf_closed", true}, {"move_enable", true}, {"drives_off_n", true},
                                               {"drives_on", false}, {"conf_mess", false}, {"pgno_valid", false},
                                               {"ext_start", false}, {"pgno_bits", 0}})["type"],
                  "AUT_EXT_PLC_STEPPED");
        const auto r1 = Call("STEP_AUT_EXT_PLC_IO", {{"user_saf_closed", true}, {"move_enable", true}, {"drives_off_n", true},
                                                     {"drives_on", true}, {"conf_mess", true}, {"pgno_valid", false},
                                                     {"ext_start", false}, {"pgno_bits", 0}});
        ASSERT_EQ(r1["type"], "AUT_EXT_PLC_STEPPED") << r1.dump();
        ASSERT_TRUE(r1["payload"].value("pgno_req", false));
        ASSERT_TRUE(r1["payload"].value("peri_rdy", false));
        ASSERT_FALSE(r1["payload"].value("stopmess", true));
    }
};

// ============================================================================
// 1. UNIT TESTS: Decision D1, MANUAL_T2, EXT, Weld & Burst IPC synchronization
// ============================================================================

TEST(B24Debt01U2aIpcAutExtR3, UnitD1AliasesAndJogKeepaliveContract) {
    U2aHarness h("d1_ka", 25000000ULL);
    // Unconfigured fail-closed for both default/true and false
    EXPECT_EQ(h.Call("JOG_KEEPALIVE")["payload"]["error_code"], "NOT_READY");
    EXPECT_EQ(h.Call("JOG_KEEPALIVE", {{"deadman_held", false}})["payload"]["error_code"], "NOT_READY");

    h.SelectAndHome();

    // Alias "AUT_EXT" maps to canonical OperationMode::EXT and starts fail-closed
    const auto m_ext = h.Call("SET_OPERATION_MODE", {{"mode", "AUT_EXT"}});
    ASSERT_EQ(m_ext["type"], "OPERATION_MODE_CHANGED") << m_ext.dump();
    EXPECT_EQ(m_ext["payload"]["operation_mode"], "EXT");
    EXPECT_EQ(h.runner.Mode(), jobs::OperationMode::EXT);
    EXPECT_EQ(h.Call("GET_STATUS")["payload"]["operation_mode"], "EXT");
    const auto w7_ext = h.Call("GET_WAVE7_CELL_SPLINE_STATE")["payload"];
    EXPECT_FALSE(w7_ext.value("aut_ext_motion_permitted", true));
    EXPECT_FALSE(w7_ext.value("mode_motion_permitted", true));
    EXPECT_FALSE(w7_ext.value("deadman_held", true));

    // JOG_KEEPALIVE forbidden in EXT and AUTO
    EXPECT_EQ(h.Call("JOG_KEEPALIVE")["payload"]["error_code"], "MODE_FORBIDDEN");
    EXPECT_EQ(h.Call("JOG_KEEPALIVE", {{"deadman_held", false}})["payload"]["error_code"], "MODE_FORBIDDEN");
    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "AUTO"}})["type"], "OPERATION_MODE_CHANGED");
    EXPECT_EQ(h.Call("JOG_KEEPALIVE")["payload"]["error_code"], "MODE_FORBIDDEN");
    EXPECT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "AUTEXT"}})["payload"]["error_code"], "INVALID_PAYLOAD");

    // Backward-compatible T1 JOG_KEEPALIVE (omitted / true keeps jog alive; false stops jog immediately)
    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "T1"}})["type"], "OPERATION_MODE_CHANGED");
    for (const auto& bad_val : nlohmann::json::array({"true", 1, nullptr, nlohmann::json::array(), nlohmann::json::object()})) {
        EXPECT_EQ(h.Call("JOG_KEEPALIVE", {{"deadman_held", bad_val}})["payload"]["error_code"], "INVALID_PAYLOAD");
    }
    ASSERT_EQ(h.Call("JOG_JOINT", {{"joint_idx", 0}, {"delta_rad", 0.25}, {"speed_scale", 0.25}})["type"], "JOG_JOINT_ACK");
    for (int i = 0; i < 15; ++i) ASSERT_EQ(h.runner.StepCycle(), jobs::MotionStatus::OK);
    const auto ka_t1_def = h.Call("JOG_KEEPALIVE");  // omitted => true
    ASSERT_EQ(ka_t1_def["type"], "JOG_KEEPALIVE_ACK");
    EXPECT_TRUE(ka_t1_def["payload"].value("deadman_held", false));
    for (int i = 0; i < 15; ++i) ASSERT_EQ(h.runner.StepCycle(), jobs::MotionStatus::OK);
    EXPECT_EQ(h.runner.State(), jobs::RunnerState::JOGGING);
    // Releasing deadman in T1 must stop immediately and NOT renew watchdog
    const auto ka_t1_rel = h.Call("JOG_KEEPALIVE", {{"deadman_held", false}});
    ASSERT_EQ(ka_t1_rel["type"], "JOG_KEEPALIVE_ACK");
    EXPECT_FALSE(ka_t1_rel["payload"].value("deadman_held", true));
    EXPECT_EQ(h.runner.State(), jobs::RunnerState::STOPPING_HOLD);
    ASSERT_EQ(h.runner.RunUntilSettled(1000ULL), jobs::MotionStatus::OK);

    // MANUAL_T2 JOG_KEEPALIVE contract (user_saf gate, ISO 13849-1 no auto-restart, E-stop fault)
    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "MANUAL_T2"}})["type"], "OPERATION_MODE_CHANGED");
    EXPECT_FALSE(h.runner.Interlocks().deadman_held);
    EXPECT_FALSE(h.runner.IsModeMotionPermitted());

    // Open safeguard fence via CONFIGURE_AUT_EXT_CELL -> T2 deadman hold MUST be rejected fail-closed
    ASSERT_EQ(h.Call("CONFIGURE_AUT_EXT_CELL", {{"user_saf_closed", false}})["type"], "AUT_EXT_CELL_CONFIGURED");
    EXPECT_FALSE(h.runner.Interlocks().user_saf_closed);
    EXPECT_EQ(h.Call("JOG_KEEPALIVE")["payload"]["error_code"], "MODE_FORBIDDEN");
    EXPECT_EQ(h.Call("JOG_KEEPALIVE", {{"deadman_held", true}})["payload"]["error_code"], "MODE_FORBIDDEN");
    EXPECT_FALSE(h.runner.Interlocks().deadman_held);

    // Close fence -> ISO 13849-1: deadman remains false until explicit JOG_KEEPALIVE(true/default)
    ASSERT_EQ(h.Call("CONFIGURE_AUT_EXT_CELL", {{"user_saf_closed", true}})["type"], "AUT_EXT_CELL_CONFIGURED");
    EXPECT_TRUE(h.runner.Interlocks().user_saf_closed);
    EXPECT_FALSE(h.runner.Interlocks().deadman_held);
    EXPECT_FALSE(h.runner.IsModeMotionPermitted());

    const auto ka_t2_on = h.Call("JOG_KEEPALIVE");  // default true arms T2 deadman + watchdog
    ASSERT_EQ(ka_t2_on["type"], "JOG_KEEPALIVE_ACK") << ka_t2_on.dump();
    EXPECT_TRUE(ka_t2_on["payload"].value("deadman_held", false));
    EXPECT_TRUE(h.runner.Interlocks().deadman_held);
    EXPECT_TRUE(h.runner.IsModeMotionPermitted());

    const auto ka_t2_off = h.Call("JOG_KEEPALIVE", {{"deadman_held", false}});
    ASSERT_EQ(ka_t2_off["type"], "JOG_KEEPALIVE_ACK");
    EXPECT_FALSE(ka_t2_off["payload"].value("deadman_held", true));
    EXPECT_FALSE(h.runner.Interlocks().deadman_held);
    EXPECT_FALSE(h.runner.IsModeMotionPermitted());

    // E-stop while T2 deadman held -> FAULT_LATCHED clears deadman and blocks JOG_KEEPALIVE
    ASSERT_EQ(h.Call("JOG_KEEPALIVE", {{"deadman_held", true}})["type"], "JOG_KEEPALIVE_ACK");
    h.fb.SetHardwareEstop(true);
    EXPECT_EQ(h.Call("JOG_KEEPALIVE")["payload"]["error_code"], "FAULT_LATCHED");
    EXPECT_EQ(h.Call("JOG_KEEPALIVE", {{"deadman_held", false}})["payload"]["error_code"], "FAULT_LATCHED");
    EXPECT_FALSE(h.runner.Interlocks().deadman_held);
    h.fb.SetHardwareEstop(false);
    ASSERT_EQ(h.Call("ACKNOWLEDGE_SAFETY_FAULT", {{"operator_confirmed", true}})["type"], "FAULT_ACKNOWLEDGED");
    EXPECT_FALSE(h.runner.Interlocks().deadman_held);
}

TEST(B24Debt01U2aIpcAutExtR3, UnitManualT2DryRunJobWeldAndBurstFullIpcLifecycle) {
    U2aHarness h("t2_full", 25000000ULL, true);
    h.SelectAndHome();
    h.ConfigureRecipe(120.0);
    h.SaveWaypointJob("wp_t2_fast", 0.25, 0.80);
    h.SaveCypWeldJob("cyp_t2_weld", 120.0);

    // Prepare Burst welding program & recipe #3 in T1 first
    ASSERT_EQ(h.Call("WELD_RECIPE_CATALOG_UPSERT", {{"slot", 3}, {"recipe_id", "r_t2_burst"}, {"wire_speed_m_min", 5.4},
                                                    {"voltage_v", 20.0}, {"current_a", 165.0}, {"travel_speed_mm_s", 14.0}})["type"],
              "WELD_RECIPE_UPSERTED");
    const std::string krl_weld = h.BuildWeldKrlSource();

    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "T2"}})["type"], "OPERATION_MODE_CHANGED");

    // 1A: All T1-only IPC commands forbidden in MANUAL_T2
    EXPECT_EQ(h.Call("JOG_JOINT", {{"joint_idx", 0}, {"delta_rad", 0.02}, {"speed_scale", 0.15}})["payload"]["error_code"], "MODE_FORBIDDEN");
    EXPECT_EQ(h.Call("JOG_CARTESIAN", {{"dx_mm", 5.0}, {"dy_mm", 0.0}, {"dz_mm", 0.0}, {"speed_scale", 0.15}})["payload"]["error_code"], "MODE_FORBIDDEN");
    EXPECT_EQ(h.Call("START_HOMING", {{"speed_scale", 0.15}})["payload"]["error_code"], "MODE_FORBIDDEN");
    EXPECT_EQ(h.Call("RECORD_WAYPOINT", {{"kind", "JOINT"}, {"speed_scale", 0.20}})["payload"]["error_code"], "MODE_FORBIDDEN");
    EXPECT_EQ(h.Call("CONFIGURE_TOOL_PAYLOAD", {{"mass_kg", 4.0}, {"cog_xyz_mm", {0, 0, 80}},
                                                {"principal_inertia_kgm2", {0.04, 0.04, 0.02}}, {"load_verified", true}})["payload"]["error_code"],
              "MODE_FORBIDDEN");
    EXPECT_EQ(h.Call("STEP_MODE_SET", {{"step_mode", "#BSTEP"}})["payload"]["error_code"], "MODE_FORBIDDEN");
    EXPECT_EQ(h.Call("STEP_BACKWARD_HOLD_LEASE", {{"lease_ms", 100}, {"speed_mm_s", 40.0}})["payload"]["error_code"], "MODE_FORBIDDEN");
    EXPECT_EQ(h.Call("BLOCK_SELECT_LINE", {{"line_no", 1}, {"bco_confirmed", true}})["payload"]["error_code"], "MODE_FORBIDDEN");
    EXPECT_EQ(h.Call("SET_DIGITAL_OUTPUT_SAFE", {{"pin", 5}, {"value", true}})["payload"]["error_code"], "MODE_FORBIDDEN");
    // 3A: VLA ACTIVE_LEAF_SKILL forbidden in T2 even with deadman held
    ASSERT_EQ(h.Call("JOG_KEEPALIVE", {{"deadman_held", true}})["type"], "JOG_KEEPALIVE_ACK");
    EXPECT_EQ(h.Call("ARM_VLA_STREAM", {{"lane", "ACTIVE_LEAF_SKILL"}, {"operator_confirmed", true}})["payload"]["error_code"], "MODE_FORBIDDEN");
    ASSERT_EQ(h.Call("JOG_KEEPALIVE", {{"deadman_held", false}})["type"], "JOG_KEEPALIVE_ACK");

    // A. Waypoint job at programmed speed (0.80 > T1 cap 0.25): LOAD_JOB succeeds, deadman & dry-run required
    ASSERT_EQ(h.Call("LOAD_JOB", {{"job_id", "wp_t2_fast"}})["type"], "JOB_LOADED");
    EXPECT_EQ(h.Call("START_JOB", {{"allow_t1_dry_run", true}})["payload"]["error_code"], "MODE_FORBIDDEN");  // deadman false
    ASSERT_EQ(h.Call("JOG_KEEPALIVE", {{"deadman_held", true}})["type"], "JOG_KEEPALIVE_ACK");
    EXPECT_EQ(h.Call("START_JOB", {{"allow_t1_dry_run", false}})["payload"]["error_code"], "MODE_FORBIDDEN");  // live forbidden
    ASSERT_EQ(h.Call("START_JOB", {{"allow_t1_dry_run", true}})["type"], "JOB_STARTED");
    for (int i = 0; i < 20; ++i) {
        if ((i % 10) == 0) ASSERT_EQ(h.Call("JOG_KEEPALIVE")["type"], "JOG_KEEPALIVE_ACK");
        h.StepAll1ms();
    }
    // Pause -> releasing deadman while PAUSED must NOT abort job; Resume requires re-holding deadman
    ASSERT_EQ(h.Call("PAUSE_JOB")["type"], "JOB_PAUSED");
    for (int i = 0; i < 400 && h.jobs.State() != jobs::JobState::PAUSED; ++i) h.StepAll1ms();
    ASSERT_EQ(h.jobs.State(), jobs::JobState::PAUSED);
    ASSERT_EQ(h.Call("JOG_KEEPALIVE", {{"deadman_held", false}})["type"], "JOG_KEEPALIVE_ACK");
    EXPECT_EQ(h.jobs.State(), jobs::JobState::PAUSED);
    EXPECT_EQ(h.Call("RESUME_JOB")["payload"]["error_code"], "MODE_FORBIDDEN");
    ASSERT_EQ(h.Call("JOG_KEEPALIVE", {{"deadman_held", true}})["type"], "JOG_KEEPALIVE_ACK");
    ASSERT_EQ(h.Call("RESUME_JOB")["type"], "JOB_RESUMED");
    // Mid-motion immediate deadman release + bounce attempt while braking MUST stay blocked until IDLE
    for (int i = 0; i < 15; ++i) h.StepAll1ms();
    ASSERT_EQ(h.runner.State(), jobs::RunnerState::TRAJECTORY_ACTIVE);
    ASSERT_EQ(h.Call("JOG_KEEPALIVE", {{"deadman_held", false}})["type"], "JOG_KEEPALIVE_ACK");
    EXPECT_EQ(h.runner.State(), jobs::RunnerState::STOPPING_HOLD);
    EXPECT_EQ(h.Call("JOG_KEEPALIVE", {{"deadman_held", true}})["payload"]["error_code"], "MODE_FORBIDDEN");
    for (int i = 0; i < 500 && h.runner.State() != jobs::RunnerState::IDLE; ++i) h.StepAll1ms();
    EXPECT_EQ(h.runner.State(), jobs::RunnerState::IDLE);
    EXPECT_EQ(h.jobs.State(), jobs::JobState::ABORTED);

    // Watchdog timeout in T2 dry-run aborts job automatically
    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "T1"}})["type"], "OPERATION_MODE_CHANGED");
    ASSERT_EQ(h.Call("START_HOMING", {{"speed_scale", 0.25}})["type"], "HOMING_STATE");
    ASSERT_EQ(h.runner.RunUntilSettled(2000ULL), jobs::MotionStatus::OK);
    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "T2"}})["type"], "OPERATION_MODE_CHANGED");
    ASSERT_EQ(h.Call("LOAD_JOB", {{"job_id", "wp_t2_fast"}})["type"], "JOB_LOADED");
    ASSERT_EQ(h.Call("JOG_KEEPALIVE")["type"], "JOG_KEEPALIVE_ACK");
    ASSERT_EQ(h.Call("START_JOB", {{"allow_t1_dry_run", true}})["type"], "JOB_STARTED");
    for (int i = 0; i < 40; ++i) h.StepAll1ms();  // > 25 ms watchdog without JOG_KEEPALIVE
    EXPECT_FALSE(h.runner.Interlocks().deadman_held);
    for (int i = 0; i < 500 && h.runner.State() != jobs::RunnerState::IDLE; ++i) h.StepAll1ms();
    EXPECT_EQ(h.jobs.State(), jobs::JobState::ABORTED);

    // B. Imported CypWeld job in MANUAL_T2: live forbidden, dry-run permitted with 0 live arc, $USER_SAF cuts immediately
    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "T1"}})["type"], "OPERATION_MODE_CHANGED");
    ASSERT_EQ(h.Call("START_HOMING", {{"speed_scale", 0.25}})["type"], "HOMING_STATE");
    ASSERT_EQ(h.runner.RunUntilSettled(2000ULL), jobs::MotionStatus::OK);
    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "MANUAL_T2"}})["type"], "OPERATION_MODE_CHANGED");
    ASSERT_EQ(h.Call("IMPORT_WELD_JOB", {{"job_id", "cyp_t2_weld"}})["type"], "WELD_JOB_IMPORTED");
    ASSERT_EQ(h.Call("JOG_KEEPALIVE", {{"deadman_held", true}})["type"], "JOG_KEEPALIVE_ACK");
    EXPECT_EQ(h.Call("START_JOB", {{"allow_t1_dry_run", false}})["payload"]["error_code"], "MODE_FORBIDDEN");
    EXPECT_EQ(h.Call("WELD_ARC_START", {{"dry_run", false}})["payload"]["error_code"], "MODE_FORBIDDEN");
    h.wp.ResetLatches();
    ASSERT_EQ(h.Call("START_JOB", {{"allow_t1_dry_run", true}})["type"], "JOB_STARTED");
    bool saw_t2_dry_arc_state = false;
    for (int i = 0; i < 8000 && h.jobs.State() == jobs::JobState::RUNNING; ++i) {
        if ((i % 10) == 0) ASSERT_EQ(h.Call("JOG_KEEPALIVE")["type"], "JOG_KEEPALIVE_ACK");
        h.StepAll1ms();
        EXPECT_FALSE(h.wp.LastCommand().arc_enable_cmd);
        EXPECT_FALSE(h.wp.LastCommand().gas_valve_cmd);
        EXPECT_FALSE(h.wp.ever_arc_enabled);
        EXPECT_FALSE(h.wp.ever_gas_enabled);
        if (h.weld.ProcessController().State() == welding::WeldState::ARC_ACTIVE && h.weld.ProcessController().IsDryRunActive()) {
            saw_t2_dry_arc_state = true;
            // Open safeguard mid-seam via STEP_AUT_EXT_PLC_IO -> immediate cut!
            ASSERT_EQ(h.Call("STEP_AUT_EXT_PLC_IO", {{"user_saf_closed", false}, {"move_enable", true}, {"drives_off_n", true},
                                                     {"drives_on", false}, {"conf_mess", false}, {"pgno_valid", false},
                                                     {"ext_start", false}, {"pgno_bits", 0}})["type"],
                      "AUT_EXT_PLC_STEPPED");
            break;
        }
    }
    EXPECT_TRUE(saw_t2_dry_arc_state);
    EXPECT_FALSE(h.runner.Interlocks().user_saf_closed);
    EXPECT_FALSE(h.runner.Interlocks().deadman_held);
    for (int i = 0; i < 500 && h.runner.State() != jobs::RunnerState::IDLE; ++i) h.StepAll1ms();
    ASSERT_EQ(h.Call("CONFIGURE_AUT_EXT_CELL", {{"user_saf_closed", true}})["type"], "AUT_EXT_CELL_CONFIGURED");

    // C. Burst welding program in MANUAL_T2: non-dry-run forbidden, dry-run runs with 0 live arc, release/fence cuts WAITING_IO & RUNNING
    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "T1"}})["type"], "OPERATION_MODE_CHANGED");
    ASSERT_EQ(h.Call("START_HOMING", {{"speed_scale", 0.25}})["type"], "HOMING_STATE");
    ASSERT_EQ(h.runner.RunUntilSettled(2000ULL), jobs::MotionStatus::OK);
    ASSERT_EQ(h.Call("WELD_SET_DRY_RUN", {{"dry_run", false}})["type"], "WELD_DRY_RUN_UPDATED");
    ASSERT_EQ(h.Call("SELECT_PROGRAM_BCO", {{"program_id", "t2_burst_w"}, {"src_source", krl_weld}, {"bco_confirmed", true}})["type"],
              "PROGRAM_BCO_SELECTED");
    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "MANUAL_T2"}})["type"], "OPERATION_MODE_CHANGED");
    const auto r_nodry = h.Call("START_JOB");
    EXPECT_EQ(r_nodry["payload"]["error_code"], "MODE_FORBIDDEN");
    EXPECT_EQ(r_nodry["payload"]["detail"], "t2_requires_dry_run");
    EXPECT_EQ(h.Call("START_JOB", {{"allow_t1_dry_run", true}})["payload"]["error_code"], "MODE_FORBIDDEN");  // deadman false
    EXPECT_FALSE(h.ctx.Orchestrator().Snapshot().dry_run);  // rolled back cleanly on failed start!

    ASSERT_EQ(h.Call("JOG_KEEPALIVE", {{"deadman_held", true}})["type"], "JOG_KEEPALIVE_ACK");
    h.wp.ResetLatches();
    ASSERT_EQ(h.Call("START_JOB", {{"allow_t1_dry_run", true}})["type"], "JOB_STARTED");
    for (int i = 0; i < 25; ++i) {
        if ((i % 10) == 0) ASSERT_EQ(h.Call("JOG_KEEPALIVE")["type"], "JOG_KEEPALIVE_ACK");
        h.StepAll1ms();
        EXPECT_FALSE(h.wp.LastCommand().arc_enable_cmd);
        EXPECT_FALSE(h.wp.LastCommand().gas_valve_cmd);
        EXPECT_FALSE(h.wp.ever_arc_enabled);
        EXPECT_FALSE(h.wp.ever_gas_enabled);
        EXPECT_FALSE(h.ctx.Orchestrator().Snapshot().arc_enable_cmd);
    }
    // Immediate deadman release cuts Burst immediately to IDLE
    ASSERT_EQ(h.Call("JOG_KEEPALIVE", {{"deadman_held", false}})["type"], "JOG_KEEPALIVE_ACK");
    EXPECT_EQ(h.Call("GET_STATUS")["payload"]["orchestrator_state"], "IDLE");
    EXPECT_EQ(h.runner.State(), jobs::RunnerState::IDLE);

    // Burst WAITING_IO in T2 cut immediately by JOG_KEEPALIVE(false) and by STEP_AUT_EXT_PLC_IO(user_saf_closed=false)
    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "T1"}})["type"], "OPERATION_MODE_CHANGED");
    ASSERT_EQ(h.Call("SELECT_PROGRAM_BCO", {{"program_id", "t2_wait"}, {"src_source", "DEF W()\n  WAIT FOR $IN[11]==TRUE\n  $OUT[12]=TRUE\nEND\n"}, {"bco_confirmed", true}})["type"],
              "PROGRAM_BCO_SELECTED");
    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "MANUAL_T2"}})["type"], "OPERATION_MODE_CHANGED");
    ASSERT_EQ(h.Call("JOG_KEEPALIVE", {{"deadman_held", true}})["type"], "JOG_KEEPALIVE_ACK");
    ASSERT_EQ(h.Call("START_JOB", {{"allow_t1_dry_run", true}})["type"], "JOB_STARTED");
    EXPECT_EQ(h.Call("GET_STATUS")["payload"]["orchestrator_state"], "WAITING_IO");
    ASSERT_EQ(h.Call("JOG_KEEPALIVE", {{"deadman_held", false}})["type"], "JOG_KEEPALIVE_ACK");
    EXPECT_EQ(h.Call("GET_STATUS")["payload"]["orchestrator_state"], "IDLE");

    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "T1"}})["type"], "OPERATION_MODE_CHANGED");
    ASSERT_EQ(h.Call("SELECT_PROGRAM_BCO", {{"program_id", "t2_wait2"}, {"src_source", "DEF W()\n  WAIT FOR $IN[11]==TRUE\n  $OUT[12]=TRUE\nEND\n"}, {"bco_confirmed", true}})["type"],
              "PROGRAM_BCO_SELECTED");
    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "MANUAL_T2"}})["type"], "OPERATION_MODE_CHANGED");
    ASSERT_EQ(h.Call("JOG_KEEPALIVE", {{"deadman_held", true}})["type"], "JOG_KEEPALIVE_ACK");
    ASSERT_EQ(h.Call("START_JOB", {{"allow_t1_dry_run", true}})["type"], "JOB_STARTED");
    EXPECT_EQ(h.Call("GET_STATUS")["payload"]["orchestrator_state"], "WAITING_IO");
    ASSERT_EQ(h.Call("STEP_AUT_EXT_PLC_IO", {{"user_saf_closed", false}, {"move_enable", true}, {"drives_off_n", true},
                                             {"drives_on", false}, {"conf_mess", false}, {"pgno_valid", false},
                                             {"ext_start", false}, {"pgno_bits", 0}})["type"],
              "AUT_EXT_PLC_STEPPED");
    EXPECT_EQ(h.Call("GET_STATUS")["payload"]["orchestrator_state"], "IDLE");
}

TEST(B24Debt01U2aIpcAutExtR3, UnitExtNativeModeAutExtPlcSyncLiveWeldBurstAndIso13849) {
    U2aHarness h("ext_full", 250000000ULL, true);
    h.SelectAndHome();
    h.ConfigureRecipe(120.0);
    h.SaveWaypointJob("wp_ext_01", 0.16, 0.80);
    h.SaveCypWeldJob("cyp_ext_01", 120.0);
    ASSERT_EQ(h.Call("WELD_RECIPE_CATALOG_UPSERT", {{"slot", 3}, {"recipe_id", "r_ext_burst"}, {"wire_speed_m_min", 5.4},
                                                    {"voltage_v", 20.0}, {"current_a", 165.0}, {"travel_speed_mm_s", 14.0}})["type"],
              "WELD_RECIPE_UPSERTED");
    const std::string krl_weld = h.BuildWeldKrlSource();

    // 1. Shipping 1025 move_enable MUST keep native EXT fail-closed
    ASSERT_EQ(h.Call("CONFIGURE_AUT_EXT_CELL", {{"user_saf_closed", true}, {"aut_ext_enabled", false},
                                                {"move_enable_input_index", 1025}, {"check_move_enable", true},
                                                {"allowlist", nlohmann::json::array({{{"pgno", 3}, {"job_id", "cyp_ext_01"}}})}})["type"],
              "AUT_EXT_CELL_CONFIGURED");
    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "AUT_EXT"}})["type"], "OPERATION_MODE_CHANGED");
    const auto r_ship = h.Call("STEP_AUT_EXT_PLC_IO", {{"user_saf_closed", true}, {"move_enable", true}, {"drives_off_n", true},
                                                       {"drives_on", true}, {"conf_mess", true}, {"pgno_valid", false},
                                                       {"ext_start", false}, {"pgno_bits", 0}});
    ASSERT_EQ(r_ship["type"], "AUT_EXT_PLC_STEPPED");
    EXPECT_EQ(r_ship["payload"]["aut_ext_fault_code"], "SHIPPING_1025_MOVE_ENABLE_BLOCKED");
    EXPECT_FALSE(r_ship["payload"].value("aut_ext_motion_permitted", true));
    EXPECT_FALSE(h.runner.Interlocks().aut_ext_motion_permitted);

    // 2. Configure valid AUT_EXT right inside EXT mode (aut_ext_enabled=false proves native EXT works independently)
    ASSERT_EQ(h.Call("CONFIGURE_AUT_EXT_CELL", {{"user_saf_closed", true}, {"aut_ext_enabled", false},
                                                {"move_enable_input_index", 101}, {"pgno_type", "BINARY"},
                                                {"pgno_length", 8}, {"pgno_parity", "EVEN"},
                                                {"allowlist", nlohmann::json::array({{{"pgno", 3}, {"job_id", "cyp_ext_01"}},
                                                                                     {{"pgno", 5}, {"job_id", "wp_ext_01"}}})}})["type"],
              "AUT_EXT_CELL_CONFIGURED");
    ASSERT_EQ(h.Call("IMPORT_WELD_JOB", {{"job_id", "cyp_ext_01"}})["type"], "WELD_JOB_IMPORTED");
    // Before PLC handshake: START_JOB and WELD_ARC_START MUST fail-closed
    EXPECT_EQ(h.Call("START_JOB", {{"allow_t1_dry_run", false}})["payload"]["error_code"], "PREFLIGHT_FAILED");
    EXPECT_EQ(h.Call("WELD_ARC_START", {{"dry_run", false}})["payload"]["error_code"], "MODE_FORBIDDEN");

    // Complete PLC handshake -> runner.aut_ext_motion_permitted becomes true
    h.CompleteAutExtHandshake();
    EXPECT_TRUE(h.runner.Interlocks().aut_ext_motion_permitted);
    EXPECT_TRUE(h.runner.IsModeMotionPermitted());

    // 3A: Even with full EXT permission + user_saf_closed, VLA ACTIVE_LEAF_SKILL remains AUTO-only!
    EXPECT_EQ(h.Call("ARM_VLA_STREAM", {{"lane", "ACTIVE_LEAF_SKILL"}, {"operator_confirmed", true}})["payload"]["error_code"], "MODE_FORBIDDEN");

    // Trigger live CypWeld job in native EXT via PLC ext_start
    const auto r_trig = h.Call("STEP_AUT_EXT_PLC_IO", {{"user_saf_closed", true}, {"move_enable", true}, {"drives_off_n", true},
                                                       {"drives_on", false}, {"conf_mess", false}, {"pgno_valid", true},
                                                       {"ext_start", true}, {"pgno_bits", 3}, {"pgno_parity_bit", false}});
    ASSERT_EQ(r_trig["type"], "AUT_EXT_PLC_STEPPED") << r_trig.dump();
    ASSERT_TRUE(r_trig["payload"].value("start_triggered", false));
    ASSERT_TRUE(r_trig["payload"].value("pro_act", false));
    bool saw_ext_live_arc = false;
    for (int i = 0; i < 8000 && h.jobs.State() == jobs::JobState::RUNNING; ++i) {
        h.StepAll1ms();
        if (h.weld.ProcessController().State() == welding::WeldState::ARC_ACTIVE && !h.weld.ProcessController().IsDryRunActive() &&
            h.wp.LastCommand().arc_enable_cmd) {
            saw_ext_live_arc = true;
            // Mid-weld PLC drops move_enable -> immediate cut & ISO 13849-1 latch!
            const auto r_drop = h.Call("STEP_AUT_EXT_PLC_IO", {{"user_saf_closed", true}, {"move_enable", false}, {"drives_off_n", true},
                                                               {"drives_on", false}, {"conf_mess", false}, {"pgno_valid", false},
                                                               {"ext_start", false}, {"pgno_bits", 0}});
            ASSERT_EQ(r_drop["type"], "AUT_EXT_PLC_STEPPED");
            EXPECT_FALSE(r_drop["payload"].value("pro_act", true));
            EXPECT_FALSE(r_drop["payload"].value("peri_rdy", true));
            EXPECT_TRUE(r_drop["payload"].value("stopmess", false));
            EXPECT_FALSE(r_drop["payload"].value("aut_ext_motion_permitted", true));
            EXPECT_FALSE(h.wp.LastCommand().arc_enable_cmd);
            EXPECT_FALSE(h.runner.Interlocks().aut_ext_motion_permitted);
            break;
        }
    }
    EXPECT_TRUE(saw_ext_live_arc);
    for (int i = 0; i < 600 && (h.runner.State() != jobs::RunnerState::IDLE || h.weld.ProcessController().State() != welding::WeldState::IDLE); ++i) h.StepAll1ms();

    // ISO 13849-1 no auto-restart: restoring move_enable=true without drives_on/conf_mess rising edge stays blocked
    const auto r_noauto = h.Call("STEP_AUT_EXT_PLC_IO", {{"user_saf_closed", true}, {"move_enable", true}, {"drives_off_n", true},
                                                         {"drives_on", false}, {"conf_mess", false}, {"pgno_valid", false},
                                                         {"ext_start", false}, {"pgno_bits", 0}});
    ASSERT_EQ(r_noauto["type"], "AUT_EXT_PLC_STEPPED");
    EXPECT_FALSE(r_noauto["payload"].value("aut_ext_motion_permitted", true));
    EXPECT_EQ(h.Call("START_JOB", {{"allow_t1_dry_run", false}})["payload"]["error_code"], "PREFLIGHT_FAILED");

    // Re-home in T1 -> switch to EXT -> verify mode switch resets aut_ext peri_rdy -> handshake -> live Burst weld in EXT
    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "T1"}})["type"], "OPERATION_MODE_CHANGED");
    ASSERT_EQ(h.Call("START_HOMING", {{"speed_scale", 0.25}})["type"], "HOMING_STATE");
    ASSERT_EQ(h.runner.RunUntilSettled(2000ULL), jobs::MotionStatus::OK);
    ASSERT_EQ(h.Call("WELD_SET_DRY_RUN", {{"dry_run", false}})["type"], "WELD_DRY_RUN_UPDATED");
    ASSERT_EQ(h.Call("SELECT_PROGRAM_BCO", {{"program_id", "ext_burst_w"}, {"src_source", krl_weld}, {"bco_confirmed", true}})["type"],
              "PROGRAM_BCO_SELECTED");
    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "EXT"}})["type"], "OPERATION_MODE_CHANGED");
    EXPECT_FALSE(h.Call("GET_WAVE7_CELL_SPLINE_STATE")["payload"].value("peri_rdy", true));
    EXPECT_EQ(h.Call("START_JOB")["payload"]["error_code"], "PREFLIGHT_FAILED");  // before PLC handshake

    h.CompleteAutExtHandshake();
    ASSERT_EQ(h.Call("START_JOB")["type"], "JOB_STARTED");
    for (int i = 0; i < 65; ++i) h.StepAll1ms();
    const auto ws_ext = h.Call("GET_WELD_STATE")["payload"];
    EXPECT_EQ(ws_ext["weld_state"], "ARC_ACTIVE");
    EXPECT_TRUE(ws_ext.value("arc_cmd", false));
    EXPECT_TRUE(ws_ext.value("arc_on", false));
    // Pause mid-seam in EXT -> ACK + PREPARE_SEAM_OVERLAP_RESTART works in EXT!
    ASSERT_EQ(h.Call("WELD_ARC_STOP")["type"], "WELD_STATE");
    for (int i = 0; i < 400 && h.Call("GET_STATUS")["payload"]["orchestrator_state"] != "PAUSED"; ++i) h.StepAll1ms();
    ASSERT_EQ(h.Call("GET_STATUS")["payload"]["orchestrator_state"], "PAUSED");
    ASSERT_EQ(h.Call("WELD_ACK_INTERRUPT", {{"operator_confirmed", true}})["type"], "WELD_INTERRUPT_ACKED");
    ASSERT_EQ(h.Call("PREPARE_SEAM_OVERLAP_RESTART")["type"], "SEAM_OVERLAP_RESTART_PREPARED");
    ASSERT_EQ(h.Call("RESUME_JOB")["type"], "JOB_RESUMED");
    for (int i = 0; i < 25; ++i) h.StepAll1ms();
    // PLC drops drives_off_n=false mid-burst in EXT -> immediate cut & arc killed
    const auto r_doff = h.Call("STEP_AUT_EXT_PLC_IO", {{"user_saf_closed", true}, {"move_enable", true}, {"drives_off_n", false},
                                                       {"drives_on", false}, {"conf_mess", false}, {"pgno_valid", false},
                                                       {"ext_start", false}, {"pgno_bits", 0}});
    ASSERT_EQ(r_doff["type"], "AUT_EXT_PLC_STEPPED");
    EXPECT_FALSE(r_doff["payload"].value("aut_ext_motion_permitted", true));
    EXPECT_EQ(h.Call("GET_STATUS")["payload"]["orchestrator_state"], "IDLE");
    EXPECT_FALSE(h.wp.LastCommand().arc_enable_cmd);

    // ISO 13849-1 fence toggle via CONFIGURE_AUT_EXT_CELL in EXT must trip aut_ext and NOT auto-rearm
    h.CompleteAutExtHandshake();
    ASSERT_TRUE(h.runner.Interlocks().aut_ext_motion_permitted);
    ASSERT_EQ(h.Call("CONFIGURE_AUT_EXT_CELL", {{"user_saf_closed", false}})["type"], "AUT_EXT_CELL_CONFIGURED");
    EXPECT_FALSE(h.runner.Interlocks().aut_ext_motion_permitted);
    EXPECT_FALSE(h.Call("GET_WAVE7_CELL_SPLINE_STATE")["payload"].value("peri_rdy", true));
    ASSERT_EQ(h.Call("CONFIGURE_AUT_EXT_CELL", {{"user_saf_closed", true}})["type"], "AUT_EXT_CELL_CONFIGURED");
    EXPECT_FALSE(h.runner.Interlocks().aut_ext_motion_permitted);
    EXPECT_FALSE(h.Call("GET_WAVE7_CELL_SPLINE_STATE")["payload"].value("peri_rdy", true));

    // E-stop + ACKNOWLEDGE_SAFETY_FAULT resets aut_ext peri_rdy and keeps EXT fail-closed
    h.CompleteAutExtHandshake();
    ASSERT_TRUE(h.runner.Interlocks().aut_ext_motion_permitted);
    h.fb.SetHardwareEstop(true);
    (void)h.runner.StepCycle();
    ASSERT_EQ(h.runner.State(), jobs::RunnerState::FAULT_LATCHED);
    h.fb.SetHardwareEstop(false);
    ASSERT_EQ(h.Call("ACKNOWLEDGE_SAFETY_FAULT", {{"operator_confirmed", true}})["type"], "FAULT_ACKNOWLEDGED");
    EXPECT_FALSE(h.runner.Interlocks().aut_ext_motion_permitted);
    EXPECT_FALSE(h.Call("GET_WAVE7_CELL_SPLINE_STATE")["payload"].value("peri_rdy", true));
}

TEST(B24Debt01U2aIpcAutExtR3, UnitContinuousWeldT2ExtAndMidSeamInterlockAbortGuard) {
    U2aHarness h("cont_weld", 250000000ULL);
    h.SelectAndHome();
    h.ConfigureRecipe(40.0);
    ASSERT_EQ(h.Call("CONFIGURE_AUT_EXT_CELL", {{"user_saf_closed", true}, {"aut_ext_enabled", false},
                                                {"move_enable_input_index", 101}, {"pgno_type", "BINARY"},
                                                {"pgno_length", 8}, {"pgno_parity", "EVEN"},
                                                {"allowlist", nlohmann::json::array({{{"pgno", 1}, {"job_id", "cont_u2a"}}})}})["type"],
              "AUT_EXT_CELL_CONFIGURED");

    // Build continuous weld request from home pose
    const auto q0 = h.runner.CurrentAllJointPositions();
    std::array<double, 3> xyz{}, rpy{};
    ASSERT_TRUE(planning::ComputeAuthoritativeTcpPose11(h.runner.Package(), h.jobs.ActiveToolSnapshot(), q0, xyz, rpy));
    const double cr = std::cos(rpy[0] * 0.5), sr = std::sin(rpy[0] * 0.5);
    const double cp = std::cos(rpy[1] * 0.5), sp = std::sin(rpy[1] * 0.5);
    const double cy = std::cos(rpy[2] * 0.5), sy = std::sin(rpy[2] * 0.5);
    const nlohmann::json q_wxyz{cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
                                cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy};
    const nlohmann::json cont_req{
        {"job_id", "cont_u2a"},
        {"seam_start_pose", {{"pos_mm", {xyz[0], xyz[1], xyz[2]}}, {"quat_wxyz", q_wxyz}}},
        {"approach_offset_mm", {0.0, 0.0, 8.0}},
        {"retract_offset_mm", {0.0, 0.0, 8.0}},
        {"segments", nlohmann::json::array({{{"kind", "MOVE_L"},
                                             {"target_pose", {{"pos_mm", {xyz[0] + 15.0, xyz[1], xyz[2]}}, {"quat_wxyz", q_wxyz}}},
                                             {"v_max_mm_s", 40.0}}})}};

    // Plan in T1 -> run dry-run in MANUAL_T2 (live forbidden, dry-run succeeds with 0 arc)
    ASSERT_EQ(h.Call("PLAN_CONTINUOUS_WELD_JOB", cont_req)["type"], "CONTINUOUS_WELD_JOB_PLANNED");
    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "MANUAL_T2"}})["type"], "OPERATION_MODE_CHANGED");
    ASSERT_EQ(h.Call("JOG_KEEPALIVE", {{"deadman_held", true}})["type"], "JOG_KEEPALIVE_ACK");
    EXPECT_EQ(h.Call("START_JOB", {{"allow_t1_dry_run", false}})["payload"]["error_code"], "MODE_FORBIDDEN");
    h.wp.ResetLatches();
    ASSERT_EQ(h.Call("START_JOB", {{"allow_t1_dry_run", true}})["type"], "JOB_STARTED");
    for (int i = 0; i < 6000 && h.jobs.State() == jobs::JobState::RUNNING; ++i) {
        if ((i % 20) == 0) ASSERT_EQ(h.Call("JOG_KEEPALIVE")["type"], "JOG_KEEPALIVE_ACK");
        h.StepAll1ms();
        EXPECT_FALSE(h.wp.LastCommand().arc_enable_cmd);
        EXPECT_FALSE(h.wp.ever_arc_enabled);
        EXPECT_FALSE(h.wp.ever_gas_enabled);
    }
    EXPECT_EQ(h.jobs.State(), jobs::JobState::COMPLETED);

    // Re-home -> switch to EXT -> direct out-of-band interlock drop mid-seam MUST abort arc immediately (no CRATER_FILL leak)
    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "T1"}})["type"], "OPERATION_MODE_CHANGED");
    ASSERT_EQ(h.Call("START_HOMING", {{"speed_scale", 0.25}})["type"], "HOMING_STATE");
    ASSERT_EQ(h.runner.RunUntilSettled(2000ULL), jobs::MotionStatus::OK);
    // Configure recipe with non-zero crater_fill_ms to prove interlock drop aborts instead of entering CRATER_FILL!
    ASSERT_EQ(h.Call("SET_WELD_RECIPE", {{"recipe_id", "mig_crater"}, {"wire_feed_mm_min", 6000.0}, {"voltage_v", 21.0},
                                         {"current_a", 175.0}, {"travel_speed_mm_s", 40.0},
                                         {"crater_wire_feed_mm_min", 3000.0}, {"crater_voltage_v", 16.0},
                                         {"preflow_ms", 2.0}, {"crater_fill_ms", 80.0}, {"postflow_ms", 5.0}})["type"],
              "WELD_RECIPE_ACK");
    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "EXT"}})["type"], "OPERATION_MODE_CHANGED");
    ASSERT_EQ(h.Call("PLAN_CONTINUOUS_WELD_JOB", cont_req)["type"], "CONTINUOUS_WELD_JOB_PLANNED");
    EXPECT_EQ(h.Call("START_JOB", {{"allow_t1_dry_run", false}})["payload"]["error_code"], "PREFLIGHT_FAILED");
    h.CompleteAutExtHandshake();
    ASSERT_EQ(h.Call("START_JOB", {{"allow_t1_dry_run", false}})["type"], "JOB_STARTED");
    bool aborted_cleanly = false;
    for (int i = 0; i < 4000 && h.jobs.State() == jobs::JobState::RUNNING; ++i) {
        h.StepAll1ms();
        if (h.weld.ProcessController().State() == welding::WeldState::ARC_ACTIVE && h.wp.LastCommand().arc_enable_cmd) {
            h.runner.SetAutExtMotionPermitted(false);
            h.StepAll1ms();
            EXPECT_NE(h.weld.ProcessController().State(), welding::WeldState::CRATER_FILL);
            EXPECT_EQ(h.weld.ProcessController().State(), welding::WeldState::FAULT_LATCHED);
            EXPECT_EQ(h.weld.ProcessController().LastFaultCode(), welding::WeldFaultCode::FEED_HOLD_ABORT);
            EXPECT_FALSE(h.wp.LastCommand().arc_enable_cmd);
            aborted_cleanly = true;
            break;
        }
    }
    EXPECT_TRUE(aborted_cleanly);
}

// ============================================================================
// 2. PROPERTY TEST: Exhaustive 4 modes x user_saf x (deadman/aut_ext) x dry_run
// ============================================================================

TEST(B24Debt01U2aIpcAutExtR3, PropertyExhaustiveFourModesInterlockAndDryRunIpcMatrix) {
    U2aHarness h("prop_matrix", 250000000ULL);
    h.SelectAndHome();
    h.ConfigureRecipe(120.0);
    h.SaveWaypointJob("wp_prop", 0.08, 0.20);
    h.SaveCypWeldJob("cyp_prop", 120.0);
    ASSERT_EQ(h.Call("CONFIGURE_AUT_EXT_CELL", {{"user_saf_closed", true}, {"aut_ext_enabled", false},
                                                {"move_enable_input_index", 101}, {"pgno_type", "BINARY"},
                                                {"pgno_length", 8}, {"pgno_parity", "EVEN"},
                                                {"allowlist", nlohmann::json::array({{{"pgno", 1}, {"job_id", "wp_prop"}}})}})["type"],
              "AUT_EXT_CELL_CONFIGURED");
    ASSERT_EQ(h.Call("WELD_RECIPE_CATALOG_UPSERT", {{"slot", 3}, {"recipe_id", "r_prop"}, {"wire_speed_m_min", 5.4},
                                                    {"voltage_v", 20.0}, {"current_a", 165.0}, {"travel_speed_mm_s", 14.0}})["type"],
              "WELD_RECIPE_UPSERTED");
    const std::string krl_weld = h.BuildWeldKrlSource();

    const std::array<std::pair<const char*, jobs::OperationMode>, 4> modes{{
        {"MANUAL_T1", jobs::OperationMode::MANUAL_T1},
        {"MANUAL_T2", jobs::OperationMode::MANUAL_T2},
        {"AUTO", jobs::OperationMode::AUTO},
        {"AUT_EXT", jobs::OperationMode::EXT},
    }};
    int total_checks = 0, accepted_starts = 0, rejected_starts = 0;

    for (const auto& [mstr, m_enum] : modes) {
        for (bool usaf : {false, true}) {
            for (bool perm : {false, true}) {
                for (bool dry : {false, true}) {
                    // Reset to IDLE & home in T1
                    (void)h.Call("STOP_JOB");
                    h.SettleAll();
                    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "T1"}})["type"], "OPERATION_MODE_CHANGED");
                    ASSERT_EQ(h.Call("START_HOMING", {{"speed_scale", 0.25}})["type"], "HOMING_STATE");
                    ASSERT_EQ(h.runner.RunUntilSettled(2000ULL), jobs::MotionStatus::OK);
                    ASSERT_EQ(h.Call("CONFIGURE_AUT_EXT_CELL", {{"user_saf_closed", usaf}})["type"], "AUT_EXT_CELL_CONFIGURED");
                    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", mstr}})["type"], "OPERATION_MODE_CHANGED");

                    if (m_enum == jobs::OperationMode::MANUAL_T2 && perm && usaf) {
                        ASSERT_EQ(h.Call("JOG_KEEPALIVE", {{"deadman_held", true}})["type"], "JOG_KEEPALIVE_ACK");
                    } else if (m_enum == jobs::OperationMode::EXT && perm && usaf) {
                        h.CompleteAutExtHandshake();
                    }

                    const bool exp_job_ok = jobs::AllowsJobStart(m_enum, dry, h.runner.Interlocks()) && h.runner.IsModeMotionPermitted();
                    const bool exp_weld_ok = exp_job_ok && (dry || jobs::AllowsLiveWeldArc(m_enum));

                    // 1) Waypoint job START_JOB
                    ASSERT_EQ(h.Call("LOAD_JOB", {{"job_id", "wp_prop"}})["type"], "JOB_LOADED");
                    const auto r_wp = h.Call("START_JOB", {{"allow_t1_dry_run", dry}});
                    EXPECT_EQ(r_wp["type"] == "JOB_STARTED", exp_job_ok) << mstr << " usaf=" << usaf << " perm=" << perm << " dry=" << dry << " rep=" << r_wp.dump();
                    if (r_wp["type"] == "JOB_STARTED") {
                        ++accepted_starts;
                        ASSERT_EQ(h.Call("STOP_JOB")["type"], "JOB_STOPPED");
                        h.SettleAll();
                    } else {
                        ++rejected_starts;
                    }

                    // 2) Imported weld job START_JOB
                    const auto r_imp = h.Call("IMPORT_WELD_JOB", {{"job_id", "cyp_prop"}});
                    ASSERT_EQ(r_imp["type"], "WELD_JOB_IMPORTED") << mstr << " usaf=" << usaf << " perm=" << perm << " dry=" << dry << " rep=" << r_imp.dump();
                    const auto r_wd = h.Call("START_JOB", {{"allow_t1_dry_run", dry}});
                    EXPECT_EQ(r_wd["type"] == "JOB_STARTED", exp_weld_ok) << mstr << " usaf=" << usaf << " perm=" << perm << " dry=" << dry << " rep=" << r_wd.dump();
                    if (r_wd["type"] == "JOB_STARTED") {
                        h.wp.ResetLatches();
                        for (int k = 0; k < 20; ++k) h.StepAll1ms();
                        if (!jobs::AllowsLiveWeldArc(m_enum)) {
                            EXPECT_FALSE(h.wp.LastCommand().arc_enable_cmd);
                            EXPECT_FALSE(h.wp.ever_arc_enabled);
                            EXPECT_FALSE(h.wp.ever_gas_enabled);
                        }
                        ASSERT_EQ(h.Call("STOP_JOB")["type"], "JOB_STOPPED");
                        h.SettleAll();
                    }

                    // 3) Burst welding job START_JOB (select in T1, then re-enter mode & interlocks)
                    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "T1"}})["type"], "OPERATION_MODE_CHANGED");
                    ASSERT_EQ(h.Call("WELD_SET_DRY_RUN", {{"dry_run", false}})["type"], "WELD_DRY_RUN_UPDATED");
                    ASSERT_EQ(h.Call("SELECT_PROGRAM_BCO", {{"program_id", "b_prop"}, {"src_source", krl_weld}, {"bco_confirmed", true}})["type"],
                              "PROGRAM_BCO_SELECTED");
                    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", mstr}})["type"], "OPERATION_MODE_CHANGED");
                    if (m_enum == jobs::OperationMode::MANUAL_T2 && perm && usaf) {
                        ASSERT_EQ(h.Call("JOG_KEEPALIVE", {{"deadman_held", true}})["type"], "JOG_KEEPALIVE_ACK");
                    } else if (m_enum == jobs::OperationMode::EXT && perm && usaf) {
                        h.CompleteAutExtHandshake();
                    }
                    const auto r_bu = h.Call("START_JOB", {{"allow_t1_dry_run", dry}});
                    EXPECT_EQ(r_bu["type"] == "JOB_STARTED", exp_weld_ok) << "BURST " << mstr << " usaf=" << usaf << " perm=" << perm << " dry=" << dry << " rep=" << r_bu.dump();
                    if (r_bu["type"] == "JOB_STARTED") {
                        h.wp.ResetLatches();
                        for (int k = 0; k < 10; ++k) h.StepAll1ms();
                        if (!jobs::AllowsLiveWeldArc(m_enum)) {
                            EXPECT_FALSE(h.wp.LastCommand().arc_enable_cmd);
                            EXPECT_FALSE(h.wp.ever_arc_enabled);
                            EXPECT_FALSE(h.wp.ever_gas_enabled);
                        }
                        ASSERT_EQ(h.Call("STOP_JOB")["type"], "JOB_STOPPED");
                        h.SettleAll();
                    }
                    ++total_checks;
                }
            }
        }
    }
    EXPECT_EQ(total_checks, 32);
    EXPECT_GT(accepted_starts, 0);
    EXPECT_GT(rejected_starts, 0);
}

// ============================================================================
// 3. FUZZ TEST: 2,500 adversarial IPC commands + interleaved ticks
// ============================================================================

TEST(B24Debt01U2aIpcAutExtR3, FuzzTwoThousandAdversarialIpcModeKeepaliveAndAutExtSequences) {
    U2aHarness h("fuzz_u2a", 20000000ULL, true);
    h.SelectAndHome();
    h.ConfigureRecipe(40.0);
    h.SaveWaypointJob("wp_fz", 0.14, 0.50);
    h.SaveCypWeldJob("cyp_fz", 40.0);
    ASSERT_EQ(h.Call("CONFIGURE_AUT_EXT_CELL", {{"user_saf_closed", true}, {"aut_ext_enabled", false},
                                                {"move_enable_input_index", 101}, {"pgno_type", "BINARY"},
                                                {"pgno_length", 8}, {"pgno_parity", "EVEN"},
                                                {"allowlist", nlohmann::json::array({{{"pgno", 3}, {"job_id", "cyp_fz"}},
                                                                                     {{"pgno", 5}, {"job_id", "wp_fz"}}})}})["type"],
              "AUT_EXT_CELL_CONFIGURED");
    ASSERT_EQ(h.Call("WELD_RECIPE_CATALOG_UPSERT", {{"slot", 3}, {"recipe_id", "r_fz"}, {"wire_speed_m_min", 5.4},
                                                    {"voltage_v", 20.0}, {"current_a", 165.0}, {"travel_speed_mm_s", 14.0}})["type"],
              "WELD_RECIPE_UPSERTED");
    const std::string krl_weld = h.BuildWeldKrlSource();

    static constexpr const char* kModeChoices[] = {"MANUAL_T1", "T1", "MANUAL_T2", "T2", "AUTO", "AUT", "EXT", "AUT_EXT", "BAD_MODE"};
    std::mt19937_64 rng(20261210ULL);
    int t2_starts = 0, ext_starts = 0, saf_drops = 0, dm_releases = 0, bad_payloads = 0;
    int illegal_active_streak = 0;

    for (int step = 0; step < 2500; ++step) {
        const uint64_t r = rng();
        nlohmann::json rep;
        switch (r % 16u) {
            case 0:
            case 1:
                rep = h.Call("SET_OPERATION_MODE", {{"mode", kModeChoices[(r >> 4) % 9u]}});
                break;
            case 2:
            case 3: {
                const unsigned sub = static_cast<unsigned>((r >> 4) % 5u);
                if (sub == 0u) rep = h.Call("JOG_KEEPALIVE");
                else if (sub == 1u) rep = h.Call("JOG_KEEPALIVE", {{"deadman_held", true}});
                else if (sub == 2u) { rep = h.Call("JOG_KEEPALIVE", {{"deadman_held", false}}); if (rep["type"] == "JOG_KEEPALIVE_ACK") ++dm_releases; }
                else if (sub == 3u) rep = h.Call("JOG_KEEPALIVE", {{"deadman_held", "bad"}});
                else rep = h.Call("JOG_KEEPALIVE", {{"deadman_held", 1}});
                break;
            }
            case 4:
            case 5: {
                const bool usaf = ((r >> 4) & 3u) != 0u;
                const bool me = ((r >> 6) & 3u) != 0u;
                const bool doff = ((r >> 8) & 3u) != 0u;
                const bool don = ((r >> 10) & 1u) != 0u;
                const bool cm = ((r >> 11) & 1u) != 0u;
                const bool pv = ((r >> 12) & 1u) != 0u;
                const bool es = ((r >> 13) & 1u) != 0u;
                const uint64_t pg = ((r >> 14) & 1u) ? 3ULL : 5ULL;
                if (!usaf) ++saf_drops;
                rep = h.Call("STEP_AUT_EXT_PLC_IO", {{"user_saf_closed", usaf}, {"move_enable", me}, {"drives_off_n", doff},
                                                     {"drives_on", don}, {"conf_mess", cm}, {"pgno_valid", pv},
                                                     {"ext_start", es}, {"pgno_bits", pg}, {"pgno_parity_bit", false}});
                if (rep["type"] == "AUT_EXT_PLC_STEPPED" && rep["payload"].value("start_triggered", false) && h.runner.Mode() == jobs::OperationMode::EXT) ++ext_starts;
                break;
            }
            case 6:
                rep = h.Call("CONFIGURE_AUT_EXT_CELL", {{"user_saf_closed", ((r >> 4) & 3u) != 0u}, {"aut_ext_enabled", ((r >> 6) & 1u) != 0u}});
                break;
            case 7:
                rep = ((r >> 4) & 1u) ? h.Call("LOAD_JOB", {{"job_id", "wp_fz"}}) : h.Call("IMPORT_WELD_JOB", {{"job_id", "cyp_fz"}});
                break;
            case 8:
                rep = h.Call("SELECT_PROGRAM_BCO", {{"program_id", "b_fz"}, {"src_source", krl_weld}, {"bco_confirmed", true}});
                break;
            case 9:
            case 10: {
                const bool dry = ((r >> 4) & 1u) != 0u;
                rep = h.Call("START_JOB", {{"allow_t1_dry_run", dry}});
                if (rep["type"] == "JOB_STARTED") {
                    if (h.runner.Mode() == jobs::OperationMode::MANUAL_T2) ++t2_starts;
                    if (h.runner.Mode() == jobs::OperationMode::EXT) ++ext_starts;
                }
                break;
            }
            case 11:
                rep = ((r >> 4) & 1u) ? h.Call("PAUSE_JOB") : h.Call("RESUME_JOB");
                break;
            case 12:
                rep = h.Call("STOP_JOB");
                break;
            case 13:
                rep = h.Call("WELD_ARC_START", {{"dry_run", ((r >> 4) & 1u) != 0u}});
                break;
            case 14:
                rep = ((r >> 4) & 1u)
                          ? h.Call("JOG_JOINT", {{"joint_idx", 0}, {"delta_rad", 0.03}, {"speed_scale", 0.20}})
                          : h.Call("SET_DIGITAL_OUTPUT_SAFE", {{"pin", 5}, {"value", ((r >> 5) & 1u) != 0u}});
                break;
            default:
                rep = h.Call("ARM_VLA_STREAM", {{"lane", "ACTIVE_LEAF_SKILL"}, {"operator_confirmed", true}});
                break;
        }
        ASSERT_TRUE(rep.is_object());
        ASSERT_TRUE(rep.contains("type"));
        if (rep["type"] == "ERROR" && rep["payload"].value("error_code", "") == "INVALID_PAYLOAD") ++bad_payloads;

        // Recover any latched weld fault when idle so fuzz explores deep states
        if (h.weld.IsWeldFaultLatched() && h.runner.State() == jobs::RunnerState::IDLE) {
            (void)h.Call("ACKNOWLEDGE_SAFETY_FAULT", {{"operator_confirmed", true}});
        }

        const int ticks = 1 + static_cast<int>((r >> 20) % 4u);
        for (int t = 0; t < ticks; ++t) {
            if (!jobs::AllowsLiveWeldArc(h.runner.Mode())) h.wp.ResetLatches();
            h.StepAll1ms();
            // Hard safety invariant 1: ZERO live weld arc or gas pulse ever in MANUAL_T1 or MANUAL_T2
            if (!jobs::AllowsLiveWeldArc(h.runner.Mode())) {
                ASSERT_FALSE(h.wp.LastCommand().arc_enable_cmd) << "step=" << step << " mode=" << jobs::ToString(h.runner.Mode());
                ASSERT_FALSE(h.wp.ever_arc_enabled) << "step=" << step << " mode=" << jobs::ToString(h.runner.Mode());
                ASSERT_FALSE(h.wp.ever_gas_enabled) << "step=" << step << " mode=" << jobs::ToString(h.runner.Mode());
                ASSERT_FALSE(h.ctx.Orchestrator().Snapshot().arc_enable_cmd) << "step=" << step;
            }
            // Hard safety invariant 2: VLA ACTIVE never armed outside AUTO (3A)
            if (h.runner.Mode() != jobs::OperationMode::AUTO && h.ctx.VlaMod() != nullptr) {
                ASSERT_FALSE(h.ctx.VlaMod()->IsVlaStreamActive()) << "step=" << step;
            }
            // Hard safety invariant 3: TRAJECTORY_ACTIVE must NEVER persist when interlock is not permitted (streak == 0)
            if (h.runner.State() == jobs::RunnerState::TRAJECTORY_ACTIVE && !h.runner.IsModeMotionPermitted()) {
                ++illegal_active_streak;
                ASSERT_EQ(illegal_active_streak, 0) << "step=" << step;
            } else {
                illegal_active_streak = 0;
            }
        }
        // Hard safety invariant 4: user_saf_closed & EXT 1-to-1 AUT_EXT readiness ALWAYS synced with MotionSimRunner
        const auto w7 = h.Call("GET_WAVE7_CELL_SPLINE_STATE")["payload"];
        ASSERT_EQ(w7.value("user_saf_closed", !h.runner.Interlocks().user_saf_closed), h.runner.Interlocks().user_saf_closed);
        if (h.runner.Mode() == jobs::OperationMode::EXT) {
            const bool ext_ready = w7.value("user_saf_closed", false) && w7.value("aut_ext_configured", false) &&
                                   w7.value("peri_rdy", false) && !w7.value("stopmess", true) &&
                                   w7.value("aut_ext_fault_code", "") == "NONE";
            ASSERT_EQ(ext_ready, h.runner.Interlocks().aut_ext_motion_permitted) << "step=" << step << " w7=" << w7.dump();
        }
    }

    EXPECT_GT(t2_starts, 0);
    EXPECT_GT(ext_starts, 0);
    EXPECT_GT(saf_drops, 0);
    EXPECT_GT(dm_releases, 0);
    EXPECT_GT(bad_payloads, 0);
}

// ============================================================================
// 4. TIMING TEST + LIVE ZMQ DAEMON SMOKE
// ============================================================================

TEST(B24Debt01U2aIpcAutExtR3, TimingJogKeepaliveAndStepAutExtIpcLatencyWithinBudget) {
    U2aHarness h("timing_u2a", 250000000ULL);
    h.SelectAndHome();
    ASSERT_EQ(h.Call("CONFIGURE_AUT_EXT_CELL", {{"user_saf_closed", true}, {"aut_ext_enabled", false},
                                                {"move_enable_input_index", 101}, {"pgno_type", "BINARY"},
                                                {"pgno_length", 8}, {"pgno_parity", "EVEN"},
                                                {"allowlist", nlohmann::json::array({{{"pgno", 1}, {"job_id", "j_tm"}}})}})["type"],
              "AUT_EXT_CELL_CONFIGURED");

    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "MANUAL_T2"}})["type"], "OPERATION_MODE_CHANGED");
    std::vector<double> ka_us;
    ka_us.reserve(1000);
    for (int i = 0; i < 1000; ++i) {
        const auto req = MakeEnv("ipc/1.1", "JOG_KEEPALIVE", h.ts, {{"deadman_held", (i & 1) == 0}});
        const auto t0 = std::chrono::steady_clock::now();
        const auto raw = h.disp.HandleRawRequest(req);
        const double us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();
        ASSERT_NE(raw.find("JOG_KEEPALIVE_ACK"), std::string::npos);
        ka_us.push_back(us);
    }
    std::sort(ka_us.begin(), ka_us.end());
    EXPECT_LT(ka_us[500], 500.0);
    EXPECT_LT(ka_us[990], 5000.0);

    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "AUT_EXT"}})["type"], "OPERATION_MODE_CHANGED");
    std::vector<double> ext_us;
    ext_us.reserve(1000);
    for (int i = 0; i < 1000; ++i) {
        const auto req = MakeEnv("ipc/1.1", "STEP_AUT_EXT_PLC_IO", h.ts,
                                 {{"user_saf_closed", true}, {"move_enable", true}, {"drives_off_n", true},
                                  {"drives_on", (i & 1) == 1}, {"conf_mess", (i & 1) == 1}, {"pgno_valid", false},
                                  {"ext_start", false}, {"pgno_bits", 0}});
        const auto t0 = std::chrono::steady_clock::now();
        const auto raw = h.disp.HandleRawRequest(req);
        const double us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();
        ASSERT_NE(raw.find("AUT_EXT_PLC_STEPPED"), std::string::npos);
        ext_us.push_back(us);
    }
    std::sort(ext_us.begin(), ext_us.end());
    EXPECT_LT(ext_us[500], 500.0);
    EXPECT_LT(ext_us[990], 5000.0);
}

TEST(B24Debt01U2aIpcAutExtR3, UnitLiveZmqDaemonAutExtAndT2Smoke) {
    const auto base = MakeScratch("zmq_live");
    ipc::ControllerDaemonConfig cfg{};
    cfg.rep_endpoint = cfg.pub_endpoint = "tcp://127.0.0.1:0";
    cfg.packages_dir = ROBOTCONTROLLER_FIXTURE_DIR;
    cfg.jobs_dir = base / "jobs";
    cfg.tools_dir = base / "tools";
    cfg.data_root = base / "data";
    cfg.sim_pin_dir = base / "pins";
    cfg.session_id = "u2a_zmq_live";
    cfg.cycle_sleep_us = 300;
    cfg.d1_decimation_stride = 10u;
    cfg.disk_probe_fn = &HealthyDisk;

    ipc::ControllerDaemonHost host(cfg);
    ASSERT_EQ(host.StartAsync(), ipc::DaemonStatus::OK);
    zmq::context_t zctx(1);
    zmq::socket_t req(zctx, zmq::socket_type::req);
    req.set(zmq::sockopt::linger, 0);
    req.set(zmq::sockopt::rcvtimeo, 5000);
    req.connect(host.BoundRepEndpoint());
    int64_t ts = 1;

    ASSERT_EQ(SendZmq(req, "SELECT_ROBOT_MODEL", ts, {{"model_id", "robot_package_e2_valid"}})["type"], "SELECT_ROBOT_MODEL_ACK");
    ASSERT_EQ(SendZmq(req, "START_HOMING", ts, {{"speed_scale", 0.25}})["type"], "HOMING_STATE");
    for (int i = 0; i < 1500; ++i) {
        const auto s = SendZmq(req, "GET_STATUS", ts)["payload"];
        if (s.value("is_homed", false) && s.value("runner_state", "") == "IDLE") break;
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    ASSERT_TRUE(SendZmq(req, "GET_STATUS", ts)["payload"].value("is_homed", false));

    // Record a 2-waypoint teach job via ZMQ in T1
    ASSERT_EQ(SendZmq(req, "JOG_JOINT", ts, {{"joint_idx", 0}, {"delta_rad", 0.12}, {"speed_scale", 0.25}})["type"], "JOG_JOINT_ACK");
    for (int i = 0; i < 600; ++i) {
        if (SendZmq(req, "GET_STATUS", ts)["payload"].value("runner_state", "") == "IDLE") break;
        (void)SendZmq(req, "JOG_KEEPALIVE", ts);
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    ASSERT_EQ(SendZmq(req, "RECORD_WAYPOINT", ts, {{"kind", "JOINT"}, {"speed_scale", 0.80}})["type"], "WAYPOINT_RECORDED");
    ASSERT_EQ(SendZmq(req, "JOG_JOINT", ts, {{"joint_idx", 0}, {"delta_rad", -0.12}, {"speed_scale", 0.25}})["type"], "JOG_JOINT_ACK");
    for (int i = 0; i < 600; ++i) {
        if (SendZmq(req, "GET_STATUS", ts)["payload"].value("runner_state", "") == "IDLE") break;
        (void)SendZmq(req, "JOG_KEEPALIVE", ts);
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    ASSERT_EQ(SendZmq(req, "RECORD_WAYPOINT", ts, {{"kind", "JOINT"}, {"speed_scale", 0.80}})["type"], "WAYPOINT_RECORDED");
    ASSERT_EQ(SendZmq(req, "SAVE_TEACH_PATH", ts, {{"job_id", "zmq_u2a_job"}, {"clear_after_save", true}})["type"], "TEACH_PATH_SAVED");

    // Test T2 over live ZMQ
    ASSERT_EQ(SendZmq(req, "SET_OPERATION_MODE", ts, {{"mode", "T2"}})["type"], "OPERATION_MODE_CHANGED");
    ASSERT_EQ(SendZmq(req, "LOAD_JOB", ts, {{"job_id", "zmq_u2a_job"}})["type"], "JOB_LOADED");
    EXPECT_EQ(SendZmq(req, "START_JOB", ts, {{"allow_t1_dry_run", true}})["payload"]["error_code"], "MODE_FORBIDDEN");
    ASSERT_EQ(SendZmq(req, "JOG_KEEPALIVE", ts, {{"deadman_held", true}})["type"], "JOG_KEEPALIVE_ACK");
    ASSERT_EQ(SendZmq(req, "START_JOB", ts, {{"allow_t1_dry_run", true}})["type"], "JOB_STARTED");
    ASSERT_EQ(SendZmq(req, "JOG_KEEPALIVE", ts, {{"deadman_held", false}})["type"], "JOG_KEEPALIVE_ACK");
    for (int i = 0; i < 600; ++i) {
        const auto s = SendZmq(req, "GET_STATUS", ts)["payload"];
        if (s.value("runner_state", "") == "IDLE" && s.value("job_state", "") == "ABORTED") break;
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    EXPECT_EQ(SendZmq(req, "GET_STATUS", ts)["payload"].value("job_state", ""), "ABORTED");

    // Re-home in T1, configure AUT_EXT, switch via "AUT_EXT" alias, execute job via PLC handshake over live ZMQ
    ASSERT_EQ(SendZmq(req, "SET_OPERATION_MODE", ts, {{"mode", "T1"}})["type"], "OPERATION_MODE_CHANGED");
    ASSERT_EQ(SendZmq(req, "START_HOMING", ts, {{"speed_scale", 0.25}})["type"], "HOMING_STATE");
    for (int i = 0; i < 1500; ++i) {
        const auto s = SendZmq(req, "GET_STATUS", ts)["payload"];
        if (s.value("is_homed", false) && s.value("runner_state", "") == "IDLE") break;
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    ASSERT_EQ(SendZmq(req, "CONFIGURE_AUT_EXT_CELL", ts, {{"user_saf_closed", true}, {"aut_ext_enabled", false},
                                                          {"move_enable_input_index", 101}, {"pgno_type", "BINARY"},
                                                          {"pgno_length", 8}, {"pgno_parity", "EVEN"},
                                                          {"allowlist", nlohmann::json::array({{{"pgno", 3}, {"job_id", "zmq_u2a_job"}}})}})["type"],
              "AUT_EXT_CELL_CONFIGURED");
    ASSERT_EQ(SendZmq(req, "SET_OPERATION_MODE", ts, {{"mode", "AUT_EXT"}})["payload"]["operation_mode"], "EXT");
    ASSERT_EQ(SendZmq(req, "STEP_AUT_EXT_PLC_IO", ts, {{"user_saf_closed", true}, {"move_enable", true}, {"drives_off_n", true},
                                                       {"drives_on", false}, {"conf_mess", false}, {"pgno_valid", false},
                                                       {"ext_start", false}, {"pgno_bits", 0}})["type"],
              "AUT_EXT_PLC_STEPPED");
    ASSERT_TRUE(SendZmq(req, "STEP_AUT_EXT_PLC_IO", ts, {{"user_saf_closed", true}, {"move_enable", true}, {"drives_off_n", true},
                                                         {"drives_on", true}, {"conf_mess", true}, {"pgno_valid", false},
                                                         {"ext_start", false}, {"pgno_bits", 0}})["payload"].value("aut_ext_motion_permitted", false));
    ASSERT_TRUE(SendZmq(req, "STEP_AUT_EXT_PLC_IO", ts, {{"user_saf_closed", true}, {"move_enable", true}, {"drives_off_n", true},
                                                         {"drives_on", false}, {"conf_mess", false}, {"pgno_valid", true},
                                                         {"ext_start", true}, {"pgno_bits", 3}, {"pgno_parity_bit", false}})["payload"].value("start_triggered", false));
    for (int i = 0; i < 1500; ++i) {
        const auto s = SendZmq(req, "GET_STATUS", ts)["payload"];
        if (s.value("job_state", "") == "COMPLETED" && s.value("runner_state", "") == "IDLE") break;
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    EXPECT_EQ(SendZmq(req, "GET_STATUS", ts)["payload"].value("job_state", ""), "COMPLETED");
    ASSERT_EQ(host.Stop(), ipc::DaemonStatus::OK);
}

TEST(B24Debt01U2aIpcAutExtR3, UnitAdversarialReviewRegressionsBurstT1DeadmanBounceWeldAndIso13849) {
    U2aHarness h("adv_reg", 25000000ULL, true);
    h.SelectAndHome();
    h.ConfigureRecipe(40.0);
    h.SaveWaypointJob("wp_adv", 0.22, 0.80);
    ASSERT_EQ(h.Call("WELD_RECIPE_CATALOG_UPSERT", {{"slot", 3}, {"recipe_id", "r_adv"}, {"wire_speed_m_min", 5.4},
                                                    {"voltage_v", 20.0}, {"current_a", 165.0}, {"travel_speed_mm_s", 14.0}})["type"],
              "WELD_RECIPE_UPSERTED");

    // 1) Bug #1: JOG_KEEPALIVE(deadman_held=false) during MANUAL_T1 multi-block Burst MUST halt cleanly and NEVER advance to $OUT[12]=TRUE!
    auto q_t1 = h.runner.CurrentAllJointPositions();
    q_t1[0] += 0.12;
    q_t1[1] -= 0.04;
    std::array<double, 3> t1_xyz{}, t1_rpy{};
    ASSERT_TRUE(planning::ComputeAuthoritativeTcpPose11(h.runner.Package(), h.jobs.ActiveToolSnapshot(), q_t1, t1_xyz, t1_rpy));
    char krl_2blk_buf[512]{};
    std::snprintf(krl_2blk_buf, sizeof(krl_2blk_buf),
                  "DEF T1_DM_CUT()\n  $VEL.CP = 0.060\n  LIN {X %.3f, Y %.3f, Z %.3f, A %.3f, B %.3f, C %.3f}\n  $OUT[12] = TRUE\nEND\n",
                  t1_xyz[0], t1_xyz[1], t1_xyz[2], t1_rpy[2] / kDegToRad, t1_rpy[1] / kDegToRad, t1_rpy[0] / kDegToRad);
    const std::string krl_2blk(krl_2blk_buf);
    ASSERT_EQ(h.Call("SELECT_PROGRAM_BCO", {{"program_id", "t1_dm_cut"}, {"src_source", krl_2blk}, {"bco_confirmed", true}})["type"],
              "PROGRAM_BCO_SELECTED");
    const auto r_t1_st = h.Call("START_JOB", {{"allow_t1_dry_run", true}});
    ASSERT_EQ(r_t1_st["type"], "JOB_STARTED") << r_t1_st.dump();
    for (int i = 0; i < 15; ++i) h.StepAll1ms();
    ASSERT_EQ(h.Call("GET_STATUS")["payload"]["orchestrator_state"], "RUNNING_BURST");
    EXPECT_EQ(h.Call("JOG_KEEPALIVE", {{"deadman_held", "bad"}})["payload"]["error_code"], "INVALID_PAYLOAD");
    const auto t1_rel = h.Call("JOG_KEEPALIVE", {{"deadman_held", false}});
    ASSERT_EQ(t1_rel["type"], "JOG_KEEPALIVE_ACK") << t1_rel.dump();
    EXPECT_FALSE(t1_rel["payload"].value("deadman_held", true));
    EXPECT_EQ(h.Call("GET_STATUS")["payload"]["orchestrator_state"], "IDLE");
    EXPECT_EQ(h.runner.State(), jobs::RunnerState::IDLE);
    for (int i = 0; i < 80; ++i) h.StepAll1ms();
    EXPECT_EQ(h.Call("GET_STATUS")["payload"]["orchestrator_state"], "IDLE");
    EXPECT_EQ(h.ctx.Orchestrator().DigitalOutMask64() & (1ULL << 11u), 0ULL);

    // 1b) MANUAL_T1 WAITING_IO cut immediately by JOG_KEEPALIVE(deadman_held=false)
    ASSERT_EQ(h.Call("SELECT_PROGRAM_BCO", {{"program_id", "t1_wait"}, {"src_source", "DEF W()\n  WAIT FOR $IN[11]==TRUE\n  $OUT[12]=TRUE\nEND\n"}, {"bco_confirmed", true}})["type"],
              "PROGRAM_BCO_SELECTED");
    ASSERT_EQ(h.Call("START_JOB", {{"allow_t1_dry_run", true}})["type"], "JOB_STARTED");
    ASSERT_EQ(h.Call("GET_STATUS")["payload"]["orchestrator_state"], "WAITING_IO");
    ASSERT_EQ(h.Call("JOG_KEEPALIVE", {{"deadman_held", false}})["type"], "JOG_KEEPALIVE_ACK");
    EXPECT_EQ(h.Call("GET_STATUS")["payload"]["orchestrator_state"], "IDLE");

    // 1c) MANUAL_T1 active BSTEP lease released cleanly by JOG_KEEPALIVE(deadman_held=false) without destroying PAUSED burst
    ASSERT_EQ(h.Call("START_HOMING", {{"speed_scale", 0.25}})["type"], "HOMING_STATE");
    ASSERT_EQ(h.runner.RunUntilSettled(2000ULL), jobs::MotionStatus::OK);
    ASSERT_EQ(h.Call("SELECT_PROGRAM_BCO", {{"program_id", "t1_bstep"}, {"src_source", krl_2blk}, {"bco_confirmed", true}})["type"],
              "PROGRAM_BCO_SELECTED");
    ASSERT_EQ(h.Call("START_JOB", {{"allow_t1_dry_run", true}})["type"], "JOB_STARTED");
    for (int i = 0; i < 120; ++i) h.StepAll1ms();
    ASSERT_EQ(h.Call("PAUSE_JOB")["type"], "JOB_PAUSED");
    for (int i = 0; i < 400 && h.Call("GET_STATUS")["payload"]["orchestrator_state"] != "PAUSED"; ++i) h.StepAll1ms();
    ASSERT_EQ(h.Call("GET_STATUS")["payload"]["orchestrator_state"], "PAUSED");
    ASSERT_EQ(h.Call("ACK_BACKWARD_WARNING", {{"operator_confirmed", true}})["type"], "BACKWARD_WARNING_ACKED");
    ASSERT_EQ(h.Call("STEP_MODE_SET", {{"step_mode", "#BSTEP"}})["type"], "STEP_MODE_UPDATED");
    const auto bs_ok = h.Call("STEP_BACKWARD_HOLD_LEASE", {{"lease_ms", 150}, {"speed_mm_s", 40.0}});
    ASSERT_EQ(bs_ok["type"], "BACKWARD_HOLD_LEASED") << bs_ok.dump();
    ASSERT_TRUE(h.Call("GET_BACKWARD_TRACE_STATE")["payload"].value("lease_active", false));
    ASSERT_EQ(h.Call("JOG_KEEPALIVE", {{"deadman_held", false}})["type"], "JOG_KEEPALIVE_ACK");
    EXPECT_FALSE(h.Call("GET_BACKWARD_TRACE_STATE")["payload"].value("lease_active", true));
    EXPECT_EQ(h.Call("GET_STATUS")["payload"]["orchestrator_state"], "PAUSED");
    EXPECT_EQ(h.runner.State(), jobs::RunnerState::IDLE);
    ASSERT_EQ(h.Call("STEP_MODE_SET", {{"step_mode", "#GO"}})["type"], "STEP_MODE_UPDATED");
    ASSERT_EQ(h.Call("STOP_JOB")["type"], "JOB_STOPPED");

    // 2) AUTO live Burst paused mid-seam -> switch to MANUAL_T2 (dry_run=false) -> RESUME_JOB MUST fail MODE_FORBIDDEN with 0 arc!
    ASSERT_EQ(h.Call("START_HOMING", {{"speed_scale", 0.25}})["type"], "HOMING_STATE");
    ASSERT_EQ(h.runner.RunUntilSettled(2000ULL), jobs::MotionStatus::OK);
    const std::string krl_weld = h.BuildWeldKrlSource();
    ASSERT_EQ(h.Call("WELD_SET_DRY_RUN", {{"dry_run", false}})["type"], "WELD_DRY_RUN_UPDATED");
    ASSERT_EQ(h.Call("SELECT_PROGRAM_BCO", {{"program_id", "auto_t2_res"}, {"src_source", krl_weld}, {"bco_confirmed", true}})["type"],
              "PROGRAM_BCO_SELECTED");
    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "AUTO"}})["type"], "OPERATION_MODE_CHANGED");
    ASSERT_EQ(h.Call("START_JOB")["type"], "JOB_STARTED");
    for (int i = 0; i < 65; ++i) h.StepAll1ms();
    ASSERT_TRUE(h.wp.LastCommand().arc_enable_cmd);
    EXPECT_EQ(h.Call("JOG_KEEPALIVE")["payload"]["error_code"], "MODE_FORBIDDEN");
    EXPECT_EQ(h.Call("JOG_KEEPALIVE", {{"deadman_held", false}})["payload"]["error_code"], "MODE_FORBIDDEN");
    ASSERT_EQ(h.Call("PAUSE_JOB")["type"], "JOB_PAUSED");
    for (int i = 0; i < 400 && h.Call("GET_STATUS")["payload"]["orchestrator_state"] != "PAUSED"; ++i) h.StepAll1ms();
    ASSERT_EQ(h.Call("GET_STATUS")["payload"]["orchestrator_state"], "PAUSED");
    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "MANUAL_T2"}})["type"], "OPERATION_MODE_CHANGED");
    ASSERT_EQ(h.Call("JOG_KEEPALIVE", {{"deadman_held", true}})["type"], "JOG_KEEPALIVE_ACK");
    ASSERT_EQ(h.Call("WELD_ACK_INTERRUPT", {{"operator_confirmed", true}})["type"], "WELD_INTERRUPT_ACKED");
    ASSERT_EQ(h.Call("PREPARE_SEAM_OVERLAP_RESTART")["type"], "SEAM_OVERLAP_RESTART_PREPARED");
    EXPECT_EQ(h.Call("RESUME_JOB")["payload"]["error_code"], "MODE_FORBIDDEN");
    EXPECT_FALSE(h.wp.LastCommand().arc_enable_cmd);
    ASSERT_EQ(h.Call("STOP_JOB")["type"], "JOB_STOPPED");

    // 3) Bug #2A & #2B: Direct StepWeldCycle() BEFORE runner.StepCycle() on out-of-band interlock drop in ARC_ACTIVE & CRATER_FILL, plus immediate JOG_KEEPALIVE(false) abort
    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "T1"}})["type"], "OPERATION_MODE_CHANGED");
    ASSERT_EQ(h.Call("START_HOMING", {{"speed_scale", 0.25}})["type"], "HOMING_STATE");
    ASSERT_EQ(h.runner.RunUntilSettled(2000ULL), jobs::MotionStatus::OK);
    ASSERT_EQ(h.Call("CONFIGURE_AUT_EXT_CELL", {{"user_saf_closed", true}, {"aut_ext_enabled", false},
                                                {"move_enable_input_index", 101}, {"pgno_type", "BINARY"},
                                                {"pgno_length", 8}, {"pgno_parity", "EVEN"},
                                                {"allowlist", nlohmann::json::array({{{"pgno", 5}, {"job_id", "wp_adv"}}})}})["type"],
              "AUT_EXT_CELL_CONFIGURED");
    ASSERT_EQ(h.Call("SET_WELD_RECIPE", {{"recipe_id", "mig_adv_crater"}, {"wire_feed_mm_min", 6000.0}, {"voltage_v", 21.0},
                                         {"current_a", 175.0}, {"travel_speed_mm_s", 120.0},
                                         {"crater_wire_feed_mm_min", 3000.0}, {"crater_voltage_v", 16.0},
                                         {"preflow_ms", 2.0}, {"crater_fill_ms", 80.0}, {"postflow_ms", 5.0}})["type"],
              "WELD_RECIPE_ACK");
    h.SaveCypWeldJob("cyp_adv", 120.0);
    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "EXT"}})["type"], "OPERATION_MODE_CHANGED");
    h.CompleteAutExtHandshake();
    ASSERT_EQ(h.Call("IMPORT_WELD_JOB", {{"job_id", "cyp_adv"}})["type"], "WELD_JOB_IMPORTED");
    ASSERT_EQ(h.Call("START_JOB", {{"allow_t1_dry_run", false}})["type"], "JOB_STARTED");
    bool direct_arc_aborted = false;
    for (int i = 0; i < 8000 && h.jobs.State() == jobs::JobState::RUNNING; ++i) {
        h.StepAll1ms();
        if (h.weld.ProcessController().State() == welding::WeldState::ARC_ACTIVE && h.wp.LastCommand().arc_enable_cmd &&
            h.runner.State() == jobs::RunnerState::TRAJECTORY_ACTIVE) {
            h.runner.SetAutExtMotionPermitted(false);
            ASSERT_EQ(h.runner.State(), jobs::RunnerState::TRAJECTORY_ACTIVE);  // runner NOT stepped yet!
            ASSERT_EQ(h.weld.StepWeldCycle(), dataplane::LogStatus::OK);        // direct StepWeldCycle MUST abort immediately!
            EXPECT_EQ(h.weld.ProcessController().State(), welding::WeldState::FAULT_LATCHED);
            EXPECT_EQ(h.weld.ProcessController().LastFaultCode(), welding::WeldFaultCode::FEED_HOLD_ABORT);
            EXPECT_FALSE(h.wp.LastCommand().arc_enable_cmd);
            direct_arc_aborted = true;
            break;
        }
    }
    EXPECT_TRUE(direct_arc_aborted) << "jobs=" << jobs::ToString(h.jobs.State())
                                    << " runner=" << jobs::ToString(h.runner.State())
                                    << " weld=" << welding::ToString(h.weld.ProcessController().State())
                                    << " wfault=" << welding::ToString(h.weld.ProcessController().LastFaultCode())
                                    << " arc_cmd=" << h.wp.LastCommand().arc_enable_cmd;
    h.SettleAll();
    ASSERT_EQ(h.Call("ACKNOWLEDGE_SAFETY_FAULT", {{"operator_confirmed", true}})["type"], "FAULT_ACKNOWLEDGED");

    // 3a2) Direct out-of-band interlock drop during CRATER_FILL dwell (seam_end_dwell_ == true) MUST abort CRATER_FILL -> FEED_HOLD_ABORT!
    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "T1"}})["type"], "OPERATION_MODE_CHANGED");
    ASSERT_EQ(h.Call("START_HOMING", {{"speed_scale", 0.25}})["type"], "HOMING_STATE");
    ASSERT_EQ(h.runner.RunUntilSettled(2000ULL), jobs::MotionStatus::OK);
    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "EXT"}})["type"], "OPERATION_MODE_CHANGED");
    h.CompleteAutExtHandshake();
    ASSERT_EQ(h.Call("IMPORT_WELD_JOB", {{"job_id", "cyp_adv"}})["type"], "WELD_JOB_IMPORTED");
    ASSERT_EQ(h.Call("START_JOB", {{"allow_t1_dry_run", false}})["type"], "JOB_STARTED");
    bool crater_aborted = false;
    for (int i = 0; i < 20000; ++i) {
        h.StepAll1ms();
        if (h.weld.ProcessController().State() == welding::WeldState::CRATER_FILL && h.weld.IsHoldingMotionForSeamEnd()) {
            h.runner.SetAutExtMotionPermitted(false);
            EXPECT_FALSE(h.weld.IsHoldingMotionForSeamEnd());
            ASSERT_EQ(h.weld.StepWeldCycle(), dataplane::LogStatus::OK);
            EXPECT_EQ(h.weld.ProcessController().State(), welding::WeldState::FAULT_LATCHED);
            EXPECT_EQ(h.weld.ProcessController().LastFaultCode(), welding::WeldFaultCode::FEED_HOLD_ABORT);
            EXPECT_FALSE(h.wp.LastCommand().arc_enable_cmd);
            crater_aborted = true;
            break;
        }
    }
    EXPECT_TRUE(crater_aborted) << "jobs=" << jobs::ToString(h.jobs.State())
                                << " seg=" << h.jobs.Progress().current_segment << "/" << h.jobs.Progress().total_segments
                                << " weld=" << welding::ToString(h.weld.ProcessController().State())
                                << " hold=" << h.weld.IsHoldingMotionForSeamEnd();
    h.SettleAll();
    ASSERT_EQ(h.Call("ACKNOWLEDGE_SAFETY_FAULT", {{"operator_confirmed", true}})["type"], "FAULT_ACKNOWLEDGED");

    // 3b) Immediate GET_WELD_STATE abort on JOG_KEEPALIVE(deadman_held=false) in MANUAL_T2 (0 ticks elapsed!)
    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "T1"}})["type"], "OPERATION_MODE_CHANGED");
    ASSERT_EQ(h.Call("START_HOMING", {{"speed_scale", 0.25}})["type"], "HOMING_STATE");
    ASSERT_EQ(h.runner.RunUntilSettled(2000ULL), jobs::MotionStatus::OK);
    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "MANUAL_T2"}})["type"], "OPERATION_MODE_CHANGED");
    ASSERT_EQ(h.Call("IMPORT_WELD_JOB", {{"job_id", "cyp_adv"}})["type"], "WELD_JOB_IMPORTED");
    ASSERT_EQ(h.Call("JOG_KEEPALIVE", {{"deadman_held", true}})["type"], "JOG_KEEPALIVE_ACK");
    ASSERT_EQ(h.Call("START_JOB", {{"allow_t1_dry_run", true}})["type"], "JOB_STARTED");
    bool t2_imm_aborted = false;
    for (int i = 0; i < 8000 && h.jobs.State() == jobs::JobState::RUNNING; ++i) {
        if ((i % 10) == 0) ASSERT_EQ(h.Call("JOG_KEEPALIVE")["type"], "JOG_KEEPALIVE_ACK");
        h.StepAll1ms();
        if (h.weld.ProcessController().State() == welding::WeldState::ARC_ACTIVE && h.weld.ProcessController().IsDryRunActive()) {
            ASSERT_EQ(h.Call("JOG_KEEPALIVE", {{"deadman_held", false}})["type"], "JOG_KEEPALIVE_ACK");
            const auto ws_now = h.Call("GET_WELD_STATE")["payload"];
            EXPECT_EQ(ws_now["weld_state"], "FAULT_LATCHED");
            EXPECT_EQ(ws_now["fault_code"], "FEED_HOLD_ABORT");
            EXPECT_FALSE(ws_now.value("arc_cmd", true));
            t2_imm_aborted = true;
            break;
        }
    }
    EXPECT_TRUE(t2_imm_aborted);
    h.SettleAll();
    ASSERT_EQ(h.Call("ACKNOWLEDGE_SAFETY_FAULT", {{"operator_confirmed", true}})["type"], "FAULT_ACKNOWLEDGED");

    // 4) Bug #3: Mid-braking (STOPPING_HOLD / interlock_trip_) PLC bounce in EXT MUST NOT latch peri_rdy or auto-arm after settle!
    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "T1"}})["type"], "OPERATION_MODE_CHANGED");
    ASSERT_EQ(h.Call("START_HOMING", {{"speed_scale", 0.25}})["type"], "HOMING_STATE");
    ASSERT_EQ(h.runner.RunUntilSettled(2000ULL), jobs::MotionStatus::OK);
    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "EXT"}})["type"], "OPERATION_MODE_CHANGED");
    h.CompleteAutExtHandshake();
    ASSERT_EQ(h.Call("LOAD_JOB", {{"job_id", "wp_adv"}})["type"], "JOB_LOADED");
    ASSERT_EQ(h.Call("START_JOB", {{"allow_t1_dry_run", false}})["type"], "JOB_STARTED");
    for (int i = 0; i < 20; ++i) h.StepAll1ms();
    ASSERT_EQ(h.runner.State(), jobs::RunnerState::TRAJECTORY_ACTIVE);
    ASSERT_EQ(h.Call("STEP_AUT_EXT_PLC_IO", {{"user_saf_closed", true}, {"move_enable", false}, {"drives_off_n", true},
                                             {"drives_on", false}, {"conf_mess", false}, {"pgno_valid", false},
                                             {"ext_start", false}, {"pgno_bits", 0}})["type"],
              "AUT_EXT_PLC_STEPPED");
    ASSERT_EQ(h.runner.State(), jobs::RunnerState::STOPPING_HOLD);
    // Bounce PLC while still braking in STOPPING_HOLD -> MUST stay peri_rdy=false, stopmess=true, aut_ext_motion_permitted=false!
    const auto r_bnc = h.Call("STEP_AUT_EXT_PLC_IO", {{"user_saf_closed", true}, {"move_enable", true}, {"drives_off_n", true},
                                                      {"drives_on", true}, {"conf_mess", true}, {"pgno_valid", true},
                                                      {"ext_start", true}, {"pgno_bits", 5}, {"pgno_parity_bit", false}});
    ASSERT_EQ(r_bnc["type"], "AUT_EXT_PLC_STEPPED");
    EXPECT_FALSE(r_bnc["payload"].value("peri_rdy", true));
    EXPECT_TRUE(r_bnc["payload"].value("stopmess", false));
    EXPECT_FALSE(r_bnc["payload"].value("aut_ext_motion_permitted", true));
    EXPECT_FALSE(r_bnc["payload"].value("start_triggered", true));
    h.SettleAll();
    ASSERT_EQ(h.runner.State(), jobs::RunnerState::IDLE);
    // After settling to IDLE, non-rising-edge PLC step MUST remain blocked!
    const auto r_after = h.Call("STEP_AUT_EXT_PLC_IO", {{"user_saf_closed", true}, {"move_enable", true}, {"drives_off_n", true},
                                                        {"drives_on", false}, {"conf_mess", false}, {"pgno_valid", true},
                                                        {"ext_start", true}, {"pgno_bits", 5}, {"pgno_parity_bit", false}});
    ASSERT_EQ(r_after["type"], "AUT_EXT_PLC_STEPPED");
    EXPECT_FALSE(r_after["payload"].value("peri_rdy", true));
    EXPECT_FALSE(r_after["payload"].value("aut_ext_motion_permitted", true));
    EXPECT_FALSE(r_after["payload"].value("start_triggered", true));

    // 5) Bug #4: Leaving native EXT -> T1 / SELECT_ROBOT_MODEL clears peri_rdy immediately; AUTO+aut_ext_enabled E-stop + ACK resets peri_rdy!
    h.CompleteAutExtHandshake();
    ASSERT_TRUE(h.Call("GET_WAVE7_CELL_SPLINE_STATE")["payload"].value("peri_rdy", false));
    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "T1"}})["type"], "OPERATION_MODE_CHANGED");
    EXPECT_FALSE(h.Call("GET_WAVE7_CELL_SPLINE_STATE")["payload"].value("peri_rdy", true));
    EXPECT_TRUE(h.Call("GET_WAVE7_CELL_SPLINE_STATE")["payload"].value("stopmess", false));

    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "EXT"}})["type"], "OPERATION_MODE_CHANGED");
    h.CompleteAutExtHandshake();
    ASSERT_TRUE(h.Call("GET_WAVE7_CELL_SPLINE_STATE")["payload"].value("peri_rdy", false));
    ASSERT_EQ(h.Call("SELECT_ROBOT_MODEL", {{"model_id", "robot_package_e2_valid"}})["type"], "SELECT_ROBOT_MODEL_ACK");
    EXPECT_FALSE(h.Call("GET_WAVE7_CELL_SPLINE_STATE")["payload"].value("peri_rdy", true));
    EXPECT_TRUE(h.Call("GET_WAVE7_CELL_SPLINE_STATE")["payload"].value("stopmess", false));

    ASSERT_EQ(h.Call("START_HOMING", {{"speed_scale", 0.25}})["type"], "HOMING_STATE");
    ASSERT_EQ(h.runner.RunUntilSettled(2000ULL), jobs::MotionStatus::OK);
    ASSERT_EQ(h.Call("CONFIGURE_AUT_EXT_CELL", {{"user_saf_closed", true}, {"aut_ext_enabled", true},
                                                {"move_enable_input_index", 101}, {"pgno_type", "BINARY"},
                                                {"pgno_length", 8}, {"pgno_parity", "EVEN"},
                                                {"allowlist", nlohmann::json::array({{{"pgno", 5}, {"job_id", "wp_adv"}}})}})["type"],
              "AUT_EXT_CELL_CONFIGURED");
    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "AUTO"}})["type"], "OPERATION_MODE_CHANGED");
    h.CompleteAutExtHandshake();
    ASSERT_TRUE(h.Call("GET_WAVE7_CELL_SPLINE_STATE")["payload"].value("peri_rdy", false));
    h.fb.SetHardwareEstop(true);
    (void)h.runner.StepCycle();
    ASSERT_EQ(h.runner.State(), jobs::RunnerState::FAULT_LATCHED);
    h.fb.SetHardwareEstop(false);
    ASSERT_EQ(h.Call("ACKNOWLEDGE_SAFETY_FAULT", {{"operator_confirmed", true}})["type"], "FAULT_ACKNOWLEDGED");
    EXPECT_FALSE(h.Call("GET_WAVE7_CELL_SPLINE_STATE")["payload"].value("peri_rdy", true));
    EXPECT_TRUE(h.Call("GET_WAVE7_CELL_SPLINE_STATE")["payload"].value("stopmess", false));
    ASSERT_EQ(h.Call("LOAD_JOB", {{"job_id", "wp_adv"}})["type"], "JOB_LOADED");
    EXPECT_EQ(h.Call("START_JOB", {{"allow_t1_dry_run", false}})["payload"]["error_code"], "PREFLIGHT_FAILED");

    // 6) Defense-in-depth: out-of-band runner.SetUserSafClosed(false) MUST block PreflightRtcpJobGate even if Wave7 user_saf_closed_ is true!
    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "T1"}})["type"], "OPERATION_MODE_CHANGED");
    ASSERT_EQ(h.Call("START_HOMING", {{"speed_scale", 0.25}})["type"], "HOMING_STATE");
    ASSERT_EQ(h.runner.RunUntilSettled(2000ULL), jobs::MotionStatus::OK);
    ASSERT_EQ(h.Call("CONFIGURE_AUT_EXT_CELL", {{"user_saf_closed", true}, {"aut_ext_enabled", false}})["type"], "AUT_EXT_CELL_CONFIGURED");
    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "AUTO"}})["type"], "OPERATION_MODE_CHANGED");
    ASSERT_EQ(h.Call("LOAD_JOB", {{"job_id", "wp_adv"}})["type"], "JOB_LOADED");
    h.runner.SetUserSafClosed(false);
    const auto r_oob = h.Call("START_JOB", {{"allow_t1_dry_run", false}});
    EXPECT_EQ(r_oob["payload"]["error_code"], "PREFLIGHT_FAILED");
    EXPECT_EQ(r_oob["payload"]["detail"], "user_saf_open");
}

TEST(B24Debt01U2aIpcAutExtR3, UnitRound2StuckHighPlcCraterFillCutAndExtOneToOneSync) {
    U2aHarness h("r2_hard", 250000000ULL, true);
    h.SelectAndHome();
    h.SaveWaypointJob("wp_r2", 0.22, 0.80);
    h.SaveCypWeldJob("cyp_r2_noretract", 120.0, false);

    auto configure_ext = [&](bool aut_ext_en) {
        ASSERT_EQ(h.Call("CONFIGURE_AUT_EXT_CELL", {{"user_saf_closed", true}, {"aut_ext_enabled", aut_ext_en},
                                                    {"move_enable_input_index", 101}, {"pgno_type", "BINARY"},
                                                    {"pgno_length", 8}, {"pgno_parity", "EVEN"},
                                                    {"allowlist", nlohmann::json::array({{{"pgno", 5}, {"job_id", "wp_r2"}},
                                                                                         {{"pgno", 3}, {"job_id", "cyp_r2_noretract"}}})}})["type"],
                  "AUT_EXT_CELL_CONFIGURED");
    };
    auto send_stuck_high = [&](uint64_t pgno = 5ULL) {
        return h.Call("STEP_AUT_EXT_PLC_IO", {{"user_saf_closed", true}, {"move_enable", true}, {"drives_off_n", true},
                                              {"drives_on", true}, {"conf_mess", true}, {"pgno_valid", true},
                                              {"ext_start", true}, {"pgno_bits", pgno}, {"pgno_parity_bit", false}});
    };
    auto expect_stuck_high_blocked = [&](const char* tag) {
        const auto r = send_stuck_high(5ULL);
        ASSERT_EQ(r["type"], "AUT_EXT_PLC_STEPPED") << tag << " " << r.dump();
        EXPECT_FALSE(r["payload"].value("peri_rdy", true)) << tag;
        EXPECT_TRUE(r["payload"].value("stopmess", false)) << tag;
        EXPECT_FALSE(r["payload"].value("aut_ext_motion_permitted", true)) << tag;
        EXPECT_FALSE(r["payload"].value("start_triggered", true)) << tag;
        EXPECT_FALSE(h.runner.Interlocks().aut_ext_motion_permitted) << tag;
        EXPECT_NE(h.jobs.State(), jobs::JobState::RUNNING) << tag;
    };

    configure_ext(false);
    ASSERT_EQ(h.Call("SET_WELD_RECIPE", {{"recipe_id", "mig_r2_crater"}, {"wire_feed_mm_min", 6000.0}, {"voltage_v", 21.0},
                                         {"current_a", 175.0}, {"travel_speed_mm_s", 120.0},
                                         {"crater_wire_feed_mm_min", 3000.0}, {"crater_voltage_v", 16.0},
                                         {"preflow_ms", 2.0}, {"crater_fill_ms", 80.0}, {"postflow_ms", 5.0}})["type"],
              "WELD_RECIPE_ACK");

    // 1A) BLOCKER-1 Path A: Mid-brake STOPPING_HOLD bounce with stuck-HIGH PLC MUST NOT synthesize rising edge after settle!
    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "EXT"}})["type"], "OPERATION_MODE_CHANGED");
    h.CompleteAutExtHandshake();
    ASSERT_EQ(h.Call("LOAD_JOB", {{"job_id", "wp_r2"}})["type"], "JOB_LOADED");
    ASSERT_EQ(h.Call("START_JOB", {{"allow_t1_dry_run", false}})["type"], "JOB_STARTED");
    for (int i = 0; i < 20; ++i) h.StepAll1ms();
    ASSERT_EQ(h.runner.State(), jobs::RunnerState::TRAJECTORY_ACTIVE);
    ASSERT_EQ(h.Call("STEP_AUT_EXT_PLC_IO", {{"user_saf_closed", true}, {"move_enable", false}, {"drives_off_n", true},
                                             {"drives_on", false}, {"conf_mess", false}, {"pgno_valid", false},
                                             {"ext_start", false}, {"pgno_bits", 0}})["type"],
              "AUT_EXT_PLC_STEPPED");
    ASSERT_EQ(h.runner.State(), jobs::RunnerState::STOPPING_HOLD);
    expect_stuck_high_blocked("1A_during_stopping_hold_bounce");
    h.SettleAll();
    ASSERT_EQ(h.runner.State(), jobs::RunnerState::IDLE);
    // Exact same stuck-HIGH PLC scan after settling to IDLE MUST still stay blocked (no synthetic 0->1 edge)!
    expect_stuck_high_blocked("1A_after_settle_stuck_high");
    // Genuine 0 -> 1 edge re-arms cleanly
    h.CompleteAutExtHandshake();
    EXPECT_TRUE(h.runner.Interlocks().aut_ext_motion_permitted);

    // 1B) BLOCKER-1 Path B + MAJOR-2: Weld-only ACKNOWLEDGE_SAFETY_FAULT in EXT (runner IDLE) -> 1-to-1 sync + stuck-HIGH blocked!
    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "T1"}})["type"], "OPERATION_MODE_CHANGED");
    ASSERT_EQ(h.Call("START_HOMING", {{"speed_scale", 0.25}})["type"], "HOMING_STATE");
    ASSERT_EQ(h.runner.RunUntilSettled(2000ULL), jobs::MotionStatus::OK);
    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "EXT"}})["type"], "OPERATION_MODE_CHANGED");
    h.CompleteAutExtHandshake();
    ASSERT_EQ(h.Call("IMPORT_WELD_JOB", {{"job_id", "cyp_r2_noretract"}})["type"], "WELD_JOB_IMPORTED");
    ASSERT_EQ(h.Call("START_JOB", {{"allow_t1_dry_run", false}})["type"], "JOB_STARTED");
    bool hit_weld_fault = false;
    for (int i = 0; i < 8000 && h.jobs.State() == jobs::JobState::RUNNING; ++i) {
        h.StepAll1ms();
        if (h.weld.ProcessController().State() == welding::WeldState::ARC_ACTIVE && h.wp.LastCommand().arc_enable_cmd) {
            h.wp.SetGasPressureOk(false);
            h.StepAll1ms();
            hit_weld_fault = h.weld.IsWeldFaultLatched();
            break;
        }
    }
    ASSERT_TRUE(hit_weld_fault);
    h.SettleAll();
    ASSERT_EQ(h.runner.State(), jobs::RunnerState::IDLE);
    ASSERT_TRUE(h.weld.IsWeldFaultLatched());
    h.wp.SetGasPressureOk(true);
    ASSERT_EQ(h.Call("ACKNOWLEDGE_SAFETY_FAULT", {{"operator_confirmed", true}})["type"], "FAULT_ACKNOWLEDGED");
    const auto w7_ack = h.Call("GET_WAVE7_CELL_SPLINE_STATE")["payload"];
    EXPECT_FALSE(w7_ack.value("peri_rdy", true));
    EXPECT_TRUE(w7_ack.value("stopmess", false));
    EXPECT_FALSE(w7_ack.value("aut_ext_motion_permitted", true));
    EXPECT_FALSE(h.runner.Interlocks().aut_ext_motion_permitted);
    expect_stuck_high_blocked("1B_weld_only_ack_stuck_high");

    // 1C) BLOCKER-1 Path C + MAJOR-2: Re-calling SET_OPERATION_MODE("AUT_EXT") while ALREADY in EXT + entering EXT from T1 -> 1-to-1 sync + stuck-HIGH blocked!
    h.CompleteAutExtHandshake();
    ASSERT_TRUE(h.runner.Interlocks().aut_ext_motion_permitted);
    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "AUT_EXT"}})["type"], "OPERATION_MODE_CHANGED");
    const auto w7_reext = h.Call("GET_WAVE7_CELL_SPLINE_STATE")["payload"];
    EXPECT_FALSE(w7_reext.value("peri_rdy", true));
    EXPECT_TRUE(w7_reext.value("stopmess", false));
    EXPECT_FALSE(w7_reext.value("aut_ext_motion_permitted", true));
    EXPECT_FALSE(h.runner.Interlocks().aut_ext_motion_permitted);
    expect_stuck_high_blocked("1C_recall_ext_stuck_high");

    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "T1"}})["type"], "OPERATION_MODE_CHANGED");
    ASSERT_EQ(h.Call("START_HOMING", {{"speed_scale", 0.25}})["type"], "HOMING_STATE");
    ASSERT_EQ(h.runner.RunUntilSettled(2000ULL), jobs::MotionStatus::OK);
    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "EXT"}})["type"], "OPERATION_MODE_CHANGED");
    expect_stuck_high_blocked("1C_enter_ext_stuck_high");

    // 1D) BLOCKER-1 Path D: CONFIGURE_AUT_EXT_CELL(user_saf_closed=false -> true) for BOTH aut_ext_enabled=false and aut_ext_enabled=true -> stuck-HIGH blocked!
    for (bool ae_en : {false, true}) {
        configure_ext(ae_en);
        h.CompleteAutExtHandshake();
        ASSERT_TRUE(h.runner.Interlocks().aut_ext_motion_permitted);
        const auto c_open = h.Call("CONFIGURE_AUT_EXT_CELL", {{"user_saf_closed", false}});
        ASSERT_EQ(c_open["type"], "AUT_EXT_CELL_CONFIGURED");
        EXPECT_EQ(c_open["payload"]["aut_ext_fault_code"], "USER_SAF_OPEN");
        EXPECT_FALSE(c_open["payload"].value("peri_rdy", true));
        EXPECT_FALSE(c_open["payload"].value("aut_ext_motion_permitted", true));
        const auto c_close = h.Call("CONFIGURE_AUT_EXT_CELL", {{"user_saf_closed", true}});
        ASSERT_EQ(c_close["type"], "AUT_EXT_CELL_CONFIGURED");
        EXPECT_FALSE(c_close["payload"].value("peri_rdy", true));
        EXPECT_FALSE(c_close["payload"].value("aut_ext_motion_permitted", true));
        expect_stuck_high_blocked(ae_en ? "1D_fence_toggle_ae_true_stuck_high" : "1D_fence_toggle_ae_false_stuck_high");
    }

    // 1E) SELECT_ROBOT_MODEL & EXT -> AUTO sync: native EXT resets peri_rdy & aut_ext_motion_permitted; aut_ext_enabled=true clears aut_ext_motion_permitted on leaving EXT & trips on re-entering EXT
    configure_ext(false);
    h.CompleteAutExtHandshake();
    ASSERT_TRUE(h.runner.Interlocks().aut_ext_motion_permitted);
    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "AUTO"}})["type"], "OPERATION_MODE_CHANGED");
    EXPECT_FALSE(h.Call("GET_WAVE7_CELL_SPLINE_STATE")["payload"].value("peri_rdy", true));
    EXPECT_FALSE(h.runner.Interlocks().aut_ext_motion_permitted);

    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "EXT"}})["type"], "OPERATION_MODE_CHANGED");
    h.CompleteAutExtHandshake();
    ASSERT_EQ(h.Call("SELECT_ROBOT_MODEL", {{"model_id", "robot_package_e2_valid"}})["type"], "SELECT_ROBOT_MODEL_ACK");
    EXPECT_FALSE(h.Call("GET_WAVE7_CELL_SPLINE_STATE")["payload"].value("peri_rdy", true));
    EXPECT_FALSE(h.runner.Interlocks().aut_ext_motion_permitted);
    ASSERT_EQ(h.Call("START_HOMING", {{"speed_scale", 0.25}})["type"], "HOMING_STATE");
    ASSERT_EQ(h.runner.RunUntilSettled(2000ULL), jobs::MotionStatus::OK);
    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "EXT"}})["type"], "OPERATION_MODE_CHANGED");
    expect_stuck_high_blocked("1E_post_select_robot_stuck_high");

    configure_ext(true);
    h.CompleteAutExtHandshake();
    ASSERT_TRUE(h.runner.Interlocks().aut_ext_motion_permitted);
    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "AUTO"}})["type"], "OPERATION_MODE_CHANGED");
    EXPECT_FALSE(h.runner.Interlocks().aut_ext_motion_permitted);
    EXPECT_FALSE(h.Call("GET_WAVE7_CELL_SPLINE_STATE")["payload"].value("peri_rdy", true));
    EXPECT_TRUE(h.Call("GET_WAVE7_CELL_SPLINE_STATE")["payload"].value("stopmess", false));
    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "EXT"}})["type"], "OPERATION_MODE_CHANGED");
    EXPECT_FALSE(h.Call("GET_WAVE7_CELL_SPLINE_STATE")["payload"].value("peri_rdy", true));
    EXPECT_FALSE(h.runner.Interlocks().aut_ext_motion_permitted);
    expect_stuck_high_blocked("1E_reenter_ext_ae_true_stuck_high");

    // 2) MAJOR-1: Post-COMPLETED CRATER_FILL live arc MUST be cut immediately on STEP_AUT_EXT_PLC_IO safety drop
    //    (user_saf_closed=false, move_enable=false, drives_off_n=false) in BOTH EXT and AUTO + aut_ext_enabled=true!
    struct CraterDropCase { const char* mode_str; bool aut_ext_en; bool usaf; bool me; bool doff; const char* tag; };
    const std::array<CraterDropCase, 6> crater_cases{{
        {"EXT", false, false, true, true, "EXT_drop_user_saf"},
        {"EXT", false, true, false, true, "EXT_drop_move_enable"},
        {"EXT", false, true, true, false, "EXT_drop_drives_off_n"},
        {"AUTO", true, false, true, true, "AUTO_AE_drop_user_saf"},
        {"AUTO", true, true, false, true, "AUTO_AE_drop_move_enable"},
        {"AUTO", true, true, true, false, "AUTO_AE_drop_drives_off_n"},
    }};
    for (const auto& cc : crater_cases) {
        h.SettleAll();
        if (h.weld.IsWeldFaultLatched()) ASSERT_EQ(h.Call("ACKNOWLEDGE_SAFETY_FAULT", {{"operator_confirmed", true}})["type"], "FAULT_ACKNOWLEDGED");
        ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "T1"}})["type"], "OPERATION_MODE_CHANGED") << cc.tag;
        ASSERT_EQ(h.Call("START_HOMING", {{"speed_scale", 0.25}})["type"], "HOMING_STATE") << cc.tag;
        ASSERT_EQ(h.runner.RunUntilSettled(2000ULL), jobs::MotionStatus::OK) << cc.tag;
        configure_ext(cc.aut_ext_en);
        ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", cc.mode_str}})["type"], "OPERATION_MODE_CHANGED") << cc.tag;
        h.CompleteAutExtHandshake();
        ASSERT_EQ(h.Call("IMPORT_WELD_JOB", {{"job_id", "cyp_r2_noretract"}})["type"], "WELD_JOB_IMPORTED") << cc.tag;
        ASSERT_EQ(h.Call("START_JOB", {{"allow_t1_dry_run", false}})["type"], "JOB_STARTED") << cc.tag;

        bool reached_post_completed_crater = false;
        for (int i = 0; i < 20000; ++i) {
            h.StepAll1ms();
            if (h.jobs.State() == jobs::JobState::COMPLETED && h.runner.State() == jobs::RunnerState::IDLE &&
                h.weld.ProcessController().State() == welding::WeldState::CRATER_FILL && h.wp.LastCommand().arc_enable_cmd) {
                reached_post_completed_crater = true;
                break;
            }
        }
        ASSERT_TRUE(reached_post_completed_crater) << cc.tag << " jobs=" << jobs::ToString(h.jobs.State())
                                                   << " runner=" << jobs::ToString(h.runner.State())
                                                   << " weld=" << welding::ToString(h.weld.ProcessController().State())
                                                   << " arc=" << h.wp.LastCommand().arc_enable_cmd;

        const auto r_cut = h.Call("STEP_AUT_EXT_PLC_IO", {{"user_saf_closed", cc.usaf}, {"move_enable", cc.me}, {"drives_off_n", cc.doff},
                                                          {"drives_on", false}, {"conf_mess", false}, {"pgno_valid", false},
                                                          {"ext_start", false}, {"pgno_bits", 0}});
        ASSERT_EQ(r_cut["type"], "AUT_EXT_PLC_STEPPED") << cc.tag << " " << r_cut.dump();
        // Immediate arc cut (0 extra ticks!)
        EXPECT_FALSE(h.wp.LastCommand().arc_enable_cmd) << cc.tag;
        EXPECT_NE(h.weld.ProcessController().State(), welding::WeldState::CRATER_FILL) << cc.tag;
        const auto ws_after = h.Call("GET_WELD_STATE")["payload"];
        EXPECT_FALSE(ws_after.value("arc_cmd", true)) << cc.tag;
        EXPECT_NE(ws_after["weld_state"], "CRATER_FILL") << cc.tag;
        if (std::string(cc.mode_str) == "EXT") EXPECT_FALSE(h.runner.Interlocks().aut_ext_motion_permitted) << cc.tag;
        // Subsequent ticks must NEVER re-ignite arc
        h.wp.ResetLatches();
        for (int k = 0; k < 20; ++k) h.StepAll1ms();
        EXPECT_FALSE(h.wp.ever_arc_enabled) << cc.tag;
    }
}

TEST(B24Debt01U2aIpcAutExtR3, UnitAdversarialAuditSplitStopBounceExtLeakAndPayloadFaultDesync) {
    U2aHarness h("r3_audit", 250000000ULL, true);
    h.SelectAndHome();
    h.SaveWaypointJob("wp_r3a", 0.22, 0.80);

    auto configure_ext = [&](bool aut_ext_en) {
        ASSERT_EQ(h.Call("CONFIGURE_AUT_EXT_CELL", {{"user_saf_closed", true}, {"aut_ext_enabled", aut_ext_en},
                                                    {"move_enable_input_index", 101}, {"pgno_type", "BINARY"},
                                                    {"pgno_length", 8}, {"pgno_parity", "EVEN"},
                                                    {"allowlist", nlohmann::json::array({{{"pgno", 5}, {"job_id", "wp_r3a"}}})}})["type"],
                  "AUT_EXT_CELL_CONFIGURED");
    };
    auto rehome = [&]() {
        (void)h.Call("STOP_JOB");
        h.SettleAll();
        ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "T1"}})["type"], "OPERATION_MODE_CHANGED");
        ASSERT_EQ(h.Call("START_HOMING", {{"speed_scale", 0.25}})["type"], "HOMING_STATE");
        ASSERT_EQ(h.runner.RunUntilSettled(2000ULL), jobs::MotionStatus::OK);
    };

    // Bug 1A: EXT split two-scan bounce during STOPPING_HOLD (drives_on=true, conf_mess=false) MUST NOT latch peri_rdy!
    configure_ext(false);
    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "EXT"}})["type"], "OPERATION_MODE_CHANGED");
    h.CompleteAutExtHandshake();
    ASSERT_EQ(h.Call("LOAD_JOB", {{"job_id", "wp_r3a"}})["type"], "JOB_LOADED");
    ASSERT_EQ(h.Call("START_JOB", {{"allow_t1_dry_run", false}})["type"], "JOB_STARTED");
    for (int i = 0; i < 20; ++i) h.StepAll1ms();
    ASSERT_EQ(h.runner.State(), jobs::RunnerState::TRAJECTORY_ACTIVE);
    const auto drop1a = h.Call("STEP_AUT_EXT_PLC_IO", {{"user_saf_closed", true}, {"move_enable", false}, {"drives_off_n", true},
                                                       {"drives_on", false}, {"conf_mess", false}, {"pgno_valid", false},
                                                       {"ext_start", false}, {"pgno_bits", 0}});
    ASSERT_EQ(drop1a["type"], "AUT_EXT_PLC_STEPPED");
    EXPECT_EQ(drop1a["payload"]["aut_ext_fault_code"], "MOVE_ENABLE_LOW");
    ASSERT_EQ(h.runner.State(), jobs::RunnerState::STOPPING_HOLD);
    // Scan 1 during STOPPING_HOLD: raise ONLY drives_on=true (conf_mess=false)
    const auto sp1a = h.Call("STEP_AUT_EXT_PLC_IO", {{"user_saf_closed", true}, {"move_enable", true}, {"drives_off_n", true},
                                                     {"drives_on", true}, {"conf_mess", false}, {"pgno_valid", false},
                                                     {"ext_start", false}, {"pgno_bits", 0}});
    ASSERT_EQ(sp1a["type"], "AUT_EXT_PLC_STEPPED");
    EXPECT_FALSE(sp1a["payload"].value("peri_rdy", true)) << "1A_peri_rdy_latched_during_stopping_hold";
    EXPECT_TRUE(sp1a["payload"].value("stopmess", false));
    h.SettleAll();
    ASSERT_EQ(h.runner.State(), jobs::RunnerState::IDLE);
    // Scan 2 after IDLE with drives_on STUCK HIGH + conf_mess rising + ext_start rising MUST NOT arm or start!
    const auto sp2a = h.Call("STEP_AUT_EXT_PLC_IO", {{"user_saf_closed", true}, {"move_enable", true}, {"drives_off_n", true},
                                                     {"drives_on", true}, {"conf_mess", true}, {"pgno_valid", true},
                                                     {"ext_start", true}, {"pgno_bits", 5}, {"pgno_parity_bit", false}});
    ASSERT_EQ(sp2a["type"], "AUT_EXT_PLC_STEPPED");
    EXPECT_FALSE(sp2a["payload"].value("peri_rdy", true)) << "1A_stuck_drives_on_auto_armed";
    EXPECT_FALSE(sp2a["payload"].value("aut_ext_motion_permitted", true)) << "1A_stuck_drives_on_auto_permitted";
    EXPECT_FALSE(sp2a["payload"].value("start_triggered", true)) << "1A_stuck_drives_on_auto_started";
    EXPECT_NE(h.jobs.State(), jobs::JobState::RUNNING);

    // Bug 1B: EXT split two-scan bounce during STOPPING_HOLD (drives_on=false, conf_mess=true) MUST NOT clear stopmess!
    rehome();
    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "EXT"}})["type"], "OPERATION_MODE_CHANGED");
    h.CompleteAutExtHandshake();
    ASSERT_EQ(h.Call("LOAD_JOB", {{"job_id", "wp_r3a"}})["type"], "JOB_LOADED");
    ASSERT_EQ(h.Call("START_JOB", {{"allow_t1_dry_run", false}})["type"], "JOB_STARTED");
    for (int i = 0; i < 20; ++i) h.StepAll1ms();
    ASSERT_EQ(h.Call("STEP_AUT_EXT_PLC_IO", {{"user_saf_closed", true}, {"move_enable", false}, {"drives_off_n", true},
                                             {"drives_on", false}, {"conf_mess", false}, {"pgno_valid", false},
                                             {"ext_start", false}, {"pgno_bits", 0}})["type"],
              "AUT_EXT_PLC_STEPPED");
    ASSERT_EQ(h.runner.State(), jobs::RunnerState::STOPPING_HOLD);
    // Scan 1 during STOPPING_HOLD: raise ONLY conf_mess=true (drives_on=false)
    const auto sp1b = h.Call("STEP_AUT_EXT_PLC_IO", {{"user_saf_closed", true}, {"move_enable", true}, {"drives_off_n", true},
                                                     {"drives_on", false}, {"conf_mess", true}, {"pgno_valid", false},
                                                     {"ext_start", false}, {"pgno_bits", 0}});
    ASSERT_EQ(sp1b["type"], "AUT_EXT_PLC_STEPPED");
    EXPECT_TRUE(sp1b["payload"].value("stopmess", false)) << "1B_stopmess_cleared_during_stopping_hold";
    EXPECT_FALSE(sp1b["payload"].value("peri_rdy", true));
    h.SettleAll();
    ASSERT_EQ(h.runner.State(), jobs::RunnerState::IDLE);
    // Scan 2 after IDLE with conf_mess STUCK HIGH + drives_on rising + ext_start rising MUST NOT arm or start!
    const auto sp2b = h.Call("STEP_AUT_EXT_PLC_IO", {{"user_saf_closed", true}, {"move_enable", true}, {"drives_off_n", true},
                                                     {"drives_on", true}, {"conf_mess", true}, {"pgno_valid", true},
                                                     {"ext_start", true}, {"pgno_bits", 5}, {"pgno_parity_bit", false}});
    ASSERT_EQ(sp2b["type"], "AUT_EXT_PLC_STEPPED");
    EXPECT_TRUE(sp2b["payload"].value("stopmess", false)) << "1B_stuck_conf_mess_auto_cleared";
    EXPECT_FALSE(sp2b["payload"].value("aut_ext_motion_permitted", true)) << "1B_stuck_conf_mess_auto_permitted";
    EXPECT_FALSE(sp2b["payload"].value("start_triggered", true)) << "1B_stuck_conf_mess_auto_started";
    EXPECT_NE(h.jobs.State(), jobs::JobState::RUNNING);

    // Bug 1C: AUTO + aut_ext_enabled=true bounce during STOPPING_HOLD MUST NOT latch peri_rdy/!stopmess!
    rehome();
    configure_ext(true);
    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "AUTO"}})["type"], "OPERATION_MODE_CHANGED");
    h.CompleteAutExtHandshake();
    ASSERT_EQ(h.Call("LOAD_JOB", {{"job_id", "wp_r3a"}})["type"], "JOB_LOADED");
    ASSERT_EQ(h.Call("START_JOB", {{"allow_t1_dry_run", false}})["type"], "JOB_STARTED");
    for (int i = 0; i < 20; ++i) h.StepAll1ms();
    ASSERT_EQ(h.Call("STEP_AUT_EXT_PLC_IO", {{"user_saf_closed", true}, {"move_enable", false}, {"drives_off_n", true},
                                             {"drives_on", false}, {"conf_mess", false}, {"pgno_valid", false},
                                             {"ext_start", false}, {"pgno_bits", 0}})["type"],
              "AUT_EXT_PLC_STEPPED");
    ASSERT_EQ(h.runner.State(), jobs::RunnerState::STOPPING_HOLD);
    const auto sp1c = h.Call("STEP_AUT_EXT_PLC_IO", {{"user_saf_closed", true}, {"move_enable", true}, {"drives_off_n", true},
                                                     {"drives_on", true}, {"conf_mess", true}, {"pgno_valid", false},
                                                     {"ext_start", false}, {"pgno_bits", 0}});
    ASSERT_EQ(sp1c["type"], "AUT_EXT_PLC_STEPPED");
    EXPECT_FALSE(sp1c["payload"].value("peri_rdy", true)) << "1C_auto_ae_peri_rdy_latched_during_stopping_hold";
    EXPECT_TRUE(sp1c["payload"].value("stopmess", false)) << "1C_auto_ae_stopmess_cleared_during_stopping_hold";
    h.SettleAll();

    // Bug 2A: EXT -> AUTO with aut_ext_enabled=true MUST clear peri_rdy & block START_JOB in AUTO & block stuck-HIGH!
    rehome();
    configure_ext(true);
    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "EXT"}})["type"], "OPERATION_MODE_CHANGED");
    h.CompleteAutExtHandshake();
    ASSERT_TRUE(h.runner.Interlocks().aut_ext_motion_permitted);
    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "AUTO"}})["type"], "OPERATION_MODE_CHANGED");
    const auto w7_2a = h.Call("GET_WAVE7_CELL_SPLINE_STATE")["payload"];
    EXPECT_FALSE(w7_2a.value("peri_rdy", true)) << "2A_peri_rdy_leaked_ext_to_auto";
    EXPECT_TRUE(w7_2a.value("stopmess", false));
    EXPECT_FALSE(w7_2a.value("aut_ext_motion_permitted", true));
    ASSERT_EQ(h.Call("LOAD_JOB", {{"job_id", "wp_r3a"}})["type"], "JOB_LOADED");
    EXPECT_EQ(h.Call("START_JOB", {{"allow_t1_dry_run", false}})["payload"]["error_code"], "PREFLIGHT_FAILED");

    // Bug 2B: EXT -> SELECT_ROBOT_MODEL(same) with aut_ext_enabled=true MUST clear peri_rdy!
    rehome();
    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "EXT"}})["type"], "OPERATION_MODE_CHANGED");
    h.CompleteAutExtHandshake();
    ASSERT_EQ(h.Call("SELECT_ROBOT_MODEL", {{"model_id", "robot_package_e2_valid"}})["type"], "SELECT_ROBOT_MODEL_ACK");
    const auto w7_2b = h.Call("GET_WAVE7_CELL_SPLINE_STATE")["payload"];
    EXPECT_FALSE(w7_2b.value("peri_rdy", true)) << "2B_peri_rdy_leaked_ext_select_model";
    EXPECT_TRUE(w7_2b.value("stopmess", false));
    EXPECT_FALSE(w7_2b.value("aut_ext_motion_permitted", true));

    // Bug 2C: AUTO + aut_ext_enabled=true -> SELECT_ROBOT_MODEL(different model) MUST clear peri_rdy!
    ASSERT_EQ(h.Call("START_HOMING", {{"speed_scale", 0.25}})["type"], "HOMING_STATE");
    ASSERT_EQ(h.runner.RunUntilSettled(2000ULL), jobs::MotionStatus::OK);
    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "AUTO"}})["type"], "OPERATION_MODE_CHANGED");
    h.CompleteAutExtHandshake();
    ASSERT_TRUE(h.Call("GET_WAVE7_CELL_SPLINE_STATE")["payload"].value("peri_rdy", false));
    ASSERT_EQ(h.Call("SELECT_ROBOT_MODEL", {{"model_id", "ndof_cobot_7r"}, {"tcp_id", "cobot_torch"}})["type"], "SELECT_ROBOT_MODEL_ACK");
    const auto w7_2c = h.Call("GET_WAVE7_CELL_SPLINE_STATE")["payload"];
    EXPECT_FALSE(w7_2c.value("peri_rdy", true)) << "2C_peri_rdy_leaked_across_different_robot_model";
    EXPECT_TRUE(w7_2c.value("stopmess", false));

    // Restore primary 6R model & home for Bug 3A/3B
    ASSERT_EQ(h.Call("SELECT_ROBOT_MODEL", {{"model_id", "robot_package_e2_valid"}, {"tcp_id", "welding_torch"}})["type"], "SELECT_ROBOT_MODEL_ACK");
    ASSERT_EQ(h.Call("START_HOMING", {{"speed_scale", 0.25}})["type"], "HOMING_STATE");
    ASSERT_EQ(h.runner.RunUntilSettled(2000ULL), jobs::MotionStatus::OK);

    // Bug 3A: Corrupt payload file on disk during EXT -> SyncPayloadState MUST trip aut_ext_ 1-to-1 with aut_ext_motion_permitted!
    configure_ext(false);
    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "EXT"}})["type"], "OPERATION_MODE_CHANGED");
    h.CompleteAutExtHandshake();
    ASSERT_TRUE(h.runner.Interlocks().aut_ext_motion_permitted);
    const auto pdir = h.base / "tools" / "payloads" / "robot_package_e2_valid";
    std::filesystem::create_directories(pdir);
    { std::ofstream pf(pdir / "payload_rev_000001.json", std::ios::binary | std::ios::trunc); pf << "{corrupt_payload"; }
    // Trigger re-sync via SELECT_ACTIVE_TOOL(same) -> GET_WAVE7_CELL_SPLINE_STATE
    ASSERT_EQ(h.Call("SELECT_ACTIVE_TOOL", {{"tcp_id", "welding_torch"}})["type"], "ACTIVE_TOOL_SELECTED");
    const auto w7_3a = h.Call("GET_WAVE7_CELL_SPLINE_STATE")["payload"];
    EXPECT_TRUE(w7_3a.value("payload_corrupt", false));
    EXPECT_FALSE(w7_3a.value("aut_ext_motion_permitted", true));
    EXPECT_FALSE(w7_3a.value("peri_rdy", true)) << "3A_peri_rdy_desync_on_corrupt_payload";
    EXPECT_TRUE(w7_3a.value("stopmess", false)) << "3A_stopmess_desync_on_corrupt_payload";
    EXPECT_EQ(w7_3a["aut_ext_fault_code"], "PAYLOAD_FAULT");
    // Restore valid payload revision file (without deleting) and verify stuck-HIGH PLC stays blocked until 0 -> 1 edge!
    { std::ofstream pf(pdir / "payload_rev_000001.json", std::ios::binary | std::ios::trunc);
      pf << "{\"schema_version\":\"tool-payload-registry/0.1\",\"revision\":1,\"model_id\":\"robot_package_e2_valid\","
            "\"units\":{\"mass\":\"kg\",\"length\":\"mm\",\"moment\":\"Nm\",\"inertia\":\"kgm2\"},"
            "\"rated_envelope\":{\"rated_mass_kg\":12.0,\"max_radial_moment_nm\":60.0,\"max_axial_moment_nm\":40.0,"
            "\"max_static_moment_nm\":60.0,\"max_flange_inertia_kgm2\":1.5,\"min_derating_scale\":0.5},"
            "\"tools\":[{\"tcp_id\":\"welding_torch\",\"mass_kg\":3.0,\"cog_xyz_mm\":[0,0,60],"
            "\"principal_inertia_kgm2\":[0.02,0.02,0.01],\"load_verified\":true}]}\n"; }
    ASSERT_EQ(h.Call("SELECT_ACTIVE_TOOL", {{"tcp_id", "welding_torch"}})["type"], "ACTIVE_TOOL_SELECTED");
    const auto st3a = h.Call("STEP_AUT_EXT_PLC_IO", {{"user_saf_closed", true}, {"move_enable", true}, {"drives_off_n", true},
                                                     {"drives_on", true}, {"conf_mess", true}, {"pgno_valid", true},
                                                     {"ext_start", true}, {"pgno_bits", 5}, {"pgno_parity_bit", false}});
    EXPECT_FALSE(st3a["payload"].value("peri_rdy", true));
    EXPECT_FALSE(st3a["payload"].value("aut_ext_motion_permitted", true));

    // Bug 3B: Out-of-band RT hardware E-stop (FAULT_LATCHED) in EXT BEFORE STEP_AUT_EXT_PLC_IO/ACK -> immediate 1-to-1 sync!
    h.CompleteAutExtHandshake();
    ASSERT_TRUE(h.runner.Interlocks().aut_ext_motion_permitted);
    h.fb.SetHardwareEstop(true);
    (void)h.runner.StepCycle();
    ASSERT_EQ(h.runner.State(), jobs::RunnerState::FAULT_LATCHED);
    const auto w7_3b = h.Call("GET_WAVE7_CELL_SPLINE_STATE")["payload"];
    EXPECT_FALSE(w7_3b.value("aut_ext_motion_permitted", true));
    EXPECT_FALSE(w7_3b.value("peri_rdy", true)) << "3B_stale_peri_rdy_while_fault_latched";
    EXPECT_TRUE(w7_3b.value("stopmess", false)) << "3B_stale_stopmess_while_fault_latched";
    EXPECT_EQ(w7_3b["aut_ext_fault_code"], "ESTOP_ACTIVE");
    const auto sb_3b = h.Call("EXPORT_SUPPORT_BUNDLE", {{"bundle_id", "r3_estop_sync"}});
    ASSERT_EQ(sb_3b["type"], "SUPPORT_BUNDLE_EXPORTED") << sb_3b.dump();
    {
        std::ifstream af(std::filesystem::u8path(sb_3b["payload"].value("bundle_dir", "")) / "aut_ext_snapshot.json", std::ios::binary);
        const auto aj = nlohmann::json::parse(af, nullptr, false);
        ASSERT_TRUE(aj.is_object());
        EXPECT_FALSE(aj.value("peri_rdy", true));
        EXPECT_TRUE(aj.value("stopmess", false));
        EXPECT_EQ(aj.value("fault_code", ""), "ESTOP_ACTIVE");
    }
    h.fb.SetHardwareEstop(false);
    ASSERT_EQ(h.Call("ACKNOWLEDGE_SAFETY_FAULT", {{"operator_confirmed", true}})["type"], "FAULT_ACKNOWLEDGED");
}
}  // namespace

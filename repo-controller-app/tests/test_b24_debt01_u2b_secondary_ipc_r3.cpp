// B24-DEBT01-U2B-SECONDARY-IPC-AND-KUKA-E2E (R3): 4-group safety tests (Unit, Property, Fuzz, Timing)
// verifying all 7 secondary IPC coordinators against OperationModePolicy (1A/2A/3A/D1).
#include <gtest/gtest.h>
#include "robotcontroller/ipc/CellSharedContext.hpp"
#include "robotcontroller/ipc/ControllerDaemonHost.hpp"
#include "robotcontroller/ipc/PositionerRtcpCoordinator.hpp"
#include "robotcontroller/ipc/ScanToWeldCoordinator.hpp"
#include "robotcontroller/ipc/SeamTrackingIpcCoordinator.hpp"
#include "robotcontroller/ipc/Wave8CellOpsCoordinator.hpp"
#include <robotcore/config/RobotPackageLoader.hpp>
#include <robotcore/kinematics/PositionerKinematics.hpp>
#include <nlohmann/json.hpp>
#include <zmq.hpp>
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

namespace {
using namespace robotcontroller;
std::atomic<uint64_t> g_u2b_seq{1ULL};

std::filesystem::path MakeScratch(const char* tag) {
    const auto d = std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) /
                   ("b24u2b_" + std::string(tag) + "_" + std::to_string(dataplane::DefaultMonotonicNowNs()) + "_" +
                    std::to_string(g_u2b_seq.fetch_add(1ULL)));
    for (const char* sub : {"packages", "jobs", "tools", "data"}) std::filesystem::create_directories(d / sub);
    return d;
}

void WriteU2bPackages(const std::filesystem::path& pkg_dir) {
    const char* k6 =
        "kinematics: {convention: standard_dh, ik_solver: auto, wrist_type: spherical, tcp_xyz_mm: [0, 0, 100], "
        "tcp_rpy_deg: [0, 0, 0], home_position_deg: [0, -20, 35, 0, -75, 0], joints: ["
        "{name: j1, revolute: true, dh: {a_mm: 150, alpha_deg: -90, d_mm: 505, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -180, q_max_deg: 180, max_velocity_deg_s: 180, max_acceleration_deg_s2: 360, max_jerk_deg_s3: 1800}},"
        "{name: j2, revolute: true, dh: {a_mm: 760, alpha_deg: 0, d_mm: 0, theta_offset_deg: -90, sign: 1}, limits: {q_min_deg: -120, q_max_deg: 120, max_velocity_deg_s: 150, max_acceleration_deg_s2: 300, max_jerk_deg_s3: 1500}},"
        "{name: j3, revolute: true, dh: {a_mm: 0, alpha_deg: 90, d_mm: 0, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -150, q_max_deg: 150, max_velocity_deg_s: 150, max_acceleration_deg_s2: 300, max_jerk_deg_s3: 1500}},"
        "{name: j4, revolute: true, dh: {a_mm: 0, alpha_deg: -90, d_mm: 900, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -180, q_max_deg: 180, max_velocity_deg_s: 240, max_acceleration_deg_s2: 480, max_jerk_deg_s3: 2400}},"
        "{name: j5, revolute: true, dh: {a_mm: 0, alpha_deg: 90, d_mm: 0, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -120, q_max_deg: 120, max_velocity_deg_s: 240, max_acceleration_deg_s2: 480, max_jerk_deg_s3: 2400}},"
        "{name: j6, revolute: true, dh: {a_mm: 0, alpha_deg: 0, d_mm: 100, theta_offset_deg: 0, sign: -1}, limits: {q_min_deg: -360, q_max_deg: 360, max_velocity_deg_s: 300, max_acceleration_deg_s2: 600, max_jerk_deg_s3: 3000}}]}\n";
    const char* s6 =
        "safety: {cycle_ns: 1000000, stale_feedback_ns: 5000000, stale_command_ns: 2000000, strictness: hard_reject, "
        "allow_seam_offset: true, check_velocity: true, check_acceleration: true, check_cartesian: true, "
        "check_singularity: true, check_process: true, workspace_x_min: -3000, workspace_x_max: 3000, "
        "workspace_y_min: -3000, workspace_y_max: 3000, workspace_z_min: -3000, workspace_z_max: 3000, "
        "sigma_min_threshold: 0.001, jacobian_linear_scale_mm: 1000, torch_angle_max_deg: 150, "
        "travel_speed_max_mm_s: 1500, wire_feed_max_mm_min: 12000, work_normal: [0, 0, -1]}\n";
    std::ofstream(pkg_dir / "ma2010_d500_8axis.yaml", std::ios::binary | std::ios::trunc)
        << "name: ma2010_d500_8axis\n" << k6
        << "external_axes: {base_xyz_mm: [-980, 0, 840], base_rpy_deg: [0, 0, 0], faceplate_xyz_mm: [0, 0, 120], faceplate_rpy_deg: [0, 0, 0], "
           "joints: [{name: E1, type: rotary, origin_xyz_mm: [0, 0, 260], origin_rpy_deg: [0, 0, 0], axis: [0, -1, 0], home_deg: 0, "
           "limits: {q_min_deg: -135, q_max_deg: 135, max_velocity_deg_s: 80, max_acceleration_deg_s2: 240, max_jerk_deg_s3: 1200}},"
           "{name: E2, type: rotary, origin_xyz_mm: [0, 0, 0], origin_rpy_deg: [0, 0, 0], axis: [0, 0, -1], home_deg: 0, "
           "limits: {q_min_deg: -200, q_max_deg: 200, max_velocity_deg_s: 160, max_acceleration_deg_s2: 480, max_jerk_deg_s3: 2400}}]}\n"
        << s6;
    std::ofstream(pkg_dir / "seam_6axis_valid.yaml", std::ios::binary | std::ios::trunc)
        << "name: seam_6axis_valid\n" << k6 << s6;
}

std::string MakeEnv(const std::string& type, int64_t& ts, nlohmann::json pl = nlohmann::json::object()) {
    ++ts;
    return nlohmann::json{{"schema_version", "ipc/1.1"}, {"type", type}, {"correlation_id", "u2b-" + std::to_string(ts)},
                          {"ts_ms", ts}, {"payload", std::move(pl)}}.dump();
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
};

struct MockBeadPerceptionStub {
    zmq::context_t zctx{1};
    zmq::socket_t rep{zctx, zmq::socket_type::rep};
    std::atomic<bool> stop{false};
    std::thread thr;
    std::string endpoint;

    MockBeadPerceptionStub() {
        rep.set(zmq::sockopt::linger, 0);
        rep.set(zmq::sockopt::rcvtimeo, 30);
        rep.bind("tcp://127.0.0.1:0");
        endpoint = rep.get(zmq::sockopt::last_endpoint);
        thr = std::thread([this]() {
            nlohmann::json ws = nlohmann::json::object();
            uint64_t seq = 0;
            while (!stop.load(std::memory_order_acquire)) {
                zmq::message_t m;
                if (!rep.recv(m, zmq::recv_flags::none)) continue;
                const auto rj = nlohmann::json::parse(m.to_string(), nullptr, false);
                const std::string tp = rj.value("type", ""), cid = rj.value("correlation_id", "");
                const auto& pl = rj["payload"];
                if (tp == "SET_WORLD_SNAPSHOT") {
                    ws = pl["world_snapshot"];
                    rep.send(zmq::buffer(nlohmann::json{{"schema_version", "perception-ipc/0.1"}, {"type", "WORLD_SNAPSHOT_ACK"},
                                                        {"correlation_id", cid}, {"ts_ms", 1},
                                                        {"payload", {{"ok", true}, {"scene_revision", ws.value("scene_revision", 1ULL)}}}}.dump()),
                             zmq::send_flags::none);
                } else if (tp == "INSPECT_WELD_BEAD") {
                    const uint64_t now_ns = dataplane::DefaultMonotonicNowNs(), srev = ws.value("scene_revision", 1ULL);
                    std::array<double, 16> tbw{1, 0, 0, 750, 0, 1, 0, 0, 0, 0, 1, 450, 0, 0, 0, 1};
                    for (const auto& f : ws["frames"])
                        if (f.value("frame_id", "") == pl.value("workpiece_frame_id", ""))
                            tbw = f["transform_parent_to_frame"].get<std::array<double, 16>>();
                    const std::string pid = "beadqa_u2b_" + std::to_string(++seq);
                    std::vector<std::array<double, 3>> kw, kb;
                    for (int i = 0; i < 5; ++i) {
                        const std::array<double, 3> p{8.0 * i, 0.0, 0.0};
                        kw.push_back(p);
                        kb.push_back({tbw[0] * p[0] + tbw[1] * p[1] + tbw[2] * p[2] + tbw[3],
                                      tbw[4] * p[0] + tbw[5] * p[1] + tbw[6] * p[2] + tbw[7],
                                      tbw[8] * p[0] + tbw[9] * p[1] + tbw[10] * p[2] + tbw[11]});
                    }
                    rep.send(zmq::buffer(nlohmann::json{
                        {"schema_version", "perception-ipc/0.1"}, {"type", "WELD_BEAD_INSPECTION"},
                        {"correlation_id", cid}, {"ts_ms", 1},
                        {"payload", {{"ok", true}, {"world_snapshot", ws}, {"weld_bead_inspection", {
                            {"proposal_id", pid}, {"seam_id", pl.value("seam_id", "s1")},
                            {"workpiece_frame_id", pl.value("workpiece_frame_id", "")}, {"review_status", "proposal"},
                            {"quality_class", "REWORK_CAP_PROPOSAL"}, {"rework_permitted", true},
                            {"trim_clamped", false}, {"defect_reason", "UNDERFILL_CAP"},
                            {"model_id", "postweld_bead_inspector_v1"}, {"model_version", "0.1.0"},
                            {"ts_ns", now_ns}, {"scene_revision", srev}, {"T_base_workpiece", tbw},
                            {"total_arc_length_mm", 32.0}, {"rework_travel_trim_ratio", -0.10},
                            {"rework_wire_trim_ratio", 0.12}, {"confidence", 0.94},
                            {"spline_knots_wp_mm", kw}, {"spline_knots_base_mm", kb},
                            {"rework_knots_wp_mm", kw}, {"rework_knots_base_mm", kb},
                            {"stations", nlohmann::json::array({{{"surface_normal_wp", {0.0, 0.0, 1.0}}}})}}}}}}.dump()),
                             zmq::send_flags::none);
                }
            }
        });
    }
    ~MockBeadPerceptionStub() {
        stop.store(true, std::memory_order_release);
        if (thr.joinable()) thr.join();
        rep.close();
    }
};

struct U2bHarness {
    std::filesystem::path base;
    jobs::SimulatedFeedbackPort fb{};
    SpyWeldPort wp{};
    jobs::MotionSimRunner runner;
    jobs::JobManager jobs;
    ipc::IpcWorkspaceConfig ws;
    ipc::WeldWorkflowCoordinator weld;
    ipc::CellSharedContext ctx;
    ipc::IpcDispatcher disp;
    int64_t ts = 1;

    explicit U2bHarness(const char* tag, uint64_t wd_ns = 30000000ULL, const std::string& perc_ep = "")
        : base(MakeScratch(tag)),
          runner(fb, nullptr, wd_ns),
          jobs(runner),
          ws{base / "packages", base / "jobs", base / "tools"},
          weld(runner, jobs, wp, ws, nullptr),
          ctx(runner, jobs, &weld, ws, perc_ep, nullptr, 300u, nullptr, "", true, &wp),
          disp(runner, jobs, ws, nullptr) {
        WriteU2bPackages(base / "packages");
        wp.SetGasPressureOk(true);
        wp.SetIgnitionDelayNs(2000000ULL);
        disp.SetWeldCoordinator(&weld);
        disp.SetCellContext(&ctx);
    }

    nlohmann::json Call(const std::string& t, nlohmann::json pl = nlohmann::json::object()) {
        return nlohmann::json::parse(disp.HandleRawRequest(MakeEnv(t, ts, std::move(pl))), nullptr, false);
    }

    void SelectAndHome(const char* model_id) {
        ASSERT_EQ(Call("SELECT_ROBOT_MODEL", {{"model_id", model_id}})["type"], "SELECT_ROBOT_MODEL_ACK");
        ASSERT_EQ(Call("START_HOMING", {{"speed_scale", 0.25}})["type"], "HOMING_STATE");
        ASSERT_EQ(runner.RunUntilSettled(2000ULL), jobs::MotionStatus::OK);
        ASSERT_TRUE(runner.IsHomed());
    }

    void ConfigureRecipe(double travel_mm_s = 35.0) {
        ASSERT_EQ(Call("SET_WELD_RECIPE", {{"recipe_id", "mig_u2b"}, {"wire_feed_mm_min", 6000.0}, {"voltage_v", 21.0},
                                           {"current_a", 180.0}, {"travel_speed_mm_s", travel_mm_s},
                                           {"preflow_ms", 2.0}, {"crater_fill_ms", 3.0}, {"postflow_ms", 3.0},
                                           {"crater_wire_feed_mm_min", 3500.0}, {"crater_voltage_v", 17.5}})["type"],
                  "WELD_RECIPE_ACK");
    }

    void Calibrate8AxisPositioner() {
        robotcore::config::RobotPackage pkg8{};
        ASSERT_TRUE(robotcore::config::LoadRobotPackage((base / "packages" / "ma2010_d500_8axis.yaml").u8string(), pkg8).ok);
        ASSERT_EQ(Call("START_POSITIONER_CALIB", {{"phase", "POSITIONER_BASE"}})["type"], "POSITIONER_CALIB_STARTED");
        for (const auto& pt : std::vector<std::array<double, 3>>{{-980.0, 0.0, 840.0}, {-880.0, 0.0, 840.0}, {-980.0, 100.0, 840.0}})
            ASSERT_EQ(Call("RECORD_POSITIONER_POINT", {{"tcp_base_mm", pt}, {"e1_rad", 0.0}, {"e2_rad", 0.0}})["type"], "POSITIONER_POINT_RECORDED");
        ASSERT_EQ(Call("FINISH_POSITIONER_CALIB")["type"], "POSITIONER_CALIB_FINISHED");

        ASSERT_EQ(Call("START_POSITIONER_CALIB", {{"phase", "WORKPIECE_FRAME"}})["type"], "POSITIONER_CALIB_STARTED");
        for (const auto& pt : std::vector<std::array<double, 3>>{{-970.0, -10.0, 1220.0}, {-850.0, -10.0, 1220.0}, {-970.0, 110.0, 1220.0}})
            ASSERT_EQ(Call("RECORD_POSITIONER_POINT", {{"tcp_base_mm", pt}, {"e1_rad", 0.0}, {"e2_rad", 0.0}})["type"], "POSITIONER_POINT_RECORDED");
        ASSERT_EQ(Call("FINISH_POSITIONER_CALIB")["type"], "POSITIONER_CALIB_FINISHED");

        ASSERT_EQ(Call("START_POSITIONER_CALIB", {{"phase", "VERIFICATION"}, {"verify_tolerance_mm", 0.5}, {"verify_points", 3}})["type"], "POSITIONER_CALIB_STARTED");
        robotcore::kinematics::PositionerConfigPod pcfg{};
        ASSERT_TRUE(planning::BuildPositionerConfigFromPackage(pkg8, pcfg));
        for (double ang : {0.0, 0.22, -0.30}) {
            robotcore::kinematics::PositionerFkResultPod fka{};
            ASSERT_EQ(robotcore::kinematics::ComputePositionerFk(pcfg, ang, -0.4 * ang, fka), robotcore::kinematics::PositionerStatus::OK);
            const auto& m = fka.world_to_faceplate;
            const std::array<double, 3> r{30.0, -15.0, 10.0};
            const std::array<double, 3> pb{m[0] * r[0] + m[1] * r[1] + m[2] * r[2] + m[3],
                                           m[4] * r[0] + m[5] * r[1] + m[6] * r[2] + m[7],
                                           m[8] * r[0] + m[9] * r[1] + m[10] * r[2] + m[11]};
            ASSERT_EQ(Call("RECORD_POSITIONER_POINT", {{"tcp_base_mm", pb}, {"e1_rad", ang}, {"e2_rad", -0.4 * ang}})["type"], "POSITIONER_POINT_RECORDED");
        }
        const auto fin = Call("FINISH_POSITIONER_CALIB");
        ASSERT_EQ(fin["type"], "POSITIONER_CALIB_FINISHED");
        ASSERT_TRUE(fin["payload"].value("verified", false));
    }

    void ArmAutExtInExt() {
        ASSERT_EQ(Call("CONFIGURE_AUT_EXT_CELL", {{"user_saf_closed", true}, {"aut_ext_enabled", false},
                                                  {"move_enable_input_index", 1}, {"check_move_enable", true},
                                                  {"pgno_type", "BINARY"}, {"pgno_length", 8}, {"pgno_parity", "NONE"},
                                                  {"allowlist", nlohmann::json::array({{{"pgno", 1}, {"job_id", "rtcp_u2b"}}})}})["type"],
                  "AUT_EXT_CELL_CONFIGURED");
        ASSERT_EQ(Call("STEP_AUT_EXT_PLC_IO", {{"user_saf_closed", true}, {"move_enable", true}, {"drives_off_n", true},
                                               {"drives_on", false}, {"conf_mess", false}, {"pgno_valid", false},
                                               {"ext_start", false}, {"pgno_bits", 0}})["type"],
                  "AUT_EXT_PLC_STEPPED");
        const auto ar = Call("STEP_AUT_EXT_PLC_IO", {{"user_saf_closed", true}, {"move_enable", true}, {"drives_off_n", true},
                                                     {"drives_on", true}, {"conf_mess", true}, {"pgno_valid", false},
                                                     {"ext_start", false}, {"pgno_bits", 0}});
        ASSERT_EQ(ar["type"], "AUT_EXT_PLC_STEPPED");
        ASSERT_TRUE(ar["payload"].value("peri_rdy", false));
        ASSERT_TRUE(ar["payload"].value("aut_ext_motion_permitted", false));
    }

    void StepAll1ms() {
        if (ctx.IsBurstSteppingActive()) {
            (void)ctx.StepOrchestratorCycle();
        } else if (jobs.State() == jobs::JobState::RUNNING || jobs.State() == jobs::JobState::PAUSING ||
                   jobs.State() == jobs::JobState::STOPPING) {
            if (!weld.IsHoldingMotionForSeamEnd()) (void)jobs.StepJob();
        } else {
            (void)runner.StepCycle();
        }
        if (ctx.Positioner() != nullptr) (void)ctx.Positioner()->StepRtcpJobCycle();
        (void)weld.StepWeldCycle();
    }
};
}  // namespace

// === GROUP 1: UNIT TESTS (ALL 7 SECONDARY IPC FILES) ===
TEST(B24Debt01U2bSecondaryIpcR3, UnitNabotSetDigitalOutputStrictlyManualT1Only) {
    U2bHarness h("nabot_do");
    h.SelectAndHome("seam_6axis_valid");

    const auto r_t1 = h.Call("SET_DIGITAL_OUTPUT_SAFE", {{"pin", 4}, {"value", true}});
    ASSERT_EQ(r_t1["type"], "DIGITAL_OUTPUT_UPDATED");
    EXPECT_NE(r_t1["payload"].value("digital_out_mask64", 0ULL) & (1ULL << 3), 0ULL);

    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "MANUAL_T2"}})["type"], "OPERATION_MODE_CHANGED");
    ASSERT_EQ(h.Call("JOG_KEEPALIVE", {{"deadman_held", true}})["type"], "JOG_KEEPALIVE_ACK");
    const auto r_t2 = h.Call("SET_DIGITAL_OUTPUT_SAFE", {{"pin", 5}, {"value", true}});
    EXPECT_EQ(r_t2["type"], "ERROR");
    EXPECT_EQ(r_t2["payload"].value("error_code", ""), "MODE_FORBIDDEN");
    EXPECT_EQ(r_t2["payload"].value("detail", ""), "manual_t1_required_for_set_out");
    EXPECT_EQ(h.Call("GET_DIGITAL_IO_BANK")["payload"].value("digital_out_mask64", 0ULL) & (1ULL << 4), 0ULL);

    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "AUTO"}})["type"], "OPERATION_MODE_CHANGED");
    EXPECT_EQ(h.Call("SET_DIGITAL_OUTPUT_SAFE", {{"pin", 5}, {"value", true}})["payload"].value("error_code", ""), "MODE_FORBIDDEN");

    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "AUT_EXT"}})["type"], "OPERATION_MODE_CHANGED");
    h.ArmAutExtInExt();
    EXPECT_EQ(h.Call("SET_DIGITAL_OUTPUT_SAFE", {{"pin", 5}, {"value", true}})["payload"].value("error_code", ""), "MODE_FORBIDDEN");
}

TEST(B24Debt01U2bSecondaryIpcR3, UnitPositionerRtcpMultiSeamDpAndInterlockLifecycleAcrossFourModes) {
    U2bHarness h("rtcp_4mode");
    h.SelectAndHome("ma2010_d500_8axis");
    h.Calibrate8AxisPositioner();
    h.ConfigureRecipe(35.0);

    const nlohmann::json rtcp_req{{"job_id", "rtcp_u2b"}, {"seam_points_wp_mm", {{-12.0, 0.0, 25.0}, {12.0, 0.0, 25.0}}},
                                  {"seam_normal_wp", {0.0, 0.0, 1.0}}};
    const nlohmann::json ms_req{
        {"job_id", "ms_u2b"}, {"min_bridge_steps", 40}, {"bridge_clearance_mm", 50.0},
        {"seams", nlohmann::json::array({
            {{"seam_id", "s1"}, {"points_wp_mm", {{-10.0, -6.0, 25.0}, {10.0, -6.0, 25.0}}}, {"surface_normal_wp", {0.0, 0.0, 1.0}}},
            {{"seam_id", "s2"}, {"points_wp_mm", {{-10.0, 6.0, 25.0}, {10.0, 6.0, 25.0}}}, {"surface_normal_wp", {0.0, 0.0, 1.0}}}
        })}};

    // Baseline T1 plan (capped speed) vs T2 plan (programmed speed > T1)
    const auto p_t1 = h.Call("PLAN_RTCP_WELD_JOB", rtcp_req);
    ASSERT_EQ(p_t1["type"], "RTCP_WELD_JOB_PLANNED");
    const uint64_t t1_steps = p_t1["payload"].value("total_steps", 0ULL);
    const double t1_spd = p_t1["payload"].value("max_tcp_speed_mm_s", 0.0);

    // 1) MANUAL_T2: forbids T1-only positioner/zone/calib commands; ALLOWS PLAN_RTCP, OPTIMIZE_RTCP_WELD_JOB, PLAN_MULTISEAM
    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "MANUAL_T2"}})["type"], "OPERATION_MODE_CHANGED");
    EXPECT_EQ(h.Call("SET_POSITIONER_ANGLE", {{"e1_rad", 0.05}, {"e2_rad", 0.0}})["payload"].value("error_code", ""), "MODE_FORBIDDEN");
    EXPECT_EQ(h.Call("START_POSITIONER_CALIB", {{"phase", "POSITIONER_BASE"}})["payload"].value("error_code", ""), "MODE_FORBIDDEN");
    EXPECT_EQ(h.Call("CONFIGURE_WORKSPACE_ZONES", {{"cartesian_zones", nlohmann::json::array()}})["payload"].value("error_code", ""), "MODE_FORBIDDEN");
    EXPECT_EQ(h.Call("CALIBRATE_EXTERNAL_ROOT_4PIN", {{"q_ref_rad", {0, 0, 0, 0, 0, 0}}})["payload"].value("error_code", ""), "MODE_FORBIDDEN");
    EXPECT_EQ(h.Call("JOG_RTCP_COORDINATED", {{"dx_mm", 1.0}, {"dy_mm", 0.0}, {"dz_mm", 0.0}})["payload"].value("error_code", ""), "MODE_FORBIDDEN");

    const auto dp_t2 = h.Call("OPTIMIZE_RTCP_WELD_JOB", rtcp_req);
    ASSERT_EQ(dp_t2["type"], "DP_RTCP_WELD_JOB_OPTIMIZED") << dp_t2.dump();
    const auto ms_t2 = h.Call("PLAN_MULTISEAM_WELD_JOB", ms_req);
    ASSERT_EQ(ms_t2["type"], "MULTISEAM_WELD_JOB_PLANNED") << ms_t2.dump();

    const auto p_t2 = h.Call("PLAN_RTCP_WELD_JOB", rtcp_req);
    ASSERT_EQ(p_t2["type"], "RTCP_WELD_JOB_PLANNED");
    EXPECT_LT(p_t2["payload"].value("total_steps", 0ULL), t1_steps);
    EXPECT_GT(p_t2["payload"].value("max_tcp_speed_mm_s", 0.0), t1_spd);

    // Live RTCP forbidden in T2 even with deadman; dry-run blocked without deadman
    ASSERT_EQ(h.Call("JOG_KEEPALIVE", {{"deadman_held", true}})["type"], "JOG_KEEPALIVE_ACK");
    EXPECT_EQ(h.Call("START_JOB", {{"allow_t1_dry_run", false}})["payload"].value("error_code", ""), "MODE_FORBIDDEN");
    ASSERT_EQ(h.Call("JOG_KEEPALIVE", {{"deadman_held", false}})["type"], "JOG_KEEPALIVE_ACK");
    EXPECT_EQ(h.Call("START_JOB", {{"allow_t1_dry_run", true}})["payload"].value("error_code", ""), "MODE_FORBIDDEN");

    // Dry-run RTCP in T2 runs ALL THE WAY across seam_start_step..seam_end_step to COMPLETED with 0 live arc & 0 gas
    h.wp.ResetLatches();
    ASSERT_EQ(h.Call("JOG_KEEPALIVE", {{"deadman_held", true}})["type"], "JOG_KEEPALIVE_ACK");
    ASSERT_EQ(h.Call("START_JOB", {{"allow_t1_dry_run", true}})["type"], "JOB_STARTED");
    bool saw_dry_run_seam = false;
    for (int t = 0; t < 4000; ++t) {
        if ((t % 8) == 0) ASSERT_EQ(h.Call("JOG_KEEPALIVE", {{"deadman_held", true}})["type"], "JOG_KEEPALIVE_ACK");
        h.StepAll1ms();
        if (h.weld.ProcessController().IsDryRunActive() && h.weld.ProcessController().State() == welding::WeldState::ARC_ACTIVE)
            saw_dry_run_seam = true;
        if (h.Call("GET_STATUS")["payload"].value("job_state", "") == "COMPLETED") break;
    }
    EXPECT_TRUE(saw_dry_run_seam);
    EXPECT_EQ(h.Call("GET_STATUS")["payload"].value("job_state", ""), "COMPLETED");
    EXPECT_FALSE(h.wp.ever_arc_enabled);
    EXPECT_FALSE(h.wp.ever_gas_enabled);

    // Round-2 MAJOR-2(a): PAUSE_JOB in T2 followed by deadman release -> StepRtcpJobCycle MUST exit PAUSED to STOPPED,
    // restore SpeedOverride > 0.05, and allow SET_OPERATION_MODE without sticky BUSY!
    ASSERT_EQ(h.Call("PLAN_RTCP_WELD_JOB", rtcp_req)["type"], "RTCP_WELD_JOB_PLANNED");
    ASSERT_EQ(h.Call("JOG_KEEPALIVE", {{"deadman_held", true}})["type"], "JOG_KEEPALIVE_ACK");
    ASSERT_EQ(h.Call("START_JOB", {{"allow_t1_dry_run", true}})["type"], "JOB_STARTED");
    for (int t = 0; t < 15; ++t) {
        if ((t % 8) == 0) ASSERT_EQ(h.Call("JOG_KEEPALIVE", {{"deadman_held", true}})["type"], "JOG_KEEPALIVE_ACK");
        h.StepAll1ms();
    }
    ASSERT_EQ(h.Call("PAUSE_JOB")["type"], "JOB_PAUSED");
    EXPECT_DOUBLE_EQ(h.runner.SpeedOverride(), 0.0);
    h.runner.SetDeadmanHeld(false);
    EXPECT_EQ(h.Call("RESUME_JOB")["payload"].value("error_code", ""), "MODE_FORBIDDEN");
    ASSERT_EQ(h.Call("JOG_KEEPALIVE", {{"deadman_held", false}})["type"], "JOG_KEEPALIVE_ACK");
    EXPECT_EQ(h.Call("RESUME_JOB")["payload"].value("error_code", ""), "NOT_READY");
    for (int t = 0; t < 400 && (h.runner.State() != jobs::RunnerState::IDLE || h.Call("GET_STATUS")["payload"].value("job_state", "") == "PAUSED"); ++t)
        h.StepAll1ms();
    EXPECT_EQ(h.runner.State(), jobs::RunnerState::IDLE);
    EXPECT_EQ(h.Call("GET_STATUS")["payload"].value("job_state", ""), "STOPPED");
    EXPECT_GT(h.runner.SpeedOverride(), 0.05);
    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "AUTO"}})["type"], "OPERATION_MODE_CHANGED");

    // Round-2 MAJOR-2(b): Tick-0 deadman drop at |qd|==0 settles runner directly to IDLE in 1 tick -> MUST be STOPPED, NEVER COMPLETED!
    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "MANUAL_T2"}})["type"], "OPERATION_MODE_CHANGED");
    ASSERT_EQ(h.Call("PLAN_RTCP_WELD_JOB", rtcp_req)["type"], "RTCP_WELD_JOB_PLANNED");
    ASSERT_EQ(h.Call("JOG_KEEPALIVE", {{"deadman_held", true}})["type"], "JOG_KEEPALIVE_ACK");
    ASSERT_EQ(h.Call("START_JOB", {{"allow_t1_dry_run", true}})["type"], "JOB_STARTED");
    h.runner.SetDeadmanHeld(false);
    for (int t = 0; t < 5; ++t) h.StepAll1ms();
    EXPECT_EQ(h.runner.State(), jobs::RunnerState::IDLE);
    EXPECT_EQ(h.Call("GET_STATUS")["payload"].value("job_state", ""), "STOPPED");
    EXPECT_FALSE(h.wp.ever_arc_enabled);

    // 2) EXT: allows PLAN_MULTISEAM & PLAN_RTCP; START_JOB blocked before PLC handshake; live RTCP runs after handshake & cuts on move_enable=false
    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "EXT"}})["type"], "OPERATION_MODE_CHANGED");
    ASSERT_EQ(h.Call("PLAN_MULTISEAM_WELD_JOB", ms_req)["type"], "MULTISEAM_WELD_JOB_PLANNED");
    ASSERT_EQ(h.Call("PLAN_RTCP_WELD_JOB", rtcp_req)["type"], "RTCP_WELD_JOB_PLANNED");
    EXPECT_EQ(h.Call("START_JOB", {{"allow_t1_dry_run", false}})["payload"].value("error_code", ""), "MODE_FORBIDDEN");

    h.ArmAutExtInExt();
    h.wp.ResetLatches();
    ASSERT_EQ(h.Call("START_JOB", {{"allow_t1_dry_run", false}})["type"], "JOB_STARTED");
    for (int t = 0; t < 1500 && !h.wp.ever_arc_enabled && h.runner.State() == jobs::RunnerState::TRAJECTORY_ACTIVE; ++t) h.StepAll1ms();
    EXPECT_TRUE(h.wp.ever_arc_enabled);
    ASSERT_EQ(h.Call("STEP_AUT_EXT_PLC_IO", {{"user_saf_closed", true}, {"move_enable", false}, {"drives_off_n", true},
                                             {"drives_on", false}, {"conf_mess", false}, {"pgno_valid", false},
                                             {"ext_start", false}, {"pgno_bits", 0}})["type"],
              "AUT_EXT_PLC_STEPPED");
    EXPECT_FALSE(h.wp.last_cmd.arc_enable_cmd);
    ASSERT_EQ(h.runner.RunUntilSettled(1000ULL), jobs::MotionStatus::OK);
}

TEST(B24Debt01U2bSecondaryIpcR3, UnitScanWorkcellCalibAndSeamTrackingAcrossFourModes) {
    U2bHarness h("scan_seam_calib");
    h.SelectAndHome("seam_6axis_valid");

    for (const char* m : {"MANUAL_T2", "EXT"}) {
        ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", m}})["type"], "OPERATION_MODE_CHANGED");
        EXPECT_EQ(h.Call("START_TCP_CALIBRATION", {{"tcp_id", "t_bad"}})["payload"].value("error_code", ""), "MODE_FORBIDDEN");
        EXPECT_EQ(h.Call("CALIBRATE_TCP_ORIENTATION_ABC", {{"q_ref_rad", {0, 0, 0, 0, 0, 0}}})["payload"].value("error_code", ""), "MODE_FORBIDDEN");
        EXPECT_EQ(h.Call("CALIBRATE_BASE_INDIRECT_4PT", {{"frame_id", "f1"}})["payload"].value("error_code", ""), "MODE_FORBIDDEN");
        EXPECT_EQ(h.Call("CALIBRATE_HAND_EYE", {{"frame_id", "f1"}})["payload"].value("error_code", ""), "MODE_FORBIDDEN");

        EXPECT_EQ(h.Call("SCAN_START", {{"workpiece_frame_id", "wp1"}})["payload"].value("error_code", ""), "NOT_READY");
        EXPECT_EQ(h.Call("LOCATE_WORKPIECE_6D", {{"workpiece_frame_id", "wp1"}})["payload"].value("error_code", ""), "NOT_READY");
        EXPECT_EQ(h.Call("EXTRACT_CAD_WELD_SEAMS", {{"workpiece_frame_id", "wp1"}})["payload"].value("error_code", ""), "NOT_READY");
    }

    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "MANUAL_T1"}})["type"], "OPERATION_MODE_CHANGED");
    EXPECT_EQ(h.Call("CONFIGURE_SEAM_TRACKING", {{"enabled", true}})["payload"].value("error_code", ""), "MODE_FORBIDDEN");
    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "MANUAL_T2"}})["type"], "OPERATION_MODE_CHANGED");
    EXPECT_EQ(h.Call("CONFIGURE_SEAM_TRACKING", {{"enabled", true}})["payload"].value("error_code", ""), "MODE_FORBIDDEN");

    // EXT: allow CONFIGURE_SEAM_TRACKING, block polling before handshake, allow polling during active EXT motion,
    // and immediately stop polling on mid-motion move_enable=false drop via StepTrackingCycle!
    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "EXT"}})["type"], "OPERATION_MODE_CHANGED");
    const auto st_ext = h.Call("CONFIGURE_SEAM_TRACKING", {{"enabled", true}, {"require_arc_on", false}});
    ASSERT_EQ(st_ext["type"], "SEAM_TRACKING_CONFIG_ACK");
    EXPECT_TRUE(st_ext["payload"].value("enabled", false));

    ASSERT_NE(h.ctx.Seam(), nullptr);
    h.ctx.Seam()->SetPerceptionEndpoint("tcp://127.0.0.1:1");
    EXPECT_FALSE(h.ctx.Seam()->WillPollPerceptionNextCycle());

    h.ArmAutExtInExt();
    const auto q0 = h.runner.CurrentAllJointPositions();
    auto q1 = q0; q1[0] += 0.15;
    ASSERT_EQ(h.Call("EXECUTE_TYPED_SKILL", {{"skill_id", "seam_ext_run"}, {"skill_kind", "MACHINE_TEND_PICK_PLACE"},
                                             {"auto_start", true}, {"speed_scale", 0.4}, {"q_knots_rad", {q0, q1}}})["type"],
              "TYPED_SKILL_EXECUTED");
    ASSERT_EQ(h.runner.State(), jobs::RunnerState::TRAJECTORY_ACTIVE);
    EXPECT_TRUE(h.ctx.Seam()->WillPollPerceptionNextCycle());

    // Drop move_enable mid-motion in EXT -> StepTrackingCycle MUST NOT poll perception & WillPoll MUST drop false
    ASSERT_EQ(h.Call("STEP_AUT_EXT_PLC_IO", {{"user_saf_closed", true}, {"move_enable", false}, {"drives_off_n", true},
                                             {"drives_on", false}, {"conf_mess", false}, {"pgno_valid", false},
                                             {"ext_start", false}, {"pgno_bits", 0}})["type"],
              "AUT_EXT_PLC_STEPPED");
    bool polled = true;
    EXPECT_EQ(h.ctx.Seam()->StepTrackingCycle({}, polled), dataplane::LogStatus::OK);
    EXPECT_FALSE(polled);
    EXPECT_FALSE(h.ctx.Seam()->WillPollPerceptionNextCycle());
    ASSERT_EQ(h.runner.RunUntilSettled(1000ULL), jobs::MotionStatus::OK);

    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "MANUAL_T2"}})["type"], "OPERATION_MODE_CHANGED");
    EXPECT_FALSE(h.Call("GET_SEAM_TRACKING_STATE")["payload"].value("enabled", true));
    h.ctx.Seam()->SetPerceptionEndpoint("");
}

TEST(B24Debt01U2bSecondaryIpcR3, UnitWave8TypedSkillsReworkTelemetryAndCommissioningModeGuards) {
    MockBeadPerceptionStub bead_stub;
    U2bHarness h("wave8_u2b", 30000000ULL, bead_stub.endpoint);
    h.SelectAndHome("seam_6axis_valid");
    h.ConfigureRecipe(35.0);

    const auto q0 = h.runner.CurrentAllJointPositions();
    auto q1 = q0; q1[0] += 0.12;
    const nlohmann::json tend_req{{"skill_id", "tend_u2b"}, {"skill_kind", "MACHINE_TEND_PICK_PLACE"},
                                  {"auto_start", true}, {"digital_out_mask64", 16ULL},
                                  {"speed_scale", 0.50}, {"q_knots_rad", {q0, q1}}};

    // Calibrate wp_bead in T1 for APPROVED_CAP_REWORK_PASS verification
    const auto hp = h.Call("GET_JOINT_POSITIONS")["payload"]["tcp_xyz_mm"].get<std::vector<double>>();
    const std::vector<std::array<double, 3>> cad4{{0, 0, 0}, {60, 0, 0}, {0, 60, 0}, {20, 20, 25}};
    const std::vector<std::array<double, 3>> tcp4{
        {hp[0] - 20.0, hp[1], hp[2] - 35.0}, {hp[0] + 40.0, hp[1], hp[2] - 35.0},
        {hp[0] - 20.0, hp[1] + 60.0, hp[2] - 35.0}, {hp[0], hp[1] + 20.0, hp[2] - 10.0}};
    ASSERT_EQ(h.Call("CALIBRATE_BASE_INDIRECT_4PT", {{"frame_id", "wp_bead"}, {"cad_points_wp_mm", cad4}, {"tcp_points_base_mm", tcp4}})["type"],
              "BASE_INDIRECT_CALIBRATED");

    // 1) MANUAL_T2 commissioning guards + non-pollution of Submit out mask
    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "MANUAL_T2"}})["type"], "OPERATION_MODE_CHANGED");
    EXPECT_EQ(h.Call("CONTROL_SUBMIT_STATE", {{"action", "deselect"}})["payload"].value("error_code", ""), "MODE_FORBIDDEN");
    EXPECT_EQ(h.Call("CONFIGURE_SUBMIT_TASK", {{"rules", nlohmann::json::array()}})["payload"].value("error_code", ""), "MODE_FORBIDDEN");
    EXPECT_EQ(h.Call("STEP_CIA402_DRIVE_STATE", {{"controlword_0x6040", 0}, {"arm_supervision", false}})["payload"].value("error_code", ""), "MODE_FORBIDDEN");

    const auto sk_no_dm = h.Call("EXECUTE_TYPED_SKILL", tend_req);
    EXPECT_EQ(sk_no_dm["type"], "ERROR");
    EXPECT_EQ(sk_no_dm["payload"].value("error_code", ""), "MODE_FORBIDDEN");
    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "MANUAL_T1"}})["type"], "OPERATION_MODE_CHANGED");
    ASSERT_EQ(h.Call("CONFIGURE_SUBMIT_TASK",
                     {{"rules", nlohmann::json::array({{{"rule_id", "r1"}, {"raw_statement", "$OUT[5]=$IN[1]"},
                                                        {"op", "COPY_IN"}, {"in_a", 1}, {"target_out_pin", 5}}})}})["type"],
              "SUBMIT_TASK_CONFIGURED");
    ASSERT_EQ(h.Call("CONFIGURE_SUBMIT_TASK", {{"rules", nlohmann::json::array()}})["type"], "SUBMIT_TASK_CONFIGURED");

    // 2) APPROVED_CAP_REWORK_PASS in MANUAL_T2 (closes Round-1 MAJOR-1 & MINOR-4):
    // inspect + accept in T1, switch to T2, check auto_start without deadman rejects MODE_FORBIDDEN without wiping proposal,
    // then run WITH deadman and verify BOTH IPC telemetry (arc_enabled==false, skill_arc_enabled==false) AND physical 0 arc/gas!
    const auto insp = h.Call("INSPECT_POSTWELD_BEAD", {{"workpiece_frame_id", "wp_bead"}, {"seam_id", "sm_u2b"},
                                                       {"bead_preset", "underfill_rework"}, {"station_count", 5}, {"seam_length_mm", 32.0}});
    ASSERT_EQ(insp["type"], "POSTWELD_BEAD_INSPECTED") << insp.dump();
    ASSERT_EQ(h.Call("REVIEW_BEAD_INSPECTION", {{"proposal_id", insp["payload"].value("proposal_id", "")}, {"decision", "accept"}})["type"],
              "BEAD_INSPECTION_REVIEWED");

    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "MANUAL_T2"}})["type"], "OPERATION_MODE_CHANGED");
    const auto rw_no_dm = h.Call("EXECUTE_TYPED_SKILL", {{"skill_id", "rw_nodm"}, {"skill_kind", "APPROVED_CAP_REWORK_PASS"}, {"auto_start", true}});
    EXPECT_EQ(rw_no_dm["payload"].value("error_code", ""), "MODE_FORBIDDEN");
    EXPECT_TRUE(h.Call("GET_WAVE8_CELL_OPS_STATE")["payload"].value("bead_rework_permitted", false));

    h.wp.ResetLatches();
    ASSERT_EQ(h.Call("JOG_KEEPALIVE", {{"deadman_held", true}})["type"], "JOG_KEEPALIVE_ACK");
    const auto rw_t2 = h.Call("EXECUTE_TYPED_SKILL", {{"skill_id", "rw_t2"}, {"skill_kind", "APPROVED_CAP_REWORK_PASS"}, {"auto_start", true}});
    ASSERT_EQ(rw_t2["type"], "TYPED_SKILL_EXECUTED") << rw_t2.dump();
    EXPECT_FALSE(rw_t2["payload"].value("arc_enabled", true));
    EXPECT_FALSE(h.Call("GET_WAVE8_CELL_OPS_STATE")["payload"].value("skill_arc_enabled", true));
    const int rw_limit = std::max(8000, static_cast<int>(rw_t2["payload"].value("total_steps", 0ULL)) + 500);
    for (int t = 0; t < rw_limit && h.runner.State() != jobs::RunnerState::IDLE; ++t) {
        if ((t % 8) == 0) ASSERT_EQ(h.Call("JOG_KEEPALIVE", {{"deadman_held", true}})["type"], "JOG_KEEPALIVE_ACK");
        h.StepAll1ms();
    }
    EXPECT_EQ(h.runner.State(), jobs::RunnerState::IDLE) << "rw_steps=" << rw_t2["payload"].value("total_steps", 0ULL);
    EXPECT_FALSE(h.wp.ever_arc_enabled);
    EXPECT_FALSE(h.wp.ever_gas_enabled);

    // 3) POSTWELD_LASER_INSPECT_SWEEP + MACHINE_TEND_PICK_PLACE in T2 (with deadman) & EXT (fail-closed then armed)
    const auto hp2 = h.Call("GET_JOINT_POSITIONS")["payload"]["tcp_xyz_mm"].get<std::vector<double>>();
    const std::vector<std::array<double, 3>> lk{
        {hp2[0] - 15.0, hp2[1] - 20.0, hp2[2] - 50.0}, {hp2[0] - 15.0, hp2[1] - 6.0, hp2[2] - 50.0},
        {hp2[0] - 15.0, hp2[1] + 6.0, hp2[2] - 50.0}, {hp2[0] - 15.0, hp2[1] + 20.0, hp2[2] - 50.0}};
    const nlohmann::json laser_req{{"skill_id", "laser_u2b"}, {"skill_kind", "POSTWELD_LASER_INSPECT_SWEEP"},
                                   {"inspect_knots_mm", lk}, {"inspect_normal", {0.0, 0.0, 1.0}}, {"inspect_standoff_mm", 35.0}};
    ASSERT_EQ(h.Call("JOG_KEEPALIVE", {{"deadman_held", true}})["type"], "JOG_KEEPALIVE_ACK");
    const auto ls_t2 = h.Call("EXECUTE_TYPED_SKILL", laser_req);
    ASSERT_EQ(ls_t2["type"], "TYPED_SKILL_EXECUTED") << ls_t2.dump();
    EXPECT_FALSE(ls_t2["payload"].value("arc_enabled", true));
    ASSERT_EQ(h.Call("JOG_KEEPALIVE", {{"deadman_held", false}})["type"], "JOG_KEEPALIVE_ACK");
    ASSERT_EQ(h.runner.RunUntilSettled(500ULL), jobs::MotionStatus::OK);

    // Return to q0 for MACHINE_TEND_PICK_PLACE check in T2 & EXT
    const auto q_now = h.runner.CurrentAllJointPositions();
    auto q_next = q_now; q_next[0] += 0.10;
    const nlohmann::json tend2{{"skill_id", "tend_u2b_2"}, {"skill_kind", "MACHINE_TEND_PICK_PLACE"},
                               {"auto_start", true}, {"digital_out_mask64", 16ULL}, {"speed_scale", 0.50}, {"q_knots_rad", {q_now, q_next}}};
    ASSERT_EQ(h.Call("JOG_KEEPALIVE", {{"deadman_held", true}})["type"], "JOG_KEEPALIVE_ACK");
    ASSERT_EQ(h.Call("EXECUTE_TYPED_SKILL", tend2)["type"], "TYPED_SKILL_EXECUTED");
    EXPECT_EQ(h.runner.State(), jobs::RunnerState::TRAJECTORY_ACTIVE);
    ASSERT_EQ(h.Call("JOG_KEEPALIVE", {{"deadman_held", false}})["type"], "JOG_KEEPALIVE_ACK");
    ASSERT_EQ(h.runner.RunUntilSettled(500ULL), jobs::MotionStatus::OK);

    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "EXT"}})["type"], "OPERATION_MODE_CHANGED");
    const auto q_ext = h.runner.CurrentAllJointPositions();
    auto q_ext2 = q_ext; q_ext2[0] -= 0.08;
    const nlohmann::json tend_ext{{"skill_id", "tend_ext"}, {"skill_kind", "MACHINE_TEND_PICK_PLACE"},
                                  {"auto_start", true}, {"digital_out_mask64", 16ULL}, {"speed_scale", 0.50}, {"q_knots_rad", {q_ext, q_ext2}}};
    EXPECT_EQ(h.Call("EXECUTE_TYPED_SKILL", tend_ext)["payload"].value("error_code", ""), "PREFLIGHT_FAILED");
    h.ArmAutExtInExt();
    ASSERT_EQ(h.Call("EXECUTE_TYPED_SKILL", tend_ext)["type"], "TYPED_SKILL_EXECUTED");
    ASSERT_EQ(h.runner.RunUntilSettled(1000ULL), jobs::MotionStatus::OK);
}

// === GROUP 2: PROPERTY (EXHAUSTIVE 4 MODES x USER_SAF x PERM x DRY_RUN MATRIX — ZERO SILENT SKIPS) ===
TEST(B24Debt01U2bSecondaryIpcR3, PropertyExhaustiveFourModesOverSecondaryCoordinators) {
    U2bHarness h("prop_u2b");
    h.SelectAndHome("ma2010_d500_8axis");
    h.Calibrate8AxisPositioner();
    h.ConfigureRecipe(35.0);
    const nlohmann::json rtcp_req{{"job_id", "rtcp_prop"}, {"seam_points_wp_mm", {{-10.0, 0.0, 25.0}, {10.0, 0.0, 25.0}}},
                                  {"seam_normal_wp", {0.0, 0.0, 1.0}}};
    ASSERT_EQ(h.Call("CONFIGURE_AUT_EXT_CELL", {{"user_saf_closed", true}, {"aut_ext_enabled", false},
                                                {"move_enable_input_index", 1}, {"check_move_enable", true},
                                                {"pgno_type", "BINARY"}, {"pgno_length", 8}, {"pgno_parity", "NONE"},
                                                {"allowlist", nlohmann::json::array({{{"pgno", 1}, {"job_id", "rtcp_prop"}}})}})["type"],
              "AUT_EXT_CELL_CONFIGURED");

    const char* modes[4] = {"MANUAL_T1", "AUTO", "MANUAL_T2", "EXT"};
    int do_ok = 0, do_rej = 0, rtcp_ok = 0, rtcp_rej = 0, skill_ok = 0, skill_rej = 0, seam_ok = 0, seam_rej = 0;

    for (int mi = 0; mi < 4; ++mi) {
        const auto mode = static_cast<jobs::OperationMode>(mi);
        for (int usaf = 0; usaf <= 1; ++usaf) {
            for (int perm = 0; perm <= 1; ++perm) {
                ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", modes[mi]}})["type"], "OPERATION_MODE_CHANGED");
                ASSERT_EQ(h.Call("STEP_AUT_EXT_PLC_IO", {{"user_saf_closed", usaf != 0}, {"move_enable", true}, {"drives_off_n", true},
                                                         {"drives_on", false}, {"conf_mess", false}, {"pgno_valid", false},
                                                         {"ext_start", false}, {"pgno_bits", 0}})["type"],
                          "AUT_EXT_PLC_STEPPED");
                if (mode == jobs::OperationMode::MANUAL_T2 && perm != 0)
                    (void)h.Call("JOG_KEEPALIVE", {{"deadman_held", true}});
                if (mode == jobs::OperationMode::EXT && perm != 0 && usaf != 0)
                    (void)h.Call("STEP_AUT_EXT_PLC_IO", {{"user_saf_closed", true}, {"move_enable", true}, {"drives_off_n", true},
                                                         {"drives_on", true}, {"conf_mess", true}, {"pgno_valid", false},
                                                         {"ext_start", false}, {"pgno_bits", 0}});

                // 1) SET_DIGITAL_OUTPUT_SAFE: ONLY T1 permitted
                const auto dr = h.Call("SET_DIGITAL_OUTPUT_SAFE", {{"pin", 6}, {"value", (perm != 0)}});
                if (mode == jobs::OperationMode::MANUAL_T1) { EXPECT_EQ(dr["type"], "DIGITAL_OUTPUT_UPDATED"); ++do_ok; }
                else { EXPECT_EQ(dr["payload"].value("error_code", ""), "MODE_FORBIDDEN"); ++do_rej; }

                // 2) RTCP START_JOB for dry_run in {false, true} (strict assert — zero silent skips)
                for (int dry = 0; dry <= 1; ++dry) {
                    const auto pr = h.Call("PLAN_RTCP_WELD_JOB", rtcp_req);
                    ASSERT_EQ(pr["type"], "RTCP_WELD_JOB_PLANNED") << "mode=" << modes[mi] << " usaf=" << usaf << " perm=" << perm << " dry=" << dry << " rep=" << pr.dump();
                    h.wp.ResetLatches();
                    const auto sr = h.Call("START_JOB", {{"allow_t1_dry_run", dry != 0}});
                    const bool exp_ok = jobs::AllowsJobStart(mode, dry != 0, h.runner.Interlocks()) &&
                                        h.runner.IsModeMotionPermitted() && (dry != 0 || jobs::AllowsLiveWeldArc(mode));
                    if (exp_ok) {
                        EXPECT_EQ(sr["type"], "JOB_STARTED") << "mode=" << modes[mi] << " usaf=" << usaf << " perm=" << perm << " dry=" << dry;
                        ++rtcp_ok;
                        for (int t = 0; t < 5; ++t) h.StepAll1ms();
                        if (jobs::IsManualMode(mode)) EXPECT_FALSE(h.wp.ever_arc_enabled);
                        (void)h.Call("STOP_JOB");
                        ASSERT_EQ(h.runner.RunUntilSettled(500ULL), jobs::MotionStatus::OK);
                        for (int t = 0; t < 5; ++t) h.StepAll1ms();
                    } else {
                        EXPECT_EQ(sr["type"], "ERROR") << "mode=" << modes[mi] << " usaf=" << usaf << " perm=" << perm << " dry=" << dry;
                        ++rtcp_rej;
                    }
                }

                // 3) Wave8 EXECUTE_TYPED_SKILL (MACHINE_TEND_PICK_PLACE, auto_start=true) across all 16 cells
                const auto q_cur = h.runner.CurrentAllJointPositions();
                auto q_tgt = q_cur; q_tgt[0] += (perm ? 0.04 : -0.04);
                const auto skr = h.Call("EXECUTE_TYPED_SKILL", {{"skill_id", "prop_tend"}, {"skill_kind", "MACHINE_TEND_PICK_PLACE"},
                                                                {"auto_start", true}, {"speed_scale", 0.45}, {"q_knots_rad", {q_cur, q_tgt}}});
                const bool exp_sk = h.runner.IsModeMotionPermitted() && (mode != jobs::OperationMode::AUTO || usaf != 0);
                if (exp_sk) {
                    EXPECT_EQ(skr["type"], "TYPED_SKILL_EXECUTED") << "mode=" << modes[mi] << " usaf=" << usaf << " perm=" << perm << " rep=" << skr.dump();
                    ++skill_ok;
                    (void)h.Call("JOG_STOP");
                    ASSERT_EQ(h.runner.RunUntilSettled(1000ULL), jobs::MotionStatus::OK);
                } else {
                    EXPECT_EQ(skr["type"], "ERROR") << "mode=" << modes[mi] << " usaf=" << usaf << " perm=" << perm << " rep=" << skr.dump();
                    ++skill_rej;
                }
            }
        }
    }

    // 4) 6-axis seam tracking mode property check
    h.SelectAndHome("seam_6axis_valid");
    for (int mi = 0; mi < 4; ++mi) {
        ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", modes[mi]}})["type"], "OPERATION_MODE_CHANGED");
        const auto sr = h.Call("CONFIGURE_SEAM_TRACKING", {{"enabled", true}});
        if (jobs::AllowsLiveWeldArc(static_cast<jobs::OperationMode>(mi))) {
            EXPECT_EQ(sr["type"], "SEAM_TRACKING_CONFIG_ACK"); ++seam_ok;
        } else {
            EXPECT_EQ(sr["payload"].value("error_code", ""), "MODE_FORBIDDEN"); ++seam_rej;
        }
    }

    EXPECT_EQ(do_ok, 4); EXPECT_EQ(do_rej, 12);
    EXPECT_EQ(rtcp_ok + rtcp_rej, 32); EXPECT_GT(rtcp_ok, 0); EXPECT_GT(rtcp_rej, 0);
    EXPECT_EQ(skill_ok + skill_rej, 16); EXPECT_GT(skill_ok, 0); EXPECT_GT(skill_rej, 0);
    EXPECT_EQ(seam_ok, 2); EXPECT_EQ(seam_rej, 2);
}

// === GROUP 3: FUZZ (1,500 ADVERSARIAL MIXED COMMANDS ACROSS ALL 7 SECONDARY COORDINATORS + NON-VACUOUS LIVE ARC CHECK) ===
TEST(B24Debt01U2bSecondaryIpcR3, FuzzFifteenHundredAdversarialSecondaryCoordinatorCommands) {
    // Phase A: 1,000 adversarial ops on calibrated 8-axis RTCP workcell (covers 6 coordinators + non-vacuous live arc in AUTO/EXT vs 0 in T1/T2)
    U2bHarness h8("fuzz_u2b_8ax");
    h8.SelectAndHome("ma2010_d500_8axis");
    h8.Calibrate8AxisPositioner();
    h8.ConfigureRecipe(35.0);
    ASSERT_EQ(h8.Call("CONFIGURE_AUT_EXT_CELL", {{"user_saf_closed", true}, {"aut_ext_enabled", false},
                                                 {"move_enable_input_index", 1}, {"check_move_enable", true},
                                                 {"pgno_type", "BINARY"}, {"pgno_length", 8}, {"pgno_parity", "NONE"},
                                                 {"allowlist", nlohmann::json::array({{{"pgno", 1}, {"job_id", "rtcp_fz"}}})}})["type"],
              "AUT_EXT_CELL_CONFIGURED");

    const nlohmann::json rtcp_req{{"job_id", "rtcp_fz"}, {"seam_points_wp_mm", {{-10.0, 0.0, 25.0}, {10.0, 0.0, 25.0}}},
                                  {"seam_normal_wp", {0.0, 0.0, 1.0}}};
    const nlohmann::json ms_req{
        {"job_id", "ms_fz"}, {"min_bridge_steps", 40}, {"bridge_clearance_mm", 50.0},
        {"seams", nlohmann::json::array({
            {{"seam_id", "s1"}, {"points_wp_mm", {{-8.0, -5.0, 25.0}, {8.0, -5.0, 25.0}}}, {"surface_normal_wp", {0.0, 0.0, 1.0}}},
            {{"seam_id", "s2"}, {"points_wp_mm", {{-8.0, 5.0, 25.0}, {8.0, 5.0, 25.0}}}, {"surface_normal_wp", {0.0, 0.0, 1.0}}}
        })}};
    const char* modes[4] = {"MANUAL_T1", "AUTO", "MANUAL_T2", "EXT"};
    std::mt19937 rng(0xB2402B02u);
    int do_t2_rej = 0, rtcp_plans = 0, multiseam_plans = 0, dp_opts = 0, skill_runs = 0, scan_calls = 0, ext_live_arc_hits = 0, illegal_active = 0;

    // Seed an initial AUTO live RTCP ignition early in fuzz so live-arc assertion in manual modes is guaranteed non-vacuous
    ASSERT_EQ(h8.Call("SET_OPERATION_MODE", {{"mode", "AUTO"}})["type"], "OPERATION_MODE_CHANGED");
    ASSERT_EQ(h8.Call("PLAN_RTCP_WELD_JOB", rtcp_req)["type"], "RTCP_WELD_JOB_PLANNED"); ++rtcp_plans;
    ASSERT_EQ(h8.Call("START_JOB", {{"allow_t1_dry_run", false}})["type"], "JOB_STARTED");
    for (int t = 0; t < 1500 && ext_live_arc_hits == 0 && h8.runner.State() == jobs::RunnerState::TRAJECTORY_ACTIVE; ++t) {
        h8.StepAll1ms();
        if (h8.wp.last_cmd.arc_enable_cmd) ++ext_live_arc_hits;
    }
    (void)h8.Call("STOP_JOB");
    ASSERT_EQ(h8.runner.RunUntilSettled(1000ULL), jobs::MotionStatus::OK);
    for (int t = 0; t < 20; ++t) h8.StepAll1ms();

    for (int i = 0; i < 1000; ++i) {
        const int op = static_cast<int>(rng() % 11u);
        if (op == 0) {
            const auto r = h8.Call("SET_OPERATION_MODE", {{"mode", modes[rng() % 4u]}});
            if (r["type"] == "OPERATION_MODE_CHANGED" && jobs::IsManualMode(h8.runner.Mode())) h8.wp.ResetLatches();
        } else if (op == 1) {
            (void)h8.Call("JOG_KEEPALIVE", {{"deadman_held", (rng() % 2u) != 0u}});
        } else if (op == 2) {
            const bool usaf = (rng() % 3u) != 0u, rise = (rng() % 2u) != 0u;
            (void)h8.Call("STEP_AUT_EXT_PLC_IO", {{"user_saf_closed", usaf}, {"move_enable", true}, {"drives_off_n", true},
                                                  {"drives_on", rise}, {"conf_mess", rise}, {"pgno_valid", false},
                                                  {"ext_start", false}, {"pgno_bits", 0}});
        } else if (op == 3) {
            const auto md = h8.runner.Mode();
            const auto r = h8.Call("SET_DIGITAL_OUTPUT_SAFE", {{"pin", static_cast<int>(4 + (rng() % 6u))}, {"value", true}});
            if (md != jobs::OperationMode::MANUAL_T1) { ASSERT_EQ(r["type"], "ERROR"); if (md == jobs::OperationMode::MANUAL_T2) ++do_t2_rej; }
        } else if (op == 4) {
            if ((i % 7) == 0) {
                const auto r = h8.Call("PLAN_RTCP_WELD_JOB", rtcp_req);
                if (r["type"] == "RTCP_WELD_JOB_PLANNED") ++rtcp_plans;
            } else {
                const bool dry = (rng() % 2u) != 0u;
                const auto md = h8.runner.Mode();
                const auto r = h8.Call("START_JOB", {{"allow_t1_dry_run", dry}});
                if (!dry && jobs::IsManualMode(md)) ASSERT_EQ(r["type"], "ERROR");
            }
        } else if (op == 5) {
            const auto q_cur = h8.runner.CurrentAllJointPositions();
            auto q_nxt = q_cur; q_nxt[0] += 0.03;
            const auto r = h8.Call("EXECUTE_TYPED_SKILL", {{"skill_id", "fz_tend"}, {"skill_kind", "MACHINE_TEND_PICK_PLACE"},
                                                           {"auto_start", true}, {"speed_scale", 0.50}, {"q_knots_rad", {q_cur, q_nxt}}});
            if (r["type"] == "TYPED_SKILL_EXECUTED") ++skill_runs;
        } else if (op == 6) {
            const auto md = h8.runner.Mode();
            if (multiseam_plans < 3 && h8.runner.State() == jobs::RunnerState::IDLE) {
                const auto r = h8.Call("PLAN_MULTISEAM_WELD_JOB", ms_req);
                if (r["type"] == "MULTISEAM_WELD_JOB_PLANNED") ++multiseam_plans;
            } else if (dp_opts < 3 && h8.runner.State() == jobs::RunnerState::IDLE) {
                const auto r = h8.Call("OPTIMIZE_RTCP_WELD_JOB", rtcp_req);
                if (r["type"] == "DP_RTCP_WELD_JOB_OPTIMIZED") ++dp_opts;
            } else {
                const auto r = h8.Call("JOG_RTCP_COORDINATED", {{"dx_mm", 1.0}, {"dy_mm", 0.0}, {"dz_mm", 0.0}});
                if (md != jobs::OperationMode::MANUAL_T1) ASSERT_EQ(r["type"], "ERROR");
            }
        } else if (op == 7) {
            const auto md = h8.runner.Mode();
            const auto r = h8.Call("SCAN_START", {{"workpiece_frame_id", "wp1"}});
            ++scan_calls;
            if (h8.runner.State() == jobs::RunnerState::IDLE) EXPECT_NE(r["payload"].value("error_code", ""), "MODE_FORBIDDEN");
            const auto r2 = h8.Call("START_TCP_CALIBRATION", {{"tcp_id", "fz_tcp"}});
            if (md != jobs::OperationMode::MANUAL_T1 && h8.runner.State() == jobs::RunnerState::IDLE) EXPECT_NE(r2["type"], "TCP_CALIBRATION_STARTED");
        } else if (op == 8) {
            for (int k = 0; k < 15; ++k) {
                h8.StepAll1ms();
                if (h8.runner.State() == jobs::RunnerState::TRAJECTORY_ACTIVE && !h8.runner.IsModeMotionPermitted()) ++illegal_active;
                if (jobs::IsManualMode(h8.runner.Mode())) { ASSERT_FALSE(h8.wp.last_cmd.arc_enable_cmd); ASSERT_FALSE(h8.wp.ever_arc_enabled); }
                else if (h8.wp.last_cmd.arc_enable_cmd) ++ext_live_arc_hits;
            }
        } else if (op == 9) {
            (void)h8.Call("STOP_JOB");
        } else {
            (void)h8.runner.RunUntilSettled(40ULL);
        }
        if (jobs::IsManualMode(h8.runner.Mode())) { ASSERT_FALSE(h8.wp.last_cmd.arc_enable_cmd); ASSERT_FALSE(h8.wp.ever_arc_enabled); }
    }

    // Phase B: 500 adversarial ops on 6-axis seam-tracking coordinator (completes 7/7 coordinators & 1,500 total ops)
    U2bHarness h6("fuzz_u2b_6ax");
    h6.SelectAndHome("seam_6axis_valid");
    int seam_ext_ok = 0;
    for (int i = 0; i < 500; ++i) {
        const int op = static_cast<int>(rng() % 5u);
        if (op == 0) {
            (void)h6.Call("SET_OPERATION_MODE", {{"mode", modes[rng() % 4u]}});
        } else if (op == 1) {
            const auto md = h6.runner.Mode();
            const auto r = h6.Call("CONFIGURE_SEAM_TRACKING", {{"enabled", true}, {"require_arc_on", false}});
            if (jobs::IsManualMode(md)) ASSERT_EQ(r["payload"].value("error_code", ""), "MODE_FORBIDDEN");
            else if (r["type"] == "SEAM_TRACKING_CONFIG_ACK" && md == jobs::OperationMode::EXT) ++seam_ext_ok;
        } else if (op == 2) {
            (void)h6.Call("JOG_KEEPALIVE", {{"deadman_held", (rng() % 2u) != 0u}});
        } else if (op == 3) {
            bool polled = false;
            ASSERT_EQ(h6.ctx.Seam()->StepTrackingCycle({}, polled), dataplane::LogStatus::OK);
            if (jobs::IsManualMode(h6.runner.Mode())) EXPECT_FALSE(polled);
        } else {
            h6.StepAll1ms();
        }
    }

    EXPECT_EQ(illegal_active, 0);
    EXPECT_GT(ext_live_arc_hits, 0);
    EXPECT_GT(do_t2_rej, 0);
    EXPECT_GT(rtcp_plans, 0);
    EXPECT_GT(multiseam_plans, 0);
    EXPECT_GT(dp_opts, 0);
    EXPECT_GT(skill_runs, 0);
    EXPECT_GT(scan_calls, 0);
    EXPECT_GT(seam_ext_ok, 0);
}

// === GROUP 4: TIMING (SECONDARY IPC MODE-GATE LATENCY WITHIN BUDGET) ===
TEST(B24Debt01U2bSecondaryIpcR3, TimingSecondaryIpcModeGateLatencyWithinBudget) {
    U2bHarness h("timing_u2b");
    h.SelectAndHome("seam_6axis_valid");
    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "MANUAL_T2"}})["type"], "OPERATION_MODE_CHANGED");

    std::vector<double> do_us; do_us.reserve(1000);
    for (int i = 0; i < 1000; ++i) {
        const auto t0 = std::chrono::steady_clock::now();
        const auto r = h.Call("SET_DIGITAL_OUTPUT_SAFE", {{"pin", 5}, {"value", true}});
        const auto t1 = std::chrono::steady_clock::now();
        ASSERT_EQ(r["payload"].value("error_code", ""), "MODE_FORBIDDEN");
        do_us.push_back(std::chrono::duration<double, std::micro>(t1 - t0).count());
    }
    ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "EXT"}})["type"], "OPERATION_MODE_CHANGED");
    std::vector<double> st_us; st_us.reserve(1000);
    for (int i = 0; i < 1000; ++i) {
        const auto t0 = std::chrono::steady_clock::now();
        const auto r = h.Call("CONFIGURE_SEAM_TRACKING", {{"enabled", (i % 2) == 0}});
        const auto t1 = std::chrono::steady_clock::now();
        ASSERT_EQ(r["type"], "SEAM_TRACKING_CONFIG_ACK");
        st_us.push_back(std::chrono::duration<double, std::micro>(t1 - t0).count());
    }

    std::sort(do_us.begin(), do_us.end());
    std::sort(st_us.begin(), st_us.end());
    EXPECT_LT(do_us[500], 500.0);
    EXPECT_LT(do_us[990], 5000.0);
    EXPECT_LT(st_us[500], 500.0);
    EXPECT_LT(st_us[990], 5000.0);
}

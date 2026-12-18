#include "robotcontroller/ipc/ZmqIpcServer.hpp"
#include <robotcore/kinematics/ForwardKinematics.hpp>
#include <gtest/gtest.h>
#include <atomic>
#include <cmath>
#include <filesystem>
#include <random>
#include <string>
#include <vector>

namespace {
using namespace robotcontroller::ipc;
using namespace robotcontroller::jobs;
using robotcontroller::dataplane::SafetyEventRecord;
using robotcontroller::dataplane::SessionEventLogger;
using robotcontroller::dataplane::UiEvent;

std::atomic<uint64_t> g_u4_seq{1ULL};
std::filesystem::path MakeScratchDir(const std::string& tag) {
    return std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) / ("u4_" + tag + "_" + std::to_string(robotcontroller::dataplane::DefaultMonotonicNowNs()) + "_" + std::to_string(g_u4_seq.fetch_add(1ULL)));
}
std::string MakeReq(const std::string& type, const std::string& cid, int64_t ts_ms, const nlohmann::json& payload = nlohmann::json::object(), const std::string& ver = "ipc/1.0") {
    return nlohmann::json{{"schema_version", ver}, {"type", type}, {"correlation_id", cid}, {"ts_ms", ts_ms}, {"payload", payload}}.dump();
}
nlohmann::json SendReq(zmq::socket_t& req, ZmqIpcServer& srv, const std::string& raw) {
    req.send(zmq::buffer(raw), zmq::send_flags::none);
    EXPECT_TRUE(srv.PollOnce(200));
    zmq::message_t rep_msg;
    EXPECT_TRUE(req.recv(rep_msg, zmq::recv_flags::none).has_value());
    return nlohmann::json::parse(rep_msg.to_string(), nullptr, false);
}
void SendOk(zmq::socket_t& req, ZmqIpcServer& srv, const std::string& raw) { ASSERT_TRUE(SendReq(req, srv, raw)["payload"]["ok"].get<bool>()); }
void ExpectErr(zmq::socket_t& req, ZmqIpcServer& srv, const std::string& raw, const char* code) { EXPECT_EQ(SendReq(req, srv, raw)["payload"]["error_code"], code); }
void SyncSubReady(zmq::socket_t& sub, ZmqIpcServer& srv) {
    for (int i = 0; i < 100; ++i) {
        ASSERT_TRUE(srv.PublishStatusSnapshot("sub-sync"));
        zmq::pollitem_t item{sub.handle(), 0, ZMQ_POLLIN, 0};
        zmq::poll(&item, 1, std::chrono::milliseconds(5));
        if (item.revents & ZMQ_POLLIN) { zmq::message_t msg; while (sub.recv(msg, zmq::recv_flags::dontwait).has_value()) {} return; }
    }
    FAIL() << "ZeroMQ SUB failed to synchronize with PUB";
}
std::vector<nlohmann::json> DrainPub(zmq::socket_t& sub) {
    std::vector<nlohmann::json> out; zmq::message_t msg;
    while (sub.recv(msg, zmq::recv_flags::dontwait).has_value()) out.push_back(nlohmann::json::parse(msg.to_string(), nullptr, false));
    return out;
}
void StepJogToIdle(zmq::socket_t& req, ZmqIpcServer& srv, MotionSimRunner& runner, const char* cid, int64_t ts) {
    while (runner.State() != RunnerState::IDLE) {
        SendOk(req, srv, MakeReq("JOG_KEEPALIVE", cid, ts));
        for (int k = 0; k < 50 && runner.State() != RunnerState::IDLE; ++k) ASSERT_EQ(srv.StepControllerCycle(), JobStatus::OK);
    }
}

TEST(IpcE2eSliceTest, HandshakeMultipartOversizePathGuardsAnd1000PayloadFuzz) {
    SimulatedFeedbackPort fb; const auto dir = MakeScratchDir("fuzz");
    SessionEventLogger logger(dir / "logs");
    ASSERT_EQ(logger.OpenSession({"u4_fuzz", "generic_6axis_e2", "welding_torch", "op1", "none", 0, true}), robotcontroller::dataplane::LogStatus::OK);
    MotionSimRunner runner(fb, &logger, 250000000ULL); JobManager jobs(runner);
    IpcDispatcher disp(runner, jobs, {ROBOTCONTROLLER_FIXTURE_DIR, dir / "jobs"}, &logger);
    zmq::context_t ctx(1); ZmqIpcServer srv(disp, &ctx);
    ASSERT_TRUE(srv.Start("inproc://u4_rep_fuzz", "inproc://u4_pub_fuzz"));
    zmq::socket_t req(ctx, zmq::socket_type::req); req.connect(srv.BoundRepEndpoint());
    req.send(zmq::buffer(MakeReq("SELECT_ROBOT_MODEL", "c-mp", 9, {{"model_id", "robot_package_e2_valid"}})), zmq::send_flags::sndmore);
    req.send(zmq::buffer(std::string("extra_frame")), zmq::send_flags::none);
    ASSERT_TRUE(srv.PollOnce(200));
    zmq::message_t mp_rep; ASSERT_TRUE(req.recv(mp_rep, zmq::recv_flags::none).has_value());
    EXPECT_EQ(nlohmann::json::parse(mp_rep.to_string(), nullptr, false)["payload"]["error_code"], "INVALID_ENVELOPE");
    EXPECT_FALSE(runner.IsConfigured());
    ExpectErr(req, srv, std::string(70000u, 'x'), "PAYLOAD_TOO_LARGE");
    ExpectErr(req, srv, std::string(""), "MALFORMED_JSON");
    EXPECT_EQ(SendReq(req, srv, MakeReq("HELLO", "c-11", 10, {{"extra_future_field", 42}}, "ipc/1.1"))["type"], "HELLO_ACK");
    EXPECT_FALSE(SendReq(req, srv, MakeReq("GET_STATUS", "c-st0", 11))["payload"]["configured"].get<bool>());
    ExpectErr(req, srv, MakeReq("GET_JOINT_POSITIONS", "c-jp0", 11), "NOT_READY");
    const auto no_ver = SendReq(req, srv, R"({"type":"PING","correlation_id":"c-legacy","ts":1700000,"payload":{}})");
    EXPECT_EQ(no_ver["correlation_id"], "c-legacy");
    EXPECT_EQ(no_ver["payload"]["error_code"], "MISSING_SCHEMA_VERSION");
    ExpectErr(req, srv, MakeReq("PING", "c-v2", 12, nlohmann::json::object(), "ipc/2.0"), "UNSUPPORTED_SCHEMA_VERSION");
    ExpectErr(req, srv, MakeReq("PING", "c-v0", 13, nlohmann::json::object(), "ipc/0.9"), "UNSUPPORTED_SCHEMA_VERSION");
    ExpectErr(req, srv, MakeReq("PING", "c-neg", -5), "INVALID_TIMESTAMP");
    ExpectErr(req, srv, R"({"schema_version":"ipc/1.0","type":"PING","correlation_id":"c-ovf","ts_ms":18446744073709551615,"payload":{}})", "INVALID_TIMESTAMP");
    ExpectErr(req, srv, R"({"schema_version":"ipc/1.0","type":"PING","correlation_id":"c-flt","ts_ms":12.5,"payload":{}})", "INVALID_TIMESTAMP");
    ExpectErr(req, srv, R"({"schema_version":"ipc/1.0","type":"JOG_JOINT","correlation_id":"c-j64","ts_ms":14,"payload":{"joint_idx":18446744073709551615,"delta_rad":0.1}})", "INVALID_PAYLOAD");
    ExpectErr(req, srv, MakeReq("SELECT_ROBOT_MODEL", "c-trv1", 15, {{"model_id", "..\\secret"}}), "INVALID_PAYLOAD");
    ExpectErr(req, srv, MakeReq("SELECT_ROBOT_MODEL", "c-dos", 15, {{"model_id", "CON"}}), "INVALID_PAYLOAD");
    ExpectErr(req, srv, MakeReq("SAVE_TEACH_PATH", "c-trv2", 15, {{"job_id", "../escape"}}), "INVALID_PAYLOAD");
    ExpectErr(req, srv, MakeReq("LOAD_JOB", "c-trv3", 15, {{"job_id", "../escape"}}), "INVALID_PAYLOAD");
    ExpectErr(req, srv, MakeReq("CLEAR_E_STOP", "c-spf1", 16), "FORBIDDEN_SAFETY_OVERRIDE");
    ExpectErr(req, srv, MakeReq("DISABLE_SHIELD", "c-spf2", 16), "FORBIDDEN_SAFETY_OVERRIDE");
    std::mt19937 rng(20261123u);
    for (int i = 0; i < 1000; ++i) {
        std::string fuzz;
        switch (i % 5) {
            case 0: fuzz = "{corrupt_" + std::to_string(rng()); break;
            case 1: fuzz = nlohmann::json::array({1, 2, i}).dump(); break;
            case 2: fuzz = MakeReq("JOG_JOINT", "fz-" + std::to_string(i), i, {{"joint_idx", 99}, {"delta_rad", 1e9}}); break;
            case 3: fuzz = nlohmann::json{{"schema_version", "bad"}, {"correlation_id", "fz-" + std::to_string(i)}}.dump(); break;
            default: fuzz.resize(64); for (char& ch : fuzz) ch = static_cast<char>(rng() & 0xFFu); break;
        }
        const auto r = (i < 50) ? SendReq(req, srv, fuzz) : nlohmann::json::parse(disp.HandleRawRequest(fuzz), nullptr, false);
        ASSERT_TRUE(r.is_object()); EXPECT_EQ(r["type"], "ERROR"); EXPECT_FALSE(r["payload"]["ok"].get<bool>());
    }
    srv.Stop();
}

TEST(IpcE2eSliceTest, TcpLoopbackTeachPauseResumeDisconnectResilienceAndProgress) {
    SimulatedFeedbackPort fb; const auto dir = MakeScratchDir("tcp_e2e");
    SessionEventLogger logger(dir / "logs");
    ASSERT_EQ(logger.OpenSession({"u4_e2e", "generic_6axis_e2", "welding_torch", "op1", "e2_job_1", 0, true}), robotcontroller::dataplane::LogStatus::OK);
    MotionSimRunner runner(fb, &logger, 250000000ULL); JobManager jobs(runner);
    IpcDispatcher disp(runner, jobs, {ROBOTCONTROLLER_FIXTURE_DIR, dir / "jobs"}, &logger);
    zmq::context_t ctx(1); ZmqIpcServer srv(disp, &ctx);
    ASSERT_TRUE(srv.Start("tcp://127.0.0.1:0", "tcp://127.0.0.1:0"));
    zmq::socket_t req(ctx, zmq::socket_type::req), sub(ctx, zmq::socket_type::sub);
    sub.set(zmq::sockopt::subscribe, ""); req.connect(srv.BoundRepEndpoint()); sub.connect(srv.BoundPubEndpoint());
    SyncSubReady(sub, srv);
    SendOk(req, srv, MakeReq("SELECT_ROBOT_MODEL", "e2-1", 100, {{"model_id", "robot_package_e2_valid"}}));
    EXPECT_EQ(SendReq(req, srv, MakeReq("GET_ACTIVE_ROBOT", "e2-ar", 101))["payload"]["robot_name"], "generic_6axis_e2");
    SendOk(req, srv, MakeReq("SET_OPERATION_MODE", "e2-2", 102, {{"mode", "MANUAL_T1"}}));
    SendOk(req, srv, MakeReq("SET_OPERATION_MODE", "e2-t2", 102, {{"mode", "MANUAL_T2"}}));
    ExpectErr(req, srv, MakeReq("JOG_JOINT", "e2-t2-jog", 102, {{"joint_idx", 0}, {"delta_rad", 0.02}, {"speed_scale", 0.25}}), "MODE_FORBIDDEN");
    ExpectErr(req, srv, MakeReq("RECORD_WAYPOINT", "e2-t2-wp", 102, {{"kind", "JOINT"}, {"speed_scale", 0.25}}), "MODE_FORBIDDEN");
    ExpectErr(req, srv, MakeReq("SET_OPERATION_MODE", "e2-badm", 102, {{"mode", "INVALID_MODE"}}), "INVALID_PAYLOAD");
    SendOk(req, srv, MakeReq("SET_OPERATION_MODE", "e2-back-t1", 102, {{"mode", "MANUAL_T1"}}));
    ExpectErr(req, srv, MakeReq("JOG_JOINT", "e2-sing", 102, {{"joint_idx", 4}, {"delta_rad", -runner.CurrentJointPositions()[4]}, {"speed_scale", 0.25}}), "PREFLIGHT_FAILED");
    SendOk(req, srv, MakeReq("JOG_JOINT", "e2-3", 103, {{"joint_idx", 0}, {"delta_rad", 0.06}, {"max_speed_rad_s", 0.50}}));
    StepJogToIdle(req, srv, runner, "e2-ka1", 104);
    SendOk(req, srv, MakeReq("RECORD_WAYPOINT", "e2-4", 105, {{"kind", "JOINT"}, {"speed_scale", 0.70}}));
    SendOk(req, srv, MakeReq("JOG_CARTESIAN", "e2-5", 106, {{"dx_mm", 10.0}, {"dy_mm", -6.0}, {"dz_mm", 8.0}, {"speed_scale", 0.25}}));
    StepJogToIdle(req, srv, runner, "e2-ka2", 107);
    const auto wp2_q = runner.CurrentJointPositions();
    EXPECT_NEAR(SendReq(req, srv, MakeReq("GET_JOINT_POSITIONS", "e2-jp", 107))["payload"]["q_rad"][0].get<double>(), wp2_q[0], 1e-9);
    SendOk(req, srv, MakeReq("RECORD_WAYPOINT", "e2-6", 108, {{"kind", "CARTESIAN"}, {"speed_scale", 0.80}}));
    SendOk(req, srv, MakeReq("SAVE_TEACH_PATH", "e2-7", 109, {{"job_id", "e2_job_1"}, {"clear_after_save", true}}));
    SendOk(req, srv, MakeReq("JOG_JOINT", "e2-8", 110, {{"joint_idx", 0}, {"delta_rad", -0.06}, {"speed_scale", 0.25}}));
    StepJogToIdle(req, srv, runner, "e2-ka3", 111);
    SendOk(req, srv, MakeReq("SET_OPERATION_MODE", "e2-9", 112, {{"mode", "AUTO"}}));
    SendOk(req, srv, MakeReq("LOAD_JOB", "e2-stop-ld", 112, {{"job_id", "e2_job_1"}}));
    SendOk(req, srv, MakeReq("STOP_JOB", "e2-stop", 112));
    EXPECT_EQ(jobs.State(), JobState::ABORTED);
    SendOk(req, srv, MakeReq("LOAD_JOB", "e2-10", 113, {{"job_id", "e2_job_1"}}));
    SendOk(req, srv, MakeReq("START_JOB", "e2-11", 114));
    for (int c = 0; c < 40; ++c) ASSERT_EQ(srv.StepControllerCycle(), JobStatus::OK);
    SendOk(req, srv, MakeReq("PAUSE_JOB", "e2-12", 115));
    while (jobs.State() == JobState::PAUSING) ASSERT_EQ(srv.StepControllerCycle(), JobStatus::OK);
    EXPECT_EQ(jobs.State(), JobState::PAUSED);
    SendOk(req, srv, MakeReq("RESUME_JOB", "e2-13", 116));
    req.close();
    for (int c = 0; c < 150000 && jobs.State() == JobState::RUNNING; ++c) { (void)srv.PollOnce(0); ASSERT_EQ(srv.StepControllerCycle(), JobStatus::OK); }
    zmq::socket_t req2(ctx, zmq::socket_type::req); req2.connect(srv.BoundRepEndpoint());
    EXPECT_EQ(SendReq(req2, srv, MakeReq("GET_STATUS", "e2-reconn", 200))["payload"]["job_state"], "COMPLETED");
    robotcore::kinematics::FkTransform exp_fk{}, act_fk{};
    ASSERT_TRUE(robotcore::kinematics::ComputeForwardKinematics(runner.Package().kinematics, wp2_q, runner.Package().safety.tcp_xyz_mm, runner.Package().safety.tcp_rpy_rad, exp_fk));
    ASSERT_TRUE(robotcore::kinematics::ComputeForwardKinematics(runner.Package().kinematics, runner.CurrentJointPositions(), runner.Package().safety.tcp_xyz_mm, runner.Package().safety.tcp_rpy_rad, act_fk));
    for (int i = 0; i < 12; ++i) EXPECT_NEAR(act_fk[i], exp_fk[i], (i % 4 == 3) ? 1e-4 : 1e-6);
    bool saw_completed_pub = false;
    for (const auto& ev : DrainPub(sub)) if (ev["type"] == "JOB_PROGRESS" && ev["payload"]["state"] == "COMPLETED") saw_completed_pub = true;
    EXPECT_TRUE(saw_completed_pub);
    srv.Stop();
}

TEST(IpcE2eSliceTest, NonVacuousPingJogWatchdogUnpolledEstopAndPausedJobEstopLatch) {
    SimulatedFeedbackPort fb; const auto dir = MakeScratchDir("watchdog_estop");
    SessionEventLogger logger(dir / "logs");
    ASSERT_EQ(logger.OpenSession({"u4_safe", "generic_6axis_e2", "welding_torch", "op1", "j_safe", 0, true}), robotcontroller::dataplane::LogStatus::OK);
    MotionSimRunner runner(fb, &logger, 50000000ULL); JobManager jobs(runner);
    IpcDispatcher disp(runner, jobs, {ROBOTCONTROLLER_FIXTURE_DIR, dir / "jobs"}, &logger);
    zmq::context_t ctx(1); ZmqIpcServer srv(disp, &ctx);
    ASSERT_TRUE(srv.Start("inproc://u4_rep_safe", "inproc://u4_pub_safe"));
    zmq::socket_t req(ctx, zmq::socket_type::req), sub(ctx, zmq::socket_type::sub);
    sub.set(zmq::sockopt::subscribe, ""); req.connect(srv.BoundRepEndpoint()); sub.connect(srv.BoundPubEndpoint());
    SyncSubReady(sub, srv);
    SendOk(req, srv, MakeReq("SELECT_ROBOT_MODEL", "s-1", 10, {{"model_id", "robot_package_e2_valid"}}));
    SendOk(req, srv, MakeReq("JOG_JOINT", "s-js", 10, {{"joint_idx", 0}, {"delta_rad", 0.20}, {"speed_scale", 0.25}}));
    for (int i = 0; i < 15; ++i) ASSERT_EQ(srv.StepControllerCycle(), JobStatus::OK);
    SendOk(req, srv, MakeReq("JOG_STOP", "s-stop", 11));
    while (runner.State() != RunnerState::IDLE) ASSERT_EQ(srv.StepControllerCycle(), JobStatus::OK);
    SendOk(req, srv, MakeReq("JOG_JOINT", "s-2", 12, {{"joint_idx", 0}, {"delta_rad", 0.30}, {"speed_scale", 0.25}}));
    for (int i = 0; i < 20; ++i) ASSERT_EQ(srv.StepControllerCycle(), JobStatus::OK);
    SendOk(req, srv, MakeReq("PING", "s-p1", 13));
    for (int i = 0; i < 20; ++i) ASSERT_EQ(srv.StepControllerCycle(), JobStatus::OK);
    EXPECT_EQ(runner.State(), RunnerState::JOGGING);
    SendOk(req, srv, MakeReq("PING", "s-p2", 14));
    for (int i = 0; i < 11; ++i) ASSERT_EQ(srv.StepControllerCycle(), JobStatus::OK);
    EXPECT_EQ(runner.State(), RunnerState::STOPPING_HOLD);
    while (runner.State() != RunnerState::IDLE) ASSERT_EQ(srv.StepControllerCycle(), JobStatus::OK);
    fb.SetHardwareEstop(true);
    ExpectErr(req, srv, MakeReq("JOG_JOINT", "s-idle-estop", 15, {{"joint_idx", 0}, {"delta_rad", 0.02}, {"speed_scale", 0.25}}), "FAULT_LATCHED");
    fb.SetHardwareEstop(false);
    ASSERT_EQ(runner.ResetFaultWhenHardwareSafe(), MotionStatus::OK);
    SendOk(req, srv, MakeReq("JOG_JOINT", "s-wp", 16, {{"joint_idx", 0}, {"delta_rad", 0.08}, {"speed_scale", 0.25}}));
    StepJogToIdle(req, srv, runner, "s-ka", 16);
    SendOk(req, srv, MakeReq("RECORD_WAYPOINT", "s-rec", 17, {{"kind", "JOINT"}, {"speed_scale", 0.80}}));
    SendOk(req, srv, MakeReq("SAVE_TEACH_PATH", "s-sav", 18, {{"job_id", "j_pause_estop"}, {"clear_after_save", true}}));
    SendOk(req, srv, MakeReq("JOG_JOINT", "s-bk", 19, {{"joint_idx", 0}, {"delta_rad", -0.08}, {"speed_scale", 0.25}}));
    StepJogToIdle(req, srv, runner, "s-ka2", 19);
    SendOk(req, srv, MakeReq("SET_OPERATION_MODE", "s-au", 20, {{"mode", "AUTO"}}));
    SendOk(req, srv, MakeReq("LOAD_JOB", "s-ld", 21, {{"job_id", "j_pause_estop"}}));
    SendOk(req, srv, MakeReq("START_JOB", "s-st", 22));
    for (int i = 0; i < 20; ++i) ASSERT_EQ(srv.StepControllerCycle(), JobStatus::OK);
    SendOk(req, srv, MakeReq("PAUSE_JOB", "s-ps", 23));
    while (jobs.State() == JobState::PAUSING) ASSERT_EQ(srv.StepControllerCycle(), JobStatus::OK);
    EXPECT_EQ(jobs.State(), JobState::PAUSED);
    fb.SetHardwareEstop(true);
    EXPECT_EQ(srv.StepControllerCycle(), JobStatus::FAULT_LATCHED);
    EXPECT_EQ(jobs.State(), JobState::FAULTED);
    ExpectErr(req, srv, MakeReq("RESET_FAULT", "s-clr", 24), "FORBIDDEN_SAFETY_OVERRIDE");
    fb.SetHardwareEstop(false);
    ASSERT_EQ(runner.ResetFaultWhenHardwareSafe(), MotionStatus::OK);
    ExpectErr(req, srv, MakeReq("RESUME_JOB", "s-res", 25), "FAULT_LATCHED");
    bool saw_estop_pub = false, saw_faulted_job_pub = false;
    for (const auto& ev : DrainPub(sub)) {
        if (ev["type"] == "SAFETY_EVENT" && ev["payload"]["violation_code"] == RT_V_ESTOP) saw_estop_pub = true;
        if (ev["type"] == "JOB_PROGRESS" && ev["payload"]["state"] == "FAULTED") saw_faulted_job_pub = true;
    }
    EXPECT_TRUE(saw_estop_pub); EXPECT_TRUE(saw_faulted_job_pub);
    std::vector<SafetyEventRecord> safe_recs;
    ASSERT_EQ(SessionEventLogger::ReadSafetyEventsJsonl(logger.CriticalSafetyLogPath(), safe_recs), robotcontroller::dataplane::LogStatus::OK);
    EXPECT_GE(safe_recs.size(), 2u);
    std::vector<UiEvent> ui_recs;
    ASSERT_EQ(SessionEventLogger::ReadUiEventsJsonl(logger.SessionDir() / "ui_events.jsonl", ui_recs), robotcontroller::dataplane::LogStatus::OK);
    EXPECT_EQ(ui_recs.back().outcome, "REJECT");
    srv.Stop();
}
}  // namespace

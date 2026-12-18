#include "robotcontroller/adapters/MailboxFeedbackPort.hpp"
#include "robotcontroller/ipc/ZmqIpcServer.hpp"
#include <robotcore/kinematics/ForwardKinematics.hpp>
#include <gtest/gtest.h>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <random>
#include <string>
#include <vector>

namespace {
using robotcontroller::adapters::MailboxFeedbackPort;
using robotcontroller::dataplane::OperatorEvent;
using robotcontroller::dataplane::SafetyEventRecord;
using robotcontroller::dataplane::SessionEventLogger;
using robotcontroller::dataplane::UiEvent;
using namespace robotcontroller::ipc;
using namespace robotcontroller::jobs;

std::atomic<uint64_t> g_e3u5_seq{1ULL};
std::filesystem::path MakeScratchDir(const std::string& tag) {
    return std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) /
           ("e3u5_" + tag + "_" + std::to_string(robotcontroller::dataplane::DefaultMonotonicNowNs()) +
            "_" + std::to_string(g_e3u5_seq.fetch_add(1ULL)));
}
std::string MakeReq(const std::string& type, const std::string& cid, int64_t ts_ms,
                    const nlohmann::json& payload = nlohmann::json::object()) {
    return nlohmann::json{{"schema_version", "ipc/1.0"}, {"type", type},
                          {"correlation_id", cid}, {"ts_ms", ts_ms}, {"payload", payload}}.dump();
}
nlohmann::json SendReq(zmq::socket_t& req, ZmqIpcServer& srv, const std::string& raw) {
    req.send(zmq::buffer(raw), zmq::send_flags::none);
    EXPECT_TRUE(srv.PollOnce(200));
    zmq::message_t rep_msg;
    EXPECT_TRUE(req.recv(rep_msg, zmq::recv_flags::none).has_value());
    return nlohmann::json::parse(rep_msg.to_string(), nullptr, false);
}
nlohmann::json SendOk(zmq::socket_t& req, ZmqIpcServer& srv, const std::string& raw) {
    auto r = SendReq(req, srv, raw);
    EXPECT_TRUE(r["payload"].value("ok", false)) << r.dump();
    return r;
}
void ExpectErr(zmq::socket_t& req, ZmqIpcServer& srv, const std::string& raw, const char* code) {
    const auto r = SendReq(req, srv, raw);
    EXPECT_EQ(r["payload"].value("error_code", ""), code) << r.dump();
}
void SyncSubReady(zmq::socket_t& sub, ZmqIpcServer& srv) {
    for (int i = 0; i < 100; ++i) {
        ASSERT_TRUE(srv.PublishStatusSnapshot("sub-sync"));
        zmq::pollitem_t item{sub.handle(), 0, ZMQ_POLLIN, 0};
        zmq::poll(&item, 1, std::chrono::milliseconds(5));
        if (item.revents & ZMQ_POLLIN) {
            zmq::message_t msg;
            while (sub.recv(msg, zmq::recv_flags::dontwait).has_value()) {}
            return;
        }
    }
    FAIL() << "ZeroMQ SUB failed to synchronize with PUB";
}
std::vector<nlohmann::json> DrainPub(zmq::socket_t& sub) {
    std::vector<nlohmann::json> out;
    for (int round = 0; round < 3; ++round) {
        zmq::pollitem_t item{sub.handle(), 0, ZMQ_POLLIN, 0};
        zmq::poll(&item, 1, std::chrono::milliseconds(round == 0 ? 15 : 2));
        if ((item.revents & ZMQ_POLLIN) == 0) break;
        zmq::message_t msg;
        while (sub.recv(msg, zmq::recv_flags::dontwait).has_value()) {
            out.push_back(nlohmann::json::parse(msg.to_string(), nullptr, false));
        }
    }
    return out;
}
void StepJogToIdle(zmq::socket_t& req, ZmqIpcServer& srv, MotionSimRunner& runner, const char* cid, int64_t ts) {
    while (runner.State() != RunnerState::IDLE) {
        SendOk(req, srv, MakeReq("JOG_KEEPALIVE", cid, ts));
        for (int k = 0; k < 50 && runner.State() != RunnerState::IDLE; ++k) {
            ASSERT_EQ(srv.StepControllerCycle(), JobStatus::OK);
        }
    }
}

TEST(E3CommissioningSliceTest, TcpLoopbackTwoThreadMailboxHomingLiveOverrideAndSafeFaultAck) {
    MailboxFeedbackPort mb;
    ASSERT_TRUE(mb.StartWorker());
    mb.SetInitialJointPose({0.15, 0.50, 0.18, -0.12, 0.58, 0.20});

    const auto dir = MakeScratchDir("e3_tcp");
    SessionEventLogger logger(dir / "logs");
    ASSERT_EQ(logger.OpenSession({"e3u5_s1", "generic_6axis_e2", "welding_torch", "op1", "e3_job_1", 0, true}),
              robotcontroller::dataplane::LogStatus::OK);

    MotionSimRunner runner(mb, &logger, 250000000ULL);
    JobManager jobs(runner);
    IpcDispatcher disp(runner, jobs, {ROBOTCONTROLLER_FIXTURE_DIR, dir / "jobs"}, &logger);
    EXPECT_EQ(disp.BuildIoStateEnvelope("unit-io-0").type, "IO_STATE");
    EXPECT_EQ(disp.BuildHomingStateEnvelope("unit-hm-0").type, "HOMING_STATE");

    zmq::context_t ctx(1);
    ZmqIpcServer srv(disp, &ctx);
    ASSERT_TRUE(srv.Start("tcp://127.0.0.1:0", "tcp://127.0.0.1:0"));
    zmq::socket_t req(ctx, zmq::socket_type::req), sub(ctx, zmq::socket_type::sub);
    req.set(zmq::sockopt::linger, 0);
    sub.set(zmq::sockopt::linger, 0);
    sub.set(zmq::sockopt::subscribe, "");
    req.connect(srv.BoundRepEndpoint());
    sub.connect(srv.BoundPubEndpoint());
    SyncSubReady(sub, srv);

    // Unconfigured guards (including required operator_confirmed on ACKNOWLEDGE_SAFETY_FAULT)
    ExpectErr(req, srv, MakeReq("GET_IO_STATE", "c-io0", 10), "NOT_READY");
    ExpectErr(req, srv, MakeReq("START_HOMING", "c-hm0", 10), "NOT_READY");
    ExpectErr(req, srv, MakeReq("ACKNOWLEDGE_SAFETY_FAULT", "c-ack0", 10, {{"operator_confirmed", true}}), "NOT_READY");

    SendOk(req, srv, MakeReq("SELECT_ROBOT_MODEL", "c-sel", 11, {{"model_id", "robot_package_e2_valid"}}));
    const auto st0 = SendOk(req, srv, MakeReq("GET_STATUS", "c-st0", 12));
    EXPECT_FALSE(st0["payload"]["is_homed"].get<bool>());
    EXPECT_DOUBLE_EQ(st0["payload"]["speed_override"].get<double>(), 1.0);
    const auto io1 = SendOk(req, srv, MakeReq("GET_IO_STATE", "c-io1", 12));
    EXPECT_FALSE(io1["payload"]["estop_active"].get<bool>());
    EXPECT_FALSE(io1["payload"]["drive_fault_active"].get<bool>());
    ExpectErr(req, srv, MakeReq("ACKNOWLEDGE_SAFETY_FAULT", "c-ack-idle", 12, {{"operator_confirmed", true}}), "NOT_READY");

    // 1) Start homing -> cancel via STOP_HOMING -> remains unhomed -> complete START_HOMING -> HOMING_STATE PUB!
    const auto hm_start = SendOk(req, srv, MakeReq("START_HOMING", "c-hm1", 13, {{"speed_scale", 0.25}}));
    EXPECT_EQ(hm_start["type"], "HOMING_STATE");
    EXPECT_TRUE(hm_start["payload"]["homing_active"].get<bool>());
    for (int i = 0; i < 35; ++i) ASSERT_EQ(srv.StepControllerCycle(), JobStatus::OK);
    const auto hm_stop = SendOk(req, srv, MakeReq("STOP_HOMING", "c-hms1", 14));
    EXPECT_EQ(hm_stop["type"], "HOMING_STATE");
    EXPECT_FALSE(hm_stop["payload"]["homing_active"].get<bool>());
    while (runner.State() != RunnerState::IDLE) ASSERT_EQ(srv.StepControllerCycle(), JobStatus::OK);
    EXPECT_FALSE(runner.IsHomed());

    SendOk(req, srv, MakeReq("START_HOMING", "c-hm2", 15, {{"speed_scale", 0.25}}));
    for (int i = 0; i < 50000 && runner.State() != RunnerState::IDLE; ++i) {
        ASSERT_EQ(srv.StepControllerCycle(), JobStatus::OK);
    }
    ASSERT_TRUE(runner.IsHomed());
    bool saw_homing_active_pub = false, saw_homed_done_pub = false;
    for (const auto& ev : DrainPub(sub)) {
        if (ev["type"] == "HOMING_STATE") {
            if (ev["payload"]["homing_active"].get<bool>()) saw_homing_active_pub = true;
            if (ev["payload"]["is_homed"].get<bool>() && !ev["payload"]["homing_active"].get<bool>()) saw_homed_done_pub = true;
        }
    }
    EXPECT_TRUE(saw_homing_active_pub);
    EXPECT_TRUE(saw_homed_done_pub);

    // Reloading SELECT_ROBOT_MODEL clears is_homed and broadcasts HOMING_STATE(is_homed=false) on PUB!
    SendOk(req, srv, MakeReq("SELECT_ROBOT_MODEL", "c-reload", 16, {{"model_id", "robot_package_e2_valid"}}));
    EXPECT_FALSE(runner.IsHomed());
    bool saw_reload_unhomed_pub = false;
    for (const auto& ev : DrainPub(sub)) {
        if (ev["type"] == "HOMING_STATE" && !ev["payload"]["is_homed"].get<bool>()) saw_reload_unhomed_pub = true;
    }
    EXPECT_TRUE(saw_reload_unhomed_pub);
    SendOk(req, srv, MakeReq("START_HOMING", "c-hm2b", 17, {{"speed_scale", 0.25}}));
    while (runner.State() != RunnerState::IDLE) ASSERT_EQ(srv.StepControllerCycle(), JobStatus::OK);
    ASSERT_TRUE(runner.IsHomed());

    // 2) Teach 2 waypoints -> AUTO -> START_JOB -> live SET_SPEED_OVERRIDE (-0.0 -> 0.45 -> 1.0) -> COMPLETED!
    SendOk(req, srv, MakeReq("JOG_JOINT", "c-jg1", 20, {{"joint_idx", 0}, {"delta_rad", 0.10}, {"speed_scale", 0.25}}));
    ExpectErr(req, srv, MakeReq("STOP_HOMING", "c-hms-busy1", 20), "BUSY");
    StepJogToIdle(req, srv, runner, "c-ka1", 21);
    SendOk(req, srv, MakeReq("RECORD_WAYPOINT", "c-wp1", 22, {{"kind", "JOINT"}, {"speed_scale", 0.85}}));
    SendOk(req, srv, MakeReq("JOG_CARTESIAN", "c-jg2", 23, {{"dx_mm", 14.0}, {"dy_mm", -8.0}, {"dz_mm", 10.0}, {"speed_scale", 0.25}}));
    StepJogToIdle(req, srv, runner, "c-ka2", 24);
    const auto wp2_q = runner.CurrentJointPositions();
    SendOk(req, srv, MakeReq("RECORD_WAYPOINT", "c-wp2", 25, {{"kind", "CARTESIAN"}, {"speed_scale", 0.90}}));
    SendOk(req, srv, MakeReq("SAVE_TEACH_PATH", "c-sav", 26, {{"job_id", "e3_job_1"}, {"clear_after_save", true}}));
    SendOk(req, srv, MakeReq("START_HOMING", "c-hm3", 27, {{"speed_scale", 0.25}}));
    while (runner.State() != RunnerState::IDLE) ASSERT_EQ(srv.StepControllerCycle(), JobStatus::OK);

    SendOk(req, srv, MakeReq("SET_OPERATION_MODE", "c-auto", 28, {{"mode", "AUTO"}}));
    ExpectErr(req, srv, MakeReq("START_HOMING", "c-hm-forbid", 28, {{"speed_scale", 0.25}}), "MODE_FORBIDDEN");
    SendOk(req, srv, MakeReq("LOAD_JOB", "c-ld1", 29, {{"job_id", "e3_job_1"}}));
    SendOk(req, srv, MakeReq("START_JOB", "c-run1", 30));
    ExpectErr(req, srv, MakeReq("START_HOMING", "c-hm-busy2", 30, {{"speed_scale", 0.25}}), "BUSY");
    ExpectErr(req, srv, MakeReq("STOP_HOMING", "c-hms-busy2", 30), "BUSY");

    for (int i = 0; i < 60; ++i) ASSERT_EQ(srv.StepControllerCycle(), JobStatus::OK);
    EXPECT_GT(std::fabs(runner.CurrentJointVelocities()[0]), 0.010);

    // Feed-hold via SET_SPEED_OVERRIDE = -0.0 (canonicalized to +0.0) -> decelerates smoothly to 0 while RUNNING!
    const auto ovr0 = SendOk(req, srv, R"({"schema_version":"ipc/1.0","type":"SET_SPEED_OVERRIDE","correlation_id":"c-ovr0","ts_ms":31,"payload":{"override_pct":-0.0}})");
    EXPECT_EQ(ovr0["type"], "SPEED_OVERRIDE_ACK");
    EXPECT_DOUBLE_EQ(ovr0["payload"]["override_pct"].get<double>(), 0.0);
    EXPECT_FALSE(std::signbit(runner.SpeedOverride()));
    for (int i = 0; i < 300; ++i) ASSERT_EQ(srv.StepControllerCycle(), JobStatus::OK);
    EXPECT_EQ(jobs.State(), JobState::RUNNING);
    for (double v : runner.CurrentJointVelocities()) EXPECT_NEAR(v, 0.0, 1e-12);

    SendOk(req, srv, MakeReq("SET_SPEED_OVERRIDE", "c-ovr45", 32, {{"override_pct", 0.45}}));
    for (int i = 0; i < 200; ++i) ASSERT_EQ(srv.StepControllerCycle(), JobStatus::OK);
    EXPECT_GT(std::fabs(runner.CurrentJointVelocities()[0]), 0.004);
    SendOk(req, srv, MakeReq("SET_SPEED_OVERRIDE", "c-ovr100", 33, {{"override_pct", 1.0}}));
    for (int i = 0; i < 150000 && jobs.State() == JobState::RUNNING; ++i) {
        ASSERT_EQ(srv.StepControllerCycle(), JobStatus::OK);
    }
    ASSERT_EQ(jobs.State(), JobState::COMPLETED);
    EXPECT_GT(mb.MailboxRoundTripCount(), 500ULL);
    robotcore::kinematics::FkTransform exp_fk{}, act_fk{};
    ASSERT_TRUE(robotcore::kinematics::ComputeForwardKinematics(
        runner.Package().kinematics, wp2_q, runner.Package().safety.tcp_xyz_mm, runner.Package().safety.tcp_rpy_rad, exp_fk));
    ASSERT_TRUE(robotcore::kinematics::ComputeForwardKinematics(
        runner.Package().kinematics, runner.CurrentJointPositions(), runner.Package().safety.tcp_xyz_mm, runner.Package().safety.tcp_rpy_rad, act_fk));
    for (int idx = 0; idx < 12; ++idx) EXPECT_NEAR(act_fk[idx], exp_fk[idx], (idx % 4 == 3) ? 1e-4 : 1e-6);

    // 3) Hardware E-stop during active job -> spoofed overrides blocked -> safe ACKNOWLEDGE_SAFETY_FAULT flow!
    SendOk(req, srv, MakeReq("SET_OPERATION_MODE", "c-t1b", 40, {{"mode", "MANUAL_T1"}}));
    SendOk(req, srv, MakeReq("START_HOMING", "c-hm4", 41));
    while (runner.State() != RunnerState::IDLE) ASSERT_EQ(srv.StepControllerCycle(), JobStatus::OK);
    ASSERT_TRUE(runner.IsHomed());
    (void)DrainPub(sub);

    SendOk(req, srv, MakeReq("SET_OPERATION_MODE", "c-au2", 42, {{"mode", "AUTO"}}));
    SendOk(req, srv, MakeReq("LOAD_JOB", "c-ld2", 43, {{"job_id", "e3_job_1"}}));
    SendOk(req, srv, MakeReq("START_JOB", "c-run2", 44));
    for (int i = 0; i < 30; ++i) ASSERT_EQ(srv.StepControllerCycle(), JobStatus::OK);

    mb.SetHardwareEstop(true);
    EXPECT_EQ(srv.StepControllerCycle(), JobStatus::FAULT_LATCHED);
    EXPECT_EQ(jobs.State(), JobState::FAULTED);
    EXPECT_FALSE(runner.IsHomed());

    // Spoofed safety-override commands & unconfirmed/missing-key fault-ack MUST be rejected!
    ExpectErr(req, srv, MakeReq("CLEAR_E_STOP", "c-spoof1", 45), "FORBIDDEN_SAFETY_OVERRIDE");
    ExpectErr(req, srv, MakeReq("RESET_FAULT", "c-spoof2", 45), "FORBIDDEN_SAFETY_OVERRIDE");
    ExpectErr(req, srv, MakeReq("BYPASS_ESTOP", "c-spoof3", 45), "FORBIDDEN_SAFETY_OVERRIDE");
    ExpectErr(req, srv, MakeReq("DISABLE_SHIELD", "c-spoof4", 45), "FORBIDDEN_SAFETY_OVERRIDE");
    ExpectErr(req, srv, MakeReq("OVERRIDE_SAFETY", "c-spoof5", 45), "FORBIDDEN_SAFETY_OVERRIDE");
    ExpectErr(req, srv, MakeReq("ACKNOWLEDGE_SAFETY_FAULT", "c-ack-empty", 45), "INVALID_PAYLOAD");
    ExpectErr(req, srv, MakeReq("ACKNOWLEDGE_SAFETY_FAULT", "c-ack-typo", 45, {{"operatorConfirmed", false}}), "INVALID_PAYLOAD");
    ExpectErr(req, srv, MakeReq("ACKNOWLEDGE_SAFETY_FAULT", "c-bad-ack", 45, {{"operator_confirmed", false}}), "INVALID_PAYLOAD");

    const auto io_estop = SendOk(req, srv, MakeReq("GET_IO_STATE", "c-io-estop", 46));
    EXPECT_TRUE(io_estop["payload"]["estop_active"].get<bool>());
    ExpectErr(req, srv, MakeReq("ACKNOWLEDGE_SAFETY_FAULT", "c-ack-early", 46, {{"operator_confirmed", true}}), "FAULT_LATCHED");

    // Release physical E-stop -> empty payload STILL rejected -> explicit operator_confirmed:true unlatches runner!
    mb.SetHardwareEstop(false);
    ExpectErr(req, srv, MakeReq("ACKNOWLEDGE_SAFETY_FAULT", "c-ack-no-confirm", 47), "INVALID_PAYLOAD");
    const auto ack_ok = SendOk(req, srv, MakeReq("ACKNOWLEDGE_SAFETY_FAULT", "c-ack-ok", 47, {{"operator_confirmed", true}}));
    EXPECT_EQ(ack_ok["type"], "FAULT_ACKNOWLEDGED");
    EXPECT_EQ(ack_ok["payload"]["runner_state"], "IDLE");
    EXPECT_EQ(ack_ok["payload"]["job_state"], "FAULTED");
    EXPECT_FALSE(ack_ok["payload"]["is_homed"].get<bool>());
    ExpectErr(req, srv, MakeReq("RESUME_JOB", "c-no-resume", 48), "FAULT_LATCHED");

    bool saw_safety_pub = false, saw_unhomed_pub = false;
    for (const auto& ev : DrainPub(sub)) {
        if (ev["type"] == "SAFETY_EVENT" && ev["payload"]["violation_code"] == RT_V_ESTOP) saw_safety_pub = true;
        if (ev["type"] == "HOMING_STATE" && !ev["payload"]["is_homed"].get<bool>()) saw_unhomed_pub = true;
    }
    EXPECT_TRUE(saw_safety_pub);
    EXPECT_TRUE(saw_unhomed_pub);

    // Verify D7 (OperatorEvent), D8 (UiEvent), and D10 (SafetyEventRecord + critical_safety.jsonl) + CloseSession!
    ASSERT_EQ(logger.CloseSession(), robotcontroller::dataplane::LogStatus::OK);
    std::vector<OperatorEvent> op_recs;
    ASSERT_EQ(SessionEventLogger::ReadOperatorEventsJsonl(logger.SessionDir() / "operator_events.jsonl", op_recs),
              robotcontroller::dataplane::LogStatus::OK);
    bool saw_start_hm = false, saw_done_hm = false, saw_ack_op = false;
    for (const auto& op : op_recs) {
        if (op.action == "start_homing") saw_start_hm = true;
        if (op.action == "homing_completed") saw_done_hm = true;
        if (op.event == "safety_fault_acknowledged" && op.correlation_id == "c-ack-ok") saw_ack_op = true;
    }
    EXPECT_TRUE(saw_start_hm);
    EXPECT_TRUE(saw_done_hm);
    EXPECT_TRUE(saw_ack_op);

    std::vector<UiEvent> ui_recs;
    ASSERT_EQ(SessionEventLogger::ReadUiEventsJsonl(logger.SessionDir() / "ui_events.jsonl", ui_recs),
              robotcontroller::dataplane::LogStatus::OK);
    bool saw_spoof_rej = false, saw_early_rej = false, saw_ack_accept = false, saw_resume_rej = false;
    for (const auto& ui : ui_recs) {
        if (ui.correlation_id == "c-spoof1" && ui.outcome == "REJECT") saw_spoof_rej = true;
        if (ui.correlation_id == "c-ack-early" && ui.outcome == "REJECT") saw_early_rej = true;
        if (ui.correlation_id == "c-ack-ok" && ui.outcome == "ACCEPT") saw_ack_accept = true;
        if (ui.correlation_id == "c-no-resume" && ui.outcome == "REJECT") saw_resume_rej = true;
    }
    EXPECT_TRUE(saw_spoof_rej);
    EXPECT_TRUE(saw_early_rej);
    EXPECT_TRUE(saw_ack_accept);
    EXPECT_TRUE(saw_resume_rej);

    std::vector<SafetyEventRecord> sess_safe, crit_safe;
    ASSERT_EQ(SessionEventLogger::ReadSafetyEventsJsonl(logger.SessionDir() / "safety_events.jsonl", sess_safe),
              robotcontroller::dataplane::LogStatus::OK);
    ASSERT_EQ(SessionEventLogger::ReadSafetyEventsJsonl(logger.CriticalSafetyLogPath(), crit_safe),
              robotcontroller::dataplane::LogStatus::OK);
    ASSERT_FALSE(sess_safe.empty());
    ASSERT_FALSE(crit_safe.empty());
    EXPECT_EQ(sess_safe.back().violation_code, RT_V_ESTOP);
    EXPECT_EQ(crit_safe.back().violation_code, RT_V_ESTOP);

    srv.Stop();
    mb.StopWorker();
}

TEST(E3CommissioningSliceTest, CommissioningPayloadFuzz1000AndIpcRoundTripTiming) {
    MailboxFeedbackPort mb;
    ASSERT_TRUE(mb.StartWorker());
    const auto dir = MakeScratchDir("e3_fuzz");
    MotionSimRunner runner(mb, nullptr, 250000000ULL);
    JobManager jobs(runner);
    IpcDispatcher disp(runner, jobs, {ROBOTCONTROLLER_FIXTURE_DIR, dir / "jobs"}, nullptr);
    zmq::context_t ctx(1);
    ZmqIpcServer srv(disp, &ctx);
    ASSERT_TRUE(srv.Start("inproc://e3u5_rep", "inproc://e3u5_pub"));
    zmq::socket_t req(ctx, zmq::socket_type::req);
    req.set(zmq::sockopt::linger, 0);
    req.connect(srv.BoundRepEndpoint());
    SendOk(req, srv, MakeReq("SELECT_ROBOT_MODEL", "fz-sel", 1, {{"model_id", "robot_package_e2_valid"}}));

    // Explicit IEEE-754 double overflow raw JSON (1e309 / -1e309) -> rejected cleanly with ERROR!
    const auto ovf_rep = nlohmann::json::parse(disp.HandleRawRequest(
        R"({"schema_version":"ipc/1.0","type":"SET_SPEED_OVERRIDE","correlation_id":"fz-ovf","ts_ms":2,"payload":{"override_pct":1e309}})"),
        nullptr, false);
    ASSERT_TRUE(ovf_rep.is_object());
    EXPECT_EQ(ovf_rep["type"], "ERROR");

    std::mt19937 rng(0xE305F022u);
    const char* const kTypes[5] = {"GET_IO_STATE", "START_HOMING", "STOP_HOMING",
                                   "SET_SPEED_OVERRIDE", "ACKNOWLEDGE_SAFETY_FAULT"};
    for (int i = 0; i < 1000; ++i) {
        const std::string t = kTypes[i % 5];
        const int mode = i % 6;
        nlohmann::json p = nlohmann::json::object();
        switch (mode) {
            case 0: p = {{"override_pct", -1.5}, {"speed_scale", 9.9}, {"operator_confirmed", "bad"}}; break;
            case 1: p = {{"override_pct", 1e300}, {"speed_scale", -0.1}, {"operator_confirmed", false}}; break;
            case 2: p = {{"override_pct", "nan_str"}, {"speed_scale", nlohmann::json::array({1, 2})}}; break;
            case 3: p = {{"override_pct", 0.50}, {"speed_scale", 0.50}}; break;
            default: p = {{"random_int", static_cast<int>(rng())}}; break;
        }
        const auto rep = nlohmann::json::parse(disp.HandleRawRequest(MakeReq(t, "fz-" + std::to_string(i), i + 3, p)), nullptr, false);
        ASSERT_TRUE(rep.is_object());
        if (mode <= 2 && (t == "SET_SPEED_OVERRIDE" || t == "START_HOMING" || t == "ACKNOWLEDGE_SAFETY_FAULT")) {
            EXPECT_EQ(rep["type"], "ERROR");
        }
        EXPECT_GE(runner.SpeedOverride(), 0.0);
        EXPECT_LE(runner.SpeedOverride(), 1.0);
    }

    std::vector<uint64_t> rtt_ns(500);
    for (std::size_t i = 0; i < rtt_ns.size(); ++i) {
        const std::string raw = MakeReq((i & 1u) ? "GET_IO_STATE" : "SET_SPEED_OVERRIDE",
                                        "bm-" + std::to_string(i), static_cast<int64_t>(2000 + i),
                                        {{"override_pct", 0.75}});
        const auto t0 = std::chrono::steady_clock::now();
        (void)SendOk(req, srv, raw);
        const auto t1 = std::chrono::steady_clock::now();
        rtt_ns[i] = static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(t1 - t0).count());
    }
    std::sort(rtt_ns.begin(), rtt_ns.end());
    std::cout << "[E3_IPC_RTT_NS] p50=" << rtt_ns[rtt_ns.size() / 2]
              << " p99=" << rtt_ns[(rtt_ns.size() * 99) / 100] << "\n";
    EXPECT_LT(rtt_ns[rtt_ns.size() / 2], 5000000ULL);

    srv.Stop();
    mb.StopWorker();
}
}  // namespace

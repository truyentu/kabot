#include <gtest/gtest.h>
#include "robotcontroller/ipc/CellSharedContext.hpp"
#include "robotcontroller/ipc/ControllerDaemonHost.hpp"
#include "robotcontroller/ipc/PositionerRtcpCoordinator.hpp"
#include "robotcontroller/ipc/ScanToWeldCoordinator.hpp"
#include "robotcontroller/ipc/SeamTrackingIpcCoordinator.hpp"
#include <nlohmann/json.hpp>
#include <zmq.hpp>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

namespace {
using namespace robotcontroller;

std::filesystem::path MakeScratch(const std::string& tag) {
    const auto d = std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) /
                   ("b21u1_" + tag + "_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    for (const char* sub : {"jobs", "tools", "data", "pins"}) std::filesystem::create_directories(d / sub);
    return d;
}

class TraceModule final : public ipc::IIpcCommandModule {
public:
    TraceModule(const char* name, std::vector<std::string>& log, bool intercept_pre, bool intercept_cmd,
                bool pending_gate = false, ipc::CellSharedContext* reentrant_ctx = nullptr) noexcept
        : name_(name), log_(log), pre_(intercept_pre), cmd_(intercept_cmd), gate_(pending_gate), ctx_(reentrant_ctx) {}
    const char* ModuleName() const noexcept override { return name_; }
    bool TryInterceptPre(const ipc::IpcEnvelope& req, const std::string&, int64_t ts_ms,
                         ipc::IpcEnvelope& out_resp, ipc::IpcErrorCode& out_err) override {
        log_.push_back(std::string(name_) + ":pre");
        if (!pre_) return false;
        out_err = ipc::IpcErrorCode::NONE;
        out_resp = {"ipc/1.0", "TRACE_PRE_OK", req.correlation_id, ts_ms, {{"ok", true}, {"by", name_}}};
        return true;
    }
    bool TryInterceptCommand(const ipc::IpcEnvelope& req, const std::string&, int64_t ts_ms,
                             ipc::IpcEnvelope& out_resp, ipc::IpcErrorCode& out_err) override {
        log_.push_back(std::string(name_) + ":cmd");
        if (!cmd_) return false;
        out_err = ipc::IpcErrorCode::NONE;
        out_resp = {"ipc/1.0", "TRACE_CMD_OK", req.correlation_id, ts_ms, {{"ok", true}, {"by", name_}}};
        return true;
    }
    void OnPostCommandAccepted(const std::string& req_type) noexcept override {
        log_.push_back(std::string(name_) + ":post:" + req_type);
        if (ctx_ != nullptr) ctx_->NotifyPostCommandAccepted("NESTED_REENTRANT");
    }
    bool HasPendingOperatorGate() const noexcept override { return gate_; }

private:
    const char* name_;
    std::vector<std::string>& log_;
    bool pre_, cmd_, gate_;
    ipc::CellSharedContext* ctx_;
};

TEST(IpcRouterRefactorB21U1, FlatModuleTopologyAndZeroFriendClassInvariant) {
    jobs::SimulatedFeedbackPort fb{};
    welding::SimulatedWeldProcessPort wp{};
    jobs::MotionSimRunner runner(fb);
    jobs::JobManager jobs(runner);
    const auto base = MakeScratch("topo");
    const ipc::IpcWorkspaceConfig ws{ROBOTCONTROLLER_FIXTURE_DIR, base / "jobs", base / "tools"};
    ipc::WeldWorkflowCoordinator weld(runner, jobs, wp, ws, nullptr);
    ipc::CellSharedContext ctx(runner, jobs, &weld, ws, "", nullptr, 150u);

    const std::vector<std::string> expected_pre = {
        "flywheel", "positioner_rtcp", "seam_tracking",
        "workcell_pose_calib", "multiseam_cad_zone", "spline_multipass_cell", "wave8_cell_ops"};
    ASSERT_EQ(ctx.PreModules().size(), expected_pre.size());
    for (std::size_t i = 0; i < expected_pre.size(); ++i) {
        EXPECT_STREQ(ctx.PreModules()[i]->ModuleName(), expected_pre[i].c_str());
    }
    ASSERT_EQ(ctx.PostModules().size(), 1u);
    EXPECT_STREQ(ctx.PostModules()[0]->ModuleName(), "scan_to_weld");
    EXPECT_FALSE(ctx.HasAnyPendingGate());

    const auto ipc_inc = std::filesystem::path(ROBOTCONTROLLER_FIXTURE_DIR).parent_path().parent_path() /
                         "include" / "robotcontroller" / "ipc";
    ASSERT_TRUE(std::filesystem::is_directory(ipc_inc));
    int scanned_headers = 0;
    for (const auto& entry : std::filesystem::directory_iterator(ipc_inc)) {
        if (!entry.is_regular_file() || entry.path().extension() != ".hpp") continue;
        ++scanned_headers;
        std::ifstream in(entry.path(), std::ios::binary);
        const std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
        EXPECT_EQ(text.find("friend class"), std::string::npos) << entry.path().filename().string();
    }
    EXPECT_GE(scanned_headers, 12);
}

TEST(IpcRouterRefactorB21U1, TwoPhaseDispatchOrderPendingGateExclusionAndReentrancyGuard) {
    jobs::SimulatedFeedbackPort fb{};
    welding::SimulatedWeldProcessPort wp{};
    jobs::MotionSimRunner runner(fb);
    jobs::JobManager jobs(runner);
    const auto base = MakeScratch("order");
    const ipc::IpcWorkspaceConfig ws{ROBOTCONTROLLER_FIXTURE_DIR, base / "jobs", base / "tools"};
    ipc::WeldWorkflowCoordinator weld(runner, jobs, wp, ws, nullptr);
    ipc::CellSharedContext ctx(runner, jobs, &weld, ws, "", nullptr, 150u, nullptr, "", false);
    ASSERT_TRUE(ctx.PreModules().empty());
    ASSERT_TRUE(ctx.PostModules().empty());

    std::vector<std::string> trace;
    TraceModule pre1("m_pre1", trace, false, false, false, &ctx);
    TraceModule pre2("m_pre2", trace, false, false, true, nullptr);
    TraceModule post1("m_post1", trace, false, true, false, nullptr);
    ctx.RegisterPreModule(&pre1);
    ctx.RegisterPreModule(&pre2);
    ctx.RegisterPostModule(&post1);
    ctx.RegisterLifecycleModule(&pre1);
    ctx.RegisterLifecycleModule(&pre2);
    ctx.RegisterLifecycleModule(&post1);

    EXPECT_TRUE(ctx.HasAnyPendingGate());
    EXPECT_TRUE(ctx.HasAnyPendingGate(&pre1));
    EXPECT_FALSE(ctx.HasAnyPendingGate(&pre2));

    ipc::IpcEnvelope resp{};
    ipc::IpcErrorCode err = ipc::IpcErrorCode::INVALID_PAYLOAD;
    ASSERT_TRUE(ctx.TryDispatchTwoPhase({"ipc/1.0", "CUSTOM_OP", "c-1", 10, nlohmann::json::object()}, "m", 10, resp, err));
    EXPECT_EQ(err, ipc::IpcErrorCode::NONE);
    EXPECT_EQ(resp.type, "TRACE_CMD_OK");
    EXPECT_EQ(resp.payload.value("by", ""), "m_post1");
    const std::vector<std::string> expected_dispatch = {
        "m_pre1:pre", "m_pre2:pre", "m_post1:pre", "m_pre1:cmd", "m_pre2:cmd", "m_post1:cmd"};
    EXPECT_EQ(trace, expected_dispatch);

    trace.clear();
    ctx.NotifyPostCommandAccepted("LOAD_JOB");
    const std::vector<std::string> expected_lifecycle = {
        "m_pre1:post:LOAD_JOB", "m_pre2:post:LOAD_JOB", "m_post1:post:LOAD_JOB"};
    EXPECT_EQ(trace, expected_lifecycle);
    EXPECT_FALSE(ctx.IsDispatchingPostAccepted());
}

TEST(IpcRouterRefactorB21U1, DaemonAllWavesStateQueriesAndStandaloneCompatibility) {
    const auto base = MakeScratch("daemon");
    {
        jobs::SimulatedFeedbackPort fb{};
        welding::SimulatedWeldProcessPort wp{};
        jobs::MotionSimRunner runner(fb);
        jobs::JobManager jobs(runner);
        const ipc::IpcWorkspaceConfig ws{ROBOTCONTROLLER_FIXTURE_DIR, base / "jobs", base / "tools"};
        ipc::WeldWorkflowCoordinator weld(runner, jobs, wp, ws, nullptr);
        ipc::PositionerRtcpCoordinator pos(runner, jobs, &weld, ws, nullptr);
        ipc::SeamTrackingIpcCoordinator seam(runner, jobs, &weld, "", nullptr, 35u);
        ipc::ScanToWeldCoordinator scan(runner, jobs, &weld, ws, "", nullptr, 150u);
        scan.SetPositionerCoordinator(&pos);
        scan.SetSeamTrackingCoordinator(&seam);
        ipc::IpcDispatcher disp(runner, jobs, ws, nullptr);
        disp.SetWeldCoordinator(&weld);
        disp.SetScanCoordinator(&scan);

        auto call = [&](const char* type, nlohmann::json pl = nlohmann::json::object()) {
            static int seq = 0;
            const auto raw = disp.HandleRawRequest(
                nlohmann::json{{"schema_version", "ipc/1.0"}, {"type", type},
                               {"correlation_id", "sa-" + std::to_string(++seq)}, {"ts_ms", seq}, {"payload", std::move(pl)}}
                    .dump());
            return nlohmann::json::parse(raw, nullptr, false);
        };
        EXPECT_EQ(call("SELECT_ROBOT_MODEL", {{"model_id", "robot_package_e2_valid"}}).value("type", ""), "SELECT_ROBOT_MODEL_ACK");
        EXPECT_EQ(call("GET_CALIBRATION_STATE").value("type", ""), "CALIBRATION_STATE");
        EXPECT_EQ(call("GET_SCAN_STATE").value("type", ""), "SCAN_STATE");
        EXPECT_EQ(call("GET_EXTERNAL_AXES").value("type", ""), "EXTERNAL_AXES_STATE");
        EXPECT_EQ(call("GET_SEAM_TRACKING_STATE").value("type", ""), "SEAM_TRACKING_STATE");
        EXPECT_EQ(call("OVERRIDE_SAFETY")["payload"].value("error_code", ""), "FORBIDDEN_SAFETY_OVERRIDE");
    }

    ipc::ControllerDaemonConfig cfg{};
    cfg.rep_endpoint = "tcp://127.0.0.1:0";
    cfg.pub_endpoint = "tcp://127.0.0.1:0";
    cfg.packages_dir = ROBOTCONTROLLER_FIXTURE_DIR;
    cfg.jobs_dir = base / "jobs";
    cfg.tools_dir = base / "tools";
    cfg.data_root = base / "data";
    cfg.session_id = "b21u1_sess";
    cfg.operator_id = "op_u1";
    cfg.cycle_sleep_us = 500;
    cfg.initial_model_id = "robot_package_e2_valid";

    ipc::ControllerDaemonHost host(cfg);
    ASSERT_EQ(host.StartAsync(), ipc::DaemonStatus::OK);
    zmq::context_t zctx(1);
    zmq::socket_t req(zctx, zmq::socket_type::req);
    req.set(zmq::sockopt::linger, 0);
    req.set(zmq::sockopt::sndtimeo, 2000);
    req.set(zmq::sockopt::rcvtimeo, 2000);
    req.connect(host.BoundRepEndpoint());

    int seq = 0;
    auto rpc = [&](const char* type, nlohmann::json pl = nlohmann::json::object()) {
        ++seq;
        const std::string raw = nlohmann::json{{"schema_version", "ipc/1.0"}, {"type", type},
                                               {"correlation_id", "dm-" + std::to_string(seq)},
                                               {"ts_ms", seq * 2}, {"payload", std::move(pl)}}
                                    .dump();
        req.send(zmq::buffer(raw), zmq::send_flags::none);
        zmq::message_t rep;
        EXPECT_TRUE(req.recv(rep, zmq::recv_flags::none));
        return nlohmann::json::parse(rep.to_string(), nullptr, false);
    };

    EXPECT_EQ(rpc("PING").value("type", ""), "PONG");
    EXPECT_EQ(rpc("GET_STATUS").value("type", ""), "STATUS");
    EXPECT_EQ(rpc("GET_DATAPLANE_STATE").value("type", ""), "DATAPLANE_STATE");
    EXPECT_EQ(rpc("GET_CALIBRATION_STATE").value("type", ""), "CALIBRATION_STATE");
    EXPECT_EQ(rpc("GET_SCAN_STATE").value("type", ""), "SCAN_STATE");
    EXPECT_EQ(rpc("GET_EXTERNAL_AXES").value("type", ""), "EXTERNAL_AXES_STATE");
    EXPECT_EQ(rpc("GET_SEAM_TRACKING_STATE").value("type", ""), "SEAM_TRACKING_STATE");
    EXPECT_EQ(rpc("GET_HAND_EYE_STATE").value("type", ""), "HAND_EYE_STATE");
    EXPECT_EQ(rpc("GET_WORKCELL_6D_STATE").value("type", ""), "WORKCELL_6D_STATE");
    EXPECT_EQ(rpc("GET_WORKSPACE_ZONES").value("type", ""), "WORKSPACE_ZONES_STATE");
    EXPECT_EQ(rpc("GET_MULTISEAM_CAD_ZONE_STATE").value("type", ""), "MULTISEAM_CAD_ZONE_STATE");
    EXPECT_EQ(rpc("GET_WAVE7_CELL_SPLINE_STATE").value("type", ""), "WAVE7_CELL_SPLINE_STATE");
    EXPECT_EQ(rpc("GET_WAVE8_CELL_OPS_STATE").value("type", ""), "WAVE8_CELL_OPS_STATE");
    EXPECT_EQ(rpc("GET_RT_QUALIFICATION_SNAPSHOT").value("type", ""), "RT_QUALIFICATION_SNAPSHOT");
    EXPECT_EQ(rpc("OVERRIDE_SAFETY")["payload"].value("error_code", ""), "FORBIDDEN_SAFETY_OVERRIDE");

    EXPECT_EQ(host.Stop(), ipc::DaemonStatus::OK);
}

}  // namespace

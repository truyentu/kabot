// 4-group R3 verification suite for AI-TEACH-01-SH06:
// Mandatory verified world propagation across HybridBurstOrchestrator, BoundedAutonomyGateEngine & AutonomyTemplateIpcModule,
// owned TeachingWorldHandle lifetime, zero fabricated empty world / ++job_seq / ts_ns restamp, strict 4-field WORLD_SNAPSHOT_ACK,
// clock-domain separation, and legacy AR compatibility preservation.
#include "robotcontroller/exec/BoundedAutonomyGateEngine.hpp"
#include "robotcontroller/exec/BurstFrontendCompilers.hpp"
#include "robotcontroller/exec/HybridBurstOrchestrator.hpp"
#include "robotcontroller/ipc/AutonomyTemplateIpcModule.hpp"
#include "robotcontroller/ipc/CellSharedContext.hpp"
#include "robotcontroller/ipc/ScanToWeldCoordinator.hpp"
#include "robotcontroller/ipc/WeldWorkflowCoordinator.hpp"
#include "robotcontroller/planning/CellSafetyPayloadAndBundle.hpp"
#include "robotcontroller/planning/NdofCellSupport.hpp"
#include "robotcontroller/planning/TeachingWorldSnapshot.hpp"
#include <gtest/gtest.h>
#include <nlohmann/json.hpp>
#include <zmq.hpp>
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <functional>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

namespace robotcontroller::exec {
namespace {

using namespace robotcontroller::dataplane;
using namespace robotcontroller::ipc;
using namespace robotcontroller::jobs;
using namespace robotcontroller::planning;
using namespace robotcontroller::welding;

constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
constexpr uint64_t kCapNs = 5000000000ULL;

std::string FixturePath(const char* rel) {
    return (std::filesystem::path(ROBOTCONTROLLER_FIXTURE_DIR) / rel).string();
}

std::string ReadVerifiedWorkcellB22Json() {
    std::ifstream ifs(FixturePath("teaching/verified-workcell-b22.json"), std::ios::binary);
    EXPECT_TRUE(ifs.is_open());
    std::ostringstream oss;
    oss << ifs.rdbuf();
    return oss.str();
}

nlohmann::json LoadB22Doc() {
    auto j = nlohmann::json::parse(ReadVerifiedWorkcellB22Json(), nullptr, false);
    EXPECT_TRUE(j.is_object());
    return j;
}

TeachingWorldHandle BuildWorldOrFail(const nlohmann::json& doc, bool require_sim = true, uint64_t cap_ns = kCapNs) {
    TeachingWorldValidationPolicy pol{};
    pol.require_sim_phase1 = require_sim;
    TeachingWorldHandle h{};
    std::string det;
    const auto st = BuildVerifiedTeachingWorldSnapshot(doc.dump(), cap_ns, pol, h, &det);
    EXPECT_EQ(st, TeachingWorldStatus::OK) << det;
    EXPECT_NE(h, nullptr);
    return h;
}

nlohmann::json MakeBeliefWorldDoc(uint64_t rev = 42ULL, uint64_t cal_rev = 7ULL, uint64_t snap_ts_ns = kCapNs) {
    auto j = LoadB22Doc();
    j["world_kind"] = "belief";
    j["revision"] = rev;
    j["calibration_revision"] = cal_rev;
    j["provenance"] = {
        {"source", "CALIBRATED_SCAN"},
        {"clock_domain", "MONOTONIC"},
        {"source_id", "handeye_scan_b22"},
        {"confidence", 0.96},
        {"model_sha256", std::string(64u, 'a')}};
    j["snapshot"]["scene_revision"] = rev;
    j["snapshot"]["ts_ns"] = snap_ts_ns;
    j["snapshot"]["producer"] = "perception_scan";
    return j;
}

TeachingWorldRuntimeCheck MakePinnedCheck(const TeachingWorldSnapshot& w, bool require_sim = true,
                                          uint64_t now_mono_ns = kCapNs, uint64_t max_age_ns = 0ULL) {
    TeachingWorldRuntimeCheck c{};
    c.require_sim_phase1 = require_sim;
    c.require_fixture = true;
    c.require_clamp = true;
    c.now_monotonic_ns = now_mono_ns;
    c.max_age_ns = max_age_ns;
    c.expected_world_id = w.world_id;
    c.expected_revision = w.revision;
    c.expected_calibration_revision = w.calibration_revision;
    c.expected_world_sha256 = w.world_sha256;
    c.expected_snapshot_sha256 = w.snapshot_sha256;
    c.expected_scene_geometry_hash = w.scene_geometry_hash;
    c.required_object_ids = {"part_A", "fixture_B", "clamp_C"};
    return c;
}

std::array<double, 16> MakeSe3Deg(const std::array<double, 3>& xyz, const std::array<double, 3>& rpy_deg) {
    const double r = rpy_deg[0] * kDegToRad, p = rpy_deg[1] * kDegToRad, y = rpy_deg[2] * kDegToRad;
    const double cr = std::cos(r), sr = std::sin(r), cp = std::cos(p), sp = std::sin(p), cy = std::cos(y), sy = std::sin(y);
    return {cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, xyz[0],
            sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, xyz[1],
            -sp, cp * sr, cp * cr, xyz[2], 0.0, 0.0, 0.0, 1.0};
}

std::array<double, 16> Mul4(const std::array<double, 16>& a, const std::array<double, 16>& b) {
    std::array<double, 16> c{};
    for (std::size_t r = 0u; r < 4u; ++r)
        for (std::size_t k = 0u; k < 4u; ++k)
            for (std::size_t j = 0u; j < 4u; ++j) c[r * 4u + j] += a[r * 4u + k] * b[k * 4u + j];
    c[12] = c[13] = c[14] = 0.0; c[15] = 1.0;
    return c;
}

double MaxJointDiff(const std::array<double, 11>& a, const std::array<double, 11>& b) {
    double m = 0.0;
    for (std::size_t i = 0u; i < 11u; ++i) m = std::max(m, std::fabs(a[i] - b[i]));
    return m;
}

void CleanNegativeZerosJson(nlohmann::json& j) {
    if (j.is_number_float()) {
        if (j.get<double>() == 0.0) j = 0.0;
    } else if (j.is_array()) {
        for (auto& el : j) CleanNegativeZerosJson(el);
    } else if (j.is_object()) {
        for (auto it = j.begin(); it != j.end(); ++it) CleanNegativeZerosJson(it.value());
    }
}

std::string MakeB22SkillFlow(const std::array<double, 3>& p0, const std::array<double, 3>& rpy, bool with_weld = true) {
    nlohmann::json nodes = nlohmann::json::array({
        {{"type", "lin"}, {"node_id", "n_app"}, {"target_xyz_rpy_mm_rad", {p0[0] + 5.0, p0[1], p0[2], rpy[0], rpy[1], rpy[2]}}, {"speed_mm_s", 100.0}}
    });
    if (with_weld) {
        nodes.push_back({{"type", "arc_start"}, {"node_id", "n_as"}, {"recipe_id", "mig_steel"}});
        nodes.push_back({{"type", "lin"}, {"node_id", "n_w1"}, {"target_xyz_rpy_mm_rad", {p0[0] + 14.0, p0[1], p0[2], rpy[0], rpy[1], rpy[2]}}, {"speed_mm_s", 80.0}});
        nodes.push_back({{"type", "arc_end"}, {"node_id", "n_ae"}, {"recipe_id", "mig_steel"}});
    }
    return nlohmann::json{{"schema_version", "skill-flow/1.0"}, {"program_id", "sh06_prog"}, {"module_name", "SH06"}, {"nodes", nodes}}.dump();
}

MotionSegmentIr MakeCartLin(const std::array<double, 3>& xyz, const std::array<double, 3>& rpy, uint32_t line_no, const char* nid, double speed = 80.0) {
    MotionSegmentIr s{};
    s.kind = MotionPrimitiveKind::LIN;
    s.space = TargetSpaceKind::CARTESIAN_MM_RPY_RAD;
    s.target_xyz_rpy_mm_rad = {xyz[0], xyz[1], xyz[2], rpy[0], rpy[1], rpy[2]};
    s.speed_mm_s = speed;
    s.span.line_no = line_no;
    std::snprintf(s.span.node_id, sizeof(s.span.node_id), "%s", nid);
    return s;
}

AutonomyExecutionContext MakeEmptyExecCtx(MotionSimRunner& r, HybridBurstOrchestrator& o, const SkillTemplateRecord& rec) {
    return AutonomyExecutionContext{
        r, o, rec, {}, {}, {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1},
        1.0, 1.0, nullptr, nullptr, 0ULL, {}, nullptr, {}, nullptr, nullptr, {}, {}, 0, 25000ULL, {}, {}, {}, {}};
}

struct GateRig {
    std::filesystem::path scratch;
    SimulatedFeedbackPort fb;
    SessionEventLogger ev_log;
    MotionSimRunner runner;
    SimulatedWeldProcessPort weld_port;
    WeldProcessController weld_ctrl;
    HybridBurstOrchestrator orch;
    StructuredLogbookEngine logbook;
    ToolFrameSnapshot tool;
    std::array<double, 3> home_xyz{}, home_rpy{};
    std::array<double, 16> nom_wp{};
    std::string model_sha;
    TeachingWorldHandle sim_world;
    ApprovedSkillTemplateRegistry reg;
    SkillTemplateRecord frozen;
    SkillTemplateContextPin live_pin;

    explicit GateRig(const std::string& tag, bool with_weld = true)
        : scratch(std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) /
                  (tag + "_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()))),
          ev_log(scratch / "dp"),
          runner(fb, &ev_log),
          weld_ctrl(weld_port),
          orch(runner, &weld_ctrl, &weld_port),
          logbook(512u),
          reg(scratch / "templates") {
        weld_port.SetGasPressureOk(true);
        weld_port.SetIgnitionDelayNs(2000000ULL);
        EXPECT_EQ(runner.LoadRobotPackageFromFile(FixturePath("robot_package_e2_valid.yaml")), MotionStatus::OK);
        SessionConfig sc{"sess_" + tag, "robot_package_e2_valid", "welding_torch", "op1", "job1", 0, false};
        EXPECT_EQ(ev_log.OpenSession(sc), LogStatus::OK);
        EXPECT_EQ(runner.SetOperationMode(OperationMode::MANUAL_T1), MotionStatus::OK);
        EXPECT_EQ(runner.StartHoming(), MotionStatus::OK);
        EXPECT_EQ(runner.RunUntilSettled(), MotionStatus::OK);
        EXPECT_EQ(runner.SetOperationMode(OperationMode::AUTO), MotionStatus::OK);
        tool = ToolFrameSnapshot{"welding_torch", "base", runner.Package().safety.tcp_xyz_mm, runner.Package().safety.tcp_rpy_rad};
        EXPECT_TRUE(ComputeAuthoritativeTcpPose11(runner.Package(), tool, runner.CurrentAllJointPositions(), home_xyz, home_rpy));
        nom_wp = MakeSe3Deg(home_xyz, {0.0, 0.0, 0.0});
        model_sha = std::string(64u, 'a');
        sim_world = BuildWorldOrFail(LoadB22Doc(), true, kCapNs);

        SkillTemplateManifest m{};
        m.schema_version = kSkillTemplateSchemaV10;
        m.template_id = "sh06_tpl";
        m.skill_flow_json = MakeB22SkillFlow(home_xyz, home_rpy, with_weld);
        m.robot_model_id = "robot_package_e2_valid";
        m.tcp_id = "welding_torch"; m.tcp_revision = 2ULL;
        m.workpiece_frame_id = "wp_b22"; m.workpiece_frame_revision = 3ULL;
        m.sensor_calibration_id = "handeye_01"; m.sensor_calib_revision = 4ULL;
        m.workspace_zones_revision = 5ULL;
        m.payload_id = "torch_payload"; m.payload_revision = 6ULL;
        m.approved_perception_model_hashes = {model_sha};
        m.allowed_pose_envelope = {6.0, 6.0, 4.0, 2.0, 2.0, 3.0};
        m.autonomy_limits.max_online_trim_ratio = 0.20;
        m.autonomy_limits.max_autonomous_rework_passes = 1u;
        m.autonomy_limits.max_perception_retries = 1u;
        SkillTemplateRecord draft{};
        EXPECT_EQ(reg.RegisterDraft(m, draft), TemplateGateStatus::OK);
        EnvelopeVerificationContext vctx{runner.Package(), tool, runner.CurrentAllJointPositions(), nom_wp, true, 1.0, 1.0,
                                         nullptr, &sim_world->collision_view, sim_world->collision_view.ts_ns};
        EnvelopeVerificationReport vrep{};
        EXPECT_EQ(reg.VerifyAndFreezeTemplate(m.template_id, vctx, true, true, 10000, frozen, vrep), TemplateGateStatus::OK) << vrep.detail;
        live_pin.robot_model_id = m.robot_model_id;
        live_pin.tcp_id = m.tcp_id; live_pin.tcp_revision = m.tcp_revision;
        live_pin.workpiece_frame_id = m.workpiece_frame_id; live_pin.workpiece_frame_revision = m.workpiece_frame_revision;
        live_pin.sensor_calibration_id = m.sensor_calibration_id; live_pin.sensor_calib_revision = m.sensor_calib_revision;
        live_pin.workspace_zones_revision = m.workspace_zones_revision;
        live_pin.payload_id = m.payload_id; live_pin.payload_revision = m.payload_revision;
        live_pin.payload_verified = true;
        live_pin.active_perception_model_sha256 = model_sha;
    }

    PerceptionObservation GoodObs(const std::array<double, 3>& dxyz = {1.5, -1.0, 0.5}) const {
        PerceptionObservation o{};
        o.ok = true;
        o.measured_T_base_workpiece = MakeSe3Deg({home_xyz[0] + dxyz[0], home_xyz[1] + dxyz[1], home_xyz[2] + dxyz[2]}, {0.3, -0.2, 0.4});
        o.confidence = 0.96; o.inlier_ratio = 0.92; o.icp_rms_mm = 0.18; o.ipc_latency_ms = 12.0; o.scene_age_ms = 40ULL;
        o.model_sha256 = model_sha; o.detail = "OK";
        return o;
    }

    AutonomyExecutionContext MakeCtx(bool with_audit = true) {
        auto c = MakeEmptyExecCtx(runner, orch, frozen);
        c.live_pin = live_pin;
        c.active_tool = tool;
        c.nominal_T_base_workpiece = nom_wp;
        if (with_audit) {
            c.logbook = &logbook;
            c.event_logger = &ev_log;
            c.optional_d9_path = scratch / "ai_predictions.jsonl";
        }
        c.now_epoch_ms = 1700000000000LL;
        c.perception_cb = [&](uint32_t) { return GoodObs(); };
        c.bead_qa_cb = [](uint32_t) { return BeadInspectionResult{BeadQaVerdict::PASS_QUALITY, 0.1, 3.5, "B", "pass"}; };
        c.recipe_resolver = [](const std::string& rid, WeldRecipe& out) {
            if (rid != "mig_steel") return false;
            out = {}; out.recipe_id = rid; out.wire_feed_mm_min = 6000.0; out.voltage_v = 21.0; out.current_a = 180.0;
            out.travel_speed_mm_s = 80.0; out.preflow_ns = 2000000ULL; out.postflow_ns = 2000000ULL;
            return true;
        };
        return c;
    }
};

struct MockPerceptionServer {
    zmq::context_t zctx{1};
    zmq::socket_t rep{zctx, zmq::socket_type::rep};
    std::string endpoint;
    std::atomic<bool> stop{false};
    std::thread thr;
    std::mutex mtx;
    std::vector<nlohmann::json> set_ws_payloads;
    std::vector<nlohmann::json> locate_payloads;
    std::function<nlohmann::json(const nlohmann::json&, nlohmann::json)> ack_mutator;
    std::function<void(nlohmann::json&)> locate_reply_mutator;
    std::function<void()> on_set_ws_hook;
    std::string active_sha = std::string(64u, 'a');
    std::array<double, 16> wp_tf{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    nlohmann::json last_ws{};

    explicit MockPerceptionServer(const std::array<double, 16>& init_wp, const nlohmann::json& init_ws)
        : wp_tf(init_wp), last_ws(init_ws) {
        rep.set(zmq::sockopt::linger, 0);
        rep.bind("tcp://127.0.0.1:0");
        endpoint = rep.get(zmq::sockopt::last_endpoint);
        thr = std::thread([this]() { Run(); });
    }
    ~MockPerceptionServer() {
        stop.store(true, std::memory_order_release);
        if (thr.joinable()) thr.join();
    }

    void Run() {
        while (!stop.load(std::memory_order_acquire)) {
            zmq::pollitem_t item{rep.handle(), 0, ZMQ_POLLIN, 0};
            zmq::poll(&item, 1, std::chrono::milliseconds(5));
            if ((item.revents & ZMQ_POLLIN) == 0) continue;
            zmq::message_t msg;
            if (!rep.recv(msg, zmq::recv_flags::dontwait)) continue;
            try {
                const auto r = nlohmann::json::parse(msg.to_string(), nullptr, false);
                if (!r.is_object()) {
                    const std::string s = nlohmann::json{{"schema_version", "perception-ipc/0.1"}, {"type", "ERROR"},
                                                         {"correlation_id", ""}, {"ts_ms", 1}, {"payload", {{"ok", false}, {"error_code", "MALFORMED_JSON"}}}}.dump();
                    rep.send(zmq::buffer(s), zmq::send_flags::none);
                    continue;
                }
                const std::string cid = r.value("correlation_id", ""), t = r.value("type", "");
                const nlohmann::json empty_pl = nlohmann::json::object();
                const auto& pl = (r.contains("payload") && r["payload"].is_object()) ? r["payload"] : empty_pl;
                auto send = [&](const char* rtype, nlohmann::json body) {
                    const std::string s = nlohmann::json{{"schema_version", "perception-ipc/0.1"}, {"type", rtype},
                                                         {"correlation_id", cid}, {"ts_ms", 1}, {"payload", std::move(body)}}.dump();
                    rep.send(zmq::buffer(s), zmq::send_flags::none);
                };
                if (t == "GET_MODEL_REGISTRY") {
                    send("MODEL_REGISTRY", {{"ok", true}, {"revision", 1},
                        {"active", {{"model_id", "ransac_fillet_v1"}, {"model_version", "0.1.0"}, {"manifest_sha256", active_sha}, {"lane", "active"}}},
                        {"has_canary", false}, {"has_previous", false}, {"shadow_enabled", false}, {"shadow_budget_ms", 120}, {"shadow_completed", 0}, {"shadow_faults", 0}});
                } else if (t == "SET_WORLD_SNAPSHOT") {
                    std::function<void()> hook;
                    std::function<nlohmann::json(const nlohmann::json&, nlohmann::json)> mut;
                    {
                        std::lock_guard<std::mutex> lk(mtx);
                        set_ws_payloads.push_back(pl);
                        hook = on_set_ws_hook;
                        mut = ack_mutator;
                    }
                    if (hook) hook();
                    nlohmann::json ws_clean = pl.value("world_snapshot", nlohmann::json::object());
                    CleanNegativeZerosJson(ws_clean);
                    const std::string canon = ws_clean.dump(-1, ' ', false, nlohmann::json::error_handler_t::strict);
                    const std::string sha = ComputeSha256Hex(canon.data(), canon.size());
                    {
                        std::lock_guard<std::mutex> lk(mtx);
                        last_ws = ws_clean;
                    }
                    nlohmann::json ack = {{"ok", true}, {"scene_revision", ws_clean.value("scene_revision", 0ULL)}, {"snapshot_sha256", sha}};
                    if (pl.contains("world_id")) ack["world_id"] = pl["world_id"];
                    if (pl.contains("calibration_revision")) ack["calibration_revision"] = pl["calibration_revision"];
                    if (mut) ack = mut(pl, std::move(ack));
                    send("WORLD_SNAPSHOT_ACK", std::move(ack));
                } else if (t == "LOCATE_WORKPIECE_6D") {
                    nlohmann::json cur_ws;
                    std::function<void(nlohmann::json&)> lmut;
                    {
                        std::lock_guard<std::mutex> lk(mtx);
                        locate_payloads.push_back(pl);
                        cur_ws = last_ws;
                        lmut = locate_reply_mutator;
                    }
                    std::array<double, 3> ox{0, 0, 0}, orpy{0, 0, 0};
                    if (pl.contains("synthetic_offset_xyz_mm")) for (std::size_t i = 0; i < 3u; ++i) ox[i] = pl["synthetic_offset_xyz_mm"][i].get<double>();
                    if (pl.contains("synthetic_offset_rpy_deg")) for (std::size_t i = 0; i < 3u; ++i) orpy[i] = pl["synthetic_offset_rpy_deg"][i].get<double>();
                    const auto t_meas = Mul4(wp_tf, MakeSe3Deg(ox, orpy));
                    const uint64_t now_ns = DefaultMonotonicNowNs();
                    nlohmann::json rep_pl = {
                        {"ok", true},
                        {"workpiece_pose_proposal", {
                            {"proposal_id", "wp6d_sh06"}, {"workpiece_frame_id", pl.value("workpiece_frame_id", "wp_b22")},
                            {"review_status", "proposal"}, {"model_id", "icp_6d"}, {"model_version", "0.1.0"}, {"model_sha256", active_sha},
                            {"ts_ns", now_ns}, {"T_base_workpiece", t_meas}, {"confidence", 0.96}, {"inlier_ratio", 0.92}, {"icp_rms_mm", 0.16}}},
                        {"world_snapshot", cur_ws}};
                    if (!pl.value("preserve_world_ts", false)) rep_pl["world_snapshot"]["ts_ns"] = now_ns;
                    if (lmut) lmut(rep_pl);
                    send("WORKPIECE_POSE_PROPOSAL", std::move(rep_pl));
                } else if (t == "INSPECT_WELD_BEAD") {
                    const uint64_t now_ns = DefaultMonotonicNowNs();
                    send("WELD_BEAD_INSPECTION", {
                        {"ok", true},
                        {"weld_bead_inspection", {
                            {"proposal_id", "qa_sh06"}, {"seam_id", "autonomy_bead_01"},
                            {"workpiece_frame_id", pl.value("workpiece_frame_id", "wp_b22")}, {"review_status", "proposal"},
                            {"quality_class", "PASS_QUALITY"}, {"rework_permitted", false}, {"defect_reason", "iso5817_pass"},
                            {"model_id", "postweld_v1"}, {"model_version", "0.1.0"}, {"model_sha256", active_sha},
                            {"ts_ns", now_ns}, {"max_undercut_mm", 0.08}}}});
                } else {
                    send("ERROR", {{"ok", false}, {"error_code", "UNSUPPORTED_COMMAND"}});
                }
            } catch (...) {
                const std::string s = nlohmann::json{{"schema_version", "perception-ipc/0.1"}, {"type", "ERROR"},
                                                     {"correlation_id", ""}, {"ts_ms", 1}, {"payload", {{"ok", false}, {"error_code", "INTERNAL_ERROR"}}}}.dump();
                rep.send(zmq::buffer(s), zmq::send_flags::none);
            }
        }
    }
};

struct IpcHarness {
    std::filesystem::path scratch;
    SimulatedFeedbackPort fb;
    SessionEventLogger logger;
    MotionSimRunner runner;
    JobManager jobs;
    SimulatedWeldProcessPort weld_port;
    WeldWorkflowCoordinator weld;
    std::unique_ptr<MockPerceptionServer> perc;
    std::unique_ptr<CellSharedContext> cell;
    std::array<double, 3> home_xyz{}, home_rpy{};
    std::array<double, 16> nom_wp{};
    TeachingWorldHandle sim_world;
    std::string sf_json;
    int64_t ts = 10000;

    static IpcWorkspaceConfig MakeWs(const std::filesystem::path& root_dir) {
        IpcWorkspaceConfig ws{};
        ws.packages_dir = ROBOTCONTROLLER_FIXTURE_DIR;
        ws.jobs_dir = root_dir / "jobs";
        ws.tools_dir = root_dir / "tools";
        return ws;
    }

    explicit IpcHarness(const std::string& tag)
        : scratch(std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) /
                  (tag + "_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()))),
          logger(scratch / "data"),
          runner(fb, &logger),
          jobs(runner),
          weld(runner, jobs, weld_port, MakeWs(scratch), &logger) {
        std::filesystem::create_directories(scratch / "jobs");
        std::filesystem::create_directories(scratch / "tools");
        weld_port.SetGasPressureOk(true);
        weld_port.SetIgnitionDelayNs(2000000ULL);
        EXPECT_EQ(runner.LoadRobotPackageFromFile(FixturePath("robot_package_e2_valid.yaml")), MotionStatus::OK);
        SessionConfig sc{"sess_" + tag, "robot_package_e2_valid", "welding_torch", "op1", "job1", 0, false};
        EXPECT_EQ(logger.OpenSession(sc), LogStatus::OK);
        EXPECT_EQ(runner.SetOperationMode(OperationMode::MANUAL_T1), MotionStatus::OK);
        EXPECT_EQ(runner.StartHoming(), MotionStatus::OK);
        EXPECT_EQ(runner.RunUntilSettled(), MotionStatus::OK);

        const ToolFrameSnapshot tl{"welding_torch", "base", runner.Package().safety.tcp_xyz_mm, runner.Package().safety.tcp_rpy_rad};
        EXPECT_TRUE(ComputeAuthoritativeTcpPose11(runner.Package(), tl, runner.CurrentAllJointPositions(), home_xyz, home_rpy));
        nom_wp = MakeSe3Deg(home_xyz, {0.0, 0.0, 0.0});
        const auto doc = LoadB22Doc();
        sim_world = BuildWorldOrFail(doc, true, kCapNs);
        perc = std::make_unique<MockPerceptionServer>(nom_wp, doc["snapshot"]);

        IpcWorkspaceConfig ws{};
        ws.packages_dir = ROBOTCONTROLLER_FIXTURE_DIR;
        ws.jobs_dir = scratch / "jobs";
        ws.tools_dir = scratch / "tools";
        cell = std::make_unique<CellSharedContext>(runner, jobs, &weld, ws, perc->endpoint, &logger, 300u, nullptr, "sess_" + tag, true, &weld_port);

        // Calibrate wp_b22 at home TCP, verify payload, configure weld recipe.
        EXPECT_TRUE(Dispatch("START_BASE_CALIBRATION", {{"frame_id", "wp_b22"}}).value("ok", false));
        EXPECT_TRUE(Dispatch("RECORD_BASE_POINT", {{"point_base_mm", {home_xyz[0], home_xyz[1], home_xyz[2]}}}).value("ok", false));
        EXPECT_TRUE(Dispatch("RECORD_BASE_POINT", {{"point_base_mm", {home_xyz[0] + 50.0, home_xyz[1], home_xyz[2]}}}).value("ok", false));
        EXPECT_TRUE(Dispatch("RECORD_BASE_POINT", {{"point_base_mm", {home_xyz[0], home_xyz[1] + 50.0, home_xyz[2]}}}).value("ok", false));
        EXPECT_TRUE(Dispatch("FINISH_BASE_CALIBRATION", nlohmann::json::object()).value("ok", false));
        EXPECT_TRUE(Dispatch("CONFIGURE_TOOL_PAYLOAD", {{"mass_kg", 2.5}, {"cog_xyz_mm", {0.0, 0.0, 45.0}},
                                                        {"principal_inertia_kgm2", {0.01, 0.01, 0.01}}, {"load_verified", true}}).value("ok", false));
        WeldRecipe wr{};
        wr.recipe_id = "mig_steel"; wr.wire_feed_mm_min = 6000.0; wr.voltage_v = 21.0; wr.current_a = 180.0;
        wr.travel_speed_mm_s = 80.0; wr.preflow_ns = 2000000ULL; wr.postflow_ns = 2000000ULL;
        EXPECT_EQ(weld.ProcessController().ConfigureRecipe(wr, runner.Package().safety), WeldStatus::OK);
        sf_json = MakeB22SkillFlow(home_xyz, home_rpy, true);
    }

    nlohmann::json Dispatch(const std::string& type, nlohmann::json payload, IpcEnvelope* raw_out = nullptr) {
        IpcEnvelope req{"ipc/1.1", type, "cid_" + std::to_string(ts), ts++, std::move(payload)};
        IpcEnvelope resp{};
        IpcErrorCode err = IpcErrorCode::NONE;
        const bool hit = cell->TryDispatchTwoPhase(req, "robot_package_e2_valid", req.ts_ms, resp, err);
        EXPECT_TRUE(hit) << "unhandled command: " << type;
        if (raw_out != nullptr) *raw_out = resp;
        return resp.payload;
    }

    void RegisterAndFreeze(const std::string& tid) {
        const auto reg = Dispatch("REGISTER_SKILL_TEMPLATE", {
            {"template_id", tid}, {"skill_flow_json", sf_json}, {"workpiece_frame_id", "wp_b22"},
            {"allowed_pose_envelope", {{"dx_max_mm", 6.0}, {"dy_max_mm", 6.0}, {"dz_max_mm", 4.0},
                                       {"droll_max_deg", 2.0}, {"dpitch_max_deg", 2.0}, {"dyaw_max_deg", 3.0}}}});
        ASSERT_TRUE(reg.value("ok", false)) << reg.dump();
        const auto frz = Dispatch("FREEZE_SKILL_TEMPLATE", {{"template_id", tid}, {"preview_3d_confirmed", true}, {"operator_freeze_confirmed", true}});
        ASSERT_TRUE(frz.value("ok", false)) << frz.dump();
    }
};

// Independent oracle for Property test (Group 2).
bool OracleShouldPass(SceneRequirement req, int world_mode, bool opt_conflict) {
    if (req != SceneRequirement::LEGACY_OPTIONAL && req != SceneRequirement::REQUIRED_VERIFIED_WORLD) return false;
    if (req == SceneRequirement::LEGACY_OPTIONAL) return (world_mode == 0);  // 0 == nullptr
    if (world_mode != 1 && world_mode != 2) return false;                    // 1 == valid_sim, 2 == valid_belief_fresh
    return !opt_conflict;
}

bool OracleAckValid(bool ok_val, bool wid_ok, bool srev_ok, bool sha_ok, bool crev_ok) {
    return ok_val && wid_ok && srev_ok && sha_ok && crev_ok;
}

uint64_t NextRng(uint64_t& s) noexcept {
    s ^= s << 13;
    s ^= s >> 7;
    s ^= s << 17;
    return s;
}

double Percentile(std::vector<double>& v, double p) {
    std::sort(v.begin(), v.end());
    const std::size_t idx = std::min(v.size() - 1u, static_cast<std::size_t>(std::floor(p * static_cast<double>(v.size() - 1u))));
    return v[idx];
}

}  // namespace

// ============================================================================
// GROUP 1: UNIT TESTS
// ============================================================================

TEST(TeachingScenePropagationR3, UnitOrchestratorPolicyRetentionLifetimeAndClockDomains) {
    SimulatedFeedbackPort fb;
    MotionSimRunner runner(fb);
    ASSERT_EQ(runner.LoadRobotPackageFromFile(FixturePath("robot_package_e2_valid.yaml")), MotionStatus::OK);
    ASSERT_EQ(runner.SetOperationMode(OperationMode::MANUAL_T1), MotionStatus::OK);
    ASSERT_EQ(runner.StartHoming(), MotionStatus::OK);
    ASSERT_EQ(runner.RunUntilSettled(), MotionStatus::OK);
    ASSERT_EQ(runner.SetOperationMode(OperationMode::AUTO), MotionStatus::OK);

    const ToolFrameSnapshot tool{"welding_torch", "base", runner.Package().safety.tcp_xyz_mm, runner.Package().safety.tcp_rpy_rad};
    std::array<double, 3> p0{}, rpy0{};
    ASSERT_TRUE(ComputeAuthoritativeTcpPose11(runner.Package(), tool, runner.CurrentAllJointPositions(), p0, rpy0));

    HybridBurstOrchestrator orch(runner);
    orch.SetToolSnapshot(tool);
    EXPECT_EQ(orch.GetSceneRequirement(), SceneRequirement::LEGACY_OPTIONAL);
    EXPECT_EQ(orch.VerifiedWorld(), nullptr);
    const uint64_t gen0 = orch.WorldPolicyGeneration();

    // 1. Owned TeachingWorldHandle lifetime + deep-copied string_view pins + self-aliasing safety.
    std::string expected_sha;
    {
        TeachingWorldHandle scoped_h = BuildWorldOrFail(LoadB22Doc(), true, kCapNs);
        expected_sha = scoped_h->world_sha256;
        std::string tmp_wid = scoped_h->world_id;
        std::string tmp_wsha = scoped_h->world_sha256;
        std::string tmp_ssha = scoped_h->snapshot_sha256;
        std::string tmp_ghash = scoped_h->scene_geometry_hash;
        TeachingWorldRuntimeCheck chk{};
        chk.require_sim_phase1 = true;
        chk.require_fixture = true;
        chk.require_clamp = true;
        chk.expected_world_id = tmp_wid;
        chk.expected_revision = scoped_h->revision;
        chk.expected_calibration_revision = scoped_h->calibration_revision;
        chk.expected_world_sha256 = tmp_wsha;
        chk.expected_snapshot_sha256 = tmp_ssha;
        chk.expected_scene_geometry_hash = tmp_ghash;
        chk.required_object_ids = {"part_A", "fixture_B", "clamp_C"};
        orch.SetVerifiedWorldPolicy(SceneRequirement::REQUIRED_VERIFIED_WORLD, scoped_h, chk);
        // Clobber caller strings and release caller handle immediately.
        tmp_wid.assign(tmp_wid.size(), 'X');
        tmp_wsha.assign(tmp_wsha.size(), 'Y');
        tmp_ssha.assign(tmp_ssha.size(), 'Z');
        tmp_ghash.assign(tmp_ghash.size(), 'W');
        scoped_h.reset();
    }
    EXPECT_EQ(orch.GetSceneRequirement(), SceneRequirement::REQUIRED_VERIFIED_WORLD);
    EXPECT_GT(orch.WorldPolicyGeneration(), gen0);
    ASSERT_NE(orch.VerifiedWorld(), nullptr);
    EXPECT_EQ(orch.VerifiedWorld()->world_sha256, expected_sha);
    const auto eff_after_drop = orch.EffectiveWorldCheck();
    EXPECT_EQ(eff_after_drop.expected_world_id, "cell_b22_sim");
    EXPECT_EQ(eff_after_drop.expected_world_sha256, expected_sha);

    // Self-aliasing SetVerifiedWorldPolicy must preserve all string_view pins intact.
    const uint64_t gen1 = orch.WorldPolicyGeneration();
    orch.SetVerifiedWorldPolicy(orch.GetSceneRequirement(), orch.VerifiedWorld(), orch.EffectiveWorldCheck());
    EXPECT_EQ(orch.WorldPolicyGeneration(), gen1 + 1ULL);
    EXPECT_EQ(orch.EffectiveWorldCheck().expected_world_id, "cell_b22_sim");
    EXPECT_EQ(orch.EffectiveWorldCheck().expected_world_sha256, expected_sha);

    // 2. Policy MUST survive ResetProgram(), LoadAndSelectProgram(), and legacy SetSceneAndZones(nullptr / unverified).
    ValidatedSceneView empty_legacy{};
    empty_legacy.valid = true;
    empty_legacy.ts_ns = 1000ULL;
    empty_legacy.scene_revision = 99ULL;
    orch.SetSceneAndZones(nullptr, 0ULL, nullptr);
    orch.SetSceneAndZones(&empty_legacy, 1000ULL, nullptr);
    orch.ResetProgram();
    EXPECT_EQ(orch.GetSceneRequirement(), SceneRequirement::REQUIRED_VERIFIED_WORLD);
    ASSERT_NE(orch.VerifiedWorld(), nullptr);

    // Multi-burst program: Burst 1 -> WAIT_SEC(0.05s) -> Burst 2.
    BurstProgramIr ir_2b{};
    ir_2b.program_id = "sh06_2b";
    ir_2b.blocks.resize(3u);
    ir_2b.blocks[0].kind = IrBlockKind::MOTION_BURST;
    ir_2b.blocks[0].span.line_no = 10u;
    ir_2b.blocks[0].motion_segments = {MakeCartLin({p0[0] + 6.0, p0[1], p0[2]}, rpy0, 10u, "b1")};
    ir_2b.blocks[1].kind = IrBlockKind::IO_SYNC_BARRIER;
    ir_2b.blocks[1].span.line_no = 11u;
    ir_2b.blocks[1].io_sync.op = IoSyncOpKind::WAIT_SEC;
    ir_2b.blocks[1].io_sync.wait_sec = 0.05;
    ir_2b.blocks[2].kind = IrBlockKind::MOTION_BURST;
    ir_2b.blocks[2].span.line_no = 12u;
    ir_2b.blocks[2].motion_segments = {MakeCartLin({p0[0] + 12.0, p0[1], p0[2]}, rpy0, 12u, "b2")};

    ASSERT_EQ(orch.LoadAndSelectProgram(ir_2b, true), OrchestratorStatus::OK);
    ASSERT_EQ(orch.StartProgram(), OrchestratorStatus::OK);
    ASSERT_EQ(orch.RunUntilBlockedOrDone(10000ULL), OrchestratorStatus::OK);
    EXPECT_EQ(orch.Snapshot().state, OrchestratorState::COMPLETED);
    EXPECT_EQ(orch.GetSceneRequirement(), SceneRequirement::REQUIRED_VERIFIED_WORLD);

    // 3. Collision on Burst 2 ONLY MUST be caught by verified_world even after legacy SetSceneAndZones(nullptr) was called!
    BurstProgramIr ir_2b_hit{};
    ir_2b_hit.program_id = "sh06_2b_hit";
    ir_2b_hit.blocks.resize(3u);
    ir_2b_hit.blocks[0].kind = IrBlockKind::MOTION_BURST;
    ir_2b_hit.blocks[0].span.line_no = 10u;
    ir_2b_hit.blocks[0].motion_segments = {MakeCartLin({p0[0] + 4.0, p0[1], p0[2]}, rpy0, 10u, "b1")};
    ir_2b_hit.blocks[1].kind = IrBlockKind::IO_SYNC_BARRIER;
    ir_2b_hit.blocks[1].span.line_no = 11u;
    ir_2b_hit.blocks[1].io_sync.op = IoSyncOpKind::WAIT_SEC;
    ir_2b_hit.blocks[1].io_sync.wait_sec = 0.02;
    ir_2b_hit.blocks[2].kind = IrBlockKind::MOTION_BURST;
    ir_2b_hit.blocks[2].span.line_no = 12u;
    ir_2b_hit.blocks[2].motion_segments = {MakeCartLin({p0[0] + 4.0, p0[1] + 45.0, p0[2]}, rpy0, 12u, "b2")};

    auto doc_hit_b2 = LoadB22Doc();
    // Place clamp at +Y (+45mm off the Y=0 arm plane, half_extent 4mm): Burst 1 stays on Y=0 (clearance 41mm > 26mm CLEAR); Burst 2 hits it!
    doc_hit_b2["snapshot"]["obstacles"][2]["center_mm"] = {p0[0] + 4.0, p0[1] + 45.0, p0[2]};
    doc_hit_b2["snapshot"]["obstacles"][2]["half_extents_mm"] = {4.0, 4.0, 4.0};
    auto h_hit_b2 = BuildWorldOrFail(doc_hit_b2, true, kCapNs);
    ASSERT_EQ(runner.SetOperationMode(OperationMode::MANUAL_T1), MotionStatus::OK);
    ASSERT_EQ(runner.StartHoming(), MotionStatus::OK);
    ASSERT_EQ(runner.RunUntilSettled(), MotionStatus::OK);
    ASSERT_EQ(runner.SetOperationMode(OperationMode::AUTO), MotionStatus::OK);
    orch.SetVerifiedWorldPolicy(SceneRequirement::REQUIRED_VERIFIED_WORLD, h_hit_b2, MakePinnedCheck(*h_hit_b2));
    orch.SetSceneAndZones(nullptr, 0ULL, nullptr);
    ASSERT_EQ(orch.LoadAndSelectProgram(ir_2b_hit, true), OrchestratorStatus::OK);
    ASSERT_EQ(orch.StartProgram(), OrchestratorStatus::OK);  // Burst 1 is clear and starts cleanly!
    EXPECT_EQ(orch.RunUntilBlockedOrDone(10000ULL), OrchestratorStatus::PREFLIGHT_REJECTED);  // Burst 2 rejects!
    EXPECT_EQ(orch.Snapshot().state, OrchestratorState::FAULTED);
    EXPECT_EQ(orch.LastPreflight().failed_stage, BurstPreflightStage::P4_COLLISION);
    EXPECT_EQ(orch.LastPreflight().offending_span.line_no, 12u);

    // 4. Non-motion-first program (SET_OUT before MOTION_BURST) MUST reject upfront BEFORE SET_OUT executes!
    BurstProgramIr ir_io_first{};
    ir_io_first.program_id = "sh06_io_first";
    ir_io_first.blocks.resize(2u);
    ir_io_first.blocks[0].kind = IrBlockKind::IO_SYNC_BARRIER;
    ir_io_first.blocks[0].span.line_no = 21u;
    ir_io_first.blocks[0].io_sync.op = IoSyncOpKind::SET_OUT;
    ir_io_first.blocks[0].io_sync.pin = 7u;
    ir_io_first.blocks[0].io_sync.val = true;
    ir_io_first.blocks[1].kind = IrBlockKind::MOTION_BURST;
    ir_io_first.blocks[1].span.line_no = 22u;
    ir_io_first.blocks[1].motion_segments = {MakeCartLin({p0[0] + 6.0, p0[1], p0[2]}, rpy0, 22u, "b_io")};

    orch.SetVerifiedWorldPolicy(SceneRequirement::REQUIRED_VERIFIED_WORLD, nullptr, {});
    orch.SetSceneAndZones(&empty_legacy, 1000ULL, nullptr);  // Must NOT promote legacy scene!
    const auto q_before_null = runner.CurrentAllJointPositions();
    ASSERT_EQ(orch.LoadAndSelectProgram(ir_io_first, true), OrchestratorStatus::OK);
    EXPECT_EQ(orch.StartProgram(), OrchestratorStatus::PREFLIGHT_REJECTED);
    EXPECT_EQ(orch.LastPreflight().failed_stage, BurstPreflightStage::WORLD_VALIDATION);
    EXPECT_EQ(orch.LastPreflight().world_status, TeachingWorldStatus::WORLD_REQUIRED);
    EXPECT_EQ(orch.DigitalOutMask64(), 0ULL);
    EXPECT_DOUBLE_EQ(MaxJointDiff(q_before_null, runner.CurrentAllJointPositions()), 0.0);

    // Corrupt SceneRequirement enum and LEGACY_OPTIONAL + non-null world both reject upfront with INVALID_SCENE_REQUIREMENT!
    auto h_ok = BuildWorldOrFail(LoadB22Doc(), true, kCapNs);
    orch.SetVerifiedWorldPolicy(static_cast<SceneRequirement>(99), h_ok, MakePinnedCheck(*h_ok));
    ASSERT_EQ(orch.LoadAndSelectProgram(ir_io_first, true), OrchestratorStatus::OK);
    EXPECT_EQ(orch.StartProgram(), OrchestratorStatus::PREFLIGHT_REJECTED);
    EXPECT_EQ(orch.LastPreflight().status, BurstPreflightStatus::INVALID_CONFIG);
    EXPECT_EQ(orch.LastPreflight().diagnostic_code, "INVALID_SCENE_REQUIREMENT");
    EXPECT_EQ(orch.DigitalOutMask64(), 0ULL);

    orch.SetVerifiedWorldPolicy(SceneRequirement::LEGACY_OPTIONAL, h_ok, MakePinnedCheck(*h_ok));
    ASSERT_EQ(orch.LoadAndSelectProgram(ir_io_first, true), OrchestratorStatus::OK);
    EXPECT_EQ(orch.StartProgram(), OrchestratorStatus::PREFLIGHT_REJECTED);
    EXPECT_EQ(orch.LastPreflight().diagnostic_code, "INVALID_SCENE_REQUIREMENT");
    EXPECT_EQ(orch.DigitalOutMask64(), 0ULL);

    // 5. Clock-domain separation across WAIT_SEC & PAUSE/RESUME:
    //    (a) MONOTONIC belief world expires during WAIT_SEC -> Burst 2 rejects WORLD_STALE with 0 motion on Burst 2!
    auto h_belief = BuildWorldOrFail(MakeBeliefWorldDoc(42ULL, 7ULL, kCapNs), false, kCapNs);
    auto b_chk = MakePinnedCheck(*h_belief, false, kCapNs + 10000000ULL, 120000000ULL);  // 10ms old, max 120ms
    ASSERT_EQ(runner.SetOperationMode(OperationMode::MANUAL_T1), MotionStatus::OK);
    ASSERT_EQ(runner.StartHoming(), MotionStatus::OK);
    ASSERT_EQ(runner.RunUntilSettled(), MotionStatus::OK);
    ASSERT_EQ(runner.SetOperationMode(OperationMode::AUTO), MotionStatus::OK);
    BurstProgramIr ir_wait_expire = ir_2b;
    ir_wait_expire.blocks[1].io_sync.wait_sec = 0.25;  // 250ms wait > 120ms max_age_ns!
    orch.SetVerifiedWorldPolicy(SceneRequirement::REQUIRED_VERIFIED_WORLD, h_belief, b_chk);
    ASSERT_EQ(orch.LoadAndSelectProgram(ir_wait_expire, true), OrchestratorStatus::OK);
    ASSERT_EQ(orch.StartProgram(), OrchestratorStatus::OK);
    EXPECT_EQ(orch.RunUntilBlockedOrDone(10000ULL), OrchestratorStatus::PREFLIGHT_REJECTED);
    EXPECT_EQ(orch.Snapshot().state, OrchestratorState::FAULTED);
    EXPECT_EQ(orch.LastPreflight().failed_stage, BurstPreflightStage::WORLD_VALIDATION);
    EXPECT_EQ(orch.LastPreflight().world_status, TeachingWorldStatus::WORLD_STALE);

    //    (b) MONOTONIC belief world expires during PAUSE -> IpcResumeJob rejects WORLD_STALE BEFORE resuming saved_burst_samples_!
    ASSERT_EQ(runner.SetOperationMode(OperationMode::MANUAL_T1), MotionStatus::OK);
    ASSERT_EQ(runner.StartHoming(), MotionStatus::OK);
    ASSERT_EQ(runner.RunUntilSettled(), MotionStatus::OK);
    ASSERT_EQ(runner.SetOperationMode(OperationMode::AUTO), MotionStatus::OK);
    auto b_chk_pause = MakePinnedCheck(*h_belief, false, kCapNs + 10000000ULL, 40000000ULL);  // 40ms max_age
    BurstProgramIr ir_long{};
    ir_long.program_id = "sh06_pause_resume";
    ir_long.blocks.resize(1u);
    ir_long.blocks[0].kind = IrBlockKind::MOTION_BURST;
    ir_long.blocks[0].span.line_no = 30u;
    ir_long.blocks[0].motion_segments = {MakeCartLin({p0[0] + 14.0, p0[1], p0[2]}, rpy0, 30u, "b_long", 40.0)};
    orch.SetVerifiedWorldPolicy(SceneRequirement::REQUIRED_VERIFIED_WORLD, h_belief, b_chk_pause);
    ASSERT_EQ(orch.LoadAndSelectProgram(ir_long, true), OrchestratorStatus::OK);
    ASSERT_EQ(orch.StartProgram(), OrchestratorStatus::OK);
    for (int k = 0; k < 25; ++k) ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK);
    ASSERT_EQ(orch.IpcPauseJob(), OrchestratorStatus::OK);
    for (int k = 0; k < 120 && orch.Snapshot().state != OrchestratorState::PAUSED; ++k) {
        ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK);
    }
    ASSERT_EQ(orch.Snapshot().state, OrchestratorState::PAUSED);
    // Advance runner clock past max_age_ns while paused.
    for (int k = 0; k < 60; ++k) (void)runner.StepCycle();
    const auto q_paused = runner.CurrentAllJointPositions();
    EXPECT_EQ(orch.IpcResumeJob(), OrchestratorStatus::PREFLIGHT_REJECTED);
    EXPECT_EQ(orch.LastPreflight().failed_stage, BurstPreflightStage::WORLD_VALIDATION);
    EXPECT_EQ(orch.LastPreflight().world_status, TeachingWorldStatus::WORLD_STALE);
    EXPECT_DOUBLE_EQ(MaxJointDiff(q_paused, runner.CurrentAllJointPositions()), 0.0);

    //    (c) SIMULATION world does NOT expire across long WAIT_SEC + PAUSE/RESUME!
    ASSERT_EQ(runner.SetOperationMode(OperationMode::MANUAL_T1), MotionStatus::OK);
    ASSERT_EQ(runner.StartHoming(), MotionStatus::OK);
    ASSERT_EQ(runner.RunUntilSettled(), MotionStatus::OK);
    ASSERT_EQ(runner.SetOperationMode(OperationMode::AUTO), MotionStatus::OK);
    auto sim_chk_age = MakePinnedCheck(*h_ok, true, kCapNs + 36000000000000ULL, 1000000ULL);  // +10h old, 1ms max_age -> SIM never expires!
    orch.SetVerifiedWorldPolicy(SceneRequirement::REQUIRED_VERIFIED_WORLD, h_ok, sim_chk_age);
    ASSERT_EQ(orch.LoadAndSelectProgram(ir_long, true), OrchestratorStatus::OK);
    ASSERT_EQ(orch.StartProgram(), OrchestratorStatus::OK);
    for (int k = 0; k < 25; ++k) ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK);
    ASSERT_EQ(orch.IpcPauseJob(), OrchestratorStatus::OK);
    for (int k = 0; k < 120 && orch.Snapshot().state != OrchestratorState::PAUSED; ++k) {
        ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK);
    }
    ASSERT_EQ(orch.Snapshot().state, OrchestratorState::PAUSED);
    for (int k = 0; k < 60; ++k) (void)runner.StepCycle();
    ASSERT_EQ(orch.IpcResumeJob(), OrchestratorStatus::OK);
    ASSERT_EQ(orch.RunUntilBlockedOrDone(10000ULL), OrchestratorStatus::OK);
    EXPECT_EQ(orch.Snapshot().state, OrchestratorState::COMPLETED);

    //    (d) ISR return bridge under REQUIRED_VERIFIED_WORLD with stale MONOTONIC belief rejects WORLD_STALE!
    ASSERT_EQ(runner.SetOperationMode(OperationMode::MANUAL_T1), MotionStatus::OK);
    ASSERT_EQ(runner.StartHoming(), MotionStatus::OK);
    ASSERT_EQ(runner.RunUntilSettled(), MotionStatus::OK);
    ASSERT_EQ(runner.SetOperationMode(OperationMode::AUTO), MotionStatus::OK);
    BurstProgramIr ir_isr{};
    ir_isr.program_id = "sh06_isr";
    ir_isr.blocks.resize(3u);
    ir_isr.blocks[0].kind = IrBlockKind::INTERRUPT_CONTROL;
    ir_isr.blocks[0].interrupt = {InterruptOpKind::DECL, 1u, 3u, true, "SUB_WAIT"};
    ir_isr.blocks[1].kind = IrBlockKind::INTERRUPT_CONTROL;
    ir_isr.blocks[1].interrupt = {InterruptOpKind::ON, 1u, 3u, true, "SUB_WAIT"};
    ir_isr.blocks[2].kind = IrBlockKind::MOTION_BURST;
    ir_isr.blocks[2].span.line_no = 40u;
    ir_isr.blocks[2].motion_segments = {MakeCartLin({p0[0] + 14.0, p0[1], p0[2]}, rpy0, 40u, "b_main", 35.0)};
    IsrSubroutineIr sub{};
    sub.name = "SUB_WAIT";
    sub.blocks.resize(2u);
    sub.blocks[0].kind = IrBlockKind::INTERRUPT_CONTROL;
    sub.blocks[0].interrupt.op = InterruptOpKind::BRAKE;
    sub.blocks[1].kind = IrBlockKind::IO_SYNC_BARRIER;
    sub.blocks[1].io_sync.op = IoSyncOpKind::WAIT_SEC;
    sub.blocks[1].io_sync.wait_sec = 0.08;  // 80ms inside ISR > 60ms belief max_age
    ir_isr.isr_subroutines.push_back(std::move(sub));
    orch.SetDigitalInMask64(0ULL);
    orch.SetVerifiedWorldPolicy(SceneRequirement::REQUIRED_VERIFIED_WORLD, h_belief,
                                MakePinnedCheck(*h_belief, false, kCapNs + 5000000ULL, 60000000ULL));
    ASSERT_EQ(orch.LoadAndSelectProgram(ir_isr, true), OrchestratorStatus::OK);
    ASSERT_EQ(orch.StartProgram(), OrchestratorStatus::OK);
    for (int k = 0; k < 20; ++k) ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK);
    orch.SetDigitalInMask64(1ULL << 2);  // Trigger pin 3 rising edge
    EXPECT_EQ(orch.RunUntilBlockedOrDone(10000ULL), OrchestratorStatus::PREFLIGHT_REJECTED);
    EXPECT_EQ(orch.LastPreflight().failed_stage, BurstPreflightStage::WORLD_VALIDATION);
    EXPECT_EQ(orch.LastPreflight().world_status, TeachingWorldStatus::WORLD_STALE);

    //    (e) Non-empty PrepareReturnBridge (ISR moves away from $POS_RET):
    //        (i) clear SIM return bridge completes; (ii) obstacle on return bridge rejects at PrepareReturnBridge (P4_COLLISION);
    //        (iii) MONOTONIC belief expiring DURING return bridge rejects WORLD_STALE at bridge completion (before seam resume)!
    auto make_isr_move_ir = [&](const std::vector<MotionSegmentIr>& isr_segs) {
        BurstProgramIr ir{};
        ir.program_id = "sh06_isr_bridge";
        ir.blocks.resize(3u);
        ir.blocks[0].kind = IrBlockKind::INTERRUPT_CONTROL;
        ir.blocks[0].interrupt = {InterruptOpKind::DECL, 1u, 3u, true, "SUB_MOVE"};
        ir.blocks[1].kind = IrBlockKind::INTERRUPT_CONTROL;
        ir.blocks[1].interrupt = {InterruptOpKind::ON, 1u, 3u, true, "SUB_MOVE"};
        ir.blocks[2].kind = IrBlockKind::MOTION_BURST;
        ir.blocks[2].span.line_no = 50u;
        ir.blocks[2].motion_segments = {MakeCartLin({p0[0] + 14.0, p0[1], p0[2]}, rpy0, 50u, "b_main", 35.0)};
        IsrSubroutineIr sm{};
        sm.name = "SUB_MOVE";
        sm.blocks.resize(2u);
        sm.blocks[0].kind = IrBlockKind::INTERRUPT_CONTROL;
        sm.blocks[0].interrupt.op = InterruptOpKind::BRAKE;
        sm.blocks[1].kind = IrBlockKind::MOTION_BURST;
        sm.blocks[1].span.line_no = 51u;
        sm.blocks[1].motion_segments = isr_segs;
        ir.isr_subroutines.push_back(std::move(sm));
        return ir;
    };
    const auto ir_bridge_clear = make_isr_move_ir({MakeCartLin({p0[0], p0[1] - 40.0, p0[2]}, rpy0, 51u, "isr_away", 60.0)});
    uint64_t dur_to_bridge_start_ns = 0ULL;
    uint64_t dur_bridge_span_ns = 0ULL;
    {
        ASSERT_EQ(runner.SetOperationMode(OperationMode::MANUAL_T1), MotionStatus::OK);
        ASSERT_EQ(runner.StartHoming(), MotionStatus::OK);
        ASSERT_EQ(runner.RunUntilSettled(), MotionStatus::OK);
        ASSERT_EQ(runner.SetOperationMode(OperationMode::AUTO), MotionStatus::OK);
        orch.SetDigitalInMask64(0ULL);
        orch.SetVerifiedWorldPolicy(SceneRequirement::REQUIRED_VERIFIED_WORLD, h_ok, MakePinnedCheck(*h_ok));
        ASSERT_EQ(orch.LoadAndSelectProgram(ir_bridge_clear, true), OrchestratorStatus::OK);
        const uint64_t t_start = runner.CurrentTimeNs();
        ASSERT_EQ(orch.StartProgram(), OrchestratorStatus::OK);
        for (int k = 0; k < 20; ++k) ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK);
        orch.SetDigitalInMask64(1ULL << 2);
        bool saw_isr = false;
        uint64_t t_bridge_start = 0ULL;
        for (int k = 0; k < 10000 && orch.Snapshot().state != OrchestratorState::COMPLETED; ++k) {
            ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK);
            const auto st_now = orch.Snapshot().state;
            if (st_now == OrchestratorState::ISR_ACTIVE) saw_isr = true;
            if (saw_isr && t_bridge_start == 0ULL && st_now == OrchestratorState::RUNNING_BURST) {
                t_bridge_start = runner.CurrentTimeNs();
            }
        }
        EXPECT_TRUE(saw_isr);
        ASSERT_GT(t_bridge_start, t_start);
        EXPECT_EQ(orch.Snapshot().state, OrchestratorState::COMPLETED);
        dur_to_bridge_start_ns = t_bridge_start - t_start;
        dur_bridge_span_ns = runner.CurrentTimeNs() - t_bridge_start;
        EXPECT_GT(dur_bridge_span_ns, 100000000ULL) << "Expected non-trivial return bridge duration";
    }
    {
        // (ii) ISR arcs BELOW an obstacle at Y=-50mm (-Z 100mm -> -Y 100mm -> +Z 100mm), then direct return bridge at Z=p0[2] hits it!
        const auto ir_bridge_hit = make_isr_move_ir({
            MakeCartLin({p0[0], p0[1], p0[2] - 100.0}, rpy0, 51u, "isr_dn", 120.0),
            MakeCartLin({p0[0], p0[1] - 100.0, p0[2] - 100.0}, rpy0, 52u, "isr_over", 120.0),
            MakeCartLin({p0[0], p0[1] - 100.0, p0[2]}, rpy0, 53u, "isr_up", 120.0)});
        auto doc_br_hit = LoadB22Doc();
        doc_br_hit["snapshot"]["obstacles"][2]["center_mm"] = {p0[0], p0[1] - 50.0, p0[2]};
        doc_br_hit["snapshot"]["obstacles"][2]["half_extents_mm"] = {5.0, 5.0, 5.0};
        auto h_br_hit = BuildWorldOrFail(doc_br_hit, true, kCapNs);
        ASSERT_EQ(runner.SetOperationMode(OperationMode::MANUAL_T1), MotionStatus::OK);
        ASSERT_EQ(runner.StartHoming(), MotionStatus::OK);
        ASSERT_EQ(runner.RunUntilSettled(), MotionStatus::OK);
        ASSERT_EQ(runner.SetOperationMode(OperationMode::AUTO), MotionStatus::OK);
        orch.SetDigitalInMask64(0ULL);
        orch.SetVerifiedWorldPolicy(SceneRequirement::REQUIRED_VERIFIED_WORLD, h_br_hit, MakePinnedCheck(*h_br_hit));
        ASSERT_EQ(orch.LoadAndSelectProgram(ir_bridge_hit, true), OrchestratorStatus::OK);
        ASSERT_EQ(orch.StartProgram(), OrchestratorStatus::OK);
        for (int k = 0; k < 20; ++k) ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK);
        orch.SetDigitalInMask64(1ULL << 2);
        EXPECT_EQ(orch.RunUntilBlockedOrDone(15000ULL), OrchestratorStatus::PREFLIGHT_REJECTED);
        EXPECT_EQ(orch.Snapshot().state, OrchestratorState::FAULTED);
        EXPECT_EQ(orch.Snapshot().fault_code, "RETURN_BCO_REJECTED");
        EXPECT_EQ(orch.LastPreflight().failed_stage, BurstPreflightStage::P4_COLLISION);
    }
    {
        // (iii) MONOTONIC belief world is still fresh when PrepareReturnBridge launches, then expires DURING the return bridge!
        ASSERT_EQ(runner.SetOperationMode(OperationMode::MANUAL_T1), MotionStatus::OK);
        ASSERT_EQ(runner.StartHoming(), MotionStatus::OK);
        ASSERT_EQ(runner.RunUntilSettled(), MotionStatus::OK);
        ASSERT_EQ(runner.SetOperationMode(OperationMode::AUTO), MotionStatus::OK);
        orch.SetDigitalInMask64(0ULL);
        const uint64_t bridge_mid_max_age = dur_to_bridge_start_ns + 50000000ULL;  // Fresh at ISR exit, stale before bridge ends!
        orch.SetVerifiedWorldPolicy(SceneRequirement::REQUIRED_VERIFIED_WORLD, h_belief,
                                    MakePinnedCheck(*h_belief, false, kCapNs + 5000000ULL, bridge_mid_max_age));
        ASSERT_EQ(orch.LoadAndSelectProgram(ir_bridge_clear, true), OrchestratorStatus::OK);
        ASSERT_EQ(orch.StartProgram(), OrchestratorStatus::OK);
        for (int k = 0; k < 20; ++k) ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK);
        orch.SetDigitalInMask64(1ULL << 2);
        bool entered_bridge = false;
        bool saw_isr = false;
        OrchestratorStatus final_st = OrchestratorStatus::OK;
        for (int k = 0; k < 15000; ++k) {
            final_st = orch.StepTick1ms();
            if (final_st != OrchestratorStatus::OK) break;
            const auto st_now = orch.Snapshot().state;
            if (st_now == OrchestratorState::ISR_ACTIVE) saw_isr = true;
            if (saw_isr && st_now == OrchestratorState::RUNNING_BURST) entered_bridge = true;
            if (st_now == OrchestratorState::COMPLETED || st_now == OrchestratorState::FAULTED) break;
        }
        EXPECT_TRUE(entered_bridge) << "Return bridge should start while belief is still fresh";
        EXPECT_EQ(final_st, OrchestratorStatus::PREFLIGHT_REJECTED);
        EXPECT_EQ(orch.Snapshot().state, OrchestratorState::FAULTED);
        EXPECT_EQ(orch.LastPreflight().failed_stage, BurstPreflightStage::WORLD_VALIDATION);
        EXPECT_EQ(orch.LastPreflight().world_status, TeachingWorldStatus::WORLD_STALE);
    }

    //    (f) WAIT_SEC -> SET_OUT (no trailing MOTION_BURST): MONOTONIC belief expires during WAIT_SEC -> 0 I/O!
    {
        BurstProgramIr ir_wait_io{};
        ir_wait_io.program_id = "sh06_wait_io";
        ir_wait_io.blocks.resize(2u);
        ir_wait_io.blocks[0].kind = IrBlockKind::IO_SYNC_BARRIER;
        ir_wait_io.blocks[0].span.line_no = 60u;
        ir_wait_io.blocks[0].io_sync.op = IoSyncOpKind::WAIT_SEC;
        ir_wait_io.blocks[0].io_sync.wait_sec = 0.10;
        ir_wait_io.blocks[1].kind = IrBlockKind::IO_SYNC_BARRIER;
        ir_wait_io.blocks[1].span.line_no = 61u;
        ir_wait_io.blocks[1].io_sync.op = IoSyncOpKind::SET_OUT;
        ir_wait_io.blocks[1].io_sync.pin = 5u;
        ir_wait_io.blocks[1].io_sync.val = true;
        orch.SetVerifiedWorldPolicy(SceneRequirement::REQUIRED_VERIFIED_WORLD, h_belief,
                                    MakePinnedCheck(*h_belief, false, kCapNs + 5000000ULL, 40000000ULL));
        ASSERT_EQ(orch.LoadAndSelectProgram(ir_wait_io, true), OrchestratorStatus::OK);
        ASSERT_EQ(orch.StartProgram(), OrchestratorStatus::OK);
        EXPECT_EQ(orch.RunUntilBlockedOrDone(5000ULL), OrchestratorStatus::PREFLIGHT_REJECTED);
        EXPECT_EQ(orch.LastPreflight().failed_stage, BurstPreflightStage::WORLD_VALIDATION);
        EXPECT_EQ(orch.LastPreflight().world_status, TeachingWorldStatus::WORLD_STALE);
        EXPECT_EQ(orch.DigitalOutMask64(), 0ULL);
    }

    //    (g) Mid-PAUSED policy mutation (drop to LEGACY or swap to rev 43) MUST fail closed on IpcResumeJob with 0 motion!
    auto doc43_orch = LoadB22Doc();
    doc43_orch["revision"] = 43ULL;
    doc43_orch["snapshot"]["scene_revision"] = 43ULL;
    auto h_rev43 = BuildWorldOrFail(doc43_orch, true, kCapNs);
    for (int pm = 0; pm < 2; ++pm) {
        ASSERT_EQ(runner.SetOperationMode(OperationMode::MANUAL_T1), MotionStatus::OK);
        ASSERT_EQ(runner.StartHoming(), MotionStatus::OK);
        ASSERT_EQ(runner.RunUntilSettled(), MotionStatus::OK);
        ASSERT_EQ(runner.SetOperationMode(OperationMode::AUTO), MotionStatus::OK);
        orch.SetVerifiedWorldPolicy(SceneRequirement::REQUIRED_VERIFIED_WORLD, h_ok, MakePinnedCheck(*h_ok));
        ASSERT_EQ(orch.LoadAndSelectProgram(ir_long, true), OrchestratorStatus::OK);
        ASSERT_EQ(orch.StartProgram(), OrchestratorStatus::OK);
        for (int k = 0; k < 25; ++k) ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK);
        ASSERT_EQ(orch.IpcPauseJob(), OrchestratorStatus::OK);
        for (int k = 0; k < 120 && orch.Snapshot().state != OrchestratorState::PAUSED; ++k) {
            ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK);
        }
        ASSERT_EQ(orch.Snapshot().state, OrchestratorState::PAUSED);
        if (pm == 0) orch.ClearVerifiedWorldPolicy();
        else orch.SetVerifiedWorldPolicy(SceneRequirement::REQUIRED_VERIFIED_WORLD, h_rev43, MakePinnedCheck(*h_rev43));
        const auto q_p = runner.CurrentAllJointPositions();
        EXPECT_EQ(orch.IpcResumeJob(), OrchestratorStatus::PREFLIGHT_REJECTED) << "pm=" << pm;
        EXPECT_EQ(orch.LastPreflight().failed_stage, BurstPreflightStage::WORLD_VALIDATION);
        EXPECT_EQ(orch.LastPreflight().diagnostic_code, pm == 0 ? "WORLD_POLICY_DROPPED" : "WORLD_REVISION_MISMATCH");
        EXPECT_DOUBLE_EQ(MaxJointDiff(q_p, runner.CurrentAllJointPositions()), 0.0);
    }

    //    (h) Aliased scene_ cleared safely on SetVerifiedWorldPolicy replacement & ClearVerifiedWorldPolicy (no UAF)!
    {
        auto h_local = BuildWorldOrFail(LoadB22Doc(), true, kCapNs);
        orch.SetVerifiedWorldPolicy(SceneRequirement::REQUIRED_VERIFIED_WORLD, h_local, MakePinnedCheck(*h_local));
        orch.SetSceneAndZones(&h_local->collision_view, kCapNs, nullptr);
        orch.SetVerifiedWorldPolicy(SceneRequirement::REQUIRED_VERIFIED_WORLD, h_ok, MakePinnedCheck(*h_ok));
        h_local.reset();
        orch.ClearVerifiedWorldPolicy();
        ASSERT_EQ(runner.SetOperationMode(OperationMode::MANUAL_T1), MotionStatus::OK);
        ASSERT_EQ(runner.StartHoming(), MotionStatus::OK);
        ASSERT_EQ(runner.RunUntilSettled(), MotionStatus::OK);
        ASSERT_EQ(runner.SetOperationMode(OperationMode::AUTO), MotionStatus::OK);
        ASSERT_EQ(orch.LoadAndSelectProgram(ir_2b, true), OrchestratorStatus::OK);
        ASSERT_EQ(orch.StartProgram(), OrchestratorStatus::OK);
        ASSERT_EQ(orch.RunUntilBlockedOrDone(10000ULL), OrchestratorStatus::OK);
        EXPECT_EQ(orch.Snapshot().state, OrchestratorState::COMPLETED);
    }

    // 6. Explicit ClearVerifiedWorldPolicy returns cleanly to LEGACY_OPTIONAL.
    orch.ClearVerifiedWorldPolicy();
    EXPECT_EQ(orch.GetSceneRequirement(), SceneRequirement::LEGACY_OPTIONAL);
    EXPECT_EQ(orch.VerifiedWorld(), nullptr);
}

TEST(TeachingScenePropagationR3, UnitBoundedAutonomyGateEngineHardenedPropagationAndMidCycleGuard) {
    GateRig rig("sh06_gate");
    BoundedAutonomyGateEngine eng;

    // 1. Happy path: REQUIRED_VERIFIED_WORLD on orchestrator with ctx.optional_scene == nullptr -> OK across all 8 gates!
    uint64_t pass0_dur_ns = 0ULL;
    rig.orch.SetVerifiedWorldPolicy(SceneRequirement::REQUIRED_VERIFIED_WORLD, rig.sim_world, MakePinnedCheck(*rig.sim_world));
    {
        const uint64_t t_before = rig.runner.CurrentTimeNs();
        auto ctx = rig.MakeCtx();
        ctx.optional_scene = nullptr;
        ctx.scene_now_ns = 0ULL;
        AutonomyCycleReport rep{};
        ASSERT_EQ(eng.ExecuteApprovedCycle(ctx, rep), AutonomyCycleStatus::OK) << rep.detail;
        pass0_dur_ns = rig.runner.CurrentTimeNs() - t_before;
        for (int g = 0; g < 8; ++g) EXPECT_EQ(rep.gates[static_cast<std::size_t>(g)], GateCheckVerdict::PASS);
        EXPECT_TRUE(rep.motion_started);
        EXPECT_EQ(rig.orch.GetSceneRequirement(), SceneRequirement::REQUIRED_VERIFIED_WORLD);
        EXPECT_EQ(rig.orch.VerifiedWorld().get(), rig.sim_world.get());
    }

    // 2. Collision obstacle ONLY inside verified_world (ctx.optional_scene == nullptr) -> caught at G5 with 0 motion!
    {
        auto bad_doc = LoadB22Doc();
        bad_doc["snapshot"]["obstacles"][2]["center_mm"] = {rig.home_xyz[0] + 10.0, rig.home_xyz[1], rig.home_xyz[2]};
        bad_doc["snapshot"]["obstacles"][2]["half_extents_mm"] = {8.0, 8.0, 8.0};
        auto hit_world = BuildWorldOrFail(bad_doc, true, kCapNs);
        rig.orch.SetVerifiedWorldPolicy(SceneRequirement::REQUIRED_VERIFIED_WORLD, hit_world, MakePinnedCheck(*hit_world));
        const auto q0 = rig.runner.CurrentAllJointPositions();
        auto ctx = rig.MakeCtx();
        ctx.optional_scene = nullptr;
        AutonomyCycleReport rep{};
        EXPECT_EQ(eng.ExecuteApprovedCycle(ctx, rep), AutonomyCycleStatus::LIVE_PREFLIGHT_BLOCKED);
        EXPECT_EQ(rep.gates[4], GateCheckVerdict::FAIL);
        EXPECT_NE(rep.detail.find("COLLISION_REJECTED"), std::string::npos) << rep.detail;
        EXPECT_FALSE(rep.motion_started);
        EXPECT_DOUBLE_EQ(MaxJointDiff(q0, rig.runner.CurrentAllJointPositions()), 0.0);
    }

    // 3. Missing / corrupt / conflicting / tampered verified world MUST fail BEFORE perception_cb is invoked (0 perception calls, 0 motion)!
    {
        int perc_calls = 0;
        const auto q0 = rig.runner.CurrentAllJointPositions();
        rig.orch.SetVerifiedWorldPolicy(SceneRequirement::REQUIRED_VERIFIED_WORLD, nullptr, {});
        auto ctx = rig.MakeCtx();
        ctx.perception_cb = [&](uint32_t) { ++perc_calls; return rig.GoodObs(); };
        AutonomyCycleReport rep{};
        EXPECT_EQ(eng.ExecuteApprovedCycle(ctx, rep), AutonomyCycleStatus::LIVE_PREFLIGHT_BLOCKED);
        EXPECT_EQ(rep.gates[4], GateCheckVerdict::FAIL);
        EXPECT_EQ(perc_calls, 0);
        EXPECT_NE(rep.detail.find("WORLD_REQUIRED"), std::string::npos) << rep.detail;
        EXPECT_FALSE(rep.motion_started);
        EXPECT_DOUBLE_EQ(MaxJointDiff(q0, rig.runner.CurrentAllJointPositions()), 0.0);
    }
    {
        int perc_calls = 0;
        rig.orch.SetVerifiedWorldPolicy(SceneRequirement::REQUIRED_VERIFIED_WORLD, rig.sim_world, MakePinnedCheck(*rig.sim_world));
        ValidatedSceneView rogue_scene = rig.sim_world->collision_view;
        auto ctx = rig.MakeCtx();
        ctx.optional_scene = &rogue_scene;  // Distinct pointer != &verified_world->collision_view!
        ctx.perception_cb = [&](uint32_t) { ++perc_calls; return rig.GoodObs(); };
        AutonomyCycleReport rep{};
        EXPECT_EQ(eng.ExecuteApprovedCycle(ctx, rep), AutonomyCycleStatus::LIVE_PREFLIGHT_BLOCKED);
        EXPECT_EQ(perc_calls, 0);
        EXPECT_NE(rep.detail.find("WORLD_GEOMETRY_MISMATCH"), std::string::npos) << rep.detail;
        EXPECT_FALSE(rep.motion_started);
    }
    {
        int perc_calls = 0;
        auto tampered = std::make_shared<TeachingWorldSnapshot>(*rig.sim_world);
        tampered->collision_view.obstacles_base[0].center_base_mm[0] += 500.0;  // Silent geometry tamper!
        TeachingWorldHandle th = tampered;
        rig.orch.SetVerifiedWorldPolicy(SceneRequirement::REQUIRED_VERIFIED_WORLD, th, MakePinnedCheck(*rig.sim_world));
        auto ctx = rig.MakeCtx();
        ctx.perception_cb = [&](uint32_t) { ++perc_calls; return rig.GoodObs(); };
        AutonomyCycleReport rep{};
        EXPECT_EQ(eng.ExecuteApprovedCycle(ctx, rep), AutonomyCycleStatus::LIVE_PREFLIGHT_BLOCKED);
        EXPECT_EQ(perc_calls, 0);
        EXPECT_NE(rep.detail.find("WORLD_GEOMETRY_MISMATCH"), std::string::npos) << rep.detail;
    }

    // 4. Mid-cycle policy drop & mid-cycle check weakening inside perception_cb MUST both fail closed at G5 (0 motion)!
    for (int mode = 0; mode < 2; ++mode) {
        rig.orch.SetVerifiedWorldPolicy(SceneRequirement::REQUIRED_VERIFIED_WORLD, rig.sim_world, MakePinnedCheck(*rig.sim_world));
        const auto q0 = rig.runner.CurrentAllJointPositions();
        auto ctx = rig.MakeCtx();
        ctx.perception_cb = [&](uint32_t) {
            if (mode == 0) {
                rig.orch.ClearVerifiedWorldPolicy();  // Attempted downgrade to LEGACY_OPTIONAL!
            } else {
                TeachingWorldRuntimeCheck weak{};  // Same handle, weakened check!
                weak.require_sim_phase1 = false;
                rig.orch.SetVerifiedWorldPolicy(SceneRequirement::REQUIRED_VERIFIED_WORLD, rig.sim_world, weak);
            }
            return rig.GoodObs();
        };
        AutonomyCycleReport rep{};
        EXPECT_EQ(eng.ExecuteApprovedCycle(ctx, rep), AutonomyCycleStatus::LIVE_PREFLIGHT_BLOCKED);
        EXPECT_EQ(rep.gates[4], GateCheckVerdict::FAIL);
        EXPECT_NE(rep.detail.find("WORLD_POLICY_DROPPED"), std::string::npos) << rep.detail;
        EXPECT_FALSE(rep.motion_started);
        EXPECT_DOUBLE_EQ(MaxJointDiff(q0, rig.runner.CurrentAllJointPositions()), 0.0);
    }

    // 5. Rework pass 1 expiry on MONOTONIC belief world vs non-expiry on SIMULATION world!
    {
        auto h_belief = BuildWorldOrFail(MakeBeliefWorldDoc(42ULL, 7ULL, kCapNs), false, kCapNs);
        // Give generous margin for Pass 0 (pass0_dur_ns + 100ms), then advance 200ms during post-weld bead inspection so Rework Pass 1 expires!
        const uint64_t max_age = pass0_dur_ns + 100000000ULL;
        rig.orch.SetVerifiedWorldPolicy(SceneRequirement::REQUIRED_VERIFIED_WORLD, h_belief,
                                        MakePinnedCheck(*h_belief, false, kCapNs + 10000000ULL, max_age));
        auto ctx = rig.MakeCtx();
        int qa_calls = 0;
        ctx.bead_qa_cb = [&](uint32_t) {
            ++qa_calls;
            for (int k = 0; k < 200; ++k) (void)rig.runner.StepCycle();
            return BeadInspectionResult{BeadQaVerdict::REWORK_ELIGIBLE, 0.3, 2.5, "C", "underfill"};
        };
        AutonomyCycleReport rep{};
        EXPECT_EQ(eng.ExecuteApprovedCycle(ctx, rep), AutonomyCycleStatus::LIVE_PREFLIGHT_BLOCKED);
        EXPECT_EQ(qa_calls, 1);
        EXPECT_EQ(rep.rework_passes_used, 1u);
        EXPECT_TRUE(rep.bead_reject_latched);
        EXPECT_NE(rep.detail.find("WORLD_STALE"), std::string::npos) << rep.detail;
        // Clear latch in T1
        ASSERT_EQ(eng.AcknowledgeBeadRejectInT1(OperationMode::MANUAL_T1, true, true, 1700000001000LL, &rig.logbook, &rig.ev_log, "clr1"),
                  AutonomyCycleStatus::OK);
    }
    {
        // Under SIMULATION world, rework pass 1 MUST NOT expire and completes OK!
        rig.orch.SetVerifiedWorldPolicy(SceneRequirement::REQUIRED_VERIFIED_WORLD, rig.sim_world,
                                        MakePinnedCheck(*rig.sim_world, true, kCapNs + 36000000000000ULL, 1000000ULL));
        auto ctx = rig.MakeCtx();
        ctx.bead_qa_cb = [](uint32_t pass_idx) {
            return (pass_idx == 0u) ? BeadInspectionResult{BeadQaVerdict::REWORK_ELIGIBLE, 0.3, 2.5, "C", "underfill"}
                                    : BeadInspectionResult{BeadQaVerdict::PASS_QUALITY, 0.1, 3.5, "B", "pass"};
        };
        AutonomyCycleReport rep{};
        ASSERT_EQ(eng.ExecuteApprovedCycle(ctx, rep), AutonomyCycleStatus::OK) << rep.detail;
        EXPECT_EQ(rep.rework_passes_used, 1u);
    }

    // 6. Legacy compatibility profile: LEGACY_OPTIONAL + null verified_world + optional_scene == nullptr still works.
    rig.orch.ClearVerifiedWorldPolicy();
    {
        auto ctx = rig.MakeCtx();
        ctx.optional_scene = nullptr;
        ctx.scene_now_ns = 0ULL;
        AutonomyCycleReport rep{};
        ASSERT_EQ(eng.ExecuteApprovedCycle(ctx, rep), AutonomyCycleStatus::OK) << rep.detail;
    }

    // 7. BLOCKER-1 (UAF) regression: hardened ExecuteApprovedCycle with local TeachingWorldHandle, then ClearVerifiedWorldPolicy()
    //    and drop handle -> subsequent direct legacy StartProgram() on orch (without SetSceneAndZones) MUST succeed with 0 UAF / 0 SCENE_STALE!
    {
        {
            auto local_w = BuildWorldOrFail(LoadB22Doc(), true, kCapNs);
            rig.orch.SetVerifiedWorldPolicy(SceneRequirement::REQUIRED_VERIFIED_WORLD, local_w, MakePinnedCheck(*local_w));
            auto ctx = rig.MakeCtx();
            ctx.optional_scene = nullptr;
            AutonomyCycleReport rep{};
            ASSERT_EQ(eng.ExecuteApprovedCycle(ctx, rep), AutonomyCycleStatus::OK) << rep.detail;
            EXPECT_TRUE(rep.motion_started);
            rig.orch.ClearVerifiedWorldPolicy();
            local_w.reset();  // Last ref dropped -> TeachingWorldSnapshot destroyed!
        }
        ASSERT_EQ(rig.runner.SetOperationMode(OperationMode::MANUAL_T1), MotionStatus::OK);
        ASSERT_EQ(rig.runner.StartHoming(), MotionStatus::OK);
        ASSERT_EQ(rig.runner.RunUntilSettled(), MotionStatus::OK);
        ASSERT_EQ(rig.runner.SetOperationMode(OperationMode::AUTO), MotionStatus::OK);
        BurstProgramIr ir_leg{};
        ir_leg.program_id = "sh06_uaf_leg";
        ir_leg.blocks.resize(1u);
        ir_leg.blocks[0].kind = IrBlockKind::MOTION_BURST;
        ir_leg.blocks[0].span.line_no = 1u;
        ir_leg.blocks[0].motion_segments = {MakeCartLin({rig.home_xyz[0] + 4.0, rig.home_xyz[1], rig.home_xyz[2]}, rig.home_rpy, 1u, "u1")};
        // Deliberately do NOT call rig.orch.SetSceneAndZones(...)!
        ASSERT_EQ(rig.orch.LoadAndSelectProgram(ir_leg, true), OrchestratorStatus::OK);
        ASSERT_EQ(rig.orch.StartProgram(), OrchestratorStatus::OK);
        ASSERT_EQ(rig.orch.RunUntilBlockedOrDone(10000ULL), OrchestratorStatus::OK);
        EXPECT_EQ(rig.orch.Snapshot().state, OrchestratorState::COMPLETED);
    }
}

TEST(TeachingScenePropagationR3, UnitAutonomyIpcModuleHardenedWorldSyncAndFourFieldAck) {
    IpcHarness h("sh06_ipc");
    h.RegisterAndFreeze("tpl_sh06");

    // 1. Capture verified-workcell-b22.json on ScanToWeldCoordinator -> hardened mode auto-activates!
    TeachingWorldValidationPolicy strict_pol{};
    strict_pol.require_sim_phase1 = true;
    strict_pol.require_fixture = true;
    strict_pol.require_clamp = true;
    strict_pol.required_object_ids = {"part_A", "fixture_B", "clamp_C"};
    ASSERT_EQ(h.cell->Scan()->CaptureVerifiedWorldSnapshot(ReadVerifiedWorkcellB22Json(), kCapNs, strict_pol),
              TeachingWorldStatus::OK);
    const auto vw = h.cell->Scan()->LastVerifiedWorldSnapshot();
    ASSERT_NE(vw, nullptr);

    // Hardened VERIFY & FREEZE on a freshly registered draft template (registered AFTER CaptureVerifiedWorldSnapshot):
    // (a) colliding verified workcell -> BOTH reject COLLISION_REJECTED (proves 64-corner sweep uses &active_world->collision_view!);
    // (b) missing-clamp workcell -> BOTH reject WORLD_REQUIRED_OBJECT_MISSING;
    // (c) caller-armed orch_hardened + nullptr -> BOTH reject WORLD_REQUIRED and preserve caller policy;
    // (d) valid verified workcell -> BOTH PASS!
    {
        const auto reg_vf = h.Dispatch("REGISTER_SKILL_TEMPLATE", {
            {"template_id", "tpl_hard_vf"}, {"skill_flow_json", h.sf_json}, {"workpiece_frame_id", "wp_b22"},
            {"allowed_pose_envelope", {{"dx_max_mm", 6.0}, {"dy_max_mm", 6.0}, {"dz_max_mm", 4.0},
                                       {"droll_max_deg", 2.0}, {"dpitch_max_deg", 2.0}, {"dyaw_max_deg", 3.0}}}});
        ASSERT_TRUE(reg_vf.value("ok", false)) << reg_vf.dump();

        // (a) Colliding verified workcell (clamp on seam path)
        auto col_doc = LoadB22Doc();
        col_doc["snapshot"]["obstacles"][2]["center_mm"] = {h.home_xyz[0] + 10.0, h.home_xyz[1], h.home_xyz[2]};
        col_doc["snapshot"]["obstacles"][2]["half_extents_mm"] = {8.0, 8.0, 8.0};
        ASSERT_EQ(h.cell->Scan()->CaptureVerifiedWorldSnapshot(col_doc.dump(), kCapNs, strict_pol), TeachingWorldStatus::OK);
        const auto ver_col = h.Dispatch("VERIFY_SKILL_TEMPLATE_ENVELOPE", {{"template_id", "tpl_hard_vf"}});
        EXPECT_FALSE(ver_col.value("ok", true)) << ver_col.dump();
        EXPECT_EQ(ver_col.value("detail", ""), "COLLISION_REJECTED");
        const auto frz_col = h.Dispatch("FREEZE_SKILL_TEMPLATE", {{"template_id", "tpl_hard_vf"}, {"preview_3d_confirmed", true}, {"operator_freeze_confirmed", true}});
        EXPECT_FALSE(frz_col.value("ok", true)) << frz_col.dump();
        EXPECT_EQ(frz_col.value("detail", ""), "COLLISION_REJECTED");

        // (b) Missing-clamp verified workcell
        auto no_clamp_doc = LoadB22Doc();
        no_clamp_doc["clamps"] = nlohmann::json::array();
        TeachingWorldValidationPolicy loose_pol{};
        loose_pol.require_sim_phase1 = true;
        ASSERT_EQ(h.cell->Scan()->CaptureVerifiedWorldSnapshot(no_clamp_doc.dump(), kCapNs, loose_pol), TeachingWorldStatus::OK);
        const auto ver_bad = h.Dispatch("VERIFY_SKILL_TEMPLATE_ENVELOPE", {{"template_id", "tpl_hard_vf"}});
        EXPECT_FALSE(ver_bad.value("ok", true));
        EXPECT_EQ(ver_bad.value("detail", ""), "WORLD_REQUIRED_OBJECT_MISSING");
        const auto frz_bad = h.Dispatch("FREEZE_SKILL_TEMPLATE", {{"template_id", "tpl_hard_vf"}, {"preview_3d_confirmed", true}, {"operator_freeze_confirmed", true}});
        EXPECT_FALSE(frz_bad.value("ok", true));
        EXPECT_EQ(frz_bad.value("detail", ""), "WORLD_REQUIRED_OBJECT_MISSING");

        // (c) Caller-armed orch_hardened + nullptr
        ASSERT_EQ(h.cell->Scan()->CaptureVerifiedWorldSnapshot(ReadVerifiedWorkcellB22Json(), kCapNs, strict_pol), TeachingWorldStatus::OK);
        h.cell->Orchestrator().SetVerifiedWorldPolicy(SceneRequirement::REQUIRED_VERIFIED_WORLD, nullptr, {});
        const auto ver_null = h.Dispatch("VERIFY_SKILL_TEMPLATE_ENVELOPE", {{"template_id", "tpl_hard_vf"}});
        EXPECT_FALSE(ver_null.value("ok", true));
        EXPECT_EQ(ver_null.value("detail", ""), "WORLD_REQUIRED");
        const auto frz_null = h.Dispatch("FREEZE_SKILL_TEMPLATE", {{"template_id", "tpl_hard_vf"}, {"preview_3d_confirmed", true}, {"operator_freeze_confirmed", true}});
        EXPECT_FALSE(frz_null.value("ok", true));
        EXPECT_EQ(frz_null.value("detail", ""), "WORLD_REQUIRED");
        EXPECT_EQ(h.cell->Orchestrator().GetSceneRequirement(), SceneRequirement::REQUIRED_VERIFIED_WORLD);
        h.cell->Orchestrator().ClearVerifiedWorldPolicy();

        // (d) Valid verified workcell -> BOTH VERIFY & FREEZE PASS!
        const auto ver_ok = h.Dispatch("VERIFY_SKILL_TEMPLATE_ENVELOPE", {{"template_id", "tpl_hard_vf"}});
        ASSERT_TRUE(ver_ok.value("ok", false)) << ver_ok.dump();
        const auto frz_ok = h.Dispatch("FREEZE_SKILL_TEMPLATE", {{"template_id", "tpl_hard_vf"}, {"preview_3d_confirmed", true}, {"operator_freeze_confirmed", true}});
        ASSERT_TRUE(frz_ok.value("ok", false)) << frz_ok.dump();
    }

    // 2. Hardened RUN_APPROVED_SKILL_AUTONOMOUS:
    //    - sends exact canonical snapshot (3 obstacles, original ts_ns=1000000000, scene_revision=42)
    //    - does NOT increment cell->job_seq
    //    - passes SIM clock separation when LOCATE_WORKPIECE_6D preserves ts_ns=1000000000
    //    - survives concurrent ClearVerifiedWorldSnapshot() mid-cycle via owned TeachingWorldHandle
    //    - restores orchestrator policy on return so next revision (43) is picked up cleanly!
    ASSERT_EQ(h.runner.SetOperationMode(OperationMode::AUTO), MotionStatus::OK);
    const uint64_t seq_before = h.cell->job_seq;
    {
        std::lock_guard<std::mutex> lk(h.perc->mtx);
        h.perc->set_ws_payloads.clear();
        h.perc->locate_payloads.clear();
        h.perc->on_set_ws_hook = [&]() { h.cell->Scan()->ClearVerifiedWorldSnapshot(); };
    }
    const auto r1 = h.Dispatch("RUN_APPROVED_SKILL_AUTONOMOUS", {
        {"template_id", "tpl_sh06"}, {"synthetic_offset_xyz_mm", {1.5, -1.0, 0.5}}, {"bead_qa_preset", "iso5817_pass"}});
    {
        std::lock_guard<std::mutex> lk(h.perc->mtx);
        h.perc->on_set_ws_hook = nullptr;
    }
    ASSERT_TRUE(r1.value("ok", false)) << r1.dump();
    EXPECT_EQ(r1.value("autonomous_passes", 0ULL), 1ULL);
    EXPECT_EQ(h.cell->job_seq, seq_before) << "Hardened path MUST NOT increment job_seq!";
    EXPECT_EQ(h.cell->Scan()->LastVerifiedWorldSnapshot(), nullptr);  // Cleared mid-cycle, yet active cycle finished cleanly!
    EXPECT_EQ(h.cell->Orchestrator().GetSceneRequirement(), SceneRequirement::LEGACY_OPTIONAL);  // Restored cleanly via RAII!
    {
        std::lock_guard<std::mutex> lk(h.perc->mtx);
        ASSERT_EQ(h.perc->set_ws_payloads.size(), 1u);
        const auto& sent = h.perc->set_ws_payloads.front();
        EXPECT_EQ(sent.value("world_id", ""), "cell_b22_sim");
        EXPECT_EQ(sent.value("calibration_revision", 0ULL), 7ULL);
        EXPECT_TRUE(sent.value("freeze_timestamp", false));
        ASSERT_TRUE(sent.contains("world_snapshot") && sent["world_snapshot"].is_object());
        const auto& ws = sent["world_snapshot"];
        EXPECT_EQ(ws.value("ts_ns", 0ULL), 1000000000ULL) << "Hardened path MUST NOT restamp ts_ns!";
        EXPECT_EQ(ws.value("scene_revision", 0ULL), 42ULL);
        ASSERT_TRUE(ws.contains("obstacles") && ws["obstacles"].is_array());
        EXPECT_EQ(ws["obstacles"].size(), 3u) << "Hardened path MUST NOT send empty obstacles!";
        const std::string sent_canon = ws.dump(-1, ' ', false, nlohmann::json::error_handler_t::strict);
        EXPECT_EQ(ComputeSha256Hex(sent_canon.data(), sent_canon.size()), vw->snapshot_sha256);
        ASSERT_EQ(h.perc->locate_payloads.size(), 1u);
        EXPECT_TRUE(h.perc->locate_payloads.front().value("preserve_world_ts", false));
    }

    // 3. Re-capturing revision 43 MUST be picked up on the very next cycle!
    auto doc43 = LoadB22Doc();
    doc43["revision"] = 43ULL;
    doc43["snapshot"]["scene_revision"] = 43ULL;
    ASSERT_EQ(h.cell->Scan()->CaptureVerifiedWorldSnapshot(doc43.dump(), kCapNs + 1000ULL, strict_pol), TeachingWorldStatus::OK);
    {
        std::lock_guard<std::mutex> lk(h.perc->mtx);
        h.perc->set_ws_payloads.clear();
    }
    const auto r43 = h.Dispatch("RUN_APPROVED_SKILL_AUTONOMOUS", {{"template_id", "tpl_sh06"}, {"bead_qa_preset", "iso5817_pass"}});
    ASSERT_TRUE(r43.value("ok", false)) << r43.dump();
    {
        std::lock_guard<std::mutex> lk(h.perc->mtx);
        ASSERT_EQ(h.perc->set_ws_payloads.size(), 1u);
        EXPECT_EQ(h.perc->set_ws_payloads.front()["world_snapshot"].value("scene_revision", 0ULL), 43ULL);
    }

    // 4. Strict 4-field WORLD_SNAPSHOT_ACK negative controls (all 4 fields + ok + wrong types + LOCATE reply revision/ts).
    struct AckFaultCase {
        const char* name;
        const char* expected_detail;
        std::function<nlohmann::json(const nlohmann::json&, nlohmann::json)> mut;
    };
    const std::vector<AckFaultCase> ack_cases = {
        {"ok_false", "world_ack_not_ok", [](const nlohmann::json&, nlohmann::json a) { a["ok"] = false; return a; }},
        {"ok_int", "world_ack_not_ok", [](const nlohmann::json&, nlohmann::json a) { a["ok"] = 1; return a; }},
        {"missing_world_id", "world_ack_world_id_mismatch", [](const nlohmann::json&, nlohmann::json a) { a.erase("world_id"); return a; }},
        {"wrong_world_id", "world_ack_world_id_mismatch", [](const nlohmann::json&, nlohmann::json a) { a["world_id"] = "other_cell"; return a; }},
        {"missing_scene_rev", "world_ack_scene_revision_mismatch", [](const nlohmann::json&, nlohmann::json a) { a.erase("scene_revision"); return a; }},
        {"wrong_scene_rev", "world_ack_scene_revision_mismatch", [](const nlohmann::json&, nlohmann::json a) { a["scene_revision"] = 42ULL; return a; }},
        {"bool_scene_rev", "world_ack_scene_revision_mismatch", [](const nlohmann::json&, nlohmann::json a) { a["scene_revision"] = true; return a; }},
        {"float_scene_rev", "world_ack_scene_revision_mismatch", [](const nlohmann::json&, nlohmann::json a) { a["scene_revision"] = 43.0; return a; }},
        {"missing_sha", "world_ack_snapshot_sha256_mismatch", [](const nlohmann::json&, nlohmann::json a) { a.erase("snapshot_sha256"); return a; }},
        {"wrong_sha", "world_ack_snapshot_sha256_mismatch", [](const nlohmann::json&, nlohmann::json a) { a["snapshot_sha256"] = std::string(64u, '0'); return a; }},
        {"upper_sha", "world_ack_snapshot_sha256_mismatch", [](const nlohmann::json&, nlohmann::json a) { a["snapshot_sha256"] = std::string(64u, 'A'); return a; }},
        {"missing_cal_rev", "world_ack_calibration_revision_mismatch", [](const nlohmann::json&, nlohmann::json a) { a.erase("calibration_revision"); return a; }},
        {"wrong_cal_rev", "world_ack_calibration_revision_mismatch", [](const nlohmann::json&, nlohmann::json a) { a["calibration_revision"] = 8ULL; return a; }},
        {"str_cal_rev", "world_ack_calibration_revision_mismatch", [](const nlohmann::json&, nlohmann::json a) { a["calibration_revision"] = "7"; return a; }},
        {"zero_cal_rev", "world_ack_calibration_revision_mismatch", [](const nlohmann::json&, nlohmann::json a) { a["calibration_revision"] = 0; return a; }}
    };
    const uint64_t seq_before_neg = h.cell->job_seq;
    for (const auto& fc : ack_cases) {
        {
            std::lock_guard<std::mutex> lk(h.perc->mtx);
            h.perc->ack_mutator = fc.mut;
        }
        const auto q0 = h.runner.CurrentAllJointPositions();
        const auto res = h.Dispatch("RUN_APPROVED_SKILL_AUTONOMOUS", {{"template_id", "tpl_sh06"}});
        EXPECT_FALSE(res.value("ok", true)) << fc.name;
        EXPECT_EQ(res.value("detail", ""), "PERCEPTION_QUALITY_OR_TIMEOUT") << fc.name;
        ASSERT_TRUE(res.contains("autonomy_report") && res["autonomy_report"].is_object()) << fc.name;
        EXPECT_EQ(res["autonomy_report"].value("detail", ""), fc.expected_detail) << fc.name;
        EXPECT_FALSE(res["autonomy_report"].value("motion_started", true)) << fc.name;
        EXPECT_DOUBLE_EQ(MaxJointDiff(q0, h.runner.CurrentAllJointPositions()), 0.0) << fc.name;
    }
    EXPECT_EQ(h.cell->job_seq, seq_before_neg);
    {
        std::lock_guard<std::mutex> lk(h.perc->mtx);
        h.perc->ack_mutator = nullptr;
    }

    // LOCATE_WORKPIECE_6D reply negative controls in hardened mode:
    // revision mismatch, ts_ns==0, restamped ts_ns, omitted world_snapshot, non-object world_snapshot, pose scene_revision mismatch!
    const std::array<const char*, 6> locate_expected = {
        "world_snapshot_revision_mismatch", "world_snapshot_invalid_timestamp", "world_snapshot_invalid_timestamp",
        "world_snapshot_invalid", "world_snapshot_invalid", "workpiece_pose_revision_mismatch"};
    for (int lm = 0; lm < 6; ++lm) {
        {
            std::lock_guard<std::mutex> lk(h.perc->mtx);
            h.perc->locate_reply_mutator = [lm](nlohmann::json& rpl) {
                if (lm == 0) rpl["world_snapshot"]["scene_revision"] = 999ULL;
                else if (lm == 1) rpl["world_snapshot"]["ts_ns"] = 0ULL;
                else if (lm == 2) rpl["world_snapshot"]["ts_ns"] = 1000000500ULL;  // Restamped != 1000000000ULL!
                else if (lm == 3) rpl.erase("world_snapshot");
                else if (lm == 4) rpl["world_snapshot"] = "not_an_object";
                else rpl["workpiece_pose_proposal"]["scene_revision"] = 999ULL;
            };
        }
        const auto res = h.Dispatch("RUN_APPROVED_SKILL_AUTONOMOUS", {{"template_id", "tpl_sh06"}});
        EXPECT_FALSE(res.value("ok", true)) << "lm=" << lm;
        EXPECT_EQ(res["autonomy_report"].value("detail", ""), locate_expected[static_cast<std::size_t>(lm)]) << "lm=" << lm;
        EXPECT_FALSE(res["autonomy_report"].value("motion_started", true)) << "lm=" << lm;
    }
    {
        std::lock_guard<std::mutex> lk(h.perc->mtx);
        h.perc->locate_reply_mutator = nullptr;
    }

    // 5. Case H1: Orchestrator explicitly armed with REQUIRED_VERIFIED_WORLD + nullptr -> rejects WORLD_REQUIRED with 0 perception calls,
    //    AND caller-armed policy MUST remain intact after RPC returns!
    {
        std::lock_guard<std::mutex> lk(h.perc->mtx);
        h.perc->set_ws_payloads.clear();
    }
    h.cell->Orchestrator().SetVerifiedWorldPolicy(SceneRequirement::REQUIRED_VERIFIED_WORLD, nullptr, {});
    const auto r_null_orch = h.Dispatch("RUN_APPROVED_SKILL_AUTONOMOUS", {{"template_id", "tpl_sh06"}});
    EXPECT_FALSE(r_null_orch.value("ok", true));
    EXPECT_EQ(r_null_orch.value("detail", ""), "LIVE_PREFLIGHT_BLOCKED");
    EXPECT_NE(r_null_orch["autonomy_report"].value("detail", "").find("WORLD_REQUIRED"), std::string::npos);
    EXPECT_FALSE(r_null_orch["autonomy_report"].value("motion_started", true));
    EXPECT_EQ(h.cell->Orchestrator().GetSceneRequirement(), SceneRequirement::REQUIRED_VERIFIED_WORLD);
    {
        std::lock_guard<std::mutex> lk(h.perc->mtx);
        EXPECT_TRUE(h.perc->set_ws_payloads.empty());
    }

    //    Case H2: Caller-armed MONOTONIC belief world via AutonomyTemplateIpcModule:
    //    - sends freeze_timestamp=true & preserve_world_ts=true (never restamps MONOTONIC snapshot!)
    //    - fresh belief passes, preserves caller-armed policy & custom CollisionCheckConfig!
    //    - restamped LOCATE reply on MONOTONIC rejects world_snapshot_invalid_timestamp!
    //    - stale MONOTONIC belief (both stale captured_ns and stale snapshot_ts_ns) rejects fail-closed with 0 motion!
    {
        CollisionCheckConfig custom_col{};
        custom_col.safety_margin_mm = 11.5;
        h.cell->Orchestrator().SetCollisionCheckConfig(custom_col);

        const uint64_t now_m = DefaultMonotonicNowNs();
        const uint64_t fresh_ts = (now_m > 5000000ULL) ? (now_m - 5000000ULL) : 1ULL;
        auto h_bel_fresh = BuildWorldOrFail(MakeBeliefWorldDoc(50ULL, 7ULL, fresh_ts), false, fresh_ts);
        h.cell->Orchestrator().SetVerifiedWorldPolicy(
            SceneRequirement::REQUIRED_VERIFIED_WORLD, h_bel_fresh,
            MakePinnedCheck(*h_bel_fresh, false, now_m, 2000000000ULL));
        {
            std::lock_guard<std::mutex> lk(h.perc->mtx);
            h.perc->set_ws_payloads.clear();
            h.perc->locate_payloads.clear();
        }
        const auto r_bel_ok = h.Dispatch("RUN_APPROVED_SKILL_AUTONOMOUS", {{"template_id", "tpl_sh06"}, {"bead_qa_preset", "iso5817_pass"}});
        ASSERT_TRUE(r_bel_ok.value("ok", false)) << r_bel_ok.dump();
        EXPECT_EQ(h.cell->Orchestrator().GetSceneRequirement(), SceneRequirement::REQUIRED_VERIFIED_WORLD);
        EXPECT_EQ(h.cell->Orchestrator().VerifiedWorld().get(), h_bel_fresh.get());
        EXPECT_DOUBLE_EQ(h.cell->Orchestrator().CollisionCheckConfig().safety_margin_mm, 11.5);
        {
            std::lock_guard<std::mutex> lk(h.perc->mtx);
            ASSERT_EQ(h.perc->set_ws_payloads.size(), 1u);
            EXPECT_TRUE(h.perc->set_ws_payloads.front().value("freeze_timestamp", false));
            EXPECT_EQ(h.perc->set_ws_payloads.front()["world_snapshot"].value("ts_ns", 0ULL), fresh_ts);
            ASSERT_EQ(h.perc->locate_payloads.size(), 1u);
            EXPECT_TRUE(h.perc->locate_payloads.front().value("preserve_world_ts", false));
        }

        // Restamped MONOTONIC reply MUST reject!
        {
            std::lock_guard<std::mutex> lk(h.perc->mtx);
            h.perc->locate_reply_mutator = [fresh_ts](nlohmann::json& rpl) { rpl["world_snapshot"]["ts_ns"] = fresh_ts + 123456ULL; };
        }
        const auto r_bel_restamp = h.Dispatch("RUN_APPROVED_SKILL_AUTONOMOUS", {{"template_id", "tpl_sh06"}});
        EXPECT_FALSE(r_bel_restamp.value("ok", true));
        EXPECT_EQ(r_bel_restamp["autonomy_report"].value("detail", ""), "world_snapshot_invalid_timestamp");
        EXPECT_FALSE(r_bel_restamp["autonomy_report"].value("motion_started", true));
        {
            std::lock_guard<std::mutex> lk(h.perc->mtx);
            h.perc->locate_reply_mutator = nullptr;
        }

        // Stale MONOTONIC belief (captured_ns expired) -> rejects WORLD_STALE with 0 perception calls!
        {
            std::lock_guard<std::mutex> lk(h.perc->mtx);
            h.perc->set_ws_payloads.clear();
        }
        h.cell->Orchestrator().SetVerifiedWorldPolicy(
            SceneRequirement::REQUIRED_VERIFIED_WORLD, h_bel_fresh,
            MakePinnedCheck(*h_bel_fresh, false, fresh_ts + 5000000000ULL, 100000000ULL));
        const auto r_bel_stale_cap = h.Dispatch("RUN_APPROVED_SKILL_AUTONOMOUS", {{"template_id", "tpl_sh06"}});
        EXPECT_FALSE(r_bel_stale_cap.value("ok", true));
        EXPECT_EQ(r_bel_stale_cap.value("detail", ""), "LIVE_PREFLIGHT_BLOCKED");
        EXPECT_NE(r_bel_stale_cap["autonomy_report"].value("detail", "").find("WORLD_STALE"), std::string::npos);
        {
            std::lock_guard<std::mutex> lk(h.perc->mtx);
            EXPECT_TRUE(h.perc->set_ws_payloads.empty());
        }

        // Stale MONOTONIC snapshot_ts_ns (2s old > 500ms max_scene_age_ms, while captured_ns is fresh) -> caught at G2!
        const uint64_t now_m2 = DefaultMonotonicNowNs();
        const uint64_t old_snap_ts = (now_m2 > 2000000000ULL) ? (now_m2 - 2000000000ULL) : 1ULL;
        auto h_bel_old_snap = BuildWorldOrFail(MakeBeliefWorldDoc(51ULL, 7ULL, old_snap_ts), false, now_m2);
        h.cell->Orchestrator().SetVerifiedWorldPolicy(
            SceneRequirement::REQUIRED_VERIFIED_WORLD, h_bel_old_snap,
            MakePinnedCheck(*h_bel_old_snap, false, now_m2, 2000000000ULL));
        const auto r_bel_stale_ts = h.Dispatch("RUN_APPROVED_SKILL_AUTONOMOUS", {{"template_id", "tpl_sh06"}});
        EXPECT_FALSE(r_bel_stale_ts.value("ok", true));
        EXPECT_EQ(r_bel_stale_ts.value("detail", ""), "PERCEPTION_QUALITY_OR_TIMEOUT");
        EXPECT_FALSE(r_bel_stale_ts["autonomy_report"].value("motion_started", true));

        h.cell->Orchestrator().SetCollisionCheckConfig({});
    }

    // 6. Legacy compatibility profile: clear both Scan verified world & Orch policy -> legacy flow succeeds without teaching ACK fields.
    h.cell->Orchestrator().ClearVerifiedWorldPolicy();
    h.cell->Scan()->ClearVerifiedWorldSnapshot();
    const auto r_leg = h.Dispatch("RUN_APPROVED_SKILL_AUTONOMOUS", {{"template_id", "tpl_sh06"}, {"bead_qa_preset", "iso5817_pass"}});
    ASSERT_TRUE(r_leg.value("ok", false)) << r_leg.dump();
}

// ============================================================================
// GROUP 2: PROPERTY TEST (SYSTEMATIC MATRIX VS INDEPENDENT ORACLE)
// ============================================================================

TEST(TeachingScenePropagationR3, PropertyMatrixMatchesIndependentOracle) {
    GateRig rig("sh06_prop", false);
    BoundedAutonomyGateEngine eng;

    const auto w_sim = rig.sim_world;
    const auto w_belief_fresh = BuildWorldOrFail(MakeBeliefWorldDoc(42ULL, 7ULL, kCapNs), false, kCapNs);
    const auto w_belief_stale = BuildWorldOrFail(MakeBeliefWorldDoc(42ULL, 7ULL, kCapNs), false, kCapNs);
    auto doc_noclamp = LoadB22Doc();
    doc_noclamp["clamps"] = nlohmann::json::array();
    const auto w_noclamp = BuildWorldOrFail(doc_noclamp, true, kCapNs);
    auto doc_rev = LoadB22Doc();
    doc_rev["revision"] = 99ULL; doc_rev["snapshot"]["scene_revision"] = 99ULL;
    const auto w_rev = BuildWorldOrFail(doc_rev, true, kCapNs);
    auto doc_cal = LoadB22Doc();
    doc_cal["calibration_revision"] = 99ULL;
    const auto w_cal = BuildWorldOrFail(doc_cal, true, kCapNs);
    auto t_snap = std::make_shared<TeachingWorldSnapshot>(*w_sim);
    t_snap->collision_view.obstacles_base[0].half_extents_mm[0] += 1.0;
    const TeachingWorldHandle w_tampered = t_snap;

    const std::array<SceneRequirement, 3> reqs = {
        SceneRequirement::LEGACY_OPTIONAL, SceneRequirement::REQUIRED_VERIFIED_WORLD, static_cast<SceneRequirement>(77)};
    ValidatedSceneView rogue_scene = w_sim->collision_view;
    ValidatedSceneView legacy_empty{};
    legacy_empty.valid = true; legacy_empty.ts_ns = 1000ULL; legacy_empty.scene_revision = 5ULL;

    BurstProgramIr ir_1b{};
    ir_1b.program_id = "prop_1b";
    ir_1b.blocks.resize(1u);
    ir_1b.blocks[0].kind = IrBlockKind::MOTION_BURST;
    ir_1b.blocks[0].span.line_no = 1u;
    ir_1b.blocks[0].motion_segments = {MakeCartLin({rig.home_xyz[0] + 4.0, rig.home_xyz[1], rig.home_xyz[2]}, rig.home_rpy, 1u, "p1", 100.0)};

    auto configure_world = [&](SceneRequirement req, int wm) {
        TeachingWorldHandle h{};
        TeachingWorldRuntimeCheck chk{};
        switch (wm) {
            case 0: break;  // nullptr
            case 1: h = w_sim; chk = MakePinnedCheck(*w_sim, true, kCapNs + 9999999999ULL, 1000ULL); break;
            case 2: h = w_belief_fresh; chk = MakePinnedCheck(*w_belief_fresh, false, kCapNs + 10000000ULL, 5000000000ULL); break;
            case 3: h = w_belief_stale; chk = MakePinnedCheck(*w_belief_stale, false, kCapNs + 9000000000ULL, 100000000ULL); break;
            case 4: h = w_noclamp; chk = MakePinnedCheck(*w_noclamp, true); break;
            case 5: h = w_rev; chk = MakePinnedCheck(*w_sim, true); break;
            case 6: h = w_cal; chk = MakePinnedCheck(*w_sim, true); break;
            default: h = w_tampered; chk = MakePinnedCheck(*w_sim, true); break;
        }
        rig.orch.SetVerifiedWorldPolicy(req, h, chk);
    };

    std::size_t orch_checks = 0u, gate_checks = 0u;
    for (const auto req : reqs) {
        for (int wm = 0; wm < 8; ++wm) {
            for (int call_legacy_set = 0; call_legacy_set < 2; ++call_legacy_set) {
                // Re-home cleanly before each valid run so start_q is deterministic.
                ASSERT_EQ(rig.runner.SetOperationMode(OperationMode::MANUAL_T1), MotionStatus::OK);
                ASSERT_EQ(rig.runner.StartHoming(), MotionStatus::OK);
                ASSERT_EQ(rig.runner.RunUntilSettled(), MotionStatus::OK);
                ASSERT_EQ(rig.runner.SetOperationMode(OperationMode::AUTO), MotionStatus::OK);

                configure_world(req, wm);
                if (call_legacy_set != 0) rig.orch.SetSceneAndZones(&legacy_empty, 1000ULL, nullptr);
                else rig.orch.SetSceneAndZones(nullptr, 0ULL, nullptr);

                const bool expect_orch = OracleShouldPass(req, wm, false);
                const auto q0 = rig.runner.CurrentAllJointPositions();
                ASSERT_EQ(rig.orch.LoadAndSelectProgram(ir_1b, true), OrchestratorStatus::OK);
                const auto st = rig.orch.StartProgram();
                if (expect_orch) {
                    EXPECT_EQ(st, OrchestratorStatus::OK) << "req=" << static_cast<int>(req) << " wm=" << wm;
                    EXPECT_EQ(rig.orch.RunUntilBlockedOrDone(10000ULL), OrchestratorStatus::OK);
                    EXPECT_EQ(rig.orch.Snapshot().state, OrchestratorState::COMPLETED);
                } else {
                    EXPECT_EQ(st, OrchestratorStatus::PREFLIGHT_REJECTED) << "req=" << static_cast<int>(req) << " wm=" << wm;
                    EXPECT_EQ(rig.orch.LastPreflight().failed_stage, BurstPreflightStage::WORLD_VALIDATION);
                    EXPECT_DOUBLE_EQ(MaxJointDiff(q0, rig.runner.CurrentAllJointPositions()), 0.0);
                }
                ++orch_checks;

                // Gate engine matrix with optional_scene in {nullptr, matching, conflicting}.
                for (int opt_m = 0; opt_m < 3; ++opt_m) {
                    if (opt_m == 1 && wm == 0) continue;  // No matching collision_view when world is nullptr
                    if (expect_orch) {
                        ASSERT_EQ(rig.runner.SetOperationMode(OperationMode::MANUAL_T1), MotionStatus::OK);
                        ASSERT_EQ(rig.runner.StartHoming(), MotionStatus::OK);
                        ASSERT_EQ(rig.runner.RunUntilSettled(), MotionStatus::OK);
                        ASSERT_EQ(rig.runner.SetOperationMode(OperationMode::AUTO), MotionStatus::OK);
                    }
                    configure_world(req, wm);
                    const bool conflict = (opt_m == 2 && req == SceneRequirement::REQUIRED_VERIFIED_WORLD);
                    const bool expect_gate = OracleShouldPass(req, wm, conflict);
                    auto ctx = rig.MakeCtx(false);
                    ctx.bead_qa_cb = nullptr;
                    if (opt_m == 0) { ctx.optional_scene = nullptr; ctx.scene_now_ns = 0ULL; }
                    else if (opt_m == 1) { ctx.optional_scene = &rig.orch.VerifiedWorld()->collision_view; ctx.scene_now_ns = ctx.optional_scene->ts_ns; }
                    else { ctx.optional_scene = &rogue_scene; ctx.scene_now_ns = rogue_scene.ts_ns; }
                    const auto qg0 = rig.runner.CurrentAllJointPositions();
                    AutonomyCycleReport rep{};
                    const auto gst = eng.ExecuteApprovedCycle(ctx, rep);
                    if (expect_gate) {
                        EXPECT_EQ(gst, AutonomyCycleStatus::OK) << rep.detail << " req=" << static_cast<int>(req) << " wm=" << wm << " opt=" << opt_m;
                        EXPECT_TRUE(rep.motion_started);
                    } else {
                        EXPECT_EQ(gst, AutonomyCycleStatus::LIVE_PREFLIGHT_BLOCKED) << "req=" << static_cast<int>(req) << " wm=" << wm << " opt=" << opt_m;
                        EXPECT_EQ(rep.gates[4], GateCheckVerdict::FAIL);
                        EXPECT_FALSE(rep.motion_started);
                        EXPECT_DOUBLE_EQ(MaxJointDiff(qg0, rig.runner.CurrentAllJointPositions()), 0.0);
                    }
                    ++gate_checks;
                }
            }
        }
    }
    EXPECT_EQ(orch_checks, 48u);
    EXPECT_EQ(gate_checks, 138u);

    // Exhaustive 2^5 = 32-combination truth table over 5-bit teaching-aware WORLD_SNAPSHOT_ACK via IpcHarness.
    IpcHarness ih("sh06_prop_ack");
    ih.RegisterAndFreeze("tpl_prop_ack");
    TeachingWorldValidationPolicy pol{};
    pol.require_sim_phase1 = true; pol.require_fixture = true; pol.require_clamp = true;
    ASSERT_EQ(ih.cell->Scan()->CaptureVerifiedWorldSnapshot(ReadVerifiedWorkcellB22Json(), kCapNs, pol), TeachingWorldStatus::OK);
    ASSERT_EQ(ih.runner.SetOperationMode(OperationMode::AUTO), MotionStatus::OK);
    std::size_t ack_pass_cnt = 0u, ack_fail_cnt = 0u;
    for (unsigned mask = 0u; mask < 32u; ++mask) {
        const bool ok_v = (mask & 1u) != 0u, wid_v = (mask & 2u) != 0u, srev_v = (mask & 4u) != 0u;
        const bool sha_v = (mask & 8u) != 0u, crev_v = (mask & 16u) != 0u;
        {
            std::lock_guard<std::mutex> lk(ih.perc->mtx);
            ih.perc->ack_mutator = [=](const nlohmann::json&, nlohmann::json a) {
                if (!ok_v) a["ok"] = false;
                if (!wid_v) a["world_id"] = "wrong_wid";
                if (!srev_v) a["scene_revision"] = 999ULL;
                if (!sha_v) a["snapshot_sha256"] = std::string(64u, 'f');
                if (!crev_v) a["calibration_revision"] = 999ULL;
                return a;
            };
        }
        const auto res = ih.Dispatch("RUN_APPROVED_SKILL_AUTONOMOUS", {{"template_id", "tpl_prop_ack"}, {"bead_qa_preset", "iso5817_pass"}});
        const bool expected = OracleAckValid(ok_v, wid_v, srev_v, sha_v, crev_v);
        EXPECT_EQ(res.value("ok", false), expected) << "mask=" << mask << " resp=" << res.dump();
        if (expected) ++ack_pass_cnt;
        else { ++ack_fail_cnt; EXPECT_FALSE(res["autonomy_report"].value("motion_started", true)); }
    }
    EXPECT_EQ(ack_pass_cnt, 1u);
    EXPECT_EQ(ack_fail_cnt, 31u);
}

// ============================================================================
// GROUP 3: FUZZ TEST (>= 10,000 DETERMINISTIC ITERATIONS, 0 CRASH, 0 BYPASS)
// ============================================================================

TEST(TeachingScenePropagationR3, FuzzTenThousandDeterministicMutationsZeroCrashZeroBypass) {
    GateRig rig("sh06_fuzz", false);
    BoundedAutonomyGateEngine eng;
    const auto base_sim = rig.sim_world;
    const auto base_belief = BuildWorldOrFail(MakeBeliefWorldDoc(42ULL, 7ULL, kCapNs), false, kCapNs);
    auto doc_noclamp = LoadB22Doc();
    doc_noclamp["clamps"] = nlohmann::json::array();
    const auto w_noclamp = BuildWorldOrFail(doc_noclamp, true, kCapNs);
    ValidatedSceneView rogue_scene = base_sim->collision_view;

    BurstProgramIr ir_1b{};
    ir_1b.program_id = "fuzz_1b";
    ir_1b.blocks.resize(1u);
    ir_1b.blocks[0].kind = IrBlockKind::MOTION_BURST;
    ir_1b.blocks[0].span.line_no = 5u;
    ir_1b.blocks[0].motion_segments = {MakeCartLin({rig.home_xyz[0] + 4.0, rig.home_xyz[1], rig.home_xyz[2]}, rig.home_rpy, 5u, "f1", 100.0)};

    constexpr std::size_t kIterations = 10000u;
    std::array<std::size_t, 17> mode_hits{};
    uint64_t rng = 0x5EED06A17EACF00DULL;
    const auto q0 = rig.runner.CurrentAllJointPositions();

    for (std::size_t i = 0u; i < kIterations; ++i) {
        const std::size_t mode = static_cast<std::size_t>(NextRng(rng) % 17u);
        ++mode_hits[mode];
        const uint64_t r = NextRng(rng);
        bool expect_gate_reject = true;
        auto ctx = rig.MakeCtx(false);
        ctx.bead_qa_cb = nullptr;

        switch (mode) {
            case 0:  // Null verified world under REQUIRED_VERIFIED_WORLD
                rig.orch.SetVerifiedWorldPolicy(SceneRequirement::REQUIRED_VERIFIED_WORLD, nullptr, {});
                break;
            case 1:  // Corrupt SceneRequirement enum in [2..255]
                rig.orch.SetVerifiedWorldPolicy(static_cast<SceneRequirement>(2u + (r % 254u)), base_sim, MakePinnedCheck(*base_sim));
                break;
            case 2:  // Contradictory LEGACY_OPTIONAL + non-null handle
                rig.orch.SetVerifiedWorldPolicy(SceneRequirement::LEGACY_OPTIONAL, base_sim, MakePinnedCheck(*base_sim));
                break;
            case 3:  // World ID mismatch
            {
                auto chk = MakePinnedCheck(*base_sim);
                const std::string bad_wid = "rogue_" + std::to_string(r & 0xFFFFu);
                chk.expected_world_id = bad_wid;
                rig.orch.SetVerifiedWorldPolicy(SceneRequirement::REQUIRED_VERIFIED_WORLD, base_sim, chk);
                break;
            }
            case 4:  // Revision mismatch
            {
                auto chk = MakePinnedCheck(*base_sim);
                chk.expected_revision = 43ULL + (r % 10000ULL);
                rig.orch.SetVerifiedWorldPolicy(SceneRequirement::REQUIRED_VERIFIED_WORLD, base_sim, chk);
                break;
            }
            case 5:  // Calibration revision mismatch
            {
                auto chk = MakePinnedCheck(*base_sim);
                chk.expected_calibration_revision = 8ULL + (r % 10000ULL);
                rig.orch.SetVerifiedWorldPolicy(SceneRequirement::REQUIRED_VERIFIED_WORLD, base_sim, chk);
                break;
            }
            case 6:  // World / snapshot / geometry hash mismatch
            {
                auto chk = MakePinnedCheck(*base_sim);
                std::string bad_sha = base_sim->world_sha256;
                bad_sha[r % 64u] = (bad_sha[r % 64u] == 'a') ? 'b' : 'a';
                if ((r & 3u) == 0u) chk.expected_world_sha256 = bad_sha;
                else if ((r & 3u) == 1u) chk.expected_snapshot_sha256 = bad_sha;
                else chk.expected_scene_geometry_hash = bad_sha;
                rig.orch.SetVerifiedWorldPolicy(SceneRequirement::REQUIRED_VERIFIED_WORLD, base_sim, chk);
                break;
            }
            case 7:  // Belief world under Phase 1 require_sim_phase1 = true
                rig.orch.SetVerifiedWorldPolicy(SceneRequirement::REQUIRED_VERIFIED_WORLD, base_belief, MakePinnedCheck(*base_belief, true));
                break;
            case 8:  // Stale MONOTONIC belief world (age > max_age_ns)
            {
                const uint64_t max_a = 1ULL + (r % 500000000ULL);
                const uint64_t now_m = kCapNs + max_a + 1ULL + (r % 1000000ULL);
                rig.orch.SetVerifiedWorldPolicy(SceneRequirement::REQUIRED_VERIFIED_WORLD, base_belief,
                                                MakePinnedCheck(*base_belief, false, now_m, max_a));
                break;
            }
            case 9:  // Clock rollback (now_monotonic_ns < captured_ns or == 0)
            {
                const uint64_t bad_now = ((r & 1u) == 0u) ? 0ULL : (kCapNs - 1ULL - (r % 100000ULL));
                rig.orch.SetVerifiedWorldPolicy(SceneRequirement::REQUIRED_VERIFIED_WORLD, base_belief,
                                                MakePinnedCheck(*base_belief, false, bad_now, 1000000000ULL));
                break;
            }
            case 10:  // Missing mandatory clamp or required named object
            {
                auto chk = MakePinnedCheck(*w_noclamp, true);
                if ((r & 1u) == 0u) {
                    chk.require_clamp = true;
                    rig.orch.SetVerifiedWorldPolicy(SceneRequirement::REQUIRED_VERIFIED_WORLD, w_noclamp, chk);
                } else {
                    auto chk2 = MakePinnedCheck(*base_sim, true);
                    chk2.required_object_ids.push_back("missing_obj_" + std::to_string(r & 0xFFu));
                    rig.orch.SetVerifiedWorldPolicy(SceneRequirement::REQUIRED_VERIFIED_WORLD, base_sim, chk2);
                }
                break;
            }
            case 11:  // Legacy SetSceneAndZones(nullptr / rogue) after null REQUIRED_VERIFIED_WORLD (must NOT bypass!)
                rig.orch.SetVerifiedWorldPolicy(SceneRequirement::REQUIRED_VERIFIED_WORLD, nullptr, {});
                rig.orch.SetSceneAndZones(((r & 1u) == 0u) ? nullptr : &rogue_scene, 1000ULL, nullptr);
                break;
            case 12:  // Conflicting optional_scene pointer with valid verified_world
                rig.orch.SetVerifiedWorldPolicy(SceneRequirement::REQUIRED_VERIFIED_WORLD, base_sim, MakePinnedCheck(*base_sim));
                ctx.optional_scene = &rogue_scene;
                break;
            case 13:  // Mid-cycle policy downgrade inside perception_cb
                rig.orch.SetVerifiedWorldPolicy(SceneRequirement::REQUIRED_VERIFIED_WORLD, base_sim, MakePinnedCheck(*base_sim));
                ctx.perception_cb = [&](uint32_t) {
                    rig.orch.ClearVerifiedWorldPolicy();
                    return rig.GoodObs();
                };
                break;
            case 14:  // Mid-cycle check weakening (same world handle, incremented generation)
                rig.orch.SetVerifiedWorldPolicy(SceneRequirement::REQUIRED_VERIFIED_WORLD, base_sim, MakePinnedCheck(*base_sim));
                ctx.perception_cb = [&](uint32_t) {
                    TeachingWorldRuntimeCheck weak{};
                    weak.require_sim_phase1 = false;
                    rig.orch.SetVerifiedWorldPolicy(SceneRequirement::REQUIRED_VERIFIED_WORLD, base_sim, weak);
                    return rig.GoodObs();
                };
                break;
            case 15:  // Mode 15: Orchestrator StartProgram fast-reject on random bad state (including self-alias + ResetProgram)
            {
                const auto sub = r % 3u;
                if (sub == 0u) rig.orch.SetVerifiedWorldPolicy(SceneRequirement::REQUIRED_VERIFIED_WORLD, nullptr, {});
                else if (sub == 1u) rig.orch.SetVerifiedWorldPolicy(static_cast<SceneRequirement>(2u + (r % 50u)), base_sim, {});
                else rig.orch.SetVerifiedWorldPolicy(SceneRequirement::REQUIRED_VERIFIED_WORLD, base_belief, MakePinnedCheck(*base_belief, true));
                rig.orch.SetVerifiedWorldPolicy(rig.orch.GetSceneRequirement(), rig.orch.VerifiedWorld(), rig.orch.EffectiveWorldCheck());
                ASSERT_EQ(rig.orch.LoadAndSelectProgram(ir_1b, true), OrchestratorStatus::OK);
                ASSERT_EQ(rig.orch.StartProgram(), OrchestratorStatus::PREFLIGHT_REJECTED) << "iter=" << i;
                ASSERT_EQ(rig.orch.LastPreflight().failed_stage, BurstPreflightStage::WORLD_VALIDATION) << "iter=" << i;
                expect_gate_reject = false;
                break;
            }
            default:  // Mode 16: Tampered TeachingWorldSnapshot digest-integrity mutations (collision_view / canonical JSON)
            {
                auto tamp = std::make_shared<TeachingWorldSnapshot>(*base_sim);
                const auto sub = r % 4u;
                if (sub == 0u) tamp->collision_view.obstacles_base[r % tamp->collision_view.obstacles_base.size()].center_base_mm[r % 3u] += 1.0 + static_cast<double>(r % 100u);
                else if (sub == 1u) tamp->collision_view.obstacles_base[r % tamp->collision_view.obstacles_base.size()].half_extents_mm[r % 3u] += 0.5;
                else if (sub == 2u) tamp->canonical_world_json.push_back(' ');
                else tamp->canonical_snapshot_json.push_back(' ');
                rig.orch.SetVerifiedWorldPolicy(SceneRequirement::REQUIRED_VERIFIED_WORLD, tamp, MakePinnedCheck(*base_sim));
                break;
            }
        }

        if (expect_gate_reject) {
            AutonomyCycleReport rep{};
            const auto st = eng.ExecuteApprovedCycle(ctx, rep);
            ASSERT_EQ(st, AutonomyCycleStatus::LIVE_PREFLIGHT_BLOCKED) << "iter=" << i << " mode=" << mode << " det=" << rep.detail;
            ASSERT_EQ(rep.gates[4], GateCheckVerdict::FAIL) << "iter=" << i << " mode=" << mode;
            ASSERT_FALSE(rep.motion_started) << "iter=" << i << " mode=" << mode;
        }
    }
    for (std::size_t m = 0u; m < mode_hits.size(); ++m) {
        EXPECT_GT(mode_hits[m], 400u) << "dead/under-covered fuzz mode " << m;
    }
    EXPECT_DOUBLE_EQ(MaxJointDiff(q0, rig.runner.CurrentAllJointPositions()), 0.0);

    // Deterministic IPC fuzz batch (64 iterations) over malformed WORLD_SNAPSHOT_ACK & LOCATE_WORKPIECE_6D replies: 0 crash, 0 bypass!
    IpcHarness ih("sh06_fuzz_ack");
    ih.RegisterAndFreeze("tpl_fuzz_ack");
    TeachingWorldValidationPolicy fpol{};
    fpol.require_sim_phase1 = true; fpol.require_fixture = true; fpol.require_clamp = true;
    ASSERT_EQ(ih.cell->Scan()->CaptureVerifiedWorldSnapshot(ReadVerifiedWorkcellB22Json(), kCapNs, fpol), TeachingWorldStatus::OK);
    ASSERT_EQ(ih.runner.SetOperationMode(OperationMode::AUTO), MotionStatus::OK);
    const uint64_t seq0 = ih.cell->job_seq;
    const auto q_ipc0 = ih.runner.CurrentAllJointPositions();
    uint64_t arng = 0xACED06F00DBEEF11ULL;
    for (std::size_t k = 0u; k < 64u; ++k) {
        const uint64_t rv = NextRng(arng);
        const std::size_t am = static_cast<std::size_t>(rv % 8u);
        {
            std::lock_guard<std::mutex> lk(ih.perc->mtx);
            ih.perc->ack_mutator = nullptr;
            ih.perc->locate_reply_mutator = nullptr;
            if (am < 5u) {
                ih.perc->ack_mutator = [am, rv](const nlohmann::json&, nlohmann::json a) {
                    if (am == 0u) a["ok"] = ((rv & 1u) == 0u) ? nlohmann::json(false) : nlohmann::json("true");
                    else if (am == 1u) a["world_id"] = ((rv & 1u) == 0u) ? nlohmann::json(123) : nlohmann::json("fuzz_" + std::to_string(rv & 0xFFu));
                    else if (am == 2u) a["scene_revision"] = ((rv & 1u) == 0u) ? nlohmann::json(-1) : nlohmann::json(43ULL + (rv % 99ULL));
                    else if (am == 3u) a["snapshot_sha256"] = ((rv & 1u) == 0u) ? nlohmann::json(std::string(63u, 'a')) : nlohmann::json(std::string(64u, 'A'));
                    else a["calibration_revision"] = ((rv & 1u) == 0u) ? nlohmann::json(nullptr) : nlohmann::json(8ULL + (rv % 99ULL));
                    return a;
                };
            } else {
                ih.perc->locate_reply_mutator = [am, rv](nlohmann::json& rpl) {
                    if (am == 5u) rpl.erase("world_snapshot");
                    else if (am == 6u) rpl["world_snapshot"]["ts_ns"] = 1000000001ULL + (rv % 10000ULL);
                    else rpl["world_snapshot"]["scene_revision"] = 43ULL + (rv % 500ULL);
                };
            }
        }
        const auto res = ih.Dispatch("RUN_APPROVED_SKILL_AUTONOMOUS", {{"template_id", "tpl_fuzz_ack"}});
        ASSERT_FALSE(res.value("ok", true)) << "ipc_fuzz k=" << k << " am=" << am;
        ASSERT_FALSE(res["autonomy_report"].value("motion_started", true)) << "ipc_fuzz k=" << k << " am=" << am;
    }
    EXPECT_EQ(ih.cell->job_seq, seq0);
    EXPECT_DOUBLE_EQ(MaxJointDiff(q_ipc0, ih.runner.CurrentAllJointPositions()), 0.0);
}

// ============================================================================
// GROUP 4: TIMING TEST (p50 < 10 us, p99 < 50 us ON FAST-REJECT PATHS)
// ============================================================================

TEST(TeachingScenePropagationR3, TimingFastRejectUnderTenUsP50AndFiftyUsP99) {
    GateRig rig("sh06_timing", false);
    const auto base_sim = rig.sim_world;
    const auto base_belief = BuildWorldOrFail(MakeBeliefWorldDoc(42ULL, 7ULL, kCapNs), false, kCapNs);

    BurstProgramIr ir_1b{};
    ir_1b.program_id = "timing_1b";
    ir_1b.blocks.resize(1u);
    ir_1b.blocks[0].kind = IrBlockKind::MOTION_BURST;
    ir_1b.blocks[0].span.line_no = 1u;
    ir_1b.blocks[0].motion_segments = {MakeCartLin({rig.home_xyz[0] + 4.0, rig.home_xyz[1], rig.home_xyz[2]}, rig.home_rpy, 1u, "t1", 100.0)};

    constexpr std::size_t kWarmup = 500u;
    constexpr std::size_t kSamples = 10000u;

    auto bench_orch = [&](const char* label, SceneRequirement req, TeachingWorldHandle h, const TeachingWorldRuntimeCheck& chk) {
        rig.orch.SetVerifiedWorldPolicy(req, std::move(h), chk);
        std::vector<double> us;
        us.reserve(kSamples);
        for (std::size_t i = 0u; i < kWarmup + kSamples; ++i) {
            ASSERT_EQ(rig.orch.LoadAndSelectProgram(ir_1b, true), OrchestratorStatus::OK);
            const auto t0 = std::chrono::steady_clock::now();
            const auto st = rig.orch.StartProgram();
            const double dt = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();
            ASSERT_EQ(st, OrchestratorStatus::PREFLIGHT_REJECTED) << label;
            if (i >= kWarmup) us.push_back(dt);
        }
        const double p50 = Percentile(us, 0.50);
        const double p99 = Percentile(us, 0.99);
        std::printf("[SH06_TIMING] %-32s p50=%.2f us  p99=%.2f us  (n=%zu)\n", label, p50, p99, us.size());
        EXPECT_LT(p50, 10.0) << label;
        EXPECT_LT(p99, 50.0) << label;
    };

    bench_orch("orch_reject_null_world", SceneRequirement::REQUIRED_VERIFIED_WORLD, nullptr, {});
    bench_orch("orch_reject_invalid_enum", static_cast<SceneRequirement>(99), base_sim, {});
    bench_orch("orch_reject_stale_belief", SceneRequirement::REQUIRED_VERIFIED_WORLD, base_belief,
               MakePinnedCheck(*base_belief, false, kCapNs + 5000000000ULL, 100000000ULL));
    auto rev_chk = MakePinnedCheck(*base_sim, true);
    rev_chk.expected_revision = 999ULL;
    bench_orch("orch_reject_revision_mismatch", SceneRequirement::REQUIRED_VERIFIED_WORLD, base_sim, rev_chk);
    auto obj_chk = MakePinnedCheck(*base_sim, true);
    obj_chk.required_object_ids.push_back("missing_clamp_x");
    bench_orch("orch_reject_missing_object", SceneRequirement::REQUIRED_VERIFIED_WORLD, base_sim, obj_chk);

    // Informational full-cycle gate rejection timing (includes G1 JSON canonicalization + 2x SHA-256 in VerifyRuntimeContext).
    rig.orch.SetVerifiedWorldPolicy(SceneRequirement::REQUIRED_VERIFIED_WORLD, nullptr, {});
    auto ctx = rig.MakeCtx(false);
    ctx.bead_qa_cb = nullptr;
    constexpr std::size_t kInfoSamples = 1000u;
    std::vector<double> gate_us;
    gate_us.reserve(kInfoSamples);
    std::size_t gate_mismatches = 0u;
    for (std::size_t i = 0u; i < 100u + kInfoSamples; ++i) {
        BoundedAutonomyGateEngine fresh_eng;
        AutonomyCycleReport rep{};
        const auto t0 = std::chrono::steady_clock::now();
        const auto st = fresh_eng.ExecuteApprovedCycle(ctx, rep);
        const double dt = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();
        if (st != AutonomyCycleStatus::LIVE_PREFLIGHT_BLOCKED || rep.gates[4] != GateCheckVerdict::FAIL || rep.motion_started) {
            ++gate_mismatches;
        }
        if (i >= 100u) gate_us.push_back(dt);
    }
    EXPECT_EQ(gate_mismatches, 0u);
    std::printf("[SH06_TIMING_INFO] %-27s p50=%.2f us  p99=%.2f us  (n=%zu)\n",
                "gate_full_g1_plus_world_reject", Percentile(gate_us, 0.50), Percentile(gate_us, 0.99), gate_us.size());
}

}  // namespace robotcontroller::exec

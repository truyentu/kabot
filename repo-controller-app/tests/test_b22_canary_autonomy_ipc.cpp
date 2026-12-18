#include "robotcontroller/exec/BurstFrontendCompilers.hpp"
#include "robotcontroller/exec/BurstPreflightPipeline.hpp"
#include "robotcontroller/ipc/ControllerDaemonHost.hpp"
#include "robotcontroller/planning/CellLogbookSubmitAndDrive.hpp"
#include "robotcontroller/planning/CellSafetyPayloadAndBundle.hpp"
#include "robotcontroller/planning/NdofCellSupport.hpp"
#include "robotcontroller/planning/TeachingWorldSnapshot.hpp"
#include <gtest/gtest.h>
#include <nlohmann/json.hpp>
#include <zmq.hpp>
#include <atomic>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

namespace {
using namespace robotcontroller::ipc;

constexpr double kDegToRad = 3.14159265358979323846 / 180.0;

nlohmann::json SendIpc(zmq::socket_t& req, const std::string& type, const std::string& cid, int64_t& ts,
                       nlohmann::json payload = nlohmann::json::object(), const std::string& ver = "ipc/1.1") {
    const std::string raw = nlohmann::json{{"schema_version", ver}, {"type", type}, {"correlation_id", cid},
                                           {"ts_ms", ts++}, {"payload", std::move(payload)}}.dump();
    req.send(zmq::buffer(raw), zmq::send_flags::none);
    zmq::message_t rep;
    return req.recv(rep, zmq::recv_flags::none) ? nlohmann::json::parse(rep.to_string(), nullptr, false) : nlohmann::json::object();
}

std::array<double, 16> Mul4(const std::array<double, 16>& a, const std::array<double, 16>& b) {
    std::array<double, 16> c{};
    for (std::size_t r = 0; r < 4u; ++r)
        for (std::size_t k = 0; k < 4u; ++k)
            for (std::size_t j = 0; j < 4u; ++j) c[r * 4u + j] += a[r * 4u + k] * b[k * 4u + j];
    c[12] = c[13] = c[14] = 0.0; c[15] = 1.0; return c;
}
std::array<double, 16> MakeSe3Deg(const std::array<double, 3>& xyz, const std::array<double, 3>& rpy_deg) {
    const double r = rpy_deg[0] * kDegToRad, p = rpy_deg[1] * kDegToRad, y = rpy_deg[2] * kDegToRad;
    const double cr = std::cos(r), sr = std::sin(r), cp = std::cos(p), sp = std::sin(p), cy = std::cos(y), sy = std::sin(y);
    return {cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, xyz[0],
            sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, xyz[1],
            -sp, cp * sr, cp * cr, xyz[2], 0.0, 0.0, 0.0, 1.0};
}

struct ThreadJoinGuard {
    std::atomic<bool>& stop_flag;
    std::thread& thr;
    ~ThreadJoinGuard() noexcept {
        stop_flag.store(true, std::memory_order_release);
        if (thr.joinable()) thr.join();
    }
};

void CleanNegativeZerosJson(nlohmann::json& j) {
    if (j.is_number_float()) {
        const double v = j.get<double>();
        if (v == 0.0) j = 0.0;
    } else if (j.is_array()) {
        for (auto& el : j) CleanNegativeZerosJson(el);
    } else if (j.is_object()) {
        for (auto it = j.begin(); it != j.end(); ++it) CleanNegativeZerosJson(it.value());
    }
}

bool TryReadStrictPosU64(const nlohmann::json& j, const char* key, uint64_t& out) noexcept {
    const auto it = j.find(key);
    if (it == j.end() || it->is_boolean() || !it->is_number_integer()) return false;
    if (it->is_number_unsigned()) {
        const uint64_t v = it->get<uint64_t>();
        if (v == 0ULL) return false;
        out = v;
        return true;
    }
    const int64_t s = it->get<int64_t>();
    if (s <= 0) return false;
    out = static_cast<uint64_t>(s);
    return true;
}

struct VerifiedWorkcellFixtureB22 {
    std::string raw_json;
    nlohmann::json doc;
    robotcontroller::planning::TeachingWorldHandle handle;
};

VerifiedWorkcellFixtureB22 LoadVerifiedWorkcellB22Fixture() {
#ifdef ROBOTCONTROLLER_FIXTURE_DIR
    const auto p = std::filesystem::path(ROBOTCONTROLLER_FIXTURE_DIR) / "teaching" / "verified-workcell-b22.json";
#else
    const auto p = std::filesystem::path(__FILE__).parent_path() / "fixtures" / "teaching" / "verified-workcell-b22.json";
#endif
    VerifiedWorkcellFixtureB22 fx{};
    std::ifstream ifs(p, std::ios::binary);
    EXPECT_TRUE(ifs.is_open()) << p.string();
    std::ostringstream oss;
    oss << ifs.rdbuf();
    fx.raw_json = oss.str();
    fx.doc = nlohmann::json::parse(fx.raw_json, nullptr, false);
    EXPECT_TRUE(fx.doc.is_object());
    std::string det;
    robotcontroller::planning::TeachingWorldValidationPolicy pol{};
    pol.require_sim_phase1 = true;
    pol.require_fixture = true;
    pol.require_clamp = true;
    pol.required_object_ids = {"part_A", "fixture_B", "clamp_C"};
    EXPECT_EQ(robotcontroller::planning::BuildVerifiedTeachingWorldSnapshot(fx.raw_json, 5000000000ULL, pol, fx.handle, &det),
              robotcontroller::planning::TeachingWorldStatus::OK) << det;
    EXPECT_NE(fx.handle, nullptr);
    if (fx.handle != nullptr) { EXPECT_TRUE(robotcontroller::planning::VerifyTeachingWorldDigestIntegrity(*fx.handle)); }
    return fx;
}

nlohmann::json HandleMockSetWorldSnapshot(const nlohmann::json& pl, const std::string& target_wp_frame,
                                          const VerifiedWorkcellFixtureB22& fx, std::array<double, 16>& io_world_wp,
                                          nlohmann::json& io_last_world_snap) {
    try {
        if (!pl.is_object() || fx.handle == nullptr || !fx.doc.is_object() || !fx.doc.contains("snapshot")) {
            return {{"ok", false}, {"error_code", "INVALID_PAYLOAD"}, {"detail", "invalid_request_or_fixture"}};
        }
        const auto ws_it = pl.find("world_snapshot");
        if (ws_it == pl.end() || !ws_it->is_object()) {
            return {{"ok", false}, {"error_code", "INVALID_PAYLOAD"}, {"detail", "missing_world_snapshot"}};
        }
        const auto& ws = *ws_it;
        const auto sv_it = ws.find("schema_version");
        if (sv_it == ws.end() || !sv_it->is_string() || sv_it->get<std::string>() != "world-snapshot/0.1") {
            return {{"ok", false}, {"error_code", "INVALID_PAYLOAD"}, {"detail", "invalid_world_snapshot_schema"}};
        }
        uint64_t rev = 0ULL;
        if (!TryReadStrictPosU64(ws, "scene_revision", rev)) {
            return {{"ok", false}, {"error_code", "INVALID_PAYLOAD"}, {"detail", "invalid_scene_revision"}};
        }
        bool has_wid = false;
        std::string wid;
        if (const auto wit = pl.find("world_id"); wit != pl.end()) {
            if (!wit->is_string() || wit->get<std::string>().empty()) {
                return {{"ok", false}, {"error_code", "INVALID_PAYLOAD"}, {"detail", "invalid_world_id"}};
            }
            has_wid = true;
            wid = wit->get<std::string>();
        }
        bool has_cal_rev = false;
        uint64_t cal_rev = 0ULL;
        if (pl.contains("calibration_revision")) {
            if (!TryReadStrictPosU64(pl, "calibration_revision", cal_rev)) {
                return {{"ok", false}, {"error_code", "INVALID_PAYLOAD"}, {"detail", "invalid_calibration_revision"}};
            }
            has_cal_rev = true;
        }
        std::array<double, 16> staged_wp = io_world_wp;
        bool updated_wp = false;
        bool has_target_frame = false;
        bool has_wp_b22_frame = false;
        if (const auto fit = ws.find("frames"); fit != ws.end()) {
            if (!fit->is_array()) {
                return {{"ok", false}, {"error_code", "INVALID_PAYLOAD"}, {"detail", "invalid_frames_array"}};
            }
            for (const auto& f : *fit) {
                if (!f.is_object()) {
                    return {{"ok", false}, {"error_code", "INVALID_PAYLOAD"}, {"detail", "non_object_frame"}};
                }
                const auto fid_it = f.find("frame_id");
                if (fid_it == f.end() || !fid_it->is_string() || fid_it->get<std::string>().empty()) {
                    return {{"ok", false}, {"error_code", "INVALID_PAYLOAD"}, {"detail", "invalid_frame_id"}};
                }
                const std::string fid = fid_it->get<std::string>();
                if (fid == "wp_b22") has_wp_b22_frame = true;
                if (fid == target_wp_frame) {
                    has_target_frame = true;
                    const auto tf_it = f.find("transform_parent_to_frame");
                    if (tf_it == f.end() || !tf_it->is_array() || tf_it->size() != 16u) {
                        return {{"ok", false}, {"error_code", "INVALID_PAYLOAD"}, {"detail", "invalid_frame_transform"}};
                    }
                    std::array<double, 16> cand{};
                    for (std::size_t i = 0; i < 16u; ++i) {
                        const auto& v = (*tf_it)[i];
                        if (v.is_boolean() || !v.is_number()) {
                            return {{"ok", false}, {"error_code", "INVALID_PAYLOAD"}, {"detail", "non_numeric_transform_element"}};
                        }
                        const double dv = v.get<double>();
                        if (!std::isfinite(dv)) {
                            return {{"ok", false}, {"error_code", "INVALID_PAYLOAD"}, {"detail", "non_finite_transform_element"}};
                        }
                        cand[i] = (dv == 0.0) ? 0.0 : dv;
                    }
                    staged_wp = cand;
                    updated_wp = true;
                }
            }
        }
        nlohmann::json ws_clean = ws;
        CleanNegativeZerosJson(ws_clean);
        const std::string ws_canon = ws_clean.dump(-1, ' ', false, nlohmann::json::error_handler_t::strict);
        const std::string snap_sha = robotcontroller::planning::ComputeSha256Hex(ws_canon.data(), ws_canon.size());

        // Commit staged transform and maintain a valid full reply snapshot (no dangling frame refs when legacy caller omits obstacles).
        if (updated_wp) io_world_wp = staged_wp;
        nlohmann::json next_snap = ws_clean;
        if (!next_snap.contains("frames") || !next_snap["frames"].is_array()) {
            next_snap["frames"] = nlohmann::json::array();
        }
        if (!next_snap.contains("obstacles") || !next_snap["obstacles"].is_array() || next_snap["obstacles"].empty()) {
            nlohmann::json backfilled = fx.doc["snapshot"]["obstacles"];
            if (has_target_frame && target_wp_frame != "wp_b22") {
                for (auto& obs : backfilled) {
                    if (obs.is_object() && obs.contains("frame_id") && obs["frame_id"].is_string() &&
                        obs["frame_id"].get<std::string>() == "wp_b22") {
                        obs["frame_id"] = target_wp_frame;
                    }
                }
            } else if (!has_wp_b22_frame) {
                for (const auto& f : fx.doc["snapshot"]["frames"]) next_snap["frames"].push_back(f);
            }
            next_snap["obstacles"] = std::move(backfilled);
        }
        if (!next_snap.contains("units") || !next_snap["units"].is_object()) {
            next_snap["units"] = fx.doc["snapshot"]["units"];
        }
        io_last_world_snap = std::move(next_snap);

        nlohmann::json ack = {{"ok", true}, {"scene_revision", rev}, {"snapshot_sha256", snap_sha}};
        if (has_wid) ack["world_id"] = wid;
        if (has_cal_rev) ack["calibration_revision"] = cal_rev;
        return ack;
    } catch (...) {
        return {{"ok", false}, {"error_code", "INVALID_PAYLOAD"}, {"detail", "set_world_snapshot_exception"}};
    }
}

nlohmann::json MakeReplyWorldSnapshot(const nlohmann::json& last_world_snap, uint64_t ts_ns) {
    nlohmann::json out = last_world_snap;
    out["ts_ns"] = ts_ns;
    return out;
}
}  // namespace

TEST(B22CanaryAutonomyIpcTest, EndToEndCanaryShadowTemplateLifecycleAndEightGateAutonomy) {
    const auto scratch = std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) /
                         ("b22u4_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    const auto jobs_dir = scratch / "jobs", tools_dir = scratch / "tools", data_dir = scratch / "data";
    std::filesystem::create_directories(jobs_dir); std::filesystem::create_directories(tools_dir);

    zmq::context_t zctx(1);
    zmq::socket_t perc_rep(zctx, zmq::socket_type::rep);
    perc_rep.set(zmq::sockopt::linger, 0); perc_rep.bind("tcp://127.0.0.1:0");
    const std::string perc_ep = perc_rep.get(zmq::sockopt::last_endpoint);

    std::atomic<bool> stop_perc{false};
    std::atomic<bool> omit_bead_sha{false};
    std::atomic<bool> stale_locate_ts{false};
    std::atomic<bool> stale_bead_ts{false};
    std::string active_ver = "0.1.0", active_sha(64, 'a'), canary_ver, canary_sha, prev_ver, prev_sha;
    bool has_canary = false, has_prev = false, shadow_enabled = true;
    uint32_t shadow_budget_ms = 120u;
    uint64_t reg_rev = 1ULL, shadow_completed = 0ULL;
    const auto fx_world = LoadVerifiedWorkcellB22Fixture();
    ASSERT_NE(fx_world.handle, nullptr);
    std::array<double, 16> world_wp{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    nlohmann::json last_world_snap = fx_world.doc["snapshot"];

    std::thread perc_thr([&]() {
        while (!stop_perc.load(std::memory_order_acquire)) {
            zmq::pollitem_t item{perc_rep.handle(), 0, ZMQ_POLLIN, 0};
            zmq::poll(&item, 1, std::chrono::milliseconds(5));
            if ((item.revents & ZMQ_POLLIN) == 0) continue;
            zmq::message_t msg;
            if (!perc_rep.recv(msg, zmq::recv_flags::dontwait)) continue;
            try {
            const auto r = nlohmann::json::parse(msg.to_string(), nullptr, false);
            if (!r.is_object()) continue;
            const std::string cid = r.value("correlation_id", ""), t = r.value("type", "");
            const nlohmann::json empty_pl = nlohmann::json::object();
            const auto& pl = (r.contains("payload") && r["payload"].is_object()) ? r["payload"] : empty_pl;
            auto mk_reg = [&]() {
                nlohmann::json o = {
                    {"ok", true}, {"revision", reg_rev},
                    {"active", {{"model_id", "ransac_fillet_v1"}, {"model_version", active_ver}, {"manifest_sha256", active_sha}, {"lane", "active"}}},
                    {"has_canary", has_canary}, {"has_previous", has_prev},
                    {"shadow_enabled", shadow_enabled}, {"shadow_budget_ms", shadow_budget_ms},
                    {"shadow_completed", shadow_completed}, {"shadow_faults", 0}};
                if (has_canary) o["canary"] = {{"model_id", "ransac_fillet_v1"}, {"model_version", canary_ver}, {"manifest_sha256", canary_sha}, {"lane", "canary"}};
                if (has_prev) o["previous"] = {{"model_id", "ransac_fillet_v1"}, {"model_version", prev_ver}, {"manifest_sha256", prev_sha}, {"lane", "previous"}};
                return o;
            };
            auto send_rep = [&](const char* rtype, nlohmann::json body) {
                const std::string s = nlohmann::json{{"schema_version", "perception-ipc/0.1"}, {"type", rtype}, {"correlation_id", cid}, {"ts_ms", 1}, {"payload", std::move(body)}}.dump();
                perc_rep.send(zmq::buffer(s), zmq::send_flags::none);
            };
            if (t == "GET_MODEL_REGISTRY") send_rep("MODEL_REGISTRY", mk_reg());
            else if (t == "SET_CANARY_SHADOW_MODE") {
                shadow_enabled = pl.value("enabled", true); shadow_budget_ms = pl.value("budget_ms", 120u);
                send_rep("CANARY_SHADOW_MODE_UPDATED", {{"ok", true}, {"enabled", shadow_enabled}, {"budget_ms", shadow_budget_ms}, {"has_canary", has_canary}});
            } else if (t == "REGISTER_CANARY_MODEL") {
                canary_ver = pl.value("model_version", "0.2.0"); canary_sha = pl.value("manifest_sha256", std::string(64, 'b'));
                has_canary = true; ++reg_rev;
                send_rep("CANARY_MODEL_REGISTERED", mk_reg());
            } else if (t == "PROMOTE_CANARY_MODEL") {
                prev_ver = active_ver; prev_sha = active_sha; active_ver = canary_ver; active_sha = canary_sha;
                has_prev = true; has_canary = false; ++reg_rev;
                send_rep("MODEL_PROMOTED", mk_reg());
            } else if (t == "ROLLBACK_MODEL") {
                active_ver = prev_ver; active_sha = prev_sha; has_prev = false; ++reg_rev;
                send_rep("MODEL_ROLLED_BACK", mk_reg());
            } else if (t == "SET_WORLD_SNAPSHOT") {
                const auto ack = HandleMockSetWorldSnapshot(pl, "wp_b22", fx_world, world_wp, last_world_snap);
                send_rep(ack.value("ok", false) ? "WORLD_SNAPSHOT_ACK" : "ERROR", ack);
            } else if (t == "LOCATE_WORKPIECE_6D") {
                std::array<double, 3> ox{0, 0, 0}, orpy{0, 0, 0};
                if (pl.contains("synthetic_offset_xyz_mm")) for (std::size_t i = 0; i < 3u; ++i) ox[i] = pl["synthetic_offset_xyz_mm"][i].get<double>();
                if (pl.contains("synthetic_offset_rpy_deg")) for (std::size_t i = 0; i < 3u; ++i) orpy[i] = pl["synthetic_offset_rpy_deg"][i].get<double>();
                const auto t_meas = Mul4(world_wp, MakeSe3Deg(ox, orpy));
                if (shadow_enabled && has_canary) ++shadow_completed;
                const uint64_t raw_ns = robotcontroller::dataplane::DefaultMonotonicNowNs();
                const uint64_t now_ns = (stale_locate_ts.load(std::memory_order_acquire) && raw_ns > 5000000000ULL) ? (raw_ns - 5000000000ULL) : raw_ns;
                send_rep("WORKPIECE_POSE_PROPOSAL", {
                    {"ok", true},
                    {"workpiece_pose_proposal", {
                        {"proposal_id", "wp6d_1"}, {"workpiece_frame_id", pl.value("workpiece_frame_id", "wp_b22")},
                        {"review_status", "proposal"}, {"model_id", "icp_6d"}, {"model_version", active_ver}, {"model_sha256", active_sha},
                        {"ts_ns", now_ns},
                        {"T_base_workpiece", t_meas}, {"confidence", 0.96}, {"inlier_ratio", 0.92}, {"icp_rms_mm", 0.18}, {"latency_ms", 14.0}}},
                    {"world_snapshot", MakeReplyWorldSnapshot(last_world_snap, now_ns)}});
            } else if (t == "INSPECT_WELD_BEAD") {
                const std::string preset = pl.value("bead_preset", "iso5817_pass");
                const std::string qcls = (preset == "underfill_rework") ? "REWORK_CAP_PROPOSAL"
                                       : ((preset == "undercut_reject" || preset == "cold_lap_reject") ? "REJECT_DEFECT" : "PASS_QUALITY");
                const bool rwp = (qcls == "REWORK_CAP_PROPOSAL");
                const uint64_t raw_bns = robotcontroller::dataplane::DefaultMonotonicNowNs();
                const uint64_t bead_ns = (stale_bead_ts.load(std::memory_order_acquire) && raw_bns > 5000000000ULL) ? (raw_bns - 5000000000ULL) : raw_bns;
                nlohmann::json bdoc = {
                    {"proposal_id", "beadqa_mock"}, {"seam_id", pl.value("seam_id", "autonomy_bead_01")},
                    {"workpiece_frame_id", pl.value("workpiece_frame_id", "wp_b22")}, {"review_status", "proposal"},
                    {"quality_class", qcls}, {"rework_permitted", rwp}, {"defect_reason", preset},
                    {"model_id", "postweld_bead_inspector_v1"}, {"model_version", active_ver}, {"ts_ns", bead_ns},
                    {"max_undercut_mm", (qcls == "REJECT_DEFECT") ? 1.1 : 0.1}};
                if (!omit_bead_sha.load(std::memory_order_acquire)) bdoc["model_sha256"] = active_sha;
                send_rep("WELD_BEAD_INSPECTION", {
                    {"ok", true}, {"weld_bead_inspection", std::move(bdoc)},
                    {"world_snapshot", MakeReplyWorldSnapshot(last_world_snap, bead_ns)}});
            } else {
                send_rep("ERROR", {{"ok", false}, {"error_code", "UNSUPPORTED_COMMAND"}});
            }
            } catch (...) {
                const std::string s = nlohmann::json{{"schema_version", "perception-ipc/0.1"}, {"type", "ERROR"}, {"correlation_id", ""}, {"ts_ms", 1}, {"payload", {{"ok", false}, {"error_code", "INTERNAL_ERROR"}}}}.dump();
                perc_rep.send(zmq::buffer(s), zmq::send_flags::none);
            }
        }
    });
    ThreadJoinGuard perc_guard{stop_perc, perc_thr};

    ControllerDaemonConfig cfg{};
    cfg.rep_endpoint = "tcp://127.0.0.1:0"; cfg.pub_endpoint = "tcp://127.0.0.1:0";
    cfg.packages_dir = ROBOTCONTROLLER_FIXTURE_DIR; cfg.jobs_dir = jobs_dir; cfg.tools_dir = tools_dir;
    cfg.data_root = data_dir; cfg.session_id = "sess_b22u4"; cfg.perception_rep_endpoint = perc_ep;
    ControllerDaemonHost host(cfg);
    ASSERT_EQ(host.StartAsync(), DaemonStatus::OK);

    zmq::socket_t req(zctx, zmq::socket_type::req);
    req.set(zmq::sockopt::linger, 0); req.set(zmq::sockopt::rcvtimeo, 5000); req.set(zmq::sockopt::sndtimeo, 5000);
    req.connect(host.BoundRepEndpoint());
    int64_t ts = 1000;

    ASSERT_EQ(SendIpc(req, "HELLO", "h1", ts).value("type", ""), "HELLO_ACK");
    ASSERT_EQ(SendIpc(req, "SELECT_ROBOT_MODEL", "m1", ts, {{"model_id", "robot_package_e2_valid"}}).value("type", ""), "SELECT_ROBOT_MODEL_ACK");
    ASSERT_EQ(SendIpc(req, "START_HOMING", "hm1", ts, {{"speed_scale", 0.20}}).value("type", ""), "HOMING_STATE");
    for (int k = 0; k < 100; ++k) {
        const auto st = SendIpc(req, "GET_STATUS", "st" + std::to_string(k), ts);
        if (st["payload"].value("is_homed", false) && st["payload"].value("runner_state", "") == "IDLE") break;
        std::this_thread::sleep_for(std::chrono::milliseconds(15));
    }

    // 1. Canary register + shadow mode toggle
    const std::string csha(64, 'b'), vsha(64, 'c');
    EXPECT_EQ(SendIpc(req, "REGISTER_CANARY_MODEL", "rc0", ts, {{"operator_confirmed", false}}).value("type", ""), "ERROR");
    const auto rc1 = SendIpc(req, "REGISTER_CANARY_MODEL", "rc1", ts, {
        {"operator_confirmed", true}, {"model_id", "ransac_fillet_v1"}, {"model_version", "0.2.0"},
        {"manifest_sha256", csha}, {"validation_report_sha256", vsha}, {"safety_regression_passed", true},
        {"holdout_rms_mm", 0.18}, {"holdout_intervention_rate", 0.04}});
    ASSERT_EQ(rc1.value("type", ""), "CANARY_MODEL_REGISTERED") << rc1.dump();
    EXPECT_EQ(SendIpc(req, "SET_CANARY_SHADOW_MODE", "sh_bad", ts, {{"enabled", true}, {"budget_ms", 999}}).value("type", ""), "ERROR");
    const auto sh_ok = SendIpc(req, "SET_CANARY_SHADOW_MODE", "sh1", ts, {{"enabled", true}, {"budget_ms", 150}});
    ASSERT_EQ(sh_ok.value("type", ""), "CANARY_SHADOW_MODE_UPDATED");
    EXPECT_TRUE(sh_ok["payload"].value("enabled", false));

    // 2. Calibrate workpiece frame wp_b22 at home TCP + verify payload
    const auto jp0 = SendIpc(req, "GET_JOINT_POSITIONS", "jp_tcp", ts);
    ASSERT_EQ(jp0.value("type", ""), "JOINT_POSITIONS") << jp0.dump();
    const auto tcp = jp0["payload"]["tcp_xyz_mm"];
    const double tx = tcp[0].get<double>(), ty = tcp[1].get<double>(), tz = tcp[2].get<double>();
    const auto rpy = jp0["payload"]["tcp_rpy_rad"];
    ASSERT_EQ(SendIpc(req, "START_BASE_CALIBRATION", "bc0", ts, {{"frame_id", "wp_b22"}}).value("type", ""), "BASE_CALIBRATION_STARTED");
    ASSERT_EQ(SendIpc(req, "RECORD_BASE_POINT", "bc1", ts, {{"point_base_mm", {tx, ty, tz}}}).value("type", ""), "BASE_POINT_RECORDED");
    ASSERT_EQ(SendIpc(req, "RECORD_BASE_POINT", "bc2", ts, {{"point_base_mm", {tx + 50.0, ty, tz}}}).value("type", ""), "BASE_POINT_RECORDED");
    ASSERT_EQ(SendIpc(req, "RECORD_BASE_POINT", "bc3", ts, {{"point_base_mm", {tx, ty + 50.0, tz}}}).value("type", ""), "BASE_POINT_RECORDED");
    ASSERT_EQ(SendIpc(req, "FINISH_BASE_CALIBRATION", "bc4", ts).value("type", ""), "BASE_CALIBRATION_FINISHED");
    const auto pl_ok = SendIpc(req, "CONFIGURE_TOOL_PAYLOAD", "pl1", ts, {
        {"mass_kg", 2.5}, {"cog_xyz_mm", {0.0, 0.0, 45.0}}, {"principal_inertia_kgm2", {0.01, 0.01, 0.01}}, {"load_verified", true}});
    ASSERT_EQ(pl_ok.value("type", ""), "TOOL_PAYLOAD_CONFIGURED") << pl_ok.dump();
    ASSERT_EQ(SendIpc(req, "SET_WELD_RECIPE", "wr1", ts, {
        {"recipe_id", "mig_steel"}, {"wire_feed_mm_min", 6000.0}, {"voltage_v", 21.0}, {"current_a", 180.0}, {"travel_speed_mm_s", 80.0},
        {"preflow_ms", 2.0}, {"postflow_ms", 2.0}}).value("type", ""), "WELD_RECIPE_ACK");

    // 3. Register DRAFT SkillTemplate -> Verify 64 corners -> Freeze with 2-step approval
    const std::string sf_json = nlohmann::json{
        {"schema_version", "skill-flow/1.0"}, {"program_id", "sf_b22u4"}, {"module_name", "B22U4"},
        {"nodes", {
            {{"type", "lin"}, {"node_id", "n1"}, {"target_xyz_rpy_mm_rad", {tx + 5.0, ty, tz, rpy[0], rpy[1], rpy[2]}}, {"speed_mm_s", 100.0}},
            {{"type", "arc_start"}, {"node_id", "n2"}, {"recipe_id", "mig_steel"}},
            {{"type", "lin"}, {"node_id", "n3"}, {"target_xyz_rpy_mm_rad", {tx + 14.0, ty, tz, rpy[0], rpy[1], rpy[2]}}, {"speed_mm_s", 80.0}},
            {{"type", "arc_end"}, {"node_id", "n4"}}
        }}}.dump();
    const auto reg_t = SendIpc(req, "REGISTER_SKILL_TEMPLATE", "rt1", ts, {
        {"template_id", "bracket_u4"}, {"skill_flow_json", sf_json}, {"workpiece_frame_id", "wp_b22"},
        {"allowed_pose_envelope", {{"dx_max_mm", 6.0}, {"dy_max_mm", 6.0}, {"dz_max_mm", 4.0}, {"droll_max_deg", 2.0}, {"dpitch_max_deg", 2.0}, {"dyaw_max_deg", 3.0}}}});
    ASSERT_EQ(reg_t.value("type", ""), "SKILL_TEMPLATE_REGISTERED") << reg_t.dump();
    EXPECT_EQ(reg_t["payload"]["template"].value("status", ""), "DRAFT_PROPOSAL");

    // DRAFT forbidden in AUTO!
    ASSERT_EQ(SendIpc(req, "SET_OPERATION_MODE", "m_auto", ts, {{"mode", "AUTO"}}).value("type", ""), "OPERATION_MODE_CHANGED");
    const auto draft_run = SendIpc(req, "RUN_APPROVED_SKILL_AUTONOMOUS", "run_draft", ts, {{"template_id", "bracket_u4"}});
    EXPECT_EQ(draft_run.value("type", ""), "ERROR");
    EXPECT_EQ(draft_run["payload"].value("detail", ""), "TEMPLATE_CONTEXT_DRIFT");

    // Verify 64-corner envelope & freeze with 2-step flags
    const auto ver_t = SendIpc(req, "VERIFY_SKILL_TEMPLATE_ENVELOPE", "vt1", ts, {{"template_id", "bracket_u4"}});
    ASSERT_EQ(ver_t.value("type", ""), "SKILL_TEMPLATE_ENVELOPE_VERIFIED") << ver_t.dump();
    EXPECT_EQ(ver_t["payload"]["verification"].value("corners_checked", 0u), 64u);
    EXPECT_EQ(SendIpc(req, "FREEZE_SKILL_TEMPLATE", "fr0", ts, {{"template_id", "bracket_u4"}, {"preview_3d_confirmed", true}, {"operator_freeze_confirmed", false}}).value("type", ""), "ERROR");
    const auto frz = SendIpc(req, "FREEZE_SKILL_TEMPLATE", "fr1", ts, {{"template_id", "bracket_u4"}, {"preview_3d_confirmed", true}, {"operator_freeze_confirmed", true}});
    ASSERT_EQ(frz.value("type", ""), "SKILL_TEMPLATE_FROZEN") << frz.dump();
    EXPECT_EQ(frz["payload"]["template"].value("status", ""), "APPROVED_FROZEN");

    // 4. Multi-part consecutive AUTO cycles via LIVE INSPECT_WELD_BEAD (0 manual ACCEPT clicks!) + trim clamp + envelope reject + rework latch + T1 ack + model drift
    // BLOCKER-1 regression: raw bead_qa_verdicts MUST be rejected fail-closed INVALID_PAYLOAD!
    const auto r_forbid = SendIpc(req, "RUN_APPROVED_SKILL_AUTONOMOUS", "auto_forbid_qa", ts, {
        {"template_id", "bracket_u4"}, {"bead_qa_verdicts", {"PASS_QUALITY"}}});
    EXPECT_EQ(r_forbid.value("type", ""), "ERROR");
    EXPECT_EQ(r_forbid["payload"].value("error_code", ""), "INVALID_PAYLOAD");

    const auto r1 = SendIpc(req, "RUN_APPROVED_SKILL_AUTONOMOUS", "auto1", ts, {
        {"template_id", "bracket_u4"}, {"synthetic_offset_xyz_mm", {2.0, -1.5, 0.5}}, {"synthetic_offset_rpy_deg", {0.5, -0.4, 0.8}},
        {"bead_qa_preset", "iso5817_pass"}});
    ASSERT_EQ(r1.value("type", ""), "APPROVED_SKILL_AUTONOMOUS_RESULT") << r1.dump();
    EXPECT_EQ(r1["payload"].value("autonomous_passes", 0ULL), 1ULL);

    const auto r2 = SendIpc(req, "RUN_APPROVED_SKILL_AUTONOMOUS", "auto2", ts, {
        {"template_id", "bracket_u4"}, {"synthetic_offset_xyz_mm", {-2.5, 2.0, -1.0}},
        {"trim_request", {{"wire_feed_trim", 0.45}, {"voltage_trim", -0.35}, {"travel_speed_trim", 0.10}}},
        {"bead_qa_presets", {"underfill_rework", "iso5817_pass"}}});
    ASSERT_EQ(r2.value("type", ""), "APPROVED_SKILL_AUTONOMOUS_RESULT") << r2.dump();
    EXPECT_TRUE(r2["payload"]["autonomy_report"].value("trim_clamped", false));
    EXPECT_EQ(r2["payload"]["autonomy_report"].value("rework_passes_used", 0u), 1u);
    EXPECT_EQ(r2["payload"].value("autonomous_passes", 0ULL), 2ULL);

    // G2 Envelope reject
    const auto r_env = SendIpc(req, "RUN_APPROVED_SKILL_AUTONOMOUS", "auto_env", ts, {
        {"template_id", "bracket_u4"}, {"synthetic_offset_xyz_mm", {9.5, 0.0, 0.0}}});
    EXPECT_EQ(r_env.value("type", ""), "ERROR");
    EXPECT_EQ(r_env["payload"].value("detail", ""), "POSE_OUTSIDE_APPROVED_ENVELOPE");

    // G6 2nd live rework fail latches until 2-step MANUAL_T1 ack
    const auto r_g6 = SendIpc(req, "RUN_APPROVED_SKILL_AUTONOMOUS", "auto_g6", ts, {
        {"template_id", "bracket_u4"}, {"bead_qa_presets", {"underfill_rework", "underfill_rework"}}});
    EXPECT_EQ(r_g6.value("type", ""), "ERROR");
    EXPECT_EQ(r_g6["payload"].value("detail", ""), "REWORK_BUDGET_EXHAUSTED_T1_REQUIRED");
    EXPECT_TRUE(r_g6["payload"]["autonomy_report"].value("bead_reject_latched", false));
    EXPECT_EQ(SendIpc(req, "RUN_APPROVED_SKILL_AUTONOMOUS", "auto_blk", ts, {{"template_id", "bracket_u4"}})["payload"].value("detail", ""), "BEAD_REJECT_LATCHED_T1_REQUIRED");
    EXPECT_EQ(SendIpc(req, "ACK_AUTONOMY_BEAD_REJECT", "ack_bad_m", ts, {{"visual_inspection_confirmed", true}, {"operator_reset_confirmed", true}}).value("type", ""), "ERROR");
    ASSERT_EQ(SendIpc(req, "SET_OPERATION_MODE", "m_t1", ts, {{"mode", "MANUAL_T1"}}).value("type", ""), "OPERATION_MODE_CHANGED");
    ASSERT_EQ(SendIpc(req, "ACK_AUTONOMY_BEAD_REJECT", "ack_ok", ts, {{"visual_inspection_confirmed", true}, {"operator_reset_confirmed", true}}).value("type", ""), "AUTONOMY_BEAD_REJECT_ACKED");

    // G1 Drift on PROMOTE_CANARY_MODEL -> restores after ROLLBACK_MODEL!
    ASSERT_EQ(SendIpc(req, "PROMOTE_CANARY_MODEL", "pr1", ts, {{"operator_confirmed", true}}).value("type", ""), "MODEL_PROMOTED");
    ASSERT_EQ(SendIpc(req, "SET_OPERATION_MODE", "m_auto2", ts, {{"mode", "AUTO"}}).value("type", ""), "OPERATION_MODE_CHANGED");
    const auto r_drift = SendIpc(req, "RUN_APPROVED_SKILL_AUTONOMOUS", "auto_drift", ts, {{"template_id", "bracket_u4"}});
    EXPECT_EQ(r_drift.value("type", ""), "ERROR");
    EXPECT_EQ(r_drift["payload"].value("detail", ""), "TEMPLATE_CONTEXT_DRIFT");
    ASSERT_EQ(SendIpc(req, "ROLLBACK_MODEL", "rb1", ts, {{"operator_confirmed", true}}).value("type", ""), "MODEL_ROLLED_BACK");
    const auto r_resumed = SendIpc(req, "RUN_APPROVED_SKILL_AUTONOMOUS", "auto_res", ts, {{"template_id", "bracket_u4"}});
    ASSERT_EQ(r_resumed.value("type", ""), "APPROVED_SKILL_AUTONOMOUS_RESULT") << r_resumed.dump();

    // 5. Regression hardening checks (C3a..C3f):
    // C3d: uint64->uint32 truncation & non-object envelope/trim MUST be rejected with INVALID_PAYLOAD
    EXPECT_EQ(SendIpc(req, "REGISTER_SKILL_TEMPLATE", "reg_trunc", ts, {
        {"template_id", "bad_trunc"}, {"skill_flow_json", sf_json}, {"workpiece_frame_id", "wp_b22"},
        {"autonomy_limits", {{"max_autonomous_rework_passes", 4294967297ULL}}}}).value("type", ""), "ERROR");
    EXPECT_EQ(SendIpc(req, "REGISTER_SKILL_TEMPLATE", "reg_bad_env", ts, {
        {"template_id", "bad_env"}, {"skill_flow_json", sf_json}, {"workpiece_frame_id", "wp_b22"},
        {"allowed_pose_envelope", "not_an_object"}}).value("type", ""), "ERROR");
    EXPECT_EQ(SendIpc(req, "RUN_APPROVED_SKILL_AUTONOMOUS", "run_bad_trim", ts, {
        {"template_id", "bracket_u4"}, {"trim_request", "bad"}}).value("type", ""), "ERROR");

    // C3b: Drift between REGISTER_SKILL_TEMPLATE and FREEZE_SKILL_TEMPLATE MUST fail closed TEMPLATE_CONTEXT_DRIFT
    ASSERT_EQ(SendIpc(req, "REGISTER_SKILL_TEMPLATE", "reg_dr", ts, {
        {"template_id", "drift_freeze_tpl"}, {"skill_flow_json", sf_json}, {"workpiece_frame_id", "wp_b22"},
        {"allowed_pose_envelope", {{"dx_max_mm", 6.0}, {"dy_max_mm", 6.0}, {"dz_max_mm", 4.0}, {"droll_max_deg", 2.0}, {"dpitch_max_deg", 2.0}, {"dyaw_max_deg", 3.0}}}}).value("type", ""), "SKILL_TEMPLATE_REGISTERED");
    ASSERT_EQ(SendIpc(req, "SET_OPERATION_MODE", "m_t1_dr", ts, {{"mode", "MANUAL_T1"}}).value("type", ""), "OPERATION_MODE_CHANGED");
    ASSERT_EQ(SendIpc(req, "CONFIGURE_TOOL_PAYLOAD", "pl_dr", ts, {
        {"mass_kg", 2.6}, {"cog_xyz_mm", {0.0, 0.0, 45.0}}, {"principal_inertia_kgm2", {0.01, 0.01, 0.01}}, {"load_verified", true}}).value("type", ""), "TOOL_PAYLOAD_CONFIGURED");
    const auto frz_dr = SendIpc(req, "FREEZE_SKILL_TEMPLATE", "fr_dr", ts, {
        {"template_id", "drift_freeze_tpl"}, {"preview_3d_confirmed", true}, {"operator_freeze_confirmed", true}});
    EXPECT_EQ(frz_dr.value("type", ""), "ERROR");
    EXPECT_EQ(frz_dr["payload"].value("detail", ""), "TEMPLATE_CONTEXT_DRIFT");
    // Fix3 regression: VERIFY_SKILL_TEMPLATE_ENVELOPE MUST also reject drifted template context!
    const auto ver_dr = SendIpc(req, "VERIFY_SKILL_TEMPLATE_ENVELOPE", "ver_dr", ts, {{"template_id", "drift_freeze_tpl"}});
    EXPECT_EQ(ver_dr.value("type", ""), "ERROR");
    EXPECT_EQ(ver_dr["payload"].value("detail", ""), "TEMPLATE_CONTEXT_DRIFT");
    // Fix3 regression: empty workpiece_frame_id in GET_SKILL_TEMPLATE_STATE rejected INVALID_PAYLOAD!
    const auto bad_q = SendIpc(req, "GET_SKILL_TEMPLATE_STATE", "gq_empty", ts, {{"workpiece_frame_id", ""}});
    EXPECT_EQ(bad_q.value("type", ""), "ERROR");
    EXPECT_EQ(bad_q["payload"].value("error_code", ""), "INVALID_PAYLOAD");

    // Re-register & freeze under updated payload revision for C3a ($USER_SAF) & C3f (live INSPECT_WELD_BEAD)
    ASSERT_EQ(SendIpc(req, "REGISTER_SKILL_TEMPLATE", "reg_v2", ts, {
        {"template_id", "bracket_u4_v2"}, {"skill_flow_json", sf_json}, {"workpiece_frame_id", "wp_b22"},
        {"allowed_pose_envelope", {{"dx_max_mm", 6.0}, {"dy_max_mm", 6.0}, {"dz_max_mm", 4.0}, {"droll_max_deg", 2.0}, {"dpitch_max_deg", 2.0}, {"dyaw_max_deg", 3.0}}}}).value("type", ""), "SKILL_TEMPLATE_REGISTERED");
    ASSERT_EQ(SendIpc(req, "FREEZE_SKILL_TEMPLATE", "fr_v2", ts, {
        {"template_id", "bracket_u4_v2"}, {"preview_3d_confirmed", true}, {"operator_freeze_confirmed", true}}).value("type", ""), "SKILL_TEMPLATE_FROZEN");
    // C3a: Open safety fence ($USER_SAF = false) MUST block AUTO execution fail-closed!
    ASSERT_EQ(SendIpc(req, "CONFIGURE_AUT_EXT_CELL", "saf_open", ts, {{"user_saf_closed", false}}).value("type", ""), "AUT_EXT_CELL_CONFIGURED");
    ASSERT_EQ(SendIpc(req, "SET_OPERATION_MODE", "m_auto_saf", ts, {{"mode", "AUTO"}}).value("type", ""), "OPERATION_MODE_CHANGED");
    const auto r_saf = SendIpc(req, "RUN_APPROVED_SKILL_AUTONOMOUS", "run_saf", ts, {{"template_id", "bracket_u4_v2"}});
    EXPECT_EQ(r_saf.value("type", ""), "ERROR");
    EXPECT_EQ(r_saf["payload"].value("detail", ""), "user_saf_open");
    ASSERT_EQ(SendIpc(req, "CONFIGURE_AUT_EXT_CELL", "saf_close", ts, {{"user_saf_closed", true}}).value("type", ""), "AUT_EXT_CELL_CONFIGURED");

    // C3f: Omitting bead_qa_verdicts on welding SkillFlow MUST invoke live INSPECT_WELD_BEAD (undercut_reject -> hard latch!)
    const auto r_live_rej = SendIpc(req, "RUN_APPROVED_SKILL_AUTONOMOUS", "run_live_rej", ts, {
        {"template_id", "bracket_u4_v2"}, {"bead_qa_preset", "undercut_reject"}});
    EXPECT_EQ(r_live_rej.value("type", ""), "ERROR");
    EXPECT_EQ(r_live_rej["payload"].value("detail", ""), "BEAD_REJECT_LATCHED_T1_REQUIRED");
    EXPECT_TRUE(r_live_rej["payload"]["autonomy_report"].value("bead_reject_latched", false));
    ASSERT_EQ(SendIpc(req, "SET_OPERATION_MODE", "m_t1_f2a", ts, {{"mode", "MANUAL_T1"}}).value("type", ""), "OPERATION_MODE_CHANGED");
    ASSERT_EQ(SendIpc(req, "ACK_AUTONOMY_BEAD_REJECT", "ack_f2a", ts, {{"visual_inspection_confirmed", true}, {"operator_reset_confirmed", true}}).value("type", ""), "AUTONOMY_BEAD_REJECT_ACKED");

    // BLOCKER-2 regression: arc_start nested inside "if" MUST still trigger live Gate G6 INSPECT_WELD_BEAD!
    const std::string sf_nested_if = nlohmann::json{
        {"schema_version", "skill-flow/1.0"}, {"program_id", "sf_nested_if"}, {"module_name", "NEST_IF"},
        {"nodes", {
            {{"type", "lin"}, {"node_id", "n1"}, {"target_xyz_rpy_mm_rad", {tx + 5.0, ty, tz, rpy[0], rpy[1], rpy[2]}}, {"speed_mm_s", 100.0}},
            {{"type", "if"}, {"node_id", "n_if"}, {"cond", {{"const_val", true}}},
             {"then_nodes", {
                 {{"type", "arc_start"}, {"node_id", "n_as"}, {"recipe_id", "mig_steel"}},
                 {{"type", "lin"}, {"node_id", "n_w"}, {"target_xyz_rpy_mm_rad", {tx + 12.0, ty, tz, rpy[0], rpy[1], rpy[2]}}, {"speed_mm_s", 80.0}},
                 {{"type", "arc_end"}, {"node_id", "n_ae"}}
             }}}
        }}}.dump();
    ASSERT_EQ(SendIpc(req, "REGISTER_SKILL_TEMPLATE", "reg_nif", ts, {
        {"template_id", "nested_if_tpl"}, {"skill_flow_json", sf_nested_if}, {"workpiece_frame_id", "wp_b22"},
        {"allowed_pose_envelope", {{"dx_max_mm", 4.0}, {"dy_max_mm", 4.0}, {"dz_max_mm", 3.0}, {"droll_max_deg", 1.5}, {"dpitch_max_deg", 1.5}, {"dyaw_max_deg", 2.0}}}}).value("type", ""), "SKILL_TEMPLATE_REGISTERED");
    ASSERT_EQ(SendIpc(req, "FREEZE_SKILL_TEMPLATE", "fr_nif", ts, {
        {"template_id", "nested_if_tpl"}, {"preview_3d_confirmed", true}, {"operator_freeze_confirmed", true}}).value("type", ""), "SKILL_TEMPLATE_FROZEN");
    ASSERT_EQ(SendIpc(req, "SET_OPERATION_MODE", "m_auto_nif", ts, {{"mode", "AUTO"}}).value("type", ""), "OPERATION_MODE_CHANGED");
    const auto r_nif = SendIpc(req, "RUN_APPROVED_SKILL_AUTONOMOUS", "run_nif", ts, {
        {"template_id", "nested_if_tpl"}, {"bead_qa_preset", "undercut_reject"}});
    EXPECT_EQ(r_nif.value("type", ""), "ERROR");
    EXPECT_EQ(r_nif["payload"].value("detail", ""), "BEAD_REJECT_LATCHED_T1_REQUIRED");
    EXPECT_TRUE(r_nif["payload"]["autonomy_report"].value("bead_reject_latched", false));
    ASSERT_EQ(SendIpc(req, "SET_OPERATION_MODE", "m_t1_nif", ts, {{"mode", "MANUAL_T1"}}).value("type", ""), "OPERATION_MODE_CHANGED");
    ASSERT_EQ(SendIpc(req, "ACK_AUTONOMY_BEAD_REJECT", "ack_nif", ts, {{"visual_inspection_confirmed", true}, {"operator_reset_confirmed", true}}).value("type", ""), "AUTONOMY_BEAD_REJECT_ACKED");

    // BLOCKER-3 regression: live INSPECT_WELD_BEAD with missing/empty model_sha256 MUST fail-closed INSPECTION_ERROR + hard-latch!
    ASSERT_EQ(SendIpc(req, "SET_OPERATION_MODE", "m_auto_nosha", ts, {{"mode", "AUTO"}}).value("type", ""), "OPERATION_MODE_CHANGED");
    omit_bead_sha.store(true, std::memory_order_release);
    const auto r_nosha = SendIpc(req, "RUN_APPROVED_SKILL_AUTONOMOUS", "run_nosha", ts, {
        {"template_id", "nested_if_tpl"}, {"bead_qa_preset", "iso5817_pass"}});
    omit_bead_sha.store(false, std::memory_order_release);
    EXPECT_EQ(r_nosha.value("type", ""), "ERROR");
    EXPECT_EQ(r_nosha["payload"].value("detail", ""), "BEAD_REJECT_LATCHED_T1_REQUIRED");
    EXPECT_TRUE(r_nosha["payload"]["autonomy_report"].value("bead_reject_latched", false));
    ASSERT_EQ(SendIpc(req, "SET_OPERATION_MODE", "m_t1_nosha", ts, {{"mode", "MANUAL_T1"}}).value("type", ""), "OPERATION_MODE_CHANGED");
    ASSERT_EQ(SendIpc(req, "ACK_AUTONOMY_BEAD_REJECT", "ack_nosha", ts, {{"visual_inspection_confirmed", true}, {"operator_reset_confirmed", true}}).value("type", ""), "AUTONOMY_BEAD_REJECT_ACKED");

    // MAJOR-7 regression: WELD_SET_DRY_RUN(true) before autonomous cycle MUST fail-closed MODE_FORBIDDEN!
    ASSERT_EQ(SendIpc(req, "WELD_SET_DRY_RUN", "dry_on", ts, {{"dry_run", true}}).value("type", ""), "WELD_DRY_RUN_UPDATED");
    ASSERT_EQ(SendIpc(req, "SET_OPERATION_MODE", "m_auto_dry", ts, {{"mode", "AUTO"}}).value("type", ""), "OPERATION_MODE_CHANGED");
    const auto r_dry = SendIpc(req, "RUN_APPROVED_SKILL_AUTONOMOUS", "run_dry", ts, {{"template_id", "nested_if_tpl"}});
    EXPECT_EQ(r_dry.value("type", ""), "ERROR");
    EXPECT_EQ(r_dry["payload"].value("error_code", ""), "MODE_FORBIDDEN");
    ASSERT_EQ(SendIpc(req, "WELD_SET_DRY_RUN", "dry_off", ts, {{"dry_run", false}}).value("type", ""), "WELD_DRY_RUN_UPDATED");

    // MAJOR-6 / Spec MAJOR-1 IPC regression: seam_offset_xyz_mm MUST shift final TCP by pose_delta + seam_offset in BOTH AUTO and AUT EXT!
    for (int mode_pass = 0; mode_pass < 2; ++mode_pass) {
        if (mode_pass == 1) {
            ASSERT_EQ(SendIpc(req, "SET_OPERATION_MODE", "m_t1_ext", ts, {{"mode", "MANUAL_T1"}}).value("type", ""), "OPERATION_MODE_CHANGED");
            ASSERT_EQ(SendIpc(req, "CONFIGURE_AUT_EXT_CELL", "ae_en", ts, {
                {"user_saf_closed", true}, {"aut_ext_enabled", true}, {"move_enable_input_index", 101},
                {"pgno_type", "BINARY"}, {"pgno_length", 8}, {"pgno_parity", "EVEN"},
                {"allowlist", nlohmann::json::array({{{"pgno", 1}, {"job_id", "nested_if_tpl"}}})}}).value("type", ""), "AUT_EXT_CELL_CONFIGURED");
            ASSERT_EQ(SendIpc(req, "SET_OPERATION_MODE", "m_auto_ext", ts, {{"mode", "AUTO"}}).value("type", ""), "OPERATION_MODE_CHANGED");
            ASSERT_EQ(SendIpc(req, "STEP_AUT_EXT_PLC_IO", "plc_s0", ts, {
                {"user_saf_closed", true}, {"move_enable", true}, {"drives_off_n", true},
                {"drives_on", false}, {"conf_mess", false}, {"pgno_valid", false}, {"ext_start", false}, {"pgno_bits", 0}}).value("type", ""), "AUT_EXT_PLC_STEPPED");
            ASSERT_TRUE(SendIpc(req, "STEP_AUT_EXT_PLC_IO", "plc_s1", ts, {
                {"user_saf_closed", true}, {"move_enable", true}, {"drives_off_n", true},
                {"drives_on", true}, {"conf_mess", true}, {"pgno_valid", false}, {"ext_start", false}, {"pgno_bits", 0}})["payload"].value("pgno_req", false));
        }
        const auto r_off = SendIpc(req, "RUN_APPROVED_SKILL_AUTONOMOUS", mode_pass == 0 ? "run_off_auto" : "run_off_ext", ts, {
            {"template_id", "nested_if_tpl"},
            {"synthetic_offset_xyz_mm", {1.5, -1.0, 0.5}},
            {"trim_request", {{"seam_offset_xyz_mm", {1.2, 2.0, -0.5}}}},
            {"bead_qa_preset", "iso5817_pass"}});
        ASSERT_EQ(r_off.value("type", ""), "APPROVED_SKILL_AUTONOMOUS_RESULT") << r_off.dump();
        const auto jp_end = SendIpc(req, "GET_JOINT_POSITIONS", mode_pass == 0 ? "jp_off_auto" : "jp_off_ext", ts);
        ASSERT_EQ(jp_end.value("type", ""), "JOINT_POSITIONS");
        const auto end_tcp = jp_end["payload"]["tcp_xyz_mm"];
        // Final waypoint in sf_nested_if is (tx + 12.0, ty, tz); shift = (1.5+1.2, -1.0+2.0, 0.5-0.5) = (+2.7, +1.0, 0.0)
        EXPECT_NEAR(end_tcp[0].get<double>(), tx + 12.0 + 2.7, 1.0e-2);
        EXPECT_NEAR(end_tcp[1].get<double>(), ty + 1.0, 1.0e-2);
        EXPECT_NEAR(end_tcp[2].get<double>(), tz + 0.0, 1.0e-2);
    }

    // Stale LOCATE_WORKPIECE_6D timestamp (5s old > max_scene_age_ms=1500ms) MUST fail G3 PERCEPTION_QUALITY_OR_TIMEOUT!
    stale_locate_ts.store(true, std::memory_order_release);
    const auto r_stale = SendIpc(req, "RUN_APPROVED_SKILL_AUTONOMOUS", "run_stale_ts", ts, {{"template_id", "nested_if_tpl"}});
    stale_locate_ts.store(false, std::memory_order_release);
    EXPECT_EQ(r_stale.value("type", ""), "ERROR");
    EXPECT_EQ(r_stale["payload"].value("detail", ""), "PERCEPTION_QUALITY_OR_TIMEOUT");

    // Fix3 regression: stale INSPECT_WELD_BEAD timestamp (5s old) MUST fail closed INSPECTION_ERROR + hard-latch!
    stale_bead_ts.store(true, std::memory_order_release);
    const auto r_sbead = SendIpc(req, "RUN_APPROVED_SKILL_AUTONOMOUS", "run_stale_bead", ts, {
        {"template_id", "nested_if_tpl"}, {"bead_qa_preset", "iso5817_pass"}});
    stale_bead_ts.store(false, std::memory_order_release);
    EXPECT_EQ(r_sbead.value("type", ""), "ERROR");
    EXPECT_EQ(r_sbead["payload"].value("detail", ""), "BEAD_REJECT_LATCHED_T1_REQUIRED");
    ASSERT_EQ(SendIpc(req, "SET_OPERATION_MODE", "m_t1_sbead", ts, {{"mode", "MANUAL_T1"}}).value("type", ""), "OPERATION_MODE_CHANGED");
    ASSERT_EQ(SendIpc(req, "ACK_AUTONOMY_BEAD_REJECT", "ack_sbead", ts, {{"visual_inspection_confirmed", true}, {"operator_reset_confirmed", true}}).value("type", ""), "AUTONOMY_BEAD_REJECT_ACKED");

    // Fix3 regression: corrupt sensor_calib on disk MUST fail closed VERIFY & FREEZE with IO_ERROR and RUN with TEMPLATE_CONTEXT_DRIFT!
    {
        const auto sdir = tools_dir / "sensors" / "robot_package_e2_valid";
        std::filesystem::create_directories(sdir);
        { std::ofstream sf(sdir / "sensor_calib_rev_000001.json", std::ios::binary | std::ios::trunc); sf << "{corrupt_sensor_json"; }
        ASSERT_EQ(SendIpc(req, "SELECT_ROBOT_MODEL", "m_scor", ts, {{"model_id", "robot_package_e2_valid"}}).value("type", ""), "SELECT_ROBOT_MODEL_ACK");
        ASSERT_EQ(SendIpc(req, "START_HOMING", "hm_scor", ts, {{"speed_scale", 0.25}}).value("type", ""), "HOMING_STATE");
        for (int k = 0; k < 100; ++k) {
            const auto st = SendIpc(req, "GET_STATUS", "sts" + std::to_string(k), ts);
            if (st["payload"].value("is_homed", false) && st["payload"].value("runner_state", "") == "IDLE") break;
            std::this_thread::sleep_for(std::chrono::milliseconds(15));
        }
        const auto vz = SendIpc(req, "VERIFY_SKILL_TEMPLATE_ENVELOPE", "vz_cor", ts, {{"template_id", "nested_if_tpl"}});
        EXPECT_EQ(vz.value("type", ""), "ERROR");
        EXPECT_EQ(vz["payload"].value("error_code", ""), "IO_ERROR");
        const auto fz = SendIpc(req, "FREEZE_SKILL_TEMPLATE", "fz_cor", ts, {{"template_id", "nested_if_tpl"}, {"preview_3d_confirmed", true}, {"operator_freeze_confirmed", true}});
        EXPECT_EQ(fz.value("type", ""), "ERROR");
        EXPECT_EQ(fz["payload"].value("error_code", ""), "IO_ERROR");
        ASSERT_EQ(SendIpc(req, "SET_OPERATION_MODE", "m_auto_scor", ts, {{"mode", "AUTO"}}).value("type", ""), "OPERATION_MODE_CHANGED");
        const auto rz = SendIpc(req, "RUN_APPROVED_SKILL_AUTONOMOUS", "rz_cor", ts, {{"template_id", "nested_if_tpl"}});
        EXPECT_EQ(rz.value("type", ""), "ERROR");
        EXPECT_EQ(rz["payload"].value("detail", ""), "TEMPLATE_CONTEXT_DRIFT");
        ASSERT_EQ(SendIpc(req, "SET_OPERATION_MODE", "m_t1_sfix", ts, {{"mode", "MANUAL_T1"}}).value("type", ""), "OPERATION_MODE_CHANGED");
        { std::ofstream sf(sdir / "sensor_calib_rev_000001.json", std::ios::binary | std::ios::trunc);
          sf << "{\"schema_version\":\"sensor-calib/0.1\",\"revision\":1,\"units\":{\"length\":\"mm\",\"angle\":\"rad\"},"
                "\"sensor_id\":\"seam_laser_01\",\"mount_frame\":\"flange\","
                "\"T_flange_sensor\":[1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1],"
                "\"rms_residual_mm\":0.1,\"max_residual_mm\":0.2,\"max_rot_residual_deg\":0.1,"
                "\"condition_number\":1.5,\"sample_count\":6,\"calibrated\":true}\n"; }
        ASSERT_EQ(SendIpc(req, "SELECT_ROBOT_MODEL", "m_sfix", ts, {{"model_id", "robot_package_e2_valid"}}).value("type", ""), "SELECT_ROBOT_MODEL_ACK");
        ASSERT_EQ(SendIpc(req, "START_HOMING", "hm_sfix", ts, {{"speed_scale", 0.25}}).value("type", ""), "HOMING_STATE");
        for (int k = 0; k < 100; ++k) {
            const auto st = SendIpc(req, "GET_STATUS", "stf" + std::to_string(k), ts);
            if (st["payload"].value("is_homed", false) && st["payload"].value("runner_state", "") == "IDLE") break;
            std::this_thread::sleep_for(std::chrono::milliseconds(15));
        }
    }

    // Flywheel model rollout MUST be blocked (BUSY) while HybridBurstOrchestrator is in WAITING_IO or PAUSED!
    ASSERT_EQ(SendIpc(req, "SET_OPERATION_MODE", "m_t1_fw", ts, {{"mode", "MANUAL_T1"}}).value("type", ""), "OPERATION_MODE_CHANGED");
    ASSERT_EQ(SendIpc(req, "CONFIGURE_AUT_EXT_CELL", "ae_dis_fw", ts, {{"aut_ext_enabled", false}, {"user_saf_closed", true}}).value("type", ""), "AUT_EXT_CELL_CONFIGURED");
    ASSERT_EQ(SendIpc(req, "SELECT_PROGRAM_BCO", "lb_fw", ts, {
        {"program_id", "wait_fw"}, {"src_source", "DEF W()\n  WAIT FOR $IN[11]==TRUE\n  $OUT[12]=TRUE\nEND\n"}, {"bco_confirmed", true}}).value("type", ""), "PROGRAM_BCO_SELECTED");
    ASSERT_EQ(SendIpc(req, "START_JOB", "sb_fw", ts, {{"allow_t1_dry_run", true}}).value("type", ""), "JOB_STARTED");
    const auto r_fw_wait = SendIpc(req, "PROMOTE_CANARY_MODEL", "pr_busy_w", ts, {{"operator_confirmed", true}});
    EXPECT_EQ(r_fw_wait.value("type", ""), "ERROR");
    EXPECT_EQ(r_fw_wait["payload"].value("error_code", ""), "BUSY");
    ASSERT_EQ(SendIpc(req, "PAUSE_JOB", "pa_fw", ts).value("type", ""), "JOB_PAUSED");
    const auto r_fw_pause = SendIpc(req, "PROMOTE_CANARY_MODEL", "pr_busy_p", ts, {{"operator_confirmed", true}});
    EXPECT_EQ(r_fw_pause.value("type", ""), "ERROR");
    EXPECT_EQ(r_fw_pause["payload"].value("error_code", ""), "BUSY");
    ASSERT_EQ(SendIpc(req, "STOP_JOB", "st_fw", ts).value("type", ""), "JOB_STOPPED");

    host.Stop();
    // C3c: Session D9 autonomy audit file & persisted Wave8 logbook MUST exist on disk!
    const auto sess_d9 = data_dir / "sessions" / "sess_b22u4" / "ai_predictions.jsonl";
    EXPECT_TRUE(std::filesystem::exists(sess_d9)) << sess_d9.string();
    const auto lb_fp = tools_dir / "logbook" / "robot_package_e2_valid" / "logbook_v1.json";
    ASSERT_TRUE(std::filesystem::exists(lb_fp)) << lb_fp.string();
    {
        std::ifstream lin(lb_fp, std::ios::binary);
        const std::string ltxt((std::istreambuf_iterator<char>(lin)), std::istreambuf_iterator<char>());
        EXPECT_NE(ltxt.find("BOUNDED_AUTONOMY"), std::string::npos);
    }
    stop_perc.store(true, std::memory_order_release);
    if (perc_thr.joinable()) perc_thr.join();
}

TEST(B22CanaryAutonomyIpcTest, RegressionFix4AckUnwritableCorruptPreserveAndRunSaveFail) {
    const auto scratch = std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) /
                         ("b22u4_fix4_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    const auto jobs_dir = scratch / "jobs", tools_dir = scratch / "tools", data_dir = scratch / "data";
    std::filesystem::create_directories(jobs_dir); std::filesystem::create_directories(tools_dir);

    zmq::context_t zctx(1);
    zmq::socket_t perc_rep(zctx, zmq::socket_type::rep);
    perc_rep.set(zmq::sockopt::linger, 0); perc_rep.bind("tcp://127.0.0.1:0");
    const std::string perc_ep = perc_rep.get(zmq::sockopt::last_endpoint);

    std::atomic<bool> stop_perc{false};
    const std::string active_sha(64, 'a');
    const auto fx_world = LoadVerifiedWorkcellB22Fixture();
    ASSERT_NE(fx_world.handle, nullptr);
    std::array<double, 16> world_wp{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    nlohmann::json last_world_snap = fx_world.doc["snapshot"];
    std::thread perc_thr([&]() {
        while (!stop_perc.load(std::memory_order_acquire)) {
            zmq::pollitem_t item{perc_rep.handle(), 0, ZMQ_POLLIN, 0};
            zmq::poll(&item, 1, std::chrono::milliseconds(5));
            if ((item.revents & ZMQ_POLLIN) == 0) continue;
            zmq::message_t msg;
            if (!perc_rep.recv(msg, zmq::recv_flags::dontwait)) continue;
            try {
            const auto r = nlohmann::json::parse(msg.to_string(), nullptr, false);
            if (!r.is_object()) continue;
            const std::string cid = r.value("correlation_id", ""), t = r.value("type", "");
            const nlohmann::json empty_pl = nlohmann::json::object();
            const auto& pl = (r.contains("payload") && r["payload"].is_object()) ? r["payload"] : empty_pl;
            auto send_rep = [&](const char* rtype, nlohmann::json body) {
                const std::string s = nlohmann::json{{"schema_version", "perception-ipc/0.1"}, {"type", rtype}, {"correlation_id", cid}, {"ts_ms", 1}, {"payload", std::move(body)}}.dump();
                perc_rep.send(zmq::buffer(s), zmq::send_flags::none);
            };
            if (t == "GET_MODEL_REGISTRY") {
                send_rep("MODEL_REGISTRY", {{"ok", true}, {"revision", 1},
                    {"active", {{"model_id", "ransac_fillet_v1"}, {"model_version", "0.1.0"}, {"manifest_sha256", active_sha}, {"lane", "active"}}},
                    {"has_canary", false}, {"has_previous", false}, {"shadow_enabled", false}, {"shadow_budget_ms", 120}, {"shadow_completed", 0}, {"shadow_faults", 0}});
            } else if (t == "SET_WORLD_SNAPSHOT") {
                const auto ack = HandleMockSetWorldSnapshot(pl, "wp_f4", fx_world, world_wp, last_world_snap);
                send_rep(ack.value("ok", false) ? "WORLD_SNAPSHOT_ACK" : "ERROR", ack);
            } else if (t == "LOCATE_WORKPIECE_6D") {
                const uint64_t now_ns = robotcontroller::dataplane::DefaultMonotonicNowNs();
                send_rep("WORKPIECE_POSE_PROPOSAL", {{"ok", true},
                    {"workpiece_pose_proposal", {{"proposal_id", "wp6d_f4"}, {"workpiece_frame_id", "wp_f4"}, {"review_status", "proposal"},
                        {"model_id", "icp_6d"}, {"model_version", "0.1.0"}, {"model_sha256", active_sha}, {"ts_ns", now_ns},
                        {"T_base_workpiece", world_wp}, {"confidence", 0.97}, {"inlier_ratio", 0.93}, {"icp_rms_mm", 0.15}, {"latency_ms", 10.0}}},
                    {"world_snapshot", MakeReplyWorldSnapshot(last_world_snap, now_ns)}});
            } else if (t == "INSPECT_WELD_BEAD") {
                const std::string preset = pl.value("bead_preset", "iso5817_pass");
                const std::string qcls = (preset == "undercut_reject") ? "REJECT_DEFECT" : "PASS_QUALITY";
                const uint64_t now_ns = robotcontroller::dataplane::DefaultMonotonicNowNs();
                send_rep("WELD_BEAD_INSPECTION", {{"ok", true},
                    {"weld_bead_inspection", {{"proposal_id", "beadqa_f4"}, {"seam_id", "autonomy_bead_01"}, {"workpiece_frame_id", "wp_f4"},
                        {"review_status", "proposal"}, {"quality_class", qcls}, {"rework_permitted", false}, {"defect_reason", preset},
                        {"model_id", "postweld_bead_inspector_v1"}, {"model_version", "0.1.0"}, {"model_sha256", active_sha},
                        {"ts_ns", now_ns}, {"max_undercut_mm", (qcls == "REJECT_DEFECT") ? 1.2 : 0.1}}},
                    {"world_snapshot", MakeReplyWorldSnapshot(last_world_snap, now_ns)}});
            } else send_rep("ERROR", {{"ok", false}, {"error_code", "UNSUPPORTED_COMMAND"}});
            } catch (...) {
                const std::string s = nlohmann::json{{"schema_version", "perception-ipc/0.1"}, {"type", "ERROR"}, {"correlation_id", ""}, {"ts_ms", 1}, {"payload", {{"ok", false}, {"error_code", "INTERNAL_ERROR"}}}}.dump();
                perc_rep.send(zmq::buffer(s), zmq::send_flags::none);
            }
        }
    });
    ThreadJoinGuard perc_guard{stop_perc, perc_thr};

    ControllerDaemonConfig cfg{};
    cfg.rep_endpoint = "tcp://127.0.0.1:0"; cfg.pub_endpoint = "tcp://127.0.0.1:0";
    cfg.packages_dir = ROBOTCONTROLLER_FIXTURE_DIR; cfg.jobs_dir = jobs_dir; cfg.tools_dir = tools_dir;
    cfg.data_root = data_dir; cfg.session_id = "sess_b22u4_fix4"; cfg.perception_rep_endpoint = perc_ep;
    ControllerDaemonHost host(cfg);
    ASSERT_EQ(host.StartAsync(), DaemonStatus::OK);

    zmq::socket_t req(zctx, zmq::socket_type::req);
    req.set(zmq::sockopt::linger, 0); req.set(zmq::sockopt::rcvtimeo, 5000); req.set(zmq::sockopt::sndtimeo, 5000);
    req.connect(host.BoundRepEndpoint());
    int64_t ts = 2000;

    auto select_and_home = [&](const std::string& tag) {
        ASSERT_EQ(SendIpc(req, "SELECT_ROBOT_MODEL", "sel_" + tag, ts, {{"model_id", "robot_package_e2_valid"}}).value("type", ""), "SELECT_ROBOT_MODEL_ACK");
        ASSERT_EQ(SendIpc(req, "START_HOMING", "hm_" + tag, ts, {{"speed_scale", 0.25}}).value("type", ""), "HOMING_STATE");
        for (int k = 0; k < 100; ++k) {
            const auto st = SendIpc(req, "GET_STATUS", "st_" + tag + "_" + std::to_string(k), ts);
            if (st["payload"].value("is_homed", false) && st["payload"].value("runner_state", "") == "IDLE") break;
            std::this_thread::sleep_for(std::chrono::milliseconds(15));
        }
    };

    ASSERT_EQ(SendIpc(req, "HELLO", "h_f4", ts).value("type", ""), "HELLO_ACK");
    // Unconfigured guard BEFORE ACK_AUTONOMY_BEAD_REJECT!
    const auto ack_unconf = SendIpc(req, "ACK_AUTONOMY_BEAD_REJECT", "ack_unconf", ts, {{"visual_inspection_confirmed", true}, {"operator_reset_confirmed", true}});
    EXPECT_EQ(ack_unconf.value("type", ""), "ERROR");
    EXPECT_EQ(ack_unconf["payload"].value("error_code", ""), "NOT_READY");

    select_and_home("init");
    const auto jp0 = SendIpc(req, "GET_JOINT_POSITIONS", "jp_f4", ts);
    ASSERT_EQ(jp0.value("type", ""), "JOINT_POSITIONS");
    const auto tcp = jp0["payload"]["tcp_xyz_mm"]; const auto rpy = jp0["payload"]["tcp_rpy_rad"];
    const double tx = tcp[0].get<double>(), ty = tcp[1].get<double>(), tz = tcp[2].get<double>();
    ASSERT_EQ(SendIpc(req, "START_BASE_CALIBRATION", "bc0", ts, {{"frame_id", "wp_f4"}}).value("type", ""), "BASE_CALIBRATION_STARTED");
    ASSERT_EQ(SendIpc(req, "RECORD_BASE_POINT", "bc1", ts, {{"point_base_mm", {tx, ty, tz}}}).value("type", ""), "BASE_POINT_RECORDED");
    ASSERT_EQ(SendIpc(req, "RECORD_BASE_POINT", "bc2", ts, {{"point_base_mm", {tx + 50.0, ty, tz}}}).value("type", ""), "BASE_POINT_RECORDED");
    ASSERT_EQ(SendIpc(req, "RECORD_BASE_POINT", "bc3", ts, {{"point_base_mm", {tx, ty + 50.0, tz}}}).value("type", ""), "BASE_POINT_RECORDED");
    ASSERT_EQ(SendIpc(req, "FINISH_BASE_CALIBRATION", "bc4", ts).value("type", ""), "BASE_CALIBRATION_FINISHED");
    ASSERT_EQ(SendIpc(req, "CONFIGURE_TOOL_PAYLOAD", "pl_f4", ts, {{"mass_kg", 2.5}, {"cog_xyz_mm", {0.0, 0.0, 45.0}}, {"principal_inertia_kgm2", {0.01, 0.01, 0.01}}, {"load_verified", true}}).value("type", ""), "TOOL_PAYLOAD_CONFIGURED");
    ASSERT_EQ(SendIpc(req, "SET_WELD_RECIPE", "wr_f4", ts, {{"recipe_id", "mig_steel"}, {"wire_feed_mm_min", 6000.0}, {"voltage_v", 21.0}, {"current_a", 180.0}, {"travel_speed_mm_s", 80.0}, {"preflow_ms", 2.0}, {"postflow_ms", 2.0}}).value("type", ""), "WELD_RECIPE_ACK");

    const std::string sf_json = nlohmann::json{
        {"schema_version", "skill-flow/1.0"}, {"program_id", "sf_f4"}, {"module_name", "B22F4"},
        {"nodes", {
            {{"type", "lin"}, {"node_id", "n1"}, {"target_xyz_rpy_mm_rad", {tx + 5.0, ty, tz, rpy[0], rpy[1], rpy[2]}}, {"speed_mm_s", 100.0}},
            {{"type", "arc_start"}, {"node_id", "n2"}, {"recipe_id", "mig_steel"}},
            {{"type", "lin"}, {"node_id", "n3"}, {"target_xyz_rpy_mm_rad", {tx + 12.0, ty, tz, rpy[0], rpy[1], rpy[2]}}, {"speed_mm_s", 80.0}},
            {{"type", "arc_end"}, {"node_id", "n4"}}
        }}}.dump();
    ASSERT_EQ(SendIpc(req, "REGISTER_SKILL_TEMPLATE", "rt_f4", ts, {
        {"template_id", "tpl_f4"}, {"skill_flow_json", sf_json}, {"workpiece_frame_id", "wp_f4"},
        {"allowed_pose_envelope", {{"dx_max_mm", 5.0}, {"dy_max_mm", 5.0}, {"dz_max_mm", 3.0}, {"droll_max_deg", 2.0}, {"dpitch_max_deg", 2.0}, {"dyaw_max_deg", 2.0}}}}).value("type", ""), "SKILL_TEMPLATE_REGISTERED");
    ASSERT_EQ(SendIpc(req, "FREEZE_SKILL_TEMPLATE", "fr_f4", ts, {{"template_id", "tpl_f4"}, {"preview_3d_confirmed", true}, {"operator_freeze_confirmed", true}}).value("type", ""), "SKILL_TEMPLATE_FROZEN");

    const auto lb_fp = tools_dir / "logbook" / "robot_package_e2_valid" / "logbook_v1.json";

    // Trigger A: unwritable logbook_v1.json (directory at logbook_v1.json) -> ACK returns LOG_ERROR, latch REMAINS true, AUTO STILL blocked!
    ASSERT_EQ(SendIpc(req, "SET_OPERATION_MODE", "m_auto_a", ts, {{"mode", "AUTO"}}).value("type", ""), "OPERATION_MODE_CHANGED");
    const auto r_lat_a = SendIpc(req, "RUN_APPROVED_SKILL_AUTONOMOUS", "run_lat_a", ts, {{"template_id", "tpl_f4"}, {"bead_qa_preset", "undercut_reject"}});
    ASSERT_EQ(r_lat_a.value("type", ""), "ERROR");
    ASSERT_EQ(r_lat_a["payload"].value("detail", ""), "BEAD_REJECT_LATCHED_T1_REQUIRED");
    ASSERT_EQ(SendIpc(req, "SET_OPERATION_MODE", "m_t1_a", ts, {{"mode", "MANUAL_T1"}}).value("type", ""), "OPERATION_MODE_CHANGED");
    ASSERT_TRUE(std::filesystem::exists(lb_fp));
    std::error_code ec;
    std::filesystem::remove(lb_fp, ec);
    ASSERT_FALSE(ec);
    std::filesystem::create_directories(lb_fp, ec);
    ASSERT_FALSE(ec);
    const auto ack_unw = SendIpc(req, "ACK_AUTONOMY_BEAD_REJECT", "ack_unw", ts, {{"visual_inspection_confirmed", true}, {"operator_reset_confirmed", true}});
    EXPECT_EQ(ack_unw.value("type", ""), "ERROR");
    EXPECT_EQ(ack_unw["payload"].value("error_code", ""), "LOG_ERROR");
    EXPECT_TRUE(SendIpc(req, "GET_SKILL_TEMPLATE_STATE", "gs_a1", ts)["payload"].value("bead_reject_latched", false));
    ASSERT_EQ(SendIpc(req, "SET_OPERATION_MODE", "m_auto_a2", ts, {{"mode", "AUTO"}}).value("type", ""), "OPERATION_MODE_CHANGED");
    const auto blk_a = SendIpc(req, "RUN_APPROVED_SKILL_AUTONOMOUS", "run_blk_a", ts, {{"template_id", "tpl_f4"}});
    EXPECT_EQ(blk_a.value("type", ""), "ERROR");
    EXPECT_EQ(blk_a["payload"].value("detail", ""), "BEAD_REJECT_LATCHED_T1_REQUIRED");
    EXPECT_FALSE(blk_a["payload"]["autonomy_report"].value("motion_started", true));
    std::filesystem::remove_all(lb_fp, ec);
    ASSERT_FALSE(ec);

    // Trigger B: corrupt JSON in logbook_v1.json -> ACK returns IO_ERROR (both in-place & after SELECT_ROBOT_MODEL), latch REMAINS true, corrupt file UNCHANGED!
    ASSERT_EQ(SendIpc(req, "SET_OPERATION_MODE", "m_t1_b", ts, {{"mode", "MANUAL_T1"}}).value("type", ""), "OPERATION_MODE_CHANGED");
    const std::string corrupt_sentinel = "{corrupt_logbook_fix4_sentinel_never_overwrite";
    { std::ofstream out(lb_fp, std::ios::binary | std::ios::trunc); out << corrupt_sentinel; }
    const auto ack_cor1 = SendIpc(req, "ACK_AUTONOMY_BEAD_REJECT", "ack_cor_inplace", ts, {{"visual_inspection_confirmed", true}, {"operator_reset_confirmed", true}});
    EXPECT_EQ(ack_cor1.value("type", ""), "ERROR");
    EXPECT_EQ(ack_cor1["payload"].value("error_code", ""), "IO_ERROR");
    EXPECT_EQ(ack_cor1["payload"].value("detail", ""), "corrupt_structured_logbook");
    EXPECT_TRUE(SendIpc(req, "GET_SKILL_TEMPLATE_STATE", "gs_b1", ts)["payload"].value("bead_reject_latched", false));
    {
        std::ifstream in(lb_fp, std::ios::binary);
        const std::string got((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
        EXPECT_EQ(got, corrupt_sentinel);
    }
    ASSERT_EQ(SendIpc(req, "SELECT_ROBOT_MODEL", "sel_after_corrupt", ts, {{"model_id", "robot_package_e2_valid"}}).value("type", ""), "SELECT_ROBOT_MODEL_ACK");
    const auto ack_cor2 = SendIpc(req, "ACK_AUTONOMY_BEAD_REJECT", "ack_cor_resync", ts, {{"visual_inspection_confirmed", true}, {"operator_reset_confirmed", true}});
    EXPECT_EQ(ack_cor2.value("type", ""), "ERROR");
    EXPECT_EQ(ack_cor2["payload"].value("error_code", ""), "IO_ERROR");
    EXPECT_TRUE(SendIpc(req, "GET_SKILL_TEMPLATE_STATE", "gs_b2", ts)["payload"].value("bead_reject_latched", false));
    {
        std::ifstream in(lb_fp, std::ios::binary);
        const std::string got((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
        EXPECT_EQ(got, corrupt_sentinel);
    }

    // Trigger C: pre-existing safety_protected entry in logbook_v1.json + SELECT_ROBOT_MODEL -> ACK syncs from disk FIRST & preserves BOTH records!
    {
        robotcontroller::planning::StructuredLogbookEngine seed(512u);
        ASSERT_EQ(seed.Append(1700000001000LL, robotcontroller::planning::LogbookMessageType::ERROR_MSG,
                              robotcontroller::planning::LogbookUserClass::USER, "PRE_EXISTING_PROT", "CELL_SEED", "pre_existing_safety_protected_record", true),
                  robotcontroller::planning::LogbookStatus::OK);
        ASSERT_EQ(seed.SaveToDisk(lb_fp), robotcontroller::planning::LogbookStatus::OK);
    }
    ASSERT_EQ(SendIpc(req, "SELECT_ROBOT_MODEL", "sel_preserve_seed", ts, {{"model_id", "robot_package_e2_valid"}}).value("type", ""), "SELECT_ROBOT_MODEL_ACK");
    const auto ack_pres = SendIpc(req, "ACK_AUTONOMY_BEAD_REJECT", "ack_pres", ts, {{"visual_inspection_confirmed", true}, {"operator_reset_confirmed", true}});
    ASSERT_EQ(ack_pres.value("type", ""), "AUTONOMY_BEAD_REJECT_ACKED") << ack_pres.dump();
    EXPECT_FALSE(ack_pres["payload"].value("bead_reject_latched", true));
    {
        robotcontroller::planning::StructuredLogbookEngine disk_lb(512u);
        ASSERT_EQ(disk_lb.LoadFromDisk(lb_fp), robotcontroller::planning::LogbookStatus::OK);
        const auto rows = disk_lb.Query(nullptr, 64u);
        bool saw_seed = false, saw_ack = false;
        for (const auto& e : rows) {
            if (e.code == "PRE_EXISTING_PROT" && e.safety_protected) saw_seed = true;
            if (e.code == "BEAD_REJECT_ACKED_T1" && e.safety_protected) saw_ack = true;
        }
        EXPECT_TRUE(saw_seed) << "Pre-existing safety_protected record MUST be preserved on disk!";
        EXPECT_TRUE(saw_ack) << "New BEAD_REJECT_ACKED_T1 record MUST be persisted on disk!";
    }

    // Trigger D: RUN_APPROVED_SKILL_AUTONOMOUS with unwritable logbook_v1.json returns LOG_ERROR and does NOT increment autonomous_passes_!
    select_and_home("for_d");
    ASSERT_EQ(SendIpc(req, "SET_WELD_RECIPE", "wr_f4_d", ts, {{"recipe_id", "mig_steel"}, {"wire_feed_mm_min", 6000.0}, {"voltage_v", 21.0}, {"current_a", 180.0}, {"travel_speed_mm_s", 80.0}, {"preflow_ms", 2.0}, {"postflow_ms", 2.0}}).value("type", ""), "WELD_RECIPE_ACK");
    ASSERT_EQ(SendIpc(req, "SET_OPERATION_MODE", "m_auto_d", ts, {{"mode", "AUTO"}}).value("type", ""), "OPERATION_MODE_CHANGED");
    const uint64_t passes_before = SendIpc(req, "GET_SKILL_TEMPLATE_STATE", "gs_d0", ts)["payload"].value("autonomous_passes", 999ULL);
    ASSERT_EQ(passes_before, 0ULL);
    std::filesystem::remove(lb_fp, ec);
    ASSERT_FALSE(ec);
    std::filesystem::create_directories(lb_fp, ec);
    ASSERT_FALSE(ec);
    const auto r_unw = SendIpc(req, "RUN_APPROVED_SKILL_AUTONOMOUS", "run_unw_d", ts, {{"template_id", "tpl_f4"}, {"bead_qa_preset", "iso5817_pass"}});
    EXPECT_EQ(r_unw.value("type", ""), "ERROR");
    EXPECT_EQ(r_unw["payload"].value("error_code", ""), "LOG_ERROR");
    EXPECT_EQ(r_unw["payload"]["autonomy_report"].value("status", ""), "LOG_ERROR");
    EXPECT_EQ(r_unw["payload"]["autonomy_report"].value("detail", ""), "logbook_save_failed");
    EXPECT_EQ(SendIpc(req, "GET_SKILL_TEMPLATE_STATE", "gs_d1", ts)["payload"].value("autonomous_passes", 999ULL), passes_before);

    // Cleanup scratch dir at lb_fp -> subsequent RUN succeeds and increments autonomous_passes_ to 1!
    std::filesystem::remove_all(lb_fp, ec);
    ASSERT_FALSE(ec);
    const auto r_ok = SendIpc(req, "RUN_APPROVED_SKILL_AUTONOMOUS", "run_ok_d", ts, {{"template_id", "tpl_f4"}, {"bead_qa_preset", "iso5817_pass"}});
    ASSERT_EQ(r_ok.value("type", ""), "APPROVED_SKILL_AUTONOMOUS_RESULT") << r_ok.dump();
    EXPECT_EQ(r_ok["payload"].value("autonomous_passes", 0ULL), passes_before + 1ULL);

    // Fix5 regression (Bug 1c): In-place valid logbook_v1.json containing safety_protected record updated on disk WITHOUT SELECT_ROBOT_MODEL
    // MUST be reloaded by SyncAndCheckLogbookHealthy so ACK_AUTONOMY_BEAD_REJECT preserves it alongside BEAD_REJECT_ACKED_T1!
    const auto r_lat_c2 = SendIpc(req, "RUN_APPROVED_SKILL_AUTONOMOUS", "run_lat_c2", ts, {{"template_id", "tpl_f4"}, {"bead_qa_preset", "undercut_reject"}});
    ASSERT_EQ(r_lat_c2.value("type", ""), "ERROR");
    ASSERT_EQ(r_lat_c2["payload"].value("detail", ""), "BEAD_REJECT_LATCHED_T1_REQUIRED");
    ASSERT_EQ(SendIpc(req, "SET_OPERATION_MODE", "m_t1_c2", ts, {{"mode", "MANUAL_T1"}}).value("type", ""), "OPERATION_MODE_CHANGED");
    {
        robotcontroller::planning::StructuredLogbookEngine inplace_seed(512u);
        ASSERT_EQ(inplace_seed.Append(1700000002000LL, robotcontroller::planning::LogbookMessageType::ERROR_MSG,
                                      robotcontroller::planning::LogbookUserClass::USER, "INPLACE_RESTORED_PROT", "CELL_RESTORE",
                                      "inplace_disk_safety_protected_record", true),
                  robotcontroller::planning::LogbookStatus::OK);
        ASSERT_EQ(inplace_seed.SaveToDisk(lb_fp), robotcontroller::planning::LogbookStatus::OK);
    }
    const auto ack_c2 = SendIpc(req, "ACK_AUTONOMY_BEAD_REJECT", "ack_c2", ts, {{"visual_inspection_confirmed", true}, {"operator_reset_confirmed", true}});
    ASSERT_EQ(ack_c2.value("type", ""), "AUTONOMY_BEAD_REJECT_ACKED") << ack_c2.dump();
    {
        robotcontroller::planning::StructuredLogbookEngine disk_lb(512u);
        ASSERT_EQ(disk_lb.LoadFromDisk(lb_fp), robotcontroller::planning::LogbookStatus::OK);
        bool saw_inplace = false, saw_ack2 = false;
        for (const auto& e : disk_lb.Query(nullptr, 64u)) {
            if (e.code == "INPLACE_RESTORED_PROT" && e.safety_protected) saw_inplace = true;
            if (e.code == "BEAD_REJECT_ACKED_T1" && e.safety_protected) saw_ack2 = true;
        }
        EXPECT_TRUE(saw_inplace) << "In-place disk safety_protected record MUST NOT be wiped out by stale in-memory logbook!";
        EXPECT_TRUE(saw_ack2);
    }

    host.Stop();
    stop_perc.store(true, std::memory_order_release);
    if (perc_thr.joinable()) perc_thr.join();
}

TEST(B22CanaryAutonomyIpcTest, Sh06bVerifiedWorkcellFixtureAndTeachingAwareAckContract) {
    const auto fx = LoadVerifiedWorkcellB22Fixture();
    ASSERT_NE(fx.handle, nullptr);
    EXPECT_EQ(fx.handle->world_id, "cell_b22_sim");
    EXPECT_EQ(fx.handle->revision, 42ULL);
    EXPECT_EQ(fx.handle->calibration_revision, 7ULL);
    EXPECT_EQ(fx.handle->world_kind, "sim");
    EXPECT_EQ(fx.handle->clock_domain, "SIMULATION");
    ASSERT_EQ(fx.handle->frames.size(), 1u);
    EXPECT_EQ(fx.handle->frames[0].frame_id, "wp_b22");
    EXPECT_EQ(fx.handle->collision_view.obstacles_base.size(), 3u);

    // Verify wp_b22 origin matches robot_package_e2_valid home TCP and B22 SkillFlow clears REQUIRED_VERIFIED_WORLD.
    robotcontroller::jobs::SimulatedFeedbackPort fb;
    robotcontroller::jobs::MotionSimRunner runner(fb, nullptr);
    ASSERT_EQ(runner.LoadRobotPackageFromFile((std::filesystem::path(ROBOTCONTROLLER_FIXTURE_DIR) / "robot_package_e2_valid.yaml").string()),
              robotcontroller::jobs::MotionStatus::OK);
    ASSERT_EQ(runner.SetOperationMode(robotcontroller::jobs::OperationMode::MANUAL_T1), robotcontroller::jobs::MotionStatus::OK);
    ASSERT_EQ(runner.StartHoming(), robotcontroller::jobs::MotionStatus::OK);
    ASSERT_EQ(runner.RunUntilSettled(), robotcontroller::jobs::MotionStatus::OK);
    const robotcontroller::jobs::ToolFrameSnapshot tool{"welding_torch", "base", runner.Package().safety.tcp_xyz_mm, runner.Package().safety.tcp_rpy_rad};
    std::array<double, 3> tcp{}, rpy{};
    ASSERT_TRUE(robotcontroller::planning::ComputeAuthoritativeTcpPose11(runner.Package(), tool, runner.CurrentAllJointPositions(), tcp, rpy));
    EXPECT_NEAR(fx.handle->frames[0].transform_parent_to_frame[3], tcp[0], 1.0e-3);
    EXPECT_NEAR(fx.handle->frames[0].transform_parent_to_frame[7], tcp[1], 1.0e-3);
    EXPECT_NEAR(fx.handle->frames[0].transform_parent_to_frame[11], tcp[2], 1.0e-3);

    const std::string sf_json = nlohmann::json{
        {"schema_version", "skill-flow/1.0"}, {"program_id", "sf_b22_sh06b"}, {"module_name", "B22SH06B"},
        {"nodes", {
            {{"type", "lin"}, {"node_id", "n1"}, {"target_xyz_rpy_mm_rad", {tcp[0] + 5.0, tcp[1], tcp[2], rpy[0], rpy[1], rpy[2]}}, {"speed_mm_s", 100.0}},
            {{"type", "arc_start"}, {"node_id", "n2"}, {"recipe_id", "mig_steel"}},
            {{"type", "lin"}, {"node_id", "n3"}, {"target_xyz_rpy_mm_rad", {tcp[0] + 14.0, tcp[1], tcp[2], rpy[0], rpy[1], rpy[2]}}, {"speed_mm_s", 80.0}},
            {{"type", "arc_end"}, {"node_id", "n4"}, {"recipe_id", "mig_steel"}}
        }}}.dump();
    robotcontroller::exec::BurstProgramIr ir{};
    ASSERT_EQ(robotcontroller::exec::CompileSkillFlowToBurstIr(sf_json, ir), robotcontroller::exec::CompileStatus::OK);
    ASSERT_GE(ir.blocks.size(), 3u);
    robotcontroller::exec::BurstPreflightContext pctx{runner.Package(), tool, runner.CurrentAllJointPositions(), false, 1.0, 1.0};
    pctx.scene_requirement = robotcontroller::exec::SceneRequirement::REQUIRED_VERIFIED_WORLD;
    pctx.verified_world = fx.handle;
    pctx.world_check.expected_world_id = "cell_b22_sim";
    pctx.world_check.expected_revision = 42ULL;
    pctx.world_check.expected_calibration_revision = 7ULL;
    pctx.world_check.expected_world_sha256 = fx.handle->world_sha256;
    pctx.world_check.expected_snapshot_sha256 = fx.handle->snapshot_sha256;
    pctx.world_check.expected_scene_geometry_hash = fx.handle->scene_geometry_hash;
    pctx.world_check.require_sim_phase1 = true;
    pctx.world_check.require_fixture = true;
    pctx.world_check.require_clamp = true;
    pctx.world_check.required_object_ids = {"part_A", "fixture_B", "clamp_C"};
    std::size_t burst_blocks_checked = 0u;
    for (const auto& blk : ir.blocks) {
        if (blk.kind != robotcontroller::exec::IrBlockKind::MOTION_BURST) continue;
        robotcontroller::exec::BurstPreflightResult pres{};
        ASSERT_EQ(robotcontroller::exec::RunBurstPreflightPipeline(pctx, blk.motion_segments, pres),
                  robotcontroller::exec::BurstPreflightStatus::OK) << pres.diagnostic_code << ":" << pres.detail;
        EXPECT_EQ(pres.world_status, robotcontroller::planning::TeachingWorldStatus::OK);
        ASSERT_FALSE(pres.samples.empty());
        for (int j = 0; j < runner.Package().safety.num_joints; ++j) {
            pctx.start_q11[static_cast<std::size_t>(j)] = pres.samples.back().q_rad[j];
        }
        ++burst_blocks_checked;
    }
    EXPECT_EQ(burst_blocks_checked, 2u);

    // Teaching-aware SET_WORLD_SNAPSHOT ACK returns exact world_id, scene_revision, snapshot_sha256, calibration_revision (including -0.0 parity).
    std::array<double, 16> wp_tf{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    nlohmann::json last_snap = fx.doc["snapshot"];
    nlohmann::json teaching_ws = fx.doc["snapshot"];
    teaching_ws["frames"][0]["transform_parent_to_frame"][7] = -0.0;
    const nlohmann::json teaching_req = {
        {"world_id", fx.handle->world_id}, {"calibration_revision", 7},  // signed positive int
        {"world_snapshot", teaching_ws}};
    const auto t_ack = HandleMockSetWorldSnapshot(teaching_req, "wp_b22", fx, wp_tf, last_snap);
    EXPECT_TRUE(t_ack.value("ok", false));
    EXPECT_EQ(t_ack.value("world_id", ""), "cell_b22_sim");
    EXPECT_EQ(t_ack.value("scene_revision", 0ULL), 42ULL);
    EXPECT_EQ(t_ack.value("calibration_revision", 0ULL), 7ULL);
    EXPECT_EQ(t_ack.value("snapshot_sha256", ""), fx.handle->snapshot_sha256);
    robotcontroller::planning::ValidatedSceneView parsed_t{};
    EXPECT_EQ(robotcontroller::planning::ParseWorldSnapshotForPlanning(last_snap.dump(), parsed_t),
              robotcontroller::planning::CollisionVerdict::CLEAR);
    EXPECT_EQ(parsed_t.obstacles_base.size(), 3u);

    // Legacy SET_WORLD_SNAPSHOT (without world_id/calibration_revision and with frames=[] / obstacles=[]):
    // no fabricated teaching ACK fields, echoes signed int scene_revision, and reply snapshot has no dangling frame refs.
    const nlohmann::json legacy_req = {
        {"world_snapshot", {{"schema_version", "world-snapshot/0.1"}, {"ts_ns", 2000ULL}, {"scene_revision", 9},
                            {"producer", "robotcontroller"}, {"units", {{"length", "mm"}, {"angle", "rad"}}},
                            {"frames", nlohmann::json::array()}, {"obstacles", nlohmann::json::array()}}}};
    const auto l_ack = HandleMockSetWorldSnapshot(legacy_req, "wp_b22", fx, wp_tf, last_snap);
    EXPECT_TRUE(l_ack.value("ok", false));
    EXPECT_EQ(l_ack.value("scene_revision", 0ULL), 9ULL);
    EXPECT_EQ(l_ack.value("snapshot_sha256", "").size(), 64u);
    EXPECT_FALSE(l_ack.contains("world_id"));
    EXPECT_FALSE(l_ack.contains("calibration_revision"));
    robotcontroller::planning::ValidatedSceneView parsed_l{};
    EXPECT_EQ(robotcontroller::planning::ParseWorldSnapshotForPlanning(last_snap.dump(), parsed_l),
              robotcontroller::planning::CollisionVerdict::CLEAR);
    EXPECT_EQ(parsed_l.obstacles_base.size(), 3u);

    // Legacy caller using custom calibrated workpiece frame ("wp_f4") rebinds backfilled workpiece obstacle cleanly (no orphan wp_b22).
    const nlohmann::json f4_req = {
        {"world_snapshot", {{"schema_version", "world-snapshot/0.1"}, {"ts_ns", 3000ULL}, {"scene_revision", 11},
                            {"producer", "robotcontroller"}, {"units", {{"length", "mm"}, {"angle", "rad"}}},
                            {"frames", {{{"frame_id", "wp_f4"}, {"parent_id", "base"},
                                         {"transform_parent_to_frame", fx.doc["snapshot"]["frames"][0]["transform_parent_to_frame"]}}}},
                            {"obstacles", nlohmann::json::array()}}}};
    const auto f4_ack = HandleMockSetWorldSnapshot(f4_req, "wp_f4", fx, wp_tf, last_snap);
    EXPECT_TRUE(f4_ack.value("ok", false));
    EXPECT_EQ(f4_ack.value("scene_revision", 0ULL), 11ULL);
    robotcontroller::planning::ValidatedSceneView parsed_f4{};
    EXPECT_EQ(robotcontroller::planning::ParseWorldSnapshotForPlanning(last_snap.dump(), parsed_f4),
              robotcontroller::planning::CollisionVerdict::CLEAR);
    EXPECT_EQ(parsed_f4.obstacles_base.size(), 3u);

    // Negative controls: malformed/missing/zero/wrong-type SET_WORLD_SNAPSHOT fields reject INVALID_PAYLOAD without mutating wp_tf.
    const auto saved_wp_tf = wp_tf;
    const std::vector<nlohmann::json> bad_reqs = {
        nlohmann::json::object(),
        {{"world_snapshot", {{"schema_version", 123}, {"scene_revision", 1}}}},
        {{"world_snapshot", {{"schema_version", "world-snapshot/0.1"}, {"scene_revision", 0}}}},
        {{"world_snapshot", {{"schema_version", "world-snapshot/0.1"}, {"scene_revision", -5}}}},
        {{"world_snapshot", {{"schema_version", "world-snapshot/0.1"}, {"scene_revision", "42"}}}},
        {{"world_id", ""}, {"world_snapshot", fx.doc["snapshot"]}},
        {{"calibration_revision", 0}, {"world_snapshot", fx.doc["snapshot"]}},
        {{"calibration_revision", "7"}, {"world_snapshot", fx.doc["snapshot"]}},
        {{"world_snapshot", {{"schema_version", "world-snapshot/0.1"}, {"scene_revision", 5},
                             {"frames", {{{"frame_id", "wp_b22"}, {"transform_parent_to_frame", {1, 0, 0, "bad", 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1}}}}}}}}
    };
    for (const auto& br : bad_reqs) {
        const auto err_ack = HandleMockSetWorldSnapshot(br, "wp_b22", fx, wp_tf, last_snap);
        EXPECT_FALSE(err_ack.value("ok", true)) << br.dump();
        EXPECT_EQ(err_ack.value("error_code", ""), "INVALID_PAYLOAD") << br.dump();
    }
    EXPECT_EQ(wp_tf, saved_wp_tf);
}

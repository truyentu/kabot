// 4-group R3 verification suite for AI-TEACH-01-SH06C:
// Teaching-aware SET_WORLD_SNAPSHOT & 4-field WORLD_SNAPSHOT_ACK (world_id, scene_revision, snapshot_sha256,
// calibration_revision), canonical SHA-256 parity with verified-workcell-b22.json & -0.0 -> +0.0,
// zero ts_ns restamp across downstream RPCs, Belief World write protection, and legacy compatibility profile P.
#include "robotperception/policy/ModelRegistry.hpp"
#include "robotperception/policy/PerceptionDaemonHost.hpp"
#include <gtest/gtest.h>
#include <nlohmann/json.hpp>
#include <zmq.hpp>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <string>
#include <thread>
#include <vector>
#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#else
#include <sys/wait.h>
#include <unistd.h>
#endif

namespace robotperception::policy {
namespace {

constexpr const char* kVerifiedB22SnapSha256 = "e148fe7dc0dc31a746dff3acf71932558fdcffb4b9de8908d21e2f1fd65e455d";
constexpr uint64_t kVerifiedB22TsNs = 1000000000ULL;
constexpr uint64_t kVerifiedB22Rev = 42ULL;
constexpr uint64_t kVerifiedB22CalRev = 7ULL;
constexpr const char* kVerifiedB22WorldId = "cell_b22_sim";

// Exact snapshot sub-document of repo-controller-app/tests/fixtures/teaching/verified-workcell-b22.json.
nlohmann::json MakeVerifiedB22Snapshot(uint64_t rev = kVerifiedB22Rev, uint64_t ts_ns = kVerifiedB22TsNs) {
    return {
        {"schema_version", "world-snapshot/0.1"},
        {"ts_ns", ts_ns},
        {"scene_revision", rev},
        {"producer", "sim_fixture"},
        {"units", {{"length", "mm"}, {"angle", "rad"}}},
        {"frames", nlohmann::json::array({
            {{"frame_id", "wp_b22"}, {"parent_id", "base"}, {"transform_parent_to_frame", {
                1.0, 0.0, 0.0, -446.185932,
                0.0, 1.0, 0.0, 0.0,
                0.0, 0.0, 1.0, 1810.521966,
                0.0, 0.0, 0.0, 1.0}}}})},
        {"obstacles", nlohmann::json::array({
            {{"obstacle_id", "obb_part_A"}, {"frame_id", "wp_b22"}, {"kind", "workpiece"},
             {"center_mm", {10.0, 0.0, 62.0}}, {"half_extents_mm", {35.0, 25.0, 10.0}}, {"quat_wxyz", {1.0, 0.0, 0.0, 0.0}}},
            {{"obstacle_id", "obb_fixture_B"}, {"frame_id", "base"}, {"kind", "fixture"},
             {"center_mm", {-436.185932, 0.0, 1905.521966}}, {"half_extents_mm", {70.0, 50.0, 15.0}}, {"quat_wxyz", {1.0, 0.0, 0.0, 0.0}}},
            {{"obstacle_id", "obb_clamp_C"}, {"frame_id", "base"}, {"kind", "keepout"},
             {"center_mm", {-436.185932, -70.0, 1872.521966}}, {"half_extents_mm", {12.0, 12.0, 22.0}}, {"quat_wxyz", {1.0, 0.0, 0.0, 0.0}}}})}};
}

nlohmann::json SendRaw(zmq::socket_t& sock, const std::string& raw) {
    sock.send(zmq::buffer(raw), zmq::send_flags::none);
    zmq::message_t rep;
    if (!sock.recv(rep, zmq::recv_flags::none).has_value()) return nlohmann::json::object();
    return nlohmann::json::parse(std::string(static_cast<const char*>(rep.data()), rep.size()), nullptr, false);
}

nlohmann::json SendPerc(zmq::socket_t& sock, const std::string& type, const std::string& cid,
                        nlohmann::json payload = nlohmann::json::object()) {
    if (payload.is_null()) payload = nlohmann::json::object();
    const std::string raw = nlohmann::json{
        {"schema_version", "perception-ipc/0.1"}, {"type", type},
        {"correlation_id", cid}, {"ts_ms", 100}, {"payload", std::move(payload)}}.dump();
    return SendRaw(sock, raw);
}

struct InprocDaemonRig {
    std::filesystem::path dir;
    PerceptionDaemonHost host;
    zmq::context_t zctx{1};
    zmq::socket_t req{zctx, zmq::socket_type::req};

    explicit InprocDaemonRig(const std::string& tag)
        : dir(std::filesystem::path(ROBOTPERCEPTION_TEST_SCRATCH_DIR) /
              (tag + "_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()))),
          host(MakeCfg(dir)) {
        std::error_code ec;
        std::filesystem::create_directories(dir, ec);
        EXPECT_EQ(host.StartAsync(), PerceptionDaemonStatus::OK);
        req.set(zmq::sockopt::linger, 0);
        req.set(zmq::sockopt::rcvtimeo, 3000);
        req.set(zmq::sockopt::sndtimeo, 3000);
        req.connect(host.BoundRepEndpoint());
    }
    ~InprocDaemonRig() {
        req.close();
        (void)host.Stop();
    }

    static PerceptionDaemonConfig MakeCfg(const std::filesystem::path& d) {
        PerceptionDaemonConfig cfg{};
        cfg.rep_endpoint = "tcp://127.0.0.1:0";
        cfg.data_dir = d / "d9";
        cfg.max_runtime_ms = 60000ULL;
        return cfg;
    }
};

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

bool OracleTeachingSyncShouldPass(bool wid_ok, bool cal_ok, bool frz_ok, bool obs_ok,
                                  bool sha_ok, bool rev_ok, bool belief_kind, bool belief_locked) {
    if (belief_kind || belief_locked) return false;
    return wid_ok && cal_ok && frz_ok && obs_ok && sha_ok && rev_ok;
}

}  // namespace

// ============================================================================
// GROUP 1: UNIT TESTS
// ============================================================================

TEST(TeachingWorldAckR3, UnitTeachingSyncFourFieldAckParityDownstreamNoRestampAndBeliefProtection) {
    InprocDaemonRig rig("sh06c_unit");
    const auto ws_b22 = MakeVerifiedB22Snapshot();

    // 1. Valid teaching-aware SET_WORLD_SNAPSHOT (object form) -> exact 4-field ACK + canonical SHA-256 parity with verified-workcell-b22.json!
    {
        const auto ack = SendPerc(rig.req, "SET_WORLD_SNAPSHOT", "c-t1", {
            {"world_id", kVerifiedB22WorldId}, {"calibration_revision", kVerifiedB22CalRev},
            {"freeze_timestamp", true}, {"world_snapshot", ws_b22}});
        ASSERT_EQ(ack.value("type", ""), "WORLD_SNAPSHOT_ACK") << ack.dump();
        const auto& pl = ack["payload"];
        EXPECT_TRUE(pl.value("ok", false));
        EXPECT_EQ(pl.value("world_id", ""), kVerifiedB22WorldId);
        EXPECT_EQ(pl.value("scene_revision", 0ULL), kVerifiedB22Rev);
        EXPECT_EQ(pl.value("snapshot_sha256", ""), kVerifiedB22SnapSha256);
        EXPECT_EQ(pl.value("calibration_revision", 0ULL), kVerifiedB22CalRev);
    }

    // 2. Canonical parity: -0.0 -> +0.0 normalization in both world_snapshot object AND world_snapshot_json string,
    //    plus optional server-side cross-check expectations & session_id!
    {
        auto ws_neg0 = ws_b22;
        ws_neg0["frames"][0]["transform_parent_to_frame"][1] = -0.0;
        ws_neg0["obstacles"][0]["center_mm"][1] = -0.0;
        const auto ack_obj = SendPerc(rig.req, "SET_WORLD_SNAPSHOT", "c-neg0-obj", {
            {"world_id", kVerifiedB22WorldId}, {"expected_world_id", kVerifiedB22WorldId},
            {"calibration_revision", kVerifiedB22CalRev}, {"expected_calibration_revision", kVerifiedB22CalRev},
            {"expected_scene_revision", kVerifiedB22Rev}, {"expected_snapshot_sha256", kVerifiedB22SnapSha256},
            {"world_kind", "sim"}, {"clock_domain", "SIMULATION"}, {"teaching_sync", true}, {"session_id", "sess_sh06c_01"},
            {"world_snapshot", ws_neg0}});
        ASSERT_EQ(ack_obj.value("type", ""), "WORLD_SNAPSHOT_ACK") << ack_obj.dump();
        EXPECT_EQ(ack_obj["payload"].value("snapshot_sha256", ""), kVerifiedB22SnapSha256);

        std::string raw_ws = ws_b22.dump();
        const auto pos = raw_ws.find("62.0");
        ASSERT_NE(pos, std::string::npos);
        std::string raw_ws_neg0 = raw_ws;
        const auto zpos = raw_ws_neg0.find(",0.0,62.0");
        ASSERT_NE(zpos, std::string::npos);
        raw_ws_neg0.replace(zpos, 9u, ",-0.0,62.0");
        const auto ack_str = SendPerc(rig.req, "SET_WORLD_SNAPSHOT", "c-neg0-str", {
            {"world_id", kVerifiedB22WorldId}, {"calibration_revision", kVerifiedB22CalRev},
            {"snapshot_sha256", kVerifiedB22SnapSha256}, {"scene_revision", kVerifiedB22Rev},
            {"world_snapshot_json", raw_ws_neg0}});
        ASSERT_EQ(ack_str.value("type", ""), "WORLD_SNAPSHOT_ACK") << ack_str.dump();
        EXPECT_EQ(ack_str["payload"].value("snapshot_sha256", ""), kVerifiedB22SnapSha256);
    }

    // 3. Zero ts_ns restamp across GET_WORLD_SNAPSHOT & ALL downstream perception RPCs!
    {
        const auto gws = SendPerc(rig.req, "GET_WORLD_SNAPSHOT", "c-gws");
        ASSERT_EQ(gws.value("type", ""), "WORLD_SNAPSHOT") << gws.dump();
        const auto& gpl = gws["payload"];
        EXPECT_EQ(gpl.value("world_id", ""), kVerifiedB22WorldId);
        EXPECT_EQ(gpl.value("calibration_revision", 0ULL), kVerifiedB22CalRev);
        EXPECT_EQ(gpl.value("snapshot_sha256", ""), kVerifiedB22SnapSha256);
        EXPECT_EQ(gpl["world_snapshot"].value("ts_ns", 0ULL), kVerifiedB22TsNs);
        EXPECT_EQ(gpl["world_snapshot"].value("scene_revision", 0ULL), kVerifiedB22Rev);
        const std::string got_canon = gpl["world_snapshot"].dump(-1, ' ', false, nlohmann::json::error_handler_t::strict);
        EXPECT_EQ(ComputeSha256Hex(got_canon), kVerifiedB22SnapSha256);

        const auto loc1 = SendPerc(rig.req, "LOCATE_WORKPIECE_6D", "c-loc1",
                                   {{"workpiece_frame_id", "wp_b22"}, {"preserve_world_ts", true}});
        ASSERT_EQ(loc1.value("type", ""), "WORKPIECE_POSE_PROPOSAL") << loc1.dump();
        EXPECT_EQ(loc1["payload"]["world_snapshot"].value("ts_ns", 0ULL), kVerifiedB22TsNs);
        EXPECT_EQ(loc1["payload"]["world_snapshot"].value("scene_revision", 0ULL), kVerifiedB22Rev);
        EXPECT_EQ(loc1["payload"]["workpiece_pose_proposal"].value("scene_revision", 0ULL), kVerifiedB22Rev);
        EXPECT_EQ(ComputeSha256Hex(loc1["payload"]["world_snapshot"].dump(-1, ' ', false, nlohmann::json::error_handler_t::strict)), kVerifiedB22SnapSha256);

        // Even WITHOUT preserve_world_ts on LOCATE/SCAN/CAD/GROOVE/BEAD, freeze_world_ts_==true MUST prevent restamping!
        const auto loc2 = SendPerc(rig.req, "LOCATE_WORKPIECE_6D", "c-loc2", {{"workpiece_frame_id", "wp_b22"}});
        ASSERT_EQ(loc2.value("type", ""), "WORKPIECE_POSE_PROPOSAL") << loc2.dump();
        EXPECT_EQ(loc2["payload"]["world_snapshot"].value("ts_ns", 0ULL), kVerifiedB22TsNs);

        const auto seam = SendPerc(rig.req, "SCAN_EXTRACT_SEAM", "c-seam", {{"workpiece_frame_id", "wp_b22"}, {"fixture_preset", "fillet_clean"}});
        ASSERT_EQ(seam.value("type", ""), "SEAM_PROPOSAL") << seam.dump();
        EXPECT_EQ(seam["payload"]["world_snapshot"].value("ts_ns", 0ULL), kVerifiedB22TsNs);
        EXPECT_EQ(ComputeSha256Hex(seam["payload"]["world_snapshot"].dump(-1, ' ', false, nlohmann::json::error_handler_t::strict)), kVerifiedB22SnapSha256);

        const auto cad = SendPerc(rig.req, "EXTRACT_CAD_SEAMS", "c-cad", {{"workpiece_frame_id", "wp_b22"}});
        ASSERT_EQ(cad.value("type", ""), "CAD_SEAM_PROPOSALS") << cad.dump();
        EXPECT_EQ(cad["payload"]["world_snapshot"].value("ts_ns", 0ULL), kVerifiedB22TsNs);
        EXPECT_EQ(ComputeSha256Hex(cad["payload"]["world_snapshot"].dump(-1, ' ', false, nlohmann::json::error_handler_t::strict)), kVerifiedB22SnapSha256);

        const auto grv = SendPerc(rig.req, "ANALYZE_CURVED_GROOVE", "c-grv", {{"workpiece_frame_id", "wp_b22"}});
        ASSERT_EQ(grv.value("type", ""), "CURVED_GROOVE_PROPOSAL") << grv.dump();
        EXPECT_EQ(grv["payload"]["world_snapshot"].value("ts_ns", 0ULL), kVerifiedB22TsNs);

        const auto bead = SendPerc(rig.req, "INSPECT_WELD_BEAD", "c-bead",
                                   {{"workpiece_frame_id", "wp_b22"}, {"seam_id", "S1"}, {"bead_preset", "iso5817_pass"}});
        ASSERT_EQ(bead.value("type", ""), "WELD_BEAD_INSPECTION") << bead.dump();
        EXPECT_EQ(bead["payload"]["world_snapshot"].value("ts_ns", 0ULL), kVerifiedB22TsNs);
    }

    // 3b. Integer-valued canonical snapshot (semantic-world-b22 style) + UINT64_MAX revision/calibration_revision/ts_ns parity!
    {
        constexpr uint64_t kMaxU64 = UINT64_MAX;
        nlohmann::json ws_int = {
            {"schema_version", "world-snapshot/0.1"}, {"ts_ns", kMaxU64}, {"scene_revision", kMaxU64}, {"producer", "sim_fixture"},
            {"units", {{"length", "mm"}, {"angle", "rad"}}},
            {"frames", nlohmann::json::array({{{"frame_id", "wp_int"}, {"parent_id", "base"},
                {"transform_parent_to_frame", {1, 0, 0, 400, 0, 1, 0, 0, 0, 0, 1, 500, 0, 0, 0, 1}}}})},
            {"obstacles", nlohmann::json::array({{{"obstacle_id", "obb_int"}, {"frame_id", "wp_int"}, {"kind", "keepout"},
                {"center_mm", {10, 0, 62}}, {"half_extents_mm", {10, 10, 30}}, {"quat_wxyz", {1, 0, 0, 0}}}})}};
        const std::string exp_int_sha = ComputeSha256Hex(ws_int.dump(-1, ' ', false, nlohmann::json::error_handler_t::strict));
        const auto ack_u64 = SendPerc(rig.req, "SET_WORLD_SNAPSHOT", "c-u64", {
            {"world_id", "cell_u64"}, {"calibration_revision", kMaxU64}, {"world_snapshot", ws_int}});
        ASSERT_EQ(ack_u64.value("type", ""), "WORLD_SNAPSHOT_ACK") << ack_u64.dump();
        EXPECT_EQ(ack_u64["payload"].value("calibration_revision", 0ULL), kMaxU64);
        EXPECT_EQ(ack_u64["payload"].value("scene_revision", 0ULL), kMaxU64);
        EXPECT_EQ(ack_u64["payload"].value("snapshot_sha256", ""), exp_int_sha);
        const auto gws_i = SendPerc(rig.req, "GET_WORLD_SNAPSHOT", "c-u64-gws");
        EXPECT_EQ(ComputeSha256Hex(gws_i["payload"]["world_snapshot"].dump(-1, ' ', false, nlohmann::json::error_handler_t::strict)), exp_int_sha);
        const auto loc_i = SendPerc(rig.req, "LOCATE_WORKPIECE_6D", "c-u64-loc", {{"workpiece_frame_id", "wp_int"}});
        ASSERT_EQ(loc_i.value("type", ""), "WORKPIECE_POSE_PROPOSAL") << loc_i.dump();
        EXPECT_EQ(ComputeSha256Hex(loc_i["payload"]["world_snapshot"].dump(-1, ' ', false, nlohmann::json::error_handler_t::strict)), exp_int_sha);
        // Restore verified-workcell-b22 before negative tests.
        ASSERT_EQ(SendPerc(rig.req, "SET_WORLD_SNAPSHOT", "c-restore-b22", {
            {"world_id", kVerifiedB22WorldId}, {"calibration_revision", kVerifiedB22CalRev},
            {"freeze_timestamp", true}, {"world_snapshot", ws_b22}}).value("type", ""), "WORLD_SNAPSHOT_ACK");
    }

    // 4. Negative controls: EVERY malformed / mismatched / empty-obstacle / duplicate-key / BOM / NUL / belief-write teaching sync
    //    MUST fail closed and leave prior valid teaching world (rev 42, e148fe7d...) completely intact!
    auto make_teach_pl = [&]() {
        return nlohmann::json{
            {"world_id", "cell_other"}, {"calibration_revision", 9ULL},
            {"freeze_timestamp", true}, {"world_snapshot", MakeVerifiedB22Snapshot(99ULL, 2000000000ULL)}};
    };
    struct NegCase {
        const char* name;
        const char* expected_err;
        nlohmann::json pl;
    };
    auto ws_empty_obs = MakeVerifiedB22Snapshot(99ULL, 2000000000ULL);
    ws_empty_obs["obstacles"] = nlohmann::json::array();
    auto ws_extra_key = MakeVerifiedB22Snapshot(99ULL, 2000000000ULL);
    ws_extra_key["extra_field"] = 1;
    auto ws_extra_unit = MakeVerifiedB22Snapshot(99ULL, 2000000000ULL);
    ws_extra_unit["units"]["extra"] = "x";
    auto ws_extra_frame_key = MakeVerifiedB22Snapshot(99ULL, 2000000000ULL);
    ws_extra_frame_key["frames"][0]["rogue"] = true;
    auto ws_extra_obb_key = MakeVerifiedB22Snapshot(99ULL, 2000000000ULL);
    ws_extra_obb_key["obstacles"][0]["rogue"] = 123;
    auto ws_nested_4x4 = MakeVerifiedB22Snapshot(99ULL, 2000000000ULL);
    ws_nested_4x4["frames"][0]["transform_parent_to_frame"] = nlohmann::json::array({
        {1.0, 0.0, 0.0, -446.0}, {0.0, 1.0, 0.0, 0.0}, {0.0, 0.0, 1.0, 1810.0}, {0.0, 0.0, 0.0, 1.0}});
    auto ws_float_rev = MakeVerifiedB22Snapshot(99ULL, 2000000000ULL);
    ws_float_rev["scene_revision"] = 99.0;
    auto ws_zero_ts = MakeVerifiedB22Snapshot(99ULL, 2000000000ULL);
    ws_zero_ts["ts_ns"] = 0ULL;

    std::vector<NegCase> negs;
    auto add_neg = [&](const char* nm, const char* ec, nlohmann::json p) { negs.push_back({nm, ec, std::move(p)}); };
    { auto p = make_teach_pl(); p.erase("world_id"); add_neg("missing_world_id", "INVALID_PAYLOAD", std::move(p)); }
    { auto p = make_teach_pl(); p["world_id"] = ""; add_neg("empty_world_id", "INVALID_PAYLOAD", std::move(p)); }
    { auto p = make_teach_pl(); p["world_id"] = "CON"; add_neg("dos_world_id", "INVALID_PAYLOAD", std::move(p)); }
    { auto p = make_teach_pl(); p["world_id"] = "bad/path"; add_neg("slash_world_id", "INVALID_PAYLOAD", std::move(p)); }
    { auto p = make_teach_pl(); p["expected_world_id"] = "different_cell"; add_neg("exp_wid_mismatch", "WORLD_ID_MISMATCH", std::move(p)); }
    { auto p = make_teach_pl(); p["expected_snapshot_sha"] = kVerifiedB22SnapSha256; add_neg("unknown_typo_key", "INVALID_PAYLOAD", std::move(p)); }
    { auto p = make_teach_pl(); p["world_kind"] = "sim"; p["clock_domain"] = "MONOTONIC"; add_neg("sim_monotonic_mismatch", "WORLD_CLOCK_MISMATCH", std::move(p)); }
    { auto p = make_teach_pl(); p.erase("calibration_revision"); add_neg("missing_cal_rev", "INVALID_PAYLOAD", std::move(p)); }
    { auto p = make_teach_pl(); p["calibration_revision"] = 0ULL; add_neg("zero_cal_rev", "INVALID_PAYLOAD", std::move(p)); }
    { auto p = make_teach_pl(); p["calibration_revision"] = -5; add_neg("neg_cal_rev", "INVALID_PAYLOAD", std::move(p)); }
    { auto p = make_teach_pl(); p["calibration_revision"] = 7.0; add_neg("float_cal_rev", "INVALID_PAYLOAD", std::move(p)); }
    { auto p = make_teach_pl(); p["calibration_revision"] = true; add_neg("bool_cal_rev", "INVALID_PAYLOAD", std::move(p)); }
    { auto p = make_teach_pl(); p["calibration_revision"] = "7"; add_neg("str_cal_rev", "INVALID_PAYLOAD", std::move(p)); }
    { auto p = make_teach_pl(); p["expected_calibration_revision"] = 10ULL; add_neg("exp_cal_mismatch", "CALIBRATION_REVISION_MISMATCH", std::move(p)); }
    { auto p = make_teach_pl(); p["freeze_timestamp"] = false; add_neg("freeze_false", "INVALID_PAYLOAD", std::move(p)); }
    { auto p = make_teach_pl(); p["freeze_timestamp"] = 1; add_neg("freeze_int", "INVALID_PAYLOAD", std::move(p)); }
    { auto p = make_teach_pl(); p["teaching_sync"] = false; add_neg("teach_sync_false", "INVALID_PAYLOAD", std::move(p)); }
    { auto p = make_teach_pl(); p["clock_domain"] = "WALL"; add_neg("bad_clock_domain", "INVALID_PAYLOAD", std::move(p)); }
    { auto p = make_teach_pl(); p["world_kind"] = "belief"; add_neg("teach_belief_kind", "BELIEF_WORLD_WRITE_FORBIDDEN", std::move(p)); }
    { auto p = make_teach_pl(); p["world_kind"] = "hybrid"; add_neg("bad_world_kind", "INVALID_PAYLOAD", std::move(p)); }
    { auto p = make_teach_pl(); p.erase("world_snapshot"); add_neg("missing_ws", "INVALID_PAYLOAD", std::move(p)); }
    { auto p = make_teach_pl(); p["world_snapshot_json"] = ws_b22.dump(); add_neg("dual_ws_fields", "INVALID_PAYLOAD", std::move(p)); }
    { auto p = make_teach_pl(); p["world_snapshot"] = ws_empty_obs; add_neg("empty_obstacles", "EMPTY_WORLD_OBSTACLES", std::move(p)); }
    { auto p = make_teach_pl(); p["world_snapshot"] = ws_extra_key; add_neg("extra_ws_key", "INVALID_PAYLOAD", std::move(p)); }
    { auto p = make_teach_pl(); p["world_snapshot"] = ws_extra_unit; add_neg("extra_units_key", "INVALID_PAYLOAD", std::move(p)); }
    { auto p = make_teach_pl(); p["world_snapshot"] = ws_extra_frame_key; add_neg("extra_frame_key", "INVALID_PAYLOAD", std::move(p)); }
    { auto p = make_teach_pl(); p["world_snapshot"] = ws_extra_obb_key; add_neg("extra_obb_key", "INVALID_PAYLOAD", std::move(p)); }
    { auto p = make_teach_pl(); p["world_snapshot"] = ws_nested_4x4; add_neg("nested_4x4_tf", "INVALID_PAYLOAD", std::move(p)); }
    { auto p = make_teach_pl(); p["world_snapshot"] = ws_float_rev; add_neg("float_ws_rev", "INVALID_PAYLOAD", std::move(p)); }
    { auto p = make_teach_pl(); p["world_snapshot"] = ws_zero_ts; add_neg("zero_ws_ts", "INVALID_PAYLOAD", std::move(p)); }
    { auto p = make_teach_pl(); p["expected_scene_revision"] = 42ULL; add_neg("exp_rev_mismatch", "SCENE_REVISION_MISMATCH", std::move(p)); }
    { auto p = make_teach_pl(); p["scene_revision"] = 42ULL; add_neg("rev_mismatch", "SCENE_REVISION_MISMATCH", std::move(p)); }
    { auto p = make_teach_pl(); p["expected_snapshot_sha256"] = std::string(64u, '0'); add_neg("sha_mismatch", "SNAPSHOT_HASH_MISMATCH", std::move(p)); }
    { auto p = make_teach_pl(); p["expected_snapshot_sha256"] = std::string(64u, 'A'); add_neg("sha_upper", "INVALID_PAYLOAD", std::move(p)); }
    { auto p = make_teach_pl(); p["snapshot_sha256"] = "short"; add_neg("sha_short", "INVALID_PAYLOAD", std::move(p)); }
    { auto p = make_teach_pl(); p.erase("world_snapshot"); p["world_snapshot_json"] = std::string("\xEF\xBB\xBF") + ws_b22.dump(); add_neg("bom_ws_json", "MALFORMED_JSON", std::move(p)); }
    { auto p = make_teach_pl(); p.erase("world_snapshot"); p["world_snapshot_json"] = "{\"ts_ns\":1,\"ts_ns\":2}"; add_neg("dup_inside_ws_json", "MALFORMED_JSON", std::move(p)); }
    { auto p = make_teach_pl(); p.erase("world_snapshot"); p["world_snapshot_json"] = "{\"a\":1e309}"; add_neg("nonfinite_ws_json", "MALFORMED_JSON", std::move(p)); }

    for (const auto& nc : negs) {
        const auto rep = SendPerc(rig.req, "SET_WORLD_SNAPSHOT", std::string("neg-") + nc.name, nc.pl);
        EXPECT_EQ(rep.value("type", ""), "ERROR") << nc.name << " resp=" << rep.dump();
        EXPECT_EQ(rep["payload"].value("error_code", ""), nc.expected_err) << nc.name << " resp=" << rep.dump();
    }

    // Raw JSON smuggling: duplicate keys in payload, unicode-escaped duplicate key, decoded \u0000, depth > 64, outer BOM, trailing garbage!
    {
        const std::string dup_pl = std::string("{\"schema_version\":\"perception-ipc/0.1\",\"type\":\"SET_WORLD_SNAPSHOT\",\"correlation_id\":\"dup1\",\"ts_ms\":1,\"payload\":{") +
            "\"world_id\":\"a\",\"world_id\":\"b\",\"calibration_revision\":7,\"world_snapshot\":" + ws_b22.dump() + "}}";
        const auto r1 = SendRaw(rig.req, dup_pl);
        EXPECT_EQ(r1.value("type", ""), "ERROR");
        EXPECT_EQ(r1["payload"].value("error_code", ""), "MALFORMED_JSON");

        const std::string dup_u = std::string("{\"schema_version\":\"perception-ipc/0.1\",\"type\":\"SET_WORLD_SNAPSHOT\",\"correlation_id\":\"dupu\",\"ts_ms\":1,\"payload\":{") +
            "\"world_id\":\"a\",\"world_\\u0069d\":\"b\",\"calibration_revision\":7,\"world_snapshot\":" + ws_b22.dump() + "}}";
        const auto r2 = SendRaw(rig.req, dup_u);
        EXPECT_EQ(r2.value("type", ""), "ERROR");
        EXPECT_EQ(r2["payload"].value("error_code", ""), "MALFORMED_JSON");

        const std::string nul_s = std::string("{\"schema_version\":\"perception-ipc/0.1\",\"type\":\"SET_WORLD_SNAPSHOT\",\"correlation_id\":\"nul\",\"ts_ms\":1,\"payload\":{") +
            "\"world_id\":\"a\\u0000b\",\"calibration_revision\":7,\"world_snapshot\":" + ws_b22.dump() + "}}";
        const auto r3 = SendRaw(rig.req, nul_s);
        EXPECT_EQ(r3.value("type", ""), "ERROR");
        EXPECT_EQ(r3["payload"].value("error_code", ""), "MALFORMED_JSON");

        std::string deep = "{\"schema_version\":\"perception-ipc/0.1\",\"type\":\"SET_WORLD_SNAPSHOT\",\"correlation_id\":\"deep\",\"ts_ms\":1,\"payload\":{\"world_id\":\"w\",\"calibration_revision\":7,\"world_snapshot\":";
        for (int d = 0; d < 70; ++d) deep += "[";
        deep += "1";
        for (int d = 0; d < 70; ++d) deep += "]";
        deep += "}}";
        const auto r4 = SendRaw(rig.req, deep);
        EXPECT_EQ(r4.value("type", ""), "ERROR");
        EXPECT_EQ(r4["payload"].value("error_code", ""), "MALFORMED_JSON");

        const std::string outer_bom = std::string("\xEF\xBB\xBF") + nlohmann::json{
            {"schema_version", "perception-ipc/0.1"}, {"type", "SET_WORLD_SNAPSHOT"}, {"correlation_id", "bom"}, {"ts_ms", 1},
            {"payload", {{"world_id", kVerifiedB22WorldId}, {"calibration_revision", 7ULL}, {"world_snapshot", ws_b22}}}}.dump();
        const auto r5 = SendRaw(rig.req, outer_bom);
        EXPECT_EQ(r5.value("type", ""), "ERROR");
        EXPECT_EQ(r5["payload"].value("error_code", ""), "MALFORMED_JSON");

        const std::string trailing = nlohmann::json{
            {"schema_version", "perception-ipc/0.1"}, {"type", "SET_WORLD_SNAPSHOT"}, {"correlation_id", "trl"}, {"ts_ms", 1},
            {"payload", {{"world_id", kVerifiedB22WorldId}, {"calibration_revision", 7ULL}, {"world_snapshot", ws_b22}}}}.dump() + " trailing";
        const auto r6 = SendRaw(rig.req, trailing);
        EXPECT_EQ(r6.value("type", ""), "ERROR");
        EXPECT_EQ(r6["payload"].value("error_code", ""), "MALFORMED_JSON");
    }

    // Prior valid teaching world MUST remain completely intact after all rejections!
    {
        const auto gws = SendPerc(rig.req, "GET_WORLD_SNAPSHOT", "c-still-intact");
        ASSERT_EQ(gws.value("type", ""), "WORLD_SNAPSHOT");
        EXPECT_EQ(gws["payload"].value("world_id", ""), kVerifiedB22WorldId);
        EXPECT_EQ(gws["payload"].value("snapshot_sha256", ""), kVerifiedB22SnapSha256);
        EXPECT_EQ(gws["payload"]["world_snapshot"].value("scene_revision", 0ULL), kVerifiedB22Rev);
        EXPECT_EQ(gws["payload"]["world_snapshot"].value("ts_ns", 0ULL), kVerifiedB22TsNs);
    }

    // 5. Legacy compatibility profile P: legacy SET_WORLD_SNAPSHOT (even empty obstacles) works & fabricates ZERO teaching ACK fields!
    {
        auto ws_leg = ws_b22;
        ws_leg["scene_revision"] = 15ULL;
        ws_leg["ts_ns"] = 555000ULL;
        ws_leg["obstacles"] = nlohmann::json::array();
        const auto ack_leg = SendPerc(rig.req, "SET_WORLD_SNAPSHOT", "c-leg", {{"world_snapshot", ws_leg}});
        ASSERT_EQ(ack_leg.value("type", ""), "WORLD_SNAPSHOT_ACK") << ack_leg.dump();
        EXPECT_TRUE(ack_leg["payload"].value("ok", false));
        EXPECT_EQ(ack_leg["payload"].value("scene_revision", 0ULL), 15ULL);
        EXPECT_FALSE(ack_leg["payload"].contains("world_id"));
        EXPECT_FALSE(ack_leg["payload"].contains("calibration_revision"));
        EXPECT_FALSE(ack_leg["payload"].contains("snapshot_sha256"));

        const auto gws_leg = SendPerc(rig.req, "GET_WORLD_SNAPSHOT", "c-gws-leg");
        ASSERT_EQ(gws_leg.value("type", ""), "WORLD_SNAPSHOT");
        EXPECT_FALSE(gws_leg["payload"].contains("world_id"));
        EXPECT_FALSE(gws_leg["payload"].contains("calibration_revision"));
        EXPECT_FALSE(gws_leg["payload"].contains("snapshot_sha256"));
        EXPECT_GT(gws_leg["payload"]["world_snapshot"].value("ts_ns", 0ULL), 555000ULL);
    }

    // 6. Operational Belief World Protection (MAJOR-1 & MAJOR-3):
    //    - sim_fixture producer rejected on world_kind="belief"
    //    - freeze_timestamp: false rejected on world_kind="belief"; omitted freeze_timestamp defaults to true (zero restamp!)
    //    - once daemon holds an operational Belief World, BOTH teaching-aware AND untagged legacy SET_WORLD_SNAPSHOT
    //      MUST be rejected fail-closed with BELIEF_WORLD_WRITE_FORBIDDEN, while explicit operational belief updates still succeed!
    {
        auto ws_bel_sim = MakeVerifiedB22Snapshot(87ULL, 877000000ULL);
        const auto rej_sim = SendPerc(rig.req, "SET_WORLD_SNAPSHOT", "c-bel-sim-rej",
                                      {{"world_kind", "belief"}, {"world_snapshot", ws_bel_sim}});
        EXPECT_EQ(rej_sim.value("type", ""), "ERROR");
        EXPECT_EQ(rej_sim["payload"].value("error_code", ""), "BELIEF_WORLD_WRITE_FORBIDDEN");

        auto ws_bel = MakeVerifiedB22Snapshot(88ULL, 888000000ULL);
        ws_bel["producer"] = "perception_scan";
        const auto rej_unfrz = SendPerc(rig.req, "SET_WORLD_SNAPSHOT", "c-bel-unfrz",
                                        {{"world_kind", "belief"}, {"freeze_timestamp", false}, {"world_snapshot", ws_bel}});
        EXPECT_EQ(rej_unfrz.value("type", ""), "ERROR");
        EXPECT_EQ(rej_unfrz["payload"].value("error_code", ""), "INVALID_PAYLOAD");

        const auto rej_bel_dup = SendPerc(rig.req, "SET_WORLD_SNAPSHOT", "c-bel-dup-json",
                                          {{"world_kind", "belief"}, {"world_snapshot_json", "{\"ts_ns\":1,\"ts_ns\":2}"}});
        EXPECT_EQ(rej_bel_dup.value("type", ""), "ERROR");
        EXPECT_EQ(rej_bel_dup["payload"].value("error_code", ""), "MALFORMED_JSON");

        const auto rej_bel_bom = SendPerc(rig.req, "SET_WORLD_SNAPSHOT", "c-bel-bom-json",
                                          {{"world_kind", "belief"}, {"world_snapshot_json", std::string("\xEF\xBB\xBF") + ws_bel.dump()}});
        EXPECT_EQ(rej_bel_bom.value("type", ""), "ERROR");
        EXPECT_EQ(rej_bel_bom["payload"].value("error_code", ""), "MALFORMED_JSON");

        // Omitted freeze_timestamp on operational belief MUST default to freeze_world_ts_ = true (zero restamp!).
        const auto ack_bel = SendPerc(rig.req, "SET_WORLD_SNAPSHOT", "c-bel-op",
                                      {{"world_kind", "belief"}, {"world_snapshot", ws_bel}});
        ASSERT_EQ(ack_bel.value("type", ""), "WORLD_SNAPSHOT_ACK") << ack_bel.dump();
        EXPECT_EQ(ack_bel["payload"].value("scene_revision", 0ULL), 88ULL);
        EXPECT_FALSE(ack_bel["payload"].contains("world_id"));

        const auto gws_b0 = SendPerc(rig.req, "GET_WORLD_SNAPSHOT", "c-gws-b0");
        EXPECT_EQ(gws_b0["payload"]["world_snapshot"].value("scene_revision", 0ULL), 88ULL);
        EXPECT_EQ(gws_b0["payload"]["world_snapshot"].value("ts_ns", 0ULL), 888000000ULL);

        const auto blk1 = SendPerc(rig.req, "SET_WORLD_SNAPSHOT", "c-bel-blk1", {
            {"world_id", kVerifiedB22WorldId}, {"calibration_revision", kVerifiedB22CalRev},
            {"freeze_timestamp", true}, {"world_snapshot", ws_b22}});
        EXPECT_EQ(blk1.value("type", ""), "ERROR");
        EXPECT_EQ(blk1["payload"].value("error_code", ""), "BELIEF_WORLD_WRITE_FORBIDDEN");

        // Untagged legacy SET_WORLD_SNAPSHOT MUST ALSO be rejected fail-closed once operational Belief World is active!
        auto ws_leg2 = MakeVerifiedB22Snapshot(89ULL, 889000000ULL);
        const auto blk_untagged = SendPerc(rig.req, "SET_WORLD_SNAPSHOT", "c-untagged-after-bel", {{"world_snapshot", ws_leg2}});
        EXPECT_EQ(blk_untagged.value("type", ""), "ERROR");
        EXPECT_EQ(blk_untagged["payload"].value("error_code", ""), "BELIEF_WORLD_WRITE_FORBIDDEN");

        const auto gws_b1 = SendPerc(rig.req, "GET_WORLD_SNAPSHOT", "c-gws-b1");
        EXPECT_EQ(gws_b1["payload"]["world_snapshot"].value("scene_revision", 0ULL), 88ULL);
        EXPECT_EQ(gws_b1["payload"]["world_snapshot"].value("ts_ns", 0ULL), 888000000ULL);

        // Explicit operational Belief World update (non-sim producer) STILL succeeds cleanly!
        auto ws_bel2 = MakeVerifiedB22Snapshot(90ULL, 900000000ULL);
        ws_bel2["producer"] = "perception_scan";
        const auto ack_bel2 = SendPerc(rig.req, "SET_WORLD_SNAPSHOT", "c-bel-upd",
                                       {{"world_kind", "belief"}, {"world_snapshot", ws_bel2}});
        ASSERT_EQ(ack_bel2.value("type", ""), "WORLD_SNAPSHOT_ACK") << ack_bel2.dump();
        EXPECT_EQ(ack_bel2["payload"].value("scene_revision", 0ULL), 90ULL);
    }
}

TEST(TeachingWorldAckR3, UnitOutOfProcessDaemonEndToEndTeachingSyncAndCleanExit) {
    std::error_code ec;
    const auto run_dir = std::filesystem::path(ROBOTPERCEPTION_TEST_SCRATCH_DIR) /
                         ("sh06c_oop_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    const auto data_dir = run_dir / "d9", ready_file = run_dir / "ready.json", stop_file = run_dir / "stop";
    std::filesystem::create_directories(data_dir, ec);
#ifdef _WIN32
    std::string cmd = "\"" + std::string(ROBOTPERCEPTION_DAEMON_EXE) + "\" --rep tcp://127.0.0.1:0 --data-dir \"" +
                      data_dir.string() + "\" --ready-file \"" + ready_file.string() + "\" --stop-file \"" + stop_file.string() + "\" --max-runtime-ms 25000";
    STARTUPINFOA si{}; si.cb = sizeof(si); PROCESS_INFORMATION pi{};
    ASSERT_TRUE(CreateProcessA(nullptr, cmd.data(), nullptr, nullptr, FALSE, CREATE_NO_WINDOW, nullptr, nullptr, &si, &pi));
    struct ProcGuard {
        PROCESS_INFORMATION p; std::filesystem::path sf;
        ~ProcGuard() {
            { std::ofstream f(sf, std::ios::binary | std::ios::trunc); f << "1"; }
            if (WaitForSingleObject(p.hProcess, 4000) != WAIT_OBJECT_0) TerminateProcess(p.hProcess, 9);
            CloseHandle(p.hThread); CloseHandle(p.hProcess);
        }
    } pguard{pi, stop_file};
#else
    const pid_t cpid = fork(); ASSERT_GE(cpid, 0);
    if (cpid == 0) {
        execl(ROBOTPERCEPTION_DAEMON_EXE, ROBOTPERCEPTION_DAEMON_EXE, "--rep", "tcp://127.0.0.1:0",
              "--data-dir", data_dir.c_str(), "--ready-file", ready_file.c_str(), "--stop-file", stop_file.c_str(),
              "--max-runtime-ms", "25000", nullptr);
        _exit(127);
    }
    struct PosixProcGuard {
        pid_t pid; std::filesystem::path sf; bool waited = false;
        ~PosixProcGuard() {
            if (!waited) {
                { std::ofstream f(sf, std::ios::binary | std::ios::trunc); f << "1"; }
                int st = 0; (void)waitpid(pid, &st, 0);
            }
        }
    } pguard{cpid, stop_file, false};
#endif
    std::string rep_ep;
    for (int i = 0; i < 120 && rep_ep.empty(); ++i) {
        if (std::filesystem::exists(ready_file, ec)) {
            std::ifstream rf(ready_file, std::ios::binary);
            const auto rj = nlohmann::json::parse(rf, nullptr, false);
            if (rj.is_object() && rj.contains("rep_endpoint")) rep_ep = rj["rep_endpoint"].get<std::string>();
        }
        if (rep_ep.empty()) std::this_thread::sleep_for(std::chrono::milliseconds(25));
    }
    ASSERT_FALSE(rep_ep.empty());

    zmq::context_t zctx(1); zmq::socket_t req(zctx, zmq::socket_type::req);
    req.set(zmq::sockopt::linger, 0); req.set(zmq::sockopt::rcvtimeo, 3000); req.set(zmq::sockopt::sndtimeo, 3000);
    req.connect(rep_ep);

    const auto ack = SendPerc(req, "SET_WORLD_SNAPSHOT", "oop-sync", {
        {"world_id", kVerifiedB22WorldId}, {"calibration_revision", kVerifiedB22CalRev},
        {"freeze_timestamp", true}, {"world_snapshot", MakeVerifiedB22Snapshot()}});
    ASSERT_EQ(ack.value("type", ""), "WORLD_SNAPSHOT_ACK") << ack.dump();
    EXPECT_EQ(ack["payload"].value("world_id", ""), kVerifiedB22WorldId);
    EXPECT_EQ(ack["payload"].value("scene_revision", 0ULL), kVerifiedB22Rev);
    EXPECT_EQ(ack["payload"].value("snapshot_sha256", ""), kVerifiedB22SnapSha256);
    EXPECT_EQ(ack["payload"].value("calibration_revision", 0ULL), kVerifiedB22CalRev);

    const auto loc = SendPerc(req, "LOCATE_WORKPIECE_6D", "oop-loc",
                              {{"workpiece_frame_id", "wp_b22"}, {"preserve_world_ts", true}});
    ASSERT_EQ(loc.value("type", ""), "WORKPIECE_POSE_PROPOSAL") << loc.dump();
    EXPECT_EQ(loc["payload"]["world_snapshot"].value("ts_ns", 0ULL), kVerifiedB22TsNs);
    EXPECT_EQ(loc["payload"]["world_snapshot"].value("scene_revision", 0ULL), kVerifiedB22Rev);

    const auto bead = SendPerc(req, "INSPECT_WELD_BEAD", "oop-qa",
                               {{"workpiece_frame_id", "wp_b22"}, {"seam_id", "S1"}, {"bead_preset", "iso5817_pass"}});
    ASSERT_EQ(bead.value("type", ""), "WELD_BEAD_INSPECTION") << bead.dump();
    EXPECT_EQ(bead["payload"]["world_snapshot"].value("ts_ns", 0ULL), kVerifiedB22TsNs);

    { std::ofstream f(stop_file, std::ios::binary | std::ios::trunc); f << "stop\n"; }
#ifdef _WIN32
    ASSERT_EQ(WaitForSingleObject(pi.hProcess, 5000), WAIT_OBJECT_0);
    DWORD code = 99; ASSERT_TRUE(GetExitCodeProcess(pi.hProcess, &code)); EXPECT_EQ(code, 0u);
#else
    int wst = 0; ASSERT_EQ(waitpid(cpid, &wst, 0), cpid); pguard.waited = true; EXPECT_TRUE(WIFEXITED(wst) && WEXITSTATUS(wst) == 0);
#endif
}

// ============================================================================
// GROUP 2: PROPERTY TEST (EXHAUSTIVE MATRIX VS INDEPENDENT ORACLE)
// ============================================================================

TEST(TeachingWorldAckR3, PropertyExhaustiveMatrixMatchesIndependentOracle) {
    InprocDaemonRig teach_rig("sh06c_prop_teach");
    InprocDaemonRig belief_rig("sh06c_prop_belief");

    // Lock operational Belief World on belief_rig.
    auto ws_bel = MakeVerifiedB22Snapshot(77ULL, 777000000ULL);
    ws_bel["producer"] = "perception_scan";
    ASSERT_EQ(SendPerc(belief_rig.req, "SET_WORLD_SNAPSHOT", "lock-bel",
                       {{"world_kind", "belief"}, {"freeze_timestamp", true}, {"world_snapshot", ws_bel}}).value("type", ""),
              "WORLD_SNAPSHOT_ACK");

    const auto ws_valid = MakeVerifiedB22Snapshot();
    auto ws_empty = ws_valid;
    ws_empty["obstacles"] = nlohmann::json::array();

    std::size_t pass_cnt = 0u, fail_cnt = 0u;
    for (unsigned mask = 0u; mask < 128u; ++mask) {
        const bool wid_ok = (mask & 1u) != 0u;
        const bool cal_ok = (mask & 2u) != 0u;
        const bool frz_ok = (mask & 4u) != 0u;
        const bool obs_ok = (mask & 8u) != 0u;
        const bool sha_ok = (mask & 16u) != 0u;
        const bool rev_ok = (mask & 32u) != 0u;
        const bool belief_kind = (mask & 64u) != 0u;

        nlohmann::json pl = {
            {"world_id", wid_ok ? nlohmann::json(kVerifiedB22WorldId) : nlohmann::json("CON")},
            {"calibration_revision", cal_ok ? nlohmann::json(kVerifiedB22CalRev) : nlohmann::json(0ULL)},
            {"freeze_timestamp", frz_ok},
            {"world_snapshot", obs_ok ? ws_valid : ws_empty},
            {"expected_snapshot_sha256", sha_ok ? kVerifiedB22SnapSha256 : std::string(64u, 'f')},
            {"expected_scene_revision", rev_ok ? kVerifiedB22Rev : 999ULL},
            {"world_kind", belief_kind ? "belief" : "sim"}};

        const bool expect_ok = OracleTeachingSyncShouldPass(wid_ok, cal_ok, frz_ok, obs_ok, sha_ok, rev_ok, belief_kind, false);
        const auto rep = SendPerc(teach_rig.req, "SET_WORLD_SNAPSHOT", "prop-" + std::to_string(mask), pl);
        const bool got_ok = (rep.value("type", "") == "WORLD_SNAPSHOT_ACK") && rep["payload"].value("ok", false);
        EXPECT_EQ(got_ok, expect_ok) << "mask=" << mask << " resp=" << rep.dump();
        if (expect_ok) {
            ++pass_cnt;
            EXPECT_EQ(rep["payload"].value("world_id", ""), kVerifiedB22WorldId);
            EXPECT_EQ(rep["payload"].value("scene_revision", 0ULL), kVerifiedB22Rev);
            EXPECT_EQ(rep["payload"].value("snapshot_sha256", ""), kVerifiedB22SnapSha256);
            EXPECT_EQ(rep["payload"].value("calibration_revision", 0ULL), kVerifiedB22CalRev);
        } else {
            ++fail_cnt;
            EXPECT_EQ(rep.value("type", ""), "ERROR") << "mask=" << mask;
        }
    }
    EXPECT_EQ(pass_cnt, 1u);
    EXPECT_EQ(fail_cnt, 127u);

    // Every teaching-aware combination on belief_rig MUST fail with BELIEF_WORLD_WRITE_FORBIDDEN!
    for (unsigned m = 0u; m < 16u; ++m) {
        nlohmann::json pl = {
            {"world_id", (m & 1u) ? kVerifiedB22WorldId : "cell_alt"},
            {"calibration_revision", (m & 2u) ? 7ULL : 12ULL},
            {"freeze_timestamp", (m & 4u) != 0u},
            {"world_kind", (m & 8u) ? "belief" : "sim"},
            {"world_snapshot", ws_valid}};
        const auto rep = SendPerc(belief_rig.req, "SET_WORLD_SNAPSHOT", "bprop-" + std::to_string(m), std::move(pl));
        EXPECT_EQ(rep.value("type", ""), "ERROR") << "m=" << m;
        EXPECT_EQ(rep["payload"].value("error_code", ""), "BELIEF_WORLD_WRITE_FORBIDDEN") << "m=" << m;
    }
    const auto gws_bel = SendPerc(belief_rig.req, "GET_WORLD_SNAPSHOT", "bprop-check");
    EXPECT_EQ(gws_bel["payload"]["world_snapshot"].value("scene_revision", 0ULL), 77ULL);
}

// ============================================================================
// GROUP 3: FUZZ TEST (>= 10,000 DETERMINISTIC ITERATIONS, 0 CRASH, 0 BYPASS)
// ============================================================================

TEST(TeachingWorldAckR3, FuzzTenThousandDeterministicMutationsZeroCrashZeroBypass) {
    InprocDaemonRig rig("sh06c_fuzz");
    InprocDaemonRig belief_rig("sh06c_fuzz_bel");

    const auto ws_valid = MakeVerifiedB22Snapshot();
    const std::string ws_valid_str = ws_valid.dump();
    ASSERT_EQ(SendPerc(rig.req, "SET_WORLD_SNAPSHOT", "seed-ok", {
        {"world_id", kVerifiedB22WorldId}, {"calibration_revision", kVerifiedB22CalRev},
        {"freeze_timestamp", true}, {"world_snapshot", ws_valid}}).value("type", ""), "WORLD_SNAPSHOT_ACK");

    auto ws_bel = MakeVerifiedB22Snapshot(66ULL, 666000000ULL);
    ws_bel["producer"] = "perception_scan";
    ASSERT_EQ(SendPerc(belief_rig.req, "SET_WORLD_SNAPSHOT", "seed-bel", {
        {"world_kind", "belief"}, {"freeze_timestamp", true}, {"world_snapshot", ws_bel}}).value("type", ""), "WORLD_SNAPSHOT_ACK");

    auto ws_empty = ws_valid; ws_empty["obstacles"] = nlohmann::json::array();
    auto ws_extra = ws_valid; ws_extra["rogue"] = true;
    auto ws_bad_obb = ws_valid; ws_bad_obb["obstacles"][0]["half_extents_mm"][0] = -1.0;

    constexpr std::size_t kIterations = 10000u;
    std::array<std::size_t, 16> mode_hits{};
    uint64_t rng = 0x5EED06C0A17EAC4ULL;

    for (std::size_t i = 0u; i < kIterations; ++i) {
        const std::size_t mode = static_cast<std::size_t>(NextRng(rng) % 16u);
        ++mode_hits[mode];
        const uint64_t r = NextRng(rng);
        nlohmann::json rep{};

        switch (mode) {
            case 0:  // Bad / missing world_id
                rep = SendPerc(rig.req, "SET_WORLD_SNAPSHOT", "f0", {
                    {"world_id", (r & 1u) ? nlohmann::json("") : nlohmann::json("LPT1")},
                    {"calibration_revision", 7ULL}, {"world_snapshot", ws_valid}});
                break;
            case 1:  // Bad calibration_revision types / bounds
                rep = SendPerc(rig.req, "SET_WORLD_SNAPSHOT", "f1", {
                    {"world_id", kVerifiedB22WorldId},
                    {"calibration_revision", (r % 3u == 0u) ? nlohmann::json(0ULL) : ((r % 3u == 1u) ? nlohmann::json(true) : nlohmann::json(7.0))},
                    {"world_snapshot", ws_valid}});
                break;
            case 2:  // freeze_timestamp == false or non-bool
                rep = SendPerc(rig.req, "SET_WORLD_SNAPSHOT", "f2", {
                    {"world_id", kVerifiedB22WorldId}, {"calibration_revision", 7ULL},
                    {"freeze_timestamp", (r & 1u) ? nlohmann::json(false) : nlohmann::json("true")},
                    {"world_snapshot", ws_valid}});
                break;
            case 3:  // Empty obstacles array
                rep = SendPerc(rig.req, "SET_WORLD_SNAPSHOT", "f3", {
                    {"world_id", kVerifiedB22WorldId}, {"calibration_revision", 7ULL}, {"world_snapshot", ws_empty}});
                break;
            case 4:  // Duplicate JSON key in raw envelope/payload
            {
                const std::string raw = std::string("{\"schema_version\":\"perception-ipc/0.1\",\"type\":\"SET_WORLD_SNAPSHOT\",\"correlation_id\":\"f4\",\"ts_ms\":1,\"payload\":{") +
                    "\"world_id\":\"w1\",\"world_id\":\"w2\",\"calibration_revision\":7,\"world_snapshot\":" + ws_valid_str + "}}";
                rep = SendRaw(rig.req, raw);
                break;
            }
            case 5:  // UTF-8 BOM or decoded \u0000 in world_snapshot_json
                rep = SendPerc(rig.req, "SET_WORLD_SNAPSHOT", "f5", {
                    {"world_id", kVerifiedB22WorldId}, {"calibration_revision", 7ULL},
                    {"world_snapshot_json", (r & 1u) ? (std::string("\xEF\xBB\xBF") + ws_valid_str) : std::string("{\"a\\u0000\":1}")}});
                break;
            case 6:  // Dual world_snapshot + world_snapshot_json or neither
                if (r & 1u) {
                    rep = SendPerc(rig.req, "SET_WORLD_SNAPSHOT", "f6a", {
                        {"world_id", kVerifiedB22WorldId}, {"calibration_revision", 7ULL},
                        {"world_snapshot", ws_valid}, {"world_snapshot_json", ws_valid_str}});
                } else {
                    rep = SendPerc(rig.req, "SET_WORLD_SNAPSHOT", "f6b", {
                        {"world_id", kVerifiedB22WorldId}, {"calibration_revision", 7ULL}});
                }
                break;
            case 7:  // Extra closed-object key inside world_snapshot
                rep = SendPerc(rig.req, "SET_WORLD_SNAPSHOT", "f7", {
                    {"world_id", kVerifiedB22WorldId}, {"calibration_revision", 7ULL}, {"world_snapshot", ws_extra}});
                break;
            case 8:  // Hash expectation mismatch or uppercase hex
            {
                std::string bad_sha = kVerifiedB22SnapSha256;
                if (r & 1u) bad_sha[r % 64u] = (bad_sha[r % 64u] == 'a') ? 'b' : 'a';
                else bad_sha[0] = 'E';
                rep = SendPerc(rig.req, "SET_WORLD_SNAPSHOT", "f8", {
                    {"world_id", kVerifiedB22WorldId}, {"calibration_revision", 7ULL},
                    {"expected_snapshot_sha256", bad_sha}, {"world_snapshot", ws_valid}});
                break;
            }
            case 9:  // Expected scene_revision mismatch
                rep = SendPerc(rig.req, "SET_WORLD_SNAPSHOT", "f9", {
                    {"world_id", kVerifiedB22WorldId}, {"calibration_revision", 7ULL},
                    {"expected_scene_revision", 43ULL + (r % 500ULL)}, {"world_snapshot", ws_valid}});
                break;
            case 10:  // Expected calibration_revision mismatch
                rep = SendPerc(rig.req, "SET_WORLD_SNAPSHOT", "f10", {
                    {"world_id", kVerifiedB22WorldId}, {"calibration_revision", 7ULL},
                    {"expected_calibration_revision", 8ULL + (r % 500ULL)}, {"world_snapshot", ws_valid}});
                break;
            case 11:  // Teaching sync attempting world_kind="belief"
                rep = SendPerc(rig.req, "SET_WORLD_SNAPSHOT", "f11", {
                    {"world_id", kVerifiedB22WorldId}, {"calibration_revision", 7ULL},
                    {"world_kind", "belief"}, {"world_snapshot", ws_valid}});
                break;
            case 12:  // Invalid clock_domain or teaching_sync flag
                rep = SendPerc(rig.req, "SET_WORLD_SNAPSHOT", "f12", {
                    {"world_id", kVerifiedB22WorldId}, {"calibration_revision", 7ULL},
                    {"clock_domain", (r & 1u) ? "UTC" : "SIMULATION"},
                    {"teaching_sync", (r & 1u) ? nlohmann::json(true) : nlohmann::json(false)},
                    {"world_snapshot", ws_valid}});
                break;
            case 13:  // Invalid OBB geometry inside world_snapshot
                rep = SendPerc(rig.req, "SET_WORLD_SNAPSHOT", "f13", {
                    {"world_id", kVerifiedB22WorldId}, {"calibration_revision", 7ULL}, {"world_snapshot", ws_bad_obb}});
                break;
            case 14:  // Invalid world_kind non-string or unknown
                rep = SendPerc(rig.req, "SET_WORLD_SNAPSHOT", "f14", {
                    {"world_id", kVerifiedB22WorldId}, {"calibration_revision", 7ULL},
                    {"world_kind", (r & 1u) ? nlohmann::json(42) : nlohmann::json("real_hw")},
                    {"world_snapshot", ws_valid}});
                break;
            default:  // Mode 15: Overwrite attempt against operational Belief World daemon (teaching OR untagged legacy!)
                if ((r & 1u) != 0u) {
                    rep = SendPerc(belief_rig.req, "SET_WORLD_SNAPSHOT", "f15t", {
                        {"world_id", "cell_b22_sim"}, {"calibration_revision", 1ULL + (r % 100ULL)},
                        {"freeze_timestamp", true}, {"world_snapshot", ws_valid}});
                } else {
                    rep = SendPerc(belief_rig.req, "SET_WORLD_SNAPSHOT", "f15u", {{"world_snapshot", ws_valid}});
                }
                break;
        }
        ASSERT_EQ(rep.value("type", ""), "ERROR") << "iter=" << i << " mode=" << mode << " resp=" << rep.dump();
        ASSERT_FALSE(rep["payload"].value("ok", true)) << "iter=" << i << " mode=" << mode;
    }

    for (std::size_t m = 0u; m < mode_hits.size(); ++m) {
        EXPECT_GT(mode_hits[m], 450u) << "dead/under-covered fuzz mode " << m;
    }
    const auto gws = SendPerc(rig.req, "GET_WORLD_SNAPSHOT", "fuzz-post-check");
    ASSERT_EQ(gws.value("type", ""), "WORLD_SNAPSHOT");
    EXPECT_EQ(gws["payload"].value("world_id", ""), kVerifiedB22WorldId);
    EXPECT_EQ(gws["payload"].value("snapshot_sha256", ""), kVerifiedB22SnapSha256);
    EXPECT_EQ(gws["payload"]["world_snapshot"].value("scene_revision", 0ULL), kVerifiedB22Rev);

    const auto gws_b = SendPerc(belief_rig.req, "GET_WORLD_SNAPSHOT", "fuzz-bel-check");
    EXPECT_EQ(gws_b["payload"]["world_snapshot"].value("scene_revision", 0ULL), 66ULL);
}

// ============================================================================
// GROUP 4: TIMING TEST (FAST-REJECT BOUNDED LATENCY OVER LIVE ZMQ LOOPBACK)
// ============================================================================

TEST(TeachingWorldAckR3, TimingFastRejectUnderBoundedLoopbackLatency) {
    InprocDaemonRig rig("sh06c_timing");
    InprocDaemonRig belief_rig("sh06c_timing_bel");
    const auto ws_valid = MakeVerifiedB22Snapshot();
    auto ws_empty = ws_valid; ws_empty["obstacles"] = nlohmann::json::array();
    auto ws_bel = MakeVerifiedB22Snapshot(55ULL, 555000000ULL); ws_bel["producer"] = "perception_scan";
    ASSERT_EQ(SendPerc(belief_rig.req, "SET_WORLD_SNAPSHOT", "t-lock", {
        {"world_kind", "belief"}, {"freeze_timestamp", true}, {"world_snapshot", ws_bel}}).value("type", ""), "WORLD_SNAPSHOT_ACK");

    constexpr std::size_t kWarmup = 100u;
    constexpr std::size_t kSamples = 1000u;

    auto bench = [&](const char* label, zmq::socket_t& sock, const nlohmann::json& pl, const char* exp_err) {
        const std::string raw = nlohmann::json{
            {"schema_version", "perception-ipc/0.1"}, {"type", "SET_WORLD_SNAPSHOT"},
            {"correlation_id", label}, {"ts_ms", 1}, {"payload", pl}}.dump();
        std::vector<double> us;
        us.reserve(kSamples);
        for (std::size_t i = 0u; i < kWarmup + kSamples; ++i) {
            const auto t0 = std::chrono::steady_clock::now();
            const auto rep = SendRaw(sock, raw);
            const double dt = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();
            ASSERT_EQ(rep.value("type", ""), "ERROR") << label;
            ASSERT_EQ(rep["payload"].value("error_code", ""), exp_err) << label;
            if (i >= kWarmup) us.push_back(dt);
        }
        const double p50 = Percentile(us, 0.50);
        const double p99 = Percentile(us, 0.99);
        std::printf("[SH06C_TIMING] %-28s p50=%.2f us  p99=%.2f us  (n=%zu)\n", label, p50, p99, us.size());
        EXPECT_LT(p50, 500.0) << label;
        EXPECT_LT(p99, 2500.0) << label;
    };

    bench("reject_belief_world_locked", belief_rig.req, {
        {"world_id", kVerifiedB22WorldId}, {"calibration_revision", 7ULL}, {"world_snapshot", ws_valid}}, "BELIEF_WORLD_WRITE_FORBIDDEN");
    bench("reject_invalid_world_id", rig.req, {
        {"world_id", "CON"}, {"calibration_revision", 7ULL}, {"world_snapshot", ws_valid}}, "INVALID_PAYLOAD");
    bench("reject_empty_obstacles", rig.req, {
        {"world_id", kVerifiedB22WorldId}, {"calibration_revision", 7ULL}, {"world_snapshot", ws_empty}}, "EMPTY_WORLD_OBSTACLES");
    bench("reject_hash_mismatch", rig.req, {
        {"world_id", kVerifiedB22WorldId}, {"calibration_revision", 7ULL},
        {"expected_snapshot_sha256", std::string(64u, '0')}, {"world_snapshot", ws_valid}}, "SNAPSHOT_HASH_MISMATCH");
}

}  // namespace robotperception::policy

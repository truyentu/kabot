#include "robotperception/policy/PerceptionDaemonHost.hpp"
#include <gtest/gtest.h>
#include <nlohmann/json.hpp>
#include <zmq.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <random>
#include <thread>
#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#else
#include <sys/wait.h>
#include <unistd.h>
#endif

namespace {
using namespace robotperception::contracts;
using namespace robotperception::policy;
using namespace robotperception::pose_est;
constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;

nlohmann::json SendPercReq(zmq::socket_t& sock, const std::string& type, const std::string& cid,
                           nlohmann::json payload = nlohmann::json::object()) {
    if (payload.is_null()) payload = nlohmann::json::object();
    const std::string raw = nlohmann::json{{"schema_version", "perception-ipc/0.1"}, {"type", type},
                                           {"correlation_id", cid}, {"ts_ms", 100}, {"payload", std::move(payload)}}.dump();
    sock.send(zmq::buffer(raw), zmq::send_flags::none);
    zmq::message_t rep;
    if (!sock.recv(rep, zmq::recv_flags::none)) return nlohmann::json::object();
    return nlohmann::json::parse(std::string(static_cast<const char*>(rep.data()), rep.size()), nullptr, false);
}
}  // namespace

TEST(PerceptionDaemonTest, PlanarFilletExtractorRecovers3DSeamUnder20PctSpecularityAndRejectsDegenerate) {
    const auto cloud = GenerateSyntheticFilletScan(40.0, 0.15, 56, 28, 0xE50201ULL);  // 28 / 140 = 20.0% outliers
    ASSERT_EQ(cloud.size(), 140u);
    PlanarFilletExtractorConfig cfg{};
    SeamProposal prop{}; prop.proposal_id = "prop_t1"; prop.ts_ns = 1000000ULL; prop.scene_revision = 2ULL;
    ASSERT_EQ(ExtractPlanarFilletSeam(cloud, cfg, prop), PerceptionStatus::OK);
    EXPECT_EQ(prop.review_status, "proposal");
    EXPECT_GE(prop.confidence, 0.70);
    EXPECT_LE(prop.rms_residual_mm, 0.50);
    ASSERT_EQ(prop.seam_points_wp_mm.size(), 2u);
    EXPECT_NEAR(prop.seam_points_wp_mm[0][0], 0.0, 0.50);
    EXPECT_NEAR(prop.seam_points_wp_mm[1][0], 40.0, 0.50);
    EXPECT_LT(std::hypot(prop.seam_points_wp_mm[0][1], prop.seam_points_wp_mm[0][2]), 0.50);
    EXPECT_LT(std::hypot(prop.seam_points_wp_mm[1][1], prop.seam_points_wp_mm[1][2]), 0.50);
    const double inv_s2 = 1.0 / std::sqrt(2.0);
    EXPECT_LT(std::acos(std::clamp(prop.seam_tangent_wp[0], -1.0, 1.0)) * kRadToDeg, 1.0);
    EXPECT_LT(std::acos(std::clamp(prop.surface_normal_wp[1] * inv_s2 + prop.surface_normal_wp[2] * inv_s2, -1.0, 1.0)) * kRadToDeg, 1.0);

    const std::string js = SerializeSeamProposalJson(prop);
    SeamProposal parsed{};
    ASSERT_EQ(ParseSeamProposalJson(js, parsed), PerceptionStatus::OK);
    for (const auto& mut : std::vector<std::pair<const char*, nlohmann::json>>{
             {"review_status", "accepted"}, {"inference_ms", -1.0}, {"ts_ns", 0}, {"seam_tangent_wp", prop.surface_normal_wp}}) {
        auto j = nlohmann::json::parse(js); j[mut.first] = mut.second;
        EXPECT_EQ(ParseSeamProposalJson(j.dump(), parsed), PerceptionStatus::INVALID_ARGUMENT);
    }
    SeamProposal bad_frame = prop; bad_frame.workpiece_frame_id = "base";
    EXPECT_EQ(ExtractPlanarFilletSeam(cloud, cfg, bad_frame), PerceptionStatus::INVALID_ARGUMENT);

    std::vector<std::array<double, 3>> sparse(20, {1.0, 2.0, 0.0}), flat, skew_lines;
    for (int i = 0; i < 60; ++i) flat.push_back({static_cast<double>(i), static_cast<double>(i % 7) * 3.0, 0.0});
    for (int i = 0; i < 40; ++i) {
        const double j1 = (i % 3 == 0) ? 0.12 : -0.09, j2 = (i % 2 == 0) ? 0.11 : -0.11;
        skew_lines.push_back({static_cast<double>(i), 10.0 + j1, j2});
        skew_lines.push_back({15.0 + j2, static_cast<double>(i), 20.0 + j1});
    }
    SeamProposal bad_prop{};
    EXPECT_EQ(ExtractPlanarFilletSeam(sparse, cfg, bad_prop), PerceptionStatus::INSUFFICIENT_INLIERS);
    EXPECT_EQ(ExtractPlanarFilletSeam(flat, cfg, bad_prop), PerceptionStatus::INSUFFICIENT_INLIERS);
    EXPECT_EQ(ExtractPlanarFilletSeam(skew_lines, cfg, bad_prop), PerceptionStatus::INSUFFICIENT_INLIERS);
    EXPECT_EQ(ExtractPlanarFilletSeam(GenerateSyntheticFilletScan(30.0, 0.1, 20, 60, 0xE50202ULL), cfg, bad_prop), PerceptionStatus::OUTLIER_DOMINATED);
    auto nan_cloud = cloud; nan_cloud[5][2] = std::numeric_limits<double>::quiet_NaN();
    EXPECT_EQ(ExtractPlanarFilletSeam(nan_cloud, cfg, bad_prop), PerceptionStatus::INVALID_ARGUMENT);
}

TEST(PerceptionDaemonTest, OutOfProcessPerceptionDaemonWorldSeamMultipartD9LogAndFuzz) {
    std::error_code ec;
    const auto run_dir = std::filesystem::path(ROBOTPERCEPTION_TEST_SCRATCH_DIR) /
                         ("u2_run_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    const auto data_dir = run_dir / "d9_logs", ready_file = run_dir / "perc_ready.json", stop_file = run_dir / "perc.stop";
    std::filesystem::create_directories(data_dir, ec);
#ifdef _WIN32
    std::string cmd = "\"" + std::string(ROBOTPERCEPTION_DAEMON_EXE) + "\" --rep tcp://127.0.0.1:0 --data-dir \"" +
                      data_dir.string() + "\" --ready-file \"" + ready_file.string() + "\" --stop-file \"" + stop_file.string() + "\" --max-runtime-ms 25000";
    STARTUPINFOA si{}; si.cb = sizeof(si); PROCESS_INFORMATION pi{};
    ASSERT_TRUE(CreateProcessA(nullptr, cmd.data(), nullptr, nullptr, FALSE, CREATE_NO_WINDOW, nullptr, nullptr, &si, &pi));
    struct PGuard {
        PROCESS_INFORMATION p; std::filesystem::path sf;
        ~PGuard() { { std::ofstream f(sf, std::ios::binary | std::ios::trunc); f << "1"; } if (WaitForSingleObject(p.hProcess, 4000) != WAIT_OBJECT_0) TerminateProcess(p.hProcess, 9); CloseHandle(p.hThread); CloseHandle(p.hProcess); }
    } guard{pi, stop_file};
#else
    const pid_t cpid = fork(); ASSERT_GE(cpid, 0);
    if (cpid == 0) { execl(ROBOTPERCEPTION_DAEMON_EXE, ROBOTPERCEPTION_DAEMON_EXE, "--rep", "tcp://127.0.0.1:0", "--data-dir", data_dir.c_str(), "--ready-file", ready_file.c_str(), "--stop-file", stop_file.c_str(), "--max-runtime-ms", "25000", nullptr); _exit(127); }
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
    zmq::context_t ctx(1); zmq::socket_t req(ctx, zmq::socket_type::req);
    req.set(zmq::sockopt::rcvtimeo, 2000); req.set(zmq::sockopt::sndtimeo, 2000); req.connect(rep_ep);

    ASSERT_EQ(SendPercReq(req, "PING", "c-ping").value("type", ""), "PONG");
    auto ws_mod = SendPercReq(req, "GET_WORLD_SNAPSHOT", "c-ws")["payload"]["world_snapshot"];
    ws_mod["scene_revision"] = 9; ws_mod["ts_ns"] = 777000ULL;
    ASSERT_EQ(SendPercReq(req, "SET_WORLD_SNAPSHOT", "c-frz", {{"world_snapshot", ws_mod}, {"freeze_timestamp", true}}).value("type", ""), "WORLD_SNAPSHOT_ACK");
    EXPECT_EQ(SendPercReq(req, "GET_WORLD_SNAPSHOT", "c-ws-frz")["payload"]["world_snapshot"].value("ts_ns", 0ULL), 777000ULL);
    ASSERT_EQ(SendPercReq(req, "SET_WORLD_SNAPSHOT", "c-set", {{"world_snapshot", ws_mod}}).value("type", ""), "WORLD_SNAPSHOT_ACK");

    const auto s1 = SendPercReq(req, "SCAN_EXTRACT_SEAM", "c-s1", {{"fixture_preset", "fillet_clean"}, {"seam_length_mm", 25.0}});
    const auto s2 = SendPercReq(req, "SCAN_EXTRACT_SEAM", "c-s2", {{"fixture_preset", "fillet_clean"}, {"seam_length_mm", 30.0}});
    ASSERT_EQ(s1.value("type", ""), "SEAM_PROPOSAL"); ASSERT_EQ(s2.value("type", ""), "SEAM_PROPOSAL");
    EXPECT_EQ(s1["payload"]["seam_proposal"].value("review_status", ""), "proposal");
    EXPECT_EQ(s2["payload"]["seam_proposal"].value("scene_revision", 0ULL), 9ULL);

    req.send(zmq::str_buffer("f0"), zmq::send_flags::sndmore); req.send(zmq::str_buffer("f1"), zmq::send_flags::none);
    zmq::message_t mp; ASSERT_TRUE(static_cast<bool>(req.recv(mp, zmq::recv_flags::none)));
    EXPECT_EQ(nlohmann::json::parse(std::string(static_cast<const char*>(mp.data()), mp.size()), nullptr, false)["payload"].value("error_code", ""), "INVALID_ENVELOPE");
    for (const auto& bad : std::vector<nlohmann::json>{{{"fixture_preset", 123}}, {{"workpiece_frame_id", 123}}, {{"workpiece_frame_id", "base"}}, {{"points_wp_mm", "bad"}}, {{"fixture_preset", "degenerate_flat"}}}) {
        EXPECT_EQ(SendPercReq(req, "SCAN_EXTRACT_SEAM", "c-bad", bad).value("type", ""), "ERROR");
    }
    std::mt19937_64 rng(0xE502F9ULL);
    for (int i = 0; i < 300; ++i) {
        std::string g((rng() % 96u) + 1u, '\0'); for (char& ch : g) ch = static_cast<char>((rng() % 94u) + 32u);
        req.send(zmq::buffer(g), zmq::send_flags::none); zmq::message_t r; ASSERT_TRUE(static_cast<bool>(req.recv(r, zmq::recv_flags::none)));
    }
    ASSERT_EQ(SendPercReq(req, "PING", "c-post").value("type", ""), "PONG");
    { std::ofstream f(stop_file, std::ios::binary | std::ios::trunc); f << "stop\n"; }
#ifdef _WIN32
    ASSERT_EQ(WaitForSingleObject(pi.hProcess, 5000), WAIT_OBJECT_0);
    DWORD exit_code = 99; ASSERT_TRUE(GetExitCodeProcess(pi.hProcess, &exit_code)); EXPECT_EQ(exit_code, 0u);
#else
    int ws = 0; ASSERT_EQ(waitpid(cpid, &ws, 0), cpid); EXPECT_TRUE(WIFEXITED(ws) && WEXITSTATUS(ws) == 0);
#endif
    std::ifstream d9_in(data_dir / "ai_predictions.jsonl", std::ios::binary);
    std::string l1, l2; ASSERT_TRUE(static_cast<bool>(std::getline(d9_in, l1))); ASSERT_TRUE(static_cast<bool>(std::getline(d9_in, l2)));
    const auto d9_1 = nlohmann::json::parse(l1, nullptr, false), d9_2 = nlohmann::json::parse(l2, nullptr, false);
    ASSERT_TRUE(d9_1.is_object() && d9_2.is_object());
    EXPECT_EQ(d9_1.value("schema_version", ""), "ai-d9/0.1");
    EXPECT_LT(d9_1.value("ts_ns", 0ULL), d9_2.value("ts_ns", 0ULL));

    const auto blocked_dir = run_dir / "not_a_dir.txt";
    { std::ofstream f(blocked_dir, std::ios::binary | std::ios::trunc); f << "file"; }
    PerceptionDaemonHost inproc({{"tcp://127.0.0.1:0"}, blocked_dir, {}, {}, 5000ULL, 0u});
    ASSERT_EQ(inproc.StartAsync(), PerceptionDaemonStatus::OK);
    zmq::socket_t req2(ctx, zmq::socket_type::req); req2.set(zmq::sockopt::rcvtimeo, 2000); req2.connect(inproc.BoundRepEndpoint());
    EXPECT_EQ(SendPercReq(req2, "SCAN_EXTRACT_SEAM", "c-log-err", {{"fixture_preset", "fillet_clean"}})["payload"].value("error_code", ""), "LOG_ERROR");
    EXPECT_EQ(inproc.Stop(), PerceptionDaemonStatus::LOG_ERROR);
}

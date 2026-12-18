#include <gtest/gtest.h>
#include "robotperception/laser/LaserSeamTracker.hpp"
#include "robotperception/policy/PerceptionDaemonHost.hpp"
#include "robotperception/pose_est/PlanarFilletSeamExtractor.hpp"
#include <nlohmann/json.hpp>
#include <zmq.hpp>
#include <array>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <sstream>
#include <string>
#include <thread>
#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif
namespace {
using namespace robotperception;
using namespace robotperception::laser;
std::string SlurpBinary(const std::filesystem::path& p) {
    std::ifstream in(p, std::ios::binary); std::ostringstream ss; ss << in.rdbuf(); return ss.str();
}
TEST(LaserSeamTrackerTest, LegacyVisionReadOnlySha256LockAndDeterministicAutoJointDetection) {
    const std::filesystem::path leg_root = "E:/DEV_CONTEXT_PROJECTs/Robot_controller/src/core/src/vision";
    if (std::filesystem::exists(leg_root)) {
        const std::pair<const char*, const char*> kLocked[8] = {
            {"VisionTypes.hpp", "6c1fd3d1752e597dc1438f5ad1094967f4915391c2cdd391ba10a533641f87b7"},
            {"SeamTypes.hpp", "cbe263d2c1622c33f414e554b05e55a98782681d397a85668a11dc88ecffff22"},
            {"ProfileProcessor.hpp", "f5b2509990bdc44f7f96c0fe5a505afddffc9e819c1ad8e63a2031247e3e5860"},
            {"ProfileProcessor.cpp", "649a862b875c589b19e562a7420a54c8b97de5daab467c3ca7fc233caedd22f4"},
            {"JointDetector.hpp", "39eecd4652142589a3ca453b67ac1ba8284691166238e580e02218d330c91a63"},
            {"JointDetector.cpp", "399b6c48023e1cbb52f80e61606a7220da45dabced05fc94306a276f5b8147f8"},
            {"SeamTracker.hpp", "cf10d3c5a627df7f7a1275fab553e916c5bc3ca28aefeeb563a0748333230d93"},
            {"SeamTracker.cpp", "792ccf667735ee5f59bc6fcf9ad3b0be674319362e2b814f44507ee33d7c802c"},
        };
        for (const auto& kv : kLocked) EXPECT_EQ(policy::ComputeSha256Hex(SlurpBinary(leg_root / kv.first)), kv.second);
    }

    LaserTrackerConfig cfg{};  // expected_joint == AUTO
    ASSERT_TRUE(ValidateLaserTrackerConfig(cfg));
    const auto prof_v = GenerateSyntheticLaserProfile(LaserJointType::V_GROOVE, 1000000ULL, 2.5, -4.0, 0.15, 0x1234ULL);
    LaserJointFeature fv1{}, fv2{};
    ASSERT_EQ(DetectLaserJoint(prof_v, cfg, fv1), contracts::PerceptionStatus::OK);
    ASSERT_EQ(DetectLaserJoint(prof_v, cfg, fv2), contracts::PerceptionStatus::OK);
    EXPECT_EQ(fv1.joint_type, LaserJointType::V_GROOVE);
    EXPECT_DOUBLE_EQ(fv1.root_x_mm, fv2.root_x_mm);
    EXPECT_NEAR(fv1.root_x_mm, 2.5, 0.35); EXPECT_NEAR(fv1.root_z_mm, -4.0, 0.35);
    const auto prof_lap = GenerateSyntheticLaserProfile(LaserJointType::LAP_JOINT, 2000000ULL, -1.8, -2.0, 0.10, 0x5678ULL);
    LaserJointFeature flap{};
    ASSERT_EQ(DetectLaserJoint(prof_lap, cfg, flap), contracts::PerceptionStatus::OK);
    EXPECT_EQ(flap.joint_type, LaserJointType::LAP_JOINT); EXPECT_NEAR(flap.root_x_mm, -1.8, 0.7);
    LaserTrackerConfig tight_lap = cfg; tight_lap.expected_joint = LaserJointType::LAP_JOINT; tight_lap.max_step_mm = 2.0;
    EXPECT_EQ(DetectLaserJoint(prof_lap, tight_lap, flap), contracts::PerceptionStatus::OUTLIER_DOMINATED);
    LaserTrackerConfig fil_cfg = cfg; fil_cfg.enable_steger = true;
    const auto prof_fil = GenerateSyntheticLaserProfile(LaserJointType::FILLET_JOINT, 3000000ULL, 1.2, 0.5, 0.10, 0x9ABCULL);
    LaserJointFeature ffil{};
    ASSERT_EQ(DetectLaserJoint(prof_fil, fil_cfg, ffil), contracts::PerceptionStatus::OK);
    EXPECT_EQ(ffil.joint_type, LaserJointType::FILLET_JOINT); EXPECT_NEAR(ffil.root_x_mm, 1.2, 0.6);

    // Extreme floats (1.5e308, NaN, Inf), non-SE(3) det=-1, and output non-mutation checks
    EXPECT_TRUE(GenerateSyntheticLaserProfile(LaserJointType::V_GROOVE, 1ULL, 1.5e308, 0.0).points.empty());
    LaserJointFeature f_sent{}; f_sent.root_x_mm = -77.5;
    EXPECT_EQ(DetectLaserJoint({1ULL, "s", {{std::numeric_limits<double>::quiet_NaN(), 0.0, 1.0, true}}}, cfg, f_sent), contracts::PerceptionStatus::INSUFFICIENT_INLIERS);
    EXPECT_DOUBLE_EQ(f_sent.root_x_mm, -77.5);
    contracts::SeamProposal sp_sent{}; sp_sent.proposal_id = "keep_me";
    const std::array<double, 16> bad_se3{-1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    EXPECT_EQ(BuildSeamProposalFromLaserScan({prof_v, prof_v, prof_v, prof_v}, {bad_se3, bad_se3, bad_se3, bad_se3},
                                             {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1}, cfg, sp_sent), contracts::PerceptionStatus::INVALID_TRANSFORM);
    EXPECT_EQ(sp_sent.proposal_id, "keep_me");
}

TEST(LaserSeamTrackerTest, PhysicalKalmanVelocityCalibrationClampsAndTrackingLostFailClosed) {
    LaserTrackerConfig cfg{};
    cfg.T_flange_sensor = {1, 0, 0, 30.0, 0, 1, 0, -10.0, 0, 0, 1, 50.0, 0, 0, 0, 1};
    cfg.max_lateral_offset_mm = 4.0; cfg.max_height_offset_mm = 4.0; cfg.max_step_rate_mm_s = 25.0;
    cfg.max_lost_frames = 3; cfg.latency_lookahead_s = 0.020; cfg.tracking_timeout_s = 0.150;
    LaserSeamTracker tracker;
    ASSERT_EQ(tracker.Configure(cfg), contracts::PerceptionStatus::OK);
    const std::array<double, 16> t_bf{1, 0, 0, 400.0, 0, 1, 0, 100.0, 0, 0, 1, 250.0, 0, 0, 0, 1};

    BoundedSeamOffsetProposal prop{};
    for (uint64_t k = 0; k < 25; ++k) {
        const uint64_t ts = 1000000000ULL + k * 20000000ULL;
        const auto prof = GenerateSyntheticLaserProfile(LaserJointType::V_GROOVE, ts, 0.2 * static_cast<double>(k), -2.0, 0.05, 0x100ULL + k);
        ASSERT_EQ(tracker.Step(prof, t_bf, 0.0, -2.0, prop), contracts::PerceptionStatus::OK);
        ASSERT_TRUE(prop.valid); EXPECT_FALSE(prop.tracking_lost); EXPECT_EQ(prop.review_status, "proposal");
    }
    EXPECT_NEAR(prop.vel_x_mm_s, 10.0, 2.5);
    EXPECT_NEAR(prop.seam_point_base_mm[1], 90.0, 1e-9);

    // 20 mm jump clamps both lateral_offset_mm AND base-frame x <= 430 + 4.0 mm!
    const auto jump_prof = GenerateSyntheticLaserProfile(LaserJointType::V_GROOVE, 1500000000ULL, 20.0, -20.0, 0.0, 0x999ULL);
    BoundedSeamOffsetProposal p_jump{};
    ASSERT_EQ(tracker.Step(jump_prof, t_bf, 0.0, -2.0, p_jump), contracts::PerceptionStatus::OK);
    EXPECT_TRUE(p_jump.clamped);
    EXPECT_LE(std::abs(p_jump.lateral_offset_mm), 4.0 + 1e-12);
    EXPECT_LE(p_jump.seam_point_base_mm[0], 434.0 + 1e-9);

    // Non-monotonic & non-SE(3) preserve p_jump; consecutive lost frames & timeout never revive valid=true!
    BoundedSeamOffsetProposal p_before = p_jump;
    EXPECT_EQ(tracker.Step(jump_prof, t_bf, 0.0, 0.0, p_jump), contracts::PerceptionStatus::INVALID_ARGUMENT);
    EXPECT_DOUBLE_EQ(p_jump.lateral_offset_mm, p_before.lateral_offset_mm);
    for (uint64_t m = 1; m <= 5; ++m) {
        ASSERT_EQ(tracker.Step({1500000000ULL + m * 20000000ULL, "laser_sensor", {}}, t_bf, 0.0, -2.0, p_jump), contracts::PerceptionStatus::OK);
        if (m >= 3) { EXPECT_FALSE(p_jump.valid); EXPECT_TRUE(p_jump.tracking_lost); EXPECT_DOUBLE_EQ(p_jump.lateral_offset_mm, 0.0); }
    }
    // Re-acquire then timeout on empty profile -> stays lost on next 20 ms empty profile (no ghost revival!)
    ASSERT_EQ(tracker.Step(GenerateSyntheticLaserProfile(LaserJointType::V_GROOVE, 1700000000ULL, 1.0, -2.0, 0.0, 0x77ULL), t_bf, 0.0, -2.0, p_jump), contracts::PerceptionStatus::OK);
    ASSERT_TRUE(p_jump.valid);
    ASSERT_EQ(tracker.Step({2000000000ULL, "laser_sensor", {}}, t_bf, 0.0, -2.0, p_jump), contracts::PerceptionStatus::OK);
    EXPECT_FALSE(p_jump.valid); EXPECT_TRUE(p_jump.tracking_lost);
    ASSERT_EQ(tracker.Step({2020000000ULL, "laser_sensor", {}}, t_bf, 0.0, -2.0, p_jump), contracts::PerceptionStatus::OK);
    EXPECT_FALSE(p_jump.valid); EXPECT_TRUE(p_jump.tracking_lost);
}

TEST(LaserSeamTrackerTest, PerceptionDaemonHostLaserTrackAndScanProposalD9Logging) {
    const std::filesystem::path scratch = std::filesystem::path(ROBOTPERCEPTION_TEST_SCRATCH_DIR) / "b13_u4_laser_ipc";
    std::error_code ec; std::filesystem::create_directories(scratch, ec);
    policy::PerceptionDaemonConfig dcfg{}; dcfg.rep_endpoint = "tcp://127.0.0.1:0";
    dcfg.data_dir = scratch / ("run_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    policy::PerceptionDaemonHost host(dcfg);
    ASSERT_EQ(host.StartAsync(), policy::PerceptionDaemonStatus::OK);

    zmq::context_t ctx(1); zmq::socket_t req(ctx, zmq::socket_type::req); req.connect(host.BoundRepEndpoint());
    auto send_ipc = [&](const nlohmann::json& j) {
        const std::string s = j.dump(); req.send(zmq::buffer(s), zmq::send_flags::none);
        zmq::message_t rep; (void)req.recv(rep, zmq::recv_flags::none);
        return nlohmann::json::parse(std::string(static_cast<const char*>(rep.data()), rep.size()));
    };

    const auto scan_rep = send_ipc({{"schema_version", contracts::kPerceptionIpcSchema}, {"type", "SCAN_EXTRACT_SEAM"},
                                    {"correlation_id", "c_scan"}, {"payload", {{"fixture_preset", "laser_v_groove"}, {"seam_length_mm", 40.0}}}});
    ASSERT_EQ(scan_rep["type"], "SEAM_PROPOSAL");
    contracts::SeamProposal parsed_sp{};
    ASSERT_EQ(pose_est::ParseSeamProposalJson(scan_rep["payload"]["seam_proposal"].dump(), parsed_sp), contracts::PerceptionStatus::OK);
    EXPECT_EQ(parsed_sp.review_status, "proposal");

    EXPECT_EQ(send_ipc({{"schema_version", contracts::kPerceptionIpcSchema}, {"type", "LASER_PROFILE_TRACK"},
                        {"correlation_id", "c_bad1"}, {"payload", {{"root_x_mm", 1.5e308}}}})["type"], "ERROR");
    EXPECT_EQ(send_ipc({{"schema_version", contracts::kPerceptionIpcSchema}, {"type", "LASER_PROFILE_TRACK"},
                        {"correlation_id", "c_bad2"}, {"payload", {{"points_xz_mm", nlohmann::json::array({{0.0, 1.0, "bad"}})}}}})["type"], "ERROR");
    const auto trk_rep = send_ipc({{"schema_version", contracts::kPerceptionIpcSchema}, {"type", "LASER_PROFILE_TRACK"},
                                   {"correlation_id", "c_trk"}, {"payload", {{"joint_preset", "fillet"}, {"ts_ns", 2000000000ULL}, {"root_x_mm", 1.5}, {"root_z_mm", -2.0}}}});
    ASSERT_EQ(trk_rep["type"], "LASER_TRACK_PROPOSAL");
    EXPECT_EQ(trk_rep["payload"]["proposal"]["review_status"], "proposal");
    EXPECT_TRUE(trk_rep["payload"]["proposal"]["valid"].get<bool>());
    EXPECT_EQ(host.Stop(), policy::PerceptionDaemonStatus::OK);

    // Verify strictly monotonic D9 timestamps <= INT64_MAX (Flywheel dataset_builder compatibility) + LOG_ERROR fail-closed
    std::istringstream d9_in(SlurpBinary(dcfg.data_dir / "ai_predictions.jsonl"));
    std::string line; uint64_t prev_ts = 0; int n_lines = 0;
    while (std::getline(d9_in, line)) {
        if (line.empty()) continue;
        const auto dj = nlohmann::json::parse(line); const uint64_t ts = dj["ts_ns"].get<uint64_t>();
        EXPECT_GT(ts, prev_ts); EXPECT_LE(ts, 0x7FFFFFFFFFFFFFFFULL); prev_ts = ts; ++n_lines;
    }
    EXPECT_EQ(n_lines, 2);
    const auto bad_data_file = scratch / "not_a_dir.txt"; { std::ofstream bf(bad_data_file, std::ios::trunc); bf << "x"; }
    policy::PerceptionDaemonConfig bcfg{}; bcfg.rep_endpoint = "tcp://127.0.0.1:0"; bcfg.data_dir = bad_data_file; bcfg.registry_dir = scratch / "valid_reg";
    policy::PerceptionDaemonHost bad_host(bcfg); ASSERT_EQ(bad_host.StartAsync(), policy::PerceptionDaemonStatus::OK);
    zmq::socket_t breq(ctx, zmq::socket_type::req); breq.connect(bad_host.BoundRepEndpoint());
    const std::string bq = nlohmann::json{{"schema_version", contracts::kPerceptionIpcSchema}, {"type", "LASER_PROFILE_TRACK"}, {"correlation_id", "c_le"}, {"payload", {{"joint_preset", "v_groove"}}}}.dump();
    breq.send(zmq::buffer(bq), zmq::send_flags::none); zmq::message_t brep_m; (void)breq.recv(brep_m, zmq::recv_flags::none);
    EXPECT_EQ(nlohmann::json::parse(std::string(static_cast<const char*>(brep_m.data()), brep_m.size()))["payload"]["error_code"], "LOG_ERROR");
    EXPECT_EQ(bad_host.Stop(), policy::PerceptionDaemonStatus::LOG_ERROR);

#ifdef _WIN32
    const auto sub_dir = scratch / ("sub_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    const auto ready_f = sub_dir / "ready.json", stop_f = sub_dir / "stop.flag", sub_data = sub_dir / "d9";
    std::filesystem::create_directories(sub_data, ec);
    std::string cmd = "\"" + std::string(ROBOTPERCEPTION_DAEMON_EXE) + "\" --rep tcp://127.0.0.1:0 --data-dir \"" +
                      sub_data.string() + "\" --ready-file \"" + ready_f.string() + "\" --stop-file \"" + stop_f.string() + "\" --max-runtime-ms 15000";
    STARTUPINFOA si{}; si.cb = sizeof(si); PROCESS_INFORMATION pi{};
    ASSERT_TRUE(CreateProcessA(nullptr, cmd.data(), nullptr, nullptr, FALSE, CREATE_NO_WINDOW, nullptr, nullptr, &si, &pi));
    struct ProcGuard {
        PROCESS_INFORMATION& p; const std::filesystem::path& sf;
        ~ProcGuard() {
            if (p.hProcess != nullptr) {
                { std::ofstream f(sf, std::ios::binary | std::ios::trunc); f << "1"; }
                if (WaitForSingleObject(p.hProcess, 4000) != WAIT_OBJECT_0) TerminateProcess(p.hProcess, 1);
                CloseHandle(p.hThread); CloseHandle(p.hProcess);
            }
        }
    } guard{pi, stop_f};
    std::string sub_ep;
    for (int i = 0; i < 80 && sub_ep.empty(); ++i) {
        if (std::filesystem::exists(ready_f, ec)) {
            std::ifstream rf(ready_f, std::ios::binary); const auto rj = nlohmann::json::parse(rf, nullptr, false);
            if (rj.is_object() && rj.contains("rep_endpoint")) sub_ep = rj["rep_endpoint"].get<std::string>();
        }
        if (sub_ep.empty()) std::this_thread::sleep_for(std::chrono::milliseconds(25));
    }
    ASSERT_FALSE(sub_ep.empty());
    zmq::socket_t sreq(ctx, zmq::socket_type::req); sreq.set(zmq::sockopt::rcvtimeo, 2000); sreq.connect(sub_ep);
    const std::string q = nlohmann::json{{"schema_version", contracts::kPerceptionIpcSchema}, {"type", "LASER_PROFILE_TRACK"},
                                         {"correlation_id", "sub_1"}, {"payload", {{"joint_preset", "fillet"}, {"ts_ns", 3000000000ULL}, {"root_x_mm", 2.0}}}}.dump();
    sreq.send(zmq::buffer(q), zmq::send_flags::none);
    zmq::message_t srep_m; ASSERT_TRUE(static_cast<bool>(sreq.recv(srep_m, zmq::recv_flags::none)));
    const auto srep = nlohmann::json::parse(std::string(static_cast<const char*>(srep_m.data()), srep_m.size()));
    ASSERT_EQ(srep["type"], "LASER_TRACK_PROPOSAL");
    EXPECT_EQ(srep["payload"]["proposal"]["review_status"], "proposal");
    EXPECT_TRUE(srep["payload"]["proposal"]["valid"].get<bool>());
    EXPECT_FALSE(srep["payload"]["proposal"]["tracking_lost"].get<bool>());
    EXPECT_NEAR(srep["payload"]["proposal"]["lateral_offset_mm"].get<double>(), 2.0, 0.7);
    { std::ofstream f(stop_f, std::ios::binary | std::ios::trunc); f << "1"; }
    ASSERT_EQ(WaitForSingleObject(pi.hProcess, 4000), WAIT_OBJECT_0);
    DWORD exit_code = 1; ASSERT_TRUE(GetExitCodeProcess(pi.hProcess, &exit_code)); EXPECT_EQ(exit_code, 0u);
    CloseHandle(pi.hThread); CloseHandle(pi.hProcess); pi.hProcess = nullptr;
#endif
}
}  // namespace

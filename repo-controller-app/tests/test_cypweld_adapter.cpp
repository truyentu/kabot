#include "robotcontroller/adapters/MailboxFeedbackPort.hpp"
#include "robotcontroller/adapters/WeldJobAdapter.hpp"
#include <gtest/gtest.h>
#include <nlohmann/json.hpp>
#include <atomic>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <random>
#include <string>
#include <vector>

namespace {
using namespace robotcontroller::adapters;
using namespace robotcontroller::jobs;
using namespace robotcontroller::welding;

std::atomic<uint64_t> g_u4_seq{1ULL};
std::filesystem::path MakeScratch(const char* tag) {
    return std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) /
           ("e4u4_" + std::string(tag) + "_" + std::to_string(robotcontroller::dataplane::DefaultMonotonicNowNs()) +
            "_" + std::to_string(g_u4_seq.fetch_add(1ULL)));
}

nlohmann::json BuildGoldenWeldJobDoc(const std::array<double, 3>& base_home_mm,
                                     const std::array<double, 4>& base_home_wxyz,
                                     const std::string& robot_name) {
    // Define a rotated (90 deg about Z) + translated workpiece_frame in base!
    // T_base_wp = [ 0 -1  0  tx ; 1  0  0  ty ; 0  0  1  tz ; 0  0  0  1 ]
    // Choose (tx, ty, tz) = base_home_mm so wp origin (0,0,0) maps to base_home_mm!
    // A rotation R_z(+90 deg) has unit quaternion q_rz = (cos 45, 0, 0, sin 45) in wxyz.
    // To produce base_home_wxyz after left-multiplying by R_z(+90), set q_wp = R_z(-90) * q_base!
    const double c = 0.70710678118654752440, s = -0.70710678118654752440;  // R_z(-90) in wxyz = (c, 0, 0, s)
    const double bw = base_home_wxyz[0], bx = base_home_wxyz[1], by = base_home_wxyz[2], bz = base_home_wxyz[3];
    const double qw = c * bw - s * bz, qx = c * bx - s * by, qy = c * by + s * bx, qz = c * bz + s * bw;
    return nlohmann::json{
        {"schema_version", "weld-job/0.1"},
        {"job_id", "cypweld_fillet_01"},
        {"source_provenance", {{"project_id", "proj_01"}, {"scan_asset_id", "scan_07"}, {"scan_revision", 3},
                                {"producer", "cypweld"}, {"producer_version", "0.1.0"}, {"content_hash", "sha256:9f86d081"}}},
        {"units", {{"length", "mm"}, {"angle", "rad"}, {"feed", "mm_s"}}},
        {"workpiece_frame", {{"frame_id", "workpiece"}, {"parent", "base"},
                             {"transform_parent_to_frame", {0.0, -1.0, 0.0, base_home_mm[0],
                                                            1.0,  0.0, 0.0, base_home_mm[1],
                                                            0.0,  0.0, 1.0, base_home_mm[2],
                                                            0.0,  0.0, 0.0, 1.0}}}},
        {"seams", nlohmann::json::array({{
            {"seam_id", "seam_a"}, {"revision", 2},
            {"geometry", {{"type", "polyline3d"}, {"frame_id", "workpiece"}, {"points", {{0.0, 0.0, 0.0}, {24.0, 0.0, 0.0}}}}},
            {"weld_side", "left"}, {"review_status", "accepted"}, {"confidence", 0.96}, {"source_cloud_revision", 3}
        }})},
        {"torch_path", {{"status", "proposal"}, {"frame_id", "workpiece"},
                        {"samples", nlohmann::json::array({
                            {{"position_mm", {0.0, 0.0, 15.0}}, {"orientation", {{"format", "xyzw"}, {"value", {qx, qy, qz, qw}}}},
                             {"approach", true}, {"retract", false}, {"process", {{"travel_speed_mm_s", 40.0}}}},
                            {{"position_mm", {0.0, 0.0, 0.0}}, {"orientation", {{"format", "xyzw"}, {"value", {qx, qy, qz, qw}}}},
                             {"approach", false}, {"retract", false}, {"process", {{"travel_speed_mm_s", 12.0}}}},
                            {{"position_mm", {24.0, 0.0, 0.0}}, {"orientation", {{"format", "xyzw"}, {"value", {qx, qy, qz, qw}}}},
                             {"approach", false}, {"retract", false}, {"process", {{"travel_speed_mm_s", 12.0}}}},
                            {{"position_mm", {24.0, 0.0, 15.0}}, {"orientation", {{"format", "xyzw"}, {"value", {qx, qy, qz, qw}}}},
                             {"approach", false}, {"retract", true}, {"process", {{"travel_speed_mm_s", 40.0}}}}
                        })}}},
        {"robot_requirements", {{"tcp_id", "welding_torch"}, {"robot_package_id", robot_name},
                                {"external_axes", nlohmann::json::array()}, {"orientation_policy", "fixed_pose"}}},
        {"validation", {{"geometry_checked", true}, {"ik_checked", false}, {"collision_checked", false},
                        {"dry_run", false}, {"hardware_validated", false}}}};
}

TEST(CypWeldAdapterTest, GoldenImportTransformInverseWeaveAndMandatoryPreflight) {
    MailboxFeedbackPort fb_port;
    MotionSimRunner runner(fb_port);
    const auto yaml = (std::filesystem::path(ROBOTCONTROLLER_FIXTURE_DIR) / "robot_package_e2_valid.yaml").u8string();
    ASSERT_EQ(runner.LoadRobotPackageFromFile(std::string(yaml.begin(), yaml.end())), MotionStatus::OK);
    ASSERT_EQ(runner.StartHoming(), MotionStatus::OK);
    ASSERT_EQ(runner.RunUntilSettled(), MotionStatus::OK);
    const auto& pkg = runner.Package();
    JobManager jm(runner);
    ASSERT_EQ(jm.SetActiveToolSnapshot({"welding_torch", "base", pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad}), JobStatus::OK);
    ASSERT_EQ(jm.RecordCurrentWaypoint(WaypointKind::CARTESIAN, 0.25), JobStatus::OK);
    const auto seed_path = MakeScratch("seed") / "seed.json";
    ASSERT_EQ(jm.SaveRecordedTeachJob("seed", seed_path), JobStatus::OK);
    WaypointJob seed{};
    ASSERT_EQ(JobManager::ReadJobFromFile(seed_path, seed), JobStatus::OK);
    const auto home_wp = seed.waypoints.front();

    // 1) Explicit SE(3) rigid transform + inverse check T * T^-1 = I (< 1e-12) & reflection rejection
    const std::array<double, 16> tf_ok{0.0, -1.0, 0.0, 125.0, 1.0, 0.0, 0.0, -40.0, 0.0, 0.0, 1.0, 310.0, 0.0, 0.0, 0.0, 1.0};
    std::array<double, 16> tf_inv{};
    double id_err = 1.0;
    ASSERT_TRUE(VerifyRigidTransformAndInverse(tf_ok, tf_inv, id_err));
    EXPECT_LT(id_err, 1e-12);
    std::array<double, 16> tf_reflect = tf_ok; tf_reflect[10] = -1.0;  // det(R) = -1 reflection!
    EXPECT_FALSE(VerifyRigidTransformAndInverse(tf_reflect, tf_inv, id_err));

    // 2) Golden file import (straight & woven) -> JobManager::LoadAndPreflightJob -> PREFLIGHT_OK
    const auto doc = BuildGoldenWeldJobDoc(home_wp.pos_mm, home_wp.quat_wxyz, pkg.kinematics.name);
    const auto job_file = MakeScratch("golden") / "weld_job_01.json";
    std::filesystem::create_directories(job_file.parent_path());
    { std::ofstream out(job_file, std::ios::binary); out << doc.dump(2); }

    ASSERT_EQ(runner.SetOperationMode(OperationMode::AUTO), MotionStatus::OK);
    ConvertedWeldJob conv{};
    ASSERT_EQ(ImportCypWeldJobFile(job_file, pkg.kinematics.name, "welding_torch", pkg.safety, {}, false, conv), WeldJobImportStatus::OK);
    EXPECT_EQ(conv.provenance.content_hash, "sha256:9f86d081");
    EXPECT_EQ(conv.provenance.scan_revision, 3u);
    EXPECT_FALSE(conv.provenance.upstream_ik_checked);
    ASSERT_EQ(conv.waypoint_job.waypoints.size(), 4u);
    ASSERT_EQ(conv.segment_weld_active, (std::vector<bool>{false, true, false}));
    // wp (24, 0, 0) rotated +90 deg Z around home maps to (home_x, home_y + 24, home_z)!
    EXPECT_NEAR(conv.waypoint_job.waypoints[2].pos_mm[0], home_wp.pos_mm[0], 1e-9);
    EXPECT_NEAR(conv.waypoint_job.waypoints[2].pos_mm[1], home_wp.pos_mm[1] + 24.0, 1e-9);
    EXPECT_NEAR(conv.waypoint_job.waypoints[2].pos_mm[2], home_wp.pos_mm[2], 1e-9);
    EXPECT_EQ(jm.LoadAndPreflightJob(conv.waypoint_job), JobStatus::OK);
    EXPECT_EQ(jm.State(), JobState::PREFLIGHT_OK);

    // Woven import expands ONLY the active weld segment and still passes full preflight!
    ConvertedWeldJob woven{};
    ASSERT_EQ(ImportCypWeldJobFile(job_file, pkg.kinematics.name, "welding_torch", pkg.safety,
                                   {WeavePattern::SINUSOIDAL, 1.5, 12.0, {1.0, 0.0, 0.0}}, false, woven), WeldJobImportStatus::OK);
    ASSERT_GT(woven.waypoint_job.waypoints.size(), 6u);
    EXPECT_FALSE(woven.segment_weld_active.front());
    EXPECT_FALSE(woven.segment_weld_active.back());
    EXPECT_TRUE(woven.segment_weld_active[1]);
    EXPECT_EQ(jm.LoadAndPreflightJob(woven.waypoint_job), JobStatus::OK);

    // 3) Upstream ik_checked=true NEVER bypasses JobManager preflight on unreachable pose!
    auto unreachable_doc = doc;
    unreachable_doc["validation"]["ik_checked"] = true;
    unreachable_doc["torch_path"]["samples"][1]["position_mm"] = {5000.0, 5000.0, 5000.0};
    ConvertedWeldJob unreach{};
    ASSERT_EQ(ImportCypWeldJobJson(unreachable_doc.dump(), pkg.kinematics.name, "welding_torch", pkg.safety, {}, false, unreach), WeldJobImportStatus::OK);
    EXPECT_TRUE(unreach.provenance.upstream_ik_checked);
    EXPECT_EQ(jm.LoadAndPreflightJob(unreach.waypoint_job), JobStatus::PREFLIGHT_FAILED);
}

TEST(CypWeldAdapterTest, NegativeFailClosedChecksAndFuzz1000Payloads) {
    const auto yaml = (std::filesystem::path(ROBOTCONTROLLER_FIXTURE_DIR) / "robot_package_e2_valid.yaml").u8string();
    robotcore::config::RobotPackage pkg{};
    ASSERT_TRUE(robotcore::config::LoadRobotPackage(std::string(yaml.begin(), yaml.end()), pkg).ok);
    const auto base_doc = BuildGoldenWeldJobDoc({400.0, 0.0, 300.0}, {1.0, 0.0, 0.0, 0.0}, pkg.kinematics.name);
    ConvertedWeldJob out{};

    auto expectRej = [&](nlohmann::json mut, WeldJobImportStatus expected) {
        out.waypoint_job.job_id = "prepopulated";
        out.waypoint_job.waypoints.resize(2);
        out.segment_weld_active = {true};
        EXPECT_EQ(ImportCypWeldJobJson(mut.dump(), pkg.kinematics.name, "welding_torch", pkg.safety, {}, false, out), expected);
        EXPECT_TRUE(out.waypoint_job.waypoints.empty() && out.segment_weld_active.empty() && !out.diagnostic.empty());
    };
    { auto d = base_doc; d["schema_version"] = "weld-job/0.2"; expectRej(d, WeldJobImportStatus::UNSUPPORTED_VERSION); }
    { auto d = base_doc; d.erase("units"); expectRej(d, WeldJobImportStatus::MISSING_OR_INVALID_UNITS); }
    { auto d = base_doc; d["units"]["length"] = "m"; expectRej(d, WeldJobImportStatus::MISSING_OR_INVALID_UNITS); }
    { auto d = base_doc; d["units"]["angle"] = "deg"; expectRej(d, WeldJobImportStatus::MISSING_OR_INVALID_UNITS); }
    { auto d = base_doc; d["workpiece_frame"]["parent"] = "fixture"; expectRej(d, WeldJobImportStatus::UNSUPPORTED_FRAME); }
    { auto d = base_doc; d["workpiece_frame"]["frame_id"] = "base"; expectRej(d, WeldJobImportStatus::UNSUPPORTED_FRAME); }
    { auto d = base_doc; d["torch_path"].erase("frame_id"); expectRej(d, WeldJobImportStatus::UNSUPPORTED_FRAME); }
    {
        auto d = base_doc;
        d["torch_path"]["frame_id"] = "base";
        d["torch_path"]["samples"][1]["position_mm"] = {415.0, -25.0, 310.0};
        ConvertedWeldJob base_direct{};
        ASSERT_EQ(ImportCypWeldJobJson(d.dump(), pkg.kinematics.name, "welding_torch", pkg.safety, {}, false, base_direct), WeldJobImportStatus::OK);
        EXPECT_DOUBLE_EQ(base_direct.waypoint_job.waypoints[1].pos_mm[0], 415.0);
        EXPECT_DOUBLE_EQ(base_direct.waypoint_job.waypoints[1].pos_mm[1], -25.0);
    }
    { auto d = base_doc; d["workpiece_frame"]["transform_parent_to_frame"][10] = -1.0; expectRej(d, WeldJobImportStatus::INVALID_TRANSFORM); }
    { auto d = base_doc; d["seams"][0]["review_status"] = "needs_review"; expectRej(d, WeldJobImportStatus::SEAM_NOT_ACCEPTED); }
    { auto d = base_doc; d["torch_path"]["samples"][1]["orientation"].erase("format"); expectRej(d, WeldJobImportStatus::INVALID_ORIENTATION); }
    { auto d = base_doc; d["torch_path"]["samples"][1]["orientation"]["format"] = "wxyz"; expectRej(d, WeldJobImportStatus::INVALID_ORIENTATION); }
    { auto d = base_doc; d["torch_path"]["samples"][1]["orientation"]["value"] = {0.0, 0.0, 0.0, 0.0}; expectRej(d, WeldJobImportStatus::INVALID_ORIENTATION); }
    { auto d = base_doc; d["torch_path"]["samples"][1]["orientation"]["value"] = {0.0, 0.0, 0.0, 2.0}; expectRej(d, WeldJobImportStatus::INVALID_ORIENTATION); }
    { auto d = base_doc; d["robot_requirements"]["external_axes"] = {"pos_e1"}; expectRej(d, WeldJobImportStatus::UNSUPPORTED_EXTERNAL_AXES); }
    { auto d = base_doc; d["robot_requirements"]["tcp_id"] = "wrong_tcp"; expectRej(d, WeldJobImportStatus::ROBOT_OR_TOOL_MISMATCH); }
    { auto d = base_doc; d["torch_path"]["samples"][1]["process"]["travel_speed_mm_s"] = 9999.0; expectRej(d, WeldJobImportStatus::SAFETY_LIMIT_EXCEEDED); }
    { auto d = base_doc; d["source_provenance"]["content_hash"] = ""; expectRej(d, WeldJobImportStatus::INVALID_PROVENANCE); }

    // Fuzz 1,000 malformed / type-confused / truncated JSON payloads -> 0 crashes, 0 uncaught exceptions!
    std::mt19937 rng(0xE404C79u);
    const std::string base_str = base_doc.dump();
    for (int i = 0; i < 1000; ++i) {
        std::string fz;
        switch (i % 5) {
            case 0: fz = base_str.substr(0, rng() % base_str.size()); break;
            case 1: { auto d = base_doc; d["schema_version"] = 42; d["units"] = 99; fz = d.dump(); break; }
            case 2: { auto d = base_doc; d["torch_path"]["samples"][0]["position_mm"] = {"bad", nullptr, true}; fz = d.dump(); break; }
            case 3: { auto d = base_doc; d["workpiece_frame"]["transform_parent_to_frame"] = {1e200, 0, 0, 0}; fz = d.dump(); break; }
            default: { fz = base_str; fz[rng() % fz.size()] = static_cast<char>(rng() & 0xFFu); break; }
        }
        ConvertedWeldJob fz_out{};
        const auto st = ImportCypWeldJobJson(fz, pkg.kinematics.name, "welding_torch", pkg.safety, {}, false, fz_out);
        if (st != WeldJobImportStatus::OK) EXPECT_FALSE(fz_out.diagnostic.empty());
    }
}
}  // namespace

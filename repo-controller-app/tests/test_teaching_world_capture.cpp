// 4-group R3 verification suite for AI-TEACH-01-CF02 (Verified world capture & nominal/observed pose separation).
#include "robotcontroller/ipc/ControllerDaemonHost.hpp"
#include "robotcontroller/ipc/ScanToWeldCoordinator.hpp"
#include "robotcontroller/ipc/WeldWorkflowCoordinator.hpp"
#include "robotcontroller/jobs/MotionSimRunner.hpp"
#include <gtest/gtest.h>
#include <nlohmann/json.hpp>
#include <zmq.hpp>
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <mutex>
#include <random>
#include <string>
#include <thread>
#include <type_traits>
#include <vector>

namespace robotcontroller::ipc {
namespace {

using namespace robotcontroller::dataplane;
using namespace robotcontroller::planning;

constexpr const char* kGoldenWorldB22Sha256 =
    "0aef4f1e2fdb5632ad6b66de1c97b9eb5818e622ac57921d270f4cd6845466ef";

const char* GoldenWorldB22Json() {
    return R"({
  "schema_version": "semantic-world/1.0",
  "world_id": "cell_b22_sim",
  "world_kind": "sim",
  "revision": 42,
  "calibration_revision": 7,
  "provenance": {"source": "SIM_FIXTURE", "clock_domain": "SIMULATION", "source_id": "bracket_fixture_v1"},
  "snapshot": {
    "schema_version": "world-snapshot/0.1",
    "ts_ns": 1000000000,
    "scene_revision": 42,
    "producer": "sim_fixture",
    "units": {"length": "mm", "angle": "rad"},
    "frames": [
      {
        "frame_id": "wp_b22",
        "parent_id": "base",
        "transform_parent_to_frame": [1, 0, 0, 400, 0, 1, 0, 0, 0, 0, 1, 500, 0, 0, 0, 1]
      }
    ],
    "obstacles": [
      {"obstacle_id": "obb_part_A", "frame_id": "wp_b22", "kind": "workpiece",
       "center_mm": [10, 0, -10], "half_extents_mm": [30, 20, 8], "quat_wxyz": [1, 0, 0, 0]},
      {"obstacle_id": "obb_fixture_B", "frame_id": "base", "kind": "fixture",
       "center_mm": [410, 0, 460], "half_extents_mm": [70, 50, 15], "quat_wxyz": [1, 0, 0, 0]},
      {"obstacle_id": "obb_clamp_C", "frame_id": "base", "kind": "keepout",
       "center_mm": [435, 30, 500], "half_extents_mm": [10, 10, 30], "quat_wxyz": [1, 0, 0, 0]}
    ]
  },
  "workpieces": [{"object_id": "part_A", "frame_id": "wp_b22", "obstacle_id": "obb_part_A"}],
  "fixtures": [{"object_id": "fixture_B", "frame_id": "base", "obstacle_id": "obb_fixture_B"}],
  "clamps": [{"object_id": "clamp_C", "frame_id": "base", "obstacle_id": "obb_clamp_C"}],
  "seams": [
    {
      "seam_id": "S1", "workpiece_id": "part_A", "frame_id": "wp_b22",
      "path_ref": "path_S1_v1", "entry_pose_ref": "S1_entry", "exit_pose_ref": "S1_exit",
      "approved_recipe_ids": ["mig_steel"]
    }
  ]
})";
}

std::string MakeSimWorldJson(uint64_t rev, uint64_t calib_rev, double shift_x_mm, const std::string& world_id = "cell_b22_sim") {
    auto j = nlohmann::json::parse(GoldenWorldB22Json());
    j["world_id"] = world_id;
    j["revision"] = rev;
    j["calibration_revision"] = calib_rev;
    j["snapshot"]["scene_revision"] = rev;
    j["snapshot"]["ts_ns"] = 1000000000ULL + rev;
    j["snapshot"]["frames"][0]["transform_parent_to_frame"][3] = 400.0 + shift_x_mm;
    return j.dump();
}

std::array<double, 16> MakeSe3Rpy(double x, double y, double z, double r, double p, double yw) noexcept {
    const double cr = std::cos(r), sr = std::sin(r), cp = std::cos(p), sp = std::sin(p), cy = std::cos(yw), sy = std::sin(yw);
    return {cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, x,
            sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, y,
            -sp, cp * sr, cp * cr, z,
            0.0, 0.0, 0.0, 1.0};
}

std::array<double, 16> Mul4(const std::array<double, 16>& a, const std::array<double, 16>& b) noexcept {
    std::array<double, 16> c{};
    for (std::size_t r = 0; r < 4u; ++r) {
        for (std::size_t k = 0; k < 4u; ++k) {
            c[4u * r + k] = a[4u * r] * b[k] + a[4u * r + 1u] * b[4u + k] + a[4u * r + 2u] * b[8u + k] + a[4u * r + 3u] * b[12u + k];
        }
    }
    return c;
}

ValidatedSceneView MakeLegacyScene(uint64_t rev, uint64_t ts_ns) {
    ValidatedSceneView s{};
    s.valid = true;
    s.scene_revision = rev;
    s.ts_ns = ts_ns;
    SceneObbInBase obb{};
    obb.obstacle_id = "legacy_fixture_" + std::to_string(rev);
    obb.kind = "fixture";
    obb.center_base_mm = {410.0, 0.0, 460.0};
    obb.half_extents_mm = {50.0, 40.0, 15.0};
    s.obstacles_base.push_back(std::move(obb));
    return s;
}

DiskSpaceSample HealthyDisk(const std::filesystem::path&) noexcept { return {100ULL << 30, 60ULL << 30, true}; }

nlohmann::json SendRaw(zmq::socket_t& req, const std::string& raw) {
    req.send(zmq::buffer(raw), zmq::send_flags::none);
    zmq::message_t rep;
    return req.recv(rep, zmq::recv_flags::none) ? nlohmann::json::parse(rep.to_string(), nullptr, false) : nlohmann::json::object();
}

nlohmann::json SendIpc(zmq::socket_t& req, const std::string& type, const std::string& cid, int64_t& ts,
                       nlohmann::json payload = nlohmann::json::object()) {
    return SendRaw(req, nlohmann::json{{"schema_version", "ipc/1.0"}, {"type", type}, {"correlation_id", cid},
                                       {"ts_ms", ts++}, {"payload", payload.is_null() ? nlohmann::json::object() : std::move(payload)}}.dump());
}

struct LocalScanFixture {
    std::filesystem::path root;
    jobs::SimulatedFeedbackPort fb;
    jobs::MotionSimRunner runner{fb};
    jobs::JobManager jobs{runner};
    std::unique_ptr<ScanToWeldCoordinator> scan;

    explicit LocalScanFixture(const char* tag) {
        root = std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) /
               (std::string("cf02_") + tag + "_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
        std::filesystem::create_directories(root / "jobs");
        std::filesystem::create_directories(root / "tools");
        IpcWorkspaceConfig ws{ROBOTCONTROLLER_FIXTURE_DIR, root / "jobs", root / "tools"};
        scan = std::make_unique<ScanToWeldCoordinator>(runner, jobs, nullptr, ws);
    }
};

}  // namespace

TEST(TeachingWorldCaptureR3Test, UnitCaptureFullWorldBeforeFlattenAndNoLegacyElevation) {
    static_assert(std::is_const_v<TeachingWorldHandle::element_type>, "TeachingWorldHandle must be immutable");
    LocalScanFixture f("unit_world");
    auto& sc = *f.scan;

    EXPECT_EQ(sc.LastVerifiedWorldSnapshot(), nullptr);
    EXPECT_FALSE(sc.LastScene().valid);
    EXPECT_EQ(sc.SceneCapturedNs(), 0ULL);
    EXPECT_FALSE(sc.ObservedWorkpiecePose().valid);
    EXPECT_EQ(sc.NominalCalibrationRevision(), 0ULL);

    // 1) Legacy CaptureSceneSnapshot MUST NEVER elevate LastScene() to LastVerifiedWorldSnapshot()
    const uint64_t t_leg0 = 1000000000ULL;
    sc.CaptureSceneSnapshot(MakeLegacyScene(77ULL, t_leg0), t_leg0);
    EXPECT_TRUE(sc.LastScene().valid);
    EXPECT_EQ(sc.LastScene().scene_revision, 77ULL);
    EXPECT_EQ(sc.SceneCapturedNs(), t_leg0);
    EXPECT_EQ(sc.LastVerifiedWorldSnapshot(), nullptr);

    // 2) Failed CaptureVerifiedWorldSnapshot MUST fail closed and leave prior state untouched
    std::string det;
    EXPECT_EQ(sc.CaptureVerifiedWorldSnapshot("{malformed", t_leg0 + 10ULL, {}, &det), TeachingWorldStatus::PARSE_ERROR);
    EXPECT_FALSE(det.empty());
    EXPECT_EQ(sc.LastVerifiedWorldSnapshot(), nullptr);
    EXPECT_EQ(sc.LastScene().scene_revision, 77ULL);
    EXPECT_EQ(sc.SceneCapturedNs(), t_leg0);

    EXPECT_EQ(sc.CaptureVerifiedWorldSnapshot(GoldenWorldB22Json(), 0ULL, {}, &det), TeachingWorldStatus::WORLD_CLOCK_MISMATCH);
    EXPECT_EQ(sc.LastVerifiedWorldSnapshot(), nullptr);
    EXPECT_EQ(sc.SceneCapturedNs(), t_leg0);

    // Non-sim world rejected by default Phase-1 policy (require_sim_phase1 = true)
    auto static_j = nlohmann::json::parse(GoldenWorldB22Json());
    static_j["world_kind"] = "static";
    static_j["provenance"] = {{"source", "CAD"}, {"clock_domain", "MONOTONIC"}, {"source_id", "cad_v1"}};
    EXPECT_EQ(sc.CaptureVerifiedWorldSnapshot(static_j.dump(), t_leg0 + 20ULL, {}, &det), TeachingWorldStatus::WORLD_PROVENANCE_INVALID);
    EXPECT_EQ(sc.LastVerifiedWorldSnapshot(), nullptr);

    // Empty obstacles rejected with WORLD_EMPTY
    auto empty_j = nlohmann::json::parse(GoldenWorldB22Json());
    empty_j["snapshot"]["obstacles"] = nlohmann::json::array();
    EXPECT_EQ(sc.CaptureVerifiedWorldSnapshot(empty_j.dump(), t_leg0 + 30ULL, {}, &det), TeachingWorldStatus::WORLD_EMPTY);
    EXPECT_EQ(sc.LastVerifiedWorldSnapshot(), nullptr);

    // 3) Valid golden capture retains full canonical world, provenance, frame graph, hashes & collision view
    const uint64_t t_cap1 = 5000000000ULL;
    TeachingWorldValidationPolicy strict_pol{};
    strict_pol.require_sim_phase1 = true;
    strict_pol.require_fixture = true;
    strict_pol.require_clamp = true;
    strict_pol.required_object_ids = {"part_A", "fixture_B", "clamp_C"};
    EXPECT_EQ(sc.CaptureVerifiedWorldSnapshot(GoldenWorldB22Json(), t_cap1, strict_pol, &det), TeachingWorldStatus::OK);
    EXPECT_TRUE(det.empty());

    const auto h1 = sc.LastVerifiedWorldSnapshot();
    ASSERT_NE(h1, nullptr);
    EXPECT_EQ(h1->world_id, "cell_b22_sim");
    EXPECT_EQ(h1->revision, 42ULL);
    EXPECT_EQ(h1->calibration_revision, 7ULL);
    EXPECT_EQ(h1->captured_ns, t_cap1);
    EXPECT_EQ(h1->snapshot_ts_ns, 1000000000ULL);
    EXPECT_EQ(h1->world_sha256, kGoldenWorldB22Sha256);
    EXPECT_FALSE(h1->canonical_world_json.empty());
    EXPECT_FALSE(h1->canonical_snapshot_json.empty());
    EXPECT_EQ(h1->frames.size(), 1u);
    EXPECT_EQ(h1->obstacles.size(), 3u);
    EXPECT_EQ(h1->workpieces.size(), 1u);
    EXPECT_EQ(h1->fixtures.size(), 1u);
    EXPECT_EQ(h1->clamps.size(), 1u);
    EXPECT_EQ(h1->seams.size(), 1u);
    EXPECT_TRUE(VerifyTeachingWorldDigestIntegrity(*h1));
    TeachingWorldRuntimeCheck chk{};
    chk.expected_world_id = "cell_b22_sim";
    chk.expected_revision = 42ULL;
    chk.expected_calibration_revision = 7ULL;
    chk.expected_world_sha256 = kGoldenWorldB22Sha256;
    chk.require_fixture = true;
    chk.require_clamp = true;
    EXPECT_EQ(VerifyTeachingWorldHandle(h1, chk), TeachingWorldStatus::OK);
    // Verified snapshot owns its own collision_view; MUST NOT overwrite or restamp legacy LastScene() / SceneCapturedNs()
    EXPECT_TRUE(h1->collision_view.valid);
    EXPECT_EQ(h1->collision_view.scene_revision, 42ULL);
    EXPECT_EQ(h1->collision_view.ts_ns, 1000000000ULL);
    EXPECT_EQ(h1->collision_view.obstacles_base.size(), 3u);
    EXPECT_TRUE(sc.LastScene().valid);
    EXPECT_EQ(sc.LastScene().scene_revision, 77ULL);
    EXPECT_EQ(sc.SceneCapturedNs(), t_leg0);
    // Capturing a world NEVER mutates nominal calibration registry
    EXPECT_EQ(sc.NominalCalibrationRevision(), 0ULL);

    // 4) Atomic replacement preserves previously held immutable worker handle h1 and leaves legacy scene untouched
    const uint64_t t_cap2 = 6000000000ULL;
    EXPECT_EQ(sc.CaptureVerifiedWorldSnapshot(MakeSimWorldJson(43ULL, 8ULL, 25.0), t_cap2, strict_pol, &det), TeachingWorldStatus::OK);
    const auto h2 = sc.LastVerifiedWorldSnapshot();
    ASSERT_NE(h2, nullptr);
    EXPECT_NE(h2.get(), h1.get());
    EXPECT_EQ(h2->revision, 43ULL);
    EXPECT_EQ(h1->revision, 42ULL);
    EXPECT_EQ(h1->world_sha256, kGoldenWorldB22Sha256);
    EXPECT_NE(h2->scene_geometry_hash, h1->scene_geometry_hash);
    EXPECT_TRUE(VerifyTeachingWorldDigestIntegrity(*h1));
    EXPECT_TRUE(VerifyTeachingWorldDigestIntegrity(*h2));
    EXPECT_EQ(sc.LastScene().scene_revision, 77ULL);
    EXPECT_EQ(sc.SceneCapturedNs(), t_leg0);

    // 5) Subsequent invalid capture leaves h2 and LastScene() untouched
    EXPECT_EQ(sc.CaptureVerifiedWorldSnapshot(MakeSimWorldJson(44ULL, 8ULL, 0.0), 0ULL, strict_pol, &det), TeachingWorldStatus::WORLD_CLOCK_MISMATCH);
    EXPECT_EQ(sc.LastVerifiedWorldSnapshot().get(), h2.get());
    EXPECT_EQ(sc.LastScene().scene_revision, 77ULL);
    EXPECT_EQ(sc.SceneCapturedNs(), t_leg0);

    // 6) Subsequent legacy CaptureSceneSnapshot NEVER elevates or replaces verified_world_
    const uint64_t t_leg2 = 7000000000ULL;
    sc.CaptureSceneSnapshot(MakeLegacyScene(999ULL, t_leg2), t_leg2);
    EXPECT_EQ(sc.LastScene().scene_revision, 999ULL);
    EXPECT_EQ(sc.SceneCapturedNs(), t_leg2);
    EXPECT_EQ(sc.LastVerifiedWorldSnapshot().get(), h2.get());
    EXPECT_EQ(sc.LastVerifiedWorldSnapshot()->revision, 43ULL);

    // 7) ClearVerifiedWorldSnapshot clears only verified_world_, leaving LastScene() intact & h2 immutable
    sc.ClearVerifiedWorldSnapshot();
    EXPECT_EQ(sc.LastVerifiedWorldSnapshot(), nullptr);
    EXPECT_EQ(sc.LastScene().scene_revision, 999ULL);
    EXPECT_EQ(sc.SceneCapturedNs(), t_leg2);
    EXPECT_TRUE(VerifyTeachingWorldDigestIntegrity(*h2));

    // 8) Re-capture then SELECT_ROBOT_MODEL clears verified snapshot, legacy scene & observed overlay; held handle remains immutable
    ASSERT_EQ(sc.CaptureVerifiedWorldSnapshot(MakeSimWorldJson(45ULL, 8ULL, 5.0), t_cap2 + 100ULL, strict_pol, &det), TeachingWorldStatus::OK);
    const auto h3 = sc.LastVerifiedWorldSnapshot();
    ASSERT_NE(h3, nullptr);
    sc.OnPostCommandAccepted("SELECT_ROBOT_MODEL");
    EXPECT_EQ(sc.LastVerifiedWorldSnapshot(), nullptr);
    EXPECT_FALSE(sc.LastScene().valid);
    EXPECT_EQ(sc.SceneCapturedNs(), 0ULL);
    EXPECT_TRUE(VerifyTeachingWorldDigestIntegrity(*h3));
}

TEST(TeachingWorldCaptureR3Test, UnitObservedWorkpiecePoseOverlayDecoupledFromNominalCalibration) {
    LocalScanFixture f("unit_overlay");
    auto& sc = *f.scan;

    const auto t_nominal = MakeSe3Rpy(420.0, -35.0, 510.0, 0.0, 0.0, 0.15);
    ASSERT_EQ(sc.FrameReg().UpsertFrame({"wp_nominal", "base", "nominal calibrated fixture", t_nominal}), CalibrationStatus::OK);
    const uint64_t nom_rev_1 = sc.NominalCalibrationRevision();
    ASSERT_GT(nom_rev_1, 0ULL);

    auto make_valid_obs = [&](double dx, double dy, double yaw, uint64_t ts_ns, const char* pid) {
        ScanToWeldCoordinator::ObservedWorkpiecePoseOverlay o{};
        o.frame_id = "wp_nominal";
        o.proposal_id = pid;
        o.sensor_calibration_id = "laser_he_01";
        o.t_base_workpiece_observed = MakeSe3Rpy(420.0 + dx, -35.0 + dy, 510.0, 0.0, 0.0, 0.15 + yaw);
        o.scene_revision = 12ULL;
        o.ts_ns = ts_ns;
        o.confidence = 0.94;
        o.rms_residual_mm = 0.11;
        return o;
    };

    // Negative cases: all fail closed, zero mutation to overlay or frame_reg_
    std::string det;
    {
        auto bad = make_valid_obs(5.0, 0.0, 0.0, 1000ULL, "p1"); bad.frame_id = "base";
        EXPECT_FALSE(sc.RecordObservedWorkpiecePose(bad, &det)); EXPECT_EQ(det, "invalid_observed_frame_id");
    }
    {
        auto bad = make_valid_obs(5.0, 0.0, 0.0, 1000ULL, "p1"); bad.frame_id = "CON";
        EXPECT_FALSE(sc.RecordObservedWorkpiecePose(bad, &det)); EXPECT_EQ(det, "invalid_observed_frame_id");
    }
    {
        auto bad = make_valid_obs(5.0, 0.0, 0.0, 1000ULL, "../escape");
        EXPECT_FALSE(sc.RecordObservedWorkpiecePose(bad, &det)); EXPECT_EQ(det, "invalid_observed_metadata_id");
    }
    {
        auto bad = make_valid_obs(5.0, 0.0, 0.0, 1000ULL, "p1"); bad.sensor_calibration_id = "LPT1";
        EXPECT_FALSE(sc.RecordObservedWorkpiecePose(bad, &det)); EXPECT_EQ(det, "invalid_observed_metadata_id");
    }
    {
        auto bad = make_valid_obs(5.0, 0.0, 0.0, 1000ULL, "p1"); bad.sensor_calibration_id = "../x";
        EXPECT_FALSE(sc.RecordObservedWorkpiecePose(bad, &det)); EXPECT_EQ(det, "invalid_observed_metadata_id");
    }
    {
        auto bad = make_valid_obs(5.0, 0.0, 0.0, 0ULL, "p1");
        EXPECT_FALSE(sc.RecordObservedWorkpiecePose(bad, &det)); EXPECT_EQ(det, "invalid_observed_ts_ns");
    }
    {
        auto bad = make_valid_obs(5.0, 0.0, 0.0, 1000ULL, "p1"); bad.confidence = -0.0;
        EXPECT_FALSE(sc.RecordObservedWorkpiecePose(bad, &det)); EXPECT_EQ(det, "invalid_observed_quality_metrics");
    }
    {
        auto bad = make_valid_obs(5.0, 0.0, 0.0, 1000ULL, "p1"); bad.confidence = 1.05;
        EXPECT_FALSE(sc.RecordObservedWorkpiecePose(bad, &det)); EXPECT_EQ(det, "invalid_observed_quality_metrics");
    }
    {
        auto bad = make_valid_obs(5.0, 0.0, 0.0, 1000ULL, "p1"); bad.rms_residual_mm = -0.01;
        EXPECT_FALSE(sc.RecordObservedWorkpiecePose(bad, &det)); EXPECT_EQ(det, "invalid_observed_quality_metrics");
    }
    {
        auto bad = make_valid_obs(5.0, 0.0, 0.0, 1000ULL, "p1"); bad.rms_residual_mm = std::numeric_limits<double>::quiet_NaN();
        EXPECT_FALSE(sc.RecordObservedWorkpiecePose(bad, &det)); EXPECT_EQ(det, "invalid_observed_quality_metrics");
    }
    {
        auto bad = make_valid_obs(5.0, 0.0, 0.0, 1000ULL, "p1"); bad.t_base_workpiece_observed[0] *= -1.0;  // det = -1
        EXPECT_FALSE(sc.RecordObservedWorkpiecePose(bad, &det)); EXPECT_EQ(det, "invalid_observed_transform");
    }
    {
        auto bad = make_valid_obs(5.0, 0.0, 0.0, 1000ULL, "p1"); bad.t_base_workpiece_observed[3] = 2.0e6;
        EXPECT_FALSE(sc.RecordObservedWorkpiecePose(bad, &det)); EXPECT_EQ(det, "observed_transform_out_of_bounds");
    }
    {
        auto bad = make_valid_obs(5.0, 0.0, 0.0, 1000ULL, "p1"); bad.t_base_workpiece_observed[7] = std::numeric_limits<double>::quiet_NaN();
        EXPECT_FALSE(sc.RecordObservedWorkpiecePose(bad, &det)); EXPECT_EQ(det, "invalid_observed_transform");
    }
    {
        auto bad = make_valid_obs(5.0, 0.0, 0.0, 1000ULL, "p1"); bad.nominal_calibration_revision = nom_rev_1 + 1ULL;
        EXPECT_FALSE(sc.RecordObservedWorkpiecePose(bad, &det)); EXPECT_EQ(det, "nominal_calibration_revision_mismatch");
    }
    EXPECT_FALSE(sc.ObservedWorkpiecePose().valid);
    EXPECT_EQ(sc.NominalCalibrationRevision(), nom_rev_1);

    // Valid observation with -0.0 canonicalization: increments observation_revision, NEVER touches frame_reg_
    auto obs1 = make_valid_obs(18.0, -9.0, 0.08, 2000ULL, "prop_obs_1");
    obs1.t_base_workpiece_observed[12] = -0.0;
    obs1.rms_residual_mm = -0.0;
    ASSERT_TRUE(sc.RecordObservedWorkpiecePose(obs1, &det)) << det;
    EXPECT_TRUE(det.empty());
    EXPECT_TRUE(sc.ObservedWorkpiecePose().valid);
    EXPECT_EQ(sc.ObservedWorkpiecePose().observation_revision, 1ULL);
    EXPECT_EQ(sc.ObservedWorkpiecePose().nominal_calibration_revision, nom_rev_1);
    EXPECT_FALSE(std::signbit(sc.ObservedWorkpiecePose().t_base_workpiece_observed[12]));
    EXPECT_FALSE(std::signbit(sc.ObservedWorkpiecePose().rms_residual_mm));
    EXPECT_EQ(sc.NominalCalibrationRevision(), nom_rev_1);
    CalibratedFrameEntry nom_after{};
    ASSERT_EQ(sc.FrameReg().FindFrame("wp_nominal", nom_after), CalibrationStatus::OK);
    EXPECT_EQ(nom_after.transform_parent_to_frame, t_nominal);

    // Second observation increments observation_revision to 2; nominal calibration stays bit-identical
    auto obs2 = make_valid_obs(-6.0, 14.0, -0.05, 3000ULL, "prop_obs_2");
    obs2.nominal_calibration_revision = nom_rev_1;
    ASSERT_TRUE(sc.RecordObservedWorkpiecePose(obs2, &det)) << det;
    EXPECT_EQ(sc.ObservedWorkpiecePose().observation_revision, 2ULL);
    EXPECT_EQ(sc.NominalCalibrationRevision(), nom_rev_1);
    ASSERT_EQ(sc.FrameReg().FindFrame("wp_nominal", nom_after), CalibrationStatus::OK);
    EXPECT_EQ(nom_after.transform_parent_to_frame, t_nominal);

    // Invalid observation after valid ones preserves obs2 intact
    auto bad2 = obs2; bad2.t_base_workpiece_observed[15] = 2.0;
    EXPECT_FALSE(sc.RecordObservedWorkpiecePose(bad2, &det));
    EXPECT_EQ(sc.ObservedWorkpiecePose().observation_revision, 2ULL);
    EXPECT_EQ(sc.ObservedWorkpiecePose().proposal_id, "prop_obs_2");

    // Nominal recalibration clears stale overlay and prevents ABA revision reuse
    const auto t_nominal_v2 = MakeSe3Rpy(430.0, -30.0, 515.0, 0.0, 0.0, 0.12);
    ASSERT_EQ(sc.FrameReg().UpsertFrame({"wp_nominal", "base", "recalibrated nominal", t_nominal_v2}), CalibrationStatus::OK);
    sc.OnPostCommandAccepted("FINISH_BASE_CALIBRATION");
    const uint64_t nom_rev_2 = sc.NominalCalibrationRevision();
    EXPECT_GT(nom_rev_2, nom_rev_1);
    EXPECT_FALSE(sc.ObservedWorkpiecePose().valid);
    auto stale_obs = make_valid_obs(3.0, 3.0, 0.01, 4000ULL, "prop_stale");
    stale_obs.nominal_calibration_revision = nom_rev_1;
    EXPECT_FALSE(sc.RecordObservedWorkpiecePose(stale_obs, &det));
    EXPECT_EQ(det, "nominal_calibration_revision_mismatch");
    auto obs3 = make_valid_obs(3.0, 3.0, 0.01, 5000ULL, "prop_obs_3");
    ASSERT_TRUE(sc.RecordObservedWorkpiecePose(obs3, &det)) << det;
    EXPECT_EQ(sc.ObservedWorkpiecePose().observation_revision, 3ULL);
    EXPECT_EQ(sc.ObservedWorkpiecePose().nominal_calibration_revision, nom_rev_2);

    // Positioner rotation invalidates workpiece pose overlay in base frame
    sc.OnPostCommandAccepted("SET_POSITIONER_ANGLE");
    EXPECT_FALSE(sc.ObservedWorkpiecePose().valid);
    EXPECT_EQ(sc.NominalCalibrationRevision(), nom_rev_2);

    // Restart persistence (MAJOR-1): fresh coordinator on same tools_dir immediately loads nominal revision on startup
    IpcWorkspaceConfig ws_restart{ROBOTCONTROLLER_FIXTURE_DIR, f.root / "jobs", f.root / "tools"};
    ScanToWeldCoordinator sc_restarted(f.runner, f.jobs, nullptr, ws_restart);
    EXPECT_EQ(sc_restarted.NominalCalibrationRevision(), nom_rev_2);
    auto obs_restart_bad = make_valid_obs(1.0, 0.0, 0.0, 6000ULL, "prop_r_bad");
    obs_restart_bad.nominal_calibration_revision = nom_rev_1;
    EXPECT_FALSE(sc_restarted.RecordObservedWorkpiecePose(obs_restart_bad, &det));
    EXPECT_EQ(det, "nominal_calibration_revision_mismatch");
    auto obs_restart_ok = make_valid_obs(1.0, 0.0, 0.0, 6001ULL, "prop_r_ok");
    obs_restart_ok.nominal_calibration_revision = nom_rev_2;
    ASSERT_TRUE(sc_restarted.RecordObservedWorkpiecePose(obs_restart_ok, &det)) << det;
    EXPECT_EQ(sc_restarted.ObservedWorkpiecePose().nominal_calibration_revision, nom_rev_2);

    // Corrupt disk frame registry (MAJOR-1): fresh coordinator MUST fail closed on RecordObservedWorkpiecePose
    const auto corrupt_root = f.root / "corrupt_ws";
    std::filesystem::create_directories(corrupt_root / "jobs");
    std::filesystem::create_directories(corrupt_root / "tools" / "frames");
    { std::ofstream out(corrupt_root / "tools" / "frames" / "frame_registry_rev_000001.json", std::ios::binary | std::ios::trunc); out << "{corrupt_json"; }
    IpcWorkspaceConfig ws_corrupt{ROBOTCONTROLLER_FIXTURE_DIR, corrupt_root / "jobs", corrupt_root / "tools"};
    ScanToWeldCoordinator sc_corrupt(f.runner, f.jobs, nullptr, ws_corrupt);
    auto obs_corrupt = make_valid_obs(1.0, 0.0, 0.0, 7000ULL, "prop_corrupt");
    EXPECT_FALSE(sc_corrupt.RecordObservedWorkpiecePose(obs_corrupt, &det));
    EXPECT_FALSE(det.empty());
    EXPECT_FALSE(sc_corrupt.ObservedWorkpiecePose().valid);
}

TEST(TeachingWorldCaptureR3Test, UnitAcceptLocalizedPoseRollbackAndNoFreshnessBypassFromVerifiedWorld) {
    LocalScanFixture f("unit_rollback");
    ASSERT_EQ(f.runner.LoadRobotPackageFromFile((std::filesystem::path(ROBOTCONTROLLER_FIXTURE_DIR) / "robot_package_e2_valid.yaml").string()), jobs::MotionStatus::OK);
    auto& sc = *f.scan;
    const auto t_nom = MakeSe3Rpy(400.0, 0.0, 500.0, 0.0, 0.0, 0.0);
    ASSERT_EQ(sc.FrameReg().UpsertFrame({"wp_rb", "base", "nom", t_nom}), CalibrationStatus::OK);

    // Seed legacy scene and verify CaptureVerifiedWorldSnapshot does NOT restamp SceneCapturedNs()
    const uint64_t stale_cap_ns = 1000000ULL;
    sc.CaptureSceneSnapshot(MakeLegacyScene(55ULL, stale_cap_ns), stale_cap_ns);
    ASSERT_EQ(sc.CaptureVerifiedWorldSnapshot(GoldenWorldB22Json(), 900000000000ULL), TeachingWorldStatus::OK);
    EXPECT_EQ(sc.SceneCapturedNs(), stale_cap_ns);
    EXPECT_EQ(sc.LastScene().scene_revision, 55ULL);

    // AcceptLocalizedPoseAsWeldJob with invalid overlay metadata MUST fail BEFORE IMPORT_WELD_JOB and roll back LastScene()
    ScanToWeldCoordinator::PendingProposal bad_prop{};
    bad_prop.proposal_id = "../bad_prop"; bad_prop.workpiece_frame_id = "wp_rb";
    bad_prop.t_base_workpiece = t_nom; bad_prop.scene_revision = 88ULL; bad_prop.ts_ns = 2000000ULL;
    bad_prop.confidence = 0.9; bad_prop.rms_residual_mm = 0.1;
    bad_prop.seam_points_wp_mm = {{0.0, 0.0, 0.0}, {20.0, 0.0, 0.0}};
    IpcEnvelope resp{}; IpcErrorCode err = IpcErrorCode::NONE;
    sc.AcceptLocalizedPoseAsWeldJob(bad_prop, MakeLegacyScene(88ULL, 2000000ULL), "robot_package_e2_valid", "c-rb", 1, 30000000000ULL, resp, err, false);
    EXPECT_EQ(err, IpcErrorCode::PREFLIGHT_FAILED);
    EXPECT_EQ(sc.LastScene().scene_revision, 55ULL);
    EXPECT_EQ(sc.SceneCapturedNs(), stale_cap_ns);
    EXPECT_FALSE(sc.ObservedWorkpiecePose().valid);
    EXPECT_EQ(sc.NominalCalibrationRevision(), 1ULL);
}

TEST(TeachingWorldCaptureR3Test, UnitLiveDaemonIpcObservationOnlyPreservesNominalCalibrationAndNoWorldElevation) {
    const auto base = std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) /
                      ("cf02_ipc_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    std::filesystem::create_directories(base / "jobs");
    std::filesystem::create_directories(base / "tools");

    zmq::context_t pctx(1);
    zmq::socket_t perc_rep(pctx, zmq::socket_type::rep);
    perc_rep.set(zmq::sockopt::linger, 0);
    perc_rep.set(zmq::sockopt::rcvtimeo, 40);
    perc_rep.bind("tcp://127.0.0.1:0");
    const std::string perc_ep = perc_rep.get(zmq::sockopt::last_endpoint);

    std::atomic<bool> stop_perc{false};
    std::vector<std::array<double, 16>> received_nominal_tfs;
    std::mutex tf_mu;
    std::thread perc_thr([&]() {
        nlohmann::json ws = nlohmann::json::object();
        uint64_t seq = 0;
        while (!stop_perc.load(std::memory_order_acquire)) {
            zmq::message_t m;
            if (!perc_rep.recv(m, zmq::recv_flags::none)) continue;
            const auto rj = nlohmann::json::parse(m.to_string(), nullptr, false);
            const std::string tp = rj.value("type", ""), cid = rj.value("correlation_id", "");
            const auto& pl = rj["payload"];
            if (tp == "SET_WORLD_SNAPSHOT") {
                ws = pl["world_snapshot"];
                perc_rep.send(zmq::buffer(nlohmann::json{{"schema_version", "perception-ipc/0.1"}, {"type", "WORLD_SNAPSHOT_ACK"}, {"correlation_id", cid}, {"ts_ms", 1}, {"payload", {{"ok", true}, {"scene_revision", ws.value("scene_revision", 1ULL)}}}}.dump()), zmq::send_flags::none);
            } else if (tp == "SCAN_EXTRACT_SEAM") {
                const std::string wpf = pl.value("workpiece_frame_id", "");
                std::array<double, 16> tf{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
                for (const auto& f : ws["frames"]) if (f.value("frame_id", "") == wpf) tf = f["transform_parent_to_frame"].get<std::array<double, 16>>();
                const double s2 = 0.7071067811865475;
                nlohmann::json sp = {
                    {"schema_version", "seam-proposal/0.1"}, {"proposal_id", "prop_sc_" + std::to_string(++seq)},
                    {"project_id", "p_cf02"}, {"scan_asset_id", "s_cf02"}, {"workpiece_frame_id", wpf}, {"seam_id", "sm_01"},
                    {"review_status", "proposal"}, {"model_id", "ransac_fillet_v1"}, {"model_version", "0.1.0"},
                    {"ts_ns", DefaultMonotonicNowNs()}, {"scene_revision", ws["scene_revision"]}, {"scan_revision", seq},
                    {"confidence", 0.92}, {"rms_residual_mm", 0.12}, {"units", {{"length", "mm"}, {"angle", "rad"}}},
                    {"T_base_workpiece", tf}, {"seam_points_wp_mm", {{0.0, 0.0, 0.0}, {18.0, 0.0, 0.0}}},
                    {"surface_normal_wp", {0.0, s2, s2}}, {"seam_tangent_wp", {1.0, 0.0, 0.0}}};
                perc_rep.send(zmq::buffer(nlohmann::json{{"schema_version", "perception-ipc/0.1"}, {"type", "SEAM_PROPOSAL"}, {"correlation_id", cid}, {"ts_ms", 1}, {"payload", {{"ok", true}, {"seam_proposal", std::move(sp)}, {"world_snapshot", ws}}}}.dump()), zmq::send_flags::none);
            } else if (tp == "LOCATE_WORKPIECE_6D") {
                const uint64_t now_ns = DefaultMonotonicNowNs(), srev = ws.value("scene_revision", 1ULL);
                std::array<double, 16> tbw{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
                for (const auto& f : ws["frames"]) if (f.value("frame_id", "") == pl.value("workpiece_frame_id", "")) tbw = f["transform_parent_to_frame"].get<std::array<double, 16>>();
                { std::lock_guard<std::mutex> lk(tf_mu); received_nominal_tfs.push_back(tbw); }
                const auto off = pl.value("synthetic_offset_xyz_mm", std::array<double, 3>{0, 0, 0});
                const auto rpy = pl.value("synthetic_offset_rpy_deg", std::array<double, 3>{0, 0, 0});
                constexpr double kD = 3.14159265358979323846 / 180.0;
                const auto loc = Mul4(tbw, MakeSe3Rpy(off[0], off[1], off[2], rpy[0] * kD, rpy[1] * kD, rpy[2] * kD));
                nlohmann::json ref = pl.value("reference_seam_wp_mm", nlohmann::json::array({{15.0, 0.0, 0.0}, {55.0, 0.0, 0.0}}));
                nlohmann::json lbase = nlohmann::json::array();
                for (const auto& p : ref) {
                    const auto a = p.get<std::array<double, 3>>();
                    lbase.push_back({loc[0] * a[0] + loc[1] * a[1] + loc[2] * a[2] + loc[3],
                                     loc[4] * a[0] + loc[5] * a[1] + loc[6] * a[2] + loc[7],
                                     loc[8] * a[0] + loc[9] * a[1] + loc[10] * a[2] + loc[11]});
                }
                perc_rep.send(zmq::buffer(nlohmann::json{{"schema_version", "perception-ipc/0.1"}, {"type", "WORKPIECE_POSE_PROPOSAL"}, {"correlation_id", cid}, {"ts_ms", 1}, {"payload", {{"ok", true}, {"world_snapshot", ws}, {"workpiece_pose_proposal", {{"proposal_id", "prop_6d_" + std::to_string(++seq)}, {"workpiece_frame_id", pl.value("workpiece_frame_id", "")}, {"review_status", "proposal"}, {"model_id", "cad_icp_v1"}, {"model_version", "0.7.0"}, {"ts_ns", now_ns}, {"scene_revision", srev}, {"sensor_calibration_id", "uncalibrated"}, {"T_base_workpiece", loc}, {"rms_residual_mm", 0.08}, {"inlier_ratio", 0.88}, {"confidence", 0.95}, {"seam_points_wp_mm", ref}, {"localized_seam_base_mm", lbase}}}}}}.dump()), zmq::send_flags::none);
            }
        }
    });
    struct Guard { std::atomic<bool>& s; std::thread& t; zmq::socket_t& sock; ~Guard() { s.store(true, std::memory_order_release); if (t.joinable()) t.join(); sock.close(); } } g{stop_perc, perc_thr, perc_rep};

    ControllerDaemonConfig cfg{};
    cfg.rep_endpoint = "tcp://127.0.0.1:0"; cfg.pub_endpoint = "tcp://127.0.0.1:0"; cfg.perception_rep_endpoint = perc_ep;
    cfg.perception_timeout_ms = 400; cfg.packages_dir = ROBOTCONTROLLER_FIXTURE_DIR; cfg.jobs_dir = base / "jobs"; cfg.tools_dir = base / "tools";
    cfg.data_root = base / "data"; cfg.session_id = "cf02_ipc"; cfg.cycle_sleep_us = 300; cfg.disk_probe_fn = &HealthyDisk;
    ControllerDaemonHost host(cfg);
    ASSERT_EQ(host.StartAsync(), DaemonStatus::OK);

    zmq::context_t cctx(1);
    zmq::socket_t req(cctx, zmq::socket_type::req);
    req.set(zmq::sockopt::linger, 0); req.set(zmq::sockopt::rcvtimeo, 5000); req.connect(host.BoundRepEndpoint());
    int64_t ts = 1;

    ASSERT_EQ(SendIpc(req, "SELECT_ROBOT_MODEL", "m1", ts, {{"model_id", "robot_package_e2_valid"}}).value("type", ""), "SELECT_ROBOT_MODEL_ACK");
    ASSERT_EQ(SendIpc(req, "START_HOMING", "hm", ts, {{"speed_scale", 0.25}}).value("type", ""), "HOMING_STATE");
    bool homed = false;
    for (int i = 0; i < 1500; ++i) {
        const auto s = SendIpc(req, "GET_STATUS", "st", ts)["payload"];
        if (s.value("is_homed", false) && s.value("runner_state", "") == "IDLE") { homed = true; break; }
        std::this_thread::sleep_for(std::chrono::milliseconds(8));
    }
    ASSERT_TRUE(homed) << "Homing timed out";
    ASSERT_EQ(SendIpc(req, "SET_WELD_RECIPE", "rc", ts, {{"recipe_id", "mig_cf02"}, {"wire_feed_mm_min", 6000.0}, {"voltage_v", 21.0}, {"current_a", 180.0}, {"travel_speed_mm_s", 90.0}, {"preflow_ms", 2.0}, {"postflow_ms", 2.0}}).value("type", ""), "WELD_RECIPE_ACK");

    const auto hp = SendIpc(req, "GET_JOINT_POSITIONS", "jp", ts)["payload"]["tcp_xyz_mm"].get<std::array<double, 3>>();
    const std::vector<std::array<double, 3>> cad4{{0, 0, 0}, {100, 0, 0}, {0, 80, 0}, {30, 30, 40}};
    std::vector<std::array<double, 3>> tcp4;
    for (const auto& c : cad4) tcp4.push_back({hp[0] - 55.0 + c[0], hp[1] + 10.0 + c[1], hp[2] - 80.0 + c[2]});
    ASSERT_EQ(SendIpc(req, "CALIBRATE_BASE_INDIRECT_4PT", "cb4", ts, {{"frame_id", "wp_6d"}, {"cad_points_wp_mm", cad4}, {"tcp_points_base_mm", tcp4}}).value("type", ""), "BASE_INDIRECT_CALIBRATED");

    const auto cal0 = SendIpc(req, "GET_CALIBRATION_STATE", "gc0", ts)["payload"];
    const uint64_t rev_nom = cal0.value("frame_revision", 0ULL);
    ASSERT_GT(rev_nom, 0ULL);
    const auto tf_nom = cal0["frames"][0]["transform_parent_to_frame"].get<std::array<double, 16>>();

    // Legacy SCAN_START must NOT elevate pre_scene into verified world
    const auto sc_p = SendIpc(req, "SCAN_START", "sc0", ts, {{"workpiece_frame_id", "wp_6d"}});
    ASSERT_EQ(sc_p.value("type", ""), "SCAN_PROPOSAL_READY");
    EXPECT_FALSE(SendIpc(req, "GET_SCAN_STATE", "ss0", ts)["payload"].value("has_verified_world", true));
    ASSERT_EQ(SendIpc(req, "REVIEW_SEAM_PROPOSAL", "sr0", ts, {{"proposal_id", sc_p["payload"]["proposal_id"]}, {"decision", "reject"}}).value("type", ""), "SEAM_PROPOSAL_REVIEWED");

    // LOCATE_WORKPIECE_6D + REVIEW_WORKPIECE_POSE(observation_only: true)
    const nlohmann::json loc1_args{{"workpiece_frame_id", "wp_6d"}, {"synthetic_offset_xyz_mm", {25.0, -15.0, 0.0}}, {"synthetic_offset_rpy_deg", {0.0, 0.0, 8.0}}, {"reference_seam_wp_mm", {{15.0, 0.0, 0.0}, {55.0, 0.0, 0.0}}}};
    const auto p1 = SendIpc(req, "LOCATE_WORKPIECE_6D", "l1", ts, loc1_args);
    ASSERT_EQ(p1.value("type", ""), "WORKPIECE_POSE_PROPOSAL_READY") << p1.dump();
    const auto w6_pre = SendIpc(req, "GET_WORKCELL_6D_STATE", "w6pre", ts)["payload"];
    EXPECT_FALSE(w6_pre.value("has_verified_world", true));
    EXPECT_FALSE(w6_pre.value("has_observed_pose_overlay", true));  // Unreviewed proposal must NOT commit overlay

    // Non-boolean observation_only must be rejected fail-closed
    EXPECT_EQ(SendIpc(req, "REVIEW_WORKPIECE_POSE", "bad_b", ts, {{"proposal_id", p1["payload"]["proposal_id"]}, {"decision", "accept"}, {"observation_only", "yes"}})["payload"].value("error_code", ""), "INVALID_PAYLOAD");

    const auto r1 = SendIpc(req, "REVIEW_WORKPIECE_POSE", "r1", ts, {{"proposal_id", p1["payload"]["proposal_id"]}, {"decision", "accept"}, {"observation_only", true}});
    ASSERT_EQ(r1.value("type", ""), "WORKPIECE_POSE_REVIEWED") << r1.dump();
    EXPECT_TRUE(r1["payload"].value("nominal_calibration_preserved", false));
    EXPECT_EQ(r1["payload"].value("frame_revision", 0ULL), rev_nom);
    EXPECT_EQ(r1["payload"].value("observation_revision", 0ULL), 1ULL);

    // Nominal frame in GET_CALIBRATION_STATE MUST remain bit-identical
    const auto cal1 = SendIpc(req, "GET_CALIBRATION_STATE", "gc1", ts)["payload"];
    EXPECT_EQ(cal1.value("frame_revision", 0ULL), rev_nom);
    const auto tf_nom_after = cal1["frames"][0]["transform_parent_to_frame"].get<std::array<double, 16>>();
    EXPECT_EQ(tf_nom_after, tf_nom);

    const auto w6_1 = SendIpc(req, "GET_WORKCELL_6D_STATE", "w61", ts)["payload"];
    EXPECT_FALSE(w6_1.value("has_verified_world", true));
    EXPECT_TRUE(w6_1.value("has_observed_pose_overlay", false));
    EXPECT_EQ(w6_1.value("observed_workpiece_frame_id", ""), "wp_6d");
    EXPECT_EQ(w6_1.value("observation_revision", 0ULL), 1ULL);
    EXPECT_EQ(w6_1.value("observed_nominal_calibration_revision", 0ULL), rev_nom);
    const auto tf_obs_1 = w6_1["T_base_workpiece_observed"].get<std::array<double, 16>>();
    EXPECT_NE(tf_obs_1, tf_nom);

    const auto ss1 = SendIpc(req, "GET_SCAN_STATE", "ss1", ts)["payload"];
    EXPECT_FALSE(ss1.value("has_verified_world", true));
    EXPECT_TRUE(ss1.value("has_observed_pose_overlay", false));
    EXPECT_EQ(ss1.value("observation_revision", 0ULL), 1ULL);
    EXPECT_EQ(ss1.value("nominal_calibration_revision", 0ULL), rev_nom);

    // Second observation_only accept: perception STILL receives untouched nominal frame (no compounding drift)
    const nlohmann::json loc2_args{{"workpiece_frame_id", "wp_6d"}, {"synthetic_offset_xyz_mm", {-12.0, 10.0, 0.0}}, {"synthetic_offset_rpy_deg", {0.0, 0.0, -6.0}}, {"reference_seam_wp_mm", {{15.0, 0.0, 0.0}, {55.0, 0.0, 0.0}}}};
    const auto p2 = SendIpc(req, "LOCATE_WORKPIECE_6D", "l2", ts, loc2_args);
    ASSERT_EQ(p2.value("type", ""), "WORKPIECE_POSE_PROPOSAL_READY");
    const auto r2 = SendIpc(req, "REVIEW_WORKPIECE_POSE", "r2", ts, {{"proposal_id", p2["payload"]["proposal_id"]}, {"decision", "accept"}, {"observation_only", true}});
    ASSERT_EQ(r2.value("type", ""), "WORKPIECE_POSE_REVIEWED") << r2.dump();
    EXPECT_EQ(r2["payload"].value("frame_revision", 0ULL), rev_nom);
    EXPECT_EQ(r2["payload"].value("observation_revision", 0ULL), 2ULL);
    {
        std::lock_guard<std::mutex> lk(tf_mu);
        ASSERT_EQ(received_nominal_tfs.size(), 2u);
        for (std::size_t k = 0; k < 16u; ++k) EXPECT_NEAR(received_nominal_tfs[1][k], tf_nom[k], 1e-6);
    }

    // Nominal recalibration clears stale observed pose overlay
    ASSERT_EQ(SendIpc(req, "CALIBRATE_BASE_INDIRECT_4PT", "cb4b", ts, {{"frame_id", "wp_6d"}, {"cad_points_wp_mm", cad4}, {"tcp_points_base_mm", tcp4}}).value("type", ""), "BASE_INDIRECT_CALIBRATED");
    const uint64_t rev_nom2 = SendIpc(req, "GET_CALIBRATION_STATE", "gc2", ts)["payload"].value("frame_revision", 0ULL);
    EXPECT_GT(rev_nom2, rev_nom);
    EXPECT_FALSE(SendIpc(req, "GET_WORKCELL_6D_STATE", "w62", ts)["payload"].value("has_observed_pose_overlay", true));

    // Legacy REVIEW_WORKPIECE_POSE (default observation_only=false) preserves legacy frame_revision increment
    const auto p3 = SendIpc(req, "LOCATE_WORKPIECE_6D", "l3", ts, loc1_args);
    ASSERT_EQ(p3.value("type", ""), "WORKPIECE_POSE_PROPOSAL_READY");
    const auto r3 = SendIpc(req, "REVIEW_WORKPIECE_POSE", "r3", ts, {{"proposal_id", p3["payload"]["proposal_id"]}, {"decision", "accept"}});
    ASSERT_EQ(r3.value("type", ""), "WORKPIECE_POSE_REVIEWED") << r3.dump();
    EXPECT_FALSE(r3["payload"].value("nominal_calibration_preserved", true));
    EXPECT_GT(r3["payload"].value("frame_revision", 0ULL), rev_nom2);
    EXPECT_EQ(r3["payload"].value("observation_revision", 0ULL), 3ULL);
    EXPECT_FALSE(SendIpc(req, "GET_WORKCELL_6D_STATE", "w63", ts)["payload"].value("has_verified_world", true));

    // SELECT_ROBOT_MODEL clears overlay and verified world
    ASSERT_EQ(SendIpc(req, "SELECT_ROBOT_MODEL", "m2", ts, {{"model_id", "robot_package_e2_valid"}}).value("type", ""), "SELECT_ROBOT_MODEL_ACK");
    const auto w6_rst = SendIpc(req, "GET_WORKCELL_6D_STATE", "w6r", ts)["payload"];
    EXPECT_FALSE(w6_rst.value("has_observed_pose_overlay", true));
    EXPECT_FALSE(w6_rst.value("has_verified_world", true));

    req.close();
    ASSERT_EQ(host.Stop(), DaemonStatus::OK);
}

TEST(TeachingWorldCaptureR3Test, UnitConcurrentAtomicVerifiedWorldPublishAndImmutableReaderHandles) {
    LocalScanFixture f("concurrent");
    auto& sc = *f.scan;
    const std::string w_a = MakeSimWorldJson(101ULL, 7ULL, 0.0, "world_a");
    const std::string w_b = MakeSimWorldJson(102ULL, 7ULL, 15.0, "world_b");

    std::atomic<bool> done{false};
    std::atomic<uint64_t> reads_ok{0}, reads_bad{0};
    auto reader = [&]() {
        while (!done.load(std::memory_order_acquire)) {
            const auto h = sc.LastVerifiedWorldSnapshot();
            if (!h) continue;
            TeachingWorldRuntimeCheck chk{};
            chk.require_sim_phase1 = true;
            if (VerifyTeachingWorldHandle(h, chk) == TeachingWorldStatus::OK &&
                (h->revision == 101ULL || h->revision == 102ULL) &&
                h->collision_view.scene_revision == h->revision) {
                reads_ok.fetch_add(1ULL, std::memory_order_relaxed);
            } else {
                reads_bad.fetch_add(1ULL, std::memory_order_relaxed);
            }
        }
    };
    std::thread r1(reader), r2(reader);
    for (int i = 0; i < 400; ++i) {
        if (i % 5 == 0) {
            EXPECT_NE(sc.CaptureVerifiedWorldSnapshot("{bad", 1000ULL + static_cast<uint64_t>(i)), TeachingWorldStatus::OK);
        } else if (i % 7 == 0) {
            sc.ClearVerifiedWorldSnapshot();
        } else {
            EXPECT_EQ(sc.CaptureVerifiedWorldSnapshot((i & 1) ? w_a : w_b, 2000ULL + static_cast<uint64_t>(i)), TeachingWorldStatus::OK);
        }
    }
    done.store(true, std::memory_order_release);
    r1.join(); r2.join();
    EXPECT_EQ(reads_bad.load(), 0ULL);
    EXPECT_GT(reads_ok.load(), 0ULL);
}

TEST(TeachingWorldCaptureR3Test, PropertyRandomizedStateMachineMatchesIndependentOracle) {
    LocalScanFixture f("property");
    auto& sc = *f.scan;
    const std::array<std::string, 4> valid_worlds = {
        MakeSimWorldJson(11ULL, 1ULL, 0.0, "w_p1"), MakeSimWorldJson(12ULL, 1ULL, 10.0, "w_p2"),
        MakeSimWorldJson(13ULL, 2ULL, -10.0, "w_p3"), MakeSimWorldJson(14ULL, 2ULL, 20.0, "w_p4")};

    bool exp_vw_valid = false;
    uint64_t exp_vw_rev = 0, exp_vw_cap_ns = 0, exp_leg_rev = 0, exp_leg_cap_ns = 0;
    bool exp_leg_valid = false, exp_obs_valid = false;
    uint64_t exp_obs_seq = 0, exp_obs_rev = 0, exp_obs_nom_rev = 0, exp_nom_rev = 0;
    std::mt19937_64 rng(0xCF02C0DE1234ULL);

    for (uint64_t step = 1ULL; step <= 1200ULL; ++step) {
        const uint64_t op = rng() % 9ULL;
        const uint64_t t_ns = 100000ULL + step * 1000ULL;
        if (op == 0ULL) {
            const std::size_t idx = static_cast<std::size_t>(rng() % valid_worlds.size());
            ASSERT_EQ(sc.CaptureVerifiedWorldSnapshot(valid_worlds[idx], t_ns), TeachingWorldStatus::OK);
            exp_vw_valid = true; exp_vw_rev = 11ULL + idx; exp_vw_cap_ns = t_ns;
        } else if (op == 1ULL) {
            const bool bad_json = (rng() & 1ULL) != 0ULL;
            const auto st = sc.CaptureVerifiedWorldSnapshot(bad_json ? "{}" : valid_worlds[0], bad_json ? t_ns : 0ULL);
            EXPECT_NE(st, TeachingWorldStatus::OK);
        } else if (op == 2ULL) {
            const uint64_t lrev = 500ULL + step;
            sc.CaptureSceneSnapshot(MakeLegacyScene(lrev, t_ns), t_ns);
            exp_leg_valid = true; exp_leg_rev = lrev; exp_leg_cap_ns = t_ns;
        } else if (op == 3ULL) {
            sc.ClearVerifiedWorldSnapshot();
            exp_vw_valid = false; exp_vw_rev = 0; exp_vw_cap_ns = 0;
        } else if (op == 4ULL) {
            ScanToWeldCoordinator::ObservedWorkpiecePoseOverlay o{};
            o.frame_id = "wp_prop"; o.proposal_id = "pr_" + std::to_string(step);
            o.t_base_workpiece_observed = MakeSe3Rpy(300.0 + static_cast<double>(step % 40u), -10.0, 400.0, 0.0, 0.0, 0.05);
            o.scene_revision = step; o.ts_ns = t_ns; o.confidence = 0.9; o.rms_residual_mm = 0.1;
            ASSERT_TRUE(sc.RecordObservedWorkpiecePose(o));
            ++exp_obs_seq; exp_obs_valid = true; exp_obs_rev = exp_obs_seq; exp_obs_nom_rev = exp_nom_rev;
        } else if (op == 5ULL) {
            ScanToWeldCoordinator::ObservedWorkpiecePoseOverlay bad{};
            bad.frame_id = (rng() & 1ULL) ? "base" : "wp_prop";
            bad.t_base_workpiece_observed = MakeSe3Rpy(10.0, 20.0, 30.0, 0.0, 0.0, 0.0);
            bad.t_base_workpiece_observed[0] = 2.0;  // invalid rotation
            bad.ts_ns = t_ns; bad.confidence = 0.8; bad.rms_residual_mm = 0.1;
            EXPECT_FALSE(sc.RecordObservedWorkpiecePose(bad));
        } else if (op == 6ULL) {
            sc.ClearObservedWorkpiecePose();
            exp_obs_valid = false;
        } else if (op == 7ULL && (step % 15ULL == 0ULL)) {
            ASSERT_EQ(sc.FrameReg().UpsertFrame({"wp_prop", "base", "prop nominal", MakeSe3Rpy(400.0, 0.0, 500.0, 0.0, 0.0, 0.0)}), CalibrationStatus::OK);
            sc.OnPostCommandAccepted("FINISH_BASE_CALIBRATION");
            exp_nom_rev = sc.FrameReg().Revision();
            exp_obs_valid = false;
        } else if (op == 8ULL) {
            sc.OnPostCommandAccepted("SELECT_ROBOT_MODEL");
            exp_vw_valid = false; exp_vw_rev = 0; exp_vw_cap_ns = 0;
            exp_leg_valid = false; exp_leg_rev = 0; exp_leg_cap_ns = 0;
            exp_obs_valid = false;
        }

        const auto vw = sc.LastVerifiedWorldSnapshot();
        ASSERT_EQ(vw != nullptr, exp_vw_valid) << "step=" << step << " op=" << op;
        if (exp_vw_valid) {
            EXPECT_EQ(vw->revision, exp_vw_rev);
            EXPECT_EQ(vw->captured_ns, exp_vw_cap_ns);
        }
        EXPECT_EQ(sc.LastScene().valid, exp_leg_valid) << "step=" << step;
        if (exp_leg_valid) {
            EXPECT_EQ(sc.LastScene().scene_revision, exp_leg_rev);
            EXPECT_EQ(sc.SceneCapturedNs(), exp_leg_cap_ns);
        }
        EXPECT_EQ(sc.NominalCalibrationRevision(), exp_nom_rev) << "step=" << step;
        EXPECT_EQ(sc.ObservedWorkpiecePose().valid, exp_obs_valid) << "step=" << step;
        if (exp_obs_valid) {
            EXPECT_EQ(sc.ObservedWorkpiecePose().observation_revision, exp_obs_rev);
            EXPECT_EQ(sc.ObservedWorkpiecePose().nominal_calibration_revision, exp_obs_nom_rev);
        }
    }
}

TEST(TeachingWorldCaptureR3Test, FuzzTenThousandAdversarialWorldAndOverlayInputsFailClosed) {
    LocalScanFixture f("fuzz");
    auto& sc = *f.scan;
    ASSERT_EQ(sc.CaptureVerifiedWorldSnapshot(GoldenWorldB22Json(), 5000000000ULL), TeachingWorldStatus::OK);
    const auto pinned_world = sc.LastVerifiedWorldSnapshot();
    ASSERT_NE(pinned_world, nullptr);

    ScanToWeldCoordinator::ObservedWorkpiecePoseOverlay seed_obs{};
    seed_obs.frame_id = "wp_seed"; seed_obs.proposal_id = "seed_p";
    seed_obs.t_base_workpiece_observed = MakeSe3Rpy(400.0, 10.0, 500.0, 0.0, 0.0, 0.1);
    seed_obs.ts_ns = 123456ULL; seed_obs.confidence = 0.9; seed_obs.rms_residual_mm = 0.05;
    ASSERT_TRUE(sc.RecordObservedWorkpiecePose(seed_obs));

    std::mt19937_64 rng(0xCF02F0229999ULL);
    const std::string base_json = GoldenWorldB22Json();
    uint64_t world_rejects = 0, obs_rejects = 0;

    // 5,000 adversarial world mutations
    for (int i = 0; i < 5000; ++i) {
        std::string payload;
        uint64_t cap = 6000000000ULL + static_cast<uint64_t>(i);
        switch (i % 10) {
            case 0: payload = std::string("\xEF\xBB\xBF") + base_json; break;
            case 1: payload = base_json; payload[rng() % payload.size()] = '\0'; break;
            case 2: payload = std::string(static_cast<std::size_t>(65 + (i % 12)), '[') + std::string(static_cast<std::size_t>(65 + (i % 12)), ']'); break;
            case 3: payload = "{\"a\":1,\"a\":2}"; break;
            case 4: payload = base_json; cap = 0ULL; break;
            case 5: { auto j = nlohmann::json::parse(base_json); j["world_kind"] = "belief"; payload = j.dump(); break; }
            case 6: { auto j = nlohmann::json::parse(base_json); j["snapshot"]["obstacles"] = nlohmann::json::array(); payload = j.dump(); break; }
            case 7: { auto j = nlohmann::json::parse(base_json); j["snapshot"]["scene_revision"] = 999ULL; payload = j.dump(); break; }
            case 8: payload = base_json.substr(0u, 1u + (rng() % (base_json.size() - 2u))); break;
            default: {
                payload.resize(static_cast<std::size_t>(1 + (rng() % 96u)));
                for (char& ch : payload) ch = static_cast<char>(rng() & 0xFFu);
                break;
            }
        }
        std::string det;
        const auto st = sc.CaptureVerifiedWorldSnapshot(payload, cap, {}, &det);
        if (st != TeachingWorldStatus::OK) ++world_rejects;
        ASSERT_EQ(sc.LastVerifiedWorldSnapshot().get(), pinned_world.get()) << "iter=" << i;
    }
    EXPECT_EQ(world_rejects, 5000ULL);

    // 5,000 randomized adversarial observed pose overlay mutations (all branches genuinely exercised via rng)
    const char* const dos_names[] = {"CON", "PRN", "AUX", "NUL", "COM1", "com9", "LPT1", "lpt9", "aux", "con"};
    for (int i = 0; i < 5000; ++i) {
        ScanToWeldCoordinator::ObservedWorkpiecePoseOverlay o = seed_obs;
        const uint64_t r = rng();
        switch (r % 12ULL) {
            case 0ULL: o.frame_id = (r & 16ULL) ? "base" : ""; break;
            case 1ULL: o.frame_id = dos_names[(r >> 4) % 10ULL]; break;
            case 2ULL: o.proposal_id = ((r & 16ULL) ? "bad/id_" : "../") + std::to_string(r & 255ULL); break;
            case 3ULL: o.sensor_calibration_id = (r & 16ULL) ? dos_names[(r >> 5) % 10ULL] : ("bad id " + std::to_string(r & 63ULL)); break;
            case 4ULL: o.ts_ns = 0ULL; break;
            case 5ULL: o.confidence = ((r & 48ULL) == 0ULL) ? std::numeric_limits<double>::quiet_NaN()
                                    : (((r & 48ULL) == 16ULL) ? std::numeric_limits<double>::infinity()
                                    : (((r & 48ULL) == 32ULL) ? -0.0 : (1.01 + static_cast<double>(r % 100ULL)))); break;
            case 6ULL: o.rms_residual_mm = ((r & 48ULL) == 0ULL) ? std::numeric_limits<double>::quiet_NaN()
                                         : (((r & 48ULL) == 16ULL) ? std::numeric_limits<double>::infinity() : (-0.001 - static_cast<double>(r % 50ULL))); break;
            case 7ULL: {
                const double yaw = static_cast<double>(r % 360ULL) * 0.017453292519943295;
                o.t_base_workpiece_observed = MakeSe3Rpy(static_cast<double>(r % 500ULL), -20.0, 300.0, 0.0, 0.0, yaw);
                o.t_base_workpiece_observed[0] = -o.t_base_workpiece_observed[0];
                o.t_base_workpiece_observed[4] = -o.t_base_workpiece_observed[4];
                o.t_base_workpiece_observed[8] = -o.t_base_workpiece_observed[8];  // improper reflection det=-1
                break;
            }
            case 8ULL: o.t_base_workpiece_observed[12u + static_cast<std::size_t>((r >> 4) % 4ULL)] = (r & 16ULL) ? 0.5 : -1.0; break;
            case 9ULL: o.t_base_workpiece_observed[3u] = 1.5e6 + static_cast<double>(r % 100000ULL); break;
            case 10ULL: {
                static constexpr std::size_t kRotIdx[9] = {0u, 1u, 2u, 4u, 5u, 6u, 8u, 9u, 10u};
                o.t_base_workpiece_observed[kRotIdx[(r >> 5) % 9ULL]] = (r & 16ULL) ? std::numeric_limits<double>::quiet_NaN() : 2.5;
                break;
            }
            default: o.nominal_calibration_revision = 1ULL + (r % 999ULL); break;
        }
        std::string det;
        const bool ok = sc.RecordObservedWorkpiecePose(o, &det);
        EXPECT_FALSE(ok) << "iter=" << i << " branch=" << (r % 12ULL);
        EXPECT_FALSE(det.empty()) << "iter=" << i;
        if (!ok && !det.empty()) ++obs_rejects;
        ASSERT_EQ(sc.ObservedWorkpiecePose().observation_revision, 1ULL);
        ASSERT_EQ(sc.ObservedWorkpiecePose().proposal_id, "seed_p");
    }
    EXPECT_EQ(obs_rejects, 5000ULL);
    EXPECT_EQ(sc.NominalCalibrationRevision(), 0ULL);
}

TEST(TeachingWorldCaptureR3Test, TimingAtomicHandleAndOverlayLookupUnderBudget) {
    LocalScanFixture f("timing");
    auto& sc = *f.scan;
    ASSERT_EQ(sc.CaptureVerifiedWorldSnapshot(GoldenWorldB22Json(), 5000000000ULL), TeachingWorldStatus::OK);
    ScanToWeldCoordinator::ObservedWorkpiecePoseOverlay obs{};
    obs.frame_id = "wp_b22"; obs.proposal_id = "p_tim";
    obs.t_base_workpiece_observed = MakeSe3Rpy(405.0, 2.0, 500.0, 0.0, 0.0, 0.02);
    obs.ts_ns = 5000000000ULL; obs.confidence = 0.95; obs.rms_residual_mm = 0.06;
    ASSERT_TRUE(sc.RecordObservedWorkpiecePose(obs));

    constexpr std::size_t kSamples = 50000u;
    std::vector<double> vw_us(kSamples), ov_us(kSamples);
    uint64_t vw_mismatches = 0, ov_mismatches = 0;

    // Warmup
    for (int w = 0; w < 2000; ++w) {
        const auto h = sc.LastVerifiedWorldSnapshot();
        if (!h || h->revision != 42ULL) ++vw_mismatches;
        if (!sc.ObservedWorkpiecePose().valid || sc.ObservedWorkpiecePose().observation_revision != 1ULL) ++ov_mismatches;
    }

    for (std::size_t i = 0; i < kSamples; ++i) {
        const auto t0 = std::chrono::steady_clock::now();
        const auto h = sc.LastVerifiedWorldSnapshot();
        const auto t1 = std::chrono::steady_clock::now();
        vw_us[i] = std::chrono::duration<double, std::micro>(t1 - t0).count();
        if (!h || h->revision != 42ULL) ++vw_mismatches;
    }
    for (std::size_t i = 0; i < kSamples; ++i) {
        const auto t0 = std::chrono::steady_clock::now();
        const auto& ov = sc.ObservedWorkpiecePose();
        const uint64_t nr = sc.NominalCalibrationRevision();
        const auto t1 = std::chrono::steady_clock::now();
        ov_us[i] = std::chrono::duration<double, std::micro>(t1 - t0).count();
        if (!ov.valid || ov.observation_revision != 1ULL || ov.nominal_calibration_revision != nr) ++ov_mismatches;
    }

    std::sort(vw_us.begin(), vw_us.end());
    std::sort(ov_us.begin(), ov_us.end());
    const double vw_p50 = vw_us[kSamples / 2u], vw_p99 = vw_us[(kSamples * 99u) / 100u];
    const double ov_p50 = ov_us[kSamples / 2u], ov_p99 = ov_us[(kSamples * 99u) / 100u];
    std::cout << "[CF02_TIMING_US] last_verified_world p50=" << vw_p50 << " p99=" << vw_p99
              << " | observed_overlay p50=" << ov_p50 << " p99=" << ov_p99 << "\n";
    EXPECT_EQ(vw_mismatches, 0ULL);
    EXPECT_EQ(ov_mismatches, 0ULL);
    EXPECT_LT(vw_p50, 10.0);
    EXPECT_LT(vw_p99, 50.0);
    EXPECT_LT(ov_p50, 10.0);
    EXPECT_LT(ov_p99, 50.0);
}

}  // namespace robotcontroller::ipc

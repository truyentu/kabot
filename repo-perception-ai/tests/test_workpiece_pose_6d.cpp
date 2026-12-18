#include "robotperception/policy/PerceptionDaemonHost.hpp"
#include "robotperception/pose_est/WorkpiecePoseEstimator6D.hpp"
#include <gtest/gtest.h>
#include <nlohmann/json.hpp>
#include <zmq.hpp>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>

namespace {
using namespace robotperception;
constexpr double kDegToRad = 3.14159265358979323846 / 180.0, kRadToDeg = 180.0 / 3.14159265358979323846;

std::array<double, 16> MakePoseSE3(double x, double y, double z, double r_deg, double p_deg, double y_deg) {
    const double cr = std::cos(r_deg * kDegToRad), sr = std::sin(r_deg * kDegToRad), cp = std::cos(p_deg * kDegToRad);
    const double sp = std::sin(p_deg * kDegToRad), cy = std::cos(y_deg * kDegToRad), sy = std::sin(y_deg * kDegToRad);
    return {cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, x,
            sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, y,
            -sp, cp * sr, cp * cr, z, 0.0, 0.0, 0.0, 1.0};
}

void ComputePoseError(const std::array<double, 16>& a, const std::array<double, 16>& b, double& pos_err_mm, double& rot_err_deg) {
    pos_err_mm = std::hypot(a[3] - b[3], std::hypot(a[7] - b[7], a[11] - b[11]));
    double tr = 0.0;
    for (int col = 0; col < 3; ++col) tr += a[col] * b[col] + a[4 + col] * b[4 + col] + a[8 + col] * b[8 + col];
    rot_err_deg = std::acos(std::clamp(0.5 * (tr - 1.0), -1.0, 1.0)) * kRadToDeg;
}

TEST(WorkpiecePose6DTest, VoxelDownsampleDeterminismAndConfigValidation) {
    pose_est::WorkpiecePoseConfig cfg{};
    ASSERT_TRUE(pose_est::ValidateWorkpiecePoseConfig(cfg));
    auto bad = cfg; bad.voxel_size_mm = -1.0; EXPECT_FALSE(pose_est::ValidateWorkpiecePoseConfig(bad));
    bad = cfg; bad.min_inlier_ratio = 0.99; bad.max_rms_mm = -0.1; EXPECT_FALSE(pose_est::ValidateWorkpiecePoseConfig(bad));

    const std::vector<std::array<double, 3>> raw{{10.1, 20.2, 30.3}, {10.4, 20.6, 30.5}, {5000.0, 0.0, 0.0}, {-10.0, -5.0, 2.0}};
    const auto ds1 = pose_est::CropAndVoxelDownsample(raw, cfg), ds2 = pose_est::CropAndVoxelDownsample(raw, cfg);
    ASSERT_EQ(ds1.size(), 2u);
    EXPECT_EQ(ds1, ds2);
}

TEST(WorkpiecePose6DTest, SubHalfMmAndSubHalfDegUnder22PercentSpecularOutliers) {
    const auto cad = pose_est::BuildDefaultLBracketCadModel(140.0, 90.0, 65.0);
    ASSERT_GE(cad.size(), 150u);
    const auto t_nom = MakePoseSE3(520.0, 0.0, 220.0, 0.0, 0.0, 0.0);
    const auto t_true = MakePoseSE3(555.0, -22.0, 226.5, 4.0, -3.5, 14.0);
    const auto scan = pose_est::GenerateSyntheticWorkpieceScan6D(cad, t_true, 0.08, 0.22, 0xBEEF1603ULL);
    ASSERT_GT(scan.size(), cad.size());

    pose_est::WorkpiecePoseConfig cfg{}; cfg.voxel_size_mm = 1.0;
    const std::vector<std::array<double, 3>> ref_seam{{15.0, 0.0, 0.0}, {125.0, 0.0, 0.0}};
    pose_est::WorkpiecePoseProposal prop{}; prop.review_status = "accepted";
    ASSERT_EQ(pose_est::EstimateWorkpiecePose6D(cad, scan, t_nom, ref_seam, cfg, prop), contracts::PerceptionStatus::OK);
    EXPECT_TRUE(prop.valid && prop.review_status == "proposal");
    EXPECT_GT(prop.inlier_ratio, 0.65);
    EXPECT_LT(prop.rms_residual_mm, 0.35);

    double pos_err = 999.0, rot_err = 999.0;
    ComputePoseError(prop.T_base_workpiece, t_true, pos_err, rot_err);
    EXPECT_LT(pos_err, 0.50); EXPECT_LT(rot_err, 0.50);
    const auto exp_s0 = scene_graph::TransformPointSE3(t_true, ref_seam[0]);
    EXPECT_LT(std::hypot(prop.localized_seam_base_mm[0][0] - exp_s0[0],
                         std::hypot(prop.localized_seam_base_mm[0][1] - exp_s0[1], prop.localized_seam_base_mm[0][2] - exp_s0[2])), 0.50);

    const auto t_large_yaw = MakePoseSE3(495.0, 28.0, 218.0, 0.0, 0.0, 135.0);
    const auto scan_yaw = pose_est::GenerateSyntheticWorkpieceScan6D(cad, t_large_yaw, 0.06, 0.20, 0xCAFE1603ULL);
    pose_est::WorkpiecePoseProposal prop_yaw{};
    ASSERT_EQ(pose_est::EstimateWorkpiecePose6D(cad, scan_yaw, t_nom, ref_seam, cfg, prop_yaw), contracts::PerceptionStatus::OK);
    ComputePoseError(prop_yaw.T_base_workpiece, t_large_yaw, pos_err, rot_err);
    EXPECT_LT(pos_err, 0.50); EXPECT_LT(rot_err, 0.50);

    std::vector<std::array<double, 3>> pure_outliers;
    for (int i = 0; i < 120; ++i) pure_outliers.push_back({900.0 + 3.0 * i, -700.0 + 2.0 * i, 600.0});
    pose_est::WorkpiecePoseProposal sent{}; sent.proposal_id = "keep_sentinel";
    EXPECT_NE(pose_est::EstimateWorkpiecePose6D(cad, pure_outliers, t_nom, ref_seam, cfg, sent), contracts::PerceptionStatus::OK);
    EXPECT_FALSE(sent.valid); EXPECT_EQ(sent.proposal_id, "keep_sentinel");
}

TEST(WorkpiecePose6DTest, CalibratedSensorStitchingRejectsReflectionAndStitches3D) {
    auto bad_refl = MakePoseSE3(0.0, 0.0, 80.0, 0.0, 0.0, 0.0); bad_refl[0] = -1.0;
    const std::vector<laser::LaserProfile2D> profs{
        {1000ULL, "laser", {{-10.0, 50.0, 1.0, true}, {10.0, 50.0, 1.0, true}}},
        {2000ULL, "laser", {{-10.0, 50.0, 1.0, true}, {10.0, 50.0, 1.0, true}}}};
    const std::vector<std::array<double, 16>> fl_seq{
        MakePoseSE3(400.0, 0.0, 300.0, 0.0, 0.0, 0.0), MakePoseSE3(400.0, 20.0, 300.0, 0.0, 0.0, 0.0)};
    std::vector<std::array<double, 3>> stitched;
    EXPECT_EQ(pose_est::StitchCalibratedLaserProfiles(profs, fl_seq, bad_refl, stitched), contracts::PerceptionStatus::INVALID_TRANSFORM);

    const auto t_fs = MakePoseSE3(30.0, -15.0, 95.0, 0.0, 0.0, 90.0);
    ASSERT_EQ(pose_est::StitchCalibratedLaserProfiles(profs, fl_seq, t_fs, stitched), contracts::PerceptionStatus::OK);
    ASSERT_EQ(stitched.size(), 4u);
    const auto exp0 = scene_graph::TransformPointSE3(scene_graph::MultiplySE3(fl_seq[0], t_fs), {-10.0, 0.0, 50.0});
    for (int k = 0; k < 3; ++k) EXPECT_NEAR(stitched[0][k], exp0[k], 1e-9);
}

TEST(WorkpiecePose6DTest, PerceptionDaemonLocateWorkpiece6dSensorCalibAndD9Provenance) {
    const auto run_id = std::to_string(std::chrono::steady_clock::now().time_since_epoch().count());
    const std::filesystem::path scratch = std::filesystem::path(ROBOTPERCEPTION_TEST_SCRATCH_DIR) / ("u3_pose6d_" + run_id);
    std::filesystem::create_directories(scratch);
    policy::PerceptionDaemonConfig dcfg{}; dcfg.rep_endpoint = "tcp://127.0.0.1:0"; dcfg.data_dir = scratch / "data";
    policy::PerceptionDaemonHost host(dcfg);
    ASSERT_EQ(host.StartAsync(), policy::PerceptionDaemonStatus::OK);

    zmq::context_t ctx(1); zmq::socket_t req(ctx, zmq::socket_type::req);
    req.set(zmq::sockopt::linger, 0); req.set(zmq::sockopt::rcvtimeo, 3000); req.connect(host.BoundRepEndpoint());
    auto rpc = [&](zmq::socket_t& s, const std::string& type, const nlohmann::json& payload) {
        const std::string msg = nlohmann::json{{"schema_version", contracts::kPerceptionIpcSchema}, {"type", type},
                                               {"correlation_id", "cid_" + type}, {"ts_ms", 1000}, {"payload", payload}}.dump();
        s.send(zmq::buffer(msg), zmq::send_flags::none);
        zmq::message_t rep; EXPECT_TRUE(static_cast<bool>(s.recv(rep, zmq::recv_flags::none)));
        return nlohmann::json::parse(std::string(static_cast<const char*>(rep.data()), rep.size()));
    };

    auto bad_cal = MakePoseSE3(10.0, 0.0, 50.0, 0.0, 0.0, 0.0); bad_cal[0] = -1.0;
    EXPECT_EQ(rpc(req, "SET_SENSOR_CALIBRATION", {{"T_flange_sensor", bad_cal}})["payload"]["error_code"], "INVALID_TRANSFORM");

    const auto good_cal = MakePoseSE3(25.0, -10.0, 85.0, 0.0, 5.0, 90.0);
    const auto rep_set = rpc(req, "SET_SENSOR_CALIBRATION", {{"calibration_id", "handeye_rev_000001"}, {"T_flange_sensor", good_cal}});
    EXPECT_EQ(rep_set["type"], "SENSOR_CALIBRATION_ACK"); EXPECT_EQ(rep_set["payload"]["revision"], 1);
    EXPECT_EQ(rpc(req, "GET_SENSOR_CALIBRATION", nlohmann::json::object())["payload"]["calibration_id"], "handeye_rev_000001");

    // Reject extreme / out-of-range CAD & synthetic bounds fail-closed without UB
    EXPECT_EQ(rpc(req, "LOCATE_WORKPIECE_6D", {{"cad_length_mm", 1.5e308}})["payload"]["error_code"], "INVALID_PAYLOAD");
    EXPECT_EQ(rpc(req, "LOCATE_WORKPIECE_6D", {{"noise_sigma_mm", -1.0}})["payload"]["error_code"], "INVALID_PAYLOAD");
    EXPECT_EQ(rpc(req, "LOCATE_WORKPIECE_6D", {{"specular_outlier_ratio", 0.95}})["payload"]["error_code"], "INVALID_PAYLOAD");
    EXPECT_EQ(rpc(req, "LOCATE_WORKPIECE_6D", {{"use_canary", true}})["payload"]["error_code"], "NOT_FOUND");
    EXPECT_TRUE(pose_est::BuildDefaultLBracketCadModel(1.5e308, 80.0, 60.0).empty());

    // Downstream propagation 1: LASER_PROFILE_TRACK seam_point_base_mm reflects calibrated good_cal
    const auto fl_pose = MakePoseSE3(500.0, 20.0, 350.0, 0.0, 0.0, 0.0);
    const auto rep_trk = rpc(req, "LASER_PROFILE_TRACK", {{"T_base_flange", fl_pose}, {"root_x_mm", 0.0}, {"root_z_mm", 0.0}});
    ASSERT_EQ(rep_trk["type"], "LASER_TRACK_PROPOSAL");
    const auto exp_sensor_origin = scene_graph::TransformPointSE3(scene_graph::MultiplySE3(fl_pose, good_cal), {0.0, 0.0, 0.0});
    const auto trk_pt = rep_trk["payload"]["proposal"]["seam_point_base_mm"].get<std::array<double, 3>>();
    EXPECT_LT(std::hypot(trk_pt[0] - exp_sensor_origin[0], std::hypot(trk_pt[1] - exp_sensor_origin[1], trk_pt[2] - exp_sensor_origin[2])), 1.0);

    // Downstream propagation 2: SCAN_EXTRACT_SEAM with laser_v_groove uses calibrated good_cal
    const auto rep_lscan = rpc(req, "SCAN_EXTRACT_SEAM", {{"fixture_preset", "laser_v_groove"}, {"seam_length_mm", 30.0}});
    ASSERT_EQ(rep_lscan["type"], "SEAM_PROPOSAL");
    EXPECT_LT(rep_lscan["payload"]["seam_proposal"]["rms_residual_mm"].get<double>(), 0.50);

    // Downstream propagation 3: LOCATE_WORKPIECE_6D via stitched laser_profiles + T_base_flange_seq using good_cal
    const auto cad_def = pose_est::BuildDefaultLBracketCadModel(120.0, 80.0, 60.0);
    const auto t_wp_true = scene_graph::MultiplySE3(MakePoseSE3(520, 0, 220, 0, 0, 0), MakePoseSE3(22, -16, 3, 1.5, -2.0, 9.0));
    std::array<double, 16> inv_fs{}; double err_fs = 0.0;
    ASSERT_TRUE(scene_graph::VerifyRigidTransformSE3(good_cal, inv_fs, err_fs));
    nlohmann::json lprofs = nlohmann::json::array(), lflanges = nlohmann::json::array();
    // Express each CAD surface point in sensor frame (y_sensor == 0) via T_base_flange_i = T_point_shift * inv(good_cal)
    for (std::size_t idx = 0; idx < cad_def.size(); idx += 2u) {
        nlohmann::json prof = nlohmann::json::array();
        const auto pb0 = scene_graph::TransformPointSE3(t_wp_true, cad_def[idx].pos_mm);
        const auto t_bs = MakePoseSE3(pb0[0], pb0[1], pb0[2] - 40.0, 0.0, 0.0, 0.0);
        prof.push_back({0.0, 40.0});
        if (idx + 1u < cad_def.size()) {
            const auto pb1 = scene_graph::TransformPointSE3(t_wp_true, cad_def[idx + 1u].pos_mm);
            if (std::abs(pb1[1] - pb0[1]) < 1.0e-6) prof.push_back({pb1[0] - pb0[0], pb1[2] - (pb0[2] - 40.0)});
        }
        lprofs.push_back(std::move(prof));
        lflanges.push_back(scene_graph::MultiplySE3(t_bs, inv_fs));
    }
    const auto rep_stitch = rpc(req, "LOCATE_WORKPIECE_6D", {{"laser_profiles", lprofs}, {"T_base_flange_seq", lflanges}});
    ASSERT_EQ(rep_stitch["type"], "WORKPIECE_POSE_PROPOSAL");
    double st_pos_err = 999.0, st_rot_err = 999.0;
    ComputePoseError(rep_stitch["payload"]["workpiece_pose_proposal"]["T_base_workpiece"].get<std::array<double, 16>>(),
                     t_wp_true, st_pos_err, st_rot_err);
    EXPECT_LT(st_pos_err, 0.50); EXPECT_LT(st_rot_err, 0.50);

    // Canary lane provenance on LOCATE_WORKPIECE_6D
    policy::ModelCard canary{};
    canary.model_id = "icp_pose6d_canary_v2"; canary.model_version = "0.2.0";
    canary.safety_regression_passed = true; canary.holdout_rms_mm = 0.25; canary.holdout_intervention_rate = 0.05;
    canary.validation_report_sha256 = policy::ComputeSha256Hex("b16_u3_val");
    canary.manifest_sha256 = policy::ComputeModelManifestSha256(canary);
    ASSERT_EQ(rpc(req, "REGISTER_CANARY_MODEL", {
        {"model_id", canary.model_id}, {"model_version", canary.model_version},
        {"manifest_sha256", canary.manifest_sha256}, {"validation_report_sha256", canary.validation_report_sha256},
        {"safety_regression_passed", true}, {"holdout_rms_mm", 0.25}, {"holdout_intervention_rate", 0.05},
        {"params", {{"inlier_threshold_mm", canary.params.inlier_threshold_mm}, {"min_dihedral_deg", canary.params.min_dihedral_deg},
                    {"min_seam_length_mm", canary.params.min_seam_length_mm}, {"min_plane_inliers", canary.params.min_plane_inliers},
                    {"ransac_iterations", canary.params.ransac_iterations}, {"rng_seed", canary.params.rng_seed}}}})["type"],
        "CANARY_MODEL_REGISTERED");

    const auto rep_loc = rpc(req, "LOCATE_WORKPIECE_6D", {
        {"workpiece_frame_id", "workpiece"}, {"use_canary", true}, {"synthetic_offset_xyz_mm", {35.0, -22.0, 4.0}},
        {"synthetic_offset_rpy_deg", {2.0, -1.5, 12.0}}, {"specular_outlier_ratio", 0.20},
        {"reference_seam_wp_mm", {{15.0, 0.0, 0.0}, {105.0, 0.0, 0.0}}}});
    ASSERT_EQ(rep_loc["type"], "WORKPIECE_POSE_PROPOSAL");
    const auto& wp_prop = rep_loc["payload"]["workpiece_pose_proposal"];
    EXPECT_EQ(wp_prop["review_status"], "proposal");
    EXPECT_EQ(wp_prop["rollout_lane"], "canary");
    EXPECT_EQ(wp_prop["model_id"], "icp_pose6d_canary_v2");
    double pos_err = 999.0, rot_err = 999.0;
    ComputePoseError(wp_prop["T_base_workpiece"].get<std::array<double, 16>>(),
                     scene_graph::MultiplySE3(MakePoseSE3(520, 0, 220, 0, 0, 0), MakePoseSE3(35, -22, 4, 2.0, -1.5, 12.0)),
                     pos_err, rot_err);
    EXPECT_LT(pos_err, 0.50); EXPECT_LT(rot_err, 0.50);

    std::ifstream d9_in(dcfg.data_dir / "ai_predictions.jsonl"); std::string line;
    ASSERT_TRUE(d9_in.is_open() && static_cast<bool>(std::getline(d9_in, line)));
    EXPECT_EQ(nlohmann::json::parse(line)["schema_version"], contracts::kAiPredictionSchema);
    EXPECT_EQ(host.Stop(), policy::PerceptionDaemonStatus::OK);

    const std::filesystem::path blocker_file = scratch / "not_a_dir.txt";
    { std::ofstream bf(blocker_file); bf << "block"; }
    policy::PerceptionDaemonConfig bad_dcfg{};
    bad_dcfg.rep_endpoint = "tcp://127.0.0.1:0"; bad_dcfg.data_dir = blocker_file; bad_dcfg.registry_dir = scratch / "models_ok";
    policy::PerceptionDaemonHost bad_host(bad_dcfg);
    ASSERT_EQ(bad_host.StartAsync(), policy::PerceptionDaemonStatus::OK);
    zmq::socket_t req2(ctx, zmq::socket_type::req);
    req2.set(zmq::sockopt::linger, 0); req2.set(zmq::sockopt::rcvtimeo, 3000); req2.connect(bad_host.BoundRepEndpoint());
    const auto j2 = rpc(req2, "LOCATE_WORKPIECE_6D", nlohmann::json::object());
    EXPECT_EQ(j2["payload"]["error_code"], "LOG_ERROR");
    EXPECT_EQ(bad_host.Stop(), policy::PerceptionDaemonStatus::LOG_ERROR);
}
}  // namespace

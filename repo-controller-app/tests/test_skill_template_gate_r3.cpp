#include "robotcontroller/planning/ApprovedSkillTemplateRegistry.hpp"
#include "robotcontroller/planning/CellSafetyPayloadAndBundle.hpp"
#include "robotcontroller/planning/NdofCellSupport.hpp"
#include <robotcore/config/RobotPackageLoader.hpp>
#include <gtest/gtest.h>
#include <nlohmann/json.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <random>
#include <string>
#include <vector>

namespace {
using namespace robotcontroller::exec;
using namespace robotcontroller::jobs;
using namespace robotcontroller::planning;

robotcore::config::RobotPackage LoadTestPkg() {
    robotcore::config::RobotPackage pkg{};
    const auto fp = std::filesystem::path(ROBOTCONTROLLER_FIXTURE_DIR) / "robot_package_e2_valid.yaml";
    EXPECT_TRUE(robotcore::config::LoadRobotPackage(fp.string(), pkg).ok);
    return pkg;
}

std::string MakeValidSkillFlowJson(const std::array<double, 3>& p0, const std::array<double, 3>& rpy,
                                   uint32_t max_loop = 5u, double wait_tmo_s = 1.0) {
    return nlohmann::json{
        {"schema_version", "skill-flow/1.0"},
        {"program_id", "sf_b22_bracket"},
        {"module_name", "BRACKET_CELL"},
        {"nodes", {
            {{"type", "lin"}, {"node_id", "n_app"}, {"target_xyz_rpy_mm_rad", {p0[0] + 6.0, p0[1], p0[2], rpy[0], rpy[1], rpy[2]}}, {"speed_mm_s", 120.0}},
            {{"type", "arc_start"}, {"node_id", "n_as"}, {"recipe_id", "mig_steel"}},
            {{"type", "lin"}, {"node_id", "n_w1"}, {"target_xyz_rpy_mm_rad", {p0[0] + 18.0, p0[1], p0[2], rpy[0], rpy[1], rpy[2]}}, {"speed_mm_s", 80.0}},
            {{"type", "arc_end"}, {"node_id", "n_ae"}},
            {{"type", "wait_in"}, {"node_id", "n_wi"}, {"pin", 2}, {"val", true}, {"timeout_sec", wait_tmo_s}},
            {{"type", "while"}, {"node_id", "n_wh"}, {"max_loop_iterations", max_loop},
             {"cond", {{"symbol", "CNT"}, {"op", "<"}, {"rhs_int", 0}, {"expected_val", true}}},
             {"body_nodes", {{{"type", "wait_sec"}, {"node_id", "n_ws"}, {"wait_sec", 0.01}}}}}
        }}}.dump();
}

SkillTemplateManifest MakeBaseManifest(const std::string& sf_json, const std::string& model_sha) {
    SkillTemplateManifest m{};
    m.schema_version = kSkillTemplateSchemaV10;
    m.template_id = "bracket_mig_v1";
    m.skill_flow_json = sf_json;
    m.robot_model_id = "robot_package_e2_valid";
    m.tcp_id = "welding_torch";
    m.tcp_revision = 4;
    m.workpiece_frame_id = "fixture_bay_a";
    m.workpiece_frame_revision = 7;
    m.sensor_calibration_id = "handeye_laser_01";
    m.sensor_calib_revision = 3;
    m.workspace_zones_revision = 5;
    m.payload_id = "torch_mig_payload";
    m.payload_revision = 2;
    m.approved_perception_model_hashes = {model_sha};
    m.allowed_pose_envelope = {6.0, 6.0, 4.0, 2.0, 2.0, 3.0};
    m.autonomy_limits.max_online_trim_ratio = 0.20;
    m.autonomy_limits.max_loop_iterations = 50;
    m.autonomy_limits.max_autonomous_rework_passes = 1;
    m.autonomy_limits.wait_timeout_ms = 5000;
    return m;
}

SkillTemplateContextPin MakeLivePin(const SkillTemplateManifest& m, const std::string& active_sha) {
    SkillTemplateContextPin p{};
    p.robot_model_id = m.robot_model_id;
    p.tcp_id = m.tcp_id; p.tcp_revision = m.tcp_revision;
    p.workpiece_frame_id = m.workpiece_frame_id; p.workpiece_frame_revision = m.workpiece_frame_revision;
    p.sensor_calibration_id = m.sensor_calibration_id; p.sensor_calib_revision = m.sensor_calib_revision;
    p.workspace_zones_revision = m.workspace_zones_revision;
    p.payload_id = m.payload_id; p.payload_revision = m.payload_revision;
    p.payload_verified = true;
    p.active_perception_model_sha256 = active_sha;
    return p;
}
}  // namespace

TEST(SkillTemplateGateR3Test, UnitDraftFence64CornerSweepSha256AndTamperDriftDetection) {
    // 1. FIPS 180-4 NIST SHA-256 vectors via planning::ComputeSha256Hex
    EXPECT_EQ(ComputeSha256Hex("", 0u), "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855");
    EXPECT_EQ(ComputeSha256Hex("abc", 3u), "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");

    const auto pkg = LoadTestPkg();
    std::array<double, 11> q_start{};
    for (std::size_t j = 0; j < pkg.kinematics.home_position.size() && j < 11u; ++j) q_start[j] = pkg.kinematics.home_position[j];
    ToolFrameSnapshot tool{"welding_torch", "base", pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad};
    std::array<double, 3> home_xyz{}, home_rpy{};
    ASSERT_TRUE(ComputeAuthoritativeTcpPose11(pkg, tool, q_start, home_xyz, home_rpy));

    const std::string model_sha = ComputeSha256Hex("vision_model_v1", 15u);
    const std::string sf_json = MakeValidSkillFlowJson(home_xyz, home_rpy);
    auto m = MakeBaseManifest(sf_json, model_sha);

    // 2. Reject invalid autonomy limits (rework > 1, trim > 0.20, zero revision)
    const auto scratch = std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) /
                         ("b22u2_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    ApprovedSkillTemplateRegistry reg(scratch);
    SkillTemplateRecord rec{};
    { auto bad = m; bad.autonomy_limits.max_autonomous_rework_passes = 2; EXPECT_EQ(reg.RegisterDraft(bad, rec), TemplateGateStatus::INVALID_ARGUMENT); }
    { auto bad = m; bad.autonomy_limits.max_online_trim_ratio = 0.21; EXPECT_EQ(reg.RegisterDraft(bad, rec), TemplateGateStatus::INVALID_ARGUMENT); }
    { auto bad = m; bad.tcp_revision = 0; EXPECT_EQ(reg.RegisterDraft(bad, rec), TemplateGateStatus::INVALID_ARGUMENT); }
    { auto bad = m; bad.workpiece_frame_revision = 0; EXPECT_EQ(reg.RegisterDraft(bad, rec), TemplateGateStatus::INVALID_ARGUMENT); }
    { auto bad = m; bad.sensor_calib_revision = 0; EXPECT_EQ(reg.RegisterDraft(bad, rec), TemplateGateStatus::INVALID_ARGUMENT); }
    { auto bad = m; bad.workspace_zones_revision = 0; EXPECT_EQ(reg.RegisterDraft(bad, rec), TemplateGateStatus::INVALID_ARGUMENT); }
    { auto bad = m; bad.payload_revision = 0; EXPECT_EQ(reg.RegisterDraft(bad, rec), TemplateGateStatus::INVALID_ARGUMENT); }

    // 3. RegisterDraft -> DRAFT_PROPOSAL strictly forbidden in AUTO / EXT, allowed only in MANUAL_T1
    ASSERT_EQ(reg.RegisterDraft(m, rec), TemplateGateStatus::OK);
    EXPECT_EQ(rec.status, SkillTemplateStatus::DRAFT_PROPOSAL);
    EXPECT_TRUE(rec.manifest.template_sha256.empty());
    EXPECT_TRUE(CanExecuteTemplateInMode(rec, OperationMode::MANUAL_T1));
    EXPECT_FALSE(CanExecuteTemplateInMode(rec, OperationMode::AUTO));
    EXPECT_FALSE(CanExecuteTemplateInMode(rec, OperationMode::EXT));
    EXPECT_FALSE(CanExecuteTemplateInMode(rec, OperationMode::MANUAL_T2));
    std::string drift_det;
    EXPECT_EQ(ApprovedSkillTemplateRegistry::VerifyRuntimeContext(rec, MakeLivePin(rec.manifest, model_sha), &drift_det),
              TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT);

    // 4. VerifyAndFreeze requires BOTH 2-step confirmations AND payload_verified == true
    const std::array<double, 16> nom_wp{1, 0, 0, home_xyz[0], 0, 1, 0, home_xyz[1], 0, 0, 1, home_xyz[2], 0, 0, 0, 1};
    EnvelopeVerificationContext vctx{pkg, tool, q_start, nom_wp, false, 1.0, 1.0, nullptr, nullptr, 1000ULL, {}, nullptr};
    EnvelopeVerificationReport vrep{};
    EXPECT_EQ(reg.VerifyAndFreezeTemplate(m.template_id, vctx, true, false, 100, rec, vrep), TemplateGateStatus::HUMAN_APPROVAL_REQUIRED);
    EXPECT_EQ(reg.VerifyAndFreezeTemplate(m.template_id, vctx, false, true, 100, rec, vrep), TemplateGateStatus::HUMAN_APPROVAL_REQUIRED);
    EXPECT_EQ(reg.VerifyAndFreezeTemplate(m.template_id, vctx, true, true, 100, rec, vrep), TemplateGateStatus::PAYLOAD_UNVERIFIED);

    // 5. Obstacle placed along +Y outside nominal torch capsule clearance (18mm radius + 8mm margin = 26mm;
    //    box -y face is at +28mm -> CLEAR on nominal Y=0 path, COLLISION on +dy (+6mm) corners -> +22mm < 26mm)!
    vctx.payload_verified = true;
    ValidatedSceneView obs_scene{};
    obs_scene.valid = true; obs_scene.ts_ns = 1000ULL; obs_scene.scene_revision = 1ULL;
    obs_scene.obstacles_base.push_back({"corner_clash_box", "keepout",
        {home_xyz[0] + 18.0, home_xyz[1] + 32.0, home_xyz[2]}, {4.0, 4.0, 4.0}, {1, 0, 0, 0, 1, 0, 0, 0, 1}});
    vctx.optional_scene = &obs_scene;
    EXPECT_EQ(VerifyTemplateEnvelopeOffline(vctx, rec.manifest, vrep), TemplateGateStatus::ENVELOPE_VERIFICATION_FAILED) << vrep.detail;
    EXPECT_TRUE(vrep.nominal_checked) << "code=" << vrep.diagnostic_code << " detail=" << vrep.detail;
    EXPECT_EQ(vrep.failed_stage, BurstPreflightStage::P4_COLLISION) << vrep.detail;
    EXPECT_GE(vrep.failed_corner_index, 0) << vrep.detail;

    // 6. WorkspaceZone keepout catching one corner MUST fail P5_WORKSPACE_ZONES!
    vctx.optional_scene = nullptr;
    robotcore::safety::WorkspaceZoneSetPod zset{};
    zset.cartesian_count = 1u;
    zset.cartesian[0].id = 1u;
    zset.cartesian[0].mode = robotcore::safety::ZoneMode::INSIDE_STOP;
    zset.cartesian[0].origin_xyz_mm = {home_xyz[0] + 18.0 + 6.0, home_xyz[1] - 6.0, home_xyz[2] - 4.0};
    zset.cartesian[0].min_xyz_mm = {-2.5, -2.5, -2.5}; zset.cartesian[0].max_xyz_mm = {2.5, 2.5, 2.5};
    vctx.optional_zones = &zset;
    EXPECT_EQ(VerifyTemplateEnvelopeOffline(vctx, rec.manifest, vrep), TemplateGateStatus::ENVELOPE_VERIFICATION_FAILED);
    EXPECT_EQ(vrep.failed_stage, BurstPreflightStage::P5_WORKSPACE_ZONES);
    EXPECT_GE(vrep.failed_corner_index, 0);

    // 7. Clean scene + clean zones -> Nominal + all 2^6=64 corners PASS -> Frozen SHA-256 atomic file!
    vctx.optional_zones = nullptr;
    SkillTemplateRecord frozen{};
    ASSERT_EQ(reg.VerifyAndFreezeTemplate(m.template_id, vctx, true, true, 5000, frozen, vrep), TemplateGateStatus::OK);
    EXPECT_TRUE(vrep.nominal_checked && vrep.all_clear && vrep.corners_checked == 64u);
    EXPECT_EQ(frozen.status, SkillTemplateStatus::APPROVED_FROZEN);
    EXPECT_TRUE(IsValidSha256Hex64(frozen.manifest.template_sha256));
    EXPECT_TRUE(CanExecuteTemplateInMode(frozen, OperationMode::AUTO));
    EXPECT_TRUE(CanExecuteTemplateInMode(frozen, OperationMode::EXT));
    EXPECT_TRUE(std::filesystem::exists(scratch / "bracket_mig_v1.template.json"));

    // Reload clean from disk
    ApprovedSkillTemplateRegistry reg2(scratch);
    SkillTemplateRecord loaded{};
    ASSERT_EQ(reg2.LoadFromDisk("bracket_mig_v1", loaded), TemplateGateStatus::OK);
    EXPECT_EQ(loaded.manifest.template_sha256, frozen.manifest.template_sha256);

    // 8. VerifyRuntimeContext passes with exact pin, and fails closed TEMPLATE_CONTEXT_DRIFT on ANY single revision/ID/hash/payload change
    const auto live_ok = MakeLivePin(loaded.manifest, model_sha);
    EXPECT_EQ(ApprovedSkillTemplateRegistry::VerifyRuntimeContext(loaded, live_ok, &drift_det), TemplateGateStatus::OK);
    { auto d = live_ok; d.tcp_revision += 1; EXPECT_EQ(ApprovedSkillTemplateRegistry::VerifyRuntimeContext(loaded, d), TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT); }
    { auto d = live_ok; d.workpiece_frame_revision += 1; EXPECT_EQ(ApprovedSkillTemplateRegistry::VerifyRuntimeContext(loaded, d), TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT); }
    { auto d = live_ok; d.sensor_calib_revision += 1; EXPECT_EQ(ApprovedSkillTemplateRegistry::VerifyRuntimeContext(loaded, d), TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT); }
    { auto d = live_ok; d.workspace_zones_revision += 1; EXPECT_EQ(ApprovedSkillTemplateRegistry::VerifyRuntimeContext(loaded, d), TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT); }
    { auto d = live_ok; d.payload_revision += 1; EXPECT_EQ(ApprovedSkillTemplateRegistry::VerifyRuntimeContext(loaded, d), TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT); }
    { auto d = live_ok; d.payload_verified = false; EXPECT_EQ(ApprovedSkillTemplateRegistry::VerifyRuntimeContext(loaded, d), TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT); }
    { auto d = live_ok; d.active_perception_model_sha256 = ComputeSha256Hex("unapproved_model", 16u); EXPECT_EQ(ApprovedSkillTemplateRegistry::VerifyRuntimeContext(loaded, d), TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT); }

    // 9. Modify 1 single byte in persisted manifest on disk -> MUST fail-closed TEMPLATE_CONTEXT_DRIFT!
    const auto fp = scratch / "bracket_mig_v1.template.json";
    std::string raw_file;
    { std::ifstream in(fp, std::ios::binary); raw_file.assign((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>()); }
    const auto pos = raw_file.find("fixture_bay_a");
    ASSERT_NE(pos, std::string::npos);
    raw_file[pos] = 'F';  // 1-byte tamper
    { std::ofstream out(fp, std::ios::binary | std::ios::trunc); out << raw_file; }
    SkillTemplateRecord tampered{};
    EXPECT_EQ(reg2.LoadFromDisk("bracket_mig_v1", tampered), TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT);
}

TEST(SkillTemplateGateR3Test, PropertyFuzz10kAndTimingVerification) {
    const auto pkg = LoadTestPkg();
    std::array<double, 11> q_start{};
    for (std::size_t j = 0; j < pkg.kinematics.home_position.size() && j < 11u; ++j) q_start[j] = pkg.kinematics.home_position[j];
    ToolFrameSnapshot tool{"welding_torch", "base", pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad};
    std::array<double, 3> home_xyz{}, home_rpy{};
    ASSERT_TRUE(ComputeAuthoritativeTcpPose11(pkg, tool, q_start, home_xyz, home_rpy));
    const std::string h1 = ComputeSha256Hex("model_a", 7u), h2 = ComputeSha256Hex("model_b", 7u);
    const std::string sf_compact = MakeValidSkillFlowJson(home_xyz, home_rpy);
    const std::string sf_pretty = nlohmann::json::parse(sf_compact).dump(4);

    // Property: Canonical SHA-256 invariant to whitespace/order of JSON keys and perception hash list order
    std::string c1, s1, c2, s2;
    ASSERT_TRUE(CanonicalizeSkillFlowJson(sf_compact, c1, s1));
    ASSERT_TRUE(CanonicalizeSkillFlowJson(sf_pretty, c2, s2));
    EXPECT_EQ(s1, s2);
    auto m1 = MakeBaseManifest(sf_compact, h1); m1.skill_flow_canonical_sha256 = s1; m1.approved_perception_model_hashes = {h2, h1};
    auto m2 = MakeBaseManifest(sf_pretty, h1); m2.skill_flow_canonical_sha256 = s2; m2.approved_perception_model_hashes = {h1, h2};
    EXPECT_EQ(ComputeSkillTemplateSha256(m1), ComputeSkillTemplateSha256(m2));

    ApprovedSkillTemplateRegistry reg{};
    SkillTemplateRecord rec{}, frozen{};
    ASSERT_EQ(reg.RegisterDraft(m1, rec), TemplateGateStatus::OK);
    const std::array<double, 16> nom_wp{1, 0, 0, home_xyz[0], 0, 1, 0, home_xyz[1], 0, 0, 1, home_xyz[2], 0, 0, 0, 1};
    EnvelopeVerificationContext vctx{pkg, tool, q_start, nom_wp, true, 1.0, 1.0};
    EnvelopeVerificationReport vrep{};
    const auto t_env0 = std::chrono::steady_clock::now();
    ASSERT_EQ(reg.VerifyAndFreezeTemplate(m1.template_id, vctx, true, true, 1234, frozen, vrep), TemplateGateStatus::OK);
    const double env_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t_env0).count();
    std::cout << "[B22U2_TIMING] 65pt_envelope_ms=" << env_ms << "\n";
    EXPECT_LT(env_ms, 5000.0);

    // Fuzz >= 10,000 randomized manifest / context / envelope mutations (0 crash, 0 throw, 100% fail-closed)
    std::mt19937_64 rng(0xB22002ULL);
    const auto live_base = MakeLivePin(frozen.manifest, h1);
    for (int i = 0; i < 10500; ++i) {
        const uint64_t mode = rng() % 8u;
        if (mode == 0) {
            auto mut = frozen;
            mut.manifest.tcp_revision += 1u + (rng() % 5u);
            EXPECT_EQ(ApprovedSkillTemplateRegistry::VerifyRuntimeContext(mut, live_base), TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT);
        } else if (mode == 1) {
            auto pin = live_base;
            switch (rng() % 6u) {
                case 0: pin.tcp_revision += 1; break;
                case 1: pin.workpiece_frame_revision += 1; break;
                case 2: pin.sensor_calib_revision += 1; break;
                case 3: pin.workspace_zones_revision += 1; break;
                case 4: pin.payload_revision += 1; break;
                default: pin.payload_verified = false; break;
            }
            EXPECT_EQ(ApprovedSkillTemplateRegistry::VerifyRuntimeContext(frozen, pin), TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT);
        } else if (mode == 2) {
            auto mut = frozen;
            const std::size_t idx = static_cast<std::size_t>(rng() % mut.manifest.template_sha256.size());
            mut.manifest.template_sha256[idx] = (mut.manifest.template_sha256[idx] == 'a') ? 'b' : 'a';
            EXPECT_EQ(ApprovedSkillTemplateRegistry::VerifyRuntimeContext(mut, live_base), TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT);
        } else if (mode == 3) {
            AllowedPoseEnvelope env{}; AutonomyLimits lim{};
            env.dx_max_mm = (rng() % 2 == 0) ? -1.0 : std::numeric_limits<double>::quiet_NaN();
            EXPECT_FALSE(ValidateEnvelopeAndLimits(env, lim));
        } else if (mode == 4) {
            AllowedPoseEnvelope env{}; AutonomyLimits lim{};
            lim.max_autonomous_rework_passes = 2u + static_cast<uint32_t>(rng() % 10u);
            EXPECT_FALSE(ValidateEnvelopeAndLimits(env, lim));
        } else if (mode == 5) {
            AllowedPoseEnvelope env{}; AutonomyLimits lim{};
            lim.max_online_trim_ratio = 0.2001 + static_cast<double>(rng() % 100u) * 0.01;
            EXPECT_FALSE(ValidateEnvelopeAndLimits(env, lim));
        } else if (mode == 6) {
            auto mut = frozen; mut.status = SkillTemplateStatus::DRAFT_PROPOSAL;
            EXPECT_FALSE(CanExecuteTemplateInMode(mut, OperationMode::AUTO));
            EXPECT_EQ(ApprovedSkillTemplateRegistry::VerifyRuntimeContext(mut, live_base), TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT);
        } else {
            EXPECT_EQ(ApprovedSkillTemplateRegistry::VerifyRuntimeContext(frozen, live_base), TemplateGateStatus::OK);
        }
    }

    // Timing: VerifyRuntimeContext p50/p99 over 500 calls
    std::vector<double> ver_us(500);
    for (std::size_t i = 0; i < ver_us.size(); ++i) {
        const auto t0 = std::chrono::steady_clock::now();
        ASSERT_EQ(ApprovedSkillTemplateRegistry::VerifyRuntimeContext(frozen, live_base), TemplateGateStatus::OK);
        ver_us[i] = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();
    }
    std::sort(ver_us.begin(), ver_us.end());
    std::cout << "[B22U2_VERIFY_US] p50=" << ver_us[250] << " p99=" << ver_us[495] << "\n";
    EXPECT_LT(ver_us[495], 500.0);
}

TEST(SkillTemplateGateR3Test, RegressionEnumFailClosedRollbackIsrSweepAndNulRejection) {
    // C1a: Unknown/corrupted SkillTemplateStatus MUST fail-closed in all modes
    SkillTemplateRecord corrupt_rec{};
    corrupt_rec.status = static_cast<SkillTemplateStatus>(99);
    EXPECT_FALSE(CanExecuteTemplateInMode(corrupt_rec, OperationMode::MANUAL_T1));
    EXPECT_FALSE(CanExecuteTemplateInMode(corrupt_rec, OperationMode::AUTO));
    EXPECT_FALSE(CanExecuteTemplateInMode(corrupt_rec, OperationMode::EXT));

    // C1c: Embedded NUL byte rejected in CanonicalizeSkillFlowJson
    std::string nul_sf = "{\"schema_version\":\"skill-flow/1.0\",\"nodes\":[]}";
    nul_sf.push_back('\0');
    nul_sf += "tail";
    std::string c_out, s_out;
    EXPECT_FALSE(CanonicalizeSkillFlowJson(nul_sf, c_out, s_out));

    // C1b: Transactional RegisterDraft preserves prior frozen record on IO_ERROR
    const auto pkg = LoadTestPkg();
    std::array<double, 11> q_start{};
    for (std::size_t j = 0; j < pkg.kinematics.home_position.size() && j < 11u; ++j) q_start[j] = pkg.kinematics.home_position[j];
    ToolFrameSnapshot tool{"welding_torch", "base", pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad};
    std::array<double, 3> home_xyz{}, home_rpy{};
    ASSERT_TRUE(ComputeAuthoritativeTcpPose11(pkg, tool, q_start, home_xyz, home_rpy));
    const std::string model_sha = ComputeSha256Hex("vision_model_reg", 16u);
    const std::string sf_json = MakeValidSkillFlowJson(home_xyz, home_rpy);
    auto m = MakeBaseManifest(sf_json, model_sha);
    const auto scratch = std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) /
                         ("b22u2_reg_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    ApprovedSkillTemplateRegistry reg(scratch);
    SkillTemplateRecord draft{}, frozen{}, after{};
    ASSERT_EQ(reg.RegisterDraft(m, draft), TemplateGateStatus::OK);
    const std::array<double, 16> nom_wp{1, 0, 0, home_xyz[0], 0, 1, 0, home_xyz[1], 0, 0, 1, home_xyz[2], 0, 0, 0, 1};
    EnvelopeVerificationContext vctx{pkg, tool, q_start, nom_wp, true, 1.0, 1.0};
    EnvelopeVerificationReport vrep{};
    ASSERT_EQ(reg.VerifyAndFreezeTemplate(m.template_id, vctx, true, true, 2000, frozen, vrep), TemplateGateStatus::OK);
    // Lock the persisted template file via open ifstream so Windows atomic rename fails with IO_ERROR
    {
        std::ifstream lock_dst(scratch / "bracket_mig_v1.template.json", std::ios::binary);
        ASSERT_TRUE(lock_dst.is_open());
        auto m_new = m; m_new.tcp_revision += 1;
        SkillTemplateRecord tmp{};
        EXPECT_EQ(reg.RegisterDraft(m_new, tmp), TemplateGateStatus::IO_ERROR);
        ASSERT_EQ(reg.GetTemplate(m.template_id, after), TemplateGateStatus::OK);
        EXPECT_EQ(after.status, SkillTemplateStatus::APPROVED_FROZEN);
        EXPECT_EQ(after.manifest.template_sha256, frozen.manifest.template_sha256);
    }

    // MAJOR-9 regression: ConfigurePath (robot model switch) MUST clear cached records_ so templates never leak across models!
    reg.ConfigurePath(scratch / "other_robot_model");
    EXPECT_EQ(reg.GetTemplate(m.template_id, after), TemplateGateStatus::NOT_FOUND);
    EXPECT_TRUE(reg.ListTemplates().empty());

    // LoadFromDisk metadata validation: reject saved_revision==0, approved_ts_ms==0 on APPROVED_FROZEN, and approved_ts_ms > INT64_MAX
    {
        ApprovedSkillTemplateRegistry reg_chk(scratch);
        const auto fp = scratch / "bracket_mig_v1.template.json";
        std::string orig_txt;
        { std::ifstream in(fp, std::ios::binary); orig_txt.assign((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>()); }
        const auto orig_j = nlohmann::json::parse(orig_txt);
        auto check_bad = [&](const std::string& sub_id, nlohmann::json mod) {
            const auto d = scratch / sub_id;
            std::filesystem::create_directories(d);
            { std::ofstream out(d / "bracket_mig_v1.template.json", std::ios::binary | std::ios::trunc); out << mod.dump(2); }
            ApprovedSkillTemplateRegistry rtmp(d);
            SkillTemplateRecord out_r{};
            EXPECT_EQ(rtmp.LoadFromDisk("bracket_mig_v1", out_r), TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT) << sub_id;
        };
        { auto j = orig_j; j["saved_revision"] = 0; check_bad("bad_srev0", j); }
        { auto j = orig_j; j["approved_ts_ms"] = 0; check_bad("bad_ats0", j); }
        { auto j = orig_j; j["approved_ts_ms"] = 9223372036854775808ULL; check_bad("bad_ats_hi", j); }
        { auto j = orig_j; j["status"] = "DRAFT_PROPOSAL"; j["template_sha256"] = ""; j["approved_ts_ms"] = 12345; check_bad("bad_draft_ats", j); }
        { auto j = orig_j; j["status"] = "VERIFIED_OFFLINE"; j["template_sha256"] = ""; j["approved_ts_ms"] = 12345; check_bad("bad_ver_ats", j); }
        {
            auto j = orig_j; j["status"] = "DRAFT_PROPOSAL"; j["template_sha256"] = ""; j["approved_ts_ms"] = 0;
            const auto d = scratch / "ok_draft_ats0";
            std::filesystem::create_directories(d);
            { std::ofstream out(d / "bracket_mig_v1.template.json", std::ios::binary | std::ios::trunc); out << j.dump(2); }
            ApprovedSkillTemplateRegistry rtmp(d);
            SkillTemplateRecord out_r{};
            EXPECT_EQ(rtmp.LoadFromDisk("bracket_mig_v1", out_r), TemplateGateStatus::OK);
            EXPECT_EQ(out_r.status, SkillTemplateStatus::DRAFT_PROPOSAL);
            EXPECT_EQ(out_r.approved_ts_ms, 0);
        }
    }

    // C1c: ISR subroutine motion corner collision MUST be caught by VerifyTemplateEnvelopeOffline
    const std::string sf_isr = nlohmann::json{
        {"schema_version", "skill-flow/1.0"}, {"program_id", "sf_isr_chk"}, {"module_name", "ISR_CHK"},
        {"nodes", {
            {{"type", "lin"}, {"node_id", "n1"}, {"target_xyz_rpy_mm_rad", {home_xyz[0] + 5.0, home_xyz[1], home_xyz[2], home_rpy[0], home_rpy[1], home_rpy[2]}}, {"speed_mm_s", 100.0}}
        }},
        {"isr_subroutines", {
            {{"name", "ret_isr"}, {"nodes", {
                {{"type", "lin"}, {"node_id", "isr_n1"}, {"target_xyz_rpy_mm_rad", {home_xyz[0] + 18.0, home_xyz[1], home_xyz[2], home_rpy[0], home_rpy[1], home_rpy[2]}}, {"speed_mm_s", 100.0}}
            }}}
        }}}.dump();
    auto m_isr = MakeBaseManifest(sf_isr, model_sha);
    m_isr.template_id = "isr_corner_tpl";
    ValidatedSceneView isr_scene{};
    isr_scene.valid = true; isr_scene.ts_ns = 1000ULL; isr_scene.scene_revision = 1ULL;
    // Clear of main block (X+5) and nominal ISR (X+18, Y=0 -> +28mm > 26mm), collides with ISR +dy (+6mm -> +22mm < 26mm)!
    isr_scene.obstacles_base.push_back({"isr_corner_box", "keepout",
        {home_xyz[0] + 18.0, home_xyz[1] + 32.0, home_xyz[2]}, {4.0, 4.0, 4.0}, {1, 0, 0, 0, 1, 0, 0, 0, 1}});
    vctx.optional_scene = &isr_scene;
    vctx.now_ns = 1000ULL;
    EXPECT_EQ(VerifyTemplateEnvelopeOffline(vctx, m_isr, vrep), TemplateGateStatus::ENVELOPE_VERIFICATION_FAILED) << vrep.detail;
    EXPECT_TRUE(vrep.nominal_checked);
    EXPECT_EQ(vrep.failed_stage, BurstPreflightStage::P4_COLLISION);
    EXPECT_GE(vrep.failed_corner_index, 0);
}

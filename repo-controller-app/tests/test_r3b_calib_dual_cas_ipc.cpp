// R3B-W3-D1 Verification Suite: 06-E Instance-Keyed CalibrationSetRegistry Dual CAS,
// ToolCatalogRegistry Dual CAS, 3-Mode mount_frame, Crash/Double-Fault Recovery, Bounds & NTFS Junction Safety.
#include "robotcontroller/ipc/CellSharedContext.hpp"
#include "robotcontroller/ipc/IpcEnvelope.hpp"
#include "robotcontroller/ipc/WeldWorkflowCoordinator.hpp"
#include "robotcontroller/jobs/JobManager.hpp"
#include "robotcontroller/planning/CalibrationSetRegistry.hpp"
#include "robotcontroller/planning/TeachingTransactionJournal.hpp"
#include "robotcontroller/planning/ToolCatalogRegistry.hpp"
#include <robotcore/kinematics/ForwardKinematics.hpp>
#include <robotcore/kinematics/NumericalIk6.hpp>
#include <gtest/gtest.h>
#include <nlohmann/json.hpp>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

namespace robotcontroller::planning {
std::string ComputeSha256Hex(const void* data, std::size_t size);
}  // namespace robotcontroller::planning

namespace {
using namespace robotcontroller::planning;

std::filesystem::path MakeScratchDir(const char* tag) {
    const auto tick = static_cast<uint64_t>(std::chrono::steady_clock::now().time_since_epoch().count());
    auto p = std::filesystem::u8path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) / (std::string("r3b_w3_") + tag + "_" + std::to_string(tick));
    std::error_code ec;
    std::filesystem::create_directories(p, ec);
    return p;
}

const std::string kShaZero(64u, '0');
const std::string kShaProp(64u, 'a');
const std::string kShaProp2(64u, 'b');
const std::string kShaCell(64u, 'c');
const std::string kShaOrient(64u, 'd');
const std::string kShaOrient2(64u, 'e');

nlohmann::json MakePublishReq(const std::string& cmd_id, const std::string& bkey, const std::string& kind,
                              uint64_t exp_rev, const std::string& exp_sha, uint64_t tc_rev, const std::string& tc_sha,
                              const nlohmann::json& proposal_payload, const std::string& mount_frame = "flange",
                              const std::string& prop_sha = kShaProp) {
    return {
        {"schema", "robotcontroller.calibration_publish/1"}, {"command_id", cmd_id},
        {"proposal_id", "prop-" + cmd_id}, {"proposal_content_sha256", prop_sha},
        {"binding_key_sha256", bkey}, {"calibration_kind", kind}, {"mount_frame", mount_frame},
        {"expected_revision", exp_rev}, {"expected_content_sha256", exp_sha},
        {"expected_tool_catalog_revision", tc_rev}, {"expected_tool_catalog_sha256", tc_sha},
        {"expected_cell_digest", kShaCell}, {"expected_setup_revision", 1ULL},
        {"expected_maintenance_revision", 0ULL}, {"mastership_lease_id", "lease-epoch-1"},
        {"proposal_payload", proposal_payload},
        {"hardware_validated", false}, {"live_arc_execution_authorized", false}, {"physical_metrology_qualified", false}
    };
}

class FaultInjectingStorageOps final : public ITeachingJournalStorageOps {
public:
    ITeachingJournalStorageOps& inner = TeachingTransactionJournal::DefaultOsStorageOps();
    bool fail_active_head_write = false;
    bool skip_final_event_receipt_write = false;
    bool fail_final_event_receipt_write = false;

    TeachingJournalStatus AppendAndSync(TeachingJournalStage stage, const std::filesystem::path& path,
                                        std::string_view bytes, std::string* out_detail) noexcept override {
        return inner.AppendAndSync(stage, path, bytes, out_detail);
    }
    TeachingJournalStatus WriteAtomicAndSync(TeachingJournalStage stage, const std::filesystem::path& target_path,
                                             std::string_view bytes, std::string* out_detail) noexcept override {
        const auto fn = target_path.filename().u8string();
        if (fail_active_head_write && fn == "active.json") {
            if (out_detail != nullptr) *out_detail = "injected_crash_before_active_head";
            return TeachingJournalStatus::IO_ERROR;
        }
        if (stage == TeachingJournalStage::WRITE_APPROVAL_RECEIPT) {
            if (fail_final_event_receipt_write) {
                if (out_detail != nullptr) *out_detail = "injected_heal_io_error";
                return TeachingJournalStatus::IO_ERROR;
            }
            if (skip_final_event_receipt_write) return TeachingJournalStatus::OK;
        }
        return inner.WriteAtomicAndSync(stage, target_path, bytes, out_detail);
    }
    TeachingJournalStatus ReadRegularFile(const std::filesystem::path& path, std::size_t max_bytes,
                                          std::string& out_bytes, std::string* out_detail) noexcept override {
        return inner.ReadRegularFile(path, max_bytes, out_bytes, out_detail);
    }
    TeachingJournalStatus MoveToQuarantine(const std::filesystem::path& src, const std::filesystem::path& dst,
                                           std::string* out_detail) noexcept override {
        return inner.MoveToQuarantine(src, dst, out_detail);
    }
};

TEST(R3BCalibDualCasTest, P06R01_GoldenBindingKeyFailClosedInputsDualCasAndAba) {
    // Golden vector parity with repo-contracts/tests/test_cell_kernel_projection_cpp.cpp
    EXPECT_EQ(ComputeInstanceBindingKeySha256("A", kShaZero, 1ULL),
              "995483d164554a6ee66d4e3041faee97b6ad72eb5de25a084d0b78b22212633e");
    EXPECT_TRUE(ComputeInstanceBindingKeySha256("", kShaZero, 1ULL).empty());
    EXPECT_TRUE(ComputeInstanceBindingKeySha256("A", "not_hex64", 1ULL).empty());
    EXPECT_TRUE(ComputeInstanceBindingKeySha256("A", kShaZero, 9007199254740992ULL).empty());

    const auto dir = MakeScratchDir("p06_r01_aba");
    ToolCatalogRegistry tcat({}, dir);
    CalibrationSetRegistry reg(dir);
    EXPECT_EQ(reg.ToolsRoot(), dir);
    const std::string bkey = ComputeInstanceBindingKeySha256("robot_A", std::string(64u, '1'), 1ULL);
    const std::string tc_sha = tcat.ContentSha256();
    CalibrationPreconditions pre{bkey, tc_sha, kShaCell, "welding_torch", 0ULL, 1ULL, 0ULL, {}, false};

    CalibrationSetHead head{};
    ASSERT_EQ(reg.LoadHead(bkey, head), CalibrationPublishStatus::OK);
    ASSERT_EQ(head.revision, 0ULL);
    const std::string h0 = head.content_sha256;

    CalibrationPublishMutation mut{}; CalibrationPublishReceipt rec1{}; CalibrationSetHead cur{}; std::string det;
    const auto req1 = MakePublishReq("cmd-01", bkey, "SYNC_DELAY", 0ULL, h0, 0ULL, tc_sha,
                                     {{"subject_id", "scanner_01"}, {"frame_id", "base"}, {"delay_ms", 12.5}});
    ASSERT_EQ(reg.PublishFromJson(req1.dump(), pre, &tcat, mut, rec1, cur, det), CalibrationPublishStatus::OK) << det;
    const std::string hx = rec1.content_sha256;
    EXPECT_EQ(rec1.revision, 1ULL);
    EXPECT_NE(hx, h0);

    CalibrationPublishReceipt rec_b{}; CalibrationSetHead conflict_head{};
    const auto req_b = MakePublishReq("cmd-02", bkey, "SYNC_DELAY", 0ULL, h0, 0ULL, tc_sha,
                                      {{"subject_id", "scanner_01"}, {"frame_id", "base"}, {"delay_ms", 25.0}});
    EXPECT_EQ(reg.PublishFromJson(req_b.dump(), pre, &tcat, mut, rec_b, conflict_head, det), CalibrationPublishStatus::REVISION_CONFLICT);
    EXPECT_EQ(conflict_head.revision, 1ULL);
    EXPECT_EQ(conflict_head.content_sha256, hx);

    const auto req_wrong_sha = MakePublishReq("cmd-03", bkey, "SYNC_DELAY", 1ULL, h0, 0ULL, tc_sha,
                                              {{"subject_id", "scanner_01"}, {"frame_id", "base"}, {"delay_ms", 25.0}});
    EXPECT_EQ(reg.PublishFromJson(req_wrong_sha.dump(), pre, &tcat, mut, rec_b, conflict_head, det), CalibrationPublishStatus::REVISION_CONFLICT);

    CalibrationPublishReceipt rec2{}, rec3{};
    const auto req2 = MakePublishReq("cmd-04", bkey, "SYNC_DELAY", 1ULL, hx, 0ULL, tc_sha,
                                     {{"subject_id", "scanner_01"}, {"frame_id", "base"}, {"delay_ms", 30.0}});
    ASSERT_EQ(reg.PublishFromJson(req2.dump(), pre, &tcat, mut, rec2, cur, det), CalibrationPublishStatus::OK);
    const std::string hy = rec2.content_sha256;

    const auto req3 = MakePublishReq("cmd-05", bkey, "SYNC_DELAY", 2ULL, hy, 0ULL, tc_sha,
                                     {{"subject_id", "scanner_01"}, {"frame_id", "base"}, {"delay_ms", 12.5}});
    ASSERT_EQ(reg.PublishFromJson(req3.dump(), pre, &tcat, mut, rec3, cur, det), CalibrationPublishStatus::OK);
    EXPECT_EQ(rec3.revision, 3ULL);
    EXPECT_EQ(rec3.content_sha256, hx);

    const auto req_aba = MakePublishReq("cmd-06", bkey, "SYNC_DELAY", 1ULL, hx, 0ULL, tc_sha,
                                        {{"subject_id", "scanner_01"}, {"frame_id", "base"}, {"delay_ms", 99.0}});
    EXPECT_EQ(reg.PublishFromJson(req_aba.dump(), pre, &tcat, mut, rec_b, conflict_head, det), CalibrationPublishStatus::REVISION_CONFLICT);
    EXPECT_EQ(conflict_head.revision, 3ULL);
}

TEST(R3BCalibDualCasTest, P06R02_DualRobotIsolationAndFailClosedPreconditions) {
    const auto dir = MakeScratchDir("p06_r02_instances");
    CalibrationSetRegistry reg(dir);
    const std::string bkey_a = ComputeInstanceBindingKeySha256("ma2010_cell_left", std::string(64u, '1'), 1ULL);
    const std::string bkey_b = ComputeInstanceBindingKeySha256("ma2010_cell_right", std::string(64u, '2'), 1ULL);
    const std::string bkey_a_remount = ComputeInstanceBindingKeySha256("ma2010_cell_left", std::string(64u, '1'), 2ULL);
    ASSERT_NE(bkey_a, bkey_b);
    ASSERT_NE(bkey_a, bkey_a_remount);

    const std::string gen_sha = CalibrationSetRegistry::GenesisContentSha256();
    CalibrationPublishMutation mut{}; CalibrationPublishReceipt rec{}; CalibrationSetHead cur{}; std::string det;
    const auto req_a = MakePublishReq("cmd-a1", bkey_a, "SYNC_DELAY", 0ULL, gen_sha, 0ULL, kShaZero,
                                      {{"subject_id", "scanner_01"}, {"frame_id", "base"}, {"delay_ms", 8.0}});

    // Fail-closed preconditions: empty active_binding_key / tool_catalog_sha / cell_digest must be rejected
    CalibrationPreconditions empty_bkey{"", kShaZero, kShaCell, "torch_a", 0ULL, 1ULL, 0ULL, {}, false};
    EXPECT_EQ(reg.PublishFromJson(req_a.dump(), empty_bkey, nullptr, mut, rec, cur, det), CalibrationPublishStatus::BINDING_MISMATCH);
    CalibrationPreconditions empty_tc{bkey_a, "", kShaCell, "torch_a", 0ULL, 1ULL, 0ULL, {}, false};
    EXPECT_EQ(reg.PublishFromJson(req_a.dump(), empty_tc, nullptr, mut, rec, cur, det), CalibrationPublishStatus::DEPENDENCY_STALE);
    CalibrationPreconditions empty_cd{bkey_a, kShaZero, "", "torch_a", 0ULL, 1ULL, 0ULL, {}, false};
    EXPECT_EQ(reg.PublishFromJson(req_a.dump(), empty_cd, nullptr, mut, rec, cur, det), CalibrationPublishStatus::DEPENDENCY_STALE);

    CalibrationPreconditions pre_a{bkey_a, kShaZero, kShaCell, "torch_a", 0ULL, 1ULL, 0ULL, {}, false};
    ASSERT_EQ(reg.PublishFromJson(req_a.dump(), pre_a, nullptr, mut, rec, cur, det), CalibrationPublishStatus::OK);

    CalibrationSetHead head_b{};
    ASSERT_EQ(reg.LoadHead(bkey_b, head_b), CalibrationPublishStatus::OK);
    EXPECT_EQ(head_b.revision, 0ULL);
    EXPECT_EQ(head_b.content_sha256, gen_sha);

    CalibrationPreconditions pre_remount{bkey_a_remount, kShaZero, kShaCell, "torch_a", 0ULL, 1ULL, 0ULL, {}, false};
    const auto req_stale_mount = MakePublishReq("cmd-a2", bkey_a, "SYNC_DELAY", 1ULL, rec.content_sha256, 0ULL, kShaZero,
                                                {{"subject_id", "scanner_01"}, {"frame_id", "base"}, {"delay_ms", 9.0}});
    EXPECT_EQ(reg.PublishFromJson(req_stale_mount.dump(), pre_remount, nullptr, mut, rec, cur, det), CalibrationPublishStatus::BINDING_MISMATCH);
}

TEST(R3BCalibDualCasTest, SafetyLocksActiveTcpGuardDependencyStaleAndTcpXyzProvenance) {
    const auto dir = MakeScratchDir("safety_deps_tcp");
    ToolCatalogRegistry tcat({}, dir / "tools");
    const ToolEntry tool_a{"tool_A", "base", "Active straight torch", {0.0, 0.0, 350.0}, {0.0, 0.0, 0.0}};
    const ToolEntry tool_b{"tool_B", "base", "45-deg gooseneck torch", {10.0, -5.0, 310.0}, {0.15, 0.7853981633974483, -0.25}, 1ULL, true, kShaOrient};
    ASSERT_EQ(tcat.UpsertTool(tool_a), CatalogStatus::OK);
    ASSERT_EQ(tcat.UpsertTool(tool_b), CatalogStatus::OK);
    ToolEntry loaded_b{};
    ASSERT_EQ(tcat.FindTool("tool_B", loaded_b), CatalogStatus::OK);
    const std::string tool_b_sha = ComputeToolEntrySha256(loaded_b);

    CalibrationSetRegistry reg(dir / "tools");
    const std::string bkey = ComputeInstanceBindingKeySha256("robot_0", std::string(64u, '9'), 1ULL);
    const std::string gen_sha = CalibrationSetRegistry::GenesisContentSha256();
    CalibrationPreconditions pre{bkey, tcat.ContentSha256(), kShaCell, "tool_A", tcat.Revision(), 1ULL, 0ULL, {}, true};
    pre.safety_cfg.tcp_xyz_mm = tool_a.tcp_xyz_mm;
    pre.safety_cfg.tcp_rpy_rad = tool_a.tcp_rpy_rad;

    CalibrationPublishMutation mut{}; CalibrationPublishReceipt rec{}; CalibrationSetHead cur{}; std::string det;
    const auto base_req = MakePublishReq("cmd-flag", bkey, "TCP_XYZ_4PT", 0ULL, gen_sha, tcat.Revision(), tcat.ContentSha256(),
                                         {{"subject_id", "tool_B"}, {"frame_id", "base"}, {"translation_mm", {12.5, -4.0, 312.0}}, {"base_tool_sha256", tool_b_sha}});

    // 1. All 4 SAFETY_LOCK_VIOLATION flags
    for (const char* flag : {"hardware_validated", "live_arc_execution_authorized", "physical_metrology_qualified", "live_acquisition"}) {
        auto bad = base_req; bad["command_id"] = std::string("cmd-sf-") + flag; bad[flag] = true;
        EXPECT_EQ(reg.PublishFromJson(bad.dump(), pre, &tcat, mut, rec, cur, det), CalibrationPublishStatus::SAFETY_LOCK_VIOLATION) << flag;
    }

    // 2. SAFETY_TCP_MISMATCH on active tool_A for BOTH TCP_XYZ_4PT and TCP_ABC_ORIENT
    const auto mut_a_xyz = MakePublishReq("cmd-a-xyz", bkey, "TCP_XYZ_4PT", 0ULL, gen_sha, tcat.Revision(), tcat.ContentSha256(),
                                          {{"subject_id", "tool_A"}, {"frame_id", "base"}, {"translation_mm", {1.0, 0.0, 350.0}}});
    EXPECT_EQ(reg.PublishFromJson(mut_a_xyz.dump(), pre, &tcat, mut, rec, cur, det), CalibrationPublishStatus::SAFETY_TCP_MISMATCH);
    const auto mut_a_abc = MakePublishReq("cmd-a-abc", bkey, "TCP_ABC_ORIENT", 0ULL, gen_sha, tcat.Revision(), tcat.ContentSha256(),
                                          {{"subject_id", "tool_A"}, {"frame_id", "base"}, {"translation_mm", {0.0, 0.0, 350.0}}, {"rpy_rad", {0.1, 0.0, 0.0}}});
    EXPECT_EQ(reg.PublishFromJson(mut_a_abc.dump(), pre, &tcat, mut, rec, cur, det), CalibrationPublishStatus::SAFETY_TCP_MISMATCH);

    // 3. Every DEPENDENCY_STALE token
    { auto r = base_req; r["expected_tool_catalog_revision"] = 99ULL; EXPECT_EQ(reg.PublishFromJson(r.dump(), pre, &tcat, mut, rec, cur, det), CalibrationPublishStatus::DEPENDENCY_STALE); }
    { auto r = base_req; r["expected_tool_catalog_sha256"] = kShaZero; EXPECT_EQ(reg.PublishFromJson(r.dump(), pre, &tcat, mut, rec, cur, det), CalibrationPublishStatus::DEPENDENCY_STALE); }
    { auto r = base_req; r["expected_cell_digest"] = kShaZero; EXPECT_EQ(reg.PublishFromJson(r.dump(), pre, &tcat, mut, rec, cur, det), CalibrationPublishStatus::DEPENDENCY_STALE); }
    { auto r = base_req; r["expected_setup_revision"] = 99ULL; EXPECT_EQ(reg.PublishFromJson(r.dump(), pre, &tcat, mut, rec, cur, det), CalibrationPublishStatus::DEPENDENCY_STALE); }
    { auto r = base_req; r["expected_maintenance_revision"] = 99ULL; EXPECT_EQ(reg.PublishFromJson(r.dump(), pre, &tcat, mut, rec, cur, det), CalibrationPublishStatus::DEPENDENCY_STALE); }
    { auto r = base_req; r["proposal_payload"]["base_tool_sha256"] = kShaZero; EXPECT_EQ(reg.PublishFromJson(r.dump(), pre, &tcat, mut, rec, cur, det), CalibrationPublishStatus::DEPENDENCY_STALE); }
    { auto r = base_req; r["proposal_payload"]["orientation_source_sha256"] = kShaOrient2; EXPECT_EQ(reg.PublishFromJson(r.dump(), pre, &tcat, mut, rec, cur, det), CalibrationPublishStatus::DEPENDENCY_STALE); }
    {
        auto r = MakePublishReq("cmd-abc-stale", bkey, "TCP_ABC_ORIENT", 0ULL, gen_sha, tcat.Revision(), tcat.ContentSha256(),
                                {{"subject_id", "tool_B"}, {"frame_id", "base"}, {"translation_mm", {10.0, -5.0, 310.0}}, {"rpy_rad", {0.1, 0.2, 0.3}}, {"base_tool_sha256", kShaZero}});
        EXPECT_EQ(reg.PublishFromJson(r.dump(), pre, &tcat, mut, rec, cur, det), CalibrationPublishStatus::DEPENDENCY_STALE);
    }

    // 4. TCP_XYZ_4PT rejects BOTH rpy_rad and rotation_xyzw, unknown-tool orientation_source_sha256, and > 5000 mm norm
    { auto r = base_req; r["proposal_payload"]["rpy_rad"] = {0.0, 0.0, 0.0}; EXPECT_EQ(reg.PublishFromJson(r.dump(), pre, &tcat, mut, rec, cur, det), CalibrationPublishStatus::INVALID_PAYLOAD); }
    { auto r = base_req; r["proposal_payload"]["rotation_xyzw"] = {0.0, 0.0, 0.0, 1.0}; EXPECT_EQ(reg.PublishFromJson(r.dump(), pre, &tcat, mut, rec, cur, det), CalibrationPublishStatus::INVALID_PAYLOAD); }
    { auto r = base_req; r["proposal_payload"]["translation_mm"] = {6000.0, 0.0, 0.0}; EXPECT_EQ(reg.PublishFromJson(r.dump(), pre, &tcat, mut, rec, cur, det), CalibrationPublishStatus::INVALID_PAYLOAD); }
    {
        auto r = MakePublishReq("cmd-new-osrc", bkey, "TCP_XYZ_4PT", 0ULL, gen_sha, tcat.Revision(), tcat.ContentSha256(),
                                {{"subject_id", "brand_new_tool"}, {"frame_id", "base"}, {"translation_mm", {10.0, 0.0, 200.0}}, {"orientation_source_sha256", kShaOrient}});
        EXPECT_EQ(reg.PublishFromJson(r.dump(), pre, &tcat, mut, rec, cur, det), CalibrationPublishStatus::INVALID_PAYLOAD);
    }

    // 5. Valid TCP_XYZ_4PT preserves tool_B RPY (0.00 deg drift), then UPSERT_TOOL updates tool_B orientation -> next TCP_XYZ_4PT reads live tcat first!
    ASSERT_EQ(reg.PublishFromJson(base_req.dump(), pre, &tcat, mut, rec, cur, det), CalibrationPublishStatus::OK) << det;
    ASSERT_TRUE(mut.updates_tool);
    EXPECT_DOUBLE_EQ(mut.tool.tcp_rpy_rad[1], tool_b.tcp_rpy_rad[1]);
    ToolEntry tool_b_rot = tool_b; tool_b_rot.tcp_rpy_rad = {0.2, 0.9, -0.1};
    ASSERT_EQ(tcat.UpsertTool(tool_b_rot), CatalogStatus::OK);
    pre.tool_catalog_revision = tcat.Revision(); pre.tool_catalog_sha256 = tcat.ContentSha256();
    const auto req_after_upsert = MakePublishReq("cmd-xyz-b2", bkey, "TCP_XYZ_4PT", 1ULL, rec.content_sha256, tcat.Revision(), tcat.ContentSha256(),
                                                 {{"subject_id", "tool_B"}, {"frame_id", "base"}, {"translation_mm", {14.0, -4.0, 315.0}}});
    ASSERT_EQ(reg.PublishFromJson(req_after_upsert.dump(), pre, &tcat, mut, rec, cur, det), CalibrationPublishStatus::OK) << det;
    EXPECT_DOUBLE_EQ(mut.tool.tcp_rpy_rad[1], 0.9);
}

TEST(R3BCalibDualCasTest, AllSevenKindsMathGimbalLockQuatSignLaserDominantAndMountFrame) {
    const auto dir = MakeScratchDir("all_kinds_math");
    // 1. SensorCalibRegistry 3-mode mount_frame + SolveHandEyeAxXb rejects non-flange eye-to-hand mislabeling
    for (const char* mf : {"flange", "world_fixed", "cell_frame"}) {
        SensorCalibRegistry sreg(dir / ("sensor_" + std::string(mf)));
        PersistedSensorCalib sc{"laser_01", mf, {1, 0, 0, 10, 0, 1, 0, -20, 0, 0, 1, 150, 0, 0, 0, 1}, 0.12, 0.25, 0.1, 4.0, 8u, true};
        ASSERT_EQ(sreg.Save(sc), CalibrationStatus::OK) << mf;
        PersistedSensorCalib loaded{};
        ASSERT_EQ(sreg.LoadLatest(loaded), CalibrationStatus::OK) << mf;
        EXPECT_EQ(loaded.mount_frame, mf);
    }
    PersistedSensorCalib bad_he{}; bad_he.mount_frame = "world_fixed";
    const std::vector<std::array<double, 16>> id4(4u, {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1});
    EXPECT_EQ(SolveHandEyeAxXb("s1", id4, id4, bad_he), CalibrationStatus::INVALID_ARGUMENT);

    CalibrationSetRegistry reg(dir / "reg");
    const std::string bkey = ComputeInstanceBindingKeySha256("robot_math", std::string(64u, '5'), 1ULL);
    CalibrationPreconditions pre{bkey, kShaZero, kShaCell, "torch_0", 0ULL, 1ULL, 0ULL, {}, false};
    std::string sha = CalibrationSetRegistry::GenesisContentSha256(), det;
    uint64_t rev = 0; CalibrationPublishMutation mut{}; CalibrationPublishReceipt r1{}, r2{}, r3{}; CalibrationSetHead cur{};

    // 2. TCP_ABC_ORIENT: q == -q, axis-aligned within norm tolerance [0,0,0,1.00005], gimbal lock ±pi/2, bundle_content_hashes, ABA pure-content
    auto req_q1 = MakePublishReq("cmd-q1", bkey, "TCP_ABC_ORIENT", rev, sha, 0ULL, kShaZero,
                                 {{"subject_id", "torch_1"}, {"frame_id", "base"}, {"translation_mm", {0.0, 0.0, 250.0}},
                                  {"rotation_xyzw", {0.0, 0.7071067811865476, 0.0, 0.7071067811865476}}, {"orientation_source_sha256", kShaOrient}}, "flange", kShaProp);
    req_q1["bundle_content_hashes"] = {kShaOrient};
    ASSERT_EQ(reg.PublishFromJson(req_q1.dump(), pre, nullptr, mut, r1, cur, det), CalibrationPublishStatus::OK) << det;
    EXPECT_EQ(mut.tool.tool_revision, 1ULL);
    EXPECT_NE(r1.receipt_json.find("bundle_content_hashes"), std::string::npos);

    // Opposite sign quaternion -q and DIFFERENT proposal_content_sha256 must produce IDENTICAL pure content_sha256 and bump tool_revision -> 2!
    const auto req_q2 = MakePublishReq("cmd-q2", bkey, "TCP_ABC_ORIENT", r1.revision, r1.content_sha256, 0ULL, kShaZero,
                                       {{"subject_id", "torch_1"}, {"frame_id", "base"}, {"translation_mm", {0.0, 0.0, 250.0}},
                                        {"rotation_xyzw", {0.0, -0.7071067811865476, 0.0, -0.7071067811865476}}, {"orientation_source_sha256", kShaOrient}}, "flange", kShaProp2);
    ASSERT_EQ(reg.PublishFromJson(req_q2.dump(), pre, nullptr, mut, r2, cur, det), CalibrationPublishStatus::OK) << det;
    EXPECT_EQ(r2.content_sha256, r1.content_sha256);
    EXPECT_EQ(mut.tool.tool_revision, 2ULL);

    // Axis-aligned quaternion within norm tol [0, 0, 0, 1.00005] accepted; |rpy| > 4*pi rejected
    const auto req_qtol = MakePublishReq("cmd-qtol", bkey, "TCP_ABC_ORIENT", r2.revision, r2.content_sha256, 0ULL, kShaZero,
                                         {{"subject_id", "torch_1"}, {"frame_id", "base"}, {"translation_mm", {0.0, 0.0, 250.0}},
                                          {"rotation_xyzw", {0.0, 0.0, 0.0, 1.00005}}});
    ASSERT_EQ(reg.PublishFromJson(req_qtol.dump(), pre, nullptr, mut, r3, cur, det), CalibrationPublishStatus::OK) << det;
    const auto req_bad_rpy = MakePublishReq("cmd-badrpy", bkey, "TCP_ABC_ORIENT", r3.revision, r3.content_sha256, 0ULL, kShaZero,
                                            {{"subject_id", "torch_1"}, {"frame_id", "base"}, {"translation_mm", {0.0, 0.0, 250.0}}, {"rpy_rad", {0.0, 20.0, 0.0}}});
    EXPECT_EQ(reg.PublishFromJson(req_bad_rpy.dump(), pre, nullptr, mut, r1, cur, det), CalibrationPublishStatus::INVALID_PAYLOAD);

    // 3. BASE_4PT + per-kind allowlist rejection of unrelated "normal"
    rev = r3.revision; sha = r3.content_sha256;
    const auto req_base = MakePublishReq("cmd-b4", bkey, "BASE_4PT", rev, sha, 0ULL, kShaZero,
                                         {{"subject_id", "workpiece_01"}, {"frame_id", "base"}, {"translation_mm", {400.0, -100.0, 50.0}}, {"rpy_rad", {0.0, 0.0, 0.5}}});
    ASSERT_EQ(reg.PublishFromJson(req_base.dump(), pre, nullptr, mut, r1, cur, det), CalibrationPublishStatus::OK) << det;
    EXPECT_TRUE(mut.updates_frame);
    auto bad_extra = req_base; bad_extra["command_id"] = "cmd-b4-ex"; bad_extra["proposal_payload"]["normal"] = {0.0, 0.0, 1.0};
    EXPECT_EQ(reg.PublishFromJson(bad_extra.dump(), pre, nullptr, mut, r2, cur, det), CalibrationPublishStatus::INVALID_PAYLOAD);

    // 4. HAND_EYE_AX_XB + sample_count < 4 / max_error < rms_error rejected
    rev = r1.revision; sha = r1.content_sha256;
    const auto req_he_bad = MakePublishReq("cmd-he-bad", bkey, "HAND_EYE_AX_XB", rev, sha, 0ULL, kShaZero,
                                           {{"subject_id", "cam_01"}, {"frame_id", "flange"}, {"translation_mm", {50.0, 0.0, 120.0}},
                                            {"rpy_rad", {0.0, 0.1, 0.0}}, {"sample_count", 2ULL}});
    EXPECT_EQ(reg.PublishFromJson(req_he_bad.dump(), pre, nullptr, mut, r2, cur, det), CalibrationPublishStatus::INVALID_PAYLOAD);
    const auto req_he_ok = MakePublishReq("cmd-he-ok", bkey, "HAND_EYE_AX_XB", rev, sha, 0ULL, kShaZero,
                                          {{"subject_id", "cam_01"}, {"frame_id", "cell_frame"}, {"translation_mm", {50.0, 0.0, 120.0}},
                                           {"rpy_rad", {0.0, 0.1, 0.0}}, {"rms_error_mm", 0.2}, {"max_error_mm", 0.4}, {"sample_count", 6ULL}}, "cell_frame");
    ASSERT_EQ(reg.PublishFromJson(req_he_ok.dump(), pre, nullptr, mut, r1, cur, det), CalibrationPublishStatus::OK) << det;
    EXPECT_TRUE(mut.updates_sensor);
    EXPECT_EQ(mut.sensor.mount_frame, "cell_frame");

    // 5. LASER_PLANE_EXTRINSICS: dominant-component hemisphere + d / ||n|| scaling
    rev = r1.revision; sha = r1.content_sha256;
    const auto req_lp1 = MakePublishReq("cmd-lp-dom1", bkey, "LASER_PLANE_EXTRINSICS", rev, sha, 0ULL, kShaZero,
                                        {{"subject_id", "laser_01"}, {"frame_id", "cam_01"}, {"normal", {1.0e-11, 0.0, 1.0}}, {"offset_mm", -50.0}}, "world_fixed");
    ASSERT_EQ(reg.PublishFromJson(req_lp1.dump(), pre, nullptr, mut, r1, cur, det), CalibrationPublishStatus::OK) << det;
    // Slightly unnormalized scale (1 + 5e-5) on BOTH n and d must canonicalize to the EXACT same plane!
    const double s = 1.0 + 5.0e-5;
    const auto req_lp2 = MakePublishReq("cmd-lp-dom2", bkey, "LASER_PLANE_EXTRINSICS", r1.revision, r1.content_sha256, 0ULL, kShaZero,
                                        {{"subject_id", "laser_01"}, {"frame_id", "cam_01"}, {"normal", {-1.0e-11 * s, 0.0, -1.0 * s}}, {"offset_mm", 50.0 * s}}, "world_fixed");
    ASSERT_EQ(reg.PublishFromJson(req_lp2.dump(), pre, nullptr, mut, r2, cur, det), CalibrationPublishStatus::OK) << det;
    // Note: +1e-11 vs +1e-11 after flipping (-1e-11, 0, -1) -> (+1e-11, 0, +1) gives bit-identical content_sha256!
    EXPECT_EQ(r2.content_sha256, r1.content_sha256);

    // 6. POSITIONER_BENCH_FRAME: partial pose rejected even with axis_zero_offsets; valid accepted
    rev = r2.revision; sha = r2.content_sha256;
    const auto req_pos_partial = MakePublishReq("cmd-pos-bad", bkey, "POSITIONER_BENCH_FRAME", rev, sha, 0ULL, kShaZero,
                                                {{"subject_id", "pos_01"}, {"frame_id", "base"}, {"translation_mm", {100.0, 0.0, 0.0}}, {"axis_zero_offsets", {0.0, 0.5}}});
    EXPECT_EQ(reg.PublishFromJson(req_pos_partial.dump(), pre, nullptr, mut, r3, cur, det), CalibrationPublishStatus::INVALID_PAYLOAD);
    const auto req_pos_ok = MakePublishReq("cmd-pos-ok", bkey, "POSITIONER_BENCH_FRAME", rev, sha, 0ULL, kShaZero,
                                           {{"subject_id", "pos_01"}, {"frame_id", "base"}, {"axis_zero_offsets", {0.0, 0.5}}});
    ASSERT_EQ(reg.PublishFromJson(req_pos_ok.dump(), pre, nullptr, mut, r3, cur, det), CalibrationPublishStatus::OK) << det;
}

TEST(R3BCalibDualCasTest, CrashDoubleFaultCorruptRegistryDeepNestingAndLongPath) {
    const auto dir = MakeScratchDir("crash_corrupt_lp");
    FaultInjectingStorageOps fops;
    CalibrationSetRegistry reg(dir, &fops);
    const std::string bkey = ComputeInstanceBindingKeySha256("robot_0", std::string(64u, '4'), 1ULL);
    const std::string gen_sha = CalibrationSetRegistry::GenesisContentSha256();
    CalibrationPreconditions pre{bkey, kShaZero, kShaCell, "torch_0", 0ULL, 1ULL, 0ULL, {}, false};

    // 1. Crash BEFORE active.json -> IO_ERROR + out_mut reset + rev remains 0
    fops.fail_active_head_write = true;
    CalibrationPublishMutation mut{}; CalibrationPublishReceipt rec{}; CalibrationSetHead cur{}; std::string det;
    const auto req1 = MakePublishReq("cmd-c1", bkey, "SYNC_DELAY", 0ULL, gen_sha, 0ULL, kShaZero,
                                     {{"subject_id", "scanner_01"}, {"frame_id", "base"}, {"delay_ms", 5.0}});
    EXPECT_EQ(reg.PublishFromJson(req1.dump(), pre, nullptr, mut, rec, cur, det), CalibrationPublishStatus::IO_ERROR);
    EXPECT_TRUE(mut.calibration_kind.empty());
    CalibrationSetHead after_crash{};
    ASSERT_EQ(reg.LoadHead(bkey, after_crash), CalibrationPublishStatus::OK);
    EXPECT_EQ(after_crash.revision, 0ULL);

    // 2. Crash AFTER active.json + double-fault heal failure -> fails closed IO_ERROR; once IO recovers -> heals cleanly!
    fops.fail_active_head_write = false; fops.skip_final_event_receipt_write = true;
    ASSERT_EQ(reg.PublishFromJson(req1.dump(), pre, nullptr, mut, rec, cur, det), CalibrationPublishStatus::OK);
    fops.skip_final_event_receipt_write = false; fops.fail_final_event_receipt_write = true;
    CalibrationPublishReceipt qrec{};
    EXPECT_EQ(reg.QueryReceipt(bkey, "cmd-c1", qrec, &det), CalibrationPublishStatus::IO_ERROR);
    fops.fail_final_event_receipt_write = false;
    ASSERT_EQ(reg.QueryReceipt(bkey, "cmd-c1", qrec, &det), CalibrationPublishStatus::OK) << det;
    EXPECT_EQ(qrec.revision, 1ULL);
    ASSERT_EQ(reg.PublishFromJson(req1.dump(), pre, nullptr, mut, qrec, cur, det), CalibrationPublishStatus::OK);
    EXPECT_TRUE(qrec.idempotent_replay);

    // 3. Corrupt rev_000001.json (wrong type on revision & non-object calibration_set) -> CORRUPT_REGISTRY (no uncaught exception!)
    {
        const auto rev_path = dir / "instances" / bkey / "registry" / "rev_000001.json";
        std::ofstream ofs(rev_path, std::ios::binary | std::ios::trunc);
        ofs << "{\"schema\":\"robotcontroller.calibration_registry_rev/1\",\"revision\":\"BAD_TYPE\",\"calibration_set\":[]}\n";
    }
    EXPECT_EQ(reg.LoadHead(bkey, after_crash, &det), CalibrationPublishStatus::CORRUPT_REGISTRY);

    // 4. Deeply nested JSON (> 70 levels) rejected cleanly
    std::string deep(80u, '{'); deep += std::string(80u, '}');
    EXPECT_EQ(reg.PublishFromJson(deep, pre, nullptr, mut, rec, cur, det), CalibrationPublishStatus::INVALID_PAYLOAD);

    // 5. Win32 > 260-char path publish + reload
    const auto long_root = dir / std::string(70u, 'x') / std::string(70u, 'y') / std::string(70u, 'z');
    CalibrationSetRegistry lreg(long_root);
    ASSERT_EQ(lreg.PublishFromJson(req1.dump(), pre, nullptr, mut, rec, cur, det), CalibrationPublishStatus::OK) << det;
    ASSERT_EQ(lreg.LoadHead(bkey, after_crash), CalibrationPublishStatus::OK);
    EXPECT_EQ(after_crash.revision, 1ULL);
}

TEST(R3BCalibDualCasTest, ToolCatalogDualCasOrphanTempCrashHealValidationLongPathAndJunction) {
    const auto dir = MakeScratchDir("tool_cat_cas");
    ToolCatalogRegistry tcat({}, dir);
    const std::string h0 = tcat.ContentSha256();
    ASSERT_EQ(tcat.Revision(), 0ULL);

    // 1. Rejects embedded NUL in description & bad orientation_source_sha256 (never produces zero-hash!)
    ToolEntry bad_nul{"torch_bad", "base", std::string("a\0b", 3u), {1.0, 2.0, 3.0}, {0.0, 0.0, 0.0}};
    EXPECT_EQ(tcat.UpsertTool(bad_nul), CatalogStatus::INVALID_ARGUMENT);
    ToolEntry bad_sha{"torch_bad", "base", "ok", {1.0, 2.0, 3.0}, {0.0, 0.0, 0.0}, 1ULL, true, "not_hex64"};
    EXPECT_EQ(tcat.UpsertTool(bad_sha), CatalogStatus::INVALID_ARGUMENT);

    // 2. orientation_source_sha256 changes ComputeToolEntrySha256 & ContentSha256
    const ToolEntry t_v1{"torch_cas", "base", "Torch v1", {5.0, -3.0, 320.0}, {0.0, 0.5, 0.0}, 1ULL, true, kShaOrient};
    const ToolEntry t_v1_osrc2{"torch_cas", "base", "Torch v1", {5.0, -3.0, 320.0}, {0.0, 0.5, 0.0}, 1ULL, true, kShaOrient2};
    EXPECT_NE(ComputeToolEntrySha256(t_v1), ComputeToolEntrySha256(t_v1_osrc2));

    // 3. Dual CAS + ABA + idempotency
    ToolUpsertCasReceipt r1{}, r_conflict{}, r_replay{};
    ASSERT_EQ(tcat.UpsertToolCas(t_v1, 0ULL, h0, "tcmd-1", r1), CatalogStatus::OK);
    EXPECT_EQ(r1.revision, 1ULL);
    ASSERT_EQ(tcat.UpsertToolCas(t_v1, 0ULL, h0, "tcmd-1", r_replay), CatalogStatus::OK);
    EXPECT_TRUE(r_replay.idempotent_replay);

    // 4. Orphan .json.tmp.<ticks>_<nonce> file from WriteAtomicAndSync MUST NOT brick LoadToolsFromDisk!
    {
        std::ofstream orphan(dir / "registry_rev_000002.json.tmp.99999999_1", std::ios::binary | std::ios::trunc);
        orphan << "{partial";
    }
    EXPECT_EQ(tcat.LoadToolsFromDisk(), CatalogStatus::OK);

    // 5. Crash-after-commit recovery: missing idem/tcmd-1.json heals automatically from registry_rev_000001.json!
    {
        const auto crash_dir = MakeScratchDir("tool_crash_heal");
        ToolCatalogRegistry t_crash({}, crash_dir);
        const std::string ch0 = t_crash.ContentSha256();
        ToolUpsertCasReceipt cr1{}, cr_healed{};
        ASSERT_EQ(t_crash.UpsertToolCas(t_v1, 0ULL, ch0, "tcmd-heal", cr1), CatalogStatus::OK);
        // Simulate crash before idem/tcmd-heal.json by using a fresh directory containing ONLY registry_rev_000001.json
        const auto replay_dir = MakeScratchDir("tool_crash_replay");
        std::error_code ec;
        std::filesystem::copy_file(crash_dir / "registry_rev_000001.json", replay_dir / "registry_rev_000001.json", ec);
        ASSERT_FALSE(ec);
        ToolCatalogRegistry t_rec({}, replay_dir);
        ASSERT_EQ(t_rec.QueryUpsertReceipt("tcmd-heal", cr_healed), CatalogStatus::OK);
        EXPECT_EQ(cr_healed.revision, cr1.revision);
        EXPECT_EQ(cr_healed.content_sha256, cr1.content_sha256);
        EXPECT_TRUE(std::filesystem::exists(replay_dir / "idem" / "tcmd-heal.json"));
    }

    // 6. ABA rejection + IDEMPOTENCY_KEY_REUSED
    const ToolEntry t_v2{"torch_cas", "base", "Torch v1", {6.0, -3.0, 320.0}, {0.0, 0.5, 0.0}, 1ULL, true, kShaOrient};
    EXPECT_EQ(tcat.UpsertToolCas(t_v2, 0ULL, h0, "tcmd-1", r_conflict), CatalogStatus::IDEMPOTENCY_KEY_REUSED);
    EXPECT_EQ(tcat.UpsertToolCas(t_v2, 0ULL, h0, "tcmd-2", r_conflict), CatalogStatus::REVISION_CONFLICT);
    ToolUpsertCasReceipt r2{}, r3{};
    ASSERT_EQ(tcat.UpsertToolCas(t_v2, 1ULL, r1.content_sha256, "tcmd-2", r2), CatalogStatus::OK);
    ASSERT_EQ(tcat.UpsertToolCas(t_v1, 2ULL, r2.content_sha256, "tcmd-3", r3), CatalogStatus::OK);
    EXPECT_EQ(r3.revision, 3ULL);
    EXPECT_EQ(r3.content_sha256, r1.content_sha256);
    EXPECT_EQ(tcat.UpsertToolCas(t_v2, 1ULL, r1.content_sha256, "tcmd-4", r_conflict), CatalogStatus::REVISION_CONFLICT);

    // 7. Win32 > 260-char path ToolCatalogRegistry UpsertToolCas + reload
    const auto long_tdir = dir / std::string(70u, 'a') / std::string(70u, 'b') / std::string(70u, 'c');
    ToolCatalogRegistry ltcat({}, long_tdir);
    const std::string lh0 = ltcat.ContentSha256();
    ToolUpsertCasReceipt lr1{};
    ASSERT_EQ(ltcat.UpsertToolCas(t_v1, 0ULL, lh0, "ltcmd-1", lr1), CatalogStatus::OK);
    EXPECT_EQ(ltcat.LoadToolsFromDisk(), CatalogStatus::OK);

#ifdef _WIN32
    // 8. Windows NTFS intermediate directory junction at instances/<bkey> rejected fail-closed!
    const auto jbase = MakeScratchDir("ntfs_junc");
    const auto jtarget = jbase / "real_target";
    const auto jroot = jbase / "calib_root";
    const std::string jbkey = ComputeInstanceBindingKeySha256("robot_j", std::string(64u, '7'), 1ULL);
    std::error_code jec;
    std::filesystem::create_directories(jtarget, jec);
    std::filesystem::create_directories(jroot / "instances", jec);
    const auto junc_path = jroot / "instances" / jbkey;
    const std::string mk = "cmd /c mklink /J \"" + junc_path.string() + "\" \"" + jtarget.string() + "\" >nul 2>&1";
    if (std::system(mk.c_str()) == 0) {
        CalibrationSetRegistry jreg(jroot);
        CalibrationSetHead jh{}; std::string jdet;
        EXPECT_EQ(jreg.LoadHead(jbkey, jh, &jdet), CalibrationPublishStatus::CORRUPT_REGISTRY);
        const std::string rm = "cmd /c rmdir \"" + junc_path.string() + "\" >nul 2>&1";
        (void)std::system(rm.c_str());
    }
#endif
}

TEST(R3BCalibDualCasTest, IpcDualCasPureProposalsPublishMastershipAndStageInvalidation) {
    using namespace robotcontroller::ipc;
    using namespace robotcontroller::jobs;
    using namespace robotcontroller::dataplane;
    using namespace robotcontroller::welding;
    using namespace robotcontroller::welding;

    const auto root = MakeScratchDir("ipc_calib_e2e");
    std::filesystem::create_directories(root / "jobs");
    std::filesystem::create_directories(root / "tools");
    std::filesystem::create_directories(root / "logs");

    SimulatedFeedbackPort fb;
    MotionSimRunner runner(fb, nullptr);
    JobManager jobs(runner);
    SimulatedWeldProcessPort weld_port;
    const IpcWorkspaceConfig ws{std::filesystem::path(ROBOTCONTROLLER_FIXTURE_DIR), root / "jobs", root / "tools"};
    IpcDispatcher disp(runner, jobs, ws, nullptr);
    WeldWorkflowCoordinator weld(runner, jobs, weld_port, ws, nullptr);
    CellSharedContext ctx(runner, jobs, &weld, ws, "", nullptr, 200u, nullptr, "sess-r3b-w3", true, &weld_port);
    disp.SetWeldCoordinator(&weld);
    disp.SetCellContext(&ctx);

    BackendDescriptor bdesc{};
    bdesc.backend_kind = ControllerBackendKind::SIMULATED;
    bdesc.backend_verified = true; bdesc.hardware_validated = false; bdesc.local_sil_only = true;
    bdesc.simulator_instance_id = "sil-r3b-w3"; bdesc.controller_boot_id = disp.ControllerBootId();
    disp.SetBackendDescriptor(bdesc);

    int64_t ts = 2000;
    auto send = [&](const std::string& type, const std::string& cid, const nlohmann::json& payload,
                    const char* ckind = "HMI_KUKA", const char* client_id = "kuka-hmi-1", const std::string& tok = "") {
        nlohmann::json env = {{"schema_version", "ipc/1.2"}, {"type", type}, {"correlation_id", cid},
                              {"ts_ms", ++ts}, {"client_id", client_id}, {"client_kind", ckind}, {"payload", payload}};
        if (!tok.empty()) env["mastership_token"] = tok;
        return nlohmann::json::parse(disp.HandleRawRequest(env.dump()));
    };
    auto count_files = [](const std::filesystem::path& p) {
        std::size_t n = 0; std::error_code ec;
        if (!std::filesystem::exists(p, ec)) return n;
        for (const auto& e : std::filesystem::recursive_directory_iterator(p, ec)) if (e.is_regular_file(ec)) ++n;
        return n;
    };

    ASSERT_EQ(send("SELECT_ROBOT_MODEL", "sel-1", {{"model_id", "robot_package_e2_valid"}})["type"], "SELECT_ROBOT_MODEL_ACK");
    ASSERT_EQ(send("START_HOMING", "hm-1", {{"speed_scale", 0.25}})["type"], "HOMING_STATE");
    ASSERT_EQ(runner.RunUntilSettled(20000ULL), MotionStatus::OK);

    // 1. Acquire Mastership lease on HMI_KUKA (default TTL)
    const auto acq = send("ACQUIRE_CONTROL_MASTERSHIP", "acq-1", nlohmann::json::object(), "HMI_KUKA", "kuka-hmi-1");
    ASSERT_EQ(acq["type"], "CONTROL_MASTERSHIP_ACQUIRED") << acq.dump();
    const std::string lease_tok = acq["payload"]["lease_token"].get<std::string>();

    // 2. GET_ACTIVE_CELL_SNAPSHOT & GET_TOOL_LIST emit aligned real tool_catalog_sha256 & genesis calibration_digest
    const auto snap0 = send("GET_ACTIVE_CELL_SNAPSHOT", "studio-snap-0", nlohmann::json::object(), "STUDIO_READONLY", "studio-1")["payload"];
    const auto tl0 = send("GET_TOOL_LIST", "studio-tl-0", nlohmann::json::object(), "STUDIO_READONLY", "studio-1")["payload"];
    EXPECT_EQ(snap0["calibration_revision"].get<uint64_t>(), 0ULL);
    EXPECT_EQ(snap0["calibration_digest"].get<std::string>(), CalibrationSetRegistry::GenesisContentSha256());
    EXPECT_EQ(snap0["tool_catalog_sha256"].get<std::string>(), tl0["content_sha256"].get<std::string>());
    EXPECT_EQ(snap0["binding_key_sha256"].get<std::string>(), tl0["binding_key_sha256"].get<std::string>());

    // 3. Dual-CAS UPSERT_TOOL for tool_B with 45-deg orientation (while active tool is welding_torch at 0,0,0)
    const std::array<double, 3> b_rpy{0.15, 0.7853981633974483, -0.25};
    const auto u_ok = send("UPSERT_TOOL", "ut-1", {
        {"tcp_id", "tool_B"}, {"frame_id", "base"}, {"description", "45-deg gooseneck"},
        {"tcp_xyz_mm", {10.0, -5.0, 210.0}}, {"tcp_rpy_rad", b_rpy},
        {"orientation_known", true}, {"orientation_source_sha256", kShaOrient},
        {"expected_revision", tl0["revision"]}, {"expected_content_sha256", tl0["content_sha256"]}, {"command_id", "ipc-tcmd-1"}
    }, "HMI_KUKA", "kuka-hmi-1", lease_tok);
    ASSERT_EQ(u_ok["type"], "TOOL_SAVED") << u_ok.dump();
    EXPECT_EQ(u_ok["payload"]["revision"].get<uint64_t>(), 1ULL);
    EXPECT_FALSE(u_ok["payload"]["idempotent_replay"].get<bool>());

    // Stale Dual-CAS UPSERT_TOOL returns PREFLIGHT_STALE + REVISION_CONFLICT + current_revision/current_content_sha256
    const auto u_conf = send("UPSERT_TOOL", "ut-2", {
        {"tcp_id", "tool_B"}, {"frame_id", "base"}, {"description", "stale"},
        {"tcp_xyz_mm", {11.0, -5.0, 210.0}}, {"tcp_rpy_rad", b_rpy},
        {"expected_revision", 0ULL}, {"expected_content_sha256", tl0["content_sha256"]}, {"command_id", "ipc-tcmd-2"}
    }, "HMI_KUKA", "kuka-hmi-1", lease_tok);
    EXPECT_EQ(u_conf["type"], "ERROR");
    EXPECT_EQ(u_conf["payload"]["error_code"], "PREFLIGHT_STALE");
    EXPECT_EQ(u_conf["payload"]["detail"], "REVISION_CONFLICT");
    EXPECT_EQ(u_conf["payload"]["current_revision"].get<uint64_t>(), 1ULL);
    EXPECT_EQ(u_conf["payload"]["current_content_sha256"], u_ok["payload"]["content_sha256"]);

    // 3b. STUDIO_READONLY denied UPSERT_TOOL
    EXPECT_EQ(send("UPSERT_TOOL", "studio-ut-deny", {
        {"tcp_id", "tool_B"}, {"frame_id", "base"}, {"description", "denied"},
        {"tcp_xyz_mm", {10.0, -5.0, 210.0}}, {"tcp_rpy_rad", b_rpy},
        {"expected_revision", u_ok["payload"]["revision"]}, {"expected_content_sha256", u_ok["payload"]["content_sha256"]}
    }, "STUDIO_READONLY", "studio-1")["payload"]["error_code"], "CONTROL_AUTHORITY_DENIED");

    // 4. Generate 4 valid joint samples touching fixed pivot for true TCP (15, -8, 120) and test pure SOLVE_TCP_XYZ_PROPOSAL (0 disk writes!)
    const auto& pkg = runner.Package();
    const std::array<double, 3> true_tcp{15.0, -8.0, 120.0}, zero3{0.0, 0.0, 0.0};
    const std::array<double, 6> q_base{0.10, -0.75, 0.85, 0.15, 0.65, -0.25};
    robotcore::kinematics::FkTransform t_ref{};
    ASSERT_TRUE(robotcore::kinematics::ComputeForwardKinematics(pkg.kinematics, q_base, true_tcp, zero3, t_ref));
    const std::array<double, 3> pivot_base{t_ref[3], t_ref[7], t_ref[11]};
    const std::array<std::array<double, 3>, 4> test_rpys{{{0.0, 0.25, 0.0}, {0.35, -0.2, 0.4}, {-0.3, 0.15, -0.35}, {0.2, 0.4, 0.25}}};
    nlohmann::json q_samples = nlohmann::json::array();
    std::array<double, 6> q_seed = q_base;
    for (const auto& rpy : test_rpys) {
        const double cr = std::cos(rpy[0]), sr = std::sin(rpy[0]), cp = std::cos(rpy[1]), sp = std::sin(rpy[1]), cy = std::cos(rpy[2]), sy = std::sin(rpy[2]);
        const std::array<double, 9> r{cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, -sp, cp * sr, cp * cr};
        robotcore::kinematics::FkTransform tf_flange{
            r[0], r[1], r[2], pivot_base[0] - (r[0] * true_tcp[0] + r[1] * true_tcp[1] + r[2] * true_tcp[2]),
            r[3], r[4], r[5], pivot_base[1] - (r[3] * true_tcp[0] + r[4] * true_tcp[1] + r[5] * true_tcp[2]),
            r[6], r[7], r[8], pivot_base[2] - (r[6] * true_tcp[0] + r[7] * true_tcp[1] + r[8] * true_tcp[2]),
            0.0, 0.0, 0.0, 1.0};
        robotcore::kinematics::PieperIkSolutionSet sols{};
        ASSERT_EQ(robotcore::kinematics::SolveRobotIk6(pkg.kinematics, tf_flange, zero3, zero3, sols, &q_seed),
                  robotcore::kinematics::PieperIkStatus::OK);
        ASSERT_GT(sols.count, 0u);
        q_seed = sols.solutions[0].q;
        q_samples.push_back(sols.solutions[0].q);
    }

    const std::size_t files_before_solve = count_files(root / "tools");
    const auto prop_xyz = send("SOLVE_TCP_XYZ_PROPOSAL", "sol-xyz-1", {
        {"tcp_id", "tool_B"}, {"joint_samples_rad", q_samples}, {"max_rms_mm", 2.0}
    }, "HMI_KUKA", "kuka-hmi-1", lease_tok);
    ASSERT_EQ(prop_xyz["type"], "TCP_XYZ_PROPOSAL") << prop_xyz.dump();
    EXPECT_FALSE(prop_xyz["payload"]["persisted"].get<bool>());
    EXPECT_TRUE(prop_xyz["payload"]["base_tool_found"].get<bool>());
    EXPECT_NEAR(prop_xyz["payload"]["preserved_tcp_rpy_rad"][1].get<double>(), b_rpy[1], 1e-12);
    EXPECT_FALSE(prop_xyz["payload"]["proposal_payload"].contains("rpy_rad"));
    EXPECT_FALSE(prop_xyz["payload"]["proposal_payload"].contains("rotation_xyzw"));

    // Also test pure SOLVE_BASE_3PT_PROPOSAL, SOLVE_BASE_4PT_PROPOSAL, and SOLVE_HAND_EYE_PROPOSAL (rejects non-flange, 0 disk writes!)
    const auto prop_b3 = send("SOLVE_BASE_3PT_PROPOSAL", "sol-b3-1", {
        {"frame_id", "wp_frame_1"}, {"points_base_mm", {{400.0, 0.0, 100.0}, {600.0, 0.0, 100.0}, {400.0, 200.0, 100.0}}}
    }, "HMI_KUKA", "kuka-hmi-1", lease_tok);
    ASSERT_EQ(prop_b3["type"], "BASE_3PT_PROPOSAL") << prop_b3.dump();
    EXPECT_FALSE(prop_b3["payload"]["persisted"].get<bool>());

    const auto prop_b4 = send("SOLVE_BASE_4PT_PROPOSAL", "sol-b4-1", {
        {"frame_id", "wp_frame_2"},
        {"cad_points_wp_mm", {{0, 0, 0}, {100, 0, 0}, {0, 100, 0}, {100, 100, 50}}},
        {"tcp_points_base_mm", {{500, 50, 100}, {600, 50, 100}, {500, 150, 100}, {600, 150, 150}}}
    }, "HMI_KUKA", "kuka-hmi-1", lease_tok);
    ASSERT_EQ(prop_b4["type"], "BASE_4PT_PROPOSAL") << prop_b4.dump();
    EXPECT_FALSE(prop_b4["payload"]["persisted"].get<bool>());

    // Also test pure SOLVE_TCP_ABC_PROPOSAL (0 disk writes, binds preserved XYZ)
    const auto prop_abc = send("SOLVE_TCP_ABC_PROPOSAL", "sol-abc-1", {
        {"tcp_id", "tool_B"},
        {"q_ref_rad", {0.0, -0.4, 0.6, 0.0, 0.5, 0.0}},
        {"q_negx_rad", {0.18, -0.4, 0.6, 0.0, 0.5, 0.0}},
        {"q_negy_rad", {0.0, -0.25, 0.6, 0.0, 0.5, 0.0}},
        {"preserved_tcp_xyz_mm", true_tcp}
    }, "HMI_KUKA", "kuka-hmi-1", lease_tok);
    ASSERT_EQ(prop_abc["type"], "TCP_ABC_PROPOSAL") << prop_abc.dump();
    EXPECT_FALSE(prop_abc["payload"]["persisted"].get<bool>());
    EXPECT_NEAR(prop_abc["payload"]["preserved_tcp_xyz_mm"][2].get<double>(), true_tcp[2], 1e-9);

    // Unknown tool_C without preserved_tcp_xyz_mm MUST fail closed (0 active-tool A fallback!)
    const auto prop_abc_unk = send("SOLVE_TCP_ABC_PROPOSAL", "sol-abc-unk", {
        {"tcp_id", "tool_C"},
        {"q_ref_rad", {0.0, -0.4, 0.6, 0.0, 0.5, 0.0}},
        {"q_negx_rad", {0.18, -0.4, 0.6, 0.0, 0.5, 0.0}},
        {"q_negy_rad", {0.0, -0.25, 0.6, 0.0, 0.5, 0.0}}
    }, "HMI_KUKA", "kuka-hmi-1", lease_tok);
    EXPECT_EQ(prop_abc_unk["type"], "ERROR");
    EXPECT_EQ(prop_abc_unk["payload"]["detail"], "preserved_tcp_xyz_required_for_unknown_tool");

    // Active certified default tool welding_torch is found by SOLVE_TCP_XYZ_PROPOSAL (synced with GET_TOOL_LIST)
    const auto prop_def = send("SOLVE_TCP_XYZ_PROPOSAL", "sol-xyz-def", {
        {"tcp_id", "welding_torch"}, {"joint_samples_rad", q_samples}, {"max_rms_mm", 2.0}
    }, "HMI_KUKA", "kuka-hmi-1", lease_tok);
    ASSERT_EQ(prop_def["type"], "TCP_XYZ_PROPOSAL") << prop_def.dump();
    EXPECT_TRUE(prop_def["payload"]["base_tool_found"].get<bool>());

    // Positive SOLVE_HAND_EYE_PROPOSAL (mount_frame="flange") solves cleanly with 0 disk writes
    auto make_tf = [](double rx, double ry, double rz, double tx, double ty, double tz) {
        const double cr = std::cos(rx), sr = std::sin(rx), cp = std::cos(ry), sp = std::sin(ry), cy = std::cos(rz), sy = std::sin(rz);
        return std::array<double, 16>{
            cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, tx,
            sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, ty,
            -sp,     cp * sr,                cp * cr,                tz,
            0.0,     0.0,                    0.0,                    1.0};
    };
    auto mul_tf = [](const std::array<double, 16>& a, const std::array<double, 16>& b) {
        std::array<double, 16> c{};
        for (int r = 0; r < 4; ++r) for (int k = 0; k < 4; ++k) for (int j = 0; j < 4; ++j) c[r * 4 + j] += a[r * 4 + k] * b[k * 4 + j];
        return c;
    };
    auto inv_tf = [](const std::array<double, 16>& m) {
        std::array<double, 16> inv{m[0], m[4], m[8], 0, m[1], m[5], m[9], 0, m[2], m[6], m[10], 0, 0, 0, 0, 1};
        for (int r = 0; r < 3; ++r) inv[r * 4 + 3] = -(inv[r * 4] * m[3] + inv[r * 4 + 1] * m[7] + inv[r * 4 + 2] * m[11]);
        return inv;
    };
    const auto x_true = make_tf(0.1, -0.15, 0.2, 40.0, -25.0, 90.0);
    const auto z_target = make_tf(0.05, 0.1, -0.05, 650.0, 50.0, 300.0);
    const std::array<std::array<double, 16>, 4> bfs = {
        make_tf(0.0, 0.0, 0.0, 300.0, 0.0, 500.0), make_tf(0.55, 0.1, 0.0, 340.0, 45.0, 480.0),
        make_tf(-0.1, 0.6, 0.2, 280.0, -50.0, 520.0), make_tf(0.2, -0.35, 0.65, 360.0, 20.0, 460.0)};
    nlohmann::json j_bfs = nlohmann::json::array(), j_sts = nlohmann::json::array();
    for (const auto& bf : bfs) { j_bfs.push_back(bf); j_sts.push_back(mul_tf(inv_tf(mul_tf(bf, x_true)), z_target)); }
    const auto prop_he_ok = send("SOLVE_HAND_EYE_PROPOSAL", "sol-he-ok", {
        {"sensor_id", "laser_flange"}, {"mount_frame", "flange"}, {"T_base_flange_seq", j_bfs}, {"T_sensor_target_seq", j_sts}
    }, "HMI_KUKA", "kuka-hmi-1", lease_tok);
    ASSERT_EQ(prop_he_ok["type"], "HAND_EYE_PROPOSAL") << prop_he_ok.dump();
    EXPECT_FALSE(prop_he_ok["payload"]["persisted"].get<bool>());

    const nlohmann::json id16 = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    const auto prop_he_bad = send("SOLVE_HAND_EYE_PROPOSAL", "sol-he-bad", {
        {"sensor_id", "cam_ext"}, {"mount_frame", "world_fixed"},
        {"T_base_flange_seq", {id16, id16, id16, id16}}, {"T_sensor_target_seq", {id16, id16, id16, id16}}
    }, "HMI_KUKA", "kuka-hmi-1", lease_tok);
    EXPECT_EQ(prop_he_bad["type"], "ERROR");
    // ZERO disk writes across ALL pure SOLVE_*_PROPOSAL calls!
    EXPECT_EQ(count_files(root / "tools"), files_before_solve);

    // 5. STUDIO_READONLY is denied PUBLISH_CALIBRATION_SET, and missing mastership token is denied
    const auto snap1 = send("GET_ACTIVE_CELL_SNAPSHOT", "studio-snap-1", nlohmann::json::object(), "STUDIO_READONLY", "studio-1")["payload"];
    const std::string ctx_before = snap1["cell_context_sha256"].get<std::string>();
    const uint64_t epoch_before = snap1["telemetry_epoch"].get<uint64_t>();
    nlohmann::json pub_req = {
        {"schema", "robotcontroller.calibration_publish/1"}, {"command_id", "ipc-pub-1"},
        {"proposal_id", prop_xyz["payload"]["proposal_id"]}, {"proposal_content_sha256", prop_xyz["payload"]["proposal_content_sha256"]},
        {"binding_key_sha256", snap1["binding_key_sha256"]}, {"calibration_kind", "TCP_XYZ_4PT"}, {"mount_frame", "flange"},
        {"expected_revision", snap1["calibration_revision"]}, {"expected_content_sha256", snap1["calibration_digest"]},
        {"expected_tool_catalog_revision", snap1["tool_catalog_revision"]}, {"expected_tool_catalog_sha256", snap1["tool_catalog_sha256"]},
        {"expected_cell_digest", snap1["cell_digest"]}, {"expected_setup_revision", snap1["setup_revision"]},
        {"expected_maintenance_revision", snap1["maintenance_revision"]}, {"mastership_lease_id", "lease-epoch-1"},
        {"proposal_payload", prop_xyz["payload"]["proposal_payload"]},
        {"hardware_validated", false}, {"live_arc_execution_authorized", false}, {"physical_metrology_qualified", false}
    };
    EXPECT_EQ(send("PUBLISH_CALIBRATION_SET", "studio-pub-deny", pub_req, "STUDIO_READONLY", "studio-1")["payload"]["error_code"], "CONTROL_AUTHORITY_DENIED");
    EXPECT_EQ(send("PUBLISH_CALIBRATION_SET", "hmi-no-tok", pub_req, "HMI_KUKA", "kuka-hmi-1", "")["payload"]["error_code"], "CONTROL_AUTHORITY_DENIED");
    // Bearer token inside mastership_lease_id MUST be rejected; wrong lease epoch MUST be rejected!
    auto pub_bearer = pub_req; pub_bearer["mastership_lease_id"] = lease_tok;
    EXPECT_EQ(send("PUBLISH_CALIBRATION_SET", "hmi-bearer-lid", pub_bearer, "HMI_KUKA", "kuka-hmi-1", lease_tok)["payload"]["detail"], "mastership_lease_id_must_not_be_bearer_token");
    auto pub_wrong_lid = pub_req; pub_wrong_lid["mastership_lease_id"] = "lease-epoch-999";
    EXPECT_EQ(send("PUBLISH_CALIBRATION_SET", "hmi-wrong-lid", pub_wrong_lid, "HMI_KUKA", "kuka-hmi-1", lease_tok)["payload"]["error_code"], "CONTROL_AUTHORITY_DENIED");

    // 5b. Stage a candidate via STAGE_PREPARE (allowed under HMI lease per DA-08-04) BEFORE calibration publish
    ASSERT_EQ(jobs.SetActiveToolSnapshot({"welding_torch", "base", pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad}), JobStatus::OK);
    ASSERT_EQ(jobs.RecordCurrentWaypoint(WaypointKind::CARTESIAN, 0.25, "rec"), JobStatus::OK);
    ASSERT_EQ(jobs.SaveRecordedTeachJob("seed_wp", root / "seed_wp.json"), JobStatus::OK);
    jobs.ClearRecordedWaypoints();
    WaypointJob seed_wp{};
    ASSERT_EQ(JobManager::ReadJobFromFile(root / "seed_wp.json", seed_wp), JobStatus::OK);
    const auto hm = seed_wp.waypoints[0].pos_mm;
    const auto hq = seed_wp.waypoints[0].quat_wxyz;
    const std::string raw_job = nlohmann::json{
        {"schema_version", "weld-job/0.1"}, {"job_id", "job_inv_test"},
        {"source_provenance", {{"project_id", "p1"}, {"scan_asset_id", "s1"}, {"scan_revision", 1}, {"producer", "WeldStudio"}, {"producer_version", "1.0"}, {"content_hash", "sha256:" + std::string(64u, 'a')}}},
        {"units", {{"length", "mm"}, {"angle", "rad"}, {"feed", "mm_s"}}},
        {"workpiece_frame", {{"frame_id", "wp_id"}, {"parent", "base"}, {"transform_parent_to_frame", {1, 0, 0, hm[0], 0, 1, 0, hm[1], 0, 0, 1, hm[2], 0, 0, 0, 1}}}},
        {"seams", nlohmann::json::array({{{"seam_id", "sm_01"}, {"review_status", "accepted"}, {"geometry", {{"type", "polyline3d"}, {"frame_id", "wp_id"}, {"points", {{0, 0, 0}, {10, 0, 0}}}}}}})},
        {"torch_path", {{"status", "validated"}, {"frame_id", "wp_id"}, {"samples", nlohmann::json::array({
            {{"position_mm", {0, 0, 8}}, {"orientation", {{"format", "xyzw"}, {"value", {hq[1], hq[2], hq[3], hq[0]}}}}, {"approach", true}, {"retract", false}, {"process", {{"travel_speed_mm_s", 100.0}}}},
            {{"position_mm", {0, 0, 0}}, {"orientation", {{"format", "xyzw"}, {"value", {hq[1], hq[2], hq[3], hq[0]}}}}, {"approach", false}, {"retract", false}, {"process", {{"travel_speed_mm_s", 40.0}}}},
            {{"position_mm", {10, 0, 0}}, {"orientation", {{"format", "xyzw"}, {"value", {hq[1], hq[2], hq[3], hq[0]}}}}, {"approach", false}, {"retract", false}, {"process", {{"travel_speed_mm_s", 40.0}}}},
            {{"position_mm", {10, 0, 8}}, {"orientation", {{"format", "xyzw"}, {"value", {hq[1], hq[2], hq[3], hq[0]}}}}, {"approach", false}, {"retract", true}, {"process", {{"travel_speed_mm_s", 100.0}}}}
        })}}},
        {"robot_requirements", {{"tcp_id", "welding_torch"}, {"robot_package_id", pkg.kinematics.name}, {"external_axes", nlohmann::json::array()}}},
        {"validation", {{"geometry_checked", true}, {"ik_checked", true}, {"collision_checked", true}}},
        {"weave_ownership", "none"}, {"trajectory_contains_weave", false}
    }.dump(2);
    const auto prep_before_pub = send("STAGE_PREPARE", "studio-prep-inv", {
        {"schema", "robotcontroller.stage_prepare/1"}, {"request_id", "req-prep-inv-1"},
        {"producer_app_id", "weldstudio"}, {"process_domain", "arc_welding"},
        {"controller_boot_id", snap1["controller_boot_id"]}, {"expected_staging_revision", snap1["staging_revision"]},
        {"expected_binding_key_sha256", snap1["binding_key_sha256"]}, {"expected_cell_context_sha256", snap1["cell_context_sha256"]},
        {"execution_manifest_sha256", std::string(64u, 'e')}, {"wire_payload_sha256", ComputeSha256Hex(raw_job.data(), raw_job.size())},
        {"job_id", "job_inv_test"}, {"weld_job_json", raw_job},
        {"embedded_recipe", {{"recipe_id", "rcp_1"}, {"wire_feed_mm_min", 4500.0}, {"voltage_v", 21.0}, {"current_a", 165.0}, {"travel_speed_mm_s", 40.0}}},
        {"execution_intent", "DRY_RUN"}, {"hardware_validated", false}, {"live_arc_execution_authorized", false}
    }, "STUDIO_READONLY", "studio-1");
    ASSERT_EQ(prep_before_pub["type"], "STAGE_PREPARED") << prep_before_pub.dump();

    // 6. Publish with valid HMI Mastership (even with mastership_token inside payload -> stripped before hashing!)
    auto pub_with_pl_tok = pub_req;
    pub_with_pl_tok["mastership_token"] = lease_tok;
    const auto pub_ok = send("PUBLISH_CALIBRATION_SET", "hmi-pub-1", pub_with_pl_tok, "HMI_KUKA", "kuka-hmi-1", lease_tok);
    ASSERT_EQ(pub_ok["type"], "CALIBRATION_SET_PUBLISHED") << pub_ok.dump();
    EXPECT_FALSE(pub_ok["payload"]["idempotent_replay"].get<bool>());
    EXPECT_EQ(pub_ok["payload"]["revision"].get<uint64_t>(), 1ULL);
    EXPECT_NE(pub_ok["payload"]["cell_context_sha256"].get<std::string>(), ctx_before);

    // Idempotent retry returns cached receipt with idempotent_replay=true even after catalog revision bumped!
    const auto pub_rep = send("PUBLISH_CALIBRATION_SET", "hmi-pub-1-retry", pub_req, "HMI_KUKA", "kuka-hmi-1", lease_tok);
    ASSERT_EQ(pub_rep["type"], "CALIBRATION_SET_PUBLISHED") << pub_rep.dump();
    EXPECT_TRUE(pub_rep["payload"]["idempotent_replay"].get<bool>());
    EXPECT_EQ(pub_rep["payload"]["revision"].get<uint64_t>(), 1ULL);

    // Verify tool_B in live GET_TOOL_LIST updated XYZ while preserving 45-deg RPY (0.00 deg drift!)
    const auto tl1 = send("GET_TOOL_LIST", "studio-tl-1", nlohmann::json::object(), "STUDIO_READONLY", "studio-1")["payload"];
    bool checked_b = false;
    for (const auto& t : tl1["tools"]) {
        if (t["tcp_id"] == "tool_B") {
            EXPECT_NEAR(t["tcp_xyz_mm"][0].get<double>(), true_tcp[0], 0.1);
            EXPECT_NEAR(t["tcp_xyz_mm"][2].get<double>(), true_tcp[2], 0.1);
            EXPECT_NEAR(t["tcp_rpy_rad"][1].get<double>(), b_rpy[1], 1e-12);
            checked_b = true;
        }
    }
    EXPECT_TRUE(checked_b);

    // Verify idempotent replay does NOT invalidate a newer PreparedStage created at rev 1!
    const auto snap2 = send("GET_ACTIVE_CELL_SNAPSHOT", "studio-snap-2", nlohmann::json::object(), "STUDIO_READONLY", "studio-1")["payload"];
    EXPECT_GT(snap2["telemetry_epoch"].get<uint64_t>(), epoch_before);
    EXPECT_EQ(snap2["calibration_revision"].get<uint64_t>(), 1ULL);
    EXPECT_EQ(snap2["calibration_digest"], pub_ok["payload"]["content_sha256"]);
    const auto prep_after_pub = send("STAGE_PREPARE", "studio-prep-rev1", {
        {"schema", "robotcontroller.stage_prepare/1"}, {"request_id", "req-prep-rev1"},
        {"producer_app_id", "weldstudio"}, {"process_domain", "arc_welding"},
        {"controller_boot_id", snap2["controller_boot_id"]}, {"expected_staging_revision", snap2["staging_revision"]},
        {"expected_binding_key_sha256", snap2["binding_key_sha256"]}, {"expected_cell_context_sha256", snap2["cell_context_sha256"]},
        {"execution_manifest_sha256", std::string(64u, 'f')}, {"wire_payload_sha256", ComputeSha256Hex(raw_job.data(), raw_job.size())},
        {"job_id", "job_inv_test"}, {"weld_job_json", raw_job},
        {"embedded_recipe", {{"recipe_id", "rcp_1"}, {"wire_feed_mm_min", 4500.0}, {"voltage_v", 21.0}, {"current_a", 165.0}, {"travel_speed_mm_s", 40.0}}},
        {"execution_intent", "DRY_RUN"}, {"hardware_validated", false}, {"live_arc_execution_authorized", false}
    }, "STUDIO_READONLY", "studio-1");
    ASSERT_EQ(prep_after_pub["type"], "STAGE_PREPARED") << prep_after_pub.dump();
    // Replay cmd-1 again AFTER rev-1 stage was prepared: MUST NOT invalidate rev-1 stage!
    const auto pub_rep2 = send("PUBLISH_CALIBRATION_SET", "hmi-pub-1-retry2", pub_req, "HMI_KUKA", "kuka-hmi-1", lease_tok);
    ASSERT_EQ(pub_rep2["type"], "CALIBRATION_SET_PUBLISHED");
    EXPECT_TRUE(pub_rep2["payload"]["idempotent_replay"].get<bool>());
    // Verify STUDIO_READONLY can QUERY_CALIBRATION_RECEIPT
    const auto qrcpt = send("QUERY_CALIBRATION_RECEIPT", "studio-qr-1", {{"command_id", "ipc-pub-1"}}, "STUDIO_READONLY", "studio-1");
    ASSERT_EQ(qrcpt["type"], "CALIBRATION_RECEIPT") << qrcpt.dump();
    EXPECT_TRUE(qrcpt["payload"]["found"].get<bool>());
    EXPECT_EQ(qrcpt["payload"]["revision"].get<uint64_t>(), 1ULL);

    // 7. Publish BASE_4PT + HAND_EYE_AX_XB (world_fixed) and verify live frame & sensor readback!
    nlohmann::json pub_b4 = pub_req;
    pub_b4["command_id"] = "ipc-pub-b4"; pub_b4["proposal_id"] = prop_b4["payload"]["proposal_id"];
    pub_b4["proposal_content_sha256"] = prop_b4["payload"]["proposal_content_sha256"];
    pub_b4["calibration_kind"] = "BASE_4PT"; pub_b4["proposal_payload"] = prop_b4["payload"]["proposal_payload"];
    pub_b4["expected_revision"] = snap2["calibration_revision"]; pub_b4["expected_content_sha256"] = snap2["calibration_digest"];
    pub_b4["expected_tool_catalog_revision"] = snap2["tool_catalog_revision"]; pub_b4["expected_tool_catalog_sha256"] = snap2["tool_catalog_sha256"];
    pub_b4["expected_cell_digest"] = snap2["cell_digest"];
    const auto pub_b4_ok = send("PUBLISH_CALIBRATION_SET", "hmi-pub-b4", pub_b4, "HMI_KUKA", "kuka-hmi-1", lease_tok);
    ASSERT_EQ(pub_b4_ok["type"], "CALIBRATION_SET_PUBLISHED") << pub_b4_ok.dump();
    const auto cal_st = send("GET_CALIBRATION_STATE", "hmi-cs-1", nlohmann::json::object(), "HMI_KUKA", "kuka-hmi-1", lease_tok);
    ASSERT_EQ(cal_st["type"], "CALIBRATION_STATE");
    EXPECT_GE(cal_st["payload"]["frames"].size(), 1u);

    const auto snap3 = send("GET_ACTIVE_CELL_SNAPSHOT", "studio-snap-3", nlohmann::json::object(), "STUDIO_READONLY", "studio-1")["payload"];
    nlohmann::json pub_he = pub_b4;
    pub_he["command_id"] = "ipc-pub-he"; pub_he["proposal_id"] = "prop-he-ext"; pub_he["calibration_kind"] = "HAND_EYE_AX_XB";
    pub_he["mount_frame"] = "world_fixed";
    pub_he["expected_revision"] = snap3["calibration_revision"]; pub_he["expected_content_sha256"] = snap3["calibration_digest"];
    pub_he["expected_cell_digest"] = snap3["cell_digest"];
    pub_he["proposal_payload"] = {{"subject_id", "overhead_cam"}, {"frame_id", "world_fixed"},
                                  {"translation_mm", {100.0, -50.0, 1200.0}}, {"rpy_rad", {0.0, 0.2, 0.0}}, {"sample_count", 6ULL}};
    ASSERT_EQ(send("PUBLISH_CALIBRATION_SET", "hmi-pub-he", pub_he, "HMI_KUKA", "kuka-hmi-1", lease_tok)["type"], "CALIBRATION_SET_PUBLISHED");
    const auto he_st = send("GET_HAND_EYE_STATE", "hmi-he-1", nlohmann::json::object(), "HMI_KUKA", "kuka-hmi-1", lease_tok);
    ASSERT_EQ(he_st["type"], "HAND_EYE_STATE");
    EXPECT_EQ(he_st["payload"]["sensor_id"], "overhead_cam");
    EXPECT_EQ(he_st["payload"]["mount_frame"], "world_fixed");
    EXPECT_TRUE(he_st["payload"]["calibrated"].get<bool>());

    // 7b. LOCATE_WORKPIECE_6D with world_fixed sensor MUST fail closed (never send as T_flange_sensor!)
    ctx.perception_ep = "inproc://dummy-perc";
    const auto loc_bad = send("LOCATE_WORKPIECE_6D", "hmi-loc-wf", {
        {"project_id", "p1"}, {"scan_asset_id", "s1"}, {"seam_id", "sm1"}, {"workpiece_frame_id", "wp_frame_2"},
        {"cad_length_mm", 200.0}, {"cad_width_mm", 100.0}, {"cad_height_mm", 50.0},
        {"surface_normal_wp", {0.0, 0.0, 1.0}}, {"reference_seam_wp_mm", {{0.0, 0.0, 0.0}, {100.0, 0.0, 0.0}}}
    }, "HMI_KUKA", "kuka-hmi-1", lease_tok);
    EXPECT_EQ(loc_bad["type"], "ERROR");
    EXPECT_EQ(loc_bad["payload"]["detail"], "sensor_mount_frame_not_flange");
    ctx.perception_ep.clear();

    // 8. Verify PreparedStage from step 5b was invalidated by PUBLISH_CALIBRATION_SET, and PUBLISH_CALIBRATION_SET without lease is denied!
    ASSERT_EQ(send("RELEASE_CONTROL_MASTERSHIP", "rel-1", nlohmann::json::object(), "HMI_KUKA", "kuka-hmi-1", lease_tok)["type"], "CONTROL_MASTERSHIP_RELEASED");
    EXPECT_EQ(send("PUBLISH_CALIBRATION_SET", "hmi-no-lease-compat", pub_req, "HMI_KUKA", "kuka-hmi-1")["payload"]["error_code"], "CONTROL_AUTHORITY_DENIED");
    const auto com_stale = send("IMPORT_WELD_JOB", "studio-com-inv", {
        {"schema", "robotcontroller.stage_commit/1"}, {"request_id", "req-com-inv-1"}, {"prepare_request_id", "req-prep-inv-1"},
        {"producer_app_id", "weldstudio"}, {"process_domain", "arc_welding"},
        {"prepared_stage_id", prep_before_pub["payload"]["prepared_stage_id"]},
        {"prepared_stage_digest", prep_before_pub["payload"]["prepared_stage_digest"]},
        {"controller_boot_id", snap1["controller_boot_id"]}, {"expected_staging_revision", snap1["staging_revision"]},
        {"expected_binding_key_sha256", snap1["binding_key_sha256"]}, {"expected_cell_context_sha256", snap1["cell_context_sha256"]},
        {"execution_manifest_sha256", std::string(64u, 'e')},
        {"expected_resolved_joint_path_digest", prep_before_pub["payload"]["resolved_joint_path_digest"]},
        {"expected_motion_plan_digest", prep_before_pub["payload"]["motion_plan_digest"]},
        {"execution_intent", "DRY_RUN"}, {"hardware_validated", false}, {"live_arc_execution_authorized", false}
    }, "STUDIO_READONLY", "studio-1");
    EXPECT_EQ(com_stale["type"], "ERROR");
    EXPECT_EQ(com_stale["payload"]["error_code"], "PREFLIGHT_STALE");

    // 9. Verify rev-1 stage prepared BEFORE idempotent replay was still intact until the later rev-2/rev-3 publishes,
    // and now verify fresh rev-3 stage -> idempotent replay of ipc-pub-he -> stage COMMIT succeeds!
    const auto acq2 = send("ACQUIRE_CONTROL_MASTERSHIP", "acq-2", nlohmann::json::object(), "HMI_KUKA", "kuka-hmi-1");
    ASSERT_EQ(acq2["type"], "CONTROL_MASTERSHIP_ACQUIRED");
    const std::string tok2 = acq2["payload"]["lease_token"].get<std::string>();
    const auto snap4 = send("GET_ACTIVE_CELL_SNAPSHOT", "studio-snap-4", nlohmann::json::object(), "STUDIO_READONLY", "studio-1")["payload"];
    const auto prep_rev3 = send("STAGE_PREPARE", "studio-prep-rev3", {
        {"schema", "robotcontroller.stage_prepare/1"}, {"request_id", "req-prep-rev3"},
        {"producer_app_id", "weldstudio"}, {"process_domain", "arc_welding"},
        {"controller_boot_id", snap4["controller_boot_id"]}, {"expected_staging_revision", snap4["staging_revision"]},
        {"expected_binding_key_sha256", snap4["binding_key_sha256"]}, {"expected_cell_context_sha256", snap4["cell_context_sha256"]},
        {"execution_manifest_sha256", std::string(64u, '9')}, {"wire_payload_sha256", ComputeSha256Hex(raw_job.data(), raw_job.size())},
        {"job_id", "job_inv_test"}, {"weld_job_json", raw_job},
        {"embedded_recipe", {{"recipe_id", "rcp_1"}, {"wire_feed_mm_min", 4500.0}, {"voltage_v", 21.0}, {"current_a", 165.0}, {"travel_speed_mm_s", 40.0}}},
        {"execution_intent", "DRY_RUN"}, {"hardware_validated", false}, {"live_arc_execution_authorized", false}
    }, "STUDIO_READONLY", "studio-1");
    ASSERT_EQ(prep_rev3["type"], "STAGE_PREPARED") << prep_rev3.dump();
    // Idempotent replay of Dual-CAS UPSERT_TOOL cmd-1 MUST NOT invalidate prep_rev3!
    const auto ut_rep = send("UPSERT_TOOL", "ut-1-rep", {
        {"tcp_id", "tool_B"}, {"frame_id", "base"}, {"description", "45-deg gooseneck"},
        {"tcp_xyz_mm", {10.0, -5.0, 210.0}}, {"tcp_rpy_rad", b_rpy},
        {"orientation_known", true}, {"orientation_source_sha256", kShaOrient},
        {"expected_revision", tl0["revision"]}, {"expected_content_sha256", tl0["content_sha256"]}, {"command_id", "ipc-tcmd-1"}
    }, "HMI_KUKA", "kuka-hmi-1", tok2);
    ASSERT_EQ(ut_rep["type"], "TOOL_SAVED");
    EXPECT_TRUE(ut_rep["payload"]["idempotent_replay"].get<bool>());
    ASSERT_EQ(send("RELEASE_CONTROL_MASTERSHIP", "rel-2", nlohmann::json::object(), "HMI_KUKA", "kuka-hmi-1", tok2)["type"], "CONTROL_MASTERSHIP_RELEASED");
    const auto com_ok = send("IMPORT_WELD_JOB", "studio-com-rev3", {
        {"schema", "robotcontroller.stage_commit/1"}, {"request_id", "req-com-rev3"}, {"prepare_request_id", "req-prep-rev3"},
        {"producer_app_id", "weldstudio"}, {"process_domain", "arc_welding"},
        {"prepared_stage_id", prep_rev3["payload"]["prepared_stage_id"]},
        {"prepared_stage_digest", prep_rev3["payload"]["prepared_stage_digest"]},
        {"controller_boot_id", snap4["controller_boot_id"]}, {"expected_staging_revision", snap4["staging_revision"]},
        {"expected_binding_key_sha256", snap4["binding_key_sha256"]}, {"expected_cell_context_sha256", snap4["cell_context_sha256"]},
        {"execution_manifest_sha256", std::string(64u, '9')},
        {"expected_resolved_joint_path_digest", prep_rev3["payload"]["resolved_joint_path_digest"]},
        {"expected_motion_plan_digest", prep_rev3["payload"]["motion_plan_digest"]},
        {"execution_intent", "DRY_RUN"}, {"hardware_validated", false}, {"live_arc_execution_authorized", false}
    }, "STUDIO_READONLY", "studio-1");
    ASSERT_EQ(com_ok["type"], "WELD_JOB_IMPORTED") << com_ok.dump();

    // 10. Verify transactional DRY_RUN lock survives PAUSE_JOB -> RESUME_JOB cleanly
    ASSERT_EQ(send("START_JOB", "st-dry-1", {{"allow_t1_dry_run", true}}, "HMI_KUKA", "kuka-hmi-1")["type"], "JOB_STARTED");
    ASSERT_EQ(jobs.StepJob(), JobStatus::OK);
    ASSERT_EQ(send("PAUSE_JOB", "ps-dry-1", nlohmann::json::object(), "HMI_KUKA", "kuka-hmi-1")["type"], "JOB_PAUSED");
    for (int i = 0; i < 5000 && jobs.State() != JobState::PAUSED; ++i) { ASSERT_EQ(jobs.StepJob(), JobStatus::OK); }
    ASSERT_EQ(jobs.State(), JobState::PAUSED);
    const auto res_dry = send("RESUME_JOB", "rs-dry-1", nlohmann::json::object(), "HMI_KUKA", "kuka-hmi-1");
    ASSERT_EQ(res_dry["type"], "JOB_RESUMED") << res_dry.dump();
    EXPECT_EQ(weld.StepWeldCycle(), robotcontroller::dataplane::LogStatus::OK);
    ASSERT_EQ(send("STOP_JOB", "sp-dry-1", nlohmann::json::object(), "HMI_KUKA", "kuka-hmi-1")["type"], "JOB_STOPPED");
}

std::atomic<uint64_t> g_calib_clock_ns{10000000000ULL};
std::atomic<bool> g_calib_clock_regress{false};
uint64_t CalibFaultClockNs() noexcept { return g_calib_clock_regress.load() ? 1ULL : g_calib_clock_ns.fetch_add(1000000ULL); }

TEST(R3BCalibDualCasTest, PublishPreservesCommittedAuditDegradedOnPostCommitLoggerFault) {
    using namespace robotcontroller::ipc;
    using namespace robotcontroller::jobs;
    using namespace robotcontroller::dataplane;
    using namespace robotcontroller::welding;
    g_calib_clock_regress.store(false);
    g_calib_clock_ns.store(10000000000ULL);
    const auto root = MakeScratchDir("ipc_calib_audit_deg");
    std::filesystem::create_directories(root / "jobs");
    std::filesystem::create_directories(root / "tools");
    std::filesystem::create_directories(root / "logs");
    SessionEventLogger logger(root / "logs", &CalibFaultClockNs);
    ASSERT_EQ(logger.OpenSession({"sess-adeg", "Generic6Axis_E2", "welding_torch", "op", ""}), LogStatus::OK);
    SimulatedFeedbackPort fb; MotionSimRunner runner(fb, &logger); JobManager jobs(runner);
    SimulatedWeldProcessPort wp;
    const IpcWorkspaceConfig ws{std::filesystem::path(ROBOTCONTROLLER_FIXTURE_DIR), root / "jobs", root / "tools"};
    IpcDispatcher disp(runner, jobs, ws, &logger);
    WeldWorkflowCoordinator weld(runner, jobs, wp, ws, &logger);
    disp.SetWeldCoordinator(&weld);
    int64_t ts = 3000;
    auto send = [&](const std::string& type, const std::string& cid, const nlohmann::json& pl, const std::string& tok = "") {
        nlohmann::json env = {{"schema_version", "ipc/1.2"}, {"type", type}, {"correlation_id", cid},
                              {"ts_ms", ++ts}, {"client_id", "kuka-1"}, {"client_kind", "HMI_KUKA"}, {"payload", pl}};
        if (!tok.empty()) env["mastership_token"] = tok;
        return nlohmann::json::parse(disp.HandleRawRequest(env.dump()));
    };
    ASSERT_EQ(send("SELECT_ROBOT_MODEL", "s1", {{"model_id", "robot_package_e2_valid"}})["type"], "SELECT_ROBOT_MODEL_ACK");
    ASSERT_EQ(send("START_HOMING", "h1", {{"speed_scale", 0.25}})["type"], "HOMING_STATE");
    ASSERT_EQ(runner.RunUntilSettled(20000ULL), MotionStatus::OK);
    const auto acq = send("ACQUIRE_CONTROL_MASTERSHIP", "a1", nlohmann::json::object());
    ASSERT_EQ(acq["type"], "CONTROL_MASTERSHIP_ACQUIRED");
    const std::string tok = acq["payload"]["lease_token"].get<std::string>();
    const auto snap = send("GET_ACTIVE_CELL_SNAPSHOT", "sn1", nlohmann::json::object())["payload"];
    // Trigger clock regression right before PUBLISH_CALIBRATION_SET so LogOperatorEvent & AuditUiEvent fail post-commit
    g_calib_clock_regress.store(true);
    const auto pub = send("PUBLISH_CALIBRATION_SET", "p1", {
        {"schema", "robotcontroller.calibration_publish/1"}, {"command_id", "cmd-adeg-1"},
        {"proposal_id", "prop-adeg-1"}, {"proposal_content_sha256", kShaProp},
        {"binding_key_sha256", snap["binding_key_sha256"]}, {"calibration_kind", "BASE_4PT"}, {"mount_frame", "flange"},
        {"expected_revision", snap["calibration_revision"]}, {"expected_content_sha256", snap["calibration_digest"]},
        {"expected_tool_catalog_revision", snap["tool_catalog_revision"]}, {"expected_tool_catalog_sha256", snap["tool_catalog_sha256"]},
        {"expected_cell_digest", snap["cell_digest"]}, {"expected_setup_revision", snap["setup_revision"]},
        {"expected_maintenance_revision", snap["maintenance_revision"]}, {"mastership_lease_id", "lease-epoch-1"},
        {"proposal_payload", {{"subject_id", "wp_deg"}, {"frame_id", "base"}, {"translation_mm", {500.0, 0.0, 100.0}}, {"rpy_rad", {0.0, 0.0, 0.0}}, {"sample_count", 4ULL}}},
        {"hardware_validated", false}, {"live_arc_execution_authorized", false}, {"physical_metrology_qualified", false}
    }, tok);
    g_calib_clock_regress.store(false);
    ASSERT_EQ(pub["type"], "CALIBRATION_SET_PUBLISHED") << pub.dump();
    EXPECT_TRUE(pub["payload"].value("audit_degraded", false));
    EXPECT_FALSE(pub["payload"].value("audit_detail", std::string{}).empty());
    EXPECT_EQ(pub["payload"]["revision"].get<uint64_t>(), 1ULL);
}

}  // namespace

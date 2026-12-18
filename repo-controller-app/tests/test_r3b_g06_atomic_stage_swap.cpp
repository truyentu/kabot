#include "robotcontroller/ipc/IpcEnvelope.hpp"
#include "robotcontroller/ipc/StageTransactionStore.hpp"
#include "robotcontroller/ipc/WeldWorkflowCoordinator.hpp"
#include "robotcontroller/jobs/JobManager.hpp"
#include "robotcontroller/planning/TeachingArtifactHasher.hpp"
#include <gtest/gtest.h>
#include <nlohmann/json.hpp>
#include <atomic>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <string>

namespace robotcontroller::planning {
std::string ComputeSha256Hex(const void* data, std::size_t size);
}  // namespace robotcontroller::planning

namespace {
using namespace robotcontroller;
using namespace robotcontroller::ipc;
using namespace robotcontroller::jobs;

std::atomic<uint64_t> g_g06_seq{1ULL};

std::filesystem::path MakeG06Scratch(const char* tag) {
    const auto d = std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) /
                   ("r3b_g06_" + std::string(tag) + "_" +
                    std::to_string(dataplane::DefaultMonotonicNowNs()) + "_" +
                    std::to_string(g_g06_seq.fetch_add(1ULL)));
    std::filesystem::create_directories(d / "store");
    std::filesystem::create_directories(d / "stage");
    return d;
}

std::string ShaHex(std::string_view sv) { return planning::ComputeSha256Hex(sv.data(), sv.size()); }

bool IsHex64Str(const std::string& s) {
    if (s.size() != 64u) return false;
    for (unsigned char c : s) if (!((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f'))) return false;
    return true;
}

class FaultInjectingStorage final : public planning::ITeachingJournalStorageOps {
public:
    planning::ITeachingJournalStorageOps& base = planning::TeachingTransactionJournal::DefaultOsStorageOps();
    bool fail_journal_append = false;
    bool fail_head_write = false;

    planning::TeachingJournalStatus AppendAndSync(planning::TeachingJournalStage st, const std::filesystem::path& p,
                                                  std::string_view b, std::string* d) noexcept override {
        if (fail_journal_append) {
            if (d) *d = "injected_journal_append_io_error";
            return planning::TeachingJournalStatus::IO_ERROR;
        }
        return base.AppendAndSync(st, p, b, d);
    }
    planning::TeachingJournalStatus WriteAtomicAndSync(planning::TeachingJournalStage st, const std::filesystem::path& dst,
                                                       std::string_view b, std::string* d) noexcept override {
        if (fail_head_write && dst.filename() == "head_receipt.json") {
            if (d) *d = "injected_head_receipt_io_error";
            return planning::TeachingJournalStatus::IO_ERROR;
        }
        return base.WriteAtomicAndSync(st, dst, b, d);
    }
    planning::TeachingJournalStatus ReadRegularFile(const std::filesystem::path& p, std::size_t max_b,
                                                    std::string& out, std::string* d) noexcept override {
        return base.ReadRegularFile(p, max_b, out, d);
    }
    planning::TeachingJournalStatus MoveToQuarantine(const std::filesystem::path& s, const std::filesystem::path& dst,
                                                     std::string* d) noexcept override {
        return base.MoveToQuarantine(s, dst, d);
    }
};

struct G06UnitFixture {
    std::filesystem::path root;
    FaultInjectingStorage storage{};
    SimulatedFeedbackPort fb{};
    MotionSimRunner runner{fb};
    JobManager jobs{runner};
    StageTransactionStore store;
    std::array<double, 3> home_mm{};
    std::array<double, 4> home_quat{1.0, 0.0, 0.0, 0.0};

    explicit G06UnitFixture(const char* tag) : root(MakeG06Scratch(tag)), store(root / "store", &storage) {
        const auto yaml = (std::filesystem::path(ROBOTCONTROLLER_FIXTURE_DIR) / "robot_package_e2_valid.yaml").u8string();
        EXPECT_EQ(runner.LoadRobotPackageFromFile(std::string(yaml.begin(), yaml.end())), MotionStatus::OK);
        EXPECT_EQ(runner.StartHoming(0.25, "home"), MotionStatus::OK);
        EXPECT_EQ(runner.RunUntilSettled(20000ULL), MotionStatus::OK);
        EXPECT_EQ(jobs.SetActiveToolSnapshot({"welding_torch", "base", runner.Package().safety.tcp_xyz_mm,
                                              runner.Package().safety.tcp_rpy_rad}), JobStatus::OK);
        EXPECT_EQ(jobs.RecordCurrentWaypoint(WaypointKind::CARTESIAN, 0.25, "rec"), JobStatus::OK);
        EXPECT_EQ(jobs.SaveRecordedTeachJob("seed_wp", root / "seed_wp.json"), JobStatus::OK);
        jobs.ClearRecordedWaypoints();
        WaypointJob seed{};
        EXPECT_EQ(JobManager::ReadJobFromFile(root / "seed_wp.json", seed), JobStatus::OK);
        home_mm = seed.waypoints[0].pos_mm;
        home_quat = seed.waypoints[0].quat_wxyz;
        EXPECT_EQ(store.Recover("boot-0123456789abcdef0123456789abcdef"), StageStoreStatus::OK);
    }
    ~G06UnitFixture() {
        std::error_code ec;
        std::filesystem::remove_all(root, ec);
    }

    CellBindingTokens MakeCellTokens(const std::string& boot = "boot-0123456789abcdef0123456789abcdef") const {
        CellBindingTokens c{};
        c.controller_boot_id = boot;
        c.cell_id = "cell_01";
        c.cell_digest = std::string(64u, '1');
        c.binding_key_sha256 = "995483d143118595f03923eb0867f54d119388116027314a35197e81b66c6564";
        c.cell_context_sha256 = std::string(64u, '2');
        c.robot_instance_id = "robot_0";
        c.active_model_id = "robot_package_e2_valid";
        c.robot_model_digest = std::string(64u, '3');
        c.robot_package_digest = std::string(64u, '4');
        c.motion_group_id = "arm_6r";
        c.active_tcp_id = "welding_torch";
        c.tool_catalog_revision = 1ULL;
        c.tool_catalog_sha256 = std::string(64u, '5');
        c.calibration_revision = 1ULL;
        c.calibration_digest = std::string(64u, '6');
        c.frame_revision = 1ULL;
        c.setup_revision = 1ULL;
        c.maintenance_revision = 0ULL;
        return c;
    }

    std::string BuildWeldJobJson(const std::string& job_id, double dx_mm = 14.0, const char* weave_own = "none") const {
        const nlohmann::json doc = {
            {"schema_version", "weld-job/0.1"}, {"job_id", job_id},
            {"source_provenance", {{"project_id", "p_g06"}, {"scan_asset_id", "s_g06"}, {"scan_revision", 2},
                                   {"producer", "weldstudio"}, {"producer_version", "1.0.0"},
                                   {"content_hash", "sha256:" + std::string(64u, 'a')}}},
            {"units", {{"length", "mm"}, {"angle", "rad"}, {"feed", "mm_s"}}},
            {"workpiece_frame", {{"frame_id", "wp_id"}, {"parent", "base"},
                                 {"transform_parent_to_frame", {1.0, 0.0, 0.0, home_mm[0], 0.0, 1.0, 0.0, home_mm[1],
                                                               0.0, 0.0, 1.0, home_mm[2], 0.0, 0.0, 0.0, 1.0}}}},
            {"seams", nlohmann::json::array({{{"seam_id", "sm_01"}, {"review_status", "accepted"},
                                              {"geometry", {{"type", "polyline3d"}, {"frame_id", "wp_id"},
                                                            {"points", {{0.0, 0.0, 0.0}, {dx_mm, 0.0, 0.0}}}}}}})},
            {"torch_path", {{"status", "validated"}, {"frame_id", "wp_id"},
                            {"samples", nlohmann::json::array({
                                {{"position_mm", {0.0, 0.0, 8.0}}, {"orientation", {{"format", "xyzw"}, {"value", {home_quat[1], home_quat[2], home_quat[3], home_quat[0]}}}}, {"approach", true}, {"retract", false}, {"process", {{"travel_speed_mm_s", 100.0}}}},
                                {{"position_mm", {0.0, 0.0, 0.0}}, {"orientation", {{"format", "xyzw"}, {"value", {home_quat[1], home_quat[2], home_quat[3], home_quat[0]}}}}, {"approach", false}, {"retract", false}, {"process", {{"travel_speed_mm_s", 40.0}}}},
                                {{"position_mm", {dx_mm, 0.0, 0.0}}, {"orientation", {{"format", "xyzw"}, {"value", {home_quat[1], home_quat[2], home_quat[3], home_quat[0]}}}}, {"approach", false}, {"retract", false}, {"process", {{"travel_speed_mm_s", 40.0}}}},
                                {{"position_mm", {dx_mm, 0.0, 8.0}}, {"orientation", {{"format", "xyzw"}, {"value", {home_quat[1], home_quat[2], home_quat[3], home_quat[0]}}}}, {"approach", false}, {"retract", true}, {"process", {{"travel_speed_mm_s", 100.0}}}}
                            })}}},
            {"robot_requirements", {{"tcp_id", "welding_torch"}, {"robot_package_id", runner.Package().kinematics.name}, {"external_axes", nlohmann::json::array()}}},
            {"validation", {{"geometry_checked", true}, {"ik_checked", true}, {"collision_checked", true}}},
            {"weave_ownership", weave_own}, {"trajectory_contains_weave", false}
        };
        return doc.dump(2);
    }

    static nlohmann::json DefaultRecipeJson(const std::string& id = "rcp_01") {
        return {{"recipe_id", id}, {"wire_feed_mm_min", 4500.0}, {"voltage_v", 21.0}, {"current_a", 165.0},
                {"travel_speed_mm_s", 40.0}, {"preflow_ms", 50.0}, {"postflow_ms", 50.0}};
    }

    nlohmann::json BuildPreparePayload(const std::string& req_id, const std::string& job_id, const std::string& raw_job,
                                       const CellBindingTokens& cell, uint64_t exp_rev,
                                       const std::string& app = "weldstudio") const {
        return {
            {"schema", "robotcontroller.stage_prepare/1"}, {"request_id", req_id}, {"producer_app_id", app},
            {"process_domain", "arc_welding"}, {"controller_boot_id", cell.controller_boot_id},
            {"expected_staging_revision", exp_rev}, {"expected_binding_key_sha256", cell.binding_key_sha256},
            {"expected_cell_context_sha256", cell.cell_context_sha256},
            {"execution_manifest_sha256", std::string(64u, 'e')}, {"wire_payload_sha256", ShaHex(raw_job)},
            {"job_id", job_id}, {"weld_job_json", raw_job}, {"embedded_recipe", DefaultRecipeJson()},
            {"execution_intent", "DRY_RUN"}, {"hardware_validated", false}, {"live_arc_execution_authorized", false}
        };
    }

    nlohmann::json BuildCommitPayload(const std::string& req_id, const std::string& prep_req_id,
                                      const StagePrepareOutput& prep, const CellBindingTokens& cell,
                                      uint64_t exp_rev, const std::string& app = "weldstudio",
                                      const std::string& man_sha = std::string(64u, 'e')) const {
        return {
            {"schema", "robotcontroller.stage_commit/1"}, {"request_id", req_id}, {"prepare_request_id", prep_req_id},
            {"producer_app_id", app}, {"process_domain", "arc_welding"},
            {"prepared_stage_id", prep.prepared_stage_id}, {"prepared_stage_digest", prep.prepared_stage_digest},
            {"controller_boot_id", cell.controller_boot_id}, {"expected_staging_revision", exp_rev},
            {"expected_binding_key_sha256", cell.binding_key_sha256}, {"expected_cell_context_sha256", cell.cell_context_sha256},
            {"execution_manifest_sha256", man_sha},
            {"expected_resolved_joint_path_digest", prep.response_payload.value("resolved_joint_path_digest", "")},
            {"expected_motion_plan_digest", prep.response_payload.value("motion_plan_digest", "")},
            {"execution_intent", "DRY_RUN"}, {"hardware_validated", false}, {"live_arc_execution_authorized", false}
        };
    }
};

std::string MakeBinaryStlOneTri() {
    std::string s(84u + 50u, '\0');
    const uint32_t tri = 1u;
    std::memcpy(s.data() + 80u, &tri, sizeof(uint32_t));
    return s;
}

TEST(R3bG06AtomicStageSwapUnitTest, PrepareJobPreservesCommittedJobOnFailureAndLocksDryRunStart) {
    G06UnitFixture f("jm_prep");
    ASSERT_EQ(f.runner.SetOperationMode(OperationMode::AUTO), MotionStatus::OK);

    auto q_goal = f.runner.CurrentJointPositions();
    q_goal[0] += 0.05;
    WaypointJob job_a{"job_a", f.runner.Package().kinematics.name, "welding_torch", "base",
                      {{WaypointKind::JOINT, q_goal, {}, {1, 0, 0, 0}, 0.25}}};
    PreflightSnapshot snap{};
    ASSERT_EQ(f.jobs.CapturePreflightSnapshot(snap), JobStatus::OK);
    PreparedJobArtifact prep_a{};
    const std::vector<bool> mask_a{};
    ASSERT_EQ(JobManager::PrepareJob(job_a, snap, &mask_a, prep_a), JobStatus::OK);
    EXPECT_TRUE(IsHex64Str(prep_a.resolved_joint_path_digest));
    EXPECT_TRUE(IsHex64Str(prep_a.motion_plan_digest));
    EXPECT_TRUE(IsHex64Str(prep_a.start_pose_digest));
    EXPECT_TRUE(IsHex64Str(prep_a.segment_map_digest));

    // Commit A with dry_run_only = true -> StartJob(false) in AUTO MUST reject MODE_FORBIDDEN!
    ASSERT_EQ(f.jobs.CommitPreparedJob(std::move(prep_a), true, "commit-a"), JobStatus::OK);
    EXPECT_EQ(f.jobs.State(), JobState::PREFLIGHT_OK);
    EXPECT_EQ(f.jobs.Progress().job_id, "job_a");
    EXPECT_TRUE(f.jobs.IsCommittedDryRunOnly());
    EXPECT_EQ(f.jobs.StartJob(false, "live-blocked"), JobStatus::MODE_FORBIDDEN);

    // Failed candidate PrepareJob AND failed LoadAndPreflightJob preserve job_a PREFLIGHT_OK!
    WaypointJob bad_job{"job_bad", "wrong_robot", "welding_torch", "base",
                        {{WaypointKind::JOINT, q_goal, {}, {1, 0, 0, 0}, 0.25}}};
    PreparedJobArtifact prep_bad{};
    EXPECT_EQ(JobManager::PrepareJob(bad_job, snap, nullptr, prep_bad), JobStatus::ROBOT_MISMATCH);
    EXPECT_EQ(f.jobs.LoadAndPreflightJob(bad_job, "bad"), JobStatus::ROBOT_MISMATCH);
    EXPECT_EQ(f.jobs.State(), JobState::PREFLIGHT_OK);
    EXPECT_EQ(f.jobs.Progress().job_id, "job_a");

    // StartJob(true) executes job_a cleanly from pre-built plans with zero IK re-solve.
    ASSERT_EQ(f.jobs.StartJob(true, "dry-ok"), JobStatus::OK);
    ASSERT_EQ(f.jobs.RunJobUntilHalted(60000ULL), JobStatus::OK);
    EXPECT_EQ(f.jobs.State(), JobState::COMPLETED);
}

TEST(R3bG06AtomicStageSwapUnitTest, StageTransactionStoreCoversFi01ToFi04AndFi07ToFi10AndTombstones) {
    G06UnitFixture f("store_fi");
    auto cell = f.MakeCellTokens();
    PreflightSnapshot snap{};
    ASSERT_EQ(f.jobs.CapturePreflightSnapshot(snap), JobStatus::OK);
    const auto& sc = f.runner.Package().safety;

    // Commit Stage A -> staging_revision == 1
    const std::string raw_a = f.BuildWeldJobJson("job_stage_a", 12.0);
    StagePrepareOutput prep_a{};
    std::string det;
    ASSERT_EQ(f.store.PrepareStage(f.BuildPreparePayload("prep-a-1", "job_stage_a", raw_a, cell, 0ULL),
                                   cell, snap, sc, 1000000000ULL, prep_a, det), StageStoreStatus::OK) << det;
    bool is_replay = false;
    StageCommitMaterial com_a{};
    ASSERT_EQ(f.store.CommitStage(f.BuildCommitPayload("com-a-1", "prep-a-1", prep_a, cell, 0ULL),
                                  cell, snap, sc, 1005000000ULL, 1000, is_replay, com_a, det), StageStoreStatus::OK) << det;
    EXPECT_FALSE(is_replay);
    EXPECT_EQ(f.store.StagingRevision(), 1ULL);
    ASSERT_EQ(f.jobs.CommitPreparedJob(std::move(com_a.prepared_job), true, "com-a-1"), JobStatus::OK);

    // FI-01: Candidate B prepared, client disconnects / does not commit within 30 s TTL -> A intact, expired commit fails!
    const std::string raw_b = f.BuildWeldJobJson("job_stage_b", 18.0);
    StagePrepareOutput prep_b_ttl{};
    ASSERT_EQ(f.store.PrepareStage(f.BuildPreparePayload("prep-b-ttl", "job_stage_b", raw_b, cell, 1ULL),
                                   cell, snap, sc, 2000000000ULL, prep_b_ttl, det), StageStoreStatus::OK);
    EXPECT_EQ(f.store.ActiveStage().job_id, "job_stage_a");
    EXPECT_EQ(f.store.StagingRevision(), 1ULL);
    StageCommitMaterial com_exp{};
    EXPECT_EQ(f.store.CommitStage(f.BuildCommitPayload("com-b-ttl", "prep-b-ttl", prep_b_ttl, cell, 1ULL),
                                  cell, snap, sc, 2000000000ULL + 30001ULL * 1000000ULL, 32000, is_replay, com_exp, det),
              StageStoreStatus::PREPARED_STAGE_EXPIRED);
    EXPECT_EQ(f.store.ActiveStage().job_id, "job_stage_a");

    // FI-04: Stale 1 of 4 CAS keys (boot_id, staging_revision, binding_key_sha256, cell_context_sha256) -> STALE_CELL_BINDING
    for (int k = 0; k < 4; ++k) {
        auto bad_p = f.BuildPreparePayload("prep-cas-" + std::to_string(k), "job_stage_b", raw_b, cell, 1ULL);
        if (k == 0) bad_p["controller_boot_id"] = "boot-ffffffffffffffffffffffffffffffff";
        if (k == 1) bad_p["expected_staging_revision"] = 0ULL;
        if (k == 2) bad_p["expected_binding_key_sha256"] = std::string(64u, 'f');
        if (k == 3) bad_p["expected_cell_context_sha256"] = std::string(64u, 'f');
        StagePrepareOutput dummy{};
        EXPECT_EQ(f.store.PrepareStage(bad_p, cell, snap, sc, 3000000000ULL, dummy, det), StageStoreStatus::STALE_CELL_BINDING);
    }

    // FI-09: Mastership held blocks Commit (while Prepare succeeds when IDLE), and Legacy import blocked when OLP stage active
    StagePrepareOutput prep_b_lease{};
    auto cell_leased = cell;
    cell_leased.mastership_active = true;
    cell_leased.mastership_client_kind = "KUKA_HMI";
    ASSERT_EQ(f.store.PrepareStage(f.BuildPreparePayload("prep-b-lease", "job_stage_b", raw_b, cell_leased, 1ULL),
                                   cell_leased, snap, sc, 3100000000ULL, prep_b_lease, det), StageStoreStatus::OK);
    StageCommitMaterial com_leased{};
    EXPECT_EQ(f.store.CommitStage(f.BuildCommitPayload("com-b-lease", "prep-b-lease", prep_b_lease, cell_leased, 1ULL),
                                  cell_leased, snap, sc, 3105000000ULL, 3105, is_replay, com_leased, det),
              StageStoreStatus::MASTERSHIP_HELD);
    EXPECT_FALSE(f.store.CanLegacyImportProceed(det));

    // FI-10 (pre-commit journal IO failure): failing AppendAndSync preserves Stage A at revision 1!
    f.storage.fail_journal_append = true;
    StageCommitMaterial com_io_fail{};
    EXPECT_EQ(f.store.CommitStage(f.BuildCommitPayload("com-b-iofail", "prep-b-lease", prep_b_lease, cell, 1ULL),
                                  cell, snap, sc, 3110000000ULL, 3110, is_replay, com_io_fail, det),
              StageStoreStatus::IO_ERROR);
    f.storage.fail_journal_append = false;
    EXPECT_EQ(f.store.StagingRevision(), 1ULL);
    EXPECT_EQ(f.store.ActiveStage().job_id, "job_stage_a");

    // FI-02 & FI-03: Commit B succeeds -> revision 2; duplicate commit same digest replays receipt without bumping rev;
    //                duplicate request_id with altered payload returns REQUEST_ID_CONFLICT; QUERY_STAGE_RECEIPT returns B (and A is SUPERSEDED).
    StageCommitMaterial com_b{};
    ASSERT_EQ(f.store.CommitStage(f.BuildCommitPayload("com-b-ok", "prep-b-lease", prep_b_lease, cell, 1ULL),
                                  cell, snap, sc, 3120000000ULL, 3120, is_replay, com_b, det), StageStoreStatus::OK) << det;
    EXPECT_FALSE(is_replay);
    EXPECT_EQ(f.store.StagingRevision(), 2ULL);
    const std::string rcpt_b_id = com_b.receipt_payload.value("stage_receipt_id", "");
    ASSERT_FALSE(rcpt_b_id.empty());

    StageCommitMaterial com_b_dup{};
    ASSERT_EQ(f.store.CommitStage(f.BuildCommitPayload("com-b-ok", "prep-b-lease", prep_b_lease, cell, 1ULL),
                                  cell_leased, snap, sc, 3130000000ULL, 3130, is_replay, com_b_dup, det), StageStoreStatus::OK);
    EXPECT_TRUE(is_replay);
    EXPECT_EQ(f.store.StagingRevision(), 2ULL);
    EXPECT_EQ(com_b_dup.receipt_payload.value("stage_receipt_id", ""), rcpt_b_id);

    auto conflict_payload = f.BuildCommitPayload("com-b-ok", "prep-b-lease", prep_b_lease, cell, 1ULL);
    conflict_payload["verification_certificate_sha256"] = std::string(64u, '9');
    EXPECT_EQ(f.store.CommitStage(conflict_payload, cell, snap, sc, 3140000000ULL, 3140, is_replay, com_b_dup, det),
              StageStoreStatus::REQUEST_ID_CONFLICT);

    nlohmann::json q_b{}, q_a{};
    ASSERT_EQ(f.store.QueryStageReceipt({{"producer_app_id", "weldstudio"}, {"process_domain", "arc_welding"}, {"request_id", "com-b-ok"}},
                                        "PREFLIGHT_OK", q_b, det), StageStoreStatus::OK);
    EXPECT_EQ(q_b.value("staging_revision", 0ULL), 2ULL);
    EXPECT_EQ(q_b.value("receipt_status", ""), "COMMITTED");
    ASSERT_EQ(f.store.QueryStageReceipt({{"request_id", "com-a-1"}}, "PREFLIGHT_OK", q_a, det), StageStoreStatus::OK);
    EXPECT_EQ(q_a.value("receipt_status", ""), "SUPERSEDED");

    // FI-10 post-commit degraded audit marker:
    f.store.MarkReceiptAuditDegraded(rcpt_b_id, "ui_event_log_failed", q_b);
    EXPECT_EQ(q_b.value("receipt_status", ""), "COMMITTED_AUDIT_DEGRADED");

    // FI-07: Model/config change invalidates volatile PreparedStage candidates and marks active stage STALE
    StagePrepareOutput prep_c{};
    ASSERT_EQ(f.store.PrepareStage(f.BuildPreparePayload("prep-c-inv", "job_stage_a", raw_a, cell, 2ULL),
                                   cell, snap, sc, 3200000000ULL, prep_c, det), StageStoreStatus::OK);
    EXPECT_EQ(f.store.PreparedCandidateCount(), 1u);
    f.store.InvalidateOnCellOrConfigChange("SELECT_ROBOT_MODEL");
    EXPECT_EQ(f.store.PreparedCandidateCount(), 0u);
    EXPECT_TRUE(f.store.ActiveStage().stale);
    EXPECT_EQ(f.store.CommitStage(f.BuildCommitPayload("com-c-inv", "prep-c-inv", prep_c, cell, 2ULL),
                                  cell, snap, sc, 3210000000ULL, 3210, is_replay, com_b_dup, det),
              StageStoreStatus::PREPARED_STAGE_NOT_FOUND);

    // DA-08-02 Cancellation tombstone + Execution receipt query
    ASSERT_TRUE(f.store.RegisterStopCancellationTombstone(cell.controller_boot_id, "att-42", 42ULL, rcpt_b_id));
    EXPECT_TRUE(f.store.IsStartCancelledByTombstone(cell.controller_boot_id, "att-42", 42ULL, det));
    EXPECT_TRUE(f.store.IsStartCancelledByTombstone(cell.controller_boot_id, "att-41", 41ULL, det));
    EXPECT_TRUE(f.store.IsStartCancelledByTombstone(cell.controller_boot_id, "", 41ULL, det));
    EXPECT_FALSE(f.store.IsStartCancelledByTombstone(cell.controller_boot_id, "att-43", 43ULL, det));
    f.store.RecordExecutionAttemptState("att-43", rcpt_b_id, "job_stage_b", "COMPLETED", "IDLE", 43ULL, true, 3500);
    nlohmann::json exec_rcpt{};
    ASSERT_EQ(f.store.QueryExecutionReceipt({{"execution_attempt_id", "att-43"}}, exec_rcpt, det), StageStoreStatus::OK);
    EXPECT_TRUE(exec_rcpt.value("is_terminal", false));
    EXPECT_EQ(exec_rcpt.value("job_state", ""), "COMPLETED");

    // MarkReceiptAuditDegraded sanitizes control chars and advances journal_chain_sha256 durably
    nlohmann::json deg_mut = com_b.receipt_payload;
    const std::string pre_deg_chain = deg_mut.value("journal_chain_sha256", "");
    f.store.MarkReceiptAuditDegraded(rcpt_b_id, "post_commit_log\nfailed\tio", deg_mut);
    const std::string post_deg_chain = deg_mut.value("journal_chain_sha256", "");
    EXPECT_NE(pre_deg_chain, post_deg_chain);
    EXPECT_EQ(deg_mut.value("detail", ""), "post_commit_log failed io");

    // FI-08 & FI-10 recovery across daemon restart (new boot ID + torn journal tail):
    {
        std::ofstream torn(f.root / "store" / "stage_journal.jsonl", std::ios::binary | std::ios::app);
        torn << "{\"seq\":99,\"torn_partial\":true";
    }
    StageTransactionStore recovered_store(f.root / "store", &f.storage);
    ASSERT_EQ(recovered_store.Recover("boot-99999999888888887777777766666666", &det), StageStoreStatus::OK) << det;
    EXPECT_EQ(recovered_store.StagingRevision(), 2ULL);
    EXPECT_FALSE(recovered_store.ActiveStage().active);
    nlohmann::json rec_b{}, rec_latest{};
    ASSERT_EQ(recovered_store.QueryStageReceipt({{"stage_receipt_id", rcpt_b_id}}, "EMPTY", rec_b, det), StageStoreStatus::OK);
    EXPECT_EQ(rec_b.value("staging_revision", 0ULL), 2ULL);
    EXPECT_EQ(rec_b.value("receipt_status", ""), "STALE");
    EXPECT_EQ(rec_b.value("journal_chain_sha256", ""), post_deg_chain);
    EXPECT_EQ(rec_b.value("detail", ""), "post_commit_log failed io");
    ASSERT_EQ(recovered_store.QueryStageReceipt({{"latest", true}}, "EMPTY", rec_latest, det), StageStoreStatus::OK);
    EXPECT_EQ(rec_latest.value("stage_receipt_id", ""), rcpt_b_id);
    EXPECT_EQ(recovered_store.QueryStageReceipt({{"latest", "true"}}, "EMPTY", rec_latest, det), StageStoreStatus::INVALID_PAYLOAD);
}

TEST(R3bG06AtomicStageSwapUnitTest, Fi06ArtifactSetVerificationCatchesTraversalAndCorruptCadStl) {
    G06UnitFixture f("fi06_art");
    const auto cell = f.MakeCellTokens();
    PreflightSnapshot snap{};
    ASSERT_EQ(f.jobs.CapturePreflightSnapshot(snap), JobStatus::OK);
    const auto& sc = f.runner.Package().safety;

    const auto art_dir = f.root / "stage" / "bundle_01";
    std::filesystem::create_directories(art_dir / "artifacts" / "cad");
    std::filesystem::create_directories(art_dir / "jobs");

    const std::string raw_job = f.BuildWeldJobJson("job_cad_01", 15.0);
    const std::string wire_sha = ShaHex(raw_job);
    const std::string stl_bytes = MakeBinaryStlOneTri();
    const std::string stl_sha = ShaHex(stl_bytes);
    const std::string dm_raw = nlohmann::json{{"schema_id", "weldstudio.cad_display_mesh/1"}, {"stl_sha256", stl_sha}}.dump(2);
    const std::string dm_sha = ShaHex(dm_raw);
    const std::string fb_raw = nlohmann::json{
        {"schema_id", "weldstudio.frame_binding/1"}, {"cell_revision", 1}, {"frame_revision", 1},
        {"binding_key_sha256", cell.binding_key_sha256}, {"display_mesh_manifest_sha256", dm_sha}
    }.dump(2);
    const std::string fb_sha = ShaHex(fb_raw);
    const std::string man_raw = nlohmann::json{
        {"schema", "weldstudio.execution_manifest/1"},
        {"workpiece_provenance", {{"source_kind", "CAD_BREP"}, {"stl_sha256", stl_sha}}}
    }.dump(2);
    const std::string man_sha = ShaHex(man_raw);

    nlohmann::json aset_pre = {
        {"domain", "weldstudio.artifact_set/1"}, {"schema_id", "weldstudio.artifact_set/1"},
        {"execution_manifest_sha256", man_sha}, {"wire_payload_sha256", wire_sha},
        {"frame_binding_sha256", fb_sha}, {"display_mesh_manifest_sha256", dm_sha}, {"stl_sha256", stl_sha}
    };
    std::string aset_canon, aset_sha;
    ASSERT_EQ(planning::CanonicalizeTeachingJsonStrict(aset_pre.dump(), aset_canon, &aset_sha), planning::TeachingHashStatus::OK);
    nlohmann::json aset_doc = aset_pre;
    aset_doc.erase("domain");
    aset_doc["artifact_set_sha256"] = aset_sha;

    auto write_f = [](const std::filesystem::path& p, const std::string& b) {
        std::ofstream out(p, std::ios::binary | std::ios::trunc);
        out.write(b.data(), static_cast<std::streamsize>(b.size()));
    };
    write_f(art_dir / "artifact_set.json", aset_doc.dump(2));
    write_f(art_dir / "execution_manifest.json", man_raw);
    write_f(art_dir / "frame_binding.json", fb_raw);
    write_f(art_dir / "display_mesh.json", dm_raw);
    write_f(art_dir / "artifacts" / "cad" / (stl_sha + ".stl"), stl_bytes);
    write_f(art_dir / "jobs" / "job_cad_01.json", raw_job);

    const auto art_u8 = art_dir.u8string();
    nlohmann::json req = {
        {"schema", "robotcontroller.stage_prepare/1"}, {"request_id", "prep-cad-ok"}, {"producer_app_id", "weldstudio"},
        {"process_domain", "arc_welding"}, {"controller_boot_id", cell.controller_boot_id},
        {"expected_staging_revision", 0ULL}, {"expected_binding_key_sha256", cell.binding_key_sha256},
        {"expected_cell_context_sha256", cell.cell_context_sha256}, {"execution_manifest_sha256", man_sha},
        {"wire_payload_sha256", wire_sha}, {"job_id", "job_cad_01"},
        {"artifact_root", std::string(art_u8.begin(), art_u8.end())}, {"artifact_set_sha256", aset_sha},
        {"frame_binding_sha256", fb_sha}, {"display_mesh_manifest_sha256", dm_sha}, {"stl_sha256", stl_sha},
        {"embedded_recipe", G06UnitFixture::DefaultRecipeJson()},
        {"execution_intent", "DRY_RUN"}, {"hardware_validated", false}, {"live_arc_execution_authorized", false}
    };

    StagePrepareOutput prep_ok{};
    std::string det;
    ASSERT_EQ(f.store.PrepareStage(req, cell, snap, sc, 1000000000ULL, prep_ok, det), StageStoreStatus::OK) << det;

    // Traversal, UNC, Win32 device, relative path, and inline+unverified-CAD-digest all rejected fail-closed
    auto bad_trav = req;
    bad_trav["request_id"] = "prep-trav";
    bad_trav["artifact_root"] = std::string(art_u8.begin(), art_u8.end()) + "/../bundle_01";
    StagePrepareOutput dummy{};
    EXPECT_EQ(f.store.PrepareStage(bad_trav, cell, snap, sc, 1001000000ULL, dummy, det),
              StageStoreStatus::ARTIFACT_VERIFICATION_FAILED);

    auto bad_unc = req;
    bad_unc["request_id"] = "prep-unc";
    bad_unc["artifact_root"] = "\\\\attacker\\share\\bundle_01";
    EXPECT_EQ(f.store.PrepareStage(bad_unc, cell, snap, sc, 1001100000ULL, dummy, det),
              StageStoreStatus::ARTIFACT_VERIFICATION_FAILED);

    auto bad_dev = req;
    bad_dev["request_id"] = "prep-dev";
    bad_dev["artifact_root"] = "\\\\.\\pipe\\bundle_01";
    EXPECT_EQ(f.store.PrepareStage(bad_dev, cell, snap, sc, 1001200000ULL, dummy, det),
              StageStoreStatus::ARTIFACT_VERIFICATION_FAILED);

    auto bad_rel = req;
    bad_rel["request_id"] = "prep-rel";
    bad_rel["artifact_root"] = "stage/bundle_01";
    EXPECT_EQ(f.store.PrepareStage(bad_rel, cell, snap, sc, 1001300000ULL, dummy, det),
              StageStoreStatus::ARTIFACT_VERIFICATION_FAILED);

    auto bad_inline_cad = req;
    bad_inline_cad["request_id"] = "prep-inline-unverified-cad";
    bad_inline_cad["weld_job_json"] = raw_job;
    bad_inline_cad["artifact_root"] = nullptr;
    bad_inline_cad["artifact_set_sha256"] = nullptr;
    EXPECT_EQ(f.store.PrepareStage(bad_inline_cad, cell, snap, sc, 1001400000ULL, dummy, det),
              StageStoreStatus::INVALID_PAYLOAD);

    // CAD-backed manifest declaring null display_mesh rejected fail-closed (also update artifact_set.json to match null members)
    nlohmann::json aset_null_pre = aset_pre;
    aset_null_pre["display_mesh_manifest_sha256"] = nullptr;
    aset_null_pre["stl_sha256"] = nullptr;
    aset_null_pre["frame_binding_sha256"] = nullptr;
    std::string aset_null_canon, aset_null_sha;
    ASSERT_EQ(planning::CanonicalizeTeachingJsonStrict(aset_null_pre.dump(), aset_null_canon, &aset_null_sha),
              planning::TeachingHashStatus::OK);
    nlohmann::json aset_null_doc = aset_null_pre;
    aset_null_doc.erase("domain");
    aset_null_doc["artifact_set_sha256"] = aset_null_sha;
    const auto art_null_dir = f.root / "stage" / "bundle_null_cad";
    std::filesystem::create_directories(art_null_dir / "jobs");
    write_f(art_null_dir / "artifact_set.json", aset_null_doc.dump(2));
    write_f(art_null_dir / "execution_manifest.json", man_raw);
    write_f(art_null_dir / "jobs" / "job_cad_01.json", raw_job);
    const auto art_null_u8 = art_null_dir.u8string();
    auto bad_null_cad = req;
    bad_null_cad["request_id"] = "prep-null-cad";
    bad_null_cad["artifact_root"] = std::string(art_null_u8.begin(), art_null_u8.end());
    bad_null_cad["artifact_set_sha256"] = aset_null_sha;
    bad_null_cad["frame_binding_sha256"] = nullptr;
    bad_null_cad["display_mesh_manifest_sha256"] = nullptr;
    bad_null_cad["stl_sha256"] = nullptr;
    EXPECT_EQ(f.store.PrepareStage(bad_null_cad, cell, snap, sc, 1002000000ULL, dummy, det),
              StageStoreStatus::ARTIFACT_VERIFICATION_FAILED);

    // display_mesh.json missing stl_sha256 rejected fail-closed
    const std::string dm_missing_stl = nlohmann::json{{"schema_id", "weldstudio.cad_display_mesh/1"}}.dump(2);
    write_f(art_dir / "display_mesh.json", dm_missing_stl);
    bool is_replay = false;
    StageCommitMaterial com_fail{};
    EXPECT_EQ(f.store.CommitStage(f.BuildCommitPayload("com-dm-no-stl", "prep-cad-ok", prep_ok, cell, 0ULL, "weldstudio", man_sha),
                                  cell, snap, sc, 1003000000ULL, 1003, is_replay, com_fail, det),
              StageStoreStatus::ARTIFACT_VERIFICATION_FAILED);
    write_f(art_dir / "display_mesh.json", dm_raw);

    // Corrupting 1 byte of the STL on disk blocks BOTH new Prepare AND Commit of already-prepared candidate!
    std::string corrupt_stl = stl_bytes;
    corrupt_stl.back() ^= 0x5Au;
    write_f(art_dir / "artifacts" / "cad" / (stl_sha + ".stl"), corrupt_stl);
    EXPECT_EQ(f.store.CommitStage(f.BuildCommitPayload("com-cad-corrupt", "prep-cad-ok", prep_ok, cell, 0ULL, "weldstudio", man_sha),
                                  cell, snap, sc, 1005000000ULL, 1005, is_replay, com_fail, det),
              StageStoreStatus::ARTIFACT_VERIFICATION_FAILED);
    EXPECT_EQ(f.store.StagingRevision(), 0ULL);
}

TEST(R3bG06AtomicStageSwapUnitTest, TornFirstFrameCorruptNewlineFramePreparedCapAndUnconfiguredSnapshotSchema) {
    G06UnitFixture f("edge_recovery_cap");
    const auto cell = f.MakeCellTokens();
    PreflightSnapshot snap{};
    ASSERT_EQ(f.jobs.CapturePreflightSnapshot(snap), JobStatus::OK);
    const auto& sc = f.runner.Package().safety;
    const std::string raw_a = f.BuildWeldJobJson("job_edge_a", 12.0);
    std::string det;

    // 1. Default/unconfigured CellBindingTokens omits empty optional digests and uses valid Id128/Hex64 fallbacks
    CellBindingTokens uncfg{};
    const auto uncfg_snap = f.store.BuildActiveCellSnapshotPayload(uncfg);
    EXPECT_EQ(uncfg_snap.value("active_model_id", ""), "unconfigured");
    EXPECT_FALSE(uncfg_snap.contains("robot_model_digest"));
    EXPECT_FALSE(uncfg_snap.contains("robot_package_digest"));
    EXPECT_TRUE(IsHex64Str(uncfg_snap.value("cell_digest", "")));

    // 2. Torn VERY FIRST journal frame (clean_prefix.empty()) is quarantined so subsequent CommitStage + Recover succeed!
    {
        std::ofstream torn0(f.root / "store" / "stage_journal.jsonl", std::ios::binary | std::ios::trunc);
        torn0 << "{\"seq\":1,\"torn_first_frame\":true";
    }
    ASSERT_EQ(f.store.Recover(cell.controller_boot_id, &det), StageStoreStatus::OK) << det;
    StagePrepareOutput p0{};
    ASSERT_EQ(f.store.PrepareStage(f.BuildPreparePayload("prep-after-torn0", "job_edge_a", raw_a, cell, 0ULL),
                                   cell, snap, sc, 1000000000ULL, p0, det), StageStoreStatus::OK) << det;
    bool is_replay = false;
    StageCommitMaterial c0{};
    ASSERT_EQ(f.store.CommitStage(f.BuildCommitPayload("com-after-torn0", "prep-after-torn0", p0, cell, 0ULL),
                                  cell, snap, sc, 1001000000ULL, 1001, is_replay, c0, det), StageStoreStatus::OK) << det;
    StageTransactionStore check_store(f.root / "store", &f.storage);
    ASSERT_EQ(check_store.Recover(cell.controller_boot_id, &det), StageStoreStatus::OK) << det;
    EXPECT_EQ(check_store.StagingRevision(), 1ULL);

    // 3. Prepared candidate cap (32) + TTL sweep + expired request_id retry without orphan leak
    for (int i = 0; i < 40; ++i) {
        auto req = f.BuildPreparePayload("prep-cap-" + std::to_string(i), "job_edge_a", raw_a, cell, 1ULL);
        req["ttl_ms"] = 1000ULL;
        StagePrepareOutput pi{};
        ASSERT_EQ(f.store.PrepareStage(req, cell, snap, sc, 2000000000ULL + static_cast<uint64_t>(i) * 1000ULL, pi, det),
                  StageStoreStatus::OK) << det;
    }
    EXPECT_LE(f.store.PreparedCandidateCount(), 32u);
    // Advance past 1000 ms TTL and retry one of the expired request_ids -> sweeps all 32 expired entries cleanly!
    auto retry_exp = f.BuildPreparePayload("prep-cap-39", "job_edge_a", raw_a, cell, 1ULL);
    retry_exp["ttl_ms"] = 1000ULL;
    StagePrepareOutput p_retried{};
    ASSERT_EQ(f.store.PrepareStage(retry_exp, cell, snap, sc, 5000000000ULL, p_retried, det), StageStoreStatus::OK) << det;
    EXPECT_EQ(f.store.PreparedCandidateCount(), 1u);

    // 4. Corrupt newline-terminated last frame MUST fail-closed with CORRUPT_JOURNAL (not silently truncated)
    {
        std::ofstream bad_nl(f.root / "store" / "stage_journal.jsonl", std::ios::binary | std::ios::app);
        bad_nl << "{corrupt_complete_line}\n";
    }
    StageTransactionStore corrupt_store(f.root / "store", &f.storage);
    EXPECT_EQ(corrupt_store.Recover(cell.controller_boot_id, &det), StageStoreStatus::CORRUPT_JOURNAL);
}

std::atomic<uint64_t> g_fault_clock_ns{10000000000ULL};
std::atomic<bool> g_inject_clock_regression{false};
uint64_t FaultableClockNs() noexcept {
    if (g_inject_clock_regression.load()) {
        return 1ULL;
    }
    return g_fault_clock_ns.fetch_add(1000000ULL);
}

TEST(R3bG06AtomicStageSwapIpcTest, EndToEndIpcDispatcherFi01ThroughFi10MastershipTombstoneAnd8KeySnapshot) {
    g_inject_clock_regression.store(false);
    g_fault_clock_ns.store(10000000000ULL);
    const auto root = MakeG06Scratch("ipc_e2e_fi01_10");
    std::filesystem::create_directories(root / "jobs");
    std::filesystem::create_directories(root / "tools");
    std::filesystem::create_directories(root / "logs");

    dataplane::SessionEventLogger logger(root / "logs", &FaultableClockNs);
    ASSERT_EQ(logger.OpenSession({"sess_g06", "Generic6Axis_E2", "welding_torch", "op", ""}), dataplane::LogStatus::OK);
    SimulatedFeedbackPort fb;
    MotionSimRunner runner(fb, &logger);
    JobManager jobs(runner);
    welding::SimulatedWeldProcessPort weld_port;
    const IpcWorkspaceConfig ws{std::filesystem::path(ROBOTCONTROLLER_FIXTURE_DIR), root / "jobs", root / "tools"};
    IpcDispatcher disp(runner, jobs, ws, &logger);
    WeldWorkflowCoordinator weld(runner, jobs, weld_port, ws, &logger);
    disp.SetWeldCoordinator(&weld);

    BackendDescriptor bdesc{};
    bdesc.backend_kind = ControllerBackendKind::SIMULATED;
    bdesc.backend_verified = true;
    bdesc.hardware_validated = false;
    bdesc.local_sil_only = true;
    bdesc.simulator_instance_id = "sil-g06-e2e";
    bdesc.controller_boot_id = disp.ControllerBootId();
    disp.SetBackendDescriptor(bdesc);

    int64_t ts = 1000;
    auto send = [&](const std::string& type, const std::string& cid, const nlohmann::json& payload,
                    const char* client_kind = "STUDIO_READONLY", const char* client_id = "weldstudio-olp",
                    const std::string& token = "") {
        nlohmann::json env = {{"schema_version", "ipc/1.2"}, {"type", type}, {"correlation_id", cid},
                              {"ts_ms", ++ts}, {"client_id", client_id}, {"client_kind", client_kind}, {"payload", payload}};
        if (!token.empty()) env["mastership_token"] = token;
        return nlohmann::json::parse(disp.HandleRawRequest(env.dump()));
    };

    // Configure & home robot via LOCAL_SIL_HARNESS
    ASSERT_EQ(send("SELECT_ROBOT_MODEL", "sel-0", {{"model_id", "robot_package_e2_valid"}}, "LOCAL_SIL_HARNESS", "sil-0")["type"],
              "SELECT_ROBOT_MODEL_ACK");
    ASSERT_EQ(send("START_HOMING", "hm-0", {{"speed_scale", 0.25}}, "LOCAL_SIL_HARNESS", "sil-0")["type"], "HOMING_STATE");
    ASSERT_EQ(runner.RunUntilSettled(20000ULL), MotionStatus::OK);

    // 1. GET_ACTIVE_CELL_SNAPSHOT (STUDIO_READONLY)
    const auto snap0_env = send("GET_ACTIVE_CELL_SNAPSHOT", "studio-snap-0", nlohmann::json::object());
    ASSERT_EQ(snap0_env["type"], "ACTIVE_CELL_SNAPSHOT") << snap0_env.dump();
    const auto& snap0 = snap0_env["payload"];
    EXPECT_EQ(snap0.value("schema", ""), "robotcontroller.active_cell_snapshot/1");
    EXPECT_EQ(snap0.value("controller_boot_id", ""), disp.ControllerBootId());
    EXPECT_EQ(snap0.value("staging_revision", 99ULL), 0ULL);
    EXPECT_EQ(snap0.value("active_model_id", ""), "robot_package_e2_valid");
    EXPECT_TRUE(IsHex64Str(snap0.value("binding_key_sha256", "")));
    EXPECT_TRUE(IsHex64Str(snap0.value("cell_context_sha256", "")));
    EXPECT_FALSE(snap0.value("hardware_validated", true));
    EXPECT_FALSE(snap0.value("live_arc_execution_authorized", true));

    // Build valid weld-job JSON at current home pose
    G06UnitFixture helper("ipc_helper");
    const std::string raw_a = helper.BuildWeldJobJson("job_ipc_a", 15.0);
    const std::string raw_b = helper.BuildWeldJobJson("job_ipc_b", 25.0);
    const std::string man_a(64u, 'a'), man_b(64u, 'b');
    auto make_prep = [&](const std::string& req_id, const std::string& jid, const std::string& raw,
                         const nlohmann::json& cs, const std::string& man_sha) {
        return nlohmann::json{
            {"schema", "robotcontroller.stage_prepare/1"}, {"request_id", req_id},
            {"producer_app_id", "weldstudio"}, {"process_domain", "arc_welding"},
            {"controller_boot_id", cs.at("controller_boot_id")}, {"expected_staging_revision", cs.at("staging_revision")},
            {"expected_binding_key_sha256", cs.at("binding_key_sha256")}, {"expected_cell_context_sha256", cs.at("cell_context_sha256")},
            {"execution_manifest_sha256", man_sha}, {"wire_payload_sha256", ShaHex(raw)},
            {"job_id", jid}, {"weld_job_json", raw},
            {"embedded_recipe", {{"recipe_id", "mig_g06"}, {"wire_feed_mm_min", 6200.0}, {"voltage_v", 22.5}, {"current_a", 185.0}, {"travel_speed_mm_s", 12.0}}},
            {"embedded_weave", {{"enabled", false}, {"pattern", "NONE"}, {"amplitude_mm", 0.0}, {"wavelength_mm", 0.0}, {"weave_ownership", "none"}}},
            {"execution_intent", "DRY_RUN"}, {"hardware_validated", false}, {"live_arc_execution_authorized", false}
        };
    };
    auto make_commit = [&](const std::string& req_id, const std::string& prep_req_id, const nlohmann::json& prep_pl,
                           const nlohmann::json& cs, const std::string& man_sha) {
        return nlohmann::json{
            {"schema", "robotcontroller.stage_commit/1"}, {"request_id", req_id}, {"prepare_request_id", prep_req_id},
            {"producer_app_id", "weldstudio"}, {"process_domain", "arc_welding"},
            {"prepared_stage_id", prep_pl.at("prepared_stage_id")}, {"prepared_stage_digest", prep_pl.at("prepared_stage_digest")},
            {"controller_boot_id", cs.at("controller_boot_id")}, {"expected_staging_revision", cs.at("staging_revision")},
            {"expected_binding_key_sha256", cs.at("binding_key_sha256")}, {"expected_cell_context_sha256", cs.at("cell_context_sha256")},
            {"execution_manifest_sha256", man_sha},
            {"expected_resolved_joint_path_digest", prep_pl.at("resolved_joint_path_digest")},
            {"expected_motion_plan_digest", prep_pl.at("motion_plan_digest")},
            {"execution_intent", "DRY_RUN"}, {"hardware_validated", false}, {"live_arc_execution_authorized", false}
        };
    };

    // 2. Two-phase Prepare + Commit of Job A via STUDIO_READONLY
    const auto prep_a_env = send("STAGE_PREPARE", "studio-prep-a", make_prep("req-prep-a", "job_ipc_a", raw_a, snap0, man_a));
    ASSERT_EQ(prep_a_env["type"], "STAGE_PREPARED") << prep_a_env.dump();
    const auto com_a_env = send("IMPORT_WELD_JOB", "studio-com-a", make_commit("req-com-a", "req-prep-a", prep_a_env["payload"], snap0, man_a));
    ASSERT_EQ(com_a_env["type"], "WELD_JOB_IMPORTED") << com_a_env.dump();
    const std::string rcpt_a_id = com_a_env["payload"].value("stage_receipt_id", "");
    EXPECT_EQ(com_a_env["payload"].value("staging_revision", 0ULL), 1ULL);
    EXPECT_EQ(com_a_env["payload"].value("receipt_status", ""), "COMMITTED");

    // GET_STAGED_WELD_JOB exposes 8-key KUKA stage binding fields; out-of-band SET_WELD_RECIPE is blocked!
    const auto stg_a = send("GET_STAGED_WELD_JOB", "studio-stg-a", nlohmann::json::object())["payload"];
    EXPECT_TRUE(stg_a.value("has_staged_job", false));
    EXPECT_TRUE(stg_a.value("transactional_stage", false));
    EXPECT_EQ(stg_a.value("staging_revision", 0ULL), 1ULL);
    EXPECT_EQ(stg_a.value("stage_receipt_id", ""), rcpt_a_id);
    EXPECT_EQ(stg_a.value("execution_manifest_sha256", ""), man_a);
    EXPECT_EQ(stg_a.value("resolved_joint_path_digest", ""), prep_a_env["payload"].value("resolved_joint_path_digest", "?"));
    const auto oob_rcp = send("SET_WELD_RECIPE", "studio-oob-rcp",
                              {{"recipe_id", "oob"}, {"wire_feed_mm_min", 5000.0}, {"voltage_v", 20.0}, {"current_a", 150.0}, {"travel_speed_mm_s", 10.0}});
    EXPECT_EQ(oob_rcp["type"], "ERROR");
    EXPECT_EQ(oob_rcp["payload"].value("error_code", ""), "PREFLIGHT_STALE");

    // 3. FI-02: Idempotent commit replay + QUERY_STAGE_RECEIPT
    const auto replay_a = send("IMPORT_WELD_JOB", "studio-com-a-r2", make_commit("req-com-a", "req-prep-a", prep_a_env["payload"], snap0, man_a));
    ASSERT_EQ(replay_a["type"], "WELD_JOB_IMPORTED");
    EXPECT_EQ(replay_a["payload"].value("stage_receipt_id", ""), rcpt_a_id);
    EXPECT_EQ(replay_a["payload"].value("staging_revision", 0ULL), 1ULL);
    const auto q_rcpt_a = send("QUERY_STAGE_RECEIPT", "studio-qr-a", {{"request_id", "req-com-a"}});
    ASSERT_EQ(q_rcpt_a["type"], "STAGE_RECEIPT");
    EXPECT_EQ(q_rcpt_a["payload"].value("stage_receipt_id", ""), rcpt_a_id);

    // 4. FI-01 & FI-08: Unreachable candidate Prepare fails PREFLIGHT_FAILED; legacy unversioned IMPORT_WELD_JOB blocked PREFLIGHT_STALE; Job A remains active!
    const auto snap1 = send("GET_ACTIVE_CELL_SNAPSHOT", "studio-snap-1", nlohmann::json::object())["payload"];
    EXPECT_EQ(snap1.value("staging_revision", 0ULL), 1ULL);
    EXPECT_EQ(snap1.value("active_stage_receipt_id", ""), rcpt_a_id);
    const std::string raw_unreach = helper.BuildWeldJobJson("job_unreach_ipc", 9500.0);
    const auto fi01_env = send("STAGE_PREPARE", "studio-fi01", make_prep("req-fi01", "job_unreach_ipc", raw_unreach, snap1, man_b));
    EXPECT_EQ(fi01_env["type"], "ERROR");
    EXPECT_EQ(fi01_env["payload"].value("error_code", ""), "PREFLIGHT_FAILED");
    const auto fi08_env = send("IMPORT_WELD_JOB", "sil-legacy-clobber", {{"weld_job_json", raw_b}}, "LOCAL_SIL_HARNESS", "sil-0");
    EXPECT_EQ(fi08_env["type"], "ERROR");
    EXPECT_EQ(fi08_env["payload"].value("error_code", ""), "PREFLIGHT_STALE");
    EXPECT_EQ(jobs.Progress().job_id, "job_ipc_a");

    // 5. FI-03 & FI-04: Wrong expected_staging_revision or wrong controller_boot_id rejected PREFLIGHT_STALE
    auto bad_rev_prep = make_prep("req-fi03", "job_ipc_b", raw_b, snap1, man_b);
    bad_rev_prep["expected_staging_revision"] = 0ULL;
    EXPECT_EQ(send("STAGE_PREPARE", "studio-fi03", bad_rev_prep)["payload"].value("error_code", ""), "PREFLIGHT_STALE");
    auto bad_boot_prep = make_prep("req-fi04", "job_ipc_b", raw_b, snap1, man_b);
    bad_boot_prep["controller_boot_id"] = "boot-deadbeefdeadbeefdeadbeefdeadbeef";
    const auto fi04_err = send("STAGE_PREPARE", "studio-fi04", bad_boot_prep);
    EXPECT_EQ(fi04_err["payload"].value("error_code", ""), "PREFLIGHT_STALE");
    EXPECT_EQ(fi04_err["payload"].value("stage_status", ""), "STALE_CELL_BINDING");
    ASSERT_TRUE(fi04_err["payload"].contains("active_cell_snapshot") && fi04_err["payload"]["active_cell_snapshot"].is_object());
    EXPECT_EQ(fi04_err["payload"]["active_cell_snapshot"].value("controller_boot_id", ""), snap1.value("controller_boot_id", ""));
    EXPECT_EQ(fi04_err["payload"]["active_cell_snapshot"].value("staging_revision", 0ULL), 1ULL);

    // 6. DA-08-04: Under HMI_KUKA Mastership lease, STAGE_PREPARE succeeds when IDLE, while IMPORT_WELD_JOB commit blocks with CONTROL_AUTHORITY_MASTERSHIP_HELD!
    const auto lease_acq = send("ACQUIRE_CONTROL_MASTERSHIP", "kuka-acq", {{"lease_ttl_ms", 10000}}, "HMI_KUKA", "kuka-hmi-1");
    ASSERT_EQ(lease_acq["type"], "CONTROL_MASTERSHIP_ACQUIRED") << lease_acq.dump();
    const std::string kuka_tok = lease_acq["payload"].value("lease_token", "");
    const auto prep_b_under_lease = send("STAGE_PREPARE", "studio-prep-b-lease", make_prep("req-prep-b", "job_ipc_b", raw_b, snap1, man_b));
    ASSERT_EQ(prep_b_under_lease["type"], "STAGE_PREPARED") << prep_b_under_lease.dump();
    const auto com_b_blocked = send("IMPORT_WELD_JOB", "studio-com-b-blocked",
                                    make_commit("req-com-b", "req-prep-b", prep_b_under_lease["payload"], snap1, man_b));
    EXPECT_EQ(com_b_blocked["type"], "ERROR");
    EXPECT_EQ(com_b_blocked["payload"].value("error_code", ""), "CONTROL_AUTHORITY_DENIED");
    EXPECT_EQ(com_b_blocked["payload"].value("detail", ""), "CONTROL_AUTHORITY_MASTERSHIP_HELD");
    EXPECT_EQ(jobs.Progress().job_id, "job_ipc_a");

    ASSERT_EQ(send("RELEASE_CONTROL_MASTERSHIP", "kuka-rel", nlohmann::json::object(), "HMI_KUKA", "kuka-hmi-1", kuka_tok)["type"],
              "CONTROL_MASTERSHIP_RELEASED");
    const auto com_b_ok = send("IMPORT_WELD_JOB", "studio-com-b-ok",
                               make_commit("req-com-b", "req-prep-b", prep_b_under_lease["payload"], snap1, man_b));
    ASSERT_EQ(com_b_ok["type"], "WELD_JOB_IMPORTED") << com_b_ok.dump();
    EXPECT_EQ(com_b_ok["payload"].value("staging_revision", 0ULL), 2ULL);
    EXPECT_EQ(jobs.Progress().job_id, "job_ipc_b");

    // 7. FI-09 (DA-08-02): STOP_JOB cancellation tombstone blocks late START_JOB even before motion starts
    const auto tomb_stop = send("STOP_JOB", "sil-stop-tomb",
                                {{"execution_attempt_id", "att-cancelled-5"}, {"cancel_through_generation", 5ULL}},
                                "LOCAL_SIL_HARNESS", "sil-0");
    ASSERT_EQ(tomb_stop["type"], "JOB_STOPPED") << tomb_stop.dump();
    // Re-stage Job B because STOP_JOB transitioned PREFLIGHT_OK -> ABORTED
    const auto snap2 = send("GET_ACTIVE_CELL_SNAPSHOT", "studio-snap-2", nlohmann::json::object())["payload"];
    const auto prep_b2 = send("STAGE_PREPARE", "studio-prep-b2", make_prep("req-prep-b2", "job_ipc_b", raw_b, snap2, man_b));
    ASSERT_EQ(prep_b2["type"], "STAGE_PREPARED");
    ASSERT_EQ(send("IMPORT_WELD_JOB", "studio-com-b2", make_commit("req-com-b2", "req-prep-b2", prep_b2["payload"], snap2, man_b))["type"],
              "WELD_JOB_IMPORTED");
    // Late START_JOB with generation 4 <= 5 (even different attempt_id) is blocked with PREFLIGHT_STALE / START_CANCELLED!
    const auto late_start = send("START_JOB", "sil-start-late",
                                 {{"allow_t1_dry_run", true}, {"execution_attempt_id", "att-other-4"}, {"operation_generation", 4ULL}},
                                 "LOCAL_SIL_HARNESS", "sil-0");
    EXPECT_EQ(late_start["type"], "ERROR");
    EXPECT_EQ(late_start["payload"].value("error_code", ""), "PREFLIGHT_STALE");
    EXPECT_EQ(late_start["payload"].value("detail", ""), "START_CANCELLED");

    // Non-dry-run rejected MODE_FORBIDDEN on transactional stage
    EXPECT_EQ(send("START_JOB", "kuka-live-start", {{"allow_t1_dry_run", false}}, "HMI_KUKA", "kuka-hmi-1")["payload"].value("error_code", ""),
              "MODE_FORBIDDEN");

    // Fresh generation 6 > 5 starts cleanly; FI-05: STAGE_PREPARE & IMPORT_WELD_JOB rejected BUSY while RUNNING!
    const auto start_b2 = send("START_JOB", "sil-start-6",
                               {{"allow_t1_dry_run", true}, {"execution_attempt_id", "att-run-6"}, {"operation_generation", 6ULL}},
                               "LOCAL_SIL_HARNESS", "sil-0");
    ASSERT_EQ(start_b2["type"], "JOB_STARTED") << start_b2.dump();
    const auto snap3 = send("GET_ACTIVE_CELL_SNAPSHOT", "studio-snap-3", nlohmann::json::object())["payload"];
    EXPECT_EQ(send("STAGE_PREPARE", "studio-busy-prep", make_prep("req-busy", "job_ipc_a", raw_a, snap3, man_a))["payload"].value("error_code", ""),
              "BUSY");
    EXPECT_EQ(send("IMPORT_WELD_JOB", "studio-busy-com", make_commit("req-busy-c", "req-prep-b2", prep_b2["payload"], snap3, man_b))["payload"].value("error_code", ""),
              "BUSY");
    while (jobs.State() == JobState::RUNNING) {
        ASSERT_EQ(jobs.StepJob(), JobStatus::OK);
        ASSERT_EQ(weld.StepWeldCycle(), dataplane::LogStatus::OK);
    }
    EXPECT_EQ(jobs.State(), JobState::COMPLETED);
    const auto exec_rcpt = send("QUERY_EXECUTION_RECEIPT", "studio-qer-6", {{"execution_attempt_id", "att-run-6"}});
    ASSERT_EQ(exec_rcpt["type"], "EXECUTION_RECEIPT") << exec_rcpt.dump();
    EXPECT_TRUE(exec_rcpt["payload"].value("is_terminal", false));
    EXPECT_EQ(exec_rcpt["payload"].value("job_state", ""), "COMPLETED");
    EXPECT_FALSE(exec_rcpt["payload"].value("hardware_validated", true));

    // Return home for FI-10 & FI-07
    ASSERT_EQ(send("START_HOMING", "hm-1", {{"speed_scale", 0.25}}, "LOCAL_SIL_HARNESS", "sil-0")["type"], "HOMING_STATE");
    ASSERT_EQ(runner.RunUntilSettled(20000ULL), MotionStatus::OK);

    // 8. FI-10: Post-commit AuditUiEvent / LogOperatorEvent / LogJobEvent failure MUST return WELD_JOB_IMPORTED (COMMITTED_AUDIT_DEGRADED),
    // install the job into JobManager (both from COMPLETED and from EMPTY), and NEVER mask as LOG_ERROR!
    jobs.ClearLoadedJob();
    ASSERT_EQ(jobs.State(), JobState::EMPTY);
    const auto snap4 = send("GET_ACTIVE_CELL_SNAPSHOT", "studio-snap-4", nlohmann::json::object())["payload"];
    const auto prep_fi10 = send("STAGE_PREPARE", "studio-prep-fi10", make_prep("req-prep-fi10", "job_ipc_a", raw_a, snap4, man_a));
    ASSERT_EQ(prep_fi10["type"], "STAGE_PREPARED") << prep_fi10.dump();
    g_inject_clock_regression.store(true);
    const auto com_fi10 = send("IMPORT_WELD_JOB", "studio-com-fi10", make_commit("req-com-fi10", "req-prep-fi10", prep_fi10["payload"], snap4, man_a));
    g_inject_clock_regression.store(false);
    ASSERT_EQ(com_fi10["type"], "WELD_JOB_IMPORTED") << com_fi10.dump();
    EXPECT_TRUE(com_fi10["payload"].value("ok", false));
    EXPECT_EQ(com_fi10["payload"].value("receipt_status", ""), "COMMITTED_AUDIT_DEGRADED");
    EXPECT_EQ(jobs.State(), JobState::PREFLIGHT_OK);
    EXPECT_EQ(jobs.Progress().job_id, "job_ipc_a");
    EXPECT_TRUE(jobs.IsCommittedDryRunOnly());
    const auto stg_fi10 = send("GET_STAGED_WELD_JOB", "studio-stg-fi10", nlohmann::json::object());
    EXPECT_TRUE(stg_fi10["payload"].value("has_staged_job", false));
    EXPECT_EQ(stg_fi10["payload"].value("job_id", ""), "job_ipc_a");
    const std::string rcpt_fi10_id = com_fi10["payload"].value("stage_receipt_id", "");
    const auto q_fi10 = send("QUERY_STAGE_RECEIPT", "studio-qr-fi10", {{"stage_receipt_id", rcpt_fi10_id}});
    ASSERT_EQ(q_fi10["type"], "STAGE_RECEIPT");
    EXPECT_EQ(q_fi10["payload"].value("receipt_status", ""), "COMMITTED_AUDIT_DEGRADED");
    EXPECT_EQ(q_fi10["payload"].value("job_state", ""), "PREFLIGHT_OK");
    // Live WELD_ARC_START (dry_run=false) MUST be rejected MODE_FORBIDDEN while transactional DRY_RUN stage is active!
    EXPECT_EQ(send("WELD_ARC_START", "kuka-live-arc", {{"dry_run", false}}, "HMI_KUKA", "kuka-hmi-1")["payload"].value("error_code", ""),
              "MODE_FORBIDDEN");

    // 9. FI-07: Tool catalog mutation invalidates active transactional stage & bumps cell_context_sha256
    ASSERT_EQ(send("UPSERT_TOOL", "kuka-upsert-aux",
                   {{"tcp_id", "aux_probe"}, {"frame_id", "base"}, {"tcp_xyz_mm", {0.0, 0.0, 120.0}}, {"tcp_rpy_rad", {0.0, 0.0, 0.0}}},
                   "HMI_KUKA", "kuka-hmi-1")["type"],
              "TOOL_SAVED");
    const auto snap5 = send("GET_ACTIVE_CELL_SNAPSHOT", "studio-snap-5", nlohmann::json::object())["payload"];
    EXPECT_NE(snap5.value("cell_context_sha256", ""), snap4.value("cell_context_sha256", ""));
    EXPECT_EQ(jobs.State(), JobState::EMPTY);
    EXPECT_FALSE(send("GET_STAGED_WELD_JOB", "studio-stg-after-tool", nlohmann::json::object())["payload"].value("has_staged_job", true));
    EXPECT_EQ(send("QUERY_STAGE_RECEIPT", "studio-qr-stale", {{"stage_receipt_id", rcpt_fi10_id}})["payload"].value("receipt_status", ""),
              "STALE");
    // Idempotent replay of a STALE receipt under audit failure MUST NOT overwrite receipt_status back to COMMITTED_AUDIT_DEGRADED!
    g_inject_clock_regression.store(true);
    const auto replay_stale = send("IMPORT_WELD_JOB", "studio-com-fi10-replay",
                                   make_commit("req-com-fi10", "req-prep-fi10", prep_fi10["payload"], snap4, man_a));
    g_inject_clock_regression.store(false);
    ASSERT_EQ(replay_stale["type"], "ERROR");
    EXPECT_EQ(send("QUERY_STAGE_RECEIPT", "studio-qr-still-stale", {{"stage_receipt_id", rcpt_fi10_id}})["payload"].value("receipt_status", ""),
              "STALE");
    // Verify degrade_tx_once appended at most 1 STAGE_AUDIT_DEGRADED frame for rcpt_fi10_id in stage_journal.jsonl!
    {
        std::ifstream jin(ws.jobs_dir / "stage_tx" / "stage_journal.jsonl", std::ios::binary);
        std::string line; std::size_t deg_frames = 0u;
        while (std::getline(jin, line)) {
            if (!line.empty() && line.find("STAGE_AUDIT_DEGRADED") != std::string::npos && line.find(rcpt_fi10_id) != std::string::npos) ++deg_frames;
        }
        EXPECT_EQ(deg_frames, 1u);
    }

    // 10. Round-2 regression guards:
    // (a) Swapping from a controller_parametric SINUSOIDAL weave stage to a fast non-weave stage MUST update ActiveRecipe!
    const std::string raw_weave = helper.BuildWeldJobJson("job_ipc_wv", 14.0, "controller_parametric");
    auto prep_wv_pl = make_prep("req-prep-wv", "job_ipc_wv", raw_weave, snap5, ShaHex("man-wv"));
    prep_wv_pl["embedded_recipe"]["recipe_id"] = "rcp_slow_weave";
    prep_wv_pl["embedded_recipe"]["travel_speed_mm_s"] = 40.0;
    prep_wv_pl["embedded_weave"] = {{"enabled", true}, {"pattern", "SINUSOIDAL"}, {"amplitude_mm", 4.0}, {"wavelength_mm", 10.0},
                                    {"lateral_dir_base", {0.0, 1.0, 0.0}}, {"weave_ownership", "controller_parametric"}};
    const auto prep_wv = send("STAGE_PREPARE", "studio-prep-wv", prep_wv_pl);
    ASSERT_EQ(prep_wv["type"], "STAGE_PREPARED") << prep_wv.dump();
    ASSERT_EQ(send("IMPORT_WELD_JOB", "studio-com-wv", make_commit("req-com-wv", "req-prep-wv", prep_wv["payload"], snap5, ShaHex("man-wv")))["type"],
              "WELD_JOB_IMPORTED");
    EXPECT_EQ(send("GET_WELD_STATE", "kuka-ws-wv", nlohmann::json::object(), "HMI_KUKA", "kuka-hmi-1")["payload"].value("recipe_id", ""),
              "rcp_slow_weave");

    const auto snap6 = send("GET_ACTIVE_CELL_SNAPSHOT", "studio-snap-6", nlohmann::json::object())["payload"];
    const std::string raw_fast = helper.BuildWeldJobJson("job_ipc_fast", 14.0);
    auto prep_fast_pl = make_prep("req-prep-fast", "job_ipc_fast", raw_fast, snap6, ShaHex("man-fast"));
    prep_fast_pl["embedded_recipe"]["recipe_id"] = "rcp_fast_cap";
    prep_fast_pl["embedded_recipe"]["travel_speed_mm_s"] = 200.0;
    const auto prep_fast = send("STAGE_PREPARE", "studio-prep-fast", prep_fast_pl);
    ASSERT_EQ(prep_fast["type"], "STAGE_PREPARED") << prep_fast.dump();
    ASSERT_EQ(send("IMPORT_WELD_JOB", "studio-com-fast", make_commit("req-com-fast", "req-prep-fast", prep_fast["payload"], snap6, ShaHex("man-fast")))["type"],
              "WELD_JOB_IMPORTED");
    EXPECT_EQ(send("GET_WELD_STATE", "kuka-ws-fast", nlohmann::json::object(), "HMI_KUKA", "kuka-hmi-1")["payload"].value("recipe_id", ""),
              "rcp_fast_cap");
    EXPECT_EQ(send("GET_STAGED_WELD_JOB", "studio-stg-fast", nlohmann::json::object())["payload"].value("active_recipe_id", ""), "rcp_fast_cap");

    // (b) Emergency STOP_JOB while RUNNING MUST stop motion even when optional tombstone fields are empty/null/malformed!
    ASSERT_EQ(send("START_JOB", "sil-start-7", {{"allow_t1_dry_run", true}, {"execution_attempt_id", "att-run-7"}, {"operation_generation", 7ULL}},
                   "LOCAL_SIL_HARNESS", "sil-0")["type"],
              "JOB_STARTED");
    ASSERT_EQ(jobs.State(), JobState::RUNNING);
    const auto stop_bad_meta = send("STOP_JOB", "sil-stop-bad-meta",
                                    {{"execution_attempt_id", ""}, {"cancel_through_generation", -5}},
                                    "LOCAL_SIL_HARNESS", "sil-0");
    ASSERT_EQ(stop_bad_meta["type"], "JOB_STOPPED") << stop_bad_meta.dump();
    EXPECT_TRUE(jobs.State() == JobState::STOPPING || jobs.State() == JobState::ABORTED);
    while (jobs.State() == JobState::STOPPING) {
        ASSERT_EQ(jobs.StepJob(), JobStatus::OK);
        ASSERT_EQ(weld.StepWeldCycle(), dataplane::LogStatus::OK);
    }
    EXPECT_EQ(jobs.State(), JobState::ABORTED);

    // (c) SET_OPERATION_MODE invalidates transactional stage cleanly & resets committed_dry_run_only_
    ASSERT_EQ(send("START_HOMING", "hm-2", {{"speed_scale", 0.25}}, "LOCAL_SIL_HARNESS", "sil-0")["type"], "HOMING_STATE");
    ASSERT_EQ(runner.RunUntilSettled(20000ULL), MotionStatus::OK);
    ASSERT_EQ(send("SET_OPERATION_MODE", "kuka-mode-auto", {{"mode", "AUTO"}}, "HMI_KUKA", "kuka-hmi-1")["type"], "OPERATION_MODE_CHANGED");
    EXPECT_FALSE(jobs.IsCommittedDryRunOnly());

    // (d) STAGE_PREPARE with malformed embedded_weave maps INVALID_PAYLOAD:invalid_embedded_weave -> INVALID_PAYLOAD
    ASSERT_EQ(send("SET_OPERATION_MODE", "kuka-mode-t1", {{"mode", "MANUAL_T1"}}, "HMI_KUKA", "kuka-hmi-1")["type"], "OPERATION_MODE_CHANGED");
    const auto snap7 = send("GET_ACTIVE_CELL_SNAPSHOT", "studio-snap-7", nlohmann::json::object())["payload"];
    auto prep_bad_wv = make_prep("req-prep-bad-wv", "job_ipc_fast", raw_fast, snap7, ShaHex("man-bad-wv"));
    prep_bad_wv["embedded_weave"] = {{"enabled", true}, {"pattern", "NO_SUCH_PATTERN"}, {"amplitude_mm", 2.0}, {"wavelength_mm", 8.0}};
    const auto bad_wv_res = send("STAGE_PREPARE", "studio-prep-bad-wv", prep_bad_wv);
    ASSERT_EQ(bad_wv_res["type"], "ERROR") << bad_wv_res.dump();
    EXPECT_EQ(bad_wv_res["payload"].value("error_code", ""), "INVALID_PAYLOAD");
}
}  // namespace

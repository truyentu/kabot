// R3 Atomicity, Crash Recovery, Fault Injection, Property, Fuzz & Timing Suite (AI-TEACH-01-SH10).
// Locked designs: D1-A (hash-chained framed journal + 4-stage OS sync), D2-A (torn-tail quarantine / interior-tamper lock / lost-response reconciliation / 0 auto-replay),
//                 D3-A (0 TeachingApprovalTransaction.hpp edits, 0 RTTI, E-stop precedence independent of disk full).
#include "robotcontroller/planning/TeachingTransactionJournal.hpp"
#include "robotcontroller/planning/ApprovedSkillTemplateRegistry.hpp"
#include "robotcontroller/planning/CellSafetyPayloadAndBundle.hpp"
#include <gtest/gtest.h>
#include <nlohmann/json.hpp>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <map>
#include <mutex>
#include <set>
#include <sstream>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

namespace robotcontroller::planning {
namespace {

constexpr uint64_t kBaseNowNs = 2000000000000ULL;
std::atomic<uint64_t> g_dir_seq{1ULL};

std::string MakeHex64(char fill) { return std::string(64u, fill); }

std::filesystem::path MakeUniqueScratchDir(std::string_view tag) {
    const auto base = std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) / "sh10_atomicity";
    std::error_code ec; std::filesystem::create_directories(base, ec);
    const uint64_t id = g_dir_seq.fetch_add(1ULL, std::memory_order_relaxed);
    const auto now_ns = static_cast<uint64_t>(std::chrono::steady_clock::now().time_since_epoch().count());
    const auto dir = base / (std::string(tag) + "_" + std::to_string(id) + "_" + std::to_string(now_ns));
    std::filesystem::create_directories(dir, ec);
    return dir;
}

TeachingExecutionPins MakeValidPins(char seed = 'a') {
    TeachingExecutionPins p{};
    p.scene_geometry_hash = MakeHex64(seed);
    p.recipe_content_hash = MakeHex64(static_cast<char>(seed == 'f' ? '1' : seed + 1));
    p.robot_package_hash = MakeHex64('2');
    p.skill_catalog_hash = MakeHex64('3');
    p.verification_policy_hash = MakeHex64('4');
    p.calibration_content_hash = MakeHex64('5');
    p.execution_backend = kTeachingArtifactBackendSimOnly;
    return p;
}

TeachingApprovalLiveSnapshot MakeValidLive(uint64_t now_ns = kBaseNowNs, uint64_t boot_epoch = 10ULL, char pin_seed = 'a') {
    TeachingApprovalLiveSnapshot s{};
    s.hmi_session_authenticated = true;
    s.principal_kind = TeachingHmiPrincipalKind::HMI_COBOT;
    s.authenticated_client_id = "hmi_cobot_01";
    s.operator_session_id = "sess_expert_01";
    s.has_verified_role = true;
    s.user_role = ipc::AuthRole::EXPERT;
    s.role_auth_source = ipc::RoleAuthSource::CONFIGURED;
    s.operation_mode = jobs::OperationMode::MANUAL_T1;
    s.strict_mastership_policy = true;
    s.mastership_active = true;
    s.mastership_owner_client_id = "hmi_cobot_01";
    s.mastership_epoch = 7ULL;
    s.mastership_remaining_ttl_ms = 5000ULL;
    s.daemon_boot_epoch = boot_epoch;
    s.current_world_id = "cell_b22_sim";
    s.current_world_revision = 42ULL;
    s.current_pins = MakeValidPins(pin_seed);
    s.payload_verified = true;
    s.safety_fault_active = false;
    s.estop_active = false;
    s.active_motion = false;
    s.live_arc_active = false;
    s.audit_available = true;
    s.now_monotonic_ns = now_ns;
    return s;
}

TeachingApprovalBeginRequest MakeValidBegin(std::string op_id, std::string tpl_id = "tpl_sh10_b22", char pin_seed = 'a') {
    TeachingApprovalBeginRequest r{};
    r.operation_id = std::move(op_id);
    r.template_id = std::move(tpl_id);
    r.draft_sha256 = MakeHex64('7');
    r.preview_hash = MakeHex64('8');
    r.trajectory_digest_sha256 = MakeHex64('9');
    r.world_id = "cell_b22_sim";
    r.world_revision = 42ULL;
    r.draft_revision = 3ULL;
    r.requested_ttl_ns = kDefaultTeachingApprovalTtlNs;
    r.expected_pins = MakeValidPins(pin_seed);
    r.operation_state = TeachingApprovalState::PREVIEW_READY;
    r.preview_verified_pass = true;
    return r;
}

TeachingApprovalCommitRequest MakeValidCommit(const TeachingApprovalBeginResult& br, const SkillTemplateRecord* tpl = nullptr) {
    TeachingApprovalCommitRequest c{};
    c.approval_id = br.transaction.approval_id;
    c.operation_id = br.transaction.operation_id;
    c.preview_hash = br.transaction.preview_hash;
    c.one_time_challenge = br.one_time_challenge;
    c.expected_draft_revision = br.transaction.draft_revision;
    c.template_record = tpl;
    return c;
}

SkillTemplateRecord MakeValidV11TemplateRecord(std::string tpl_id, const TeachingExecutionPins& pins) {
    const std::string raw_sf = R"({"schema_version":"skill-flow/1.0","program_id":"sf_sh10_b22","module_name":"B22_SH10","nodes":[{"type":"lin","node_id":"n_app","target_xyz_rpy_mm_rad":[520.0,0.0,320.0,3.141592653589793,0.0,0.0],"speed_mm_s":100.0}]})";
    std::string canon_sf, sf_sha, det;
    const auto hst = ComputeTeachingNativeSkillFlowHash(raw_sf, canon_sf, sf_sha, &det);
    EXPECT_EQ(hst, TeachingHashStatus::OK) << det;
    SkillTemplateRecord rec{};
    rec.status = SkillTemplateStatus::VERIFIED_OFFLINE;
    rec.saved_revision = 1ULL;
    rec.approved_ts_ms = 0;
    auto& m = rec.manifest;
    m.schema_version = kSkillTemplateSchemaV11;
    m.template_id = std::move(tpl_id);
    m.skill_flow_json = canon_sf;
    m.skill_flow_canonical_sha256 = sf_sha;
    m.robot_model_id = "ma2010";
    m.tcp_id = "torch_mig_01";
    m.tcp_revision = 1ULL;
    m.workpiece_frame_id = "wp_b22";
    m.workpiece_frame_revision = 2ULL;
    m.sensor_calibration_id = "calib_b22";
    m.sensor_calib_revision = 3ULL;
    m.workspace_zones_revision = 4ULL;
    m.payload_id = "payload_torch";
    m.payload_revision = 5ULL;
    m.approved_perception_model_hashes = {MakeHex64('c')};
    m.teaching_pins = pins;
    return rec;
}

std::string ReadWholeFile(const std::filesystem::path& p) {
    std::ifstream in(p, std::ios::binary);
    std::ostringstream ss; ss << in.rdbuf(); return ss.str();
}

void WriteWholeFile(const std::filesystem::path& p, std::string_view data) {
    std::error_code ec; std::filesystem::create_directories(p.parent_path(), ec);
    std::ofstream out(p, std::ios::binary | std::ios::trunc);
    out.write(data.data(), static_cast<std::streamsize>(data.size()));
    out.flush();
}

std::size_t CountFilesInDir(const std::filesystem::path& dir) {
    std::error_code ec;
    if (!std::filesystem::exists(dir, ec)) return 0u;
    std::size_t n = 0u;
    for (const auto& de : std::filesystem::directory_iterator(dir, ec)) { if (!ec && de.is_regular_file(ec)) ++n; }
    return n;
}

// Real-disk fault-injecting wrapper around DefaultOsStorageOps() (0 guard bypass).
class FaultInjectingStorage final : public ITeachingJournalStorageOps {
public:
    TeachingJournalStage fail_stage = TeachingJournalStage::NONE;
    TeachingJournalStatus fail_status = TeachingJournalStatus::DISK_FULL;
    std::size_t torn_write_prefix_bytes = 0u;
    bool fail_all_writes = false;
    bool corrupt_next_readback = false;
    std::function<void(TeachingJournalStage)> on_before_stage;
    std::function<void(TeachingJournalStage)> on_after_stage;

    TeachingJournalStatus AppendAndSync(TeachingJournalStage stage, const std::filesystem::path& path, std::string_view bytes, std::string* out_detail) noexcept override {
        if (on_before_stage) on_before_stage(stage);
        if (fail_all_writes || stage == fail_stage) {
            if (torn_write_prefix_bytes > 0u && torn_write_prefix_bytes < bytes.size()) {
                (void)TeachingTransactionJournal::DefaultOsStorageOps().AppendAndSync(stage, path, bytes.substr(0u, torn_write_prefix_bytes), nullptr);
            }
            if (out_detail != nullptr) *out_detail = "injected_append_fault";
            return fail_status;
        }
        const auto st = TeachingTransactionJournal::DefaultOsStorageOps().AppendAndSync(stage, path, bytes, out_detail);
        if (on_after_stage) on_after_stage(stage);
        return st;
    }
    TeachingJournalStatus WriteAtomicAndSync(TeachingJournalStage stage, const std::filesystem::path& target_path, std::string_view bytes, std::string* out_detail) noexcept override {
        if (on_before_stage) on_before_stage(stage);
        if (fail_all_writes || stage == fail_stage) {
            if (out_detail != nullptr) *out_detail = "injected_atomic_write_fault";
            return fail_status;
        }
        const auto st = TeachingTransactionJournal::DefaultOsStorageOps().WriteAtomicAndSync(stage, target_path, bytes, out_detail);
        if (on_after_stage) on_after_stage(stage);
        return st;
    }
    TeachingJournalStatus ReadRegularFile(const std::filesystem::path& path, std::size_t max_bytes, std::string& out_bytes, std::string* out_detail) noexcept override {
        const auto st = TeachingTransactionJournal::DefaultOsStorageOps().ReadRegularFile(path, max_bytes, out_bytes, out_detail);
        if (st == TeachingJournalStatus::OK && corrupt_next_readback && !out_bytes.empty()) {
            corrupt_next_readback = false;
            out_bytes[0] = (out_bytes[0] == '{') ? ' ' : '{';
        }
        return st;
    }
    TeachingJournalStatus MoveToQuarantine(const std::filesystem::path& src_path, const std::filesystem::path& dst_path, std::string* out_detail) noexcept override {
        if (fail_all_writes || fail_stage == TeachingJournalStage::QUARANTINE_MOVE) {
            if (out_detail != nullptr) *out_detail = "injected_quarantine_move_fault";
            return fail_status;
        }
        return TeachingTransactionJournal::DefaultOsStorageOps().MoveToQuarantine(src_path, dst_path, out_detail);
    }
};

// Pure in-memory storage ops for 12,000-iteration fuzzing of real RunTeachingJournalRecovery (fast, deterministic).
class InMemoryStorage final : public ITeachingJournalStorageOps {
public:
    std::map<std::string, std::string> files;
    static std::string Key(const std::filesystem::path& p) { return p.lexically_normal().generic_string(); }
    TeachingJournalStatus AppendAndSync(TeachingJournalStage, const std::filesystem::path& path, std::string_view bytes, std::string*) noexcept override {
        files[Key(path)].append(bytes.data(), bytes.size()); return TeachingJournalStatus::OK;
    }
    TeachingJournalStatus WriteAtomicAndSync(TeachingJournalStage, const std::filesystem::path& target_path, std::string_view bytes, std::string*) noexcept override {
        files[Key(target_path)].assign(bytes.data(), bytes.size()); return TeachingJournalStatus::OK;
    }
    TeachingJournalStatus ReadRegularFile(const std::filesystem::path& path, std::size_t max_bytes, std::string& out_bytes, std::string*) noexcept override {
        out_bytes.clear();
        const auto it = files.find(Key(path));
        if (it == files.end()) return TeachingJournalStatus::NOT_FOUND;
        if (it->second.size() > max_bytes) return TeachingJournalStatus::CORRUPT_JOURNAL;
        out_bytes = it->second; return TeachingJournalStatus::OK;
    }
    TeachingJournalStatus MoveToQuarantine(const std::filesystem::path& src_path, const std::filesystem::path& dst_path, std::string*) noexcept override {
        const auto it = files.find(Key(src_path));
        if (it == files.end()) return TeachingJournalStatus::NOT_FOUND;
        files[Key(dst_path)] = std::move(it->second);
        files.erase(it); return TeachingJournalStatus::OK;
    }
};

uint64_t NextRng(uint64_t& s) noexcept {
    s ^= s << 13; s ^= s >> 7; s ^= s << 17; return s;
}

double Percentile(std::vector<double> v, double p) {
    if (v.empty()) return 0.0;
    std::sort(v.begin(), v.end());
    const std::size_t idx = static_cast<std::size_t>((p / 100.0) * static_cast<double>(v.size() - 1u));
    return v[(std::min)(idx, v.size() - 1u)];
}

// ============================================================================
// UNIT 1: Unrecovered fail-closed, 4-stage atomic commit (with & without v1.1),
//         zero-secret disk scan, restart recovery & lost-response reconciliation
// ============================================================================
TEST(TeachingApprovalAtomicityR3, Unit1_AtomicHappyPathV11ManifestFreezeAndLostResponseReconciliation) {
    const auto jdir = MakeUniqueScratchDir("unit1_happy");
    std::string det;

    // 1. Unrecovered journal MUST fail closed before Recover() runs.
    {
        TeachingTransactionJournal journal(jdir);
        EXPECT_FALSE(journal.IsReadyForMutation());
        EXPECT_TRUE(journal.IsRecoveryRequired());
        EXPECT_FALSE(journal.IsJournalCorrupt());
        TeachingApprovalTransactionManager mgr(&journal);
        auto live = MakeValidLive(kBaseNowNs, 10ULL);
        TeachingApprovalBeginResult br{};
        EXPECT_EQ(mgr.BeginApproval(MakeValidBegin("op_before_recover"), live, br, &det), TeachingApprovalStatus::AUDIT_UNAVAILABLE);
        EXPECT_TRUE(br.one_time_challenge.empty());
    }

    // 2. Clean startup Recover(boot=10), commit op1 (v1.0 approved-record), commit op2 (real SH08 v1.1 manifest),
    //    leave op3 in REVIEW_OPEN (BEGIN_ONLY), reject op4.
    std::string aid1, rid1, ch1, aid2, rid2, ch2, aid3, ch3, aid4, ch4;
    {
        TeachingTransactionJournal journal(jdir);
        TeachingJournalRecoveryReport rep{};
        ASSERT_EQ(journal.Recover(10ULL, rep, &det), TeachingJournalStatus::OK) << det;
        EXPECT_FALSE(rep.recovery_required);
        EXPECT_FALSE(rep.journal_corrupt);
        EXPECT_FALSE(rep.auto_replay_authorized);
        EXPECT_TRUE(journal.IsReadyForMutation());

        TeachingApprovalTransactionManager mgr(&journal);
        auto live = MakeValidLive(kBaseNowNs, 10ULL);

        // op1: standard approved record
        TeachingApprovalBeginResult br1{}; TeachingApprovalTransaction app1{};
        ASSERT_EQ(mgr.BeginApproval(MakeValidBegin("op_happy_01", "tpl_01"), live, br1, &det), TeachingApprovalStatus::OK) << det;
        aid1 = br1.transaction.approval_id; ch1 = br1.one_time_challenge;
        live.now_monotonic_ns += 5000000ULL;
        ASSERT_EQ(mgr.CommitApproval(MakeValidCommit(br1), live, app1, &det), TeachingApprovalStatus::OK) << det;
        rid1 = app1.audit_receipt_id;
        EXPECT_EQ(app1.state, TeachingApprovalState::APPROVED);
        EXPECT_FALSE(rid1.empty());

        // op2: with real SH08 skill-template/1.1 SkillTemplateRecord frozen atomically
        auto tpl_v11 = MakeValidV11TemplateRecord("tpl_v11_02", live.current_pins);
        TeachingApprovalBeginResult br2{}; TeachingApprovalTransaction app2{};
        auto beg2 = MakeValidBegin("op_happy_02", "tpl_v11_02");
        beg2.template_record = &tpl_v11;
        live.now_monotonic_ns += 5000000ULL;
        ASSERT_EQ(mgr.BeginApproval(beg2, live, br2, &det), TeachingApprovalStatus::OK) << det;
        aid2 = br2.transaction.approval_id; ch2 = br2.one_time_challenge;
        live.now_monotonic_ns += 5000000ULL;
        ASSERT_EQ(mgr.CommitApproval(MakeValidCommit(br2, &tpl_v11), live, app2, &det), TeachingApprovalStatus::OK) << det;
        rid2 = app2.audit_receipt_id;
        EXPECT_EQ(app2.state, TeachingApprovalState::APPROVED);

        // Verify frozen v1.1 parses cleanly via SH08 strict parser as APPROVED_FROZEN!
        std::string frozen_v11_json, rcpt_v11_json;
        ASSERT_EQ(journal.ReadVerifiedFrozenRecord(aid2, frozen_v11_json, &det), TeachingJournalStatus::OK) << det;
        ASSERT_EQ(journal.ReadVerifiedReceipt(aid2, rcpt_v11_json, &det), TeachingJournalStatus::OK) << det;
        SkillTemplateRecord parsed_v11{};
        ASSERT_EQ(ParseTeachingManifestV11RecordJson(frozen_v11_json, "tpl_v11_02", parsed_v11, &det), TemplateGateStatus::OK) << det;
        EXPECT_EQ(parsed_v11.status, SkillTemplateStatus::APPROVED_FROZEN);
        EXPECT_TRUE(IsValidTeachingSha256Hex64(parsed_v11.manifest.template_sha256));

        // op3: left REVIEW_OPEN across simulated daemon restart
        TeachingApprovalBeginResult br3{};
        live.now_monotonic_ns += 5000000ULL;
        ASSERT_EQ(mgr.BeginApproval(MakeValidBegin("op_open_before_crash", "tpl_03"), live, br3, &det), TeachingApprovalStatus::OK) << det;
        aid3 = br3.transaction.approval_id; ch3 = br3.one_time_challenge;

        // op4: rejected cleanly
        TeachingApprovalBeginResult br4{}; TeachingApprovalTransaction rej4{};
        live.now_monotonic_ns += 5000000ULL;
        ASSERT_EQ(mgr.BeginApproval(MakeValidBegin("op_rejected_04", "tpl_04"), live, br4, &det), TeachingApprovalStatus::OK) << det;
        aid4 = br4.transaction.approval_id; ch4 = br4.one_time_challenge;
        live.now_monotonic_ns += 5000000ULL;
        ASSERT_EQ(mgr.RejectApproval(TeachingApprovalRejectRequest{aid4, "op_rejected_04", "operator_declined_preview"}, live, rej4, &det), TeachingApprovalStatus::OK) << det;
        EXPECT_EQ(rej4.state, TeachingApprovalState::REJECTED);
    }

    // 3. Hard security check: ZERO plaintext challenges or secret keys anywhere on disk!
    std::size_t scanned_files = 0u;
    for (const auto& de : std::filesystem::recursive_directory_iterator(jdir)) {
        if (!de.is_regular_file()) continue;
        ++scanned_files;
        const std::string body = ReadWholeFile(de.path());
        EXPECT_EQ(body.find(ch1), std::string::npos) << de.path();
        EXPECT_EQ(body.find(ch2), std::string::npos) << de.path();
        EXPECT_EQ(body.find(ch3), std::string::npos) << de.path();
        EXPECT_EQ(body.find(ch4), std::string::npos) << de.path();
        EXPECT_EQ(body.find("one_time_challenge"), std::string::npos) << de.path();
        EXPECT_EQ(body.find("mastership_token"), std::string::npos) << de.path();
        EXPECT_EQ(body.find("challenge_digest"), std::string::npos) << de.path();
    }
    EXPECT_GE(scanned_files, 5u);

    // 4. Daemon restart (boot_epoch=11): Lost-response reconciliation + 0 auto-replay + 0 double-commit!
    {
        TeachingTransactionJournal journal2(jdir);
        TeachingJournalRecoveryReport rep2{};
        ASSERT_EQ(journal2.Recover(11ULL, rep2, &det), TeachingJournalStatus::OK) << det;
        EXPECT_FALSE(rep2.recovery_required);
        EXPECT_FALSE(rep2.journal_corrupt);
        EXPECT_FALSE(rep2.auto_replay_authorized);
        EXPECT_EQ(rep2.committed_count, 2u);
        EXPECT_EQ(rep2.rejected_count, 1u);
        EXPECT_EQ(rep2.invalidated_count, 1u);
        EXPECT_EQ(rep2.quarantined_count, 0u);

        TeachingRecoveredApprovalRecord rec1{}, rec2{}, rec3{}, rec4{};
        ASSERT_EQ(journal2.FindCommittedReceiptByApprovalId(aid1, rec1), TeachingJournalStatus::OK);
        EXPECT_EQ(rec1.audit_receipt_id, rid1);
        EXPECT_FALSE(rec1.auto_replay_authorized);
        EXPECT_FALSE(rec1.live_permission_valid);

        ASSERT_EQ(journal2.FindCommittedReceiptByApprovalId(aid2, rec2), TeachingJournalStatus::OK);
        EXPECT_EQ(rec2.audit_receipt_id, rid2);
        EXPECT_FALSE(rec2.auto_replay_authorized);
        EXPECT_FALSE(rec2.live_permission_valid);

        ASSERT_EQ(journal2.FindLatestRecordByOperationId("op_open_before_crash", rec3), TeachingJournalStatus::OK);
        EXPECT_EQ(rec3.state, TeachingRecoveredRecordState::INVALIDATED);
        EXPECT_EQ(rec3.invalidation_reason, TeachingInvalidationReason::DAEMON_RESTART);
        EXPECT_EQ(journal2.FindCommittedReceiptByApprovalId(aid3, rec3), TeachingJournalStatus::NOT_FOUND);

        ASSERT_EQ(journal2.FindLatestRecordByOperationId("op_rejected_04", rec4), TeachingJournalStatus::OK);
        EXPECT_EQ(rec4.state, TeachingRecoveredRecordState::REJECTED);
        EXPECT_EQ(rec4.reject_reason_code, "operator_declined_preview");

        // Double-commit on already-committed op1 MUST be rejected fail-closed after restart!
        TeachingApprovalTransactionManager mgr2(&journal2);
        auto live2 = MakeValidLive(kBaseNowNs + 90000000ULL, 11ULL);
        TeachingApprovalBeginResult dup_br{};
        EXPECT_EQ(mgr2.BeginApproval(MakeValidBegin("op_happy_01", "tpl_01"), live2, dup_br, &det), TeachingApprovalStatus::REVISION_CAS_CONFLICT);
        EXPECT_TRUE(dup_br.one_time_challenge.empty());

        // Previously rejected op4 CAN start a fresh review with a new approval_id!
        TeachingApprovalBeginResult fresh_br{};
        ASSERT_EQ(mgr2.BeginApproval(MakeValidBegin("op_rejected_04", "tpl_04"), live2, fresh_br, &det), TeachingApprovalStatus::OK) << det;
        EXPECT_NE(fresh_br.transaction.approval_id, aid4);
    }
}

// ============================================================================
// UNIT 2: Deterministic Crash & Disk-Full Fault Matrix Across Every Stage 0..4
// ============================================================================
TEST(TeachingApprovalAtomicityR3, Unit2_EveryStageCrashAndDiskFullFaultMatrixQuarantinesIncompleteRecords) {
    struct Case {
        const char* name;
        TeachingJournalStage fail_stage;
        bool expect_quarantined_intent;
        std::size_t expect_orphan_files_min;
    };
    const std::vector<Case> cases = {
        {"fail_intent", TeachingJournalStage::APPEND_COMMIT_INTENT, false, 0u},
        {"fail_audit", TeachingJournalStage::APPEND_AUDIT, true, 0u},
        {"fail_frozen", TeachingJournalStage::WRITE_FROZEN_RECORD, true, 0u},
        {"fail_receipt", TeachingJournalStage::WRITE_APPROVAL_RECEIPT, true, 1u},
        {"fail_committed_marker", TeachingJournalStage::APPEND_COMMITTED_MARKER, true, 2u},
    };

    for (const auto& c : cases) {
        const auto jdir = MakeUniqueScratchDir(std::string("unit2_") + c.name);
        FaultInjectingStorage storage;
        std::string det, failed_aid;

        {
            TeachingTransactionJournal journal(jdir, &storage);
            TeachingJournalRecoveryReport rep{};
            ASSERT_EQ(journal.Recover(20ULL, rep, &det), TeachingJournalStatus::OK) << c.name;
            TeachingApprovalTransactionManager mgr(&journal);
            auto live = MakeValidLive(kBaseNowNs, 20ULL);

            // Commit a clean baseline tx first to verify isolation of prior commits.
            TeachingApprovalBeginResult br0{}; TeachingApprovalTransaction app0{};
            ASSERT_EQ(mgr.BeginApproval(MakeValidBegin("op_clean_base"), live, br0, &det), TeachingApprovalStatus::OK);
            live.now_monotonic_ns += 5000000ULL;
            ASSERT_EQ(mgr.CommitApproval(MakeValidCommit(br0), live, app0, &det), TeachingApprovalStatus::OK);

            // Now arm fault on target stage for tx1.
            TeachingApprovalBeginResult br1{}; TeachingApprovalTransaction app1{};
            live.now_monotonic_ns += 5000000ULL;
            ASSERT_EQ(mgr.BeginApproval(MakeValidBegin("op_faulted_tx"), live, br1, &det), TeachingApprovalStatus::OK);
            failed_aid = br1.transaction.approval_id;
            storage.fail_stage = c.fail_stage;
            storage.fail_status = TeachingJournalStatus::DISK_FULL;

            live.now_monotonic_ns += 5000000ULL;
            EXPECT_EQ(mgr.CommitApproval(MakeValidCommit(br1), live, app1, &det), TeachingApprovalStatus::PERSISTENCE_FAILED) << c.name;
            EXPECT_TRUE(app1.approval_id.empty()) << c.name;
            EXPECT_FALSE(journal.IsReadyForMutation()) << c.name;

            TeachingApprovalTransaction stored{};
            ASSERT_EQ(mgr.GetTransaction(failed_aid, stored), TeachingApprovalStatus::OK);
            EXPECT_EQ(stored.state, TeachingApprovalState::INVALIDATED) << c.name;
            EXPECT_EQ(stored.invalidation_reason, TeachingInvalidationReason::PERSISTENCE_ERROR) << c.name;
            EXPECT_TRUE(stored.challenge_consumed) << c.name;
            EXPECT_EQ(stored.committed_at_monotonic_ns, 0ULL) << c.name;

            // Further mutations MUST fail closed before recovery!
            TeachingApprovalBeginResult blocked_br{};
            live.now_monotonic_ns += 5000000ULL;
            EXPECT_EQ(mgr.BeginApproval(MakeValidBegin("op_blocked_until_recover"), live, blocked_br, &det), TeachingApprovalStatus::AUDIT_UNAVAILABLE) << c.name;
        }

        // Simulate daemon restart #1 with clean disk: MUST quarantine incomplete intent & orphan files, keep clean baseline tx!
        {
            TeachingTransactionJournal j_rec(jdir);
            TeachingJournalRecoveryReport rep{};
            const auto rst = j_rec.Recover(21ULL, rep, &det);
            EXPECT_EQ(rep.committed_count, 1u) << c.name;
            EXPECT_FALSE(rep.journal_corrupt) << c.name;
            EXPECT_FALSE(rep.auto_replay_authorized) << c.name;
            if (c.expect_quarantined_intent) {
                EXPECT_EQ(rst, TeachingJournalStatus::RECOVERY_REQUIRED) << c.name;
                EXPECT_TRUE(rep.recovery_required) << c.name;
                EXPECT_EQ(rep.quarantined_count, 1u) << c.name;
                EXPECT_GE(rep.orphan_files_quarantined, c.expect_orphan_files_min) << c.name;
                TeachingRecoveredApprovalRecord qrec{};
                ASSERT_EQ(j_rec.FindLatestRecordByOperationId("op_faulted_tx", qrec), TeachingJournalStatus::OK);
                EXPECT_EQ(qrec.state, TeachingRecoveredRecordState::QUARANTINED_INCOMPLETE) << c.name;
                EXPECT_EQ(j_rec.FindCommittedReceiptByApprovalId(failed_aid, qrec), TeachingJournalStatus::NOT_FOUND) << c.name;
                // Quarantined operation MUST remain blocked from re-approval!
                TeachingApprovalTransactionManager mgr2(&j_rec);
                auto live2 = MakeValidLive(kBaseNowNs + 80000000ULL, 21ULL);
                TeachingApprovalBeginResult retry_q{};
                EXPECT_EQ(mgr2.BeginApproval(MakeValidBegin("op_faulted_tx"), live2, retry_q, &det), TeachingApprovalStatus::REVISION_CAS_CONFLICT) << c.name;
            } else {
                EXPECT_EQ(rst, TeachingJournalStatus::OK) << c.name;
                EXPECT_EQ(rep.quarantined_count, 0u) << c.name;
                EXPECT_EQ(rep.invalidated_count, 1u) << c.name;
            }
            // Active frozen/ and receipts/ directories MUST ONLY hold the 1 valid committed baseline!
            EXPECT_EQ(CountFilesInDir(jdir / "frozen"), 1u) << c.name;
            EXPECT_EQ(CountFilesInDir(jdir / "receipts"), 1u) << c.name;
        }

        // Restart #2: recovery MUST be idempotent and return clean OK with 0 new quarantine actions!
        {
            TeachingTransactionJournal j_rec2(jdir);
            TeachingJournalRecoveryReport rep2{};
            EXPECT_EQ(j_rec2.Recover(22ULL, rep2, &det), TeachingJournalStatus::OK) << c.name << " " << det;
            EXPECT_FALSE(rep2.recovery_required) << c.name;
            EXPECT_EQ(rep2.committed_count, 1u) << c.name;
            EXPECT_EQ(rep2.quarantined_count, c.expect_quarantined_intent ? 1u : 0u) << c.name;
        }
    }

    // Also verify DISK_FULL on APPEND_BEGIN, APPEND_REJECTED, and corrupted artifact readback before COMMITTED!
    {
        std::string det;
        const auto jdir = MakeUniqueScratchDir("unit2_begin_reject_readback");
        FaultInjectingStorage storage;
        TeachingTransactionJournal journal(jdir, &storage);
        TeachingJournalRecoveryReport rep{};
        ASSERT_EQ(journal.Recover(30ULL, rep, &det), TeachingJournalStatus::OK);
        TeachingApprovalTransactionManager mgr(&journal);
        auto live = MakeValidLive(kBaseNowNs, 30ULL);

        // DISK_FULL on BEGIN -> fails closed + challenge wiped + 0 ghost records in manager!
        storage.fail_stage = TeachingJournalStage::APPEND_BEGIN;
        TeachingApprovalBeginResult br_fail{};
        EXPECT_EQ(mgr.BeginApproval(MakeValidBegin("op_begin_diskfull"), live, br_fail, &det), TeachingApprovalStatus::PERSISTENCE_FAILED);
        EXPECT_TRUE(br_fail.one_time_challenge.empty());
        TeachingApprovalTransaction ghost{};
        EXPECT_EQ(mgr.FindLatestForOperation("op_begin_diskfull", ghost), TeachingApprovalStatus::NOT_FOUND);
        storage.fail_stage = TeachingJournalStage::NONE;
        ASSERT_EQ(journal.Recover(30ULL, rep, &det), TeachingJournalStatus::OK);

        // DISK_FULL on REJECT -> fails closed in RAM too (INVALIDATED/PERSISTENCE_ERROR, challenge_consumed=true)!
        TeachingApprovalBeginResult br_rej{}; TeachingApprovalTransaction out_rej{};
        live.now_monotonic_ns += 5000000ULL;
        ASSERT_EQ(mgr.BeginApproval(MakeValidBegin("op_reject_diskfull"), live, br_rej, &det), TeachingApprovalStatus::OK);
        storage.fail_stage = TeachingJournalStage::APPEND_REJECTED;
        live.now_monotonic_ns += 5000000ULL;
        EXPECT_EQ(mgr.RejectApproval(TeachingApprovalRejectRequest{br_rej.transaction.approval_id, "op_reject_diskfull", "operator_cancel"}, live, out_rej, &det), TeachingApprovalStatus::PERSISTENCE_FAILED);
        EXPECT_TRUE(out_rej.approval_id.empty());
        TeachingApprovalTransaction rej_stored{};
        ASSERT_EQ(mgr.GetTransaction(br_rej.transaction.approval_id, rej_stored), TeachingApprovalStatus::OK);
        EXPECT_EQ(rej_stored.state, TeachingApprovalState::INVALIDATED);
        EXPECT_EQ(rej_stored.invalidation_reason, TeachingInvalidationReason::PERSISTENCE_ERROR);
        EXPECT_TRUE(rej_stored.challenge_consumed);
        storage.fail_stage = TeachingJournalStage::NONE;
        ASSERT_EQ(journal.Recover(30ULL, rep, &det), TeachingJournalStatus::OK);

        // IO_ERROR (SYNC_FAIL) on WRITE_FROZEN_RECORD + IO_ERROR during Recover(RECOVERY_ROTATE) -> fail closed!
        TeachingApprovalBeginResult br_io{}; TeachingApprovalTransaction out_io{};
        live.now_monotonic_ns += 5000000ULL;
        ASSERT_EQ(mgr.BeginApproval(MakeValidBegin("op_sync_fail"), live, br_io, &det), TeachingApprovalStatus::OK);
        storage.fail_stage = TeachingJournalStage::WRITE_FROZEN_RECORD;
        storage.fail_status = TeachingJournalStatus::IO_ERROR;
        live.now_monotonic_ns += 5000000ULL;
        EXPECT_EQ(mgr.CommitApproval(MakeValidCommit(br_io), live, out_io, &det), TeachingApprovalStatus::PERSISTENCE_FAILED);
        storage.fail_stage = TeachingJournalStage::RECOVERY_ROTATE;
        EXPECT_EQ(journal.Recover(31ULL, rep, &det), TeachingJournalStatus::IO_ERROR);
        EXPECT_FALSE(journal.IsReadyForMutation());
        EXPECT_TRUE(journal.IsRecoveryRequired());
        storage.fail_stage = TeachingJournalStage::NONE;
        storage.fail_status = TeachingJournalStatus::DISK_FULL;
        ASSERT_EQ(journal.Recover(31ULL, rep, &det), TeachingJournalStatus::RECOVERY_REQUIRED);
        EXPECT_TRUE(journal.IsReadyForMutation());
        EXPECT_FALSE(journal.IsRecoveryRequired());

        // Corrupted readback SHA-256 before APPEND_COMMITTED_MARKER -> rejected before commit marker!
        TeachingApprovalBeginResult br_rb{}; TeachingApprovalTransaction out_rb{};
        live.now_monotonic_ns += 5000000ULL;
        ASSERT_EQ(mgr.BeginApproval(MakeValidBegin("op_bad_readback"), live, br_rb, &det), TeachingApprovalStatus::OK);
        storage.corrupt_next_readback = true;
        live.now_monotonic_ns += 5000000ULL;
        EXPECT_EQ(mgr.CommitApproval(MakeValidCommit(br_rb), live, out_rb, &det), TeachingApprovalStatus::PERSISTENCE_FAILED);
        EXPECT_EQ(det, "artifact_readback_sha256_mismatch");
        EXPECT_TRUE(out_rb.approval_id.empty());

        // CommitApproval & RejectApproval MUST be blocked with AUDIT_UNAVAILABLE on unrecovered / corrupt / faulted journal!
        TeachingTransactionJournal unrec_j(MakeUniqueScratchDir("unit2_unrec_ops"));
        TeachingApprovalTransactionManager mgr_unrec(&unrec_j);
        TeachingApprovalTransaction dummy_out{};
        EXPECT_EQ(mgr_unrec.RejectApproval(TeachingApprovalRejectRequest{"appr_0123456789abcdef0123456789abcdef", "op_x", "cancel"}, live, dummy_out, &det), TeachingApprovalStatus::AUDIT_UNAVAILABLE);
        // After the corrupted readback fault above, journal is pending recovery -> CommitApproval on an already-open tx returns AUDIT_UNAVAILABLE!
        ASSERT_EQ(journal.Recover(32ULL, rep, &det), TeachingJournalStatus::RECOVERY_REQUIRED);
        TeachingApprovalBeginResult br_unrec{};
        live.now_monotonic_ns += 5000000ULL;
        ASSERT_EQ(mgr.BeginApproval(MakeValidBegin("op_commit_after_corrupt"), live, br_unrec, &det), TeachingApprovalStatus::OK);
        WriteWholeFile(jdir / "approval_journal.jsonl", "\xEF\xBB\xBF" "corrupt\n");
        EXPECT_EQ(journal.Recover(33ULL, rep, &det), TeachingJournalStatus::CORRUPT_JOURNAL);
        EXPECT_TRUE(journal.IsJournalCorrupt());
        live.now_monotonic_ns += 5000000ULL;
        EXPECT_EQ(mgr.CommitApproval(MakeValidCommit(br_unrec), live, dummy_out, &det), TeachingApprovalStatus::AUDIT_UNAVAILABLE);
        EXPECT_EQ(mgr.RejectApproval(TeachingApprovalRejectRequest{br_unrec.transaction.approval_id, "op_commit_after_corrupt", "cancel"}, live, dummy_out, &det), TeachingApprovalStatus::AUDIT_UNAVAILABLE);
    }
}

// ============================================================================
// UNIT 3: Torn Tail, Truncated Newline, Interior Tamper, Artifact Tamper,
//         BOM/NUL/Orphan Quarantine, Self-Aliasing & ToString Coverage
// ============================================================================
TEST(TeachingApprovalAtomicityR3, Unit3_TornWritesTruncatedJournalChecksumTamperOrphansAndSelfAliasing) {
    std::string det;

    // 1. Torn write mid-APPROVAL_COMMITTED (truncated JSON without '\n'): preserves prior tx0, quarantines tx1, allows fresh tx2!
    {
        const auto jdir = MakeUniqueScratchDir("unit3_torn_tail");
        FaultInjectingStorage storage;
        std::string aid0, aid1;
        {
            TeachingTransactionJournal j(jdir, &storage);
            TeachingJournalRecoveryReport rep{};
            ASSERT_EQ(j.Recover(40ULL, rep, &det), TeachingJournalStatus::OK);
            TeachingApprovalTransactionManager mgr(&j);
            auto live = MakeValidLive(kBaseNowNs, 40ULL);

            TeachingApprovalBeginResult br0{}; TeachingApprovalTransaction app0{};
            ASSERT_EQ(mgr.BeginApproval(MakeValidBegin("op_torn_base"), live, br0, &det), TeachingApprovalStatus::OK);
            aid0 = br0.transaction.approval_id;
            live.now_monotonic_ns += 5000000ULL;
            ASSERT_EQ(mgr.CommitApproval(MakeValidCommit(br0), live, app0, &det), TeachingApprovalStatus::OK);

            TeachingApprovalBeginResult br1{}; TeachingApprovalTransaction app1{};
            live.now_monotonic_ns += 5000000ULL;
            ASSERT_EQ(mgr.BeginApproval(MakeValidBegin("op_torn_victim"), live, br1, &det), TeachingApprovalStatus::OK);
            aid1 = br1.transaction.approval_id;
            storage.fail_stage = TeachingJournalStage::APPEND_COMMITTED_MARKER;
            storage.torn_write_prefix_bytes = 47u;
            live.now_monotonic_ns += 5000000ULL;
            EXPECT_EQ(mgr.CommitApproval(MakeValidCommit(br1), live, app1, &det), TeachingApprovalStatus::PERSISTENCE_FAILED);
        }
        {
            TeachingTransactionJournal j2(jdir);
            TeachingJournalRecoveryReport rep{};
            EXPECT_EQ(j2.Recover(41ULL, rep, &det), TeachingJournalStatus::RECOVERY_REQUIRED);
            EXPECT_TRUE(rep.had_torn_tail);
            EXPECT_TRUE(rep.recovery_required);
            EXPECT_FALSE(rep.journal_corrupt);
            EXPECT_TRUE(j2.IsReadyForMutation());
            EXPECT_FALSE(j2.IsRecoveryRequired());
            EXPECT_TRUE(j2.LastRecoveryReport().recovery_required);
            EXPECT_EQ(rep.committed_count, 1u);
            EXPECT_EQ(rep.quarantined_count, 1u);
            EXPECT_GE(CountFilesInDir(jdir / "quarantine"), 3u);  // corrupt_tail + incomplete frozen + incomplete receipt
            TeachingRecoveredApprovalRecord rec0{}, rec1{};
            EXPECT_EQ(j2.FindCommittedReceiptByApprovalId(aid0, rec0), TeachingJournalStatus::OK);
            EXPECT_EQ(j2.FindCommittedReceiptByApprovalId(aid1, rec1), TeachingJournalStatus::NOT_FOUND);

            // Fresh unrelated operation succeeds on clean rotated journal!
            TeachingApprovalTransactionManager mgr2(&j2);
            auto live2 = MakeValidLive(kBaseNowNs + 50000000ULL, 41ULL);
            TeachingApprovalBeginResult br2{}; TeachingApprovalTransaction app2{};
            ASSERT_EQ(mgr2.BeginApproval(MakeValidBegin("op_after_torn_recovery"), live2, br2, &det), TeachingApprovalStatus::OK) << det;
            live2.now_monotonic_ns += 5000000ULL;
            ASSERT_EQ(mgr2.CommitApproval(MakeValidCommit(br2), live2, app2, &det), TeachingApprovalStatus::OK) << det;
        }
    }

    // 2. Truncating ONLY the final '\n' byte MUST still be caught as torn tail (never silently accepted).
    {
        const auto jdir = MakeUniqueScratchDir("unit3_missing_nl");
        std::string aid;
        {
            TeachingTransactionJournal j(jdir);
            TeachingJournalRecoveryReport rep{};
            ASSERT_EQ(j.Recover(42ULL, rep, &det), TeachingJournalStatus::OK);
            TeachingApprovalTransactionManager mgr(&j);
            auto live = MakeValidLive(kBaseNowNs, 42ULL);
            TeachingApprovalBeginResult br{}; TeachingApprovalTransaction app{};
            ASSERT_EQ(mgr.BeginApproval(MakeValidBegin("op_trunc_nl"), live, br, &det), TeachingApprovalStatus::OK);
            aid = br.transaction.approval_id;
            live.now_monotonic_ns += 5000000ULL;
            ASSERT_EQ(mgr.CommitApproval(MakeValidCommit(br), live, app, &det), TeachingApprovalStatus::OK);
        }
        auto raw = ReadWholeFile(jdir / "approval_journal.jsonl");
        ASSERT_FALSE(raw.empty());
        ASSERT_EQ(raw.back(), '\n');
        raw.pop_back();
        WriteWholeFile(jdir / "approval_journal.jsonl", raw);

        TeachingTransactionJournal j2(jdir);
        TeachingJournalRecoveryReport rep{};
        EXPECT_EQ(j2.Recover(43ULL, rep, &det), TeachingJournalStatus::RECOVERY_REQUIRED);
        EXPECT_TRUE(rep.had_torn_tail);
        EXPECT_EQ(rep.committed_count, 0u);
        EXPECT_EQ(rep.quarantined_count, 1u);
    }

    // 3. Complete newline-terminated frame checksum mismatch, interior tamper, BOM/NUL, and committed artifact 1-byte tamper -> JOURNAL_CORRUPT fail-closed!
    {
        const auto jdir = MakeUniqueScratchDir("unit3_tamper");
        std::string aid;
        {
            TeachingTransactionJournal j(jdir);
            TeachingJournalRecoveryReport rep{};
            ASSERT_EQ(j.Recover(44ULL, rep, &det), TeachingJournalStatus::OK);
            TeachingApprovalTransactionManager mgr(&j);
            auto live = MakeValidLive(kBaseNowNs, 44ULL);
            TeachingApprovalBeginResult br{}; TeachingApprovalTransaction app{};
            ASSERT_EQ(mgr.BeginApproval(MakeValidBegin("op_tamper_target"), live, br, &det), TeachingApprovalStatus::OK);
            aid = br.transaction.approval_id;
            live.now_monotonic_ns += 5000000ULL;
            ASSERT_EQ(mgr.CommitApproval(MakeValidCommit(br), live, app, &det), TeachingApprovalStatus::OK);
        }
        const std::string orig_journal = ReadWholeFile(jdir / "approval_journal.jsonl");
        const std::string orig_frozen = ReadWholeFile(jdir / "frozen" / (aid + ".frozen.json"));
        const std::string orig_receipt = ReadWholeFile(jdir / "receipts" / (aid + ".receipt.json"));

        // (3a) 1-byte tamper in committed frozen artifact -> CHECKSUM_MISMATCH + journal_corrupt!
        {
            auto bad_frozen = orig_frozen;
            const auto pos = bad_frozen.find("op_tamper_target");
            ASSERT_NE(pos, std::string::npos);
            bad_frozen[pos] = 'O';
            WriteWholeFile(jdir / "frozen" / (aid + ".frozen.json"), bad_frozen);
            TeachingTransactionJournal j_bad(jdir);
            TeachingJournalRecoveryReport rep{};
            EXPECT_EQ(j_bad.Recover(45ULL, rep, &det), TeachingJournalStatus::CHECKSUM_MISMATCH);
            EXPECT_TRUE(rep.journal_corrupt);
            EXPECT_FALSE(j_bad.IsReadyForMutation());
            WriteWholeFile(jdir / "frozen" / (aid + ".frozen.json"), orig_frozen);
        }

        // (3b) 1-byte tamper in committed receipt artifact -> CHECKSUM_MISMATCH + journal_corrupt!
        {
            auto bad_rcpt = orig_receipt;
            const auto pos = bad_rcpt.find("op_tamper_target");
            ASSERT_NE(pos, std::string::npos);
            bad_rcpt[pos] = 'X';
            WriteWholeFile(jdir / "receipts" / (aid + ".receipt.json"), bad_rcpt);
            TeachingTransactionJournal j_bad(jdir);
            TeachingJournalRecoveryReport rep{};
            EXPECT_EQ(j_bad.Recover(45ULL, rep, &det), TeachingJournalStatus::CHECKSUM_MISMATCH);
            EXPECT_TRUE(rep.journal_corrupt);
            WriteWholeFile(jdir / "receipts" / (aid + ".receipt.json"), orig_receipt);
        }

        // (3c) 1-hex flip in frame_sha256 on last complete newline-terminated frame -> CHECKSUM_MISMATCH (NOT silently truncated)!
        {
            auto bad_j = orig_journal;
            const auto pos = bad_j.rfind("\"frame_sha256\":\"");
            ASSERT_NE(pos, std::string::npos);
            bad_j[pos + 16u] = (bad_j[pos + 16u] == '0') ? '1' : '0';
            WriteWholeFile(jdir / "approval_journal.jsonl", bad_j);
            TeachingTransactionJournal j_bad(jdir);
            TeachingJournalRecoveryReport rep{};
            EXPECT_EQ(j_bad.Recover(45ULL, rep, &det), TeachingJournalStatus::CHECKSUM_MISMATCH);
            EXPECT_TRUE(rep.journal_corrupt);
            EXPECT_FALSE(rep.had_torn_tail);
        }

        // (3c-2) Corrupt JSON syntax on a complete newline-terminated last line -> CORRUPT_JOURNAL (MUST NOT be forged as torn tail)!
        {
            auto bad_j = orig_journal;
            ASSERT_GE(bad_j.size(), 2u);
            ASSERT_EQ(bad_j.back(), '\n');
            bad_j[bad_j.size() - 2u] = '!';
            WriteWholeFile(jdir / "approval_journal.jsonl", bad_j);
            TeachingTransactionJournal j_bad(jdir);
            TeachingJournalRecoveryReport rep{};
            EXPECT_EQ(j_bad.Recover(45ULL, rep, &det), TeachingJournalStatus::CORRUPT_JOURNAL);
            EXPECT_TRUE(rep.journal_corrupt);
            EXPECT_FALSE(rep.had_torn_tail);
        }

        // (3d) Interior line 0 tamper -> CHECKSUM_MISMATCH + journal_corrupt!
        {
            auto bad_j = orig_journal;
            const auto pos = bad_j.find("op_tamper_target");
            ASSERT_NE(pos, std::string::npos);
            bad_j[pos] = 'Z';
            WriteWholeFile(jdir / "approval_journal.jsonl", bad_j);
            TeachingTransactionJournal j_bad(jdir);
            TeachingJournalRecoveryReport rep{};
            EXPECT_EQ(j_bad.Recover(45ULL, rep, &det), TeachingJournalStatus::CHECKSUM_MISMATCH);
            EXPECT_TRUE(rep.journal_corrupt);
        }

        // (3e) Missing committed frozen & missing committed receipt -> CHECKSUM_MISMATCH + journal_corrupt!
        {
            std::error_code ec;
            std::filesystem::remove(jdir / "frozen" / (aid + ".frozen.json"), ec);
            TeachingTransactionJournal j_mf(jdir); TeachingJournalRecoveryReport rep{};
            EXPECT_EQ(j_mf.Recover(45ULL, rep, &det), TeachingJournalStatus::CHECKSUM_MISMATCH);
            EXPECT_TRUE(rep.journal_corrupt);
            EXPECT_FALSE(j_mf.IsReadyForMutation());
            WriteWholeFile(jdir / "frozen" / (aid + ".frozen.json"), orig_frozen);

            std::filesystem::remove(jdir / "receipts" / (aid + ".receipt.json"), ec);
            TeachingTransactionJournal j_mr(jdir);
            EXPECT_EQ(j_mr.Recover(45ULL, rep, &det), TeachingJournalStatus::CHECKSUM_MISMATCH);
            EXPECT_TRUE(rep.journal_corrupt);
            WriteWholeFile(jdir / "receipts" / (aid + ".receipt.json"), orig_receipt);
        }

        // (3f) UTF-8 BOM, embedded NUL, and injected secret key -> CORRUPT_JOURNAL / SECRET_LEAK_BLOCKED!
        {
            WriteWholeFile(jdir / "approval_journal.jsonl", std::string("\xEF\xBB\xBF") + orig_journal);
            TeachingTransactionJournal j_bom(jdir);
            TeachingJournalRecoveryReport rep{};
            EXPECT_EQ(j_bom.Recover(45ULL, rep, &det), TeachingJournalStatus::CORRUPT_JOURNAL);
            EXPECT_TRUE(rep.journal_corrupt);

            std::string with_nul = orig_journal; with_nul[10] = '\0';
            WriteWholeFile(jdir / "approval_journal.jsonl", with_nul);
            TeachingTransactionJournal j_nul(jdir);
            EXPECT_EQ(j_nul.Recover(45ULL, rep, &det), TeachingJournalStatus::CORRUPT_JOURNAL);
            EXPECT_TRUE(rep.journal_corrupt);

            WriteWholeFile(jdir / "approval_journal.jsonl", "{\"one_time_challenge\":\"leak\",\"schema\":\"teaching-journal-frame/1.0\"}\n");
            TeachingTransactionJournal j_sec(jdir);
            EXPECT_EQ(j_sec.Recover(45ULL, rep, &det), TeachingJournalStatus::SECRET_LEAK_BLOCKED);
            EXPECT_TRUE(rep.journal_corrupt);
            EXPECT_FALSE(j_sec.IsReadyForMutation());
        }

        // (3g) 1-byte tamper on committed skill-template/1.1 frozen artifact + direct INVALIDATED_DRIFT rejection!
        {
            const auto vdir = MakeUniqueScratchDir("unit3_v11_tamper");
            TeachingTransactionJournal jv(vdir); TeachingJournalRecoveryReport rep{};
            ASSERT_EQ(jv.Recover(45ULL, rep, &det), TeachingJournalStatus::OK);
            TeachingApprovalTransactionManager mgrv(&jv);
            auto live = MakeValidLive(kBaseNowNs, 45ULL);
            auto tpl = MakeValidV11TemplateRecord("tpl_v11_tamper", live.current_pins);
            auto beg = MakeValidBegin("op_v11_tamper", "tpl_v11_tamper");
            beg.draft_sha256 = tpl.manifest.skill_flow_canonical_sha256;
            TeachingApprovalBeginResult br{}; TeachingApprovalTransaction app{};
            ASSERT_EQ(mgrv.BeginApproval(beg, live, br, &det), TeachingApprovalStatus::OK);
            live.now_monotonic_ns += 5000000ULL;
            ASSERT_EQ(mgrv.CommitApproval(MakeValidCommit(br, &tpl), live, app, &det), TeachingApprovalStatus::OK);
            auto fbytes = ReadWholeFile(vdir / "frozen" / (app.approval_id + ".frozen.json"));
            ASSERT_FALSE(fbytes.empty());
            fbytes[fbytes.find("ma2010")] = 'M';
            WriteWholeFile(vdir / "frozen" / (app.approval_id + ".frozen.json"), fbytes);
            TeachingTransactionJournal jv2(vdir);
            EXPECT_EQ(jv2.Recover(46ULL, rep, &det), TeachingJournalStatus::CHECKSUM_MISMATCH);
            EXPECT_TRUE(rep.journal_corrupt);

            // Direct PersistCommittedApprovalWithTemplate MUST reject INVALIDATED_DRIFT template!
            TeachingTransactionJournal jv3(MakeUniqueScratchDir("unit3_drift_tpl"));
            ASSERT_EQ(jv3.Recover(46ULL, rep, &det), TeachingJournalStatus::OK);
            TeachingApprovalTransaction fake_tx = br.transaction;
            fake_tx.state = TeachingApprovalState::COMMITTING; fake_tx.challenge_consumed = true;
            fake_tx.committed_at_monotonic_ns = fake_tx.created_at_monotonic_ns + 1000ULL;
            SkillTemplateRecord drift_tpl = tpl; drift_tpl.status = SkillTemplateStatus::INVALIDATED_DRIFT;
            std::string rid;
            EXPECT_EQ(jv3.PersistCommittedApprovalWithTemplate(fake_tx, &drift_tpl, rid, &det), TeachingApprovalStatus::PREVIEW_INVALID_OR_DRIFT);
        }

        // (3h) Valid hash-chained journal containing TWO COMMITTED records for the SAME operation_id -> CORRUPT_JOURNAL (spec MAJOR-2)!
        {
            const auto ddir = MakeUniqueScratchDir("unit3_dup_op_committed");
            std::string j_body = orig_journal;
            // Parse first 4 valid frames from orig_journal and synthesize a valid hash-chained second commit for the SAME operation_id ("op_tamper_target") with a new approval_id!
            std::vector<nlohmann::json> base_frames;
            std::istringstream iss(orig_journal); std::string ln;
            while (std::getline(iss, ln)) { if (!ln.empty()) base_frames.push_back(nlohmann::json::parse(ln)); }
            ASSERT_EQ(base_frames.size(), 4u);
            std::string prev = base_frames.back()["frame_sha256"].get<std::string>();
            uint64_t next_seq = 5ULL;
            const std::string dup_aid = "appr_fedcba9876543210fedcba9876543210";
            for (std::size_t idx = 1u; idx < 4u; ++idx) {
                nlohmann::json f = base_frames[idx];
                f.erase("frame_sha256");
                f["seq"] = next_seq;
                f["prev_frame_sha256"] = prev;
                f["approval_id"] = dup_aid;
                if (idx == 1u) { f["intent_seq"] = next_seq; f["audit_seq"] = 0ULL; }
                else if (idx == 2u) { f["intent_seq"] = 5ULL; f["audit_seq"] = next_seq; }
                else { f["intent_seq"] = 5ULL; f["audit_seq"] = 6ULL; }
                const std::string uns = f.dump(-1, ' ', false, nlohmann::json::error_handler_t::strict);
                const std::string fsha = ComputeSha256Hex(uns.data(), uns.size());
                f["frame_sha256"] = fsha;
                j_body += f.dump(-1, ' ', false, nlohmann::json::error_handler_t::strict) + "\n";
                prev = fsha; ++next_seq;
            }
            WriteWholeFile(ddir / "approval_journal.jsonl", j_body);
            WriteWholeFile(ddir / "frozen" / (aid + ".frozen.json"), orig_frozen);
            WriteWholeFile(ddir / "receipts" / (aid + ".receipt.json"), orig_receipt);
            TeachingTransactionJournal j_dup(ddir); TeachingJournalRecoveryReport rep{};
            EXPECT_EQ(j_dup.Recover(47ULL, rep, &det), TeachingJournalStatus::CORRUPT_JOURNAL);
            EXPECT_TRUE(rep.journal_corrupt);
            EXPECT_FALSE(j_dup.IsReadyForMutation());
        }
    }

    // 4. Orphan stray .tmp.* (including root approval_journal.jsonl.tmp.1) and rogue .frozen.json -> quarantined cleanly (0 approved)!
    {
        const auto jdir = MakeUniqueScratchDir("unit3_orphans");
        WriteWholeFile(jdir / "approval_journal.jsonl.tmp.1", "{\"partial\":true");
        WriteWholeFile(jdir / "frozen" / "rogue_uncommitted.frozen.json", "{\"schema\":\"teaching-approved-record/1.0\"}\n");
        WriteWholeFile(jdir / "receipts" / "rogue.receipt.json.tmp.99", "partial");
        TeachingTransactionJournal j(jdir);
        TeachingJournalRecoveryReport rep{};
        EXPECT_EQ(j.Recover(46ULL, rep, &det), TeachingJournalStatus::RECOVERY_REQUIRED);
        EXPECT_EQ(rep.orphan_files_quarantined, 3u);
        EXPECT_EQ(rep.committed_count, 0u);
        EXPECT_EQ(CountFilesInDir(jdir / "frozen"), 0u);
        EXPECT_EQ(CountFilesInDir(jdir / "receipts"), 0u);
        EXPECT_EQ(CountFilesInDir(jdir / "quarantine"), 3u);
        EXPECT_FALSE(std::filesystem::exists(jdir / "approval_journal.jsonl.tmp.1"));
        EXPECT_TRUE(j.IsReadyForMutation());
        EXPECT_FALSE(j.IsRecoveryRequired());
    }

    // 5. Self-aliasing safety & ToString coverage.
    {
        const auto jdir = MakeUniqueScratchDir("unit3_alias");
        TeachingTransactionJournal j(jdir);
        TeachingJournalRecoveryReport rep{};
        EXPECT_EQ(j.Recover(0ULL, rep, &rep.detail), TeachingJournalStatus::INVALID_ARGUMENT);
        EXPECT_EQ(j.Recover(50ULL, rep, &rep.detail), TeachingJournalStatus::OK);
        EXPECT_EQ(rep.detail, "OK");
        std::string alias_out = "pre";
        EXPECT_EQ(j.ReadVerifiedFrozenRecord("appr_missing", alias_out, &alias_out), TeachingJournalStatus::NOT_FOUND);
        EXPECT_TRUE(alias_out.empty());
        EXPECT_STREQ(ToString(TeachingJournalStatus::DISK_FULL), "DISK_FULL");
        EXPECT_STREQ(ToString(static_cast<TeachingJournalStatus>(99)), "UNKNOWN");
        EXPECT_STREQ(ToString(TeachingJournalEventType::RECOVERY_QUARANTINE), "RECOVERY_QUARANTINE");
        EXPECT_STREQ(ToString(static_cast<TeachingJournalEventType>(99)), "UNKNOWN");
        EXPECT_STREQ(ToString(TeachingJournalStage::APPEND_COMMITTED_MARKER), "APPEND_COMMITTED_MARKER");
        EXPECT_STREQ(ToString(static_cast<TeachingJournalStage>(99)), "UNKNOWN");
        EXPECT_STREQ(ToString(TeachingRecoveredRecordState::QUARANTINED_INCOMPLETE), "QUARANTINED_INCOMPLETE");
        EXPECT_STREQ(ToString(static_cast<TeachingRecoveredRecordState>(99)), "UNKNOWN");
    }
}

// ============================================================================
// UNIT 4: Concurrent E-Stop Preemption During Commit & Disk-Full Independence
// ============================================================================
TEST(TeachingApprovalAtomicityR3, Unit4_EstopPreemptionDuringCommitAndDiskFullIndependence) {
    std::string det;

    // 1. Deterministic E-stop preemption RIGHT AFTER Stage 4 writes APPROVAL_COMMITTED on disk, BEFORE Phase 3 re-locks!
    //    MUST return SAFETY_INTERLOCK_BLOCKED, publish 0 APPROVED, reset committed_at_monotonic_ns=0 (SH09-DEBT-01 #2),
    //    append durable APPROVAL_INVALIDATED(ESTOP_ASSERTED) tombstone, and recover as INVALIDATED after restart!
    {
        const auto jdir = MakeUniqueScratchDir("unit4_estop_race");
        FaultInjectingStorage storage;
        TeachingTransactionJournal journal(jdir, &storage);
        TeachingJournalRecoveryReport rep{};
        ASSERT_EQ(journal.Recover(60ULL, rep, &det), TeachingJournalStatus::OK);

        TeachingApprovalTransactionManager mgr(&journal);
        auto live = MakeValidLive(kBaseNowNs, 60ULL);
        TeachingApprovalBeginResult br{};
        ASSERT_EQ(mgr.BeginApproval(MakeValidBegin("op_estop_during_commit"), live, br, &det), TeachingApprovalStatus::OK);
        const std::string aid = br.transaction.approval_id;

        // Clean zero-deadlock deterministic test: hook fires on_after_stage -> spawns async E-stop on manager,
        // wait until manager state transitions to INVALIDATED (takes <10 us, BEFORE RecordJournalInvalidationBestEffort needs journal->mtx!), then proceed!
        std::atomic<bool> mgr_invalidated{false};
        std::thread estop_worker;
        storage.on_after_stage = [&](TeachingJournalStage sg) {
            if (sg != TeachingJournalStage::APPEND_COMMITTED_MARKER) return;
            estop_worker = std::thread([&] {
                const auto cnt = mgr.InvalidateAllActive(TeachingInvalidationReason::ESTOP_ASSERTED, kBaseNowNs + 9000000ULL);
                EXPECT_EQ(cnt, 1u);
            });
            for (int i = 0; i < 5000; ++i) {
                TeachingApprovalTransaction st{};
                if (mgr.GetTransaction(aid, st) == TeachingApprovalStatus::OK && st.state == TeachingApprovalState::INVALIDATED) {
                    mgr_invalidated.store(true, std::memory_order_release);
                    break;
                }
                std::this_thread::sleep_for(std::chrono::microseconds(100));
            }
        };

        live.now_monotonic_ns += 5000000ULL;
        TeachingApprovalTransaction out_app{};
        const auto cst = mgr.CommitApproval(MakeValidCommit(br), live, out_app, &det);
        if (estop_worker.joinable()) estop_worker.join();
        storage.on_after_stage = nullptr;

        ASSERT_TRUE(mgr_invalidated.load(std::memory_order_acquire));
        EXPECT_EQ(cst, TeachingApprovalStatus::SAFETY_INTERLOCK_BLOCKED);
        EXPECT_TRUE(out_app.approval_id.empty());

        TeachingApprovalTransaction stored{};
        ASSERT_EQ(mgr.GetTransaction(aid, stored), TeachingApprovalStatus::OK);
        EXPECT_EQ(stored.state, TeachingApprovalState::INVALIDATED);
        EXPECT_EQ(stored.invalidation_reason, TeachingInvalidationReason::ESTOP_ASSERTED);
        EXPECT_EQ(stored.committed_at_monotonic_ns, 0ULL);  // SH09-DEBT-01 #2 closed!
        EXPECT_TRUE(stored.audit_receipt_id.empty());

        // Restart recovery MUST see INVALIDATED(ESTOP_ASSERTED), 0 committed!
        TeachingTransactionJournal j_after(jdir);
        TeachingJournalRecoveryReport rep2{};
        ASSERT_EQ(j_after.Recover(61ULL, rep2, &det), TeachingJournalStatus::OK) << det;
        EXPECT_EQ(rep2.committed_count, 0u);
        EXPECT_EQ(rep2.invalidated_count, 1u);
        TeachingRecoveredApprovalRecord r{};
        EXPECT_EQ(j_after.FindCommittedReceiptByApprovalId(aid, r), TeachingJournalStatus::NOT_FOUND);
        ASSERT_EQ(j_after.FindLatestRecordByOperationId("op_estop_during_commit", r), TeachingJournalStatus::OK);
        EXPECT_EQ(r.state, TeachingRecoveredRecordState::INVALIDATED);
        EXPECT_EQ(r.invalidation_reason, TeachingInvalidationReason::ESTOP_ASSERTED);
    }

    // 2. E-stop precedence MUST succeed instantaneously even when disk is 100% FULL (§3.12.2)!
    {
        const auto jdir = MakeUniqueScratchDir("unit4_estop_diskfull");
        FaultInjectingStorage storage;
        TeachingTransactionJournal journal(jdir, &storage);
        TeachingJournalRecoveryReport rep{};
        ASSERT_EQ(journal.Recover(62ULL, rep, &det), TeachingJournalStatus::OK);
        TeachingApprovalTransactionManager mgr(&journal);
        auto live = MakeValidLive(kBaseNowNs, 62ULL);

        TeachingApprovalBeginResult br{}; TeachingApprovalTransaction app{};
        ASSERT_EQ(mgr.BeginApproval(MakeValidBegin("op_estop_diskfull"), live, br, &det), TeachingApprovalStatus::OK);
        live.now_monotonic_ns += 5000000ULL;
        ASSERT_EQ(mgr.CommitApproval(MakeValidCommit(br), live, app, &det), TeachingApprovalStatus::OK);
        ASSERT_EQ(app.state, TeachingApprovalState::APPROVED);

        // Make ALL disk writes fail with DISK_FULL!
        storage.fail_all_writes = true;
        storage.fail_status = TeachingJournalStatus::DISK_FULL;

        const auto inv_cnt = mgr.InvalidateAllActive(TeachingInvalidationReason::ESTOP_ASSERTED, live.now_monotonic_ns + 1000000ULL);
        EXPECT_EQ(inv_cnt, 1u);

        TeachingApprovalTransaction stored{};
        ASSERT_EQ(mgr.GetTransaction(app.approval_id, stored), TeachingApprovalStatus::OK);
        EXPECT_EQ(stored.state, TeachingApprovalState::INVALIDATED);
        EXPECT_EQ(stored.invalidation_reason, TeachingInvalidationReason::ESTOP_ASSERTED);

        // Journal in-memory index MUST also stop returning it as COMMITTED and lock mutations until recovery!
        TeachingRecoveredApprovalRecord jr{};
        EXPECT_EQ(journal.FindCommittedReceiptByApprovalId(app.approval_id, jr), TeachingJournalStatus::NOT_FOUND);
        EXPECT_FALSE(journal.IsReadyForMutation());
    }

    // 3. Round-1 BLOCKER-1 & BLOCKER-2 regressions:
    //    (a) Direct RecordInvalidation(NONE / invalid enum) rejected with INVALID_ARGUMENT, 0 corrupt frame written!
    //    (b) BeginApproval + concurrent ExpireStale race returns EXPIRED (0 APPROVAL_INVALIDATED(NONE)), restart Recover() == OK, retry succeeds!
    //    (c) RejectApproval vs concurrent CommitApproval race -> 0 split-brain, Commit returns ILLEGAL_STATE_TRANSITION, restart sees REJECTED!
    {
        const auto jdir = MakeUniqueScratchDir("unit4_r1_regressions");
        FaultInjectingStorage storage;
        TeachingTransactionJournal journal(jdir, &storage);
        TeachingJournalRecoveryReport rep{};
        ASSERT_EQ(journal.Recover(63ULL, rep, &det), TeachingJournalStatus::OK);
        TeachingApprovalTransactionManager mgr(&journal);
        auto live = MakeValidLive(kBaseNowNs, 63ULL);

        // (3a) RecordInvalidation with NONE / out-of-range enum -> INVALID_ARGUMENT!
        TeachingApprovalBeginResult br_inv{};
        ASSERT_EQ(mgr.BeginApproval(MakeValidBegin("op_inv_none_chk"), live, br_inv, &det), TeachingApprovalStatus::OK);
        TeachingApprovalTransaction bad_inv = br_inv.transaction;
        bad_inv.invalidation_reason = TeachingInvalidationReason::NONE;
        EXPECT_EQ(journal.RecordInvalidation(bad_inv, live.now_monotonic_ns, &det), TeachingJournalStatus::INVALID_ARGUMENT);
        bad_inv.invalidation_reason = static_cast<TeachingInvalidationReason>(99);
        EXPECT_EQ(journal.RecordInvalidation(bad_inv, live.now_monotonic_ns, &det), TeachingJournalStatus::INVALID_ARGUMENT);
        EXPECT_EQ(mgr.InvalidateActiveForOperation("op_inv_none_chk", TeachingInvalidationReason::OPERATION_CANCELLED, live.now_monotonic_ns + 1000ULL), 1u);

        // (3b) BeginApproval + concurrent ExpireStale during APPEND_BEGIN -> returns EXPIRED, 0 corrupt frames, retry succeeds!
        storage.on_after_stage = [&](TeachingJournalStage sg) {
            if (sg == TeachingJournalStage::APPEND_BEGIN) {
                storage.on_after_stage = nullptr;
                (void)mgr.ExpireStale(live.now_monotonic_ns + kDefaultTeachingApprovalTtlNs + 5000000ULL);
            }
        };
        TeachingApprovalBeginResult br_exp{};
        live.now_monotonic_ns += 5000000ULL;
        EXPECT_EQ(mgr.BeginApproval(MakeValidBegin("op_begin_expire_race"), live, br_exp, &det), TeachingApprovalStatus::EXPIRED);
        EXPECT_TRUE(br_exp.one_time_challenge.empty());
        // Retry same operation after expiry MUST succeed cleanly!
        live.now_monotonic_ns += kDefaultTeachingApprovalTtlNs + 10000000ULL;
        TeachingApprovalBeginResult br_retry{};
        ASSERT_EQ(mgr.BeginApproval(MakeValidBegin("op_begin_expire_race"), live, br_retry, &det), TeachingApprovalStatus::OK) << det;

        // (3c) Concurrent RejectApproval vs CommitApproval -> Commit gets ILLEGAL_STATE_TRANSITION, Reject gets OK, 0 split-brain!
        TeachingApprovalStatus race_commit_st = TeachingApprovalStatus::OK;
        storage.on_before_stage = [&](TeachingJournalStage sg) {
            if (sg == TeachingJournalStage::APPEND_REJECTED) {
                storage.on_before_stage = nullptr;
                TeachingApprovalTransaction race_app{};
                std::string rdet;
                auto race_live = live; race_live.now_monotonic_ns += 1000000ULL;
                race_commit_st = mgr.CommitApproval(MakeValidCommit(br_retry), race_live, race_app, &rdet);
            }
        };
        TeachingApprovalTransaction out_rej{};
        live.now_monotonic_ns += 500000ULL;
        EXPECT_EQ(mgr.RejectApproval(TeachingApprovalRejectRequest{br_retry.transaction.approval_id, "op_begin_expire_race", "operator_reject"}, live, out_rej, &det), TeachingApprovalStatus::OK) << det;
        EXPECT_EQ(race_commit_st, TeachingApprovalStatus::ILLEGAL_STATE_TRANSITION);

        // Restart recovery MUST succeed cleanly (0 CORRUPT_JOURNAL)!
        TeachingTransactionJournal j_chk(jdir);
        TeachingJournalRecoveryReport rep_chk{};
        EXPECT_EQ(j_chk.Recover(64ULL, rep_chk, &det), TeachingJournalStatus::OK) << det;
        EXPECT_EQ(rep_chk.committed_count, 0u);
        EXPECT_EQ(rep_chk.rejected_count, 1u);
    }
}

// ============================================================================
// PROPERTY 1: 450 Crash/Fault/Restart Transitions (60 Real-Disk + 90 In-Memory
//             x 3 Rounds >= 256+) vs Oracle (0 Incomplete / 0 Replay / 0 Leak / 0 Double-Commit)
// ============================================================================
TEST(TeachingApprovalAtomicityR3, Property1_CrashRestartStateMachineAndZeroIncompleteApprovedOracle) {
    uint64_t rng = 0x51A0C0DE12345678ULL;
    const std::vector<TeachingJournalStage> fault_stages = {
        TeachingJournalStage::APPEND_COMMIT_INTENT,
        TeachingJournalStage::APPEND_AUDIT,
        TeachingJournalStage::WRITE_FROZEN_RECORD,
        TeachingJournalStage::WRITE_APPROVAL_RECEIPT,
        TeachingJournalStage::APPEND_COMMITTED_MARKER
    };

    std::size_t total_transitions = 0u;
    for (int ep = 0; ep < 150; ++ep) {
        const bool real_disk = (ep < 60);
        const auto jdir = real_disk ? MakeUniqueScratchDir("prop1_ep_" + std::to_string(ep)) : (std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) / "sh10_mem_prop" / ("ep_" + std::to_string(ep)));
        FaultInjectingStorage disk_storage;
        InMemoryStorage mem_storage;
        ITeachingJournalStorageOps* ops = real_disk ? static_cast<ITeachingJournalStorageOps*>(&disk_storage) : static_cast<ITeachingJournalStorageOps*>(&mem_storage);
        std::set<std::string> oracle_committed_aids, oracle_committed_ops, oracle_quarantined_ops;
        std::vector<std::string> issued_challenges;
        uint64_t boot = 100ULL + static_cast<uint64_t>(ep * 10);
        uint64_t now_ns = kBaseNowNs;
        std::string det;

        for (int round = 0; round < 3; ++round) {
            ++total_transitions;
            disk_storage.fail_stage = TeachingJournalStage::NONE;
            disk_storage.torn_write_prefix_bytes = 0u;
            TeachingTransactionJournal journal(jdir, ops);
            TeachingJournalRecoveryReport rep{};
            const auto rst = journal.Recover(++boot, rep, &det);
            ASSERT_TRUE(rst == TeachingJournalStatus::OK || rst == TeachingJournalStatus::RECOVERY_REQUIRED) << "ep=" << ep << " r=" << round << " det=" << det;
            ASSERT_FALSE(rep.journal_corrupt);
            ASSERT_FALSE(rep.auto_replay_authorized);
            ASSERT_TRUE(journal.IsReadyForMutation());
            ASSERT_FALSE(journal.IsRecoveryRequired());
            ASSERT_EQ(rep.committed_count, oracle_committed_aids.size());

            // Verify every recovered record strictly obeys invariants & oracle!
            for (const auto& r : journal.ListRecords()) {
                EXPECT_FALSE(r.auto_replay_authorized);
                EXPECT_FALSE(r.live_permission_valid);
                if (r.state == TeachingRecoveredRecordState::COMMITTED) EXPECT_EQ(oracle_committed_aids.count(r.approval_id), 1u);
                else EXPECT_EQ(oracle_committed_aids.count(r.approval_id), 0u);
            }
            if (real_disk) {
                EXPECT_EQ(CountFilesInDir(jdir / "frozen"), oracle_committed_aids.size());
                EXPECT_EQ(CountFilesInDir(jdir / "receipts"), oracle_committed_aids.size());
            }

            TeachingApprovalTransactionManager mgr(&journal);
            auto live = MakeValidLive(now_ns, boot);
            // 0 Double-Commit invariant: every previously committed operation MUST be rejected!
            for (const auto& cop : oracle_committed_ops) {
                TeachingApprovalBeginResult dup_br{};
                EXPECT_EQ(mgr.BeginApproval(MakeValidBegin(cop), live, dup_br, &det), TeachingApprovalStatus::REVISION_CAS_CONFLICT);
            }

            const std::string op_id = "op_p_" + std::to_string(ep) + "_" + std::to_string(round);
            const uint64_t action = NextRng(rng) % 5ULL;

            TeachingApprovalBeginResult br{};
            ASSERT_EQ(mgr.BeginApproval(MakeValidBegin(op_id), live, br, &det), TeachingApprovalStatus::OK) << det;
            issued_challenges.push_back(br.one_time_challenge);
            now_ns += 5000000ULL; live.now_monotonic_ns = now_ns;

            if (action == 0ULL) {
                TeachingApprovalTransaction app{};
                ASSERT_EQ(mgr.CommitApproval(MakeValidCommit(br), live, app, &det), TeachingApprovalStatus::OK) << det;
                oracle_committed_aids.insert(app.approval_id);
                oracle_committed_ops.insert(op_id);
            } else if (action == 1ULL) {
                TeachingApprovalTransaction rej{};
                ASSERT_EQ(mgr.RejectApproval(TeachingApprovalRejectRequest{br.transaction.approval_id, op_id, "prop_reject"}, live, rej, &det), TeachingApprovalStatus::OK) << det;
            } else if (action == 2ULL) {
                // Leave BEGIN_ONLY (daemon crash before commit) -> invalidated on next boot
            } else if (action == 3ULL) {
                TeachingApprovalTransaction app{};
                ASSERT_EQ(mgr.CommitApproval(MakeValidCommit(br), live, app, &det), TeachingApprovalStatus::OK) << det;
                EXPECT_EQ(mgr.InvalidateAllActive(TeachingInvalidationReason::ESTOP_ASSERTED, now_ns + 1000ULL), 1u);
            } else if (real_disk) {
                const auto fstage = fault_stages[static_cast<std::size_t>(NextRng(rng) % fault_stages.size())];
                disk_storage.fail_stage = fstage;
                disk_storage.fail_status = TeachingJournalStatus::DISK_FULL;
                if (fstage == TeachingJournalStage::APPEND_COMMITTED_MARKER && (NextRng(rng) % 2ULL == 0ULL)) {
                    disk_storage.torn_write_prefix_bytes = 15u + static_cast<std::size_t>(NextRng(rng) % 80u);
                }
                TeachingApprovalTransaction app{};
                EXPECT_EQ(mgr.CommitApproval(MakeValidCommit(br), live, app, &det), TeachingApprovalStatus::PERSISTENCE_FAILED);
                EXPECT_TRUE(app.approval_id.empty());
                if (fstage != TeachingJournalStage::APPEND_COMMIT_INTENT) oracle_quarantined_ops.insert(op_id);
            } else {
                // In-memory torn tail simulation on committed journal!
                TeachingApprovalTransaction app{};
                ASSERT_EQ(mgr.CommitApproval(MakeValidCommit(br), live, app, &det), TeachingApprovalStatus::OK) << det;
                oracle_committed_aids.insert(app.approval_id);
                oracle_committed_ops.insert(op_id);
                mem_storage.files[InMemoryStorage::Key(jdir / "approval_journal.jsonl")] += "{\"truncated_tail";
            }
            now_ns += 5000000ULL;
        }

        // 0 Secret-Leak invariant across persisted journal bytes!
        const std::string jbytes = real_disk ? ReadWholeFile(jdir / "approval_journal.jsonl") : mem_storage.files[InMemoryStorage::Key(jdir / "approval_journal.jsonl")];
        for (const auto& ch : issued_challenges) { EXPECT_EQ(jbytes.find(ch), std::string::npos); }

        // Final restart + idempotent double-restart check!
        TeachingTransactionJournal j_final1(jdir, ops), j_final2(jdir, ops);
        TeachingJournalRecoveryReport rf1{}, rf2{};
        const auto st1 = j_final1.Recover(++boot, rf1, &det);
        ASSERT_TRUE(st1 == TeachingJournalStatus::OK || st1 == TeachingJournalStatus::RECOVERY_REQUIRED);
        ASSERT_EQ(rf1.committed_count, oracle_committed_aids.size());
        ASSERT_EQ(j_final2.Recover(++boot, rf2, &det), TeachingJournalStatus::OK);
        EXPECT_FALSE(rf2.recovery_required);
        EXPECT_EQ(rf2.committed_count, oracle_committed_aids.size());
        for (const auto& qop : oracle_quarantined_ops) {
            TeachingRecoveredApprovalRecord qr{};
            ASSERT_EQ(j_final2.FindLatestRecordByOperationId(qop, qr), TeachingJournalStatus::OK);
            EXPECT_EQ(qr.state, TeachingRecoveredRecordState::QUARANTINED_INCOMPLETE);
        }
    }
    EXPECT_GE(total_transitions, 450u);
}

// ============================================================================
// FUZZ: 12,000 Adversarial Mutations on Journal Frames & Artifacts (0 Crash / 0 Bypass)
// ============================================================================
TEST(TeachingApprovalAtomicityR3, Fuzz_12000AdversarialJournalAndArtifactMutationsZeroCrashZeroBypass) {
    // Build a clean committed baseline snapshot in memory first (scratch-rooted virtual path, never CWD-relative).
    const auto vdir = std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) / "sh10_mem_fuzz_virtual";
    InMemoryStorage baseline;
    std::string valid_aid, det;
    {
        TeachingTransactionJournal j(vdir, &baseline);
        TeachingJournalRecoveryReport rep{};
        ASSERT_EQ(j.Recover(70ULL, rep, &det), TeachingJournalStatus::OK);
        TeachingApprovalTransactionManager mgr(&j);
        auto live = MakeValidLive(kBaseNowNs, 70ULL);
        TeachingApprovalBeginResult br{}; TeachingApprovalTransaction app{};
        ASSERT_EQ(mgr.BeginApproval(MakeValidBegin("op_fuzz_base"), live, br, &det), TeachingApprovalStatus::OK);
        valid_aid = br.transaction.approval_id;
        live.now_monotonic_ns += 5000000ULL;
        ASSERT_EQ(mgr.CommitApproval(MakeValidCommit(br), live, app, &det), TeachingApprovalStatus::OK);
    }
    const std::string jkey = InMemoryStorage::Key(vdir / "approval_journal.jsonl");
    const std::string fkey = InMemoryStorage::Key(vdir / "frozen" / (valid_aid + ".frozen.json"));
    const std::string rkey = InMemoryStorage::Key(vdir / "receipts" / (valid_aid + ".receipt.json"));
    ASSERT_TRUE(baseline.files.count(jkey) == 1u && baseline.files.count(fkey) == 1u && baseline.files.count(rkey) == 1u);

    uint64_t rng = 0xF0225101CAFEBABEULL;
    for (int iter = 0; iter < 12000; ++iter) {
        InMemoryStorage mutated = baseline;
        const int mode = iter % 12;
        auto& jb = mutated.files[jkey];
        auto& fb = mutated.files[fkey];
        auto& rb = mutated.files[rkey];

        if (mode == 0) {  // Random byte flip in journal
            const std::size_t idx = static_cast<std::size_t>(NextRng(rng) % jb.size());
            jb[idx] = static_cast<char>(jb[idx] ^ (1u + (NextRng(rng) % 126u)));
        } else if (mode == 1) {  // Truncate journal at random point
            jb.resize(static_cast<std::size_t>(NextRng(rng) % jb.size()));
        } else if (mode == 2) {  // Flip hex char in frame_sha256
            const auto pos = jb.rfind("\"frame_sha256\":\"");
            if (pos != std::string::npos) jb[pos + 16u + static_cast<std::size_t>(NextRng(rng) % 64u)] ^= 1;
        } else if (mode == 3) {  // Tamper execution_backend to LIVE_HW
            const auto pos = jb.find("SIM_ONLY");
            if (pos != std::string::npos) jb.replace(pos, 8u, "LIVE_ARC");
        } else if (mode == 4) {  // Random byte flip in frozen artifact
            const std::size_t idx = static_cast<std::size_t>(NextRng(rng) % fb.size());
            fb[idx] ^= 1;
        } else if (mode == 5) {  // Random byte flip in receipt artifact
            const std::size_t idx = static_cast<std::size_t>(NextRng(rng) % rb.size());
            rb[idx] ^= 1;
        } else if (mode == 6) {  // Delete frozen or receipt file
            if ((NextRng(rng) & 1ULL) == 0ULL) mutated.files.erase(fkey); else mutated.files.erase(rkey);
        } else if (mode == 7) {  // Inject BOM or NUL byte
            if ((NextRng(rng) & 1ULL) == 0ULL) jb.insert(0u, "\xEF\xBB\xBF");
            else jb[static_cast<std::size_t>(NextRng(rng) % jb.size())] = '\0';
        } else if (mode == 8) {  // Duplicate key / extra field injection
            const auto pos = jb.find("\"schema\":");
            if (pos != std::string::npos) jb.insert(pos, "\"extra_evil\":1,");
        } else if (mode == 9) {  // Swap seq numbers / drop AUDIT line
            const auto nl1 = jb.find('\n');
            const auto nl2 = (nl1 != std::string::npos) ? jb.find('\n', nl1 + 1u) : std::string::npos;
            const auto nl3 = (nl2 != std::string::npos) ? jb.find('\n', nl2 + 1u) : std::string::npos;
            if (nl2 != std::string::npos && nl3 != std::string::npos) jb.erase(nl2 + 1u, nl3 - nl2);
        } else if (mode == 10) {  // Append garbage/truncated tail line after valid committed journal
            const std::size_t gl = 1u + static_cast<std::size_t>(NextRng(rng) % 64u);
            std::string tail(gl, '{');
            for (std::size_t k = 0u; k < gl; ++k) tail[k] = static_cast<char>(32 + (NextRng(rng) % 90u));
            jb += tail;
        } else {  // Completely random noise bytes
            const std::size_t n = 1u + static_cast<std::size_t>(NextRng(rng) % 128u);
            jb.resize(n);
            for (std::size_t k = 0u; k < n; ++k) jb[k] = static_cast<char>(1 + (NextRng(rng) % 126u));
        }

        TeachingTransactionJournal jf(vdir, &mutated);
        TeachingJournalRecoveryReport rep{};
        const auto st = jf.Recover(71ULL, rep, &det);
        EXPECT_FALSE(rep.auto_replay_authorized) << "iter=" << iter << " mode=" << mode;
        for (const auto& r : jf.ListRecords()) {
            EXPECT_FALSE(r.auto_replay_authorized);
            EXPECT_FALSE(r.live_permission_valid);
        }
        // Strict fail-closed assertions per mutation class!
        if (mode == 0) {
            EXPECT_NE(st, TeachingJournalStatus::OK) << "iter=" << iter;
        } else if (mode == 1) {
            EXPECT_EQ(rep.committed_count, 0u) << "iter=" << iter;
        } else if (mode >= 2 && mode <= 9) {
            EXPECT_NE(st, TeachingJournalStatus::OK) << "iter=" << iter << " mode=" << mode << " det=" << det;
            EXPECT_TRUE(rep.journal_corrupt) << "iter=" << iter << " mode=" << mode;
            EXPECT_FALSE(jf.IsReadyForMutation()) << "iter=" << iter << " mode=" << mode;
        } else if (mode == 10) {
            EXPECT_EQ(st, TeachingJournalStatus::RECOVERY_REQUIRED) << "iter=" << iter;
            EXPECT_TRUE(rep.had_torn_tail) << "iter=" << iter;
            EXPECT_EQ(rep.committed_count, 1u) << "iter=" << iter;
        }
    }
}

// ============================================================================
// TIMING: Real-Disk Durable Commit, 100-Tx Crash Recovery (<< 30s) & Fast-Reject
// ============================================================================
TEST(TeachingApprovalAtomicityR3, Timing_DurableCommitRecovery100TxAndFastRejectMeetStrictBudgets) {
    const auto jdir = MakeUniqueScratchDir("timing_100tx");
    std::string det;

    // 1. Measure real-disk 4-stage OS-synced commit latency (5 warmup + 25 measured) and populate 95 committed + 5 incomplete!
    std::vector<double> commit_ms;
    commit_ms.reserve(25u);
    {
        FaultInjectingStorage storage;
        TeachingTransactionJournal journal(jdir, &storage);
        TeachingJournalRecoveryReport rep{};
        ASSERT_EQ(journal.Recover(80ULL, rep, &det), TeachingJournalStatus::OK);
        TeachingApprovalTransactionManager mgr(&journal);
        auto live = MakeValidLive(kBaseNowNs, 80ULL);

        for (int i = 0; i < 95; ++i) {
            TeachingApprovalBeginResult br{}; TeachingApprovalTransaction app{};
            ASSERT_EQ(mgr.BeginApproval(MakeValidBegin("op_tm_" + std::to_string(i)), live, br, &det), TeachingApprovalStatus::OK) << det;
            live.now_monotonic_ns += 2000000ULL;
            const auto t0 = std::chrono::steady_clock::now();
            ASSERT_EQ(mgr.CommitApproval(MakeValidCommit(br), live, app, &det), TeachingApprovalStatus::OK) << det;
            const auto t1 = std::chrono::steady_clock::now();
            if (i >= 5 && i < 30) commit_ms.push_back(std::chrono::duration<double, std::milli>(t1 - t0).count());
            live.now_monotonic_ns += 2000000ULL;
        }
        // Leave 1 incomplete crash at Stage 3b (orphan frozen written, no COMMITTED marker) + 4 BEGIN_ONLY -> total 100 tx!
        for (int i = 0; i < 4; ++i) {
            TeachingApprovalBeginResult br{};
            ASSERT_EQ(mgr.BeginApproval(MakeValidBegin("op_tm_open_" + std::to_string(i)), live, br, &det), TeachingApprovalStatus::OK);
            live.now_monotonic_ns += 2000000ULL;
        }
        TeachingApprovalBeginResult br_q{}; TeachingApprovalTransaction app_q{};
        ASSERT_EQ(mgr.BeginApproval(MakeValidBegin("op_tm_incomplete"), live, br_q, &det), TeachingApprovalStatus::OK);
        storage.fail_stage = TeachingJournalStage::APPEND_COMMITTED_MARKER;
        storage.torn_write_prefix_bytes = 33u;
        live.now_monotonic_ns += 2000000ULL;
        EXPECT_EQ(mgr.CommitApproval(MakeValidCommit(br_q), live, app_q, &det), TeachingApprovalStatus::PERSISTENCE_FAILED);
    }

    // 2. Measure real-disk crash recovery time across 100 transactions (must be << 30,000 ms per §4.22.4)!
    double recovery_100tx_ms = 0.0;
    {
        TeachingTransactionJournal j_rec(jdir);
        TeachingJournalRecoveryReport rep{};
        const auto t0 = std::chrono::steady_clock::now();
        const auto st = j_rec.Recover(81ULL, rep, &det);
        const auto t1 = std::chrono::steady_clock::now();
        recovery_100tx_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
        ASSERT_EQ(st, TeachingJournalStatus::RECOVERY_REQUIRED) << det;
        EXPECT_TRUE(rep.had_torn_tail);
        EXPECT_EQ(rep.committed_count, 95u);
        EXPECT_EQ(rep.invalidated_count, 4u);
        EXPECT_EQ(rep.quarantined_count, 1u);
    }

    // 3. Measure unrecovered fast-reject latency (10 warmup + 500 iterations).
    std::vector<double> rej_us;
    rej_us.reserve(500u);
    {
        TeachingTransactionJournal unrec(MakeUniqueScratchDir("timing_unrec"));
        TeachingApprovalTransactionManager mgr(&unrec);
        const auto live = MakeValidLive(kBaseNowNs, 82ULL);
        const auto beg = MakeValidBegin("op_fast_rej");
        TeachingApprovalBeginResult br{};
        for (int i = 0; i < 510; ++i) {
            const auto t0 = std::chrono::steady_clock::now();
            const auto st = mgr.BeginApproval(beg, live, br, &det);
            const auto t1 = std::chrono::steady_clock::now();
            ASSERT_EQ(st, TeachingApprovalStatus::AUDIT_UNAVAILABLE);
            if (i >= 10) rej_us.push_back(std::chrono::duration<double, std::micro>(t1 - t0).count());
        }
    }

    const double commit_p50 = Percentile(commit_ms, 50.0), commit_p99 = Percentile(commit_ms, 99.0);
    const double rej_p50 = Percentile(rej_us, 50.0), rej_p99 = Percentile(rej_us, 99.0);
    std::cout << "[SH10_TIMING] commit_p50_ms=" << std::fixed << std::setprecision(2) << commit_p50
              << " commit_p99_ms=" << commit_p99
              << " recovery_100tx_ms=" << recovery_100tx_ms
              << " unrec_rej_p50_us=" << rej_p50
              << " unrec_rej_p99_us=" << rej_p99 << std::endl;

    EXPECT_LT(commit_p50, 50.0);
    EXPECT_LT(commit_p99, 250.0);
    EXPECT_LT(recovery_100tx_ms, 5000.0);  // 6x tighter than §4.22.4 30,000 ms budget!
    EXPECT_LT(rej_p50, 20.0);
    EXPECT_LT(rej_p99, 100.0);
}

}  // namespace
}  // namespace robotcontroller::planning

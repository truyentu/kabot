// 4-group R3 verification suite for AI-TEACH-01-SH09:
// Server-Side TeachingApprovalTransaction & §4.9.1 Guards.
// Locked designs:
//   D1-A: Compile-time hardware-isolated header (<100L), 18/18 §4.9.1 conditions at BOTH BEGIN and COMMIT.
//   D2-A: 256-bit CSPRNG one-time challenge (never stored plaintext), domain-separated SHA-256, constant-time verify, TTL <= 120s independent of mastership TTL.
//   D3-A: Mutex-protected CAS + ITeachingApprovalCommitSink hook for SH10 + real CF07B TeachingPreviewArtifact & SH08 v1.1 integration.
#include "robotcontroller/planning/TeachingApprovalTransaction.hpp"
#include "robotcontroller/exec/SemanticSkillFlowResolver.hpp"
#include "robotcontroller/exec/TeachingPreviewContext.hpp"
#include "robotcontroller/exec/TeachingPreviewWorker.hpp"
#include "robotcontroller/planning/ApprovedSkillTemplateRegistry.hpp"
#include "robotcontroller/planning/CellSafetyPayloadAndBundle.hpp"
#include "robotcontroller/planning/NdofCellSupport.hpp"
#include "robotcontroller/planning/TeachingSkillCatalog.hpp"
#include "robotcontroller/planning/TeachingWorldSnapshot.hpp"
#include <robotcore/config/RobotPackageLoader.hpp>
#include <gtest/gtest.h>
#include <nlohmann/json.hpp>
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iostream>
#include <limits>
#include <random>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <type_traits>
#include <vector>

namespace robotcontroller::planning {
namespace {

using namespace robotcontroller::exec;
using namespace robotcontroller::ipc;
using namespace robotcontroller::jobs;

// Compile-time non-copyable / non-movable / noexcept guarantees.
static_assert(!std::is_copy_constructible_v<TeachingApprovalTransactionManager>);
static_assert(!std::is_copy_assignable_v<TeachingApprovalTransactionManager>);
static_assert(!std::is_move_constructible_v<TeachingApprovalTransactionManager>);
static_assert(!std::is_move_assignable_v<TeachingApprovalTransactionManager>);
static_assert(noexcept(ToString(TeachingApprovalState::REVIEW_OPEN)));
static_assert(noexcept(ToString(TeachingHmiPrincipalKind::HMI_KUKA)));
static_assert(noexcept(ToString(TeachingApprovalStatus::OK)));
static_assert(noexcept(ToString(TeachingInvalidationReason::ESTOP_ASSERTED)));
static_assert(noexcept(IsSafeTeachingApprovalId(std::declval<std::string_view>())));
static_assert(noexcept(WipeTeachingApprovalSecret(std::declval<std::string&>())));
static_assert(noexcept(EvaluateTeachingApprovalBeginGuards(std::declval<const TeachingApprovalBeginRequest&>(), std::declval<const TeachingApprovalLiveSnapshot&>(), nullptr)));
static_assert(noexcept(EvaluateTeachingApprovalCommitGuards(std::declval<const TeachingApprovalTransaction&>(), std::declval<const TeachingApprovalCommitRequest&>(), std::declval<const TeachingApprovalLiveSnapshot&>(), nullptr, nullptr)));
static_assert(noexcept(VerifyApprovedTeachingExecutionPermission(std::declval<const TeachingApprovalTransaction&>(), std::declval<const TeachingApprovalLiveSnapshot&>(), nullptr)));

constexpr uint64_t kCapNs = 5000000000ULL;
constexpr uint64_t kBaseNowNs = 1000000000000ULL;  // 1000 s monotonic

std::string FixturePath(const char* rel) { return (std::filesystem::path(ROBOTCONTROLLER_FIXTURE_DIR) / rel).string(); }

bool ReadFileUtf8(const std::string& path, std::string& out) {
    std::ifstream ifs(path, std::ios::binary);
    if (!ifs.is_open()) return false;
    std::ostringstream oss;
    oss << ifs.rdbuf();
    out = oss.str();
    return !out.empty();
}

std::string MakeHex64(const std::string& seed) { return ComputeSha256Hex(seed.data(), seed.size()); }

TeachingExecutionPins MakePins(const char* tag = "b22") {
    TeachingExecutionPins p{};
    p.scene_geometry_hash = MakeHex64(std::string("scene_") + tag);
    p.recipe_content_hash = MakeHex64(std::string("recipe_") + tag);
    p.robot_package_hash = MakeHex64(std::string("robot_") + tag);
    p.skill_catalog_hash = MakeHex64(std::string("catalog_") + tag);
    p.verification_policy_hash = MakeHex64(std::string("policy_") + tag);
    p.calibration_content_hash = MakeHex64(std::string("calib_") + tag);
    p.execution_backend = kTeachingArtifactBackendSimOnly;
    return p;
}

TeachingApprovalLiveSnapshot MakeValidLive(uint64_t now_ns = kBaseNowNs, const TeachingExecutionPins& pins = MakePins()) {
    TeachingApprovalLiveSnapshot s{};
    s.hmi_session_authenticated = true;
    s.principal_kind = TeachingHmiPrincipalKind::HMI_COBOT;
    s.authenticated_client_id = "hmi_cobot_station_01";
    s.operator_session_id = "sess_cobot_9a8b7c6d5e4f3a2b";
    s.has_verified_role = true;
    s.user_role = AuthRole::EXPERT;
    s.role_auth_source = RoleAuthSource::CONFIGURED;
    s.operation_mode = OperationMode::MANUAL_T1;
    s.strict_mastership_policy = true;
    s.mastership_active = true;
    s.mastership_owner_client_id = "hmi_cobot_station_01";
    s.mastership_epoch = 7ULL;
    s.mastership_remaining_ttl_ms = 2000ULL;
    s.daemon_boot_epoch = 3ULL;
    s.current_world_id = "cell_b22_sim";
    s.current_world_revision = 42ULL;
    s.current_pins = pins;
    s.payload_verified = true;
    s.safety_fault_active = false;
    s.estop_active = false;
    s.active_motion = false;
    s.live_arc_active = false;
    s.audit_available = true;
    s.now_monotonic_ns = now_ns;
    return s;
}

TeachingApprovalBeginRequest MakeValidBegin(const std::string& op_id = "op_b22_001",
                                            const TeachingExecutionPins& pins = MakePins()) {
    TeachingApprovalBeginRequest r{};
    r.operation_id = op_id;
    r.template_id = "tpl_b22_seam_s1";
    r.draft_sha256 = MakeHex64("draft_" + op_id);
    r.preview_hash = MakeHex64("preview_" + op_id);
    r.trajectory_digest_sha256 = MakeHex64("traj_" + op_id);
    r.world_id = "cell_b22_sim";
    r.world_revision = 42ULL;
    r.draft_revision = 1ULL;
    r.requested_ttl_ns = kDefaultTeachingApprovalTtlNs;
    r.expected_pins = pins;
    r.operation_state = TeachingApprovalState::PREVIEW_READY;
    r.preview_verified_pass = true;
    return r;
}

TeachingApprovalCommitRequest MakeValidCommit(const TeachingApprovalBeginResult& br) {
    TeachingApprovalCommitRequest c{};
    c.approval_id = br.transaction.approval_id;
    c.operation_id = br.transaction.operation_id;
    c.preview_hash = br.transaction.preview_hash;
    c.one_time_challenge = br.one_time_challenge;
    c.expected_draft_revision = br.transaction.draft_revision;
    return c;
}

// Applies 1 of the 18 §4.9.1 guard failures onto (live, begin_req / commit_req) for systematic testing.
void ApplyGuardFault18(int bit, TeachingApprovalLiveSnapshot& live, TeachingApprovalBeginRequest* begin_req,
                       TeachingApprovalCommitRequest* commit_req, TeachingApprovalStatus& expected_st) {
    switch (bit) {
        case 0: live.hmi_session_authenticated = false; expected_st = TeachingApprovalStatus::UNAUTHENTICATED_PRINCIPAL; break;
        case 1: live.principal_kind = TeachingHmiPrincipalKind::TEACHING_PROPOSAL_ONLY; expected_st = TeachingApprovalStatus::UNAUTHENTICATED_PRINCIPAL; break;
        case 2: live.role_auth_source = RoleAuthSource::SIM_DEFAULT; expected_st = TeachingApprovalStatus::UNCONFIGURED_AUTH_FORBIDDEN; break;
        case 3: live.operation_mode = OperationMode::AUTO; expected_st = TeachingApprovalStatus::MODE_FORBIDDEN; break;
        case 4: live.user_role = AuthRole::ADMIN; expected_st = TeachingApprovalStatus::ROLE_FORBIDDEN; break;
        case 5: live.strict_mastership_policy = false; expected_st = TeachingApprovalStatus::MASTERSHIP_REQUIRED; break;
        case 6: live.mastership_active = false; expected_st = TeachingApprovalStatus::MASTERSHIP_REQUIRED; break;
        case 7: live.authenticated_client_id = "hmi_other_station"; expected_st = TeachingApprovalStatus::MASTERSHIP_REQUIRED; break;
        case 8: live.operator_session_id = (commit_req != nullptr) ? "sess_other_hijacked" : ""; expected_st = TeachingApprovalStatus::UNAUTHENTICATED_PRINCIPAL; break;
        case 9: live.mastership_epoch = (commit_req != nullptr) ? (live.mastership_epoch + 1ULL) : 0ULL; expected_st = TeachingApprovalStatus::MASTERSHIP_REQUIRED; break;
        case 10: live.daemon_boot_epoch = (commit_req != nullptr) ? (live.daemon_boot_epoch + 1ULL) : 0ULL; expected_st = TeachingApprovalStatus::BOOT_EPOCH_MISMATCH; break;
        case 11:
            if (begin_req != nullptr) { begin_req->draft_revision = 0ULL; expected_st = TeachingApprovalStatus::INVALID_ARGUMENT; }
            else if (commit_req != nullptr) { commit_req->expected_draft_revision += 1ULL; expected_st = TeachingApprovalStatus::REVISION_CAS_CONFLICT; }
            break;
        case 12:
            if (begin_req != nullptr) { begin_req->preview_hash = "not_a_sha256"; }
            else if (commit_req != nullptr) { commit_req->preview_hash[0] = (commit_req->preview_hash[0] == 'a') ? 'b' : 'a'; }
            expected_st = TeachingApprovalStatus::PREVIEW_INVALID_OR_DRIFT;
            break;
        case 13: live.current_world_revision += 1ULL; expected_st = TeachingApprovalStatus::PREVIEW_INVALID_OR_DRIFT; break;
        case 14: live.current_pins.scene_geometry_hash[0] = (live.current_pins.scene_geometry_hash[0] == '0') ? '1' : '0'; expected_st = TeachingApprovalStatus::PREVIEW_INVALID_OR_DRIFT; break;
        case 15: live.payload_verified = false; expected_st = TeachingApprovalStatus::SAFETY_INTERLOCK_BLOCKED; break;
        case 16: live.safety_fault_active = true; expected_st = TeachingApprovalStatus::SAFETY_INTERLOCK_BLOCKED; break;
        case 17: live.audit_available = false; expected_st = TeachingApprovalStatus::AUDIT_UNAVAILABLE; break;
        default: break;
    }
}

class MockCommitSink final : public ITeachingApprovalCommitSink {
public:
    TeachingApprovalStatus next_status = TeachingApprovalStatus::OK;
    std::string receipt_to_return = "rcpt_sh10_durable_0001";
    std::string detail_to_return = "OK";
    std::atomic<int> call_count{0};
    TeachingApprovalState observed_state = TeachingApprovalState::INVALIDATED;
    bool observed_challenge_consumed = false;
    uint64_t observed_committed_at_ns = 0ULL;
    std::function<void(const TeachingApprovalTransaction&)> on_persist{};

    TeachingApprovalStatus PersistCommittedApproval(const TeachingApprovalTransaction& committing_tx,
                                                    std::string& out_audit_receipt_id,
                                                    std::string* out_detail) noexcept override {
        call_count.fetch_add(1, std::memory_order_relaxed);
        observed_state = committing_tx.state;
        observed_challenge_consumed = committing_tx.challenge_consumed;
        observed_committed_at_ns = committing_tx.committed_at_monotonic_ns;
        try { if (on_persist) on_persist(committing_tx); } catch (...) {}
        if (next_status == TeachingApprovalStatus::OK) {
            out_audit_receipt_id = receipt_to_return;
            if (out_detail != nullptr) *out_detail = detail_to_return;
        } else {
            out_audit_receipt_id.clear();
            if (out_detail != nullptr) *out_detail = detail_to_return;
        }
        return next_status;
    }
};

const char* GoldenFlowB22Json() {
    return R"({
  "schema_version": "semantic-skill-flow/1.0",
  "world_id": "cell_b22_sim",
  "world_revision": 42,
  "catalog_id": "welding_mvp",
  "catalog_revision": 1,
  "nodes": [
    {"node_id": "s1", "skill_id": "SelectSeam", "version": "1.0",
     "args": {"workpiece_ref": "part_A", "seam_ref": "S1", "recipe_ref": "mig_steel"}},
    {"node_id": "s2", "skill_id": "MoveToApprovedPose", "version": "1.0",
     "args": {"pose_ref": "S1_entry"}},
    {"node_id": "s3", "skill_id": "FollowSeam", "version": "1.0",
     "args": {"seam_ref": "S1"}},
    {"node_id": "s4", "skill_id": "MoveToApprovedPose", "version": "1.0",
     "args": {"pose_ref": "S1_exit"}}
  ]
})";
}

welding::WeldRecipe MakeValidRecipe(const char* id = "mig_steel") {
    welding::WeldRecipe r{};
    r.recipe_id = id;
    r.wire_feed_mm_min = 6000.0; r.voltage_v = 20.5; r.current_a = 175.0; r.travel_speed_mm_s = 80.0;
    r.preflow_ns = 50000000ULL; r.ignition_timeout_ns = 100000000ULL; r.crater_fill_ns = 40000000ULL;
    r.crater_wire_feed_mm_min = 3200.0; r.crater_voltage_v = 16.5; r.postflow_ns = 60000000ULL;
    r.arc_loss_timeout_ns = 25000000ULL; r.stale_feedback_ns = 15000000ULL;
    return r;
}

// ============================================================================
// UNIT 1: All 18 §4.9.1 conditions enforced individually on BOTH BEGIN and COMMIT
// ============================================================================
TEST(TeachingApprovalGuardsR3, Unit1_All18SpecConditionsEnforcedAtBothBeginAndCommit) {
    // Default-constructed live snapshot MUST fail closed completely.
    {
        TeachingApprovalTransactionManager mgr;
        TeachingApprovalBeginResult res{};
        std::string det;
        const auto st = mgr.BeginApproval(MakeValidBegin(), TeachingApprovalLiveSnapshot{}, res, &det);
        EXPECT_NE(st, TeachingApprovalStatus::OK);
        EXPECT_FALSE(det.empty());
        EXPECT_TRUE(res.one_time_challenge.empty());
        EXPECT_TRUE(res.transaction.approval_id.empty());
    }

    // Enum stringification including out-of-range fail-closed UNKNOWN.
    EXPECT_STREQ(ToString(TeachingApprovalState::REVIEW_OPEN), "REVIEW_OPEN");
    EXPECT_STREQ(ToString(static_cast<TeachingApprovalState>(99)), "UNKNOWN");
    EXPECT_STREQ(ToString(TeachingHmiPrincipalKind::HMI_KUKA), "HMI_KUKA");
    EXPECT_STREQ(ToString(static_cast<TeachingHmiPrincipalKind>(99)), "UNKNOWN");
    EXPECT_STREQ(ToString(TeachingApprovalStatus::PERSISTENCE_FAILED), "PERSISTENCE_FAILED");
    EXPECT_STREQ(ToString(static_cast<TeachingApprovalStatus>(99)), "UNKNOWN");
    EXPECT_STREQ(ToString(TeachingInvalidationReason::ESTOP_ASSERTED), "ESTOP_ASSERTED");
    EXPECT_STREQ(ToString(static_cast<TeachingInvalidationReason>(99)), "UNKNOWN");

    // Flip each of the 18 §4.9.1 conditions on BEGIN.
    for (int bit = 0; bit < 18; ++bit) {
        TeachingApprovalTransactionManager mgr;
        auto live = MakeValidLive();
        auto req = MakeValidBegin("op_begin_" + std::to_string(bit));
        TeachingApprovalStatus expected = TeachingApprovalStatus::OK;
        ApplyGuardFault18(bit, live, &req, nullptr, expected);
        TeachingApprovalBeginResult res{};
        res.one_time_challenge = "stale_secret_must_be_wiped";
        std::string det;
        const auto st = mgr.BeginApproval(req, live, res, &det);
        EXPECT_EQ(st, expected) << "BEGIN bit=" << bit << " det=" << det;
        EXPECT_FALSE(det.empty()) << "BEGIN bit=" << bit;
        EXPECT_TRUE(res.one_time_challenge.empty()) << "BEGIN bit=" << bit;
        EXPECT_TRUE(res.transaction.approval_id.empty()) << "BEGIN bit=" << bit;
        EXPECT_TRUE(mgr.ListTransactions().empty()) << "BEGIN bit=" << bit;
    }

    // Also test remaining safety interlocks (estop, active_motion, live_arc) on BOTH BEGIN and COMMIT.
    for (int sc = 0; sc < 3; ++sc) {
        TeachingApprovalTransactionManager mgr;
        auto live = MakeValidLive();
        auto req = MakeValidBegin("op_safety_" + std::to_string(sc));
        if (sc == 0) live.estop_active = true;
        else if (sc == 1) live.active_motion = true;
        else live.live_arc_active = true;
        TeachingApprovalBeginResult br{};
        std::string det;
        EXPECT_EQ(mgr.BeginApproval(req, live, br, &det), TeachingApprovalStatus::SAFETY_INTERLOCK_BLOCKED);
        EXPECT_FALSE(det.empty());
        EXPECT_TRUE(br.one_time_challenge.empty());

        // Now BEGIN clean and inject fault on COMMIT.
        live = MakeValidLive();
        ASSERT_EQ(mgr.BeginApproval(req, live, br, &det), TeachingApprovalStatus::OK);
        live.now_monotonic_ns += 5000000000ULL;
        if (sc == 0) live.estop_active = true;
        else if (sc == 1) live.active_motion = true;
        else live.live_arc_active = true;
        TeachingApprovalTransaction out_tx{};
        EXPECT_EQ(mgr.CommitApproval(MakeValidCommit(br), live, out_tx, &det), TeachingApprovalStatus::SAFETY_INTERLOCK_BLOCKED);
        EXPECT_TRUE(out_tx.approval_id.empty());
        TeachingApprovalTransaction stored{};
        ASSERT_EQ(mgr.GetTransaction(br.transaction.approval_id, stored), TeachingApprovalStatus::OK);
        if (sc == 0 || sc == 2) {
            EXPECT_EQ(stored.state, TeachingApprovalState::INVALIDATED);
            EXPECT_TRUE(stored.challenge_consumed);
        } else {
            EXPECT_NE(stored.state, TeachingApprovalState::APPROVED);
        }
    }

    // Flip each of the 18 §4.9.1 conditions on COMMIT (after valid BEGIN).
    for (int bit = 0; bit < 18; ++bit) {
        TeachingApprovalTransactionManager mgr;
        auto live = MakeValidLive();
        auto breq = MakeValidBegin("op_commit_" + std::to_string(bit));
        TeachingApprovalBeginResult br{};
        std::string det;
        ASSERT_EQ(mgr.BeginApproval(breq, live, br, &det), TeachingApprovalStatus::OK) << "bit=" << bit;
        live.now_monotonic_ns += 1000000000ULL;
        auto creq = MakeValidCommit(br);
        TeachingApprovalStatus expected = TeachingApprovalStatus::OK;
        ApplyGuardFault18(bit, live, nullptr, &creq, expected);
        TeachingApprovalTransaction out_tx{};
        const auto st = mgr.CommitApproval(creq, live, out_tx, &det);
        EXPECT_EQ(st, expected) << "COMMIT bit=" << bit << " det=" << det;
        EXPECT_FALSE(det.empty()) << "COMMIT bit=" << bit;
        EXPECT_TRUE(out_tx.approval_id.empty()) << "COMMIT bit=" << bit;
        TeachingApprovalTransaction stored{};
        ASSERT_EQ(mgr.GetTransaction(br.transaction.approval_id, stored), TeachingApprovalStatus::OK);
        EXPECT_NE(stored.state, TeachingApprovalState::APPROVED) << "COMMIT bit=" << bit;
    }
}

// ============================================================================
// UNIT 2: Explicit §4.9.1 Anti-Bypass Controls (ADMIN, SIM_DEFAULT, non-T1,
//         non-HMI principals, client-supplied identity, legacy 2-bool, hash-only, non-SIM_ONLY)
// ============================================================================
TEST(TeachingApprovalGuardsR3, Unit2_AntiBypassRejectsAdminSimDefaultNonT1SpoofedIdentityAndLegacyFreeze) {
    TeachingApprovalTransactionManager mgr;
    std::string det;

    // All 3 valid Machine HMI principal kinds succeed; all 4 non-HMI kinds + corrupt enum rejected.
    const std::array<TeachingHmiPrincipalKind, 3> valid_hmis{
        TeachingHmiPrincipalKind::HMI_PENDANT, TeachingHmiPrincipalKind::HMI_KUKA, TeachingHmiPrincipalKind::HMI_COBOT};
    for (std::size_t i = 0u; i < valid_hmis.size(); ++i) {
        auto live = MakeValidLive(kBaseNowNs + (i + 1ULL) * 1000000000ULL);
        live.principal_kind = valid_hmis[i];
        TeachingApprovalBeginResult br{};
        ASSERT_EQ(mgr.BeginApproval(MakeValidBegin("op_hmi_" + std::to_string(i)), live, br, &det), TeachingApprovalStatus::OK);
        EXPECT_EQ(br.transaction.state, TeachingApprovalState::REVIEW_OPEN);
        EXPECT_EQ(br.one_time_challenge.size(), 64u);
    }
    const std::array<TeachingHmiPrincipalKind, 5> forbidden_principals{
        TeachingHmiPrincipalKind::UNSPECIFIED_OR_UNAUTHENTICATED,
        TeachingHmiPrincipalKind::TEACHING_PROPOSAL_ONLY,
        TeachingHmiPrincipalKind::STUDIO_READONLY,
        TeachingHmiPrincipalKind::DIAGNOSTIC_READONLY,
        static_cast<TeachingHmiPrincipalKind>(77)};
    for (std::size_t i = 0u; i < forbidden_principals.size(); ++i) {
        auto live = MakeValidLive(kBaseNowNs + 10000000000ULL);
        live.principal_kind = forbidden_principals[i];
        TeachingApprovalBeginResult br{};
        EXPECT_EQ(mgr.BeginApproval(MakeValidBegin("op_forb_" + std::to_string(i)), live, br, &det),
                  TeachingApprovalStatus::UNAUTHENTICATED_PRINCIPAL);
    }

    // "studio-" prefix spoofing rejected even if principal claims HMI_KUKA.
    {
        auto live = MakeValidLive(kBaseNowNs + 11000000000ULL);
        live.authenticated_client_id = "Studio-Spoof-01";
        live.mastership_owner_client_id = "Studio-Spoof-01";
        TeachingApprovalBeginResult br{};
        EXPECT_EQ(mgr.BeginApproval(MakeValidBegin("op_studio_spoof"), live, br, &det),
                  TeachingApprovalStatus::UNAUTHENTICATED_PRINCIPAL);
    }

    // ADMIN does NOT substitute for EXPERT; !has_verified_role rejected; unknown role rejected.
    for (int rc = 0; rc < 3; ++rc) {
        auto live = MakeValidLive(kBaseNowNs + 12000000000ULL);
        if (rc == 0) live.user_role = AuthRole::ADMIN;
        else if (rc == 1) live.has_verified_role = false;
        else live.user_role = static_cast<AuthRole>(99);
        TeachingApprovalBeginResult br{};
        EXPECT_EQ(mgr.BeginApproval(MakeValidBegin("op_role_" + std::to_string(rc)), live, br, &det),
                  TeachingApprovalStatus::ROLE_FORBIDDEN);
    }

    // SIM_DEFAULT, NONE, unknown auth source rejected.
    for (auto src : {RoleAuthSource::NONE, RoleAuthSource::SIM_DEFAULT, static_cast<RoleAuthSource>(99)}) {
        auto live = MakeValidLive(kBaseNowNs + 13000000000ULL);
        live.role_auth_source = src;
        TeachingApprovalBeginResult br{};
        EXPECT_EQ(mgr.BeginApproval(MakeValidBegin("op_auth"), live, br, &det),
                  TeachingApprovalStatus::UNCONFIGURED_AUTH_FORBIDDEN);
    }

    // Non-T1 modes (MANUAL_T2, AUTO, EXT, corrupt enum) rejected.
    for (auto mode : {OperationMode::MANUAL_T2, OperationMode::AUTO, OperationMode::EXT, static_cast<OperationMode>(99)}) {
        auto live = MakeValidLive(kBaseNowNs + 14000000000ULL);
        live.operation_mode = mode;
        TeachingApprovalBeginResult br{};
        EXPECT_EQ(mgr.BeginApproval(MakeValidBegin("op_mode"), live, br, &det), TeachingApprovalStatus::MODE_FORBIDDEN);
    }

    // Non-SIM_ONLY execution backend rejected on BOTH expected_pins and live current_pins.
    {
        auto live = MakeValidLive(kBaseNowNs + 15000000000ULL);
        auto req = MakeValidBegin("op_hw_backend");
        req.expected_pins.execution_backend = "REAL_HARDWARE";
        TeachingApprovalBeginResult br{};
        EXPECT_EQ(mgr.BeginApproval(req, live, br, &det), TeachingApprovalStatus::MODE_FORBIDDEN);

        req = MakeValidBegin("op_hw_backend2");
        live.current_pins.execution_backend = "REAL_HARDWARE";
        EXPECT_EQ(mgr.BeginApproval(req, live, br, &det), TeachingApprovalStatus::MODE_FORBIDDEN);
    }

    // Client-supplied approval identity & legacy two-boolean freeze rejected on BOTH BEGIN and COMMIT.
    {
        auto live = MakeValidLive(kBaseNowNs + 16000000000ULL);
        auto req = MakeValidBegin("op_client_id");
        req.has_client_supplied_approval_identity = true;
        TeachingApprovalBeginResult br{};
        EXPECT_EQ(mgr.BeginApproval(req, live, br, &det), TeachingApprovalStatus::UNAUTHENTICATED_PRINCIPAL);

        req = MakeValidBegin("op_legacy_2bool");
        req.legacy_two_bool_freeze_attempted = true;
        EXPECT_EQ(mgr.BeginApproval(req, live, br, &det), TeachingApprovalStatus::ILLEGAL_STATE_TRANSITION);

        // Open real tx, verify rogue caller trying client-supplied identity / legacy freeze / TEACHING_PROPOSAL_ONLY
        // is rejected WITHOUT DoS-invalidating the legitimate owner's REVIEW_OPEN transaction!
        req = MakeValidBegin("op_anti_dos");
        ASSERT_EQ(mgr.BeginApproval(req, live, br, &det), TeachingApprovalStatus::OK);
        live.now_monotonic_ns += 1000000000ULL;

        auto creq = MakeValidCommit(br);
        creq.has_client_supplied_approval_identity = true;
        TeachingApprovalTransaction out_tx{};
        EXPECT_EQ(mgr.CommitApproval(creq, live, out_tx, &det), TeachingApprovalStatus::UNAUTHENTICATED_PRINCIPAL);

        creq = MakeValidCommit(br);
        creq.legacy_two_bool_freeze_attempted = true;
        EXPECT_EQ(mgr.CommitApproval(creq, live, out_tx, &det), TeachingApprovalStatus::ILLEGAL_STATE_TRANSITION);

        auto rogue_live = live;
        rogue_live.principal_kind = TeachingHmiPrincipalKind::TEACHING_PROPOSAL_ONLY;
        rogue_live.authenticated_client_id = "teaching_mcp_01";
        EXPECT_EQ(mgr.CommitApproval(MakeValidCommit(br), rogue_live, out_tx, &det),
                  TeachingApprovalStatus::UNAUTHENTICATED_PRINCIPAL);

        // Legitimate owner can STILL commit cleanly after rogue attempts!
        ASSERT_EQ(mgr.CommitApproval(MakeValidCommit(br), live, out_tx, &det), TeachingApprovalStatus::OK);
        EXPECT_EQ(out_tx.state, TeachingApprovalState::APPROVED);
        EXPECT_TRUE(out_tx.challenge_consumed);
        EXPECT_FALSE(out_tx.audit_receipt_id.empty());
    }

    // Hash-only commit without an authenticated open transaction fails closed (NOT_FOUND for valid HMI;
    // UNAUTHENTICATED_PRINCIPAL for non-HMI / unauthenticated caller to close existence oracle).
    {
        auto live = MakeValidLive(kBaseNowNs + 18000000000ULL);
        TeachingApprovalCommitRequest forged{};
        forged.approval_id = "appr_0123456789abcdef0123456789abcdef";
        forged.operation_id = "op_never_opened";
        forged.preview_hash = MakeHex64("hash_only_bypass");
        forged.one_time_challenge = MakeHex64("forged_challenge");
        forged.expected_draft_revision = 1ULL;
        TeachingApprovalTransaction out_tx{};
        EXPECT_EQ(mgr.CommitApproval(forged, live, out_tx, &det), TeachingApprovalStatus::NOT_FOUND);

        auto teaching_live = live;
        teaching_live.principal_kind = TeachingHmiPrincipalKind::TEACHING_PROPOSAL_ONLY;
        EXPECT_EQ(mgr.CommitApproval(forged, teaching_live, out_tx, &det), TeachingApprovalStatus::UNAUTHENTICATED_PRINCIPAL);
        TeachingApprovalRejectRequest forged_rej{forged.approval_id, forged.operation_id, "PROBE"};
        EXPECT_EQ(mgr.RejectApproval(forged_rej, teaching_live, out_tx, &det), TeachingApprovalStatus::UNAUTHENTICATED_PRINCIPAL);
    }
}

// ============================================================================
// UNIT 3: One-Time 256-Bit Challenge, Domain Separation, 3-Strike Burn,
//         TTL 120s Independence from Mastership TTL & Monotonic Clock Guards
// ============================================================================
TEST(TeachingApprovalGuardsR3, Unit3_OneTimeChallengeDomainSeparationTtl120sAndMastershipIndependence) {
    TeachingApprovalTransactionManager mgr;
    std::string det;

    // Entropy & uniqueness: 16 challenges must be 64-hex lowercase, all unique, never stored plaintext in tx.
    std::set<std::string> seen_challenges, seen_ids;
    for (int i = 0; i < 16; ++i) {
        auto live = MakeValidLive(kBaseNowNs + static_cast<uint64_t>(i + 1) * 1000000000ULL);
        TeachingApprovalBeginResult br{};
        ASSERT_EQ(mgr.BeginApproval(MakeValidBegin("op_ent_" + std::to_string(i)), live, br, &det), TeachingApprovalStatus::OK);
        EXPECT_TRUE(IsValidTeachingSha256Hex64(br.one_time_challenge));
        EXPECT_TRUE(IsValidTeachingSha256Hex64(br.transaction.challenge_digest));
        EXPECT_NE(br.one_time_challenge, br.transaction.challenge_digest);
        EXPECT_EQ(br.transaction.approval_id.rfind("appr_", 0), 0u);
        EXPECT_EQ(br.transaction.approval_id.size(), 37u);
        EXPECT_TRUE(seen_challenges.insert(br.one_time_challenge).second);
        EXPECT_TRUE(seen_ids.insert(br.transaction.approval_id).second);
    }

    // Non-vacuous domain separation: keep IDENTICAL challenge & challenge_digest, mutate each bound domain field
    // (approval_id, operation_id, operator_session_id) independently — all 3 MUST fail CHALLENGE_INVALID!
    {
        TeachingApprovalTransactionManager m2;
        auto live = MakeValidLive(kBaseNowNs);
        TeachingApprovalBeginResult a{}, b{};
        ASSERT_EQ(m2.BeginApproval(MakeValidBegin("op_dom_a"), live, a, &det), TeachingApprovalStatus::OK);
        ASSERT_EQ(m2.BeginApproval(MakeValidBegin("op_dom_b"), live, b, &det), TeachingApprovalStatus::OK);

        // Baseline standalone guard succeeds with unmodified bound fields.
        ASSERT_EQ(EvaluateTeachingApprovalCommitGuards(a.transaction, MakeValidCommit(a), live, nullptr, &det), TeachingApprovalStatus::OK);
        // 1. Mutate approval_id (keeping same challenge + same challenge_digest).
        {
            auto tx_m = a.transaction; auto c_m = MakeValidCommit(a);
            tx_m.approval_id = "appr_ffffffffffffffffffffffffffffffff";
            c_m.approval_id = tx_m.approval_id;
            EXPECT_EQ(EvaluateTeachingApprovalCommitGuards(tx_m, c_m, live, nullptr, &det), TeachingApprovalStatus::CHALLENGE_INVALID);
        }
        // 2. Mutate operation_id (keeping same challenge + same challenge_digest).
        {
            auto tx_m = a.transaction; auto c_m = MakeValidCommit(a);
            tx_m.operation_id = "op_dom_substituted";
            c_m.operation_id = tx_m.operation_id;
            EXPECT_EQ(EvaluateTeachingApprovalCommitGuards(tx_m, c_m, live, nullptr, &det), TeachingApprovalStatus::CHALLENGE_INVALID);
        }
        // 3. Mutate operator_session_id (keeping same challenge + same challenge_digest).
        {
            auto tx_m = a.transaction; auto l_m = live;
            tx_m.operator_session_id = "sess_other_operator_999";
            l_m.operator_session_id = tx_m.operator_session_id;
            EXPECT_EQ(EvaluateTeachingApprovalCommitGuards(tx_m, MakeValidCommit(a), l_m, nullptr, &det), TeachingApprovalStatus::CHALLENGE_INVALID);
        }

        auto cross = MakeValidCommit(b);
        cross.one_time_challenge = a.one_time_challenge;
        TeachingApprovalTransaction out{};
        EXPECT_EQ(m2.CommitApproval(cross, live, out, &det), TeachingApprovalStatus::CHALLENGE_INVALID);

        // Wrong challenge 3 times auto-invalidates tx B and burns challenge permanently.
        cross.one_time_challenge[0] = (cross.one_time_challenge[0] == '0') ? '1' : '0';
        EXPECT_EQ(m2.CommitApproval(cross, live, out, &det), TeachingApprovalStatus::CHALLENGE_INVALID);
        EXPECT_EQ(m2.CommitApproval(cross, live, out, &det), TeachingApprovalStatus::CHALLENGE_INVALID);
        EXPECT_EQ(det, "challenge_attempts_exceeded_invalidated");

        TeachingApprovalTransaction stored_b{};
        ASSERT_EQ(m2.GetTransaction(b.transaction.approval_id, stored_b), TeachingApprovalStatus::OK);
        EXPECT_EQ(stored_b.state, TeachingApprovalState::INVALIDATED);
        EXPECT_EQ(stored_b.invalidation_reason, TeachingInvalidationReason::CHALLENGE_ATTEMPTS_EXCEEDED);
        EXPECT_TRUE(stored_b.challenge_consumed);
        // Even the real challenge for tx B MUST now fail!
        EXPECT_EQ(m2.CommitApproval(MakeValidCommit(b), live, out, &det), TeachingApprovalStatus::CHALLENGE_INVALID);

        // tx A commits once, then replaying the exact same challenge MUST fail CHALLENGE_INVALID.
        ASSERT_EQ(m2.CommitApproval(MakeValidCommit(a), live, out, &det), TeachingApprovalStatus::OK);
        EXPECT_EQ(out.state, TeachingApprovalState::APPROVED);
        EXPECT_EQ(m2.CommitApproval(MakeValidCommit(a), live, out, &det), TeachingApprovalStatus::CHALLENGE_INVALID);
    }

    // Exact TTL 120s boundary + TTL bounds (0, <1s, >120s, overflow) + mastership TTL independence.
    {
        TeachingApprovalTransactionManager m3;
        auto live = MakeValidLive(kBaseNowNs);

        // Out-of-bounds TTLs rejected fail-closed.
        for (uint64_t bad_ttl : {0ULL, kMinTeachingApprovalTtlNs - 1ULL, kDefaultTeachingApprovalTtlNs + 1ULL}) {
            auto req = MakeValidBegin("op_bad_ttl");
            req.requested_ttl_ns = bad_ttl;
            TeachingApprovalBeginResult br{};
            EXPECT_EQ(m3.BeginApproval(req, live, br, &det), TeachingApprovalStatus::INVALID_ARGUMENT);
        }
        // Timestamp overflow rejected.
        {
            auto ov_live = MakeValidLive((std::numeric_limits<uint64_t>::max)() - 10ULL);
            TeachingApprovalBeginResult br{};
            EXPECT_EQ(m3.BeginApproval(MakeValidBegin("op_ov"), ov_live, br, &det), TeachingApprovalStatus::INVALID_ARGUMENT);
        }

        // Exact boundary: expires_at - 1 ns succeeds; expires_at ns expires!
        TeachingApprovalBeginResult br_ok{}, br_exp{};
        ASSERT_EQ(m3.BeginApproval(MakeValidBegin("op_ttl_ok"), live, br_ok, &det), TeachingApprovalStatus::OK);
        ASSERT_EQ(m3.BeginApproval(MakeValidBegin("op_ttl_exp"), live, br_exp, &det), TeachingApprovalStatus::OK);
        EXPECT_EQ(br_ok.transaction.expires_at_monotonic_ns, kBaseNowNs + kDefaultTeachingApprovalTtlNs);

        // Mastership TTL independence: approval TTL still has 119s left, but mastership expired (remaining_ttl_ms=0)
        // OR spoofed mastership TTL > 10000 ms (trying to stretch mastership using approval TTL) -> REJECT & INVALIDATE!
        {
            TeachingApprovalTransactionManager m_ind;
            TeachingApprovalBeginResult br_m1{}, br_m2{};
            ASSERT_EQ(m_ind.BeginApproval(MakeValidBegin("op_m_exp"), live, br_m1, &det), TeachingApprovalStatus::OK);
            ASSERT_EQ(m_ind.BeginApproval(MakeValidBegin("op_m_big"), live, br_m2, &det), TeachingApprovalStatus::OK);

            auto l1 = live; l1.now_monotonic_ns += 1000000000ULL; l1.mastership_remaining_ttl_ms = 0ULL;
            TeachingApprovalTransaction out{};
            EXPECT_EQ(m_ind.CommitApproval(MakeValidCommit(br_m1), l1, out, &det), TeachingApprovalStatus::MASTERSHIP_REQUIRED);
            TeachingApprovalTransaction s1{};
            ASSERT_EQ(m_ind.GetTransaction(br_m1.transaction.approval_id, s1), TeachingApprovalStatus::OK);
            EXPECT_EQ(s1.state, TeachingApprovalState::INVALIDATED);
            EXPECT_EQ(s1.invalidation_reason, TeachingInvalidationReason::LEASE_EXPIRED);
            EXPECT_TRUE(s1.challenge_consumed);

            auto l2 = live; l2.now_monotonic_ns += 2000000000ULL; l2.mastership_remaining_ttl_ms = 120000ULL;
            EXPECT_EQ(m_ind.CommitApproval(MakeValidCommit(br_m2), l2, out, &det), TeachingApprovalStatus::MASTERSHIP_REQUIRED);
        }

        // Commit at expires_at - 1 ns SUCCEEDS (assuming mastership was renewed).
        auto l_edge = live;
        l_edge.now_monotonic_ns = br_ok.transaction.expires_at_monotonic_ns - 1ULL;
        l_edge.mastership_remaining_ttl_ms = 1800ULL;
        TeachingApprovalTransaction out_ok{};
        ASSERT_EQ(m3.CommitApproval(MakeValidCommit(br_ok), l_edge, out_ok, &det), TeachingApprovalStatus::OK);
        EXPECT_EQ(out_ok.state, TeachingApprovalState::APPROVED);

        // Commit at exact expires_at ns EXPIRES and permanently consumes challenge.
        auto l_exp = l_edge;
        l_exp.now_monotonic_ns = br_exp.transaction.expires_at_monotonic_ns;
        TeachingApprovalTransaction out_exp{};
        EXPECT_EQ(m3.CommitApproval(MakeValidCommit(br_exp), l_exp, out_exp, &det), TeachingApprovalStatus::EXPIRED);
        TeachingApprovalTransaction stored_exp{};
        ASSERT_EQ(m3.GetTransaction(br_exp.transaction.approval_id, stored_exp), TeachingApprovalStatus::OK);
        EXPECT_EQ(stored_exp.state, TeachingApprovalState::EXPIRED);
        EXPECT_TRUE(stored_exp.challenge_consumed);

        // Monotonic clock regression MUST NEVER resurrect expired transaction or open new one!
        auto l_back = l_exp;
        l_back.now_monotonic_ns = kBaseNowNs + 5000000000ULL;
        EXPECT_EQ(m3.CommitApproval(MakeValidCommit(br_exp), l_back, out_exp, &det), TeachingApprovalStatus::INTERNAL_ERROR);
        EXPECT_EQ(det, "monotonic_clock_regression");
        TeachingApprovalBeginResult br_back{};
        EXPECT_EQ(m3.BeginApproval(MakeValidBegin("op_back"), l_back, br_back, &det), TeachingApprovalStatus::INTERNAL_ERROR);

        // WipeTeachingApprovalSecret clears challenge bytes.
        std::string sec = br_ok.one_time_challenge;
        WipeTeachingApprovalSecret(sec);
        EXPECT_TRUE(sec.empty());
    }
}

// ============================================================================
// UNIT 4: Real CF07B TeachingPreviewWorker + SH08 SkillTemplateManifest v1.1
//         End-to-End Integration on Disk verified-workcell-b22.json
// ============================================================================
TEST(TeachingApprovalGuardsR3, Unit4_RealCf07bPreviewArtifactAndSh08V11ManifestIntegration) {
    robotcore::config::RobotPackage pkg{};
    ASSERT_TRUE(robotcore::config::LoadRobotPackage(FixturePath("robot_package_e2_valid.yaml"), pkg).ok);
    TeachingPreviewToolFrame tool{"torch_std", "base", pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad};
    jobs::ToolFrameSnapshot tool_snap{tool.tcp_id, tool.frame_id, tool.tcp_xyz_mm, tool.tcp_rpy_rad};
    const auto q_home = BuildPackageHomeJoints11(pkg);
    std::array<double, 3> xyz_home{}, rpy_home{};
    ASSERT_TRUE(ComputeAuthoritativeTcpPose11(pkg, tool_snap, q_home, xyz_home, rpy_home));

    std::string raw_world;
    ASSERT_TRUE(ReadFileUtf8(FixturePath("teaching/verified-workcell-b22.json"), raw_world));
    TeachingWorldHandle world;
    std::string det;
    TeachingWorldValidationPolicy wpol{}; wpol.require_sim_phase1 = true; wpol.require_fixture = true; wpol.require_clamp = true;
    ASSERT_EQ(BuildVerifiedTeachingWorldSnapshot(raw_world, kCapNs, wpol, world, &det), TeachingWorldStatus::OK) << det;

    TeachingSkillCatalogHandle catalog;
    ASSERT_EQ(BuildDefaultWeldingMvpCatalog(catalog, &det), TeachingCatalogStatus::OK) << det;

    TeachingApprovedAssetsInput ai{};
    ai.recipes.push_back(MakeValidRecipe("mig_steel"));
    ai.poses.push_back({"S1_entry", "wp_b22", {5.0, 0.0, 0.0, rpy_home[0], rpy_home[1], rpy_home[2]}, 100.0});
    ai.poses.push_back({"S1_exit", "wp_b22", {18.0, 0.0, 8.0, rpy_home[0], rpy_home[1], rpy_home[2]}, 100.0});
    ai.paths.push_back({"path_S1_v1", "wp_b22", {
        {5.0, 0.0, 0.0, rpy_home[0], rpy_home[1], rpy_home[2]},
        {12.0, 0.0, 0.0, rpy_home[0], rpy_home[1], rpy_home[2]},
        {18.0, 0.0, 0.0, rpy_home[0], rpy_home[1], rpy_home[2]}
    }});
    TeachingApprovedAssetsHandle assets;
    ASSERT_EQ(BuildVerifiedTeachingApprovedAssets(ai, assets, &pkg.safety, &det), TeachingCatalogStatus::OK) << det;

    TeachingPreviewContextInput cin{};
    cin.world = world; cin.catalog = catalog; cin.assets = assets; cin.package = pkg; cin.tool = tool;
    cin.start_q11 = q_home; cin.nominal_T_base_workpiece = world->frames[0].transform_parent_to_frame;
    cin.collision_policy.floor_z_mm = -250.0; cin.collision_policy.safety_margin_mm = 8.0;
    cin.collision_policy.workpiece_torch_clearance_mm = 1.5; cin.collision_policy.max_scene_age_ns = 10000000000ULL;
    cin.collision_policy.substeps_per_segment = 8u; cin.collision_policy.max_tcp_substep_mm = 25.0;
    cin.zones.cartesian_count = 1u; cin.zones.cartesian[0].id = 1u;
    cin.zones.cartesian[0].mode = robotcore::safety::ZoneMode::INSIDE_PERMITTED;
    cin.zones.cartesian[0].min_xyz_mm = {-2000.0, -2000.0, -500.0};
    cin.zones.cartesian[0].max_xyz_mm = {2000.0, 2000.0, 2500.0};
    cin.zones.cartesian[0].check_flange_and_wrist = false;
    cin.envelope = {4.0, 4.0, 3.0, 1.5, 1.5, 2.0};
    cin.pins.robot_model_id = pkg.kinematics.name; cin.pins.tcp_id = tool.tcp_id; cin.pins.workpiece_frame_id = "wp_b22";
    cin.pins.sensor_calibration_id = "calib_b22_v1"; cin.pins.payload_id = "payload_torch_v1";
    cin.pins.tcp_revision = 3ULL; cin.pins.workpiece_frame_revision = 5ULL; cin.pins.sensor_calib_revision = 7ULL;
    cin.pins.workspace_zones_revision = 2ULL; cin.pins.payload_revision = 4ULL;
    cin.pins.required_object_ids = {"part_A", "fixture_B", "clamp_C"};
    cin.payload_verified = true; cin.now_monotonic_ns = kCapNs + 1000000ULL; cin.max_world_age_ns = 10000000000ULL;

    TeachingPreviewContextHandle pctx;
    ASSERT_EQ(BuildVerifiedTeachingPreviewContext(cin, pctx, &det), TeachingPreviewStatus::OK) << det;

    TeachingPreviewWorker worker;
    TeachingPreviewRequest preq{};
    preq.operation_id = "op_sh09_golden_b22";
    preq.raw_semantic_flow_json = GoldenFlowB22Json();
    preq.context = pctx;
    ASSERT_EQ(worker.SubmitPreview(preq, {}, &det), TeachingWorkerStatus::ACCEPTED) << det;
    TeachingPreviewArtifactHandle art;
    ASSERT_EQ(worker.WaitForCompletion(preq.operation_id, 15000u, art), TeachingWorkerStatus::OK);
    ASSERT_NE(art, nullptr);
    ASSERT_EQ(art->outcome, TeachingPreviewOutcome::PASS) << art->detail;
    ASSERT_TRUE(VerifyTeachingPreviewArtifactIntegrity(*art, &det)) << det;

    // Build real SH08 v1.1 draft record bound to the exact artifact native_skill_flow_sha256 & pins.
    LoweredTeachingProgram lowered{};
    ASSERT_EQ(ResolveAndLowerSemanticSkillFlow(GoldenFlowB22Json(), *world, *catalog, *assets, SemanticLoweringOptions{}, lowered, &det), SemanticResolveStatus::OK);
    SkillTemplateRecord tpl_v11{};
    tpl_v11.status = SkillTemplateStatus::DRAFT_PROPOSAL;
    tpl_v11.saved_revision = 1ULL;
    tpl_v11.manifest.schema_version = kSkillTemplateSchemaV11;
    tpl_v11.manifest.template_id = "tpl_sh09_golden_b22";
    tpl_v11.manifest.skill_flow_json = lowered.native_skill_flow_json;
    tpl_v11.manifest.skill_flow_canonical_sha256 = art->native_skill_flow_sha256;
    tpl_v11.manifest.robot_model_id = pkg.kinematics.name;
    tpl_v11.manifest.tcp_id = tool.tcp_id; tpl_v11.manifest.tcp_revision = 3ULL;
    tpl_v11.manifest.workpiece_frame_id = "wp_b22"; tpl_v11.manifest.workpiece_frame_revision = 5ULL;
    tpl_v11.manifest.sensor_calibration_id = "calib_b22_v1"; tpl_v11.manifest.sensor_calib_revision = 7ULL;
    tpl_v11.manifest.workspace_zones_revision = 2ULL;
    tpl_v11.manifest.payload_id = "payload_torch_v1"; tpl_v11.manifest.payload_revision = 4ULL;
    tpl_v11.manifest.approved_perception_model_hashes = {MakeHex64("perc_model_b22")};
    tpl_v11.manifest.teaching_pins = art->pins;

    auto live = MakeValidLive(kBaseNowNs, art->pins);
    live.current_world_id = art->world_id;
    live.current_world_revision = art->world_revision;

    TeachingApprovalBeginRequest breq{};
    breq.operation_id = art->operation_id;
    breq.template_id = tpl_v11.manifest.template_id;
    breq.draft_sha256 = art->draft_sha256;
    breq.preview_hash = art->preview_hash;
    breq.trajectory_digest_sha256 = art->trajectory_digest_sha256;
    breq.world_id = art->world_id;
    breq.world_revision = art->world_revision;
    breq.draft_revision = 1ULL;
    breq.expected_pins = art->pins;
    breq.operation_state = TeachingApprovalState::PREVIEW_READY;
    breq.preview_verified_pass = true;
    breq.preview_artifact = art.get();
    breq.template_record = &tpl_v11;

    // Negative control 1: tampered artifact rejected.
    {
        TeachingPreviewArtifact tampered = *art;
        tampered.preview_hash[0] = (tampered.preview_hash[0] == 'a') ? 'b' : 'a';
        auto bad_req = breq; bad_req.preview_artifact = &tampered;
        TeachingApprovalTransactionManager m_bad;
        TeachingApprovalBeginResult br_bad{};
        EXPECT_EQ(m_bad.BeginApproval(bad_req, live, br_bad, &det), TeachingApprovalStatus::PREVIEW_INVALID_OR_DRIFT);
    }
    // Negative control 2: legacy v1.0 template rejected with MODE_FORBIDDEN.
    {
        SkillTemplateRecord tpl_v10 = tpl_v11;
        tpl_v10.manifest.schema_version = kSkillTemplateSchemaV10;
        tpl_v10.manifest.teaching_pins = std::nullopt;
        auto bad_req = breq; bad_req.template_record = &tpl_v10;
        TeachingApprovalTransactionManager m_bad;
        TeachingApprovalBeginResult br_bad{};
        EXPECT_EQ(m_bad.BeginApproval(bad_req, live, br_bad, &det), TeachingApprovalStatus::MODE_FORBIDDEN);
    }
    // Negative control 3: template v1.1 with mismatched skill_flow_canonical_sha256 rejected.
    {
        SkillTemplateRecord tpl_bad_sf = tpl_v11;
        tpl_bad_sf.manifest.skill_flow_canonical_sha256[0] = (tpl_bad_sf.manifest.skill_flow_canonical_sha256[0] == 'a') ? 'b' : 'a';
        auto bad_req = breq; bad_req.template_record = &tpl_bad_sf;
        TeachingApprovalTransactionManager m_bad;
        TeachingApprovalBeginResult br_bad{};
        EXPECT_EQ(m_bad.BeginApproval(bad_req, live, br_bad, &det), TeachingApprovalStatus::PREVIEW_INVALID_OR_DRIFT);
    }
    // Negative control 4: template already APPROVED_FROZEN rejected.
    {
        SkillTemplateRecord tpl_frozen = tpl_v11;
        tpl_frozen.status = SkillTemplateStatus::APPROVED_FROZEN;
        auto bad_req = breq; bad_req.template_record = &tpl_frozen;
        TeachingApprovalTransactionManager m_bad;
        TeachingApprovalBeginResult br_bad{};
        EXPECT_EQ(m_bad.BeginApproval(bad_req, live, br_bad, &det), TeachingApprovalStatus::ILLEGAL_STATE_TRANSITION);
    }
    // Negative control 5: tampered or empty skill_flow_json (keeping skill_flow_canonical_sha256 unchanged!) rejected at BEGIN & COMMIT.
    {
        SkillTemplateRecord tpl_tampered_sf = tpl_v11;
        tpl_tampered_sf.manifest.skill_flow_json = "{\"schema_version\":\"skill-flow/1.0\",\"nodes\":[]}";
        auto bad_req = breq; bad_req.template_record = &tpl_tampered_sf;
        TeachingApprovalTransactionManager m_bad;
        TeachingApprovalBeginResult br_bad{};
        EXPECT_EQ(m_bad.BeginApproval(bad_req, live, br_bad, &det), TeachingApprovalStatus::PREVIEW_INVALID_OR_DRIFT);
        EXPECT_EQ(det, "template_record_skill_flow_hash_mismatch");

        SkillTemplateRecord tpl_empty_sf = tpl_v11;
        tpl_empty_sf.manifest.skill_flow_json.clear();
        bad_req.template_record = &tpl_empty_sf;
        EXPECT_EQ(m_bad.BeginApproval(bad_req, live, br_bad, &det), TeachingApprovalStatus::PREVIEW_INVALID_OR_DRIFT);

        // Unapproved record invariants: saved_revision==0, approved_ts_ms!=0, non-empty template_sha256 rejected.
        SkillTemplateRecord tpl_rev0 = tpl_v11; tpl_rev0.saved_revision = 0ULL;
        bad_req.template_record = &tpl_rev0;
        EXPECT_EQ(m_bad.BeginApproval(bad_req, live, br_bad, &det), TeachingApprovalStatus::PREVIEW_INVALID_OR_DRIFT);
        SkillTemplateRecord tpl_ats = tpl_v11; tpl_ats.approved_ts_ms = 12345;
        bad_req.template_record = &tpl_ats;
        EXPECT_EQ(m_bad.BeginApproval(bad_req, live, br_bad, &det), TeachingApprovalStatus::PREVIEW_INVALID_OR_DRIFT);
        SkillTemplateRecord tpl_sha = tpl_v11; tpl_sha.manifest.template_sha256 = MakeHex64("pre_frozen_sha");
        bad_req.template_record = &tpl_sha;
        EXPECT_EQ(m_bad.BeginApproval(bad_req, live, br_bad, &det), TeachingApprovalStatus::PREVIEW_INVALID_OR_DRIFT);
        SkillTemplateRecord tpl_hw = tpl_v11; tpl_hw.manifest.teaching_pins->execution_backend = "REAL_HARDWARE";
        bad_req.template_record = &tpl_hw;
        EXPECT_EQ(m_bad.BeginApproval(bad_req, live, br_bad, &det), TeachingApprovalStatus::MODE_FORBIDDEN);
    }

    // Happy Path E2E: BEGIN -> tampered skill_flow_json rejected at COMMIT -> clean COMMIT -> VerifyApprovedTeachingExecutionPermission.
    TeachingApprovalTransactionManager mgr;
    TeachingApprovalBeginResult br{};
    ASSERT_EQ(mgr.BeginApproval(breq, live, br, &det), TeachingApprovalStatus::OK) << det;
    auto creq = MakeValidCommit(br);
    creq.preview_artifact = art.get();
    SkillTemplateRecord tpl_commit_tampered = tpl_v11;
    tpl_commit_tampered.manifest.skill_flow_json = "{\"schema_version\":\"skill-flow/1.0\",\"nodes\":[]}";
    creq.template_record = &tpl_commit_tampered;
    live.now_monotonic_ns += 1000000000ULL;
    TeachingApprovalTransaction bad_commit_out{};
    EXPECT_EQ(mgr.CommitApproval(creq, live, bad_commit_out, &det), TeachingApprovalStatus::PREVIEW_INVALID_OR_DRIFT);
    EXPECT_EQ(det, "template_record_skill_flow_hash_mismatch");

    creq.template_record = &tpl_v11;
    live.now_monotonic_ns += 1000000000ULL;
    TeachingApprovalTransaction approved{};
    ASSERT_EQ(mgr.CommitApproval(creq, live, approved, &det), TeachingApprovalStatus::OK) << det;
    EXPECT_EQ(approved.state, TeachingApprovalState::APPROVED);
    EXPECT_EQ(approved.preview_hash, art->preview_hash);
    EXPECT_EQ(approved.scene_geometry_hash, art->pins.scene_geometry_hash);
    EXPECT_EQ(approved.recipe_content_hash, art->pins.recipe_content_hash);
    EXPECT_EQ(VerifyApprovedTeachingExecutionPermission(approved, live, &det), TeachingApprovalStatus::OK) << det;

    // Post-approval E-stop or lease epoch bump immediately revokes execution permission!
    auto estop_live = live; estop_live.estop_active = true;
    EXPECT_EQ(VerifyApprovedTeachingExecutionPermission(approved, estop_live, &det), TeachingApprovalStatus::SAFETY_INTERLOCK_BLOCKED);
    auto takeover_live = live; takeover_live.mastership_epoch += 1ULL;
    EXPECT_EQ(VerifyApprovedTeachingExecutionPermission(approved, takeover_live, &det), TeachingApprovalStatus::MASTERSHIP_REQUIRED);
}

// ============================================================================
// UNIT 5: Reject, SH10 CommitSink Failure Quarantine, CAS Conflicts,
//         Invalidation, Self-Aliasing & Concurrent Commit-vs-Estop Race
// ============================================================================
TEST(TeachingApprovalGuardsR3, Unit5_RejectCommitSinkQuarantineCasSelfAliasAndConcurrentEstopRace) {
    std::string det;

    // 1. REJECT_TEACHING_APPROVAL happy path + double reject + commit after reject blocked.
    {
        TeachingApprovalTransactionManager mgr;
        auto live = MakeValidLive(kBaseNowNs);
        TeachingApprovalBeginResult br{};
        ASSERT_EQ(mgr.BeginApproval(MakeValidBegin("op_rej"), live, br, &det), TeachingApprovalStatus::OK);
        live.now_monotonic_ns += 1000000000ULL;

        TeachingApprovalRejectRequest rreq{br.transaction.approval_id, br.transaction.operation_id, "OPERATOR_REJECTED_CLEARANCE"};
        // Unauthorized caller cannot reject owner's open review.
        auto rogue = live; rogue.principal_kind = TeachingHmiPrincipalKind::TEACHING_PROPOSAL_ONLY;
        TeachingApprovalTransaction out_rej{};
        EXPECT_EQ(mgr.RejectApproval(rreq, rogue, out_rej, &det), TeachingApprovalStatus::UNAUTHENTICATED_PRINCIPAL);

        // Owner rejects cleanly.
        ASSERT_EQ(mgr.RejectApproval(rreq, live, out_rej, &det), TeachingApprovalStatus::OK);
        EXPECT_EQ(out_rej.state, TeachingApprovalState::REJECTED);
        EXPECT_EQ(out_rej.reject_reason_code, "OPERATOR_REJECTED_CLEARANCE");
        EXPECT_TRUE(out_rej.challenge_consumed);
        // Double reject & post-reject commit fail closed.
        EXPECT_EQ(mgr.RejectApproval(rreq, live, out_rej, &det), TeachingApprovalStatus::ILLEGAL_STATE_TRANSITION);
        EXPECT_EQ(mgr.CommitApproval(MakeValidCommit(br), live, out_rej, &det), TeachingApprovalStatus::CHALLENGE_INVALID);

        // After REJECTED, operator MAY begin a new approval for a new draft revision of the same operation.
        auto breq2 = MakeValidBegin("op_rej"); breq2.draft_revision = 2ULL;
        TeachingApprovalBeginResult br2{};
        ASSERT_EQ(mgr.BeginApproval(breq2, live, br2, &det), TeachingApprovalStatus::OK);
        EXPECT_NE(br2.transaction.approval_id, br.transaction.approval_id);
        TeachingApprovalTransaction latest{};
        ASSERT_EQ(mgr.FindLatestForOperation("op_rej", latest), TeachingApprovalStatus::OK);
        EXPECT_EQ(latest.approval_id, br2.transaction.approval_id);
    }

    // 2. D3-A SH10 ITeachingApprovalCommitSink: 2-phase unlocked re-entrancy (0 deadlock), committed_at_monotonic_ns,
    //    deterministic E-stop preemption during COMMITTING (never publishes APPROVED), and disk-full failure quarantine.
    {
        MockCommitSink sink;
        TeachingApprovalTransactionManager mgr(&sink);
        auto live = MakeValidLive(kBaseNowNs);
        TeachingApprovalBeginResult br_ok{}, br_fail{}, br_bad_rcpt{}, br_estop{};
        ASSERT_EQ(mgr.BeginApproval(MakeValidBegin("op_sink_ok"), live, br_ok, &det), TeachingApprovalStatus::OK);
        ASSERT_EQ(mgr.BeginApproval(MakeValidBegin("op_sink_fail"), live, br_fail, &det), TeachingApprovalStatus::OK);
        ASSERT_EQ(mgr.BeginApproval(MakeValidBegin("op_sink_bad_rcpt"), live, br_bad_rcpt, &det), TeachingApprovalStatus::OK);
        ASSERT_EQ(mgr.BeginApproval(MakeValidBegin("op_sink_estop"), live, br_estop, &det), TeachingApprovalStatus::OK);

        // Sink re-entrantly queries mgr (GetTransaction / FindLatestForOperation / ListTransactions) -> 0 deadlock!
        bool reentrant_ok = false;
        sink.on_persist = [&](const TeachingApprovalTransaction& ctx) {
            TeachingApprovalTransaction q1{}, q2{};
            const auto s1 = mgr.GetTransaction(ctx.approval_id, q1);
            const auto s2 = mgr.FindLatestForOperation(ctx.operation_id, q2);
            const auto all = mgr.ListTransactions();
            reentrant_ok = (s1 == TeachingApprovalStatus::OK && s2 == TeachingApprovalStatus::OK &&
                            q1.state == TeachingApprovalState::COMMITTING && all.size() == 4u);
        };
        live.now_monotonic_ns += 500000000ULL;
        TeachingApprovalTransaction out{};
        ASSERT_EQ(mgr.CommitApproval(MakeValidCommit(br_ok), live, out, &det), TeachingApprovalStatus::OK);
        EXPECT_TRUE(reentrant_ok);
        EXPECT_EQ(sink.observed_state, TeachingApprovalState::COMMITTING);
        EXPECT_TRUE(sink.observed_challenge_consumed);
        EXPECT_EQ(sink.observed_committed_at_ns, live.now_monotonic_ns);
        EXPECT_EQ(out.audit_receipt_id, "rcpt_sh10_durable_0001");
        sink.on_persist = {};

        // Deterministic E-stop preemption DURING unlocked PersistCommittedApproval:
        // InvalidateAllActive(ESTOP_ASSERTED) runs WITHOUT blocking on disk sink and prevents APPROVED publication!
        {
            std::atomic<bool> sink_entered{false}, release_sink{false};
            sink.on_persist = [&](const TeachingApprovalTransaction&) {
                sink_entered.store(true, std::memory_order_release);
                while (!release_sink.load(std::memory_order_acquire)) { std::this_thread::yield(); }
            };
            TeachingApprovalStatus commit_st = TeachingApprovalStatus::OK;
            TeachingApprovalTransaction commit_out{};
            std::string commit_det;
            std::thread commit_thr([&]() {
                commit_st = mgr.CommitApproval(MakeValidCommit(br_estop), live, commit_out, &commit_det);
            });
            while (!sink_entered.load(std::memory_order_acquire)) { std::this_thread::yield(); }
            // InvalidateAllActive must complete immediately while sink is blocked AND invalidate COMMITTING + APPROVED!
            const std::size_t inv_n = mgr.InvalidateAllActive(TeachingInvalidationReason::ESTOP_ASSERTED, live.now_monotonic_ns, true);
            EXPECT_GE(inv_n, 2u);  // br_estop (COMMITTING) + br_ok (APPROVED) + remaining REVIEW_OPEN
            release_sink.store(true, std::memory_order_release);
            commit_thr.join();
            sink.on_persist = {};
            EXPECT_EQ(commit_st, TeachingApprovalStatus::SAFETY_INTERLOCK_BLOCKED);
            EXPECT_EQ(commit_det, "transaction_invalidated_during_commit");
            EXPECT_TRUE(commit_out.approval_id.empty());
            TeachingApprovalTransaction stored_e{};
            ASSERT_EQ(mgr.GetTransaction(br_estop.transaction.approval_id, stored_e), TeachingApprovalStatus::OK);
            EXPECT_EQ(stored_e.state, TeachingApprovalState::INVALIDATED);
            EXPECT_EQ(stored_e.invalidation_reason, TeachingInvalidationReason::ESTOP_ASSERTED);
            EXPECT_TRUE(stored_e.challenge_consumed);
            // Even after E-stop clears, VerifyApprovedTeachingExecutionPermission MUST reject!
            EXPECT_NE(VerifyApprovedTeachingExecutionPermission(stored_e, live, &det), TeachingApprovalStatus::OK);
        }

        // Re-open fresh tx for disk-full and bad-receipt sink checks (since E-stop invalidated prior open ones).
        ASSERT_EQ(mgr.BeginApproval(MakeValidBegin("op_sink_fail2"), live, br_fail, &det), TeachingApprovalStatus::OK);
        ASSERT_EQ(mgr.BeginApproval(MakeValidBegin("op_sink_bad_rcpt2"), live, br_bad_rcpt, &det), TeachingApprovalStatus::OK);

        // Sink disk-full failure MUST quarantine as INVALIDATED (PERSISTENCE_ERROR) + keep challenge burned!
        sink.next_status = TeachingApprovalStatus::PERSISTENCE_FAILED;
        sink.detail_to_return = "disk_full_journal_write";
        EXPECT_EQ(mgr.CommitApproval(MakeValidCommit(br_fail), live, out, &det), TeachingApprovalStatus::PERSISTENCE_FAILED);
        EXPECT_EQ(det, "disk_full_journal_write");
        EXPECT_TRUE(out.approval_id.empty());
        TeachingApprovalTransaction stored{};
        ASSERT_EQ(mgr.GetTransaction(br_fail.transaction.approval_id, stored), TeachingApprovalStatus::OK);
        EXPECT_EQ(stored.state, TeachingApprovalState::INVALIDATED);
        EXPECT_EQ(stored.invalidation_reason, TeachingInvalidationReason::PERSISTENCE_ERROR);
        EXPECT_TRUE(stored.challenge_consumed);
        EXPECT_TRUE(stored.audit_receipt_id.empty());
        EXPECT_EQ(stored.committed_at_monotonic_ns, 0ULL);
        // Retrying with the same challenge MUST fail CHALLENGE_INVALID even if sink recovers!
        sink.next_status = TeachingApprovalStatus::OK;
        EXPECT_EQ(mgr.CommitApproval(MakeValidCommit(br_fail), live, out, &det), TeachingApprovalStatus::CHALLENGE_INVALID);

        // Sink returning unsafe receipt ID (path traversal) MUST also fail closed with exact detail!
        sink.detail_to_return = "OK";
        sink.receipt_to_return = "../evil_receipt";
        EXPECT_EQ(mgr.CommitApproval(MakeValidCommit(br_bad_rcpt), live, out, &det), TeachingApprovalStatus::PERSISTENCE_FAILED);
        EXPECT_EQ(det, "commit_sink_returned_invalid_receipt_id");
        ASSERT_EQ(mgr.GetTransaction(br_bad_rcpt.transaction.approval_id, stored), TeachingApprovalStatus::OK);
        EXPECT_EQ(stored.state, TeachingApprovalState::INVALIDATED);
    }

    // 3. Concurrent active review CAS conflict + REAL retention-256 eviction (never evict APPROVED) & exhaustion.
    {
        TeachingApprovalTransactionManager mgr;
        auto live = MakeValidLive(kBaseNowNs);
        TeachingApprovalBeginResult br{};
        ASSERT_EQ(mgr.BeginApproval(MakeValidBegin("op_dup"), live, br, &det), TeachingApprovalStatus::OK);
        TeachingApprovalBeginResult br_dup{};
        EXPECT_EQ(mgr.BeginApproval(MakeValidBegin("op_dup"), live, br_dup, &det), TeachingApprovalStatus::REVISION_CAS_CONFLICT);
        // Active open cap = 64.
        for (std::size_t i = 1u; i < kMaxActiveTeachingApprovals; ++i) {
            TeachingApprovalBeginResult tmp{};
            ASSERT_EQ(mgr.BeginApproval(MakeValidBegin("op_cap_" + std::to_string(i)), live, tmp, &det), TeachingApprovalStatus::OK);
        }
        TeachingApprovalBeginResult br_over{};
        EXPECT_EQ(mgr.BeginApproval(MakeValidBegin("op_cap_overflow"), live, br_over, &det), TeachingApprovalStatus::REVISION_CAS_CONFLICT);
        // Default InvalidateAllActive (include_approved = true) clears all 64 open reviews with sanitized enum fallback.
        EXPECT_EQ(mgr.InvalidateAllActive(static_cast<TeachingInvalidationReason>(99), live.now_monotonic_ns), kMaxActiveTeachingApprovals);
        TeachingApprovalTransaction s0{};
        ASSERT_EQ(mgr.GetTransaction(br.transaction.approval_id, s0), TeachingApprovalStatus::OK);
        EXPECT_EQ(s0.state, TeachingApprovalState::INVALIDATED);
        EXPECT_EQ(s0.invalidation_reason, TeachingInvalidationReason::SAFETY_FAULT);

        // Real retention-256 test: 10 APPROVED records survive while 260 terminal REJECTED records get evicted.
        TeachingApprovalTransactionManager m_ret;
        std::vector<std::string> approved_ids;
        for (int i = 0; i < 10; ++i) {
            TeachingApprovalBeginResult b_i{}; TeachingApprovalTransaction a_i{};
            ASSERT_EQ(m_ret.BeginApproval(MakeValidBegin("op_keep_" + std::to_string(i)), live, b_i, &det), TeachingApprovalStatus::OK);
            ASSERT_EQ(m_ret.CommitApproval(MakeValidCommit(b_i), live, a_i, &det), TeachingApprovalStatus::OK);
            approved_ids.push_back(a_i.approval_id);
        }
        for (int i = 0; i < 260; ++i) {
            TeachingApprovalBeginResult b_i{}; TeachingApprovalTransaction r_i{};
            ASSERT_EQ(m_ret.BeginApproval(MakeValidBegin("op_evict_" + std::to_string(i)), live, b_i, &det), TeachingApprovalStatus::OK);
            TeachingApprovalRejectRequest rr{b_i.transaction.approval_id, b_i.transaction.operation_id, "EVICT_TEST"};
            ASSERT_EQ(m_ret.RejectApproval(rr, live, r_i, &det), TeachingApprovalStatus::OK);
        }
        EXPECT_EQ(m_ret.ListTransactions().size(), kMaxRetainedTeachingApprovals);
        for (const auto& aid : approved_ids) {
            TeachingApprovalTransaction chk{};
            ASSERT_EQ(m_ret.GetTransaction(aid, chk), TeachingApprovalStatus::OK);
            EXPECT_EQ(chk.state, TeachingApprovalState::APPROVED);
        }

        // Fill 256 APPROVED records -> 257th BEGIN must fail closed (approval_retention_capacity_exhausted).
        TeachingApprovalTransactionManager m_full;
        for (std::size_t i = 0u; i < kMaxRetainedTeachingApprovals; ++i) {
            TeachingApprovalBeginResult b_i{}; TeachingApprovalTransaction a_i{};
            ASSERT_EQ(m_full.BeginApproval(MakeValidBegin("op_full_" + std::to_string(i)), live, b_i, &det), TeachingApprovalStatus::OK);
            ASSERT_EQ(m_full.CommitApproval(MakeValidCommit(b_i), live, a_i, &det), TeachingApprovalStatus::OK);
        }
        TeachingApprovalBeginResult b_overflow{};
        EXPECT_EQ(m_full.BeginApproval(MakeValidBegin("op_full_257"), live, b_overflow, &det), TeachingApprovalStatus::REVISION_CAS_CONFLICT);
        EXPECT_EQ(det, "approval_retention_capacity_exhausted");
    }

    // 4. Full self-aliasing safety (out_detail aliased into EVERY output struct + GetTransaction self-alias).
    {
        TeachingApprovalTransactionManager mgr;
        auto live = MakeValidLive(kBaseNowNs);
        TeachingApprovalBeginResult br{};
        // Alias out_detail to &br.one_time_challenge AND &br.transaction.approval_id!
        ASSERT_EQ(mgr.BeginApproval(MakeValidBegin("op_alias_long_heap_identifier_0123456789abcdef"), live, br, &br.one_time_challenge),
                  TeachingApprovalStatus::OK);
        EXPECT_EQ(br.one_time_challenge.size(), 64u);
        TeachingApprovalBeginResult br2{};
        ASSERT_EQ(mgr.BeginApproval(MakeValidBegin("op_alias_tx_field_0123456789abcdef"), live, br2, &br2.transaction.approval_id),
                  TeachingApprovalStatus::OK);
        EXPECT_EQ(br2.transaction.approval_id.size(), 37u);
        EXPECT_NE(br2.transaction.approval_id, "OK");

        // Alias out_detail to &out_tx.audit_receipt_id on CommitApproval (both success and failure).
        TeachingApprovalTransaction aliased_tx = br.transaction;
        ASSERT_EQ(mgr.CommitApproval(MakeValidCommit(br), live, aliased_tx, &aliased_tx.audit_receipt_id), TeachingApprovalStatus::OK);
        EXPECT_EQ(aliased_tx.state, TeachingApprovalState::APPROVED);
        EXPECT_EQ(aliased_tx.audit_receipt_id.rfind("rcpt_", 0), 0u);
        EXPECT_NE(aliased_tx.audit_receipt_id, "OK");
        // Failed commit with out_detail aliased to &aliased_tx.approval_id must keep approval_id cleared (not error text).
        EXPECT_EQ(mgr.CommitApproval(MakeValidCommit(br), live, aliased_tx, &aliased_tx.approval_id), TeachingApprovalStatus::CHALLENGE_INVALID);
        EXPECT_TRUE(aliased_tx.approval_id.empty());

        // Alias out_detail to &out_rej.reject_reason_code on RejectApproval.
        TeachingApprovalTransaction out_rej{};
        TeachingApprovalRejectRequest rr{br2.transaction.approval_id, br2.transaction.operation_id, "ALIAS_REASON_LONG_HEAP_STR"};
        ASSERT_EQ(mgr.RejectApproval(rr, live, out_rej, &out_rej.reject_reason_code), TeachingApprovalStatus::OK);
        EXPECT_EQ(out_rej.reject_reason_code, "ALIAS_REASON_LONG_HEAP_STR");
        ASSERT_EQ(mgr.GetTransaction(out_rej.approval_id, out_rej), TeachingApprovalStatus::OK);
        EXPECT_EQ(out_rej.state, TeachingApprovalState::REJECTED);
    }

    // 5. Multithreaded G5-10 race: CommitApproval racing against InvalidateAllActive(ESTOP_ASSERTED) with fail-closed default.
    //    Invariant: ok_count <= 1; after E-stop completes, final_tx.state MUST be INVALIDATED (ESTOP_ASSERTED),
    //    and clearing E-stop MUST NOT auto-resume / re-enable VerifyApprovedTeachingExecutionPermission!
    {
        int commit_before_estop = 0, estop_before_commit = 0;
        for (int trial = 0; trial < 200; ++trial) {
            TeachingApprovalTransactionManager mgr;
            auto live = MakeValidLive(kBaseNowNs + static_cast<uint64_t>(trial) * 1000000ULL);
            TeachingApprovalBeginResult br{};
            ASSERT_EQ(mgr.BeginApproval(MakeValidBegin("op_race_" + std::to_string(trial)), live, br, &det), TeachingApprovalStatus::OK);
            std::atomic<bool> go{false};
            TeachingApprovalStatus c1_st = TeachingApprovalStatus::INTERNAL_ERROR;
            TeachingApprovalStatus c2_st = TeachingApprovalStatus::INTERNAL_ERROR;
            std::size_t inv_cnt = 0u;
            TeachingApprovalTransaction out1{}, out2{};
            std::thread t1([&]() { while (!go.load(std::memory_order_acquire)) {} c1_st = mgr.CommitApproval(MakeValidCommit(br), live, out1, nullptr); });
            std::thread t2([&]() { while (!go.load(std::memory_order_acquire)) {} c2_st = mgr.CommitApproval(MakeValidCommit(br), live, out2, nullptr); });
            std::thread t3([&]() { while (!go.load(std::memory_order_acquire)) {} inv_cnt = mgr.InvalidateAllActive(TeachingInvalidationReason::ESTOP_ASSERTED, live.now_monotonic_ns); });
            go.store(true, std::memory_order_release);
            t1.join(); t2.join(); t3.join();

            const int ok_count = (c1_st == TeachingApprovalStatus::OK ? 1 : 0) + (c2_st == TeachingApprovalStatus::OK ? 1 : 0);
            ASSERT_LE(ok_count, 1) << "Double commit detected on trial " << trial;
            EXPECT_EQ(inv_cnt, 1u) << "G5-10: E-stop must ALWAYS invalidate active or just-approved permission";
            TeachingApprovalTransaction final_tx{};
            ASSERT_EQ(mgr.GetTransaction(br.transaction.approval_id, final_tx), TeachingApprovalStatus::OK);
            EXPECT_TRUE(final_tx.challenge_consumed);
            EXPECT_EQ(final_tx.state, TeachingApprovalState::INVALIDATED);
            EXPECT_EQ(final_tx.invalidation_reason, TeachingInvalidationReason::ESTOP_ASSERTED);
            // Clearing E-stop MUST NOT restore execution permission!
            EXPECT_NE(VerifyApprovedTeachingExecutionPermission(final_tx, live, &det), TeachingApprovalStatus::OK);
            if (ok_count == 1) ++commit_before_estop; else ++estop_before_commit;
        }
        EXPECT_EQ(commit_before_estop + estop_before_commit, 200);

        // Verify severe safety/restart reasons override even explicit include_approved = false (fail-closed).
        TeachingApprovalTransactionManager m_sev;
        auto live = MakeValidLive(kBaseNowNs);
        TeachingApprovalBeginResult br{}; TeachingApprovalTransaction app{};
        ASSERT_EQ(m_sev.BeginApproval(MakeValidBegin("op_sev"), live, br, &det), TeachingApprovalStatus::OK);
        ASSERT_EQ(m_sev.CommitApproval(MakeValidCommit(br), live, app, &det), TeachingApprovalStatus::OK);
        EXPECT_EQ(m_sev.InvalidateAllActive(TeachingInvalidationReason::ESTOP_ASSERTED, live.now_monotonic_ns, false), 1u);
        TeachingApprovalTransaction post{};
        ASSERT_EQ(m_sev.GetTransaction(app.approval_id, post), TeachingApprovalStatus::OK);
        EXPECT_EQ(post.state, TeachingApprovalState::INVALIDATED);
    }
}

// ============================================================================
// PROPERTY 1: Exhaustive 18-Condition Multi-Fault Oracle & Full 7-State FSM Matrix
// ============================================================================
TEST(TeachingApprovalGuardsR3, Property1_MultiFaultOracleAndFull7StateFsmTransitionMatrix) {
    std::string det;
    // All 18 single-bit faults + all C(18, 2) = 153 pair faults MUST fail closed on BOTH BEGIN and COMMIT.
    for (int i = 0; i < 18; ++i) {
        for (int j = i; j < 18; ++j) {
            auto live = MakeValidLive(kBaseNowNs);
            auto breq = MakeValidBegin("op_p1");
            TeachingApprovalStatus st1 = TeachingApprovalStatus::OK, st2 = TeachingApprovalStatus::OK;
            ApplyGuardFault18(i, live, &breq, nullptr, st1);
            if (j != i) ApplyGuardFault18(j, live, &breq, nullptr, st2);
            EXPECT_NE(EvaluateTeachingApprovalBeginGuards(breq, live, &det), TeachingApprovalStatus::OK) << "i=" << i << " j=" << j;

            TeachingApprovalTransactionManager mgr;
            TeachingApprovalBeginResult br{};
            ASSERT_EQ(mgr.BeginApproval(MakeValidBegin("op_p1c"), MakeValidLive(kBaseNowNs), br, &det), TeachingApprovalStatus::OK);
            auto clive = MakeValidLive(kBaseNowNs + 1000000000ULL);
            auto creq = MakeValidCommit(br);
            ApplyGuardFault18(i, clive, nullptr, &creq, st1);
            if (j != i) ApplyGuardFault18(j, clive, nullptr, &creq, st2);
            TeachingApprovalTransaction out{};
            EXPECT_NE(mgr.CommitApproval(creq, clive, out, &det), TeachingApprovalStatus::OK) << "commit i=" << i << " j=" << j;
        }
    }

    // Exhaustive 7-state FSM matrix for EvaluateTeachingApprovalCommitGuards & VerifyApprovedTeachingExecutionPermission.
    TeachingApprovalTransactionManager mgr;
    TeachingApprovalBeginResult br{};
    auto live = MakeValidLive(kBaseNowNs);
    ASSERT_EQ(mgr.BeginApproval(MakeValidBegin("op_fsm"), live, br, &det), TeachingApprovalStatus::OK);
    const std::array<TeachingApprovalState, 7> all_states{
        TeachingApprovalState::PREVIEW_READY, TeachingApprovalState::REVIEW_OPEN, TeachingApprovalState::COMMITTING,
        TeachingApprovalState::APPROVED, TeachingApprovalState::REJECTED, TeachingApprovalState::EXPIRED, TeachingApprovalState::INVALIDATED};
    for (auto st : all_states) {
        TeachingApprovalTransaction tx = br.transaction;
        tx.state = st;
        tx.challenge_consumed = (st == TeachingApprovalState::APPROVED || st == TeachingApprovalState::REJECTED ||
                                 st == TeachingApprovalState::EXPIRED || st == TeachingApprovalState::INVALIDATED);
        tx.committed_at_monotonic_ns = (st == TeachingApprovalState::APPROVED) ? kBaseNowNs : 0ULL;
        tx.audit_receipt_id = (st == TeachingApprovalState::APPROVED) ? "rcpt_valid_01" : "";

        const auto commit_res = EvaluateTeachingApprovalCommitGuards(tx, MakeValidCommit(br), live, nullptr, &det);
        if (st == TeachingApprovalState::REVIEW_OPEN) EXPECT_EQ(commit_res, TeachingApprovalStatus::OK);
        else EXPECT_NE(commit_res, TeachingApprovalStatus::OK) << "state=" << ToString(st);

        const auto exec_res = VerifyApprovedTeachingExecutionPermission(tx, live, &det);
        if (st == TeachingApprovalState::APPROVED) EXPECT_EQ(exec_res, TeachingApprovalStatus::OK);
        else EXPECT_NE(exec_res, TeachingApprovalStatus::OK) << "state=" << ToString(st);

        // BEGIN only accepts operation_state == PREVIEW_READY.
        auto breq = MakeValidBegin("op_fsm_b");
        breq.operation_state = st;
        const auto begin_res = EvaluateTeachingApprovalBeginGuards(breq, live, &det);
        if (st == TeachingApprovalState::PREVIEW_READY) EXPECT_EQ(begin_res, TeachingApprovalStatus::OK);
        else EXPECT_EQ(begin_res, TeachingApprovalStatus::ILLEGAL_STATE_TRANSITION);
    }

    // Tampered tx internal structure, temporal ordering & contradictory metadata rejected on standalone guards.
    {
        TeachingApprovalTransaction bad_tx = br.transaction;
        bad_tx.expires_at_monotonic_ns = bad_tx.created_at_monotonic_ns + kDefaultTeachingApprovalTtlNs + 1ULL;
        EXPECT_EQ(EvaluateTeachingApprovalCommitGuards(bad_tx, MakeValidCommit(br), live, nullptr, &det), TeachingApprovalStatus::INVALID_ARGUMENT);

        bad_tx = br.transaction;
        bad_tx.expires_at_monotonic_ns = bad_tx.created_at_monotonic_ns + kMinTeachingApprovalTtlNs - 1ULL;
        EXPECT_EQ(EvaluateTeachingApprovalCommitGuards(bad_tx, MakeValidCommit(br), live, nullptr, &det), TeachingApprovalStatus::INVALID_ARGUMENT);

        bad_tx = br.transaction;
        bad_tx.scene_geometry_hash[0] = (bad_tx.scene_geometry_hash[0] == 'a') ? 'b' : 'a';
        EXPECT_EQ(EvaluateTeachingApprovalCommitGuards(bad_tx, MakeValidCommit(br), live, nullptr, &det), TeachingApprovalStatus::INVALID_ARGUMENT);

        // REVIEW_OPEN with clock before created_at, exceeded attempts, or contradictory metadata rejected.
        auto early_live = live; early_live.now_monotonic_ns = br.transaction.created_at_monotonic_ns - 1ULL;
        EXPECT_EQ(EvaluateTeachingApprovalCommitGuards(br.transaction, MakeValidCommit(br), early_live, nullptr, &det), TeachingApprovalStatus::INTERNAL_ERROR);
        bad_tx = br.transaction; bad_tx.failed_challenge_attempts = kMaxFailedApprovalChallengeAttempts;
        EXPECT_EQ(EvaluateTeachingApprovalCommitGuards(bad_tx, MakeValidCommit(br), live, nullptr, &det), TeachingApprovalStatus::CHALLENGE_INVALID);
        bad_tx = br.transaction; bad_tx.invalidation_reason = TeachingInvalidationReason::ESTOP_ASSERTED;
        EXPECT_EQ(EvaluateTeachingApprovalCommitGuards(bad_tx, MakeValidCommit(br), live, nullptr, &det), TeachingApprovalStatus::ILLEGAL_STATE_TRANSITION);
        bad_tx = br.transaction; bad_tx.reject_reason_code = "STALE";
        EXPECT_EQ(EvaluateTeachingApprovalCommitGuards(bad_tx, MakeValidCommit(br), live, nullptr, &det), TeachingApprovalStatus::ILLEGAL_STATE_TRANSITION);
        bad_tx = br.transaction; bad_tx.committed_at_monotonic_ns = live.now_monotonic_ns;
        EXPECT_EQ(EvaluateTeachingApprovalCommitGuards(bad_tx, MakeValidCommit(br), live, nullptr, &det), TeachingApprovalStatus::ILLEGAL_STATE_TRANSITION);

        // APPROVED with forged committed_at outside [created_at, expires_at), live clock < committed_at, or contradictory metadata rejected.
        TeachingApprovalTransaction app_tx = br.transaction;
        app_tx.state = TeachingApprovalState::APPROVED; app_tx.challenge_consumed = true;
        app_tx.committed_at_monotonic_ns = app_tx.created_at_monotonic_ns + 1000ULL;
        app_tx.audit_receipt_id = "rcpt_valid_02";
        auto post_live = live; post_live.now_monotonic_ns = app_tx.committed_at_monotonic_ns;
        ASSERT_EQ(VerifyApprovedTeachingExecutionPermission(app_tx, post_live, &det), TeachingApprovalStatus::OK);

        auto t1 = app_tx; t1.committed_at_monotonic_ns = t1.created_at_monotonic_ns - 1ULL;
        EXPECT_EQ(VerifyApprovedTeachingExecutionPermission(t1, post_live, &det), TeachingApprovalStatus::ILLEGAL_STATE_TRANSITION);
        auto t2 = app_tx; t2.committed_at_monotonic_ns = t2.expires_at_monotonic_ns;
        EXPECT_EQ(VerifyApprovedTeachingExecutionPermission(t2, post_live, &det), TeachingApprovalStatus::ILLEGAL_STATE_TRANSITION);
        auto pre_commit_live = live; pre_commit_live.now_monotonic_ns = app_tx.committed_at_monotonic_ns - 1ULL;
        EXPECT_EQ(VerifyApprovedTeachingExecutionPermission(app_tx, pre_commit_live, &det), TeachingApprovalStatus::INTERNAL_ERROR);
        auto t3 = app_tx; t3.invalidation_reason = TeachingInvalidationReason::ESTOP_ASSERTED;
        EXPECT_EQ(VerifyApprovedTeachingExecutionPermission(t3, post_live, &det), TeachingApprovalStatus::ILLEGAL_STATE_TRANSITION);
        auto t4 = app_tx; t4.reject_reason_code = "REJECTED";
        EXPECT_EQ(VerifyApprovedTeachingExecutionPermission(t4, post_live, &det), TeachingApprovalStatus::ILLEGAL_STATE_TRANSITION);
        auto t5 = app_tx; t5.failed_challenge_attempts = kMaxFailedApprovalChallengeAttempts;
        EXPECT_EQ(VerifyApprovedTeachingExecutionPermission(t5, post_live, &det), TeachingApprovalStatus::ILLEGAL_STATE_TRANSITION);
    }
}

// ============================================================================
// PROPERTY 2: Invalidation, Expiry & Safe-ID Invariants
// ============================================================================
TEST(TeachingApprovalGuardsR3, Property2_SafeIdInvariantsAndExpiryOrderingOracle) {
    // Safe IDs accepted; path traversal, colons, spaces, NUL, >128 bytes rejected.
    EXPECT_TRUE(IsSafeTeachingApprovalId("op_b22-01.v1"));
    EXPECT_TRUE(IsSafeTeachingApprovalId(std::string(128u, 'a')));
    EXPECT_FALSE(IsSafeTeachingApprovalId(""));
    EXPECT_FALSE(IsSafeTeachingApprovalId(std::string(129u, 'a')));
    EXPECT_FALSE(IsSafeTeachingApprovalId("."));
    EXPECT_FALSE(IsSafeTeachingApprovalId(".."));
    EXPECT_FALSE(IsSafeTeachingApprovalId(".leading"));
    EXPECT_FALSE(IsSafeTeachingApprovalId("trailing."));
    EXPECT_FALSE(IsSafeTeachingApprovalId("a..b"));
    EXPECT_FALSE(IsSafeTeachingApprovalId("CON"));
    EXPECT_FALSE(IsSafeTeachingApprovalId("nul"));
    EXPECT_FALSE(IsSafeTeachingApprovalId("Aux.txt"));
    EXPECT_FALSE(IsSafeTeachingApprovalId("PRN"));
    EXPECT_FALSE(IsSafeTeachingApprovalId("COM1"));
    EXPECT_FALSE(IsSafeTeachingApprovalId("lpt9.json"));
    EXPECT_FALSE(IsSafeTeachingApprovalId("op:colon"));
    EXPECT_FALSE(IsSafeTeachingApprovalId("op/slash"));
    EXPECT_FALSE(IsSafeTeachingApprovalId("op\\backslash"));
    EXPECT_FALSE(IsSafeTeachingApprovalId("op space"));
    std::string nul_id = "op_nul"; nul_id.push_back('\0'); nul_id += "tail";
    EXPECT_FALSE(IsSafeTeachingApprovalId(nul_id));

    // Randomized TTLs in [1s, 120s]: ExpireStale matches independent oracle at every timestamp step.
    std::mt19937_64 rng(0x5A09BEEFULL);
    TeachingApprovalTransactionManager mgr;
    std::vector<std::pair<std::string, uint64_t>> opened;
    uint64_t now = kBaseNowNs;
    for (int i = 0; i < 32; ++i) {
        const uint64_t ttl = kMinTeachingApprovalTtlNs + (rng() % (kDefaultTeachingApprovalTtlNs - kMinTeachingApprovalTtlNs + 1ULL));
        auto breq = MakeValidBegin("op_ttl_" + std::to_string(i));
        breq.requested_ttl_ns = ttl;
        TeachingApprovalBeginResult br{};
        ASSERT_EQ(mgr.BeginApproval(breq, MakeValidLive(now), br, nullptr), TeachingApprovalStatus::OK);
        opened.push_back({br.transaction.approval_id, now + ttl});
    }
    std::set<std::string> already_expired;
    for (int step = 1; step <= 13; ++step) {
        now = kBaseNowNs + static_cast<uint64_t>(step) * 10000000000ULL;  // +10s per step up to 130s
        std::size_t expected_newly_expired = 0u;
        for (const auto& [id, exp_ns] : opened) {
            if (now >= exp_ns && already_expired.insert(id).second) ++expected_newly_expired;
        }
        EXPECT_EQ(mgr.ExpireStale(now), expected_newly_expired);
    }
    EXPECT_EQ(already_expired.size(), opened.size());
}

// ============================================================================
// FUZZ: 12,000 Deterministic Adversarial Mutations (0 Crash, 0 Throw, 0 Bypass)
// ============================================================================
TEST(TeachingApprovalGuardsR3, Fuzz_12000AdversarialMutationsZeroCrashZeroBypass) {
    std::mt19937_64 rng(0x5109F022ULL);
    TeachingApprovalTransactionManager mgr;
    uint64_t now = kBaseNowNs;
    std::string det;
    std::vector<TeachingApprovalBeginResult> pool;
    int valid_commits = 0;

    for (int i = 0; i < 12000; ++i) {
        now += 100000ULL + (rng() % 5000000ULL);
        const uint64_t action = rng() % 10ULL;

        if (action == 0ULL && pool.size() < 24u) {
            // Valid BEGIN to keep pool populated for adversarial COMMITs.
            auto live = MakeValidLive(now);
            TeachingApprovalBeginResult br{};
            const auto st = mgr.BeginApproval(MakeValidBegin("op_fz_" + std::to_string(i)), live, br, &det);
            if (st == TeachingApprovalStatus::OK) pool.push_back(std::move(br));
        } else if (action <= 4ULL) {
            // Mutated BEGIN — MUST NEVER succeed!
            auto live = MakeValidLive(now);
            auto breq = MakeValidBegin("op_fzb_" + std::to_string(i));
            const int fault = static_cast<int>(rng() % 23ULL);
            TeachingApprovalStatus dummy = TeachingApprovalStatus::OK;
            if (fault < 18) ApplyGuardFault18(fault, live, &breq, nullptr, dummy);
            else if (fault == 18) breq.has_client_supplied_approval_identity = true;
            else if (fault == 19) breq.legacy_two_bool_freeze_attempted = true;
            else if (fault == 20) breq.requested_ttl_ns = kDefaultTeachingApprovalTtlNs + 1ULL + (rng() % 10000ULL);
            else if (fault == 21) { breq.operation_id = "bad..id"; }
            else { live.estop_active = true; }
            TeachingApprovalBeginResult br{};
            const auto st = mgr.BeginApproval(breq, live, br, &det);
            ASSERT_NE(st, TeachingApprovalStatus::OK) << "Fuzz BEGIN bypass at iter=" << i << " fault=" << fault;
            ASSERT_TRUE(br.one_time_challenge.empty());
        } else if (action <= 8ULL && !pool.empty()) {
            // Adversarial COMMIT against an open tx in pool — MUST NEVER produce unauthorized APPROVED!
            const std::size_t idx = static_cast<std::size_t>(rng() % pool.size());
            const auto& br = pool[idx];
            auto live = MakeValidLive(now);
            auto creq = MakeValidCommit(br);
            const int fault = static_cast<int>(rng() % 22ULL);
            TeachingApprovalStatus dummy = TeachingApprovalStatus::OK;
            if (fault < 18) ApplyGuardFault18(fault, live, nullptr, &creq, dummy);
            else if (fault == 18) { creq.one_time_challenge[static_cast<std::size_t>(rng() % 64ULL)] ^= 0x01; }
            else if (fault == 19) { creq.one_time_challenge.resize(static_cast<std::size_t>(rng() % 63ULL)); }
            else if (fault == 20) { creq.has_client_supplied_approval_identity = true; }
            else { live.estop_active = true; }
            TeachingApprovalTransaction out{};
            const auto st = mgr.CommitApproval(creq, live, out, &det);
            ASSERT_NE(st, TeachingApprovalStatus::OK) << "Fuzz COMMIT bypass at iter=" << i << " fault=" << fault;
            ASSERT_TRUE(out.approval_id.empty());
            TeachingApprovalTransaction stored{};
            if (mgr.GetTransaction(br.transaction.approval_id, stored) == TeachingApprovalStatus::OK &&
                stored.state != TeachingApprovalState::REVIEW_OPEN) {
                pool.erase(pool.begin() + static_cast<std::ptrdiff_t>(idx));
            }
        } else if (!pool.empty()) {
            // Legitimate clean commit or explicit invalidation to recycle retention capacity cleanly.
            const std::size_t idx = static_cast<std::size_t>(rng() % pool.size());
            const auto br = pool[idx];
            pool.erase(pool.begin() + static_cast<std::ptrdiff_t>(idx));
            if (rng() % 2ULL == 0ULL) {
                TeachingApprovalTransaction out{};
                const auto st = mgr.CommitApproval(MakeValidCommit(br), MakeValidLive(now), out, &det);
                if (st == TeachingApprovalStatus::OK) {
                    ASSERT_EQ(out.state, TeachingApprovalState::APPROVED);
                    ++valid_commits;
                    // Immediately invalidate approved permission on simulated E-stop so retention stays bounded.
                    EXPECT_EQ(mgr.InvalidateActiveForOperation(br.transaction.operation_id, TeachingInvalidationReason::ESTOP_ASSERTED, now, true), 1u);
                }
            } else {
                mgr.InvalidateActiveForOperation(br.transaction.operation_id, TeachingInvalidationReason::OPERATION_CANCELLED, now, false);
            }
        }
    }
    EXPECT_GT(valid_commits, 0);
}

// ============================================================================
// TIMING: Bounded Latency with 10-Iteration Warmup & Strict Unrelaxed Thresholds
// ============================================================================
TEST(TeachingApprovalGuardsR3, Timing_GuardsBeginCommitAndInvalidateMeetStrictBudgets) {
    const auto pins = MakePins("timing");
    const auto base_live = MakeValidLive(kBaseNowNs, pins);
    const auto base_begin = MakeValidBegin("op_timing_base", pins);
    std::string det;

    // Prepare 1 valid open transaction for commit-guard evaluation benchmark.
    TeachingApprovalTransactionManager prep_mgr;
    TeachingApprovalBeginResult prep_br{};
    ASSERT_EQ(prep_mgr.BeginApproval(base_begin, base_live, prep_br, &det), TeachingApprovalStatus::OK);
    const auto base_commit = MakeValidCommit(prep_br);

    auto bad_live = base_live;
    bad_live.user_role = AuthRole::ADMIN;

    // 10-iteration warmup before measuring.
    for (int w = 0; w < 10; ++w) {
        ASSERT_EQ(EvaluateTeachingApprovalBeginGuards(base_begin, base_live, &det), TeachingApprovalStatus::OK);
        ASSERT_EQ(EvaluateTeachingApprovalCommitGuards(prep_br.transaction, base_commit, base_live, nullptr, &det), TeachingApprovalStatus::OK);
        ASSERT_EQ(EvaluateTeachingApprovalBeginGuards(base_begin, bad_live, &det), TeachingApprovalStatus::ROLE_FORBIDDEN);
    }

    constexpr std::size_t kN = 1000u;
    std::vector<double> guard_ok_us(kN), guard_rej_us(kN), e2e_us(200u), inv_us(200u);

    for (std::size_t i = 0u; i < kN; ++i) {
        const auto t0 = std::chrono::steady_clock::now();
        ASSERT_EQ(EvaluateTeachingApprovalCommitGuards(prep_br.transaction, base_commit, base_live, nullptr, &det), TeachingApprovalStatus::OK);
        guard_ok_us[i] = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();
    }
    for (std::size_t i = 0u; i < kN; ++i) {
        const auto t0 = std::chrono::steady_clock::now();
        ASSERT_EQ(EvaluateTeachingApprovalBeginGuards(base_begin, bad_live, &det), TeachingApprovalStatus::ROLE_FORBIDDEN);
        guard_rej_us[i] = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();
    }
    for (std::size_t i = 0u; i < e2e_us.size(); ++i) {
        TeachingApprovalTransactionManager m_e2e;
        const auto l = MakeValidLive(kBaseNowNs + i * 1000ULL, pins);
        const auto b = MakeValidBegin("op_e2e_" + std::to_string(i), pins);
        TeachingApprovalBeginResult br{};
        TeachingApprovalTransaction app{};
        const auto t0 = std::chrono::steady_clock::now();
        ASSERT_EQ(m_e2e.BeginApproval(b, l, br, &det), TeachingApprovalStatus::OK);
        ASSERT_EQ(m_e2e.CommitApproval(MakeValidCommit(br), l, app, &det), TeachingApprovalStatus::OK);
        e2e_us[i] = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();
    }
    for (std::size_t i = 0u; i < inv_us.size(); ++i) {
        TeachingApprovalTransactionManager m_inv;
        const auto l = MakeValidLive(kBaseNowNs + i * 1000ULL, pins);
        for (std::size_t k = 0u; k < kMaxActiveTeachingApprovals; ++k) {
            TeachingApprovalBeginResult br{};
            ASSERT_EQ(m_inv.BeginApproval(MakeValidBegin("op_inv_" + std::to_string(i) + "_" + std::to_string(k), pins), l, br, &det), TeachingApprovalStatus::OK);
        }
        const auto t0 = std::chrono::steady_clock::now();
        ASSERT_EQ(m_inv.InvalidateAllActive(TeachingInvalidationReason::ESTOP_ASSERTED, l.now_monotonic_ns), kMaxActiveTeachingApprovals);
        inv_us[i] = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();
    }

    auto pct = [](std::vector<double>& v, double q) {
        std::sort(v.begin(), v.end());
        return v[std::min<std::size_t>(v.size() - 1u, static_cast<std::size_t>(q * static_cast<double>(v.size())))];
    };
    const double gok_p50 = pct(guard_ok_us, 0.50), gok_p99 = pct(guard_ok_us, 0.99);
    const double grej_p50 = pct(guard_rej_us, 0.50), grej_p99 = pct(guard_rej_us, 0.99);
    const double e2e_p50 = pct(e2e_us, 0.50), e2e_p99 = pct(e2e_us, 0.99);
    const double inv_p50 = pct(inv_us, 0.50), inv_p99 = pct(inv_us, 0.99);

    std::cout << "[SH09_TIMING] guard_ok_p50_us=" << gok_p50 << " guard_ok_p99_us=" << gok_p99
              << " guard_rej_p50_us=" << grej_p50 << " guard_rej_p99_us=" << grej_p99
              << " begin_commit_p50_us=" << e2e_p50 << " begin_commit_p99_us=" << e2e_p99
              << " invalidate_p50_us=" << inv_p50 << " invalidate_p99_us=" << inv_p99 << "\n";

    EXPECT_LT(gok_p50, 20.0);
    EXPECT_LT(gok_p99, 100.0);
    EXPECT_LT(grej_p50, 10.0);
    EXPECT_LT(grej_p99, 50.0);
    EXPECT_LT(e2e_p50, 150.0);
    EXPECT_LT(e2e_p99, 600.0);
    EXPECT_LT(inv_p50, 10.0);
    EXPECT_LT(inv_p99, 50.0);
}

}  // namespace
}  // namespace robotcontroller::planning

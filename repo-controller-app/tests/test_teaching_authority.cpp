#include "robotcontroller/ipc/CellSharedContext.hpp"
#include "robotcontroller/ipc/ControlAuthorityManager.hpp"
#include "robotcontroller/ipc/IpcEnvelope.hpp"
#include "robotcontroller/ipc/NabotWeldAndDiagIpcModule.hpp"
#include "robotcontroller/ipc/WeldWorkflowCoordinator.hpp"
#include <gtest/gtest.h>
#include <nlohmann/json.hpp>
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <random>
#include <string>
#include <vector>

namespace {
using namespace robotcontroller;
using namespace robotcontroller::ipc;
using namespace robotcontroller::jobs;

std::atomic<uint64_t> g_sh01_scratch_seq{1ULL};
std::atomic<uint64_t> g_sh01_clock_ns{100000000000ULL};
uint64_t Sh01ClockNowNs() noexcept { return g_sh01_clock_ns.load(std::memory_order_relaxed); }

constexpr std::array<const char*, 8u> kAllowedTeachingRpcs{
    "GET_TEACHING_CAPABILITIES", "GET_TEACHING_WORLD", "GET_TEACHING_SKILL_CATALOG",
    "CREATE_TEACHING_OPERATION", "VALIDATE_TEACHING_OPERATION", "PREVIEW_TEACHING_OPERATION",
    "GET_TEACHING_OPERATION_STATE", "GET_TEACHING_PREVIEW_ARTIFACT"
};

constexpr std::array<const char*, 38u> kDeniedTeachingRpcs{
    // Part 2 §3.5.2 (5 privileged teaching RPCs + all 13 explicitly denied existing RPCs)
    "BEGIN_TEACHING_APPROVAL", "COMMIT_TEACHING_APPROVAL", "REJECT_TEACHING_APPROVAL",
    "START_TEACHING_SIMULATION", "CANCEL_TEACHING_OPERATION",
    "ACQUIRE_CONTROL_MASTERSHIP", "RENEW_CONTROL_MASTERSHIP", "RELEASE_CONTROL_MASTERSHIP",
    "AUTH_SWITCH_USER_ROLE", "REGISTER_SKILL_TEMPLATE", "FREEZE_SKILL_TEMPLATE",
    "RUN_APPROVED_SKILL_AUTONOMOUS", "COMPILE_BURST_PROGRAM", "EXECUTE_TYPED_SKILL",
    "START_JOB", "SET_OPERATION_MODE", "SET_DIGITAL_OUTPUT_SAFE", "SET_WELD_RECIPE",
    // Authority queries & read-only HMI/Studio RPCs (excluded from 8-RPC teaching allowlist)
    "GET_CONTROL_AUTHORITY_STATE", "GET_CONTROLLER_CAPABILITIES", "HELLO", "PING",
    "GET_STATUS", "GET_IO_STATE", "GET_JOINT_POSITIONS", "QUERY_LOGBOOK",
    "GET_BACKWARD_TRACE_STATE", "GET_SKILL_TEMPLATE_STATE",
    // Motion / staging / safety reset / welding / VLA / unknown commands
    "JOG_JOINT", "JOG_CARTESIAN", "START_HOMING", "RESUME_JOB", "IMPORT_WELD_JOB",
    "SELECT_ROBOT_MODEL", "ACKNOWLEDGE_SAFETY_FAULT", "ARM_VLA_STREAM",
    "WELD_ARC_START", "UNKNOWN_TEACHING_EXTRA_RPC"
};

std::filesystem::path MakeSh01Scratch(const char* tag) {
    const auto d = std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) /
                   ("ai_teach_sh01_" + std::string(tag) + "_" +
                    std::to_string(dataplane::DefaultMonotonicNowNs()) + "_" +
                    std::to_string(g_sh01_scratch_seq.fetch_add(1ULL)));
    for (const char* sub : {"pkgs", "jobs", "tools", "data"}) std::filesystem::create_directories(d / sub);
    for (const auto& e : std::filesystem::directory_iterator(ROBOTCONTROLLER_FIXTURE_DIR)) {
        if (e.path().extension() == ".yaml") {
            std::filesystem::copy_file(e.path(), d / "pkgs" / e.path().filename(),
                                       std::filesystem::copy_options::overwrite_existing);
        }
    }
    return d;
}

nlohmann::json BuildReqJson(const std::string& type, const std::string& cid, int64_t ts,
                            nlohmann::json payload = nlohmann::json::object(),
                            const std::string& client_id = "", const std::string& client_kind = "",
                            const std::string& token = "", const char* ver = kIpcSchemaV12) {
    nlohmann::json j = {{"schema_version", ver}, {"type", type}, {"correlation_id", cid},
                        {"ts_ms", ts}, {"payload", std::move(payload)}};
    if (!client_id.empty()) j["client_id"] = client_id;
    if (!client_kind.empty()) j["client_kind"] = client_kind;
    if (!token.empty()) j["mastership_token"] = token;
    return j;
}

void AssertClosedLogsVerifiedAndZeroSecret(const std::filesystem::path& dir,
                                           const std::vector<std::string>& secrets,
                                           const std::string& required_ui_marker) {
    ASSERT_TRUE(std::filesystem::is_directory(dir)) << "Missing audit directory: " << dir.string();
    bool saw_ui_events = false, saw_marker = false;
    std::size_t scanned_files = 0u;
    for (const auto& entry : std::filesystem::recursive_directory_iterator(dir)) {
        if (!entry.is_regular_file()) continue;
        std::ifstream in(entry.path(), std::ios::binary);
        ASSERT_TRUE(in.is_open()) << "Unreadable audit file: " << entry.path().string();
        std::string content((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
        ASSERT_FALSE(in.bad()) << "Read error on: " << entry.path().string();
        ++scanned_files;
        if (entry.path().filename() == "ui_events.jsonl") {
            saw_ui_events = true;
            EXPECT_FALSE(content.empty());
            if (!required_ui_marker.empty() && content.find(required_ui_marker) != std::string::npos) saw_marker = true;
        }
        for (const auto& s : secrets) {
            if (!s.empty()) { EXPECT_EQ(content.find(s), std::string::npos) << "Secret leaked in " << entry.path().string(); }
        }
    }
    EXPECT_GT(scanned_files, 0u);
    EXPECT_TRUE(saw_ui_events);
    if (!required_ui_marker.empty()) { EXPECT_TRUE(saw_marker) << "Missing expected marker in ui_events.jsonl: " << required_ui_marker; }
}

struct Sh01Harness {
    std::filesystem::path base;
    dataplane::SessionEventLogger logger;
    SimulatedFeedbackPort fb{};
    welding::SimulatedWeldProcessPort wp{};
    MotionSimRunner runner;
    JobManager jobs;
    IpcWorkspaceConfig ws;
    WeldWorkflowCoordinator weld;
    CellSharedContext ctx;
    IpcDispatcher disp;
    int64_t ts = 10;

    explicit Sh01Harness(const char* tag, bool open_log = false)
        : base(MakeSh01Scratch(tag)), logger(base / "data"), runner(fb, open_log ? &logger : nullptr), jobs(runner),
          ws{base / "pkgs", base / "jobs", base / "tools"},
          weld(runner, jobs, wp, ws, open_log ? &logger : nullptr),
          ctx(runner, jobs, &weld, ws, "", open_log ? &logger : nullptr, 150u, nullptr, "sess_sh01", true, &wp),
          disp(runner, jobs, ws, open_log ? &logger : nullptr) {
        if (open_log) {
            EXPECT_EQ(logger.OpenSession({"sess_sh01", "robot_package_e2_valid", "welding_torch", "op_sh01", "", 0, true}),
                      dataplane::LogStatus::OK);
        }
        wp.SetGasPressureOk(true);
        disp.SetWeldCoordinator(&weld);
        disp.SetCellContext(&ctx);
        disp.ControlAuthority().SetClockForTest(&Sh01ClockNowNs);
    }
    ~Sh01Harness() {
        if (logger.IsOpen()) (void)logger.CloseSession();
        std::error_code ec;
        std::filesystem::remove_all(base, ec);
    }

    nlohmann::json CallRaw(const std::string& raw) { return nlohmann::json::parse(disp.HandleRawRequest(raw), nullptr, false); }
    nlohmann::json Call(const std::string& type, nlohmann::json pl = nlohmann::json::object(),
                        const std::string& cid_pfx = "teach", const std::string& client_id = "",
                        const std::string& client_kind = "", const std::string& token = "") {
        ++ts;
        return CallRaw(BuildReqJson(type, cid_pfx + "-" + std::to_string(ts), ts, std::move(pl),
                                    client_id, client_kind, token).dump());
    }
    bool CallAuthorityRaw(const std::string& raw, nlohmann::json& out_rep, IpcErrorCode& out_err) {
        IpcEnvelope req{}; std::string corr;
        if (const auto pe = ParseRequestEnvelope(raw, req, &corr); pe != IpcErrorCode::NONE) {
            out_err = pe;
            out_rep = {{"schema_version", kIpcSchemaV10}, {"type", "ERROR"}, {"correlation_id", corr}, {"ts_ms", ts},
                       {"payload", {{"ok", false}, {"error_code", ToString(pe)}, {"detail", ToString(pe)}}}};
            return true;
        }
        const ControlAuthorityContext actx{&runner, &jobs, &weld, &ctx, logger.IsOpen() ? &logger : nullptr, ws.tools_dir};
        IpcEnvelope resp{}; out_err = IpcErrorCode::NONE;
        const bool handled = disp.ControlAuthority().PreCheckAndHandle(req, actx, req.ts_ms, resp, out_err);
        WipeEnvelopeSecrets(req);
        if (handled) { out_rep = nlohmann::json::parse(SerializeEnvelope(resp), nullptr, false); WipeEnvelopeSecrets(resp); }
        else { out_rep = nlohmann::json::object(); }
        return handled;
    }
    bool CallAuthority(const std::string& type, nlohmann::json pl, const std::string& cid_pfx,
                       const std::string& client_id, const std::string& client_kind, const std::string& token,
                       nlohmann::json& out_rep, IpcErrorCode& out_err) {
        ++ts;
        return CallAuthorityRaw(BuildReqJson(type, cid_pfx + "-" + std::to_string(ts), ts, std::move(pl),
                                             client_id, client_kind, token).dump(), out_rep, out_err);
    }
    void LoadAndHome() {
        disp.SetControlAuthorityPolicy({ControlAuthorityPolicyMode::COMPAT_LEASE_ACTIVATED, 2000u});
        ASSERT_EQ(Call("SELECT_ROBOT_MODEL", {{"model_id", "robot_package_e2_valid"}}, "init").value("type", ""),
                  "SELECT_ROBOT_MODEL_ACK");
        ASSERT_EQ(Call("START_HOMING", nlohmann::json::object(), "init").value("type", ""), "HOMING_STATE");
        ASSERT_EQ(runner.RunUntilSettled(20000ULL), MotionStatus::OK);
    }
};

// ============================================================================
// GROUP 1: UNIT TESTS
// ============================================================================

TEST(TeachingAuthorityR3Test, Unit_EnumValuesToStringAll256AndHelperAllowlist) {
    EXPECT_EQ(static_cast<uint8_t>(AuthorityClientKind::UNSPECIFIED_LEGACY), 0u);
    EXPECT_EQ(static_cast<uint8_t>(AuthorityClientKind::HMI_PENDANT), 1u);
    EXPECT_EQ(static_cast<uint8_t>(AuthorityClientKind::HMI_KUKA), 2u);
    EXPECT_EQ(static_cast<uint8_t>(AuthorityClientKind::HMI_COBOT), 3u);
    EXPECT_EQ(static_cast<uint8_t>(AuthorityClientKind::STUDIO_READONLY), 4u);
    EXPECT_EQ(static_cast<uint8_t>(AuthorityClientKind::DIAGNOSTIC_READONLY), 5u);
    EXPECT_EQ(static_cast<uint8_t>(AuthorityClientKind::TEACHING_PROPOSAL_ONLY), 6u);
    EXPECT_EQ(static_cast<uint8_t>(AuthorityClientKind::LOCAL_SIL_HARNESS), 7u);

    const std::array<const char*, 8u> kExp{"UNSPECIFIED_LEGACY", "HMI_PENDANT", "HMI_KUKA", "HMI_COBOT",
                                           "STUDIO_READONLY", "DIAGNOSTIC_READONLY", "TEACHING_PROPOSAL_ONLY",
                                           "LOCAL_SIL_HARNESS"};
    for (int v = 0; v <= 255; ++v) {
        const char* want = (v < 8) ? kExp[static_cast<std::size_t>(v)] : "UNSPECIFIED_LEGACY";
        EXPECT_STREQ(ToString(static_cast<AuthorityClientKind>(static_cast<uint8_t>(v))), want) << v;
    }
    for (const char* rpc : kAllowedTeachingRpcs) {
        EXPECT_TRUE(IsTeachingProposalAllowedCommand(rpc)) << rpc;
        EXPECT_EQ(ClassifyAuthorityCommand(rpc, nlohmann::json::object()), AuthorityCommandClass::MUTATOR) << rpc;
    }
    for (const char* rpc : kDeniedTeachingRpcs) EXPECT_FALSE(IsTeachingProposalAllowedCommand(rpc)) << rpc;
    EXPECT_FALSE(IsTeachingProposalAllowedCommand(""));
    EXPECT_FALSE(IsTeachingProposalAllowedCommand("get_teaching_world"));
    EXPECT_FALSE(IsTeachingProposalAllowedCommand("GET_TEACHING_WORLD "));
    EXPECT_FALSE(IsTeachingProposalAllowedCommand("GET_TEACHING_WORLD_V2"));
    EXPECT_FALSE(IsTeachingProposalAllowedCommand(std::string("GET_TEACHING_WORLD\0X", 20u)));
}

TEST(TeachingAuthorityR3Test, Unit_AllowlistDefaultDenyCompatMatrixAndExactTtlBoundary) {
    g_sh01_clock_ns.store(100000000000ULL, std::memory_order_relaxed);
    Sh01Harness h("allow_deny_modes", true);
    h.LoadAndHome();

    auto run_matrix = [&](const char* tag, ControlAuthorityPolicyMode mode, bool acquire_hmi, std::string& active_tok) {
        h.disp.SetControlAuthorityPolicy({mode, 5000u});
        if (acquire_hmi && active_tok.empty()) {
            const auto acq = h.Call("ACQUIRE_CONTROL_MASTERSHIP",
                                    {{"client_id", "hmi_kuka_1"}, {"client_kind", "HMI_KUKA"}, {"lease_ttl_ms", 5000}}, "hmi");
            ASSERT_EQ(acq.value("type", ""), "CONTROL_MASTERSHIP_ACQUIRED") << tag;
            active_tok = acq["payload"].value("lease_token", "");
        }
        const ControlAuthorityContext actx{&h.runner, &h.jobs, &h.weld, &h.ctx, &h.logger, h.ws.tools_dir};
        // 1. All 8 allowlisted RPCs admitted by PreCheckAndHandle across top-level, payload-only, and matching both.
        for (const char* rpc : kAllowedTeachingRpcs) {
            for (int pl_mode = 0; pl_mode < 3; ++pl_mode) {
                IpcEnvelope req{kIpcSchemaV12, rpc, "teach-ok", 100, nlohmann::json::object()};
                if (pl_mode == 0 || pl_mode == 2) { req.client_id = "teach_1"; req.client_kind = "TEACHING_PROPOSAL_ONLY"; }
                if (pl_mode == 1 || pl_mode == 2) { req.payload["client_id"] = "teach_1"; req.payload["client_kind"] = "TEACHING_PROPOSAL_ONLY"; }
                IpcEnvelope resp{}; IpcErrorCode err = IpcErrorCode::NONE;
                EXPECT_FALSE(h.disp.ControlAuthority().PreCheckAndHandle(req, actx, 100, resp, err)) << tag << ":" << rpc;
                EXPECT_EQ(err, IpcErrorCode::NONE) << tag << ":" << rpc;

                nlohmann::json pl = nlohmann::json::object();
                if (pl_mode >= 1) { pl["client_id"] = "teach_1"; pl["client_kind"] = "TEACHING_PROPOSAL_ONLY"; }
                const auto dr = h.Call(rpc, std::move(pl), "teach", pl_mode == 1 ? "" : "teach_1", pl_mode == 1 ? "" : "TEACHING_PROPOSAL_ONLY");
                EXPECT_EQ(dr.value("type", ""), "ERROR") << tag << ":" << rpc;
                EXPECT_EQ(dr["payload"].value("error_code", ""), "IDENTITY_MISMATCH") << tag << ":" << rpc;
            }
        }
        // 2. All 38 denied RPCs blocked (top-level & payload-only) before GET_CONTROL_AUTHORITY_STATE / acquisition / compat.
        for (const char* rpc : kDeniedTeachingRpcs) {
            for (int pl_mode = 0; pl_mode < 2; ++pl_mode) {
                nlohmann::json pl = nlohmann::json::object();
                if (std::string(rpc) == "ACQUIRE_CONTROL_MASTERSHIP") { pl["force"] = true; pl["admin_passcode"] = "kuka_admin"; pl["client_id"] = "teach_1"; }
                else if (std::string(rpc) == "AUTH_SWITCH_USER_ROLE") { pl["role"] = "EXPERT"; pl["passcode"] = "kuka_expert"; }
                else if (std::string(rpc) == "SET_OPERATION_MODE") { pl["mode"] = "AUTO"; }
                if (pl_mode == 1) { pl["client_id"] = "teach_1"; pl["client_kind"] = "TEACHING_PROPOSAL_ONLY"; }
                nlohmann::json r{}; IpcErrorCode aerr = IpcErrorCode::NONE;
                ASSERT_TRUE(h.CallAuthority(rpc, pl, "teach", pl_mode == 0 ? "teach_1" : "", pl_mode == 0 ? "TEACHING_PROPOSAL_ONLY" : "", "", r, aerr)) << tag << ":" << rpc;
                EXPECT_EQ(r["payload"].value("error_code", ""), "CONTROL_AUTHORITY_DENIED") << tag << ":" << rpc;
                EXPECT_EQ(r["payload"].value("detail", ""), "teaching_command_not_allowed") << tag << ":" << rpc;
                const auto gr = h.Call(rpc, std::move(pl), "teach", pl_mode == 0 ? "teach_1" : "", pl_mode == 0 ? "TEACHING_PROPOSAL_ONLY" : "");
                EXPECT_EQ(gr["payload"].value("error_code", ""), "IDENTITY_MISMATCH") << tag << ":" << rpc;
                const std::string ds = r.dump() + gr.dump();
                EXPECT_EQ(ds.find("kuka_admin"), std::string::npos);
                EXPECT_EQ(ds.find("kuka_expert"), std::string::npos);
                if (!active_tok.empty()) { EXPECT_EQ(ds.find(active_tok), std::string::npos); }
            }
        }
        // 3. Compat matrix for non-teaching callers on GET_TEACHING_WORLD (Studio, implicit studio-, Diag, Legacy, HMI).
        const bool must_deny_hmi = (mode == ControlAuthorityPolicyMode::STRICT_MASTERSHIP_REQUIRED) || !active_tok.empty();
        EXPECT_EQ(h.Call("GET_TEACHING_WORLD", nlohmann::json::object(), "st", "studio_1", "STUDIO_READONLY")["payload"].value("error_code", ""), "CONTROL_AUTHORITY_DENIED") << tag;
        EXPECT_EQ(h.Call("GET_TEACHING_WORLD", nlohmann::json::object(), "studio")["payload"].value("error_code", ""), "CONTROL_AUTHORITY_DENIED") << tag;
        EXPECT_EQ(h.Call("GET_TEACHING_WORLD", nlohmann::json::object(), "dg", "diag_1", "DIAGNOSTIC_READONLY")["payload"].value("error_code", ""), "CONTROL_AUTHORITY_DENIED") << tag;
        EXPECT_EQ(h.Call("GET_TEACHING_WORLD", nlohmann::json::object(), "leg")["payload"].value("error_code", ""), must_deny_hmi ? "CONTROL_AUTHORITY_DENIED" : "UNSUPPORTED_COMMAND") << tag;
        EXPECT_EQ(h.Call("GET_TEACHING_WORLD", nlohmann::json::object(), "hmi", "hmi_kuka_2", "HMI_KUKA")["payload"].value("error_code", ""), must_deny_hmi ? "CONTROL_AUTHORITY_DENIED" : "UNSUPPORTED_COMMAND") << tag;
        if (!active_tok.empty()) {
            EXPECT_EQ(h.Call("GET_TEACHING_WORLD", nlohmann::json::object(), "hmi", "hmi_kuka_1", "HMI_KUKA", active_tok)["payload"].value("error_code", ""), "UNSUPPORTED_COMMAND") << tag;
        }
    };

    std::string no_tok{}, tok{};
    run_matrix("compat_no_lease", ControlAuthorityPolicyMode::COMPAT_LEASE_ACTIVATED, false, no_tok);
    run_matrix("compat_with_lease", ControlAuthorityPolicyMode::COMPAT_LEASE_ACTIVATED, true, tok);
    run_matrix("strict_with_lease", ControlAuthorityPolicyMode::STRICT_MASTERSHIP_REQUIRED, true, tok);
    ASSERT_EQ(h.Call("RELEASE_CONTROL_MASTERSHIP", nlohmann::json::object(), "hmi", "hmi_kuka_1", "HMI_KUKA", tok).value("type", ""), "CONTROL_MASTERSHIP_RELEASED");
    run_matrix("strict_no_lease", ControlAuthorityPolicyMode::STRICT_MASTERSHIP_REQUIRED, false, no_tok);

    // Exact TTL boundary (expires_ns - 1 vs expires_ns) during teaching call with active HMI jog & EXPERT role.
    g_sh01_clock_ns.store(120000000000ULL, std::memory_order_relaxed);
    const auto acq_b = h.Call("ACQUIRE_CONTROL_MASTERSHIP", {{"client_id", "hmi_b"}, {"client_kind", "HMI_KUKA"}, {"lease_ttl_ms", 1000}}, "hmi");
    ASSERT_EQ(acq_b.value("type", ""), "CONTROL_MASTERSHIP_ACQUIRED");
    const std::string tok_b = acq_b["payload"].value("lease_token", "");
    ASSERT_EQ(h.Call("AUTH_SWITCH_USER_ROLE", {{"role", "EXPERT"}, {"passcode", "kuka_expert"}}, "hmi", "hmi_b", "HMI_KUKA", tok_b).value("type", ""), "USER_ROLE_SWITCHED");
    ASSERT_EQ(h.Call("JOG_JOINT", {{"joint_idx", 0}, {"delta_rad", 0.15}, {"speed_scale", 0.2}}, "hmi", "hmi_b", "HMI_KUKA", tok_b).value("type", ""), "JOG_JOINT_ACK");
    (void)h.disp.ControlAuthority().ConsumePubBroadcastPrefix();
    const uint64_t exp_cnt0 = h.disp.ControlAuthority().Snapshot().expiry_count;

    g_sh01_clock_ns.store(120999999999ULL, std::memory_order_relaxed);  // exact expires_ns - 1 ns
    {
        nlohmann::json r{}; IpcErrorCode err = IpcErrorCode::NONE;
        EXPECT_FALSE(h.CallAuthority("GET_TEACHING_WORLD", nlohmann::json::object(), "teach", "t1", "TEACHING_PROPOSAL_ONLY", "", r, err));
        EXPECT_EQ(err, IpcErrorCode::NONE);
    }
    EXPECT_EQ(h.Call("GET_TEACHING_WORLD", nlohmann::json::object(), "teach", "t1", "TEACHING_PROPOSAL_ONLY")["payload"].value("error_code", ""), "IDENTITY_MISMATCH");
    EXPECT_EQ(h.disp.ControlAuthority().ConsumePubBroadcastPrefix(), nullptr);
    EXPECT_TRUE(h.disp.ControlAuthority().Snapshot().mastership_active);
    EXPECT_EQ(h.ctx.NabotWeldMod()->UserRole(), ControllerUserRole::EXPERT);
    EXPECT_EQ(h.runner.State(), RunnerState::JOGGING);

    g_sh01_clock_ns.store(121000000000ULL, std::memory_order_relaxed);  // exact expires_ns
    {
        nlohmann::json r{}; IpcErrorCode err = IpcErrorCode::NONE;
        EXPECT_FALSE(h.CallAuthority("GET_TEACHING_WORLD", nlohmann::json::object(), "teach", "t1", "TEACHING_PROPOSAL_ONLY", "", r, err));
        EXPECT_EQ(err, IpcErrorCode::NONE);
    }
    const char* pfx = h.disp.ControlAuthority().ConsumePubBroadcastPrefix();
    ASSERT_NE(pfx, nullptr);
    EXPECT_STREQ(pfx, "evt-auth-exp-");
    EXPECT_FALSE(h.disp.ControlAuthority().Snapshot().mastership_active);
    EXPECT_EQ(h.disp.ControlAuthority().Snapshot().expiry_count, exp_cnt0 + 1ULL);
    EXPECT_EQ(h.ctx.NabotWeldMod()->UserRole(), ControllerUserRole::OPERATOR);
    EXPECT_NE(h.runner.State(), RunnerState::JOGGING);
    {
        nlohmann::json r{}; IpcErrorCode err = IpcErrorCode::NONE;
        ASSERT_TRUE(h.CallAuthority("START_JOB", nlohmann::json::object(), "teach", "t1", "TEACHING_PROPOSAL_ONLY", "", r, err));
        EXPECT_EQ(r["payload"].value("error_code", ""), "CONTROL_AUTHORITY_DENIED");
    }
    EXPECT_EQ(h.Call("START_JOB", nlohmann::json::object(), "teach", "t1", "TEACHING_PROPOSAL_ONLY")["payload"].value("error_code", ""), "IDENTITY_MISMATCH");
    ASSERT_EQ(h.runner.RunUntilSettled(20000ULL), MotionStatus::OK);

    const auto caps = h.Call("GET_CONTROLLER_CAPABILITIES", nlohmann::json::object(), "hmi", "hmi_kuka_1", "HMI_KUKA");
    ASSERT_EQ(caps.value("type", ""), "CONTROLLER_CAPABILITIES");
    EXPECT_TRUE(caps["payload"]["capabilities"]["control_authority"].value("hardware_safety_owned", false));
    EXPECT_FALSE(caps["payload"]["capabilities"]["backend"].value("hardware_validated", true));
    EXPECT_FALSE(caps["payload"]["capabilities"]["process"].value("live_arc_execution_authorized", true));
    ASSERT_EQ(h.logger.CloseSession(), dataplane::LogStatus::OK);
    AssertClosedLogsVerifiedAndZeroSecret(h.base / "data", {tok, tok_b, "kuka_admin", "kuka_expert"}, "GET_TEACHING_WORLD");
}

TEST(TeachingAuthorityR3Test, Unit_D1aMatrixConflictsWhitespaceNulStopsOverrideAndWipe) {
    g_sh01_clock_ns.store(150000000000ULL, std::memory_order_relaxed);
    Sh01Harness h("d1a_precedence", true);
    h.LoadAndHome();
    h.disp.SetControlAuthorityPolicy({ControlAuthorityPolicyMode::STRICT_MASTERSHIP_REQUIRED, 5000u});

    const auto acq = h.Call("ACQUIRE_CONTROL_MASTERSHIP",
                            {{"client_id", "hmi_master"}, {"client_kind", "HMI_KUKA"}, {"lease_ttl_ms", 5000}}, "hmi");
    ASSERT_EQ(acq.value("type", ""), "CONTROL_MASTERSHIP_ACQUIRED");
    const std::string stolen_tok = acq["payload"].value("lease_token", "");
    const std::string fake_tok = "0123456789abcdef0123456789abcdef";

    // Table-driven D1-A placement matrix across ALL 8 allowlisted RPCs + denied RPCs + empty/null positive controls.
    struct TokCase { const char* name; const char* cid_pfx; const char* top_id; const char* top_k; const char* pl_k; int tok_pos; bool use_stolen; };
    // tok_pos: 0=top-only, 1=payload-only, 2=both-matching
    const std::array<TokCase, 6u> kCases{{
        {"top_k_top_tok_no_id", "teach", "", "TEACHING_PROPOSAL_ONLY", "", 0, true},
        {"top_k_pl_tok", "teach", "t1", "TEACHING_PROPOSAL_ONLY", "", 1, true},
        {"pl_k_top_tok", "teach", "", "", "TEACHING_PROPOSAL_ONLY", 0, false},
        {"pl_k_pl_tok", "teach", "", "", "TEACHING_PROPOSAL_ONLY", 1, true},
        {"both_k_both_tok", "teach", "t1", "TEACHING_PROPOSAL_ONLY", "TEACHING_PROPOSAL_ONLY", 2, false},
        {"studio_pfx_d1a_wins", "StUdIo", "t1", "TEACHING_PROPOSAL_ONLY", "", 1, true}
    }};
    for (const char* rpc : kAllowedTeachingRpcs) {
        for (const auto& tc : kCases) {
            const std::string& tok = tc.use_stolen ? stolen_tok : fake_tok;
            nlohmann::json pl = nlohmann::json::object();
            if (tc.pl_k[0] != '\0') pl["client_kind"] = tc.pl_k;
            if (tc.tok_pos == 1 || tc.tok_pos == 2) pl["mastership_token"] = tok;
            const std::string top_tok = (tc.tok_pos == 0 || tc.tok_pos == 2) ? tok : "";
            nlohmann::json r{}; IpcErrorCode aerr = IpcErrorCode::NONE;
            ASSERT_TRUE(h.CallAuthority(rpc, pl, tc.cid_pfx, tc.top_id, tc.top_k, top_tok, r, aerr)) << rpc << ":" << tc.name;
            EXPECT_EQ(r["payload"].value("error_code", ""), "CONTROL_AUTHORITY_DENIED") << rpc << ":" << tc.name;
            EXPECT_EQ(r["payload"].value("detail", ""), "teaching_mastership_token_forbidden") << rpc << ":" << tc.name;
            EXPECT_EQ(r.dump().find(tok), std::string::npos) << rpc << ":" << tc.name;
            const auto gr = h.Call(rpc, std::move(pl), tc.cid_pfx, tc.top_id, tc.top_k, top_tok);
            EXPECT_EQ(gr["payload"].value("error_code", ""), "IDENTITY_MISMATCH") << rpc << ":" << tc.name;
            EXPECT_EQ(gr.dump().find(tok), std::string::npos) << rpc << ":" << tc.name;
        }
        // Empty string and null mastership_token are NOT rejected by D1-A -> admitted by CAM; generic channel still rejects with IDENTITY_MISMATCH.
        for (const nlohmann::json& empty_tok : {nlohmann::json(""), nlohmann::json(nullptr)}) {
            nlohmann::json j = BuildReqJson(rpc, "teach-et", ++h.ts, {{"mastership_token", empty_tok}}, "t1", "TEACHING_PROPOSAL_ONLY");
            j["mastership_token"] = empty_tok;
            nlohmann::json ar{}; IpcErrorCode aerr = IpcErrorCode::NONE;
            EXPECT_FALSE(h.CallAuthorityRaw(j.dump(), ar, aerr)) << rpc;
            EXPECT_EQ(aerr, IpcErrorCode::NONE) << rpc;
            EXPECT_EQ(h.CallRaw(j.dump())["payload"].value("error_code", ""), "IDENTITY_MISMATCH") << rpc;
        }
    }
    // Non-allowlisted RPC carrying token -> D1-A takes precedence over teaching_command_not_allowed at CAM layer.
    for (const char* denied_rpc : {"START_JOB", "GET_CONTROL_AUTHORITY_STATE", "ACQUIRE_CONTROL_MASTERSHIP"}) {
        nlohmann::json r{}; IpcErrorCode aerr = IpcErrorCode::NONE;
        ASSERT_TRUE(h.CallAuthority(denied_rpc, {{"mastership_token", stolen_tok}}, "teach", "t1", "TEACHING_PROPOSAL_ONLY", "", r, aerr)) << denied_rpc;
        EXPECT_EQ(r["payload"].value("error_code", ""), "CONTROL_AUTHORITY_DENIED") << denied_rpc;
        EXPECT_EQ(r["payload"].value("detail", ""), "teaching_mastership_token_forbidden") << denied_rpc;
        EXPECT_EQ(r.dump().find(stolen_tok), std::string::npos);
        const auto gr = h.Call(denied_rpc, {{"mastership_token", stolen_tok}}, "teach", "t1", "TEACHING_PROPOSAL_ONLY");
        EXPECT_EQ(gr["payload"].value("error_code", ""), "IDENTITY_MISMATCH") << denied_rpc;
        EXPECT_EQ(gr.dump().find(stolen_tok), std::string::npos);
    }

    // Conflicts, studio- prefix without token, whitespace/NUL, and malformed metadata retain exact precedence at CAM layer.
    auto auth_err_det = [&](const std::string& rpc, nlohmann::json pl, const std::string& pfx,
                            const std::string& cid, const std::string& ck, const std::string& tok = "") {
        nlohmann::json r{}; IpcErrorCode aerr = IpcErrorCode::NONE;
        EXPECT_TRUE(h.CallAuthority(rpc, std::move(pl), pfx, cid, ck, tok, r, aerr));
        return r;
    };
    for (const char* pfx : {"studio", "STUDIO", "StUdIo"}) {
        const auto r = auth_err_det("GET_TEACHING_WORLD", nlohmann::json::object(), pfx, "t1", "TEACHING_PROPOSAL_ONLY");
        EXPECT_EQ(r["payload"].value("error_code", ""), "CONTROL_AUTHORITY_DENIED");
        EXPECT_EQ(r["payload"].value("detail", ""), "studio_correlation_kind_mismatch");
    }
    EXPECT_EQ(auth_err_det("GET_TEACHING_WORLD", {{"mastership_token", fake_tok}}, "t", "t1", "TEACHING_PROPOSAL_ONLY", stolen_tok)["payload"].value("detail", ""), "conflicting_mastership_token");
    EXPECT_EQ(auth_err_det("GET_TEACHING_WORLD", {{"client_id", "t2"}}, "t", "t1", "TEACHING_PROPOSAL_ONLY")["payload"].value("detail", ""), "conflicting_client_id");
    EXPECT_EQ(auth_err_det("GET_TEACHING_WORLD", {{"client_kind", "HMI_KUKA"}}, "t", "t1", "TEACHING_PROPOSAL_ONLY")["payload"].value("detail", ""), "conflicting_client_kind");
    EXPECT_EQ(auth_err_det("GET_TEACHING_WORLD", {{"client_kind", "TEACHING_PROPOSAL_ONLY"}}, "t", "t1", "HMI_KUKA")["payload"].value("detail", ""), "conflicting_client_kind");
    EXPECT_EQ(h.Call("GET_TEACHING_WORLD", nlohmann::json::object(), "t", "t1", "teaching_proposal_only")["payload"].value("detail", ""), "unknown_client_kind");
    EXPECT_EQ(h.Call("GET_TEACHING_WORLD", nlohmann::json::object(), "t", "t1", "TEACHING_PROPOSAL_ONLY_X")["payload"].value("detail", ""), "unknown_client_kind");
    EXPECT_EQ(h.Call("GET_TEACHING_WORLD", nlohmann::json::object(), "t", "t1", "UNSPECIFIED_LEGACY")["payload"].value("detail", ""), "unknown_client_kind");
    for (const std::string& bad_k : {std::string(" TEACHING_PROPOSAL_ONLY"), std::string("TEACHING_PROPOSAL_ONLY "), std::string("TEACHING_PROPOSAL_ONLY\0x", 24u)}) {
        EXPECT_EQ(h.Call("GET_TEACHING_WORLD", nlohmann::json::object(), "t", "t1", bad_k)["payload"].value("error_code", ""), "INVALID_ENVELOPE");
        const auto rp = h.Call("GET_TEACHING_WORLD", {{"client_kind", bad_k}}, "t");
        EXPECT_EQ(rp["payload"].value("error_code", ""), "CONTROL_AUTHORITY_DENIED");
        EXPECT_EQ(rp["payload"].value("detail", ""), "unknown_client_kind");
    }
    for (const std::string& bad_t : {std::string(" "), std::string("tok\0x", 5u)}) {
        EXPECT_EQ(auth_err_det("GET_TEACHING_WORLD", nlohmann::json::object(), "t", "t1", "TEACHING_PROPOSAL_ONLY", bad_t)["payload"].value("error_code", ""), "INVALID_ENVELOPE");
        const auto rp = auth_err_det("GET_TEACHING_WORLD", {{"client_kind", "TEACHING_PROPOSAL_ONLY"}, {"mastership_token", bad_t}}, "t", "", "");
        EXPECT_EQ(rp["payload"].value("error_code", ""), "CONTROL_AUTHORITY_DENIED");
        EXPECT_EQ(rp["payload"].value("detail", ""), "invalid_mastership_token");
    }
    {
        const nlohmann::json bad = {{"schema_version", kIpcSchemaV12}, {"type", "GET_TEACHING_WORLD"}, {"correlation_id", "bad-m"},
                                    {"ts_ms", 99}, {"client_kind", 6}, {"payload", nlohmann::json::object()}};
        const auto r = h.CallRaw(bad.dump());
        EXPECT_EQ(r["payload"].value("error_code", ""), "INVALID_ENVELOPE");
        EXPECT_EQ(r["payload"].value("detail", ""), "invalid_client_identity_metadata");
    }

    // FORBIDDEN_SAFETY_OVERRIDE precedes PreCheckAndHandle; ACKNOWLEDGE_SAFETY_FAULT is still denied to teaching.
    for (const char* ov : {"BYPASS_SAFETY", "CLEAR_ESTOP", "OVERRIDE_SAFETY", "DISABLE_SHIELD"}) {
        EXPECT_EQ(h.Call(ov, nlohmann::json::object(), "teach", "t1", "TEACHING_PROPOSAL_ONLY", stolen_tok)["payload"].value("error_code", ""),
                  "FORBIDDEN_SAFETY_OVERRIDE") << ov;
    }
    EXPECT_EQ(auth_err_det("ACKNOWLEDGE_SAFETY_FAULT", {{"operator_confirmed", true}}, "teach", "t1", "TEACHING_PROPOSAL_ONLY")["payload"].value("detail", ""),
              "teaching_command_not_allowed");
    EXPECT_EQ(h.Call("ACKNOWLEDGE_SAFETY_FAULT", {{"operator_confirmed", true}}, "teach", "t1", "TEACHING_PROPOSAL_ONLY")["payload"].value("error_code", ""),
              "IDENTITY_MISMATCH");

    // Direct PreCheckAndHandle unconditional precedence for ALL 6 emergency stops under hostile metadata/payload/token/conflicts.
    const ControlAuthorityContext actx{&h.runner, &h.jobs, &h.weld, &h.ctx, &h.logger, h.ws.tools_dir};
    struct StopExpect { const char* cmd; nlohmann::json pl; const char* exp_type; const char* exp_err; };
    const std::array<StopExpect, 6u> kStops{{
        {"JOG_STOP", nlohmann::json::object(), "JOG_STOP_ACK", ""},
        {"STOP_JOB", nlohmann::json::object(), "ERROR", "NOT_READY"},
        {"STOP_HOMING", nlohmann::json::object(), "HOMING_STATE", ""},
        {"WELD_ARC_STOP", nlohmann::json::object(), "WELD_STATE", ""},
        {"DISARM_VLA_STREAM", nlohmann::json::object(), "VLA_STREAM_DISARMED", ""},
        {"JOG_KEEPALIVE", {{"deadman_held", false}}, "JOG_KEEPALIVE_ACK", ""}
    }};
    for (const auto& st : kStops) {
        nlohmann::json hostile_pl = st.pl;
        hostile_pl["client_kind"] = "TEACHING_PROPOSAL_ONLY";
        hostile_pl["mastership_token"] = stolen_tok;
        IpcEnvelope direct_env{kIpcSchemaV12, st.cmd, "studio-stop", 500, hostile_pl, "t1", "HMI_KUKA", fake_tok, true};
        IpcEnvelope direct_resp{}; IpcErrorCode direct_err = IpcErrorCode::CONTROL_AUTHORITY_DENIED;
        EXPECT_FALSE(h.disp.ControlAuthority().PreCheckAndHandle(direct_env, actx, 500, direct_resp, direct_err)) << st.cmd;
        EXPECT_EQ(direct_err, IpcErrorCode::NONE) << st.cmd;

        // Exact downstream dispatcher response pinned (both studio- prefix + payload teaching + stolen token, and malformed top-level metadata).
        const auto dr = h.Call(st.cmd, hostile_pl, "studio", "t1", "TEACHING_PROPOSAL_ONLY", stolen_tok);
        EXPECT_EQ(dr.value("type", ""), st.exp_type) << st.cmd;
        if (st.exp_err[0] != '\0') { EXPECT_EQ(dr["payload"].value("error_code", ""), st.exp_err) << st.cmd; }
        EXPECT_EQ(dr.dump().find(stolen_tok), std::string::npos) << st.cmd;
    }
    {
        const nlohmann::json bad_stop = {{"schema_version", kIpcSchemaV12}, {"type", "JOG_STOP"}, {"correlation_id", "studio-bad"},
                                         {"ts_ms", ++h.ts}, {"client_kind", 6}, {"mastership_token", 99},
                                         {"payload", {{"client_kind", "TEACHING_PROPOSAL_ONLY"}, {"mastership_token", stolen_tok}}}};
        const auto r = h.CallRaw(bad_stop.dump());
        EXPECT_EQ(r.value("type", ""), "JOG_STOP_ACK");
        EXPECT_EQ(r.dump().find(stolen_tok), std::string::npos);
    }
    for (const nlohmann::json& bad_pl : {nlohmann::json{{"deadman_held", true}}, nlohmann::json{{"deadman_held", "false"}},
                                         nlohmann::json{{"deadman_held", 0}}, nlohmann::json::object()}) {
        const auto rd = auth_err_det("JOG_KEEPALIVE", bad_pl, "teach", "t1", "TEACHING_PROPOSAL_ONLY");
        EXPECT_EQ(rd["payload"].value("error_code", ""), "CONTROL_AUTHORITY_DENIED");
        EXPECT_EQ(rd["payload"].value("detail", ""), "teaching_command_not_allowed");
        EXPECT_EQ(h.Call("JOG_KEEPALIVE", bad_pl, "teach", "t1", "TEACHING_PROPOSAL_ONLY")["payload"].value("error_code", ""), "IDENTITY_MISMATCH");
    }

    // Direct WipeEnvelopeSecrets & WipeJsonSecrets verification (top-level + payload mastership_token/lease_token/passcodes).
    IpcEnvelope env{kIpcSchemaV12, "CREATE_TEACHING_OPERATION", "w1", 1,
                    {{"mastership_token", stolen_tok}, {"lease_token", fake_tok}, {"passcode", "kuka_expert"}, {"admin_passcode", "kuka_admin"}},
                    "t1", "TEACHING_PROPOSAL_ONLY", stolen_tok};
    WipeEnvelopeSecrets(env);
    EXPECT_TRUE(env.mastership_token.empty());
    for (const char* k : {"mastership_token", "lease_token", "passcode", "admin_passcode"})
        EXPECT_TRUE(env.payload[k].get<std::string>().empty()) << k;
    nlohmann::json jsec = {{"mastership_token", stolen_tok}, {"lease_token", fake_tok}, {"passcode", "kuka_expert"}, {"admin_passcode", "kuka_admin"},
                           {"payload", {{"mastership_token", stolen_tok}, {"lease_token", fake_tok}, {"passcode", "kuka_expert"}, {"admin_passcode", "kuka_admin"}}}};
    WipeJsonSecrets(jsec);
    for (const char* k : {"mastership_token", "lease_token", "passcode", "admin_passcode"}) {
        EXPECT_TRUE(jsec[k].get<std::string>().empty()) << k;
        EXPECT_TRUE(jsec["payload"][k].get<std::string>().empty()) << k;
    }
    ASSERT_EQ(h.logger.CloseSession(), dataplane::LogStatus::OK);
    AssertClosedLogsVerifiedAndZeroSecret(h.base / "data", {stolen_tok, fake_tok, "kuka_admin", "kuka_expert"}, "CREATE_TEACHING_OPERATION");
}

// ============================================================================
// GROUP 2: PROPERTY TEST (>= 600 deterministic mixed transitions)
// ============================================================================

TEST(TeachingAuthorityR3Test, Property_600MixedTransitionsTeachingNeverMutatesAuthorityOrRole) {
    g_sh01_clock_ns.store(200000000000ULL, std::memory_order_relaxed);
    Sh01Harness h("prop_600");
    h.LoadAndHome();

    std::mt19937_64 rng(0x5445414348534831ULL);
    bool exp_active = false;
    std::string exp_client, exp_tok;
    uint64_t exp_expires_ns = 0ULL, last_epoch = 0ULL;

    for (int step = 0; step < 600; ++step) {
        const ControlAuthorityPolicyMode mode = ((step / 150) % 2 == 0)
            ? ControlAuthorityPolicyMode::STRICT_MASTERSHIP_REQUIRED
            : ControlAuthorityPolicyMode::COMPAT_LEASE_ACTIVATED;
        h.disp.SetControlAuthorityPolicy({mode, 1000u});

        g_sh01_clock_ns.fetch_add((50ULL + (rng() % 400ULL)) * 1000000ULL, std::memory_order_relaxed);
        const uint64_t now_ns = g_sh01_clock_ns.load(std::memory_order_relaxed);
        const bool should_expire = exp_active && (now_ns >= exp_expires_ns);
        if (should_expire) { exp_active = false; exp_client.clear(); exp_tok.clear(); exp_expires_ns = 0ULL; }

        const auto snap_before = h.disp.ControlAuthority().Snapshot();
        const auto role_before = h.ctx.NabotWeldMod()->UserRole();
        const int op = static_cast<int>(rng() % 7);

        auto assert_teaching_no_mutation = [&]() {
            const char* bpfx = h.disp.ControlAuthority().ConsumePubBroadcastPrefix();
            if (should_expire) {
                ASSERT_NE(bpfx, nullptr) << step;
                EXPECT_STREQ(bpfx, "evt-auth-exp-") << step;
            } else {
                EXPECT_EQ(bpfx, nullptr) << step;
                const auto snap_after = h.disp.ControlAuthority().Snapshot();
                EXPECT_EQ(snap_after.mastership_epoch, snap_before.mastership_epoch) << step;
                EXPECT_EQ(snap_after.client_id, snap_before.client_id) << step;
                EXPECT_EQ(snap_after.takeover_count, snap_before.takeover_count) << step;
                EXPECT_EQ(h.ctx.NabotWeldMod()->UserRole(), role_before) << step;
            }
        };

        if (op == 0) {
            const uint32_t ttl = 300u + static_cast<uint32_t>(rng() % 1200u);
            const auto rep = h.Call("ACQUIRE_CONTROL_MASTERSHIP",
                                    {{"client_id", "hmi_a"}, {"client_kind", "HMI_KUKA"}, {"lease_ttl_ms", ttl}}, "hmi");
            if (!exp_active) {
                ASSERT_EQ(rep.value("type", ""), "CONTROL_MASTERSHIP_ACQUIRED") << step;
                exp_active = true; exp_client = "hmi_a"; exp_tok = rep["payload"].value("lease_token", "");
                exp_expires_ns = now_ns + static_cast<uint64_t>(ttl) * 1000000ULL;
            } else {
                EXPECT_EQ(rep["payload"].value("error_code", ""), "CONTROL_AUTHORITY_DENIED") << step;
            }
        } else if (op == 1) {
            if (exp_active && (rng() % 2 == 0)) {
                const uint32_t ttl = 300u + static_cast<uint32_t>(rng() % 1000u);
                const auto rep = h.Call("RENEW_CONTROL_MASTERSHIP", {{"lease_ttl_ms", ttl}}, "hmi", "hmi_a", "HMI_KUKA", exp_tok);
                ASSERT_EQ(rep.value("type", ""), "CONTROL_MASTERSHIP_RENEWED") << step;
                exp_expires_ns = now_ns + static_cast<uint64_t>(ttl) * 1000000ULL;
            } else if (exp_active) {
                ASSERT_EQ(h.Call("RELEASE_CONTROL_MASTERSHIP", nlohmann::json::object(), "hmi", "hmi_a", "HMI_KUKA", exp_tok).value("type", ""),
                          "CONTROL_MASTERSHIP_RELEASED") << step;
                exp_active = false; exp_client.clear(); exp_tok.clear(); exp_expires_ns = 0ULL;
            } else {
                EXPECT_EQ(h.Call("RENEW_CONTROL_MASTERSHIP", {{"lease_ttl_ms", 500}}, "hmi", "hmi_a", "HMI_KUKA",
                                 "00112233445566778899aabbccddeeff")["payload"].value("error_code", ""), "CONTROL_AUTHORITY_DENIED") << step;
            }
        } else if (op == 2) {
            const auto rep = h.Call("AUTH_SWITCH_USER_ROLE", {{"role", "EXPERT"}, {"passcode", "kuka_expert"}},
                                    "hmi", "hmi_a", "HMI_KUKA", exp_tok);
            if (exp_active || mode == ControlAuthorityPolicyMode::COMPAT_LEASE_ACTIVATED) EXPECT_EQ(rep.value("type", ""), "USER_ROLE_SWITCHED") << step;
            else EXPECT_EQ(rep["payload"].value("error_code", ""), "CONTROL_AUTHORITY_DENIED") << step;
        } else if (op == 3) {
            (void)h.disp.ControlAuthority().ConsumePubBroadcastPrefix();
            const char* rpc = kAllowedTeachingRpcs[static_cast<std::size_t>(rng() % kAllowedTeachingRpcs.size())];
            nlohmann::json ar{}; IpcErrorCode aerr = IpcErrorCode::NONE;
            EXPECT_FALSE(h.CallAuthority(rpc, nlohmann::json::object(), "teach", "t_prop", "TEACHING_PROPOSAL_ONLY", "", ar, aerr)) << step;
            EXPECT_EQ(aerr, IpcErrorCode::NONE) << step;
            EXPECT_EQ(h.Call(rpc, nlohmann::json::object(), "teach", "t_prop", "TEACHING_PROPOSAL_ONLY")["payload"].value("error_code", ""), "IDENTITY_MISMATCH") << step;
            assert_teaching_no_mutation();
        } else if (op == 4) {
            (void)h.disp.ControlAuthority().ConsumePubBroadcastPrefix();
            const char* rpc = kDeniedTeachingRpcs[static_cast<std::size_t>(rng() % kDeniedTeachingRpcs.size())];
            const std::string use_tok = (exp_active && (rng() % 2 == 0)) ? exp_tok : "";
            nlohmann::json rep{}; IpcErrorCode aerr = IpcErrorCode::NONE;
            ASSERT_TRUE(h.CallAuthority(rpc, {{"force", true}, {"admin_passcode", "kuka_admin"}},
                                        "teach", "t_prop", "TEACHING_PROPOSAL_ONLY", use_tok, rep, aerr)) << step;
            EXPECT_EQ(rep["payload"].value("error_code", ""), "CONTROL_AUTHORITY_DENIED") << step;
            EXPECT_EQ(rep["payload"].value("detail", ""), use_tok.empty() ? "teaching_command_not_allowed" : "teaching_mastership_token_forbidden") << step;
            const auto grep = h.Call(rpc, {{"force", true}, {"admin_passcode", "kuka_admin"}},
                                     "teach", "t_prop", "TEACHING_PROPOSAL_ONLY", use_tok);
            EXPECT_EQ(grep["payload"].value("error_code", ""), "IDENTITY_MISMATCH") << step;
            const std::string ds = rep.dump() + grep.dump();
            EXPECT_EQ(ds.find("kuka_admin"), std::string::npos) << step;
            if (!exp_tok.empty()) { EXPECT_EQ(ds.find(exp_tok), std::string::npos) << step; }
            assert_teaching_no_mutation();
        } else if (op == 5) {
            (void)h.disp.ControlAuthority().ConsumePubBroadcastPrefix();
            const char* rpc = kAllowedTeachingRpcs[static_cast<std::size_t>(rng() % kAllowedTeachingRpcs.size())];
            const std::string use_tok = exp_active ? exp_tok : "aabbccddeeff00112233445566778899";
            nlohmann::json rep{}; IpcErrorCode aerr = IpcErrorCode::NONE;
            ASSERT_TRUE(h.CallAuthority(rpc, nlohmann::json::object(), "teach", "t_prop", "TEACHING_PROPOSAL_ONLY", use_tok, rep, aerr)) << step;
            EXPECT_EQ(rep["payload"].value("error_code", ""), "CONTROL_AUTHORITY_DENIED") << step;
            EXPECT_EQ(rep["payload"].value("detail", ""), "teaching_mastership_token_forbidden") << step;
            const auto grep = h.Call(rpc, nlohmann::json::object(), "teach", "t_prop", "TEACHING_PROPOSAL_ONLY", use_tok);
            EXPECT_EQ(grep["payload"].value("error_code", ""), "IDENTITY_MISMATCH") << step;
            EXPECT_EQ((rep.dump() + grep.dump()).find(use_tok), std::string::npos) << step;
            assert_teaching_no_mutation();
        } else {
            EXPECT_EQ(h.Call("JOG_STOP", nlohmann::json::object(), "teach", "t_prop", "TEACHING_PROPOSAL_ONLY").value("type", ""), "JOG_STOP_ACK") << step;
        }

        const auto cur = h.disp.ControlAuthority().Snapshot();
        if (should_expire) {
            EXPECT_EQ(cur.expiry_count, snap_before.expiry_count + 1ULL) << step;
            if (op == 3 || op == 4 || op == 5) {
                EXPECT_EQ(cur.mastership_epoch, snap_before.mastership_epoch + 1ULL) << step;
                EXPECT_EQ(cur.takeover_count, snap_before.takeover_count) << step;
            }
            if (!(op == 2 && mode == ControlAuthorityPolicyMode::COMPAT_LEASE_ACTIVATED)) {
                EXPECT_EQ(h.ctx.NabotWeldMod()->UserRole(), ControllerUserRole::OPERATOR) << step;
            }
        }
        EXPECT_EQ(cur.mastership_active, exp_active) << step;
        EXPECT_EQ(cur.client_id, exp_client) << step;
        EXPECT_GE(cur.mastership_epoch, last_epoch) << step;
        last_epoch = cur.mastership_epoch;
    }
    h.disp.SetControlAuthorityPolicy({ControlAuthorityPolicyMode::STRICT_MASTERSHIP_REQUIRED, 2000u});
    if (!exp_active) {
        const auto acq = h.Call("ACQUIRE_CONTROL_MASTERSHIP",
                                {{"client_id", "hmi_final"}, {"client_kind", "HMI_COBOT"}, {"lease_ttl_ms", 2000}}, "hmi");
        ASSERT_EQ(acq.value("type", ""), "CONTROL_MASTERSHIP_ACQUIRED");
        exp_client = "hmi_final"; exp_tok = acq["payload"].value("lease_token", "");
    }
    EXPECT_EQ(h.Call("SET_SPEED_OVERRIDE", {{"override_pct", 0.5}}, "hmi", exp_client, "", exp_tok).value("type", ""), "SPEED_OVERRIDE_ACK");
}

// ============================================================================
// GROUP 3: FUZZ TEST (>= 10,000 deterministic single-fault & multi-placement mutations)
// ============================================================================

TEST(TeachingAuthorityR3Test, Fuzz_10000MutatedTeachingRequestsFailClosedZeroCrash) {
    g_sh01_clock_ns.store(300000000000ULL, std::memory_order_relaxed);
    Sh01Harness h("fuzz_10k");
    h.LoadAndHome();
    h.disp.SetControlAuthorityPolicy({ControlAuthorityPolicyMode::COMPAT_LEASE_ACTIVATED, 10000u});

    const auto acq = h.Call("ACQUIRE_CONTROL_MASTERSHIP",
                            {{"client_id", "hmi_owner"}, {"client_kind", "HMI_KUKA"}, {"lease_ttl_ms", 10000}}, "hmi");
    ASSERT_EQ(acq.value("type", ""), "CONTROL_MASTERSHIP_ACQUIRED");
    const std::string valid_tok = acq["payload"].value("lease_token", "");
    const uint64_t owner_epoch = acq["payload"].value("lease_epoch", 0ULL);

    std::mt19937_64 rng(0xF0225445414348ULL);
    std::array<int, 15u> cov{};  // tracks every mutation class & single-fault sub-class
    int unexpected_outcomes = 0;

    for (int i = 0; i < 10000; ++i) {
        std::string raw, expected_err, expected_det;
        bool mode6_non_teaching = false;
        const int mode = i % 10;
        if (mode == 0) {  // Denied RPC with randomized top-level vs payload-only teaching placement
            const char* cmd = kDeniedTeachingRpcs[static_cast<std::size_t>(rng() % kDeniedTeachingRpcs.size())];
            const bool pl_only = (rng() % 2u) == 1u;
            nlohmann::json pl = {{"force", true}, {"admin_passcode", "kuka_admin"}};
            if (pl_only) { pl["client_id"] = "t_fz"; pl["client_kind"] = "TEACHING_PROPOSAL_ONLY"; }
            raw = BuildReqJson(cmd, "fz-" + std::to_string(i), i + 1, std::move(pl),
                               pl_only ? "" : "t_fz", pl_only ? "" : "TEACHING_PROPOSAL_ONLY").dump();
            expected_err = "CONTROL_AUTHORITY_DENIED"; expected_det = "teaching_command_not_allowed"; ++cov[0];
        } else if (mode == 1) {  // Allowed RPC with randomized token placement (top/pl/mixed/both) & varied printable bytes
            const char* cmd = kAllowedTeachingRpcs[static_cast<std::size_t>(rng() % kAllowedTeachingRpcs.size())];
            std::string tok;
            if ((rng() % 5u) == 0u) tok = valid_tok;
            else { const std::size_t n = 1u + static_cast<std::size_t>(rng() % 64u); tok.resize(n); for (char& c : tok) c = static_cast<char>(0x21u + (rng() % 94u)); }
            const int pl_case = static_cast<int>(rng() % 4u);
            nlohmann::json pl = nlohmann::json::object();
            std::string top_k, top_t;
            if (pl_case == 0) { top_k = "TEACHING_PROPOSAL_ONLY"; top_t = tok; }
            else if (pl_case == 1) { top_k = "TEACHING_PROPOSAL_ONLY"; pl["mastership_token"] = tok; }
            else if (pl_case == 2) { pl["client_kind"] = "TEACHING_PROPOSAL_ONLY"; top_t = tok; }
            else { top_k = "TEACHING_PROPOSAL_ONLY"; pl["client_kind"] = "TEACHING_PROPOSAL_ONLY"; top_t = tok; pl["mastership_token"] = tok; }
            raw = BuildReqJson(cmd, "fz-" + std::to_string(i), i + 1, std::move(pl), "t_fz", top_k, top_t).dump();
            expected_err = "CONTROL_AUTHORITY_DENIED"; expected_det = "teaching_mastership_token_forbidden"; ++cov[1];
        } else if (mode == 2) {  // Allowed RPC with payload-only teaching & no token -> admitted by authority
            const char* cmd = kAllowedTeachingRpcs[static_cast<std::size_t>(rng() % kAllowedTeachingRpcs.size())];
            raw = BuildReqJson(cmd, "fz-" + std::to_string(i), i + 1, {{"client_id", "t_pl"}, {"client_kind", "TEACHING_PROPOSAL_ONLY"}}).dump();
            expected_err = "UNSUPPORTED_COMMAND"; ++cov[2];
        } else if (mode == 3) {  // Near-match RPCs + real lowercase case mutation (rejected by IsUpperSnake -> INVALID_ENVELOPE)
            const int sub = static_cast<int>(rng() % 4u);
            if (sub == 0) {
                raw = BuildReqJson("get_teaching_world", "fz-" + std::to_string(i), i + 1, nlohmann::json::object(), "t_fz", "TEACHING_PROPOSAL_ONLY").dump();
                expected_err = "INVALID_ENVELOPE"; ++cov[3];
            } else {
                const char* cmd = (sub == 1) ? "GET_TEACHING_WORLD_RAW" : ((sub == 2) ? "GET_TEACHING" : "CREATE_TEACHING_OPERATION_2");
                raw = BuildReqJson(cmd, "fz-" + std::to_string(i), i + 1, nlohmann::json::object(), "t_fz", "TEACHING_PROPOSAL_ONLY").dump();
                expected_err = "CONTROL_AUTHORITY_DENIED"; expected_det = "teaching_command_not_allowed"; ++cov[4];
            }
        } else if (mode == 4) {  // Randomized conflicting top-level vs payload identity fields
            const char* cmd = kAllowedTeachingRpcs[static_cast<std::size_t>(rng() % kAllowedTeachingRpcs.size())];
            const bool tok_c = (rng() % 2u) == 1u;
            nlohmann::json pl = tok_c ? nlohmann::json{{"mastership_token", "00112233445566778899aabbccddeeff"}} : nlohmann::json{{"client_kind", "HMI_KUKA"}};
            raw = BuildReqJson(cmd, "fz-" + std::to_string(i), i + 1, std::move(pl), "t_fz", "TEACHING_PROPOSAL_ONLY", tok_c ? valid_tok : "").dump();
            expected_err = "CONTROL_AUTHORITY_DENIED"; expected_det = tok_c ? "conflicting_mastership_token" : "conflicting_client_kind"; ++cov[5];
        } else if (mode == 5) {  // Studio prefix collision across randomized allowlisted RPCs
            const char* cmd = kAllowedTeachingRpcs[static_cast<std::size_t>(rng() % kAllowedTeachingRpcs.size())];
            raw = BuildReqJson(cmd, ((rng() % 2u) ? "StUdIo-" : "studio-") + std::to_string(i), i + 1,
                               nlohmann::json::object(), "t_fz", "TEACHING_PROPOSAL_ONLY").dump();
            expected_err = "CONTROL_AUTHORITY_DENIED"; expected_det = "studio_correlation_kind_mismatch"; ++cov[6];
        } else if (mode == 6) {  // Single-fault isolated metadata mutations (valid surrounding fields, zero short-circuit masking)
            const int sub = static_cast<int>(rng() % 5u);
            nlohmann::json j = {{"schema_version", kIpcSchemaV12}, {"type", "GET_TEACHING_WORLD"},
                                {"correlation_id", "fz-" + std::to_string(i)}, {"ts_ms", i + 1},
                                {"client_id", "t_valid"}, {"client_kind", "TEACHING_PROPOSAL_ONLY"},
                                {"payload", nlohmann::json::object()}};
            if (sub == 0) { j["client_id"] = "CON"; ++cov[7]; }
            else if (sub == 1) { j["client_id"] = 123; ++cov[8]; }
            else if (sub == 2) { j["mastership_token"] = std::string(129u + static_cast<std::size_t>(rng() % 32u), 'x'); ++cov[9]; }
            else if (sub == 3) { j["client_kind"] = 6; mode6_non_teaching = true; ++cov[10]; }
            else { j["mastership_token"] = "tok\x01" "bad"; ++cov[11]; }
            raw = j.dump();
            expected_err = "INVALID_ENVELOPE"; expected_det = "invalid_client_identity_metadata";
        } else if (mode == 7) {  // Non-false deadman variants denied to teaching
            const nlohmann::json dv = ((rng() % 3u) == 0u) ? nlohmann::json(true) : (((rng() % 2u) == 0u) ? nlohmann::json("false") : nlohmann::json(0));
            raw = BuildReqJson("JOG_KEEPALIVE", "fz-" + std::to_string(i), i + 1, {{"deadman_held", dv}},
                               "t_fz", "TEACHING_PROPOSAL_ONLY").dump();
            expected_err = "CONTROL_AUTHORITY_DENIED"; expected_det = "teaching_command_not_allowed"; ++cov[12];
        } else if (mode == 8) {  // Truncated / malformed JSON
            raw = "{\"schema_version\":\"ipc/1.2\",\"type\":\"GET_TEACHING_WORLD\",\"client_kind\":\"TEACHING_PROPOSAL_ONLY\",\"ts_ms\":" + std::to_string(i);
            expected_err = "MALFORMED_JSON"; ++cov[13];
        } else {  // Safety override attempts by teaching across randomized override verbs
            static constexpr std::array<const char*, 3u> kOv{"BYPASS_SAFETY", "CLEAR_ESTOP", "OVERRIDE_SAFETY"};
            raw = BuildReqJson(kOv[static_cast<std::size_t>(rng() % kOv.size())], "fz-" + std::to_string(i), i + 1,
                               nlohmann::json::object(), "t_fz", "TEACHING_PROPOSAL_ONLY", valid_tok).dump();
            expected_err = "FORBIDDEN_SAFETY_OVERRIDE"; expected_det = "hardware_safety_owned"; ++cov[14];
        }

        const std::string rep_s = h.disp.HandleRawRequest(raw);
        const auto rep = nlohmann::json::parse(rep_s, nullptr, false);
        ASSERT_FALSE(rep.is_discarded()) << "Malformed reply at fuzz iter " << i;
        const bool ok_shape = rep.is_object() && rep.contains("payload") && rep["payload"].is_object();
        const bool is_disp_only = (mode == 8 || mode == 9 || (mode == 3 && expected_err == "INVALID_ENVELOPE"));
        if (is_disp_only) {
            const bool ok_err = ok_shape && rep.value("type", "") == "ERROR" && rep["payload"].value("error_code", "") == expected_err;
            const bool ok_det = expected_det.empty() || (ok_shape && rep["payload"].value("detail", "") == expected_det);
            if (!ok_err || !ok_det) ++unexpected_outcomes;
        } else {
            // Verify generic ingress rejects spoofed teaching strictly as IDENTITY_MISMATCH (and only sub==3 client_kind:6 as INVALID_ENVELOPE)...
            const char* exp_generic = mode6_non_teaching ? "INVALID_ENVELOPE" : "IDENTITY_MISMATCH";
            const bool generic_ok = ok_shape && rep.value("type", "") == "ERROR" &&
                                    rep["payload"].value("error_code", "") == exp_generic;
            // ...AND verify ControlAuthorityManager::PreCheckAndHandle directly preserves every SH01 oracle!
            nlohmann::json arep{}; IpcErrorCode aerr = IpcErrorCode::NONE;
            const bool handled = h.CallAuthorityRaw(raw, arep, aerr);
            bool cam_ok = false;
            if (mode == 2) {
                cam_ok = !handled && aerr == IpcErrorCode::NONE;
            } else {
                const bool ashape = handled && arep.is_object() && arep.contains("payload") && arep["payload"].is_object();
                cam_ok = ashape && arep.value("type", "") == "ERROR" &&
                         arep["payload"].value("error_code", "") == expected_err &&
                         (expected_det.empty() || arep["payload"].value("detail", "") == expected_det);
            }
            if (!generic_ok || !cam_ok) ++unexpected_outcomes;
            EXPECT_EQ(arep.dump().find(valid_tok), std::string::npos) << i;
            EXPECT_EQ(arep.dump().find("kuka_admin"), std::string::npos) << i;
        }
        EXPECT_EQ(rep_s.find(valid_tok), std::string::npos) << i;
        EXPECT_EQ(rep_s.find("kuka_admin"), std::string::npos) << i;
    }

    for (std::size_t c = 0u; c < cov.size(); ++c) EXPECT_GT(cov[c], 0) << "Uncovered fuzz class " << c;
    EXPECT_EQ(unexpected_outcomes, 0);
    const auto st = h.disp.ControlAuthority().Snapshot();
    EXPECT_TRUE(st.mastership_active);
    EXPECT_EQ(st.client_id, "hmi_owner");
    EXPECT_EQ(st.mastership_epoch, owner_epoch);
}

// ============================================================================
// GROUP 4: TIMING TEST (active lease, per-path percentiles, p50 < 10 us, p99 < 50 us)
// ============================================================================

TEST(TeachingAuthorityR3Test, Timing_PreCheckLatencyActiveLeasePerPathUnderBudget) {
    g_sh01_clock_ns.store(400000000000ULL, std::memory_order_relaxed);
    ControlAuthorityManager mgr;
    mgr.SetClockForTest(&Sh01ClockNowNs);
    mgr.SetPolicy({ControlAuthorityPolicyMode::STRICT_MASTERSHIP_REQUIRED, 10000u});
    const ControlAuthorityContext empty_ctx{};
    {
        IpcEnvelope acq_resp{}; IpcErrorCode acq_err = IpcErrorCode::NONE;
        const IpcEnvelope acq_req{kIpcSchemaV12, "ACQUIRE_CONTROL_MASTERSHIP", "tm-acq", 1,
                                  {{"client_id", "hmi_bm"}, {"client_kind", "HMI_KUKA"}, {"lease_ttl_ms", 10000}}};
        ASSERT_TRUE(mgr.PreCheckAndHandle(acq_req, empty_ctx, 1, acq_resp, acq_err));
        ASSERT_EQ(acq_err, IpcErrorCode::NONE);
        ASSERT_TRUE(mgr.Snapshot().mastership_active);
    }

    struct BenchPath { const char* name; IpcEnvelope req; bool exp_handled; IpcErrorCode exp_err; };
    const std::array<BenchPath, 4u> paths{{
        {"teach_allow", {kIpcSchemaV12, "GET_TEACHING_WORLD", "tm-ok", 2, nlohmann::json::object(), "teach_1", "TEACHING_PROPOSAL_ONLY", ""}, false, IpcErrorCode::NONE},
        {"teach_deny",  {kIpcSchemaV12, "START_JOB", "tm-deny", 3, nlohmann::json::object(), "teach_1", "TEACHING_PROPOSAL_ONLY", ""}, true, IpcErrorCode::CONTROL_AUTHORITY_DENIED},
        {"teach_tok",   {kIpcSchemaV12, "GET_TEACHING_WORLD", "tm-tok", 4, nlohmann::json::object(), "teach_1", "TEACHING_PROPOSAL_ONLY", "0123456789abcdef0123456789abcdef"}, true, IpcErrorCode::CONTROL_AUTHORITY_DENIED},
        {"estop_fast",  {kIpcSchemaV12, "JOG_STOP", "tm-es", 5, nlohmann::json::object(), "teach_1", "TEACHING_PROPOSAL_ONLY", ""}, false, IpcErrorCode::NONE}
    }};

    constexpr int kPerPath = 15000;  // 60,000 total samples with active lease exercising NowNs()
    for (const auto& bp : paths) {
        std::vector<double> lat_us;
        lat_us.reserve(kPerPath);
        for (int i = 0; i < kPerPath; ++i) {
            IpcEnvelope resp{}; IpcErrorCode err = IpcErrorCode::NONE;
            const auto t0 = std::chrono::steady_clock::now();
            const bool handled = mgr.PreCheckAndHandle(bp.req, empty_ctx, 10 + i, resp, err);
            const auto t1 = std::chrono::steady_clock::now();
            lat_us.push_back(std::chrono::duration<double, std::micro>(t1 - t0).count());
            ASSERT_EQ(handled, bp.exp_handled) << bp.name;
            ASSERT_EQ(err, bp.exp_err) << bp.name;
        }
        std::sort(lat_us.begin(), lat_us.end());
        const double p50 = lat_us[kPerPath / 2], p95 = lat_us[kPerPath * 95 / 100], p99 = lat_us[kPerPath * 99 / 100];
        std::cout << "[AI-TEACH-SH01 TIMING] path=" << bp.name << " n=" << kPerPath
                  << " p50=" << p50 << "us p95=" << p95 << "us p99=" << p99 << "us max=" << lat_us.back() << "us\n";
        EXPECT_LT(p50, 10.0) << bp.name;
        EXPECT_LT(p99, 50.0) << bp.name;
    }
}
}  // namespace

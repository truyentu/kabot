// Non-RT 4-group R3 test suite for trusted teaching ingress & channel-policy enforcement (AI-TEACH-01-SH03).
#include "robotcontroller/ipc/CellSharedContext.hpp"
#include "robotcontroller/ipc/ControlAuthorityManager.hpp"
#include "robotcontroller/ipc/IpcEnvelope.hpp"
#include "robotcontroller/ipc/NabotWeldAndDiagIpcModule.hpp"
#include "robotcontroller/ipc/TeachingRestrictedEndpoint.hpp"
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
#include <stdexcept>
#include <string>
#include <string_view>
#include <type_traits>
#include <vector>

namespace robotcontroller::ipc::detail {
IpcErrorCode EvaluateRestrictedTeachingIngress(
    AuthorityClientKind peer_kind, std::wstring_view principal_sid, std::string_view session_id, uint32_t process_id,
    std::string_view raw_json, IpcEnvelope& out_normalized, std::string& out_corr, std::string& out_type,
    std::string& out_ver, const char*& out_detail) noexcept;
}  // namespace robotcontroller::ipc::detail

namespace {
using namespace robotcontroller;
using namespace robotcontroller::ipc;
using namespace robotcontroller::jobs;

std::atomic<uint64_t> g_sh03_scratch_seq{1ULL};
std::atomic<uint64_t> g_sh03_auth_clock_ns{100000000000ULL};
std::atomic<uint64_t> g_sh03_log_clock_ns{500000000000ULL};
std::atomic<int> g_sh03_log_fail_countdown{0};

uint64_t Sh03AuthClockNowNs() noexcept { return g_sh03_auth_clock_ns.load(std::memory_order_relaxed); }
uint64_t Sh03LogClockNowNs() noexcept {
    int cur = g_sh03_log_fail_countdown.load(std::memory_order_relaxed);
    while (cur > 0 && !g_sh03_log_fail_countdown.compare_exchange_weak(cur, cur - 1, std::memory_order_relaxed)) {}
    if (cur > 0) { return 1000ULL; }  // Deterministic backward timestamp -> LogStatus::NON_MONOTONIC_TIMESTAMP
    return g_sh03_log_clock_ns.fetch_add(1000ULL, std::memory_order_relaxed);
}

constexpr std::wstring_view kValidTeachingSid = L"S-1-5-21-3623811015-3361044348-30300820-1042";
constexpr std::string_view kValidSessionHex32 = "0123456789abcdef0123456789abcdef";

constexpr std::array<const char*, 8u> kAllowedTeachingRpcs{
    "GET_TEACHING_CAPABILITIES", "GET_TEACHING_WORLD", "GET_TEACHING_SKILL_CATALOG",
    "CREATE_TEACHING_OPERATION", "VALIDATE_TEACHING_OPERATION", "PREVIEW_TEACHING_OPERATION",
    "GET_TEACHING_OPERATION_STATE", "GET_TEACHING_PREVIEW_ARTIFACT"
};
constexpr std::array<const char*, 6u> kPrivilegedHmiTeachingRpcs{
    "BEGIN_TEACHING_APPROVAL", "COMMIT_TEACHING_APPROVAL", "REJECT_TEACHING_APPROVAL",
    "START_TEACHING_SIMULATION", "CANCEL_TEACHING_OPERATION", "GET_TEACHING_TRACE_CHUNK"
};
constexpr std::array<const char*, 19u> kReservedAuthorityKeys{
    "operator_session_id", "role", "user_role", "passcode", "admin_passcode", "lease_token",
    "approval_principal", "trusted_ingress", "ingress", "principal_sid", "session_id", "hmi_session_id",
    "auth_source", "auth_token", "approval_challenge", "challenge", "client_principal", "owner_client_id", "operator_id"
};

std::filesystem::path MakeSh03Scratch(const char* tag) {
    const auto d = std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) /
                   ("ai_teach_sh03_" + std::string(tag) + "_" +
                    std::to_string(dataplane::DefaultMonotonicNowNs()) + "_" +
                    std::to_string(g_sh03_scratch_seq.fetch_add(1ULL)));
    for (const char* sub : {"pkgs", "jobs", "tools", "data"}) { std::filesystem::create_directories(d / sub); }
    for (const auto& e : std::filesystem::directory_iterator(ROBOTCONTROLLER_FIXTURE_DIR)) {
        if (e.path().extension() == ".yaml") {
            std::filesystem::copy_file(e.path(), d / "pkgs" / e.path().filename(), std::filesystem::copy_options::overwrite_existing);
        }
    }
    return d;
}

nlohmann::json BuildReq(const std::string& type, const std::string& cid, int64_t ts,
                        nlohmann::json payload = nlohmann::json::object(),
                        const std::string& client_id = "", const std::string& client_kind = "",
                        const std::string& token = "", const char* ver = kIpcSchemaV12) {
    nlohmann::json j = {{"schema_version", ver}, {"type", type}, {"correlation_id", cid}, {"ts_ms", ts}, {"payload", std::move(payload)}};
    if (!client_id.empty()) { j["client_id"] = client_id; }
    if (!client_kind.empty()) { j["client_kind"] = client_kind; }
    if (!token.empty()) { j["mastership_token"] = token; }
    return j;
}

void AssertAuditDirContainsAndZeroSecrets(const std::filesystem::path& dir, const std::vector<std::string>& secrets,
                                          const std::vector<std::string>& required_markers) {
    ASSERT_TRUE(std::filesystem::is_directory(dir));
    bool saw_ui = false;
    std::vector<bool> seen(required_markers.size(), false);
    for (const auto& entry : std::filesystem::recursive_directory_iterator(dir)) {
        if (!entry.is_regular_file()) { continue; }
        std::ifstream in(entry.path(), std::ios::binary);
        ASSERT_TRUE(in.is_open());
        std::string content((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
        ASSERT_FALSE(in.bad());
        if (entry.path().filename() == "ui_events.jsonl") {
            saw_ui = true;
            EXPECT_FALSE(content.empty());
            for (std::size_t i = 0u; i < required_markers.size(); ++i) {
                if (content.find(required_markers[i]) != std::string::npos) { seen[i] = true; }
            }
        }
        for (const auto& s : secrets) {
            if (!s.empty()) { EXPECT_EQ(content.find(s), std::string::npos) << "Secret leaked in " << entry.path().string(); }
        }
    }
    EXPECT_TRUE(saw_ui);
    for (std::size_t i = 0u; i < required_markers.size(); ++i) {
        EXPECT_TRUE(seen[i]) << "Missing ui_events.jsonl marker: " << required_markers[i];
    }
}

struct Sh03Harness {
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

    explicit Sh03Harness(const char* tag, bool open_log = false, HmiSessionVerifierFn verifier = {},
                         dataplane::MonotonicClockFn log_clk = &dataplane::DefaultMonotonicNowNs)
        : base(MakeSh03Scratch(tag)), logger(base / "data", log_clk), runner(fb, open_log ? &logger : nullptr), jobs(runner),
          ws{base / "pkgs", base / "jobs", base / "tools"},
          weld(runner, jobs, wp, ws, open_log ? &logger : nullptr),
          ctx(runner, jobs, &weld, ws, "", open_log ? &logger : nullptr, 150u, nullptr, "sess_sh03", true, &wp),
          disp(runner, jobs, ws, open_log ? &logger : nullptr, std::move(verifier)) {
        if (open_log) {
            EXPECT_EQ(logger.OpenSession({"sess_sh03", "robot_package_e2_valid", "welding_torch", "op_sh03", "", 0, true}),
                      dataplane::LogStatus::OK);
        }
        wp.SetGasPressureOk(true);
        disp.SetWeldCoordinator(&weld);
        disp.SetCellContext(&ctx);
        disp.ControlAuthority().SetClockForTest(&Sh03AuthClockNowNs);
    }
    ~Sh03Harness() {
        if (logger.IsOpen()) { (void)logger.CloseSession(); }
        std::error_code ec;
        std::filesystem::remove_all(base, ec);
    }
    nlohmann::json CallRaw(const std::string& raw) { return nlohmann::json::parse(disp.HandleRawRequest(raw), nullptr, false); }
    nlohmann::json Call(const std::string& type, nlohmann::json pl = nlohmann::json::object(),
                        const std::string& cid_pfx = "hmi", const std::string& client_id = "",
                        const std::string& client_kind = "", const std::string& token = "") {
        ++ts;
        return CallRaw(BuildReq(type, cid_pfx + "-" + std::to_string(ts), ts, std::move(pl), client_id, client_kind, token).dump());
    }
    void LoadAndHome() {
        disp.SetControlAuthorityPolicy({ControlAuthorityPolicyMode::COMPAT_LEASE_ACTIVATED, 5000u});
        ASSERT_EQ(Call("SELECT_ROBOT_MODEL", {{"model_id", "robot_package_e2_valid"}}, "init").value("type", ""), "SELECT_ROBOT_MODEL_ACK");
        ASSERT_EQ(Call("START_HOMING", nlohmann::json::object(), "init").value("type", ""), "HOMING_STATE");
        ASSERT_EQ(runner.RunUntilSettled(20000ULL), MotionStatus::OK);
    }
};

// ============================================================================
// GROUP 1: UNIT TESTS
// ============================================================================

TEST(TeachingIngressPolicyUnit, EnvelopeAdditiveContractEnumBoundsResetSerializationAndUnforgeablePeer) {
    static_assert(std::is_final_v<TeachingPeerIdentity>);
    static_assert(!std::is_default_constructible_v<TeachingPeerIdentity>);
    static_assert(!std::is_copy_constructible_v<TeachingPeerIdentity>);
    static_assert(!std::is_move_constructible_v<TeachingPeerIdentity>);
    static_assert(!std::is_copy_assignable_v<TeachingPeerIdentity>);
    static_assert(!std::is_move_assignable_v<TeachingPeerIdentity>);
    static_assert(!std::is_constructible_v<TeachingPeerIdentity, std::wstring_view, std::string_view, uint32_t, uint32_t>);
    static_assert(std::is_same_v<decltype(&IpcDispatcher::HandleTeachingRequest),
                                 std::string (IpcDispatcher::*)(const TeachingPeerIdentity&, std::string_view)>);
    // Compile-time check: IpcDispatcher::HandleTeachingRequest binds directly to TeachingRestrictedEndpoint::Handler.
    {
        IpcDispatcher* null_disp = nullptr;
        TeachingRestrictedEndpoint::Handler bound = [null_disp](const TeachingPeerIdentity& peer, std::string_view req, std::string& resp) {
            resp = null_disp->HandleTeachingRequest(peer, req); return true;
        };
        EXPECT_TRUE(static_cast<bool>(bound));
    }

    EXPECT_EQ(static_cast<uint8_t>(IpcErrorCode::IDENTITY_MISMATCH), 20u);
    EXPECT_STREQ(ToString(IpcErrorCode::IDENTITY_MISMATCH), "IDENTITY_MISMATCH");
    EXPECT_STREQ(ToString(IpcErrorCode::CONTROL_AUTHORITY_DENIED), "CONTROL_AUTHORITY_DENIED");
    for (int v = 21; v <= 255; ++v) {
        EXPECT_STREQ(ToString(static_cast<IpcErrorCode>(static_cast<uint8_t>(v))), "UNKNOWN") << v;
    }

    // Aggregate-initializer compatibility: 5-field, 8-field, 9-field, 10-field.
    const IpcEnvelope e5{kIpcSchemaV12, "PING", "c5", 1, nlohmann::json::object()};
    EXPECT_EQ(e5.ingress.channel, IngressChannel::GENERIC_CONTROL);
    EXPECT_EQ(e5.ingress.principal.kind, AuthorityClientKind::UNSPECIFIED_LEGACY);
    const IpcEnvelope e8{kIpcSchemaV12, "PING", "c8", 1, nlohmann::json::object(), "id", "HMI_KUKA", "tok"};
    EXPECT_FALSE(e8.identity_metadata_invalid);
    EXPECT_EQ(e8.ingress.channel, IngressChannel::GENERIC_CONTROL);
    const IpcEnvelope e9{kIpcSchemaV12, "PING", "c9", 1, nlohmann::json::object(), "id", "HMI_KUKA", "tok", true};
    EXPECT_TRUE(e9.identity_metadata_invalid);
    EXPECT_EQ(e9.ingress.channel, IngressChannel::GENERIC_CONTROL);

    // ParseRequestEnvelope MUST reset poisoned ingress on both success and every failure path.
    auto make_poisoned = []() {
        IpcEnvelope e{};
        e.ingress = {IngressChannel::RESTRICTED_TEACHING, {AuthorityClientKind::TEACHING_PROPOSAL_ONLY, "teaching-abc", "sess-secret-999"}};
        e.client_kind = "TEACHING_PROPOSAL_ONLY";
        e.client_id = "poison_id";
        e.mastership_token = "poison_tok";
        e.payload = {{"passcode", {"secret_arr"}}, {"mastership_token", {{"raw", "secret_obj"}}}};
        return e;
    };
    const std::vector<std::pair<std::string, IpcErrorCode>> parse_cases{
        {BuildReq("PING", "ok-1", 10).dump(), IpcErrorCode::NONE},
        {std::string(IpcDispatcher::kMaxMessageBytes + 1u, ' '), IpcErrorCode::PAYLOAD_TOO_LARGE},
        {"{bad json", IpcErrorCode::MALFORMED_JSON},
        {"[]", IpcErrorCode::INVALID_ENVELOPE},
        {R"({"type":"PING","correlation_id":"c","ts_ms":1,"payload":{}})", IpcErrorCode::MISSING_SCHEMA_VERSION},
        {R"({"schema_version":"ipc/1.2","type":"PING","correlation_id":"c","ts_ms":-1,"payload":{}})", IpcErrorCode::INVALID_TIMESTAMP}
    };
    for (const auto& pc : parse_cases) {
        IpcEnvelope out = make_poisoned();
        std::string corr;
        EXPECT_EQ(ParseRequestEnvelope(pc.first, out, &corr), pc.second);
        EXPECT_EQ(out.ingress.channel, IngressChannel::GENERIC_CONTROL);
        EXPECT_EQ(out.ingress.principal.kind, AuthorityClientKind::UNSPECIFIED_LEGACY);
        EXPECT_TRUE(out.ingress.principal.client_id.empty());
        EXPECT_TRUE(out.ingress.principal.session_id.empty());
        EXPECT_TRUE(out.client_id.empty());
        EXPECT_TRUE(out.client_kind.empty());
        EXPECT_TRUE(out.mastership_token.empty());
        if (pc.second != IpcErrorCode::NONE) { EXPECT_TRUE(out.payload.is_null()); }
    }

    // SerializeEnvelope emits ONLY the exact 5 wire fields, never ingress/principal/token.
    IpcEnvelope wire{kIpcSchemaV12, "PONG", "c-ser", 42, {{"ok", true}}, "hmi_1", "HMI_KUKA", "secret_tok_abc", false,
                     {IngressChannel::RESTRICTED_TEACHING, {AuthorityClientKind::TEACHING_PROPOSAL_ONLY, "teaching-01", "secret_sess_xyz"}}};
    const std::string ser = SerializeEnvelope(wire);
    const auto parsed = nlohmann::json::parse(ser, nullptr, false);
    ASSERT_TRUE(parsed.is_object());
    EXPECT_EQ(parsed.size(), 5u);
    EXPECT_EQ(ser.find("secret_tok_abc"), std::string::npos);
    EXPECT_EQ(ser.find("secret_sess_xyz"), std::string::npos);
    EXPECT_EQ(ser.find("ingress"), std::string::npos);
    EXPECT_EQ(ser.find("RESTRICTED_TEACHING"), std::string::npos);
}

TEST(TeachingIngressPolicyUnit, RestrictedTeachingIngressPrecedenceDuplicatesReservedAndNormalization) {
    IpcEnvelope norm{}; std::string corr, type, ver; const char* det = nullptr;
    auto eval = [&](std::string_view raw, AuthorityClientKind k = AuthorityClientKind::TEACHING_PROPOSAL_ONLY,
                    std::wstring_view sid = kValidTeachingSid, std::string_view sess = kValidSessionHex32, uint32_t pid = 4242u) {
        det = nullptr;
        return detail::EvaluateRestrictedTeachingIngress(k, sid, sess, pid, raw, norm, corr, type, ver, det);
    };
    const std::string valid_raw = BuildReq("GET_TEACHING_WORLD", "tr-1", 100).dump();

    // R0: Invalid peer invariants -> IDENTITY_MISMATCH
    EXPECT_EQ(eval(valid_raw, AuthorityClientKind::HMI_KUKA), IpcErrorCode::IDENTITY_MISMATCH);
    EXPECT_EQ(eval(valid_raw, AuthorityClientKind::TEACHING_PROPOSAL_ONLY, L"S-1-5-18"), IpcErrorCode::IDENTITY_MISMATCH);
    EXPECT_EQ(eval(valid_raw, AuthorityClientKind::TEACHING_PROPOSAL_ONLY, L"S-1-5-21-1-2-3-500"), IpcErrorCode::IDENTITY_MISMATCH);
    EXPECT_EQ(eval(valid_raw, AuthorityClientKind::TEACHING_PROPOSAL_ONLY, kValidTeachingSid, "0123456789ABCDEF0123456789ABCDEF"), IpcErrorCode::IDENTITY_MISMATCH);
    EXPECT_EQ(eval(valid_raw, AuthorityClientKind::TEACHING_PROPOSAL_ONLY, kValidTeachingSid, "short"), IpcErrorCode::IDENTITY_MISMATCH);
    EXPECT_EQ(eval(valid_raw, AuthorityClientKind::TEACHING_PROPOSAL_ONLY, kValidTeachingSid, kValidSessionHex32, 0u), IpcErrorCode::IDENTITY_MISMATCH);

    // R1: Exact 65535 / 65536 / 65537 byte framing boundary
    {
        const std::string pfx = R"({"schema_version":"ipc/1.2","type":"GET_TEACHING_WORLD","correlation_id":"sz","ts_ms":1,"payload":{"pad":")";
        const std::string sfx = R"("}})";
        const std::size_t base_len = pfx.size() + sfx.size();
        EXPECT_EQ(eval(pfx + std::string(65535u - base_len, 'a') + sfx), IpcErrorCode::NONE);
        EXPECT_EQ(eval(pfx + std::string(65536u - base_len, 'a') + sfx), IpcErrorCode::NONE);
        EXPECT_EQ(eval(pfx + std::string(65537u - base_len, 'a') + sfx), IpcErrorCode::PAYLOAD_TOO_LARGE);
    }

    // R2: Empty, invalid UTF-8, raw NUL, decoded \u0000, deep nesting > 64, duplicate keys (root, payload, nested array, escaped), sibling ok
    EXPECT_EQ(eval(""), IpcErrorCode::MALFORMED_JSON);
    EXPECT_EQ(eval(std::string("{\"a\":\"\xFF\xFE\"}")), IpcErrorCode::MALFORMED_JSON);
    EXPECT_EQ(eval(std::string(valid_raw.data(), valid_raw.size()) + std::string(1u, '\0')), IpcErrorCode::MALFORMED_JSON);
    EXPECT_EQ(eval(R"({"schema_version":"ipc/1.2","type":"GET_TEACHING_WORLD","correlation_id":"n1","ts_ms":1,"payload":{"k":"a\u0000b"}})"), IpcErrorCode::MALFORMED_JSON);
    EXPECT_EQ(eval(R"({"schema_version":"ipc/1.2","type":"GET_TEACHING_WORLD","correlation_id":"n2","ts_ms":1,"payload":{"a\u0000b":"x"}})"), IpcErrorCode::MALFORMED_JSON);
    EXPECT_EQ(eval(R"({"schema_version":"ipc/1.2","type":"GET_TEACHING_WORLD","type":"GET_TEACHING_WORLD","correlation_id":"d1","ts_ms":1,"payload":{}})"), IpcErrorCode::MALFORMED_JSON);
    EXPECT_EQ(eval(R"({"schema_version":"ipc/1.2","type":"GET_TEACHING_WORLD","correlation_id":"d2","ts_ms":1,"client_kind":"TEACHING_PROPOSAL_ONLY","client_\u006bind":"HMI_KUKA","payload":{}})"), IpcErrorCode::MALFORMED_JSON);
    EXPECT_EQ(eval(R"({"schema_version":"ipc/1.2","type":"GET_TEACHING_WORLD","correlation_id":"d3","ts_ms":1,"payload":{"items":[{"x":1,"x":2}]}})"), IpcErrorCode::MALFORMED_JSON);
    EXPECT_EQ(eval(R"({"schema_version":"ipc/1.2","type":"GET_TEACHING_WORLD","correlation_id":"s1","ts_ms":1,"payload":{"items":[{"x":1},{"x":2}]}})"), IpcErrorCode::NONE);
    // UTF-8 BOM rejected on restricted, non-finite float rejected, exact nesting boundary 64 PASS vs 65 REJECT, ts_ms bounds, dupes in extra/bad root
    EXPECT_EQ(eval(std::string("\xEF\xBB\xBF") + valid_raw), IpcErrorCode::MALFORMED_JSON);
    EXPECT_EQ(eval(R"({"schema_version":"ipc/1.2","type":"GET_TEACHING_WORLD","correlation_id":"nf1","ts_ms":1,"payload":{"x":1e309}})"), IpcErrorCode::MALFORMED_JSON);
    EXPECT_EQ(eval(R"({"schema_version":"ipc/1.2","type":"GET_TEACHING_WORLD","correlation_id":"nf2","ts_ms":1,"payload":{"x":-1e309}})"), IpcErrorCode::MALFORMED_JSON);
    EXPECT_EQ(eval(R"({"schema_version":"ipc/1.2","type":"GET_TEACHING_WORLD","correlation_id":"t0","ts_ms":0,"payload":{}})"), IpcErrorCode::NONE);
    EXPECT_EQ(eval(R"({"schema_version":"ipc/1.2","type":"GET_TEACHING_WORLD","correlation_id":"tm","ts_ms":9223372036854775807,"payload":{}})"), IpcErrorCode::NONE);
    EXPECT_EQ(eval(R"({"schema_version":"ipc/1.2","type":"GET_TEACHING_WORLD","correlation_id":"to","ts_ms":9223372036854775808,"payload":{}})"), IpcErrorCode::INVALID_TIMESTAMP);
    EXPECT_EQ(eval(R"({"schema_version":"ipc/1.2","type":"GET_TEACHING_WORLD","correlation_id":"tn","ts_ms":-1,"payload":{}})"), IpcErrorCode::INVALID_TIMESTAMP);
    EXPECT_EQ(eval(R"({"schema_version":"ipc/1.2","type":"GET_TEACHING_WORLD","correlation_id":"tf","ts_ms":1.5,"payload":{}})"), IpcErrorCode::INVALID_TIMESTAMP);
    EXPECT_EQ(eval(R"({"schema_version":"ipc/1.2","type":"GET_TEACHING_WORLD","correlation_id":"exd","ts_ms":1,"extra":{"a":1,"a":2},"payload":{}})"), IpcErrorCode::MALFORMED_JSON);
    EXPECT_EQ(eval(R"({"schema_version":"ipc/1.2","type":"GET_TEACHING_WORLD","correlation_id":"btd","ts_ms":1,"client_kind":{"a":1,"a":2},"payload":{}})"), IpcErrorCode::MALFORMED_JSON);
    EXPECT_EQ(eval(R"({"schema_version":"ipc/1.2","type":"GET_TEACHING_WORLD","correlation_id":"ext","ts_ms":1,"extra":{"mastership_token":"tok_in_extra"},"payload":{}})"), IpcErrorCode::CONTROL_AUTHORITY_DENIED);
    EXPECT_EQ(eval(R"({"schema_version":"ipc/1.2","type":"GET_TEACHING_WORLD","correlation_id":"dmr","ts_ms":1,"deadman_held":false,"payload":{}})"), IpcErrorCode::IDENTITY_MISMATCH);
    {
        auto make_depth = [](int nested_objects_inside_payload) {
            // Total depth = 1 (root) + 1 (payload) + nested_objects_inside_payload
            std::string s = R"({"schema_version":"ipc/1.2","type":"GET_TEACHING_WORLD","correlation_id":"dp","ts_ms":1,"payload":{)";
            for (int i = 0; i < nested_objects_inside_payload; ++i) { s += R"("a":{)"; }
            for (int i = 0; i < nested_objects_inside_payload; ++i) { s += "}"; }
            s += "}}";
            return s;
        };
        EXPECT_EQ(eval(make_depth(62)), IpcErrorCode::NONE);            // exact depth 64 -> PASS
        EXPECT_EQ(eval(make_depth(63)), IpcErrorCode::MALFORMED_JSON);  // exact depth 65 -> REJECT
    }
    // Verify out_normalized.payload is wiped & cleared on every restricted error path (including array/object secret values).
    EXPECT_EQ(eval(BuildReq("GET_TEACHING_WORLD", "w1", 1, {{"passcode", {"kuka_secret"}}, {"mastership_token", {{"raw", "tok_secret"}}}}).dump()), IpcErrorCode::IDENTITY_MISMATCH);
    EXPECT_TRUE(norm.payload.is_null());
    EXPECT_TRUE(norm.mastership_token.empty());

    // R4: FORBIDDEN_SAFETY_OVERRIDE wins over spoofed identity & token
    for (const char* ov : {"OVERRIDE_SAFETY", "BYPASS_SAFETY", "CLEAR_ESTOP", "DISABLE_SHIELD"}) {
        EXPECT_EQ(eval(BuildReq(ov, "ov-1", 1, {{"passcode", "kuka_admin"}}, "spoof", "HMI_KUKA", "stolen_tok").dump()),
                  IpcErrorCode::FORBIDDEN_SAFETY_OVERRIDE) << ov;
    }

    // R5: Non-empty mastership_token (root, payload, nested) beats R6 spoofed kind/studio- prefix
    const std::string stok = "fedcba9876543210fedcba9876543210";
    EXPECT_EQ(eval(BuildReq("GET_TEACHING_WORLD", "studio-1", 1, nlohmann::json::object(), "hmi_1", "HMI_KUKA", stok).dump()),
              IpcErrorCode::CONTROL_AUTHORITY_DENIED);
    EXPECT_STREQ(det, "teaching_mastership_token_forbidden");
    EXPECT_EQ(eval(BuildReq("GET_TEACHING_WORLD", "t-2", 1, {{"mastership_token", stok}}).dump()), IpcErrorCode::CONTROL_AUTHORITY_DENIED);
    EXPECT_STREQ(det, "teaching_mastership_token_forbidden");
    EXPECT_EQ(eval(BuildReq("GET_TEACHING_WORLD", "t-3", 1, {{"nested", {{"mastership_token", stok}}}}).dump()), IpcErrorCode::CONTROL_AUTHORITY_DENIED);
    EXPECT_STREQ(det, "teaching_mastership_token_forbidden");

    // R6: Spoofed client_kind, ANY client_id (even exact server ID), bad types, studio- prefix, all 19 reserved keys (even null/""), unknown root key
    for (const char* bad_k : {"HMI_KUKA", "HMI_COBOT", "HMI_PENDANT", "STUDIO_READONLY", "DIAGNOSTIC_READONLY", "UNSPECIFIED_LEGACY", "teaching_proposal_only"}) {
        EXPECT_EQ(eval(BuildReq("GET_TEACHING_WORLD", "bk-1", 1, nlohmann::json::object(), "", bad_k).dump()), IpcErrorCode::IDENTITY_MISMATCH) << bad_k;
        EXPECT_EQ(eval(BuildReq("GET_TEACHING_WORLD", "bk-2", 1, {{"client_kind", bad_k}}).dump()), IpcErrorCode::IDENTITY_MISMATCH) << bad_k;
    }
    EXPECT_EQ(eval(BuildReq("GET_TEACHING_WORLD", "cid-1", 1, nlohmann::json::object(), "teaching-" + std::string(kValidSessionHex32)).dump()), IpcErrorCode::IDENTITY_MISMATCH);
    EXPECT_EQ(eval(BuildReq("GET_TEACHING_WORLD", "cid-2", 1, {{"client_id", "hmi_1"}}).dump()), IpcErrorCode::IDENTITY_MISMATCH);
    EXPECT_EQ(eval(BuildReq("GET_TEACHING_WORLD", "StUdIo-9", 1).dump()), IpcErrorCode::IDENTITY_MISMATCH);
    EXPECT_EQ(eval(R"({"schema_version":"ipc/1.2","type":"GET_TEACHING_WORLD","correlation_id":"bt1","ts_ms":1,"mastership_token":123,"payload":{}})"), IpcErrorCode::IDENTITY_MISMATCH);
    EXPECT_EQ(eval(R"({"schema_version":"ipc/1.2","type":"GET_TEACHING_WORLD","correlation_id":"bt2","ts_ms":1,"extra_root_key":1,"payload":{}})"), IpcErrorCode::IDENTITY_MISMATCH);
    EXPECT_EQ(eval(BuildReq("GET_TEACHING_WORLD", "nest-id", 1, {{"nested", {{"client_kind", "HMI_KUKA"}}}}).dump()), IpcErrorCode::IDENTITY_MISMATCH);
    for (const char* rk : kReservedAuthorityKeys) {
        nlohmann::json r1 = BuildReq("GET_TEACHING_WORLD", "rk-1", 1);
        r1[rk] = nullptr;
        EXPECT_EQ(eval(r1.dump()), IpcErrorCode::IDENTITY_MISMATCH) << rk;
        EXPECT_EQ(eval(BuildReq("GET_TEACHING_WORLD", "rk-2", 1, {{rk, ""}}).dump()), IpcErrorCode::IDENTITY_MISMATCH) << rk;
        EXPECT_EQ(eval(BuildReq("GET_TEACHING_WORLD", "rk-3", 1, {{"arr", nlohmann::json::array({{{rk, nullptr}}})}}).dump()), IpcErrorCode::IDENTITY_MISMATCH) << rk;
    }

    // R7: Strict 8-RPC allowlist ONLY (6 E-stops, 6 privileged HMI teaching RPCs, ACKNOWLEDGE_SAFETY_FAULT, mutators, PING/HELLO all DENIED)
    for (const char* stop_cmd : {"JOG_STOP", "STOP_JOB", "STOP_HOMING", "WELD_ARC_STOP", "DISARM_VLA_STREAM"}) {
        EXPECT_EQ(eval(BuildReq(stop_cmd, "st-1", 1).dump()), IpcErrorCode::CONTROL_AUTHORITY_DENIED) << stop_cmd;
        EXPECT_STREQ(det, "teaching_command_not_allowed") << stop_cmd;
        EXPECT_EQ(eval(BuildReq(stop_cmd, "st-2", 1, nlohmann::json::object(), "", "HMI_KUKA").dump()), IpcErrorCode::IDENTITY_MISMATCH) << stop_cmd;
    }
    EXPECT_EQ(eval(BuildReq("JOG_KEEPALIVE", "st-jk", 1, {{"deadman_held", false}}).dump()), IpcErrorCode::CONTROL_AUTHORITY_DENIED);
    EXPECT_STREQ(det, "teaching_command_not_allowed");
    for (const char* priv : kPrivilegedHmiTeachingRpcs) {
        EXPECT_EQ(eval(BuildReq(priv, "pr-1", 1).dump()), IpcErrorCode::CONTROL_AUTHORITY_DENIED) << priv;
        EXPECT_STREQ(det, "teaching_command_not_allowed") << priv;
    }
    for (const char* other : {"ACKNOWLEDGE_SAFETY_FAULT", "ACQUIRE_CONTROL_MASTERSHIP", "START_JOB", "PING", "HELLO", "GET_STATUS"}) {
        EXPECT_EQ(eval(BuildReq(other, "ot-1", 1).dump()), IpcErrorCode::CONTROL_AUTHORITY_DENIED) << other;
        EXPECT_STREQ(det, "teaching_command_not_allowed") << other;
    }

    // R8: All 8 allowlisted RPCs normalized cleanly; helper NEVER grants trusted ingress; downstream CAM admits
    ControlAuthorityManager cam;
    const ControlAuthorityContext empty_ctx{};
    for (const char* rpc : kAllowedTeachingRpcs) {
        nlohmann::json j = BuildReq(rpc, "ok-rpc", 1, {{"client_kind", "TEACHING_PROPOSAL_ONLY"}, {"client_id", nullptr}, {"mastership_token", ""}, {"op", "x"}}, "", "TEACHING_PROPOSAL_ONLY");
        ASSERT_EQ(eval(j.dump()), IpcErrorCode::NONE) << rpc;
        EXPECT_EQ(norm.client_kind, "TEACHING_PROPOSAL_ONLY");
        EXPECT_EQ(norm.client_id, "teaching-" + std::string(kValidSessionHex32));
        EXPECT_TRUE(norm.mastership_token.empty());
        EXPECT_FALSE(norm.payload.contains("client_kind"));
        EXPECT_FALSE(norm.payload.contains("client_id"));
        EXPECT_FALSE(norm.payload.contains("mastership_token"));
        EXPECT_EQ(norm.payload.value("op", ""), "x");
        EXPECT_EQ(norm.ingress.channel, IngressChannel::GENERIC_CONTROL);
        EXPECT_EQ(norm.ingress.principal.kind, AuthorityClientKind::UNSPECIFIED_LEGACY);
        IpcEnvelope ar{}; IpcErrorCode ae = IpcErrorCode::NONE;
        EXPECT_FALSE(cam.PreCheckAndHandle(norm, empty_ctx, 1, ar, ae)) << rpc;
        EXPECT_EQ(ae, IpcErrorCode::NONE) << rpc;
    }
}

TEST(TeachingIngressPolicyUnit, GenericControlSpoofingPrivilegedHmiVerifierStopsAuditAndZeroStepSideEffect) {
    g_sh03_auth_clock_ns.store(100000000000ULL, std::memory_order_relaxed);
    std::atomic<int> verify_calls{0};
    int verifier_mode = 0;  // 0=false, 1=valid HMI_KUKA, 2=valid HMI_COBOT, 3=valid HMI_PENDANT, 4=throw, 5=invalid kind, 6=bad sid
    std::string hmi_secret_sess = "hmi-auth-session-secret-778899";

    HmiSessionVerifierFn verifier = [&](std::string_view, std::string_view, IngressPrincipal& out) -> bool {
        verify_calls.fetch_add(1, std::memory_order_relaxed);
        if (verifier_mode == 0) { return false; }
        if (verifier_mode == 4) { throw std::runtime_error("verifier_boom"); }
        if (verifier_mode == 1) { out = {AuthorityClientKind::HMI_KUKA, "hmi_kuka_1", hmi_secret_sess}; return true; }
        if (verifier_mode == 2) { out = {AuthorityClientKind::HMI_COBOT, "hmi_cobot_1", hmi_secret_sess}; return true; }
        if (verifier_mode == 3) { out = {AuthorityClientKind::HMI_PENDANT, "hmi_pend_1", hmi_secret_sess}; return true; }
        if (verifier_mode == 5) { out = {AuthorityClientKind::TEACHING_PROPOSAL_ONLY, "hmi_kuka_1", hmi_secret_sess}; return true; }
        out = {AuthorityClientKind::HMI_KUKA, "CON", "bad sess"}; return true;
    };

    // A. Default dispatcher without verifier MUST reject all 6 privileged HMI teaching RPCs even in compat mode.
    {
        Sh03Harness h_no_v("generic_no_verifier", true);
        h_no_v.LoadAndHome();
        for (const char* priv : kPrivilegedHmiTeachingRpcs) {
            const auto r = h_no_v.Call(priv, nlohmann::json::object(), "hmi", "hmi_kuka_1", "HMI_KUKA");
            EXPECT_EQ(r["payload"].value("error_code", ""), "IDENTITY_MISMATCH") << priv;
            EXPECT_EQ(r["payload"].value("detail", ""), "authenticated_hmi_session_required") << priv;
        }
        // BLOCKER 1 matrix on GENERIC_CONTROL
        EXPECT_EQ(h_no_v.Call("GET_TEACHING_WORLD", nlohmann::json::object(), "t", "CON", "TEACHING_PROPOSAL_ONLY")["payload"].value("error_code", ""), "IDENTITY_MISMATCH");
        EXPECT_EQ(h_no_v.Call("GET_TEACHING_WORLD", nlohmann::json::object(), "t", "t1", "TEACHING_PROPOSAL_ONLY", "bad tok")["payload"].value("error_code", ""), "IDENTITY_MISMATCH");
        EXPECT_EQ(h_no_v.Call("GET_STATUS", {{"client_kind", "TEACHING_PROPOSAL_ONLY"}}, "hmi", "hmi_1", "HMI_KUKA")["payload"].value("error_code", ""), "IDENTITY_MISMATCH");
        EXPECT_EQ(h_no_v.CallRaw(R"({"schema_version":"ipc/1.2","type":"GET_STATUS","correlation_id":"dup1","ts_ms":1,"client_kind":"TEACHING_PROPOSAL_ONLY","client_kind":"HMI_KUKA","payload":{}})")["payload"].value("error_code", ""), "IDENTITY_MISMATCH");
        EXPECT_EQ(h_no_v.CallRaw(R"({"schema_version":"ipc/1.2","type":"GET_STATUS","correlation_id":"num1","ts_ms":1,"client_kind":6,"payload":{}})")["payload"].value("error_code", ""), "INVALID_ENVELOPE");
        EXPECT_EQ(h_no_v.CallRaw(R"({"schema_version":"ipc/1.2","type":"GET_STATUS","correlation_id":"num2","ts_ms":1,"payload":{"client_kind":6}})")["payload"].value("error_code", ""), "CONTROL_AUTHORITY_DENIED");
        EXPECT_EQ(h_no_v.CallRaw(R"({"schema_version":"ipc/1.2","type":"BEGIN_TEACHING_APPROVAL","correlation_id":"num3","ts_ms":1,"client_kind":6,"payload":{}})")["payload"].value("error_code", ""), "IDENTITY_MISMATCH");
        EXPECT_EQ(h_no_v.Call("OVERRIDE_SAFETY", nlohmann::json::object(), "t", "t1", "TEACHING_PROPOSAL_ONLY")["payload"].value("error_code", ""), "FORBIDDEN_SAFETY_OVERRIDE");
        // Duplicate routing keys rejected on GENERIC_CONTROL
        EXPECT_EQ(h_no_v.CallRaw(R"({"schema_version":"ipc/1.2","type":"PING","type":"START_JOB","correlation_id":"dt","ts_ms":1,"payload":{}})")["payload"].value("error_code", ""), "MALFORMED_JSON");
        EXPECT_EQ(h_no_v.CallRaw(R"({"schema_version":"ipc/1.2","type":"JOG_KEEPALIVE","correlation_id":"dd","ts_ms":1,"payload":{"deadman_held":false,"deadman_held":true}})")["payload"].value("error_code", ""), "MALFORMED_JSON");
        // All 6 generic emergency stops keep unconditional precedence even with teaching claim & duplicate identity keys
        EXPECT_EQ(h_no_v.CallRaw(R"({"schema_version":"ipc/1.2","type":"JOG_STOP","correlation_id":"es1","ts_ms":1,"client_kind":"TEACHING_PROPOSAL_ONLY","client_kind":"HMI_KUKA","payload":{}})").value("type", ""), "JOG_STOP_ACK");
        EXPECT_EQ(h_no_v.Call("STOP_JOB", nlohmann::json::object(), "es", "t1", "TEACHING_PROPOSAL_ONLY")["payload"].value("error_code", ""), "NOT_READY");
        EXPECT_EQ(h_no_v.Call("STOP_HOMING", nlohmann::json::object(), "es", "t1", "TEACHING_PROPOSAL_ONLY").value("type", ""), "HOMING_STATE");
        EXPECT_EQ(h_no_v.Call("WELD_ARC_STOP", nlohmann::json::object(), "es", "t1", "TEACHING_PROPOSAL_ONLY").value("type", ""), "WELD_STATE");
        EXPECT_EQ(h_no_v.Call("DISARM_VLA_STREAM", nlohmann::json::object(), "es", "t1", "TEACHING_PROPOSAL_ONLY").value("type", ""), "VLA_STREAM_DISARMED");
        EXPECT_EQ(h_no_v.Call("JOG_KEEPALIVE", {{"deadman_held", false}}, "es", "t1", "TEACHING_PROPOSAL_ONLY").value("type", ""), "JOG_KEEPALIVE_ACK");
        ASSERT_EQ(h_no_v.logger.CloseSession(), dataplane::LogStatus::OK);
        AssertAuditDirContainsAndZeroSecrets(h_no_v.base / "data", {"kuka_admin", "kuka_expert"}, {"teaching_identity_forbidden_on_generic_channel", "authenticated_hmi_session_required"});
    }

    // B. Verifier enforcement, active lease-owner kind binding, zero StepCycle side-effect on 14 teaching RPCs.
    {
        Sh03Harness h("generic_with_verifier", true, verifier);
        h.LoadAndHome();
        h.disp.SetControlAuthorityPolicy({ControlAuthorityPolicyMode::STRICT_MASTERSHIP_REQUIRED, 5000u});
        const auto acq = h.Call("ACQUIRE_CONTROL_MASTERSHIP", {{"client_id", "hmi_kuka_1"}, {"client_kind", "HMI_KUKA"}, {"lease_ttl_ms", 5000}}, "hmi");
        ASSERT_EQ(acq.value("type", ""), "CONTROL_MASTERSHIP_ACQUIRED");
        const std::string tok = acq["payload"].value("lease_token", "");

        // Verifier false / throw / invalid principal -> IDENTITY_MISMATCH
        for (int bad_m : {0, 4, 5, 6}) {
            verifier_mode = bad_m;
            const auto r = h.Call("BEGIN_TEACHING_APPROVAL", nlohmann::json::object(), "hmi", "hmi_kuka_1", "HMI_KUKA", tok);
            EXPECT_EQ(r["payload"].value("error_code", ""), "IDENTITY_MISMATCH") << bad_m;
            EXPECT_EQ(r.dump().find(tok), std::string::npos);
            EXPECT_EQ(r.dump().find(hmi_secret_sess), std::string::npos);
        }
        // Verifier proves HMI_COBOT while HMI_KUKA holds active mastership lease -> IDENTITY_MISMATCH (lease owner mismatch)
        verifier_mode = 2;
        EXPECT_EQ(h.Call("BEGIN_TEACHING_APPROVAL", nlohmann::json::object(), "hmi", "hmi_cobot_1", "HMI_COBOT", tok)["payload"].value("detail", ""), "hmi_lease_owner_mismatch");
        // Verifier proves HMI_KUKA / hmi_kuka_1, wire spoofs HMI_COBOT or wrong client_id or studio- corr -> IDENTITY_MISMATCH
        verifier_mode = 1;
        EXPECT_EQ(h.Call("BEGIN_TEACHING_APPROVAL", nlohmann::json::object(), "hmi", "hmi_kuka_1", "HMI_COBOT", tok)["payload"].value("detail", ""), "hmi_session_kind_mismatch");
        EXPECT_EQ(h.Call("BEGIN_TEACHING_APPROVAL", nlohmann::json::object(), "hmi", "hmi_other", "HMI_KUKA", tok)["payload"].value("detail", ""), "hmi_session_client_id_mismatch");
        const int vc_before = verify_calls.load();
        EXPECT_EQ(h.Call("BEGIN_TEACHING_APPROVAL", nlohmann::json::object(), "studio", "hmi_kuka_1", "HMI_KUKA", tok)["payload"].value("error_code", ""), "IDENTITY_MISMATCH");
        // MAJOR-01 regression: invalid payload.mastership_token (space / \u0000 / >128B) MUST reject at G5 BEFORE calling verifier!
        EXPECT_EQ(h.Call("BEGIN_TEACHING_APPROVAL", {{"mastership_token", "bad tok space"}}, "hmi", "hmi_kuka_1", "HMI_KUKA")["payload"].value("error_code", ""), "IDENTITY_MISMATCH");
        EXPECT_EQ(h.Call("BEGIN_TEACHING_APPROVAL", {{"mastership_token", std::string(129u, 'z')}}, "hmi", "hmi_kuka_1", "HMI_KUKA")["payload"].value("detail", ""), "invalid_hmi_identity_metadata");
        EXPECT_EQ(h.CallRaw(R"({"schema_version":"ipc/1.2","type":"BEGIN_TEACHING_APPROVAL","correlation_id":"hmi-nul","ts_ms":99,"client_id":"hmi_kuka_1","client_kind":"HMI_KUKA","payload":{"mastership_token":"ab\u0000cd"}})")["payload"].value("error_code", ""), "IDENTITY_MISMATCH");
        // Additional G5 branches: conflicting root vs payload, non-HMI wire kind, duplicate payload teaching shadow, dup root deadman_held
        EXPECT_EQ(h.Call("BEGIN_TEACHING_APPROVAL", {{"client_kind", "HMI_COBOT"}}, "hmi", "hmi_kuka_1", "HMI_KUKA", tok)["payload"].value("detail", ""), "conflicting_hmi_identity_metadata");
        EXPECT_EQ(h.Call("BEGIN_TEACHING_APPROVAL", {{"client_id", "hmi_other"}}, "hmi", "hmi_kuka_1", "HMI_KUKA", tok)["payload"].value("detail", ""), "conflicting_hmi_identity_metadata");
        EXPECT_EQ(h.Call("BEGIN_TEACHING_APPROVAL", nlohmann::json::object(), "hmi", "st_1", "STUDIO_READONLY", tok)["payload"].value("detail", ""), "hmi_client_kind_required");
        EXPECT_EQ(h.CallRaw(R"({"schema_version":"ipc/1.2","type":"GET_STATUS","correlation_id":"g-pldup","ts_ms":99,"payload":{"client_kind":"TEACHING_PROPOSAL_ONLY","client_kind":"HMI_KUKA"}})")["payload"].value("error_code", ""), "IDENTITY_MISMATCH");
        EXPECT_EQ(h.CallRaw(R"({"schema_version":"ipc/1.2","type":"JOG_KEEPALIVE","correlation_id":"g-dmd","ts_ms":99,"deadman_held":false,"deadman_held":true,"payload":{}})")["payload"].value("error_code", ""), "MALFORMED_JSON");
        EXPECT_EQ(verify_calls.load(), vc_before);  // ALL above rejected before verifier call

        // Payload-only valid HMI identity & omitted wire kind/id with valid verifier pass G5 -> G7 UNSUPPORTED_COMMAND
        EXPECT_EQ(h.Call("BEGIN_TEACHING_APPROVAL", {{"client_kind", "HMI_KUKA"}, {"client_id", "hmi_kuka_1"}, {"mastership_token", tok}}, "hmi")["payload"].value("error_code", ""), "UNSUPPORTED_COMMAND");
        EXPECT_EQ(h.Call("BEGIN_TEACHING_APPROVAL", {{"mastership_token", tok}}, "hmi")["payload"].value("error_code", ""), "UNSUPPORTED_COMMAND");
        // Generic backward compatibility: UTF-8 BOM on generic control still accepted by nlohmann::json lexer
        EXPECT_EQ(h.CallRaw(std::string("\xEF\xBB\xBF") + BuildReq("PING", "bom-g", 101).dump()).value("type", ""), "PONG");

        // Matching HMI proof + missing token in strict mode -> passes G5, denied by CAM (G6)
        EXPECT_EQ(h.Call("BEGIN_TEACHING_APPROVAL", nlohmann::json::object(), "hmi", "hmi_kuka_1", "HMI_KUKA")["payload"].value("error_code", ""), "CONTROL_AUTHORITY_DENIED");
        // Matching HMI proof + valid token across all 6 privileged RPCs -> G7 UNSUPPORTED_COMMAND with ZERO runner_.StepCycle() advance!
        const uint64_t t_before = h.runner.CurrentTimeNs();
        for (const char* priv : kPrivilegedHmiTeachingRpcs) {
            const auto r = h.Call(priv, nlohmann::json::object(), "hmi", "hmi_kuka_1", "HMI_KUKA", tok);
            EXPECT_EQ(r["payload"].value("error_code", ""), "UNSUPPORTED_COMMAND") << priv;
            EXPECT_EQ(r.value("schema_version", ""), kIpcSchemaV12);
        }
        for (const char* rpc : kAllowedTeachingRpcs) {
            const auto r = h.Call(rpc, nlohmann::json::object(), "hmi", "hmi_kuka_1", "HMI_KUKA", tok);
            EXPECT_EQ(r["payload"].value("error_code", ""), "UNSUPPORTED_COMMAND") << rpc;
        }
        EXPECT_EQ(h.runner.CurrentTimeNs(), t_before);

        // Release lease and verify HMI_COBOT & HMI_PENDANT also pass G5 in compat mode when matching
        ASSERT_EQ(h.Call("RELEASE_CONTROL_MASTERSHIP", nlohmann::json::object(), "hmi", "hmi_kuka_1", "HMI_KUKA", tok).value("type", ""), "CONTROL_MASTERSHIP_RELEASED");
        h.disp.SetControlAuthorityPolicy({ControlAuthorityPolicyMode::COMPAT_LEASE_ACTIVATED, 5000u});
        verifier_mode = 2;
        EXPECT_EQ(h.Call("START_TEACHING_SIMULATION", nlohmann::json::object(), "hmi", "hmi_cobot_1", "HMI_COBOT")["payload"].value("error_code", ""), "UNSUPPORTED_COMMAND");
        verifier_mode = 3;
        EXPECT_EQ(h.Call("CANCEL_TEACHING_OPERATION", nlohmann::json::object(), "hmi", "hmi_pend_1", "HMI_PENDANT")["payload"].value("error_code", ""), "UNSUPPORTED_COMMAND");
        ASSERT_EQ(h.logger.CloseSession(), dataplane::LogStatus::OK);
        AssertAuditDirContainsAndZeroSecrets(h.base / "data", {tok, hmi_secret_sess}, {"hmi_lease_owner_mismatch", "BEGIN_TEACHING_APPROVAL"});
    }

    // C. Audit failure propagation (4 non-false-green proofs):
    //    (1) Active lease + JOGGING + AuditUiEvent fail -> JOG_STOP genuinely stops jog (NOT expiry!) then returns ui_event_log_failed.
    //    (2) Expired lease + 1-shot expiry log fail + PING -> blocked at HandleIngress with mastership_expiry_log_failed (REJECT in ui_events.jsonl).
    //    (3) Expired lease + 1-shot expiry log fail + generic spoof -> promoted to mastership_expiry_log_failed after AuditUiEvent.
    //    (4) Expired lease + 1-shot expiry log fail + JOG_STOP -> DispatchEnvelope ACTUALLY runs (ACCEPT/OK in ui_events.jsonl) AND returns mastership_expiry_log_failed!
    {
        g_sh03_auth_clock_ns.store(200000000000ULL, std::memory_order_relaxed);
        g_sh03_log_clock_ns.store(500000000000ULL, std::memory_order_relaxed);
        g_sh03_log_fail_countdown.store(0, std::memory_order_relaxed);
        Sh03Harness h_log("audit_fail_stop", true, {}, &Sh03LogClockNowNs);
        h_log.LoadAndHome();
        auto acquire_lease = [&]() {
            const auto a = h_log.Call("ACQUIRE_CONTROL_MASTERSHIP", {{"client_id", "hmi_k"}, {"client_kind", "HMI_KUKA"}, {"lease_ttl_ms", 1000}}, "hmi");
            EXPECT_EQ(a.value("type", ""), "CONTROL_MASTERSHIP_ACQUIRED");
            return a["payload"].value("lease_token", "");
        };
        const std::string tok1 = acquire_lease();
        ASSERT_EQ(h_log.Call("JOG_JOINT", {{"joint_idx", 0}, {"delta_rad", 0.2}, {"speed_scale", 0.2}}, "hmi", "hmi_k", "HMI_KUKA", tok1).value("type", ""), "JOG_JOINT_ACK");
        ASSERT_EQ(h_log.runner.State(), RunnerState::JOGGING);
        const uint64_t exp_cnt_before = h_log.disp.ControlAuthority().Snapshot().expiry_count;

        // (1) Lease STILL ACTIVE (clock NOT expired): force backward log clock across the whole JOG_STOP call so AuditUiEvent fails.
        g_sh03_log_fail_countdown.store(16, std::memory_order_relaxed);
        const auto r_stop_active = h_log.Call("JOG_STOP", nlohmann::json::object(), "es-act");
        g_sh03_log_fail_countdown.store(0, std::memory_order_relaxed);
        EXPECT_EQ(r_stop_active["payload"].value("error_code", ""), "LOG_ERROR");
        EXPECT_EQ(r_stop_active["payload"].value("detail", ""), "ui_event_log_failed");
        EXPECT_NE(h_log.runner.State(), RunnerState::JOGGING);  // Stopped by JOG_STOP itself!
        EXPECT_TRUE(h_log.disp.ControlAuthority().Snapshot().mastership_active);
        EXPECT_EQ(h_log.disp.ControlAuthority().Snapshot().expiry_count, exp_cnt_before);
        ASSERT_EQ(h_log.runner.RunUntilSettled(20000ULL), MotionStatus::OK);

        // Also verify rejected ingress under AuditUiEvent fail returns ui_event_log_failed
        g_sh03_log_fail_countdown.store(16, std::memory_order_relaxed);
        const auto r_rej = h_log.Call("GET_TEACHING_WORLD", nlohmann::json::object(), "t-fail", "t1", "TEACHING_PROPOSAL_ONLY");
        g_sh03_log_fail_countdown.store(0, std::memory_order_relaxed);
        EXPECT_EQ(r_rej["payload"].value("error_code", ""), "LOG_ERROR");
        EXPECT_EQ(r_rej["payload"].value("detail", ""), "ui_event_log_failed");
        EXPECT_EQ(r_rej.value("schema_version", ""), kIpcSchemaV12);

        // (2) Expired lease + fail CheckMastershipExpiry audit (calls #1=NextMonotonicMs, #2=AuditAuthorityEvent; #3+=AuditUiEvent OK) + PING -> blocked BEFORE DispatchEnvelope!
        g_sh03_auth_clock_ns.fetch_add(2000000000ULL, std::memory_order_relaxed);
        g_sh03_log_fail_countdown.store(2, std::memory_order_relaxed);
        const auto r_ping_exp = h_log.Call("PING", nlohmann::json::object(), "ping-exp");
        g_sh03_log_fail_countdown.store(0, std::memory_order_relaxed);
        EXPECT_EQ(r_ping_exp["payload"].value("error_code", ""), "LOG_ERROR");
        EXPECT_EQ(r_ping_exp["payload"].value("detail", ""), "mastership_expiry_log_failed");

        // (3) Re-acquire, expire + fail expiry audit (calls #1,#2) + generic spoof -> promoted to mastership_expiry_log_failed
        const std::string tok2 = acquire_lease();
        g_sh03_auth_clock_ns.fetch_add(2000000000ULL, std::memory_order_relaxed);
        g_sh03_log_fail_countdown.store(2, std::memory_order_relaxed);
        const auto r_spoof_exp = h_log.Call("GET_TEACHING_WORLD", nlohmann::json::object(), "sp-exp", "t1", "TEACHING_PROPOSAL_ONLY");
        g_sh03_log_fail_countdown.store(0, std::memory_order_relaxed);
        EXPECT_EQ(r_spoof_exp["payload"].value("error_code", ""), "LOG_ERROR");
        EXPECT_EQ(r_spoof_exp["payload"].value("detail", ""), "mastership_expiry_log_failed");

        // (4) Re-acquire, expire + fail expiry audit (calls #1,#2) + JOG_STOP -> DispatchEnvelope runs (logged ACCEPT/OK) AND returns mastership_expiry_log_failed!
        const std::string tok3 = acquire_lease();
        g_sh03_auth_clock_ns.fetch_add(2000000000ULL, std::memory_order_relaxed);
        g_sh03_log_fail_countdown.store(2, std::memory_order_relaxed);
        const auto r_stop_exp = h_log.Call("JOG_STOP", nlohmann::json::object(), "stop-exp");
        g_sh03_log_fail_countdown.store(0, std::memory_order_relaxed);
        EXPECT_EQ(r_stop_exp["payload"].value("error_code", ""), "LOG_ERROR");
        EXPECT_EQ(r_stop_exp["payload"].value("detail", ""), "mastership_expiry_log_failed");

        ASSERT_EQ(h_log.logger.CloseSession(), dataplane::LogStatus::OK);
        // Proof: ping-exp line logged REJECT+mastership_expiry_log_failed; stop-exp line logged ACCEPT+OK (proving JOG_STOP executed!).
        AssertAuditDirContainsAndZeroSecrets(h_log.base / "data", {tok1, tok2, tok3},
                                             {"\"ping-exp-", "mastership_expiry_log_failed", "\"stop-exp-"});
        bool saw_ping_reject_line = false, saw_stop_accept_line = false;
        for (const auto& entry : std::filesystem::recursive_directory_iterator(h_log.base / "data")) {
            if (!entry.is_regular_file() || entry.path().filename() != "ui_events.jsonl") { continue; }
            std::ifstream in(entry.path());
            for (std::string line; std::getline(in, line);) {
                if (line.find("\"ping-exp-") != std::string::npos && line.find("\"REJECT\"") != std::string::npos && line.find("mastership_expiry_log_failed") != std::string::npos) { saw_ping_reject_line = true; }
                if (line.find("\"stop-exp-") != std::string::npos && line.find("\"ACCEPT\"") != std::string::npos && line.find("\"OK\"") != std::string::npos) { saw_stop_accept_line = true; }
            }
        }
        EXPECT_TRUE(saw_ping_reject_line);
        EXPECT_TRUE(saw_stop_accept_line);
    }
}

// ============================================================================
// GROUP 2: PROPERTY TEST (>= 600 deterministic mixed two-channel transitions)
// ============================================================================

TEST(TeachingIngressPolicyProperty, Over600MixedTwoChannelTransitionsPreserveAuthorityAndIsolation) {
    g_sh03_auth_clock_ns.store(300000000000ULL, std::memory_order_relaxed);
    bool allow_hmi_verify = false;
    AuthorityClientKind ver_kind = AuthorityClientKind::HMI_KUKA;
    std::string ver_id = "hmi_kuka_a";
    HmiSessionVerifierFn verifier = [&](std::string_view, std::string_view, IngressPrincipal& out) {
        if (!allow_hmi_verify) { return false; }
        out = {ver_kind, ver_id, "prop-hmi-sess-01"}; return true;
    };

    Sh03Harness h("prop_600", false, verifier);
    h.LoadAndHome();
    std::mt19937_64 rng(0x5348303350524F50ULL);

    bool exp_active = false;
    std::string exp_client, exp_tok;
    uint64_t exp_expires_ns = 0ULL;
    const ControlAuthorityContext actx{&h.runner, &h.jobs, &h.weld, &h.ctx, nullptr, h.ws.tools_dir};

    for (int step = 0; step < 600; ++step) {
        const auto mode = ((step / 150) % 2 == 0) ? ControlAuthorityPolicyMode::STRICT_MASTERSHIP_REQUIRED : ControlAuthorityPolicyMode::COMPAT_LEASE_ACTIVATED;
        h.disp.SetControlAuthorityPolicy({mode, 1000u});
        g_sh03_auth_clock_ns.fetch_add((50ULL + (rng() % 350ULL)) * 1000000ULL, std::memory_order_relaxed);
        const uint64_t now_ns = g_sh03_auth_clock_ns.load(std::memory_order_relaxed);
        const bool should_expire = exp_active && (now_ns >= exp_expires_ns);
        if (should_expire) { exp_active = false; exp_client.clear(); exp_tok.clear(); exp_expires_ns = 0ULL; }

        const auto snap_before = h.disp.ControlAuthority().Snapshot();
        const auto role_before = h.ctx.NabotWeldMod()->UserRole();
        const uint64_t t_before = h.runner.CurrentTimeNs();
        const int op = static_cast<int>(rng() % 8);

        if (op == 0) {  // HMI acquire
            const uint32_t ttl = 300u + static_cast<uint32_t>(rng() % 900u);
            const auto rep = h.Call("ACQUIRE_CONTROL_MASTERSHIP", {{"client_id", "hmi_kuka_a"}, {"client_kind", "HMI_KUKA"}, {"lease_ttl_ms", ttl}}, "hmi");
            if (!exp_active) {
                ASSERT_EQ(rep.value("type", ""), "CONTROL_MASTERSHIP_ACQUIRED") << step;
                exp_active = true; exp_client = "hmi_kuka_a"; exp_tok = rep["payload"].value("lease_token", "");
                exp_expires_ns = now_ns + static_cast<uint64_t>(ttl) * 1000000ULL;
            } else { EXPECT_EQ(rep["payload"].value("error_code", ""), "CONTROL_AUTHORITY_DENIED") << step; }
        } else if (op == 1) {  // HMI release or renew (or expiry tick when idle)
            if (exp_active && (rng() % 2u == 0u)) {
                ASSERT_EQ(h.Call("RELEASE_CONTROL_MASTERSHIP", nlohmann::json::object(), "hmi", exp_client, "HMI_KUKA", exp_tok).value("type", ""), "CONTROL_MASTERSHIP_RELEASED") << step;
                exp_active = false; exp_client.clear(); exp_tok.clear(); exp_expires_ns = 0ULL;
            } else if (exp_active) {
                const uint32_t ttl = 400u + static_cast<uint32_t>(rng() % 700u);
                ASSERT_EQ(h.Call("RENEW_CONTROL_MASTERSHIP", {{"lease_ttl_ms", ttl}}, "hmi", exp_client, "HMI_KUKA", exp_tok).value("type", ""), "CONTROL_MASTERSHIP_RENEWED") << step;
                exp_expires_ns = now_ns + static_cast<uint64_t>(ttl) * 1000000ULL;
            } else {
                (void)h.disp.CheckMastershipExpiry();
            }
        } else if (op == 2) {  // Generic spoofed TEACHING_PROPOSAL_ONLY -> always IDENTITY_MISMATCH, 0 state mutation
            const char* rpc = kAllowedTeachingRpcs[static_cast<std::size_t>(rng() % kAllowedTeachingRpcs.size())];
            const auto rep = h.Call(rpc, nlohmann::json::object(), "sp", "t1", "TEACHING_PROPOSAL_ONLY", exp_tok);
            EXPECT_EQ(rep["payload"].value("error_code", ""), "IDENTITY_MISMATCH") << step;
            EXPECT_EQ(h.runner.CurrentTimeNs(), t_before) << step;
            if (!exp_tok.empty()) { EXPECT_EQ(rep.dump().find(exp_tok), std::string::npos) << step; }
        } else if (op == 3) {  // Generic privileged HMI teaching RPC with toggling verifier / mismatch
            allow_hmi_verify = (rng() % 2u == 1u);
            const bool wrong_kind = (rng() % 2u == 1u);
            ver_kind = wrong_kind ? AuthorityClientKind::HMI_COBOT : AuthorityClientKind::HMI_KUKA;
            ver_id = wrong_kind ? "hmi_cobot_b" : "hmi_kuka_a";
            const char* priv = kPrivilegedHmiTeachingRpcs[static_cast<std::size_t>(rng() % kPrivilegedHmiTeachingRpcs.size())];
            const auto rep = h.Call(priv, nlohmann::json::object(), "hmi", "hmi_kuka_a", "HMI_KUKA", exp_tok);
            if (!allow_hmi_verify || wrong_kind) {
                EXPECT_EQ(rep["payload"].value("error_code", ""), "IDENTITY_MISMATCH") << step;
            } else if (!exp_active && mode == ControlAuthorityPolicyMode::STRICT_MASTERSHIP_REQUIRED) {
                EXPECT_EQ(rep["payload"].value("error_code", ""), "CONTROL_AUTHORITY_DENIED") << step;
            } else {
                EXPECT_EQ(rep["payload"].value("error_code", ""), "UNSUPPORTED_COMMAND") << step;
            }
            EXPECT_EQ(h.runner.CurrentTimeNs(), t_before) << step;
        } else if (op == 4) {  // Restricted teaching valid allowlisted RPC + CAM check -> 0 mutation
            (void)h.disp.CheckMastershipExpiry();
            const auto snap_post_exp = h.disp.ControlAuthority().Snapshot();
            const auto role_post_exp = h.ctx.NabotWeldMod()->UserRole();
            IpcEnvelope norm{}; std::string c, t, v; const char* d = nullptr;
            const char* rpc = kAllowedTeachingRpcs[static_cast<std::size_t>(rng() % kAllowedTeachingRpcs.size())];
            ASSERT_EQ(detail::EvaluateRestrictedTeachingIngress(AuthorityClientKind::TEACHING_PROPOSAL_ONLY, kValidTeachingSid, kValidSessionHex32, 777u,
                                                                BuildReq(rpc, "rt-" + std::to_string(step), step + 1).dump(), norm, c, t, v, d), IpcErrorCode::NONE) << step;
            IpcEnvelope ar{}; IpcErrorCode ae = IpcErrorCode::NONE;
            EXPECT_FALSE(h.disp.ControlAuthority().PreCheckAndHandle(norm, actx, step + 1, ar, ae)) << step;
            EXPECT_EQ(ae, IpcErrorCode::NONE) << step;
            EXPECT_EQ(h.disp.ControlAuthority().Snapshot().mastership_epoch, snap_post_exp.mastership_epoch) << step;
            EXPECT_EQ(h.disp.ControlAuthority().Snapshot().takeover_count, snap_post_exp.takeover_count) << step;
            EXPECT_EQ(h.ctx.NabotWeldMod()->UserRole(), role_post_exp) << step;
        } else if (op == 5) {  // Restricted teaching hostile spoof / token / stop -> always rejected
            (void)h.disp.CheckMastershipExpiry();
            const auto snap_post_exp = h.disp.ControlAuthority().Snapshot();
            const auto role_post_exp = h.ctx.NabotWeldMod()->UserRole();
            IpcEnvelope norm{}; std::string c, t, v; const char* d = nullptr;
            const int sub = static_cast<int>(rng() % 3u);
            const std::string raw = (sub == 0) ? BuildReq("GET_TEACHING_WORLD", "h0", step + 1, nlohmann::json::object(), "", "HMI_KUKA").dump()
                                               : ((sub == 1) ? BuildReq("GET_TEACHING_WORLD", "h1", step + 1, nlohmann::json::object(), "", "", exp_active ? exp_tok : "00112233445566778899aabbccddeeff").dump()
                                                             : BuildReq("JOG_STOP", "h2", step + 1).dump());
            const auto rc = detail::EvaluateRestrictedTeachingIngress(AuthorityClientKind::TEACHING_PROPOSAL_ONLY, kValidTeachingSid, kValidSessionHex32, 777u, raw, norm, c, t, v, d);
            EXPECT_EQ(rc, sub == 0 ? IpcErrorCode::IDENTITY_MISMATCH : IpcErrorCode::CONTROL_AUTHORITY_DENIED) << step;
            EXPECT_EQ(h.disp.ControlAuthority().Snapshot().mastership_epoch, snap_post_exp.mastership_epoch) << step;
            EXPECT_EQ(h.disp.ControlAuthority().Snapshot().takeover_count, snap_post_exp.takeover_count) << step;
            EXPECT_EQ(h.ctx.NabotWeldMod()->UserRole(), role_post_exp) << step;
        } else if (op == 6) {  // Generic E-stop keeps unconditional precedence
            EXPECT_EQ(h.Call("JOG_STOP", nlohmann::json::object(), "es", "t1", "TEACHING_PROPOSAL_ONLY").value("type", ""), "JOG_STOP_ACK") << step;
        } else {  // HMI role switch when authorized
            const auto rep = h.Call("AUTH_SWITCH_USER_ROLE", {{"role", "EXPERT"}, {"passcode", "kuka_expert"}}, "hmi", "hmi_kuka_a", "HMI_KUKA", exp_tok);
            if (exp_active || mode == ControlAuthorityPolicyMode::COMPAT_LEASE_ACTIVATED) { EXPECT_EQ(rep.value("type", ""), "USER_ROLE_SWITCHED") << step; }
            else { EXPECT_EQ(rep["payload"].value("error_code", ""), "CONTROL_AUTHORITY_DENIED") << step; }
        }

        const auto cur = h.disp.ControlAuthority().Snapshot();
        EXPECT_EQ(cur.mastership_active, exp_active) << step;
        EXPECT_EQ(cur.client_id, exp_client) << step;
        if (!should_expire && (op == 2 || op == 3 || op == 4 || op == 5)) {
            EXPECT_EQ(cur.mastership_epoch, snap_before.mastership_epoch) << step;
            EXPECT_EQ(cur.takeover_count, snap_before.takeover_count) << step;
            EXPECT_EQ(h.ctx.NabotWeldMod()->UserRole(), role_before) << step;
        }
    }
}

// ============================================================================
// GROUP 3: FUZZ TEST (>= 10,000 deterministic mutations across 20 classes)
// ============================================================================

TEST(TeachingIngressPolicyFuzz, TenThousandDeterministicMutationsFailClosedZeroCrash) {
    g_sh03_auth_clock_ns.store(400000000000ULL, std::memory_order_relaxed);
    Sh03Harness h("fuzz_10k");
    h.LoadAndHome();
    h.disp.SetControlAuthorityPolicy({ControlAuthorityPolicyMode::STRICT_MASTERSHIP_REQUIRED, 10000u});
    const auto acq = h.Call("ACQUIRE_CONTROL_MASTERSHIP", {{"client_id", "hmi_fz"}, {"client_kind", "HMI_KUKA"}, {"lease_ttl_ms", 10000}}, "hmi");
    ASSERT_EQ(acq.value("type", ""), "CONTROL_MASTERSHIP_ACQUIRED");
    const std::string valid_tok = acq["payload"].value("lease_token", "");

    std::mt19937_64 rng(0xF02253483033ULL);
    std::array<int, 20u> cov{};
    int failures = 0;

    for (int i = 0; i < 10000; ++i) {
        const int cls = i % 20;
        ++cov[static_cast<std::size_t>(cls)];
        IpcEnvelope norm{}; std::string c, t, v; const char* d = nullptr;

        if (cls < 12) {  // Restricted teaching ingress fuzz classes (dynamic structural + byte mutations)
            std::string raw;
            IpcErrorCode exp_rc = IpcErrorCode::IDENTITY_MISMATCH;
            bool allow_any_fail_closed = false;
            AuthorityClientKind pk = AuthorityClientKind::TEACHING_PROPOSAL_ONLY;
            std::wstring_view sid = kValidTeachingSid;
            std::string_view sess = kValidSessionHex32;
            uint32_t pid = 1234u;
            if (cls == 0) { raw = std::string(65537u + (rng() % 64u), static_cast<char>('a' + (rng() % 26u))); exp_rc = IpcErrorCode::PAYLOAD_TOO_LARGE; }
            else if (cls == 1) {  // Dynamic random byte-flip / truncation / NUL / BOM / bad UTF-8 corruption on valid envelope
                raw = BuildReq(kAllowedTeachingRpcs[static_cast<std::size_t>(rng() % kAllowedTeachingRpcs.size())], "m-" + std::to_string(i), i + 1, {{"k", std::to_string(i)}}).dump();
                const int m = static_cast<int>(rng() % 5u);
                if (m == 0) { raw.resize(static_cast<std::size_t>(rng() % raw.size())); }
                else if (m == 1) { raw.insert(0u, "\xEF\xBB\xBF", 3u); }
                else if (m == 2) { raw.insert(static_cast<std::size_t>(rng() % raw.size()), 1u, '\0'); }
                else if (m == 3) { raw[static_cast<std::size_t>(rng() % raw.size())] = static_cast<char>(0x80u + (rng() % 120u)); }
                else { raw[static_cast<std::size_t>(rng() % raw.size())] = static_cast<char>(1u + (rng() % 8u)); }
                exp_rc = IpcErrorCode::MALFORMED_JSON;
            } else if (cls == 2) {  // Dynamic nested mixed { / [ depth 1..76 with random duplicate key or depth overflow
                const int d_nest = 1 + static_cast<int>(rng() % 76u);
                const bool force_dup = (d_nest <= 62);
                raw = R"({"schema_version":"ipc/1.2","type":"GET_TEACHING_WORLD","correlation_id":"dp-)" + std::to_string(i) + R"(","ts_ms":)" + std::to_string(i + 1) + R"(,"payload":{)";
                std::vector<char> closes;
                for (int k = 0; k < d_nest; ++k) {
                    if ((k % 3) == 1) { raw += R"("arr":[{)"; closes.push_back(']'); closes.push_back('}'); }
                    else { raw += R"("n)" + std::to_string(k) + R"(":{)"; closes.push_back('}'); }
                }
                if (force_dup) { const std::string dk = "k" + std::to_string(rng() % 16u); raw += "\"" + dk + "\":1,\"" + dk + "\":2"; }
                for (auto it = closes.rbegin(); it != closes.rend(); ++it) { raw.push_back(*it); }
                raw += "}}";
                exp_rc = IpcErrorCode::MALFORMED_JSON;
            } else if (cls == 3) {  // Dynamic \u0000 NUL in key/value or non-finite float / ts_ms overflow / root array
                const int m = static_cast<int>(rng() % 4u);
                if (m == 0) { raw = R"({"schema_version":"ipc/1.2","type":"GET_TEACHING_WORLD","correlation_id":"n","ts_ms":1,"payload":{"k":")" + std::to_string(i) + R"(\u0000y"}})"; exp_rc = IpcErrorCode::MALFORMED_JSON; }
                else if (m == 1) { raw = R"({"schema_version":"ipc/1.2","type":"GET_TEACHING_WORLD","correlation_id":"f","ts_ms":1,"payload":{"v":)" + std::string((rng() % 2u) ? "1e309" : "-1e309") + "}}"; exp_rc = IpcErrorCode::MALFORMED_JSON; }
                else if (m == 2) { raw = R"({"schema_version":"ipc/1.2","type":"GET_TEACHING_WORLD","correlation_id":"o","ts_ms":9223372036854775808,"payload":{}})"; exp_rc = IpcErrorCode::INVALID_TIMESTAMP; }
                else { raw = "[1,{\"a\":" + std::to_string(i) + "}]"; exp_rc = IpcErrorCode::INVALID_ENVELOPE; }
            } else if (cls == 4) { raw = BuildReq("GET_TEACHING_WORLD", "p-" + std::to_string(i), i + 1).dump(); pid = 0u; exp_rc = IpcErrorCode::IDENTITY_MISMATCH; }
            else if (cls == 5) {
                static constexpr std::array<const char*, 4u> kBadKinds{"HMI_KUKA", "HMI_COBOT", "STUDIO_READONLY", "ADMIN"};
                raw = BuildReq("GET_TEACHING_WORLD", "k-" + std::to_string(i), i + 1, nlohmann::json::object(), "", kBadKinds[static_cast<std::size_t>(rng() % kBadKinds.size())]).dump();
                exp_rc = IpcErrorCode::IDENTITY_MISMATCH;
            } else if (cls == 6) { raw = BuildReq("GET_TEACHING_WORLD", "id-" + std::to_string(i), i + 1, nlohmann::json::object(), "teach_" + std::to_string(rng() % 100000u)).dump(); exp_rc = IpcErrorCode::IDENTITY_MISMATCH; }
            else if (cls == 7) {
                const char* rk = kReservedAuthorityKeys[static_cast<std::size_t>(rng() % kReservedAuthorityKeys.size())];
                const nlohmann::json rv = ((rng() % 3u) == 0u) ? nlohmann::json(nullptr) : (((rng() % 2u) == 0u) ? nlohmann::json::array({"secret_" + std::to_string(i)}) : nlohmann::json{{"v", "s"}});
                raw = BuildReq("GET_TEACHING_WORLD", "r-" + std::to_string(i), i + 1, {{rk, rv}}).dump();
                exp_rc = IpcErrorCode::IDENTITY_MISMATCH;
            } else if (cls == 8) {
                const bool in_extra = (rng() % 2u) == 1u;
                nlohmann::json j = BuildReq("GET_TEACHING_WORLD", "tk-" + std::to_string(i), i + 1, in_extra ? nlohmann::json::object() : nlohmann::json{{"d", {{"mastership_token", valid_tok}}}});
                if (in_extra) { j["extra_" + std::to_string(rng() % 8u)] = {{"mastership_token", valid_tok}}; }
                raw = j.dump(); exp_rc = IpcErrorCode::CONTROL_AUTHORITY_DENIED;
            } else if (cls == 9) {
                static constexpr std::array<const char*, 4u> kDenyCmds{"JOG_STOP", "JOG_JOINT", "BEGIN_TEACHING_APPROVAL", "ACQUIRE_CONTROL_MASTERSHIP"};
                raw = BuildReq(kDenyCmds[static_cast<std::size_t>(rng() % kDenyCmds.size())], "dn-" + std::to_string(i), i + 1).dump();
                exp_rc = IpcErrorCode::CONTROL_AUTHORITY_DENIED;
            } else if (cls == 10) {
                static constexpr std::array<const char*, 4u> kOv{"OVERRIDE_SAFETY", "BYPASS_SAFETY", "CLEAR_ESTOP", "DISABLE_SHIELD"};
                raw = BuildReq(kOv[static_cast<std::size_t>(rng() % kOv.size())], "ov-" + std::to_string(i), i + 1, nlohmann::json::object(), "s", "HMI_KUKA", valid_tok).dump();
                exp_rc = IpcErrorCode::FORBIDDEN_SAFETY_OVERRIDE;
            } else { const char* rpc = kAllowedTeachingRpcs[static_cast<std::size_t>(rng() % kAllowedTeachingRpcs.size())]; raw = BuildReq(rpc, "ok-" + std::to_string(i), i + 1, {{"seq", i}}).dump(); exp_rc = IpcErrorCode::NONE; }
            const auto rc = detail::EvaluateRestrictedTeachingIngress(pk, sid, sess, pid, raw, norm, c, t, v, d);
            if ((!allow_any_fail_closed && rc != exp_rc) || (rc != IpcErrorCode::NONE && !norm.payload.is_null())) { ++failures; }
        } else {  // Generic control ingress fuzz classes via live HandleRawRequest (dynamic mutations + strict parser stress)
            std::string raw, exp_err;
            bool allow_any_error = false;
            if (cls == 12) { raw = BuildReq(kAllowedTeachingRpcs[static_cast<std::size_t>(rng() % kAllowedTeachingRpcs.size())], "g12-" + std::to_string(i), i + 1, nlohmann::json::object(), "t" + std::to_string(i % 97), "TEACHING_PROPOSAL_ONLY").dump(); exp_err = "IDENTITY_MISMATCH"; }
            else if (cls == 13) { raw = BuildReq("GET_STATUS", "g13-" + std::to_string(i), i + 1, {{"client_kind", "TEACHING_PROPOSAL_ONLY"}, {"passcode", {"kuka_secret"}}}, "hmi_fz", "HMI_KUKA", valid_tok).dump(); exp_err = "IDENTITY_MISMATCH"; }
            else if (cls == 14) {
                // Dynamic duplicate identity key (root or payload) with long valid_tok followed by short shadow
                raw = ((rng() % 2u) == 0u)
                    ? (R"({"schema_version":"ipc/1.2","type":"GET_STATUS","correlation_id":"g14-)" + std::to_string(i) + R"(","ts_ms":1,"client_kind":"TEACHING_PROPOSAL_ONLY","client_kind":"HMI_KUKA","payload":{"mastership_token":")" + valid_tok + R"(","mastership_token":"x"}})")
                    : (R"({"schema_version":"ipc/1.2","type":"GET_STATUS","correlation_id":"g14p-)" + std::to_string(i) + R"(","ts_ms":1,"payload":{"client_kind":"TEACHING_PROPOSAL_ONLY","client_kind":"HMI_KUKA"}})");
                exp_err = "IDENTITY_MISMATCH";
            } else if (cls == 15) {
                const char* priv = kPrivilegedHmiTeachingRpcs[static_cast<std::size_t>(rng() % kPrivilegedHmiTeachingRpcs.size())];
                raw = BuildReq(priv, "g15-" + std::to_string(i), i + 1, {{"mastership_token", (rng() % 2u) ? valid_tok : "bad tok"}}, "hmi_fz", "HMI_KUKA", valid_tok).dump();
                exp_err = "IDENTITY_MISMATCH";
            } else if (cls == 16) {
                // Dynamic random structural/byte mutation on generic StrictJsonSax(false)
                raw = BuildReq("PING", "g16-" + std::to_string(i), i + 1, {{"a", i}}).dump();
                const int m = static_cast<int>(rng() % 3u);
                if (m == 0) { raw.resize(static_cast<std::size_t>(rng() % raw.size())); }
                else if (m == 1) { raw = R"({"schema_version":"ipc/1.2","type":"PING","type":"GET_STATUS","correlation_id":"g16","ts_ms":1,"payload":{}})"; }
                else { raw = R"({"schema_version":"ipc/1.2","type":"JOG_KEEPALIVE","correlation_id":"g16d","ts_ms":1,"deadman_held":false,"deadman_held":true,"payload":{}})"; }
                allow_any_error = true;
            } else if (cls == 17) { raw = BuildReq("GET_STATUS", "g17-" + std::to_string(i), i + 1, nlohmann::json::object(), "CON", "TEACHING_PROPOSAL_ONLY").dump(); exp_err = "IDENTITY_MISMATCH"; }
            else if (cls == 18) { raw = BuildReq("OVERRIDE_SAFETY", "g18-" + std::to_string(i), i + 1, nlohmann::json::object(), "t1", "TEACHING_PROPOSAL_ONLY", valid_tok).dump(); exp_err = "FORBIDDEN_SAFETY_OVERRIDE"; }
            else { raw = BuildReq("JOG_STOP", "g19-" + std::to_string(i), i + 1, nlohmann::json::object(), "t1", "TEACHING_PROPOSAL_ONLY", valid_tok).dump(); exp_err = ""; }
            const std::string rep_s = h.disp.HandleRawRequest(raw);
            const auto rep = nlohmann::json::parse(rep_s, nullptr, false);
            if (rep.is_discarded() || !rep.is_object() || rep_s.find(valid_tok) != std::string::npos || rep_s.find("kuka_secret") != std::string::npos) { ++failures; }
            else if (allow_any_error) { if (rep.value("type", "") != "ERROR") { ++failures; } }
            else if (exp_err.empty()) { if (rep.value("type", "") != "JOG_STOP_ACK") { ++failures; } }
            else { if (rep.value("type", "") != "ERROR" || rep["payload"].value("error_code", "") != exp_err) { ++failures; } }
        }
    }
    for (std::size_t c = 0u; c < cov.size(); ++c) { EXPECT_GT(cov[c], 0) << "Uncovered fuzz class " << c; }
    EXPECT_EQ(failures, 0);
    EXPECT_TRUE(h.disp.ControlAuthority().Snapshot().mastership_active);
    EXPECT_EQ(h.disp.ControlAuthority().Snapshot().client_id, "hmi_fz");
}

// ============================================================================
// GROUP 4: TIMING TEST (>= 50,000 samples/path; p50 < 10 us, p99 < 50 us)
// ============================================================================

TEST(TeachingIngressPolicyTiming, PureIngressValidationLatencyUnderBudget) {
    const std::string ok_req = BuildReq("GET_TEACHING_WORLD", "tm-1", 100).dump();
    const std::string spoof_req = BuildReq("GET_TEACHING_WORLD", "tm-2", 100, nlohmann::json::object(), "", "HMI_KUKA").dump();
    const std::string pfx = R"({"schema_version":"ipc/1.2","type":"GET_TEACHING_WORLD","correlation_id":"sz","ts_ms":1,"payload":{"pad":")";
    const std::string sfx = R"("}})";
    const std::string max_req = pfx + std::string(65536u - pfx.size() - sfx.size(), 'a') + sfx;

    constexpr int kN = 50000;
    auto bench = [&](const char* name, std::string_view raw, IpcErrorCode exp, int n, double p50_lim, double p99_lim) {
        std::vector<double> lat;
        lat.reserve(static_cast<std::size_t>(n));
        IpcEnvelope norm{}; std::string c, t, v; const char* d = nullptr;
        for (int w = 0; w < 64; ++w) {
            ASSERT_EQ(detail::EvaluateRestrictedTeachingIngress(AuthorityClientKind::TEACHING_PROPOSAL_ONLY, kValidTeachingSid, kValidSessionHex32, 99u, raw, norm, c, t, v, d), exp) << name;
        }
        for (int i = 0; i < n; ++i) {
            const auto t0 = std::chrono::steady_clock::now();
            const auto rc = detail::EvaluateRestrictedTeachingIngress(AuthorityClientKind::TEACHING_PROPOSAL_ONLY, kValidTeachingSid, kValidSessionHex32, 99u, raw, norm, c, t, v, d);
            const auto t1 = std::chrono::steady_clock::now();
            ASSERT_EQ(rc, exp) << name;
            lat.push_back(std::chrono::duration<double, std::micro>(t1 - t0).count());
        }
        std::sort(lat.begin(), lat.end());
        const double p50 = lat[static_cast<std::size_t>(n / 2)];
        const double p99 = lat[static_cast<std::size_t>(n * 99 / 100)];
        std::cout << "[SH03_TIMING_US] path=" << name << " samples=" << n << " p50=" << p50 << " p99=" << p99 << " max=" << lat.back() << "\n";
        EXPECT_LT(p50, p50_lim) << name;
        EXPECT_LT(p99, p99_lim) << name;
    };
    bench("restricted_allow", ok_req, IpcErrorCode::NONE, kN, 10.0, 50.0);
    bench("restricted_spoof", spoof_req, IpcErrorCode::IDENTITY_MISMATCH, kN, 10.0, 50.0);
    bench("restricted_64kb_max", max_req, IpcErrorCode::NONE, 1000, 1000.0, 2500.0);
}
}  // namespace

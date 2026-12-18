// R3 4-group test suite + real daemon CLI subprocess checks for AI-TEACH-01-SH04.
#include "robotcontroller/ipc/ControllerDaemonHost.hpp"
#include "robotcontroller/ipc/NabotWeldAndDiagIpcModule.hpp"
#include "robotcontroller/ipc/RoleAuthStore.hpp"
#include <gtest/gtest.h>
#include <nlohmann/json.hpp>
#include <zmq.hpp>
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <limits>
#include <mutex>
#include <random>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <vector>
#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#if !defined(_WIN32_WINNT) || (_WIN32_WINNT < 0x0600)
#undef _WIN32_WINNT
#define _WIN32_WINNT 0x0600
#endif
#include <windows.h>
#include <sddl.h>
#endif

namespace robotcontroller::ipc {
namespace detail {
bool StageExclusiveTempFile(const std::filesystem::path& tmp, std::string_view body) noexcept;
bool PublishStagedTempNoReplace(const std::filesystem::path& tmp, const std::filesystem::path& dst) noexcept;
bool EvaluateTeachingBootPolicyDecision(
    bool requested, bool strict_env_or_flag, BackendDescriptor raw_backend,
    RoleAuthStatus auth_status, RoleAuthSource auth_source, bool endpoint_cfg_valid,
    bool sid_syntax_ok, bool has_isolation_probe, bool sid_os_valid,
    bool check_runtime_stage, bool isolation_passed, bool restricted_bind_ok,
    bool services_ready_input, TeachingBootSnapshot& out_snap) noexcept;
bool EvaluateTeachingBootPrecheck(const ControllerDaemonConfig& cfg, bool strict_env_or_flag,
                                  TeachingBootSnapshot& out_snap, std::wstring& out_pipe_name) noexcept;
bool VerifyGenericEndpointIsolation(const TeachingIsolationProbeFn& probe, std::string_view bound_rep,
                                    std::string_view bound_pub, std::wstring_view teaching_sid) noexcept;
bool HasTeachingAuditFailure(std::string_view resp_json, bool logger_open, uint64_t exp_before,
                             uint64_t exp_after, std::size_t ui_before, std::size_t ui_after) noexcept;
bool RunAuditedTeachingCallback(ControlAuthorityManager* authority, dataplane::SessionEventLogger* logger, uint64_t d3_before,
                                bool (*sync_d1_fn)(void*, uint64_t) noexcept, void* sync_d1_ctx,
                                bool& draining, bool& ep_faulted, bool& log_faulted, std::atomic<bool>& stop_req,
                                std::string (*dispatch_fn)(void*, std::string_view), void* dispatch_ctx,
                                std::string_view raw, std::string& resp) noexcept;
void StepTeachingPollDecision(TeachingPollResult r, bool& io_draining, bool& out_had_activity, bool& out_stopped,
                              bool& out_faulted, bool& out_continue, bool& out_req_stop) noexcept;
void PumpTeachingDefaultBurst(TeachingPollResult (*poll_fn)(void*) noexcept, void* ctx, void (*req_stop_fn)(void*) noexcept,
                              bool& io_draining, bool& out_had_activity, bool& out_stopped, bool& out_faulted) noexcept;
void PollTeachingEndpointOnOwner(std::unique_ptr<TeachingRestrictedEndpoint>& ep, bool& faulted, bool& draining,
                                 std::mutex& state_mtx, std::wstring& bound_pipe, TeachingBootSnapshot& snap) noexcept;
bool CloseTeachingEndpointOnOwner(std::unique_ptr<TeachingRestrictedEndpoint>& ep, bool& faulted, bool& draining,
                                  std::mutex& state_mtx, std::wstring& bound_pipe, TeachingBootSnapshot& snap) noexcept;
DaemonStatus ActivateTeachingEndpointOnOwner(
    const ControllerDaemonConfig& cfg, const RoleAuthStore& live_store, const std::filesystem::path& tools_root,
    std::string_view rep_ep, std::string_view pub_ep, const std::atomic<bool>& stop_req,
    TeachingRestrictedEndpoint::Handler handler, std::unique_ptr<TeachingRestrictedEndpoint>& ep,
    TeachingBootSnapshot& boot_snap, bool& early_stop) noexcept;
}  // namespace detail

namespace {
constexpr std::wstring_view kSyntheticValidSid = L"S-1-5-21-101010101-202020202-303030303-1001";
constexpr const char* kCfgExpertPass = "Sh04!Expert#2026";
constexpr const char* kCfgAdminPass = "Sh04!Admin#2026";
std::atomic<uint64_t> g_scratch_seq{0};

std::filesystem::path MakeScratchDir(const std::string& tag) {
    const uint64_t seq = g_scratch_seq.fetch_add(1ULL, std::memory_order_relaxed);
    std::string nonce;
    (void)ControlAuthorityManager::GenerateCsprngTokenHex32(nonce);
    const auto dir = std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) /
                     ("sh04_" + tag + "_" + std::to_string(seq) + "_" + nonce.substr(0, 8));
    std::error_code ec;
    std::filesystem::remove_all(dir, ec);
    std::filesystem::create_directories(dir, ec);
    return dir;
}

struct ScratchCleanup {
    std::filesystem::path dir;
    ~ScratchCleanup() noexcept { std::error_code ec; std::filesystem::remove_all(dir, ec); }
};

bool WriteValidAuthRolesConfig(const std::filesystem::path& tools_root) {
    static const std::string kCachedJson = []() {
        const std::array<uint8_t, 16> exp_salt{
            0x11u, 0x22u, 0x33u, 0x44u, 0x55u, 0x66u, 0x77u, 0x88u,
            0x99u, 0xaau, 0xbbu, 0xccu, 0xddu, 0xeeu, 0xffu, 0x10u};
        const std::array<uint8_t, 16> adm_salt{
            0x21u, 0x32u, 0x43u, 0x54u, 0x65u, 0x76u, 0x87u, 0x98u,
            0xa9u, 0xbau, 0xcbu, 0xdcu, 0xedu, 0xfeu, 0x0fu, 0x20u};
        std::array<uint8_t, 32> exp_dk{}, adm_dk{};
        (void)RoleAuthStore::DerivePbkdf2HmacSha256(
            reinterpret_cast<const uint8_t*>(kCfgExpertPass), std::char_traits<char>::length(kCfgExpertPass),
            exp_salt.data(), exp_salt.size(), RoleAuthStore::kMinIterations, exp_dk);
        (void)RoleAuthStore::DerivePbkdf2HmacSha256(
            reinterpret_cast<const uint8_t*>(kCfgAdminPass), std::char_traits<char>::length(kCfgAdminPass),
            adm_salt.data(), adm_salt.size(), RoleAuthStore::kMinIterations, adm_dk);
        nlohmann::json j = {
            {"schema_version", RoleAuthStore::kConfigSchemaVersion},
            {"require_configured_auth", true},
            {"roles", {
                {"EXPERT", {
                    {"algorithm", RoleAuthStore::kAlgorithmName},
                    {"iterations", RoleAuthStore::kMinIterations},
                    {"salt_hex", RoleAuthStore::HexEncode(exp_salt.data(), exp_salt.size())},
                    {"hash_hex", RoleAuthStore::HexEncode(exp_dk.data(), exp_dk.size())}
                }},
                {"ADMIN", {
                    {"algorithm", RoleAuthStore::kAlgorithmName},
                    {"iterations", RoleAuthStore::kMinIterations},
                    {"salt_hex", RoleAuthStore::HexEncode(adm_salt.data(), adm_salt.size())},
                    {"hash_hex", RoleAuthStore::HexEncode(adm_dk.data(), adm_dk.size())}
                }}
            }}
        };
        return j.dump(2);
    }();
    std::error_code ec;
    const auto auth_dir = tools_root / RoleAuthStore::kConfigSubdir;
    std::filesystem::create_directories(auth_dir, ec);
    if (ec) return false;
    std::ofstream out(auth_dir / RoleAuthStore::kConfigFileName, std::ios::binary | std::ios::trunc);
    if (!out.is_open()) return false;
    out << kCachedJson;
    out.flush();
    return out.good();
}

ControllerDaemonConfig MakeBaseDaemonCfg(const std::filesystem::path& base) {
    ControllerDaemonConfig cfg{};
    cfg.rep_endpoint = "tcp://127.0.0.1:0";
    cfg.pub_endpoint = "tcp://127.0.0.1:0";
    cfg.packages_dir = ROBOTCONTROLLER_FIXTURE_DIR;
    cfg.jobs_dir = base / "jobs";
    cfg.data_root = base / "data";
    cfg.session_id = "sh04_sess";
    cfg.operator_id = "op_sh04";
    cfg.cycle_sleep_us = 500u;
    cfg.pub_heartbeat_cycles = 20u;
    cfg.disk_probe_fn = [](const std::filesystem::path&) noexcept -> dataplane::DiskSpaceSample { return {100ULL << 30, 50ULL << 30, true}; };
    std::error_code ec;
    std::filesystem::create_directories(cfg.jobs_dir, ec);
    return cfg;
}

nlohmann::json SendZmqReq(zmq::socket_t& req, const nlohmann::json& msg) {
    const std::string raw = msg.dump();
    EXPECT_TRUE(req.send(zmq::buffer(raw), zmq::send_flags::none).has_value());
    zmq::message_t rep;
    const auto rx = req.recv(rep, zmq::recv_flags::none);
    EXPECT_TRUE(rx.has_value());
    if (!rx.has_value()) return nlohmann::json{};
    return nlohmann::json::parse(rep.to_string(), nullptr, false);
}

nlohmann::json ReadJsonFile(const std::filesystem::path& p) {
    std::ifstream in(p, std::ios::binary);
    if (!in.is_open()) return nlohmann::json{};
    std::string raw((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    return nlohmann::json::parse(raw, nullptr, false);
}

// Independent specification oracle for TeachingBootPolicyDecision (no shared logic with production).
struct OracleResult {
    bool allow = false;
    TeachingBootSnapshot snap{};
};

OracleResult OracleBootDecision(
    bool requested, bool strict_env_or_flag, BackendDescriptor raw_backend,
    RoleAuthStatus auth_status, RoleAuthSource auth_source, bool endpoint_cfg_valid,
    bool sid_syntax_ok, bool has_isolation_probe, bool sid_os_valid,
    bool check_runtime_stage, bool isolation_passed, bool restricted_bind_ok) {
    OracleResult r{};
    r.snap.requested = requested;
    r.snap.services_ready = false;
    r.snap.capability_enabled = false;
    if (!requested) {
        r.allow = true;
        r.snap.strict_mastership_enforced = strict_env_or_flag;
        r.snap.reject_reason = TeachingBootRejectReason::NONE;
        return r;
    }
    r.snap.strict_mastership_enforced = true;
    const bool sim_ok = (raw_backend.backend_kind == ControllerBackendKind::SIMULATED) &&
                        (raw_backend.execution_model == ExecutionModelKind::CYCLIC_SETPOINT) &&
                        !raw_backend.hardware_validated;
    if (!sim_ok) { r.snap.reject_reason = TeachingBootRejectReason::NON_SIM_BACKEND; return r; }
    r.snap.sim_backend_verified = true;
    if (auth_status == RoleAuthStatus::CONFIG_REQUIRED_MISSING) { r.snap.reject_reason = TeachingBootRejectReason::AUTH_CONFIG_MISSING; return r; }
    if (auth_status != RoleAuthStatus::INVALID_CREDENTIALS || auth_source != RoleAuthSource::NONE) { r.snap.reject_reason = TeachingBootRejectReason::AUTH_CONFIG_CORRUPT; return r; }
    r.snap.configured_auth_verified = true;
    if (!endpoint_cfg_valid) { r.snap.reject_reason = TeachingBootRejectReason::INVALID_TEACHING_ENDPOINT_CONFIG; return r; }
    if (!sid_syntax_ok) { r.snap.reject_reason = TeachingBootRejectReason::INVALID_TEACHING_SID; return r; }
    if (!has_isolation_probe) { r.snap.reject_reason = TeachingBootRejectReason::ISOLATION_PROBE_MISSING; return r; }
    if (!sid_os_valid) { r.snap.reject_reason = TeachingBootRejectReason::INVALID_TEACHING_SID; return r; }
    if (!check_runtime_stage) { r.allow = true; r.snap.reject_reason = TeachingBootRejectReason::NONE; return r; }
    if (!isolation_passed) { r.snap.reject_reason = TeachingBootRejectReason::ISOLATION_CHECK_FAILED; return r; }
    r.snap.transport_isolated = true;
    if (!restricted_bind_ok) { r.snap.reject_reason = TeachingBootRejectReason::RESTRICTED_BIND_FAILED; return r; }
    r.snap.restricted_endpoint_bound = true;
    r.allow = true;
    r.snap.reject_reason = TeachingBootRejectReason::NONE;
    return r;
}

#ifdef _WIN32
struct WinLocalMem { void* p = nullptr; ~WinLocalMem() noexcept { if (p) ::LocalFree(p); } };
struct WinHandleGuard { HANDLE h = nullptr; ~WinHandleGuard() noexcept { if (h && h != INVALID_HANDLE_VALUE) ::CloseHandle(h); } };

bool QueryCurrentOwnerSidAndSession(std::wstring& out_sid, uint32_t& out_session) noexcept {
    out_sid.clear(); out_session = 0u;
    HANDLE raw_tok = nullptr;
    if (!::OpenProcessToken(::GetCurrentProcess(), TOKEN_QUERY, &raw_tok)) return false;
    WinHandleGuard tok{raw_tok};
    alignas(TOKEN_USER) unsigned char buf[sizeof(TOKEN_USER) + SECURITY_MAX_SID_SIZE]{}; DWORD cb = 0u;
    if (!::GetTokenInformation(tok.h, TokenUser, buf, static_cast<DWORD>(sizeof(buf)), &cb)) return false;
    LPWSTR raw_str = nullptr;
    if (!::ConvertSidToStringSidW(reinterpret_cast<const TOKEN_USER*>(buf)->User.Sid, &raw_str) || !raw_str) return false;
    WinLocalMem mg{raw_str}; out_sid.assign(raw_str);
    DWORD sess = 0u;
    if (!::GetTokenInformation(tok.h, TokenSessionId, &sess, sizeof(sess), &cb)) return false;
    out_session = static_cast<uint32_t>(sess);
    return true;
}

std::wstring ReadOptionalEnvW(const wchar_t* name) {
    wchar_t* raw = nullptr; std::size_t len = 0u;
    if (_wdupenv_s(&raw, &len, name) != 0 || !raw) return {};
    std::wstring out(raw); std::free(raw); return out;
}

bool RunDaemonCliSubprocess(const std::wstring& args, DWORD timeout_ms, DWORD& out_exit_code, std::string* out_stderr = nullptr) {
    out_exit_code = 0xFFFFFFFFu;
    if (out_stderr) out_stderr->clear();
    SECURITY_ATTRIBUTES sa{sizeof(SECURITY_ATTRIBUTES), nullptr, TRUE};
    HANDLE err_r = nullptr, err_w = nullptr;
    if (!::CreatePipe(&err_r, &err_w, &sa, 0u)) return false;
    WinHandleGuard hr{err_r}, hw{err_w};
    (void)::SetHandleInformation(err_r, HANDLE_FLAG_INHERIT, 0u);
    std::wstring cmd = L"\"" + std::filesystem::path(ROBOTCONTROLLER_DAEMON_EXE).wstring() + L"\" " + args;
    STARTUPINFOW si{}; si.cb = sizeof(si);
    si.dwFlags = STARTF_USESTDHANDLES;
    si.hStdInput = ::GetStdHandle(STD_INPUT_HANDLE);
    si.hStdOutput = ::GetStdHandle(STD_OUTPUT_HANDLE);
    si.hStdError = err_w;
    PROCESS_INFORMATION pi{};
    if (!::CreateProcessW(nullptr, cmd.data(), nullptr, nullptr, TRUE, CREATE_NO_WINDOW, nullptr, nullptr, &si, &pi)) return false;
    ::CloseHandle(err_w); hw.h = nullptr;
    WinHandleGuard h_thr{pi.hThread}, h_proc{pi.hProcess};
    std::string cap;
    std::thread reader([&]() {
        char buf[512]; DWORD n = 0u;
        while (::ReadFile(err_r, buf, sizeof(buf), &n, nullptr) && n > 0u) cap.append(buf, n);
    });
    const DWORD wr = ::WaitForSingleObject(pi.hProcess, timeout_ms);
    if (wr != WAIT_OBJECT_0) {
        (void)::TerminateProcess(pi.hProcess, 99u);
        (void)::WaitForSingleObject(pi.hProcess, 2000u);
        reader.join();
        return false;
    }
    reader.join();
    if (out_stderr) *out_stderr = std::move(cap);
    return ::GetExitCodeProcess(pi.hProcess, &out_exit_code) != FALSE;
}

HANDLE OpenPipeClientWithRetry(const std::wstring& pipe_name) noexcept {
    for (int i = 0; i < 150; ++i) {
        HANDLE c = ::CreateFileW(pipe_name.c_str(), TeachingRestrictedEndpoint::kTeachingPipeAccessMask, 0u,
                                 nullptr, OPEN_EXISTING, SECURITY_SQOS_PRESENT | SECURITY_IDENTIFICATION, nullptr);
        if (c != INVALID_HANDLE_VALUE) return c;
        const DWORD err = ::GetLastError();
        if (err != ERROR_PIPE_BUSY && err != ERROR_FILE_NOT_FOUND) return INVALID_HANDLE_VALUE;
        (void)::WaitNamedPipeW(pipe_name.c_str(), 10u);
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    return INVALID_HANDLE_VALUE;
}

std::atomic<bool> g_gen_g_hold{false};
std::atomic<bool> g_gen_g_held{false};

dataplane::DiskSpaceSample GenGShutdownHoldProbe(const std::filesystem::path&) noexcept {
    if (g_gen_g_hold.load(std::memory_order_acquire)) {
        g_gen_g_held.store(true, std::memory_order_release);
        for (int w = 0; w < 2000 && g_gen_g_hold.load(std::memory_order_acquire); ++w) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }
    return {100ULL << 30, 50ULL << 30, true};
}
#endif

// ==================== GROUP 1: UNIT & INTEGRATION TESTS ====================

TEST(TeachingBootPolicyUnit, AdditiveContractEnumStringsPurePolicyPrecedenceAndAuditDetection) {
    // 1. Default config invariants (100% backward compatible, fail-closed disabled by default).
    const ControllerDaemonConfig def{};
    EXPECT_FALSE(def.enable_ai_teaching_sim);
    EXPECT_FALSE(def.require_mastership);
    EXPECT_EQ(def.backend_desc.backend_kind, ControllerBackendKind::SIMULATED);
    EXPECT_EQ(def.backend_desc.execution_model, ExecutionModelKind::CYCLIC_SETPOINT);
    EXPECT_FALSE(def.backend_desc.hardware_validated);
    EXPECT_FALSE(static_cast<bool>(def.teaching_isolation_probe_fn));
    EXPECT_FALSE(static_cast<bool>(def.hmi_session_verifier_fn));

    // 2. Bounded ToString(TeachingBootRejectReason) across full uint8_t range 0..255.
    const std::array<const char*, 9> kExpected = {
        "NONE", "NON_SIM_BACKEND", "AUTH_CONFIG_MISSING", "AUTH_CONFIG_CORRUPT",
        "INVALID_TEACHING_SID", "INVALID_TEACHING_ENDPOINT_CONFIG",
        "ISOLATION_PROBE_MISSING", "ISOLATION_CHECK_FAILED", "RESTRICTED_BIND_FAILED"
    };
    for (unsigned i = 0u; i < 256u; ++i) {
        const char* s = ToString(static_cast<TeachingBootRejectReason>(i));
        ASSERT_NE(s, nullptr);
        if (i < kExpected.size()) EXPECT_STREQ(s, kExpected[i]);
        else EXPECT_STREQ(s, "UNKNOWN");
    }

    // 3. Raw BackendDescriptor check catches non-SIM, hardware_validated=true, and invalid raw enums BEFORE normalization.
    const std::array<BackendDescriptor, 6> bad_backends = {{
        {ControllerBackendKind::ETHERCAT_CIA402, ExecutionModelKind::CYCLIC_SETPOINT, false},
        {ControllerBackendKind::SMC606_STREAM, ExecutionModelKind::SEGMENT_STREAM, false},
        {ControllerBackendKind::SIMULATED, ExecutionModelKind::SEGMENT_STREAM, false},
        {ControllerBackendKind::SIMULATED, ExecutionModelKind::CYCLIC_SETPOINT, true},
        {static_cast<ControllerBackendKind>(99u), ExecutionModelKind::CYCLIC_SETPOINT, false},
        {ControllerBackendKind::SIMULATED, static_cast<ExecutionModelKind>(77u), false}
    }};
    for (const auto& b : bad_backends) {
        TeachingBootSnapshot snap{};
        EXPECT_FALSE(detail::EvaluateTeachingBootPolicyDecision(
            true, false, b, RoleAuthStatus::INVALID_CREDENTIALS, RoleAuthSource::NONE,
            true, true, true, true, true, true, true, true, snap));
        EXPECT_EQ(snap.reject_reason, TeachingBootRejectReason::NON_SIM_BACKEND);
        EXPECT_TRUE(snap.strict_mastership_enforced);
        EXPECT_FALSE(snap.sim_backend_verified);
        EXPECT_FALSE(snap.capability_enabled);
    }

    // 4. Auth status/source strictness: only INVALID_CREDENTIALS + NONE passes; OK or SIM_DEFAULT fails closed.
    TeachingBootSnapshot s_ok{}, s_sim{}, s_miss{}, s_cor{};
    EXPECT_FALSE(detail::EvaluateTeachingBootPolicyDecision(true, false, BackendDescriptor{}, RoleAuthStatus::OK, RoleAuthSource::CONFIGURED, true, true, true, true, true, true, true, true, s_ok));
    EXPECT_EQ(s_ok.reject_reason, TeachingBootRejectReason::AUTH_CONFIG_CORRUPT);
    EXPECT_FALSE(detail::EvaluateTeachingBootPolicyDecision(true, false, BackendDescriptor{}, RoleAuthStatus::INVALID_CREDENTIALS, RoleAuthSource::SIM_DEFAULT, true, true, true, true, true, true, true, true, s_sim));
    EXPECT_EQ(s_sim.reject_reason, TeachingBootRejectReason::AUTH_CONFIG_CORRUPT);
    EXPECT_FALSE(detail::EvaluateTeachingBootPolicyDecision(true, false, BackendDescriptor{}, RoleAuthStatus::CONFIG_REQUIRED_MISSING, RoleAuthSource::NONE, true, true, true, true, true, true, true, true, s_miss));
    EXPECT_EQ(s_miss.reject_reason, TeachingBootRejectReason::AUTH_CONFIG_MISSING);
    EXPECT_FALSE(detail::EvaluateTeachingBootPolicyDecision(true, false, BackendDescriptor{}, RoleAuthStatus::CONFIG_CORRUPT, RoleAuthSource::NONE, true, true, true, true, true, true, true, true, s_cor));
    EXPECT_EQ(s_cor.reject_reason, TeachingBootRejectReason::AUTH_CONFIG_CORRUPT);

    // 5. Full runtime pass STILL locks services_ready=false and capability_enabled=false even if services_ready_input=true.
    TeachingBootSnapshot s_full{};
    EXPECT_TRUE(detail::EvaluateTeachingBootPolicyDecision(
        true, false, BackendDescriptor{}, RoleAuthStatus::INVALID_CREDENTIALS, RoleAuthSource::NONE,
        true, true, true, true, true, true, true, true, s_full));
    EXPECT_EQ(s_full.reject_reason, TeachingBootRejectReason::NONE);
    EXPECT_TRUE(s_full.requested);
    EXPECT_TRUE(s_full.strict_mastership_enforced);
    EXPECT_TRUE(s_full.sim_backend_verified);
    EXPECT_TRUE(s_full.configured_auth_verified);
    EXPECT_TRUE(s_full.transport_isolated);
    EXPECT_TRUE(s_full.restricted_endpoint_bound);
    EXPECT_FALSE(s_full.services_ready);
    EXPECT_FALSE(s_full.capability_enabled);

    // 6. VerifyGenericEndpointIsolation: null, empty endpoints, bad SID, false, throwing, and true.
    int calls = 0;
    std::string seen_rep, seen_pub; std::wstring seen_sid;
    TeachingIsolationProbeFn good_probe = [&](std::string_view r, std::string_view p, std::wstring_view s) {
        ++calls; seen_rep.assign(r); seen_pub.assign(p); seen_sid.assign(s); return true;
    };
    TeachingIsolationProbeFn false_probe = [](std::string_view, std::string_view, std::wstring_view) { return false; };
    TeachingIsolationProbeFn throw_probe = [](std::string_view, std::string_view, std::wstring_view) -> bool { throw std::runtime_error("boom"); };
    EXPECT_FALSE(detail::VerifyGenericEndpointIsolation({}, "tcp://127.0.0.1:5001", "tcp://127.0.0.1:5002", kSyntheticValidSid));
    EXPECT_FALSE(detail::VerifyGenericEndpointIsolation(good_probe, "", "tcp://127.0.0.1:5002", kSyntheticValidSid));
    EXPECT_FALSE(detail::VerifyGenericEndpointIsolation(good_probe, "tcp://127.0.0.1:5001", "", kSyntheticValidSid));
    EXPECT_FALSE(detail::VerifyGenericEndpointIsolation(good_probe, "tcp://127.0.0.1:5001", "tcp://127.0.0.1:5002", L"S-1-5-18"));
    EXPECT_EQ(calls, 0);
    EXPECT_FALSE(detail::VerifyGenericEndpointIsolation(false_probe, "tcp://127.0.0.1:5001", "tcp://127.0.0.1:5002", kSyntheticValidSid));
    EXPECT_FALSE(detail::VerifyGenericEndpointIsolation(throw_probe, "tcp://127.0.0.1:5001", "tcp://127.0.0.1:5002", kSyntheticValidSid));
    EXPECT_TRUE(detail::VerifyGenericEndpointIsolation(good_probe, "tcp://127.0.0.1:5001", "tcp://127.0.0.1:5002", kSyntheticValidSid));
    EXPECT_EQ(calls, 1);
    EXPECT_EQ(seen_rep, "tcp://127.0.0.1:5001");
    EXPECT_EQ(seen_pub, "tcp://127.0.0.1:5002");
    EXPECT_EQ(seen_sid, kSyntheticValidSid);

    // 7. Safeguard B4: HasTeachingAuditFailure detects LOG_ERROR, malformed JSON, AND silent second-expiry audit drops!
    const std::string ok_unsupported = R"({"schema_version":"ipc/1.2","type":"ERROR","correlation_id":"c1","ts_ms":1,"payload":{"ok":false,"error_code":"UNSUPPORTED_COMMAND","detail":"teaching_rpc_not_yet_implemented"}})";
    const std::string err_ui_log = R"({"schema_version":"ipc/1.2","type":"ERROR","correlation_id":"c1","ts_ms":1,"payload":{"ok":false,"error_code":"LOG_ERROR","detail":"ui_event_log_failed"}})";
    const std::string err_exp_log = R"({"schema_version":"ipc/1.2","type":"ERROR","correlation_id":"c1","ts_ms":1,"payload":{"ok":false,"error_code":"LOG_ERROR","detail":"mastership_expiry_log_failed"}})";
    EXPECT_FALSE(detail::HasTeachingAuditFailure(ok_unsupported, true, 0ULL, 0ULL, 10u, 11u));
    EXPECT_FALSE(detail::HasTeachingAuditFailure(ok_unsupported, true, 3ULL, 4ULL, 10u, 12u));  // 1 expiry + 1 request = +2 UI events
    EXPECT_TRUE(detail::HasTeachingAuditFailure(ok_unsupported, false, 0ULL, 1ULL, 0u, 0u));    // M-R2-04: absent/closed logger MUST fail closed!
    EXPECT_TRUE(detail::HasTeachingAuditFailure(ok_unsupported, true, 3ULL, 4ULL, 10u, 11u));   // silent 2nd expiry audit drop!
    EXPECT_TRUE(detail::HasTeachingAuditFailure(ok_unsupported, true, 0ULL, 0ULL, 10u, 10u));   // missing request audit event
    EXPECT_TRUE(detail::HasTeachingAuditFailure(err_ui_log, true, 0ULL, 0ULL, 10u, 11u));       // explicit ui_event_log_failed
    EXPECT_TRUE(detail::HasTeachingAuditFailure(err_exp_log, true, 0ULL, 1ULL, 10u, 12u));      // explicit mastership_expiry_log_failed
    EXPECT_TRUE(detail::HasTeachingAuditFailure(err_ui_log, false, 0ULL, 0ULL, 0u, 0u));        // LOG_ERROR even without open logger
    EXPECT_TRUE(detail::HasTeachingAuditFailure("", true, 0ULL, 0ULL, 0u, 1u));                 // empty response
    EXPECT_TRUE(detail::HasTeachingAuditFailure("{bad", true, 0ULL, 0ULL, 0u, 1u));             // malformed response

    // 8. Real production RunAuditedTeachingCallback + IpcDispatcher + ControlAuthorityManager + SessionEventLogger (B-02 + B4 + M-07):
    // Exercises normal dispatch, silent 2nd-expiry audit drop, explicit LOG_ERROR, D1 sync failure, throwing dispatch, and pre-entry drain guard.
    {
        static std::atomic<int> s_auth_clk_step{0};
        static std::atomic<bool> s_fail_next_log_after_2nd_expiry{false};
        static std::atomic<bool> s_force_log_fail{false};
        static std::atomic<uint64_t> s_log_ts{1000000ULL};
        s_auth_clk_step.store(0, std::memory_order_relaxed);
        s_fail_next_log_after_2nd_expiry.store(false, std::memory_order_relaxed);
        s_force_log_fail.store(false, std::memory_order_relaxed);
        s_log_ts.store(1000000ULL, std::memory_order_relaxed);
        auto auth_clk = []() noexcept -> uint64_t {
            const int step = s_auth_clk_step.fetch_add(1, std::memory_order_relaxed);
            if (step < 13) return 1000000000ULL;
            if (step == 13) s_fail_next_log_after_2nd_expiry.store(true, std::memory_order_release);
            return 2000000000ULL;
        };
        auto log_clk = []() noexcept -> uint64_t {
            if (s_force_log_fail.load(std::memory_order_acquire) ||
                s_fail_next_log_after_2nd_expiry.exchange(false, std::memory_order_acq_rel)) return 1ULL;
            return s_log_ts.fetch_add(1000000ULL, std::memory_order_relaxed);
        };
        const auto b4_dir = MakeScratchDir("b4_second_expiry");
        ScratchCleanup b4_clean{b4_dir};
        dataplane::SessionEventLogger slog(b4_dir / "data", log_clk);
        ASSERT_EQ(slog.OpenSession({"b4_sess", "unconfigured", "torch", "op", "", 0, true}), dataplane::LogStatus::OK);
        adapters::MailboxFeedbackPort fb;
        jobs::MotionSimRunner runner(fb, &slog, 250000000ULL);
        jobs::JobManager jm(runner);
        IpcDispatcher disp(runner, jm, {ROBOTCONTROLLER_FIXTURE_DIR, b4_dir / "jobs", {}}, &slog);
        disp.ControlAuthority().SetClockForTest(auth_clk);
        disp.SetControlAuthorityPolicy({ControlAuthorityPolicyMode::STRICT_MASTERSHIP_REQUIRED, 250u});
        auto call_raw = +[](void* c, std::string_view r) -> std::string { return static_cast<IpcDispatcher*>(c)->HandleRawRequest(std::string(r)); };
        struct SyncState { int calls = 0; bool ret = true; } sync_st{};
        auto sync_fn = +[](void* c, uint64_t) noexcept -> bool { auto* s = static_cast<SyncState*>(c); ++s->calls; return s->ret; };

        // 8a. Silent 2nd-expiry audit drop inside PreCheckAndHandle caught by production RunAuditedTeachingCallback (wipes non-LOG_ERROR resp, latches log_faulted & stop_req, returns false!).
        // Step map: 10=RunAudited Snapshot, 11=HandleIngress CheckExpiry, 12=EvaluateGeneric Snapshot, 13=PreCheckAndHandle check#2!
        const auto acq_raw = disp.HandleRawRequest(R"({"schema_version":"ipc/1.2","type":"ACQUIRE_CONTROL_MASTERSHIP","correlation_id":"b4a","ts_ms":1,"payload":{"client_id":"hmi_1","client_kind":"HMI_KUKA","lease_ttl_ms":250}})");
        ASSERT_EQ(nlohmann::json::parse(acq_raw, nullptr, false).value("type", ""), "CONTROL_MASTERSHIP_ACQUIRED");
        const uint64_t exp_before = disp.ControlAuthority().Snapshot().expiry_count;
        const std::size_t ui_before = slog.CurrentSummary().ui_events;
        s_auth_clk_step.store(10, std::memory_order_release);
        bool draining = false, ep_faulted = false, log_faulted = false; std::atomic<bool> stop_req{false}; std::string resp;
        const bool ok_2nd = detail::RunAuditedTeachingCallback(
            &disp.ControlAuthority(), &slog, 0ULL, sync_fn, &sync_st, draining, ep_faulted, log_faulted, stop_req,
            call_raw, &disp, R"({"schema_version":"ipc/1.2","type":"GET_TEACHING_CAPABILITIES","correlation_id":"b4b","ts_ms":2,"payload":{}})", resp);
        EXPECT_FALSE(ok_2nd);
        EXPECT_TRUE(log_faulted);
        EXPECT_TRUE(stop_req.load());
        EXPECT_TRUE(resp.empty());
        EXPECT_EQ(sync_st.calls, 1);
        EXPECT_EQ(disp.ControlAuthority().Snapshot().expiry_count, exp_before + 1ULL);
        EXPECT_EQ(slog.CurrentSummary().ui_events, ui_before + 1u);

        // 8b. Explicit LOG_ERROR from dispatcher latches log_faulted + stop_req AND preserves explicit LOG_ERROR response for wire delivery.
        log_faulted = false; stop_req.store(false); resp.clear(); sync_st = {};
        s_force_log_fail.store(true, std::memory_order_release);
        const bool ok_explicit = detail::RunAuditedTeachingCallback(
            &disp.ControlAuthority(), &slog, 0ULL, sync_fn, &sync_st, draining, ep_faulted, log_faulted, stop_req,
            call_raw, &disp, R"({"schema_version":"ipc/1.2","type":"PING","correlation_id":"b4c","ts_ms":3,"payload":{}})", resp);
        s_force_log_fail.store(false, std::memory_order_release);
        EXPECT_TRUE(ok_explicit);
        EXPECT_TRUE(log_faulted);
        EXPECT_TRUE(stop_req.load());
        EXPECT_EQ(nlohmann::json::parse(resp, nullptr, false)["payload"].value("error_code", ""), "LOG_ERROR");

        // 8c. D1 sync failure with non-LOG_ERROR reply latches log_faulted + stop_req, wipes resp, returns false.
        log_faulted = false; stop_req.store(false); resp.clear(); sync_st = {0, false};
        const bool ok_d1 = detail::RunAuditedTeachingCallback(
            &disp.ControlAuthority(), &slog, 0ULL, sync_fn, &sync_st, draining, ep_faulted, log_faulted, stop_req,
            call_raw, &disp, R"({"schema_version":"ipc/1.2","type":"PING","correlation_id":"b4d","ts_ms":4,"payload":{}})", resp);
        EXPECT_FALSE(ok_d1); EXPECT_TRUE(log_faulted); EXPECT_TRUE(stop_req.load()); EXPECT_TRUE(resp.empty()); EXPECT_EQ(sync_st.calls, 1);

        // 8d. B-02: Exception thrown during audited dispatch attempts D1 sync, wipes resp, latches log_faulted + stop_req, returns false!
        log_faulted = false; stop_req.store(false); resp = "stale_secret"; sync_st = {0, true};
        auto throw_fn = +[](void*, std::string_view) -> std::string { throw std::runtime_error("dispatch_oom"); };
        const bool ok_thr = detail::RunAuditedTeachingCallback(
            &disp.ControlAuthority(), &slog, 0ULL, sync_fn, &sync_st, draining, ep_faulted, log_faulted, stop_req,
            throw_fn, nullptr, "{}", resp);
        EXPECT_FALSE(ok_thr); EXPECT_TRUE(log_faulted); EXPECT_TRUE(stop_req.load()); EXPECT_TRUE(resp.empty()); EXPECT_EQ(sync_st.calls, 1);

        // 8e. Pre-entry guard (draining/ep_faulted/stop_req) skips dispatch cleanly without latching log_faulted.
        log_faulted = false; stop_req.store(false); draining = true; sync_st = {};
        EXPECT_FALSE(detail::RunAuditedTeachingCallback(&disp.ControlAuthority(), &slog, 0ULL, sync_fn, &sync_st, draining, ep_faulted, log_faulted, stop_req, throw_fn, nullptr, "{}", resp));
        EXPECT_FALSE(log_faulted); EXPECT_FALSE(stop_req.load()); EXPECT_EQ(sync_st.calls, 0);

        // 8f. M-R2-03, m-R3-02 & m-R4-04: Malformed JSON, non-object JSON, empty replies, contradictory/incomplete LOG_ERROR envelopes, AND non-ERROR types carrying LOG_ERROR MUST be wiped and rejected fail-closed even with healthy audit counts!
        draining = false;
        for (const char* bad_reply : {
                 "{corrupt", "123", "\"leaked\"", "",
                 R"({"type":"ERROR","payload":{"error_code":"LOG_ERROR"}})",
                 R"({"schema_version":"ipc/1.2","type":"ERROR","correlation_id":"c1","ts_ms":1,"payload":{"ok":true,"error_code":"LOG_ERROR"}})",
                 R"({"schema_version":"ipc/9.9","type":"ERROR","correlation_id":"c1","ts_ms":1,"payload":{"ok":false,"error_code":"LOG_ERROR"}})",
                 R"({"schema_version":"ipc/1.2","type":"PONG","correlation_id":"c1","ts_ms":1,"payload":{"ok":true,"error_code":"LOG_ERROR"}})"}) {
            log_faulted = false; stop_req.store(false); resp = "sentinel"; sync_st = {0, true};
            struct BadCtx { const char* s; IpcDispatcher* d; } bctx{bad_reply, &disp};
            // Exercise a real audited request first so ui_events advances (+1) and audit counts are healthy — proving classification itself drives fail-closed rejection (m-R4-04)!
            auto bad_fn = +[](void* c, std::string_view) -> std::string {
                auto* x = static_cast<BadCtx*>(c);
                (void)x->d->HandleRawRequest(R"({"schema_version":"ipc/1.2","type":"PING","correlation_id":"b4f","ts_ms":5,"payload":{}})");
                return std::string(x->s);
            };
            EXPECT_FALSE(detail::RunAuditedTeachingCallback(&disp.ControlAuthority(), &slog, 0ULL, sync_fn, &sync_st, draining, ep_faulted, log_faulted, stop_req, bad_fn, &bctx, "{}", resp)) << bad_reply;
            EXPECT_TRUE(resp.empty()) << bad_reply;
            EXPECT_TRUE(log_faulted) << bad_reply;
            EXPECT_TRUE(stop_req.load()) << bad_reply;
        }

        // 8g. M-R2-04: Absent (nullptr) or closed SessionEventLogger blocks restricted teaching dispatch BEFORE entry and latches fail-closed!
        (void)slog.CloseSession();
        for (dataplane::SessionEventLogger* bad_log : {static_cast<dataplane::SessionEventLogger*>(nullptr), &slog}) {
            log_faulted = false; stop_req.store(false); resp = "keep"; sync_st = {};
            int disp_calls = 0;
            auto count_fn = +[](void* c, std::string_view) -> std::string { ++(*static_cast<int*>(c)); return R"({"type":"PONG"})"; };
            EXPECT_FALSE(detail::RunAuditedTeachingCallback(&disp.ControlAuthority(), bad_log, 0ULL, sync_fn, &sync_st, draining, ep_faulted, log_faulted, stop_req, count_fn, &disp_calls, "{}", resp));
            EXPECT_EQ(disp_calls, 0);
            EXPECT_TRUE(log_faulted);
            EXPECT_TRUE(stop_req.load());
        }
    }

    // 9. M-06 & m-R2-03: Deterministic poll decision matrix covering ALL 7 enum values + unknown enum + REAL production 8-step burst pump!
    {
        auto check_step = [](TeachingPollResult r, bool init_drain, bool exp_drain, bool exp_act, bool exp_stop, bool exp_flt, bool exp_cont, bool exp_req) {
            bool dr = init_drain, act = false, stp = false, flt = false, cnt = false, rqs = false;
            detail::StepTeachingPollDecision(r, dr, act, stp, flt, cnt, rqs);
            EXPECT_EQ(dr, exp_drain) << static_cast<int>(r);
            EXPECT_EQ(act, exp_act) << static_cast<int>(r);
            EXPECT_EQ(stp, exp_stop) << static_cast<int>(r);
            EXPECT_EQ(flt, exp_flt) << static_cast<int>(r);
            EXPECT_EQ(cnt, exp_cont) << static_cast<int>(r);
            EXPECT_EQ(rqs, exp_req) << static_cast<int>(r);
        };
        check_step(TeachingPollResult::IDLE,     false, false, false, false, false, false, false);
        check_step(TeachingPollResult::PROGRESS, false, false, false, false, false, true,  false);
        check_step(TeachingPollResult::REPLIED,  false, false, true,  false, false, true,  false);
        check_step(TeachingPollResult::REJECTED, false, false, true,  false, false, false, false);
        check_step(TeachingPollResult::STOPPING, false, true,  false, false, false, false, false);
        check_step(TeachingPollResult::STOPPED,  true,  false, false, true,  false, false, false);
        check_step(TeachingPollResult::FAULT,    false, true,  false, false, true,  false, true);
        check_step(static_cast<TeachingPollResult>(99u), false, true, false, false, true, false, true);
        // Exercise the REAL production PumpTeachingDefaultBurst against continuous PROGRESS -> MUST execute exactly 8 steps!
        struct PumpCtx { std::size_t polls = 0u, req_stops = 0u; TeachingPollResult ret = TeachingPollResult::PROGRESS; } pctx{};
        auto poll_fn = +[](void* c) noexcept -> TeachingPollResult { auto* p = static_cast<PumpCtx*>(c); ++p->polls; return p->ret; };
        auto rstop_fn = +[](void* c) noexcept { ++static_cast<PumpCtx*>(c)->req_stops; };
        bool dr = false, act = false, stp = false, flt = false;
        detail::PumpTeachingDefaultBurst(poll_fn, &pctx, rstop_fn, dr, act, stp, flt);
        EXPECT_EQ(pctx.polls, 8u); EXPECT_EQ(pctx.req_stops, 0u); EXPECT_FALSE(flt); EXPECT_FALSE(dr);
        pctx = {0u, 0u, TeachingPollResult::FAULT};
        detail::PumpTeachingDefaultBurst(poll_fn, &pctx, rstop_fn, dr, act, stp, flt);
        EXPECT_EQ(pctx.polls, 1u); EXPECT_EQ(pctx.req_stops, 1u); EXPECT_TRUE(flt); EXPECT_TRUE(dr);
    }

    // 10. M-R3-02 & m-R2-01: Two-phase StageExclusiveTempFile + PublishStagedTempNoReplace enforces exclusive tmp, no-replace destination, zero leftover .tmp on failure, and clean atomic publish.
    {
        const auto rf_dir = MakeScratchDir("atomic_rf");
        ScratchCleanup rf_clean{rf_dir};
        const auto dst = rf_dir / "ready.json", tmp = rf_dir / "ready.json.tmp";
        { std::ofstream out(dst, std::ios::binary | std::ios::trunc); out << R"({"sentinel":"keep"})"; }
        ASSERT_TRUE(detail::StageExclusiveTempFile(tmp, R"({"sentinel":"overwrite"})"));
        EXPECT_TRUE(std::filesystem::exists(tmp));
        // Exclusive temp creation rejects collision with existing .tmp.
        EXPECT_FALSE(detail::StageExclusiveTempFile(tmp, "{}"));
        // No-replace publish fails against occupied destination, preserves sentinel, and deletes .tmp!
        EXPECT_FALSE(detail::PublishStagedTempNoReplace(tmp, dst));
        EXPECT_FALSE(std::filesystem::exists(tmp));
        EXPECT_EQ(ReadJsonFile(dst).value("sentinel", ""), "keep");
        // Fresh destination publishes atomically and leaves no .tmp behind.
        const auto fresh = rf_dir / "fresh.json";
        ASSERT_TRUE(detail::StageExclusiveTempFile(tmp, R"({"ok":true})"));
        EXPECT_TRUE(detail::PublishStagedTempNoReplace(tmp, fresh));
        EXPECT_FALSE(std::filesystem::exists(tmp));
        EXPECT_TRUE(ReadJsonFile(fresh).value("ok", false));
    }
}

TEST(TeachingBootPolicyUnit, DaemonHostLegacyCompatRequireMastershipAndHmiVerifierInjection) {
    const auto base = MakeScratchDir("legacy_and_strict");
    ScratchCleanup cleanup{base};

    // Row 1 (§4.6): Legacy default keeps COMPAT_LEASE_ACTIVATED, 5-field ready_file (D3-A), capability_enabled=false.
    {
        auto cfg = MakeBaseDaemonCfg(base / "legacy");
        cfg.ready_file = base / "legacy" / "ready.json";
        ControllerDaemonHost host(cfg);
        ASSERT_EQ(host.StartAsync(), DaemonStatus::OK);
        const auto boot = host.TeachingBootState();
        EXPECT_FALSE(boot.requested);
        EXPECT_FALSE(boot.strict_mastership_enforced);
        EXPECT_FALSE(boot.restricted_endpoint_bound);
        EXPECT_FALSE(boot.services_ready);
        EXPECT_FALSE(boot.capability_enabled);
        EXPECT_EQ(boot.reject_reason, TeachingBootRejectReason::NONE);
        EXPECT_TRUE(host.BoundTeachingPipeName().empty());

        const auto ready_j = ReadJsonFile(cfg.ready_file);
        ASSERT_TRUE(ready_j.is_object());
        EXPECT_EQ(ready_j.size(), 5u);
        EXPECT_EQ(ready_j.value("schema_version", ""), "daemon-ready/0.1");
        EXPECT_EQ(ready_j.value("rep_endpoint", ""), host.BoundRepEndpoint());
        EXPECT_EQ(ready_j.value("pub_endpoint", ""), host.BoundPubEndpoint());
        EXPECT_TRUE(ready_j.contains("session_id") && ready_j.contains("pid"));

        zmq::context_t ctx(1); zmq::socket_t req(ctx, zmq::socket_type::req);
        req.set(zmq::sockopt::linger, 0); req.set(zmq::sockopt::rcvtimeo, 2500);
        req.connect(host.BoundRepEndpoint());
        const auto st = SendZmqReq(req, {{"schema_version", "ipc/1.2"}, {"type", "GET_CONTROL_AUTHORITY_STATE"}, {"correlation_id", "l1"}, {"ts_ms", 1}, {"payload", nlohmann::json::object()}});
        ASSERT_EQ(st.value("type", ""), "CONTROL_AUTHORITY_STATE");
        EXPECT_FALSE(st["payload"].value("mastership_strict_mode", true));
        // Privileged HMI teaching RPC fails closed when hmi_session_verifier_fn is omitted.
        const auto priv = SendZmqReq(req, {{"schema_version", "ipc/1.2"}, {"type", "BEGIN_TEACHING_APPROVAL"}, {"correlation_id", "l2"}, {"ts_ms", 2}, {"client_kind", "HMI_KUKA"}, {"client_id", "kuka_1"}, {"payload", nlohmann::json::object()}});
        EXPECT_EQ(priv["payload"].value("error_code", ""), "IDENTITY_MISMATCH");
        ASSERT_EQ(host.Stop(), DaemonStatus::OK);
    }

    // Row 2 (§4.6): --require-mastership enforces STRICT without enabling teaching, and forwards hmi_session_verifier_fn.
    {
        auto cfg = MakeBaseDaemonCfg(base / "strict");
        cfg.require_mastership = true;
        cfg.hmi_session_verifier_fn = [](std::string_view, std::string_view, IngressPrincipal& out) {
            out = {AuthorityClientKind::HMI_KUKA, "kuka_1", "sess_kuka_verified_01"};
            return true;
        };
        ControllerDaemonHost host(cfg);
        ASSERT_EQ(host.StartAsync(), DaemonStatus::OK);
        const auto boot = host.TeachingBootState();
        EXPECT_FALSE(boot.requested);
        EXPECT_TRUE(boot.strict_mastership_enforced);
        EXPECT_FALSE(boot.restricted_endpoint_bound);
        EXPECT_FALSE(boot.capability_enabled);

        zmq::context_t ctx(1); zmq::socket_t req(ctx, zmq::socket_type::req);
        req.set(zmq::sockopt::linger, 0); req.set(zmq::sockopt::rcvtimeo, 2500);
        req.connect(host.BoundRepEndpoint());
        const auto st = SendZmqReq(req, {{"schema_version", "ipc/1.2"}, {"type", "GET_CONTROL_AUTHORITY_STATE"}, {"correlation_id", "s1"}, {"ts_ms", 1}, {"payload", nlohmann::json::object()}});
        ASSERT_EQ(st.value("type", ""), "CONTROL_AUTHORITY_STATE");
        EXPECT_TRUE(st["payload"].value("mastership_strict_mode", false));
        // Mutator without lease denied under strict mode.
        const auto denied = SendZmqReq(req, {{"schema_version", "ipc/1.2"}, {"type", "SET_SPEED_OVERRIDE"}, {"correlation_id", "s2"}, {"ts_ms", 2}, {"payload", {{"override_pct", 0.5}}}});
        EXPECT_EQ(denied["payload"].value("error_code", ""), "CONTROL_AUTHORITY_DENIED");
        // Acquire lease as kuka_1, then verify injected hmi_session_verifier_fn reaches SH03 boundary (UNSUPPORTED_COMMAND, not IDENTITY_MISMATCH).
        const auto acq = SendZmqReq(req, {{"schema_version", "ipc/1.2"}, {"type", "ACQUIRE_CONTROL_MASTERSHIP"}, {"correlation_id", "s3"}, {"ts_ms", 3}, {"payload", {{"client_id", "kuka_1"}, {"client_kind", "HMI_KUKA"}, {"lease_ttl_ms", 2000}}}});
        ASSERT_EQ(acq.value("type", ""), "CONTROL_MASTERSHIP_ACQUIRED");
        const std::string tok = acq["payload"].value("lease_token", "");
        const auto priv = SendZmqReq(req, {{"schema_version", "ipc/1.2"}, {"type", "BEGIN_TEACHING_APPROVAL"}, {"correlation_id", "s4"}, {"ts_ms", 4}, {"client_kind", "HMI_KUKA"}, {"client_id", "kuka_1"}, {"mastership_token", tok}, {"payload", nlohmann::json::object()}});
        EXPECT_EQ(priv["payload"].value("error_code", ""), "UNSUPPORTED_COMMAND");
        ASSERT_EQ(host.Stop(), DaemonStatus::OK);
    }
}

TEST(TeachingBootPolicyUnit, DaemonHostTeachingPrecheckGatesAndActivationHelpers) {
    const auto base = MakeScratchDir("precheck_gates");
    ScratchCleanup cleanup{base};
    const TeachingIsolationProbeFn ok_probe = [](std::string_view, std::string_view, std::wstring_view) { return true; };

    auto assert_rejected = [](ControllerDaemonConfig cfg, TeachingBootRejectReason expected) {
        ControllerDaemonHost host(std::move(cfg));
        EXPECT_EQ(host.StartAsync(), DaemonStatus::INVALID_CONFIG) << ToString(expected);
        const auto snap = host.TeachingBootState();
        EXPECT_TRUE(snap.requested);
        EXPECT_TRUE(snap.strict_mastership_enforced);
        EXPECT_EQ(snap.reject_reason, expected);
        EXPECT_FALSE(snap.restricted_endpoint_bound);
        EXPECT_FALSE(snap.services_ready);
        EXPECT_FALSE(snap.capability_enabled);
        EXPECT_TRUE(host.BoundRepEndpoint().empty());
        EXPECT_TRUE(host.BoundTeachingPipeName().empty());
    };

    // Row 4 (§4.6): Non-SIM backends & hardware_validated=true rejected before ZMQ/ready_file.
    {
        auto cfg = MakeBaseDaemonCfg(base / "nonsim");
        cfg.ready_file = base / "nonsim" / "ready.json";
        cfg.enable_ai_teaching_sim = true;
        cfg.backend_desc = {ControllerBackendKind::ETHERCAT_CIA402, ExecutionModelKind::CYCLIC_SETPOINT, false};
        cfg.teaching_endpoint.teaching_user_sid = std::wstring(kSyntheticValidSid);
        cfg.teaching_isolation_probe_fn = ok_probe;
        assert_rejected(cfg, TeachingBootRejectReason::NON_SIM_BACKEND);
        EXPECT_FALSE(std::filesystem::exists(cfg.ready_file));
        cfg.backend_desc = {ControllerBackendKind::SIMULATED, ExecutionModelKind::CYCLIC_SETPOINT, true};
        assert_rejected(cfg, TeachingBootRejectReason::NON_SIM_BACKEND);
        cfg.backend_desc = {static_cast<ControllerBackendKind>(200u), ExecutionModelKind::CYCLIC_SETPOINT, false};
        assert_rejected(cfg, TeachingBootRejectReason::NON_SIM_BACKEND);
    }

    // Row 5 (§4.6): Missing auth_roles.json (forbids SIM_DEFAULT) -> AUTH_CONFIG_MISSING (both fallback & explicit tools_dir).
    {
        auto cfg = MakeBaseDaemonCfg(base / "noauth");
        cfg.ready_file = base / "noauth" / "ready.json";
        cfg.enable_ai_teaching_sim = true;
        cfg.teaching_endpoint.teaching_user_sid = std::wstring(kSyntheticValidSid);
        cfg.teaching_isolation_probe_fn = ok_probe;
        assert_rejected(cfg, TeachingBootRejectReason::AUTH_CONFIG_MISSING);
        EXPECT_FALSE(std::filesystem::exists(cfg.ready_file));
        cfg.tools_dir = base / "noauth_explicit_tools";
        std::filesystem::create_directories(cfg.tools_dir);
        assert_rejected(cfg, TeachingBootRejectReason::AUTH_CONFIG_MISSING);
    }

    // Corrupt auth_roles.json (malformed, BOM, traversal) -> AUTH_CONFIG_CORRUPT.
    {
        auto cfg = MakeBaseDaemonCfg(base / "corrupt_auth");
        cfg.enable_ai_teaching_sim = true;
        cfg.teaching_endpoint.teaching_user_sid = std::wstring(kSyntheticValidSid);
        cfg.teaching_isolation_probe_fn = ok_probe;
        const auto auth_dir = cfg.jobs_dir / "tools" / "auth";
        std::filesystem::create_directories(auth_dir);
        { std::ofstream out(auth_dir / "auth_roles.json", std::ios::binary | std::ios::trunc); out << "{broken"; }
        assert_rejected(cfg, TeachingBootRejectReason::AUTH_CONFIG_CORRUPT);
        cfg.tools_dir = base / "corrupt_auth" / ".." / "escape";
        assert_rejected(cfg, TeachingBootRejectReason::AUTH_CONFIG_CORRUPT);
    }

    // Valid PBKDF2 auth_roles.json -> test endpoint bounds, SID syntax, missing probe, and OS SID rejection!
    const auto vbase = base / "valid_auth";
    auto vcfg = MakeBaseDaemonCfg(vbase);
    ASSERT_TRUE(WriteValidAuthRolesConfig(vcfg.jobs_dir / "tools"));
    vcfg.ready_file = vbase / "ready.json";
    vcfg.enable_ai_teaching_sim = true;
    vcfg.teaching_endpoint.teaching_user_sid = std::wstring(kSyntheticValidSid);
    vcfg.teaching_isolation_probe_fn = ok_probe;

    // Invalid timeouts & suffix -> INVALID_TEACHING_ENDPOINT_CONFIG.
    {
        auto c = vcfg; c.teaching_endpoint.frame_timeout_ms = 49u; assert_rejected(c, TeachingBootRejectReason::INVALID_TEACHING_ENDPOINT_CONFIG);
        c = vcfg; c.teaching_endpoint.frame_timeout_ms = 60001u; assert_rejected(c, TeachingBootRejectReason::INVALID_TEACHING_ENDPOINT_CONFIG);
        c = vcfg; c.teaching_endpoint.idle_timeout_ms = c.teaching_endpoint.frame_timeout_ms - 1u; assert_rejected(c, TeachingBootRejectReason::INVALID_TEACHING_ENDPOINT_CONFIG);
        c = vcfg; c.teaching_endpoint.idle_timeout_ms = 300001u; assert_rejected(c, TeachingBootRejectReason::INVALID_TEACHING_ENDPOINT_CONFIG);
        c = vcfg; c.teaching_endpoint.instance_suffix = L"bad_suffix!"; assert_rejected(c, TeachingBootRejectReason::INVALID_TEACHING_ENDPOINT_CONFIG);
        c = vcfg; c.teaching_endpoint.instance_suffix = std::wstring(33u, L'a'); assert_rejected(c, TeachingBootRejectReason::INVALID_TEACHING_ENDPOINT_CONFIG);
        // M-R2-04: Teaching mode MUST reject empty data_root (mandatory audit sink required).
        c = vcfg; c.data_root.clear(); assert_rejected(c, TeachingBootRejectReason::INVALID_TEACHING_ENDPOINT_CONFIG);
        EXPECT_FALSE(std::filesystem::exists(c.ready_file));
    }
    // Invalid SID syntax -> INVALID_TEACHING_SID.
    {
        auto c = vcfg; c.teaching_endpoint.teaching_user_sid.clear(); assert_rejected(c, TeachingBootRejectReason::INVALID_TEACHING_SID);
        c = vcfg; c.teaching_endpoint.teaching_user_sid = L"S-1-5-18"; assert_rejected(c, TeachingBootRejectReason::INVALID_TEACHING_SID);
        c = vcfg; c.teaching_endpoint.teaching_user_sid = L"S-1-5-21-1-2-3-500"; assert_rejected(c, TeachingBootRejectReason::INVALID_TEACHING_SID);
    }
    // Missing isolation probe -> ISOLATION_PROBE_MISSING (zero ZMQ bind / zero ready_file).
    {
        auto c = vcfg; c.teaching_isolation_probe_fn = {};
        assert_rejected(c, TeachingBootRejectReason::ISOLATION_PROBE_MISSING);
        EXPECT_FALSE(std::filesystem::exists(c.ready_file));
    }
    // Synthetic non-existent SID & same-owner SID -> INVALID_TEACHING_SID (zero production bypass).
    {
        assert_rejected(vcfg, TeachingBootRejectReason::INVALID_TEACHING_SID);
#ifdef _WIN32
        std::wstring owner_sid; uint32_t win_sess = 0u;
        ASSERT_TRUE(QueryCurrentOwnerSidAndSession(owner_sid, win_sess));
        auto c_same = vcfg; c_same.teaching_endpoint.teaching_user_sid = owner_sid;
        assert_rejected(c_same, TeachingBootRejectReason::INVALID_TEACHING_SID);
#endif
    }
    // Direct activation helper tests (always execute even on single-account CI machines!):
    // M1 stop-before-probe, stop-during-probe, B2 false/throw probe, M2 mid-boot auth delete/non-strict store, bind fail.
    {
        RoleAuthStore live_store{}; live_store.SetRequireConfiguredAuth(true);
        const auto troot = vcfg.jobs_dir / "tools";
        auto noop_h = [](const TeachingPeerIdentity&, std::string_view, std::string&) { return false; };

        // 1. Pre-stop suppresses probe & bind cleanly.
        {
            std::atomic<bool> stop_req{true}; bool probe_called = false, early_stop = false;
            auto c = vcfg; c.teaching_isolation_probe_fn = [&](std::string_view, std::string_view, std::wstring_view) { probe_called = true; return true; };
            std::unique_ptr<TeachingRestrictedEndpoint> ep; TeachingBootSnapshot snap{};
            EXPECT_EQ(detail::ActivateTeachingEndpointOnOwner(c, live_store, troot, "tcp://127.0.0.1:5001", "tcp://127.0.0.1:5002", stop_req, noop_h, ep, snap, early_stop), DaemonStatus::OK);
            EXPECT_TRUE(early_stop); EXPECT_FALSE(probe_called); EXPECT_EQ(ep, nullptr); EXPECT_FALSE(snap.restricted_endpoint_bound);
        }
        // 2. Single synchronized stop (both internal stop_req AND external_stop_flag M-R3-03) during probe suppresses pipe bind cleanly (M1).
        for (bool use_ext : {false, true}) {
            std::atomic<bool> stop_req{false}, ext_stop{false}; bool early_stop = false;
            auto c = vcfg;
            if (use_ext) c.external_stop_flag = &ext_stop;
            c.teaching_isolation_probe_fn = [&](std::string_view, std::string_view, std::wstring_view) {
                if (use_ext) ext_stop.store(true, std::memory_order_release);
                else stop_req.store(true, std::memory_order_release);
                return true;
            };
            std::unique_ptr<TeachingRestrictedEndpoint> ep; TeachingBootSnapshot snap{};
            EXPECT_EQ(detail::ActivateTeachingEndpointOnOwner(c, live_store, troot, "tcp://127.0.0.1:5001", "tcp://127.0.0.1:5002", stop_req, noop_h, ep, snap, early_stop), DaemonStatus::OK);
            EXPECT_TRUE(early_stop); EXPECT_EQ(ep, nullptr); EXPECT_FALSE(snap.restricted_endpoint_bound);
        }
        // 3. False and throwing probes -> INVALID_CONFIG / ISOLATION_CHECK_FAILED (Row 6 §4.6).
        for (bool do_throw : {false, true}) {
            std::atomic<bool> stop_req{false}; bool early_stop = false;
            auto c = vcfg;
            c.teaching_isolation_probe_fn = [do_throw](std::string_view, std::string_view, std::wstring_view) -> bool {
                if (do_throw) throw std::runtime_error("probe_err");
                return false;
            };
            std::unique_ptr<TeachingRestrictedEndpoint> ep; TeachingBootSnapshot snap{};
            EXPECT_EQ(detail::ActivateTeachingEndpointOnOwner(c, live_store, troot, "tcp://127.0.0.1:5001", "tcp://127.0.0.1:5002", stop_req, noop_h, ep, snap, early_stop), DaemonStatus::INVALID_CONFIG);
            EXPECT_FALSE(early_stop); EXPECT_EQ(ep, nullptr); EXPECT_EQ(snap.reject_reason, TeachingBootRejectReason::ISOLATION_CHECK_FAILED);
        }
        // 4. Non-strict live_store rejected directly by production ActivateTeachingEndpointOnOwner (M2 + coherent runtime snapshot).
        {
            RoleAuthStore lax_store{}; lax_store.SetRequireConfiguredAuth(false);
            std::atomic<bool> stop_req{false}; bool early_stop = false;
            std::unique_ptr<TeachingRestrictedEndpoint> ep; TeachingBootSnapshot snap{};
            EXPECT_EQ(detail::ActivateTeachingEndpointOnOwner(vcfg, lax_store, troot, "tcp://127.0.0.1:5001", "tcp://127.0.0.1:5002", stop_req, noop_h, ep, snap, early_stop), DaemonStatus::INVALID_CONFIG);
            EXPECT_EQ(snap.reject_reason, TeachingBootRejectReason::AUTH_CONFIG_CORRUPT);
            EXPECT_FALSE(snap.configured_auth_verified);
            EXPECT_FALSE(snap.transport_isolated);
            EXPECT_EQ(ep, nullptr);
        }
        // 5. Auth file removed between precheck and activation -> AUTH_CONFIG_MISSING (M2 TOCTOU).
        {
            const auto tmp_tools = base / "toctou_tools";
            ASSERT_TRUE(WriteValidAuthRolesConfig(tmp_tools));
            std::error_code ec; std::filesystem::remove(tmp_tools / "auth" / "auth_roles.json", ec);
            std::atomic<bool> stop_req{false}; bool early_stop = false;
            std::unique_ptr<TeachingRestrictedEndpoint> ep; TeachingBootSnapshot snap{};
            EXPECT_EQ(detail::ActivateTeachingEndpointOnOwner(vcfg, live_store, tmp_tools, "tcp://127.0.0.1:5001", "tcp://127.0.0.1:5002", stop_req, noop_h, ep, snap, early_stop), DaemonStatus::INVALID_CONFIG);
            EXPECT_EQ(snap.reject_reason, TeachingBootRejectReason::AUTH_CONFIG_MISSING);
            EXPECT_EQ(ep, nullptr);
        }
        // 6. Bind failure on synthetic SID -> BIND_FAILED / RESTRICTED_BIND_FAILED.
        {
            std::atomic<bool> stop_req{false}; bool early_stop = false;
            std::unique_ptr<TeachingRestrictedEndpoint> ep; TeachingBootSnapshot snap{};
            EXPECT_EQ(detail::ActivateTeachingEndpointOnOwner(vcfg, live_store, troot, "tcp://127.0.0.1:5001", "tcp://127.0.0.1:5002", stop_req, noop_h, ep, snap, early_stop), DaemonStatus::BIND_FAILED);
            EXPECT_EQ(snap.reject_reason, TeachingBootRejectReason::RESTRICTED_BIND_FAILED);
            EXPECT_EQ(ep, nullptr);
        }
        // 7. Bounded poll & owner close on stopped endpoint clear bound flag & pipe safely.
        {
            auto ep = std::make_unique<TeachingRestrictedEndpoint>();
            bool faulted = false, draining = false; std::mutex mtx; std::wstring pipe = L"dummy"; TeachingBootSnapshot snap{};
            snap.restricted_endpoint_bound = true;
            detail::PollTeachingEndpointOnOwner(ep, faulted, draining, mtx, pipe, snap);
            EXPECT_EQ(ep, nullptr); EXPECT_FALSE(faulted); EXPECT_TRUE(pipe.empty()); EXPECT_FALSE(snap.restricted_endpoint_bound);
            EXPECT_TRUE(detail::CloseTeachingEndpointOnOwner(ep, faulted, draining, mtx, pipe, snap));
            EXPECT_FALSE(snap.restricted_endpoint_bound);
        }
    }
}

#ifdef _WIN32
TEST(TeachingBootPolicyUnit, RealDaemonExeCliSubprocessFailClosedAndLegacyControl) {
    const auto base = MakeScratchDir("cli_subproc");
    ScratchCleanup cleanup{base};
    const auto jobs_dir = base / "jobs";
    const auto data_dir = base / "data";
    std::filesystem::create_directories(jobs_dir);
    ASSERT_TRUE(WriteValidAuthRolesConfig(jobs_dir / "tools"));
    const std::wstring pkg_arg = L"--packages-dir \"" + std::filesystem::path(ROBOTCONTROLLER_FIXTURE_DIR).wstring() + L"\"";
    const std::wstring jobs_arg = L"--jobs-dir \"" + jobs_dir.wstring() + L"\"";
    const std::wstring base_args = L"--rep tcp://127.0.0.1:0 --pub tcp://127.0.0.1:0 " + pkg_arg + L" " + jobs_arg;

    // 1. Positive legacy control: boots cleanly, writes exact 5-field ready_file, exits 0.
    {
        const auto ready_ok = base / "legacy_ok_ready.json";
        DWORD rc = 99u;
        ASSERT_TRUE(RunDaemonCliSubprocess(base_args + L" --data-root \"" + data_dir.wstring() + L"\" --ready-file \"" + ready_ok.wstring() + L"\" --max-runtime-ms 120", 10000u, rc));
        EXPECT_EQ(rc, 0u);
        const auto j = ReadJsonFile(ready_ok);
        ASSERT_TRUE(j.is_object());
        EXPECT_EQ(j.size(), 5u);
        EXPECT_EQ(j.value("schema_version", ""), "daemon-ready/0.1");
    }

    // 2. All malformed, orphan, duplicate, empty, missing-tail, non-ASCII, mixed legacy/teaching, and fail-closed teaching CLI cases MUST exit 2 with distinct diagnostics!
    const std::wstring valid_sid = ReadOptionalEnvW(L"GRC_SH02_TEACHING_SID").empty()
                                       ? std::wstring(kSyntheticValidSid)
                                       : ReadOptionalEnvW(L"GRC_SH02_TEACHING_SID");
    struct CliCase { const char* name; std::wstring args; const char* expected_err; bool append_ready; };
    const std::vector<CliCase> bad_cases = {
        {"enable_without_sid", base_args + L" --enable-ai-teaching-sim", "--enable-ai-teaching-sim requires --teaching-user-sid", true},
        {"orphan_sid", base_args + L" --teaching-user-sid " + valid_sid, "teaching options require --enable-ai-teaching-sim", true},
        {"orphan_suffix", base_args + L" --teaching-pipe-suffix demo1", "teaching options require --enable-ai-teaching-sim", true},
        {"bad_sid_system", base_args + L" --enable-ai-teaching-sim --teaching-user-sid S-1-5-18", "Invalid argument: --teaching-user-sid", true},
        {"bad_sid_rid500", base_args + L" --enable-ai-teaching-sim --teaching-user-sid S-1-5-21-1-2-3-500", "Invalid argument: --teaching-user-sid", true},
        {"bad_sid_empty", base_args + L" --enable-ai-teaching-sim --teaching-user-sid \"\"", "Invalid argument: --teaching-user-sid", true},
        {"bad_sid_non_ascii", base_args + L" --enable-ai-teaching-sim --teaching-user-sid S-1-5-21-\x00E9-2-3-1001", "Invalid argument: --teaching-user-sid", true},
        {"sid_trailing_missing", base_args + L" --enable-ai-teaching-sim --teaching-user-sid", "Invalid argument: --teaching-user-sid", false},
        {"sid_consumes_flag", base_args + L" --teaching-user-sid --enable-ai-teaching-sim", "Invalid argument: --teaching-user-sid", true},
        {"bad_suffix_chars", base_args + L" --enable-ai-teaching-sim --teaching-user-sid " + valid_sid + L" --teaching-pipe-suffix bad_suf!", "Invalid argument: --teaching-pipe-suffix", true},
        {"bad_suffix_empty", base_args + L" --enable-ai-teaching-sim --teaching-user-sid " + valid_sid + L" --teaching-pipe-suffix \"\"", "Invalid argument: --teaching-pipe-suffix", true},
        {"bad_suffix_len33", base_args + L" --enable-ai-teaching-sim --teaching-user-sid " + valid_sid + L" --teaching-pipe-suffix " + std::wstring(33u, L'a'), "Invalid argument: --teaching-pipe-suffix", true},
        {"suffix_trailing_missing", base_args + L" --enable-ai-teaching-sim --teaching-user-sid " + valid_sid + L" --teaching-pipe-suffix", "Invalid argument: --teaching-pipe-suffix", false},
        {"suffix_consumes_flag", base_args + L" --teaching-pipe-suffix --enable-ai-teaching-sim --teaching-user-sid " + valid_sid, "Invalid argument: --teaching-pipe-suffix", true},
        {"dup_enable", base_args + L" --enable-ai-teaching-sim --enable-ai-teaching-sim --teaching-user-sid " + valid_sid, "Invalid argument: --enable-ai-teaching-sim", true},
        {"dup_sid", base_args + L" --enable-ai-teaching-sim --teaching-user-sid " + valid_sid + L" --teaching-user-sid " + valid_sid, "Invalid argument: --teaching-user-sid", true},
        {"dup_suffix", base_args + L" --enable-ai-teaching-sim --teaching-user-sid " + valid_sid + L" --teaching-pipe-suffix a1 --teaching-pipe-suffix a2", "Invalid argument: --teaching-pipe-suffix", true},
        // M-04 & m-R2-02: Legacy option MUST NOT swallow reserved security/teaching flags in either order!
        {"legacy_swallows_req_mastership", base_args + L" --operator-id --require-mastership", "Invalid argument: --operator-id", true},
        {"legacy_swallows_enable", base_args + L" --operator-id --enable-ai-teaching-sim", "Invalid argument: --operator-id", true},
        {"legacy_swallows_sid", base_args + L" --session-id --teaching-user-sid " + valid_sid + L" --enable-ai-teaching-sim", "Invalid argument: --session-id", true},
        // Valid teaching CLI syntax passes parser (empty parser-error stderr) and fails closed inside ControllerDaemonHost (no CLI isolation bypass -> exit 2, no ready_file).
        {"valid_cli_no_isolation_bypass", base_args + L" --data-root \"" + data_dir.wstring() + L"\" --teaching-pipe-suffix sh04cli --teaching-user-sid " + valid_sid + L" --enable-ai-teaching-sim --max-runtime-ms 120", "", true}
    };
    for (std::size_t idx = 0; idx < bad_cases.size(); ++idx) {
        const auto rf = base / ("bad_ready_" + std::to_string(idx) + ".json");
        const std::wstring full_args = bad_cases[idx].append_ready ? (bad_cases[idx].args + L" --ready-file \"" + rf.wstring() + L"\"") : bad_cases[idx].args;
        DWORD rc = 0u; std::string err_out;
        ASSERT_TRUE(RunDaemonCliSubprocess(full_args, 10000u, rc, &err_out)) << bad_cases[idx].name;
        EXPECT_EQ(rc, 2u) << bad_cases[idx].name;
        if (bad_cases[idx].expected_err[0] != '\0') {
            EXPECT_NE(err_out.find(bad_cases[idx].expected_err), std::string::npos) << bad_cases[idx].name << " stderr=" << err_out;
        } else {
            EXPECT_TRUE(err_out.empty()) << bad_cases[idx].name << " expected boot-policy rejection (not CLI parse error), got stderr=" << err_out;
        }
        EXPECT_FALSE(std::filesystem::exists(rf)) << bad_cases[idx].name;
    }

    // 3. B-R2-01 + M-R2-01: Two StartAsync callers + concurrent Stop + deliberate failing 2nd init + dual concurrent Stop quiescence!
    {
        auto scfg = MakeBaseDaemonCfg(base / "conc_br2");
        scfg.data_root.clear();
        scfg.ready_file = base / "conc_br2" / "ready.json";
        ControllerDaemonHost chost(scfg);
        for (int r = 0; r < 10; ++r) {
            std::error_code ec_rf; std::filesystem::remove(scfg.ready_file, ec_rf);
            std::atomic<bool> go{false};
            DaemonStatus st_a = DaemonStatus::WORKER_FAILED, st_b = DaemonStatus::WORKER_FAILED;
            std::thread starter_a([&]() { while (!go.load(std::memory_order_acquire)) std::this_thread::yield(); st_a = chost.StartAsync(); });
            std::thread stopper([&]() {
                while (!go.load(std::memory_order_acquire)) std::this_thread::yield();
                (void)chost.Stop();
                // Deliberately create collision ready_file before 2nd StartAsync races to force a failing 2nd generation (B-R2-01 schedule).
                { std::ofstream f(scfg.ready_file, std::ios::binary | std::ios::trunc); f << "{}"; }
                st_b = chost.StartAsync();
            });
            go.store(true, std::memory_order_release);
            starter_a.join();
            stopper.join();
            EXPECT_TRUE(st_a == DaemonStatus::OK || st_a == DaemonStatus::ALREADY_RUNNING || st_a == DaemonStatus::READY_FILE_ERROR);
            EXPECT_TRUE(st_b == DaemonStatus::OK || st_b == DaemonStatus::ALREADY_RUNNING || st_b == DaemonStatus::READY_FILE_ERROR);
            const DaemonStatus end_st = chost.Stop();
            ASSERT_TRUE(end_st == DaemonStatus::OK || end_st == DaemonStatus::READY_FILE_ERROR);
            EXPECT_FALSE(chost.IsRunning());
            EXPECT_TRUE(chost.BoundRepEndpoint().empty());
        }
        // M-R3-01 & m-R4-01: Synchronized generation-specific final-status delivery — dual Stop() on Gen G (LOG_ERROR) while Gen G+1 immediately fails (READY_FILE_ERROR)!
        {
            auto gcfg = MakeBaseDaemonCfg(base / "gen_status_mr301");
            gcfg.session_id = "sh04_gen_g";
            gcfg.initial_model_id = "robot_package_e2_valid";
            gcfg.ready_file = base / "gen_status_mr301" / "ready.json";
            g_gen_g_hold.store(false, std::memory_order_release);
            g_gen_g_held.store(false, std::memory_order_release);
            gcfg.disk_probe_fn = &GenGShutdownHoldProbe;
            ControllerDaemonHost ghost(gcfg);
            struct GenGHoldGuard {
                ~GenGHoldGuard() noexcept { g_gen_g_hold.store(false, std::memory_order_release); }
            } hold_guard;
            ASSERT_EQ(ghost.StartAsync(), DaemonStatus::OK);
            // Force Gen G shutdown to return LOG_ERROR via dataplane_health.json collision.
            std::error_code ec_g; bool planted_g = false;
            for (const auto& entry : std::filesystem::recursive_directory_iterator(gcfg.data_root, ec_g)) {
                if (entry.is_directory() && entry.path().filename() == gcfg.session_id) {
                    std::ofstream f(entry.path() / "dataplane_health.json", std::ios::binary | std::ios::trunc);
                    f << "{}"; planted_g = true;
                }
            }
            ASSERT_TRUE(planted_g);
            // Park Gen G inside ShutdownOnOwnerThread() via GenGShutdownHoldProbe so BOTH concurrent Stop()
            // callers deterministically join Gen G's reaper wait BEFORE releasing Gen G completion (m-R6-01)!
            g_gen_g_hold.store(true, std::memory_order_release);
            std::atomic<int> stoppers_ready{0};
            std::atomic<bool> go_g2{false}, g2_saw_running{false}, s1_q{false}, s2_q{false};
            DaemonStatus s1 = DaemonStatus::OK, s2 = DaemonStatus::OK, g2_st = DaemonStatus::OK;
            std::thread stp1([&]() { stoppers_ready.fetch_add(1, std::memory_order_acq_rel); s1 = ghost.Stop(); s1_q.store(!ghost.IsRunning()); });
            std::thread stp2([&]() { stoppers_ready.fetch_add(1, std::memory_order_acq_rel); s2 = ghost.Stop(); s2_q.store(!ghost.IsRunning()); });
            std::thread starter_g2([&]() {
                while (!go_g2.load(std::memory_order_acquire)) std::this_thread::yield();
                const auto g2_deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(3000);
                for (int k = 0; std::chrono::steady_clock::now() < g2_deadline; ++k) {
                    const DaemonStatus r = ghost.StartAsync();
                    if (r == DaemonStatus::ALREADY_RUNNING) {
                        g2_saw_running.store(true, std::memory_order_release);
                    } else {
                        g2_st = r;
                        return;
                    }
                    if ((k & 31) == 31) std::this_thread::sleep_for(std::chrono::milliseconds(1));
                    else std::this_thread::yield();
                }
            });
            for (int w = 0; w < 2000 && (stoppers_ready.load(std::memory_order_acquire) < 2 || !g_gen_g_held.load(std::memory_order_acquire)); ++w)
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            const bool held_ok = g_gen_g_held.load(std::memory_order_acquire);
            // Allow both Stop() threads to block inside ghost.Stop() on Gen G while Gen G is parked in shutdown.
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
            go_g2.store(true, std::memory_order_release);
            for (int w = 0; w < 500 && !g2_saw_running.load(std::memory_order_acquire); ++w)
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            g_gen_g_hold.store(false, std::memory_order_release);
            stp1.join(); stp2.join(); starter_g2.join();
            ASSERT_TRUE(held_ok);
            ASSERT_TRUE(g2_saw_running.load(std::memory_order_acquire));
            EXPECT_EQ(s1, DaemonStatus::LOG_ERROR);
            EXPECT_EQ(s2, DaemonStatus::LOG_ERROR);
            EXPECT_EQ(g2_st, DaemonStatus::READY_FILE_ERROR);
            EXPECT_TRUE(s1_q.load()); EXPECT_TRUE(s2_q.load());
        }
    }

    // 4. M-R2-07: Faulted shutdown (WriteHealthReport IO_ERROR -> LOG_ERROR) MUST tear down all resources & permit clean same-host restart without dangling cell_ctx_->runner_ UAF!
    {
        auto ecfg = MakeBaseDaemonCfg(base / "exc_shutdown");
        ecfg.session_id = "sh04_exc_sd";
        ecfg.initial_model_id = "robot_package_e2_valid";
        ControllerDaemonHost ehost(ecfg);
        ASSERT_EQ(ehost.StartAsync(), DaemonStatus::OK);
        // Occupy dataplane_health.json inside the live session dir so WriteHealthReport() fails during ShutdownOnOwnerThread()!
        std::error_code ec_d;
        bool planted_health = false;
        for (const auto& entry : std::filesystem::recursive_directory_iterator(ecfg.data_root, ec_d)) {
            if (entry.is_directory() && entry.path().filename() == ecfg.session_id) {
                std::ofstream f(entry.path() / "dataplane_health.json", std::ios::binary | std::ios::trunc);
                f << "{}"; planted_health = true;
            }
        }
        ASSERT_TRUE(planted_health);
        EXPECT_EQ(ehost.Stop(), DaemonStatus::LOG_ERROR);
        EXPECT_FALSE(ehost.IsRunning());
        EXPECT_TRUE(ehost.BoundRepEndpoint().empty());
        // Clean restart on the SAME host instance MUST succeed without dangling cell_ctx_->runner_ UAF!
        std::filesystem::remove_all(ecfg.data_root, ec_d);
        ASSERT_EQ(ehost.StartAsync(), DaemonStatus::OK);
        zmq::context_t ctx(1); zmq::socket_t req(ctx, zmq::socket_type::req);
        req.set(zmq::sockopt::linger, 0); req.set(zmq::sockopt::rcvtimeo, 2500);
        req.connect(ehost.BoundRepEndpoint());
        EXPECT_EQ(SendZmqReq(req, {{"schema_version", "ipc/1.2"}, {"type", "PING"}, {"correlation_id", "mr207"}, {"ts_ms", 1}, {"payload", nlohmann::json::object()}}).value("type", ""), "PONG");
        ASSERT_EQ(ehost.Stop(), DaemonStatus::OK);
    }

    // 5. M-R3-02 & M-R3-03: Process-lifetime external_stop_flag aborts pre-commit (0 ready_file, 0 cycles, 0 .tmp) AND triggers clean post-commit shutdown!
    {
        std::atomic<bool> ext_stop{true};
        auto pcfg = MakeBaseDaemonCfg(base / "ext_stop_pre");
        pcfg.data_root.clear();
        pcfg.ready_file = base / "ext_stop_pre" / "ready.json";
        pcfg.external_stop_flag = &ext_stop;
        ControllerDaemonHost phost(pcfg);
        EXPECT_EQ(phost.RunBlocking(), DaemonStatus::OK);
        EXPECT_EQ(phost.CompletedCycles(), 0ULL);
        EXPECT_FALSE(std::filesystem::exists(pcfg.ready_file));
        auto tmp_pre = pcfg.ready_file; tmp_pre += ".tmp";
        EXPECT_FALSE(std::filesystem::exists(tmp_pre));
        EXPECT_TRUE(phost.BoundRepEndpoint().empty());

        // Post-commit stop via BOTH external_stop_flag and internal RequestStop() (M-R4-02, M-R5-02, M-R6-01):
        // (a) Positive same-burst control proves queued req2 is immediately dispatched by PollOnce(0) in the same burst (0 intervening cycles).
        // (b) Identical warmed-up setup raising stop after >630 ms proves burst halts before req2 AND SyncD1WithRecentEvents() appends exact D1 ts == mr402-1 UI event ts (skew == 0 ns) with zero mr402-2 audit event!
        auto run_burst_stop_case = [&](const char* case_tag, bool use_internal_stop) {
            ext_stop.store(false, std::memory_order_release);
            std::atomic<int> verifier_hits{0};
            std::atomic<bool> in_ctrl1{false}, ctrl2_enqueued{false}, ctrl_barrier_ok{false};
            std::atomic<bool> in_req1{false}, req2_enqueued{false}, stop_barrier_ok{false};
            std::atomic<uint64_t> cycles_at_ctrl1{0ULL}, cycles_at_ctrl2{0ULL};
            auto post_cfg = MakeBaseDaemonCfg(base / case_tag);
            post_cfg.session_id = std::string("sh04_") + case_tag;
            post_cfg.initial_model_id = "robot_package_e2_valid";
            post_cfg.d1_decimation_stride = 1u;
            post_cfg.ready_file = base / case_tag / "ready.json";
            post_cfg.external_stop_flag = use_internal_stop ? nullptr : &ext_stop;
            ControllerDaemonHost* host_ptr = nullptr;
            post_cfg.hmi_session_verifier_fn = [&](std::string_view, std::string_view, IngressPrincipal& out) {
                const int hit = verifier_hits.fetch_add(1, std::memory_order_acq_rel);
                out = {AuthorityClientKind::HMI_KUKA, "kuka_1", "sess_burst_stop"};
                if (hit == 0) {
                    in_ctrl1.store(true, std::memory_order_release);
                    bool b_ok = false;
                    for (int w = 0; w < 2000; ++w) {
                        if (ctrl2_enqueued.load(std::memory_order_acquire)) { b_ok = true; break; }
                        std::this_thread::sleep_for(std::chrono::milliseconds(1));
                    }
                    ctrl_barrier_ok.store(b_ok, std::memory_order_release);
                    cycles_at_ctrl1.store(host_ptr ? host_ptr->CompletedCycles() : 0ULL, std::memory_order_release);
                } else if (hit == 1) {
                    cycles_at_ctrl2.store(host_ptr ? host_ptr->CompletedCycles() : 1ULL, std::memory_order_release);
                } else if (hit == 2) {
                    const auto t_enter = std::chrono::steady_clock::now();
                    in_req1.store(true, std::memory_order_release);
                    bool b_ok = false;
                    for (int w = 0; w < 2000; ++w) {
                        if (req2_enqueued.load(std::memory_order_acquire)) { b_ok = true; break; }
                        std::this_thread::sleep_for(std::chrono::milliseconds(1));
                    }
                    stop_barrier_ok.store(b_ok, std::memory_order_release);
                    while (std::chrono::steady_clock::now() - t_enter < std::chrono::milliseconds(630)) {
                        std::this_thread::sleep_for(std::chrono::milliseconds(5));
                    }
                    if (use_internal_stop) {
                        if (host_ptr) host_ptr->RequestStop();
                    } else {
                        ext_stop.store(true, std::memory_order_release);
                    }
                }
                return true;
            };
            ControllerDaemonHost post_host(post_cfg);
            host_ptr = &post_host;
            ASSERT_EQ(post_host.StartAsync(), DaemonStatus::OK);
            ASSERT_TRUE(std::filesystem::exists(post_cfg.ready_file));
            {
                zmq::context_t ctx(1);
                zmq::socket_t req1(ctx, zmq::socket_type::req), req2(ctx, zmq::socket_type::req);
                req1.set(zmq::sockopt::linger, 0); req1.set(zmq::sockopt::rcvtimeo, 2500);
                req2.set(zmq::sockopt::linger, 0); req2.set(zmq::sockopt::rcvtimeo, 2500);
                req1.connect(post_host.BoundRepEndpoint()); req2.connect(post_host.BoundRepEndpoint());
                EXPECT_EQ(SendZmqReq(req1, {{"schema_version", "ipc/1.2"}, {"type", "PING"}, {"correlation_id", "warm-1"}, {"ts_ms", 1}, {"payload", nlohmann::json::object()}}).value("type", ""), "PONG");
                EXPECT_EQ(SendZmqReq(req2, {{"schema_version", "ipc/1.2"}, {"type", "PING"}, {"correlation_id", "warm-2"}, {"ts_ms", 2}, {"payload", nlohmann::json::object()}}).value("type", ""), "PONG");

                // Positive same-burst control (no stop raised): req2 MUST be dispatched in the same burst (0 intervening cycles).
                const std::string ctrl1_raw = nlohmann::json{{"schema_version", "ipc/1.2"}, {"type", "BEGIN_TEACHING_APPROVAL"}, {"correlation_id", "ctrl-1"}, {"ts_ms", 3}, {"client_kind", "HMI_KUKA"}, {"client_id", "kuka_1"}, {"payload", nlohmann::json::object()}}.dump();
                const std::string ctrl2_raw = nlohmann::json{{"schema_version", "ipc/1.2"}, {"type", "BEGIN_TEACHING_APPROVAL"}, {"correlation_id", "ctrl-2"}, {"ts_ms", 4}, {"client_kind", "HMI_KUKA"}, {"client_id", "kuka_1"}, {"payload", nlohmann::json::object()}}.dump();
                ASSERT_TRUE(req1.send(zmq::buffer(ctrl1_raw), zmq::send_flags::none).has_value());
                for (int w = 0; w < 2000 && !in_ctrl1.load(std::memory_order_acquire); ++w)
                    std::this_thread::sleep_for(std::chrono::milliseconds(1));
                ASSERT_TRUE(in_ctrl1.load(std::memory_order_acquire));
                ASSERT_TRUE(req2.send(zmq::buffer(ctrl2_raw), zmq::send_flags::none).has_value());
                std::this_thread::sleep_for(std::chrono::milliseconds(40));
                ctrl2_enqueued.store(true, std::memory_order_release);
                zmq::message_t crep1, crep2;
                ASSERT_TRUE(req1.recv(crep1, zmq::recv_flags::none).has_value());
                ASSERT_TRUE(req2.recv(crep2, zmq::recv_flags::none).has_value());
                ASSERT_TRUE(ctrl_barrier_ok.load(std::memory_order_acquire));
                EXPECT_EQ(nlohmann::json::parse(crep1.to_string(), nullptr, false).value("correlation_id", ""), "ctrl-1");
                EXPECT_EQ(nlohmann::json::parse(crep2.to_string(), nullptr, false).value("correlation_id", ""), "ctrl-2");
                EXPECT_EQ(cycles_at_ctrl2.load(std::memory_order_acquire), cycles_at_ctrl1.load(std::memory_order_acquire));

                // Burst-stop check: identical warmed-up setup, now req1 raises stop after >630 ms so req2 sits queued >590 ms yet MUST NOT be dispatched!
                req2.set(zmq::sockopt::rcvtimeo, 400);
                const std::string priv_req1 = nlohmann::json{{"schema_version", "ipc/1.2"}, {"type", "BEGIN_TEACHING_APPROVAL"}, {"correlation_id", "mr402-1"}, {"ts_ms", 5}, {"client_kind", "HMI_KUKA"}, {"client_id", "kuka_1"}, {"payload", nlohmann::json::object()}}.dump();
                const std::string priv_req2 = nlohmann::json{{"schema_version", "ipc/1.2"}, {"type", "BEGIN_TEACHING_APPROVAL"}, {"correlation_id", "mr402-2"}, {"ts_ms", 6}, {"client_kind", "HMI_KUKA"}, {"client_id", "kuka_1"}, {"payload", nlohmann::json::object()}}.dump();
                ASSERT_TRUE(req1.send(zmq::buffer(priv_req1), zmq::send_flags::none).has_value());
                for (int w = 0; w < 2000 && !in_req1.load(std::memory_order_acquire); ++w)
                    std::this_thread::sleep_for(std::chrono::milliseconds(1));
                ASSERT_TRUE(in_req1.load(std::memory_order_acquire));
                ASSERT_TRUE(req2.send(zmq::buffer(priv_req2), zmq::send_flags::none).has_value());
                std::this_thread::sleep_for(std::chrono::milliseconds(40));
                req2_enqueued.store(true, std::memory_order_release);
                zmq::message_t rep1, rep2;
                ASSERT_TRUE(req1.recv(rep1, zmq::recv_flags::none).has_value());
                ASSERT_TRUE(stop_barrier_ok.load(std::memory_order_acquire));
                const auto rep1_j = nlohmann::json::parse(rep1.to_string(), nullptr, false);
                EXPECT_EQ(rep1_j.value("correlation_id", ""), "mr402-1");
                EXPECT_EQ(rep1_j["payload"].value("error_code", ""), "UNSUPPORTED_COMMAND");
                EXPECT_FALSE(req2.recv(rep2, zmq::recv_flags::none).has_value());
            }
            for (int w = 0; w < 200 && post_host.IsRunning(); ++w) std::this_thread::sleep_for(std::chrono::milliseconds(5));
            EXPECT_FALSE(post_host.IsRunning());
            EXPECT_EQ(verifier_hits.load(std::memory_order_acquire), 3);
            EXPECT_EQ(post_host.Stop(), DaemonStatus::OK);
            EXPECT_TRUE(std::filesystem::exists(post_cfg.ready_file));

            // Request-specific D1 <-> D8 audit sync verification (d1_decimation_stride = 1):
            const auto sdir = post_cfg.data_root / "sessions" / post_cfg.session_id;
            std::vector<dataplane::JointStateRecord> d1;
            std::vector<dataplane::UiEvent> d8;
            ASSERT_EQ(dataplane::JointStateLogger::ReadRecordsJsonl(sdir / "joint_states.jsonl", d1), dataplane::LogStatus::OK);
            ASSERT_EQ(dataplane::SessionEventLogger::ReadUiEventsJsonl(sdir / "ui_events.jsonl", d8), dataplane::LogStatus::OK);
            ASSERT_FALSE(d1.empty());
            std::size_t mr402_1_count = 0u;
            bool found_mr402_2 = false;
            for (const auto& ev : d8) {
                if (ev.correlation_id == "mr402-1") {
                    ++mr402_1_count;
                    ASSERT_GT(ev.ts_ns, 0ULL);
                    uint64_t nearest_skew_ns = std::numeric_limits<uint64_t>::max();
                    for (const auto& r : d1) {
                        const uint64_t diff = (r.ts_ns >= ev.ts_ns) ? (r.ts_ns - ev.ts_ns) : (ev.ts_ns - r.ts_ns);
                        nearest_skew_ns = std::min(nearest_skew_ns, diff);
                    }
                    EXPECT_EQ(nearest_skew_ns, 0ULL);
                }
                if (ev.correlation_id == "mr402-2") { found_mr402_2 = true; }
            }
            EXPECT_GE(mr402_1_count, 1u);
            EXPECT_FALSE(found_mr402_2);
        };
        run_burst_stop_case("ext_stop_post", false);
        run_burst_stop_case("int_stop_post", true);
    }
}

TEST(TeachingBootPolicyUnit, OptionalLiveTwoAccountDaemonBootWiringStopRaceAndRuntimeAuthLock) {
    const std::wstring fixture_sid = ReadOptionalEnvW(L"GRC_SH02_TEACHING_SID");
    bool ran_live = false, live_ok = false;
    struct FixtureNoteGuard {
        bool& ran; bool& ok;
        ~FixtureNoteGuard() noexcept {
            if (ran) {
                std::printf("[SH04_FIXTURE_NOTE] GRC_SH02_TEACHING_SID live daemon wiring/strict/auth/pipe probe %s; positive 2-account exchange remains PENDING_TWO_ACCOUNT_WIN_FIXTURE\n", ok ? "PASSED" : "FAILED");
            } else {
                std::printf("[SH04_FIXTURE_NOTE] GRC_SH02_TEACHING_SID unset -> live cross-principal daemon pipe wiring skipped; positive 2-account exchange remains PENDING_TWO_ACCOUNT_WIN_FIXTURE\n");
            }
            std::printf("[SH04_FIXTURE_NOTE] Remote SMB Named Pipe rejection remains PENDING_REMOTE_SMB_FIXTURE\n");
        }
    } note_guard{ran_live, live_ok};

    if (fixture_sid.empty()) return;
    ran_live = true;
    const auto base = MakeScratchDir("live_2acct");
    ScratchCleanup cleanup{base};
    std::wstring owner_sid; uint32_t win_sess = 0u;
    ASSERT_TRUE(QueryCurrentOwnerSidAndSession(owner_sid, win_sess));
    std::string nonce; ASSERT_TRUE(ControlAuthorityManager::GenerateCsprngTokenHex32(nonce));
    const std::wstring suffix = L"sh04-" + std::wstring(nonce.begin(), nonce.begin() + 10);

    auto cfg = MakeBaseDaemonCfg(base / "live");
    cfg.initial_model_id = "robot_package_e2_valid";
    cfg.ready_file = base / "live" / "ready.json";
    cfg.enable_ai_teaching_sim = true;
    cfg.teaching_endpoint.teaching_user_sid = fixture_sid;
    cfg.teaching_endpoint.instance_suffix = suffix;
    cfg.teaching_endpoint.expected_windows_session_id = win_sess;
    cfg.teaching_endpoint.frame_timeout_ms = 500u;
    cfg.teaching_endpoint.idle_timeout_ms = 2000u;
    ASSERT_TRUE(WriteValidAuthRolesConfig(cfg.jobs_dir / "tools"));

    // 1. Live isolation probe returning false -> tears down ZMQ cleanly, no pipe, no ready_file.
    {
        auto c_fail = cfg; c_fail.session_id = "sh04_isofail"; c_fail.ready_file = base / "live" / "iso_fail_ready.json";
        std::string seen_rep, seen_pub;
        c_fail.teaching_isolation_probe_fn = [&](std::string_view r, std::string_view p, std::wstring_view) {
            seen_rep.assign(r); seen_pub.assign(p); return false;
        };
        ControllerDaemonHost h_fail(c_fail);
        EXPECT_EQ(h_fail.StartAsync(), DaemonStatus::INVALID_CONFIG);
        EXPECT_EQ(h_fail.TeachingBootState().reject_reason, TeachingBootRejectReason::ISOLATION_CHECK_FAILED);
        ASSERT_GE(seen_rep.size(), 2u); EXPECT_NE(seen_rep.find(":0"), seen_rep.size() - 2u);
        EXPECT_FALSE(seen_pub.empty()); EXPECT_FALSE(std::filesystem::exists(c_fail.ready_file));
        EXPECT_TRUE(h_fail.BoundRepEndpoint().empty()); EXPECT_TRUE(h_fail.BoundTeachingPipeName().empty());
    }

    // 2. M-02 reentrant host.Stop() inside isolation probe + M1 clean-run -> stop-race-rerun CompletedCycles()==0 check (with real mandatory audit logger)!
    {
        auto c_race = cfg; c_race.data_root = base / "live" / "race_data"; c_race.session_id = "sh04_race"; c_race.ready_file = base / "live" / "race_ready.json";
        std::atomic<int> probe_runs{0};
        ControllerDaemonHost* host_ptr = nullptr;
        c_race.teaching_isolation_probe_fn = [&](std::string_view, std::string_view, std::wstring_view) {
            const int run = probe_runs.fetch_add(1, std::memory_order_acq_rel);
            if (run == 1 && host_ptr) (void)host_ptr->Stop();  // M-02: reentrant Stop() on owner thread MUST NOT self-join/terminate!
            return true;
        };
        ControllerDaemonHost h_race(c_race); host_ptr = &h_race;
        // Run 1: Clean boot & execute >0 cycles.
        ASSERT_EQ(h_race.StartAsync(), DaemonStatus::OK);
        EXPECT_TRUE(std::filesystem::exists(c_race.ready_file));
        EXPECT_TRUE(h_race.TeachingBootState().restricted_endpoint_bound);
        for (int w = 0; w < 200 && h_race.CompletedCycles() == 0ULL; ++w) std::this_thread::sleep_for(std::chrono::milliseconds(5));
        EXPECT_GT(h_race.CompletedCycles(), 0ULL);
        ASSERT_EQ(h_race.Stop(), DaemonStatus::OK);
        EXPECT_FALSE(h_race.TeachingBootState().restricted_endpoint_bound);
        EXPECT_TRUE(h_race.BoundTeachingPipeName().empty());
        // Run 2: Remove old ready_file & session data, reentrant Stop() inside probe -> suppresses pipe & ready_file AND resets CompletedCycles() to 0!
        std::error_code ec_r; std::filesystem::remove(c_race.ready_file, ec_r); std::filesystem::remove_all(c_race.data_root, ec_r);
        ASSERT_EQ(h_race.StartAsync(), DaemonStatus::OK);
        EXPECT_FALSE(std::filesystem::exists(c_race.ready_file));
        EXPECT_FALSE(h_race.TeachingBootState().restricted_endpoint_bound);
        ASSERT_EQ(h_race.Stop(), DaemonStatus::OK);
        EXPECT_EQ(h_race.CompletedCycles(), 0ULL);
    }

    // 3. Full live teaching daemon boot: strict mastership, runtime configured auth lock, 5-field ready_file, live pipe owner-reject, duplicate bind collision!
    {
        cfg.teaching_isolation_probe_fn = [](std::string_view r, std::string_view p, std::wstring_view s) {
            return r.rfind("tcp://127.0.0.1:", 0) == 0 && p.rfind("tcp://127.0.0.1:", 0) == 0 && !s.empty();
        };
        ControllerDaemonHost host(cfg);
        ASSERT_EQ(host.StartAsync(), DaemonStatus::OK);
        const auto boot = host.TeachingBootState();
        EXPECT_TRUE(boot.requested); EXPECT_TRUE(boot.strict_mastership_enforced);
        EXPECT_TRUE(boot.sim_backend_verified); EXPECT_TRUE(boot.configured_auth_verified);
        EXPECT_TRUE(boot.transport_isolated); EXPECT_TRUE(boot.restricted_endpoint_bound);
        EXPECT_FALSE(boot.services_ready); EXPECT_FALSE(boot.capability_enabled);
        EXPECT_EQ(boot.reject_reason, TeachingBootRejectReason::NONE);
        std::wstring expected_pipe; ASSERT_TRUE(TeachingRestrictedEndpoint::BuildPipeName(suffix, expected_pipe));
        EXPECT_EQ(host.BoundTeachingPipeName(), expected_pipe);

        // Ready file preserves exact 5 original fields (D3-A).
        const auto rf_j = ReadJsonFile(cfg.ready_file);
        ASSERT_TRUE(rf_j.is_object()); EXPECT_EQ(rf_j.size(), 5u);

        // Second host with identical pipe suffix MUST fail with BIND_FAILED / RESTRICTED_BIND_FAILED.
        {
            auto c_dup = cfg; c_dup.ready_file = base / "live" / "dup_ready.json"; c_dup.session_id = "sh04_dup";
            ControllerDaemonHost h_dup(c_dup);
            EXPECT_EQ(h_dup.StartAsync(), DaemonStatus::BIND_FAILED);
            EXPECT_EQ(h_dup.TeachingBootState().reject_reason, TeachingBootRejectReason::RESTRICTED_BIND_FAILED);
            EXPECT_FALSE(std::filesystem::exists(c_dup.ready_file));
        }

        // ZMQ strict mastership + runtime configured auth lock (rejects SIM_DEFAULT, accepts configured, rejects after auth_roles.json removed!).
        zmq::context_t ctx(1); zmq::socket_t req(ctx, zmq::socket_type::req);
        req.set(zmq::sockopt::linger, 0); req.set(zmq::sockopt::rcvtimeo, 2500);
        req.connect(host.BoundRepEndpoint());
        const auto auth_st = SendZmqReq(req, {{"schema_version", "ipc/1.2"}, {"type", "GET_CONTROL_AUTHORITY_STATE"}, {"correlation_id", "t1"}, {"ts_ms", 1}, {"payload", nlohmann::json::object()}});
        EXPECT_TRUE(auth_st["payload"].value("mastership_strict_mode", false));
        const auto acq = SendZmqReq(req, {{"schema_version", "ipc/1.2"}, {"type", "ACQUIRE_CONTROL_MASTERSHIP"}, {"correlation_id", "t2"}, {"ts_ms", 2}, {"payload", {{"client_id", "hmi_1"}, {"client_kind", "HMI_KUKA"}, {"lease_ttl_ms", 5000}}}});
        ASSERT_EQ(acq.value("type", ""), "CONTROL_MASTERSHIP_ACQUIRED");
        const std::string tok = acq["payload"].value("lease_token", "");
        const auto sim_pw = SendZmqReq(req, {{"schema_version", "ipc/1.2"}, {"type", "AUTH_SWITCH_USER_ROLE"}, {"correlation_id", "t3"}, {"ts_ms", 3}, {"client_id", "hmi_1"}, {"client_kind", "HMI_KUKA"}, {"mastership_token", tok}, {"payload", {{"role", "EXPERT"}, {"passcode", "kuka_expert"}}}});
        EXPECT_EQ(sim_pw["payload"].value("error_code", ""), "MODE_FORBIDDEN");
        const auto cfg_pw = SendZmqReq(req, {{"schema_version", "ipc/1.2"}, {"type", "AUTH_SWITCH_USER_ROLE"}, {"correlation_id", "t4"}, {"ts_ms", 4}, {"client_id", "hmi_1"}, {"client_kind", "HMI_KUKA"}, {"mastership_token", tok}, {"payload", {{"role", "EXPERT"}, {"passcode", kCfgExpertPass}}}});
        EXPECT_EQ(cfg_pw.value("type", ""), "USER_ROLE_SWITCHED");
        EXPECT_EQ(cfg_pw["payload"].value("auth_source", ""), "configured");
        std::error_code ec; std::filesystem::remove(cfg.jobs_dir / "tools" / "auth" / "auth_roles.json", ec);
        const auto post_del = SendZmqReq(req, {{"schema_version", "ipc/1.2"}, {"type", "AUTH_SWITCH_USER_ROLE"}, {"correlation_id", "t5"}, {"ts_ms", 5}, {"client_id", "hmi_1"}, {"client_kind", "HMI_KUKA"}, {"mastership_token", tok}, {"payload", {{"role", "ADMIN"}, {"passcode", "kuka_admin"}}}});
        EXPECT_EQ(post_del["payload"].value("error_code", ""), "PREFLIGHT_FAILED");
        EXPECT_EQ(post_del["payload"].value("detail", ""), "auth_config_required");

        // M-06: Owner connecting to live bound Named Pipe MUST connect, write frame, be actively disconnected (0 response bytes), while ZMQ PING stays responsive!
        std::atomic<bool> cli_opened{false}, cli_wrote{false}, cli_disconnected{false};
        std::thread cli([&]() {
            HANDLE c = OpenPipeClientWithRetry(expected_pipe);
            if (c != INVALID_HANDLE_VALUE) {
                cli_opened.store(true, std::memory_order_release);
                const std::array<uint8_t, 6> frame{2u, 0u, 0u, 0u, '{', '}'}; DWORD w = 0u;
                if (::WriteFile(c, frame.data(), 6u, &w, nullptr) && w == 6u) {
                    cli_wrote.store(true, std::memory_order_release);
                    char rx[16]{}; DWORD rn = 0u;
                    const BOOL rok = ::ReadFile(c, rx, sizeof(rx), &rn, nullptr);
                    if (!rok || rn == 0u) cli_disconnected.store(true, std::memory_order_release);
                }
                ::CloseHandle(c);
            }
        });
        cli.join();
        EXPECT_TRUE(cli_opened.load());
        EXPECT_TRUE(cli_wrote.load());
        EXPECT_TRUE(cli_disconnected.load());
        EXPECT_EQ(SendZmqReq(req, {{"schema_version", "ipc/1.2"}, {"type", "PING"}, {"correlation_id", "t6"}, {"ts_ms", 6}, {"payload", nlohmann::json::object()}}).value("type", ""), "PONG");
        ASSERT_EQ(host.Stop(), DaemonStatus::OK);
        EXPECT_FALSE(host.TeachingBootState().restricted_endpoint_bound);
        EXPECT_TRUE(host.BoundTeachingPipeName().empty());
        // Restore auth_roles.json and verify post-bind ready-file collision preserves sentinel, leaves no .tmp, tears down pipe, and allows immediate rebind!
        ASSERT_TRUE(WriteValidAuthRolesConfig(cfg.jobs_dir / "tools"));
        {
            auto c_rf = cfg; c_rf.ready_file = base / "live" / "occupied_ready.json"; c_rf.session_id = "sh04_rf";
            c_rf.teaching_isolation_probe_fn = [rf = c_rf.ready_file](std::string_view, std::string_view, std::wstring_view) {
                std::ofstream out(rf, std::ios::binary | std::ios::trunc); out << R"({"sentinel":"keep"})"; return true;
            };
            ControllerDaemonHost h_rf(c_rf);
            EXPECT_EQ(h_rf.StartAsync(), DaemonStatus::READY_FILE_ERROR);
            EXPECT_FALSE(h_rf.TeachingBootState().restricted_endpoint_bound);
            EXPECT_TRUE(h_rf.BoundTeachingPipeName().empty());
            EXPECT_TRUE(h_rf.BoundRepEndpoint().empty());
            EXPECT_EQ(ReadJsonFile(c_rf.ready_file).value("sentinel", ""), "keep");
            auto tmp_rf = c_rf.ready_file; tmp_rf += ".tmp";
            EXPECT_FALSE(std::filesystem::exists(tmp_rf));
            // Immediate clean rebind on exact same pipe suffix MUST succeed (with real mandatory audit logger)!
            auto c_rebind = cfg; c_rebind.session_id = "sh04_rebind"; c_rebind.ready_file = base / "live" / "rebind_ready.json";
            ControllerDaemonHost h_rebind(c_rebind);
            ASSERT_EQ(h_rebind.StartAsync(), DaemonStatus::OK);
            EXPECT_EQ(h_rebind.BoundTeachingPipeName(), expected_pipe);
            ASSERT_EQ(h_rebind.Stop(), DaemonStatus::OK);
        }
        live_ok = !HasFailure();
    }
}
#endif

// ==================== GROUP 2: PROPERTY TEST (>= 512 COMBINATIONS) ====================

TEST(TeachingBootPolicyProperty, Exhaustive1024PlusPolicyCombinationsMatchIndependentOracle) {
    const std::array<BackendDescriptor, 4> backends = {{
        {ControllerBackendKind::SIMULATED, ExecutionModelKind::CYCLIC_SETPOINT, false},
        {ControllerBackendKind::ETHERCAT_CIA402, ExecutionModelKind::CYCLIC_SETPOINT, false},
        {ControllerBackendKind::SIMULATED, ExecutionModelKind::SEGMENT_STREAM, false},
        {ControllerBackendKind::SIMULATED, ExecutionModelKind::CYCLIC_SETPOINT, true}
    }};
    const std::array<std::pair<RoleAuthStatus, RoleAuthSource>, 4> auths = {{
        {RoleAuthStatus::INVALID_CREDENTIALS, RoleAuthSource::NONE},
        {RoleAuthStatus::CONFIG_REQUIRED_MISSING, RoleAuthSource::NONE},
        {RoleAuthStatus::CONFIG_CORRUPT, RoleAuthSource::NONE},
        {RoleAuthStatus::INVALID_CREDENTIALS, RoleAuthSource::SIM_DEFAULT}
    }};
    std::size_t checked = 0u, full_allow_hits = 0u, bind_fail_hits = 0u, svc_true_allow = 0u, svc_false_allow = 0u;
    for (int req = 0; req < 2; ++req) {
        for (int s_env = 0; s_env < 2; ++s_env) {
            for (const auto& b : backends) {
                for (const auto& a : auths) {
                    for (unsigned mask = 0u; mask < 256u; ++mask) {
                        const bool ep_ok = (mask & 1u) != 0u;
                        const bool sid_syn = (mask & 2u) != 0u;
                        const bool has_probe = (mask & 4u) != 0u;
                        const bool sid_os = (mask & 8u) != 0u;
                        const bool run_stage = (mask & 16u) != 0u;
                        const bool iso_ok = (mask & 32u) != 0u;
                        const bool bind_ok = (mask & 64u) != 0u;
                        const bool svc_in = (mask & 128u) != 0u;
                        TeachingBootSnapshot actual{};
                        const bool act_ok = detail::EvaluateTeachingBootPolicyDecision(
                            req != 0, s_env != 0, b, a.first, a.second, ep_ok, sid_syn,
                            has_probe, sid_os, run_stage, iso_ok, bind_ok, svc_in, actual);
                        const OracleResult exp = OracleBootDecision(
                            req != 0, s_env != 0, b, a.first, a.second, ep_ok, sid_syn,
                            has_probe, sid_os, run_stage, iso_ok, bind_ok);
                        ASSERT_EQ(act_ok, exp.allow) << "case=" << checked;
                        ASSERT_EQ(actual.requested, exp.snap.requested);
                        ASSERT_EQ(actual.strict_mastership_enforced, exp.snap.strict_mastership_enforced);
                        ASSERT_EQ(actual.sim_backend_verified, exp.snap.sim_backend_verified);
                        ASSERT_EQ(actual.configured_auth_verified, exp.snap.configured_auth_verified);
                        ASSERT_EQ(actual.transport_isolated, exp.snap.transport_isolated);
                        ASSERT_EQ(actual.restricted_endpoint_bound, exp.snap.restricted_endpoint_bound);
                        ASSERT_EQ(actual.reject_reason, exp.snap.reject_reason);
                        ASSERT_FALSE(actual.services_ready);
                        ASSERT_FALSE(actual.capability_enabled);
                        if (act_ok && actual.restricted_endpoint_bound) {
                            ++full_allow_hits;
                            if (svc_in) ++svc_true_allow; else ++svc_false_allow;
                        }
                        if (!act_ok && actual.reject_reason == TeachingBootRejectReason::RESTRICTED_BIND_FAILED) ++bind_fail_hits;
                        ++checked;
                    }
                }
            }
        }
    }
    EXPECT_GE(checked, 16384u);
    EXPECT_GT(full_allow_hits, 0u);
    EXPECT_GT(bind_fail_hits, 0u);
    EXPECT_GT(svc_true_allow, 0u);
    EXPECT_GT(svc_false_allow, 0u);
}

// ==================== GROUP 3: FUZZ TEST (10,000 MUTATIONS) ====================

TEST(TeachingBootPolicyFuzz, TenThousandDynamicMutationsFailClosedWithoutCrash) {
    std::mt19937_64 rng(0x534830345F46555AULL);
    std::array<uint32_t, 16> cov{};
    for (int iter = 0; iter < 10000; ++iter) {
        const uint32_t cls = static_cast<uint32_t>(iter % 16);
        cov[cls]++;
        const bool req = (cls == 0u) ? false : true;
        const bool s_env = (rng() & 1ULL) != 0ULL;
        BackendDescriptor b{};
        b.backend_kind = (cls == 1u) ? static_cast<ControllerBackendKind>(rng() & 0xFFu)
                                     : ((cls == 2u) ? ControllerBackendKind::ETHERCAT_CIA402 : ControllerBackendKind::SIMULATED);
        b.execution_model = (cls == 3u) ? static_cast<ExecutionModelKind>(rng() & 0xFFu) : ExecutionModelKind::CYCLIC_SETPOINT;
        b.hardware_validated = (cls == 4u) ? true : false;
        RoleAuthStatus ast = (cls == 5u) ? static_cast<RoleAuthStatus>(rng() & 0xFFu)
                                         : ((cls == 6u) ? RoleAuthStatus::CONFIG_REQUIRED_MISSING : RoleAuthStatus::INVALID_CREDENTIALS);
        RoleAuthSource asrc = (cls == 7u) ? static_cast<RoleAuthSource>(rng() & 0xFFu) : RoleAuthSource::NONE;

        TeachingEndpointConfig ep{};
        ep.frame_timeout_ms = (cls == 8u) ? static_cast<uint32_t>(rng()) : 500u;
        ep.idle_timeout_ms = (cls == 8u) ? static_cast<uint32_t>(rng()) : 2000u;
        std::wstring suf;
        if (cls == 9u) {
            const std::size_t len = static_cast<std::size_t>(rng() % 40u);
            suf.resize(len);
            for (std::size_t k = 0; k < len; ++k) suf[k] = static_cast<wchar_t>(32u + (rng() % 95u));
        } else {
            suf = L"fuzz-" + std::to_wstring(iter & 255);
        }
        ep.instance_suffix = suf;
        std::wstring pipe_out;
        const bool ep_ok = (ep.frame_timeout_ms >= TeachingRestrictedEndpoint::kMinFrameTimeoutMs &&
                            ep.frame_timeout_ms <= TeachingRestrictedEndpoint::kMaxFrameTimeoutMs &&
                            ep.idle_timeout_ms >= ep.frame_timeout_ms &&
                            ep.idle_timeout_ms <= TeachingRestrictedEndpoint::kMaxIdleTimeoutMs &&
                            TeachingRestrictedEndpoint::BuildPipeName(ep.instance_suffix, pipe_out));

        std::wstring sid = std::wstring(kSyntheticValidSid);
        if (cls == 10u) {
            sid = L"S-1-5-21-" + std::to_wstring(rng() % 99999ULL) + L"-" + std::to_wstring(rng() % 99999ULL) +
                  L"-" + std::to_wstring(rng() % 99999ULL) + L"-" + std::to_wstring(rng() % 2000ULL);
            if ((rng() & 3ULL) == 0ULL) sid.push_back(static_cast<wchar_t>(rng() % 128ULL));
        }
        const bool sid_syn = TeachingRestrictedEndpoint::IsValidTeachingSidSyntax(sid);
        const bool has_probe = (cls != 11u);
        const bool sid_os = (cls != 12u);
        const bool run_stage = (cls >= 13u);
        const bool iso_ok = (cls != 13u);
        const bool bind_ok = (cls != 14u);

        TeachingBootSnapshot snap{};
        const bool act_ok = detail::EvaluateTeachingBootPolicyDecision(
            req, s_env, b, ast, asrc, ep_ok, sid_syn, has_probe, sid_os,
            run_stage, iso_ok, bind_ok, (rng() & 1ULL) != 0ULL, snap);
        const OracleResult exp = OracleBootDecision(
            req, s_env, b, ast, asrc, ep_ok, sid_syn, has_probe, sid_os, run_stage, iso_ok, bind_ok);
        ASSERT_EQ(act_ok, exp.allow) << "iter=" << iter;
        ASSERT_EQ(snap.requested, exp.snap.requested) << "iter=" << iter;
        ASSERT_EQ(snap.reject_reason, exp.snap.reject_reason) << "iter=" << iter;
        ASSERT_EQ(snap.strict_mastership_enforced, exp.snap.strict_mastership_enforced);
        ASSERT_EQ(snap.sim_backend_verified, exp.snap.sim_backend_verified);
        ASSERT_EQ(snap.configured_auth_verified, exp.snap.configured_auth_verified);
        ASSERT_EQ(snap.transport_isolated, exp.snap.transport_isolated);
        ASSERT_EQ(snap.restricted_endpoint_bound, exp.snap.restricted_endpoint_bound);
        ASSERT_FALSE(snap.services_ready);
        ASSERT_FALSE(snap.capability_enabled);
        ASSERT_NE(ToString(snap.reject_reason), nullptr);
        if (cls == 15u) {
            const uint64_t eb = rng() % 100ULL;
            const uint64_t ea = eb + (rng() % 4ULL);
            const std::size_t ub = static_cast<std::size_t>(rng() % 100ULL);
            const std::size_t ua = ub + static_cast<std::size_t>(rng() % 5ULL);
            const std::string rj = ((rng() & 1ULL) != 0ULL)
                ? R"({"schema_version":"ipc/1.2","type":"ERROR","correlation_id":"fz","ts_ms":1,"payload":{"ok":false,"error_code":"LOG_ERROR"}})"
                : R"({"schema_version":"ipc/1.2","type":"ERROR","correlation_id":"fz","ts_ms":1,"payload":{"ok":false,"error_code":"UNSUPPORTED_COMMAND"}})";
            const bool fail = detail::HasTeachingAuditFailure(rj, true, eb, ea, ub, ua);
            if (rj.find("LOG_ERROR") != std::string::npos || (ua - ub) < 1u + static_cast<std::size_t>(ea - eb)) {
                ASSERT_TRUE(fail);
            } else {
                ASSERT_FALSE(fail);
            }
        }
    }
    for (std::size_t c = 0u; c < cov.size(); ++c) EXPECT_GT(cov[c], 0u) << "class=" << c;
}

// ==================== GROUP 4: TIMING BENCHMARK (50,000 SAMPLES/PATH) ====================

TEST(TeachingBootPolicyTiming, FiftyThousandDecisionAndAuditSamplesMeetP50Under10UsAndP99Under50Us) {
    constexpr std::size_t kSamples = 50000u;
    using Clock = std::chrono::steady_clock;
    auto measure = [&](const char* name, auto&& fn) {
        std::vector<double> us; us.reserve(kSamples);
        for (int w = 0; w < 200; ++w) fn();
        for (std::size_t i = 0; i < kSamples; ++i) {
            const auto t0 = Clock::now();
            fn();
            const auto t1 = Clock::now();
            us.push_back(std::chrono::duration<double, std::micro>(t1 - t0).count());
        }
        std::sort(us.begin(), us.end());
        const double p50 = us[kSamples / 2u];
        const double p99 = us[(kSamples * 99u) / 100u];
        std::printf("[SH04_TIMING] %s n=%zu p50=%.3f us p99=%.3f us\n", name, kSamples, p50, p99);
        EXPECT_LT(p50, 10.0) << name;
        EXPECT_LT(p99, 50.0) << name;
    };

    volatile bool sink = false;
    TeachingBootSnapshot snap{};
    measure("boot_decision_allow", [&]() {
        sink = detail::EvaluateTeachingBootPolicyDecision(
            true, false, BackendDescriptor{}, RoleAuthStatus::INVALID_CREDENTIALS, RoleAuthSource::NONE,
            true, true, true, true, true, true, true, false, snap);
    });
    measure("boot_decision_reject_nonsim", [&]() {
        sink = detail::EvaluateTeachingBootPolicyDecision(
            true, false, {ControllerBackendKind::ETHERCAT_CIA402, ExecutionModelKind::CYCLIC_SETPOINT, false},
            RoleAuthStatus::INVALID_CREDENTIALS, RoleAuthSource::NONE,
            true, true, true, true, true, true, true, false, snap);
    });
    const std::string resp_ok = R"({"schema_version":"ipc/1.2","type":"ERROR","correlation_id":"t1","ts_ms":1,"payload":{"ok":false,"error_code":"UNSUPPORTED_COMMAND","detail":"teaching_rpc_not_yet_implemented"}})";
    measure("audit_failure_check", [&]() {
        sink = detail::HasTeachingAuditFailure(resp_ok, true, 5ULL, 5ULL, 100u, 101u);
    });
    (void)sink;
}

}  // namespace
}  // namespace robotcontroller::ipc

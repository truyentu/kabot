// R3 4-group test suite for AI-TEACH-01-SH02: Unit, Property (>=256), Fuzz (10,000), Timing (50,000/path).
#include "robotcontroller/ipc/TeachingRestrictedEndpoint.hpp"
#include "robotcontroller/ipc/IpcEnvelope.hpp"
#include "robotcontroller/ipc/RoleAuthStore.hpp"
#include <gtest/gtest.h>
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <random>
#include <string>
#include <string_view>
#include <thread>
#include <type_traits>
#include <unordered_set>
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
#include <aclapi.h>
#include <sddl.h>
#endif

namespace robotcontroller::ipc {
namespace {

static_assert(TeachingPeerIdentity::client_kind == AuthorityClientKind::TEACHING_PROPOSAL_ONLY);
static_assert(static_cast<uint8_t>(TeachingPeerIdentity::client_kind) == 6u);
static_assert(!std::is_copy_constructible_v<TeachingPeerIdentity>);
static_assert(!std::is_copy_assignable_v<TeachingPeerIdentity>);
static_assert(!std::is_move_constructible_v<TeachingPeerIdentity>);
static_assert(!std::is_move_assignable_v<TeachingPeerIdentity>);
static_assert(!std::is_default_constructible_v<TeachingPeerIdentity>);
static_assert(!std::is_constructible_v<TeachingPeerIdentity, std::wstring_view, std::string_view, uint32_t, uint32_t>);
static_assert(!std::is_copy_constructible_v<TeachingRestrictedEndpoint>);
static_assert(!std::is_copy_assignable_v<TeachingRestrictedEndpoint>);
static_assert(IpcDispatcher::kMaxMessageBytes == 65536u);

constexpr std::wstring_view kSyntheticTeachSidA = L"S-1-5-21-101010101-202020202-303030303-1001";
constexpr std::wstring_view kSyntheticTeachSidB = L"S-1-5-21-101010101-202020202-303030303-1002";

std::array<uint8_t, 4> MakeLe32(uint32_t v) noexcept {
    return {static_cast<uint8_t>(v & 0xFFu), static_cast<uint8_t>((v >> 8u) & 0xFFu),
            static_cast<uint8_t>((v >> 16u) & 0xFFu), static_cast<uint8_t>((v >> 24u) & 0xFFu)};
}

TeachingPeerAuthCheckInput MakeValidAuthInput(std::wstring_view sid = kSyntheticTeachSidA) noexcept {
    TeachingPeerAuthCheckInput in{};
    in.expected_sid = sid; in.actual_sid = sid;
    in.expected_windows_session_id = 0u; in.pipe_windows_session_id = 0u; in.token_windows_session_id = 0u;
    in.client_process_id = 4242u;
    in.impersonation_level = TeachingRestrictedEndpoint::kRequiredImpersonationLevel;
    in.auth_luid = 0x0000000100003E70ULL;
    return in;
}

bool IsLowerHex32(std::string_view s) noexcept {
    if (s.size() != 32u) return false;
    for (char c : s) if (!((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f'))) return false;
    return true;
}

#ifdef _WIN32
struct TestLocalMem { void* p = nullptr; ~TestLocalMem() noexcept { if (p) ::LocalFree(p); } };
struct TestHandle { HANDLE h = nullptr; ~TestHandle() noexcept { if (h && h != INVALID_HANDLE_VALUE) ::CloseHandle(h); } };

bool QueryCurrentProcessSidAndSession(std::wstring& out_sid, uint32_t& out_session) noexcept {
    out_sid.clear(); out_session = 0u;
    HANDLE raw_tok = nullptr;
    if (!::OpenProcessToken(::GetCurrentProcess(), TOKEN_QUERY, &raw_tok)) return false;
    TestHandle tok{raw_tok};
    alignas(TOKEN_USER) unsigned char buf[sizeof(TOKEN_USER) + SECURITY_MAX_SID_SIZE]{}; DWORD cb = 0u;
    if (!::GetTokenInformation(tok.h, TokenUser, buf, static_cast<DWORD>(sizeof(buf)), &cb)) return false;
    LPWSTR raw_str = nullptr;
    if (!::ConvertSidToStringSidW(reinterpret_cast<const TOKEN_USER*>(buf)->User.Sid, &raw_str) || !raw_str) return false;
    TestLocalMem guard{raw_str}; out_sid.assign(raw_str);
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

struct SafeOverlappedOp {
    struct State {
        HANDLE pipe = INVALID_HANDLE_VALUE;
        HANDLE ev = nullptr;
        OVERLAPPED ov{};
        std::array<uint8_t, 4> buf{};
        bool pending = false;
        ~State() noexcept { if (ev) ::CloseHandle(ev); }
    };
    std::unique_ptr<State> st;
    explicit SafeOverlappedOp(HANDLE pipe) : st(std::make_unique<State>()) {
        st->pipe = pipe; st->ev = ::CreateEventW(nullptr, TRUE, FALSE, nullptr);
        if (st->ev) st->ov.hEvent = st->ev;
    }
    ~SafeOverlappedOp() noexcept { EnsureDrained(); }
    bool Ready() const noexcept { return st && st->ev != nullptr; }
    void ArmPending() noexcept { st->pending = true; }
    bool WaitBounded(DWORD timeout_ms, DWORD& out_xfer, DWORD& out_err) noexcept {
        out_xfer = 0u; out_err = ERROR_SUCCESS;
        if (!st || !st->pending) return true;
        if (::WaitForSingleObject(st->ev, timeout_ms) == WAIT_OBJECT_0) {
            st->pending = false;
            const BOOL ok = ::GetOverlappedResult(st->pipe, &st->ov, &out_xfer, FALSE);
            out_err = ok ? ERROR_SUCCESS : ::GetLastError();
            return ok != FALSE;
        }
        EnsureDrained();
        out_err = ERROR_TIMEOUT;
        return false;
    }
    void EnsureDrained() noexcept {
        if (!st || !st->pending) return;
        for (int i = 0; i < 20; ++i) {
            (void)::CancelIoEx(st->pipe, &st->ov);
            if (::WaitForSingleObject(st->ev, 250u) == WAIT_OBJECT_0) {
                DWORD dummy = 0u; (void)::GetOverlappedResult(st->pipe, &st->ov, &dummy, FALSE);
                st->pending = false; return;
            }
        }
        // Lifetime invariant (M-06): never free kernel-referenced OVERLAPPED/buffer storage if still live.
        (void)st.release();
    }
};

HANDLE OpenClientPipeWithRetry(const std::wstring& pipe_name, DWORD flags) noexcept {
    for (int i = 0; i < 200; ++i) {
        HANDLE c = ::CreateFileW(pipe_name.c_str(), TeachingRestrictedEndpoint::kTeachingPipeAccessMask, 0u,
                                 nullptr, OPEN_EXISTING, flags, nullptr);
        if (c != INVALID_HANDLE_VALUE) return c;
        const DWORD err = ::GetLastError();
        if (err != ERROR_PIPE_BUSY && err != ERROR_FILE_NOT_FOUND) return INVALID_HANDLE_VALUE;
        (void)::WaitNamedPipeW(pipe_name.c_str(), 10u);
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    return INVALID_HANDLE_VALUE;
}
#endif

// ==================== GROUP 1: UNIT TESTS ====================

TEST(TeachingTransportIdentityUnit, SidCanonicalizationAndPrincipalRejection) {
    EXPECT_TRUE(TeachingRestrictedEndpoint::IsValidTeachingSidSyntax(kSyntheticTeachSidA));
    EXPECT_TRUE(TeachingRestrictedEndpoint::IsValidTeachingSidSyntax(L"S-1-5-21-0-0-0-1000"));
    EXPECT_TRUE(TeachingRestrictedEndpoint::IsValidTeachingSidSyntax(L"S-1-5-21-4294967295-4294967295-4294967295-4294967295"));

    const std::vector<std::wstring> rejected = {
        L"", L"WD", L"AU", L"BA", L"SY", L"*",
        L"S-1-1-0", L"S-1-5-7", L"S-1-5-11", L"S-1-5-2", L"S-1-5-4", L"S-1-5-14",
        L"S-1-5-32-544", L"S-1-5-32-545", L"S-1-5-32-546",
        L"S-1-5-18", L"S-1-5-19", L"S-1-5-20", L"S-1-5-80-0", L"S-1-5-80-12345-67890-11111-22222-33333",
        L"S-1-0-0", L"S-1-3-0",
        L"S-1-5-21-1-2-3-500", L"S-1-5-21-1-2-3-501", L"S-1-5-21-1-2-3-513", L"S-1-5-21-1-2-3-999",
        L"s-1-5-21-1-2-3-1001", L"S-1-5-21-01-2-3-1001", L"S-1-5-21-1-2-3-01001",
        L"S-1-5-21-1-2-3-4294967296", L"S-1-5-21-1-2-1001", L"S-1-5-21-1-2-3-4-1001",
        L"S-1-5-21-1-2-3-1001 ", L" S-1-5-21-1-2-3-1001", L"S-1-5-21-1-2-3-1001)(A;;GA;;;WD",
        std::wstring(L"S-1-5-21-1-2-3-1001\0extra", 25u)
    };
    for (const auto& bad : rejected) {
        EXPECT_FALSE(TeachingRestrictedEndpoint::IsValidTeachingSidSyntax(bad));
        EXPECT_FALSE(TeachingRestrictedEndpoint::ValidateTeachingSid(bad));
    }

    // Synthetic unmapped SID passes syntax but MUST fail OS lookup AND valid-config production Start(),
    // including when RequestStop() races Start() cleanup/validation (R3 MAJOR-01).
    EXPECT_FALSE(TeachingRestrictedEndpoint::ValidateTeachingSid(kSyntheticTeachSidA));
    {
        TeachingRestrictedEndpoint ep;
        TeachingEndpointConfig cfg{};
        cfg.teaching_user_sid = std::wstring(kSyntheticTeachSidA);
        cfg.instance_suffix = L"unmapped-sid-test";
        cfg.frame_timeout_ms = 2000u; cfg.idle_timeout_ms = 10000u;
        ep.RequestStop();  // Prior stale stop before Start()
        EXPECT_FALSE(ep.Start(cfg, [](const TeachingPeerIdentity&, std::string_view, std::string&) { return true; }));
        EXPECT_FALSE(ep.IsRunning());
        EXPECT_EQ(ep.PollOnce(), TeachingPollResult::STOPPED);
        std::atomic<bool> hammer{true};
        std::thread stopper([&]() { while (hammer.load(std::memory_order_relaxed)) ep.RequestStop(); });
        for (int i = 0; i < 8; ++i) {
            EXPECT_FALSE(ep.Start(cfg, [](const TeachingPeerIdentity&, std::string_view, std::string&) { return true; }));
            EXPECT_FALSE(ep.IsRunning());
        }
        hammer.store(false, std::memory_order_relaxed);
        stopper.join();
        EXPECT_TRUE(ep.Stop());
    }

#ifdef _WIN32
    // Owner SID collision MUST be rejected by ValidateTeachingSid() and Start() (zero production bypass).
    std::wstring owner_sid; uint32_t win_sess = 0u;
    ASSERT_TRUE(QueryCurrentProcessSidAndSession(owner_sid, win_sess));
    EXPECT_FALSE(TeachingRestrictedEndpoint::ValidateTeachingSid(owner_sid));
    TeachingRestrictedEndpoint ep;
    TeachingEndpointConfig cfg{};
    cfg.teaching_user_sid = owner_sid; cfg.expected_windows_session_id = win_sess;
    EXPECT_FALSE(ep.Start(cfg, [](const TeachingPeerIdentity&, std::string_view, std::string&) { return true; }));
    EXPECT_FALSE(ep.IsRunning());
    EXPECT_EQ(ep.PollOnce(), TeachingPollResult::STOPPED);
#else
    std::wstring sddl;
    EXPECT_FALSE(TeachingRestrictedEndpoint::BuildAndVerifyRestrictedSddl(kSyntheticTeachSidB, kSyntheticTeachSidA, sddl));
    EXPECT_TRUE(sddl.empty());
#endif
}

TEST(TeachingTransportIdentityUnit, PipeNameAndSddlAclLeastPrivilegeAudit) {
    std::wstring pipe_name;
    EXPECT_TRUE(TeachingRestrictedEndpoint::BuildPipeName(L"", pipe_name));
    EXPECT_EQ(pipe_name, TeachingRestrictedEndpoint::kDefaultPipe);
    EXPECT_TRUE(TeachingRestrictedEndpoint::BuildPipeName(L"sh02-unit-01", pipe_name));
    EXPECT_EQ(pipe_name, std::wstring(TeachingRestrictedEndpoint::kDefaultPipe) + L".sh02-unit-01");
    EXPECT_TRUE(TeachingRestrictedEndpoint::BuildPipeName(std::wstring(32u, L'A'), pipe_name));
    EXPECT_FALSE(TeachingRestrictedEndpoint::BuildPipeName(std::wstring(33u, L'A'), pipe_name));
    EXPECT_FALSE(TeachingRestrictedEndpoint::BuildPipeName(L"..\\escape", pipe_name));
    EXPECT_FALSE(TeachingRestrictedEndpoint::BuildPipeName(L"bad.dot", pipe_name));
    EXPECT_FALSE(TeachingRestrictedEndpoint::BuildPipeName(L"bad space", pipe_name));
    EXPECT_FALSE(TeachingRestrictedEndpoint::BuildPipeName(std::wstring(L"ok\0bad", 6u), pipe_name));

#ifdef _WIN32
    std::wstring owner_sid; uint32_t win_sess = 0u;
    ASSERT_TRUE(QueryCurrentProcessSidAndSession(owner_sid, win_sess));
    const std::wstring_view teach_sid = (owner_sid == kSyntheticTeachSidA) ? kSyntheticTeachSidB : kSyntheticTeachSidA;
    std::wstring sddl;
    ASSERT_TRUE(TeachingRestrictedEndpoint::BuildAndVerifyRestrictedSddl(owner_sid, teach_sid, sddl));
    EXPECT_NE(sddl.find(L"D:P("), std::wstring::npos);

    // Independently parse SDDL and verify owner SID, protected DACL, ACE flags, ACE sizes, exact masks & exact SIDs.
    PSID raw_owner_psid = nullptr, raw_teach_psid = nullptr;
    ASSERT_TRUE(::ConvertStringSidToSidW(owner_sid.c_str(), &raw_owner_psid));
    TestLocalMem owner_psid{raw_owner_psid};
    const std::wstring teach_copy(teach_sid);
    ASSERT_TRUE(::ConvertStringSidToSidW(teach_copy.c_str(), &raw_teach_psid));
    TestLocalMem teach_psid{raw_teach_psid};

    PSECURITY_DESCRIPTOR raw_sd = nullptr;
    ASSERT_TRUE(::ConvertStringSecurityDescriptorToSecurityDescriptorW(sddl.c_str(), SDDL_REVISION_1, &raw_sd, nullptr));
    TestLocalMem sd{raw_sd};
    ASSERT_TRUE(::IsValidSecurityDescriptor(sd.p));
    SECURITY_DESCRIPTOR_CONTROL ctrl = 0u; DWORD rev = 0u;
    ASSERT_TRUE(::GetSecurityDescriptorControl(sd.p, &ctrl, &rev));
    EXPECT_NE(ctrl & SE_DACL_PROTECTED, 0u);
    EXPECT_NE(ctrl & SE_DACL_PRESENT, 0u);
    PSID sd_owner = nullptr; BOOL owner_def = TRUE;
    ASSERT_TRUE(::GetSecurityDescriptorOwner(sd.p, &sd_owner, &owner_def));
    EXPECT_FALSE(owner_def);
    ASSERT_TRUE(sd_owner != nullptr && ::IsValidSid(sd_owner));
    EXPECT_TRUE(::EqualSid(sd_owner, owner_psid.p));

    BOOL dacl_present = FALSE, dacl_defaulted = TRUE; PACL dacl = nullptr;
    ASSERT_TRUE(::GetSecurityDescriptorDacl(sd.p, &dacl_present, &dacl, &dacl_defaulted));
    ASSERT_TRUE(dacl_present && !dacl_defaulted && dacl != nullptr && ::IsValidAcl(dacl));
    ACL_SIZE_INFORMATION info{};
    ASSERT_TRUE(::GetAclInformation(dacl, &info, sizeof(info), AclSizeInformation));
    ASSERT_EQ(info.AceCount, 2u);
    void *r0 = nullptr, *r1 = nullptr;
    ASSERT_TRUE(::GetAce(dacl, 0u, &r0) && ::GetAce(dacl, 1u, &r1));
    const auto *a0 = static_cast<const ACCESS_ALLOWED_ACE*>(r0), *a1 = static_cast<const ACCESS_ALLOWED_ACE*>(r1);
    constexpr std::size_t kSidOff = offsetof(ACCESS_ALLOWED_ACE, SidStart);
    EXPECT_EQ(a0->Header.AceType, ACCESS_ALLOWED_ACE_TYPE);
    EXPECT_EQ(a0->Header.AceFlags, 0u);
    EXPECT_EQ(a0->Mask, static_cast<DWORD>(FILE_ALL_ACCESS));
    PSID a0_sid = const_cast<DWORD*>(&a0->SidStart);
    ASSERT_TRUE(::IsValidSid(a0_sid));
    EXPECT_GE(a0->Header.AceSize, kSidOff + ::GetLengthSid(a0_sid));
    EXPECT_TRUE(::EqualSid(a0_sid, owner_psid.p));

    EXPECT_EQ(a1->Header.AceType, ACCESS_ALLOWED_ACE_TYPE);
    EXPECT_EQ(a1->Header.AceFlags, 0u);
    EXPECT_EQ(a1->Mask, 0x00120083u);
    EXPECT_EQ(a1->Mask & FILE_CREATE_PIPE_INSTANCE, 0u);
    EXPECT_EQ(a1->Mask & (WRITE_DAC | WRITE_OWNER | DELETE | GENERIC_ALL | GENERIC_WRITE | GENERIC_READ | GENERIC_EXECUTE), 0u);
    PSID a1_sid = const_cast<DWORD*>(&a1->SidStart);
    ASSERT_TRUE(::IsValidSid(a1_sid));
    EXPECT_GE(a1->Header.AceSize, kSidOff + ::GetLengthSid(a1_sid));
    EXPECT_TRUE(::EqualSid(a1_sid, teach_psid.p));

    // Positive checks for valid Windows Service owner SIDs (Session 0 deployment compatibility).
    for (const std::wstring_view svc_owner : {std::wstring_view(L"S-1-5-18"), std::wstring_view(L"S-1-5-19"),
                                              std::wstring_view(L"S-1-5-20"), std::wstring_view(L"S-1-5-80-1-2-3-4-5")}) {
        std::wstring svc_sddl;
        EXPECT_TRUE(TeachingRestrictedEndpoint::BuildAndVerifyRestrictedSddl(svc_owner, teach_sid, svc_sddl));
        EXPECT_NE(svc_sddl.find(L"D:P("), std::wstring::npos);
    }

    // Reject same-principal, broad/well-known owner SIDs, broad teaching SIDs, aliases, and SDDL injection.
    std::wstring bad_sddl;
    EXPECT_FALSE(TeachingRestrictedEndpoint::BuildAndVerifyRestrictedSddl(owner_sid, owner_sid, bad_sddl));
    EXPECT_FALSE(TeachingRestrictedEndpoint::BuildAndVerifyRestrictedSddl(owner_sid, L"S-1-1-0", bad_sddl));
    EXPECT_FALSE(TeachingRestrictedEndpoint::BuildAndVerifyRestrictedSddl(owner_sid, L"WD", bad_sddl));
    EXPECT_FALSE(TeachingRestrictedEndpoint::BuildAndVerifyRestrictedSddl(L"S-1-1-0", teach_sid, bad_sddl));
    EXPECT_FALSE(TeachingRestrictedEndpoint::BuildAndVerifyRestrictedSddl(L"S-1-5-7", teach_sid, bad_sddl));
    EXPECT_FALSE(TeachingRestrictedEndpoint::BuildAndVerifyRestrictedSddl(L"S-1-5-11", teach_sid, bad_sddl));
    EXPECT_FALSE(TeachingRestrictedEndpoint::BuildAndVerifyRestrictedSddl(L"S-1-5-32-545", teach_sid, bad_sddl));
    EXPECT_FALSE(TeachingRestrictedEndpoint::BuildAndVerifyRestrictedSddl(L"S-1-5-80-0", teach_sid, bad_sddl));
    EXPECT_FALSE(TeachingRestrictedEndpoint::BuildAndVerifyRestrictedSddl(L"O:WD)(A;;GA;;;WD", teach_sid, bad_sddl));
#endif
}

TEST(TeachingTransportIdentityUnit, FramingLengthAndStrictUtf8Validation) {
    EXPECT_EQ(TeachingRestrictedEndpoint::DecodeLength(MakeLe32(0u)), 0u);
    EXPECT_EQ(TeachingRestrictedEndpoint::DecodeLength(MakeLe32(1u)), 1u);
    EXPECT_EQ(TeachingRestrictedEndpoint::DecodeLength(MakeLe32(255u)), 255u);
    EXPECT_EQ(TeachingRestrictedEndpoint::DecodeLength(MakeLe32(256u)), 256u);
    EXPECT_EQ(TeachingRestrictedEndpoint::DecodeLength(MakeLe32(65535u)), 65535u);
    EXPECT_EQ(TeachingRestrictedEndpoint::DecodeLength(MakeLe32(65536u)), 65536u);
    EXPECT_EQ(TeachingRestrictedEndpoint::DecodeLength(MakeLe32(65537u)), 0u);
    EXPECT_EQ(TeachingRestrictedEndpoint::DecodeLength(MakeLe32(0xFFFFFFFFu)), 0u);
    EXPECT_EQ(TeachingRestrictedEndpoint::DecodeLength({0u, 0u, 0u, 1u}), 0u);

    EXPECT_TRUE(TeachingRestrictedEndpoint::ValidPayload("a"));
    EXPECT_TRUE(TeachingRestrictedEndpoint::ValidPayload("{\"msg\":\"H\xC3\xA0n \xC4\x91\xC6\xB0\xE1\xBB\x9Dng th\xE1\xBA\xB3ng\"}"));
    EXPECT_TRUE(TeachingRestrictedEndpoint::ValidPayload(std::string_view("\xED\x9F\xBF\xEE\x80\x80\xF0\x90\x80\x80\xF4\x8F\xBF\xBF", 14u)));
    EXPECT_TRUE(TeachingRestrictedEndpoint::ValidPayload(std::string(65536u, 'x')));
    EXPECT_FALSE(TeachingRestrictedEndpoint::ValidPayload(""));
    EXPECT_FALSE(TeachingRestrictedEndpoint::ValidPayload(std::string(65537u, 'x')));
    EXPECT_FALSE(TeachingRestrictedEndpoint::ValidPayload(std::string_view("{\"a\":\0}", 7u)));
    EXPECT_FALSE(TeachingRestrictedEndpoint::ValidPayload(std::string_view("\xC0\xAF", 2u)));
    EXPECT_FALSE(TeachingRestrictedEndpoint::ValidPayload(std::string_view("\xE0\x80\xAF", 3u)));
    EXPECT_FALSE(TeachingRestrictedEndpoint::ValidPayload(std::string_view("\xF0\x80\x80\xAF", 4u)));
    EXPECT_FALSE(TeachingRestrictedEndpoint::ValidPayload(std::string_view("\xED\xA0\x80", 3u)));
    EXPECT_FALSE(TeachingRestrictedEndpoint::ValidPayload(std::string_view("\xED\xBF\xBF", 3u)));
    EXPECT_FALSE(TeachingRestrictedEndpoint::ValidPayload(std::string_view("\xF4\x90\x80\x80", 4u)));
    EXPECT_FALSE(TeachingRestrictedEndpoint::ValidPayload(std::string_view("\xE2\x82", 2u)));
    EXPECT_FALSE(TeachingRestrictedEndpoint::ValidPayload(std::string_view("\x80", 1u)));
}

TEST(TeachingTransportIdentityUnit, SessionFsmDeadlinesFragmentedPrefixAndShutdownDrain) {
    // MAJOR-01: Overdue completions on prefix, final body, write prefix, and write body MUST reject (zero handler/REPLIED).
    {
        TeachingSessionFsm fsm{}; fsm.frame_timeout_ms = 500u; fsm.idle_timeout_ms = 1000u;
        fsm.phase = TeachingSessionFsm::Phase::CONNECTING;
        ASSERT_EQ(fsm.OnIoCompleted(1000ULL, true, 0u, false, 0u), TeachingPollResult::PROGRESS);
        EXPECT_EQ(fsm.phase, TeachingSessionFsm::Phase::READ_PREFIX);
        // Overdue first prefix byte (past idle deadline) MUST reject instead of arming fresh frame_deadline!
        EXPECT_EQ(fsm.OnIoCompleted(fsm.idle_deadline_ns + 1ULL, true, 4u, true, 10u), TeachingPollResult::REJECTED);

        // Fresh connection -> prefix ok -> final body arrives past frame_deadline -> MUST reject!
        fsm.ResetSession(); fsm.phase = TeachingSessionFsm::Phase::CONNECTING;
        ASSERT_EQ(fsm.OnIoCompleted(1000ULL, true, 0u, false, 0u), TeachingPollResult::PROGRESS);
        ASSERT_EQ(fsm.OnIoCompleted(2000ULL, true, 4u, true, 16u), TeachingPollResult::PROGRESS);
        EXPECT_EQ(fsm.phase, TeachingSessionFsm::Phase::READ_BODY);
        EXPECT_EQ(fsm.OnIoCompleted(fsm.frame_deadline_ns + 1ULL, true, 16u, true, 0u), TeachingPollResult::REJECTED);

        // Overdue WRITE_PREFIX and WRITE_BODY completions MUST reject (never advance / never return REPLIED)!
        fsm.phase = TeachingSessionFsm::Phase::WRITE_PREFIX; fsm.tx_prefix_done = 0u; fsm.frame_deadline_ns = 5000ULL;
        EXPECT_EQ(fsm.OnIoCompleted(5001ULL, true, 4u, true, 0u), TeachingPollResult::REJECTED);
        fsm.phase = TeachingSessionFsm::Phase::WRITE_BODY; fsm.resp_target = 10u; fsm.resp_done = 0u; fsm.frame_deadline_ns = 5000ULL;
        EXPECT_EQ(fsm.OnIoCompleted(5001ULL, true, 10u, true, 0u), TeachingPollResult::REJECTED);

        // M-01 & R3 MINOR-01: Exercise actual CanDispatchRequest() production guard on expired clock, invalid payload, and incomplete body -> 0 handler calls.
        fsm.ResetSession(); fsm.phase = TeachingSessionFsm::Phase::CONNECTING;
        ASSERT_EQ(fsm.OnIoCompleted(1000ULL, true, 0u, false, 0u), TeachingPollResult::PROGRESS);
        ASSERT_EQ(fsm.OnIoCompleted(2000ULL, true, 4u, true, 12u), TeachingPollResult::PROGRESS);
        EXPECT_FALSE(fsm.CanDispatchRequest(2010ULL, true));  // Incomplete body (0/12)
        ASSERT_EQ(fsm.OnIoCompleted(fsm.frame_deadline_ns, true, 12u, true, 0u), TeachingPollResult::PROGRESS);
        EXPECT_FALSE(fsm.CanDispatchRequest(fsm.frame_deadline_ns, false));  // Invalid payload rejected
        EXPECT_TRUE(fsm.CanDispatchRequest(fsm.frame_deadline_ns, true));    // Exact boundary valid
        { auto unv = fsm; unv.peer_verified = false; EXPECT_FALSE(unv.CanDispatchRequest(fsm.frame_deadline_ns, true)); }
        { auto big = fsm; big.req_target = 65537u; big.req_done = 65537u; EXPECT_FALSE(big.CanDispatchRequest(fsm.frame_deadline_ns, true)); }
        int expired_dispatch_calls = 0;
        if (fsm.CanDispatchRequest(fsm.frame_deadline_ns + 1ULL, true)) ++expired_dispatch_calls;
        EXPECT_EQ(expired_dispatch_calls, 0);

        // R4 MAJOR-01: Monotonic stop-generation semantics distinguish prior stale stops from concurrent stops.
        {
            TeachingSessionFsm sg{}; sg.start_stop_gen = 5ULL;
            EXPECT_FALSE(sg.HasStopArrived(5ULL));  // Stale prior stop captured at Start() entry -> ignored
            EXPECT_TRUE(sg.HasStopArrived(6ULL));   // Concurrent RequestStop() during/after Start() -> observed
            EXPECT_TRUE(sg.HasStopArrived(7ULL));
        }

        // Spec R3 MINOR-01: Saturating deadline arithmetic near UINT64_MAX MUST NOT wrap around!
        TeachingSessionFsm sat{}; sat.phase = TeachingSessionFsm::Phase::CONNECTING;
        ASSERT_EQ(sat.OnIoCompleted(UINT64_MAX - 10ULL, true, 0u, false, 0u), TeachingPollResult::PROGRESS);
        EXPECT_EQ(sat.idle_deadline_ns, UINT64_MAX);
        EXPECT_FALSE(sat.IsExpired(UINT64_MAX));
        sat.io_pending = true;
        EXPECT_EQ(sat.OnStopPoll(UINT64_MAX - 10ULL, true, false), TeachingPollResult::STOPPING);
        EXPECT_EQ(sat.drain_deadline_ns, UINT64_MAX);

        // Fragmented READ_BODY identity mismatch on chunks 1, 2, 3 MUST reject immediately; fragmented WRITE_PREFIX/WRITE_BODY -> REPLIED!
        for (int bad_chunk = 0; bad_chunk < 3; ++bad_chunk) {
            TeachingSessionFsm bf{}; bf.phase = TeachingSessionFsm::Phase::CONNECTING;
            ASSERT_EQ(bf.OnIoCompleted(1000ULL, true, 0u, false, 0u), TeachingPollResult::PROGRESS);
            ASSERT_EQ(bf.OnIoCompleted(2000ULL, true, 4u, true, 12u), TeachingPollResult::PROGRESS);
            for (int c = 0; c <= bad_chunk; ++c) {
                const bool ok_peer = (c != bad_chunk);
                EXPECT_EQ(bf.OnIoCompleted(2010ULL + static_cast<uint64_t>(c) * 10ULL, true, 4u, ok_peer, 0u),
                          ok_peer ? TeachingPollResult::PROGRESS : TeachingPollResult::REJECTED);
            }
        }
        TeachingSessionFsm wf{}; wf.phase = TeachingSessionFsm::Phase::WRITE_PREFIX; wf.resp_target = 8u; wf.frame_deadline_ns = 900000ULL;
        ASSERT_EQ(wf.OnIoCompleted(1000ULL, true, 2u, true, 0u), TeachingPollResult::PROGRESS);
        ASSERT_EQ(wf.OnIoCompleted(1010ULL, true, 2u, true, 0u), TeachingPollResult::PROGRESS);
        EXPECT_EQ(wf.phase, TeachingSessionFsm::Phase::WRITE_BODY);
        ASSERT_EQ(wf.OnIoCompleted(1020ULL, true, 3u, true, 0u), TeachingPollResult::PROGRESS);
        EXPECT_EQ(wf.OnIoCompleted(1030ULL, true, 5u, true, 0u), TeachingPollResult::REPLIED);
        EXPECT_EQ(wf.phase, TeachingSessionFsm::Phase::READ_PREFIX);
    }

    // MAJOR-02: All prefix split patterns (1+1+1+1, 1+3, 2+2, 3+1) + mid-prefix identity mismatch MUST reject immediately.
    const std::vector<std::vector<std::size_t>> splits = {{1u, 1u, 1u, 1u}, {1u, 3u}, {2u, 2u}, {3u, 1u}};
    for (const auto& pattern : splits) {
        // Happy fragmented prefix: peer_verified set on fragment 1; req_target stays 0 until 4th byte decoded.
        TeachingSessionFsm fsm{}; fsm.phase = TeachingSessionFsm::Phase::CONNECTING;
        ASSERT_EQ(fsm.OnIoCompleted(1000ULL, true, 0u, false, 0u), TeachingPollResult::PROGRESS);
        for (std::size_t idx = 0u; idx < pattern.size(); ++idx) {
            const bool last = (idx + 1u == pattern.size());
            ASSERT_EQ(fsm.OnIoCompleted(2000ULL + idx * 10ULL, true, pattern[idx], true, last ? 32u : 0u), TeachingPollResult::PROGRESS);
            EXPECT_TRUE(fsm.peer_verified);
            EXPECT_EQ(fsm.req_target, last ? 32u : 0u);
        }
        EXPECT_EQ(fsm.phase, TeachingSessionFsm::Phase::READ_BODY);

        // Identity mismatch on EVERY fragment index MUST reject immediately!
        for (std::size_t bad_idx = 0u; bad_idx < pattern.size(); ++bad_idx) {
            TeachingSessionFsm bad{}; bad.phase = TeachingSessionFsm::Phase::CONNECTING;
            ASSERT_EQ(bad.OnIoCompleted(1000ULL, true, 0u, false, 0u), TeachingPollResult::PROGRESS);
            for (std::size_t idx = 0u; idx <= bad_idx; ++idx) {
                const bool peer_ok = (idx != bad_idx);
                const bool last = (idx + 1u == pattern.size());
                const auto r = bad.OnIoCompleted(2000ULL + idx * 10ULL, true, pattern[idx], peer_ok, last ? 32u : 0u);
                EXPECT_EQ(r, peer_ok ? TeachingPollResult::PROGRESS : TeachingPollResult::REJECTED);
            }
            EXPECT_EQ(bad.req_target, 0u);
        }
    }

    // MAJOR-03: Bounded poll-driven shutdown drain, cancel failure retry, completion race, grace expiry -> FAULT, and late recovery.
    {
        TeachingSessionFsm fsm{}; fsm.frame_timeout_ms = 500u; fsm.io_pending = true; fsm.phase = TeachingSessionFsm::Phase::READ_PREFIX;
        // Cancel fails transiently -> cancel_issued stays false so next poll retries!
        EXPECT_EQ(fsm.OnStopPoll(1000ULL, false, false), TeachingPollResult::STOPPING);
        EXPECT_FALSE(fsm.cancel_issued);
        EXPECT_TRUE(fsm.io_pending);
        // Next poll cancel succeeds -> STOPPING within grace window.
        EXPECT_EQ(fsm.OnStopPoll(2000ULL, true, false), TeachingPollResult::STOPPING);
        EXPECT_TRUE(fsm.cancel_issued);
        // Grace expires while IRP still pending -> FAULT while retaining io_pending == true (zero premature UAF!).
        EXPECT_EQ(fsm.OnStopPoll(fsm.drain_deadline_ns + 1ULL, false, false), TeachingPollResult::FAULT);
        EXPECT_EQ(fsm.phase, TeachingSessionFsm::Phase::FAULT);
        EXPECT_TRUE(fsm.io_pending);
        // Delayed completion arrives AFTER entering FAULT -> cleanly transitions to STOPPED and releases io_pending!
        EXPECT_EQ(fsm.OnStopPoll(fsm.drain_deadline_ns + 5000ULL, false, true), TeachingPollResult::STOPPED);
        EXPECT_FALSE(fsm.io_pending);
    }
    {
        // R4 MINOR-01 & Code R4 MINOR-01: Previously FAULTed drain (stop_deadline_set=false) MUST stay FAULT (never STOPPING) until io_done==true -> STOPPED!
        TeachingSessionFsm fsm{}; fsm.phase = TeachingSessionFsm::Phase::FAULT; fsm.io_pending = true; fsm.stop_deadline_set = false;
        EXPECT_EQ(fsm.OnStopPoll(1000ULL, false, false), TeachingPollResult::FAULT);
        EXPECT_EQ(fsm.phase, TeachingSessionFsm::Phase::FAULT);
        EXPECT_TRUE(fsm.io_pending);
        EXPECT_EQ(fsm.OnStopPoll(1000ULL, true, false), TeachingPollResult::FAULT);  // Same tick still FAULT
        EXPECT_EQ(fsm.OnStopPoll(1000ULL, false, true), TeachingPollResult::STOPPED);  // Terminal completion recovers cleanly
        EXPECT_FALSE(fsm.io_pending);
    }
    {
        // Completion racing CancelIoEx (ERROR_NOT_FOUND -> cancel_ok=false, io_done=true) -> immediately STOPPED.
        TeachingSessionFsm fsm{}; fsm.io_pending = true; fsm.phase = TeachingSessionFsm::Phase::READ_BODY;
        EXPECT_EQ(fsm.OnStopPoll(1000ULL, false, true), TeachingPollResult::STOPPED);
        EXPECT_FALSE(fsm.io_pending);
    }
}

TEST(TeachingTransportIdentityUnit, PeerAuthPolicyAndWin32KernelImpersonationBehavior) {
    auto valid = MakeValidAuthInput();
    EXPECT_TRUE(TeachingRestrictedEndpoint::VerifyPeerAuthPolicy(valid));
    { auto x = valid; x.actual_sid = kSyntheticTeachSidB; EXPECT_FALSE(TeachingRestrictedEndpoint::VerifyPeerAuthPolicy(x)); }
    { auto x = valid; x.impersonation_level = 0u; EXPECT_FALSE(TeachingRestrictedEndpoint::VerifyPeerAuthPolicy(x)); }
    { auto x = valid; x.impersonation_level = 2u; EXPECT_FALSE(TeachingRestrictedEndpoint::VerifyPeerAuthPolicy(x)); }
    { auto x = valid; x.impersonation_level = 3u; EXPECT_FALSE(TeachingRestrictedEndpoint::VerifyPeerAuthPolicy(x)); }
    { auto x = valid; x.client_process_id = 0u; EXPECT_FALSE(TeachingRestrictedEndpoint::VerifyPeerAuthPolicy(x)); }
    { auto x = valid; x.auth_luid = 0ULL; EXPECT_FALSE(TeachingRestrictedEndpoint::VerifyPeerAuthPolicy(x)); }
    { auto x = valid; x.pipe_windows_session_id = 1u; EXPECT_FALSE(TeachingRestrictedEndpoint::VerifyPeerAuthPolicy(x)); }
    { auto x = valid; x.token_windows_session_id = 1u; EXPECT_FALSE(TeachingRestrictedEndpoint::VerifyPeerAuthPolicy(x)); }
    // Isolated expected-session mismatch where pipe == token != expected
    { auto x = valid; x.pipe_windows_session_id = 2u; x.token_windows_session_id = 2u; x.expected_windows_session_id = 0u;
      EXPECT_FALSE(TeachingRestrictedEndpoint::VerifyPeerAuthPolicy(x)); }
    // Bound-session drift on LUID, PID, and Windows session ID individually
    { auto x = valid; x.has_bound_session = true; x.bound_auth_luid = x.auth_luid; x.bound_process_id = x.client_process_id;
      x.bound_windows_session_id = x.pipe_windows_session_id;
      EXPECT_TRUE(TeachingRestrictedEndpoint::VerifyPeerAuthPolicy(x));
      { auto y = x; y.bound_auth_luid ^= 1ULL; EXPECT_FALSE(TeachingRestrictedEndpoint::VerifyPeerAuthPolicy(y)); }
      { auto y = x; y.bound_process_id += 1u; EXPECT_FALSE(TeachingRestrictedEndpoint::VerifyPeerAuthPolicy(y)); }
      { auto y = x; y.bound_windows_session_id += 1u; EXPECT_FALSE(TeachingRestrictedEndpoint::VerifyPeerAuthPolicy(y)); } }

    // Default endpoint lifecycle & invalid config boundaries (lower, upper, suffix, null handler)
    TeachingRestrictedEndpoint ep;
    EXPECT_FALSE(ep.IsRunning());
    EXPECT_EQ(ep.PollOnce(), TeachingPollResult::STOPPED);
    EXPECT_TRUE(ep.Stop());
    ep.RequestStop();
    EXPECT_TRUE(ep.Stop());
    const auto noop = [](const TeachingPeerIdentity&, std::string_view, std::string&) { return true; };
    TeachingEndpointConfig bad_cfg{};
    bad_cfg.teaching_user_sid = std::wstring(kSyntheticTeachSidA);
    bad_cfg.frame_timeout_ms = 10u; EXPECT_FALSE(ep.Start(bad_cfg, noop));
    bad_cfg.frame_timeout_ms = 60001u; bad_cfg.idle_timeout_ms = 60001u; EXPECT_FALSE(ep.Start(bad_cfg, noop));
    bad_cfg.frame_timeout_ms = 2000u; bad_cfg.idle_timeout_ms = 1000u; EXPECT_FALSE(ep.Start(bad_cfg, noop));
    bad_cfg.idle_timeout_ms = 300001u; EXPECT_FALSE(ep.Start(bad_cfg, noop));
    bad_cfg.idle_timeout_ms = 10000u; bad_cfg.instance_suffix = L"bad..name"; EXPECT_FALSE(ep.Start(bad_cfg, noop));
    bad_cfg.instance_suffix.clear(); EXPECT_FALSE(ep.Start(bad_cfg, nullptr));

#ifdef _WIN32
    // Overlapped, deadlock-free Win32 kernel probe for B01 (ERROR_CANNOT_IMPERSONATE), B03 (SQOS), and B04 (CancelIoEx + rebind).
    std::wstring owner_sid; uint32_t win_sess = 0u;
    ASSERT_TRUE(QueryCurrentProcessSidAndSession(owner_sid, win_sess));
    const std::wstring sddl = L"O:" + owner_sid + L"D:P(A;;FA;;;" + owner_sid + L")";
    PSECURITY_DESCRIPTOR raw_sd = nullptr;
    ASSERT_TRUE(::ConvertStringSecurityDescriptorToSecurityDescriptorW(sddl.c_str(), SDDL_REVISION_1, &raw_sd, nullptr));
    TestLocalMem sd{raw_sd};
    SECURITY_ATTRIBUTES sa{sizeof(SECURITY_ATTRIBUTES), sd.p, FALSE};
    std::string nonce; ASSERT_TRUE(ControlAuthorityManager::GenerateCsprngTokenHex32(nonce));
    const std::wstring probe_pipe = LR"(\\.\pipe\GRC.Teaching.Sh02Probe.)" + std::wstring(nonce.begin(), nonce.begin() + 12);
    {
        TestHandle srv{::CreateNamedPipeW(
            probe_pipe.c_str(), PIPE_ACCESS_DUPLEX | FILE_FLAG_FIRST_PIPE_INSTANCE | FILE_FLAG_OVERLAPPED,
            PIPE_TYPE_BYTE | PIPE_READMODE_BYTE | PIPE_WAIT | PIPE_REJECT_REMOTE_CLIENTS, 1u, 1024u, 1024u, 1000u, &sa)};
        ASSERT_NE(srv.h, INVALID_HANDLE_VALUE);
        HANDLE dup = ::CreateNamedPipeW(
            probe_pipe.c_str(), PIPE_ACCESS_DUPLEX | FILE_FLAG_FIRST_PIPE_INSTANCE | FILE_FLAG_OVERLAPPED,
            PIPE_TYPE_BYTE | PIPE_READMODE_BYTE | PIPE_WAIT | PIPE_REJECT_REMOTE_CLIENTS, 1u, 1024u, 1024u, 1000u, &sa);
        EXPECT_EQ(dup, INVALID_HANDLE_VALUE);
        if (dup != INVALID_HANDLE_VALUE) ::CloseHandle(dup);

        const auto probe_client = [&](DWORD sqos_flag, SECURITY_IMPERSONATION_LEVEL expected_level,
                                      bool check_pre_read_impersonation, bool expect_open_token_anon_err) {
            struct PipeReset { HANDLE h; ~PipeReset() { ::DisconnectNamedPipe(h); } } pipe_reset{srv.h};
            SafeOverlappedOp conn_op(srv.h); ASSERT_TRUE(conn_op.Ready());
            const BOOL c0 = ::ConnectNamedPipe(srv.h, &conn_op.st->ov);
            const DWORD cerr = c0 ? ERROR_SUCCESS : ::GetLastError();
            if (c0 == FALSE && cerr == ERROR_IO_PENDING) conn_op.ArmPending();
            ASSERT_TRUE(c0 != FALSE || cerr == ERROR_IO_PENDING || cerr == ERROR_PIPE_CONNECTED);

            std::atomic<bool> allow_write{!check_pre_read_impersonation}, allow_close{false};
            std::atomic<bool> cli_opened{false}, cli_wrote{false};
            std::thread cli([&]() {
                HANDLE c = OpenClientPipeWithRetry(probe_pipe, SECURITY_SQOS_PRESENT | sqos_flag);
                if (c != INVALID_HANDLE_VALUE) {
                    cli_opened.store(true, std::memory_order_release);
                    while (!allow_write.load(std::memory_order_acquire)) std::this_thread::yield();
                    const auto hdr = MakeLe32(4u); DWORD w = 0u;
                    if (::WriteFile(c, hdr.data(), 4u, &w, nullptr) && w == 4u) cli_wrote.store(true, std::memory_order_release);
                    while (!allow_close.load(std::memory_order_acquire)) std::this_thread::yield();
                    ::CloseHandle(c);
                }
            });
            struct JoinGuard {
                std::atomic<bool>& w; std::atomic<bool>& cl; std::thread& t;
                ~JoinGuard() { w.store(true, std::memory_order_release); cl.store(true, std::memory_order_release); if (t.joinable()) t.join(); }
            } jg{allow_write, allow_close, cli};

            if (conn_op.st->pending) {
                DWORD unused = 0u, werr = 0u; ASSERT_TRUE(conn_op.WaitBounded(5000u, unused, werr));
            }
            if (check_pre_read_impersonation) {
                const BOOL pre_imp = ::ImpersonateNamedPipeClient(srv.h);
                const DWORD pre_err = pre_imp ? ERROR_SUCCESS : ::GetLastError();
                if (pre_imp) { ASSERT_TRUE(::RevertToSelf()); }
                EXPECT_FALSE(pre_imp);
                EXPECT_EQ(pre_err, static_cast<DWORD>(ERROR_CANNOT_IMPERSONATE));
                allow_write.store(true, std::memory_order_release);
            }
            SafeOverlappedOp read_op(srv.h); ASSERT_TRUE(read_op.Ready());
            DWORD rd = 0u, rerr = 0u;
            const BOOL r0 = ::ReadFile(srv.h, read_op.st->buf.data(), 4u, nullptr, &read_op.st->ov);
            const DWORD r0_err = r0 ? ERROR_SUCCESS : ::GetLastError();
            if (r0 == FALSE && r0_err == ERROR_IO_PENDING) read_op.ArmPending();
            if (r0 != FALSE) { ASSERT_TRUE(::GetOverlappedResult(srv.h, &read_op.st->ov, &rd, FALSE)); }
            else { ASSERT_EQ(r0_err, static_cast<DWORD>(ERROR_IO_PENDING)); ASSERT_TRUE(read_op.WaitBounded(5000u, rd, rerr)); }
            ASSERT_EQ(rd, 4u);

            ASSERT_TRUE(::ImpersonateNamedPipeClient(srv.h));
            HANDLE tok_raw = nullptr;
            const BOOL open_ok = ::OpenThreadToken(::GetCurrentThread(), TOKEN_QUERY, TRUE, &tok_raw);
            const DWORD open_err = open_ok ? ERROR_SUCCESS : ::GetLastError();
            ASSERT_TRUE(::RevertToSelf());
            TestHandle tok{open_ok ? tok_raw : nullptr};
            if (expect_open_token_anon_err) {
                EXPECT_FALSE(open_ok);
                EXPECT_EQ(open_err, static_cast<DWORD>(ERROR_CANT_OPEN_ANONYMOUS));
            } else {
                ASSERT_TRUE(open_ok && tok.h != nullptr);
                SECURITY_IMPERSONATION_LEVEL lvl = SecurityDelegation; DWORD cb = 0u;
                ASSERT_TRUE(::GetTokenInformation(tok.h, TokenImpersonationLevel, &lvl, sizeof(lvl), &cb));
                EXPECT_EQ(lvl, expected_level);
            }
            ULONG pid = 0u, psess = 0u;
            ASSERT_TRUE(::GetNamedPipeClientProcessId(srv.h, &pid) && ::GetNamedPipeClientSessionId(srv.h, &psess));
            EXPECT_EQ(pid, ::GetCurrentProcessId());
            EXPECT_EQ(psess, win_sess);
            allow_close.store(true, std::memory_order_release);
            cli.join();
            EXPECT_TRUE(cli_opened.load());
            EXPECT_TRUE(cli_wrote.load());
        };
        probe_client(SECURITY_CONTEXT_TRACKING | SECURITY_IDENTIFICATION, SecurityIdentification, true, false);
        ASSERT_FALSE(HasFatalFailure());
        probe_client(SECURITY_IDENTIFICATION, SecurityIdentification, false, false);
        ASSERT_FALSE(HasFatalFailure());
        probe_client(SECURITY_IMPERSONATION, SecurityImpersonation, false, false);
        ASSERT_FALSE(HasFatalFailure());
        probe_client(SECURITY_ANONYMOUS, SecurityAnonymous, false, true);
        ASSERT_FALSE(HasFatalFailure());

        // MAJOR-04/M-06/R3 MAJOR-03 safe kernel cancellation + drain verification: capture error & arm ownership BEFORE any assertion.
        SafeOverlappedOp cancel_op(srv.h); ASSERT_TRUE(cancel_op.Ready());
        const BOOL c1 = ::ConnectNamedPipe(srv.h, &cancel_op.st->ov);
        const DWORD c1_err = c1 ? ERROR_SUCCESS : ::GetLastError();
        if (c1 == FALSE && c1_err == ERROR_IO_PENDING) cancel_op.ArmPending();
        ASSERT_FALSE(c1);
        ASSERT_EQ(c1_err, static_cast<DWORD>(ERROR_IO_PENDING));
        ASSERT_TRUE(::CancelIoEx(srv.h, &cancel_op.st->ov));
        DWORD cx = 0u, cerr = 0u;
        EXPECT_FALSE(cancel_op.WaitBounded(2000u, cx, cerr));
        EXPECT_EQ(cerr, static_cast<DWORD>(ERROR_OPERATION_ABORTED));
    }
    // After drained close, immediate clean first-instance rebind on exact same pipe name MUST succeed!
    TestHandle rebound{::CreateNamedPipeW(
        probe_pipe.c_str(), PIPE_ACCESS_DUPLEX | FILE_FLAG_FIRST_PIPE_INSTANCE | FILE_FLAG_OVERLAPPED,
        PIPE_TYPE_BYTE | PIPE_READMODE_BYTE | PIPE_WAIT | PIPE_REJECT_REMOTE_CLIENTS, 1u, 1024u, 1024u, 1000u, &sa)};
    EXPECT_NE(rebound.h, INVALID_HANDLE_VALUE);

    // Optional live 2-account negative probe (complete valid frame + synchronized client lifetime) when GRC_SH02_TEACHING_SID is set.
    const std::wstring fixture_sid = ReadOptionalEnvW(L"GRC_SH02_TEACHING_SID");
    if (!fixture_sid.empty()) {
        TeachingRestrictedEndpoint live_ep;
        TeachingEndpointConfig lcfg{};
        lcfg.teaching_user_sid = fixture_sid;
        lcfg.instance_suffix = L"sh02-" + std::wstring(nonce.begin(), nonce.begin() + 10);
        lcfg.expected_windows_session_id = win_sess; lcfg.frame_timeout_ms = 500u; lcfg.idle_timeout_ms = 1000u;
        int handler_calls = 0;
        ASSERT_TRUE(live_ep.Start(lcfg, [&](const TeachingPeerIdentity&, std::string_view, std::string&) { ++handler_calls; return true; }));
        EXPECT_TRUE(live_ep.IsRunning());
        std::wstring live_pipe; ASSERT_TRUE(TeachingRestrictedEndpoint::BuildPipeName(lcfg.instance_suffix, live_pipe));
        std::atomic<bool> done_flag{false}, cli_opened{false}, cli_wrote{false};
        std::thread owner_cli([&]() {
            HANDLE c = OpenClientPipeWithRetry(live_pipe, SECURITY_SQOS_PRESENT | SECURITY_IDENTIFICATION);
            if (c != INVALID_HANDLE_VALUE) {
                cli_opened.store(true, std::memory_order_release);
                const std::array<uint8_t, 6> frame{2u, 0u, 0u, 0u, '{', '}'}; DWORD w = 0u;
                if (::WriteFile(c, frame.data(), 6u, &w, nullptr) && w == 6u) cli_wrote.store(true, std::memory_order_release);
                while (!done_flag.load(std::memory_order_acquire)) std::this_thread::sleep_for(std::chrono::milliseconds(5));
                ::CloseHandle(c);
            }
        });
        struct JoinLive { std::atomic<bool>& f; std::thread& t; ~JoinLive() { f.store(true, std::memory_order_release); if (t.joinable()) t.join(); } } jl{done_flag, owner_cli};
        bool rejected = false;
        for (int i = 0; i < 200 && !rejected; ++i) {
            if (live_ep.PollOnce() == TeachingPollResult::REJECTED) rejected = true;
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        done_flag.store(true, std::memory_order_release); owner_cli.join();
        EXPECT_TRUE(cli_opened.load()); EXPECT_TRUE(cli_wrote.load());
        EXPECT_TRUE(rejected); EXPECT_EQ(handler_calls, 0);
        const bool stopped_ok = live_ep.Stop();
        const bool still_running = live_ep.IsRunning();
        EXPECT_TRUE(stopped_ok); EXPECT_FALSE(still_running);
        const bool probe_ok = cli_opened.load() && cli_wrote.load() && rejected && (handler_calls == 0) && stopped_ok && !still_running;

        // R4 MAJOR-01 & Code R4 MINOR-03: Concurrent RequestStop() racing Start() either aborts Start() or remains latched for immediate PollOnce() stop.
        {
            TeachingRestrictedEndpoint race_ep;
            TeachingEndpointConfig rcfg = lcfg;
            rcfg.instance_suffix = L"sh02-r-" + std::wstring(nonce.begin(), nonce.begin() + 8);
            std::atomic<bool> stop_hammer{true};
            std::thread stopper([&]() { while (stop_hammer.load(std::memory_order_relaxed)) race_ep.RequestStop(); });
            for (int iter = 0; iter < 5; ++iter) {
                if (race_ep.Start(rcfg, [](const TeachingPeerIdentity&, std::string_view, std::string&) { return true; })) {
                    race_ep.RequestStop();  // Ensure a stop after Start() entry is always latched via stop_gen_
                    const auto pr = race_ep.PollOnce();
                    EXPECT_TRUE(pr == TeachingPollResult::STOPPING || pr == TeachingPollResult::STOPPED);
                    EXPECT_TRUE(race_ep.Stop());
                }
                EXPECT_FALSE(race_ep.IsRunning());
            }
            stop_hammer.store(false, std::memory_order_relaxed);
            stopper.join();
            EXPECT_TRUE(race_ep.Stop());
        }
        std::printf("[SH02_FIXTURE_NOTE] GRC_SH02_TEACHING_SID owner-rejection probe %s; positive 2-account exchange remains PENDING_TWO_ACCOUNT_WIN_FIXTURE\n",
                    probe_ok ? "PASSED" : "FAILED");
    } else {
        std::printf("[SH02_FIXTURE_NOTE] GRC_SH02_TEACHING_SID unset -> live cross-principal exchange remains PENDING_TWO_ACCOUNT_WIN_FIXTURE\n");
    }
    std::printf("[SH02_FIXTURE_NOTE] Remote SMB Named Pipe rejection remains PENDING_REMOTE_SMB_FIXTURE\n");
#endif
}

// ==================== GROUP 2: PROPERTY TEST (>= 256 SESSIONS) ====================

TEST(TeachingTransportIdentityProperty, Over256SessionsCsprngUniquenessBindingAndSpoofImmunity) {
    constexpr std::size_t kSessions = 256u;
    std::unordered_set<std::string> seen_ids;
    seen_ids.reserve(kSessions);
    for (std::size_t i = 0u; i < kSessions; ++i) {
        std::string sid_hex;
        ASSERT_TRUE(ControlAuthorityManager::GenerateCsprngTokenHex32(sid_hex));
        ASSERT_TRUE(IsLowerHex32(sid_hex));
        ASSERT_TRUE(seen_ids.insert(sid_hex).second);

        auto auth = MakeValidAuthInput(kSyntheticTeachSidA);
        auth.client_process_id = static_cast<uint32_t>(1000u + i);
        auth.auth_luid = 0x10000ULL + static_cast<uint64_t>(i);
        ASSERT_TRUE(TeachingRestrictedEndpoint::VerifyPeerAuthPolicy(auth));

        // Drive production TeachingSessionFsm across 3 persistent frames, verifying stable binding & drift rejection.
        TeachingSessionFsm fsm{}; fsm.phase = TeachingSessionFsm::Phase::CONNECTING;
        ASSERT_EQ(fsm.OnIoCompleted(1000ULL, true, 0u, false, 0u), TeachingPollResult::PROGRESS);
        auth.has_bound_session = true; auth.bound_auth_luid = auth.auth_luid;
        auth.bound_process_id = auth.client_process_id; auth.bound_windows_session_id = auth.pipe_windows_session_id;
        for (uint64_t f = 0ULL; f < 3ULL; ++f) {
            const uint64_t base_t = 2000ULL + f * 100000ULL;
            ASSERT_TRUE(TeachingRestrictedEndpoint::VerifyPeerAuthPolicy(auth));
            ASSERT_EQ(fsm.OnIoCompleted(base_t, true, 2u, true, 0u), TeachingPollResult::PROGRESS);
            ASSERT_EQ(fsm.OnIoCompleted(base_t + 10ULL, true, 2u, true, 12u), TeachingPollResult::PROGRESS);
            ASSERT_EQ(fsm.OnIoCompleted(base_t + 20ULL, true, 12u, true, 0u), TeachingPollResult::PROGRESS);
            fsm.phase = TeachingSessionFsm::Phase::WRITE_PREFIX; fsm.resp_target = 8u; fsm.frame_deadline_ns = base_t + 5000000ULL;
            ASSERT_EQ(fsm.OnIoCompleted(base_t + 30ULL, true, 4u, true, 0u), TeachingPollResult::PROGRESS);
            ASSERT_EQ(fsm.OnIoCompleted(base_t + 40ULL, true, 8u, true, 0u), TeachingPollResult::REPLIED);
            EXPECT_TRUE(fsm.peer_verified);
        }
        { auto d = auth; d.auth_luid += 1ULL; EXPECT_FALSE(TeachingRestrictedEndpoint::VerifyPeerAuthPolicy(d)); }
        { auto d = auth; d.client_process_id += 1u; EXPECT_FALSE(TeachingRestrictedEndpoint::VerifyPeerAuthPolicy(d)); }
        { auto d = auth; d.bound_windows_session_id += 1u; EXPECT_FALSE(TeachingRestrictedEndpoint::VerifyPeerAuthPolicy(d)); }

        std::string spoof = "{\"client_kind\":\"HMI_KUKA\",\"client_id\":\"hmi-1\",\"process_id\":1,\"session_id\":\"00000000000000000000000000000000\",\"mastership_token\":\"ffffffffffffffffffffffffffffffff\"}";
        ASSERT_TRUE(TeachingRestrictedEndpoint::ValidPayload(spoof));
        EXPECT_EQ(TeachingPeerIdentity::client_kind, AuthorityClientKind::TEACHING_PROPOSAL_ONLY);
        RoleAuthStore::WipeString(spoof); EXPECT_TRUE(spoof.empty());
        RoleAuthStore::WipeString(sid_hex); EXPECT_TRUE(sid_hex.empty());
    }
    EXPECT_EQ(seen_ids.size(), kSessions);
}

// ==================== GROUP 3: FUZZ TEST (10,000 DETERMINISTIC MUTATIONS) ====================

TEST(TeachingTransportIdentityFuzz, TenThousandDeterministicMutationsSingleFaultOracle) {
    std::mt19937_64 rng(0x53483032ULL);
    std::array<int, 5> fam_cov{};

    // Family 0: 2,500 LE32 length & overflow boundaries (5 sub-modes)
    std::array<int, 5> sub0{};
    for (int i = 0; i < 2500; ++i) {
        uint32_t v = 0u; const uint32_t k = static_cast<uint32_t>(rng() % 5u);
        if (k == 0u) v = 0u;
        else if (k == 1u) v = 1u + static_cast<uint32_t>(rng() % 65536u);
        else if (k == 2u) v = 65537u + static_cast<uint32_t>(rng() % 65536u);
        else if (k == 3u) v = 0xFFFF0000u | static_cast<uint32_t>(rng() & 0xFFFFu);
        else v = static_cast<uint32_t>(rng());
        ASSERT_EQ(TeachingRestrictedEndpoint::DecodeLength(MakeLe32(v)), (v >= 1u && v <= 65536u) ? v : 0u);
        ++sub0[k]; ++fam_cov[0];
    }
    for (int c : sub0) ASSERT_GT(c, 0);

    // Family 1: 2,500 invalid UTF-8, NUL, empty & oversize mutations (4 sub-modes)
    const std::array<std::string_view, 7> bad_utf8 = {
        std::string_view("\xC0\xAF", 2u), std::string_view("\xE0\x80\xAF", 3u), std::string_view("\xF0\x80\x80\xAF", 4u),
        std::string_view("\xED\xA0\x80", 3u), std::string_view("\xF4\x90\x80\x80", 4u), std::string_view("\xE2\x82", 2u),
        std::string_view("\xFF", 1u)
    };
    std::array<int, 4> sub1{};
    for (int i = 0; i < 2500; ++i) {
        const uint32_t m = static_cast<uint32_t>(rng() % 4u);
        std::string s = "{\"i\":" + std::to_string(i) + ",\"p\":\"";
        if (m == 0u) { s.push_back('\0'); s.append("\"}"); }
        else if (m == 1u) { s.append(bad_utf8[rng() % bad_utf8.size()]); s.append("\"}"); }
        else if (m == 2u) { s.clear(); }
        else { s.assign(65537u + static_cast<std::size_t>(rng() % 64u), 'a'); }
        ASSERT_FALSE(TeachingRestrictedEndpoint::ValidPayload(s));
        ++sub1[m]; ++fam_cov[1];
    }
    for (int c : sub1) ASSERT_GT(c, 0);

    // Family 2: 2,000 SID grammar, injection & broad-identity mutations (6 sub-modes)
    const std::array<std::wstring_view, 6> bad_sids = {L"S-1-1-0", L"S-1-5-11", L"S-1-5-32-544", L"S-1-5-18", L"S-1-5-80-0", L"WD"};
    std::array<int, 6> sub2{};
    for (int i = 0; i < 2000; ++i) {
        const uint32_t m = static_cast<uint32_t>(rng() % 6u); std::wstring s;
        if (m == 0u) s = std::wstring(bad_sids[rng() % bad_sids.size()]);
        else if (m == 1u) s = L"S-1-5-21-1-2-3-" + std::to_wstring(rng() % 1000ULL);
        else if (m == 2u) s = L"S-1-5-21-01-2-3-" + std::to_wstring(1000ULL + (rng() % 5000ULL));
        else if (m == 3u) s = L"S-1-5-21-1-2-3-" + std::to_wstring(4294967296ULL + (rng() % 1000ULL));
        else if (m == 4u) s = std::wstring(kSyntheticTeachSidA) + L")(A;;GA;;;WD)";
        else { s = std::wstring(kSyntheticTeachSidA); s.push_back(L'\0'); s.push_back(L'x'); }
        ASSERT_FALSE(TeachingRestrictedEndpoint::IsValidTeachingSidSyntax(s));
        ++sub2[m]; ++fam_cov[2];
    }
    for (int c : sub2) ASSERT_GT(c, 0);

    // Family 3: 2,000 pipe suffix & production TeachingSessionFsm fragmented prefix/body mutations (3 sub-modes)
    const std::wstring bad_chars = L".\\/*? ;()!@#$%^&+=[]{}|~`";
    std::array<int, 3> sub3{};
    for (int i = 0; i < 2000; ++i) {
        const uint32_t m = static_cast<uint32_t>(rng() % 3u); std::wstring out;
        if (m == 0u) {
            std::wstring suf = L"ok-" + std::to_wstring(i); suf.push_back(bad_chars[rng() % bad_chars.size()]);
            ASSERT_FALSE(TeachingRestrictedEndpoint::BuildPipeName(suf, out));
        } else if (m == 1u) {
            ASSERT_FALSE(TeachingRestrictedEndpoint::BuildPipeName(std::wstring(33u + static_cast<std::size_t>(rng() % 16u), L'a'), out));
        } else {
            const uint32_t raw_len = (rng() % 2u == 0u) ? (1u + static_cast<uint32_t>(rng() % 65536u))
                                                        : (65537u + static_cast<uint32_t>(rng() % 100000u));
            const auto src = MakeLe32(raw_len);
            TeachingSessionFsm fsm{}; fsm.phase = TeachingSessionFsm::Phase::CONNECTING;
            ASSERT_EQ(fsm.OnIoCompleted(1000ULL, true, 0u, false, 0u), TeachingPollResult::PROGRESS);
            std::array<uint8_t, 4> acc{}; std::size_t pos = 0u; TeachingPollResult last = TeachingPollResult::IDLE;
            while (pos < 4u) {
                const std::size_t take = 1u + static_cast<std::size_t>(rng() % (4u - pos));
                for (std::size_t k = 0u; k < take; ++k) acc[pos + k] = src[pos + k];
                pos += take;
                const uint32_t dec = (pos == 4u) ? TeachingRestrictedEndpoint::DecodeLength(acc) : 0u;
                last = fsm.OnIoCompleted(2000ULL + pos * 10ULL, true, take, true, dec);
            }
            if (raw_len <= 65536u) {
                ASSERT_EQ(last, TeachingPollResult::PROGRESS);
                ASSERT_EQ(fsm.req_target, raw_len);
                // Also drive fragmented READ_BODY splits through production TeachingSessionFsm!
                std::size_t body_rem = raw_len;
                uint64_t bt = 3000ULL;
                while (body_rem > 0u) {
                    const std::size_t chunk = (body_rem <= 16u) ? body_rem : (1u + static_cast<std::size_t>(rng() % std::min<std::size_t>(body_rem, 16384u)));
                    ASSERT_EQ(fsm.OnIoCompleted(bt, true, chunk, true, 0u), TeachingPollResult::PROGRESS);
                    body_rem -= chunk; bt += 10ULL;
                }
                ASSERT_EQ(fsm.req_done, raw_len);
            } else {
                ASSERT_EQ(last, TeachingPollResult::REJECTED);
                ASSERT_EQ(fsm.req_target, 0u);
            }
        }
        ++sub3[m]; ++fam_cov[3];
    }
    for (int c : sub3) ASSERT_GT(c, 0);

    // Family 4: 1,000 peer auth binding mutations with STRICT single-fault isolation (9 distinct single faults)
    std::array<int, 9> sub4{};
    for (int i = 0; i < 1000; ++i) {
        auto in = MakeValidAuthInput(kSyntheticTeachSidA);
        const uint32_t fault = static_cast<uint32_t>(rng() % 9u);
        if (fault < 6u) {
            in.has_bound_session = false;  // Unbound single-fault isolation
            if (fault == 0u) in.actual_sid = kSyntheticTeachSidB;
            else if (fault == 1u) in.impersonation_level = (rng() % 2u == 0u) ? 0u : (2u + static_cast<uint32_t>(rng() % 2u));
            else if (fault == 2u) in.client_process_id = 0u;
            else if (fault == 3u) in.auth_luid = 0ULL;
            else if (fault == 4u) in.token_windows_session_id = 1u + static_cast<uint32_t>(rng() % 8u);
            else { const uint32_t s = 1u + static_cast<uint32_t>(rng() % 8u); in.pipe_windows_session_id = s; in.token_windows_session_id = s; }
        } else {
            in.has_bound_session = true;  // Bound-only drift single-fault isolation
            in.bound_auth_luid = in.auth_luid; in.bound_process_id = in.client_process_id; in.bound_windows_session_id = in.pipe_windows_session_id;
            if (fault == 6u) in.bound_auth_luid ^= (1ULL << (rng() % 63u));
            else if (fault == 7u) in.bound_process_id += 1u;
            else in.bound_windows_session_id += 1u;
        }
        ASSERT_FALSE(TeachingRestrictedEndpoint::VerifyPeerAuthPolicy(in));
        ++sub4[fault]; ++fam_cov[4];
    }
    for (int c : sub4) ASSERT_GT(c, 0);

    int total = 0;
    for (int c : fam_cov) { ASSERT_GT(c, 0); total += c; }
    EXPECT_EQ(total, 10000);
}

// ==================== GROUP 4: TIMING TEST (50,000 SAMPLES/PATH) ====================

TEST(TeachingTransportIdentityTiming, PureValidationPathsLatencyAndBounds) {
    constexpr std::size_t kSamples = 50000u;
    volatile uint32_t sink = 0u;
    const auto bench = [&](const char* label, auto&& fn) {
        for (int w = 0; w < 2000; ++w) sink = sink ^ fn();
        std::vector<double> us; us.reserve(kSamples);
        for (std::size_t i = 0u; i < kSamples; ++i) {
            const auto t0 = std::chrono::steady_clock::now();
            sink = sink ^ fn();
            const auto t1 = std::chrono::steady_clock::now();
            us.push_back(std::chrono::duration<double, std::micro>(t1 - t0).count());
        }
        std::sort(us.begin(), us.end());
        const double p50 = us[kSamples / 2u], p99 = us[(kSamples * 99u) / 100u];
        std::printf("[SH02_TIMING_US] path=%s samples=%zu p50=%.3f p99=%.3f\n", label, kSamples, p50, p99);
        EXPECT_LT(p50, 10.0); EXPECT_LT(p99, 50.0);
    };

    const auto hdr = MakeLe32(1024u);
    bench("DecodeLength", [&]() -> uint32_t { return TeachingRestrictedEndpoint::DecodeLength(hdr); });
    const std::string sample_json = "{\"schema_version\":\"ipc/1.2\",\"type\":\"teaching_get_world\",\"payload\":{\"note\":\"H\xC3\xA0n th\xE1\xBA\xB3ng\"}}";
    bench("ValidPayload", [&]() -> uint32_t { return TeachingRestrictedEndpoint::ValidPayload(sample_json) ? 1u : 0u; });
    bench("IsValidTeachingSidSyntax", [&]() -> uint32_t { return TeachingRestrictedEndpoint::IsValidTeachingSidSyntax(kSyntheticTeachSidA) ? 1u : 0u; });
    std::wstring pipe_out;
    bench("BuildPipeName", [&]() -> uint32_t { return TeachingRestrictedEndpoint::BuildPipeName(L"sh02-timing-01", pipe_out) ? 1u : 0u; });
    const auto auth_in = MakeValidAuthInput();
    bench("VerifyPeerAuthPolicy", [&]() -> uint32_t { return TeachingRestrictedEndpoint::VerifyPeerAuthPolicy(auth_in) ? 1u : 0u; });
    (void)sink;
}

}  // namespace
}  // namespace robotcontroller::ipc

// Non-RT Win32 kernel peer authentication, SID canonicalization & restricted ACL builder (AI-TEACH-01-SH02, R3).
#include "robotcontroller/ipc/TeachingRestrictedEndpoint.hpp"
#ifdef _WIN32
#include "robotcontroller/ipc/IpcEnvelope.hpp"
#include <cstdlib>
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
#ifdef _MSC_VER
#include <intrin.h>
#endif
#endif
namespace robotcontroller::ipc {
namespace {
bool ParseCanonicalU64(std::wstring_view s, std::size_t& pos, uint64_t max_val, uint64_t& out) noexcept {
    const std::size_t start = pos; uint64_t v = 0ULL;
    while (pos < s.size() && s[pos] >= L'0' && s[pos] <= L'9') {
        const uint64_t d = static_cast<uint64_t>(s[pos] - L'0');
        if ((pos == start + 1u && s[start] == L'0') || v > (max_val - d) / 10ULL) return false;
        v = v * 10ULL + d; ++pos;
    }
    return pos > start && ((out = v), true);
}
#ifdef _WIN32
static_assert(static_cast<uint32_t>(SecurityIdentification) == TeachingRestrictedEndpoint::kRequiredImpersonationLevel);
static_assert((FILE_READ_DATA | FILE_WRITE_DATA | FILE_READ_ATTRIBUTES | READ_CONTROL | SYNCHRONIZE) == TeachingRestrictedEndpoint::kTeachingPipeAccessMask);
static_assert((TeachingRestrictedEndpoint::kTeachingPipeAccessMask & (FILE_CREATE_PIPE_INSTANCE | WRITE_DAC | WRITE_OWNER | DELETE | GENERIC_ALL | GENERIC_WRITE | GENERIC_READ | GENERIC_EXECUTE)) == 0u);
bool ParsePrefixedU32List(std::wstring_view sid, std::wstring_view prefix, int count) noexcept {
    if (sid.size() <= prefix.size() || sid.size() > 96u || sid.substr(0u, prefix.size()) != prefix) return false;
    std::size_t pos = prefix.size(); uint64_t v = 0ULL;
    for (int i = 0; i < count; ++i)
        if ((i > 0 && (pos >= sid.size() || sid[pos++] != L'-')) || !ParseCanonicalU64(sid, pos, 0xFFFFFFFFULL, v)) return false;
    return pos == sid.size();
}
bool IsValidOwnerPrincipalSidSyntax(std::wstring_view sid) noexcept {
    return sid == L"S-1-5-18" || sid == L"S-1-5-19" || sid == L"S-1-5-20" || ParsePrefixedU32List(sid, L"S-1-5-21-", 4) || ParsePrefixedU32List(sid, L"S-1-5-80-", 5);
}
struct LocalMem { void* p = nullptr; explicit LocalMem(void* ptr = nullptr) noexcept : p(ptr) {} ~LocalMem() noexcept { if (p) ::LocalFree(p); }
    void Reset(void* ptr = nullptr) noexcept { if (p) ::LocalFree(p); p = ptr; } LocalMem(const LocalMem&) = delete; LocalMem& operator=(const LocalMem&) = delete; };
struct WinHandle { HANDLE h = nullptr; explicit WinHandle(HANDLE handle = nullptr) noexcept : h(handle) {} ~WinHandle() noexcept { if (h && h != INVALID_HANDLE_VALUE) ::CloseHandle(h); }
    WinHandle(const WinHandle&) = delete; WinHandle& operator=(const WinHandle&) = delete; };
struct RevertGuard {
    bool armed = false; ~RevertGuard() noexcept { Revert(); }
    void Revert() noexcept {
        if (!armed) return;
        armed = false; if (::RevertToSelf() != FALSE) return;
#ifdef _MSC_VER
        ::__fastfail(FAST_FAIL_FATAL_APP_EXIT);
#else
        ::TerminateProcess(::GetCurrentProcess(), 0xC0000409u); std::abort();
#endif
    }
};
void ZeroBytes(void* p, std::size_t n) noexcept { volatile uint8_t* b = static_cast<volatile uint8_t*>(p); for (std::size_t i = 0; i < n; ++i) b[i] = 0u; }
bool SidToString(PSID sid, std::wstring& out) noexcept {
    out.clear(); LPWSTR raw = nullptr; if (!sid || !::IsValidSid(sid) || !::ConvertSidToStringSidW(sid, &raw) || !raw) return false;
    LocalMem g(raw); try { out.assign(raw); return !out.empty(); } catch (...) { out.clear(); return false; }
}
bool ParseAndRoundTripSid(std::wstring_view sid_str, LocalMem& out_psid) noexcept {
    if (sid_str.empty() || sid_str.find(L'\0') != std::wstring_view::npos) return false;
    std::wstring copy; try { copy.assign(sid_str); } catch (...) { return false; }
    PSID raw = nullptr; if (!::ConvertStringSidToSidW(copy.c_str(), &raw) || !raw) return false;
    LocalMem psid(raw); std::wstring rt; if (!::IsValidSid(psid.p) || !SidToString(psid.p, rt) || rt != sid_str) return false;
    out_psid.Reset(psid.p); psid.p = nullptr; return true;
}
bool ResolveProcessOwnerSid(std::wstring& out_sid, LocalMem& out_psid) noexcept {
    out_sid.clear(); HANDLE raw_tok = nullptr; if (!::OpenProcessToken(::GetCurrentProcess(), TOKEN_QUERY, &raw_tok) || !raw_tok) return false;
    WinHandle tok(raw_tok); alignas(TOKEN_USER) unsigned char buf[sizeof(TOKEN_USER) + SECURITY_MAX_SID_SIZE]{}; DWORD cb = 0u;
    const bool got = ::GetTokenInformation(tok.h, TokenUser, buf, static_cast<DWORD>(sizeof(buf)), &cb) != FALSE && cb >= sizeof(TOKEN_USER);
    const bool ok = got && SidToString(reinterpret_cast<const TOKEN_USER*>(buf)->User.Sid, out_sid) && IsValidOwnerPrincipalSidSyntax(out_sid) && ParseAndRoundTripSid(out_sid, out_psid);
    ZeroBytes(buf, sizeof(buf)); if (!ok) out_sid.clear(); return ok;
}
bool VerifyLookupIsLocalUser(PSID sid) noexcept {
    wchar_t name[256]{}, dom[256]{}; DWORD nc = 256u, dc = 256u; SID_NAME_USE use = SidTypeUnknown;
    BOOL ok = ::LookupAccountSidW(nullptr, sid, name, &nc, dom, &dc, &use);
    if (!ok && ::GetLastError() == ERROR_INSUFFICIENT_BUFFER && nc > 0u && nc <= 4096u && dc <= 4096u) {
        try { DWORD dc_cap = dc > 0u ? dc : 1u; std::wstring nb(nc, L'\0'), db(dc_cap, L'\0');
            ok = ::LookupAccountSidW(nullptr, sid, nb.data(), &nc, db.data(), &dc_cap, &use);
            ZeroBytes(nb.data(), nb.size() * sizeof(wchar_t)); ZeroBytes(db.data(), db.size() * sizeof(wchar_t)); } catch (...) { ok = FALSE; }
    }
    ZeroBytes(name, sizeof(name)); ZeroBytes(dom, sizeof(dom)); return ok != FALSE && use == SidTypeUser && nc > 0u;
}
bool CheckAllowAce(const void* raw, DWORD expected_mask, PSID expected_sid) noexcept {
    if (!raw) return false;
    const auto* ace = static_cast<const ACCESS_ALLOWED_ACE*>(raw); constexpr std::size_t kSidOff = offsetof(ACCESS_ALLOWED_ACE, SidStart);
    if (ace->Header.AceType != ACCESS_ALLOWED_ACE_TYPE || ace->Header.AceFlags != 0u || ace->Header.AceSize < kSidOff + 8u || ace->Mask != expected_mask) return false;
    PSID ace_sid = const_cast<DWORD*>(&ace->SidStart);
    return ::IsValidSid(ace_sid) && ace->Header.AceSize >= kSidOff + ::GetLengthSid(ace_sid) && ::EqualSid(ace_sid, expected_sid) != FALSE;
}
bool BuildVerifiedSd(std::wstring_view owner_sid, std::wstring_view teach_sid, bool require_lookup, std::wstring& out_sddl, LocalMem& out_sd) noexcept {
    out_sddl.clear(); LocalMem owner_psid, teach_psid;
    if (!IsValidOwnerPrincipalSidSyntax(owner_sid) || !TeachingRestrictedEndpoint::IsValidTeachingSidSyntax(teach_sid) ||
        !ParseAndRoundTripSid(owner_sid, owner_psid) || !ParseAndRoundTripSid(teach_sid, teach_psid) ||
        ::EqualSid(owner_psid.p, teach_psid.p) != FALSE || (require_lookup && !VerifyLookupIsLocalUser(teach_psid.p))) return false;
    std::wstring sddl;
    try { sddl.append(L"O:").append(owner_sid).append(L"D:P(A;;FA;;;").append(owner_sid).append(L")(A;;0x00120083;;;").append(teach_sid).append(L")"); } catch (...) { return false; }
    PSECURITY_DESCRIPTOR raw_sd = nullptr;
    if (!::ConvertStringSecurityDescriptorToSecurityDescriptorW(sddl.c_str(), SDDL_REVISION_1, &raw_sd, nullptr) || !raw_sd) return false;
    LocalMem sd(raw_sd); SECURITY_DESCRIPTOR_CONTROL ctrl = 0u; DWORD rev = 0u; PSID sd_owner = nullptr;
    BOOL owner_def = TRUE, dacl_present = FALSE, dacl_def = TRUE; PACL dacl = nullptr; ACL_SIZE_INFORMATION info{}; void *r0 = nullptr, *r1 = nullptr;
    if (!::IsValidSecurityDescriptor(sd.p) || !::GetSecurityDescriptorControl(sd.p, &ctrl, &rev) || (ctrl & (SE_DACL_PROTECTED | SE_DACL_PRESENT)) != (SE_DACL_PROTECTED | SE_DACL_PRESENT) ||
        !::GetSecurityDescriptorOwner(sd.p, &sd_owner, &owner_def) || owner_def != FALSE || !sd_owner || !::IsValidSid(sd_owner) || !::EqualSid(sd_owner, owner_psid.p) ||
        !::GetSecurityDescriptorDacl(sd.p, &dacl_present, &dacl, &dacl_def) || !dacl_present || dacl_def || !dacl || !::IsValidAcl(dacl) ||
        !::GetAclInformation(dacl, &info, sizeof(info), AclSizeInformation) || info.AceCount != 2u || !::GetAce(dacl, 0u, &r0) || !::GetAce(dacl, 1u, &r1) ||
        !CheckAllowAce(r0, FILE_ALL_ACCESS, owner_psid.p) || !CheckAllowAce(r1, TeachingRestrictedEndpoint::kTeachingPipeAccessMask, teach_psid.p)) return false;
    out_sddl = std::move(sddl); out_sd.Reset(sd.p); sd.p = nullptr; return true;
}
#endif
}  // namespace
bool TeachingRestrictedEndpoint::IsValidTeachingSidSyntax(std::wstring_view sid) noexcept {
    if (sid.size() < 16u || sid.size() > 64u || sid.substr(0u, 9u) != L"S-1-5-21-") return false;
    std::size_t pos = 9u; uint64_t parts[4]{};
    for (int i = 0; i < 4; ++i)
        if ((i > 0 && (pos >= sid.size() || sid[pos++] != L'-')) || !ParseCanonicalU64(sid, pos, 0xFFFFFFFFULL, parts[i])) return false;
    return pos == sid.size() && parts[3] >= 1000ULL;
}
bool TeachingRestrictedEndpoint::BuildPipeName(std::wstring_view instance_suffix, std::wstring& out_pipe_name) noexcept {
    out_pipe_name.clear(); if (instance_suffix.size() > 32u) return false;
    for (wchar_t c : instance_suffix) if (!((c >= L'A' && c <= L'Z') || (c >= L'a' && c <= L'z') || (c >= L'0' && c <= L'9') || c == L'-')) return false;
    try { out_pipe_name.assign(kDefaultPipe); if (!instance_suffix.empty()) { out_pipe_name.push_back(L'.'); out_pipe_name.append(instance_suffix); } return true; }
    catch (...) { out_pipe_name.clear(); return false; }
}
bool TeachingRestrictedEndpoint::VerifyPeerAuthPolicy(const TeachingPeerAuthCheckInput& in) noexcept {
    if (!IsValidTeachingSidSyntax(in.expected_sid) || !IsValidTeachingSidSyntax(in.actual_sid) || in.expected_sid != in.actual_sid ||
        in.impersonation_level != kRequiredImpersonationLevel || in.client_process_id == 0u || in.auth_luid == 0ULL ||
        in.pipe_windows_session_id != in.token_windows_session_id || in.pipe_windows_session_id != in.expected_windows_session_id) return false;
    return !in.has_bound_session || (in.auth_luid == in.bound_auth_luid && in.client_process_id == in.bound_process_id && in.pipe_windows_session_id == in.bound_windows_session_id);
}
bool TeachingRestrictedEndpoint::ValidateTeachingSid(std::wstring_view sid) noexcept {
#ifdef _WIN32
    LocalMem teach_psid, owner_psid; std::wstring owner_sid;
    if (!IsValidTeachingSidSyntax(sid) || !ParseAndRoundTripSid(sid, teach_psid) || !ResolveProcessOwnerSid(owner_sid, owner_psid)) return false;
    return ::EqualSid(teach_psid.p, owner_psid.p) == FALSE && VerifyLookupIsLocalUser(teach_psid.p);
#else
    (void)sid; return false;
#endif
}
bool TeachingRestrictedEndpoint::BuildAndVerifyRestrictedSddl(std::wstring_view owner_sid, std::wstring_view teaching_sid, std::wstring& out_sddl) noexcept {
#ifdef _WIN32
    LocalMem sd; return BuildVerifiedSd(owner_sid, teaching_sid, false, out_sddl, sd);
#else
    (void)owner_sid; (void)teaching_sid; out_sddl.clear(); return false;
#endif
}
namespace detail {
bool OpenRestrictedTeachingPipe(const TeachingEndpointConfig& cfg, std::wstring& out_pipe_name, std::wstring& out_canonical_sid, void*& out_pipe_handle) noexcept {
    out_pipe_name.clear(); out_canonical_sid.clear(); out_pipe_handle = nullptr;
#ifdef _WIN32
    std::wstring owner_sid, sddl; LocalMem owner_psid, sd;
    if (!TeachingRestrictedEndpoint::BuildPipeName(cfg.instance_suffix, out_pipe_name) || !ResolveProcessOwnerSid(owner_sid, owner_psid) ||
        !BuildVerifiedSd(owner_sid, cfg.teaching_user_sid, true, sddl, sd)) return (out_pipe_name.clear(), false);
    SECURITY_ATTRIBUTES sa{sizeof(SECURITY_ATTRIBUTES), sd.p, FALSE}; const DWORD buf_sz = static_cast<DWORD>(IpcDispatcher::kMaxMessageBytes + 4u);
    HANDLE pipe = ::CreateNamedPipeW(out_pipe_name.c_str(), PIPE_ACCESS_DUPLEX | FILE_FLAG_FIRST_PIPE_INSTANCE | FILE_FLAG_OVERLAPPED,
        PIPE_TYPE_BYTE | PIPE_READMODE_BYTE | PIPE_WAIT | PIPE_REJECT_REMOTE_CLIENTS, 1u, buf_sz, buf_sz, cfg.frame_timeout_ms, &sa);
    if (pipe == INVALID_HANDLE_VALUE) { out_pipe_name.clear(); return false; }
    try { out_canonical_sid = cfg.teaching_user_sid; } catch (...) { ::CloseHandle(pipe); out_pipe_name.clear(); return false; }
    out_pipe_handle = pipe; return true;
#else
    (void)cfg; return false;
#endif
}
bool AuthenticatePipePeerAfterRead(void* pipe_handle, std::wstring_view expected_sid, uint32_t expected_win_session, bool has_bound,
    uint64_t bound_luid, uint32_t bound_pid, uint32_t bound_win_session, uint64_t& out_luid, uint32_t& out_pid, uint32_t& out_win_session) noexcept {
    out_luid = 0ULL; out_pid = 0u; out_win_session = 0u;
#ifdef _WIN32
    HANDLE pipe = static_cast<HANDLE>(pipe_handle), existing = nullptr, tok_raw = nullptr; LocalMem expected_psid;
    if (!pipe || pipe == INVALID_HANDLE_VALUE || !TeachingRestrictedEndpoint::IsValidTeachingSidSyntax(expected_sid) || !ParseAndRoundTripSid(expected_sid, expected_psid)) return false;
    if (::OpenThreadToken(::GetCurrentThread(), TOKEN_QUERY, TRUE, &existing) != FALSE) { ::CloseHandle(existing); return false; }
    if (::GetLastError() != ERROR_NO_TOKEN || ::ImpersonateNamedPipeClient(pipe) == FALSE) return false;
    BOOL open_ok = FALSE; { RevertGuard g{true}; open_ok = ::OpenThreadToken(::GetCurrentThread(), TOKEN_QUERY, TRUE, &tok_raw); g.Revert(); }
    WinHandle tok(open_ok != FALSE ? tok_raw : nullptr); if (!open_ok || !tok.h) return false;
    SECURITY_IMPERSONATION_LEVEL imp = SecurityAnonymous; TOKEN_STATISTICS stats{}; DWORD token_sess = 0u, cb = 0u;
    if (!::GetTokenInformation(tok.h, TokenImpersonationLevel, &imp, sizeof(imp), &cb) || cb != sizeof(imp) ||
        !::GetTokenInformation(tok.h, TokenStatistics, &stats, sizeof(stats), &cb) || cb != sizeof(stats) || stats.TokenType != TokenImpersonation ||
        !::GetTokenInformation(tok.h, TokenSessionId, &token_sess, sizeof(token_sess), &cb) || cb != sizeof(token_sess)) return false;
    alignas(TOKEN_USER) unsigned char ubuf[sizeof(TOKEN_USER) + SECURITY_MAX_SID_SIZE]{};
    const bool got_u = ::GetTokenInformation(tok.h, TokenUser, ubuf, static_cast<DWORD>(sizeof(ubuf)), &cb) != FALSE && cb >= sizeof(TOKEN_USER);
    const auto* tu = reinterpret_cast<const TOKEN_USER*>(ubuf); std::wstring actual_sid;
    const bool sid_ok = got_u && tu->User.Sid && ::IsValidSid(tu->User.Sid) && ::EqualSid(tu->User.Sid, expected_psid.p) != FALSE && SidToString(tu->User.Sid, actual_sid);
    ZeroBytes(ubuf, sizeof(ubuf)); ULONG pid = 0u, pipe_sess = 0u;
    if (!sid_ok || !::GetNamedPipeClientProcessId(pipe, &pid) || !::GetNamedPipeClientSessionId(pipe, &pipe_sess)) return false;
    const uint64_t luid = (static_cast<uint64_t>(static_cast<uint32_t>(stats.AuthenticationId.HighPart)) << 32u) | static_cast<uint64_t>(stats.AuthenticationId.LowPart);
    const TeachingPeerAuthCheckInput in{expected_sid, actual_sid, expected_win_session, static_cast<uint32_t>(pipe_sess), static_cast<uint32_t>(token_sess),
        static_cast<uint32_t>(pid), static_cast<uint32_t>(imp), luid, has_bound, bound_luid, bound_pid, bound_win_session};
    if (!TeachingRestrictedEndpoint::VerifyPeerAuthPolicy(in)) return false;
    out_luid = luid; out_pid = static_cast<uint32_t>(pid); out_win_session = static_cast<uint32_t>(pipe_sess); return true;
#else
    (void)pipe_handle; (void)expected_sid; (void)expected_win_session; (void)has_bound; (void)bound_luid; (void)bound_pid; (void)bound_win_session; return false;
#endif
}
}  // namespace detail
}  // namespace robotcontroller::ipc

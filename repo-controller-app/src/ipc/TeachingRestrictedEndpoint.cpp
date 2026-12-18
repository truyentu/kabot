// Non-RT restricted local teaching Named Pipe state machine & framing (AI-TEACH-01-SH02, R3).
#include "robotcontroller/ipc/TeachingRestrictedEndpoint.hpp"
#include "robotcontroller/ipc/IpcEnvelope.hpp"
#ifdef _WIN32
#include "robotcontroller/ipc/RoleAuthStore.hpp"
#include <algorithm>
#include <chrono>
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
#endif
namespace robotcontroller::ipc {
namespace detail {
bool OpenRestrictedTeachingPipe(const TeachingEndpointConfig& cfg, std::wstring& out_pipe_name, std::wstring& out_canonical_sid, void*& out_pipe_handle) noexcept;
bool AuthenticatePipePeerAfterRead(void* pipe_handle, std::wstring_view expected_sid, uint32_t expected_win_session, bool has_bound,
    uint64_t bound_luid, uint32_t bound_pid, uint32_t bound_win_session, uint64_t& out_luid, uint32_t& out_pid, uint32_t& out_win_session) noexcept;
}  // namespace detail
namespace {
static_assert(IpcDispatcher::kMaxMessageBytes == 65536u);
constexpr uint64_t MsToNs(uint32_t ms) noexcept { return static_cast<uint64_t>(ms) * 1000000ULL; }
constexpr uint64_t SatAddNs(uint64_t a, uint64_t b) noexcept { return (a > (~0ULL) - b) ? (~0ULL) : (a + b); }
#ifdef _WIN32
uint64_t NowNs() noexcept { return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count()); }
struct SrwGuard { SRWLOCK& lk; explicit SrwGuard(SRWLOCK& lock) noexcept : lk(lock) { ::AcquireSRWLockExclusive(&lk); }
    ~SrwGuard() noexcept { ::ReleaseSRWLockExclusive(&lk); } SrwGuard(const SrwGuard&) = delete; SrwGuard& operator=(const SrwGuard&) = delete; };
#else
bool IsValidUtf8Rfc3629(std::string_view s) noexcept {
    for (std::size_t i = 0u; i < s.size();) {
        const uint8_t b0 = static_cast<uint8_t>(s[i]); if (b0 < 0x80u) { ++i; continue; }
        const std::size_t len = (b0 >= 0xC2u && b0 <= 0xDFu) ? 2u : (b0 >= 0xE0u && b0 <= 0xEFu) ? 3u : (b0 >= 0xF0u && b0 <= 0xF4u) ? 4u : 0u;
        if (len == 0u || len > s.size() - i) return false;
        const uint8_t b1 = static_cast<uint8_t>(s[i + 1u]);
        for (std::size_t k = 1u; k < len; ++k) if ((static_cast<uint8_t>(s[i + k]) & 0xC0u) != 0x80u) return false;
        if ((b0 == 0xE0u && b1 < 0xA0u) || (b0 == 0xEDu && b1 >= 0xA0u) || (b0 == 0xF0u && b1 < 0x90u) || (b0 == 0xF4u && b1 > 0x8Fu)) return false;
        i += len;
    }
    return true;
}
#endif
}  // namespace
TeachingPeerIdentity::TeachingPeerIdentity(std::wstring_view sid, std::string_view session, uint32_t pid, uint32_t win_session) noexcept : principal_sid(sid), session_id(session), process_id(pid), windows_session_id(win_session) {}
void TeachingSessionFsm::ResetSession() noexcept { peer_verified = false; rx_prefix_done = req_done = req_target = tx_prefix_done = resp_done = resp_target = 0u; frame_deadline_ns = idle_deadline_ns = 0ULL; }
bool TeachingSessionFsm::IsExpired(uint64_t now_ns) const noexcept {
    if (phase == Phase::READ_PREFIX && rx_prefix_done == 0u) return now_ns > idle_deadline_ns;
    return ((phase == Phase::READ_PREFIX && rx_prefix_done > 0u) || phase == Phase::READ_BODY || phase == Phase::WRITE_PREFIX || phase == Phase::WRITE_BODY) && (now_ns > frame_deadline_ns);
}
bool TeachingSessionFsm::CanDispatchRequest(uint64_t now_ns, bool payload_valid) const noexcept { return peer_verified && phase == Phase::READ_BODY && req_done == req_target && req_target > 0u && req_target <= IpcDispatcher::kMaxMessageBytes && payload_valid && !IsExpired(now_ns); }
bool TeachingSessionFsm::HasStopArrived(uint64_t observed_stop_gen) const noexcept { return observed_stop_gen != start_stop_gen; }
TeachingPollResult TeachingSessionFsm::OnStopPoll(uint64_t now_ns, bool cancel_ok, bool io_done) noexcept {
    const bool was_fault = (phase == Phase::FAULT);
    if (!stop_deadline_set) { drain_deadline_ns = SatAddNs(now_ns, MsToNs(frame_timeout_ms < 1000u ? frame_timeout_ms : 1000u)); stop_deadline_set = true; }
    if (!was_fault) phase = Phase::STOPPING;
    if (!io_pending || io_done) { io_pending = cancel_issued = false; phase = Phase::IDLE; return TeachingPollResult::STOPPED; }
    if (cancel_ok) cancel_issued = true;
    return (was_fault || now_ns > drain_deadline_ns) ? (phase = Phase::FAULT, TeachingPollResult::FAULT) : TeachingPollResult::STOPPING;
}
TeachingPollResult TeachingSessionFsm::OnIoCompleted(uint64_t now_ns, bool io_ok, std::size_t n, bool peer_ok, uint32_t decoded_len) noexcept {
    if (!io_ok) return TeachingPollResult::REJECTED;
    if (phase == Phase::CONNECTING) { phase = Phase::READ_PREFIX; idle_deadline_ns = SatAddNs(now_ns, MsToNs(idle_timeout_ms)); return TeachingPollResult::PROGRESS; }
    if (IsExpired(now_ns) || n == 0u) return TeachingPollResult::REJECTED;
    if (phase == Phase::READ_PREFIX) {
        if (n > 4u - rx_prefix_done || !peer_ok) return TeachingPollResult::REJECTED;
        if (rx_prefix_done == 0u) frame_deadline_ns = SatAddNs(now_ns, MsToNs(frame_timeout_ms));
        peer_verified = true; if ((rx_prefix_done += n) < 4u) return TeachingPollResult::PROGRESS;
        if (decoded_len == 0u || decoded_len > IpcDispatcher::kMaxMessageBytes) return TeachingPollResult::REJECTED;
        req_target = decoded_len; req_done = 0u; phase = Phase::READ_BODY; return TeachingPollResult::PROGRESS;
    }
    if (phase == Phase::READ_BODY) return (n > req_target - req_done || !peer_ok) ? TeachingPollResult::REJECTED : ((req_done += n), TeachingPollResult::PROGRESS);
    if (phase == Phase::WRITE_PREFIX) { if (n > 4u - tx_prefix_done) return TeachingPollResult::REJECTED; if ((tx_prefix_done += n) == 4u) phase = Phase::WRITE_BODY; return TeachingPollResult::PROGRESS; }
    if (phase == Phase::WRITE_BODY) {
        if (n > resp_target - resp_done) return TeachingPollResult::REJECTED;
        if ((resp_done += n) < resp_target) return TeachingPollResult::PROGRESS;
        rx_prefix_done = req_done = req_target = tx_prefix_done = resp_done = resp_target = 0u;
        idle_deadline_ns = SatAddNs(now_ns, MsToNs(idle_timeout_ms)); phase = Phase::READ_PREFIX; return TeachingPollResult::REPLIED;
    }
    return TeachingPollResult::FAULT;
}
struct TeachingRestrictedEndpoint::Impl {
    TeachingSessionFsm fsm{}; Handler handler; std::wstring pipe_name, expected_sid; uint32_t expected_win_session = 0u; bool in_handler = false;
#ifdef _WIN32
    using Phase = TeachingSessionFsm::Phase;
    HANDLE pipe = INVALID_HANDLE_VALUE, io_event = nullptr; OVERLAPPED ov{};
    std::array<uint8_t, 4> rx_prefix{}, tx_prefix{}; std::string req_buf, resp_buf, session_id;
    uint64_t bound_luid = 0ULL; uint32_t bound_pid = 0u, bound_win_session = 0u; Impl* next_orphan = nullptr;
    inline static SRWLOCK reclaim_lock_ = SRWLOCK_INIT; inline static Impl* reclaim_head_ = nullptr;
    void WipeSessionBuffers() noexcept {
        RoleAuthStore::WipeString(req_buf); RoleAuthStore::WipeString(resp_buf); RoleAuthStore::WipeString(session_id);
        rx_prefix.fill(0u); tx_prefix.fill(0u); fsm.ResetSession(); bound_luid = 0ULL; bound_pid = bound_win_session = 0u;
    }
    bool DisconnectPipeChecked() noexcept { return pipe == INVALID_HANDLE_VALUE || ::DisconnectNamedPipe(pipe) != FALSE || ::GetLastError() == ERROR_PIPE_NOT_CONNECTED; }
    void CloseHandlesWhenIdle() noexcept {
        WipeSessionBuffers();
        if (pipe != INVALID_HANDLE_VALUE) { (void)DisconnectPipeChecked(); ::CloseHandle(pipe); pipe = INVALID_HANDLE_VALUE; }
        if (io_event) { ::CloseHandle(io_event); io_event = nullptr; }
        fsm.phase = Phase::IDLE; fsm.cancel_issued = fsm.stop_deadline_set = false;
    }
    bool PrepOverlapped() noexcept { ov = OVERLAPPED{}; if (!io_event || ::ResetEvent(io_event) == FALSE) return false; ov.hEvent = io_event; fsm.cancel_issued = false; return true; }
    bool PollPendingIo(bool& done, bool& ok, DWORD& xfer) noexcept {
        done = ok = false; xfer = 0u; if (!fsm.io_pending) { done = ok = true; return true; }
        const DWORD wr = ::WaitForSingleObject(io_event, 0u); if (wr == WAIT_TIMEOUT) return true;
        if (wr != WAIT_OBJECT_0) { fsm.phase = Phase::FAULT; return false; }
        done = true; fsm.io_pending = fsm.cancel_issued = false; ok = (::GetOverlappedResult(pipe, &ov, &xfer, FALSE) != FALSE); return true;
    }
    bool IssueCancel(bool force) noexcept {
        if (!fsm.io_pending || (!force && fsm.cancel_issued) || pipe == INVALID_HANDLE_VALUE) return false;
        const bool ok = (::CancelIoEx(pipe, &ov) != FALSE); if (ok) fsm.cancel_issued = true; return ok;
    }
    bool ArmConnect() noexcept {
        WipeSessionBuffers();
        for (int attempt = 0; attempt < 4; ++attempt) {
            if (!PrepOverlapped()) { fsm.phase = Phase::FAULT; return false; }
            const BOOL ok = ::ConnectNamedPipe(pipe, &ov); const DWORD err = ok ? ERROR_SUCCESS : ::GetLastError();
            if (ok || err == ERROR_PIPE_CONNECTED) { fsm.phase = Phase::READ_PREFIX; fsm.idle_deadline_ns = SatAddNs(NowNs(), MsToNs(fsm.idle_timeout_ms)); return true; }
            if (err == ERROR_IO_PENDING) { fsm.io_pending = true; fsm.phase = Phase::CONNECTING; return true; }
            if (err == ERROR_NO_DATA) { if (!DisconnectPipeChecked()) { fsm.phase = Phase::FAULT; return false; } continue; }
            fsm.phase = Phase::FAULT; return false;
        }
        fsm.phase = Phase::REARM_CONNECT; return true;
    }
    TeachingPollResult RejectAndReconnect() noexcept { WipeSessionBuffers(); return !DisconnectPipeChecked() ? (fsm.phase = Phase::FAULT, TeachingPollResult::FAULT) : (ArmConnect() ? TeachingPollResult::REJECTED : TeachingPollResult::FAULT); }
    bool AuthenticatePeerFragment() noexcept {
        uint64_t luid = 0ULL; uint32_t pid = 0u, ws = 0u;
        if (!detail::AuthenticatePipePeerAfterRead(pipe, expected_sid, expected_win_session, fsm.peer_verified, bound_luid, bound_pid, bound_win_session, luid, pid, ws)) return false;
        if (!fsm.peer_verified) { bound_luid = luid; bound_pid = pid; bound_win_session = ws; } return true;
    }
    template <class InvokeFn> TeachingPollResult ConsumeIoCompletion(bool ok, DWORD xfer, const InvokeFn& invoke_peer) noexcept {
        const auto prev = fsm.phase; const std::size_t n = static_cast<std::size_t>(xfer); const uint64_t now = NowNs();
        if (ok && prev != Phase::CONNECTING && fsm.IsExpired(now)) return RejectAndReconnect();
        const uint32_t dec = (ok && prev == Phase::READ_PREFIX && n == 4u - fsm.rx_prefix_done) ? TeachingRestrictedEndpoint::DecodeLength(rx_prefix) : 0u;
        if (ok && prev == Phase::READ_PREFIX && (n > 4u - fsm.rx_prefix_done || (n == 4u - fsm.rx_prefix_done && dec == 0u))) return RejectAndReconnect();
        const bool peer_ok = !(ok && n > 0u && (prev == Phase::READ_PREFIX || prev == Phase::READ_BODY)) || AuthenticatePeerFragment();
        const auto res = fsm.OnIoCompleted(now, ok, n, peer_ok, dec);
        if (res == TeachingPollResult::REJECTED) return RejectAndReconnect();
        if (res == TeachingPollResult::FAULT) return TeachingPollResult::FAULT;
        if (prev == Phase::CONNECTING) return TeachingPollResult::PROGRESS;
        if (prev == Phase::READ_PREFIX && fsm.phase == Phase::READ_BODY) {
            if (session_id.empty() && !ControlAuthorityManager::GenerateCsprngTokenHex32(session_id)) return RejectAndReconnect();
            RoleAuthStore::WipeString(req_buf); try { req_buf.assign(fsm.req_target, '\0'); } catch (...) { return RejectAndReconnect(); }
            return TeachingPollResult::PROGRESS;
        }
        if (prev == Phase::READ_BODY && fsm.req_done == fsm.req_target) {
            const bool req_ok = TeachingRestrictedEndpoint::ValidPayload(req_buf);
            if (!fsm.CanDispatchRequest(NowNs(), req_ok)) return RejectAndReconnect();
            RoleAuthStore::WipeString(resp_buf); bool h_ok = false;
            { struct G { bool& f; ~G() noexcept { f = false; } } g{in_handler}; in_handler = true;
              h_ok = invoke_peer(expected_sid, session_id, bound_pid, bound_win_session, req_buf, resp_buf); }
            RoleAuthStore::WipeString(req_buf); rx_prefix.fill(0u);
            if (!h_ok || !TeachingRestrictedEndpoint::ValidPayload(resp_buf) || fsm.IsExpired(NowNs())) { RoleAuthStore::WipeString(resp_buf); return RejectAndReconnect(); }
            const uint32_t rl = static_cast<uint32_t>(resp_buf.size());
            tx_prefix = {static_cast<uint8_t>(rl & 0xFFu), static_cast<uint8_t>((rl >> 8u) & 0xFFu), static_cast<uint8_t>((rl >> 16u) & 0xFFu), static_cast<uint8_t>((rl >> 24u) & 0xFFu)};
            fsm.resp_target = resp_buf.size(); fsm.tx_prefix_done = fsm.resp_done = 0u; fsm.frame_deadline_ns = SatAddNs(NowNs(), MsToNs(fsm.frame_timeout_ms));
            fsm.phase = Phase::WRITE_PREFIX; return TeachingPollResult::PROGRESS;
        }
        if (res == TeachingPollResult::REPLIED) { RoleAuthStore::WipeString(resp_buf); tx_prefix.fill(0u); }
        return res;
    }
    template <class InvokeFn> TeachingPollResult StepStateMachine(const InvokeFn& invoke_peer) noexcept {
        const uint64_t now = NowNs(); bool done = false, ok = false; DWORD xfer = 0u;
        if (fsm.phase == Phase::REARM_CONNECT) return ArmConnect() ? TeachingPollResult::PROGRESS : TeachingPollResult::FAULT;
        if (fsm.phase == Phase::DRAIN_RESET) {
            (void)IssueCancel(false);
            if (!PollPendingIo(done, ok, xfer)) return TeachingPollResult::FAULT;
            return done ? RejectAndReconnect() : ((now > fsm.drain_deadline_ns) ? (fsm.phase = Phase::FAULT, TeachingPollResult::FAULT) : TeachingPollResult::PROGRESS);
        }
        if (fsm.io_pending) {
            if (!PollPendingIo(done, ok, xfer)) return TeachingPollResult::FAULT;
            if (!done) {
                if (!fsm.IsExpired(now)) return TeachingPollResult::IDLE;
                (void)IssueCancel(false); fsm.phase = Phase::DRAIN_RESET; fsm.drain_deadline_ns = SatAddNs(now, MsToNs(std::min(fsm.frame_timeout_ms, 1000u))); return TeachingPollResult::PROGRESS;
            }
            return ConsumeIoCompletion(ok, xfer, invoke_peer);
        }
        if (fsm.IsExpired(now)) return RejectAndReconnect();
        void* buf = nullptr; DWORD len = 0u; const bool is_write = (fsm.phase == Phase::WRITE_PREFIX || fsm.phase == Phase::WRITE_BODY);
        if (fsm.phase == Phase::READ_PREFIX) { buf = rx_prefix.data() + fsm.rx_prefix_done; len = static_cast<DWORD>(4u - fsm.rx_prefix_done); }
        else if (fsm.phase == Phase::READ_BODY) { buf = req_buf.data() + fsm.req_done; len = static_cast<DWORD>(fsm.req_target - fsm.req_done); }
        else if (fsm.phase == Phase::WRITE_PREFIX) { buf = tx_prefix.data() + fsm.tx_prefix_done; len = static_cast<DWORD>(4u - fsm.tx_prefix_done); }
        else if (fsm.phase == Phase::WRITE_BODY) { buf = resp_buf.data() + fsm.resp_done; len = static_cast<DWORD>(fsm.resp_target - fsm.resp_done); }
        else { return TeachingPollResult::FAULT; }
        if (!PrepOverlapped()) { fsm.phase = Phase::FAULT; return TeachingPollResult::FAULT; }
        const BOOL io_ok = is_write ? ::WriteFile(pipe, buf, len, nullptr, &ov) : ::ReadFile(pipe, buf, len, nullptr, &ov);
        if (io_ok != FALSE) { const bool got = (::GetOverlappedResult(pipe, &ov, &xfer, FALSE) != FALSE); return ConsumeIoCompletion(got, xfer, invoke_peer); }
        return (::GetLastError() == ERROR_IO_PENDING) ? ((fsm.io_pending = true), TeachingPollResult::IDLE) : RejectAndReconnect();
    }
    bool DrainAndClose(uint32_t grace_ms) noexcept {
        const uint64_t deadline = SatAddNs(NowNs(), MsToNs(grace_ms));
        while (fsm.io_pending) {
            (void)IssueCancel(true); const uint64_t now = NowNs();
            const DWORD w = (now >= deadline) ? 0u : static_cast<DWORD>(std::min<uint64_t>(((deadline - now) + 999999ULL) / 1000000ULL, 100ULL));
            const DWORD wr = ::WaitForSingleObject(io_event, w);
            if (wr == WAIT_OBJECT_0) { DWORD xfer = 0u; ::GetOverlappedResult(pipe, &ov, &xfer, FALSE); fsm.io_pending = fsm.cancel_issued = false; break; }
            if (wr != WAIT_TIMEOUT || NowNs() >= deadline) { fsm.phase = Phase::FAULT; return false; }
        }
        CloseHandlesWhenIdle(); return true;
    }
    static void PushFallback(std::unique_ptr<Impl> p) noexcept {
        if (!p) { return; } SrwGuard lk(reclaim_lock_); p->next_orphan = reclaim_head_; reclaim_head_ = p.release();
    }
    static void TryReclaimFallback() noexcept {
        SrwGuard lk(reclaim_lock_);
        for (Impl** cur = &reclaim_head_; *cur;) {
            (void)(*cur)->IssueCancel(true); bool done = false, ok = false; DWORD xfer = 0u;
            if ((*cur)->PollPendingIo(done, ok, xfer) && done) { std::unique_ptr<Impl> dp(*cur); *cur = dp->next_orphan; dp->CloseHandlesWhenIdle(); }
            else { cur = &((*cur)->next_orphan); }
        }
    }
    static DWORD WINAPI ReclaimThreadProc(LPVOID arg) noexcept {
        std::unique_ptr<Impl> p(static_cast<Impl*>(arg));
        while (p && p->fsm.io_pending && p->io_event) {
            (void)p->IssueCancel(true); const DWORD wr = ::WaitForSingleObject(p->io_event, 250u);
            if (wr == WAIT_OBJECT_0) { DWORD xfer = 0u; if (p->pipe != INVALID_HANDLE_VALUE) ::GetOverlappedResult(p->pipe, &p->ov, &xfer, FALSE);
                p->fsm.io_pending = p->fsm.cancel_issued = false; p->CloseHandlesWhenIdle(); return 0u; }
            if (wr == WAIT_FAILED) { PushFallback(std::move(p)); return 0u; }
        }
        if (p && p->fsm.io_pending) { PushFallback(std::move(p)); return 0u; }
        if (p) { p->CloseHandlesWhenIdle(); } return 0u;
    }
    static void ReclaimPending(std::unique_ptr<Impl> orphaned) noexcept {
        if (!orphaned) { return; } orphaned->handler = nullptr; (void)orphaned->IssueCancel(true);
        HANDLE th = ::CreateThread(nullptr, 0u, &ReclaimThreadProc, orphaned.get(), 0u, nullptr);
        if (th != nullptr) { (void)orphaned.release(); ::CloseHandle(th); } else { PushFallback(std::move(orphaned)); }
    }
#endif
};
TeachingRestrictedEndpoint::TeachingRestrictedEndpoint() noexcept = default;
TeachingRestrictedEndpoint::~TeachingRestrictedEndpoint() noexcept {
    if (!Stop() && impl_) {
#ifdef _WIN32
        if (impl_->fsm.io_pending && !impl_->DrainAndClose(5000u)) { Impl::ReclaimPending(std::move(impl_)); return; }
#endif
        impl_.reset();
    }
}
uint32_t TeachingRestrictedEndpoint::DecodeLength(const std::array<uint8_t, 4>& p) noexcept {
    const uint32_t len = static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8u) | (static_cast<uint32_t>(p[2]) << 16u) | (static_cast<uint32_t>(p[3]) << 24u);
    return (len >= 1u && len <= IpcDispatcher::kMaxMessageBytes) ? len : 0u;
}
bool TeachingRestrictedEndpoint::ValidPayload(std::string_view bytes) noexcept {
    if (bytes.empty() || bytes.size() > IpcDispatcher::kMaxMessageBytes || bytes.find('\0') != std::string_view::npos) return false;
#ifdef _WIN32
    return ::MultiByteToWideChar(CP_UTF8, MB_ERR_INVALID_CHARS, bytes.data(), static_cast<int>(bytes.size()), nullptr, 0) > 0;
#else
    return IsValidUtf8Rfc3629(bytes);
#endif
}
bool TeachingRestrictedEndpoint::Start(const TeachingEndpointConfig& config, Handler handler) noexcept {
    const uint64_t gen0 = stop_gen_.load(std::memory_order_acquire);
    if (impl_ || !handler || config.frame_timeout_ms < kMinFrameTimeoutMs || config.frame_timeout_ms > kMaxFrameTimeoutMs ||
        config.idle_timeout_ms < config.frame_timeout_ms || config.idle_timeout_ms > kMaxIdleTimeoutMs) return false;
#ifdef _WIN32
    Impl::TryReclaimFallback();
    if (stop_gen_.load(std::memory_order_acquire) != gen0) return false;
    std::unique_ptr<Impl> next; try { next = std::make_unique<Impl>(); } catch (...) { return false; }
    next->fsm.start_stop_gen = gen0;
    void* raw_pipe = nullptr; if (!detail::OpenRestrictedTeachingPipe(config, next->pipe_name, next->expected_sid, raw_pipe)) return false;
    next->pipe = static_cast<HANDLE>(raw_pipe); next->io_event = ::CreateEventW(nullptr, TRUE, FALSE, nullptr);
    if (!next->io_event) { next->CloseHandlesWhenIdle(); return false; }
    next->handler = std::move(handler); next->expected_win_session = config.expected_windows_session_id;
    next->fsm.frame_timeout_ms = config.frame_timeout_ms; next->fsm.idle_timeout_ms = config.idle_timeout_ms;
    if (next->fsm.HasStopArrived(stop_gen_.load(std::memory_order_acquire)) || !next->ArmConnect() || next->fsm.HasStopArrived(stop_gen_.load(std::memory_order_acquire))) {
        if (!next->DrainAndClose(std::min(config.frame_timeout_ms, 1000u))) { Impl::ReclaimPending(std::move(next)); } return false;
    }
    impl_ = std::move(next); return true;
#else
    (void)config; (void)gen0; return false;
#endif
}
TeachingPollResult TeachingRestrictedEndpoint::PollOnce() noexcept {
    if (!impl_ || impl_->in_handler) return impl_ ? TeachingPollResult::FAULT : TeachingPollResult::STOPPED;
#ifdef _WIN32
    if (impl_->fsm.HasStopArrived(stop_gen_.load(std::memory_order_acquire))) {
        const bool cancel_ok = impl_->IssueCancel(false); bool done = false, ok = false; DWORD xfer = 0u;
        if (!impl_->PollPendingIo(done, ok, xfer)) return TeachingPollResult::FAULT;
        const auto res = impl_->fsm.OnStopPoll(NowNs(), cancel_ok, done);
        if (res == TeachingPollResult::STOPPED) { impl_->CloseHandlesWhenIdle(); impl_.reset(); }
        return res;
    }
    if (impl_->fsm.phase == TeachingSessionFsm::Phase::FAULT) return TeachingPollResult::FAULT;
    auto invoke = [&](std::wstring_view sid, std::string_view sess, uint32_t pid, uint32_t ws, std::string_view req, std::string& resp) noexcept -> bool {
        const TeachingPeerIdentity peer(sid, sess, pid, ws); try { return impl_->handler(peer, req, resp); } catch (...) { return false; }
    };
    return impl_->StepStateMachine(invoke);
#else
    return TeachingPollResult::STOPPED;
#endif
}
void TeachingRestrictedEndpoint::RequestStop() noexcept { stop_gen_.fetch_add(1ULL, std::memory_order_acq_rel); }
bool TeachingRestrictedEndpoint::Stop() noexcept {
    stop_gen_.fetch_add(1ULL, std::memory_order_acq_rel);
#ifdef _WIN32
    Impl::TryReclaimFallback();
#endif
    if (!impl_ || impl_->in_handler) return !impl_;
#ifdef _WIN32
    if (!impl_->DrainAndClose(std::min(impl_->fsm.frame_timeout_ms, 1000u))) return false;
#endif
    impl_.reset(); return true;
}
bool TeachingRestrictedEndpoint::IsRunning() const noexcept { return impl_ && impl_->fsm.phase != TeachingSessionFsm::Phase::IDLE && impl_->fsm.phase != TeachingSessionFsm::Phase::FAULT; }
}  // namespace robotcontroller::ipc

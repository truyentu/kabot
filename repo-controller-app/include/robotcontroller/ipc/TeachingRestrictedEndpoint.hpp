// Non-RT restricted local teaching IPC endpoint & kernel peer identity (AI-TEACH-01-SH02, R3).
#pragma once
#include "robotcontroller/ipc/ControlAuthorityManager.hpp"
#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <string_view>
namespace robotcontroller::ipc {
struct TeachingEndpointConfig {
    std::wstring teaching_user_sid{}, instance_suffix{};
    uint32_t expected_windows_session_id = 0u, frame_timeout_ms = 2000u, idle_timeout_ms = 10000u;
};
struct TeachingPeerAuthCheckInput {
    std::wstring_view expected_sid{}, actual_sid{};
    uint32_t expected_windows_session_id = 0u, pipe_windows_session_id = 0u, token_windows_session_id = 0u, client_process_id = 0u, impersonation_level = 0u;
    uint64_t auth_luid = 0ULL;
    bool has_bound_session = false;
    uint64_t bound_auth_luid = 0ULL;
    uint32_t bound_process_id = 0u, bound_windows_session_id = 0u;
};
class TeachingPeerIdentity;
enum class TeachingPollResult : uint8_t {
    IDLE = 0, PROGRESS = 1, REPLIED = 2, REJECTED = 3, STOPPING = 4, STOPPED = 5, FAULT = 6
};
struct TeachingSessionFsm {
    enum class Phase : uint8_t { IDLE, CONNECTING, REARM_CONNECT, READ_PREFIX, READ_BODY, WRITE_PREFIX, WRITE_BODY, DRAIN_RESET, STOPPING, FAULT };
    Phase phase = Phase::IDLE;
    bool io_pending = false, cancel_issued = false, peer_verified = false, stop_deadline_set = false;
    std::size_t rx_prefix_done = 0u, req_done = 0u, req_target = 0u, tx_prefix_done = 0u, resp_done = 0u, resp_target = 0u;
    uint64_t frame_deadline_ns = 0ULL, idle_deadline_ns = 0ULL, drain_deadline_ns = 0ULL, start_stop_gen = 0ULL;
    uint32_t frame_timeout_ms = 2000u, idle_timeout_ms = 10000u;
    void ResetSession() noexcept;
    bool IsExpired(uint64_t now_ns) const noexcept;
    bool CanDispatchRequest(uint64_t now_ns, bool payload_valid) const noexcept;
    bool HasStopArrived(uint64_t observed_stop_gen) const noexcept;
    TeachingPollResult OnStopPoll(uint64_t now_ns, bool cancel_ok, bool io_done) noexcept;
    TeachingPollResult OnIoCompleted(uint64_t now_ns, bool io_ok, std::size_t n, bool peer_ok, uint32_t decoded_len) noexcept;
};
// Single-owner lifecycle: Start/PollOnce/Stop/~TeachingRestrictedEndpoint on one owner thread; only RequestStop() is
// cross-thread safe. Destroying inside Handler is prohibited; Start() snapshots stop_gen_ at entry so prior stops are ignored and concurrent stops abort/latch.
class TeachingRestrictedEndpoint final {
public:
    using Handler = std::function<bool(const TeachingPeerIdentity&, std::string_view, std::string&)>;
    static constexpr const wchar_t* kDefaultPipe = LR"(\\.\pipe\GRC.Teaching.Proposal.v1)";
    static constexpr uint32_t kMinFrameTimeoutMs = 50u, kMaxFrameTimeoutMs = 60000u, kMaxIdleTimeoutMs = 300000u;
    static constexpr uint32_t kRequiredImpersonationLevel = 1u;  // Win32 SecurityIdentification
    static constexpr uint32_t kTeachingPipeAccessMask = 0x00120083u;
    TeachingRestrictedEndpoint() noexcept;
    ~TeachingRestrictedEndpoint() noexcept;
    TeachingRestrictedEndpoint(const TeachingRestrictedEndpoint&) = delete;
    TeachingRestrictedEndpoint& operator=(const TeachingRestrictedEndpoint&) = delete;
    bool Start(const TeachingEndpointConfig& config, Handler handler) noexcept;
    TeachingPollResult PollOnce() noexcept;
    void RequestStop() noexcept;
    bool Stop() noexcept;
    bool IsRunning() const noexcept;
    static uint32_t DecodeLength(const std::array<uint8_t, 4>& prefix) noexcept;
    static bool ValidPayload(std::string_view bytes) noexcept;
    static bool IsValidTeachingSidSyntax(std::wstring_view sid) noexcept;
    static bool ValidateTeachingSid(std::wstring_view sid) noexcept;
    static bool BuildPipeName(std::wstring_view instance_suffix, std::wstring& out_pipe_name) noexcept;
    // Validates SDDL structure for a supplied owner principal; Start() always derives owner from process token.
    static bool BuildAndVerifyRestrictedSddl(std::wstring_view owner_sid, std::wstring_view teaching_sid, std::wstring& out_sddl) noexcept;
    static bool VerifyPeerAuthPolicy(const TeachingPeerAuthCheckInput& in) noexcept;
private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
    std::atomic<uint64_t> stop_gen_{0ULL};
};
class TeachingPeerIdentity final {
public:
    static constexpr AuthorityClientKind client_kind = AuthorityClientKind::TEACHING_PROPOSAL_ONLY;
    const std::wstring_view principal_sid;
    const std::string_view session_id;
    const uint32_t process_id, windows_session_id;
    TeachingPeerIdentity(const TeachingPeerIdentity&) = delete; TeachingPeerIdentity& operator=(const TeachingPeerIdentity&) = delete;
    TeachingPeerIdentity(TeachingPeerIdentity&&) = delete; TeachingPeerIdentity& operator=(TeachingPeerIdentity&&) = delete;
private:
    friend TeachingPollResult TeachingRestrictedEndpoint::PollOnce() noexcept;
    TeachingPeerIdentity(std::wstring_view sid, std::string_view session, uint32_t pid, uint32_t win_session) noexcept;
};
}  // namespace robotcontroller::ipc

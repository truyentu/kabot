#pragma once
#include <atomic>
#include <cstdint>
#include <type_traits>
#include <robotcontracts/abi_vla_v1.h>

namespace simulator {

static_assert(sizeof(VlaActionWaypointV1) == 320 && alignof(VlaActionWaypointV1) == 64);
static_assert(sizeof(VlaChunkHeaderV1) == 128 && alignof(VlaChunkHeaderV1) == 64);
static_assert(sizeof(VlaChunkPacketV1) == 20608 && alignof(VlaChunkPacketV1) == 64);
static_assert(sizeof(FtWrenchFeedbackV1) == 128 && alignof(FtWrenchFeedbackV1) == 64);
static_assert(std::is_trivially_copyable_v<VlaChunkPacketV1> && std::is_standard_layout_v<VlaChunkPacketV1>);
static_assert(std::is_trivially_copyable_v<FtWrenchFeedbackV1> && std::is_standard_layout_v<FtWrenchFeedbackV1>);

enum class RingPopStatus : uint8_t { Empty = 0, Ok = 1, CorruptedIndices = 2 };

struct alignas(64) VlaShmRingBufferV1 {
    static_assert(std::atomic<uint32_t>::is_always_lock_free && sizeof(std::atomic<uint32_t>) == 4u);
    static_assert(std::atomic<uint64_t>::is_always_lock_free && sizeof(std::atomic<uint64_t>) == 8u);
    alignas(64) std::atomic<uint32_t> write_idx{0};
    uint8_t pad_w_[60]{};
    alignas(64) std::atomic<uint32_t> read_idx{0};
    uint8_t pad_r_[60]{};
    alignas(64) std::atomic<uint64_t> active_session_epoch{0};
    uint8_t pad_e_[56]{};
    alignas(64) VlaChunkPacketV1      slots[VLA_RING_SLOTS]{};

    bool TryPush(const VlaChunkPacketV1& pkt) noexcept;
    RingPopStatus TryPopLatest(VlaChunkPacketV1& out, uint32_t* dropped = nullptr) noexcept;
    uint64_t AdvanceSessionEpoch() noexcept;
    uint64_t SessionEpoch() const noexcept;
};
static_assert(sizeof(VlaShmRingBufferV1) == 82624 && alignof(VlaShmRingBufferV1) == 64);

enum class VlaRejectReason : uint8_t {
    None = 0, InvalidPolicy, CorruptedRing, InvalidHeader, InvalidReserved, CrcMismatch,
    EpochMismatch, NonMonotonicChunkId, InvalidTimestamp, ObservationTooOld, LeaseExpired,
    InvalidActionDt, InvalidHorizon, InvalidActiveJoints, InvalidCoordMode, AuthorityExceeded,
    InvalidWaypoint, NonZeroInactiveTail, NonZeroUnusedWaypoint,
    FtInvalidHeader, FtInvalidFlags, FtNonFinite, FtStaleOrFuture, FtFaultOrOverload
};
enum class VlaLeaseState : uint8_t { WaitingFirstChunk = 0, Active = 1, Stop2Hold = 2 };

struct VlaConsumerPolicy {
    uint64_t cycle_ns = 1000000ULL, max_lease_ns = 300000000ULL;
    uint64_t max_silence_ns = 250000000ULL, max_obs_age_ns = 250000000ULL;
    uint8_t active_joints = 6u, trusted_authority_cap_pct = 20u;
    bool require_crc32 = false;
};
struct VlaPollResult {
    VlaLeaseState state = VlaLeaseState::Stop2Hold;
    VlaRejectReason reject = VlaRejectReason::None;
    bool new_chunk = false;
    uint32_t dropped_chunks = 0;
    uint64_t effective_expiry_ns = 0;
};

uint32_t ComputeVlaChunkCrc32c(const VlaChunkPacketV1& pkt) noexcept;
VlaRejectReason ValidateVlaChunkPacket(const VlaChunkPacketV1& pkt, const VlaConsumerPolicy& policy,
    uint64_t active_epoch, uint64_t last_chunk_id, uint64_t now_ns, uint64_t* effective_expiry_out = nullptr) noexcept;
VlaRejectReason ValidateFtWrenchFeedback(const FtWrenchFeedbackV1& ft, uint64_t now_ns,
    uint64_t max_age_ns, bool reject_overload_fault = true) noexcept;

class VlaLeaseWatchdog {
public:
    explicit VlaLeaseWatchdog(const VlaConsumerPolicy& policy) noexcept;
    uint64_t ArmSession(VlaShmRingBufferV1& ring) noexcept;
    uint64_t TriggerSafetyStop(VlaShmRingBufferV1& ring, VlaRejectReason reason = VlaRejectReason::EpochMismatch) noexcept;
    VlaPollResult Poll(VlaShmRingBufferV1& ring, uint64_t now_ns, VlaChunkPacketV1& out_pkt) noexcept;
    uint64_t ExpectedEpoch() const noexcept { return expected_epoch_; }
    uint64_t LastChunkId() const noexcept { return last_chunk_id_; }
    bool IsStopped() const noexcept { return stop2_hold_; }
    VlaRejectReason LastReject() const noexcept { return last_reject_; }
private:
    VlaConsumerPolicy policy_{};
    uint64_t expected_epoch_ = 0, last_chunk_id_ = 0, effective_expiry_ns_ = 0, last_poll_ns_ = 0;
    bool policy_ok_ = false, armed_ = false, has_valid_chunk_ = false, has_poll_ns_ = false, stop2_hold_ = true;
    VlaRejectReason last_reject_ = VlaRejectReason::None;
    VlaChunkPacketV1 scratch_{};
};

} // namespace simulator

#include "simulator/VlaRingBuffer.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>

namespace simulator {
namespace {

constexpr uint64_t kMinCycleNs = 100000ULL;
constexpr uint64_t kMaxActionDtNs = 200000000ULL;

constexpr std::array<uint32_t, 256> MakeCrc32cTable() noexcept {
    std::array<uint32_t, 256> t{};
    for (uint32_t i = 0; i < 256u; ++i) {
        uint32_t c = i;
        for (int b = 0; b < 8; ++b) {
            c = (c & 1u) ? (0x82F63B78u ^ (c >> 1u)) : (c >> 1u);
        }
        t[i] = c;
    }
    return t;
}

constexpr std::array<uint32_t, 256> kCrc32cTable = MakeCrc32cTable();

uint32_t Crc32cUpdate(uint32_t crc, const uint8_t* data, std::size_t len) noexcept {
    for (std::size_t i = 0; i < len; ++i) {
        crc = kCrc32cTable[(crc ^ data[i]) & 0xFFu] ^ (crc >> 8u);
    }
    return crc;
}

bool AllZeroBytes(const uint8_t* ptr, std::size_t len) noexcept {
    uint8_t acc = 0u;
    for (std::size_t i = 0; i < len; ++i) acc |= ptr[i];
    return acc == 0u;
}

uint64_t SatAdd(uint64_t a, uint64_t b) noexcept {
    constexpr uint64_t kMax = std::numeric_limits<uint64_t>::max();
    return (a > kMax - b) ? kMax : (a + b);
}

bool IsPolicyValid(const VlaConsumerPolicy& p) noexcept {
    return p.cycle_ns >= kMinCycleNs && p.cycle_ns <= kMaxActionDtNs &&
           p.max_lease_ns > 0ULL && p.max_silence_ns > 0ULL && p.max_obs_age_ns > 0ULL &&
           p.active_joints >= 3u && p.active_joints <= RT_MAX_JOINTS &&
           p.trusted_authority_cap_pct <= 100u;
}

} // namespace

bool VlaShmRingBufferV1::TryPush(const VlaChunkPacketV1& pkt) noexcept {
    const uint32_t w = write_idx.load(std::memory_order_relaxed);
    const uint32_t r = read_idx.load(std::memory_order_acquire);
    if (static_cast<uint32_t>(w - r) >= VLA_RING_SLOTS) return false;
    slots[w & (VLA_RING_SLOTS - 1u)] = pkt;
    write_idx.store(w + 1u, std::memory_order_release);
    return true;
}

RingPopStatus VlaShmRingBufferV1::TryPopLatest(VlaChunkPacketV1& out, uint32_t* dropped) noexcept {
    const uint32_t r = read_idx.load(std::memory_order_relaxed);
    const uint32_t w = write_idx.load(std::memory_order_acquire);
    const uint32_t avail = static_cast<uint32_t>(w - r);
    if (avail == 0u) return RingPopStatus::Empty;
    if (avail > VLA_RING_SLOTS) return RingPopStatus::CorruptedIndices;
    out = slots[(w - 1u) & (VLA_RING_SLOTS - 1u)];
    read_idx.store(w, std::memory_order_release);
    if (dropped) *dropped = avail - 1u;
    return RingPopStatus::Ok;
}

uint64_t VlaShmRingBufferV1::AdvanceSessionEpoch() noexcept {
    return active_session_epoch.fetch_add(1u, std::memory_order_acq_rel) + 1u;
}

uint64_t VlaShmRingBufferV1::SessionEpoch() const noexcept {
    return active_session_epoch.load(std::memory_order_acquire);
}

uint32_t ComputeVlaChunkCrc32c(const VlaChunkPacketV1& pkt) noexcept {
    const auto* bytes = reinterpret_cast<const uint8_t*>(&pkt);
    static_assert(offsetof(VlaChunkPacketV1, meta) == 0u);
    constexpr std::size_t kCrcOff = offsetof(VlaChunkHeaderV1, crc32);
    constexpr std::size_t kCrcEnd = kCrcOff + sizeof(pkt.meta.crc32);
    static_assert(kCrcOff == 76u && kCrcEnd == 80u);
    uint32_t crc = 0xFFFFFFFFu;
    crc = Crc32cUpdate(crc, bytes, kCrcOff);
    crc = Crc32cUpdate(crc, bytes + kCrcEnd, sizeof(VlaChunkPacketV1) - kCrcEnd);
    return crc ^ 0xFFFFFFFFu;
}

VlaRejectReason ValidateVlaChunkPacket(const VlaChunkPacketV1& pkt, const VlaConsumerPolicy& policy,
    uint64_t active_epoch, uint64_t last_chunk_id, uint64_t now_ns, uint64_t* effective_expiry_out) noexcept {
    if (!IsPolicyValid(policy)) return VlaRejectReason::InvalidPolicy;
    const auto& m = pkt.meta;
    if (m.header.magic != VLA_MAGIC_V1 || m.header.abi_version != VLA_ABI_VERSION_V1 ||
        m.header.struct_size != sizeof(VlaChunkPacketV1)) {
        return VlaRejectReason::InvalidHeader;
    }
    if (m.header.reserved != 0u ||
        !AllZeroBytes(m.reserved_flags, sizeof(m.reserved_flags)) ||
        !AllZeroBytes(m.reserved, sizeof(m.reserved))) {
        return VlaRejectReason::InvalidReserved;
    }
    if (policy.require_crc32 && m.crc32 != ComputeVlaChunkCrc32c(pkt)) return VlaRejectReason::CrcMismatch;
    if (active_epoch == 0ULL || m.session_epoch != active_epoch) return VlaRejectReason::EpochMismatch;
    if (m.chunk_id == 0ULL || m.chunk_id <= last_chunk_id) return VlaRejectReason::NonMonotonicChunkId;
    if (m.t_obs_ns > m.t_publish_ns || m.t_publish_ns > now_ns) return VlaRejectReason::InvalidTimestamp;
    if (now_ns - m.t_obs_ns > policy.max_obs_age_ns) return VlaRejectReason::ObservationTooOld;
    const uint64_t lease_cap_pub = SatAdd(m.t_publish_ns, policy.max_lease_ns);
    const uint64_t lease_cap_rx = SatAdd(now_ns, policy.max_silence_ns);
    const uint64_t eff_expiry = std::min(m.lease_expiry_ns, std::min(lease_cap_pub, lease_cap_rx));
    if (now_ns > eff_expiry) return VlaRejectReason::LeaseExpired;
    if (static_cast<uint64_t>(m.action_dt_ns) < policy.cycle_ns ||
        static_cast<uint64_t>(m.action_dt_ns) > kMaxActionDtNs) return VlaRejectReason::InvalidActionDt;
    if (m.horizon < 1u || m.horizon > VLA_MAX_HORIZON ||
        m.execute_horizon_s < 1u || m.execute_horizon_s > m.horizon ||
        m.est_delay_d > m.horizon) return VlaRejectReason::InvalidHorizon;
    if (m.active_joints != policy.active_joints) return VlaRejectReason::InvalidActiveJoints;
    if (m.coord_mode > VLA_COORD_HYBRID_COMPLIANCE) return VlaRejectReason::InvalidCoordMode;
    if (m.authority_pct > policy.trusted_authority_cap_pct) return VlaRejectReason::AuthorityExceeded;

    for (uint16_t k = 0; k < m.horizon; ++k) {
        const auto& w = pkt.wp[k];
        if ((w.flags & ~VLA_WP_FLAGS_MASK) != 0u ||
            (w.force_axis_mask & ~VLA_FORCE_MASK_VALID) != 0u ||
            w.wrench_frame > VLA_FRAME_WORKPIECE) return VlaRejectReason::InvalidWaypoint;
        if (!AllZeroBytes(w.reserved, sizeof(w.reserved))) return VlaRejectReason::InvalidReserved;
        const bool has_vel = (w.flags & VLA_WP_HAS_VEL) != 0u;
        const bool has_acc = (w.flags & VLA_WP_HAS_ACC) != 0u;
        const bool has_wrench = (w.flags & VLA_WP_HAS_WRENCH) != 0u;
        for (int j = 0; j < RT_MAX_JOINTS; ++j) {
            if (!std::isfinite(w.q[j]) || !std::isfinite(w.qd[j]) || !std::isfinite(w.qdd[j])) {
                return VlaRejectReason::InvalidWaypoint;
            }
            if (j >= static_cast<int>(policy.active_joints)) {
                if (w.q[j] != 0.0 || w.qd[j] != 0.0 || w.qdd[j] != 0.0) {
                    return VlaRejectReason::NonZeroInactiveTail;
                }
            } else {
                if ((!has_vel && w.qd[j] != 0.0) || (!has_acc && w.qdd[j] != 0.0)) {
                    return VlaRejectReason::InvalidWaypoint;
                }
            }
        }
        for (int a = 0; a < 6; ++a) {
            if (!std::isfinite(w.wrench_d_n_nm[a])) return VlaRejectReason::InvalidWaypoint;
            if (!has_wrench && w.wrench_d_n_nm[a] != 0.0f) return VlaRejectReason::InvalidWaypoint;
        }
    }
    for (uint16_t k = m.horizon; k < VLA_MAX_HORIZON; ++k) {
        const auto* raw = reinterpret_cast<const uint8_t*>(&pkt.wp[k]);
        if (!AllZeroBytes(raw, sizeof(VlaActionWaypointV1))) {
            return VlaRejectReason::NonZeroUnusedWaypoint;
        }
    }
    if (effective_expiry_out) *effective_expiry_out = eff_expiry;
    return VlaRejectReason::None;
}

VlaRejectReason ValidateFtWrenchFeedback(const FtWrenchFeedbackV1& ft, uint64_t now_ns,
    uint64_t max_age_ns, bool reject_overload_fault) noexcept {
    if (ft.header.magic != FT_MAGIC_V1 || ft.header.abi_version != VLA_ABI_VERSION_V1 ||
        ft.header.struct_size != sizeof(FtWrenchFeedbackV1) || ft.header.reserved != 0u) {
        return VlaRejectReason::FtInvalidHeader;
    }
    if ((ft.status_flags & ~FT_STATUS_MASK) != 0u) return VlaRejectReason::FtInvalidFlags;
    if ((ft.status_flags & FT_STATUS_VALID) == 0u) {
        return ((ft.status_flags & (FT_STATUS_FAULT | FT_STATUS_OVERLOAD)) != 0u)
                   ? VlaRejectReason::FtFaultOrOverload
                   : VlaRejectReason::FtInvalidFlags;
    }
    if (reject_overload_fault && (ft.status_flags & (FT_STATUS_OVERLOAD | FT_STATUS_FAULT)) != 0u) {
        return VlaRejectReason::FtFaultOrOverload;
    }
    if (ft.ts_ns > now_ns || now_ns - ft.ts_ns > max_age_ns) {
        return VlaRejectReason::FtStaleOrFuture;
    }
    for (int i = 0; i < 6; ++i) {
        if (!std::isfinite(ft.wrench_sensor_n_nm[i]) || !std::isfinite(ft.wrench_tcp_comp_n_nm[i])) {
            return VlaRejectReason::FtNonFinite;
        }
    }
    return VlaRejectReason::None;
}

VlaLeaseWatchdog::VlaLeaseWatchdog(const VlaConsumerPolicy& policy) noexcept : policy_(policy) {
    policy_ok_ = IsPolicyValid(policy_);
    if (!policy_ok_) {
        last_reject_ = VlaRejectReason::InvalidPolicy;
        stop2_hold_ = true;
    }
}

uint64_t VlaLeaseWatchdog::ArmSession(VlaShmRingBufferV1& ring) noexcept {
    if (!policy_ok_) {
        armed_ = false;
        stop2_hold_ = true;
        last_reject_ = VlaRejectReason::InvalidPolicy;
        return 0ULL;
    }
    expected_epoch_ = ring.AdvanceSessionEpoch();
    last_chunk_id_ = 0ULL;
    effective_expiry_ns_ = 0ULL;
    last_poll_ns_ = 0ULL;
    armed_ = true;
    has_valid_chunk_ = false;
    has_poll_ns_ = false;
    stop2_hold_ = false;
    last_reject_ = VlaRejectReason::None;
    return expected_epoch_;
}

uint64_t VlaLeaseWatchdog::TriggerSafetyStop(VlaShmRingBufferV1& ring, VlaRejectReason reason) noexcept {
    expected_epoch_ = ring.AdvanceSessionEpoch();
    last_chunk_id_ = 0ULL;
    effective_expiry_ns_ = 0ULL;
    last_poll_ns_ = 0ULL;
    armed_ = false;
    has_valid_chunk_ = false;
    has_poll_ns_ = false;
    stop2_hold_ = true;
    last_reject_ = reason;
    return expected_epoch_;
}

VlaPollResult VlaLeaseWatchdog::Poll(VlaShmRingBufferV1& ring, uint64_t now_ns, VlaChunkPacketV1& out_pkt) noexcept {
    if (!policy_ok_ || !armed_ || stop2_hold_) {
        return {VlaLeaseState::Stop2Hold, last_reject_, false, 0u, 0ULL};
    }
    if (ring.SessionEpoch() != expected_epoch_) {
        (void)TriggerSafetyStop(ring, VlaRejectReason::EpochMismatch);
        return {VlaLeaseState::Stop2Hold, VlaRejectReason::EpochMismatch, false, 0u, 0ULL};
    }
    if (has_poll_ns_ && now_ns < last_poll_ns_) {
        (void)TriggerSafetyStop(ring, VlaRejectReason::InvalidTimestamp);
        return {VlaLeaseState::Stop2Hold, VlaRejectReason::InvalidTimestamp, false, 0u, 0ULL};
    }
    has_poll_ns_ = true;
    last_poll_ns_ = now_ns;
    uint32_t dropped = 0u;
    const RingPopStatus st = ring.TryPopLatest(scratch_, &dropped);
    if (st == RingPopStatus::CorruptedIndices) {
        (void)TriggerSafetyStop(ring, VlaRejectReason::CorruptedRing);
        return {VlaLeaseState::Stop2Hold, VlaRejectReason::CorruptedRing, false, 0u, 0ULL};
    }
    if (st == RingPopStatus::Ok) {
        uint64_t eff_exp = 0ULL;
        const VlaRejectReason rr = ValidateVlaChunkPacket(
            scratch_, policy_, expected_epoch_, last_chunk_id_, now_ns, &eff_exp);
        if (rr != VlaRejectReason::None) {
            (void)TriggerSafetyStop(ring, rr);
            return {VlaLeaseState::Stop2Hold, rr, false, dropped, 0ULL};
        }
        last_chunk_id_ = scratch_.meta.chunk_id;
        effective_expiry_ns_ = eff_exp;
        has_valid_chunk_ = true;
        out_pkt = scratch_;
        return {VlaLeaseState::Active, VlaRejectReason::None, true, dropped, effective_expiry_ns_};
    }
    if (!has_valid_chunk_) {
        return {VlaLeaseState::WaitingFirstChunk, VlaRejectReason::None, false, 0u, 0ULL};
    }
    if (now_ns > effective_expiry_ns_) {
        (void)TriggerSafetyStop(ring, VlaRejectReason::LeaseExpired);
        return {VlaLeaseState::Stop2Hold, VlaRejectReason::LeaseExpired, false, 0u, 0ULL};
    }
    return {VlaLeaseState::Active, VlaRejectReason::None, false, 0u, effective_expiry_ns_};
}

} // namespace simulator

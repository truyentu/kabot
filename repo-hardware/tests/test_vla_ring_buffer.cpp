#include <gtest/gtest.h>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <limits>
#include <new>
#include <thread>
#include <vector>
#include "simulator/VlaRingBuffer.hpp"

namespace {
std::atomic<bool> g_trap_alloc{false};
std::atomic<uint64_t> g_alloc_count{0};
} // namespace

void* operator new(std::size_t sz) {
    if (g_trap_alloc.load(std::memory_order_relaxed)) {
        g_alloc_count.fetch_add(1u, std::memory_order_relaxed);
    }
    if (void* p = std::malloc(sz ? sz : 1u)) return p;
    throw std::bad_alloc();
}
void operator delete(void* p) noexcept { std::free(p); }
void operator delete(void* p, std::size_t) noexcept { std::free(p); }

namespace {

simulator::VlaConsumerPolicy MakePolicy(uint8_t joints = 6u, bool crc = true) {
    simulator::VlaConsumerPolicy p{};
    p.cycle_ns = 1000000ULL;
    p.max_lease_ns = 300000000ULL;
    p.max_silence_ns = 250000000ULL;
    p.max_obs_age_ns = 250000000ULL;
    p.active_joints = joints;
    p.trusted_authority_cap_pct = 20u;
    p.require_crc32 = crc;
    return p;
}

VlaChunkPacketV1 MakeValidPacket(uint64_t epoch, uint64_t chunk_id, uint64_t t_obs,
    uint64_t t_pub, uint64_t lease_exp, uint8_t joints = 6u, uint16_t horizon = 8u) {
    VlaChunkPacketV1 pkt{};
    pkt.meta.header = {VLA_MAGIC_V1, VLA_ABI_VERSION_V1, static_cast<uint32_t>(sizeof(VlaChunkPacketV1)), 0u};
    pkt.meta.session_epoch = epoch;
    pkt.meta.chunk_id = chunk_id;
    pkt.meta.t_obs_ns = t_obs;
    pkt.meta.t_publish_ns = t_pub;
    pkt.meta.lease_expiry_ns = lease_exp;
    pkt.meta.action_dt_ns = 20000000u;
    pkt.meta.horizon = horizon;
    pkt.meta.execute_horizon_s = 4u;
    pkt.meta.est_delay_d = 2u;
    pkt.meta.active_joints = joints;
    pkt.meta.coord_mode = VLA_COORD_HYBRID_COMPLIANCE;
    pkt.meta.authority_pct = 15u;
    pkt.meta.base_rt_tick = static_cast<uint32_t>(chunk_id * 20u);
    for (uint16_t k = 0; k < horizon; ++k) {
        auto& w = pkt.wp[k];
        w.flags = VLA_WP_HAS_VEL | VLA_WP_HAS_WRENCH | VLA_WP_COMPLIANCE_EN;
        w.force_axis_mask = 0x04u;
        w.wrench_frame = VLA_FRAME_TCP;
        for (uint8_t j = 0; j < joints; ++j) {
            w.q[j] = 0.05 * static_cast<double>(j + 1u) + 0.001 * static_cast<double>(k);
            w.qd[j] = 0.1 * static_cast<double>(j + 1u);
        }
        w.wrench_d_n_nm[2] = 15.0f;
    }
    pkt.meta.crc32 = simulator::ComputeVlaChunkCrc32c(pkt);
    return pkt;
}

} // namespace

TEST(VlaRingBuffer, LayoutAndExactSize82624) {
    EXPECT_EQ(sizeof(simulator::VlaShmRingBufferV1), 82624u);
    EXPECT_EQ(alignof(simulator::VlaShmRingBufferV1), 64u);
    simulator::VlaShmRingBufferV1 ring{};
    const auto* base = reinterpret_cast<const uint8_t*>(&ring);
    EXPECT_EQ(static_cast<std::size_t>(reinterpret_cast<const uint8_t*>(&ring.write_idx) - base), 0u);
    EXPECT_EQ(static_cast<std::size_t>(reinterpret_cast<const uint8_t*>(&ring.read_idx) - base), 64u);
    EXPECT_EQ(static_cast<std::size_t>(reinterpret_cast<const uint8_t*>(&ring.active_session_epoch) - base), 128u);
    EXPECT_EQ(static_cast<std::size_t>(reinterpret_cast<const uint8_t*>(&ring.slots) - base), 192u);
}

TEST(VlaRingBuffer, SpscPushPopLatestFullGuardAndCorruptedIndices) {
    simulator::VlaShmRingBufferV1 ring{};
    VlaChunkPacketV1 out{};
    uint32_t dropped = 99u;
    EXPECT_EQ(ring.TryPopLatest(out, &dropped), simulator::RingPopStatus::Empty);

    for (uint64_t i = 1; i <= VLA_RING_SLOTS; ++i) {
        auto pkt = MakeValidPacket(1u, i, 1000u, 1010u, 200000000u);
        ASSERT_TRUE(ring.TryPush(pkt));
    }
    auto overflow_pkt = MakeValidPacket(1u, 5u, 1000u, 1010u, 200000000u);
    EXPECT_FALSE(ring.TryPush(overflow_pkt));

    ASSERT_EQ(ring.TryPopLatest(out, &dropped), simulator::RingPopStatus::Ok);
    EXPECT_EQ(out.meta.chunk_id, 4u);
    EXPECT_EQ(dropped, 3u);
    EXPECT_EQ(ring.TryPopLatest(out, &dropped), simulator::RingPopStatus::Empty);

    // Corrupted SHM indices (avail > VLA_RING_SLOTS) must never look like Empty.
    ring.write_idx.store(ring.read_idx.load() + VLA_RING_SLOTS + 5u, std::memory_order_release);
    EXPECT_EQ(ring.TryPopLatest(out, &dropped), simulator::RingPopStatus::CorruptedIndices);
}

TEST(VlaRingBuffer, Concurrent50kSpscChunksNoTornReads) {
    simulator::VlaShmRingBufferV1 ring{};
    constexpr uint64_t kChunks = 50000ULL;
    std::atomic<bool> stop_producer{false};

    std::thread producer([&]() {
        for (uint64_t id = 1; id <= kChunks && !stop_producer.load(std::memory_order_relaxed); ++id) {
            VlaChunkPacketV1 pkt{};
            pkt.meta.header = {VLA_MAGIC_V1, VLA_ABI_VERSION_V1, static_cast<uint32_t>(sizeof(VlaChunkPacketV1)), 0u};
            pkt.meta.session_epoch = 7u;
            pkt.meta.chunk_id = id;
            pkt.meta.horizon = 2u;
            pkt.meta.active_joints = 11u;
            for (int j = 0; j < RT_MAX_JOINTS; ++j) {
                pkt.wp[0].q[j] = static_cast<double>(id) + 0.01 * j;
                pkt.wp[1].q[j] = static_cast<double>(id) * 2.0 + 0.01 * j;
            }
            pkt.meta.crc32 = simulator::ComputeVlaChunkCrc32c(pkt);
            while (!ring.TryPush(pkt) && !stop_producer.load(std::memory_order_relaxed)) {
                std::this_thread::yield();
            }
        }
    });
    struct JoinGuard {
        std::atomic<bool>& stop;
        std::thread& thr;
        ~JoinGuard() { stop.store(true, std::memory_order_relaxed); if (thr.joinable()) thr.join(); }
    } guard{stop_producer, producer};

    uint64_t last_id = 0u, consumed = 0u, dropped_total = 0u;
    VlaChunkPacketV1 rx{};
    while (last_id < kChunks) {
        uint32_t dropped = 0u;
        const auto st = ring.TryPopLatest(rx, &dropped);
        ASSERT_NE(st, simulator::RingPopStatus::CorruptedIndices);
        if (st == simulator::RingPopStatus::Empty) {
            std::this_thread::yield();
            continue;
        }
        ASSERT_GT(rx.meta.chunk_id, last_id);
        ASSERT_EQ(rx.meta.crc32, simulator::ComputeVlaChunkCrc32c(rx));
        for (int j = 0; j < RT_MAX_JOINTS; ++j) {
            ASSERT_EQ(rx.wp[0].q[j], static_cast<double>(rx.meta.chunk_id) + 0.01 * j);
            ASSERT_EQ(rx.wp[1].q[j], static_cast<double>(rx.meta.chunk_id) * 2.0 + 0.01 * j);
        }
        last_id = rx.meta.chunk_id;
        ++consumed;
        dropped_total += dropped;
    }
    EXPECT_EQ(last_id, kChunks);
    EXPECT_EQ(consumed + dropped_total, kChunks);
}

TEST(VlaRingBuffer, ValidatorCoversAllFiveFailClosedGroupsAndCrcTamper) {
    const uint64_t t0 = 1000000000ULL;
    const auto pol = MakePolicy(6u, true);
    uint64_t eff = 0u;
    auto base = MakeValidPacket(1u, 1u, t0 - 20000000ULL, t0 - 5000000ULL, t0 + 100000000ULL, 6u, 8u);
    EXPECT_EQ(simulator::ValidateVlaChunkPacket(base, pol, 1u, 0u, t0, &eff), simulator::VlaRejectReason::None);
    EXPECT_EQ(eff, t0 + 100000000ULL);

    // 1. Header & reserved & CRC tamper
    {
        auto p = base; p.meta.header.magic ^= 1u;
        EXPECT_EQ(simulator::ValidateVlaChunkPacket(p, pol, 1u, 0u, t0), simulator::VlaRejectReason::InvalidHeader);
    }
    {
        auto p = base; p.meta.reserved[47] = 1u; p.meta.crc32 = simulator::ComputeVlaChunkCrc32c(p);
        EXPECT_EQ(simulator::ValidateVlaChunkPacket(p, pol, 1u, 0u, t0), simulator::VlaRejectReason::InvalidReserved);
    }
    {
        auto p = base; p.wp[0].q[0] += 1e-6; // 1-field tamper without recomputing CRC
        EXPECT_EQ(simulator::ValidateVlaChunkPacket(p, pol, 1u, 0u, t0), simulator::VlaRejectReason::CrcMismatch);
    }
    // 2. Epoch & chunk_id
    {
        auto p = base; p.meta.session_epoch = 2u; p.meta.crc32 = simulator::ComputeVlaChunkCrc32c(p);
        EXPECT_EQ(simulator::ValidateVlaChunkPacket(p, pol, 1u, 0u, t0), simulator::VlaRejectReason::EpochMismatch);
    }
    {
        EXPECT_EQ(simulator::ValidateVlaChunkPacket(base, pol, 1u, 1u, t0), simulator::VlaRejectReason::NonMonotonicChunkId);
    }
    // 3. Timestamps, obs age, Lease UINT64_MAX clamping, action_dt == 0 anti-SIGFPE
    {
        auto p = base; p.meta.t_publish_ns = t0 + 1u; p.meta.crc32 = simulator::ComputeVlaChunkCrc32c(p);
        EXPECT_EQ(simulator::ValidateVlaChunkPacket(p, pol, 1u, 0u, t0), simulator::VlaRejectReason::InvalidTimestamp);
    }
    {
        auto p = base; p.meta.t_obs_ns = t0 - pol.max_obs_age_ns - 1u; p.meta.crc32 = simulator::ComputeVlaChunkCrc32c(p);
        EXPECT_EQ(simulator::ValidateVlaChunkPacket(p, pol, 1u, 0u, t0), simulator::VlaRejectReason::ObservationTooOld);
    }
    {
        auto p = base; p.meta.lease_expiry_ns = std::numeric_limits<uint64_t>::max();
        p.meta.crc32 = simulator::ComputeVlaChunkCrc32c(p);
        uint64_t clamped = 0u;
        ASSERT_EQ(simulator::ValidateVlaChunkPacket(p, pol, 1u, 0u, t0, &clamped), simulator::VlaRejectReason::None);
        EXPECT_EQ(clamped, t0 + pol.max_silence_ns);
    }
    {
        auto p = base; p.meta.action_dt_ns = 0u; p.meta.crc32 = simulator::ComputeVlaChunkCrc32c(p);
        EXPECT_EQ(simulator::ValidateVlaChunkPacket(p, pol, 1u, 0u, t0), simulator::VlaRejectReason::InvalidActionDt);
    }
    // 4. Horizon, active_joints, coord_mode, authority_pct
    {
        auto p = base; p.meta.horizon = 0u; p.meta.crc32 = simulator::ComputeVlaChunkCrc32c(p);
        EXPECT_EQ(simulator::ValidateVlaChunkPacket(p, pol, 1u, 0u, t0), simulator::VlaRejectReason::InvalidHorizon);
    }
    {
        auto p = base; p.meta.active_joints = 7u; p.meta.crc32 = simulator::ComputeVlaChunkCrc32c(p);
        EXPECT_EQ(simulator::ValidateVlaChunkPacket(p, pol, 1u, 0u, t0), simulator::VlaRejectReason::InvalidActiveJoints);
    }
    {
        auto p = base; p.meta.coord_mode = 3u; p.meta.crc32 = simulator::ComputeVlaChunkCrc32c(p);
        EXPECT_EQ(simulator::ValidateVlaChunkPacket(p, pol, 1u, 0u, t0), simulator::VlaRejectReason::InvalidCoordMode);
    }
    {
        auto p = base; p.meta.authority_pct = 21u; p.meta.crc32 = simulator::ComputeVlaChunkCrc32c(p);
        EXPECT_EQ(simulator::ValidateVlaChunkPacket(p, pol, 1u, 0u, t0), simulator::VlaRejectReason::AuthorityExceeded);
    }
    // 5. Waypoints: NaN, inactive tail [active_joints..10], unused wp[horizon..63]
    {
        auto p = base; p.wp[0].q[0] = std::numeric_limits<double>::quiet_NaN();
        p.meta.crc32 = simulator::ComputeVlaChunkCrc32c(p);
        EXPECT_EQ(simulator::ValidateVlaChunkPacket(p, pol, 1u, 0u, t0), simulator::VlaRejectReason::InvalidWaypoint);
    }
    {
        auto p = base; p.wp[0].q[6] = 1e-4; p.meta.crc32 = simulator::ComputeVlaChunkCrc32c(p);
        EXPECT_EQ(simulator::ValidateVlaChunkPacket(p, pol, 1u, 0u, t0), simulator::VlaRejectReason::NonZeroInactiveTail);
    }
    {
        auto p = base; p.wp[8].q[0] = 1e-4; p.meta.crc32 = simulator::ComputeVlaChunkCrc32c(p);
        EXPECT_EQ(simulator::ValidateVlaChunkPacket(p, pol, 1u, 0u, t0), simulator::VlaRejectReason::NonZeroUnusedWaypoint);
    }
}

TEST(VlaRingBuffer, LeaseWatchdogExpiryEstopEpochBumpAndZeroHeap) {
    simulator::VlaShmRingBufferV1 ring{};
    const auto pol = MakePolicy(6u, true);
    simulator::VlaLeaseWatchdog wd(pol);

    const uint64_t ep1 = wd.ArmSession(ring);
    ASSERT_EQ(ep1, 1u);
    const uint64_t t0 = 5000000000ULL;

    // Hostile lease_expiry_ns = UINT64_MAX must be clamped by RT max_silence_ns (250 ms).
    auto p1 = MakeValidPacket(ep1, 1u, t0 - 10000000ULL, t0 - 2000000ULL,
        std::numeric_limits<uint64_t>::max(), 6u, 8u);
    VlaChunkPacketV1 active{};

    g_alloc_count.store(0u, std::memory_order_relaxed);
    g_trap_alloc.store(true, std::memory_order_relaxed);
    ASSERT_TRUE(ring.TryPush(p1));
    auto r1 = wd.Poll(ring, t0, active);
    auto r_coast = wd.Poll(ring, t0 + 250000000ULL, active);
    auto r_exp = wd.Poll(ring, t0 + 250000001ULL, active);
    g_trap_alloc.store(false, std::memory_order_relaxed);

    EXPECT_EQ(g_alloc_count.load(), 0u);
    EXPECT_EQ(r1.state, simulator::VlaLeaseState::Active);
    EXPECT_TRUE(r1.new_chunk);
    EXPECT_EQ(r1.effective_expiry_ns, t0 + 250000000ULL);
    EXPECT_EQ(r_coast.state, simulator::VlaLeaseState::Active);
    EXPECT_FALSE(r_coast.new_chunk);
    EXPECT_EQ(r_exp.state, simulator::VlaLeaseState::Stop2Hold);
    EXPECT_EQ(r_exp.reject, simulator::VlaRejectReason::LeaseExpired);
    EXPECT_EQ(ring.SessionEpoch(), 2u);
    EXPECT_EQ(wd.LastChunkId(), 0u);

    // Re-arming bumps to epoch 3; leftover packet from epoch 1 must be rejected and trigger Stop2Hold.
    const uint64_t ep3 = wd.ArmSession(ring);
    ASSERT_EQ(ep3, 3u);
    ASSERT_TRUE(ring.TryPush(p1)); // stale epoch 1
    auto r_stale = wd.Poll(ring, t0 + 260000000ULL, active);
    EXPECT_EQ(r_stale.state, simulator::VlaLeaseState::Stop2Hold);
    EXPECT_EQ(r_stale.reject, simulator::VlaRejectReason::EpochMismatch);
    EXPECT_EQ(ring.SessionEpoch(), 4u);

    // Re-arm to epoch 5 and accept fresh chunk_id=1 (confirming last_chunk_id was reset to 0).
    const uint64_t ep5 = wd.ArmSession(ring);
    ASSERT_EQ(ep5, 5u);
    const uint64_t t2 = t0 + 300000000ULL;
    auto p_new = MakeValidPacket(ep5, 1u, t2 - 5000000ULL, t2 - 1000000ULL, t2 + 100000000ULL, 6u, 8u);
    ASSERT_TRUE(ring.TryPush(p_new));
    auto r_ok = wd.Poll(ring, t2, active);
    EXPECT_EQ(r_ok.state, simulator::VlaLeaseState::Active);
    EXPECT_TRUE(r_ok.new_chunk);
    EXPECT_EQ(wd.LastChunkId(), 1u);
}

TEST(VlaRingBuffer, FtFeedbackValidatorChecksFlagsAgeAndFiniteness) {
    FtWrenchFeedbackV1 ft{};
    ft.header = {FT_MAGIC_V1, VLA_ABI_VERSION_V1, sizeof(FtWrenchFeedbackV1), 0u};
    ft.seq = 1u;
    ft.ts_ns = 1000000000ULL;
    ft.status_flags = FT_STATUS_VALID;
    EXPECT_EQ(simulator::ValidateFtWrenchFeedback(ft, 1002000000ULL, 5000000ULL), simulator::VlaRejectReason::None);

    auto stale = ft;
    EXPECT_EQ(simulator::ValidateFtWrenchFeedback(stale, 1006000000ULL, 5000000ULL), simulator::VlaRejectReason::FtStaleOrFuture);

    auto ovl = ft; ovl.status_flags |= FT_STATUS_OVERLOAD;
    EXPECT_EQ(simulator::ValidateFtWrenchFeedback(ovl, 1001000000ULL, 5000000ULL, true), simulator::VlaRejectReason::FtFaultOrOverload);

    auto nan_ft = ft; nan_ft.wrench_tcp_comp_n_nm[2] = std::numeric_limits<double>::quiet_NaN();
    EXPECT_EQ(simulator::ValidateFtWrenchFeedback(nan_ft, 1001000000ULL, 5000000ULL), simulator::VlaRejectReason::FtNonFinite);
}

TEST(VlaRingBuffer, WatchdogCorruptedRingBackwardClockAnd11DofUnsetFields) {
    const uint64_t t0 = 9000000000ULL;
    // 11-DOF valid packet (ADR-009 full mixed chain)
    const auto pol11 = MakePolicy(11u, true);
    auto p11 = MakeValidPacket(1u, 1u, t0 - 5000000ULL, t0 - 1000000ULL, t0 + 100000000ULL, 11u, 4u);
    EXPECT_EQ(simulator::ValidateVlaChunkPacket(p11, pol11, 1u, 0u, t0), simulator::VlaRejectReason::None);

    // Unset flags (!HAS_VEL / !HAS_ACC / !HAS_WRENCH) with non-zero fields must reject fail-closed.
    {
        auto p = p11; p.wp[0].flags &= ~VLA_WP_HAS_VEL; p.meta.crc32 = simulator::ComputeVlaChunkCrc32c(p);
        EXPECT_EQ(simulator::ValidateVlaChunkPacket(p, pol11, 1u, 0u, t0), simulator::VlaRejectReason::InvalidWaypoint);
    }
    {
        auto p = p11; p.wp[0].qdd[0] = 0.5; p.meta.crc32 = simulator::ComputeVlaChunkCrc32c(p);
        EXPECT_EQ(simulator::ValidateVlaChunkPacket(p, pol11, 1u, 0u, t0), simulator::VlaRejectReason::InvalidWaypoint);
    }
    {
        auto p = p11; p.wp[0].flags &= ~VLA_WP_HAS_WRENCH; p.meta.crc32 = simulator::ComputeVlaChunkCrc32c(p);
        EXPECT_EQ(simulator::ValidateVlaChunkPacket(p, pol11, 1u, 0u, t0), simulator::VlaRejectReason::InvalidWaypoint);
    }
    {
        auto p = p11; p.wp[0].wrench_frame = 3u; p.meta.crc32 = simulator::ComputeVlaChunkCrc32c(p);
        EXPECT_EQ(simulator::ValidateVlaChunkPacket(p, pol11, 1u, 0u, t0), simulator::VlaRejectReason::InvalidWaypoint);
    }
    {
        auto p = p11; p.meta.execute_horizon_s = 5u; p.meta.crc32 = simulator::ComputeVlaChunkCrc32c(p);
        EXPECT_EQ(simulator::ValidateVlaChunkPacket(p, pol11, 1u, 0u, t0), simulator::VlaRejectReason::InvalidHorizon);
    }

    // Watchdog detects corrupted ring indices and backward monotonic clock jump fail-closed.
    simulator::VlaShmRingBufferV1 ring{};
    simulator::VlaLeaseWatchdog wd(pol11);
    const uint64_t ep = wd.ArmSession(ring);
    ASSERT_EQ(ep, 1u);
    VlaChunkPacketV1 out{};
    ring.write_idx.store(ring.read_idx.load() + 99u, std::memory_order_release);
    auto r_corrupt = wd.Poll(ring, t0, out);
    EXPECT_EQ(r_corrupt.state, simulator::VlaLeaseState::Stop2Hold);
    EXPECT_EQ(r_corrupt.reject, simulator::VlaRejectReason::CorruptedRing);

    ring.write_idx.store(0u, std::memory_order_release);
    ring.read_idx.store(0u, std::memory_order_release);
    const uint64_t ep2 = wd.ArmSession(ring);
    ASSERT_EQ(ep2, 3u);
    auto r_wait = wd.Poll(ring, t0 + 10000000ULL, out);
    EXPECT_EQ(r_wait.state, simulator::VlaLeaseState::WaitingFirstChunk);
    auto r_back = wd.Poll(ring, t0 + 9999999ULL, out);
    EXPECT_EQ(r_back.state, simulator::VlaLeaseState::Stop2Hold);
    EXPECT_EQ(r_back.reject, simulator::VlaRejectReason::InvalidTimestamp);
}

TEST(VlaRingBuffer, WraparoundRfc3720CrcBoundaryExternalEpochOutPktImmutable) {
    // 1. uint32_t wraparound across 0xFFFFFFFF -> 0
    simulator::VlaShmRingBufferV1 ring{};
    ring.write_idx.store(0xFFFFFFFEu, std::memory_order_relaxed);
    ring.read_idx.store(0xFFFFFFFEu, std::memory_order_relaxed);
    VlaChunkPacketV1 rx{};
    uint32_t dropped = 0u;
    for (uint64_t k = 1; k <= 4u; ++k) {
        ASSERT_TRUE(ring.TryPush(MakeValidPacket(1u, k, 100u, 110u, 200000000u)));
    }
    EXPECT_FALSE(ring.TryPush(MakeValidPacket(1u, 5u, 100u, 110u, 200000000u)));
    ASSERT_EQ(ring.TryPopLatest(rx, &dropped), simulator::RingPopStatus::Ok);
    EXPECT_EQ(rx.meta.chunk_id, 4u);
    EXPECT_EQ(dropped, 3u);
    EXPECT_EQ(ring.write_idx.load(), 2u);
    EXPECT_EQ(ring.read_idx.load(), 2u);

    // 2. Bitwise RFC 3720 Castagnoli CRC-32C KAT + boundary coverage [0..75] + [80..20607]
    auto ref_crc32c = [](const uint8_t* data, std::size_t n) -> uint32_t {
        uint32_t c = 0xFFFFFFFFu;
        for (std::size_t i = 0; i < n; ++i) {
            c ^= data[i];
            for (int b = 0; b < 8; ++b) c = (c & 1u) ? (0x82F63B78u ^ (c >> 1u)) : (c >> 1u);
        }
        return c ^ 0xFFFFFFFFu;
    };
    const uint8_t kat[9] = {'1','2','3','4','5','6','7','8','9'};
    ASSERT_EQ(ref_crc32c(kat, 9u), 0xE3069283u);

    auto pkt = MakeValidPacket(1u, 1u, 1000u, 1010u, 200000000u);
    auto ref_pkt_crc = [&](const VlaChunkPacketV1& p) {
        uint32_t c = 0xFFFFFFFFu;
        const auto* b = reinterpret_cast<const uint8_t*>(&p);
        auto feed = [&](std::size_t off, std::size_t len) {
            for (std::size_t i = 0; i < len; ++i) {
                c ^= b[off + i];
                for (int k = 0; k < 8; ++k) c = (c & 1u) ? (0x82F63B78u ^ (c >> 1u)) : (c >> 1u);
            }
        };
        feed(0u, 76u);
        feed(80u, sizeof(VlaChunkPacketV1) - 80u);
        return c ^ 0xFFFFFFFFu;
    };
    const uint32_t base_crc = simulator::ComputeVlaChunkCrc32c(pkt);
    EXPECT_EQ(base_crc, ref_pkt_crc(pkt));
    pkt.meta.crc32 = 0xDEADBEEFu;
    EXPECT_EQ(simulator::ComputeVlaChunkCrc32c(pkt), base_crc); // bytes [76..79] skipped
    for (std::size_t off : {std::size_t{0}, std::size_t{75}, std::size_t{80}, sizeof(VlaChunkPacketV1) - 1u}) {
        auto mod = pkt;
        reinterpret_cast<uint8_t*>(&mod)[off] ^= 0x01u;
        EXPECT_NE(simulator::ComputeVlaChunkCrc32c(mod), base_crc);
    }

    // 3. Invalid policy, active_epoch==0, chunk_id==0, -0.0 in unused wp[horizon..63]
    auto bad_pol = MakePolicy(2u, true);
    EXPECT_EQ(simulator::ValidateVlaChunkPacket(pkt, bad_pol, 1u, 0u, 1020u), simulator::VlaRejectReason::InvalidPolicy);
    EXPECT_EQ(simulator::ValidateVlaChunkPacket(pkt, MakePolicy(6u, false), 0u, 0u, 1020u), simulator::VlaRejectReason::EpochMismatch);
    auto p_cid0 = MakeValidPacket(1u, 0u, 1000u, 1010u, 200000000u);
    EXPECT_EQ(simulator::ValidateVlaChunkPacket(p_cid0, MakePolicy(6u, true), 1u, 0u, 1020u), simulator::VlaRejectReason::NonMonotonicChunkId);
    auto p_neg0 = MakeValidPacket(1u, 1u, 1000u, 1010u, 200000000u);
    p_neg0.wp[8].q[0] = -0.0;
    p_neg0.meta.crc32 = simulator::ComputeVlaChunkCrc32c(p_neg0);
    EXPECT_EQ(simulator::ValidateVlaChunkPacket(p_neg0, MakePolicy(6u, true), 1u, 0u, 1020u), simulator::VlaRejectReason::NonZeroUnusedWaypoint);

    // 4. Direct TriggerSafetyStop, external AdvanceSessionEpoch during Active, and out_pkt immutability on reject
    simulator::VlaShmRingBufferV1 ring2{};
    simulator::VlaLeaseWatchdog wd(MakePolicy(6u, true));
    const uint64_t ep1 = wd.ArmSession(ring2);
    const uint64_t t0 = 5000000000ULL;
    auto ok1 = MakeValidPacket(ep1, 1u, t0 - 1000000ULL, t0 - 500000ULL, t0 + 100000000ULL);
    ASSERT_TRUE(ring2.TryPush(ok1));
    VlaChunkPacketV1 active{};
    ASSERT_EQ(wd.Poll(ring2, t0, active).state, simulator::VlaLeaseState::Active);
    ASSERT_EQ(active.meta.chunk_id, 1u);

    // Push bad packet (chunk_id=99, wrong authority) -> Poll rejects AND active out_pkt stays untouched!
    auto bad2 = MakeValidPacket(ep1, 99u, t0, t0 + 500000ULL, t0 + 100000000ULL);
    bad2.meta.authority_pct = 99u;
    bad2.meta.crc32 = simulator::ComputeVlaChunkCrc32c(bad2);
    ASSERT_TRUE(ring2.TryPush(bad2));
    auto rej = wd.Poll(ring2, t0 + 1000000ULL, active);
    EXPECT_EQ(rej.state, simulator::VlaLeaseState::Stop2Hold);
    EXPECT_EQ(rej.reject, simulator::VlaRejectReason::AuthorityExceeded);
    EXPECT_EQ(active.meta.chunk_id, 1u);

    // External ring.AdvanceSessionEpoch() while Active must fail-closed on next Poll even when ring is empty.
    const uint64_t ep3 = wd.ArmSession(ring2);
    auto ok3 = MakeValidPacket(ep3, 1u, t0 + 2000000ULL, t0 + 2500000ULL, t0 + 150000000ULL);
    ASSERT_TRUE(ring2.TryPush(ok3));
    ASSERT_EQ(wd.Poll(ring2, t0 + 3000000ULL, active).state, simulator::VlaLeaseState::Active);
    (void)ring2.AdvanceSessionEpoch(); // simulated external RT E-stop bump
    auto ext_stop = wd.Poll(ring2, t0 + 4000000ULL, active);
    EXPECT_EQ(ext_stop.state, simulator::VlaLeaseState::Stop2Hold);
    EXPECT_EQ(ext_stop.reject, simulator::VlaRejectReason::EpochMismatch);

    // Explicit TriggerSafetyStop from Active
    const uint64_t ep5 = wd.ArmSession(ring2);
    auto ok5 = MakeValidPacket(ep5, 1u, t0 + 5000000ULL, t0 + 5500000ULL, t0 + 150000000ULL);
    ASSERT_TRUE(ring2.TryPush(ok5));
    ASSERT_EQ(wd.Poll(ring2, t0 + 6000000ULL, active).state, simulator::VlaLeaseState::Active);
    const uint64_t ep_after = wd.TriggerSafetyStop(ring2, simulator::VlaRejectReason::EpochMismatch);
    EXPECT_GT(ep_after, ep5);
    EXPECT_TRUE(wd.IsStopped());
    EXPECT_EQ(wd.LastChunkId(), 0u);
}

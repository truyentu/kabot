#include <gtest/gtest.h>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <new>
#include <vector>
#include "simulator/ContactWallBench.hpp"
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

TEST(ContactWallBench, UnilateralPhysicsDelayTorqueAndThreeStiffnessRegimes) {
    // CompliantPad (1e4 N/m), HardSteel (1e5 N/m), RigidFixture (5e5 N/m)
    const simulator::ContactWallConfig cfgs[3] = {
        simulator::ContactWallConfig::CompliantPad(),
        simulator::ContactWallConfig::HardSteel(),
        simulator::ContactWallConfig::RigidFixture()
    };
    const double expected_k[3] = {10000.0, 100000.0, 500000.0};
    const uint32_t expected_d[3] = {3u, 3u, 4u};

    for (int i = 0; i < 3; ++i) {
        auto cfg = cfgs[i];
        cfg.wall_point_m = {0.0, 0.0, 0.0};
        cfg.wall_normal = {0.0, 0.0, 1.0};
        cfg.lever_arm_sensor_to_tcp_m = {0.10, 0.0, 0.15}; // r x (0,0,Fz) = (0, -0.10*Fz, 0)
        cfg.gravity_bias_sensor_n_nm = {0.0, 0.0, -9.81, 0.0, 0.0, 0.0};
        simulator::ContactWallBench bench(cfg);
        ASSERT_FALSE(bench.IsConfigFault());

        const double free_pos[3] = {0.0, 0.0, 0.01};
        const double zero_vel[3] = {0.0, 0.0, 0.0};
        uint64_t now = 1000000000ULL;

        // Free space: zero compensated force, raw sensor sees gravity bias.
        for (uint32_t t = 0; t < expected_d[i] + 2u; ++t) {
            now += 1000000ULL;
            auto r = bench.Step(free_pos, zero_vel, now);
            EXPECT_FALSE(r.in_contact);
            EXPECT_NEAR(r.feedback.wrench_tcp_comp_n_nm[2], 0.0, 1e-12);
            EXPECT_NEAR(r.feedback.wrench_sensor_n_nm[2], -9.81, 1e-12);
            EXPECT_EQ(simulator::ValidateFtWrenchFeedback(r.feedback, now, 5000000ULL), simulator::VlaRejectReason::None);
        }

        // Penetrate 0.2 mm into wall: lag must delay response by exactly delay_ticks!
        const double pen_pos[3] = {0.0, 0.0, -0.0002};
        for (uint32_t t = 0; t < expected_d[i]; ++t) {
            now += 1000000ULL;
            auto r = bench.Step(pen_pos, zero_vel, now);
            EXPECT_FALSE(r.in_contact);
            EXPECT_NEAR(r.feedback.wrench_tcp_comp_n_nm[2], 0.0, 1e-12);
        }
        now += 1000000ULL;
        auto hit = bench.Step(pen_pos, zero_vel, now);
        EXPECT_TRUE(hit.in_contact);
        const double expected_fz = expected_k[i] * 0.0002; // 2 N / 20 N / 100 N
        EXPECT_NEAR(hit.unclamped_normal_force_n, expected_fz, 1e-9);
        EXPECT_NEAR(hit.feedback.wrench_tcp_comp_n_nm[2], expected_fz, 1e-9);
        EXPECT_NEAR(hit.feedback.wrench_tcp_comp_n_nm[4], -0.10 * expected_fz, 1e-9);

        // Rapid retreat while still slightly penetrated must clamp unilateral force >= 0 (no pull).
        const double fast_retreat[3] = {0.0, 0.0, 50.0}; // moving +50 m/s out of wall
        for (uint32_t t = 0; t <= expected_d[i]; ++t) {
            now += 1000000ULL;
            auto ret = bench.Step(pen_pos, fast_retreat, now);
            EXPECT_GE(ret.feedback.wrench_tcp_comp_n_nm[2], 0.0);
        }
    }
}

TEST(ContactWallBench, SaturationOverloadLatchFaultAndOverflowFailClosed) {
    auto cfg = simulator::ContactWallConfig::HardSteel();
    cfg.delay_ticks = 0u;
    cfg.f_sat_n = 200.0;
    cfg.f_overload_n = 300.0;
    simulator::ContactWallBench bench(cfg);

    const double v0[3] = {0.0, 0.0, 0.0};
    // 2.5 mm -> 250 N: saturated (clamped to 200 N), not yet overloaded.
    const double p_sat[3] = {0.0, 0.0, -0.0025};
    auto rs = bench.Step(p_sat, v0, 1000000000ULL);
    EXPECT_NE(rs.feedback.status_flags & FT_STATUS_VALID, 0u);
    EXPECT_NE(rs.feedback.status_flags & FT_STATUS_SATURATED, 0u);
    EXPECT_EQ(rs.feedback.status_flags & FT_STATUS_OVERLOAD, 0u);
    EXPECT_NEAR(rs.feedback.wrench_tcp_comp_n_nm[2], 200.0, 1e-9);

    // 3.5 mm -> 350 N: overload latches even after retreating to free space until Reset().
    const double p_ovl[3] = {0.0, 0.0, -0.0035};
    auto ro = bench.Step(p_ovl, v0, 1001000000ULL);
    EXPECT_NE(ro.feedback.status_flags & FT_STATUS_OVERLOAD, 0u);
    EXPECT_TRUE(bench.IsOverloadLatched());
    EXPECT_EQ(simulator::ValidateFtWrenchFeedback(ro.feedback, 1001000000ULL, 5000000ULL),
              simulator::VlaRejectReason::FtFaultOrOverload);

    const double p_free[3] = {0.0, 0.0, 0.05};
    auto r_after = bench.Step(p_free, v0, 1002000000ULL);
    EXPECT_NE(r_after.feedback.status_flags & FT_STATUS_OVERLOAD, 0u);
    ASSERT_TRUE(bench.Reset());
    EXPECT_FALSE(bench.IsOverloadLatched());

    // Sensor fault & NaN & extreme float overflow fail closed with zero wrenches.
    bench.SetSensorFault(true);
    auto rf = bench.Step(p_free, v0, 1003000000ULL);
    EXPECT_EQ(rf.feedback.status_flags & FT_STATUS_VALID, 0u);
    EXPECT_NE(rf.feedback.status_flags & FT_STATUS_FAULT, 0u);
    EXPECT_FALSE(bench.Reset());
    bench.SetSensorFault(false);
    ASSERT_TRUE(bench.Reset());

    const double p_nan[3] = {0.0, 0.0, std::numeric_limits<double>::quiet_NaN()};
    auto rn = bench.Step(p_nan, v0, 1004000000ULL);
    EXPECT_EQ(rn.feedback.status_flags & FT_STATUS_VALID, 0u);
    EXPECT_NE(rn.feedback.status_flags & FT_STATUS_FAULT, 0u);

    const double p_huge[3] = {0.0, 0.0, -1e308};
    auto rh = bench.Step(p_huge, v0, 1005000000ULL);
    EXPECT_EQ(rh.feedback.status_flags & FT_STATUS_VALID, 0u);
    EXPECT_NE(rh.feedback.status_flags & FT_STATUS_FAULT, 0u);
    EXPECT_NE(rh.feedback.status_flags & FT_STATUS_OVERLOAD, 0u);
    for (double val : rh.feedback.wrench_tcp_comp_n_nm) EXPECT_TRUE(std::isfinite(val));
}

TEST(ContactWallBench, DeterminismZeroHeapAnd100kTick1kHzTiming) {
    auto cfg = simulator::ContactWallConfig::HardSteel();
    cfg.noise_sigma_n = 0.25;
    cfg.noise_sigma_nm = 0.02;
    cfg.seed = 0x123456789ABCDEFULL;
    simulator::ContactWallBench b1(cfg);
    simulator::ContactWallBench b2(cfg);

    for (int i = 0; i < 1000; ++i) {
        const double z = 0.0005 * std::sin(static_cast<double>(i) * 0.05) - 0.0002;
        const double vz = 0.025 * std::cos(static_cast<double>(i) * 0.05);
        const double pos[3] = {0.0, 0.0, z};
        const double vel[3] = {0.0, 0.0, vz};
        const uint64_t t = 1000000000ULL + static_cast<uint64_t>(i) * 1000000ULL;
        const auto r1 = b1.Step(pos, vel, t);
        const auto r2 = b2.Step(pos, vel, t);
        for (int a = 0; a < 6; ++a) {
            ASSERT_EQ(r1.feedback.wrench_tcp_comp_n_nm[a], r2.feedback.wrench_tcp_comp_n_nm[a]);
            ASSERT_EQ(r1.feedback.wrench_sensor_n_nm[a], r2.feedback.wrench_sensor_n_nm[a]);
        }
    }

    constexpr std::size_t kTicks = 100000u;
    std::vector<uint64_t> ns_samples(kTicks);
    simulator::ContactWallBench bench(simulator::ContactWallConfig::HardSteel());
    uint64_t now = 2000000000ULL;

    g_alloc_count.store(0u, std::memory_order_relaxed);
    g_trap_alloc.store(true, std::memory_order_relaxed);
    std::size_t completed = 0u;
    for (std::size_t i = 0; i < kTicks; ++i) {
        now += 1000000ULL;
        const double z = -0.0001 - 0.00005 * std::sin(static_cast<double>(i) * 0.01);
        const double pos[3] = {0.0, 0.0, z};
        const double vel[3] = {0.0, 0.0, -0.0005 * std::cos(static_cast<double>(i) * 0.01)};
        const auto t0 = std::chrono::steady_clock::now();
        const auto r = bench.Step(pos, vel, now);
        const auto t1 = std::chrono::steady_clock::now();
        if ((r.feedback.status_flags & FT_STATUS_VALID) == 0u) break;
        ns_samples[i] = static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::nanoseconds>(t1 - t0).count());
        ++completed;
    }
    g_trap_alloc.store(false, std::memory_order_relaxed);

    ASSERT_EQ(completed, kTicks);
    EXPECT_EQ(g_alloc_count.load(), 0u);
    std::sort(ns_samples.begin(), ns_samples.end());
    const uint64_t p50 = ns_samples[kTicks / 2u];
    const uint64_t p99 = ns_samples[(kTicks * 99u) / 100u];
    std::cout << "[CONTACT_WALL_1KHZ_NS] ticks=" << kTicks << " p50=" << p50
              << " p99=" << p99 << " max=" << ns_samples.back() << "\n";
    EXPECT_LT(p50, 10000ULL);
    EXPECT_LT(p99, 50000ULL);
}

TEST(ContactWallBench, ConfigFaultNormalOverflowTareDampingTorqueSatMaxDelayAndNullInput) {
    // Huge finite wall_normal (1e200 -> Dot3=+Inf) and zero normal must fail-closed config_fault_.
    for (int kind = 0; kind < 4; ++kind) {
        auto bad = simulator::ContactWallConfig::HardSteel();
        if (kind == 0) bad.wall_normal = {1e200, 0.0, 0.0};
        if (kind == 1) bad.wall_normal = {0.0, 0.0, 0.0};
        if (kind == 2) bad.delay_ticks = simulator::ContactWallConfig::kMaxDelayTicks + 1u;
        if (kind == 3) bad.stiffness_n_per_m = 0.0;
        simulator::ContactWallBench b(bad);
        EXPECT_TRUE(b.IsConfigFault());
        EXPECT_FALSE(b.Reset());
        const double p[3] = {0.0, 0.0, -0.001};
        const double v[3] = {0.0, 0.0, 0.0};
        auto r = b.Step(p, v, 1000000000ULL);
        EXPECT_EQ(r.feedback.status_flags & FT_STATUS_VALID, 0u);
        EXPECT_NE(r.feedback.status_flags & FT_STATUS_FAULT, 0u);
    }

    // Tare zeroes gravity bias & sets FT_STATUS_TARE_ACTIVE; positive pen_rate adds damping; torque saturation clamps t_sat_nm; nullptr fails closed.
    auto cfg = simulator::ContactWallConfig::HardSteel();
    cfg.delay_ticks = 0u;
    cfg.gravity_bias_sensor_n_nm = {0.0, 0.0, -12.0, 0.0, 0.0, 0.0};
    cfg.lever_arm_sensor_to_tcp_m = {1.0, 0.0, 0.0}; // 1 m lever arm -> 100 N => 100 N*m > t_sat_nm (50 N*m)
    cfg.t_sat_nm = 50.0;
    simulator::ContactWallBench bench(cfg);
    bench.SetTareActive(true);

    const double p_pen[3] = {0.0, 0.0, -0.001};   // 1 mm -> 100 N elastic
    const double v_in[3] = {0.0, 0.0, -0.2};      // pen_rate = +0.2 m/s -> +10 N damping => 110 N total
    auto rt = bench.Step(p_pen, v_in, 1000000000ULL);
    EXPECT_NE(rt.feedback.status_flags & FT_STATUS_TARE_ACTIVE, 0u);
    EXPECT_NE(rt.feedback.status_flags & FT_STATUS_SATURATED, 0u);
    EXPECT_NEAR(rt.unclamped_normal_force_n, 110.0, 1e-9);
    EXPECT_NEAR(rt.feedback.wrench_tcp_comp_n_nm[2], 110.0, 1e-9);
    EXPECT_NEAR(rt.feedback.wrench_sensor_n_nm[2], 110.0, 1e-9); // tare removed -12 N bias
    EXPECT_NEAR(rt.feedback.wrench_tcp_comp_n_nm[4], -50.0, 1e-9); // torque clamped to -50 N*m

    auto rnull = bench.Step(nullptr, v_in, 1001000000ULL);
    EXPECT_EQ(rnull.feedback.status_flags & FT_STATUS_VALID, 0u);
    EXPECT_NE(rnull.feedback.status_flags & FT_STATUS_FAULT, 0u);

    // Upper boundary delay_ticks = kMaxDelayTicks (16)
    auto c16 = simulator::ContactWallConfig::CompliantPad();
    c16.delay_ticks = simulator::ContactWallConfig::kMaxDelayTicks;
    simulator::ContactWallBench b16(c16);
    const double p_free[3] = {0.0, 0.0, 0.01};
    const double v0[3] = {0.0, 0.0, 0.0};
    uint64_t now = 2000000000ULL;
    for (int i = 0; i < 20; ++i) (void)b16.Step(p_free, v0, now += 1000000ULL);
    for (uint32_t i = 0; i < c16.delay_ticks; ++i) {
        auto lag = b16.Step(p_pen, v0, now += 1000000ULL);
        EXPECT_FALSE(lag.in_contact);
    }
    auto hit16 = b16.Step(p_pen, v0, now += 1000000ULL);
    EXPECT_TRUE(hit16.in_contact);
    EXPECT_NEAR(hit16.feedback.wrench_tcp_comp_n_nm[2], 10.0, 1e-9);
}

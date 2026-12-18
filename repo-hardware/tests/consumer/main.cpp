#include <simulator/Mailbox.hpp>
#include <simulator/SimulatedDrive.hpp>
#include <simulator/VlaRingBuffer.hpp>
#include <simulator/ContactWallBench.hpp>
#include <robotcontracts/abi_rt_v1.h>
#include <robotcontracts/abi_vla_v1.h>

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <thread>

namespace {
int g_failures = 0;

void Check(bool cond, const char* expr, int line) {
    if (!cond) {
        std::fprintf(stderr, "FAIL [line %d]: %s\n", line, expr);
        ++g_failures;
    }
}

#define EXPECT_TRUE(x) Check((x), #x, __LINE__)
#define EXPECT_FALSE(x) Check(!(x), "!(" #x ")", __LINE__)
#define EXPECT_EQ(a, b) Check(((a) == (b)), #a " == " #b, __LINE__)
#define EXPECT_NEAR(a, b, tol) Check((std::fabs((a) - (b)) <= (tol)), #a " ~= " #b, __LINE__)
}  // namespace

int main() {
    static_assert(sizeof(RtCommandV1) == 256);
    static_assert(sizeof(RtFeedbackV1) == 320);
    static_assert(sizeof(VlaChunkPacketV1) == 20608);
    static_assert(sizeof(FtWrenchFeedbackV1) == 128);
    static_assert(sizeof(simulator::VlaShmRingBufferV1) == 82624);

    simulator::Limits lim{};
    lim.joints = 6;
    for (int i = 0; i < 6; ++i) {
        lim.minimum[i] = -3.0;
        lim.maximum[i] = 3.0;
        lim.max_velocity[i] = 2.5;
    }
    lim.minimum[1] = 0.10;
    lim.initial_q[1] = 0.40;
    lim.initial_q[4] = 0.50;

    simulator::SimulatedDrive drive(lim);
    EXPECT_FALSE(drive.IsFaultLatched());
    EXPECT_NEAR(drive.LastFeedback().q[1], 0.40, 1e-12);
    EXPECT_NEAR(drive.LastFeedback().q[4], 0.50, 1e-12);

    simulator::Mailbox<RtCommandV1> cmd_box;
    simulator::Mailbox<RtFeedbackV1> fb_box;

    constexpr uint32_t kCycles = 200;
    std::thread drive_worker([&]() {
        uint64_t now_ns = 1000000000ULL;
        for (uint32_t c = 1; c <= kCycles; ++c) {
            RtCommandV1 cmd{};
            while (!cmd_box.TryRead(cmd)) {
                std::this_thread::yield();
            }
            now_ns = cmd.ts_ns;
            const RtFeedbackV1 fb = drive.Step(&cmd, now_ns);
            while (!fb_box.TryWrite(fb)) {
                std::this_thread::yield();
            }
        }
    });

    double q1 = 0.40;
    uint64_t now_ns = 1000000000ULL;
    for (uint32_t c = 1; c <= kCycles; ++c) {
        now_ns += 1000000ULL;
        q1 += 0.0005;
        RtCommandV1 cmd{};
        cmd.header = {RT_MAGIC_V1, RT_ABI_VERSION_V1, sizeof(RtCommandV1), 0};
        cmd.seq = c;
        cmd.ts_ns = now_ns;
        cmd.opcode = RT_OP_SETPOINT;
        cmd.override_pct = 1.0f;
        for (int i = 0; i < 6; ++i) cmd.q[i] = lim.initial_q[i];
        cmd.q[1] = q1;
        cmd.qd[1] = 0.5;
        while (!cmd_box.TryWrite(cmd)) {
            std::this_thread::yield();
        }
        RtFeedbackV1 fb{};
        while (!fb_box.TryRead(fb)) {
            std::this_thread::yield();
        }
        EXPECT_EQ(fb.safety.verdict, RT_VERDICT_ACCEPT);
        EXPECT_EQ(fb.last_cmd_seq, c);
        EXPECT_NEAR(fb.q[1], q1, 1e-12);
    }
    drive_worker.join();

    const double held_q1 = drive.LastFeedback().q[1];
    drive.SetHardwareEstop(true);
    EXPECT_TRUE(drive.IsEstopActive());
    RtCommandV1 estop_cmd{};
    estop_cmd.header = {RT_MAGIC_V1, RT_ABI_VERSION_V1, sizeof(RtCommandV1), 0};
    estop_cmd.seq = kCycles + 1;
    estop_cmd.ts_ns = now_ns + 1000000ULL;
    estop_cmd.opcode = RT_OP_SETPOINT;
    estop_cmd.override_pct = 1.0f;
    for (int i = 0; i < 6; ++i) estop_cmd.q[i] = lim.initial_q[i];
    estop_cmd.q[1] = held_q1 + 0.0005;
    estop_cmd.qd[1] = 0.5;
    const RtFeedbackV1 estop_fb = drive.Step(&estop_cmd, estop_cmd.ts_ns);
    EXPECT_EQ(estop_fb.safety.verdict, RT_VERDICT_REJECT);
    EXPECT_EQ(estop_fb.safety.violation_code, RT_V_ESTOP);
    EXPECT_TRUE((estop_fb.status_flags & RT_STATUS_ESTOP) != 0u);
    EXPECT_TRUE((estop_fb.status_flags & RT_STATUS_SAFETY_HOLD) != 0u);
    EXPECT_NEAR(estop_fb.q[1], held_q1, 1e-12);

    drive.SetHardwareFault(true);
    EXPECT_TRUE(drive.IsFaultLatched());
    EXPECT_FALSE(drive.ResetFaultWhenSafe());
    drive.SetHardwareFault(false);
    // ResetFaultWhenSafe must still fail while hardware E-stop remains active!
    EXPECT_FALSE(drive.ResetFaultWhenSafe());
    drive.SetHardwareEstop(false);
    EXPECT_FALSE(drive.IsEstopActive());
    EXPECT_TRUE(drive.IsFaultLatched());
    EXPECT_TRUE(drive.ResetFaultWhenSafe());
    EXPECT_FALSE(drive.IsFaultLatched());

    // V6-U3 smoke check: VLA SHM Ring Buffer + Lease Watchdog + ContactWallBench
    simulator::VlaShmRingBufferV1 vla_ring{};
    simulator::VlaConsumerPolicy vla_pol{};
    vla_pol.active_joints = 6u;
    vla_pol.require_crc32 = true;
    simulator::VlaLeaseWatchdog wd(vla_pol);
    const uint64_t ep = wd.ArmSession(vla_ring);
    EXPECT_EQ(ep, 1u);
    VlaChunkPacketV1 vla_pkt{};
    vla_pkt.meta.header = {VLA_MAGIC_V1, VLA_ABI_VERSION_V1, sizeof(VlaChunkPacketV1), 0u};
    vla_pkt.meta.session_epoch = ep;
    vla_pkt.meta.chunk_id = 1u;
    vla_pkt.meta.t_obs_ns = 1000000000ULL;
    vla_pkt.meta.t_publish_ns = 1005000000ULL;
    vla_pkt.meta.lease_expiry_ns = 1200000000ULL;
    vla_pkt.meta.action_dt_ns = 20000000u;
    vla_pkt.meta.horizon = 1u;
    vla_pkt.meta.execute_horizon_s = 1u;
    vla_pkt.meta.active_joints = 6u;
    vla_pkt.meta.coord_mode = VLA_COORD_JOINT_POS;
    vla_pkt.meta.authority_pct = 10u;
    vla_pkt.meta.crc32 = simulator::ComputeVlaChunkCrc32c(vla_pkt);
    EXPECT_TRUE(vla_ring.TryPush(vla_pkt));
    VlaChunkPacketV1 vla_out{};
    const auto poll = wd.Poll(vla_ring, 1010000000ULL, vla_out);
    EXPECT_EQ(poll.state, simulator::VlaLeaseState::Active);
    EXPECT_TRUE(poll.new_chunk);

    simulator::ContactWallBench bench(simulator::ContactWallConfig::HardSteel());
    const double pos[3] = {0.0, 0.0, -0.0005};
    const double vel[3] = {0.0, 0.0, 0.0};
    simulator::ContactWallStepResult cw{};
    for (int k = 0; k < 5; ++k) {
        cw = bench.Step(pos, vel, 1000000000ULL + static_cast<uint64_t>(k) * 1000000ULL);
    }
    EXPECT_TRUE(cw.in_contact);
    EXPECT_NEAR(cw.feedback.wrench_tcp_comp_n_nm[2], 50.0, 1e-9);

    if (g_failures == 0) std::printf("HW_SIM_CONSUMER_PASS\n");
    return g_failures == 0 ? 0 : 1;
}

#include "robotcontroller/exec/VlaServoStreamEngine.hpp"
#include "robotcontroller/ipc/AutonomyTemplateIpcModule.hpp"
#include "robotcontroller/ipc/CellSharedContext.hpp"
#include "robotcontroller/ipc/ControllerDaemonHost.hpp"
#include "robotcontroller/ipc/PositionerRtcpCoordinator.hpp"
#include "robotcontroller/ipc/SplineMultipassCellCoordinator.hpp"
#include "robotcontroller/ipc/VlaStreamIpcModule.hpp"
#include "robotcontroller/jobs/MotionSimRunner.hpp"
#include "robotcontroller/planning/NdofCellSupport.hpp"
#include <gtest/gtest.h>
#include <zmq.hpp>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <new>
#include <string>
#include <thread>
#include <vector>

// 4-overload operator new heap-allocation trap for RT 0-heap verification (R3).
namespace {
std::atomic<bool> g_heap_trap_armed{false};
std::atomic<uint64_t> g_heap_alloc_count{0ULL};

struct HeapTrapGuard {
    HeapTrapGuard() noexcept { g_heap_alloc_count.store(0ULL, std::memory_order_release); g_heap_trap_armed.store(true, std::memory_order_release); }
    ~HeapTrapGuard() noexcept { g_heap_trap_armed.store(false, std::memory_order_release); }
    uint64_t Count() const noexcept { return g_heap_alloc_count.load(std::memory_order_acquire); }
};
}  // namespace

void* operator new(std::size_t sz) {
    if (g_heap_trap_armed.load(std::memory_order_relaxed)) g_heap_alloc_count.fetch_add(1ULL, std::memory_order_relaxed);
    if (sz == 0u) sz = 1u;
    void* p = std::malloc(sz);
    if (!p) throw std::bad_alloc();
    return p;
}
void* operator new[](std::size_t sz) {
    if (g_heap_trap_armed.load(std::memory_order_relaxed)) g_heap_alloc_count.fetch_add(1ULL, std::memory_order_relaxed);
    if (sz == 0u) sz = 1u;
    void* p = std::malloc(sz);
    if (!p) throw std::bad_alloc();
    return p;
}
void* operator new(std::size_t sz, std::align_val_t al) {
    if (g_heap_trap_armed.load(std::memory_order_relaxed)) g_heap_alloc_count.fetch_add(1ULL, std::memory_order_relaxed);
    if (sz == 0u) sz = 1u;
    const std::size_t a = std::max<std::size_t>(static_cast<std::size_t>(al), alignof(void*));
#ifdef _WIN32
    void* p = _aligned_malloc(sz, a);
#else
    void* p = std::aligned_alloc(a, ((sz + a - 1u) / a) * a);
#endif
    if (!p) throw std::bad_alloc();
    return p;
}
void* operator new[](std::size_t sz, std::align_val_t al) {
    if (g_heap_trap_armed.load(std::memory_order_relaxed)) g_heap_alloc_count.fetch_add(1ULL, std::memory_order_relaxed);
    if (sz == 0u) sz = 1u;
    const std::size_t a = std::max<std::size_t>(static_cast<std::size_t>(al), alignof(void*));
#ifdef _WIN32
    void* p = _aligned_malloc(sz, a);
#else
    void* p = std::aligned_alloc(a, ((sz + a - 1u) / a) * a);
#endif
    if (!p) throw std::bad_alloc();
    return p;
}
void operator delete(void* p) noexcept { std::free(p); }
void operator delete(void* p, std::size_t) noexcept { std::free(p); }
void operator delete[](void* p) noexcept { std::free(p); }
void operator delete[](void* p, std::size_t) noexcept { std::free(p); }
void operator delete(void* p, std::align_val_t) noexcept {
#ifdef _WIN32
    _aligned_free(p);
#else
    std::free(p);
#endif
}
void operator delete(void* p, std::size_t, std::align_val_t) noexcept {
#ifdef _WIN32
    _aligned_free(p);
#else
    std::free(p);
#endif
}
void operator delete[](void* p, std::align_val_t) noexcept {
#ifdef _WIN32
    _aligned_free(p);
#else
    std::free(p);
#endif
}
void operator delete[](void* p, std::size_t, std::align_val_t) noexcept {
#ifdef _WIN32
    _aligned_free(p);
#else
    std::free(p);
#endif
}

namespace {

namespace fs = std::filesystem;
using namespace robotcontroller::exec;
using namespace robotcontroller::ipc;
using namespace robotcontroller::jobs;
using namespace robotcontroller::planning;

struct alignas(64) Aligned64Probe { uint64_t x[8]{}; };

struct XorShift64 {
    uint64_t s = 0x9E3779B97F4A7C15ULL;
    uint64_t Next() noexcept {
        uint64_t x = s; x ^= x << 13; x ^= x >> 7; x ^= x << 17; return (s = x);
    }
    double Uniform(double lo, double hi) noexcept {
        const double u = static_cast<double>(Next() >> 11) * (1.0 / 9007199254740992.0);
        return lo + (hi - lo) * u;
    }
};

std::string FixturePath(const char* name) {
    return (fs::path(ROBOTCONTROLLER_FIXTURE_DIR) / name).string();
}

fs::path MakeScratch(const std::string& tag) {
    static std::atomic<uint64_t> seq{0ULL};
    const auto ts = static_cast<uint64_t>(std::chrono::steady_clock::now().time_since_epoch().count());
    const fs::path p = fs::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) / ("v6_u6a_" + tag + "_" + std::to_string(ts) + "_" + std::to_string(++seq));
    fs::create_directories(p);
    return p;
}

VlaChunkPacketV1 MakeValidChunk(uint64_t epoch, uint64_t chunk_id, uint64_t obs_ns, uint8_t nj,
                                const std::array<double, 11>& q_base, double step_j0,
                                uint8_t authority_pct = 20u, uint16_t horizon = 20u, uint32_t action_dt_ns = 20000000u,
                                uint64_t lease_dur_ns = 250000000ULL, bool with_wrench = false,
                                float fz_des_n = 0.0f, uint8_t fmask = 0u, uint8_t wframe = VLA_FRAME_BASE) noexcept {
    VlaChunkPacketV1 pkt{};
    pkt.meta.header = {VLA_MAGIC_V1, VLA_ABI_VERSION_V1, static_cast<uint32_t>(sizeof(pkt)), 0u};
    pkt.meta.session_epoch = epoch;
    pkt.meta.chunk_id = chunk_id;
    pkt.meta.t_obs_ns = obs_ns;
    pkt.meta.t_publish_ns = obs_ns;
    pkt.meta.lease_expiry_ns = obs_ns + lease_dur_ns;
    pkt.meta.action_dt_ns = action_dt_ns;
    pkt.meta.horizon = horizon;
    pkt.meta.execute_horizon_s = std::max<uint16_t>(1u, static_cast<uint16_t>(horizon / 2u));
    pkt.meta.est_delay_d = 1u;
    pkt.meta.active_joints = nj;
    pkt.meta.coord_mode = with_wrench ? VLA_COORD_HYBRID_COMPLIANCE : VLA_COORD_JOINT_POS;
    pkt.meta.authority_pct = authority_pct;
    for (uint16_t k = 0; k < horizon; ++k) {
        for (int j = 0; j < static_cast<int>(nj); ++j) {
            pkt.wp[k].q[j] = q_base[static_cast<std::size_t>(j)] + ((j == 0) ? (step_j0 * static_cast<double>(k + 1u)) : 0.0);
        }
        if (with_wrench) {
            pkt.wp[k].flags = VLA_WP_HAS_WRENCH | VLA_WP_COMPLIANCE_EN;
            pkt.wp[k].wrench_d_n_nm[2] = fz_des_n;
            pkt.wp[k].force_axis_mask = fmask;
            pkt.wp[k].wrench_frame = wframe;
        }
    }
    pkt.meta.crc32 = simulator::ComputeVlaChunkCrc32c(pkt);
    return pkt;
}

nlohmann::json SendReq(zmq::socket_t& req, const std::string& type, const nlohmann::json& payload = nlohmann::json::object(), const std::string& cid = "c1") {
    const std::string raw = nlohmann::json{
        {"schema_version", "ipc/1.1"}, {"type", type}, {"correlation_id", cid}, {"ts_ms", 100}, {"payload", payload}}.dump();
    EXPECT_TRUE(req.send(zmq::buffer(raw), zmq::send_flags::none).has_value());
    zmq::message_t rep;
    const auto r = req.recv(rep, zmq::recv_flags::none);
    EXPECT_TRUE(r.has_value());
    if (!r.has_value()) return {};
    return nlohmann::json::parse(std::string(static_cast<const char*>(rep.data()), rep.size()), nullptr, false);
}

nlohmann::json DispatchJson(IpcDispatcher& disp, const std::string& type, const nlohmann::json& payload = nlohmann::json::object(), const std::string& cid = "d1") {
    const std::string raw = nlohmann::json{
        {"schema_version", "ipc/1.1"}, {"type", type}, {"correlation_id", cid}, {"ts_ms", 100}, {"payload", payload}}.dump();
    return nlohmann::json::parse(disp.HandleRawRequest(raw), nullptr, false);
}

double Percentile(std::vector<double>& v, double p) {
    std::sort(v.begin(), v.end());
    const std::size_t idx = std::min<std::size_t>(v.size() - 1u, static_cast<std::size_t>(p * static_cast<double>(v.size() - 1u)));
    return v[idx];
}

// ============================================================================
// GROUP 1: UNIT TESTS
// ============================================================================

TEST(V6U6AServoStreamVlaR3, Unit_SimulatedFeedbackPortClampParityAndSoftClampRollback) {
    // 1. Direct CLAMP parity on SimulatedFeedbackPort (L128 fix)
    SimulatedFeedbackPort port;
    robotcore::safety::SafetyConfig sc{};
    sc.num_joints = 6; sc.cycle_ns = 1000000ULL;
    for (int i = 0; i < 6; ++i) { sc.q_min[i] = -3.0; sc.q_max[i] = 3.0; sc.qd_max[i] = 2.0; sc.qdd_max[i] = 4.0; }
    port.ConfigureFromSafety(sc, {0, 0, 0, 0, 0, 0});
    port.SyncInitialJoints({0, 0, 0, 0, 0, 0}, 1000000ULL);

    robotcore::rt::PreparedCycle prep{};
    prep.publish = true;
    prep.safety.verdict = RT_VERDICT_CLAMP;
    prep.safety.violation_code = RT_V_VELOCITY;
    prep.command.header = {RT_MAGIC_V1, RT_ABI_VERSION_V1, sizeof(RtCommandV1), 0u};
    prep.command.seq = 1u; prep.command.ts_ns = 2000000ULL; prep.command.opcode = RT_OP_SETPOINT; prep.command.override_pct = 1.0f;
    prep.command.q[0] = 0.001; prep.command.qd[0] = 1.0;
    port.ApplyPreparedCommand(prep, 2000000ULL);
    const RtFeedbackV1 fb_clamped = port.ReadFeedback(3000000ULL);
    EXPECT_DOUBLE_EQ(fb_clamped.q[0], 0.001);
    EXPECT_DOUBLE_EQ(fb_clamped.qd[0], 1.0);
    EXPECT_NE(fb_clamped.status_flags & RT_STATUS_RUNNING, 0u);

    // REJECT and UNKNOWN must stop motion
    prep.safety.verdict = RT_VERDICT_REJECT;
    port.ApplyPreparedCommand(prep, 4000000ULL);
    const RtFeedbackV1 fb_rej = port.ReadFeedback(5000000ULL);
    EXPECT_DOUBLE_EQ(fb_rej.qd[0], 0.0);
    EXPECT_EQ(fb_rej.status_flags & RT_STATUS_RUNNING, 0u);

    prep.safety.verdict = RT_VERDICT_UNKNOWN;
    port.ApplyPreparedCommand(prep, 6000000ULL);
    const RtFeedbackV1 fb_unk = port.ReadFeedback(7000000ULL);
    EXPECT_DOUBLE_EQ(fb_unk.qd[0], 0.0);
    EXPECT_EQ(fb_unk.status_flags & RT_STATUS_RUNNING, 0u);

    // 2. Genuine RT_VERDICT_CLAMP through RtCycle(SOFT_CLAMP) + VlaServoStreamEngine + SimulatedFeedbackPort (L128 parity + OnRtRollback)
    robotcore::config::RobotPackage pkg{};
    ASSERT_TRUE(robotcore::config::LoadRobotPackage(FixturePath("robot_package_e2_valid.yaml"), pkg).ok);
    pkg.safety.strictness = robotcore::safety::Strictness::SOFT_CLAMP;
    pkg.safety.travel_speed_max_mm_s = 5000.0;
    const auto q0 = BuildPackageHomeJoints11(pkg);

    SimulatedFeedbackPort fb;
    fb.ConfigureFromSafety11(pkg.safety, q0);
    uint64_t now_ns = 10000000ULL;
    fb.SyncInitialJoints11(q0, now_ns);
    robotcore::rt::RtCycle rt_cycle(pkg.safety, BuildPackageSafetyModel(pkg));

    auto eng = std::make_unique<VlaServoStreamEngine>();
    VlaStreamConfig cfg{};
    cfg.lane = VlaExecutionLane::ACTIVE_LEAF_SKILL;
    cfg.branch = VlaControlBranch::BRANCH_5B_JOINT_FDCC_OSCBF;
    cfg.use_custom_cbf = true;
    cfg.cbf_cfg.dt_s = 0.001;
    cfg.cbf_cfg.enforce_jerk = 0u;           // Disable QP jerk bound so SafetyShield v2 legitimately returns RT_VERDICT_CLAMP!
    cfg.cbf_cfg.enforce_braking_omega = 0u;
    cfg.cbf_cfg.enforce_singularity = 0u;
    ASSERT_TRUE(eng->Arm(pkg, cfg, q0));
    ASSERT_TRUE(eng->AttachToRtCycle(rt_cycle, now_ns, q0));

    const uint64_t epoch = eng->Telemetry().session_epoch;
    auto pkt1 = MakeValidChunk(epoch, 1ULL, now_ns, 6u, q0, 0.05, 20u, 10u, 10000000u);
    ASSERT_TRUE(eng->WriterGate().TryWriteChunk(pkt1));
    uint32_t seq = 0u;
    bool finished = false;
    auto step_soft = [&]() {
        now_ns += pkg.safety.cycle_ns;
        const RtFeedbackV1 f = fb.ReadFeedback(now_ns);
        RtCommandV1 cmd{};
        eng->Step1ms(f, now_ns, ++seq, cmd, finished);
        const auto p = rt_cycle.Prepare(cmd, f, now_ns);
        fb.ApplyPreparedCommand(p, now_ns);
        eng->OnPostPrepare(p, rt_cycle);
        return p;
    };
    for (int i = 0; i < 20; ++i) { const auto p = step_soft(); ASSERT_TRUE(p.publish && p.safety.verdict != RT_VERDICT_REJECT); }
    const RtFeedbackV1 f_mid = fb.ReadFeedback(now_ns);
    std::array<double, 11> q_mid{}; for (int j = 0; j < 6; ++j) q_mid[static_cast<std::size_t>(j)] = f_mid.q[j];
    auto pkt2 = MakeValidChunk(epoch, 2ULL, now_ns, 6u, q_mid, -0.05, 20u, 10u, 10000000u);
    ASSERT_TRUE(eng->WriterGate().TryWriteChunk(pkt2));
    for (int i = 0; i < 25; ++i) { const auto p = step_soft(); ASSERT_TRUE(p.publish && p.safety.verdict != RT_VERDICT_REJECT); }
    const auto tel = eng->Telemetry();
    EXPECT_EQ(tel.reject_ticks, 0ULL);
    EXPECT_GT(tel.clamp_ticks, 0ULL);
    EXPECT_GT(tel.rt_rollbacks, 0ULL);
    eng->RequestStop2("soft_done");
    for (int i = 0; i < 500 && !finished; ++i) { const auto p = step_soft(); ASSERT_TRUE(p.publish && p.safety.verdict != RT_VERDICT_REJECT); }
    EXPECT_TRUE(finished);
}

TEST(V6U6AServoStreamVlaR3, Unit_AllFourYamlFixturesStreamStop2AndRestoreRtCycleV1) {
    const struct { const char* file; int nj; VlaControlBranch branch; double step_j0; } cases[] = {
        {"robot_package_e2_valid.yaml", 6, VlaControlBranch::BRANCH_5A_CARTESIAN_FDCC_CBF, 0.0010},
        {"ndof_gantry_ppprr_5dof.yaml", 5, VlaControlBranch::BRANCH_5B_JOINT_FDCC_OSCBF, 0.0008},
        {"ndof_cobot_7r.yaml", 7, VlaControlBranch::BRANCH_5A_CARTESIAN_FDCC_CBF, 0.0010},
        {"ndof_workcell_6r_track_pos_9dof.yaml", 9, VlaControlBranch::BRANCH_5B_JOINT_FDCC_OSCBF, 0.0010},
    };
    for (const auto& c : cases) {
        SCOPED_TRACE(c.file);
        SimulatedFeedbackPort fb;
        MotionSimRunner runner(fb);
        ASSERT_EQ(runner.LoadRobotPackageFromFile(FixturePath(c.file)), MotionStatus::OK);
        ASSERT_EQ(runner.Package().safety.num_joints, c.nj);
        // D2=A: StartVlaStream forbidden in MANUAL_T1
        auto eng = std::make_unique<VlaServoStreamEngine>();
        VlaStreamConfig cfg{};
        cfg.lane = VlaExecutionLane::ACTIVE_LEAF_SKILL;
        cfg.branch = c.branch;
        ASSERT_TRUE(eng->Arm(runner.Package(), cfg, runner.CurrentAllJointPositions()));
        EXPECT_EQ(runner.StartVlaStream(*eng, "t1-block"), MotionStatus::MODE_FORBIDDEN);

        // Switch to AUTO and stream
        ASSERT_EQ(runner.SetOperationMode(OperationMode::AUTO), MotionStatus::OK);
        ASSERT_EQ(runner.StartVlaStream(*eng, "auto-ok"), MotionStatus::OK);
        EXPECT_EQ(runner.State(), RunnerState::TRAJECTORY_ACTIVE);

        const auto q0 = runner.CurrentAllJointPositions();
        const uint64_t ep = eng->Telemetry().session_epoch;
        for (int blk = 0; blk < 3; ++blk) {
            auto pkt = MakeValidChunk(ep, static_cast<uint64_t>(blk + 1), runner.CurrentTimeNs(),
                                      static_cast<uint8_t>(c.nj), q0, c.step_j0 * (blk + 1));
            ASSERT_TRUE(eng->WriterGate().TryWriteChunk(pkt));
            for (int t = 0; t < 25; ++t) ASSERT_EQ(runner.StepCycle(), MotionStatus::OK);
        }
        EXPECT_GT(std::fabs(runner.CurrentAllJointPositions()[0] - q0[0]), 1.0e-5);
        EXPECT_EQ(eng->Telemetry().reject_ticks, 0ULL);

        // RequestHoldStop with heap-allocated temporary std::string -> verifies zero dangling pointer in last_stop_reason
        {
            std::string dyn_reason = "unit_stop2_heap_reason_beyond_sso_buffer_32ch";
            ASSERT_EQ(runner.RequestHoldStop(dyn_reason), MotionStatus::OK);
            dyn_reason.assign(dyn_reason.size(), 'X');  // clobber buffer before destruction
        }
        EXPECT_EQ(runner.State(), RunnerState::STOPPING_HOLD);
        EXPECT_EQ(eng->Phase(), VlaStreamPhase::STOPPING_STOP2);
        ASSERT_EQ(runner.RunUntilSettled(1000ULL), MotionStatus::OK);
        EXPECT_EQ(runner.State(), RunnerState::IDLE);
        EXPECT_EQ(eng->Phase(), VlaStreamPhase::STANDSTILL);
        EXPECT_STREQ(eng->Telemetry().last_stop_reason, "unit_stop2_heap_reason_beyond_sso_buffer_32ch");
        EXPECT_EQ(eng->WriterGate().Lane(), VlaExecutionLane::DISARMED);

        // Verify RtCycle v1 restored: switch back to T1 and execute legacy StartJogJoint without MISSING_CURRENT_QDD!
        ASSERT_EQ(runner.SetOperationMode(OperationMode::MANUAL_T1), MotionStatus::OK);
        ASSERT_EQ(runner.StartJogJoint(0, 0.005, 0.20, "post-vla-jog"), MotionStatus::OK);
        for (int t = 0; t < 1000 && runner.State() != RunnerState::IDLE; ++t) {
            (void)runner.RefreshJogKeepalive();
            ASSERT_EQ(runner.StepCycle(), MotionStatus::OK);
        }
        EXPECT_EQ(runner.State(), RunnerState::IDLE);

        // Also test FAULT_LATCHED exit restores RtCycle v1 (inject hardware E-stop during VLA stream)
        ASSERT_EQ(runner.SetOperationMode(OperationMode::AUTO), MotionStatus::OK);
        ASSERT_TRUE(eng->Arm(runner.Package(), cfg, runner.CurrentAllJointPositions()));
        ASSERT_EQ(runner.StartVlaStream(*eng, "fault-exit"), MotionStatus::OK);
        fb.SetHardwareEstop(true);
        EXPECT_EQ(runner.StepCycle(), MotionStatus::SAFETY_REJECTED);
        EXPECT_EQ(runner.State(), RunnerState::FAULT_LATCHED);
        EXPECT_EQ(eng->Phase(), VlaStreamPhase::FAULTED);
        EXPECT_EQ(eng->WriterGate().Lane(), VlaExecutionLane::DISARMED);
        fb.SetHardwareEstop(false);
        ASSERT_EQ(runner.ResetFaultWhenHardwareSafe(), MotionStatus::OK);
        EXPECT_EQ(runner.State(), RunnerState::IDLE);
        // Reload package also keeps RtCycle v1 healthy
        ASSERT_EQ(runner.LoadRobotPackageFromFile(FixturePath(c.file)), MotionStatus::OK);
        ASSERT_EQ(runner.StartJogJoint(0, 0.003, 0.20, "post-reload-jog"), MotionStatus::OK);
        ASSERT_EQ(runner.RunUntilSettled(500ULL), MotionStatus::OK);
        EXPECT_EQ(runner.State(), RunnerState::IDLE);
    }
}

TEST(V6U6AServoStreamVlaR3, Unit_FirstChunkTimeoutTriggersStop2) {
    SimulatedFeedbackPort fb;
    MotionSimRunner runner(fb);
    ASSERT_EQ(runner.LoadRobotPackageFromFile(FixturePath("robot_package_e2_valid.yaml")), MotionStatus::OK);
    ASSERT_EQ(runner.SetOperationMode(OperationMode::AUTO), MotionStatus::OK);

    auto eng = std::make_unique<VlaServoStreamEngine>();
    VlaStreamConfig bad_lo{}; bad_lo.lane = VlaExecutionLane::ACTIVE_LEAF_SKILL; bad_lo.first_chunk_timeout_ns = 49999999ULL;
    EXPECT_FALSE(eng->Arm(runner.Package(), bad_lo, runner.CurrentAllJointPositions()));
    VlaStreamConfig bad_hi{}; bad_hi.lane = VlaExecutionLane::ACTIVE_LEAF_SKILL; bad_hi.first_chunk_timeout_ns = 10000000001ULL;
    EXPECT_FALSE(eng->Arm(runner.Package(), bad_hi, runner.CurrentAllJointPositions()));
    VlaStreamConfig bad_crc{}; bad_crc.lane = VlaExecutionLane::ACTIVE_LEAF_SKILL; bad_crc.policy.require_crc32 = false;
    EXPECT_FALSE(eng->Arm(runner.Package(), bad_crc, runner.CurrentAllJointPositions()));

    VlaStreamConfig cfg{};
    cfg.lane = VlaExecutionLane::ACTIVE_LEAF_SKILL;
    cfg.first_chunk_timeout_ns = 60000000ULL;  // 60 ms
    ASSERT_TRUE(eng->Arm(runner.Package(), cfg, runner.CurrentAllJointPositions()));
    ASSERT_EQ(runner.StartVlaStream(*eng, "tmo"), MotionStatus::OK);

    for (int t = 0; t < 60; ++t) {
        ASSERT_EQ(runner.StepCycle(), MotionStatus::OK);
        EXPECT_EQ(runner.State(), RunnerState::TRAJECTORY_ACTIVE);
    }
    // Tick 61 exceeds 60 ms -> triggers STOP 2 and settles to IDLE immediately (since stationary)
    ASSERT_EQ(runner.StepCycle(), MotionStatus::OK);
    ASSERT_EQ(runner.RunUntilSettled(100ULL), MotionStatus::OK);
    EXPECT_EQ(runner.State(), RunnerState::IDLE);
    const auto tel = eng->Telemetry();
    EXPECT_EQ(tel.phase, VlaStreamPhase::STANDSTILL);
    EXPECT_EQ(tel.last_reject_reason, simulator::VlaRejectReason::LeaseExpired);
    EXPECT_STREQ(tel.last_stop_reason, "first_chunk_timeout");
    EXPECT_EQ(tel.reject_ticks, 0ULL);
}

TEST(V6U6AServoStreamVlaR3, Unit_IpcGatesD2D3WeldBlockCorruptAndPendingFailClosed) {
    const fs::path scratch = MakeScratch("ipc_gates");
    const fs::path pkgs = scratch / "pkgs", jobs_dir = scratch / "jobs", tools_dir = scratch / "tools", data_root = scratch / "data";
    fs::create_directories(pkgs); fs::create_directories(jobs_dir); fs::create_directories(tools_dir); fs::create_directories(data_root);
    fs::copy_file(FixturePath("robot_package_e2_valid.yaml"), pkgs / "r6.yaml");

    robotcontroller::dataplane::SessionEventLogger logger(data_root);
    SimulatedFeedbackPort fb;
    robotcontroller::welding::SimulatedWeldProcessPort wp;
    wp.SetGasPressureOk(true); wp.SetIgnitionDelayNs(2000000ULL);
    MotionSimRunner runner(fb, &logger);
    JobManager jobs(runner);
    const IpcWorkspaceConfig ws{pkgs, jobs_dir, tools_dir};
    WeldWorkflowCoordinator weld(runner, jobs, wp, ws, &logger);
    CellSharedContext ctx(runner, jobs, &weld, ws, "", &logger, 100u, nullptr, "s_gates", true, &wp);
    IpcDispatcher disp(runner, jobs, ws, &logger);
    disp.SetWeldCoordinator(&weld); disp.SetCellContext(&ctx);

    ASSERT_EQ(DispatchJson(disp, "SELECT_ROBOT_MODEL", {{"model_id", "r6"}})["type"], "SELECT_ROBOT_MODEL_ACK");

    // 1. Session logger closed -> fail-closed LOG_ERROR
    auto r = DispatchJson(disp, "ARM_VLA_STREAM", {{"lane", "SHADOW_CANARY"}});
    EXPECT_EQ(r["type"], "ERROR");
    EXPECT_EQ(r["payload"]["error_code"], "LOG_ERROR");
    ASSERT_EQ(logger.OpenSession({"s_gates", "r6", "welding_torch", "op", "", 0, true}), robotcontroller::dataplane::LogStatus::OK);

    // 2. D3=B authority > 20% rejected unless weld_arc_locked_off == true; require_crc32=false rejected
    r = DispatchJson(disp, "ARM_VLA_STREAM", {{"lane", "SHADOW_CANARY"}, {"trusted_authority_cap_pct", 21}});
    EXPECT_EQ(r["type"], "ERROR");
    EXPECT_EQ(r["payload"]["error_code"], "MODE_FORBIDDEN");
    r = DispatchJson(disp, "ARM_VLA_STREAM", {{"lane", "SHADOW_CANARY"}, {"require_crc32", false}});
    EXPECT_EQ(r["type"], "ERROR");
    EXPECT_EQ(r["payload"]["error_code"], "INVALID_PAYLOAD");

    // 3. D2=A: ACTIVE_LEAF_SKILL rejected in MANUAL_T1, rejected in AUTO without operator_confirmed=true, and rejected unhomed with NOT_READY
    r = DispatchJson(disp, "ARM_VLA_STREAM", {{"lane", "ACTIVE_LEAF_SKILL"}, {"operator_confirmed", true}});
    EXPECT_EQ(r["type"], "ERROR");
    EXPECT_EQ(r["payload"]["error_code"], "MODE_FORBIDDEN");
    ASSERT_EQ(DispatchJson(disp, "SET_OPERATION_MODE", {{"mode", "AUTO"}})["type"], "OPERATION_MODE_CHANGED");
    r = DispatchJson(disp, "ARM_VLA_STREAM", {{"lane", "ACTIVE_LEAF_SKILL"}, {"operator_confirmed", false}});
    EXPECT_EQ(r["type"], "ERROR");
    EXPECT_EQ(r["payload"]["error_code"], "INVALID_PAYLOAD");
    r = DispatchJson(disp, "ARM_VLA_STREAM", {{"lane", "ACTIVE_LEAF_SKILL"}, {"operator_confirmed", true}});
    EXPECT_EQ(r["type"], "ERROR");
    EXPECT_EQ(r["payload"]["error_code"], "NOT_READY");
    EXPECT_EQ(r["payload"]["detail"], "homing_required");

    // 4. Corrupt zone registry -> fail-closed pre-arm
    ctx.Positioner()->ZoneCorrupt() = true;
    r = DispatchJson(disp, "ARM_VLA_STREAM", {{"lane", "ACTIVE_LEAF_SKILL"}, {"operator_confirmed", true}});
    EXPECT_EQ(r["type"], "ERROR");
    EXPECT_EQ(r["payload"]["detail"], "zone_registry_corrupt");
    ctx.Positioner()->ZoneCorrupt() = false;

    // 5. Corrupt payload registry file -> fail-closed pre-arm (re-select model to reload payload catalog from disk)
    const fs::path bad_pay_dir = tools_dir / "payloads" / "r6";
    fs::create_directories(bad_pay_dir);
    { std::ofstream pf(bad_pay_dir / "payload_rev_1.json"); pf << "{not valid json"; }
    ASSERT_EQ(DispatchJson(disp, "SELECT_ROBOT_MODEL", {{"model_id", "r6"}})["type"], "SELECT_ROBOT_MODEL_ACK");
    ASSERT_EQ(DispatchJson(disp, "SET_OPERATION_MODE", {{"mode", "AUTO"}})["type"], "OPERATION_MODE_CHANGED");
    r = DispatchJson(disp, "ARM_VLA_STREAM", {{"lane", "ACTIVE_LEAF_SKILL"}, {"operator_confirmed", true}});
    EXPECT_EQ(r["type"], "ERROR");
    EXPECT_EQ(r["payload"]["detail"], "payload_registry_corrupt");

    // 6. Test WELD_ARC_START lockout + JOG_STOP + DISARM on clean context
    const fs::path sc2 = MakeScratch("ipc_weld_block");
    const fs::path p2 = sc2 / "pkgs", j2 = sc2 / "jobs", t2 = sc2 / "tools", d2 = sc2 / "data";
    fs::create_directories(p2); fs::create_directories(j2); fs::create_directories(t2); fs::create_directories(d2);
    fs::copy_file(FixturePath("robot_package_e2_valid.yaml"), p2 / "r6.yaml");
    robotcontroller::dataplane::SessionEventLogger log2(d2);
    ASSERT_EQ(log2.OpenSession({"s_wb", "r6", "welding_torch", "op", "", 0, true}), robotcontroller::dataplane::LogStatus::OK);
    SimulatedFeedbackPort fb2;
    robotcontroller::welding::SimulatedWeldProcessPort wp2;
    wp2.SetGasPressureOk(true); wp2.SetIgnitionDelayNs(2000000ULL);
    MotionSimRunner run2(fb2, &log2); JobManager jm2(run2);
    const IpcWorkspaceConfig ws2{p2, j2, t2};
    WeldWorkflowCoordinator w2(run2, jm2, wp2, ws2, &log2);
    CellSharedContext ctx2(run2, jm2, &w2, ws2, "", &log2, 100u, nullptr, "s_wb", true, &wp2);
    IpcDispatcher d2isp(run2, jm2, ws2, &log2);
    d2isp.SetWeldCoordinator(&w2); d2isp.SetCellContext(&ctx2);

    ASSERT_EQ(DispatchJson(d2isp, "SELECT_ROBOT_MODEL", {{"model_id", "r6"}})["type"], "SELECT_ROBOT_MODEL_ACK");
    ASSERT_EQ(DispatchJson(d2isp, "SET_WELD_RECIPE", {{"recipe_id", "mig1"}, {"wire_feed_mm_min", 6000.0}, {"voltage_v", 20.0}, {"current_a", 150.0}, {"travel_speed_mm_s", 10.0}})["type"], "WELD_RECIPE_ACK");

    // Arm SHADOW_CANARY in MANUAL_T1 with weld_arc_locked_off=true & cap=100%
    auto arm_sh = DispatchJson(d2isp, "ARM_VLA_STREAM", {{"lane", "SHADOW_CANARY"}, {"weld_arc_locked_off", true}, {"trusted_authority_cap_pct", 100}});
    ASSERT_EQ(arm_sh["type"], "VLA_STREAM_ARMED") << arm_sh.dump();
    EXPECT_FALSE(arm_sh["payload"]["vla_pull_endpoint"].get<std::string>().empty());
    EXPECT_FALSE(arm_sh["payload"]["vla_pub_endpoint"].get<std::string>().empty());

    // WELD_ARC_START MUST be blocked BEFORE WeldWorkflowCoordinator!
    auto wblk = DispatchJson(d2isp, "WELD_ARC_START", {{"dry_run", true}});
    EXPECT_EQ(wblk["type"], "ERROR");
    EXPECT_EQ(wblk["payload"]["error_code"], "MODE_FORBIDDEN");
    EXPECT_EQ(wblk["payload"]["detail"], "vla_stream_weld_arc_locked_off");
    EXPECT_EQ(w2.ProcessController().State(), robotcontroller::welding::WeldState::IDLE);

    // Promote SHADOW_CANARY -> home -> AUTO -> ACTIVE_LEAF_SKILL (reusing endpoints!)
    ASSERT_EQ(DispatchJson(d2isp, "START_HOMING")["type"], "HOMING_STATE");
    ASSERT_EQ(run2.RunUntilSettled(1000ULL), MotionStatus::OK);
    ASSERT_TRUE(run2.IsHomed());
    ASSERT_EQ(DispatchJson(d2isp, "SET_OPERATION_MODE", {{"mode", "AUTO"}})["type"], "OPERATION_MODE_CHANGED");
    auto arm_act = DispatchJson(d2isp, "ARM_VLA_STREAM", {{"lane", "ACTIVE_LEAF_SKILL"}, {"operator_confirmed", true}, {"weld_arc_locked_off", true}, {"trusted_authority_cap_pct", 100}});
    ASSERT_EQ(arm_act["type"], "VLA_STREAM_ARMED") << arm_act.dump();
    EXPECT_EQ(arm_act["payload"]["vla_pull_endpoint"], arm_sh["payload"]["vla_pull_endpoint"]);
    EXPECT_EQ(arm_act["payload"]["trusted_authority_cap_pct"], 100);
    EXPECT_TRUE(ctx2.IsVlaStreamActive());

    // WELD_ARC_START still blocked, conflicting motion blocked with BUSY, and Flywheel busy callback active
    EXPECT_EQ(DispatchJson(d2isp, "WELD_ARC_START", {{"dry_run", false}})["payload"]["error_code"], "MODE_FORBIDDEN");
    EXPECT_EQ(DispatchJson(d2isp, "SET_OPERATION_MODE", {{"mode", "MANUAL_T1"}})["payload"]["error_code"], "BUSY");
    EXPECT_EQ(DispatchJson(d2isp, "ROLLBACK_MODEL", {{"operator_confirmed", true}, {"reason", "test_busy"}})["payload"]["error_code"], "BUSY");

    // STATUS payload contains augmented VLA fields
    auto st = DispatchJson(d2isp, "GET_STATUS");
    EXPECT_EQ(st["payload"]["vla_stream_lane"], "ACTIVE_LEAF_SKILL");
    EXPECT_TRUE(st["payload"]["vla_weld_arc_locked_off"].get<bool>());

    // JOG_STOP triggers STOP 2 smoothly -> STANDSTILL -> IDLE
    auto jst = DispatchJson(d2isp, "JOG_STOP");
    EXPECT_EQ(jst["type"], "JOG_STOP_ACK");
    EXPECT_EQ(run2.State(), RunnerState::STOPPING_HOLD);
    ASSERT_EQ(run2.RunUntilSettled(500ULL), MotionStatus::OK);
    EXPECT_EQ(run2.State(), RunnerState::IDLE);
    EXPECT_FALSE(ctx2.IsVlaStreamActive());
    ASSERT_EQ(DispatchJson(d2isp, "DISARM_VLA_STREAM")["type"], "VLA_STREAM_DISARMED");

    // STOP_JOB also intercepts cleanly with JOB_STOPPED -> STOPPING_HOLD -> StepStop2 -> IDLE
    auto arm_sj = DispatchJson(d2isp, "ARM_VLA_STREAM", {{"lane", "ACTIVE_LEAF_SKILL"}, {"operator_confirmed", true}});
    ASSERT_EQ(arm_sj["type"], "VLA_STREAM_ARMED");
    auto sjb = DispatchJson(d2isp, "STOP_JOB");
    EXPECT_EQ(sjb["type"], "JOB_STOPPED");
    EXPECT_EQ(run2.State(), RunnerState::STOPPING_HOLD);
    ASSERT_EQ(run2.RunUntilSettled(500ULL), MotionStatus::OK);
    EXPECT_EQ(run2.State(), RunnerState::IDLE);
    ASSERT_EQ(DispatchJson(d2isp, "DISARM_VLA_STREAM")["type"], "VLA_STREAM_DISARMED");

    // Active valid containment zone -> UpdateWorkspaceZones passes & 1 kHz CBF enforces boundary
    std::array<double, 3> cur_tcp{}, cur_rpy{};
    ASSERT_TRUE(ComputeAuthoritativeTcpPose11(run2.Package(), jm2.ActiveToolSnapshot(), run2.CurrentAllJointPositions(), cur_tcp, cur_rpy));
    robotcore::safety::WorkspaceZoneSetPod tight_z{};
    tight_z.cartesian_count = 1u;
    tight_z.cartesian[0] = {1u, robotcore::safety::ZoneMode::OUTSIDE_STOP, false, {}, {0, 0, 0}, {0, 0, 0},
                            {cur_tcp[0] - 500.0, cur_tcp[1] - 500.0, cur_tcp[2] - 500.0},
                            {cur_tcp[0] + 500.0, cur_tcp[1] + 20.0, cur_tcp[2] + 500.0}};
    ctx2.Positioner()->ActiveZones() = tight_z;
    auto zok = DispatchJson(d2isp, "ARM_VLA_STREAM", {{"lane", "ACTIVE_LEAF_SKILL"}, {"operator_confirmed", true}});
    ASSERT_EQ(zok["type"], "VLA_STREAM_ARMED") << zok.dump();
    auto zpkt = MakeValidChunk(zok["payload"]["session_epoch"].get<uint64_t>(), 1ULL, run2.CurrentTimeNs(), 6u, run2.CurrentAllJointPositions(), 0.015, 20u, 20u, 20000000u);
    ASSERT_TRUE(ctx2.VlaMod()->Engine().WriterGate().TryWriteChunk(zpkt));
    for (int t = 0; t < 40; ++t) ASSERT_EQ(run2.StepCycle(), MotionStatus::OK);
    EXPECT_EQ(ctx2.VlaMod()->Engine().Telemetry().reject_ticks, 0ULL);
    ASSERT_EQ(DispatchJson(d2isp, "DISARM_VLA_STREAM")["type"], "VLA_STREAM_DISARMED");
    ASSERT_EQ(run2.RunUntilSettled(1000ULL), MotionStatus::OK);
    ASSERT_EQ(DispatchJson(d2isp, "DISARM_VLA_STREAM")["type"], "VLA_STREAM_DISARMED");

    // Active keep-out zone containing current TCP -> fail-closed pre-arm
    robotcore::safety::WorkspaceZoneSetPod bad_z{};
    bad_z.cartesian_count = 1u;
    bad_z.cartesian[0] = {1u, robotcore::safety::ZoneMode::INSIDE_STOP, true, {}, {0, 0, 0}, {0, 0, 0}, {-3000, -3000, -3000}, {3000, 3000, 3000}};
    ctx2.Positioner()->ActiveZones() = bad_z;
    auto zrej = DispatchJson(d2isp, "ARM_VLA_STREAM", {{"lane", "ACTIVE_LEAF_SKILL"}, {"operator_confirmed", true}});
    EXPECT_EQ(zrej["type"], "ERROR");
    EXPECT_EQ(zrej["payload"]["detail"], "vla_engine_arm_failed");

    // Invalid corrupted zone geometry (min > max) -> fail-closed pre-arm
    bad_z.cartesian[0].min_xyz_mm = {100.0, 100.0, 100.0};
    bad_z.cartesian[0].max_xyz_mm = {-100.0, -100.0, -100.0};
    ctx2.Positioner()->ActiveZones() = bad_z;
    auto zinv = DispatchJson(d2isp, "ARM_VLA_STREAM", {{"lane", "ACTIVE_LEAF_SKILL"}, {"operator_confirmed", true}});
    EXPECT_EQ(zinv["type"], "ERROR");
    EXPECT_EQ(zinv["payload"]["detail"], "vla_engine_arm_failed");

    // Pending operator gate (mock via Autonomy bead reject latch or scan pending flag) -> fail-closed
    ctx2.Positioner()->ActiveZones() = {};
    ctx2.AccessCell().has_pending_scan = true;
    auto prej = DispatchJson(d2isp, "ARM_VLA_STREAM", {{"lane", "ACTIVE_LEAF_SKILL"}, {"operator_confirmed", true}});
    EXPECT_EQ(prej["type"], "ERROR");
    EXPECT_EQ(prej["payload"]["detail"], "proposal_pending_operator_review");
    ctx2.AccessCell().has_pending_scan = false;

    // Weld process not IDLE (in PREFLOW/POSTFLOW while runner settles to IDLE) -> pre-arm MUST reject BUSY
    robotcore::trajectory::JointPtp6Plan ptp6{};
    auto q_goal6 = run2.CurrentJointPositions(); q_goal6[0] += 0.05;
    ASSERT_EQ(robotcore::trajectory::PlanJointPtp6(run2.AutoLimits(), {run2.CurrentJointPositions(), q_goal6, 0.5}, ptp6), robotcore::trajectory::Ptp6PlanStatus::OK);
    ASSERT_EQ(run2.StartPlannedTrajectory(ptp6, "weld-pre"), MotionStatus::OK);
    ASSERT_EQ(DispatchJson(d2isp, "WELD_ARC_START", {{"dry_run", true}})["type"], "WELD_STATE");
    ASSERT_EQ(run2.RequestHoldStop("stop-for-postflow"), MotionStatus::OK);
    ASSERT_EQ(run2.RunUntilSettled(1000ULL), MotionStatus::OK);
    ASSERT_EQ(run2.State(), RunnerState::IDLE);
    EXPECT_NE(w2.ProcessController().State(), robotcontroller::welding::WeldState::IDLE);
    auto war = DispatchJson(d2isp, "ARM_VLA_STREAM", {{"lane", "ACTIVE_LEAF_SKILL"}, {"operator_confirmed", true}});
    EXPECT_EQ(war["type"], "ERROR");
    EXPECT_EQ(war["payload"]["detail"], "weld_process_not_idle_or_arc_active");
    ASSERT_EQ(DispatchJson(d2isp, "WELD_ARC_STOP")["type"], "WELD_STATE");
}

// ============================================================================
// GROUP 2: PROPERTY TESTS (1 KHZ 5A/5B CONTACT WALL, SHADOW 0-WRITE, 0-HEAP)
// ============================================================================

TEST(V6U6AServoStreamVlaR3, Property_ShadowCanaryZeroShmWriteAndZeroMotion) {
    SimulatedFeedbackPort fb;
    MotionSimRunner runner(fb);
    ASSERT_EQ(runner.LoadRobotPackageFromFile(FixturePath("robot_package_e2_valid.yaml")), MotionStatus::OK);
    const auto q0 = runner.CurrentAllJointPositions();
    auto eng = std::make_unique<VlaServoStreamEngine>();
    VlaStreamConfig cfg{}; cfg.lane = VlaExecutionLane::SHADOW_CANARY;
    ASSERT_TRUE(eng->Arm(runner.Package(), cfg, q0));
    EXPECT_EQ(eng->WriterGate().Lane(), VlaExecutionLane::SHADOW_CANARY);
    EXPECT_EQ(eng->WriterGate().Ring().write_idx.load(), 0u);

    const uint64_t ep = eng->Telemetry().session_epoch;
    for (uint64_t k = 1; k <= 500; ++k) {
        auto pkt = MakeValidChunk(ep, k, runner.CurrentTimeNs(), 6u, q0, 0.005);
        EXPECT_FALSE(eng->WriterGate().TryWriteChunk(pkt));
    }
    EXPECT_EQ(eng->WriterGate().Ring().write_idx.load(), 0u);
    EXPECT_EQ(eng->WriterGate().PushedChunks(), 0ULL);
    EXPECT_EQ(eng->WriterGate().BlockedShadowWrites(), 500ULL);
    EXPECT_EQ(runner.State(), RunnerState::IDLE);
    EXPECT_EQ(runner.CurrentAllJointPositions(), q0);
}

TEST(V6U6AServoStreamVlaR3, Property_1kHzContactWallBranch5A_5B_AndZeroHeapTrap) {
    // Self-test 4-overload heap trap
    {
        HeapTrapGuard hg;
        int* a = new int(1); delete a;
        int* b = new int[4]; delete[] b;
        auto* c = new Aligned64Probe(); delete c;
        auto* d = new Aligned64Probe[2]; delete[] d;
        ASSERT_GE(hg.Count(), 4ULL);
    }

    // --- Branch 5A (6R DH) against HardSteel ContactWallBench + 0-heap Step1ms ---
    {
        SimulatedFeedbackPort fb;
        MotionSimRunner runner(fb);
        ASSERT_EQ(runner.LoadRobotPackageFromFile(FixturePath("robot_package_e2_valid.yaml")), MotionStatus::OK);
        ASSERT_EQ(runner.SetOperationMode(OperationMode::AUTO), MotionStatus::OK);
        const auto q0 = runner.CurrentAllJointPositions();
        std::array<double, 3> tcp0{}, rpy0{};
        ASSERT_TRUE(ComputeAuthoritativeTcpPose11(runner.Package(), {"welding_torch", "base", runner.Package().safety.tcp_xyz_mm, runner.Package().safety.tcp_rpy_rad}, q0, tcp0, rpy0));

        VlaStreamConfig cfg{};
        cfg.lane = VlaExecutionLane::ACTIVE_LEAF_SKILL;
        cfg.branch = VlaControlBranch::BRANCH_5A_CARTESIAN_FDCC_CBF;
        cfg.enable_contact_wall = true;
        cfg.contact_wall = simulator::ContactWallConfig::HardSteel();
        cfg.contact_wall.wall_point_m = {tcp0[0] * 1.0e-3, tcp0[1] * 1.0e-3, (tcp0[2] - 0.10) * 1.0e-3};
        cfg.contact_wall.wall_normal = {0.0, 0.0, 1.0};

        auto eng = std::make_unique<VlaServoStreamEngine>();
        ASSERT_TRUE(eng->Arm(runner.Package(), cfg, q0));
        ASSERT_EQ(runner.StartVlaStream(*eng, "5a-wall"), MotionStatus::OK);
        const uint64_t ep = eng->Telemetry().session_epoch;

        bool saw_contact = false;
        double max_fz = 0.0;
        {
            HeapTrapGuard hg;
            for (int tick = 0; tick < 250; ++tick) {
                if (tick % 20 == 0 && tick < 160) {
                    // Desired +12 N wall reaction force along +Z pushes TCP -Z into hard steel wall; FDCC + CBF keep force bounded
                    auto pkt = MakeValidChunk(ep, static_cast<uint64_t>(tick / 20 + 1), runner.CurrentTimeNs(), 6u, q0, 0.0002, 20u, 20u, 20000000u, 250000000ULL, true, 12.0f, 0x04u, VLA_FRAME_BASE);
                    ASSERT_TRUE(eng->WriterGate().TryWriteChunk(pkt));
                }
                if (tick == 180) eng->RequestStop2("wall_stop2");
                ASSERT_EQ(runner.StepCycle(), MotionStatus::OK);
                const auto tel = eng->Telemetry();
                if (tel.contact_in_contact) saw_contact = true;
                max_fz = std::max(max_fz, std::fabs(tel.contact_normal_force_n));
                ASSERT_FALSE(tel.contact_overload_latched);
                ASSERT_EQ(tel.reject_ticks, 0ULL);
                if (runner.State() == RunnerState::IDLE) break;
            }
            EXPECT_EQ(hg.Count(), 0ULL);
        }
        ASSERT_EQ(runner.RunUntilSettled(1000ULL), MotionStatus::OK);
        EXPECT_EQ(runner.State(), RunnerState::IDLE);
        EXPECT_TRUE(saw_contact);
        EXPECT_GT(max_fz, 1.0);
        EXPECT_GT(eng->Telemetry().tank_energy_j, 0.0);
    }

    // --- Branch 5B (5-DOF PPPRR) against CompliantPad ContactWallBench + FT_OVERLOAD fail-closed STOP 2 ---
    {
        SimulatedFeedbackPort fb;
        MotionSimRunner runner(fb);
        ASSERT_EQ(runner.LoadRobotPackageFromFile(FixturePath("ndof_gantry_ppprr_5dof.yaml")), MotionStatus::OK);
        ASSERT_EQ(runner.SetOperationMode(OperationMode::AUTO), MotionStatus::OK);
        const auto q0 = runner.CurrentAllJointPositions();
        std::array<double, 3> tcp0{}, rpy0{};
        ASSERT_TRUE(ComputeAuthoritativeTcpPose11(runner.Package(), {"welding_torch", "base", runner.Package().safety.tcp_xyz_mm, runner.Package().safety.tcp_rpy_rad}, q0, tcp0, rpy0));

        VlaStreamConfig cfg{};
        cfg.lane = VlaExecutionLane::ACTIVE_LEAF_SKILL;
        cfg.branch = VlaControlBranch::BRANCH_5B_JOINT_FDCC_OSCBF;
        cfg.enable_contact_wall = true;
        cfg.contact_wall = simulator::ContactWallConfig::CompliantPad();
        cfg.contact_wall.wall_point_m = {tcp0[0] * 1.0e-3, tcp0[1] * 1.0e-3, (tcp0[2] - 0.30) * 1.0e-3};
        cfg.contact_wall.wall_normal = {0.0, 0.0, 1.0};

        auto eng = std::make_unique<VlaServoStreamEngine>();
        ASSERT_TRUE(eng->Arm(runner.Package(), cfg, q0));
        ASSERT_EQ(runner.StartVlaStream(*eng, "5b-wall"), MotionStatus::OK);
        const uint64_t ep = eng->Telemetry().session_epoch;

        bool saw_contact = false;
        for (int tick = 0; tick < 120; ++tick) {
            if (tick % 20 == 0) {
                auto pkt = MakeValidChunk(ep, static_cast<uint64_t>(tick / 20 + 1), runner.CurrentTimeNs(), 5u, q0, 0.0005, 20u, 15u, 20000000u, 250000000ULL, true, 10.0f, 0x04u, VLA_FRAME_BASE);
                for (uint16_t k = 0; k < 15u; ++k) pkt.wp[k].q[2] = q0[2] + 0.0003 * static_cast<double>(k + 1u);  // gz_mast axis [0,0,-1] -> +q2 moves TCP -Z into wall
                pkt.meta.crc32 = simulator::ComputeVlaChunkCrc32c(pkt);
                ASSERT_TRUE(eng->WriterGate().TryWriteChunk(pkt));
            }
            ASSERT_EQ(runner.StepCycle(), MotionStatus::OK);
            if (eng->Telemetry().contact_in_contact) saw_contact = true;
            ASSERT_FALSE(eng->Telemetry().contact_overload_latched);
            ASSERT_EQ(eng->Telemetry().reject_ticks, 0ULL);
        }
        EXPECT_TRUE(saw_contact);

        // Inject FT_OVERLOAD -> MUST immediately trigger STOP 2 and settle safely to IDLE
        FtWrenchFeedbackV1 ov{};
        ov.header = {FT_MAGIC_V1, VLA_ABI_VERSION_V1, sizeof(ov), 0u};
        ov.seq = 99999u; ov.status_flags = FT_STATUS_VALID | FT_STATUS_OVERLOAD; ov.ts_ns = runner.CurrentTimeNs() + 1000000ULL;
        ov.wrench_tcp_comp_n_nm[2] = 500.0;
        eng->InjectExternalFt(ov);
        ASSERT_EQ(runner.StepCycle(), MotionStatus::OK);
        EXPECT_EQ(runner.State(), RunnerState::STOPPING_HOLD);
        eng->ClearExternalFt();
        ASSERT_EQ(runner.RunUntilSettled(1000ULL), MotionStatus::OK);
        EXPECT_EQ(runner.State(), RunnerState::IDLE);
        EXPECT_EQ(eng->Telemetry().last_reject_reason, simulator::VlaRejectReason::FtFaultOrOverload);
    }
}

// ============================================================================
// GROUP 3: FUZZ TESTS (>= 10,000 ADVERSARIAL PACKETS & MALFORMED FRAMES)
// ============================================================================

TEST(V6U6AServoStreamVlaR3, Fuzz_10500MalformedAndAdversarialPacketsFailClosed) {
    SimulatedFeedbackPort fb;
    MotionSimRunner runner(fb);
    ASSERT_EQ(runner.LoadRobotPackageFromFile(FixturePath("robot_package_e2_valid.yaml")), MotionStatus::OK);
    ASSERT_EQ(runner.SetOperationMode(OperationMode::AUTO), MotionStatus::OK);
    const auto q0 = runner.CurrentAllJointPositions();

    auto eng = std::make_unique<VlaServoStreamEngine>();
    VlaStreamConfig cfg{};
    cfg.lane = VlaExecutionLane::ACTIVE_LEAF_SKILL;
    cfg.policy.trusted_authority_cap_pct = 20u;
    cfg.policy.require_crc32 = true;

    XorShift64 rng{0x6A09E667F3BCC908ULL};
    uint64_t total_accepted_bad = 0ULL;
    uint64_t stop2_triggered = 0ULL;

    for (int k = 0; k < 10500; ++k) {
        if (k < 200) {
            // Live engine + MotionSimRunner cycle for first 200 diverse adversarial mutations
            ASSERT_TRUE(eng->Arm(runner.Package(), cfg, q0));
            ASSERT_EQ(runner.StartVlaStream(*eng, "fuzz"), MotionStatus::OK);
            const uint64_t ep = eng->Telemetry().session_epoch;
            const uint64_t now = runner.CurrentTimeNs();
            auto pkt = MakeValidChunk(ep, 1ULL, now, 6u, q0, 0.001);
            switch (k % 12) {
                case 0: pkt.meta.header.magic ^= 1u; break;
                case 1: pkt.meta.crc32 ^= 0x12345678u; break;
                case 2: pkt.meta.session_epoch = ep + 1ULL; pkt.meta.crc32 = simulator::ComputeVlaChunkCrc32c(pkt); break;
                case 3: pkt.meta.chunk_id = 0ULL; pkt.meta.crc32 = simulator::ComputeVlaChunkCrc32c(pkt); break;
                case 4: pkt.meta.t_publish_ns = now + 50000000ULL; pkt.meta.crc32 = simulator::ComputeVlaChunkCrc32c(pkt); break;
                case 5: pkt.meta.t_obs_ns = (now > 500000000ULL) ? (now - 500000000ULL) : 0ULL; pkt.meta.crc32 = simulator::ComputeVlaChunkCrc32c(pkt); break;
                case 6: pkt.meta.lease_expiry_ns = now; pkt.meta.crc32 = simulator::ComputeVlaChunkCrc32c(pkt); break;
                case 7: pkt.meta.authority_pct = 21u; pkt.meta.crc32 = simulator::ComputeVlaChunkCrc32c(pkt); break;
                case 8: pkt.meta.active_joints = 5u; pkt.meta.crc32 = simulator::ComputeVlaChunkCrc32c(pkt); break;
                case 9: pkt.wp[0].q[0] = std::numeric_limits<double>::quiet_NaN(); pkt.meta.crc32 = simulator::ComputeVlaChunkCrc32c(pkt); break;
                case 10: pkt.wp[0].q[7] = 1.0e-6; pkt.meta.crc32 = simulator::ComputeVlaChunkCrc32c(pkt); break;
                default: pkt.wp[25].q[0] = 0.01; pkt.meta.crc32 = simulator::ComputeVlaChunkCrc32c(pkt); break;
            }
            ASSERT_TRUE(eng->WriterGate().TryWriteChunk(pkt));
            ASSERT_EQ(runner.StepCycle(), MotionStatus::OK);
            ASSERT_EQ(runner.RunUntilSettled(100ULL), MotionStatus::OK);
            EXPECT_EQ(runner.State(), RunnerState::IDLE);
            const auto tel = eng->Telemetry();
            total_accepted_bad += tel.accepted_chunks;
            if (tel.last_reject_reason != simulator::VlaRejectReason::None) ++stop2_triggered;
        } else {
            // Fast 10,300-case random byte/field adversarial fuzz against ValidateVlaChunkPacket & CRC-32C
            VlaChunkPacketV1 pkt{};
            auto* raw = reinterpret_cast<uint8_t*>(&pkt);
            if (k % 2 == 0) {
                for (std::size_t b = 0; b < 128u; ++b) raw[b] = static_cast<uint8_t>(rng.Next() & 0xFFu);
                for (std::size_t b = 0; b < 64u; ++b) raw[128u + b] = static_cast<uint8_t>(rng.Next() & 0xFFu);
            } else {
                pkt = MakeValidChunk(7ULL, 10ULL, 500000000ULL, 6u, q0, 0.001);
                const std::size_t off = static_cast<std::size_t>(rng.Next() % sizeof(VlaChunkPacketV1));
                raw[off] ^= static_cast<uint8_t>(1u << (rng.Next() & 7u));
            }
            const auto rr = simulator::ValidateVlaChunkPacket(pkt, cfg.policy, 7ULL, 9ULL, 500000000ULL);
            if (rr == simulator::VlaRejectReason::None) ++total_accepted_bad;
        }
    }
    EXPECT_EQ(total_accepted_bad, 0ULL);
    EXPECT_EQ(stop2_triggered, 200ULL);
}

// ============================================================================
// GROUP 4: TIMING (1 KHZ) + 2-THREAD SPSC + LIVE ZMQ DAEMON LAN E2E
// ============================================================================

TEST(V6U6AServoStreamVlaR3, Timing_1kHzChainAndTwoThreadSpscStress) {
    SimulatedFeedbackPort fb;
    MotionSimRunner runner(fb);
    ASSERT_EQ(runner.LoadRobotPackageFromFile(FixturePath("robot_package_e2_valid.yaml")), MotionStatus::OK);
    ASSERT_EQ(runner.SetOperationMode(OperationMode::AUTO), MotionStatus::OK);
    const auto q0 = runner.CurrentAllJointPositions();
    auto eng = std::make_unique<VlaServoStreamEngine>();
    VlaStreamConfig cfg{};
    cfg.lane = VlaExecutionLane::ACTIVE_LEAF_SKILL;
    cfg.branch = VlaControlBranch::BRANCH_5A_CARTESIAN_FDCC_CBF;
    cfg.policy.max_lease_ns = 1000000000ULL;
    cfg.policy.max_silence_ns = 1000000000ULL;
    cfg.policy.max_obs_age_ns = 1000000000ULL;
    ASSERT_TRUE(eng->Arm(runner.Package(), cfg, q0));
    ASSERT_EQ(runner.StartVlaStream(*eng, "timing-spsc"), MotionStatus::OK);
    const uint64_t ep = eng->Telemetry().session_epoch;

    // 2-thread SPSC producer pushing valid chunks while consumer runs 2000 1 kHz steps (barrier-synced start, 0 flake)
    std::atomic<uint64_t> sim_clock_pub{runner.CurrentTimeNs()};
    std::atomic<uint64_t> last_prod_ts{0ULL};
    std::atomic<bool> stop_prod{false};
    std::thread prod([&]() {
        uint64_t cid = 0ULL;
        while (!stop_prod.load(std::memory_order_acquire)) {
            const uint64_t ts = sim_clock_pub.load(std::memory_order_acquire);
            auto pkt = MakeValidChunk(ep, ++cid, ts, 6u, q0, 0.0005 * std::sin(static_cast<double>(cid) * 0.05), 20u, 20u, 20000000u, 1000000000ULL);
            if (eng->WriterGate().TryWriteChunk(pkt)) last_prod_ts.store(ts, std::memory_order_release);
            std::this_thread::yield();
        }
    });

    // Barrier: wait until producer has pushed chunk cid>=1 BEFORE entering the 2000-tick timed loop
    const auto push_dl = std::chrono::steady_clock::now() + std::chrono::milliseconds(2000);
    while (eng->WriterGate().PushedChunks() < 1ULL && std::chrono::steady_clock::now() < push_dl) std::this_thread::yield();
    ASSERT_GE(eng->WriterGate().PushedChunks(), 1ULL);

    std::vector<double> step_us;
    step_us.reserve(2000u);
    for (int t = 0; t < 2000; ++t) {
        if (t > 0 && (t % 200) == 0) {
            // Keep producer fresh in simulated time without disturbing per-tick StepCycle timing
            const uint64_t need_ts = runner.CurrentTimeNs() - 250000000ULL;
            const auto wdl = std::chrono::steady_clock::now() + std::chrono::milliseconds(500);
            while (last_prod_ts.load(std::memory_order_acquire) < need_ts && std::chrono::steady_clock::now() < wdl) std::this_thread::yield();
        }
        const auto t0 = std::chrono::steady_clock::now();
        ASSERT_EQ(runner.StepCycle(), MotionStatus::OK);
        const auto t1 = std::chrono::steady_clock::now();
        sim_clock_pub.store(runner.CurrentTimeNs(), std::memory_order_release);
        step_us.push_back(static_cast<double>(std::chrono::duration_cast<std::chrono::nanoseconds>(t1 - t0).count()) * 1.0e-3);
        ASSERT_EQ(eng->Telemetry().reject_ticks, 0ULL);
    }
    EXPECT_EQ(eng->Phase(), VlaStreamPhase::STREAMING);
    EXPECT_GT(eng->Telemetry().accepted_chunks, 0ULL);
    stop_prod.store(true, std::memory_order_release);
    prod.join();

    ASSERT_EQ(runner.RequestHoldStop("timing_done"), MotionStatus::OK);
    ASSERT_EQ(runner.RunUntilSettled(1000ULL), MotionStatus::OK);
    EXPECT_EQ(runner.State(), RunnerState::IDLE);
    EXPECT_GT(eng->Telemetry().accepted_chunks, 0ULL);

    const double p50 = Percentile(step_us, 0.50);
    const double p99 = Percentile(step_us, 0.99);
    std::cout << "[V6_U6A_1KHZ_TIMING_US] samples=2000 p50=" << p50 << " p99=" << p99 << "\n";
    EXPECT_LT(p50, 250.0);
    EXPECT_LT(p99, 1000.0);
}

TEST(V6U6AServoStreamVlaR3, LiveZmqDaemonHost_Shadow_Active_Drop_Stale_Tamper_AndShutdown) {
    const fs::path scratch = MakeScratch("live_zmq");
    const fs::path pkgs = scratch / "pkgs", jobs_dir = scratch / "jobs", tools_dir = scratch / "tools", data_root = scratch / "data";
    fs::create_directories(pkgs); fs::create_directories(jobs_dir); fs::create_directories(tools_dir); fs::create_directories(data_root);
    fs::copy_file(FixturePath("robot_package_e2_valid.yaml"), pkgs / "r6.yaml");

    ControllerDaemonConfig dcfg{};
    dcfg.rep_endpoint = "tcp://127.0.0.1:0";
    dcfg.pub_endpoint = "tcp://127.0.0.1:0";
    dcfg.packages_dir = pkgs;
    dcfg.jobs_dir = jobs_dir;
    dcfg.tools_dir = tools_dir;
    dcfg.data_root = data_root;
    dcfg.session_id = "v6u6a_live_sess";
    dcfg.operator_id = "op_vla";
    dcfg.initial_model_id = "r6";
    dcfg.cycle_sleep_us = 1000u;
    dcfg.d1_decimation_stride = 1u;

    ControllerDaemonHost daemon(dcfg);
    ASSERT_EQ(daemon.StartAsync(), DaemonStatus::OK);
    ASSERT_FALSE(daemon.BoundRepEndpoint().empty());

    zmq::context_t cctx(1);
    zmq::socket_t req(cctx, zmq::socket_type::req);
    req.set(zmq::sockopt::linger, 0); req.set(zmq::sockopt::rcvtimeo, 3000); req.set(zmq::sockopt::sndtimeo, 3000);
    req.connect(daemon.BoundRepEndpoint());

    // (a) SHADOW_CANARY: bind PULL/PUB, receive VLA_OBSERVATION, send malformed + valid packets -> 0 SHM writes, 0 motion
    auto r_sh = SendReq(req, "ARM_VLA_STREAM", {{"lane", "SHADOW_CANARY"}, {"weld_arc_locked_off", true}, {"trusted_authority_cap_pct", 80}}, "arm-sh");
    ASSERT_EQ(r_sh["type"], "VLA_STREAM_ARMED") << r_sh.dump();
    const std::string pull_ep = r_sh["payload"]["vla_pull_endpoint"].get<std::string>();
    const std::string pub_ep = r_sh["payload"]["vla_pub_endpoint"].get<std::string>();
    ASSERT_FALSE(pull_ep.empty()); ASSERT_FALSE(pub_ep.empty());

    zmq::socket_t sub(cctx, zmq::socket_type::sub);
    sub.set(zmq::sockopt::linger, 0); sub.set(zmq::sockopt::subscribe, ""); sub.set(zmq::sockopt::rcvtimeo, 2000);
    sub.connect(pub_ep);

    zmq::socket_t push(cctx, zmq::socket_type::push);
    push.set(zmq::sockopt::linger, 0); push.set(zmq::sockopt::sndtimeo, 2000);
    push.connect(pull_ep);

    auto recv_obs = [&](nlohmann::json& out_obs) -> bool {
        // Drain to latest observation within 1.5 s
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(1500);
        bool got = false;
        while (std::chrono::steady_clock::now() < deadline) {
            zmq::message_t m;
            if (sub.recv(m, zmq::recv_flags::dontwait).has_value()) {
                auto j = nlohmann::json::parse(std::string(static_cast<const char*>(m.data()), m.size()), nullptr, false);
                if (!j.is_discarded() && j.value("type", "") == "VLA_OBSERVATION") { out_obs = std::move(j); got = true; }
            } else if (got) return true;
            else std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        return got;
    };

    nlohmann::json obs{};
    ASSERT_TRUE(recv_obs(obs));
    EXPECT_EQ(obs["lane"], "SHADOW_CANARY");
    EXPECT_GT(obs["obs_ts_ns"].get<uint64_t>(), 0ULL);

    // Send 5 wrong-size frames + 3 multipart frames + 6 valid 20,608 B chunks in SHADOW_CANARY
    for (int i = 0; i < 5; ++i) { std::string bad(128u, 'X'); ASSERT_TRUE(push.send(zmq::buffer(bad), zmq::send_flags::none).has_value()); }
    for (int i = 0; i < 3; ++i) {
        std::string f1(16u, 'A'), f2(16u, 'B');
        ASSERT_TRUE(push.send(zmq::buffer(f1), zmq::send_flags::sndmore).has_value());
        ASSERT_TRUE(push.send(zmq::buffer(f2), zmq::send_flags::none).has_value());
    }
    std::array<double, 11> q0{};
    for (std::size_t i = 0; i < 11u; ++i) q0[i] = obs["q11"][i].get<double>();
    for (int i = 0; i < 6; ++i) {
        auto pkt = MakeValidChunk(obs["session_epoch"].get<uint64_t>(), static_cast<uint64_t>(i + 1), obs["obs_ts_ns"].get<uint64_t>(), 6u, q0, 0.002, 80u);
        ASSERT_TRUE(push.send(zmq::buffer(&pkt, sizeof(pkt)), zmq::send_flags::none).has_value());
    }
    nlohmann::json st_sh{};
    const auto sh_dl = std::chrono::steady_clock::now() + std::chrono::milliseconds(1500);
    while (std::chrono::steady_clock::now() < sh_dl) {
        st_sh = SendReq(req, "GET_VLA_STREAM_STATE", nlohmann::json::object(), "st-sh");
        if (st_sh["payload"]["malformed_lan_frames"].get<uint64_t>() >= 8ULL &&
            st_sh["payload"]["blocked_shadow_writes"].get<uint64_t>() >= 6ULL) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    EXPECT_EQ(st_sh["payload"]["malformed_lan_frames"].get<uint64_t>(), 8ULL);
    EXPECT_EQ(st_sh["payload"]["blocked_shadow_writes"].get<uint64_t>(), 6ULL);
    EXPECT_EQ(st_sh["payload"]["pushed_chunks"].get<uint64_t>(), 0ULL);
    EXPECT_EQ(st_sh["payload"]["runner_state"], "IDLE");
    EXPECT_EQ(SendReq(req, "WELD_ARC_START", {{"dry_run", true}}, "wb-sh")["payload"]["error_code"], "MODE_FORBIDDEN");

    // (b) Home in MANUAL_T1 -> Promote AUTO -> ACTIVE_LEAF_SKILL -> stream valid echoing obs_ts_ns -> then LAN drop -> STOP 2
    ASSERT_EQ(SendReq(req, "START_HOMING", nlohmann::json::object(), "home-req")["type"], "HOMING_STATE");
    const auto home_dl = std::chrono::steady_clock::now() + std::chrono::milliseconds(3000);
    nlohmann::json st_home{};
    while (std::chrono::steady_clock::now() < home_dl) {
        st_home = SendReq(req, "GET_STATUS", nlohmann::json::object(), "st-home");
        if (st_home["payload"].value("is_homed", false) && st_home["payload"].value("runner_state", "") == "IDLE") break;
        std::this_thread::sleep_for(std::chrono::milliseconds(15));
    }
    ASSERT_TRUE(st_home["payload"].value("is_homed", false)) << st_home.dump();
    ASSERT_EQ(SendReq(req, "SET_OPERATION_MODE", {{"mode", "AUTO"}}, "mode-auto")["type"], "OPERATION_MODE_CHANGED");
    auto r_act = SendReq(req, "ARM_VLA_STREAM", {
        {"lane", "ACTIVE_LEAF_SKILL"}, {"operator_confirmed", true}, {"weld_arc_locked_off", true},
        {"trusted_authority_cap_pct", 80}, {"max_lease_ms", 180}, {"max_silence_ms", 120}, {"max_obs_age_ms", 250}}, "arm-act");
    ASSERT_EQ(r_act["type"], "VLA_STREAM_ARMED") << r_act.dump();
    const uint64_t ep1 = r_act["payload"]["session_epoch"].get<uint64_t>();

    for (uint64_t cid = 1; cid <= 6; ++cid) {
        ASSERT_TRUE(recv_obs(obs));
        const uint64_t obs_ts = obs["obs_ts_ns"].get<uint64_t>();
        auto pkt = MakeValidChunk(ep1, cid, obs_ts, 6u, q0, 0.0012 * static_cast<double>(cid), 80u, 20u, 20000000u, 180000000ULL);
        ASSERT_TRUE(push.send(zmq::buffer(&pkt, sizeof(pkt)), zmq::send_flags::none).has_value());
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    auto st_run = SendReq(req, "GET_VLA_STREAM_STATE", nlohmann::json::object(), "st-run");
    EXPECT_GE(st_run["payload"]["accepted_chunks"].get<uint64_t>(), 3ULL);
    EXPECT_EQ(st_run["payload"]["reject_ticks"].get<uint64_t>(), 0ULL);

    // (c) LAN Drop: stop sending chunks -> daemon triggers STOP 2 -> STANDSTILL -> IDLE + emits terminal STANDSTILL PUB
    const auto drop_deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(2500);
    nlohmann::json st_drop{}, obs_term{};
    bool saw_standstill_pub = false;
    auto drain_sub_nonblock = [&]() {
        zmq::message_t m;
        while (sub.recv(m, zmq::recv_flags::dontwait).has_value()) {
            auto j = nlohmann::json::parse(std::string(static_cast<const char*>(m.data()), m.size()), nullptr, false);
            if (!j.is_discarded() && j.value("type", "") == "VLA_OBSERVATION") {
                obs_term = std::move(j);
                if (obs_term.value("phase", "") == "STANDSTILL") saw_standstill_pub = true;
            }
        }
    };
    while (std::chrono::steady_clock::now() < drop_deadline) {
        drain_sub_nonblock();
        st_drop = SendReq(req, "GET_VLA_STREAM_STATE", nlohmann::json::object(), "st-drop");
        if (st_drop["payload"]["runner_state"] == "IDLE") break;
        std::this_thread::sleep_for(std::chrono::milliseconds(15));
    }
    EXPECT_EQ(st_drop["payload"]["runner_state"], "IDLE");
    EXPECT_EQ(st_drop["payload"]["phase"], "STANDSTILL");
    EXPECT_EQ(st_drop["payload"]["last_reject_reason"], "LEASE_EXPIRED");
    EXPECT_EQ(st_drop["payload"]["reject_ticks"].get<uint64_t>(), 0ULL);
    const auto term_dl = std::chrono::steady_clock::now() + std::chrono::milliseconds(1500);
    while (!saw_standstill_pub && std::chrono::steady_clock::now() < term_dl) {
        drain_sub_nonblock();
        if (!saw_standstill_pub) std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    EXPECT_TRUE(saw_standstill_pub);
    EXPECT_EQ(obs_term.value("phase", ""), "STANDSTILL");

    // (d) LAN Latency / Stale Observation -> immediate fail-closed STOP 2 (OBSERVATION_TOO_OLD)
    auto r_stale = SendReq(req, "ARM_VLA_STREAM", {
        {"lane", "ACTIVE_LEAF_SKILL"}, {"operator_confirmed", true}, {"max_obs_age_ms", 100}}, "arm-stale");
    ASSERT_EQ(r_stale["type"], "VLA_STREAM_ARMED") << r_stale.dump();
    ASSERT_TRUE(recv_obs(obs));
    const uint64_t cur_obs = obs["obs_ts_ns"].get<uint64_t>();
    const uint64_t stale_ts = (cur_obs > 400000000ULL) ? (cur_obs - 400000000ULL) : 1ULL;
    std::array<double, 11> q_cur{};
    for (std::size_t i = 0; i < 11u; ++i) q_cur[i] = obs["q11"][i].get<double>();
    auto pkt_stale = MakeValidChunk(r_stale["payload"]["session_epoch"].get<uint64_t>(), 1ULL, stale_ts, 6u, q_cur, 0.001, 20u);
    ASSERT_TRUE(push.send(zmq::buffer(&pkt_stale, sizeof(pkt_stale)), zmq::send_flags::none).has_value());
    nlohmann::json st_stale{};
    const auto stale_dl = std::chrono::steady_clock::now() + std::chrono::milliseconds(1500);
    while (std::chrono::steady_clock::now() < stale_dl) {
        st_stale = SendReq(req, "GET_VLA_STREAM_STATE", nlohmann::json::object(), "st-stale");
        if (st_stale["payload"]["runner_state"] == "IDLE") break;
        std::this_thread::sleep_for(std::chrono::milliseconds(15));
    }
    EXPECT_EQ(st_stale["payload"]["runner_state"], "IDLE");
    EXPECT_EQ(st_stale["payload"]["last_reject_reason"], "OBSERVATION_TOO_OLD");

    // (e) Tampered 20,608 B packet -> enters ring (not malformed frame), RT watchdog rejects CRC_MISMATCH -> STOP 2
    auto r_tamp = SendReq(req, "ARM_VLA_STREAM", {{"lane", "ACTIVE_LEAF_SKILL"}, {"operator_confirmed", true}}, "arm-tamp");
    ASSERT_EQ(r_tamp["type"], "VLA_STREAM_ARMED") << r_tamp.dump();
    const uint64_t malf_before = r_tamp["payload"]["malformed_lan_frames"].get<uint64_t>();
    ASSERT_TRUE(recv_obs(obs));
    auto pkt_tamp = MakeValidChunk(r_tamp["payload"]["session_epoch"].get<uint64_t>(), 1ULL, obs["obs_ts_ns"].get<uint64_t>(), 6u, q_cur, 0.001, 20u);
    pkt_tamp.wp[0].q[0] += 0.05;  // tamper payload without recomputing CRC32C!
    ASSERT_TRUE(push.send(zmq::buffer(&pkt_tamp, sizeof(pkt_tamp)), zmq::send_flags::none).has_value());
    nlohmann::json st_tamp{};
    const auto tamp_dl = std::chrono::steady_clock::now() + std::chrono::milliseconds(1500);
    while (std::chrono::steady_clock::now() < tamp_dl) {
        st_tamp = SendReq(req, "GET_VLA_STREAM_STATE", nlohmann::json::object(), "st-tamp");
        if (st_tamp["payload"]["runner_state"] == "IDLE") break;
        std::this_thread::sleep_for(std::chrono::milliseconds(15));
    }
    EXPECT_EQ(st_tamp["payload"]["runner_state"], "IDLE");
    EXPECT_EQ(st_tamp["payload"]["malformed_lan_frames"].get<uint64_t>(), malf_before);
    EXPECT_EQ(st_tamp["payload"]["last_reject_reason"], "CRC_MISMATCH");

    // (f) Active stream + live Shutdown -> graceful StepStop2 + DaemonStatus::OK
    auto r_sd = SendReq(req, "ARM_VLA_STREAM", {{"lane", "ACTIVE_LEAF_SKILL"}, {"operator_confirmed", true}}, "arm-sd");
    ASSERT_EQ(r_sd["type"], "VLA_STREAM_ARMED");
    ASSERT_TRUE(recv_obs(obs));
    auto pkt_sd = MakeValidChunk(r_sd["payload"]["session_epoch"].get<uint64_t>(), 1ULL, obs["obs_ts_ns"].get<uint64_t>(), 6u, q_cur, 0.002, 20u);
    ASSERT_TRUE(push.send(zmq::buffer(&pkt_sd, sizeof(pkt_sd)), zmq::send_flags::none).has_value());
    const auto sd_dl = std::chrono::steady_clock::now() + std::chrono::milliseconds(1500);
    nlohmann::json st_sd{};
    while (std::chrono::steady_clock::now() < sd_dl) {
        st_sd = SendReq(req, "GET_VLA_STREAM_STATE", nlohmann::json::object(), "st-sd");
        if (st_sd["payload"]["accepted_chunks"].get<uint64_t>() >= 1ULL && st_sd["payload"]["phase"] == "STREAMING") break;
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    ASSERT_GE(st_sd["payload"]["accepted_chunks"].get<uint64_t>(), 1ULL);
    ASSERT_EQ(st_sd["payload"]["phase"], "STREAMING");

    push.close(); sub.close(); req.close();
    EXPECT_EQ(daemon.Stop(), DaemonStatus::OK);
}

TEST(V6U6AServoStreamVlaR3, Unit_AdversarialRtFaultImmediateNoDeadlockSoftClampRunnerFtAndBoxSync) {
    // 1. Bug 1: fault_immediate (cbf_qp_failed / FAULTED phase) emits RT_OP_NONE -> RtCycle REJECT -> FAULT_LATCHED (0 deadlock)
    {
        robotcore::config::RobotPackage pkg{};
        ASSERT_TRUE(robotcore::config::LoadRobotPackage(FixturePath("robot_package_e2_valid.yaml"), pkg).ok);
        const auto q0 = BuildPackageHomeJoints11(pkg);
        robotcore::rt::RtCycle rt_cycle(pkg.safety, BuildPackageSafetyModel(pkg));
        auto eng = std::make_unique<VlaServoStreamEngine>();
        VlaStreamConfig cfg{};
        cfg.lane = VlaExecutionLane::ACTIVE_LEAF_SKILL;
        // Bug 5d: Arm rejects mismatched custom cbf_cfg.dt_s
        VlaStreamConfig bad_dt = cfg;
        bad_dt.use_custom_cbf = true;
        bad_dt.cbf_cfg.dt_s = 0.01;
        EXPECT_FALSE(eng->Arm(pkg, bad_dt, q0));
        ASSERT_TRUE(eng->Arm(pkg, cfg, q0));
        // Bug 5d: AttachToRtCycle rejects non-zero inactive tail [nj..10]
        auto bad_tail = q0; bad_tail[8] = 1.0e-5;
        EXPECT_FALSE(eng->AttachToRtCycle(rt_cycle, 10000000ULL, bad_tail));
        // Small offset within 1e-3 is accepted and synced cleanly
        auto slight_q = q0; slight_q[0] += 2.0e-4;
        ASSERT_TRUE(eng->AttachToRtCycle(rt_cycle, 10000000ULL, slight_q));
        // Trigger fault_immediate by passing invalid/out-of-limits feedback to Step1ms -> RT_OP_NONE + FAULTED
        RtFeedbackV1 fb{};
        fb.header = {RT_MAGIC_V1, RT_ABI_VERSION_V1, sizeof(fb), 0u};
        fb.seq = 1u; fb.ts_ns = 11000000ULL; fb.status_flags = RT_STATUS_IDLE; fb.safety.verdict = RT_VERDICT_ACCEPT;
        for (int i = 0; i < 6; ++i) fb.q[i] = slight_q[static_cast<std::size_t>(i)];
        fb.q[0] = pkg.safety.q_max[0] + 5.0;  // valid header/finite, causes SolveNdofCbfQp11 OUT_OF_LIMITS -> fault_immediate!
        // First push a valid chunk so Step1ms reaches SolveNdofCbfQp11 (not early return in WAITING_FIRST_CHUNK)
        auto pkt = MakeValidChunk(eng->Telemetry().session_epoch, 1ULL, 11000000ULL, 6u, slight_q, 0.001);
        ASSERT_TRUE(eng->WriterGate().TryWriteChunk(pkt));
        RtCommandV1 cmd1{}; bool fin1 = false;
        eng->Step1ms(fb, 11000000ULL, 1u, cmd1, fin1);
        EXPECT_EQ(eng->Phase(), VlaStreamPhase::FAULTED);
        EXPECT_EQ(cmd1.opcode, RT_OP_NONE);
        EXPECT_FALSE(fin1);
        // Subsequent tick with HEALTHY stationary fb while FAULTED MUST STILL emit RT_OP_NONE (never RT_OP_SETPOINT!)
        fb.q[0] = slight_q[0]; fb.seq = 2u; fb.ts_ns = 12000000ULL;
        RtCommandV1 cmd2{}; bool fin2 = false;
        eng->Step1ms(fb, 12000000ULL, 2u, cmd2, fin2);
        EXPECT_EQ(cmd2.opcode, RT_OP_NONE);
        EXPECT_EQ(eng->Phase(), VlaStreamPhase::FAULTED);
        const auto prep = rt_cycle.Prepare(cmd2, fb, 12000000ULL);
        EXPECT_EQ(prep.safety.verdict, RT_VERDICT_REJECT);
    }

    // 2. Bug 5a/5c: External F/T validation (bad magic, missing VALID, stale, NaN) in WAITING_FIRST_CHUNK + backward clock jump
    {
        SimulatedFeedbackPort fb;
        MotionSimRunner runner(fb);
        ASSERT_EQ(runner.LoadRobotPackageFromFile(FixturePath("robot_package_e2_valid.yaml")), MotionStatus::OK);
        ASSERT_EQ(runner.SetOperationMode(OperationMode::AUTO), MotionStatus::OK);
        const auto q0 = runner.CurrentAllJointPositions();
        auto eng = std::make_unique<VlaServoStreamEngine>();
        VlaStreamConfig cfg{}; cfg.lane = VlaExecutionLane::ACTIVE_LEAF_SKILL;

        const struct { int kind; simulator::VlaRejectReason expected; } ft_cases[] = {
            {0, simulator::VlaRejectReason::FtInvalidHeader},
            {1, simulator::VlaRejectReason::FtInvalidFlags},
            {2, simulator::VlaRejectReason::FtNonFinite},
            {3, simulator::VlaRejectReason::FtStaleOrFuture},
        };
        for (const auto& fc : ft_cases) {
            ASSERT_TRUE(eng->Arm(runner.Package(), cfg, q0));
            ASSERT_EQ(runner.StartVlaStream(*eng, "ft-val"), MotionStatus::OK);
            FtWrenchFeedbackV1 bad{};
            bad.header = {FT_MAGIC_V1, VLA_ABI_VERSION_V1, sizeof(bad), 0u};
            bad.seq = 1u; bad.status_flags = FT_STATUS_VALID; bad.ts_ns = runner.CurrentTimeNs() + 1000000ULL;
            if (fc.kind == 0) bad.header.magic = 0u;
            else if (fc.kind == 1) bad.status_flags = 0u;
            else if (fc.kind == 2) bad.wrench_tcp_comp_n_nm[2] = std::numeric_limits<double>::quiet_NaN();
            else bad.ts_ns = 1ULL;  // stale
            eng->InjectExternalFt(bad);
            ASSERT_EQ(runner.StepCycle(), MotionStatus::OK);
            eng->ClearExternalFt();
            ASSERT_EQ(runner.RunUntilSettled(200ULL), MotionStatus::OK);
            EXPECT_EQ(runner.State(), RunnerState::IDLE);
            const auto tel = eng->Telemetry();
            EXPECT_EQ(tel.last_reject_reason, fc.expected);
            for (double v : tel.ft_wrench_tcp_n_nm) EXPECT_TRUE(std::isfinite(v));
        }

        // Backward clock jump on tick 1 in WAITING_FIRST_CHUNK -> InvalidTimestamp -> STOP 2
        robotcore::rt::RtCycle rtc(runner.Package().safety, BuildPackageSafetyModel(runner.Package()));
        ASSERT_TRUE(eng->Arm(runner.Package(), cfg, q0));
        ASSERT_TRUE(eng->AttachToRtCycle(rtc, 50000000ULL, q0));
        RtFeedbackV1 fb_bw = fb.ReadFeedback(49000000ULL);
        RtCommandV1 cmd_bw{}; bool fin_bw = false;
        eng->Step1ms(fb_bw, 49000000ULL, 1u, cmd_bw, fin_bw);
        EXPECT_EQ(eng->Phase(), VlaStreamPhase::STOPPING_STOP2);
        EXPECT_EQ(eng->Telemetry().last_reject_reason, simulator::VlaRejectReason::InvalidTimestamp);
        EXPECT_STREQ(eng->Telemetry().last_stop_reason, "clock_backward");
    }

    // 3. Bug 4 & Bug 5b: Box/Omega cbf_intervened anti-windup sync + TAIL_BRAKE drops active f_des force push
    {
        SimulatedFeedbackPort fb;
        MotionSimRunner runner(fb);
        ASSERT_EQ(runner.LoadRobotPackageFromFile(FixturePath("robot_package_e2_valid.yaml")), MotionStatus::OK);
        ASSERT_EQ(runner.SetOperationMode(OperationMode::AUTO), MotionStatus::OK);
        const auto q0 = runner.CurrentAllJointPositions();
        auto eng = std::make_unique<VlaServoStreamEngine>();
        VlaStreamConfig cfg{};
        cfg.lane = VlaExecutionLane::ACTIVE_LEAF_SKILL;
        cfg.branch = VlaControlBranch::BRANCH_5A_CARTESIAN_FDCC_CBF;
        cfg.enable_contact_wall = true;
        cfg.contact_wall = simulator::ContactWallConfig::HardSteel();
        std::array<double, 3> tcp0{}, rpy0{};
        ASSERT_TRUE(ComputeAuthoritativeTcpPose11(runner.Package(), {"welding_torch", "base", runner.Package().safety.tcp_xyz_mm, runner.Package().safety.tcp_rpy_rad}, q0, tcp0, rpy0));
        cfg.contact_wall.wall_point_m = {tcp0[0] * 1.0e-3, tcp0[1] * 1.0e-3, (tcp0[2] - 0.10) * 1.0e-3};
        cfg.contact_wall.wall_normal = {0.0, 0.0, 1.0};
        cfg.policy.max_lease_ns = 500000000ULL;
        cfg.policy.max_silence_ns = 500000000ULL;
        ASSERT_TRUE(eng->Arm(runner.Package(), cfg, q0));
        ASSERT_EQ(runner.StartVlaStream(*eng, "tail-brake"), MotionStatus::OK);
        // Short 4-step chunk (80 ms span, execute_horizon_s=2) with active desired force -> enters TAIL_BRAKE well before lease expiry!
        auto pkt = MakeValidChunk(eng->Telemetry().session_epoch, 1ULL, runner.CurrentTimeNs(), 6u, q0, 0.0004, 20u, 4u, 20000000u, 400000000ULL, true, 12.0f, 0x04u, VLA_FRAME_BASE);
        ASSERT_TRUE(eng->WriterGate().TryWriteChunk(pkt));
        for (int t = 0; t < 180; ++t) {
            ASSERT_EQ(runner.StepCycle(), MotionStatus::OK);
            ASSERT_FALSE(eng->Telemetry().contact_overload_latched);
            ASSERT_EQ(eng->Telemetry().reject_ticks, 0ULL);
        }
        // Velocity should have damped down near zero during TAIL_BRAKE without pushing forever
        double max_qd = 0.0;
        for (int i = 0; i < 6; ++i) max_qd = std::max(max_qd, std::fabs(runner.CurrentAllJointVelocities()[static_cast<std::size_t>(i)]));
        EXPECT_LT(max_qd, 0.05);
        ASSERT_EQ(runner.RequestHoldStop("tail_done"), MotionStatus::OK);
        ASSERT_EQ(runner.RunUntilSettled(1000ULL), MotionStatus::OK);
        EXPECT_EQ(runner.State(), RunnerState::IDLE);
    }

    // 4. End-to-end MotionSimRunner::StepCycle() HARD_REJECT non-bypass (ADR-004) + Cross-Branch (5A on 5-DOF/9-DOF, 5B on 6R/7R)
    {
        SimulatedFeedbackPort fb;
        MotionSimRunner runner(fb);
        ASSERT_EQ(runner.LoadRobotPackageFromFile(FixturePath("robot_package_e2_valid.yaml")), MotionStatus::OK);
        ASSERT_EQ(runner.SetOperationMode(OperationMode::AUTO), MotionStatus::OK);
        const auto q0 = runner.CurrentAllJointPositions();
        auto eng = std::make_unique<VlaServoStreamEngine>();
        VlaStreamConfig cfg{};
        cfg.lane = VlaExecutionLane::ACTIVE_LEAF_SKILL;
        cfg.branch = VlaControlBranch::BRANCH_5B_JOINT_FDCC_OSCBF;
        cfg.use_custom_cbf = true; cfg.cbf_cfg.dt_s = 0.001;
        cfg.cbf_cfg.enforce_jerk = 0u; cfg.cbf_cfg.enforce_braking_omega = 0u; cfg.cbf_cfg.enforce_singularity = 0u;
        ASSERT_TRUE(eng->Arm(runner.Package(), cfg, q0));
        ASSERT_EQ(runner.StartVlaStream(*eng, "runner-hard-reject"), MotionStatus::OK);
        const uint64_t ep = eng->Telemetry().session_epoch;
        ASSERT_TRUE(eng->WriterGate().TryWriteChunk(MakeValidChunk(ep, 1ULL, runner.CurrentTimeNs(), 6u, q0, 0.05, 20u, 10u, 10000000u)));
        bool saw_reject = false;
        for (int t = 0; t < 45 && !saw_reject; ++t) {
            if (t == 20) ASSERT_TRUE(eng->WriterGate().TryWriteChunk(MakeValidChunk(ep, 2ULL, runner.CurrentTimeNs(), 6u, runner.CurrentAllJointPositions(), -0.05, 20u, 10u, 10000000u)));
            const auto st = runner.StepCycle();
            if (st == MotionStatus::SAFETY_REJECTED) { saw_reject = true; break; }
            ASSERT_EQ(st, MotionStatus::OK);
        }
        EXPECT_TRUE(saw_reject);
        EXPECT_EQ(runner.State(), RunnerState::FAULT_LATCHED);
        EXPECT_EQ(eng->Phase(), VlaStreamPhase::FAULTED);
        EXPECT_EQ(eng->WriterGate().Lane(), VlaExecutionLane::DISARMED);
        ASSERT_EQ(runner.ResetFaultWhenHardwareSafe(), MotionStatus::OK);
        EXPECT_EQ(runner.State(), RunnerState::IDLE);
    }
    {
        const struct { const char* file; int nj; VlaControlBranch branch; } xcases[] = {
            {"robot_package_e2_valid.yaml", 6, VlaControlBranch::BRANCH_5B_JOINT_FDCC_OSCBF},
            {"ndof_gantry_ppprr_5dof.yaml", 5, VlaControlBranch::BRANCH_5A_CARTESIAN_FDCC_CBF},
            {"ndof_cobot_7r.yaml", 7, VlaControlBranch::BRANCH_5B_JOINT_FDCC_OSCBF},
            {"ndof_workcell_6r_track_pos_9dof.yaml", 9, VlaControlBranch::BRANCH_5A_CARTESIAN_FDCC_CBF},
        };
        for (const auto& xc : xcases) {
            SCOPED_TRACE(xc.file);
            SimulatedFeedbackPort fb; MotionSimRunner runner(fb);
            ASSERT_EQ(runner.LoadRobotPackageFromFile(FixturePath(xc.file)), MotionStatus::OK);
            ASSERT_EQ(runner.SetOperationMode(OperationMode::AUTO), MotionStatus::OK);
            auto eng = std::make_unique<VlaServoStreamEngine>();
            VlaStreamConfig cfg{}; cfg.lane = VlaExecutionLane::ACTIVE_LEAF_SKILL; cfg.branch = xc.branch;
            ASSERT_TRUE(eng->Arm(runner.Package(), cfg, runner.CurrentAllJointPositions()));
            ASSERT_EQ(runner.StartVlaStream(*eng, "xbranch"), MotionStatus::OK);
            auto pkt = MakeValidChunk(eng->Telemetry().session_epoch, 1ULL, runner.CurrentTimeNs(), static_cast<uint8_t>(xc.nj), runner.CurrentAllJointPositions(), 0.0008);
            ASSERT_TRUE(eng->WriterGate().TryWriteChunk(pkt));
            for (int t = 0; t < 25; ++t) ASSERT_EQ(runner.StepCycle(), MotionStatus::OK);
            EXPECT_EQ(eng->Telemetry().reject_ticks, 0ULL);
            ASSERT_EQ(runner.RequestHoldStop("xb_done"), MotionStatus::OK);
            ASSERT_EQ(runner.RunUntilSettled(1000ULL), MotionStatus::OK);
            EXPECT_EQ(runner.State(), RunnerState::IDLE);
        }
    }
}

TEST(V6U6AServoStreamVlaR3, Unit_AdversarialIpcWave7Wave8PreArmGatesAutExtCutAndShadowPreserve) {
    const fs::path sc = MakeScratch("ipc_adv");
    const fs::path pkgs = sc / "pkgs", jobs_dir = sc / "jobs", tools_dir = sc / "tools", data_root = sc / "data";
    fs::create_directories(pkgs); fs::create_directories(jobs_dir); fs::create_directories(tools_dir); fs::create_directories(data_root);
    fs::copy_file(FixturePath("robot_package_e2_valid.yaml"), pkgs / "r6.yaml");
    fs::copy_file(FixturePath("ndof_workcell_6r_track_pos_9dof.yaml"), pkgs / "r9.yaml");

    robotcontroller::dataplane::SessionEventLogger logger(data_root);
    ASSERT_EQ(logger.OpenSession({"s_adv", "r6", "welding_torch", "op", "", 0, true}), robotcontroller::dataplane::LogStatus::OK);
    SimulatedFeedbackPort fb;
    robotcontroller::welding::SimulatedWeldProcessPort wp;
    wp.SetGasPressureOk(true); wp.SetIgnitionDelayNs(2000000ULL);
    MotionSimRunner runner(fb, &logger);
    JobManager jm(runner);
    const IpcWorkspaceConfig ws{pkgs, jobs_dir, tools_dir};
    WeldWorkflowCoordinator weld(runner, jm, wp, ws, &logger);
    CellSharedContext ctx(runner, jm, &weld, ws, "", &logger, 100u, nullptr, "s_adv", true, &wp);
    IpcDispatcher disp(runner, jm, ws, &logger);
    disp.SetWeldCoordinator(&weld); disp.SetCellContext(&ctx);

    ASSERT_EQ(DispatchJson(disp, "SELECT_ROBOT_MODEL", {{"model_id", "r6"}})["type"], "SELECT_ROBOT_MODEL_ACK");
    ASSERT_EQ(DispatchJson(disp, "START_HOMING")["type"], "HOMING_STATE");
    ASSERT_EQ(runner.RunUntilSettled(1000ULL), MotionStatus::OK);
    ASSERT_TRUE(runner.IsHomed());

    // 1. Bug 6a: Invalid endpoint arg while SHADOW_CANARY is armed MUST return INVALID_PAYLOAD and preserve SHADOW_CANARY!
    auto sh = DispatchJson(disp, "ARM_VLA_STREAM", {{"lane", "SHADOW_CANARY"}});
    ASSERT_EQ(sh["type"], "VLA_STREAM_ARMED");
    const std::string sh_pull = sh["payload"]["vla_pull_endpoint"].get<std::string>();
    auto bad_ep = DispatchJson(disp, "ARM_VLA_STREAM", {{"lane", "SHADOW_CANARY"}, {"pull_bind_endpoint", "http://bad"}});
    EXPECT_EQ(bad_ep["type"], "ERROR");
    EXPECT_EQ(bad_ep["payload"]["error_code"], "INVALID_PAYLOAD");
    EXPECT_TRUE(ctx.VlaMod()->IsArmed());
    EXPECT_EQ(ctx.VlaMod()->BoundPullEndpoint(), sh_pull);
    ASSERT_EQ(DispatchJson(disp, "DISARM_VLA_STREAM")["type"], "VLA_STREAM_DISARMED");

    // 2. Prior unverified guard: OrchestratorState != IDLE -> BUSY
    ASSERT_EQ(DispatchJson(disp, "SELECT_PROGRAM_BCO", {{"program_id", "bco_blk"}, {"src_source", "DEF W()\n  WAIT FOR $IN[11]==TRUE\n  $OUT[12]=TRUE\nEND\n"}, {"bco_confirmed", true}})["type"], "PROGRAM_BCO_SELECTED");
    ASSERT_EQ(DispatchJson(disp, "SET_OPERATION_MODE", {{"mode", "AUTO"}})["type"], "OPERATION_MODE_CHANGED");
    auto r_orch = DispatchJson(disp, "ARM_VLA_STREAM", {{"lane", "ACTIVE_LEAF_SKILL"}, {"operator_confirmed", true}});
    EXPECT_EQ(r_orch["type"], "ERROR");
    EXPECT_EQ(r_orch["payload"]["detail"], "orchestrator_not_idle_or_arc_active");
    ASSERT_EQ(DispatchJson(disp, "STOP_JOB")["type"], "JOB_STOPPED");

    // 3. Bug 2: Wave7 user_saf_closed=false -> PREFLIGHT_FAILED("user_saf_open")
    ASSERT_EQ(DispatchJson(disp, "SET_OPERATION_MODE", {{"mode", "MANUAL_T1"}})["type"], "OPERATION_MODE_CHANGED");
    ASSERT_EQ(DispatchJson(disp, "CONFIGURE_AUT_EXT_CELL", {{"user_saf_closed", false}, {"aut_ext_enabled", false}})["type"], "AUT_EXT_CELL_CONFIGURED");
    ASSERT_EQ(DispatchJson(disp, "SET_OPERATION_MODE", {{"mode", "AUTO"}})["type"], "OPERATION_MODE_CHANGED");
    auto r_saf = DispatchJson(disp, "ARM_VLA_STREAM", {{"lane", "ACTIVE_LEAF_SKILL"}, {"operator_confirmed", true}});
    EXPECT_EQ(r_saf["type"], "ERROR");
    EXPECT_EQ(r_saf["payload"]["detail"], "user_saf_open");
    ASSERT_EQ(DispatchJson(disp, "SET_OPERATION_MODE", {{"mode", "MANUAL_T1"}})["type"], "OPERATION_MODE_CHANGED");
    ASSERT_EQ(DispatchJson(disp, "CONFIGURE_AUT_EXT_CELL", {{"user_saf_closed", true}, {"aut_ext_enabled", false}})["type"], "AUT_EXT_CELL_CONFIGURED");

    // 4. Bug 2: Wave8 CiA-402 armed without operation_enabled -> PREFLIGHT_FAILED("cia402_drive_not_operation_enabled")
    ASSERT_EQ(DispatchJson(disp, "STEP_CIA402_DRIVE_STATE", {{"controlword_0x6040", 0}, {"arm_supervision", true}})["type"], "CIA402_DRIVE_STEPPED");
    ASSERT_EQ(DispatchJson(disp, "SET_OPERATION_MODE", {{"mode", "AUTO"}})["type"], "OPERATION_MODE_CHANGED");
    auto r_cia = DispatchJson(disp, "ARM_VLA_STREAM", {{"lane", "ACTIVE_LEAF_SKILL"}, {"operator_confirmed", true}});
    EXPECT_EQ(r_cia["type"], "ERROR");
    EXPECT_EQ(r_cia["payload"]["detail"], "cia402_drive_not_operation_enabled");
    ASSERT_EQ(DispatchJson(disp, "SET_OPERATION_MODE", {{"mode", "MANUAL_T1"}})["type"], "OPERATION_MODE_CHANGED");
    ASSERT_EQ(DispatchJson(disp, "STEP_CIA402_DRIVE_STATE", {{"controlword_0x6040", 0}, {"arm_supervision", false}})["type"], "CIA402_DRIVE_STEPPED");

    // 5. Bug 2: Wave8 Submit REQUEST_ROB_STOP latched -> PREFLIGHT_FAILED("submit_rob_stop_latched")
    const auto stop_rules = nlohmann::json::array({{{"rule_id", "r_stop"}, {"raw_statement", "ROB_STOP = $IN[1]"}, {"op", "REQUEST_ROB_STOP"}, {"in_a", 1}, {"in_b", 1}, {"stop_mode", "PATH_MAINTAINING"}}});
    ASSERT_EQ(DispatchJson(disp, "CONFIGURE_SUBMIT_TASK", {{"rules", stop_rules}})["type"], "SUBMIT_TASK_CONFIGURED");
    ASSERT_EQ(DispatchJson(disp, "CONTROL_SUBMIT_STATE", {{"action", "start"}})["type"], "SUBMIT_STATE_UPDATED");
    ASSERT_EQ(DispatchJson(disp, "CONTROL_SUBMIT_STATE", {{"action", "step"}, {"digital_in_mask64", 1ULL}, {"plc_stop_req", "PATH_MAINTAINING"}})["type"], "SUBMIT_STATE_UPDATED");
    ASSERT_EQ(DispatchJson(disp, "SET_OPERATION_MODE", {{"mode", "AUTO"}})["type"], "OPERATION_MODE_CHANGED");
    auto r_sub = DispatchJson(disp, "ARM_VLA_STREAM", {{"lane", "ACTIVE_LEAF_SKILL"}, {"operator_confirmed", true}});
    EXPECT_EQ(r_sub["type"], "ERROR");
    EXPECT_EQ(r_sub["payload"]["detail"], "submit_rob_stop_latched");
    ASSERT_EQ(DispatchJson(disp, "SET_OPERATION_MODE", {{"mode", "MANUAL_T1"}})["type"], "OPERATION_MODE_CHANGED");
    ASSERT_EQ(DispatchJson(disp, "CONTROL_SUBMIT_STATE", {{"action", "step"}, {"digital_in_mask64", 0ULL}})["type"], "SUBMIT_STATE_UPDATED");
    ASSERT_EQ(DispatchJson(disp, "CONTROL_SUBMIT_STATE", {{"action", "deselect"}})["type"], "SUBMIT_STATE_UPDATED");

    // 5b. Bug 2: Unverified tool payload -> PREFLIGHT_FAILED("payload_unverified_or_overload")
    ASSERT_EQ(DispatchJson(disp, "CONFIGURE_TOOL_PAYLOAD", {{"tcp_id", "welding_torch"}, {"mass_kg", 2.0}, {"cog_xyz_mm", {0.0, 0.0, 50.0}}, {"principal_inertia_kgm2", {0.01, 0.01, 0.01}}, {"load_verified", false}})["type"], "TOOL_PAYLOAD_CONFIGURED");
    ASSERT_EQ(DispatchJson(disp, "SET_OPERATION_MODE", {{"mode", "AUTO"}})["type"], "OPERATION_MODE_CHANGED");
    auto r_pay = DispatchJson(disp, "ARM_VLA_STREAM", {{"lane", "ACTIVE_LEAF_SKILL"}, {"operator_confirmed", true}});
    EXPECT_EQ(r_pay["type"], "ERROR");
    EXPECT_EQ(r_pay["payload"]["detail"], "payload_unverified_or_overload");
    ASSERT_EQ(DispatchJson(disp, "SET_OPERATION_MODE", {{"mode", "MANUAL_T1"}})["type"], "OPERATION_MODE_CHANGED");
    ASSERT_EQ(DispatchJson(disp, "CONFIGURE_TOOL_PAYLOAD", {{"tcp_id", "welding_torch"}, {"mass_kg", 2.0}, {"cog_xyz_mm", {0.0, 0.0, 50.0}}, {"principal_inertia_kgm2", {0.01, 0.01, 0.01}}, {"load_verified", true}})["type"], "TOOL_PAYLOAD_CONFIGURED");

    // 6. Bug 2: Mismatched active tool TCP (e.g. runner loaded package with different TCP while JobManager holds old TCP) -> PREFLIGHT_FAILED("tool_mismatch")
    {
        std::ifstream tifs(FixturePath("robot_package_e2_valid.yaml"), std::ios::binary);
        std::string tyml((std::istreambuf_iterator<char>(tifs)), std::istreambuf_iterator<char>());
        const auto tp = tyml.find("tcp_xyz_mm: [0, 0, 100]");
        ASSERT_NE(tp, std::string::npos);
        tyml.replace(tp, 23u, "tcp_xyz_mm: [0, 0, 180]");
        const fs::path alt_yml = sc / "r6_alt_tcp.yaml";
        { std::ofstream tofs(alt_yml, std::ios::binary); tofs << tyml; }
        ASSERT_EQ(runner.LoadRobotPackageFromFile(alt_yml.string()), MotionStatus::OK);
        ASSERT_EQ(DispatchJson(disp, "START_HOMING")["type"], "HOMING_STATE");
        ASSERT_EQ(runner.RunUntilSettled(1000ULL), MotionStatus::OK);
        ASSERT_EQ(DispatchJson(disp, "SET_OPERATION_MODE", {{"mode", "AUTO"}})["type"], "OPERATION_MODE_CHANGED");
        auto r_tcp = DispatchJson(disp, "ARM_VLA_STREAM", {{"lane", "ACTIVE_LEAF_SKILL"}, {"operator_confirmed", true}});
        EXPECT_EQ(r_tcp["type"], "ERROR");
        EXPECT_EQ(r_tcp["payload"]["detail"], "tool_mismatch");
        ASSERT_EQ(DispatchJson(disp, "SELECT_ROBOT_MODEL", {{"model_id", "r6"}})["type"], "SELECT_ROBOT_MODEL_ACK");
        ASSERT_EQ(DispatchJson(disp, "START_HOMING")["type"], "HOMING_STATE");
        ASSERT_EQ(runner.RunUntilSettled(1000ULL), MotionStatus::OK);
    }

    // 7. Bug 3 & MAJOR-5/6: Active VLA blocks CONFIGURE_WORKSPACE_ZONES, WELD_SET_DRY_RUN, SET_SPEED_OVERRIDE, RECORD_WAYPOINT, STEP_AUT_EXT_PLC_IO(ext_start=true), CONTROL_SUBMIT_STATE(deselect & stop)
    //           AND allows safety gate drop STEP_AUT_EXT_PLC_IO(user_saf_closed=false) & CONTROL_SUBMIT_STATE(step, PATH_MAINTAINING) to CutCellMotion with exact stop reason & 0 bogus daemon_shutdown!
    ASSERT_EQ(DispatchJson(disp, "CONFIGURE_SUBMIT_TASK", {{"rules", stop_rules}})["type"], "SUBMIT_TASK_CONFIGURED");
    ASSERT_EQ(DispatchJson(disp, "CONTROL_SUBMIT_STATE", {{"action", "start"}})["type"], "SUBMIT_STATE_UPDATED");
    ASSERT_EQ(DispatchJson(disp, "SET_OPERATION_MODE", {{"mode", "AUTO"}})["type"], "OPERATION_MODE_CHANGED");
    ASSERT_EQ(DispatchJson(disp, "ARM_VLA_STREAM", {{"lane", "ACTIVE_LEAF_SKILL"}, {"operator_confirmed", true}})["type"], "VLA_STREAM_ARMED");
    EXPECT_EQ(DispatchJson(disp, "CONFIGURE_WORKSPACE_ZONES", {{"cartesian_zones", nlohmann::json::array()}})["payload"]["detail"], "vla_stream_active");
    EXPECT_EQ(DispatchJson(disp, "WELD_SET_DRY_RUN", {{"dry_run", false}})["payload"]["detail"], "vla_stream_active");
    EXPECT_EQ(DispatchJson(disp, "SET_SPEED_OVERRIDE", {{"override_pct", 0.5}})["payload"]["detail"], "vla_stream_active");
    EXPECT_EQ(DispatchJson(disp, "RECORD_WAYPOINT", {{"kind", "JOINT"}})["payload"]["detail"], "vla_stream_active");
    EXPECT_EQ(DispatchJson(disp, "CONTROL_SUBMIT_STATE", {{"action", "deselect"}})["payload"]["detail"], "vla_stream_active");
    EXPECT_EQ(DispatchJson(disp, "CONTROL_SUBMIT_STATE", {{"action", "stop"}})["payload"]["detail"], "vla_stream_active");
    EXPECT_EQ(DispatchJson(disp, "STEP_AUT_EXT_PLC_IO", {{"user_saf_closed", true}, {"move_enable", true}, {"drives_off_n", true}, {"drives_on", true}, {"conf_mess", false}, {"pgno_valid", false}, {"ext_start", true}, {"pgno_bits", 1}})["payload"]["detail"], "vla_stream_active");

    // Safety fence open during ACTIVE VLA MUST cut motion via CutCellMotion("cell_safety_stop")!
    auto r_cut_saf = DispatchJson(disp, "STEP_AUT_EXT_PLC_IO", {{"user_saf_closed", false}, {"move_enable", false}, {"drives_off_n", false}, {"drives_on", false}, {"conf_mess", false}, {"pgno_valid", false}, {"ext_start", false}, {"pgno_bits", 0}});
    EXPECT_EQ(r_cut_saf["type"], "AUT_EXT_PLC_STEPPED") << r_cut_saf.dump();
    EXPECT_EQ(runner.State(), RunnerState::STOPPING_HOLD);
    EXPECT_STREQ(ctx.VlaMod()->Engine().Telemetry().last_stop_reason, "cell_safety_stop");
    ASSERT_EQ(runner.RunUntilSettled(500ULL), MotionStatus::OK);
    EXPECT_EQ(runner.State(), RunnerState::IDLE);
    // Restore user_saf_closed=true and verify Submit ROB_STOP cuts ACTIVE VLA with "submit_rob_stop"!
    ASSERT_EQ(DispatchJson(disp, "STEP_AUT_EXT_PLC_IO", {{"user_saf_closed", true}, {"move_enable", true}, {"drives_off_n", true}, {"drives_on", false}, {"conf_mess", false}, {"pgno_valid", false}, {"ext_start", false}, {"pgno_bits", 0}})["type"], "AUT_EXT_PLC_STEPPED");
    ASSERT_EQ(DispatchJson(disp, "ARM_VLA_STREAM", {{"lane", "ACTIVE_LEAF_SKILL"}, {"operator_confirmed", true}})["type"], "VLA_STREAM_ARMED");
    auto r_cut_sub = DispatchJson(disp, "CONTROL_SUBMIT_STATE", {{"action", "step"}, {"digital_in_mask64", 1ULL}, {"plc_stop_req", "PATH_MAINTAINING"}});
    EXPECT_EQ(r_cut_sub["type"], "SUBMIT_STATE_UPDATED") << r_cut_sub.dump();
    EXPECT_EQ(runner.State(), RunnerState::STOPPING_HOLD);
    EXPECT_STREQ(ctx.VlaMod()->Engine().Telemetry().last_stop_reason, "submit_rob_stop");
    ASSERT_EQ(runner.RunUntilSettled(500ULL), MotionStatus::OK);
    EXPECT_EQ(runner.State(), RunnerState::IDLE);
    // Verify operator_events.jsonl has exact single hold_stop per CutCellMotion and ZERO bogus "daemon_shutdown"!
    {
        std::vector<robotcontroller::dataplane::OperatorEvent> op_evs;
        ASSERT_EQ(robotcontroller::dataplane::SessionEventLogger::ReadOperatorEventsJsonl(logger.SessionDir() / "operator_events.jsonl", op_evs), robotcontroller::dataplane::LogStatus::OK);
        int cnt_saf = 0, cnt_sub = 0, cnt_fake_sd = 0;
        for (const auto& ev : op_evs) {
            if (ev.event == "hold_stop" && ev.reason == "cell_safety_stop") ++cnt_saf;
            if (ev.event == "hold_stop" && ev.reason == "submit_rob_stop") ++cnt_sub;
            if (ev.reason == "daemon_shutdown") ++cnt_fake_sd;
        }
        EXPECT_EQ(cnt_saf, 1);
        EXPECT_EQ(cnt_sub, 1);
        EXPECT_EQ(cnt_fake_sd, 0);
    }
    ASSERT_EQ(DispatchJson(disp, "SET_OPERATION_MODE", {{"mode", "MANUAL_T1"}})["type"], "OPERATION_MODE_CHANGED");
    ASSERT_EQ(DispatchJson(disp, "CONTROL_SUBMIT_STATE", {{"action", "step"}, {"digital_in_mask64", 0ULL}})["type"], "SUBMIT_STATE_UPDATED");
    ASSERT_EQ(DispatchJson(disp, "CONTROL_SUBMIT_STATE", {{"action", "deselect"}})["type"], "SUBMIT_STATE_UPDATED");

    // 8. Bug 2: Corrupt structured logbook -> IO_ERROR("corrupt_structured_logbook")
    const fs::path lb_dir = tools_dir / "logbook" / "r6";
    fs::create_directories(lb_dir);
    { std::ofstream lf(lb_dir / "logbook_v1.json"); lf << "{corrupt"; }
    ASSERT_EQ(DispatchJson(disp, "SELECT_ROBOT_MODEL", {{"model_id", "r6"}})["type"], "SELECT_ROBOT_MODEL_ACK");
    ASSERT_EQ(runner.StartHoming(0.20, "hm-lb"), MotionStatus::OK);
    ASSERT_EQ(runner.RunUntilSettled(1000ULL), MotionStatus::OK);
    ASSERT_EQ(DispatchJson(disp, "SET_OPERATION_MODE", {{"mode", "AUTO"}})["type"], "OPERATION_MODE_CHANGED");
    auto r_lb = DispatchJson(disp, "ARM_VLA_STREAM", {{"lane", "ACTIVE_LEAF_SKILL"}, {"operator_confirmed", true}});
    EXPECT_EQ(r_lb["type"], "ERROR");
    EXPECT_EQ(r_lb["payload"]["detail"], "corrupt_structured_logbook");

    // 9. Prior unverified guard: CalibCorrupt on 9-DOF external-axis package -> PREFLIGHT_FAILED("calib_registry_corrupt")
    ASSERT_EQ(DispatchJson(disp, "SELECT_ROBOT_MODEL", {{"model_id", "r9"}})["type"], "SELECT_ROBOT_MODEL_ACK");
    ASSERT_EQ(DispatchJson(disp, "SET_OPERATION_MODE", {{"mode", "AUTO"}})["type"], "OPERATION_MODE_CHANGED");
    ctx.Positioner()->CalibCorrupt() = true;
    auto r_cal = DispatchJson(disp, "ARM_VLA_STREAM", {{"lane", "ACTIVE_LEAF_SKILL"}, {"operator_confirmed", true}});
    EXPECT_EQ(r_cal["type"], "ERROR");
    EXPECT_EQ(r_cal["payload"]["detail"], "calib_registry_corrupt");
    ctx.Positioner()->CalibCorrupt() = false;
}

// ============================================================================
// GROUP 5: ROUND-2 R3 REGRESSION COVERAGE (BLOCKER-1..2, MAJOR-1..6, MINOR-1..2)
// ============================================================================

namespace {
std::atomic<uint64_t> g_test_mono_clock_ns{1000000000ULL};
uint64_t TestMonoClockNs() noexcept { return g_test_mono_clock_ns.load(std::memory_order_acquire); }
}  // namespace

TEST(V6U6AServoStreamVlaR3, Unit_RunnerSoftClampD10WarningAndLogErrorFailClosed) {
    const fs::path sc = MakeScratch("soft_clamp_d10");
    std::ifstream ifs(FixturePath("robot_package_e2_valid.yaml"), std::ios::binary);
    std::string yml((std::istreambuf_iterator<char>(ifs)), std::istreambuf_iterator<char>());
    const auto sp = yml.find("\n  strictness: hard_reject");
    ASSERT_NE(sp, std::string::npos);
    std::string soft_yml_txt = yml;
    soft_yml_txt.replace(sp, 26u, "\n  strictness: soft_clamp");
    const fs::path soft_yml = sc / "r6_soft_clamp.yaml";
    { std::ofstream ofs(soft_yml, std::ios::binary); ofs << soft_yml_txt; }
    const auto tp = yml.find("travel_speed_max_mm_s: 500");
    ASSERT_NE(tp, std::string::npos);
    yml.replace(tp, 26u, "travel_speed_max_mm_s: 5000");
    const fs::path hard_yml = sc / "r6_hard_fast.yaml";
    { std::ofstream ofs(hard_yml, std::ios::binary); ofs << yml; }

    // (0) ADR-004 invariant: LoadRobotPackageFromFile MUST reject strictness: soft_clamp fail-closed
    {
        SimulatedFeedbackPort fb0;
        MotionSimRunner r0(fb0);
        EXPECT_EQ(r0.LoadRobotPackageFromFile(soft_yml.string()), MotionStatus::INVALID_CONFIG);
    }

    // (1) Genuine RT_VERDICT_CLAMP through RtCycle(SOFT_CLAMP) + SessionEventLogger records D10 WARNING CLAMP;
    //     and MotionSimRunner::StepCycle under HARD_REJECT logs D10 safety event + fails closed LOG_ERROR on logger failure!
    {
        g_test_mono_clock_ns.store(1000000000ULL, std::memory_order_release);
        robotcontroller::dataplane::SessionEventLogger logger(sc / "data_ok", &TestMonoClockNs);
        ASSERT_EQ(logger.OpenSession({"s_clamp_ok", "r6_soft", "welding_torch", "op", "", 0, true}), robotcontroller::dataplane::LogStatus::OK);

        robotcore::config::RobotPackage pkg{};
        ASSERT_TRUE(robotcore::config::LoadRobotPackage(hard_yml.string(), pkg).ok);
        pkg.safety.strictness = robotcore::safety::Strictness::SOFT_CLAMP;
        const auto q0 = BuildPackageHomeJoints11(pkg);
        SimulatedFeedbackPort fb_s;
        fb_s.ConfigureFromSafety11(pkg.safety, q0);
        uint64_t now_ns = 10000000ULL;
        fb_s.SyncInitialJoints11(q0, now_ns);
        robotcore::rt::RtCycle rtc(pkg.safety, BuildPackageSafetyModel(pkg));
        auto eng = std::make_unique<VlaServoStreamEngine>();
        VlaStreamConfig cfg{};
        cfg.lane = VlaExecutionLane::ACTIVE_LEAF_SKILL;
        cfg.branch = VlaControlBranch::BRANCH_5B_JOINT_FDCC_OSCBF;
        cfg.use_custom_cbf = true; cfg.cbf_cfg.dt_s = 0.001;
        cfg.cbf_cfg.enforce_jerk = 0u; cfg.cbf_cfg.enforce_braking_omega = 0u; cfg.cbf_cfg.enforce_singularity = 0u;
        ASSERT_TRUE(eng->Arm(pkg, cfg, q0));
        ASSERT_TRUE(eng->AttachToRtCycle(rtc, now_ns, q0));
        const uint64_t ep = eng->Telemetry().session_epoch;
        ASSERT_TRUE(eng->WriterGate().TryWriteChunk(MakeValidChunk(ep, 1ULL, now_ns, 6u, q0, 0.05, 20u, 10u, 10000000u)));
        uint32_t seq = 0u; bool fin = false;
        auto step_soft = [&]() {
            now_ns += pkg.safety.cycle_ns;
            const auto f = fb_s.ReadFeedback(now_ns);
            RtCommandV1 cmd{};
            eng->Step1ms(f, now_ns, ++seq, cmd, fin);
            const auto p = rtc.Prepare(cmd, f, now_ns);
            fb_s.ApplyPreparedCommand(p, now_ns);
            eng->OnPostPrepare(p, rtc);
            if (p.publish && p.safety.verdict == RT_VERDICT_CLAMP && p.command.opcode == RT_OP_SETPOINT) {
                g_test_mono_clock_ns.fetch_add(1000ULL, std::memory_order_acq_rel);
                const auto vn = robotcore::safety::ToString(static_cast<robotcore::safety::ViolationCode>(p.safety.violation_code));
                EXPECT_EQ(logger.LogSafetyEvent({0, "WARNING", vn, "CLAMP", "Verify safety state", "clamp-d10", p.safety.violation_code}), robotcontroller::dataplane::LogStatus::OK);
            }
            return p;
        };
        for (int i = 0; i < 20; ++i) ASSERT_TRUE(step_soft().publish);
        const auto f_mid = fb_s.ReadFeedback(now_ns);
        std::array<double, 11> q_mid{}; for (int j = 0; j < 6; ++j) q_mid[static_cast<std::size_t>(j)] = f_mid.q[j];
        ASSERT_TRUE(eng->WriterGate().TryWriteChunk(MakeValidChunk(ep, 2ULL, now_ns, 6u, q_mid, -0.05, 20u, 10u, 10000000u)));
        for (int i = 0; i < 25; ++i) ASSERT_TRUE(step_soft().publish);
        EXPECT_GT(eng->Telemetry().clamp_ticks, 0ULL);
        EXPECT_GT(eng->Telemetry().rt_rollbacks, 0ULL);

        std::vector<robotcontroller::dataplane::SafetyEventRecord> sess_ev, crit_ev;
        ASSERT_EQ(robotcontroller::dataplane::SessionEventLogger::ReadSafetyEventsJsonl(logger.SessionDir() / "safety_events.jsonl", sess_ev), robotcontroller::dataplane::LogStatus::OK);
        ASSERT_EQ(robotcontroller::dataplane::SessionEventLogger::ReadSafetyEventsJsonl(logger.CriticalSafetyLogPath(), crit_ev), robotcontroller::dataplane::LogStatus::OK);
        int warn_clamp_sess = 0, warn_clamp_crit = 0;
        for (const auto& r : sess_ev) if (r.severity == "WARNING" && r.action == "CLAMP" && r.correlation_id == "clamp-d10" && r.violation_code != RT_V_NONE) ++warn_clamp_sess;
        for (const auto& r : crit_ev) if (r.severity == "WARNING" && r.action == "CLAMP" && r.correlation_id == "clamp-d10" && r.violation_code != RT_V_NONE) ++warn_clamp_crit;
        EXPECT_GE(warn_clamp_sess, 1);
        EXPECT_GE(warn_clamp_crit, 1);
    }

    // (2) MotionSimRunner::StepCycle with failing SessionEventLogger -> fail-closed LOG_ERROR + FAULT_LATCHED + unhomed + detached
    {
        g_test_mono_clock_ns.store(2000000000ULL, std::memory_order_release);
        robotcontroller::dataplane::SessionEventLogger logger(sc / "data_fail", &TestMonoClockNs);
        ASSERT_EQ(logger.OpenSession({"s_clamp_fail", "r6_hard", "welding_torch", "op", "", 0, true}), robotcontroller::dataplane::LogStatus::OK);
        SimulatedFeedbackPort fb;
        MotionSimRunner runner(fb, &logger);
        ASSERT_EQ(runner.LoadRobotPackageFromFile(hard_yml.string()), MotionStatus::OK);
        g_test_mono_clock_ns.fetch_add(10000ULL, std::memory_order_acq_rel);
        ASSERT_EQ(runner.StartHoming(0.20, "hm-cf"), MotionStatus::OK);
        ASSERT_EQ(runner.RunUntilSettled(1000ULL), MotionStatus::OK);
        ASSERT_TRUE(runner.IsHomed());
        ASSERT_EQ(runner.SetOperationMode(OperationMode::AUTO), MotionStatus::OK);

        auto eng = std::make_unique<VlaServoStreamEngine>();
        VlaStreamConfig cfg{};
        cfg.lane = VlaExecutionLane::ACTIVE_LEAF_SKILL;
        cfg.branch = VlaControlBranch::BRANCH_5B_JOINT_FDCC_OSCBF;
        cfg.use_custom_cbf = true;
        cfg.cbf_cfg.dt_s = 0.001;
        cfg.cbf_cfg.enforce_jerk = 0u;
        cfg.cbf_cfg.enforce_braking_omega = 0u;
        cfg.cbf_cfg.enforce_singularity = 0u;
        ASSERT_TRUE(eng->Arm(runner.Package(), cfg, runner.CurrentAllJointPositions()));
        ASSERT_EQ(runner.StartVlaStream(*eng, "clamp-fail"), MotionStatus::OK);
        const uint64_t ep = eng->Telemetry().session_epoch;
        ASSERT_TRUE(eng->WriterGate().TryWriteChunk(MakeValidChunk(ep, 1ULL, runner.CurrentTimeNs(), 6u, runner.CurrentAllJointPositions(), 0.05, 20u, 10u, 10000000u)));
        for (int i = 0; i < 20; ++i) ASSERT_EQ(runner.StepCycle(), MotionStatus::OK);
        // Break logger monotonicity right before reversal triggers SafetyShield violation
        g_test_mono_clock_ns.store(500000ULL, std::memory_order_release);
        ASSERT_TRUE(eng->WriterGate().TryWriteChunk(MakeValidChunk(ep, 2ULL, runner.CurrentTimeNs(), 6u, runner.CurrentAllJointPositions(), -0.05, 20u, 10u, 10000000u)));
        MotionStatus clamp_st = MotionStatus::OK;
        for (int i = 0; i < 30; ++i) {
            clamp_st = runner.StepCycle();
            if (clamp_st != MotionStatus::OK) break;
        }
        EXPECT_EQ(clamp_st, MotionStatus::LOG_ERROR);
        EXPECT_EQ(runner.State(), RunnerState::FAULT_LATCHED);
        EXPECT_FALSE(runner.IsHomed());
        EXPECT_EQ(eng->Phase(), VlaStreamPhase::FAULTED);
        EXPECT_EQ(eng->WriterGate().Lane(), VlaExecutionLane::DISARMED);
    }

    // (3) ~MotionSimRunner() detaches live VlaServoStreamEngine safely & fault_immediate overwrites last_stop_reason
    {
        auto eng = std::make_unique<VlaServoStreamEngine>();
        {
            SimulatedFeedbackPort fb;
            MotionSimRunner runner(fb);
            ASSERT_EQ(runner.LoadRobotPackageFromFile(FixturePath("robot_package_e2_valid.yaml")), MotionStatus::OK);
            ASSERT_EQ(runner.SetOperationMode(OperationMode::AUTO), MotionStatus::OK);
            VlaStreamConfig cfg{}; cfg.lane = VlaExecutionLane::ACTIVE_LEAF_SKILL;
            ASSERT_TRUE(eng->Arm(runner.Package(), cfg, runner.CurrentAllJointPositions()));
            ASSERT_EQ(runner.StartVlaStream(*eng, "dtor-detach"), MotionStatus::OK);
            EXPECT_TRUE(eng->IsArmedActive());
        }  // ~MotionSimRunner() runs while engine is still attached
        EXPECT_FALSE(eng->IsArmedActive());
        EXPECT_EQ(eng->Phase(), VlaStreamPhase::FAULTED);
        EXPECT_EQ(eng->WriterGate().Lane(), VlaExecutionLane::DISARMED);
    }
    {
        robotcore::config::RobotPackage pkg{};
        ASSERT_TRUE(robotcore::config::LoadRobotPackage(FixturePath("robot_package_e2_valid.yaml"), pkg).ok);
        const auto q0 = BuildPackageHomeJoints11(pkg);
        robotcore::rt::RtCycle rtc(pkg.safety, BuildPackageSafetyModel(pkg));
        auto eng = std::make_unique<VlaServoStreamEngine>();
        VlaStreamConfig cfg{}; cfg.lane = VlaExecutionLane::ACTIVE_LEAF_SKILL;
        ASSERT_TRUE(eng->Arm(pkg, cfg, q0));
        ASSERT_TRUE(eng->AttachToRtCycle(rtc, 10000000ULL, q0));
        eng->RequestStop2("initial_stop_reason");
        EXPECT_STREQ(eng->Telemetry().last_stop_reason, "initial_stop_reason");
        // Now pass out-of-limits feedback during STOPPING_STOP2 -> SyncFromFeedback fails -> fault_immediate MUST overwrite last_stop_reason!
        RtFeedbackV1 bad_fb{};
        bad_fb.header = {RT_MAGIC_V1, RT_ABI_VERSION_V1, sizeof(bad_fb), 0u};
        bad_fb.seq = 1u; bad_fb.ts_ns = 11000000ULL; bad_fb.status_flags = RT_STATUS_IDLE; bad_fb.safety.verdict = RT_VERDICT_ACCEPT;
        for (int i = 0; i < 6; ++i) bad_fb.q[i] = q0[static_cast<std::size_t>(i)];
        bad_fb.q[0] = pkg.safety.q_max[0] + 2.0;
        RtCommandV1 cmd{}; bool fin = false;
        eng->Step1ms(bad_fb, 11000000ULL, 1u, cmd, fin);
        EXPECT_EQ(cmd.opcode, RT_OP_NONE);
        EXPECT_EQ(eng->Phase(), VlaStreamPhase::FAULTED);
        EXPECT_STREQ(eng->Telemetry().last_stop_reason, "ruckig_stop2_sync_failed");
    }
}

TEST(V6U6AServoStreamVlaR3, Stress_ActiveToShadowKeepProxyAndDirectArmWriterGateNoRace) {
    // (1) Live LanRxLoop + keep_proxy stress across ACTIVE_LEAF_SKILL -> stop -> SHADOW_CANARY
    {
        const fs::path sc = MakeScratch("keep_proxy_stress");
        const fs::path pkgs = sc / "pkgs", jobs_dir = sc / "jobs", tools_dir = sc / "tools", data_root = sc / "data";
        fs::create_directories(pkgs); fs::create_directories(jobs_dir); fs::create_directories(tools_dir); fs::create_directories(data_root);
        fs::copy_file(FixturePath("robot_package_e2_valid.yaml"), pkgs / "r6.yaml");

        robotcontroller::dataplane::SessionEventLogger logger(data_root);
        ASSERT_EQ(logger.OpenSession({"s_kp", "r6", "welding_torch", "op", "", 0, true}), robotcontroller::dataplane::LogStatus::OK);
        SimulatedFeedbackPort fb;
        robotcontroller::welding::SimulatedWeldProcessPort wp;
        wp.SetGasPressureOk(true); wp.SetIgnitionDelayNs(2000000ULL);
        MotionSimRunner runner(fb, &logger); JobManager jm(runner);
        const IpcWorkspaceConfig ws{pkgs, jobs_dir, tools_dir};
        WeldWorkflowCoordinator weld(runner, jm, wp, ws, &logger);
        CellSharedContext ctx(runner, jm, &weld, ws, "", &logger, 100u, nullptr, "s_kp", true, &wp);
        IpcDispatcher disp(runner, jm, ws, &logger);
        disp.SetWeldCoordinator(&weld); disp.SetCellContext(&ctx);

        ASSERT_EQ(DispatchJson(disp, "SELECT_ROBOT_MODEL", {{"model_id", "r6"}})["type"], "SELECT_ROBOT_MODEL_ACK");
        ASSERT_EQ(DispatchJson(disp, "START_HOMING")["type"], "HOMING_STATE");
        ASSERT_EQ(runner.RunUntilSettled(1000ULL), MotionStatus::OK);
        ASSERT_EQ(DispatchJson(disp, "SET_OPERATION_MODE", {{"mode", "AUTO"}})["type"], "OPERATION_MODE_CHANGED");

        auto r0 = DispatchJson(disp, "ARM_VLA_STREAM", {{"lane", "ACTIVE_LEAF_SKILL"}, {"operator_confirmed", true}});
        ASSERT_EQ(r0["type"], "VLA_STREAM_ARMED") << r0.dump();
        const std::string pull_ep = r0["payload"]["vla_pull_endpoint"].get<std::string>();
        const auto q0 = runner.CurrentAllJointPositions();

        zmq::context_t zctx(1);
        zmq::socket_t push(zctx, zmq::socket_type::push);
        push.set(zmq::sockopt::linger, 0); push.set(zmq::sockopt::sndtimeo, 200);
        push.connect(pull_ep);

        std::atomic<uint64_t> cur_ep{r0["payload"]["session_epoch"].get<uint64_t>()};
        std::atomic<uint64_t> cur_ts{runner.CurrentTimeNs()};
        std::atomic<bool> stop_blast{false};
        std::thread blaster([&]() {
            uint64_t cid = 0ULL;
            while (!stop_blast.load(std::memory_order_acquire)) {
                auto pkt = MakeValidChunk(cur_ep.load(std::memory_order_acquire), ++cid, cur_ts.load(std::memory_order_acquire), 6u, q0, 0.0005);
                (void)push.send(zmq::buffer(&pkt, sizeof(pkt)), zmq::send_flags::dontwait);
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
        });

        for (int iter = 0; iter < 5; ++iter) {
            if (iter > 0) {
                auto ra = DispatchJson(disp, "ARM_VLA_STREAM", {{"lane", "ACTIVE_LEAF_SKILL"}, {"operator_confirmed", true}});
                ASSERT_EQ(ra["type"], "VLA_STREAM_ARMED") << ra.dump();
                EXPECT_EQ(ra["payload"]["vla_pull_endpoint"].get<std::string>(), pull_ep);
                cur_ep.store(ra["payload"]["session_epoch"].get<uint64_t>(), std::memory_order_release);
            }
            for (int t = 0; t < 15; ++t) {
                ASSERT_EQ(runner.StepCycle(), MotionStatus::OK);
                cur_ts.store(runner.CurrentTimeNs(), std::memory_order_release);
            }
            // Stop runner directly (LanRxLoop stays alive -> keep_proxy == true)
            ASSERT_EQ(runner.RequestHoldStop("stress_to_shadow"), MotionStatus::OK);
            ASSERT_EQ(runner.RunUntilSettled(1000ULL), MotionStatus::OK);
            ASSERT_EQ(runner.State(), RunnerState::IDLE);

            // Transition ACTIVE_LEAF_SKILL (stopped, proxy live) -> SHADOW_CANARY while blaster is still hammering!
            auto rsh = DispatchJson(disp, "ARM_VLA_STREAM", {{"lane", "SHADOW_CANARY"}});
            ASSERT_EQ(rsh["type"], "VLA_STREAM_ARMED") << rsh.dump();
            EXPECT_EQ(rsh["payload"]["vla_pull_endpoint"].get<std::string>(), pull_ep);
            EXPECT_EQ(rsh["payload"]["lane"], "SHADOW_CANARY");
            const uint32_t widx_before = ctx.VlaMod()->Engine().WriterGate().Ring().write_idx.load(std::memory_order_acquire);
            const auto dl = std::chrono::steady_clock::now() + std::chrono::milliseconds(1000);
            while (ctx.VlaMod()->Engine().WriterGate().BlockedShadowWrites() < 15ULL && std::chrono::steady_clock::now() < dl) {
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
            }
            const auto tel = ctx.VlaMod()->Engine().Telemetry();
            EXPECT_GE(tel.blocked_shadow_writes, 15ULL);
            EXPECT_EQ(ctx.VlaMod()->Engine().WriterGate().Ring().write_idx.load(std::memory_order_acquire), widx_before);
            EXPECT_EQ(tel.pushed_chunks, 0ULL);
            EXPECT_NE(tel.last_reject_reason, simulator::VlaRejectReason::EpochMismatch);
            EXPECT_EQ(runner.State(), RunnerState::IDLE);
        }

        stop_blast.store(true, std::memory_order_release);
        blaster.join();
        push.close();
        ASSERT_EQ(DispatchJson(disp, "DISARM_VLA_STREAM")["type"], "VLA_STREAM_DISARMED");
    }

    // (2) Direct 2-thread VlaRingWriterGate::TryWriteChunk vs VlaServoStreamEngine::Arm() WaitIdleWriters stress
    {
        robotcore::config::RobotPackage pkg{};
        ASSERT_TRUE(robotcore::config::LoadRobotPackage(FixturePath("robot_package_e2_valid.yaml"), pkg).ok);
        const auto q0 = BuildPackageHomeJoints11(pkg);
        auto eng = std::make_unique<VlaServoStreamEngine>();
        VlaStreamConfig cfg_sh{}; cfg_sh.lane = VlaExecutionLane::SHADOW_CANARY;
        ASSERT_TRUE(eng->Arm(pkg, cfg_sh, q0));
        std::atomic<bool> stop_w{false};
        std::thread writer([&]() {
            uint64_t cid = 0ULL;
            while (!stop_w.load(std::memory_order_acquire)) {
                auto pkt = MakeValidChunk(1ULL, ++cid, 10000000ULL, 6u, q0, 0.001);
                (void)eng->WriterGate().TryWriteChunk(pkt);
            }
        });
        for (int i = 0; i < 150; ++i) {
            eng->WriterGate().SetLane(VlaExecutionLane::ACTIVE_LEAF_SKILL);
            std::this_thread::yield();
            ASSERT_TRUE(eng->Arm(pkg, cfg_sh, q0));
            EXPECT_EQ(eng->WriterGate().Lane(), VlaExecutionLane::SHADOW_CANARY);
        }
        stop_w.store(true, std::memory_order_release);
        writer.join();
        EXPECT_EQ(eng->WriterGate().Lane(), VlaExecutionLane::SHADOW_CANARY);
    }
}

TEST(V6U6AServoStreamVlaR3, Property_BoxOmegaCbfIntervenedAntiWindupAndStop2BackupBraking) {
    // (1) Tight workspace containment zone & aggressive chunk -> cbf_intervened_ticks > 0 + anti-windup keeps 0 Shield rejects
    SimulatedFeedbackPort fb;
    MotionSimRunner runner(fb);
    ASSERT_EQ(runner.LoadRobotPackageFromFile(FixturePath("robot_package_e2_valid.yaml")), MotionStatus::OK);
    ASSERT_EQ(runner.SetOperationMode(OperationMode::AUTO), MotionStatus::OK);
    const auto q0 = runner.CurrentAllJointPositions();
    std::array<double, 3> tcp0{}, rpy0{};
    ASSERT_TRUE(ComputeAuthoritativeTcpPose11(runner.Package(), {"welding_torch", "base", runner.Package().safety.tcp_xyz_mm, runner.Package().safety.tcp_rpy_rad}, q0, tcp0, rpy0));

    robotcore::safety::WorkspaceZoneSetPod tight_z{};
    tight_z.cartesian_count = 1u;
    tight_z.cartesian[0] = {1u, robotcore::safety::ZoneMode::OUTSIDE_STOP, false, {}, {0, 0, 0}, {0, 0, 0},
                            {tcp0[0] - 500.0, tcp0[1] - 500.0, tcp0[2] - 500.0},
                            {tcp0[0] + 500.0, tcp0[1] + 55.0, tcp0[2] + 500.0}};

    auto eng = std::make_unique<VlaServoStreamEngine>();
    VlaStreamConfig cfg{};
    cfg.lane = VlaExecutionLane::ACTIVE_LEAF_SKILL;
    cfg.branch = VlaControlBranch::BRANCH_5B_JOINT_FDCC_OSCBF;
    cfg.policy.trusted_authority_cap_pct = 100u;
    cfg.weld_arc_locked_off = true;
    ASSERT_TRUE(eng->Arm(runner.Package(), cfg, q0, &tight_z));
    ASSERT_EQ(runner.StartVlaStream(*eng, "cbf-aw"), MotionStatus::OK);
    const uint64_t ep = eng->Telemetry().session_epoch;
    // Fast J1 motion pushes TCP +Y straight toward tight_z (+55 mm) & box velocity/jerk limits -> cbf_intervened_ticks > 0!
    auto pkt = MakeValidChunk(ep, 1ULL, runner.CurrentTimeNs(), 6u, q0, 0.015, 100u, 20u, 20000000u);
    ASSERT_TRUE(eng->WriterGate().TryWriteChunk(pkt));
    for (int t = 0; t < 160; ++t) {
        ASSERT_EQ(runner.StepCycle(), MotionStatus::OK);
        ASSERT_EQ(eng->Telemetry().reject_ticks, 0ULL);
    }
    EXPECT_GT(eng->Telemetry().cbf_intervened_ticks, 0ULL);

    // Trigger STOP 2 from active boundary state -> converges cleanly to IDLE with 0 rejects
    ASSERT_EQ(runner.RequestHoldStop("cbf_stop2"), MotionStatus::OK);
    ASSERT_EQ(runner.RunUntilSettled(1500ULL), MotionStatus::OK)
        << "viol=" << runner.LastViolationCode() << " v2=" << robotcore::safety::ToString(eng->Telemetry().last_v2_reason)
        << " phase=" << ToString(eng->Phase()) << " stop=" << eng->Telemetry().last_stop_reason
        << " rej=" << ToString(eng->Telemetry().last_reject_reason) << " cbf_int=" << eng->Telemetry().cbf_intervened_ticks;
    EXPECT_EQ(runner.State(), RunnerState::IDLE);
    EXPECT_EQ(eng->Phase(), VlaStreamPhase::STANDSTILL);
    EXPECT_EQ(eng->Telemetry().reject_ticks, 0ULL);

    // (2) Direct STOPPING_STOP2 with BACKUP_BRAKING (QP_INFEASIBLE via opposing box faces + cbf_margin_eps) converges to IDLE/STANDSTILL with 0 rejects!
    {
        SimulatedFeedbackPort fb2;
        MotionSimRunner run2(fb2);
        ASSERT_EQ(run2.LoadRobotPackageFromFile(FixturePath("robot_package_e2_valid.yaml")), MotionStatus::OK);
        ASSERT_EQ(run2.SetOperationMode(OperationMode::AUTO), MotionStatus::OK);
        const auto q2 = run2.CurrentAllJointPositions();
        robotcore::safety::WorkspaceZoneSetPod wide_z{};
        wide_z.cartesian_count = 1u;
        wide_z.cartesian[0] = {1u, robotcore::safety::ZoneMode::OUTSIDE_STOP, false, {}, {0, 0, 0}, {0, 0, 0},
                               {tcp0[0] - 400.0, tcp0[1] - 400.0, tcp0[2] - 400.0},
                               {tcp0[0] + 400.0, tcp0[1] + 400.0, tcp0[2] + 400.0}};
        auto eng2 = std::make_unique<VlaServoStreamEngine>();
        VlaStreamConfig cfg2{};
        cfg2.lane = VlaExecutionLane::ACTIVE_LEAF_SKILL;
        cfg2.branch = VlaControlBranch::BRANCH_5B_JOINT_FDCC_OSCBF;
        cfg2.use_custom_cbf = true;
        cfg2.cbf_cfg.dt_s = 0.001;
        cfg2.cbf_cfg.cbf_margin_eps = 1.0e5;  // Opposing box faces require +g*dq>=+1e5 & -g*dq>=+1e5 -> deterministic QP_INFEASIBLE -> BACKUP_BRAKING!
        cfg2.cbf_cfg.enforce_jerk = 1u;
        cfg2.cbf_cfg.enforce_braking_omega = 1u;
        cfg2.cbf_cfg.enforce_singularity = 1u;
        cfg2.cbf_cfg.mu_min = 1.0e-4;
        ASSERT_TRUE(eng2->Arm(run2.Package(), cfg2, q2, &wide_z));
        ASSERT_EQ(run2.StartVlaStream(*eng2, "stop2-bk"), MotionStatus::OK);
        const uint64_t bk_before_stop2 = eng2->Telemetry().cbf_backup_ticks;
        ASSERT_EQ(run2.RequestHoldStop("bk_stop2"), MotionStatus::OK);
        ASSERT_EQ(run2.RunUntilSettled(1500ULL), MotionStatus::OK);
        EXPECT_EQ(run2.State(), RunnerState::IDLE);
        EXPECT_EQ(eng2->Phase(), VlaStreamPhase::STANDSTILL);
        EXPECT_GT(eng2->Telemetry().cbf_backup_ticks, bk_before_stop2);
        EXPECT_EQ(eng2->Telemetry().reject_ticks, 0ULL);

        // Also verify moving BACKUP_BRAKING inside STOPPING_STOP2 decelerates smoothly from qd0=0.4 rad/s to 0 with 0 Shield rejects!
        robotcore::rt::RtCycle rtc_b(run2.Package().safety, BuildPackageSafetyModel(run2.Package()));
        ASSERT_TRUE(eng2->Arm(run2.Package(), cfg2, q2, &wide_z));
        uint64_t t_ns = 10000000ULL;
        ASSERT_TRUE(eng2->AttachToRtCycle(rtc_b, t_ns, q2));
        eng2->RequestStop2("moving_bk_stop2");
        std::array<double, 11> qm = q2, qdm{}; qdm[0] = 0.4;
        uint32_t seq_b = 0u; bool fin_b = false;
        for (int k = 0; k < 500 && !fin_b; ++k) {
            t_ns += run2.Package().safety.cycle_ns;
            RtFeedbackV1 fbm{};
            fbm.header = {RT_MAGIC_V1, RT_ABI_VERSION_V1, sizeof(fbm), 0u};
            fbm.seq = ++seq_b; fbm.ts_ns = t_ns; fbm.status_flags = RT_STATUS_RUNNING; fbm.safety.verdict = RT_VERDICT_ACCEPT;
            for (int j = 0; j < 6; ++j) { fbm.q[j] = qm[static_cast<std::size_t>(j)]; fbm.qd[j] = qdm[static_cast<std::size_t>(j)]; }
            RtCommandV1 cmdb{};
            eng2->Step1ms(fbm, t_ns, seq_b, cmdb, fin_b);
            const auto pb = rtc_b.Prepare(cmdb, fbm, t_ns);
            eng2->OnPostPrepare(pb, rtc_b);
            ASSERT_EQ(pb.safety.verdict, RT_VERDICT_ACCEPT);
            for (int j = 0; j < 6; ++j) { qm[static_cast<std::size_t>(j)] = pb.command.q[j]; qdm[static_cast<std::size_t>(j)] = pb.command.qd[j]; }
        }
        EXPECT_TRUE(fin_b);
        EXPECT_GE(eng2->Telemetry().cbf_backup_ticks, 50ULL);
        EXPECT_EQ(eng2->Telemetry().reject_ticks, 0ULL);
        EXPECT_LE(std::fabs(qdm[0]), 1.0e-9);
    }
}

TEST(V6U6AServoStreamVlaR3, Property_9DofPositionerContactWall5A5BAndStartQ11OffsetNoSpike) {
    // (1) 9-DOF workcell with strongly rotated non-zero positioner angles (pos_tilt + pos_rot) + ContactWallBench on 5A & 5B
    for (const VlaControlBranch br : {VlaControlBranch::BRANCH_5A_CARTESIAN_FDCC_CBF, VlaControlBranch::BRANCH_5B_JOINT_FDCC_OSCBF}) {
        for (const uint8_t wf : std::array<uint8_t, 2>{static_cast<uint8_t>(VLA_FRAME_WORKPIECE), static_cast<uint8_t>(VLA_FRAME_BASE)}) {
            SCOPED_TRACE(std::string(ToString(br)) + "_wf_" + std::to_string(wf));
            SimulatedFeedbackPort fb;
            MotionSimRunner runner(fb);
            ASSERT_EQ(runner.LoadRobotPackageFromFile(FixturePath("ndof_workcell_6r_track_pos_9dof.yaml")), MotionStatus::OK);
            // Jog positioner tilt (idx 7) and rot (idx 8) further away from zero so R_world_to_wp is strongly non-identity
            ASSERT_EQ(runner.StartJogJoint(7, 0.35, 0.20, "jog-pos7"), MotionStatus::OK);
            for (int t = 0; t < 5000 && runner.State() != RunnerState::IDLE; ++t) { (void)runner.RefreshJogKeepalive(); ASSERT_EQ(runner.StepCycle(), MotionStatus::OK); }
            ASSERT_EQ(runner.State(), RunnerState::IDLE);
            ASSERT_EQ(runner.StartJogJoint(8, 0.55, 0.20, "jog-pos8"), MotionStatus::OK);
            for (int t = 0; t < 5000 && runner.State() != RunnerState::IDLE; ++t) { (void)runner.RefreshJogKeepalive(); ASSERT_EQ(runner.StepCycle(), MotionStatus::OK); }
            ASSERT_EQ(runner.State(), RunnerState::IDLE);
            ASSERT_EQ(runner.SetOperationMode(OperationMode::AUTO), MotionStatus::OK);

            const auto q0 = runner.CurrentAllJointPositions();
            ASSERT_GT(std::fabs(q0[7]), 0.4);
            ASSERT_GT(std::fabs(q0[8]), 0.8);
            std::array<double, 3> tcp0{}, rpy0{};
            ASSERT_TRUE(ComputeAuthoritativeTcpPose11(runner.Package(), {"welding_torch", "base", runner.Package().safety.tcp_xyz_mm, runner.Package().safety.tcp_rpy_rad}, q0, tcp0, rpy0));

            VlaStreamConfig cfg{};
            cfg.lane = VlaExecutionLane::ACTIVE_LEAF_SKILL;
            cfg.branch = br;
            cfg.enable_contact_wall = true;
            cfg.contact_wall = simulator::ContactWallConfig::CompliantPad();
            // Place wall slightly above current TCP - 0.15 mm so gentle contact engages immediately on both 5A and 5B
            cfg.contact_wall.wall_point_m = {tcp0[0] * 1.0e-3, tcp0[1] * 1.0e-3, (tcp0[2] + 0.05) * 1.0e-3};
            cfg.contact_wall.wall_normal = {0.0, 0.0, 1.0};

            auto eng = std::make_unique<VlaServoStreamEngine>();
            ASSERT_TRUE(eng->Arm(runner.Package(), cfg, q0));
            ASSERT_EQ(runner.StartVlaStream(*eng, "9dof-wall"), MotionStatus::OK);
            const uint64_t ep = eng->Telemetry().session_epoch;
            bool saw_contact = false;
            for (int tick = 0; tick < 120; ++tick) {
                if (tick % 20 == 0) {
                    auto pkt = MakeValidChunk(ep, static_cast<uint64_t>(tick / 20 + 1), runner.CurrentTimeNs(), 9u, q0, 0.0003, 20u, 15u, 20000000u, 250000000ULL, true, 8.0f, 0x07u, wf);
                    ASSERT_TRUE(eng->WriterGate().TryWriteChunk(pkt));
                }
                ASSERT_EQ(runner.StepCycle(), MotionStatus::OK);
                const auto tel = eng->Telemetry();
                if (tel.contact_in_contact) saw_contact = true;
                ASSERT_FALSE(tel.contact_overload_latched);
                ASSERT_EQ(tel.reject_ticks, 0ULL);
            }
            EXPECT_TRUE(saw_contact);
            ASSERT_EQ(runner.RequestHoldStop("9dof_done"), MotionStatus::OK);
            ASSERT_EQ(runner.RunUntilSettled(1000ULL), MotionStatus::OK);
            EXPECT_EQ(runner.State(), RunnerState::IDLE);
            EXPECT_EQ(eng->Telemetry().reject_ticks, 0ULL);
        }
    }

    // (2) start_q11 != init_q_ (within 1e-3) on 9-DOF with ContactWallBench -> 0 tick-1 velocity spike & 0 spurious rt_rollbacks!
    {
        robotcore::config::RobotPackage pkg{};
        ASSERT_TRUE(robotcore::config::LoadRobotPackage(FixturePath("ndof_workcell_6r_track_pos_9dof.yaml"), pkg).ok);
        const auto init_q = BuildPackageHomeJoints11(pkg);
        auto start_q = init_q;
        start_q[0] += 8.0e-4;  // ~0.9 mm TCP shift -> without prev_tcp_m_ refresh, tick-1 v_mps would be ~0.9 m/s -> huge damping spike!
        robotcore::kinematics::FkTransform wp_s{}, w_s{};
        robotcore::kinematics::NdofJacobian6x11 j_s{};
        ASSERT_EQ(robotcore::kinematics::ComputeNdofWorkcellRelativeFkAndJacobian(pkg.ndof_urdf, start_q, pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad, wp_s, j_s, &w_s), robotcore::kinematics::NdofStatus::OK);

        VlaStreamConfig cfg{};
        cfg.lane = VlaExecutionLane::ACTIVE_LEAF_SKILL;
        cfg.branch = VlaControlBranch::BRANCH_5A_CARTESIAN_FDCC_CBF;
        cfg.enable_contact_wall = true;
        cfg.contact_wall = simulator::ContactWallConfig::HardSteel();
        cfg.contact_wall.delay_ticks = 0u;
        cfg.contact_wall.damping_ns_per_m = 500.0;  // Amplifies any spurious tick-1 velocity spike!
        // Place wall 0.01 mm above start_q TCP (stationary penetration = 1e-5 m -> static force = 1.0 N; a 0.9 m/s spike would add ~450 N!)
        cfg.contact_wall.wall_point_m = {w_s[3] * 1.0e-3, w_s[7] * 1.0e-3, (w_s[11] + 0.01) * 1.0e-3};
        cfg.contact_wall.wall_normal = {0.0, 0.0, 1.0};

        auto eng = std::make_unique<VlaServoStreamEngine>();
        ASSERT_TRUE(eng->Arm(pkg, cfg, init_q));
        robotcore::rt::RtCycle rtc(pkg.safety, BuildPackageSafetyModel(pkg));
        ASSERT_TRUE(eng->AttachToRtCycle(rtc, 10000000ULL, start_q));
        EXPECT_EQ(eng->Telemetry().rt_rollbacks, 0ULL);

        RtFeedbackV1 fb{};
        fb.header = {RT_MAGIC_V1, RT_ABI_VERSION_V1, sizeof(fb), 0u};
        fb.seq = 1u; fb.ts_ns = 11000000ULL; fb.status_flags = RT_STATUS_IDLE; fb.safety.verdict = RT_VERDICT_ACCEPT;
        for (int i = 0; i < 9; ++i) fb.q[i] = start_q[static_cast<std::size_t>(i)];
        RtCommandV1 cmd{}; bool fin = false;
        eng->Step1ms(fb, 11000000ULL, 1u, cmd, fin);
        const auto tel = eng->Telemetry();
        EXPECT_FALSE(tel.contact_overload_latched);
        EXPECT_LT(std::fabs(tel.contact_normal_force_n), 5.0);  // Static ~1 N, 0 velocity spike!
    }
}

TEST(V6U6AServoStreamVlaR3, Unit_PayloadDeratingLogErrOnArmBoundsAndAutonomyBeadRejectLatch) {
    // (1) Payload derating validation in Arm() + Wave7() live scaling check
    {
        robotcore::config::RobotPackage pkg{};
        ASSERT_TRUE(robotcore::config::LoadRobotPackage(FixturePath("robot_package_e2_valid.yaml"), pkg).ok);
        const auto q0 = BuildPackageHomeJoints11(pkg);
        auto eng = std::make_unique<VlaServoStreamEngine>();
        for (const double bad_s : {0.0, -0.5, 1.01, std::numeric_limits<double>::quiet_NaN()}) {
            VlaStreamConfig c1{}; c1.payload_velocity_scale = bad_s;
            EXPECT_FALSE(eng->Arm(pkg, c1, q0));
            VlaStreamConfig c2{}; c2.payload_accel_jerk_scale = bad_s;
            EXPECT_FALSE(eng->Arm(pkg, c2, q0));
        }
    }

    const fs::path sc = MakeScratch("pay_log_bead");
    const fs::path pkgs = sc / "pkgs", jobs_dir = sc / "jobs", tools_dir = sc / "tools", data_root = sc / "data";
    fs::create_directories(pkgs); fs::create_directories(jobs_dir); fs::create_directories(tools_dir); fs::create_directories(data_root);
    fs::copy_file(FixturePath("robot_package_e2_valid.yaml"), pkgs / "r6.yaml");

    // In-process mock perception REP for Autonomy bead reject latch test
    zmq::context_t zctx(1);
    zmq::socket_t perc_rep(zctx, zmq::socket_type::rep);
    perc_rep.set(zmq::sockopt::linger, 0);
    perc_rep.bind("tcp://127.0.0.1:0");
    const std::string perc_ep = perc_rep.get(zmq::sockopt::last_endpoint);
    std::atomic<bool> stop_perc{false};
    std::array<double, 16> world_wp{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    const std::string sha_a(64, 'a');
    std::thread perc_thr([&]() {
        while (!stop_perc.load(std::memory_order_acquire)) {
            zmq::pollitem_t it{perc_rep.handle(), 0, ZMQ_POLLIN, 0};
            zmq::poll(&it, 1, std::chrono::milliseconds(5));
            if ((it.revents & ZMQ_POLLIN) == 0) continue;
            zmq::message_t m;
            if (!perc_rep.recv(m, zmq::recv_flags::dontwait)) continue;
            const auto r = nlohmann::json::parse(m.to_string(), nullptr, false);
            const std::string cid = r.value("correlation_id", ""), t = r.value("type", "");
            const auto& pl = r["payload"];
            auto reply = [&](const char* rt, nlohmann::json body) {
                const std::string s = nlohmann::json{{"schema_version", "perception-ipc/0.1"}, {"type", rt}, {"correlation_id", cid}, {"ts_ms", 1}, {"payload", std::move(body)}}.dump();
                perc_rep.send(zmq::buffer(s), zmq::send_flags::none);
            };
            if (t == "GET_MODEL_REGISTRY") {
                reply("MODEL_REGISTRY", {{"ok", true}, {"revision", 1}, {"active", {{"model_id", "m1"}, {"model_version", "0.1.0"}, {"manifest_sha256", sha_a}, {"lane", "active"}}}, {"has_canary", false}, {"has_previous", false}, {"shadow_enabled", false}, {"shadow_budget_ms", 100}, {"shadow_completed", 0}, {"shadow_faults", 0}});
            } else if (t == "SET_WORLD_SNAPSHOT") {
                for (const auto& f : pl["world_snapshot"]["frames"]) if (f.value("frame_id", "") == "wp_vla") for (std::size_t i = 0; i < 16u; ++i) world_wp[i] = f["transform_parent_to_frame"][i].get<double>();
                reply("WORLD_SNAPSHOT_ACK", {{"ok", true}, {"scene_revision", 1}});
            } else if (t == "LOCATE_WORKPIECE_6D") {
                const uint64_t now_ns = robotcontroller::dataplane::DefaultMonotonicNowNs();
                reply("WORKPIECE_POSE_PROPOSAL", {{"ok", true}, {"workpiece_pose_proposal", {{"proposal_id", "p1"}, {"workpiece_frame_id", "wp_vla"}, {"review_status", "proposal"}, {"model_id", "icp"}, {"model_version", "0.1.0"}, {"model_sha256", sha_a}, {"ts_ns", now_ns}, {"T_base_workpiece", world_wp}, {"confidence", 0.96}, {"inlier_ratio", 0.92}, {"icp_rms_mm", 0.15}, {"latency_ms", 10.0}}}, {"world_snapshot", {{"schema_version", "world-snapshot/0.1"}, {"ts_ns", now_ns}}}});
            } else if (t == "INSPECT_WELD_BEAD") {
                const uint64_t now_ns = robotcontroller::dataplane::DefaultMonotonicNowNs();
                reply("WELD_BEAD_INSPECTION", {{"ok", true}, {"weld_bead_inspection", {{"proposal_id", "b1"}, {"seam_id", "s1"}, {"workpiece_frame_id", "wp_vla"}, {"review_status", "proposal"}, {"quality_class", "REJECT_DEFECT"}, {"rework_permitted", false}, {"defect_reason", "undercut_reject"}, {"model_id", "bead"}, {"model_version", "0.1.0"}, {"model_sha256", sha_a}, {"ts_ns", now_ns}, {"max_undercut_mm", 1.2}}}, {"world_snapshot", {{"schema_version", "world-snapshot/0.1"}}}});
            } else {
                reply("ERROR", {{"ok", false}, {"error_code", "UNSUPPORTED_COMMAND"}});
            }
        }
    });

    g_test_mono_clock_ns.store(3000000000ULL, std::memory_order_release);
    robotcontroller::dataplane::SessionEventLogger logger(data_root, &TestMonoClockNs);
    ASSERT_EQ(logger.OpenSession({"s_plb", "r6", "welding_torch", "op", "", 0, true}), robotcontroller::dataplane::LogStatus::OK);
    SimulatedFeedbackPort fb;
    robotcontroller::welding::SimulatedWeldProcessPort wp;
    wp.SetGasPressureOk(true); wp.SetIgnitionDelayNs(2000000ULL);
    MotionSimRunner runner(fb, &logger); JobManager jm(runner);
    const IpcWorkspaceConfig ws{pkgs, jobs_dir, tools_dir};
    WeldWorkflowCoordinator weld(runner, jm, wp, ws, &logger);
    CellSharedContext ctx(runner, jm, &weld, ws, perc_ep, &logger, 250u, nullptr, "s_plb", true, &wp);
    IpcDispatcher disp(runner, jm, ws, &logger);
    disp.SetWeldCoordinator(&weld); disp.SetCellContext(&ctx);

    ASSERT_EQ(DispatchJson(disp, "SELECT_ROBOT_MODEL", {{"model_id", "r6"}})["type"], "SELECT_ROBOT_MODEL_ACK");
    g_test_mono_clock_ns.fetch_add(10000ULL, std::memory_order_acq_rel);
    ASSERT_EQ(DispatchJson(disp, "START_HOMING")["type"], "HOMING_STATE");
    ASSERT_EQ(runner.RunUntilSettled(1000ULL), MotionStatus::OK);
    ASSERT_TRUE(runner.IsHomed());

    // (2) wall_offset_z_mm & wall_point_m range validation (MINOR-2)
    EXPECT_EQ(DispatchJson(disp, "ARM_VLA_STREAM", {{"lane", "SHADOW_CANARY"}, {"wall_offset_z_mm", 20000.0}})["payload"]["error_code"], "INVALID_PAYLOAD");
    EXPECT_EQ(DispatchJson(disp, "ARM_VLA_STREAM", {{"lane", "SHADOW_CANARY"}, {"wall_point_m", {2000.0, 0.0, 0.0}}})["payload"]["error_code"], "INVALID_PAYLOAD");

    // (3) Wave7() heavy payload derating -> velocity & accel limits are scaled down during ACTIVE_LEAF_SKILL
    //     First verify direct engine derating enforcement (strict bound qd0 <= qd_max * 0.35), then verify Wave7() IPC plumbing
    {
        robotcore::config::RobotPackage pkg_fast{};
        ASSERT_TRUE(robotcore::config::LoadRobotPackage(FixturePath("robot_package_e2_valid.yaml"), pkg_fast).ok);
        pkg_fast.safety.travel_speed_max_mm_s = 5000.0;
        const auto q0 = BuildPackageHomeJoints11(pkg_fast);
        SimulatedFeedbackPort fb_d; fb_d.ConfigureFromSafety11(pkg_fast.safety, q0);
        uint64_t t_ns = 10000000ULL; fb_d.SyncInitialJoints11(q0, t_ns);
        robotcore::rt::RtCycle rtc_d(pkg_fast.safety, BuildPackageSafetyModel(pkg_fast));
        auto eng_d = std::make_unique<VlaServoStreamEngine>();
        VlaStreamConfig cfg_d{};
        cfg_d.lane = VlaExecutionLane::ACTIVE_LEAF_SKILL;
        cfg_d.branch = VlaControlBranch::BRANCH_5B_JOINT_FDCC_OSCBF;
        cfg_d.weld_arc_locked_off = true; cfg_d.policy.trusted_authority_cap_pct = 100u;
        cfg_d.payload_velocity_scale = 0.35; cfg_d.payload_accel_jerk_scale = 0.40;
        ASSERT_TRUE(eng_d->Arm(pkg_fast, cfg_d, q0));
        ASSERT_TRUE(eng_d->AttachToRtCycle(rtc_d, t_ns, q0));
        double pk_qd = 0.0, pk_qdd = 0.0; uint32_t seq = 0u; bool fin = false;
        const uint64_t ep_d = eng_d->Telemetry().session_epoch;
        for (int k = 0; k < 850; ++k) {
            if (k % 40 == 0) {
                const auto f_now = fb_d.ReadFeedback(t_ns);
                std::array<double, 11> qc{}; for (int j = 0; j < 6; ++j) qc[static_cast<std::size_t>(j)] = f_now.q[j];
                auto pk = MakeValidChunk(ep_d, static_cast<uint64_t>(k / 40 + 1), t_ns, 6u, qc, 0.025, 100u, 25u, 10000000u, 300000000ULL);
                for (uint16_t w = 0; w < 25u; ++w) pk.wp[w].q[0] = std::min(pkg_fast.safety.q_max[0] - 0.1, qc[0] + 0.025 * static_cast<double>(w + 1u));
                pk.meta.crc32 = simulator::ComputeVlaChunkCrc32c(pk);
                ASSERT_TRUE(eng_d->WriterGate().TryWriteChunk(pk));
            }
            t_ns += pkg_fast.safety.cycle_ns;
            const auto f = fb_d.ReadFeedback(t_ns);
            RtCommandV1 cmd{}; eng_d->Step1ms(f, t_ns, ++seq, cmd, fin);
            const auto p = rtc_d.Prepare(cmd, f, t_ns);
            fb_d.ApplyPreparedCommand(p, t_ns); eng_d->OnPostPrepare(p, rtc_d);
            ASSERT_EQ(p.safety.verdict, RT_VERDICT_ACCEPT);
            pk_qd = std::max(pk_qd, std::fabs(p.command.qd[0]));
            pk_qdd = std::max(pk_qdd, std::fabs(rtc_d.GetLastAppliedAcceleration()[0]));
        }
        const double max_qd_der = pkg_fast.safety.qd_max[0] * 0.35;
        const double max_qdd_der = pkg_fast.safety.qdd_max[0] * 0.40;
        EXPECT_GT(pk_qd, 0.7 * max_qd_der);
        EXPECT_LE(pk_qd, max_qd_der + 1.0e-3);
        EXPECT_GT(pk_qdd, 0.7 * max_qdd_der);
        EXPECT_LE(pk_qdd, max_qdd_der + 5.0e-2);
    }
    const auto pv = DispatchJson(disp, "CONFIGURE_TOOL_PAYLOAD", {{"mass_kg", 8.5}, {"cog_xyz_mm", {0.0, 0.0, 120.0}}, {"principal_inertia_kgm2", {0.08, 0.08, 0.04}}, {"load_verified", true}});
    ASSERT_EQ(pv["type"], "TOOL_PAYLOAD_CONFIGURED") << pv.dump();
    const double v_scale = pv["payload"].value("velocity_scale", 1.0);
    const double aj_scale = pv["payload"].value("accel_jerk_scale", 1.0);
    ASSERT_LT(v_scale, 0.99);
    ASSERT_LT(aj_scale, 0.99);

    ASSERT_EQ(DispatchJson(disp, "SET_OPERATION_MODE", {{"mode", "AUTO"}})["type"], "OPERATION_MODE_CHANGED");
    g_test_mono_clock_ns.fetch_add(10000ULL, std::memory_order_acq_rel);
    auto r_der = DispatchJson(disp, "ARM_VLA_STREAM", {{"lane", "ACTIVE_LEAF_SKILL"}, {"branch", "BRANCH_5B"}, {"operator_confirmed", true}, {"weld_arc_locked_off", true}, {"trusted_authority_cap_pct", 100}});
    ASSERT_EQ(r_der["type"], "VLA_STREAM_ARMED") << r_der.dump();
    const double derated_qd0_max = runner.Package().safety.qd_max[0] * v_scale;
    const uint64_t ep_ipc = r_der["payload"]["session_epoch"].get<uint64_t>();
    double peak_qd0 = 0.0;
    for (int t = 0; t < 260; ++t) {
        if (t % 40 == 0) {
            auto pkt_fast = MakeValidChunk(ep_ipc, static_cast<uint64_t>(t / 40 + 1), runner.CurrentTimeNs(), 6u, runner.CurrentAllJointPositions(), 0.006, 100u, 20u, 20000000u);
            ASSERT_TRUE(ctx.VlaMod()->Engine().WriterGate().TryWriteChunk(pkt_fast));
        }
        ASSERT_EQ(runner.StepCycle(), MotionStatus::OK);
        peak_qd0 = std::max(peak_qd0, std::fabs(runner.CurrentAllJointVelocities()[0]));
    }
    EXPECT_GT(peak_qd0, 0.1) << "phase=" << ToString(ctx.VlaMod()->Engine().Phase())
        << " stop=" << ctx.VlaMod()->Engine().Telemetry().last_stop_reason
        << " rej=" << ToString(ctx.VlaMod()->Engine().Telemetry().last_reject_reason)
        << " acc=" << ctx.VlaMod()->Engine().Telemetry().accepted_chunks
        << " cbf_int=" << ctx.VlaMod()->Engine().Telemetry().cbf_intervened_ticks;
    EXPECT_LE(peak_qd0, derated_qd0_max + 1.0e-3);
    g_test_mono_clock_ns.fetch_add(10000ULL, std::memory_order_acq_rel);
    ASSERT_EQ(DispatchJson(disp, "DISARM_VLA_STREAM")["type"], "VLA_STREAM_DISARMED");
    ASSERT_EQ(runner.RunUntilSettled(1000ULL), MotionStatus::OK);
    ASSERT_EQ(DispatchJson(disp, "DISARM_VLA_STREAM")["type"], "VLA_STREAM_DISARMED");

    // (4) LogOperatorEvent failure on ARM_VLA_STREAM (BEFORE StartVlaStream!) -> returns LOG_ERROR and keeps runner == IDLE!
    const uint64_t saved_clk = g_test_mono_clock_ns.load(std::memory_order_acquire);
    g_test_mono_clock_ns.store(1000ULL, std::memory_order_release);  // non-monotonic -> LogOperatorEvent fails
    auto r_logerr = DispatchJson(disp, "ARM_VLA_STREAM", {{"lane", "ACTIVE_LEAF_SKILL"}, {"operator_confirmed", true}});
    EXPECT_EQ(r_logerr["type"], "ERROR");
    EXPECT_EQ(r_logerr["payload"]["error_code"], "LOG_ERROR");
    EXPECT_EQ(runner.State(), RunnerState::IDLE);
    EXPECT_FALSE(ctx.VlaMod()->IsArmed());
    EXPECT_FALSE(ctx.IsVlaStreamActive());
    g_test_mono_clock_ns.store(saved_clk + 100000ULL, std::memory_order_release);

    // (5) AutonomyMod()->IsBeadRejectLatched() directly via RUN_APPROVED_SKILL_AUTONOMOUS(undercut_reject) -> blocks ARM_VLA_STREAM!
    ASSERT_EQ(DispatchJson(disp, "SET_OPERATION_MODE", {{"mode", "MANUAL_T1"}})["type"], "OPERATION_MODE_CHANGED");
    const auto q_cur = runner.CurrentAllJointPositions();
    std::array<double, 3> tx{}, tr{};
    ASSERT_TRUE(ComputeAuthoritativeTcpPose11(runner.Package(), jm.ActiveToolSnapshot(), q_cur, tx, tr));
    ASSERT_EQ(DispatchJson(disp, "START_BASE_CALIBRATION", {{"frame_id", "wp_vla"}})["type"], "BASE_CALIBRATION_STARTED");
    ASSERT_EQ(DispatchJson(disp, "RECORD_BASE_POINT", {{"point_base_mm", {tx[0], tx[1], tx[2]}}})["type"], "BASE_POINT_RECORDED");
    ASSERT_EQ(DispatchJson(disp, "RECORD_BASE_POINT", {{"point_base_mm", {tx[0] + 50.0, tx[1], tx[2]}}})["type"], "BASE_POINT_RECORDED");
    ASSERT_EQ(DispatchJson(disp, "RECORD_BASE_POINT", {{"point_base_mm", {tx[0], tx[1] + 50.0, tx[2]}}})["type"], "BASE_POINT_RECORDED");
    ASSERT_EQ(DispatchJson(disp, "FINISH_BASE_CALIBRATION")["type"], "BASE_CALIBRATION_FINISHED");
    ASSERT_EQ(DispatchJson(disp, "SET_WELD_RECIPE", {{"recipe_id", "mig_vla"}, {"wire_feed_mm_min", 6000.0}, {"voltage_v", 21.0}, {"current_a", 180.0}, {"travel_speed_mm_s", 80.0}, {"preflow_ms", 2.0}, {"postflow_ms", 2.0}})["type"], "WELD_RECIPE_ACK");
    const std::string sf_json = nlohmann::json{
        {"schema_version", "skill-flow/1.0"}, {"program_id", "sf_vla"}, {"module_name", "VLA"},
        {"nodes", {
            {{"type", "lin"}, {"node_id", "n1"}, {"target_xyz_rpy_mm_rad", {tx[0] + 5.0, tx[1], tx[2], tr[0], tr[1], tr[2]}}, {"speed_mm_s", 100.0}},
            {{"type", "arc_start"}, {"node_id", "n2"}, {"recipe_id", "mig_vla"}},
            {{"type", "lin"}, {"node_id", "n3"}, {"target_xyz_rpy_mm_rad", {tx[0] + 12.0, tx[1], tx[2], tr[0], tr[1], tr[2]}}, {"speed_mm_s", 80.0}},
            {{"type", "arc_end"}, {"node_id", "n4"}}
        }}}.dump();
    g_test_mono_clock_ns.fetch_add(10000ULL, std::memory_order_acq_rel);
    ASSERT_EQ(DispatchJson(disp, "REGISTER_SKILL_TEMPLATE", {{"template_id", "tpl_vla"}, {"skill_flow_json", sf_json}, {"workpiece_frame_id", "wp_vla"}, {"allowed_pose_envelope", {{"dx_max_mm", 6.0}, {"dy_max_mm", 6.0}, {"dz_max_mm", 4.0}, {"droll_max_deg", 2.0}, {"dpitch_max_deg", 2.0}, {"dyaw_max_deg", 3.0}}}})["type"], "SKILL_TEMPLATE_REGISTERED");
    ASSERT_EQ(DispatchJson(disp, "VERIFY_SKILL_TEMPLATE_ENVELOPE", {{"template_id", "tpl_vla"}})["type"], "SKILL_TEMPLATE_ENVELOPE_VERIFIED");
    ASSERT_EQ(DispatchJson(disp, "FREEZE_SKILL_TEMPLATE", {{"template_id", "tpl_vla"}, {"preview_3d_confirmed", true}, {"operator_freeze_confirmed", true}})["type"], "SKILL_TEMPLATE_FROZEN");
    ASSERT_EQ(DispatchJson(disp, "SET_OPERATION_MODE", {{"mode", "AUTO"}})["type"], "OPERATION_MODE_CHANGED");
    g_test_mono_clock_ns.fetch_add(10000ULL, std::memory_order_acq_rel);
    auto r_bead = DispatchJson(disp, "RUN_APPROVED_SKILL_AUTONOMOUS", {{"template_id", "tpl_vla"}, {"bead_qa_preset", "undercut_reject"}});
    EXPECT_EQ(r_bead["type"], "ERROR") << r_bead.dump();
    ASSERT_TRUE(ctx.AutonomyMod()->IsBeadRejectLatched()) << r_bead.dump();

    auto r_blk = DispatchJson(disp, "ARM_VLA_STREAM", {{"lane", "ACTIVE_LEAF_SKILL"}, {"operator_confirmed", true}});
    EXPECT_EQ(r_blk["type"], "ERROR");
    EXPECT_EQ(r_blk["payload"]["error_code"], "PREFLIGHT_FAILED");
    EXPECT_EQ(r_blk["payload"]["detail"], "bead_reject_latched");

    // Clear bead reject in MANUAL_T1 + reset Orchestrator COMPLETED->IDLE via STOP_JOB -> ARM_VLA_STREAM succeeds again
    ASSERT_EQ(DispatchJson(disp, "SET_OPERATION_MODE", {{"mode", "MANUAL_T1"}})["type"], "OPERATION_MODE_CHANGED");
    g_test_mono_clock_ns.fetch_add(10000ULL, std::memory_order_acq_rel);
    ASSERT_EQ(DispatchJson(disp, "ACK_AUTONOMY_BEAD_REJECT", {{"visual_inspection_confirmed", true}, {"operator_reset_confirmed", true}})["type"], "AUTONOMY_BEAD_REJECT_ACKED");
    ASSERT_FALSE(ctx.AutonomyMod()->IsBeadRejectLatched());
    ASSERT_EQ(DispatchJson(disp, "STOP_JOB")["type"], "JOB_STOPPED");
    ASSERT_EQ(DispatchJson(disp, "SET_OPERATION_MODE", {{"mode", "AUTO"}})["type"], "OPERATION_MODE_CHANGED");
    g_test_mono_clock_ns.fetch_add(10000ULL, std::memory_order_acq_rel);
    auto r_after_ack = DispatchJson(disp, "ARM_VLA_STREAM", {{"lane", "ACTIVE_LEAF_SKILL"}, {"operator_confirmed", true}});
    ASSERT_EQ(r_after_ack["type"], "VLA_STREAM_ARMED") << r_after_ack.dump();
    ASSERT_EQ(DispatchJson(disp, "DISARM_VLA_STREAM")["type"], "VLA_STREAM_DISARMED");
    ASSERT_EQ(runner.RunUntilSettled(1000ULL), MotionStatus::OK);

    stop_perc.store(true, std::memory_order_release);
    perc_thr.join();
    perc_rep.close();
}

TEST(V6U6AServoStreamVlaR3, Adversarial_ContactWallPlusWorkspaceZoneAnd1DofAxisZoneAntiWindup) {
    // Attack 1A: HardSteel ContactWallBench (f_des_z = 12 N) + active Cartesian WorkspaceZone CBF (y_max = tcp0_y + 15 mm)
    // Send a smooth advancing chunk driving TCP +Y straight into the +15 mm Cartesian CBF while pressing +12 N into HardSteel!
    for (const VlaControlBranch br : {VlaControlBranch::BRANCH_5A_CARTESIAN_FDCC_CBF, VlaControlBranch::BRANCH_5B_JOINT_FDCC_OSCBF}) {
        SCOPED_TRACE(std::string("Attack1A_") + ToString(br));
        SimulatedFeedbackPort fb;
        MotionSimRunner runner(fb);
        ASSERT_EQ(runner.LoadRobotPackageFromFile(FixturePath("robot_package_e2_valid.yaml")), MotionStatus::OK);
        ASSERT_EQ(runner.SetOperationMode(OperationMode::AUTO), MotionStatus::OK);
        const auto q0 = runner.CurrentAllJointPositions();
        std::array<double, 3> tcp0{}, rpy0{};
        ASSERT_TRUE(ComputeAuthoritativeTcpPose11(runner.Package(), {"welding_torch", "base", runner.Package().safety.tcp_xyz_mm, runner.Package().safety.tcp_rpy_rad}, q0, tcp0, rpy0));

        robotcore::safety::WorkspaceZoneSetPod tight_y{};
        tight_y.cartesian_count = 1u;
        tight_y.cartesian[0] = {1u, robotcore::safety::ZoneMode::OUTSIDE_STOP, false, {}, {0, 0, 0}, {0, 0, 0},
                                {tcp0[0] - 500.0, tcp0[1] - 500.0, tcp0[2] - 500.0},
                                {tcp0[0] + 500.0, tcp0[1] + 15.0, tcp0[2] + 500.0}};

        VlaStreamConfig cfg{};
        cfg.lane = VlaExecutionLane::ACTIVE_LEAF_SKILL;
        cfg.branch = br;
        cfg.enable_contact_wall = true;
        cfg.contact_wall = simulator::ContactWallConfig::HardSteel();
        cfg.contact_wall.wall_point_m = {tcp0[0] * 1.0e-3, tcp0[1] * 1.0e-3, (tcp0[2] - 0.10) * 1.0e-3};
        cfg.contact_wall.wall_normal = {0.0, 0.0, 1.0};
        cfg.policy.trusted_authority_cap_pct = 100u;
        cfg.policy.max_lease_ns = 1000000000ULL;
        cfg.policy.max_silence_ns = 1000000000ULL;
        cfg.policy.max_obs_age_ns = 1000000000ULL;
        cfg.weld_arc_locked_off = true;

        auto eng = std::make_unique<VlaServoStreamEngine>();
        ASSERT_TRUE(eng->Arm(runner.Package(), cfg, q0, &tight_y));
        ASSERT_EQ(runner.StartVlaStream(*eng, "cw-cbf"), MotionStatus::OK);
        const uint64_t ep = eng->Telemetry().session_epoch;
        // Single 500 ms smooth chunk (50 x 10 ms) ramping J0 linearly from 0 to -0.05 rad (TCP +Y by ~25 mm, past +15 mm zone!)
        // with VLA_WP_HAS_VEL so Ruckig tracks monotonically with zero runway backup.
        auto pkt = MakeValidChunk(ep, 1ULL, runner.CurrentTimeNs(), 6u, q0, -0.0010, 100u, 50u, 10000000u, 900000000ULL, true, 12.0f, 0x04u, VLA_FRAME_BASE);
        for (uint16_t k = 0; k < 50u; ++k) {
            pkt.wp[k].flags |= VLA_WP_HAS_VEL;
            pkt.wp[k].qd[0] = -0.10;
        }
        pkt.meta.execute_horizon_s = 45u;
        pkt.meta.crc32 = simulator::ComputeVlaChunkCrc32c(pkt);
        ASSERT_TRUE(eng->WriterGate().TryWriteChunk(pkt));

        bool saw_contact = false;
        double max_fz = 0.0, max_y_off = 0.0;
        for (int tick = 0; tick < 350; ++tick) {
            const auto st = runner.StepCycle();
            const auto tel = eng->Telemetry();
            if (tel.contact_in_contact) saw_contact = true;
            max_fz = std::max(max_fz, std::fabs(tel.contact_normal_force_n));
            std::array<double, 3> tc{}, tr{};
            (void)ComputeAuthoritativeTcpPose11(runner.Package(), {"welding_torch", "base", runner.Package().safety.tcp_xyz_mm, runner.Package().safety.tcp_rpy_rad}, runner.CurrentAllJointPositions(), tc, tr);
            max_y_off = std::max(max_y_off, tc[1] - tcp0[1]);
            if (st != MotionStatus::OK) {
                ADD_FAILURE() << "tick=" << tick << " st=" << ToString(st) << " viol=" << runner.LastViolationCode()
                              << " v2=" << robotcore::safety::ToString(tel.last_v2_reason) << " max_fz=" << max_fz
                              << " ov=" << tel.contact_overload_latched << " cbf_int=" << tel.cbf_intervened_ticks
                              << " cbf_bk=" << tel.cbf_backup_ticks << " tcp_y_off=" << (tc[1] - tcp0[1]);
                break;
            }
            EXPECT_FALSE(tel.contact_overload_latched) << "tick=" << tick << " max_fz=" << max_fz << " stop=" << tel.last_stop_reason;
            if (tel.contact_overload_latched) break;
            ASSERT_EQ(tel.reject_ticks, 0ULL) << "tick=" << tick;
        }
        EXPECT_TRUE(saw_contact);
        EXPECT_GT(max_y_off, 10.0) << "TCP never approached the +15 mm Cartesian zone boundary!";
        EXPECT_GT(eng->Telemetry().cbf_intervened_ticks, 0ULL);
        EXPECT_LT(max_fz, 150.0);
        EXPECT_EQ(eng->Phase(), VlaStreamPhase::STREAMING) << "stop=" << eng->Telemetry().last_stop_reason;
        if (runner.State() != RunnerState::FAULT_LATCHED) {
            EXPECT_EQ(runner.RequestHoldStop("cw_cbf_done"), MotionStatus::OK);
            EXPECT_EQ(runner.RunUntilSettled(1000ULL), MotionStatus::OK);
            EXPECT_EQ(runner.State(), RunnerState::IDLE);
        }
    }

    // Attack 1B: ContactWallBench (fdcc_active_this_tick_ == true) + 1-DOF AxisZonePod (OUTSIDE_STOP, enforced ONLY via active_box_constraints!)
    // Drive J0 into 1-DOF AxisZone limit (+0.015 rad) and hold pinned for ~250 ms while pressing +8 N on wall,
    // then send a "hold current position" chunk at q0_at_wall -> if OTG wound up to +0.05 rad, robot will LURCH backward!
    for (const VlaControlBranch br : {VlaControlBranch::BRANCH_5A_CARTESIAN_FDCC_CBF, VlaControlBranch::BRANCH_5B_JOINT_FDCC_OSCBF}) {
        SCOPED_TRACE(std::string("Attack1B_") + ToString(br));
        SimulatedFeedbackPort fb;
        MotionSimRunner runner(fb);
        ASSERT_EQ(runner.LoadRobotPackageFromFile(FixturePath("robot_package_e2_valid.yaml")), MotionStatus::OK);
        ASSERT_EQ(runner.SetOperationMode(OperationMode::AUTO), MotionStatus::OK);
        const auto q0 = runner.CurrentAllJointPositions();
        std::array<double, 3> tcp0{}, rpy0{};
        ASSERT_TRUE(ComputeAuthoritativeTcpPose11(runner.Package(), {"welding_torch", "base", runner.Package().safety.tcp_xyz_mm, runner.Package().safety.tcp_rpy_rad}, q0, tcp0, rpy0));

        robotcore::safety::WorkspaceZoneSetPod ax_z{};
        ax_z.axis_count = 1u;
        ax_z.axis[0].id = 1u;
        ax_z.axis[0].mode = robotcore::safety::ZoneMode::OUTSIDE_STOP;
        ax_z.axis[0].axis_mask = 1u;  // Joint 0 ONLY -> NdofCbfQp11 enforces purely as box constraint (active_cbf_constraints == 0)!
        ax_z.axis[0].min_rad[0] = q0[0] - 0.5;
        ax_z.axis[0].max_rad[0] = q0[0] + 0.015;

        VlaStreamConfig cfg{};
        cfg.lane = VlaExecutionLane::ACTIVE_LEAF_SKILL;
        cfg.branch = br;
        cfg.enable_contact_wall = true;
        cfg.contact_wall = simulator::ContactWallConfig::CompliantPad();
        cfg.contact_wall.wall_point_m = {tcp0[0] * 1.0e-3, tcp0[1] * 1.0e-3, (tcp0[2] - 0.10) * 1.0e-3};
        cfg.contact_wall.wall_normal = {0.0, 0.0, 1.0};
        cfg.policy.trusted_authority_cap_pct = 100u;
        cfg.policy.max_lease_ns = 1000000000ULL;
        cfg.policy.max_silence_ns = 1000000000ULL;
        cfg.policy.max_obs_age_ns = 1000000000ULL;
        cfg.weld_arc_locked_off = true;

        auto eng = std::make_unique<VlaServoStreamEngine>();
        ASSERT_TRUE(eng->Arm(runner.Package(), cfg, q0, &ax_z));
        ASSERT_EQ(runner.StartVlaStream(*eng, "cw-axzone"), MotionStatus::OK);
        const uint64_t ep = eng->Telemetry().session_epoch;
        // Phase 1 (400 ms): smooth chunk commanding J0 from 0 to +0.10 rad (well past +0.015 AxisZone!) while pressing +8 N
        auto pkt1 = MakeValidChunk(ep, 1ULL, runner.CurrentTimeNs(), 6u, q0, +0.0020, 100u, 50u, 10000000u, 900000000ULL, true, 8.0f, 0x04u, VLA_FRAME_BASE);
        for (uint16_t k = 0; k < 50u; ++k) {
            pkt1.wp[k].flags |= VLA_WP_HAS_VEL;
            pkt1.wp[k].qd[0] = 0.20;
        }
        pkt1.meta.execute_horizon_s = 45u;
        pkt1.meta.crc32 = simulator::ComputeVlaChunkCrc32c(pkt1);
        ASSERT_TRUE(eng->WriterGate().TryWriteChunk(pkt1));
        for (int tick = 0; tick < 350; ++tick) {
            ASSERT_EQ(runner.StepCycle(), MotionStatus::OK);
            ASSERT_FALSE(eng->Telemetry().contact_overload_latched);
            ASSERT_EQ(eng->Telemetry().reject_ticks, 0ULL);
            EXPECT_LE(runner.CurrentAllJointPositions()[0], q0[0] + 0.015 + 1.0e-6);
        }
        const double q0_at_wall = runner.CurrentAllJointPositions()[0];
        EXPECT_GT(q0_at_wall, q0[0] + 0.008);  // Pinned at AxisZone boundary (qht = 0.010..0.015)

        // Phase 2 (100 ms): command HOLD at current q0_at_wall (qd=0) -> if OTG wound up to +0.07 rad, robot will LURCH violently backward!
        auto q_hold = q0;
        q_hold[0] = q0_at_wall;
        auto pkt_hold = MakeValidChunk(ep, 2ULL, runner.CurrentTimeNs(), 6u, q_hold, 0.0, 100u, 30u, 10000000u, 900000000ULL, true, 8.0f, 0x04u, VLA_FRAME_BASE);
        for (uint16_t k = 0; k < 30u; ++k) pkt_hold.wp[k].flags |= VLA_WP_HAS_VEL;
        pkt_hold.meta.crc32 = simulator::ComputeVlaChunkCrc32c(pkt_hold);
        ASSERT_TRUE(eng->WriterGate().TryWriteChunk(pkt_hold));
        double min_q0_during_hold = q0_at_wall;
        for (int tick = 0; tick < 100; ++tick) {
            ASSERT_EQ(runner.StepCycle(), MotionStatus::OK);
            ASSERT_FALSE(eng->Telemetry().contact_overload_latched);
            ASSERT_EQ(eng->Telemetry().reject_ticks, 0ULL);
            min_q0_during_hold = std::min(min_q0_during_hold, runner.CurrentAllJointPositions()[0]);
        }
        const double phantom_lurch = q0_at_wall - min_q0_during_hold;
        EXPECT_LT(phantom_lurch, 0.003) << "OTG windup past 1-DOF AxisZone caused phantom backward lurch!";
        ASSERT_EQ(runner.RequestHoldStop("cw_ax_done"), MotionStatus::OK);
        ASSERT_EQ(runner.RunUntilSettled(1000ULL), MotionStatus::OK);
        EXPECT_EQ(runner.State(), RunnerState::IDLE);
    }
}

TEST(V6U6AServoStreamVlaR3, Adversarial_FastBackToBackKeepProxyArmZeroSpuriousBlockedWrites) {
    const fs::path sc = MakeScratch("fast_kp_race");
    const fs::path pkgs = sc / "pkgs", jobs_dir = sc / "jobs", tools_dir = sc / "tools", data_root = sc / "data";
    fs::create_directories(pkgs); fs::create_directories(jobs_dir); fs::create_directories(tools_dir); fs::create_directories(data_root);
    fs::copy_file(FixturePath("robot_package_e2_valid.yaml"), pkgs / "r6.yaml");

    robotcontroller::dataplane::SessionEventLogger logger(data_root);
    ASSERT_EQ(logger.OpenSession({"s_fkp", "r6", "welding_torch", "op", "", 0, true}), robotcontroller::dataplane::LogStatus::OK);
    SimulatedFeedbackPort fb;
    robotcontroller::welding::SimulatedWeldProcessPort wp;
    wp.SetGasPressureOk(true); wp.SetIgnitionDelayNs(2000000ULL);
    MotionSimRunner runner(fb, &logger); JobManager jm(runner);
    const IpcWorkspaceConfig ws{pkgs, jobs_dir, tools_dir};
    WeldWorkflowCoordinator weld(runner, jm, wp, ws, &logger);
    CellSharedContext ctx(runner, jm, &weld, ws, "", &logger, 100u, nullptr, "s_fkp", true, &wp);
    IpcDispatcher disp(runner, jm, ws, &logger);
    disp.SetWeldCoordinator(&weld); disp.SetCellContext(&ctx);

    ASSERT_EQ(DispatchJson(disp, "SELECT_ROBOT_MODEL", {{"model_id", "r6"}})["type"], "SELECT_ROBOT_MODEL_ACK");
    ASSERT_EQ(DispatchJson(disp, "START_HOMING")["type"], "HOMING_STATE");
    ASSERT_EQ(runner.RunUntilSettled(1000ULL), MotionStatus::OK);
    ASSERT_EQ(DispatchJson(disp, "SET_OPERATION_MODE", {{"mode", "AUTO"}})["type"], "OPERATION_MODE_CHANGED");

    auto r0 = DispatchJson(disp, "ARM_VLA_STREAM", {{"lane", "SHADOW_CANARY"}});
    ASSERT_EQ(r0["type"], "VLA_STREAM_ARMED");
    const std::string pull_ep = r0["payload"]["vla_pull_endpoint"].get<std::string>();
    const auto q0 = runner.CurrentAllJointPositions();

    zmq::context_t zctx(1);
    zmq::socket_t push(zctx, zmq::socket_type::push);
    push.set(zmq::sockopt::linger, 0); push.set(zmq::sockopt::sndtimeo, 50);
    push.connect(pull_ep);

    std::atomic<bool> stop_blast{false};
    std::thread blaster([&]() {
        uint64_t cid = 0ULL;
        while (!stop_blast.load(std::memory_order_acquire)) {
            auto pkt = MakeValidChunk(1ULL, ++cid, 10000000ULL, 6u, q0, 0.0005);
            (void)push.send(zmq::buffer(&pkt, sizeof(pkt)), zmq::send_flags::dontwait);
        }
    });
    // Wait until blaster packets are actually arriving at LanRxLoop
    const auto wait_dl = std::chrono::steady_clock::now() + std::chrono::milliseconds(1000);
    while (ctx.VlaMod()->Engine().WriterGate().BlockedShadowWrites() < 5ULL && std::chrono::steady_clock::now() < wait_dl) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    ASSERT_GE(ctx.VlaMod()->Engine().WriterGate().BlockedShadowWrites(), 5ULL);

    // Rapid back-to-back SHADOW_CANARY -> ACTIVE_LEAF_SKILL -> stop -> ACTIVE_LEAF_SKILL with keep_proxy == true (NO sleep!)
    // Stale rx_paused_ == true lets LanRxLoop race with Arm() + StartVlaStream() and bump blocked_shadow_writes during ACTIVE arming!
    uint64_t total_spurious_blocked = 0ULL;
    for (int iter = 0; iter < 40; ++iter) {
        // Alternate 0-sleep back-to-back (hits stale rx_paused_ window) and mid-burst yield/sleep (hits active recv window)
        auto rsh = DispatchJson(disp, "ARM_VLA_STREAM", {{"lane", "SHADOW_CANARY"}});
        ASSERT_EQ(rsh["type"], "VLA_STREAM_ARMED");
        if ((iter & 1) != 0) std::this_thread::sleep_for(std::chrono::milliseconds(2));
        auto ract = DispatchJson(disp, "ARM_VLA_STREAM", {{"lane", "ACTIVE_LEAF_SKILL"}, {"operator_confirmed", true}});
        ASSERT_EQ(ract["type"], "VLA_STREAM_ARMED");
        // Immediately after ACTIVE_LEAF_SKILL is armed (before stopping), blocked_shadow_writes MUST be 0!
        total_spurious_blocked += ract["payload"]["blocked_shadow_writes"].get<uint64_t>();
        ASSERT_EQ(runner.RequestHoldStop("fast_stop"), MotionStatus::OK);
        ASSERT_EQ(runner.RunUntilSettled(500ULL), MotionStatus::OK);
    }
    stop_blast.store(true, std::memory_order_release);
    blaster.join();
    push.close();
    ASSERT_EQ(DispatchJson(disp, "DISARM_VLA_STREAM")["type"], "VLA_STREAM_DISARMED");
    EXPECT_EQ(total_spurious_blocked, 0ULL) << "LanRxLoop raced with Arm()+StartVlaStream() during keep_proxy lane switch!";
}

}  // namespace

// 1 kHz SERVO_STREAM_VLA engine: SPSC write-gate, Lease Watchdog, Ruckig<11>, FDCC (5A/5B),
// NdofCbfQp11, and RtCycle v2 / SafetyShield v2 rollback (V6-U6A, ADR-011).
#pragma once
#include <robotcontracts/abi_rt_v1.h>
#include <robotcontracts/abi_vla_v1.h>
#include <robotcore/config/RobotPackageLoader.hpp>
#include <robotcore/kinematics/NdofCbfQp11.hpp>
#include <robotcore/rt/FdccAdmittance.hpp>
#include <robotcore/rt/RtCycle.hpp>
#include <robotcore/safety/SafetyDynamicLimits.hpp>
#include <robotcore/safety/WorkspaceZoneMonitor.hpp>
#include <robotcore/trajectory/VlaRuckigAdapter.hpp>
#include <simulator/ContactWallBench.hpp>
#include <simulator/VlaRingBuffer.hpp>
#include <array>
#include <atomic>
#include <cstdint>
namespace robotcontroller::exec {
enum class VlaExecutionLane : uint8_t { DISARMED = 0, SHADOW_CANARY = 1, ACTIVE_LEAF_SKILL = 2 };
enum class VlaControlBranch : uint8_t { BRANCH_5A_CARTESIAN_FDCC_CBF = 0, BRANCH_5B_JOINT_FDCC_OSCBF = 1 };
enum class VlaStreamPhase : uint8_t { IDLE = 0, SHADOW_ONLY = 1, WAITING_FIRST_CHUNK = 2, STREAMING = 3, STOPPING_STOP2 = 4, STANDSTILL = 5, FAULTED = 6 };
const char* ToString(VlaExecutionLane lane) noexcept; const char* ToString(VlaControlBranch branch) noexcept;
const char* ToString(VlaStreamPhase phase) noexcept; const char* ToString(simulator::VlaRejectReason reason) noexcept;

// SPSC writer gate: strictly forbids SHADOW_CANARY or DISARMED from writing VlaShmRingBufferV1.
class VlaRingWriterGate {
public:
    VlaRingWriterGate() noexcept = default;
    VlaRingWriterGate(const VlaRingWriterGate&) = delete; VlaRingWriterGate& operator=(const VlaRingWriterGate&) = delete;
    bool TryWriteChunk(const VlaChunkPacketV1& pkt) noexcept;
    void SetLane(VlaExecutionLane lane) noexcept { lane_.store(static_cast<uint8_t>(lane), std::memory_order_seq_cst); }
    VlaExecutionLane Lane() const noexcept { return static_cast<VlaExecutionLane>(lane_.load(std::memory_order_acquire)); }
    uint64_t BlockedShadowWrites() const noexcept { return blocked_shadow_writes_.load(std::memory_order_acquire); }
    uint64_t PushedChunks() const noexcept { return pushed_chunks_.load(std::memory_order_acquire); }
    uint64_t RingFullDrops() const noexcept { return ring_full_drops_.load(std::memory_order_acquire); }
    void WaitIdleWriters() noexcept; void ResetCounters() noexcept;
    simulator::VlaShmRingBufferV1& Ring() noexcept { return ring_; } const simulator::VlaShmRingBufferV1& Ring() const noexcept { return ring_; }
private:
    alignas(64) simulator::VlaShmRingBufferV1 ring_{};
    std::atomic<uint8_t> lane_{static_cast<uint8_t>(VlaExecutionLane::DISARMED)}; std::atomic<uint32_t> in_write_{0u};
    std::atomic<uint64_t> blocked_shadow_writes_{0ULL}, pushed_chunks_{0ULL}, ring_full_drops_{0ULL};
};
struct VlaStreamConfig {
    static constexpr uint64_t kMinFirstChunkTimeoutNs = 50000000ULL, kMaxFirstChunkTimeoutNs = 10000000000ULL, kDefaultFirstChunkTimeoutNs = 1000000000ULL;
    VlaExecutionLane lane = VlaExecutionLane::SHADOW_CANARY; VlaControlBranch branch = VlaControlBranch::BRANCH_5A_CARTESIAN_FDCC_CBF;
    simulator::VlaConsumerPolicy policy{1000000ULL, 300000000ULL, 250000000ULL, 250000000ULL, 6u, 20u, true};
    uint64_t first_chunk_timeout_ns = kDefaultFirstChunkTimeoutNs;
    bool weld_arc_locked_off = false, enable_contact_wall = false, use_custom_fdcc = false, use_custom_cbf = false;
    simulator::ContactWallConfig contact_wall = simulator::ContactWallConfig::HardSteel();
    robotcore::rt::FdccConfigPod fdcc_cfg{}; robotcore::kinematics::NdofCbfConfigPod cbf_cfg{}; double braking_margin_scale = 1.05, payload_velocity_scale = 1.0, payload_accel_jerk_scale = 1.0;
};
struct VlaStreamTelemetry {
    VlaExecutionLane lane = VlaExecutionLane::DISARMED; VlaControlBranch branch = VlaControlBranch::BRANCH_5A_CARTESIAN_FDCC_CBF; VlaStreamPhase phase = VlaStreamPhase::IDLE;
    uint64_t session_epoch = 0, last_chunk_id = 0, effective_expiry_ns = 0, max_lease_ns = 0, accepted_chunks = 0, dropped_chunks = 0, blocked_shadow_writes = 0, pushed_chunks = 0, ring_full_drops = 0;
    uint64_t accept_ticks = 0, clamp_ticks = 0, reject_ticks = 0, cbf_intervened_ticks = 0, cbf_backup_ticks = 0, rt_rollbacks = 0;
    uint8_t active_joints = 0, trusted_authority_cap_pct = 20, last_verdict = RT_VERDICT_ACCEPT; uint16_t last_violation_code = RT_V_NONE;
    simulator::VlaRejectReason last_reject_reason = simulator::VlaRejectReason::None; robotcore::safety::SafetyV2Reason last_v2_reason = robotcore::safety::SafetyV2Reason::NONE;
    char last_stop_reason[64] = "none"; bool weld_arc_locked_off = false, contact_in_contact = false, contact_overload_latched = false;
    double contact_normal_force_n = 0.0, tank_energy_j = 0.0; std::array<double, 6> ft_wrench_tcp_n_nm{}; uint32_t ft_status_flags = 0u;
};
class VlaServoStreamEngine {
public:
    VlaServoStreamEngine() noexcept; ~VlaServoStreamEngine() noexcept;
    VlaServoStreamEngine(const VlaServoStreamEngine&) = delete; VlaServoStreamEngine& operator=(const VlaServoStreamEngine&) = delete;
    bool Arm(const robotcore::config::RobotPackage& pkg, const VlaStreamConfig& cfg, const std::array<double, 11>& init_q11, const robotcore::safety::WorkspaceZoneSetPod* opt_zones = nullptr) noexcept;
    bool AttachToRtCycle(robotcore::rt::RtCycle& rt_cycle, uint64_t now_ns, const std::array<double, 11>& start_q11) noexcept;
    void RequestStop2(const char* reason = "stop_requested") noexcept; void Disarm() noexcept; void NotifyDetached(bool faulted) noexcept; void SetDetachCallback(void (*cb)(void*, const VlaServoStreamEngine*) noexcept, void* ctx) noexcept { detach_cb_ = cb; detach_ctx_ = ctx; }
    void Step1ms(const RtFeedbackV1& fb, uint64_t now_ns, uint32_t seq, RtCommandV1& out_cmd, bool& out_finished) noexcept;
    void OnPostPrepare(const robotcore::rt::PreparedCycle& prep, const robotcore::rt::RtCycle& rt_cycle) noexcept;
    void InjectExternalFt(const FtWrenchFeedbackV1& ft) noexcept { injected_ft_ = ft; external_ft_active_ = true; } void ClearExternalFt() noexcept { external_ft_active_ = false; }
    VlaRingWriterGate& WriterGate() noexcept { return writer_gate_; } const VlaRingWriterGate& WriterGate() const noexcept { return writer_gate_; }
    bool IsArmedActive() const noexcept { return armed_ && cfg_.lane == VlaExecutionLane::ACTIVE_LEAF_SKILL && (phase_ == VlaStreamPhase::WAITING_FIRST_CHUNK || phase_ == VlaStreamPhase::STREAMING || phase_ == VlaStreamPhase::STOPPING_STOP2); }
    bool IsArmed() const noexcept { return armed_ && (phase_ == VlaStreamPhase::SHADOW_ONLY || phase_ == VlaStreamPhase::WAITING_FIRST_CHUNK || phase_ == VlaStreamPhase::STREAMING || phase_ == VlaStreamPhase::STOPPING_STOP2); }
    VlaStreamPhase Phase() const noexcept { return phase_; } VlaStreamTelemetry Telemetry() const noexcept;
    const FtWrenchFeedbackV1& LastFtFeedback() const noexcept { return last_ft_; } uint64_t FtSampleCount() const noexcept { return ft_sample_count_; } bool HasFtSource() const noexcept { return external_ft_active_ || cfg_.enable_contact_wall; }
    const char* FtWrenchFrameName() const noexcept;
    static void OnRtRollbackThunk(void* ctx, const robotcore::rt::RtRollbackEventPod& ev) noexcept;
private:
    void OnRtRollback(const robotcore::rt::RtRollbackEventPod& ev) noexcept; void EnterStop2(simulator::VlaRejectReason reject, const char* reason, bool fault_immediate = false) noexcept;
    VlaRingWriterGate writer_gate_{}; simulator::VlaLeaseWatchdog watchdog_; simulator::ContactWallBench contact_wall_;
    robotcore::trajectory::VlaRuckigAdapter otg_{}; robotcore::rt::FdccAdmittance fdcc_{}; VlaChunkPacketV1 active_chunk_{}; VlaStreamConfig cfg_{};
    robotcore::safety::SafetyConfig safety_cfg_{}; robotcore::kinematics::UrdfChain11Pod chain_{}; robotcore::safety::SafetyDynamicLimitsPod dyn_limits_{};
    robotcore::kinematics::NdofQpLimitsPod qp_limits_{}; robotcore::kinematics::NdofCbfConfigPod cbf_cfg_{}; robotcore::rt::FdccConfigPod fdcc_cfg_{};
    robotcore::safety::WorkspaceZoneSetPod zones_{}; robotcore::kinematics::NdofCbfSolutionPod last_cbf_sol_{}; robotcore::safety::SafetyV2DiagnosticsPod last_v2_diag_{};
    simulator::ContactWallStepResult last_contact_res_{}; FtWrenchFeedbackV1 injected_ft_{}, last_ft_{};
    std::array<double, 11> init_q_{}, cur_qdd_{}, otg_q_{}, otg_qd_{}, otg_qdd_{}, otg_step_q_{}, otg_step_qd_{}; std::array<double, 3> tcp_xyz_{}, tcp_rpy_{}, prev_tcp_m_{}; double dt_s_ = 0.001;
    uint64_t arm_now_ns_ = 0, session_epoch_ = 0, last_chunk_id_ = 0, effective_expiry_ns_ = 0, accepted_chunks_ = 0, dropped_chunks_ = 0, accept_ticks_ = 0, clamp_ticks_ = 0, reject_ticks_ = 0, cbf_intervened_ticks_ = 0, cbf_backup_ticks_ = 0, rt_rollbacks_ = 0, ft_sample_count_ = 0;
    uint32_t synthetic_ft_seq_ = 0; uint16_t last_violation_code_ = RT_V_NONE; uint8_t last_verdict_ = RT_VERDICT_ACCEPT;
    VlaStreamPhase phase_ = VlaStreamPhase::IDLE; simulator::VlaRejectReason last_reject_reason_ = simulator::VlaRejectReason::None; char last_stop_reason_[64] = "none";
    void (*detach_cb_)(void*, const VlaServoStreamEngine*) noexcept = nullptr; void* detach_ctx_ = nullptr; bool armed_ = false, attached_ = false, has_zones_ = false, has_active_chunk_ = false, has_prev_tcp_m_ = false, external_ft_active_ = false, rolled_back_this_tick_ = false, stop2_otg_synced_ = false, fdcc_active_this_tick_ = false;
};
}  // namespace robotcontroller::exec

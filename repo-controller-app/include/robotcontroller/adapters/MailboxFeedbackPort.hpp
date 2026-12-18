// Non-RT SPSC Mailbox <-> SimulatedDrive feedback port over robot_hardware_sim 0.1.0.
// Supports deterministic single-thread and 2-thread SPSC worker execution for 6..11 axes.
#pragma once
#include "robotcontroller/jobs/MotionSimRunner.hpp"
#include <simulator/Mailbox.hpp>
#include <simulator/SimulatedDrive.hpp>
#include <array>
#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <thread>

namespace robotcontroller::adapters {

using IoStateSnapshot = jobs::IoStateSnapshot;

class MailboxFeedbackPort final : public jobs::IMotionFeedbackPort {
public:
    MailboxFeedbackPort() noexcept;
    ~MailboxFeedbackPort() noexcept override;
    MailboxFeedbackPort(const MailboxFeedbackPort&) = delete;
    MailboxFeedbackPort& operator=(const MailboxFeedbackPort&) = delete;

    bool StartWorker();
    void StopWorker() noexcept;
    bool IsWorkerRunning() const noexcept { return worker_running_.load(std::memory_order_acquire); }

    void SetInitialJointPose(const std::array<double, 6>& q_rad) noexcept;
    void SetInitialJointPose11(const std::array<double, 11>& q_rad) noexcept;
    void ClearInitialJointPose() noexcept;
    void SetHardwareEstop(bool active) noexcept;
    void SetHardwareServoFault(bool active) noexcept;
    void SetDropCommands(bool drop) noexcept { drop_commands_.store(drop, std::memory_order_release); }
    void SetStaleFeedbackLagNs(uint64_t lag_ns) noexcept { stale_lag_ns_.store(lag_ns, std::memory_order_release); }
    void SimulateControllerHangCycles(uint32_t cycles) noexcept;
    uint64_t MailboxRoundTripCount() const noexcept { return mailbox_roundtrips_.load(std::memory_order_acquire); }

    void ConfigureFromSafety(const robotcore::safety::SafetyConfig& safety_cfg,
                             const std::array<double, 6>& home_q_rad) noexcept override;
    void ConfigureFromSafety11(const robotcore::safety::SafetyConfig& safety_cfg,
                               const std::array<double, 11>& home_q_rad) noexcept override;
    void SyncInitialJoints(const std::array<double, 6>& home_q_rad, uint64_t now_ns) noexcept override;
    void SyncInitialJoints11(const std::array<double, 11>& home_q_rad, uint64_t now_ns) noexcept override;
    RtFeedbackV1 ReadFeedback(uint64_t now_ns) noexcept override;
    void ApplyPreparedCommand(const robotcore::rt::PreparedCycle& prep, uint64_t now_ns) noexcept override;
    bool TryResetHardwareFaultWhenSafe() noexcept override;
    IoStateSnapshot ReadIoSnapshot() const noexcept override;

private:
    using DriveFn = void (*)(void*) noexcept;
    void ExecuteOnDriveOwnerLocked(DriveFn fn, void* ctx) noexcept;
    template <class F>
    void RunOnDriveOwnerLocked(F&& fn) noexcept {
        ExecuteOnDriveOwnerLocked([](void* p) noexcept { (*static_cast<F*>(p))(); }, &fn);
    }
    void WorkerLoop() noexcept;
    void PublishNormalizedDriveSnapshot() noexcept;
    void ConsumeFeedbackMailboxLocked() noexcept;
    void StepDriveThroughMailboxLocked(uint64_t now_ns, bool advance_from_last) noexcept;

    simulator::Mailbox<RtCommandV1> cmd_mailbox_{};
    simulator::Mailbox<RtFeedbackV1> fb_mailbox_{};
    simulator::Limits limits_{};
    simulator::SimulatedDrive drive_;

    mutable std::mutex api_mtx_;
    std::mutex work_mtx_;
    std::condition_variable req_cv_, ack_cv_;
    DriveFn pending_fn_ = nullptr;
    void* pending_ctx_ = nullptr;
    std::thread worker_;
    RtFeedbackV1 latest_fb_{};
    IoStateSnapshot latest_io_{};
    std::array<double, 11> custom_initial_q_{};
    uint64_t last_drive_now_ns_ = 1000000000ULL, req_id_ = 0, done_id_ = 0;
    uint32_t fb_seq_ = 0;
    std::atomic<bool> worker_running_{false}, drop_commands_{false};
    std::atomic<uint64_t> stale_lag_ns_{0}, mailbox_roundtrips_{0};
    bool stop_requested_ = false, has_custom_initial_q_ = false, estop_pin_ = false, fault_pin_ = false;
};

}  // namespace robotcontroller::adapters

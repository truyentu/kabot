#include "robotcontroller/adapters/MailboxFeedbackPort.hpp"
#include <algorithm>
#include <cmath>

namespace robotcontroller::adapters {
namespace {
constexpr double kZeroVelTol = 1e-9;

simulator::Limits MakeDefaultLimits() noexcept {
    simulator::Limits l{};
    l.joints = 6;
    l.minimum = {-6.28, -6.28, -6.28, -6.28, -6.28, -6.28, 0, 0, 0, 0, 0};
    l.maximum = {6.28, 6.28, 6.28, 6.28, 6.28, 6.28, 0, 0, 0, 0, 0};
    l.max_velocity = {6.28, 6.28, 6.28, 6.28, 6.28, 6.28, 0, 0, 0, 0, 0};
    l.timeout_ns = 2000000ULL; l.cycle_ns = 1000000ULL;
    return l;
}
bool HasMotion11(const double (&qd)[RT_MAX_JOINTS]) noexcept {
    for (int i = 0; i < RT_MAX_JOINTS; ++i) if (std::fabs(qd[i]) > kZeroVelTol) return true;
    return false;
}
RtFeedbackV1 NormalizeFeedback(RtFeedbackV1 fb, bool estop, bool fault_latched) noexcept {
    const bool moving = !estop && !fault_latched && HasMotion11(fb.qd);
    if (!moving && (fb.status_flags & RT_STATUS_RUNNING) != 0u) {
        fb.status_flags = (fb.status_flags & ~RT_STATUS_RUNNING) | RT_STATUS_IDLE;
    }
    if (estop) {
        fb.status_flags = (fb.status_flags & ~RT_STATUS_RUNNING) | RT_STATUS_SAFETY_HOLD | RT_STATUS_ESTOP | (fault_latched ? RT_STATUS_FAULT : 0u);
        for (double& v : fb.qd) v = 0.0;
        fb.safety.verdict = RT_VERDICT_REJECT; fb.safety.violation_code = RT_V_ESTOP;
    } else {
        fb.status_flags &= ~RT_STATUS_ESTOP;
        if (fault_latched) {
            fb.status_flags = (fb.status_flags & ~RT_STATUS_RUNNING) | RT_STATUS_SAFETY_HOLD | RT_STATUS_FAULT;
            for (double& v : fb.qd) v = 0.0;
            fb.safety.verdict = RT_VERDICT_REJECT;
            if (fb.safety.violation_code == RT_V_NONE || fb.safety.violation_code == RT_V_ESTOP) fb.safety.violation_code = RT_V_SERVO_FAULT;
        } else if (fb.safety.violation_code == RT_V_ESTOP) {
            fb.status_flags = moving ? RT_STATUS_RUNNING : RT_STATUS_IDLE;
            fb.safety.verdict = RT_VERDICT_ACCEPT; fb.safety.violation_code = RT_V_NONE;
        }
    }
    return fb;
}
}  // namespace

MailboxFeedbackPort::MailboxFeedbackPort() noexcept : limits_(MakeDefaultLimits()), drive_(limits_) {
    PublishNormalizedDriveSnapshot();
    ConsumeFeedbackMailboxLocked();
}
MailboxFeedbackPort::~MailboxFeedbackPort() noexcept { StopWorker(); }

bool MailboxFeedbackPort::StartWorker() {
    std::lock_guard<std::mutex> api_lk(api_mtx_);
    if (worker_running_.load(std::memory_order_relaxed)) return true;
    {
        std::lock_guard<std::mutex> wlk(work_mtx_);
        stop_requested_ = false;
    }
    try {
        worker_ = std::thread(&MailboxFeedbackPort::WorkerLoop, this);
        worker_running_.store(true, std::memory_order_release);
        return true;
    } catch (...) { return false; }
}
void MailboxFeedbackPort::StopWorker() noexcept {
    std::lock_guard<std::mutex> api_lk(api_mtx_);
    if (!worker_running_.load(std::memory_order_relaxed)) return;
    {
        std::unique_lock<std::mutex> wlk(work_mtx_);
        ack_cv_.wait(wlk, [this] { return done_id_ == req_id_; });
        stop_requested_ = true;
        worker_running_.store(false, std::memory_order_release);
    }
    req_cv_.notify_all();
    if (worker_.joinable()) worker_.join();
}
void MailboxFeedbackPort::WorkerLoop() noexcept {
    uint64_t seen_id = 0;
    { std::lock_guard<std::mutex> wlk(work_mtx_); seen_id = done_id_; }
    for (;;) {
        DriveFn fn = nullptr; void* ctx = nullptr;
        {
            std::unique_lock<std::mutex> wlk(work_mtx_);
            req_cv_.wait(wlk, [&] { return stop_requested_ || req_id_ > seen_id; });
            if (stop_requested_ && req_id_ == seen_id) break;
            fn = pending_fn_; ctx = pending_ctx_; seen_id = req_id_;
        }
        if (fn != nullptr) fn(ctx);
        { std::lock_guard<std::mutex> wlk(work_mtx_); done_id_ = seen_id; }
        ack_cv_.notify_all();
    }
}
void MailboxFeedbackPort::ExecuteOnDriveOwnerLocked(DriveFn fn, void* ctx) noexcept {
    if (!worker_running_.load(std::memory_order_acquire)) { fn(ctx); return; }
    std::unique_lock<std::mutex> wlk(work_mtx_);
    ack_cv_.wait(wlk, [this] { return done_id_ == req_id_; });
    pending_fn_ = fn; pending_ctx_ = ctx;
    const uint64_t ticket = ++req_id_;
    wlk.unlock(); req_cv_.notify_one();
    wlk.lock(); ack_cv_.wait(wlk, [&] { return done_id_ >= ticket; });
}
void MailboxFeedbackPort::PublishNormalizedDriveSnapshot() noexcept {
    const RtFeedbackV1 norm = NormalizeFeedback(drive_.LastFeedback(), drive_.IsEstopActive(), drive_.IsFaultLatched());
    (void)fb_mailbox_.TryWrite(norm);
}
void MailboxFeedbackPort::ConsumeFeedbackMailboxLocked() noexcept {
    RtFeedbackV1 rx{};
    if (!fb_mailbox_.TryRead(rx)) {
        latest_fb_.header = {RT_MAGIC_V1, RT_ABI_VERSION_V1, sizeof(RtFeedbackV1), 0};
        latest_fb_.status_flags = RT_STATUS_SAFETY_HOLD | RT_STATUS_FAULT;
        for (double& v : latest_fb_.qd) v = 0.0;
        latest_fb_.safety.verdict = RT_VERDICT_REJECT;
        latest_fb_.safety.violation_code = RT_V_SERVO_FAULT;
        latest_io_.drive_fault_active = true; latest_io_.drive_fault_latched = true;
        latest_io_.drive_fault_pin_active = fault_pin_; latest_io_.drive_running = false;
        return;
    }
    latest_fb_ = rx;
    const bool estop = (rx.status_flags & RT_STATUS_ESTOP) != 0u;
    const bool fault = (rx.status_flags & RT_STATUS_FAULT) != 0u;
    const bool moving = (rx.status_flags & RT_STATUS_RUNNING) != 0u && HasMotion11(rx.qd);
    latest_io_ = {rx.ts_ns, rx.status_flags, fb_seq_, rx.last_cmd_seq,
                  rx.safety.violation_code, rx.safety.verdict, estop, fault, moving, fault_pin_, fault};
    mailbox_roundtrips_.fetch_add(1ULL, std::memory_order_release);
}
void MailboxFeedbackPort::SetInitialJointPose(const std::array<double, 6>& q_rad) noexcept {
    SetInitialJointPose11({q_rad[0], q_rad[1], q_rad[2], q_rad[3], q_rad[4], q_rad[5], 0, 0, 0, 0, 0});
}
void MailboxFeedbackPort::SetInitialJointPose11(const std::array<double, 11>& q_rad) noexcept {
    std::lock_guard<std::mutex> api_lk(api_mtx_);
    RunOnDriveOwnerLocked([&]() noexcept { custom_initial_q_ = q_rad; has_custom_initial_q_ = true; });
}
void MailboxFeedbackPort::ClearInitialJointPose() noexcept {
    std::lock_guard<std::mutex> api_lk(api_mtx_);
    RunOnDriveOwnerLocked([&]() noexcept { custom_initial_q_.fill(0.0); has_custom_initial_q_ = false; });
}
void MailboxFeedbackPort::SetHardwareEstop(bool active) noexcept {
    std::lock_guard<std::mutex> api_lk(api_mtx_);
    RunOnDriveOwnerLocked([&]() noexcept {
        estop_pin_ = active; drive_.SetHardwareEstop(active); PublishNormalizedDriveSnapshot();
    });
    ConsumeFeedbackMailboxLocked();
}
void MailboxFeedbackPort::SetHardwareServoFault(bool active) noexcept {
    std::lock_guard<std::mutex> api_lk(api_mtx_);
    RunOnDriveOwnerLocked([&]() noexcept {
        fault_pin_ = active; drive_.SetHardwareFault(active); PublishNormalizedDriveSnapshot();
    });
    ConsumeFeedbackMailboxLocked();
}
void MailboxFeedbackPort::ConfigureFromSafety(const robotcore::safety::SafetyConfig& sc, const std::array<double, 6>& home_q) noexcept {
    ConfigureFromSafety11(sc, {home_q[0], home_q[1], home_q[2], home_q[3], home_q[4], home_q[5], 0, 0, 0, 0, 0});
}
void MailboxFeedbackPort::ConfigureFromSafety11(const robotcore::safety::SafetyConfig& sc, const std::array<double, 11>& home_q) noexcept {
    std::lock_guard<std::mutex> api_lk(api_mtx_);
    RunOnDriveOwnerLocked([&]() noexcept {
        simulator::Limits lim{};
        lim.joints = sc.num_joints; lim.minimum = sc.q_min; lim.maximum = sc.q_max; lim.max_velocity = sc.qd_max;
        for (int i = 0; i < std::clamp(sc.num_joints, 0, 11); ++i) lim.initial_q[static_cast<std::size_t>(i)] = has_custom_initial_q_ ? custom_initial_q_[static_cast<std::size_t>(i)] : home_q[static_cast<std::size_t>(i)];
        lim.timeout_ns = sc.stale_command_ns; lim.cycle_ns = sc.cycle_ns;
        limits_ = lim;
    });
}
void MailboxFeedbackPort::SyncInitialJoints(const std::array<double, 6>& home_q, uint64_t now_ns) noexcept {
    SyncInitialJoints11({home_q[0], home_q[1], home_q[2], home_q[3], home_q[4], home_q[5], 0, 0, 0, 0, 0}, now_ns);
}
void MailboxFeedbackPort::SyncInitialJoints11(const std::array<double, 11>& home_q, uint64_t now_ns) noexcept {
    std::lock_guard<std::mutex> api_lk(api_mtx_);
    RunOnDriveOwnerLocked([&]() noexcept {
        RtCommandV1 stale_cmd{}; (void)cmd_mailbox_.TryRead(stale_cmd); limits_.initial_q.fill(0.0);
        for (int i = 0; i < std::clamp(limits_.joints, 0, 11); ++i) limits_.initial_q[static_cast<std::size_t>(i)] = has_custom_initial_q_ ? custom_initial_q_[static_cast<std::size_t>(i)] : home_q[static_cast<std::size_t>(i)];
        drive_ = simulator::SimulatedDrive(limits_);
        if (estop_pin_) drive_.SetHardwareEstop(true);
        if (fault_pin_) drive_.SetHardwareFault(true);
        last_drive_now_ns_ = now_ns;
        (void)drive_.Step(nullptr, now_ns);
        PublishNormalizedDriveSnapshot();
    });
    ConsumeFeedbackMailboxLocked();
}
void MailboxFeedbackPort::StepDriveThroughMailboxLocked(uint64_t now_ns, bool advance_from_last) noexcept {
    RunOnDriveOwnerLocked([&]() noexcept {
        RtCommandV1 cmd{}; const bool has_cmd = cmd_mailbox_.TryRead(cmd);
        last_drive_now_ns_ = advance_from_last ? (last_drive_now_ns_ + limits_.cycle_ns) : now_ns;
        (void)drive_.Step(has_cmd ? &cmd : nullptr, last_drive_now_ns_);
        PublishNormalizedDriveSnapshot();
    });
    ConsumeFeedbackMailboxLocked();
}
void MailboxFeedbackPort::SimulateControllerHangCycles(uint32_t cycles) noexcept {
    std::lock_guard<std::mutex> api_lk(api_mtx_);
    for (uint32_t i = 0; i < cycles; ++i) StepDriveThroughMailboxLocked(0ULL, true);
}
RtFeedbackV1 MailboxFeedbackPort::ReadFeedback(uint64_t now_ns) noexcept {
    std::lock_guard<std::mutex> api_lk(api_mtx_);
    RtFeedbackV1 fb = latest_fb_;
    fb.seq = ++fb_seq_;
    const uint64_t lag = stale_lag_ns_.load(std::memory_order_acquire);
    fb.ts_ns = (now_ns > lag) ? (now_ns - lag) : 0ULL;
    latest_io_.last_feedback_seq = fb.seq; latest_io_.last_feedback_ts_ns = fb.ts_ns;
    return fb;
}
void MailboxFeedbackPort::ApplyPreparedCommand(const robotcore::rt::PreparedCycle& prep, uint64_t now_ns) noexcept {
    std::lock_guard<std::mutex> api_lk(api_mtx_);
    if (prep.publish && !drop_commands_.load(std::memory_order_acquire)) (void)cmd_mailbox_.TryWrite(prep.command);
    StepDriveThroughMailboxLocked(now_ns, false);
}
bool MailboxFeedbackPort::TryResetHardwareFaultWhenSafe() noexcept {
    std::lock_guard<std::mutex> api_lk(api_mtx_);
    bool reset_ok = false;
    RunOnDriveOwnerLocked([&]() noexcept { reset_ok = drive_.ResetFaultWhenSafe(); PublishNormalizedDriveSnapshot(); });
    ConsumeFeedbackMailboxLocked();
    return reset_ok;
}
IoStateSnapshot MailboxFeedbackPort::ReadIoSnapshot() const noexcept {
    std::lock_guard<std::mutex> api_lk(api_mtx_);
    return latest_io_;
}
}  // namespace robotcontroller::adapters

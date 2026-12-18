// Standalone Non-RT controller daemon host bridging ZmqIpcServer, MotionSimRunner,
// JobManager, SessionEventLogger, and 2-thread SPSC MailboxFeedbackPort (E3-U7).
#pragma once
#include "robotcontroller/adapters/MailboxFeedbackPort.hpp"
#include "robotcontroller/dataplane/ForceTorqueLogger.hpp"
#include "robotcontroller/dataplane/JointStateLogger.hpp"
#include "robotcontroller/ipc/CellSharedContext.hpp"
#include "robotcontroller/ipc/PositionerRtcpCoordinator.hpp"
#include "robotcontroller/ipc/ScanToWeldCoordinator.hpp"
#include "robotcontroller/ipc/TeachingRestrictedEndpoint.hpp"
#include "robotcontroller/ipc/ZmqIpcServer.hpp"
#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <string_view>
#include <thread>
namespace robotcontroller::exec { class TeachingSafetyInterlock; }
namespace robotcontroller::ipc {
enum class DaemonStatus : uint8_t {
    OK = 0, INVALID_CONFIG = 1, ALREADY_RUNNING = 2, BIND_FAILED = 3,
    WORKER_FAILED = 4, READY_FILE_ERROR = 5, LOG_ERROR = 6
};
enum class TeachingBootRejectReason : uint8_t {
    NONE = 0, NON_SIM_BACKEND = 1, AUTH_CONFIG_MISSING = 2, AUTH_CONFIG_CORRUPT = 3,
    INVALID_TEACHING_SID = 4, INVALID_TEACHING_ENDPOINT_CONFIG = 5,
    ISOLATION_PROBE_MISSING = 6, ISOLATION_CHECK_FAILED = 7, RESTRICTED_BIND_FAILED = 8
};
using TeachingIsolationProbeFn = std::function<bool(std::string_view, std::string_view, std::wstring_view)>;
struct TeachingBootSnapshot {
    bool requested = false, strict_mastership_enforced = false, sim_backend_verified = false;
    bool configured_auth_verified = false, transport_isolated = false, restricted_endpoint_bound = false;
    bool services_ready = false, capability_enabled = false;
    TeachingBootRejectReason reject_reason = TeachingBootRejectReason::NONE;
};
const char* ToString(DaemonStatus status) noexcept;
const char* ToString(TeachingBootRejectReason reason) noexcept;
struct ControllerDaemonConfig {
    std::string rep_endpoint = "tcp://127.0.0.1:5555", pub_endpoint = "tcp://127.0.0.1:5556", perception_rep_endpoint{};
    std::filesystem::path packages_dir, jobs_dir, tools_dir{}, data_root{}, ready_file{}, stop_file{}, sim_pin_dir{};
    std::string session_id = "daemon_session", operator_id = "operator";
    uint64_t jog_watchdog_ns = 250000000ULL, max_runtime_ms = 0;
    uint32_t cycle_sleep_us = 1000, pub_heartbeat_cycles = 50, pub_joint_telemetry_cycles = 25, perception_timeout_ms = 220, d1_decimation_stride = 10;
    dataplane::DiskSpaceProbeFn disk_probe_fn = nullptr;
    std::string initial_model_id{};
    bool require_mastership = false; uint32_t mastership_ttl_ms = 2000;
    BackendDescriptor backend_desc{}; bool enable_ai_teaching_sim = false;
    TeachingEndpointConfig teaching_endpoint{};
    TeachingIsolationProbeFn teaching_isolation_probe_fn{};
    HmiSessionVerifierFn hmi_session_verifier_fn{};
    const std::atomic<bool>* external_stop_flag = nullptr;
};
class ControllerDaemonHost {
public:
    explicit ControllerDaemonHost(ControllerDaemonConfig cfg);
    ~ControllerDaemonHost() noexcept;
    ControllerDaemonHost(const ControllerDaemonHost&) = delete;
    ControllerDaemonHost& operator=(const ControllerDaemonHost&) = delete;
    DaemonStatus RunBlocking();
    DaemonStatus StartAsync();
    DaemonStatus Stop() noexcept;
    void RequestStop() noexcept { stop_requested_.store(true, std::memory_order_release); }
    bool IsRunning() const noexcept { return running_.load(std::memory_order_acquire); }
    std::string BoundRepEndpoint() const;
    std::string BoundPubEndpoint() const;
    std::wstring BoundTeachingPipeName() const;
    TeachingBootSnapshot TeachingBootState() const;
    uint64_t CompletedCycles() const noexcept { return completed_cycles_.load(std::memory_order_acquire); }
    adapters::MailboxFeedbackPort& FeedbackPort() noexcept { return fb_port_; }
    welding::SimulatedWeldProcessPort& WeldPort() noexcept { return weld_port_; }
    bool AttachTeachingSafetyInterlock(exec::TeachingSafetyInterlock* interlock) noexcept;
private:
    DaemonStatus ExecuteOwnedLifecycle();
    DaemonStatus InitializeOnOwnerThread();
    void RunCoordinatorLoop();
    DaemonStatus ShutdownOnOwnerThread() noexcept;
    void TeardownFailedInit() noexcept;
    void PollSimPins() noexcept; void StepTeachingInterlock(bool shutting_down) noexcept;
    bool AppendD1Sample(uint64_t ts_hint_ns) noexcept;
    bool AppendD2SampleIfVlaFt(uint64_t ts_ns) noexcept;
    bool SyncD1WithRecentEvents(uint64_t d3_before, bool write_fallback = true, uint64_t fallback_ts_ns = 0ULL) noexcept;
    bool IsStopRequested() const noexcept { return stop_requested_.load(std::memory_order_acquire) || (cfg_.external_stop_flag && cfg_.external_stop_flag->load(std::memory_order_acquire)); }
    ControllerDaemonConfig cfg_;
    adapters::MailboxFeedbackPort fb_port_{}; welding::SimulatedWeldProcessPort weld_port_{};
    std::unique_ptr<dataplane::SessionEventLogger> logger_; std::unique_ptr<dataplane::JointStateLogger> d1_logger_; std::unique_ptr<dataplane::ForceTorqueLogger> d2_logger_;
    std::unique_ptr<jobs::MotionSimRunner> runner_; std::unique_ptr<jobs::JobManager> jobs_; std::unique_ptr<WeldWorkflowCoordinator> weld_coord_; std::unique_ptr<CellSharedContext> cell_ctx_;
    std::unique_ptr<IpcDispatcher> dispatcher_; std::unique_ptr<ZmqIpcServer> server_; std::unique_ptr<TeachingRestrictedEndpoint> teaching_ep_;
    mutable std::mutex state_mtx_; std::condition_variable init_cv_;
    std::string bound_rep_, bound_pub_, active_teach_sess_; std::wstring bound_teaching_pipe_; TeachingBootSnapshot teaching_boot_{};
    std::thread async_thread_; std::thread::id owner_tid_{}; std::atomic<bool> running_{false}, stop_requested_{false}; std::atomic<uint64_t> completed_cycles_{0};
    uint64_t weld_pub_seq_ = 0, last_d1_ts_ns_ = 0, last_d2_ft_count_ = 0, session_gen_ = 0, teach_disc_seq_ = 0; uint32_t stop_waiters_ = 0; exec::TeachingSafetyInterlock* teaching_interlock_ = nullptr; bool configured_auth_ok_ = false;
    DaemonStatus init_status_ = DaemonStatus::OK, final_status_ = DaemonStatus::OK;
    bool active_session_ = false, init_done_ = false, start_waiting_ = false, session_done_ = false, finished_once_ = false, pin_estop_latched_ = false, pin_fault_latched_ = false, log_faulted_ = false, teaching_ep_faulted_ = false, teaching_ep_draining_ = false, early_stop_aborted_ = false;
};
}  // namespace robotcontroller::ipc

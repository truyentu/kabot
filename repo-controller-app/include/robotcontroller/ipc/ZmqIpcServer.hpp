// Non-RT ZeroMQ REP + PUB adapter over IpcDispatcher (multipart drain + bounded maxmsgsize).
#pragma once
#include "robotcontroller/ipc/IpcEnvelope.hpp"
#include <zmq.hpp>
#include <cstdint>
#include <string>

namespace robotcontroller::ipc {
using PublishClockNowNsFn = uint64_t (*)() noexcept;

class ZmqIpcServer {
public:
    static constexpr uint64_t kMaxTelemetryPublishDelayNs = 50000000ULL;
    explicit ZmqIpcServer(IpcDispatcher& dispatcher, zmq::context_t* shared_ctx = nullptr);
    ~ZmqIpcServer() noexcept;
    ZmqIpcServer(const ZmqIpcServer&) = delete;
    ZmqIpcServer& operator=(const ZmqIpcServer&) = delete;
    bool Start(const std::string& rep_endpoint, const std::string& pub_endpoint) noexcept;
    void Stop() noexcept;
    bool IsRunning() const noexcept { return running_; }
    const std::string& BoundRepEndpoint() const noexcept { return bound_rep_ep_; }
    const std::string& BoundPubEndpoint() const noexcept { return bound_pub_ep_; }
    void SetPublishClockForTest(PublishClockNowNsFn fn) noexcept { clock_fn_ = fn; }
    uint64_t DroppedStaleTelemetryCount() const noexcept { return dropped_stale_count_; }
    bool PollOnce(int timeout_ms = 0) noexcept;
    jobs::JobStatus StepControllerCycle() noexcept;
    bool PublishStatusSnapshot(const std::string& correlation_id = "pub-status") noexcept;
    bool PublishJointTelemetrySnapshot(const std::string& correlation_id = "pub-joint") noexcept;
    bool PublishWeldStateSnapshot(const std::string& correlation_id = "pub-weld") noexcept;
private:
    uint64_t NowNs() const noexcept;
    void SyncEpochCountersIfNeeded() noexcept;
    void EmitTransitions(jobs::RunnerState prev_runner, const jobs::JobProgress& prev_prog) noexcept;
    bool PublishEnvelope(const IpcEnvelope& env) noexcept;
    bool PublishStampedTelemetry(IpcEnvelope& env, uint64_t& topic_seq_counter, uint64_t sample_ts_ns) noexcept;
    IpcDispatcher& dispatcher_;
    zmq::context_t owned_ctx_;
    zmq::context_t* ctx_ = nullptr;
    zmq::socket_t rep_, pub_;
    std::string bound_rep_ep_, bound_pub_ep_, last_stamped_boot_id_;
    PublishClockNowNsFn clock_fn_ = nullptr;
    uint64_t pub_seq_ = 0, joint_topic_seq_ = 0, status_topic_seq_ = 0, weld_topic_seq_ = 0;
    uint64_t last_stamped_epoch_ = 0, dropped_stale_count_ = 0;
    uint16_t broadcasted_violation_ = RT_V_NONE;
    bool running_ = false, fault_broadcasted_ = false;
};
}  // namespace robotcontroller::ipc

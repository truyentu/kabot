// Non-RT ZeroMQ REP + PUB adapter over IpcDispatcher (multipart drain + bounded maxmsgsize).
#pragma once
#include "robotcontroller/ipc/IpcEnvelope.hpp"
#include <zmq.hpp>
#include <cstdint>
#include <string>

namespace robotcontroller::ipc {
class ZmqIpcServer {
public:
    explicit ZmqIpcServer(IpcDispatcher& dispatcher, zmq::context_t* shared_ctx = nullptr);
    ~ZmqIpcServer() noexcept;
    ZmqIpcServer(const ZmqIpcServer&) = delete;
    ZmqIpcServer& operator=(const ZmqIpcServer&) = delete;
    bool Start(const std::string& rep_endpoint, const std::string& pub_endpoint) noexcept;
    void Stop() noexcept;
    bool IsRunning() const noexcept { return running_; }
    const std::string& BoundRepEndpoint() const noexcept { return bound_rep_ep_; }
    const std::string& BoundPubEndpoint() const noexcept { return bound_pub_ep_; }
    bool PollOnce(int timeout_ms = 0) noexcept;
    jobs::JobStatus StepControllerCycle() noexcept;
    bool PublishStatusSnapshot(const std::string& correlation_id = "pub-status") noexcept;
    bool PublishJointTelemetrySnapshot(const std::string& correlation_id = "pub-joint") noexcept;
private:
    void EmitTransitions(jobs::RunnerState prev_runner, const jobs::JobProgress& prev_prog) noexcept;
    bool PublishEnvelope(const IpcEnvelope& env) noexcept;
    IpcDispatcher& dispatcher_;
    zmq::context_t owned_ctx_;
    zmq::context_t* ctx_ = nullptr;
    zmq::socket_t rep_, pub_;
    std::string bound_rep_ep_, bound_pub_ep_;
    uint64_t pub_seq_ = 0;
    uint16_t broadcasted_violation_ = RT_V_NONE;
    bool running_ = false, fault_broadcasted_ = false;
};
}  // namespace robotcontroller::ipc

// Non-RT IPC module & ZMQ LAN Proxy (PULL 20,608 B + PUB obs_ts_ns) for SERVO_STREAM_VLA (V6-U6A).
// Enforces D2=A (AUTO+operator_confirmed), D3=B (cap<=20% default, <=100% only weld_arc_locked_off + WELD_ARC_START lockout),
// D4=A (dynamic PULL/PUB, CRC32C, malformed_lan_frames, SPSC VlaRingWriterGate), and D5=A (Branch 5A/5B).
#pragma once
#include "robotcontroller/exec/VlaServoStreamEngine.hpp"
#include "robotcontroller/ipc/CellSharedContext.hpp"
#include <zmq.hpp>
#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
namespace robotcontroller::ipc {
class VlaStreamIpcModule final : public IIpcCommandModule {
public:
    explicit VlaStreamIpcModule(CellSharedContext& ctx);
    ~VlaStreamIpcModule() noexcept override;
    VlaStreamIpcModule(const VlaStreamIpcModule&) = delete; VlaStreamIpcModule& operator=(const VlaStreamIpcModule&) = delete;
    const char* ModuleName() const noexcept override { return "vla_stream"; }
    bool TryInterceptPre(const IpcEnvelope& req, const std::string& active_model_id, int64_t ts_ms, IpcEnvelope& out_resp, IpcErrorCode& out_err) override;
    bool TryInterceptCommand(const IpcEnvelope& req, const std::string& active_model_id, int64_t ts_ms, IpcEnvelope& out_resp, IpcErrorCode& out_err) override;
    void OnPostCommandAccepted(const std::string& req_type) noexcept override;
    bool IsVlaStreamActive() const noexcept { return engine_ && engine_->IsArmedActive(); }
    bool IsArmed() const noexcept { return engine_ && engine_->IsArmed(); }
    void PublishTelemetryIfArmed() noexcept; void AugmentStatusPayload(nlohmann::json& pl) const noexcept; void SafeStopOnShutdown(const char* reason = "daemon_shutdown") noexcept;
    exec::VlaServoStreamEngine& Engine() noexcept { return *engine_; } const exec::VlaServoStreamEngine& Engine() const noexcept { return *engine_; }
    std::string BoundPullEndpoint() const; std::string BoundPubEndpoint() const;
    uint64_t MalformedLanFrames() const noexcept { return malformed_lan_frames_.load(std::memory_order_acquire); }
    uint64_t TelemetryPubSeq() const noexcept { return telemetry_pub_seq_; }
private:
    bool StartLanProxy(const std::string& pull_bind_ep, const std::string& pub_bind_ep) noexcept;
    void StopLanReceiverOnly() noexcept; void StopLanProxy() noexcept; void LanRxLoop(std::string pull_bind_ep) noexcept; void PauseLanRx() noexcept; void ResumeLanRx() noexcept;
    nlohmann::json BuildStatePayload() const;
    CellSharedContext& ctx_; std::unique_ptr<exec::VlaServoStreamEngine> engine_; std::unique_ptr<zmq::context_t> zmq_ctx_; zmq::socket_t pub_;
    bool pub_open_ = false, lan_rx_running_ = false, pull_init_done_ = false, pull_bind_ok_ = false;
    std::thread lan_rx_thread_; std::atomic<bool> lan_stop_{false}, rx_pause_req_{false}, rx_paused_{false}; std::atomic<uint64_t> malformed_lan_frames_{0ULL};
    mutable std::mutex ep_mtx_; std::condition_variable pull_cv_; std::string bound_pull_ep_, bound_pub_ep_;
    uint64_t last_pub_sim_ns_ = 0ULL, last_pub_epoch_ = 0ULL, telemetry_pub_seq_ = 0ULL; exec::VlaStreamPhase last_pub_phase_ = exec::VlaStreamPhase::IDLE;
};
}  // namespace robotcontroller::ipc

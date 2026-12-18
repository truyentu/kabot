#include "robotcontroller/ipc/ZmqIpcServer.hpp"
#include "robotcontroller/planning/NdofCellSupport.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>

namespace robotcontroller::ipc {
namespace {
constexpr int64_t kZmqMaxTransportBytes = 1048576;
std::string TrimNullSuffix(std::string s) {
    while (!s.empty() && s.back() == '\0') s.pop_back();
    return s;
}
bool IsPrintableCorrId(const std::string& s) noexcept {
    if (s.empty() || s.size() > 128u) return false;
    for (unsigned char c : s) if (c < 0x21u || c > 0x7Eu) return false;
    return true;
}
}  // namespace

ZmqIpcServer::ZmqIpcServer(IpcDispatcher& dispatcher, zmq::context_t* shared_ctx)
    : dispatcher_(dispatcher), owned_ctx_(shared_ctx ? 0 : 1), ctx_(shared_ctx ? shared_ctx : &owned_ctx_) {}
ZmqIpcServer::~ZmqIpcServer() noexcept { Stop(); }

bool ZmqIpcServer::Start(const std::string& rep_endpoint, const std::string& pub_endpoint) noexcept {
    Stop();
    if (ctx_ == nullptr || rep_endpoint.empty() || pub_endpoint.empty()) return false;
    try {
        rep_ = zmq::socket_t(*ctx_, zmq::socket_type::rep);
        pub_ = zmq::socket_t(*ctx_, zmq::socket_type::pub);
        rep_.set(zmq::sockopt::linger, 0); pub_.set(zmq::sockopt::linger, 0);
        rep_.set(zmq::sockopt::maxmsgsize, kZmqMaxTransportBytes);
        rep_.set(zmq::sockopt::sndtimeo, 50); pub_.set(zmq::sockopt::sndtimeo, 0);
        pub_.set(zmq::sockopt::sndhwm, 64);
        rep_.bind(rep_endpoint); pub_.bind(pub_endpoint);
        bound_rep_ep_ = TrimNullSuffix(rep_.get(zmq::sockopt::last_endpoint));
        bound_pub_ep_ = TrimNullSuffix(pub_.get(zmq::sockopt::last_endpoint));
        dispatcher_.ResetBroadcastTracking();
        joint_topic_seq_ = 0ULL; status_topic_seq_ = 0ULL; weld_topic_seq_ = 0ULL;
        last_stamped_epoch_ = 0ULL; last_stamped_boot_id_.clear(); dropped_stale_count_ = 0ULL;
        fault_broadcasted_ = false; broadcasted_violation_ = RT_V_NONE; running_ = true;
        return true;
    } catch (const zmq::error_t&) { Stop(); return false; }
}
void ZmqIpcServer::Stop() noexcept {
    running_ = false; bound_rep_ep_.clear(); bound_pub_ep_.clear();
    try { rep_.close(); } catch (...) {}
    try { pub_.close(); } catch (...) {}
}
uint64_t ZmqIpcServer::NowNs() const noexcept {
    return (clock_fn_ != nullptr) ? clock_fn_() : dispatcher_.NowMonotonicNs();
}
void ZmqIpcServer::SyncEpochCountersIfNeeded() noexcept {
    try {
        const uint64_t cur_ep = dispatcher_.TelemetryEpoch();
        const std::string& cur_boot = dispatcher_.ControllerBootId();
        if (cur_ep != last_stamped_epoch_ || cur_boot != last_stamped_boot_id_) {
            joint_topic_seq_ = 0ULL; status_topic_seq_ = 0ULL; weld_topic_seq_ = 0ULL;
            last_stamped_epoch_ = cur_ep; last_stamped_boot_id_ = cur_boot;
        }
    } catch (...) {}
}
bool ZmqIpcServer::PublishEnvelope(const IpcEnvelope& env) noexcept {
    if (!running_) return false;
    try { const std::string raw = SerializeEnvelope(env); return pub_.send(zmq::buffer(raw), zmq::send_flags::dontwait).has_value(); }
    catch (...) { return false; }
}
bool ZmqIpcServer::PublishStampedTelemetry(IpcEnvelope& env, uint64_t& topic_seq_counter, uint64_t sample_ts_ns) noexcept {
    if (!running_) return false;
    const uint64_t publish_now_ns = NowNs();
    if (sample_ts_ns == 0ULL || (publish_now_ns > sample_ts_ns && (publish_now_ns - sample_ts_ns) > kMaxTelemetryPublishDelayNs)) {
        ++dropped_stale_count_;
        return false;
    }
    SyncEpochCountersIfNeeded();
    const uint64_t next_seq = topic_seq_counter + 1ULL;
    if (!dispatcher_.StampTelemetryPayload(env.payload, next_seq, sample_ts_ns)) return false;
    if (env.type == "WELD_STATE") {
        try { env.payload["producer_epoch"] = dispatcher_.TelemetryEpoch(); } catch (...) { return false; }
    }
    topic_seq_counter = next_seq;
    return PublishEnvelope(env);
}
bool ZmqIpcServer::PublishStatusSnapshot(const std::string& cid) noexcept {
    if (!running_) return false;
    const uint64_t sample_ts_ns = NowNs();
    IpcEnvelope env = dispatcher_.BuildStatusEnvelope(IsPrintableCorrId(cid) ? cid : std::string("pub-status"));
    uint64_t& seq_ref = (env.type == "WELD_STATE") ? weld_topic_seq_ : status_topic_seq_;
    return PublishStampedTelemetry(env, seq_ref, sample_ts_ns);
}
bool ZmqIpcServer::PublishWeldStateSnapshot(const std::string& cid) noexcept {
    if (!running_) return false;
    const uint64_t sample_ts_ns = NowNs();
    IpcEnvelope env = dispatcher_.BuildWeldStatePubEnvelope(IsPrintableCorrId(cid) ? cid : std::string("pub-weld"));
    uint64_t& seq_ref = (env.type == "WELD_STATE") ? weld_topic_seq_ : status_topic_seq_;
    return PublishStampedTelemetry(env, seq_ref, sample_ts_ns);
}
bool ZmqIpcServer::PublishJointTelemetrySnapshot(const std::string& cid) noexcept {
    if (!running_ || !dispatcher_.HasActiveModel()) return false;
    try {
        auto& runner = dispatcher_.Runner();
        if (!runner.IsConfigured()) return false;
        const uint64_t sample_ts_ns = NowNs();
        const auto q11 = runner.CurrentAllJointPositions();
        const auto qd11 = runner.CurrentAllJointVelocities();
        const auto& act_tool = dispatcher_.Jobs().ActiveToolSnapshot();
        if (!planning::MatchesCertifiedSafetyTcp(act_tool.tcp_xyz_mm, act_tool.tcp_rpy_rad, runner.Package().safety)) return false;
        std::array<double, 3> tcp_xyz{}, tcp_rpy{};
        if (!planning::ComputeAuthoritativeTcpPose11(runner.Package(), act_tool, q11, tcp_xyz, tcp_rpy)) return false;
        for (double v : q11) if (!std::isfinite(v)) return false;
        for (double v : qd11) if (!std::isfinite(v)) return false;
        for (double v : tcp_xyz) if (!std::isfinite(v)) return false;
        for (double v : tcp_rpy) if (!std::isfinite(v)) return false;
        auto body = planning::BuildJointPositionsPayloadJson(runner.Package(), act_tool, q11, qd11, tcp_xyz, tcp_rpy, jobs::ToString(runner.State()));
        body["ok"] = true;
        IpcEnvelope env{kIpcSchemaV11, "JOINT_TELEMETRY", IsPrintableCorrId(cid) ? cid : std::string("pub-joint"),
                        dispatcher_.NextMonotonicMs(), std::move(body)};
        return PublishStampedTelemetry(env, joint_topic_seq_, sample_ts_ns);
    } catch (...) { return false; }
}
void ZmqIpcServer::EmitTransitions(jobs::RunnerState prev_runner, const jobs::JobProgress& prev_prog) noexcept {
    if (!running_) return;
    auto& runner = dispatcher_.Runner();
    auto& jobs = dispatcher_.Jobs();
    SyncFaultLatchToJobs(runner, jobs);
    if (runner.State() != jobs::RunnerState::FAULT_LATCHED) {
        fault_broadcasted_ = false; broadcasted_violation_ = RT_V_NONE;
    } else if (!fault_broadcasted_ || runner.LastViolationCode() != broadcasted_violation_) {
        const uint16_t v = runner.LastViolationCode();
        PublishEnvelope(dispatcher_.BuildSafetyEventEnvelope(v, "evt-safety-" + std::to_string(++pub_seq_)));
        fault_broadcasted_ = true; broadcasted_violation_ = v;
    }
    if (dispatcher_.ConsumeHomingStateChanged(prev_runner)) {
        PublishEnvelope(dispatcher_.BuildHomingStateEnvelope("evt-home-" + std::to_string(++pub_seq_)));
    }
    const auto cur_prog = jobs.Progress();
    if (cur_prog.state != prev_prog.state || cur_prog.current_segment != prev_prog.current_segment ||
        cur_prog.job_id != prev_prog.job_id || cur_prog.total_segments != prev_prog.total_segments) {
        PublishEnvelope(dispatcher_.BuildJobProgressEnvelope("evt-job-" + std::to_string(++pub_seq_)));
    }
    if (runner.State() != prev_runner) (void)PublishStatusSnapshot("evt-stat-" + std::to_string(++pub_seq_));
}
bool ZmqIpcServer::PollOnce(int timeout_ms) noexcept {
    if (!running_) return false;
    try {
        zmq::pollitem_t item{rep_.handle(), 0, ZMQ_POLLIN, 0};
        zmq::poll(&item, 1, std::chrono::milliseconds(std::max(0, timeout_ms)));
        if ((item.revents & ZMQ_POLLIN) == 0) return false;
        zmq::message_t msg;
        if (!rep_.recv(msg, zmq::recv_flags::dontwait).has_value()) return false;
        const bool multipart = msg.more();
        if (multipart) { zmq::message_t extra; do { if (!rep_.recv(extra, zmq::recv_flags::dontwait).has_value()) break; } while (extra.more()); }
        const auto prev_runner = dispatcher_.Runner().State();
        const auto prev_prog = dispatcher_.Jobs().Progress();
        std::string reply;
        try {
            if (multipart) reply = dispatcher_.RejectTransportError(IpcErrorCode::INVALID_ENVELOPE, "multipart_not_supported");
            else if (msg.size() > IpcDispatcher::kMaxMessageBytes) reply = dispatcher_.RejectTransportError(IpcErrorCode::PAYLOAD_TOO_LARGE, "PAYLOAD_TOO_LARGE");
            else reply = dispatcher_.HandleRawRequest(std::string(static_cast<const char*>(msg.data()), msg.size()));
        } catch (...) {
            reply = R"({"schema_version":"ipc/1.0","type":"ERROR","correlation_id":"","ts_ms":0,"payload":{"ok":false,"error_code":"INVALID_ENVELOPE","detail":"internal_error"}})";
        }
        rep_.send(zmq::buffer(reply), zmq::send_flags::dontwait);
        EmitTransitions(prev_runner, prev_prog);
        return true;
    } catch (...) { return false; }
}
jobs::JobStatus ZmqIpcServer::StepControllerCycle() noexcept {
    auto& runner = dispatcher_.Runner();
    auto& jobs = dispatcher_.Jobs();
    if (!runner.IsConfigured()) return jobs::JobStatus::NOT_READY;
    const auto prev_runner = runner.State();
    const auto prev_prog = jobs.Progress();
    jobs::JobStatus st = jobs::JobStatus::OK;
    const auto js = jobs.State();
    if (js == jobs::JobState::RUNNING || js == jobs::JobState::PAUSING || js == jobs::JobState::STOPPING) st = jobs.StepJob();
    else if (runner.State() != jobs::RunnerState::FAULT_LATCHED) {
        if (const auto ms = runner.StepCycle(); ms != jobs::MotionStatus::OK) st = (ms == jobs::MotionStatus::LOG_ERROR) ? jobs::JobStatus::LOG_ERROR : jobs::JobStatus::FAULT_LATCHED;
    } else st = jobs::JobStatus::FAULT_LATCHED;
    SyncFaultLatchToJobs(runner, jobs);
    EmitTransitions(prev_runner, prev_prog);
    return st;
}
}  // namespace robotcontroller::ipc

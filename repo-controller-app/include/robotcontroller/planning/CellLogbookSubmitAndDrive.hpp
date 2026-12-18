// Clean-room Non-RT KSS 8.3 §13.1 Structured Logbook Engine, §11.14.2 Background Submit (SPS.SUB)
// Supervisor & Dual-Source RobStopLatch, and IEC 61800-7 CiA-402 CSP Drive FSA (F048, F051, F056, F057; B19-U4).
#pragma once
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>
namespace robotcontroller::planning {
enum class LogbookStatus : uint8_t { OK = 0, INVALID_ARGUMENT = 1, IO_ERROR = 2, CORRUPT_LOGBOOK = 3, BUFFER_FULL_PROTECTED = 4 };
enum class LogbookMessageType : uint8_t { STATUS = 0, NOTIFICATION = 1, ACKNOWLEDGEMENT = 2, WAIT = 3, DIALOG = 4, ERROR_MSG = 5 };
enum class LogbookUserClass : uint8_t { USER = 0, EXPERT = 1, INTERNAL = 2 };
enum class SubmitStatus : uint8_t {
    OK = 0, INVALID_ARGUMENT = 1, FORBIDDEN_MOTION_OR_SAFETY_WRITE = 2, MAX_RULES_EXCEEDED = 3, OUTPUT_CONFLICT = 4, NOT_RUNNING = 5
};
enum class SubmitTaskState : uint8_t { DESELECTED = 0, RUNNING = 1, STOPPED = 2, ERROR_STATE = 3 };
enum class SubmitStopMode : uint8_t { NONE = 0, RAMP_DOWN = 1, PATH_MAINTAINING = 2 };
enum class SubmitRuleOp : uint8_t { COPY_IN = 0, NOT_IN = 1, AND_IN = 2, OR_IN = 3, SET_CONST = 4, REQUEST_ROB_STOP = 5 };
enum class Cia402State : uint8_t {
    NOT_READY_TO_SWITCH_ON = 0, SWITCH_ON_DISABLED = 1, READY_TO_SWITCH_ON = 2, SWITCHED_ON = 3,
    OPERATION_ENABLED = 4, QUICK_STOP_ACTIVE = 5, FAULT_REACTION_ACTIVE = 6, FAULT = 7
};
const char* ToString(LogbookStatus st) noexcept; const char* ToString(LogbookMessageType tp) noexcept;
const char* ToString(LogbookUserClass cls) noexcept; const char* ToString(SubmitStatus st) noexcept;
const char* ToString(SubmitTaskState st) noexcept; const char* ToString(SubmitStopMode m) noexcept;
const char* ToString(Cia402State st) noexcept; std::string FormatKssTimestampMs(int64_t epoch_ms);
struct LogbookFilter6x3 {
    uint32_t enabled_mask = 0x3FFFFu;
    bool IsAllowed(LogbookMessageType tp, LogbookUserClass cls) const noexcept;
    void SetAllowed(LogbookMessageType tp, LogbookUserClass cls, bool allow) noexcept;
};
struct LogbookEntry {
    uint64_t seq = 0; int64_t epoch_ms = 0; std::string kss_timestamp, code, module_name, message;
    LogbookMessageType type = LogbookMessageType::STATUS; LogbookUserClass user_class = LogbookUserClass::USER;
    bool safety_protected = false;
};
class StructuredLogbookEngine {
public:
    explicit StructuredLogbookEngine(std::size_t max_capacity = 512);
    LogbookStatus ConfigureCapacity(std::size_t max_capacity);
    void SetFilter(LogbookFilter6x3 filter) noexcept { filter_.enabled_mask = (filter.enabled_mask & 0x3FFFFu); ++revision_; }
    LogbookFilter6x3 Filter() const noexcept { return filter_; }
    LogbookStatus Append(int64_t epoch_ms, LogbookMessageType type, LogbookUserClass user_class, const std::string& code,
                         const std::string& module_name, const std::string& message, bool safety_protected = false, uint64_t* out_seq = nullptr);
    std::vector<LogbookEntry> Query(const LogbookFilter6x3* custom_filter = nullptr, std::size_t max_results = 256) const;
    LogbookStatus SaveToDisk(const std::filesystem::path& file_path) const;
    LogbookStatus LoadFromDisk(const std::filesystem::path& file_path);
    std::size_t Size() const noexcept { return entries_.size(); }
    std::size_t ProtectedCount() const noexcept;
    uint64_t EvictedNonErrorCount() const noexcept { return evicted_non_error_; }
    uint64_t OverrunRejectedCount() const noexcept { return overrun_rejected_; }
    uint64_t Revision() const noexcept { return revision_; }
private:
    std::size_t max_capacity_ = 512; LogbookFilter6x3 filter_{}; std::vector<LogbookEntry> entries_;
    uint64_t next_seq_ = 1, evicted_non_error_ = 0, overrun_rejected_ = 0, revision_ = 0;
};
struct SubmitIoRule {
    std::string rule_id, raw_statement; SubmitRuleOp op = SubmitRuleOp::COPY_IN;
    uint8_t in_a = 1, in_b = 1, target_out_pin = 1; bool const_val = false; SubmitStopMode stop_mode = SubmitStopMode::NONE;
};
struct SubmitSnapshot {
    SubmitTaskState state = SubmitTaskState::DESELECTED;
    SubmitStopMode latched_stop_mode = SubmitStopMode::NONE, submit_stop_req = SubmitStopMode::NONE, plc_stop_req = SubmitStopMode::NONE;
    uint64_t submit_out_mask64 = 0, out_values_mask64 = 0, conflict_out_mask64 = 0, cycle_count = 0;
    bool rob_stopped = false, has_output_conflict = false;
};
uint64_t AuditSharedOutputConflicts(uint64_t robot_job_out_mask64, const std::vector<SubmitIoRule>& rules) noexcept;
class BackgroundSubmitSupervisor {
public:
    SubmitStatus ConfigureProgram(const std::vector<SubmitIoRule>& rules, uint64_t robot_job_out_mask64 = 0ULL);
    SubmitStatus Start() noexcept; void Stop() noexcept; void Deselect() noexcept; void ClearError() noexcept;
    SubmitStatus UpdateRobotJobOutMask(uint64_t robot_job_out_mask64) noexcept;
    SubmitStatus StepCycle(uint64_t digital_in_mask64, SubmitStopMode plc_stop_req, SubmitSnapshot* out_snap = nullptr) noexcept;
    const SubmitSnapshot& Snapshot() const noexcept { return snap_; }
    const std::vector<SubmitIoRule>& Rules() const noexcept { return rules_; }
private:
    void RecomputeStopLatch() noexcept;
    std::vector<SubmitIoRule> rules_; uint64_t robot_job_out_mask64_ = 0; SubmitSnapshot snap_{};
};
struct Cia402Snapshot {
    Cia402State state = Cia402State::NOT_READY_TO_SWITCH_ON;
    uint16_t statusword_0x6041 = 0x0000u, last_controlword_0x6040 = 0x0000u;
    bool operation_enabled = false, fault_latched = false, shortcut_rejected = false, reset_edge_accepted = false;
};
class Cia402DriveStateMachine {
public:
    Cia402Snapshot Step(uint16_t controlword_0x6040, bool hw_fault_pin, bool estop_active, bool dc_bus_ready = true) noexcept;
    const Cia402Snapshot& Snapshot() const noexcept { return snap_; }
    static Cia402State DecodeStatuswordState(uint16_t statusword_0x6041) noexcept;
private:
    Cia402Snapshot snap_{}; bool booted_ = false, prev_reset_bit_ = false;
};
}  // namespace robotcontroller::planning

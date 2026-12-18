// Non-RT KSS §5.11 Staged Tool Payload Registry, ISO 10218-1 4-Mode Fence & KSS §6.17 AUT EXT PLC
// Handshake Engine, and Tamper-Evident SHA-256 Support Bundle Exporter (F023, F030, F055, F073; B18-U4).
#pragma once
#include "robotcontroller/jobs/MotionSimRunner.hpp"
#include "robotcontroller/planning/ToolCatalogRegistry.hpp"
#include <robotcore/safety/PayloadAndCycleTiming.hpp>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

namespace robotcontroller::planning {
enum class PayloadRegistryStatus : uint8_t {
    OK = 0, INVALID_ARGUMENT = 1, NOT_FOUND = 2, IO_ERROR = 3,
    CORRUPT_REGISTRY = 4, UNSUPPORTED_VERSION = 5, UNVERIFIED_LOAD = 6, PAYLOAD_OVERLOAD = 7
};
enum class CellGateVerdict : uint8_t {
    PERMITTED = 0, ESTOP_ACTIVE = 1, PAYLOAD_FAULT = 2, USER_SAF_OPEN = 3,
    DEADMAN_RELEASED = 4, T1_SPEED_EXCEEDED = 5, INVALID_SPEED = 6, AUT_EXT_NOT_READY = 7
};
enum class PgnoType : uint8_t { BINARY = 1, BCD = 2, ONE_OF_N = 3 };
enum class PgnoParityMode : uint8_t { NONE = 0, EVEN = 1, ODD = 2 };
enum class AutExtFaultCode : uint8_t {
    NONE = 0, INVALID_CONFIG = 1, SHIPPING_1025_MOVE_ENABLE_BLOCKED = 2, NOT_EXT_MODE = 3,
    ESTOP_ACTIVE = 4, USER_SAF_OPEN = 5, PAYLOAD_FAULT = 6, MOVE_ENABLE_LOW = 7,
    DRIVES_OFF_ACTIVE = 8, PGNO_PARITY_ERROR = 9, PGNO_DECODE_ERROR = 10, PGNO_NOT_ALLOWLISTED = 11
};
const char* ToString(PayloadRegistryStatus st) noexcept;
const char* ToString(CellGateVerdict v) noexcept;
const char* ToString(AutExtFaultCode fc) noexcept;
std::string ComputeSha256Hex(const void* data, std::size_t size);

struct ToolPayloadRecord { std::string tcp_id; robotcore::safety::ToolPayloadPod payload{}; };
struct CellSafetyInputs {
    bool user_saf_closed = false, deadman_pressed = false, estop_active = false, payload_gate_ok = true;
    double commanded_tcp_speed_mm_s = 0.0;
};
struct AutExtProgramSlot { uint16_t pgno = 0; std::string job_id; };
struct AutExtConfig {
    uint16_t move_enable_input_index = 1025; bool check_move_enable = true;
    PgnoType pgno_type = PgnoType::BINARY; uint8_t pgno_length = 8;
    PgnoParityMode pgno_parity = PgnoParityMode::EVEN;
    std::vector<AutExtProgramSlot> allowlist;
};
struct AutExtPlcInputs {
    bool move_enable = false, drives_off_n = false, drives_on = false;
    bool conf_mess = false, pgno_valid = false, ext_start = false, pgno_parity_bit = false;
    uint16_t pgno_bits = 0;
};
struct AutExtSnapshot {
    AutExtFaultCode fault_code = AutExtFaultCode::SHIPPING_1025_MOVE_ENABLE_BLOCKED;
    bool configured = false, peri_rdy = false, stopmess = true, pro_act = false, pgno_req = false, start_triggered = false;
    uint16_t decoded_pgno = 0; std::string selected_job_id;
};
struct SupportBundleInput {
    std::string bundle_id = "bundle_01", robot_model_id = "ma2010", active_tcp_id = "torch_default";
    uint64_t exported_ts_ns = 0, payload_revision = 0;
    jobs::OperationMode mode = jobs::OperationMode::MANUAL_T1; bool user_saf_closed = false;
    AutExtConfig aut_ext_cfg{}; AutExtSnapshot aut_ext_snap{};
    robotcore::safety::ToolPayloadPod active_payload{}; robotcore::safety::PayloadEvaluationPod payload_eval{};
    robotcore::safety::RtCycleTimingStatsPod timing_stats{};
    std::filesystem::path data_root{}, session_dir{};
};
class ToolPayloadRegistry {
public:
    ToolPayloadRegistry() = default; explicit ToolPayloadRegistry(std::filesystem::path root_dir);
    void ConfigurePath(std::filesystem::path root_dir);
    PayloadRegistryStatus UpsertToolPayload(const std::string& model_id, const robotcore::safety::RatedPayloadEnvelopePod& rated_env,
        const ToolPayloadRecord& record, robotcore::safety::PayloadEvaluationPod& out_eval, uint64_t* out_revision = nullptr);
    PayloadRegistryStatus EvaluateToolFromDisk(const std::string& model_id, const std::string& tcp_id, robotcore::safety::RatedPayloadEnvelopePod& out_env,
        ToolPayloadRecord& out_record, robotcore::safety::PayloadEvaluationPod& out_eval, uint64_t* out_revision = nullptr) const;
private: std::filesystem::path root_dir_;
};
class CellModeAndAutExtEngine {
public:
    AutExtFaultCode Configure(const AutExtConfig& cfg);
    CellGateVerdict EvaluateMotionGate(jobs::OperationMode mode, const CellSafetyInputs& in) const noexcept;
    AutExtFaultCode DecodeAndValidatePgno(uint16_t pgno_bits, bool parity_bit, uint16_t& out_pgno, std::string& out_job_id) const;
    const AutExtSnapshot& StepPlcHandshake(jobs::OperationMode mode, const CellSafetyInputs& safety_in, const AutExtPlcInputs& plc_in, bool job_running = false);
    void NotifyJobEnded() noexcept;
    const AutExtConfig& Config() const noexcept { return cfg_; } const AutExtSnapshot& Snapshot() const noexcept { return snap_; }
private:
    AutExtConfig cfg_{}; AutExtSnapshot snap_{};
    bool prev_drives_on_ = false, prev_conf_mess_ = false, prev_ext_start_ = false, pgno_latched_ = false;
};
class SupportBundleExporter {
public:
    static PayloadRegistryStatus ExportBundle(const std::filesystem::path& bundle_dir, const SupportBundleInput& in);
    static PayloadRegistryStatus VerifyBundleManifest(const std::filesystem::path& bundle_dir);
};
}  // namespace robotcontroller::planning

// Non-RT ipc/1.1 Group B1 (9 Program Catalog/CAS/Compile cmds), Group B2 (5 BCO/Step/#BSTEP cmds),
// and Burst Lifecycle Routing preserving 100% ipc/1.0 JobManager compatibility (ADR-008, B21-U5).
#pragma once
#include "robotcontroller/exec/BurstFrontendCompilers.hpp"
#include "robotcontroller/exec/HybridBurstOrchestrator.hpp"
#include "robotcontroller/ipc/CellSharedContext.hpp"
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

namespace robotcontroller::ipc {
inline bool V11ActiveJob(jobs::JobState s) noexcept { return s == jobs::JobState::RUNNING || s == jobs::JobState::PAUSING || s == jobs::JobState::PAUSED || s == jobs::JobState::STOPPING; }
inline bool V11ReqStr(const nlohmann::json& j, const char* k, std::string& o) { const auto i = j.find(k); return i != j.end() && i->is_string() && (o = i->get<std::string>(), true); }
inline bool V11OptStr(const nlohmann::json& j, const char* k, const std::string& d, std::string& o) { const auto i = j.find(k); return (i == j.end()) ? (o = d, true) : (i->is_string() && (o = i->get<std::string>(), true)); }
inline bool V11ReqBool(const nlohmann::json& j, const char* k, bool& o) noexcept { const auto i = j.find(k); return i != j.end() && i->is_boolean() && (o = i->get<bool>(), true); }
inline bool V11OptBool(const nlohmann::json& j, const char* k, bool d, bool& o) noexcept { const auto i = j.find(k); return (i == j.end()) ? (o = d, true) : (i->is_boolean() && (o = i->get<bool>(), true)); }
inline bool V11ReqU64(const nlohmann::json& j, const char* k, uint64_t& o) noexcept { const auto i = j.find(k); return i != j.end() && i->is_number_integer() && (i->is_number_unsigned() ? (o = i->get<uint64_t>(), true) : (i->get<int64_t>() >= 0 && (o = static_cast<uint64_t>(i->get<int64_t>()), true))); }
inline bool V11ReqFin(const nlohmann::json& j, const char* k, double& o) noexcept { const auto i = j.find(k); return i != j.end() && i->is_number() && (o = i->get<double>(), std::isfinite(o)); }
inline bool V11OptFin(const nlohmann::json& j, const char* k, double d, double& o) noexcept { return (j.find(k) == j.end()) ? (o = d, true) : V11ReqFin(j, k, o); }

struct ProgramCatalogRecord {
    std::string program_id, name, dialect = "KRL_SRC", src_source, dat_source, skill_flow_json, source_sha256;
    uint64_t saved_revision = 1; int64_t updated_ts_ms = 0; bool archived = false, deleted = false;
};
class BurstProgramAndIoIpcModule final : public IIpcCommandModule {
public:
    explicit BurstProgramAndIoIpcModule(CellSharedContext& ctx);
    const char* ModuleName() const noexcept override { return "burst_program_and_io_v11"; }
    bool TryInterceptPre(const IpcEnvelope& req, const std::string& active_model_id, int64_t ts_ms, IpcEnvelope& out_resp, IpcErrorCode& out_err) override;
    bool TryInterceptCommand(const IpcEnvelope& req, const std::string& active_model_id, int64_t ts_ms, IpcEnvelope& out_resp, IpcErrorCode& out_err) override;
    void OnPostCommandAccepted(const std::string& req_type) noexcept override;
    bool ReloadFromDisk() noexcept;
    nlohmann::json ExportBackupSnapshot();
    bool ImportBackupSnapshot(const nlohmann::json& snap) noexcept;
    bool IsBstepHoldArmed() const noexcept { return bstep_hold_armed_; }
    bool IsOffPathBcoRequired() const noexcept { return manual_off_path_bco_needed_; }
    void ClearBstepHoldArmed() noexcept { bstep_hold_armed_ = false; }
private:
    bool EnsureLoaded() noexcept;
    bool WriteProgramRecordFile(const ProgramCatalogRecord& rec) noexcept;
    bool PersistCatalogAndRecord(const ProgramCatalogRecord* rec) noexcept;
    ProgramCatalogRecord* FindRecord(const std::string& id) noexcept;
    bool CompileFromPayload(const nlohmann::json& p, std::string& out_pid, std::string& out_sha, exec::BurstProgramIr& out_ir, exec::CompileDiagnostic& out_diag);
    CellSharedContext& ctx_;
    std::vector<ProgramCatalogRecord> programs_;
    uint64_t catalog_rev_ = 0;
    bool disk_loaded_ = false, catalog_corrupt_ = false, loaded_has_weld_ = false, bstep_hold_armed_ = false, manual_off_path_bco_needed_ = false;
};
}  // namespace robotcontroller::ipc

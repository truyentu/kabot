// Non-RT 1 kHz weld workflow coordinator & ipc/1.0 weld command handler (F044, E4-U5).
#pragma once
#include "robotcontroller/adapters/WeldJobAdapter.hpp"
#include "robotcontroller/dataplane/WeldProcessLogger.hpp"
#include "robotcontroller/ipc/IpcEnvelope.hpp"
#include "robotcontroller/ipc/StageTransactionStore.hpp"
#include "robotcontroller/planning/CollisionPreflightChecker.hpp"
#include "robotcontroller/welding/WeldProcessController.hpp"
#include <cstdint>
#include <memory>
#include <string>

namespace robotcontroller::exec { struct OrchestratorSnapshot; }
namespace robotcontroller::ipc {

class WeldWorkflowCoordinator {
public:
    WeldWorkflowCoordinator(jobs::MotionSimRunner& runner, jobs::JobManager& jobs,
                            welding::IWeldProcessPort& weld_port, IpcWorkspaceConfig workspace,
                            dataplane::SessionEventLogger* logger = nullptr);
    bool TryInterceptCommand(const IpcEnvelope& req, const std::string& active_model_id, int64_t ts_ms, IpcEnvelope& out_resp, IpcErrorCode& out_err);
    bool ApplyWeaveConfig(const welding::WeaveConfig& wv, const std::string& corr_id, IpcErrorCode& out_err, std::string& out_det);
    bool OnPostCommandAccepted(const std::string& req_type, const nlohmann::json& payload, int64_t ts_ms) noexcept;
    dataplane::LogStatus StepWeldCycle(uint64_t log_ts_hint_ns = 0ULL) noexcept;
    dataplane::LogStatus RecordBurstWeldSample(const exec::OrchestratorSnapshot& snap, const welding::WeldRecipe& active_recipe,
                                               const welding::WeldProcessFeedback& fb, uint64_t sim_now_ns,
                                               bool force = false, uint64_t log_ts_hint_ns = 0ULL) noexcept;
    bool IsHoldingMotionForSeamEnd() const noexcept;
    bool ConsumePubBroadcastNeeded() noexcept;
    void SafeStopOnShutdown(bool flush_postflow = false) noexcept;
    IpcEnvelope BuildWeldStateEnvelope(const std::string& corr_id, int64_t ts_ms) const;
    IpcEnvelope BuildStagedWeldJobEnvelope(const std::string& corr_id, const std::string& active_model_id, int64_t ts_ms) const;
    dataplane::LogStatus FinalizeSessionReport(const std::string& session_id) noexcept;
    bool IsWeldFaultLatched() const noexcept { return weld_ctrl_.State() == welding::WeldState::FAULT_LATCHED; }
    bool HasImportedWeldJob() const noexcept { return has_imported_job_; }
    bool HasTransactionalStage() const noexcept { return has_transactional_stage_; }
    bool IsD3LogFaulted() const noexcept { return d3_log_faulted_; }
    bool HasActiveBurstD3() const noexcept { return last_burst_d3_state_ != welding::WeldState::IDLE || last_burst_d3_arc_; }
    uint64_t LastD3LogTsNs() const noexcept { return last_d3_mono_ns_; }
    welding::WeldProcessController& ProcessController() noexcept { return weld_ctrl_; }
    const welding::WeldProcessController& ProcessController() const noexcept { return weld_ctrl_; }
    StageTransactionStore& StageStore() noexcept { return stage_store_; }
    const StageTransactionStore& StageStore() const noexcept { return stage_store_; }
    void BindBootIdentity(const std::string& boot_id) noexcept;
    void SyncDispatcherContext(const CellBindingTokens& tokens, uint64_t now_mono_ns) noexcept;
    void InvalidateTransactionalStage(const char* reason) noexcept;

private:
    uint64_t AdvanceWeldClockNs(uint64_t delta_ns = 1000000ULL) noexcept;
    welding::WeldMotionContext CurrentMotionContext(bool dry_run) const noexcept;
    bool IsJobSegmentWeld(std::size_t current_segment) const noexcept;
    void ClearImportedJob(bool reset_job_mgr) noexcept;
    void ExtinguishArcControlled(bool flush_postflow) noexcept;
    bool HandleLatchedWeldFault(const std::string& corr_id, uint64_t sim_now_ns, uint64_t log_ts_hint_ns = 0ULL) noexcept;
    bool AppendD3Now(uint64_t sim_now_ns, bool force, uint64_t log_ts_hint_ns = 0ULL) noexcept;
    bool BuildAndLoadContinuousJob(const nlohmann::json& p, const welding::WeaveConfig& wv, const std::string& cid,
                                   bool recheck_saved_scene, IpcErrorCode& out_err, std::string& out_det, nlohmann::json* out_ack = nullptr);
    bool RevalidateImportedJob(const welding::WeaveConfig& wv, const std::string& cid, bool clear_on_load_fail, IpcErrorCode& out_err, std::string& out_det);

    jobs::MotionSimRunner& runner_;
    jobs::JobManager& jobs_;
    IpcWorkspaceConfig workspace_;
    dataplane::SessionEventLogger* logger_;
    welding::WeldProcessController weld_ctrl_;
    StageTransactionStore stage_store_;
    CellBindingTokens cell_tokens_{};
    std::string bound_boot_id_, active_attempt_id_, active_stage_rcpt_id_;
    uint64_t mono_now_ns_ = 0ULL, active_op_gen_ = 0ULL;
    std::unique_ptr<dataplane::WeldProcessLogger> d3_logger_;
    adapters::ConvertedWeldJob imported_job_{};
    std::string imported_raw_json_;
    nlohmann::json cont_job_req_{};
    planning::ValidatedSceneView cont_scene_{};
    uint64_t weld_clock_ns_ = 1000000000ULL, last_d3_sim_ns_ = 0ULL, last_burst_d3_sim_ns_ = 0ULL, last_d3_mono_ns_ = 0ULL;
    uint32_t burst_d3_seq_ = 0; bool last_burst_d3_arc_ = false;
    welding::WeldState last_pub_state_ = welding::WeldState::IDLE, last_burst_d3_state_ = welding::WeldState::IDLE;
    welding::WeldFaultCode last_pub_fault_ = welding::WeldFaultCode::NONE;
    std::string last_burst_recipe_id_, last_burst_program_id_;
    bool last_pub_arc_ = false, last_d3_arc_ = false, pub_dirty_ = false, report_written_ = false, d3_log_faulted_ = false;
    bool has_imported_job_ = false, has_transactional_stage_ = false, has_continuous_job_ = false, has_cont_scene_ = false;
    bool active_weld_run_ = false, active_dry_run_ = false, manual_arc_active_ = false;
    bool manual_arc_inhibited_ = false, seam_end_dwell_ = false;
};
}  // namespace robotcontroller::ipc

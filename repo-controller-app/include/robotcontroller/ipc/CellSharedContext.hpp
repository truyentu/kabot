// Flat Non-RT CellSharedContext & IIpcCommandModule router + HybridBurstOrchestrator & ipc/1.1 host (B21-U1/U5).
#pragma once
#include "robotcontroller/dataplane/JointStateLogger.hpp"
#include "robotcontroller/ipc/WeldWorkflowCoordinator.hpp"
#include "robotcontroller/planning/FrameCalibrationSolver.hpp"
#include <robotcore/kinematics/PositionerKinematics.hpp>
#include <robotcore/safety/WorkspaceZoneMonitor.hpp>
#include <memory>
#include <vector>
namespace robotcontroller::exec { class HybridBurstOrchestrator; struct SourceSpanPod; }
namespace robotcontroller::planning { struct SubmitIoRule; }
namespace robotcontroller::ipc {
class AutonomyTemplateIpcModule; class BurstProgramAndIoIpcModule; class FlywheelIpcCoordinator; class MultiSeamCadZoneCoordinator; class NabotWeldAndDiagIpcModule;
class PositionerRtcpCoordinator; class ScanToWeldCoordinator; class SeamTrackingIpcCoordinator; class SplineMultipassCellCoordinator;
class Wave8CellOpsCoordinator; class WorkcellPoseCalibCoordinator; class VlaStreamIpcModule;
class IIpcCommandModule {
public:
    virtual ~IIpcCommandModule() = default; virtual const char* ModuleName() const noexcept = 0;
    virtual bool TryInterceptPre(const IpcEnvelope&, const std::string&, int64_t, IpcEnvelope&, IpcErrorCode&) { return false; }
    virtual bool TryInterceptCommand(const IpcEnvelope& req, const std::string& active_model_id, int64_t ts_ms, IpcEnvelope& out_resp, IpcErrorCode& out_err) = 0;
    virtual void OnPostCommandAccepted(const std::string&) noexcept {} virtual bool HasPendingOperatorGate() const noexcept { return false; }
};
struct CellAccessView { jobs::MotionSimRunner& runner; jobs::JobManager& jobs; WeldWorkflowCoordinator* weld; PositionerRtcpCoordinator* pos; planning::FrameCatalogRegistry& frame_reg; dataplane::SessionEventLogger* logger; std::string& perception_ep; bool& perception_online; uint32_t perception_timeout_ms; bool& has_pending_scan; uint64_t& job_seq; };
struct CellOpsView { jobs::MotionSimRunner& runner; jobs::JobManager& jobs; WeldWorkflowCoordinator* weld; PositionerRtcpCoordinator* pos; planning::FrameCatalogRegistry& frame_reg; dataplane::SessionEventLogger* logger; std::string& perception_ep; bool& perception_online; uint32_t perception_timeout_ms; uint64_t& job_seq; std::filesystem::path tools_root; const robotcore::kinematics::PositionerConfigPod* opt_pos_cfg; const robotcore::safety::WorkspaceZoneSetPod* opt_zones; double payload_vel_scale = 1.0, payload_aj_scale = 1.0; bool configured = false, any_corrupt_reg = false, has_other_pending = false; };
class CellSharedContext {
public:
    CellSharedContext(jobs::MotionSimRunner& r, jobs::JobManager& j, WeldWorkflowCoordinator* w, IpcWorkspaceConfig ws, std::string perc_ep, dataplane::SessionEventLogger* log, uint32_t perc_tmo_ms, dataplane::JointStateLogger* d1_log = nullptr, std::string session_id = "", bool build_wave_modules = true, welding::IWeldProcessPort* weld_port = nullptr);
    ~CellSharedContext();
    void RegisterPreModule(IIpcCommandModule* m) { if (m) pre_modules_.push_back(m); } void RegisterPostModule(IIpcCommandModule* m) { if (m) post_modules_.push_back(m); } void RegisterLifecycleModule(IIpcCommandModule* m) { if (m) lifecycle_modules_.push_back(m); }
    const std::vector<IIpcCommandModule*>& PreModules() const noexcept { return pre_modules_; } const std::vector<IIpcCommandModule*>& PostModules() const noexcept { return post_modules_; }
    bool TryDispatchTwoPhase(const IpcEnvelope& req, const std::string& active_model_id, int64_t ts_ms, IpcEnvelope& out_resp, IpcErrorCode& out_err);
    void NotifyPostCommandAccepted(const std::string& req_type) noexcept; bool IsDispatchingPostAccepted() const noexcept { return in_post_accept_; } bool HasAnyPendingGate(const IIpcCommandModule* exclude = nullptr) const noexcept;
    bool CallPerceptionIpc(const std::string& type, const std::string& cid, int64_t ts_ms, const nlohmann::json& payload, int timeout_ms, nlohmann::json& out_reply);
    CellAccessView AccessCell() noexcept; CellOpsView AccessWave8(const std::string& active_model_id) noexcept;
    void ResetProposalsUpToWave6(int64_t ts_ms) noexcept; void ResetAllProposalsAndRtcp(int64_t ts_ms) noexcept; void CutCellMotion(const char* reason, int64_t ts_ms) noexcept;
    std::filesystem::path ToolsRoot() const;
    static bool WriteStagedFile(const std::filesystem::path& path, const std::string& content, uint64_t& io_nonce) noexcept;
    static bool ReadFileUtf8(const std::filesystem::path& path, std::string& out) noexcept;
    static nlohmann::json SpanToJson(const exec::SourceSpanPod& sp);
    void AugmentStatusPayload(nlohmann::json& pl) const noexcept; void SyncOrchestratorContext(const std::string& active_model_id) noexcept;
    bool IsBurstSteppingActive() const noexcept; bool IsVlaStreamActive() const noexcept; void PublishVlaTelemetryIfArmed() noexcept; bool StepOrchestratorCycle() noexcept; void SafeStopOnShutdown(const char* reason = "daemon_shutdown") noexcept;
    exec::HybridBurstOrchestrator& Orchestrator() noexcept { return *orch_; } const exec::HybridBurstOrchestrator& Orchestrator() const noexcept { return *orch_; }
    BurstProgramAndIoIpcModule* BurstProgMod() noexcept { return burst_prog_.get(); } NabotWeldAndDiagIpcModule* NabotWeldMod() noexcept { return nabot_weld_.get(); }
    AutonomyTemplateIpcModule* AutonomyMod() noexcept { return autonomy_mod_.get(); } VlaStreamIpcModule* VlaMod() noexcept { return vla_mod_.get(); }
    uint64_t SubmitOwnedOutMask64() const noexcept { return submit_out_mask64_; } uint64_t SubmitOutValuesMask64() const noexcept { return submit_out_vals64_; } const std::string& SubmitStateStr() const noexcept { return submit_state_; } const std::vector<planning::SubmitIoRule>& SubmitRules() const noexcept { return submit_rules_; } const std::string& LastActiveModelId() const noexcept { return last_active_model_id_; } uint64_t& IoNonceRef() noexcept { return io_nonce_; }
    PositionerRtcpCoordinator* Positioner() noexcept { return pos_.get(); } SeamTrackingIpcCoordinator* Seam() noexcept { return seam_.get(); } ScanToWeldCoordinator* Scan() noexcept { return scan_.get(); } FlywheelIpcCoordinator* Flywheel() noexcept { return fw_.get(); }
    WorkcellPoseCalibCoordinator* Workcell6D() noexcept { return workcell6d_.get(); } MultiSeamCadZoneCoordinator* MultiSeam() noexcept { return multiseam_.get(); } SplineMultipassCellCoordinator* Wave7() noexcept { return wave7_.get(); } Wave8CellOpsCoordinator* Wave8() noexcept { return wave8_.get(); }
    jobs::MotionSimRunner& runner; jobs::JobManager& jobs; WeldWorkflowCoordinator* weld; IpcWorkspaceConfig workspace; dataplane::SessionEventLogger* logger; dataplane::JointStateLogger* d1_logger = nullptr; uint32_t perception_timeout_ms;
private:
    welding::SimulatedWeldProcessPort fallback_weld_port_{};
    std::unique_ptr<PositionerRtcpCoordinator> pos_; std::unique_ptr<SeamTrackingIpcCoordinator> seam_; std::unique_ptr<ScanToWeldCoordinator> scan_; std::unique_ptr<FlywheelIpcCoordinator> fw_;
public:
    planning::ToolCatalogRegistry& tool_reg; planning::FrameCatalogRegistry& frame_reg; std::string& perception_ep; bool& perception_online; uint64_t& job_seq;
private:
    bool in_post_accept_ = false; uint64_t submit_out_mask64_ = 0, submit_out_vals64_ = 0, io_nonce_ = 1; std::string last_active_model_id_, submit_state_ = "DESELECTED"; std::vector<planning::SubmitIoRule> submit_rules_;
    std::unique_ptr<WorkcellPoseCalibCoordinator> workcell6d_; std::unique_ptr<MultiSeamCadZoneCoordinator> multiseam_; std::unique_ptr<SplineMultipassCellCoordinator> wave7_; std::unique_ptr<Wave8CellOpsCoordinator> wave8_;
    std::unique_ptr<exec::HybridBurstOrchestrator> orch_; std::unique_ptr<NabotWeldAndDiagIpcModule> nabot_weld_; std::unique_ptr<BurstProgramAndIoIpcModule> burst_prog_; std::unique_ptr<AutonomyTemplateIpcModule> autonomy_mod_; std::unique_ptr<VlaStreamIpcModule> vla_mod_;
    std::vector<std::unique_ptr<IIpcCommandModule>> adapters_; std::vector<IIpcCommandModule*> pre_modules_, post_modules_, lifecycle_modules_;
};
}  // namespace robotcontroller::ipc

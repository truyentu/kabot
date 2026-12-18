#include "robotcontroller/ipc/CellSharedContext.hpp"
#include "robotcontroller/ipc/AutonomyTemplateIpcModule.hpp"
#include "robotcontroller/ipc/BurstProgramAndIoIpcModule.hpp"
#include "robotcontroller/ipc/FlywheelIpcCoordinator.hpp"
#include "robotcontroller/ipc/MultiSeamCadZoneCoordinator.hpp"
#include "robotcontroller/ipc/NabotWeldAndDiagIpcModule.hpp"
#include "robotcontroller/ipc/PositionerRtcpCoordinator.hpp"
#include "robotcontroller/ipc/ScanToWeldCoordinator.hpp"
#include "robotcontroller/ipc/SeamTrackingIpcCoordinator.hpp"
#include "robotcontroller/ipc/SplineMultipassCellCoordinator.hpp"
#include "robotcontroller/ipc/Wave8CellOpsCoordinator.hpp"
#include "robotcontroller/ipc/WorkcellPoseCalibCoordinator.hpp"
#include "robotcontroller/ipc/VlaStreamIpcModule.hpp"
#include <algorithm>
#include <chrono>
#include <fstream>
#include <thread>
namespace robotcontroller::ipc { namespace {
bool IsActiveJob(jobs::JobState s) noexcept { return s == jobs::JobState::RUNNING || s == jobs::JobState::PAUSING || s == jobs::JobState::PAUSED || s == jobs::JobState::STOPPING; }
struct FlywheelMod final : IIpcCommandModule { FlywheelIpcCoordinator& fw; explicit FlywheelMod(FlywheelIpcCoordinator& f) noexcept : fw(f) {} const char* ModuleName() const noexcept override { return "flywheel"; } bool TryInterceptPre(const IpcEnvelope& q, const std::string& m, int64_t t, IpcEnvelope& r, IpcErrorCode& e) override { return fw.TryInterceptCommand(q, m, t, r, e); } bool TryInterceptCommand(const IpcEnvelope&, const std::string&, int64_t, IpcEnvelope&, IpcErrorCode&) override { return false; } };
struct SeamMod final : IIpcCommandModule { SeamTrackingIpcCoordinator& s; explicit SeamMod(SeamTrackingIpcCoordinator& x) noexcept : s(x) {} const char* ModuleName() const noexcept override { return "seam_tracking"; } bool TryInterceptCommand(const IpcEnvelope& q, const std::string& m, int64_t t, IpcEnvelope& r, IpcErrorCode& e) override { return s.TryInterceptCommand(q, m, t, r, e); } void OnPostCommandAccepted(const std::string& rt) noexcept override { s.OnPostCommandAccepted(rt); } };
}  // namespace
CellSharedContext::CellSharedContext(jobs::MotionSimRunner& r, jobs::JobManager& j, WeldWorkflowCoordinator* w, IpcWorkspaceConfig ws, std::string perc_ep, dataplane::SessionEventLogger* log, uint32_t perc_tmo_ms, dataplane::JointStateLogger* d1_log, std::string session_id, bool build_wave_modules, welding::IWeldProcessPort* weld_port)
    : runner(r), jobs(j), weld(w), workspace(std::move(ws)), logger(log), d1_logger(d1_log), perception_timeout_ms(std::clamp<uint32_t>(perc_tmo_ms, 20u, 450u)),
      pos_(std::make_unique<PositionerRtcpCoordinator>(runner, jobs, weld, workspace, logger)), seam_(std::make_unique<SeamTrackingIpcCoordinator>(runner, jobs, weld, perc_ep, logger, std::min<uint32_t>(perc_tmo_ms, 35u))),
      scan_(std::make_unique<ScanToWeldCoordinator>(runner, jobs, weld, workspace, perc_ep, logger, perc_tmo_ms)), fw_(std::make_unique<FlywheelIpcCoordinator>(runner, jobs, weld, scan_.get(), logger, d1_log, std::move(session_id), std::move(perc_ep), perc_tmo_ms)),
      tool_reg(scan_->ToolReg()), frame_reg(scan_->FrameReg()), perception_ep(scan_->PerceptionEpRef()), perception_online(scan_->PerceptionOnlineRef()), job_seq(scan_->JobSeqRef()) {
    fallback_weld_port_.SetGasPressureOk(true); fallback_weld_port_.SetIgnitionDelayNs(2000000ULL);
    orch_ = std::make_unique<exec::HybridBurstOrchestrator>(runner, weld ? &weld->ProcessController() : nullptr, weld_port ? weld_port : &fallback_weld_port_);
    orch_->SetPerceptionCallback([this](const exec::PerceptionCallIr&) { nlohmann::json rep; return !perception_ep.empty() && CallPerceptionIpc("GET_MODEL_REGISTRY", "burst-perc", 1, nlohmann::json::object(), static_cast<int>(perception_timeout_ms), rep) && rep.value("type", "") == "MODEL_REGISTRY"; });
    fw_->SetCellBusyCallback([this]() noexcept { try { const auto osn = orch_ ? orch_->Snapshot() : exec::OrchestratorSnapshot{}; return IsBurstSteppingActive() || IsVlaStreamActive() || osn.state == exec::OrchestratorState::PAUSED || osn.paused_in_seam || osn.postflow_gas_active || (pos_ != nullptr && pos_->IsRtcpJobActive()); } catch (...) { return true; } });
    scan_->SetPositionerCoordinator(pos_.get()); scan_->SetSeamTrackingCoordinator(seam_.get()); if (!build_wave_modules) return;
    scan_->SetCellContext(this); workcell6d_ = std::make_unique<WorkcellPoseCalibCoordinator>(*this); multiseam_ = std::make_unique<MultiSeamCadZoneCoordinator>(*this); wave7_ = std::make_unique<SplineMultipassCellCoordinator>(*this); wave8_ = std::make_unique<Wave8CellOpsCoordinator>(*this); pos_->SetWave7(wave7_.get());
    nabot_weld_ = std::make_unique<NabotWeldAndDiagIpcModule>(*this); burst_prog_ = std::make_unique<BurstProgramAndIoIpcModule>(*this);
    autonomy_mod_ = std::make_unique<AutonomyTemplateIpcModule>(*this); vla_mod_ = std::make_unique<VlaStreamIpcModule>(*this);
    orch_->SetRecipeResolver([this](const std::string& key, welding::WeldRecipe& out) { return nabot_weld_ && nabot_weld_->ResolveBurstRecipe(key, out); });
    adapters_.push_back(std::make_unique<FlywheelMod>(*fw_)); RegisterPreModule(adapters_.back().get()); RegisterPostModule(scan_.get()); RegisterLifecycleModule(scan_.get()); RegisterPreModule(pos_.get()); RegisterLifecycleModule(pos_.get());
    adapters_.push_back(std::make_unique<SeamMod>(*seam_)); RegisterPreModule(adapters_.back().get()); RegisterLifecycleModule(adapters_.back().get());
    for (IIpcCommandModule* m : {static_cast<IIpcCommandModule*>(workcell6d_.get()), static_cast<IIpcCommandModule*>(multiseam_.get()), static_cast<IIpcCommandModule*>(wave7_.get()), static_cast<IIpcCommandModule*>(wave8_.get())}) RegisterPreModule(m);
    for (IIpcCommandModule* m : {static_cast<IIpcCommandModule*>(vla_mod_.get()), static_cast<IIpcCommandModule*>(autonomy_mod_.get()), static_cast<IIpcCommandModule*>(burst_prog_.get()), static_cast<IIpcCommandModule*>(nabot_weld_.get()), static_cast<IIpcCommandModule*>(workcell6d_.get()), static_cast<IIpcCommandModule*>(multiseam_.get()), static_cast<IIpcCommandModule*>(wave8_.get()), static_cast<IIpcCommandModule*>(wave7_.get())}) RegisterLifecycleModule(m);
}
CellSharedContext::~CellSharedContext() { if (pos_) pos_->SetWave7(nullptr); if (scan_) { scan_->SetCellContext(nullptr); scan_->SetSeamTrackingCoordinator(nullptr); scan_->SetPositionerCoordinator(nullptr); } }
bool CellSharedContext::TryDispatchTwoPhase(const IpcEnvelope& req, const std::string& m, int64_t ts, IpcEnvelope& resp, IpcErrorCode& err) {
    if (!m.empty()) last_active_model_id_ = m;
    auto fin = [&](bool hit) {
        if (hit && err == IpcErrorCode::NONE && orch_ && req.type == "CONFIGURE_SUBMIT_TASK" && req.payload.contains("rules") && req.payload["rules"].is_array()) {
            try {
                std::vector<planning::SubmitIoRule> rl;
                for (const auto& j : req.payload["rules"]) if (j.is_object()) {
                    planning::SubmitIoRule r{};
                    r.rule_id = (j.contains("rule_id") && j["rule_id"].is_string()) ? j["rule_id"].get<std::string>() : "";
                    r.raw_statement = (j.contains("raw_statement") && j["raw_statement"].is_string()) ? j["raw_statement"].get<std::string>() : "";
                    const bool is_stop = j.contains("op") && j["op"].is_string() && j["op"].get<std::string>() == "REQUEST_ROB_STOP";
                    const uint64_t p0 = (j.contains("target_out_pin") && j["target_out_pin"].is_number_unsigned()) ? j["target_out_pin"].get<uint64_t>() : (is_stop ? 0ULL : 1ULL);
                    r.target_out_pin = static_cast<uint8_t>(p0); if (p0 == 0ULL) r.op = planning::SubmitRuleOp::REQUEST_ROB_STOP; rl.push_back(std::move(r));
                }
                submit_rules_ = rl; orch_->SetSubmitRules(std::move(rl)); submit_out_mask64_ = resp.payload.value("submit_out_mask64", 0ULL); submit_state_ = resp.payload.value("submit_state", submit_state_);
            } catch (...) {}
        } else if (hit && err == IpcErrorCode::NONE && orch_ && req.type == "CONTROL_SUBMIT_STATE") {
            try {
                if (req.payload.contains("action") && req.payload["action"].is_string() && req.payload["action"].get<std::string>() == "deselect") { submit_rules_.clear(); orch_->SetSubmitRules({}); submit_out_mask64_ = submit_out_vals64_ = 0ULL; }
                if (req.payload.contains("digital_in_mask64") && req.payload["digital_in_mask64"].is_number_integer()) orch_->SetDigitalInMask64(req.payload["digital_in_mask64"].get<uint64_t>());
                submit_state_ = resp.payload.value("submit_state", submit_state_); submit_out_vals64_ = resp.payload.value("submit_out_values_mask64", submit_out_vals64_); orch_->SetExternalStopLatch(resp.payload.value("rob_stop_latched", false));
            } catch (...) {}
        }
        return hit;
    };
    if (vla_mod_ && vla_mod_->TryInterceptPre(req, m, ts, resp, err)) return fin(true);
    if (autonomy_mod_ && autonomy_mod_->TryInterceptPre(req, m, ts, resp, err)) return fin(true);
    if (burst_prog_ && burst_prog_->TryInterceptPre(req, m, ts, resp, err)) return fin(true);
    if (nabot_weld_ && nabot_weld_->TryInterceptPre(req, m, ts, resp, err)) return fin(true);
    for (auto* x : pre_modules_) if (x->TryInterceptPre(req, m, ts, resp, err)) return fin(true);
    for (auto* x : post_modules_) if (x->TryInterceptPre(req, m, ts, resp, err)) return fin(true);
    if (vla_mod_ && vla_mod_->TryInterceptCommand(req, m, ts, resp, err)) return fin(true);
    if (autonomy_mod_ && autonomy_mod_->TryInterceptCommand(req, m, ts, resp, err)) return fin(true);
    if (burst_prog_ && burst_prog_->TryInterceptCommand(req, m, ts, resp, err)) return fin(true);
    if (nabot_weld_ && nabot_weld_->TryInterceptCommand(req, m, ts, resp, err)) return fin(true);
    for (auto* x : pre_modules_) if (x->TryInterceptCommand(req, m, ts, resp, err)) return fin(true);
    for (auto* x : post_modules_) if (x->TryInterceptCommand(req, m, ts, resp, err)) return fin(true);
    return false;
}
void CellSharedContext::NotifyPostCommandAccepted(const std::string& rt) noexcept { if (!in_post_accept_) { in_post_accept_ = true; for (auto* m : lifecycle_modules_) m->OnPostCommandAccepted(rt); in_post_accept_ = false; } }
bool CellSharedContext::HasAnyPendingGate(const IIpcCommandModule* ex) const noexcept { for (const auto* m : lifecycle_modules_) if (m != ex && m->HasPendingOperatorGate()) return true; return false; }
bool CellSharedContext::CallPerceptionIpc(const std::string& type, const std::string& cid, int64_t ts_ms, const nlohmann::json& payload, int timeout_ms, nlohmann::json& out_reply) { return scan_ && scan_->CallPerceptionIpc(type, cid, ts_ms, payload, timeout_ms, out_reply); }
CellAccessView CellSharedContext::AccessCell() noexcept { return {runner, jobs, weld, pos_.get(), frame_reg, logger, perception_ep, perception_online, perception_timeout_ms, scan_->MutablePendingFlag(), job_seq}; }
CellOpsView CellSharedContext::AccessWave8(const std::string& active_model_id) noexcept {
    const bool cfgd = runner.IsConfigured() && !active_model_id.empty() && pos_ != nullptr; if (cfgd && wave7_ != nullptr) wave7_->SyncPayloadState(active_model_id);
    const auto tr = cfgd ? (pos_->Workspace().tools_dir.empty() ? (pos_->Workspace().jobs_dir / "tools") : pos_->Workspace().tools_dir) : std::filesystem::path{}; const bool use_8 = cfgd && pos_->HasExtAxes() && runner.Package().safety.num_joints == 8;
    return {runner, jobs, weld, pos_.get(), frame_reg, logger, perception_ep, perception_online, perception_timeout_ms, job_seq, tr, use_8 ? &pos_->Calib().Config() : nullptr, (cfgd && pos_->HasActiveZones()) ? &pos_->ActiveZones() : nullptr, wave7_ ? wave7_->PayloadVelocityScale() : 1.0, wave7_ ? wave7_->PayloadAccelJerkScale() : 1.0, cfgd, cfgd && ((wave7_ && wave7_->PayloadCorrupt()) || pos_->ZoneCorrupt() || (pos_->HasExtAxes() && pos_->CalibCorrupt())), HasAnyPendingGate(wave8_.get())};
}
void CellSharedContext::ResetProposalsUpToWave6(int64_t ts_ms) noexcept { if (multiseam_) multiseam_->ClearCadProposals(); if (workcell6d_) workcell6d_->ClearPoseProposal(); if (scan_) { scan_->ClearPendingProposalOnly(); scan_->ClearAcceptedScanJob(ts_ms); } }
void CellSharedContext::ResetAllProposalsAndRtcp(int64_t ts_ms) noexcept { if (wave7_) { wave7_->ClearGrooveState(); wave7_->ClearRestartState(); } ResetProposalsUpToWave6(ts_ms); if (pos_) pos_->ClearRtcpJob(); }
void CellSharedContext::CutCellMotion(const char* reason, int64_t ts_ms) noexcept { try { SafeStopOnShutdown(reason); if (weld) (void)weld->OnPostCommandAccepted("STOP_JOB", nlohmann::json::object(), ts_ms); if (IsActiveJob(jobs.State())) (void)jobs.StopJob(reason); if (pos_ && pos_->IsRtcpJobActive()) pos_->StopActiveRtcpForGate(reason); (void)runner.RequestHoldStop(reason); if (wave7_) wave7_->NotifyAutExtJobEnded(); } catch (...) {} }
std::filesystem::path CellSharedContext::ToolsRoot() const { return workspace.tools_dir.empty() ? (workspace.jobs_dir / "tools") : workspace.tools_dir; }
bool CellSharedContext::WriteStagedFile(const std::filesystem::path& path, const std::string& content, uint64_t& io_nonce) noexcept try {
    if (path.empty() || path.filename().empty()) return false;
    std::error_code ec; if (const auto p = path.parent_path(); !p.empty()) { std::filesystem::create_directories(p, ec); if (ec || !std::filesystem::is_directory(p, ec)) return false; }
    std::filesystem::path tmp; for (int k = 0; k < 64; ++k) { tmp = path; tmp += ".tmp." + std::to_string(++io_nonce); if (!std::filesystem::exists(tmp, ec) && !ec) break; }
    { std::ofstream out(tmp, std::ios::binary | std::ios::trunc); if (!out.is_open()) return false; out.write(content.data(), static_cast<std::streamsize>(content.size())); out.flush(); if (!out.good()) return false; }
    for (int r = 0; r < 25; ++r) { std::filesystem::rename(tmp, path, ec); if (!ec) return true; std::this_thread::sleep_for(std::chrono::milliseconds(2)); } return false;
} catch (...) { return false; }
bool CellSharedContext::ReadFileUtf8(const std::filesystem::path& path, std::string& out) noexcept try { out.clear(); std::ifstream in(path, std::ios::binary); if (!in.is_open()) return false; out.assign((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>()); return in.good() || in.eof(); } catch (...) { return false; }
nlohmann::json CellSharedContext::SpanToJson(const exec::SourceSpanPod& sp) {
    std::size_t n = 0; while (n < 36u && sp.node_id[n] != '\0') ++n;
    return {{"module_id", sp.module_id}, {"line_no", sp.line_no}, {"col_no", sp.col_no}, {"dialect", sp.dialect == exec::SourceDialect::SKILL_FLOW_JSON ? "SKILL_FLOW_JSON" : (sp.dialect == exec::SourceDialect::CYPWELD_IMPORT ? "CYPWELD_IMPORT" : "KRL_SRC")}, {"flags", sp.flags}, {"node_id", std::string(sp.node_id, n)}};
}
void CellSharedContext::AugmentStatusPayload(nlohmann::json& pl) const noexcept {
    try {
        if (!orch_) return;
        const auto sn = orch_->Snapshot(); const auto bs = orch_->BstepRing().Snapshot(runner.IsConfigured() ? runner.CurrentTimeNs() : 0ULL);
        pl["active_span"] = SpanToJson(sn.active_span); pl["bstep_arrow_state"] = exec::ToString(bs.arrow_state); pl["orchestrator_state"] = exec::ToString(sn.state); pl["step_mode"] = exec::ToString(sn.step_mode);
        pl["bco_complete"] = sn.bco_complete && !(burst_prog_ && burst_prog_->IsOffPathBcoRequired());
        pl["arc_enable_cmd"] = sn.arc_enable_cmd; pl["postflow_gas_active"] = sn.postflow_gas_active; pl["power_source_locked_off"] = sn.power_source_locked_off; pl["burst_dry_run"] = sn.dry_run;
        pl["paused_in_seam"] = sn.paused_in_seam; pl["weld_interrupt_acked"] = sn.weld_interrupt_acked; pl["seam_overlap_restart_ready"] = sn.seam_overlap_restart_ready; pl["burst_fault_code"] = sn.fault_code;
        pl["burst_weld_state"] = welding::ToString(sn.weld_state); pl["burst_weld_fault_code"] = welding::ToString(sn.weld_fault_code);
        if (nabot_weld_) pl["user_role"] = ToString(nabot_weld_->UserRole());
        if (autonomy_mod_) pl["autonomy_bead_reject_latched"] = autonomy_mod_->IsBeadRejectLatched();
        if (vla_mod_) vla_mod_->AugmentStatusPayload(pl);
        if (sn.state != exec::OrchestratorState::IDLE && jobs.State() == jobs::JobState::EMPTY) {
            pl["job_id"] = sn.program_id;
            pl["job_state"] = (sn.state == exec::OrchestratorState::LOADED_BCO_REQUIRED || sn.state == exec::OrchestratorState::READY) ? "PREFLIGHT_OK" : (sn.state == exec::OrchestratorState::PAUSED ? "PAUSED" : (sn.state == exec::OrchestratorState::COMPLETED ? "COMPLETED" : (sn.state == exec::OrchestratorState::FAULTED ? "ABORTED" : "RUNNING")));
        }
    } catch (...) {}
}
void CellSharedContext::SyncOrchestratorContext(const std::string& active_model_id) noexcept try {
    if (!orch_) return; if (!active_model_id.empty()) last_active_model_id_ = active_model_id; if (!runner.IsConfigured()) return;
    orch_->SetToolSnapshot(jobs.ActiveToolSnapshot());
    if (wave7_ && !last_active_model_id_.empty()) { wave7_->SyncPayloadState(last_active_model_id_); orch_->SetPayloadDerating(wave7_->PayloadVelocityScale(), wave7_->PayloadAccelJerkScale()); }
    const planning::ValidatedSceneView* sc_ptr = (scan_ && scan_->SceneCapturedNs() > 0ULL && scan_->LastScene().valid) ? &scan_->LastScene() : nullptr;
    const uint64_t sc_now_ns = (sc_ptr != nullptr) ? ((logger != nullptr) ? logger->NowNs() : dataplane::DefaultMonotonicNowNs()) : 0ULL;
    const robotcore::safety::WorkspaceZoneSetPod* z_ptr = nullptr;
    const robotcore::kinematics::PositionerConfigPod* p_ptr = nullptr;
    if (pos_ && !last_active_model_id_.empty()) {
        pos_->SyncPackageCalibrationState(last_active_model_id_);
        if (pos_->HasActiveZones()) z_ptr = &pos_->ActiveZones();
        if (pos_->HasExtAxes() && runner.Package().safety.num_joints == 8 && pos_->Calib().Status().verified && !pos_->CalibCorrupt()) p_ptr = &pos_->Calib().Config();
    }
    orch_->SetSceneAndZones(sc_ptr, sc_now_ns, z_ptr);
    orch_->SetPositionerConfig(p_ptr);
} catch (...) {}
bool CellSharedContext::IsBurstSteppingActive() const noexcept try {
    if (!orch_) return false; const auto sn = orch_->Snapshot();
    return sn.state == exec::OrchestratorState::RUNNING_BURST || sn.state == exec::OrchestratorState::WAITING_IO || sn.state == exec::OrchestratorState::ISR_BRAKING || sn.state == exec::OrchestratorState::ISR_ACTIVE || sn.postflow_gas_active || (burst_prog_ && burst_prog_->IsBstepHoldArmed());
} catch (...) { return false; }
bool CellSharedContext::IsVlaStreamActive() const noexcept { return vla_mod_ && vla_mod_->IsVlaStreamActive(); }
void CellSharedContext::PublishVlaTelemetryIfArmed() noexcept { if (vla_mod_) vla_mod_->PublishTelemetryIfArmed(); }
bool CellSharedContext::StepOrchestratorCycle() noexcept try {
    if (!orch_ || !runner.IsConfigured()) return true; (void)orch_->StepTick1ms();
    if (burst_prog_ && burst_prog_->IsBstepHoldArmed() && !orch_->BstepRing().Snapshot(runner.CurrentTimeNs()).lease_active && runner.State() != jobs::RunnerState::TRAJECTORY_ACTIVE) burst_prog_->ClearBstepHoldArmed();
    SyncFaultLatchToJobs(runner, jobs); return true;
} catch (...) { return false; }
void CellSharedContext::SafeStopOnShutdown(const char* reason) noexcept try { if (vla_mod_) vla_mod_->SafeStopOnShutdown(reason); const bool wb = burst_prog_ && burst_prog_->IsBstepHoldArmed(); if (burst_prog_) burst_prog_->ClearBstepHoldArmed(); if (orch_ && (wb || orch_->Snapshot().state != exec::OrchestratorState::IDLE || orch_->Snapshot().postflow_gas_active)) { orch_->ReleaseBackwardHold(); (void)orch_->StopAndResetJob(); } } catch (...) {}
}  // namespace robotcontroller::ipc

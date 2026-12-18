#include "robotcontroller/ipc/BurstProgramAndIoIpcModule.hpp"
#include "robotcontroller/ipc/NabotWeldAndDiagIpcModule.hpp"
#include "robotcontroller/ipc/PositionerRtcpCoordinator.hpp"
#include "robotcontroller/ipc/SplineMultipassCellCoordinator.hpp"
#include "robotcontroller/planning/CellSafetyPayloadAndBundle.hpp"
#include <algorithm>

namespace robotcontroller::ipc {
namespace {
bool IsSafeTitle(const std::string& s) noexcept { if (s.empty() || s.size() > 128u) return false; for (unsigned char c : s) if (c < 0x20u || c == 0x7Fu) return false; return true; }
std::string ComputeProgSha(const ProgramCatalogRecord& r) {
    const std::string body = (r.dialect == "SKILL_FLOW_JSON") ? r.skill_flow_json : (r.dat_source + "\n---\n" + r.src_source);
    return planning::ComputeSha256Hex(body.data(), body.size());
}
bool HasWeldBarrier(const exec::BurstProgramIr& ir) noexcept {
    for (const auto& b : ir.blocks) if (b.kind == exec::IrBlockKind::WELD_BARRIER && b.weld.op == exec::WeldBarrierOpKind::ARC_START) return true;
    for (const auto& s : ir.isr_subroutines) for (const auto& b : s.blocks) if (b.kind == exec::IrBlockKind::WELD_BARRIER && b.weld.op == exec::WeldBarrierOpKind::ARC_START) return true;
    return false;
}
bool ParseStepModeStr(const std::string& s, exec::StepExecMode& o) noexcept {
    if (s == "#GO" || s == "GO") return (o = exec::StepExecMode::GO, true);
    if (s == "#MSTEP" || s == "MSTEP") return (o = exec::StepExecMode::MSTEP, true);
    if (s == "#ISTEP" || s == "ISTEP") return (o = exec::StepExecMode::ISTEP, true);
    return (s == "#BSTEP" || s == "BSTEP") && (o = exec::StepExecMode::BSTEP, true);
}
IpcErrorCode MapOrchErr(exec::OrchestratorStatus s, const jobs::MotionSimRunner& r) noexcept {
    if (s == exec::OrchestratorStatus::BCO_REQUIRED || s == exec::OrchestratorStatus::MODE_FORBIDDEN || s == exec::OrchestratorStatus::WELD_INTERRUPT_ACK_REQUIRED || s == exec::OrchestratorStatus::SEAM_OVERLAP_RESTART_REQUIRED) return IpcErrorCode::MODE_FORBIDDEN;
    if (s == exec::OrchestratorStatus::INVALID_STATE) return IpcErrorCode::NOT_READY;
    if (s == exec::OrchestratorStatus::INVALID_ARGUMENT) return IpcErrorCode::INVALID_PAYLOAD;
    return (s == exec::OrchestratorStatus::MOTION_OR_WELD_FAULT && r.State() == jobs::RunnerState::FAULT_LATCHED) ? IpcErrorCode::FAULT_LATCHED : IpcErrorCode::PREFLIGHT_FAILED;
}
IpcErrorCode MapBstepErr(exec::BstepStatus s) noexcept {
    if (s == exec::BstepStatus::MODE_FORBIDDEN || s == exec::BstepStatus::ARC_ACTIVE_FORBIDDEN || s == exec::BstepStatus::WARNING_ACK_REQUIRED) return IpcErrorCode::MODE_FORBIDDEN;
    return (s == exec::BstepStatus::SPEED_LIMIT_EXCEEDED || s == exec::BstepStatus::INVALID_ARGUMENT) ? IpcErrorCode::INVALID_PAYLOAD : IpcErrorCode::NOT_READY;
}
nlohmann::json RecordSummaryJson(const ProgramCatalogRecord& r) {
    return {{"program_id", r.program_id}, {"name", r.name}, {"dialect", r.dialect}, {"saved_revision", r.saved_revision}, {"source_sha256", r.source_sha256}, {"archived", r.archived}, {"deleted", r.deleted}, {"updated_ts_ms", r.updated_ts_ms}};
}
}  // namespace
BurstProgramAndIoIpcModule::BurstProgramAndIoIpcModule(CellSharedContext& ctx) : ctx_(ctx) {}
ProgramCatalogRecord* BurstProgramAndIoIpcModule::FindRecord(const std::string& id) noexcept { for (auto& r : programs_) if (r.program_id == id) return &r; return nullptr; }
bool BurstProgramAndIoIpcModule::EnsureLoaded() noexcept { return disk_loaded_ ? !catalog_corrupt_ : ReloadFromDisk(); }
bool BurstProgramAndIoIpcModule::ReloadFromDisk() noexcept try {
    disk_loaded_ = true; catalog_corrupt_ = false; programs_.clear(); catalog_rev_ = 0;
    const auto pdir = ctx_.ToolsRoot() / "programs", cpath = pdir / "catalog_v1.json";
    std::error_code ec; if (!std::filesystem::exists(cpath, ec)) return !(catalog_corrupt_ = static_cast<bool>(ec));
    std::string raw; if (!CellSharedContext::ReadFileUtf8(cpath, raw)) return !(catalog_corrupt_ = true);
    const auto j = nlohmann::json::parse(raw, nullptr, false);
    if (j.is_discarded() || !j.is_object() || !j["schema_version"].is_string() || j["schema_version"] != "burst-prog-catalog/1.1" || !V11ReqU64(j, "revision", catalog_rev_) || !j.contains("programs") || !j["programs"].is_array()) return !(catalog_corrupt_ = true);
    for (const auto& jp : j["programs"]) {
        ProgramCatalogRecord r{}; uint64_t uts = 0;
        if (!jp.is_object() || !V11ReqStr(jp, "program_id", r.program_id) || !IsSafeIpcId(r.program_id) || !V11ReqStr(jp, "name", r.name) || !V11ReqStr(jp, "dialect", r.dialect) || !V11ReqU64(jp, "saved_revision", r.saved_revision) || !V11ReqStr(jp, "source_sha256", r.source_sha256) || !V11ReqBool(jp, "archived", r.archived) || !V11ReqBool(jp, "deleted", r.deleted) || (jp.contains("updated_ts_ms") && !V11ReqU64(jp, "updated_ts_ms", uts))) return !(catalog_corrupt_ = true);
        r.updated_ts_ms = static_cast<int64_t>(uts);
        if (!r.deleted) {
            std::string praw; bool pdel = false; if (!CellSharedContext::ReadFileUtf8(pdir / (r.program_id + ".prog.json"), praw)) return !(catalog_corrupt_ = true);
            const auto pj = nlohmann::json::parse(praw, nullptr, false);
            if (pj.is_discarded() || !pj.is_object() || !V11OptBool(pj, "deleted", false, pdel) || pdel || !V11OptStr(pj, "src_source", "", r.src_source) || !V11OptStr(pj, "dat_source", "", r.dat_source) || !V11OptStr(pj, "skill_flow_json", "", r.skill_flow_json) || ComputeProgSha(r) != r.source_sha256) return !(catalog_corrupt_ = true);
        }
        programs_.push_back(std::move(r));
    }
    return true;
} catch (...) { programs_.clear(); return !(catalog_corrupt_ = true); }
bool BurstProgramAndIoIpcModule::WriteProgramRecordFile(const ProgramCatalogRecord& rec) noexcept try {
    const auto pdir = ctx_.ToolsRoot() / "programs";
    const nlohmann::json pj = rec.deleted
        ? nlohmann::json{{"schema_version", "burst-prog/1.1"}, {"program_id", rec.program_id}, {"deleted", true}, {"saved_revision", rec.saved_revision}}
        : nlohmann::json{{"schema_version", "burst-prog/1.1"}, {"program_id", rec.program_id}, {"name", rec.name}, {"dialect", rec.dialect},
                         {"src_source", rec.src_source}, {"dat_source", rec.dat_source}, {"skill_flow_json", rec.skill_flow_json},
                         {"saved_revision", rec.saved_revision}, {"source_sha256", rec.source_sha256}, {"archived", rec.archived},
                         {"deleted", false}, {"updated_ts_ms", rec.updated_ts_ms}};
    return CellSharedContext::WriteStagedFile(pdir / (rec.program_id + ".prog.json"), pj.dump(2), ctx_.IoNonceRef());
} catch (...) { return false; }
bool BurstProgramAndIoIpcModule::PersistCatalogAndRecord(const ProgramCatalogRecord* rec) noexcept try {
    if (rec != nullptr && !WriteProgramRecordFile(*rec)) return false;
    const uint64_t next_rev = catalog_rev_ + 1ULL;
    nlohmann::json arr = nlohmann::json::array();
    for (const auto& r : programs_) arr.push_back(RecordSummaryJson(r));
    const nlohmann::json doc{{"schema_version", "burst-prog-catalog/1.1"}, {"revision", next_rev}, {"programs", std::move(arr)}};
    if (!CellSharedContext::WriteStagedFile(ctx_.ToolsRoot() / "programs" / "catalog_v1.json", doc.dump(2), ctx_.IoNonceRef())) return false;
    catalog_rev_ = next_rev;
    return true;
} catch (...) { return false; }
nlohmann::json BurstProgramAndIoIpcModule::ExportBackupSnapshot() {
    (void)EnsureLoaded(); nlohmann::json arr = nlohmann::json::array();
    for (const auto& r : programs_) { auto j = RecordSummaryJson(r); j["src_source"] = r.src_source; j["dat_source"] = r.dat_source; j["skill_flow_json"] = r.skill_flow_json; arr.push_back(std::move(j)); }
    return {{"catalog_rev", catalog_rev_}, {"records", std::move(arr)}};
}
bool BurstProgramAndIoIpcModule::ImportBackupSnapshot(const nlohmann::json& snap) noexcept try {
    uint64_t crev = 0; if (!snap.is_object() || !V11ReqU64(snap, "catalog_rev", crev) || !snap.contains("records") || !snap["records"].is_array()) return false;
    std::vector<ProgramCatalogRecord> next;
    for (const auto& jp : snap["records"]) {
        ProgramCatalogRecord r{}; uint64_t uts = 0;
        if (!jp.is_object() || !V11ReqStr(jp, "program_id", r.program_id) || !IsSafeIpcId(r.program_id) || !V11ReqStr(jp, "name", r.name) || !V11ReqStr(jp, "dialect", r.dialect) || !V11ReqU64(jp, "saved_revision", r.saved_revision) || !V11ReqStr(jp, "source_sha256", r.source_sha256) || !V11ReqBool(jp, "archived", r.archived) || !V11ReqBool(jp, "deleted", r.deleted) || (jp.contains("updated_ts_ms") && !V11ReqU64(jp, "updated_ts_ms", uts)) || !V11OptStr(jp, "src_source", "", r.src_source) || !V11OptStr(jp, "dat_source", "", r.dat_source) || !V11OptStr(jp, "skill_flow_json", "", r.skill_flow_json)) return false;
        r.updated_ts_ms = static_cast<int64_t>(uts); if (!r.deleted && ComputeProgSha(r) != r.source_sha256) return false;
        next.push_back(std::move(r));
    }
    const auto prev_progs = programs_; const uint64_t prev_rev = catalog_rev_;
    for (const auto& r : next) if (!WriteProgramRecordFile(r)) return false;
    programs_ = std::move(next); catalog_rev_ = crev; disk_loaded_ = true; catalog_corrupt_ = false;
    if (!PersistCatalogAndRecord(nullptr)) { programs_ = prev_progs; catalog_rev_ = prev_rev; return false; }
    for (const auto& old_r : prev_progs) {
        if (!old_r.deleted && FindRecord(old_r.program_id) == nullptr) {
            ProgramCatalogRecord tomb = old_r; tomb.deleted = true; ++tomb.saved_revision;
            (void)WriteProgramRecordFile(tomb);
        }
    }
    return true;
} catch (...) { return false; }
bool BurstProgramAndIoIpcModule::CompileFromPayload(const nlohmann::json& p, std::string& out_pid, std::string& out_sha, exec::BurstProgramIr& out_ir, exec::CompileDiagnostic& out_diag) {
    ProgramCatalogRecord tmp{};
    if (p.contains("program_id") && !p.contains("src_source") && !p.contains("skill_flow_json")) {
        if (!V11ReqStr(p, "program_id", out_pid) || !IsSafeIpcId(out_pid)) { out_diag = {exec::CompileStatus::SYNTAX_ERROR, "INVALID_ID", "invalid_program_id", {}}; return false; }
        const auto* rec = FindRecord(out_pid); if (rec == nullptr || rec->deleted) { out_diag = {exec::CompileStatus::EMPTY_INPUT, "NOT_FOUND", "program_not_found", {}}; return false; }
        tmp = *rec;
    } else {
        if (!V11OptStr(p, "program_id", "inline_prog", tmp.program_id) || !IsSafeIpcId(tmp.program_id) || !V11OptStr(p, "dialect", p.contains("skill_flow_json") ? "SKILL_FLOW_JSON" : "KRL_SRC", tmp.dialect) ||
            (tmp.dialect != "KRL_SRC" && tmp.dialect != "SKILL_FLOW_JSON") || !V11OptStr(p, "src_source", "", tmp.src_source) || !V11OptStr(p, "dat_source", "", tmp.dat_source) || !V11OptStr(p, "skill_flow_json", "", tmp.skill_flow_json)) {
            out_diag = {exec::CompileStatus::SYNTAX_ERROR, "INVALID_ARGS", "invalid_compile_args", {}}; return false;
        }
        tmp.source_sha256 = ComputeProgSha(tmp);
    }
    out_pid = tmp.program_id; out_sha = tmp.source_sha256;
    const auto st = (tmp.dialect == "SKILL_FLOW_JSON") ? exec::CompileSkillFlowToBurstIr(tmp.skill_flow_json, out_ir, &out_diag) : exec::CompileKrlToBurstIr({tmp.program_id, tmp.name.empty() ? "MAIN" : tmp.name, tmp.dat_source, tmp.src_source, 0u}, out_ir, &out_diag);
    if (st != exec::CompileStatus::OK) return false;
    if (auto* nw = ctx_.NabotWeldMod(); nw != nullptr) {
        bool in_seam = false; std::string active_rid;
        for (auto& blk : out_ir.blocks) {
            if (blk.kind == exec::IrBlockKind::WELD_BARRIER) {
                in_seam = (blk.weld.op == exec::WeldBarrierOpKind::ARC_START);
                active_rid = in_seam ? blk.weld.recipe_id : "";
            } else if (blk.kind == exec::IrBlockKind::MOTION_BURST && in_seam) {
                for (auto& seg : blk.motion_segments) {
                    if (seg.kind == exec::MotionPrimitiveKind::ARC_SWITCH) { active_rid = seg.recipe_id; continue; }
                    welding::WeaveConfig dw{};
                    if (!seg.has_weave && nw->ResolveWeaveForRecipe(active_rid, dw) && dw.pattern != welding::WeavePattern::NONE) {
                        seg.has_weave = true; seg.weave = dw;
                    }
                }
            }
        }
    }
    return true;
}
bool BurstProgramAndIoIpcModule::TryInterceptPre(const IpcEnvelope& req, const std::string& active_model_id, int64_t ts_ms, IpcEnvelope& out_resp, IpcErrorCode& out_err) {
    const auto& p = req.payload; const auto& cid = req.correlation_id;
    auto fail = [&](IpcErrorCode c, const std::string& d) { out_err = c; out_resp = {kIpcSchemaV10, "ERROR", cid, ts_ms, {{"ok", false}, {"error_code", ToString(c)}, {"detail", d}}}; return true; };
    auto ok_env = [&](const char* tp, nlohmann::json body) { out_err = IpcErrorCode::NONE; body["ok"] = true; out_resp = {kIpcSchemaV10, tp, cid, ts_ms, std::move(body)}; return true; };
    try {
    auto& orch = ctx_.Orchestrator(); const auto sn = orch.Snapshot(); const auto* pos = ctx_.Positioner();
    const bool running = sn.state == exec::OrchestratorState::RUNNING_BURST || sn.state == exec::OrchestratorState::WAITING_IO || sn.state == exec::OrchestratorState::ISR_BRAKING || sn.state == exec::OrchestratorState::ISR_ACTIVE || bstep_hold_armed_;
    const bool burst_owned = (sn.state != exec::OrchestratorState::IDLE || bstep_hold_armed_) && ctx_.jobs.State() == jobs::JobState::EMPTY && (pos == nullptr || !pos->HasArmedRtcpJob());
    const bool switches_away = req.type == "SELECT_ROBOT_MODEL" || req.type == "LOAD_JOB" || req.type == "IMPORT_WELD_JOB" || req.type == "PLAN_CONTINUOUS_WELD_JOB" || req.type == "PLAN_RTCP_WELD_JOB" || req.type == "OPTIMIZE_RTCP_WELD_JOB" || req.type == "PLAN_MULTISEAM_WELD_JOB" || req.type == "PLAN_SPLINE_MULTIPASS_WELD_JOB" || req.type == "EXECUTE_TYPED_SKILL";
    const bool cell_cfg_mut = req.type == "START_POSITIONER_CALIB" || req.type == "RECORD_POSITIONER_POINT" || req.type == "FINISH_POSITIONER_CALIB" || req.type == "CALIBRATE_EXTERNAL_ROOT_4PIN" || req.type == "CONFIGURE_WORKSPACE_ZONES" || req.type == "CONFIGURE_TOOL_PAYLOAD";
    auto is_aut_ext_start = [&]() {
        bool usaf = true, me = true, doff = true, ext_st = false;
        return req.type == "STEP_AUT_EXT_PLC_IO" && V11OptBool(p, "user_saf_closed", true, usaf) &&
               V11OptBool(p, "move_enable", true, me) && V11OptBool(p, "drives_off_n", true, doff) &&
               V11OptBool(p, "ext_start", false, ext_st) && usaf && me && doff && ext_st;
    };
    if (running) {
        if (req.type == "JOG_STOP") {
            bstep_hold_armed_ = false; orch.ReleaseBackwardHold();
            if (sn.state != exec::OrchestratorState::PAUSED && sn.state != exec::OrchestratorState::READY && sn.state != exec::OrchestratorState::COMPLETED) (void)orch.StopAndResetJob();
            return ok_env("JOG_STOP_ACK", {{"runner_state", jobs::ToString(ctx_.runner.State())}, {"orchestrator_state", exec::ToString(orch.Snapshot().state)}});
        }
        if (req.type == "JOG_KEEPALIVE") {
            bool held = true; if (!V11OptBool(p, "deadman_held", true, held)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_deadman_held");
            if (!jobs::IsManualMode(ctx_.runner.Mode())) return fail(IpcErrorCode::MODE_FORBIDDEN, "not_manual_mode");
            if (!held) {
                if (!ctx_.runner.IsConfigured() || ctx_.runner.State() == jobs::RunnerState::FAULT_LATCHED) return fail(ctx_.runner.IsConfigured() ? IpcErrorCode::FAULT_LATCHED : IpcErrorCode::NOT_READY, ctx_.runner.IsConfigured() ? "FAULT_LATCHED" : "UNCONFIGURED");
                if (ctx_.runner.Mode() == jobs::OperationMode::MANUAL_T2) ctx_.runner.SetDeadmanHeld(false);
                bstep_hold_armed_ = false; orch.ReleaseBackwardHold();
                if (sn.state != exec::OrchestratorState::PAUSED && sn.state != exec::OrchestratorState::READY && sn.state != exec::OrchestratorState::COMPLETED) (void)orch.StopAndResetJob();
                return ok_env("JOG_KEEPALIVE_ACK", {{"deadman_held", false}});
            }
            return false;
        }
        std::string sact; const bool bad_sub = req.type == "CONFIGURE_SUBMIT_TASK" || req.type == "CONFIGURE_AUT_EXT_CELL" || (req.type == "CONTROL_SUBMIT_STATE" && V11OptStr(p, "action", "", sact) && (sact == "deselect" || sact == "clear_error"));
        if (req.type == "STEP_AUT_EXT_PLC_IO") return is_aut_ext_start() ? fail(IpcErrorCode::BUSY, "burst_program_active") : false;
        if (switches_away || bad_sub || cell_cfg_mut || req.type == "JOG_JOINT" || req.type == "JOG_CARTESIAN" || req.type == "JOG_RTCP_COORDINATED" || req.type == "SET_POSITIONER_ANGLE" || req.type == "SET_OPERATION_MODE" || req.type == "SELECT_ACTIVE_TOOL" || req.type == "UPSERT_TOOL" || req.type == "START_HOMING") return fail(IpcErrorCode::BUSY, "burst_program_active");
    } else if ((sn.state == exec::OrchestratorState::PAUSED || sn.paused_in_seam || sn.postflow_gas_active) &&
               (is_aut_ext_start() || cell_cfg_mut || req.type == "CONFIGURE_SUBMIT_TASK" || req.type == "CONFIGURE_AUT_EXT_CELL" || req.type == "SELECT_ACTIVE_TOOL" || req.type == "UPSERT_TOOL")) {
        return fail(IpcErrorCode::BUSY, "burst_program_paused");
    } else if (switches_away && sn.state != exec::OrchestratorState::IDLE) {
        bstep_hold_armed_ = false; manual_off_path_bco_needed_ = false; (void)orch.StopAndResetJob(); return false;
    }
    if (req.type == "ACK_BACKWARD_WARNING" && (burst_owned || orch.BstepRing().Size() > 0u) && (pos == nullptr || !pos->IsSplineMultipassArmed())) {
        if (ctx_.HasAnyPendingGate(this)) return fail(IpcErrorCode::PREFLIGHT_FAILED, "proposal_pending_operator_review");
        bool ok_c = false; if (!V11ReqBool(p, "operator_confirmed", ok_c) || !ok_c) return fail(IpcErrorCode::INVALID_PAYLOAD, "operator_confirmation_required");
        if (!jobs::AllowsBstep(ctx_.runner.Mode())) return fail(IpcErrorCode::MODE_FORBIDDEN, "command_requires_manual_t1");
        orch.BstepRing().AcknowledgeBackwardWarning(true);
        return ok_env("BACKWARD_WARNING_ACKED", {{"job_id", sn.program_id}, {"backward_warning_acked", true}, {"bstep_arrow_state", exec::ToString(orch.BstepRing().Snapshot().arrow_state)}});
    }
    if (req.type == "PREPARE_SEAM_OVERLAP_RESTART" && sn.paused_in_seam && (pos == nullptr || !pos->IsSplineMultipassArmed())) {
        if (!jobs::AllowsProgramPreflight(ctx_.runner.Mode())) return fail(IpcErrorCode::MODE_FORBIDDEN, "unsupported_mode");
        if (!sn.weld_interrupt_acked) return fail(IpcErrorCode::MODE_FORBIDDEN, "WELD_INTERRUPT_ACK_REQUIRED");
        orch.AcknowledgeWeldInterrupt(true); return ok_env("SEAM_OVERLAP_RESTART_PREPARED", {{"job_id", sn.program_id}, {"seam_overlap_restart_ready", true}});
    }
    if (!burst_owned) return false;
    if (req.type == "START_JOB") {
        bool dry_run = false; if (!V11OptBool(p, "allow_t1_dry_run", false, dry_run)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_allow_t1_dry_run");
        if (ctx_.HasAnyPendingGate(this)) return fail(IpcErrorCode::PREFLIGHT_FAILED, "proposal_pending_operator_review");
        if (manual_off_path_bco_needed_) return fail(IpcErrorCode::MODE_FORBIDDEN, "BCO_REQUIRED");
        const auto md = ctx_.runner.Mode(); const bool prev_dry = orch.Snapshot().dry_run, eff_dry = prev_dry || dry_run;
        if (md == jobs::OperationMode::MANUAL_T2 && !eff_dry) return fail(IpcErrorCode::MODE_FORBIDDEN, "t2_requires_dry_run");
        if (md == jobs::OperationMode::MANUAL_T1 && loaded_has_weld_ && !eff_dry) return fail(IpcErrorCode::MODE_FORBIDDEN, "live_weld_forbidden_in_t1");
        IpcErrorCode ge = IpcErrorCode::NONE; std::string gd;
        if (ctx_.Wave7() != nullptr && !ctx_.Wave7()->PreflightRtcpJobGate(active_model_id, jobs::IsManualMode(md), ge, gd)) return fail(ge, gd);
        ctx_.SyncOrchestratorContext(active_model_id);
        if (dry_run) orch.SetDryRun(true);
        if (const auto st = orch.StartProgram(); st != exec::OrchestratorStatus::OK) {
            if (dry_run && !prev_dry) orch.SetDryRun(false);
            return fail(MapOrchErr(st, ctx_.runner), st == exec::OrchestratorStatus::PREFLIGHT_REJECTED ? (orch.LastPreflight().diagnostic_code + ":" + orch.LastPreflight().detail) : exec::ToString(st));
        }
        manual_off_path_bco_needed_ = false;
        return ok_env("JOB_STARTED", {{"job_id", orch.Snapshot().program_id}, {"orchestrator_state", exec::ToString(orch.Snapshot().state)}});
    }
    if (req.type == "PAUSE_JOB") {
        if (const auto st = orch.IpcPauseJob(); st != exec::OrchestratorStatus::OK) return fail(MapOrchErr(st, ctx_.runner), exec::ToString(st));
        const auto nsn = orch.Snapshot(); return ok_env("JOB_PAUSED", {{"job_id", nsn.program_id}, {"job_state", nsn.state == exec::OrchestratorState::PAUSED ? "PAUSED" : "PAUSING"}, {"orchestrator_state", exec::ToString(nsn.state)}});
    }
    if (req.type == "RESUME_JOB") {
        if (ctx_.HasAnyPendingGate(this)) return fail(IpcErrorCode::PREFLIGHT_FAILED, "proposal_pending_operator_review");
        if (manual_off_path_bco_needed_) return fail(IpcErrorCode::MODE_FORBIDDEN, "BCO_REQUIRED");
        IpcErrorCode ge = IpcErrorCode::NONE; std::string gd;
        if (ctx_.Wave7() != nullptr && !ctx_.Wave7()->PreflightRtcpJobGate(active_model_id, jobs::IsManualMode(ctx_.runner.Mode()), ge, gd)) return fail(ge, gd);
        ctx_.SyncOrchestratorContext(active_model_id);
        if (const auto st = orch.IpcResumeJob(); st != exec::OrchestratorStatus::OK) return fail(MapOrchErr(st, ctx_.runner), exec::ToString(st));
        manual_off_path_bco_needed_ = false;
        return ok_env("JOB_RESUMED", {{"job_id", orch.Snapshot().program_id}, {"job_state", "RUNNING"}, {"orchestrator_state", exec::ToString(orch.Snapshot().state)}});
    }
    if (req.type == "STOP_JOB") { const std::string pid = sn.program_id; bstep_hold_armed_ = manual_off_path_bco_needed_ = false; orch.ReleaseBackwardHold(); (void)orch.StopAndResetJob(); return ok_env("JOB_STOPPED", {{"job_id", pid}, {"job_state", "STOPPED"}}); }
    return false;
    } catch (...) { return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_payload_type"); }
}
bool BurstProgramAndIoIpcModule::TryInterceptCommand(const IpcEnvelope& req, const std::string& active_model_id, int64_t ts_ms, IpcEnvelope& out_resp, IpcErrorCode& out_err) {
    const auto& t = req.type; const auto& p = req.payload; const auto& cid = req.correlation_id;
    const bool is_b1 = t == "PROGRAM_CATALOG_LIST" || t == "PROGRAM_CATALOG_CREATE" || t == "PROGRAM_CATALOG_DUPLICATE" || t == "PROGRAM_CATALOG_RENAME" || t == "PROGRAM_CATALOG_DELETE" || t == "PROGRAM_CATALOG_ARCHIVE" || t == "PROGRAM_SOURCE_GET" || t == "PROGRAM_SOURCE_SAVE" || t == "COMPILE_BURST_PROGRAM";
    const bool is_b2 = t == "SELECT_PROGRAM_BCO" || t == "BLOCK_SELECT_LINE" || t == "STEP_MODE_SET" || t == "STEP_BACKWARD_HOLD_LEASE" || t == "GET_BACKWARD_TRACE_STATE";
    if (!is_b1 && !is_b2) return false;
    auto fail = [&](IpcErrorCode c, const std::string& d) { out_err = c; out_resp = {kIpcSchemaV10, "ERROR", cid, ts_ms, {{"ok", false}, {"error_code", ToString(c)}, {"detail", d}}}; return true; };
    auto ok_env = [&](const char* tp, nlohmann::json body) { out_err = IpcErrorCode::NONE; body["ok"] = true; out_resp = {kIpcSchemaV10, tp, cid, ts_ms, std::move(body)}; return true; };
    try {
    if ((is_b1 || t == "SELECT_PROGRAM_BCO") && !EnsureLoaded()) return fail(IpcErrorCode::IO_ERROR, "corrupt_program_catalog");
    auto& orch = ctx_.Orchestrator(); const auto sn = orch.Snapshot();
    const bool burst_moving = sn.state == exec::OrchestratorState::RUNNING_BURST || sn.state == exec::OrchestratorState::WAITING_IO || sn.state == exec::OrchestratorState::ISR_BRAKING || sn.state == exec::OrchestratorState::ISR_ACTIVE || bstep_hold_armed_;
    if (t == "PROGRAM_CATALOG_LIST") {
        bool inc_del = false, inc_arch = true; if (!V11OptBool(p, "include_deleted", false, inc_del) || !V11OptBool(p, "include_archived", true, inc_arch)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_list_args");
        nlohmann::json arr = nlohmann::json::array(); for (const auto& r : programs_) if ((inc_del || !r.deleted) && (inc_arch || !r.archived)) arr.push_back(RecordSummaryJson(r));
        return ok_env("PROGRAM_CATALOG", {{"revision", catalog_rev_}, {"programs", std::move(arr)}});
    }
    if (t == "PROGRAM_CATALOG_CREATE") {
        ProgramCatalogRecord r{};
        if (!V11ReqStr(p, "program_id", r.program_id) || !IsSafeIpcId(r.program_id) || !V11OptStr(p, "name", r.program_id, r.name) || !IsSafeTitle(r.name) || !V11OptStr(p, "dialect", "KRL_SRC", r.dialect) || (r.dialect != "KRL_SRC" && r.dialect != "SKILL_FLOW_JSON") || !V11OptStr(p, "src_source", "DEF MAIN()\nEND\n", r.src_source) || !V11OptStr(p, "dat_source", "", r.dat_source) || !V11OptStr(p, "skill_flow_json", "", r.skill_flow_json)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_create_args");
        auto* ex = FindRecord(r.program_id); if (ex != nullptr && !ex->deleted) return fail(IpcErrorCode::INVALID_PAYLOAD, "program_already_exists");
        const auto prev_progs = programs_;
        r.saved_revision = (ex != nullptr) ? (ex->saved_revision + 1ULL) : 1ULL; r.updated_ts_ms = ts_ms; r.source_sha256 = ComputeProgSha(r);
        if (ex != nullptr) *ex = r; else programs_.push_back(r);
        if (!PersistCatalogAndRecord(FindRecord(r.program_id))) { programs_ = prev_progs; return fail(IpcErrorCode::IO_ERROR, "program_persist_failed"); }
        return ok_env("PROGRAM_CREATED", RecordSummaryJson(*FindRecord(r.program_id)));
    }
    if (t == "PROGRAM_CATALOG_DUPLICATE") {
        std::string sid, tid, tname; if (!V11ReqStr(p, "source_program_id", sid) || !IsSafeIpcId(sid) || !V11ReqStr(p, "target_program_id", tid) || !IsSafeIpcId(tid) || !V11OptStr(p, "target_name", tid, tname) || !IsSafeTitle(tname)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_duplicate_args");
        const auto* src = FindRecord(sid); auto* dst = FindRecord(tid);
        if (src == nullptr || src->deleted || (dst != nullptr && !dst->deleted)) return fail(IpcErrorCode::INVALID_PAYLOAD, (src == nullptr || src->deleted) ? "source_program_not_found" : "target_program_exists");
        const auto prev_progs = programs_;
        ProgramCatalogRecord cp = *src; cp.program_id = tid; cp.name = tname; cp.archived = false; cp.deleted = false; cp.updated_ts_ms = ts_ms; cp.saved_revision = (dst != nullptr) ? (dst->saved_revision + 1ULL) : 1ULL; cp.source_sha256 = ComputeProgSha(cp);
        if (dst != nullptr) *dst = cp; else programs_.push_back(cp);
        if (!PersistCatalogAndRecord(FindRecord(tid))) { programs_ = prev_progs; return fail(IpcErrorCode::IO_ERROR, "program_persist_failed"); }
        return ok_env("PROGRAM_DUPLICATED", RecordSummaryJson(*FindRecord(tid)));
    }
    if (t == "PROGRAM_CATALOG_RENAME") {
        std::string pid, npid, nname; if (!V11ReqStr(p, "program_id", pid) || !IsSafeIpcId(pid)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_program_id");
        auto* rec = FindRecord(pid); if (rec == nullptr || rec->deleted) return fail(IpcErrorCode::INVALID_PAYLOAD, "program_not_found");
        if (burst_moving && sn.program_id == pid) return fail(IpcErrorCode::BUSY, "cannot_rename_running_program");
        if (!V11OptStr(p, "new_program_id", pid, npid) || !IsSafeIpcId(npid) || !V11OptStr(p, "new_name", npid, nname) || !IsSafeTitle(nname)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_rename_args");
        const auto prev_progs = programs_;
        if (npid == pid) {
            rec->name = nname; ++rec->saved_revision; rec->updated_ts_ms = ts_ms;
            if (!PersistCatalogAndRecord(rec)) { programs_ = prev_progs; return fail(IpcErrorCode::IO_ERROR, "program_persist_failed"); }
        } else {
            auto* dst = FindRecord(npid); if (dst != nullptr && !dst->deleted) return fail(IpcErrorCode::INVALID_PAYLOAD, "target_program_exists");
            ProgramCatalogRecord moved = *rec; moved.program_id = npid; moved.name = nname; moved.updated_ts_ms = ts_ms; moved.saved_revision = (dst != nullptr) ? (dst->saved_revision + 1ULL) : 1ULL;
            if (!WriteProgramRecordFile(moved)) return fail(IpcErrorCode::IO_ERROR, "program_persist_failed");
            rec->deleted = true; ++rec->saved_revision; rec->updated_ts_ms = ts_ms;
            const ProgramCatalogRecord tomb = *rec;
            if (dst != nullptr) *dst = moved; else programs_.push_back(moved);
            if (!PersistCatalogAndRecord(nullptr)) { programs_ = prev_progs; return fail(IpcErrorCode::IO_ERROR, "program_persist_failed"); }
            (void)WriteProgramRecordFile(tomb);
            if (sn.program_id == pid) orch.ResetProgram();
        }
        orch.NotifyContextSilentClear(exec::SilentClearReason::PROGRAM_EDIT); return ok_env("PROGRAM_RENAMED", RecordSummaryJson(*FindRecord(npid)));
    }
    if (t == "PROGRAM_CATALOG_DELETE") {
        std::string pid; if (!V11ReqStr(p, "program_id", pid) || !IsSafeIpcId(pid)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_program_id");
        auto* rec = FindRecord(pid); if (rec == nullptr || rec->deleted) return fail(IpcErrorCode::INVALID_PAYLOAD, "program_not_found");
        if (burst_moving && sn.program_id == pid) return fail(IpcErrorCode::BUSY, "cannot_delete_running_program");
        if (p.contains("expected_revision")) { uint64_t er = 0; if (!V11ReqU64(p, "expected_revision", er)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_expected_revision"); if (er != rec->saved_revision) return fail(IpcErrorCode::PREFLIGHT_STALE, "cas_revision_mismatch"); }
        const ProgramCatalogRecord prev = *rec;
        rec->deleted = true; ++rec->saved_revision; rec->updated_ts_ms = ts_ms;
        if (!PersistCatalogAndRecord(rec)) { *rec = prev; return fail(IpcErrorCode::IO_ERROR, "program_tombstone_failed"); }
        if (sn.program_id == pid) orch.ResetProgram(); orch.NotifyContextSilentClear(exec::SilentClearReason::PROGRAM_EDIT);
        return ok_env("PROGRAM_DELETED", {{"program_id", pid}, {"deleted", true}, {"saved_revision", rec->saved_revision}});
    }
    if (t == "PROGRAM_CATALOG_ARCHIVE") {
        std::string pid; bool arch = true; if (!V11ReqStr(p, "program_id", pid) || !IsSafeIpcId(pid) || !V11OptBool(p, "archived", true, arch)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_archive_args");
        auto* rec = FindRecord(pid); if (rec == nullptr || rec->deleted) return fail(IpcErrorCode::INVALID_PAYLOAD, "program_not_found");
        const ProgramCatalogRecord prev = *rec;
        rec->archived = arch; ++rec->saved_revision; rec->updated_ts_ms = ts_ms;
        const std::string abody = nlohmann::json{{"program_id", rec->program_id}, {"saved_revision", rec->saved_revision}, {"source_sha256", rec->source_sha256}, {"src_source", rec->src_source}, {"dat_source", rec->dat_source}, {"skill_flow_json", rec->skill_flow_json}}.dump(2);
        const std::string asha = planning::ComputeSha256Hex(abody.data(), abody.size());
        if (!CellSharedContext::WriteStagedFile(ctx_.ToolsRoot() / "programs" / "archive" / (pid + "_rev" + std::to_string(rec->saved_revision) + ".json"), abody, ctx_.IoNonceRef()) || !PersistCatalogAndRecord(rec)) {
            *rec = prev; return fail(IpcErrorCode::IO_ERROR, "program_archive_failed");
        }
        auto out = RecordSummaryJson(*rec); out["archive_sha256"] = asha; return ok_env("PROGRAM_ARCHIVED", std::move(out));
    }
    if (t == "PROGRAM_SOURCE_GET") {
        std::string pid; if (!V11ReqStr(p, "program_id", pid) || !IsSafeIpcId(pid)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_program_id");
        const auto* rec = FindRecord(pid); if (rec == nullptr || rec->deleted) return fail(IpcErrorCode::INVALID_PAYLOAD, "program_not_found");
        auto out = RecordSummaryJson(*rec); out["src_source"] = rec->src_source; out["dat_source"] = rec->dat_source; out["skill_flow_json"] = rec->skill_flow_json; return ok_env("PROGRAM_SOURCE", std::move(out));
    }
    if (t == "PROGRAM_SOURCE_SAVE") {
        std::string pid; uint64_t exp_rev = 0; if (!V11ReqStr(p, "program_id", pid) || !IsSafeIpcId(pid) || !V11ReqU64(p, "expected_revision", exp_rev)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_save_args");
        auto* rec = FindRecord(pid); if (rec == nullptr || rec->deleted) return fail(IpcErrorCode::INVALID_PAYLOAD, "program_not_found");
        if (burst_moving && sn.program_id == pid) return fail(IpcErrorCode::BUSY, "cannot_edit_running_program");
        if (exp_rev != rec->saved_revision) return fail(IpcErrorCode::PREFLIGHT_STALE, "cas_revision_mismatch");
        ProgramCatalogRecord next = *rec;
        if (!V11OptStr(p, "src_source", rec->src_source, next.src_source) || !V11OptStr(p, "dat_source", rec->dat_source, next.dat_source) || !V11OptStr(p, "skill_flow_json", rec->skill_flow_json, next.skill_flow_json)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_source_fields");
        next.source_sha256 = ComputeProgSha(next);
        if (p.contains("expected_sha256")) { std::string esha; if (!V11ReqStr(p, "expected_sha256", esha) || esha != next.source_sha256) return fail(IpcErrorCode::INVALID_PAYLOAD, "source_sha256_mismatch"); }
        next.saved_revision = rec->saved_revision + 1ULL; next.updated_ts_ms = ts_ms; ProgramCatalogRecord prev = *rec; *rec = std::move(next);
        if (!PersistCatalogAndRecord(rec)) { *rec = std::move(prev); return fail(IpcErrorCode::IO_ERROR, "program_save_failed"); }
        if (sn.program_id == pid) orch.ResetProgram(); orch.NotifyContextSilentClear(exec::SilentClearReason::PROGRAM_EDIT); return ok_env("PROGRAM_SOURCE_SAVED", RecordSummaryJson(*rec));
    }
    if (t == "COMPILE_BURST_PROGRAM") {
        bool load_orch = false, bco = false; if (!V11OptBool(p, "load_into_orchestrator", false, load_orch) || !V11OptBool(p, "bco_confirmed", false, bco)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_compile_flags");
        std::string pid, sha; exec::BurstProgramIr ir{}; exec::CompileDiagnostic diag{};
        if (!CompileFromPayload(p, pid, sha, ir, diag)) return fail((diag.code == "INVALID_ID" || diag.code == "INVALID_ARGS" || diag.code == "NOT_FOUND") ? IpcErrorCode::INVALID_PAYLOAD : IpcErrorCode::PREFLIGHT_FAILED, diag.code + ":" + std::to_string(diag.span.line_no) + ":" + diag.message);
        if (load_orch) {
            if (!ctx_.runner.IsConfigured() || active_model_id.empty() || !ctx_.runner.IsHomed()) return fail(IpcErrorCode::NOT_READY, !ctx_.runner.IsConfigured() ? "unconfigured" : "homing_required");
            if (ctx_.runner.State() == jobs::RunnerState::FAULT_LATCHED) return fail(IpcErrorCode::FAULT_LATCHED, "FAULT_LATCHED");
            if (burst_moving || V11ActiveJob(ctx_.jobs.State()) || ctx_.runner.State() != jobs::RunnerState::IDLE || (ctx_.Positioner() && ctx_.Positioner()->IsRtcpJobActive())) return fail(IpcErrorCode::BUSY, "motion_or_job_active");
            if (bco && ctx_.runner.Mode() != jobs::OperationMode::MANUAL_T1) return fail(IpcErrorCode::MODE_FORBIDDEN, "bco_confirmation_requires_manual_t1");
            ctx_.ResetAllProposalsAndRtcp(ts_ms); if (ctx_.weld != nullptr && ctx_.weld->HasImportedWeldJob()) (void)ctx_.weld->OnPostCommandAccepted("LOAD_JOB", nlohmann::json::object(), ts_ms);
            if (ctx_.jobs.State() != jobs::JobState::EMPTY) (void)ctx_.jobs.LoadAndPreflightJob({}, "burst_compile_load");
            ctx_.SyncOrchestratorContext(active_model_id); loaded_has_weld_ = HasWeldBarrier(ir);
            if (const auto ls = orch.LoadAndSelectProgram(ir, bco); ls != exec::OrchestratorStatus::OK) return fail(MapOrchErr(ls, ctx_.runner), exec::ToString(ls));
            if (bco) manual_off_path_bco_needed_ = false;
        }
        return ok_env("BURST_PROGRAM_COMPILED", {{"program_id", pid}, {"schema_version", ir.schema_version}, {"block_count", ir.blocks.size()}, {"isr_count", ir.isr_subroutines.size()}, {"source_sha256", sha}, {"loaded", load_orch}});
    }
    if (t == "GET_BACKWARD_TRACE_STATE") {
        const auto bs = orch.BstepRing().Snapshot(ctx_.runner.IsConfigured() ? ctx_.runner.CurrentTimeNs() : 0ULL);
        return ok_env("BACKWARD_TRACE_STATE", {{"bstep_arrow_state", exec::ToString(bs.arrow_state)}, {"milestone_count", bs.milestone_count}, {"cursor_offset", bs.cursor_offset}, {"clear_count", bs.clear_count}, {"last_clear_reason", exec::ToString(bs.last_clear_reason)}, {"warning_acknowledged", bs.warning_acknowledged}, {"lease_active", bs.lease_active}, {"bco_required_for_forward", bs.bco_required_for_forward || manual_off_path_bco_needed_}, {"step_mode", exec::ToString(sn.step_mode)}, {"active_span", CellSharedContext::SpanToJson(sn.active_span)}});
    }
    if (!ctx_.runner.IsConfigured() || active_model_id.empty()) return fail(IpcErrorCode::NOT_READY, "unconfigured");
    if (ctx_.runner.State() == jobs::RunnerState::FAULT_LATCHED) return fail(IpcErrorCode::FAULT_LATCHED, "FAULT_LATCHED");
    if (!ctx_.runner.IsHomed()) return fail(IpcErrorCode::NOT_READY, "homing_required");
    if (t == "SELECT_PROGRAM_BCO") {
        bool bco = false, confirm_only = false; if (!V11OptBool(p, "bco_confirmed", false, bco) || !V11OptBool(p, "bco_confirm_only", false, confirm_only)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_bco_args");
        if (burst_moving || V11ActiveJob(ctx_.jobs.State()) || ctx_.runner.State() != jobs::RunnerState::IDLE || (ctx_.Positioner() && ctx_.Positioner()->IsRtcpJobActive())) return fail(IpcErrorCode::BUSY, "motion_or_job_active");
        if ((bco || confirm_only) && ctx_.runner.Mode() != jobs::OperationMode::MANUAL_T1) return fail(IpcErrorCode::MODE_FORBIDDEN, "bco_confirmation_requires_manual_t1");
        if (confirm_only) { if (const auto cs = orch.ConfirmBco(); cs != exec::OrchestratorStatus::OK) return fail(MapOrchErr(cs, ctx_.runner), exec::ToString(cs)); }
        else {
            std::string pid, sha; exec::BurstProgramIr ir{}; exec::CompileDiagnostic diag{};
            if (!CompileFromPayload(p, pid, sha, ir, diag)) return fail((diag.code == "INVALID_ID" || diag.code == "INVALID_ARGS" || diag.code == "NOT_FOUND") ? IpcErrorCode::INVALID_PAYLOAD : IpcErrorCode::PREFLIGHT_FAILED, diag.code + ":" + std::to_string(diag.span.line_no) + ":" + diag.message);
            ctx_.ResetAllProposalsAndRtcp(ts_ms); if (ctx_.weld != nullptr && ctx_.weld->HasImportedWeldJob()) (void)ctx_.weld->OnPostCommandAccepted("LOAD_JOB", nlohmann::json::object(), ts_ms);
            if (ctx_.jobs.State() != jobs::JobState::EMPTY) (void)ctx_.jobs.LoadAndPreflightJob({}, "burst_select");
            ctx_.SyncOrchestratorContext(active_model_id); loaded_has_weld_ = HasWeldBarrier(ir);
            if (const auto ls = orch.LoadAndSelectProgram(std::move(ir), bco); ls != exec::OrchestratorStatus::OK) return fail(MapOrchErr(ls, ctx_.runner), exec::ToString(ls));
        }
        if (bco || confirm_only) manual_off_path_bco_needed_ = false;
        const auto nsn = orch.Snapshot(); return ok_env("PROGRAM_BCO_SELECTED", {{"program_id", nsn.program_id}, {"bco_complete", nsn.bco_complete}, {"orchestrator_state", exec::ToString(nsn.state)}, {"active_span", CellSharedContext::SpanToJson(nsn.active_span)}});
    }
    if (t == "BLOCK_SELECT_LINE") {
        if (ctx_.runner.Mode() != jobs::OperationMode::MANUAL_T1) return fail(IpcErrorCode::MODE_FORBIDDEN, "block_select_requires_manual_t1");
        if (burst_moving || ctx_.runner.State() != jobs::RunnerState::IDLE) return fail(IpcErrorCode::BUSY, "motion_or_burst_active");
        uint64_t mid = 0, ln = 0; bool bco = false;
        if ((p.contains("module_id") && (!V11ReqU64(p, "module_id", mid) || mid > 1024ULL)) || !V11ReqU64(p, "line_no", ln) || ln == 0ULL || ln > 1000000ULL || !V11OptBool(p, "bco_confirmed", false, bco)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_block_select_args");
        if (const auto bs = orch.BlockSelectLine(static_cast<uint32_t>(mid), static_cast<uint32_t>(ln), bco); bs != exec::OrchestratorStatus::OK) return fail(MapOrchErr(bs, ctx_.runner), exec::ToString(bs));
        if (bco) manual_off_path_bco_needed_ = false;
        const auto nsn = orch.Snapshot(); return ok_env("BLOCK_LINE_SELECTED", {{"program_id", nsn.program_id}, {"pc", nsn.pc}, {"bco_complete", nsn.bco_complete}, {"orchestrator_state", exec::ToString(nsn.state)}, {"active_span", CellSharedContext::SpanToJson(nsn.active_span)}});
    }
    if (t == "STEP_MODE_SET") {
        std::string ms; exec::StepExecMode sm{}; if (!V11ReqStr(p, "step_mode", ms) || !ParseStepModeStr(ms, sm)) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_step_mode");
        if (const auto st = orch.SetStepMode(sm); st != exec::OrchestratorStatus::OK) return fail(MapOrchErr(st, ctx_.runner), exec::ToString(st));
        return ok_env("STEP_MODE_UPDATED", {{"step_mode", exec::ToString(orch.Snapshot().step_mode)}});
    }
    uint64_t lease_ms = 200ULL; double spd = 50.0;
    if ((p.contains("lease_ms") && !V11ReqU64(p, "lease_ms", lease_ms)) || lease_ms == 0ULL || lease_ms > 250ULL || !V11OptFin(p, "speed_mm_s", 50.0, spd) || spd <= 0.0 || spd > exec::kMaxBstepT1SpeedMmS) return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_bstep_lease_or_speed");
    orch.BstepRing().NotifyOperationMode(ctx_.runner.Mode());
    if (!jobs::AllowsBstep(ctx_.runner.Mode())) return fail(IpcErrorCode::MODE_FORBIDDEN, "bstep_requires_manual_t1");
    if (ctx_.HasAnyPendingGate(this)) return fail(IpcErrorCode::PREFLIGHT_FAILED, "proposal_pending_operator_review");
    if (manual_off_path_bco_needed_) return fail(IpcErrorCode::MODE_FORBIDDEN, "BCO_REQUIRED");
    if (sn.state == exec::OrchestratorState::RUNNING_BURST || sn.state == exec::OrchestratorState::WAITING_IO || sn.state == exec::OrchestratorState::ISR_BRAKING || sn.state == exec::OrchestratorState::ISR_ACTIVE || sn.state == exec::OrchestratorState::FAULTED)
        return fail(sn.state == exec::OrchestratorState::FAULTED ? IpcErrorCode::NOT_READY : IpcErrorCode::BUSY, "burst_state_forbids_bstep");
    IpcErrorCode ge = IpcErrorCode::NONE; std::string gd;
    if (ctx_.Wave7() != nullptr && !ctx_.Wave7()->PreflightRtcpJobGate(active_model_id, true, ge, gd)) return fail(ge, gd);
    ctx_.SyncOrchestratorContext(active_model_id);
    const auto bst = orch.StepBackwardHoldLease(lease_ms * 1000000ULL, spd);
    if (bst != exec::BstepStatus::OK && bst != exec::BstepStatus::AT_TRACE_START) return fail(MapBstepErr(bst), exec::ToString(bst));
    if (bst == exec::BstepStatus::OK) bstep_hold_armed_ = true; else { bstep_hold_armed_ = false; orch.ReleaseBackwardHold(); }
    const auto bsn = orch.BstepRing().Snapshot(ctx_.runner.CurrentTimeNs());
    return ok_env("BACKWARD_HOLD_LEASED", {{"at_trace_start", bst == exec::BstepStatus::AT_TRACE_START}, {"bstep_arrow_state", exec::ToString(bsn.arrow_state)}, {"cursor_offset", bsn.cursor_offset}, {"milestone_count", bsn.milestone_count}, {"bco_required_for_forward", bsn.bco_required_for_forward}, {"active_span", CellSharedContext::SpanToJson(orch.Snapshot().active_span)}});
    } catch (...) { return fail(IpcErrorCode::INVALID_PAYLOAD, "invalid_payload_type"); }
}
void BurstProgramAndIoIpcModule::OnPostCommandAccepted(const std::string& rt) noexcept {
    auto& orch = ctx_.Orchestrator();
    if (rt == "SELECT_ROBOT_MODEL") { manual_off_path_bco_needed_ = false; orch.NotifyContextSilentClear(exec::SilentClearReason::ROBOT_MODEL_CHANGE); }
    else if (rt == "SET_OPERATION_MODE") orch.BstepRing().NotifyOperationMode(ctx_.runner.Mode());
    else if (rt == "SET_SPEED_OVERRIDE" && ctx_.runner.SpeedOverride() <= 0.0 && (orch.Snapshot().arc_enable_cmd || orch.Snapshot().weld_state == welding::WeldState::PREFLOW)) (void)orch.IpcPauseJob();
    else if (rt == "JOG_JOINT" || rt == "JOG_CARTESIAN" || rt == "JOG_RTCP_COORDINATED" || rt == "SET_POSITIONER_ANGLE" || rt == "START_HOMING") {
        if (orch.Snapshot().state != exec::OrchestratorState::IDLE || orch.BstepRing().Size() > 0u) {
            manual_off_path_bco_needed_ = true;
            orch.NotifyContextSilentClear(exec::SilentClearReason::PROGRAM_EDIT);
        }
    } else if (rt == "SELECT_ACTIVE_TOOL" || rt == "UPSERT_TOOL" || rt == "UPSERT_FRAME" || rt == "FINISH_CALIBRATION" || rt == "CALIBRATE_TCP_ORIENTATION_ABC" || rt == "FINISH_BASE_CALIBRATION" || rt == "CALIBRATE_BASE_INDIRECT_4PT" || rt == "CONFIGURE_TOOL_PAYLOAD" || rt == "FINISH_POSITIONER_CALIB" || rt == "CALIBRATE_EXTERNAL_ROOT_4PIN") orch.NotifyContextSilentClear(exec::SilentClearReason::TOOL_OR_BASE_CHANGE);
    else if (rt == "STEP_AUT_EXT_PLC_IO") {
        const auto md = ctx_.runner.Mode();
        if (ctx_.IsBurstSteppingActive() && jobs::RequiresUserSafClosed(md) && ctx_.Wave7() != nullptr) {
            IpcErrorCode ge = IpcErrorCode::NONE; std::string gd;
            if (!ctx_.runner.IsModeMotionPermitted() || !ctx_.Wave7()->PreflightRtcpJobGate(ctx_.LastActiveModelId(), jobs::IsManualMode(md), ge, gd)) ctx_.CutCellMotion("cell_safety_stop", 0);
        }
    } else if (rt == "JOG_KEEPALIVE" && ctx_.IsBurstSteppingActive() && ctx_.runner.Mode() == jobs::OperationMode::MANUAL_T2 && !ctx_.runner.IsModeMotionPermitted()) ctx_.CutCellMotion("t2_deadman_released", 0);
    else if (rt == "ACKNOWLEDGE_SAFETY_FAULT" && orch.Snapshot().state == exec::OrchestratorState::FAULTED) { bstep_hold_armed_ = manual_off_path_bco_needed_ = false; (void)orch.StopAndResetJob(); }
}
}  // namespace robotcontroller::ipc

using System.Security.Cryptography;
using System.Text;
using System.Text.Json;
using System.Text.Json.Nodes;
using RobotHmi.Protocol;

namespace RobotController.UI.Hmi.Bridge;

/// <summary>
/// Extended HMI_SIM sub-operation translator for Groups B1, B2, B3, B4, and C
/// matching docs/architecture/05_KUKA_BRIDGE_1TO1_MAPPING.md §4 (100% fail-closed).
/// </summary>
public sealed partial class HmiSimOpTranslator
{
    private static bool IsSafeId(string? id) =>
        !string.IsNullOrWhiteSpace(id) && id.Length <= 128 &&
        !id.Contains("..", StringComparison.Ordinal) &&
        !id.Contains('/') && !id.Contains('\\') &&
        !id.Any(c => c < 0x20);

    private static bool TryOptionalU64(JsonElement el, string key, out ulong? value)
    {
        value = null;
        if (!el.TryGetProperty(key, out _)) return true;
        if (!TryU64(el, key, out var v)) return false;
        value = v; return true;
    }

    private static bool TryOptionalDouble(JsonElement el, string key, out double? value)
    {
        value = null;
        if (!el.TryGetProperty(key, out _)) return true;
        if (!TryDouble(el, key, out var v)) return false;
        value = v; return true;
    }

    private static bool TryOptionalInt(JsonElement el, string key, out int? value)
    {
        value = null;
        if (!el.TryGetProperty(key, out _)) return true;
        if (!TryInt(el, key, out var v)) return false;
        value = v; return true;
    }

    private static string ComputeSha256Hex(string text) =>
        Convert.ToHexString(SHA256.HashData(Encoding.UTF8.GetBytes(text))).ToLowerInvariant();
    partial void TryHandleExtendedGroupsLocked(string op, JsonElement el, ref JsonObject? result)
    {
        result = TryHandleGroupB1(op, el)
              ?? TryHandleGroupB2(op, el)
              ?? TryHandleGroupB3(op, el)
              ?? TryHandleGroupB4(op, el)
              ?? TryHandleGroupC(op, el);
    }

    private JsonObject? TryHandleGroupB1(string op, JsonElement el)
    {
        var cli = _adapter.Client;
        if (op == "PROG_LIST")
        {
            var list = cli.ListPrograms(TryBool(el, "include_deleted", out var d) && d, !TryBool(el, "include_archived", out var a) || a);
            if (list is null) return Error("PROGRAM_CATALOG_LIST_FAILED");
            var arr = new JsonArray();
            foreach (var r in list.Programs)
                arr.Add(new JsonObject { ["program_id"] = r.ProgramId, ["name"] = r.Name, ["saved_revision"] = r.SavedRevision, ["source_sha256"] = r.SourceSha256, ["archived"] = r.Archived });
            return Ok(new JsonObject { ["revision"] = list.Revision, ["programs"] = arr });
        }
        if (op == "PROG_CREATE")
        {
            if (!TryStr(el, "program_id", out var pid) || !IsSafeId(pid)) return Error("INVALID_PROGRAM_ID");
            var rec = cli.CreateProgram(pid, TryStr(el, "name", out var n) ? n : pid, SourceDialectKind.KrlSrc,
                TryStr(el, "src_source", out var s) ? s : "DEF MAIN()\nEND\n", TryStr(el, "dat_source", out var dat) ? dat : "");
            return rec is null ? Error("PROGRAM_CREATE_FAILED") : Ok(new JsonObject { ["program_id"] = rec.ProgramId, ["saved_revision"] = rec.SavedRevision, ["source_sha256"] = rec.SourceSha256 });
        }
        if (op == "PROG_DUPLICATE")
        {
            if (!TryStr(el, "source_program_id", out var sid) || !IsSafeId(sid) || !TryStr(el, "target_program_id", out var tid) || !IsSafeId(tid)) return Error("INVALID_DUPLICATE");
            var rec = cli.DuplicateProgram(sid, tid, TryStr(el, "target_name", out var tn) ? tn : tid);
            return rec is null ? Error("PROGRAM_DUPLICATE_FAILED") : Ok(new JsonObject { ["program_id"] = rec.ProgramId, ["saved_revision"] = rec.SavedRevision });
        }
        if (op == "PROG_RENAME")
        {
            if (!TryStr(el, "program_id", out var pid) || !IsSafeId(pid) || !TryStr(el, "new_program_id", out var npid) || !IsSafeId(npid)) return Error("INVALID_RENAME");
            var rec = cli.RenameProgram(pid, npid, TryStr(el, "new_name", out var nn) ? nn : npid);
            return rec is null ? Error("PROGRAM_RENAME_FAILED") : Ok(new JsonObject { ["program_id"] = rec.ProgramId, ["saved_revision"] = rec.SavedRevision });
        }
        if (op == "PROG_DELETE")
        {
            if (!TryStr(el, "program_id", out var pid) || !IsSafeId(pid)) return Error("INVALID_PROGRAM_ID");
            if (!TryOptionalU64(el, "expected_revision", out var rev)) return Error("INVALID_EXPECTED_REVISION");
            var del = cli.DeleteProgram(pid, rev);
            return del is null ? Error("PROGRAM_DELETE_FAILED") : Ok(new JsonObject { ["program_id"] = del.ProgramId, ["deleted"] = del.Deleted, ["saved_revision"] = del.SavedRevision });
        }
        if (op == "PROG_ARCHIVE")
        {
            if (!TryStr(el, "program_id", out var pid) || !IsSafeId(pid)) return Error("INVALID_PROGRAM_ID");
            var arc = cli.ArchiveProgram(pid, !TryBool(el, "archived", out var av) || av);
            return arc is null ? Error("PROGRAM_ARCHIVE_FAILED") : Ok(new JsonObject { ["program_id"] = arc.Record.ProgramId, ["archive_sha256"] = arc.ArchiveSha256 });
        }
        if (op == "PROG_GET")
        {
            if (!TryStr(el, "program_id", out var pid) || !IsSafeId(pid)) return Error("INVALID_PROGRAM_ID");
            var src = cli.GetProgramSource(pid);
            return src is null ? Error("PROGRAM_NOT_FOUND") : Ok(new JsonObject { ["program_id"] = src.Record.ProgramId, ["saved_revision"] = src.Record.SavedRevision, ["source_sha256"] = src.Record.SourceSha256, ["src_source"] = src.SrcSource, ["dat_source"] = src.DatSource });
        }
        if (op == "PROG_SAVE")
        {
            if (!TryStr(el, "program_id", out var pid) || !IsSafeId(pid) || !TryU64(el, "expected_revision", out var rev)) return Error("INVALID_SAVE_PAYLOAD");
            var rec = cli.SaveProgramSource(pid, rev, TryStr(el, "src_source", out var s) ? s : null, TryStr(el, "dat_source", out var d) ? d : null,
                TryStr(el, "skill_flow_json", out var sf) ? sf : null, TryStr(el, "expected_sha256", out var sha) ? sha : null);
            return rec is null ? Error("PROGRAM_SAVE_CONFLICT_OR_FAILED") : Ok(new JsonObject { ["program_id"] = rec.ProgramId, ["saved_revision"] = rec.SavedRevision, ["source_sha256"] = rec.SourceSha256 });
        }
        if (op == "PROG_COMPILE")
        {
            var pl = new JsonObject
            {
                ["program_id"] = TryStr(el, "program_id", out var pid) ? pid : "inline_prog",
                ["load_into_orchestrator"] = TryBool(el, "load_into_orchestrator", out var ld) && ld,
                ["bco_confirmed"] = TryBool(el, "bco_confirmed", out var bco) && bco
            };
            if (TryStr(el, "src_source", out var src)) pl["src_source"] = src;
            if (TryStr(el, "dat_source", out var dat)) pl["dat_source"] = dat;
            var comp = cli.CompileBurstProgram(pl);
            return comp is null ? Error("COMPILE_FAILED") : Ok(new JsonObject { ["program_id"] = comp.ProgramId, ["block_count"] = comp.BlockCount, ["isr_count"] = comp.IsrCount, ["source_sha256"] = comp.SourceSha256, ["loaded"] = comp.Loaded });
        }
        return null;
    }

    private JsonObject? TryHandleGroupB2(string op, JsonElement el)
    {
        var cli = _adapter.Client;
        if (op is "SELECT" or "SELECT_BCO")
        {
            JsonElement idObj = el.TryGetProperty("identity", out var idEl) && idEl.ValueKind == JsonValueKind.Object ? idEl : el;
            string? pid = TryStr(idObj, "program_id", out var p1) ? p1 : (TryStr(el, "program_id", out var p2) ? p2 : null);
            if (pid is not null && !IsSafeId(pid)) return Error("INVALID_PROGRAM_ID");
            string? srcText = TryStr(el, "src_source", out var ss) ? ss : (TryStr(el, "source", out var s2) ? s2 : null);
            var bco = cli.SelectProgramBco(
                pid,
                TryBool(el, "bco_confirmed", out var bc) && bc,
                TryBool(el, "bco_confirm_only", out var bo) && bo,
                srcText,
                TryStr(el, "skill_flow_json", out var sf) ? sf : null);
            if (bco is null) return Error("SELECT_BCO_REJECTED");
            string realSha = TryStr(idObj, "source_sha256", out var sh) && sh.Length == 64 ? sh
                : (srcText is not null ? ComputeSha256Hex(srcText)
                : (cli.GetProgramSource(bco.ProgramId)?.Record.SourceSha256 ?? ComputeSha256Hex(bco.ProgramId)));
            LoadedProgramId = bco.ProgramId;
            LoadedToken = "load-" + Guid.NewGuid().ToString("N")[..8];
            LoadedRevision = TryU64(idObj, "saved_revision", out var sr) ? Math.Max(1UL, sr) : Math.Max(1UL, LoadedRevision);
            LoadedSha256 = realSha;
            var meta = _adapter.NextMetadata(_adapter.LastSnapshot.TimestampMs);
            return Ok(new JsonObject
            {
                ["program_id"] = bco.ProgramId, ["bco_complete"] = bco.BcoComplete, ["orchestrator_state"] = bco.OrchestratorState,
                ["loaded_token"] = LoadedToken, ["source_sha256"] = realSha,
                ["loaded"] = new JsonObject
                {
                    ["loaded_token"] = LoadedToken, ["program_id"] = LoadedProgramId, ["source_sha256"] = LoadedSha256,
                    ["saved_revision"] = (long)LoadedRevision, ["context_revision"] = (ulong)Math.Max(1L, meta.ContextRevision)
                }
            });
        }
        if (op == "BLOCK_SELECT")
        {
            if (!TryU64(el, "line_no", out var ln) || ln is 0 or > uint.MaxValue) return Error("INVALID_LINE_NO");
            var sel = cli.BlockSelectLine((uint)ln, TryBool(el, "bco_confirmed", out var bc) && bc);
            return sel is null ? Error("BLOCK_SELECT_REJECTED") : Ok(new JsonObject { ["pc"] = sel.Pc, ["bco_complete"] = sel.BcoComplete, ["orchestrator_state"] = sel.OrchestratorState });
        }
        if (op is "RUNMODE" or "STEP_MODE_SET")
        {
            if (!TryStr(el, "step_mode", out var sm) && !TryStr(el, "mode", out sm)) return Error("INVALID_STEP_MODE");
            string norm = sm.Trim().TrimStart('#').ToUpperInvariant();
            if (string.IsNullOrEmpty(norm)) return Error("INVALID_STEP_MODE");
            var updated = cli.SetStepMode(norm);
            return updated is null ? Error("STEP_MODE_REJECTED") : Ok(new JsonObject { ["step_mode"] = updated, ["run_mode"] = "#" + updated });
        }
        if (op is "RUN" or "RUN_RENEW")
        {
            if (!_adapter.IsConnected || _adapter.LastSafetyBanner.MotionLocked) return Error("SAFETY_MOTION_LOCKED");
            if (!_adapter.ControlAuthority.CanDispatchMutators) return Error(ControlAuthorityConstants.ErrorControlAuthorityDenied);
            if (el.TryGetProperty("loaded_token", out _) && (!TryStr(el, "loaded_token", out var lt) || lt != LoadedToken))
                return Error("LOADED_TOKEN_MISMATCH");
            if (el.TryGetProperty("stop_fence", out _) && (!TryU64(el, "stop_fence", out var sf) || sf != StopFence))
                return Error("STOP_FENCE_MISMATCH");
            bool isPaused = string.Equals(_adapter.LastSnapshot.BurstStatus?.OrchestratorState, "PAUSED", StringComparison.Ordinal);
            var env = cli.SendRaw(isPaused ? "RESUME_JOB" : "START_JOB");
            if (!env.IsOk) return Error(env.ErrorCode);
            if (string.IsNullOrEmpty(RunToken)) RunToken = "run-" + Guid.NewGuid().ToString("N")[..8];
            if (string.IsNullOrEmpty(StartHoldToken)) StartHoldToken = "sh-" + Guid.NewGuid().ToString("N")[..8];
            return Ok(new JsonObject { ["run_token"] = RunToken, ["start_hold_token"] = StartHoldToken });
        }
        if (op is "PAUSE" or "RUN_RELEASE")
        {
            var env = cli.SendRaw("PAUSE_JOB");
            return env.IsOk ? Ok() : Error(env.ErrorCode);
        }
        if (op is "STOP" or "RESET" or "DESELECT")
        {
            _adapter.SetJogOrBstepActive(false);
            StopFence++; RunToken = ""; StartHoldToken = "";
            if (op == "DESELECT") { LoadedToken = ""; LoadedProgramId = ""; LoadedSha256 = ""; }
            var env = cli.SendRaw("STOP_JOB");
            return env.IsOk ? Ok(new JsonObject { ["stop_fence"] = StopFence }) : Error(env.ErrorCode);
        }
        if (op == "BACKWARD_WARNING_ACK")
        {
            if (!TryBool(el, "operator_confirmed", out var conf) || !conf) return Error("OPERATOR_CONFIRMATION_REQUIRED");
            var env = cli.SendRaw("ACK_BACKWARD_WARNING", new JsonObject { ["operator_confirmed"] = true });
            return env.IsOk ? Ok(new JsonObject { ["backward_warning_acked"] = true }) : Error(env.ErrorCode);
        }
        if (op is "BWD_STEP" or "STEP_BACKWARD")
        {
            uint leaseMs = 200U;
            if (el.TryGetProperty("lease_ms", out _))
            {
                if (!TryU64(el, "lease_ms", out var l) || l is 0 or > 250) return Error("INVALID_BSTEP_LEASE_MS");
                leaseMs = (uint)l;
            }
            double speedMmS = 50.0;
            if (el.TryGetProperty("speed_mm_s", out _))
            {
                if (!TryDouble(el, "speed_mm_s", out var s) || s is <= 0.0 or > 250.0) return Error("INVALID_BSTEP_SPEED_MM_S");
                speedMmS = s;
            }
            var snap = _adapter.LastSnapshot;
            if (!_adapter.IsConnected || _adapter.LastSafetyBanner.MotionLocked) return Error("SAFETY_MOTION_LOCKED");
            if (!_adapter.ControlAuthority.CanDispatchMutators) return Error(ControlAuthorityConstants.ErrorControlAuthorityDenied);
            if (snap.OperatingMode != CellOperatingMode.ManualT1) return Error("MODE_FORBIDDEN_REQUIRES_T1");
            if (!_adapter.WindowHasFocus || !_adapter.DeadmanHeld) return Error("ENABLE_OR_FOCUS_REQUIRED");
            if (!GenericDaemonIpcAdapter.IsArcOff(in snap)) return Error("ARC_ACTIVE_FORBIDS_BSTEP");
            _adapter.SetJogOrBstepActive(true);
            var leased = cli.StepBackwardHoldLease(leaseMs, speedMmS);
            if (leased is null) { _adapter.SetJogOrBstepActive(false); return Error(_adapter.RefreshRejectedMutatorErrorIo("BSTEP_PRECONDITION_FAILED")); }
            return Ok(new JsonObject { ["bstep_arrow_state"] = leased.BstepArrowState, ["cursor_offset"] = leased.CursorOffset, ["milestone_count"] = leased.MilestoneCount, ["at_trace_start"] = leased.AtTraceStart, ["current_line"] = (ulong)leased.ActiveSpan.LineNo });
        }
        if (op is "BWD_STATE" or "BACKWARD_STATE")
        {
            var st = cli.GetBackwardTraceState();
            return st is null ? Error("BSTEP_STATE_UNAVAILABLE") : Ok(new JsonObject { ["bstep_arrow_state"] = st.BstepArrowState, ["milestone_count"] = st.MilestoneCount, ["cursor_offset"] = st.CursorOffset, ["warning_acknowledged"] = st.WarningAcknowledged, ["bco_required_for_forward"] = st.BcoRequiredForForward });
        }
        return null;
    }

    private JsonObject? TryHandleGroupB3(string op, JsonElement el)
    {
        var cli = _adapter.Client;
        if (op == "WELD_RECIPE_LIST")
        {
            var cat = cli.ListWeldRecipes(TryBool(el, "include_deleted", out var d) && d);
            if (cat is null) return Error("WELD_RECIPE_LIST_FAILED");
            var arr = new JsonArray();
            foreach (var r in cat.Recipes)
                arr.Add(new JsonObject { ["slot"] = r.Slot, ["recipe_id"] = r.RecipeId, ["default_weave_id"] = r.DefaultWeaveId, ["wire_feed_mm_min"] = r.WireFeedMmMin, ["wire_speed_m_min"] = r.WireFeedMmMin / 1000.0, ["voltage_v"] = r.VoltageV, ["current_a"] = r.CurrentA, ["travel_speed_mm_s"] = r.TravelSpeedMmS, ["saved_revision"] = r.SavedRevision });
            return Ok(new JsonObject { ["revision"] = cat.Revision, ["recipes"] = arr });
        }
        if (op == "WELD_RECIPE_GET")
        {
            if (!TryInt(el, "slot", out var sl) || sl is < 1 or > 99) return Error("INVALID_RECIPE_SLOT");
            var r = cli.GetWeldRecipe(sl);
            return r is null ? Error("RECIPE_SLOT_NOT_FOUND") : Ok(new JsonObject { ["slot"] = r.Slot, ["recipe_id"] = r.RecipeId, ["wire_feed_mm_min"] = r.WireFeedMmMin, ["voltage_v"] = r.VoltageV, ["current_a"] = r.CurrentA, ["travel_speed_mm_s"] = r.TravelSpeedMmS, ["saved_revision"] = r.SavedRevision });
        }
        if (op == "WELD_RECIPE_UPSERT")
        {
            JsonElement src = el.TryGetProperty("recipe", out var rObj) && rObj.ValueKind == JsonValueKind.Object ? rObj : el;
            int sl = TryInt(src, "slot", out var s1) ? s1 : (TryInt(el, "slot", out var s2) ? s2 : (TryInt(src, "job_id", out var jid) ? jid : -1));
            if (sl is < 1 or > 99) return Error("INVALID_RECIPE_SLOT");
            if (!TryOptionalU64(el, "expected_revision", out var er) ||
                !TryOptionalDouble(src, "wire_feed_mm_min", out var wf) ||
                !TryOptionalDouble(src, "wire_speed_m_min", out var ws) ||
                !TryOptionalDouble(src, "voltage_v", out var vv) ||
                !TryOptionalDouble(src, "current_a", out var ca) ||
                !TryOptionalDouble(src, "travel_speed_mm_s", out var ts))
                return Error("INVALID_RECIPE_FIELD");
            var pl = new JsonObject { ["slot"] = sl };
            if (TryStr(src, "recipe_id", out var rid)) pl["recipe_id"] = rid;
            if (TryStr(src, "default_weave_id", out var dw)) pl["default_weave_id"] = dw;
            if (wf is { } wfv) pl["wire_feed_mm_min"] = wfv;
            else if (ws is { } wsv) pl["wire_speed_m_min"] = wsv;
            if (vv is { } vvv) pl["voltage_v"] = vvv;
            if (ca is { } cav) pl["current_a"] = cav;
            if (ts is { } tsv) pl["travel_speed_mm_s"] = tsv;
            if (er is { } erv) pl["expected_revision"] = erv;
            var rec = cli.UpsertWeldRecipe(pl);
            return rec is null ? Error("WELD_RECIPE_UPSERT_REJECTED") : Ok(new JsonObject { ["slot"] = rec.Slot, ["recipe_id"] = rec.RecipeId, ["saved_revision"] = rec.SavedRevision });
        }
        if (op == "WELD_RECIPE_DELETE")
        {
            int sl = TryInt(el, "slot", out var s1) ? s1 : (TryInt(el, "job_id", out var j1) ? j1 : -1);
            if (sl is < 1 or > 99) return Error("INVALID_RECIPE_SLOT");
            if (!TryOptionalU64(el, "expected_revision", out var er)) return Error("INVALID_EXPECTED_REVISION");
            var del = cli.DeleteWeldRecipe(sl, er);
            return del is null ? Error("WELD_RECIPE_DELETE_REJECTED") : Ok(new JsonObject { ["slot"] = del.Slot, ["deleted"] = del.Deleted, ["saved_revision"] = del.SavedRevision });
        }
        if (op == "WELD_WEAVE_LIST")
        {
            var cat = cli.ListWeldWeaves(TryBool(el, "include_deleted", out var d) && d);
            if (cat is null) return Error("WELD_WEAVE_LIST_FAILED");
            var arr = new JsonArray();
            foreach (var w in cat.Weaves)
                arr.Add(new JsonObject { ["slot"] = w.Slot, ["weave_id"] = w.WeaveId, ["weave_type"] = w.WeaveType, ["pattern"] = w.Pattern, ["amplitude_mm"] = w.AmplitudeMm, ["wavelength_mm"] = w.WavelengthMm, ["saved_revision"] = w.SavedRevision });
            return Ok(new JsonObject { ["revision"] = cat.Revision, ["weaves"] = arr });
        }
        if (op == "WELD_WEAVE_GET")
        {
            int sl = TryInt(el, "slot", out var s1) ? s1 : (TryInt(el, "weave_id", out var s2) ? s2 : -1);
            if (sl is < 1 or > 99) return Error("INVALID_WEAVE_SLOT");
            var w = cli.GetWeldWeave(sl);
            return w is null ? Error("WEAVE_SLOT_NOT_FOUND") : Ok(new JsonObject { ["slot"] = w.Slot, ["weave_id"] = w.WeaveId, ["weave_type"] = w.WeaveType, ["pattern"] = w.Pattern, ["amplitude_mm"] = w.AmplitudeMm, ["wavelength_mm"] = w.WavelengthMm, ["saved_revision"] = w.SavedRevision });
        }
        if (op == "WELD_WEAVE_UPSERT")
        {
            JsonElement src = el.TryGetProperty("weave", out var wObj) && wObj.ValueKind == JsonValueKind.Object ? wObj : el;
            int sl = TryInt(src, "slot", out var s1) ? s1
                : (TryInt(el, "slot", out var s2) ? s2
                : (TryInt(src, "weave_id", out var s3) ? s3 : (TryInt(el, "weave_id", out var s4) ? s4 : -1)));
            if (sl is < 1 or > 99) return Error("INVALID_WEAVE_SLOT");
            if (!TryOptionalU64(el, "expected_revision", out var er) ||
                !TryOptionalInt(src, "weave_type", out var wt) ||
                !TryOptionalInt(src, "type", out var wtAlias) ||
                !TryOptionalDouble(src, "amplitude_mm", out var amp) ||
                !TryOptionalDouble(src, "wavelength_mm", out var wl) ||
                !TryOptionalDouble(src, "figure8_ratio", out var f8))
                return Error("INVALID_WEAVE_FIELD");
            int? resolvedType = wt ?? wtAlias;
            var pl = new JsonObject { ["slot"] = sl };
            if (TryStr(src, "weave_id", out var wid)) pl["weave_id"] = wid;
            if (resolvedType is { } wtv) pl["weave_type"] = wtv;
            if (TryStr(src, "pattern", out var pat)) pl["pattern"] = pat;
            if (amp is { } ampv) pl["amplitude_mm"] = ampv;
            if (wl is { } wlv) pl["wavelength_mm"] = wlv;
            if (f8 is { } f8v) pl["figure8_ratio"] = f8v;
            if (er is { } erv) pl["expected_revision"] = erv;
            var rec = cli.UpsertWeldWeave(pl);
            return rec is null ? Error("WELD_WEAVE_UPSERT_REJECTED") : Ok(new JsonObject { ["slot"] = rec.Slot, ["weave_id"] = rec.WeaveId, ["weave_type"] = rec.WeaveType, ["saved_revision"] = rec.SavedRevision });
        }
        if (op == "WELD_WEAVE_DELETE")
        {
            int sl = TryInt(el, "slot", out var s1) ? s1 : (TryInt(el, "weave_id", out var s2) ? s2 : -1);
            if (sl is < 1 or > 99) return Error("INVALID_WEAVE_SLOT");
            if (!TryOptionalU64(el, "expected_revision", out var er)) return Error("INVALID_EXPECTED_REVISION");
            var del = cli.DeleteWeldWeave(sl, er);
            return del is null ? Error("WELD_WEAVE_DELETE_REJECTED") : Ok(new JsonObject { ["slot"] = del.Slot, ["deleted"] = del.Deleted, ["saved_revision"] = del.SavedRevision });
        }
        if (op == "WELD_SET_DRY_RUN")
        {
            if (!TryBool(el, "dry_run", out var dr)) return Error("INVALID_DRY_RUN");
            var updated = cli.SetWeldDryRun(dr);
            return updated is null ? Error("WELD_DRY_RUN_REJECTED") : Ok(new JsonObject { ["dry_run"] = updated.Value });
        }
        if (op == "WELD_ACK_INTERRUPT")
        {
            if (!TryBool(el, "operator_confirmed", out var oc) || !oc) return Error("OPERATOR_CONFIRMATION_REQUIRED");
            var ack = cli.AckWeldInterrupt(true, TryBool(el, "prepare_overlap_restart", out var ov) && ov);
            return ack is null ? Error("WELD_ACK_INTERRUPT_REJECTED") : Ok(new JsonObject { ["paused_in_seam"] = ack.PausedInSeam, ["weld_interrupt_acked"] = ack.WeldInterruptAcked, ["seam_overlap_restart_ready"] = ack.SeamOverlapRestartReady });
        }
        if (op == "WELD_STOP") { var env = cli.SendRaw("WELD_ARC_STOP"); return env.IsOk ? Ok() : Error(env.ErrorCode); }
        if (op is "SUBMIT_MGR_SYNC" or "ROB_STOP_READ")
        {
            var bank = cli.GetDigitalIoBank();
            if (bank is null) return Error("SUBMIT_SYNC_FAILED");
            bool robLatched = _adapter.LastSnapshot.Wave8?.RobStopLatched ?? false;
            string stopMode = _adapter.LastSnapshot.Wave8?.LatchedStopMode ?? "NONE";
            string iconColor = bank.SubmitState switch { "RUNNING" => "Green", "ERROR" => "Red", "STOPPED" => "Red", _ => "Gray" };
            return Ok(new JsonObject
            {
                ["submit_state"] = bank.SubmitState, ["state"] = bank.SubmitState, ["icon_color"] = iconColor,
                ["submit_owned_out_mask64"] = bank.SubmitOwnedOutMask64, ["rob_stop_latched"] = robLatched,
                ["rob_stop"] = new JsonObject { ["submit_latched"] = robLatched, ["plc_latched"] = false, ["stop_mode"] = stopMode }
            });
        }
        if (op is "SUBMIT_MGR_SELECT_START" or "SUBMIT_MGR_STOP" or "SUBMIT_MGR_DESELECT")
        {
            string cmd = op == "SUBMIT_MGR_SELECT_START" ? "START" : (op == "SUBMIT_MGR_STOP" ? "STOP" : "DESELECT");
            var env = cli.SendRaw("CONTROL_SUBMIT_STATE", new JsonObject { ["action"] = cmd });
            return env.IsOk ? Ok(new JsonObject { ["submit_action"] = cmd }) : Error(env.ErrorCode);
        }
        return null;
    }

    private JsonObject? TryHandleGroupB4(string op, JsonElement el)
    {
        var cli = _adapter.Client;
        if (op is "STACK_READ" or "PRO_IP_READ")
        {
            var st = cli.GetCallerStack();
            if (st is null) return Error("CALLER_STACK_UNAVAILABLE");
            var frames = new JsonArray();
            foreach (var f in st.Frames)
                frames.Add(new JsonObject
                {
                    ["routine_name"] = f.RoutineName, ["name"] = f.RoutineName, ["block_pc"] = f.BlockPc,
                    ["snr"] = (int)f.Span.LineNo, ["sno"] = (int)f.Span.LineNo, ["is_isr"] = f.IsIsr,
                    ["interrupt"] = f.IsIsr ? "ISR" : "None", ["called_from"] = st.ProgramId,
                    ["source_line"] = $"{f.RoutineName}:{f.Span.LineNo}", ["line_no"] = f.Span.LineNo
                });
            bool arrived = string.Equals(st.OrchestratorState, "READY", StringComparison.Ordinal) ||
                           string.Equals(st.OrchestratorState, "COMPLETED", StringComparison.Ordinal);
            return Ok(new JsonObject
            {
                ["program_id"] = st.ProgramId, ["orchestrator_state"] = st.OrchestratorState, ["pc"] = st.Pc, ["frames"] = frames,
                ["pro_ip"] = new JsonObject
                {
                    ["name"] = st.ProgramId, ["snr"] = (int)st.Pc, ["name_c"] = st.ProgramId, ["snr_c"] = (int)st.Pc,
                    ["i_executed"] = st.Pc > 0, ["p_arrived"] = arrived,
                    ["caller_stack"] = frames.DeepClone(), ["frames"] = frames.DeepClone()
                }
            });
        }
        if (op is "INTERRUPT_READ" or "INTERRUPTS_READ")
        {
            var tbl = cli.GetInterruptTable();
            if (tbl is null) return Error("INTERRUPT_TABLE_UNAVAILABLE");
            var entries = new JsonArray();
            int activeCount = 0;
            foreach (var e in tbl)
            {
                if (e.Armed) activeCount++;
                entries.Add(new JsonObject
                {
                    ["priority"] = e.Priority, ["in_pin"] = e.InPin, ["armed"] = e.Armed, ["isr_subroutine"] = e.IsrSubroutine,
                    ["status"] = e.Armed ? "ENABLED" : "OFF", ["prio"] = (int)e.Priority, ["range"] = "global",
                    ["type"] = "Standard", ["line"] = (int)e.DeclSpan.LineNo, ["module"] = e.IsrSubroutine,
                    ["expr"] = $"$IN[{e.InPin}]"
                });
            }
            return Ok(new JsonObject
            {
                ["entries"] = entries,
                ["interrupts"] = new JsonObject
                {
                    ["robot"] = entries.DeepClone(), ["submit"] = new JsonArray(),
                    ["robot_declared_count"] = tbl.Count, ["robot_active_count"] = activeCount,
                    ["submit_declared_count"] = 0, ["submit_active_count"] = 0,
                    ["max_declared"] = 32, ["max_active"] = 16
                }
            });
        }
        if (op == "IO_READ")
        {
            var b = cli.GetDigitalIoBank();
            return b is null ? Error("IO_BANK_UNAVAILABLE") : Ok(new JsonObject { ["digital_in_mask64"] = b.DigitalInMask64, ["digital_out_mask64"] = b.DigitalOutMask64, ["submit_owned_out_mask64"] = b.SubmitOwnedOutMask64, ["submit_state"] = b.SubmitState });
        }
        if (op == "IO_WRITE")
        {
            if (!_adapter.IsConnected || _adapter.LastSafetyBanner.MotionLocked) return Error("SAFETY_MOTION_LOCKED");
            if (!_adapter.ControlAuthority.CanDispatchMutators) return Error(ControlAuthorityConstants.ErrorControlAuthorityDenied);
            if (!TryInt(el, "pin", out var pin) || pin is < 1 or > 64 || !TryBool(el, "value", out var val)) return Error("INVALID_IO_WRITE");
            if (_adapter.LastSnapshot.OperatingMode != CellOperatingMode.ManualT1)
                return Error("MODE_FORBIDDEN_REQUIRES_T1");
            var up = cli.SetDigitalOutputSafe(pin, val);
            return up is null ? Error(_adapter.RefreshRejectedMutatorErrorIo("IO_WRITE_REJECTED")) : Ok(new JsonObject { ["pin"] = up.Pin, ["value"] = up.Value, ["digital_out_mask64"] = up.DigitalOutMask64 });
        }
        if (op == "USER_SWITCH")
        {
            if (!TryStr(el, "role", out var rs)) return Error("INVALID_ROLE");
            var wr = rs.ToUpperInvariant() switch { "EXPERT" => HmiUserRoleWire.Expert, "ADMIN" or "SAFETYADMIN" => HmiUserRoleWire.SafetyAdmin, "OPERATOR" => HmiUserRoleWire.Operator, _ => (HmiUserRoleWire)(-1) };
            if (!Enum.IsDefined(wr)) return Error("INVALID_ROLE");
            var sw = cli.SwitchUserRole(wr, TryStr(el, "passcode", out var pc) ? pc : "");
            return sw is null ? Error("AUTH_REJECTED") : Ok(new JsonObject { ["user_role"] = IpcCodec.ToWireString(sw.Value) });
        }
        if (op == "BACKUP_CREATE")
        {
            string bid = TryStr(el, "backup_id", out var b0) ? b0 : "backup_01";
            if (!IsSafeId(bid)) return Error("INVALID_BACKUP_ID");
            var bk = cli.CreateControllerBackup(bid);
            return bk is null ? Error("BACKUP_CREATE_FAILED") : Ok(new JsonObject { ["backup_id"] = bk.BackupId, ["snapshot_sha256"] = bk.SnapshotSha256, ["manifest_sha256"] = bk.ManifestSha256 });
        }
        if (op == "BACKUP_RESTORE")
        {
            if (!TryStr(el, "backup_id", out var bid) || !IsSafeId(bid)) return Error("INVALID_BACKUP_ID");
            var rs = cli.RestoreControllerBackup(bid, TryStr(el, "expected_manifest_sha256", out var sha) ? sha : null);
            return rs is null ? Error("BACKUP_RESTORE_REJECTED") : Ok(new JsonObject { ["backup_id"] = rs.BackupId, ["restored"] = rs.Restored, ["snapshot_sha256"] = rs.SnapshotSha256 });
        }
        if (op is "CYCLE_TIMING_READ" or "SUPPORT_INFO_READ")
        {
            var env = cli.SendRaw("GET_RT_QUALIFICATION_SNAPSHOT");
            if (!env.IsOk) return Error(env.ErrorCode);
            return Ok(new JsonObject
            {
                ["host_os"] = env.Payload["host_os"]?.GetValue<string>() ?? "unknown",
                ["preempt_rt_detected"] = env.Payload["preempt_rt_detected"]?.GetValue<bool>() ?? false,
                ["hard_rt_qualified"] = env.Payload["hard_rt_qualified"]?.GetValue<bool>() ?? false,
                ["qualification_note"] = "PENDING_LINUX_HW"
            });
        }
        if (op is "ZONE_READ" or "LOGBOOK_V2_SYNC" or "CAL_READ")
        {
            string cmd = op == "ZONE_READ" ? "GET_MULTISEAM_CAD_ZONE_STATE" : (op == "CAL_READ" ? "GET_CALIBRATION_STATE" : "GET_WAVE8_CELL_OPS_STATE");
            var env = cli.SendRaw(cmd);
            return env.IsOk ? Ok(new JsonObject { ["data"] = env.Payload.DeepClone() }) : Error(env.ErrorCode);
        }
        return null;
    }

    private JsonObject? TryHandleGroupC(string op, JsonElement el)
    {
        // Isolated UI-only simulation & help ops: NEVER dispatch motion commands to daemon.
        if (op is "AUT_EXT_DECODE_DRYRUN" or "AUT_EXT_HANDSHAKE_SIM" or "CONFIG_SIM_STEP")
        {
            int pgno = TryInt(el, "pgno", out var p) ? p : 0;
            return Ok(new JsonObject { ["motion_dispatched"] = false, ["simulated_pgno"] = pgno, ["isolation_mode"] = "UI_ONLY_CONFIG_SIM" });
        }
        if (op == "AUT_EXT_SYNC")
        {
            var env = _adapter.Client.SendRaw("GET_WAVE7_CELL_SPLINE_STATE");
            return env.IsOk ? Ok(new JsonObject { ["motion_dispatched"] = false, ["wave7"] = env.Payload.DeepClone() }) : Error(env.ErrorCode);
        }
        if (op == "MENU_HELP")
            return Ok(new JsonObject { ["motion_dispatched"] = false, ["help_source"] = "LOCAL_UI_STATIC" });
        return null;
    }
}

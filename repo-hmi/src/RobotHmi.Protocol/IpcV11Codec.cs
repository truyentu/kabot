using System.Text.Json.Nodes;

namespace RobotHmi.Protocol;

public static partial class IpcCodec
{
    public static string ToWireString(CellOperatingMode mode) => mode switch
    {
        CellOperatingMode.ManualT1 => "MANUAL_T1", CellOperatingMode.ManualT2 => "MANUAL_T2",
        CellOperatingMode.Auto => "AUTO", CellOperatingMode.AutExt => "EXT", _ => throw new ArgumentOutOfRangeException(nameof(mode))
    };

    public static bool TryParseOperatingMode(string? wire, out CellOperatingMode mode)
    {
        mode = wire switch { "MANUAL_T1" or "T1" => CellOperatingMode.ManualT1, "MANUAL_T2" or "T2" => CellOperatingMode.ManualT2, "AUTO" or "AUT" => CellOperatingMode.Auto, "EXT" or "AUT_EXT" => CellOperatingMode.AutExt, _ => (CellOperatingMode)(-1) };
        if (mode >= 0) return true; mode = CellOperatingMode.ManualT1; return false;
    }

    public static string ToWireString(HmiUserRoleWire role) => role switch
    { HmiUserRoleWire.Operator => "OPERATOR", HmiUserRoleWire.Expert => "EXPERT", HmiUserRoleWire.SafetyAdmin => "ADMIN", _ => throw new ArgumentOutOfRangeException(nameof(role)) };

    public static bool TryParseUserRole(string? wire, out HmiUserRoleWire role)
    {
        role = wire switch { "OPERATOR" => HmiUserRoleWire.Operator, "EXPERT" => HmiUserRoleWire.Expert, "ADMIN" => HmiUserRoleWire.SafetyAdmin, _ => (HmiUserRoleWire)(-1) };
        if (role >= 0) return true; role = HmiUserRoleWire.Operator; return false;
    }

    public static string ToWireString(SourceDialectKind dialect) => dialect switch
    { SourceDialectKind.KrlSrc => "KRL_SRC", SourceDialectKind.SkillFlowJson => "SKILL_FLOW_JSON", SourceDialectKind.CypweldImport => "CYPWELD_IMPORT", _ => throw new ArgumentOutOfRangeException(nameof(dialect)) };

    public static bool TryParseDialect(string? wire, out SourceDialectKind dialect)
    {
        dialect = wire switch { "KRL_SRC" => SourceDialectKind.KrlSrc, "SKILL_FLOW_JSON" => SourceDialectKind.SkillFlowJson, "CYPWELD_IMPORT" => SourceDialectKind.CypweldImport, _ => (SourceDialectKind)(-1) };
        if (dialect >= 0) return true; dialect = SourceDialectKind.KrlSrc; return false;
    }

    internal static bool IsClientSupportedSchema(string? ver) => ver is SchemaV10 or SchemaV11 or SchemaV12;

    internal static bool ValidateHelloAck(string preferredVersion, HelloNegotiationDto ack)
        => IsClientSupportedSchema(preferredVersion) && ack.ClientVersion == preferredVersion &&
           TryParseSchemaV1Minor(preferredVersion, out int pref) && TryParseSchemaV1Minor(ack.NegotiatedVersion, out int neg) &&
           TryParseSchemaV1Minor(ack.ServerMaxVersion, out int srvMax) && neg <= pref && neg <= srvMax && neg <= 2 &&
           (neg < 2 || ack.Capabilities is not null);

    public static bool IsBurstEventEnvelope(IpcEnvelopeDto? env)
        => env is { Type: "STATUS" } && env.CorrelationId.StartsWith("evt-burst-", StringComparison.Ordinal);

    public static HelloNegotiationDto? TryReadHelloAck(JsonObject? p)
    {
        if (p is null || !IsPayloadOk(p) || !TryNonEmptyStr(p, "negotiated_version", out var nv) || !TryParseSchemaV1Minor(nv, out int nm) ||
            !TryNonEmptyStr(p, "server_max_version", out var smv) || !TryParseSchemaV1Minor(smv, out int sm) ||
            !TryNonEmptyStr(p, "client_version", out var cv) || !TryParseSchemaV1Minor(cv, out int cm) ||
            nm > sm || nm > cm || p["supported_schemas"] is not JsonArray arr || arr.Count is 0 or > 16) return null;
        var schemas = new List<string>(arr.Count);
        foreach (var item in arr)
        {
            if (item is not JsonValue jv || !jv.TryGetValue<string>(out var sv) || !IsSupportedSchemaVersion(sv)) return null;
            schemas.Add(sv);
        }
        if (!schemas.Contains(nv, StringComparer.Ordinal)) return null;
        ControllerCapabilitiesDto? caps = null;
        if (p.ContainsKey("capabilities"))
        {
            if (p["capabilities"] is not JsonObject capsObj || ControllerCapabilitiesCodec.TryReadCapabilities(capsObj) is not { } parsed)
                return null;
            caps = parsed;
        }
        else if (nm >= 2) return null;
        return new HelloNegotiationDto(nv, smv, cv, schemas, caps);
    }

    public static SourceSpanDto? TryReadSourceSpan(JsonObject? o)
    {
        if (o is null || !TryUlong(o["module_id"], out ulong mid) || mid > uint.MaxValue ||
            !TryUlong(o["line_no"], out ulong ln) || ln > uint.MaxValue ||
            !TryUlong(o["col_no"], out ulong col) || col > ushort.MaxValue ||
            !TryNonEmptyStr(o, "dialect", out var ds) || !TryParseDialect(ds, out var dk) ||
            !TryUlong(o["flags"], out ulong fl) || fl > byte.MaxValue ||
            !TryStr(o, "node_id", out var nid) || nid.Length > 36 || !Wave8SupervisionFormatter.IsSafeText(nid, 36, true)) return null;
        return new SourceSpanDto((uint)mid, (uint)ln, (ushort)col, dk, (byte)fl, nid);
    }

    public static BurstStatusExtensionDto? TryReadBurstStatusExtension(JsonObject? p)
    {
        if (p is null || !IsPayloadOk(p) || p["active_span"] is not JsonObject spObj || TryReadSourceSpan(spObj) is not { } span ||
            !TryNonEmptyStr(p, "bstep_arrow_state", out var arr) || !IsBstepArrow(arr) ||
            !TryNonEmptyStr(p, "orchestrator_state", out var ost) || !IsOrchState(ost) ||
            !TryNonEmptyStr(p, "step_mode", out var sm) || !IsStepMode(sm) ||
            !TryBool(p, "bco_complete", out bool bco) || !TryBool(p, "arc_enable_cmd", out bool arc) ||
            !TryBool(p, "postflow_gas_active", out bool pf) || !TryBool(p, "power_source_locked_off", out bool psl) ||
            !TryBool(p, "burst_dry_run", out bool dry) || !TryBool(p, "paused_in_seam", out bool pis) ||
            !TryBool(p, "weld_interrupt_acked", out bool wia) || !TryBool(p, "seam_overlap_restart_ready", out bool ovl) ||
            !TryStr(p, "burst_fault_code", out var bfc) || !Wave8SupervisionFormatter.IsSafeText(bfc, 128, true)) return null;
        var role = HmiUserRoleWire.Operator;
        if (p.ContainsKey("user_role") && (!TryNonEmptyStr(p, "user_role", out var rs) || !TryParseUserRole(rs, out role))) return null;
        return new BurstStatusExtensionDto(span, arr, ost, sm, bco, arc, pf, psl, dry, pis, wia, ovl, bfc, role);
    }

    public static BurstWeldStateDto? TryReadBurstWeldState(JsonObject? p)
    {
        if (p is null || !IsPayloadOk(p) || !TryBool(p, "orchestrator_owned", out bool owned) || !owned ||
            !TryBool(p, "configured", out bool cfg) || !TryBool(p, "recipe_configured", out bool rcfg) ||
            !TryStr(p, "recipe_id", out var rid) || !Wave8SupervisionFormatter.IsSafeText(rid, 128, true) ||
            !TryNonEmptyStr(p, "weld_state", out var wst) ||
            wst is not ("IDLE" or "PREFLOW" or "IGNITING" or "ARC_ACTIVE" or "CRATER_FILL" or "POSTFLOW" or "FAULT_LATCHED") ||
            !TryNonEmptyStr(p, "fault_code", out var fc) || !Wave8SupervisionFormatter.IsSafeText(fc, 128) || !TryBool(p, "arc_cmd", out bool acmd) ||
            !TryBool(p, "arc_on", out bool aon) || !TryBool(p, "gas_valve_cmd", out bool gcmd) ||
            !TryBool(p, "dry_run", out bool dry) || !TryBool(p, "paused_in_seam", out bool pis) ||
            !TryStr(p, "job_id", out var jid) || !Wave8SupervisionFormatter.IsSafeText(jid, 128, true) || p["requested"] is not JsonObject ro ||
            !TryNum(ro["wire_feed_mm_min"], out double rwf) || rwf < 0.0 || !TryNum(ro["voltage_v"], out double rv) || rv < 0.0 ||
            !TryNum(ro["current_a"], out double rc) || rc < 0.0 || !TryNum(ro["travel_speed_mm_s"], out double rts) || rts < 0.0) return null;
        return new BurstWeldStateDto(cfg, rcfg, rid, wst, fc, acmd, aon, gcmd, dry, true, pis, jid, rwf, rv, rc, rts);
    }

    public static ProgramCatalogRecordDto? TryReadProgramCatalogRecord(JsonObject? p)
    {
        if (p is null || !IsPayloadOk(p) || !TryNonEmptyStr(p, "program_id", out var pid) || !ScanSupervisionFormatter.IsSafeNonBaseId(pid, true) ||
            !TryNonEmptyStr(p, "name", out var nm) || !Wave8SupervisionFormatter.IsSafeText(nm, 128) ||
            !TryNonEmptyStr(p, "dialect", out var ds) || !TryParseDialect(ds, out var dk) ||
            !TryUlong(p["saved_revision"], out ulong rev) || !TryStr(p, "source_sha256", out var sha) ||
            !DataFlywheelFormatter.IsValidSha256(sha) || !TryBool(p, "archived", out bool arch) ||
            !TryBool(p, "deleted", out bool del) || !TryLong(p["updated_ts_ms"], out long uts) || uts < 0) return null;
        return new ProgramCatalogRecordDto(pid, nm, dk, rev, sha, arch, del, uts);
    }

    public static ProgramCatalogListDto? TryReadProgramCatalogList(JsonObject? p)
    {
        if (p is null || !IsPayloadOk(p) || !TryUlong(p["revision"], out ulong rev) || p["programs"] is not JsonArray arr || arr.Count > 1024) return null;
        var list = new List<ProgramCatalogRecordDto>(arr.Count);
        foreach (var item in arr)
        {
            if (item is not JsonObject o || TryReadProgramCatalogRecord(o) is not { } rec) return null;
            list.Add(rec);
        }
        return new ProgramCatalogListDto(rev, list);
    }

    public static ProgramDeletedDto? TryReadProgramDeleted(JsonObject? p)
        => (p is not null && IsPayloadOk(p) && TryNonEmptyStr(p, "program_id", out var pid) && ScanSupervisionFormatter.IsSafeNonBaseId(pid, true) &&
            TryBool(p, "deleted", out bool del) && TryUlong(p["saved_revision"], out ulong rev))
            ? new ProgramDeletedDto(pid, del, rev) : null;

    public static ProgramArchivedDto? TryReadProgramArchived(JsonObject? p)
        => (TryReadProgramCatalogRecord(p) is { } rec && TryStr(p!, "archive_sha256", out var asha) && DataFlywheelFormatter.IsValidSha256(asha))
            ? new ProgramArchivedDto(rec, asha) : null;

    public static ProgramSourceDto? TryReadProgramSource(JsonObject? p)
        => (TryReadProgramCatalogRecord(p) is { } rec && TryStr(p!, "src_source", out var src) &&
            TryStr(p!, "dat_source", out var dat) && TryStr(p!, "skill_flow_json", out var sf))
            ? new ProgramSourceDto(rec, src, dat, sf) : null;

    public static BurstProgramCompiledDto? TryReadBurstProgramCompiled(JsonObject? p)
        => (p is not null && IsPayloadOk(p) && TryNonEmptyStr(p, "program_id", out var pid) && ScanSupervisionFormatter.IsSafeNonBaseId(pid, true) &&
            TryNonEmptyStr(p, "schema_version", out var sv) && sv == "burst-ir/1.0" &&
            TryNonNegInt(p, "block_count", out int bc) && TryNonNegInt(p, "isr_count", out int ic) &&
            TryStr(p, "source_sha256", out var sha) && DataFlywheelFormatter.IsValidSha256(sha) && TryBool(p, "loaded", out bool ld))
            ? new BurstProgramCompiledDto(pid, sv, bc, ic, sha, ld) : null;

    public static ProgramBcoSelectedDto? TryReadProgramBcoSelected(JsonObject? p)
        => (p is not null && IsPayloadOk(p) && TryNonEmptyStr(p, "program_id", out var pid) && ScanSupervisionFormatter.IsSafeNonBaseId(pid, true) && TryBool(p, "bco_complete", out bool bco) &&
            TryNonEmptyStr(p, "orchestrator_state", out var ost) && IsOrchState(ost) &&
            p["active_span"] is JsonObject so && TryReadSourceSpan(so) is { } sp)
            ? new ProgramBcoSelectedDto(pid, bco, ost, sp) : null;

    public static BlockLineSelectedDto? TryReadBlockLineSelected(JsonObject? p)
        => (p is not null && IsPayloadOk(p) && TryNonEmptyStr(p, "program_id", out var pid) && ScanSupervisionFormatter.IsSafeNonBaseId(pid, true) &&
            TryUlong(p["pc"], out ulong pc) && pc <= uint.MaxValue && TryBool(p, "bco_complete", out bool bco) &&
            TryNonEmptyStr(p, "orchestrator_state", out var ost) && IsOrchState(ost) &&
            p["active_span"] is JsonObject so && TryReadSourceSpan(so) is { } sp)
            ? new BlockLineSelectedDto(pid, (uint)pc, bco, ost, sp) : null;

    public static string? TryReadStepModeUpdated(JsonObject? p)
        => (p is not null && IsPayloadOk(p) && TryNonEmptyStr(p, "step_mode", out var sm) && IsStepMode(sm)) ? sm : null;

    public static BackwardHoldLeasedDto? TryReadBackwardHoldLeased(JsonObject? p)
        => (p is not null && IsPayloadOk(p) && TryBool(p, "at_trace_start", out bool ats) &&
            TryNonEmptyStr(p, "bstep_arrow_state", out var arr) && IsBstepArrow(arr) &&
            TryUlong(p["cursor_offset"], out ulong co) && TryUlong(p["milestone_count"], out ulong mc) &&
            TryBool(p, "bco_required_for_forward", out bool bco) && p["active_span"] is JsonObject so && TryReadSourceSpan(so) is { } sp)
            ? new BackwardHoldLeasedDto(ats, arr, co, mc, bco, sp) : null;

    public static BackwardTraceStateDto? TryReadBackwardTraceState(JsonObject? p)
        => (p is not null && IsPayloadOk(p) && TryNonEmptyStr(p, "bstep_arrow_state", out var arr) && IsBstepArrow(arr) &&
            TryUlong(p["milestone_count"], out ulong mc) && TryUlong(p["cursor_offset"], out ulong co) &&
            TryUlong(p["clear_count"], out ulong cc) && TryNonEmptyStr(p, "last_clear_reason", out var lcr) &&
            lcr is ("PROGRAM_EDIT" or "TOOL_OR_BASE_CHANGE" or "ROBOT_MODEL_CHANGE" or "MODE_TO_AUTO_OR_EXT" or "PROGRAM_RESET") &&
            TryBool(p, "warning_acknowledged", out bool wa) && TryBool(p, "lease_active", out bool la) &&
            TryBool(p, "bco_required_for_forward", out bool bco) && TryNonEmptyStr(p, "step_mode", out var sm) && IsStepMode(sm) &&
            p["active_span"] is JsonObject so && TryReadSourceSpan(so) is { } sp)
            ? new BackwardTraceStateDto(arr, mc, co, cc, lcr, wa, la, bco, sm, sp) : null;

    public static NabotRecipeSlotDto? TryReadNabotRecipeSlot(JsonObject? p)
    {
        if (p is null || !IsPayloadOk(p) || !TryNonNegInt(p, "slot", out int sl) || sl is < 1 or > 99 ||
            !TryNonEmptyStr(p, "recipe_id", out var rid) || !ScanSupervisionFormatter.IsSafeNonBaseId(rid, true) ||
            !TryStr(p, "default_weave_id", out var dwid) || (dwid.Length > 0 && !ScanSupervisionFormatter.IsSafeNonBaseId(dwid, true)) ||
            !TryNum(p["wire_feed_mm_min"], out double wf) || wf <= 0.0 || !TryNum(p["voltage_v"], out double v) || v <= 0.0 ||
            !TryNum(p["current_a"], out double cur) || cur <= 0.0 || !TryNum(p["travel_speed_mm_s"], out double trv) || trv <= 0.0 ||
            !TryNum(p["crater_wire_feed_mm_min"], out double cwf) || cwf < 0.0 || !TryNum(p["crater_voltage_v"], out double cv) || cv < 0.0 ||
            !TryUlong(p["preflow_ns"], out ulong pf) || !TryUlong(p["ignition_timeout_ns"], out ulong it) ||
            !TryUlong(p["crater_fill_ns"], out ulong cf) || !TryUlong(p["postflow_ns"], out ulong po) ||
            !TryUlong(p["saved_revision"], out ulong rev) || !TryBool(p, "deleted", out bool del)) return null;
        return new NabotRecipeSlotDto(sl, rid, dwid, wf, v, cur, trv, cwf, cv, pf, it, cf, po, rev, del);
    }

    public static WeldRecipeCatalogDto? TryReadWeldRecipeCatalog(JsonObject? p)
    {
        if (p is null || !IsPayloadOk(p) || !TryUlong(p["revision"], out ulong rev) || p["recipes"] is not JsonArray arr || arr.Count > 99) return null;
        var list = new List<NabotRecipeSlotDto>(arr.Count);
        foreach (var item in arr)
        {
            if (item is not JsonObject o || TryReadNabotRecipeSlot(o) is not { } rec) return null;
            list.Add(rec);
        }
        return new WeldRecipeCatalogDto(rev, list);
    }

    public static NabotWeaveSlotDto? TryReadNabotWeaveSlot(JsonObject? p)
    {
        if (p is null || !IsPayloadOk(p) || !TryNonNegInt(p, "slot", out int sl) || sl is < 1 or > 99 ||
            !TryNonEmptyStr(p, "weave_id", out var wid) || !ScanSupervisionFormatter.IsSafeNonBaseId(wid, true) ||
            !TryNonNegInt(p, "weave_type", out int wt) || wt > 2 || !TryNonEmptyStr(p, "pattern", out var pat) ||
            pat is not ("NONE" or "TRIANGULAR" or "SINUSOIDAL" or "LINEAR" or "CIRCULAR" or "FIGURE8" or "CRESCENT") ||
            wt != (pat == "NONE" ? 0 : pat == "SINUSOIDAL" ? 2 : 1) ||
            !TryNum(p["amplitude_mm"], out double amp) || amp is < 0.0 or > 25.0 ||
            !TryNum(p["wavelength_mm"], out double wl) || wl <= 0.0 ||
            !TryArr(p["lateral_dir_base"], 3, out var lat) || !TryNum(p["figure8_ratio"], out double f8) || f8 is < 0.0 or > 1.0 ||
            !TryUlong(p["saved_revision"], out ulong rev) || !TryBool(p, "deleted", out bool del)) return null;
        if (!del && pat != "NONE" && (amp <= 0.0 || wl is < 2.0 or > 500.0)) return null;
        double ln = Math.Sqrt(lat[0] * lat[0] + lat[1] * lat[1] + lat[2] * lat[2]);
        return double.IsFinite(ln) && ln > 1e-6 ? new NabotWeaveSlotDto(sl, wid, wt, pat, amp, wl, lat, f8, rev, del) : null;
    }

    public static WeldWeaveCatalogDto? TryReadWeldWeaveCatalog(JsonObject? p)
    {
        if (p is null || !IsPayloadOk(p) || !TryUlong(p["revision"], out ulong rev) || p["weaves"] is not JsonArray arr || arr.Count > 99) return null;
        var list = new List<NabotWeaveSlotDto>(arr.Count);
        foreach (var item in arr)
        {
            if (item is not JsonObject o || TryReadNabotWeaveSlot(o) is not { } rec) return null;
            list.Add(rec);
        }
        return new WeldWeaveCatalogDto(rev, list);
    }

    public static CatalogSlotDeletedDto? TryReadCatalogSlotDeleted(JsonObject? p)
        => (p is not null && IsPayloadOk(p) && TryNonNegInt(p, "slot", out int sl) && sl is >= 1 and <= 99 &&
            TryBool(p, "deleted", out bool del) && TryUlong(p["saved_revision"], out ulong rev))
            ? new CatalogSlotDeletedDto(sl, del, rev) : null;

    public static bool? TryReadWeldDryRunUpdated(JsonObject? p)
        => (p is not null && IsPayloadOk(p) && TryBool(p, "dry_run", out bool dry)) ? dry : null;

    public static WeldInterruptAckedDto? TryReadWeldInterruptAcked(JsonObject? p)
        => (p is not null && IsPayloadOk(p) && TryBool(p, "paused_in_seam", out bool pis) &&
            TryBool(p, "weld_interrupt_acked", out bool ack) && TryBool(p, "seam_overlap_restart_ready", out bool ovl))
            ? new WeldInterruptAckedDto(pis, ack, ovl) : null;

    public static CallerStackDto? TryReadCallerStack(JsonObject? p)
    {
        if (p is null || !IsPayloadOk(p) || !TryStr(p, "program_id", out var pid) || (pid.Length > 0 && !ScanSupervisionFormatter.IsSafeNonBaseId(pid, true)) ||
            !TryNonEmptyStr(p, "orchestrator_state", out var ost) || !IsOrchState(ost) ||
            !TryUlong(p["pc"], out ulong pc) || pc > uint.MaxValue || p["frames"] is not JsonArray arr || arr.Count > 64) return null;
        var frames = new List<CallerStackFrameDto>(arr.Count);
        foreach (var item in arr)
        {
            if (item is not JsonObject o || !TryNonEmptyStr(o, "routine_name", out var rn) || !Wave8SupervisionFormatter.IsSafeText(rn, 128) ||
                !TryUlong(o["block_pc"], out ulong bpc) || bpc > uint.MaxValue ||
                !TryUlong(o["decl_depth"], out ulong dd) || dd > uint.MaxValue ||
                !TryBool(o, "is_isr", out bool isr) || !TryBool(o, "interrupted_burst", out bool ib) ||
                o["span"] is not JsonObject so || TryReadSourceSpan(so) is not { } sp) return null;
            frames.Add(new CallerStackFrameDto(rn, (uint)bpc, (uint)dd, isr, ib, sp));
        }
        return new CallerStackDto(pid, ost, (uint)pc, frames);
    }

    public static IReadOnlyList<InterruptTableEntryDto>? TryReadInterruptTable(JsonObject? p)
    {
        if (p is null || !IsPayloadOk(p) || p["entries"] is not JsonArray arr || arr.Count > 64) return null;
        var list = new List<InterruptTableEntryDto>(arr.Count);
        foreach (var item in arr)
        {
            if (item is not JsonObject o || !TryUlong(o["priority"], out ulong pr) || pr > byte.MaxValue ||
                !TryUlong(o["in_pin"], out ulong pin) || pin is < 1 or > 64 ||
                !TryBool(o, "edge_val", out bool ev) || !TryBool(o, "armed", out bool arm) ||
                !TryBool(o, "last_pin_level", out bool lpl) || !TryUlong(o["decl_depth"], out ulong dd) || dd > uint.MaxValue ||
                !TryNonEmptyStr(o, "isr_subroutine", out var sub) || !Wave8SupervisionFormatter.IsSafeText(sub, 128) ||
                o["decl_span"] is not JsonObject so || TryReadSourceSpan(so) is not { } sp) return null;
            list.Add(new InterruptTableEntryDto((byte)pr, (ushort)pin, ev, arm, lpl, (uint)dd, sub, sp));
        }
        return list;
    }

    public static DigitalIoBankDto? TryReadDigitalIoBank(JsonObject? p)
        => (p is not null && IsPayloadOk(p) && TryUlong(p["digital_in_mask64"], out ulong din) &&
            TryUlong(p["digital_out_mask64"], out ulong dout) && TryUlong(p["robot_out_mask64"], out ulong rout) &&
            TryUlong(p["submit_owned_out_mask64"], out ulong sown) && TryUlong(p["submit_out_values_mask64"], out ulong sval) &&
            TryNonEmptyStr(p, "submit_state", out var sst) && sst is ("DESELECTED" or "RUNNING" or "STOPPED" or "ERROR_STATE"))
            ? new DigitalIoBankDto(din, dout, rout, sown, sval, sst) : null;

    public static DigitalOutputUpdatedDto? TryReadDigitalOutputUpdated(JsonObject? p)
        => (p is not null && IsPayloadOk(p) && TryNonNegInt(p, "pin", out int pin) && pin is >= 1 and <= 64 &&
            TryBool(p, "value", out bool val) && TryUlong(p["digital_out_mask64"], out ulong mask))
            ? new DigitalOutputUpdatedDto(pin, val, mask) : null;

    public static HmiUserRoleWire? TryReadUserRoleSwitched(JsonObject? p)
        => (p is not null && IsPayloadOk(p) && TryNonEmptyStr(p, "user_role", out var rs) && TryParseUserRole(rs, out var role)) ? role : null;

    public static ControllerBackupCreatedDto? TryReadControllerBackupCreated(JsonObject? p)
        => (p is not null && IsPayloadOk(p) && TryNonEmptyStr(p, "backup_id", out var bid) && ScanSupervisionFormatter.IsSafeNonBaseId(bid, true) &&
            TryStr(p, "snapshot_sha256", out var ssha) && DataFlywheelFormatter.IsValidSha256(ssha) &&
            TryStr(p, "manifest_sha256", out var msha) && DataFlywheelFormatter.IsValidSha256(msha))
            ? new ControllerBackupCreatedDto(bid, ssha, msha) : null;

    public static ControllerBackupRestoredDto? TryReadControllerBackupRestored(JsonObject? p)
        => (p is not null && IsPayloadOk(p) && TryNonEmptyStr(p, "backup_id", out var bid) && ScanSupervisionFormatter.IsSafeNonBaseId(bid, true) &&
            TryStr(p, "snapshot_sha256", out var ssha) && DataFlywheelFormatter.IsValidSha256(ssha) && TryBool(p, "restored", out bool r))
            ? new ControllerBackupRestoredDto(bid, ssha, r) : null;

    private static bool IsBstepArrow(string s)
        => s is "HIDDEN" or "READY_AT_LINE" or "ACTIVE_RETRACING" or "BLOCKED_BCO_REQUIRED";
    private static bool IsOrchState(string s)
        => s is "IDLE" or "LOADED_BCO_REQUIRED" or "READY" or "RUNNING_BURST" or "WAITING_IO" or "PAUSED" or "ISR_BRAKING" or "ISR_ACTIVE" or "COMPLETED" or "FAULTED";
    private static bool IsStepMode(string s) => s is "GO" or "MSTEP" or "ISTEP" or "BSTEP";
}

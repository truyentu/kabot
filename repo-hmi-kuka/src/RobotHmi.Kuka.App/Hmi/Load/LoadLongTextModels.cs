using System.Collections.Immutable;
using System.Globalization;
using System.Text.Json;
using System.Text.Json.Nodes;

namespace RobotController.UI.Hmi.Load;

public enum LoadLongTextVariant
{
    Payload,
    Supplementary,
    LongTexts
}

public enum LongTextSubTab
{
    Export,
    Import
}

public enum LoadEditState
{
    Draft,
    Validated,
    Requested,
    Accepted,
    Complete,
    Rejected,
    Unknown
}

public sealed record LoadValidationError(string Field, string Message);

public sealed record LoadChoiceOption(string Code, string Label)
{
    public override string ToString() => Label;
}

public sealed record LoadInertiaValues(
    double MassKg,
    double CogXMm,
    double CogYMm,
    double CogZMm,
    double InertiaADeg,
    double InertiaBDeg,
    double InertiaCDeg,
    double InertiaJxKgm2,
    double InertiaJyKgm2,
    double InertiaJzKgm2);

public sealed record OldcPolicyValues(
    bool Enabled,
    string OverloadReaction,
    string UnderloadReaction,
    string LdcResult,
    string? NullframeOverloadRule,
    string? NullframeUnderloadRule,
    string? NullframeNote);

public sealed record ToolLoadItemSnapshot(
    string ToolId,
    string ToolName,
    bool ReadOnly,
    double TcpX,
    double TcpY,
    double TcpZ,
    double TcpA,
    double TcpB,
    double TcpC,
    bool LoadKnown,
    string Provenance,
    bool AdvisoryOverRated,
    LoadInertiaValues? Params,
    OldcPolicyValues Oldc)
{
    public string DisplayLabel => ReadOnly
        ? $"{ToolId} · {ToolName} (locked)"
        : $"{ToolId} · {ToolName}";

    public string TcpSummary => $"TCP kept: {TcpX:0.##}/{TcpY:0.##}/{TcpZ:0.##} mm";
}

public sealed record SupplementaryLoadItemSnapshot(
    string MountAxis,
    string ReferenceFrame,
    bool PostureDefinitionOnly,
    bool LoadKnown,
    string Provenance,
    LoadInertiaValues? Params)
{
    public string ButtonCaption => LoadKnown && Params != null
        ? $"{MountAxis} ({Params.MassKg:0.00} kg)"
        : $"{MountAxis} (UNSET —)";
}

public sealed record LoadCapabilitiesSnapshot(
    bool ConfigSimOnly,
    double RatedPayloadKg,
    string InertiaUnit,
    bool InertiaUnitProposal,
    bool KukaLoadSignoffVerified,
    bool LoadDeterminationSupported,
    bool DynamicTorqueModelActive,
    bool Stop2BrakingSupported,
    bool LdcLoaded,
    bool KrlLdcRuntimeSyntaxSupported,
    bool ToolDefaultIsHardwareNullframe);

public sealed record LoadDataSnapshot(
    string Adapter,
    bool Initialized,
    string Error,
    long Version,
    string Revision,
    string ModelId,
    double RatedPayloadKg,
    IReadOnlyList<ToolLoadItemSnapshot> Tools,
    IReadOnlyList<SupplementaryLoadItemSnapshot> SupplementaryLoads,
    LoadInertiaValues RobotDefault,
    LoadInertiaValues SupplementaryDefault,
    LoadCapabilitiesSnapshot Capabilities)
{
    public static LoadDataSnapshot? TryRead(JsonElement facts)
    {
        if (!facts.TryGetProperty("load_data", out var root) || root.ValueKind != JsonValueKind.Object)
            return null;
        try
        {
            var rev = root.GetProperty("revision").GetString() ?? "";
            if (rev.Length != 64 || !rev.All(Uri.IsHexDigit)) return null;

            var tools = new List<ToolLoadItemSnapshot>();
            foreach (var t in root.GetProperty("tools").EnumerateArray())
            {
                var loadKnown = t.GetProperty("load_known").GetBoolean();
                var oldcEl = t.GetProperty("oldc");
                string? nfOver = null, nfUnder = null, nfNote = null;
                if (oldcEl.TryGetProperty("nullframe_source_rule", out var nf) && nf.ValueKind == JsonValueKind.Object)
                {
                    nfOver = nf.TryGetProperty("overload_reaction", out var o) ? o.GetString() : null;
                    nfUnder = nf.TryGetProperty("underload_reaction", out var u) ? u.GetString() : null;
                    nfNote = nf.TryGetProperty("note", out var n) ? n.GetString() : null;
                }
                var oldc = new OldcPolicyValues(
                    oldcEl.GetProperty("enabled").GetBoolean(),
                    oldcEl.GetProperty("overload_reaction").GetString() ?? "#NONE",
                    oldcEl.GetProperty("underload_reaction").GetString() ?? "#NONE",
                    oldcEl.GetProperty("ldc_result").GetString() ?? "#NONE",
                    nfOver, nfUnder, nfNote);

                var tcpXyz = ReadVec3(t.GetProperty("tcp_xyz_mm"));
                var tcpAbc = ReadVec3(t.GetProperty("tcp_abc_deg"));
                tools.Add(new ToolLoadItemSnapshot(
                    t.GetProperty("tool_id").GetString() ?? "",
                    t.GetProperty("tool_name").GetString() ?? "",
                    t.GetProperty("read_only").GetBoolean(),
                    tcpXyz[0], tcpXyz[1], tcpXyz[2],
                    tcpAbc[0], tcpAbc[1], tcpAbc[2],
                    loadKnown,
                    t.GetProperty("provenance").GetString() ?? "UNSET",
                    t.TryGetProperty("advisory_over_rated", out var adv) && adv.GetBoolean(),
                    loadKnown ? ReadParams(t) : null,
                    oldc));
            }

            var supps = new List<SupplementaryLoadItemSnapshot>();
            foreach (var s in root.GetProperty("supplementary_loads").EnumerateArray())
            {
                var loadKnown = s.GetProperty("load_known").GetBoolean();
                supps.Add(new SupplementaryLoadItemSnapshot(
                    s.GetProperty("mount_axis").GetString() ?? "",
                    s.GetProperty("reference_frame").GetString() ?? "",
                    !s.TryGetProperty("posture_definition_only", out var pdo) || pdo.GetBoolean(),
                    loadKnown,
                    s.GetProperty("provenance").GetString() ?? "UNSET",
                    loadKnown ? ReadParams(s) : null));
            }

            var rDef = ReadParams(root.GetProperty("robot_default"));
            var sDef = ReadParams(root.GetProperty("supplementary_default"));
            if (rDef == null || sDef == null) return null;

            var cap = root.GetProperty("capabilities");
            var caps = new LoadCapabilitiesSnapshot(
                cap.TryGetProperty("config_sim_only", out var c1) && c1.GetBoolean(),
                cap.TryGetProperty("rated_payload_kg", out var c2) ? c2.GetDouble() : 10.0,
                cap.TryGetProperty("inertia_unit", out var c3) ? c3.GetString() ?? "kg*m^2" : "kg*m^2",
                cap.TryGetProperty("inertia_unit_proposal", out var c4) && c4.GetBoolean(),
                cap.TryGetProperty("kuka_load_signoff_verified", out var c5) && c5.GetBoolean(),
                cap.TryGetProperty("load_determination_supported", out var c6) && c6.GetBoolean(),
                cap.TryGetProperty("dynamic_torque_model_active", out var c7) && c7.GetBoolean(),
                cap.TryGetProperty("stop2_braking_supported", out var c8) && c8.GetBoolean(),
                cap.TryGetProperty("ldc_loaded", out var c9) && c9.GetBoolean(),
                cap.TryGetProperty("krl_ldc_runtime_syntax_supported", out var c10) && c10.GetBoolean(),
                cap.TryGetProperty("tool_default_is_hardware_nullframe", out var c11) && c11.GetBoolean());

            return new LoadDataSnapshot(
                root.TryGetProperty("adapter", out var ad) ? ad.GetString() ?? "CONFIG_SIM" : "CONFIG_SIM",
                root.TryGetProperty("initialized", out var init) && init.GetBoolean(),
                root.TryGetProperty("error", out var err) ? err.GetString() ?? "" : "",
                root.GetProperty("version").GetInt64(),
                rev,
                root.TryGetProperty("model_id", out var mid) ? mid.GetString() ?? "" : "",
                root.TryGetProperty("rated_payload_kg", out var rp) ? rp.GetDouble() : 10.0,
                tools,
                supps,
                rDef,
                sDef,
                caps);
        }
        catch (Exception ex) when (ex is KeyNotFoundException or InvalidOperationException or FormatException)
        {
            return null;
        }
    }

    private static double[] ReadVec3(JsonElement el)
    {
        if (el.ValueKind != JsonValueKind.Array || el.GetArrayLength() != 3) return [0, 0, 0];
        return [el[0].GetDouble(), el[1].GetDouble(), el[2].GetDouble()];
    }

    private static LoadInertiaValues? ReadParams(JsonElement el)
    {
        if (!el.TryGetProperty("mass_kg", out var m) || m.ValueKind != JsonValueKind.Number) return null;
        var mass = m.GetDouble();
        var cog = ReadVec3(el.GetProperty("cog_mm"));
        var abc = ReadVec3(el.GetProperty("inertia_abc_deg"));
        var j = ReadVec3(el.GetProperty("inertia_j_kgm2"));
        if (!double.IsFinite(mass) || cog.Any(v => !double.IsFinite(v)) ||
            abc.Any(v => !double.IsFinite(v)) || j.Any(v => !double.IsFinite(v)))
            return null;
        return new LoadInertiaValues(mass, cog[0], cog[1], cog[2], abc[0], abc[1], abc[2], j[0], j[1], j[2]);
    }
}

public sealed record LongTextTargetOption(string Id, string Label, bool Available, string Reason)
{
    public string DisplayLabel => Available ? Label : $"{Label} — UNAVAILABLE";
    public override string ToString() => DisplayLabel;
}

public sealed record LongTextCatalogRow(string Category, int Index, string R11Owner, string? En, string? De, string? Vi)
{
    public string KeyText => $"{Category}[{Index}]";
    public string TextFor(string lang) => lang switch
    {
        "de" => De ?? "—",
        "vi" => Vi ?? "—",
        _ => En ?? "—"
    };
}

public sealed record LongTextCatalogPreviewRow(string Category, int Index, string EnText, string SelectedText, string R11Owner);

public sealed record LongTextDiffRow(string Category, int Index, string Language, string Action, string? CurrentText, string? IncomingText)
{
    public string KeyText => $"{Category}[{Index}] ({Language})";
    public string CurrentDisplay => string.IsNullOrEmpty(CurrentText) ? "—" : CurrentText;
    public string IncomingDisplay => string.IsNullOrEmpty(IncomingText) ? "—" : IncomingText;
}

public sealed record LongTextImportPreview(
    string CatalogRevision,
    string PreviewToken,
    string RelativePath,
    string FileSha256,
    string Language,
    string Format,
    bool DeleteExisting,
    bool RequiresDeleteConfirmation,
    int ExistingScopeCount,
    int IncomingCount,
    int OverwriteCount,
    int AddCount,
    int RetainCount,
    int DeleteCount,
    IReadOnlyList<LongTextDiffRow> DiffRows)
{
    public int NetRemoved => Math.Max(0, DeleteCount - IncomingCount);

    public static LongTextImportPreview? TryRead(JsonElement el)
    {
        if (el.ValueKind != JsonValueKind.Object || !el.TryGetProperty("valid", out var v) || v.ValueKind != JsonValueKind.True)
            return null;
        try
        {
            var rows = new List<LongTextDiffRow>();
            if (el.TryGetProperty("diff_rows", out var arr) && arr.ValueKind == JsonValueKind.Array)
            {
                foreach (var r in arr.EnumerateArray())
                {
                    rows.Add(new LongTextDiffRow(
                        r.GetProperty("category").GetString() ?? "",
                        r.GetProperty("index").GetInt32(),
                        r.GetProperty("language").GetString() ?? "",
                        r.GetProperty("action").GetString() ?? "",
                        r.TryGetProperty("current_text", out var ct) && ct.ValueKind == JsonValueKind.String ? ct.GetString() : null,
                        r.TryGetProperty("incoming_text", out var it) && it.ValueKind == JsonValueKind.String ? it.GetString() : null));
                }
            }
            return new LongTextImportPreview(
                el.GetProperty("catalog_revision").GetString() ?? "",
                el.GetProperty("preview_token").GetString() ?? "",
                el.GetProperty("relative_path").GetString() ?? "",
                el.GetProperty("file_sha256").GetString() ?? "",
                el.GetProperty("language").GetString() ?? "",
                el.GetProperty("format").GetString() ?? "",
                el.GetProperty("delete_existing").GetBoolean(),
                el.GetProperty("requires_delete_confirmation").GetBoolean(),
                el.GetProperty("existing_scope_count").GetInt32(),
                el.GetProperty("incoming_count").GetInt32(),
                el.GetProperty("overwrite_count").GetInt32(),
                el.GetProperty("add_count").GetInt32(),
                el.GetProperty("retain_count").GetInt32(),
                el.GetProperty("delete_count").GetInt32(),
                rows);
        }
        catch (Exception ex) when (ex is KeyNotFoundException or InvalidOperationException or FormatException)
        {
            return null;
        }
    }
}

public sealed record LongTextExportResult(string Target, string FileName, string RelativePath, string Language, string Format, int RowCount, string FileSha256);
public sealed record LongTextImportSummary(string Source, string FileName, string RelativePath, string Language, string Format, bool DeleteExisting, string FileSha256, int IncomingCount, int OverwriteCount, int AddCount, int RetainCount, int DeleteCount);

public sealed record LongTextCapabilitiesSnapshot(
    bool ConfigSimOnly,
    bool IoBitsMutated,
    bool R11SimMapUntouched,
    bool UsbAvailable,
    bool NetworkAvailable,
    string SandboxDir);

public sealed record LongTextSnapshot(
    string Adapter,
    bool Initialized,
    string Error,
    long Version,
    string Revision,
    IReadOnlyList<string> Languages,
    IReadOnlyDictionary<string, int> LocaleCounts,
    IReadOnlyList<LongTextTargetOption> Targets,
    IReadOnlyList<string> ExchangeFiles,
    IReadOnlyList<LongTextCatalogRow> Catalog,
    LongTextExportResult? LastExport,
    LongTextImportSummary? LastImport,
    LongTextCapabilitiesSnapshot Capabilities)
{
    public static LongTextSnapshot? TryRead(JsonElement facts)
    {
        if (!facts.TryGetProperty("long_texts", out var root) || root.ValueKind != JsonValueKind.Object)
            return null;
        try
        {
            var rev = root.GetProperty("revision").GetString() ?? "";
            if (rev.Length != 64 || !rev.All(Uri.IsHexDigit)) return null;

            var langs = root.GetProperty("languages").EnumerateArray().Select(e => e.GetString() ?? "").Where(s => s != "").ToArray();
            var counts = new Dictionary<string, int>(StringComparer.Ordinal);
            if (root.TryGetProperty("locale_counts", out var lc) && lc.ValueKind == JsonValueKind.Object)
            {
                foreach (var p in lc.EnumerateObject()) counts[p.Name] = p.Value.GetInt32();
            }

            var targets = new List<LongTextTargetOption>();
            foreach (var t in root.GetProperty("targets").EnumerateArray())
            {
                targets.Add(new LongTextTargetOption(
                    t.GetProperty("id").GetString() ?? "",
                    t.GetProperty("label").GetString() ?? "",
                    t.GetProperty("available").GetBoolean(),
                    t.TryGetProperty("reason", out var r) ? r.GetString() ?? "" : ""));
            }

            var files = root.TryGetProperty("exchange_files", out var ef) && ef.ValueKind == JsonValueKind.Array
                ? ef.EnumerateArray().Select(e => e.GetString() ?? "").Where(s => s != "").ToArray()
                : [];

            var catalog = new List<LongTextCatalogRow>();
            foreach (var row in root.GetProperty("catalog").EnumerateArray())
            {
                var lbl = row.GetProperty("labels");
                catalog.Add(new LongTextCatalogRow(
                    row.GetProperty("category").GetString() ?? "",
                    row.GetProperty("index").GetInt32(),
                    row.TryGetProperty("r11_owner", out var own) ? own.GetString() ?? "" : "",
                    lbl.TryGetProperty("en", out var en) && en.ValueKind == JsonValueKind.String ? en.GetString() : null,
                    lbl.TryGetProperty("de", out var de) && de.ValueKind == JsonValueKind.String ? de.GetString() : null,
                    lbl.TryGetProperty("vi", out var vi) && vi.ValueKind == JsonValueKind.String ? vi.GetString() : null));
            }

            LongTextExportResult? lastExp = null;
            if (root.TryGetProperty("last_export", out var le) && le.ValueKind == JsonValueKind.Object)
            {
                lastExp = new LongTextExportResult(
                    le.GetProperty("target").GetString() ?? "",
                    le.GetProperty("file_name").GetString() ?? "",
                    le.GetProperty("relative_path").GetString() ?? "",
                    le.GetProperty("language").GetString() ?? "",
                    le.GetProperty("format").GetString() ?? "",
                    le.GetProperty("row_count").GetInt32(),
                    le.GetProperty("file_sha256").GetString() ?? "");
            }

            LongTextImportSummary? lastImp = null;
            if (root.TryGetProperty("last_import", out var li) && li.ValueKind == JsonValueKind.Object)
            {
                lastImp = new LongTextImportSummary(
                    li.GetProperty("source").GetString() ?? "",
                    li.GetProperty("file_name").GetString() ?? "",
                    li.GetProperty("relative_path").GetString() ?? "",
                    li.GetProperty("language").GetString() ?? "",
                    li.GetProperty("format").GetString() ?? "",
                    li.GetProperty("delete_existing").GetBoolean(),
                    li.GetProperty("file_sha256").GetString() ?? "",
                    li.GetProperty("incoming_count").GetInt32(),
                    li.GetProperty("overwrite_count").GetInt32(),
                    li.GetProperty("add_count").GetInt32(),
                    li.GetProperty("retain_count").GetInt32(),
                    li.GetProperty("delete_count").GetInt32());
            }

            var cap = root.GetProperty("capabilities");
            var caps = new LongTextCapabilitiesSnapshot(
                cap.TryGetProperty("config_sim_only", out var c1) && c1.GetBoolean(),
                cap.TryGetProperty("io_bits_mutated", out var c2) && c2.GetBoolean(),
                cap.TryGetProperty("r11_sim_map_untouched", out var c3) && c3.GetBoolean(),
                cap.TryGetProperty("usb_available", out var c4) && c4.GetBoolean(),
                cap.TryGetProperty("network_available", out var c5) && c5.GetBoolean(),
                cap.TryGetProperty("sandbox_dir", out var c6) ? c6.GetString() ?? "HmiLongTexts/exchange" : "HmiLongTexts/exchange");

            return new LongTextSnapshot(
                root.TryGetProperty("adapter", out var ad) ? ad.GetString() ?? "CONFIG_SIM" : "CONFIG_SIM",
                root.TryGetProperty("initialized", out var init) && init.GetBoolean(),
                root.TryGetProperty("error", out var err) ? err.GetString() ?? "" : "",
                root.GetProperty("version").GetInt64(),
                rev,
                langs,
                counts,
                targets,
                files,
                catalog,
                lastExp,
                lastImp,
                caps);
        }
        catch (Exception ex) when (ex is KeyNotFoundException or InvalidOperationException or FormatException)
        {
            return null;
        }
    }
}

public static class LoadLongTextDocuments
{
    public static JsonElement PayloadTarget(string toolId, bool loadKnown, string provenance, LoadInertiaValues? p, bool oldcEnabled, string overload, string underload)
    {
        var obj = new JsonObject
        {
            ["tool_id"] = toolId,
            ["load_known"] = loadKnown,
            ["provenance"] = loadKnown ? provenance : "UNSET",
            ["oldc"] = new JsonObject
            {
                ["enabled"] = oldcEnabled,
                ["overload_reaction"] = overload,
                ["underload_reaction"] = underload
            }
        };
        if (loadKnown && p != null)
        {
            obj["mass_kg"] = p.MassKg;
            obj["cog_mm"] = new JsonArray(p.CogXMm, p.CogYMm, p.CogZMm);
            obj["inertia_abc_deg"] = new JsonArray(p.InertiaADeg, p.InertiaBDeg, p.InertiaCDeg);
            obj["inertia_j_kgm2"] = new JsonArray(p.InertiaJxKgm2, p.InertiaJyKgm2, p.InertiaJzKgm2);
        }
        return JsonDocument.Parse(obj.ToJsonString()).RootElement.Clone();
    }

    public static JsonElement SupplementaryTarget(string axis, bool loadKnown, string provenance, LoadInertiaValues? p)
    {
        var obj = new JsonObject
        {
            ["mount_axis"] = axis,
            ["load_known"] = loadKnown,
            ["provenance"] = loadKnown ? provenance : "UNSET"
        };
        if (loadKnown && p != null)
        {
            obj["mass_kg"] = p.MassKg;
            obj["cog_mm"] = new JsonArray(p.CogXMm, p.CogYMm, p.CogZMm);
            obj["inertia_abc_deg"] = new JsonArray(p.InertiaADeg, p.InertiaBDeg, p.InertiaCDeg);
            obj["inertia_j_kgm2"] = new JsonArray(p.InertiaJxKgm2, p.InertiaJyKgm2, p.InertiaJzKgm2);
        }
        return JsonDocument.Parse(obj.ToJsonString()).RootElement.Clone();
    }

    public static bool ParamsMatch(LoadInertiaValues? a, LoadInertiaValues? b)
    {
        if (a == null && b == null) return true;
        if (a == null || b == null) return false;
        return Math.Abs(a.MassKg - b.MassKg) < 1e-9 &&
               Math.Abs(a.CogXMm - b.CogXMm) < 1e-9 &&
               Math.Abs(a.CogYMm - b.CogYMm) < 1e-9 &&
               Math.Abs(a.CogZMm - b.CogZMm) < 1e-9 &&
               Math.Abs(a.InertiaADeg - b.InertiaADeg) < 1e-9 &&
               Math.Abs(a.InertiaBDeg - b.InertiaBDeg) < 1e-9 &&
               Math.Abs(a.InertiaCDeg - b.InertiaCDeg) < 1e-9 &&
               Math.Abs(a.InertiaJxKgm2 - b.InertiaJxKgm2) < 1e-9 &&
               Math.Abs(a.InertiaJyKgm2 - b.InertiaJyKgm2) < 1e-9 &&
               Math.Abs(a.InertiaJzKgm2 - b.InertiaJzKgm2) < 1e-9;
    }
}

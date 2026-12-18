using System.Globalization;
using System.IO;
using System.Text;
using System.Text.Json;

namespace RobotController.UI.Hmi.Logbook;

/// <summary>Real ZMQ IPC transactions and JSON parsing for Logbook v2 (UI08-LOG-R11 B02).</summary>
public sealed partial class LogbookV2ViewModel
{
    public void ApplyLogbookJson(JsonElement lb)
    {
        if (lb.TryGetProperty("revision", out var rev))
            _logRevision = rev.GetString() ?? "";
        if (lb.TryGetProperty("entries", out var arr)
            && arr.ValueKind == JsonValueKind.Array)
        {
            Entries.Clear();
            foreach (var e in arr.EnumerateArray())
            {
                var seq = e.TryGetProperty("sequence", out var sq)
                    ? (sq.TryGetInt64(out var s64) ? s64 : (long)sq.GetUInt64()) : 0L;
                Entries.Add(new LogbookEntry(
                    seq,
                    e.TryGetProperty("kuka_time", out var kt) ? kt.GetString() ?? "" : "",
                    e.TryGetProperty("filter_type", out var ft) ? ft.GetString() ?? "" : "",
                    e.TryGetProperty("filter_class", out var fc) ? fc.GetString() ?? "" : "",
                    e.TryGetProperty("module", out var md) ? md.GetString() ?? "" : "",
                    e.TryGetProperty("message_number", out var mn) && mn.TryGetInt32(out var mni) ? mni : 0,
                    e.TryGetProperty("entry_text", out var et) ? et.GetString() ?? "" : "",
                    e.TryGetProperty("source_session", out var ss) ? ss.GetString() ?? "" : ""));
            }
        }
        if (lb.TryGetProperty("overrun", out var ov) && ov.ValueKind == JsonValueKind.Object)
        {
            Overrun.HasOverrun = ov.TryGetProperty("has_overrun", out var ho) && ho.ValueKind == JsonValueKind.True;
            Overrun.GrayIndicator = ov.TryGetProperty("gray_indicator", out var gi) && gi.ValueKind == JsonValueKind.True;
            if (ov.TryGetProperty("evicted_count", out var ec) && ec.TryGetInt32(out var ecv)) Overrun.EvictedCount = ecv;
            if (ov.TryGetProperty("first_evicted_seq", out var fe) && fe.TryGetInt64(out var fev)) Overrun.FirstEvictedSeq = fev;
            if (ov.TryGetProperty("last_evicted_seq", out var le) && le.TryGetInt64(out var lev)) Overrun.LastEvictedSeq = lev;
        }
        var cfgEl = lb.TryGetProperty("configuration", out var cfgA)
            ? cfgA
            : lb.TryGetProperty("config", out var cfgB) ? cfgB : default;
        if (cfgEl.ValueKind == JsonValueKind.Object)
        {
            if (cfgEl.TryGetProperty("apply_filter_on_export", out var af))
                Config.ApplyFilterOnExport = af.ValueKind == JsonValueKind.True;
            if (cfgEl.TryGetProperty("export_filename", out var ef))
                Config.ExportFilename = ef.GetString() ?? "Logbuch.txt";
            if (cfgEl.TryGetProperty("show_messages_after_buffer_overrun", out var sm))
                Config.ShowMessagesAfterBufferOverrun = sm.ValueKind == JsonValueKind.True;
            if (cfgEl.TryGetProperty("max_entries", out var me) && me.TryGetInt32(out var mev))
                Config.MaxEntries = mev;
        }
        if (lb.TryGetProperty("filter", out var fl) && fl.ValueKind == JsonValueKind.Object)
        {
            if (fl.TryGetProperty("user_defined_mode", out var ud))
                Filter.UserDefinedMode = ud.ValueKind == JsonValueKind.True;
            if (fl.TryGetProperty("active_types", out var at) && at.ValueKind == JsonValueKind.Array)
            {
                Filter.ConfirmedTypes.Clear();
                foreach (var t in at.EnumerateArray())
                    if (t.GetString() is { } s) Filter.ConfirmedTypes.Add(s);
                if (!Filter.Dirty) Filter.DraftTypes = new(Filter.ConfirmedTypes);
            }
            if (fl.TryGetProperty("active_classes", out var ac) && ac.ValueKind == JsonValueKind.Array)
            {
                Filter.ConfirmedClasses.Clear();
                foreach (var c in ac.EnumerateArray())
                    if (c.GetString() is { } s) Filter.ConfirmedClasses.Add(s);
                if (!Filter.Dirty) Filter.DraftClasses = new(Filter.ConfirmedClasses);
            }
        }
    }

    private async Task ExecuteUpdateAsync()
    {
        if (Busy || !Connected || !Fresh) return;
        Busy = true; Refresh();
        try
        {
            var res = await _session.Runtime.SendAsync("LOGBOOK_V2_SYNC", syncAfter: false);
            var lb = res.TryGetProperty("logbook_v2", out var inner)
                && inner.ValueKind == JsonValueKind.Object ? inner : res;
            ApplyLogbookJson(lb);
            Notice = $"LOGBOOK_V2_SYNC fresh · {VisibleEntries.Count} visible / {Entries.Count} persisted";
        }
        catch (Exception ex) { Notice = ex.Message; }
        finally { Busy = false; Refresh(); }
    }

    private async Task ExecuteSaveFilterAsync()
    {
        if (Busy || !Connected || !Fresh) return;
        Busy = true; Refresh();
        try
        {
            var res = await _session.Runtime.SendAsync(
                "LOGBOOK_V2_FILTER_SAVE",
                new()
                {
                    ["expected_revision"] = _logRevision,
                    ["user_defined_mode"] = Filter.UserDefinedMode,
                    ["active_types"] = Filter.DraftTypes.ToArray(),
                    ["active_classes"] = Filter.DraftClasses.ToArray()
                },
                syncAfter: true);
            Filter.Dirty = false;
            ApplyLogbookJson(res);
            _logTab = "Log";
            Notice = $"LOGBOOK_V2_FILTER_SAVE persisted · rev {_logRevision}";
        }
        catch (Exception ex) { Notice = ex.Message; }
        finally { Busy = false; Refresh(); }
    }

    private async Task ExecuteSaveFilterModeAsync(bool userDefinedMode)
    {
        if (Busy || !Connected || !Fresh) return;
        Busy = true; Refresh();
        try
        {
            var res = await _session.Runtime.SendAsync(
                "LOGBOOK_V2_FILTER_SAVE",
                new()
                {
                    ["expected_revision"] = _logRevision,
                    ["user_defined_mode"] = userDefinedMode,
                    ["active_types"] = Filter.ConfirmedTypes.ToArray(),
                    ["active_classes"] = Filter.ConfirmedClasses.ToArray()
                },
                syncAfter: true);
            ApplyLogbookJson(res);
            Notice = $"Filter mode set to {(userDefinedMode ? "User-defined" : "All")}";
        }
        catch (Exception ex) { Notice = ex.Message; }
        finally { Busy = false; Refresh(); }
    }

    private async Task ExecuteSaveConfigAsync()
    {
        if (Busy || !ConfigDialogOpen) return;
        if (!IsExpertT1) { ConfigDraft.Error = "Expert + T1 required"; Refresh(); return; }
        var fnV = LogbookV2Validation.ValidateExportFilename(ConfigDraft.ExportFilename);
        if (!fnV.Ok) { ConfigDraft.Error = fnV.Error; Refresh(); return; }
        if (!int.TryParse(ConfigDraft.MaxEntriesText, NumberStyles.Integer,
                CultureInfo.InvariantCulture, out var maxEntries))
        {
            ConfigDraft.Error = "Max entries must be an integer between 10 and 10000";
            Refresh();
            return;
        }
        var maxV = LogbookV2Validation.ValidateMaxEntries(maxEntries);
        if (!maxV.Ok) { ConfigDraft.Error = maxV.Error; Refresh(); return; }
        ConfigDraft.Error = null;
        Busy = true; Refresh();
        try
        {
            var res = await _session.Runtime.SendAsync(
                "LOGBOOK_V2_CONFIG_SAVE",
                new()
                {
                    ["expected_revision"] = _logRevision,
                    ["apply_filter_on_export"] = ConfigDraft.ApplyFilterOnExport,
                    ["export_filename"] = ConfigDraft.ExportFilename,
                    ["show_messages_after_buffer_overrun"] = ConfigDraft.ShowMessagesAfterBufferOverrun,
                    ["max_entries"] = maxEntries
                },
                syncAfter: true);
            ApplyLogbookJson(res);
            ConfigDialogOpen = false;
            DialogOpen = false;
            Notice = $"LOGBOOK_V2_CONFIG_SAVE persisted · rev {_logRevision}";
        }
        catch (Exception ex) { ConfigDraft.Error = ex.Message; Notice = ex.Message; }
        finally { Busy = false; Refresh(); }
    }

    private async Task ExecuteExportAsync()
    {
        if (Busy || !Connected || !Fresh || DialogOpen) return;
        var fnV = LogbookV2Validation.ValidateExportFilename(Config.ExportFilename);
        if (!fnV.Ok) { Notice = fnV.Error; Refresh(); return; }
        Busy = true; Refresh();
        try
        {
            var res = await _session.Runtime.SendAsync(
                "LOGBOOK_V2_EXPORT_TXT",
                new() { ["export_filename"] = Config.ExportFilename },
                syncAfter: false);
            var exportPath = res.TryGetProperty("export_path", out var ep) ? ep.GetString() ?? "" : "";
            var exportedCount = res.TryGetProperty("exported_count", out var ec) && ec.TryGetInt32(out var eci) ? eci : 0;
            var revision = res.TryGetProperty("revision", out var rv) ? rv.GetString() ?? _logRevision : _logRevision;
            var previewText = !string.IsNullOrEmpty(exportPath) && File.Exists(exportPath)
                ? File.ReadAllText(exportPath)
                : FormatFallbackPreview();
            ExportReceipt = new LogbookExportReceipt
            {
                ExportPath = exportPath,
                ExportedCount = exportedCount,
                ApplyFilter = Config.ApplyFilterOnExport,
                Revision = revision,
                PreviewText = previewText
            };
            DialogOpen = true;
            Notice = $"LOGBOOK_V2_EXPORT_TXT wrote {exportedCount} entries to {Config.ExportFilename}";
        }
        catch (Exception ex) { Notice = ex.Message; }
        finally { Busy = false; Refresh(); }
    }

    private string FormatFallbackPreview()
    {
        var source = Config.ApplyFilterOnExport ? VisibleEntries : (IReadOnlyList<LogbookEntry>)Entries;
        var sb = new StringBuilder();
        sb.AppendLine("# KUKA Logbook Export (KSS 8.3 13.1.2-13.1.4)");
        if (Config.ShowMessagesAfterBufferOverrun && Overrun.HasOverrun)
            sb.AppendLine($"[BUFFER_OVERRUN_GRAY] Evicted sequences {Overrun.FirstEvictedSeq}..{Overrun.LastEvictedSeq} (count={Overrun.EvictedCount}) before retained messages");
        foreach (var e in source)
            sb.AppendLine($"#{e.Sequence}\t{e.KukaTime}\t{e.FilterType}\t{e.FilterClass}\t{e.Module}\t{e.MessageNumber}\t{e.EntryText}");
        return sb.ToString();
    }
}

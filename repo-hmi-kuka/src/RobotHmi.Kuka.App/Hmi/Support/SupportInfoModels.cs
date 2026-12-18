using System.Text.Json;

namespace RobotController.UI.Hmi.Support;

public sealed record SupportChecklistRow(string Field, string Value, string Source);

public sealed record CycleTimingRow(
    string Domain, string TotalWin, string MinUs, string MedianUs,
    string P95Us, string P99Us, string MaxUs,
    string JitterP99, string MaxWork, string Overruns);

public sealed record SupportInfo(
    string CoreVersion, string UiVersion,
    string ProtocolVersion, int ProtocolMajor, int ProtocolMinor, int HmiApi,
    string DriverName, bool SimulationMode, string ModelId,
    string ActiveToolId, string ActiveToolRevision,
    string ActiveBaseId, string ActiveBaseRevision,
    string[] ExternalAxes, string HostOs, string KernelVersion,
    string ProIpSummary = "—", string InterruptsSummary = "—")
{
    public static SupportInfo Parse(JsonElement raw)
    {
        var el = raw.TryGetProperty("checklist", out var cl)
            && cl.ValueKind == JsonValueKind.Object ? cl : raw;

        string Str(JsonElement src, string k) =>
            src.TryGetProperty(k, out var v) && v.ValueKind == JsonValueKind.String
                ? v.GetString() ?? "" : "";
        int Int(JsonElement src, string k) =>
            src.TryGetProperty(k, out var v) && v.TryGetInt32(out var n) ? n : 0;
        bool Bool(JsonElement src, string k) =>
            src.TryGetProperty(k, out var v) && v.ValueKind == JsonValueKind.True;

        string[] axes = [];
        if (el.TryGetProperty("external_axes", out var ea))
        {
            if (ea.ValueKind == JsonValueKind.Array)
                axes = ea.EnumerateArray().Select(a => a.GetString() ?? "").ToArray();
            else if (ea.ValueKind == JsonValueKind.Object
                && ea.TryGetProperty("axes", out var axArr)
                && axArr.ValueKind == JsonValueKind.Array)
                axes = axArr.EnumerateArray()
                    .Select(a => a.TryGetProperty("name", out var n) ? n.GetString() ?? "" : a.ToString())
                    .ToArray();
        }

        var hostOs = Str(el, "host_os");
        var kernelVer = Str(el, "kernel_version");
        if (string.IsNullOrEmpty(hostOs)
            && el.TryGetProperty("cycle_timing", out var ct)
            && ct.ValueKind == JsonValueKind.Object
            && ct.TryGetProperty("platform", out var plat)
            && plat.ValueKind == JsonValueKind.Object)
        {
            hostOs = Str(plat, "host_os");
            kernelVer = Str(plat, "kernel_version");
        }

        var proIpSummary = "—";
        if (el.TryGetProperty("pro_ip", out var pip) && pip.ValueKind == JsonValueKind.Object)
        {
            var rName = Str(pip, "name");
            var rPart = string.IsNullOrEmpty(rName)
                ? "Robot: IDLE"
                : $"Robot: {rName}:{Int(pip, "snr")}";
            var sPart = el.TryGetProperty("submit_status", out var ss)
                && ss.ValueKind == JsonValueKind.Object
                && !string.IsNullOrEmpty(Str(ss, "state"))
                ? $" · Submit: {Str(ss, "state")} ({Str(ss, "s_icon_color")})"
                : "";
            proIpSummary = rPart + sPart;
        }

        var intSummary = "—";
        if (el.TryGetProperty("interrupts", out var ints) && ints.ValueKind == JsonValueKind.Object)
            intSummary = $"Robot: {Int(ints, "robot_active_count")}/{Int(ints, "robot_declared_count")} · " +
                $"Submit: {Int(ints, "submit_active_count")}/{Int(ints, "submit_declared_count")}";

        return new(
            Str(el, "core_version"), Str(el, "ui_version"),
            Str(el, "protocol_version"), Int(el, "protocol_major"), Int(el, "protocol_minor"), Int(el, "hmi_api"),
            Str(el, "driver_name"), Bool(el, "simulation_mode"), Str(el, "model_id"),
            Str(el, "active_tool_id"), Str(el, "active_tool_revision"),
            Str(el, "active_base_id"), Str(el, "active_base_revision"),
            axes, hostOs, kernelVer, proIpSummary, intSummary);
    }
}

public sealed record PlatformInfo(
    string HostOs, string KernelVersion,
    bool PreemptRtDetected, bool MlockallActive, bool HardRealtimeCertified)
{
    public static PlatformInfo Parse(JsonElement el)
    {
        string Str(string k) => el.TryGetProperty(k, out var v) ? v.GetString() ?? "" : "";
        bool Bool(string k) => el.TryGetProperty(k, out var v) && v.ValueKind == JsonValueKind.True;
        return new(Str("host_os"), Str("kernel_version"),
            Bool("preempt_rt_detected"), Bool("mlockall_active"),
            Bool("hard_realtime_certified"));
    }
}

public sealed record CycleDomain(
    long TotalCount, long SampleCount, long OverrunCount,
    long MinUs, long MedianUs, long P95Us, long P99Us, long MaxUs,
    long JitterP99Us, long JitterMaxUs, long MaxWorkUs)
{
    public static CycleDomain Parse(JsonElement el)
    {
        long L(string k) => el.TryGetProperty(k, out var v) && v.TryGetInt64(out var n) ? n : 0;
        return new(L("total_count"), L("sample_count"), L("overrun_count"),
            L("min_us"), L("median_us"), L("p95_us"), L("p99_us"), L("max_us"),
            L("jitter_p99_us"), L("jitter_max_us"), L("max_work_us"));
    }
}

public sealed record CycleTimingData(
    long TargetPeriodUs, PlatformInfo Platform,
    CycleDomain ControlCycle, CycleDomain MotionDispatch)
{
    public static CycleTimingData Parse(JsonElement raw)
    {
        var el = raw.TryGetProperty("cycle_timing", out var inner)
            && inner.ValueKind == JsonValueKind.Object ? inner : raw;
        long target = el.TryGetProperty("target_period_us", out var tp) && tp.TryGetInt64(out var t) ? t : 0;
        var platform = el.TryGetProperty("platform", out var p) && p.ValueKind == JsonValueKind.Object
            ? PlatformInfo.Parse(p) : new("Windows", "Windows-NT", false, false, false);
        var cc = el.TryGetProperty("control_cycle", out var c) && c.ValueKind == JsonValueKind.Object
            ? CycleDomain.Parse(c) : new(0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0);
        var md = el.TryGetProperty("motion_dispatch", out var m) && m.ValueKind == JsonValueKind.Object
            ? CycleDomain.Parse(m) : new(0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0);
        return new(target, platform, cc, md);
    }
}

public sealed record BundleFile(string Path, long SizeBytes, string Sha256)
{
    public string ShortSha => Sha256.Length > 16 ? $"{Sha256[..8]}..{Sha256[^4..]}" : Sha256;
}

public sealed record BundleReceipt(
    string BundleId, string BundleDir, string ManifestPath,
    string GeneratedAtUtc, int FileCount, BundleFile[] Files)
{
    public static BundleReceipt Parse(JsonElement el)
    {
        var man = el.TryGetProperty("manifest", out var m) && m.ValueKind == JsonValueKind.Object ? m : el;
        string Str(JsonElement s, string k) => s.TryGetProperty(k, out var v) ? v.GetString() ?? "" : "";
        int Int(JsonElement s, string k) => s.TryGetProperty(k, out var v) && v.TryGetInt32(out var n) ? n : 0;
        var files = man.TryGetProperty("files", out var fa) && fa.ValueKind == JsonValueKind.Array
            ? fa.EnumerateArray().Select(f => new BundleFile(
                f.TryGetProperty("path", out var p) ? p.GetString() ?? "" : "",
                f.TryGetProperty("size_bytes", out var s) && s.TryGetInt64(out var sz) ? sz : 0,
                f.TryGetProperty("sha256", out var h) ? h.GetString() ?? "" : "")).ToArray()
            : [];
        var count = Int(man, "file_count");
        if (count == 0) count = files.Length;
        return new(
            Str(el, "bundle_id"), Str(el, "bundle_dir"), Str(el, "manifest_path"),
            Str(man, "generated_at_utc"), count, files);
    }
}

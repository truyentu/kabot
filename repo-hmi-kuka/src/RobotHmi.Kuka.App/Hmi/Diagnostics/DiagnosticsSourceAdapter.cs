using System.Globalization;
using System.Text.Json;
using RobotController.UI.Hmi.Foundation;

namespace RobotController.UI.Hmi.Diagnostics;

public sealed record DiagnosticMetric(string Name,string Value,string Source);

/// <summary>Read-only observations. No simulated RTT or Linux timing samples are invented.</summary>
public static class DiagnosticsSourceAdapter
{
    public static IReadOnlyList<DiagnosticMetric> Read(
        HmiSessionContext session, IoSnapshotAdapter io, string module,
        double? rtt, bool sameGeneration, int sent, int received, int errors,
        JsonElement? cycleTiming = null)
    {
        var rttText = rtt is { } value
            ? value.ToString("F2", CultureInfo.InvariantCulture) + " ms · "
              + (sameGeneration ? "observed GET" : "cached previous connection")
            : "— · NOT MEASURED";

        if (module == "Cycle timing")
        {
            if (cycleTiming is { } rawCt && rawCt.ValueKind == JsonValueKind.Object)
            {
                var ct = rawCt.TryGetProperty("cycle_timing", out var inner)
                    && inner.ValueKind == JsonValueKind.Object ? inner : rawCt;
                if (ct.TryGetProperty("target_period_us", out _))
                    return ReadCycleTimingB02(ct, rttText);
            }
            return [
                new("Realtime target period", "NOT SET",
                    "Requirement not finalized · BUG#10"),
                new("Linux IPC sample", "NOT MEASURED",
                    "Linux timing workflow not executed"),
                new("Max / jitter / overruns", "— / — / —",
                    "No cycle sample"),
                new("UI / IPC request RTT", rttText,
                    "Not realtime cycle evidence"),
                new("Hardware/controller", "Not commissioned",
                    "No timing guarantee")];
        }

        if (module == "Firmware") return [
            new("Firmware source",
                io.Cached?.Driver ?? "—",
                io.Cached == null ? "UNKNOWN"
                    : io.Quality.ToString().ToUpperInvariant() + " · SIM only"),
            new("I/O source quality",
                io.Quality.ToString().ToUpperInvariant(),
                "Independent from IPC transport/status"),
            new("I/O sequence",
                io.Cached?.Sequence.ToString(CultureInfo.InvariantCulture) ?? "—",
                io.Quality.ToString().ToUpperInvariant()),
            new("Channel map", io.Cached?.MapRevision ?? "—",
                "SIM metadata; uncommissioned wiring"),
            new("Physical feedback", "UNKNOWN",
                "No physical driver state verified")];

        var fresh = session.Runtime.Fresh;
        var facts = session.Runtime.Facts;
        return [
            new("Transport",
                session.State.IsConnected ? "CONNECTED" : "DISCONNECTED",
                "Local UI/session; not firmware quality"),
            new("Request RTT", rttText,
                "GET_IO_STATE only; not realtime cycle"),
            new("Monitor TX / RX / errors",
                $"{sent} / {received} / {errors}",
                "This monitor owner only; local counters"),
            new("Controller session",
                session.State.SourceSession ?? "—",
                "Explicit status sync identity"),
            new("Program / process",
                fresh && facts is { } f
                    ? f.GetProperty("execution_state").GetString() + " / "
                      + (io.Quality == HmiSourceQuality.Valid
                          ? io.Cached?.ProcessState : "UNKNOWN")
                    : "UNKNOWN / UNKNOWN",
                "Runtime and I/O source freshness separate")];
    }

    private static IReadOnlyList<DiagnosticMetric> ReadCycleTimingB02(
        JsonElement ct, string rttText)
    {
        long L(JsonElement e, string k) =>
            e.TryGetProperty(k, out var v) && v.TryGetInt64(out var n) ? n : 0;
        string S(JsonElement e, string k) =>
            e.TryGetProperty(k, out var v) ? v.GetString() ?? "" : "";

        var targetUs = L(ct, "target_period_us");
        var targetMs = (targetUs / 1000.0).ToString("F2",
            CultureInfo.InvariantCulture);
        var kernelVersion = ct.TryGetProperty("platform", out var plat)
            ? S(plat, "kernel_version") : "";

        var cc = ct.TryGetProperty("control_cycle", out var ccEl)
            ? ccEl : default;
        var md = ct.TryGetProperty("motion_dispatch", out var mdEl)
            ? mdEl : default;

        return [
            new("Nominal target period",
                $"{targetMs} ms ({targetUs} µs)",
                "Phase-locked controlLoop()"),
            new("Control cycle (p99 / max)",
                $"{L(cc, "p99_us")} µs / {L(cc, "max_us")} µs " +
                $"({L(cc, "sample_count")} samples)",
                $"CycleTimingCollector · overruns={L(cc, "overrun_count")}"),
            new("Motion dispatch (p99 / jit)",
                $"{L(md, "p99_us")} µs / jitter p99 {L(md, "jitter_p99_us")} µs",
                "OnlineTimeScaler observer · 0 ULP"),
            new("UI / IPC request RTT", rttText,
                "Not realtime cycle evidence"),
            new("Hard-RT Certification",
                $"NOT CERTIFIED ({kernelVersion})",
                "PREEMPT_RT=false · BUG#10 Chặng C Open")];
    }
}
